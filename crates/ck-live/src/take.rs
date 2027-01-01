//! Taking a sample, in pieces a caller can spread over the pauses between two frames, and samples as blocks of bytes.
//!
//! The dear parts are the mold of a new structure (mesh, curves) and, for a further sample, writing it in the arenas of the mold
//! and laying the mesh on it. The kernel that built the body does both ([`Path::export`]); the one that takes the block then only
//! reads numbers. A block that brings a mold of its own where there is one already is worked out from the body in it, with the
//! same result; one written in a mold that is not here cannot be read ([`NO_MOLD`]).

use crate::group::{split, Column, Raw};
use crate::mold::{Cast, Mold};
use crate::path::Path;
use crate::skin::Laid;
use crate::{canon, conform, cross::Look, settle};
use ck_topo::body::Body;
use ck_topo::codec::{R, W};
use std::rc::Rc;

/// Starts every block; the last letter changes with the layout.
const BLOCK: &str = "CKLV6";

/// The error of a block without a body whose mold this path does not hold.
pub const NO_MOLD: &str = "noMold";

/// A sample on its way into a path.
pub struct Take {
    pub s: f64,
    pub errors: String,
    mass: Option<(f64, f64)>,
    topo: u64,
    raw: Rc<Raw>,
    packed: Option<Packed>,
    stage: Stage,
}

/// The sample as its builder had it: written in the mold of that number.
struct Packed {
    id: u64,
    mold: Option<Vec<u8>>,
    /// What of it differs from the mold's first sample.
    change: Vec<u8>,
}

enum Stage {
    Start,
    /// Numbers to be read in this mold.
    Read { home: Option<usize>, mold: Rc<Mold>, given: bool },
    /// Try the groups from this one on.
    Fit(usize),
    /// Curves from `i` on are still to be put in station form.
    Curves { home: usize, from: Body, to: Body, i: usize },
    /// Faces from `i` on have no mesh yet.
    Lay { home: usize, body: Rc<Body>, floats: Vec<f64>, laid: Laid, strays: bool, i: usize },
    Join { home: Option<usize>, mold: Rc<Mold>, given: bool, col: Rc<Column> },
    /// The path with the sample; the stretches on either side of it are looked at before it is shown.
    Look { join: (Option<usize>, Rc<Mold>, bool, Rc<Column>), next: Box<Path>, group: usize, taken: u64, look: Option<Look> },
    Done,
}

impl Take {
    pub fn of(s: f64, body: Rc<Body>, errors: &str, mass: Option<(f64, f64)>) -> Take {
        let topo = canon::topo_hash(&body) ^ canon::hash(errors.as_bytes());
        Take { s, errors: errors.to_string(), mass, topo, raw: Rc::new(Raw::of(body)), packed: None, stage: Stage::Start }
    }

    /// The sample in a block of [`Path::export`].
    pub fn from_block(data: &[u8]) -> Result<Take, String> {
        let mut r = R::new(data);
        if r.str()? != BLOCK {
            return Err("not a live block of this version".into());
        }
        let (s, mass) = (r.f64()?, (r.f64()?, r.f64()?));
        let errors = r.str()?;
        let (topo, id) = (long(&mut r)?, long(&mut r)?);
        let mut part = || -> Result<Vec<u8>, String> {
            let n = r.count(1)?;
            Ok(r.bytes(n)?.to_vec())
        };
        let (raw, mold, change) = (part()?, part()?, part()?);
        if !r.at_end() || !s.is_finite() {
            return Err("a damaged live block".into());
        }
        let packed = Some(Packed { id, mold: (!mold.is_empty()).then_some(mold), change });
        Ok(Take { s, errors, mass: Some(mass), topo, raw: Rc::new(Raw::from_bytes(raw)), packed, stage: Stage::Start })
    }

    pub fn topo(&self) -> u64 {
        self.topo
    }

    /// All of it at once.
    pub fn finish(&mut self, p: &mut Path) -> Result<u64, String> {
        while !self.piece(p, None)? {}
        Ok(self.topo)
    }

    /// Go on until the sample is in the path (true) or it is `late`; until then the path is as it was.
    pub fn go_on(&mut self, p: &mut Path, late: &dyn Fn() -> bool) -> Result<bool, String> {
        loop {
            if self.piece(p, Some(late))? {
                return Ok(true);
            }
            if late() {
                return Ok(false);
            }
        }
    }

    fn column(&self, c: Rc<Cast>) -> Rc<Column> {
        // (without a body of its own: the one in the mold is it)
        let raw = if self.raw.is_empty() { Rc::new(Raw::of(c.body.clone())) } else { self.raw.clone() };
        Rc::new(Column::new(self.s, raw, c, self.mass))
    }

    /// One piece of the work; true when there is no more.
    fn piece(&mut self, p: &mut Path, late: Option<&dyn Fn() -> bool>) -> Result<bool, String> {
        self.stage = match std::mem::replace(&mut self.stage, Stage::Done) {
            Stage::Done => return Ok(true),
            Stage::Start if p.has(self.s) || p.beside(self.s, self.topo) => return Ok(true),
            Stage::Start => match &self.packed {
                None => Stage::Fit(0),
                Some(k) => match p.groups.iter().position(|g| k.id != 0 && g.topo == self.topo && g.mold.id() == k.id) {
                    Some(i) => Stage::Read { home: Some(i), mold: p.groups[i].mold.clone(), given: true },
                    None => match k.mold.as_ref().filter(|_| p.groups.iter().all(|g| g.topo != self.topo)) {
                        Some(z) => Stage::Read { home: None, mold: Rc::new(self.unpack(z, k.id)?), given: true },
                        None => Stage::Fit(0),
                    },
                },
            },
            Stage::Read { home, mold, given } => {
                let col = self.column(mold.decode_change(&self.packed.as_ref().ok_or("no numbers")?.change)?);
                Stage::Join { home, mold, given, col }
            }
            Stage::Fit(i) => {
                if self.raw.is_empty() {
                    // (the block is whole as long as its mold came along)
                    let k = self.packed.as_ref().ok_or(NO_MOLD)?;
                    let m = self.unpack(k.mold.as_ref().ok_or(NO_MOLD)?, k.id)?;
                    let body = m.decode_change(&k.change)?.body.clone();
                    self.raw = Rc::new(Raw::of(body));
                }
                let raw = self.raw.body().ok_or("a damaged body in a live block")?.clone();
                match (i..p.groups.len()).find(|&i| p.groups[i].topo == self.topo) {
                    Some(home) => {
                        let m = &p.groups[home].mold;
                        // (the same bytes in the same order: nothing to pair up)
                        let b = if m.free.is_empty() && m.fits(&split(&raw)) { Some((*raw).clone()) } else { canon::align(&m.body, &raw) };
                        match b {
                            Some(b) => Stage::Curves { home, to: if m.free.is_empty() { Body::default() } else { b.clone() }, from: b, i: 0 },
                            None => Stage::Fit(home + 1)
                        }
                    }
                    None => match self.packed.as_ref().and_then(|k| Some((k.mold.as_ref()?, k.id))) {
                        Some((z, id)) => Stage::Read { home: None, mold: Rc::new(self.unpack(z, id)?), given: true },
                        None => {
                            let m = Mold::new(self.topo, &raw);
                            let col = self.column(m.first().clone());
                            Stage::Join { home: None, mold: Rc::new(m), given: false, col }
                        }
                    },
                }
            }
            Stage::Curves { home, from, mut to, i } => {
                let m = &p.groups[home].mold;
                match m.free.get(i) {
                    Some(_) => match conform::one(&from, &mut to, &m.free, i, Some(&m.body)) {
                        Some(()) => Stage::Curves { home, from, to, i: i + 1 },
                        None => Stage::Fit(home + 1)
                    },
                    None => {
                        let strays = conform::strays(&from, &to, &m.free);
                        let mut b = if m.free.is_empty() { from } else { to };
                        settle::branches(&m.body, &mut b);
                        let z = split(&b);
                        if m.fits(&z) {
                            let laid = m.skin.lay_rims(&b);
                            Stage::Lay { home, body: Rc::new(b), floats: z.2, laid, strays, i: 0 }
                        } else {
                            Stage::Fit(home + 1)
                        }
                    }
                }
            }
            Stage::Lay { home, body, floats, mut laid, strays, i } => {
                let m = &p.groups[home].mold;
                match m.skin.faces.get(i) {
                    Some(f) => {
                        f.iter().for_each(|f| m.skin.lay_face(&body, f, &mut laid));
                        Stage::Lay { home, body, floats, laid, strays, i: i + 1 }
                    }
                    None => {
                        let coarse = !m.skin.shows(&body, &laid, (&m.first().body, &m.first().laid));
                        Stage::Join { home: Some(home), mold: m.clone(), given: false, col: self.column(Rc::new(Cast::new(body, floats, laid, strays, coarse))) }
                    }
                }
            }
            Stage::Join { home, mold, given, col } => {
                if late.is_none() {
                    p.join(home, &mold, given, col, &self.errors);
                    return Ok(true);
                }
                let mut next = Box::new(p.clone());
                let group = next.join(home, &mold, given, col.clone(), &self.errors);
                Stage::Look { join: (home, mold, given, col), next, group, taken: p.taken, look: None }
            }
            Stage::Look { join, taken, .. } if taken != p.taken => {
                // (another sample came in meanwhile)
                let (home, mold, given, col) = join;
                if home.is_none() && p.groups.iter().any(|g| g.topo == self.topo) || p.has(self.s) { Stage::Start } else { Stage::Join { home, mold, given, col } }
            }
            Stage::Look { join, mut next, group, taken, look } => {
                let i = next.samples.iter().position(|x| x.s == self.s).ok_or("a lost sample")?;
                let run = next.run(i);
                let g = &mut next.groups[group];
                let c = g.cols.iter().position(|c| c.s == self.s).ok_or("a lost sample")?;
                let todo = (run.0.max(c.saturating_sub(1))..(c + 1).min(run.1.saturating_sub(1))).find(|&i| g.looked_at(i).is_none());
                match (todo, look) {
                    (None, _) => {
                        p.become_next(*next);
                        return Ok(true);
                    }
                    (Some(i), None) => {
                        let look = Look::new(g, run.0, run.1, i);
                        Stage::Look { join, next, group, taken, look: Some(look) }
                    }
                    (Some(_), Some(mut l)) => {
                        let done = l.go_on(g, late.unwrap_or(&|| false));
                        if done {
                            g.clear.push(l.found(g));
                        }
                        Stage::Look { join, next, group, taken, look: (!done).then_some(l) }
                    }
                }
            }
        };
        Ok(false)
    }

    fn unpack(&self, z: &[u8], id: u64) -> Result<Mold, String> {
        Mold::decode(z, id).and_then(|m| if m.topo == self.topo { Ok(m) } else { Err("the mold of another structure".into()) })
    }
}

fn long(r: &mut R) -> Result<u64, String> {
    Ok(u64::from_le_bytes(r.bytes(8)?.try_into().unwrap()))
}

impl Path {
    /// The sample at `s` as bytes. Where the mold was given to this path, only what differs from the mold's first sample; else the
    /// body as it was built, and with `mold` all that taking it would have to work out.
    pub fn export(&self, s: f64, mold: bool) -> Option<Vec<u8>> {
        let s = self.stands(s);
        let x = self.samples.iter().find(|x| crate::path::same(x.s, s))?;
        let g = &self.groups[x.group];
        let c = g.cols.iter().position(|c| c.s == x.s)?;
        let mass = g.built_mass(c);
        let c = &g.cols[c];
        let mut w = W::new();
        w.str(BLOCK);
        [c.s, mass.0, mass.1].iter().for_each(|&x| w.f64(x));
        w.str(&x.errors);
        w.buf.extend_from_slice(&g.topo.to_le_bytes());
        w.buf.extend_from_slice(&(if g.given || mold { g.mold.id() } else { 0 }).to_le_bytes());
        let mut part = |z: &[u8]| {
            w.len(z.len());
            w.buf.extend_from_slice(z);
        };
        // (the body itself only where it says more than the numbers do: written another way, for a kernel with another mold)
        let plain = x.raw.body().map_or(false, |b| Rc::ptr_eq(b, &c.body));
        part(&if g.given || plain && mold { vec![] } else { x.raw.encode() });
        part(&if g.given || !mold { vec![] } else { g.mold.encode() });
        part(&if g.given || mold { g.mold.encode_change(c) } else { vec![] });
        Some(w.buf)
    }

    /// Take the body built at `s`, written in a mold `like` holds if there is one it fits.
    pub fn add_like(&mut self, like: &Path, s: f64, body: Rc<Body>, errors: &str, mass: Option<(f64, f64)>) -> u64 {
        let mut t = Take::of(s, body, errors, mass);
        for g in like.groups.iter().filter(|g| g.topo == t.topo && self.groups.iter().all(|h| h.topo != t.topo)) {
            // (a path of its own with that mold: the pieces are the same)
            let mut try_in = Path::default();
            try_in.groups.push(g.clone());
            let mut f = Take { s, errors: String::new(), mass, topo: t.topo, raw: t.raw.clone(), packed: None, stage: Stage::Fit(0) };
            while let Ok(false) = f.piece(&mut try_in, None) {
                if let Stage::Join { home: Some(_), mold, col, .. } = &f.stage {
                    let (mold, col) = (mold.clone(), col.clone());
                    self.join(None, &mold, true, col, errors);
                    return t.topo;
                }
                if !matches!(f.stage, Stage::Curves { .. } | Stage::Lay { .. }) {
                    break;
                }
            }
        }
        let topo = t.topo;
        t.finish(self).unwrap_or(topo)
    }
}
