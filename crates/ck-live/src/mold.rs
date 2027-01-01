//! What all samples of one structure share: the arenas, the mesh and the station-form curves of the first of them. Making it is
//! the dear part of taking a sample (the mesh, the curves), so it can be sent from the kernel that built the sample.

use crate::canon;
use crate::conform::{self, Free};
use crate::group::split;
use crate::skin::{At, Laid, Skin};
use ck_core::fxhash::FxHashSet as HashSet;
use ck_geom::Vec3;
use ck_topo::body::{Body, CoedgeId, EdgeId};
use ck_topo::codec::{self, R, W};
use std::cell::OnceCell;
use std::rc::Rc;

/// Every sample of a structure is written in the arenas of `body`, the first one.
pub struct Mold {
    pub topo: u64,
    pub body: Rc<Body>,
    /// The first sample, and its [`Mold::encode_cast`]: others are sent as what differs from it.
    first: Rc<Cast>,
    flat: OnceCell<Vec<u8>>,
    /// `body` encoded, its floats zeroed, and where they go.
    pub bytes: Vec<u8>,
    pub marks: Vec<u32>,
    pub skin: Skin,
    /// The intersection curves kept in station form (see `conform`).
    pub free: Vec<Free>,
    /// Global points that `conform` puts on their faces.
    pub loose: Vec<bool>,
    /// Pieces of one face whose numbers may come out either way round.
    pub twins: Vec<(ck_topo::body::FaceId, ck_topo::body::FaceId)>,
    /// Pairs of faces (skin indices) that share an edge.
    pub beside: HashSet<(u32, u32)>,
    /// The point volumes of open sets of faces are taken about: one for good, or parts of a sum do not fit.
    pub about: Vec3,
    id: OnceCell<u64>,
}

/// A body in the arenas of a mold: its floats and its mesh.
pub struct Cast {
    pub body: Rc<Body>,
    /// Every float of the encoded body.
    pub floats: Vec<f64>,
    pub laid: Laid,
    /// Whether the rebuild cut a curve elsewhere than the first one (see [`conform::strays`]).
    pub strays: bool,
    /// Whether the mesh of the mold is too coarse to show this body (see `fine`).
    pub coarse: bool,
    /// How far each edge is from its faces and vertices (by edge index), once asked for: what a body in between may show too.
    pub slack: OnceCell<Vec<f64>>,
    /// Memory, counted once: it is asked for after every sample that comes in.
    size: OnceCell<usize>,
}

impl Cast {
    pub fn new(body: Rc<Body>, floats: Vec<f64>, laid: Laid, strays: bool, coarse: bool) -> Cast {
        Cast { body, floats, laid, strays, coarse, slack: OnceCell::new(), size: OnceCell::new() }
    }

    pub fn bytes_held(&self) -> usize {
        *self.size.get_or_init(|| self.laid.bytes() + self.floats.len() * 8 + self.body.est_bytes())
    }
}

impl Mold {
    /// The mold of `raw`.
    pub fn new(topo: u64, raw: &Rc<Body>) -> Mold {
        let about = ck_topo::mass::ref_point_of(raw);
        let free = conform::find(raw);
        let (free, body) = match conform::canonical(raw, &free, None) {
            Some(b) if !free.is_empty() => (free, Rc::new(b)),
            _ => (vec![], raw.clone()),
        };
        let (bytes, marks, floats) = split(&body);
        let skin = Skin::new(&body);
        let laid = skin.lay(&body);
        Mold::of(topo, Rc::new(Cast::new(body, floats, laid, false, false)), bytes, marks, skin, free, about)
    }

    fn of(topo: u64, first: Rc<Cast>, bytes: Vec<u8>, marks: Vec<u32>, skin: Skin, free: Vec<Free>, about: Vec3) -> Mold {
        let body = first.body.clone();
        let mut place = vec![u32::MAX; body.faces.len()];
        body.face_ids().enumerate().for_each(|(i, f)| place[f.idx()] = i as u32);
        let mut beside = HashSet::default();
        for e in body.edge_ids() {
            let fs = body.edge_faces(e);
            for x in &fs {
                for y in &fs {
                    beside.insert((place[x.idx()], place[y.idx()]));
                }
            }
        }
        let loose = sliding(&body, &skin, &free);
        let twins = crate::twins::pairs(&body, &free);
        Mold { topo, body, first, flat: OnceCell::new(), bytes, marks, skin, free, loose, twins, beside, about, id: OnceCell::new() }
    }

    /// The sample the mold was made of.
    pub fn first(&self) -> &Rc<Cast> {
        &self.first
    }

    fn flat(&self) -> &[u8] {
        self.flat.get_or_init(|| self.encode_cast(&self.first))
    }

    pub fn bytes_held(&self) -> usize {
        self.bytes.len() + self.flat.get().map_or(0, |f| f.len())
    }

    /// Two molds of one number are the same, bit for bit.
    pub fn id(&self) -> u64 {
        *self.id.get_or_init(|| canon::hash(&self.encode()))
    }

    pub fn fits(&self, z: &(Vec<u8>, Vec<u32>, Vec<f64>)) -> bool {
        z.0 == self.bytes && z.1 == self.marks
    }

    pub fn body_of(&self, floats: &[f64]) -> Result<Body, String> {
        let mut z = self.bytes.clone();
        for (&p, v) in self.marks.iter().zip(floats) {
            z[p as usize..p as usize + 8].copy_from_slice(&v.to_le_bytes());
        }
        codec::decode(&z)
    }

    pub fn encode(&self) -> Vec<u8> {
        let mut w = W::new();
        w.buf.extend_from_slice(&self.topo.to_le_bytes());
        w.len(self.bytes.len());
        w.buf.extend_from_slice(&self.bytes);
        w.len(self.marks.len());
        self.marks.iter().for_each(|&m| w.u32(m));
        w.len(self.flat().len());
        w.buf.extend_from_slice(self.flat());
        [self.about.x, self.about.y, self.about.z].iter().for_each(|&x| w.f64(x));
        w.len(self.free.len());
        for f in &self.free {
            w.u32(f.e.0);
            w.len(f.n);
            w.u32(f.c[0].0);
            w.u32(f.c[1].0);
            w.bool(f.loose);
            f.cut.iter().for_each(|&c| w.bool(c));
            f.at.iter().for_each(|&x| w.f64(x));
        }
        self.skin.encode(&mut w);
        w.buf
    }

    /// The mold `z` holds. `id`: the number it was sent under.
    pub fn decode(z: &[u8], id: u64) -> Result<Mold, String> {
        let mut r = R::new(z);
        let topo = u64::from_le_bytes(r.bytes(8)?.try_into().unwrap());
        let n = r.count(1)?;
        let bytes = r.bytes(n)?.to_vec();
        let n = r.count(4)?;
        let marks = u32s(&mut r, n)?;
        if marks.iter().any(|&m| m as usize + 8 > bytes.len()) {
            return Err("a mark outside the body".into());
        }
        let n = r.count(1)?;
        let flat = r.bytes(n)?.to_vec();
        let floats = get_f64s(&mut R::new(&flat), marks.len())?;
        let mut full = bytes.clone();
        for (&p, v) in marks.iter().zip(&floats) {
            full[p as usize..p as usize + 8].copy_from_slice(&v.to_le_bytes());
        }
        let body = Rc::new(codec::decode(&full)?);
        let about = Vec3::new(r.f64()?, r.f64()?, r.f64()?);
        let n = r.count(35)?;
        let mut free = Vec::with_capacity(n);
        for _ in 0..n {
            let (e, n, c0, c1, loose) = (r.u32()?, r.u32()? as usize, r.u32()?, r.u32()?, r.bool()?);
            let alive = |c: u32| body.coedges.get(c as usize).map_or(false, |c| c.alive);
            if !body.edges.get(e as usize).map_or(false, |e| e.alive) || !alive(c0) || !alive(c1) || n == 0 || n > 1 << 16 {
                return Err("a curve of no edge".into());
            }
            free.push(Free { e: EdgeId(e), n, c: [CoedgeId(c0), CoedgeId(c1)], loose, cut: [r.bool()?, r.bool()?], at: [r.f64()?, r.f64()?] });
        }
        let skin = Skin::decode(&mut r, &body)?;
        if !r.at_end() {
            return Err("trailing bytes".into());
        }
        let first = read_cast(&skin, body, marks.len(), &flat)?;
        let m = Mold::of(topo, Rc::new(first), bytes, marks, skin, free, about);
        let _ = (m.id.set(id), m.flat.set(flat));
        Ok(m)
    }

    /// A sample by its numbers alone; as many bytes for every sample of the mold.
    fn encode_cast(&self, c: &Cast) -> Vec<u8> {
        let mut w = W::new();
        put_f64s(&mut w, &c.floats);
        put_f64s(&mut w, c.slack.get_or_init(|| crate::check::slack_of(&c.body)));
        self.skin.encode_laid(&c.laid, &mut w);
        w.u32(c.strays as u32 | (c.coarse as u32) << 1); // (a whole word: see `encode_change`)
        w.buf
    }

    /// A sample as the places where its numbers are not those of the first one.
    pub fn encode_change(&self, c: &Cast) -> Vec<u8> {
        let (a, b) = (self.flat(), self.encode_cast(c));
        let mut w = W::new();
        let n = b.len() / WORD;
        let same = |i: usize| a[i * WORD..(i + 1) * WORD] == b[i * WORD..(i + 1) * WORD];
        let (mut i, mut from) = (0, 0);
        while i < n {
            if same(i) {
                i += 1;
                continue;
            }
            // (a short stretch that agrees costs less than a new entry)
            let (mut end, mut j) = (i + 1, i + 1);
            while j < n && j - end < 3 {
                if !same(j) {
                    end = j + 1;
                }
                j += 1;
            }
            w.len(i - from);
            w.len(end - i);
            w.buf.extend_from_slice(&b[i * WORD..end * WORD]);
            (i, from) = (end, end);
        }
        w.buf
    }

    pub fn decode_change(&self, z: &[u8]) -> Result<Rc<Cast>, String> {
        if z.is_empty() {
            return Ok(self.first.clone());
        }
        let mut flat = self.flat().to_vec();
        let (mut r, mut at) = (R::new(z), 0usize);
        while !r.at_end() {
            let (skip, n) = (r.u32()? as u64 * WORD as u64, r.count(WORD)? * WORD);
            let from = usize::try_from(at as u64 + skip).ok().filter(|f| f.checked_add(n).map_or(false, |e| e <= flat.len())).ok_or("a change outside the sample")?;
            flat[from..from + n].copy_from_slice(r.bytes(n)?);
            at = from + n;
        }
        let floats = get_f64s(&mut R::new(&flat), self.marks.len())?;
        Ok(Rc::new(read_cast(&self.skin, Rc::new(self.body_of(&floats)?), floats.len(), &flat)?))
    }
}

/// Bytes compared at a time by [`Mold::encode_change`].
const WORD: usize = 4;

/// What [`Mold::encode_cast`] wrote, for a body that is made already.
fn read_cast(skin: &Skin, body: Rc<Body>, floats: usize, z: &[u8]) -> Result<Cast, String> {
    let mut r = R::new(z);
    let floats = get_f64s(&mut r, floats)?;
    let slack = get_f64s(&mut r, body.edges.len())?;
    let laid = skin.decode_laid(&body, &mut r)?;
    let marks = r.u32()?;
    if !r.at_end() {
        return Err("trailing bytes".into());
    }
    Ok(Cast { body, floats, laid, strays: marks & 1 != 0, coarse: marks & 2 != 0, slack: OnceCell::from(slack), size: OnceCell::new() })
}

/// The points of `skin` that lie somewhere along a station-form curve, and those placed inside a face by such a rim.
fn sliding(b: &Body, skin: &Skin, free: &[Free]) -> Vec<bool> {
    let mut out = vec![false; skin.num_pts];
    let mut rim = vec![false; b.faces.len()];
    for f in free {
        let p0 = skin.edge_pt[f.e.idx()] as usize;
        let n = skin.frac[f.e.idx()].len();
        let r = if f.loose { p0..p0 + n } else { p0 + 1..(p0 + n - 1).max(p0 + 1) };
        out[r].fill(true);
        if f.loose {
            out[b.edge(f.e).v0.idx()] = true;
        }
        let ed = b.edge(f.e);
        for (v, p) in [(ed.v0, p0), (ed.v1, p0 + n - 1)].into_iter().zip(f.cut).filter(|x| x.1).map(|x| x.0) {
            (out[v.idx()], out[p]) = (true, true);
        }
        for c in f.c {
            rim[b.coedge_face(c).idx()] = true;
        }
    }
    for fs in skin.faces.iter().flatten() {
        let s = &b.face(fs.face).surface;
        // (an analytic surface is told by its rim; a free-form one keeps its inner points in the proof)
        if rim[fs.face.idx()] && !matches!(s, ck_geom::surface::Surface::BSpline(_)) && !s.is_procedural() {
            for (a, &p) in fs.at.iter().zip(&fs.pt) {
                if matches!(a, At::In(..)) {
                    out[p as usize] = true;
                }
            }
        }
    }
    out
}

/// Floats as they are, without counting them among the marks.
pub fn put_f64s(w: &mut W, v: &[f64]) {
    w.buf.reserve(v.len() * 8);
    v.iter().for_each(|x| w.buf.extend_from_slice(&x.to_le_bytes()));
}

pub fn get_f64s(r: &mut R, n: usize) -> Result<Vec<f64>, String> {
    Ok(r.bytes(n.checked_mul(8).ok_or("too many")?)?.chunks_exact(8).map(|c| f64::from_le_bytes(c.try_into().unwrap())).collect())
}

pub fn put_f32s(w: &mut W, v: &[f32]) {
    v.iter().for_each(|x| w.buf.extend_from_slice(&x.to_le_bytes()));
}

pub fn get_f32s<const N: usize>(r: &mut R, n: usize) -> Result<Vec<[f32; N]>, String> {
    let z = r.bytes(n.checked_mul(4 * N).ok_or("too many")?)?;
    Ok(z.chunks_exact(4 * N).map(|c| std::array::from_fn(|k| f32::from_le_bytes(c[4 * k..4 * k + 4].try_into().unwrap()))).collect())
}

pub fn u32s(r: &mut R, n: usize) -> Result<Vec<u32>, String> {
    Ok(r.bytes(n.checked_mul(4).ok_or("too many")?)?.chunks_exact(4).map(|c| u32::from_le_bytes(c.try_into().unwrap())).collect())
}
