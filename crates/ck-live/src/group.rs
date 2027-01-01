//! Samples of one structure: the same arenas, so every float of one body has a partner in the others.

use crate::fine::{fine_enough, Made, COARSEST};
use crate::conform::{self, Free};
use crate::cross::{self, Clear};
use crate::interp;
use crate::settle::Bent;
use crate::mold::{Cast, Mold};
use crate::skin::{Bare, FaceSkin, Laid};
use ck_geom::Vec3;
use ck_topo::body::Body;
use ck_topo::codec;
use std::cell::OnceCell;
use std::rc::Rc;

/// The body as it was built: itself, or its bytes until somebody asks for it.
pub struct Raw {
    bytes: Vec<u8>,
    body: OnceCell<Option<Rc<Body>>>,
    /// Memory of `body`, counted once.
    size: OnceCell<usize>,
}

impl Raw {
    pub fn of(b: Rc<Body>) -> Raw {
        Raw { bytes: vec![], body: OnceCell::from(Some(b)), size: OnceCell::new() }
    }
    pub fn from_bytes(bytes: Vec<u8>) -> Raw {
        Raw { bytes, body: OnceCell::new(), size: OnceCell::new() }
    }
    pub fn is_empty(&self) -> bool {
        self.bytes.is_empty() && self.body.get().is_none()
    }
    /// None when the bytes are no body.
    pub fn body(&self) -> Option<&Rc<Body>> {
        self.body.get_or_init(|| codec::decode(&self.bytes).ok().map(Rc::new)).as_ref()
    }
    pub fn encode(&self) -> Vec<u8> {
        if self.bytes.is_empty() { self.body().map_or(vec![], |b| codec::encode(b)) } else { self.bytes.clone() }
    }
    pub fn bytes_held(&self) -> usize {
        self.bytes.len() + self.body.get().and_then(|b| b.as_ref()).map_or(0, |b| *self.size.get_or_init(|| b.est_bytes()))
    }
}

/// One built body, in the arenas of its group's mold.
pub struct Column {
    pub s: f64,
    pub cast: Rc<Cast>,
    pub raw: Rc<Raw>,
    /// Volume and area of `raw`, integrated whole; once asked for, or as the kernel that built it sent them.
    pub mass: OnceCell<(f64, f64)>,
    /// Whether the way frames are measured gives the same for this column.
    pub measures: OnceCell<bool>,
    /// Area of the triangles of every wire face (see `Group::follows`).
    flat: OnceCell<Vec<f64>>,
    /// [`Group::shells`].
    shell: OnceCell<Vec<(f64, f64)>>,
}

impl Column {
    pub fn new(s: f64, raw: Rc<Raw>, cast: Rc<Cast>, mass: Option<(f64, f64)>) -> Column {
        Column { s, cast, raw, mass: mass.map_or_else(OnceCell::new, OnceCell::from), measures: OnceCell::new(), flat: OnceCell::new(), shell: OnceCell::new() }
    }
}

impl std::ops::Deref for Column {
    type Target = Cast;
    fn deref(&self) -> &Cast {
        &self.cast
    }
}

/// A run of columns to interpolate through, with what one pass over it told.
#[derive(Clone)]
pub struct Window {
    /// Index range in `cols`.
    pub at: (usize, usize),
    pub xs: Vec<f64>,
    /// Largest divided difference of a point (mm).
    pub dd: f64,
}

#[derive(Clone)]
pub struct Group {
    /// Path-wide number, new whenever the layout the caller holds is no longer valid.
    pub epoch: u64,
    pub mold: Rc<Mold>,
    /// The mold came from elsewhere: whoever gave it has it.
    pub given: bool,
    /// Sorted by `s`.
    pub cols: Vec<Rc<Column>>,
    /// By wire face: whether it differs between any two samples.
    pub moving: Vec<bool>,
    /// By reply edge.
    pub edge_moving: Vec<bool>,
    /// Global points / face vertices that move.
    pub pt_moving: Vec<bool>,
    /// Global points whose place along their curve is a choice: they are put back on the faces, not interpolated for proof.
    pub slide: Vec<bool>,
    /// Planes and lines that turn between the samples (see `settle`).
    pub bent: Rc<Bent>,
    windows: Vec<Window>,
    /// The stretches between neighbouring samples looked at so far (see `cross`).
    pub clear: Vec<Clear>,
    /// Other triangulations of a face (its number in the skin, and how coarse they were where they were made: `Skin::coarse_on`), for places
    /// where the template's turn over: the last used first.
    others: Vec<(usize, Rc<FaceSkin>, f64)>,
    /// Whole meshes for bodies the mold's does not show (see `fine`), each with the body it was made for: the last used first.
    pub(crate) spare: Vec<Rc<crate::fine::Spare>>,
    /// Volume and area of the faces that do not move, for an epoch.
    still: Option<(u64, (f64, f64))>,
    /// The column being integrated (epoch, place) and how many of its faces are.
    part: Option<((u64, u64), usize)>,
}

impl std::ops::Deref for Group {
    type Target = Mold;
    fn deref(&self) -> &Mold {
        &self.mold
    }
}

/// The encoded body with its floats zeroed, their offsets, and their values.
pub fn split(b: &Body) -> (Vec<u8>, Vec<u32>, Vec<f64>) {
    let (mut z, marks) = codec::encode_marked(b);
    let mut fl = Vec::with_capacity(marks.len());
    for &p in &marks {
        let r = p as usize..p as usize + 8;
        fl.push(f64::from_le_bytes(z[r.clone()].try_into().unwrap()));
        z[r].fill(0);
    }
    (z, marks, fl)
}

/// How far the volume within the triangles, and the area of a face (of itself), may be from what the samples tell. Right frames of real parts
/// are within 1e-9, of small parts next to a tangency 1.3e-4 and 0.04; an arc on the wrong turn makes 0.17 and 4.5.
const VOLUME_OFF: f64 = 1e-3;
const FACE_OFF: f64 = 0.1;
/// How far a curve may pass by its own points, by its length. One that goes the other way round misses them by about as much as it is long; the
/// points along a rolling fillet are up to 1e-5 off, which nobody sees.
const PASSES: f64 = 1e-3;
/// How well two ways of measuring one body have to agree (relative).
const AGREE: f64 = 1e-7;
/// Volumes this close to the course of the built ones need no integral (relative).
pub const ON_COURSE: f64 = 1e-7;

/// A body is not blended from samples whose last digits it would show more than this many times over ([`interp::amplifies`]).
const AMPLIFIES: f64 = 1e3;

/// The last digits of a built corner (mm): what two builds of one place differ by.
const LAST_DIGITS: f64 = 1e-12;
/// How far a frame's volume may be from the course of the samples', in units of what the last sample still changed in it.
const COURSE: f64 = 4.0;

/// See `Group::told`.
struct Told {
    volume: f64,
    area: f64,
    /// How far each may be off (mm3, mm2).
    off: (f64, f64),
    /// Area by which the triangles of round faces leave the course of the samples'.
    astray: f64,
    /// The same with its sign.
    drift: f64,
}

/// Area of the triangles of `f` through `pts`.
pub(crate) fn flat_area(f: &FaceSkin, pts: &[Vec3]) -> f64 {
    let p = |k: u32| pts[f.pt[k as usize] as usize];
    let two = |t: &[u32; 3]| (p(t[1]) - p(t[0])).cross(p(t[2]) - p(t[0]));
    if f.planar {
        // (on a plane those that turn over take away what the others have too much)
        return f.tris.iter().fold(Vec3::ZERO, |a, t| a + two(t)).len() * 0.5;
    }
    f.tris.iter().map(|t| two(t).len()).sum::<f64>() * 0.5
}

/// Top divided difference of one of the numbers of `m`.
fn dd_of(xs: &[f64], m: &[(f64, f64)], k: fn(&(f64, f64)) -> f64) -> f64 {
    interp::dd_coeffs(xs).iter().zip(m).map(|(c, m)| c * k(m)).sum()
}

/// Points closer than this between two samples have not moved (mm).
pub const STILL: f64 = 1e-10;

/// Steps a face meshed afresh costs at least, however few points it has (some 40 us).
const ONE_FACE: u64 = 1_000;

impl Group {
    pub fn new(epoch: u64, mold: Rc<Mold>, given: bool, col: Rc<Column>) -> Group {
        Group {
            epoch,
            given,
            moving: vec![false; mold.skin.faces.len()],
            edge_moving: vec![false; mold.skin.edges.len()],
            pt_moving: vec![false; mold.skin.num_pts],
            cols: vec![col],
            slide: mold.loose.clone(),
            bent: Default::default(),
            windows: vec![],
            clear: vec![],
            others: vec![],
            spare: vec![],
            still: None, part: None,
            mold,
        }
    }

    /// Take one more sample.
    pub fn add(&mut self, c: Rc<Column>, next_epoch: &mut u64) {
        let (mold, s, laid) = (self.mold.clone(), c.s, &c.laid);
        self.windows.clear();
        // what moves: judged against the first column, for good
        let mut changed = false;
        let first = self.cols[0].clone();
        let base = &first.laid;
        for (i, m) in self.pt_moving.iter_mut().enumerate() {
            if !*m && (laid.pts[i] - base.pts[i]).len() > STILL {
                *m = true;
                changed = true;
            }
        }
        for (i, fs) in mold.skin.faces.iter().enumerate() {
            let Some(fs) = fs else { continue };
            if self.moving[i] {
                continue;
            }
            let nm = |k: usize| (laid.nrm[fs.v0 + k] - base.nrm[fs.v0 + k]).len() > 1e-9;
            if fs.pt.iter().any(|&p| self.pt_moving[p as usize]) || (0..fs.pt.len()).any(nm) {
                self.moving[i] = true;
                changed = true;
            }
        }
        for (i, e) in mold.skin.edges.iter().enumerate() {
            if !self.edge_moving[i] && e.pts.iter().any(|&p| self.pt_moving[p as usize]) {
                self.edge_moving[i] = true;
                changed = true;
            }
        }
        if changed {
            *next_epoch += 1;
            self.epoch = *next_epoch;
        }
        match self.cols.iter().position(|c| c.s >= s) {
            Some(i) if self.cols[i].s == s => self.cols[i] = c,
            Some(i) => self.cols.insert(i, c),
            None => self.cols.push(c),
        }
        let bodies: Vec<&Body> = self.cols.iter().map(|c| &*c.body).collect();
        let pts: Vec<&[Vec3]> = self.cols.iter().map(|c| &c.laid.pts[..]).collect();
        let xs: Vec<f64> = self.cols.iter().map(|c| c.s).collect();
        let mut slide = mold.loose.clone();
        let bent = Bent::new(&mold.skin, &mut slide, &xs, &bodies, &pts);
        (self.slide, self.bent) = (slide, Rc::new(bent));
    }

    pub fn adjacent(&self, x: usize, y: usize) -> bool {
        self.beside.contains(&(x as u32, y as u32))
    }

    /// Triangles that cover face `i` of `b` (whose points are `pts`) where the template's do not.
    pub fn cover(&mut self, i: usize, b: &Body, pts: &[Vec3]) -> Result<(Rc<FaceSkin>, Laid), Bare> {
        let mut meter = ck_tess::cdt::Meter::start(0.0);
        for k in 0..self.others.len() {
            if self.others[k].0 == i {
                if meter.over(self.others[k].1.pt.len() as u64) {
                    return Err(Bare::Late);
                }
                let l = self.skin.lay_one(b, &self.others[k].1, pts);
                // (it was made for another place, or for a frame that does not hold together)
                if self.skin.coarse_on(b, &self.others[k].1, &l, Made::Elsewhere).map_or(false, |c| fine_enough(self.others[k].2, c)) {
                    let x = self.others.remove(k);
                    let fs = x.1.clone();
                    self.others.insert(0, x);
                    return Ok((fs, l));
                }
            }
        }
        if !ck_tess::cdt::StepScope::take(ONE_FACE) || ck_core::budget::expired() {
            return Err(Bare::Late);
        }
        let (fs, short) = self.skin.remesh(b, self.skin.faces[i].as_ref().ok_or(Bare::Open)?.face)?;
        let fs = Rc::new(fs);
        let l = self.skin.lay_one(b, &fs, pts);
        // (slivers may be turned over in a fresh one too: a rebuild has them)
        let c = self.skin.coarse_on(b, &fs, &l, Made::Here).filter(|c| !short || *c <= COARSEST).ok_or(Bare::Open)?;
        self.others.insert(0, (i, fs.clone(), c));
        self.others.truncate(MOST_OTHERS);
        Ok((fs, l))
    }

    /// Whether faces run into each other at `s`, between two samples of the run `lo..hi`; then the stretch where they do.
    pub fn crossing(&mut self, lo: usize, hi: usize, s: f64) -> Option<(f64, f64)> {
        let i = (lo..hi.max(1) - 1).find(|&i| self.cols[i].s <= s && s <= self.cols[i + 1].s)?;
        let c = self.looked_at(i).unwrap_or_else(|| {
            let c = cross::between(self, lo, hi, i);
            self.clear.push(c);
            c
        });
        c.bad.filter(|b| b.0 < s && s < b.1)
    }

    /// What is known of the stretch between columns `i` and `i + 1`.
    pub fn looked_at(&self, i: usize) -> Option<Clear> {
        let at = (self.cols[i].s, self.cols[i + 1].s);
        self.clear.iter().find(|c| c.at == at).copied()
    }

    /// Spare triangulations and stretches `old` (this group before a sample came in) found meanwhile.
    pub fn keep_from(&mut self, old: &Group) {
        self.others = old.others.clone();
        self.spare = old.spare.clone();
        for c in &old.clear {
            if !self.clear.iter().any(|x| x.at == c.at) {
                self.clear.push(*c);
            }
        }
    }

    /// Every global point at `s`, through the columns `at`.
    pub fn blend(&self, at: (usize, usize), s: f64) -> Vec<Vec3> {
        let cols = &self.cols[at.0..at.1];
        let xs: Vec<f64> = cols.iter().map(|c| c.s).collect();
        let ws = interp::weights(&xs, s);
        let mut out = cols[0].laid.pts.clone();
        for (i, p) in out.iter_mut().enumerate() {
            if self.pt_moving[i] {
                *p = cols.iter().zip(&ws).fold(Vec3::ZERO, |a, (c, w)| a + c.laid.pts[i] * *w);
            }
        }
        out
    }

    pub fn bytes_held(&self) -> usize {
        self.mold.bytes_held() + self.cols.iter().map(|c| c.bytes_held()).sum::<usize>()
    }

    fn window(&mut self, at: (usize, usize)) -> &Window {
        if let Some(i) = self.windows.iter().position(|w| w.at == at) {
            return &self.windows[i];
        }
        let w = Window { at, xs: self.cols[at.0..at.1].iter().map(|c| c.s).collect(), dd: self.dd(at) };
        self.windows.push(w);
        self.windows.last().unwrap()
    }

    /// The largest divided difference of a point over the columns `at`.
    pub fn dd(&self, at: (usize, usize)) -> f64 {
        if let Some(w) = self.windows.iter().find(|w| w.at == at) {
            return w.dd;
        }
        let cols = &self.cols[at.0..at.1];
        let xs: Vec<f64> = cols.iter().map(|c| c.s).collect();
        let cs = interp::dd_coeffs(&xs);
        let mut dd = 0f64;
        for (i, _) in self.pt_moving.iter().enumerate().filter(|(i, m)| **m && !self.slide[*i]) {
            let v = cs.iter().zip(cols).fold(Vec3::ZERO, |v, (c, col)| v + col.laid.pts[i] * *c);
            dd = dd.max(v.len());
        }
        dd
    }

    /// Volume and area of a body in this group's arenas (the faces that never move are integrated once).
    pub fn mass(&mut self, b: &Body) -> (f64, f64) {
        let sum = |b: &Body, moving: bool| {
            let fs: Vec<_> = b.face_ids().enumerate().filter(|(i, _)| self.moving[*i] == moving).map(|(_, f)| f).collect();
            let m = ck_topo::mass::faces_moments(b, &fs, self.about);
            (m.volume, m.area)
        };
        let still = match self.still {
            Some((e, v)) if e == self.epoch => v,
            _ => sum(&self.cols[0].body, false),
        };
        let mv = sum(b, true);
        self.still = Some((self.epoch, still));
        (still.0 + mv.0, still.1 + mv.1)
    }

    /// Do the integrals of [`Group::built_mass`] for the columns `cols` face by face (`ck_topo` remembers them) as long as `go` says so.
    /// True once all are there.
    pub fn measure_built(&mut self, cols: impl Iterator<Item = usize>, go: &mut dyn FnMut() -> bool) -> bool {
        for i in cols.filter(|&i| self.cols[i].mass.get().is_none()).collect::<Vec<_>>() {
            let c = self.cols[i].clone();
            let b = c.raw.body().unwrap_or(&c.body);
            // (about the same point as `mass_props`, so that it finds them)
            let r = ck_topo::mass::ref_point_of(b);
            let fs: Vec<_> = b.lump_ids().flat_map(|l| ck_topo::mass::lump_faces(b, l)).collect();
            let key = (self.epoch, c.s.to_bits());
            let had = self.part.filter(|p| p.0 == key).map_or(0, |p| p.1);
            for (k, &f) in fs.iter().enumerate().skip(had) {
                if !go() {
                    return false;
                }
                ck_topo::mass::faces_moments(b, &[f], r);
                self.part = Some((key, k + 1));
            }
            self.built_mass(i);
        }
        true
    }

    /// Do the integrals of [`Group::mass`] and [`Group::mass_holds`] face by face as long as `go` says so. `had` of them are done;
    /// returns how many are now, and whether that is all.
    pub fn integrate(&self, b: &Body, at: (usize, usize), s: f64, had: usize, go: &mut dyn FnMut() -> bool) -> (usize, bool) {
        let mut near: Vec<&Rc<Column>> = self.cols[at.0..at.1].iter().collect();
        near.sort_by(|x, y| (x.s - s).abs().total_cmp(&(y.s - s).abs()));
        // (the faces that stay are found again at no cost once they are summed)
        let first = (&*self.cols[0].body, false);
        let own = near.iter().take(2).map(|c| (&*c.body, true));
        let all = [first, (b, true)].into_iter().chain(own);
        let todo = all.flat_map(|(b, moving)| b.face_ids().enumerate().filter(move |(i, _)| self.moving[*i] == moving).map(move |(_, f)| (b, f)));
        let mut n = had;
        for (b, f) in todo.skip(had) {
            if !go() {
                return (n, false);
            }
            ck_topo::mass::faces_moments(b, &[f], self.about);
            n += 1;
        }
        (n, true)
    }

    /// Volume and area of the body built for column `i`, integrated whole.
    pub fn built_mass(&self, i: usize) -> (f64, f64) {
        let c = &self.cols[i];
        *c.mass.get_or_init(|| {
            let m = ck_topo::mass::mass_props(c.raw.body().unwrap_or(&c.body));
            (m.volume, m.area)
        })
    }

    /// Area of the triangles of every wire face on column `i`.
    fn flats(&self, i: usize) -> &[f64] {
        let c = &self.cols[i];
        c.flat.get_or_init(|| self.skin.faces.iter().map(|f| f.as_ref().map_or(0.0, |f| flat_area(f, &c.laid.pts))).collect())
    }

    /// What the built samples in columns `at` say of the volume and the area at `s`, where the global points are `pts`.
    ///
    /// The area of a wall that leans is no polynomial, that of its triangles neither, and all of them are cut alike. So the triangles through
    /// `pts` are added up, and only what a round face has over its triangles goes on a polynomial.
    fn told(&self, at: (usize, usize), s: f64, pts: &[Vec3], strict: bool) -> Told {
        let xs: Vec<f64> = self.cols[at.0..at.1].iter().map(|c| c.s).collect();
        let ws = interp::weights(&xs, s);
        let had: Vec<&[f64]> = (at.0..at.1).map(|i| self.flats(i)).collect();
        let m: Vec<(f64, f64)> = (at.0..at.1).zip(&had).map(|(i, h)| { let m = self.built_mass(i); (m.0, m.1 - h.iter().sum::<f64>()) }).collect();
        let (mut flat, mut astray, mut drift) = (0.0, 0.0, 0.0);
        for (i, f) in self.skin.faces.iter().enumerate() {
            let Some(f) = f.as_ref().filter(|_| self.moving[i]) else {
                flat += had[0][i];
                continue;
            };
            let x = flat_area(f, pts);
            flat += x;
            if !f.planar {
                // (triangles that turn over count twice: the face then leaves the course of its samples)
                let d = x - had.iter().zip(&ws).map(|(h, w)| h[i] * w).sum::<f64>();
                (astray, drift) = (astray + d.abs(), drift + d);
            }
        }
        let sum = |k: fn(&(f64, f64)) -> f64| m.iter().zip(&ws).map(|(m, w)| k(m) * w).sum::<f64>();
        let off = |k: fn(&(f64, f64)) -> f64| interp::disagreement(&xs, s, strict, |a, b| dd_of(&xs[a..b], &m[a..b], k));
        Told { volume: sum(|m| m.0), area: flat + sum(|m| m.1), off: (off(|m| m.0), off(|m| m.1)), astray, drift }
    }

    /// Volume and area at `s` on the course of the built ones in columns `lo..hi`, and how far they may be off (relative).
    pub fn course(&self, lo: usize, hi: usize, s: f64, pts: &[Vec3]) -> ((f64, f64), f64) {
        let t = self.told(self.body_window(lo, hi, s).at, s, pts, true);
        // (where they do, the course is the better guess: the frame is integrated, or not proven)
        let area = if t.astray > ON_COURSE * t.area.abs() { t.area - t.drift } else { t.area };
        ((t.volume, area), (t.off.0 / t.volume.abs().max(1e-9)).max((t.off.1 + t.astray) / t.area.abs().max(1e-9)))
    }

    /// Whether the numbers `m` measured for a frame at `s` agree with the built bodies around it: the same way of measuring gives
    /// what a whole integral of the two nearest gives, and `m` is what all of `at` tell.
    pub fn mass_holds(&mut self, at: (usize, usize), s: f64, m: (f64, f64), pts: &[Vec3]) -> bool {
        let near = |x: f64, y: f64, by: f64| (x - y).abs() <= by * y.abs().max(1e-9);
        let mut by: Vec<usize> = (at.0..at.1).collect();
        by.sort_by(|&i, &j| (self.cols[i].s - s).abs().total_cmp(&(self.cols[j].s - s).abs()));
        for &i in by.iter().take(2) {
            let whole = self.built_mass(i);
            let c = self.cols[i].clone();
            if !*c.measures.get_or_init(|| { let own = self.mass(&c.body); near(own.0, whole.0, AGREE) && near(own.1, whole.1, AGREE) }) {
                return false;
            }
        }
        if by.len() < 3 {
            return true;
        }
        let t = self.told(at, s, pts, false);
        let ok = |x: f64, y: f64, off: f64| (x - y).abs() <= COURSE * off + AGREE * x.abs().max(1e-9);
        ok(m.0, t.volume, t.off.0) && ok(m.1, t.area, t.off.1) || self.between(at, s, m, pts)
    }

    /// Whether the numbers `m` measured for a frame are between those of the two samples next to `s`, and so is what they have over the triangles
    /// through `pts`: next to a tangency, where no polynomial tells them. (What round faces have over their triangles is little and no more
    /// than double in between, so an integral that went the wrong way round is seen.)
    fn between(&self, at: (usize, usize), s: f64, m: (f64, f64), pts: &[Vec3]) -> bool {
        let k = self.cols[at.0..at.1].partition_point(|c| c.s < s).clamp(1, at.1 - at.0 - 1) + at.0;
        let add = |a: (f64, f64), b: (f64, f64)| (a.0 + b.0, a.1 + b.1);
        let (x, y) = (self.shells(k - 1).iter().copied().fold((0.0, 0.0), add), self.shells(k).iter().copied().fold((0.0, 0.0), add));
        let still = self.shells(at.0);
        let now = self.skin.faces.iter().enumerate().map(|(i, f)| match f {
            Some(f) if self.moving[i] => (self.cone(f, pts), flat_area(f, pts)),
            _ => still[i],
        }).fold((0.0, 0.0), add);
        let (p, q) = (self.built_mass(k - 1), self.built_mass(k));
        let holds = |x: f64, a: f64, b: f64, by: f64| x >= a.min(b) - (a - b).abs() - by && x <= a.max(b) + (a - b).abs() + by;
        let both = |m: f64, p: f64, q: f64, now: f64, x: f64, y: f64| holds(m, p, q, AGREE * m.abs()) && holds(m - now, p - x, q - y, AGREE * m.abs() + (p - x).abs().max((q - y).abs()));
        both(m.0, p.0, q.0, now.0, x.0, y.0) && both(m.1, p.1, q.1, now.1, x.1, y.1)
    }

    /// Volume of the cone from `about` over the triangles of every face, and their area, on column `i`.
    fn shells(&self, i: usize) -> &[(f64, f64)] {
        let c = &self.cols[i];
        c.shell.get_or_init(|| self.skin.faces.iter().map(|f| f.as_ref().map_or((0.0, 0.0), |f| (self.cone(f, &c.laid.pts), flat_area(f, &c.laid.pts)))).collect())
    }

    /// Volume of the cone from `about` over the triangles of a face.
    fn cone(&self, f: &FaceSkin, pts: &[Vec3]) -> f64 {
        f.tris.iter().map(|t| {
            let [a, b, c] = t.map(|k| pts[f.pt[k as usize] as usize] - self.about);
            a.dot(b.cross(c))
        }).sum::<f64>() / 6.0
    }

    /// Whether every arc and every trim curve of `b` is on the turn on which the samples right below and above `s` have it.
    pub fn on_turn(&self, b: &Body, s: f64) -> bool {
        let up = self.cols.partition_point(|c| c.s < s).clamp(1, self.cols.len().max(2) - 1);
        let (Some(x), Some(y)) = (self.cols.get(up - 1), self.cols.get(up)) else { return true };
        // (a root may be anywhere between the two, but hardly half a turn off them)
        let near = |v: f64, p: f64, q: f64, turn: f64| v > p.min(q) - 0.5 * turn && v < p.max(q) + 0.5 * turn;
        b.edge_ids().filter(|e| self.edge_moves(*e)).all(|e| {
            let (d, p, q) = (b.edge(e), x.body.edge(e), y.body.edge(e));
            let arc = d.curve.period().map_or(true, |t| near(d.t0, p.t0, q.t0, t) && near(d.t1, p.t1, q.t1, t) && (d.t1 - d.t0).abs() <= t * (1.0 + 1e-9));
            arc && b.edge_coedges(e).iter().all(|&c| {
                let (pu, pv) = b.face(b.coedge_face(c)).surface.periods();
                if (pu, pv) == (None, None) {
                    return true;
                }
                let (Some(h), Some(k), Some(l)) = (&b.coedge(c).pcurve, &x.body.coedge(c).pcurve, &y.body.coedge(c).pcurve) else { return true };
                [(d.t0, p.t0, q.t0), (d.t1, p.t1, q.t1)].iter().all(|t| {
                    let (h, k, l) = (h.eval(t.0), k.eval(t.1), l.eval(t.2));
                    pu.map_or(true, |t| near(h.x, k.x, l.x, t)) && pv.map_or(true, |t| near(h.y, k.y, l.y, t))
                })
            })
        })
    }

    pub(crate) fn edge_moves(&self, e: ck_topo::body::EdgeId) -> bool {
        let p0 = self.skin.edge_pt[e.idx()] as usize;
        self.pt_moving[p0..p0 + self.skin.frac[e.idx()].len()].iter().any(|m| *m)
    }

    /// Whether what the triangles through `pts` enclose, and the area of every face, can be right beside the samples in columns `at` (`s` is
    /// between two of them). A curve that takes the wrong way round between ends that are right leaves every edge on its faces: only the size
    /// of what it goes around tells.
    ///
    /// Next to a place where a round wall only touches, sizes go like a root and no polynomial tells them, but they are between those of the
    /// two samples. Where they pass a highest or lowest place they are not, but on a course that the samples agree on. One of the two has to be.
    pub fn encloses(&self, at: (usize, usize), s: f64, pts: &[Vec3]) -> bool {
        let xs: Vec<f64> = self.cols[at.0..at.1].iter().map(|c| c.s).collect();
        if xs.len() < 2 {
            return false;
        }
        let ws = interp::weights(&xs, s);
        let k = xs.partition_point(|x| *x < s).clamp(1, xs.len() - 1);
        let had: Vec<&[(f64, f64)]> = (at.0..at.1).map(|i| self.shells(i)).collect();
        let holds = |x: f64, m: &[f64], by: f64| {
            let (a, b) = (m[k - 1].min(m[k]), m[k - 1].max(m[k]));
            if x >= a - (b - a) - by && x <= b + (b - a) + by {
                return true;
            }
            let p: f64 = m.iter().zip(&ws).map(|(m, w)| m * w).sum();
            (x - p).abs() + interp::disagreement(&xs, s, false, |a, b| interp::dd_coeffs(&xs[a..b]).iter().zip(&m[a..b]).map(|(c, m)| c * m).sum()) <= by
        };
        let mut sums = vec![0.0; had.len()];
        let mut now = 0.0;
        for (i, f) in self.skin.faces.iter().enumerate() {
            had.iter().zip(&mut sums).for_each(|(h, x)| *x += h[i].0);
            let Some(f) = f.as_ref().filter(|_| self.moving[i]) else {
                now += had[0][i].0;
                continue;
            };
            now += self.cone(f, pts);
            let own: Vec<f64> = had.iter().map(|h| h[i].1).collect();
            if !holds(flat_area(f, pts), &own, FACE_OFF * own.iter().copied().fold(0.0, f64::max)) {
                return false;
            }
        }
        let size = sums.iter().map(|x: &f64| x.abs()).fold(0.0, f64::max);
        holds(now, &sums, VOLUME_OFF * size)
    }

    /// Whether the curves of the blended body go through the points of the frame.
    pub fn passes(&self, b: &Body, pts: &[Vec3]) -> bool {
        b.edge_ids().filter(|&e| self.edge_moves(e) && !matches!(b.edge(e).curve, ck_geom::curve::Curve::Line { .. }) && !self.free.iter().any(|f| f.e == e)).all(|e| {
            let (p0, fr) = (self.skin.edge_pt[e.idx()] as usize, &self.skin.frac[e.idx()]);
            let (ed, n) = (b.edge(e), fr.len());
            let long: f64 = pts[p0..p0 + n].windows(2).map(|w| (w[1] - w[0]).len()).sum();
            n < 3 || [n / 3, n / 2, 2 * n / 3].iter().all(|&k| (ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * fr[k]) - pts[p0 + k]).len() <= PASSES * long)
        })
    }

    /// The best columns (within `lo..hi`) for `s`: the fewest whose disagreement is below `good`, else the closest agreement.
    /// The second value is that disagreement (mm), infinite with fewer than three samples.
    pub fn pick(&mut self, lo: usize, hi: usize, s: f64, good: f64) -> (Window, f64) {
        let xs: Vec<f64> = self.cols.iter().map(|c| c.s).collect();
        let mut best: Option<(Window, f64)> = None;
        for m in 3..=(hi - lo).min(MAX_WINDOW) {
            let at = interp::window(&xs, lo, hi, s, m);
            let w = self.window(at).clone();
            let e = (LAST_DIGITS * interp::amplifies(&w.xs, s)).max(interp::disagreement(&w.xs, s, false, |a, b| self.window((at.0 + a, at.0 + b)).dd));
            if best.as_ref().map_or(true, |b| e < b.1 || b.1.is_infinite()) {
                best = Some((w, e));
            }
            if e <= good {
                break;
            }
        }
        best.unwrap_or_else(|| {
            let at = interp::window(&xs, lo, hi, s, 2);
            (Window { at, xs: xs[at.0..at.1].to_vec(), dd: 0.0 }, f64::INFINITY)
        })
    }

    /// The station-form curves that move, or lie on a face that does.
    pub fn free_moving(&self) -> Vec<Free> {
        let b = &self.cols[0].body;
        let mut moves = vec![false; b.faces.len()];
        b.face_ids().enumerate().for_each(|(i, f)| moves[f.idx()] = self.moving[i]);
        self.free.iter().filter(|f| f.c.iter().any(|c| moves[b.coedge_face(*c).idx()])).cloned().collect()
    }

    /// Whether a rebuild cut a curve elsewhere than the first one.
    pub fn strays(&self) -> bool {
        self.cols.iter().any(|c| c.cast.strays)
    }

    /// Put the blended points of the station-form curves on the faces of the blended body. False when one does not go: the curve
    /// is no longer where the samples say.
    pub fn polish(&self, b: &Body, at: (usize, usize), s: f64, pts: &mut [Vec3]) -> bool {
        let cols = &self.cols[at.0..at.1];
        let xs: Vec<f64> = cols.iter().map(|c| c.s).collect();
        let ws = interp::weights(&xs, s);
        let was = |i: usize| cols.iter().zip(&ws).fold(Vec3::ZERO, |a, (c, w)| a + c.laid.pts[i] * *w);
        // the corners that only cut a curve go on both faces first, and both pieces end there
        let mut moved: Vec<(u32, Vec3)> = vec![];
        for f in &self.free {
            let (p0, ed) = (self.skin.edge_pt[f.e.idx()] as usize, b.edge(f.e));
            for (v, i) in [(ed.v0, p0), (ed.v1, p0 + self.skin.frac[f.e.idx()].len() - 1)].into_iter().zip(f.cut).filter(|x| x.1).map(|x| x.0) {
                let p = match moved.iter().find(|m| m.0 == v.0) {
                    Some(m) => m.1,
                    None => {
                        let s = f.c.map(|c| &b.face(b.coedge_face(c)).surface);
                        let Some((p, _)) = conform::on_both(s[0], s[1], pts[v.idx()], &mut [None, None]) else { return false };
                        moved.push((v.0, p));
                        p
                    }
                };
                (pts[v.idx()], pts[i]) = (p, p);
            }
        }
        for f in &self.free {
            let p0 = self.skin.edge_pt[f.e.idx()] as usize;
            let fr = &self.skin.frac[f.e.idx()];
            let r = p0..p0 + fr.len();
            if !r.clone().any(|i| self.pt_moving[i]) {
                continue;
            }
            let faces = f.c.map(|c| &b.face(b.coedge_face(c)).surface);
            let mut hint = [None, None];
            if !f.loose {
                // (the ends were placed on their own: the points between go along)
                let (a, z) = (pts[r.start] - was(r.start), pts[r.end - 1] - was(r.end - 1));
                if a.len().max(z.len()) > 0.0 {
                    for (i, k) in (r.start + 1..r.end - 1).zip(&fr[1..]) {
                        pts[i] = pts[i] + a + (z - a) * *k;
                    }
                }
            }
            let len: f64 = pts[r.clone()].windows(2).map(|w| (w[1] - w[0]).len()).sum();
            let ends = usize::from(!f.loose);
            for i in r.start + ends..r.end - ends {
                let Some((q, _)) = conform::on_both(faces[0], faces[1], pts[i], &mut hint) else { return false };
                if (q - pts[i]).len() > 0.05 * len {
                    return false;
                }
                pts[i] = q;
            }
            // still one after the other along the curve
            let p = &pts[r];
            if p.windows(3).any(|w| (w[1] - w[0]).dot(w[2] - w[1]) < 0.0 && fr.len() > 4) {
                return false;
            }
            if f.loose {
                let v = p[0];
                pts[b.edge(f.e).v0.idx()] = v;
            }
        }
        true
    }

    /// The columns a body at `s` is blended from: as many as there are, as a number that is straight loses nothing by it and one
    /// that is not gains.
    pub fn body_window(&self, lo: usize, hi: usize, s: f64) -> Window {
        let xs: Vec<f64> = self.cols.iter().map(|c| c.s).collect();
        // (samples close together and `s` far off: fewer of them carry less of their last digits there)
        let at = (3..=MAX_WINDOW).rev().map(|m| interp::window(&xs, lo, hi, s, m)).find(|at| interp::amplifies(&xs[at.0..at.1], s) <= AMPLIFIES);
        let at = at.unwrap_or_else(|| interp::window(&xs, lo, hi, s, 3));
        Window { at, xs: xs[at.0..at.1].to_vec(), dd: 0.0 }
    }

    /// The columns the body at `s` is blended from: those of [`Group::body_window`] when they tell the points where the window `w` does, by which
    /// the frame is judged; else `w` itself. (Farther off things may go another way, with one structure all along.)
    fn one_course(&self, lo: usize, hi: usize, w: &Window, s: f64) -> Window {
        let far = self.body_window(lo, hi, s);
        if far.at == w.at {
            return far;
        }
        let of = |w: &Window| { let c = &self.cols[w.at.0..w.at.1]; (c, interp::weights(&w.xs, s)) };
        let ((c, u), (d, v)) = (of(&far), of(w));
        let sum = |c: &[Rc<Column>], w: &[f64], i: usize| c.iter().zip(w).fold(Vec3::ZERO, |a, (c, w)| a + c.laid.pts[i] * *w);
        let same = self.pt_moving.iter().enumerate().filter(|(i, m)| **m && !self.slide[*i]).all(|(i, _)| (sum(c, &u, i) - sum(d, &v, i)).len() <= crate::path::PROVEN);
        if same { far } else { w.clone() }
    }

    /// The body between the samples around `s` in `lo..hi`, judged by the window `w`; `pts` (blended) are put in their final place with it.
    pub fn body_at(&self, lo: usize, hi: usize, w: &Window, s: f64, pts: &mut [Vec3]) -> Result<Body, String> {
        let w = self.one_course(lo, hi, w, s);
        let ws = interp::weights(&w.xs, s);
        let cols = &self.cols[w.at.0..w.at.1];
        let mut z = self.bytes.clone();
        for (i, &p) in self.marks.iter().enumerate() {
            let a = cols[0].floats[i];
            let v = if cols.iter().all(|c| c.floats[i] == a) { a } else { cols.iter().zip(&ws).map(|(c, w)| c.floats[i] * w).sum() };
            z[p as usize..p as usize + 8].copy_from_slice(&v.to_le_bytes());
        }
        let mut b = codec::decode(&z)?;
        if !crate::check::sound(&b) {
            return Err("its curves are out of order".into());
        }
        let from: Vec<(&Body, &Laid, f64)> = cols.iter().zip(&ws).map(|(c, w)| (&*c.body, &c.laid, *w)).collect();
        for (v, _) in &self.bent.idle {
            // (a polynomial would add up the noise)
            let k = cols.partition_point(|c| c.s < s).clamp(1, cols.len() - 1);
            let (c, d) = (&cols[k - 1], &cols[k]);
            let [p, q] = [c, d].map(|c| c.laid.pts[v.idx()]);
            pts[v.idx()] = p + (q - p) * ((s - c.s) / (d.s - c.s));
        }
        let up = self.cols.partition_point(|c| c.s < s);
        let near = up.checked_sub(1).and_then(|i| { let y = self.cols.get(up)?; let x = &self.cols[i]; Some([(&*x.body, &x.laid), (&*y.body, &y.laid)]) });
        if !self.bent.settle(&mut b, &self.skin, &from, near, s, pts) {
            return Err("a corner finds no place".into());
        }
        if !crate::check::sound(&b) {
            return Err("its curves are out of order".into());
        }
        Ok(b)
    }
}

/// Most spare triangulations kept.
const MOST_OTHERS: usize = 64;

/// Most samples one polynomial goes through.
pub const MAX_WINDOW: usize = 7;
