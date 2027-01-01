//! One drag: its samples, and the frames between them.

use crate::twins;
use crate::group::{Column, Group, Raw, Window};
use crate::mold::Mold;
use crate::skin::{Bare, FaceSkin, Laid};
use crate::take::Take;
use crate::{canon, check, conform, interp};
use ck_geom::Vec3;
use ck_topo::body::Body;
use std::rc::Rc;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// The built body at this very `s`.
    Exact,
    /// Blended.
    Replay,
    /// No sample to show.
    None,
}

#[derive(Clone, Copy, Debug)]
pub struct SampleInfo {
    pub s: f64,
    pub group: usize,
    pub topo: u64,
}

#[derive(Clone)]
pub(crate) struct Sample {
    pub s: f64,
    pub group: usize,
    /// Features that reported an error, in order: another list means another document state.
    pub errors: String,
    /// The original body (its own arenas), for `export`.
    pub raw: Rc<Raw>,
}

/// Display buffers of the faces and edges that changed, laid out like the regen reply's.
#[derive(Default, Clone)]
pub struct FrameMesh {
    /// Everything is here: the caller drops what it had.
    pub full: bool,
    pub faces: Vec<u32>,
    pub tris: Vec<u32>,
    pub positions: Vec<f32>,
    pub normals: Vec<f32>,
    pub mids: Vec<f32>,
    pub tri_face: Vec<i32>,
    pub sils: Vec<u32>,
    pub silhouette: Vec<f32>,
    pub edges: Vec<u32>,
    pub edge_pts: Vec<u32>,
    pub edge_xyz: Vec<f32>,
    /// Faces meshed afresh because their old triangles turned over, and those for which that failed.
    pub fresh: u32,
    pub folded: u32,
}

#[derive(Clone)]
pub struct Frame {
    pub no: u64,
    pub kind: Kind,
    pub proven: bool,
    /// Largest distance of any point from the real body, as far as the samples tell (mm); infinite when they do not.
    pub err: f64,
    pub why: Option<&'static str>,
    pub topo: u64,
    pub group: usize,
    pub mesh: Option<FrameMesh>,
    pub volume: f64,
    pub area: f64,
    pub body: Option<Rc<Body>>,
}

/// A frame counts as proven up to this disagreement (mm).
pub const PROVEN: f64 = 1e-6;
/// Steps (`ck_tess::cdt::StepScope`) the faces of one frame may be meshed afresh with, all together: past it there is no picture.
/// The clock is asked too, for work that is not counted in steps.
const FRAME_STEPS: u64 = 500_000;
/// Those for a mesh of all faces of its own: it is made once and laid on the frames after it (7,800 triangles took 570,000 and 11 ms).
const WHOLE_STEPS: u64 = 2_000_000;
const FRAME_MS: f64 = 60.0;

#[derive(Clone, Default)]
pub struct Path {
    pub(crate) samples: Vec<Sample>,
    /// Built next to a sample and left out: (its place, that sample's).
    beside: Vec<(f64, f64)>,
    pub groups: Vec<Group>,
    /// Counts the samples taken.
    pub(crate) taken: u64,
    /// Places that would be proven or not, by all that decides it.
    proofs: Vec<(u64, bool)>,
    /// Changes of structure computed so far (see `change`).
    pub(crate) changes: Vec<(u64, Option<crate::change::Change>)>,
    epoch: u64,
    frame: u64,
    /// The last frame between samples and what it was made from: asked again for the same place, only what is new is done.
    last: Option<Rc<Last>>,
    /// How many faces are integrated for it.
    measured: Option<((u64, u64), usize)>,
    /// The last frames sent: (number, group, epoch, s).
    sent: Vec<(u64, usize, u64, f64)>,
}

#[derive(Clone)]
struct Last {
    /// Samples taken when it was made, and its place.
    key: (u64, u64),
    fr: Frame,
    w: Window,
    pts: Vec<Vec3>,
    run: (usize, usize),
}

/// What a frame is computed from.
struct Plan {
    group: usize,
    /// Column range of the run around `s`.
    run: (usize, usize),
    inside: bool,
}

/// The body blended for `s` from the columns around it (`run`), judged by the window `w`, and why it cannot be trusted. Everything that looks at
/// the frame itself is here, so that a picture and the question for samples judge alike, whoever asks and in whatever order.
fn judged(g: &Group, run: (usize, usize), w: &Window, s: f64, inside: bool, pts: &mut [Vec3]) -> (Option<Body>, Option<&'static str>) {
    let mut b = match g.body_at(run.0, run.1, w, s, pts) {
        Ok(b) => b,
        Err(_) => return (None, Some("the blended body is broken")),
    };
    let mut why = if g.polish(&b, w.at, s, pts) { check::body(g, w.at, &b, pts) } else { Some("a curve leaves its faces") };
    if why.is_none() && !conform::resolve(&mut b, &g.free_moving()) {
        why = Some("a curve leaves its faces");
    }
    // (beyond the samples there is nothing to compare with, and nothing is proven)
    if why.is_none() && inside {
        if !g.on_turn(&b, s) || !g.forward(w.at, s, pts) || !g.passes(&b, pts) {
            why = Some("the blended body is broken");
        } else if !g.encloses(w.at, s, pts) {
            why = Some("the volume does not follow the samples");
        }
    }
    (Some(b), why)
}

impl Path {
    pub fn samples(&self) -> Vec<SampleInfo> {
        self.samples.iter().map(|x| SampleInfo { s: x.s, group: x.group, topo: self.groups[x.group].topo }).collect()
    }

    /// Volume and area of the body built at `s`.
    pub fn measured(&self, s: f64) -> Option<(f64, f64)> {
        let s = self.stands(s);
        let x = self.samples.iter().find(|x| same(x.s, s))?;
        let g = &self.groups[x.group];
        let i = g.cols.iter().position(|c| c.s == x.s)?;
        Some(g.built_mass(i))
    }

    pub fn bytes(&self) -> usize {
        self.groups.iter().map(|g| g.bytes_held()).sum::<usize>() + self.samples.iter().map(|x| x.raw.bytes_held()).sum::<usize>()
    }

    /// Take the body built at `s`. Returns its structure hash.
    pub fn add(&mut self, s: f64, body: Rc<Body>, errors: &str) -> u64 {
        self.add_measured(s, body, errors, None)
    }

    /// [`Path::add`] for a body whose volume and area are known already.
    pub fn add_measured(&mut self, s: f64, body: Rc<Body>, errors: &str, mass: Option<(f64, f64)>) -> u64 {
        // (a body that was built always has a structure)
        Take::of(s, body, errors, mass).finish(self).unwrap_or(0)
    }

    pub(crate) fn has(&self, s: f64) -> bool {
        self.samples.iter().any(|x| same(x.s, s)) || self.beside.iter().any(|x| same(x.0, s))
    }

    /// Whether a sample of structure `topo` is there so close to `s` that a second one says nothing new: what differs is the
    /// last digits, and a fit through both would divide them by that distance. `s` is then answered by that sample.
    pub(crate) fn beside(&mut self, s: f64, topo: u64) -> bool {
        let Some(x) = self.samples.iter().find(|x| (x.s - s).abs() <= BESIDE && self.groups[x.group].topo == topo) else { return false };
        self.beside.push((s, x.s));
        true
    }

    /// `s`, or the sample that stands for the one built there.
    pub(crate) fn stands(&self, s: f64) -> f64 {
        self.beside.iter().find(|x| same(x.0, s)).map_or(s, |x| x.1)
    }

    /// Put a finished column in group `home`, or in a new one of `mold`. Returns the group.
    pub(crate) fn join(&mut self, home: Option<usize>, mold: &Rc<Mold>, given: bool, col: Rc<Column>, errors: &str) -> usize {
        let s = col.s;
        let raw = col.raw.clone();
        let mut epoch = self.epoch;
        let group = match home {
            Some(i) => {
                self.groups[i].add(col, &mut epoch);
                i
            }
            None => {
                epoch += 1;
                self.groups.push(Group::new(epoch, mold.clone(), given, col));
                self.groups.len() - 1
            }
        };
        self.epoch = epoch;
        self.taken += 1;
        let at = self.samples.iter().position(|x| x.s > s).unwrap_or(self.samples.len());
        self.samples.insert(at, Sample { s, group, errors: errors.to_string(), raw });
        group
    }

    /// Become `next` (this path with one more sample), with what was shown and found meanwhile.
    pub(crate) fn become_next(&mut self, mut next: Path) {
        for (g, old) in next.groups.iter_mut().zip(&self.groups) {
            g.keep_from(old);
        }
        next.frame = self.frame;
        next.beside = std::mem::take(&mut self.beside);
        next.sent = std::mem::take(&mut self.sent);
        next.proofs = std::mem::take(&mut self.proofs);
        next.changes = std::mem::take(&mut self.changes);
        *self = next;
    }

    /// The run of samples of one structure that holds sample `i`, as a column range of its group.
    pub(crate) fn run(&self, i: usize) -> (usize, usize) {
        let g = self.samples[i].group;
        let mut a = i;
        while a > 0 && self.samples[a - 1].group == g {
            a -= 1;
        }
        let mut b = i + 1;
        while b < self.samples.len() && self.samples[b].group == g {
            b += 1;
        }
        let cols = &self.groups[g].cols;
        if b - a < 3 {
            // too few here: the same structure on the far side of a change bears witness too (its numbers go on or disagree)
            return (0, cols.len());
        }
        let lo = cols.iter().position(|c| c.s == self.samples[a].s).unwrap_or(0);
        (lo, lo + (b - a))
    }

    fn plans(&self, s: f64) -> Vec<Plan> {
        let hi = self.samples.iter().position(|x| x.s >= s);
        let lo = self.samples.iter().rposition(|x| x.s <= s);
        let plan = |i: usize, inside: bool| Plan { group: self.samples[i].group, run: self.run(i), inside };
        match (lo, hi) {
            (Some(a), Some(b)) if self.samples[a].group == self.samples[b].group => vec![plan(a, true)],
            (Some(a), Some(b)) => {
                // the structure changes somewhere in between: the nearer side first, but a side with a single sample (things that
                // lie flush there and nowhere else) cannot move at all
                let few = |i: usize| self.groups[self.samples[i].group].cols.len() < 2;
                let near_a = if few(a) == few(b) { s - self.samples[a].s <= self.samples[b].s - s } else { few(b) };
                if near_a { vec![plan(a, false), plan(b, false)] } else { vec![plan(b, false), plan(a, false)] }
            }
            (Some(a), None) => vec![plan(a, false)],
            (None, Some(b)) => vec![plan(b, false)],
            (None, None) => vec![],
        }
    }

    /// Whether a frame at `s` would be proven by the samples there are.
    pub fn would_prove(&mut self, s: f64) -> bool {
        let p = self.plans(s);
        let Some(p) = p.first().filter(|p| p.inside) else { return false };
        if self.lost(p.group) {
            return false;
        }
        let g = &mut self.groups[p.group];
        let (w, err) = g.pick(p.run.0, p.run.1, s, 0.1 * PROVEN);
        if !(err <= PROVEN) || g.crossing(p.run.0, p.run.1, s).is_some() {
            return false;
        }
        // (what the rest looks at: the same again gives the same)
        let mut key: Vec<u64> = vec![p.group as u64, g.epoch, s.to_bits(), g.bent.sum()];
        key.extend(w.xs.iter().map(|x| x.to_bits()));
        key.extend(g.body_window(p.run.0, p.run.1, s).xs.iter().map(|x| x.to_bits()));
        let key = canon::hash(&key.iter().flat_map(|k| k.to_le_bytes()).collect::<Vec<_>>());
        if let Some(x) = self.proofs.iter().find(|x| x.0 == key) {
            return x.1;
        }
        let mut pts = g.blend(w.at, s);
        let (b, why) = judged(g, p.run, &w, s, true, &mut pts);
        let ok = why.is_none() && !(g.strays() && b.map_or(false, |b| twins::any(&b, &g.free, &g.twins)));
        if self.proofs.len() >= 256 {
            self.proofs.remove(0);
        }
        self.proofs.push((key, ok));
        ok
    }

    /// Whether the samples of this group failed where the one nearest to 0 did not. A feature that is missing on two samples may be there between them.
    fn lost(&self, group: usize) -> bool {
        let Some(start) = self.samples.iter().min_by(|a, b| (a.s.abs(), a.s).partial_cmp(&(b.s.abs(), b.s)).unwrap_or(std::cmp::Ordering::Equal)) else { return false };
        self.samples.iter().filter(|x| x.group == group).any(|x| x.errors.split(';').any(|e| !e.is_empty() && !start.errors.split(';').any(|o| o == e)))
    }

    /// The blended body at `s` with all that decides whether it is proven, but no picture and no volume.
    fn blended(&mut self, s: f64) -> Option<Rc<Last>> {
        let key = (self.taken, s.to_bits());
        if let Some(l) = self.last.as_ref().filter(|l| l.key == key) {
            return Some(l.clone());
        }
        // the first candidate whose checks pass, else the first there is
        let plans = self.plans(s);
        let mut first: Option<(Frame, Window, Vec<Vec3>, (usize, usize))> = None;
        for p in plans {
            let lost = self.lost(p.group);
            let g = &mut self.groups[p.group];
            let (w, err) = g.pick(p.run.0, p.run.1, s, 0.1 * PROVEN);
            let mut pts = g.blend(w.at, s);
            let mut fr = Frame { no: 0, kind: Kind::Replay, proven: false, err, why: None, topo: g.topo, group: p.group, mesh: None, volume: 0.0, area: 0.0, body: None };
            let (body, mut why) = judged(g, p.run, &w, s, p.inside, &mut pts);
            fr.body = body.map(Rc::new);
            if why.is_none() && p.inside && g.crossing(p.run.0, p.run.1, s).is_some() {
                why = Some("faces run into each other");
            }
            if why.is_none() && self.samples.iter().any(|x| x.group == p.group && x.errors.contains("sheets;")) {
                why = Some("surface bodies are not blended");
            }
            if why.is_none() && lost {
                why = Some("a feature failed here");
            }
            if why.is_none() && !p.inside {
                why = Some("the structure changes near here");
            } else if why.is_none() && !(err <= PROVEN) {
                why = Some(if w.xs.len() < 3 { "no third sample" } else if err.is_infinite() { "the samples lie evenly" } else { "the samples disagree" });
            }
            if why.is_none() && g.strays() && fr.body.as_ref().map_or(false, |b| twins::any(b, &g.free, &g.twins)) {
                why = Some("two faces may swap their names");
            }
            let ok = why.is_none();
            let usable = matches!(why, None | Some("the structure changes near here"));
            fr.proven = ok;
            fr.why = why;
            if usable || first.is_none() {
                first = Some((fr, w, pts, p.run));
            }
            if usable {
                break;
            }
        }
        let (fr, w, pts, run) = first?;
        self.last = Some(Rc::new(Last { key, fr, w, pts, run }));
        self.last.clone()
    }

    /// Integrate what the volume and area at `s` need, a face at a time as long as `go` says so: false when something is left, and
    /// asking again gets further. Once true, a frame with `props` has nothing long left to do.
    pub fn measure(&mut self, s: f64, go: &mut dyn FnMut() -> bool) -> bool {
        if !s.is_finite() || self.has(s) {
            return true;
        }
        let Some(l) = self.blended(s) else { return true };
        let g = &mut self.groups[l.fr.group];
        let at = g.body_window(l.run.0, l.run.1, s).at;
        if !g.measure_built((at.0..at.1).chain(l.w.at.0..l.w.at.1), go) {
            return false;
        }
        if !l.fr.proven || g.course(l.run.0, l.run.1, s, &l.pts).1 <= crate::group::ON_COURSE {
            return true;
        }
        let had = self.measured.filter(|m| m.0 == l.key).map_or(0, |m| m.1);
        let (n, done) = g.integrate(l.fr.body.as_ref().unwrap(), l.w.at, s, had, go);
        self.measured = Some((l.key, n));
        done
    }

    /// Volume and area at `s` as the built samples around it tell them, without an integral of the frame, and how far off they may be
    /// (relative); None as long as a built sample is not measured.
    pub fn course(&mut self, s: f64) -> Option<(f64, f64, f64)> {
        let l = self.last.as_ref().filter(|l| l.key == (self.taken, s.to_bits()))?;
        let g = &self.groups[l.fr.group];
        let at = g.body_window(l.run.0, l.run.1, s).at;
        if g.cols[at.0..at.1].iter().any(|c| c.mass.get().is_none()) {
            return None;
        }
        let ((v, a), off) = g.course(l.run.0, l.run.1, s, &l.pts);
        off.is_finite().then_some((v, a, off))
    }

    /// The body and mesh at `s`. `since`: the last frame the caller holds, so only what changed after it is sent.
    pub fn frame(&mut self, s: f64, mesh: bool, since: Option<u64>, props: bool) -> Frame {
        self.frame += 1;
        let no = self.frame;
        let mut out = Frame { no, kind: Kind::None, proven: false, err: f64::INFINITY, why: Some("no sample"), topo: 0, group: 0, mesh: None, volume: 0.0, area: 0.0, body: None };
        if !s.is_finite() {
            return out;
        }
        let s = self.stands(s);
        if let Some(x) = self.samples.iter().find(|x| same(x.s, s)) {
            let gi = x.group;
            let g = &mut self.groups[gi];
            let ci = g.cols.iter().position(|c| c.s == x.s).unwrap_or(0);
            let c = &g.cols[ci];
            out.kind = Kind::Exact;
            // (surface bodies are not in a sample: what is shown would lack them)
            out.proven = !x.errors.contains("sheets;");
            out.err = 0.0;
            out.why = (!out.proven).then_some("surface bodies are not blended");
            out.topo = g.topo;
            out.group = gi;
            // (in the order the mesh has its faces in)
            out.body = Some(c.body.clone());
            if props {
                (out.volume, out.area) = g.built_mass(ci);
            }
            if mesh {
                let body = Some(self.groups[gi].cols[ci].body.clone());
                let w = Window { at: (ci, ci + 1), xs: vec![s], dd: 0.0 };
                out.mesh = self.emit(gi, &w, s, since, no, None, &body, true);
                if out.proven && out.mesh.as_ref().map_or(true, |m| m.folded > 0) {
                    (out.proven, out.why) = (false, Some("a face has no triangles"));
                }
            }
            return out;
        }
        let Some(l) = self.blended(s) else { return out };
        let mut fr = Frame { no, ..l.fr.clone() };
        if props {
            let g = &mut self.groups[fr.group];
            // (a proven frame off the course of the built volumes is integrated; one that is not proven gets the course)
            let ((v, a), off) = g.course(l.run.0, l.run.1, s, &l.pts);
            (fr.volume, fr.area) = (v, a);
            if let Some(b) = fr.body.as_ref().filter(|_| fr.proven && !(off <= crate::group::ON_COURSE)) {
                (fr.volume, fr.area) = g.mass(b);
                if fr.proven && !g.mass_holds(l.w.at, s, (fr.volume, fr.area), &l.pts) {
                    fr.proven = false;
                    fr.why = Some("the volume does not follow the samples");
                }
            }
        }
        // (a body with an edge that is gone is no body: nothing to show)
        if mesh && fr.why != Some("an edge vanishes") {
            let body = fr.body.clone();
            // (a body that does not hold together is shown as it comes)
            let holds = matches!(fr.why, None | Some("the structure changes near here" | "no third sample" | "the samples lie evenly" | "the samples disagree"));
            let m = self.emit(fr.group, &l.w, s, since, no, Some(l.pts.clone()), &body, holds);
            if m.as_ref().map_or(true, |m| m.folded > 0) && fr.proven {
                // (the numbers are right, the picture is not)
                fr.proven = false;
                fr.why = Some("a face has no triangles");
            }
            fr.mesh = m;
        }
        fr
    }

    /// None when the picture would take too long ([`FRAME_STEPS`]).
    fn emit(&mut self, gi: usize, w: &Window, s: f64, since: Option<u64>, no: u64, pts: Option<Vec<Vec3>>, body: &Option<Rc<Body>>, holds: bool) -> Option<FrameMesh> {
        let g = &mut self.groups[gi];
        let old = since.and_then(|n| self.sent.iter().find(|x| x.0 == n)).filter(|x| x.1 == gi && x.2 == g.epoch).copied();
        let pts = pts.unwrap_or_else(|| g.blend(w.at, s));
        // (`sent` does not learn of it: the frame after it has nothing in common with it and comes whole)
        let own = |g: &mut Group, b: &Body| {
            let _steps = ck_tess::cdt::StepScope::start(WHOLE_STEPS);
            let _time = ck_core::budget::Scope::start(ck_core::budget::Which::Feature, Some(FRAME_MS));
            g.spare_for(b).map(|(x, l)| x.picture(&l))
        };
        let whole = body.as_deref().filter(|_| holds);
        let shown = whole.map_or(true, |b| g.shows(w.at, s, b, &pts));
        if let Some(b) = whole.filter(|_| !shown) {
            match own(g, b) {
                Ok(m) => return Some(m),
                Err(Bare::Late) => return None,
                Err(Bare::Open) => (),
            }
        }
        let mut m = match old {
            Some(o) if o.3 == s => FrameMesh::default(),
            _ => g.buffers(w, s, &pts, old.is_none(), body.as_deref())?,
        };
        if !shown {
            m.folded += 1;
        } else if let Some(b) = whole.filter(|_| m.folded > 0) {
            // (points of the mold's rims that do not do for one face do in a mesh of its own)
            if let Ok(m) = own(g, b) {
                return Some(m);
            }
        }
        self.sent.push((no, gi, g.epoch, s));
        if self.sent.len() > 16 {
            self.sent.remove(0);
        }
        Some(m)
    }
}

/// Two samples of one structure closer than this (mm or degrees) count as one: far below what a picture or a volume shows, and
/// far enough that the last digits of two samples further apart than this do no harm (wrong frames were seen up to 3e-8).
const BESIDE: f64 = 3e-7;

pub(crate) fn same(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-12 * (1.0 + a.abs())
}

impl Group {
    fn buffers(&mut self, w: &Window, s: f64, pts: &[Vec3], full: bool, body: Option<&Body>) -> Option<FrameMesh> {
        let ws = interp::weights(&w.xs, s);
        let wf: Vec<f32> = ws.iter().map(|&x| x as f32).collect();
        let mut m = FrameMesh { full, ..FrameMesh::default() };
        let mut nrm: Vec<Vec3> = vec![];
        let mut again = vec![];
        let mold = self.mold.clone();
        for (i, fs) in mold.skin.faces.iter().enumerate() {
            let Some(fs) = fs else { continue };
            if !full && !self.moving[i] {
                continue;
            }
            // (a face that stands still is the same on every column)
            let cols = &self.cols[if self.moving[i] { w.at.0..w.at.1 } else { 0..1 }];
            let still = [1.0];
            let ws = if self.moving[i] { &ws[..] } else { &still };
            nrm.clear();
            nrm.extend((fs.v0..fs.v0 + fs.pt.len()).map(|k| {
                if self.moving[i] {
                    cols.iter().zip(ws).fold(Vec3::ZERO, |a, (c, w)| a + c.laid.nrm[k] * *w).normalize()
                } else {
                    cols[0].laid.nrm[k]
                }
            }));
            if self.moving[i] && (check::folded(fs, pts, &nrm) || fs.planar && body.map_or(false, |b| !mold.skin.fills(b, fs, pts))) {
                again.push(i);
                continue;
            }
            m.open(i, fs);
            fs.tris.iter().for_each(|t| t.iter().for_each(|&k| m.corner(pts[fs.pt[k as usize] as usize], nrm[k as usize])));
            for t in fs.t0..fs.t0 + fs.tris.len() {
                let mut v = [0f32; 9];
                if !fs.planar {
                    if self.moving[i] {
                        for (c, w) in cols.iter().zip(&wf) {
                            for k in 0..9 {
                                v[k] += c.laid.mids[t][k] * w;
                            }
                        }
                    } else {
                        v = cols[0].laid.mids[t];
                    }
                }
                m.mids.extend(v);
            }
            for (j, r) in fs.sil.iter().enumerate() {
                let mut v = [0f32; 6];
                if self.moving[i] {
                    for (c, w) in cols.iter().zip(&wf) {
                        for k in 0..6 {
                            v[k] += c.laid.sil[fs.sil0 + j][k] * w;
                        }
                    }
                } else {
                    v = cols[0].laid.sil[fs.sil0 + j];
                }
                m.side(fs, r, pts, v);
            }
        }
        // faces whose triangles turned over get others
        if !again.is_empty() {
            // (all of them together within a frame's time)
            let _steps = ck_tess::cdt::StepScope::start(FRAME_STEPS);
            let _time = ck_core::budget::Scope::start(ck_core::budget::Which::Feature, Some(FRAME_MS));
            for i in again {
                let l = match body.map(|b| self.cover(i, b, pts)) {
                    Some(Err(Bare::Late)) => return None,
                    l => l.and_then(|l| l.ok()),
                };
                m.fresh += l.is_some() as u32;
                m.folded += l.is_none() as u32;
                let (fs, l) = l.unwrap_or_else(|| {
                    let fs = self.skin.faces[i].as_ref().unwrap();
                    let c = &self.cols[w.at.0].laid;
                    let own = Laid { pts: pts.to_vec(), uv: vec![], nrm: c.nrm[fs.v0..fs.v0 + fs.pt.len()].to_vec(), mids: c.mids[fs.t0..fs.t0 + fs.tris.len()].to_vec(), sil: c.sil[fs.sil0..fs.sil0 + fs.sil.len()].to_vec() };
                    (Rc::new(fs.clone()), own)
                });
                m.open(i, &fs);
                fs.tris.iter().for_each(|t| t.iter().for_each(|&k| m.corner(l.pts[fs.pt[k as usize] as usize], l.nrm[k as usize])));
                m.mids.extend(l.mids.iter().flatten());
                fs.sil.iter().zip(&l.sil).for_each(|(r, v)| m.side(&fs, r, &l.pts, *v));
            }
        }
        for (i, e) in self.skin.edges.iter().enumerate() {
            if !full && !self.edge_moving[i] {
                continue;
            }
            m.edge(i, e.pts.iter().map(|&p| pts[p as usize]));
        }
        Some(m)
    }
}

impl FrameMesh {
    pub(crate) fn edge(&mut self, i: usize, pts: impl ExactSizeIterator<Item = Vec3>) {
        self.edges.push(i as u32);
        self.edge_pts.push(pts.len() as u32);
        pts.for_each(|p| self.edge_xyz.extend([p.x as f32, p.y as f32, p.z as f32]));
    }

    pub(crate) fn open(&mut self, i: usize, fs: &FaceSkin) {
        self.faces.push(i as u32);
        self.tris.push(fs.tris.len() as u32);
        self.sils.push(fs.sil.len() as u32);
        self.tri_face.resize(self.tri_face.len() + fs.tris.len(), i as i32);
    }

    pub(crate) fn corner(&mut self, p: Vec3, n: Vec3) {
        self.positions.extend([p.x as f32, p.y as f32, p.z as f32]);
        self.normals.extend([n.x as f32, n.y as f32, n.z as f32]);
    }

    pub(crate) fn side(&mut self, fs: &FaceSkin, &(_, t, k): &(u32, u32, u8), pts: &[Vec3], n: [f32; 6]) {
        let tr = fs.tris[t as usize];
        for q in [tr[k as usize], tr[(k as usize + 1) % 3]] {
            let p = pts[fs.pt[q as usize] as usize];
            self.silhouette.extend([p.x as f32, p.y as f32, p.z as f32]);
        }
        self.silhouette.extend(n);
    }
}
