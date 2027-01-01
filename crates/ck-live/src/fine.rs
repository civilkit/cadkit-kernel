//! Whether triangles made for one body still show another of the same structure.
//!
//! A mesh is as fine as the body it was made for asks. A curve that is a short bit there gets two points, and two points do not show the
//! three quarters of a circle that the same edge is on another sample (two holes that change places). The body is right then, its numbers are
//! too, and only the picture is not. So every sample is looked at once: its curves are held against their points, its walls against the
//! normals between them, and the triangles of every face against the area of the body's. A frame has its curves looked at in the same way; its
//! triangles are held against those of the samples beside it (`Group::encloses`). Where they do not show it, the picture is made of
//! triangles of its own ([`Group::spare_for`]); one that cannot be made holds the frame.

use crate::group::{flat_area, Group};
use crate::path::FrameMesh;
use crate::skin::{Bare, FaceSkin, Laid, Skin};
use ck_geom::curve::Curve;
use ck_geom::Vec3;
use ck_tess::cdt::StepScope;
use ck_tess::curvature::{Tol, MIN_CHORD};
use ck_tess::mesh::body_tol;
use ck_topo::body::{Body, EdgeId};
use std::rc::Rc;

/// How much further apart the points of a picture may be than those of a rebuild's: an arc between two of them turns by this much more, and is
/// as high over its chord as that makes it (its square).
const WIDE: f64 = 1.25;
/// A side of a triangle may run across a wall that turns in both directions: this much further.
const ACROSS: f64 = std::f64::consts::SQRT_2;
/// How coarse a face may be whose fresh mesh was cut short by the work it is given: past it the frame is held.
pub const COARSEST: f64 = 1.5;
/// How far the area of a flat face's triangles may be from that within its outline (relative): slivers along a curved rim.
const FILLS: f64 = 1e-4;
/// How far the arcs along the rim of a face may be from two thirds of the box around them.
const RIM: f64 = 0.05;
/// A rebuild draws a small round wall with as few as eight sides: this many times the area may be missing in a fresh mesh.
const ROUGH: f64 = 4.0;
/// Inner integrals the area of one face may take.
const MOST: u64 = 100_000;

/// What triangles were made for: the body a mesh was made for, which a rebuild would mesh the same; another place, with an outline that may
/// have been another; the very body they are to show.
#[derive(Clone, Copy, PartialEq)]
pub enum Made {
    Mold,
    Elsewhere,
    Here,
}

/// The angle an arc turns by whose middle is `sag` off its chord of length `chord`.
fn turn(sag: f64, chord: f64) -> f64 {
    4.0 * (2.0 * sag).atan2(chord)
}

/// How far the normal in the middle of side `k` of triangle `t` is off the mean of its ends' (1 - cos of half the turn), and how high the wall
/// is over it: an arc whose slope changes by d along a chord of length w is d w / 8 high.
fn side(f: &FaceSkin, l: &Laid, t: usize, tr: &[u32; 3], k: usize) -> (f64, f64) {
    let (i, j) = (tr[k] as usize, tr[(k + 1) % 3] as usize);
    let m = &l.mids[f.t0 + t];
    let off = Vec3::new(m[3 * k] as f64, m[3 * k + 1] as f64, m[3 * k + 2] as f64);
    let w = l.pts[f.pt[j] as usize] - l.pts[f.pt[i] as usize];
    let (a, b) = (l.nrm[f.v0 + i], l.nrm[f.v0 + j]);
    let n = (a + b) * 0.5 + off;
    (off.len(), w.dot(a - b).abs().max(2.0 * w.dot(a - n).abs()).max(2.0 * w.dot(b - n).abs()) / 8.0)
}

/// Whether triangles made for one place, `was` coarse there, still do where they are `now`.
pub fn fine_enough(was: f64, now: f64) -> bool {
    now <= WIDE * was.max(1.0)
}

impl Skin {
    /// How far apart the points `pts` of edge `e` of `b` are, by what a rebuild with tolerance `tol` allows.
    fn apart(&self, b: &Body, e: EdgeId, pts: &[Vec3], tol: &Tol) -> f64 {
        // (what is lower than this nobody sees, whatever it turns by)
        self.sags(b, e, pts).filter(|x| x.1 > MIN_CHORD).map(|(l, sag)| (turn(sag, l) / tol.angle).max((sag / tol.chord).sqrt())).fold(0.0, f64::max)
    }

    /// The chords between the points `pts` of edge `e` of `b`: how long each is, and how far the curve is off its middle.
    fn sags<'a>(&'a self, b: &'a Body, e: EdgeId, pts: &'a [Vec3]) -> impl Iterator<Item = (f64, f64)> + 'a {
        let (ed, fr, p0) = (b.edge(e), &self.frac[e.idx()], self.edge_pt[e.idx()] as usize);
        (0..fr.len().max(1) - 1).map(move |k| {
            let m = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * 0.5 * (fr[k] + fr[k + 1]));
            let (p, w) = (pts[p0 + k], pts[p0 + k + 1] - pts[p0 + k]);
            let l = w.len();
            // (the middle of the parameters is not that of the arc on every curve)
            (l, if l > 0.0 { (m - p).cross(w).len() / l } else { (m - p).len() })
        })
    }

    /// Whether the points `pts` show the curves of `b` that `moves`; `first`: the body the mesh was made for, with its points.
    pub fn shows_edges(&self, b: &Body, pts: &[Vec3], tol: &Tol, first: (&Body, &[Vec3]), moves: impl Fn(EdgeId) -> bool) -> bool {
        b.edge_ids().filter(|&e| !matches!(b.edge(e).curve, Curve::Line { .. }) && moves(e)).all(|e| {
            let x = self.apart(b, e, pts, tol);
            // (a rebuild keeps to it on arcs; on a free curve it may not, and a mesh of its own would be no better)
            x <= WIDE || !matches!(b.edge(e).curve, Curve::Circle { .. } | Curve::Ellipse { .. }) && x <= WIDE * self.apart(first.0, e, first.1, tol)
        })
    }

    /// Whether `l`, this skin laid on `b`, shows it; `first`: the body it was made for.
    pub fn shows(&self, b: &Body, l: &Laid, first: (&Body, &Laid)) -> bool {
        let tol = body_tol(b);
        self.shows_edges(b, &l.pts, &tol, (first.0, &first.1.pts), |_| true)
            && self.faces.iter().flatten().filter(|f| !f.planar).all(|f| self.shows_face(f, l, first.1, &tol))
            && self.faces.iter().flatten().all(|f| self.covers(b, f, l, &tol, Made::Mold, false))
    }

    /// How coarse triangles `f` of their own, laid as `l`, are on that face of `b` (1: as far apart as a rebuild may have its points); None
    /// when they do not cover it. Of those made elsewhere none may have turned over.
    pub fn coarse_on(&self, b: &Body, f: &FaceSkin, l: &Laid, made: Made) -> Option<f64> {
        if made != Made::Here && crate::check::folded(f, &l.pts, &l.nrm) {
            return None;
        }
        let tol = body_tol(b);
        let apart = |(off, high): (f64, f64)| if high <= MIN_CHORD { 0.0 } else { (2.0 * (1.0 - off).max(-1.0).acos() / tol.angle).max((high / tol.chord).sqrt()) / ACROSS };
        let worst = f.tris.iter().enumerate().flat_map(|(t, tr)| (0..3).map(move |k| (t, tr, k))).map(|(t, tr, k)| apart(side(f, l, t, tr, k))).fold(0.0, f64::max);
        self.covers(b, f, l, &tol, made, false).then_some(worst)
    }

    /// Whether the triangles `f` of a flat face through `pts` have the area within the outline that `pts` give it: no hole forgotten, none
    /// covered twice.
    pub fn fills(&self, b: &Body, f: &FaceSkin, pts: &[Vec3]) -> bool {
        let mut sum = Vec3::ZERO;
        let mut o = None;
        for &c in b.face(f.face).loops.iter().flat_map(|&l| &b.lp(l).coedges) {
            let (e, rev) = (b.coedge(c).edge, b.coedge(c).rev);
            let p = &pts[self.edge_pt[e.idx()] as usize..][..self.frac[e.idx()].len()];
            let o = *o.get_or_insert(p[0]);
            let part = p.windows(2).fold(Vec3::ZERO, |a, w| a + (w[0] - o).cross(w[1] - o));
            sum = if rev { sum - part } else { sum + part };
        }
        let within = 0.5 * sum.len();
        let off = (flat_area(f, pts) - within).abs();
        // (the mesher leaves out a point of a rim that is as good as straight)
        off <= FILLS * within || off <= b.face_edges(f.face).iter().flat_map(|&e| self.sags(b, e, pts)).map(|(l, sag)| l * sag).fold(0.0, f64::max)
    }

    /// Whether the triangles `f`, laid as `l`, cover that face of `b`: a flat one by its outline, another by its area. `best`: nothing better
    /// can be had.
    fn covers(&self, b: &Body, f: &FaceSkin, l: &Laid, tol: &Tol, made: Made, best: bool) -> bool {
        let pts = &l.pts[..];
        if f.planar {
            return self.fills(b, f, pts);
        }
        let Some(area) = ck_topo::mass::face_area_within(b, f.face, MOST) else {
            // (a wall with hundreds of holes takes too long. Those of the mold go on covering it while none turns over; made here they do
            // because the mesher itself refuses a wall that closes on itself when it cannot tell its area)
            return match made {
                Made::Mold => !crate::check::folded(f, pts, &l.nrm[f.v0..f.v0 + f.pt.len()]),
                Made::Elsewhere => false,
                Made::Here => true,
            };
        };
        // (a wall that turns by this in both directions has so much more than its triangles)
        let round = (WIDE * tol.angle).powi(2) / 12.0 * area;
        let (adds, all) = self.beyond_rim(b, f, pts);
        let over = flat_area(f, pts) + adds - area;
        // (flat triangles take short cuts: too large they are only where they cover something twice)
        // (and a strip along the rim that nobody sees is a large part of a tiny face)
        let strip = 0.5 * tol.chord * b.face_edges(f.face).iter().map(|&e| self.sags(b, e, pts).map(|x| x.0).sum::<f64>()).sum::<f64>();
        let less = if best { ROUGH } else { 1.0 } * round;
        -over <= RIM * all + strip + less && over <= RIM * all + strip + 0.25 * round
    }

    /// What lies on that face of `b` between the curves of its rim and the chords through `pts`: the sum, with what the chords cut off
    /// counted up and what they take in down, and the sum of the sizes.
    fn beyond_rim(&self, b: &Body, f: &FaceSkin, pts: &[Vec3]) -> (f64, f64) {
        let (mut adds, mut all) = (0.0, 0.0);
        for &c in b.face(f.face).loops.iter().flat_map(|&l| &b.lp(l).coedges) {
            let (e, rev) = (b.coedge(c).edge, b.coedge(c).rev);
            let (ed, fr) = (b.edge(e), &self.frac[e.idx()]);
            if matches!(ed.curve, Curve::Line { .. }) {
                continue;
            }
            let p = &pts[self.edge_pt[e.idx()] as usize..][..fr.len()];
            for (w, t) in p.windows(2).zip(fr.windows(2)) {
                let t = ed.t0 + (ed.t1 - ed.t0) * 0.5 * (t[0] + t[1]);
                let q = f.cut(b.coedge_uv(c, t, None));
                let n = b.outward_normal(f.face, q.x, q.y);
                // (the face is on the left of its rim; an arc has two thirds of the box around it)
                let x = n.cross(w[1] - w[0]).dot(w[0] - ed.curve.eval(t)) * if rev { -2.0 } else { 2.0 } / 3.0;
                adds += x;
                all += x.abs();
            }
        }
        (adds, all)
    }

    fn shows_face(&self, f: &FaceSkin, l: &Laid, first: &Laid, tol: &Tol) -> bool {
        let most = 1.0 - (0.5 * ACROSS * WIDE * tol.angle).cos();
        let most_high = (ACROSS * WIDE).powi(2) * tol.chord;
        f.tris.iter().enumerate().all(|(t, tr)| {
            (0..3).all(|k| {
                let (off, high) = side(f, l, t, tr, k);
                if high <= MIN_CHORD || off <= most && high <= most_high {
                    return true;
                }
                // (inside a wall a rebuild does not always keep to it either)
                let was = side(f, first, t, tr, k);
                off <= 2.0 * was.0 && high <= 2.0 * was.1
            })
        })
    }
}

/// A mesh made for one body between the samples, with that body and its points.
pub struct Spare {
    skin: Skin,
    body: Body,
    laid: Laid,
}

/// Most of them kept.
const MOST_SPARE: usize = 4;

impl Group {
    /// Whether the points `pts` of the frame at `s` show its body `b`, and the mesh the two samples of `at` next to it.
    pub fn shows(&self, at: (usize, usize), s: f64, b: &Body, pts: &[Vec3]) -> bool {
        let first = self.mold.first();
        // (on a sample itself only that one counts)
        let on = self.cols[at.0..at.1].iter().find(|c| c.s == s).map(|c| c.coarse);
        let coarse = on.unwrap_or_else(|| self.beside_of(at, s).map_or(false, |(x, y)| x.coarse || y.coarse));
        !coarse && self.skin.shows_edges(b, pts, &body_tol(b), (&first.body, &first.laid.pts), |e| self.edge_moves(e))
    }

    /// A mesh that shows `b`, laid on it: one that was made before, or a new one.
    pub fn spare_for(&mut self, b: &Body) -> Result<(Rc<Spare>, Laid), Bare> {
        for k in 0..self.spare.len() {
            let x = &self.spare[k];
            let mut l = x.skin.lay_rims(b);
            if !x.skin.shows_edges(b, &l.pts, &body_tol(b), (&x.body, &x.laid.pts), |_| true) {
                continue;
            }
            x.skin.faces.iter().flatten().for_each(|f| x.skin.lay_face(b, f, &mut l));
            let turned = |f: &FaceSkin| crate::check::folded(f, &l.pts, &l.nrm[f.v0..f.v0 + f.pt.len()]);
            if x.skin.faces.iter().flatten().all(|f| !turned(f)) && x.skin.shows(b, &l, (&x.body, &x.laid)) {
                let x = self.spare.remove(k);
                self.spare.insert(0, x.clone());
                return Ok((x, l));
            }
        }
        let cuts = StepScope::cuts();
        let skin = Skin::new(b);
        if cuts != StepScope::cuts() || ck_core::budget::ran_out() {
            return Err(Bare::Late);
        }
        // (the same faces and edges in the same order, or the caller could not tell what is what)
        let same = skin.faces.len() == self.skin.faces.len() && skin.faces.iter().all(|f| f.is_some()) && skin.edges.iter().map(|e| &e.key).eq(self.skin.edges.iter().map(|e| &e.key));
        if !same {
            return Err(Bare::Open);
        }
        let laid = skin.lay(b);
        // (a mesh of its own can be wrong too: a face on a torus may close the wrong way round)
        let tol = body_tol(b);
        if !skin.faces.iter().flatten().all(|f| skin.covers(b, f, &laid, &tol, Made::Here, true)) {
            return Err(Bare::Open);
        }
        let x = Rc::new(Spare { skin, body: b.clone(), laid: laid.clone() });
        self.spare.insert(0, x.clone());
        self.spare.truncate(MOST_SPARE);
        Ok((x, laid))
    }
}

impl Spare {
    /// All of it as laid in `l`.
    pub fn picture(&self, l: &Laid) -> FrameMesh {
        let mut m = FrameMesh { full: true, ..FrameMesh::default() };
        for (i, fs) in self.skin.faces.iter().enumerate().filter_map(|(i, f)| Some((i, f.as_ref()?))) {
            m.open(i, fs);
            fs.tris.iter().for_each(|t| t.iter().for_each(|&k| m.corner(l.pts[fs.pt[k as usize] as usize], l.nrm[fs.v0 + k as usize])));
            m.mids.extend(l.mids[fs.t0..fs.t0 + fs.tris.len()].iter().flatten());
            fs.sil.iter().zip(&l.sil[fs.sil0..]).for_each(|(r, v)| m.side(fs, r, &l.pts, *v));
        }
        for (i, e) in self.skin.edges.iter().enumerate() {
            m.edge(i, e.pts.iter().map(|&p| l.pts[p as usize]));
        }
        m
    }
}
