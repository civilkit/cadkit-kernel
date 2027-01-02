//! Imprint (ck-ops/src/boolean/imprint.rs): intersect every face of body A
//! with every face of body B, trim the intersection curves to both faces,
//! and build a shared edge arrangement:
//! - one welded vertex pool for both bodies (tolerance `tol`),
//! - original edges split at every pool point lying on them,
//! - cut segments (trimmed SSI curves) split the same way,
//! - coincident pieces de-duplicated (a cut lying on an existing edge, or
//!   coplanar boundary edges of A and B, become ONE arrangement edge).
//! Each face then lists its boundary pieces (in original loop order) and
//! the cut edges strictly inside it ([`ArrFace`]). Fragment loops are
//! walked in assemble.rs.
//!
//! Coincident face pairs (same plane / same analytic carrier) imprint each
//! other's boundary edges instead of an SSI curve.

use super::classify::{point_in_face_cached, LoopCache, Where};
use crate::bvh::{curve_hull_box, curve_range_box, curve_span_boxes, face_box, Aabb, Bvh};
use crate::intersect::ss::{self, Bounds, SsResult};
use crate::intersect::{cc, cs, fit_param, param_slack};
use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::surface::Surface;
use ck_geom::Vec3;
use ck_topo::body::{Body, EdgeId, FaceId, FaceName};

/// Arrangement edge.
#[derive(Debug, Clone, PartialEq)]
pub struct ArrEdge {
    pub curve: Curve,
    pub t0: f64,
    pub t1: f64,
    pub v0: usize,
    pub v1: usize,
    /// (side, original edge) for pieces of an existing edge (first source
    /// wins when A and B pieces coincide).
    pub src: Option<(usize, EdgeId)>,
}

/// A face of A (side 0) or B (side 1) with its arrangement pieces.
#[derive(Debug, Clone, PartialEq)]
pub struct ArrFace {
    pub side: usize,
    pub face: FaceId,
    pub surface: Surface,
    pub sense: bool,
    pub name: FaceName,
    /// [`Face::absorbed`] of the source face (carried through the arrangement).
    pub absorbed: Vec<String>,
    /// Per original loop: boundary pieces in traversal order (edge, rev).
    pub bound: Vec<Vec<(usize, bool)>>,
    /// Cut edges strictly inside the face (both directions are used).
    pub inner: Vec<usize>,
    /// Original coedge count (to detect untouched faces).
    pub n_coedges: usize,
}

impl ArrFace {
    pub fn touched(&self) -> bool {
        !self.inner.is_empty() || self.bound.iter().map(|l| l.len()).sum::<usize>() != self.n_coedges
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Arrangement {
    pub verts: Vec<Vec3>,
    pub edges: Vec<ArrEdge>,
    pub faces: Vec<ArrFace>,
    pub tol: f64,
    /// Number of face pairs that produced cut segments or coincidences.
    pub interacting_pairs: usize,
    /// Welding grid over `verts` (cell = tol) and `edges` by end-vertex pair:
    /// lookups instead of linear scans (private, filled by `vertex` / `edge`).
    vgrid: ck_core::fxhash::FxHashMap<(i64, i64, i64), Vec<usize>>,
    eidx: ck_core::fxhash::FxHashMap<(usize, usize), Vec<usize>>,
    /// Where the loose weld of a hooked imprint holds: a point outside it is welded at 1e-6 (None: `tol` everywhere).
    loose_in: Option<Aabb>,
    /// The fitted outlines the two bodies came with, by [`outline_key`]: an edge the operation did not cut keeps its own.
    drawn: ck_core::fxhash::FxHashMap<[u64; 4], Curve2>,
}

/// Which outline: the surface (its fingerprint) and the edge drawn on it, bit for bit.
fn outline_key(surface: u64, c: &Curve, t0: f64, t1: f64) -> [u64; 4] {
    use std::hash::{Hash, Hasher};
    let mut key = vec![];
    c.push_key(&mut key);
    let mut h = ck_core::fxhash::FxHasher::default();
    key.hash(&mut h);
    [surface, h.finish(), t0.to_bits(), t1.to_bits()]
}

/// The surfaces on which an uncut edge keeps its outline: free-form ones, where it is a fit, and open ones, where there is no
/// seam to choose a side of.
pub(super) fn keeps_outlines(s: &Surface) -> bool {
    !matches!(s, Surface::Plane { .. }) && s.periods() == (None, None) && super::classify::closed_u_span(s).is_none() && super::classify::closed_v_span(s).is_none()
}

/// Whether the outline `pc` follows the edge `c` over `[t0, t1]` on `s` to what the validator allows, also between its samples.
pub(super) fn lies_on(pc: &Curve2, s: &Surface, c: &Curve, t0: f64, t1: f64) -> bool {
    let lim = 1e-5 * (1.0 + c.eval(t0).len());
    (0..16).map(|k| t0 + (t1 - t0) * (k as f64 + 0.382) / 16.0).all(|t| {
        let q = pc.eval(t);
        s.eval(q.x, q.y).dist(c.eval(t)) <= lim
    })
}

fn outlines_of(bodies: [&Body; 2]) -> ck_core::fxhash::FxHashMap<[u64; 4], Curve2> {
    let mut out = ck_core::fxhash::FxHashMap::default();
    for b in bodies {
        for f in b.face_ids().filter(|&f| keeps_outlines(&b.face(f).surface)) {
            let surface = b.face(f).surface.fingerprint();
            for &c in b.face(f).loops.iter().flat_map(|&l| &b.lp(l).coedges) {
                if let Some(pc @ Curve2::BSpline(_)) = &b.coedge(c).pcurve {
                    let e = b.edge(b.coedge(c).edge);
                    out.entry(outline_key(surface, &e.curve, e.t0, e.t1)).or_insert_with(|| pc.clone());
                }
            }
        }
    }
    out
}

/// The closed-form section of a plane parallel to a torus axis (`ss::plane_torus_parallel`) is a pair of whole
/// closed loops on the whole torus. A torus face that holds only a piece of a loop (the tool of a round, a quarter of the
/// tube swept along an arc, whose end the block's side wall crosses where a pocket breaks out) got the whole loop, whose
/// piece on the face the imprint does not trim and extend to the face's boundary as it does a marched open curve: the
/// round was left with open edges and refused. Such a pair is marched within its bounds, as before the closed form.
/// Point-in-face on the torus face at samples along each loop decides: some samples on it and some off it. Every other
/// loop goes to the trim as it is (one that misses a face's box meets nothing there and is dropped).
fn closed_loops_on_faces(ssi: SsResult, (a, f): (&Body, FaceId), (b, g): (&Body, FaceId), bounds: Bounds, tol: f64) -> SsResult {
    use super::classify::point_in_face;
    let (tb, tf) = match (&a.face(f).surface, &b.face(g).surface) {
        (Surface::Plane { .. }, Surface::Torus { .. }) => (b, g),
        (Surface::Torus { .. }, Surface::Plane { .. }) => (a, f),
        _ => return ssi,
    };
    let SsResult::Curves(cs) = &ssi else { return ssi };
    let (fa, fb) = (face_box(a, f).padded(10.0 * tol), face_box(b, g).padded(10.0 * tol));
    let mut keep = vec![];
    for c in cs {
        let ss::SsCurve::Fitted { pts, closed: true, .. } = c else {
            keep.push(c.clone());
            continue;
        };
        let lb = pts.iter().fold(Aabb::EMPTY, |bb, p| bb.union(&Aabb::new(*p, *p)));
        if !lb.overlaps(&fa) || !lb.overlaps(&fb) {
            continue;
        }
        let step = (pts.len() / 128).max(1);
        let (mut on, mut off) = (false, false);
        for p in pts.iter().step_by(step) {
            if point_in_face(tb, tf, *p, tol) == Where::Out {
                off = true;
            } else {
                on = true;
            }
        }
        if on && off {
            return ss::with_plane_torus_marched(|| ss::intersect(&a.face(f).surface, &b.face(g).surface, Some(bounds), tol));
        }
        keep.push(c.clone());
    }
    if keep.is_empty() {
        SsResult::Disjoint
    } else {
        SsResult::Curves(keep)
    }
}

/// A trimmed intersection curve before splitting.
#[derive(Debug, Clone)]
struct CutSeg {
    curve: Curve,
    t0: f64,
    t1: f64,
    /// faces (side index into `faces` of `Arrangement` via (side, FaceId))
    faces: Vec<(usize, FaceId)>,
    /// ends at a tangent touch found as several roots, located only to within `win` (see `trim_touches`): they snap to an
    /// exact point there
    soft: [bool; 2],
    win: f64,
    /// Where an end that passes a loose edge of one of the faces is joined to it (see [`loose_hits`]): the curve ends beside
    /// that point, within the edge's tolerance.
    at: [Option<Vec3>; 2],
}

impl CutSeg {
    /// The corner the start (0) or the end (1) of the cut goes to.
    fn corner(&self, k: usize) -> Vec3 {
        self.at[k].unwrap_or_else(|| self.curve.eval(if k == 0 { self.t0 } else { self.t1 }))
    }
}

/// Two edge pieces between the same two vertices that stay within `SLIVER * tol` of each other are one edge: the
/// lens between them is a sliver the arrangement cannot resolve anyway (a cut curve running 7e-4 beside a rim where
/// two blade tips touch tangentially left a two-faced lens whose twin edges never paired up).
const SLIVER: f64 = 100.0;

impl Arrangement {
    /// The outlines on `s` that uncut edges can keep.
    pub(super) fn drawn_on<'a>(&'a self, s: &'a Surface) -> impl Fn(&ArrEdge) -> Option<Curve2> + 'a {
        let surface = (!self.drawn.is_empty() && keeps_outlines(s)).then(|| s.fingerprint());
        move |e| {
            let pc = self.drawn.get(&outline_key(surface?, &e.curve, e.t0, e.t1))?;
            // (one the validator would not pass is drawn again)
            lies_on(pc, s, &e.curve, e.t0, e.t1).then(|| pc.clone())
        }
    }

    /// Weld `p` into the pool.
    fn vertex(&mut self, p: Vec3) -> usize {
        let tol = match &self.loose_in {
            Some(bx) if !bx.overlaps(&Aabb::new(p, p)) => self.tol.min(1e-6),
            _ => self.tol,
        };
        let usable = tol > 0.0 && p.x.is_finite() && p.y.is_finite() && p.z.is_finite() && p.x.abs().max(p.y.abs()).max(p.z.abs()) / tol < 1e15;
        if !usable {
            if let Some(i) = self.verts.iter().position(|q| q.dist(p) <= tol) {
                return i;
            }
            self.verts.push(p);
            return self.verts.len() - 1;
        }
        // Cell width 2*tol: the [p - tol, p + tol] query box spans at most 2 cells per axis
        // (8 probes instead of 27) while covering every point within `tol` of `p`.
        let cell_w = 2.0 * self.tol;
        let inv = 1.0 / cell_w;
        let ix0 = ((p.x - tol) * inv).floor() as i64;
        let ix1 = ((p.x + tol) * inv).floor() as i64;
        let iy0 = ((p.y - tol) * inv).floor() as i64;
        let iy1 = ((p.y + tol) * inv).floor() as i64;
        let iz0 = ((p.z - tol) * inv).floor() as i64;
        let iz1 = ((p.z + tol) * inv).floor() as i64;
        let mut best: Option<usize> = None;
        for cx in ix0..=ix1 {
            for cy in iy0..=iy1 {
                for cz in iz0..=iz1 {
                    if let Some(v) = self.vgrid.get(&(cx, cy, cz)) {
                        for &i in v {
                            if best.is_none_or(|b| i < b) && self.verts[i].dist(p) <= tol {
                                best = Some(i);
                            }
                        }
                    }
                }
            }
        }
        if let Some(i) = best {
            return i;
        }
        let cx = (p.x * inv).floor() as i64;
        let cy = (p.y * inv).floor() as i64;
        let cz = (p.z * inv).floor() as i64;
        self.verts.push(p);
        let i = self.verts.len() - 1;
        self.vgrid.entry((cx, cy, cz)).or_default().push(i);
        i
    }

    /// Add an edge piece or return the coincident existing one. Returns
    /// (edge index, same direction as given).
    fn edge(&mut self, curve: &Curve, t0: f64, t1: f64, v0: usize, v1: usize, src: Option<(usize, EdgeId)>) -> (usize, bool) {
        let tol = self.tol;
        let key = (v0.min(v1), v0.max(v1));
        if let Some(cands) = self.eidx.get(&key) {
            let reach = tol * if super::robust() { SLIVER } else { 10.0 };
            for &i in cands {
                let e = &self.edges[i];
                // samples of the new piece on the existing one, and of the existing one on the new piece: a sliver
                // between two vertices a hair apart lies on the long piece through them (a closed loop whose two ends
                // were cut at slightly different points) without being that piece
                let on = [0.31, 0.5, 0.73].iter().all(|&f| {
                    let p = curve.eval(t0 + (t1 - t0) * f);
                    near_in_range(&e.curve, (e.t0, e.t1), p, reach)
                }) && [0.31, 0.5, 0.73].iter().all(|&f| {
                    let p = e.curve.eval(e.t0 + (e.t1 - e.t0) * f);
                    near_in_range(curve, (t0, t1), p, reach)
                });
                if !on {
                    super::bool_dbg!(
                        "edge pieces share vertices {key:?} but differ: deviations {:?}",
                        [0.31, 0.5, 0.73].iter().map(|&f| dist_in_range(&e.curve, (e.t0, e.t1), curve.eval(t0 + (t1 - t0) * f)).1).collect::<Vec<_>>()
                    );
                    continue;
                }
                let same = if v0 != v1 {
                    e.v0 == v0
                } else {
                    // closed: compare tangents
                    let a = curve.deriv(t0 + (t1 - t0) * 0.25);
                    let p = curve.eval(t0 + (t1 - t0) * 0.25);
                    let (t, _) = dist_in_range(&e.curve, (e.t0, e.t1), p);
                    a.dot(e.curve.deriv(t)) > 0.0
                };
                return (i, same);
            }
        }
        self.edges.push(ArrEdge { curve: curve.clone(), t0, t1, v0, v1, src });
        self.eidx.entry(key).or_default().push(self.edges.len() - 1);
        (self.edges.len() - 1, true)
    }

    /// Human-readable dump (CK_BOOL_DBG diagnostics).
    pub fn dump(&self) -> String {
        use std::fmt::Write;
        let mut s = String::new();
        for (i, e) in self.edges.iter().enumerate() {
            let kind = match &e.curve {
                Curve::Line { .. } => "line",
                Curve::Circle { .. } => "circle",
                Curve::Ellipse { .. } => "ellipse",
                _ => "other",
            };
            let _ = writeln!(s, "  edge {i}: {kind} v{}->v{} t[{:.5},{:.5}] src={:?} p0={:?} p1={:?}", e.v0, e.v1, e.t0, e.t1, e.src, e.curve.eval(e.t0), e.curve.eval(e.t1));
        }
        for (i, f) in self.faces.iter().enumerate() {
            let _ = writeln!(s, "  face {i}: side {} {} {} bound={:?} inner={:?}", f.side, f.name.id(), ck_topo::body::wire_kind(&f.surface), f.bound, f.inner);
        }
        s
    }

    pub fn face_index(&self, side: usize, f: FaceId) -> Option<usize> {
        self.faces.iter().position(|af| af.side == side && af.face == f)
    }
}

/// Closest parameter (within range, periodic-aware) and distance.
pub fn dist_in_range(c: &Curve, r: (f64, f64), p: Vec3) -> (f64, f64) {
    let t = c.closest_param(p);
    if let Some(tt) = fit_param(c, t, r, 0.0) {
        return (tt, c.eval(tt).dist(p));
    }
    let (d0, d1) = (c.eval(r.0).dist(p), c.eval(r.1).dist(p));
    if d0 <= d1 {
        (r.0, d0)
    } else {
        (r.1, d1)
    }
}

/// `dist_in_range(..).1 <= tol`, skipping the closest-point search when a
/// control-polygon bound already puts `p` farther than `tol` from a spline.
pub fn near_in_range(c: &Curve, r: (f64, f64), p: Vec3, tol: f64) -> bool {
    c.may_be_within(p, tol) && dist_in_range(c, r, p).1 <= tol
}

/// Interior crossings of two cut curves: pushes the crossing point (midpoint of the closest pair) to `out` when the curves
/// meet within `2 tol` at a parameter strictly inside both ranges. Polyline pre-selection, then alternating closest-point
/// refinement; only transversal-ish crossings converge, which is what a branch point is.
fn cut_crossings(a: &CutSeg, b: &CutSeg, tol: f64, out: &mut Vec<Vec3>) {
    const N: usize = 64;
    let sample = |c: &CutSeg| -> Vec<(f64, Vec3)> {
        (0..=N)
            .map(|k| {
                let t = c.t0 + (c.t1 - c.t0) * k as f64 / N as f64;
                (t, c.curve.eval(t))
            })
            .collect()
    };
    let (pa, pb) = (sample(a), sample(b));
    let box_of = |p: &[(f64, Vec3)]| p.iter().fold(Aabb::new(p[0].1, p[0].1), |bx, q| bx.union(&Aabb::new(q.1, q.1)));
    let slack = 0.05 * (box_of(&pa).diagonal().min(box_of(&pb).diagonal())) + 4.0 * tol;
    if !box_of(&pa).padded(slack).overlaps(&box_of(&pb)) {
        return;
    }
    let mut found: Vec<Vec3> = vec![];
    for wa in pa.windows(2) {
        // two curves a hair apart pass the pre-selection in nearly all of the 64 x 64 window pairs, each refined by up to 30
        // closest-point searches: seconds for one pair of cuts. Out of time, the crossings found so far are dropped with
        // the arrangement the caller discards.
        if ck_core::budget::expired() {
            return;
        }
        for wb in pb.windows(2) {
            let (a0, a1, b0, b1) = (wa[0].1, wa[1].1, wb[0].1, wb[1].1);
            let (da, db) = (a1 - a0, b1 - b0);
            // closest points of two segments (clamped), good enough for a pre-selection
            let w = a0 - b0;
            let (aa, bb, cc, dd, ee) = (da.dot(da), da.dot(db), db.dot(db), da.dot(w), db.dot(w));
            let den = aa * cc - bb * bb;
            let (mut s, mut u) = if den > 1e-18 { ((bb * ee - cc * dd) / den, (aa * ee - bb * dd) / den) } else { (0.5, 0.5) };
            s = s.clamp(0.0, 1.0);
            u = u.clamp(0.0, 1.0);
            let (qa, qb) = (a0 + da * s, b0 + db * u);
            if qa.dist(qb) > slack.max(0.05 * (da.len() + db.len())) {
                continue;
            }
            // segments running side by side are a stretch where the cuts coincide or touch, not a crossing (which
            // needs the curves transversal); refining every pair of such a stretch costs a closest-point search per
            // step and finds no branch point
            if da.cross(db).len() < 0.02 * da.len() * db.len() {
                continue;
            }
            // refine on the true curves
            let (mut ta, mut tb) = (wa[0].0 + (wa[1].0 - wa[0].0) * s, wb[0].0 + (wb[1].0 - wb[0].0) * u);
            let mut ok = false;
            for _ in 0..30 {
                let pa_ = a.curve.eval(ta);
                let (nb, _) = dist_in_range(&b.curve, (b.t0, b.t1), pa_);
                let pb_ = b.curve.eval(nb);
                let (na, _) = dist_in_range(&a.curve, (a.t0, a.t1), pb_);
                let moved = (na - ta).abs() + (nb - tb).abs();
                ta = na;
                tb = nb;
                if moved < 1e-13 {
                    break;
                }
            }
            let (ca, cb) = (a.curve.eval(ta), b.curve.eval(tb));
            if ca.dist(cb) <= 2.0 * tol {
                ok = true;
            }
            let inside = |c: &CutSeg, t: f64| {
                let s = param_slack(&c.curve, t, tol);
                t > c.t0 + s && t < c.t1 - s
            };
            if ok && (inside(a, ta) || inside(b, tb)) {
                let m = (ca + cb) * 0.5;
                if !found.iter().any(|f| f.dist(m) <= 10.0 * tol) {
                    found.push(m);
                }
            }
        }
    }
    out.extend(found);
}

/// Edge tolerance the original stores on every edge (face boxes grow by it:
/// a cap disk's box is 2e-5 + 2·1e-6 thick in the oracle's BVH dump).
pub(crate) const EDGE_TOL: f64 = 1e-5;

/// Box padding (in units of the welding tolerance) of the lossless hull-box rejections of [`trim`] and the
/// edge splitting: well past the 2 tol (plus parameter slack) within which a crossing or a pool point counts.
const REJECT_PAD: f64 = 16.0;

/// Parameter range of a CLOSED intersection conic that no boundary cuts:
/// [−0.38·2π − 1e-9, +2π] of its frame, i.e. it starts at 0.62·2π (oracle:
/// box C0 ∩ through hole r2 at (5,5) starts at (3.542062743788083, 0,
/// −3.6309057896005594) = angle −0.38·τ − 1e-9 of the cylinder frame bit
/// for bit, mid at 0.7539822358615504; same for r3 / r11.25 / r1.7 circles
/// on top / front sketches). Our periodic faces keep a seam, so
/// the edge is split there too; ck-topo `wire_chains` rotates the merged
/// ring to start at this vertex.
pub fn closed_start(period: f64) -> (f64, f64) {
    let t0 = -0.38 * std::f64::consts::TAU - 1e-9;
    (t0, t0 + period)
}

/// Per-face-pair override of the surface/surface intersection: given a face
/// of `a` and a face of `b`, `Some(curves)` replaces the SSI result (empty =
/// the pair does not interact, e.g. a tangent blend patch; otherwise the
/// known intersection curves, trimmed to both faces as usual); `None` runs
/// the normal SSI. Used by free-form blends, whose tool faces touch the body
/// tangentially (SSI cannot find that) or along an exactly known curve.
pub type PairHook<'a> = &'a dyn Fn(FaceId, FaceId) -> Option<Vec<Curve>>;

thread_local! {
    static SKIP_PAIRS: std::cell::RefCell<Vec<(FaceId, FaceId)>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// Guard returned by [`skip_pairs`]; clears the list when dropped.
pub struct SkipGuard;

impl Drop for SkipGuard {
    fn drop(&mut self) {
        SKIP_PAIRS.with(|s| s.borrow_mut().clear());
    }
}

/// Declare face pairs `(face of a, face of b)` that never intersect (e.g.
/// a shell's cavity face and the parallel face it was offset from) for the
/// booleans run while the guard lives: their surface/surface intersection
/// is skipped (it only burns time marching between near-parallel sheets).
pub fn skip_pairs(pairs: Vec<(FaceId, FaceId)>) -> SkipGuard {
    SKIP_PAIRS.with(|s| *s.borrow_mut() = pairs);
    SkipGuard
}

/// True when a plane face and a cone face surely share no point (so their intersection curves would all be trimmed
/// away): every point of the plane face inside the cone face's axial slab stays radially farther than a margin from
/// the cone face's radius band. In the cone's frame (z = v along the axis, rho = distance from the axis):
/// - the cone face's v range is that of its boundary edges' hull boxes (v has no interior extremum on a cone face;
///   one reaching the apex has its seam ending there), its rho is |r + v tan a| over that range;
/// - a point of the plane face at height z lies on a chord of constant z whose ends are on the face's boundary, and
///   rho along that chord is convex: over the face's part inside the slab, rho is bounded by its values at boundary
///   points inside the slab (lines clipped exactly, other edges by their span hull boxes) and, where a chord's foot
///   point (closest to the axis) may lie inside the face, by the foot segment's rho. The foot segment is left out
///   only when no boundary box comes near it and its midpoint classifies Out.
/// A face with no boundary inside the slab does not reach it. The margin covers the trim's tolerance and the chord
/// sag of the uv polygons the trim classifies with (1e-4 for circles): a kept curve piece's midpoint lies within it
/// of both faces. Plane x cone pairs whose section is a hyperbola or parabola are marched otherwise, and on the
/// fan shroud's cavity cut nearly all of them (blade walls against the cavity's thin bands) keep nothing.
fn plane_cone_apart(pb: &Body, pf: FaceId, cb: &Body, cf: FaceId, tol: f64, cache: &mut LoopCache) -> bool {
    plane_cone_apart_opt(pb, pf, cb, cf, tol, cache) == Some(true)
}

fn plane_cone_apart_opt(pb: &Body, pf: FaceId, cb: &Body, cf: FaceId, tol: f64, cache: &mut LoopCache) -> Option<bool> {
    let Surface::Plane { frame: pfr } = &pb.face(pf).surface else { return None };
    let Surface::Cone { frame, r, semi_angle } = &cb.face(cf).surface else { return None };
    let k = semi_angle.tan();
    let loc_box = |bb: &Aabb| -> Aabb {
        let mut out = Aabb::EMPTY;
        for i in 0..8 {
            let p = Vec3::new(if i & 1 == 0 { bb.min.x } else { bb.max.x }, if i & 2 == 0 { bb.min.y } else { bb.max.y }, if i & 4 == 0 { bb.min.z } else { bb.max.z });
            out.add_point(frame.to_local(p));
        }
        out
    };
    // cone face v range
    let (mut v0, mut v1) = (f64::INFINITY, f64::NEG_INFINITY);
    for e in cb.face_edges(cf) {
        let ed = cb.edge(e);
        let lb = loc_box(&curve_hull_box(&ed.curve, ed.t0, ed.t1)?);
        v0 = v0.min(lb.min.z);
        v1 = v1.max(lb.max.z);
    }
    if !(v0.is_finite() && v1.is_finite()) {
        return None;
    }
    let (ra, rb) = (r + k * v0, r + k * v1);
    let (rc0, rc1) = if ra * rb <= 0.0 { (0.0, ra.abs().max(rb.abs())) } else { (ra.abs().min(rb.abs()), ra.abs().max(rb.abs())) };
    let m = REJECT_PAD * tol + 1e-9 + 1e-3 * (1.0 + rc1);
    let (z0, z1) = (v0 - m, v1 + m);
    // plane face rho bounds over the slab
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    let mut boxes: Vec<Aabb> = vec![];
    let rho_rect = |b: &Aabb| -> (f64, f64) {
        let dx = if b.min.x > 0.0 { b.min.x } else if b.max.x < 0.0 { -b.max.x } else { 0.0 };
        let dy = if b.min.y > 0.0 { b.min.y } else if b.max.y < 0.0 { -b.max.y } else { 0.0 };
        let mx = b.min.x.abs().max(b.max.x.abs());
        let my = b.min.y.abs().max(b.max.y.abs());
        ((dx * dx + dy * dy).sqrt(), (mx * mx + my * my).sqrt())
    };
    for e in pb.face_edges(pf) {
        let ed = pb.edge(e);
        if let Curve::Line { .. } = ed.curve {
            let (a, b) = (frame.to_local(ed.curve.eval(ed.t0)), frame.to_local(ed.curve.eval(ed.t1)));
            boxes.push(Aabb::from_points(&[a, b]));
            // clip to the slab
            let (mut s0, mut s1) = (0.0f64, 1.0f64);
            let dz = b.z - a.z;
            if dz.abs() < 1e-300 {
                if a.z < z0 || a.z > z1 {
                    continue;
                }
            } else {
                let (ta, tb) = ((z0 - a.z) / dz, (z1 - a.z) / dz);
                s0 = s0.max(ta.min(tb));
                s1 = s1.min(ta.max(tb));
                if s0 > s1 {
                    continue;
                }
            }
            let (p, q) = (a + (b - a) * s0, a + (b - a) * s1);
            let (p2, q2) = (Vec3::new(p.x, p.y, 0.0), Vec3::new(q.x, q.y, 0.0));
            let d = q2 - p2;
            let l2 = d.dot(d);
            let t = if l2 > 1e-300 { (-p2.dot(d) / l2).clamp(0.0, 1.0) } else { 0.0 };
            lo = lo.min((p2 + d * t).len());
            hi = hi.max(p2.len()).max(q2.len());
        } else {
            for bb in curve_span_boxes(&ed.curve, ed.t0, ed.t1)? {
                let lb = loc_box(&bb);
                boxes.push(lb);
                if lb.max.z < z0 || lb.min.z > z1 {
                    continue;
                }
                let (a, b) = rho_rect(&lb);
                lo = lo.min(a);
                hi = hi.max(b);
            }
        }
    }
    if !hi.is_finite() {
        return Some(true); // no boundary in the slab: the face does not reach it
    }
    // foot segment: on the line of constant z, the point closest to the axis
    let nl = frame.to_local(pfr.o + pfr.z) - frame.to_local(pfr.o);
    let dl = nl.dot(frame.to_local(pfr.o));
    let h2 = nl.x * nl.x + nl.y * nl.y;
    if h2 < 1e-24 {
        return None; // plane across the axis (circle case)
    }
    let foot = |z: f64| {
        let s = (dl - nl.z * z) / h2;
        Vec3::new(nl.x * s, nl.y * s, z)
    };
    let (fa, fb) = (foot(z0), foot(z1));
    let fbox = Aabb::from_points(&[fa, fb]).padded(m);
    let mut use_foot = boxes.iter().any(|b| b.overlaps(&fbox));
    if !use_foot {
        let mid = frame.o + frame.vec_to_world((fa + fb) * 0.5);
        use_foot = point_in_face_cached(pb, pf, mid, m, cache) != Where::Out;
    }
    if use_foot {
        let (ra, rb) = (Vec3::new(fa.x, fa.y, 0.0).len(), Vec3::new(fb.x, fb.y, 0.0).len());
        let crosses = (dl - nl.z * z0) * (dl - nl.z * z1) <= 0.0;
        lo = lo.min(if crosses { 0.0 } else { ra.min(rb) });
    }
    Some(lo - rc1 > m || rc0 - hi > m)
}

/// Build the arrangement of `a` (side 0) and `b` (side 1).
/// Region the SSI marches in. The union of the two face boxes, except when one
/// face is a long multi-span B-spline (a screw sweep): the other face then
/// meets it only inside the overlap of the boxes, and marching the whole
/// sweep (every turn crossing a small cap's plane) costs minutes.
pub(crate) fn ssi_bounds(sf: &Surface, sg: &Surface, bi: &Aabb, bj: &Aabb, bx: &Aabb, pad: f64) -> Bounds {
    let long = |s: &Surface| s.is_long_sweep();
    // a huge companion face (the rib's wall-to-wall tool) makes the union box
    // so large that the marcher misses a branch of a small spline face
    let lopsided = bi.diagonal().min(bj.diagonal()) * 8.0 < bx.diagonal();
    if long(sf) || long(sg) || lopsided {
        let inter = Aabb::new(bi.min.max(bj.min), bi.max.min(bj.max));
        if !inter.is_empty() {
            let tight = inter.padded(0.01 * bi.diagonal().max(bj.diagonal()) + pad);
            if tight.diagonal() < 0.5 * bx.diagonal() {
                return Bounds { lo: tight.min, hi: tight.max };
            }
        }
    }
    Bounds { lo: bx.min, hi: bx.max }
}

pub fn imprint(a: &Body, b: &Body, tol: f64) -> Arrangement {
    imprint_hooked(a, b, tol, None)
}

/// [`imprint`] with an optional per-pair SSI override.
pub fn imprint_hooked(a: &Body, b: &Body, tol: f64, hook: Option<PairHook>) -> Arrangement {
    let bodies = [a, b];
    let mut arr = Arrangement { tol, drawn: outlines_of(bodies), ..Default::default() };
    // ---- 1. face pairs and cut segments
    let fa: Vec<FaceId> = a.face_ids().collect();
    let fb: Vec<FaceId> = b.face_ids().collect();
    // oracle (f2331): face boxes padded by max(tol, 1e-6), pairs in the
    // original BVH traversal order (decides cut-edge / hole-loop order)
    // (face boxes = edge boxes grown by the edge tolerance 1e-5, f_cee)
    let pad = tol.max(1e-6);
    let boxes_a: Vec<Aabb> = fa.iter().map(|&f| face_box(a, f).padded(EDGE_TOL + pad)).collect();
    let boxes_b: Vec<Aabb> = fb.iter().map(|&f| face_box(b, f).padded(EDGE_TOL + pad)).collect();
    // (a hooked tool, the round of a free-form edge, is joined at a loose weld, 1e-3; the body it is joined to may have edges
    // shorter than that elsewhere, which an imported solid does, and welded shut they left it open)
    arr.loose_in = hook.is_some().then(|| boxes_b.iter().fold(Aabb::EMPTY, |bx, f| bx.union(f)).padded(10.0 * tol));
    let (ta, tb) = (Bvh::build(&boxes_a), Bvh::build(&boxes_b));
    let mut cuts: Vec<CutSeg> = vec![];
    let mut loop_cache = LoopCache::new();
    let mut extra: Vec<Vec3> = vec![];
    // plane x cone pairs that surely share no point (see `plane_cone_apart`)
    let apart = |f: FaceId, g: FaceId, cache: &mut LoopCache| match (&a.face(f).surface, &b.face(g).surface) {
        (Surface::Plane { .. }, Surface::Cone { .. }) => plane_cone_apart(a, f, b, g, tol, cache),
        (Surface::Cone { .. }, Surface::Plane { .. }) => plane_cone_apart(b, g, a, f, tol, cache),
        _ => false,
    };
    for (i, j) in ta.overlap_pairs_ordered(&tb, pad) {
        // out of time: the caller (boolean_at) sees the expiry and discards this partial arrangement
        if ck_core::budget::poll() {
            break;
        }
        // the SSI / trim bounds keep the old, wider slack
        let (bi, bj) = (boxes_a[i], boxes_b[j]);
        let (f, g) = (fa[i], fb[j]);
        let (sf, sg) = (&a.face(f).surface, &b.face(g).surface);
        let bx = bi.union(&bj);
        let bounds = ssi_bounds(sf, sg, &bi, &bj, &bx, pad);
        // the march's chord length (the same expression as `ss::intersect_uncached`):
        // an SSI curve may stop this far short of a face's boundary edge
        let step = (bounds.hi - bounds.lo).len() / 64.0;
        let max_gap = 2.0 * step;
        let before = cuts.len();
        let skipped = SKIP_PAIRS.with(|sp| {
            let sp = sp.borrow();
            !sp.is_empty() && sp.contains(&(f, g))
        });
        let ssi = match hook.and_then(|h| h(f, g)) {
            _ if skipped => SsResult::Disjoint,
            Some(cs) if cs.is_empty() => SsResult::Disjoint,
            Some(cs) => SsResult::Curves(cs.into_iter().map(ss::SsCurve::Exact).collect()),
            None if apart(f, g, &mut loop_cache) => SsResult::Disjoint,
            None => {
                ss::take_plane_torus_closed_form();
                let r = ss::intersect(sf, sg, Some(bounds), tol);
                if ss::take_plane_torus_closed_form() {
                    closed_loops_on_faces(r, (a, f), (b, g), bounds, tol)
                } else {
                    r
                }
            }
        };
        // a surface pair that needed marching can take long on its own, and `poll` reads the clock only every few
        // calls: read it after each real intersection
        if ck_core::budget::expired() {
            break;
        }
        match ssi {
            SsResult::Disjoint => {}
            SsResult::Coincident => {
                // imprint each face's boundary onto the other
                for (src, sf_id, dst, df_id) in [(1usize, g, 0usize, f), (0usize, f, 1usize, g)] {
                    let sb = bodies[src];
                    for e in sb.face_edges(sf_id) {
                        let ed = sb.edge(e);
                        for (t0, t1) in trim(&ed.curve, (ed.t0, ed.t1), &[(bodies[dst], df_id)], &bx, tol, true, &mut loop_cache) {
                            cuts.push(CutSeg { curve: ed.curve.clone(), t0, t1, faces: vec![(dst, df_id)], soft: [false; 2], win: 0.0, at: [None; 2] });
                        }
                    }
                }
                arr.interacting_pairs += 1;
            }
            SsResult::Curves(cs) => {
                for c in cs {
                    // each curve is trimmed against both faces (hundreds of ms for a long fitted one): out of time, stop here
                    if ck_core::budget::expired() {
                        break;
                    }
                    let mut c = c;
                    extend_to_face_boundary(&mut c, &[(a, f), (b, g)], tol, max_gap);
                    let curve = c.curve().clone();
                    let r = curve.range();
                    let (mut touches, mut loose) = (vec![], vec![]);
                    let kept = trim_touches(&curve, r, &[(a, f), (b, g)], &bx, tol, false, &mut loop_cache, Some((&mut touches, &mut loose)));
                    super::bool_dbg!("ssi A{} x B{}: curve range {:?} p0 {:?} pm {:?} kept {:?}", f.idx(), g.idx(), r, curve.eval(r.0), curve.eval(0.5 * (r.0 + r.1)), kept);
                    // whole closed curve: kept pieces contiguous over one
                    // period (a relocated seam crossing splits the range)
                    let mut kept = kept;
                    let contiguous = !kept.is_empty() && kept.windows(2).all(|w| (w[0].1 - w[1].0).abs() <= 1e-12);
                    let whole = contiguous
                        && curve.period().is_some_and(|p| (kept[kept.len() - 1].1 - kept[0].0 - p).abs() <= 1e-9);
                    if whole && kept.len() > 1 && matches!(curve, Curve::Circle { .. } | Curve::Ellipse { .. }) {
                        // an interior break on a boundary edge (a seam that
                        // was not relocated) stays a split point
                        let start_pt = curve.eval(closed_start(kept[kept.len() - 1].1 - kept[0].0).0);
                        // a cut that is an existing edge (a tool's rim circle lying in the
                        // interior of the other face) keeps that edge's own start, so it
                        // never becomes the relocated-seam start: the seam crossing must
                        // stay a split point or the circle is not tied to the seam
                        let (w0, w1) = (kept[0].0, kept[kept.len() - 1].1);
                        let is_existing = [(a, f), (b, g)].iter().any(|&(bd, fc)| {
                            bd.face_edges(fc).into_iter().any(|e| {
                                let ed = bd.edge(e);
                                [0.13, 0.41, 0.77].iter().all(|&k| near_in_range(&ed.curve, (ed.t0, ed.t1), curve.eval(w0 + (w1 - w0) * k), tol))
                            })
                        });
                        for w in kept.windows(2) {
                            let p = curve.eval(w[0].1);
                            let on_edge = [(a, f), (b, g)].iter().any(|&(bd, fc)| {
                                bd.face_edges(fc).into_iter().any(|e| {
                                    let ed = bd.edge(e);
                                    near_in_range(&ed.curve, (ed.t0, ed.t1), p, tol)
                                })
                            });
                            if on_edge && (is_existing || p.dist(start_pt) > tol) {
                                extra.push(p);
                            }
                        }
                        kept = vec![(kept[0].0, kept[kept.len() - 1].1)];
                    }
                    let whole = whole && kept.len() == 1;
                    for (t0, t1) in kept {
                        // (a cut that is an existing edge keeps that edge's start)
                        let on_existing = whole
                            && [(a, f), (b, g)].iter().any(|&(bd, fc)| {
                                bd.face_edges(fc).into_iter().any(|e| {
                                    let ed = bd.edge(e);
                                    [0.13, 0.41, 0.77].iter().all(|&k| {
                                        let q = curve.eval(t0 + (t1 - t0) * k);
                                        near_in_range(&ed.curve, (ed.t0, ed.t1), q, tol)
                                    })
                                })
                            });
                        let (t0, t1) = if whole && !on_existing && matches!(curve, Curve::Circle { .. } | Curve::Ellipse { .. }) {
                            // keep the old start as a split point where a
                            // boundary edge (our seam) crosses it
                            let p = curve.eval(t0);
                            let on_edge = [(a, f), (b, g)].iter().any(|&(bd, fc)| {
                                bd.face_edges(fc).into_iter().any(|e| {
                                    let ed = bd.edge(e);
                                    near_in_range(&ed.curve, (ed.t0, ed.t1), p, tol)
                                })
                            });
                            if on_edge {
                                extra.push(p);
                            }
                            closed_start(t1 - t0)
                        } else {
                            (t0, t1)
                        };
                        let corner = |t: f64| loose.iter().find(|x: &&(f64, Vec3)| (x.0 - t).abs() <= 1e-12).map(|x| x.1);
                        let touch = |t: f64| touches.iter().any(|&s: &f64| (s - t).abs() <= 1e-12);
                        cuts.push(CutSeg { curve: curve.clone(), t0, t1, faces: vec![(0, f), (1, g)], soft: [touch(t0), touch(t1)], win: soft_window(tol, &bx), at: [corner(t0), corner(t1)] });
                    }
                }
            }
        }
        if cuts.len() > before {
            arr.interacting_pairs += 1;
        }
    }
    // ---- 1b. crossings between two cut curves of the same face pair: two branches of one intersection
    // (equal-size tubes meeting symmetrically, e.g. crossed blades) cross each other in their interiors
    // at a singular point; both must be split there or the face walk sees one edge in four directions.
    // (each crossing search can take long on near-coincident cuts: seconds for 12 copies of a revolved body a hair apart,
    // all of it here in the robust retry; out of time, the caller sees the expiry and discards the arrangement)
    'crossings: for i in 0..if super::robust() { cuts.len() } else { 0 } {
        for j in i + 1..cuts.len() {
            if cuts[i].faces == cuts[j].faces {
                if ck_core::budget::expired() {
                    break 'crossings;
                }
                cut_crossings(&cuts[i], &cuts[j], tol, &mut extra);
            }
        }
    }
    // ---- 1c. a cut end at a tangent touch (located to ~sqrt(tol) only) moves onto the exact point within its window
    // where the same touch is found another way: an original vertex, the exact end of another cut or a crossing. (The
    // tube's line lying in a cap plane ends exactly on the cap's rim, where the fitted tube-boss curve touches that rim:
    // left apart, the two leave a rim piece of 1e-6 to 1e-3 between them whose length depends on the math library.)
    snap_touch_ends(&mut cuts, bodies, &extra, tol);
    // ---- 2. vertex pool: original vertices, then cut ends
    let mut pts: Vec<Vec3> = vec![];
    for body in bodies {
        for v in body.vertex_ids() {
            pts.push(body.vertex(v).p);
        }
    }
    for c in &cuts {
        pts.push(c.corner(0));
        pts.push(c.corner(1));
    }
    pts.extend(extra.iter().copied());
    for &p in &pts {
        arr.vertex(p);
    }
    let pool = arr.verts.clone();
    // ---- 3. split original edges and cut segments at pool points on them
    // spatial index over the pool: a point can only split a curve piece
    // when it lies within `tol` of the piece, so lines / conics query the
    // pool by the piece's box instead of testing every point
    let pool_boxes: Vec<Aabb> = pool.iter().map(|&p| Aabb::new(p, p)).collect();
    let pool_bvh = Bvh::build(&pool_boxes);
    let split_params = |c: &Curve, t0: f64, t1: f64| -> Vec<f64> {
        let mut ts = vec![t0, t1];
        let cand: Option<Vec<usize>> = match c {
            Curve::Line { .. } | Curve::Circle { .. } | Curve::Ellipse { .. } => {
                let bb = curve_range_box(c, t0, t1);
                if bb.is_empty() || !(bb.diagonal().is_finite()) {
                    None
                } else {
                    Some(pool_bvh.query_box(&bb.padded(4.0 * tol + 1e-9)))
                }
            }
            // splines: the pool points within reach of the control-point hull of a span in range (a point
            // farther than `tol` from the curve can never split it)
            _ => curve_span_boxes(c, t0, t1).map(|bs| {
                let mut v: Vec<usize> = bs.iter().flat_map(|bb| pool_bvh.query_box(&bb.padded(REJECT_PAD * tol + 1e-9))).collect();
                v.sort_unstable();
                v.dedup();
                v
            }),
        };
        let n_cand = cand.as_ref().map_or(pool.len(), |c| c.len());
        for k in 0..n_cand {
            let p = pool[cand.as_ref().map_or(k, |c| c[k])];
            if !c.may_be_within(p, tol) {
                continue; // farther than `tol` from the whole curve: skip the closest-point search
            }
            let (t, d) = dist_in_range(c, (t0, t1), p);
            if d <= tol {
                let s = param_slack(c, t, tol);
                if t > t0 + s && t < t1 - s {
                    ts.push(t);
                }
            }
        }
        ts.retain(|t| t.is_finite()); // robustness: huge coordinates can yield NaN params
        ts.sort_by(f64::total_cmp);
        ts.dedup_by(|x, y| (*x - *y).abs() <= 1e-12);
        ts
    };
    // original edge pieces: (side, edge) -> [(arr edge, same_dir)]
    let mut pieces: Vec<Vec<Vec<(usize, bool)>>> = vec![vec![], vec![]];
    for (s, body) in bodies.iter().enumerate() {
        pieces[s] = vec![vec![]; body.edges.len()];
        for e in body.edge_ids() {
            let ed = body.edge(e);
            let ts = split_params(&ed.curve, ed.t0, ed.t1);
            // pool vertex of every breakpoint (the ends are the edge's own vertices)
            let mut bp: Vec<(f64, usize)> = ts
                .iter()
                .map(|&t| {
                    let p = if t == ed.t0 {
                        body.vertex(ed.v0).p
                    } else if t == ed.t1 {
                        body.vertex(ed.v1).p
                    } else {
                        ed.curve.eval(t)
                    };
                    (t, arr.vertex(p))
                })
                .collect();
            // a split point that welds to the vertex of its neighbour leaves a piece with no length between two
            // breakpoints of one vertex (the edge's curve ends a hair short of its vertex, so the vertex itself
            // projects inside the range and splits it): drop the interior breakpoint so the piece merges into its
            // neighbour; a zero-length closed piece makes the loop visit the vertex twice and the shell's Euler
            // characteristic odd
            let mut k = 1;
            while k + 1 < bp.len() {
                if bp[k].1 == bp[k - 1].1 || bp[k].1 == bp[k + 1].1 {
                    super::bool_dbg!("dropped a split of edge {} (side {s}) at t={} that welds to its neighbour's vertex", e.idx(), bp[k].0);
                    bp.remove(k);
                } else {
                    k += 1;
                }
            }
            let mut out = vec![];
            for w in bp.windows(2) {
                out.push(arr.edge(&ed.curve, w[0].0, w[1].0, w[0].1, w[1].1, Some((s, e))));
            }
            pieces[s][e.idx()] = out;
        }
    }
    // cut pieces
    let mut cut_edges: Vec<(usize, Vec<(usize, FaceId)>)> = vec![];
    for c in &cuts {
        let ts = split_params(&c.curve, c.t0, c.t1);
        for w in ts.windows(2) {
            let v0 = arr.vertex(if w[0] == c.t0 { c.corner(0) } else { c.curve.eval(w[0]) });
            let v1 = arr.vertex(if w[1] == c.t1 { c.corner(1) } else { c.curve.eval(w[1]) });
            if v0 == v1 && c.curve.eval(w[0]).dist(c.curve.eval(0.5 * (w[0] + w[1]))) <= tol {
                continue; // degenerate
            }
            let (ei, _) = arr.edge(&c.curve, w[0], w[1], v0, v1, None);
            cut_edges.push((ei, c.faces.clone()));
        }
    }
    // ---- 4. faces
    // (the cut pieces of each face, in cut order: scanning every piece per face was quadratic, 1e9 steps for a 100 x 100
    // pattern of holes cut at once)
    let mut face_cuts: ck_core::fxhash::FxHashMap<(usize, FaceId), Vec<usize>> = Default::default();
    for (ei, fs) in &cut_edges {
        for &key in fs {
            let list = face_cuts.entry(key).or_default();
            // (a piece listed twice for one face is taken once, as the scan below took it)
            if list.last() != Some(ei) {
                list.push(*ei);
            }
        }
    }
    for (s, body) in bodies.iter().enumerate() {
        for f in body.face_ids() {
            let face = body.face(f);
            let mut bound = vec![];
            let mut n_co = 0;
            for &l in &face.loops {
                let mut lp = vec![];
                for &c in &body.lp(l).coedges {
                    n_co += 1;
                    let ce = body.coedge(c);
                    let ps = &pieces[s][ce.edge.idx()];
                    if ce.rev {
                        for &(ei, same) in ps.iter().rev() {
                            lp.push((ei, same)); // rev XOR !same == same
                        }
                    } else {
                        for &(ei, same) in ps {
                            lp.push((ei, !same));
                        }
                    }
                }
                bound.push(lp);
            }
            let mut inner: Vec<usize> = vec![];
            if let Some(list) = face_cuts.get(&(s, f)) {
                let on_bound: ck_core::fxhash::FxHashSet<usize> = bound.iter().flatten().map(|&(x, _)| x).collect();
                let mut seen: ck_core::fxhash::FxHashSet<usize> = Default::default();
                for &ei in list {
                    if on_bound.contains(&ei) || !seen.insert(ei) {
                        continue;
                    }
                    inner.push(ei);
                }
            }
            arr.faces.push(ArrFace {
                side: s,
                face: f,
                surface: face.surface.clone(),
                sense: face.sense,
                name: face.name.clone(),
                absorbed: face.absorbed.clone(),
                bound,
                inner,
                n_coedges: n_co,
            });
        }
    }
    arr
}

/// See step 1c of [`imprint_hooked`]: each soft cut end goes to the nearest exact point within its window, at the
/// curve's closest parameter, when the curve passes within `tol` of that point (so the end welds to it) and the point
/// lies on the boundary of one of the cut's faces. (A soft end is a touch with a boundary edge of those faces, so the
/// exact point it stands for is on that boundary too; any other point the curve happens to pass near, as a vertex of an
/// unrelated face, would leave the end dangling inside a face or push it past the rim, by up to the window: about
/// 0.1 at the fuzzy tolerance 1e-3.)
fn snap_touch_ends(cuts: &mut [CutSeg], bodies: [&Body; 2], extra: &[Vec3], tol: f64) {
    if !cuts.iter().any(|c| c.soft[0] || c.soft[1]) {
        return;
    }
    let mut exact: Vec<Vec3> = vec![];
    for body in bodies {
        exact.extend(body.vertex_ids().map(|v| body.vertex(v).p));
    }
    for c in cuts.iter() {
        exact.extend((0..2).filter(|&k| !c.soft[k]).map(|k| c.corner(k)));
    }
    exact.extend(extra.iter().copied());
    for c in cuts.iter_mut() {
        for k in 0..2 {
            if !c.soft[k] {
                continue;
            }
            let t = if k == 0 { c.t0 } else { c.t1 };
            let p = c.curve.eval(t);
            // the nearest exact point within the window on the boundary of the cut's faces (ties: the first listed)
            let on_boundary = |q: Vec3| {
                c.faces.iter().any(|&(s, f)| {
                    bodies[s].face_edges(f).into_iter().any(|e| {
                        let ed = bodies[s].edge(e);
                        near_in_range(&ed.curve, (ed.t0, ed.t1), q, tol)
                    })
                })
            };
            let mut best: Option<(f64, Vec3)> = None;
            for &q in &exact {
                let d = q.dist(p);
                if d > tol && d < c.win && best.is_none_or(|(bd, _)| d < bd) && on_boundary(q) {
                    best = Some((d, q));
                }
            }
            let Some((_, q)) = best else { continue };
            // (the exact point may lie a little past the kept range: search the curve a range's length either side)
            let span = c.t1 - c.t0;
            let full = c.curve.range();
            let rr = (full.0.max(c.t0 - span), full.1.min(c.t1 + span));
            let rr = if rr.0.is_finite() && rr.1.is_finite() && rr.0 < rr.1 { rr } else { (c.t0, c.t1) };
            let (t2, d2) = dist_in_range(&c.curve, rr, q);
            if d2 > tol {
                continue;
            }
            // (the end stays the end: the projection must not pass the other end)
            let ok = if k == 0 { t2 < c.t1 } else { t2 > c.t0 };
            if ok {
                super::bool_dbg!("  touch end {t} moved to {t2} onto the exact point {q:?} ({:e} away)", p.dist(q));
                if k == 0 {
                    c.t0 = t2;
                } else {
                    c.t1 = t2;
                }
            }
        }
    }
}

/// `cs::intersect` of a face's boundary edge with the other face's surface, memoised by the exact inputs. Every open marched
/// curve of a face pair asks it for each edge near one of its ends, again for each curve of the pair and again in each
/// attempt of a boolean's ladder; with a free-form surface (a line against a B-spline net) one query is a scan of the net.
/// A pure function of its inputs; a search cut short by the budget (it then finds nothing) is not recorded.
/// A repeat counts the same work ([`ck_core::budget::tick`]): a work limit must not depend on what ran before on the thread.
fn edge_surface_hits(c: &Curve, r: (f64, f64), s: &Surface, tol: f64) -> cs::CsResult {
    thread_local! {
        static MEMO: std::cell::RefCell<ck_core::fxhash::FxHashMap<Vec<u64>, (cs::CsResult, u64)>> = std::cell::RefCell::new(Default::default());
    }
    let mut key = Vec::with_capacity(40);
    c.push_key(&mut key);
    s.push_key(&mut key);
    key.extend([r.0.to_bits(), r.1.to_bits(), tol.to_bits()]);
    if let Some((hit, work)) = MEMO.with(|m| m.borrow().get(&key).cloned()) {
        ck_core::budget::tick(work);
        return hit;
    }
    let work0 = ck_core::budget::work();
    let res = cs::intersect(c, r, s, tol);
    let work = ck_core::budget::work() - work0;
    if !ck_core::budget::ran_out() {
        MEMO.with(|m| {
            let mut m = m.borrow_mut();
            if m.len() >= 4096 {
                m.clear();
            }
            m.insert(key, (res.clone(), work));
        });
    }
    res
}

/// Whether a boundary hit `p` beyond the end sample `end` (whose neighbour is `next`) is so near that it should replace
/// the end sample rather than be added before it: within a quarter of the end chord.
fn short_gap(p: Vec3, end: Vec3, next: Vec3) -> bool {
    p.dist(end) < 0.25 * end.dist(next)
}

/// Clip a free-form SSI curve to the trimmed face boundary: the face's edge
/// meets the other face's surface at the point the curve should reach. If the
/// march stopped short of it, the point is appended; if it overshot (the blade
/// rail is nearly tangent to the cylinder, so the SSI marches a fraction of a
/// step past the rail), the overshooting samples are dropped and the endpoint
/// is replaced. Either way the curve is refitted so it really ends on the
/// shared rail. Unlike clustering endpoints in the vertex pool, this changes
/// the curve geometry, so the fragment walk sees the edge on the face boundary.
fn extend_to_face_boundary(c: &mut ss::SsCurve, faces: &[(&Body, FaceId)], tol: f64, max_gap: f64) {
    let (pts, curve, closed) = match c {
        ss::SsCurve::Exact(_) => return,
        ss::SsCurve::Fitted { pts, curve, closed } => (pts, curve, closed),
    };
    if *closed {
        super::bool_dbg!("extend_to_face_boundary: closed curve skipped (p0 {:?})", curve.eval(curve.range().0));
        return;
    }
    // Clip the overshoot only for the near-tangent free-form SSI of a periodic cylinder with a spline
    // (the blade hub fuse): an ordinary boolean curve that runs past a boundary edge is handled by
    // `trim` (or kept as-is), and clamping it here changes the result of unrelated booleans.
    let trim_ok = faces.len() == 2 && {
        let s = |i: usize| &faces[i].0.face(faces[i].1).surface;
        let cyl = |x: &Surface| matches!(x, Surface::Cylinder { .. }) && x.periods().0.is_some();
        let spl = |x: &Surface| matches!(x, Surface::BSpline(_));
        (cyl(s(0)) && spl(s(1))) || (cyl(s(1)) && spl(s(0)))
    };
    let r = curve.range();
    let p0 = curve.eval(r.0);
    let p1 = curve.eval(r.1);
    super::bool_dbg!("extend_to_face_boundary: open curve r {:?} p0 {:?} p1 {:?} max_gap {:.4} faces {}", r, p0, p1, max_gap, faces.len());
    let mut start: Option<(f64, Vec3)> = None;
    let mut end: Option<(f64, Vec3)> = None;
    // an endpoint already lying on a boundary edge (an exact hit within tol) is not dangling: leave it
    let (mut p0_on, mut p1_on) = (false, false);
    for &(body, f) in faces {
        for &(other_body, other_f) in faces {
            if std::ptr::eq(body, other_body) && f == other_f {
                continue;
            }
            let sg = &other_body.face(other_f).surface;
            for e in body.face_edges(f) {
                let ed = body.edge(e);
                let eb = crate::bvh::curve_range_box(&ed.curve, ed.t0, ed.t1).padded(max_gap + tol);
                if !eb.contains(p0) && !eb.contains(p1) {
                    continue;
                }
                super::bool_dbg!("extend: edge {:?} kind {:?} contains p0={} p1={}", e, ed.curve.kind(), eb.contains(p0), eb.contains(p1));
                let res = edge_surface_hits(&ed.curve, (ed.t0, ed.t1), sg, tol);
                for h in res.hits {
                    let d0 = h.p.dist(p0);
                    let d1 = h.p.dist(p1);
                    super::bool_dbg!("extend: hit d0={:.4} d1={:.4} max_gap={:.4}", d0, d1, max_gap);
                    p0_on |= d0 <= tol;
                    p1_on |= d1 <= tol;
                    if d0 <= max_gap && d0 > tol && start.is_none_or(|(bd, _)| d0 < bd) {
                        start = Some((d0, h.p));
                    }
                    if d1 <= max_gap && d1 > tol && end.is_none_or(|(bd, _)| d1 < bd) {
                        end = Some((d1, h.p));
                    }
                }
            }
        }
    }
    super::bool_dbg!("extend: start {:?} end {:?} max_gap {:.4}", start, end, max_gap);
    // Nearest sample of the marched polyline to the boundary hit: the curve may have marched a step
    // *past* the boundary (the blade rail is nearly tangent to the cylinder, so the SSI overshoots by a
    // fraction of a step). In that case the endpoint sample is replaced (and any samples beyond it are
    // dropped), rather than rejected on the tangent sign, so the curve really ends on the rail.
    let nearest = |pts: &[Vec3], p: Vec3| {
        pts.iter().enumerate().min_by(|a, b| a.1.dist(p).total_cmp(&b.1.dist(p))).map_or(0, |(i, _)| i)
    };
    let mut ext = false;
    if let Some((_, p)) = start {
        let t0 = curve.tangent(r.0);
        if t0.len() > 1e-12 && (p0 - p).dot(t0) > 0.0 {
            // a hit much nearer than the next sample moves the end sample onto it instead: a chord a fraction of its
            // neighbour's long rings in the interpolating cubic (a 1.6e-5 gap before a 0.4 chord put the fitted curve
            // 9e-4 off the surfaces over the first millimetre, so the piece there was trimmed away as Out)
            if pts.len() >= 2 && short_gap(p, pts[0], pts[1]) {
                pts[0] = p;
            } else {
                pts.insert(0, p);
            }
            ext = true;
        } else if trim_ok && !p0_on {
            let i = nearest(pts, p);
            if i > 0 {
                pts.drain(..i);
            }
            if let Some(first) = pts.first_mut() {
                *first = p;
                ext = true;
            }
        }
    }
    if let Some((_, p)) = end {
        let t1 = curve.tangent(r.1);
        if t1.len() > 1e-12 && (p - p1).dot(t1) > 0.0 {
            let n = pts.len();
            if n >= 2 && short_gap(p, pts[n - 1], pts[n - 2]) {
                pts[n - 1] = p;
            } else {
                pts.push(p);
            }
            ext = true;
        } else if trim_ok && !p1_on {
            let i = nearest(pts, p);
            if i + 1 < pts.len() {
                pts.truncate(i + 1);
            }
            if let Some(last) = pts.last_mut() {
                *last = p;
                ext = true;
            }
        }
    }
    super::bool_dbg!("extend: applied={} pts={}", ext, pts.len());
    if ext && pts.len() >= 2 {
        let deg = 3.min(pts.len() - 1);
        if let Ok(bs) = ck_geom::fit::interpolate(pts, deg, ck_geom::fit::Param::ChordLength) {
            *curve = Curve::BSpline(bs);
        }
    }
}

/// Trim curve `c` over `r` to the parts inside all `faces`. Breakpoints:
/// crossings with every boundary edge of every face (+ overlap ends).
/// Kept: intervals whose midpoint is not Out of any face and (unless
/// `allow_all_on`) not On the boundary of all of them.
/// Relative distance within which a tangent-contact breakpoint yields to an exact crossing (see [`trim`]).
const SOFT_SNAP: f64 = 2e-5; // x the size of the pair's box

/// The distance within which a tangent-contact breakpoint yields to an exact crossing: [`SOFT_SNAP`] of the pair's box,
/// or (a tangent hit is off by about sqrt(2 e R) for a curve fitted to e with curvature radius R near the contact: a
/// millimetre-sized round fitted to 1e-6 puts it 1e-3 away) 3 sqrt(tol), held under a twentieth of the box.
fn soft_window(tol: f64, bx: &Aabb) -> f64 {
    let diag = (bx.max - bx.min).len();
    (SOFT_SNAP * diag).max((3.0 * tol.sqrt()).min(0.05 * diag))
}

/// A line, circle or ellipse: an exact curve, whose crossings with another exact curve are found to rounding.
fn exact_curve(c: &Curve) -> bool {
    matches!(c, Curve::Line { .. } | Curve::Circle { .. } | Curve::Ellipse { .. })
}

/// Twice the stretch over which two curves that run tangent at `c1(t1)` = `c2(t2)` stay within `tol` of each other: they part
/// as `k s^2 / 2` for `k` the difference of their curvature vectors there, so the roots a touch can give lie within
/// `2 sqrt(2 tol / k)`. Two holes of radius 0.04 whose rims cross at a 2.6 degree angle (`k` = 50) part within 4e-4; a
/// line touching a circle of radius 0.05 within 6e-4. Infinite for two curves of equal curvature (parallel lines).
fn touch_window(c1: &Curve, t1: f64, c2: &Curve, t2: f64, tol: f64) -> f64 {
    let kvec = |c: &Curve, t: f64| {
        let [_, d1, d2] = c.derivs2_arr(t);
        let s2 = d1.dot(d1);
        (s2 > 0.0).then(|| (d2 - d1 * (d2.dot(d1) / s2)) * (1.0 / s2))
    };
    match (kvec(c1, t1), kvec(c2, t2)) {
        (Some(a), Some(b)) if (a - b).len() > 0.0 => 4.0 * (2.0 * tol / (a - b).len()).sqrt(),
        _ => f64::INFINITY,
    }
}

/// The part of either curve a touch may be smeared over, see [`end_touches`].
const TOUCH_SHARE: f64 = 0.05;

/// Where one of two curves ends on the other and runs tangent to it there, that end is where they meet. (The end curve of a
/// round leaves the edge of the wall it is tangent to in the round's corner.) The search finds the place only to within the
/// stretch over which the two stay within the tolerance of each other, 5e-3 for a round of radius 3: as hits or a short
/// overlap to one side of the corner or both, which would split the curves next to it. Those found within [`touch_window`]
/// of such an end give way to the end itself, where that is a small part ([`TOUCH_SHARE`]) of both curves: two that stay
/// together for longer, or a short one from end to end, do overlap.
fn end_touches(c: &Curve, r: (f64, f64), e: &Curve, re: (f64, f64), res: &mut cc::CcResult, bx: &Aabb, tol: f64) {
    if res.hits.is_empty() && res.overlaps.is_empty() {
        return;
    }
    let long = |c: &Curve, r: (f64, f64)| {
        let p = |i: usize| c.eval(r.0 + (r.1 - r.0) * i as f64 / 8.0);
        (0..8).map(|i| p(i).dist(p(i + 1))).sum::<f64>()
    };
    let most = (10.0 * soft_window(tol, bx)).min(TOUCH_SHARE * long(c, r).min(long(e, re)));
    let on_c = [re.0, re.1].map(|t| (dist_in_range(c, r, e.eval(t)), t)).map(|((t1, d), t2)| (t1, t2, d));
    let on_e = [r.0, r.1].map(|t| (dist_in_range(e, re, c.eval(t)), t)).map(|((t2, d), t1)| (t1, t2, d));
    for (t1, t2, d) in on_c.into_iter().chain(on_e) {
        let (ta, tb) = (c.tangent(t1), e.tangent(t2));
        if !(d <= tol) || ta.cross(tb).len() >= 0.1 * ta.len() * tb.len() {
            continue;
        }
        let (p, w) = (c.eval(t1), touch_window(c, t1, e, t2, tol).min(most));
        let near = |t: f64| c.eval(t).dist(p) < w;
        let n = res.hits.len() + res.overlaps.len();
        res.hits.retain(|h| !near(h.t1));
        res.overlaps.retain(|o| !(near(o.a.0) && near(o.a.1)));
        if res.hits.len() + res.overlaps.len() < n {
            res.hits.push(cc::CcHit { t1, t2, p });
        }
    }
}

fn trim(c: &Curve, r: (f64, f64), faces: &[(&Body, FaceId)], bx: &Aabb, tol: f64, allow_all_on: bool, cache: &mut LoopCache) -> Vec<(f64, f64)> {
    trim_touches(c, r, faces, bx, tol, allow_all_on, cache, None)
}

/// Where `c` passes the edge `e` of the face `faces[k]` within the edge's own tolerance but not within `tol`: the place on `c`,
/// and the point where the edge itself meets the other face. An edge of an imported solid can lie off a face it bounds (two
/// surfaces knitted together across a gap), and a cut that follows the face passes it at that distance.
fn loose_hits(c: &Curve, r: (f64, f64), faces: &[(&Body, FaceId)], k: usize, e: EdgeId, tol: f64) -> Vec<(f64, Vec3)> {
    let ed = faces[k].0.edge(e);
    let Some(&(body, f)) = faces.get(1 - k).filter(|_| faces.len() == 2) else { return vec![] };
    let near = cc::intersect(c, r, &ed.curve, (ed.t0, ed.t1), ed.tol);
    let on = near.hits.iter().filter(|h| c.eval(h.t1).dist(ed.curve.eval(h.t2)) > tol);
    let mut meets: Option<Vec<Vec3>> = None;
    on.filter_map(|h| {
        let p = c.eval(h.t1);
        let all = meets.get_or_insert_with(|| edge_surface_hits(&ed.curve, (ed.t0, ed.t1), &body.face(f).surface, tol).hits.iter().map(|x| x.p).collect());
        // (as far off as the tolerance where they cross square, further along the edge where they cross at a slant)
        all.iter().copied().filter(|q| q.dist(p) <= 4.0 * ed.tol).min_by(|x, y| x.dist(p).total_cmp(&y.dist(p))).map(|q| (h.t1, q))
    })
    .collect()
}

/// [`trim`], also listing the breakpoints kept for a tangent touch found as several roots (merged into one, located only to
/// within [`soft_window`]), and those at a loose edge with the point each is joined to ([`loose_hits`]; without the lists
/// loose edges are taken as exact).
#[allow(clippy::too_many_arguments)]
fn trim_touches(
    c: &Curve,
    r: (f64, f64),
    faces: &[(&Body, FaceId)],
    bx: &Aabb,
    tol: f64,
    allow_all_on: bool,
    cache: &mut LoopCache,
    lists: Option<(&mut Vec<f64>, &mut Vec<(f64, Vec3)>)>,
) -> Vec<(f64, f64)> {
    let (mut touches, mut loose) = lists.unzip();
    let r = crate::intersect::finite_range(c, r, bx.min, bx.max);
    if !(r.0.is_finite() && r.1.is_finite()) || r.1 - r.0 <= 0.0 {
        return vec![];
    }
    let mut ts = vec![r.0, r.1];
    let mut soft: Vec<f64> = vec![];
    // tangent touches of two exact curves (lines, circles, ellipses) and the stretch over which their curves stay within
    // the tolerance of each other there ([`touch_window`]): only roots that near are one touch
    let mut soft_exact: Vec<(f64, f64)> = vec![];
    // tangent touches of a fitted curve: hits and the ends of short overlaps (see below), which yield to an exact
    // crossing within the wider `soft_window`
    let mut soft_ov: Vec<f64> = vec![];
    // where the curve starts or stops running along a boundary edge (the ends of a long overlap)
    let mut anchors: Vec<Vec3> = vec![];
    // the vertices of the boundary edges met
    let mut verts: Vec<Vec3> = vec![];
    // an edge whose hull box stays clear of the curve's cannot meet it (every hit and overlap of cc::intersect lies
    // within 2 tol of both curves, a parameter slack past the range ends included): skip the intersection
    let hull = curve_hull_box(c, r.0, r.1).map(|b| b.padded(REJECT_PAD * tol + 1e-9));
    // (then span by span: the boxes of the curve's knot spans / arcs, built on first use, against the edge's)
    let mut spans: Option<Option<Bvh>> = None;
    for (k, &(body, f)) in faces.iter().enumerate() {
        for e in body.face_edges(f) {
            let ed = body.edge(e);
            if let Some(v) = loose.as_deref_mut().filter(|_| ed.tol > tol) {
                let reach = |b: Aabb| b.padded(ed.tol);
                if hull.as_ref().zip(curve_hull_box(&ed.curve, ed.t0, ed.t1)).is_none_or(|(h, eb)| h.overlaps(&reach(eb))) {
                    v.extend(loose_hits(c, r, faces, k, e, tol));
                }
            }
            if let (Some(h), Some(eb)) = (&hull, curve_hull_box(&ed.curve, ed.t0, ed.t1)) {
                if !h.overlaps(&eb) {
                    continue;
                }
                let sb = spans.get_or_insert_with(|| curve_span_boxes(c, r.0, r.1).map(|v| Bvh::build(&v.iter().map(|b| b.padded(REJECT_PAD * tol + 1e-9)).collect::<Vec<_>>())));
                if let (Some(sb), Some(es)) = (sb.as_ref(), curve_span_boxes(&ed.curve, ed.t0, ed.t1)) {
                    if !es.iter().any(|b| sb.any_overlap(b)) {
                        continue;
                    }
                }
            }
            verts.push(body.vertex(ed.v0).p);
            verts.push(body.vertex(ed.v1).p);
            let mut res = cc::intersect(c, r, &ed.curve, (ed.t0, ed.t1), tol);
            // a fitted (spline) curve on either side: its tangent touches are off by up to sqrt(2 e R), see `soft_window`
            let fitted = matches!(c, Curve::BSpline(_)) || matches!(ed.curve, Curve::BSpline(_));
            if fitted {
                end_touches(c, r, &ed.curve, (ed.t0, ed.t1), &mut res, bx, tol);
            }
            for h in &res.hits {
                // a hit where the two curves run (nearly) tangent is located only to ~sqrt(tol)
                let (ta, tb) = (c.tangent(h.t1), ed.curve.tangent(h.t2));
                if ta.len() > 1e-12 && tb.len() > 1e-12 && ta.cross(tb).len() < 0.1 * ta.len() * tb.len() {
                    if fitted {
                        soft_ov.push(h.t1);
                    } else if exact_curve(c) && exact_curve(&ed.curve) {
                        soft_exact.push((h.t1, touch_window(c, h.t1, &ed.curve, h.t2, tol)));
                    }
                    soft.push(h.t1);
                }
            }
            ts.extend(res.hits.iter().map(|h| h.t1));
            for o in res.overlaps {
                ts.push(o.a.0);
                ts.push(o.a.1);
                // a curve that touches an edge tangentially runs within tol of it over a short stretch (about
                // sqrt(2 tol R) each side for curvature radius R): a short overlap is that touch, as unsure as a
                // tangent hit (its ends are soft)
                if fitted && c.eval(o.a.0).dist(c.eval(o.a.1)) < soft_window(tol, bx) {
                    soft_ov.push(o.a.0);
                    soft_ov.push(o.a.1);
                } else {
                    anchors.push(c.eval(o.a.0));
                    anchors.push(c.eval(o.a.1));
                }
            }
        }
    }
    // (a pass by a loose edge next to a crossing found exactly, at the edge's end or where the edge does lie on the face, is
    // that crossing; one at the curve's own end, where the face's surface stops short of the edge, is that end)
    if let Some(v) = loose.as_deref_mut() {
        let near = |s: f64, t: f64, q: Vec3| c.eval(s).dist(q) <= 2.0 * q.dist(c.eval(t));
        v.retain(|&(t, q)| !ts[2..].iter().any(|&s| near(s, t, q)));
        for x in v.iter_mut() {
            x.0 = [r.0, r.1].into_iter().find(|&s| near(s, x.0, x.1)).unwrap_or(x.0);
        }
        ts.extend(v.iter().map(|x| x.0));
    }
    ts.sort_by(|x, y| x.total_cmp(y));
    ts.dedup_by(|x, y| (*x - *y).abs() <= 1e-12 || (*x - *y).abs() <= param_slack(c, *y, tol * 0.5));
    // a tangent contact with a boundary edge (a curve running along the line a face touches tangentially, e.g. a
    // blend face meeting a wall that bounds a joined boss) is found off by up to ~sqrt(tol), next to the exact
    // transversal crossing of the tool's own edge at the same place: only the exact one stays
    if !soft.is_empty() || !soft_ov.is_empty() {
        // (the curve's own ends are exact whatever touches them there)
        let inner = |t: f64| (t - r.0).abs() > 1e-12 && (t - r.1).abs() > 1e-12;
        let near = |v: &[f64], t: f64| v.iter().any(|&s| (s - t).abs() <= 1e-12);
        let is_soft = |t: f64| inner(t) && (near(&soft, t) || near(&soft_ov, t));
        let snap = SOFT_SNAP * (bx.max - bx.min).len();
        let snap_ov = soft_window(tol, bx);
        let hard: Vec<Vec3> = ts.iter().filter(|&&t| !is_soft(t)).map(|&t| c.eval(t)).collect();
        // (a fitted curve's touch yields within the wider window only to the curve's own ends and to where it starts or
        // stops running along an edge: the touch is then at a corner where that run ends, as a blend tool's section
        // curve ends at the tool's corner; next to a transversal crossing it keeps the narrow window)
        anchors.push(c.eval(r.0));
        anchors.push(c.eval(r.1));
        ts.retain(|&t| {
            if !is_soft(t) {
                return true;
            }
            let p = c.eval(t);
            // (a touch on a vertex of the faces' boundary is exact: the vertex is where the curves meet)
            let wide = near(&soft_ov, t) && !verts.iter().any(|q| q.dist(p) <= 2.0 * tol) && anchors.iter().any(|q| q.dist(p) > tol && q.dist(p) < snap_ov);
            !wide && !hard.iter().any(|q| q.dist(p) > tol && q.dist(p) < snap)
        });
        // one tangent touch, one breakpoint: a fitted curve touching a boundary edge (a cylinder-cylinder curve at the
        // top of its saddle, tangent to a cap's rim) crosses it numerically 2 to 4 times within ~sqrt(tol) of the
        // touch, and how many roots and where depends on the last bits of sin / cos (glibc vs the wasm's musl port).
        // The pieces between them are micro-edges that a later boolean welds shut into an open edge. A run of soft
        // breakpoints each within the soft window of the previous one is that one touch: keep its middle one.
        let win = soft_window(tol, bx);
        // (a touch of two exact curves is only as wide as their curves stay within the tolerance of each other there: two
        // roots of two circles that cross at a shallow angle 1.8e-3 apart, the ends of a 2e-5 lens where holes of radius
        // 0.04 overlap, are two crossings, not one touch, though they lie well within the 3e-3 window of a fitted curve)
        let win_at = |t: f64| {
            if near(&soft_ov, t) {
                return win;
            }
            soft_exact.iter().filter(|x| (x.0 - t).abs() <= 1e-12).map(|x| x.1).fold(win, f64::min)
        };
        let mut k = 0;
        while k < ts.len() {
            if !is_soft(ts[k]) {
                k += 1;
                continue;
            }
            let p0 = c.eval(ts[k]);
            let mut j = k;
            let mut w = win_at(ts[k]);
            // (chained: each within the window of the previous one, the whole run within two windows)
            let joins = |j: usize, w: f64| {
                c.eval(ts[j + 1]).dist(c.eval(ts[j])) < w && c.eval(ts[j + 1]).dist(p0) < 2.0 * w && c.eval(0.5 * (ts[j] + ts[j + 1])).dist(p0) < 2.0 * w
            };
            while j + 1 < ts.len() && is_soft(ts[j + 1]) && joins(j, w.min(win_at(ts[j + 1]))) {
                w = w.min(win_at(ts[j + 1]));
                j += 1;
            }
            if j > k {
                super::bool_dbg!("  soft touch: {} breakpoints within {win:e} merged", j - k + 1);
                let mid = ts[(k + j) / 2];
                ts.drain(k..=j);
                ts.insert(k, mid);
                // (only a touch found as several roots is that unsure: a single tangent root stays where it is)
                if let Some(v) = touches.as_deref_mut() {
                    v.push(mid);
                }
            }
            k += 1;
        }
    }
    let mut out: Vec<(f64, f64)> = vec![];
    super::bool_dbg!("  trim breakpoints {:?}", ts);
    for w in ts.windows(2) {
        if ck_core::budget::expired() {
            break;
        }
        let (t0, t1) = (w[0], w[1]);
        if c.eval(t0).dist(c.eval(t1)) <= tol && c.eval(t0).dist(c.eval(0.5 * (t0 + t1))) <= tol {
            continue;
        }
        let m = c.eval(0.5 * (t0 + t1));
        let mut all_on = true;
        let mut out_any = false;
        for &(body, f) in faces {
            let w = point_in_face_cached(body, f, m, tol, cache);
            super::bool_dbg!("  trim interval ({t0:.4},{t1:.4}) m={m:?} face {} -> {w:?}", f.idx());
            match w {
                Where::Out => out_any = true,
                Where::In => all_on = false,
                Where::On => {}
            }
        }
        if out_any || (all_on && !allow_all_on) {
            continue;
        }
        // (a pass by a loose edge that leaves the curve on both faces is no crossing)
        match out.last_mut().filter(|l| l.1 == t0 && loose.as_ref().is_some_and(|v| v.iter().any(|x| x.0 == t0))) {
            Some(l) => l.1 = t1,
            None => out.push((t0, t1)),
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::tests::{box_body, cyl_body};

    /// A work limit must come out the same whatever ran before on the thread: a repeat that is only looked up counts the work
    /// the search did.
    #[test]
    fn a_repeated_edge_surface_query_counts_the_same_work() {
        let (ku, n) = (vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], 4);
        let net = (0..n * n).map(|k| { let (i, j) = ((k / n) as f64, (k % n) as f64); Vec3::new(i, j, 0.3 * (i * 1.3).sin() * (j * 0.9).cos()) }).collect();
        let s = Surface::BSpline(Box::new(ck_geom::nurbs::bsurf::BSplineSurface::new(3, 3, ku.clone(), ku, n, n, net, None).unwrap()));
        let c = Curve::Line { o: Vec3::new(0.2, 0.4, -1.0), d: Vec3::new(2.4, 1.7, 2.0) };
        let ask = || {
            let w = ck_core::budget::work();
            (edge_surface_hits(&c, (0.0, 1.0), &s, 1e-6).hits.len(), ck_core::budget::work() - w)
        };
        let first = ask();
        assert!(first.0 > 0 && first.1 > 0, "{first:?}");
        assert_eq!(ask(), first);
    }

    /// A fitted arc of radius 3 that leaves a line at its end: the roots and the stretch found beside that end become the end.
    /// Two curves that stay together for a good part of either, or a short one that lies on the other from end to end, keep
    /// their overlap, however flat they are and however long they stay within the tolerance.
    #[test]
    fn a_touch_at_an_end_is_that_end_and_an_overlap_stays() {
        // y = k x^2 / 2 from `x0`, `len` long, as an exact quadratic
        let bend = |k: f64, x0: f64, len: f64| {
            let y = |x: f64| 0.5 * k * x * x;
            let (a, b) = (x0, x0 + len);
            let pts = vec![Vec3::new(a, y(a), 0.0), Vec3::new(0.5 * (a + b), 0.5 * k * a * b, 0.0), Vec3::new(b, y(b), 0.0)];
            Curve::BSpline(ck_geom::nurbs::bspline::BSplineCurve::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], pts).unwrap())
        };
        let line = Curve::line(Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0));
        let bx = Aabb { min: Vec3::new(-10.0, -10.0, -1.0), max: Vec3::new(10.0, 10.0, 1.0) };
        let tol = 1e-6;
        let run = |c: &Curve, e: &Curve, re: (f64, f64), hits: &[f64], overlaps: &[(f64, f64)]| {
            let foot = |t: f64| e.closest_param(c.eval(t)).clamp(re.0, re.1);
            let mut res = cc::CcResult::default();
            res.hits = hits.iter().map(|&t| cc::CcHit { t1: t, t2: foot(t), p: c.eval(t) }).collect();
            res.overlaps = overlaps.iter().map(|&(a, b)| cc::CcOverlap { a: (a, b), b: (foot(a), foot(b)) }).collect();
            end_touches(c, (0.0, 1.0), e, re, &mut res, &bx, tol);
            res
        };
        // radius 3, 4 long: within 1e-6 of the line for 2.4e-3
        let arc = bend(1.0 / 3.0, 0.0, 4.0);
        let r = run(&arc, &line, (-5.0, 5.0), &[4e-4], &[(1e-4, 6e-4)]);
        assert!(r.overlaps.is_empty() && r.hits.len() == 1 && r.hits[0].p.len() < 1e-9, "{r:?}");
        // a crossing of the two farther on is no part of the touch
        let r = run(&arc, &line, (-5.0, 5.0), &[4e-4, 0.5], &[]);
        assert!(r.hits.len() == 2 && r.hits.iter().any(|h| h.t1 == 0.5), "{r:?}");
        // nearly flat (radius 50 000): together for 0.3 of its 0.44, and a piece of 0.086 from end to end
        let flat = bend(2e-5, 0.0, 0.44);
        let r = run(&flat, &line, (-5.0, 5.0), &[], &[(0.0, 0.65)]);
        assert!(r.overlaps.len() == 1 && r.hits.is_empty(), "{r:?}");
        let short = bend(2e-5, 0.0, 0.086);
        let r = run(&short, &line, (-5.0, 5.0), &[], &[(0.0, 1.0)]);
        assert!(r.overlaps.len() == 1 && r.hits.is_empty(), "{r:?}");
        let r = run(&short, &line, (-5.0, 5.0), &[1.0], &[]);
        assert!(r.hits.len() == 1 && r.hits[0].t1 == 1.0, "{r:?}");
    }

    /// Two cuts of one face pair that run along each other (here the same line twice) have no crossing between them;
    /// two that cross at an angle are split at their crossing.
    #[test]
    fn cuts_side_by_side_have_no_crossing() {
        let seg = |o: Vec3, d: Vec3| CutSeg { curve: Curve::line(o, d), t0: 0.0, t1: 10.0, faces: vec![(0, FaceId(0)), (1, FaceId(0))], soft: [false; 2], win: 0.0, at: [None; 2] };
        let along = seg(Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0));
        let mut out = vec![];
        cut_crossings(&along, &seg(Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)), 1e-6, &mut out);
        assert!(out.is_empty(), "{out:?}");
        cut_crossings(&along, &seg(Vec3::new(5.0, -5.0, 0.0), Vec3::new(0.0, 1.0, 0.0)), 1e-6, &mut out);
        assert_eq!(out.len(), 1);
        assert!(out[0].dist(Vec3::new(5.0, 0.0, 0.0)) < 1e-9, "{out:?}");
    }

    /// A soft cut end snaps onto an exact point within its window only when that point lies on the boundary of the
    /// cut's faces: a point on the curve inside the face (here a crossing from elsewhere) leaves the end where it is,
    /// a point on the face's rim takes it.
    #[test]
    fn soft_end_snaps_only_onto_the_faces_boundary() {
        let tol = 1e-3; // the fuzzy retry tolerance: the window is about 0.095
        let a = box_body("F2", 0.0, 0.0, 40.0, 20.0, 0.0, 10.0);
        let b = cyl_body("F4", 100.0, 100.0, 1.0, 0.0, 1.0); // far away: none of its vertices is in reach
        let top = a.face_ids().find(|&f| a.face(f).name.id() == "F2.C1").expect("top face");
        let bx = Aabb::new(Vec3::new(0.0, 0.0, -20.0), Vec3::new(40.0, 10.0, 0.0));
        let win = soft_window(tol, &bx);
        assert!(win > 0.09, "{win}");
        // (the sketch plane is the ground: the box spans x 0..40, y 0..10 up, z -20..0)
        // a line on the top face along z = -10, its soft end 0.05 short of a point
        let seg = |x0: f64, x1: f64| CutSeg {
            curve: Curve::line(Vec3::new(0.0, 10.0, -10.0), Vec3::new(1.0, 0.0, 0.0)),
            t0: x0,
            t1: x1,
            faces: vec![(0, top)],
            soft: [false, true],
            win,
            at: [None; 2],
        };
        // inside the top face: not on its boundary, the end stays
        let mut cuts = vec![seg(5.0, 15.0)];
        snap_touch_ends(&mut cuts, [&a, &b], &[Vec3::new(15.05, 10.0, -10.0)], tol);
        assert_eq!(cuts[0].t1, 15.0);
        // on the face's rim (the edge x = 40): the end moves onto it
        let mut cuts = vec![seg(30.0, 39.95)];
        snap_touch_ends(&mut cuts, [&a, &b], &[Vec3::new(40.0, 10.0, -10.0)], tol);
        assert!((cuts[0].t1 - 40.0).abs() < 1e-9, "{}", cuts[0].t1);
        // both in reach: the nearer one inside the face is passed over for the one on the rim
        let mut cuts = vec![seg(30.0, 39.97)];
        snap_touch_ends(&mut cuts, [&a, &b], &[Vec3::new(39.985, 10.0, -10.0), Vec3::new(40.0, 10.0, -10.0)], tol);
        assert!((cuts[0].t1 - 40.0).abs() < 1e-9, "{}", cuts[0].t1);
    }

    #[test]
    fn box_cylinder_arrangement() {
        let a = box_body("F2", 0.0, 0.0, 40.0, 20.0, 0.0, 10.0);
        let b = cyl_body("F4", 20.0, 10.0, 5.0, -1.0, 11.0);
        let arr = imprint(&a, &b, 1e-6);
        // C0 and C1 of the box get one inner circle each (two pieces: it
        // starts at 0.62·2π and our tool seam splits it at 0); the tool
        // cylinder gets both circles inside
        let c0 = arr.faces.iter().find(|f| f.side == 0 && f.name.id() == "F2.C0").unwrap();
        assert_eq!(c0.inner.len(), 2);
        let (t0, _) = closed_start(std::f64::consts::TAU);
        assert!(c0.inner.iter().any(|&e| arr.edges[e].t0 == t0));
        let side = arr.faces.iter().find(|f| f.side == 1 && f.name.id() == "F4.S.e1").unwrap();
        assert_eq!(side.inner.len(), 4);
        assert!(side.touched());
        let s1 = arr.faces.iter().find(|f| f.side == 0 && f.name.id() == "F2.S.e1").unwrap();
        assert!(!s1.touched());
    }

    /// `plane_cone_apart` against the SSI + trim it stands in for: every pair it calls apart keeps no curve, and the
    /// walls that do cross the cone band are not called apart (a wall across the band whose boundary lies far
    /// outside it, with the band's section in the middle of the face, needs the foot segment).
    #[test]
    fn plane_cone_apart_is_lossless() {
        use crate::boolean::tests::top;
        use ck_geom::Vec2;
        use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
        let tol = 1e-6;
        // drafted circle: a cone band about the y axis, radius 5 at y = 0, height 2
        let lp = ProfileLoop::new(vec![ProfileSeg::circle("e1", Vec2::new(0.0, 0.0), 5.0)]);
        let prof = Profile::new(top(), vec![ProfileRegion { outer: lp, holes: vec![] }]);
        let cone = extrude("K", &prof, ExtrudeOpts { s0: 0.0, s1: 2.0, dir: None, draft: 0.2 }).unwrap();
        let cf = cone.face_ids().find(|&f| matches!(cone.face(f).surface, Surface::Cone { .. })).expect("cone face");
        let cases: [(&str, f64, f64, f64, f64, bool); 4] = [
            // (name, x0, y0, x1, y1, some wall crosses the band)
            ("far", 9.0, -1.0, 10.0, 1.0, false),  // radially outside the band
            ("core", -1.0, -1.0, 1.0, 1.0, false), // around the axis, inside the band
            ("cross", 4.0, -1.0, 6.0, 1.0, true),  // walls across the band
            ("chord", 3.0, -10.0, 4.0, 10.0, true), // x = 3 and 4 cut the band away from their boundary
        ];
        for (name, x0, y0, x1, y1, crosses) in cases {
            let bx = box_body(name, x0, y0, x1, y1, -1.0, 3.0);
            let mut cache = LoopCache::new();
            let mut any_kept = false;
            for f in bx.face_ids() {
                if !matches!(bx.face(f).surface, Surface::Plane { .. }) {
                    continue;
                }
                let apart = plane_cone_apart(&bx, f, &cone, cf, tol, &mut cache);
                let (b0, b1) = (face_box(&bx, f).padded(1e-3), face_box(&cone, cf).padded(1e-3));
                let un = b0.union(&b1);
                let mut kept = 0;
                if let SsResult::Curves(cs) = ss::intersect(&bx.face(f).surface, &cone.face(cf).surface, Some(Bounds { lo: un.min, hi: un.max }), tol) {
                    for c in cs {
                        let cu = c.curve();
                        kept += trim(cu, cu.range(), &[(&bx, f), (&cone, cf)], &un, tol, false, &mut cache).len();
                    }
                }
                assert!(!(apart && kept > 0), "{name}: face {} called apart but keeps {kept} pieces", bx.face(f).name.id());
                any_kept |= kept > 0;
                if !crosses && !matches!(bx.face(f).name.id().as_str(), s if s.ends_with("C0") || s.ends_with("C1")) {
                    assert!(apart, "{name}: wall {} not called apart", bx.face(f).name.id());
                }
            }
            assert_eq!(any_kept, crosses, "{name}");
        }
    }

    #[test]
    fn a_loose_weld_holds_only_where_the_tool_is() {
        let mut arr = Arrangement { tol: 1e-3, loose_in: Some(Aabb::new(Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0))), ..Default::default() };
        let d = Vec3::new(5e-4, 0.0, 0.0);
        let (near, far) = (Vec3::new(0.5, 0.5, 0.5), Vec3::new(9.0, 0.5, 0.5));
        assert_eq!((arr.vertex(near), arr.vertex(near + d)), (0, 0));
        assert_eq!((arr.vertex(far), arr.vertex(far + d), arr.vertex(far + d * 1e-3)), (1, 2, 1));
    }

    #[test]
    fn vertex_welding_across_grid_cell_boundaries() {
        let tol = 1e-6;
        let mut arr = Arrangement { tol, ..Default::default() };
        let cell = 2.0 * tol;
        // Points straddling exact multiples of 2*tol (positive, negative, and zero)
        let anchors = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(cell - 0.3 * tol, -cell + 0.3 * tol, 3.0 * cell - 0.4 * tol),
            Vec3::new(-5.0 * cell - 1e-16, 2.0 * cell + 1e-16, -1e-16),
        ];
        for (idx, &a) in anchors.iter().enumerate() {
            assert_eq!(arr.vertex(a), idx);
        }
        // Points within tol across cell boundaries must weld to their anchor
        for (idx, &a) in anchors.iter().enumerate() {
            let p_in = a + Vec3::new(0.55 * tol, -0.55 * tol, 0.55 * tol);
            assert!(p_in.dist(a) < tol);
            assert_eq!(arr.vertex(p_in), idx, "anchor {idx} failed to weld across cell boundary");
        }
        // Point just outside tol must get a new vertex
        let far = anchors[0] + Vec3::new(1.01 * tol, 0.0, 0.0);
        assert_eq!(arr.vertex(far), anchors.len());
    }
}

