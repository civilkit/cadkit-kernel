//! Overlap witness (ck-ops/src/boolean/overlap.rs): an independent check that two solids share volume, used before a
//! boolean answers "nothing happened" (a cut that removes nothing, an intersect that leaves nothing).
//!
//! The boolean decides such answers from its intersection curves and the classification of their trimmed pieces. When
//! that machinery loses every curve (all pieces trimmed as outside both faces, as a two-lap revolved spline profile
//! once caused), the operands look disjoint although they overlap, and the answer is a silent wrong result. This check
//! uses none of it: it samples points on each operand's own faces (a uv grid kept inside the face's own trim loops)
//! and looks for one that lies inside the other solid (ray parity against the other's faces), farther than a clear
//! margin from its boundary. Both operands are first cut to one lap per closed-spline face (the same point sets). Such a point is
//! on the boundary of one solid and deep inside the other, so a ball around it holds material of both: the operands
//! overlap and the no-op answer is wrong. Points that only touch (a tool flush on a face, a point contact, a tool in a
//! hollow, an overlap thinner than the welding tolerances) never pass the margin.

use super::classify::{face_loops_uv_fine, in_loops, Solid};
use crate::bvh::Aabb;
use ck_geom::Vec3;
use ck_topo::body::{Body, FaceId};
use ck_topo::region::nearest_boundary_in;

/// Grid points per face direction (fewer when many faces are sampled, see `MAX_SAMPLES`).
const GRID: usize = 20;
/// Most grid points laid out per side, over all its sampled faces: the per-face grid shrinks (to no fewer than 4 x 4) when
/// many faces come near the other operand.
const MAX_SAMPLES: usize = 24_000;
/// Most candidate points tested per side (evenly strided over the candidates).
const MAX_TESTS: usize = 400;
/// Most points per side that pass the cheap screen and are confirmed by ray parity.
const MAX_CONFIRMS: usize = 64;

/// What one call did: the work is bounded by the constants above, whatever the face counts.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct WitnessStats {
    /// Faces sampled (both sides): only those whose box meets the other operand's box.
    pub faces_sampled: usize,
    /// Grid points laid out on them (both sides), before the trim-loop test.
    pub grid_points: usize,
    /// Points screened against the other operand (nearest boundary feature) after the first ray did not see them outside:
    /// at most `MAX_TESTS` per side.
    pub screened: usize,
    /// Points confirmed by ray parity: at most `MAX_CONFIRMS` per side.
    pub confirmed: usize,
}

/// A point that lies on the boundary of one operand and inside the other by more than the margin, and its depth (the
/// distance to the other's boundary). `None` when no such point was found (or the check does not apply: an operand
/// without faces or not closed). `tol` is the boolean's welding tolerance.
pub fn witness(a: &Body, b: &Body, tol: f64) -> Option<(Vec3, f64)> {
    witness_counted(a, b, tol).0
}

/// [`witness`] and the work it did (for tests that bound the cost).
#[doc(hidden)]
pub fn witness_counted(a: &Body, b: &Body, tol: f64) -> (Option<(Vec3, f64)>, WitnessStats) {
    witness_impl(a, b, tol, false)
}

/// [`witness`] that screens every candidate first and confirms them deepest first: the deepest confirmed point. For a
/// verdict that weighs the depth (an answer that changed no volume although the operands overlap by more than its
/// rounding), where the first point found may lie a hair inside a large overlap. The same bounded work as [`witness`].
pub fn witness_deepest(a: &Body, b: &Body, tol: f64) -> Option<(Vec3, f64)> {
    witness_impl(a, b, tol, true).0
}

fn witness_impl(a: &Body, b: &Body, tol: f64, deepest: bool) -> (Option<(Vec3, f64)>, WitnessStats) {
    let mut st = WitnessStats::default();
    if a.num_faces() == 0 || b.num_faces() == 0 || !closed(a) || !closed(b) {
        return (None, st);
    }
    // (edge boxes miss a face's bulge, a sphere face's box is that of its seam: pad by half the box's own size)
    let padded = |x: &Body| {
        let (lo, hi) = x.bbox();
        let d = (hi - lo).len();
        let p = Vec3::new(1.0, 1.0, 1.0) * (0.5 * d + 1e-9);
        (lo - p, hi + p, d)
    };
    let (alo, ahi, ad) = padded(a);
    let (blo, bhi, bd) = padded(b);
    if !(alo.x <= bhi.x && blo.x <= ahi.x && alo.y <= bhi.y && blo.y <= ahi.y && alo.z <= bhi.z && blo.z <= ahi.z) {
        return (None, st);
    }
    if !(ad.is_finite() && bd.is_finite()) {
        return (None, st);
    }
    let margin = (2000.0 * tol).max(1e-4 * ad.max(bd));
    // (two-lap closed-spline faces: every closest-parameter search may land on the other lap; same point sets)
    let (a1, b1) = (crate::offset::single_lap_body_with(a, true), crate::offset::single_lap_body_with(b, true));
    let (a, b) = (&a1, &b1);
    // Face boxes (padded to cover each face's bulge, the ones the ray test uses): a point can lie inside a solid only
    // within the union of its face boxes, and only a face whose box meets that union can hold such a point.
    let (sola, solb) = (Solid::new(a, tol), Solid::new(b, tol));
    let boxes = |s: &Solid| -> Vec<(FaceId, Aabb)> { s.face_boxes().filter(|(_, bb)| !bb.is_empty()).map(|(f, bb)| (f, bb.padded(margin))).collect() };
    let (fa, fb) = (boxes(&sola), boxes(&solb));
    let hull = |v: &[(FaceId, Aabb)]| v.iter().fold(Aabb::EMPTY, |h, (_, bb)| h.union(bb));
    let (ha, hb) = (hull(&fa), hull(&fb));
    if !ha.overlaps(&hb) {
        return (None, st);
    }
    let sa = samples(a, &fa, &hb, &mut st);
    let sb = samples(b, &fb, &ha, &mut st);
    // the tool's points inside the target first (the usual small tool), then the target's points inside the tool
    for (pts, other_hull, other_boxes, other, solid) in [(&sb, ha, &fa, a, &sola), (&sa, hb, &fb, b, &solb)] {
        let cand: Vec<Vec3> = pts.iter().copied().filter(|p| other_hull.contains(*p)).collect();
        let step = cand.len().div_ceil(MAX_TESTS).max(1);
        // A point first meets one ray (a point it sees outside is dropped), then the screen: the nearest boundary feature
        // of the other solid (its distance and the side it gives), searched over the faces in the order of their box
        // distance, stopping once a box lies farther than the best.
        // The side is not to be trusted on its own (at an edge where a plane runs tangent into a cylinder the edge's
        // pseudo-normal is near zero), so a point that passes is confirmed by ray parity against the other solid's faces
        // in six fixed directions: at least three rays must say inside and none outside.
        let mut confirms = 0;
        let mut order: Vec<(f64, FaceId)> = Vec::with_capacity(other_boxes.len());
        // (deepest first: the screened points and their depths, confirmed after the screen)
        let mut deep: Vec<(f64, Vec3)> = vec![];
        for p in cand.iter().step_by(step) {
            // (a point the first ray already sees outside can never be confirmed: the confirmation wants no outside vote)
            if solid.first_ray_vote(*p) == Some(false) {
                continue;
            }
            st.screened += 1;
            order.clear();
            order.extend(other_boxes.iter().map(|(f, bb)| (box_dist(bb, *p), *f)));
            order.sort_unstable_by(|x, y| x.0.total_cmp(&y.0));
            let mut best: Option<(f64, f64)> = None;
            for &(lb, f) in &order {
                if best.is_some_and(|(d, _)| lb > d) {
                    break;
                }
                if let Some((d, side)) = nearest_boundary_in(other, &[f], *p) {
                    if best.map_or(true, |(bd, _)| d < bd) {
                        best = Some((d, side));
                    }
                }
            }
            let Some((d, side)) = best else { continue };
            if d <= margin || side >= 0.0 {
                continue;
            }
            if deepest {
                deep.push((d, *p));
                continue;
            }
            if confirms >= MAX_CONFIRMS {
                break;
            }
            confirms += 1;
            st.confirmed += 1;
            let (ins, outs) = solid.ray_votes(*p);
            if ins >= 3 && outs == 0 {
                return (Some((*p, d)), st);
            }
        }
        deep.sort_by(|x, y| y.0.total_cmp(&x.0));
        for &(d, p) in deep.iter().take(MAX_CONFIRMS) {
            st.confirmed += 1;
            let (ins, outs) = solid.ray_votes(p);
            if ins >= 3 && outs == 0 {
                return (Some((p, d)), st);
            }
        }
    }
    (None, st)
}

/// A point of `inner`'s faces or edges that lies outside `outer` by more than the margin, and that distance: the check
/// of an answer that says `outer` holds all of `inner`. Edge points are taken too, as they need no surface parameters.
pub(crate) fn witness_outside(inner: &Body, outer: &Body, tol: f64) -> Option<(Vec3, f64)> {
    if inner.num_faces() == 0 || outer.num_faces() == 0 || !closed(inner) || !closed(outer) {
        return None;
    }
    let diag = |x: &Body| {
        let (lo, hi) = x.bbox();
        (hi - lo).len()
    };
    let size = diag(inner).max(diag(outer));
    if !size.is_finite() {
        return None;
    }
    let margin = (2000.0 * tol).max(1e-4 * size);
    let (i1, o1) = (crate::offset::single_lap_body_with(inner, true), crate::offset::single_lap_body_with(outer, true));
    let (inner, outer) = (&i1, &o1);
    let (solid_in, solid_out) = (Solid::new(inner, tol), Solid::new(outer, tol));
    let boxes: Vec<(FaceId, Aabb)> = solid_in.face_boxes().filter(|(_, bb)| !bb.is_empty()).map(|(f, bb)| (f, bb.padded(margin))).collect();
    let hull = boxes.iter().fold(Aabb::EMPTY, |h, (_, bb)| h.union(bb));
    let mut pts = samples(inner, &boxes, &hull, &mut WitnessStats::default());
    for e in inner.edge_ids() {
        let ed = inner.edge(e);
        pts.extend((0..9).map(|k| ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * (k as f64 + 0.5) / 9.0)));
    }
    let faces: Vec<FaceId> = outer.face_ids().collect();
    let step = pts.len().div_ceil(MAX_TESTS).max(1);
    let mut confirms = 0;
    for p in pts.into_iter().step_by(step) {
        // (the caller refuses when the time or work limit ran out: an unfinished search confirms nothing)
        if ck_core::budget::poll() {
            break;
        }
        if solid_out.first_ray_vote(p) == Some(true) {
            continue;
        }
        let Some((d, _)) = nearest_boundary_in(outer, &faces, p) else { continue };
        if d <= margin {
            continue;
        }
        if confirms >= MAX_CONFIRMS {
            break;
        }
        confirms += 1;
        let (ins, outs) = solid_out.ray_votes(p);
        if outs >= 3 && ins == 0 {
            return Some((p, d));
        }
    }
    None
}

/// Distance from `p` to the box (0 inside it).
fn box_dist(bb: &Aabb, p: Vec3) -> f64 {
    let c = p.max(bb.min).min(bb.max);
    (p - c).len()
}

/// Every edge has exactly two coedges (a seam's two sides count): a closed boundary the containment test can trust.
fn closed(b: &Body) -> bool {
    b.edge_ids().all(|e| b.edge_coedges(e).len() == 2)
}

/// Points on the faces of `b` whose box meets `near` (the other operand's): a uv grid over each face's trim-loop box, kept
/// where the point is inside the loops. The grid shrinks when many faces are sampled, so the total stays near `MAX_SAMPLES`.
fn samples(b: &Body, faces: &[(FaceId, Aabb)], near: &Aabb, st: &mut WitnessStats) -> Vec<Vec3> {
    let mut out = vec![];
    let near_faces: Vec<FaceId> = faces.iter().filter(|(_, bb)| bb.overlaps(near)).map(|(f, _)| *f).collect();
    st.faces_sampled += near_faces.len();
    let n = ((MAX_SAMPLES as f64 / near_faces.len().max(1) as f64).sqrt() as usize).clamp(4, GRID);
    for f in near_faces {
        let s = &b.face(f).surface;
        let loops = face_loops_uv_fine(b, f);
        let pts: Vec<_> = loops.iter().flatten().filter(|p| p.x.is_finite() && p.y.is_finite()).copied().collect();
        let open = loops.iter().all(|l| l.len() < 3);
        let ((u0, u1), (v0, v1)) = if open {
            // (a face without a real trim loop, such as a whole sphere: its domain)
            s.domain()
        } else {
            let (mut lo, mut hi) = (pts[0], pts[0]);
            for p in &pts {
                lo = ck_geom::Vec2::new(lo.x.min(p.x), lo.y.min(p.y));
                hi = ck_geom::Vec2::new(hi.x.max(p.x), hi.y.max(p.y));
            }
            ((lo.x, hi.x), (lo.y, hi.y))
        };
        if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite()) {
            continue;
        }
        st.grid_points += n * n;
        for i in 0..n {
            for j in 0..n {
                let uv = ck_geom::Vec2::new(u0 + (u1 - u0) * (i as f64 + 0.5) / n as f64, v0 + (v1 - v0) * (j as f64 + 0.5) / n as f64);
                if !open && !in_loops(s, uv, &loops) {
                    continue;
                }
                let p = s.eval(uv.x, uv.y);
                if p.is_finite() {
                    out.push(p);
                }
            }
        }
    }
    out
}
