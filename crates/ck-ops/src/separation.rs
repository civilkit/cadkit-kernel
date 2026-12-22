//! A plane between two solids, proved from their geometry alone (no boolean, no sampling of the faces).
//!
//! Along a unit direction `n`, every face gets an upper bound of `n·x` over the face (its support), from its surface
//! and its edges:
//! - a sphere or a torus: the support of the whole surface (`n·c + r`; `n·c + R·|n⊥| + r`), which holds for any piece of it;
//! - a plane: the largest support of its edges (a linear function over a region of a plane peaks on the region's boundary);
//! - a cylinder or a cone: the support of the surface over the axial range its edges span (the axial coordinate of a
//!   region of the surface peaks on its boundary as well), the apex included when the face reaches it without an edge
//!   there (an odd number of its loops wind round the axis);
//! - a spline surface: its control net (positive weights: the surface lies in the net's convex hull).
//!
//! Edges: a line by its two ends, an arc of a circle or an ellipse exactly, a spline curve by its control polygon. Every
//! bound is widened by the edge tolerances and by a rounding allowance. A face or an edge of any other kind has no bound
//! here, and then nothing is proved for its body.
//!
//! [`separation`] tries a few directions (the normals of the planar faces, the axes of the curved faces, the world
//! axes, the lines between the centres of the round faces and of the two boxes) and keeps the one with the largest
//! proved gap `min_b(n·x) − max_a(n·x)`. A positive gap: the two solids are at least that far apart along `n`, so they
//! share no point. A negative one: whatever they share lies in a slab that deep across `n` ([`slab_volume_bound`]
//! bounds its volume).

use ck_core::linalg::{Frame, Vec3};
use ck_geom::curve::Curve;
use ck_geom::surface::Surface;
use ck_topo::body::{Body, EdgeId, FaceId, LoopId};
use std::f64::consts::{PI, TAU};

/// Rounding allowance of a bound whose terms are of size `mag` (products and sums of coordinates, each good to ~1e-16
/// of its size).
fn slack(mag: f64) -> f64 {
    1e-12 * (1.0 + mag.abs())
}

/// The frame is orthonormal (a round surface on it is round): unit axes at right angles, to 1e-9.
fn orthonormal(f: &Frame) -> bool {
    let unit = |v: Vec3| (v.len() - 1.0).abs() <= 1e-9;
    unit(f.x) && unit(f.y) && unit(f.z) && f.x.dot(f.y).abs() <= 1e-9 && f.y.dot(f.z).abs() <= 1e-9 && f.z.dot(f.x).abs() <= 1e-9
}

/// Max of `a·cos t + b·sin t` over `t0 <= t <= t1` (exact: the peak `hypot(a, b)` when its angle falls in the range,
/// else the larger end).
fn trig_max(a: f64, b: f64, t0: f64, t1: f64) -> f64 {
    let m = a.hypot(b);
    if !(t1 - t0 < TAU) {
        return m;
    }
    let g = |t: f64| a * t.cos() + b * t.sin();
    let ends = g(t0).max(g(t1));
    let phi = b.atan2(a);
    let k = ((t0 - phi) / TAU).ceil();
    if phi + k * TAU <= t1 {
        m
    } else {
        ends.min(m)
    }
}

/// Upper bound of `n·x` over the control points of a spline (`None`: a weight that is not positive, or no points).
fn hull_max(pts: &[Vec3], weights: Option<&Vec<f64>>, n: Vec3) -> Option<f64> {
    if let Some(w) = weights {
        if w.len() != pts.len() || w.iter().any(|&x| !(x > 0.0) || !x.is_finite()) {
            return None;
        }
    }
    let mut m = f64::NEG_INFINITY;
    let mut mag = 0.0f64;
    for p in pts {
        m = m.max(n.dot(*p));
        mag = mag.max(p.len());
    }
    (m.is_finite()).then(|| m + slack(mag))
}

/// Upper bound of `n·x` (`n` a unit vector) over the edge, widened by the edge's tolerance. `None` for a curve kind
/// with no bound here.
pub fn edge_support(b: &Body, e: EdgeId, n: Vec3) -> Option<f64> {
    let ed = b.edge(e);
    let (t0, t1) = (ed.t0.min(ed.t1), ed.t0.max(ed.t1));
    if !(t0.is_finite() && t1.is_finite()) {
        return None;
    }
    let v = match &ed.curve {
        Curve::Line { .. } => {
            let (p, q) = (ed.curve.eval(t0), ed.curve.eval(t1));
            n.dot(p).max(n.dot(q)) + slack(p.len().max(q.len()))
        }
        Curve::Circle { frame, r } => {
            if !orthonormal(frame) {
                return None;
            }
            n.dot(frame.o) + trig_max(r * n.dot(frame.x), r * n.dot(frame.y), t0, t1) + slack(frame.o.len() + r.abs())
        }
        Curve::Ellipse { frame, a, b: bb } => {
            if !orthonormal(frame) {
                return None;
            }
            n.dot(frame.o) + trig_max(a * n.dot(frame.x), bb * n.dot(frame.y), t0, t1) + slack(frame.o.len() + a.abs() + bb.abs())
        }
        Curve::BSpline(s) => hull_max(&s.ctrl, s.weights.as_ref(), n)?,
        _ => return None,
    };
    (v.is_finite()).then(|| v + ed.tol.max(0.0))
}

/// The range of `z·x` over the edges (`z` a unit vector), each end widened as its edge's bound is.
fn edges_range(b: &Body, edges: &[EdgeId], z: Vec3) -> Option<(f64, f64)> {
    if edges.is_empty() {
        return None;
    }
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for &e in edges {
        hi = hi.max(edge_support(b, e, z)?);
        lo = lo.min(-edge_support(b, e, -z)?);
    }
    (lo.is_finite() && hi.is_finite()).then_some((lo, hi))
}

/// Points along the loop, in its order (each coedge's edge sampled from its start to its end).
fn loop_points(b: &Body, l: LoopId) -> Vec<Vec3> {
    let mut out = vec![];
    for &c in &b.lp(l).coedges {
        let co = b.coedge(c);
        let ed = b.edge(co.edge);
        let mut pts = ed.curve.sample(ed.t0, ed.t1, 64);
        if co.rev {
            pts.reverse();
        }
        out.extend(pts);
    }
    out
}

/// The face (on a cone about the frame's z axis, apex at `apex`) reaches the apex where no edge runs: an odd number of
/// its loops wind round the axis (the outer loop of a face holding the apex does, and the rims of a band are two). Any
/// doubt (a loop point on the axis, a step of more than a quarter turn) answers yes, which only widens the bound.
fn reaches_apex(b: &Body, f: FaceId, frame: &Frame, apex: Vec3, size: f64) -> bool {
    let mut odd = false;
    for &l in &b.face(f).loops {
        let pts = loop_points(b, l);
        if pts.len() < 3 {
            return true;
        }
        let mut total = 0.0;
        let mut prev: Option<f64> = None;
        for p in &pts {
            let w = *p - apex;
            let (x, y) = (w.dot(frame.x), w.dot(frame.y));
            if x.hypot(y) <= 1e-9 * (1.0 + size) {
                return true;
            }
            let a = y.atan2(x);
            if let Some(pa) = prev {
                let mut d = a - pa;
                while d > PI {
                    d -= TAU;
                }
                while d < -PI {
                    d += TAU;
                }
                if d.abs() > 0.5 * PI {
                    return true;
                }
                total += d;
            }
            prev = Some(a);
        }
        let turns = (total / TAU).round();
        if (total / TAU - turns).abs() > 0.25 {
            return true;
        }
        if (turns as i64) % 2 != 0 {
            odd = !odd;
        }
    }
    odd
}

/// Upper bound of `n·x` (`n` a unit vector) over the face. `None` when the face's surface (or an edge a bound needs) is
/// of a kind with no bound here.
pub fn face_support(b: &Body, f: FaceId, n: Vec3) -> Option<f64> {
    let face = b.face(f);
    let edges = b.face_edges(f);
    let etol = edges.iter().map(|&e| b.edge(e).tol).fold(0.0f64, f64::max);
    let v = match &face.surface {
        Surface::Plane { .. } => {
            if edges.is_empty() {
                return None;
            }
            let mut m = f64::NEG_INFINITY;
            for &e in &edges {
                m = m.max(edge_support(b, e, n)?);
            }
            m
        }
        Surface::Sphere { frame, r } => {
            if !orthonormal(frame) {
                return None;
            }
            n.dot(frame.o) + r.abs() * n.dot(frame.x).hypot(n.dot(frame.y)).hypot(n.dot(frame.z)) + slack(frame.o.len() + r.abs()) + etol
        }
        Surface::Torus { frame, major, minor } => {
            if !orthonormal(frame) {
                return None;
            }
            let nz = n.dot(frame.z);
            let np = n.dot(frame.x).hypot(n.dot(frame.y)); // |n⊥| from its parts, not sqrt(1 - nz²), which cancels for n near the axis
            let r = minor.abs();
            // (a spindle torus, minor > major, by the looser bound of its outer ring)
            let ext = if *major >= r { major * np + r * np.hypot(nz) } else { (major.abs() + r) * np + r * nz.abs() };
            n.dot(frame.o) + ext + slack(frame.o.len() + major.abs() + r) + etol
        }
        Surface::Cylinder { frame, r } => {
            if !orthonormal(frame) {
                return None;
            }
            let (lo, hi) = edges_range(b, &edges, frame.z)?;
            let z0 = frame.z.dot(frame.o);
            let (v0, v1) = (lo - z0, hi - z0);
            let nz = n.dot(frame.z);
            let np = n.dot(frame.x).hypot(n.dot(frame.y)); // |n⊥| from its parts, not sqrt(1 - nz²), which cancels for n near the axis
            n.dot(frame.o) + r.abs() * np + (v0 * nz).max(v1 * nz) + slack(frame.o.len() + r.abs() + v0.abs() + v1.abs()) + etol
        }
        Surface::Cone { frame, r, semi_angle } => {
            if !orthonormal(frame) {
                return None;
            }
            let k = semi_angle.tan();
            if !k.is_finite() {
                return None;
            }
            let (lo, hi) = edges_range(b, &edges, frame.z)?;
            let z0 = frame.z.dot(frame.o);
            let (mut v0, mut v1) = (lo - z0, hi - z0);
            if k.abs() > 1e-15 {
                let va = -r / k;
                let apex = frame.o + frame.z * va;
                let size = (v1 - v0).abs() + r.abs() + (va.abs() * k.abs());
                if va.is_finite() && reaches_apex(b, f, frame, apex, size) {
                    v0 = v0.min(va);
                    v1 = v1.max(va);
                }
            }
            let nz = n.dot(frame.z);
            let np = n.dot(frame.x).hypot(n.dot(frame.y)); // |n⊥| from its parts, not sqrt(1 - nz²), which cancels for n near the axis
            // |radius| · |n⊥| + v·nz is convex in v: its largest value over [v0, v1] is at an end
            let at = |v: f64| (r + v * k).abs() * np + v * nz;
            n.dot(frame.o) + at(v0).max(at(v1)) + slack(frame.o.len() + r.abs() + (v0.abs() + v1.abs()) * (1.0 + k.abs())) + etol
        }
        Surface::BSpline(s) => hull_max(&s.ctrl, s.weights.as_ref(), n)? + etol,
        _ => return None,
    };
    v.is_finite().then_some(v)
}

/// Upper bound of `n·x` (`n` a unit vector) over the whole body. `None` when a face has no bound here or the body
/// has no faces.
pub fn support(b: &Body, n: Vec3) -> Option<f64> {
    let mut m = f64::NEG_INFINITY;
    let mut any = false;
    for f in b.face_ids() {
        m = m.max(face_support(b, f, n)?);
        any = true;
    }
    (any && m.is_finite()).then_some(m)
}

/// The best plane [`separation`] found: along `dir`, `a` lies at or below `top` and `b` at or above `bottom`;
/// `gap = bottom - top`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Separation {
    pub dir: Vec3,
    pub gap: f64,
    pub top: f64,
    pub bottom: f64,
}

/// Centres of the round faces (sphere, torus) and axes of the turned ones (cylinder, cone, torus) and normals of the
/// planar ones.
fn shape_hints(b: &Body, centres: &mut Vec<Vec3>, dirs: &mut Vec<Vec3>) {
    for f in b.face_ids() {
        match &b.face(f).surface {
            Surface::Plane { frame } => dirs.push(frame.z),
            Surface::Sphere { frame, .. } => centres.push(frame.o),
            Surface::Torus { frame, .. } => {
                centres.push(frame.o);
                dirs.push(frame.z);
            }
            Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => dirs.push(frame.z),
            _ => {}
        }
    }
}

/// Centre of the box of the body's vertices and edges (a hint only).
fn box_centre(b: &Body) -> Vec3 {
    let (lo, hi) = b.bbox();
    (lo + hi) * 0.5
}

/// Directions [`separation`] tries: each once, both senses, at most `MAX_DIRS`.
const MAX_DIRS: usize = 256;

fn candidates(a: &Body, b: &Body) -> Vec<Vec3> {
    let mut ca = vec![];
    let mut cb = vec![];
    let mut dirs = vec![Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0)];
    shape_hints(a, &mut ca, &mut dirs);
    shape_hints(b, &mut cb, &mut dirs);
    dirs.push(box_centre(b) - box_centre(a));
    for p in ca.iter().take(16) {
        for q in cb.iter().take(16) {
            dirs.push(*q - *p);
        }
    }
    let mut out: Vec<Vec3> = vec![];
    for d in dirs {
        let l = d.len();
        if !(l > 1e-300) || !l.is_finite() {
            continue;
        }
        let d = d * (1.0 / l);
        for s in [d, -d] {
            if !out.iter().any(|o| o.dot(s) > 1.0 - 1e-12) {
                out.push(s);
            }
        }
        if out.len() >= MAX_DIRS {
            break;
        }
    }
    out
}

/// The direction with the largest proved gap between `a` (below) and `b` (above), see the module comment. `None` when a
/// face of either solid has no bound here, or either has no faces.
pub fn separation(a: &Body, b: &Body) -> Option<Separation> {
    if a.num_faces() == 0 || b.num_faces() == 0 {
        return None;
    }
    let mut best: Option<Separation> = None;
    for n in candidates(a, b) {
        let top = support(a, n)?;
        let bottom = -support(b, -n)?;
        let gap = bottom - top;
        if !gap.is_finite() {
            continue;
        }
        if best.map_or(true, |s| gap > s.gap) {
            best = Some(Separation { dir: n, gap, top, bottom });
        }
    }
    best
}

/// Upper bound of the volume of `a` that lies at or above `s.bottom` along `s.dir` (for a negative gap: all `a` can
/// share with the other solid): the slab's depth times the area of the faces of `a` that reach into it. (Going up
/// along `dir` from a point of `a` in the slab, the line leaves `a` through a face before `s.top`, so the slab's part of
/// `a` projects into the projection of those faces' parts in the slab.)
pub fn slab_volume_bound(a: &Body, s: &Separation) -> Option<f64> {
    let depth = (s.top - s.bottom).max(0.0);
    let mut reach = vec![];
    for f in a.face_ids() {
        if face_support(a, f, s.dir)? >= s.bottom {
            reach.push(f);
        }
    }
    let area = ck_topo::mass::faces_moments(a, &reach, Vec3::ZERO).area.abs();
    // (the face areas are quadratures, good to far better than 1%)
    area.is_finite().then(|| depth * area * 1.01)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::tests::{box_body, cyl_body};

    #[test]
    fn two_boxes_apart_are_separated_by_their_gap() {
        let a = box_body("A", 0.0, 0.0, 1.0, 1.0, 0.0, 1.0);
        let b = box_body("B", 2.0, 0.0, 3.0, 1.0, 0.0, 1.0);
        let s = separation(&a, &b).unwrap();
        assert!((s.gap - 1.0).abs() < 1e-9, "{s:?}");
        assert!((s.dir - Vec3::new(1.0, 0.0, 0.0)).len() < 1e-12, "{s:?}");
        // the other way round: the same gap, the other sense
        let s = separation(&b, &a).unwrap();
        assert!((s.gap - 1.0).abs() < 1e-9 && (s.dir + Vec3::new(1.0, 0.0, 0.0)).len() < 1e-12, "{s:?}");
    }

    #[test]
    fn overlapping_boxes_give_the_depth_and_a_volume_bound() {
        let a = box_body("A", 0.0, 0.0, 1.0, 1.0, 0.0, 1.0);
        let b = box_body("B", 0.75, 0.0, 2.0, 1.0, 0.0, 1.0);
        let s = separation(&a, &b).unwrap();
        assert!((s.gap + 0.25).abs() < 1e-9, "{s:?}");
        // the shared part is 0.25; the bound is the depth times the five faces reaching x >= 0.75
        let v = slab_volume_bound(&a, &s).unwrap();
        assert!((0.25..=0.25 * 5.0 * 1.02).contains(&v), "{v}");
    }

    #[test]
    fn cylinders_side_by_side_and_a_bite_of_2e_5() {
        let a = cyl_body("A", 0.0, 0.0, 1.0, 0.0, 1.0);
        let b = cyl_body("B", 2.5, 0.0, 1.0, 0.0, 1.0);
        let s = separation(&a, &b).unwrap();
        assert!((s.gap - 0.5).abs() < 1e-9, "{s:?}");
        let c = cyl_body("C", 1.99998, 0.0, 1.0, 0.0, 1.0);
        let s = separation(&a, &c).unwrap();
        assert!((s.gap + 2e-5).abs() < 1e-9, "{s:?}");
    }

    #[test]
    fn trig_max_finds_the_peak_or_the_larger_end() {
        // cos t peaks at 0
        assert!((trig_max(1.0, 0.0, -1.0, 1.0) - 1.0).abs() < 1e-15);
        assert!((trig_max(1.0, 0.0, 1.0, 2.0) - 1.0f64.cos()).abs() < 1e-15);
        // the peak 2π later counts
        assert!((trig_max(1.0, 0.0, 5.0, 7.0) - 1.0).abs() < 1e-15);
        // sin t over [0, π/2]: the end
        assert!((trig_max(0.0, 1.0, 0.0, 1.0) - 1.0f64.sin()).abs() < 1e-15);
        assert!((trig_max(0.0, 2.0, 0.0, TAU) - 2.0).abs() < 1e-15);
    }
}
