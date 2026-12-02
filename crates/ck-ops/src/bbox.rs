//! The extent of the faces that bulge past their boundary edges (a sphere cap, a torus piece, a revolved or
//! free-form face): `Body::bbox` and the edge samples of `agent::exact_bbox` only see vertices and edges, so a face
//! whose highest point lies inside its trim (the pole of a cap, the swell between two loft sections) was left out.
//!
//! For every such face the surface is sampled on a grid over the uv extent of its trim, keeping the samples inside the
//! trimmed region (the same inside test the boolean uses). For each of the six axis directions whose best sample
//! could reach beyond the box so far, a pattern search from that sample walks uphill inside the region until the step
//! is below 1e-9 of the face size, which makes smooth peaks (poles, torus crests, loft swells) exact, not sag-limited.
//! The work is bounded by `ck_core::budget`: after the limit the box keeps what the faces so far gave.
//! A face whose whole support (a sphere's ball box, a spline's control net) is already inside the box is skipped.

use crate::boolean::classify::{face_loops_uv, in_face_loops_seam};
use ck_core::linalg::Vec3;
use ck_geom::surface::Surface;
use ck_geom::Vec2;
use ck_topo::body::{Body, FaceId};

const GRID: usize = 17;
const DIRS: [Vec3; 6] = [Vec3 { x: 1.0, y: 0.0, z: 0.0 }, Vec3 { x: -1.0, y: 0.0, z: 0.0 }, Vec3 { x: 0.0, y: 1.0, z: 0.0 }, Vec3 { x: 0.0, y: -1.0, z: 0.0 }, Vec3 { x: 0.0, y: 0.0, z: 1.0 }, Vec3 { x: 0.0, y: 0.0, z: -1.0 }];

/// A box that holds the whole of `s`, when one is cheap to give.
fn support_box(s: &Surface) -> Option<(Vec3, Vec3)> {
    match s {
        Surface::Sphere { frame, r } => {
            let r = r.abs();
            Some((frame.o - Vec3::new(r, r, r), frame.o + Vec3::new(r, r, r)))
        }
        Surface::Torus { frame, major, minor } => {
            let r = major.abs() + minor.abs();
            Some((frame.o - Vec3::new(r, r, r), frame.o + Vec3::new(r, r, r)))
        }
        Surface::BSpline(b) if b.weights.is_none() => {
            let inf = f64::INFINITY;
            let (mut lo, mut hi) = (Vec3::new(inf, inf, inf), Vec3::new(-inf, -inf, -inf));
            for p in &b.ctrl {
                lo = lo.min(*p);
                hi = hi.max(*p);
            }
            Some((lo, hi))
        }
        // a parallel surface lies within |dist| of its base, so the base's box grows by that much
        Surface::Offset { base, dist } => {
            let (a, z) = support_box(base)?;
            let d = dist.abs();
            if !d.is_finite() {
                return None;
            }
            Some((a - Vec3::new(d, d, d), z + Vec3::new(d, d, d)))
        }
        _ => None,
    }
}

fn curved(s: &Surface) -> bool {
    matches!(s, Surface::Sphere { .. } | Surface::Torus { .. } | Surface::Revolution { .. } | Surface::BSpline(_) | Surface::Screw { .. } | Surface::Offset { .. } | Surface::Sweep(_) | Surface::Blend(_))
}

fn comp(p: Vec3, i: usize) -> f64 {
    [p.x, p.y, p.z][i]
}

/// Widen `lo`/`hi` to the extent of every curved face's interior. Returns `complete`: false when the work budget ran out
/// first, so the box may be smaller than the body (a bound only from below).
pub fn widen_by_faces(b: &Body, lo: &mut Vec3, hi: &mut Vec3) -> bool {
    let mut complete = true;
    for f in b.face_ids() {
        // work budget: once the feature / regen time is spent the box keeps what the faces so far gave, so a body
        // with very many free-form faces cannot hold the caller for longer than the budget. A face not reached can
        // make the box too small, so the caller is told (`complete` false)
        if ck_core::budget::expired() {
            return false;
        }
        if !curved(&b.face(f).surface) {
            continue;
        }
        if let Some((a, z)) = support_box(&b.face(f).surface) {
            if a.x >= lo.x && a.y >= lo.y && a.z >= lo.z && z.x <= hi.x && z.y <= hi.y && z.z <= hi.z {
                continue;
            }
        }
        complete &= widen_by_face(b, f, lo, hi);
    }
    complete
}

/// False when the budget stopped the sampling or the uphill search of this face.
fn widen_by_face(b: &Body, f: FaceId, lo: &mut Vec3, hi: &mut Vec3) -> bool {
    let mut complete = true;
    let face = b.face(f);
    let s = &face.surface;
    let loops = face_loops_uv(b, f);
    // the uv extent of the trim; a face with no boundary (a whole sphere) spans the surface's domain
    let (mut a, mut z) = (Vec2::new(f64::INFINITY, f64::INFINITY), Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY));
    for p in loops.iter().flatten() {
        a = Vec2::new(a.x.min(p.x), a.y.min(p.y));
        z = Vec2::new(z.x.max(p.x), z.y.max(p.y));
    }
    // a face with no boundary (a whole sphere) or whose loops only walk seams spans the surface's domain
    let whole = loops.iter().all(|l| l.len() < 3);
    let seam = face.loops.iter().any(|&l| crate::boolean::classify::seam_only(b, l));
    let ((du0, du1), (dv0, dv1)) = s.domain();
    if (whole || seam) && [du0, du1, dv0, dv1].iter().all(|v| v.is_finite()) {
        a = Vec2::new(du0, dv0);
        z = Vec2::new(du1, dv1);
    }
    if ![a.x, a.y, z.x, z.y].iter().all(|v| v.is_finite()) || z.x <= a.x || z.y <= a.y {
        return true;
    }
    let inside = |uv: Vec2| whole || in_face_loops_seam(b, f, uv, &loops, seam);
    let at = |i: usize, n: usize, lo: f64, hi: f64| lo + (hi - lo) * i as f64 / n as f64;
    let us: Vec<f64> = (0..=GRID).map(|i| at(i, GRID, a.x, z.x)).collect();
    let vs: Vec<f64> = (0..=GRID).map(|j| at(j, GRID, a.y, z.y)).collect();
    let pts = s.eval_grid(&us, &vs);
    // best inside sample per direction: (value, i, j)
    let mut best: [Option<(f64, usize, usize)>; 6] = [None; 6];
    let mut flo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut fhi = -flo;
    for i in 0..=GRID {
        if ck_core::budget::poll() {
            complete = false;
            break;
        }
        for j in 0..=GRID {
            let p = pts[i * (GRID + 1) + j];
            if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) || !inside(Vec2::new(us[i], vs[j])) {
                continue;
            }
            flo = flo.min(p);
            fhi = fhi.max(p);
            for (k, d) in DIRS.iter().enumerate() {
                let val = p.dot(*d);
                if best[k].map_or(true, |x| val > x.0) {
                    best[k] = Some((val, i, j));
                }
            }
        }
    }
    if !flo.x.is_finite() {
        return complete;
    }
    let diag = (fhi - flo).len().max(1e-9);
    for (k, d) in DIRS.iter().enumerate() {
        let Some((val, i, j)) = best[k] else { continue };
        let axis = k / 2;
        let cur = if k % 2 == 0 { comp(*hi, axis) } else { -comp(*lo, axis) };
        // a sample far below the box so far cannot reach it: one cell of a smooth face rises by less than a tenth of the face
        if val < cur - 0.1 * diag {
            continue;
        }
        let (mut u, mut v, mut cur_val) = (us[i], vs[j], val);
        let (mut su, mut sv) = ((z.x - a.x) / GRID as f64, (z.y - a.y) / GRID as f64);
        let (tu, tv) = (1e-9 * (z.x - a.x), 1e-9 * (z.y - a.y));
        let mut iters = 0;
        while (su > tu || sv > tv) && iters < 200 {
            if ck_core::budget::poll() {
                complete = false;
                break;
            }
            iters += 1;
            let mut moved = false;
            for (du, dv) in [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0), (1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
                let (nu, nv) = (u + du * su, v + dv * sv);
                let p = s.eval(nu, nv);
                let pv = p.dot(*d);
                if pv > cur_val && p.x.is_finite() && inside(Vec2::new(nu, nv)) {
                    (u, v, cur_val) = (nu, nv, pv);
                    moved = true;
                    break;
                }
            }
            if !moved {
                su *= 0.5;
                sv *= 0.5;
            }
        }
        let p = s.eval(u, v);
        *lo = lo.min(p);
        *hi = hi.max(p);
    }
    *lo = lo.min(flo);
    *hi = hi.max(fhi);
    complete
}

#[cfg(test)]
mod tests {
    use super::*;
    use ck_core::linalg::Frame;

    #[test]
    fn offset_support_box_grows_by_the_distance() {
        let base = Surface::Sphere { frame: Frame::identity(), r: 10.0 };
        let (a, z) = support_box(&Surface::Offset { base: Box::new(base), dist: -2.5 }).unwrap();
        assert!((z.x - 12.5).abs() < 1e-12 && (a.z + 12.5).abs() < 1e-12);
        let plane = Surface::Plane { frame: Frame::identity() };
        assert!(support_box(&Surface::Offset { base: Box::new(plane), dist: 1.0 }).is_none());
    }
}
