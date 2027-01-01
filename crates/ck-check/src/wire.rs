// Adapted from brepkit v2.129.15 (MIT OR Apache-2.0), crates/check/src/validate/wire.rs
//! Loop closure / chaining and uv self-intersection of planar faces.

use crate::{face_ent, Issue};
use ck_geom::surface::Surface;
use ck_geom::Vec2;
use ck_topo::body::Body;

pub fn check(b: &Body, tol: f64, crossings: bool, ctl: &crate::Ctl, out: &mut Vec<Issue>) {
    for f in b.face_ids() {
        if ctl.expired() {
            return;
        }
        let face = b.face(f);
        let planar = matches!(face.surface, Surface::Plane { .. });
        if face.loops.is_empty() {
            // A closed analytic face (full sphere/torus) may legitimately have none.
            if planar {
                out.push(Issue { code: "FACE_NO_LOOP", entity: face_ent(b, f), detail: "planar face without a loop".into() });
            }
            continue;
        }
        if ck_topo::mass::undefined_wrapping_region(b, f) {
            out.push(Issue {
                code: "FACE_REGION_UNDEFINED",
                entity: face_ent(b, f),
                detail: "this face lies on a free-form surface that closes on itself and has one boundary loop that runs all the way round it, with no second loop or seam on the other side; its boundary does not say which part of the surface belongs to the face, so its area and volume cannot be computed".into(),
            });
        }
        for &l in &face.loops {
            if !b.lp(l).alive {
                continue;
            }
            let cs: &Vec<_> = &b.lp(l).coedges.iter().copied().filter(|&c| b.coedge(c).alive).collect();
            if cs.is_empty() {
                out.push(Issue { code: "LOOP_EMPTY", entity: face_ent(b, f), detail: "loop has no edges".into() });
                continue;
            }
            for i in 0..cs.len() {
                let (c, n) = (cs[i], cs[(i + 1) % cs.len()]);
                let (ve, vs) = (b.coedge_end(c), b.coedge_start(n));
                if ve != vs && b.vertex(ve).p.dist(b.vertex(vs).p) > tol.max(b.vertex(ve).tol).max(b.vertex(vs).tol) {
                    out.push(Issue {
                        code: "LOOP_OPEN",
                        entity: face_ent(b, f),
                        detail: format!("coedge {i} end != coedge {} start", (i + 1) % cs.len()),
                    });
                }
            }
        }
        if planar && crossings {
            self_intersection(b, f, ctl, out);
        }
    }
}

/// Adaptive uv polyline of one coedge: subdivide (min 2 levels, max 12) until
/// the parametric midpoint lies within `sag` of the chord. Pushes the start
/// point and interior points, not the end point (the next coedge's start).
#[allow(clippy::too_many_arguments)]
fn sample(b: &Body, c: ck_topo::body::CoedgeId, t0: f64, p0: Vec2, t1: f64, p1: Vec2, depth: u32, sag: f64, out: &mut Vec<Vec2>) {
    let tm = 0.5 * (t0 + t1);
    let pm = b.coedge_uv(c, tm, Some(p0));
    let d = p1 - p0;
    let l = d.len();
    let dev = if l < 1e-14 { (pm - p0).len() } else { d.cross(pm - p0).abs() / l };
    // a midpoint beyond the chord ends (cusp / overshoot) also needs refining
    let along = if l < 1e-14 { 0.0 } else { (pm - p0).dot(d) / (l * l) };
    let flat = dev <= sag && (0.0..=1.0).contains(&along);
    if depth >= 12 || (depth >= 2 && flat) {
        out.push(p0);
        out.push(pm);
        return;
    }
    sample(b, c, t0, p0, tm, pm, depth + 1, sag, out);
    sample(b, c, tm, pm, t1, p1, depth + 1, sag, out);
}

/// Polylines (uv) of each loop of a planar face. Within one loop, report
/// crossings between non-adjacent segments (`LOOP_SELF_INTERSECT`); between
/// different loops of the face (outer vs hole) report `LOOP_CROSS` only for a
/// true transversal crossing. Sampling is adaptive (chord sag below a tiny
/// fraction of the face size) and the crossing tolerance is scaled to that
/// sag, so thin annuli / near-concentric loops are not flagged.
fn self_intersection(b: &Body, f: ck_topo::body::FaceId, ctl: &crate::Ctl, out: &mut Vec<Issue>) {
    // size of the face in uv, from the vertices (sets the sag tolerance)
    let (mut lo, mut hi) = (Vec2::new(f64::MAX, f64::MAX), Vec2::new(f64::MIN, f64::MIN));
    let mut curved = false;
    for &l in &b.face(f).loops {
        if !b.lp(l).alive {
            continue;
        }
        for &c in b.lp(l).coedges.iter().filter(|&&c| b.coedge(c).alive) {
            let (t0, t1) = b.coedge_params(c);
            for k in 0..=4 {
                let p = b.coedge_uv(c, t0 + (t1 - t0) * k as f64 / 4.0, None);
                lo = Vec2::new(lo.x.min(p.x), lo.y.min(p.y));
                hi = Vec2::new(hi.x.max(p.x), hi.y.max(p.y));
            }
            curved |= !matches!(b.edge(b.coedge(c).edge).curve, ck_geom::curve::Curve::Line { .. });
        }
    }
    let size = (hi - lo).len().max(1e-9);
    let sag = if curved { (size * 1e-5).max(1e-9) } else { f64::INFINITY };
    let eps = if curved { sag.max(1e-6) } else { 1e-6 };
    let plane_frame = match &b.face(f).surface {
        Surface::Plane { frame } => Some(*frame),
        _ => None,
    };
    let mut polys: Vec<Vec<Vec2>> = vec![];
    // which points of each polyline are samples inside an edge (not its ends)
    let mut inner: Vec<Vec<bool>> = vec![];
    for &l in &b.face(f).loops {
        if !b.lp(l).alive {
            continue;
        }
        let mut pts: Vec<Vec2> = vec![];
        let mut mid: Vec<bool> = vec![];
        let cs: Vec<_> = b.lp(l).coedges.iter().copied().filter(|&c| b.coedge(c).alive).collect();
        for &c in &cs {
            let (t0, t1) = b.coedge_params(c);
            let ed = b.edge(b.coedge(c).edge);
            if sag.is_infinite() || matches!(ed.curve, ck_geom::curve::Curve::Line { .. }) {
                // straight edges: the end points are the whole polyline
                let p0 = b.coedge_uv(c, t0, pts.last().copied());
                pts.push(p0);
            } else if let (Some(pf), ck_geom::curve::Curve::Circle { frame: cf, r }) = (plane_frame, &ed.curve) {
                if cf.z.cross(pf.z).len() < 1e-9 && *r > 1e-12 {
                    // Exact dyadic subdivision matching `sample` (depth 2..=12): chord sag of a circular arc
                    // of sweep `dth` is `r * (1 - cos(dth / 2))`.
                    let cos_half = (1.0 - sag / *r).clamp(-1.0, 1.0);
                    let max_dth = 2.0 * cos_half.acos();
                    let span = (t1 - t0).abs();
                    let n_raw = if max_dth > 1e-9 { (span / max_dth).ceil() as usize } else { 4096 };
                    let n = n_raw.next_power_of_two().clamp(4, 4096);
                    let d0 = cf.o - pf.o;
                    let (cx, cy) = (d0.dot(pf.x), d0.dot(pf.y));
                    let (ux, uy) = (cf.x.dot(pf.x) * *r, cf.x.dot(pf.y) * *r);
                    let (vx, vy) = (cf.y.dot(pf.x) * *r, cf.y.dot(pf.y) * *r);
                    let dt = (t1 - t0) / n as f64;
                    pts.reserve(n);
                    for k in 0..n {
                        let (st, ct) = (t0 + dt * k as f64).sin_cos();
                        pts.push(Vec2::new(cx + ux * ct + vx * st, cy + uy * ct + vy * st));
                    }
                } else {
                    let p0 = b.coedge_uv(c, t0, pts.last().copied());
                    let p1 = b.coedge_uv(c, t1, Some(p0));
                    sample(b, c, t0, p0, t1, p1, 0, sag, &mut pts);
                }
            } else {
                let p0 = b.coedge_uv(c, t0, pts.last().copied());
                let p1 = b.coedge_uv(c, t1, Some(p0));
                sample(b, c, t0, p0, t1, p1, 0, sag, &mut pts);
            }
            if mid.len() < pts.len() {
                mid.push(false);
                mid.resize(pts.len(), true);
            }
        }
        polys.push(pts);
        inner.push(mid);
    }
    if let Some((a, c, i, j)) = first_crossing(&polys, &inner, eps, ctl) {
        out.push(Issue {
            code: if a == c { "LOOP_SELF_INTERSECT" } else { "LOOP_CROSS" },
            entity: face_ent(b, f),
            detail: format!("uv loops {a}/{c} cross at segments {i}/{j}"),
        });
    }
}

/// The first crossing between the segments of `polys` (closed polylines) in the order of the plain double loop: loop `a`,
/// then loop `c >= a`, then segment `i` of `a`, then segment `j` of `c`; `None` when none cross or `ctl` ran out.
fn first_crossing(polys: &[Vec<Vec2>], inner: &[Vec<bool>], eps: f64, ctl: &crate::Ctl) -> Option<(usize, usize, usize, usize)> {
    // Every segment of every loop, looked up through a uniform grid over the uv box (a plate with thousands of holes has
    // millions of segment pairs, nearly all far apart). The answer is the first crossing in the order of the plain
    // double loop: loop `a`, then loop `c >= a`, then segment `i` of `a`, then segment `j` of `c`.
    let segs: Vec<(usize, usize, Vec2, Vec2)> = polys
        .iter()
        .enumerate()
        .flat_map(|(a, p)| (0..p.len()).map(move |i| (a, i, p[i], p[(i + 1) % p.len()])))
        .collect();
    let bx = |s: &(usize, usize, Vec2, Vec2)| (s.2.x.min(s.3.x), s.2.y.min(s.3.y), s.2.x.max(s.3.x), s.2.y.max(s.3.y));
    let (mut glo, mut ghi) = (Vec2::new(f64::MAX, f64::MAX), Vec2::new(f64::MIN, f64::MIN));
    let mut ext = 0.0f64;
    let mut finite = 0usize;
    for s in &segs {
        let (x0, y0, x1, y1) = bx(s);
        if [x0, y0, x1, y1].iter().all(|v| v.is_finite()) {
            glo = Vec2::new(glo.x.min(x0), glo.y.min(y0));
            ghi = Vec2::new(ghi.x.max(x1), ghi.y.max(y1));
            ext += (x1 - x0).max(y1 - y0);
            finite += 1;
        }
    }
    let cs = if finite > 0 { (ext / finite as f64).max((ghi.x - glo.x).max(ghi.y - glo.y) / 1024.0).max(eps).max(1e-12) } else { 1.0 };
    let cell = |x: f64, y: f64| (((x - glo.x) / cs).floor() as i64, ((y - glo.y) / cs).floor() as i64);
    const BIG_SPAN: i64 = 64;
    let mut grid: ck_core::fxhash::FxHashMap<(i64, i64), Vec<u32>> = ck_core::fxhash::FxHashMap::default();
    // segments spanning many cells (a long bridge) or without a finite box are tested against everything instead
    let mut big: Vec<u32> = vec![];
    let mut is_big = vec![false; segs.len()];
    for (k, s) in segs.iter().enumerate() {
        let (x0, y0, x1, y1) = bx(s);
        let (c0, c1) = (cell(x0, y0), cell(x1, y1));
        if ![x0, y0, x1, y1].iter().all(|v| v.is_finite()) || c1.0 - c0.0 >= BIG_SPAN || c1.1 - c0.1 >= BIG_SPAN {
            big.push(k as u32);
            is_big[k] = true;
            continue;
        }
        for x in c0.0..=c1.0 {
            for y in c0.1..=c1.1 {
                grid.entry((x, y)).or_default().push(k as u32);
            }
        }
    }
    let mut stamp = vec![0u32; segs.len()];
    let mut cand: Vec<u32> = Vec::new();
    let mut found: Option<(usize, usize, usize, usize)> = None;
    for (k, s) in segs.iter().enumerate() {
        if ctl.poll() {
            return None;
        }
        let (a, i) = (s.0, s.1);
        let (sl, sh) = (Vec2::new(s.2.x.min(s.3.x) - eps, s.2.y.min(s.3.y) - eps), Vec2::new(s.2.x.max(s.3.x) + eps, s.2.y.max(s.3.y) + eps));
        cand.clear();
        if is_big[k] {
            cand.extend(0..segs.len() as u32);
        } else {
            let (c0, c1) = (cell(sl.x, sl.y), cell(sh.x, sh.y));
            for x in c0.0..=c1.0 {
                for y in c0.1..=c1.1 {
                    if let Some(v) = grid.get(&(x, y)) {
                        for &m in v {
                            if stamp[m as usize] != k as u32 + 1 {
                                stamp[m as usize] = k as u32 + 1;
                                cand.push(m);
                            }
                        }
                    }
                }
            }
            cand.extend(big.iter().copied());
        }
        for &m in &cand {
            let t = &segs[m as usize];
            let (c, j) = (t.0, t.1);
            // each pair once, with the segment of the earlier loop (or the earlier segment of one loop) first
            if c < a || (c == a && (j <= i || j == i + 1 || (i == 0 && j == polys[a].len() - 1))) {
                continue;
            }
            if t.2.x.min(t.3.x) > sh.x || t.2.x.max(t.3.x) < sl.x || t.2.y.min(t.3.y) > sh.y || t.2.y.max(t.3.y) < sl.y {
                continue;
            }
            if segments_cross(polys, inner, (a, i), (c, j), eps) && found.is_none_or(|f| (a, c, i, j) < f) {
                found = Some((a, c, i, j));
            }
        }
        // the plain loop is ordered by loop `a` first: once a later loop is reached no crossing can beat the one found
        if found.is_some_and(|f| a > f.0) {
            break;
        }
    }
    found
}

/// Segment `i` of polyline `a` crosses segment `j` of polyline `c` ([`proper_cross`]), or its end is a sample inside an edge
/// that lies on the other segment and the polyline goes on to the other side there: a crossing that happens to fall on a
/// sample is one all the same. (An edge's own end on the other segment stays a touch: a shared vertex or a pinch point.)
fn segments_cross(polys: &[Vec<Vec2>], inner: &[Vec<bool>], (a, i): (usize, usize), (c, j): (usize, usize), eps: f64) -> bool {
    let at = |l: usize, k: usize| polys[l][k % polys[l].len()];
    let (p, q, r, s) = (at(a, i), at(a, i + 1), at(c, j), at(c, j + 1));
    if proper_cross(p, q, r, s, eps) {
        return true;
    }
    let through = |l: usize, k: usize, p: Vec2, q: Vec2, o: usize, m: usize| {
        if !inner[l][(k + 1) % inner[l].len()] {
            return false;
        }
        let (r, s) = (at(o, m), at(o, m + 1));
        let len = (s - r).len();
        if len < 1e-12 {
            return false;
        }
        let along = (s - r).dot(q - r) / len;
        if ((s - r).cross(q - r) / len).abs() > eps || along < -eps || along > len + eps {
            return false;
        }
        let (d1, d2) = (side(&polys[o], &inner[o], m, q, p), side(&polys[o], &inner[o], m, q, at(l, k + 2)));
        d1 < -eps && d2 > eps || d1 > eps && d2 < -eps
    };
    through(a, i, p, q, c, j) || through(c, j, r, s, a, i)
}

/// How far point `x`, next to a point `q` on segment `m` of the closed polyline `poly`, stands off the polyline, with the sign
/// of its side: measured from the segment beside it, as the polyline runs on through the samples inside its edge (the line
/// of one segment drawn on past its end leaves a curve at once: a point of a second curve close to the first would look to
/// be on the far side). Past the end of the edge, where the polyline may turn any way, it is the line from `q` to `x` up to
/// there that counts.
fn side(poly: &[Vec2], inner: &[bool], m: usize, q: Vec2, x: Vec2) -> f64 {
    let n = poly.len();
    let mut m = m % n;
    let mut way = 0i32;
    for _ in 0..n {
        let (r, s) = (poly[m], poly[(m + 1) % n]);
        let len = (s - r).len();
        let step = if len < 1e-12 {
            // (two samples in one place: on the way it was going)
            if way == 0 {
                return 0.0;
            }
            way
        } else {
            let t = (s - r) * (1.0 / len);
            let u = t.dot(x - r);
            let step = if u < 0.0 { -1 } else if u > len { 1 } else { 0 };
            // (between two segments at a bend outward of both: off the sample they share)
            if step == 0 || step == -way {
                return t.cross(x - r);
            }
            let end = if step < 0 { m } else { (m + 1) % n };
            if !inner[end] {
                let (uq, ue) = (t.dot(q - r), if step < 0 { 0.0 } else { len });
                let w = if (u - uq).abs() < 1e-300 { 0.0 } else { ((ue - uq) / (u - uq)).clamp(0.0, 1.0) };
                return t.cross(q + (x - q) * w - r);
            }
            step
        };
        way = step;
        m = if step < 0 { (m + n - 1) % n } else { (m + 1) % n };
    }
    0.0
}

/// True when the segments cross strictly inside both. Endpoints that touch
/// the other segment (shared vertices, keyhole bridges that run back over each
/// other, pinch points where a loop revisits a vertex) are not crossings: the
/// test is on signed *distances* so float noise at a shared vertex cannot
/// flip a sign.
fn proper_cross(p: Vec2, q: Vec2, r: Vec2, s: Vec2, eps: f64) -> bool {
    let dist = |a: Vec2, b: Vec2, c: Vec2| {
        let l = (b - a).len();
        if l < 1e-12 { 0.0 } else { (b - a).cross(c - a) / l }
    };
    let (d1, d2, d3, d4) = (dist(r, s, p), dist(r, s, q), dist(p, q, r), dist(p, q, s));
    (d1 < -eps && d2 > eps || d1 > eps && d2 < -eps) && (d3 < -eps && d4 > eps || d3 > eps && d4 < -eps)
}

#[cfg(test)]
mod tests {
    use super::{first_crossing, proper_cross, segments_cross};
    use ck_geom::Vec2;
    fn v(x: f64, y: f64) -> Vec2 {
        Vec2::new(x, y)
    }
    #[test]
    fn real_crossing() {
        assert!(proper_cross(v(0., 0.), v(2., 2.), v(0., 2.), v(2., 0.), 1e-6));
    }
    #[test]
    fn shared_vertex_with_noise_is_not_a_crossing() {
        // two segments meeting at (42, ~1e-15) from opposite sides of the x axis
        assert!(!proper_cross(v(42.0, 1e-15), v(41.657, 1.722), v(41.657, -1.722), v(42.0, 0.0), 1e-6));
    }
    #[test]
    fn overlapping_bridge_is_not_a_crossing() {
        assert!(!proper_cross(v(0., 0.), v(5., 0.), v(5., 0.), v(0., 0.), 1e-6));
    }

    /// A polyline that goes through a line at one of its own points: a crossing when the point is a sample inside an edge,
    /// a touch when it is an edge's end, or when the polyline turns back there.
    #[test]
    fn a_crossing_on_a_sample_is_a_crossing() {
        let line = vec![v(0., -5.), v(0., 5.), v(-9., 5.), v(-9., -5.)];
        for (x, back, inside, want) in [(0.0, 2.0, true, true), (4e-7, 2.0, true, true), (0.0, 2.0, false, false), (0.0, -2.0, true, false), (-4e-7, -1.0, true, false)] {
            let path = vec![v(-2., 1.), v(x, 0.3), v(back, -1.), v(back - 1.0, -7.), v(-6., -7.), v(-6., 1.)];
            let inner = vec![vec![false; 4], vec![false, inside, false, false, false, false]];
            let ctl = crate::Ctl::unlimited();
            for polys in [vec![line.clone(), path.clone()], vec![path, line.clone()]] {
                let inner = if polys[0].len() == 4 { inner.clone() } else { inner.iter().rev().cloned().collect() };
                let hit = segments_hit(&polys, &inner, v(0.0, 0.3));
                assert_eq!(hit, want, "x {x} back {back} inside {inside}");
                assert_eq!(first_crossing(&polys, &inner, 1e-6, &ctl), brute(&polys, &inner, 1e-6));
            }
        }
    }

    /// A crescent of two half rounds that meet at both tips tangent to each other, a few thousandths apart between them (the
    /// end of a coil cut by a leg of the same wire): the chords of the two run through each other near the tips, the rounds
    /// do not. Two rounds that do change sides, far more than the chords stand off them, are found.
    #[test]
    fn a_thin_crescent_is_not_a_crossing() {
        let ctl = crate::Ctl::unlimited();
        let (r, pi) = (3.52, std::f64::consts::PI);
        let flagged = |n: usize, m: usize, skew: f64, off: &dyn Fn(f64) -> f64| {
            // (out along the full round, back along the other; its samples crowd to one end by `skew`)
            let mut pts: Vec<Vec2> = (0..n).map(|k| pi * k as f64 / n as f64).map(|t| v(r * t.cos(), r * t.sin())).collect();
            pts.extend((0..m).map(|k| k as f64 / m as f64).map(|u| pi * (1.0 - u - skew * (2.0 * pi * u).sin() / (2.0 * pi))).map(|t| v(r * t.cos(), (r + off(t)) * t.sin())));
            let inner = vec![(0..n + m).map(|k| k != 0 && k != n).collect::<Vec<_>>()];
            let seg = pi / n.min(m) as f64 * (1.0 + skew.abs());
            let eps = (r * (1.0 - (0.5 * seg).cos())).max(1e-6);
            let polys = vec![pts];
            assert_eq!(first_crossing(&polys, &inner, eps, &ctl), brute(&polys, &inner, eps));
            (first_crossing(&polys, &inner, eps, &ctl).is_some(), eps)
        };
        let mut found = 0;
        for n in [64, 128, 256, 512] {
            for m in [61, 90, 128, 255, 417, 512] {
                for skew in [0.0, 0.4, -0.7] {
                    for gap in [-0.0042, -0.0005, -0.00002, 0.0004, 0.003] {
                        assert!(!flagged(n, m, skew, &|_| gap).0, "{n} and {m} samples, skew {skew}, {gap} apart");
                    }
                    found += flagged(n, m, skew, &|t| 1.5 * (t - 1.3)).0 as usize;
                }
            }
        }
        assert_eq!(found, 72, "the rounds that do cross");
    }

    /// Any pair of segments whose crossing is found has an end at `p`.
    fn segments_hit(polys: &[Vec<Vec2>], inner: &[Vec<bool>], p: Vec2) -> bool {
        (0..polys[0].len()).any(|i| {
            (0..polys[1].len()).any(|j| {
                let near = |l: usize, k: usize| (polys[l][k % polys[l].len()] - p).len() < 1e-3;
                (near(0, i + 1) || near(1, j + 1)) && segments_cross(polys, inner, (0, i), (1, j), 1e-6)
            })
        })
    }

    /// The plain double loop over every segment pair that `first_crossing` replaces.
    fn brute(polys: &[Vec<Vec2>], inner: &[Vec<bool>], eps: f64) -> Option<(usize, usize, usize, usize)> {
        for (a, pa) in polys.iter().enumerate() {
            for (c, pc) in polys.iter().enumerate().skip(a) {
                for i in 0..pa.len() {
                    for j in 0..pc.len() {
                        if a == c && (j <= i || j == i + 1 || (i == 0 && j == pa.len() - 1)) {
                            continue;
                        }
                        if segments_cross(polys, inner, (a, i), (c, j), eps) {
                            return Some((a, c, i, j));
                        }
                    }
                }
            }
        }
        None
    }

    #[test]
    fn grid_search_finds_the_same_first_crossing_as_the_plain_loop() {
        let mut seed = 0x2545F4914F6CDD1Du64;
        let mut rnd = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let ctl = crate::Ctl::unlimited();
        let (mut with, mut without) = (0, 0);
        for case in 0..400 {
            let nloops = 1 + (rnd() * 6.0) as usize;
            let spread = if case % 4 == 0 { 100.0 } else { 10.0 };
            let mut polys: Vec<Vec<Vec2>> = (0..nloops)
                .map(|_| {
                    let (cx, cy, r) = (rnd() * spread, rnd() * spread, 0.5 + rnd() * 4.0);
                    let n = 3 + (rnd() * 30.0) as usize;
                    // a jittered ring, now and then with a long bridge point far away
                    (0..n)
                        .map(|k| {
                            let t = k as f64 / n as f64 * std::f64::consts::TAU;
                            let rr = if case % 7 == 0 && k == 1 { r * 60.0 } else { r * (0.8 + 0.4 * rnd()) };
                            v(cx + rr * t.cos(), cy + rr * t.sin())
                        })
                        .collect()
                })
                .collect();
            // (now and then a point of one ring on a side of another, and half the points samples inside an edge)
            for l in 1..polys.len() {
                if rnd() < 0.3 {
                    let (k, m) = ((rnd() * polys[l].len() as f64) as usize, (rnd() * polys[l - 1].len() as f64) as usize);
                    let at = (polys[l - 1][m] + polys[l - 1][(m + 1) % polys[l - 1].len()]) * 0.5;
                    polys[l][k] = at;
                }
            }
            let inner: Vec<Vec<bool>> = polys.iter().map(|p| p.iter().map(|_| rnd() < 0.5).collect()).collect();
            let want = brute(&polys, &inner, 1e-6);
            assert_eq!(first_crossing(&polys, &inner, 1e-6, &ctl), want, "case {case}");
            if want.is_some() {
                with += 1;
            } else {
                without += 1;
            }
        }
        assert!(with > 20 && without > 20, "the cases should cover both outcomes: {with} / {without}");
    }
}
