//! The fill's join check: how smoothly a finished fill meets the faces round it, measured on the result.
//!
//! This is independent of how the patch was built: every edge the patch shares with an older face is sampled and, at
//! each sample, the edge point is projected onto both faces' actual surfaces; the gap is the sum of the two distances
//! and the angle is the one between the two faces' outward normals at those feet. Nothing here trusts what the
//! construction says it built.
//!
//! * Samples: `n = clamp(ceil(length / 0.25 mm), 48, 400)` uniform in the edge parameter, end points included, so a
//!   defect wider than a quarter millimetre (or 1/400 of a long edge) cannot sit between two samples; the worst gap and
//!   the worst angle are then refined by a golden-section search between the neighbouring samples.
//! * Projection: a global closest-point search can fall to a domain corner of a spline patch and report a gap that is
//!   not there, and a plain Newton step that leaves the domain stops on its edge short of the foot. Every foot found is
//!   a real surface point, so its distance is an upper bound of the true one: each sample takes the nearest of the
//!   global foot and the feet that a bounded descent (damped Gauss-Newton, the domain bounds as an active set) reaches
//!   from the global foot and from the previous and the next sample's foot (a walk both ways). The gap can only be
//!   over-, never under-reported.
//! * Curvature (G2) and curvature rate (G3) are judged only when they are asked for and the angle is met: by the
//!   continuity analysis ([`crate::continuity::judge_edge`], the `continuity` query's measure) at the same sample count,
//!   its refined per-level maxima included; G3 needs both rates measured.
//! * Each sample gets the highest level whose tolerance it meets; the result's level is the lowest over all samples.
//!   A value equal to its tolerance (within 1e-9 relative) meets it.

use crate::continuity::{judge_edge, Kind, Settings};
use ck_core::linalg::Vec3;
use ck_geom::surface::Surface;
use ck_topo::body::{Body, EdgeId, Face, FaceId};

/// The measured join of a fill to its neighbours.
#[derive(Debug, Clone, PartialEq)]
pub struct Join {
    /// highest level every sample meets (0..=3), `None` when even the gap is over its tolerance somewhere or a joined
    /// edge could not be judged (`open` / `crowded`)
    pub reached: Option<u8>,
    /// largest gap (mm), normal angle (degrees), relative curvature difference and relative rate difference found
    /// (sampled and refined; `curvature` / `rate` only when G2 / G3 were judged, `rate`: `None` when not measured)
    pub gap: f64,
    pub angle: f64,
    pub curvature: f64,
    pub rate: Option<f64>,
    /// largest normal angle (degrees) away from the joined edges' end points (sampled, and refined about the worst such
    /// sample), and the largest at the end points themselves (ring corners, where the normals of a patch can be
    /// degenerate): `angle` is the larger of the two, and every level above uses all samples
    pub edge_angle: f64,
    pub corner_angle: f64,
    /// where the lowest level is reached (the worst sample of the worst level)
    pub at: Vec3,
    /// share of the joined length (0..=1) whose samples are within the gap and angle tolerances
    pub tangent_share: f64,
    /// per joined edge: (edge, its lowest level as `reached`, smallest sampled angle along it in degrees)
    pub edges: Vec<(EdgeId, Option<u8>, f64)>,
    /// joined edges with fewer than two faces (nothing to compare with)
    pub open: usize,
    /// joined edges with more than two faces (the patch was added on an edge that already bounded two faces)
    pub crowded: usize,
    /// samples taken (all joined edges)
    pub samples: usize,
}

/// `v <= tol`, with a value equal to its tolerance up to rounding counted as met.
pub fn within(v: f64, tol: f64) -> bool {
    v <= tol * (1.0 + 1e-9) + 1e-15
}

/// Samples of an edge of `len` mm.
pub fn sample_count(len: f64) -> usize {
    let n = (len / 0.25).ceil();
    if n.is_finite() {
        (n as usize).clamp(48, 400)
    } else {
        48
    }
}

fn newton_kind(s: &Surface) -> bool {
    matches!(s, Surface::BSpline(_) | Surface::Revolution { .. } | Surface::Extrusion { .. } | Surface::Screw { .. })
}

/// Foot of `q` on `s` from `seed`, inside the domain: damped Gauss-Newton with the bounds as an active set (a coordinate
/// on a bound that the step would push out is held there and the other one solved alone), each step accepted only when
/// it brings the point nearer. No fallback: the caller compares distances.
fn newton(s: &Surface, q: Vec3, seed: (f64, f64)) -> (f64, f64) {
    let ((u0, u1), (v0, v1)) = s.domain();
    let (lo_u, hi_u, lo_v, hi_v) = (u0.min(u1), u0.max(u1), v0.min(v1), v0.max(v1));
    let clamp = |u: f64, v: f64| (u.clamp(lo_u, hi_u), v.clamp(lo_v, hi_v));
    let (mut u, mut v) = clamp(seed.0, seed.1);
    let mut d2 = (s.eval(u, v) - q).dot(s.eval(u, v) - q);
    for _ in 0..40 {
        let d = s.derivs2(u, v);
        let r = d.p - q;
        let (f, g) = (d.du.dot(r), d.dv.dot(r));
        let (a, b, c) = (d.du.dot(d.du), d.du.dot(d.dv), d.dv.dot(d.dv));
        let solve = |fix_u: bool, fix_v: bool| -> (f64, f64) {
            match (fix_u, fix_v) {
                (false, false) => {
                    let det = a * c - b * b;
                    if det.abs() > 1e-30 * (a * c).max(1e-300) {
                        (-(f * c - g * b) / det, -(g * a - f * b) / det)
                    } else {
                        (if a > 1e-300 { -f / a } else { 0.0 }, if c > 1e-300 { -g / c } else { 0.0 })
                    }
                }
                (true, false) => (0.0, if c > 1e-300 { -g / c } else { 0.0 }),
                (false, true) => (if a > 1e-300 { -f / a } else { 0.0 }, 0.0),
                (true, true) => (0.0, 0.0),
            }
        };
        let (mut du, mut dv) = solve(false, false);
        let out_u = (u <= lo_u && du < 0.0) || (u >= hi_u && du > 0.0);
        let out_v = (v <= lo_v && dv < 0.0) || (v >= hi_v && dv > 0.0);
        if out_u || out_v {
            (du, dv) = solve(out_u, out_v);
        }
        if !(du.is_finite() && dv.is_finite()) || (du == 0.0 && dv == 0.0) {
            break;
        }
        // damped: halve until the point comes nearer
        let mut lam = 1.0;
        let mut moved = false;
        for _ in 0..30 {
            let (nu, nv) = clamp(u + lam * du, v + lam * dv);
            let p = s.eval(nu, nv) - q;
            let nd2 = p.dot(p);
            if nd2 < d2 {
                let small = (nu - u).abs() <= 1e-13 * (1.0 + u.abs()) && (nv - v).abs() <= 1e-13 * (1.0 + v.abs());
                u = nu;
                v = nv;
                d2 = nd2;
                moved = !small;
                break;
            }
            lam *= 0.5;
        }
        if !moved {
            break;
        }
    }
    (u, v)
}

/// One side of a joined edge: its face's surface and orientation.
struct Side<'a> {
    face: &'a Face,
}

impl Side<'_> {
    /// The nearest of the candidate feet of `q`: (u, v, distance). `global`: the global search is a candidate too
    /// (always when the surface has no Newton feet or no seed is given).
    fn foot(&self, q: Vec3, seeds: &[(f64, f64)], global: bool) -> (f64, f64, f64) {
        let s = &self.face.surface;
        let newton_ok = newton_kind(s) && !seeds.is_empty();
        let mut best = if global || !newton_ok {
            let (u, v) = s.closest_param(q);
            (u, v, s.eval(u, v).dist(q))
        } else {
            (0.0, 0.0, f64::INFINITY)
        };
        if newton_kind(s) && best.2.is_finite() {
            // polish the global foot too
            let (u, v) = newton(s, q, (best.0, best.1));
            let d = s.eval(u, v).dist(q);
            if d < best.2 {
                best = (u, v, d);
            }
        }
        if newton_ok {
            for &seed in seeds {
                let (u, v) = newton(s, q, seed);
                let d = s.eval(u, v).dist(q);
                if d < best.2 {
                    best = (u, v, d);
                }
            }
        }
        best
    }

    fn normal(&self, u: f64, v: f64) -> Vec3 {
        let n = self.face.surface.normal(u, v).normalize();
        if self.face.sense {
            n
        } else {
            n * -1.0
        }
    }
}

/// A measured sample: point, gap, angle (degrees) and the feet on both sides.
#[derive(Clone, Copy)]
struct Pt {
    at: Vec3,
    gap: f64,
    angle: f64,
    feet: [(f64, f64); 2],
}

fn angle_deg(a: Vec3, b: Vec3) -> f64 {
    a.cross(b).len().atan2(a.dot(b)).to_degrees()
}

/// Gap and angle at edge parameter `t`, the feet seeded by `seeds[side]`.
fn measure_at(body: &Body, e: EdgeId, sides: &[Side; 2], t: f64, seeds: [&[(f64, f64)]; 2], global: bool) -> Pt {
    let q = body.edge(e).curve.eval(t);
    let fa = sides[0].foot(q, seeds[0], global);
    let fb = sides[1].foot(q, seeds[1], global);
    let angle = angle_deg(sides[0].normal(fa.0, fa.1), sides[1].normal(fb.0, fb.1));
    Pt { at: q, gap: fa.2 + fb.2, angle, feet: [(fa.0, fa.1), (fb.0, fb.1)] }
}

/// Golden-section maximum of `f` over [lo, hi] (20 steps): the best point found.
fn refine(lo: f64, hi: f64, f: &dyn Fn(f64) -> (f64, Pt)) -> Option<Pt> {
    const PHI: f64 = 0.6180339887498949;
    if !(hi > lo) {
        return None;
    }
    let (mut a, mut b) = (lo, hi);
    let (mut x1, mut x2) = (b - (b - a) * PHI, a + (b - a) * PHI);
    let (mut f1, mut f2) = (f(x1), f(x2));
    let (mut bv, mut best) = if f1.0 > f2.0 { (f1.0, f1.1) } else { (f2.0, f2.1) };
    for _ in 0..20 {
        if f1.0 > f2.0 {
            b = x2;
            x2 = x1;
            f2 = f1;
            x1 = b - (b - a) * PHI;
            f1 = f(x1);
            if f1.0 > bv {
                bv = f1.0;
                best = f1.1;
            }
        } else {
            a = x1;
            x1 = x2;
            f1 = f2;
            x2 = a + (b - a) * PHI;
            f2 = f(x2);
            if f2.0 > bv {
                bv = f2.0;
                best = f2.1;
            }
        }
    }
    Some(best)
}

/// The samples of one joined edge (`n + 1` grid points, walked both ways, end points first and last), then the refined
/// worst gap and worst angle; and apart, the worst angle away from the end points, refined (`None` when that is already
/// the worst angle's refinement, or there is no inner sample).
fn edge_points(body: &Body, e: EdgeId, sides: &[Side; 2], n: usize) -> (Vec<Pt>, Option<Pt>) {
    let ed = body.edge(e);
    let ts: Vec<f64> = (0..=n).map(|i| ed.t0 + (ed.t1 - ed.t0) * i as f64 / n as f64).collect();
    // forward walk: each foot also seeded by the previous sample's
    let mut fwd: Vec<Pt> = Vec::with_capacity(n + 1);
    for (i, &t) in ts.iter().enumerate() {
        let s: [Vec<(f64, f64)>; 2] = if i == 0 { [vec![], vec![]] } else { [vec![fwd[i - 1].feet[0]], vec![fwd[i - 1].feet[1]]] };
        let p = measure_at(body, e, sides, t, [s[0].as_slice(), s[1].as_slice()], true);
        fwd.push(p);
    }
    // backward walk from the far end, seeded by the next sample's foot (the forward foot, global candidate included,
    // stays when it is nearer)
    let mut pts = fwd.clone();
    for i in (0..n).rev() {
        let s = [vec![pts[i + 1].feet[0]], vec![pts[i + 1].feet[1]]];
        let p = measure_at(body, e, sides, ts[i], [s[0].as_slice(), s[1].as_slice()], false);
        if p.gap < pts[i].gap {
            pts[i] = p;
        }
    }
    // refine the worst gap and the worst angle between their neighbouring samples
    let mut extra = vec![];
    for key in [0usize, 1] {
        let val = |p: &Pt| if key == 0 { p.gap } else { p.angle };
        let Some(wi) = (0..pts.len()).max_by(|&a, &b| val(&pts[a]).total_cmp(&val(&pts[b]))) else { continue };
        let (lo, hi) = (wi.saturating_sub(1), (wi + 1).min(n));
        let seeds = [vec![pts[lo].feet[0], pts[wi].feet[0], pts[hi].feet[0]], vec![pts[lo].feet[1], pts[wi].feet[1], pts[hi].feet[1]]];
        let f = |t: f64| {
            let p = measure_at(body, e, sides, t, [seeds[0].as_slice(), seeds[1].as_slice()], true);
            (val(&p), p)
        };
        if let Some(p) = refine(ts[lo], ts[hi], &f) {
            extra.push(p);
        }
    }
    // the worst angle away from the end points, when that is not the worst angle overall
    let worst = (0..pts.len()).max_by(|&a, &b| pts[a].angle.total_cmp(&pts[b].angle));
    let inner = (1..n).max_by(|&a, &b| pts[a].angle.total_cmp(&pts[b].angle));
    let inner_pt = match (worst, inner) {
        (Some(w), Some(wi)) if w != wi => {
            let (lo, hi) = (wi - 1, wi + 1);
            let seeds = [vec![pts[lo].feet[0], pts[wi].feet[0], pts[hi].feet[0]], vec![pts[lo].feet[1], pts[wi].feet[1], pts[hi].feet[1]]];
            let f = |t: f64| {
                let p = measure_at(body, e, sides, t, [seeds[0].as_slice(), seeds[1].as_slice()], true);
                (p.angle, p)
            };
            refine(ts[lo], ts[hi], &f).map(|p| if p.angle >= pts[wi].angle { p } else { pts[wi] }).or(Some(pts[wi]))
        }
        _ => None,
    };
    pts.extend(extra);
    (pts, inner_pt)
}

/// Rank for "lower is worse": None (gap) < G0 < .. < G3.
fn rank(l: Option<u8>) -> i32 {
    l.map_or(-1, |x| x as i32)
}

/// Measure the join between the faces `is_patch` selects and every other face of `body` they share an edge with.
/// `required` (0..=3): G2 / G3 are judged only when asked for; `tol` = [gap mm, angle deg, curvature, rate].
pub fn measure(body: &Body, is_patch: &dyn Fn(FaceId) -> bool, required: u8, tol: [f64; 4]) -> Join {
    measure_n(body, is_patch, required, tol, None)
}

/// [`measure`] with a fixed sample count per edge (`None`: [`sample_count`] of each edge's length).
pub fn measure_n(body: &Body, is_patch: &dyn Fn(FaceId) -> bool, required: u8, tol: [f64; 4], n: Option<usize>) -> Join {
    let required = required.min(3);
    let mut j = Join {
        reached: Some(required),
        gap: 0.0,
        angle: 0.0,
        edge_angle: 0.0,
        corner_angle: 0.0,
        curvature: 0.0,
        rate: None,
        at: Vec3::ZERO,
        tangent_share: 1.0,
        edges: vec![],
        open: 0,
        crowded: 0,
        samples: 0,
    };
    let mut worst: Option<(i32, f64)> = None;
    let mut note = |j: &mut Join, l: Option<u8>, excess: f64, at: Vec3| {
        if worst.map_or(true, |(wr, we)| rank(l) < wr || (rank(l) == wr && excess > we)) {
            worst = Some((rank(l), excess));
            j.at = at;
        }
    };
    let (mut len_all, mut len_tangent) = (0.0, 0.0);
    for e in body.edge_ids() {
        let fs = body.edge_faces(e);
        if !(fs.iter().any(|&f| is_patch(f)) && fs.iter().any(|&f| !is_patch(f))) {
            continue;
        }
        let cs = body.edge_coedges(e);
        if cs.len() != 2 || fs.len() != 2 {
            if cs.len() > 2 {
                j.crowded += 1;
            } else {
                j.open += 1;
            }
            j.reached = None;
            j.edges.push((e, None, f64::INFINITY));
            continue;
        }
        let sides = [Side { face: body.face(fs[0]) }, Side { face: body.face(fs[1]) }];
        let len = body.edge_length(e);
        let ne = n.unwrap_or_else(|| sample_count(len)).max(2);
        let (pts, inner_pt) = edge_points(body, e, &sides, ne);
        if let Some(p) = inner_pt {
            j.edge_angle = j.edge_angle.max(p.angle);
        }
        let grid = ne + 1;
        j.samples += pts.len();
        let w = len / grid as f64;
        let mut edge_level = Some(required);
        let mut min_angle = f64::INFINITY;
        for (i, p) in pts.iter().enumerate() {
            j.gap = j.gap.max(p.gap);
            j.angle = j.angle.max(p.angle);
            if i == 0 || i == ne {
                j.corner_angle = j.corner_angle.max(p.angle);
            } else {
                j.edge_angle = j.edge_angle.max(p.angle);
            }
            let l = if !within(p.gap, tol[0]) {
                None
            } else if !within(p.angle, tol[1]) {
                Some(0)
            } else {
                Some(required)
            };
            if i < grid {
                min_angle = min_angle.min(p.angle);
                len_all += w;
                if l.is_some() && within(p.angle, tol[1]) {
                    len_tangent += w;
                }
            }
            if rank(l) < rank(edge_level) {
                edge_level = l;
            }
            let excess = match l {
                None => p.gap / tol[0],
                Some(0) => p.angle / tol[1],
                _ => 0.0,
            };
            note(&mut j, l, excess, p.at);
        }
        // curvature and its rate: only when asked for and the edge is tangent everywhere
        if required >= 2 && rank(edge_level) >= 1 {
            let set = Settings { tol, n: ne as u32, required };
            let r = judge_edge(body, e, &set);
            let mut curv: u8 = required;
            for s in &r.samples {
                j.curvature = j.curvature.max(s.g2);
                if s.rate_ok {
                    j.rate = Some(j.rate.unwrap_or(0.0).max(s.g3));
                }
                let l = if !within(s.g2, tol[2]) {
                    1
                } else if required >= 3 && (!s.rate_ok || !within(s.g3, tol[3])) {
                    2
                } else {
                    required
                };
                curv = curv.min(l);
                if l < required {
                    let excess = if l == 1 { s.g2 / tol[2] } else if s.rate_ok { s.g3 / tol[3] } else { 0.0 };
                    note(&mut j, Some(l), excess, Vec3::new(s.at[0], s.at[1], s.at[2]));
                }
            }
            // the analysis' refined per-level maxima
            if let Kind::Judged { max, .. } = &r.kind {
                if let Some(m) = max[2] {
                    j.curvature = j.curvature.max(m);
                    if !within(m, tol[2]) {
                        curv = curv.min(1);
                    }
                }
                if required >= 3 {
                    if let Some(m) = max[3] {
                        j.rate = Some(j.rate.unwrap_or(0.0).max(m));
                        if !within(m, tol[3]) {
                            curv = curv.min(2);
                        }
                    }
                }
            }
            if rank(Some(curv)) < rank(edge_level) {
                edge_level = Some(curv);
            }
        }
        if rank(edge_level) < rank(j.reached) {
            j.reached = edge_level;
        }
        j.edges.push((e, edge_level, min_angle));
    }
    if len_all > 0.0 {
        j.tangent_share = len_tangent / len_all;
    }
    j
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tolerance_edges_and_counts() {
        assert!(within(0.010000000000000009, 0.01), "a gap equal to the tolerance up to rounding is met");
        assert!(within(0.1, 0.1));
        assert!(!within(0.1001, 0.1));
        assert!(!within(f64::NAN, 0.1), "NaN never meets a tolerance");
        assert_eq!(sample_count(1.0), 48);
        assert_eq!(sample_count(48.0), 192);
        assert_eq!(sample_count(1e6), 400);
        assert_eq!(sample_count(f64::NAN), 48);
    }
}
