//! Extend a B-spline sheet face across one of its sides by a distance, with any of the four shapes.
//!
//! Scope: a face on a B-spline surface bounded by four edges, one along each side of a rectangle of its surface's
//! parameters (a whole patch, or a patch cut to a parameter range, as `surfacePatch` makes them). The picked edge is
//! one of the four. With shape `same` the face's surface is continued naturally ([`super::natural`]): first over the
//! part of the surface the face does not use (the face is untrimmed on that side), then past the surface's own end by
//! the end spans' polynomial. With `linear`, `reflective` and `soft` the surface is cut at the edge and continued from
//! there ([`super::shaped`]): ruled along the end tangents (C1), the end piece mirrored (C1), or mirrored with the C2
//! condition (C2). A mirror step depends on how far it reaches, so the mirrored shapes are planned once for the
//! bracket of the distance solve and that one surface is cut where the length is reached. The new side is the iso-line where the length across the side, measured on the surface along the
//! iso-line through the middle of the picked edge's parameter range (not its geometric middle), equals the distance.
//!
//! The face must be such a rectangle: each of its four edges is checked to BE the iso-line of its side (129 points of
//! the edge, each within the edge's tolerance of the iso-line, the feet found by marching along the iso-line from the
//! edge's end with a local projection and required to run monotonically from one corner to the other), because the
//! rebuild replaces all four edges by iso-lines. A face trimmed by any other curve is refused.
//!
//! Every result is checked by measurements that do not use the construction; any failure refuses:
//! - the surface on the face's old region is unchanged: a certified bound of the deviation at the same parameters
//!   ([`deviation_bound`]: control-point differences on common Bezier cells, interval arithmetic) is within `tol`, and
//!   a 17 x 17 grid agrees (second opinion);
//! - at the old edge the new surface's one-sided derivatives (from the extension's side) equal the old surface's (from
//!   the face's side) at 17 points along the edge: to second order for `same` and `soft`, to first order for `linear`
//!   and `reflective` (relative 1e-7 for first, 1e-6 for second derivatives);
//! - no crease or kink on the old edge or inside the strip: at every knot there (the old edge included) whose
//!   multiplicity leaves the surface less than C2 in its parameter, the two sides are compared geometrically at 17
//!   points: normals within 1e-7 rad (G1) and, for `same` and `soft`, normal curvatures in three directions within 1e-6
//!   relative (G2), judged on the shape, so a parameter-only C1 knot of a smooth shape passes;
//! - the length across the side on the new surface, measured independently (chord sums, span by span, with two
//!   levels of Richardson extrapolation), is the distance (relative 1e-7);
//! - the new strip does not turn over or back: its normal stays within 90 degrees of the old edge's normal at the
//!   same place and the direction across the side within 90 degrees of its start. A 33 x 16 grid finds a plain turn;
//!   then it is proved on parameter boxes (each knot span of the strip, halved until it holds): interval hulls of the
//!   derivatives over a box and over the edge beside it (narrowed by the centred form) bound the angles of both to the
//!   edge's normal and direction across at the box's middle, which must add to less than 90 degrees. On a rational net
//!   each angle is also bounded from the hulls of the derivatives times the weight function (positive multiples of the
//!   derivatives, free of the division by the weight hull), and the smaller bound is used. A box that
//!   cannot be proved within the limits refuses ("could not be proved not to turn"), as does a point found turning;
//! - clearance, proved ([`self_clearance`]): the new surface over the strip stays more than a clearance `gap` (100
//!   times the model tolerance, at least twice the face's largest edge tolerance) from itself over the old face and
//!   over the strip, except at neighbouring points, where it is shown to be one graph over a plane (so it cannot
//!   overlap itself there). Proved by subdividing pairs of parameter boxes and bounding their control nets with
//!   outward-rounded intervals; not sampled. A strip lying on the face or coming back within `gap` of it is refused
//!   with the point found ("curls back"); one that comes so near that neither can be shown within the limits is
//!   refused too ("could not be proved clear"). A strip that only runs beside another part of the face (a wall) at
//!   more than `gap` is accepted. The old face is the new surface over the old rectangle, which the deviation bound
//!   above ties to the old surface within `tol` (far below `gap`). A surface closed in a direction (its two end rows
//!   within `tol` of each other, equal weights), with the face over the whole of it, is glued across that seam in the
//!   proof: the two sides of the seam are
//!   neighbours when the surface over both, unrolled across the seam, is one graph (a whole tube extended along its
//!   axis);
//! - `ck_check::validate` finds no kind of issue on the new face that the old body did not have (the checks that only
//!   judge closed solids left out: free edges, Euler count, volume).
//!
//! Refusals: `extendUnsupported` (the face is not bounded that way, the target is a surface, the surface does not
//! grow across the edge, a check failed), `extendFolds` (turns over or back, curls onto the face, a weight of the
//! continuation would not be positive, the distance is not reached), `invalidValue` (distance not above 0).

use super::natural::{extended, Side};
use super::shaped::{cut_at, shaped, Kind};
use super::{End, ExtendError, Shape};
use crate::intersect::surf_distance::{deviation_bound, self_clearance, Clearance, CLEARANCE_BUDGET};
use crate::patch_solid::{top_edges, top_loop};
use crate::surfacing::knit::BodyExt;
use ck_geom::curve2::Curve2;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::surface::Surface;
use ck_geom::Vec3;
use ck_topo::body::{Body, EdgeId, FaceId, VertexId};

fn unsupported(detail: impl Into<String>) -> ExtendError {
    ExtendError { code: "extendUnsupported", detail: detail.into() }
}

fn folds(detail: impl Into<String>) -> ExtendError {
    ExtendError { code: "extendFolds", detail: detail.into() }
}

/// The face's rectangle in the surface's parameters and the side the picked edge lies on.
struct Rect {
    u: (f64, f64),
    v: (f64, f64),
    side: Side,
    /// the loop runs counter-clockwise in (u, v)
    ccw: bool,
}

impl Rect {
    /// (cross, along) ranges: `cross` across the side, `along` along it.
    fn cross(&self) -> (f64, f64) {
        if self.side.across_u() {
            self.u
        } else {
            self.v
        }
    }
    fn along(&self) -> (f64, f64) {
        if self.side.across_u() {
            self.v
        } else {
            self.u
        }
    }
    /// The old side's cross parameter.
    fn edge_param(&self) -> f64 {
        let c = self.cross();
        if self.side.low() {
            c.0
        } else {
            c.1
        }
    }
}

/// (u, v) of the point `cross`, `along` for a side across `u` or `v`.
fn uv(side: Side, cross: f64, along: f64) -> (f64, f64) {
    if side.across_u() {
        (cross, along)
    } else {
        (along, cross)
    }
}

/// The cross parameter `tau` past the old side (`tau >= 0` moves outwards).
fn at(side: Side, c: f64, tau: f64) -> f64 {
    if side.low() {
        c - tau
    } else {
        c + tau
    }
}

/// (point, outward cross tangent `d/dtau`, along tangent) of `s` at `tau` past the side `c`.
fn frame(s: &BSplineSurface, side: Side, c: f64, tau: f64, along: f64) -> (Vec3, Vec3, Vec3) {
    let (u, v) = uv(side, at(side, c, tau), along);
    let d = s.derivs(u, v, 1);
    let (su, sv) = (d[1][0], d[0][1]);
    let sgn = if side.low() { -1.0 } else { 1.0 };
    if side.across_u() {
        (d[0][0], su * sgn, sv)
    } else {
        (d[0][0], sv * sgn, su)
    }
}

/// Length across the side on `s` from the old side `c` to `tau`, along the iso-line at `along`: five-point
/// Gauss-Legendre on `n` equal pieces of each knot span (the speed may jump at a knot, so no piece crosses one); 32
/// for [`cross_len`].
fn cross_len(s: &BSplineSurface, side: Side, c: f64, along: f64, tau: f64) -> f64 {
    cross_len_n(s, side, c, along, tau, 32)
}
fn cross_len_n(s: &BSplineSurface, side: Side, c: f64, along: f64, tau: f64, n: usize) -> f64 {
    const X: [f64; 5] = [-0.906_179_845_938_664, -0.538_469_310_105_683, 0.0, 0.538_469_310_105_683, 0.906_179_845_938_664];
    const W: [f64; 5] = [0.236_926_885_056_189, 0.478_628_670_499_366, 0.568_888_888_888_889, 0.478_628_670_499_366, 0.236_926_885_056_189];
    let knots = if side.across_u() { &s.knots_u } else { &s.knots_v };
    let mut cuts: Vec<f64> = knots.iter().map(|&k| if side.low() { c - k } else { k - c }).filter(|&x| x > 0.0 && x < tau).collect();
    cuts.push(0.0);
    cuts.push(tau);
    cuts.sort_by(f64::total_cmp);
    cuts.dedup();
    let mut sum = 0.0;
    for w2 in cuts.windows(2) {
        let h = (w2[1] - w2[0]) / n as f64;
        let mut part = 0.0;
        for k in 0..n {
            let m = w2[0] + (k as f64 + 0.5) * h;
            for (x, w) in X.iter().zip(W) {
                part += w * frame(s, side, c, m + 0.5 * h * x, along).1.len();
            }
        }
        sum += part * 0.5 * h;
    }
    sum
}

/// The same length measured another way: chord sums, extrapolated (Richardson, h^2 then h^4), span by span (the
/// expansion in even powers of h holds inside a polynomial piece, not across a knot): each knot span inside the strip
/// in `m`, `2 m` and `4 m` chords (`m` at least 32 and enough for 1024 over the strip), then doubled while two
/// successive extrapolations disagree (a span along which the speed or the bending changes much needs more), by more
/// than 1e-11 of the span's length plus its share of `floor`. None when a span has not settled at 256 m chords.
fn chord_len(s: &BSplineSurface, side: Side, c: f64, along: f64, tau: f64, floor: f64) -> Option<f64> {
    let knots = if side.across_u() { &s.knots_u } else { &s.knots_v };
    let mut cuts: Vec<f64> = knots.iter().map(|&k| if side.low() { c - k } else { k - c }).filter(|&x| x > 0.0 && x < tau).collect();
    cuts.push(0.0);
    cuts.push(tau);
    cuts.sort_by(f64::total_cmp);
    cuts.dedup();
    let m = (1024 / (cuts.len() - 1)).max(32);
    let pt = |x: f64| {
        let (u, v) = uv(side, at(side, c, x), along);
        s.eval(u, v)
    };
    let poly = |x0: f64, x1: f64, n: usize| -> f64 {
        let mut prev = pt(x0);
        let mut sum = 0.0;
        for k in 1..=n {
            let p = pt(x0 + (x1 - x0) * k as f64 / n as f64);
            sum += p.dist(prev);
            prev = p;
        }
        sum
    };
    let spans = (cuts.len() - 1) as f64;
    cuts.windows(2)
        .map(|w| {
            // Romberg on m, 2m, 4m chords, then on 2m, 4m, 8m, ... until two agree (to 256 m; None if they never do)
            let romberg = |a: f64, b: f64, c4: f64| {
                let (r1, r2) = (b + (b - a) / 3.0, c4 + (c4 - b) / 3.0);
                r2 + (r2 - r1) / 15.0
            };
            let mut k = m;
            let (mut a, mut b, mut c4) = (poly(w[0], w[1], k), poly(w[0], w[1], 2 * k), poly(w[0], w[1], 4 * k));
            let mut r = romberg(a, b, c4);
            while k < 64 * m {
                k *= 2;
                (a, b, c4) = (b, c4, poly(w[0], w[1], 4 * k));
                let next = romberg(a, b, c4);
                let settled = (next - r).abs() <= 1e-11 * next.abs() + floor / spans;
                r = next;
                if settled {
                    return Some(r);
                }
            }
            None
        })
        .sum()
}

/// The face's loop as (edge, uv at the coedge's start, middle and end, the coedge's pcurve), in loop order.
fn loop_uvs(b: &Body, f: FaceId, s: &BSplineSurface, tol: f64) -> Result<Vec<(EdgeId, [(f64, f64); 3], Option<Curve2>)>, ExtendError> {
    let face = b.face(f);
    let loops: Vec<_> = face.loops.iter().copied().filter(|&l| b.lp(l).alive).collect();
    if loops.len() != 1 {
        return Err(unsupported("the spline face has holes or no boundary"));
    }
    let cos: Vec<_> = b.lp(loops[0]).coedges.iter().copied().filter(|&c| b.coedge(c).alive).collect();
    if cos.len() != 4 {
        return Err(unsupported("the spline face is not bounded by four edges, one along each side of its surface"));
    }
    let mut out = vec![];
    for c in cos {
        let co = b.coedge(c);
        let ed = b.edge(co.edge);
        let etol = tol.max(ed.tol);
        let ts = if co.rev { [ed.t1, 0.5 * (ed.t0 + ed.t1), ed.t0] } else { [ed.t0, 0.5 * (ed.t0 + ed.t1), ed.t1] };
        let mut uvs = [(0.0, 0.0); 3];
        for (k, &t) in ts.iter().enumerate() {
            let p = ed.curve.eval(t);
            // the pcurve when it maps onto the edge's point, else the closest point on the surface
            let from_pc = co.pcurve.as_ref().map(|pc| pc.eval(t)).filter(|q| s.eval(q.x, q.y).dist(p) <= etol);
            uvs[k] = match from_pc {
                Some(q) => (q.x, q.y),
                None => s.closest_param(p),
            };
            if s.eval(uvs[k].0, uvs[k].1).dist(p) > etol {
                return Err(unsupported("an edge of the spline face does not lie on its surface"));
            }
        }
        out.push((co.edge, uvs, co.pcurve.clone()));
    }
    Ok(out)
}

/// The rectangle of the face and the picked edge's side, or why the face is not such a rectangle.
fn rect(b: &Body, f: FaceId, e: EdgeId, s: &BSplineSurface, tol: f64) -> Result<Rect, ExtendError> {
    let lp = loop_uvs(b, f, s, tol)?;
    let all = lp.iter().flat_map(|(_, q, _)| q.iter().copied());
    let (mut u0, mut u1, mut v0, mut v1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
    for (u, v) in all {
        u0 = u0.min(u);
        u1 = u1.max(u);
        v0 = v0.min(v);
        v1 = v1.max(v);
    }
    let ((du0, du1), (dv0, dv1)) = s.domain();
    let (eu, ev) = (1e-7 * (du1 - du0), 1e-7 * (dv1 - dv0));
    if !(u1 - u0 > 1e3 * eu && v1 - v0 > 1e3 * ev) {
        return Err(unsupported("the spline face covers no area of its surface"));
    }
    let side_of = |q: &[(f64, f64); 3]| -> Option<Side> {
        if q.iter().all(|p| (p.0 - u0).abs() <= eu) {
            Some(Side::ULo)
        } else if q.iter().all(|p| (p.0 - u1).abs() <= eu) {
            Some(Side::UHi)
        } else if q.iter().all(|p| (p.1 - v0).abs() <= ev) {
            Some(Side::VLo)
        } else if q.iter().all(|p| (p.1 - v1).abs() <= ev) {
            Some(Side::VHi)
        } else {
            None
        }
    };
    let mut sides = vec![];
    for (_, q, _) in &lp {
        let sd = side_of(q).ok_or_else(|| unsupported("an edge of the spline face crosses its surface instead of running along a side of it"))?;
        if sides.contains(&sd) {
            return Err(unsupported("two edges of the spline face lie along the same side of its surface"));
        }
        sides.push(sd);
    }
    // every edge must BE the iso-line of its side (the rebuild replaces all four by iso-lines): 129 points of each
    // edge, each within the edge's tolerance of the iso-line, found by marching along the iso-line from the edge's end
    // (a local projection from the previous point's foot, never a global closest-point search: a conic of uneven
    // weights or a curve that crosses itself sends that to another branch); the feet must run monotonically from one
    // end of the side to the other
    for ((x, q, pc), &sd) in lp.iter().zip(&sides) {
        let ed = b.edge(*x);
        let etol = tol.max(ed.tol);
        let (sp, along) = match sd {
            Side::ULo => (u0, (v0, v1)),
            Side::UHi => (u1, (v0, v1)),
            Side::VLo => (v0, (u0, u1)),
            Side::VHi => (v1, (u0, u1)),
        };
        let off = || unsupported("an edge of the spline face does not run along a side of its surface (it is trimmed by a curve)");
        let al = |p: (f64, f64)| if sd.across_u() { p.1 } else { p.0 };
        // the along parameters at the coedge's two ends; which of them the edge starts at (its t0)
        let (e0, e1) = (al(q[0]), al(q[2]));
        let p0 = ed.curve.eval(ed.t0);
        let at_iso = |a: f64| {
            let (u, v) = uv(sd, sp, a);
            s.eval(u, v)
        };
        let (d0, d1) = (at_iso(e0).dist(p0), at_iso(e1).dist(p0));
        // (a closed side has both ends on the start point, and a tie would pick the wrong way round on a reversed coedge:
        // there the pcurve says where the edge starts; the march below verifies whichever is taken)
        let from = pc.as_ref().filter(|_| d0 <= etol && d1 <= etol).map(|c| c.eval(ed.t0)).map(|q| al((q.x, q.y)));
        let e0_first = from.map_or(d0 <= d1, |a| (a - e0).abs() <= (a - e1).abs());
        let (start, end) = if e0_first { (e0, e1) } else { (e1, e0) };
        let up = end >= start;
        let slack = 1e-9 * (along.1 - along.0);
        let mut a = start;
        let mut feet: Vec<(f64, f64)> = Vec::with_capacity(129);
        for k in 0..=128 {
            let tk = ed.t0 + (ed.t1 - ed.t0) * k as f64 / 128.0;
            let p = ed.curve.eval(tk);
            // the coedge's pcurve when it puts the point on this side's iso-line, else a local projection
            let cross = |q: (f64, f64)| if sd.across_u() { q.0 } else { q.1 };
            let on_pc = pc.as_ref().map(|c| c.eval(tk)).map(|q| (q.x, q.y)).filter(|&q| (cross(q) - sp).abs() <= slack && at_iso(al(q)).dist(p) <= etol);
            let na = match on_pc {
                Some(q) => al(q),
                None => iso_foot(s, sd, sp, along, a, p),
            };
            let moved_back = if up { na < a - slack } else { na > a + slack };
            if moved_back || !(at_iso(na).dist(p) <= etol) {
                return Err(off());
            }
            a = na;
            feet.push((tk, na));
        }
        if !((a - end).abs() <= slack.max(1e-7 * (along.1 - along.0))) {
            return Err(off());
        }
        // between the samples: proved, not sampled (a fixed grid can always be aliased)
        between_samples(s, &ed.curve, sd, sp, along, &feet, etol)?;
    }
    let k = lp.iter().position(|(x, _, _)| *x == e).ok_or_else(|| ExtendError { code: "extendNotBoundary", detail: "the edge is not on the face".into() })?;
    // winding: signed area of the loop's start points
    let mut area = 0.0;
    for i in 0..lp.len() {
        let (a, c) = (lp[i].1[0], lp[(i + 1) % lp.len()].1[0]);
        area += a.0 * c.1 - c.0 * a.1;
    }
    Ok(Rect { u: (u0, u1), v: (v0, v1), side: sides[k], ccw: area > 0.0 })
}

/// Every point of the edge `curve` between consecutive samples `feet` (edge parameter, along parameter of its foot on
/// the iso-line `cross = sp`, each pair already within `etol`) lies within `etol` of the iso-line. Proved per piece:
/// a curve piece over `[t0, t1]` lies within `min(h/2 |w(H1)|, h^2/8 |H2|)` of its chord at the same fraction (`h` the
/// parameter length, `H1` / `H2` interval hulls of its first / second derivative over the piece, `w` the width; the
/// second-order bound only where the piece holds no knot that leaves the curve C0), so a point of the edge at fraction
/// `l` of the piece is within `de + e + di` of the iso-line's point at the same fraction (`e` the larger of the two end
/// gaps). A piece where that sum is above `etol` is halved, a new foot found at its middle (local projection; a middle
/// point off the iso-line, or a foot out of order, refuses as a trim), down to 2^-30 of the edge or 2^16 pieces.
/// An edge that is the surface's own iso curve (same degree, knots and weights) is settled at once by its control
/// points.
fn between_samples(s: &BSplineSurface, curve: &ck_geom::curve::Curve, sd: Side, sp: f64, along: (f64, f64), feet: &[(f64, f64)], etol: f64) -> Result<(), ExtendError> {
    use crate::intersect::certified::{bspline_ideriv, curve_ideriv, curve_ideriv2, Iv, V3};
    let off = || unsupported("an edge of the spline face does not run along a side of its surface (it is trimmed by a curve)");
    let unproved = |why: &str| unsupported(format!("an edge of the spline face could not be shown to run along a side of its surface ({why})"));
    let norm = |v: [f64; 3]| -> f64 { Iv::pt(v[0]).mul(Iv::pt(v[0])).add(Iv::pt(v[1]).mul(Iv::pt(v[1]))).add(Iv::pt(v[2]).mul(Iv::pt(v[2]))).sqrt().map_or(f64::INFINITY, |r| r.hi) };
    let width = |h: &V3| norm([h[0].hi - h[0].lo, h[1].hi - h[1].lo, h[2].hi - h[2].lo].map(|x| Iv::pt(x).add(Iv::ZERO).hi));
    let mag = |h: &V3| norm([h[0].mag(), h[1].mag(), h[2].mag()]);
    // a knot of multiplicity >= degree strictly inside (lo, hi): the second-order bound does not hold across it
    let kink = |knots: &[f64], deg: usize, lo: f64, hi: f64| knots.iter().any(|&k| k > lo && k < hi && knots.iter().filter(|&&x| x == k).count() >= deg);
    let curve_kink = |lo: f64, hi: f64| match curve {
        ck_geom::curve::Curve::BSpline(b) => kink(&b.knots, b.degree, lo, hi),
        _ => false,
    };
    let (iso_knots, iso_deg) = if sd.across_u() { (&s.knots_v, s.deg_v) } else { (&s.knots_u, s.deg_u) };
    let iso_at = |a: f64| {
        let (u, v) = uv(sd, sp, a);
        s.eval(u, v)
    };
    // the deviation of a curve piece from its chord, or None when it cannot be bounded
    let dev_curve = |t0: f64, t1: f64| -> Option<f64> {
        let h = t1 - t0;
        let iv = Iv::new(t0, t1);
        let first = curve_ideriv(curve, iv).map(|(_, d1)| Iv::pt(0.5 * h).mul(Iv::pt(width(&d1))).hi)?;
        let second = if curve_kink(t0, t1) { None } else { curve_ideriv2(curve, iv).map(|(_, _, d2)| Iv::pt(h * h / 8.0).mul(Iv::pt(mag(&d2))).hi) };
        Some(second.map_or(first, |x| x.min(first)))
    };
    let dev_iso = |a0: f64, a1: f64| -> Option<f64> {
        let (lo, hi) = (a0.min(a1), a0.max(a1));
        let h = hi - lo;
        let (cu, cv) = if sd.across_u() { (Iv::pt(sp), Iv::new(lo, hi)) } else { (Iv::new(lo, hi), Iv::pt(sp)) };
        let (d, sec) = bspline_ideriv(s, cu, cv, true)?;
        let (d1, d2) = if sd.across_u() { (d.dv, sec.map(|x| x[2])) } else { (d.du, sec.map(|x| x[0])) };
        let first = Iv::pt(0.5 * h).mul(Iv::pt(width(&d1))).hi;
        let second = if kink(iso_knots, iso_deg, lo, hi) { None } else { d2.map(|x| Iv::pt(h * h / 8.0).mul(Iv::pt(mag(&x))).hi) };
        Some(second.map_or(first, |x| x.min(first)))
    };
    let gap = |t: f64, a: f64| {
        let (p, q) = (curve.eval(t), iso_at(a));
        // the point evaluations' own rounding, generously
        p.dist(q) * (1.0 + 1e-12) + 1e-14 * (p.len() + 1.0)
    };
    // the edge IS the surface's own iso curve when it is a B-spline of the same degree, knots and weights over the
    // side's range (as `patch_sheet` makes it): then at every parameter it is within its largest control-point
    // difference from it (convex hull of the differences, equal weights), plus the extraction's rounding
    if let ck_geom::curve::Curve::BSpline(b) = curve {
        let iso = if sd.across_u() { s.iso_u(sp) } else { s.iso_v(sp) };
        let (t0, t1) = (feet[0].0, feet[feet.len() - 1].0);
        let span = along.1 - along.0;
        let same = b.degree == iso.degree && b.knots == iso.knots && b.weights == iso.weights && b.ctrl.len() == iso.ctrl.len();
        let in_range = t0.min(t1) >= along.0 - 1e-12 * span && t0.max(t1) <= along.1 + 1e-12 * span;
        if same && in_range {
            let scale = iso.ctrl.iter().fold(0.0f64, |m, p| m.max(p.len())) + 1.0;
            let worst = b.ctrl.iter().zip(&iso.ctrl).fold(0.0f64, |m, (p, q)| m.max(p.dist(*q)));
            if worst * (1.0 + 1e-12) + 1e-12 * scale <= etol {
                return Ok(());
            }
        }
    }
    let mut stack: Vec<((f64, f64), (f64, f64), u32)> = feet.windows(2).map(|w| (w[0], w[1], 0)).collect();
    let mut pieces = 0usize;
    while let Some(((t0, a0), (t1, a1), depth)) = stack.pop() {
        pieces += 1;
        let (Some(de), Some(di)) = (dev_curve(t0, t1), dev_iso(a0, a1)) else {
            return Err(unproved("its curve or the surface cannot be bounded between samples"));
        };
        let e = gap(t0, a0).max(gap(t1, a1));
        // (1 + 1e-9): the f64 roundings of the parameter lengths in the bounds
        if Iv::pt(de).add(Iv::pt(di)).add(Iv::pt(e)).hi * (1.0 + 1e-9) <= etol {
            continue;
        }
        if depth >= 30 || pieces >= 1 << 16 {
            return Err(unproved("it stays too near the tolerance between samples"));
        }
        let tm = 0.5 * (t0 + t1);
        let pm = curve.eval(tm);
        let am = iso_foot(s, sd, sp, along, 0.5 * (a0 + a1), pm);
        let (lo, hi) = (a0.min(a1), a0.max(a1));
        if !(am >= lo && am <= hi) || !(iso_at(am).dist(pm) <= etol) {
            return Err(off());
        }
        stack.push(((tm, am), (t1, a1), depth + 1));
        stack.push(((t0, a0), (tm, am), depth + 1));
    }
    Ok(())
}

/// The along parameter of the point of the iso-line `cross = sp` of `s` nearest `p`: a descent on the squared distance
/// from `seed` (Newton steps, halved until the distance drops), kept inside `along`; a local projection that stays on
/// the branch the seed is on.
fn iso_foot(s: &BSplineSurface, sd: Side, sp: f64, along: (f64, f64), seed: f64, p: Vec3) -> f64 {
    let at = |a: f64| {
        let (u, v) = uv(sd, sp, a);
        let d = s.derivs(u, v, 2);
        if sd.across_u() {
            (d[0][0], d[0][1], d[0][2])
        } else {
            (d[0][0], d[1][0], d[2][0])
        }
    };
    let mut a = seed;
    let mut f = (at(a).0 - p).len2();
    for _ in 0..100 {
        let (c, c1, c2) = at(a);
        let r = c - p;
        let g = r.dot(c1);
        let h = c1.dot(c1) + r.dot(c2);
        // Newton where the second derivative is positive, else Gauss-Newton; halved until the distance drops (a
        // descent: it stays in the seed's basin)
        let h = if h > 0.0 { h } else { c1.dot(c1) };
        if !(h > 0.0) || g == 0.0 {
            break;
        }
        let mut step = -g / h;
        let mut moved = false;
        for _ in 0..60 {
            let na = (a + step).clamp(along.0, along.1);
            let nf = (at(na).0 - p).len2();
            if nf < f {
                moved = (na - a).abs() > 1e-15 * (along.1 - along.0);
                a = na;
                f = nf;
                break;
            }
            step *= 0.5;
        }
        if !moved {
            break;
        }
    }
    a
}

/// The face's surface continued `tau` past the old side `c` with `shape`: `same` untrims it first, then extends it past
/// its domain; the other shapes cut it at `c` and continue it from there ([`super::shaped`]).
fn carrier(s: &BSplineSurface, side: Side, c: f64, tau: f64, shape: Shape) -> Result<BSplineSurface, String> {
    let kind = match shape {
        Shape::Same => None,
        Shape::Linear => Some(Kind::Ruled),
        Shape::Reflective => Some(Kind::Tangent),
        Shape::Soft => Some(Kind::Curvature),
    };
    if let Some(kind) = kind {
        return shaped(s, side, c, kind, tau);
    }
    let ((du0, du1), (dv0, dv1)) = s.domain();
    let (lo, hi) = if side.across_u() { (du0, du1) } else { (dv0, dv1) };
    let room = if side.low() { c - lo } else { hi - c };
    let beyond = tau - room;
    if beyond <= 1e-12 * (hi - lo) {
        return Ok(s.clone());
    }
    extended(s, side, beyond)
}

fn weight_refusal(msg: String) -> ExtendError {
    if msg.contains("weight") {
        folds(format!("the continuation of this surface breaks down before the distance: {msg}"))
    } else {
        unsupported(msg)
    }
}

/// Extend the B-spline face `f` across its edge `e`; the face is rebuilt (same name, sense and shell).
pub fn extend_bspline_face(out: &mut Body, f: FaceId, e: EdgeId, shape: Shape, end: &End, tol: f64) -> Result<(), ExtendError> {
    let Surface::BSpline(s) = &out.face(f).surface else { unreachable!("caller checks the surface") };
    let s: BSplineSurface = (**s).clone();
    let d = match end {
        End::Distance(d) => *d,
        End::Surface(_) => return Err(unsupported("a spline face extends by a distance only; extending it up to a surface is not supported yet")),
    };
    if !(d > 0.0 && d.is_finite()) {
        return Err(ExtendError { code: "invalidValue", detail: "the extension distance of a spline face must be above 0".into() });
    }
    // the size of the control net (relative tolerances below), not its distance from the origin
    let size = {
        let (mut lo, mut hi) = (s.ctrl[0], s.ctrl[0]);
        for p in &s.ctrl {
            lo = lo.min(*p);
            hi = hi.max(*p);
        }
        (hi - lo).len().max(1e-9)
    };
    let r = rect(out, f, e, &s, tol)?;
    let side = r.side;
    let c = r.edge_param();
    let (a0, a1) = r.along();
    let am = 0.5 * (a0 + a1);
    let (cw0, cw1) = r.cross();
    let width = cw1 - cw0;

    // the surface must grow across the edge everywhere along it
    for i in 0..=16 {
        let a = a0 + (a1 - a0) * i as f64 / 16.0;
        let (_, t, l) = frame(&s, side, c, 0.0, a);
        if t.len() <= 1e-12 * size.max(l.len()) || t.cross(l).len() <= 1e-12 * t.len() * l.len().max(1e-300) {
            return Err(unsupported("the surface does not grow across this edge (it collapses to a point or a line there)"));
        }
    }

    // bracket the cross parameter whose length is `d`: grow from the first-order guess, back off where the
    // continuation's weights stop being positive
    let speed0 = frame(&s, side, c, 0.0, am).1.len();
    let cap = 64.0 * width;
    let mut lo_t = 0.0;
    let mut hi_t = (1.25 * d / speed0).min(cap);
    let mut bracket: Option<(f64, BSplineSurface)> = None;
    let mut last_err = String::new();
    // the smallest ask whose continuation failed: asks stay below it (bisection towards the last short one)
    let mut failed: Option<f64> = None;
    for _ in 0..80 {
        match carrier(&s, side, c, hi_t, shape) {
            Ok(x) => {
                if cross_len(&x, side, c, am, hi_t) >= d {
                    bracket = Some((hi_t, x));
                    break;
                }
                lo_t = hi_t;
                hi_t = match failed {
                    Some(fl) => 0.5 * (hi_t + fl),
                    None if hi_t >= cap => break,
                    None => (hi_t * 1.5).min(cap),
                };
            }
            Err(m) => {
                last_err = m;
                failed = Some(hi_t);
                hi_t = 0.5 * (lo_t + hi_t);
            }
        }
        if failed.is_some_and(|fl| fl - lo_t <= 1e-9 * width) {
            break;
        }
    }
    let Some((hi_t, x)) = bracket else {
        if !last_err.is_empty() {
            return Err(weight_refusal(last_err));
        }
        return Err(folds(format!("the extension cannot reach a distance of {d} on this surface")));
    };
    // solve length(t) = d on the bracket surface (safeguarded Newton): one surface, so the length is continuous and
    // increasing in t. `same` is then rebuilt for t (its continuation over [0, t] is the same for every longer ask); the
    // other shapes are planned for the bracket's ask (a mirror step depends on the ask), so that one surface is cut at t
    // (the bracket's lower end was measured on another plan for the mirrored shapes: on this surface only 0 is known short)
    // The Gauss pieces per knot span start at 32; the solved length must have settled there: the same length with
    // twice the pieces agrees to 1e-11. If not, the pieces are doubled and the solve run again, up to 2048 a span and
    // 8192 over the strip; a length that has not settled then refuses (only a settled solve may return a strip). The
    // test is at the solved parameter, so a strip that misbehaves only past the distance does not count.
    let spans = {
        let kn = if side.across_u() { &x.knots_u } else { &x.knots_v };
        let mut k: Vec<f64> = kn.iter().map(|&k| if side.low() { c - k } else { k - c }).filter(|&y| y > 0.0 && y < hi_t).collect();
        k.dedup();
        k.len() + 1
    };
    let most = (8192 / spans).clamp(64, 2048);
    let mut n = 32;
    let t = loop {
        let (mut lo, mut hi) = (if shape == Shape::Same { lo_t } else { 0.0 }, hi_t);
        let mut t = 0.5 * (lo + hi);
        for _ in 0..200 {
            let l = cross_len_n(&x, side, c, am, t, n);
            let err = l - d;
            if err.abs() <= 1e-13 * d {
                break;
            }
            if err > 0.0 {
                hi = t;
            } else {
                lo = t;
            }
            let sp = frame(&x, side, c, t, am).1.len();
            let nt = t - err / sp.max(1e-300);
            t = if nt > lo && nt < hi { nt } else { 0.5 * (lo + hi) };
            if hi - lo <= 1e-15 * width {
                break;
            }
        }
        let (l1, l2) = (cross_len_n(&x, side, c, am, t, n), cross_len_n(&x, side, c, am, t, 2 * n));
        if (l2 - l1).abs() <= 1e-11 * l2.abs() + 1e-15 * size {
            break t;
        }
        n *= 2;
        if n > most {
            return Err(unsupported("the length across the edge did not settle: the solve's quadrature still moved at its limit"));
        }
    };
    let ext = if shape == Shape::Same {
        carrier(&s, side, c, t, shape).map_err(weight_refusal)?
    } else if hi_t - t <= 1e-15 * width {
        x
    } else {
        cut_at(&x, side, at(side, c, t)).map_err(unsupported)?
    };
    // the carrier may have been left as it was (an untrim): then the new side must lie in its domain
    let new_c = {
        let ((du0, du1), (dv0, dv1)) = ext.domain();
        let (lo, hi) = if side.across_u() { (du0, du1) } else { (dv0, dv1) };
        at(side, c, t).clamp(lo, hi)
    };
    let t = (new_c - c).abs();

    // no crease or kink on the old edge or inside the strip (G2 for `same` and `soft`, G1 for `linear` and `reflective`)
    let g2 = matches!(shape, Shape::Same | Shape::Soft);
    smooth_strip(&ext, side, c, new_c, (a0, a1), size, g2)?;
    // the clearance the strip must keep from the face away from the edge: a hundred times the model tolerance, and at
    // least twice the largest tolerance of the face's edges
    let etol = out.face_edges(f).iter().map(|&x| out.edge(x).tol).fold(0.0f64, f64::max);
    let gap = (100.0 * tol).max(2.0 * etol);
    check(&s, &ext, &r, t, d, (tol, gap), size, shape)?;

    // the new rectangle
    let (mut nu, mut nv) = (r.u, r.v);
    match side {
        Side::ULo => nu.0 = new_c,
        Side::UHi => nu.1 = new_c,
        Side::VLo => nv.0 = new_c,
        Side::VHi => nv.1 = new_c,
    }
    let before: Vec<&'static str> = issue_kinds(out, tol);
    rebuild(out, f, ext, (nu, nv), r.ccw);
    let after = issue_kinds(out, tol);
    if let Some(k) = after.iter().find(|k| !before.contains(k)) {
        return Err(unsupported(format!("the extended face does not pass the body check ({k})")));
    }
    Ok(())
}

/// The strip of `ext` past the side `c` (out to `t`), over the along range, proved not to turn over or back: on every
/// parameter box (to begin with, each pair of knot spans of the strip), the interval hulls of the derivatives across
/// and along over the box and over the edge beside it (the same along range, at the edge) are each bounded in angle
/// from the edge's normal and direction across at the middle of the along range, and the two angles add to less than
/// 90 degrees (for the normals and for the directions across). A box not proved has its middle checked as a point (a
/// turn there refuses as one) and is halved across or along, whichever halves leave the smaller bound; past 60
/// halvings or 2^12 bounds past the first boxes it refuses as unproved.
fn turn_proved(ext: &BSplineSurface, side: Side, c: f64, t: f64, (a0, a1): (f64, f64)) -> Result<(), ExtendError> {
    use crate::intersect::certified::{bspline_idir_from, bspline_ideriv_from, vcross, vdot, Iv, V3};
    let new_c = at(side, c, t);
    let (x0, x1) = (c.min(new_c), c.max(new_c));
    let (ck, ak) = if side.across_u() { (&ext.knots_u, &ext.knots_v) } else { (&ext.knots_v, &ext.knots_u) };
    let cells = |k: &[f64], lo: f64, hi: f64| {
        let mut v: Vec<f64> = k.iter().copied().filter(|&x| x > lo && x < hi).collect();
        v.push(lo);
        v.push(hi);
        v.sort_by(f64::total_cmp);
        v.dedup();
        v
    };
    let (xs, avs) = (cells(ck, x0, x1), cells(ak, a0, a1));
    // (across, along) derivative hulls over a box
    // over a box inside one knot span each way: the hull of the control net's derivatives, narrowed by the centred
    // form (the derivatives at the box's middle, themselves an interval enclosure, plus the second-derivative hull
    // times the half-widths: the mean value theorem on each coordinate). Both are taken with the homogeneous net
    // relative to the box's middle point, which keeps the rational quotient rule tight on small boxes.
    let hull = |x: Iv, a: Iv| -> Option<(V3, V3)> {
        let (u, v) = if side.across_u() { (x, a) } else { (a, x) };
        // the middle, kept in the box's own span: on a box a rounding wide, the middle can round up onto the knot
        // that ends it, whose derivative (at a C0 knot) is the next span's
        let mid = |x: Iv| {
            let m = 0.5 * (x.lo + x.hi);
            if m >= x.hi && x.hi > x.lo { x.lo } else { m }
        };
        let (um, vm) = (mid(u), mid(v));
        let origin = Some(ext.eval(um, vm));
        let plain = |d: &crate::intersect::certified::IDerivs| if side.across_u() { (d.du, d.dv) } else { (d.dv, d.du) };
        let Some((d, Some([uu, uv, vv]))) = bspline_ideriv_from(ext, u, v, true, origin) else {
            return bspline_ideriv_from(ext, u, v, false, origin).map(|(d, _)| plain(&d));
        };
        let Some((dm, _)) = bspline_ideriv_from(ext, Iv::pt(um), Iv::pt(vm), false, origin) else {
            return Some(plain(&d));
        };
        let off = |x: Iv, m: f64| Iv::pt(x.lo).sub(Iv::pt(m)).hull(Iv::pt(x.hi).sub(Iv::pt(m)));
        let (du_off, dv_off) = (off(u, um), off(v, vm));
        let centred = |p: V3, a: V3, b: V3| -> V3 { core::array::from_fn(|k| p[k].add(a[k].mul(du_off)).add(b[k].mul(dv_off))) };
        let meet = |a: V3, b: V3| -> V3 { core::array::from_fn(|k| Iv::new(a[k].lo.max(b[k].lo), a[k].hi.min(b[k].hi))) };
        let su = meet(d.du, centred(dm.du, uu, uv));
        let sv = meet(d.dv, centred(dm.dv, uv, vv));
        // both are enclosures, so they meet; an empty meet would be a bug in one of them: no bound then
        if su.iter().chain(&sv).any(|i| !(i.lo <= i.hi)) {
            return None;
        }
        Some(if side.across_u() { (su, sv) } else { (sv, su) })
    };
    // (across, along) hulls of the derivatives times the weight function over a box (`bspline_idir_from`): positive
    // multiples of the derivatives, so they bound the same directions, without the division by the weight hull that
    // widens the hulls above on a rational net with uneven weights
    // (a polynomial net: they are the hulls above, not taken twice)
    let dir = |x: Iv, a: Iv| -> Option<(V3, V3)> {
        ext.weights.as_ref()?;
        let (u, v) = if side.across_u() { (x, a) } else { (a, x) };
        let origin = Some(ext.eval(0.5 * (u.lo + u.hi), 0.5 * (v.lo + v.hi)));
        let (du, dv) = bspline_idir_from(ext, u, v, origin)?;
        Some(if side.across_u() { (du, dv) } else { (dv, du) })
    };
    // the largest angle between a vector of the hull `x` and the unit vector `m` (None: 90 degrees or more, or unbounded)
    let angle = |x: V3, m: Vec3| -> Option<f64> {
        let dot = vdot(x, [Iv::pt(m.x), Iv::pt(m.y), Iv::pt(m.z)]).lo;
        let len = vdot(x, x).sqrt()?.hi;
        (dot > 0.0 && len > 0.0).then(|| (dot / len).min(1.0).acos())
    };
    // the bound of a box: through the edge's normal and direction across at the middle of its along range `m`, the
    // angle from a vector of the box to one of the edge beside it is at most their angles to `m` added (the signs of
    // the frame, a low side reversing the direction across, cancel); the larger of the two sums, infinite when unbounded
    let bound = |xl: f64, xh: f64, al: f64, ah: f64| -> f64 {
        let ai = Iv::new(al, ah);
        let (_, tm, lm) = frame(ext, side, c, 0.0, 0.5 * (al + ah));
        let sgn = if side.low() { -1.0 } else { 1.0 };
        let (Some(nm), Some(tmu)) = ((tm.cross(lm) * sgn).try_normalize(), (tm * sgn).try_normalize()) else { return f64::INFINITY };
        let (bx, bxd) = (hull(Iv::new(xl, xh), ai), dir(Iv::new(xl, xh), ai));
        let (ed, edd) = (hull(Iv::pt(c), ai), dir(Iv::pt(c), ai));
        // the angle from `m` of the normals (or the directions across) over the box or the edge: the smaller of the
        // bounds from the two hulls, each of which holds a positive multiple of every one of them
        let ang = |h: Option<(V3, V3)>, hd: Option<(V3, V3)>, normal: bool, m: Vec3| -> Option<f64> {
            let f = |(t, l): (V3, V3)| if normal { vcross(t, l) } else { t };
            match (h.and_then(|x| angle(f(x), m)), hd.and_then(|x| angle(f(x), m))) {
                (Some(a), Some(b)) => Some(a.min(b)),
                (a, None) => a,
                (None, b) => b,
            }
        };
        let sum = |a: Option<f64>, b: Option<f64>| a.zip(b).map_or(f64::INFINITY, |(a, b)| a + b);
        sum(ang(bx, bxd, true, nm), ang(ed, edd, true, nm)).max(sum(ang(bx, bxd, false, tmu), ang(ed, edd, false, tmu)))
    };
    let proved = |b: f64| b + 1e-9 < std::f64::consts::FRAC_PI_2;
    let mut boxes = 0usize;
    let mut stack: Vec<(f64, f64, f64, f64, u32)> = vec![];
    for xw in xs.windows(2) {
        for aw in avs.windows(2) {
            boxes += 1;
            if !proved(bound(xw[0], xw[1], aw[0], aw[1])) {
                stack.push((xw[0], xw[1], aw[0], aw[1], 0));
            }
        }
    }
    // 2^12 bounds past the first boxes (a strip of many short spans starts with many)
    let budget = boxes + (1 << 12);
    while let Some((xl, xh, al, ah, depth)) = stack.pop() {
        let (xm, am) = (0.5 * (xl + xh), 0.5 * (al + ah));
        let (_, t0, l0) = frame(ext, side, c, 0.0, am);
        let (_, tk, lk) = frame(ext, side, c, (xm - c).abs(), am);
        if !(tk.cross(lk).dot(t0.cross(l0)) > 0.0) {
            return Err(folds("the extension turns over: its normal turns by 90 degrees or more from the edge's"));
        }
        if !(tk.dot(t0) > 0.0) {
            return Err(folds("the extension turns back: its direction across the edge turns by 90 degrees or more"));
        }
        if depth >= 60 || boxes >= budget {
            return Err(folds("the extension could not be proved not to turn over or back: somewhere in the strip it turns so near 90 degrees from the edge that the bound cannot tell"));
        }
        // halved across or along, whichever leaves the smaller bound (the turn may depend on one direction only)
        let across = [(xl, xm, al, ah), (xm, xh, al, ah)];
        let along = [(xl, xh, al, am), (xl, xh, am, ah)];
        let ba = across.map(|(a, b, c2, d2)| bound(a, b, c2, d2));
        let bl = along.map(|(a, b, c2, d2)| bound(a, b, c2, d2));
        boxes += 4;
        // halve the side that bounds the turn better, or (neither bounds it) the side wider for its share of the strip
        let (ma, ml) = (ba[0].max(ba[1]), bl[0].max(bl[1]));
        // (by the bounds when one halving bounds the turn better, unless that side is already 64 times the narrower)
        let (rx, ra) = ((xh - xl) / (x1 - x0), (ah - al) / (a1 - a0));
        let take_across = if rx < ra / 64.0 {
            false
        } else if ra < rx / 64.0 {
            true
        } else if ma.is_finite() || ml.is_finite() {
            ma <= ml
        } else {
            rx >= ra
        };
        let (kids, bs) = if take_across { (across, ba) } else { (along, bl) };
        for (k, b) in kids.into_iter().zip(bs) {
            if !proved(b) {
                stack.push((k.0, k.1, k.2, k.3, depth + 1));
            }
        }
    }
    Ok(())
}

/// The kinds of issue `ck_check::validate` finds, less those that only judge closed solids (an open sheet has free
/// edges, an odd Euler count and no inside).
fn issue_kinds(b: &Body, tol: f64) -> Vec<&'static str> {
    const SOLID_ONLY: [&str; 4] = ["SHELL_OPEN", "EULER", "VOLUME_NONPOSITIVE", "SOLID_MULTIPLE_OUTERS"];
    let mut k: Vec<&'static str> = ck_check::validate(b, tol).into_iter().map(|i| i.code).filter(|c| !SOLID_ONLY.contains(c)).collect();
    k.sort();
    k.dedup();
    k
}

/// The checks of the module doc, on the new surface `ext` against the old `s`.
/// `(tol, gap)`: the model tolerance and the clearance the strip keeps from the face.
fn check(s: &BSplineSurface, ext: &BSplineSurface, r: &Rect, t: f64, d: f64, (tol, gap): (f64, f64), size: f64, shape: Shape) -> Result<(), ExtendError> {
    let side = r.side;
    let c = r.edge_param();
    let (a0, a1) = r.along();
    if ext.weights.as_ref().is_some_and(|w| w.iter().any(|&w| !(w > 0.0))) {
        return Err(folds("a weight of the continuation is not positive"));
    }
    // 1. the old region is unchanged: proved (`surf_distance::deviation_bound`), and sampled on a grid as a second opinion
    match deviation_bound(s, ext, (r.u, r.v)) {
        Some(dev) if dev <= tol => {}
        Some(dev) => return Err(unsupported(format!("the extension moved the face by up to {dev:.3e}"))),
        None => return Err(unsupported("the extension's distance from the face could not be bounded")),
    }
    for i in 0..=16 {
        for j in 0..=16 {
            let u = r.u.0 + (r.u.1 - r.u.0) * i as f64 / 16.0;
            let v = r.v.0 + (r.v.1 - r.v.0) * j as f64 / 16.0;
            let dev = ext.eval(u, v).dist(s.eval(u, v));
            if !(dev <= tol) {
                return Err(unsupported(format!("the extension moved the face by {dev:.3e}")));
            }
        }
    }
    // 2. at the old edge the new surface's derivatives equal the old surface's: for `same` (the surface itself carried
    // on, so its own knots stay) both read at the same point from the same side (with `smooth_strip`: G2 there); for
    // the other shapes (cut at the edge and continued) the new surface's from the extension's side against the old
    // surface's from the face's side, to second order (C2) for `soft`, to first order (C1) for `linear` and
    // `reflective` (with `smooth_strip`: G2 or G1 there, judged on the shape)
    let g2 = matches!(shape, Shape::Same | Shape::Soft);
    let (outer, inner) = if shape == Shape::Same { (one_sided(ext, side, c, !side.low()), one_sided(s, side, c, !side.low())) } else { (one_sided(ext, side, c, true), one_sided(s, side, c, false)) };
    for i in 0..=16 {
        let a = a0 + (a1 - a0) * i as f64 / 16.0;
        let (dn, dold) = (outer.derivs(a), inner.derivs(a));
        let first = [dold[1][0].len(), dold[0][1].len()].iter().fold(0.0f64, |x, &y| x.max(y));
        let second = [dold[2][0].len(), dold[1][1].len(), dold[0][2].len()].iter().fold(0.0f64, |x, &y| x.max(y));
        let p_ok = dn[0][0].dist(dold[0][0]) <= tol;
        let d1_ok = dn[1][0].dist(dold[1][0]).max(dn[0][1].dist(dold[0][1])) <= 1e-7 * first.max(1e-300);
        let d2 = dn[2][0].dist(dold[2][0]).max(dn[1][1].dist(dold[1][1])).max(dn[0][2].dist(dold[0][2]));
        let d2_ok = !g2 || d2 <= 1e-6 * second.max(1e-3 * first).max(1e-300);
        if !(p_ok && d1_ok && d2_ok) {
            return Err(unsupported("the extension does not continue the face smoothly at the old edge"));
        }
    }
    // 3. the distance, measured another way. First the strip's speed across must stay within the face's own range
    // behind the edge (a mirror step keeps those speeds), both sampled per knot span: above a hundredth of the face's
    // least, its least over its most above a thousandth of the face's (a near-stop the face itself has is carried by
    // a mirror and allowed), below a hundred times the face's most. Where the speed nearly vanishes the strip nearly
    // stops (a corner or fold in the making); where it runs away the steps amplify the face's end (soft on a short
    // end span).
    let am = 0.5 * (a0 + a1);
    if shape != Shape::Same {
        // the face's speeds over the whole surface behind the edge (a mirror step may reach past a trimmed face)
        let ((du0, du1), (dv0, dv1)) = s.domain();
        let w = match side {
            Side::ULo => du1 - c,
            Side::UHi => c - du0,
            Side::VLo => dv1 - c,
            Side::VHi => c - dv0,
        };
        // sampled as densely as the strip (each knot span in at least 16 pieces, 256 over the face), so a near-stop
        // of the face that a mirror carries into the strip is seen on both
        let fk = if side.across_u() { &s.knots_u } else { &s.knots_v };
        let mut fcuts: Vec<f64> = fk.iter().map(|&k| if side.low() { k - c } else { c - k }).filter(|&x| x > 0.0 && x < w).collect();
        fcuts.push(0.0);
        fcuts.push(w);
        fcuts.sort_by(f64::total_cmp);
        fcuts.dedup();
        let fper = (256 / (fcuts.len() - 1)).max(16);
        let (fmin, fmax) = fcuts
            .windows(2)
            .flat_map(|q| (0..=fper).map(move |i| q[0] + (q[1] - q[0]) * i as f64 / fper as f64))
            .map(|x| frame(s, side, c, -x, am).1.len())
            .fold((f64::MAX, 0.0f64), |(a, b), x| (a.min(x), b.max(x)));
        // the strip's speeds: each knot span in at least 16 pieces and 256 over the strip, the span ends included (a
        // near-stop at a knot is caught there)
        let kn = if side.across_u() { &ext.knots_u } else { &ext.knots_v };
        let mut cuts: Vec<f64> = kn.iter().map(|&k| if side.low() { c - k } else { k - c }).filter(|&x| x > 0.0 && x < t).collect();
        cuts.push(0.0);
        cuts.push(t);
        cuts.sort_by(f64::total_cmp);
        cuts.dedup();
        let per = (256 / (cuts.len() - 1)).max(16);
        let (smin, smax) = cuts
            .windows(2)
            .flat_map(|w| (0..=per).map(move |i| w[0] + (w[1] - w[0]) * i as f64 / per as f64))
            .map(|x| frame(ext, side, c, x, am).1.len())
            .fold((f64::MAX, 0.0f64), |(a, b), x| (a.min(x), b.max(x)));
        if smin < 1e-2 * fmin || smin / smax < 1e-3 * (fmin / fmax) {
            return Err(folds(format!("the extension breaks down: across the edge it nearly stops (its speed falls to {:.1e} of the face's least, {:.1e} of its own most against the face's {:.1e})", smin / fmin, smin / smax, fmin / fmax)));
        }
        if smax > 1e2 * fmax {
            return Err(folds(format!("the extension breaks down: across the edge its speed grows to {:.1e} times the face's most (the shape's steps amplify the face's end)", smax / fmax)));
        }
    }
    let Some(len) = chord_len(ext, side, c, am, t, 1e-11 * d + 1e-13 * size) else {
        return Err(unsupported("the length across the edge did not settle: the chord re-measure still moved at its limit"));
    };
    if !((len - d).abs() <= 1e-7 * d + 1e-9 * size) {
        return Err(unsupported(format!("the extension measures {len} across the edge, not {d}")));
    }
    // 4. no turning over or back
    let n_along = 32;
    let n_across = 16;
    for i in 0..=n_along {
        let a = a0 + (a1 - a0) * i as f64 / n_along as f64;
        let (_, t0, l0) = frame(ext, side, c, 0.0, a);
        let n0 = t0.cross(l0);
        for k in 1..=n_across {
            let tau = t * k as f64 / n_across as f64;
            let (_, tk, lk) = frame(ext, side, c, tau, a);
            let nk = tk.cross(lk);
            if !(nk.len() > 1e-12 * tk.len() * lk.len()) || nk.dot(n0) <= 0.0 {
                return Err(folds("the extension turns over: its normal turns by 90 degrees or more from the edge's"));
            }
            if tk.dot(t0) <= 0.0 {
                return Err(folds("the extension turns back: its direction across the edge turns by 90 degrees or more"));
            }
        }
    }
    // 4b. proved: no point of the strip turns past 90 degrees between the samples above either. A point found turning
    // refuses now; a bound that cannot tell refuses after the clearance, whose reason is the more specific one where
    // both fail (a face that bends very sharply at the edge defeats both bounds)
    let unproved_turn = match turn_proved(ext, side, c, t, (a0, a1)) {
        Err(e) if e.detail.contains("proved not to turn") => Err(e),
        Err(e) => return Err(e),
        Ok(()) => Ok(()),
    };
    // 5 (old, differential tests only): the F2a sampled rule, a strip point nearer the old face than half its distance
    // from the old edge refuses
    if SAMPLED_CLEARANCE.with(std::cell::Cell::get) {
        return sampled_clearance(s, ext, r, t).and(unproved_turn);
    }
    // 5. clearance, proved (`surf_distance::self_clearance`): the new surface over the strip stays more than `gap` from
    // itself over the old face and from itself over the strip, except at neighbouring points (where it is one graph
    // over a plane, so it cannot overlap itself there)
    let new_c = at(side, c, t);
    let strip = if side.across_u() { ((c.min(new_c), c.max(new_c)), r.v) } else { (r.u, (c.min(new_c), c.max(new_c))) };
    match self_clearance(ext, strip, &[(r.u, r.v)], gap, CLEARANCE_BUDGET, tol) {
        Clearance::Clear { .. } => {}
        Clearance::Near { part, rest, dist } => {
            let q = ext.eval(part.0, part.1);
            // both points of the witness at the old edge: the face turns so sharply next to the edge that the proof
            // cannot tell the join from a fold there. Still a refusal, worded for what was seen.
            let along = |p: (f64, f64)| if side.across_u() { p.1 } else { p.0 };
            let off_edge = |p: (f64, f64)| {
                let (u, v) = uv(side, c, along(p));
                ext.eval(p.0, p.1).dist(ext.eval(u, v))
            };
            let near = 10.0 * gap;
            // and the face's point next to the edge in parameter too (a sheet closing on itself has its start edge on
            // the old edge in space, far from it in parameter: that is an overlap, worded as one below)
            let cross = |p: (f64, f64)| if side.across_u() { p.0 } else { p.1 };
            let beside = (cross(rest) - c).abs() <= 0.01 * (r.cross().1 - r.cross().0);
            if beside && off_edge(part) <= near && off_edge(rest) <= near {
                return Err(folds(format!(
                    "the extension could not be proved clear of the face at the edge: next to ({:.6}, {:.6}, {:.6}) the face bends so sharply (within {near:.1e} of the edge) that the join cannot be told apart from a fold",
                    q.x, q.y, q.z
                )));
            }
            return Err(folds(format!(
                "the extension curls back onto the face: its point ({:.6}, {:.6}, {:.6}) lies {dist:.3e} from another part of the face (not its neighbourhood), within the clearance {gap:.1e}",
                q.x, q.y, q.z
            )));
        }
        Clearance::Unproved { .. } => {
            return Err(folds(format!("the extension could not be proved clear of the face: it comes so near the face, away from the edge, that a clearance of {gap:.1e} cannot be proved")));
        }
    }
    unproved_turn
}

thread_local! {
    static SAMPLED_CLEARANCE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// Judge the clearance by the F2a sampled rule instead of the proved one (per thread; for differential tests that
/// compare the two, never in the product).
#[doc(hidden)]
pub fn set_sampled_clearance(on: bool) {
    SAMPLED_CLEARANCE.with(|c| c.set(on));
}

/// The F2a sampled clearance rule (kept for differential tests): at 33 x 16 strip points, the distance to the old face
/// and to the old edge by projection; a point nearer the face than half its edge distance refuses.
fn sampled_clearance(s: &BSplineSurface, ext: &BSplineSurface, r: &Rect, t: f64) -> Result<(), ExtendError> {
    let side = r.side;
    let c = r.edge_param();
    let (a0, a1) = r.along();
    let face_box = (r.u, r.v);
    let edge_box = if side.across_u() { ((c, c), r.v) } else { (r.u, (c, c)) };
    let seeds = |bx: ((f64, f64), (f64, f64)), n: usize| -> Vec<((f64, f64), Vec3)> {
        let mut out = vec![];
        for i in 0..=n {
            for j in 0..=n {
                let u = bx.0 .0 + (bx.0 .1 - bx.0 .0) * i as f64 / n as f64;
                let v = bx.1 .0 + (bx.1 .1 - bx.1 .0) * j as f64 / n as f64;
                out.push(((u, v), s.eval(u, v)));
            }
        }
        out
    };
    let face_seeds = seeds(face_box, 24);
    let edge_seeds = seeds(edge_box, 32);
    for i in 0..=32 {
        let a = a0 + (a1 - a0) * i as f64 / 32.0;
        for k in 1..=16 {
            let (q, _, _) = frame(ext, side, c, t * k as f64 / 16.0, a);
            let de = project(s, edge_box, &edge_seeds, q);
            let dof = project(s, face_box, &face_seeds, q);
            if dof < 0.5 * de {
                return Err(folds("the extension curls back toward the face (sampled rule)"));
            }
        }
    }
    Ok(())
}

/// Distance from `q` to `s` over the parameter box `bx` (a range may be a single value): Gauss-Newton with the
/// parameters clamped to the box, from the four nearest `seeds`.
fn project(s: &BSplineSurface, bx: ((f64, f64), (f64, f64)), seeds: &[((f64, f64), Vec3)], q: Vec3) -> f64 {
    let mut order: Vec<usize> = (0..seeds.len()).collect();
    order.sort_by(|&x, &y| seeds[x].1.dist(q).total_cmp(&seeds[y].1.dist(q)));
    let mut best = f64::INFINITY;
    for &o in order.iter().take(4) {
        let (mut u, mut v) = seeds[o].0;
        best = best.min(seeds[o].1.dist(q));
        for _ in 0..30 {
            let d = s.derivs(u, v, 1);
            let r = d[0][0] - q;
            best = best.min(r.len());
            let (su, sv) = (d[1][0], d[0][1]);
            let (a, b, cc) = (su.dot(su), su.dot(sv), sv.dot(sv));
            let (g0, g1) = (su.dot(r), sv.dot(r));
            let det = a * cc - b * b;
            let (du, dv) = if det.abs() > 1e-14 * (a * cc).max(1e-300) {
                ((-cc * g0 + b * g1) / det, (b * g0 - a * g1) / det)
            } else if a > 1e-300 && cc <= 1e-300 {
                (-g0 / a, 0.0)
            } else if cc > 1e-300 {
                (0.0, -g1 / cc)
            } else {
                break;
            };
            let (nu, nv) = ((u + du).clamp(bx.0 .0, bx.0 .1), (v + dv).clamp(bx.1 .0, bx.1 .1));
            if (nu - u).abs() + (nv - v).abs() <= 1e-15 {
                break;
            }
            u = nu;
            v = nv;
        }
        best = best.min(s.eval(u, v).dist(q));
    }
    best
}

/// One side's first and second fundamental data at a point: (S_u, S_v, S_uu, S_uv, S_vv) with u across.
type Jet = (Vec3, Vec3, Vec3, Vec3, Vec3);

/// The normal curvature of `j` in tangent direction `w`, with the unit normal `n`.
fn normal_curvature(j: &Jet, n: Vec3, w: Vec3) -> f64 {
    let (su, sv, suu, suv, svv) = *j;
    let (e, f, g) = (su.dot(su), su.dot(sv), sv.dot(sv));
    let (l, m, nn) = (suu.dot(n), suv.dot(n), svv.dot(n));
    let (r0, r1) = (w.dot(su), w.dot(sv));
    let det = e * g - f * f;
    let (a, b) = ((g * r0 - f * r1) / det, (e * r1 - f * r0) / det);
    (a * a * l + 2.0 * a * b * m + b * b * nn) / (a * a * e + 2.0 * a * b * f + b * b * g)
}

/// Refuse a crease or kink (not G1, or not G2) of `ext` on the old edge `c` or inside the strip up to `new_c`: at every
/// knot of the cross knot vector there whose multiplicity leaves the surface less than C2 in its parameter, the two
/// sides are compared geometrically at 17 points along it (normals within 1e-7 rad, normal curvatures in three
/// tangent directions within 1e-6 relative). A parameter-only C1 knot of a smooth shape (a circle's quarter joints)
/// passes.
fn smooth_strip(ext: &BSplineSurface, side: Side, c: f64, new_c: f64, (a0, a1): (f64, f64), size: f64, g2: bool) -> Result<(), ExtendError> {
    // work with the cross direction as u
    let t = if side.across_u() { ext.clone() } else { ext.transposed() };
    let (lo, hi) = (c.min(new_c), c.max(new_c));
    let mut knots: Vec<f64> = t.knots_u.iter().copied().filter(|&k| k >= lo && k <= hi && k != new_c).collect();
    knots.dedup();
    let knots: Vec<f64> = knots.into_iter().filter(|&k| t.deg_u < t.knots_u.iter().filter(|&&x| x == k).count() + 2).collect();
    if knots.is_empty() {
        return Ok(());
    }
    // the reflected surface: its right-hand derivatives are the original's left-hand ones
    let cc = t.knots_u[0] + t.knots_u[t.knots_u.len() - 1];
    let mut ctrl = Vec::with_capacity(t.ctrl.len());
    let mut ws = Vec::with_capacity(t.ctrl.len());
    for i in (0..t.nu).rev() {
        for j in 0..t.nv {
            ctrl.push(t.cp(i, j));
            ws.push(t.weight(i, j));
        }
    }
    let rf = BSplineSurface {
        knots_u: t.knots_u.iter().rev().map(|&k| cc - k).collect(),
        ctrl,
        weights: t.weights.as_ref().map(|_| ws),
        ..t.clone()
    };
    let crease = || unsupported("the surface beyond this edge is not smooth with the face (a crease or a kink lies on the edge or inside the extension)");
    for &k in &knots {
        for i in 0..=16 {
            let a = a0 + (a1 - a0) * i as f64 / 16.0;
            let dr = t.derivs(k, a, 2);
            let dl = rf.derivs(cc - k, a, 2);
            let right: Jet = (dr[1][0], dr[0][1], dr[2][0], dr[1][1], dr[0][2]);
            let left: Jet = (-dl[1][0], dl[0][1], dl[2][0], -dl[1][1], dl[0][2]);
            let (nr, nl) = (right.0.cross(right.1), left.0.cross(left.1));
            if !(nr.len() > 1e-14 * right.0.len() * right.1.len() && nl.len() > 1e-14 * left.0.len() * left.1.len()) {
                return Err(crease());
            }
            let (nr, nl) = (nr.normalize(), nl.normalize());
            if !(nr.dot(nl) > 0.0 && nr.cross(nl).len() <= 1e-7) {
                return Err(crease());
            }
            if !g2 {
                continue;
            }
            let e1 = right.1.normalize();
            let e2 = nr.cross(e1);
            for w in [e1, e2, (e1 + e2).normalize()] {
                let (kr, kl) = (normal_curvature(&right, nr, w), normal_curvature(&left, nr, w));
                if !((kr - kl).abs() <= 1e-6 * kr.abs().max(kl.abs()) + 1e-9 / size) {
                    return Err(crease());
                }
            }
        }
    }
    Ok(())
}

/// One-sided derivatives of a surface across the old edge `c`, from its outer side (`outer`) or the face's side (a knot
/// at `c` is approached from that side). `derivs(a)` gives them with the cross direction as the first index, in the
/// surface's own cross parameter.
struct OneSided {
    s: BSplineSurface,
    c: f64,
    /// `s` is the surface reflected in its cross parameter: odd cross derivatives change sign
    flip: bool,
}

impl OneSided {
    fn derivs(&self, a: f64) -> Vec<Vec<Vec3>> {
        let mut d = self.s.derivs(self.c, a, 2);
        if self.flip {
            d[1][0] = -d[1][0];
            d[1][1] = -d[1][1];
        }
        d
    }
}

fn one_sided(s: &BSplineSurface, side: Side, c: f64, outer: bool) -> OneSided {
    let t = if side.across_u() { s.clone() } else { s.transposed() };
    // the right-hand side of a high side is its outer side
    if outer != side.low() {
        return OneSided { s: t, c, flip: false };
    }
    let cc = t.knots_u[0] + t.knots_u[t.knots_u.len() - 1];
    let mut ctrl = Vec::with_capacity(t.ctrl.len());
    let mut ws = Vec::with_capacity(t.ctrl.len());
    for i in (0..t.nu).rev() {
        for j in 0..t.nv {
            ctrl.push(t.cp(i, j));
            ws.push(t.weight(i, j));
        }
    }
    let rf = BSplineSurface { knots_u: t.knots_u.iter().rev().map(|&k| cc - k).collect(), ctrl, weights: t.weights.as_ref().map(|_| ws), ..t.clone() };
    OneSided { s: rf, c: cc - c, flip: true }
}

/// Replace face `f` by a face on `ext` over the rectangle `(u, v)` (same name, sense, shell; the loop wound as before).
fn rebuild(out: &mut Body, f: FaceId, ext: BSplineSurface, (u, v): ((f64, f64), (f64, f64)), ccw: bool) {
    let face = out.face(f).clone();
    let mut old_vs: Vec<VertexId> = vec![];
    for &l in &face.loops {
        for c in out.lp(l).coedges.clone() {
            let ed = out.coedge(c).edge;
            old_vs.push(out.edge(ed).v0);
            old_vs.push(out.edge(ed).v1);
            out.edge_mut(ed).alive = false;
            out.coedge_mut(c).alive = false;
        }
        out.lp_mut(l).alive = false;
    }
    out.face_mut(f).alive = false;
    for v in old_vs {
        let used = out.edge_ids().any(|e| out.edge(e).v0 == v || out.edge(e).v1 == v);
        if !used {
            out.vertex_mut(v).alive = false;
        }
    }
    let corners = [ext.eval(u.0, v.0), ext.eval(u.1, v.0), ext.eval(u.1, v.1), ext.eval(u.0, v.1)];
    let vs: Vec<VertexId> = corners.iter().map(|&p| out.add_vertex(p)).collect();
    let edges = top_edges(out, &ext, (u, v), &vs);
    let nf = out.add_face(face.shell, Surface::BSpline(Box::new(ext)), face.sense, face.name.clone());
    out.face_mut(nf).absorbed = face.absorbed.clone();
    let lp = out.add_loop(nf);
    let mut list = top_loop(&edges, (u.0, u.1, v.0, v.1));
    if !ccw {
        list = list.into_iter().rev().map(|(e, r, p)| (e, !r, p)).collect();
    }
    for (e, r, p) in list {
        out.add_coedge(lp, e, r, Some(p));
    }
}

#[cfg(test)]
mod tests {
    use super::super::{extend, Shape};
    use super::*;
    use crate::patch_solid::patch_sheet;
    use ck_geom::curve::Curve;

    fn binom(n: usize, k: usize) -> f64 {
        (0..k.min(n + 1)).fold(if k > n { 0.0 } else { 1.0 }, |a, i| a * (n - i) as f64 / (i + 1) as f64)
    }

    /// `(10 u, 10 v, f(u, v))`, `f` a bicubic polynomial, as one bicubic Bezier net on [0, 1]^2.
    const A: [[f64; 4]; 4] = [[0.5, -1.0, 0.25, 0.1], [2.0, 0.3, -0.7, 0.0], [-1.5, 0.4, 0.0, 0.2], [0.8, 0.0, -0.3, 0.05]];

    fn poly(u: f64, v: f64) -> Vec3 {
        let mut z = 0.0;
        for k in 0..4 {
            for l in 0..4 {
                z += A[k][l] * u.powi(k as i32) * v.powi(l as i32);
            }
        }
        Vec3::new(10.0 * u, 10.0 * v, z)
    }

    fn poly_du(u: f64, v: f64) -> Vec3 {
        let mut z = 0.0;
        for k in 1..4 {
            for l in 0..4 {
                z += A[k][l] * k as f64 * u.powi(k as i32 - 1) * v.powi(l as i32);
            }
        }
        Vec3::new(10.0, 0.0, z)
    }

    fn poly_patch() -> BSplineSurface {
        let mut ctrl = vec![];
        for i in 0..4 {
            for j in 0..4 {
                let mut z = 0.0;
                for k in 0..4 {
                    for l in 0..4 {
                        z += A[k][l] * binom(i, k) / binom(3, k) * binom(j, l) / binom(3, l);
                    }
                }
                ctrl.push(Vec3::new(10.0 * i as f64 / 3.0, 10.0 * j as f64 / 3.0, z));
            }
        }
        let k = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        BSplineSurface::new(3, 3, k.clone(), k, 4, 4, ctrl, None).unwrap().insert_knot_u(0.4, 1).insert_knot_v(0.6, 1)
    }

    /// The open edge whose middle is nearest `p`.
    fn edge_near(b: &Body, p: Vec3) -> EdgeId {
        b.edge_ids()
            .min_by(|&x, &y| {
                let m = |e: EdgeId| {
                    let ed = b.edge(e);
                    ed.curve.eval(0.5 * (ed.t0 + ed.t1)).dist(p)
                };
                m(x).total_cmp(&m(y))
            })
            .unwrap()
    }

    fn only_face(b: &Body) -> (FaceId, BSplineSurface) {
        let fs: Vec<FaceId> = b.face_ids().collect();
        assert_eq!(fs.len(), 1);
        let Surface::BSpline(s) = &b.face(fs[0]).surface else { panic!("not a spline face") };
        (fs[0], (**s).clone())
    }

    /// Length of `u -> poly(u, v)` from `u0` to `u1` (composite Simpson, 20000 steps, on the closed form).
    fn poly_len_u(u0: f64, u1: f64, v: f64) -> f64 {
        let n = 20000;
        let h = (u1 - u0) / n as f64;
        let f = |u: f64| poly_du(u, v).len();
        let mut s = f(u0) + f(u1);
        for k in 1..n {
            s += f(u0 + h * k as f64) * if k % 2 == 1 { 4.0 } else { 2.0 };
        }
        (s * h / 3.0).abs()
    }

    #[test]
    fn a_polynomial_patch_extends_on_each_side_as_its_own_polynomial() {
        let s = poly_patch();
        let sheet = patch_sheet("P", &s, None).unwrap();
        // the middle of each side, and the distance asked
        for (mid, d) in [(poly(0.0, 0.5), 4.0), (poly(1.0, 0.5), 2.5), (poly(0.5, 0.0), 3.0), (poly(0.5, 1.0), 6.0)] {
            let e = edge_near(&sheet, mid);
            let out = extend(&sheet, &[e], Shape::Same, &End::Distance(d), "F2", 1e-6).unwrap();
            let (f, ext) = only_face(&out);
            assert_eq!(out.face(f).name.id(), "P.S.top");
            assert_eq!(out.face_edges(f).len(), 4);
            assert_eq!(issue_kinds(&out, 1e-6), Vec::<&str>::new(), "the extended sheet validates");
            // the face's rectangle: read it back from the corners
            let ((u0, u1), (v0, v1)) = ext.domain();
            // every point of the new surface is the polynomial
            for i in 0..=20 {
                for j in 0..=20 {
                    let (u, v) = (u0 + (u1 - u0) * i as f64 / 20.0, v0 + (v1 - v0) * j as f64 / 20.0);
                    assert!(ext.eval(u, v).dist(poly(u, v)) < 1e-9, "({u}, {v})");
                }
            }
            // the length across the old side at its middle is d (closed-form integrand, Simpson)
            let got = if (u1 - u0 - 1.0).abs() > 1e-12 {
                let new_u = if u0 < 0.0 { u0 } else { u1 };
                poly_len_u(if u0 < 0.0 { 0.0 } else { 1.0 }, new_u, 0.5)
            } else {
                // across v: x stays, y = 10 v, z = f; integrate numerically on the surface itself is the code under
                // test, so use the closed form again with u and v swapped through a finite-difference-free route
                let new_v = if v0 < 0.0 { v0 } else { v1 };
                let n = 20000;
                let (a, b) = (if v0 < 0.0 { 0.0 } else { 1.0 }, new_v);
                let h = (b - a) / n as f64;
                let dv = |v: f64| {
                    let mut z = 0.0;
                    for k in 0..4 {
                        for l in 1..4 {
                            z += A[k][l] * l as f64 * 0.5f64.powi(k as i32) * v.powi(l as i32 - 1);
                        }
                    }
                    Vec3::new(0.0, 10.0, z).len()
                };
                let mut sum = dv(a) + dv(b);
                for k in 1..n {
                    sum += dv(a + h * k as f64) * if k % 2 == 1 { 4.0 } else { 2.0 };
                }
                (sum * h / 3.0).abs()
            };
            assert!((got - d).abs() < 1e-7, "length across {got} vs {d}");
        }
    }

    #[test]
    fn a_face_on_part_of_its_surface_is_untrimmed_first() {
        let s = poly_patch();
        let sheet = patch_sheet("Q", &s, Some(((0.2, 0.7), (0.1, 0.8)))).unwrap();
        // a short distance stays inside the surface: the surface is kept as it is
        let e = edge_near(&sheet, poly(0.2, 0.45));
        let out = extend(&sheet, &[e], Shape::Same, &End::Distance(1.0), "F2", 1e-6).unwrap();
        let (f, ext) = only_face(&out);
        assert_eq!(ext, s, "an untrim keeps the surface");
        let lo_u = out.face_edges(f).iter().flat_map(|&x| [out.edge(x).curve.eval(out.edge(x).t0), out.edge(x).curve.eval(out.edge(x).t1)]).map(|p| p.x).fold(f64::INFINITY, f64::min);
        let new_u = lo_u / 10.0;
        assert!(new_u > 0.0 && new_u < 0.2, "{new_u}");
        assert!((poly_len_u(0.2, new_u, 0.45) - 1.0).abs() < 1e-7);
        // a long one goes past the surface's end, still on the polynomial
        let out = extend(&sheet, &[e], Shape::Same, &End::Distance(5.0), "F2", 1e-6).unwrap();
        let (_, ext) = only_face(&out);
        let ((u0, _), _) = ext.domain();
        assert!(u0 < 0.0);
        assert!((poly_len_u(0.2, u0, 0.45) - 5.0).abs() < 1e-7);
        for i in 0..=10 {
            let u = u0 + (0.7 - u0) * i as f64 / 10.0;
            assert!(ext.eval(u, 0.3).dist(poly(u, 0.3)) < 1e-9);
        }
        assert_eq!(issue_kinds(&out, 1e-6), Vec::<&str>::new());
    }

    /// A cylinder of radius 4 (axis z, height 10) over `quarters` quarter turns from angle 0, rational quadratic in u.
    fn arc_sheet(quarters: usize) -> Body {
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let r = 4.0;
        let corner = |k: usize| {
            let a = std::f64::consts::FRAC_PI_2 * k as f64;
            Vec3::new(r * a.cos(), r * a.sin(), 0.0)
        };
        let mut pts = vec![corner(0)];
        let mut wts = vec![1.0];
        for k in 0..quarters {
            pts.push(corner(k) + corner(k + 1));
            wts.push(w);
            pts.push(corner(k + 1));
            wts.push(1.0);
        }
        let mut knots = vec![0.0; 3];
        for k in 1..quarters {
            knots.extend([k as f64, k as f64]);
        }
        knots.extend([quarters as f64; 3]);
        let mut ctrl = vec![];
        let mut ws = vec![];
        for (p, w) in pts.iter().zip(&wts) {
            for z in [0.0, 10.0] {
                ctrl.push(Vec3::new(p.x, p.y, z));
                ws.push(*w);
            }
        }
        let n = pts.len();
        let s = BSplineSurface::new(2, 1, knots, vec![0., 0., 1., 1.], n, 2, ctrl, Some(ws)).unwrap();
        patch_sheet("C", &s, None).unwrap()
    }

    #[test]
    fn a_rational_cylinder_face_extends_on_its_circle() {
        let sheet = arc_sheet(1);
        // the straight edge at angle 90 degrees (x = 0, y = 4), extended by 2 along the circle
        let e = edge_near(&sheet, Vec3::new(0.0, 4.0, 5.0));
        let out = extend(&sheet, &[e], Shape::Same, &End::Distance(2.0), "F2", 1e-6).unwrap();
        let (f, ext) = only_face(&out);
        let ((u0, u1), _) = ext.domain();
        for i in 0..=40 {
            let p = ext.eval(u0 + (u1 - u0) * i as f64 / 40.0, 0.25);
            assert!(((p.x * p.x + p.y * p.y).sqrt() - 4.0).abs() < 1e-9 && (p.z - 2.5).abs() < 1e-9, "{p:?}");
        }
        // the new straight edge sits at angle 90 degrees + 2 / 4 radians
        let a = std::f64::consts::FRAC_PI_2 + 0.5;
        let want = Vec3::new(4.0 * a.cos(), 4.0 * a.sin(), 5.0);
        let got = out.face_edges(f).into_iter().map(|x| out.edge(x).curve.eval(0.5 * (out.edge(x).t0 + out.edge(x).t1))).map(|p| p.dist(want)).fold(f64::INFINITY, f64::min);
        assert!(got < 1e-7, "new edge {got} from where it should be");
        assert_eq!(issue_kinds(&out, 1e-6), Vec::<&str>::new());
    }

    #[test]
    fn refusals_name_their_reason() {
        let sheet = arc_sheet(1);
        let e = edge_near(&sheet, Vec3::new(0.0, 4.0, 5.0));
        // a quarter-circle span carried on reaches a weight that is not positive at half a turn from its start
        // (control weight sqrt(1/2) + delta (1 - sqrt(1/2)) for delta past 2.414): 97 degrees more is refused
        let err = extend(&sheet, &[e], Shape::Same, &End::Distance(4.0 * 1.7), "F2", 1e-6).unwrap_err();
        assert_eq!(err.code, "extendFolds", "{err}");
        assert!(err.detail.contains("breaks down"), "{err}");
        // a three-quarter cylinder carried on by 80 degrees ends 10 degrees short of its own start (0.70 away): proved
        // clear, so accepted (the sampled rule of F2a refused it)
        let sheet3 = arc_sheet(3);
        let e3 = edge_near(&sheet3, Vec3::new(0.0, -4.0, 5.0));
        assert!(extend(&sheet3, &[e3], Shape::Same, &End::Distance(4.0 * 0.3), "F2", 1e-6).is_ok());
        assert!(extend(&sheet3, &[e3], Shape::Same, &End::Distance(4.0 * 80f64.to_radians()), "F2", 1e-6).is_ok());
        // a surface target, a distance not above 0
        let target = Surface::plane(Vec3::new(0.0, 0.0, -5.0), Vec3::Z);
        let err = extend(&sheet, &[e], Shape::Same, &End::Surface(target), "F2", 1e-6).unwrap_err();
        assert_eq!((err.code, err.detail.contains("distance only")), ("extendUnsupported", true), "{err}");
        let err = extend(&sheet, &[e], Shape::Same, &End::Distance(-1.0), "F2", 1e-6).unwrap_err();
        assert_eq!(err.code, "invalidValue", "{err}");
    }

    #[test]
    fn a_curve_that_turns_back_is_refused_past_the_turn() {
        // across u: (10 (u - u^3), 10 v, 5 u^2) as a cubic in u: it turns back at u = -1/sqrt 3 when carried on below 0
        let xs = [0.0, 1.0 / 3.0, 2.0 / 3.0, 0.0];
        let zs = [0.0, 0.0, 1.0 / 3.0, 1.0];
        let mut ctrl = vec![];
        for i in 0..4 {
            for j in 0..2 {
                ctrl.push(Vec3::new(10.0 * xs[i], 10.0 * j as f64, 5.0 * zs[i]));
            }
        }
        let s = BSplineSurface::new(3, 1, vec![0., 0., 0., 0., 1., 1., 1., 1.], vec![0., 0., 1., 1.], 4, 2, ctrl, None).unwrap();
        // the net is right: x(0.5) = 10 (0.5 - 0.125), z(0.5) = 1.25
        let p = s.eval(0.5, 0.0);
        assert!((p.x - 3.75).abs() < 1e-12 && (p.z - 1.25).abs() < 1e-12, "{p:?}");
        let sheet = patch_sheet("T", &s, None).unwrap();
        let e = edge_near(&sheet, Vec3::new(0.0, 5.0, 0.0));
        assert!(extend(&sheet, &[e], Shape::Same, &End::Distance(3.0), "F2", 1e-6).is_ok());
        let err = extend(&sheet, &[e], Shape::Same, &End::Distance(12.0), "F2", 1e-6).unwrap_err();
        assert_eq!(err.code, "extendFolds", "{err}");
        assert!(err.detail.contains("turns"), "{err}");
    }

    /// A cylinder of radius 4, height 10: `n` rational quadratic spans of `th` radians each from angle 0.
    fn arc_surf(n: usize, th: f64) -> BSplineSurface {
        arc_spans(&vec![th; n], &|_| 0.0)
    }

    fn arc_spans(spans: &[f64], zoff: &dyn Fn(usize) -> f64) -> BSplineSurface {
        arc_spans_r(4.0, spans, zoff)
    }

    /// A cylinder of radius 4, height 10, one rational quadratic span per angle of `spans` (one knot interval each),
    /// control point `i` raised by `zoff(i)`.
    fn arc_spans_r(r: f64, spans: &[f64], zoff: &dyn Fn(usize) -> f64) -> BSplineSurface {
        let mut pts = vec![(0.0f64, 1.0f64)];
        let mut a = 0.0;
        for &th in spans {
            pts.push((a + 0.5 * th, (0.5 * th).cos()));
            a += th;
            pts.push((a, 1.0));
        }
        let n = spans.len();
        let mut knots = vec![0.0; 3];
        for k in 1..n {
            knots.extend([k as f64, k as f64]);
        }
        knots.extend([n as f64; 3]);
        let mut ctrl = vec![];
        let mut ws = vec![];
        for (i, &(ang, w)) in pts.iter().enumerate() {
            for z in [0.0, 10.0] {
                ctrl.push(Vec3::new(r / w * ang.cos(), r / w * ang.sin(), z + zoff(i)));
                ws.push(w);
            }
        }
        BSplineSurface::new(2, 1, knots, vec![0., 0., 1., 1.], pts.len(), 2, ctrl, Some(ws)).unwrap()
    }

    #[test]
    fn a_strip_that_would_lie_on_the_face_itself_is_refused() {
        // review F1: 350 degrees of cylinder in four spans, its two straight edges not joined; 20 degrees more past
        // 350 would cover the face's own 0..10 degrees
        let sheet = patch_sheet("C", &arc_surf(4, 87.5f64.to_radians()), None).unwrap();
        let end = 350f64.to_radians();
        let e = edge_near(&sheet, Vec3::new(4.0 * end.cos(), 4.0 * end.sin(), 5.0));
        let err = extend(&sheet, &[e], Shape::Same, &End::Distance(4.0 * 20f64.to_radians()), "F2", 1e-6).unwrap_err();
        assert_eq!((err.code, err.detail.contains("curls back")), ("extendFolds", true), "{err}");
        // 4 degrees more stays clear of it (the strip ends 6 degrees short of the face's start)
        assert!(extend(&sheet, &[e], Shape::Same, &End::Distance(4.0 * 4f64.to_radians()), "F2", 1e-6).is_ok());
    }

    #[test]
    fn a_face_trimmed_by_a_curve_that_is_no_side_is_refused() {
        // review F2: a flat sheet (y in [0, 10] of a surface over y in [-5, 15]) whose bottom edge is the wave
        // y = sin(pi x / 5): on the surface, through the side's three sample points (ends and middle), 1 off between
        for o in [Vec3::ZERO, Vec3::new(1e4, -2e4, 5e3)] {
            let ctrl = [Vec3::new(0., -5., 0.), Vec3::new(0., 15., 0.), Vec3::new(10., -5., 0.), Vec3::new(10., 15., 0.)].map(|p| p + o).to_vec();
            let s = BSplineSurface::new(1, 1, vec![0., 0., 1., 1.], vec![0., 0., 1., 1.], 2, 2, ctrl, None).unwrap();
            let mut sheet = patch_sheet("B", &s, Some(((0.0, 1.0), (0.25, 0.75)))).unwrap();
            let bottom = edge_near(&sheet, Vec3::new(5.0, 0.0, 0.0) + o);
            let ed = &mut sheet.edges[bottom.idx()];
            ed.curve = Curve::Sinusoid { frame: ck_geom::Frame::from_xy(o, Vec3::X, Vec3::Y), amp: 1.0, freq: std::f64::consts::PI / 5.0, phase: 0.0 };
            (ed.t0, ed.t1) = (0.0, 10.0);
            for c in ed.coedges.clone() {
                sheet.coedges[c.idx()].pcurve = None;
            }
            let top = edge_near(&sheet, Vec3::new(5.0, 10.0, 0.0) + o);
            let err = extend(&sheet, &[top], Shape::Same, &End::Distance(2.0), "F2", 1e-6).unwrap_err();
            assert_eq!((err.code, err.detail.contains("does not run along a side")), ("extendUnsupported", true), "{err}");
        }
    }

    #[test]
    fn a_crease_inside_the_strip_is_refused_and_a_smooth_parameter_joint_is_not() {
        // review F3: degree 1 across, a 30 degree crease at u = 1, the face on u in [1.5, 2]: every distance that
        // carries the strip over the crease is refused for it
        let a = 30f64.to_radians();
        let cols = [Vec3::new(-10.0 * a.cos(), 0.0, 10.0 * a.sin()), Vec3::ZERO, Vec3::new(10., 0., 0.)];
        let mut ctrl = vec![];
        for c in cols {
            for y in [0.0, 10.0] {
                ctrl.push(Vec3::new(c.x, y, c.z));
            }
        }
        let s = BSplineSurface::new(1, 1, vec![0., 0., 1., 2., 2.], vec![0., 0., 1., 1.], 3, 2, ctrl, None).unwrap();
        let sheet = patch_sheet("K", &s, Some(((1.5, 2.0), (0.0, 1.0)))).unwrap();
        let e = edge_near(&sheet, Vec3::new(5.0, 5.0, 0.0));
        assert!(extend(&sheet, &[e], Shape::Same, &End::Distance(4.0), "F2", 1e-6).is_ok(), "short of the crease");
        for d in [5.5, 7.3, 9.0, 10.0] {
            let err = extend(&sheet, &[e], Shape::Same, &End::Distance(d), "F2", 1e-6).unwrap_err();
            assert_eq!((err.code, err.detail.contains("not smooth with the face")), ("extendUnsupported", true), "d = {d}: {err}");
        }
        // review F4: a half cylinder in two quarter spans, the face ending on their double knot: the circle goes on
        // smoothly, so the extension is accepted and stays on it
        let sheet = patch_sheet("H", &arc_surf(2, std::f64::consts::FRAC_PI_2), Some(((0.0, 1.0), (0.0, 1.0)))).unwrap();
        let e = edge_near(&sheet, Vec3::new(0.0, 4.0, 5.0));
        let out = extend(&sheet, &[e], Shape::Same, &End::Distance(1.0), "F2", 1e-6).unwrap();
        let (f, ext) = only_face(&out);
        let far = out.face_edges(f).into_iter().map(|x| out.edge(x).curve.eval(0.5 * (out.edge(x).t0 + out.edge(x).t1))).map(|p| (p.y.atan2(p.x), p)).fold((f64::NEG_INFINITY, Vec3::ZERO), |m, x| if x.0 > m.0 { x } else { m });
        assert!((far.0 - (std::f64::consts::FRAC_PI_2 + 0.25)).abs() < 1e-7 && ((far.1.x.hypot(far.1.y)) - 4.0).abs() < 1e-9, "{far:?}");
        assert_eq!(ext, arc_surf(2, std::f64::consts::FRAC_PI_2), "an untrim keeps the surface");
    }

    #[test]
    fn a_knot_where_the_parameter_speed_jumps_is_measured_span_by_span() {
        // review round 2, W-A: the polynomial patch split at u = 0.5 to multiplicity 3 and its knots below 0.5 squeezed
        // by 0.4 (same shape, the parameter speed jumps at the knot, now at 0.2); the face on u in [0.5, 1] extended
        // back over the knot: the length across, on the closed-form polynomial, is exactly d
        let one = poly_patch();
        let mut sq = one.insert_knot_u(0.5, 3);
        sq.knots_u = sq.knots_u.iter().map(|&x| if x <= 0.5 { 0.4 * x } else { x }).collect();
        let sheet = patch_sheet("W", &sq, Some(((0.5, 1.0), (0.0, 1.0)))).unwrap();
        // the knot is now at 0.2; the face's edge u = 0.5 lies at x = 6.875 (old parameter 0.6875), and x = 10 u_old
        let edge_x = sq.eval(0.5, 0.5).x;
        assert!((edge_x - 6.875).abs() < 1e-12 && sq.eval(0.5, 0.5).dist(poly(0.6875, 0.5)) < 1e-12);
        for d in [2.0, 3.3, 4.0] {
            let e = edge_near(&sheet, poly(0.6875, 0.5));
            let out = extend(&sheet, &[e], Shape::Same, &End::Distance(d), "F2", 1e-6).unwrap_or_else(|err| panic!("d = {d}: {err}"));
            let (f, _) = only_face(&out);
            let lo_x = out.face_edges(f).iter().flat_map(|&x| [out.edge(x).curve.eval(out.edge(x).t0), out.edge(x).curve.eval(out.edge(x).t1)]).map(|p| p.x).fold(f64::INFINITY, f64::min);
            assert!(lo_x < 5.0, "d = {d}: the strip crosses the knot (old u = 0.5, x = 5): new edge at x = {lo_x}");
            let got = poly_len_u(lo_x / 10.0, edge_x / 10.0, 0.5);
            assert!((got - d).abs() <= 1e-7 * d, "d = {d}: length across {got}");
        }
        // W-A: a circle of r = 4 in a 60 and a 90 degree span (speed jumps at the knot); the face on u in [1.3, 2]
        // carried back over the knot by an arc of 30 / 47.3 / 55 degrees: on the circle, the new edge where the arc says
        let s = arc_spans(&[60f64.to_radians(), 90f64.to_radians()], &|_| 0.0);
        let sheet = patch_sheet("V", &s, Some(((1.3, 2.0), (0.0, 1.0)))).unwrap();
        let p0 = s.eval(1.3, 0.5);
        let a0 = p0.y.atan2(p0.x);
        for deg in [30.0f64, 47.3, 55.0] {
            let e = edge_near(&sheet, p0);
            let out = extend(&sheet, &[e], Shape::Same, &End::Distance(4.0 * deg.to_radians()), "F2", 1e-6).unwrap_or_else(|err| panic!("{deg} deg: {err}"));
            let (f, _) = only_face(&out);
            let want = a0 - deg.to_radians();
            let got = out.face_edges(f).into_iter().map(|x| out.edge(x).curve.eval(0.5 * (out.edge(x).t0 + out.edge(x).t1))).map(|p| p.y.atan2(p.x)).fold(f64::INFINITY, f64::min);
            assert!((got - want).abs() <= 1e-7 * deg.to_radians(), "{deg} deg: new edge at {got}, want {want}");
        }
    }

    /// A sheet of degree 1 across through the profile `cols` (in x, z), 10 deep in y.
    fn profile_sheet(name: &str, cols: &[(f64, f64)]) -> Body {
        let mut ctrl = vec![];
        for &(x, z) in cols {
            for y in [0.0, 10.0] {
                ctrl.push(Vec3::new(x, y, z));
            }
        }
        let n = cols.len();
        let mut knots = vec![0.0, 0.0];
        knots.extend((1..n - 1).map(|k| k as f64));
        knots.extend([(n - 1) as f64; 2]);
        let s = BSplineSurface::new(1, 1, knots, vec![0., 0., 1., 1.], n, 2, ctrl, None).unwrap();
        patch_sheet(name, &s, None).unwrap()
    }

    #[test]
    fn a_strip_beside_a_wall_is_accepted_while_proved_clear_and_one_on_the_face_is_refused() {
        // review rounds 2 and 3 (W4, W5): a J profile (short leg 2 high, base 1, long leg 10 high); the short leg carried
        // upward runs beside the long leg 1 away and never meets it: proved clear at every length (the sampled rule of
        // F2a refused it past twice the gap)
        let sheet = profile_sheet("J", &[(0., 2.), (0., 0.), (1., 0.), (1., 10.)]);
        let e = edge_near(&sheet, Vec3::new(0., 5., 2.));
        for d in [1.0, 1.9, 2.5, 4.0, 7.0, 12.0] {
            assert!(extend(&sheet, &[e], Shape::Same, &End::Distance(d), "F2", 1e-6).is_ok(), "J profile d = {d}");
        }
        // W5: the long leg bows in to 0.5 from the short leg at mid height and back out
        let sheet = profile_sheet("J", &[(0., 2.), (0., 0.), (1., 0.), (0.5, 5.), (1., 10.)]);
        let e = edge_near(&sheet, Vec3::new(0., 5., 2.));
        for d in [2.0, 4.0, 7.0] {
            assert!(extend(&sheet, &[e], Shape::Same, &End::Distance(d), "F2", 1e-6).is_ok(), "bowed J d = {d}");
        }
        // the long leg bows in until it touches the short leg's line at height 5: a strip ending 0.1 below is 0.0196 from
        // it and accepted; one reaching the touching line, or within the clearance of it, or past it, is refused
        let sheet = profile_sheet("J", &[(0., 2.), (0., 0.), (1., 0.), (0., 5.), (1., 10.)]);
        let e = edge_near(&sheet, Vec3::new(0., 5., 2.));
        for d in [2.0, 2.9] {
            assert!(extend(&sheet, &[e], Shape::Same, &End::Distance(d), "F2", 1e-6).is_ok(), "touching J d = {d}");
        }
        for d in [2.99999, 3.0, 4.0, 7.0] {
            let err = extend(&sheet, &[e], Shape::Same, &End::Distance(d), "F2", 1e-6).unwrap_err();
            assert_eq!((err.code, err.detail.contains("curls back")), ("extendFolds", true), "touching J d = {d}: {err}");
        }
        // a helical band (350 degrees, rising 6 a turn, 10 high) carried 20 degrees on lies partly on its own start
        let th = 87.5f64.to_radians();
        let band = arc_spans(&[th; 4], &|i| 6.0 * (i as f64 * 0.5 * th) / std::f64::consts::TAU);
        let sheet = patch_sheet("H", &band, None).unwrap();
        let end = 350f64.to_radians();
        let e = edge_near(&sheet, Vec3::new(4.0 * end.cos(), 4.0 * end.sin(), 5.0 + 6.0 * 350.0 / 360.0));
        let err = extend(&sheet, &[e], Shape::Same, &End::Distance(4.0 * 20f64.to_radians()), "F2", 1e-6).unwrap_err();
        assert_eq!((err.code, err.detail.contains("curls back")), ("extendFolds", true), "{err}");
    }

    #[test]
    fn a_sheet_closing_on_itself_is_refused_past_its_start() {
        // review round 3, F5: a cylinder in four equal spans covering `total` degrees, its straight edges not joined,
        // carried past the end by an arc of `extra` degrees; past 360 the strip lies on the face's own start (refused,
        // with the point found), short of it the strip is proved clear (accepted, down to 0.1 degree short). Also an
        // elliptic tube (the cylinder stretched 2:1 in x, an exact map of the net)
        let cases: [(f64, f64, bool); 18] = [
            (350.0, 4.0, true),
            (350.0, 5.0, true),
            (350.0, 9.0, true),
            (355.0, 4.9, true),
            (359.0, 0.9, true),
            (350.0, 12.0, false),
            (350.0, 15.0, false),
            (350.0, 20.0, false),
            (350.0, 30.0, false),
            (355.0, 20.0, false),
            (358.0, 20.0, false),
            (358.0, 40.0, false),
            (359.0, 20.0, false),
            (359.5, 30.0, false),
            (360.0, 10.0, false),
            (360.0, 20.0, false),
            (359.0, 4.0, false),
            (360.0, 1.0, false),
        ];
        for r in [4.0, 25.0] {
            for stretch in [1.0, 2.0] {
                for (total, extra, ok) in cases {
                    let s = arc_spans_r(r, &[f64::to_radians(total / 4.0); 4], &|_| 0.0).map(|p| Vec3::new(stretch * p.x, p.y, p.z));
                    let sheet = patch_sheet("C", &s, None).unwrap();
                    let end = s.eval(4.0, 0.5);
                    let e = edge_near(&sheet, end);
                    // the arc length past the end on the circle; on the ellipse the same parameter-free ask (r x angle)
                    let got = extend(&sheet, &[e], Shape::Same, &End::Distance(r * extra.to_radians()), "F2", 1e-6);
                    match (&got, ok) {
                        (Ok(_), true) => {}
                        (Err(err), false) => assert!(err.code == "extendFolds" && err.detail.contains("curls back"), "r {r} x{stretch} {total}+{extra}: {err}"),
                        _ => panic!("r {r} x{stretch} {total}+{extra}: {}", match &got { Ok(_) => "accepted".to_string(), Err(e) => format!("refused: {e}") }),
                    }
                }
            }
        }
    }

    #[test]
    fn a_closed_tube_extends_along_its_axis_across_its_seam() {
        // review I4: a full 360 degree tube (four rational spans, its two seam rows equal to rounding), its top or
        // bottom circle extended along the axis, is a longer tube: the clearance is proved with the two sides of the
        // seam as neighbours. Checked without the construction: every point of the new face's surface lies on the
        // (elliptic) cylinder, and the face's edges reach the asked height. Extending a seam side wraps the tube onto
        // its own start and stays refused; a tube whose seam is open by more than the tolerance is not glued
        for r in [4.0, 25.0] {
            for stretch in [1.0, 2.0] {
                let s = arc_spans_r(r, &[std::f64::consts::FRAC_PI_2; 4], &|_| 0.0).map(|p| Vec3::new(stretch * p.x, p.y, p.z));
                let sheet = patch_sheet("T", &s, None).unwrap();
                for (z, d) in [(10.0, 2.0), (0.0, 0.5), (10.0, 7.0)] {
                    for shape in [Shape::Same, Shape::Linear] {
                        let tag = format!("r {r} x{stretch} z {z} d {d} {shape:?}");
                        let e = edge_near(&sheet, Vec3::new(-stretch * r, 0.0, z));
                        let out = extend(&sheet, &[e], shape, &End::Distance(d), "F2", 1e-6).unwrap_or_else(|err| panic!("{tag}: {err}"));
                        let (_, ext) = only_face(&out);
                        let ((u0, u1), (v0, v1)) = ext.domain();
                        for i in 0..=64 {
                            for j in 0..=16 {
                                let p = ext.eval(u0 + (u1 - u0) * i as f64 / 64.0, v0 + (v1 - v0) * j as f64 / 16.0);
                                let q = (p.x / (stretch * r)).hypot(p.y / r);
                                assert!((q - 1.0).abs() <= 1e-9, "{tag}: off the cylinder by {}", q - 1.0);
                            }
                        }
                        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
                        for e in out.edge_ids() {
                            let ed = out.edge(e);
                            for k in 0..=8 {
                                let p = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / 8.0);
                                lo = lo.min(p.z);
                                hi = hi.max(p.z);
                            }
                        }
                        let (want_lo, want_hi) = if z > 5.0 { (0.0, 10.0 + d) } else { (-d, 10.0) };
                        assert!((lo - want_lo).abs() <= 1e-9 && (hi - want_hi).abs() <= 1e-9, "{tag}: z from {lo} to {hi}");
                    }
                }
                // the seam side: past 360 degrees, onto the face's own start
                let e = edge_near(&sheet, Vec3::new(stretch * r, 0.0, 5.0));
                let err = extend(&sheet, &[e], Shape::Same, &End::Distance(r * 10f64.to_radians()), "F2", 1e-6).err().expect("seam side accepted");
                assert!(err.code == "extendFolds" && err.detail.contains("curls back"), "r {r} x{stretch} seam side: {err}");
            }
        }
        // a face slit along the seam (the closed surface, the face short of the whole turn by `slit` of the last span):
        // glued only for a face over the whole turn, so a slit narrower than the clearance (1e-4) is refused as
        // before, and a wide one is proved clear the ordinary way
        let s = arc_spans_r(4.0, &[std::f64::consts::FRAC_PI_2; 4], &|_| 0.0);
        for (slit, ok) in [(0.1, true), (1e-2, true), (1e-5, false), (1e-7, false)] {
            let sheet = patch_sheet("T", &s, Some(((0.0, 4.0 - slit), (0.0, 1.0)))).unwrap();
            let e = edge_near(&sheet, Vec3::new(-4.0, 0.0, 10.0));
            let got = extend(&sheet, &[e], Shape::Same, &End::Distance(2.0), "F2", 1e-6);
            match (&got, ok) {
                (Ok(_), true) => {}
                (Err(err), false) => assert_eq!(err.code, "extendFolds", "slit {slit}: {err}"),
                _ => panic!("slit {slit}: {}", match &got { Ok(_) => "accepted".to_string(), Err(e) => format!("refused: {e}") }),
            }
        }
        // the seam opened by 1e-5 radially (above the model tolerance): the two sides are not glued, still refused
        let mut s = arc_spans_r(4.0, &[std::f64::consts::FRAC_PI_2; 4], &|_| 0.0);
        for j in 0..s.nv {
            let k = (s.nu - 1) * s.nv + j;
            s.ctrl[k] = s.ctrl[k] + Vec3::new(1e-5, 0.0, 0.0);
        }
        let sheet = patch_sheet("T", &s, None).unwrap();
        let e = edge_near(&sheet, Vec3::new(-4.0, 0.0, 10.0));
        let err = extend(&sheet, &[e], Shape::Same, &End::Distance(2.0), "F2", 1e-6).err().expect("open seam glued");
        assert_eq!(err.code, "extendFolds", "{err}");
    }

    #[test]
    fn a_closed_tube_that_folds_is_still_refused_across_its_seam() {
        // a tube tapering from r 4 to r 1 (the apex 10/3 above the top): extended short of the apex it builds, past it
        // the strip passes through itself
        let mut cone = arc_spans_r(4.0, &[std::f64::consts::FRAC_PI_2; 4], &|_| 0.0);
        for i in 0..cone.nu {
            let k = i * cone.nv + 1;
            cone.ctrl[k] = Vec3::new(0.25 * cone.ctrl[k].x, 0.25 * cone.ctrl[k].y, cone.ctrl[k].z);
        }
        let sheet = patch_sheet("T", &cone, None).unwrap();
        let e = edge_near(&sheet, Vec3::new(-1.0, 0.0, 10.0));
        extend(&sheet, &[e], Shape::Linear, &End::Distance(1.0), "F2", 1e-6).unwrap_or_else(|err| panic!("short of the apex: {err}"));
        let err = extend(&sheet, &[e], Shape::Linear, &End::Distance(6.0), "F2", 1e-6).err().expect("past the apex accepted");
        assert_eq!(err.code, "extendFolds", "{err}");

        // a tube of two turns (closed: its end rows agree), the second lying on the first
        let turns = arc_spans_r(4.0, &[std::f64::consts::FRAC_PI_2; 8], &|_| 0.0);
        // a closed profile whose two sides leave the seam along the same line (a cusp of no angle): the last span's
        // middle point straight up from the seam point (4, 0), where the first span leaves it
        let mut cusp = arc_spans_r(4.0, &[std::f64::consts::FRAC_PI_2; 4], &|_| 0.0);
        for (k, z) in [(14, 0.0), (15, 10.0)] {
            cusp.ctrl[k] = Vec3::new(4.0, 6.0, z);
        }
        for (name, s) in [("two turns", turns), ("cusp at the seam", cusp)] {
            let sheet = patch_sheet("T", &s, None).unwrap();
            let e = edge_near(&sheet, Vec3::new(-4.0, 0.0, 10.0));
            for shape in [Shape::Same, Shape::Linear] {
                let err = extend(&sheet, &[e], shape, &End::Distance(2.0), "F2", 1e-6).err().unwrap_or_else(|| panic!("{name} {shape:?}: accepted"));
                assert_eq!(err.code, "extendFolds", "{name} {shape:?}: {err}");
            }
        }
    }

    /// A closed cubic profile of four Bezier spans (first and last control points bit for bit equal) swept 10 along z.
    fn closed_cubic(cols: &[(f64, f64)]) -> BSplineSurface {
        let ctrl = cols.iter().flat_map(|&(x, y)| [Vec3::new(x, y, 0.0), Vec3::new(x, y, 10.0)]).collect();
        let mut k = vec![0.0; 4];
        let spans = (cols.len() - 1) / 3;
        for i in 1..spans {
            k.extend([i as f64; 3]);
        }
        k.extend([spans as f64; 4]);
        BSplineSurface::new(3, 1, k, vec![0., 0., 1., 1.], cols.len(), 2, ctrl, None).unwrap()
    }

    #[test]
    fn a_tube_whose_seam_is_exactly_closed_extends() {
        // both ends of a rim's side are its start point: the direction along it was taken by a tie, wrong on the reversed
        // coedge (`extendUnsupported`, "trimmed by a curve"), while a seam open by 1e-15 extended
        let k = 4.0 * 0.5522847498;
        let p = [(4.0, 0.0), (4.0, k), (k, 4.0), (0.0, 4.0), (-k, 4.0), (-4.0, k), (-4.0, 0.0), (-4.0, -k), (-k, -4.0), (0.0, -4.0), (k, -4.0), (4.0, -k), (4.0, 0.0)];
        let sheet = patch_sheet("T", &closed_cubic(&p), None).unwrap();
        for z in [0.0, 10.0] {
            let e = edge_near(&sheet, Vec3::new(-4.0, 0.0, z));
            extend(&sheet, &[e], Shape::Same, &End::Distance(2.0), "F2", 1e-6).unwrap_or_else(|err| panic!("z {z}: {err}"));
        }
        // exactly closed profiles that lie on themselves at the seam are still refused as folding: a cusp of no angle,
        // and two sides that run back along each other
        let cusp = [(0.0, 0.0), (3.0, 1.0), (4.0, 4.0), (0.0, 5.0), (-4.0, 4.0), (3.0, 1.0), (0.0, 0.0)];
        let lap = [(0.0, 0.0), (2.0, 0.0), (4.0, 0.0), (6.0, 5.0), (4.0, 0.0), (2.0, 0.0), (0.0, 0.0)];
        for (name, cols) in [("cusp", &cusp), ("lap", &lap)] {
            let s = closed_cubic(cols);
            let sheet = patch_sheet("T", &s, None).unwrap();
            for z in [0.0, 1.0] {
                let e = edge_near(&sheet, s.eval(1.0, z));
                let err = extend(&sheet, &[e], Shape::Same, &End::Distance(2.0), "F2", 1e-6).err().unwrap_or_else(|| panic!("{name} {z}: accepted"));
                assert_eq!(err.code, "extendFolds", "{name} {z}: {err}");
            }
        }
    }

    /// Two rational quadratic spans of 45 degrees (r 4, height 10, from angle 0 to 90 degrees), the
    /// middle control points at the usual corners and their weights `cos(22.5 deg) x f`: a circle for `f = 1`, another
    /// conic otherwise. Returns the surface and the last span's control points and middle weight.
    fn uneven_arc(f: f64) -> (BSplineSurface, [Vec3; 3], f64) {
        let r = 4.0;
        let half = 22.5f64.to_radians();
        let at = |deg: f64, rr: f64| Vec3::new(rr * deg.to_radians().cos(), rr * deg.to_radians().sin(), 0.0);
        let w = half.cos() * f;
        let pts = [(at(0.0, r), 1.0), (at(22.5, r / half.cos()), w), (at(45.0, r), 1.0), (at(67.5, r / half.cos()), w), (at(90.0, r), 1.0)];
        let (mut ctrl, mut ws) = (vec![], vec![]);
        for (p, wt) in pts {
            for z in [0.0, 10.0] {
                ctrl.push(Vec3::new(p.x, p.y, z));
                ws.push(wt);
            }
        }
        let s = BSplineSurface::new(2, 1, vec![0., 0., 0., 1., 1., 2., 2., 2.], vec![0., 0., 1., 1.], 5, 2, ctrl, Some(ws)).unwrap();
        (s, [pts[2].0, pts[3].0, pts[4].0], w)
    }

    /// The rational quadratic with control points `p`, middle weight `w`, at local parameter `t` (any real `t`), and its
    /// derivative (closed form, quotient rule).
    fn conic(p: &[Vec3; 3], w: f64, t: f64) -> (Vec3, Vec3) {
        let b = [(1.0 - t) * (1.0 - t), 2.0 * t * (1.0 - t) * w, t * t];
        let db = [-2.0 * (1.0 - t), 2.0 * (1.0 - 2.0 * t) * w, 2.0 * t];
        let n = p[0] * b[0] + p[1] * b[1] + p[2] * b[2];
        let dn = p[0] * db[0] + p[1] * db[1] + p[2] * db[2];
        let (ww, dw) = (b[0] + b[1] + b[2], db[0] + db[1] + db[2]);
        (n * (1.0 / ww), (dn * ww - n * dw) * (1.0 / (ww * ww)))
    }

    /// Composite Simpson of `f` over [a, b], 20000 steps.
    fn simpson(a: f64, b: f64, f: &dyn Fn(f64) -> f64) -> f64 {
        let n = 20000;
        let h = (b - a) / n as f64;
        let mut s = f(a) + f(b);
        for k in 1..n {
            s += f(a + h * k as f64) * if k % 2 == 1 { 4.0 } else { 2.0 };
        }
        s * h / 3.0
    }

    #[test]
    fn faces_whose_iso_lines_fool_a_global_projection_pass_the_side_check() {
        // review W-M1: a 90 degree arc sheet whose middle weights are scaled (a valid conic surface), and the alpha
        // cubic over its whole loop (its edges cross themselves), were refused as "trimmed by a curve": the global
        // closest-point search landed on another branch of the face's own iso-line edges
        for (f, d, ok) in [(10.0, 0.5, true), (1000.0, 0.5, true), (0.1, 0.005, true), (0.1, 0.5, false), (0.001, 0.5, false), (0.001, 1e-3, false)] {
            let (s, p, w) = uneven_arc(f);
            let sheet = patch_sheet("W", &s, None).unwrap();
            let e = edge_near(&sheet, s.eval(2.0, 0.5));
            match extend(&sheet, &[e], Shape::Same, &End::Distance(d), "F2", 1e-6) {
                Ok(out) => {
                    assert!(ok, "x{f} d {d}: accepted, expected a geometric refusal");
                    let (fc, ext) = only_face(&out);
                    assert_eq!(out.face_edges(fc).len(), 4);
                    assert_eq!(issue_kinds(&out, 1e-6), Vec::<&str>::new());
                    let ((u0, u1), _) = ext.domain();
                    assert!(u0 == 0.0 && u1 > 2.0, "x{f}: domain {u0} {u1}");
                    // the strip is the last span's own conic carried on (local parameter u - 1), the old part unchanged
                    for i in 0..=40 {
                        let u = 2.0 + (u1 - 2.0) * i as f64 / 40.0;
                        let want = conic(&p, w, u - 1.0).0 + Vec3::new(0.0, 0.0, 2.5);
                        assert!(ext.eval(u, 0.25).dist(want) < 1e-9, "x{f} d {d} at u {u}");
                        let v = 2.0 * i as f64 / 40.0;
                        assert!(ext.eval(v, 0.7).dist(s.eval(v, 0.7)) < 1e-9);
                    }
                    let len = simpson(1.0, u1 - 1.0, &|t| conic(&p, w, t).1.len());
                    assert!((len - d).abs() <= 1e-7 * d, "x{f} d {d}: length across {len}");
                }
                Err(err) => {
                    assert!(!ok, "x{f} d {d}: {err}");
                    // refused for the geometry beyond the edge, never for the side check
                    assert!(!err.detail.contains("trimmed by a curve") && !err.detail.contains("run along a side"), "x{f} d {d}: {err}");
                    assert_eq!(err.code, "extendFolds", "x{f} d {d}: {err}");
                }
            }
        }
        // the alpha cubic (t^2 - 1, t^3 - t) x 4 on t in [-1.5, 1.5], 4 high: it crosses itself at t = -1 and 1; the edge
        // at t = 1.5 carried on by d follows the cubic
        let c = |t: f64| Vec3::new(4.0 * (t * t - 1.0), 4.0 * (t * t * t - t), 0.0);
        let dc = |t: f64| Vec3::new(8.0 * t, 4.0 * (3.0 * t * t - 1.0), 0.0);
        let (a, b) = (-1.5, 1.5);
        let h = b - a;
        let net = [c(a), c(a) + dc(a) * (h / 3.0), c(b) - dc(b) * (h / 3.0), c(b)];
        let mut ctrl = vec![];
        for q in net {
            for z in [0.0, 4.0] {
                ctrl.push(Vec3::new(q.x, q.y, z));
            }
        }
        let s = BSplineSurface::new(3, 1, vec![a, a, a, a, b, b, b, b], vec![0., 0., 1., 1.], 4, 2, ctrl, None).unwrap();
        assert!(s.eval(0.5, 0.0).dist(c(0.5)) < 1e-12);
        let sheet = patch_sheet("A", &s, None).unwrap();
        let e = edge_near(&sheet, s.eval(b, 0.5));
        for d in [0.3, 1.0, 2.0, 3.0] {
            let out = extend(&sheet, &[e], Shape::Same, &End::Distance(d), "F2", 1e-6).unwrap_or_else(|err| panic!("alpha d {d}: {err}"));
            let (_, ext) = only_face(&out);
            let ((u0, u1), _) = ext.domain();
            assert!(u0 == a && u1 > b);
            for i in 0..=40 {
                let t = a + (u1 - a) * i as f64 / 40.0;
                assert!(ext.eval(t, 0.5).dist(c(t) + Vec3::new(0.0, 0.0, 2.0)) < 1e-9, "alpha d {d} at t {t}");
            }
            let len = simpson(b, u1, &|t| dc(t).len());
            assert!((len - d).abs() <= 1e-7 * d, "alpha d {d}: length across {len}");
        }
        // (an edge on the surface but off its iso-line stays refused: `a_face_trimmed_by_a_curve_that_is_no_side_is_refused`)
    }

    /// The flat sheet of review F2 (y in [0, 10] of a surface over y in [-5, 15]) with its bottom edge replaced by the
    /// wave `y = amp sin(w x + phase)`, x in [0, 10], with the iso-line pcurve kept (u = x / 10) or none; the top edge
    /// extended by 2.
    fn wavy_bottom(amp: f64, w: f64, phase: f64, keep_pc: bool) -> Result<Body, ExtendError> {
        let ctrl = vec![Vec3::new(0., -5., 0.), Vec3::new(0., 15., 0.), Vec3::new(10., -5., 0.), Vec3::new(10., 15., 0.)];
        let s = BSplineSurface::new(1, 1, vec![0., 0., 1., 1.], vec![0., 0., 1., 1.], 2, 2, ctrl, None).unwrap();
        let mut sheet = patch_sheet("B", &s, Some(((0.0, 1.0), (0.25, 0.75)))).unwrap();
        let bottom = edge_near(&sheet, Vec3::new(5.0, 0.0, 0.0));
        let ed = &mut sheet.edges[bottom.idx()];
        ed.curve = Curve::Sinusoid { frame: ck_geom::Frame::from_xy(Vec3::ZERO, Vec3::X, Vec3::Y), amp, freq: w, phase };
        (ed.t0, ed.t1) = (0.0, 10.0);
        for c in ed.coedges.clone() {
            sheet.coedges[c.idx()].pcurve = keep_pc.then(|| ck_geom::curve2::Curve2::Line { o: ck_geom::Vec2::new(0.0, 0.25), d: ck_geom::Vec2::new(0.1, 0.0) });
        }
        let top = edge_near(&sheet, Vec3::new(5.0, 10.0, 0.0));
        extend(&sheet, &[top], Shape::Same, &End::Distance(2.0), "F2", 1e-6)
    }

    #[test]
    fn an_edge_off_its_iso_line_between_the_samples_is_refused() {
        // review I1: with w = 12.8 pi m every one of the 129 samples (x = 10 k / 128) lands on a zero of the wave, so a
        // sampled check sees the edge on the iso-line; the bound between samples does not
        let pi = std::f64::consts::PI;
        for keep_pc in [true, false] {
            for amp in [1.0, 1e-3, 1e-5] {
                for m in [1.0, 2.0, 3.0, 4.0, 8.0] {
                    for phase in [0.0, pi, 1e-3] {
                        let err = wavy_bottom(amp, 12.8 * pi * m, phase, keep_pc).map(|_| ()).unwrap_err();
                        assert_eq!(err.code, "extendUnsupported", "amp {amp} m {m} phase {phase} pc {keep_pc}: {err}");
                        assert!(err.detail.contains("spline face"), "amp {amp} m {m} phase {phase}: {err}");
                    }
                }
            }
            // the F2 wave itself, and a wave within the tolerance (5e-7 off), which is accepted
            assert!(wavy_bottom(1.0, pi / 5.0, 0.0, keep_pc).is_err());
            assert!(wavy_bottom(5e-7, 3.0, 0.0, keep_pc).is_ok(), "a wave within the tolerance");
            assert!(wavy_bottom(2e-6, 3.0, 0.0, keep_pc).is_err(), "a wave twice the tolerance");
        }
    }

    /// A derivative of `poly` of order `du` in u and `dv` in v, in closed form.
    fn poly_d(u: f64, v: f64, du: usize, dv: usize) -> Vec3 {
        let pw = |x: f64, n: usize, k: usize| if k > n { 0.0 } else { (0..k).fold(1.0, |a, i| a * (n - i) as f64) * x.powi((n - k) as i32) };
        let mut z = 0.0;
        for k in 0..4 {
            for l in 0..4 {
                z += A[k][l] * pw(u, k, du) * pw(v, l, dv);
            }
        }
        let lin = |x: f64, d: usize| match d {
            0 => 10.0 * x,
            1 => 10.0,
            _ => 0.0,
        };
        Vec3::new(if dv == 0 { lin(u, du) } else { 0.0 }, if du == 0 { lin(v, dv) } else { 0.0 }, z)
    }

    /// Length of the iso-line `along = a` of `s` from cross `x0` to `x1` (composite Simpson on the surface's own
    /// derivative, 20000 steps: an integrator other than the code's).
    fn simpson_across(s: &BSplineSurface, side: Side, x0: f64, x1: f64, a: f64) -> f64 {
        let n = 20000;
        let h = (x1 - x0) / n as f64;
        let f = |x: f64| {
            let (u, v) = uv(side, x, a);
            let d = s.derivs(u, v, 1);
            if side.across_u() { d[1][0].len() } else { d[0][1].len() }
        };
        let mut sum = f(x0) + f(x1);
        for k in 1..n {
            sum += f(x0 + h * k as f64) * if k % 2 == 1 { 4.0 } else { 2.0 };
        }
        (sum * h / 3.0).abs()
    }

    #[test]
    fn the_other_shapes_continue_the_polynomial_patch_on_each_side() {
        // F2b: linear (ruled), reflective (mirror) and soft (curvature) on the bicubic patch, each side, two distances.
        // Re-measured on the closed form: the old region, the join (C1 for all, C2 for soft; linear and reflective
        // really are not C2 here), the length across, and for linear the strip itself (P + s dP/dcross)
        let s = poly_patch();
        let sheet = patch_sheet("P", &s, None).unwrap();
        let sides = [(Side::ULo, poly(0.0, 0.5), 0.0), (Side::UHi, poly(1.0, 0.5), 1.0), (Side::VLo, poly(0.5, 0.0), 0.0), (Side::VHi, poly(0.5, 1.0), 1.0)];
        for shape in [Shape::Linear, Shape::Reflective, Shape::Soft] {
            for &(side, mid, c) in &sides {
                for d in [1.5, 4.0] {
                    let e = edge_near(&sheet, mid);
                    let out = extend(&sheet, &[e], shape, &End::Distance(d), "F2", 1e-6).unwrap_or_else(|x| panic!("{shape:?} {side:?} d={d}: {x}"));
                    let (f, ext) = only_face(&out);
                    assert_eq!(out.face(f).name.id(), "P.S.top");
                    assert_eq!(out.face_edges(f).len(), 4);
                    assert_eq!(issue_kinds(&out, 1e-6), Vec::<&str>::new(), "{shape:?} {side:?} validates");
                    for i in 0..=20 {
                        for j in 0..=20 {
                            let (u, v) = (i as f64 / 20.0, j as f64 / 20.0);
                            assert!(ext.eval(u, v).dist(poly(u, v)) < 1e-9, "{shape:?} {side:?}: the old region moved at ({u}, {v})");
                        }
                    }
                    let ((u0, u1), (v0, v1)) = ext.domain();
                    let new_c = match side {
                        Side::ULo => u0,
                        Side::UHi => u1,
                        Side::VLo => v0,
                        Side::VHi => v1,
                    };
                    let len = simpson_across(&ext, side, c, new_c, 0.5);
                    assert!((len - d).abs() < 1e-7, "{shape:?} {side:?}: length across {len} vs {d}");
                    // the join, from the extension's side, against the closed form
                    let o = one_sided(&ext, side, c, true);
                    let (cross, along) = if side.across_u() { ((1, 0), (0, 1)) } else { ((0, 1), (1, 0)) };
                    let mut jump = 0.0f64;
                    for i in 0..=10 {
                        let a = i as f64 / 10.0;
                        let dn = o.derivs(a);
                        let (u, v) = uv(side, c, a);
                        let t = poly_d(u, v, cross.0, cross.1);
                        let l = poly_d(u, v, along.0, along.1);
                        let tt = poly_d(u, v, 2 * cross.0, 2 * cross.1);
                        assert!(dn[0][0].dist(poly(u, v)) < 1e-9 && dn[1][0].dist(t) < 1e-7 * t.len() && dn[0][1].dist(l) < 1e-7 * l.len(), "{shape:?} {side:?}: not C1 at {a}");
                        if shape == Shape::Soft {
                            assert!(dn[2][0].dist(tt) < 1e-6 * tt.len().max(1.0), "{side:?}: soft not C2 at {a}: {:?} vs {tt:?}", dn[2][0]);
                        }
                        jump = jump.max(dn[2][0].dist(tt));
                    }
                    if shape == Shape::Linear {
                        assert!(jump > 1e-3, "{side:?}: linear is expected to change the curvature across the join");
                        for i in 0..=10 {
                            let a = i as f64 / 10.0;
                            for k in 1..=10 {
                                let x = c + (new_c - c) * k as f64 / 10.0;
                                let (u, v) = uv(side, x, a);
                                let (uc, vc) = uv(side, c, a);
                                let want = poly(uc, vc) + poly_d(uc, vc, cross.0, cross.1) * (x - c);
                                assert!(ext.eval(u, v).dist(want) < 1e-9, "{side:?}: the linear strip is not P + s T at ({u}, {v})");
                            }
                        }
                    }
                }
            }
        }
        // a face on part of its surface: linear starts at the face's edge, not at the surface's end
        let sheet = patch_sheet("Q", &s, Some(((0.2, 0.7), (0.1, 0.8)))).unwrap();
        let e = edge_near(&sheet, poly(0.7, 0.45));
        let out = extend(&sheet, &[e], Shape::Linear, &End::Distance(1.0), "F2", 1e-6).unwrap();
        let (_, ext) = only_face(&out);
        let t = poly_du(0.7, 0.45);
        let new_u = 0.7 + 1.0 / t.len();
        for k in 0..=10 {
            let x = 0.7 + (new_u - 0.7) * k as f64 / 10.0;
            let want = poly(0.7, 0.45) + t * (x - 0.7);
            assert!(ext.eval(x, 0.45).dist(want) < 1e-9, "u = {x}");
        }
        let hi = out.face_edges(only_face(&out).0).iter().flat_map(|&x| [out.edge(x).curve.eval(out.edge(x).t0), out.edge(x).curve.eval(out.edge(x).t1)]).map(|p| p.x).fold(f64::NEG_INFINITY, f64::max);
        assert!((hi - ext.eval(new_u, 0.1).x.max(ext.eval(new_u, 0.8).x)).abs() < 1e-7, "{hi}");
    }

    #[test]
    fn the_other_shapes_on_a_rational_cylinder() {
        let sheet = arc_sheet(1);
        let e = edge_near(&sheet, Vec3::new(0.0, 4.0, 5.0));
        // linear: the tangent plane y = 4 at the edge x = 0, the new edge at x = -2 (exact: the rows' end weight ratios
        // are equal, so the ruled rows are the 3D tangent segments)
        let out = extend(&sheet, &[e], Shape::Linear, &End::Distance(2.0), "F2", 1e-6).unwrap();
        let (f, ext) = only_face(&out);
        let ((_, u1), _) = ext.domain();
        for k in 0..=20 {
            let u = 1.0 + (u1 - 1.0) * k as f64 / 20.0;
            for v in [0.0, 0.3, 1.0] {
                let p = ext.eval(u, v);
                assert!((p.y - 4.0).abs() < 1e-9 && p.x < 1e-12 && (p.z - 10.0 * v).abs() < 1e-9, "{p:?}");
            }
        }
        let want = Vec3::new(-2.0, 4.0, 5.0);
        let got = out.face_edges(f).into_iter().map(|x| out.edge(x).curve.eval(0.5 * (out.edge(x).t0 + out.edge(x).t1))).map(|p| p.dist(want)).fold(f64::INFINITY, f64::min);
        assert!(got < 1e-7, "new edge {got} from where it should be");
        assert_eq!(issue_kinds(&out, 1e-6), Vec::<&str>::new());
        // reflective and soft: C1 / C2 against the old face's own one-sided derivatives, and the length
        let Surface::BSpline(old) = &sheet.face(sheet.face_ids().next().unwrap()).surface else { panic!() };
        for shape in [Shape::Reflective, Shape::Soft] {
            let out = extend(&sheet, &[e], shape, &End::Distance(2.0), "F2", 1e-6).unwrap_or_else(|x| panic!("{shape:?}: {x}"));
            let (_, ext) = only_face(&out);
            let ((_, u1), _) = ext.domain();
            assert!((simpson_across(&ext, Side::UHi, 1.0, u1, 0.5) - 2.0).abs() < 1e-7);
            let (o, i) = (one_sided(&ext, Side::UHi, 1.0, true), one_sided(old, Side::UHi, 1.0, false));
            for k in 0..=10 {
                let a = k as f64 / 10.0;
                let (dn, dold) = (o.derivs(a), i.derivs(a));
                assert!(dn[1][0].dist(dold[1][0]) < 1e-9 * dold[1][0].len(), "{shape:?} C1");
                if shape == Shape::Soft {
                    assert!(dn[2][0].dist(dold[2][0]) < 1e-7 * dold[2][0].len(), "soft C2");
                }
            }
            assert_eq!(issue_kinds(&out, 1e-6), Vec::<&str>::new());
        }
        // linear on a 350 degree sheet by 20 degrees' worth: the tangent strip passes 0.015 r outside the face's start,
        // clear: accepted, on the tangent line
        let s = arc_spans_r(4.0, &[f64::to_radians(87.5); 4], &|_| 0.0);
        let sheet = patch_sheet("C", &s, None).unwrap();
        let end = s.eval(4.0, 0.5);
        let d = 4.0 * 20f64.to_radians();
        let out = extend(&sheet, &[edge_near(&sheet, end)], Shape::Linear, &End::Distance(d), "F2", 1e-6).unwrap();
        let (_, ext) = only_face(&out);
        let ((_, u1), _) = ext.domain();
        let t = s.derivs(4.0, 0.5, 1)[1][0].normalize();
        assert!(ext.eval(u1, 0.5).dist(end + t * d) < 1e-7);
    }

    #[test]
    fn a_ruled_strip_that_runs_into_the_face_is_refused() {
        // a degree-1 J profile whose short leg leans toward the long leg: its straight continuation meets the long leg
        // (x = 1) at about 3.06 from the edge
        let cols = [Vec3::new(0.4, 0., 2.), Vec3::new(0., 0., 0.), Vec3::new(1., 0., 0.), Vec3::new(1., 0., 10.)];
        let mut ctrl = vec![];
        for c in cols {
            for y in [0.0, 10.0] {
                ctrl.push(Vec3::new(c.x, y, c.z));
            }
        }
        let s = BSplineSurface::new(1, 1, vec![0., 0., 1., 2., 3., 3.], vec![0., 0., 1., 1.], 4, 2, ctrl, None).unwrap();
        let sheet = patch_sheet("J", &s, None).unwrap();
        let e = edge_near(&sheet, Vec3::new(0.4, 5., 2.));
        for shape in [Shape::Linear, Shape::Reflective, Shape::Soft] {
            // within the first leg's length (2.04) every shape is the straight continuation
            assert!(extend(&sheet, &[e], shape, &End::Distance(2.0), "F2", 1e-6).is_ok(), "{shape:?} d = 2");
            for d in [4.0, 7.0] {
                let err = extend(&sheet, &[e], shape, &End::Distance(d), "F2", 1e-6).unwrap_err();
                if shape == Shape::Linear {
                    assert_eq!((err.code, err.detail.contains("curls back")), ("extendFolds", true), "{shape:?} d = {d}: {err}");
                }
            }
        }
    }

    #[test]
    fn a_shaped_sheet_closing_on_itself_never_lands_on_the_face() {
        // the F5 sheets (four equal spans covering `total` degrees, r 4, edges not joined) with the other shapes: every
        // accepted strip, sampled away from the edge, keeps more than the clearance from the true cylinder over the
        // face's angles; past 360 with coincident edges each is refused
        let mut accepted = 0;
        for shape in [Shape::Linear, Shape::Reflective, Shape::Soft] {
            for (total, extra) in [(350.0, 5.0), (350.0, 20.0), (355.0, 20.0), (358.0, 40.0), (359.0, 20.0), (359.5, 30.0), (360.0, 10.0), (360.0, 20.0)] {
                let s = arc_spans_r(4.0, &[f64::to_radians(total / 4.0); 4], &|_| 0.0);
                let sheet = patch_sheet("C", &s, None).unwrap();
                let got = extend(&sheet, &[edge_near(&sheet, s.eval(4.0, 0.5))], shape, &End::Distance(4.0 * f64::to_radians(extra)), "F2", 1e-6);
                let Ok(out) = got else {
                    continue;
                };
                assert!(total < 360.0, "{shape:?} {total}+{extra}: accepted with coincident edges");
                accepted += 1;
                let (_, ext) = only_face(&out);
                let ((_, u1), _) = ext.domain();
                for k in 2..=40 {
                    for j in 0..=10 {
                        let p = ext.eval(4.0 + (u1 - 4.0) * k as f64 / 40.0, j as f64 / 10.0);
                        let rho = ((p.x * p.x + p.y * p.y).sqrt() - 4.0).abs();
                        let th = p.y.atan2(p.x).to_degrees().rem_euclid(360.0);
                        assert!(!(rho < 0.9e-4 && th > 0.5 && th < total - 0.5), "{shape:?} {total}+{extra}: strip point {p:?} lies on the face");
                    }
                }
            }
        }
        assert!(accepted > 0);
    }

    /// A doubly curved net, degree p in u and q in v, over [0, 2] x [0, 1] with interior knots (review K9).
    fn wavy_patch(p: usize, q: usize) -> BSplineSurface {
        let (nu, nv) = (p + 3, q + 2);
        let kv = |n: usize, d: usize, len: f64| {
            let mut k = vec![0.0; d + 1];
            for i in 1..n - d {
                k.push(len * i as f64 / (n - d) as f64);
            }
            k.extend(vec![len; d + 1]);
            k
        };
        let mut ctrl = vec![];
        for i in 0..nu {
            for j in 0..nv {
                let (x, y) = (i as f64 / (nu - 1) as f64 * 6.0, j as f64 / (nv - 1) as f64 * 4.0);
                ctrl.push(Vec3::new(x, y, 0.6 * (1.3 * x).sin() * (0.9 * y + 0.4).cos() + 0.15 * (i * j % 3) as f64));
            }
        }
        BSplineSurface::new(p, q, kv(nu, p, 2.0), kv(nv, q, 1.0), nu, nv, ctrl, None).unwrap()
    }

    /// As [`wavy_patch`] with the inner knots given as fractions of each range (u over [0, 2], v over [0, 1]).
    fn wavy_knots(p: usize, q: usize, ku: &[f64], kv: &[f64]) -> BSplineSurface {
        let kvec = |d: usize, inner: &[f64], len: f64| {
            let mut k = vec![0.0; d + 1];
            k.extend(inner.iter().map(|x| x * len));
            k.extend(vec![len; d + 1]);
            k
        };
        let (nu, nv) = (p + 1 + ku.len(), q + 1 + kv.len());
        let mut ctrl = vec![];
        for i in 0..nu {
            for j in 0..nv {
                let (x, y) = (i as f64 / (nu - 1) as f64 * 6.0, j as f64 / (nv - 1) as f64 * 4.0);
                ctrl.push(Vec3::new(x, y, 0.6 * (1.3 * x).sin() * (0.9 * y + 0.4).cos() + 0.15 * (i * j % 3) as f64));
            }
        }
        BSplineSurface::new(p, q, kvec(p, ku, 2.0), kvec(q, kv, 1.0), nu, nv, ctrl, None).unwrap()
    }

    /// A profile sheet extruded along y in [0, 5]: degree `p` in u through the xz points `cols`, clamped uniform knots.
    fn profile_surf(cols: &[(f64, f64)], p: usize) -> BSplineSurface {
        let n = cols.len();
        let mut knots = vec![0.0; p + 1];
        for i in 1..n - p {
            knots.push(i as f64);
        }
        knots.extend(vec![(n - p) as f64; p + 1]);
        let mut ctrl = vec![];
        for &(x, z) in cols {
            for y in [0.0, 5.0] {
                ctrl.push(Vec3::new(x, y, z));
            }
        }
        BSplineSurface::new(p, 1, knots, vec![0., 0., 1., 1.], n, 2, ctrl, None).unwrap()
    }

    /// An accepted shaped extension, re-measured without the construction: the old surface unchanged on the face's
    /// rectangle, the length across the middle iso-line (Simpson on the surface's derivative) equal to `d`, and the join
    /// C1 (C2 for soft) by one-sided derivatives of both surfaces.
    fn remeasure(old: &BSplineSurface, out: &Body, side: Side, c: f64, rect: ((f64, f64), (f64, f64)), d: f64, shape: Shape, tag: &str) {
        let (_, ext) = only_face(out);
        let ((u0, u1), (v0, v1)) = rect;
        for i in 0..=16 {
            for j in 0..=16 {
                let (u, v) = (u0 + (u1 - u0) * i as f64 / 16.0, v0 + (v1 - v0) * j as f64 / 16.0);
                assert!(ext.eval(u, v).dist(old.eval(u, v)) < 1e-9, "{tag}: the old region moved");
            }
        }
        let ((eu0, eu1), (ev0, ev1)) = ext.domain();
        let new_c = match side {
            Side::ULo => eu0,
            Side::UHi => eu1,
            Side::VLo => ev0,
            Side::VHi => ev1,
        };
        let am = if side.across_u() { 0.5 * (v0 + v1) } else { 0.5 * (u0 + u1) };
        let len = simpson_across(&ext, side, c, new_c, am);
        assert!((len - d).abs() < 1e-7 * d.max(1.0), "{tag}: length across {len}, not {d}");
        let (o, i) = (one_sided(&ext, side, c, true), one_sided(old, side, c, false));
        let (a0, a1) = if side.across_u() { (v0, v1) } else { (u0, u1) };
        for k in 0..=8 {
            let a = a0 + (a1 - a0) * k as f64 / 8.0;
            let (dn, dold) = (o.derivs(a), i.derivs(a));
            assert!(dn[0][0].dist(dold[0][0]) < 1e-9 && dn[1][0].dist(dold[1][0]) < 1e-7 * dold[1][0].len(), "{tag}: not C1");
            if shape == Shape::Soft {
                assert!(dn[2][0].dist(dold[2][0]) < 1e-6 * dold[2][0].len().max(dold[1][0].len()), "{tag}: not C2");
            }
        }
    }

    #[test]
    fn the_mirrored_shapes_reach_the_distance_on_ordinary_faces() {
        // review WR1: the length of a mirrored shape jumped as the ask changed (the steps were planned per ask), so the
        // solve failed ("measures 2.77, not 3"). Now the steps are planned once for the bracket and that surface cut.
        for (p, q) in [(3usize, 3usize), (2, 3)] {
            let s = wavy_patch(p, q);
            let sheet = patch_sheet("W", &s, None).unwrap();
            for (side, c) in [(Side::UHi, 2.0), (Side::ULo, 0.0), (Side::VHi, 1.0), (Side::VLo, 0.0)] {
                let mid = if side.across_u() { s.eval(c, 0.5) } else { s.eval(1.0, c) };
                for shape in [Shape::Reflective, Shape::Soft] {
                    for d in [1.0, 3.0] {
                        let tag = format!("{p}x{q} {side:?} {shape:?} d {d}");
                        match extend(&sheet, &[edge_near(&sheet, mid)], shape, &End::Distance(d), "F2", 1e-6) {
                            Ok(out) => remeasure(&s, &out, side, c, ((0.0, 2.0), (0.0, 1.0)), d, shape, &tag),
                            Err(e) => assert!(!e.detail.contains("measures"), "{tag}: {e}"),
                        }
                    }
                }
            }
        }
        // accepted now: 3x3 UHi / ULo soft d 3 and a sub-range face reflective d 3 (VHi soft d 3 turns over with the
        // steps that pass the face's C2 knots: a refusal for a reason, asserted above not to be the solve)
        let s = wavy_patch(3, 3);
        let sheet = patch_sheet("W", &s, None).unwrap();
        for (side, c) in [(Side::UHi, 2.0), (Side::ULo, 0.0)] {
            let mid = if side.across_u() { s.eval(c, 0.5) } else { s.eval(1.0, c) };
            let out = extend(&sheet, &[edge_near(&sheet, mid)], Shape::Soft, &End::Distance(3.0), "F2", 1e-6).unwrap_or_else(|e| panic!("{side:?} soft d 3: {e}"));
            remeasure(&s, &out, side, c, ((0.0, 2.0), (0.0, 1.0)), 3.0, Shape::Soft, "soft d 3");
        }
        let cols = [(0.0, 0.0), (1.0, 0.6), (2.0, -0.2), (3.0, 0.5), (4.0, 0.1), (5.0, 0.9)];
        let s = profile_surf(&cols, 3);
        let sheet = patch_sheet("S", &s, Some(((0.3, 1.7), (0.2, 0.9)))).unwrap();
        let out = extend(&sheet, &[edge_near(&sheet, s.eval(1.7, 0.55))], Shape::Reflective, &End::Distance(3.0), "F2", 1e-6).unwrap();
        remeasure(&s, &out, Side::UHi, 1.7, ((0.3, 1.7), (0.2, 0.9)), 3.0, Shape::Reflective, "sub-range reflective d 3");
        // hooks and long asks: whatever the outcome, never a failed solve
        let hook = profile_surf(&[(0.0, 10.0), (0.0, 0.0), (3.0, 0.0), (3.0, 2.0), (2.0, 4.0)], 3);
        let hs = patch_sheet("J", &hook, None).unwrap();
        let flat = profile_surf(&[(0.0, 0.0), (1.0, 0.01), (2.0, -0.01), (3.0, 0.0)], 3);
        let fs = patch_sheet("F", &flat, None).unwrap();
        for (sheet, at, shape, d) in [(&hs, hook.eval(2.0, 0.5), Shape::Soft, 6.0), (&hs, hook.eval(2.0, 0.5), Shape::Soft, 8.0), (&hs, hook.eval(2.0, 0.5), Shape::Reflective, 12.0), (&fs, flat.eval(1.0, 0.5), Shape::Soft, 100.0), (&fs, flat.eval(1.0, 0.5), Shape::Reflective, 100.0)] {
            if let Err(e) = extend(sheet, &[edge_near(sheet, at)], shape, &End::Distance(d), "F2", 1e-6) {
                assert!(!e.detail.contains("measures"), "{shape:?} d {d}: {e}");
            }
        }
    }

    #[test]
    fn soft_on_a_short_end_span_answers_fast() {
        // review WR2: a knot just before the edge made soft step by that span hundreds of times (seconds, then a
        // garbage refusal). A simple knot (the surface C2 there) no longer limits the step; a double one (C1) does, and
        // an ask past the step budget is refused at once, naming the short span.
        let cols = [(0.0, 0.0), (1.0, 0.6), (2.0, -0.2), (3.0, 0.5), (4.0, 0.1)];
        let s0 = profile_surf(&cols, 3);
        for (gapk, mult) in [(1e-3, 1usize), (1e-6, 1), (1e-3, 2), (1e-6, 2)] {
            let s = s0.insert_knot_u(2.0 - gapk, mult);
            let sheet = patch_sheet("T", &s, None).unwrap();
            for d in [1.0, 10.0] {
                let t = std::time::Instant::now();
                let got = extend(&sheet, &[edge_near(&sheet, s.eval(2.0, 0.5))], Shape::Soft, &End::Distance(d), "F2", 1e-6);
                let secs = t.elapsed().as_secs_f64();
                assert!(secs < 2.0, "span {gapk} x{mult} d {d}: {secs} s");
                match got {
                    Ok(out) => remeasure(&s, &out, Side::UHi, 2.0, ((0.0, 2.0), (0.0, 1.0)), d, Shape::Soft, "short span"),
                    Err(e) => {
                        // never a failed measure. A double knot: soft steps by the short span, so an ask past the
                        // step budget is refused for that, and a shorter one whose steps run away for that
                        assert!(!e.detail.contains("measures"), "span {gapk} x{mult} d {d}: {e}");
                        if mult == 2 {
                            assert!(e.detail.contains("end span is too short") || e.detail.contains("breaks down") || e.detail.contains("did not settle"), "span {gapk} x{mult} d {d}: {e}");
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn short_strips_on_a_rational_patch_are_proved_not_to_turn() {
        // the turn proof's derivative bounds on a rational net are loose over a wide box; narrowed by the centred form
        // they prove these short strips (an early version refused them as unproved)
        let s0 = wavy_knots(2, 3, &[0.1, 0.85], &[0.2, 0.9]);
        let ws: Vec<f64> = (0..s0.nu).flat_map(|i| (0..s0.nv).map(move |j| 0.6 + 1.2 * (0.5 + 0.5 * ((i * 7 + j * 13) as f64 * 1.7).sin()))).collect();
        let s = BSplineSurface::new(s0.deg_u, s0.deg_v, s0.knots_u.clone(), s0.knots_v.clone(), s0.nu, s0.nv, s0.ctrl.clone(), Some(ws)).unwrap();
        let sheet = patch_sheet("R", &s, None).unwrap();
        let rect = ((0.0, 2.0), (0.0, 1.0));
        for (side, c, at) in [(Side::UHi, 2.0, s.eval(2.0, 0.5)), (Side::VLo, 0.0, s.eval(1.0, 0.0))] {
            for shape in [Shape::Linear, Shape::Reflective, Shape::Soft] {
                for d in [0.4, 1.0] {
                    let tag = format!("{side:?} {shape:?} d {d}");
                    let out = extend(&sheet, &[edge_near(&sheet, at)], shape, &End::Distance(d), "F2", 1e-6).unwrap_or_else(|e| panic!("{tag}: {e}"));
                    remeasure(&s, &out, side, c, rect, d, shape, &tag);
                }
            }
        }
    }

    #[test]
    fn soft_strips_the_two_length_measures_disagreed_on_answer_for_their_reason() {
        // review of the length solve: on these faces the solve's Gauss rule (32 pieces a span) and the chord re-measure
        // were each off by 1e-6 or more, so they disagreed and the result was refused as "measures". The solve now
        // settles its rule on the bracket and the re-measure doubles its chords until it settles, so the length agrees
        // and the strip is judged by the later checks: these turn over. Accepted, a strip is re-measured.
        let nu = wavy_knots(3, 3, &[0.07, 0.15, 0.81, 0.93], &[0.12, 0.2, 0.95]);
        let w1 = wavy_knots(1, 3, &[0.3, 0.6], &[0.5]);
        let full = ((0.0, 2.0), (0.0, 1.0));
        let sub = ((0.25, 1.7), (0.1, 0.85));
        for (s, rect, side, c, d) in [(&nu, full, Side::VHi, 1.0, 2.2), (&nu, full, Side::VHi, 1.0, 3.0), (&w1, sub, Side::VLo, 0.1, 7.0), (&nu, full, Side::VLo, 0.0, 25.0)] {
            let sheet = patch_sheet("M", s, if rect == full { None } else { Some(rect) }).unwrap();
            let um = 0.5 * (rect.0 .0 + rect.0 .1);
            let tag = format!("{side:?} soft d {d}");
            match extend(&sheet, &[edge_near(&sheet, s.eval(um, c))], Shape::Soft, &End::Distance(d), "F2", 1e-6) {
                Ok(out) => remeasure(s, &out, side, c, rect, d, Shape::Soft, &tag),
                Err(e) => assert!(!e.detail.contains("measures") && e.detail.contains("turns"), "{tag}: {e}"),
            }
        }
    }

    #[test]
    fn a_strip_turning_just_past_a_right_angle_between_samples_is_refused() {
        // review FA1: the turn check sampled 16 points across, and these reflective strips turn by 92 to 93 degrees
        // between two of them. Each must be refused for a turn (or, if accepted, a dense check finds no turn).
        let near_cusp = |p: usize, eps: f64| {
            let mut cols = vec![(0.0, 0.0), (1.0, 0.5), (2.0, 0.2), (2.0, 0.2), (3.0, 0.8), (4.0, 0.3), (5.0, 0.6)];
            cols[3] = (2.0 + eps, 0.2 + eps);
            profile_surf(&cols, p)
        };
        let mut cases = vec![(wavy_knots(2, 4, &[0.33, 0.67], &[0.5]), Side::UHi, 2.0, "wavy 2x4", 25.0)];
        for eps in [1e-4, 1e-3, 1e-2] {
            cases.push((near_cusp(3, eps), Side::UHi, 4.0, "near cusp 3", 30.0));
        }
        cases.push((near_cusp(2, 0.1), Side::ULo, 0.0, "near cusp 2", 30.0));
        for (s, side, c, tag, d) in cases {
            let sheet = patch_sheet("T", &s, None).unwrap();
            match extend(&sheet, &[edge_near(&sheet, s.eval(c, 0.5))], Shape::Reflective, &End::Distance(d), "F2", 1e-6) {
                Err(e) => assert!(e.detail.contains("turns") || e.detail.contains("proved not to turn"), "{tag}: {e}"),
                Ok(out) => {
                    let (_, ext) = only_face(&out);
                    let ((u0, u1), _) = ext.domain();
                    let far = if side == Side::UHi { u1 } else { u0 };
                    let mut worst = f64::INFINITY;
                    for i in 0..=32 {
                        let a = i as f64 / 32.0;
                        let (_, t0, l0) = frame(&ext, side, c, 0.0, a);
                        for k in 1..=2000 {
                            let (_, tk, lk) = frame(&ext, side, c, (far - c).abs() * k as f64 / 2000.0, a);
                            worst = worst.min(tk.cross(lk).dot(t0.cross(l0))).min(tk.dot(t0));
                        }
                    }
                    assert!(worst > 0.0, "{tag}: accepted, but turns past 90 degrees (dot {worst:e})");
                }
            }
        }
    }

    #[test]
    fn a_face_too_sharp_at_its_edge_to_prove_is_refused_for_that() {
        // review WR3: a conic row with middle weight 1e-4 (nearly its chord, turning to the leg in a tiny hook at the
        // end): the clearance cannot be proved at the edge itself, or (with the weighted hulls, which now prove the
        // clearance there) the turn cannot. Refused for one of those, never "curls back" and never accepted.
        let mut ctrl = vec![];
        let mut ws = vec![];
        for (i, (x, z)) in [(0.0, 0.0), (2.0, 2.0), (4.0, 0.0)].iter().enumerate() {
            for (j, y) in [0.0, 5.0].iter().enumerate() {
                ctrl.push(Vec3::new(*x, *y, *z));
                ws.push(if i == 1 { [1e-4, 1.0][j] } else { 1.0 });
            }
        }
        let s = BSplineSurface::new(2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.], 3, 2, ctrl, Some(ws)).unwrap();
        let sheet = patch_sheet("R", &s, None).unwrap();
        for shape in [Shape::Linear, Shape::Reflective] {
            let err = extend(&sheet, &[edge_near(&sheet, s.eval(1.0, 0.5))], shape, &End::Distance(0.5), "F2", 1e-6).unwrap_err();
            let said = err.detail.contains("bends so sharply") || err.detail.contains("proved not to turn");
            assert_eq!((err.code, said), ("extendFolds", true), "{shape:?}: {err}");
        }
    }
}
