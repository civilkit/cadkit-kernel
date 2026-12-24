//! Certified distances on B-spline surfaces (proved by interval bounds on control nets, not sampled).
//!
//! Two questions, each answered with a proof or not at all:
//!
//! - [`deviation_bound`]: how far apart two B-spline surfaces of the same degrees are AT THE SAME PARAMETERS over a
//!   parameter box (an upper bound). The box is cut at the knots of both surfaces; on each cell both are single
//!   rational Bezier patches of the same degrees, and with `A = W (S - c)` (homogeneous, about a common point `c`)
//!   `S_a - S_b = ((A_a - A_b) - (W_a - W_b) (S_b - c)) / W_a`. The patch of the differences of two Bezier nets of one
//!   degree lies in the convex hull of the differences of their control points (Farouki and Rajan 1987; Piegl and
//!   Tiller, The NURBS Book, 2nd ed., section 5.6), and `S_b` in the hull of its projected control points (positive
//!   weights), so the interval evaluation of the formula over those hulls bounds the deviation at every parameter of
//!   the cell. The idea of bounding a deviation by control-point differences on common Bezier pieces is that of
//!   solidcore's `nurbs/srf_deviation.rs` (Apache-2.0; see THIRD_PARTY.md), rewritten here with this kernel's
//!   interval type, for rational surfaces too; no source copied.
//!
//! - [`self_clearance`]: whether a part of a B-spline surface (a parameter box) stays clear of the rest of it (other
//!   boxes), by more than a gap, except where the two are neighbours on the surface. Proved by recursive subdivision
//!   of box pairs. A pair is settled when either
//!   1. **apart**: along one of a few directions (the axes, the line between the pieces' middles, their normals) the
//!      intervals of the control points' projections (an enclosure of each piece: rational convex hull property,
//!      every weight positive) are more than `gap` apart. Then every point of one piece is more than `gap` from every
//!      point of the other; or
//!   2. **one graph**: on the smallest parameter rectangle `Q` holding both, the interval hulls of `S_u` and `S_v`
//!      satisfy `(S_u x S_v) . n0 > 0` for one fixed `n0` (the cross product of their middles). By the mean value
//!      theorem `S(x) - S(y) = [a b] (x - y)` with `a`, `b` in those hulls (they are convex), so the projection of the
//!      surface onto the plane normal to `n0` is one-to-one over `Q`: the surface over `Q` is a graph over that plane.
//!      It cannot meet or overlap itself there, and two of its points are near each other in space only when they are
//!      near each other in the parameters: they are neighbours on the surface.
//!
//!   On a closed surface (its two end rows in a direction within a seam tolerance of each other, with equal weights)
//!   rule 2 is also tried on the rectangle unrolled across the seam (the two pieces glued there), so the two sides of
//!   the seam are neighbours (see `is_graph_across_seams`). The derivative hulls of rule 2 are first taken as hulls of
//!   `W S_u` and `W S_v` (`W` the weight function): positive multiples of the derivatives, which serve the argument as
//!   well (see `graph_over`).
//!
//!   An unsettled pair is split (the piece of larger extent, across its longer direction). A pair that can be split no
//!   further (both pieces smaller than `gap / 4`, or 40 halvings deep) is searched for a witness: two points, one in
//!   each piece, found by alternating projections. A witness nearer than `gap` refutes clearance ([`Clearance::Near`]).
//!   Without one the pair stays open and the search goes on (a witness may turn up in another pair); any open pair,
//!   64 of them, or the pair budget used up, leaves it unproved ([`Clearance::Unproved`]). Every bound is computed with
//!   the outward-rounded intervals of [`super::certified`]. Exact only for B-spline surfaces with positive weights;
//!   anything else is [`Clearance::Unproved`].

use super::certified::{bspline_ideriv, bspline_idir_from, hhull, pieces, proj_hull, restrict2, v3, vadd, vcross, vdiv, vdot, vmul, vsub, Iv, H4, V3};
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::Vec3;

/// A parameter rectangle `(u0, u1) x (v0, v1)`.
pub type PBox = ((f64, f64), (f64, f64));

/// The local homogeneous net `(w (P - c), w)` of the piece in spans `(ku, kv)`.
fn local_net(s: &BSplineSurface, ku: usize, kv: usize, c: Vec3) -> Vec<Vec<H4>> {
    (0..=s.deg_u)
        .map(|i| {
            (0..=s.deg_v)
                .map(|j| {
                    let (gi, gj) = (ku - s.deg_u + i, kv - s.deg_v + j);
                    let (p, w) = (s.cp(gi, gj), s.weight(gi, gj));
                    let wi = Iv::pt(w);
                    [Iv::pt(p.x).sub(Iv::pt(c.x)).mul(wi), Iv::pt(p.y).sub(Iv::pt(c.y)).mul(wi), Iv::pt(p.z).sub(Iv::pt(c.z)).mul(wi), wi]
                })
                .collect()
        })
        .collect()
}

/// The magnitude of an interval vector, rounded up.
fn vmag(a: V3) -> f64 {
    let sq = a.iter().map(|x| Iv::pt(x.mag()).mul(Iv::pt(x.mag()))).fold(Iv::ZERO, |s, x| s.add(x));
    sq.sqrt().map_or(f64::INFINITY, |r| r.hi)
}

/// The cut points of `[a, b]` at the knots of both knot vectors inside it.
fn cuts(a: f64, b: f64, k1: &[f64], k2: &[f64]) -> Vec<f64> {
    let mut x: Vec<f64> = k1.iter().chain(k2).copied().filter(|&k| k > a && k < b).collect();
    x.push(a);
    x.push(b);
    x.sort_by(f64::total_cmp);
    x.dedup();
    x
}

/// A certified upper bound of `|a(u, v) - b(u, v)|` over the box (see the module doc). `None` when it cannot be
/// bounded this way: different degrees, a weight not positive, the box outside either domain.
pub fn deviation_bound(a: &BSplineSurface, b: &BSplineSurface, (u, v): PBox) -> Option<f64> {
    if a.deg_u != b.deg_u || a.deg_v != b.deg_v || !(u.0 < u.1 && v.0 < v.1) {
        return None;
    }
    let (cu, cv) = (cuts(u.0, u.1, &a.knots_u, &b.knots_u), cuts(v.0, v.1, &a.knots_v, &b.knots_v));
    let mut worst = 0.0f64;
    for wu in cu.windows(2) {
        for wv in cv.windows(2) {
            let (iu, iv) = (Iv::new(wu[0], wu[1]), Iv::new(wv[0], wv[1]));
            let one = |s: &BSplineSurface| -> Option<(Iv, usize, Iv, usize)> {
                let (pu, ou) = pieces(&s.knots_u, s.deg_u, s.nu - 1, iu)?;
                let (pv, ov) = pieces(&s.knots_v, s.deg_v, s.nv - 1, iv)?;
                (pu.len() == 1 && pv.len() == 1 && !ou && !ov).then(|| (pu[0].0, pu[0].1, pv[0].0, pv[0].1))
            };
            let (ua, kua, va, kva) = one(a)?;
            let (ub, kub, vb, kvb) = one(b)?;
            let c = a.cp(kua, kva);
            let na = restrict2(&local_net(a, kua, kva, c), a.deg_u, kua, &a.knots_u, ua, a.deg_v, kva, &a.knots_v, va)?;
            let nb = restrict2(&local_net(b, kub, kvb, c), b.deg_u, kub, &b.knots_u, ub, b.deg_v, kvb, &b.knots_v, vb)?;
            if na.len() != nb.len() {
                return None;
            }
            let diff: Vec<H4> = na.iter().zip(&nb).map(|(p, q)| std::array::from_fn(|k| p[k].sub(q[k]))).collect();
            let (da, dw) = hhull(&diff);
            let (_, wa) = hhull(&na);
            if !(wa.lo > 0.0) {
                return None;
            }
            let sb = proj_hull(&nb)?;
            let dev = vdiv(vsub(da, vmul(sb, dw)), wa)?;
            worst = worst.max(vmag(dev));
        }
    }
    Some(worst)
}

/// The outcome of [`self_clearance`].
#[derive(Clone, Debug, PartialEq)]
pub enum Clearance {
    /// Proved: every point of the part is more than the gap from every point of the rest, except points that are
    /// neighbours on the surface (inside one rectangle over which the surface is a graph). `pairs` box pairs settled it.
    Clear { pairs: usize },
    /// Refuted: the point at `part` is `dist` (not above the gap) from the point at `rest`, and no rectangle holding
    /// both pieces could be shown to be one graph.
    Near { part: (f64, f64), rest: (f64, f64), dist: f64 },
    /// Neither proved nor refuted within the limits.
    Unproved { pairs: usize },
}

/// A piece of the surface: its box, the enclosures of its control points (rational convex hull) when it has them,
/// their axis-aligned bounds and the depth of halving.
struct Piece {
    bx: PBox,
    pts: Option<Vec<V3>>,
    lo: Vec3,
    hi: Vec3,
    depth: u32,
}

impl Piece {
    fn new(s: &BSplineSurface, bx: PBox, depth: u32) -> Piece {
        let pts = box_points(s, bx);
        let (mut lo, mut hi) = (Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY), Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY));
        if let Some(p) = &pts {
            for q in p {
                lo = lo.min(Vec3::new(q[0].lo, q[1].lo, q[2].lo));
                hi = hi.max(Vec3::new(q[0].hi, q[1].hi, q[2].hi));
            }
        }
        Piece { bx, pts, lo, hi, depth }
    }
    /// The diagonal of its bounds (infinite without an enclosure).
    fn size(&self) -> f64 {
        if self.pts.is_some() {
            (self.hi - self.lo).len()
        } else {
            f64::INFINITY
        }
    }
    fn mid_uv(&self) -> (f64, f64) {
        (0.5 * (self.bx.0 .0 + self.bx.0 .1), 0.5 * (self.bx.1 .0 + self.bx.1 .1))
    }
}

/// Enclosures of the projected control points of `s` over the box (the patch lies in their convex hull): the box cut
/// at the knots, each cell's Bezier net. `None` past the domain, with a weight not positive, or too many cells.
fn box_points(s: &BSplineSurface, (u, v): PBox) -> Option<Vec<V3>> {
    let (pcu, ou) = pieces(&s.knots_u, s.deg_u, s.nu - 1, Iv::new(u.0, u.1))?;
    let (pcv, ov) = pieces(&s.knots_v, s.deg_v, s.nv - 1, Iv::new(v.0, v.1))?;
    if ou || ov || pcu.len() * pcv.len() > 64 {
        return None;
    }
    let c = s.cp(pcu[0].1, pcv[0].1);
    let mut out = vec![];
    for &(ui, ku) in &pcu {
        for &(vi, kv) in &pcv {
            let net = restrict2(&local_net(s, ku, kv, c), s.deg_u, ku, &s.knots_u, ui, s.deg_v, kv, &s.knots_v, vi)?;
            for p in net {
                if !(p[3].lo > 0.0) {
                    return None;
                }
                out.push(vadd(vdiv([p[0], p[1], p[2]], p[3])?, v3(c)));
            }
        }
    }
    Some(out)
}

/// `(a x b) . n0 > 0` for every `a` in `du` and `b` in `dv`, with `n0` the cross product of their middles.
fn one_plane(du: V3, dv: V3) -> bool {
    let mid = |a: V3| Vec3::new(a[0].mid(), a[1].mid(), a[2].mid());
    let n0 = mid(du).cross(mid(dv));
    if !(n0.len() > 0.0 && n0.len().is_finite()) {
        return false;
    }
    vdot(vcross(du, dv), v3(n0)).lo > 0.0
}

/// Rule 2 over the union of the parameter boxes `boxes` (one box, or the pieces of a rectangle glued across seams):
/// the derivative hulls over all of them pass [`one_plane`]. First with the hulls of `W S_u` and `W S_v`
/// (`bspline_idir_from`, `W` the positive weight function): the average of `S_u` along a segment is
/// `integral (1 / W) (W S_u)`, a positive multiple `M h_u` of a point `h_u` of that (convex) hull, and the same `M`
/// times `h_v` for `S_v`, so `S(x) - S(y) = M [h_u h_v] (x - y)` and the argument of the module doc holds unchanged.
/// On a rational net those hulls are free of the division by the weight hull; on a polynomial net they are the
/// derivative hulls themselves, so only a rational net tries the quotient-rule hulls (`bspline_ideriv`) as well.
fn graph_over(s: &BSplineSurface, boxes: &[PBox]) -> bool {
    let hulls = |f: &dyn Fn(Iv, Iv) -> Option<(V3, V3)>| -> Option<(V3, V3)> {
        let mut h: Option<(V3, V3)> = None;
        for &(u, v) in boxes {
            let (du, dv) = f(Iv::new(u.0, u.1), Iv::new(v.0, v.1))?;
            h = Some(match h {
                None => (du, dv),
                Some((hu, hv)) => (std::array::from_fn(|k| hu[k].hull(du[k])), std::array::from_fn(|k| hv[k].hull(dv[k]))),
            });
        }
        h
    };
    let dir = |u: Iv, v: Iv| bspline_idir_from(s, u, v, Some(s.eval(u.mid(), v.mid())));
    let d = hulls(&dir);
    if d.is_some_and(|(du, dv)| one_plane(du, dv)) {
        return true;
    }
    // (a polynomial net with no direction hull, a box past the domain, still tries the quotient-rule hulls)
    if s.weights.is_none() && d.is_some() {
        return false;
    }
    let quot = |u: Iv, v: Iv| bspline_ideriv(s, u, v, false).map(|(d, _)| (d.du, d.dv));
    hulls(&quot).is_some_and(|(du, dv)| one_plane(du, dv))
}

/// The surface over the box is a graph over one plane (rule 2 of the module doc).
fn is_graph(s: &BSplineSurface, bx: PBox) -> bool {
    graph_over(s, &[bx])
}

/// The parameter range `(d0, d1)` of a closed direction of `s` (`along_u`: the u direction): the knots are clamped at
/// both ends, so the iso-curves at `d0` and `d1` are the B-spline curves of the first and last control rows, and those
/// rows have equal weights and points within `seam` of each other. Then the two iso-curves have the same rational
/// basis and differ by `sum R_j (P_0j - P_nj)`, at most the largest point difference (rounded up), so the surface's
/// seam gap is at most `seam` everywhere along it. `None` when not closed in that sense.
fn closed_range(s: &BSplineSurface, along_u: bool, seam: f64) -> Option<(f64, f64)> {
    let (k, p, n, m) = if along_u { (&s.knots_u, s.deg_u, s.nu, s.nv) } else { (&s.knots_v, s.deg_v, s.nv, s.nu) };
    if !(seam >= 0.0) || n < 2 || k.len() != n + p + 1 || k[..=p].iter().any(|&x| x != k[0]) || k[n..].iter().any(|&x| x != k[n]) || !(k[0] < k[n]) {
        return None;
    }
    let at = |i: usize, j: usize| if along_u { (s.cp(i, j), s.weight(i, j)) } else { (s.cp(j, i), s.weight(j, i)) };
    for j in 0..m {
        let ((a, wa), (b, wb)) = (at(0, j), at(n - 1, j));
        if wa != wb || !(vmag(vsub(v3(a), v3(b))) <= seam) {
            return None;
        }
    }
    Some((k[0], k[n]))
}

/// The closed directions of a surface (see [`closed_range`]): u, then v.
type Seams = [Option<(f64, f64)>; 2];

/// The ways to cover two parameter intervals by one interval of the unrolled parameter: their plain union, and for a
/// closed direction `(d0, d1)` with the two apart, the union the other way round, across the seam: from the higher
/// one up to `d1`, then on from `d0` to the end of the lower one (two pieces of the domain glued at the seam), when it
/// is the shorter of the two.
fn covers(i: (f64, f64), j: (f64, f64), closed: Option<(f64, f64)>) -> Vec<Vec<(f64, f64)>> {
    let plain = (i.0.min(j.0), i.1.max(j.1));
    let mut out = vec![vec![plain]];
    if let Some((d0, d1)) = closed {
        let (lo, hi) = if i.0 <= j.0 { (i, j) } else { (j, i) };
        if lo.1 <= hi.0 && (d1 - hi.0) + (lo.1 - d0) < plain.1 - plain.0 {
            out.push(vec![(hi.0, d1), (d0, lo.1)]);
        }
    }
    out
}

/// The surface over the two boxes, glued across a seam of a closed direction, is a graph over one plane (rule 2 of
/// the module doc, on the unrolled parameter): tried only with at least one direction taken across its seam. In the
/// unrolled parameter the cover is one rectangle `Q` (convex), and the surface over it is the surface over its pieces
/// of the domain, moved by whole periods. Along the segment between two points of `Q` the surface is continuous and
/// piecewise smooth except where the segment crosses a seam, where it jumps by at most the seam gap (`seam` each way,
/// see [`closed_range`]); the derivatives on the segment lie in the hulls over the pieces (the derivative in the
/// unrolled parameter is the surface's own). So `S(x) - S(y) = [a b] (x - y) + e` with `a`, `b` in those (convex)
/// hulls and `|e|` at most the seam gaps, and with `(a x b) . n0 > 0` over the hulls, two points of `Q` whose images
/// are within a distance `g` are within `(g + seam gaps) / s` in the parameter (`s` the least stretch of the
/// projection): neighbours on the surface across the seam, as on a rectangle of rule 2 (the seam gaps are the model
/// tolerance, far below the clearance).
fn is_graph_across_seams(s: &BSplineSurface, a: PBox, b: PBox, seams: &Seams) -> bool {
    if seams.iter().all(Option::is_none) {
        return false;
    }
    let (cu, cv) = (covers(a.0, b.0, seams[0]), covers(a.1, b.1, seams[1]));
    for us in &cu {
        for vs in &cv {
            // the plain union in both directions is rule 2 itself
            if us.len() == 1 && vs.len() == 1 {
                continue;
            }
            let boxes: Vec<PBox> = us.iter().flat_map(|&u| vs.iter().map(move |&v| (u, v))).collect();
            if graph_over(s, &boxes) {
                return true;
            }
        }
    }
    false
}

/// The two pieces are more than `gap` apart along one of a few directions (rule 1 of the module doc).
fn apart(s: &BSplineSurface, a: &Piece, b: &Piece, gap: f64) -> bool {
    let (Some(pa), Some(pb)) = (&a.pts, &b.pts) else { return false };
    // axis-aligned first (cheap)
    for k in 0..3 {
        let (al, ah, bl, bh) = (a.lo.get(k), a.hi.get(k), b.lo.get(k), b.hi.get(k));
        if Iv::pt(bl).sub(Iv::pt(ah)).lo > gap || Iv::pt(al).sub(Iv::pt(bh)).lo > gap {
            return true;
        }
    }
    let (ma, mb) = (a.mid_uv(), b.mid_uv());
    let mut dirs = vec![s.eval(mb.0, mb.1) - s.eval(ma.0, ma.1), s.normal(ma.0, ma.1), s.normal(mb.0, mb.1)];
    dirs.retain(|d| d.len() > 0.0 && d.len().is_finite());
    let range = |pts: &[V3], n: V3| -> Iv {
        let mut r: Option<Iv> = None;
        for p in pts {
            let x = vdot(*p, n);
            r = Some(r.map_or(x, |r| r.hull(x)));
        }
        r.unwrap_or(Iv::ZERO)
    };
    for d in dirs {
        let n = d.normalize();
        // |x - y| >= |n . (x - y)| / |n|: the length of the rounded unit vector bounded above
        let nlen = vmag(v3(n));
        let nv = v3(n);
        let (ra, rb) = (range(pa.as_slice(), nv), range(pb.as_slice(), nv));
        let sep = Iv::pt(rb.lo).sub(Iv::pt(ra.hi)).lo.max(Iv::pt(ra.lo).sub(Iv::pt(rb.hi)).lo);
        if sep > gap * nlen {
            return true;
        }
    }
    false
}

/// The smallest box holding both.
fn union(a: PBox, b: PBox) -> PBox {
    ((a.0 .0.min(b.0 .0), a.0 .1.max(b.0 .1)), (a.1 .0.min(b.1 .0), a.1 .1.max(b.1 .1)))
}

/// The two halves of `p`, across its longer direction in space (chords through its middle).
fn halves(s: &BSplineSurface, p: &Piece) -> (Piece, Piece) {
    let ((u0, u1), (v0, v1)) = p.bx;
    let (um, vm) = p.mid_uv();
    let ext_u = s.eval(u0, vm).dist(s.eval(um, vm)) + s.eval(um, vm).dist(s.eval(u1, vm));
    let ext_v = s.eval(um, v0).dist(s.eval(um, vm)) + s.eval(um, vm).dist(s.eval(um, v1));
    let (x, y) = if ext_u >= ext_v { (((u0, um), (v0, v1)), ((um, u1), (v0, v1))) } else { (((u0, u1), (v0, vm)), ((u0, u1), (vm, v1))) };
    (Piece::new(s, x, p.depth + 1), Piece::new(s, y, p.depth + 1))
}

/// The point of `s` over the box nearest `q`, by Gauss-Newton with the parameters clamped to the box.
fn foot(s: &BSplineSurface, (bu, bv): PBox, (mut u, mut v): (f64, f64), q: Vec3) -> (f64, f64) {
    for _ in 0..40 {
        let d = s.derivs(u, v, 1);
        let r = d[0][0] - q;
        let (su, sv) = (d[1][0], d[0][1]);
        let (a, b, c) = (su.dot(su), su.dot(sv), sv.dot(sv));
        let (g0, g1) = (su.dot(r), sv.dot(r));
        let det = a * c - b * b;
        if !(det.abs() > 1e-14 * (a * c).max(1e-300)) {
            break;
        }
        let (du, dv) = ((-c * g0 + b * g1) / det, (b * g0 - a * g1) / det);
        let (nu, nv) = ((u + du).clamp(bu.0, bu.1), (v + dv).clamp(bv.0, bv.1));
        if (nu - u).abs() + (nv - v).abs() <= 1e-15 {
            break;
        }
        (u, v) = (nu, nv);
    }
    (u, v)
}

/// The largest number of box pairs [`self_clearance`] looks at before it gives up.
pub const CLEARANCE_BUDGET: usize = 200_000;
/// The deepest a piece is halved.
const MAX_DEPTH: u32 = 40;
/// How many unsettled pairs without a witness [`self_clearance`] passes over looking for one before it gives up.
const MAX_OPEN: usize = 64;

/// Whether the part of `s` over `part` stays more than `gap` from `s` over each box of `rest` and from itself, except
/// at neighbouring points (see the module doc). The boxes must lie in the surface's domain; `rest` should not overlap
/// `part` (touching is fine). `seam`: a direction whose two end iso-curves are within it of each other (see
/// [`closed_range`]) and that the part and every box of the rest span whole is closed, and points on either side of
/// its seam are neighbours when the surface glued across the seam is one graph there (0: only a seam whose two sides
/// are the same points).
pub fn self_clearance(s: &BSplineSurface, part: PBox, rest: &[PBox], gap: f64, budget: usize, seam: f64) -> Clearance {
    if s.weights.as_ref().is_some_and(|w| w.iter().any(|&w| !(w > 0.0))) || !(gap > 0.0) {
        return Clearance::Unproved { pairs: 0 };
    }
    // a closed direction is glued only where the part and every box of the rest span its whole range: then the
    // cover across the seam lies in them, and the two sides of the seam are neighbours on the face itself (a face
    // short of the whole turn, slit or trimmed, keeps its two sides apart as before)
    let whole = |r: Option<(f64, f64)>, k: usize| {
        r.filter(|&(d0, d1)| {
            let spans = |b: &PBox| {
                let x = if k == 0 { b.0 } else { b.1 };
                x.0 <= d0 && x.1 >= d1
            };
            spans(&part) && rest.iter().all(spans)
        })
    };
    let seams: Seams = [whole(closed_range(s, true, seam), 0), whole(closed_range(s, false, seam), 1)];
    // (part piece, other piece, the same piece twice)
    let mut stack: Vec<(std::rc::Rc<Piece>, std::rc::Rc<Piece>, bool)> = vec![];
    let p0 = std::rc::Rc::new(Piece::new(s, part, 0));
    stack.push((p0.clone(), p0.clone(), true));
    for &r in rest {
        stack.push((p0.clone(), std::rc::Rc::new(Piece::new(s, r, 0)), false));
    }
    let leaf = 0.25 * gap;
    let splittable = |p: &Piece| p.depth < MAX_DEPTH && p.size() > leaf;
    let mut pairs = 0;
    // pairs left unsettled without a witness (each makes the answer Unproved unless a witness turns up)
    let mut open = 0;
    while let Some((a, b, same)) = stack.pop() {
        pairs += 1;
        if pairs > budget {
            return Clearance::Unproved { pairs };
        }
        if !same && apart(s, &a, &b, gap) {
            continue;
        }
        if is_graph(s, union(a.bx, b.bx)) || (!same && is_graph_across_seams(s, a.bx, b.bx, &seams)) {
            continue;
        }
        if same {
            if !splittable(&a) {
                open += 1;
                if open >= MAX_OPEN {
                    return Clearance::Unproved { pairs };
                }
                continue;
            }
            let (x, y) = halves(s, &a);
            let (x, y) = (std::rc::Rc::new(x), std::rc::Rc::new(y));
            stack.push((x.clone(), y.clone(), false));
            stack.push((y.clone(), y, true));
            stack.push((x.clone(), x, true));
            continue;
        }
        let (sa, sb) = (splittable(&a), splittable(&b));
        if sa && (!sb || a.size() >= b.size()) {
            let (x, y) = halves(s, &a);
            stack.push((std::rc::Rc::new(y), b.clone(), false));
            stack.push((std::rc::Rc::new(x), b, false));
        } else if sb {
            let (x, y) = halves(s, &b);
            stack.push((a.clone(), std::rc::Rc::new(y), false));
            stack.push((a, std::rc::Rc::new(x), false));
        } else {
            // a pair that cannot be split: look for a witness by alternating projections from the middles
            let (mut x, mut y) = (a.mid_uv(), b.mid_uv());
            for _ in 0..20 {
                y = foot(s, b.bx, y, s.eval(x.0, x.1));
                x = foot(s, a.bx, x, s.eval(y.0, y.1));
            }
            let dist = s.eval(x.0, x.1).dist(s.eval(y.0, y.1));
            if dist <= gap {
                return Clearance::Near { part: x, rest: y, dist };
            }
            // no witness here: the answer can no longer be Clear, but a witness may still be found elsewhere
            open += 1;
            if open >= MAX_OPEN {
                return Clearance::Unproved { pairs };
            }
        }
    }
    if open > 0 {
        return Clearance::Unproved { pairs };
    }
    Clearance::Clear { pairs }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A cylinder of radius `r` (axis z, height 10) in `n` rational quadratic spans of `th` radians from angle 0.
    fn arc(r: f64, n: usize, th: f64) -> BSplineSurface {
        let mut pts = vec![(0.0f64, 1.0f64)];
        let mut a = 0.0;
        for _ in 0..n {
            pts.push((a + 0.5 * th, (0.5 * th).cos()));
            a += th;
            pts.push((a, 1.0));
        }
        let mut knots = vec![0.0; 3];
        for k in 1..n {
            knots.extend([k as f64, k as f64]);
        }
        knots.extend([n as f64; 3]);
        let (mut ctrl, mut ws) = (vec![], vec![]);
        for &(ang, w) in &pts {
            for z in [0.0, 10.0] {
                ctrl.push(Vec3::new(r / w * ang.cos(), r / w * ang.sin(), z));
                ws.push(w);
            }
        }
        BSplineSurface::new(2, 1, knots, vec![0., 0., 1., 1.], pts.len(), 2, ctrl, Some(ws)).unwrap()
    }

    #[test]
    fn the_deviation_of_a_surface_from_itself_refined_is_rounding_only_and_a_moved_one_is_bounded() {
        let s = arc(4.0, 4, 80f64.to_radians());
        let t = s.insert_knot_u(1.3, 1).insert_knot_u(2.7, 2).insert_knot_v(0.4, 1);
        let dev = deviation_bound(&s, &t, ((0.2, 3.9), (0.0, 1.0))).unwrap();
        assert!(dev < 1e-12, "{dev}");
        // one control point moved by 0.01 (its weight kept): the bound holds the true deviation and is not far above it
        let mut m = t.clone();
        m.ctrl[7] = m.ctrl[7] + Vec3::new(0.0, 0.0, 0.01);
        let dev = deviation_bound(&s, &m, ((0.0, 4.0), (0.0, 1.0))).unwrap();
        let mut seen = 0.0f64;
        for i in 0..=400 {
            for j in 0..=20 {
                let (u, v) = (4.0 * i as f64 / 400.0, j as f64 / 20.0);
                seen = seen.max(s.eval(u, v).dist(m.eval(u, v)));
            }
        }
        assert!(seen > 1e-3 && dev >= seen && dev <= 0.0135, "seen {seen}, bound {dev}");
        // different degrees: no bound
        let lin = BSplineSurface::bilinear(Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::new(1., 1., 0.));
        assert!(deviation_bound(&s, &lin, ((0.0, 1.0), (0.0, 1.0))).is_none());
    }

    #[test]
    fn a_cylinder_part_past_its_start_is_near_and_one_short_of_it_is_clear() {
        // 380 degrees in four spans: the last 20 degrees lie on the first 20
        let s = arc(4.0, 4, 95f64.to_radians());
        let past = 20.0 / 95.0;
        let part = ((4.0 - past, 4.0), (0.0, 1.0));
        let rest = [((0.0, 4.0 - past), (0.0, 1.0))];
        match self_clearance(&s, part, &rest, 1e-4, CLEARANCE_BUDGET, 0.0) {
            Clearance::Near { dist, .. } => assert!(dist <= 1e-4),
            c => panic!("{c:?}"),
        }
        // the last 5 degrees of 355 are clear of the first (a gap of 5 degrees, 0.35)
        let s = arc(4.0, 4, 88.75f64.to_radians());
        let part = ((4.0 - 5.0 / 88.75, 4.0), (0.0, 1.0));
        let rest = [((0.0, 4.0 - 5.0 / 88.75), (0.0, 1.0))];
        assert!(matches!(self_clearance(&s, part, &rest, 1e-4, CLEARANCE_BUDGET, 0.0), Clearance::Clear { .. }));
        // but not by more than the gap 0.5 (the 0.35 gap is smaller): never proved clear
        assert!(!matches!(self_clearance(&s, part, &rest, 0.5, CLEARANCE_BUDGET, 0.0), Clearance::Clear { .. }));
    }

    #[test]
    fn a_closed_tube_is_clear_of_itself_across_its_seam_and_a_second_turn_is_not() {
        // 360 degrees in four spans: the two seam rows agree to rounding (about 1e-15)
        let s = arc(4.0, 4, 90f64.to_radians());
        let (top, rest) = (((0.0, 4.0), (0.6, 1.0)), [((0.0, 4.0), (0.0, 0.6))]);
        assert!(closed_range(&s, true, 1e-6).is_some() && closed_range(&s, false, 1e-6).is_none());
        // without a seam tolerance the two sides of the seam are not known to be neighbours: not proved
        assert!(!matches!(self_clearance(&s, top, &rest, 1e-4, CLEARANCE_BUDGET, 0.0), Clearance::Clear { .. }));
        // with it, proved across the seam
        match self_clearance(&s, top, &rest, 1e-4, CLEARANCE_BUDGET, 1e-6) {
            Clearance::Clear { .. } => {}
            c => panic!("{c:?}"),
        }
        // 720 degrees in eight spans: closed too, but its second turn lies on its first
        let s2 = arc(4.0, 8, 90f64.to_radians());
        assert!(closed_range(&s2, true, 1e-6).is_some());
        match self_clearance(&s2, ((4.0, 8.0), (0.0, 1.0)), &[((0.0, 4.0), (0.0, 1.0))], 1e-4, CLEARANCE_BUDGET, 1e-6) {
            Clearance::Near { dist, .. } => assert!(dist <= 1e-4),
            c => panic!("{c:?}"),
        }
        // the seam opened by 1e-5 (above the seam tolerance): not glued, not proved
        let mut open = s.clone();
        for j in 0..open.nv {
            let k = (open.nu - 1) * open.nv + j;
            open.ctrl[k] = open.ctrl[k] + Vec3::new(1e-5, 0.0, 0.0);
        }
        assert!(closed_range(&open, true, 1e-6).is_none());
        assert!(!matches!(self_clearance(&open, top, &rest, 1e-4, CLEARANCE_BUDGET, 1e-6), Clearance::Clear { .. }));
        // a slit: the face stops short of the whole turn by less than the gap (6e-6 of a span: 9.4e-6 rad,
        // r 4: 3.8e-5). Not glued through the slit, so its two sides are not neighbours: never Clear
        let end = 4.0 - 6e-6;
        let (top, rest) = (((0.0, end), (0.6, 1.0)), [((0.0, end), (0.0, 0.6))]);
        assert!(!matches!(self_clearance(&s, top, &rest, 1e-4, CLEARANCE_BUDGET, 1e-6), Clearance::Clear { .. }));
    }

    #[test]
    fn the_weighted_direction_hulls_hold_the_weighted_derivatives() {
        // a rational bicubic with weights 1e-3 to 1e3: at points of a box, W S_u and W S_v (W the weight function)
        // lie in the hulls of `bspline_idir_from`
        let mut ctrl = vec![];
        let mut ws = vec![];
        for i in 0..4 {
            for j in 0..4 {
                ctrl.push(Vec3::new(i as f64, j as f64, 0.3 * ((i * j) as f64).sin()));
                ws.push(10f64.powf(3.0 * (((i * 7 + j * 3) % 5) as f64 / 2.0 - 1.0)));
            }
        }
        let k = vec![0., 0., 0., 0., 1., 1., 1., 1.];
        let s = BSplineSurface::new(3, 3, k.clone(), k, 4, 4, ctrl, Some(ws)).unwrap();
        let (u, v) = (Iv::new(0.3, 0.45), Iv::new(0.55, 0.6));
        let (du, dv) = bspline_idir_from(&s, u, v, Some(s.eval(0.375, 0.575))).unwrap();
        // W at (a, b): one span of degree 3, so the Bernstein basis
        let bern = |t: f64| [(1.0 - t).powi(3), 3.0 * t * (1.0 - t).powi(2), 3.0 * t * t * (1.0 - t), t.powi(3)];
        let inside = |h: V3, x: Vec3| {
            [x.x, x.y, x.z].iter().enumerate().all(|(k, &c)| h[k].lo - 1e-9 * (1.0 + c.abs()) <= c && c <= h[k].hi + 1e-9 * (1.0 + c.abs()))
        };
        for i in 0..=8 {
            for j in 0..=8 {
                let (a, b) = (u.lo + (u.hi - u.lo) * i as f64 / 8.0, v.lo + (v.hi - v.lo) * j as f64 / 8.0);
                let (ba, bb) = (bern(a), bern(b));
                let mut w = 0.0;
                for p in 0..4 {
                    for q in 0..4 {
                        w += ba[p] * bb[q] * s.weight(p, q);
                    }
                }
                let d = s.derivs(a, b, 1);
                assert!(inside(du, d[1][0] * w) && inside(dv, d[0][1] * w), "({a}, {b})");
            }
        }
    }

    #[test]
    fn a_flat_sheet_is_clear_of_itself_in_a_few_pairs() {
        let s = BSplineSurface::bilinear(Vec3::ZERO, Vec3::new(10., 0., 0.), Vec3::new(0., 10., 0.), Vec3::new(10., 10., 1.));
        match self_clearance(&s, ((0.0, 0.3), (0.0, 1.0)), &[((0.3, 1.0), (0.0, 1.0))], 1e-4, CLEARANCE_BUDGET, 0.0) {
            Clearance::Clear { pairs } => assert!(pairs <= 4, "{pairs}"),
            c => panic!("{c:?}"),
        }
    }
}
