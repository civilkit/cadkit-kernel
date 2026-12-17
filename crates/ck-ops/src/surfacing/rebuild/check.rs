//! The rebuild's acceptance check, a proof rather than samples: the refit net is accepted only when the largest
//! distance between it and the face, at the same parameters, is bounded by the tolerance everywhere over the window.
//!
//! Why not samples: the fit interpolates the face at the net's Greville points, and any feature of the face narrower
//! than the gap between samples (a local bump of a control-point face) is invisible to any fixed set of samples.
//!
//! The bound: the face's surface is taken in an exact polynomial tensor B-spline form ([`exact_form`]):
//! - a plane, or an extrusion of a line: bilinear over the window (the surface is affine in its parameters);
//! - a polynomial (non-rational) B-spline face: its own net, over its whole domain (the window is that domain, so the
//!   face's edges, which lie on the surface, are inside it by construction);
//! - an extrusion of a polynomial B-spline profile: the profile's net times a linear factor along the extrusion, over the
//!   profile's whole domain across.
//!
//! Other faces (rational splines, offsets, sweeps, blends, screws, extrusions of other curves) have no such form: the
//! rebuild refuses them (`rebuildFailed`, "no exact polynomial form") instead of guessing from samples.
//!
//! The face's form, mapped affinely into the net's parameters (net parameter `t` is `u = uw.0 + (uw.1 - uw.0) * t /
//! spans_u`), and the net are both cut into Bezier patches on the cells of the merged knot grid (the face's knots in net
//! parameters plus the net's own), by knot insertion (Piegl and Tiller's refinement, convex combinations of control
//! points, written here). In each cell both are polynomials; after degree elevation to the larger degree in each
//! direction, their difference is the Bezier patch of the differences of the control points, and by the convex hull
//! property its largest length bounds the distance between face and net everywhere in the cell. The bound is at least
//! the true distance (and tight where the two agree), so a net within the tolerance by this bound is within it.
//!
//! The window of a plane or a line extrusion holds every edge of the face by certified bounds of each edge's extent
//! along the surface's parameter directions ([`edge_extent`]): exact for lines, circles and ellipses (their critical
//! angles), the convex hull of the control points refined by subdivision until tight for (rational) B-spline curves; an
//! edge of another kind is refused (no certified bound). An extrusion of a spline takes the certified extents of its edges
//! and of the profile along the extrusion.

use ck_core::linalg::Vec3;
use ck_geom::curve::Curve;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::surface::Surface;
use ck_topo::body::{Body, FaceId};
use std::ops::{Add, Mul};

/// A polynomial tensor B-spline: `ctrl[i * nv + j]`, i along u.
#[derive(Debug, Clone)]
pub struct Poly {
    pub deg_u: usize,
    pub deg_v: usize,
    pub knots_u: Vec<f64>,
    pub knots_v: Vec<f64>,
    pub nu: usize,
    pub nv: usize,
    pub ctrl: Vec<Vec3>,
}

impl Poly {
    fn of(s: &BSplineSurface) -> Poly {
        Poly { deg_u: s.deg_u, deg_v: s.deg_v, knots_u: s.knots_u.clone(), knots_v: s.knots_v.clone(), nu: s.nu, nv: s.nv, ctrl: s.ctrl.clone() }
    }
}

/// What the check proved: the bound on the distance, where (a control point of the face's patch at the worst cell), and
/// how many cells.
#[derive(Debug, Clone)]
pub struct Checked {
    pub max: f64,
    pub at: Vec3,
    pub cells: usize,
}

// ------------------------------------------------------------------------------------------------ knots

/// The knot span of `t` (`knots[s] <= t < knots[s + 1]`, the last non-empty span at the end), `n + 1` control points.
fn span(n: usize, p: usize, t: f64, knots: &[f64]) -> usize {
    if t >= knots[n + 1] {
        let mut s = n;
        while s > p && knots[s] >= knots[n + 1] {
            s -= 1;
        }
        return s;
    }
    if t <= knots[p] {
        let mut s = p;
        while s < n && knots[s + 1] <= t {
            s += 1;
        }
        return s;
    }
    let (mut lo, mut hi) = (p, n + 1);
    let mut mid = (lo + hi) / 2;
    while t < knots[mid] || t >= knots[mid + 1] {
        if t < knots[mid] {
            hi = mid;
        } else {
            lo = mid;
        }
        mid = (lo + hi) / 2;
    }
    mid
}

/// Insert the sorted knots `x` into the curve (`p`, `knots`, `pts`): Piegl and Tiller A5.4 (each new point a convex
/// combination of two old ones).
fn refine<T: Copy + Add<Output = T> + Mul<f64, Output = T>>(p: usize, knots: &[f64], pts: &[T], x: &[f64]) -> (Vec<f64>, Vec<T>) {
    if x.is_empty() {
        return (knots.to_vec(), pts.to_vec());
    }
    let n = pts.len() - 1;
    let m = n + p + 1;
    let r = x.len() - 1;
    let a = span(n, p, x[0], knots);
    let b = span(n, p, x[r], knots) + 1;
    let mut q: Vec<T> = vec![pts[0]; n + r + 2];
    let mut ub = vec![0.0; m + r + 2];
    for j in 0..=a - p {
        q[j] = pts[j];
    }
    for j in b - 1..=n {
        q[j + r + 1] = pts[j];
    }
    ub[..=a].copy_from_slice(&knots[..=a]);
    for j in b + p..=m {
        ub[j + r + 1] = knots[j];
    }
    let mut i = b + p - 1;
    let mut k = b + p + r;
    for j in (0..=r).rev() {
        while x[j] <= knots[i] && i > a {
            q[k - p - 1] = pts[i - p - 1];
            ub[k] = knots[i];
            k -= 1;
            i -= 1;
        }
        q[k - p - 1] = q[k - p];
        for l in 1..=p {
            let ind = k - p + l;
            let alfa = ub[k + l] - x[j];
            if alfa == 0.0 {
                q[ind - 1] = q[ind];
            } else {
                let alfa = alfa / (ub[k + l] - knots[i - p + l]);
                q[ind - 1] = q[ind - 1] * alfa + q[ind] * (1.0 - alfa);
            }
        }
        ub[k] = x[j];
        k = k.wrapping_sub(1);
    }
    (ub, q)
}

/// The knots to insert so that every break point has multiplicity at least `p` (the curve is Bezier between them).
fn to_insert(p: usize, knots: &[f64], breaks: &[f64]) -> Vec<f64> {
    let mut x = vec![];
    for &b in breaks {
        let have = knots.iter().filter(|&&k| k == b).count();
        for _ in have..p {
            x.push(b);
        }
    }
    x
}

/// `s` refined along u so that every break point of `bu` has multiplicity `deg_u`: the refined u knots and the columns
/// (`cols[j][i]`, j along v as in `s`). A strip (one u cell) of the surface is then a Bezier curve in u of B-spline
/// curves in v, taken by [`strip`].
fn u_refined(s: &Poly, bu: &[f64]) -> (Vec<f64>, Vec<Vec<Vec3>>) {
    let xu = to_insert(s.deg_u, &s.knots_u, bu);
    let mut ku = s.knots_u.clone();
    let mut cols = Vec::with_capacity(s.nv);
    for j in 0..s.nv {
        let col: Vec<Vec3> = (0..s.nu).map(|i| s.ctrl[i * s.nv + j]).collect();
        let (k2, c2) = refine(s.deg_u, &s.knots_u, &col, &xu);
        ku = k2;
        cols.push(c2);
    }
    (ku, cols)
}

/// The Bezier patches of the strip of u cell `[u0, u1]` on the v cells of `bv`: `patches[cv]` with `(deg_u + 1) *
/// (deg_v + 1)` points, `[a * (deg_v + 1) + b]`. Only the strip's `deg_u + 1` rows are refined along v, so the memory is
/// one strip's, never the whole refined net's.
fn strip(s: &Poly, ku: &[f64], cols: &[Vec<Vec3>], u0: f64, u1: f64, bv: &[f64]) -> Vec<Vec<Vec3>> {
    let (pu, pv) = (s.deg_u, s.deg_v);
    let nu2 = cols[0].len();
    let iu = span(nu2 - 1, pu, 0.5 * (u0 + u1), ku);
    let xv = to_insert(pv, &s.knots_v, bv);
    let mut kv = s.knots_v.clone();
    let mut rows = Vec::with_capacity(pu + 1);
    for a in 0..=pu {
        let row: Vec<Vec3> = (0..s.nv).map(|j| cols[j][iu - pu + a]).collect();
        let (k2, r2) = refine(pv, &s.knots_v, &row, &xv);
        kv = k2;
        rows.push(r2);
    }
    let nv2 = rows[0].len();
    (0..bv.len() - 1)
        .map(|cv| {
            let iv = span(nv2 - 1, pv, 0.5 * (bv[cv] + bv[cv + 1]), &kv);
            let mut patch = Vec::with_capacity((pu + 1) * (pv + 1));
            for r in &rows {
                patch.extend_from_slice(&r[iv - pv..=iv]);
            }
            patch
        })
        .collect()
}

/// The Bezier patches of `s` on every cell of `bu` x `bv` (`patches[cu][cv]`), for tests.
#[cfg(test)]
fn bezier_patches(s: &Poly, bu: &[f64], bv: &[f64]) -> Vec<Vec<Vec<Vec3>>> {
    let (ku, cols) = u_refined(s, bu);
    (0..bu.len() - 1).map(|cu| strip(s, &ku, &cols, bu[cu], bu[cu + 1], bv)).collect()
}

fn binomial(n: usize, k: usize) -> f64 {
    let mut c = 1.0;
    for i in 0..k {
        c = c * (n - i) as f64 / (i + 1) as f64;
    }
    c
}

/// The weights raising a Bezier curve of degree `p` to `q` in one step: `w[i][j]` for new point i and old point j
/// (`C(p, j) C(q - p, i - j) / C(q, i)`, each row convex).
fn elevation(p: usize, q: usize) -> Vec<Vec<f64>> {
    (0..=q)
        .map(|i| (0..=p).map(|j| if j <= i && i - j <= q - p { binomial(p, j) * binomial(q - p, i - j) / binomial(q, i) } else { 0.0 }).collect())
        .collect()
}

/// A Bezier patch of degree (`pu`, `pv`) raised to (`qu`, `qv`) with the weights `eu` (`elevation(pu, qu)`) and `ev`.
fn elevate_patch(patch: &[Vec3], pu: usize, pv: usize, eu: &[Vec<f64>], ev: &[Vec<f64>]) -> Vec<Vec3> {
    let (qu, qv) = (eu.len() - 1, ev.len() - 1);
    if (pu, pv) == (qu, qv) {
        return patch.to_vec();
    }
    // along v: (pu + 1) x (qv + 1)
    let mut mid = vec![Vec3::ZERO; (pu + 1) * (qv + 1)];
    for a in 0..=pu {
        for i in 0..=qv {
            let mut p = Vec3::ZERO;
            for (j, &w) in ev[i].iter().enumerate() {
                if w != 0.0 {
                    p = p + patch[a * (pv + 1) + j] * w;
                }
            }
            mid[a * (qv + 1) + i] = p;
        }
    }
    // along u
    let mut out = vec![Vec3::ZERO; (qu + 1) * (qv + 1)];
    for i in 0..=qu {
        for b in 0..=qv {
            let mut p = Vec3::ZERO;
            for (a, &w) in eu[i].iter().enumerate() {
                if w != 0.0 {
                    p = p + mid[a * (qv + 1) + b] * w;
                }
            }
            out[i * (qv + 1) + b] = p;
        }
    }
    out
}

/// The break points of one direction: both knot vectors' values within `[0, hi]`, and the ends.
fn merged(own: &[f64], other: &[f64], hi: f64) -> Vec<f64> {
    let mut b: Vec<f64> = own.iter().chain(other).copied().filter(|&x| x >= 0.0 && x <= hi).collect();
    b.push(0.0);
    b.push(hi);
    b.sort_by(f64::total_cmp);
    b.dedup();
    b
}

/// The face's form in net parameters (an affine map of its knots; the window's ends map to 0 and spans exactly), and the
/// break points of the merged grid with the net's knots `nku`, `nkv`.
fn grid(face: &Poly, uw: (f64, f64), vw: (f64, f64), nku: &[f64], nkv: &[f64], spans_u: usize, spans_v: usize) -> (Poly, Vec<f64>, Vec<f64>) {
    let (su, sv) = (spans_u as f64, spans_v as f64);
    let mu = |u: f64| if u == uw.1 { su } else { (u - uw.0) / (uw.1 - uw.0) * su };
    let mv = |v: f64| if v == vw.1 { sv } else { (v - vw.0) / (vw.1 - vw.0) * sv };
    let mut f = face.clone();
    f.knots_u = f.knots_u.iter().map(|&u| mu(u)).collect();
    f.knots_v = f.knots_v.iter().map(|&v| mv(v)).collect();
    let bu = merged(&f.knots_u, nku, su);
    let bv = merged(&f.knots_v, nkv, sv);
    (f, bu, bv)
}

/// The largest work [`check`] may take, in point comparisons: cells of the merged grid x (degree + 1)^2 at the larger
/// degree each way. The Bezier extraction costs more than the comparisons (about 0.25 ms per cell for a degree-25 net,
/// 3 us for a cubic one, on the build machine natively, measured by `tests/rebuild_check_cost.rs`), so at this bound a call takes
/// about 1 s natively for a degree-25 net (2 to 3 s in wasm) and well under for low degrees. A function of the input
/// only, decided before the fit.
pub const MAX_CHECK_WORK: f64 = 2.0e6;

/// The work of checking a net of degree (`du`, `dv`) on (`spans_u`, `spans_v`) uniform spans against `face` over the
/// window: (cells, point comparisons). A function of the input only.
pub fn work(face: &Poly, uw: (f64, f64), vw: (f64, f64), du: usize, dv: usize, spans_u: usize, spans_v: usize) -> (usize, f64) {
    let (nku, nkv) = (super::net::uniform_knots(du, spans_u), super::net::uniform_knots(dv, spans_v));
    let (_, bu, bv) = grid(face, uw, vw, &nku, &nkv, spans_u, spans_v);
    let cells = (bu.len() - 1) * (bv.len() - 1);
    let (qu, qv) = (face.deg_u.max(du), face.deg_v.max(dv));
    (cells, cells as f64 * (qu + 1) as f64 * (qv + 1) as f64)
}

/// The check of `net` (over `[0, spans_u] x [0, spans_v]`) against the face's exact form `face` over the window `uw` x
/// `vw` (which must be the form's whole domain): the bound on their distance at the same parameters, where, and how many
/// cells were bounded. It stops at the first cell whose bound is above `limit` (the net is refused then; `max` is that
/// cell's bound); when it does not stop, `max` is the bound over every cell.
pub fn check(face: &Poly, uw: (f64, f64), vw: (f64, f64), net: &BSplineSurface, spans_u: usize, spans_v: usize, limit: f64) -> Checked {
    let (f, bu, bv) = grid(face, uw, vw, &net.knots_u, &net.knots_v, spans_u, spans_v);
    let n = Poly::of(net);
    let (qu, qv) = (f.deg_u.max(n.deg_u), f.deg_v.max(n.deg_v));
    let (feu, fev) = (elevation(f.deg_u, qu), elevation(f.deg_v, qv));
    let (neu, nev) = (elevation(n.deg_u, qu), elevation(n.deg_v, qv));
    let (fku, fcols) = u_refined(&f, &bu);
    let (nku, ncols) = u_refined(&n, &bu);
    let mut c = Checked { max: 0.0, at: Vec3::ZERO, cells: 0 };
    for cu in 0..bu.len() - 1 {
        let fs = strip(&f, &fku, &fcols, bu[cu], bu[cu + 1], &bv);
        let ns = strip(&n, &nku, &ncols, bu[cu], bu[cu + 1], &bv);
        for cv in 0..bv.len() - 1 {
            let a = elevate_patch(&fs[cv], f.deg_u, f.deg_v, &feu, &fev);
            let b = elevate_patch(&ns[cv], n.deg_u, n.deg_v, &neu, &nev);
            c.cells += 1;
            for k in 0..a.len() {
                let d = a[k].dist(b[k]);
                if !(d <= c.max) {
                    c.max = if d.is_finite() { d } else { f64::INFINITY };
                    c.at = a[k];
                }
            }
            if !(c.max <= limit) {
                return c;
            }
        }
    }
    c
}

// ------------------------------------------------------------------------------------------------ edges

/// A homogeneous point (w p, w), for rational curves.
#[derive(Clone, Copy, Debug)]
struct H(Vec3, f64);
impl Add for H {
    type Output = H;
    fn add(self, o: H) -> H {
        H(self.0 + o.0, self.1 + o.1)
    }
}
impl Mul<f64> for H {
    type Output = H;
    fn mul(self, s: f64) -> H {
        H(self.0 * s, self.1 * s)
    }
}

/// A certified upper bound of `a . p` over a Bezier piece (homogeneous points, positive weights): the largest value at
/// its control points (convex hull), refined by subdivision until within `eps` of a value the curve reaches.
fn bezier_max(piece: Vec<H>, a: Vec3, eps: f64) -> f64 {
    let val = |h: &H| a.dot(h.0 * (1.0 / h.1));
    let upper = |p: &[H]| p.iter().map(val).fold(f64::NEG_INFINITY, f64::max);
    let mut reached = f64::NEG_INFINITY;
    let mut result = f64::NEG_INFINITY;
    let mut stack = vec![(piece, 0usize)];
    while let Some((p, depth)) = stack.pop() {
        reached = reached.max(val(&p[0])).max(val(&p[p.len() - 1]));
        let up = upper(&p);
        if up <= reached + eps || depth >= 48 {
            result = result.max(up);
            continue;
        }
        // de Casteljau at the middle
        let mut left = vec![p[0]];
        let mut right = vec![p[p.len() - 1]];
        let mut w = p.clone();
        while w.len() > 1 {
            w = w.windows(2).map(|x| x[0] * 0.5 + x[1] * 0.5).collect();
            left.push(w[0]);
            right.push(w[w.len() - 1]);
        }
        right.reverse();
        stack.push((left, depth + 1));
        stack.push((right, depth + 1));
    }
    result.max(reached)
}

/// The range of `a . p` over the curve between `t0` and `t1`, certified: it holds every point of the curve there. `Err`
/// names a curve kind with no certified bound.
pub fn edge_extent(c: &Curve, t0: f64, t1: f64, a: Vec3) -> Result<(f64, f64), String> {
    let (t0, t1) = (t0.min(t1), t0.max(t1));
    match c {
        Curve::Line { .. } => {
            let (x, y) = (a.dot(c.eval(t0)), a.dot(c.eval(t1)));
            Ok((x.min(y), x.max(y)))
        }
        Curve::Circle { frame, r } => Ok(trig_extent(a.dot(frame.o), a.dot(frame.x * *r), a.dot(frame.y * *r), t0, t1)),
        Curve::Ellipse { frame, a: sa, b: sb } => Ok(trig_extent(a.dot(frame.o), a.dot(frame.x * *sa), a.dot(frame.y * *sb), t0, t1)),
        Curve::BSpline(bc) => {
            let p = bc.degree;
            let w: Vec<f64> = bc.weights.clone().unwrap_or_else(|| vec![1.0; bc.ctrl.len()]);
            if w.iter().any(|&x| !(x > 0.0)) {
                return Err("a spline edge with a weight of 0 or below has no certified bound of its extent".into());
            }
            let n = bc.ctrl.len() - 1;
            let (d0, d1) = (bc.knots[p], bc.knots[n + 1]);
            let (t0, t1) = (t0.max(d0), t1.min(d1));
            if !(t1 > t0) {
                let (x, y) = (a.dot(c.eval(t0)), a.dot(c.eval(t1)));
                return Ok((x.min(y), x.max(y)));
            }
            let hs: Vec<H> = bc.ctrl.iter().zip(&w).map(|(q, &wi)| H(*q * wi, wi)).collect();
            let mut breaks: Vec<f64> = bc.knots.iter().copied().filter(|&k| k > t0 && k < t1).collect();
            breaks.push(t0);
            breaks.push(t1);
            breaks.sort_by(f64::total_cmp);
            breaks.dedup();
            let x = to_insert(p, &bc.knots, &breaks);
            let (kn, pts) = refine(p, &bc.knots, &hs, &x);
            let scale = 1.0 + bc.ctrl.iter().map(|q| a.dot(*q).abs()).fold(0.0, f64::max);
            let eps = 1e-12 * scale;
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            for k in 0..breaks.len() - 1 {
                let s = span(pts.len() - 1, p, 0.5 * (breaks[k] + breaks[k + 1]), &kn);
                let piece: Vec<H> = pts[s - p..=s].to_vec();
                hi = hi.max(bezier_max(piece.clone(), a, eps));
                lo = lo.min(-bezier_max(piece, -a, eps));
            }
            Ok((lo, hi))
        }
        _ => Err(format!("an edge of kind {} has no certified bound of its extent", curve_kind(c))),
    }
}

fn curve_kind(c: &Curve) -> &'static str {
    match c {
        Curve::Line { .. } => "line",
        Curve::Circle { .. } => "circle",
        Curve::Ellipse { .. } => "ellipse",
        Curve::Conic { .. } => "conic",
        Curve::Sinusoid { .. } => "sinusoid",
        Curve::BSpline(_) => "spline",
        Curve::Composite(_) => "composite",
        Curve::Offset { .. } => "offset curve",
        Curve::Projected { .. } => "projected curve",
        Curve::OnSurface { .. } => "curve on a surface",
        Curve::Iso { .. } => "iso line",
    }
}

/// The range of `g0 + al cos t + be sin t` over `[t0, t1]`: the ends and the critical angles, padded for rounding.
fn trig_extent(g0: f64, al: f64, be: f64, t0: f64, t1: f64) -> (f64, f64) {
    let g = |t: f64| g0 + al * t.cos() + be * t.sin();
    let (mut lo, mut hi) = (g(t0).min(g(t1)), g(t0).max(g(t1)));
    let th = be.atan2(al);
    let pi = std::f64::consts::PI;
    let k0 = ((t0 - th) / pi).floor() as i64 - 1;
    let k1 = ((t1 - th) / pi).ceil() as i64 + 1;
    for k in k0..=k1 {
        let t = th + k as f64 * pi;
        if t >= t0 && t <= t1 {
            lo = lo.min(g(t));
            hi = hi.max(g(t));
        }
    }
    let pad = 1e-12 * (1.0 + g0.abs() + al.abs() + be.abs());
    (lo - pad, hi + pad)
}

// ------------------------------------------------------------------------------------------------ the face's form

/// The extents of every live edge of the face along the functionals `fu`, `fv` (`a . p`), certified.
fn edges_extent(body: &Body, f: FaceId, fu: Vec3, fv: Vec3) -> Result<[(f64, f64); 2], String> {
    let mut w = [(f64::INFINITY, f64::NEG_INFINITY); 2];
    for &l in &body.face(f).loops {
        for &ce in &body.lp(l).coedges {
            if !body.coedge(ce).alive {
                continue;
            }
            let e = body.edge(body.coedge(ce).edge);
            for (d, a) in [fu, fv].into_iter().enumerate() {
                let (lo, hi) = edge_extent(&e.curve, e.t0, e.t1, a)?;
                w[d] = (w[d].0.min(lo), w[d].1.max(hi));
            }
        }
    }
    if !(w[0].0.is_finite() && w[0].1.is_finite() && w[1].0.is_finite() && w[1].1.is_finite()) {
        return Err("the face has no edges to give the net's window".into());
    }
    Ok(w)
}

/// The dual functionals of the affine map `o + x u + y v`: `u = fu . (p - o)`, `v = fv . (p - o)`.
fn dual(x: Vec3, y: Vec3) -> Option<(Vec3, Vec3)> {
    let (xx, xy, yy) = (x.dot(x), x.dot(y), y.dot(y));
    let det = xx * yy - xy * xy;
    if !(det.abs() > 1e-300) {
        return None;
    }
    Some(((x * yy + y * (-xy)) * (1.0 / det), (y * xx + x * (-xy)) * (1.0 / det)))
}

fn bilinear(s: &Surface, uw: (f64, f64), vw: (f64, f64)) -> Poly {
    Poly {
        deg_u: 1,
        deg_v: 1,
        knots_u: vec![uw.0, uw.0, uw.1, uw.1],
        knots_v: vec![vw.0, vw.0, vw.1, vw.1],
        nu: 2,
        nv: 2,
        ctrl: vec![s.eval(uw.0, vw.0), s.eval(uw.0, vw.1), s.eval(uw.1, vw.0), s.eval(uw.1, vw.1)],
    }
}

/// No weights, or all the same (the rational form is then the polynomial one).
fn polynomial(w: &Option<Vec<f64>>) -> bool {
    w.as_ref().map_or(true, |w| w.iter().all(|&x| x == w[0] && x > 0.0))
}

/// The face's surface in an exact polynomial tensor form, and the uv window (its domain) that holds the face. `Err`:
/// the reason no such form or window is known (the rebuild refuses the face).
pub fn exact_form(body: &Body, f: FaceId) -> Result<(Poly, (f64, f64), (f64, f64)), String> {
    let s = &body.face(f).surface;
    let affine = |o: Vec3, x: Vec3, y: Vec3| -> Result<(Poly, (f64, f64), (f64, f64)), String> {
        let (fu, fv) = dual(x, y).ok_or("the face's surface has no area")?;
        let w = edges_extent(body, f, fu, fv)?;
        let (uw, vw) = ((w[0].0 - fu.dot(o), w[0].1 - fu.dot(o)), (w[1].0 - fv.dot(o), w[1].1 - fv.dot(o)));
        if !(uw.1 > uw.0 && vw.1 > vw.0) {
            return Err("the face's edges give a window of no area".into());
        }
        Ok((bilinear(s, uw, vw), uw, vw))
    };
    match s {
        Surface::Plane { frame } => affine(frame.o, frame.x, frame.y),
        Surface::Extrusion { profile, dir } => match &**profile {
            Curve::Line { o, d } => affine(*o, *d, *dir),
            Curve::BSpline(bc) if polynomial(&bc.weights) => {
                let p = bc.degree;
                let n = bc.ctrl.len() - 1;
                let uw = (bc.knots[p], bc.knots[n + 1]);
                // along the extrusion: v = nd . p - nd . C(u)
                let nd = *dir * (1.0 / dir.dot(*dir));
                let w = edges_extent(body, f, nd, nd)?;
                let prof = edge_extent(profile, uw.0, uw.1, nd)?;
                let vw = (w[0].0 - prof.1, w[0].1 - prof.0);
                if !(vw.1 > vw.0 && uw.1 > uw.0) {
                    return Err("the face has no extent along its extrusion".into());
                }
                let mut ctrl = Vec::with_capacity(2 * bc.ctrl.len());
                for q in &bc.ctrl {
                    ctrl.push(*q + *dir * vw.0);
                    ctrl.push(*q + *dir * vw.1);
                }
                Ok((Poly { deg_u: p, deg_v: 1, knots_u: bc.knots.clone(), knots_v: vec![vw.0, vw.0, vw.1, vw.1], nu: bc.ctrl.len(), nv: 2, ctrl }, uw, vw))
            }
            c => Err(format!(
                "the face is an extrusion of a {}, which has no exact polynomial form to check the rebuilt net against",
                if matches!(c, Curve::BSpline(_)) { "rational spline" } else { curve_kind(c) }
            )),
        },
        Surface::BSpline(bs) if polynomial(&bs.weights) => {
            let (uw, vw) = bs.domain();
            Ok((Poly::of(bs), uw, vw))
        }
        Surface::BSpline(_) => Err("the face's surface is a rational spline, which has no exact polynomial form to check the rebuilt net against".into()),
        _ => Err(format!(
            "the face's {} surface has no exact polynomial form to check the rebuilt net against",
            match s {
                Surface::Screw { .. } => "screw",
                Surface::Sweep(_) => "sweep",
                Surface::Blend(_) => "blend",
                _ => s.kind(),
            }
        )),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::surfacing::rebuild::net::{fit_surface, uniform_knots};

    fn poly_eval(s: &Poly, u: f64, v: f64) -> Vec3 {
        let b = BSplineSurface::new(s.deg_u, s.deg_v, s.knots_u.clone(), s.knots_v.clone(), s.nu, s.nv, s.ctrl.clone(), None).unwrap();
        b.eval(u, v)
    }

    fn bez_eval(patch: &[Vec3], pu: usize, pv: usize, x: f64, y: f64) -> Vec3 {
        let bern = |n: usize, i: usize, t: f64| {
            let mut c = 1.0;
            for k in 0..i {
                c = c * (n - k) as f64 / (k + 1) as f64;
            }
            c * t.powi(i as i32) * (1.0 - t).powi((n - i) as i32)
        };
        let mut p = Vec3::ZERO;
        for a in 0..=pu {
            for b in 0..=pv {
                p = p + patch[a * (pv + 1) + b] * (bern(pu, a, x) * bern(pv, b, y));
            }
        }
        p
    }

    /// The Bezier patches reproduce the surface (checked with the library's evaluator), on break points that are
    /// knots, are not, and repeat; and elevated.
    #[test]
    fn bezier_patches_reproduce_the_surface() {
        let (pu, pv, nu, nv) = (3, 2, 7, 5);
        let ku = vec![0.0, 0.0, 0.0, 0.0, 0.7, 1.5, 1.5, 3.0, 3.0, 3.0, 3.0];
        let kv = vec![0.0, 0.0, 0.0, 1.0, 1.25, 2.0, 2.0, 2.0];
        let ctrl: Vec<Vec3> = (0..nu * nv).map(|k| Vec3::new((k % 7) as f64, (k / 7) as f64 * 1.3, ((k * 37) % 11) as f64 - 5.0)).collect();
        let s = Poly { deg_u: pu, deg_v: pv, knots_u: ku, knots_v: kv, nu, nv, ctrl };
        let bu = vec![0.0, 0.3, 0.7, 1.5, 2.2, 3.0];
        let bv = vec![0.0, 0.5, 1.0, 1.25, 2.0];
        let pts = bezier_patches(&s, &bu, &bv);
        for cu in 0..bu.len() - 1 {
            for cv in 0..bv.len() - 1 {
                for (x, y) in [(0.0, 0.0), (0.37, 0.81), (1.0, 0.5), (0.2763, 1.0)] {
                    let (u, v) = (bu[cu] + (bu[cu + 1] - bu[cu]) * x, bv[cv] + (bv[cv + 1] - bv[cv]) * y);
                    let e = bez_eval(&pts[cu][cv], pu, pv, x, y).dist(poly_eval(&s, u, v));
                    assert!(e < 1e-12, "cell ({cu}, {cv}) at ({x}, {y}): {e}");
                    let el = elevate_patch(&pts[cu][cv], pu, pv, &elevation(pu, 5), &elevation(pv, 4));
                    assert!(bez_eval(&el, 5, 4, x, y).dist(poly_eval(&s, u, v)) < 1e-12);
                }
            }
        }
    }

    /// A plane fitted by any net: the bound is 0 up to rounding; a net moved between every sample site of the earlier
    /// sampled checks (control point [1, 1] of a 24-span bilinear net) is caught at its full size.
    #[test]
    fn a_moved_control_point_is_caught_and_an_exact_fit_passes() {
        let plane = Surface::plane(Vec3::ZERO, Vec3::Z);
        let w = (0.0, 24.0);
        let face = bilinear(&plane, w, w);
        for (d, n) in [(1, 24), (3, 2), (5, 7), (2, 50)] {
            let net = fit_surface(&plane, w, w, d, d, n, n).unwrap();
            let c = check(&face, w, w, &net, n, n, f64::INFINITY);
            assert!(c.max < 1e-9, "({d}, {n}): {c:?}");
            assert_eq!(c.cells, n * n);
        }
        // degree 25 on one span: the fit itself goes wrong (an ill-conditioned interpolation), and the bound says so
        let net = fit_surface(&plane, w, w, 25, 25, 1, 1).unwrap();
        assert!(check(&face, w, w, &net, 1, 1, f64::INFINITY).max > 1e-6);
        let mut net = fit_surface(&plane, w, w, 1, 1, 24, 24).unwrap();
        net.ctrl[net.nv + 1] = net.ctrl[net.nv + 1] + Vec3::Z * 1e-3;
        let c = check(&face, w, w, &net, 24, 24, f64::INFINITY);
        assert!((c.max - 1e-3).abs() < 1e-9, "{c:?}");
    }

    /// A bump of a 50-span cubic face, narrower than the 2-span net's spans: the bound is at least the true distance
    /// (found here by dense evaluation with the library's evaluator).
    #[test]
    fn a_bump_between_any_samples_is_bounded() {
        let plane = Surface::plane(Vec3::ZERO, Vec3::Z);
        let w = (0.0, 40.0);
        let mut bumped = fit_surface(&plane, w, w, 3, 3, 50, 50).unwrap();
        bumped.ctrl[30 * bumped.nv + 30] = bumped.ctrl[30 * bumped.nv + 30] + Vec3::Z * 5.0;
        let face = Poly::of(&bumped);
        let s = Surface::BSpline(Box::new(bumped.clone()));
        let fw = bumped.domain();
        let net = fit_surface(&s, fw.0, fw.1, 3, 3, 2, 2).unwrap();
        let c = check(&face, fw.0, fw.1, &net, 2, 2, f64::INFINITY);
        let mut truth = 0.0f64;
        for i in 0..=400 {
            for j in 0..=400 {
                let (x, y) = (i as f64 / 400.0, j as f64 / 400.0);
                truth = truth.max(s.eval(fw.0 .0 + (fw.0 .1 - fw.0 .0) * x, fw.1 .0 + (fw.1 .1 - fw.1 .0) * y).dist(net.eval(2.0 * x, 2.0 * y)));
            }
        }
        assert!(truth > 0.5, "the bump: {truth}");
        assert!(c.max >= truth - 1e-9, "bound {} below the truth {truth}", c.max);
    }

    /// Certified edge extents: a circle arc's top, a spline's narrow spike; a curve kind with no bound is refused.
    #[test]
    fn edge_extents_hold_the_curve() {
        let fr = ck_core::linalg::Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
        let arc = Curve::Circle { frame: fr, r: 20.0 };
        let (lo, hi) = edge_extent(&arc, 0.0, 135f64.to_radians(), Vec3::Y).unwrap();
        assert!(hi >= 20.0 && hi - 20.0 < 1e-9 && lo <= 0.0 && lo > -1e-9, "{lo} {hi}");
        let (lo, _) = edge_extent(&arc, 0.0, 135f64.to_radians(), Vec3::X).unwrap();
        assert!(lo <= -20.0 * (45f64).to_radians().cos() && (lo + 20.0 * (45f64).to_radians().cos()).abs() < 1e-9);
        let n = 40;
        let ctrl: Vec<Vec3> = (0..n).map(|i| Vec3::new(i as f64, if i == 17 { 3.0 } else { 0.0 }, 0.0)).collect();
        let bc = ck_geom::nurbs::bspline::BSplineCurve { degree: 3, knots: uniform_knots(3, n - 3), ctrl, weights: None };
        let c = Curve::BSpline(bc);
        let (_, hi) = edge_extent(&c, 0.0, (n - 3) as f64, Vec3::Y).unwrap();
        let mut truth = f64::NEG_INFINITY;
        for k in 0..=200000 {
            truth = truth.max(c.eval((n - 3) as f64 * k as f64 / 200000.0).y);
        }
        assert!(hi >= truth - 1e-12 && hi - truth < 1e-6, "bound {hi}, truth {truth}");
        let sin = Curve::Sinusoid { frame: fr, amp: 1.0, freq: 1.0, phase: 0.0 };
        assert!(edge_extent(&sin, 0.0, 1.0, Vec3::Y).is_err());
    }
}
