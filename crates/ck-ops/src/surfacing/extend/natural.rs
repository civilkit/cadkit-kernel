// Adapted from springrep v2.2.1 (04ec834), src/loft/rail.rs (`Rail::insert`, `insert_to`, `blossom`, `extended`) and
// src/loft/mod.rs (`extended_surface`).
// Copyright (c) 2026 Springcraft, Inc. MIT OR Apache-2.0 (used here under MIT).
// Changes: one end at a time (the source carries a rail past both ends by one `delta`); an end that is not clamped is
// clamped first; the back end goes through a reversal that keeps the parameter (the same reflection both ways);
// rows and columns of our `BSplineSurface` instead of the source's loft rows; errors as strings for the caller to map.

//! The natural extension of a B-spline surface past one side of its parameter domain: the polynomial (homogeneous,
//! for a rational surface) of the end spans carried on, so the surface is unchanged on its old domain and as smooth
//! across the old side as inside a span.
//!
//! Per row across the side: the end knot is made clamped, the next knot is inserted until the end span is a Bezier
//! piece, and that piece is re-expressed on the longer interval by blossoming (de Casteljau with one parameter per
//! level). The caller checks the result (weights, unchanged region, continuity, folds); nothing here claims more than
//! the construction.

use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::Vec3;

/// A side of the parameter domain: `ULo` is `u = u0`, `UHi` is `u = u1`, and so on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    ULo,
    UHi,
    VLo,
    VHi,
}

impl Side {
    /// The side runs along `v` (a `u` side), so the extension goes across it in `u`.
    pub fn across_u(self) -> bool {
        matches!(self, Side::ULo | Side::UHi)
    }
    /// The extension goes towards lower parameter values.
    pub fn low(self) -> bool {
        matches!(self, Side::ULo | Side::VLo)
    }
}

/// `(w x, w y, w z, w)`.
pub(super) type Hom = [f64; 4];

fn mix(a: Hom, b: Hom, t: f64) -> Hom {
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t, a[3] + (b[3] - a[3]) * t]
}

/// One row of the net across the side: a B-spline curve in homogeneous points.
#[derive(Clone, Debug)]
pub(super) struct Rail {
    pub(super) degree: usize,
    pub(super) knots: Vec<f64>,
    pub(super) pw: Vec<Hom>,
}

impl Rail {
    pub(super) fn domain(&self) -> (f64, f64) {
        (self.knots[self.degree], self.knots[self.pw.len()])
    }

    fn multiplicity(&self, t: f64) -> usize {
        self.knots.iter().filter(|&&k| k == t).count()
    }

    /// Inserts `t` once (Boehm's algorithm).
    fn insert(&mut self, t: f64) {
        let (p, n) = (self.degree, self.pw.len());
        let u = &self.knots;
        let mut k = p;
        while k + 1 < n && u[k + 1] <= t {
            k += 1;
        }
        let mut q = Vec::with_capacity(n + 1);
        for i in 0..=n {
            if i + p <= k {
                q.push(self.pw[i]);
            } else if i > k {
                q.push(self.pw[i - 1]);
            } else {
                let den = u[i + p] - u[i];
                let a = if den > 0.0 { (t - u[i]) / den } else { 0.0 };
                q.push(mix(self.pw[i - 1], self.pw[i], a));
            }
        }
        self.pw = q;
        self.knots.insert(k + 1, t);
    }

    pub(super) fn insert_to(&mut self, t: f64, m: usize) {
        while self.multiplicity(t) < m {
            self.insert(t);
        }
    }

    /// The same curve run backwards, `t -> c - t` (the caller passes the same `c` both ways).
    pub(super) fn reflected(&self, c: f64) -> Rail {
        Rail { degree: self.degree, knots: self.knots.iter().rev().map(|&k| c - k).collect(), pw: self.pw.iter().rev().copied().collect() }
    }

    /// Clamp the front: the domain start gets `degree + 1` equal knots, the control points before the first span
    /// that are not needed on the domain are dropped. The curve on its domain is unchanged.
    fn clamp_front(&mut self) {
        let p = self.degree;
        let (a, _) = self.domain();
        self.insert_to(a, p);
        // the last copy of `a`: the first span of the domain starts there; its control points start `p` before it
        let last_a = self.knots.iter().rposition(|&k| k == a).unwrap_or(p);
        let drop = last_a.saturating_sub(p);
        if drop > 0 {
            self.pw.drain(..drop);
            self.knots.drain(..drop);
        }
        for k in &mut self.knots[..=p] {
            *k = a;
        }
    }

    /// The curve carried on past the front of its domain by `delta`, the first span's polynomial continued.
    fn extended_front(&self, delta: f64) -> Rail {
        let p = self.degree;
        let mut r = self.clone();
        r.clamp_front();
        let (a, _) = r.domain();
        let first = r.knots.iter().copied().find(|&k| k > a).expect("a span after the domain start");
        r.insert_to(first, p);
        let lo = -delta / (first - a);
        let head: Vec<Hom> = (0..=p)
            .map(|i| {
                let ts: Vec<f64> = (0..p).map(|k| if k < p - i { lo } else { 1.0 }).collect();
                blossom(&r.pw[..=p], &ts)
            })
            .collect();
        r.pw[..=p].copy_from_slice(&head);
        for k in &mut r.knots[..=p] {
            *k = a - delta;
        }
        r
    }

    /// The curve carried on past the back of its domain by `delta`.
    fn extended_back(&self, delta: f64) -> Rail {
        let c = self.knots[0] + self.knots[self.knots.len() - 1];
        self.reflected(c).extended_front(delta).reflected(c)
    }
}

/// The blossom of the Bezier `pts` at `ts`, one parameter per de Casteljau level.
fn blossom(pts: &[Hom], ts: &[f64]) -> Hom {
    let mut q = pts.to_vec();
    for (k, &t) in ts.iter().enumerate() {
        for i in 0..q.len() - 1 - k {
            q[i] = mix(q[i], q[i + 1], t);
        }
    }
    q[0]
}

/// `s` carried on past `side` of its domain by `delta` (in parameter units, `delta > 0`): the end spans' polynomials
/// continued. The result has the same parameterisation on the old domain. Errors: a weight of the new net that is
/// not positive ("a weight ..."), a malformed result.
pub fn extended(s: &BSplineSurface, side: Side, delta: f64) -> Result<BSplineSurface, String> {
    if !(delta > 0.0 && delta.is_finite()) {
        return Err(format!("the extension parameter {delta} is not positive"));
    }
    if !side.across_u() {
        let t = s.transposed();
        let side_t = if side == Side::VLo { Side::ULo } else { Side::UHi };
        return extended(&t, side_t, delta).map(|e| e.transposed());
    }
    let rational = s.weights.is_some();
    let rails: Vec<Rail> = (0..s.nv)
        .map(|j| {
            let pw = (0..s.nu)
                .map(|i| {
                    let (p, w) = (s.cp(i, j), s.weight(i, j));
                    [p.x * w, p.y * w, p.z * w, w]
                })
                .collect();
            let r = Rail { degree: s.deg_u, knots: s.knots_u.clone(), pw };
            if side.low() {
                r.extended_front(delta)
            } else {
                r.extended_back(delta)
            }
        })
        .collect();
    let knots = rails[0].knots.clone();
    let nu = rails[0].pw.len();
    if rails.iter().any(|r| r.knots != knots || r.pw.len() != nu) {
        return Err("the rows of the extended net disagree".into());
    }
    let mut ctrl = vec![Vec3::ZERO; nu * s.nv];
    let mut ws = vec![1.0; nu * s.nv];
    for (j, r) in rails.iter().enumerate() {
        for (i, h) in r.pw.iter().enumerate() {
            let w = h[3];
            if !(w > 0.0 && w.is_finite()) {
                return Err(format!("a weight of the extended net is {w:.3e}, not positive"));
            }
            ctrl[i * s.nv + j] = Vec3::new(h[0] / w, h[1] / w, h[2] / w);
            ws[i * s.nv + j] = w;
        }
    }
    BSplineSurface::new(s.deg_u, s.deg_v, knots, s.knots_v.clone(), nu, s.nv, ctrl, if rational { Some(ws) } else { None })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn binom(n: usize, k: usize) -> f64 {
        if k > n {
            return 0.0;
        }
        (0..k).fold(1.0, |a, i| a * (n - i) as f64 / (i + 1) as f64)
    }

    /// The cubic polynomial graph `(u, v, f(u, v))` with `f = sum a_kl u^k v^l` as one bicubic Bezier net on
    /// [0, 1]^2: the Bernstein coefficient of `u^k` at `i` is `C(i, k) / C(3, k)`.
    fn poly_patch(a: &[[f64; 4]; 4]) -> BSplineSurface {
        let mut ctrl = vec![];
        for i in 0..4 {
            for j in 0..4 {
                let mut z = 0.0;
                for k in 0..4 {
                    for l in 0..4 {
                        z += a[k][l] * binom(i, k) / binom(3, k) * binom(j, l) / binom(3, l);
                    }
                }
                ctrl.push(Vec3::new(i as f64 / 3.0, j as f64 / 3.0, z));
            }
        }
        let k = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        BSplineSurface::new(3, 3, k.clone(), k, 4, 4, ctrl, None).unwrap()
    }

    fn poly(a: &[[f64; 4]; 4], u: f64, v: f64) -> Vec3 {
        let mut z = 0.0;
        for k in 0..4 {
            for l in 0..4 {
                z += a[k][l] * u.powi(k as i32) * v.powi(l as i32);
            }
        }
        Vec3::new(u, v, z)
    }

    const A: [[f64; 4]; 4] = [[0.5, -1.0, 0.25, 0.1], [2.0, 0.3, -0.7, 0.0], [-1.5, 0.4, 0.0, 0.2], [0.8, 0.0, -0.3, 0.05]];

    #[test]
    fn a_polynomial_patch_extends_as_the_same_polynomial_on_each_side() {
        // single span and three spans (knots inserted): the extension must be the polynomial itself, exactly
        let one = poly_patch(&A);
        let three = one.insert_knot_u(0.3, 1).insert_knot_u(0.7, 2).insert_knot_v(0.45, 1).insert_knot_v(0.8, 3);
        for s in [&one, &three] {
            for (side, d) in [(Side::ULo, 0.4), (Side::UHi, 0.25), (Side::VLo, 0.6), (Side::VHi, 0.3)] {
                let e = extended(s, side, d).unwrap();
                let ((u0, u1), (v0, v1)) = e.domain();
                let want = match side {
                    Side::ULo => ((-d, 1.0), (0.0, 1.0)),
                    Side::UHi => ((0.0, 1.0 + d), (0.0, 1.0)),
                    Side::VLo => ((0.0, 1.0), (-d, 1.0)),
                    Side::VHi => ((0.0, 1.0), (0.0, 1.0 + d)),
                };
                assert!((u0 - want.0 .0).abs() < 1e-15 && (u1 - want.0 .1).abs() < 1e-15 && (v0 - want.1 .0).abs() < 1e-15 && (v1 - want.1 .1).abs() < 1e-15, "{side:?} {:?}", e.domain());
                for i in 0..=24 {
                    for j in 0..=24 {
                        let (u, v) = (u0 + (u1 - u0) * i as f64 / 24.0, v0 + (v1 - v0) * j as f64 / 24.0);
                        let dev = e.eval(u, v).dist(poly(&A, u, v));
                        assert!(dev < 1e-12, "{side:?} at ({u}, {v}): {dev:e}");
                    }
                }
            }
        }
    }

    #[test]
    fn a_rational_quarter_circle_continues_on_its_circle() {
        // u: the quarter circle of radius 4 as a rational quadratic; v: a straight run of 10
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let pts = [Vec3::new(4.0, 0.0, 0.0), Vec3::new(4.0, 4.0, 0.0), Vec3::new(0.0, 4.0, 0.0)];
        let mut ctrl = vec![];
        let mut ws = vec![];
        for (i, p) in pts.iter().enumerate() {
            for z in [0.0, 10.0] {
                ctrl.push(Vec3::new(p.x, p.y, z));
                ws.push(if i == 1 { w } else { 1.0 });
            }
        }
        let s = BSplineSurface::new(2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.], 3, 2, ctrl, Some(ws)).unwrap();
        for side in [Side::ULo, Side::UHi] {
            let e = extended(&s, side, 0.5).unwrap();
            let ((u0, u1), _) = e.domain();
            for i in 0..=40 {
                let u = u0 + (u1 - u0) * i as f64 / 40.0;
                let p = e.eval(u, 0.3);
                let r = (p.x * p.x + p.y * p.y).sqrt();
                assert!((r - 4.0).abs() < 1e-12 && (p.z - 3.0).abs() < 1e-12, "{side:?} u={u}: r={r} z={}", p.z);
            }
            // the old domain is unchanged
            for i in 0..=10 {
                let u = i as f64 / 10.0;
                assert!(e.eval(u, 0.7).dist(s.eval(u, 0.7)) < 1e-13);
            }
        }
        // across v the straight run continues straight
        let e = extended(&s, Side::VHi, 2.0).unwrap();
        let p = e.eval(0.5, 3.0);
        assert!((p.z - 30.0).abs() < 1e-12 && ((p.x * p.x + p.y * p.y).sqrt() - 4.0).abs() < 1e-12, "{p:?}");
    }

    #[test]
    fn a_weight_that_would_vanish_is_refused() {
        // a conic arc with a middle weight of 3: w(t) = 1 + 4t - 4t^2 is 0 at t = (1 - sqrt 2) / 2, about -0.207
        let mut ctrl = vec![];
        let mut ws = vec![];
        for (i, x) in [0.0, 1.0, 2.0].iter().enumerate() {
            for y in [0.0, 1.0] {
                ctrl.push(Vec3::new(*x, y, if i == 1 { 1.0 } else { 0.0 }));
                ws.push(if i == 1 { 3.0 } else { 1.0 });
            }
        }
        let s = BSplineSurface::new(2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.], 3, 2, ctrl, Some(ws)).unwrap();
        assert!(extended(&s, Side::ULo, 0.1).is_ok());
        let e = extended(&s, Side::ULo, 0.5).unwrap_err();
        assert!(e.contains("weight"), "{e}");
    }

    #[test]
    fn an_unclamped_end_is_clamped_first() {
        // a uniform (unclamped) cubic row: knots -3..=6, domain [0, 3]
        let knots: Vec<f64> = (-3..=6).map(|k| k as f64).collect();
        let mut ctrl = vec![];
        for i in 0..6 {
            for j in 0..2 {
                ctrl.push(Vec3::new(i as f64, j as f64, ((i * i) % 5) as f64 * 0.3));
            }
        }
        let s = BSplineSurface::new(3, 1, knots, vec![0., 0., 1., 1.], 6, 2, ctrl, None).unwrap();
        assert_eq!(s.domain().0, (0.0, 3.0));
        for side in [Side::ULo, Side::UHi] {
            let e = extended(&s, side, 0.75).unwrap();
            let ((u0, u1), _) = e.domain();
            assert!(if side == Side::ULo { (u0 + 0.75).abs() < 1e-15 && u1 == 3.0 } else { u0 == 0.0 && (u1 - 3.75).abs() < 1e-15 }, "{:?}", e.domain());
            for i in 0..=30 {
                let u = 3.0 * i as f64 / 30.0;
                assert!(e.eval(u, 0.4).dist(s.eval(u, 0.4)) < 1e-12, "{side:?} u={u}");
            }
            // the extension is the end span's polynomial: its third derivative in u equals the end span's
            let (ue, uo) = if side == Side::ULo { (-0.5, 0.0) } else { (3.5, 3.0) };
            let d3e = e.derivs(ue, 0.4, 3)[3][0];
            let d3o = s.derivs(uo, 0.4, 3)[3][0];
            assert!(d3e.dist(d3o) < 1e-9, "{side:?} {d3e:?} {d3o:?}");
        }
    }
}
