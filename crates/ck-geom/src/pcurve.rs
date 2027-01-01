//! Curves on surfaces: a 2D parameter-space curve (`Curve2`) composed with
//! a `Surface`, plus construction of pcurves from 3D curves (exact for the
//! common analytic pairs, fitted otherwise).
//!
//! Evidence: kernel.strings curve-kind `pcurve`, analysis keys
//! `deviationMax ofTolerance pcurves`; rs_paths.txt ck-geom/src/pcurve.rs.

use crate::curve::Curve;
use crate::curve2::Curve2;
use crate::fit::{self, Param};
use crate::surface::Surface;
use crate::{Vec2, Vec3};
use std::f64::consts::TAU;

/// Borrowed curve-on-surface view: C(t) = S(uv(t)).
#[derive(Debug, Clone, Copy)]
pub struct CurveOnSurface<'a> {
    pub uv: &'a Curve2,
    pub surf: &'a Surface,
}

impl<'a> CurveOnSurface<'a> {
    pub fn new(uv: &'a Curve2, surf: &'a Surface) -> Self {
        CurveOnSurface { uv, surf }
    }

    pub fn uv_at(&self, t: f64) -> Vec2 {
        self.uv.eval(t)
    }

    pub fn eval(&self, t: f64) -> Vec3 {
        let p = self.uv.eval(t);
        self.surf.eval(p.x, p.y)
    }

    /// `[C, C', C'']` by the chain rule:
    /// C' = Su u' + Sv v'; C'' = Suu u'² + 2Suv u'v' + Svv v'² + Su u'' + Sv v''.
    pub fn derivs(&self, t: f64) -> [Vec3; 3] {
        let d = self.uv.derivs(t, 2);
        let s = self.surf.derivs2(d[0].x, d[0].y);
        let (u1, v1, u2, v2) = (d[1].x, d[1].y, d[2].x, d[2].y);
        [
            s.p,
            s.du * u1 + s.dv * v1,
            s.duu * (u1 * u1) + s.duv * (2.0 * u1 * v1) + s.dvv * (v1 * v1) + s.du * u2 + s.dv * v2,
        ]
    }

    pub fn tangent(&self, t: f64) -> Vec3 {
        self.derivs(t)[1].normalize()
    }

    /// Surface normal along the curve.
    pub fn normal(&self, t: f64) -> Vec3 {
        let p = self.uv.eval(t);
        self.surf.normal(p.x, p.y)
    }

    pub fn length_between(&self, t0: f64, t1: f64) -> f64 {
        let n = 32;
        let mut s = 0.0;
        for i in 0..n {
            let a = t0 + (t1 - t0) * i as f64 / n as f64;
            let b = t0 + (t1 - t0) * (i + 1) as f64 / n as f64;
            let (m, h) = ((a + b) / 2.0, (b - a) / 2.0);
            for &(x, w) in crate::nurbs::bspline::GL8.iter() {
                s += w * h.abs() * self.derivs(m + h * x)[1].len();
            }
        }
        s
    }

    pub fn sample(&self, t0: f64, t1: f64, n: usize) -> Vec<Vec3> {
        (0..=n).map(|i| self.eval(t0 + (t1 - t0) * i as f64 / n as f64)).collect()
    }

    /// Max distance between this pcurve and a 3D curve sampled at matching
    /// parameters mapped linearly [t0,t1] -> [s0,s1].
    pub fn deviation(&self, t: (f64, f64), c: &Curve, s: (f64, f64), n: usize) -> f64 {
        (0..=n)
            .map(|i| {
                let f = i as f64 / n as f64;
                self.eval(t.0 + (t.1 - t.0) * f).dist(c.eval(s.0 + (s.1 - s.0) * f))
            })
            .fold(0.0, f64::max)
    }
}

/// Project points to (u,v), unwrapping periodic parameters so the sequence
/// is continuous across seams.
/// Parameter lengths a B-spline surface closes on itself in (its first and
/// last isoline coincide (or a linear extrusion of a closed spline): a sweep or revolve of a closed profile stored as
/// one patch). `Surface::periods` is None for these; the uv of a path
/// crossing the closing isoline must still be unwrapped.
pub fn closed_periods(surf: &Surface) -> (Option<f64>, Option<f64>) {
    // a linear extrusion of a closed spline profile (no periodic flag): u closes where the profile's end meets its start
    if let Surface::Extrusion { profile, .. } = surf {
        if profile.period().is_none() && matches!(**profile, Curve::BSpline(_)) {
            let (t0, t1) = profile.range();
            let (p0, p1) = (profile.eval(t0), profile.eval(t1));
            if t1 > t0 && (t1 - t0).is_finite() && p0.dist(p1) < 1e-7 * (1.0 + p0.len()) {
                return (Some(t1 - t0), None);
            }
        }
        return (None, None);
    }
    let Surface::BSpline(bs) = surf else { return (None, None) };
    let ((u0, u1), (v0, v1)) = bs.domain();
    if !(u1 > u0 && v1 > v0) || !(u1 - u0).is_finite() || !(v1 - v0).is_finite() {
        return (None, None);
    }
    let scale = 1.0 + bs.eval(u0, v0).len();
    let closed_u = (0..5).all(|k| {
        let v = v0 + (v1 - v0) * (k as f64 + 0.5) / 5.0;
        bs.eval(u0, v).dist(bs.eval(u1, v)) < 1e-7 * scale
    });
    let closed_v = (0..5).all(|k| {
        let u = u0 + (u1 - u0) * (k as f64 + 0.5) / 5.0;
        bs.eval(u, v0).dist(bs.eval(u, v1)) < 1e-7 * scale
    });
    (closed_u.then_some(u1 - u0), closed_v.then_some(v1 - v0))
}

pub fn project_points(surf: &Surface, pts: &[Vec3]) -> Vec<Vec2> {
    let (pu, pv) = surf.periods();
    let (cu, cv) = closed_periods(surf);
    let mut out: Vec<Vec2> = Vec::with_capacity(pts.len());
    // (the spline's content hash once per path, not once per point)
    let fp = match surf {
        Surface::BSpline(bs) => Some(bs.fingerprint()),
        _ => None,
    };
    // (a surface of revolution with a spline profile hashes the profile once as well)
    let key = if fp.is_some() { fp } else { surf.foot_key() };
    for &p in pts {
        let warm = match (surf, out.last()) {
            (Surface::BSpline(_) | Surface::Screw { .. }, Some(prev)) => {
                // the previous sample is unwrapped and may lie a period outside a closed surface's domain, where the
                // evaluation is held at the domain's end: a point on the closing isoline then "converged" at once to
                // the out-of-domain parameter (a whole-turn edge ended a span short of its start). Start inside.
                let (mut wu, mut wv) = (prev.x, prev.y);
                if cu.is_some() || cv.is_some() {
                    let ((u0, _), (v0, _)) = surf.domain();
                    if let Some(per) = cu {
                        wu = u0 + (wu - u0).rem_euclid(per);
                    }
                    if let Some(per) = cv {
                        wv = v0 + (wv - v0).rem_euclid(per);
                    }
                }
                warm_project(surf, wu, wv, p)
            }
            _ => None,
        };
        let (mut u, mut v) = warm.unwrap_or_else(|| surf.closest_param_keyed(p, key));
        // the closest-point search only locates a point of a free-form surface to its own
        // resolution (a point of the surface must be hit exactly): polish by Newton from
        // the found parameter, else from the previous sample
        if fp.is_some() && surf.eval(u, v).dist(p) > 1e-9 * (1.0 + p.len()) {
            let polished = warm_project(surf, u, v, p).or_else(|| out.last().and_then(|q| warm_project(surf, q.x, q.y, p)));
            if let Some((pu2, pv2)) = polished {
                u = pu2;
                v = pv2;
            }
        }
        if let Some(prev) = out.last() {
            if let Some(per) = pu {
                u = unwrap_near(u, prev.x, per);
            }
            if let Some(per) = pv {
                v = unwrap_near(v, prev.y, per);
            }
        }
        if let Some(prev) = out.last() {
            if let Some(per) = cu {
                u = unwrap_near(u, prev.x, per);
            }
            if let Some(per) = cv {
                v = unwrap_near(v, prev.y, per);
            }
        }
        out.push(Vec2::new(u, v));
    }
    // a closed B-spline path that starts ON its closing isoline projects to
    // either side of it; after unwrapping, move the whole path into the
    // domain when it only leaves it by that ambiguity
    if let Surface::BSpline(bs) = surf {
        let ((u0, u1), (v0, v1)) = bs.domain();
        for (per, lo, hi, d) in [(cu, u0, u1, 0usize), (cv, v0, v1, 1)] {
            let Some(per) = per else { continue };
            let c = |q: &Vec2| if d == 0 { q.x } else { q.y };
            let tol = 1e-6 * per;
            let mn = out.iter().map(c).fold(f64::INFINITY, f64::min);
            let mx = out.iter().map(c).fold(f64::NEG_INFINITY, f64::max);
            let sh = if mn < lo - tol && mx + per <= hi + tol {
                per
            } else if mx > hi + tol && mn - per >= lo - tol {
                -per
            } else {
                0.0
            };
            if sh != 0.0 {
                for q in out.iter_mut() {
                    if d == 0 {
                        q.x += sh;
                    } else {
                        q.y += sh;
                    }
                }
            }
        }
    }
    // a B-spline surface with a collapsed boundary isoline (a loft ending in a
    // point): the free parameter of a sample AT the pole is arbitrary; hold the
    // fixed one on the collapsed isoline and carry the free one from the path
    if let Surface::BSpline(bs) = surf {
        let ((u0, u1), (v0, v1)) = bs.domain();
        let scale = 1.0 + bs.eval(u0, v0).len();
        let (um, vm) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        // (fixed axis is v?, fixed value, pole point)
        let cands = [
            (true, v0, [bs.eval(u0, v0), bs.eval(um, v0), bs.eval(u1, v0)]),
            (true, v1, [bs.eval(u0, v1), bs.eval(um, v1), bs.eval(u1, v1)]),
            (false, u0, [bs.eval(u0, v0), bs.eval(u0, vm), bs.eval(u0, v1)]),
            (false, u1, [bs.eval(u1, v0), bs.eval(u1, vm), bs.eval(u1, v1)]),
        ];
        let degenerate = |c: &[Vec3; 3]| c[0].dist(c[1]) < 1e-9 * scale && c[0].dist(c[2]) < 1e-9 * scale;
        let poles: Vec<Vec3> = cands.iter().filter(|c| degenerate(&c.2)).map(|c| c.2[0]).collect();
        for (fix_v, val, c) in cands {
            if !degenerate(&c) {
                continue;
            }
            let d: Vec<f64> = pts.iter().map(|q| q.dist(c[0])).collect();
            if !d.iter().any(|&x| x < 1e-7 * scale) {
                continue;
            }
            // the free parameter of the sample farthest from the pole is reliable; samples
            // nearer the pole (ill-conditioned projection) take it when it reproduces them
            // (the reference is far from EVERY pole: a rail from one pole to another)
            let clear = |i: usize| poles.iter().map(|p| pts[i].dist(*p)).fold(f64::INFINITY, f64::min);
            let far = (0..d.len()).fold(0, |m, i| if clear(i) > clear(m) { i } else { m });
            let free = |q: Vec2| if fix_v { q.x } else { q.y };
            let fref = free(out[far]);
            for i in 0..out.len() {
                if i == far || d[i] >= 0.5 * d[far] {
                    continue;
                }
                if d[i] < 1e-7 * scale {
                    out[i] = if fix_v { Vec2::new(fref, val) } else { Vec2::new(val, fref) };
                    continue;
                }
                // 1-D Newton along the iso-line of the free parameter
                let mut t = if fix_v { out[i].y } else { out[i].x };
                let at = |t: f64| if fix_v { bs.eval(fref, t) } else { bs.eval(t, fref) };
                for _ in 0..30 {
                    let h = 1e-6;
                    let (p0, p1) = (at(t), at(t + h));
                    let dd = (p1 - p0) / h;
                    let den = dd.dot(dd);
                    if den < 1e-30 {
                        break;
                    }
                    t += (pts[i] - p0).dot(dd) / den;
                }
                if at(t).dist(pts[i]) <= 1e-9 * scale {
                    out[i] = if fix_v { Vec2::new(fref, t) } else { Vec2::new(t, fref) };
                }
            }
        }
    }
    // u is arbitrary at a pole: take it from the neighbouring samples, so the
    // sequence stays continuous (a fitted pcurve must not swing across it)
    if pu.is_some() {
        let pole: Vec<bool> = out.iter().map(|q| surf.is_pole(q.x, q.y)).collect();
        if let Some(first) = pole.iter().position(|&b| !b) {
            for i in (0..first).rev() {
                out[i].x = out[i + 1].x;
            }
            for i in first + 1..out.len() {
                if pole[i] {
                    out[i].x = out[i - 1].x;
                } else if pole[i - 1] {
                    // re-unwrap the sample after a pole against the carried u
                    out[i].x = unwrap_near(out[i].x, out[i - 1].x, pu.unwrap());
                }
            }
        }
    }
    out
}

/// Warm-started Gauss-Newton projection of a point that lies ON the surface
/// near the previous parameter (edge samples are consecutive). Accepted only
/// when it lands on `p` to ~1e-10 and stays in the domain; otherwise the
/// caller does the global closest-point search.
fn warm_project(surf: &Surface, mut u: f64, mut v: f64, p: Vec3) -> Option<(f64, f64)> {
    let ((u0, u1), (v0, v1)) = surf.domain();
    let scale = 1.0 + p.len();
    // (the step is a function of the state alone: a state met before has already failed the residual test,
    // and the iteration would only go round that cycle until it gives up)
    let mut seen = [(0u64, 0u64); 12];
    // (set once a step was held on the domain edge: the point is then accepted only when it is ON the surface to rounding)
    let mut clamped = false;
    for it in 0..12 {
        let state = (u.to_bits(), v.to_bits());
        if seen[..it].contains(&state) {
            return None;
        }
        seen[it] = state;
        let d = surf.derivs1(u, v);
        let r = p - d.p;
        if r.len() < if clamped { 1e-13 } else { 1e-10 } * scale {
            return Some((u, v));
        }
        let (a, b, c) = (d.du.dot(d.du), d.du.dot(d.dv), d.dv.dot(d.dv));
        let det = a * c - b * b;
        if !(det.abs() > 1e-24 * (a * c).abs()) {
            return None;
        }
        let (ru, rv) = (r.dot(d.du), r.dot(d.dv));
        u += (ru * c - rv * b) / det;
        v += (a * rv - b * ru) / det;
        if !(u.is_finite() && v.is_finite()) {
            return None;
        }
        // a point ON a boundary isoline of the domain (an edge that runs along the edge of a loft) is overshot by the
        // step to just outside it, by rounding alone: that sample was thrown back to the global search, which landed on a
        // neighbouring spot up to 3.5e-2 mm away, and the fit through it was up to 13 mm off between samples. Hold the
        // parameter on the boundary and go on. A held parameter is a result only when the residual there is rounding
        // (1e-13 of the scale; the boundary points measure under 1e-14): a point merely NEAR the edge also overshoots, and
        // snapping it onto the edge leaves up to 5e-11 mm, inside the looser test above but far worse than the global
        // search's 1e-14, and a fillet on a twisted extrude then could not be joined. Such a point is rejected as before.
        // (clamp panics on an inverted range, fatal on wasm: a degenerate domain is left as it is)
        if u0 <= u1 && (u < u0 || u > u1) {
            u = u.clamp(u0, u1);
            clamped = true;
        }
        if v0 <= v1 && (v < v0 || v > v1) {
            v = v.clamp(v0, v1);
            clamped = true;
        }
    }
    None
}

/// Shift `x` by whole periods to be nearest `near`.
pub fn unwrap_near(x: f64, near: f64, period: f64) -> f64 {
    x + ((near - x) / period).round() * period
}

/// Exact pcurve for the analytic pairs (parameter of the result tracks the
/// 3D curve parameter 1:1):
/// - line or circle/ellipse on a plane,
/// - axial line on cylinder/cone (u const), circle about the axis on a
///   cylinder/cone/sphere/torus (v const, u = t + phase).
/// Returns None when not an exact pair.
/// A B-spline edge `c` that is the profile of a linear extrusion carried by `h` along `dir` (the rim of an extruded spline wall,
/// the same parameter on both): its pcurve is the straight line `v = h` with `u = t`. Checked on samples of the shared
/// parameter range; `None` when the edge is anything else.
fn extrusion_rim_line(profile: &Curve, dir: Vec3, c: &Curve) -> Option<Curve2> {
    let (t0, t1) = c.range();
    let (p0, p1) = profile.range();
    let dd = dir.dot(dir);
    if !(t1 > t0) || !(dd > 0.0) || t0 < p0 - 1e-12 || t1 > p1 + 1e-12 {
        return None;
    }
    let check = |rev: bool| -> Option<f64> {
        let mut h = 0.0;
        for k in 0..=16 {
            let t = t0 + (t1 - t0) * k as f64 / 16.0;
            let u = if rev { p0 + p1 - t } else { t };
            let d = c.eval(t) - profile.eval(u);
            let hk = d.dot(dir) / dd;
            if k == 0 {
                h = hk;
            }
            let tol = 1e-9 * (1.0 + c.eval(t).len());
            if (hk - h).abs() * dd.sqrt() > tol || (d - dir * hk).len() > tol {
                return None;
            }
        }
        Some(h)
    };
    if let Some(h) = check(false) {
        return Some(Curve2::Line { o: Vec2::new(0.0, h), d: Vec2::new(1.0, 0.0) });
    }
    if let Some(h) = check(true) {
        return Some(Curve2::Line { o: Vec2::new(p0 + p1, h), d: Vec2::new(-1.0, 0.0) });
    }
    None
}

/// [`exact_pcurve`] of `c` over `[t0, t1]`, taken only where it follows the curve there: a line accepted as a generator of a
/// cylinder or cone (its direction within `tol` of the generator's, which the cosine of a small angle `a` always is) is
/// checked at the range's ends and middle against the foot of the curve on the surface, within `check`. A line skewed by `a`
/// leaves the generator by `a L` over a length `L`, and its constant-u image puts the edge that far off its face: a round's
/// rail ending on a vertex that slid 4.8e-3 mm along a tangent contact (`a` = 4.8e-5 over 98 mm) got a pcurve 4.8e-3 off,
/// while the line lay 1.1e-6 from the cylinder. `None` then (the caller fits a pcurve instead).
pub fn exact_pcurve_over(surf: &Surface, c: &Curve, t0: f64, t1: f64, tol: f64, check: f64) -> Option<Curve2> {
    let p = exact_pcurve(surf, c, tol)?;
    if matches!((surf, c), (Surface::Cylinder { .. } | Surface::Cone { .. }, Curve::Line { .. })) && t0.is_finite() && t1.is_finite() {
        for t in [t0, 0.5 * (t0 + t1), t1] {
            let uv = p.eval(t);
            let foot = surf.closest_point(c.eval(t)).2;
            let gap = surf.eval(uv.x, uv.y).dist(foot);
            if gap > check {
                return None;
            }
        }
    }
    Some(p)
}

pub fn exact_pcurve(surf: &Surface, c: &Curve, tol: f64) -> Option<Curve2> {
    match (surf, c) {
        (Surface::Plane { frame }, Curve::Line { o, d }) => {
            if d.dot(frame.z).abs() > tol || (*o - frame.o).dot(frame.z).abs() > tol {
                return None;
            }
            let l = frame.to_local(*o);
            Some(Curve2::Line { o: Vec2::new(l.x, l.y), d: Vec2::new(d.dot(frame.x), d.dot(frame.y)) })
        }
        (Surface::Plane { frame }, Curve::Circle { frame: cf, r }) => {
            plane_conic(frame, cf, *r, *r, tol).map(|(c, x, ccw)| Curve2::Circle { c, x, r: *r, ccw })
        }
        (Surface::Plane { frame }, Curve::Ellipse { frame: cf, a, b }) => {
            plane_conic(frame, cf, *a, *b, tol).map(|(c, x, ccw)| Curve2::Ellipse { c, x, a: *a, b: *b, ccw })
        }
        (Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. }, Curve::Line { o, d }) => {
            // axial generator: direction = Sv / |Sv| at u
            let (u, v) = surf.closest_param(*o);
            if surf.eval(u, v).dist(*o) > tol {
                return None;
            }
            let sv = surf.derivs2(u, v).dv;
            let svl = sv.len();
            let along = d.dot(sv / svl);
            if (along.abs() - 1.0).abs() > tol {
                return None;
            }
            let _ = frame;
            // v(t) = v + t·along/|Sv|
            Some(Curve2::Line { o: Vec2::new(u, v), d: Vec2::new(0.0, along.signum() / svl) })
        }
        (
            Surface::Cylinder { frame, .. }
            | Surface::Cone { frame, .. }
            | Surface::Sphere { frame, .. }
            | Surface::Torus { frame, .. },
            Curve::Circle { frame: cf, r: cr },
        ) => {
            // circle coaxial with the surface frame
            if cf.z.cross(frame.z).len() > tol || (cf.o - frame.o).cross(frame.z).len() > tol {
                // great circle through the poles of a sphere: u const, v = ±t + φ0
                if let Surface::Sphere { r, .. } = surf {
                    return sphere_meridian(frame, *r, cf, *cr, tol);
                }
                return None;
            }
            let p0 = cf.o + cf.x * c.circle_info().unwrap().2;
            let (u0, v0) = surf.closest_param(p0);
            if surf.eval(u0, v0).dist(p0) > tol {
                return None;
            }
            let s = if cf.z.dot(frame.z) > 0.0 { 1.0 } else { -1.0 };
            Some(Curve2::Line { o: Vec2::new(u0, v0), d: Vec2::new(s, 0.0) })
        }
        // a (rational) B-spline lying in the plane: the plane's parameters are an affine image of space, so the pcurve is
        // the same spline with its control points mapped (same knots, weights and parameter). A sampled fit of a small
        // closed section far from the origin (a loft's end cap rebuilt by a boolean) could overshoot and cross itself.
        (Surface::Plane { frame }, Curve::BSpline(bs)) => {
            if bs.ctrl.iter().any(|p| (*p - frame.o).dot(frame.z).abs() > tol) {
                return None;
            }
            Some(Curve2::BSpline(bs.map(|p| Vec2::new((p - frame.o).dot(frame.x), (p - frame.o).dot(frame.y)))))
        }
        (Surface::Extrusion { profile, dir }, Curve::BSpline(_)) if matches!(**profile, Curve::BSpline(_)) => extrusion_rim_line(profile, *dir, c),
        (Surface::Revolution { axis_o, axis, .. }, Curve::Circle { frame: cf, r: cr }) => {
            // circle about the axis of revolution: u = ±t + phase on a profile parameter v0 (iso-v line)
            if cf.z.cross(*axis).len() > tol || (cf.o - *axis_o).cross(*axis).len() > tol {
                return None;
            }
            let p0 = cf.o + cf.x * *cr;
            let (u0, v0) = surf.closest_param(p0);
            if surf.eval(u0, v0).dist(p0) > tol.max(1e-9) * (1.0 + p0.len()) {
                return None;
            }
            // a full-turn parameter speed of 1 per radian needs the surface's own u to be the angle about `axis`
            let q = surf.eval(u0 + 0.5, v0);
            let ang = (q - *axis_o).cross(p0 - *axis_o).dot(*axis);
            let want = cf.z.dot(*axis);
            if (q.dist(p0) - 2.0 * cr * 0.25f64.sin()).abs() > 1e-6 * (1.0 + cr) {
                return None;
            }
            // direction: u increases counter-clockwise about +axis iff (p0 -> q) turns by +axis
            let sgn_u = if ang < 0.0 { 1.0 } else { -1.0 };
            let s = if want > 0.0 { sgn_u } else { -sgn_u };
            Some(Curve2::Line { o: Vec2::new(u0, v0), d: Vec2::new(s, 0.0) })
        }
        _ => None,
    }
}

/// Great circle of a sphere whose plane contains the sphere's axis (a
/// meridian): exact line pcurve (u constant, v = φ0 ± t; v may run past the
/// pole, the surface evaluation continues onto the opposite meridian).
fn sphere_meridian(frame: &crate::Frame, r: f64, cf: &crate::Frame, cr: f64, tol: f64) -> Option<Curve2> {
    if (cf.o - frame.o).len() > tol || (cr - r).abs() > tol || cf.z.dot(frame.z).abs() > tol {
        return None;
    }
    let (xc, yc) = (cf.x, cf.z.cross(cf.x));
    let mut h = xc - frame.z * xc.dot(frame.z);
    if h.len() < 1e-6 {
        h = yc - frame.z * yc.dot(frame.z);
    }
    if h.len() < 1e-6 {
        return None;
    }
    let m = h.normalize();
    let phi0 = xc.dot(frame.z).atan2(xc.dot(m));
    let tangent = frame.z * phi0.cos() - m * phi0.sin();
    let s = if yc.dot(tangent) > 0.0 { 1.0 } else { -1.0 };
    let u = m.dot(frame.y).atan2(m.dot(frame.x));
    Some(Curve2::Line { o: Vec2::new(u, phi0), d: Vec2::new(0.0, s) })
}

fn plane_conic(pf: &crate::Frame, cf: &crate::Frame, _a: f64, _b: f64, tol: f64) -> Option<(Vec2, Vec2, bool)> {
    if cf.z.cross(pf.z).len() > tol || (cf.o - pf.o).dot(pf.z).abs() > tol {
        return None;
    }
    let c = pf.to_local(cf.o);
    let x = Vec2::new(cf.x.dot(pf.x), cf.x.dot(pf.y)).normalize();
    Some((Vec2::new(c.x, c.y), x, cf.z.dot(pf.z) > 0.0))
}

/// Pcurve of a 3D curve on a surface over [t0,t1]: exact when possible
/// (parameter preserved), otherwise a cubic interpolation of `n` projected
/// samples, reparameterised to [t0,t1].
pub fn pcurve_of(surf: &Surface, c: &Curve, t0: f64, t1: f64, tol: f64) -> Result<Curve2, String> {
    pcurve_of_n(surf, c, t0, t1, tol, None)
}

/// [`pcurve_of`] whose sampled fit is refined (sample count doubled up to
/// 1024) until the pcurve reproduces the 3D curve between the samples to
/// `dev_tol` relative to the curve's size. A sharply curved intersection
/// spline (two cylinders) is ~1e-3 off between 32 cubic-interpolated samples.
pub fn pcurve_of_dense(surf: &Surface, c: &Curve, t0: f64, t1: f64, tol: f64, dev_tol: f64) -> Result<Curve2, String> {
    let mut best = pcurve_of(surf, c, t0, t1, tol)?;
    let scale = 1.0 + c.eval(t0).len();
    // (measured off the samples of every step count: halfway between 64 steps lie the samples of 128, where the fit is exact, so
    // it always stopped there, up to 0.05 mm off an edge between them on a face whose parameter runs unevenly)
    let dev = |pc: &Curve2| -> f64 {
        (0..64)
            .map(|k| {
                let t = t0 + (t1 - t0) * (k as f64 + 0.382) / 64.0;
                let uv = pc.eval(t);
                surf.eval(uv.x, uv.y).dist(c.eval(t))
            })
            .fold(0.0, f64::max)
    };
    let mut cur = dev(&best);
    let mut goal = dev_tol * scale;
    if cur > goal {
        // (an edge of an imported solid lies up to its tolerance off the face: no pcurve is nearer the edge than the face itself,
        // and asked for more every such edge went through all the sample counts, half a minute on a solid of 1900 faces)
        let gap = |k: usize| {
            let t = t0 + (t1 - t0) * (k as f64 + 0.382) / 64.0;
            let (p, uv) = (c.eval(t), best.eval(t));
            surf.closest_point_near(p, (uv.x, uv.y)).2.dist(p)
        };
        goal = goal.max(1.05 * (0..64).map(gap).fold(0.0, f64::max));
    }
    let mut n = 64;
    while cur > goal && n <= 1024 {
        if let Ok(pc) = pcurve_of_n(surf, c, t0, t1, tol, Some(n)) {
            let d = dev(&pc);
            if d < cur {
                best = pc;
                cur = d;
            }
        }
        n *= 2;
    }
    Ok(best)
}

fn pcurve_of_n(surf: &Surface, c: &Curve, t0: f64, t1: f64, tol: f64, n_min: Option<usize>) -> Result<Curve2, String> {
    if let Some(p) = exact_pcurve_over(surf, c, t0, t1, tol, tol) {
        return Ok(p);
    }
    // sample count: 32, more for a curve winding many times round a
    // periodic surface (a helix): the unwrap needs < half a turn per step
    let mut n = 32;
    if surf.periods().0.is_some() || surf.periods().1.is_some() {
        let coarse: Vec<Vec3> = (0..=256).map(|i| c.eval(t0 + (t1 - t0) * i as f64 / 256.0)).collect();
        let len: f64 = coarse.windows(2).map(|w| w[0].dist(w[1])).sum();
        let rad = match surf {
            Surface::Cylinder { r, .. } | Surface::Cone { r, .. } | Surface::Sphere { r, .. } => *r,
            Surface::Torus { major, minor, .. } => major + minor,
            _ => 1.0,
        }
        .max(1e-6);
        let turns = len / (std::f64::consts::TAU * rad);
        // a huge or non-finite length (hostile import) casts to usize::MAX; saturate instead of overflowing
        n = 32usize.saturating_add((16.0 * turns).ceil() as usize).clamp(32, 2048);
    }
    if let Some(m) = n_min {
        n = n.max(m);
    }
    let ts_uniform: Vec<f64> = (0..=n).map(|i| t0 + (t1 - t0) * i as f64 / n as f64).collect();
    let pts: Vec<Vec3> = ts_uniform.iter().map(|&t| c.eval(t)).collect();
    let uv_uniform = project_points(surf, &pts);
    // a straight, uniformly traversed uv path (a helix on a cylinder, a
    // screw rail on a sweep face): exact line pcurve
    if n > 32 || matches!(surf, Surface::BSpline(_) | Surface::Screw { .. }) {
        let (a, mut b) = (uv_uniform[0], uv_uniform[n]);
        // a constant coordinate (a screw rail: v = const) stays exactly constant
        if (b.x - a.x).abs() < 1e-9 {
            b.x = a.x;
        }
        if (b.y - a.y).abs() < 1e-9 {
            b.y = a.y;
        }
        let d = (b - a) / (t1 - t0);
        let dev = uv_uniform.iter().enumerate().map(|(i, q)| q.dist(a + d * (t1 - t0) * (i as f64 / n as f64))).fold(0.0, f64::max);
        // the uv test alone is in parameter units: on a long B-spline face (a 3.5 m lofted hull, u in [0, 1]) a uv
        // deviation of 1e-6 is several micrometres in space, so a plane cut that is only nearly an iso-line got a
        // straight pcurve 2.8e-3 off its edge (EDGE_OFF_SURFACE). Also require the line to reproduce the curve in
        // space, at the samples and halfway between them, to 1e-6 relative to its size (a tenth of what `validate`
        // allows; not looser for a boolean retried at a looser tolerance, which would keep the same line: a
        // fitted pcurve is never wrong, only bigger).
        let lim = tol.min(1e-6).max(1e-9) * (1.0 + pts[0].len());
        // (B-spline faces only: on analytic faces the uv parameters are lengths or angles, and a curve that is
        // straight in uv near a sphere pole but a hair off it in space must keep its line, whose mass integral is exact)
        // On a torus the uv test alone took a curve whose u stays within 1e-6 of a constant without being an iso-line (a
        // plane parallel to the axis 1e-5 from the seam meridian: u runs from 2.6e-7 to 4.5e-7): the line was 4e-6 off
        // the edge, the face between it and the seam got 20 percent of its area wrong and could not be meshed. A torus's
        // iso-lines are circles that its own evaluation reproduces to rounding, so the line must hold to 1e-9 of the
        // torus's size (not to the B-spline limit above, which grows with the distance from the origin).
        let torus_ok = |lim_t: f64| {
            (0..2 * n).all(|k| {
                let t = t0 + (t1 - t0) * k as f64 / (2 * n) as f64;
                let q = a + d * (t - t0);
                surf.eval(q.x, q.y).dist(c.eval(t)) <= lim_t
            })
        };
        let line_ok = dev < 1e-6
            && match surf {
                Surface::Torus { frame, major, minor } => torus_ok(1e-9 * (major + minor) + 1e-13 * (1.0 + frame.o.len())),
                _ => true,
            }
            && (!matches!(surf, Surface::BSpline(_))
                || (0..2 * n).all(|k| {
                    let t = t0 + (t1 - t0) * k as f64 / (2 * n) as f64;
                    let q = a + d * (t - t0);
                    surf.eval(q.x, q.y).dist(c.eval(t)) <= lim
                }));
        if line_ok {
            return Ok(Curve2::Line { o: a - d * t0, d });
        }
    }
    // fitted samples: the uniform ones plus (for a B-spline curve) the middle of every knot span -- a
    // fitted intersection curve is dense where it turns sharply (a hairpin at the tip of a lens is ~1 mm of
    // a 100 mm curve) and uniform samples cannot follow it
    let mut ts = ts_uniform;
    let mut uv = uv_uniform;
    // (not on a periodic surface: the extra samples would be unwrapped on their own)
    if let (Curve::BSpline(bs), (None, None)) = (c, surf.periods()) {
        let (lo, hi) = (t0.min(t1), t0.max(t1));
        let ks: Vec<f64> = bs.knots.iter().copied().filter(|&k| k > lo && k < hi).collect();
        if ks.len() > 4 && ks.len() < 6000 {
            let mut all = vec![lo];
            all.extend(ks);
            all.push(hi);
            all.dedup_by(|a, b| (*a - *b).abs() < 1e-12);
            let extra: Vec<f64> = all.windows(2).map(|w| 0.5 * (w[0] + w[1])).collect();
            let mut extra_uv = project_points(surf, &extra.iter().map(|&t| c.eval(t)).collect::<Vec<_>>());
            // on a closed (not periodic) B-spline surface the extra samples are a path of their own: one next to the
            // closing isoline can land on its other side. Each takes the side of the uniform sample nearest to it
            // (the uniform path is unwrapped), else the fit swings across the whole period near the seam.
            let (cu, cv) = closed_periods(surf);
            if cu.is_some() || cv.is_some() {
                for (q, &t) in extra_uv.iter_mut().zip(&extra) {
                    let k = (((t - t0) / (t1 - t0)) * n as f64).round().clamp(0.0, n as f64) as usize;
                    let near = uv[k];
                    if let Some(per) = cu {
                        q.x = unwrap_near(q.x, near.x, per);
                    }
                    if let Some(per) = cv {
                        q.y = unwrap_near(q.y, near.y, per);
                    }
                }
            }
            let mut both: Vec<(f64, Vec2)> = ts.iter().copied().zip(uv.iter().copied()).chain(extra.into_iter().zip(extra_uv)).collect();
            both.sort_by(|a, b| if t1 >= t0 { a.0.total_cmp(&b.0) } else { b.0.total_cmp(&a.0) });
            both.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-12 * (1.0 + t1.abs()));
            ts = both.iter().map(|x| x.0).collect();
            uv = both.iter().map(|x| x.1).collect();
        }
    }
    let u: Vec<f64> = ts.iter().map(|&t| (t - t0) / (t1 - t0)).collect();
    let knots = fit::averaged_knots(&u, 3);
    let b = fit::interpolate_with(&uv, 3, &u, knots).or_else(|_| fit::interpolate(&uv, 3, Param::ChordLength))?;
    Ok(Curve2::BSpline(b.reparam(t0, t1)))
}

/// Full-turn helper for callers building seam pcurves.
pub const PERIOD: f64 = TAU;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nurbs::bsurf::BSplineSurface;
    use crate::testutil::*;
    use crate::{frame_from, Frame};

    #[test]
    fn chain_rule_fd() {
        let s = Surface::Torus { frame: Frame::identity(), major: 4.0, minor: 1.0 };
        let uv = Curve2::ellipse(Vec2::new(1., 1.), Vec2::new(1., 0.3), 0.8, 0.4);
        let cs = CurveOnSurface::new(&uv, &s);
        let h = 1e-5;
        for &t in &[0.2, 1.5, 4.0] {
            let d = cs.derivs(t);
            let fd1 = (cs.eval(t + h) - cs.eval(t - h)) / (2.0 * h);
            let fd2 = (cs.eval(t + h) - d[0] * 2.0 + cs.eval(t - h)) / (h * h);
            assert!(vclose(d[1], fd1, 1e-8));
            assert!(vclose(d[2], fd2, 1e-4));
        }
    }

    /// A rational B-spline in a tilted plane far from the origin gets its control points mapped (exact, same parameter);
    /// one with a control point off the plane gets no exact pcurve.
    #[test]
    fn plane_bspline_is_exact() {
        let f = frame_from(Vec3::new(160., 2., 15.), Vec3::new(0.99, 0., 0.12), Vec3::new(0., 1., 0.));
        let pl = Surface::Plane { frame: f };
        let at = |u: f64, v: f64| f.o + f.x * u + f.y * v;
        let ctrl = vec![at(1., 0.), at(1., 1.), at(-0.5, 1.2), at(-1., 0.), at(-0.6, -1.1), at(1., -1.), at(1., 0.)];
        let knots = vec![0., 0., 0., 0.25, 0.5, 0.5, 0.75, 1., 1., 1.];
        let bs = crate::nurbs::bspline::BSplineCurve::new_rational(2, knots.clone(), ctrl.clone(), vec![1., 0.7, 1., 1.3, 1., 0.8, 1.]).unwrap();
        let c = Curve::BSpline(bs);
        let p = exact_pcurve(&pl, &c, 1e-9).expect("plane spline");
        let cs = CurveOnSurface::new(&p, &pl);
        assert!(cs.deviation((0.0, 1.0), &c, (0.0, 1.0), 50) < 1e-10);
        let mut off = ctrl;
        off[2] = off[2] + f.z * 1e-3;
        let c2 = Curve::BSpline(crate::nurbs::bspline::BSplineCurve::new(2, knots, off).unwrap());
        assert!(exact_pcurve(&pl, &c2, 1e-7).is_none());
    }

    #[test]
    fn exact_pairs() {
        let f = frame_from(Vec3::new(1., 2., 3.), Vec3::new(0., 0., 1.), Vec3::new(1., 1., 0.));
        let pl = Surface::Plane { frame: f };
        let line = Curve::line(Vec3::new(2., 2., 3.), Vec3::new(1., -1., 0.));
        let circ = Curve::circle_x(Vec3::new(0., 1., 3.), -Vec3::Z, Vec3::Y, 2.0);
        let cyl = Surface::Cylinder { frame: f, r: 2.0 };
        let gen = Curve::line(cyl.eval(1.0, 0.0), f.z);
        let ring = Curve::circle_x(f.o + f.z * 1.5, f.z, Vec3::new(0., 1., 0.), 2.0);
        let sph = Surface::Sphere { frame: f, r: 2.0 };
        let lat = Curve::circle_x(f.o + f.z * 1.0, -f.z, Vec3::X, 3f64.sqrt());
        for (s, c) in [(&pl, &line), (&pl, &circ), (&cyl, &gen), (&cyl, &ring), (&sph, &lat)] {
            let p = exact_pcurve(s, c, 1e-9).unwrap_or_else(|| panic!("{} on {}", c.kind(), s.kind()));
            let cs = CurveOnSurface::new(&p, s);
            assert!(cs.deviation((0.3, 2.5), c, (0.3, 2.5), 20) < 1e-9, "{} on {}", c.kind(), s.kind());
        }
    }

    /// A line that touches a cylinder at one point and runs off its generator by a small angle (a round's rail between two
    /// vertices on a tangent contact, one of them slid along it) is not a generator: its constant-u image would be off the
    /// line by the angle times the length (4.8e-5 rad over 98 mm: 4.7e-3 on NIST CTC 02 Fillet3), though the angle's cosine
    /// differs from 1 by only 1.2e-9. A true generator still gets its exact line.
    #[test]
    fn skewed_line_on_a_cylinder_is_not_a_generator() {
        let f = Frame::identity();
        let cyl = Surface::Cylinder { frame: f, r: 10.0 };
        let p = cyl.eval(1.4312, 0.0);
        let side = cyl.derivs2(1.4312, 0.0).du.normalize();
        let skew = Curve::line(p, (f.z + side * 4.8e-5).normalize());
        // (the cosine test alone takes it, even at a tight tolerance; over its 98 mm it is not the generator)
        assert!(exact_pcurve(&cyl, &skew, 1e-6).is_some());
        assert!(exact_pcurve_over(&cyl, &skew, 0.0, 98.0, 1e-2, 1e-3).is_none());
        // (over 1 mm it is: 4.8e-5 off at the far end)
        assert!(exact_pcurve_over(&cyl, &skew, 0.0, 1.0, 1e-2, 1e-3).is_some());
        let gen = Curve::line(p, f.z);
        let pc = exact_pcurve_over(&cyl, &gen, 0.0, 98.0, 1e-2, 1e-9).expect("a generator");
        assert!(CurveOnSurface::new(&pc, &cyl).deviation((0.0, 98.0), &gen, (0.0, 98.0), 20) < 1e-9);
    }

    /// A curve range so long that the turn count is infinite (a mutated STEP file) must not overflow the sample count
    /// (debug builds panicked at `32 + usize::MAX`); any Ok or Err is fine.
    #[test]
    fn huge_range_on_periodic_surface_does_not_overflow() {
        let cyl = Surface::Cylinder { frame: Frame::identity(), r: 1.0 };
        let c = Curve::line(Vec3::new(2., 0., 0.), Vec3::new(0., 1., 1.));
        for t1 in [1e300, f64::MAX] {
            let _ = pcurve_of(&cyl, &c, 0.0, t1, 1e-6);
        }
    }

    /// A whole-turn edge on a B-spline surface that is closed in u but not periodic (a cylinder as the rational circle
    /// swept up, the form a Fusion file gives), starting on the closing isoline and running round the -u way: the
    /// unwrapped samples leave the domain, and the warm start from them (where the surface is evaluated at its domain's
    /// end) took the last sample, back on the seam, for converged at the previous sample's parameter. The parameter curve
    /// then stopped a span short of the turn (0.59 mm off its end vertex in the file).
    #[test]
    fn whole_turn_edge_on_a_closed_b_spline_surface_starting_on_its_seam() {
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let circle = [(1.0, 0.0, 1.0), (1.0, 1.0, w), (0.0, 1.0, 1.0), (-1.0, 1.0, w), (-1.0, 0.0, 1.0), (-1.0, -1.0, w), (0.0, -1.0, 1.0), (1.0, -1.0, w), (1.0, 0.0, 1.0)];
        let (r, h) = (5.0, 4.0);
        let (mut ctrl, mut ws) = (Vec::new(), Vec::new());
        for &(x, y, wt) in &circle {
            for z in [0.0, h] {
                ctrl.push(Vec3::new(r * x, r * y, z));
                ws.push(wt);
            }
        }
        let ku = vec![0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0];
        let s = Surface::BSpline(Box::new(BSplineSurface::new(2, 1, ku, vec![0.0, 0.0, 1.0, 1.0], 9, 2, ctrl, Some(ws)).unwrap()));
        assert!(s.periods() == (None, None) && closed_periods(&s).0.is_some());
        // the ring at mid height (the rational circle, exactly on the surface), both ways round, from the seam point
        let ring = crate::nurbs::bspline::BSplineCurve::new_rational(
            2,
            vec![0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0],
            circle.iter().map(|&(x, y, _)| Vec3::new(r * x, r * y, 0.5 * h)).collect(),
            circle.iter().map(|&(_, _, wt)| wt).collect(),
        )
        .unwrap();
        for dir in [-1.0, 1.0] {
            let c = Curve::BSpline(if dir < 0.0 { ring.reversed() } else { ring.clone() });
            let (t0, t1) = c.range();
            let p = pcurve_of(&s, &c, t0, t1, 1e-6).unwrap();
            let ((u0, u1), _) = s.domain();
            let mut worst = 0.0f64;
            for k in 0..=400 {
                let t = t0 + (t1 - t0) * f64::from(k) / 400.0;
                let q = p.eval(t);
                assert!(q.x >= u0 - 1e-9 && q.x <= u1 + 1e-9, "dir {dir}: u {} out of the domain at t {t}", q.x);
                worst = worst.max(s.eval(q.x, q.y).dist(c.eval(t)));
            }
            assert!(worst < 1e-4, "dir {dir}: the parameter curve is {worst:.3e} off the edge");
            // a whole turn: the ends are a period apart
            assert!(((p.eval(t1).x - p.eval(t0).x).abs() - (u1 - u0)).abs() < 1e-9, "dir {dir}: {} .. {}", p.eval(t0).x, p.eval(t1).x);
        }
    }

    #[test]
    fn fitted_pcurve_across_seam() {
        let cyl = Surface::Cylinder { frame: Frame::identity(), r: 1.0 };
        // helix-ish spline crossing the u seam
        let pts: Vec<Vec3> = (0..10)
            .map(|i| {
                let a = -1.0 + i as f64 * 0.2;
                Vec3::new(a.cos(), a.sin(), i as f64 * 0.1)
            })
            .collect();
        let c = Curve::BSpline(fit::interpolate(&pts, 3, Param::ChordLength).unwrap());
        let p = pcurve_of(&cyl, &c, 0.0, 1.0, 1e-9).unwrap();
        let cs = CurveOnSurface::new(&p, &cyl);
        assert!(cs.deviation((0.0, 1.0), &c, (0.0, 1.0), 50) < 1e-4);
        // continuous in u (no 2π jump)
        let uvs = p.sample(0.0, 1.0, 50);
        assert!(uvs.windows(2).all(|w| (w[1].x - w[0].x).abs() < 0.5));
    }

    /// Ruled loft strip of a written marine blade (2 x 33 control points, cubic along v, v knots of a 136 mm length parametrisation).
    const STRIP: [(f64, f64, f64); 66] = [
        (47.347573, -42.184956, -28.958244), (48.644255, -42.954384, -28.726074), (50.411770, -44.003197, -28.409601),
        (60.062575, -43.761584, -25.008642), (65.062218, -42.545161, -23.017643), (69.887133, -40.805802, -21.001733),
        (74.437914, -38.583903, -19.005157), (78.818833, -35.957292, -17.008443), (83.039855, -32.959792, -15.014014),
        (87.120440, -29.618589, -13.020047), (91.071908, -25.951407, -11.026368), (94.908332, -21.970596, -9.032613),
        (98.646077, -17.682470, -7.038292), (102.317311, -13.089830, -5.043493), (105.943757, -8.179004, -3.045248),
        (109.654652, -2.990462, -1.063349), (113.221777, 2.542112, 0.913422), (116.272806, 8.459259, 2.908381),
        (118.930575, 14.629489, 4.887290), (120.894656, 21.015700, 6.861689), (121.639163, 27.494292, 8.852964),
        (120.793042, 33.868716, 10.875027), (116.537769, 40.133965, 13.168763), (106.922035, 42.219879, 14.913721),
        (97.322241, 43.192533, 16.573398), (89.353999, 45.578111, 18.732531), (82.737026, 47.661230, 20.760699),
        (76.473421, 49.414015, 22.802056), (70.776964, 50.787769, 24.713628), (59.854277, 51.803022, 28.296973),
        (63.407884, 52.490359, 27.325424), (53.838292, 50.519644, 30.025267), (51.167414, 49.969617, 30.778794),
        (36.520879, -32.538768, -28.958244), (27.104939, -23.982787, -28.726074), (14.270019, -12.320083, -28.409601),
        (17.456386, -12.731119, -25.008642), (17.733896, -11.564997, -23.017643), (18.382938, -10.722687, -21.001733),
        (18.874928, -9.768512, -19.005157), (19.347221, -8.814371, -17.008443), (19.762921, -7.832586, -15.014014),
        (20.130907, -6.833128, -13.020047), (20.447761, -5.816184, -11.026368), (20.713452, -4.784731, -9.032613),
        (20.927148, -3.740933, -7.038292), (21.088357, -2.687504, -5.043493), (21.196647, -1.625469, -3.045248),
        (21.251171, -0.568071, -1.063349), (21.253250, 0.487996, 0.913422), (21.202111, 1.552543, 2.908381),
        (21.098563, 2.604668, 4.887290), (20.943543, 3.648021, 6.861689), (20.734641, 4.691097, 8.852964),
        (20.470838, 5.738699, 10.875027), (20.106689, 6.908811, 13.168763), (19.778837, 7.781113, 14.913721),
        (19.444669, 8.603842, 16.573398), (18.938068, 9.636575, 18.732531), (18.458245, 10.617869, 20.760699),
        (17.765453, 11.450861, 22.802056), (17.634518, 12.643396, 24.713628), (14.031331, 12.247624, 28.296973),
        (32.316723, 25.945249, 27.325424), (35.814475, 33.750893, 30.025267), (36.790699, 35.929452, 30.778794),
    ];
    const STRIP_KV: [f64; 31] = [0.000000, 11.475069, 15.641729, 19.542276, 23.341515, 27.100006, 30.848296, 34.604776, 38.382376, 42.191564, 46.042127, 49.944534, 53.911443, 57.960062, 62.114895, 66.342486, 70.590126, 74.861518, 79.107997, 83.265770, 87.329436, 91.502212, 96.939702, 102.752101, 107.365380, 111.505961, 115.422665, 119.211086, 122.942091, 132.482726, 136.176439];

    /// Points ON a boundary isoline of a free-form surface project onto it exactly. The Newton polish was refused for a step
    /// that overshot the domain edge by rounding, the global search then returned a neighbouring spot (up to 3.5e-2 mm off) and
    /// the fitted pcurve interpolated it (13 mm off between samples): a written and re-read marine propeller came back as a
    /// surface body (EDGE_OFF_SURFACE on the blade's section edges).
    #[test]
    fn boundary_isoline_points_project_exactly() {
        let mut kv = vec![STRIP_KV[0]; 3];
        kv.extend(STRIP_KV);
        kv.extend([STRIP_KV[30]; 3]);
        let ctrl: Vec<Vec3> = STRIP.iter().map(|&(x, y, z)| Vec3::new(x, y, z)).collect();
        let surf = Surface::BSpline(Box::new(BSplineSurface::new(1, 3, vec![0.0, 0.0, 1.0, 1.0], kv, 2, 33, ctrl, None).unwrap()));
        let ((u0, u1), (v0, _)) = surf.domain();
        // the section edge: the whole v = v0 isoline, run along u (a straight line of the ruled strip)
        let pts: Vec<Vec3> = (0..=40).map(|k| surf.eval(u0 + (u1 - u0) * k as f64 / 40.0, v0)).collect();
        let uv = project_points(&surf, &pts);
        let worst = pts.iter().zip(&uv).map(|(p, q)| surf.eval(q.x, q.y).dist(*p)).fold(0.0, f64::max);
        assert!(worst < 1e-7, "worst {worst:e}");
        let c = Curve::line_through(pts[0], pts[40]);
        let len = pts[0].dist(pts[40]);
        let p = pcurve_of(&surf, &c, 0.0, len, 1e-6).unwrap();
        let cs = CurveOnSurface::new(&p, &surf);
        assert!(cs.deviation((0.0, len), &c, (0.0, len), 200) < 1e-6);
    }

    #[test]
    fn boundary_isoline_warm_project_clamps_to_domain() {
        use crate::nurbs::bsurf::BSplineSurface;
        // Concave along v at u = 0 so any Gauss-Newton tangent step from (0, v)
        // towards another sample on u = 0 initially overshoots into u < 0.
        let bs = BSplineSurface::new(
            1,
            3,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            2,
            4,
            vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(2.0, 2.0, 0.5),
                Vec3::new(2.0, 4.0, 1.0),
                Vec3::new(0.0, 6.0, 1.5),
                Vec3::new(5.0, 0.0, 0.0),
                Vec3::new(7.0, 2.0, 0.5),
                Vec3::new(7.0, 4.0, 1.0),
                Vec3::new(5.0, 6.0, 1.5),
            ],
            None,
        )
        .unwrap();
        let surf = Surface::BSpline(Box::new(bs.clone()));
        let p_next = surf.eval(0.0, 0.4);
        let projected = warm_project(&surf, 0.0, 0.2, p_next).expect("warm_project on boundary isoline");
        assert!(projected.0.abs() <= 1e-12, "u={}", projected.0);
        assert!((projected.1 - 0.4).abs() <= 1e-10, "v={}", projected.1);
        assert!(surf.eval(projected.0, projected.1).dist(p_next) < 1e-10);

        let iso = Curve::BSpline(bs.iso_u(0.0));
        let pc = pcurve_of(&surf, &iso, 0.0, 1.0, 1e-9).unwrap();
        let cs = CurveOnSurface::new(&pc, &surf);
        assert!(cs.deviation((0.0, 1.0), &iso, (0.0, 1.0), 64) < 1e-9);
        assert!(pc.sample(0.0, 1.0, 32).iter().all(|q| q.x.abs() < 1e-9));
    }
}
