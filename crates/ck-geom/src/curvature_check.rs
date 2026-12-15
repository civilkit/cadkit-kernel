//! Independent checks of surface curvature values (the analysis queries on surface bodies).
//!
//! The exact values come from [`crate::analysis::surface_curvature`] on the analytic second partials
//! ([`Surface::derivs2`]). The checks here do not use those partials: they rebuild the first and second partials by
//! finite differences of point evaluations ([`Surface::eval`]) on a 3 x 3 stencil (one-sided at the end of a bounded
//! parameter range), or use the closed forms of planes, spheres, cylinders and tori. A value is confirmed only when
//! both agree within the tolerances below; a caller that cannot confirm a value refuses it.

use crate::analysis::SurfCurvature;
use crate::surface::Surface;
use crate::Vec3;

/// Curvature tolerance of a check: `K_ABS` (1/mm) plus `K_REL` times the largest curvature compared.
pub const K_REL: f64 = 2e-3;
pub const K_ABS: f64 = 1e-6;
/// Largest angle (radians) between a normal and its check.
pub const N_ANG: f64 = 1e-5;

/// Finite-difference partials at one parameter point.
#[derive(Debug, Clone, Copy)]
pub struct FdPartials {
    pub p: Vec3,
    pub su: Vec3,
    pub sv: Vec3,
    pub suu: Vec3,
    pub suv: Vec3,
    pub svv: Vec3,
}

/// Stencil nodes (in steps) round `x` inside `[lo, hi]`, and the step. Periodic directions are always central.
fn nodes(x: f64, lo: f64, hi: f64, periodic: bool) -> Option<([f64; 3], f64)> {
    let span = hi - lo;
    // a step of 5e-5 of the range: round-off (eps |S| / step^2) and the one-sided truncation both stay far below
    // the tolerances on parts of a few metres
    let h = if span.is_finite() { span * 5e-5 } else { 1e-3 };
    nodes_with_step(x, lo, hi, periodic, h)
}

/// [`nodes`] with the step `h` given (the stencil stays inside `[lo, hi]` unless `periodic`).
fn nodes_with_step(x: f64, lo: f64, hi: f64, periodic: bool, h: f64) -> Option<([f64; 3], f64)> {
    let span = hi - lo;
    if !(h > 0.0 && h.is_finite() && x.is_finite()) {
        return None;
    }
    let n = if periodic || !span.is_finite() {
        [-1.0, 0.0, 1.0]
    } else if x - h < lo {
        [0.0, 1.0, 2.0]
    } else if x + h > hi {
        [-2.0, -1.0, 0.0]
    } else {
        [-1.0, 0.0, 1.0]
    };
    Some((n, h))
}

/// Weights at 0 of the quadratic through the nodes `n` (in steps): (value, first, second derivative).
fn weights(n: [f64; 3]) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let (mut w0, mut w1, mut w2) = ([0.0; 3], [0.0; 3], [0.0; 3]);
    for i in 0..3 {
        let (a, b) = (n[(i + 1) % 3], n[(i + 2) % 3]);
        let den = (n[i] - a) * (n[i] - b);
        // L_i(x) = (x - a)(x - b) / den
        w0[i] = a * b / den;
        w1[i] = -(a + b) / den;
        w2[i] = 2.0 / den;
    }
    (w0, w1, w2)
}

/// Partials of `s` at `(u, v)` from point evaluations only; `None` where the surface cannot be sampled.
pub fn fd_partials(s: &Surface, u: f64, v: f64) -> Option<FdPartials> {
    let ((u0, u1), (v0, v1)) = s.domain();
    let (pu, pv) = s.periods();
    let (nu, hu) = nodes(u, u0, u1, pu.is_some())?;
    let (nv, hv) = nodes(v, v0, v1, pv.is_some())?;
    stencil(s, u, v, (nu, hu), (nv, hv))
}

/// Partials of `s` at `(u, v)` from point evaluations only, with each stencil kept inside the given piece of the
/// parameter range (`(lo, hi)` per direction, such as the knot span of a spline that holds the point, so the stencil
/// never straddles a knot where the second derivative may jump). The step is 5e-5 of the surface's whole range, as
/// [`fd_partials`]; `None` where the piece is shorter than four steps or the surface cannot be sampled.
pub fn fd_partials_within(s: &Surface, u: f64, v: f64, (ua, ub): (f64, f64), (va, vb): (f64, f64)) -> Option<FdPartials> {
    let ((u0, u1), (v0, v1)) = s.domain();
    let step = |lo: f64, hi: f64| if (hi - lo).is_finite() { (hi - lo) * 5e-5 } else { 1e-3 };
    let (hu, hv) = (step(u0, u1), step(v0, v1));
    if !(ub - ua >= 4.0 * hu && vb - va >= 4.0 * hv) {
        return None;
    }
    let nu = nodes_with_step(u, ua, ub, false, hu)?;
    let nv = nodes_with_step(v, va, vb, false, hv)?;
    stencil(s, u, v, nu, nv)
}

/// The 3 x 3 stencil of point evaluations at the nodes `nu` / `nv` (in steps `hu` / `hv`) and the partials it gives.
fn stencil(s: &Surface, u: f64, v: f64, (nu, hu): ([f64; 3], f64), (nv, hv): ([f64; 3], f64)) -> Option<FdPartials> {
    let mut g = [[Vec3::ZERO; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            let q = s.eval(u + nu[i] * hu, v + nv[j] * hv);
            if !(q.x.is_finite() && q.y.is_finite() && q.z.is_finite()) {
                return None;
            }
            g[i][j] = q;
        }
    }
    let (a0, a1, a2) = weights(nu);
    let (b0, b1, b2) = weights(nv);
    let comb = |wa: &[f64; 3], wb: &[f64; 3], scale: f64| {
        let mut acc = Vec3::ZERO;
        for i in 0..3 {
            for j in 0..3 {
                acc = acc + g[i][j] * (wa[i] * wb[j]);
            }
        }
        acc * scale
    };
    Some(FdPartials {
        p: comb(&a0, &b0, 1.0),
        su: comb(&a1, &b0, 1.0 / hu),
        sv: comb(&a0, &b1, 1.0 / hv),
        suu: comb(&a2, &b0, 1.0 / (hu * hu)),
        suv: comb(&a1, &b1, 1.0 / (hu * hv)),
        svv: comb(&a0, &b2, 1.0 / (hv * hv)),
    })
}

impl FdPartials {
    /// Unit normal Su x Sv (reversed with `flip`); `None` where the tangent plane degenerates.
    pub fn normal(&self, flip: bool) -> Option<Vec3> {
        let c = self.su.cross(self.sv);
        let scale = self.su.len().max(self.sv.len()).powi(2);
        if !(scale > 0.0) || !(c.len() > 1e-9 * scale) {
            return None;
        }
        let n = c.normalize();
        Some(if flip { -n } else { n })
    }

    /// Normal curvature along the tangent direction `t` (3D, projected on the tangent plane), with the sign
    /// convention of `surface_curvature` (positive where the surface bends away from `n`).
    pub fn normal_curvature(&self, n: Vec3, t: Vec3) -> Option<f64> {
        let (e, f, g) = (self.su.dot(self.su), self.su.dot(self.sv), self.sv.dot(self.sv));
        let det = e * g - f * f;
        if !(det > 1e-20 * (e * g).max(1e-300)) {
            return None;
        }
        let (bu, bv) = (t.dot(self.su), t.dot(self.sv));
        let a = (g * bu - f * bv) / det;
        let b = (e * bv - f * bu) / det;
        let i = e * a * a + 2.0 * f * a * b + g * b * b;
        if !(i > 1e-300) {
            return None;
        }
        let ii = self.suu.dot(n) * a * a + 2.0 * self.suv.dot(n) * a * b + self.svv.dot(n) * b * b;
        Some(-ii / i)
    }

    /// Principal curvatures `(n, k1, k2)`, `k1 >= k2`, from the mean and Gaussian curvature.
    pub fn curvature(&self, flip: bool) -> Option<(Vec3, f64, f64)> {
        let n = self.normal(flip)?;
        let (e, f, g) = (self.su.dot(self.su), self.su.dot(self.sv), self.sv.dot(self.sv));
        let (l, m, nn) = (-self.suu.dot(n), -self.suv.dot(n), -self.svv.dot(n));
        let det = e * g - f * f;
        if !(det > 0.0) {
            return None;
        }
        let mean = (e * nn - 2.0 * f * m + g * l) / (2.0 * det);
        let gauss = (l * nn - m * m) / det;
        let disc = (mean * mean - gauss).max(0.0).sqrt();
        Some((n, mean + disc, mean - disc))
    }
}

/// Closed form of a plane, sphere, cylinder or torus (orthonormal frame) at `p`: the outward unit normal of the
/// closed form and the principal curvatures for that normal, or an error when `p` is not on the surface.
/// `Ok(None)`: no closed form for this surface.
fn closed_form(s: &Surface, p: Vec3) -> Result<Option<(Vec3, f64, f64)>, String> {
    let frame = match s {
        Surface::Plane { frame } | Surface::Cylinder { frame, .. } | Surface::Sphere { frame, .. } | Surface::Torus { frame, .. } => frame,
        _ => return Ok(None),
    };
    let unit = |a: Vec3| (a.len() - 1.0).abs() <= 1e-9;
    let ortho = unit(frame.x) && unit(frame.y) && unit(frame.z) && frame.x.dot(frame.y).abs() <= 1e-9 && frame.x.dot(frame.z).abs() <= 1e-9 && frame.y.dot(frame.z).abs() <= 1e-9;
    if !ortho {
        return Ok(None);
    }
    let q = p - frame.o;
    let off = |d: f64, size: f64| -> Result<(), String> {
        if d.abs() <= 1e-6 * (1.0 + size) {
            Ok(())
        } else {
            Err(format!("the evaluated point is {d:.3e} mm off the surface's closed form"))
        }
    };
    let z = frame.z;
    match s {
        Surface::Plane { .. } => {
            off(q.dot(z), q.len())?;
            Ok(Some((z, 0.0, 0.0)))
        }
        Surface::Sphere { r, .. } => {
            off(q.len() - r.abs(), r.abs())?;
            if !(r.abs() > 0.0) || !(q.len() > 0.0) {
                return Ok(None);
            }
            Ok(Some((q.normalize(), 1.0 / r.abs(), 1.0 / r.abs())))
        }
        Surface::Cylinder { r, .. } => {
            let rad = q - z * q.dot(z);
            off(rad.len() - r.abs(), r.abs())?;
            if !(r.abs() > 0.0) || !(rad.len() > 0.0) {
                return Ok(None);
            }
            Ok(Some((rad.normalize(), 1.0 / r.abs(), 0.0)))
        }
        Surface::Torus { major, minor, .. } => {
            let (big, small) = (*major, minor.abs());
            let rad = q - z * q.dot(z);
            let rho = rad.len();
            if !(small > 0.0) || !(big > small) || !(rho > 0.0) {
                return Ok(None);
            }
            let c = frame.o + rad.normalize() * big;
            let w = p - c;
            off(w.len() - small, big + small)?;
            let cos_v = (rho - big) / small;
            let (ka, kb) = (1.0 / small, cos_v / rho);
            Ok(Some((w.normalize(), ka.max(kb), ka.min(kb))))
        }
        _ => Ok(None),
    }
}

fn close(a: f64, b: f64, scale: f64) -> bool {
    (a - b).abs() <= K_ABS + K_REL * scale
}

fn angle(a: Vec3, b: Vec3) -> f64 {
    a.cross(b).len().atan2(a.dot(b))
}

/// Confirm the curvature record `c` of the surface `s` at `(u, v)` (point `p`, natural normal reversed with `flip`):
/// the normal, `k1`, `k2` against the closed form where there is one, else against finite differences of point
/// evaluations; the principal direction `d1` by the finite-difference normal curvature along it. `Err` says which
/// value could not be confirmed and why.
pub fn confirm(s: &Surface, flip: bool, u: f64, v: f64, c: &SurfCurvature, p: Vec3) -> Result<(), String> {
    let finite = |x: f64| x.is_finite();
    if !(finite(c.k1) && finite(c.k2) && finite(c.n.x) && finite(c.n.y) && finite(c.n.z)) {
        return Err("the exact evaluation gave a value that is not a number".into());
    }
    let fd = fd_partials(s, u, v);
    let (ne, k1e, k2e, how) = match closed_form(s, p)? {
        Some((out, ka, kb)) => {
            // the closed form's normal points out; the face's may point in (its sense), and the curvatures follow it.
            // The side is taken from the finite-difference normal (Su x Sv, reversed with `flip`), not from the record;
            // at a singular point (a sphere's pole) that normal is undefined and the record's side is used.
            let side = fd.and_then(|d| d.normal(flip)).unwrap_or(c.n);
            let sg = if side.dot(out) >= 0.0 { 1.0 } else { -1.0 };
            let (ka, kb) = (ka * sg, kb * sg);
            (out * sg, ka.max(kb), ka.min(kb), "closed form")
        }
        None => {
            let d = fd.ok_or("the surface cannot be sampled round this point for the finite-difference check")?;
            let (n, k1, k2) = d.curvature(flip).ok_or("the tangent plane degenerates in the finite-difference check (a singular point)")?;
            (n, k1, k2, "finite differences")
        }
    };
    compare(c, ne, k1e, k2e, how, fd)
}

/// Confirm the curvature record `c` (natural normal reversed with `flip`) against finite-difference partials `fd`
/// taken by the caller (for example [`fd_partials_within`] inside one knot span of a spline): the same comparison as
/// [`confirm`] makes on a surface without a closed form.
pub fn confirm_with(c: &SurfCurvature, fd: FdPartials, flip: bool) -> Result<(), String> {
    let finite = |x: f64| x.is_finite();
    if !(finite(c.k1) && finite(c.k2) && finite(c.n.x) && finite(c.n.y) && finite(c.n.z)) {
        return Err("the exact evaluation gave a value that is not a number".into());
    }
    let (n, k1, k2) = fd.curvature(flip).ok_or("the tangent plane degenerates in the finite-difference check (a singular point)")?;
    compare(c, n, k1, k2, "finite differences", Some(fd))
}

/// The comparison of [`confirm`]: the record `c` against the check's normal `ne` and principal curvatures `k1e >= k2e`
/// (named `how` in the reasons), with `fd` for the principal-direction check.
fn compare(c: &SurfCurvature, ne: Vec3, k1e: f64, k2e: f64, how: &str, fd: Option<FdPartials>) -> Result<(), String> {
    let a = angle(c.n, ne);
    if !(a <= N_ANG) {
        return Err(format!("the normal is {a:.3e} rad off its {how} check"));
    }
    let scale = c.k1.abs().max(c.k2.abs()).max(k1e.abs()).max(k2e.abs());
    if !close(c.k1, k1e, scale) || !close(c.k2, k2e, scale) {
        return Err(format!(
            "principal curvatures ({:.6e}, {:.6e}) disagree with their {how} check ({k1e:.6e}, {k2e:.6e}); the curvature may jump here (a knot line of reduced continuity)",
            c.k1, c.k2
        ));
    }
    if !close(c.gaussian, c.k1 * c.k2, scale * scale) || !close(c.mean, 0.5 * (c.k1 + c.k2), scale) {
        return Err("the Gaussian or mean curvature does not follow from k1 and k2".into());
    }
    // principal directions: unit, tangent, d2 = n x d1, and (off an umbilic) the normal curvature along d1 is k1
    let unit = |d: Vec3| (d.len() - 1.0).abs() <= 1e-6;
    if !unit(c.d1) || !unit(c.d2) || c.d1.dot(c.n).abs() > 1e-6 || c.d2.dot(c.n).abs() > 1e-6 || c.d1.dot(c.d2).abs() > 1e-6 {
        return Err("the principal directions are not an orthonormal tangent pair".into());
    }
    if !close(c.k1, c.k2, scale) {
        let d = fd.ok_or("the surface cannot be sampled round this point to check the principal direction")?;
        let k = d.normal_curvature(c.n, c.d1).ok_or("the tangent plane degenerates in the check of the principal direction")?;
        if !close(k, c.k1, scale) {
            return Err(format!("the normal curvature along d1 is {k:.6e} by finite differences, not k1 = {:.6e}", c.k1));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::surface_curvature;
    use crate::Frame;

    fn frame() -> Frame {
        Frame { o: Vec3::new(1.0, 2.0, 3.0), x: Vec3::new(1.0, 0.0, 0.0), y: Vec3::new(0.0, 1.0, 0.0), z: Vec3::new(0.0, 0.0, 1.0) }
    }

    fn check(s: &Surface, flip: bool, u: f64, v: f64) -> Result<(), String> {
        let c = surface_curvature(&s.derivs2(u, v), flip);
        confirm(s, flip, u, v, &c, s.eval(u, v))
    }

    #[test]
    fn closed_forms_confirm_exact_values() {
        for flip in [false, true] {
            check(&Surface::Plane { frame: frame() }, flip, 3.0, -4.0).unwrap();
            check(&Surface::Sphere { frame: frame(), r: 7.0 }, flip, 0.3, 0.4).unwrap();
            check(&Surface::Cylinder { frame: frame(), r: 5.0 }, flip, 1.0, 2.0).unwrap();
            for v in [0.0, 1.0, 2.5, 3.5] {
                check(&Surface::Torus { frame: frame(), major: 10.0, minor: 3.0 }, flip, 0.7, v).unwrap();
            }
        }
    }

    #[test]
    fn finite_differences_agree_with_derivs2() {
        // a cone has no closed form here: its check is the finite-difference one, interior and at the range ends
        let s = Surface::Cone { frame: frame(), r: 5.0, semi_angle: 0.3 };
        let d = fd_partials(&s, 0.5, 2.0).unwrap();
        let c = surface_curvature(&s.derivs2(0.5, 2.0), false);
        let (n, k1, k2) = d.curvature(false).unwrap();
        assert!(angle(n, c.n) < 1e-8 && (k1 - c.k1).abs() < 1e-7 && (k2 - c.k2).abs() < 1e-7);
        check(&s, false, 0.5, 2.0).unwrap();
    }

    #[test]
    fn a_wrong_value_is_refused() {
        let s = Surface::Sphere { frame: frame(), r: 7.0 };
        let mut c = surface_curvature(&s.derivs2(0.3, 0.4), false);
        c.k1 *= 1.01;
        assert!(confirm(&s, false, 0.3, 0.4, &c, s.eval(0.3, 0.4)).is_err());
        let s = Surface::Cone { frame: frame(), r: 5.0, semi_angle: 0.3 };
        let mut c = surface_curvature(&s.derivs2(0.5, 2.0), false);
        c.k1 += 0.01;
        assert!(confirm(&s, false, 0.5, 2.0, &c, s.eval(0.5, 2.0)).is_err());
    }
}
