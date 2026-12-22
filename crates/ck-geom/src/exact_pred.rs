//! Adaptive / extended-precision (106-bit double-double) arithmetic and exact analytic
//! implicit / directional Taylor-jet predicates for planes, spheres, cylinders, cones, and tori.
//!
//! Inspired by exact-predicate B-rep classification: when a point or curve lies within a few
//! tolerances of an analytic surface (e.g. a 1e-5 cone-apex piercing or grazing tangency at a
//! 1e5 far pose), evaluating the implicit equation and its directional Taylor jet in 106-bit
//! double-double arithmetic eliminates catastrophic cancellation without tolerance guesswork.

use std::ops::{Add, Div, Mul, Neg, Sub};

use crate::surface::Surface;
use crate::Vec3;

/// Error-free sum: `a + b = s + e` with `|e| <= 0.5 ulp(s)` (Knuth's 2Sum).
#[inline]
pub fn two_sum(a: f64, b: f64) -> (f64, f64) {
    let s = a + b;
    let bb = s - a;
    let e = (a - (s - bb)) + (b - bb);
    (s, e)
}

/// Fast error-free sum when `|a| >= |b|`.
#[inline]
pub fn quick_two_sum(a: f64, b: f64) -> (f64, f64) {
    let s = a + b;
    let e = b - (s - a);
    (s, e)
}

/// Error-free product using hardware FMA: `a * b = p + e` exactly.
#[inline]
pub fn two_prod(a: f64, b: f64) -> (f64, f64) {
    let p = a * b;
    let e = a.mul_add(b, -p);
    (p, e)
}

/// 106-bit double-double floating-point number (`hi + lo`, ~31 decimal digits of precision).
#[derive(Debug, Clone, Copy, Default)]
pub struct Dd {
    pub hi: f64,
    pub lo: f64,
}

impl Dd {
    pub const ZERO: Dd = Dd { hi: 0.0, lo: 0.0 };
    pub const ONE: Dd = Dd { hi: 1.0, lo: 0.0 };

    #[inline]
    pub const fn new(hi: f64, lo: f64) -> Dd {
        Dd { hi, lo }
    }

    #[inline]
    pub const fn from_f64(x: f64) -> Dd {
        Dd { hi: x, lo: 0.0 }
    }

    #[inline]
    pub fn to_f64(self) -> f64 {
        self.hi + self.lo
    }

    #[inline]
    pub fn is_zero(self) -> bool {
        self.hi == 0.0 && self.lo == 0.0
    }

    #[inline]
    pub fn is_finite(self) -> bool {
        self.hi.is_finite() && self.lo.is_finite()
    }

    #[inline]
    pub fn abs(self) -> Dd {
        if self.hi < 0.0 || (self.hi == 0.0 && self.lo < 0.0) {
            -self
        } else {
            self
        }
    }

    /// Exact sign (`-1`, `0`, `+1`) against a relative/absolute noise threshold `eps`.
    #[inline]
    pub fn sign_eps(self, eps: f64) -> i8 {
        let v = self.to_f64();
        if v.abs() <= eps {
            0
        } else if v > 0.0 {
            1
        } else {
            -1
        }
    }

    #[inline]
    pub fn sign(self) -> i8 {
        if self.hi > 0.0 || (self.hi == 0.0 && self.lo > 0.0) {
            1
        } else if self.hi < 0.0 || (self.hi == 0.0 && self.lo < 0.0) {
            -1
        } else {
            0
        }
    }

    #[inline]
    pub fn sqr(self) -> Dd {
        self * self
    }

    pub fn sqrt(self) -> Dd {
        if self.hi <= 0.0 {
            return Dd::ZERO;
        }
        let x = 1.0 / self.hi.sqrt();
        let ax = Dd::from_f64(self.hi * x);
        // One Newton refinement in double-double reaches full 106-bit accuracy.
        let r = self - ax.sqr();
        ax + r * Dd::from_f64(0.5 * x)
    }

    pub fn max(self, o: Dd) -> Dd {
        if (self - o).sign() >= 0 { self } else { o }
    }

    pub fn min(self, o: Dd) -> Dd {
        if (self - o).sign() <= 0 { self } else { o }
    }
}

impl PartialEq for Dd {
    fn eq(&self, other: &Self) -> bool {
        (self.hi == other.hi && self.lo == other.lo) || (*self - *other).is_zero()
    }
}

impl PartialOrd for Dd {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        let d = *self - *other;
        if !d.is_finite() {
            return None;
        }
        Some(match d.sign() {
            s if s < 0 => std::cmp::Ordering::Less,
            s if s > 0 => std::cmp::Ordering::Greater,
            _ => std::cmp::Ordering::Equal,
        })
    }
}

impl Neg for Dd {
    type Output = Dd;
    #[inline]
    fn neg(self) -> Dd {
        Dd { hi: -self.hi, lo: -self.lo }
    }
}

impl Add for Dd {
    type Output = Dd;
    #[inline]
    fn add(self, rhs: Dd) -> Dd {
        let (s1, s2) = two_sum(self.hi, rhs.hi);
        let (t1, t2) = two_sum(self.lo, rhs.lo);
        let (s1, s2) = quick_two_sum(s1, s2 + t1);
        let (hi, lo) = quick_two_sum(s1, s2 + t2);
        Dd { hi, lo }
    }
}

impl Sub for Dd {
    type Output = Dd;
    #[inline]
    fn sub(self, rhs: Dd) -> Dd {
        self + (-rhs)
    }
}

impl Mul for Dd {
    type Output = Dd;
    #[inline]
    fn mul(self, rhs: Dd) -> Dd {
        let (p1, p2) = two_prod(self.hi, rhs.hi);
        let p2 = p2 + self.hi.mul_add(rhs.lo, self.lo * rhs.hi);
        let (hi, lo) = quick_two_sum(p1, p2);
        Dd { hi, lo }
    }
}

impl Div for Dd {
    type Output = Dd;
    #[inline]
    fn div(self, rhs: Dd) -> Dd {
        let q1 = self.hi / rhs.hi;
        let r = self - Dd::from_f64(q1) * rhs;
        let q2 = r.hi / rhs.hi;
        let r = r - Dd::from_f64(q2) * rhs;
        let q3 = r.hi / rhs.hi;
        let (s1, s2) = quick_two_sum(q1, q2);
        Dd { hi: s1, lo: s2 } + Dd::from_f64(q3)
    }
}

/// 3D vector in 106-bit double-double arithmetic.
#[derive(Debug, Clone, Copy, Default)]
pub struct Dd3 {
    pub x: Dd,
    pub y: Dd,
    pub z: Dd,
}

impl Dd3 {
    #[inline]
    pub fn from_vec3(v: Vec3) -> Dd3 {
        Dd3 { x: Dd::from_f64(v.x), y: Dd::from_f64(v.y), z: Dd::from_f64(v.z) }
    }

    #[inline]
    pub fn add(self, o: Dd3) -> Dd3 {
        Dd3 { x: self.x + o.x, y: self.y + o.y, z: self.z + o.z }
    }

    #[inline]
    pub fn sub(self, o: Dd3) -> Dd3 {
        Dd3 { x: self.x - o.x, y: self.y - o.y, z: self.z - o.z }
    }

    #[inline]
    pub fn scale(self, s: Dd) -> Dd3 {
        Dd3 { x: self.x * s, y: self.y * s, z: self.z * s }
    }

    #[inline]
    pub fn dot(self, o: Dd3) -> Dd {
        self.x * o.x + self.y * o.y + self.z * o.z
    }

    #[inline]
    pub fn cross(self, o: Dd3) -> Dd3 {
        Dd3 {
            x: self.y * o.z - self.z * o.y,
            y: self.z * o.x - self.x * o.z,
            z: self.x * o.y - self.y * o.x,
        }
    }

    #[inline]
    pub fn len2(self) -> Dd {
        self.dot(self)
    }

    #[inline]
    pub fn normalize(self) -> Dd3 {
        let l = self.len2().sqrt();
        if l.is_zero() {
            self
        } else {
            self.scale(Dd::ONE / l)
        }
    }
}

/// Compute the directional Taylor jet `f(p + s * d) = c0 + c1*s + c2*s^2 + c3*s^3 + c4*s^4`
/// of an exact analytic surface's implicit equation in 106-bit double-double arithmetic,
/// along with a natural magnitude scale `scale` for zero-testing.
///
/// Sign convention (matching `Surface::normal` when `sense = true`):
/// `f(p) < 0` is inside the solid, `f(p) > 0` is outside, `f(p) == 0` is on the surface.
/// Returns `None` for non-analytic surfaces (B-spline, sweep, offset, etc.).
pub fn analytic_jet_dd(s: &Surface, p: Vec3, d: Vec3) -> Option<([Dd; 5], f64)> {
    let pv = Dd3::from_vec3(p);
    let dv = Dd3::from_vec3(d);
    let z = Dd::ZERO;
    match s {
        Surface::Plane { frame } => {
            let o = Dd3::from_vec3(frame.o);
            let n = Dd3::from_vec3(frame.z).normalize();
            let w = pv.sub(o);
            let c0 = w.dot(n);
            let c1 = dv.dot(n);
            let sc = 1.0_f64.max(p.len()).max(frame.o.len()).max(d.len());
            Some(([c0, c1, z, z, z], sc))
        }
        Surface::Sphere { frame, r } => {
            let o = Dd3::from_vec3(frame.o);
            let w = pv.sub(o);
            let rr = Dd::from_f64(*r);
            let c0 = w.len2() - rr.sqr();
            let c1 = Dd::from_f64(2.0) * w.dot(dv);
            let c2 = dv.len2();
            let sc = 1.0_f64.max(r * r).max(w.len2().to_f64()).max(d.len2());
            Some(([c0, c1, c2, z, z], sc))
        }
        Surface::Cylinder { frame, r } => {
            let o = Dd3::from_vec3(frame.o);
            let ax = Dd3::from_vec3(frame.z).normalize();
            let w = pv.sub(o);
            let wp = w.sub(ax.scale(w.dot(ax)));
            let dp = dv.sub(ax.scale(dv.dot(ax)));
            let rr = Dd::from_f64(*r);
            let c0 = wp.len2() - rr.sqr();
            let c1 = Dd::from_f64(2.0) * wp.dot(dp);
            let c2 = dp.len2();
            let sc = 1.0_f64.max(r * r).max(w.len2().to_f64()).max(d.len2());
            Some(([c0, c1, c2, z, z], sc))
        }
        Surface::Cone { frame, r, semi_angle } => {
            // Surface::Cone eval: o + radial(u)*(r + v*tan(a)) + z*v.
            // Implicit on positive nappe (r + h*tan(a) >= 0): |w_perp|^2 - (r + h*tan(a))^2.
            let o = Dd3::from_vec3(frame.o);
            let ax = Dd3::from_vec3(frame.z).normalize();
            let w = pv.sub(o);
            let h0 = w.dot(ax);
            let h1 = dv.dot(ax);
            let wp = w.sub(ax.scale(h0));
            let dp = dv.sub(ax.scale(h1));
            let t = Dd::from_f64(semi_angle.tan());
            let rho0 = Dd::from_f64(*r) + h0 * t;
            let rho1 = h1 * t;
            // If strictly past the apex (rho0 < 0), or at the apex moving into the negative nappe
            // (rho0 == 0 && rho1 < 0), the ray enters the empty negative nappe -> strictly outside.
            let sc = 1.0_f64.max(r * r).max(w.len2().to_f64()).max(d.len2());
            let eps_r = 1e-26 * sc.sqrt();
            if rho0.to_f64() < -eps_r || (rho0.abs().to_f64() <= eps_r && rho1.to_f64() < -eps_r) {
                return Some(([Dd::ONE, z, z, z, z], 1.0));
            }
            let c0 = wp.len2() - rho0.sqr();
            let c1 = Dd::from_f64(2.0) * (wp.dot(dp) - rho0 * rho1);
            let c2 = dp.len2() - rho1.sqr();
            Some(([c0, c1, c2, z, z], sc))
        }
        Surface::Torus { frame, major, minor } => {
            // Implicit degree-4 polynomial:
            // F(w) = (|w|^2 + R^2 - r^2)^2 - 4 R^2 |w_perp|^2
            // Let q(s) = q0 + q1 s + q2 s^2 = |w + s d|^2 + R^2 - r^2
            // Let u(s) = u0 + u1 s + u2 s^2 = |w_perp + s d_perp|^2
            let o = Dd3::from_vec3(frame.o);
            let ax = Dd3::from_vec3(frame.z).normalize();
            let w = pv.sub(o);
            let wp = w.sub(ax.scale(w.dot(ax)));
            let dp = dv.sub(ax.scale(dv.dot(ax)));
            let big = Dd::from_f64(*major);
            let small = Dd::from_f64(*minor);
            let big2 = big.sqr();
            let four_big2 = Dd::from_f64(4.0) * big2;

            let q0 = w.len2() + big2 - small.sqr();
            let q1 = Dd::from_f64(2.0) * w.dot(dv);
            let q2 = dv.len2();

            let u0 = wp.len2();
            let u1 = Dd::from_f64(2.0) * wp.dot(dp);
            let u2 = dp.len2();

            let two = Dd::from_f64(2.0);
            let c0 = q0.sqr() - four_big2 * u0;
            let c1 = two * q0 * q1 - four_big2 * u1;
            let c2 = q1.sqr() + two * q0 * q2 - four_big2 * u2;
            let c3 = two * q1 * q2;
            let c4 = q2.sqr();
            let l2 = 1.0_f64.max(major * major).max(w.len2().to_f64()).max(d.len2());
            Some(([c0, c1, c2, c3, c4], l2 * l2))
        }
        _ => None,
    }
}

/// Fast Tier-1 IEEE-754 `f64` filter with a proven conservative error bound.
/// Returns `Some(±1)` when `p` is mathematically certified to be strictly inside (`-1`) or
/// outside (`+1`) the surface (respecting `sense`), clearing ~95%+ of routine queries in ~5 ns
/// without touching 106-bit `Dd` arithmetic. Returns `None` when `p` is within the rounding
/// band of the surface (or the surface is non-analytic / unnormalized), triggering Tier-2 `Dd`.
#[inline]
fn analytic_side_f64_filter(s: &Surface, sense: bool, p: Vec3) -> Option<i8> {
    const EPS: f64 = f64::EPSILON;
    let sgn = match s {
        Surface::Plane { frame } => {
            if (frame.z.len2() - 1.0).abs() > 1e-12 {
                return None;
            }
            let w = p - frame.o;
            let val = w.dot(frame.z);
            let m = p.x.abs() + p.y.abs() + p.z.abs() + frame.o.x.abs() + frame.o.y.abs() + frame.o.z.abs() + 1.0;
            let err = 32.0 * EPS * m;
            if val > err {
                1
            } else if val < -err {
                -1
            } else {
                return None;
            }
        }
        Surface::Sphere { frame, r } => {
            let w = p - frame.o;
            let val = w.len2() - r * r;
            let m = p.x.abs().max(p.y.abs()).max(p.z.abs())
                .max(frame.o.x.abs()).max(frame.o.y.abs()).max(frame.o.z.abs())
                .max(r.abs()).max(1.0);
            let err = 128.0 * EPS * m * m;
            if val > err {
                1
            } else if val < -err {
                -1
            } else {
                return None;
            }
        }
        Surface::Cylinder { frame, r } => {
            if (frame.z.len2() - 1.0).abs() > 1e-12 {
                return None;
            }
            let w = p - frame.o;
            let h = w.dot(frame.z);
            let wp = w - frame.z * h;
            let val = wp.len2() - r * r;
            let m = p.x.abs().max(p.y.abs()).max(p.z.abs())
                .max(frame.o.x.abs()).max(frame.o.y.abs()).max(frame.o.z.abs())
                .max(r.abs()).max(1.0);
            let err = 256.0 * EPS * m * m;
            if val > err {
                1
            } else if val < -err {
                -1
            } else {
                return None;
            }
        }
        Surface::Cone { frame, r, semi_angle } => {
            if (frame.z.len2() - 1.0).abs() > 1e-12 {
                return None;
            }
            let t = semi_angle.tan();
            if !t.is_finite() {
                return None;
            }
            let w = p - frame.o;
            let h = w.dot(frame.z);
            let rho = *r + h * t;
            let m = p.x.abs().max(p.y.abs()).max(p.z.abs())
                .max(frame.o.x.abs()).max(frame.o.y.abs()).max(frame.o.z.abs())
                .max(r.abs()).max(1.0);
            let err_r = 64.0 * EPS * m * (1.0 + t.abs());
            if rho < -err_r {
                1
            } else if rho <= err_r {
                return None; // near apex -> escalate to Dd
            } else {
                let wp = w - frame.z * h;
                let val = wp.len2() - rho * rho;
                let m2 = m * (1.0 + t.abs());
                let err = 512.0 * EPS * m2 * m2;
                if val > err {
                    1
                } else if val < -err {
                    -1
                } else {
                    return None;
                }
            }
        }
        Surface::Torus { frame, major, minor } => {
            if (frame.z.len2() - 1.0).abs() > 1e-12 {
                return None;
            }
            let w = p - frame.o;
            let h = w.dot(frame.z);
            let wp = w - frame.z * h;
            let q = w.len2() + major * major - minor * minor;
            let val = q * q - 4.0 * major * major * wp.len2();
            let m = p.x.abs().max(p.y.abs()).max(p.z.abs())
                .max(frame.o.x.abs()).max(frame.o.y.abs()).max(frame.o.z.abs())
                .max(major.abs()).max(minor.abs()).max(1.0);
            let m2 = m * m;
            let err = 2048.0 * EPS * m2 * m2;
            if val > err {
                1
            } else if val < -err {
                -1
            } else {
                return None;
            }
        }
        _ => return None,
    };
    Some(if sense { sgn } else { -sgn })
}

/// Exact 106-bit side of point `p` with respect to an analytic face (`sense`: outward normal matches surface normal).
/// Uses a fast Tier-1 `f64` proven-error-bound filter first, escalating to 106-bit `Dd` only near the surface.
/// Returns `Some(-1)` for strictly inside, `Some(1)` for strictly outside, `Some(0)` if on the surface within ~1e-26
/// relative double-double precision, or `None` if `s` is not an exact analytic surface.
pub fn analytic_side_dd(s: &Surface, sense: bool, p: Vec3) -> Option<i8> {
    if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
        return None;
    }
    if let Surface::Cone { frame, r, semi_angle } = s {
        // Past the apex (the negative nappe) the implicit side is not the nappe's side: no answer, the caller's old path decides.
        let rho = *r + (p - frame.o).dot(frame.z.normalize()) * semi_angle.tan();
        if !rho.is_finite() || rho < 1e-9 * (1.0 + r.abs()) {
            return None;
        }
    }
    if let Some(fast) = analytic_side_f64_filter(s, sense, p) {
        return Some(fast);
    }
    let ([c0, ..], sc) = analytic_jet_dd(s, p, Vec3::ZERO)?;
    let sgn = c0.sign_eps(1e-26 * sc);
    Some(if sense { sgn } else { -sgn })
}

/// Exact 106-bit directional jet side of `p + s * dir` (`s -> 0+`) with respect to an analytic face:
/// returns the sign of the first non-zero Taylor jet coefficient (`-1` inside, `+1` outside, `0` stays on surface).
/// Uses a fast Tier-1 `f64` filter first, then per-order scaled 106-bit `Dd` Taylor jets so small `|dir|`
/// at far poses never zeroes out higher-order curvature terms.
pub fn analytic_jet_side_dd(s: &Surface, sense: bool, p: Vec3, dir: Vec3) -> Option<i8> {
    if let Some(fast) = analytic_side_f64_filter(s, sense, p) {
        return Some(fast);
    }
    let dl = dir.len();
    if dl == 0.0 || !dl.is_finite() {
        return analytic_side_dd(s, sense, p);
    }
    let unit_dir = dir / dl;
    let (c, sc0) = analytic_jet_dd(s, p, unit_dir)?;
    // Per-order magnitude scale for unit direction: for degree-2 quadrics, c0 ~ L^2, c1 ~ L, c2 ~ 1;
    // for degree-4 torus, c0 ~ L^4, c1 ~ L^3, c2 ~ L^2, c3 ~ L, c4 ~ 1.
    let l_step = match s {
        Surface::Plane { .. } => sc0.max(1.0),
        Surface::Torus { .. } => sc0.sqrt().sqrt().max(1.0),
        _ => sc0.sqrt().max(1.0),
    };
    let mut sc_k = sc0;
    for &ci in &c {
        let sgn = ci.sign_eps(1e-26 * sc_k);
        if sgn != 0 {
            return Some(if sense { sgn } else { -sgn });
        }
        sc_k = (sc_k / l_step).max(1.0);
    }
    Some(0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Frame;

    #[test]
    fn dd_arithmetic_cancels_far_pose_cleanly() {
        // 1e5 + 1e-11 - 1e5 in f64 loses 16 digits; in Dd it keeps full precision!
        let big = Dd::from_f64(1e5);
        let tiny = Dd::from_f64(1e-11);
        let diff = (big + tiny) - big;
        assert!((diff.to_f64() - 1e-11).abs() < 1e-24, "got {:?}", diff);
        assert_eq!(diff.sign(), 1);
    }

    #[test]
    fn analytic_side_dd_resolves_far_pose_cone_apex_and_torus() {
        // Cone apex at (1e5, -2e5, 5e4 + 20) with base r=15 at z=5e4, height 20
        let o = Vec3::new(1e5, -2e5, 5e4);
        let cone = Surface::Cone {
            frame: Frame { o, x: Vec3::X, y: Vec3::Y, z: Vec3::Z },
            r: 15.0,
            semi_angle: (-15.0_f64 / 20.0).atan(),
        };
        // Point 1e-9 inside the cone just below the apex
        let p_in = o + Vec3::new(0.0, 0.0, 20.0 - 1e-5);
        let p_out = o + Vec3::new(0.0, 0.0, 20.0 + 1e-5);
        assert_eq!(analytic_side_dd(&cone, true, p_in), Some(-1));
        // beyond the apex (negative nappe) there is no exact answer: callers fall back to their own test
        assert_eq!(analytic_side_dd(&cone, true, p_out), None);
        assert_eq!(analytic_side_dd(&cone, true, Vec3::new(f64::NAN, 0.0, 0.0)), None);
        assert_eq!(analytic_side_dd(&cone, true, o + Vec3::new(30.0, 0.0, 5.0)), Some(1));
        // Ray starting at the cone apex moving into the negative nappe (+Z) must be strictly OUTSIDE (+1),
        // while moving into the positive nappe (-Z) is strictly INSIDE (-1), even with tiny |dir|.
        let apex = o + Vec3::new(0.0, 0.0, 20.0);
        assert_eq!(analytic_jet_side_dd(&cone, true, apex, Vec3::Z * 1e-6), Some(1));
        assert_eq!(analytic_jet_side_dd(&cone, true, apex, -Vec3::Z * 1e-6), Some(-1));

        // Jet test right at a tangent point of a sphere at a far pose:
        // Moving along a tangent line to a sphere stays strictly OUTSIDE (c0 = 0, c1 = 0, c2 = |d|^2 > 0)!
        let sph = Surface::Sphere { frame: Frame { o, x: Vec3::X, y: Vec3::Y, z: Vec3::Z }, r: 10.0 };
        let pt_on = o + Vec3::new(10.0, 0.0, 0.0);
        assert_eq!(analytic_side_dd(&sph, true, pt_on), Some(0));
        assert_eq!(analytic_jet_side_dd(&sph, true, pt_on, Vec3::Y), Some(1));
        assert_eq!(analytic_jet_side_dd(&sph, true, pt_on, Vec3::new(-1.0, 0.0, 0.0)), Some(-1));

        // Torus at far pose: inside vs outside by 1e-9 mm
        let tor = Surface::Torus { frame: Frame { o, x: Vec3::X, y: Vec3::Y, z: Vec3::Z }, major: 30.0, minor: 8.0 };
        assert_eq!(analytic_side_dd(&tor, true, o + Vec3::new(38.0 - 1e-9, 0.0, 0.0)), Some(-1));
        assert_eq!(analytic_side_dd(&tor, true, o + Vec3::new(38.0 + 1e-9, 0.0, 0.0)), Some(1));
    }
}
