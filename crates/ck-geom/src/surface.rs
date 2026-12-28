//! Surfaces: analytic (plane, cylinder, cone, sphere, torus), swept
//! (extrusion, revolution), offset, and B-spline.
//!
//! Evidence:
//! - kernel.strings kind runs `plane cylinder cone sphere torus spline
//!   offset extrusion revolution` (and the same without `spline`).
//! - STEP writer entities: PLANE, CYLINDRICAL_SURFACE, CONICAL_SURFACE
//!   (radius + semi_angle), SPHERICAL_SURFACE, TOROIDAL_SURFACE,
//!   SURFACE_OF_LINEAR_EXTRUSION, SURFACE_OF_REVOLUTION, OFFSET_SURFACE,
//!   B_SPLINE_SURFACE_WITH_KNOTS. Parameterisations are the ISO 10303-42
//!   ones so they map 1:1 onto those entities:
//!   - cylinder σ = C + R(cos u·x + sin u·y) + v·z
//!   - cone     σ = C + (R + v tan α)(cos u·x + sin u·y) + v·z
//!   - sphere   σ = C + R cos v(cos u·x + sin u·y) + R sin v·z
//!   - torus    σ = C + (R + r cos v)(cos u·x + sin u·y) + r sin v·z
//!   - revolution: u = angle about the axis, v = profile parameter
//!   - extrusion:  σ = λ(u) + v·V
//! - oracle-flange.json face kinds: 82 plane, 38 cylinder, 40 cone,
//!   6 torus, 16 spline.
//! - oracle probe (surfaceOffset on an extruded circle R=10, then
//!   `curvatureAt`): the offset face at [12,10,0] reports n=[1,0,0],
//!   k1=1/12, k2=0 - offset of a cylinder R by d is the cylinder R+d
//!   (outward normal kept), so offset second derivatives are pinned by the
//!   adjusted-radius analytic forms.
//!
//! Natural normal = Su × Sv (outward for the analytic closed forms). Face
//! orientation (sense) is a topology concern.
//!
//! Offsets are exact: O = B + d·n with the unit normal's derivatives
//! differentiated from the cross-product field W = Su × Sv (see
//! `derivs2`). This needs third partials of the base (`thirds`); nested
//! offsets collapse to one level because offset surfaces keep the base
//! normals.

use crate::curve::{wrap_angle, Curve};
use crate::nurbs::bsurf::BSplineSurface;
use crate::procsurf::{RollingBall, SweepSurface};
use crate::{Frame, Vec3};
use std::f64::consts::{FRAC_PI_2, TAU};

/// Point + first and second partial derivatives.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SurfDerivs {
    pub p: Vec3,
    pub du: Vec3,
    pub dv: Vec3,
    pub duu: Vec3,
    pub duv: Vec3,
    pub dvv: Vec3,
}

impl SurfDerivs {
    /// Unit normal Su × Sv (zero at degenerate points).
    pub fn normal(&self) -> Vec3 {
        self.du.cross(self.dv).normalize()
    }
}

/// Third partial derivatives ∂³S/∂u³, ∂³S/∂u²∂v, ∂³S/∂u∂v², ∂³S/∂v³.
/// Needed for the analytic derivatives of offset surfaces (the unit
/// normal's second derivatives differentiate the cross-product field, which
/// is genuinely third-order data - no second-order shortcut exists).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SurfThirds {
    pub duuu: Vec3,
    pub duuv: Vec3,
    pub duvv: Vec3,
    pub dvvv: Vec3,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Surface {
    /// σ = o + u·x + v·y, normal z.
    Plane { frame: Frame },
    Cylinder { frame: Frame, r: f64 },
    /// `r` = radius at v = 0, `semi_angle` in radians (STEP CONICAL_SURFACE).
    Cone { frame: Frame, r: f64, semi_angle: f64 },
    Sphere { frame: Frame, r: f64 },
    Torus { frame: Frame, major: f64, minor: f64 },
    /// Profile swept about the axis through `axis_o` along unit `axis`.
    Revolution { profile: Box<Curve>, axis_o: Vec3, axis: Vec3 },
    /// Profile swept along `dir` (magnitude kept: v=1 is one `dir`).
    Extrusion { profile: Box<Curve>, dir: Vec3 },
    BSpline(Box<BSplineSurface>),
    /// Screw (helicoidal) patch `σ(u, v) = o + R(u) (c(v) - o) + rise·u·axis`: the profile `c` carried by a
    /// rotation `u` about the axis through `axis_o` along unit `axis` plus an axial advance `rise` per
    /// radian. Bounded like a B-spline patch: `u` in `urange`, `v` in `vrange` (closest points clamp to it).
    Screw { profile: Box<Curve>, axis_o: Vec3, axis: Vec3, rise: f64, urange: (f64, f64), vrange: (f64, f64) },
    /// σ = base + d·N_base.
    Offset { base: Box<Surface>, dist: f64 },
    /// Procedural: a profile swept along a path (see [`crate::procsurf`]).
    Sweep(Box<SweepSurface>),
    /// Procedural: a rolling-ball blend of two supports (see [`crate::procsurf`]).
    Blend(Box<RollingBall>),
}

const INF: f64 = f64::INFINITY;

/// First-order evaluator of a screw patch along one iso-v line (see [`Surface::screw_vline`]).
#[derive(Debug, Clone, Copy)]
pub struct ScrewVLine {
    w: Vec3,
    c1: Vec3,
    axis: Vec3,
    axis_o: Vec3,
    rise: f64,
}

impl ScrewVLine {
    /// (point, S_u, S_v) at rotation `u`.
    #[inline]
    pub fn eval1(&self, u: f64) -> (Vec3, Vec3, Vec3) {
        let (su, cu) = u.sin_cos();
        let z = self.axis;
        let rot = |w: Vec3| w * cu + z * (z.dot(w) * (1.0 - cu)) + z.cross(w) * su;
        let rot_u = |w: Vec3| w * (-su) + z * (z.dot(w) * su) + z.cross(w) * cu;
        (self.axis_o + rot(self.w) + z * (self.rise * u), rot_u(self.w) + z * self.rise, rot(self.c1))
    }
}

thread_local! {
    static THIRDS_EVALUATIONS: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}

/// How many times [`Surface::thirds`] has run on this thread: a count, independent of the machine's speed, of the third
/// partials evaluated (each a full basis evaluation on a large spline base), for tests that guard against an evaluation
/// that asks for them where it does not need them (an offset's second partials in a volume integrand).
pub fn thirds_evaluations() -> u64 {
    THIRDS_EVALUATIONS.with(|c| c.get())
}

impl Surface {
    /// Content key for memoising pure functions of surfaces: the bits of every field of an analytic surface
    /// (exact), the [`Self::fingerprint`] hash of a B-spline net (its control net is too big to copy per query).
    pub fn push_key(&self, out: &mut Vec<u64>) {
        use crate::curve::{push_frame, push_vec3};
        match self {
            Surface::Plane { frame } => {
                out.push(11);
                push_frame(out, frame);
            }
            Surface::Cylinder { frame, r } => {
                out.push(12);
                push_frame(out, frame);
                out.push(r.to_bits());
            }
            Surface::Cone { frame, r, semi_angle } => {
                out.push(13);
                push_frame(out, frame);
                out.extend([r.to_bits(), semi_angle.to_bits()]);
            }
            Surface::Sphere { frame, r } => {
                out.push(14);
                push_frame(out, frame);
                out.push(r.to_bits());
            }
            Surface::Torus { frame, major, minor } => {
                out.push(15);
                push_frame(out, frame);
                out.extend([major.to_bits(), minor.to_bits()]);
            }
            Surface::Revolution { profile, axis_o, axis } => {
                out.push(16);
                profile.push_key(out);
                push_vec3(out, *axis_o);
                push_vec3(out, *axis);
            }
            Surface::Extrusion { profile, dir } => {
                out.push(17);
                profile.push_key(out);
                push_vec3(out, *dir);
            }
            Surface::BSpline(b) => out.extend([18, b.fingerprint()]),
            Surface::Screw { profile, axis_o, axis, rise, urange, vrange } => {
                out.push(19);
                profile.push_key(out);
                push_vec3(out, *axis_o);
                push_vec3(out, *axis);
                out.extend([rise.to_bits(), urange.0.to_bits(), urange.1.to_bits(), vrange.0.to_bits(), vrange.1.to_bits()]);
            }
            Surface::Offset { base, dist } => {
                out.push(20);
                base.push_key(out);
                out.push(dist.to_bits());
            }
            Surface::Sweep(_) | Surface::Blend(_) => {
                crate::procsurf::push_key(self, out);
            }
        }
    }

    /// Hash identifying the surface's geometry (equal surfaces hash equal;
    /// for memoising pure functions of surfaces).
    pub fn fingerprint(&self) -> u64 {
        use std::hash::{Hash, Hasher};
        match self {
            Surface::BSpline(b) => b.fingerprint(),
            Surface::Offset { base, dist } => base.fingerprint().rotate_left(17) ^ dist.to_bits().wrapping_mul(0x9e3779b97f4a7c15),
            other => {
                // the same exact-bit key `push_key` builds, hashed here: `{:?}` of a frame is a
                // few hundred bytes of text per surface-surface pair, and every boolean asks
                let mut key: Vec<u64> = Vec::new();
                other.push_key(&mut key);
                let mut h = std::collections::hash_map::DefaultHasher::new();
                key.hash(&mut h);
                h.finish()
            }
        }
    }

    pub fn plane(o: Vec3, n: Vec3) -> Surface {
        Surface::Plane { frame: crate::frame_from(o, n, crate::any_perp(n)) }
    }

    /// Wire kind string (kernel.strings table).
    /// GUESS: regen face JSON may fold extrusion/revolution/offset into
    /// `spline`; the flange golden contains none of those.
    pub fn kind(&self) -> &'static str {
        match self {
            Surface::Plane { .. } => "plane",
            Surface::Cylinder { .. } => "cylinder",
            Surface::Cone { .. } => "cone",
            Surface::Sphere { .. } => "sphere",
            Surface::Torus { .. } => "torus",
            Surface::Revolution { .. } => "revolution",
            Surface::Extrusion { .. } => "extrusion",
            // procedural patches present as spline faces on the wire, like screw patches
            Surface::BSpline(_) | Surface::Screw { .. } | Surface::Sweep(_) | Surface::Blend(_) => "spline",
            Surface::Offset { .. } => "offset",
        }
    }

    /// The face `planar` flag: true for planes and for geometrically flat
    /// splines / line extrusions / offsets of planes.
    pub fn is_planar(&self, tol: f64) -> bool {
        match self {
            Surface::Plane { .. } => true,
            Surface::Offset { base, .. } => base.is_planar(tol),
            Surface::Extrusion { profile, .. } => matches!(**profile, Curve::Line { .. }),
            Surface::BSpline(s) => points_coplanar(&s.ctrl, tol),
            _ => false,
        }
    }

    /// Evaluator along the iso-v line of a screw patch (the profile is evaluated once): `None` for other
    /// surfaces.
    pub fn screw_vline(&self, v: f64) -> Option<ScrewVLine> {
        // (a surface of revolution is a screw patch of rise 0: face integrals over it evaluate
        // the profile once per iso-v line instead of once per Gauss point)
        let (profile, axis_o, axis, rise) = match self {
            Surface::Screw { profile, axis_o, axis, rise, .. } => (profile, axis_o, axis, *rise),
            Surface::Revolution { profile, axis_o, axis } => (profile, axis_o, axis, 0.0),
            _ => return None,
        };
        let c = profile.derivs(v, 1);
        Some(ScrewVLine { w: c[0] - *axis_o, c1: c[1], axis: *axis, axis_o: *axis_o, rise })
    }

    /// A multi-turn sweep patch (a long multi-span B-spline or a screw of more than ~1.3 turns): global
    /// searches and winding numbers over it are costly, so callers use windowed marching and trust the
    /// nearest-feature test.
    pub fn is_long_sweep(&self) -> bool {
        match self {
            Surface::BSpline(bs) => bs.knots_u.len() > 64,
            Surface::Screw { urange, .. } => urange.1 - urange.0 > 8.0,
            _ => false,
        }
    }

    /// ((u0,u1),(v0,v1)) natural domain (may be infinite).
    pub fn domain(&self) -> ((f64, f64), (f64, f64)) {
        match self {
            Surface::Plane { .. } => ((-INF, INF), (-INF, INF)),
            Surface::Cylinder { .. } | Surface::Cone { .. } => ((0.0, TAU), (-INF, INF)),
            Surface::Sphere { .. } => ((0.0, TAU), (-FRAC_PI_2, FRAC_PI_2)),
            Surface::Torus { .. } => ((0.0, TAU), (0.0, TAU)),
            Surface::Revolution { profile, .. } => ((0.0, TAU), profile.range()),
            Surface::Extrusion { profile, .. } => (profile.range(), (-INF, INF)),
            Surface::BSpline(s) => s.domain(),
            Surface::Screw { urange, vrange, .. } => (*urange, *vrange),
            Surface::Offset { base, .. } => base.domain(),
            Surface::Sweep(w) => (w.urange, w.vrange),
            Surface::Blend(b) => (b.urange, (0.0, 1.0)),
        }
    }

    /// Whether `v` lies past the axis of a torus (a tube wider than its ring, the part of it across the axis: an arc turned
    /// about an axis that lies between it and its centre). [`Self::normal`] points away from the tube's centre there as
    /// elsewhere, but u runs the other way round: `Su x Sv` is against it, and what turns one way in (u, v) turns the
    /// other way in space.
    pub fn past_axis(&self, v: f64) -> bool {
        matches!(self, Surface::Torus { major, minor, .. } if major + minor * v.cos() < 0.0)
    }

    /// Is `(u, v)` a pole of a u-periodic surface (sphere pole, cone apex): the
    /// whole iso-v circle collapses to a point within `1e-5` relative (sketch
    /// noise leaves seam parameters a few 1e-6 rad short of the exact pole).
    pub fn is_pole(&self, u: f64, v: f64) -> bool {
        let Some(per) = self.periods().0 else { return false };
        if self.surely_off_pole(u, v) {
            return false;
        }
        let (a, b) = (self.eval(u, v), self.eval(u + 0.5 * per, v));
        // Relative to the surface's own frame, not the world origin: a cylinder of radius 0.5 at 2e5 from the origin had
        // every point within 1e-5 of |a| = 2.2 of its opposite, so all of it passed for a pole, its uv loops collapsed onto
        // the seam and a union with another such cylinder came out as the two side by side. (Never looser than before.)
        let own = match self {
            Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } | Surface::Sphere { frame, .. } | Surface::Torus { frame, .. } => (a - frame.o).len(),
            _ => a.len(),
        };
        let tol = if matches!(self, Surface::Cone { .. }) { 1e-8 } else { 1e-5 };
        a.dist(b) <= tol * (1.0 + own.min(a.len()))
    }

    /// A cheap sufficient condition for [`Surface::is_pole`] to be false on a cylinder, cone, sphere or torus, without its two
    /// evaluations: their distance is `2 |rho|` (rho: the iso-v circle's radius) times at least the smallest singular value of the
    /// frame's (x, y) pair, and |a| is at most |o| + |rho| s_max + |h| |z| (h: the height along the axis). When that lower bound
    /// clears twice the pole test's threshold, with a margin far above any rounding of the two evaluations, the test is false.
    /// Anything else (another surface, a large or non-finite parameter, a margin that is not clear) answers `false` here and the
    /// caller makes the exact test, so the answer of `is_pole` is unchanged.
    fn surely_off_pole(&self, u: f64, v: f64) -> bool {
        let (frame, rho, h) = match self {
            Surface::Cylinder { frame, r } => (frame, *r, v),
            Surface::Cone { frame, r, semi_angle } => (frame, r + v * semi_angle.tan(), v),
            Surface::Sphere { frame, r } => (frame, r * v.cos(), r * v.sin()),
            Surface::Torus { frame, major, minor } => (frame, major + minor * v.cos(), minor * v.sin()),
            _ => return false,
        };
        if !(u.abs() < 1e6) {
            return false;
        }
        let (g11, g22, g12) = (frame.x.dot(frame.x), frame.y.dot(frame.y), frame.x.dot(frame.y));
        let (mean, dev) = (0.5 * (g11 + g22), (0.25 * (g11 - g22) * (g11 - g22) + g12 * g12).sqrt());
        let (s_min, s_max) = ((mean - dev).max(0.0).sqrt(), (mean + dev).sqrt());
        let reach = frame.o.len() + rho.abs() * s_max + h.abs() * frame.z.len();
        // the true distance is 2 |rho| s_min |sin(d / 2)| with d the rounded half period (|sin| > 0.999 for |u| < 1e6); the
        // evaluations are off by a few ulps of `reach` at most
        let low = 2.0 * rho.abs() * s_min * 0.999 - 1e-12 * reach;
        low > 2.0 * 1e-5 * (1.0 + 2.0 * reach)
    }

    /// Periods in (u, v).
    pub fn periods(&self) -> (Option<f64>, Option<f64>) {
        match self {
            Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } => {
                (Some(TAU), None)
            }
            Surface::Revolution { profile, .. } => (Some(TAU), profile.period()),
            Surface::Torus { .. } => (Some(TAU), Some(TAU)),
            Surface::Extrusion { profile, .. } => (profile.period(), None),
            Surface::Offset { base, .. } => base.periods(),
            _ => (None, None),
        }
    }

    pub fn eval(&self, u: f64, v: f64) -> Vec3 {
        ck_core::budget::count_eval();
        match self {
            Surface::Plane { frame } => frame.o + frame.x * u + frame.y * v,
            Surface::Cylinder { frame, r } => frame.o + radial(frame, u) * *r + frame.z * v,
            Surface::Cone { frame, r, semi_angle } => {
                frame.o + radial(frame, u) * (r + v * semi_angle.tan()) + frame.z * v
            }
            Surface::Sphere { frame, r } => frame.o + radial(frame, u) * (r * v.cos()) + frame.z * (r * v.sin()),
            Surface::Torus { frame, major, minor } => {
                frame.o + radial(frame, u) * (major + minor * v.cos()) + frame.z * (minor * v.sin())
            }
            Surface::BSpline(s) => s.eval(u, v),
            Surface::Screw { profile, axis_o, axis, rise, .. } => {
                let (su, cu) = u.sin_cos();
                let w = profile.eval(v) - *axis_o;
                *axis_o + w * cu + *axis * (axis.dot(w) * (1.0 - cu) + rise * u) + axis.cross(w) * su
            }
            Surface::Sweep(w) => w.eval(u, v),
            Surface::Blend(b) => b.eval(u, v),
            _ => self.derivs2(u, v).p,
        }
    }

    /// Points on the grid `us x vs`, row-major (`i * vs.len() + j`); each is
    /// bit-identical to `eval(us[i], vs[j])` (splines share their basis work).
    pub fn eval_grid(&self, us: &[f64], vs: &[f64]) -> Vec<Vec3> {
        match self {
            Surface::BSpline(s) => s.eval_grid(us, vs),
            _ => us.iter().flat_map(|&u| vs.iter().map(move |&v| self.eval(u, v))).collect(),
        }
    }

    /// Point + first/second partials.
    /// `derivs2` for a caller that reads only the point and the first partials: those three are `derivs2`'s
    /// bit for bit (the second partials are left zero where the first-order evaluation is cheaper: spline
    /// surfaces, and extrusions and revolutions of a line or spline profile).
    pub fn derivs1(&self, u: f64, v: f64) -> SurfDerivs {
        match self {
            Surface::Plane { frame } => {
                ck_core::budget::count_eval();
                return SurfDerivs {
                    p: frame.o + frame.x * u + frame.y * v,
                    du: frame.x,
                    dv: frame.y,
                    ..Default::default()
                };
            }
            Surface::Cylinder { frame, r } => {
                ck_core::budget::count_eval();
                let (su, cu) = u.sin_cos();
                let rad = frame.x * cu + frame.y * su;
                let tan = frame.x * (-su) + frame.y * cu;
                return SurfDerivs {
                    p: frame.o + rad * *r + frame.z * v,
                    du: tan * *r,
                    dv: frame.z,
                    ..Default::default()
                };
            }
            Surface::Cone { frame, r, semi_angle } => {
                ck_core::budget::count_eval();
                let (su, cu) = u.sin_cos();
                let rad = frame.x * cu + frame.y * su;
                let tan = frame.x * (-su) + frame.y * cu;
                let t = semi_angle.tan();
                let rho = r + v * t;
                return SurfDerivs {
                    p: frame.o + rad * rho + frame.z * v,
                    du: tan * rho,
                    dv: rad * t + frame.z,
                    ..Default::default()
                };
            }
            Surface::Sphere { frame, r } => {
                ck_core::budget::count_eval();
                let (su, cu) = u.sin_cos();
                let rad = frame.x * cu + frame.y * su;
                let tan = frame.x * (-su) + frame.y * cu;
                let (sv, cv) = v.sin_cos();
                return SurfDerivs {
                    p: frame.o + rad * (r * cv) + frame.z * (r * sv),
                    du: tan * (r * cv),
                    dv: rad * (-r * sv) + frame.z * (r * cv),
                    ..Default::default()
                };
            }
            Surface::Torus { frame, major, minor } => {
                ck_core::budget::count_eval();
                let (su, cu) = u.sin_cos();
                let rad = frame.x * cu + frame.y * su;
                let tan = frame.x * (-su) + frame.y * cu;
                let (sv, cv) = v.sin_cos();
                let rho = major + minor * cv;
                return SurfDerivs {
                    p: frame.o + rad * rho + frame.z * (minor * sv),
                    du: tan * rho,
                    dv: rad * (-minor * sv) + frame.z * (minor * cv),
                    ..Default::default()
                };
            }
            Surface::BSpline(b) => {
                ck_core::budget::count_eval();
                if let Some((p, du, dv)) = b.derivs1_nr(u, v) {
                    return SurfDerivs { p, du, dv, ..Default::default() };
                }
            }
            Surface::Extrusion { profile, dir } if matches!(**profile, Curve::Line { .. } | Curve::BSpline(_) | Curve::Circle { .. } | Curve::Ellipse { .. }) => {
                ck_core::budget::count_eval();
                let c = profile.derivs1_arr(u);
                return SurfDerivs { p: c[0] + *dir * v, du: c[1], dv: *dir, ..Default::default() };
            }
            Surface::Revolution { profile, axis_o, axis } if matches!(**profile, Curve::Line { .. } | Curve::BSpline(_) | Curve::Circle { .. } | Curve::Ellipse { .. }) => {
                ck_core::budget::count_eval();
                let c = profile.derivs1_arr(v);
                let (su, cu) = u.sin_cos();
                let z = *axis;
                let w = c[0] - *axis_o;
                let w_par = z * z.dot(w);
                let w_perp = w - w_par;
                let w_cross = z.cross(w);
                let rw_perp = w_perp * cu + w_cross * su;
                let d1 = c[1];
                let d1_par = z * z.dot(d1);
                let d1_perp = d1 - d1_par;
                return SurfDerivs {
                    p: *axis_o + w_par + rw_perp,
                    du: w_perp * (-su) + w_cross * cu,
                    dv: d1_par + d1_perp * cu + z.cross(d1) * su,
                    ..Default::default()
                };
            }
            Surface::Screw { profile, axis_o, axis, rise, .. } if matches!(**profile, Curve::Line { .. } | Curve::BSpline(_) | Curve::Circle { .. } | Curve::Ellipse { .. }) => {
                ck_core::budget::count_eval();
                let c = profile.derivs1_arr(v);
                let (su, cu) = u.sin_cos();
                let z = *axis;
                let w = c[0] - *axis_o;
                let w_par = z * z.dot(w);
                let w_perp = w - w_par;
                let w_cross = z.cross(w);
                let rw_perp = w_perp * cu + w_cross * su;
                let d1 = c[1];
                let d1_par = z * z.dot(d1);
                let d1_perp = d1 - d1_par;
                return SurfDerivs {
                    p: *axis_o + w_par + rw_perp + z * (rise * u),
                    du: w_perp * (-su) + w_cross * cu + z * *rise,
                    dv: d1_par + d1_perp * cu + z.cross(d1) * su,
                    ..Default::default()
                };
            }
            Surface::Offset { base, dist } => {
                ck_core::budget::count_eval();
                let (b0, d0) = offset_collapse(base);
                let d = *dist + d0;
                let b = b0.derivs2(u, v);
                let w0 = b.du.cross(b.dv);
                let w2 = w0.len2();
                if w2 <= 1e-300 {
                    return offset_fd(b0, u, v, d);
                }
                let w = w2.sqrt();
                let n = w0 / w;
                let wu = b.duu.cross(b.dv) + b.du.cross(b.duv);
                let wv = b.duv.cross(b.dv) + b.du.cross(b.dvv);
                let (su, sv) = (w0.dot(wu) / w, w0.dot(wv) / w);
                let nu = (wu - n * su) / w;
                let nv = (wv - n * sv) / w;
                return SurfDerivs {
                    p: b.p + n * d,
                    du: b.du + nu * d,
                    dv: b.dv + nv * d,
                    ..Default::default()
                };
            }
            _ => {}
        }
        self.derivs2(u, v)
    }

    pub fn derivs2(&self, u: f64, v: f64) -> SurfDerivs {
        ck_core::budget::count_eval();
        match self {
            Surface::Plane { frame } => SurfDerivs {
                p: frame.o + frame.x * u + frame.y * v,
                du: frame.x,
                dv: frame.y,
                ..Default::default()
            },
            Surface::Cylinder { frame, r } => {
                let (su, cu) = u.sin_cos();
                let rad = frame.x * cu + frame.y * su;
                let tan = frame.x * (-su) + frame.y * cu;
                SurfDerivs {
                    p: frame.o + rad * *r + frame.z * v,
                    du: tan * *r,
                    dv: frame.z,
                    duu: -rad * *r,
                    ..Default::default()
                }
            }
            Surface::Cone { frame, r, semi_angle } => {
                let (su, cu) = u.sin_cos();
                let rad = frame.x * cu + frame.y * su;
                let tan = frame.x * (-su) + frame.y * cu;
                let t = semi_angle.tan();
                let rho = r + v * t;
                SurfDerivs {
                    p: frame.o + rad * rho + frame.z * v,
                    du: tan * rho,
                    dv: rad * t + frame.z,
                    duu: -rad * rho,
                    duv: tan * t,
                    dvv: Vec3::ZERO,
                }
            }
            Surface::Sphere { frame, r } => {
                let (su, cu) = u.sin_cos();
                let rad = frame.x * cu + frame.y * su;
                let tan = frame.x * (-su) + frame.y * cu;
                let (sv, cv) = v.sin_cos();
                SurfDerivs {
                    p: frame.o + rad * (r * cv) + frame.z * (r * sv),
                    du: tan * (r * cv),
                    dv: rad * (-r * sv) + frame.z * (r * cv),
                    duu: rad * (-r * cv),
                    duv: tan * (-r * sv),
                    dvv: rad * (-r * cv) + frame.z * (-r * sv),
                }
            }
            Surface::Torus { frame, major, minor } => {
                let (su, cu) = u.sin_cos();
                let rad = frame.x * cu + frame.y * su;
                let tan = frame.x * (-su) + frame.y * cu;
                let (sv, cv) = v.sin_cos();
                let rho = major + minor * cv;
                SurfDerivs {
                    p: frame.o + rad * rho + frame.z * (minor * sv),
                    du: tan * rho,
                    dv: rad * (-minor * sv) + frame.z * (minor * cv),
                    duu: -rad * rho,
                    duv: tan * (-minor * sv),
                    dvv: rad * (-minor * cv) + frame.z * (-minor * sv),
                }
            }
            Surface::Revolution { profile, axis_o, axis } => {
                let c = profile.derivs2_arr(v);
                let (su, cu) = u.sin_cos();
                let z = *axis;
                let w = c[0] - *axis_o;
                let w_par = z * z.dot(w);
                let w_perp = w - w_par;
                let w_cross = z.cross(w);
                let rw_perp = w_perp * cu + w_cross * su;
                let d1 = c[1];
                let d1_par = z * z.dot(d1);
                let d1_perp = d1 - d1_par;
                let d1_cross = z.cross(d1);
                let d2 = c[2];
                let d2_par = z * z.dot(d2);
                SurfDerivs {
                    p: *axis_o + w_par + rw_perp,
                    du: w_perp * (-su) + w_cross * cu,
                    dv: d1_par + d1_perp * cu + d1_cross * su,
                    duu: -rw_perp,
                    duv: d1_perp * (-su) + d1_cross * cu,
                    dvv: d2_par + (d2 - d2_par) * cu + z.cross(d2) * su,
                }
            }
            Surface::Screw { profile, axis_o, axis, rise, .. } => {
                let c = profile.derivs2_arr(v);
                let (su, cu) = u.sin_cos();
                let z = *axis;
                let w = c[0] - *axis_o;
                let w_par = z * z.dot(w);
                let w_perp = w - w_par;
                let w_cross = z.cross(w);
                let rw_perp = w_perp * cu + w_cross * su;
                let d1 = c[1];
                let d1_par = z * z.dot(d1);
                let d1_perp = d1 - d1_par;
                let d1_cross = z.cross(d1);
                let d2 = c[2];
                let d2_par = z * z.dot(d2);
                SurfDerivs {
                    p: *axis_o + w_par + rw_perp + z * (rise * u),
                    du: w_perp * (-su) + w_cross * cu + z * *rise,
                    dv: d1_par + d1_perp * cu + d1_cross * su,
                    duu: -rw_perp,
                    duv: d1_perp * (-su) + d1_cross * cu,
                    dvv: d2_par + (d2 - d2_par) * cu + z.cross(d2) * su,
                }
            }
            Surface::Extrusion { profile, dir } => {
                let c = profile.derivs2_arr(u);
                SurfDerivs { p: c[0] + *dir * v, du: c[1], dv: *dir, duu: c[2], ..Default::default() }
            }
            Surface::BSpline(s) => s.derivs2(u, v),
            Surface::Offset { base, dist } => {
                // Analytic: O = B + d·n with n = W/w, W = Bu × Bv. The
                // normal's derivatives differentiate the cross-product field
                // (only base 2nd/3rd partials needed):
                //   n_u = (W_u − α W)/w, n_uu = (W_uu − 2αW_u + (2α² − β)W)/w
                // with α = w_u/w, β = w_uu/w; likewise for v (and the mixed
                // n_uv = (W_uv − αW_v − γW_u + (2αγ − β_uv)W)/w). Nested
                // offsets collapse: offset surfaces keep the base normals,
                // so offset(offset(B, d1), d2) = offset(B, d1 + d2).
                let (b0, d0) = offset_collapse(base);
                let d = *dist + d0;
                let b = b0.derivs2(u, v);
                let w2 = b.du.cross(b.dv).len2();
                if w2 <= 1e-300 {
                    // degenerate base (apex/pole): keep the finite-difference
                    // normal derivatives of the old fallback
                    return offset_fd(b0, u, v, d);
                }
                let t3 = b0.thirds(u, v);
                let w0 = b.du.cross(b.dv);
                let w = w2.sqrt();
                let n = w0 / w;
                let wu = b.duu.cross(b.dv) + b.du.cross(b.duv);
                let wv = b.duv.cross(b.dv) + b.du.cross(b.dvv);
                let (su, sv) = (w0.dot(wu) / w, w0.dot(wv) / w);
                let nu = (wu - n * su) / w;
                let nv = (wv - n * sv) / w;
                let wuu = t3.duuu.cross(b.dv) + b.duu.cross(b.duv) * 2.0 + b.du.cross(t3.duuv);
                let wuv = t3.duuv.cross(b.dv) + b.duu.cross(b.dvv) + b.du.cross(t3.duvv);
                let wvv = t3.duvv.cross(b.dv) + b.duv.cross(b.dvv) * 2.0 + b.du.cross(t3.dvvv);
                let suu = (wu.dot(wu) + w0.dot(wuu)) / w - su * su / w;
                let suv = (wu.dot(wv) + w0.dot(wuv)) / w - su * sv / w;
                let svv = (wv.dot(wv) + w0.dot(wvv)) / w - sv * sv / w;
                let (a, c) = (su / w, sv / w);
                let nuu = (wuu - wu * (2.0 * a) + w0 * (2.0 * a * a - suu / w)) / w;
                let nuv = (wuv - wu * c - wv * a + w0 * (2.0 * a * c - suv / w)) / w;
                let nvv = (wvv - wv * (2.0 * c) + w0 * (2.0 * c * c - svv / w)) / w;
                SurfDerivs {
                    p: b.p + n * d,
                    du: b.du + nu * d,
                    dv: b.dv + nv * d,
                    duu: b.duu + nuu * d,
                    duv: b.duv + nuv * d,
                    dvv: b.dvv + nvv * d,
                }
            }
            Surface::Sweep(w) => w.derivs2(u, v),
            Surface::Blend(b) => b.derivs2(u, v),
        }
    }

    /// The point and first partials `(p, du, dv)` of [`derivs2`](Self::derivs2), bit for bit, without its second
    /// partials. Only an offset surface differs in cost: its second partials need the base's third partials (a
    /// full basis evaluation per point on a large spline base), its point and first partials only the base's
    /// second ones. The offset branch below is the first half of `derivs2`'s, the very same operations in the
    /// same order (`point_and_partials_matches_derivs2` pins it).
    pub fn point_and_partials(&self, u: f64, v: f64) -> (Vec3, Vec3, Vec3) {
        ck_core::budget::count_eval();
        self.point_and_partials_cached(u, v, &mut Default::default())
    }

    /// [`point_and_partials`](Self::point_and_partials) for a run of evaluations that repeats one parameter (the
    /// Gauss points of an integral along an iso-v line): an offset of a cubic B-spline keeps the span and basis rows of
    /// the last u and v in `cache` ([`BSplineSurface::derivs2_cached`], the same numbers bit for bit). The cache
    /// belongs to this surface only.
    pub fn point_and_partials_cached(&self, u: f64, v: f64, cache: &mut crate::nurbs::bsurf::Basis2Cache) -> (Vec3, Vec3, Vec3) {
        ck_core::budget::count_eval();
        let Surface::Offset { base, dist } = self else {
            let d = self.derivs2(u, v);
            return (d.p, d.du, d.dv);
        };
        let (b0, d0) = offset_collapse(base);
        let d = *dist + d0;
        // (`Surface::derivs2` of a B-spline is the spline's own `derivs2`)
        let b = match b0 {
            Surface::BSpline(s) => s.derivs2_cached(u, v, cache),
            _ => b0.derivs2(u, v),
        };
        let w2 = b.du.cross(b.dv).len2();
        if w2 <= 1e-300 {
            let s = offset_fd(b0, u, v, d);
            return (s.p, s.du, s.dv);
        }
        let w0 = b.du.cross(b.dv);
        let w = w2.sqrt();
        let n = w0 / w;
        let wu = b.duu.cross(b.dv) + b.du.cross(b.duv);
        let wv = b.duv.cross(b.dv) + b.du.cross(b.dvv);
        let (su, sv) = (w0.dot(wu) / w, w0.dot(wv) / w);
        let nu = (wu - n * su) / w;
        let nv = (wv - n * sv) / w;
        (b.p + n * d, b.du + nu * d, b.dv + nv * d)
    }

    /// ∂³ partials. Exact for the analytic surfaces and B-splines; offsets
    /// return finite differences of their analytic second partials (only
    /// reached by direct calls - the offset evaluation itself collapses
    /// nested offsets and uses the base's exact thirds).
    pub fn thirds(&self, u: f64, v: f64) -> SurfThirds {
        ck_core::budget::count_eval();
        THIRDS_EVALUATIONS.with(|c| c.set(c.get() + 1));
        match self {
            Surface::Plane { .. } => SurfThirds::default(),
            Surface::Cylinder { frame, r } => {
                // Buu = −r·radial, so Buuu = −r·tangential (∂u radial = tang)
                SurfThirds { duuu: tangential(frame, u) * -r, ..Default::default() }
            }
            Surface::Cone { frame, r, semi_angle } => {
                let (rad, tan) = (radial(frame, u), tangential(frame, u));
                let t = semi_angle.tan();
                SurfThirds { duuu: tan * -(r + v * t), duuv: rad * -t, ..Default::default() }
            }
            Surface::Sphere { frame, r } => {
                let (rad, tan) = (radial(frame, u), tangential(frame, u));
                let (sv, cv) = v.sin_cos();
                SurfThirds {
                    duuu: tan * -(r * cv),
                    duuv: rad * (r * sv),
                    duvv: tan * -(r * cv),
                    dvvv: rad * (r * sv) + frame.z * -(r * cv),
                }
            }
            Surface::Torus { frame, major, minor } => {
                let (rad, tan) = (radial(frame, u), tangential(frame, u));
                let (sv, cv) = v.sin_cos();
                SurfThirds {
                    duuu: tan * -(major + minor * cv),
                    duuv: rad * (minor * sv),
                    duvv: tan * -(minor * cv),
                    dvvv: rad * (minor * sv) + frame.z * -(minor * cv),
                }
            }
            Surface::Revolution { profile, axis_o, axis } => {
                let c = profile.derivs(v, 3);
                let (su, cu) = u.sin_cos();
                let z = *axis;
                // Rodrigues: R(u)w = w cos u + (z·w) z (1 - cos u) + (z×w) sin u
                let rot = |w: Vec3| w * cu + z * (z.dot(w) * (1.0 - cu)) + z.cross(w) * su;
                let rot_u = |w: Vec3| w * (-su) + z * (z.dot(w) * su) + z.cross(w) * cu;
                let rot_uu = |w: Vec3| w * (-cu) + z * (z.dot(w) * cu) - z.cross(w) * su;
                let w = c[0] - *axis_o;
                // ∂u³ R = −∂u R; the v chain just rotates the profile's
                // derivatives
                SurfThirds {
                    duuu: rot_u(w) * -1.0,
                    duuv: rot_uu(c[1]),
                    duvv: rot_u(c[2]),
                    dvvv: rot(c[3]),
                }
            }
            Surface::Screw { profile, axis_o, axis, .. } => {
                let c = profile.derivs(v, 3);
                let (su, cu) = u.sin_cos();
                let z = *axis;
                let rot = |w: Vec3| w * cu + z * (z.dot(w) * (1.0 - cu)) + z.cross(w) * su;
                let rot_u = |w: Vec3| w * (-su) + z * (z.dot(w) * su) + z.cross(w) * cu;
                let rot_uu = |w: Vec3| w * (-cu) + z * (z.dot(w) * cu) - z.cross(w) * su;
                let w = c[0] - *axis_o;
                SurfThirds { duuu: rot_u(w) * -1.0, duuv: rot_uu(c[1]), duvv: rot_u(c[2]), dvvv: rot(c[3]) }
            }
            Surface::Extrusion { profile, .. } => {
                let c = profile.derivs(u, 3);
                SurfThirds { duuu: c[3], ..Default::default() }
            }
            Surface::BSpline(s) => {
                if let Some(t) = s.thirds_nr(u, v) {
                    return SurfThirds { duuu: t[0], duuv: t[1], duvv: t[2], dvvv: t[3] };
                }
                let skl = s.derivs(u, v, 3);
                SurfThirds { duuu: skl[3][0], duuv: skl[2][1], duvv: skl[1][2], dvvv: skl[0][3] }
            }
            Surface::Offset { .. } | Surface::Sweep(_) | Surface::Blend(_) => {
                let h = 1e-5;
                SurfThirds {
                    duuu: (self.derivs2(u + h, v).duu - self.derivs2(u - h, v).duu) / (2.0 * h),
                    duuv: (self.derivs2(u + h, v).duv - self.derivs2(u - h, v).duv) / (2.0 * h),
                    duvv: (self.derivs2(u, v + h).duv - self.derivs2(u, v - h).duv) / (2.0 * h),
                    dvvv: (self.derivs2(u, v + h).dvv - self.derivs2(u, v - h).dvv) / (2.0 * h),
                }
            }
        }
    }

    /// (Su, Sv)
    pub fn partials(&self, u: f64, v: f64) -> (Vec3, Vec3) {
        let d = self.derivs2(u, v);
        (d.du, d.dv)
    }

    /// Unit natural normal. Handles analytic poles (sphere/cone apex) by
    /// returning the limiting normal.
    pub fn normal(&self, u: f64, v: f64) -> Vec3 {
        match self {
            Surface::Plane { frame } => frame.z,
            Surface::Cylinder { frame, .. } => radial(frame, u),
            Surface::Sphere { frame, .. } => radial(frame, u) * v.cos() + frame.z * v.sin(),
            Surface::Torus { frame, .. } => radial(frame, u) * v.cos() + frame.z * v.sin(),
            Surface::Cone { frame, r, semi_angle } => {
                // Su×Sv = ρ(radial − tan α·z), ρ = R + v tan α: outward
                // from the axis on the ρ > 0 nappe, flipped past the apex.
                let rho = r + v * semi_angle.tan();
                let n = radial(frame, u) * semi_angle.cos() - frame.z * semi_angle.sin();
                if rho < 0.0 {
                    -n
                } else {
                    n
                }
            }
            // offsets keep the base's normal field
            Surface::Offset { base, .. } => offset_collapse(base).0.normal(u, v),
            Surface::BSpline(b) => b.normal(u, v),
            _ => self.derivs2(u, v).normal(),
        }
    }

    /// Parameters of the closest point to `q`.
    pub fn closest_param(&self, q: Vec3) -> (f64, f64) {
        // (deterministic work count: a search on a free-form surface costs more than an analytic projection)
        ck_core::budget::tick(if self.is_analytic_foot() { 1 } else { 8 });
        match self {
            Surface::Plane { frame } => {
                let l = frame.to_local(q);
                (l.x, l.y)
            }
            Surface::Cylinder { frame, .. } => {
                let l = frame.to_local(q);
                (ang(l.x, l.y), l.z)
            }
            Surface::Cone { frame, r, semi_angle } => {
                let l = frame.to_local(q);
                let rho = (l.x * l.x + l.y * l.y).sqrt();
                let t = semi_angle.tan();
                // project (rho, z) onto the generator (r + v t, v)
                let v = ((rho - r) * t + l.z) / (1.0 + t * t);
                (ang(l.x, l.y), v)
            }
            Surface::Sphere { frame, .. } => {
                let l = frame.to_local(q);
                let rho = (l.x * l.x + l.y * l.y).sqrt();
                (ang(l.x, l.y), l.z.atan2(rho))
            }
            Surface::Torus { frame, major, minor } => {
                let l = frame.to_local(q);
                let rho = (l.x * l.x + l.y * l.y).sqrt();
                // a spindle torus (tube wider than the ring) crosses its axis: a point of the inner sheet (the lemon)
                // lies on the tube circle of the half-plane across the axis, at a negative radius there
                if is_spindle(*major, *minor) && spindle_across(rho, l.z, *major, *minor) {
                    return (ang(-l.x, -l.y), wrap_angle(l.z.atan2(-rho - major)));
                }
                (ang(l.x, l.y), wrap_angle(l.z.atan2(rho - major)))
            }
            Surface::BSpline(s) => s.closest_param(q),
            Surface::Screw { .. } => screw_foot(self, q),
            Surface::Offset { base, .. } => base.closest_param(q),
            Surface::Sweep(_) | Surface::Blend(_) => crate::procsurf::closest(self, q),
            Surface::Extrusion { profile, dir } => {
                // exact: project q along dir onto the profile's "base" by
                // minimising over u with v = (q - λ(u))·V/|V|²
                let d2 = dir.len2();
                let (a, b) = finite_range(profile.range(), q, profile);
                let n = 64;
                let mut best = (INF, a, 0.0);
                // the scan samples the profile at the same 65 parameters for every query of a
                // bounded spline profile: memoised per profile (uv polygons of an extruded spline
                // face project thousands of points onto it)
                let pts = extrusion_scan_points(profile, a, b, n);
                for i in 0..=n {
                    let u = a + (b - a) * i as f64 / n as f64;
                    let c = match &pts {
                        Some(p) => p[i],
                        None => profile.eval(u),
                    };
                    let v = (q - c).dot(*dir) / d2;
                    let dd = (c + *dir * v).dist(q);
                    if dd < best.0 {
                        best = (dd, u, v);
                    }
                }
                let dom = self.domain();
                let foot = newton_surface(|u, v| self.derivs2(u, v), q, (best.1, best.2), dom);
                // a closed profile (spline, circle or ellipse): its closing point is both ends of the range, and the scan takes it at the
                // start. The foot of a point just before the closing point (nearer to it than to the last sample
                // before it) is then reached from the end of the range only: from the start the iteration would have
                // to step back past the start of the domain and is held there, at the closing point. So when the scan
                // ends on the closing point the iteration is run from the other end as well, and the nearer foot taken.
                let (p0, pn) = match &pts {
                    Some(p) => (p[0], p[n]),
                    None => (profile.eval(a), profile.eval(b)),
                };
                if (best.1 == a || best.1 == b) && p0.dist(pn) <= 1e-9 * (1.0 + p0.len()) {
                    let other = newton_surface(|u, v| self.derivs2(u, v), q, (if best.1 == a { b } else { a }, best.2), dom);
                    if self.eval(other.0, other.1).dist(q) < self.eval(foot.0, foot.1).dist(q) {
                        return other;
                    }
                }
                foot
            }
            Surface::Revolution { profile, axis_o, axis } => self.revolution_closest(profile, *axis_o, *axis, q, None),
        }
    }

    /// `closest_param` for a surface of revolution with the profile's content hash (`revolution_key`) taken by
    /// the caller, for a loop of queries on one surface: the same answers, bit for bit (`None`: taken per call).
    fn revolution_closest(&self, profile: &Curve, axis_o: Vec3, axis: Vec3, q: Vec3, key: Option<Option<u64>>) -> (f64, f64) {
        let (axis_o, axis) = (&axis_o, &axis);
        if let Some(r) = revolution_foot_keyed(profile, *axis_o, *axis, q, key.unwrap_or_else(|| revolution_key(profile, *axis_o, *axis))) {
            return r;
        }
        let (a, b) = finite_range(profile.range(), q, profile);
        let nu = 36;
        let nv = 48;
        let mut best = (INF, 0.0, a);
        // the profile points once per v (the same values `eval` rotates)
        let ws: Vec<Vec3> = (0..=nv).map(|j| profile.derivs2_arr(a + (b - a) * j as f64 / nv as f64)[0] - *axis_o).collect();
        let z = *axis;
        for i in 0..nu {
            let u = TAU * i as f64 / nu as f64;
            let (su, cu) = u.sin_cos();
            for (j, &w) in ws.iter().enumerate() {
                let v = a + (b - a) * j as f64 / nv as f64;
                // Rodrigues, as in `derivs2`
                let p = *axis_o + (w * cu + z * (z.dot(w) * (1.0 - cu)) + z.cross(w) * su);
                let d = p.dist(q);
                if d < best.0 {
                    best = (d, u, v);
                }
            }
        }
        let _ = (axis_o, axis);
        let ((_, _), (v0, v1)) = self.domain();
        let (u, v) = newton_surface(|u, v| self.derivs2(u, v), q, (best.1, best.2), ((-INF, INF), (v0, v1)));
        (wrap_angle(u), v)
    }

    /// A content hash that [`closest_param_keyed`](Self::closest_param_keyed) can reuse for many points: the
    /// fingerprint of a B-spline surface, the profile hash of a surface of revolution with a spline profile,
    /// `None` for the rest.
    pub fn foot_key(&self) -> Option<u64> {
        match self {
            Surface::BSpline(bs) => Some(bs.fingerprint()),
            Surface::Revolution { profile, axis_o, axis } => revolution_key(profile, *axis_o, *axis),
            _ => None,
        }
    }

    /// [`closest_param`](Self::closest_param) with the [`foot_key`](Self::foot_key) taken by the caller
    /// (`None` = none for this surface): the same answers, bit for bit.
    pub fn closest_param_keyed(&self, q: Vec3, key: Option<u64>) -> (f64, f64) {
        match (self, key) {
            (Surface::BSpline(bs), Some(k)) => {
                ck_core::budget::tick(8);
                bs.closest_param_fp(k, q)
            }
            (Surface::Revolution { profile, axis_o, axis }, Some(_)) => self.revolution_closest(profile, *axis_o, *axis, q, Some(key)),
            _ => self.closest_param(q),
        }
    }

    /// A plane, cylinder, cone, sphere or torus: the closest point is a closed-form projection.
    fn is_analytic_foot(&self) -> bool {
        matches!(self, Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } | Surface::Torus { .. })
    }

    /// (u, v, point)
    pub fn closest_point(&self, q: Vec3) -> (f64, f64, Vec3) {
        let (u, v) = self.closest_param(q);
        (u, v, self.eval(u, v))
    }

    /// A spindle torus has two sheets (the apple outside, the lemon inside) and a face covers only one, so the nearest
    /// point of the whole surface to a point off it may lie on the other. This is the closest point on the sheet that
    /// [`Self::closest_point`] did not take, for a caller to try when the first is not on its face. `None` for every
    /// other surface.
    pub fn closest_point_other_sheet(&self, q: Vec3) -> Option<(f64, f64, Vec3)> {
        let Surface::Torus { frame, major, minor } = self else { return None };
        if !is_spindle(*major, *minor) {
            return None;
        }
        let l = frame.to_local(q);
        let rho = (l.x * l.x + l.y * l.y).sqrt();
        let (u, v) = if spindle_across(rho, l.z, *major, *minor) {
            (ang(l.x, l.y), wrap_angle(l.z.atan2(rho - major)))
        } else {
            (ang(-l.x, -l.y), wrap_angle(l.z.atan2(-rho - major)))
        };
        Some((u, v, self.eval(u, v)))
    }

    /// [`Self::closest_point`] by Newton from the parameter `hint` (cheap
    /// when the hint is near the foot, e.g. the previous station of a
    /// march); falls back to the global search when the Newton foot is not a
    /// stationary point of the distance.
    pub fn closest_point_near(&self, q: Vec3, hint: (f64, f64)) -> (f64, f64, Vec3) {
        self.closest_point_near_fp(q, hint, None)
    }

    /// [`Self::closest_point`] with the B-spline's [`fingerprint`](crate::nurbs::bsurf::BSplineSurface::fingerprint)
    /// taken by the caller (`None`: computed per call, one pass over the control net). Same answers,
    /// bit for bit, for many queries against one big surface.
    pub fn closest_point_fp(&self, q: Vec3, fp: Option<u64>) -> (f64, f64, Vec3) {
        match (self, fp) {
            (Surface::BSpline(bs), Some(fp)) => {
                ck_core::budget::tick(8);
                let (u, v) = bs.closest_param_fp(fp, q);
                (u, v, self.eval(u, v))
            }
            _ => self.closest_point(q),
        }
    }

    /// [`Self::closest_point_near`] with the fingerprint taken by the caller (see [`Self::closest_point_fp`]).
    pub fn closest_point_near_fp(&self, q: Vec3, hint: (f64, f64), fp: Option<u64>) -> (f64, f64, Vec3) {
        ck_core::budget::tick(if self.is_analytic_foot() { 1 } else { 4 });
        if matches!(self, Surface::BSpline(_) | Surface::Revolution { .. } | Surface::Extrusion { .. } | Surface::Screw { .. }) {
            let dom = match self {
                Surface::Revolution { .. } => {
                    let (_, (v0, v1)) = self.domain();
                    ((-INF, INF), (v0, v1))
                }
                _ => self.domain(),
            };
            let (u, v) = newton_surface(|u, v| self.derivs2(u, v), q, hint, dom);
            let s = self.derivs2(u, v);
            let r = s.p - q;
            let (nu, nv) = (s.du.len().max(1e-300), s.dv.len().max(1e-300));
            // stationary only: a Newton foot pinned on the domain boundary may
            // be a local minimum, so that case takes the global search
            if (s.du.dot(r) / nu).abs() < 1e-9 && (s.dv.dot(r) / nv).abs() < 1e-9 {
                let u = if matches!(self, Surface::Revolution { .. }) { wrap_angle(u) } else { u };
                return (u, v, s.p);
            }
        }
        self.closest_point_fp(q, fp)
    }

    /// Distance from `q` to the surface, for a caller that only needs it exactly when it exceeds `ok`:
    /// [`closest_point_near_fp`](Self::closest_point_near_fp)`.2.dist(q)` whenever that Newton foot is a
    /// stationary point or the distance is more than `ok`; else (a foot pinned on the domain boundary that is
    /// within `ok` of `q`) the distance of that foot, an upper bound of the true one that is itself at most
    /// `ok`, in place of the global search that would only confirm it.
    pub fn distance_near_fp(&self, q: Vec3, hint: (f64, f64), fp: Option<u64>, ok: f64) -> f64 {
        if matches!(self, Surface::BSpline(_) | Surface::Revolution { .. } | Surface::Extrusion { .. } | Surface::Screw { .. }) {
            let dom = match self {
                Surface::Revolution { .. } => {
                    let (_, (v0, v1)) = self.domain();
                    ((-INF, INF), (v0, v1))
                }
                _ => self.domain(),
            };
            let (u, v) = newton_surface(|u, v| self.derivs2(u, v), q, hint, dom);
            let s = self.derivs2(u, v);
            let r = s.p - q;
            let (nu, nv) = (s.du.len().max(1e-300), s.dv.len().max(1e-300));
            if (s.du.dot(r) / nu).abs() < 1e-9 && (s.dv.dot(r) / nv).abs() < 1e-9 {
                return s.p.dist(q);
            }
            let d = s.p.dist(q);
            if d <= ok {
                return d;
            }
        }
        self.closest_point_fp(q, fp).2.dist(q)
    }

    /// Distance from `q` to the surface for a caller that only needs it exactly when it exceeds `ok`, and the
    /// parameters of the foot (a hint for the next, nearby query). A B-spline surface is first tried by Newton
    /// from `hint`: a foot within `ok` of `q` proves the distance is at most that, which is all the caller can
    /// tell from the exact value; anything else (and every other surface kind, and no hint) is the global
    /// closest point, so a distance above `ok` is always the exact one.
    pub fn dist_hinted_fp(&self, q: Vec3, hint: Option<(f64, f64)>, fp: Option<u64>, ok: f64) -> (f64, (f64, f64)) {
        if let (Surface::BSpline(_), Some(h)) = (self, hint) {
            let (u, v) = newton_surface(|u, v| self.derivs2(u, v), q, h, self.domain());
            let d = self.eval(u, v).dist(q);
            if d <= ok {
                return (d, (u, v));
            }
        }
        let (u, v, p) = self.closest_point_fp(q, fp);
        (p.dist(q), (u, v))
    }

    /// As [`closest_point_within`](Self::closest_point_within), many queries
    /// against one surface: `prep` is `closest_prep()` of the B-spline (None
    /// for other surfaces).
    pub fn closest_point_within_prep(&self, prep: Option<&crate::nurbs::bsurf::CpPrep>, q: Vec3, maxd: f64) -> Option<(f64, f64, Vec3)> {
        if let (Surface::BSpline(bs), Some(p)) = (self, prep) {
            let (u, v) = bs.closest_param_within_with(p, q, maxd)?;
            return Some((u, v, self.eval(u, v)));
        }
        self.closest_point_within(q, maxd)
    }

    /// [`closest_point`](Self::closest_point), `None` when the surface is
    /// farther than `maxd` from `q` (cheap for long B-spline faces).
    pub fn closest_point_within(&self, q: Vec3, maxd: f64) -> Option<(f64, f64, Vec3)> {
        if let Surface::BSpline(bs) = self {
            let (u, v) = bs.closest_param_within(q, maxd)?;
            return Some((u, v, self.eval(u, v)));
        }
        let r = self.closest_point(q);
        (r.2.dist(q) <= maxd).then_some(r)
    }

    /// Distance from `q` to the (untrimmed) surface.
    pub fn distance(&self, q: Vec3) -> f64 {
        self.closest_point(q).2.dist(q)
    }

    /// Depth of nested definitions (profiles, offset bases).
    pub fn nesting(&self) -> usize {
        match self {
            Surface::Revolution { profile, .. } | Surface::Extrusion { profile, .. } | Surface::Screw { profile, .. } => profile.nesting(),
            Surface::Offset { base, .. } => 1 + base.nesting(),
            Surface::Sweep(w) => 1 + w.profile.nesting().max(w.path.nesting()),
            Surface::Blend(b) => 1 + b.s1.nesting().max(b.s2.nesting()).max(b.spine.nesting()),
            _ => 0,
        }
    }

    /// Map by the affine `f` with linear part `g` (a similarity, scale s =
    /// |g(x)|): frames are carried (axes divided by s) and lengths scaled by s,
    /// with the conventions of the body transform (a mirror turns a screw's
    /// axis and rise). The parameterisation is kept exactly for rigid motions.
    pub fn transform_dyn(&self, f: &dyn Fn(Vec3) -> Vec3, g: &dyn Fn(Vec3) -> Vec3) -> Surface {
        let s = g(Vec3::X).len();
        let det = g(Vec3::X).dot(g(Vec3::Y).cross(g(Vec3::Z)));
        let tf = |fr: &Frame| Frame { o: f(fr.o), x: g(fr.x) / s, y: g(fr.y) / s, z: g(fr.z) / s };
        let tc = |c: &Curve| Box::new(c.transform_dyn(f, g));
        match self {
            Surface::Plane { frame } => Surface::Plane { frame: tf(frame) },
            Surface::Cylinder { frame, r } => Surface::Cylinder { frame: tf(frame), r: r * s },
            Surface::Cone { frame, r, semi_angle } => Surface::Cone { frame: tf(frame), r: r * s, semi_angle: *semi_angle },
            Surface::Sphere { frame, r } => Surface::Sphere { frame: tf(frame), r: r * s },
            Surface::Torus { frame, major, minor } => Surface::Torus { frame: tf(frame), major: major * s, minor: minor * s },
            Surface::Revolution { profile, axis_o, axis } => {
                Surface::Revolution { profile: tc(profile), axis_o: f(*axis_o), axis: g(*axis) / s }
            }
            Surface::Extrusion { profile, dir } => Surface::Extrusion { profile: tc(profile), dir: g(*dir) },
            Surface::BSpline(b) => {
                let mut b = b.clone();
                b.ctrl.iter_mut().for_each(|p| *p = f(*p));
                Surface::BSpline(b)
            }
            Surface::Screw { profile, axis_o, axis, rise, urange, vrange } => {
                let m = det < 0.0;
                Surface::Screw {
                    profile: tc(profile),
                    axis_o: f(*axis_o),
                    axis: if m { -g(*axis) / s } else { g(*axis) / s },
                    rise: if m { -rise * s } else { rise * s },
                    urange: *urange,
                    vrange: *vrange,
                }
            }
            Surface::Offset { base, dist } => Surface::Offset { base: Box::new(base.transform_dyn(f, g)), dist: dist * s },
            Surface::Sweep(_) | Surface::Blend(_) => crate::procsurf::transform(self, f, g).unwrap(),
        }
    }

    /// Is this one of the procedural kinds (sweep, rolling-ball blend)?
    pub fn is_procedural(&self) -> bool {
        matches!(self, Surface::Sweep(_) | Surface::Blend(_))
    }

    /// A B-spline of this surface over `ur × vr` within `tol` and its measured
    /// deviation bound: [`crate::procsurf::certified_nurbs`] for the procedural
    /// kinds, the exact conversion (bound 0) for the others.
    pub fn to_nurbs_within(&self, ur: (f64, f64), vr: (f64, f64), tol: f64) -> Result<(BSplineSurface, f64), String> {
        if self.is_procedural() {
            return crate::procsurf::certified_nurbs(self, ur, vr, tol);
        }
        crate::convert::surface_to_nurbs(self, ur, vr).map(|b| (b, 0.0))
    }

}


#[inline]
fn radial(f: &Frame, u: f64) -> Vec3 {
    let (s, c) = u.sin_cos();
    f.x * c + f.y * s
}
/// A torus whose tube is clearly wider than its ring. A horn torus (the two equal) built far from the origin comes out
/// a rounding error either side of equal, and is not one.
fn is_spindle(major: f64, minor: f64) -> bool {
    minor.abs() > major.abs() * (1.0 + 1e-6)
}

/// Of a spindle torus: whether the tube circle across the axis (signed radius `-rho`) passes nearer the point at radius
/// `rho` and height `z` than the circle on the point's own side.
fn spindle_across(rho: f64, z: f64, major: f64, minor: f64) -> bool {
    let off = |r: f64| ((r - major).hypot(z) - minor.abs()).abs();
    off(-rho) < off(rho)
}

#[inline]
fn tangential(f: &Frame, u: f64) -> Vec3 {
    let (s, c) = u.sin_cos();
    f.x * (-s) + f.y * c
}

/// Nested offsets collapse to one level over a non-offset base: offset
/// surfaces keep the base's normals, so offset(offset(B, d1), d2) =
/// offset(B, d1 + d2).
fn offset_collapse(base: &Surface) -> (&Surface, f64) {
    let mut cur = base;
    let mut d = 0.0;
    while let Surface::Offset { base: b, dist } = cur {
        d += *dist;
        cur = &**b;
    }
    (cur, d)
}

/// Finite-difference fallback for degenerate bases (apex/pole) where the
/// cross-product field vanishes; O(h²), the old behaviour.
fn offset_fd(base: &Surface, u: f64, v: f64, d: f64) -> SurfDerivs {
    let b = base.derivs2(u, v);
    let n = b.normal();
    let h = 1e-6;
    let nu = (base.normal(u + h, v) - base.normal(u - h, v)) / (2.0 * h);
    let nv = (base.normal(u, v + h) - base.normal(u, v - h)) / (2.0 * h);
    let nuu = (base.normal(u + h, v) - n * 2.0 + base.normal(u - h, v)) / (h * h);
    let nvv = (base.normal(u, v + h) - n * 2.0 + base.normal(u, v - h)) / (h * h);
    let nuv = (base.normal(u + h, v + h) - base.normal(u + h, v - h) - base.normal(u - h, v + h)
        + base.normal(u - h, v - h))
        / (4.0 * h * h);
    SurfDerivs {
        p: b.p + n * d,
        du: b.du + nu * d,
        dv: b.dv + nv * d,
        duu: b.duu + nuu * d,
        duv: b.duv + nuv * d,
        dvv: b.dvv + nvv * d,
    }
}
#[inline]
fn ang(x: f64, y: f64) -> f64 {
    if x == 0.0 && y == 0.0 {
        0.0
    } else {
        wrap_angle(y.atan2(x))
    }
}

/// The 65 profile points `profile.eval(a + (b - a) i / n)` of the extrusion foot-point scan, memoised per
/// spline profile and range (the values are exactly what the scan would evaluate itself). `None` for
/// other profiles (their `eval` is cheap) and for ranges that depend on the query.
fn extrusion_scan_points(profile: &Curve, a: f64, b: f64, n: usize) -> Option<std::rc::Rc<Vec<Vec3>>> {
    use std::cell::RefCell;
    use std::collections::HashMap;
    use std::rc::Rc;
    let Curve::BSpline(bs) = profile else { return None };
    if !(a.is_finite() && b.is_finite()) {
        return None;
    }
    thread_local! {
        static MEMO: RefCell<HashMap<u64, Rc<Vec<Vec3>>>> = RefCell::new(HashMap::new());
    }
    // identity of the spline: address, shape, range, an additive checksum of every control point and
    // knot (one cheap pass: these profiles have hundreds of control points, and the 65 evaluations
    // the memo saves cost a few thousand flops) and a hash of 16 sampled control points
    // (an address reused by a different profile hashes differently)
    let mut h = 0xcbf29ce484222325u64;
    let mut mix = |x: u64| {
        h = (h ^ x).wrapping_mul(0x100000001b3);
        h ^= h >> 29;
    };
    mix(bs.ctrl.as_ptr() as usize as u64);
    mix(bs.ctrl.len() as u64 | (bs.degree as u64) << 32 | (bs.knots.len() as u64) << 40);
    mix(bs.weights.as_ref().map_or(0, |w| w.as_ptr() as usize as u64 ^ w.len() as u64));
    mix(a.to_bits());
    mix(b.to_bits());
    mix(n as u64);
    let (mut s0, mut s1, mut s2, mut sk) = (0u64, 0u64, 0u64, 0u64);
    for c in &bs.ctrl {
        s0 = s0.wrapping_add(c.x.to_bits());
        s1 = s1.wrapping_add(c.y.to_bits().rotate_left(21));
        s2 = s2.wrapping_add(c.z.to_bits().rotate_left(42));
    }
    for &k in &bs.knots {
        sk = sk.wrapping_add(k.to_bits());
    }
    mix(s0);
    mix(s1);
    mix(s2);
    mix(sk);
    let m = bs.ctrl.len();
    for j in 0..16usize.min(m) {
        let c = bs.ctrl[j * m / 16];
        mix(c.x.to_bits() ^ c.y.to_bits().rotate_left(7) ^ c.z.to_bits().rotate_left(13));
    }
    if let Some(w) = &bs.weights {
        let mut ws = 0u64;
        for x in w {
            ws = ws.wrapping_add(x.to_bits());
        }
        mix(ws);
    }
    if let Some(p) = MEMO.with(|m| m.borrow().get(&h).cloned()) {
        return Some(p);
    }
    let pts: Rc<Vec<Vec3>> = Rc::new((0..=n).map(|i| profile.eval(a + (b - a) * i as f64 / n as f64)).collect());
    MEMO.with(|m| {
        let mut m = m.borrow_mut();
        if m.len() >= 1024 {
            m.clear();
        }
        m.insert(h, pts.clone());
    });
    Some(pts)
}

/// Finite search range for a (possibly unbounded) curve parameter range:
/// lines use the projection of q ± a generous window.
fn finite_range(r: (f64, f64), q: Vec3, c: &Curve) -> (f64, f64) {
    if r.0.is_finite() && r.1.is_finite() {
        return r;
    }
    let t = c.closest_param(q);
    (t - 1.0, t + 1.0)
}

fn points_coplanar(pts: &[Vec3], tol: f64) -> bool {
    if pts.len() < 4 {
        return true;
    }
    let p0 = pts[0];
    let mut n = Vec3::ZERO;
    'outer: for i in 1..pts.len() {
        for j in (i + 1)..pts.len() {
            let c = (pts[i] - p0).cross(pts[j] - p0);
            if c.len() > 1e-9 * (pts[i] - p0).len().max(1.0) * (pts[j] - p0).len().max(1.0) {
                n = c.normalize();
                break 'outer;
            }
        }
    }
    if n == Vec3::ZERO {
        return true;
    }
    pts.iter().all(|&p| (p - p0).dot(n).abs() <= tol)
}

/// Content hash of a spline profile with its axis, the key of the cached samples of [`revolution_foot`]
/// (`None` for any other profile).
pub fn revolution_key(profile: &Curve, axis_o: Vec3, axis: Vec3) -> Option<u64> {
    if let Curve::BSpline(bs) = profile {
        let mut h: u64 = 0xcbf29ce484222325;
        let mut mix = |x: u64| {
            h = (h ^ x).wrapping_mul(0x100000001b3);
            h ^= h >> 29;
        };
        mix(bs.degree as u64);
        for &k in &bs.knots {
            mix(k.to_bits());
        }
        for c in &bs.ctrl {
            mix(c.x.to_bits());
            mix(c.y.to_bits());
            mix(c.z.to_bits());
        }
        if let Some(w) = &bs.weights {
            for x in w {
                mix(x.to_bits());
            }
        }
        for v in [axis_o, axis] {
            mix(v.x.to_bits());
            mix(v.y.to_bits());
            mix(v.z.to_bits());
        }
        Some(h)
    } else {
        None
    }
}

/// Foot of `q` on a surface of revolution whose profile lies in one
/// half-plane through the axis (the usual case): the foot is in `q`'s own
/// meridian plane, so `u` is `q`'s angle and `v` is a 1D closest-point search
/// on the profile (scan + Newton). `None` when the profile is not such a
/// one-sided planar curve (the general search takes over).
fn revolution_foot_keyed(profile: &Curve, axis_o: Vec3, axis: Vec3, q: Vec3, key: Option<u64>) -> Option<(f64, f64)> {
    let a = axis.try_normalize()?;
    let (p0, p1) = profile.range();
    if !(p0.is_finite() && p1.is_finite()) || p1 <= p0 {
        return None;
    }
    const N: usize = 160;
    // the 161 profile samples depend on the surface only: cached for a B-spline
    // profile (the foot is asked for thousands of times per surface)
    struct RevPrep {
        scale: f64,
        er: Vec3,
        et: Vec3,
        ras: Vec<f64>,
        zs: Vec<f64>,
        /// per block of 8 samples: (min r, max r, min z, max z)
        blocks: Vec<(f64, f64, f64, f64)>,
        ok: bool,
    }
    const BLOCK: usize = 8;
    let block_boxes = |ras: &[f64], zs: &[f64]| -> Vec<(f64, f64, f64, f64)> {
        ras.chunks(BLOCK)
            .zip(zs.chunks(BLOCK))
            .map(|(r, z)| {
                (
                    r.iter().copied().fold(f64::INFINITY, f64::min),
                    r.iter().copied().fold(f64::NEG_INFINITY, f64::max),
                    z.iter().copied().fold(f64::INFINITY, f64::min),
                    z.iter().copied().fold(f64::NEG_INFINITY, f64::max),
                )
            })
            .collect()
    };
    thread_local! {
        static CACHE: std::cell::RefCell<Vec<(u64, std::rc::Rc<RevPrep>)>> = const { std::cell::RefCell::new(Vec::new()) };
    }
    let cached = key.and_then(|k| CACHE.with(|c| c.borrow().iter().find(|e| e.0 == k).map(|e| e.1.clone())));
    let prep = match cached {
        Some(p) => p,
        None => {
            let mut perp = Vec::with_capacity(N + 1);
            let mut zs = Vec::with_capacity(N + 1);
            for k in 0..=N {
                let w = profile.eval(p0 + (p1 - p0) * k as f64 / N as f64) - axis_o;
                let z = w.dot(a);
                zs.push(z);
                perp.push(w - a * z);
            }
            let scale = perp.iter().map(|w| w.len()).fold(0.0f64, f64::max).max(zs.iter().fold(0.0f64, |m, z| m.max(z.abs())));
            let er = perp.iter().copied().max_by(|x, y| x.len().total_cmp(&y.len())).and_then(|e| e.try_normalize());
            let prep = match er {
                None => RevPrep { scale, er: Vec3::ZERO, et: Vec3::ZERO, ras: vec![], zs, blocks: vec![], ok: false },
                Some(er) => {
                    let et = a.cross(er);
                    let ras: Vec<f64> = perp.iter().map(|w| w.dot(er)).collect();
                    // one-sided and planar through the axis
                    let ok = !(ras.iter().any(|&r| r < -1e-9 * (1.0 + scale)) || perp.iter().any(|w| w.dot(et).abs() > 1e-7 * (1.0 + scale)));
                    let blocks = block_boxes(&ras, &zs);
                    RevPrep { scale, er, et, ras, zs, blocks, ok }
                }
            };
            let prep = std::rc::Rc::new(prep);
            if let Some(k) = key {
                CACHE.with(|c| {
                    let mut c = c.borrow_mut();
                    if c.len() >= 32 {
                        c.remove(0);
                    }
                    c.push((k, prep.clone()));
                });
            }
            prep
        }
    };
    if !prep.ok {
        return None;
    }
    let (scale, er, et, ras, zs) = (prep.scale, prep.er, prep.et, &prep.ras, &prep.zs);
    let qw = q - axis_o;
    let qz = qw.dot(a);
    let qp = qw - a * qz;
    let (rho, phi) = (qp.len(), if qp.len() > 1e-12 * (1.0 + scale) { qp.dot(et).atan2(qp.dot(er)) } else { 0.0 });
    let mut best = (f64::INFINITY, 0usize);
    // (a block of samples whose box is farther than the best sample so far holds no nearer sample: the
    // squared distance to the box is, step by step, no larger than that of any sample inside it)
    for (bi, bx) in prep.blocks.iter().enumerate() {
        let gr = (bx.0 - rho).max(rho - bx.1).max(0.0);
        let gz = (bx.2 - qz).max(qz - bx.3).max(0.0);
        if gr.powi(2) + gz.powi(2) > best.0 {
            continue;
        }
        for k in bi * BLOCK..((bi + 1) * BLOCK).min(N + 1) {
            let d = (ras[k] - rho).powi(2) + (zs[k] - qz).powi(2);
            if d < best.0 {
                best = (d, k);
            }
        }
    }
    let mut v = p0 + (p1 - p0) * best.1 as f64 / N as f64;
    for _ in 0..40 {
        let c = profile.derivs2_arr(v.clamp(p0, p1));
        let (dr, dz) = ((c[0] - axis_o).dot(er) - rho, (c[0] - axis_o).dot(a) - qz);
        let (d1r, d1z) = (c[1].dot(er), c[1].dot(a));
        let (d2r, d2z) = (c[2].dot(er), c[2].dot(a));
        let f = dr * d1r + dz * d1z;
        let df = d1r * d1r + d1z * d1z + dr * d2r + dz * d2z;
        let step = if df.abs() > 1e-300 { -f / df } else { 0.0 };
        let nv = (v + step).clamp(p0, p1);
        let done = (nv - v).abs() < 1e-14 * (1.0 + v.abs());
        v = nv;
        if done {
            break;
        }
    }
    Some((wrap_angle(phi), v))
}

struct ScrewSample {
    v: f64,
    z: f64,
    r: f64,
    r2: f64,
    th: f64,
    c0: f64,
    s0: f64,
    c1: f64,
    s1: f64,
}

struct ScrewFootCacheEntry {
    axis_o: Vec3,
    axis: Vec3,
    rise: f64,
    u0: f64,
    u1: f64,
    v0: f64,
    v1: f64,
    profile: Curve,
    e1: Vec3,
    e2: Vec3,
    samples: Vec<ScrewSample>,
}

/// Precomputed profile table for repeated closest-point queries on a `Surface::Screw`.
#[derive(Clone)]
pub struct ScrewFootPrep(std::rc::Rc<ScrewFootCacheEntry>);

impl Surface {
    /// Fetch or build a reusable closest-point profile table for a `Surface::Screw`.
    pub fn screw_foot_prep(&self) -> Option<ScrewFootPrep> {
        let Surface::Screw { profile, axis_o, axis, rise, urange: (u0, u1), vrange: (v0, v1) } = self else {
            return None;
        };
        Some(ScrewFootPrep(screw_foot_entry(profile, *axis_o, *axis, *rise, (*u0, *u1), (*v0, *v1))))
    }
}

impl ScrewFootPrep {
    /// Closest `(u, v)` on `s` to `q` using this precomputed table (identical to `s.closest_param(q)`).
    pub fn closest_param(&self, s: &Surface, q: Vec3) -> (f64, f64) {
        ck_core::budget::tick(8);
        screw_foot_with(&self.0, s, q)
    }
}

fn screw_foot_entry(
    profile: &Curve,
    axis_o: Vec3,
    a: Vec3,
    rise: f64,
    (u0, u1): (f64, f64),
    (v0, v1): (f64, f64),
) -> std::rc::Rc<ScrewFootCacheEntry> {
    with_screw_foot_entry(profile, axis_o, a, rise, (u0, u1), (v0, v1), |e| e.clone())
}

fn with_screw_foot_entry<R>(
    profile: &Curve,
    axis_o: Vec3,
    a: Vec3,
    rise: f64,
    (u0, u1): (f64, f64),
    (v0, v1): (f64, f64),
    f: impl FnOnce(&std::rc::Rc<ScrewFootCacheEntry>) -> R,
) -> R {
    thread_local! {
        static CACHE: std::cell::RefCell<Vec<std::rc::Rc<ScrewFootCacheEntry>>> = const { std::cell::RefCell::new(Vec::new()) };
    }
    CACHE.with(|cell| {
        let mut cache = cell.borrow_mut();
        if let Some(pos) = cache.iter().position(|e| {
            e.u0 == u0
                && e.u1 == u1
                && e.v0 == v0
                && e.v1 == v1
                && e.rise == rise
                && e.axis_o == axis_o
                && e.axis == a
                && e.profile == *profile
        }) {
            if pos != 0 {
                cache.swap(0, pos);
            }
            return f(&cache[0]);
        }
        let e1 = crate::any_perp(a);
        let e2 = a.cross(e1);
        let n = if matches!(profile, Curve::Line { .. }) { 16 } else { 48 };
        let mut samples = Vec::with_capacity(n + 1);
        for j in 0..=n {
            let v = v0 + (v1 - v0) * j as f64 / n as f64;
            let w = profile.eval(v) - axis_o;
            let (z, x, y) = (w.dot(a), w.dot(e1), w.dot(e2));
            let (r, th) = (x.hypot(y), y.atan2(x));
            let (s0, c0) = (th + u0).sin_cos();
            let (s1, c1) = (th + u1).sin_cos();
            samples.push(ScrewSample { v, z, r, r2: r * r, th, c0, s0, c1, s1 });
        }
        let entry = std::rc::Rc::new(ScrewFootCacheEntry {
            axis_o,
            axis: a,
            rise,
            u0,
            u1,
            v0,
            v1,
            profile: profile.clone(),
            e1,
            e2,
            samples,
        });
        if cache.len() >= 16 {
            cache.pop();
        }
        cache.insert(0, entry);
        f(&cache[0])
    })
}

fn screw_foot_with(entry: &ScrewFootCacheEntry, s: &Surface, q: Vec3) -> (f64, f64) {
    let (u0, u1, v0, v1, rise, a) = (entry.u0, entry.u1, entry.v0, entry.v1, entry.rise, entry.axis);
    let qw = q - entry.axis_o;
    let (qz, qx, qy) = (qw.dot(a), qw.dot(entry.e1), qw.dot(entry.e2));
    let rho2 = qx * qx + qy * qy;
    let rho = rho2.sqrt();
    let th_q = qy.atan2(qx);
    let rise_nz = rise.abs() > 1e-12;
    let inv_rise = if rise_nz { 1.0 / rise } else { 0.0 };
    let inv_tau = 1.0 / TAU;
    let u_mid = 0.5 * (u0 + u1);
    let mut best = (INF, u0, v0);
    for sm in &entry.samples {
        let base = sm.r2 + rho2;
        let two_r = 2.0 * sm.r;
        let dz0 = sm.z + rise * u0 - qz;
        let d0 = base - two_r * (sm.c0 * qx + sm.s0 * qy) + dz0 * dz0;
        if d0 < best.0 {
            best = (d0, u0, sm.v);
        }
        let dz1 = sm.z + rise * u1 - qz;
        let d1 = base - two_r * (sm.c1 * qx + sm.s1 * qy) + dz1 * dz1;
        if d1 < best.0 {
            best = (d1, u1, sm.v);
        }
        let dr = sm.r - rho;
        let dr2 = dr * dr;
        if dr2 < best.0 {
            let delta = th_q - sm.th;
            let k0 = if rise_nz { (((qz - sm.z) * inv_rise - delta) * inv_tau).round() } else { ((u_mid - delta) * inv_tau).round() };
            for k in -1..=1 {
                let uk = delta + TAU * (k0 + k as f64);
                if uk > u0 && uk < u1 {
                    let dz = sm.z + rise * uk - qz;
                    let dk = dr2 + dz * dz;
                    if dk < best.0 {
                        best = (dk, uk, sm.v);
                    }
                }
            }
            if rise_nz && dr2 < best.0 {
                let uz = (qz - sm.z) * inv_rise;
                if uz > u0 && uz < u1 {
                    let dz = sm.z + rise * uz - qz;
                    let duz = base - two_r * rho * (sm.th + uz - th_q).cos() + dz * dz;
                    if duz < best.0 {
                        best = (duz, uz, sm.v);
                    }
                }
            }
        }
    }
    newton_surface(|u, v| s.derivs2(u, v), q, (best.1, best.2), ((u0, u1), (v0, v1)))
}

/// Closest point of a screw patch: the profile is sampled; for every sample the 1D problem in the
/// rotation `u` has its minima near `delta + 2 pi k` (the angular term) and near `Delta / rise` (the axial
/// term), so a few candidates per sample are scored by the exact squared distance; the best is polished by a
/// clamped 2D Newton.
fn screw_foot(s: &Surface, q: Vec3) -> (f64, f64) {
    let Surface::Screw { profile, axis_o, axis, rise, urange: (u0, u1), vrange: (v0, v1) } = s else { unreachable!() };
    with_screw_foot_entry(profile, *axis_o, *axis, *rise, (*u0, *u1), (*v0, *v1), |entry| screw_foot_with(entry, s, q))
}

/// 2D Newton for the foot point on a parametric surface given a
/// second-derivative oracle; clamps to `dom` (infinite bounds = free).
pub(crate) fn newton_surface(
    d: impl Fn(f64, f64) -> SurfDerivs,
    q: Vec3,
    seed: (f64, f64),
    dom: ((f64, f64), (f64, f64)),
) -> (f64, f64) {
    let ((u0, u1), (v0, v1)) = dom;
    let (mut u, mut v) = seed;
    // The step is a pure function of (u, v): once a state repeats bit for bit
    // the iteration cycles for ever (a foot point bouncing between two
    // clamped parameters, say). Return the state the loop would end on after
    // the 50th step instead of walking the cycle out. `hist[j]` = state j
    // steps before the current one.
    const N: usize = 50;
    let mut hist = [(f64::NAN, f64::NAN); 4];
    for i in 0..N {
        hist.rotate_right(1);
        hist[0] = (u, v);
        let s = d(u, v);
        let r = s.p - q;
        let f = s.du.dot(r);
        let g = s.dv.dot(r);
        let j11 = s.du.dot(s.du) + r.dot(s.duu);
        let j12 = s.du.dot(s.dv) + r.dot(s.duv);
        let j22 = s.dv.dot(s.dv) + r.dot(s.dvv);
        let det = j11 * j22 - j12 * j12;
        let (du, dv) = if det.abs() > 1e-300 {
            (-(f * j22 - g * j12) / det, -(g * j11 - f * j12) / det)
        } else {
            // degenerate: gradient step on whichever direction is alive
            let a = if j11.abs() > 1e-300 { -f / j11 } else { 0.0 };
            let b = if j22.abs() > 1e-300 { -g / j22 } else { 0.0 };
            (a, b)
        };
        let nu = (u + du).clamp(u0, u1);
        let nv = (v + dv).clamp(v0, v1);
        let done = (nu - u).abs() <= 1e-14 * (1.0 + u.abs()) && (nv - v).abs() <= 1e-14 * (1.0 + v.abs());
        u = nu;
        v = nv;
        if done {
            break;
        }
        // state i + 1 equals state i + 1 - p (p = 1 is `done`): period p from
        // state i + 1 - p on, so state N is state (i + 1 - p) + (N - (i + 1 - p)) mod p
        for p in 2..=4 {
            if i + 1 >= p && hist[p - 1].0.to_bits() == nu.to_bits() && hist[p - 1].1.to_bits() == nv.to_bits() {
                let base = i + 1 - p;
                let m = base + (N - base) % p;
                return hist[i - m];
            }
        }
    }
    (u, v)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame_from;
    use crate::testutil::*;

    /// `is_pole` with its early out gives the answer of the plain two-evaluation test everywhere: at the poles and apexes, next
    /// to them, far along the axis, on tiny and huge surfaces far from the origin, and on a skewed (not orthonormal) frame.
    #[test]
    fn is_pole_early_out_keeps_the_answer() {
        let plain = |s: &Surface, u: f64, v: f64| {
            let per = s.periods().0.unwrap();
            let (a, b) = (s.eval(u, v), s.eval(u + 0.5 * per, v));
            let own = match s {
                Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } | Surface::Sphere { frame, .. } | Surface::Torus { frame, .. } => (a - frame.o).len(),
                _ => a.len(),
            };
            let tol = if matches!(s, Surface::Cone { .. }) { 1e-8 } else { 1e-5 };
            a.dist(b) <= tol * (1.0 + own.min(a.len()))
        };
        let skew = Frame { o: Vec3::new(3.0, -1.0, 2.0), x: Vec3::new(1.0, 0.0, 0.0), y: Vec3::new(0.9, 0.1, 0.0), z: Vec3::new(0.0, 0.0, 1.0) };
        let mut surfs = vec![];
        for (o, k) in [(Vec3::ZERO, 1.0), (Vec3::new(1e6, -2e6, 5e5), 1.0), (Vec3::new(0.3, 0.1, -0.2), 1e-6), (Vec3::new(10.0, 0.0, 0.0), 1e4)] {
            let f = Frame { o, ..fr() };
            surfs.push(Surface::Cylinder { frame: f, r: 2.0 * k });
            surfs.push(Surface::Cylinder { frame: f, r: 1e-9 * k });
            surfs.push(Surface::Cone { frame: f, r: 2.0 * k, semi_angle: 0.4 });
            surfs.push(Surface::Cone { frame: f, r: 0.0, semi_angle: 1.2 });
            surfs.push(Surface::Sphere { frame: f, r: 3.0 * k });
            surfs.push(Surface::Torus { frame: f, major: 5.0 * k, minor: 1.5 * k });
            surfs.push(Surface::Torus { frame: f, major: 1.0 * k, minor: 1.0 * k });
        }
        surfs.push(Surface::Cylinder { frame: skew, r: 0.5 });
        surfs.push(Surface::Sphere { frame: skew, r: 0.5 });
        let half = std::f64::consts::FRAC_PI_2;
        let mut vs: Vec<f64> = vec![0.0, 1e-7, -1e-7, 1.0, -3.0, 1e5, -1e7, half, -half, std::f64::consts::PI];
        for k in 1..40 {
            let d = 10f64.powi(-k / 3);
            vs.extend([half - d, -half + d, d, -d, std::f64::consts::PI - d, -2.0 / 0.4f64.tan() + d, -2.0 / 0.4f64.tan() - d]);
        }
        let mut n = 0;
        for s in &surfs {
            for &v in &vs {
                for u in [0.0, 0.7, -2.5, std::f64::consts::TAU, 1e5, 3e7, -1e9] {
                    assert_eq!(s.is_pole(u, v), plain(s, u, v), "{s:?} u {u} v {v}");
                    n += 1;
                }
            }
        }
        assert!(n > 20_000);
    }

    fn fr() -> Frame {
        frame_from(Vec3::new(1., -2., 0.5), Vec3::new(0.3, 0.4, 1.0), Vec3::X)
    }

    fn all() -> Vec<Surface> {
        let f = fr();
        let prof = Curve::circle_x(Vec3::new(5., 0., 0.), Vec3::Y, Vec3::X, 1.5);
        vec![
            Surface::Plane { frame: f },
            Surface::Cylinder { frame: f, r: 2.0 },
            Surface::Cone { frame: f, r: 2.0, semi_angle: 0.4 },
            Surface::Sphere { frame: f, r: 3.0 },
            Surface::Torus { frame: f, major: 5.0, minor: 1.5 },
            Surface::Revolution { profile: Box::new(prof.clone()), axis_o: Vec3::ZERO, axis: Vec3::Z },
            Surface::Extrusion {
                profile: Box::new(Curve::ellipse(Vec3::ZERO, Vec3::Z, Vec3::X, 3.0, 1.0)),
                dir: Vec3::new(0.2, 0.0, 2.0),
            },
            Surface::Offset { base: Box::new(Surface::Sphere { frame: f, r: 3.0 }), dist: 0.5 },
            Surface::Screw {
                profile: Box::new(prof),
                axis_o: Vec3::new(0.2, -0.1, 0.0),
                axis: Vec3::Z,
                rise: 0.6,
                urange: (0.0, 6.0),
                vrange: (-1.0, 1.5),
            },
        ]
    }

    #[test]
    fn kinds() {
        let k: Vec<_> = all().iter().map(|s| s.kind()).collect();
        assert_eq!(k, ["plane", "cylinder", "cone", "sphere", "torus", "revolution", "extrusion", "offset", "spline"]);
    }

    #[test]
    fn partials_fd() {
        let h = 1e-5;
        for s in all() {
            for &(u, v) in &[(0.3, 0.2), (2.0, -0.7), (4.5, 1.1)] {
                let d = s.derivs2(u, v);
                assert!(vclose(d.p, s.eval(u, v), 1e-14), "{}", s.kind());
                let fu = (s.eval(u + h, v) - s.eval(u - h, v)) / (2.0 * h);
                let fv = (s.eval(u, v + h) - s.eval(u, v - h)) / (2.0 * h);
                assert!(vclose(d.du, fu, 1e-7), "{} du", s.kind());
                assert!(vclose(d.dv, fv, 1e-7), "{} dv", s.kind());
                let fuu = (s.derivs2(u + h, v).du - s.derivs2(u - h, v).du) / (2.0 * h);
                let fuv = (s.derivs2(u, v + h).du - s.derivs2(u, v - h).du) / (2.0 * h);
                let fvv = (s.derivs2(u, v + h).dv - s.derivs2(u, v - h).dv) / (2.0 * h);
                let tol = if s.kind() == "offset" { 1e-5 } else { 1e-6 };
                assert!(vclose(d.duu, fuu, tol), "{} duu", s.kind());
                assert!(vclose(d.duv, fuv, tol), "{} duv", s.kind());
                assert!(vclose(d.dvv, fvv, tol), "{} dvv", s.kind());
                // closed-form normal agrees with Su x Sv
                assert!(vclose(s.normal(u, v), d.normal(), 1e-9), "{} normal", s.kind());
            }
        }
    }

    #[test]
    fn closest_param_roundtrip() {
        for s in all() {
            for &(u, v) in &[(0.3, 0.2), (2.0, -0.7), (4.5, 1.1)] {
                let p = s.eval(u, v);
                let n = s.normal(u, v);
                let q = p + n * 0.1;
                let (cu, cv) = s.closest_param(q);
                let back = s.eval(cu, cv);
                assert!(vclose(back, p, 1e-8), "{} ({u},{v}) -> ({cu},{cv})", s.kind());
            }
        }
    }

    /// The foot of a point on a multi-turn screw patch is found on the right turn, and a point beyond the
    /// ends clamps to them.
    #[test]
    fn screw_closest_point_picks_the_turn() {
        let prof = Curve::circle_x(Vec3::new(5., 0., 0.), Vec3::Y, Vec3::X, 1.5);
        let s = Surface::Screw {
            profile: Box::new(prof),
            axis_o: Vec3::ZERO,
            axis: Vec3::Z,
            rise: 0.3,
            urange: (0.0, 6.0 * TAU),
            vrange: (0.0, std::f64::consts::PI),
        };
        for &(u, v) in &[(0.4, 0.5), (10.0, 2.0), (25.0, 1.0), (36.0, 2.5)] {
            let p = s.eval(u, v);
            let q = p + s.normal(u, v) * 0.05;
            let (cu, cv) = s.closest_param(q);
            assert!((cu - u).abs() < 1e-7 && (cv - v).abs() < 1e-7, "({u},{v}) -> ({cu},{cv})");
        }
        let past = s.eval(6.0 * TAU, 1.0) + Vec3::Z * 5.0;
        assert!((s.closest_param(past).0 - 6.0 * TAU).abs() < 1.0);
    }

    #[test]
    fn analytic_outward_normals() {
        let f = Frame::identity();
        let c = Surface::Cylinder { frame: f, r: 2.0 };
        assert!(vclose(c.normal(0.0, 0.0), Vec3::X, 1e-15));
        let s = Surface::Sphere { frame: f, r: 2.0 };
        assert!(vclose(s.normal(0.0, FRAC_PI_2), Vec3::Z, 1e-15));
        let k = Surface::Cone { frame: f, r: 1.0, semi_angle: 0.0 };
        assert!(vclose(k.eval(0.5, 3.0), c.eval(0.5, 3.0) * 0.5 + Vec3::Z * 1.5, 1e-14));
        assert!(Surface::Plane { frame: f }.is_planar(1e-9));
        assert!(!c.is_planar(1e-9));
    }

    /// Offsetting a quadric gives the same family with the radius adjusted -
    /// the analytic 2nd derivatives must match that surface exactly.
    #[test]
    fn offset_quadrics_exact() {
        let f = frame_from(Vec3::new(1., -2., 0.5), Vec3::new(0.3, 0.4, 1.0), Vec3::X);
        let (u, v) = (0.9, 0.35);
        // plane -> plane shifted along z
        let pl = Surface::Offset { base: Box::new(Surface::Plane { frame: f }), dist: 0.7 };
        assert!(vclose(pl.derivs2(u, v).p, Surface::Plane { frame: f }.eval(u, v) + f.z * 0.7, 1e-13));
        assert_eq!(pl.derivs2(u, v).duu, Vec3::ZERO);
        assert_eq!(pl.derivs2(u, v).duv, Vec3::ZERO);
        assert_eq!(pl.derivs2(u, v).dvv, Vec3::ZERO);
        // cylinder r -> r + d (same parameterisation)
        let cy = Surface::Offset { base: Box::new(Surface::Cylinder { frame: f, r: 2.0 }), dist: 0.7 };
        check_offset_eq(&cy, &Surface::Cylinder { frame: f, r: 2.7 }, u, v, 1e-12);
        // sphere R -> R + d
        let sp = Surface::Offset { base: Box::new(Surface::Sphere { frame: f, r: 3.0 }), dist: 0.7 };
        check_offset_eq(&sp, &Surface::Sphere { frame: f, r: 3.7 }, u, v, 1e-12);
        // cone r, α -> r + d/cos α, v shifted by −d·sin α (the offset slides
        // the generator)
        let k = Surface::Cone { frame: f, r: 2.0, semi_angle: 0.4 };
        let ko = Surface::Offset { base: Box::new(k.clone()), dist: 0.7 };
        let truth = Surface::Cone { frame: f, r: 2.0 + 0.7 / 0.4f64.cos(), semi_angle: 0.4 };
        let dv = -0.7 * 0.4f64.sin();
        let a = ko.derivs2(u, v);
        let b = truth.derivs2(u, v + dv);
        assert!(vclose(a.p, b.p, 1e-12), "cone p");
        assert!(vclose(a.du, b.du, 1e-12) && vclose(a.dv, b.dv, 1e-12), "cone 1st");
        assert!(vclose(a.duu, b.duu, 1e-12) && vclose(a.duv, b.duv, 1e-12) && vclose(a.dvv, b.dvv, 1e-12), "cone 2nd");
        // torus (R, r) -> (R, r + d)
        let to = Surface::Offset { base: Box::new(Surface::Torus { frame: f, major: 5.0, minor: 1.5 }), dist: 0.7 };
        check_offset_eq(&to, &Surface::Torus { frame: f, major: 5.0, minor: 2.2 }, u, v, 1e-12);
        // inward: sphere 3 − 0.7
        let sp2 = Surface::Offset { base: Box::new(Surface::Sphere { frame: f, r: 3.0 }), dist: -0.7 };
        check_offset_eq(&sp2, &Surface::Sphere { frame: f, r: 2.3 }, u, v, 1e-12);
        // nested offsets collapse to the summed distance
        let nested = Surface::Offset {
            base: Box::new(Surface::Offset { base: Box::new(Surface::Sphere { frame: f, r: 3.0 }), dist: 0.4 }),
            dist: 0.3,
        };
        check_offset_eq(&nested, &Surface::Sphere { frame: f, r: 3.7 }, u, v, 1e-12);
    }

    fn check_offset_eq(off: &Surface, truth: &Surface, u: f64, v: f64, tol: f64) {
        let a = off.derivs2(u, v);
        let b = truth.derivs2(u, v);
        assert!(vclose(a.p, b.p, tol), "{} p", truth.kind());
        assert!(vclose(a.du, b.du, tol) && vclose(a.dv, b.dv, tol), "{} 1st", truth.kind());
        assert!(vclose(a.duu, b.duu, tol), "{} duu", truth.kind());
        assert!(vclose(a.duv, b.duv, tol), "{} duv", truth.kind());
        assert!(vclose(a.dvv, b.dvv, tol), "{} dvv", truth.kind());
        assert!(vclose(off.normal(u, v), truth.normal(u, v), tol), "{} normal", truth.kind());
    }

    /// Oracle (kernel.wasm, `surfaceOffset` on an extruded circle R=10 + 20,
    /// then `curvatureAt`): the offset face F3.O at [12,10,0] reports
    /// n=[1,0,0], k1=1/12, k2=0, d1=[0,0,-1], d2=[0,1,0]; flipped (inward,
    /// dist 3) at [7,10,0]: k1=1/7. The analytic second derivatives must
    /// reproduce the offset cylinder's curvature exactly.
    #[test]
    fn offset_curvature_oracle() {
        let axis = frame_from(Vec3::ZERO, Vec3::Y, Vec3::Z);
        let off = Surface::Offset { base: Box::new(Surface::Cylinder { frame: axis, r: 10.0 }), dist: 2.0 };
        // [12,10,0]: u = π/2 (radial +x), v = 10 along the axis
        let k = crate::analysis::surface_curvature(&off.derivs2(FRAC_PI_2, 10.0), false);
        assert!(vclose(k.n, Vec3::X, 1e-14));
        assert!(close(k.k1, 1.0 / 12.0, 1e-14), "{}", k.k1);
        assert!(close(k.k2, 0.0, 1e-14));
        assert!(close(k.mean, 1.0 / 24.0, 1e-14) && close(k.gaussian, 0.0, 1e-14));
        assert!(close(k.d1.z.abs(), 1.0, 1e-14));
        assert!(vclose(k.d2, k.n.cross(k.d1), 1e-14));
        // flipped / inward: R=7, curvature 1/7 (oracle [7,10,0])
        let off2 = Surface::Offset { base: Box::new(Surface::Cylinder { frame: axis, r: 10.0 }), dist: -3.0 };
        let k2 = crate::analysis::surface_curvature(&off2.derivs2(FRAC_PI_2, 10.0), false);
        assert!(vclose(k2.n, Vec3::X, 1e-14));
        assert!(close(k2.k1, 1.0 / 7.0, 1e-14), "{}", k2.k1);
        assert!(close(k2.k2, 0.0, 1e-14));
    }

    /// Non-quadric bases: the analytic second partials agree with finite
    /// differences of the offset points (the old behaviour, now O(h²) only
    /// in the check, not in the implementation).
    #[test]
    fn revolution_foot_matches_the_sphere() {
        // half circle in the x-z plane (x >= 0) revolved about z: a sphere
        let pts: Vec<Vec3> = (0..=24).map(|i| {
            let t = -std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * i as f64 / 24.0;
            Vec3::new(5.0 * t.cos(), 0.0, 5.0 * t.sin())
        }).collect();
        let circ = Curve::BSpline(crate::fit::interpolate(&pts, 3, crate::fit::Param::ChordLength).unwrap());
        let rev = Surface::Revolution { profile: Box::new(circ), axis_o: Vec3::ZERO, axis: Vec3::Z };
        let sph = Surface::Sphere { frame: crate::Frame::identity(), r: 5.0 };
        for q in [Vec3::new(8.0, 3.0, 2.0), Vec3::new(-1.0, 2.5, 0.7), Vec3::new(0.3, -2.0, -3.1), Vec3::new(2.0, 2.0, 7.0)] {
            let (_, _, p) = rev.closest_point(q);
            let (_, _, ps) = sph.closest_point(q);
            assert!(p.dist(ps) < 2e-4, "{q:?}: {p:?} vs {ps:?}");
        }
    }

    #[test]
    fn revolution_vline_matches_derivs2() {
        let prof = Curve::circle_x(Vec3::new(5., 0., 0.), Vec3::Y, Vec3::X, 1.5);
        let rev = Surface::Revolution { profile: Box::new(prof), axis_o: Vec3::new(0.1, -0.2, 0.3), axis: Vec3::Z };
        for v in [0.3, 1.9, 4.4] {
            let vl = rev.screw_vline(v).expect("revolution has an iso-v evaluator");
            for u in [-0.4, 0.0, 1.3, 5.9] {
                let d = rev.derivs2(u, v);
                let (p, du, dv) = vl.eval1(u);
                assert!(p.dist(d.p) < 1e-12 && du.dist(d.du) < 1e-12 && dv.dist(d.dv) < 1e-12, "u {u} v {v}");
            }
        }
    }

    #[test]
    fn the_foot_on_an_extruded_closed_spline_just_before_its_closing_point_is_found() {
        // A closed cubic spline (clamped, first control point = last) extruded along z. Points of the surface a little
        // before the closing point, nearer to it than to the last of the 64 scan samples before it, and a little after
        // it: the foot is the point itself, on either side.
        let ctrl = vec![Vec3::new(10., 0., 0.), Vec3::new(10., 8., 0.), Vec3::new(0., 12., 0.), Vec3::new(-10., 8., 0.), Vec3::new(-10., -8., 0.), Vec3::new(0., -12., 0.), Vec3::new(10., -8., 0.), Vec3::new(10., 0., 0.)];
        let prof = crate::nurbs::bspline::BSplineCurve::clamped(3, ctrl).unwrap();
        let (a, b) = prof.domain();
        let s = Surface::Extrusion { profile: Box::new(Curve::BSpline(prof)), dir: Vec3::Z };
        for f in [0.001, 0.004, 0.007, 0.993, 0.996, 0.999] {
            let (u, v) = (a + (b - a) * f, 3.5);
            let q = s.eval(u, v);
            let d = s.distance(q);
            assert!(d < 1e-9, "at {f} of the range: the point of the surface is {d} from its foot");
            let (fu, fv) = s.closest_param(q);
            assert!((fu - u).abs() < 1e-7 * (b - a) && (fv - v).abs() < 1e-7, "at {f}: foot ({fu}, {fv}) vs ({u}, {v})");
        }
    }

    #[test]
    fn offset_nonquadric_fd() {
        let prof = Curve::circle_x(Vec3::new(5., 0., 0.), Vec3::Y, Vec3::X, 1.5);
        let ex = Surface::Extrusion {
            profile: Box::new(Curve::ellipse(Vec3::ZERO, Vec3::Z, Vec3::X, 3.0, 1.0)),
            dir: Vec3::new(0.2, 0.0, 2.0),
        };
        let cases = [
            (
                Surface::Offset {
                    base: Box::new(Surface::Revolution { profile: Box::new(prof), axis_o: Vec3::ZERO, axis: Vec3::Z }),
                    dist: 0.4,
                },
                [(0.7, 0.3), (2.0, -0.4), (4.1, 0.8)],
            ),
            (Surface::Offset { base: Box::new(ex.clone()), dist: 0.3 }, [(0.7, 0.3), (2.0, -0.4), (4.1, 0.8)]),
            // B-spline patch: stay inside its [0,1]² domain
            (
                Surface::Offset { base: Box::new(Surface::BSpline(Box::new(spline_patch()))), dist: -0.2 },
                [(0.3, 0.4), (0.7, 0.25), (0.5, 0.8)],
            ),
            // nested offsets collapse to dist 0.45 over the extrusion
            (Surface::Offset { base: Box::new(Surface::Offset { base: Box::new(ex), dist: 0.3 }), dist: 0.15 },
             [(0.7, 0.3), (2.0, -0.4), (4.1, 0.8)]),
        ];
        let h = 1e-4;
        for (s, pts) in &cases {
            for &(u, v) in pts {
                let d = s.derivs2(u, v);
                assert!(vclose(d.p, s.eval(u, v), 1e-13), "{} p", s.kind());
                let fuu = (s.eval(u + h, v) - d.p * 2.0 + s.eval(u - h, v)) / (h * h);
                let fvv = (s.eval(u, v + h) - d.p * 2.0 + s.eval(u, v - h)) / (h * h);
                let fuv = (s.eval(u + h, v + h) - s.eval(u + h, v - h) - s.eval(u - h, v + h)
                    + s.eval(u - h, v - h))
                    / (4.0 * h * h);
                assert!(vclose(d.duu, fuu, 1e-5), "{} duu {:?} vs {:?}", s.kind(), d.duu, fuu);
                assert!(vclose(d.dvv, fvv, 1e-5), "{} dvv", s.kind());
                assert!(vclose(d.duv, fuv, 1e-5), "{} duv", s.kind());
                // the normal field differentiates exactly: n_u from FD of the
                // analytic normal matches the implied one
                let nu_fd = (s.normal(u + h, v) - s.normal(u - h, v)) / (2.0 * h);
                assert!(vclose((d.du - base_du(s, u, v)) / offset_dist(s), nu_fd, 1e-6), "{} nu", s.kind());
            }
        }
    }

    /// `point_and_partials` is `derivs2`'s point and first partials to the bit, on offsets of every kind of base (a nested
    /// offset, a sphere's pole where the offset falls back to finite differences) and on the other surfaces.
    #[test]
    fn point_and_partials_matches_derivs2() {
        let prof = Curve::circle_x(Vec3::new(5., 0., 0.), Vec3::Y, Vec3::X, 1.5);
        let ex = Surface::Extrusion { profile: Box::new(Curve::ellipse(Vec3::ZERO, Vec3::Z, Vec3::X, 3.0, 1.0)), dir: Vec3::new(0.2, 0.0, 2.0) };
        let sp = Surface::BSpline(Box::new(spline_patch()));
        let sphere = Surface::Sphere { frame: Frame::identity(), r: 2.0 };
        let cases = [
            Surface::Offset { base: Box::new(Surface::Revolution { profile: Box::new(prof), axis_o: Vec3::ZERO, axis: Vec3::Z }), dist: 0.4 },
            Surface::Offset { base: Box::new(ex.clone()), dist: 0.3 },
            Surface::Offset { base: Box::new(sp.clone()), dist: -0.2 },
            Surface::Offset { base: Box::new(Surface::Offset { base: Box::new(ex.clone()), dist: 0.3 }), dist: 0.15 },
            Surface::Offset { base: Box::new(sphere.clone()), dist: 0.5 },
            ex,
            sp,
            sphere,
        ];
        let same = |a: Vec3, b: Vec3| a.x.to_bits() == b.x.to_bits() && a.y.to_bits() == b.y.to_bits() && a.z.to_bits() == b.z.to_bits();
        for s in &cases {
            // (one cache through all the points: runs at one v, a repeated u, and jumps)
            let mut cache = crate::nurbs::bsurf::Basis2Cache::default();
            let pts = [(0.3, 0.4), (0.7, 0.4), (0.7, 0.25), (0.5, 0.8), (0.1, 0.8), (0.0, 0.0), (1.0, 1.0), (2.0, -0.4), (0.1, std::f64::consts::FRAC_PI_2)];
            for &(u, v) in &pts {
                let d = s.derivs2(u, v);
                let (p, du, dv) = s.point_and_partials(u, v);
                assert!(same(p, d.p) && same(du, d.du) && same(dv, d.dv), "{} at ({u}, {v})", s.kind());
                let (p, du, dv) = s.point_and_partials_cached(u, v, &mut cache);
                assert!(same(p, d.p) && same(du, d.du) && same(dv, d.dv), "{} cached at ({u}, {v})", s.kind());
            }
        }
    }

    fn offset_dist(s: &Surface) -> f64 {
        match s {
            Surface::Offset { base, dist } => {
                let (_, d0) = offset_collapse(base);
                *dist + d0
            }
            _ => 0.0,
        }
    }
    fn base_du(s: &Surface, u: f64, v: f64) -> Vec3 {
        match s {
            Surface::Offset { base, .. } => offset_collapse(base).0.derivs2(u, v).du,
            _ => Vec3::ZERO,
        }
    }

    /// The `_fp` closest-point queries (fingerprint taken once by the caller) answer exactly as the
    /// plain ones, on and off the surface and with a hint (the near query's Newton or its fallback).
    #[test]
    fn closest_point_fp_is_bit_identical() {
        let mut surfs = all();
        surfs.push(Surface::BSpline(Box::new(spline_patch())));
        for s in &surfs {
            let fp = match s {
                Surface::BSpline(b) => Some(b.fingerprint()),
                _ => None,
            };
            let ((u0, u1), (v0, v1)) = s.domain();
            let (u0, u1, v0, v1) = (u0.max(-3.0), u1.min(3.0), v0.max(-3.0), v1.min(3.0));
            for k in 0..40 {
                let (u, v) = (u0 + (u1 - u0) * (k as f64 * 0.37).fract(), v0 + (v1 - v0) * (k as f64 * 0.61).fract());
                let q = s.eval(u, v) + Vec3::new(0.3, -0.2, 0.45) * ((k % 5) as f64 - 1.5);
                let bits = |r: (f64, f64, Vec3)| (r.0.to_bits(), r.1.to_bits(), r.2.x.to_bits(), r.2.y.to_bits(), r.2.z.to_bits());
                assert_eq!(bits(s.closest_point_fp(q, fp)), bits(s.closest_point(q)), "{}", s.kind());
                let hint = (u0 + (u1 - u0) * 0.5, v0 + (v1 - v0) * 0.5);
                assert_eq!(bits(s.closest_point_near_fp(q, hint, fp)), bits(s.closest_point_near(q, hint)), "{}", s.kind());
            }
        }
    }

    /// `distance_near_fp` is the distance of `closest_point_near_fp` bit for bit whenever that is more than `ok`;
    /// else it is an upper bound of the true distance that is at most `ok`.
    #[test]
    fn distance_near_fp_agrees_beyond_ok() {
        let s = Surface::BSpline(Box::new(spline_patch()));
        let ((u0, u1), (v0, v1)) = s.domain();
        let fp = match &s {
            Surface::BSpline(b) => Some(b.fingerprint()),
            _ => None,
        };
        for k in 0..400 {
            let (u, v) = (u0 + (u1 - u0) * ((k * 7) % 23) as f64 / 22.0, v0 + (v1 - v0) * ((k * 11) % 17) as f64 / 16.0);
            let q = s.eval(u, v) + Vec3::new(0.3, -0.2, 0.45) * ((k % 9) as f64 - 4.0) * 1e-3 * (1 + k % 3) as f64;
            let hint = (u0 + (u1 - u0) * ((k * 3) % 5) as f64 / 4.0, v0 + (v1 - v0) * ((k * 5) % 7) as f64 / 6.0);
            let exact = s.closest_point_near_fp(q, hint, fp).2.dist(q);
            for ok in [0.0, 1e-3, 3e-3, 1e-2, 1.0] {
                let d = s.distance_near_fp(q, hint, fp, ok);
                let truth = s.closest_point_fp(q, fp).2.dist(q);
                if exact > ok {
                    assert_eq!(d.to_bits(), exact.to_bits());
                } else {
                    assert!(d <= ok && d >= truth - 1e-12, "{d} {truth} {ok}");
                }
            }
        }
    }

    /// `derivs1` has the point and the first partials of `derivs2`, bit for bit, on every surface kind.
    #[test]
    fn derivs1_matches_derivs2() {
        let prof_bs = {
            let pts: Vec<Vec3> = (0..9).map(|i| Vec3::new(3.0 + (i as f64 * 0.4).sin(), 0.0, i as f64 * 0.5)).collect();
            Curve::BSpline(crate::fit::interpolate(&pts, 3, crate::fit::Param::ChordLength).unwrap())
        };
        let mut all_s = all();
        all_s.push(Surface::BSpline(Box::new(spline_patch())));
        all_s.push(Surface::Revolution { profile: Box::new(prof_bs.clone()), axis_o: Vec3::new(0.1, -0.2, 0.3), axis: Vec3::Z });
        all_s.push(Surface::Extrusion { profile: Box::new(prof_bs), dir: Vec3::new(0.2, 0.1, 2.0) });
        all_s.push(Surface::Revolution { profile: Box::new(Curve::Line { o: Vec3::new(2.0, 0.0, 0.0), d: Vec3::new(0.3, 0.0, 1.0) }), axis_o: Vec3::ZERO, axis: Vec3::Z });
        let bits = |v: Vec3| (v.x.to_bits(), v.y.to_bits(), v.z.to_bits());
        for s in &all_s {
            let ((u0, u1), (v0, v1)) = s.domain();
            let (u0, u1) = if u0.is_finite() && u1.is_finite() { (u0, u1) } else { (-1.0, 3.0) };
            let (v0, v1) = if v0.is_finite() && v1.is_finite() { (v0, v1) } else { (-1.0, 3.0) };
            for i in 0..=12 {
                for j in 0..=12 {
                    let (u, v) = (u0 + (u1 - u0) * i as f64 / 12.0, v0 + (v1 - v0) * j as f64 / 12.0);
                    let (a, b) = (s.derivs1(u, v), s.derivs2(u, v));
                    assert_eq!((bits(a.p), bits(a.du), bits(a.dv)), (bits(b.p), bits(b.du), bits(b.dv)), "{} {u} {v}", s.kind());
                }
            }
        }
    }

    fn spline_patch() -> crate::nurbs::bsurf::BSplineSurface {
        let (nu, nv) = (4, 4);
        let ctrl: Vec<Vec3> = (0..nu * nv)
            .map(|k| {
                let (i, j) = (k / nv, k % nv);
                Vec3::new(i as f64 * 1.5, j as f64 * 1.2, ((i * 3 + j * 5) % 7) as f64 * 0.35 - 1.0)
            })
            .collect();
        crate::nurbs::bsurf::BSplineSurface::new(
            3,
            3,
            crate::nurbs::basis::clamped_uniform(nu, 3),
            crate::nurbs::basis::clamped_uniform(nv, 3),
            nu,
            nv,
            ctrl,
            None,
        )
        .unwrap()
    }

    #[test]
    fn revolution_of_circle_is_v_periodic() {
        let prof = Curve::circle(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, 0.6);
        let surf = Surface::Revolution { profile: Box::new(prof), axis_o: Vec3::ZERO, axis: Vec3::Z };
        assert_eq!(surf.periods(), (Some(TAU), Some(TAU)));
        // meridian arc crossing v = 0 on the opposite side (u = pi)
        let mer = Curve::circle(Vec3::new(-3.0, 0.0, 0.0), -Vec3::Y, 0.6);
        let pc = crate::pcurve::pcurve_of(&surf, &mer, -1.0, 1.0, 1e-6).unwrap();
        let worst = (0..=64)
            .map(|k| {
                let t = -1.0 + 2.0 * k as f64 / 64.0;
                let uv = pc.eval(t);
                surf.eval(uv.x, uv.y).dist(mer.eval(t))
            })
            .fold(0.0, f64::max);
        assert!(worst < 1e-6, "meridian pcurve deviated {worst:.3e}");
    }
}
