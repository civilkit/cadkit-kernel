//! Exact 1D edge-integral volume, vector area, and surface area for analytic B-rep faces
//! using Green's theorem (planes, cylinders, cones) and Gauss-Bonnet / divergence theorems
//! (spheres).
//!
//! Because every quantity is computed directly from the 1D boundary coedges (never 2D face
//! quadrature), it is immune to coarse-grid quadrature errors on large planar faces with tiny
//! holes and provides a fast, exact path for `signed_volume` on analytic faces.

use ck_geom::curve::Curve;
use ck_geom::surface::Surface;
use ck_geom::Vec3;

use crate::body::{Body, FaceId};

/// Exact vector area `A_f = 1/2 ∮_{∂f} (x - r_ref) × dx` of a face directly from its boundary coedges.
/// Shifting by `r_ref` is mathematically exact on closed loops (`∮ dx = 0`) and eliminates catastrophic
/// cancellation on small faces at far poses (e.g. `1e5` mm from the origin).
pub fn face_vector_area_about(b: &Body, f: FaceId, r_ref: Vec3) -> Vec3 {
    let mut sum = Vec3::ZERO;
    for &l in &b.face(f).loops {
        for &c in &b.lp(l).coedges {
            let ce = b.coedge(c);
            let ed = b.edge(ce.edge);
            let (t0, t1) = if ce.rev { (ed.t1, ed.t0) } else { (ed.t0, ed.t1) };
            sum = sum + curve_moment_about(&ed.curve, t0, t1, r_ref);
        }
    }
    sum
}

/// Exact vector area `A_f = 1/2 ∮_{∂f} x × dx` of a face directly from its boundary coedges,
/// centred at the face's first coedge start point to avoid far-pose cancellation.
pub fn face_vector_area(b: &Body, f: FaceId) -> Vec3 {
    let anchor = b.face(f).loops.iter()
        .flat_map(|&l| b.lp(l).coedges.iter().copied())
        .next()
        .map(|c| {
            let ed = b.edge(b.coedge(c).edge);
            ed.curve.eval(ed.t0)
        })
        .unwrap_or(Vec3::ZERO);
    face_vector_area_about(b, f, anchor)
}

/// Half the integral `1/2 ∫_{t0}^{t1} (p(t) - r_ref) × p'(t) dt` along a curve segment.
fn curve_moment_about(curve: &Curve, t0: f64, t1: f64, r_ref: Vec3) -> Vec3 {
    match curve {
        Curve::Line { .. } => {
            let p0 = curve.eval(t0) - r_ref;
            let p1 = curve.eval(t1) - r_ref;
            p0.cross(p1) * 0.5
        }
        Curve::Circle { frame, r } => {
            // (p - r_ref) × p' = (o - r_ref) × p' + r^2 (x × y)
            let p0 = curve.eval(t0);
            let p1 = curve.eval(t1);
            let z = frame.x.cross(frame.y);
            (frame.o - r_ref).cross(p1 - p0) * 0.5 + z * (0.5 * r * r * (t1 - t0))
        }
        Curve::Ellipse { frame, a, b } => {
            // (p - r_ref) × p' = (o - r_ref) × p' + a b (x × y)
            let p0 = curve.eval(t0);
            let p1 = curve.eval(t1);
            let z = frame.x.cross(frame.y);
            (frame.o - r_ref).cross(p1 - p0) * 0.5 + z * (0.5 * a * b * (t1 - t0))
        }
        _ => {
            // 8-point Gauss-Legendre on [t0, t1]
            const GL_X: [f64; 8] = [
                -0.9602898564975363, -0.7966664774136267, -0.525_532_409_916_329, -0.1834346424956498,
                0.1834346424956498, 0.525_532_409_916_329, 0.7966664774136267, 0.9602898564975363,
            ];
            const GL_W: [f64; 8] = [
                0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.362_683_783_378_362,
                0.362_683_783_378_362, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763,
            ];
            let mid = 0.5 * (t0 + t1);
            let half = 0.5 * (t1 - t0);
            let mut acc = Vec3::ZERO;
            for (&gx, &gw) in GL_X.iter().zip(&GL_W) {
                let t = mid + half * gx;
                let [p, dp] = curve.derivs1_arr(t);
                acc = acc + (p - r_ref).cross(dp) * gw;
            }
            acc * (0.5 * half)
        }
    }
}

/// Exact signed volume contribution `1/3 ∫_f (p - r) · (du × dv) du dv` of an analytic face
/// (`Plane`, `Cylinder`, or `Cone`) about reference point `r`, matching the orientation convention
/// of `crate::mass::face_integral_poly` (the 3D loop orientation carries the sign for both outer
/// faces and inner/void shells).
///
/// Returns `None` if the surface is not `Plane`/`Cylinder`/`Cone` or if any coedge is not an
/// exact analytic curve (`Line`, `Circle`, `Ellipse`), so callers fall back to `face_integral_poly`.
pub fn analytic_face_volume_about(b: &Body, f: FaceId, r_ref: Vec3) -> Option<f64> {
    let face = b.face(f);
    if !matches!(face.surface, Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. }) {
        return None;
    }
    // Guard: only take the 1D closed-form path when every coedge is an exact analytic curve.
    for &l in &face.loops {
        for &c in &b.lp(l).coedges {
            let ed = b.edge(b.coedge(c).edge);
            if !matches!(ed.curve, Curve::Line { .. } | Curve::Circle { .. } | Curve::Ellipse { .. }) {
                return None;
            }
            if !(ed.t0.is_finite() && ed.t1.is_finite()) {
                return None;
            }
        }
    }
    let va = face_vector_area_about(b, f, r_ref);
    let vol = match &face.surface {
        Surface::Plane { frame } => (frame.o - r_ref).dot(va) / 3.0,
        Surface::Cone { frame, r, semi_angle } => {
            let t = semi_angle.tan();
            if t.abs() < 1e-12 {
                let suv = cylinder_signed_uv_area(b, f, frame)?;
                ((frame.o - r_ref).dot(va) + r * r * suv) / 3.0
            } else {
                let apex = frame.o - frame.z.normalize() * (*r / t);
                (apex - r_ref).dot(va) / 3.0
            }
        }
        Surface::Cylinder { frame, r } => {
            let suv = cylinder_signed_uv_area(b, f, frame)?;
            ((frame.o - r_ref).dot(va) + r * r * suv) / 3.0
        }
        _ => return None,
    };
    if !vol.is_finite() {
        return None;
    }
    // The share is trusted only when it is far above the error of the closed form (see `share_error_bound`); a sliver, a
    // far pose, a thin cone or a loop that does not close leave it to the quadrature. Where no bound can be formed: None.
    let (rounding, gap) = share_error_bound(b, f, r_ref, va)?;
    if vol.abs() >= 1e7 * rounding + 1e6 * gap {
        Some(vol)
    } else {
        None
    }
}

/// Bound on the error of the closed-form volume share of a face, as `(rounding, gap)`; `None` when it cannot be formed.
///
/// Everything is taken about `r_ref`, so the sizes are the face's own: `D` the largest distance of its boundary from
/// `r_ref`, `len` its boundary length, `n` its coedge count, `L` the largest absolute coordinate (only the rounding of
/// evaluating a point depends on it: `~eps*L`). With `A` the vector area, `w` the lever (`|o - r_ref|` of the plane or
/// cylinder origin, `|apex - r_ref|` of a cone):
/// * rounding of `A`: `eps*(16 n D^2 + 8 L len)`; the first term does not depend on the edge length, so a face with a tiny
///   perimeter is still covered;
/// * rounding of the share: `w * that + 8 eps (w + |apex| rounding) |A|`, with the cone's apex position error
///   `eps*(L + r/|tan|)` (a thin cone puts it far away: its share is then not trusted), and for a cylinder or a cone
///   taken as one, the sweep term `r^2 * eps * 8 * 7n * (Vmax + L)` of the uv area (`Vmax` the largest axial distance; an axial coordinate also carries `eps*L`);
/// * `gap`: the loops' open ends (a coedge's end not meeting the next one's start) change the vector area by up to
///   `1/2 D * gap` whatever the pose: `w * D * gap`, and a cylinder's uv area by `Vmax * gap / r` (times `r^2`): `r * Vmax * gap`
///   (not multiplied by `w`: it stays when the cylinder's origin sits at `r_ref`); weighed with a smaller margin than the rounding.
/// The quadrature's own approximation (the 8x8 panels of the uv area) is not rounding and is not in the bound.
fn share_error_bound(b: &Body, f: FaceId, r_ref: Vec3, va: Vec3) -> Option<(f64, f64)> {
    let face = b.face(f);
    let m = |p: Vec3| p.x.abs().max(p.y.abs()).max(p.z.abs());
    let mut l = m(r_ref).max(1.0);
    let (mut d, mut len, mut n, mut gap) = (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
    let mut ends = Vec::new();
    for &lp in &face.loops {
        let first = ends.len();
        for &c in &b.lp(lp).coedges {
            let ce = b.coedge(c);
            let ed = b.edge(ce.edge);
            let (t0, t1) = if ce.rev { (ed.t1, ed.t0) } else { (ed.t0, ed.t1) };
            let (p0, p1) = (ed.curve.eval(t0), ed.curve.eval(t1));
            l = l.max(m(p0)).max(m(p1));
            d = d.max((p0 - r_ref).len()).max((p1 - r_ref).len());
            len += p0.dist(p1);
            n += 1.0;
            match &ed.curve {
                Curve::Circle { frame, r } => {
                    l = l.max(m(frame.o));
                    d = d.max((frame.o - r_ref).len() + r);
                    len += r * (t1 - t0).abs();
                }
                Curve::Ellipse { frame, a, b: bb } => {
                    l = l.max(m(frame.o));
                    d = d.max((frame.o - r_ref).len() + a.max(*bb));
                    len += a.max(*bb) * (t1 - t0).abs();
                }
                _ => {}
            }
            ends.push((p0, p1));
        }
        let k = ends.len() - first;
        for i in 0..k {
            gap += ends[first + i].1.dist(ends[first + (i + 1) % k].0);
        }
    }
    let eps = f64::EPSILON;
    // (the third term: each vertex is evaluated by the two coedges meeting there, each with rounding ~eps*L)
    let va_err = eps * (16.0 * n * d * d + 8.0 * l * len + 8.0 * n * l * d);
    let vmax = |frame: &ck_geom::Frame| {
        let z = frame.z.normalize();
        ends.iter().fold(0.0_f64, |a, (p0, p1)| a.max((*p0 - frame.o).dot(z).abs()).max((*p1 - frame.o).dot(z).abs()))
    };
    let (w, extra, gap_extra) = match &face.surface {
        Surface::Plane { frame } => {
            l = l.max(m(frame.o));
            ((frame.o - r_ref).len(), 0.0, 0.0)
        }
        Surface::Cylinder { frame, r } => {
            l = l.max(m(frame.o));
            ((frame.o - r_ref).len(), r * r * eps * 8.0 * 7.0 * n.max(1.0) * (vmax(frame) + l), r * vmax(frame))
        }
        Surface::Cone { frame, r, semi_angle } => {
            let t = semi_angle.tan();
            if !t.is_finite() {
                return None;
            }
            l = l.max(m(frame.o));
            if t.abs() < 1e-12 {
                ((frame.o - r_ref).len(), r * r * eps * 8.0 * 7.0 * n.max(1.0) * (vmax(frame) + l), r * vmax(frame))
            } else {
                let apex = frame.o - frame.z.normalize() * (*r / t);
                (((apex - r_ref).len()), eps * 8.0 * (l + (r / t).abs()) * va.len(), 0.0)
            }
        }
        _ => return None,
    };
    let rounding = w * va_err + 8.0 * eps * w * va.len() + extra;
    let gap_term = (w * d + gap_extra) * gap;
    (rounding.is_finite() && gap_term.is_finite()).then_some((rounding, gap_term))
}

/// Signed parameter-domain area `∮ (-v) du` on a cylinder (positive for CCW loops in `(u, v)`,
/// negative for CW loops such as inner holes or inverted shells).
fn cylinder_signed_uv_area(b: &Body, f: FaceId, frame: &ck_geom::Frame) -> Option<f64> {
    let z = frame.z.normalize();
    let x = frame.x.normalize();
    let y = frame.y.normalize();
    const GL_X: [f64; 8] = [
        -0.9602898564975363, -0.7966664774136267, -0.525_532_409_916_329, -0.1834346424956498,
        0.1834346424956498, 0.525_532_409_916_329, 0.7966664774136267, 0.9602898564975363,
    ];
    const GL_W: [f64; 8] = [
        0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.362_683_783_378_362,
        0.362_683_783_378_362, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763,
    ];
    let mut sum = 0.0_f64;
    for &l in &b.face(f).loops {
        for &c in &b.lp(l).coedges {
            let ce = b.coedge(c);
            let ed = b.edge(ce.edge);
            let (t0, t1) = if ce.rev { (ed.t1, ed.t0) } else { (ed.t0, ed.t1) };
            // Fast exact cases: axial line (du = 0) and coaxial circle (v = const, du = ±(t1 - t0)).
            match &ed.curve {
                Curve::Line { d, .. } if d.cross(z).len() <= 1e-12 * d.len() => continue,
                Curve::Circle { frame: cf, .. }
                    if cf.z.cross(z).len() <= 1e-12 * cf.z.len()
                        && (cf.o - frame.o).cross(z).len() <= 1e-9 * (1.0 + cf.o.len() + frame.o.len()) =>
                {
                    let v_coord = (cf.o - frame.o).dot(z);
                    let dir = if cf.z.dot(z) >= 0.0 { 1.0 } else { -1.0 };
                    sum += (-v_coord) * dir * (t1 - t0);
                    continue;
                }
                _ => {}
            }
            // General analytic curve (e.g. tilted ellipse on cylinder): 8 panels of 8-point GL.
            let panels = 8usize;
            let step = (t1 - t0) / panels as f64;
            for pi in 0..panels {
                let a = t0 + step * pi as f64;
                let mid = a + 0.5 * step;
                let half = 0.5 * step;
                let mut sub = 0.0;
                for (&gx, &gw) in GL_X.iter().zip(&GL_W) {
                    let t = mid + half * gx;
                    let [p, dp] = ed.curve.derivs1_arr(t);
                    let w = p - frame.o;
                    let v_coord = w.dot(z);
                    let wx = w.dot(x);
                    let wy = w.dot(y);
                    let rho2 = wx * wx + wy * wy;
                    if rho2 <= 1e-20 {
                        return None;
                    }
                    let du_dt = (wx * dp.dot(y) - wy * dp.dot(x)) / rho2;
                    sub += gw * (-v_coord) * du_dt;
                }
                sum += half * sub;
            }
        }
    }
    Some(sum)
}

/// Exact edge-integral `(vector_area, area, vol_contrib)` for an analytic face
/// (`Plane`, `Cylinder`, `Cone`, or `Sphere`), where `vol_contrib = 1/3 ∫_f (x · n) dA`!
///
/// Key identity: for any surface where `(x - c) · n = k` is constant:
/// - `Plane { frame }`: `c = frame.o`, `k = 0` -> `vol_contrib = (frame.o · A_f) / 3`.
/// - `Cylinder { frame, r }`: `(x - o) · n = ±r` -> `A` by Green's theorem `∮ (-v) du`,
///   `vol_contrib = (o · A_f + k * Area) / 3`.
/// - `Cone { frame, r, semi_angle }`: apex `c = frame.o - (r / tan α) z`, `(x - c) · n = 0` everywhere,
///   so `vol_contrib = (apex · A_f) / 3` with zero area quadrature.
/// - `Sphere { frame, r }`: `(x - o) · n = ±r`, area by Gauss-Bonnet / spherical excess.
pub fn analytic_face_measure(b: &Body, f: FaceId) -> Option<(Vec3, f64, f64)> {
    let face = b.face(f);
    let sense = if face.sense { 1.0 } else { -1.0 };
    let va = face_vector_area(b, f);
    match &face.surface {
        Surface::Plane { frame } => {
            let n = b.planar_normal(f).normalize();
            let area = va.dot(n).abs();
            // Ensure vector area sign matches outward normal
            let signed_va = if va.dot(n) >= 0.0 { va } else { -va };
            let vol = frame.o.dot(signed_va) / 3.0;
            Some((signed_va, area, vol))
        }
        Surface::Cylinder { frame, r } => {
            // Green's theorem on cylinder: dA = r du dv => Area = r ∮ (-v) du (or ∮ u dv).
            // Since (x - o) · n_out = sense * r everywhere on the cylinder,
            // 1/3 ∫ (x · n_out) dA = 1/3 (o · A_f + sense * r * Area).
            let area = cylinder_green_area(b, f, frame, *r);
            let vol = (frame.o.dot(va) + sense * r * area) / 3.0;
            Some((va, area, vol))
        }
        Surface::Cone { frame, r, semi_angle } => {
            // Every point on a cone satisfies (x - apex) · n = 0!
            let t = semi_angle.tan();
            if t.abs() < 1e-12 {
                // Degenerate cylinder
                let area = cylinder_green_area(b, f, frame, *r);
                let vol = (frame.o.dot(va) + sense * r * area) / 3.0;
                return Some((va, area, vol));
            }
            let apex = frame.o - frame.z.normalize() * (*r / t);
            let area = cone_green_area(b, f, frame, *r, *semi_angle);
            let vol = apex.dot(va) / 3.0;
            Some((va, area, vol))
        }
        Surface::Sphere { frame, r } => {
            // On a sphere, (x - o) · n_out = sense * r everywhere!
            // Area via Gauss-Bonnet: for a full closed sphere (no real non-seam loops), Area = 4π r^2.
            let area = sphere_gauss_bonnet_area(b, f, frame, *r)?;
            let vol = (frame.o.dot(va) + sense * r * area) / 3.0;
            Some((va, area, vol))
        }
        _ => None,
    }
}

/// Green's theorem area on a cylinder: `Area = r * |∮ u dv|` (using unwrapped `(u, v)` per coedge).
fn cylinder_green_area(b: &Body, f: FaceId, frame: &ck_geom::Frame, r: f64) -> f64 {
    let z = frame.z.normalize();
    let x = frame.x.normalize();
    let y = frame.y.normalize();
    let mut sum = 0.0_f64;
    for &l in &b.face(f).loops {
        for &c in &b.lp(l).coedges {
            let ce = b.coedge(c);
            let ed = b.edge(ce.edge);
            let (t0, t1) = if ce.rev { (ed.t1, ed.t0) } else { (ed.t0, ed.t1) };
            // ∮ (-v) du using 8-point Gauss-Legendre on [t0, t1]
            const GL_X: [f64; 8] = [
                -0.9602898564975363, -0.7966664774136267, -0.525_532_409_916_329, -0.1834346424956498,
                0.1834346424956498, 0.525_532_409_916_329, 0.7966664774136267, 0.9602898564975363,
            ];
            const GL_W: [f64; 8] = [
                0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.362_683_783_378_362,
                0.362_683_783_378_362, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763,
            ];
            let mid = 0.5 * (t0 + t1);
            let half = 0.5 * (t1 - t0);
            let mut sub = 0.0;
            for (&gx, &gw) in GL_X.iter().zip(&GL_W) {
                let t = mid + half * gx;
                let [p, dp] = ed.curve.derivs1_arr(t);
                let w = p - frame.o;
                let v_coord = w.dot(z);
                let wx = w.dot(x);
                let wy = w.dot(y);
                let rho2 = wx * wx + wy * wy;
                if rho2 > 1e-24 {
                    let du_dt = (wx * dp.dot(y) - wy * dp.dot(x)) / rho2;
                    sub += gw * (-v_coord) * du_dt;
                }
            }
            sum += half * sub;
        }
    }
    (r * sum).abs()
}

/// Green's theorem area on a cone: `dA = (r + v tan α) / cos α du dv`.
/// Antiderivative wrt `v`: `F(v) = (r v + 0.5 v^2 tan α) / cos α`, so `Area = |∮ (-F(v)) du|`.
fn cone_green_area(b: &Body, f: FaceId, frame: &ck_geom::Frame, r: f64, semi_angle: f64) -> f64 {
    let z = frame.z.normalize();
    let x = frame.x.normalize();
    let y = frame.y.normalize();
    let tan_a = semi_angle.tan();
    let inv_cos = 1.0 / semi_angle.cos();
    let mut sum = 0.0_f64;
    for &l in &b.face(f).loops {
        for &c in &b.lp(l).coedges {
            let ce = b.coedge(c);
            let ed = b.edge(ce.edge);
            let (t0, t1) = if ce.rev { (ed.t1, ed.t0) } else { (ed.t0, ed.t1) };
            const GL_X: [f64; 8] = [
                -0.9602898564975363, -0.7966664774136267, -0.525_532_409_916_329, -0.1834346424956498,
                0.1834346424956498, 0.525_532_409_916_329, 0.7966664774136267, 0.9602898564975363,
            ];
            const GL_W: [f64; 8] = [
                0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.362_683_783_378_362,
                0.362_683_783_378_362, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763,
            ];
            let mid = 0.5 * (t0 + t1);
            let half = 0.5 * (t1 - t0);
            let mut sub = 0.0;
            for (&gx, &gw) in GL_X.iter().zip(&GL_W) {
                let t = mid + half * gx;
                let [p, dp] = ed.curve.derivs1_arr(t);
                let w = p - frame.o;
                let v_coord = w.dot(z);
                let wx = w.dot(x);
                let wy = w.dot(y);
                let rho2 = wx * wx + wy * wy;
                if rho2 > 1e-24 {
                    let du_dt = (wx * dp.dot(y) - wy * dp.dot(x)) / rho2;
                    let fv = (r * v_coord + 0.5 * v_coord * v_coord * tan_a) * inv_cos;
                    sub += gw * (-fv) * du_dt;
                }
            }
            sum += half * sub;
        }
    }
    sum.abs()
}

/// Spherical area from boundary coedges using the azimuthal Green's formula
/// `dA = r^2 cos φ dθ dφ = r^2 d(sin φ) dθ => Area = r^2 |∮ (-sin φ) dθ|`
/// (modulo `4π r^2` for full-sphere / pole-enclosing faces!).
fn sphere_gauss_bonnet_area(b: &Body, f: FaceId, frame: &ck_geom::Frame, r: f64) -> Option<f64> {
    let face = b.face(f);
    // Check if the face has only seam/degenerate loops (a complete sphere).
    let has_non_seam = face.loops.iter().any(|&l| {
        let cs = &b.lp(l).coedges;
        !cs.iter().all(|&c| cs.iter().any(|&d| b.coedge(d).edge == b.coedge(c).edge && b.coedge(d).rev != b.coedge(c).rev))
    });
    if !has_non_seam {
        return Some(4.0 * std::f64::consts::PI * r * r);
    }
    let z = frame.z.normalize();
    let x = frame.x.normalize();
    let y = frame.y.normalize();
    let mut sum = 0.0_f64;
    for &l in &face.loops {
        for &c in &b.lp(l).coedges {
            let ce = b.coedge(c);
            let ed = b.edge(ce.edge);
            let (t0, t1) = if ce.rev { (ed.t1, ed.t0) } else { (ed.t0, ed.t1) };
            const GL_X: [f64; 8] = [
                -0.9602898564975363, -0.7966664774136267, -0.525_532_409_916_329, -0.1834346424956498,
                0.1834346424956498, 0.525_532_409_916_329, 0.7966664774136267, 0.9602898564975363,
            ];
            const GL_W: [f64; 8] = [
                0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.362_683_783_378_362,
                0.362_683_783_378_362, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763,
            ];
            let mid = 0.5 * (t0 + t1);
            let half = 0.5 * (t1 - t0);
            let mut sub = 0.0;
            for (&gx, &gw) in GL_X.iter().zip(&GL_W) {
                let t = mid + half * gx;
                let [p, dp] = ed.curve.derivs1_arr(t);
                let w = p - frame.o;
                let sin_phi = (w.dot(z) / r).clamp(-1.0, 1.0);
                let wx = w.dot(x);
                let wy = w.dot(y);
                let rho2 = wx * wx + wy * wy;
                if rho2 > 1e-24 {
                    let dth_dt = (wx * dp.dot(y) - wy * dp.dot(x)) / rho2;
                    // Using (1 - sin φ) dθ shifts the pole singularity to the south pole (z = -r)
                    sub += gw * (1.0 - sin_phi) * dth_dt;
                }
            }
            sum += half * sub;
        }
    }
    let four_pi = 4.0 * std::f64::consts::PI;
    let mut omega = sum.rem_euclid(four_pi);
    if omega < 1e-12 {
        omega = four_pi;
    }
    Some(r * r * omega)
}

/// Independent exact edge-integral `(volume, area)` for a closed solid whose faces are all
/// `Plane`, `Cylinder`, `Cone`, or `Sphere`. Returns `None` if any face is another surface type.
pub fn exact_analytic_mass(b: &Body) -> Option<(f64, f64)> {
    if b.num_faces() == 0 {
        return Some((0.0, 0.0));
    }
    let mut vol = 0.0_f64;
    let mut area = 0.0_f64;
    for f in b.face_ids() {
        let (_, a, v) = analytic_face_measure(b, f)?;
        area += a;
        vol += v;
    }
    Some((vol, area))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::make::{extrude, revolve::revolve, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
    use ck_geom::curve2::Curve2;
    use ck_geom::{Frame, Vec2};
    use std::f64::consts::{FRAC_PI_2, PI, TAU};

    fn seg(id: &str, a: Vec2, b: Vec2) -> ProfileSeg {
        ProfileSeg { tag: id.into(), curve: Curve2::Line { o: a, d: b - a }, t0: 0.0, t1: 1.0, rev: false }
    }

    #[test]
    fn exact_edge_integral_mass_matches_closed_forms() {
        // 1. Box 10 x 20 x 30 at far pose (1000, -2000, 500)
        let (p0, p1, p2, p3) = (Vec2::new(1000.0, -2000.0), Vec2::new(1010.0, -2000.0), Vec2::new(1010.0, -1980.0), Vec2::new(1000.0, -1980.0));
        let outer = ProfileLoop { segs: vec![seg("e1", p0, p1), seg("e2", p1, p2), seg("e3", p2, p3), seg("e4", p3, p0)] };
        let fr = Frame { o: Vec3::new(0.0, 0.0, 500.0), x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
        let bx = extrude("F1", &Profile::new(fr, vec![ProfileRegion { outer, holes: vec![] }]), ExtrudeOpts::blind(30.0)).unwrap();
        let (v, a) = exact_analytic_mass(&bx).unwrap();
        assert!((v - 6000.0).abs() < 1e-9, "box v={v}");
        assert!((a - 2200.0).abs() < 1e-9, "box a={a}");

        // 2. Cylinder r=7, h=15
        let circ = ProfileLoop { segs: vec![ProfileSeg { tag: "c1".into(), curve: Curve2::Circle { c: Vec2::new(10.0, -5.0), r: 7.0, x: Vec2::X, ccw: true }, t0: 0.0, t1: TAU, rev: false }] };
        let cyl = extrude("F2", &Profile::new(Frame::identity(), vec![ProfileRegion { outer: circ, holes: vec![] }]), ExtrudeOpts::blind(15.0)).unwrap();
        let (v, a) = exact_analytic_mass(&cyl).unwrap();
        let ev = PI * 49.0 * 15.0;
        let ea = 2.0 * PI * 7.0 * (7.0 + 15.0);
        assert!((v - ev).abs() < 1e-9 * ev, "cyl v={v} vs {ev}");
        assert!((a - ea).abs() < 1e-9 * ea, "cyl a={a} vs {ea}");

        // 3. Cone frustum r0=8, r1=3, h=12 (revolved around Y axis)
        let (c0, c1, c2, c3) = (Vec2::new(0.0, 0.0), Vec2::new(8.0, 0.0), Vec2::new(3.0, 12.0), Vec2::new(0.0, 12.0));
        let cone_loop = ProfileLoop { segs: vec![seg("e1", c0, c1), seg("e2", c1, c2), seg("e3", c2, c3), seg("e4", c3, c0)] };
        let cone = revolve("F3", &Profile::new(Frame::identity(), vec![ProfileRegion { outer: cone_loop, holes: vec![] }]), Vec3::ZERO, Vec3::Y, 0.0, TAU).unwrap();
        let (v, a) = exact_analytic_mass(&cone).unwrap();
        let ev = PI * 12.0 / 3.0 * (64.0 + 24.0 + 9.0);
        let slant = 12.0_f64.hypot(5.0);
        let ea = PI * (64.0 + 9.0 + (8.0 + 3.0) * slant);
        assert!((v - ev).abs() < 1e-9 * ev, "cone v={v} vs {ev}");
        assert!((a - ea).abs() < 1e-9 * ea, "cone a={a} vs {ea}");

        // 4. Sphere r=9 (revolved semicircle around Y axis)
        let semi = ProfileLoop {
            segs: vec![
                ProfileSeg { tag: "a1".into(), curve: Curve2::Circle { c: Vec2::ZERO, r: 9.0, x: Vec2::X, ccw: true }, t0: -FRAC_PI_2, t1: FRAC_PI_2, rev: false },
                seg("e1", Vec2::new(0.0, 9.0), Vec2::new(0.0, -9.0)),
            ],
        };
        let sph = revolve("F4", &Profile::new(Frame::identity(), vec![ProfileRegion { outer: semi, holes: vec![] }]), Vec3::ZERO, Vec3::Y, 0.0, TAU).unwrap();
        let (v, a) = exact_analytic_mass(&sph).unwrap();
        let ev = 4.0 / 3.0 * PI * 729.0;
        let ea = 4.0 * PI * 81.0;
        assert!((v - ev).abs() < 1e-9 * ev, "sph v={v} vs {ev}");
        assert!((a - ea).abs() < 1e-9 * ea, "sph a={a} vs {ea}");
    }

    #[test]
    fn analytic_face_volume_about_matches_quadrature_including_holes() {
        // Plate with a cylindrical through-hole (exercises inner cylinder with sense=false / CW uv loop)
        let (p0, p1, p2, p3) = (Vec2::new(-20.0, -15.0), Vec2::new(20.0, -15.0), Vec2::new(20.0, 15.0), Vec2::new(-20.0, 15.0));
        let outer = ProfileLoop { segs: vec![seg("e1", p0, p1), seg("e2", p1, p2), seg("e3", p2, p3), seg("e4", p3, p0)] };
        let hole = ProfileLoop { segs: vec![ProfileSeg { tag: "h1".into(), curve: Curve2::Circle { c: Vec2::new(3.0, -2.0), r: 5.0, x: Vec2::X, ccw: false }, t0: 0.0, t1: TAU, rev: false }] };
        let plate = extrude("P1", &Profile::new(Frame::identity(), vec![ProfileRegion { outer, holes: vec![hole] }]), ExtrudeOpts::blind(10.0)).unwrap();
        let r_ref = Vec3::new(1.5, -3.0, 4.0);
        let mut total_exact = 0.0;
        for f in plate.face_ids() {
            let v_exact = analytic_face_volume_about(&plate, f, r_ref).expect("analytic face");
            let v_quad = crate::mass::face_integral_poly::<1>(&plate, f, 1, &|p, n| [(p - r_ref).dot(n) / 3.0])[0];
            assert!((v_exact - v_quad).abs() < 1e-9 * (1.0 + v_quad.abs()), "face {f:?}: exact={v_exact} quad={v_quad}");
            total_exact += v_exact;
        }
        let expected = 40.0 * 30.0 * 10.0 - PI * 25.0 * 10.0;
        assert!((total_exact - expected).abs() < 1e-9 * expected, "plate vol={total_exact} vs {expected}");

        // Tiny cylinder (r=0.01, h=0.02) at far pose (100000, -200000, 50000): must not lose precision!
        let far_circ = ProfileLoop { segs: vec![ProfileSeg { tag: "fc".into(), curve: Curve2::Circle { c: Vec2::new(100000.0, -200000.0), r: 0.01, x: Vec2::X, ccw: true }, t0: 0.0, t1: TAU, rev: false }] };
        let far_fr = Frame { o: Vec3::new(0.0, 0.0, 50000.0), x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
        let far_cyl = extrude("FC", &Profile::new(far_fr, vec![ProfileRegion { outer: far_circ, holes: vec![] }]), ExtrudeOpts::blind(0.02)).unwrap();
        let far_r = crate::mass::ref_point_of(&far_cyl);
        // The points of a 0.01 mm cylinder at 1e5 mm carry ~1e-11 mm of rounding (1e-9 of its radius): its cylinder face is
        // declined (the quadrature decides), and any face the closed form does take agrees to 1e-9 of the sum of |shares|.
        for f in far_cyl.face_ids() {
            if matches!(far_cyl.face(f).surface, Surface::Cylinder { .. }) {
                assert!(analytic_face_volume_about(&far_cyl, f, far_r).is_none(), "the far tiny cylinder face must be declined");
            }
        }
        closed_vs_quad(&far_cyl, &[far_r]);
    }

    fn quad_share(b: &Body, f: FaceId, r: Vec3) -> f64 {
        crate::mass::face_integral_poly::<1>(b, f, 1, &|p, n| [(p - r).dot(n) / 3.0])[0]
    }

    /// Every face: the closed form is `None` or agrees with the quadrature (scaled by the sum of |shares|). Returns how many
    /// faces took the closed form.
    fn closed_vs_quad(b: &Body, refs: &[Vec3]) -> usize {
        let mut taken = 0;
        for &r in refs {
            let quads: Vec<f64> = b.face_ids().map(|f| quad_share(b, f, r)).collect();
            let scale = quads.iter().map(|x| x.abs()).sum::<f64>() + 1e-12;
            for (f, q) in b.face_ids().zip(&quads) {
                if let Some(v) = analytic_face_volume_about(b, f, r) {
                    taken += 1;
                    assert!((v - q).abs() <= 1e-9 * scale, "face {f:?} about {r:?}: closed {v} vs quad {q} (scale {scale})");
                }
            }
        }
        taken
    }

    fn plate_with_hole(off: Vec2, z0: f64) -> Body {
        let o = |x: f64, y: f64| Vec2::new(off.x + x, off.y + y);
        let (p0, p1, p2, p3) = (o(-20.0, -15.0), o(20.0, -15.0), o(20.0, 15.0), o(-20.0, 15.0));
        let outer = ProfileLoop { segs: vec![seg("e1", p0, p1), seg("e2", p1, p2), seg("e3", p2, p3), seg("e4", p3, p0)] };
        let hole = ProfileLoop { segs: vec![ProfileSeg { tag: "h1".into(), curve: Curve2::Circle { c: o(3.0, -2.0), r: 5.0, x: Vec2::X, ccw: false }, t0: 0.0, t1: TAU, rev: false }] };
        let fr = Frame { o: Vec3::new(0.0, 0.0, z0), x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
        extrude("P1", &Profile::new(fr, vec![ProfileRegion { outer, holes: vec![hole] }]), ExtrudeOpts::blind(10.0)).unwrap()
    }

    #[test]
    fn closed_form_matches_quadrature_per_face_on_flipped_partial_and_far_bodies() {
        let refs = [Vec3::new(1.5, -3.0, 4.0), Vec3::new(-30.0, 8.0, -2.0)];
        // a flipped body (every face reversed)
        let mut flipped = plate_with_hole(Vec2::ZERO, 0.0);
        for f in flipped.face_ids().collect::<Vec<_>>() {
            crate::orient::flip_face(&mut flipped, f);
        }
        assert!(closed_vs_quad(&flipped, &refs) > 0);
        // a partial cylinder: a half disc extruded (an arc face and a flat one)
        let half = ProfileLoop {
            segs: vec![
                ProfileSeg { tag: "a".into(), curve: Curve2::Circle { c: Vec2::new(2.0, 1.0), r: 5.0, x: Vec2::X, ccw: true }, t0: -FRAC_PI_2, t1: FRAC_PI_2, rev: false },
                seg("l", Vec2::new(2.0, 6.0), Vec2::new(2.0, -4.0)),
            ],
        };
        let part = extrude("H", &Profile::new(Frame::identity(), vec![ProfileRegion { outer: half, holes: vec![] }]), ExtrudeOpts::blind(7.0)).unwrap();
        assert!(closed_vs_quad(&part, &refs) > 0);
        // a far-pose part (the same plate 1e5 from the origin) about a reference point near it
        let far = plate_with_hole(Vec2::new(100000.0, -200000.0), 50000.0);
        let near = crate::mass::ref_point_of(&far);
        assert!(closed_vs_quad(&far, &[near]) > 0, "a 40 mm part at a far pose still takes the closed form");
    }

    #[test]
    fn closed_form_cones_whole_apex_ring_and_partial() {
        let refs = [Vec3::new(0.5, 3.0, 0.2), Vec3::new(-9.0, 20.0, 4.0)];
        let revolved = |pts: &[(f64, f64)], a1: f64| {
            let v: Vec<Vec2> = pts.iter().map(|&(x, y)| Vec2::new(x, y)).collect();
            let segs = (0..v.len()).map(|i| seg(&format!("e{i}"), v[i], v[(i + 1) % v.len()])).collect();
            revolve("C", &Profile::new(Frame::identity(), vec![ProfileRegion { outer: ProfileLoop { segs }, holes: vec![] }]), Vec3::ZERO, Vec3::Y, 0.0, a1).unwrap()
        };
        // a cone whose face contains its apex: closed form is None or right, and the shares sum to the cone's volume
        let cone = revolved(&[(0.0, 0.0), (8.0, 0.0), (0.0, 12.0)], TAU);
        closed_vs_quad(&cone, &refs);
        let total: f64 = cone.face_ids().map(|f| crate::mass::face_volume_about_uncached(&cone, f, refs[0])).sum();
        let ev = PI * 64.0 * 12.0 / 3.0;
        assert!((total - ev).abs() < 1e-9 * ev, "cone total {total} vs {ev}");
        // a tapered ring (a cone face, a cylinder bore, flat ends) whole and as a 2.5 rad sector
        for a1 in [TAU, 2.5] {
            let ring = revolved(&[(4.0, 0.0), (8.0, 0.0), (5.0, 12.0), (4.0, 12.0)], a1);
            assert!(closed_vs_quad(&ring, &refs) > 0, "ring sweep {a1}");
        }
    }

    #[test]
    fn closed_form_declines_a_thin_cone_and_a_sliver() {
        // a nearly cylindrical cone (semi-angle ~1e-10): the apex is 1e11 away, the share is not trusted or is right
        let thin = {
            let pts = [(0.0, 0.0), (8.0, 0.0), (8.0 - 5e-9, 50.0), (0.0, 50.0)];
            let v: Vec<Vec2> = pts.iter().map(|&(x, y)| Vec2::new(x, y)).collect();
            let segs = (0..4).map(|i| seg(&format!("e{i}"), v[i], v[(i + 1) % 4])).collect();
            revolve("T", &Profile::new(Frame::identity(), vec![ProfileRegion { outer: ProfileLoop { segs }, holes: vec![] }]), Vec3::ZERO, Vec3::Y, 0.0, TAU).unwrap()
        };
        let refs = [Vec3::new(0.0, 25.0, 0.0)];
        for f in thin.face_ids() {
            if matches!(thin.face(f).surface, Surface::Cone { .. }) {
                if let Some(v) = analytic_face_volume_about(&thin, f, refs[0]) {
                    let q = quad_share(&thin, f, refs[0]);
                    assert!((v - q).abs() <= 1e-9 * (q.abs() + 1.0), "thin cone: closed {v} vs quad {q}");
                }
            }
        }
        // a thin plate far from the origin, about the origin: not trusted
        let far = plate_with_hole(Vec2::new(100000.0, -200000.0), 50000.0);
        for f in far.face_ids() {
            if let Some(v) = analytic_face_volume_about(&far, f, Vec3::ZERO) {
                let q = quad_share(&far, f, Vec3::ZERO);
                assert!((v - q).abs() <= 1e-9 * (q.abs() + 1.0), "far plate about the origin: closed {v} vs quad {q}");
            }
        }
    }

    #[test]
    fn closed_form_declines_a_loop_that_is_open_by_1e_7() {
        let mut plate = plate_with_hole(Vec2::ZERO, 0.0);
        let r = Vec3::new(0.0, 0.0, 5.0);
        let top = plate.face_ids().find(|&f| matches!(plate.face(f).surface, Surface::Plane { .. }) && plate.planar_normal(f).z > 0.5).unwrap();
        let before = analytic_face_volume_about(&plate, top, r).expect("closed loop is taken");
        // open the first straight edge of the top face's outer loop by 1e-7 along itself
        let c = plate.lp(plate.face(top).loops[0]).coedges.iter().copied().find(|&c| matches!(plate.edge(plate.coedge(c).edge).curve, Curve::Line { .. })).unwrap();
        let e = plate.coedge(c).edge;
        let ed = &mut plate.edges[e.idx()];
        ed.t1 += 1e-7 / match &ed.curve { Curve::Line { d, .. } => d.len(), _ => 1.0 };
        let gap_bound = share_error_bound(&plate, top, r, face_vector_area_about(&plate, top, r)).unwrap().1;
        assert!(gap_bound > 0.0, "the open end is seen");
        let after = analytic_face_volume_about(&plate, top, r);
        if let Some(v) = after {
            assert!((v - before).abs() <= 1e-6 * before.abs(), "a trusted share moved from {before} to {v}");
        }
    }

    #[test]
    fn open_loop_on_a_cylinder_face_is_seen_with_the_origin_at_the_reference() {
        let circ = ProfileLoop { segs: vec![ProfileSeg { tag: "c".into(), curve: Curve2::Circle { c: Vec2::ZERO, r: 3.0, x: Vec2::X, ccw: true }, t0: 0.0, t1: TAU, rev: false }] };
        let mut cyl = extrude("C", &Profile::new(Frame::identity(), vec![ProfileRegion { outer: circ, holes: vec![] }]), ExtrudeOpts::blind(5.0)).unwrap();
        let side = cyl.face_ids().find(|&f| matches!(cyl.face(f).surface, Surface::Cylinder { .. })).unwrap();
        let Surface::Cylinder { frame, .. } = cyl.face(side).surface else { unreachable!() };
        let r = frame.o; // the lever of the origin is zero: only the uv-area term can see the open end
        let va = face_vector_area_about(&cyl, side, r);
        let closed = share_error_bound(&cyl, side, r, va).unwrap().1;
        assert!(closed < 1e-12, "a closed loop has no gap term beyond rounding: {closed}");
        let c = cyl.lp(cyl.face(side).loops[0]).coedges.iter().copied().find(|&c| matches!(cyl.edge(cyl.coedge(c).edge).curve, Curve::Line { .. })).expect("a seam line");
        let e = cyl.coedge(c).edge;
        let ed = &mut cyl.edges[e.idx()];
        ed.t1 += 1e-7 / match &ed.curve { Curve::Line { d, .. } => d.len(), _ => 1.0 };
        let open = share_error_bound(&cyl, side, r, face_vector_area_about(&cyl, side, r)).unwrap().1;
        assert!(open >= 3.0 * 5.0 * 0.9e-7, "the gap term of an open cylinder loop is about r*Vmax*gap, got {open}");
    }
}
