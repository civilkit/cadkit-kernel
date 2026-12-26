//! Surface-surface intersection (ck-ops/src/intersect/ss.rs).
//!
//! Analytic cases (exact carriers, untrimmed):
//! - plane/plane → line; coincident planes → `Coincident`
//! - plane/cylinder → 0-2 axial lines, circle (perpendicular), ellipse
//! - plane/sphere → circle
//! - plane/cone → circle, ellipse (closed-form axes from the meridian
//!   generators), 2 generator lines through the apex; parabola/hyperbola
//!   fall through to marching
//! - plane/torus → 1-2 latitude circles (perpendicular) or the 2 meridian
//!   circles (plane through the axis)
//! - cylinder/cylinder with parallel axes → lines; coaxial → `Coincident`
//!   (same radius) or disjoint
//! - coaxial cylinder/cone/sphere pairs and sphere/sphere → circles, by
//!   intersecting the meridian profiles
//! - everything else: marching SSI (grid seeds + predictor/corrector march
//!   + cubic B-spline fit through the traced points), restricted to a box.
//!
//! GUESS: circle reference directions (`x`) follow the first surface's
//! frame x (oracle: box C0 ∩ blind-cut cylinder gives a circle starting
//! at c + r·x_sketch, n = cylinder axis - probe `blindcut`).

use super::solve3;
use ck_geom::curve::Curve;
use std::cell::Cell;
use std::sync::atomic::Ordering;

thread_local! {
    static GRID_SEEDS: Cell<bool> = const { Cell::new(false) };
    static ORIG_STEP: Cell<bool> = const { Cell::new(false) };
}

/// Seed the march from the 25 x 25 projection grids (the scheme before the patch boxes) instead of
/// the patch-box cell boundaries (`patch.rs`). Set per regen by the `ssiGridSeeds` option.
///
/// The two switches are per thread, not per process: a regen runs on one thread from the option read to
/// the last intersection, so concurrent sessions (native service) no longer see each other's flags.
pub fn set_grid_seeds(on: bool) {
    GRID_SEEDS.with(|c| c.set(on));
}
/// Only when an end point's normals have a sine below this does the tracer look at the chord midpoint
/// ([`super::certified::certify_span`] decides, see `CLOSE_SIN`).
const TIGHT_SIN: f64 = 0.6;
/// A step is certified when the sine, at either end or at the chord midpoint, is below this. It was 0.12
/// while the proof failed at shallow but benign crossings (a 10 degree drafted cone against a plane, sine
/// 0.174, near the curve's vertex), where halving only changed the sampling of a correct trace, enough to
/// tip a blend over an edge (blend_breakout_drafted on glibc libm). The span proof now centres its box on
/// the arc, inflates only the coordinates that leave it and halves a span that still does not contract,
/// so those crossings prove at their own steps (no halving: the sampling is the uncertified march's).
const CLOSE_SIN: f64 = TIGHT_SIN;
/// Span proofs one trace of a free-form pair (B-spline, offset, screw or spline-profile faces) may spend before it goes on with the
/// plain march (enough for the near-tangent graze of a B-spline cylinder, ssi_certified_freeform; 0 loses it). Each proof is an interval Newton on B-spline nets, and a trace along a long shallow crossing asks for one per
/// step and halves the step when it fails: the fuse of the two twisted halves of a herringbone gear took 4 times as long on the CI box
/// once free-form pairs were proved. Analytic pairs are proved as before; `certified::check_curves` still checks free-form curves.
const FREEFORM_PROOFS: usize = 8;
/// Below this sine the surfaces are tangent along the curve itself (a ball in a tube, a cylinder
/// on a plane), not near another branch: nothing to separate, and no step would certify.
const FLAT_SIN: f64 = 1e-4;
/// Cosine of the largest angle a marching chord may make with the curve's tangent at either end before the step is
/// taken for a hop onto another branch and halved (30°; a step that turns under 15° keeps its chord within 8°).
const HOP_COS: f64 = 0.866;

thread_local! {
    static CERTIFY_STEPS: Cell<bool> = const { Cell::new(true) };
}
/// Switch the certified step check of the tracer (default on; per thread). Off = the plain march.
pub fn set_certify_steps(on: bool) {
    CERTIFY_STEPS.with(|c| c.set(on));
}
pub fn certify_steps() -> bool {
    CERTIFY_STEPS.with(Cell::get)
}

pub fn grid_seeds_on() -> bool {
    GRID_SEEDS.with(Cell::get)
}
/// March step and tracer start as the original computes them (`f2487`): step =
/// clamp(0.1 min(cs1, cs2, diag), 0.001 diag, 0.05 diag) from the characteristic sizes, tracer
/// starting at a quarter step. Off: diag / 64 and a full first step. Per thread, see [`set_grid_seeds`].
pub fn set_orig_step(on: bool) {
    ORIG_STEP.with(|c| c.set(on));
}
pub fn orig_step_on() -> bool {
    ORIG_STEP.with(Cell::get)
}

use super::certified::{certify_span, Certificate, Unresolved};
use ck_geom::fit::{interpolate, Param};
use ck_geom::surface::{SurfDerivs, Surface};
use ck_geom::{any_perp, frame_from, Frame, Vec3};

#[derive(Debug, Clone, PartialEq)]
pub enum SsCurve {
    /// Exact analytic carrier (lines unbounded, conics closed).
    Exact(Curve),
    /// Marched polyline + interpolating cubic B-spline through it.
    Fitted { pts: Vec<Vec3>, curve: Curve, closed: bool },
}

impl SsCurve {
    pub fn curve(&self) -> &Curve {
        match self {
            SsCurve::Exact(c) => c,
            SsCurve::Fitted { curve, .. } => curve,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum SsResult {
    Disjoint,
    /// Same surface (up to orientation): the overlap is a region, not curves.
    Coincident,
    Curves(Vec<SsCurve>),
}

impl SsResult {
    pub fn curves(&self) -> &[SsCurve] {
        match self {
            SsResult::Curves(c) => c,
            _ => &[],
        }
    }
}

/// Region of interest for marching (and nothing else): axis-aligned box.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bounds {
    pub lo: Vec3,
    pub hi: Vec3,
}

/// Intersect two surfaces. `bounds` limits the marching fallback (required
/// for it; without bounds non-analytic pairs return `Curves(vec![])`).
pub fn intersect(s1: &Surface, s2: &Surface, bounds: Option<Bounds>, tol: f64) -> SsResult {
    // pure in its inputs, and the marching path costs seconds on spline
    // nets: memoised (a retried boolean, the same tool cutting again)
    let free_form = |s: &Surface| matches!(s, Surface::BSpline(_) | Surface::Offset { .. });
    let Some(b) = bounds.filter(|_| free_form(s1) || free_form(s2)) else { return intersect_uncached(s1, s2, bounds, tol) };
    thread_local! {
        static MEMO: std::cell::RefCell<std::collections::HashMap<[u64; 9], SsResult>> = std::cell::RefCell::new(std::collections::HashMap::new());
    }
    let bits = |v: Vec3| [v.x.to_bits(), v.y.to_bits(), v.z.to_bits()];
    let (l, h) = (bits(b.lo), bits(b.hi));
    let key = [s1.fingerprint(), s2.fingerprint(), tol.to_bits(), l[0], l[1], l[2], h[0], h[1], h[2]];
    if let Some(r) = MEMO.with(|m| m.borrow().get(&key).cloned()) {
        return r;
    }
    let r = intersect_uncached(s1, s2, bounds, tol);
    MEMO.with(|m| {
        let mut m = m.borrow_mut();
        if m.len() >= 512 {
            m.clear();
        }
        m.insert(key, r.clone());
    });
    r
}

fn intersect_uncached(s1: &Surface, s2: &Surface, bounds: Option<Bounds>, tol: f64) -> SsResult {
    if let Some(r) = near_coincident_planes(s1, s2, bounds, tol) {
        return r;
    }
    if let Some(r) = analytic(s1, s2, tol) {
        return r;
    }
    if let Some(r) = analytic(s2, s1, tol) {
        return r;
    }
    // plane vs B-spline: the control net's hull on one side of the plane
    for (a, b) in [(s1, s2), (s2, s1)] {
        if let (Surface::Plane { frame }, Surface::BSpline(bs)) = (a, b) {
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            for &c in &bs.ctrl {
                let d = (c - frame.o).dot(frame.z);
                lo = lo.min(d);
                hi = hi.max(d);
            }
            if lo > tol || hi < -tol {
                return SsResult::Disjoint;
            }
        }
    }
    if let Some(r) = screw_rev(s1, s2, tol).or_else(|| screw_rev(s2, s1, tol)) {
        return r;
    }
    if let Some(r) = coaxial_screw_screw(s1, s2, bounds, tol) {
        return r;
    }
    if let Some(b) = bounds {
        if let Some(r) = long_spline_implicit(s1, s2, b, tol).or_else(|| long_spline_implicit(s2, s1, b, tol)) {
            return r;
        }
    }
    match bounds {
        Some(b) => {
            let diag = (b.hi - b.lo).len();
            let step = if orig_step_on() {
                (0.1 * char_size(s1, diag).min(char_size(s2, diag)).min(diag)).clamp(0.001 * diag, 0.05 * diag).max(tol * 100.0)
            } else {
                (diag / 64.0).max(tol * 100.0)
            };
            let cs = march(s1, s2, b, tol, step);
            if cs.is_empty() {
                SsResult::Disjoint
            } else {
                SsResult::Curves(cs)
            }
        }
        None => SsResult::Curves(vec![]),
    }
}

/// Characteristic size of a surface (the original's `f2493`): plane 1000, cylinder / sphere / cone
/// radius, torus minor radius, B-spline control-box diagonal over (nu + nv) floored at 1e-3, other
/// kinds a fifth of the region diagonal.
fn char_size(s: &Surface, diag: f64) -> f64 {
    match s {
        Surface::Plane { .. } => 1000.0,
        Surface::Cylinder { r, .. } | Surface::Sphere { r, .. } | Surface::Cone { r, .. } => *r,
        Surface::Torus { minor, .. } => *minor,
        Surface::BSpline(bs) => (crate::bvh::Aabb::from_points(&bs.ctrl).diagonal() / (bs.nu + bs.nv) as f64).max(1e-3),
        Surface::Offset { base, .. } => char_size(base, diag),
        _ => 0.2 * diag,
    }
}

fn curves(v: Vec<Curve>) -> SsResult {
    if v.is_empty() {
        SsResult::Disjoint
    } else {
        SsResult::Curves(v.into_iter().map(SsCurve::Exact).collect())
    }
}

/// Closed-form pairs with `s1` the "simpler" surface; None = not handled.
fn analytic(s1: &Surface, s2: &Surface, tol: f64) -> Option<SsResult> {
    use Surface::*;
    match (s1, s2) {
        (Plane { frame: a }, Plane { frame: b }) => Some(plane_plane(a, b, tol)),
        (Plane { frame: p }, Cylinder { frame, r }) => Some(plane_cylinder(p, frame, *r, tol)),
        (Plane { frame: p }, Sphere { frame, r }) => Some(plane_sphere(p, frame, *r, tol)),
        (Plane { frame: p }, Cone { frame, r, semi_angle }) => plane_cone(p, frame, *r, *semi_angle, tol),
        (Plane { frame: p }, Torus { frame, major, minor }) => plane_torus(p, frame, *major, *minor, tol),
        (Plane { frame: p }, Extrusion { profile, dir }) => plane_extrusion_perp(p, profile, *dir, tol).or_else(|| plane_extrusion_parallel(p, profile, *dir, tol)),
        (Cylinder { frame, r }, Extrusion { profile, dir }) => cylinder_extrusion_parallel(frame, *r, profile, *dir, tol),
        (Cylinder { frame: a, r: ra }, Cylinder { frame: b, r: rb }) => cyl_cyl(a, *ra, b, *rb, tol).or_else(|| {
            // tangent tubes (node) via closed form, else near-tangent closed-loop bridge via Sturm-Tarski AlongCurve
            super::family::cylinder_cylinder((a, *ra), (b, *rb), s1, s2, tol)
                .or_else(|| super::along::solve_ss_curves(s1, s2, tol))
                .map(SsResult::Curves)
        }),
        (Cylinder { frame: c, r: rc }, Sphere { frame: s, r: rs }) => coaxial(s1, s2, tol).or_else(|| {
            super::family::cylinder_sphere((c, *rc), (s, *rs), s1, s2, tol)
                .or_else(|| super::along::solve_ss_curves(s1, s2, tol))
                .map(SsResult::Curves)
        }),
        (Sphere { frame: a, r: ra }, Sphere { frame: b, r: rb }) => Some(sphere_sphere(a.o, *ra, b.o, *rb, tol)),
        (Cone { frame: a, r: ra, semi_angle: sa }, Cone { frame: b, r: rb, semi_angle: sb }) => {
            cone_cone_apex(a, *ra, *sa, b, *rb, *sb, tol).or_else(|| coaxial(s1, s2, tol))
        }
        _ => coaxial(s1, s2, tol),
    }
}

/// Two cones with one apex whose axes differ: they meet along the rays from the apex whose angles to both axes are the
/// cones' half angles (a ray's direction `d` has `d.u1 = cos a1` and `d.u2 = cos a2`, `u` the axis of each nappe), so two
/// lines, one when the cones touch along a ray (left to the marcher), none when they meet at the apex alone. The marcher
/// has only the apex to start from and traces a spline through it, which the two faces then split differently (springrep
/// `boolean/ssi/apex.rs` names the rule: a trace of such a pair spends its time at the apex).
#[allow(clippy::too_many_arguments)]
fn cone_cone_apex(a: &Frame, ra: f64, sa: f64, b: &Frame, rb: f64, sb: f64, tol: f64) -> Option<SsResult> {
    let (ka, kb) = (sa.tan(), sb.tan());
    if ka.abs() < 1e-9 || kb.abs() < 1e-9 || ka.abs() > 1e9 || kb.abs() > 1e9 {
        return None;
    }
    let pa = a.o + a.z * (-ra / ka);
    let pb = b.o + b.z * (-rb / kb);
    if pa.dist(pb) > tol {
        return None;
    }
    // the nappe's axis: the way the radius grows
    let ua = if ka > 0.0 { a.z } else { -a.z };
    let ub = if kb > 0.0 { b.z } else { -b.z };
    let (ca, cb) = (sa.abs().cos(), sb.abs().cos());
    let g = ua.dot(ub);
    let det = 1.0 - g * g;
    if det < 1e-9 {
        return None; // axes (anti)parallel: coaxial cones
    }
    let (p, q) = ((ca - g * cb) / det, (cb - g * ca) / det);
    let in_plane = ua * p + ub * q;
    let c2 = 1.0 - in_plane.len2();
    let n = ua.cross(ub).normalize();
    // (sine of the angle between the rays: a graze under 1e-4 is a tangent contact, the marcher's)
    if c2 < -1e-12 {
        return Some(SsResult::Disjoint);
    }
    if c2 < 1e-8 {
        return None;
    }
    let c = c2.sqrt();
    let apex = (pa + pb) * 0.5;
    Some(curves(vec![Curve::Line { o: apex, d: in_plane + n * c }, Curve::Line { o: apex, d: in_plane - n * c }]))
}

/// A plane perpendicular to the rulings of an extrusion whose profile lies in a plane perpendicular to
/// them (every sketch extrusion): the section is the profile itself placed in the plane, exact, with the
/// profile's own parameter. Anything else (tilted plane, skew profile) marches.
fn plane_extrusion_perp(p: &Frame, profile: &Curve, dir: Vec3, tol: f64) -> Option<SsResult> {
    let d = dir.normalize();
    if d.cross(p.z).len() > 1e-9 {
        return None;
    }
    let (t0, t1) = profile.range();
    let (t0, t1) = if t0.is_finite() && t1.is_finite() { (t0, t1) } else { return None };
    let h = |t: f64| (profile.eval(t) - p.o).dot(d);
    let h0 = h(t0);
    for k in 1..=16 {
        if (h(t0 + (t1 - t0) * k as f64 / 16.0) - h0).abs() > tol * 0.1 {
            return None;
        }
    }
    let shift = d * (-h0);
    Some(curves(vec![profile.transform(|q| q + shift, |v| v)]))
}

/// A plane along the rulings of an extruded ellipse (an elliptic boss or slot cut by a side wall of a box): the section is
/// the rulings through the points where the ellipse crosses the plane, in closed form. With `n` the plane's normal, the
/// signed distance of the ellipse point `t` is `k + A cos t + B sin t = k + R cos(t - phi)`, so the crossings are
/// `t = phi +- acos(-k / R)`; one ruling where the plane touches the surface (`R - |k|` within `tol`), none when it stays
/// clear. Marched, these lines were missed on a long extrusion: the step follows the size of the overlap box (a 6.8 m
/// profile bar), not the 27 mm ellipse. A crossing a few tolerances from a touch is left to the march, as for the
/// cylinder. Other profiles: `None` (marched as before).
fn plane_extrusion_parallel(p: &Frame, profile: &Curve, dir: Vec3, tol: f64) -> Option<SsResult> {
    let d = dir.normalize();
    let n = p.z.normalize();
    if d.dot(n).abs() > 1e-12 {
        return None;
    }
    let Curve::Ellipse { frame: ef, a, b } = profile else { return plane_spline_extrusion_parallel(p, profile, d, tol) };
    let k = (ef.o - p.o).dot(n);
    let (ca, cb) = (a * ef.x.dot(n), b * ef.y.dot(n));
    let r = ca.hypot(cb);
    let gap = r - k.abs();
    if gap < -tol {
        return Some(SsResult::Disjoint);
    }
    let phi = cb.atan2(ca);
    let at = |t: f64| ef.o + ef.x * (a * t.cos()) + ef.y * (b * t.sin());
    if gap <= tol {
        // touches along one ruling: where the distance is extreme (k + R cos(t - phi) = 0 at cos = -sign(k))
        let t = if k < 0.0 { phi } else { phi + std::f64::consts::PI };
        return Some(curves(vec![Curve::Line { o: at(t), d }]));
    }
    if gap <= 4.0 * tol {
        return None;
    }
    let w = (-k / r).clamp(-1.0, 1.0).acos();
    Some(curves(vec![Curve::Line { o: at(phi + w), d }, Curve::Line { o: at(phi - w), d }]))
}

/// A plane along the rulings of an extruded spline (a sketch-extruded spline wall, 6 m long, under a beam's top face):
/// the rulings through the points where the profile crosses the plane. The signed distance to the plane is sampled as
/// for [`cylinder_extrusion_parallel`] (8 samples per knot span, 512 at least) and each sign change refined by bisection.
/// Only clean crossings are taken: a touch, an extremum within a few tolerances of the plane, or a piece of the profile
/// lying on it is left to the march (`None`), as is any profile other than a B-spline. Marched, the lines of a long
/// extrusion were lost: the step follows the size of the overlap box, not the profile.
fn plane_spline_extrusion_parallel(p: &Frame, profile: &Curve, d: Vec3, tol: f64) -> Option<SsResult> {
    let Curve::BSpline(bs) = profile else { return None };
    let n = p.z.normalize();
    let (t0, t1) = profile.range();
    if !(t0.is_finite() && t1.is_finite()) || t1 <= t0 {
        return None;
    }
    let g = |t: f64| (profile.eval(t) - p.o).dot(n);
    // the control points bound the distance: all on one side, clear of the plane, is no crossing
    let (lo, hi) = bs.ctrl.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &q| {
        let v = (q - p.o).dot(n);
        (lo.min(v), hi.max(v))
    });
    if lo > tol || hi < -tol {
        return Some(SsResult::Disjoint);
    }
    let dg = |t: f64| profile.derivs1_arr(t)[1].dot(n);
    let mut ks: Vec<f64> = ck_geom::nurbs::basis::distinct_knots(&bs.knots).into_iter().filter(|&k| k > t0 && k < t1).collect();
    ks.insert(0, t0);
    ks.push(t1);
    let per = (512 / (ks.len() - 1)).max(8);
    let mut ts: Vec<f64> = ks.windows(2).flat_map(|w| (0..per).map(move |j| w[0] + (w[1] - w[0]) * j as f64 / per as f64)).collect();
    ts.push(t1);
    let bisect = |f: &dyn Fn(f64) -> f64, mut a: f64, mut c: f64| {
        let fa = f(a);
        for _ in 0..80 {
            let m = 0.5 * (a + c);
            if (f(m) > 0.0) == (fa > 0.0) {
                a = m;
            } else {
                c = m;
            }
        }
        0.5 * (a + c)
    };
    let gs: Vec<f64> = ts.iter().map(|&t| g(t)).collect();
    let ds: Vec<f64> = ts.iter().map(|&t| dg(t)).collect();
    let band = 4.0 * tol;
    let m = ts.len() - 1;
    let inb: Vec<bool> = gs.iter().map(|v| v.abs() <= band).collect();
    let mut roots: Vec<f64> = vec![];
    if inb.iter().any(|&x| x) {
        // Samples on the plane or a few tolerances from it. A plane through a point of the profile (a tool sized to the
        // part's box, ending on a sketch point of a spline wall) puts a sample on the root itself; where the profile
        // crosses the plane there, the crossing is still a clean root. Each run of such samples is taken as one
        // crossing when it is short, the samples on both sides of it are clear of the plane on opposite sides, and the
        // distance runs monotonically through it (the derivative has one strict sign at every sample from one side to
        // the other): then there is exactly one root between the two outer samples, found by bisection. Anything else
        // (a touch, an end of an open profile on the plane, a piece lying in it) is left to the march.
        let closed = closed_profile(profile, t0, t1, tol);
        // a closed profile is walked cyclically over its samples 0..m (sample m is sample 0 again)
        let cyc = if closed { m } else { m + 1 };
        if (0..cyc).all(|k| inb[k]) || (!closed && (inb[0] || inb[m])) {
            return None;
        }
        let start = (0..cyc).find(|&k| !inb[k]).unwrap();
        let mut k = 0;
        while k < cyc {
            let i = (start + k) % cyc;
            if !inb[i] {
                k += 1;
                continue;
            }
            // the run of in-band samples from i, and the clear samples before and after it
            let mut len = 0;
            while len < cyc && inb[(i + len) % cyc] {
                len += 1;
            }
            let prev = (i + cyc - 1) % cyc;
            let next = (i + len) % cyc;
            k += len;
            if len > 3 || gs[prev] * gs[next] >= 0.0 {
                return None;
            }
            let sgn = (gs[next] - gs[prev]).signum();
            if (0..len + 2).any(|j| ds[(prev + j) % cyc] * sgn <= 0.0) {
                return None;
            }
            let across_seam = closed && prev > next;
            let root = if !across_seam {
                bisect(&g, ts[prev], ts[next])
            } else {
                // the run spans the seam of a closed profile: the root lies on one side of it
                let ge = g(t1);
                if ge == 0.0 {
                    t1
                } else if (ge > 0.0) == (gs[prev] > 0.0) {
                    bisect(&g, t0, ts[next])
                } else {
                    bisect(&g, ts[prev], t1)
                }
            };
            roots.push(root);
        }
    }
    for k in 0..m {
        // intervals with an end in the band are the runs above
        if inb[k] || inb[k + 1] {
            continue;
        }
        let mut ends = vec![(ts[k], gs[k])];
        if ds[k] * ds[k + 1] < 0.0 {
            let te = bisect(&dg, ts[k], ts[k + 1]);
            let ge = g(te);
            if ge.abs() <= band {
                return None;
            }
            ends.push((te, ge));
        }
        ends.push((ts[k + 1], gs[k + 1]));
        for w in ends.windows(2) {
            let ((a, ga), (c, gc)) = (w[0], w[1]);
            if ga * gc < 0.0 {
                roots.push(bisect(&g, a, c));
            }
        }
    }
    let near = |a: Vec3, b: Vec3| (a - b).cross(d).len() <= 10.0 * tol.max(1e-9);
    let mut lines: Vec<Vec3> = vec![];
    for &t in &roots {
        let q = profile.eval(t);
        if !lines.iter().any(|&o| near(o, q)) {
            lines.push(q);
        }
    }
    // Independent check, not from the samples above. Every line lies on the plane (its distance; on the wall it lies by
    // construction: a point of the profile and the extrusion's own direction). And the roots are certified: the distance
    // is a polynomial on each knot span, whose Bezier control values bound it, so subdividing a span until each piece has
    // control values of one sign (no root) or strictly monotone ones (exactly one root, at a sign change) isolates every
    // root without sampling; a wiggle between two samples (three crossings in one interval) is found however narrow, and
    // a touch or a piece lying in the plane never certifies. Every isolated root must hold a root found above, and every
    // root found above must lie in an isolating piece; anything else is left to the march, as before.
    if lines.iter().any(|&o| (o - p.o).dot(n).abs() > tol) {
        return None;
    }
    let closed = closed_profile(profile, t0, t1, tol);
    let iv = certified_root_pieces(bs, p.o, n, closed)?;
    let eps = 1e-12 * (t1 - t0);
    // each piece holds one root, so two distinct lines in one piece are a wrong answer; a root outside every piece is a
    // touch (the profile tangent to the plane, |g| within tol, no crossing), kept as before
    let mut hit: Vec<Option<Vec3>> = vec![None; iv.len()];
    for &t in &roots {
        let find = |t: f64| iv.iter().position(|&(a, b)| t >= a - eps && t <= b + eps);
        // (a closed profile: a root at its end is the root at its start)
        match find(t).or_else(|| closed.then(|| find(t - (t1 - t0))).flatten()) {
            Some(k) => {
                let q = profile.eval(t);
                if hit[k].is_some_and(|o| !near(o, q)) {
                    return None;
                }
                hit[k] = Some(q);
            }
            None if g(t).abs() <= tol => {}
            None => return None,
        }
    }
    if !hit.iter().all(|h| h.is_some()) {
        return None;
    }
    Some(curves(lines.into_iter().map(|o| Curve::Line { o, d }).collect()))
}

/// The pieces of the domain of `bs` that each hold exactly one root of its signed distance to the plane through `o` with
/// normal `n`, certified from Bezier control values (see [`plane_spline_extrusion_parallel`]); `None` when some piece
/// does not certify (a touch, a piece in the plane, a non-positive weight) within the subdivision limits. A root on a
/// piece boundary belongs to the piece after it (the end of an open profile keeps its own).
fn certified_root_pieces(bs: &ck_geom::nurbs::bspline::BSplineCurve<Vec3>, o: Vec3, n: Vec3, closed: bool) -> Option<Vec<(f64, f64)>> {
    let (_, t1) = bs.domain();
    let mut out = vec![];
    let mut budget = 200_000usize;
    for seg in bs.bezier_segments() {
        let (a, b) = seg.domain();
        if let Some(w) = &seg.weights {
            if w.iter().any(|&x| !(x > 0.0)) {
                return None;
            }
        }
        // the numerator of a rational distance has the same sign and roots: control values weighted
        let c: Vec<f64> = seg.ctrl.iter().enumerate().map(|(i, &q)| (q - o).dot(n) * seg.weights.as_ref().map_or(1.0, |w| w[i])).collect();
        isolate_roots(&c, a, b, 0, !closed && b >= t1, &mut out, &mut budget)?;
    }
    Some(out)
}

fn isolate_roots(c: &[f64], a: f64, b: f64, depth: usize, last: bool, out: &mut Vec<(f64, f64)>, budget: &mut usize) -> Option<()> {
    *budget = budget.checked_sub(1)?;
    if c.iter().all(|&v| v > 0.0) || c.iter().all(|&v| v < 0.0) {
        return Some(());
    }
    let up = c.windows(2).all(|w| w[1] > w[0]);
    let down = c.windows(2).all(|w| w[1] < w[0]);
    if up || down {
        let (c0, cp) = (c[0], c[c.len() - 1]);
        if c0 == 0.0 || (cp != 0.0 && (c0 > 0.0) != (cp > 0.0)) || (cp == 0.0 && last) {
            out.push((a, b));
        }
        return Some(());
    }
    if depth >= 48 {
        return None;
    }
    // de Casteljau at the middle
    let mut l = Vec::with_capacity(c.len());
    let mut r = vec![0.0; c.len()];
    let mut w = c.to_vec();
    let k = c.len();
    l.push(w[0]);
    r[k - 1] = w[k - 1];
    for j in 1..k {
        for i in 0..k - j {
            w[i] = 0.5 * (w[i] + w[i + 1]);
        }
        l.push(w[0]);
        r[k - 1 - j] = w[k - 1 - j];
    }
    let m = 0.5 * (a + b);
    isolate_roots(&l, a, m, depth + 1, false, out, budget)?;
    isolate_roots(&r, m, b, depth + 1, last, out, budget)
}

/// Whether a profile ends where it starts (within `tol`).
fn closed_profile(profile: &Curve, t0: f64, t1: f64, tol: f64) -> bool {
    profile.eval(t0).dist(profile.eval(t1)) <= tol
}

/// A cylinder whose axis runs along the rulings of an extrusion with a planar profile square to them (a round boss or
/// hole beside a sketch-extruded spline wall): every common point lies on a ruling through a point where the profile
/// meets the cylinder's circle, so the section is those rulings, exact. The profile points are the roots of the profile's
/// distance to the axis less the radius, and the touches: where that distance has a minimum or maximum within `tol` of the
/// radius the wall is tangent to the cylinder along one ruling, placed at the extremum itself. (Marched, such a tangent
/// line was found only to about sqrt(tol) - 2e-5 at 1e-6 - and the piece of the circle it cut off left an edge a few
/// tolerances long shared by four faces.) Anything else marches.
fn cylinder_extrusion_parallel(cf: &Frame, r: f64, profile: &Curve, dir: Vec3, tol: f64) -> Option<SsResult> {
    let d = dir.normalize();
    let z = cf.z.normalize();
    if d.cross(z).len() > 1e-12 {
        return None;
    }
    let (t0, t1) = profile.range();
    if !(t0.is_finite() && t1.is_finite()) || t1 <= t0 {
        return None;
    }
    // samples: at least 8 per knot span of a spline profile (a narrow dip in a profile of thousands of spans lies between
    // 512 even samples), at least 512 in all
    let ts: Vec<f64> = match profile {
        Curve::BSpline(bs) => {
            let mut ks: Vec<f64> = ck_geom::nurbs::basis::distinct_knots(&bs.knots).into_iter().filter(|&k| k > t0 && k < t1).collect();
            ks.insert(0, t0);
            ks.push(t1);
            let per = (512 / (ks.len() - 1)).max(8);
            let mut v: Vec<f64> = ks.windows(2).flat_map(|w| (0..per).map(move |j| w[0] + (w[1] - w[0]) * j as f64 / per as f64)).collect();
            v.push(t1);
            v
        }
        _ => (0..=512).map(|k| t0 + (t1 - t0) * k as f64 / 512.0).collect(),
    };
    let n = ts.len() - 1;
    // planar and square to the rulings: every sample (a spline's control points bound it exactly)
    let h0 = profile.eval(t0).dot(d);
    let off = |q: Vec3| (q.dot(d) - h0).abs() > tol * 0.1;
    if let Curve::BSpline(bs) = profile {
        if bs.ctrl.iter().any(|&q| off(q)) {
            return None;
        }
    } else if ts.iter().any(|&t| off(profile.eval(t))) {
        return None;
    }
    let radial = |t: f64| {
        let q = profile.eval(t) - cf.o;
        q - z * q.dot(z)
    };
    let g = |t: f64| radial(t).len() - r;
    // d g / d t: the radial unit vector against the profile's tangent
    let dg = |t: f64| {
        let w = radial(t);
        let l = w.len();
        if l < 1e-300 {
            return 0.0;
        }
        let tg = profile.derivs1_arr(t)[1];
        (tg - z * tg.dot(z)).dot(w) / l
    };
    let bisect = |f: &dyn Fn(f64) -> f64, mut a: f64, mut c: f64| {
        let fa = f(a);
        for _ in 0..80 {
            let m = 0.5 * (a + c);
            if (f(m) > 0.0) == (fa > 0.0) {
                a = m;
            } else {
                c = m;
            }
        }
        0.5 * (a + c)
    };
    let gs: Vec<f64> = ts.iter().map(|&t| g(t)).collect();
    let ds: Vec<f64> = ts.iter().map(|&t| dg(t)).collect();
    let mut roots: Vec<f64> = vec![];
    let mut touches: Vec<f64> = vec![];
    // "a few tolerances off the circle": an extremum there is neither a clear touch nor clear crossings
    let near_band = 4.0 * tol;
    for k in 0..n {
        // a wall that lies on the cylinder over a whole interval (a fan of rulings, not isolated lines): march
        if gs[k].abs() < 10.0 * tol && gs[k + 1].abs() < 10.0 * tol && g(0.5 * (ts[k] + ts[k + 1])).abs() < 10.0 * tol {
            return None;
        }
        if gs[k] == 0.0 {
            roots.push(ts[k]);
        }
        // an extremum of the distance inside the interval splits it: a dip through the circle between two samples
        // crosses it twice, with the samples on the same side
        let mut ends = vec![(ts[k], gs[k])];
        if ds[k] * ds[k + 1] < 0.0 {
            let te = bisect(&dg, ts[k], ts[k + 1]);
            let ge = g(te);
            if ge.abs() <= tol {
                touches.push(te);
            } else if ge.abs() <= near_band || gs[k].abs().min(gs[k + 1].abs()) <= near_band {
                // an extremum a few tolerances off the circle: neither a clear touch nor clear crossings
                return None;
            }
            ends.push((te, ge));
        }
        ends.push((ts[k + 1], gs[k + 1]));
        for w in ends.windows(2) {
            let ((a, ga), (c, gc)) = (w[0], w[1]);
            if ga != 0.0 && gc != 0.0 && ga * gc < 0.0 {
                roots.push(bisect(&g, a, c));
            }
        }
    }
    if gs[n] == 0.0 {
        roots.push(t1);
    }
    // a touch is one ruling: the crossings within a few tol of it (a touch that dips a hair through the circle) are it
    let mut pts: Vec<Vec3> = touches.iter().map(|&t| profile.eval(t)).collect();
    let near = |p: Vec3, q: Vec3| (p - q).cross(d).len() <= 10.0 * tol.max(1e-9);
    let tp = pts.clone();
    for &t in &roots {
        let p = profile.eval(t);
        if !tp.iter().any(|&q| near(p, q) || (p - q).cross(d).len() <= (2.0 * r * tol).sqrt().max(1e-9) * 4.0) && !pts.iter().any(|&q| near(p, q)) {
            pts.push(p);
        }
    }
    // (a closed profile: its two ends are one point)
    let mut lines: Vec<Vec3> = vec![];
    for p in pts {
        if !lines.iter().any(|&q| near(p, q)) {
            lines.push(p);
        }
    }
    Some(curves(lines.into_iter().map(|o| Curve::Line { o, d }).collect()))
}

/// Two planes whose normals differ by more than the exact-parallel test of [`plane_plane`] (1e-12) but by less than 1e-11, and
/// that stay within `tol` / 2 of each other over the whole of `bounds`, are coincident there. A blend tool's face built on a
/// wall from the edge direction and the wall's normal turns about the edge's end line by about 1e-12 against the wall (a
/// drafted wall whose edge runs 3e-10 off square over 184 mm): read as a pair of planes crossing in that end line, the wall
/// was never imprinted with the tool's face and the round's strip of it stayed (a concave round of a drafted pocket wall,
/// NIST CTC 02 Fillet2). (Up to 1e-9 broke NIST FTC 07 Fillet1: planes 1e-10 to 1e-9 apart there are imprinted as
/// crossing, and read as one they leave an edge shared by three faces.)
fn near_coincident_planes(s1: &Surface, s2: &Surface, bounds: Option<Bounds>, tol: f64) -> Option<SsResult> {
    let (Surface::Plane { frame: a }, Surface::Plane { frame: b }, Some(bd)) = (s1, s2, bounds) else { return None };
    let s = a.z.cross(b.z).len();
    if !(1e-12..1e-11).contains(&s) {
        return None;
    }
    let (pa, pb) = (a.plane(), b.plane());
    let ext = (bd.hi - bd.lo).len();
    let c = pb.project((bd.lo + bd.hi) * 0.5);
    (pa.dist(c) + s * ext <= 0.5 * tol).then_some(SsResult::Coincident)
}

fn plane_plane(a: &Frame, b: &Frame, tol: f64) -> SsResult {
    let pa = a.plane();
    let pb = b.plane();
    if a.z.cross(b.z).len() < 1e-12 {
        return if pa.dist(b.o) <= tol { SsResult::Coincident } else { SsResult::Disjoint };
    }
    match pa.intersect_plane(&pb) {
        Some((p, d)) => curves(vec![Curve::Line { o: p, d }]),
        None => SsResult::Disjoint,
    }
}

fn plane_cylinder(p: &Frame, cf: &Frame, r: f64, tol: f64) -> SsResult {
    let n = p.z;
    let z = cf.z;
    let c = n.dot(z);
    if c.abs() < 1e-12 {
        // plane parallel to the axis
        let dd = (cf.o - p.o).dot(n);
        if dd.abs() > r + tol {
            return SsResult::Disjoint;
        }
        let foot = cf.o - n * dd;
        let w = n.cross(z).normalize();
        let h2 = r * r - dd * dd;
        if h2 <= 2.0 * r * tol {
            return curves(vec![Curve::Line { o: foot, d: z }]);
        }
        let h = h2.sqrt();
        return curves(vec![Curve::Line { o: foot + w * h, d: z }, Curve::Line { o: foot - w * h, d: z }]);
    }
    let t = (p.o - cf.o).dot(n) / c;
    let ctr = cf.o + z * t;
    if (c.abs() - 1.0).abs() < 1e-12 {
        // A circle in the plane, not square to the axis: the axis may be off the plane's normal by up to 1.4e-6 rad here,
        // and a circle square to the axis then leaves the plane by r sin of that at its rim (2e-6 for r 10.5 tilted
        // 1.9e-7, a bore through a rounded imported cap), more than the tolerance: its crossings with lines on the
        // plane were missed. In the plane it is off the cylinder by r (1/c - 1) < 1e-12 r.
        let nz = if c > 0.0 { n } else { -n };
        return curves(vec![Curve::Circle { frame: frame_from(ctr, nz, cf.x), r }]);
    }
    // ellipse: minor axis ⟂ axis (length r), major in the meridian
    let m = z.cross(n).normalize();
    let big = n.cross(m).normalize();
    let a = r / c.abs();
    let nz = if c > 0.0 { n } else { -n };
    curves(vec![Curve::Ellipse { frame: frame_from(ctr, nz, big), a, b: r }])
}

fn plane_sphere(p: &Frame, sf: &Frame, r: f64, tol: f64) -> SsResult {
    let n = p.z;
    let d = (sf.o - p.o).dot(n);
    let rho2 = r * r - d * d;
    if d.abs() > r + tol || rho2 <= 2.0 * r * tol {
        return SsResult::Disjoint;
    }
    let ctr = sf.o - n * d;
    curves(vec![Curve::Circle { frame: frame_from(ctr, n, sf.x), r: rho2.sqrt() }])
}

fn plane_cone(p: &Frame, cf: &Frame, r: f64, alpha: f64, tol: f64) -> Option<SsResult> {
    let n = p.z;
    let z = cf.z;
    let k = alpha.tan();
    let c = n.dot(z);
    let apex_v = if k.abs() > 1e-300 { -r / k } else { f64::INFINITY };
    let apex = cf.o + z * apex_v;
    if (c.abs() - 1.0).abs() < 1e-12 {
        let v = (p.o - cf.o).dot(n) / c;
        let rho = r + k * v;
        if rho.abs() <= tol {
            return Some(SsResult::Disjoint);
        }
        // (in the plane, as for a cylinder: see `plane_cylinder`)
        let nz = if c > 0.0 { n } else { -n };
        return Some(curves(vec![Curve::Circle { frame: frame_from(cf.o + z * v, nz, cf.x), r: rho.abs() }]));
    }
    let e = (n - z * c).normalize(); // meridian radial direction
    let ne = n.dot(e);
    let sin_a = alpha.sin().abs();
    let through_apex = apex_v.is_finite() && (apex - p.o).dot(n).abs() <= tol;
    if through_apex {
        if c.abs() > sin_a + 1e-12 {
            return Some(SsResult::Disjoint); // single point
        }
        // generators g(u) = radial(u) k + z with n·g = 0
        let w = z.cross(e);
        // radial(u) = cos φ e + sin φ w ; n·radial = cos φ ne
        let x = -c / (k * ne);
        if x.abs() > 1.0 {
            return Some(SsResult::Disjoint);
        }
        let phi = x.acos();
        let mut out = vec![];
        for ph in [phi, -phi] {
            let rad = e * ph.cos() + w * ph.sin();
            out.push(Curve::Line { o: apex, d: (rad * k + z).normalize() });
        }
        if phi.abs() < 1e-9 {
            out.pop();
        }
        return Some(curves(out));
    }
    if c.abs() <= sin_a + 1e-12 {
        return None; // parabola / hyperbola → marching
    }
    // ellipse: the two meridian generators meet the plane at the major-axis ends
    let h = (cf.o - p.o).dot(n);
    let mut ends = vec![];
    for s in [1.0, -1.0] {
        let den = c + s * ne * k;
        if den.abs() < 1e-300 {
            return None;
        }
        let v = -(h + s * ne * r) / den;
        ends.push(cf.o + e * (s * (r + k * v)) + z * v);
    }
    let ctr = (ends[0] + ends[1]) * 0.5;
    let a = ends[0].dist(ends[1]) * 0.5;
    if a <= tol {
        return Some(SsResult::Disjoint);
    }
    let major = (ends[0] - ends[1]).normalize();
    let minor = n.cross(major).normalize();
    // b: point ctr + minor s on the cone: |radial part|² = (r + k v)²
    let l = cf.to_local(ctr);
    let md = cf.vec_to_local(minor);
    let rr = r + k * l.z;
    let qa = md.x * md.x + md.y * md.y - k * k * md.z * md.z;
    let qb = 2.0 * (l.x * md.x + l.y * md.y - k * md.z * rr);
    let qc = l.x * l.x + l.y * l.y - rr * rr;
    let roots = ck_core::quad::quadratic(qa, qb, qc);
    if roots.len() < 2 {
        return None;
    }
    let b = 0.5 * (roots.r[1] - roots.r[0]).abs();
    let nz = if c > 0.0 { n } else { -n };
    Some(curves(vec![Curve::Ellipse { frame: frame_from(ctr, nz, major), a, b }]))
}

fn plane_torus(p: &Frame, tf: &Frame, big: f64, small: f64, tol: f64) -> Option<SsResult> {
    let n = p.z;
    let z = tf.z;
    let c = n.dot(z);
    if (c.abs() - 1.0).abs() < 1e-12 {
        let hgt = (p.o - tf.o).dot(z);
        if hgt.abs() > small + tol {
            return Some(SsResult::Disjoint);
        }
        let w2 = small * small - hgt * hgt;
        let ctr = tf.o + z * hgt;
        if w2 <= 2.0 * small * tol {
            return Some(curves(vec![Curve::Circle { frame: frame_from(ctr, z, tf.x), r: big }]));
        }
        let w = w2.sqrt();
        let mut v = vec![Curve::Circle { frame: frame_from(ctr, z, tf.x), r: big + w }];
        if big - w > tol {
            v.push(Curve::Circle { frame: frame_from(ctr, z, tf.x), r: big - w });
        }
        return Some(curves(v));
    }
    if c.abs() < 1e-12 && (tf.o - p.o).dot(n).abs() <= tol {
        // plane through the axis: two meridian circles
        let w = z.cross(n).normalize();
        let out = vec![
            Curve::Circle { frame: frame_from(tf.o + w * big, n, w), r: small },
            Curve::Circle { frame: frame_from(tf.o - w * big, n, -w), r: small },
        ];
        return Some(curves(out));
    }
    if c.abs() < 1e-12 {
        if let Some(r) = plane_torus_parallel(p, tf, big, small, tol) {
            return Some(r);
        }
    }
    // Villarceau plane: through the torus centre and bitangent to the tube. With the plane
    // tilted by t from the equatorial plane (sin t = sqrt(1 - c^2)), the section is two circles
    // of radius `big`, centred at +-small along the line where the plane meets the equator.
    // Check: a point of such a circle at angle a from that line is
    // (small + big cos a) u + big sin a m, with m the in-plane perpendicular; the
    // torus equation (rho - big)^2 + h^2 = small^2 then holds identically for sin t = small/big.
    if small < big && (tf.o - p.o).dot(n).abs() <= tol {
        let sin_t = (1.0 - c * c).max(0.0).sqrt();
        if (sin_t - small / big).abs() < 1e-9 {
            let u = z.cross(n).normalize();
            return Some(curves(vec![
                Curve::Circle { frame: frame_from(tf.o + u * small, n, u), r: big },
                Curve::Circle { frame: frame_from(tf.o - u * small, n, u), r: big },
            ]));
        }
    }
    None
}

thread_local! {
    static MARCH_PLANE_TORUS: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    static CLOSED_FORM_PLANE_TORUS: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// `f` with the closed form of [`plane_torus_parallel`] off: the section is marched within the bounds given. For a face
/// pair that holds only a piece of a closed-form loop (see `imprint`), whose marched open piece the imprint trims and
/// extends to the faces' boundaries. (Restored on unwind too, so a panic cannot leave the thread marching.)
pub fn with_plane_torus_marched<R>(f: impl FnOnce() -> R) -> R {
    struct Reset(bool);
    impl Drop for Reset {
        fn drop(&mut self) {
            MARCH_PLANE_TORUS.with(|c| c.set(self.0));
        }
    }
    let _reset = Reset(MARCH_PLANE_TORUS.with(|c| c.replace(true)));
    f()
}

/// Whether the last [`intersect`] on this thread gave the closed-form loops of [`plane_torus_parallel`] (cleared by the
/// read). The imprint checks those loops against the faces; marched and other fitted loops go through as they are.
pub fn take_plane_torus_closed_form() -> bool {
    CLOSED_FORM_PLANE_TORUS.with(|c| c.replace(false))
}

/// A plane parallel to the torus axis at distance `d` from it, nearer than the tube's inner rim (`|d| < big - small`):
/// the section is two closed loops, one on each side of the axis (spiric sections). In the plane, with `w` the
/// horizontal in-plane direction and `h` the height, the loop points are, for the tube angle `v`,
/// `rho = big + small cos v`, `h = small sin v`, `s = +-sqrt(rho^2 - d^2)` along `w`, which is smooth because `rho`
/// never falls below `big - small > |d|`. Each loop is fitted from that closed form (uniform in `v`, end tangents
/// exact) by doubling the samples until the spline holds 1e-9 of the torus size between them. Marched, these loops
/// were only good to about 1e-6: a plane 1e-5 from the torus seam then left a sliver face between the seam and the
/// loop whose area was 20 percent off and which could not be meshed. Planes nearer the rim (one loop, or a node on
/// the rim) are left to the marcher.
fn plane_torus_parallel(p: &Frame, tf: &Frame, big: f64, small: f64, tol: f64) -> Option<SsResult> {
    use ck_geom::fit::{interpolate_cubic_tangents, Param};
    use std::f64::consts::TAU;
    if MARCH_PLANE_TORUS.with(|c| c.get()) {
        return None;
    }
    let n = p.z.normalize();
    let z = tf.z.normalize();
    let d = (p.o - tf.o).dot(n);
    if d.abs() <= tol || !(small > 0.0) || !(big > small) || d.abs() >= big - small - 10.0 * tol {
        return None;
    }
    let w = z.cross(n).normalize();
    let foot = tf.o + n * d;
    let lim = 1e-9 * (big + small);
    let mut out = vec![];
    for side in [1.0, -1.0] {
        // the point at tube angle v and its derivative in v
        let at = |v: f64| -> (Vec3, Vec3) {
            let (sn, cs) = v.sin_cos();
            let rho = big + small * cs;
            let s = (rho * rho - d * d).sqrt();
            let ds = rho * (-small * sn) / s;
            (foot + w * (side * s) + z * (small * sn), w * (side * ds) + z * (small * cs))
        };
        let mut fit = None;
        let mut m = 64usize;
        while m <= 4096 {
            let pts: Vec<Vec3> = (0..=m).map(|k| if k == m { at(0.0).0 } else { at(TAU * k as f64 / m as f64).0 }).collect();
            let t0 = at(0.0).1 * TAU;
            let bs = interpolate_cubic_tangents(&pts, t0, t0, Param::Uniform).ok()?;
            let (lo, hi) = (bs.knots[0], *bs.knots.last()?);
            let worst = (0..m)
                .map(|k| {
                    let s = (k as f64 + 0.5) / m as f64;
                    bs.eval(lo + (hi - lo) * s).dist(at(TAU * s).0)
                })
                .fold(0.0, f64::max);
            let done = worst <= lim;
            fit = Some((pts, bs, worst));
            if done {
                break;
            }
            m *= 2;
        }
        let (pts, bs, worst) = fit?;
        // (held to the same 1e-9 of the size the samples were doubled for: a plane 12 from the axis of a torus R 30 r 8
        // fits to 1.3e-8 at 256 samples, which a bound of 1e-2 of the tolerance refused)
        if worst > lim {
            return None;
        }
        out.push(SsCurve::Fitted { pts, curve: Curve::BSpline(bs), closed: true });
    }
    CLOSED_FORM_PLANE_TORUS.with(|c| c.set(true));
    Some(SsResult::Curves(out))
}

fn cyl_cyl(a: &Frame, ra: f64, b: &Frame, rb: f64, tol: f64) -> Option<SsResult> {
    let n = a.z.cross(b.z);
    if n.len() > 1e-12 {
        // equal radii, axes meeting at O (two equal fillets round a box
        // corner): p·a = ±p·b, i.e. the two bisector planes through O cut
        // the cylinder in an ellipse each
        let d = b.o - a.o;
        if (ra - rb).abs() > tol || d.dot(n).abs() > tol * n.len() {
            return None;
        }
        let s = d.cross(b.z).dot(n) / n.dot(n);
        let o = a.o + a.z * s;
        let mut out = vec![];
        for nn in [a.z + b.z, a.z - b.z] {
            if let SsResult::Curves(cs) = plane_cylinder(&frame_from(o, nn, any_perp(nn)), a, ra, tol) {
                out.extend(cs);
            }
        }
        return Some(if out.is_empty() { SsResult::Disjoint } else { SsResult::Curves(out) });
    }
    let z = a.z;
    let dvec = (b.o - a.o).reject(z);
    let dist = dvec.len();
    if dist <= tol {
        return Some(if (ra - rb).abs() <= tol { SsResult::Coincident } else { SsResult::Disjoint });
    }
    if dist > ra + rb + tol || dist < (ra - rb).abs() - tol {
        return Some(SsResult::Disjoint);
    }
    let ex = dvec / dist;
    let ey = z.cross(ex);
    let x = (ra * ra - rb * rb + dist * dist) / (2.0 * dist);
    let h2 = ra * ra - x * x;
    let base = a.o + ex * x;
    if h2 <= 2.0 * ra * tol {
        return Some(curves(vec![Curve::Line { o: base, d: z }]));
    }
    let h = h2.sqrt();
    Some(curves(vec![Curve::Line { o: base + ey * h, d: z }, Curve::Line { o: base - ey * h, d: z }]))
}

fn sphere_sphere(ca: Vec3, ra: f64, cb: Vec3, rb: f64, tol: f64) -> SsResult {
    let d = cb - ca;
    let dist = d.len();
    if dist <= tol {
        return if (ra - rb).abs() <= tol { SsResult::Coincident } else { SsResult::Disjoint };
    }
    if dist > ra + rb + tol || dist < (ra - rb).abs() - tol {
        return SsResult::Disjoint;
    }
    let n = d / dist;
    let x = (ra * ra - rb * rb + dist * dist) / (2.0 * dist);
    let h2 = ra * ra - x * x;
    if h2 <= 2.0 * ra * tol {
        return SsResult::Disjoint;
    }
    curves(vec![Curve::Circle { frame: frame_from(ca + n * x, n, any_perp(n)), r: h2.sqrt() }])
}

/// Meridian profile of a surface of revolution about an axis (o, z):
/// returns (kind, params) with heights measured along z from o.
enum Meridian {
    /// ρ = r
    Cyl(f64),
    /// ρ = |r0 + k h|
    Cone(f64, f64),
    /// ρ² + (h − hc)² = R²
    Sphere(f64, f64),
    /// (ρ − major)² + (h − hc)² = minor²
    Torus(f64, f64, f64),
}

fn meridian(s: &Surface, o: Vec3, z: Vec3, tol: f64) -> Option<Meridian> {
    let on_axis = |p: Vec3| (p - o).cross(z).len() <= tol;
    match s {
        Surface::Cylinder { frame, r } if frame.z.cross(z).len() < 1e-12 && on_axis(frame.o) => Some(Meridian::Cyl(*r)),
        Surface::Cone { frame, r, semi_angle } if frame.z.cross(z).len() < 1e-12 && on_axis(frame.o) => {
            // local v = σ (h − h0)
            let sg = frame.z.dot(z).signum();
            let h0 = (frame.o - o).dot(z);
            let k = semi_angle.tan();
            // r + k σ (h − h0) = (r − k σ h0) + k σ h
            Some(Meridian::Cone(r - k * sg * h0, k * sg))
        }
        Surface::Sphere { frame, r } if on_axis(frame.o) => Some(Meridian::Sphere(*r, (frame.o - o).dot(z))),
        Surface::Torus { frame, major, minor } if frame.z.cross(z).len() < 1e-12 && on_axis(frame.o) => {
            Some(Meridian::Torus(*major, *minor, (frame.o - o).dot(z)))
        }
        _ => None,
    }
}

/// Coaxial cylinder / cone / sphere pairs → circles.
fn coaxial(s1: &Surface, s2: &Surface, tol: f64) -> Option<SsResult> {
    let (o, z, x) = match s1 {
        Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => (frame.o, frame.z, frame.x),
        _ => return None,
    };
    let m1 = meridian(s1, o, z, tol)?;
    let m2 = meridian(s2, o, z, tol)?;
    use Meridian::*;
    // collect heights h with radius ρ(h)
    let mut hs: Vec<(f64, f64)> = vec![];
    let lin = |a: f64, b: f64| -> Option<f64> {
        if b.abs() < 1e-300 {
            None
        } else {
            Some(-a / b)
        }
    };
    match (&m1, &m2) {
        (Cyl(_), Cyl(_)) => return None, // handled by cyl_cyl
        (Cyl(r), Cone(r0, k)) | (Cone(r0, k), Cyl(r)) => {
            // r0 + k h = r (GUESS: only the ρ > 0 nappe, the one ck-geom
            // cone faces and closest_param use)
            if let Some(h) = lin(r0 - r, *k) {
                hs.push((h, *r));
            }
        }
        (Cyl(r), Sphere(rs, hc)) | (Sphere(rs, hc), Cyl(r)) => {
            let w2 = rs * rs - r * r;
            if w2 > 2.0 * rs * tol {
                let w = w2.sqrt();
                hs.push((hc - w, *r));
                hs.push((hc + w, *r));
            }
        }
        (Cone(a0, ka), Cone(b0, kb)) => {
            if (ka - kb).abs() < 1e-14 && (a0 - b0).abs() <= tol {
                return Some(SsResult::Coincident);
            }
            // a0 + ka h = b0 + kb h, both on their ρ > 0 nappe
            if let Some(h) = lin(a0 - b0, ka - kb) {
                if b0 + kb * h > 0.0 {
                    hs.push((h, a0 + ka * h));
                }
            }
        }
        (Cone(r0, k), Sphere(rs, hc)) | (Sphere(rs, hc), Cone(r0, k)) => {
            // (r0 + k h)² + (h − hc)² = R²
            let qa = k * k + 1.0;
            let qb = 2.0 * (r0 * k - hc);
            let qc = r0 * r0 + hc * hc - rs * rs;
            for h in ck_core::quad::quadratic(qa, qb, qc).iter() {
                hs.push((h, r0 + k * h));
            }
        }
        (Sphere(..), Sphere(..)) => return None,
        (Cyl(r), Torus(big, small, hc)) | (Torus(big, small, hc), Cyl(r)) => {
            // (r − R)² + (h − hc)² = minor²; a tangent contact (the fillet
            // ball touching the cylinder) is one circle
            let w2 = small * small - (r - big) * (r - big);
            if w2 >= -2.0 * small * tol {
                if w2 <= 2.0 * small * tol {
                    hs.push((*hc, *r));
                } else {
                    let w = w2.sqrt();
                    hs.push((hc - w, *r));
                    hs.push((hc + w, *r));
                }
            }
        }
        (Cone(r0, k), Torus(big, small, hc)) | (Torus(big, small, hc), Cone(r0, k)) => {
            // (r0 + k h − R)² + (h − hc)² = minor²; double root = tangent
            let (qa, qb, qc) = (k * k + 1.0, 2.0 * (k * (r0 - big) - hc), (r0 - big) * (r0 - big) + hc * hc - small * small);
            let disc = qb * qb - 4.0 * qa * qc;
            let scale = qb * qb + 4.0 * qa * qc.abs();
            if disc >= -1e-12 * scale {
                if disc <= 1e-12 * scale {
                    let h = -qb / (2.0 * qa);
                    hs.push((h, r0 + k * h));
                } else {
                    for h in ck_core::quad::quadratic(qa, qb, qc).iter() {
                        hs.push((h, r0 + k * h));
                    }
                }
            }
        }
        (Torus(..), _) | (_, Torus(..)) => return None,
    }
    let mut out = vec![];
    hs.sort_by(|a, b| a.0.total_cmp(&b.0));
    hs.dedup_by(|a, b| (a.0 - b.0).abs() <= tol);
    for (h, rho) in hs {
        if rho > tol {
            out.push(Curve::Circle { frame: frame_from(o + z * h, z, x), r: rho });
        }
    }
    Some(curves(out))
}


// ------------------------------------------------- screw spline x revolution

/// The two screw-like surface kinds `screw_rev` handles: an interpolated B-spline sweep face or an exact
/// [`Surface::Screw`] patch (u = rotation angle, v = profile parameter).
enum Patch<'a> {
    Bs(&'a ck_geom::nurbs::bsurf::BSplineSurface),
    Screw(&'a Surface),
}

impl<'a> Patch<'a> {
    fn of(s: &'a Surface) -> Option<Patch<'a>> {
        match s {
            Surface::BSpline(bs) => Some(Patch::Bs(bs)),
            Surface::Screw { .. } => Some(Patch::Screw(s)),
            _ => None,
        }
    }
    fn domain(&self) -> ((f64, f64), (f64, f64)) {
        match self {
            Patch::Bs(b) => b.domain(),
            Patch::Screw(s) => s.domain(),
        }
    }
    fn eval(&self, u: f64, v: f64) -> Vec3 {
        match self {
            Patch::Bs(b) => b.eval(u, v),
            Patch::Screw(s) => s.eval(u, v),
        }
    }
    fn rows(&self) -> usize {
        match self {
            Patch::Bs(b) => b.nu,
            Patch::Screw(s) => (48.0 * (s.domain().0 .1 - s.domain().0 .0) / std::f64::consts::TAU).ceil() as usize + 1,
        }
    }
    /// The iso-v curve over the whole u range (a screw's: the interpolated orbit, 48 rows per turn).
    fn iso_v(&self, v: f64) -> Option<ck_geom::nurbs::bspline::BSplineCurve> {
        match self {
            Patch::Bs(b) => Some(b.iso_v(v)),
            Patch::Screw(s) => {
                let (u0, u1) = s.domain().0;
                let n = self.rows().max(8);
                let us: Vec<f64> = (0..=n).map(|i| u0 + (u1 - u0) * i as f64 / n as f64).collect();
                let pts: Vec<Vec3> = us.iter().map(|&u| s.eval(u, v)).collect();
                ck_geom::fit::interpolate_with(&pts, 5, &us, ck_geom::fit::scaled_knots(&us, 5)).ok()
            }
        }
    }
}

/// A B-spline surface whose radius and height about the axis of a coaxial
/// revolution surface (cylinder / cone / sphere / torus) are
/// `ρ(u, v) = ρ(v)`, `h(u, v) = h(v) + k (u - u0)` (a helical-sweep side
/// face: u = rotation angle) meets it in curves that follow from the
/// meridian alone: a cylinder gives iso-v lines, the other surfaces one
/// Fast exact `Disjoint` / `Coincident` / helix-crossing solver for two coaxial `Surface::Screw`
/// surfaces with the same pitch `rise`. Every point `p` on a screw of axis `(o, a)` and pitch `c`
/// moves along a helix that crosses the plane `z = 0` at polar coordinates `(rho, psi)` where
/// `psi = theta - z / c`. Thus two coaxial same-pitch screw surfaces intersect iff their 2D
/// cross-section curves `gamma(v) = (rho(v) cos psi(v), rho(v) sin psi(v))` intersect (and their
/// `z`/`u` extents overlap); every transverse crossing `(v1*, v2*)` yields an exact helix
/// `u -> s1.eval(u, v1*)` over the overlapping `u` interval.
fn coaxial_screw_screw(s1: &Surface, s2: &Surface, bounds: Option<Bounds>, tol: f64) -> Option<SsResult> {
    let (
        Surface::Screw { profile: p1, axis_o: o1, axis: a1, rise: c1, urange: (u10, u11), vrange: (v10, v11) },
        Surface::Screw { profile: p2, axis_o: o2, axis: a2, rise: c2, urange: (u20, u21), vrange: (v20, v21) },
    ) = (s1, s2) else {
        return None;
    };
    if c1.abs() < 1e-9 || (c1 - c2).abs() > 1e-8 * (1.0 + c1.abs()) {
        return None;
    }
    if a1.cross(*a2).len() > 1e-9 {
        return None;
    }
    let a = *a1;
    let d_ax = (*o2 - *o1).cross(a).len();
    if d_ax > 1e-7 * (1.0 + o1.len() + o2.len()) {
        return None;
    }
    let e1 = ck_geom::any_perp(a);
    let e2 = a.cross(e1);
    let inv_c = 1.0 / *c1;
    let sgn2 = if a.dot(*a2) >= 0.0 { 1.0 } else { -1.0 };

    let gamma_at = |prof: &Curve, v: f64| -> ((f64, f64), f64, f64) {
        let w = prof.eval(v) - *o1;
        let z = w.dot(a);
        let x = w.dot(e1);
        let y = w.dot(e2);
        let r = x.hypot(y);
        let psi = y.atan2(x) - z * inv_c;
        let (sp, cp) = psi.sin_cos();
        ((r * cp, r * sp), r, z)
    };

    // Choose sample count adaptively so `psi` steps stay small even when the profile spans several turns in `z`.
    let z_span = |prof: &Curve, v0: f64, v1: f64| -> f64 {
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for i in 0..=8 {
            let z = (prof.eval(v0 + (v1 - v0) * i as f64 / 8.0) - *o1).dot(a);
            lo = lo.min(z);
            hi = hi.max(z);
        }
        hi - lo
    };
    let n1 = ((z_span(p1, *v10, *v11) * inv_c.abs() * 8.0).ceil() as usize).clamp(32, 256);
    let n2 = ((z_span(p2, *v20, *v21) * inv_c.abs() * 8.0).ceil() as usize).clamp(32, 256);

    let sample_prof = |prof: &Curve, v0: f64, v1: f64, u0: f64, u1: f64, sgn: f64, n: usize| -> (Vec<(f64, f64)>, f64, f64, f64, f64, f64) {
        let mut pts = Vec::with_capacity(n + 1);
        let (mut rmin, mut rmax) = (f64::INFINITY, f64::NEG_INFINITY);
        let (mut zmin, mut zmax) = (f64::INFINITY, f64::NEG_INFINITY);
        let mut max_seg = 0.0f64;
        for i in 0..=n {
            let v = v0 + (v1 - v0) * i as f64 / n as f64;
            let (q, r, z) = gamma_at(prof, v);
            pts.push(q);
            rmin = rmin.min(r);
            rmax = rmax.max(r);
            zmin = zmin.min(z);
            zmax = zmax.max(z);
            if i > 0 {
                let prev = pts[i - 1];
                max_seg = max_seg.max((q.0 - prev.0).hypot(q.1 - prev.1));
            }
        }
        let dz0 = *c1 * sgn * u0;
        let dz1 = *c1 * sgn * u1;
        let zlo = zmin + dz0.min(dz1);
        let zhi = zmax + dz0.max(dz1);
        (pts, rmin, rmax, zlo, zhi, max_seg)
    };

    let (pts1, r10, r11, z10, z11, seg1) = sample_prof(p1, *v10, *v11, *u10, *u11, 1.0, n1);
    let (pts2, r20, r21, z20, z21, seg2) = sample_prof(p2, *v20, *v21, *u20, *u21, sgn2, n2);

    let pad = 10.0 * tol + 1e-6;
    if r11 + pad < r20 || r21 + pad < r10 || z11 + pad < z20 || z21 + pad < z10 {
        return Some(SsResult::Disjoint);
    }

    let seg_dist2 = |q: (f64, f64), a: (f64, f64), b: (f64, f64)| -> f64 {
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let l2 = dx * dx + dy * dy;
        let t = if l2 > 0.0 { (((q.0 - a.0) * dx + (q.1 - a.1) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
        let ex = a.0 + t * dx - q.0;
        let ey = a.1 + t * dy - q.1;
        ex * ex + ey * ey
    };

    let mut min_d2 = f64::INFINITY;
    let mut max1_d2 = 0.0f64;
    for &q in &pts1 {
        let mut best = f64::INFINITY;
        for w in pts2.windows(2) {
            best = best.min(seg_dist2(q, w[0], w[1]));
        }
        min_d2 = min_d2.min(best);
        max1_d2 = max1_d2.max(best);
    }
    let mut max2_d2 = 0.0f64;
    for &q in &pts2 {
        let mut best = f64::INFINITY;
        for w in pts1.windows(2) {
            best = best.min(seg_dist2(q, w[0], w[1]));
        }
        min_d2 = min_d2.min(best);
        max2_d2 = max2_d2.max(best);
    }

    let safe_disjoint = seg1 + seg2 + pad;
    if min_d2 > safe_disjoint * safe_disjoint {
        return Some(SsResult::Disjoint);
    }
    let Some(_) = bounds else {
        return None;
    };
    let coinc_tol = (10.0 * tol).max(1e-5);
    if max1_d2 <= coinc_tol * coinc_tol || max2_d2 <= coinc_tol * coinc_tol {
        let z_ov_lo = z10.max(z20);
        let z_ov_hi = z11.min(z21);
        let on_other = |src: &Surface, dst: &Surface, prof: &Curve, (ua, ub): (f64, f64), (va, vb): (f64, f64), sgn: f64| -> bool {
            for k in 1..=5 {
                let f = k as f64 / 6.0;
                let v = va + (vb - va) * f;
                let z_prof = (prof.eval(v) - *o1).dot(a);
                let z_target = z_ov_lo + (z_ov_hi - z_ov_lo) * f;
                let u = ((z_target - z_prof) / (*c1 * sgn)).clamp(ua.min(ub), ua.max(ub));
                let p = src.eval(u, v);
                if dst.distance(p) > coinc_tol {
                    return false;
                }
            }
            true
        };
        if z_ov_lo <= z_ov_hi + pad
            && (on_other(s1, s2, p1, (*u10, *u11), (*v10, *v11), 1.0)
                || on_other(s2, s1, p2, (*u20, *u21), (*v20, *v21), sgn2))
        {
            return Some(SsResult::Coincident);
        }
    }

    // Solve transverse crossings of the 2D cross-section curves `gamma1(v1) = gamma2(v2)`.
    // Each transverse crossing is an exact helix `u -> s1.eval(u, v1*)`.
    let dv1 = (*v11 - *v10) / n1 as f64;
    let dv2 = (*v21 - *v20) / n2 as f64;
    let near_pad = (seg1 + seg2).max(1e-3);
    let mut roots: Vec<(f64, f64)> = vec![];
    for i in 0..n1 {
        let (a0, a1) = (pts1[i], pts1[i + 1]);
        let (ax0, ax1) = (a0.0.min(a1.0) - near_pad, a0.0.max(a1.0) + near_pad);
        let (ay0, ay1) = (a0.1.min(a1.1) - near_pad, a0.1.max(a1.1) + near_pad);
        for j in 0..n2 {
            let (b0, b1) = (pts2[j], pts2[j + 1]);
            if b0.0.max(b1.0) < ax0 || b0.0.min(b1.0) > ax1 || b0.1.max(b1.1) < ay0 || b0.1.min(b1.1) > ay1 {
                continue;
            }
            let (da, db) = ((a1.0 - a0.0, a1.1 - a0.1), (b1.0 - b0.0, b1.1 - b0.1));
            let det = da.0 * (-db.1) - da.1 * (-db.0);
            let (s_seed, t_seed) = if det.abs() > 1e-14 {
                let (rx, ry) = (b0.0 - a0.0, b0.1 - a0.1);
                let s = (rx * (-db.1) - ry * (-db.0)) / det;
                let t = (da.0 * ry - da.1 * rx) / det;
                if !(-0.25..=1.25).contains(&s) || !(-0.25..=1.25).contains(&t) {
                    continue;
                }
                (s.clamp(0.0, 1.0), t.clamp(0.0, 1.0))
            } else {
                // Near-parallel segments close together: bail to general marcher.
                if seg_dist2(a0, b0, b1).min(seg_dist2(a1, b0, b1)) <= near_pad * near_pad {
                    return None;
                }
                continue;
            };
            let mut v1 = (*v10 + (i as f64 + s_seed) * dv1).clamp(*v10, *v11);
            let mut v2 = (*v20 + (j as f64 + t_seed) * dv2).clamp(*v20, *v21);
            let h1 = 1e-7 * (*v11 - *v10).abs().max(1.0);
            let h2 = 1e-7 * (*v21 - *v20).abs().max(1.0);
            let mut converged = false;
            for _ in 0..16 {
                let (g1, r1, _) = gamma_at(p1, v1);
                let (g2, _, _) = gamma_at(p2, v2);
                let fx = g1.0 - g2.0;
                let fy = g1.1 - g2.1;
                if fx.hypot(fy) <= 1e-10 * (1.0 + r1) {
                    converged = true;
                    break;
                }
                let (g1p, _, _) = gamma_at(p1, (v1 + h1).min(*v11));
                let (g1m, _, _) = gamma_at(p1, (v1 - h1).max(*v10));
                let dv1_eff = (v1 + h1).min(*v11) - (v1 - h1).max(*v10);
                let (g2p, _, _) = gamma_at(p2, (v2 + h2).min(*v21));
                let (g2m, _, _) = gamma_at(p2, (v2 - h2).max(*v20));
                let dv2_eff = (v2 + h2).min(*v21) - (v2 - h2).max(*v20);
                if dv1_eff <= 0.0 || dv2_eff <= 0.0 {
                    break;
                }
                let j00 = (g1p.0 - g1m.0) / dv1_eff;
                let j10 = (g1p.1 - g1m.1) / dv1_eff;
                let j01 = -(g2p.0 - g2m.0) / dv2_eff;
                let j11 = -(g2p.1 - g2m.1) / dv2_eff;
                let jdet = j00 * j11 - j01 * j10;
                let nrm = (j00.hypot(j10) * j01.hypot(j11)).max(1e-30);
                if jdet.abs() < 1e-7 * nrm {
                    // Tangent crossing: fall back to general marcher.
                    return None;
                }
                let step1 = (fx * j11 - fy * j01) / jdet;
                let step2 = (j00 * fy - j10 * fx) / jdet;
                v1 = (v1 - step1).clamp(*v10, *v11);
                v2 = (v2 - step2).clamp(*v20, *v21);
            }
            if converged {
                let dedup1 = 1e-5 * (*v11 - *v10).abs().max(1.0);
                let dedup2 = 1e-5 * (*v21 - *v20).abs().max(1.0);
                if !roots.iter().any(|&(rv1, rv2)| (rv1 - v1).abs() < dedup1 && (rv2 - v2).abs() < dedup2) {
                    roots.push((v1, v2));
                }
            }
        }
    }
    if roots.is_empty() {
        // Only claim Disjoint if no segment pair was closer than `safe_disjoint` (already handled above).
        return None;
    }

    let (a2_u, b2_u) = if sgn2 > 0.0 { (*u20, *u21) } else { (-*u21, -*u20) };
    let mut out: Vec<SsCurve> = vec![];
    for (v1, v2) in roots {
        let (_, _, z1) = gamma_at(p1, v1);
        let (_, _, z2) = gamma_at(p2, v2);
        let delta = (z1 - z2) * inv_c;
        let u_lo = u10.max(a2_u - delta);
        let u_hi = u11.min(b2_u - delta);
        if u_hi - u_lo <= 1e-9 {
            continue;
        }
        let n = ((48.0 * (u_hi - u_lo) / std::f64::consts::TAU).ceil() as usize + 1).max(8);
        let us: Vec<f64> = (0..=n).map(|i| u_lo + (u_hi - u_lo) * i as f64 / n as f64).collect();
        let pts: Vec<Vec3> = us.iter().map(|&u| s1.eval(u, v1)).collect();
        // Verify 3 interior points lie on `s2` within `tol`; otherwise fall back to `march`.
        for k in [n / 4, n / 2, (3 * n) / 4] {
            if s2.distance(pts[k]) > (10.0 * tol).max(1e-5) {
                return None;
            }
        }
        let Ok(curve) = ck_geom::fit::interpolate_with(&pts, 5, &us, ck_geom::fit::scaled_knots(&us, 5)) else {
            return None;
        };
        let n_samp = (n * 2).max(16);
        let (c0, c1_k) = (curve.knots[curve.degree], curve.knots[curve.knots.len() - 1 - curve.degree]);
        let spts: Vec<Vec3> = (0..=n_samp).map(|i| curve.eval(c0 + (c1_k - c0) * i as f64 / n_samp as f64)).collect();
        out.push(SsCurve::Fitted { pts: spts, curve: Curve::BSpline(curve), closed: false });
    }
    Some(if out.is_empty() { SsResult::Disjoint } else { SsResult::Curves(out) })
}

/// `u = φ(v)` curve per meridian branch. Replaces marching a 7-19 turn
/// spline (minutes). `None` = not such a pair (march instead).
fn screw_rev(sp: &Surface, rev: &Surface, tol: f64) -> Option<SsResult> {
    let bs = Patch::of(sp)?;
    let (o, z) = match rev {
        Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } | Surface::Sphere { frame, .. } | Surface::Torus { frame, .. } | Surface::Plane { frame } => (frame.o, frame.z),
        _ => return None,
    };
    // a plane normal to the axis is the meridian `h = 0` (the screw check
    // below rejects planes that are not normal to the spline's own axis)
    let m = match rev {
        Surface::Plane { .. } => Meridian::Cone(0.0, f64::INFINITY),
        _ => meridian(rev, o, z, tol)?,
    };
    let ((u0, u1), (v0, v1)) = bs.domain();
    if !(u1 - u0).is_finite() || u1 - u0 < 1e-9 || v1 - v0 < 1e-12 {
        return None;
    }
    let rh = |p: Vec3| {
        let d = p - o;
        let h = d.dot(z);
        ((d - z * h).len(), h)
    };
    let vm = 0.5 * (v0 + v1);
    let k = (rh(bs.eval(u1, vm)).1 - rh(bs.eval(u0, vm)).1) / (u1 - u0);
    if k.abs() < 1e-9 {
        return None;
    }
    let chk = 2e-6;
    for j in 0..=4 {
        let v = v0 + (v1 - v0) * (j as f64 + 0.13) / 4.26;
        let (r0, h0) = rh(bs.eval(u0, v));
        for i in 0..=24 {
            let u = u0 + (u1 - u0) * (i as f64 + 0.37) / 24.74;
            let (r, h) = rh(bs.eval(u, v));
            if (r - r0).abs() > chk || (h - h0 - k * (u - u0)).abs() > chk {
                return None;
            }
        }
    }
    let rho_h = |v: f64| rh(bs.eval(u0, v));
    let nsamp = 96usize;
    let vs: Vec<f64> = (0..=nsamp).map(|i| v0 + (v1 - v0) * i as f64 / nsamp as f64).collect();
    let mut out: Vec<SsCurve> = vec![];
    if let Meridian::Cyl(r) = m {
        // roots of ρ(v) = r
        let g = |v: f64| rho_h(v).0 - r;
        for w in vs.windows(2) {
            let (mut a, mut b) = (w[0], w[1]);
            let (ga, gb) = (g(a), g(b));
            if ga == 0.0 && a != v0 {
                continue; // reported by the previous window
            }
            if ga * gb > 0.0 || (ga == 0.0 && gb == 0.0) {
                continue;
            }
            for _ in 0..60 {
                let c = 0.5 * (a + b);
                if g(c) * ga > 0.0 {
                    a = c;
                } else {
                    b = c;
                }
            }
            let v = 0.5 * (a + b);
            let curve = bs.iso_v(v)?;
            let n = (bs.rows() * 2).max(16);
            let (c0, c1) = (curve.knots[curve.degree], curve.knots[curve.knots.len() - 1 - curve.degree]);
            let pts: Vec<Vec3> = (0..=n).map(|i| curve.eval(c0 + (c1 - c0) * i as f64 / n as f64)).collect();
            out.push(SsCurve::Fitted { pts, curve: Curve::BSpline(curve), closed: false });
        }
        return Some(if out.is_empty() { SsResult::Disjoint } else { SsResult::Curves(out) });
    }
    // heights of branch `b` at radius ρ
    let (nb, hb): (usize, Box<dyn Fn(f64, usize) -> Option<f64>>) = match m {
        Meridian::Cyl(_) => unreachable!(),
        Meridian::Cone(_, kc) if kc.is_infinite() => (1, Box::new(|_, _| Some(0.0))),
        Meridian::Cone(r0, kc) => {
            if kc.abs() < 1e-12 {
                return None;
            }
            (1, Box::new(move |rho, _| Some((rho - r0) / kc)))
        }
        Meridian::Sphere(rs, hc) => (
            2,
            Box::new(move |rho, b| {
                let w2 = rs * rs - rho * rho;
                (w2 >= 0.0).then(|| hc + if b == 0 { -w2.sqrt() } else { w2.sqrt() })
            }),
        ),
        Meridian::Torus(big, small, hc) => (
            2,
            Box::new(move |rho, b| {
                let w2 = small * small - (rho - big) * (rho - big);
                (w2 >= 0.0).then(|| hc + if b == 0 { -w2.sqrt() } else { w2.sqrt() })
            }),
        ),
    };
    for b in 0..nb {
        // φ(v) on this branch, None where undefined or outside [u0, u1]
        let phi = |v: f64| -> Option<f64> {
            let (rho, h) = rho_h(v);
            let p = u0 + (hb(rho, b)? - h) / k;
            (p >= u0 - 1e-12 && p <= u1 + 1e-12).then(|| p.clamp(u0, u1))
        };
        let vals: Vec<Option<f64>> = vs.iter().map(|&v| phi(v)).collect();
        let mut i = 0;
        while i <= nsamp {
            if vals[i].is_none() {
                i += 1;
                continue;
            }
            let mut j = i;
            while j < nsamp && vals[j + 1].is_some() {
                j += 1;
            }
            // run i..=j; extend to the exact boundary on either side
            let mut vlist: Vec<f64> = vs[i..=j].to_vec();
            let edge = |valid: f64, invalid: f64| -> f64 {
                let (mut a, mut c) = (valid, invalid);
                for _ in 0..50 {
                    let mid = 0.5 * (a + c);
                    if phi(mid).is_some() {
                        a = mid;
                    } else {
                        c = mid;
                    }
                }
                a
            };
            if i > 0 {
                vlist.insert(0, edge(vs[i], vs[i - 1]));
            }
            if j < nsamp {
                vlist.push(edge(vs[j], vs[j + 1]));
            }
            let mut pts: Vec<Vec3> = vec![];
            for v in vlist {
                let p = bs.eval(phi(v)?, v);
                if pts.last().is_none_or(|q| q.dist(p) > 1e-9) {
                    pts.push(p);
                }
            }
            if pts.len() >= 2 {
                let c = interpolate(&pts, 3.min(pts.len() - 1), Param::ChordLength).ok()?;
                out.push(SsCurve::Fitted { pts, curve: Curve::BSpline(c), closed: false });
            }
            i = j + 1;
        }
    }
    Some(if out.is_empty() { SsResult::Disjoint } else { SsResult::Curves(out) })
}


// ------------------------------------------- long ruled spline x quadric

/// Implicit function of an analytic surface (zero set = the surface).
pub(super) fn implicit(s: &Surface) -> Option<Box<dyn Fn(Vec3) -> f64>> {
    Some(match s.clone() {
        Surface::Plane { frame } => Box::new(move |p| (p - frame.o).dot(frame.z)),
        Surface::Cylinder { frame, r } => Box::new(move |p| {
            let d = p - frame.o;
            (d - frame.z * d.dot(frame.z)).len() - r
        }),
        Surface::Cone { frame, r, semi_angle } => {
            let k = semi_angle.tan();
            Box::new(move |p| {
                let d = p - frame.o;
                let h = d.dot(frame.z);
                (d - frame.z * h).len() - (r + k * h)
            })
        }
        Surface::Sphere { frame, r } => Box::new(move |p| (p - frame.o).len() - r),
        Surface::Torus { frame, major, minor } => Box::new(move |p| {
            let d = p - frame.o;
            let h = d.dot(frame.z);
            let rho = (d - frame.z * h).len();
            ((rho - major).powi(2) + h * h).sqrt() - minor
        }),
        _ => return None,
    })
}

/// A long (many u-spans) non-rational B-spline surface that is linear in v
/// (a screw / ruled sweep face) against an analytic surface: the lines
/// `v -> S(u, v)` meet the quadric in 0-2 points, tracked along u inside
/// `b` only. Replaces marching, whose closest-point corrector costs
/// O(spans) per step. `None` = not such a pair.
fn long_spline_implicit(sp: &Surface, other: &Surface, b: Bounds, tol: f64) -> Option<SsResult> {
    let Surface::BSpline(bs) = sp else { return None };
    if bs.weights.is_some() || bs.deg_v != 1 || bs.nv != 2 {
        return None;
    }
    let f = implicit(other)?;
    let spans: Vec<usize> = (bs.deg_u..bs.nu).filter(|&s| bs.knots_u[s] < bs.knots_u[s + 1]).collect();
    if spans.len() < 32 {
        return None;
    }
    let ((_, _), (v0, v1)) = bs.domain();
    let pad = tol.max(1e-9) * 10.0;
    // spans whose control-net box meets the bounds
    let hit: Vec<bool> = spans
        .iter()
        .map(|&s| {
            let (mut lo, mut hi) = (Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY), Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY));
            for i in s - bs.deg_u..=s {
                for j in 0..2 {
                    let c = bs.cp(i, j);
                    lo = lo.min(c);
                    hi = hi.max(c);
                }
            }
            lo.x <= b.hi.x + pad && hi.x >= b.lo.x - pad && lo.y <= b.hi.y + pad && hi.y >= b.lo.y - pad && lo.z <= b.hi.z + pad && hi.z >= b.lo.z - pad
        })
        .collect();
    let point = |u: f64, t: f64| bs.eval(u, v0 + (v1 - v0) * t);
    // roots t in [0, 1] of f(S(u, t))
    let roots_at = |u: f64| -> Vec<f64> {
        let nt = 8usize;
        let g = |t: f64| f(point(u, t));
        let ts: Vec<f64> = (0..=nt).map(|j| j as f64 / nt as f64).collect();
        let gs: Vec<f64> = ts.iter().map(|&t| g(t)).collect();
        let mut out = vec![];
        for j in 0..nt {
            if gs[j] == 0.0 {
                out.push(ts[j]);
            } else if gs[j] * gs[j + 1] < 0.0 {
                let (mut a, mut c) = (ts[j], ts[j + 1]);
                let ga = gs[j];
                for _ in 0..50 {
                    let m = 0.5 * (a + c);
                    if g(m) * ga > 0.0 {
                        a = m;
                    } else {
                        c = m;
                    }
                }
                out.push(0.5 * (a + c));
            }
        }
        if gs[nt] == 0.0 {
            out.push(1.0);
        }
        out
    };
    let per_span = 4usize;
    let mut out: Vec<SsCurve> = vec![];
    let mut i = 0;
    while i < spans.len() {
        if !hit[i] {
            i += 1;
            continue;
        }
        let mut j = i;
        while j + 1 < spans.len() && hit[j + 1] {
            j += 1;
        }
        // run of spans i..=j (extended by one on each side)
        let (ia, ib) = (i.saturating_sub(1), (j + 1).min(spans.len() - 1));
        let mut tracks: Vec<Vec<(f64, f64)>> = vec![];
        let mut active: Vec<usize> = vec![];
        let finish = |tr: Vec<(f64, f64)>, out: &mut Vec<SsCurve>| {
            if tr.len() < 2 {
                return;
            }
            let mut pts: Vec<Vec3> = tr.iter().map(|&(u, t)| point(u, t)).collect();
            pts.dedup_by(|a, c| a.dist(*c) < 1e-9);
            if pts.len() < 2 {
                return;
            }
            if pts.len() > 400 {
                let n = pts.len();
                pts = (0..400).map(|k| pts[(k * (n - 1)) / 399]).collect();
            }
            if let Ok(c) = interpolate(&pts, 3.min(pts.len() - 1), Param::ChordLength) {
                out.push(SsCurve::Fitted { pts, curve: Curve::BSpline(c), closed: false });
            }
        };
        let mut prev_u: Option<f64> = None;
        for si in ia..=ib {
            let s = spans[si];
            let (ua, ub) = (bs.knots_u[s], bs.knots_u[s + 1]);
            for k in 0..=per_span {
                if si > ia && k == 0 {
                    continue;
                }
                let u = ua + (ub - ua) * k as f64 / per_span as f64;
                let rs = roots_at(u);
                // match roots to active tracks by nearest t
                let mut used = vec![false; rs.len()];
                let mut still: Vec<usize> = vec![];
                for &ti in &active {
                    let last = tracks[ti].last().unwrap().1;
                    let best = rs.iter().enumerate().filter(|(q, _)| !used[*q]).min_by(|a, c| (a.1 - last).abs().total_cmp(&(c.1 - last).abs()));
                    match best {
                        Some((q, &t)) if (t - last).abs() < 0.2 => {
                            used[q] = true;
                            tracks[ti].push((u, t));
                            still.push(ti);
                        }
                        _ => {
                            // the root left [0, 1] between prev_u and u: end exactly at the boundary
                            if let Some(pu) = prev_u {
                                let edge_t = if last < 0.5 { 0.0 } else { 1.0 };
                                let g = |uu: f64| f(point(uu, edge_t));
                                let (mut a, mut c) = (pu, u);
                                let ga = g(a);
                                if ga * g(c) < 0.0 {
                                    for _ in 0..50 {
                                        let m = 0.5 * (a + c);
                                        if g(m) * ga > 0.0 {
                                            a = m;
                                        } else {
                                            c = m;
                                        }
                                    }
                                    tracks[ti].push((0.5 * (a + c), edge_t));
                                }
                            }
                            let tr = std::mem::take(&mut tracks[ti]);
                            finish(tr, &mut out);
                        }
                    }
                }
                active = still;
                for (q, &t) in rs.iter().enumerate() {
                    if !used[q] {
                        let mut tr = vec![];
                        // started between prev_u and u: begin exactly at the boundary
                        if let Some(pu) = prev_u {
                            if t < 0.05 || t > 0.95 {
                                let edge_t = if t < 0.5 { 0.0 } else { 1.0 };
                                let g = |uu: f64| f(point(uu, edge_t));
                                let (mut a, mut c) = (pu, u);
                                let ga = g(a);
                                if ga * g(c) < 0.0 {
                                    for _ in 0..50 {
                                        let m = 0.5 * (a + c);
                                        if g(m) * ga > 0.0 {
                                            a = m;
                                        } else {
                                            c = m;
                                        }
                                    }
                                    tr.push((0.5 * (a + c), edge_t));
                                }
                            }
                        }
                        tr.push((u, t));
                        tracks.push(tr);
                        active.push(tracks.len() - 1);
                    }
                }
                prev_u = Some(u);
            }
        }
        for ti in active {
            let tr = std::mem::take(&mut tracks[ti]);
            finish(tr, &mut out);
        }
        i = j + 1;
    }
    Some(if out.is_empty() { SsResult::Disjoint } else { SsResult::Curves(out) })
}

// ---------------------------------------------------------------- marching

/// Newton corrector: the point on both surfaces closest to `pred` within
/// the plane through `pred` normal to `dir`.
pub fn correct(s1: &Surface, s2: &Surface, pred: Vec3, dir: Vec3, tol: f64) -> Option<Vec3> {
    let mut p = pred;
    for _ in 0..50 {
        let (u1, v1, q1) = s1.closest_point(p);
        let (u2, v2, q2) = s2.closest_point(p);
        let n1 = s1.normal(u1, v1);
        let n2 = s2.normal(u2, v2);
        let d1 = (p - q1).dot(n1);
        let d2 = (p - q2).dot(n2);
        let d3 = (p - pred).dot(dir);
        if d1.abs() < tol * 1e-4 && d2.abs() < tol * 1e-4 && d3.abs() < tol * 1e-4 {
            return Some(p);
        }
        let dp = solve3([n1, n2, dir], [-d1, -d2, -d3])?;
        p = p + dp;
        if !p.is_finite() {
            return None;
        }
    }
    let ok = s1.distance(p) <= tol && s2.distance(p) <= tol;
    if ok {
        Some(p)
    } else {
        None
    }
}

fn tangent(s1: &Surface, s2: &Surface, p: Vec3) -> Option<Vec3> {
    let (u1, v1) = s1.closest_param(p);
    let (u2, v2) = s2.closest_param(p);
    s1.normal(u1, v1).cross(s2.normal(u2, v2)).try_normalize()
}

pub(super) fn inside(b: &Bounds, p: Vec3, pad: f64) -> bool {
    p.x >= b.lo.x - pad && p.y >= b.lo.y - pad && p.z >= b.lo.z - pad && p.x <= b.hi.x + pad && p.y <= b.hi.y + pad && p.z <= b.hi.z + pad
}

/// uv box of `s` covering the bounds (angular params: full period).
fn uv_box(s: &Surface, b: &Bounds) -> ((f64, f64), (f64, f64)) {
    let ((du0, du1), (dv0, dv1)) = s.domain();
    let (pu, pv) = s.periods();
    let (mut u0, mut u1, mut v0, mut v1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
    // (the spline's content hash once, not once per lattice point)
    let fp = s.foot_key();
    let sp = s.screw_foot_prep();
    for i in 0..27 {
        let f = |k: usize, a: f64, c: f64| a + (c - a) * 0.5 * k as f64;
        let p = Vec3::new(f(i % 3, b.lo.x, b.hi.x), f((i / 3) % 3, b.lo.y, b.hi.y), f(i / 9, b.lo.z, b.hi.z));
        let (u, v) = match &sp {
            Some(prep) => prep.closest_param(s, p),
            None => s.closest_param_keyed(p, fp),
        };
        u0 = u0.min(u);
        u1 = u1.max(u);
        v0 = v0.min(v);
        v1 = v1.max(v);
    }
    let pad_u = (u1 - u0) * 0.1 + 1e-9;
    let pad_v = (v1 - v0) * 0.1 + 1e-9;
    let (u0, u1) = if pu.is_some() { (du0, du1) } else { ((u0 - pad_u).max(du0), (u1 + pad_u).min(du1)) };
    let (v0, v1) = if pv.is_some() { (dv0, dv1) } else { ((v0 - pad_v).max(dv0), (v1 + pad_v).min(dv1)) };
    ((u0, u1), (v0, v1))
}

// ---- parameter-space marcher (warm-started 4x4 Newton, cf. original f2503)

pub type Uv4 = [f64; 4];

#[derive(Clone, Copy)]
struct UvWrap {
    u0: f64,
    u1: f64,
    v0: f64,
    v1: f64,
    pu: Option<f64>,
    pv: Option<f64>,
}

impl UvWrap {
    #[inline]
    fn new(s: &Surface) -> Self {
        let ((u0, u1), (v0, v1)) = s.domain();
        let (pu, pv) = s.periods();
        Self { u0, u1, v0, v1, pu, pv }
    }

    #[inline]
    fn wrap(&self, u: f64, v: f64) -> (f64, f64) {
        let wu = match self.pu {
            Some(p) if self.u0.is_finite() => self.u0 + (u - self.u0).rem_euclid(p),
            _ => u.clamp(self.u0, self.u1),
        };
        let wv = match self.pv {
            Some(p) if self.v0.is_finite() => self.v0 + (v - self.v0).rem_euclid(p),
            _ => v.clamp(self.v0, self.v1),
        };
        (wu, wv)
    }
}

pub(super) fn wrap_uv(s: &Surface, u: f64, v: f64) -> (f64, f64) {
    UvWrap::new(s).wrap(u, v)
}

/// Gauss-Newton projection of `t` onto `s` from a warm start.
pub(super) fn refine_uv(s: &Surface, mut u: f64, mut v: f64, t: Vec3) -> (f64, f64) {
    if let Surface::Plane { frame } = s {
        let d = t - frame.o;
        return (d.dot(frame.x), d.dot(frame.y));
    }
    let w = UvWrap::new(s);
    for _ in 0..3 {
        let d = s.derivs1(u, v);
        let r = t - d.p;
        let (a, b, c) = (d.du.dot(d.du), d.du.dot(d.dv), d.dv.dot(d.dv));
        let det = a * c - b * b;
        if !(det.abs() > 1e-30 * (a * c).abs().max(1e-300)) {
            break;
        }
        let (ru, rv) = (r.dot(d.du), r.dot(d.dv));
        let (du, dv) = ((ru * c - rv * b) / det, (a * rv - b * ru) / det);
        if !du.is_finite() || !dv.is_finite() {
            break;
        }
        (u, v) = w.wrap(u + du, v + dv);
    }
    (u, v)
}

pub(super) fn solve4(mut a: [[f64; 5]; 4]) -> Option<[f64; 4]> {
    for c in 0..4 {
        let mut piv = c;
        for r in c + 1..4 {
            if a[r][c].abs() > a[piv][c].abs() {
                piv = r;
            }
        }
        if !(a[piv][c].abs() > 1e-14) {
            return None;
        }
        a.swap(c, piv);
        for r in c + 1..4 {
            let f = a[r][c] / a[c][c];
            for k in c..5 {
                a[r][k] -= f * a[c][k];
            }
        }
    }
    let mut x = [0.0; 4];
    for r in (0..4).rev() {
        let mut v = a[r][4];
        for k in r + 1..4 {
            v -= a[r][k] * x[k];
        }
        x[r] = v / a[r][r];
    }
    x.iter().all(|v| v.is_finite()).then_some(x)
}

/// Newton on (u1, v1, u2, v2): S1 = S2 and (S1 - pred)·dir = 0.
pub(super) fn correct_uv(s1: &Surface, s2: &Surface, pred: Vec3, dir: Vec3, uv: Uv4, tol: f64) -> Option<(Vec3, Uv4)> {
    correct_uv_d(s1, s2, pred, dir, uv, tol).map(|(p, uv, _, _)| (p, uv))
}

/// `correct_uv` that also returns the second derivatives of both surfaces at
/// the converged parameters (the last Newton evaluation): the tracer derives
/// the next tangent from them instead of evaluating both surfaces again.
fn correct_uv_d(s1: &Surface, s2: &Surface, pred: Vec3, dir: Vec3, uv: Uv4, tol: f64) -> Option<(Vec3, Uv4, SurfDerivs, SurfDerivs)> {
    let eps = tol * 1e-4;
    let (mut u1, mut v1) = refine_uv(s1, uv[0], uv[1], pred);
    let (mut u2, mut v2) = refine_uv(s2, uv[2], uv[3], pred);
    let w1 = UvWrap::new(s1);
    let w2 = UvWrap::new(s2);
    for _ in 0..30 {
        let d1 = s1.derivs1(u1, v1);
        let d2 = s2.derivs1(u2, v2);
        let f = d1.p - d2.p;
        let g = (d1.p - pred).dot(dir);
        if f.x.abs() < eps && f.y.abs() < eps && f.z.abs() < eps && g.abs() < eps {
            return Some(((d1.p + d2.p) * 0.5, [u1, v1, u2, v2], d1, d2));
        }
        let m = [
            [d1.du.x, d1.dv.x, -d2.du.x, -d2.dv.x, -f.x],
            [d1.du.y, d1.dv.y, -d2.du.y, -d2.dv.y, -f.y],
            [d1.du.z, d1.dv.z, -d2.du.z, -d2.dv.z, -f.z],
            [d1.du.dot(dir), d1.dv.dot(dir), 0.0, 0.0, -g],
        ];
        let x = solve4(m)?;
        (u1, v1) = w1.wrap(u1 + x[0], v1 + x[1]);
        (u2, v2) = w2.wrap(u2 + x[2], v2 + x[3]);
    }
    None
}

pub(super) fn tangent_uv(s1: &Surface, s2: &Surface, uv: Uv4) -> Option<Vec3> {
    s1.normal(uv[0], uv[1]).cross(s2.normal(uv[2], uv[3])).try_normalize()
}

/// `Surface::normal` at `(u, v)` given `derivs2(u, v)`: the free-form kinds
/// define the normal as `derivs2(u, v).normal()` (bit-identical reuse); the
/// closed-form kinds keep their own expression.
fn normal_from(s: &Surface, u: f64, v: f64, d: &SurfDerivs) -> Vec3 {
    match s {
        Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Sphere { .. } | Surface::Torus { .. } | Surface::Cone { .. } | Surface::Offset { .. } => s.normal(u, v),
        _ => d.normal(),
    }
}

/// `tangent_uv` from the derivatives `correct_uv_d` already evaluated, with the sine of the angle
/// between the two normals (small near a tangent contact or a branch point).
fn tangent_from(s1: &Surface, s2: &Surface, uv: Uv4, d1: &SurfDerivs, d2: &SurfDerivs) -> Option<(Vec3, f64)> {
    let c = normal_from(s1, uv[0], uv[1], d1).cross(normal_from(s2, uv[2], uv[3], d2));
    c.try_normalize().map(|t| (t, c.len()))
}

#[derive(Clone, Copy)]
pub struct MPt {
    pub p: Vec3,
    pub uv: Uv4,
}

/// Marching SSI inside `b`. `step` = chord length of the march.
pub fn march(s1: &Surface, s2: &Surface, b: Bounds, tol: f64, step: f64) -> Vec<SsCurve> {
    let diag = (b.hi - b.lo).len().max(step);
    let pad = step * 2.0;
    let mut seeds: Vec<MPt> = vec![];
    static SSI_GRID_ENV: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    static SSI_LOG_ENV: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    let ssi_log = *SSI_LOG_ENV.get_or_init(|| std::env::var_os("CK_SSI_LOG").is_some());
    let mut grid_seeds = grid_seeds_on() || *SSI_GRID_ENV.get_or_init(|| std::env::var_os("CK_SSI_GRID").is_some());
    let t_all = super::patch::now();
    if !grid_seeds {
        let t_seed = super::patch::now();
        // patch-box cell pairs and their boundary curves (the original's scheme, `patch.rs`)
        let g1 = super::patch::grid(s1, uv_box(s1, &b), tol);
        let g2 = super::patch::grid(s2, uv_box(s2, &b), tol);
        let r = super::patch::seeds(s1, s2, &g1, &g2, &b, tol, step, pad);
        super::patch::add_time(5, t_seed);
        if ssi_log {
            let st = super::patch::stats();
            eprintln!("ssi: {} x {} step {step:.4} diag {diag:.3}: {:?} seeds, cumulative pairs {} newtons {}", s1.kind(), s2.kind(), r.as_ref().map(|(v, strong)| (v.len(), *strong)), st[1], st[2]);
        }
        match r {
            None => {
                super::patch::add_time(6, t_all);
                return vec![];
            }
            Some((v, strong)) if v.is_empty() => {
                if !strong {
                    super::patch::add_time(6, t_all);
                    return vec![];
                }
                // boxes overlap but no boundary / centre seed: the projection grids, for robustness
                super::patch::STATS[4].fetch_add(1, Ordering::Relaxed);
                if ssi_log {
                    eprintln!("ssi: patch seeding found nothing for {} x {}: projection-grid fallback", s1.kind(), s2.kind());
                }
                grid_seeds = true;
            }
            Some((v, _)) => seeds = v,
        }
    }
    // seeds from a uv grid on s1 (and on s2, for small features of s2)
    for (swap, (sa, sb)) in [(false, (s1, s2)), (true, (s2, s1))] {
        if !grid_seeds {
            break;
        }
        let ((u0, u1), (v0, v1)) = uv_box(sa, &b);
        let n = 24;
        let thr = diag / n as f64 * 2.0;
        // successive grid points project to nearby feet: warm-start the
        // projection from the previous foot (the global search of a big
        // spline net dominates otherwise)
        let prep_b = if let Surface::BSpline(bs) = sb { Some(bs.closest_prep()) } else { None };
        for i in 0..=n {
            for j in 0..=n {
                let (ua, va) = (u0 + (u1 - u0) * i as f64 / n as f64, v0 + (v1 - v0) * j as f64 / n as f64);
                let p0 = sa.eval(ua, va);
                if !inside(&b, p0, pad) {
                    continue;
                }
                let Some((ub, vb, q1)) = sb.closest_point_within_prep(prep_b.as_deref(), p0, thr) else { continue };
                let uv = if swap { [ub, vb, ua, va] } else { [ua, va, ub, vb] };
                let Some(t) = tangent_uv(s1, s2, uv) else { continue };
                let pred = (p0 + q1) * 0.5;
                if let Some((p, uv)) = correct_uv(s1, s2, pred, t, uv, tol) {
                    if inside(&b, p, pad) && p.dist(p0) <= thr {
                        seeds.push(MPt { p, uv });
                    }
                }
            }
        }
    }
    let mut out: Vec<SsCurve> = vec![];
    // (point, exclusion radius): a seed this close to an already traced point
    // lies on the same curve; the radius follows the local sample spacing, not
    // the nominal step (loops smaller than the step must not shadow each other)
    let mut traced: Vec<(Vec3, f64)> = vec![];
    for seed in seeds {
        if traced.iter().any(|(q, r)| q.dist(seed.p) < *r) {
            continue;
        }
        let Some(t0) = tangent_uv(s1, s2, seed.uv) else { continue };
        let both = |hops: bool| {
            let (fwd, closed, cap_f) = trace(s1, s2, seed, t0, &b, tol, step, pad, hops);
            if closed {
                let mut p = fwd;
                p.push(seed);
                return (p, true, cap_f);
            }
            let (bwd, _, cap_b) = trace(s1, s2, seed, -t0, &b, tol, step, pad, hops);
            let mut p: Vec<MPt> = bwd.into_iter().rev().collect();
            p.pop(); // seed duplicated
            p.extend(fwd);
            (p, false, cap_f || cap_b)
        };
        // a trace that neither closes nor leaves the box within its step cap has hopped between branches that pass
        // within the corrector's reach (see `trace`): trace that seed again refusing such hops (a trace that ends
        // normally is kept as it is)
        let (pts, closed, capped) = both(false);
        let (pts, closed) = if capped {
            let (p, c, _) = both(true);
            (p, c)
        } else {
            (pts, closed)
        };
        if pts.len() < 2 {
            // a seed the tracer cannot leave shadows its neighbours too (every seed along a tangent
            // contact would otherwise pay a full failing trace)
            traced.push((seed.p, step));
            continue;
        }
        let mut pts = pts;
        if !closed {
            // a march stops up to a step short of a surface's domain edge (loft seams,
            // sphere poles): finish the curve exactly on it so the neighbouring
            // face's curve meets it at the same point
            let n = pts.len();
            if let Some(e) = extend_to_domain_edge(s1, s2, &pts[n - 1], &pts[n - 2], &b, tol, step, pad) {
                pts.push(e);
            }
            if let Some(e) = extend_to_domain_edge(s1, s2, &pts[0], &pts[1], &b, tol, step, pad) {
                pts.insert(0, e);
            }
        }
        let n = pts.len();
        for i in 0..n {
            let gap = |j: usize| pts[i].p.dist(pts[j].p);
            let sp = if i > 0 { gap(i - 1) } else { 0.0 }.max(if i + 1 < n { gap(i + 1) } else { 0.0 });
            traced.push((pts[i].p, (1.5 * sp).min(step * 1.5).max(tol * 10.0)));
        }
        let Some((pts, bs)) = fit_refined(s1, s2, pts, tol) else { continue };
        out.push(SsCurve::Fitted { pts, curve: Curve::BSpline(bs), closed });
    }
    super::patch::add_time(6, t_all);
    out
}

/// The point where the intersection curve continuing from `last` (coming from
/// `before`) reaches the boundary of a non-periodic parameter domain of `s1` or
/// `s2`: Newton on (u1, v1, u2, v2) with S1 = S2 and the parameter pinned to
/// the bound. Only a bound within two steps ahead of `last` qualifies.
#[allow(clippy::too_many_arguments)]
fn extend_to_domain_edge(s1: &Surface, s2: &Surface, last: &MPt, before: &MPt, b: &Bounds, tol: f64, step: f64, pad: f64) -> Option<MPt> {
    let t = (last.p - before.p).try_normalize()?;
    let mut best: Option<(f64, MPt)> = None;
    for (si, s) in [s1, s2].into_iter().enumerate() {
        let (dom, per) = (s.domain(), s.periods());
        for dir in 0..2 {
            let ((lo, hi), p) = if dir == 0 { (dom.0, per.0) } else { (dom.1, per.1) };
            if p.is_some() || !lo.is_finite() || !hi.is_finite() {
                continue;
            }
            let k = 2 * si + dir; // index into (u1, v1, u2, v2)
            for bound in [lo, hi] {
                let mut x = last.uv;
                x[k] = bound;
                let mut ok = false;
                for _ in 0..30 {
                    let d1 = s1.derivs1(x[0], x[1]);
                    let d2 = s2.derivs1(x[2], x[3]);
                    let f = d1.p - d2.p;
                    let g = x[k] - bound;
                    if f.len() < tol * 1e-4 && g.abs() < 1e-12 {
                        ok = true;
                        break;
                    }
                    let mut sel = [0.0; 5];
                    sel[k] = 1.0;
                    sel[4] = -g;
                    let m = [
                        [d1.du.x, d1.dv.x, -d2.du.x, -d2.dv.x, -f.x],
                        [d1.du.y, d1.dv.y, -d2.du.y, -d2.dv.y, -f.y],
                        [d1.du.z, d1.dv.z, -d2.du.z, -d2.dv.z, -f.z],
                        sel,
                    ];
                    let Some(dx) = solve4(m) else { break };
                    for j in 0..4 {
                        x[j] += dx[j];
                    }
                    let (a, c) = wrap_uv(s1, x[0], x[1]);
                    let (e, g2) = wrap_uv(s2, x[2], x[3]);
                    x = [a, c, e, g2];
                    x[k] = bound;
                }
                if !ok {
                    continue;
                }
                let q = (s1.eval(x[0], x[1]) + s2.eval(x[2], x[3])) * 0.5;
                let d = q.dist(last.p);
                if d > 1e-9 && d <= 2.0 * step && (q - last.p).dot(t) > 0.0 && inside(b, q, pad) && best.as_ref().is_none_or(|(bd, _)| d < *bd) {
                    best = Some((d, MPt { p: q, uv: x }));
                }
            }
        }
    }
    best.map(|(_, m)| m)
}

/// Interpolate the traced points with a cubic B-spline, then refine: the
/// spline mid-point of every data span is corrected onto the true
/// intersection and inserted while it deviates by more than tol/100 (so
/// downstream curve-curve trimming at `tol` sees the exact crossings).
fn fit_refined(
    s1: &Surface,
    s2: &Surface,
    mut mp: Vec<MPt>,
    tol: f64,
) -> Option<(Vec<Vec3>, ck_geom::nurbs::bspline::BSplineCurve)> {
    for _round in 0..8 {
        let pts: Vec<Vec3> = mp.iter().map(|m| m.p).collect();
        let deg = 3.min(pts.len() - 1);
        let bs = interpolate(&pts, deg, Param::ChordLength).ok()?;
        let us = ck_geom::fit::params(&pts, Param::ChordLength);
        let mut next = vec![mp[0]];
        let mut refined = false;
        for i in 0..pts.len() - 1 {
            let um = 0.5 * (us[i] + us[i + 1]);
            let [pm, dp, _] = bs.derivs_arr(um, 1);
            let t = dp.normalize();
            // warm start: parameters of the nearer data point
            let w = if pm.dist(pts[i]) <= pm.dist(pts[i + 1]) { mp[i].uv } else { mp[i + 1].uv };
            if let Some((q, uv)) = correct_uv(s1, s2, pm, t, w, tol) {
                if q.dist(pm) > tol * 1e-2 && pts.len() < 20000 {
                    next.push(MPt { p: q, uv });
                    refined = true;
                }
            }
            next.push(mp[i + 1]);
        }
        if !refined {
            return Some((pts, bs));
        }
        mp = next;
    }
    let pts: Vec<Vec3> = mp.iter().map(|m| m.p).collect();
    let deg = 3.min(pts.len() - 1);
    interpolate(&pts, deg, Param::ChordLength).ok().map(|b| (pts, b))
}

fn free_form_pair(s1: &Surface, s2: &Surface) -> bool {
    let ff = |s: &Surface| match s {
        Surface::BSpline(_) | Surface::Offset { .. } | Surface::Screw { .. } => true,
        Surface::Extrusion { profile, .. } | Surface::Revolution { profile, .. } => matches!(**profile, ck_geom::curve::Curve::BSpline(_)),
        _ => false,
    };
    ff(s1) || ff(s2)
}

/// March from `seed` along `t0` until the curve closes on the seed, leaves the box or cannot go on: (points, closed, whether
/// it stopped at the step cap instead). `hops`: refuse a step whose chord leaves the tangent at either end by more than
/// [`HOP_COS`] (a hop onto another branch of the intersection).
#[allow(clippy::too_many_arguments)]
fn trace(s1: &Surface, s2: &Surface, seed: MPt, t0: Vec3, b: &Bounds, tol: f64, step: f64, pad: f64, hops: bool) -> (Vec<MPt>, bool, bool) {
    let mut pts = vec![seed];
    let mut cur = seed;
    let mut t = t0;
    let mut h = if orig_step_on() { 0.25 * step } else { step };
    let mut sin_cur = 1.0;
    let mut proofs = 0usize;
    for it in 0..5000 {
        let pred = cur.p + t * h;
        let next = correct_uv_d(s1, s2, pred, t, cur.uv, tol);
        let ok = next.and_then(|(q, uv, d1, d2)| tangent_from(s1, s2, uv, &d1, &d2).map(|(tq, sq)| (q, uv, tq, sq)));
        match ok {
            Some((q, uv, mut tq, sq)) if q.dist(cur.p) < 2.0 * h && q.dist(cur.p) > 0.1 * h => {
                if tq.dot(t) < 0.0 {
                    tq = -tq;
                }
                if tq.dot(t) < 0.966 && h > step / 64.0 {
                    h *= 0.5; // > 15° turn: refine
                    continue;
                }
                // a step along the arc leaves `cur` within half the turn of both tangents (under 8° here); a chord more
                // than 30° off one of them is a hop onto another branch that passes within the corrector's reach (the
                // two loops of a tube through a wider cylinder, some 24 mm apart, under a 14 mm step set by a long
                // face's box): the trace would wander between the loops and never close
                if hops && h > step / 64.0 {
                    let chord = (q - cur.p) / q.dist(cur.p);
                    if chord.dot(t) < HOP_COS || chord.dot(tq) < HOP_COS {
                        h *= 0.5;
                        continue;
                    }
                }
                // near a tangent contact or branch point (the normals nearly parallel) two
                // branches of the intersection pass close together and the corrector can hop
                // from one to the other: accept the step only when the interval Krawczyk test
                // proves both points on one arc; otherwise halve it (down to the minimum step,
                // where the plain step is kept, as before)
                let s_end = sq.min(sin_cur);
                let mut sm = s_end;
                let ff = free_form_pair(s1, s2);
                // a free-form pair that has used up its proofs is marched plainly
                let (tight_sin, close_sin) = if ff && proofs >= FREEFORM_PROOFS { (0.0, 0.0) } else { (TIGHT_SIN, CLOSE_SIN) };
                if certify_steps() && sm < tight_sin {
                    // a narrow neck can fall between the end points: take the sine at the chord midpoint too
                    let mid = (cur.p + q) * 0.5;
                    let (a1, b1) = refine_uv(s1, cur.uv[0], cur.uv[1], mid);
                    let (a2, b2) = refine_uv(s2, cur.uv[2], cur.uv[3], mid);
                    sm = sm.min(s1.normal(a1, b1).cross(s2.normal(a2, b2)).len());
                }
                // tangent along the curve is judged at the end points: the midpoint's projections can sit on a
                // near-tangent neck between two branches (sine ~0 there) that the step jumps across
                if certify_steps() && sm < close_sin && s_end > FLAT_SIN && h > step / 64.0 {
                    let a = MPt { p: cur.p, uv: cur.uv };
                    let b = MPt { p: q, uv };
                    proofs += 1;
                    if matches!(certify_span(s1, s2, &a, &b, t + tq), Certificate::Unresolved(Unresolved::Singular | Unresolved::NoContraction)) {
                        h *= 0.5;
                        continue;
                    }
                }
                sin_cur = sq;
                // closed loop?
                if it > 2 && pts.len() >= 3 && q.dist(seed.p) < 0.75 * h {
                    return (pts, true, false);
                }
                cur = MPt { p: q, uv };
                pts.push(cur);
                t = tq;
                if h < step {
                    h = (h * 1.5).min(step);
                }
                if !inside(b, q, pad) {
                    return (pts, false, false);
                }
            }
            _ => {
                if h > step / 64.0 {
                    h *= 0.5;
                    continue;
                }
                return (pts, false, false);
            }
        }
    }
    // the step cap
    (pts, false, true)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn debug_switches_are_per_thread() {
        set_grid_seeds(true);
        set_orig_step(true);
        // another session's thread sees its own (default) switches, and setting them there does not touch ours
        std::thread::spawn(|| {
            assert!(!grid_seeds_on() && !orig_step_on());
            set_grid_seeds(true);
            set_grid_seeds(false);
        })
        .join()
        .unwrap();
        assert!(grid_seeds_on() && orig_step_on());
        set_grid_seeds(false);
        set_orig_step(false);
    }

    use ck_geom::Frame;
    use std::f64::consts::TAU;

    /// A plane parallel to a torus's axis and 1e-5 from it (near the seam meridian) cuts two closed loops, each on the
    /// plane and on the torus to 1e-9 of the torus size everywhere along it (marched they were about 1e-6 off).
    #[test]
    fn plane_parallel_to_torus_axis_gives_two_exact_loops() {
        let tor = Surface::Torus { frame: Frame::identity(), major: 30.0, minor: 8.0 };
        for d in [1e-5, -1e-5, 0.01, 12.0] {
            let pl = Surface::Plane { frame: frame_from(Vec3::new(0.0, d, 0.0), Vec3::Y, Vec3::X) };
            let r = intersect(&pl, &tor, None, 1e-6);
            let cs = r.curves();
            assert_eq!(cs.len(), 2, "d {d}");
            for c in cs {
                let cv = c.curve();
                let (t0, t1) = cv.range();
                assert!(cv.eval(t0).dist(cv.eval(t1)) < 1e-12, "d {d}: closed");
                for k in 0..=5000 {
                    let p = cv.eval(t0 + (t1 - t0) * k as f64 / 5000.0);
                    let off_torus = ((p.x * p.x + p.y * p.y).sqrt() - 30.0).hypot(p.z) - 8.0;
                    assert!((p.y - d).abs() < 1e-12 && off_torus.abs() < 4e-8, "d {d}: {p:?} off the torus by {off_torus:e}");
                }
            }
        }
        // past the inner rim (one loop) the closed form is not used
        assert!(plane_torus_parallel(&frame_from(Vec3::new(0.0, 25.0, 0.0), Vec3::Y, Vec3::X), &Frame::identity(), 30.0, 8.0, 1e-6).is_none());
    }

    /// A wall and a blend tool's face on it that turn about their shared end line by 1.6e-12 rad (NIST CTC 02 Fillet2) are
    /// one plane over the faces' box; turned by 1e-6 rad they cross in that line as before, and so do planes 1e-12 apart.
    #[test]
    fn planes_a_hair_off_parallel_are_coincident_over_their_box() {
        let wall = Surface::Plane { frame: frame_from(Vec3::new(-88.4, 168.0, -330.0), Vec3::new(-0.9986295347545738, 0.0, 0.05233595624294383), Vec3::Y) };
        let turned = |a: f64| {
            // (turned about the line through the frame origin along the wall's x axis: the end line at y = 168)
            let Surface::Plane { frame } = &wall else { unreachable!() };
            let n = frame.z * a.cos() + frame.y * a.sin();
            Surface::Plane { frame: frame_from(frame.o, n, frame.x) }
        };
        let bd = Some(Bounds { lo: Vec3::new(-95.0, 160.0, -340.0), hi: Vec3::new(-80.0, 360.0, -325.0) });
        assert!(matches!(intersect(&wall, &turned(1.6e-12), bd, 1e-6), SsResult::Coincident));
        assert!(matches!(intersect(&wall, &turned(1e-6), bd, 1e-6), SsResult::Curves(_)));
        // (a box that is too big for the turn: the planes part by more than the tolerance in it)
        let far = Some(Bounds { lo: Vec3::new(-1e6, -1e6, -1e6), hi: Vec3::new(1e6, 1e6, 1e6) });
        assert!(matches!(intersect(&wall, &turned(5e-12), far, 1e-6), SsResult::Curves(_)));
        // (and planes 1e-10 apart are not taken as one, whatever the box)
        assert!(matches!(intersect(&wall, &turned(1e-10), bd, 1e-6), SsResult::Curves(_)));
        // no box: the exact test only
        assert!(matches!(intersect(&wall, &turned(1.6e-12), None, 1e-6), SsResult::Curves(_)));
    }

    fn bounds(c: f64) -> Bounds {
        Bounds { lo: Vec3::new(-c, -c, -c), hi: Vec3::new(c, c, c) }
    }

    fn on_both(s1: &Surface, s2: &Surface, c: &Curve, r: (f64, f64), tol: f64) -> bool {
        (0..=20).all(|i| {
            let p = c.eval(r.0 + (r.1 - r.0) * i as f64 / 20.0);
            s1.distance(p) <= tol && s2.distance(p) <= tol
        })
    }

    #[test]
    fn plane_cases() {
        let p = Surface::plane(Vec3::new(0., 0., 1.), Vec3::new(0., 0.3, 1.));
        let q = Surface::plane(Vec3::ZERO, Vec3::X);
        let r = intersect(&p, &q, None, 1e-9);
        assert_eq!(r.curves().len(), 1);
        assert!(on_both(&p, &q, r.curves()[0].curve(), (-5., 5.), 1e-12));
        assert_eq!(intersect(&q, &q, None, 1e-9), SsResult::Coincident);
        let cyl = Surface::Cylinder { frame: Frame::identity(), r: 2.0 };
        for s in [&p, &q, &Surface::plane(Vec3::new(0., 0., 3.), Vec3::Z)] {
            let r = intersect(s, &cyl, None, 1e-9);
            assert!(!r.curves().is_empty());
            for c in r.curves() {
                let rng = if matches!(c.curve(), Curve::Line { .. }) { (-5., 5.) } else { (0., TAU) };
                assert!(on_both(s, &cyl, c.curve(), rng, 1e-9), "{c:?}");
            }
        }
        // plane x=0 vs cylinder: two lines at y=±2
        assert_eq!(intersect(&q, &cyl, None, 1e-9).curves().len(), 2);
        let sph = Surface::Sphere { frame: Frame::identity(), r: 2.0 };
        let r = intersect(&p, &sph, None, 1e-9);
        assert!(on_both(&p, &sph, r.curves()[0].curve(), (0., TAU), 1e-9));
        let cone = Surface::Cone { frame: Frame::identity(), r: 2.0, semi_angle: 0.4 };
        let r = intersect(&p, &cone, None, 1e-9);
        assert!(matches!(r.curves()[0].curve(), Curve::Ellipse { .. }), "{r:?}");
        assert!(on_both(&p, &cone, r.curves()[0].curve(), (0., TAU), 1e-9));
        let tor = Surface::Torus { frame: Frame::identity(), major: 5.0, minor: 1.0 };
        let r = intersect(&Surface::plane(Vec3::new(0., 0., 0.5), Vec3::Z), &tor, None, 1e-9);
        assert_eq!(r.curves().len(), 2);
        let r = intersect(&q, &tor, None, 1e-9);
        assert_eq!(r.curves().len(), 2);
        for c in r.curves() {
            assert!(on_both(&q, &tor, c.curve(), (0., TAU), 1e-9));
        }
    }

    #[test]
    fn quadric_pairs() {
        let a = Surface::Cylinder { frame: Frame::identity(), r: 2.0 };
        let b = Surface::Cylinder { frame: Frame { o: Vec3::new(3., 0., 0.), ..Frame::identity() }, r: 2.0 };
        let r = intersect(&a, &b, None, 1e-9);
        assert_eq!(r.curves().len(), 2);
        assert!(r.curves().iter().all(|c| on_both(&a, &b, c.curve(), (-3., 3.), 1e-12)));
        assert_eq!(intersect(&a, &a, None, 1e-9), SsResult::Coincident);
        let s = Surface::Sphere { frame: Frame { o: Vec3::new(0., 0., 1.), ..Frame::identity() }, r: 3.0 };
        let r = intersect(&a, &s, None, 1e-9);
        assert_eq!(r.curves().len(), 2);
        assert!(r.curves().iter().all(|c| on_both(&a, &s, c.curve(), (0., TAU), 1e-9)));
        let k = Surface::Cone { frame: Frame::identity(), r: 1.0, semi_angle: 0.5 };
        let r = intersect(&a, &k, None, 1e-9);
        assert_eq!(r.curves().len(), 1, "{r:?}"); // ρ > 0 nappe only
        assert!(r.curves().iter().all(|c| on_both(&a, &k, c.curve(), (0., TAU), 1e-9)));
        let s2 = Surface::Sphere { frame: Frame { o: Vec3::new(2., 1., 0.), ..Frame::identity() }, r: 2.5 };
        let r = intersect(&s, &s2, None, 1e-9);
        assert!(r.curves().iter().all(|c| on_both(&s, &s2, c.curve(), (0., TAU), 1e-9)));
    }

    #[test]
    fn marching_crossed_cylinders() {
        // two perpendicular cylinders r=2 and r=1: two closed loops
        let a = Surface::Cylinder { frame: Frame::identity(), r: 2.0 };
        let fb = frame_from(Vec3::ZERO, Vec3::X, Vec3::Y);
        let b = Surface::Cylinder { frame: fb, r: 1.0 };
        let r = intersect(&a, &b, Some(bounds(4.0)), 1e-9);
        let cs = r.curves();
        assert_eq!(cs.len(), 2, "{}", cs.len());
        for c in cs {
            let SsCurve::Fitted { pts, curve, closed } = c else { panic!() };
            assert!(*closed);
            for p in pts {
                assert!(a.distance(*p) < 1e-8 && b.distance(*p) < 1e-8);
            }
            // fitted curve stays close to both
            let (t0, t1) = curve.range();
            for i in 0..50 {
                let p = curve.eval(t0 + (t1 - t0) * i as f64 / 50.0);
                assert!(a.distance(p) < 1e-3 && b.distance(p) < 1e-3);
            }
        }
    }

    /// A cylinder (r 4, along z) against the extrusion along z of a 2000-span cubic profile at y = 5 with a narrow dip to
    /// y = 3: the dip crosses the circle twice wherever it lies within |x| < 2.6. 512 even samples stepped over the dip
    /// and found no line (yet returned a result, so nothing marched). Per-span samples find both crossings every time;
    /// dense sampling of the distance is the oracle.
    #[test]
    fn cylinder_against_a_narrow_dip_in_a_long_spline_profile_finds_both_crossings() {
        use ck_geom::nurbs::bspline::BSplineCurve;
        let cf = Frame::identity();
        let r = 4.0;
        let tol = 1e-6;
        for k in 0..25 {
            let x0 = -2.4 + 4.8 * k as f64 / 24.0 + 0.0123;
            let n = 2000;
            let ctrl: Vec<Vec3> = (0..n)
                .map(|i| {
                    let x = -50.0 + 100.0 * i as f64 / (n - 1) as f64;
                    let y = if (x - x0).abs() < 0.06 { 3.0 } else { 5.0 };
                    Vec3::new(x, y, 0.0)
                })
                .collect();
            let profile = Curve::BSpline(BSplineCurve::clamped(3, ctrl).unwrap());
            // oracle: sign changes of the distance to the axis less r over 400k samples
            let g = |t: f64| {
                let q = profile.eval(t);
                (q.x * q.x + q.y * q.y).sqrt() - r
            };
            let m = 400_000;
            let mut want = vec![];
            let mut prev = g(0.0);
            for i in 1..=m {
                let t = i as f64 / m as f64;
                let gi = g(t);
                if prev * gi < 0.0 {
                    // refined by bisection: the dip is steep, a sample is up to a few 1e-3 off the crossing
                    let (mut a, mut c) = (t - 1.0 / m as f64, t);
                    for _ in 0..60 {
                        let mid = 0.5 * (a + c);
                        if (g(mid) > 0.0) == (prev > 0.0) {
                            a = mid;
                        } else {
                            c = mid;
                        }
                    }
                    want.push(profile.eval(0.5 * (a + c)));
                }
                prev = gi;
            }
            assert_eq!(want.len(), 2, "dip at {x0}: the oracle sees {} crossings", want.len());
            let res = cylinder_extrusion_parallel(&cf, r, &profile, Vec3::Z, tol).expect("handled in closed form");
            let lines: Vec<Vec3> = res
                .curves()
                .iter()
                .map(|c| match c.curve() {
                    Curve::Line { o, .. } => *o,
                    other => panic!("{other:?}"),
                })
                .collect();
            assert_eq!(lines.len(), 2, "dip at {x0}: {lines:?} (want {want:?})");
            for w in &want {
                assert!(lines.iter().any(|l| Vec3::new(l.x - w.x, l.y - w.y, 0.0).len() < 1e-6), "dip at {x0}: {lines:?} (want {want:?})");
            }
            for l in &lines {
                assert!(((l.x * l.x + l.y * l.y).sqrt() - r).abs() < 1e-9, "a line off the cylinder: {l:?}");
            }
        }
    }

    /// A profile that runs along the circle over a stretch (a fan of rulings on the cylinder, not isolated lines) is left
    /// to the marcher.
    #[test]
    fn cylinder_against_a_profile_lying_on_it_marches() {
        let cf = Frame::identity();
        let arc = Curve::Circle { frame: Frame::identity(), r: 4.0 + 1e-7 };
        assert!(cylinder_extrusion_parallel(&cf, 4.0, &arc, Vec3::Z, 1e-6).is_none());
    }

    /// The sample grid of [`plane_spline_extrusion_parallel`] (8 per knot span, 512 at least).
    fn spline_samples(bs: &ck_geom::nurbs::bspline::BSplineCurve<Vec3>) -> Vec<f64> {
        let (t0, t1) = bs.domain();
        let mut ks: Vec<f64> = ck_geom::nurbs::basis::distinct_knots(&bs.knots).into_iter().filter(|&k| k > t0 && k < t1).collect();
        ks.insert(0, t0);
        ks.push(t1);
        let per = (512 / (ks.len() - 1)).max(8);
        let mut ts: Vec<f64> = ks.windows(2).flat_map(|w| (0..per).map(move |j| w[0] + (w[1] - w[0]) * j as f64 / per as f64)).collect();
        ts.push(t1);
        ts
    }

    /// A spline wall (the points of a blade's curved edge, extruded along z) and a plane along the rulings through one of
    /// the samples of the profile, where the profile crosses the plane and comes back over it (an overshoot 0.14 high,
    /// as an interpolating spline makes past a point it passes through): both crossings are lines, each on both surfaces,
    /// and there are as many as a dense independent sampling finds. Before, a sample on the plane was taken as a touch
    /// and the pair was marched, which lost one of the two lines. A plane at the overshoot's top (a touch) still marches.
    #[test]
    fn plane_through_a_sample_of_a_spline_wall_finds_both_lines() {
        let pts = [(17.72, 5.0), (15.0, 40.0), (10.0, 65.0), (7.5, 80.0), (-2.0, 60.0), (-10.0, 30.0), (-17.0, 0.0), (-19.955, -65.0)];
        let pts: Vec<Vec3> = pts.iter().map(|&(x, y)| Vec3::new(x, y, 0.0)).collect();
        let bs = interpolate(&pts, 3, Param::ChordLength).unwrap();
        let ts = spline_samples(&bs);
        let profile = Curve::BSpline(bs.clone());
        let wall = Surface::Extrusion { profile: Box::new(profile.clone()), dir: Vec3::Z };
        let tol = 1e-6;
        // the top of the overshoot, from a dense scan
        let (mut tmax, mut ymax) = (0.0, f64::NEG_INFINITY);
        let (a, b) = bs.domain();
        for i in 0..=200_000 {
            let t = a + (b - a) * i as f64 / 200_000.0;
            let y = bs.eval(t).y;
            if y > ymax {
                (tmax, ymax) = (t, y);
            }
        }
        // planes through the samples on either side of the top, at least 0.02 below it
        let mut tried = 0;
        for &t in ts.iter().filter(|&&t| (t - tmax).abs() > 1e-9) {
            let y = bs.eval(t).y;
            if y < ymax - 0.15 || y > ymax - 0.02 {
                continue;
            }
            tried += 1;
            let plane = Frame { o: Vec3::new(0.0, y, 0.0), x: Vec3::Z, y: Vec3::X, z: Vec3::Y };
            let res = plane_spline_extrusion_parallel(&plane, &profile, Vec3::Z, tol).unwrap_or_else(|| panic!("plane y = {y}: left to the march"));
            // the oracle: sign changes of the distance on a dense grid
            let n = 100_000;
            let mut want = 0;
            for i in 0..n {
                let (p, q) = (bs.eval(a + (b - a) * i as f64 / n as f64).y - y, bs.eval(a + (b - a) * (i + 1) as f64 / n as f64).y - y);
                if (p > 0.0) != (q > 0.0) && p != 0.0 {
                    want += 1;
                }
            }
            assert_eq!(want, 2, "plane y = {y}");
            let cs = res.curves();
            assert_eq!(cs.len(), 2, "plane y = {y}: {res:?}");
            let ps = Surface::Plane { frame: plane };
            for c in cs {
                assert!(matches!(c.curve(), Curve::Line { .. }));
                assert!(on_both(&ps, &wall, c.curve(), (-5.0, 5.0), 1e-9), "{c:?}");
            }
        }
        assert!(tried >= 2, "only {tried} samples in the band");
        // the top itself: a touch, left to the march
        let plane = Frame { o: Vec3::new(0.0, ymax, 0.0), x: Vec3::Z, y: Vec3::X, z: Vec3::Y };
        assert!(plane_spline_extrusion_parallel(&plane, &profile, Vec3::Z, tol).is_none());
        // an end of the open profile on the plane: left to the march
        let plane = Frame { o: Vec3::new(0.0, 5.0, 0.0), x: Vec3::Z, y: Vec3::X, z: Vec3::Y };
        assert!(plane_spline_extrusion_parallel(&plane, &profile, Vec3::Z, tol).is_none());
    }

    /// One cubic Bezier span: x = -1 + 2t, y = f(x) (exact for a cubic f).
    fn cubic_profile(f: impl Fn(f64) -> f64) -> ck_geom::nurbs::bspline::BSplineCurve<Vec3> {
        let p = |t: f64| Vec3::new(-1.0 + 2.0 * t, f(-1.0 + 2.0 * t), 0.0);
        let (p0, p1, p2, p3) = (p(0.0), p(1.0 / 3.0), p(2.0 / 3.0), p(1.0));
        let b1 = (p0 * -5.0 + p1 * 18.0 + p2 * -9.0 + p3 * 2.0) * (1.0 / 6.0);
        let b2 = (p0 * 2.0 + p1 * -9.0 + p2 * 18.0 + p3 * -5.0) * (1.0 / 6.0);
        ck_geom::nurbs::bspline::BSplineCurve { degree: 3, knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], ctrl: vec![p0, b1, b2, p3], weights: None }
    }

    /// Crossings of y = f(x) with y = h over x in [-1, 1], from a dense scan (very dense near 0, where the features are).
    fn cubic_crossings(f: &dyn Fn(f64) -> f64, h: f64) -> usize {
        let mut xs: Vec<f64> = (0..=20_000).map(|i| -1.0 + 2.0 * i as f64 / 20_000.0).collect();
        xs.extend((0..=1_000_000).map(|i| -0.02 + 0.04 * i as f64 / 1_000_000.0));
        xs.sort_by(f64::total_cmp);
        let mut last: Option<bool> = None;
        let mut c = 0;
        for x in xs {
            let v = f(x) - h;
            if v == 0.0 {
                continue;
            }
            if last.is_some_and(|l| l != (v > 0.0)) {
                c += 1;
            }
            last = Some(v > 0.0);
        }
        c
    }

    fn plane_y(h: f64) -> Frame {
        Frame { o: Vec3::new(0.0, h, 0.0), x: Vec3::Z, y: Vec3::X, z: Vec3::Y }
    }

    /// Three crossings within 3e-3 of each other, inside one sample interval of the profile (a wiggle of a fitted edge
    /// about the plane): the closed form must not report one line. Before the roots were certified it gave one line where
    /// the profile runs 1.9e-5 (19 tol) and, at the larger scale, 2e-3 past the plane between the crossings.
    #[test]
    fn three_crossings_in_one_sample_interval_are_not_one_line() {
        for (f, h) in [
            (Box::new(|x: f64| 1e4 * (x - 0.002) * x * (x - 0.003)) as Box<dyn Fn(f64) -> f64>, 2e-6),
            (Box::new(|x: f64| 1e6 * x * (x - 2e-3) * (x - 3e-3)) as Box<dyn Fn(f64) -> f64>, 0.0),
        ] {
            let bs = cubic_profile(&f);
            let want = cubic_crossings(&*f, h);
            assert_eq!(want, 3);
            if let Some(r) = plane_spline_extrusion_parallel(&plane_y(h), &Curve::BSpline(bs), Vec3::Z, 1e-6) {
                assert_eq!(r.curves().len(), want, "{r:?}");
            }
        }
    }

    /// A sweep of cubic spans y = K (x - c - a)(x - c + a)(x - c - l) against planes y = h (through a sample of the
    /// profile, on a root, and a hair off it): whenever the closed form answers, it has every crossing the dense scan
    /// finds, each line on the plane. (It may leave a case to the march.)
    #[test]
    fn plane_by_spline_wall_never_returns_too_few_lines() {
        let tol = 1e-6;
        let (mut answered, mut cases) = (0, 0);
        for k in [1e2, 1e3, 1e4, 1e5, 1e6] {
            for a in [1e-4, 3e-4, 1e-3, 1.5e-3] {
                for l in [1e-4, 5e-4, 2e-3, 3e-3] {
                    for c in [0.0, 7e-4, 1e-3] {
                        let f = move |x: f64| k * (x - c - a) * (x - c + a) * (x - c - l);
                        let bs = cubic_profile(f);
                        let ts = spline_samples(&bs);
                        // the sample nearest the features, and planes through it, on the middle root, a hair off
                        let ts_near = ts.iter().cloned().min_by(|p, q| (bs.eval(*p).x - c).abs().total_cmp(&(bs.eval(*q).x - c).abs())).unwrap();
                        for h in [bs.eval(ts_near).y, 0.0, 2e-6, -3e-6] {
                            cases += 1;
                            let want = cubic_crossings(&f, h);
                            let Some(r) = plane_spline_extrusion_parallel(&plane_y(h), &Curve::BSpline(bs.clone()), Vec3::Z, tol) else { continue };
                            answered += 1;
                            let cs = r.curves();
                            assert!(cs.len() >= want, "K {k} a {a} l {l} c {c} h {h}: {} lines, {want} crossings", cs.len());
                            for cv in cs {
                                let Curve::Line { o, .. } = cv.curve() else { panic!("{cv:?}") };
                                assert!((o.y - h).abs() <= tol, "a line off the plane: {o:?}");
                            }
                        }
                    }
                }
            }
        }
        assert!(answered > cases / 4, "the closed form answered only {answered} of {cases}");
    }
}
