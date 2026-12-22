//! `sweep` (ck-ops/src/sweep.rs): sweep a planar profile along a path.
//!
//! Codes (kernel.strings): sweepPathInvalid, sweepProfileNotNormal,
//! sweepFailed (guide codes live in guide.rs).
//!
//! Reconstructed from oracle probes plus the packet reading of f2892 / f626:
//! * the original reduces the path to a RIGID MOTION when it can (all lines
//!   along one direction -> translation; arcs of one circle / a helix ->
//!   rotation about an axis, with a rise along the axis for a helix) and
//!   builds the solid with ck-topo's sweep core (`build_sweep`): the same
//!   face / edge numbering as extrude / revolve (`C0` = the cap at the
//!   profile, `C1` = the moved copy; `S.<tag>` per profile entity; rails
//!   first, then the C0/C1 edges per segment);
//! * the path direction is irrelevant: the end of the path nearest to the
//!   profile starts the sweep (probe: a path drawn away from the profile
//!   gives the mirror image of a path drawn towards it); the path may start
//!   anywhere (the profile is moved by the motion, not placed on the path);
//! * `sweepProfileNotNormal`: the path tangent at the start must be
//!   perpendicular to the profile plane, `| |t·n| - 1 | <= 5e-5` (checked for
//!   lines and arcs; for a helix the screw motion keeps the section fixed in
//!   the helix's Frenet frame, and two sections are accepted: one in an
//!   axial plane (normal to the rotational part of the tangent; every axial
//!   cut of the body is the profile, volume = area * 2 pi R_centroid * turns,
//!   the thread-like section) and one square to the full tangent (every cut
//!   square to the helix is the profile, volume = area * helix length: a
//!   round wire or tube; `coil` and `pipe` build this one). A helix sweep is
//!   refused when the section reaches the axis, folds, or is taller along the
//!   screw-invariant height than the pitch (turns overlap), and every screw
//!   body's volume is checked against the screw form of Pappus
//!   (`screw_volume`), else `sweepFailed`);
//! * a translation / rotation whose axis lies in the profile plane is
//!   delegated to ck-topo extrude / revolve (oracle pinned); a screw motion
//!   (helix) is built here: side faces are B-spline surfaces
//!   `S(φ, t) = M(φ) c(t)` (interpolated, `PER_REV` rows per revolution)
//!   except lines parallel to the axis, which are cylinders; rails are the
//!   B-spline vertex orbits, taken from the same interpolation so that the
//!   edges lie exactly on both faces.
//! * GUESS: general (non rigid) paths are not reconstructed -> sweepFailed.

use crate::boolean::{boolean, Op};
use crate::helix::Helix;
use crate::spline_path::SplinePath;
use std::sync::Arc;
use ck_core::xform::Xform;
use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::fit::{averaged_knots, interpolate_with};
use ck_geom::nurbs::bspline::BSplineCurve;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::Body;
use ck_topo::make::revolve::{revolve, rot_curve, rot_frame, rotation};
use ck_topo::make::{
    build_sweep_with, curve2_to_3d, extrude, sense_of, Caps, ExtrudeOpts, LoopGeom, Profile, ProfileLoop, ProfileRegion, ProfileSeg, SegGeom, SideGeom,
    VertGeom,
};

pub const PATH_INVALID: &str = "sweepPathInvalid";

/// What a sweep path may be (the `supported` text of every path message).
pub const PATH_SUPPORTED: &str = "a single spline; one helix; or a connected chain of lines and arcs, each joint tangent or a corner between two lines (turn under 166 deg)";

/// Name of a path piece for messages.
pub fn kind_name(s: &PathSeg) -> &'static str {
    match s {
        PathSeg::Line { .. } => "line",
        PathSeg::Arc { .. } => "arc",
        PathSeg::Helix { .. } => "helix",
        PathSeg::Spline { .. } => "spline",
    }
}

/// A path refusal as a coded string the feature layer turns into params:
/// `<code>;pathWhy=<what is wrong>;hint=<what to change>[;joint=<i>][;at=x|y|z][;kinds=a|b|..]`.
/// Values must not hold `;`. `joint` is the index of the first bad joint (between piece `i` and `i + 1`, from 0)
/// or of the offending piece; `at` is where the break is; `kinds` are the piece types in path order.
pub fn path_problem(code: &str, why: &str, hint: &str, joint: Option<usize>, at: Option<Vec3>, kinds: &[&str]) -> String {
    let mut o = format!("{code};pathWhy={};hint={}", why.replace(';', ","), hint.replace(';', ","));
    if let Some(j) = joint {
        o += &format!(";joint={j}");
    }
    if let Some(p) = at {
        o += &format!(";at={}|{}|{}", p.x, p.y, p.z);
    }
    if !kinds.is_empty() {
        o += &format!(";kinds={}", kinds.join("|"));
    }
    o
}

fn path_kinds(path: &[PathSeg]) -> Vec<&'static str> {
    path.iter().map(kind_name).collect()
}

/// Gap up to which two path pieces count as joined (mm) unless the caller vouches for a looser one
/// (`sweep_joined`: pieces of a `compositeCurve` that was built with a larger `gapTolerance`).
pub const JOIN_TOL: f64 = 1e-6;
pub const PROFILE_NOT_NORMAL: &str = "sweepProfileNotNormal";
pub const FAILED: &str = "sweepFailed";

/// `| |t·n| - 1 |` above this: the profile is not normal to the path.
const NORMAL_TOL: f64 = 5e-5;
/// Rows per revolution of the interpolated screw surfaces / rails.
const PER_REV: f64 = 48.0;
/// A spline path accepts a profile plane within 15 degrees of its normal.
const SPLINE_NORMAL_COS: f64 = 0.9659258262890683;
const TOL: f64 = 1e-9;
/// Sideways drift (mm) of a straight piece's far end below which the piece is swept along the section normal exactly.
const SNAP_DRIFT: f64 = 1e-7;
/// Degree of the rotation-direction interpolation.
const DEG_U: usize = 5;

/// One piece of a sweep path (world coordinates).
#[derive(Debug, Clone)]
pub enum PathSeg {
    Line { a: Vec3, b: Vec3 },
    /// Circle arc `p(θ) = frame.o + r (x cos θ + y sin θ)`, θ from `a0` to
    /// `a1` (`a1 < a0`: clockwise about `frame.z`).
    Arc { frame: Frame, r: f64, a0: f64, a1: f64 },
    /// A helix feature; `rev` walks it from its end to its start.
    Helix { h: Helix, rev: bool },
    /// A natural cubic spline through points (a `sketch3d` spline entity);
    /// `rev` walks it from its end to its start.
    Spline { sp: Arc<SplinePath>, rev: bool },
}

impl PathSeg {
    pub fn start(&self) -> Vec3 {
        match self {
            PathSeg::Line { a, .. } => *a,
            PathSeg::Arc { frame, r, a0, .. } => arc_pt(frame, *r, *a0),
            PathSeg::Helix { h, rev } => h.eval(if *rev { h.angle } else { 0.0 }),
            PathSeg::Spline { sp, rev } => sp.eval(if *rev { sp.length() } else { 0.0 }),
        }
    }
    pub fn end(&self) -> Vec3 {
        self.reversed().start()
    }
    pub fn reversed(&self) -> PathSeg {
        match self {
            PathSeg::Line { a, b } => PathSeg::Line { a: *b, b: *a },
            PathSeg::Arc { frame, r, a0, a1 } => PathSeg::Arc { frame: *frame, r: *r, a0: *a1, a1: *a0 },
            PathSeg::Helix { h, rev } => PathSeg::Helix { h: *h, rev: !rev },
            PathSeg::Spline { sp, rev } => PathSeg::Spline { sp: sp.clone(), rev: !rev },
        }
    }
    /// Unit direction of travel at the start (a helix: its rotational part,
    /// see the module header).
    pub fn start_dir(&self) -> Option<Vec3> {
        match self {
            PathSeg::Line { a, b } => (*b - *a).try_normalize(),
            PathSeg::Arc { frame, a0, a1, .. } => {
                let s = if a1 >= a0 { 1.0 } else { -1.0 };
                Some((frame.y * a0.cos() - frame.x * a0.sin()) * s)
            }
            PathSeg::Helix { h, rev } => {
                let t = if *rev { h.angle } else { 0.0 };
                let d = h.x * (-t.sin()) + h.y * t.cos();
                Some(if *rev { -d } else { d })
            }
            PathSeg::Spline { sp, rev } => {
                let (u, sg) = if *rev { (sp.length(), -1.0) } else { (0.0, 1.0) };
                sp.d1(u).try_normalize().map(|d| d * sg)
            }
        }
    }
    /// Unit tangent of the path at its start, the rise of a helix included ([`PathSeg::start_dir`] gives a helix's
    /// rotational part only). A section square to the path (a round wire, a pipe) is built normal to this.
    pub fn start_tangent(&self) -> Option<Vec3> {
        match self {
            PathSeg::Helix { h, rev } => {
                let t = if *rev { h.angle } else { 0.0 };
                let d = (h.x * (-t.sin()) + h.y * t.cos()) * h.r + h.a * h.k;
                d.try_normalize().map(|d| if *rev { -d } else { d })
            }
            _ => self.start_dir(),
        }
    }
}

fn arc_pt(f: &Frame, r: f64, t: f64) -> Vec3 {
    f.o + (f.x * t.cos() + f.y * t.sin()) * r
}

/// A rigid motion of space: translation, or rotation by `angle` about the
/// axis (`o`, unit `a`) with a rise `rise` along `a` (a screw).
#[derive(Debug, Clone, Copy)]
pub enum Motion {
    Translate(Vec3),
    Screw { o: Vec3, a: Vec3, angle: f64, rise: f64 },
}

impl Motion {
    fn inverse(self) -> Motion {
        match self {
            Motion::Translate(v) => Motion::Translate(-v),
            Motion::Screw { o, a, angle, rise } => Motion::Screw { o, a, angle: -angle, rise: -rise },
        }
    }
}

/// The rigid motion of a (oriented) path, None when the path is not one.
pub fn path_motion(path: &[PathSeg]) -> Option<Motion> {
    let first = path.first()?;
    match first {
        PathSeg::Line { .. } => {
            let d0 = first.start_dir()?;
            let mut v = Vec3::ZERO;
            for s in path {
                let PathSeg::Line { a, b } = s else { return None };
                let d = (*b - *a).try_normalize()?;
                if d.dot(d0) < 0.999999999 {
                    return None;
                }
                v = v + (*b - *a);
            }
            Some(Motion::Translate(v))
        }
        PathSeg::Arc { frame, r, .. } => {
            // consecutive arcs of one circle, all in the same sense
            let mut total = 0.0;
            let sense = |a0: f64, a1: f64| if a1 >= a0 { 1.0 } else { -1.0 };
            let s0 = if let PathSeg::Arc { a0, a1, .. } = first { sense(*a0, *a1) } else { 1.0 };
            for s in path {
                let PathSeg::Arc { frame: f, r: rr, a0, a1 } = s else { return None };
                if (f.o - frame.o).len() > 1e-7 || f.z.dot(frame.z) < 0.999999999 || (rr - r).abs() > 1e-7 {
                    return None;
                }
                if sense(*a0, *a1) != s0 {
                    return None;
                }
                total += a1 - a0;
            }
            Some(Motion::Screw { o: frame.o, a: frame.z, angle: total, rise: 0.0 })
        }
        PathSeg::Helix { h, rev } => {
            if path.len() != 1 {
                return None;
            }
            // p(θ) rotates by σθ about `a` (σ = +1 when y = a × x) and rises k θ
            let sigma = if h.a.cross(h.x).dot(h.y) >= 0.0 { 1.0 } else { -1.0 };
            let m = Motion::Screw { o: h.o, a: h.a, angle: sigma * h.angle, rise: h.k * h.angle };
            Some(if *rev { m.inverse() } else { m })
        }
        // a spline is not one rigid motion: `sweep` carries the section along it by frames
        PathSeg::Spline { .. } => None,
    }
}

/// Sweep `profile` along `path` (a chain of connected pieces).
/// `twist`: total rotation (radians) of the profile about the path while it
/// travels (oracle probe: a straight path becomes a screw about the path
/// line, rotating by +twist about the travel direction).
pub fn sweep(feature: &str, profile: &Profile, path: &[PathSeg], twist: f64) -> Result<Body, String> {
    sweep_joined(feature, profile, path, twist, JOIN_TOL)
}

/// [`sweep`] with pieces accepted as joined when their ends are within `join_tol` (the section is carried from
/// piece to piece, so a gap that small leaves no trace in the body).
pub fn sweep_joined(feature: &str, profile: &Profile, path: &[PathSeg], twist: f64, join_tol: f64) -> Result<Body, String> {
    profile.validate()?;
    if path.is_empty() {
        return Err(path_problem(PATH_INVALID, "the path has no pieces", "give a path with at least one line, arc or spline", None, None, &[]));
    }
    // the end of the path nearest to the profile starts the sweep
    let q = profile_ref_point(profile);
    let ps = path[0].start();
    let pe = path[path.len() - 1].end();
    let oriented: Vec<PathSeg> = if pe.dist(q) < ps.dist(q) - 1e-9 {
        path.iter().rev().map(|s| s.reversed()).collect()
    } else {
        path.to_vec()
    };
    let t0 = oriented[0].start_dir().ok_or_else(|| {
        path_problem(PATH_INVALID, "the first piece of the path has no direction (zero length)", "remove the zero-length piece or move its end points apart", Some(0), Some(oriented[0].start()), &path_kinds(&oriented))
    })?;
    let n = profile.frame.z;
    if let [PathSeg::Spline { sp, rev }] = &oriented[..] {
        // (like a helix, a spline carries a profile that is only roughly normal to it)
        if t0.dot(n).abs() < SPLINE_NORMAL_COS {
            return Err(PROFILE_NOT_NORMAL.into());
        }
        if twist != 0.0 {
            return Err("notImplemented;what=twisted sweep along a spline path".to_string());
        }
        return sweep_spline(feature, profile, sp, *rev);
    }
    let normal_to = |t: Vec3| (t.dot(n).abs() - 1.0).abs() <= NORMAL_TOL;
    let one_helix = matches!(&oriented[..], [PathSeg::Helix { .. }]);
    // a helix carries the section by its screw motion, which keeps the section fixed in the helix's own (Frenet) frame:
    // a section in an axial plane (a thread-like section: the body's cut by any axial plane is the profile) or a section
    // square to the helix at its start (a round wire / tube: every cut square to the helix is the profile) both stay so
    if !normal_to(t0) && !(one_helix && oriented[0].start_tangent().is_some_and(normal_to)) {
        if one_helix {
            return Err(path_problem(
                PROFILE_NOT_NORMAL,
                "along a helix the profile must lie in a plane through the helix axis, or be square to the helix at its start",
                "draw the profile on a plane through the axis (the cut the body shows in any axial plane), or on a plane square to the helix tangent (a round wire or tube)",
                None,
                Some(oriented[0].start()),
                &path_kinds(&oriented),
            ));
        }
        return Err(PROFILE_NOT_NORMAL.into());
    }
    // oracle: a path of several pieces is swept piece by piece and the
    // pieces united with mitre joints (strings 'mitre', 'half-space block',
    // 'the pieces did not unite'; f2329 / f2894 / f2331)
    let Some(motion) = path_motion(&oriented) else {
        return sweep_pieces(feature, profile, &oriented, twist, join_tol);
    };
    if twist != 0.0 {
        let Motion::Translate(v) = motion else {
            return Err("notImplemented;what=twisted sweep along a curved path".to_string());
        };
        let len = v.len();
        if len < TOL {
            return Err(PATH_INVALID.into());
        }
        return sweep_motion(feature, profile, Motion::Screw { o: oriented[0].start(), a: v * (1.0 / len), angle: twist, rise: len });
    }
    if one_helix {
        if let Motion::Screw { o, a, angle, rise } = motion {
            let (a, angle, rise) = if angle < 0.0 { (-a, -angle, -rise) } else { (a, angle, rise) };
            if let Some(why) = helix_section_problem(profile, o, a, angle, rise) {
                return Err(path_problem(PATH_INVALID, &why.0, &why.1, Some(0), Some(oriented[0].start()), &path_kinds(&oriented)));
            }
        }
    }
    sweep_motion(feature, profile, motion)
}

/// Where a section swept by a screw (axis `o`, unit `a`, `angle` > 0, `rise`) sits in the screw's own coordinates:
/// for each boundary sample, the radius from the axis, the angle `psi` about it (one continuous branch over the
/// section) and the screw-invariant height `zeta = z - k psi` (k = rise / angle: two points lie on one orbit only when
/// their radius and zeta agree up to a whole pitch). Returns (min radius, zeta range, psi range, winding about the
/// axis in turns, min and max of the motion's velocity across the section plane).
pub struct ScrewSection {
    pub rho_min: f64,
    pub zeta_range: f64,
    pub psi_range: f64,
    pub winding: f64,
    pub flux_min: f64,
    pub flux_max: f64,
}

pub fn screw_section(profile: &Profile, o: Vec3, a: Vec3, angle: f64, rise: f64) -> ScrewSection {
    let fr = profile.frame;
    let a = a.normalize();
    let e1 = {
        let r = if a.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
        (r - a * r.dot(a)).normalize()
    };
    let e2 = a.cross(e1);
    let k = rise / angle;
    let wrap = |d: f64| d - std::f64::consts::TAU * (d / std::f64::consts::TAU).round();
    // the branch of psi: the one through the section's reference point
    let q = profile_ref_point(profile) - o;
    let psi_ref = (q.dot(e2)).atan2(q.dot(e1));
    let (mut rho_min, mut zlo, mut zhi, mut plo, mut phi_hi) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
    let (mut fmin, mut fmax, mut winding) = (f64::INFINITY, f64::NEG_INFINITY, 0.0f64);
    for reg in &profile.regions {
        for l in reg.loops() {
            let mut prev: Option<f64> = None;
            let mut first: Option<f64> = None;
            for s in &l.segs {
                let (ta, tb) = (s.t_start(), s.t_end());
                let n = 96;
                for i in 0..n {
                    let uv = s.curve.eval(ta + (tb - ta) * i as f64 / n as f64);
                    let p = fr.o + fr.x * uv.x + fr.y * uv.y;
                    let r = p - o;
                    let z = r.dot(a);
                    let h = r - a * z;
                    rho_min = rho_min.min(h.len());
                    let raw = h.dot(e2).atan2(h.dot(e1));
                    let psi = psi_ref + wrap(raw - psi_ref);
                    if let Some(pp) = prev {
                        winding += wrap(raw - pp);
                    }
                    first.get_or_insert(raw);
                    prev = Some(raw);
                    let zeta = z - k * psi;
                    zlo = zlo.min(zeta);
                    zhi = zhi.max(zeta);
                    plo = plo.min(psi);
                    phi_hi = phi_hi.max(psi);
                    let f = (a.cross(r) + a * k).dot(fr.z);
                    fmin = fmin.min(f);
                    fmax = fmax.max(f);
                }
            }
            if let (Some(pp), Some(f0)) = (prev, first) {
                winding += wrap(f0 - pp);
            }
        }
    }
    ScrewSection { rho_min, zeta_range: zhi - zlo, psi_range: phi_hi - plo, winding: winding / std::f64::consts::TAU, flux_min: fmin, flux_max: fmax }
}

/// A section that a helix sweep cannot carry without the body running into itself: (why, hint), None when it sweeps
/// cleanly. The checks are sufficient conditions read off the section alone, independent of the built faces: the
/// section must not reach or surround the axis, the screw must cross its plane the same way everywhere on it (else the
/// body folds back through itself), and when the sweep makes a full turn the section's extent along the screw-invariant
/// height must stay under the pitch (else neighbouring turns overlap).
pub fn helix_section_problem(profile: &Profile, o: Vec3, a: Vec3, angle: f64, rise: f64) -> Option<(String, String)> {
    if angle.abs() < TOL || rise.abs() < TOL {
        return None;
    }
    let s = screw_section(profile, o, a, angle, rise);
    let ext = profile_extent(profile).max(1.0);
    if s.winding.abs() > 0.5 || s.rho_min < 1e-7 * ext {
        return Some((
            "the profile reaches or surrounds the helix axis, so the swept body would pass through itself on the axis".into(),
            "move the profile off the axis or use a helix of larger radius".into(),
        ));
    }
    if s.flux_min * s.flux_max <= 0.0 {
        return Some((
            "the helix runs along the profile's plane somewhere on the profile (the profile reaches past the helix axis side of its plane), so the swept body would fold through itself".into(),
            "draw the profile in a plane through the axis or square to the helix, closer to the helix than to the axis".into(),
        ));
    }
    let pitch = (rise / angle).abs() * std::f64::consts::TAU;
    if s.zeta_range >= pitch * (1.0 - 1e-9) && angle >= std::f64::consts::TAU - s.psi_range - 1e-9 {
        return Some((
            format!("the turns of the swept body would overlap: measured along the helix the profile is {:.4} mm high on the axis, the pitch is {pitch:.4} mm", s.zeta_range),
            "use a larger pitch or a smaller profile".into(),
        ));
    }
    None
}

/// Volume of the solid a screw (axis `o`, unit `a`, `angle`, `rise`) sweeps from `profile`, by the screw form of Pappus'
/// theorem: the rate the moving section sweeps volume is the flux of the motion's velocity through it, constant along the
/// motion; the velocity across the section plane is affine on it, so the flux is its value at the section's centroid
/// times the area. Exact for a section the screw crosses one way everywhere ([`helix_section_problem`] checks that).
pub fn screw_volume(profile: &Profile, o: Vec3, a: Vec3, angle: f64, rise: f64) -> f64 {
    let fr = profile.frame;
    let a = a.normalize();
    let (ar, mx, my) = section_moments(profile);
    let k = rise / angle;
    let n = fr.z;
    let flux = ar * ((a.cross(fr.o - o)).dot(n) + k * a.dot(n)) + mx * a.cross(fr.x).dot(n) + my * a.cross(fr.y).dot(n);
    (angle * flux).abs()
}

/// Area and first moments (`int x dA`, `int y dA`, frame coordinates) of a profile's section: outer loops count
/// positive, holes negative, whatever their travel direction.
fn section_moments(profile: &Profile) -> (f64, f64, f64) {
    let (mut ar, mut mx, mut my) = (0.0, 0.0, 0.0);
    for reg in &profile.regions {
        for (i, l) in reg.loops().enumerate() {
            let (la, lx, ly) = loop_moments(l);
            let sg = if i == 0 { la.signum() } else { -la.signum() };
            ar += sg * la;
            mx += sg * lx;
            my += sg * ly;
        }
    }
    (ar, mx, my)
}

/// Signed area and first moments (`int x dA`, `int y dA`) of a closed loop, by Green's theorem on the exact curves.
fn loop_moments(l: &ProfileLoop) -> (f64, f64, f64) {
    let (mut a, mut mx, mut my) = (0.0, 0.0, 0.0);
    for s in &l.segs {
        let (ta, tb) = (s.t_start(), s.t_end());
        let n = 32;
        for k in 0..n {
            let (p, q) = (ta + (tb - ta) * k as f64 / n as f64, ta + (tb - ta) * (k + 1) as f64 / n as f64);
            let (m, h) = ((p + q) * 0.5, (q - p) * 0.5);
            for &(x, w) in ck_topo::mass::GL.iter() {
                let d = s.curve.derivs(m + h * x, 1);
                let (pt, dp) = (d[0], d[1]);
                a += 0.5 * w * h * pt.cross(dp);
                mx += w * h * 0.5 * pt.x * pt.x * dp.y;
                my -= w * h * 0.5 * pt.y * pt.y * dp.x;
            }
        }
    }
    (a, mx, my)
}

/// Extrude `profile` along its normal over `[o.s0, o.s1]` while rotating it
/// by `twist` radians (total, about the axis through `centre`, a point of the
/// sketch plane in sketch coordinates, parallel to the normal). The rotation
/// is zero at the sketch plane (s = 0), so a flipped / mid extrude twists on
/// either side of it. Side faces are screw (helicoidal) surfaces: exact
/// cylinders for circles about the axis, interpolated B-splines otherwise.
/// Names follow the plain extrude (`F.S.<tag>`, caps `F.C0` / `F.C1`; a closed
/// off-axis loop is split into `~1` / `~2` halves like the general sweeps).
pub fn twist_extrude(feature: &str, profile: &Profile, o: ExtrudeOpts, twist: f64, centre: Vec2) -> Result<Body, String> {
    profile.validate()?;
    let fr = profile.frame;
    let (s0, s1) = (o.s0.min(o.s1), o.s0.max(o.s1));
    let depth = s1 - s0;
    if depth < TOL {
        return Err("zeroDepth".into());
    }
    if o.dir.map_or(false, |d| d.cross(fr.z).len() > 1e-9) {
        return Err("twistUnsupported".into());
    }
    if o.draft != 0.0 {
        return Err("draftUnsupported".into());
    }
    if twist.abs() < 1e-12 {
        return extrude(feature, profile, o);
    }
    let a = fr.z;
    let axis_pt = fr.o + fr.x * centre.x + fr.y * centre.y;
    // start the screw at s0: shift the profile there and pre-rotate it by the
    // twist accumulated between the sketch plane and s0
    let phi0 = twist * s0 / depth;
    let rot0 = rotation(axis_pt, a, phi0);
    let shifted = rot_frame(&rot0, &Frame { o: fr.o + a * s0, ..fr });
    let pr = Profile::new(shifted, profile.regions.clone());
    let o_axis = axis_pt + a * s0;
    if twist < 0.0 {
        screw_with(feature, &pr, o_axis, -a, -twist, -depth, false)
    } else {
        screw_with(feature, &pr, o_axis, a, twist, depth, false)
    }
}

/// Mean of the profile's vertices (world).
pub(crate) fn profile_ref_point(p: &Profile) -> Vec3 {
    let f = &p.frame;
    let (mut s, mut k) = (Vec3::ZERO, 0.0);
    for r in &p.regions {
        for l in r.loops() {
            for g in &l.segs {
                let v = g.start();
                s = s + f.o + f.x * v.x + f.y * v.y;
                k += 1.0;
            }
        }
    }
    if k == 0.0 {
        f.o
    } else {
        s * (1.0 / k)
    }
}

/// Build the swept solid for a rigid `motion`.
pub fn sweep_motion(feature: &str, profile: &Profile, motion: Motion) -> Result<Body, String> {
    let fr = profile.frame;
    match motion {
        Motion::Translate(v) => {
            let len = v.len();
            if len < TOL {
                return Err(PATH_INVALID.into());
            }
            let d = v * (1.0 / len);
            // a path along the section's normal up to round-off (a carried frame, a solver-tangent joint): sweep along the normal
            // itself, so a circle gives a cylinder and an arc a cylinder piece rather than a surface of extrusion; the far end
            // moves sideways by less than SNAP_DRIFT, well inside the join tolerance of the next piece
            if len * d.cross(fr.z).len() < SNAP_DRIFT {
                let s = v.dot(fr.z);
                let (s0, s1) = if s >= 0.0 { (0.0, s) } else { (s, 0.0) };
                return extrude(feature, profile, ExtrudeOpts { s0, s1, dir: None, draft: 0.0 });
            }
            let (s0, s1) = if d.dot(fr.z) >= 0.0 { (0.0, len) } else { (-len, 0.0) };
            extrude(feature, profile, ExtrudeOpts { s0, s1, dir: Some(d), draft: 0.0 })
        }
        Motion::Screw { o, a, angle, rise } => {
            if angle.abs() < TOL {
                return Err(PATH_INVALID.into());
            }
            let (a, angle, rise) = if angle < 0.0 { (-a, -angle, -rise) } else { (a, angle, rise) };
            let in_plane = fr.z.dot(a).abs() < TOL && fr.z.dot(o - fr.o).abs() < 1e-6;
            if rise.abs() < TOL && in_plane {
                if let Some(msg) = section_crosses_axis(profile, o, a) {
                    return Err(msg);
                }
                return revolve(feature, profile, o, a, 0.0, angle);
            }
            screw(feature, profile, o, a, angle, rise)
        }
    }
}

/// A section swept round a bend: the bend's axis (`o`, `a`, in the section's plane) must not cut through the section. When
/// the section reaches past the axis (a profile wider than the bend radius of the path, measured to the centre side) the swept
/// solid folds through itself, and no closed-form check of the result sees it, so the sweep is refused here.
fn section_crosses_axis(profile: &Profile, o: Vec3, a: Vec3) -> Option<String> {
    let fr = profile.frame;
    let e = fr.z.cross(a).try_normalize()?;
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for r in &profile.regions {
        for l in r.outer.segs.iter() {
            for p in l.curve.sample(l.t0.min(l.t1), l.t0.max(l.t1), 48) {
                let s = (fr.o + fr.x * p.x + fr.y * p.y - o).dot(e);
                lo = lo.min(s);
                hi = hi.max(s);
            }
        }
    }
    let tol = 1e-7 * (hi - lo).abs().max(1.0);
    if lo < -tol && hi > tol {
        let past = lo.abs().min(hi.abs());
        return Some(path_problem(
            PATH_INVALID,
            &format!("the profile reaches {past:.4} mm past the centre of a bend of the path, so the swept body would fold through itself; the bend is tighter than the profile is wide"),
            "use a smaller profile, a larger bend radius (at least the profile half-width on its inner side), or a corner without a radius",
            None,
            Some(o),
            &[],
        ));
    }
    None
}

// ------------------------------------------------------------- screw sweep

/// `M(φ)`: rotation by `φ` about (`o`, `a`) plus the rise `rise φ / angle`.
#[derive(Clone, Copy)]
struct Screw {
    o: Vec3,
    a: Vec3,
    angle: f64,
    rise: f64,
}

impl Screw {
    fn xf(&self, phi: f64) -> Xform {
        let r = rotation(self.o, self.a, phi);
        Xform::new(r.r, r.t + self.a * (self.rise * phi / self.angle))
    }
    fn pt(&self, phi: f64, p: Vec3) -> Vec3 {
        self.xf(phi).apply_point(p)
    }
    /// Velocity of the motion at `p` (per radian).
    fn vel(&self, p: Vec3) -> Vec3 {
        self.a.cross(p - self.o) + self.a * (self.rise / self.angle)
    }
}

fn scaled_knots(u: &[f64], p: usize) -> Vec<f64> {
    let (u0, u1) = (u[0], u[u.len() - 1]);
    let un: Vec<f64> = u.iter().map(|x| (x - u0) / (u1 - u0)).collect();
    averaged_knots(&un, p).into_iter().map(|k| u0 + k * (u1 - u0)).collect()
}

/// Orbit of `p` under the screw as a cubic B-spline over φ ∈ [0, angle].
fn orbit(sc: &Screw, p: Vec3, phis: &[f64]) -> Result<BSplineCurve, String> {
    orbit_deg(sc, p, phis, DEG_U)
}

fn orbit_deg(sc: &Screw, p: Vec3, phis: &[f64], deg: usize) -> Result<BSplineCurve, String> {
    let pts: Vec<Vec3> = phis.iter().map(|&f| sc.pt(f, p)).collect();
    interpolate_with(&pts, deg, phis, scaled_knots(phis, deg))
}

/// Surface through `grid[i][j]` (i along φ, j along the profile parameter).
/// `ku`: the u knots (degree `pu`), else averaged ones.
fn grid_surface(grid: &[Vec<Vec3>], u: &[f64], ku: Option<&[f64]>, v: &[f64], pu: usize, pv: usize) -> Result<BSplineSurface, String> {
    if grid.len() < 2 || grid[0].len() < 2 {
        return Err("sweep surface grid too small".into());
    }
    let (nu, nv) = (grid.len(), grid[0].len());
    let (pu, pv) = (pu.min(nu - 1), pv.min(nv - 1));
    let ku = match ku {
        Some(k) if k.len() == nu + pu + 1 => k.to_vec(),
        _ => scaled_knots(u, pu),
    };
    let kv = scaled_knots(v, pv);
    let cols: Vec<Vec<Vec3>> = (0..nv).map(|j| (0..nu).map(|i| grid[i][j]).collect()).collect();
    let solved_u = ck_geom::fit::interpolate_with_many(&cols, pu, u, &ku)?;
    let rows: Vec<Vec<Vec3>> = (0..nu).map(|i| (0..nv).map(|j| solved_u[j][i]).collect()).collect();
    let solved_v = ck_geom::fit::interpolate_with_many(&rows, pv, v, &kv)?;
    let mut ctrl = Vec::with_capacity(nu * nv);
    for row in solved_v {
        ctrl.extend(row);
    }
    BSplineSurface::new(pu, pv, ku, kv, nu, nv, ctrl, None)
}

fn screw(feature: &str, profile: &Profile, o: Vec3, a: Vec3, angle: f64, rise: f64) -> Result<Body, String> {
    screw_with(feature, profile, o, a, angle, rise, true)
}

/// Relative gap allowed between a screw-swept body's volume and [`screw_volume`] (the side faces are interpolated
/// B-splines, `PER_REV` rows a turn, so the built volume agrees to ~1e-5).
const SCREW_VOL_TOL: f64 = 2e-4;

/// The independent check of a screw-swept body: the screw must cross the section plane the same way everywhere on the
/// section (else the body folds through itself, which its volume does not show), and the body's volume must be the
/// screw-Pappus volume of the section. Refusal: `sweepFailed` with the reason.
fn check_screw_body(body: &Body, profile: &Profile, o: Vec3, a: Vec3, angle: f64, rise: f64) -> Result<(), String> {
    let s = screw_section(profile, o, a, angle, rise);
    // the flux may fall to zero on the profile's edge (a face cut where the motion runs along it, `sweep_solid`) but must not
    // change sign across it
    let eps = 1e-9 * s.flux_min.abs().max(s.flux_max.abs());
    if (s.flux_min < -eps && s.flux_max > eps) || s.flux_max.abs().max(s.flux_min.abs()) <= 1e-300 {
        return Err(path_problem(
            FAILED,
            "the motion runs along the profile's plane somewhere on the profile, so the swept body would fold through itself",
            "keep the profile on one side of the axis of the bend or helix, square to the path",
            None,
            None,
            &[],
        ));
    }
    let want = screw_volume(profile, o, a, angle, rise);
    let got = ck_topo::mass::mass_props(body).volume.abs();
    if !(want > 0.0) || !((got - want).abs() <= SCREW_VOL_TOL * want) {
        return Err(path_problem(
            FAILED,
            &format!("the swept body's volume {got:.6} does not match the volume the profile sweeps ({want:.6}, area times the distance its centroid travels across it), so the body is not trusted"),
            "report this case; meanwhile split the sweep into shorter pieces",
            None,
            None,
            &[],
        ));
    }
    Ok(())
}

/// [`screw`] with the cap-face numbering choice (`caps_last`: general
/// sweeps list sides first; the twisted extrude keeps the extrude order).
fn screw_with(feature: &str, profile: &Profile, o: Vec3, a: Vec3, angle: f64, rise: f64, caps_last: bool) -> Result<Body, String> {
    let a = a.normalize();
    let split = split_closed(profile, &|g: &ProfileSeg| on_axis_circle(&profile.frame, g, o, a));
    let profile = &split;
    let sc = Screw { o, a, angle, rise };
    let pf = &profile.frame;
    let n_rows = ((PER_REV * angle / std::f64::consts::TAU).ceil() as usize).max(8);
    let phis: Vec<f64> = (0..=n_rows).map(|i| angle * i as f64 / n_rows as f64).collect();
    let xf_end = sc.xf(angle);
    let world = |p: Vec2| pf.o + pf.x * p.x + pf.y * p.y;

    // sweep sense: velocity of the motion at a profile vertex vs plane normal
    let mut sigma = 0.0;
    'outer: for reg in &profile.regions {
        for l in reg.loops() {
            for s in &l.segs {
                let v = sc.vel(world(s.start())).dot(pf.z);
                if v.abs() > 1e-9 {
                    sigma = v;
                    break 'outer;
                }
            }
        }
    }
    if sigma == 0.0 {
        return Err(PROFILE_NOT_NORMAL.into());
    }

    let mut regions = vec![];
    let mut caps = vec![];
    for reg in &profile.regions {
        let mut lgs = vec![];
        for pl in reg.loops() {
            let m = pl.segs.len();
            let mut verts = vec![];
            let mut orbits: Vec<Option<BSplineCurve>> = vec![];
            for s in &pl.segs {
                let base = world(s.start());
                let top = xf_end.apply_point(base);
                let rad = (base - sc.o) - a * (base - sc.o).dot(a);
                let rail = if rad.len() < TOL {
                    // on the axis: the orbit is the axis line
                    let d = a * (rise / angle);
                    orbits.push(None);
                    Some((Curve::Line { o: base, d }, 0.0, angle))
                } else {
                    let b = orbit(&sc, base, &phis)?;
                    orbits.push(Some(b.clone()));
                    Some((Curve::BSpline(b), 0.0, angle))
                };
                verts.push(VertGeom { bottom: base, top, rail });
            }
            let mut segs = vec![];
            for (i, s) in pl.segs.iter().enumerate() {
                let base = curve2_to_3d(pf, &s.curve, Vec3::ZERO);
                let top = rot_curve(&xf_end, &base);
                let (vs, ve) = if s.rev { ((i + 1) % m, i) } else { (i, (i + 1) % m) };
                let side = side_geom(&sc, &phis, &base, s.t0, s.t1, &verts[vs], &verts[ve]).transpose()?.map(|mut g| {
                    let tm = 0.5 * (s.t0 + s.t1);
                    let t2 = s.travel_tangent(tm);
                    let t3 = pf.x * t2.x + pf.y * t2.y;
                    let vel = sc.vel(base.eval(tm));
                    let n_vel = if sigma > 0.0 { t3.cross(vel) } else { vel.cross(t3) };
                    let outward = if n_vel.len() > 1e-12 { n_vel } else { t3.cross(pf.z) };
                    g.sense = sense_of(&g.surface, g.pc_bottom.eval(tm), outward);
                    g
                });
                segs.push(SegGeom {
                    bottom: (base, s.t0, s.t1),
                    top: (top, s.t0, s.t1),
                    cap0_pc: Some(s.curve.clone()),
                    cap1_pc: Some(s.curve.clone()),
                    side,
                });
            }
            lgs.push(LoopGeom { verts, segs });
        }
        regions.push(lgs);
        caps.push(Caps { c0: *pf, c1: rot_frame(&xf_end, pf) });
    }
    // general sweeps list the side faces before the caps (oracle)
    let body = build_sweep_with(feature, profile, regions, Some(&caps), sigma > 0.0, false, caps_last);
    check_screw_body(&body, profile, o, a, angle, rise)?;
    Ok(body)
}

// ------------------------------------------------------------ spline sweep

/// The section's rigid motion along a spline path: `rows[i] = (u_i, M(u_i))` with
/// `M(u) = F(u) F(0)^-1` (plus the translation), F a rotation-minimizing frame (T, R, T x R) of the
/// path carried by the double-reflection method. The original kernel carries the section this way
/// (verified: centre of mass and principal moments of a rectangle swept along a 2-turn spline
/// agree to 2e-5; Frenet frames, which roll with the torsion, do not).
fn spline_rows(sp: &SplinePath, rev: bool) -> Vec<(f64, Xform)> {
    let (us, _) = spline_row_params(sp, rev, spline_row_count(sp, rev));
    spline_rows_at(sp, rev, &us)
}

/// The first row count of a spline sweep: PER_REV per revolution of the tangent, at least two per cubic piece.
fn spline_row_count(sp: &SplinePath, rev: bool) -> usize {
    let len = sp.length();
    let at = |u: f64| if rev { len - u } else { u };
    let probe = (sp.spans() * 8).max(64);
    let mut turn = 0.0;
    let mut prev = sp.d1(at(0.0)).normalize();
    for i in 1..=probe {
        let t = sp.d1(at(len * i as f64 / probe as f64)).normalize();
        turn += prev.dot(t).clamp(-1.0, 1.0).acos();
        prev = t;
    }
    ((PER_REV * turn / std::f64::consts::TAU).ceil() as usize).max(2 * sp.spans()).clamp(8, 8000)
}

/// The oriented row parameters of a spline sweep with about `n` intervals, and the indices of the rows where one cubic
/// piece of the path meets the next (with the first and the last row).
///
/// Every piece meeting gets a row and each piece at least [`DEG_U`] intervals, so the tracks can be interpolated piece by
/// piece ([`spline_track_knots`]): a track jumps in its second derivative where the pieces meet (the path's third
/// derivative jumps there and the frame follows the path's curvature), which one smooth quintic through the meeting
/// converges to only at second order, so the row doubling of [`spline_rows_fitted`] would run to its limit.
fn spline_row_params(sp: &SplinePath, rev: bool, n: usize) -> (Vec<f64>, Vec<usize>) {
    let len = sp.length();
    let mut br: Vec<f64> = if rev { sp.breaks().iter().rev().map(|k| len - k).collect() } else { sp.breaks().to_vec() };
    // the ends exactly (the reversed breaks end at len - 0 and start at len - len)
    br[0] = 0.0;
    *br.last_mut().unwrap() = len;
    let mut us = vec![0.0];
    let mut at = vec![0];
    for w in br.windows(2) {
        let (b0, b1) = (w[0], w[1]);
        // (less a hair, so a single piece keeps exactly n)
        let m = ((n as f64 * ((b1 - b0) / len) - 1e-9).ceil() as usize).max(DEG_U);
        for i in 1..m {
            us.push(b0 + (b1 - b0) * i as f64 / m as f64);
        }
        us.push(b1);
        at.push(us.len() - 1);
    }
    (us, at)
}

/// The rows twice as dense: a row halfway between each two (the meetings keep their rows, now at doubled indices).
fn spline_params_doubled(us: &[f64], at: &[usize]) -> (Vec<f64>, Vec<usize>) {
    let mut fine = Vec::with_capacity(2 * us.len());
    for w in us.windows(2) {
        fine.push(w[0]);
        fine.push(0.5 * (w[0] + w[1]));
    }
    fine.push(us[us.len() - 1]);
    (fine, at.iter().map(|i| 2 * i).collect())
}

/// The u knots of the tracks over rows `phis`: each path piece (rows `at[k]..=at[k + 1]`) interpolated on its own with
/// averaged knots, joined with a knot of multiplicity [`DEG_U`] where the pieces meet (the interpolation then splits into
/// the pieces exactly, the track interpolating the row there). One piece gives [`scaled_knots`] over all rows.
fn spline_track_knots(phis: &[f64], at: &[usize]) -> Vec<f64> {
    let p = DEG_U;
    if at.len() <= 2 {
        return scaled_knots(phis, p);
    }
    let mut knots = vec![phis[0]; p + 1];
    for (k, w) in at.windows(2).enumerate() {
        let local = scaled_knots(&phis[w[0]..=w[1]], p);
        knots.extend_from_slice(&local[p + 1..local.len() - p - 1]);
        let mult = if k + 2 == at.len() { p + 1 } else { p };
        knots.extend(std::iter::repeat(phis[w[1]]).take(mult));
    }
    knots
}

/// Double-reflection steps between neighbouring rows, so the frame at a row does not depend on how many rows there are
/// (fourth order in the step; after springrep's path sweep, which carries its frame in 32 steps between stations).
const SPLINE_SUBSTEPS: usize = 16;

/// [`spline_rows`] at the oriented path parameters `us` (from 0 to the path length).
fn spline_rows_at(sp: &SplinePath, rev: bool, us: &[f64]) -> Vec<(f64, Xform)> {
    let n = us.len() - 1;
    let len = sp.length();
    // oriented parameter -> path parameter, tangent sign
    let at = |u: f64| if rev { len - u } else { u };
    let sg = if rev { -1.0 } else { 1.0 };
    let pts: Vec<Vec3> = us.iter().map(|&u| sp.eval(at(u))).collect();
    let tans: Vec<Vec3> = us.iter().map(|&u| sp.d1(at(u)).normalize() * sg).collect();
    // double-reflection transport of the reference vector r
    let mut r = {
        let a = if tans[0].x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
        (a - tans[0] * a.dot(tans[0])).normalize()
    };
    let reflect = |r: Vec3, x0: Vec3, t0: Vec3, x1: Vec3, t1: Vec3| -> Vec3 {
        let v1 = x1 - x0;
        let c1 = v1.len2();
        if !(c1 > 1e-300) {
            return r;
        }
        let r_l = r - v1 * (2.0 / c1 * v1.dot(r));
        let t_l = t0 - v1 * (2.0 / c1 * v1.dot(t0));
        let v2 = t1 - t_l;
        let c2 = v2.len2();
        if c2 > 1e-300 {
            r_l - v2 * (2.0 / c2 * v2.dot(r_l))
        } else {
            r_l
        }
    };
    let mut frames: Vec<[Vec3; 3]> = vec![[tans[0], r, tans[0].cross(r)]];
    for i in 0..n {
        let (mut x, mut t) = (pts[i], tans[i]);
        for k in 1..=SPLINE_SUBSTEPS {
            let (x1, t1) = if k == SPLINE_SUBSTEPS {
                (pts[i + 1], tans[i + 1])
            } else {
                let u = at(us[i] + (us[i + 1] - us[i]) * k as f64 / SPLINE_SUBSTEPS as f64);
                (sp.eval(u), sp.d1(u).normalize() * sg)
            };
            r = reflect(r, x, t, x1, t1);
            (x, t) = (x1, t1);
        }
        // keep r exactly normal to the tangent and unit
        r = (r - tans[i + 1] * r.dot(tans[i + 1])).normalize();
        frames.push([tans[i + 1], r, tans[i + 1].cross(r)]);
    }
    let f0 = ck_core::linalg::Mat3::from_cols(frames[0][0], frames[0][1], frames[0][2]);
    (0..=n)
        .map(|i| {
            let f = ck_core::linalg::Mat3::from_cols(frames[i][0], frames[i][1], frames[i][2]);
            let m = f.mul_mat(&f0.transpose());
            (us[i], Xform::new(m, pts[i] - m.mul_vec(pts[0])))
        })
        .collect()
}

/// How far an interpolated track may stray from the point's true track between rows (mm): springrep's path sweep fits
/// its columns to a tenth of its linear tolerance of 1e-7.
const SPLINE_FIT: f64 = 1e-8;
/// How far an interpolated track may stray, relative to the profile's extent: the fit is the larger of this and
/// [`SPLINE_FIT`]. The swept volume's error is far below it (a rope of diameter 6 along a 167 mm path of eight cubic
/// pieces: 160 rows fit its tracks to 1.8e-5 mm and its volume agrees with 640 rows to 2e-8), while the absolute fit
/// alone asked 640 rows of that rope, whose faces cost four times as much to integrate.
const SPLINE_FIT_REL: f64 = 1e-5;
/// The most rows the doubling goes to; past it the rows reached are kept (as before the doubling was added).
const SPLINE_MAX_ROWS: usize = 4096;

/// The rows of a spline sweep and the u knots of its tracks ([`spline_track_knots`]), the rows doubled until the
/// interpolated track of every probe point of the profile (each segment's ends and middle) stays within [`SPLINE_FIT`]
/// (or [`SPLINE_FIT_REL`] of the profile's extent, when that is larger) of its true track halfway between rows.
///
/// Adapted from springrep v2.2.1 (04ec834), src/sweep/curve.rs `along_curve` (stations doubling until every column is
/// within a tenth of the tolerance of its track at the stations between). Copyright (c) 2026 Springcraft, Inc.
/// MIT OR Apache-2.0 (used here under MIT). Changes: our rows, quintic tracks (piece by piece of the path) and frame
/// transport; at the limit the rows reached are kept instead of refusing.
fn spline_rows_fitted(sp: &SplinePath, rev: bool, profile: &Profile) -> Result<(Vec<(f64, Xform)>, Vec<f64>), String> {
    let pf = &profile.frame;
    let world = |p: Vec2| pf.o + pf.x * p.x + pf.y * p.y;
    let mut probes: Vec<Vec3> = vec![];
    for reg in &profile.regions {
        for l in reg.loops() {
            for g in &l.segs {
                for f in [0.0, 0.5, 1.0] {
                    probes.push(world(g.curve.eval(g.t0 + (g.t1 - g.t0) * f)));
                }
            }
        }
    }
    // the profile's extent (the farthest two probes)
    let size = probes.iter().flat_map(|a| probes.iter().map(move |b| a.dist(*b))).fold(0.0f64, f64::max);
    let fit = SPLINE_FIT.max(SPLINE_FIT_REL * size);
    let (mut us, mut at) = spline_row_params(sp, rev, spline_row_count(sp, rev));
    let mut rows = spline_rows_at(sp, rev, &us);
    while 2 * (us.len() - 1) <= SPLINE_MAX_ROWS {
        let (fus, fat) = spline_params_doubled(&us, &at);
        let fine = spline_rows_at(sp, rev, &fus);
        let phis: Vec<f64> = rows.iter().map(|r| r.0).collect();
        let knots = spline_track_knots(&phis, &at);
        let mut worst = 0.0f64;
        for &q in &probes {
            let pts: Vec<Vec3> = rows.iter().map(|r| r.1.apply_point(q)).collect();
            let orbit = interpolate_with(&pts, DEG_U, &phis, knots.clone())?;
            for i in 0..rows.len() - 1 {
                worst = worst.max(orbit.eval(fine[2 * i + 1].0).dist(fine[2 * i + 1].1.apply_point(q)));
            }
        }
        if worst <= fit {
            break;
        }
        (us, at, rows) = (fus, fat, fine);
    }
    let phis: Vec<f64> = rows.iter().map(|r| r.0).collect();
    let knots = spline_track_knots(&phis, &at);
    Ok((rows, knots))
}

/// Sweep `profile` along a spline: S(u, t) = M(u) c(t), interpolated over the rows of
/// [`spline_rows`] like the screw sweeps (faces `S.<tag>`, a closed single-entity loop is
/// split into `~1` / `~2` halves, caps `C0` at the profile and `C1` carried to the path end).
fn sweep_spline(feature: &str, profile: &Profile, sp: &SplinePath, rev: bool) -> Result<Body, String> {
    let (rows, ku) = spline_rows_fitted(sp, rev, profile)?;
    if rows.len() < 2 {
        return Err(PATH_INVALID.into());
    }
    let phis: Vec<f64> = rows.iter().map(|r| r.0).collect();
    let angle = phis[phis.len() - 1];
    let xf_end = rows[rows.len() - 1].1;
    let split = split_closed(profile, &|_| false);
    let profile = &split;
    let pf = &profile.frame;
    let world = |p: Vec2| pf.o + pf.x * p.x + pf.y * p.y;
    // sweep sense: first-row velocity of a profile vertex against the plane normal
    let h = phis[1] - phis[0];
    let mut sigma = 0.0;
    'outer: for reg in &profile.regions {
        for l in reg.loops() {
            for sg in &l.segs {
                let p = world(sg.start());
                let v = (rows[1].1.apply_point(p) - p) * (1.0 / h);
                if v.dot(pf.z).abs() > 1e-9 {
                    sigma = v.dot(pf.z);
                    break 'outer;
                }
            }
        }
    }
    if sigma == 0.0 {
        return Err(PROFILE_NOT_NORMAL.into());
    }
    let pt = |i: usize, q: Vec3| rows[i].1.apply_point(q);
    let mut regions = vec![];
    let mut caps = vec![];
    for reg in &profile.regions {
        let mut lgs = vec![];
        for pl in reg.loops() {
            let m = pl.segs.len();
            let mut verts = vec![];
            for s in &pl.segs {
                let base = world(s.start());
                let top = xf_end.apply_point(base);
                let pts: Vec<Vec3> = (0..phis.len()).map(|i| pt(i, base)).collect();
                let orbit = interpolate_with(&pts, DEG_U, &phis, ku.clone())?;
                verts.push(VertGeom { bottom: base, top, rail: Some((Curve::BSpline(orbit), 0.0, angle)) });
            }
            let mut segs = vec![];
            for (i, s) in pl.segs.iter().enumerate() {
                let base = curve2_to_3d(pf, &s.curve, Vec3::ZERO);
                let top = rot_curve(&xf_end, &base);
                let (vs, ve) = if s.rev { ((i + 1) % m, i) } else { (i, (i + 1) % m) };
                let _ = (vs, ve);
                let side = generic_side(&pt, &phis, Some(&ku), &base, s.t0, s.t1, angle).transpose()?.map(|mut g| {
                    let tm = 0.5 * (s.t0 + s.t1);
                    let t2 = s.travel_tangent(tm);
                    let outward = (pf.x * t2.x + pf.y * t2.y).cross(pf.z);
                    g.sense = sense_of(&g.surface, g.pc_bottom.eval(tm), outward);
                    g
                });
                segs.push(SegGeom {
                    bottom: (base, s.t0, s.t1),
                    top: (top, s.t0, s.t1),
                    cap0_pc: Some(s.curve.clone()),
                    cap1_pc: Some(s.curve.clone()),
                    side,
                });
            }
            lgs.push(LoopGeom { verts, segs });
        }
        regions.push(lgs);
        caps.push(Caps { c0: *pf, c1: rot_frame(&xf_end, pf) });
    }
    Ok(build_sweep_with(feature, profile, regions, Some(&caps), sigma > 0.0, false, true))
}

/// A closed circle centred on the screw axis (and normal to it): the screw
/// maps it onto itself, so its side face is an exact cylinder.
fn on_axis_circle(fr: &Frame, g: &ProfileSeg, o: Vec3, a: Vec3) -> bool {
    let Curve2::Circle { c, .. } = &g.curve else { return false };
    let w = fr.o + fr.x * c.x + fr.y * c.y;
    g.is_closed() && (w - o).cross(a).len() < 1e-9 && fr.z.cross(a).len() < 1e-9
}

/// The oracle's general sweeps cut a closed single-entity loop (a circle)
/// into two half pieces of one entity: faces `S.<tag>~1`, `S.<tag>~2`
/// (numbered by `Body::number_split_faces`), two rails, two C0 / C1 edges.
fn split_closed(p: &Profile, keep: &dyn Fn(&ProfileSeg) -> bool) -> Profile {
    let half = |l: &ProfileLoop| -> ProfileLoop {
        if l.segs.len() != 1 || !l.segs[0].is_closed() || keep(&l.segs[0]) {
            return l.clone();
        }
        let s = &l.segs[0];
        let mid = 0.5 * (s.t0 + s.t1);
        let a = ProfileSeg { t1: mid, ..s.clone() };
        let b = ProfileSeg { t0: mid, ..s.clone() };
        // travel order: reversed entities walk from t1 down to t0
        ProfileLoop::new(if s.rev { vec![b, a] } else { vec![a, b] })
    };
    let regions = p.regions.iter().map(|r| ProfileRegion { outer: half(&r.outer), holes: r.holes.iter().map(&half).collect() }).collect();
    Profile::new(p.frame, regions)
}

/// Side surface of one profile segment (curve `c` over [t0, t1]).
/// Parameters: u = φ (rotation angle, 0..angle), v = t (profile parameter),
/// except cylinders (u = angle about the axis, v = height).
fn side_geom(sc: &Screw, phis: &[f64], c: &Curve, t0: f64, t1: f64, _va: &VertGeom, _vb: &VertGeom) -> Option<Result<SideGeom, String>> {
    let (pa, pb) = (c.eval(t0), c.eval(t1));
    let angle = sc.angle;
    let a = sc.a;
    // lines parallel to the axis -> cylinder
    if let Curve::Line { o: lo, d } = c {
        let radial = |p: Vec3| (p - sc.o) - a * (p - sc.o).dot(a);
        let (ra, rb) = (radial(pa), radial(pb));
        if d.cross(a).len() < 1e-9 && ra.len() > TOL && (ra.len() - rb.len()).abs() < 1e-9 {
            let x = ra.normalize();
            let frame = Frame { o: sc.o, x, y: a.cross(x), z: a };
            let f0 = (*lo - sc.o).dot(a);
            let f1 = d.dot(a);
            let slope = sc.rise / angle;
            let surface = Surface::Cylinder { frame, r: ra.len() };
            return Some(Ok(SideGeom {
                surface,
                sense: true,
                pc_bottom: Curve2::Line { o: Vec2::new(0.0, f0), d: Vec2::new(0.0, f1) },
                pc_top: Curve2::Line { o: Vec2::new(angle, f0 + sc.rise), d: Vec2::new(0.0, f1) },
                pc_rail_t0: Some(Curve2::Line { o: Vec2::new(0.0, f0 + f1 * t0), d: Vec2::new(1.0, slope) }),
                pc_rail_t1: Some(Curve2::Line { o: Vec2::new(0.0, f0 + f1 * t1), d: Vec2::new(1.0, slope) }),
            }));
        }
    }
    // circle about the axis -> cylinder (u = angle about the axis, v = height)
    if let Curve::Circle { frame: cf, r } = c {
        let radial = (cf.o - sc.o).cross(a).len();
        if radial < 1e-9 && cf.z.cross(a).len() < 1e-9 {
            let su = if cf.z.dot(a) > 0.0 { 1.0 } else { -1.0 };
            let frame = Frame { o: cf.o, x: cf.x, y: a.cross(cf.x), z: a };
            let slope = sc.rise / angle;
            let surface = Surface::Cylinder { frame, r: *r };
            return Some(Ok(SideGeom {
                surface,
                sense: true,
                pc_bottom: Curve2::Line { o: Vec2::ZERO, d: Vec2::new(su, 0.0) },
                pc_top: Curve2::Line { o: Vec2::new(angle, sc.rise), d: Vec2::new(su, 0.0) },
                pc_rail_t0: Some(Curve2::Line { o: Vec2::new(su * t0, 0.0), d: Vec2::new(1.0, slope) }),
                pc_rail_t1: Some(Curve2::Line { o: Vec2::new(su * t1, 0.0), d: Vec2::new(1.0, slope) }),
            }));
        }
    }
    // exact helicoidal patch (u = rotation, v = profile parameter): same parametrization, pcurves and rails
    // as the interpolated tensor surface it replaces, with closed-form evaluation and closest point
    let surface = Surface::Screw {
        profile: Box::new(c.clone()),
        axis_o: sc.o,
        axis: sc.a,
        rise: sc.rise / angle,
        urange: (0.0, angle),
        vrange: (t0.min(t1), t0.max(t1)),
    };
    Some(Ok(SideGeom {
        surface,
        sense: true,
        pc_bottom: Curve2::Line { o: Vec2::new(0.0, 0.0), d: Vec2::new(0.0, 1.0) },
        pc_top: Curve2::Line { o: Vec2::new(angle, 0.0), d: Vec2::new(0.0, 1.0) },
        pc_rail_t0: Some(Curve2::Line { o: Vec2::new(0.0, t0), d: Vec2::new(1.0, 0.0) }),
        pc_rail_t1: Some(Curve2::Line { o: Vec2::new(0.0, t1), d: Vec2::new(1.0, 0.0) }),
    }))
}

/// Side surface of a profile curve `c` swept by `pt(i, q)` (the image of `q` after row `i`) over rows
/// `phis`: the interpolated tensor surface through the grid. u = row parameter, v = profile parameter.
fn generic_side(pt: &dyn Fn(usize, Vec3) -> Vec3, phis: &[f64], ku: Option<&[f64]>, c: &Curve, t0: f64, t1: f64, angle: f64) -> Option<Result<SideGeom, String>> {
    // v samples along the profile curve
    let (vs, pv): (Vec<f64>, usize) = match c {
        Curve::Line { .. } => (vec![t0, t1], 1),
        _ => {
            let span = (t1 - t0).abs();
            let per = match c {
                Curve::Circle { .. } | Curve::Ellipse { .. } => std::f64::consts::FRAC_PI_2 / 12.0,
                _ => span / 24.0,
            };
            let n = ((span / per).ceil() as usize).clamp(8, 400);
            ((0..=n).map(|j| t0 + (t1 - t0) * j as f64 / n as f64).collect(), 3)
        }
    };
    let qs: Vec<Vec3> = vs.iter().map(|&t| c.eval(t)).collect();
    let grid: Vec<Vec<Vec3>> = (0..phis.len()).map(|i| qs.iter().map(|&q| pt(i, q)).collect()).collect();
    let surf = match grid_surface(&grid, phis, ku, &vs, DEG_U, pv) {
        Ok(s) => s,
        Err(e) => return Some(Err(e)),
    };
    Some(Ok(SideGeom {
        surface: Surface::BSpline(Box::new(surf)),
        sense: true,
        pc_bottom: Curve2::Line { o: Vec2::new(0.0, 0.0), d: Vec2::new(0.0, 1.0) },
        pc_top: Curve2::Line { o: Vec2::new(angle, 0.0), d: Vec2::new(0.0, 1.0) },
        pc_rail_t0: Some(Curve2::Line { o: Vec2::new(0.0, t0), d: Vec2::new(1.0, 0.0) }),
        pc_rail_t1: Some(Curve2::Line { o: Vec2::new(0.0, t1), d: Vec2::new(1.0, 0.0) }),
    }))
}

// ------------------------------------------------------- guided (general) sweep

/// Points and unit tangents along a path (a chain of connected pieces, already
/// oriented), `n` intervals per piece (the first sample of a later piece is dropped).
pub(crate) fn path_samples(path: &[PathSeg], n: usize) -> Option<(Vec<Vec3>, Vec<Vec3>)> {
    let (mut pts, mut tans) = (vec![], vec![]);
    for (k, seg) in path.iter().enumerate() {
        for i in 0..=n {
            if k > 0 && i == 0 {
                continue;
            }
            let t = i as f64 / n as f64;
            let (p, d) = match seg {
                PathSeg::Line { a, b } => (*a + (*b - *a) * t, (*b - *a).try_normalize()?),
                PathSeg::Arc { frame, r, a0, a1 } => {
                    let th = a0 + (a1 - a0) * t;
                    let sg = if a1 >= a0 { 1.0 } else { -1.0 };
                    (arc_pt(frame, *r, th), (frame.y * th.cos() - frame.x * th.sin()) * sg)
                }
                PathSeg::Helix { h, rev } => {
                    let th = if *rev { h.angle * (1.0 - t) } else { h.angle * t };
                    let e = 1e-6 * h.angle.max(1e-3);
                    let d = (h.eval(th + e) - h.eval(th - e)).try_normalize()?;
                    (h.eval(th), if *rev { -d } else { d })
                }
                PathSeg::Spline { sp, rev } => {
                    let len = sp.length();
                    let (u, sg) = if *rev { (len * (1.0 - t), -1.0) } else { (len * t, 1.0) };
                    (sp.eval(u), sp.d1(u).try_normalize()? * sg)
                }
            };
            pts.push(p);
            tans.push(d);
        }
    }
    Some((pts, tans))
}

/// Rigid motions `M_i` carrying the section placed at the first sample along the samples
/// (rotation-minimizing frames, double reflection; the same transport as the spline sweep).
pub(crate) fn rmf_rows(pts: &[Vec3], tans: &[Vec3]) -> Vec<Xform> {
    let n = pts.len() - 1;
    let mut r = {
        let a = if tans[0].x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
        (a - tans[0] * a.dot(tans[0])).normalize()
    };
    let mut frames: Vec<[Vec3; 3]> = vec![[tans[0], r, tans[0].cross(r)]];
    for i in 0..n {
        let v1 = pts[i + 1] - pts[i];
        let c1 = v1.len2();
        if c1 > 1e-300 {
            let r_l = r - v1 * (2.0 / c1 * v1.dot(r));
            let t_l = tans[i] - v1 * (2.0 / c1 * v1.dot(tans[i]));
            let v2 = tans[i + 1] - t_l;
            let c2 = v2.len2();
            r = if c2 > 1e-300 { r_l - v2 * (2.0 / c2 * v2.dot(r_l)) } else { r_l };
        }
        r = (r - tans[i + 1] * r.dot(tans[i + 1])).normalize();
        frames.push([tans[i + 1], r, tans[i + 1].cross(r)]);
    }
    let f0 = ck_core::linalg::Mat3::from_cols(frames[0][0], frames[0][1], frames[0][2]);
    (0..=n)
        .map(|i| {
            let f = ck_core::linalg::Mat3::from_cols(frames[i][0], frames[i][1], frames[i][2]);
            let m = f.mul_mat(&f0.transpose());
            Xform::new(m, pts[i] - m.mul_vec(pts[0]))
        })
        .collect()
}

/// Sweep `profile` by an arbitrary (not rigid) motion: `pt(i, q)` is the image of the point `q`
/// after row `i`, `phis[i]` the row parameter (increasing from `phis[0]`). Like [`sweep_spline`]:
/// side faces are interpolated tensor surfaces over the rows, a closed single-entity loop is cut
/// into `~1` / `~2`, the end cap `C1` is the plane through the image of the profile (its edges
/// are the last-row iso-curves of the side faces).
pub(crate) fn sweep_rows_general(feature: &str, profile: &Profile, phis: &[f64], pt: &dyn Fn(usize, Vec3) -> Vec3) -> Result<Body, String> {
    if phis.len() < 2 {
        return Err(PATH_INVALID.into());
    }
    let split = split_closed(profile, &|_| false);
    let profile = &split;
    let pf = &profile.frame;
    let last = phis.len() - 1;
    let angle = phis[last];
    let world = |p: Vec2| pf.o + pf.x * p.x + pf.y * p.y;
    // sweep sense: first-row velocity of a profile vertex against the plane normal
    let h = phis[1] - phis[0];
    let mut sigma = 0.0;
    'outer: for reg in &profile.regions {
        for l in reg.loops() {
            for sg in &l.segs {
                let p = world(sg.start());
                let v = (pt(1, p) - pt(0, p)) * (1.0 / h);
                if v.dot(pf.z).abs() > 1e-9 {
                    sigma = v.dot(pf.z);
                    break 'outer;
                }
            }
        }
    }
    if sigma == 0.0 {
        return Err(PROFILE_NOT_NORMAL.into());
    }
    // end cap frame: the image of the profile frame (orthonormalised)
    let o1 = pt(last, pf.o);
    let x1 = (pt(last, pf.o + pf.x) - o1).try_normalize().ok_or("degenerate end section")?;
    let y1 = (pt(last, pf.o + pf.y) - o1).try_normalize().ok_or("degenerate end section")?;
    let z1 = x1.cross(y1).try_normalize().ok_or("degenerate end section")?;
    let z1 = if z1.dot(pf.z) >= 0.0 || sigma < 0.0 { z1 } else { -z1 };
    let c1 = Frame { o: o1, x: x1, y: z1.cross(x1), z: z1 };
    let mut regions = vec![];
    let mut caps = vec![];
    for reg in &profile.regions {
        let mut lgs = vec![];
        for pl in reg.loops() {
            let mut verts = vec![];
            for s in &pl.segs {
                let base = world(s.start());
                let pts: Vec<Vec3> = (0..phis.len()).map(|i| pt(i, base)).collect();
                let orbit = interpolate_with(&pts, DEG_U, phis, scaled_knots(phis, DEG_U))?;
                verts.push(VertGeom { bottom: base, top: pt(last, base), rail: Some((Curve::BSpline(orbit), phis[0], angle)) });
            }
            let mut segs = vec![];
            for s in pl.segs.iter() {
                let base = curve2_to_3d(pf, &s.curve, Vec3::ZERO);
                let side = generic_side(pt, phis, None, &base, s.t0, s.t1, angle).transpose()?.map(|mut g| {
                    let tm = 0.5 * (s.t0 + s.t1);
                    let t2 = s.travel_tangent(tm);
                    let outward = (pf.x * t2.x + pf.y * t2.y).cross(pf.z);
                    g.sense = sense_of(&g.surface, g.pc_bottom.eval(tm), outward);
                    g
                });
                let (top, cap1_pc) = match side.as_ref().map(|g| &g.surface) {
                    Some(Surface::BSpline(bs)) => {
                        let iso = bs.iso_u(angle);
                        let pc = Curve2::BSpline(iso.map(|p| Vec2::new((p - c1.o).dot(c1.x), (p - c1.o).dot(c1.y))));
                        let (d0, d1) = iso.domain();
                        ((Curve::BSpline(iso), d0, d1), Some(pc))
                    }
                    _ => ((base.clone(), s.t0, s.t1), None),
                };
                segs.push(SegGeom { bottom: (base, s.t0, s.t1), top, cap0_pc: Some(s.curve.clone()), cap1_pc, side });
            }
            lgs.push(LoopGeom { verts, segs });
        }
        regions.push(lgs);
        caps.push(Caps { c0: *pf, c1 });
    }
    Ok(build_sweep_with(feature, profile, regions, Some(&caps), sigma > 0.0, false, true))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::helix::{helix, HelixParams};
    use ck_topo::check::check;

    fn top() -> Frame {
        Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::new(0.0, 0.0, -1.0), z: Vec3::Y }
    }

    fn trap() -> Profile {
        let p = [Vec2::new(3.3, -0.5), Vec2::new(4.5, -0.3), Vec2::new(4.5, 0.3), Vec2::new(3.3, 0.5)];
        let tags = ["e5", "e6", "e7", "e8"];
        let outer = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(tags[i], p[i], p[(i + 1) % 4])).collect());
        Profile::new(top(), vec![ProfileRegion { outer, holes: vec![] }])
    }

    fn helix_path(revs: f64, rev: bool) -> Vec<PathSeg> {
        let fr = Frame::identity();
        let p = HelixParams { pitch: 2.0, revolutions: revs, reverse: rev, ..Default::default() };
        vec![PathSeg::Helix { h: helix(&fr, Vec3::ZERO, 4.0, &p).unwrap(), rev: false }]
    }

    /// Helix about z through the origin, radius 5, pitch 4, 6 turns (start (5, 0, 0)).
    fn helix_r5(left: bool) -> Vec<PathSeg> {
        let h = HelixParams { pitch: 4.0, revolutions: 6.0, left_hand: left, ..Default::default() };
        vec![PathSeg::Helix { h: helix(&Frame::identity(), Vec3::ZERO, 5.0, &h).unwrap(), rev: false }]
    }
    /// A circle of radius `r` centred on the origin of `fr`.
    fn disc(fr: Frame, r: f64) -> Profile {
        Profile::new(fr, vec![ProfileRegion { outer: ProfileLoop::new(vec![ProfileSeg::circle("c", Vec2::ZERO, r)]), holes: vec![] }])
    }
    /// Frame at the helix start square to the helix tangent (0, +-5, k), x along X.
    fn square_frame(left: bool) -> Frame {
        let k = 4.0 / std::f64::consts::TAU;
        let t = Vec3::new(0.0, if left { -5.0 } else { 5.0 }, k).normalize();
        Frame { o: Vec3::new(5.0, 0.0, 0.0), x: Vec3::X, y: t.cross(Vec3::X), z: t }
    }
    fn axial_frame() -> Frame {
        Frame { o: Vec3::new(5.0, 0.0, 0.0), x: Vec3::X, y: Vec3::Z, z: -Vec3::Y }
    }

    #[test]
    fn a_circle_square_to_a_helix_sweeps_the_round_tube() {
        // closed form (Pappus): pi r^2 * helix length, length = turns * sqrt((2 pi R)^2 + pitch^2)
        let pi = std::f64::consts::PI;
        let want = pi * 6.0 * ((2.0 * pi * 5.0f64).powi(2) + 16.0).sqrt();
        assert!((want - 596.96).abs() < 0.01, "{want}");
        for left in [false, true] {
            let b = sweep("F1", &disc(square_frame(left), 1.0), &helix_r5(left), 0.0).expect("the square section is accepted");
            assert!(check(&b, 1e-6).is_empty(), "{:?}", check(&b, 1e-6));
            assert!((vol(&b) - want).abs() / want < 5e-5, "left {left}: {} vs {want}", vol(&b));
        }
    }

    #[test]
    fn a_circle_in_the_axial_plane_sweeps_the_thread_like_coil() {
        // the screw keeps the section in the axial plane, so every axial cut is the disc: by Pappus for a screw the
        // volume is the disc area times the path of its centroid across the plane, 2 pi R per turn: 2 pi^2 r^2 R N
        let pi = std::f64::consts::PI;
        let want = 2.0 * pi * pi * 1.0 * 5.0 * 6.0;
        assert!((want - 592.18).abs() < 0.01, "{want}");
        let b = sweep("F1", &disc(axial_frame(), 1.0), &helix_r5(false), 0.0).expect("axial section");
        assert!(check(&b, 1e-6).is_empty());
        assert!((vol(&b) - want).abs() / want < 5e-5, "{} vs {want}", vol(&b));
    }

    #[test]
    fn a_section_neither_axial_nor_square_to_the_helix_is_refused() {
        // half way between the axial plane (normal Y) and the square plane (normal (0, 5, k))
        let t = (Vec3::Y + square_frame(false).z).normalize();
        let fr = Frame { o: Vec3::new(5.0, 0.0, 0.0), x: Vec3::X, y: t.cross(Vec3::X), z: t };
        let e = sweep("F1", &disc(fr, 1.0), &helix_r5(false), 0.0).unwrap_err();
        assert!(e.starts_with(PROFILE_NOT_NORMAL), "{e}");
    }

    #[test]
    fn helix_turns_that_would_overlap_are_refused() {
        // r 1.99: the axial disc is 3.98 high on the axis (under the pitch 4: accepted); the square disc is
        // 2 r / cos(lead) = 3.98 * sqrt(1 + (k / R)^2) ~ 4.012 high, so neighbouring turns overlap
        let pi = std::f64::consts::PI;
        let b = sweep("F1", &disc(axial_frame(), 1.99), &helix_r5(false), 0.0).expect("axial r 1.99 fits the pitch");
        let want = 2.0 * pi * pi * 1.99 * 1.99 * 5.0 * 6.0;
        assert!((vol(&b) - want).abs() / want < 5e-5, "{} vs {want}", vol(&b));
        let e = sweep("F1", &disc(square_frame(false), 1.99), &helix_r5(false), 0.0).unwrap_err();
        assert!(e.starts_with(PATH_INVALID) && e.contains("overlap"), "{e}");
        let e = sweep("F1", &disc(axial_frame(), 2.05), &helix_r5(false), 0.0).unwrap_err();
        assert!(e.starts_with(PATH_INVALID) && e.contains("overlap"), "{e}");
        // a section reaching past the axis (centre at radius 5, disc radius 6) is refused, not built folded
        let e = sweep("F1", &disc(axial_frame(), 6.0), &helix_r5(false), 0.0).unwrap_err();
        assert!(e.starts_with(PATH_INVALID), "{e}");
    }

    #[test]
    fn screw_volume_matches_an_independent_integral() {
        // a 2 x 1 rectangle off-centre in a tilted plane, swept by a screw: the closed form against a midpoint
        // quadrature of the velocity flux through the section (exact for an affine integrand)
        let t = Vec3::new(0.3, 1.0, 0.4).normalize();
        let x = Vec3::Z.cross(t).normalize();
        let fr = Frame { o: Vec3::new(7.0, 1.0, 2.0), x, y: t.cross(x), z: t };
        let p = [Vec2::new(0.5, 0.2), Vec2::new(2.5, 0.2), Vec2::new(2.5, 1.2), Vec2::new(0.5, 1.2)];
        let l = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(&format!("e{i}"), p[i], p[(i + 1) % 4])).collect());
        let prof = Profile::new(fr, vec![ProfileRegion { outer: l, holes: vec![] }]);
        let (o, a, angle, rise) = (Vec3::new(1.0, -1.0, 0.0), Vec3::Z, 9.0, 6.0);
        let n = 50;
        let mut q = 0.0;
        for i in 0..n {
            for j in 0..n {
                let (u, v) = (0.5 + 2.0 * (i as f64 + 0.5) / n as f64, 0.2 + (j as f64 + 0.5) / n as f64);
                let pt = fr.o + fr.x * u + fr.y * v;
                q += (a.cross(pt - o) + a * (rise / angle)).dot(fr.z) * (2.0 / n as f64) * (1.0 / n as f64);
            }
        }
        let want = (q * angle).abs();
        let got = screw_volume(&prof, o, a, angle, rise);
        assert!((got - want).abs() < 1e-9 * want, "{got} vs {want}");
        // a disc with a hole: the hole's area and moments come off whatever its travel direction
        let ring = Profile::new(
            fr,
            vec![ProfileRegion {
                outer: ProfileLoop::new(vec![ProfileSeg::circle("c", Vec2::new(3.0, 0.0), 2.0)]),
                holes: vec![ProfileLoop::new(vec![ProfileSeg::circle("h", Vec2::new(3.0, 0.0), 1.0)])],
            }],
        );
        let c = fr.o + fr.x * 3.0;
        let want = angle * 3.0 * std::f64::consts::PI * (a.cross(c - o) + a * (rise / angle)).dot(fr.z).abs();
        let got = screw_volume(&ring, o, a, angle, rise);
        assert!((got - want).abs() < 1e-9 * want, "{got} vs {want}");
    }

    /// A circle swept along a straight piece that runs along the section normal only up to round-off (a solver-drawn path, a
    /// frame carried round an arc) is a cylinder, not a surface of extrusion; a line in the section gives a plane.
    #[test]
    fn a_circle_along_a_nearly_normal_line_is_a_cylinder() {
        let circ = |tag: &str, c: Vec2, r: f64| ProfileLoop::new(vec![ProfileSeg::circle(tag, c, r)]);
        let p = Profile::new(top(), vec![ProfileRegion { outer: circ("e1", Vec2::new(0.0, 0.0), 4.0), holes: vec![] }]);
        for (dx, back) in [(0.0, false), (3e-11, false), (-4e-10, true)] {
            let b = Vec3::new(dx, if back { -50.0 } else { 50.0 }, 0.0);
            let body = sweep("F1", &p, &[PathSeg::Line { a: Vec3::ZERO, b }], 0.0).unwrap();
            assert!(check(&body, 1e-6).is_empty(), "{:?}", check(&body, 1e-6));
            let mut kinds: Vec<_> = body.face_ids().map(|f| body.face(f).surface.kind()).collect();
            kinds.sort();
            assert_eq!(kinds, ["cylinder", "plane", "plane"], "dx {dx} back {back}");
            let want = std::f64::consts::PI * 16.0 * 50.0;
            assert!((vol(&body) - want).abs() < 1e-6 * want, "{} vs {want}", vol(&body));
        }
        // clearly oblique (beyond round-off) the profile is not normal to the path and the sweep refuses, as before
        assert!(sweep("F1", &p, &[PathSeg::Line { a: Vec3::ZERO, b: Vec3::new(5.0, 50.0, 0.0) }], 0.0).is_err());
        // a rectangle along the same nearly normal line: four planes and the caps
        let sq = ProfileLoop::new(
            [(0.0, 0.0), (4.0, 0.0), (4.0, 3.0), (0.0, 3.0)].iter().enumerate().map(|(i, &(x, y))| {
                let (x2, y2) = [(4.0, 0.0), (4.0, 3.0), (0.0, 3.0), (0.0, 0.0)][i];
                ProfileSeg::line(&format!("e{}", i + 1), Vec2::new(x, y), Vec2::new(x2, y2))
            }).collect(),
        );
        let p = Profile::new(top(), vec![ProfileRegion { outer: sq, holes: vec![] }]);
        let body = sweep("F1", &p, &[PathSeg::Line { a: Vec3::ZERO, b: Vec3::new(2e-10, 20.0, 0.0) }], 0.0).unwrap();
        assert!(body.face_ids().all(|f| body.face(f).surface.kind() == "plane"));
    }

    /// A tube along a line, a tangent arc and a line whose joints are tangent only up to the solver's round-off: every straight
    /// piece is a cylinder and the bend a torus.
    #[test]
    fn a_tube_round_a_bend_keeps_its_straight_pieces_cylinders() {
        let circ = ProfileLoop::new(vec![ProfileSeg::circle("e1", Vec2::new(0.0, 0.0), 2.0)]);
        let p = Profile::new(top(), vec![ProfileRegion { outer: circ, holes: vec![] }]);
        // up the y axis to (0, 30, 0), a quarter turn of radius 10 about (10, 30, 0) round z, then along +x
        let fr = Frame { o: Vec3::new(10.0, 30.0, 0.0), x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
        let pi = std::f64::consts::PI;
        let path = [
            PathSeg::Line { a: Vec3::ZERO, b: Vec3::new(-1e-11, 30.0, 0.0) },
            PathSeg::Arc { frame: fr, r: 10.0, a0: pi, a1: pi / 2.0 },
            PathSeg::Line { a: Vec3::new(10.0, 40.0, 0.0), b: Vec3::new(40.0, 40.0 + 2e-11, 0.0) },
        ];
        let body = sweep("F1", &p, &path, 0.0).unwrap();
        assert!(check(&body, 1e-6).is_empty(), "{:?}", check(&body, 1e-6));
        let kinds: Vec<_> = body.face_ids().map(|f| body.face(f).surface.kind()).collect();
        assert!(!kinds.iter().any(|k| *k != "cylinder" && *k != "torus" && *k != "plane"), "{kinds:?}");
        assert_eq!(kinds.iter().filter(|k| **k == "cylinder").count(), 2, "{kinds:?}");
    }

    #[test]
    fn helix_trapezoid_matches_oracle() {
        // oracle (3 revolutions, pitch 2, r 4): faces S.e5..S.e8, C0, C1
        let b = sweep("F4", &trap(), &helix_path(3.0, false), 0.0).unwrap();
        assert!(check(&b, 1e-6).is_empty(), "{:?}", check(&b, 1e-6));
        let ids: Vec<_> = b.face_ids().map(|f| b.face_id_str(f)).collect();
        assert_eq!(ids, ["F4.S.e5", "F4.S.e6", "F4.S.e7", "F4.S.e8", "F4.C0", "F4.C1"]);
        let kinds: Vec<_> = b.face_ids().map(|f| b.face(f).surface.kind()).collect();
        assert_eq!(kinds, ["spline", "cylinder", "spline", "cylinder", "plane", "plane"]);
    }

    #[test]
    fn orbit_accuracy() {
        let sc = Screw { o: Vec3::ZERO, a: Vec3::Z, angle: 3.0 * std::f64::consts::TAU, rise: 6.0 };
        let p = Vec3::new(4.5, 0.0, 0.3);
        for (deg, per_rev) in [(3usize, 48.0), (5, 16.0), (5, 24.0), (5, 32.0), (5, 48.0), (7, 16.0), (7, 24.0)] {
            let n = (per_rev * 3.0) as usize;
            let phis: Vec<f64> = (0..=n).map(|i| sc.angle * i as f64 / n as f64).collect();
            let c = orbit_deg(&sc, p, &phis, deg).unwrap();
            let mut worst: f64 = 0.0;
            for k in 0..=4000 {
                let u = sc.angle * k as f64 / 4000.0;
                worst = worst.max(c.eval(u).dist(sc.pt(u, p)));
            }
            eprintln!("deg {deg} per_rev {per_rev}: max deviation {worst:e}");
        }
    }

    fn vol(b: &Body) -> f64 {
        ck_topo::mass::mass_props(b).volume
    }

    /// A circle profile in the meridian plane swept `revs` turns: a long spline face with a curved
    /// (multi-span) section, the shape of a coil spring.
    fn coil(revs: f64) -> Body {
        let fr = Frame { o: Vec3::new(30.0, 0.0, 0.0), x: Vec3::X, y: Vec3::Z, z: -Vec3::Y };
        let c = ProfileLoop::new(vec![ProfileSeg::circle("c", Vec2::ZERO, 2.0)]);
        let prof = Profile::new(fr, vec![ProfileRegion { outer: c, holes: vec![] }]);
        let h = HelixParams { pitch: 7.0, revolutions: revs, ..Default::default() };
        let path = vec![PathSeg::Helix { h: helix(&Frame::identity(), Vec3::ZERO, 30.0, &h).unwrap(), rev: false }];
        sweep("F1", &prof, &path, 0.0).expect("coil sweep")
    }

    #[test]
    fn long_spline_face_integrals_use_exact_rules() {
        // the polynomial-degree Gauss rules (one panel per span, 5 points across the section)
        // must reproduce the generic composite rule on every face
        let b = coil(6.0);
        let r = ck_topo::mass::ref_point_of(&b);
        for f in b.face_ids() {
            let g = ck_topo::mass::face_integral::<1>(&b, f, 1, &|p, n| [(p - r).dot(n) / 3.0])[0];
            let e = ck_topo::mass::face_integral_poly::<1>(&b, f, 1, &|p, n| [(p - r).dot(n) / 3.0])[0];
            assert!((g - e).abs() <= 1e-9 * g.abs().max(1.0), "{} {g} vs {e}", b.face_id_str(f));
        }
        // closed form: A * 2 pi R * N
        let want = std::f64::consts::PI * 4.0 * std::f64::consts::TAU * 30.0 * 6.0;
        assert!((vol(&b) - want).abs() / want < 3e-5, "{} vs {want}", vol(&b));
    }

    #[test]
    fn twist_extrude_keeps_volume_and_names() {
        let rect = ProfileLoop::new(
            [(0.0, 0.0), (40.0, 0.0), (40.0, 20.0), (0.0, 20.0)]
                .iter()
                .enumerate()
                .map(|(i, &(x, y))| {
                    let (x2, y2) = [(40.0, 0.0), (40.0, 20.0), (0.0, 20.0), (0.0, 0.0)][i];
                    ProfileSeg::line(&format!("e{}", i + 1), Vec2::new(x, y), Vec2::new(x2, y2))
                })
                .collect(),
        );
        let circ = |tag: &str, c: Vec2, r: f64| ProfileLoop::new(vec![ProfileSeg::circle(tag, c, r)]);
        let cases = [
            (Profile::new(top(), vec![ProfileRegion { outer: rect, holes: vec![] }]), 8000.0),
            (
                Profile::new(
                    top(),
                    vec![ProfileRegion { outer: circ("e7", Vec2::new(5.0, 3.0), 10.0), holes: vec![ProfileLoop::new(vec![ProfileSeg::circle("e8", Vec2::new(8.0, 5.0), 3.0).reversed()])] }],
                ),
                std::f64::consts::PI * 91.0 * 10.0,
            ),
        ];
        for (p, want) in &cases {
            for deg in [90.0f64, -200.0, 471.6] {
                let b = twist_extrude("F2", p, ExtrudeOpts::blind(10.0), deg.to_radians(), Vec2::ZERO).unwrap();
                assert!(check(&b, 1e-6).is_empty(), "{deg}: {:?}", check(&b, 1e-6));
                assert!((vol(&b) - want).abs() < 1e-4 * want, "{deg}: {} vs {want}", vol(&b));
                let ids: Vec<_> = b.face_ids().map(|f| b.face_id_str(f)).collect();
                assert_eq!(&ids[..2], ["F2.C0", "F2.C1"], "{ids:?}");
                assert!(ids[2..].iter().all(|i| i.starts_with("F2.S.e")), "{ids:?}");
            }
        }
    }

    #[test]
    fn twisted_faces_have_exact_area_and_volume() {
        // one full turn of an off-axis circle (r = 10 at (5, 3), depth 10): the screw face area is
        // 2 pi * integral of |Su x Sv| over the circle = 2 * 819.1865011815 (Gauss-Legendre reference);
        // the area element has singularities close to the real axis, which needs the table nodes and the
        // adaptive cap integration
        let circ = |tag: &str, c: Vec2, r: f64| ProfileLoop::new(vec![ProfileSeg::circle(tag, c, r)]);
        let p = Profile::new(top(), vec![ProfileRegion { outer: circ("e7", Vec2::new(5.0, 3.0), 10.0), holes: vec![] }]);
        let b = twist_extrude("F2", &p, ExtrudeOpts::blind(10.0), std::f64::consts::TAU, Vec2::ZERO).unwrap();
        let mut side = 0.0;
        for f in b.face_ids() {
            if matches!(b.face(f).surface, ck_geom::surface::Surface::Screw { .. }) {
                side += ck_topo::mass::face_integral::<1>(&b, f, 1, &|_, n| [n.len()])[0].abs();
            }
        }
        assert!((side - 1638.3730023632).abs() < 2e-7, "{side}");
        assert!((vol(&b) - std::f64::consts::PI * 100.0 * 10.0).abs() < 1e-8, "{}", vol(&b));
    }

    #[test]
    fn twist_of_circle_about_its_axis_is_a_cylinder() {
        let l = ProfileLoop::new(vec![ProfileSeg::circle("e1", Vec2::ZERO, 5.0)]);
        let p = Profile::new(top(), vec![ProfileRegion { outer: l, holes: vec![] }]);
        let b = twist_extrude("F2", &p, ExtrudeOpts::mid(8.0), 1.0, Vec2::ZERO).unwrap();
        let ids: Vec<_> = b.face_ids().map(|f| b.face_id_str(f)).collect();
        assert_eq!(ids, ["F2.C0", "F2.C1", "F2.S.e1"]);
        assert_eq!(b.face(b.face_ids().nth(2).unwrap()).surface.kind(), "cylinder");
        assert!(check(&b, 1e-6).is_empty());
        assert!((vol(&b) - std::f64::consts::PI * 25.0 * 8.0).abs() < 1e-6);
    }

    #[test]
    fn profile_not_normal() {
        let l = ProfileLoop::new(vec![
            ProfileSeg::line("e1", Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)),
            ProfileSeg::line("e2", Vec2::new(1.0, 0.0), Vec2::new(1.0, 1.0)),
            ProfileSeg::line("e3", Vec2::new(1.0, 1.0), Vec2::new(0.0, 1.0)),
            ProfileSeg::line("e4", Vec2::new(0.0, 1.0), Vec2::new(0.0, 0.0)),
        ]);
        let p = Profile::new(Frame::identity(), vec![ProfileRegion { outer: l, holes: vec![] }]);
        let path = [PathSeg::Line { a: Vec3::ZERO, b: Vec3::new(0.0, 20.0, 0.0) }];
        assert_eq!(sweep("F4", &p, &path, 0.0).unwrap_err(), PROFILE_NOT_NORMAL);
    }

    /// Groove (swept trapezoid, `REVS` turns of pitch 2, r 4) cut into a solid
    /// shank cylinder r 4.0 spanning z in [ZLO, ZHI]: `ZLO=-10 ZHI=8` keeps the
    /// whole groove inside (a pocket), `ZHI=3` lets it run out of the top end.
    /// `SSDBG=1` prints the boolean's phases and open edges.
    #[test]
    #[ignore = "diagnostic: prints timings/open edges, no assertion; run by hand"]
    fn screw_cut_shank() {
        use crate::boolean::{boolean, Op};
        use ck_topo::make::extrude;
        let env = |k: &str, d: f64| std::env::var(k).ok().and_then(|s| s.parse().ok()).unwrap_or(d);
        let circ = |tag: &str, r: f64| ProfileLoop::new(vec![ProfileSeg::circle(tag, Vec2::ZERO, r)]);
        let prof = Profile::new(Frame::identity(), vec![ProfileRegion { outer: circ("e1", 4.0), holes: vec![] }]);
        let (zlo, zhi) = (env("ZLO", -10.0), env("ZHI", 8.0));
        let shank = extrude("F2", &prof, ExtrudeOpts { s0: zlo, s1: zhi, dir: None, draft: 0.0 }).unwrap();
        let tool = sweep("F13", &trap(), &helix_path(env("REVS", 3.0), false), 0.0).unwrap();
        let t = std::time::Instant::now();
        let r = boolean(&shank, &tool, Op::Cut, 1e-6);
        eprintln!("cut {:?} in {:?}", r.as_ref().map(|o| o.body.num_faces()), t.elapsed());
        if let Ok(o) = r {
            eprintln!("issues {:?}", check(&o.body, 1e-6));
            let (v0, v1) = (ck_topo::mass::mass_props(&shank).volume, ck_topo::mass::mass_props(&o.body).volume);
            let mut tot = ck_geom::Vec3::ZERO;
            for f in o.body.face_ids() {
                let a = ck_topo::mass::face_integral::<3>(&o.body, f, 1, &|_, n| [n.x, n.y, n.z]);
                let ar = ck_topo::mass::face_integral::<1>(&o.body, f, 1, &|_, n| [n.len()])[0];
                let v = ck_geom::Vec3::new(a[0], a[1], a[2]);
                tot = tot + v;
                eprintln!("face {} {} area {:.4} vecarea {:?}", o.body.face_id_str(f), o.body.face(f).surface.kind(), ar, v);
            }
            eprintln!("sum vecarea {:?}", tot);
            eprintln!("volume {v0:.4} -> {v1:.4} (removed {:.4}); tool {:.4}", v0 - v1, ck_topo::mass::mass_props(&tool).volume);
        }
    }

    /// Point classification against a multi-turn screw tool along the line
    /// x = -4 (the groove is centred on z = 1, 3, 5 ...).
    #[test]
    #[ignore = "diagnostic: prints timings/open edges, no assertion; run by hand"]
    fn screw_tool_classify() {
        use crate::boolean::classify::Solid;
        let tool = sweep("F13", &trap(), &helix_path(4.0, false), 0.0).unwrap();
        let t = std::time::Instant::now();
        let solid = Solid::new(&tool, 1e-6);
        eprintln!("solid built in {:?}", t.elapsed());
        for i in 0..=70 {
            let z = 0.1 * i as f64;
            let t = std::time::Instant::now();
            let c = solid.classify(Vec3::new(-4.0, 0.01, z), Vec3::new(-1.0, 0.0, 0.0));
            eprintln!("z {z:.1} {c:?} {:?}", t.elapsed());
        }
    }

    #[test]
    #[ignore = "diagnostic: prints timings/open edges, no assertion; run by hand"]
    fn screw_tool_rays() {
        use crate::boolean::classify::point_in_face;
        let tool = sweep("F13", &trap(), &helix_path(4.0, false), 0.0).unwrap();
        let q = Vec3::new(-4.0, 0.01, 2.3);
        let d = Vec3::new(0.5773502691896258, 0.6123724356957945, 0.5400617248673217);
        for f in tool.face_ids() {
            let s = &tool.face(f).surface;
            let ts = crate::intersect::cs::line_params(q, d, s, 1e-6);
            let mut ts = ts.unwrap_or_default();
            ts.sort_by(|a, b| a.partial_cmp(b).unwrap());
            let inf: Vec<_> = ts.iter().filter(|&&t| t > 0.0).map(|&t| (format!("{t:.4}"), format!("{:?}", point_in_face(&tool, f, q + d * t, 1e-6)))).collect();
            eprintln!("face {} {} roots(t>0) {:?}", tool.face_id_str(f), s.kind(), inf);
        }
    }

    /// Diagnostic (slow, run with `REVS=0.25 cargo test -p ck-ops --profile fast
    /// cut_timing -- --ignored --nocapture`): groove swept into a bored tube.
    /// Currently `booleanFailed`; prints the SSI timings and the open edges of
    /// the assembled result (see the guard in ck-model features/sweep.rs).
    #[test]
    #[ignore = "known failure: the screw cut returns booleanFailed; prints SSI timings and open edges"]
    fn cut_timing() {
        use crate::boolean::{boolean, Op};
        use ck_topo::make::extrude;
        let circ = |tag: &str, r: f64| ProfileLoop::new(vec![ProfileSeg::circle(tag, Vec2::ZERO, r)]);
        let prof = Profile::new(Frame::identity(), vec![ProfileRegion { outer: circ("e1", 6.0), holes: vec![circ("e2", 3.4)] }]);
        let tube = extrude("F11", &prof, ExtrudeOpts::blind(8.0)).unwrap();
        let revs: f64 = std::env::var("REVS").ok().and_then(|s| s.parse().ok()).unwrap_or(0.25);
        let tool = sweep("F4", &trap(), &helix_path(revs, false), 0.0).unwrap();
        // SSI of every tool face with the bore
        let bore = tube.face_ids().map(|f| tube.face(f).surface.clone()).find(|s| matches!(s, Surface::Cylinder { r, .. } if (*r - 3.4).abs() < 1e-9)).unwrap();
        let (lo, hi) = tool.bbox();
        for f in tool.face_ids() {
            let t = std::time::Instant::now();
            let r = crate::intersect::ss::intersect(&tool.face(f).surface, &bore, Some(crate::intersect::ss::Bounds { lo, hi }), 1e-6);
            eprintln!("ssi {} -> {} in {:?}", tool.face_id_str(f), r.curves().len(), t.elapsed());
        }
        let t = std::time::Instant::now();
        let r = boolean(&tube, &tool, Op::Cut, 1e-6);
        eprintln!("cut {:?} in {:?}", r.as_ref().map(|o| o.body.num_faces()), t.elapsed());
        if r.is_err() {
            use crate::boolean::{assemble, imprint};
            let a1 = crate::boolean::apply::relocate_seams(&tube, &tool, crate::boolean::classify::Class::In, 1e-6);
            let b1 = crate::boolean::apply::relocate_seams(&tool, &tube, crate::boolean::classify::Class::Out, 1e-6);
            let arr = imprint::imprint(&a1, &b1, 1e-6);
            eprintln!("imprint: interacting {}", arr.interacting_pairs);
            match assemble::select(&arr, [&a1, &b1], Op::Cut) {
                Err(e) => eprintln!("select failed: {e}"),
                Ok(faces) => {
                    let body = assemble::build(&arr, &faces);
                    eprintln!("built {} faces; issues {:?}", body.num_faces(), check(&body, 1e-6));
                    for e in body.edge_ids() {
                        let ed = body.edge(e);
                        let fs: Vec<_> = body.edge_faces(e).iter().map(|&f| body.face_id_str(f)).collect();
                        let kind = match &ed.curve {
                            Curve::Line { .. } => "line",
                            Curve::Circle { .. } => "circle",
                            Curve::BSpline(_) => "bspline",
                            _ => "other",
                        };
                        eprintln!(
                            "  e{} {} t[{:.4},{:.4}] {:?} -> {:?} faces {:?} coedges {}",
                            e.idx(),
                            kind,
                            ed.t0,
                            ed.t1,
                            body.vertex(ed.v0).p,
                            body.vertex(ed.v1).p,
                            fs,
                            body.edge_coedges(e).len()
                        );
                    }
                }
            }
        }
    }
}

// ------------------------------------------------------- multi-piece paths

fn motion_xf(m: Motion) -> Xform {
    match m {
        Motion::Translate(v) => Xform::translation(v),
        Motion::Screw { o, a, angle, rise } => Screw { o, a, angle, rise }.xf(angle),
    }
}

/// Largest distance between sampled profile points (an upper bound for any
/// chord of the section).
fn profile_extent(p: &Profile) -> f64 {
    let mut pts: Vec<Vec2> = vec![];
    for r in &p.regions {
        for l in r.loops() {
            for g in &l.segs {
                pts.extend(g.curve.sample(g.t0.min(g.t1), g.t0.max(g.t1), 12));
            }
        }
    }
    let mut d: f64 = 0.0;
    for a in &pts {
        for b in &pts {
            d = d.max(a.dist(*b));
        }
    }
    d
}

/// Unit end direction of a piece.
fn end_dir(s: &PathSeg) -> Option<Vec3> {
    s.reversed().start_dir().map(|d| -d)
}

/// Big block on one side of the plane through `p` with normal `m`
/// (`positive`: the side `m` points to).
fn half_space(p: Vec3, m: Vec3, positive: bool, h: f64) -> Result<Body, String> {
    let x = if m.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let x = (x - m * x.dot(m)).normalize();
    let frame = Frame { o: p, x, y: m.cross(x), z: m };
    let c = [Vec2::new(-h, -h), Vec2::new(h, -h), Vec2::new(h, h), Vec2::new(-h, h)];
    let lp = ProfileLoop::new((0..4).map(|i| ProfileSeg::line("h", c[i], c[(i + 1) % 4])).collect());
    let prof = Profile::new(frame, vec![ProfileRegion { outer: lp, holes: vec![] }]);
    let (s0, s1) = if positive { (0.0, h) } else { (-h, 0.0) };
    extrude("H", &prof, ExtrudeOpts { s0, s1, dir: None, draft: 0.0 })
}

/// Sweep along a path that is not one rigid motion: every piece is swept
/// separately (the section carried along by the previous pieces), the pieces
/// are united. Tangent joints (G1) meet in coincident caps; corner joints
/// between straight pieces are mitred: both pieces are overshot and clipped
/// by the bisector plane. Side faces keep the profile entity tag with a
/// `~k` piece number (`F3.S.e1~2` = entity `e1` on the 2nd piece); the first
/// cap stays `C0`, the last `C1`, interior caps disappear in the union.
///
/// The pieces need not lie in one plane (a `sketch3d` chain: a tube bent in space). Each piece carries the section by
/// its own rigid motion: a translation along a line, a rotation about an arc's own axis (the normal of the arc's plane).
/// That is the rotation-minimizing frame of the chain: along a line the frame does not turn; along a circle arc the
/// rotation-minimizing frame turns only about the binormal (a planar curve has no torsion), which is exactly the
/// rotation about the arc's axis; and at a tangent joint the section's plane is already square to the next piece, so no
/// turn about the tangent is ever added. A round section therefore gives straight cylinders and torus pieces, and any
/// section keeps its orientation relative to the path (no twist), as in the planar case.
///
/// The body is returned only when its volume equals the sum of the piece volumes worked out from the section and the
/// path alone (Pappus: a line piece sweeps area times the run of the section's centroid between its end planes, an arc
/// the flux of its rotation through the section). Where it does not and two pieces that are not neighbours come closer
/// than the section is wide, the path runs into itself and the sweep is refused with that reason.
fn sweep_pieces(feature: &str, profile: &Profile, path: &[PathSeg], twist: f64, join_tol: f64) -> Result<Body, String> {
    if twist != 0.0 {
        return Err("notImplemented;what=twisted sweep along a multi-piece path".to_string());
    }
    if profile.regions.len() != 1 {
        return Err("notImplemented;what=multi-region profile swept along a multi-piece path".to_string());
    }
    let n = path.len();
    let kinds = path_kinds(path);
    if let Some(i) = path.iter().position(|s| matches!(s, PathSeg::Helix { .. } | PathSeg::Spline { .. })) {
        return Err(path_problem(
            PATH_INVALID,
            &format!("a path of {n} pieces can hold lines and arcs only; piece {i} is a {} and cannot be joined to other pieces", kinds[i]),
            "draw the whole path as one spline (or one helix), or replace this piece by lines and arcs",
            Some(i),
            Some(path[i].start()),
            &kinds,
        ));
    }
    let ext = profile_extent(profile);
    // joint i joins piece i and i + 1: None = tangent, Some(turn angle) = mitre
    let mut joints: Vec<Option<f64>> = vec![];
    for i in 0..n.saturating_sub(1) {
        let zero = |k: usize| path_problem(PATH_INVALID, &format!("piece {k} ({}) has zero length", kinds[k]), "remove the zero-length piece or move its end points apart", Some(k), Some(path[k].start()), &kinds);
        let (d1, d2) = (end_dir(&path[i]).ok_or_else(|| zero(i))?, path[i + 1].start_dir().ok_or_else(|| zero(i + 1))?);
        let gap = path[i].end().dist(path[i + 1].start());
        if gap > join_tol {
            return Err(path_problem(
                PATH_INVALID,
                &format!("pieces {i} ({}) and {} ({}) do not meet: their ends are {gap:.6} mm apart (the sweep accepts {join_tol:.0e} mm)", kinds[i], i + 1, kinds[i + 1]),
                "move the end points together, or join the pieces with a compositeCurve whose gapTolerance covers the gap and sweep along that",
                Some(i),
                Some(path[i].end()),
                &kinds,
            ));
        }
        let c = d1.dot(d2).clamp(-1.0, 1.0);
        if c > 1.0 - 1e-9 {
            joints.push(None);
        } else {
            let th = c.acos();
            let deg = th.to_degrees();
            let line_line = matches!(path[i], PathSeg::Line { .. }) && matches!(path[i + 1], PathSeg::Line { .. });
            if !line_line {
                return Err(path_problem(
                    "notImplemented",
                    &format!(
                        "joint {i} between a {} and a {} is a corner (the path turns {deg:.1} deg there); a corner is swept only between two lines, any other joint must be tangent",
                        kinds[i], kinds[i + 1]
                    ),
                    "make the joint tangent (add a tangent constraint, or round the corner with an arc tangent to both pieces), or make both pieces lines",
                    Some(i),
                    Some(path[i].end()),
                    &kinds,
                ));
            }
            if th > 2.9 {
                return Err(path_problem(
                    PATH_INVALID,
                    &format!("joint {i} between two lines turns {deg:.1} deg, back on itself (the mitre limit is 166 deg)"),
                    "open the corner to under 166 deg, or split the path at that point",
                    Some(i),
                    Some(path[i].end()),
                    &kinds,
                ));
            }
            joints.push(Some(th));
        }
    }
    // the independent check: the volume each piece sweeps, from the section and the path alone (Pappus, below)
    let (area, mx, my) = section_moments(profile);
    if !(area > 0.0) {
        return Err(FAILED.into());
    }
    let reach = section_points(&profile.frame, profile).iter().map(|p| p.dist(path[0].start())).fold(0.0, f64::max);
    let mut want = 0.0;
    let mut fr = profile.frame;
    let mut acc: Option<Body> = None;
    for (i, seg) in path.iter().enumerate() {
        let m_start = i > 0 && joints[i - 1].is_some();
        let m_end = i + 1 < n && joints[i].is_some();
        let exact = path_motion(std::slice::from_ref(seg)).ok_or(PATH_INVALID)?;
        let motion = snap_arc_axis(&fr, exact);
        want += match (seg, exact) {
            // a prism: every line of the section runs from the start plane (the section, or the mitre plane) to the end
            // plane; that run is affine across the section, so the volume is the area times the run of the centroid
            (PathSeg::Line { a, b }, _) => {
                let d = (*b - *a).normalize();
                let len = a.dist(*b);
                let m_s = m_start.then(|| (end_dir(&path[i - 1]).unwrap() + d).normalize());
                let m_e = m_end.then(|| (d + path[i + 1].start_dir().unwrap()).normalize());
                let run = |p: Vec3| m_e.map_or(len, |m| (*b - p).dot(m) / d.dot(m)) - m_s.map_or(0.0, |m| (*a - p).dot(m) / d.dot(m));
                if section_points(&fr, profile).into_iter().any(|p| run(p) <= 0.0) {
                    return Err(path_problem(
                        PATH_INVALID,
                        &format!("piece {i} (a line {len:.4} mm long) is too short for the mitred corners at its ends: the two mitre planes cross inside the profile"),
                        "make the line longer, open the corners, or round them with arcs tangent to both lines",
                        Some(i),
                        Some(seg.start()),
                        &kinds,
                    ));
                }
                area * d.dot(fr.z).abs() * run(fr.o + fr.x * (mx / area) + fr.y * (my / area))
            }
            // a rotation about the arc's own axis: the flux of its velocity through the section (screw Pappus, rise 0)
            (_, Motion::Screw { o, a, angle, rise }) => screw_volume(&Profile::new(fr, profile.regions.clone()), o, a, angle, rise),
            _ => return Err(PATH_INVALID.into()),
        };
        // mitred ends: overshoot (straight pieces only, checked above)
        let e_s = if m_start { ext * ((joints[i - 1].unwrap() / 2.0).tan() + 0.5) } else { 0.0 };
        let e_e = if m_end { ext * ((joints[i].unwrap() / 2.0).tan() + 0.5) } else { 0.0 };
        let mut body = if m_start || m_end {
            let PathSeg::Line { a, b } = seg else { unreachable!() };
            let d = (*b - *a).normalize();
            let pf = Profile::new(Frame { o: fr.o - d * e_s, ..fr }, profile.regions.clone());
            sweep_motion(feature, &pf, Motion::Translate(*b - *a + d * (e_s + e_e)))?
        } else {
            sweep_motion(feature, &Profile::new(fr, profile.regions.clone()), motion)?
        };
        let h = 4.0 * (ext + e_s + e_e + seg_len(seg));
        if m_start {
            let (d1, d2) = (end_dir(&path[i - 1]).unwrap(), seg.start_dir().unwrap());
            let m = (d1 + d2).normalize();
            body = boolean(&body, &half_space(seg.start(), m, true, h)?, Op::Intersect, 1e-6)?.body;
        }
        if m_end {
            let (d1, d2) = (end_dir(seg).unwrap(), path[i + 1].start_dir().unwrap());
            let m = (d1 + d2).normalize();
            body = boolean(&body, &half_space(seg.end(), m, false, h)?, Op::Intersect, 1e-6)?.body;
        }
        for f in body.faces.iter_mut() {
            if matches!(f.name.role, ck_topo::body::Role::Side(_)) && f.name.region.is_none() {
                f.name.region = Some(i as u32 + 1);
            }
        }
        acc = Some(match acc {
            None => body,
            Some(a) => boolean(&a, &body, Op::Union, 1e-6).map_err(|_| bend_meets_axis(path, reach).or_else(|| self_contact(path, reach)).unwrap_or_else(|| "the pieces did not unite".to_string()))?.body,
        });
        // carry the section to the end of the piece (and round the corner)
        let x = motion_xf(motion);
        fr = rot_frame(&x, &fr);
        if let (true, Some(th)) = (m_end, joints.get(i).copied().flatten()) {
            let (d1, d2) = (end_dir(seg).unwrap(), path[i + 1].start_dir().unwrap());
            let axis = d1.cross(d2).normalize();
            let mut r = rotation(seg.end(), axis, th);
            if r.apply_vec(d1).dist(d2) > 1e-6 {
                r = rotation(seg.end(), axis, -th);
            }
            fr = rot_frame(&r, &fr);
        }
    }
    let body = acc.ok_or_else(|| PATH_INVALID.to_string())?;
    // the body is returned only when its volume is the sum of the piece volumes: an overlap of two pieces (the path
    // running into itself), a lost or doubled piece in the union, or a wrong face all show here
    let got = ck_topo::mass::mass_props(&body).volume.abs();
    let tol = if body.face_ids().any(|f| matches!(body.face(f).surface, Surface::BSpline(_))) { SCREW_VOL_TOL } else { PIECES_VOL_TOL };
    if !(want > 0.0) || !((got - want).abs() <= tol * want) {
        if let Some(why) = bend_meets_axis(path, reach).or_else(|| self_contact(path, reach)) {
            return Err(why);
        }
        return Err(path_problem(
            FAILED,
            &format!("the swept body's volume {got:.6} does not match the volume the profile sweeps along the {n} pieces ({want:.6}, area times the distance its centroid travels), so the body is not trusted"),
            "report this case; meanwhile split the sweep into shorter pieces",
            None,
            None,
            &kinds,
        ));
    }
    Ok(body)
}

/// Relative gap allowed between a multi-piece sweep built of exact faces (planes, cylinders, tori) and the sum of its
/// piece volumes.
const PIECES_VOL_TOL: f64 = 1e-6;
/// An arc's axis this far (sine of the angle) off the carried section's plane counts as in it, see [`snap_arc_axis`].
const ARC_SNAP: f64 = 1e-6;

/// An arc piece whose axis is off the carried section's plane by round-off only (a joint tangent to 1e-7 rad: path points
/// written to 1e-6 mm) is turned about its axis as moved into that plane, so the piece is an exact revolve (a torus piece)
/// rather than an interpolated screw. The arc moves by under `ARC_SNAP` times its radius. Other motions are unchanged.
fn snap_arc_axis(fr: &Frame, m: Motion) -> Motion {
    let Motion::Screw { o, a, angle, rise } = m else { return m };
    let (off, dz) = (fr.z.dot(a), fr.z.dot(o - fr.o));
    if rise != 0.0 || off.abs() <= TOL || off.abs() > ARC_SNAP || dz.abs() > 1e-6 {
        return m;
    }
    match (a - fr.z * off).try_normalize() {
        Some(a) => Motion::Screw { o: o - fr.z * dz, a, angle, rise },
        None => m,
    }
}

/// Boundary samples of the profile's section placed on `fr` (world).
fn section_points(fr: &Frame, profile: &Profile) -> Vec<Vec3> {
    let mut out = vec![];
    for r in &profile.regions {
        for l in r.loops() {
            for g in &l.segs {
                out.extend(g.curve.sample(g.t0.min(g.t1), g.t0.max(g.t1), 24).into_iter().map(|p| fr.o + fr.x * p.x + fr.y * p.y));
            }
        }
    }
    out
}

/// Point of a line or arc piece at the fraction `s` of the way.
fn piece_point(s: &PathSeg, t: f64) -> Vec3 {
    match s {
        PathSeg::Line { a, b } => *a + (*b - *a) * t,
        PathSeg::Arc { frame, r, a0, a1 } => arc_pt(frame, *r, a0 + (a1 - a0) * t),
        _ => s.start(),
    }
}

/// A bend no wider than the profile reaches from the path (`reach`): the inside of the bend meets the bend's axis, so the
/// body pinches to a point there (a radius equal to the reach: a disc swept round a bend of its own radius) or folds.
/// The reason a multi-piece sweep that failed its checks gives first, when it applies.
fn bend_meets_axis(path: &[PathSeg], reach: f64) -> Option<String> {
    let kinds = path_kinds(path);
    for (i, s) in path.iter().enumerate() {
        if let PathSeg::Arc { frame, r, .. } = s {
            if *r <= reach * (1.0 + 1e-9) + 1e-9 {
                return Some(path_problem(
                    PATH_INVALID,
                    &format!("the bend of piece {i} has a radius of {r:.4} mm, no more than the profile reaches from the path ({reach:.4} mm): the inside of the bend closes onto the bend's axis, so the body would pinch to a point there"),
                    "use a bend radius larger than the profile reaches from the path, or a smaller profile",
                    Some(i),
                    Some(frame.o),
                    &kinds,
                ));
            }
        }
    }
    None
}

/// Where two pieces that are not neighbours come closer than the swept section is wide (`reach`: the farthest the
/// section reaches from the path), the reason the body runs into itself; None when they stay apart.
fn self_contact(path: &[PathSeg], reach: f64) -> Option<String> {
    const K: usize = 64;
    let pts: Vec<Vec<Vec3>> = path.iter().map(|s| (0..=K).map(|k| piece_point(s, k as f64 / K as f64)).collect()).collect();
    let mut best: Option<(f64, usize, usize, Vec3)> = None;
    for i in 0..path.len() {
        for j in i + 2..path.len() {
            for p in &pts[i] {
                for q in &pts[j] {
                    let d = p.dist(*q);
                    if best.is_none_or(|b| d < b.0) {
                        best = Some((d, i, j, (*p + *q) * 0.5));
                    }
                }
            }
        }
    }
    let (d, i, j, at) = best.filter(|b| b.0 < 2.0 * reach)?;
    let kinds = path_kinds(path);
    Some(path_problem(
        PATH_INVALID,
        &format!(
            "the path passes {d:.4} mm from itself between piece {i} ({}) and piece {j} ({}), less than the swept profile is wide ({:.4} mm), so the body would run into itself",
            kinds[i],
            kinds[j],
            2.0 * reach
        ),
        "move those parts of the path apart (at least the profile's width between the centre lines) or use a smaller profile",
        Some(i),
        Some(at),
        &kinds,
    ))
}

fn seg_len(s: &PathSeg) -> f64 {
    match s {
        PathSeg::Line { a, b } => a.dist(*b),
        PathSeg::Arc { r, a0, a1, .. } => r * (a1 - a0).abs(),
        PathSeg::Helix { .. } => 0.0,
        PathSeg::Spline { sp, .. } => sp.length(),
    }
}

#[cfg(test)]
mod piece_tests {
    use super::*;
    use ck_topo::check::check;
    use ck_topo::mass::mass_props;
    use std::f64::consts::{FRAC_PI_2, PI};

    /// Section in the XY plane (normal +Z) at the origin.
    fn frame_z() -> Frame {
        Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, z: Vec3::Z }
    }
    fn circle(r: f64) -> Profile {
        let lp = ProfileLoop::new(vec![ProfileSeg::circle("e1", Vec2::new(0.0, 0.0), r)]);
        Profile::new(frame_z(), vec![ProfileRegion { outer: lp, holes: vec![] }])
    }
    fn square(h: f64) -> Profile {
        let c = [Vec2::new(-h, -h), Vec2::new(h, -h), Vec2::new(h, h), Vec2::new(-h, h)];
        let tags = ["e1", "e2", "e3", "e4"];
        let lp = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(tags[i], c[i], c[(i + 1) % 4])).collect());
        Profile::new(frame_z(), vec![ProfileRegion { outer: lp, holes: vec![] }])
    }
    fn line(a: [f64; 3], b: [f64; 3]) -> PathSeg {
        PathSeg::Line { a: Vec3::new(a[0], a[1], a[2]), b: Vec3::new(b[0], b[1], b[2]) }
    }

    /// line - quarter arc - line (tangent joints), in the XZ plane.
    fn elbow(l1: f64, ra: f64, l2: f64) -> Vec<PathSeg> {
        // up +Z, turn towards +X about the arc centre (ra, 0, l1)
        let fr = Frame { o: Vec3::new(ra, 0.0, l1), x: -Vec3::X, y: Vec3::Z, z: Vec3::Y };
        vec![
            line([0.0, 0.0, 0.0], [0.0, 0.0, l1]),
            PathSeg::Arc { frame: fr, r: ra, a0: 0.0, a1: FRAC_PI_2 },
            line([ra, 0.0, l1 + ra], [ra + l2, 0.0, l1 + ra]),
        ]
    }

    #[test]
    fn tangent_elbow_circle() {
        let (r, l1, ra, l2) = (2.0, 10.0, 6.0, 8.0);
        let b = sweep("F3", &circle(r), &elbow(l1, ra, l2), 0.0).unwrap();
        assert!(check(&b, 1e-6).is_empty(), "{:?}", check(&b, 1e-6));
        let want = PI * r * r * (l1 + l2 + ra * FRAC_PI_2);
        let v = mass_props(&b).volume;
        assert!((v - want).abs() < 1e-3 * want, "{v} vs {want}");
        let ids: Vec<_> = b.face_ids().map(|f| b.face_id_str(f)).collect();
        assert!(ids.contains(&"F3.S.e1~1".to_string()) && ids.contains(&"F3.S.e1~2".to_string()) && ids.contains(&"F3.S.e1~3".to_string()), "{ids:?}");
        assert!(ids.contains(&"F3.C0".to_string()) && ids.contains(&"F3.C1".to_string()), "{ids:?}");
        assert_eq!(ids.len(), 5, "{ids:?}");
    }

    #[test]
    fn tangent_elbow_square_reversed_path() {
        let (h, l1, ra, l2) = (1.5, 10.0, 6.0, 8.0);
        let rev: Vec<PathSeg> = elbow(l1, ra, l2).iter().rev().map(|s| s.reversed()).collect();
        let b = sweep("F3", &square(h), &rev, 0.0).unwrap();
        assert!(check(&b, 1e-6).is_empty(), "{:?}", check(&b, 1e-6));
        let want = 4.0 * h * h * (l1 + l2 + ra * FRAC_PI_2);
        let v = mass_props(&b).volume;
        assert!((v - want).abs() < 1e-3 * want, "{v} vs {want}");
    }

    #[test]
    fn mitre_corner_square() {
        // L path: up 10 then along +X 8, square section half-width h:
        // mitred volume = area * (centre-line length) (the inner/outer excess cancel)
        let h = 1.5;
        let path = vec![line([0.0, 0.0, 0.0], [0.0, 0.0, 10.0]), line([0.0, 0.0, 10.0], [8.0, 0.0, 10.0])];
        let b = sweep("F3", &square(h), &path, 0.0).unwrap();
        assert!(check(&b, 1e-6).is_empty(), "{:?}", check(&b, 1e-6));
        let want = 4.0 * h * h * 18.0;
        let v = mass_props(&b).volume;
        assert!((v - want).abs() < 1e-3 * want, "{v} vs {want}");
    }

    #[test]
    fn mitre_corner_circle_oblique() {
        let r = 1.0;
        let th = 2.2_f64; // heading change of the second leg
        let p1 = Vec3::new(0.0, 0.0, 10.0);
        let p2 = p1 + Vec3::new(th.sin(), 0.0, th.cos()) * 8.0;
        let path = vec![line([0.0, 0.0, 0.0], [0.0, 0.0, 10.0]), PathSeg::Line { a: p1, b: p2 }];
        let b = sweep("F3", &circle(r), &path, 0.0).unwrap();
        assert!(check(&b, 1e-6).is_empty(), "{:?}", check(&b, 1e-6));
        // mitred volume = pi r^2 (L1 + L2) (inner and outer wedges are equal for a symmetric mitre)
        let want = PI * r * r * 18.0;
        let v = mass_props(&b).volume;
        assert!((v - want).abs() < 2e-3 * want, "{v} vs {want}");
    }
}

#[cfg(test)]
mod spline_tests {
    use super::*;

    fn helix_spline(n: usize, turns: f64) -> SplinePath {
        let pts: Vec<Vec3> = (0..=n)
            .map(|i| {
                let th = std::f64::consts::TAU * turns * i as f64 / n as f64;
                Vec3::new(20.0 * th.cos(), 7.0 * th / std::f64::consts::TAU, -20.0 * th.sin())
            })
            .collect();
        SplinePath::new(&pts, None, None).unwrap()
    }

    /// Circle r=2 normal to the spline's start tangent.
    fn circle_profile(sp: &SplinePath, r: f64) -> Profile {
        let t = sp.d1(0.0).normalize();
        let x = Vec3::Y.cross(t).normalize();
        let fr = Frame { o: sp.eval(0.0), x, y: t.cross(x), z: t };
        let c = ProfileLoop::new(vec![ProfileSeg::circle("e1", Vec2::ZERO, r)]);
        Profile::new(fr, vec![ProfileRegion { outer: c, holes: vec![] }])
    }

    #[test]
    fn spline_rows_keep_the_section_normal() {
        let sp = helix_spline(24, 2.0);
        let prof = circle_profile(&sp, 2.0);
        let rows = spline_rows(&sp, false);
        let (mut w1, mut w2) = (0.0f64, 0.0f64);
        for (u, x) in &rows {
            let t = sp.d1(*u).normalize();
            for a in [0.0, 1.0, 2.5, 4.0] {
                let q = prof.frame.o + prof.frame.x * (2.0 * f64::cos(a)) + prof.frame.y * (2.0 * f64::sin(a));
                let m = x.apply_point(q) - sp.eval(*u);
                w1 = w1.max(m.dot(t).abs());
                w2 = w2.max((m.len() - 2.0).abs());
            }
        }
        assert!(w1 < 1e-9 && w2 < 1e-9, "{w1} {w2} rows {}", rows.len());
    }

    /// The row doubling meets its fit well short of its limit on a path of many cubic pieces (the tracks are
    /// interpolated piece by piece; through the meetings they converged at second order and ran to the limit, ~3600 rows
    /// for each half of a rope ring), and the rows land on every meeting of two pieces.
    #[test]
    fn spline_rows_fit_piece_by_piece() {
        for rev in [false, true] {
            let sp = helix_spline(24, 2.0);
            let (rows, knots) = spline_rows_fitted(&sp, rev, &circle_profile(&sp, 2.0)).unwrap();
            assert!(rows.len() <= 1024, "{} rows", rows.len());
            assert_eq!(knots.len(), rows.len() + DEG_U + 1);
            for &b in sp.breaks() {
                let u = if rev { sp.length() - b } else { b };
                assert!(rows.iter().any(|r| (r.0 - u).abs() < 1e-9), "no row at the meeting {u}");
            }
        }
    }

    #[test]
    fn spline_sweep_is_a_tube_of_the_right_volume() {
        let sp = helix_spline(24, 2.0);
        let b = sweep("F1", &circle_profile(&sp, 2.0), &[PathSeg::Spline { sp: Arc::new(sp.clone()), rev: false }], 0.0).unwrap();
        // every surface point is 2 from the path
        let mut worst: f64 = 0.0;
        for f in b.face_ids() {
            let Surface::BSpline(bs) = &b.face(f).surface else { continue };
            let ((u0, u1), (v0, v1)) = bs.domain();
            for i in 0..=60 {
                for j in 0..=8 {
                    let p = bs.eval(u0 + (u1 - u0) * i as f64 / 60.0, v0 + (v1 - v0) * j as f64 / 8.0);
                    let d = (0..=4000).map(|k| sp.eval(sp.length() * k as f64 / 4000.0).dist(p)).fold(f64::INFINITY, f64::min);
                    worst = worst.max((d - 2.0).abs());
                }
            }
        }
        assert!(worst < 5e-3, "tube radius deviates by {worst}");
        let v = ck_topo::mass::mass_props(&b).volume;
        let n = 4000;
        let l: f64 = (0..n).map(|i| sp.eval(sp.length() * i as f64 / n as f64).dist(sp.eval(sp.length() * (i + 1) as f64 / n as f64))).sum();
        let want = std::f64::consts::PI * 4.0 * l;
        assert!((v - want).abs() / want < 1e-3, "volume {v} vs A L {want}");
    }
}
