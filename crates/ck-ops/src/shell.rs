//! Shell (hollow) a solid: offset every face inward by the wall thickness
//! and cut the offset cavity out of the body.
//!
//! Semantics pinned by oracle probes (box, opened cap / side, thickness
//! too large, outward):
//! - result = body - cavity; the cavity is the body offset by -t on every
//!   kept face. An opened (removed) face is pushed OUTWARD instead, so the
//!   cavity runs out through it and the face survives as a rim ring
//!   (unsuffixed name; every other face is split `~1` outer / `~2` inner by
//!   the boolean).
//! - `outward`: the wall grows outside - base = body offset by +t (opened
//!   faces stay put), cavity = the original body.
//! - errors: t <= 0 -> invalidValue; an offset edge shrinking / reversing ->
//!   shellTooThick{detail}; opened face not planar -> shellUnsupported;
//!   offset errors (offsetUnsupported / offsetTooLarge) pass through; a
//!   boolean failure -> shellFailed.
//!
//! The original (shell.rs:156, 18 KB) builds an "opening prism" per opened
//! face and verifies flush openings by volume; this version gets the same
//! topology by overshooting the opened face instead.

use crate::boolean::{boolean, Op};
use crate::offset::{offset_body, OffsetError, OffsetLimit};
use ck_geom::surface::Surface;
use ck_geom::Vec3;
use ck_topo::body::{Body, FaceId};

pub use crate::shell_check::cavity_walls_hold;

/// The points the checked hole-tube construction (a hole's tube merged with a wall beside it) has classified on this thread:
/// a deterministic measure of its check's work, for tests that bound it without a clock.
pub fn hole_check_classifications() -> u64 {
    crate::shell_hole::check_classifications()
}

/// Of [`hole_check_classifications`], the points where the fast ray classifier disagreed with the closed form and the
/// nearest-feature classifier was asked for a second opinion.
pub fn hole_check_second_opinions() -> u64 {
    crate::shell_hole::check_second_opinions()
}

/// The curve and surface evaluations the second opinions of one hole-tube check may spend before it fails (plus the one
/// opinion that crosses the line).
pub const HOLE_CHECK_SECOND_OPINION_EVALS: u64 = crate::shell_hole::SECOND_OPINION_EVALS;

#[derive(Debug, Clone, PartialEq)]
pub struct ShellError {
    pub code: String,
    pub detail: Option<String>,
    /// For `shellTooThick` / `shellFailed`: the smallest radius (or gap) found and the thickness that would work.
    pub limit: Option<OffsetLimit>,
}

impl ShellError {
    fn code(c: &str) -> ShellError {
        ShellError { code: c.into(), detail: None, limit: None }
    }
    fn detail(c: &str, d: impl Into<String>) -> ShellError {
        ShellError { code: c.into(), detail: Some(d.into()), limit: None }
    }
}

fn from_offset(e: OffsetError) -> ShellError {
    if e.is_degenerate() {
        ShellError { code: "shellTooThick".into(), detail: e.detail, limit: e.limit }
    } else {
        ShellError { code: e.code.into(), detail: e.detail, limit: e.limit }
    }
}

/// Why a cavity cut failed, in numbers: the tightest curved face for this wall thickness.
/// `shellTooThick` with the radius and the thickness that would work when a face curves more
/// tightly than the wall is thick (the cavity folds over), else `shellFailed` saying that the
/// curvature is not the limit.
fn diagnose_cut_failure(body: &Body, is_open: &dyn Fn(FaceId) -> bool, t: f64, outward: bool, why: Option<&str>) -> ShellError {
    // parallel planar faces facing away from each other: the wall between them
    // must fit both thicknesses (one if a face of the pair is opened)
    if !outward {
        let planes: Vec<(FaceId, ck_geom::Vec3, ck_geom::Vec3)> = body
            .face_ids()
            .filter_map(|f| match &body.face(f).surface {
                Surface::Plane { frame } => Some((f, if body.face(f).sense { frame.z } else { -frame.z }, frame.o)),
                _ => None,
            })
            .collect();
        let mut narrow: Option<(f64, f64, String, String)> = None;
        for (i, &(f, nf, of)) in planes.iter().enumerate() {
            for &(g, ng, og) in &planes[i + 1..] {
                if nf.dot(ng) > -0.999 || (is_open(f) && is_open(g)) {
                    continue;
                }
                let gap = (of - og).dot(nf);
                let allowed = if is_open(f) || is_open(g) { gap } else { 0.5 * gap };
                if gap > 0.0 && t >= allowed * 0.999 && narrow.as_ref().map_or(true, |x| allowed < x.0) {
                    narrow = Some((allowed, gap, body.face_id_str(f), body.face_id_str(g)));
                }
            }
        }
        if let Some((allowed, gap, a, b)) = narrow {
            let limit = OffsetLimit { kind: "thin", min_radius: gap, max_thickness: (0.95 * allowed * 100.0).floor() / 100.0, face: Some(a.clone()) };
            let detail = format!("{a} and {b} are only {gap:.2} mm apart, too close for a wall of {t:.2} mm: use at most {:.2} mm", limit.max_thickness);
            return ShellError { code: "shellTooThick".into(), detail: Some(detail), limit: Some(limit) };
        }
    }
    let mut tightest: Option<(f64, String)> = None;
    for f in body.face_ids() {
        if is_open(f) {
            continue;
        }
        let face = body.face(f);
        // distance along the natural normal the cavity (inward) or the base (outward) moves
        let d = if outward { t } else { -t };
        let nat = if face.sense { d } else { -d };
        let r = match &face.surface {
            Surface::Cylinder { r, .. } | Surface::Sphere { r, .. } if nat < 0.0 => Some(*r),
            Surface::Torus { minor, .. } if nat < 0.0 => Some(*minor),
            Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Sphere { .. } | Surface::Torus { .. } | Surface::Cone { .. } => None,
            _ => crate::offset::face_min_radius(body, f, nat),
        };
        if let Some(r) = r {
            if tightest.as_ref().map_or(true, |(x, _)| r < *x) {
                tightest = Some((r, body.face_id_str(f)));
            }
        }
    }
    match tightest {
        Some((r, face)) if r <= t * 1.001 => {
            let limit = OffsetLimit { kind: "curvature", min_radius: r, max_thickness: (0.8 * r * 100.0).floor() / 100.0, face: Some(face.clone()) };
            let detail = crate::offset::limit_message(&face, t, &limit);
            ShellError { code: "shellTooThick".into(), detail: Some(detail), limit: Some(limit) }
        }
        Some((r, face)) => ShellError {
            code: "shellFailed".into(),
            detail: Some(format!(
                "the cavity could not be cut out of the shape, and not because the wall is too thick for its curvature ({face} has a smallest radius of {r:.2} mm against a wall of {t:.2} mm): this is a limit of the shell operation here, so a different thickness may not help; try opening another face or changing the shape slightly{}",
                why.map_or(String::new(), |w| format!(" (the boolean reported: {w})"))
            )),
            limit: Some(OffsetLimit { kind: "curvature", min_radius: r, max_thickness: 0.0, face: Some(face) }),
        },
        None => ShellError::code("shellFailed"),
    }
}

/// Hollow `body` with wall `thickness`, removing the `open` faces. A failure that is about the
/// wall being too thick for the shape (curvature, a narrow gap, an edge that vanishes) always
/// carries the thickness that would work (`limit.max_thickness`): where the failure itself does
/// not name one it is found by halving the wall until the shell succeeds.
pub fn shell(body: &Body, open: &[FaceId], thickness: f64, outward: bool, tol: f64) -> Result<Body, ShellError> {
    let first_try = ck_core::budget::mark();
    let mut first = shell_once(body, open, thickness, outward, tol);
    // a turned convex body whose cavity is empty, or closes below the opening, where the general shell refuses it:
    // closed form (shell_turned.rs). Also after the general shell refused the opening itself (`shellUnsupported`): an
    // opened chamfer cone whose cavity seals below it builds there exactly, and a cone side opened as loose plates comes
    // out of the closed form as two lumps, which it refuses.
    if first.as_ref().is_err_and(|e| e.code != "invalidValue") && !outward {
        if let Some(r) = crate::shell_turned::shell_turned(body, open, thickness, tol) {
            first = r;
        }
    }
    // A failing attempt that itself took longer than the search window (a loft's offset surfaces fitted to the
    // validator's tolerance take many seconds on a slow host) is not followed by the search for a wall that works:
    // each search build would cost as much again, and the refusal would come back after minutes (or after the host
    // gave up on the kernel). The refusal says so; without a host clock the time is 0 and the search runs.
    let took = ck_core::budget::since(first_try);
    if let Err(mut e) = first {
        if took > SEARCH_SKIP_MS && matches!(e.code.as_str(), "shellTooThick" | "shellFailed" | "offsetTooLarge") {
            let note = format!("one attempt took {:.0} s, so no thinner wall was tried: try a thinner wall, or shell before the shape gets this many curved faces", took / 1000.0);
            e.detail = Some(match e.detail.take() {
                Some(d) => format!("{d} ({note})"),
                None => note,
            });
            return Err(e);
        }
        return shell_search(body, open, thickness, outward, tol, Err(e));
    }
    first
}

/// [`shell`] where the faces in `over` (face, wall) have their own wall and every other face has `thickness`. An inward
/// shell of a body without point-ended lofts or a tangent opening only; the other cases are refused with
/// `shellFaceUnsupported`. One attempt, no search for a wall that works (the walls are not one number): a failure that
/// is about thickness carries the limit the offset named, if any, but no `max_thickness` it could vouch for.
pub fn shell_per_face(body: &Body, open: &[FaceId], thickness: f64, over: &[(FaceId, f64)], tol: f64) -> Result<Body, ShellError> {
    for &(f, v) in over {
        if open.contains(&f) {
            return Err(ShellError::detail("shellFaceOpen", format!("face {} is opened, so it has no wall", body.face_id_str(f))));
        }
        if !(v > 0.0) || !v.is_finite() {
            return Err(ShellError::code("invalidValue"));
        }
    }
    let wall = |f: FaceId| over.iter().find(|(g, _)| *g == f).map_or(thickness, |&(_, v)| v);
    // a hole's tube that crosses another wall's offset: the general cavity leaves the overlap out, and the checked merged wall
    // is built for one wall only
    if let Some(n) = crate::shell_hole::tube_near_wall(body, open, &wall, tol).filter(|n| n.crossing) {
        return Err(tube_runs_into_wall(body, &n, false));
    }
    let out = checked_polyhedral(body, open, &wall, || shell_try(body, open, thickness, false, tol, 6.0, over))?;
    checked_walls(body, open, &wall, out, tol)
}

/// The refusal for a hole whose tube (the wall left round it) crosses another wall's offset, where the merged wall is not built
/// or not confirmed (`tried`: the checked construction was tried and did not confirm it).
fn tube_runs_into_wall(body: &Body, n: &crate::shell_hole::TubeNear, tried: bool) -> ShellError {
    let (h, g) = (body.face_id_str(n.hole), body.face_id_str(n.wall));
    ShellError::detail(
        "shellTooThick",
        if tried {
            format!("{WALLS_MEET} (the tube the wall leaves around the hole {h} runs into the wall {g}, and the merged wall could not be built and checked)")
        } else {
            format!("{WALLS_MEET} (the tube the wall leaves around the hole {h} runs into the wall {g}: the merged wall is built and checked only on a body of flat faces with through holes, and with one wall for every face)")
        },
    )
}

/// Wall-clock a failing first attempt may take (ms of the host clock) before the search for a wall that works is skipped.
pub const SEARCH_SKIP_MS: f64 = 3000.0;

fn shell_search(body: &Body, open: &[FaceId], thickness: f64, outward: bool, tol: f64, first: Result<Body, ShellError>) -> Result<Body, ShellError> {
    match first {
        Err(mut e)
            if matches!(e.code.as_str(), "shellTooThick" | "shellFailed" | "offsetTooLarge")
                && e.limit.as_ref().map_or(true, |l| l.max_thickness <= 0.0)
                && (outward || near_pole_cuts(body, thickness, 6.0 * thickness).is_empty()) =>
        {
            if let Some(ok) = largest_working(body, open, thickness, outward, tol) {
                let l = e.limit.take();
                let max = floor_hundredth(0.95 * ok);
                e.limit = Some(match l {
                    Some(l) => OffsetLimit { max_thickness: max, ..l },
                    None => OffsetLimit { kind: "thin", min_radius: 2.0 * ok, max_thickness: max, face: None },
                });
                match e.detail.as_deref() {
                    None => e.detail = Some(format!("a wall of {thickness:.2} mm does not fit this shape: use at most {max:.2} mm")),
                    Some(d) if d.starts_with("walls touch") || d.starts_with(INVALID_RESULT) => e.detail = Some(format!("{d}: use at most {max:.2} mm")),
                    _ => {}
                }
            }
            Err(e)
        }
        // a thickness the failure names must itself build (a valid body): else the largest below it that does, or none
        Err(mut e)
            if matches!(e.code.as_str(), "shellTooThick" | "shellFailed" | "offsetTooLarge")
                && e.limit.as_ref().is_some_and(|l| l.max_thickness > 0.0 && l.max_thickness < thickness) =>
        {
            let named = e.limit.as_ref().map_or(0.0, |l| l.max_thickness);
            if e.detail.as_deref().is_some_and(|d| d.ends_with(&format!("({UNBUILT_NOTE})"))) {
                return Err(e);
            }
            if let Err(first_fail) = shell_once(body, open, named, outward, tol) {
                // (a wall that came out as an invalid body: the faces' own shape is the limit, and each further try costs a
                // build of seconds, so no search below it is made)
                let tries = if first_fail.detail.as_deref().is_some_and(|d| d.starts_with(INVALID_RESULT)) { 0 } else { 8 };
                let max = largest_working_n(body, open, named, outward, tol, tries).map_or(0.0, |ok| floor_hundredth(0.95 * ok));
                if let Some(l) = e.limit.as_mut() {
                    l.max_thickness = max;
                }
                let note = if max > 0.0 {
                    format!("; a wall of {named:.2} mm does not build here either: use at most {max:.2} mm")
                } else if tries == 0 {
                    format!("; a wall of {named:.2} mm does not build here either: the shape of the face is the limit, a thinner wall was not tried")
                } else {
                    format!("; a wall of {named:.2} mm does not build here either, nor does a thinner one")
                };
                e.detail = Some(e.detail.take().unwrap_or_default() + &note);
            }
            Err(e)
        }
        r => r,
    }
}

/// A free-form face whose smallest radius of curvature is under this many walls is too tight for the wall when the hollowed
/// body does not validate (the cavity keeps a radius of less than a quarter of the wall there).
const TIGHT_FACTOR: f64 = 1.25;

/// Ends the detail of a curvature refusal whose wall was not built to check it: the hollowed body at the wall asked for did not
/// validate, and the wall named is the curvature's limit. `shell_search` does not build that wall again (seconds per build).
pub const UNBUILT_NOTE: &str = "the hollowed body at this wall is not a valid solid";

/// Detail of the refusal when the hollowed body does not validate; `shell` appends the thickness that works.
const INVALID_RESULT: &str = "the hollowed body is not valid (the offset surfaces do not close into a clean wall on this shape)";

/// Detail of the refusal when two walls meet inside the cavity; `shell` appends the thickness that works.
pub(crate) const WALLS_MEET: &str = "walls touch: two parts of the shape are too close for this wall, so the cavity would be pinched shut or its offset surfaces overlap";

fn floor_hundredth(x: f64) -> f64 {
    (x * 100.0).floor() / 100.0
}

/// The largest wall below `thickness` (to a sixteenth of it, a 256th when nothing larger works) that still
/// shells: bisection on the failing thickness. `None` when not even that works.
fn largest_working(body: &Body, open: &[FaceId], thickness: f64, outward: bool, tol: f64) -> Option<f64> {
    largest_working_n(body, open, thickness, outward, tol, 8)
}

/// [`largest_working`] with at most `tries` builds.
fn largest_working_n(body: &Body, open: &[FaceId], thickness: f64, outward: bool, tol: f64, tries: usize) -> Option<f64> {
    let (mut lo, mut hi) = (0.0f64, thickness);
    // (a failing shell can take seconds itself, and the refusal waits for the whole search: no new try starts after
    // SEARCH_MS of the host clock, so a refusal comes back with the best wall found so far, or none)
    const SEARCH_MS: f64 = 3000.0;
    let started = ck_core::budget::mark();
    // (four halvings; up to eight when nothing worked yet, e.g. a thin web far below the wall asked for)
    for i in 0..tries {
        if i >= 4 && lo > 0.0 {
            break;
        }
        if i > 0 && ck_core::budget::since(started) > SEARCH_MS {
            break;
        }
        let mid = 0.5 * (lo + hi);
        if shell_once(body, open, mid, outward, tol).is_ok() {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    (lo > 0.0).then_some(lo)
}

/// One shell attempt at exactly this wall, without the search for a wall that works (`shell` does that on a
/// failure). Callers that search themselves use this to keep each try to one shell.
pub fn shell_once(body: &Body, open: &[FaceId], thickness: f64, outward: bool, tol: f64) -> Result<Body, ShellError> {
    if outward {
        return shell_once_built(body, open, thickness, outward, tol);
    }
    let wall = |_: FaceId| thickness;
    let out = checked_polyhedral(body, open, &wall, || shell_once_built(body, open, thickness, outward, tol))?;
    checked_walls(body, open, &wall, out, tol)
}

/// An inward shell's walls are never thinner than asked ([`crate::shell_check::cavity_walls_not_thinner`]). A tangent opening
/// (a rounded rim, a boss line in the opened plane) is left to its own checks: the round stays inside the wall there.
fn checked_walls(body: &Body, open: &[FaceId], wall: &dyn Fn(FaceId) -> f64, out: Body, tol: f64) -> Result<Body, ShellError> {
    if rim_tangent_to_open_face(body, open).is_none() {
        if let Err(why) = crate::shell_check::cavity_walls_not_thinner(body, &out, open, wall, tol) {
            return Err(ShellError::detail("shellTooThick", format!("{WALLS_MEET} (walls pass through each other: {why})")));
        }
    }
    Ok(out)
}

/// An inward shell of a convex polyhedron checked against its closed form, independent of how it was built: the cavity is
/// the points at least the wall inside every kept face's plane (`shell_turned::convex_polyhedral_cavity`). When there is no
/// such point the walls have passed through each other and the shell is refused before any build; otherwise the hollowed
/// body must hold the body's volume less the cavity's (a cavity turned inside out, or walls that passed through each other,
/// give another volume). Any other body: `build` as it is.
fn checked_polyhedral(body: &Body, open: &[FaceId], wall: &dyn Fn(FaceId) -> f64, build: impl FnOnce() -> Result<Body, ShellError>) -> Result<Body, ShellError> {
    let Some(cavity) = crate::shell_turned::convex_polyhedral_cavity(body, open, wall) else { return build() };
    let Some(v) = cavity else {
        return Err(ShellError::detail("shellTooThick", format!("{WALLS_MEET} (walls on opposite sides of the body pass through each other: no cavity is left)")));
    };
    let b = build()?;
    let v0 = ck_topo::mass::mass_props(body).volume;
    let (got, want) = (ck_topo::mass::mass_props(&b).volume, v0 - v);
    if !((got - want).abs() <= 1e-6 * v0) {
        return Err(ShellError::detail("shellFailed", format!("{INVALID_RESULT}: the hollowed body holds {got:.6} mm3 where this wall leaves {want:.6} mm3")));
    }
    Ok(b)
}

fn shell_once_built(body: &Body, open: &[FaceId], thickness: f64, outward: bool, tol: f64) -> Result<Body, ShellError> {
    let cuts = if outward { vec![] } else { near_pole_cuts(body, thickness, 6.0 * thickness) };
    if cuts.is_empty() {
        // a hole's tube that reaches another wall: the general cavity crosses itself (and can come out as a body that leaves
        // out the overlap), so on a convex polyhedron with through holes the checked construction (shell_hole.rs) goes first;
        // where the tube crosses the wall's offset and that construction is not confirmed, or the body is not one it covers,
        // the shell is refused
        let near = if outward { None } else { crate::shell_hole::tube_near_wall(body, open, &|_| thickness, tol) };
        if let Some(n) = &near {
            if n.checked {
                if let Some(b) = crate::shell_hole::shell_through_holes(body, open, thickness, tol) {
                    return Ok(b);
                }
            }
            if n.crossing {
                return Err(tube_runs_into_wall(body, n, n.checked));
            }
        }
        let first = shell_try(body, open, thickness, outward, tol, 6.0, &[]);
        return first;
    }

    // The cavity of a point-ended loft is cut off by a plane some wall thicknesses short of the
    // apex. The nearer the plane, the less cavity is lost, but the cut-off front must still have
    // room for the wall (a hull section thinner than twice the wall has no cavity): try planes
    // from near to far.
    let mut first: Option<ShellError> = None;
    for factor in [4.0, 6.0, 8.0, 10.0, 12.0] {
        match shell_try(body, open, thickness, outward, tol, factor, &[]) {
            Ok(b) => {
                if std::env::var_os("CK_OFFSET_DEBUG").is_some() {
                    eprintln!("shell: pole cut at {factor} wall thicknesses worked");
                }
                return Ok(b);
            }
            Err(e) if matches!(e.code.as_str(), "invalidValue" | "shellUnsupported") => return Err(e),
            Err(e) => {
                if std::env::var_os("CK_OFFSET_DEBUG").is_some() {
                    eprintln!("shell: pole cut at {factor} wall thicknesses failed: {} {:?}", e.code, e.detail);
                }
                // report the failure that names the largest wall that works (a curvature limit), else the first
                let better = |a: &ShellError| if a.detail.as_deref().is_some_and(|d| d.contains("too blunt")) { 1e6 } else { a.limit.as_ref().map_or(0.0, |l| l.max_thickness) };
                if first.as_ref().map_or(true, |f| better(&e) > better(f)) {
                    first = Some(e);
                }
            }
        }
    }
    Err(first.unwrap())
}

/// An opened face and a closed neighbour that continues it smoothly across a shared edge (the rim of an opened
/// face that was rounded or tangent-blended before the shell): the offset surfaces of the two are parallel
/// (the opening moves outward, the wall inward) and never meet, so the cavity has no edge there. Returns the
/// names of the pair.
fn rim_tangent_to_open_face(body: &Body, open: &[FaceId]) -> Option<(String, String)> {
    for &f in open {
        for e in body.face_edges(f) {
            let fs = body.edge_faces(e);
            if fs.len() != 2 {
                continue;
            }
            let g = if fs[0] == f { fs[1] } else { fs[0] };
            if g == f || open.contains(&g) {
                continue;
            }
            let ed = body.edge(e);
            let p = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
            let nrm = |h: FaceId| {
                let sf = &body.face(h).surface;
                let (u, v, _) = sf.closest_point(p);
                sf.normal(u, v).try_normalize()
            };
            if let (Some(a), Some(b)) = (nrm(f), nrm(g)) {
                if a.cross(b).len() < 0.02 {
                    return Some((body.face_id_str(f), body.face_id_str(g)));
                }
            }
        }
    }
    None
}

/// Does `s` contain, through every point, a straight line along `n` (a wall standing square on a plane of normal `n`)?
fn ruled_along(s: &Surface, n: Vec3) -> bool {
    match s {
        Surface::Plane { frame } => frame.z.dot(n).abs() < 1e-9,
        Surface::Cylinder { frame, .. } => frame.z.cross(n).len() < 1e-9,
        Surface::Extrusion { dir, .. } => dir.try_normalize().is_some_and(|d| d.cross(n).len() < 1e-9),
        _ => false,
    }
}

/// Edges shorter than this in the outline of an opened face are slivers: the micrometre arcs a boolean leaves where a
/// cylinder touches the plane along a line (a boss tangent to the opened face).
const SLIVER: f64 = 1e-5;

/// The outline of planar face `f` of `b` as a profile on its plane's frame, sliver edges dropped. Each edge of the outline is
/// moved `grow(edge)` away from the face, in its plane (0 keeps it; only lines and arcs can move). The outer loop is the one
/// enclosing the most area. Gaps left by a dropped sliver or a moved edge are closed where the two pieces run through a
/// common point: two pieces of one arc, or two lines (extended to their crossing).
fn face_outline(b: &Body, f: FaceId, grow: &dyn Fn(ck_topo::body::EdgeId) -> f64) -> Result<ck_topo::make::Profile, String> {
    use ck_geom::curve2::Curve2;
    use ck_geom::Vec2;
    use ck_topo::make::{Profile, ProfileLoop, ProfileRegion, ProfileSeg};
    let face = b.face(f);
    let Surface::Plane { frame } = &face.surface else { return Err("the opened face is not planar".into()) };
    let mut loops: Vec<(ProfileLoop, Vec<f64>)> = vec![];
    for &l in &face.loops {
        let (mut segs, mut moves) = (vec![], vec![]);
        for (k, &c) in b.lp(l).coedges.iter().enumerate() {
            if !b.coedge(c).alive {
                continue;
            }
            let e = b.coedge(c).edge;
            if b.edge_length(e) < SLIVER {
                continue;
            }
            let ed = b.edge(e);
            let pc = match &b.coedge(c).pcurve {
                Some(pc) => pc.clone(),
                None => ck_geom::pcurve::exact_pcurve(&face.surface, &ed.curve, 1e-7).ok_or("an edge of the opened face has no plane image")?,
            };
            let (ta, tb) = b.coedge_params(c);
            segs.push(ProfileSeg { tag: format!("r{k}"), curve: pc, t0: ta.min(tb), t1: ta.max(tb), rev: tb < ta });
            moves.push(grow(e));
        }
        if !segs.is_empty() {
            loops.push((ProfileLoop::new(segs), moves));
        }
    }
    if loops.is_empty() {
        return Err("the opened face has no outline".into());
    }
    let k = (0..loops.len()).max_by(|&i, &j| loops[i].0.signed_area().abs().total_cmp(&loops[j].0.signed_area().abs())).unwrap();
    let outer_k = loops.remove(k);
    loops.insert(0, outer_k);
    let mut done: Vec<ProfileLoop> = vec![];
    for (i, (lp, moves)) in loops.into_iter().enumerate() {
        // the region on the left of travel: the outer loop runs counter-clockwise, holes clockwise
        let a = lp.signed_area();
        let (mut segs, moves) = if (i == 0) == (a > 0.0) {
            (lp.segs, moves)
        } else {
            (lp.segs.iter().rev().map(|s| s.reversed()).collect::<Vec<_>>(), moves.into_iter().rev().collect())
        };
        // move edges away from the face (to the right of travel)
        for (s, &d) in segs.iter_mut().zip(&moves) {
            if d == 0.0 {
                continue;
            }
            let tm = 0.5 * (s.t0 + s.t1);
            let tt = s.travel_tangent(tm);
            if !(tt.len() > 1e-12) {
                return Err("a degenerate edge in the outline".into());
            }
            let tt = tt.normalize();
            let right = Vec2::new(tt.y, -tt.x);
            s.curve = match &s.curve {
                Curve2::Line { o, d: dir } => Curve2::Line { o: *o + right * d, d: *dir },
                Curve2::Circle { c, x, r, ccw } => {
                    let out = (s.curve.eval(tm) - *c).dot(right) > 0.0;
                    let r2 = if out { r + d } else { r - d };
                    if r2 <= 1e-9 {
                        return Err("an arc of the outline shrinks to nothing".into());
                    }
                    Curve2::Circle { c: *c, x: *x, r: r2, ccw: *ccw }
                }
                _ => return Err("only lines and arcs of the outline can be moved".into()),
            };
        }
        // close the gaps: the next piece starts where the previous one ends
        let m = segs.len();
        for i in 0..m {
            let j = (i + m - 1) % m;
            let end = segs[j].end();
            if segs[i].start().dist(end) <= 1e-9 {
                continue;
            }
            if let (Curve2::Line { o: o1, d: d1 }, Curve2::Line { o: o2, d: d2 }) = (segs[j].curve.clone(), segs[i].curve.clone()) {
                let den = d1.cross(d2);
                if den.abs() > 1e-9 * d1.len() * d2.len() {
                    let u = (o2 - o1).cross(d2) / den;
                    let v = (o2 - o1).cross(d1) / den;
                    let pj = &mut segs[j];
                    if pj.rev {
                        pj.t0 = u;
                    } else {
                        pj.t1 = u;
                    }
                    let si = &mut segs[i];
                    if si.rev {
                        si.t1 = v;
                    } else {
                        si.t0 = v;
                    }
                    continue;
                }
            }
            let s = &mut segs[i];
            let old = s.t_start();
            let mut tp = s.curve.closest_param(end);
            if matches!(s.curve, Curve2::Circle { .. }) {
                tp += std::f64::consts::TAU * ((old - tp) / std::f64::consts::TAU).round();
            }
            if s.curve.eval(tp).dist(end) < 1e-9 && (tp - old).abs() < 1e-3 {
                if s.rev {
                    s.t1 = tp;
                } else {
                    s.t0 = tp;
                }
            }
        }
        if segs.iter().any(|s| !(s.t1 > s.t0)) {
            return Err("an edge of the moved outline reverses".into());
        }
        done.push(ProfileLoop::new(segs));
    }
    let outer = done.remove(0);
    let profile = Profile::new(*frame, vec![ProfileRegion { outer, holes: done }]);
    profile.validate().map_err(|e| format!("the outline of the opened face does not close: {e}"))?;
    Ok(profile)
}

fn profile_area(p: &ck_topo::make::Profile) -> f64 {
    p.regions.iter().map(|r| r.outer.signed_area().abs() - r.holes.iter().map(|h| h.signed_area().abs()).sum::<f64>()).sum()
}

/// A convex round along the rim of an opened face that is no larger than the wall (a fillet of the rim, radius <= t): its
/// inward offset collapses, and the cavity has a sharp corner there, the same as for the body with that edge left sharp
/// (the points at least `t` inside are the same). Returns, for such a body, that body with the rim edges sharp again and
/// its opened faces: the body united with a slab of the opened faces' outlines moved out by each round's radius (the walls
/// below the rounds then reach the opened plane), as deep as the largest round. `None` when no rim round is that small.
fn sharpen_small_rims(body: &Body, open: &[FaceId], t: f64, tol: f64) -> Result<Option<(Body, Vec<FaceId>)>, String> {
    use ck_topo::make::{extrude, ExtrudeOpts};
    // (round radius per rim edge)
    let small = |f: FaceId, e: ck_topo::body::EdgeId| -> Option<f64> {
        let fs = body.edge_faces(e);
        let g = *fs.iter().find(|&&g| g != f)?;
        if fs.len() != 2 || open.contains(&g) || body.edge_length(e) < SLIVER {
            return None;
        }
        let face = body.face(g);
        // convex: the outward normal points away from the round's axis / spine (natural normal, sense set)
        let r = match &face.surface {
            Surface::Cylinder { r, .. } if face.sense => *r,
            Surface::Torus { minor, .. } if face.sense => *minor,
            _ => return None,
        };
        let ed = body.edge(e);
        let p = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
        let nrm = |h: FaceId| {
            let sf = &body.face(h).surface;
            let (u, v, _) = sf.closest_point(p);
            sf.normal(u, v).try_normalize()
        };
        let tangent = matches!((nrm(f), nrm(g)), (Some(a), Some(b)) if a.cross(b).len() < 0.02);
        (tangent && r <= t * (1.0 + 1e-9)).then_some(r)
    };
    // (opened face, its outline moved out, slab depth)
    let mut outlines = vec![];
    let mut added_bound = 0.0;
    for &f in open {
        let rims: Vec<(ck_topo::body::EdgeId, f64)> = body.face_edges(f).into_iter().filter_map(|e| small(f, e).map(|r| (e, r))).collect();
        let Some(depth) = rims.iter().map(|x| x.1).reduce(f64::max) else { continue };
        let grow = |e: ck_topo::body::EdgeId| rims.iter().find(|x| x.0 == e).map_or(0.0, |x| x.1);
        let profile = face_outline(body, f, &grow)?;
        // (the corner a round of radius r removes has the section (1 - pi/4) r^2: at most that along the moved outline,
        // which is at most twice as long as the rim)
        let perimeter: f64 = rims.iter().map(|&(e, _)| body.edge_length(e)).sum::<f64>() * 2.0 + 1.0;
        added_bound += (1.0 - std::f64::consts::FRAC_PI_4) * depth * depth * perimeter;
        outlines.push((f, profile, depth));
    }
    if outlines.is_empty() {
        return Ok(None);
    }
    let vol = |b: &Body| ck_topo::mass::mass_props(b).volume;
    let vb = vol(body);
    let mut last = String::new();
    // the slab reaches past the rounds into the walls (its sides then lie on them), else just to where the rounds end
    let mut found = None;
    for factor in [1.25, 1.0] {
        let mut sharp = body.clone();
        let mut ok = true;
        for (f, profile, depth) in &outlines {
            let d = factor * depth;
            // into the body: against the outward normal
            let inward = if body.face(*f).sense { ExtrudeOpts { s0: -d, s1: 0.0, dir: None, draft: 0.0 } } else { ExtrudeOpts { s0: 0.0, s1: d, dir: None, draft: 0.0 } };
            match extrude("shellSharp", profile, inward).and_then(|slab| boolean(&sharp, &slab, Op::Union, tol)) {
                Ok(b) => sharp = b.body,
                Err(e) => {
                    last = e;
                    ok = false;
                    break;
                }
            }
        }
        if !ok {
            continue;
        }
        ck_topo::edit::merge_coplanar(&mut sharp, 1e-9);
        let added = vol(&sharp) - vb;
        let issues = ck_check::validate(&sharp, 1e-6).len();
        if std::env::var_os("CK_OFFSET_DEBUG").is_some() {
            eprintln!("shell (sharp rim, slab x{factor}): adds {added:.4} mm3 (at most {added_bound:.4}), {} faces, {issues} issues", sharp.num_faces());
        }
        // the slab may only fill the corners the rounds removed (not a pocket next to the rim)
        if !(added > 0.0 && added <= added_bound) || issues > ck_check::validate(body, 1e-6).len() {
            last = format!("the slab adds {added:.3} mm3 with {issues} issues");
            continue;
        }
        found = Some(sharp);
        break;
    }
    let Some(sharp) = found else { return Err(format!("the rim could not be made sharp for the cavity: {last}")) };
    let planes: Vec<(Vec3, f64)> = open.iter().filter_map(|&f| plane_of(body, f)).collect();
    let open_s: Vec<FaceId> = sharp
        .face_ids()
        .filter(|&g| plane_of(&sharp, g).is_some_and(|q| planes.iter().any(|pl| q.0.dot(pl.0) > 1.0 - 1e-9 && (q.1 - pl.1).abs() < 1e-6 * (1.0 + pl.1.abs()))))
        .collect();
    if open_s.len() != open.len() {
        return Err(format!("the sharpened body has {} faces on the opened planes, not {}", open_s.len(), open.len()));
    }
    Ok(Some((sharp, open_s)))
}

/// Shell with an opened face that a neighbour meets tangentially: a rounded rim (a round of the opened face's edges), or a
/// boss cylinder whose top line lies in the opened plane. The offset of the opening moves out and that of the tangent face
/// inward, and the two never meet, so the cavity is built differently: every face is offset inward (the opened one too, which
/// keeps the tangency and so the body's topology), and a prism of the closed cavity's opened face, from its plane to past the
/// body's face, opens the cavity through it. Next to a round the wall then ends in a flat ring of the width of the round. Cut
/// in two steps (the offset cavity, then the prism). A rim round no larger than the wall collapses in the inward offset: the
/// cavity is then that of the body with the rim sharp ([`sharpen_small_rims`]), and the wall ends in the round itself.
///
/// The prism is the true opening only where the cavity's walls at its outline stand square on the opened plane or continue it
/// tangentially: a wall meeting it at another angle (a draft) refuses. The result is checked by volume: body - closed cavity
/// - opened area x t.
fn shell_rounded_rim(body: &Body, open: &[FaceId], t: f64, tol: f64) -> Result<Body, ShellError> {
    use ck_topo::make::{extrude, ExtrudeOpts};
    let fail = |m: String| ShellError::detail("shellFailed", m);
    let sharp = sharpen_small_rims(body, open, t, tol).map_err(fail)?;
    let (src, src_open) = match &sharp {
        Some((b, o)) => (b, o.clone()),
        None => (body, open.to_vec()),
    };
    let cavity = offset_body(src, &|_| -t).map_err(from_offset)?;
    let cut = {
        // face k of the cavity is the offset of face k: those pairs never intersect (only when the cavity is the body's own)
        let _skip = sharp.is_none().then(|| crate::boolean::imprint::skip_pairs(body.face_ids().zip(cavity.face_ids()).filter(|(a, b)| a == b).collect()));
        boolean(body, &cavity, Op::Cut, tol)
    };
    let mut cur = cut.map_err(|e| fail(format!("the cavity could not be cut out of the shape: {e}")))?.body;
    let mut lid = 0.0;
    for &f in &src_open {
        // (the offset keeps the face order: face f of the cavity is the offset of the opened face)
        let face = cavity.face(f);
        let Surface::Plane { .. } = &face.surface else { return Err(fail("the opened face is not planar".into())) };
        let n = plane_of(&cavity, f).unwrap().0;
        let mut square = false;
        for e in cavity.face_edges(f) {
            if cavity.edge_length(e) < SLIVER {
                continue;
            }
            let ed = cavity.edge(e);
            let p = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
            for g in cavity.edge_faces(e) {
                if g == f {
                    continue;
                }
                let gs = &cavity.face(g).surface;
                let (u, v, _) = gs.closest_point(p);
                let tangent = gs.normal(u, v).try_normalize().is_some_and(|m| m.cross(n).len() < 0.02);
                if ruled_along(gs, n) {
                    square = true;
                } else if !tangent {
                    return Err(fail(format!("{} meets the opened face at an angle (neither square nor tangent), so the opening cannot be cut as a prism", src.face_id_str(g))));
                }
            }
        }
        let profile = face_outline(&cavity, f, &|_| 0.0).map_err(fail)?;
        lid += profile_area(&profile);
        // heights run along the plane frame's z, from the cavity's face (the face's outward side is +z when its sense is
        // set). Below a round the cavity bulges past the outline, so the prism starts a little below the face; along a wall
        // standing square on it the prism starts on the face, flush with the wall
        let (below, above) = (if square { 0.0 } else { 0.25 * t }, t + t.max(1.0));
        let o = if face.sense { ExtrudeOpts { s0: -below, s1: above, dir: None, draft: 0.0 } } else { ExtrudeOpts { s0: -above, s1: below, dir: None, draft: 0.0 } };
        let prism = extrude("shellRim", &profile, o).map_err(|e| fail(format!("the opening could not be built: {e}")))?;
        cur = boolean(&cur, &prism, Op::Cut, tol).map_err(|e| fail(format!("the opening could not be cut: {e}")))?.body;
    }
    cur.number_split_faces();
    if !ck_check::validate(&cur, 1e-6).is_empty() && ck_check::validate(&cur, 1e-6).len() > ck_check::validate(body, 1e-6).len() {
        return Err(fail("the hollowed body is not valid".into()));
    }
    let vol = |b: &Body| ck_topo::mass::mass_props(b).volume;
    let (vb, vc, vo) = (vol(body), vol(&cavity), vol(&cur));
    let want = vb - vc - lid * t;
    if std::env::var_os("CK_OFFSET_DEBUG").is_some() {
        eprintln!("shell (tangent opening): body {vb:.4} cavity {vc:.4} lid {:.4} -> want {want:.4} got {vo:.4}", lid * t);
    }
    if !((vo - want).abs() <= 1e-5 * vb) {
        return Err(fail(format!("the hollowed body has the wrong volume ({vo:.3} mm3 against {want:.3} mm3)")));
    }
    Ok(cur)
}

/// A hemispherical dome (a sphere face whose rim is a great circle) joined tangentially to a cylinder wall of its own
/// radius, opened: the cavity offset on every face (the seam stays tangent, so the offset is exact) leaves a thin layer
/// of dome over it; a prism of the cavity wall's cross-section, from the seam plane up past the pole, removes that layer
/// and the dome stays as the top of the wall. `None` when the opening is not that shape.
fn shell_tangent_dome(body: &Body, open: &[FaceId], t: f64, tol: f64) -> Option<Result<Body, ShellError>> {
    use ck_geom::curve2::Curve2;
    use ck_geom::Vec2;
    use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
    let [f] = open else { return None };
    let Surface::Sphere { frame: sf, r: sr } = &body.face(*f).surface else { return None };
    // the cylinder wall the dome is tangent to along its rim, and that wall's other rim
    let seam = body.face_edges(*f).into_iter().find(|&e| !body.is_seam(e))?;
    let g = body.edge_faces(seam).into_iter().find(|&g| g != *f)?;
    let Surface::Cylinder { frame: cf, r: cr } = &body.face(g).surface else { return None };
    let (axis, centre) = (cf.z, sf.o);
    if (cr - sr).abs() > 1e-9 * sr || (centre - cf.o).cross(axis).len() > 1e-9 * sr {
        return None;
    }
    let ed = body.edge(seam);
    let p = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
    if (p - centre).dot(axis).abs() > 1e-9 * sr {
        return None; // the rim is not a great circle: a taller or shallower cap is not tangent
    }
    let other = body.face_edges(g).into_iter().find(|&e| e != seam && !body.is_seam(e))?;
    let oe = body.edge(other);
    let q = oe.curve.eval(0.5 * (oe.t0 + oe.t1));
    let up = if (q - centre).dot(axis) > 0.0 { -axis } else { axis };
    let fail = |m: String| ShellError::detail("shellFailed", m);
    let run = || -> Result<Body, ShellError> {
        let cavity = offset_body(body, &|_| -t).map_err(from_offset)?;
        let cut = {
            let _skip = crate::boolean::imprint::skip_pairs(body.face_ids().zip(cavity.face_ids()).filter(|(a, b)| a == b).collect());
            boolean(body, &cavity, Op::Cut, tol)
        };
        let cur = cut.map_err(|e| fail(format!("the cavity could not be cut out of the shape: {e}")))?.body;
        let frame = ck_core::linalg::Frame::from_normal(centre, up);
        let circle = ProfileSeg { tag: "dome".into(), curve: Curve2::circle(Vec2::new(0.0, 0.0), sr - t), t0: 0.0, t1: std::f64::consts::TAU, rev: false };
        let profile = Profile::new(frame, vec![ProfileRegion { outer: ProfileLoop::new(vec![circle]), holes: vec![] }]);
        profile.validate().map_err(|e| fail(format!("the opening does not close: {e}")))?;
        let prism = extrude("shellRim", &profile, ExtrudeOpts { s0: 0.0, s1: sr + t + 1.0, dir: None, draft: 0.0 }).map_err(|e| fail(format!("the opening could not be built: {e}")))?;
        let mut cur = boolean(&cur, &prism, Op::Cut, tol).map_err(|e| fail(format!("the opening could not be cut: {e}")))?.body;
        cur.number_split_faces();
        if ck_check::validate(&cur, 1e-6).len() > ck_check::validate(body, 1e-6).len() {
            return Err(fail("the hollowed body is not valid".into()));
        }
        Ok(cur)
    };
    Some(run())
}

fn shell_try(body: &Body, open: &[FaceId], thickness: f64, outward: bool, tol: f64, cut_factor: f64, over: &[(FaceId, f64)]) -> Result<Body, ShellError> {
    // Where a wall of the body rises past an opened face (the concave edge of a step), the cavity cannot overshoot the opened
    // plane: the overshoot would cut into that wall. The cavity then ends flush on the plane (its face on the opened face);
    // when that does not build, the usual overshoot is tried.
    if over.is_empty() && open.iter().any(|&f| wall_rises_past(body, open, f)) {
        match shell_try_ov(body, open, thickness, outward, tol, cut_factor, over, true) {
            Ok(b) => return Ok(b),
            Err(e) => {
                if std::env::var_os("CK_OFFSET_DEBUG").is_some() {
                    eprintln!("shell: flush opening failed: {} {:?}", e.code, e.detail);
                }
            }
        }
    }
    let first = shell_try_ov(body, open, thickness, outward, tol, cut_factor, over, false);
    // The overshoot of an opened face is a plane a little outside it: a cavity that meets the opened face's plane in a
    // circle barely inside its edge (a ball's pinhole), or never reaches it (the cavity is a void), does not reach the
    // overshoot plane and the offset's edges reverse. The cavity then ends flush on the opened plane: it meets it where
    // it does, and where it does not the cut leaves it as a void. (shell/sphere-pinhole-opening, sphere-opening-sealed)
    if first.is_err() && over.is_empty() && !outward && !open.is_empty() && !open.iter().any(|&f| wall_rises_past(body, open, f)) {
        if let Ok(b) = shell_try_ov(body, open, thickness, outward, tol, cut_factor, over, true) {
            // never a body that is not a smaller positive solid than the one shelled (a flush cut that went wrong)
            let (v0, v1) = (ck_topo::mass::mass_props(body).volume, ck_topo::mass::mass_props(&b).volume);
            if v0 > 0.0 && v1 > 1e-9 * v0 && v1 < v0 * (1.0 - 1e-9) {
                return Ok(b);
            }
        }
    }
    first
}

#[allow(clippy::too_many_arguments)]
fn shell_try_ov(body: &Body, open: &[FaceId], thickness: f64, outward: bool, tol: f64, cut_factor: f64, over: &[(FaceId, f64)], flush: bool) -> Result<Body, ShellError> {
    if !(thickness > 0.0) || !thickness.is_finite() {
        return Err(ShellError::code("invalidValue"));
    }
    for &f in open {
        if !matches!(body.face(f).surface, Surface::Plane { .. } | Surface::BSpline(_)) && !((!outward && is_through_hole_wall(body, f)) || is_convex_cap(body, f) || is_convex_cylinder_side(body, f)) {
            return Err(ShellError::detail("shellUnsupported", format!("opened face {} is not planar", body.face_id_str(f))));
        }
    }
    // Opening a curved cap removes its faces from the body: if the faces that stay no longer hang together (the side wall
    // of a cone or cylinder between its two end faces), the wall would be separate plates, not one shell.
    if !outward {
        for &f in open.iter().filter(|&&f| is_convex_cap(body, f)) {
            let (mut seen, mut stack) = (vec![false; body.face_ids().map(|g| g.idx()).max().map_or(0, |m| m + 1)], vec![]);
            let rest: Vec<FaceId> = body.face_ids().filter(|g| !open.contains(g)).collect();
            if let Some(&first) = rest.first() {
                seen[first.idx()] = true;
                stack.push(first);
                while let Some(g) = stack.pop() {
                    for e in body.face_edges(g) {
                        for h in body.edge_faces(e) {
                            if !open.contains(&h) && !seen[h.idx()] {
                                seen[h.idx()] = true;
                                stack.push(h);
                            }
                        }
                    }
                }
                if rest.iter().any(|g| !seen[g.idx()]) {
                    return Err(ShellError::detail(
                        "shellUnsupported",
                        format!("opening {} leaves the faces that stay in separate pieces (the side wall holds the body together): the shell would be loose plates", body.face_id_str(f)),
                    ));
                }
            }
        }
    }
    // A loft ended by a point section has a pole: the surface collapses to the apex, where its
    // offset is not a surface of the same kind (the offset folds over itself and the inner
    // surfaces only close at a new apex). The cavity is therefore cut off by a plane across the
    // loft, `reach_of_pole` short of the apex: the wall stays solid beyond it (the cavity there
    // is a sliver narrower than the wall), and the cavity ends flush on that plane.
    let reach_of_pole = cut_factor * thickness;
    let near_poles = near_pole_cuts(body, thickness, reach_of_pole);
    if outward && !near_poles.is_empty() {
        return Err(ShellError::detail(
            "offsetUnsupported",
            format!(
                "{} runs into the apex of a point-ended loft: an outward shell of an apex is not supported. Cut the tip off further away (more than {reach_of_pole:.1} mm from the apex for this wall) or end the loft with a small closed section instead of a point",
                near_poles[0].face
            ),
        ));
    }
    if !over.is_empty() && !near_poles.is_empty() {
        return Err(ShellError::detail("shellFaceUnsupported", "a per-face thickness is not supported on a body with a point-ended loft apex"));
    }
    if let Some((open_face, neighbour)) = rim_tangent_to_open_face(body, open) {
        if !over.is_empty() {
            return Err(ShellError::detail(
                "shellFaceUnsupported",
                format!("a per-face thickness is not supported when the opened face {open_face} meets {neighbour} tangentially (a rounded rim)"),
            ));
        }
        if !outward && near_poles.is_empty() {
            if let Some(r) = shell_tangent_dome(body, open, thickness, tol) {
                match r {
                    Ok(b) => return Ok(b),
                    Err(e) => {
                        if std::env::var_os("CK_OFFSET_DEBUG").is_some() {
                            eprintln!("shell (tangent dome) failed: {:?}", e.detail);
                        }
                    }
                }
            }
            match shell_rounded_rim(body, open, thickness, tol) {
                Ok(b) => return Ok(b),
                Err(e) => {
                    if std::env::var_os("CK_OFFSET_DEBUG").is_some() {
                        eprintln!("shell (tangent opening) failed: {:?}", e.detail);
                    }
                }
            }
        }
        return Err(ShellError::detail(
            "shellUnsupported",
            format!(
                "the opened face {open_face} meets {neighbour} tangentially (a rounded rim, or a curved face touching it along a line) and the wall could not be cut flush on it. Shell first and round the rim afterwards, or leave the edges around the opened face unrounded"
            ),
        ));
    }
    let is_open = |f: FaceId| open.contains(&f);
    let t = thickness;
    if !over.is_empty() && outward {
        return Err(ShellError::detail("shellFaceUnsupported", "a per-face thickness is only supported for an inward shell"));
    }
    // closed-spline walls carry a two-lap profile: cut it to one lap per face / edge first
    let unrolled = crate::offset::single_lap_body(body);
    let body = &unrolled;
    // fitted offset surfaces / edges of free-form faces are accurate to ~1e-5,
    // so the cut welds at a matching tolerance
    let freeform = body.face_ids().any(|f| matches!(body.face(f).surface, Surface::BSpline(_) | Surface::Screw { .. } | Surface::Revolution { .. } | Surface::Extrusion { .. } | Surface::Offset { .. }));
    let tol = if freeform { tol.max(1e-3) } else { tol };
    let dbg_t = std::env::var_os("CK_OFFSET_DEBUG").is_some().then(std::time::Instant::now);
    // How far the cavity overshoots an opened face. The overshoot region lies
    // outside the body, so any positive value gives the same result; a short
    // one keeps the free-form neighbours' continuation past their domain
    // (second-order, so neighbouring fillets and walls drift apart with the
    // square of the distance) inside the fit tolerance for thick walls.
    let tmax = over.iter().fold(t, |m, &(_, v)| m.max(v));
    let ov = if flush { 0.0 } else { (0.25 * tmax).max(tmax.min(10.0 * tol)) };
    // volume of the body beyond the cutting plane(s): the cavity lost to the cut is part of it
    let mut tail_vol = 0.0;
    let (base, cavity, trim_pairs) = if outward {
        let base = offset_body(body, &|f| if is_open(f) { 0.0 } else { t }).map_err(from_offset)?;
        let cav = offset_body(body, &|f| if is_open(f) { ov } else { 0.0 }).map_err(from_offset)?;
        (base, cav, None)
    } else if near_poles.is_empty() {
        let wall = |f: FaceId| over.iter().find(|(g, _)| *g == f).map_or(t, |&(_, v)| v);
        let cav = offset_body(body, &|f| if is_open(f) { ov } else { -wall(f) }).map_err(from_offset)?;
        // ended flush on the opened faces, a cavity whose walls have passed through each other (a box 20 wide with a wall of
        // 12) can come out turned inside out without an edge collapsing: an edge of it runs backwards. No cavity is there.
        if flush {
            if let Some(e) = reversed_edge(body, &cav) {
                return Err(ShellError::detail("shellTooThick", format!("{WALLS_MEET} (the offset of the edge between {} runs backwards: the walls on either side have passed through each other)", body.edge_faces(e).iter().map(|&f| body.face_id_str(f)).collect::<Vec<_>>().join(" and "))));
            }
        }
        (body.clone(), cav, None)
    } else {
        // the open faces and the cut planes, as (outward normal, plane constant)
        let planes: Vec<(Vec3, f64)> = open
            .iter()
            .filter_map(|&f| plane_of(body, f))
            .collect();
        let mut front = body.clone();
        if std::env::var_os("CK_OFFSET_DEBUG").is_some() {
            eprintln!("shell: {} pole cut(s): {:?}", near_poles.len(), near_poles.iter().map(|c| (c.n, c.p)).collect::<Vec<_>>());
        }
        let mut caps: Vec<(Vec3, f64)> = vec![];
        for c in &near_poles {
            let (b, n) = trim_behind(&front, c.p, c.n, tol).map_err(|e| {
                ShellError::detail("shellFailed", format!("the tip of the point-ended loft could not be cut off for the cavity: {e}"))
            })?;
            front = b;
            caps.push((n, c.p.dot(n)));
            if std::env::var_os("CK_OFFSET_DEBUG").is_some() {
                eprintln!("shell: trimmed front has {} faces, {} vertices, bbox {:?}", front.num_faces(), front.vertex_ids().count(), front.bbox());
            }
        }
        tail_vol = ck_topo::mass::mass_props(body).volume - ck_topo::mass::mass_props(&front).volume;
        let find = |pl: &(Vec3, f64)| front.face_ids().find(|&f| plane_of(&front, f).is_some_and(|q| q.0.dot(pl.0) > 1.0 - 1e-9 && (q.1 - pl.1).abs() < 1e-6 * (1.0 + pl.1.abs())));
        let open_f: Vec<FaceId> = planes.iter().filter_map(find).collect();
        let cap_f: Vec<FaceId> = caps.iter().filter_map(find).collect();
        let cav = offset_body(&front, &|f| if open_f.contains(&f) { ov } else if cap_f.contains(&f) { 0.0 } else { -t }).map_err(from_offset)?;
        // faces that survive the trim keep their names: they pair with the cavity face of the same name
        let pairs: Vec<(FaceId, FaceId)> = body
            .face_ids()
            .filter_map(|a| {
                let m: Vec<FaceId> = cav.face_ids().filter(|&b| cav.face(b).name == body.face(a).name && !cap_f.contains(&b)).collect();
                (m.len() == 1).then(|| (a, m[0]))
            })
            .collect();
        (body.clone(), cav, Some(pairs))
    };
    if let Some(t) = dbg_t {
        eprintln!("shell: offset {:.1}s", t.elapsed().as_secs_f64());
    }
    let dbg_t = std::env::var_os("CK_OFFSET_DEBUG").is_some().then(std::time::Instant::now);
    // the cavity keeps the body's face order: face k of the cavity is the
    // offset of face k, parallel to it, so those pairs never intersect
    let _skip = crate::boolean::imprint::skip_pairs(match trim_pairs {
        Some(p) => p,
        None => base.face_ids().zip(cavity.face_ids()).filter(|(a, b)| a == b).collect(),
    });
    let coplanar_failed = || {
        coplanar_open_pair(body, open).map(|(f, g)| {
            ShellError::detail(
            "shellUnsupported",
            format!(
                "the opened faces {} and {} lie on one plane and share an edge (the two end caps of a 180 degree revolve): a shell opened through such a split face is not supported; revolve a full turn and cut the body in half (so the opening is one face), then shell",
                body.face_id_str(f),
                body.face_id_str(g)
            ),
            )
        })
    };
    let out = boolean(&base, &cavity, Op::Cut, tol).map_err(|e| {
        if std::env::var_os("CK_OFFSET_DEBUG").is_some() {
            eprintln!("shell: cavity cut failed: {e}");
        }
        coplanar_failed().unwrap_or_else(|| diagnose_cut_failure(body, &is_open, t, outward, Some(&e)))
    })?;
    if let Some(t) = dbg_t {
        eprintln!("shell: cavity cut {:.1}s", t.elapsed().as_secs_f64());
    }
    if out.no_effect || out.body.num_faces() == 0 {
        return Err(coplanar_failed().unwrap_or_else(|| diagnose_cut_failure(body, &is_open, t, outward, None)));
    }
    let mut b = out.body;
    b.number_split_faces();
    if !outward {
        tolerate_offset_seams(&mut b, body);
    }
    // Offset surfaces that cross or touch inside the cavity leave a wall that is not `t` thick (or a
    // cavity pinched shut) in a body that still passes the topology checks: refuse it.
    if !outward {
        let crossing = ck_check::loop_issues(&b, 1e-6).into_iter().find(|i| matches!(i.code, "LOOP_CROSS" | "LOOP_SELF_INTERSECT"));
        let touching = if crossing.is_none() { crate::shell_check::pinched_wall(&b, 2e-4) } else { None };
        if crossing.is_some() || touching.is_some() {
            let at = crossing.map(|i| i.entity).or(touching).unwrap_or_default();
            return Err(ShellError::detail("shellTooThick", format!("{WALLS_MEET} (at {at})")));
        }
    }
    // A hollowed body that fails validation where the solid passed (an offset edge off its faces, a loop that
    // does not close) is not returned as a result: refused, with what failed and, via `shell`, a wall that builds.
    if near_poles.is_empty() {
        let issues = ck_check::validate(&b, 1e-6);
        if !issues.is_empty() && issues.len() > ck_check::validate(body, 1e-6).len() {
            // A face whose radius of curvature is only a little more than the wall leaves the cavity a radius of a fraction
            // of the wall: the cut still comes out as a body, but never a valid one (seams off their faces beyond the
            // tolerant-seam limit, at every wall down to a hair). That is the wall being too thick for the face, so it is
            // named as such, with the wall that fits it, instead of the symptom.
            let diag = diagnose_cut_failure(body, &is_open, t, outward, None);
            if let Some(l) = diag.limit.as_ref().filter(|l| l.kind == "curvature" && l.min_radius < TIGHT_FACTOR * t) {
                let face = l.face.clone().unwrap_or_default();
                let limit = OffsetLimit { kind: "curvature", min_radius: l.min_radius, max_thickness: (0.8 * l.min_radius * 100.0).floor() / 100.0, face: l.face.clone() };
                let detail = format!("{} ({UNBUILT_NOTE})", crate::offset::limit_message(&face, t, &limit));
                return Err(ShellError { code: "shellTooThick".into(), detail: Some(detail), limit: Some(limit) });
            }
            return Err(ShellError::detail(
                "shellFailed",
                format!("{INVALID_RESULT}: {} {} ({} issues in all)", issues[0].code, issues[0].detail, issues.len()),
            ));
        }
    }
    if !near_poles.is_empty() {
        // a cavity cut off short of an apex has to come out clean, else a plane further away is tried
        let wall = ck_topo::mass::mass_props(&b).volume;
        if tail_vol > 0.05 * wall {
            return Err(ShellError::detail(
                "offsetUnsupported",
                format!(
                    "the apex of the point-ended loft is too blunt to shell: the cavity can only be built up to {cut_factor:.0} wall thicknesses short of it, which would leave {tail_vol:.0} mm3 of solid in place of cavity. Cut the tip off (so that the body stays more than {:.0} mm from the apex) or end the loft with a small closed section instead of a point",
                    6.0 * thickness
                ),
            ));
        }
        let issues = ck_check::validate(&b, 1e-6);
        if !issues.is_empty() {
            return Err(ShellError::detail("shellFailed", format!("the cavity cut off short of the apex left an invalid wall: {} {}", issues[0].code, issues[0].detail)));
        }
    }
    // never hand back a body less valid than the one shelled (a cavity vertex placed off its edge where a hole
    // crosses a curved wall off its axis, solidcore #1528)
    let issues = ck_check::validate(&b, 1e-6);
    if !issues.is_empty() && issues.len() > ck_check::validate(body, 1e-6).len() {
        let i = &issues[0];
        return Err(ShellError::detail(
            "shellFailed",
            format!(
                "the shell came out as an invalid body ({} at {}: {}): this is a limit of the shell operation for this shape, not a wrong input; a hole or cut-out that crosses a curved wall off its axis is the usual cause: shell first and add the hole after, or centre the hole on the curved wall's axis",
                i.code, i.entity, i.detail
            ),
        ));
    }
    // a hole whose tube comes near another wall: where the tube runs into that wall's offset the cavity built here leaves the
    // overlap out (a body that holds the volume of the shell without the crossing); the hole-tube construction must agree
    if !outward && near_poles.is_empty() {
        let wall = |f: FaceId| over.iter().find(|(g, _)| *g == f).map_or(t, |&(_, v)| v);
        if let Some(why) = crate::shell_hole::tube_construction_disagrees(body, open, &wall, tol, &b) {
            return Err(ShellError::detail(
                "shellTooThick",
                format!("{WALLS_MEET} (the tube the wall leaves around a hole runs into another wall: {why}; the merged wall is built and checked only on a body of flat faces with through holes)"),
            ));
        }
    }
    Ok(b)
}

/// Inward shell of `body` whose cavity is the offset of `sharp` instead of `body` itself: `sharp` is `body` with the convex
/// rounds the wall consumes (radius at most their wall) deleted and their neighbours run on to meet sharply. A ball of radius
/// the wall rolled inside `body` reaches no point of the corner a round cut off that it would not reach in `sharp`, so the
/// cavity of the two is the same set, and the offset of `sharp` has no face that closes up. Faces are matched by name:
/// `sharp_open` are the opened faces in `sharp`, `wall(f)` the wall of face `f` of `sharp`. The cavity is cut from `body`
/// itself, so the outside keeps its rounds. The checks are those of the ordinary shell (walls that cross or touch, a body
/// less valid than the one shelled).
pub fn shell_with_cavity_of(body: &Body, sharp: &Body, sharp_open: &[FaceId], wall: &dyn Fn(FaceId) -> f64, tol: f64) -> Result<Body, ShellError> {
    let freeform = body.face_ids().any(|f| matches!(body.face(f).surface, Surface::BSpline(_) | Surface::Screw { .. } | Surface::Revolution { .. } | Surface::Extrusion { .. } | Surface::Offset { .. }));
    let tol = if freeform { tol.max(1e-3) } else { tol };
    let tmax = sharp.face_ids().filter(|f| !sharp_open.contains(f)).map(|f| wall(f)).fold(0.0f64, f64::max);
    if !(tmax > 0.0) || !tmax.is_finite() {
        return Err(ShellError::code("invalidValue"));
    }
    let ov = (0.25 * tmax).max(tmax.min(10.0 * tol));
    let cav = offset_body(sharp, &|f| if sharp_open.contains(&f) { ov } else { -wall(f) }).map_err(from_offset)?;
    // a face of `body` and the offset of the face of `sharp` with its name are parallel: they never intersect
    let pairs: Vec<(FaceId, FaceId)> = body
        .face_ids()
        .filter_map(|a| {
            let m: Vec<FaceId> = cav.face_ids().filter(|&b| cav.face(b).name == body.face(a).name).collect();
            (m.len() == 1).then(|| (a, m[0]))
        })
        .collect();
    let _skip = crate::boolean::imprint::skip_pairs(pairs);
    let out = boolean(body, &cav, Op::Cut, tol).map_err(|e| ShellError::detail("shellFailed", format!("the cavity could not be cut: {e}")))?;
    if out.no_effect || out.body.num_faces() == 0 {
        return Err(ShellError::detail("shellFailed", "the cavity removed nothing from the body"));
    }
    let mut b = out.body;
    b.number_split_faces();
    tolerate_offset_seams(&mut b, body);
    let crossing = ck_check::loop_issues(&b, 1e-6).into_iter().find(|i| matches!(i.code, "LOOP_CROSS" | "LOOP_SELF_INTERSECT"));
    let touching = if crossing.is_none() { crate::shell_check::pinched_wall(&b, 2e-4) } else { None };
    if crossing.is_some() || touching.is_some() {
        let at = crossing.map(|i| i.entity).or(touching).unwrap_or_default();
        return Err(ShellError::detail("shellTooThick", format!("{WALLS_MEET} (at {at})")));
    }
    let issues = ck_check::validate(&b, 1e-6);
    if !issues.is_empty() && issues.len() > ck_check::validate(body, 1e-6).len() {
        return Err(ShellError::detail("shellFailed", format!("{INVALID_RESULT}: {} {} ({} issues in all)", issues[0].code, issues[0].detail, issues.len())));
    }
    Ok(b)
}

/// An edge of `src` whose offset in `cav` (the same topology, element for element) runs the other way: the chord from its
/// first to its last vertex has turned around. A closed edge (one vertex) or one that shrank to a point is not looked at.
fn reversed_edge(src: &Body, cav: &Body) -> Option<ck_topo::body::EdgeId> {
    src.edge_ids().find(|&e| {
        if e.idx() >= cav.edges.len() {
            return false;
        }
        let (a, b) = (src.edge(e), cav.edge(e));
        if a.v0 == a.v1 || b.v0 == b.v1 {
            return false;
        }
        let ca = src.vertex(a.v1).p - src.vertex(a.v0).p;
        let cb = cav.vertex(b.v1).p - cav.vertex(b.v0).p;
        ca.len() > 1e-9 && cb.len() > 1e-9 && ca.dot(cb) < 0.0
    })
}

/// Does a closed wall beside opened planar face `f` reach past its plane (a step: the wall rises from the opening's edge)?
fn wall_rises_past(body: &Body, open: &[FaceId], f: FaceId) -> bool {
    let Some((n, c)) = plane_of(body, f) else { return false };
    let lim = 1e-6 * (1.0 + c.abs());
    for e in body.face_edges(f) {
        for g in body.edge_faces(e) {
            if g == f || open.contains(&g) {
                continue;
            }
            for ge in body.face_edges(g) {
                let ed = body.edge(ge);
                if [ed.v0, ed.v1].iter().any(|&v| body.vertex(v).p.dot(n) - c > lim) {
                    return true;
                }
            }
        }
    }
    false
}

/// Largest gap (mm) between the offset surfaces of two faces that meet tangentially in the shelled body that is recorded as
/// an edge tolerance instead of refused.
const SEAM_TOL: f64 = 3e-3;

/// A lofted (free-form) wall meets its neighbours across seams that are tangent only to the fit tolerance of the loft (the
/// normals differ by 1e-4 rad or so). Offset by a wall `t` the two surfaces then miss each other by `t` x that angle (7e-4 mm
/// for a 2 mm wall of the bottle) at the crease, and the one edge the cavity has there cannot lie on both. Such an edge is
/// recorded as tolerant (its own deviation from its faces, as the healing pass does) instead of the whole shell being refused
/// for a gap of under a micron times the wall. Only edges between a free-form face and its neighbour, only up to [`SEAM_TOL`],
/// and only where the source body had no such deviation itself.
fn tolerate_offset_seams(b: &mut Body, src: &Body) {
    let src_dev = src.edge_ids().map(|e| ck_check::face_deviation(src, e, 8)).fold(0.0f64, f64::max);
    for e in b.edge_ids().collect::<Vec<_>>() {
        let ed = b.edge(e);
        if !(ed.t1 > ed.t0) || !b.edge_faces(e).iter().any(|&f| matches!(b.face(f).surface, Surface::BSpline(_))) {
            continue;
        }
        let scale = 1.0 + ed.curve.eval(ed.t0).len();
        let lim = (1e-6 * scale * 10.0).max(ed.tol).max(src_dev);
        let mut dev = ck_check::face_deviation(b, e, 8);
        if dev > lim {
            dev = dev.max(ck_check::face_deviation(b, e, 32));
        }
        if dev > lim && dev <= SEAM_TOL {
            b.edges[e.idx()].tol = dev * 1.05;
        }
    }
}

/// Two opened planar faces that share an edge and lie on one plane (same outward normal): the start and end caps of a
/// 180 degree revolve. Their offsets are the same plane and the cavity cut is not built for that opening.
fn coplanar_open_pair(b: &Body, open: &[FaceId]) -> Option<(FaceId, FaceId)> {
    for &f in open {
        for e in b.face_edges(f) {
            let fs = b.edge_faces(e);
            let Some(&g) = fs.iter().find(|&&g| g != f) else { continue };
            if fs.len() != 2 || !open.contains(&g) {
                continue;
            }
            if let (Some((nf, cf)), Some((ng, cg))) = (plane_of(b, f), plane_of(b, g)) {
                if nf.dot(ng) > 1.0 - 1e-12 && (cf - cg).abs() < 1e-9 * (1.0 + cf.abs()) {
                    return Some((f.min(g), f.max(g)));
                }
            }
        }
    }
    None
}

/// A plane across a point-ended loft that cuts off its apex: the side the apex is on is dropped.
struct PoleCut {
    face: String,
    /// Unit normal, pointing to the apex.
    n: Vec3,
    /// A point on the plane.
    p: Vec3,
}

/// Outward normal and plane constant of a planar face.
/// The wall of a through hole: a concave cylinder (its outward normal points to the axis) whose rims all lie on planes
/// that continue past the rim (a blind hole's floor is only the disc the rim closes, so it is not a through wall).
/// Opening the body there is built (the cavity's wall is the same cylinder one overshoot nearer the axis); every other
/// curved face stays refused.
/// A sphere or cone face (a dome, or a tapered wall). Cylinders and tori stay refused: they are the walls of rounds and holes.
pub fn is_convex_cap(body: &Body, f: FaceId) -> bool {
    matches!(body.face(f).surface, Surface::Sphere { .. } | Surface::Cone { .. })
}

/// The outside of a cylinder: a convex cylinder face whose rims all lie on planar faces (the curved side of a turned part
/// between its end faces). Opened, the end faces are the walls and nothing joins them.
pub fn is_convex_cylinder_side(body: &Body, f: FaceId) -> bool {
    let face = body.face(f);
    let Surface::Cylinder { frame, .. } = &face.surface else { return false };
    let mut rims = 0;
    // (a whole turn: its seam is an edge of the face; a partial cylinder, such as a round of an edge, is not this)
    if !body.face_edges(f).into_iter().any(|e| body.is_seam(e)) {
        return false;
    }
    for e in body.face_edges(f) {
        if body.is_seam(e) {
            continue;
        }
        let fs = body.edge_faces(e);
        let Some(&g) = fs.iter().find(|&&g| g != f) else { return false };
        if fs.len() != 2 || !matches!(body.face(g).surface, Surface::Plane { .. }) {
            return false;
        }
        rims += 1;
    }
    if rims < 2 {
        return false;
    }
    let ed = body.edge(body.face_edges(f).into_iter().find(|&e| !body.is_seam(e)).unwrap());
    let p = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
    let (u, v, _) = face.surface.closest_point(p);
    let radial = p - frame.o - frame.z * (p - frame.o).dot(frame.z);
    body.outward_normal(f, u, v).dot(radial) > 0.0
}

pub fn is_through_hole_wall(body: &Body, f: FaceId) -> bool {
    hole_wall(body, f) == Some(true)
}

/// A concave cylinder wall ending on planes only that is not a through wall: the wall of a blind hole.
pub fn is_blind_hole_wall(body: &Body, f: FaceId) -> bool {
    hole_wall(body, f) == Some(false)
}

/// `Some(through)` for a concave cylinder whose rims all lie on planes, `None` for anything else.
fn hole_wall(body: &Body, f: FaceId) -> Option<bool> {
    let face = body.face(f);
    let Surface::Cylinder { frame, .. } = &face.surface else { return None };
    let mut rims = 0;
    let mut through = true;
    for e in body.face_edges(f) {
        if body.is_seam(e) {
            continue; // `edge_faces` lists a seam's one face once
        }
        let fs = body.edge_faces(e);
        if fs.len() != 2 {
            return None;
        }
        let g = if fs[0] == f { fs[1] } else { fs[0] };
        if !matches!(body.face(g).surface, Surface::Plane { .. }) {
            return None;
        }
        // a floor that is only the disc closed by this rim (a blind hole) is not an outer face of the body: the hole
        // does not exit there, opening its wall would not remove a tube
        if body.face_edges(g).into_iter().filter(|&ge| !body.is_seam(ge)).all(|ge| body.edge_faces(ge).contains(&f)) {
            through = false;
        }
        rims += 1;
    }
    if rims < 2 {
        return None;
    }
    let ed = body.edge(body.face_edges(f).into_iter().find(|&e| !body.is_seam(e)).unwrap());
    let p = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
    let (u, v, _) = face.surface.closest_point(p);
    let radial = p - frame.o - frame.z * (p - frame.o).dot(frame.z);
    (body.outward_normal(f, u, v).dot(radial) < 0.0).then_some(through)
}

fn plane_of(body: &Body, f: FaceId) -> Option<(Vec3, f64)> {
    match &body.face(f).surface {
        Surface::Plane { frame } => {
            let n = if body.face(f).sense { frame.z } else { -frame.z };
            Some((n, frame.o.dot(n)))
        }
        _ => None,
    }
}

/// The apexes of point-ended lofts that lie within `trigger` of a corner of the body (or inside it),
/// each with the plane that cuts it off `reach` before the apex.
fn near_pole_cuts(body: &Body, t: f64, reach: f64) -> Vec<PoleCut> {
    let trigger = 6.0 * t;
    // (apex, face name, sum of apex - ring centre over the faces meeting there): a cone split into
    // halves has an off-axis centre per half, the sum of both is on the axis
    let mut found: Vec<(Vec3, String, Vec3)> = vec![];
    for f in body.face_ids() {
        let face = body.face(f);
        let Surface::BSpline(_) = &face.surface else { continue };
        let s = &face.surface;
        let ((u0, u1), (v0, v1)) = s.domain();
        for (side, on) in crate::offset::pole_sides(s).into_iter().enumerate() {
            if !on {
                continue;
            }
            // the ring of surface points a fraction `fr` of the domain away from the collapsed side
            let ring = |fr: f64| -> Vec3 {
                let mut c = Vec3::ZERO;
                let n = 24;
                for k in 0..n {
                    let t = k as f64 / n as f64;
                    c = c + match side {
                        0 => s.eval(u0 + fr * (u1 - u0), v0 + t * (v1 - v0)),
                        1 => s.eval(u1 - fr * (u1 - u0), v0 + t * (v1 - v0)),
                        2 => s.eval(u0 + t * (u1 - u0), v0 + fr * (v1 - v0)),
                        _ => s.eval(u0 + t * (u1 - u0), v1 - fr * (v1 - v0)),
                    };
                }
                c * (1.0 / n as f64)
            };
            let apex = match side {
                0 => s.eval(u0, 0.5 * (v0 + v1)),
                1 => s.eval(u1, 0.5 * (v0 + v1)),
                2 => s.eval(0.5 * (u0 + u1), v0),
                _ => s.eval(0.5 * (u0 + u1), v1),
            };
            let nearest = body.vertex_ids().map(|v| body.vertex(v).p.dist(apex)).fold(f64::INFINITY, f64::min);
            if nearest >= trigger {
                continue;
            }
            let Some(centre) = [0.01, 0.02, 0.04, 0.08, 0.16, 0.32, 0.5, 0.8].into_iter().map(ring).find(|c| c.dist(apex) >= reach) else { continue };
            let dir = (apex - centre).normalize();
            match found.iter_mut().find(|e| e.0.dist(apex) < 1e-6 * (1.0 + apex.len())) {
                Some(e) => e.2 = e.2 + dir,
                None => found.push((apex, body.face_id_str(f), dir)),
            }
        }
    }
    found
        .into_iter()
        .filter_map(|(apex, face, sum)| {
            let n = sum.try_normalize()?;
            Some(PoleCut { face, n, p: apex - n * reach })
        })
        .collect()
}

/// `body` with everything on the apex side of the plane (through `p`, normal `n`) cut away.
fn trim_behind(body: &Body, p: Vec3, n0: Vec3, tol: f64) -> Result<(Body, Vec3), String> {
    // a plane square across the axis of a cone coincides with the iso-lines of its fitted surface
    // and the intersection can come out empty: a slightly tilted plane is the same cut for our purpose
    let a = if n0.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let side = n0.cross(a).normalize();
    let mut last = String::new();
    for deg in [0.0f64, 3.0, -3.0, 7.0] {
        let r = deg.to_radians();
        let n = (n0 * r.cos() + side * r.sin()).normalize();
        match trim_plane(body, p, n, tol) {
            Ok(b) => return Ok((b, n)),
            Err(e) => last = e,
        }
    }
    Err(last)
}

fn trim_plane(body: &Body, p: Vec3, n: Vec3, tol: f64) -> Result<Body, String> {
    use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
    let (lo, hi) = body.bbox();
    let half = 2.0 * (hi - lo).len() + 10.0;
    let a = if n.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let x = (a - n * a.dot(n)).normalize();
    let frame = ck_geom::Frame { o: p, x, y: n.cross(x), z: n };
    let c = [ck_geom::Vec2::new(-half, -half), ck_geom::Vec2::new(half, -half), ck_geom::Vec2::new(half, half), ck_geom::Vec2::new(-half, half)];
    let tags = ["t1", "t2", "t3", "t4"];
    let outer = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(tags[i], c[i], c[(i + 1) % 4])).collect());
    let slab = extrude("shellTrim", &Profile::new(frame, vec![ProfileRegion { outer, holes: vec![] }]), ExtrudeOpts::blind(2.0 * half))?;
    let r = boolean(body, &slab, Op::Cut, tol)?;
    if r.no_effect || r.body.num_faces() == 0 || r.body.num_faces() <= body.num_faces() {
        return Err("the cutting plane does not cross the body".into());
    }
    Ok(r.body)
}
