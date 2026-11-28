//! `thread {face, standard, size, class?, length?, hand?, start?, modeled?, clearance?}`:
//! a thread on a cylindrical face (the wall of a hole, or an external shaft).
//!
//! Tables: `crate::threads` (also served by the `threadData` request).
//!
//! * `face`: a cylindrical face name (`F3.S.e2`); concave (the hole wall) is an
//!   internal thread, convex (a shaft) an external one, read from the face. A
//!   face that is not a cylinder is `threadFaceNotCylinder {face, surface}`; a
//!   missing / unresolved face is `missingReference`; a `standard` / `size` that
//!   is not in the tables is `threadSizeUnknown {standard, size, suggestions}`.
//! * `length`: a number or `"full"` (default) = the extent of the face along its
//!   axis; clamped to it. `start`: `"top"` / `"bottom"` = the end of the face with
//!   the higher / lower coordinate along the axis (the axis is oriented so its
//!   dominant world component is positive); default the open end (a hole's mouth,
//!   a shaft's free end), `"top"` when both or neither end is open.
//!   `hand`: `"right"` (default) / `"left"`.
//! * `clearance`: signed mm for a printed fit, positive = looser. It applies to the modeled groove only:
//!   an internal thread's groove reaches `clearance` further out (the nut's major and minor diameters grow by
//!   2 x clearance), an external thread's groove goes `clearance` deeper (the bolt's diameters shrink by
//!   2 x clearance). Negative = tighter, the reverse. `|clearance|` above [`CLEARANCE_MAX`] is `invalidValue`.
//!   The groove stays under 0.9 pitch wide, so a shaft well over the loosened major falls back to cosmetic.
//! * `end`: `"plain"` (default, the groove just stops at the end) or `"chamfer"` (modeled only): a 45 degree lead
//!   chamfer at each open end the thread reaches. External: the shaft end is cut by a cone from the root (minor)
//!   diameter at the end face out to the shaft surface. Internal: a countersink from the major diameter at the mouth
//!   down to the bore. A failed cut leaves the plain end and a `threadEndFallback` warning. The entry says `end`.
//! * Cosmetic (`modeled` false, the default): the geometry is untouched; the
//!   regen result gets an entry in `threads` and, when the face diameter does not
//!   fit the thread, a WARNING `threadDiameterMismatch` in `warnings` (not an
//!   error: the document still regenerates).
//! * Modeled: see [`model`] (the cut is retried at up to three helix starts; a second thread over the same stretch of a face is refused early); falls back to cosmetic with a `threadModelFallback`
//!   warning when the boolean fails or the model would be unreasonably large.

use super::Brep;
use crate::regen::{codes, FeatureError, RegenError, RegenState};
use crate::threads::{self, ThreadSpec};
use crate::Feature;
use ck_core::linalg::Vec3;
use ck_core::xform::Xform;
use ck_geom::surface::Surface;
use ck_json::{Json, Obj};
use ck_topo::body::Body;

pub const THREAD_SIZE_UNKNOWN: &str = "threadSizeUnknown";
pub const THREAD_FACE_NOT_CYLINDER: &str = "threadFaceNotCylinder";
pub const THREAD_DIAMETER_MISMATCH: &str = "threadDiameterMismatch";
pub const THREAD_MODEL_FALLBACK: &str = "threadModelFallback";
pub const THREAD_END_FALLBACK: &str = "threadEndFallback";

/// Largest `|clearance|` (mm), the same bound the kit's thread panel uses.
pub const CLEARANCE_MAX: f64 = 1.0;

/// Relative tolerance of the diameter check (3 percent).
pub const DIAMETER_TOL: f64 = 0.03;

/// A resolved cylindrical face.
#[derive(Debug, Clone, Copy)]
pub struct CylFace {
    /// A point on the axis.
    pub o: Vec3,
    /// Unit axis, oriented so its dominant world component is positive.
    pub up: Vec3,
    pub radius: f64,
    /// Extent along `up` (coordinates measured from `o`).
    pub lo: f64,
    pub hi: f64,
    pub internal: bool,
    /// The ends (lo, hi) that are open (the hole mouth / the free end of a shaft).
    pub open: [bool; 2],
}

fn missing() -> FeatureError {
    FeatureError::new(codes::MISSING_REFERENCE)
}

fn orient(a: Vec3) -> Vec3 {
    let (ax, ay, az) = (a.x.abs(), a.y.abs(), a.z.abs());
    let dom = if ax >= ay && ax >= az {
        a.x
    } else if ay >= az {
        a.y
    } else {
        a.z
    };
    if dom < 0.0 {
        -a
    } else {
        a
    }
}

/// Resolve a face to its cylinder data.
pub fn cyl_face(b: &Body, name: &str) -> Result<CylFace, FeatureError> {
    let fid = b.find_face(name).ok_or_else(|| crate::refs::missing_face([b], name))?;
    let face = b.face(fid);
    let Surface::Cylinder { frame, r } = &face.surface else {
        return Err(FeatureError::new(THREAD_FACE_NOT_CYLINDER)
            .with("face", Json::Str(name.to_string()))
            .with("surface", Json::Str(face.surface.kind().to_string()))
            .with("hint", Json::Str(format!("{name} is a {} face; a thread goes on a cylindrical face (the wall of a hole or a shaft)", face.surface.kind()))));
    };
    let up = orient(frame.z);
    let o = frame.o;
    // extent along the axis: the face's vertices (end circles lie at constant axial coordinate)
    let mut pts: Vec<Vec3> = vec![];
    for e in b.face_edges(fid) {
        let ed = b.edge(e);
        pts.push(b.vertex(ed.v0).p);
        pts.push(b.vertex(ed.v1).p);
    }
    if pts.is_empty() {
        return Err(missing());
    }
    let s = |p: &Vec3| (*p - o).dot(up);
    let lo = pts.iter().map(s).fold(f64::INFINITY, f64::min);
    let hi = pts.iter().map(s).fold(f64::NEG_INFINITY, f64::max);
    // concave (hole) or convex (shaft): the outward normal at a point of the face against the radial direction
    let p = pts[0];
    let (u, v) = face.surface.closest_param(p);
    let n = b.outward_normal(fid, u, v);
    let rad = (p - o) - up * (p - o).dot(up);
    let internal = n.dot(rad) < 0.0;
    // open ends: the face across the end circle is a plane whose outward normal points away from the extent
    let mut open = [true, true];
    for e in b.face_edges(fid) {
        let ed = b.edge(e);
        let (s0, s1) = (s(&b.vertex(ed.v0).p), s(&b.vertex(ed.v1).p));
        if (s0 - s1).abs() > 1e-6 * (hi - lo).max(1.0) {
            continue; // a seam
        }
        let end = if (s0 - lo).abs() < 1e-6 * (hi - lo).max(1.0) { 0 } else { 1 };
        for g in b.edge_faces(e) {
            if g == fid {
                continue;
            }
            if let Surface::Plane { .. } = b.face(g).surface {
                let np = b.planar_normal(g).dot(up);
                // toward the extent = a blind bottom / a shoulder: closed
                if (end == 0 && np > 0.5) || (end == 1 && np < -0.5) {
                    open[end] = false;
                }
            }
        }
    }
    Ok(CylFace { o, up, radius: *r, lo, hi, internal, open })
}

fn fmt(x: f64) -> String {
    let s = format!("{:.3}", x);
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// Parsed feature fields.
struct Req {
    face: String,
    standard: String,
    size: String,
    class: Option<String>,
    length: Option<f64>,
    left: bool,
    start: Option<bool>,
    modeled: bool,
    /// Signed printed-fit clearance, mm (positive = looser).
    clearance: f64,
    /// `end: "chamfer"`: a 45 degree lead chamfer (external) or countersink (internal) at each open end of a modeled thread.
    chamfer: bool,
}

fn parse(state: &RegenState, f: &Feature) -> Result<Req, FeatureError> {
    let s = |k: &str| f.raw.get(k).and_then(|v| v.as_str()).map(str::to_string);
    let face = s("face").filter(|x| !x.is_empty()).ok_or_else(missing)?;
    let length = match f.raw.get("length") {
        None | Some(Json::Null) => None,
        Some(Json::Str(t)) if t.trim().eq_ignore_ascii_case("full") || t.is_empty() => None,
        Some(_) => {
            let l = state.num(f, "length", 0.0)?;
            if !(l > 0.0) || !l.is_finite() {
                return Err(FeatureError::new(codes::INVALID_VALUE).with("field", Json::Str("length".into())));
            }
            Some(l)
        }
    };
    let left = match s("hand").as_deref() {
        None | Some("right") => false,
        Some("left") => true,
        Some(_) => return Err(FeatureError::new(codes::INVALID_VALUE).with("field", Json::Str("hand".into()))),
    };
    let start = match s("start").as_deref() {
        None => None,
        Some("top") => Some(true),
        Some("bottom") => Some(false),
        Some(_) => return Err(FeatureError::new(codes::INVALID_VALUE).with("field", Json::Str("start".into()))),
    };
    let clearance = state.num(f, "clearance", 0.0)?;
    if !clearance.is_finite() || clearance.abs() > CLEARANCE_MAX {
        return Err(FeatureError::new(codes::INVALID_VALUE).with("field", Json::Str("clearance".into())).with("max", Json::Num(CLEARANCE_MAX)));
    }
    let chamfer = match s("end").as_deref() {
        None | Some("plain") => false,
        Some("chamfer") => true,
        Some(_) => return Err(FeatureError::new(codes::INVALID_VALUE).with("field", Json::Str("end".into())).with("options", Json::Str("plain, chamfer".into()))),
    };
    Ok(Req {
        face,
        standard: s("standard").unwrap_or_default(),
        size: s("size").unwrap_or_default(),
        class: s("class").filter(|c| !c.is_empty()),
        length,
        left,
        start,
        modeled: crate::sketch::jtruthy(f.raw.get("modeled")),
        clearance,
        chamfer,
    })
}

fn size_unknown(r: &Req) -> FeatureError {
    let known = threads::standard_id(&r.standard);
    let mut e = FeatureError::new(THREAD_SIZE_UNKNOWN)
        .with("standard", Json::Str(r.standard.clone()))
        .with("size", Json::Str(r.size.clone()));
    let sugg: Vec<Json> = if known.is_some() && !r.size.is_empty() {
        threads::suggestions(Some(&r.standard), &r.size, 5).into_iter().map(Json::Str).collect()
    } else if known.is_none() {
        threads::STANDARDS.iter().map(|s| Json::Str(s.0.to_string())).collect()
    } else {
        threads::sizes(&r.standard).iter().take(5).map(|t| Json::Str(t.designation.clone())).collect()
    };
    let hint = if known.is_none() {
        format!("unknown thread standard {:?}; use one of metric, metric-fine, UNC, UNF, BSP, BSPT, NPT, Tr, Acme (request threadData lists them)", r.standard)
    } else {
        format!("{:?} is not a {} size; closest: {} (request threadData for the list)", r.size, known.unwrap_or(""), sugg.iter().filter_map(|j| j.as_str()).collect::<Vec<_>>().join(", "))
    };
    e = e.with("suggestions", Json::Arr(sugg)).with("hint", Json::Str(hint));
    e
}

/// The diameter check: `Some(warning)` when the face does not fit the thread.
fn diameter_warning(t: &ThreadSpec, cf: &CylFace) -> Option<FeatureError> {
    let actual = 2.0 * cf.radius;
    let (fits, expected, what) = if cf.internal {
        let by_tap = (actual - t.tap_drill).abs() <= DIAMETER_TOL * t.tap_drill;
        let by_minor = (actual - t.minor_internal).abs() <= DIAMETER_TOL * t.minor_internal;
        (by_tap || by_minor, t.tap_drill, "tap drill")
    } else {
        ((actual - t.major).abs() <= DIAMETER_TOL * t.major, t.major, "major diameter")
    };
    if fits {
        return None;
    }
    let nearest = threads::nearest_for_diameter(t.standard, actual, cf.internal);
    let (noun, fix) = if cf.internal { ("hole", "drill the hole") } else { ("shaft", "turn the shaft") };
    let mut hint = format!("{noun} is {}, {} {what} is {}: {fix} to {}", fmt(actual), t.designation, fmt(expected), fmt(expected));
    if let Some(n) = nearest {
        if n.designation != t.designation {
            let nref = if cf.internal { n.tap_drill } else { n.major };
            hint.push_str(&format!(", or choose {} ({} {})", n.designation, if cf.internal { "tap drill" } else { "major diameter" }, fmt(nref)));
        }
    }
    if t.tapered {
        hint.push_str(" (NPT and BSPT are tapered 1:16; the straight size given is the tap drill at the small end)");
    }
    Some(
        FeatureError::new(THREAD_DIAMETER_MISMATCH)
            .with("expected", Json::Num(round3(expected)))
            .with("actual", Json::Num(round3(actual)))
            .with("size", Json::Str(t.designation.clone()))
            .with("standard", Json::Str(t.standard.to_string()))
            .with("internal", Json::Bool(cf.internal))
            .with("nearest", nearest.map_or(Json::Null, |n| Json::Str(n.designation.clone())))
            .with("hint", Json::Str(hint)),
    )
}

fn round3(x: f64) -> f64 {
    (x * 1000.0).round() / 1000.0
}

fn v3(p: Vec3) -> Json {
    Json::Arr(vec![Json::Num(round6(p.x)), Json::Num(round6(p.y)), Json::Num(round6(p.z))])
}
fn round6(x: f64) -> f64 {
    (x * 1e6).round() / 1e6
}

/// The geometry the feature resolved, for the modeled build and the result entry.
pub struct Placement {
    /// Where the thread starts (on the axis), and the unit direction into the face.
    pub start: Vec3,
    pub dir: Vec3,
    pub length: f64,
    /// Is the start end an open end.
    pub start_open: bool,
    /// Is the far end an open end.
    pub far_open: bool,
}

fn place(cf: &CylFace, req: &Req) -> Placement {
    let full = cf.hi - cf.lo;
    let length = req.length.map_or(full, |l| l.min(full));
    let reaches = length >= full - 1e-9;
    let top = match req.start {
        Some(t) => t,
        None => match cf.open {
            [false, true] => true,
            [true, false] => false,
            _ => true,
        },
    };
    let (s, dir, start_open, far_open) = if top {
        (cf.hi, -cf.up, cf.open[1], cf.open[0] && reaches)
    } else {
        (cf.lo, cf.up, cf.open[0], cf.open[1] && reaches)
    };
    Placement { start: cf.o + cf.up * s, dir, length, start_open, far_open }
}

/// Build the thread on `cf` (cosmetic entry, plus the modeled groove when asked) and return the
/// result entry and the warnings. `id` names the entry; the groove faces are named from the root
/// feature id (up to the first `@`) with the instance suffix (the rest) pushed on.
fn build(br: &mut Brep, state: &mut RegenState, id: &str, req: &Req, spec: &'static ThreadSpec, cf: &CylFace, extra: &[(&str, Json)]) -> (Json, Vec<FeatureError>) {
    let pl = place(cf, req);
    let mut warnings = vec![];
    if let Some(w) = diameter_warning(spec, cf) {
        warnings.push(w);
    }
    let mut modeled = false;
    let mut chamfered = false;
    if req.modeled {
        let (root, suffix) = match id.split_once('@') {
            Some((r, s)) => (r, s),
            None => (id, ""),
        };
        // the clearance moves the groove's major and minor radii (internal out, external in)
        let mut eff = spec.clone();
        let d = 2.0 * req.clearance * if cf.internal { 1.0 } else { -1.0 };
        eff.major += d;
        eff.minor_internal += d;
        eff.minor_external += d;
        eff.pitch_dia += d;
        match model::apply(br, state, root, suffix, &eff, cf, &pl, req.left) {
            Ok(()) => {
                modeled = true;
                if req.chamfer {
                    match model::end_chamfer(br, root, suffix, &eff, cf, &pl) {
                        Ok(n) => chamfered = n > 0,
                        Err(why) => warnings.push(
                            FeatureError::new(THREAD_END_FALLBACK)
                                .with("reason", Json::Str(why.clone()))
                                .with("hint", Json::Str(format!("the thread {} keeps its plain end: {why}", spec.designation))),
                        ),
                    }
                }
            }
            Err(why) => warnings.push(
                FeatureError::new(THREAD_MODEL_FALLBACK)
                    .with("reason", Json::Str(why.clone()))
                    .with("hint", Json::Str(format!("{} stays a cosmetic thread: {why}", spec.designation))),
            ),
        }
    }
    let minor = if cf.internal { spec.minor_internal } else { spec.minor_external };
    let class = req.class.clone().unwrap_or_else(|| (if cf.internal { spec.class_internal } else { spec.class_external }).to_string());
    let mut entry = Obj::new()
        .put("id", id)
        .put("face", req.face.as_str())
        .put("standard", spec.standard)
        .put("size", spec.designation.as_str())
        .put("class", class.as_str())
        .put("pitch", round6(spec.pitch))
        .put("major", round6(spec.major))
        .put("minor", round6(minor))
        .put("pitchDiameter", round6(spec.pitch_dia))
        .put("angle", spec.angle)
        .put("length", round6(pl.length))
        .put("hand", if req.left { "left" } else { "right" })
        .put("internal", cf.internal)
        .put("modeled", modeled)
        .put("tapered", spec.tapered)
        .put("diameter", round6(2.0 * cf.radius))
        .put("start", v3(pl.start))
        .put("dir", v3(pl.dir));
    if req.modeled {
        // what was asked for (a pattern instance retries the groove even when the source fell back)
        entry = entry.put("modelRequested", true);
    }
    if req.clearance != 0.0 {
        entry = entry.put("clearance", round6(req.clearance));
    }
    if chamfered {
        entry = entry.put("end", "chamfer");
    }
    for (k, v) in extra {
        entry = entry.put(k, v.clone());
    }
    (entry.build(), warnings)
}

/// `thread`.
pub fn exec_thread(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    // a thread read back from a file (profile and screw given outright): see `model::explicit`
    if let Some(ex) = f.raw.get("explicit") {
        return model::explicit(br, state, f, ex);
    }
    let req = parse(state, f)?;
    let body = br.body.as_ref().ok_or_else(missing)?;
    let cf = cyl_face(body, &req.face)?;
    let spec = threads::find(&req.standard, &req.size).ok_or_else(|| size_unknown(&req))?;
    let (entry, warnings) = build(br, state, &f.id, &req, spec, &cf, &[]);
    state.result.put_thread(&f.id, entry);
    state.result.warnings.retain(|w| w.feature != f.id);
    for w in warnings {
        state.result.warnings.push(RegenError { feature: f.id.clone(), error: w });
    }
    // a pattern / mirror of the host that ran before this thread copies it too
    super::pattern::carry_into_earlier(br, state, f);
    Ok(())
}

pub const THREAD_NOT_CARRIED: &str = "threadNotCarried";

/// The feature a thread entry hangs on: the pattern / mirror that made the instance face
/// (`F4.S.h1@F7.2` -> `F7`), else the feature that made the face (`F4.S.h1` -> `F4`).
pub fn host_of(face: &str) -> &str {
    match face.rfind('@') {
        Some(i) => face[i + 1..].split('.').next().unwrap_or(""),
        None => face.split('.').next().unwrap_or(""),
    }
}

fn pt(j: Option<&Json>) -> Option<Vec3> {
    let a = j?.as_vec3()?;
    Some(Vec3::new(a[0], a[1], a[2]))
}

fn not_carried(src: &Json, new_face: &str, reason: String) -> FeatureError {
    let tid = src.get_str("id").unwrap_or("");
    FeatureError::new(THREAD_NOT_CARRIED)
        .with("thread", Json::Str(tid.to_string()))
        .with("face", Json::Str(new_face.to_string()))
        .with("reason", Json::Str(reason.clone()))
        .with("hint", Json::Str(format!("the copy of thread {tid} on {new_face} was not made: {reason}")))
}

/// Carry the thread entry `src` onto the instance made by `x` (a pattern step or a mirror):
/// the new entry is named `<id>@<label>` on the face `<face>@<label>` and flagged `instanceOf`.
/// With `rebuild` the thread is rebuilt on the instance face in the current body (a cosmetic
/// entry, or the groove again when it was asked modeled); without it only the entry is
/// transformed (the instance geometry already exists, as in a whole-body mirror).
/// The hand is kept (a mirrored right-hand thread is again right-hand) unless the geometry
/// itself was mirrored (`!rebuild` and modeled).
pub fn carry(br: &mut Brep, state: &mut RegenState, src: &Json, x: &Xform, label: &str, pattern: &str, rebuild: bool, mirrored: bool) -> Result<(), FeatureError> {
    let face = src.get_str("face").unwrap_or("");
    let new_face = format!("{face}@{label}");
    let tid = src.get_str("id").unwrap_or("");
    let new_id = format!("{tid}@{label}");
    let (Some(start), Some(dir)) = (pt(src.get("start")), pt(src.get("dir"))) else {
        return Err(not_carried(src, &new_face, "the source entry has no placement".into()));
    };
    let (start, dir) = (x.apply_point(start), x.apply_vec(dir));
    let root = src.get_str("instanceOf").unwrap_or(tid).to_string();
    let left = src.get_str("hand") == Some("left");
    let extra = [("instanceOf", Json::Str(root)), ("pattern", Json::Str(pattern.to_string())), ("instance", Json::Str(label.to_string()))];
    if !rebuild {
        let mut j = src.clone();
        j.set("id", new_id.as_str());
        j.set("face", new_face.as_str());
        j.set("start", v3(start));
        j.set("dir", v3(dir));
        if mirrored && src.get_bool("modeled") == Some(true) {
            j.set("hand", if left { "right" } else { "left" });
        }
        for (k, v) in extra {
            j.set(k, v);
        }
        state.result.put_thread(&new_id, j);
        return Ok(());
    }
    let body = br.body.as_ref().ok_or_else(missing)?;
    let cf = cyl_face(body, &new_face).map_err(|e| not_carried(src, &new_face, e.describe()))?;
    let spec = threads::find(src.get_str("standard").unwrap_or(""), src.get_str("size").unwrap_or("")).ok_or_else(|| not_carried(src, &new_face, "unknown thread size".into()))?;
    // the same physical end: the instance end nearest to the transformed start
    let mid = 0.5 * (cf.lo + cf.hi);
    let top = (start - cf.o).dot(cf.up) > mid;
    let length = src.get_f64("length").filter(|l| *l > 0.0);
    let req = Req {
        face: new_face.clone(),
        standard: spec.standard.to_string(),
        size: spec.designation.clone(),
        class: src.get_str("class").map(str::to_string),
        length,
        left,
        start: Some(top),
        modeled: src.get_bool("modelRequested") == Some(true) || src.get_bool("modeled") == Some(true),
        clearance: src.get_f64("clearance").unwrap_or(0.0),
        chamfer: src.get_str("end") == Some("chamfer"),
    };
    let (entry, warnings) = build(br, state, &new_id, &req, spec, &cf, &extra);
    state.result.put_thread(&new_id, entry);
    for w in warnings {
        if w.code == THREAD_DIAMETER_MISMATCH {
            continue; // the source already says it
        }
        state.result.warnings.push(RegenError { feature: pattern.to_string(), error: w.with("thread", Json::Str(new_id.clone())) });
    }
    Ok(())
}

pub mod model {
    //! Modeled threads: a helical groove (a trapezoid swept along a screw motion about the
    //! face axis) cut from the body.
    //!
    //! Groove width at radius r (axial), flank half-angle a = angle / 2:
    //! * internal: `g(r) = fm P + 2 (r_major - r) tan a`  (narrowest at the root, the major);
    //! * external: `g(r) = (1 - fm) P - 2 (r_major - r) tan a`  (widest at the crest, the major);
    //! with `fm` the flat fraction of the profile (P/8 ISO / UN, ...). SIMPLIFICATION: straight
    //! flanks and flat crests / roots, no rounded roots; the groove reaches from the minor (external)
    //! or from just inside the bore (internal) to the major (internal) or just outside the shaft
    //! (external).
    use super::*;
    use crate::features::extrude::Combine;
    use ck_geom::{Frame, Vec2};
    use ck_ops::sweep::{sweep_motion, Motion};
    use ck_topo::body::{FaceName, Role};
    use ck_topo::make::{Profile, ProfileLoop, ProfileRegion, ProfileSeg};

    /// More turns than this are not modeled (the sweep and the boolean grow with the turns).
    pub const MAX_TURNS: f64 = 60.0;
    /// Axial width of the groove never exceeds this fraction of the pitch (turns must not touch).
    const MAX_WIDTH: f64 = 0.9;

    /// Flat fraction of the profile at the major diameter.
    fn flat(spec: &ThreadSpec) -> f64 {
        match spec.standard {
            "BSP" => 0.1665,
            "Tr" => 0.366,
            "Acme" => 0.3707,
            _ => 0.125,
        }
    }

    /// The groove cross-section (radial r, axial s) as four vertices, CCW:
    /// `[(r_a, -w_a/2), (r_b, -w_b/2), (r_b, +w_b/2), (r_a, +w_a/2)]`. Returns it with the axial
    /// half-width bound.
    pub struct Groove {
        pub pts: [(f64, f64); 4],
        /// Largest axial half-width.
        pub half: f64,
        /// Volume per pitch of axial length (ring integral of the groove width).
        pub per_pitch: f64,
    }

    /// Ring integral of the groove width over `[ra, rb]`: ∫ g(r) 2π r dr (exact for the linear g).
    fn ring(g: &dyn Fn(f64) -> f64, ra: f64, rb: f64) -> f64 {
        // g is linear in r: Simpson is exact for g(r) r
        let (ga, gm, gb) = (g(ra), g(0.5 * (ra + rb)), g(rb));
        let rm = 0.5 * (ra + rb);
        std::f64::consts::TAU * (rb - ra) / 6.0 * (ga * ra + 4.0 * gm * rm + gb * rb)
    }

    pub fn groove(spec: &ThreadSpec, internal: bool, radius: f64) -> Result<Groove, String> {
        let p = spec.pitch;
        let tn = (spec.angle.to_radians() * 0.5).tan();
        let fm = flat(spec);
        let r_maj = spec.major * 0.5;
        let eps = 0.1 * p;
        if internal {
            let g = |r: f64| fm * p + 2.0 * (r_maj - r) * tn;
            if radius >= r_maj - 0.02 * p {
                return Err(format!("the bore (diameter {}) is not smaller than the {} major diameter {}; there is nothing to cut", super::fmt(2.0 * radius), spec.designation, super::fmt(spec.major)));
            }
            let r_lim = r_maj - (MAX_WIDTH - fm) * p / (2.0 * tn);
            let r_in = (radius - eps).max(r_lim);
            if r_in > radius - 0.02 * p {
                return Err(format!(
                    "the bore (diameter {}) is too small for the groove of {} to reach it (needs a diameter of at least {})",
                    super::fmt(2.0 * radius), spec.designation, super::fmt(2.0 * (r_lim + 0.02 * p))
                ));
            }
            let (wa, wb) = (g(r_in), g(r_maj));
            Ok(Groove { pts: [(r_in, -wa / 2.0), (r_maj, -wb / 2.0), (r_maj, wb / 2.0), (r_in, wa / 2.0)], half: wa / 2.0, per_pitch: ring(&g, radius, r_maj) })
        } else {
            let g = |r: f64| (1.0 - fm) * p - 2.0 * (r_maj - r) * tn;
            let r_min = spec.minor_external * 0.5;
            // keep the root groove at least 0.1 P wide and the outer end under MAX_WIDTH
            let r_root = r_min.max(r_maj - ((1.0 - fm) * p - 0.1 * p) / (2.0 * tn));
            let r_lim = r_maj + (MAX_WIDTH - (1.0 - fm)) * p / (2.0 * tn);
            let r_out = (radius + eps).min(r_lim);
            if r_out < radius + 0.02 * p {
                return Err(format!(
                    "the shaft (diameter {}) is too far over the {} major diameter {} for the groove to clear it",
                    super::fmt(2.0 * radius), spec.designation, super::fmt(spec.major)
                ));
            }
            if r_out <= r_root + 0.05 * p {
                return Err(format!("the shaft (diameter {}) is smaller than the {} root diameter; there is nothing to cut", super::fmt(2.0 * radius), spec.designation));
            }
            let (wa, wb) = (g(r_root), g(r_out));
            Ok(Groove { pts: [(r_root, -wa / 2.0), (r_out, -wb / 2.0), (r_out, wb / 2.0), (r_root, wa / 2.0)], half: wb.max(wa) / 2.0, per_pitch: ring(&g, r_root, radius.min(r_out)) })
        }
    }

    fn radial_for(d: Vec3) -> Vec3 {
        // the world axis least aligned with d, made perpendicular
        let a = if d.x.abs() <= d.y.abs() && d.x.abs() <= d.z.abs() {
            Vec3::new(1.0, 0.0, 0.0)
        } else if d.y.abs() <= d.z.abs() {
            Vec3::new(0.0, 1.0, 0.0)
        } else {
            Vec3::new(0.0, 0.0, 1.0)
        };
        (a - d * a.dot(d)).normalize()
    }

    /// Build the groove solid for a thread; faces named `<id>.T<k>`.
    pub fn tool(id: &str, spec: &ThreadSpec, cf: &CylFace, pl: &Placement, left: bool) -> Result<(Body, Groove), String> {
        tool_at(id, spec, cf, pl, left, 0.0)
    }

    /// Helix starts tried, in order (`phase`: turns round the axis, which also sets how far the groove overshoots an
    /// open end, `0.8 * phase` pitches at the start and `1.04 * phase` at the far end). The first is the default.
    /// Where the groove's flank meets the body's rim, or its end meets a face, the boolean can fail to close the
    /// intersection for one position and not for the next (a 30 mm shaft with M10x1 failed, 29 and 31 mm did not);
    /// the same thread (pitch, hand, extent) at another start then cuts.
    pub const PHASES: [f64; 3] = [0.0, 0.37, 0.71];

    /// [`tool`] with the helix started at `phase` (see [`PHASES`]).
    pub fn tool_at(id: &str, spec: &ThreadSpec, cf: &CylFace, pl: &Placement, left: bool, phase: f64) -> Result<(Body, Groove), String> {
        let gr = groove(spec, cf.internal, cf.radius)?;
        let p = spec.pitch;
        let d = pl.dir;
        // centre line of the helix along the axis: from s0 to s1 (distance from the start end into the face)
        let margin = 0.05 * p;
        let more = 0.8 * phase * p;
        let s0 = if pl.start_open { -(gr.half + 0.5 * p + more) } else { gr.half + margin };
        let s1 = if pl.far_open { pl.length + gr.half + 0.5 * p + 1.3 * more } else { pl.length - gr.half - margin };
        let travel = s1 - s0;
        if !(travel > 0.5 * p) {
            return Err(format!("the thread length {} is shorter than one groove ({})", super::fmt(pl.length), super::fmt(2.0 * gr.half + 0.5 * p)));
        }
        let turns = travel / p;
        if turns > MAX_TURNS {
            return Err(format!("{} turns; modeled threads are limited to {} turns (shorten the length)", turns.round(), MAX_TURNS));
        }
        let o = pl.start + d * s0;
        let x0 = radial_for(d);
        let (sn, cs) = (std::f64::consts::TAU * phase).sin_cos();
        let x = x0 * cs + d.cross(x0) * sn;
        let fr = Frame { o, x, y: d, z: x.cross(d) };
        let segs: Vec<ProfileSeg> = (0..4)
            .map(|i| {
                let (a, b) = (gr.pts[i], gr.pts[(i + 1) % 4]);
                ProfileSeg::line(&format!("t{i}"), Vec2::new(a.0, a.1), Vec2::new(b.0, b.1))
            })
            .collect();
        let prof = Profile::new(fr, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized();
        let angle = std::f64::consts::TAU * turns * if left { -1.0 } else { 1.0 };
        let mut body = sweep_motion(id, &prof, Motion::Screw { o, a: d, angle, rise: travel })?;
        for f in body.faces.iter_mut().filter(|f| f.alive) {
            let k = match &f.name.role {
                Role::Side(t) => t.trim_start_matches('t').parse::<u32>().unwrap_or(0),
                Role::Cap(k) => 4 + *k,
                _ => continue,
            };
            f.name = FaceName::other(id, &format!("T{k}"));
        }
        Ok((body, gr))
    }


    /// The ring a lead chamfer removes at one end, as the revolved triangle `(r, s)` (`s` inward from the end face).
    /// External: the material outside the 45 degree cone that starts at `r_end` on the end face and meets the shaft
    /// radius `rad`. Internal: the material inside the cone that opens to `r_mouth` on the end face and meets the bore
    /// radius `rad`. Returns the triangle and the volume of the revolved solid (Pappus, the part inside the body).
    fn end_tri(internal: bool, rad: f64, r_edge: f64, e: f64, depth_cap: f64) -> Option<([(f64, f64); 3], f64)> {
        if internal {
            // r_edge = mouth radius; the cone r = r_edge - s reaches the bore at c = r_edge - rad
            let c = r_edge - rad;
            if !(c > 1e-6) || c > depth_cap {
                return None;
            }
            let r_in = rad - 0.5 * e.min(rad);
            let tri = [(r_in, -e), (r_edge + e, -e), (r_in, r_edge - r_in)];
            // volume between the bore and the cone, s in [0, c]: pi/3 * c * (r_edge^2 + r_edge rad + rad^2) - pi rad^2 c
            let v = std::f64::consts::PI * c * ((r_edge * r_edge + r_edge * rad + rad * rad) / 3.0 - rad * rad);
            Some((tri, v))
        } else {
            // r_edge = radius of the cone on the end face; the cone r = r_edge + s reaches the shaft at c = rad - r_edge
            let c = rad - r_edge;
            if !(c > 1e-6) || c > depth_cap {
                return None;
            }
            let tri = [(r_edge - e, -e), (rad + e, -e), (rad + e, rad - r_edge + e)];
            let v = std::f64::consts::PI * c * (rad * rad - (r_edge * r_edge + r_edge * rad + rad * rad) / 3.0);
            Some((tri, v))
        }
    }

    /// `end: "chamfer"`: cut the 45 degree lead chamfer (external) or countersink (internal) at each open end the
    /// thread reaches. Returns how many ends were cut (0 when the thread reaches no open end). The cut is checked
    /// against the cone's own volume.
    pub fn end_chamfer(br: &mut Brep, id: &str, suffix: &str, spec: &ThreadSpec, cf: &CylFace, pl: &Placement) -> Result<usize, String> {
        let p = spec.pitch;
        let e = 0.1 * p;
        // the end face sits at s = 0 from the start; the far end at s = length, looking back along -dir
        let mut ends: Vec<(&str, Vec3, Vec3)> = vec![];
        if pl.start_open {
            ends.push(("E0", pl.start, pl.dir));
        }
        if pl.far_open {
            ends.push(("E1", pl.start + pl.dir * pl.length, -pl.dir));
        }
        let (rad, r_edge) = if cf.internal { (cf.radius, 0.5 * spec.major) } else { (cf.radius, (0.5 * spec.minor_external - 0.03 * p).max(0.0)) };
        let cap = 0.5 * pl.length;
        let Some((tri, want)) = end_tri(cf.internal, rad, r_edge, e, cap) else {
            return if ends.is_empty() { Ok(0) } else { Err("the chamfer does not fit: the shaft or bore is not wider than the thread's minor / major diameter, or the thread is too short".to_string()) };
        };
        let before = br.body.clone().ok_or("no solid")?;
        let v0 = ck_topo::mass::mass_props(&before).volume;
        let bad0 = ck_check::validate(&before, 1e-6).len();
        let mut n = 0;
        for (tag, o, d) in ends {
            let x0 = radial_for(d);
            let fr = Frame { o, x: x0, y: d, z: x0.cross(d) };
            let segs: Vec<ProfileSeg> = (0..3)
                .map(|i| {
                    let (a, b) = (tri[i], tri[(i + 1) % 3]);
                    ProfileSeg::line(&format!("t{i}"), Vec2::new(a.0, a.1), Vec2::new(b.0, b.1))
                })
                .collect();
            let prof = Profile::new(fr, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized();
            let mut tool = ck_topo::make::revolve::revolve(&format!("{id}.{tag}"), &prof, o, d, 0.0, std::f64::consts::TAU).map_err(|e| format!("the chamfer tool could not be built ({e})"))?;
            for f in tool.faces.iter_mut().filter(|f| f.alive) {
                let k = match &f.name.role {
                    Role::Side(t) => t.trim_start_matches('t').parse::<u32>().unwrap_or(0),
                    Role::Cap(k) => 3 + *k,
                    _ => continue,
                };
                f.name = FaceName::other(id, &format!("{tag}{k}"));
            }
            if !suffix.is_empty() {
                tool.push_instance(suffix);
            }
            if let Err(err) = br.combine(&tool, Combine::Cut, false) {
                br.body = Some(before);
                return Err(format!("the chamfer could not be cut ({})", err.describe()));
            }
            n += 1;
        }
        let after = br.body.as_ref().unwrap();
        let dv = v0 - ck_topo::mass::mass_props(after).volume;
        let want = want * n as f64;
        let ok = dv > 0.2 * want && dv < 1.3 * want && ck_check::validate(after, 1e-6).len() <= bad0 && after.num_lumps() == before.num_lumps();
        if !ok {
            let why = format!("the chamfer removed {} mm3, expected about {}, or left an invalid solid", super::fmt(dv), super::fmt(want));
            br.body = Some(before);
            return Err(why);
        }
        Ok(n)
    }

    pub fn apply(br: &mut Brep, state: &mut RegenState, id: &str, suffix: &str, spec: &ThreadSpec, cf: &CylFace, pl: &Placement, left: bool) -> Result<(), String> {
        if spec.tapered {
            return Err(format!("{} is a tapered (1:16) thread; modeled tapered threads are not built", spec.designation));
        }
        let before = br.body.clone().ok_or("no solid")?;
        let v0 = ck_topo::mass::mass_props(&before).volume;
        // a groove over an earlier modeled thread of the same face crosses its turns: the boolean's work grows with
        // the product of the two turn counts, so refuse early what it cannot finish, and try one way only
        let cross = crossing(state, spec, cf, pl);
        if let Some((tid, old_turns, new_turns)) = &cross {
            let work = old_turns * new_turns;
            if work > CROSS_WORK_MAX {
                return Err(format!(
                    "this groove ({} turns) would cross the modeled groove of thread {tid} ({} turns) on the same stretch of the face: {} turn crossings, over the {} the boolean is tried on; thread the two over shorter or separate stretches (a length) or give one of them a coarser pitch",
                    new_turns.round(), old_turns.round(), work.round(), CROSS_WORK_MAX
                ));
            }
        }
        let phases: &[f64] = if cross.is_some() { &PHASES[..1] } else { &PHASES };
        let mut why = String::new();
        for &ph in phases {
            br.body = Some(before.clone());
            match try_cut(br, id, suffix, spec, cf, pl, left, ph, &before, v0) {
                Ok(()) => return Ok(()),
                Err((retry, w)) => {
                    br.body = Some(before.clone());
                    if why.is_empty() {
                        why = w;
                    }
                    if !retry {
                        break; // the reason does not depend on where the helix starts
                    }
                }
            }
        }
        if phases.len() > 1 && why.starts_with("the groove could not be cut") {
            why = format!("{why}; the same groove started at {} other positions round the axis failed too", phases.len() - 1);
        }
        Err(why)
    }

    /// Most turn crossings (turns of the new groove x turns of the old one over the shared stretch) of a second
    /// modeled thread on the same face that is still tried.
    pub const CROSS_WORK_MAX: f64 = 36.0;

    /// The modeled thread already on this face that the new groove overlaps: `(id, its turns, the new turns)` over the
    /// stretch both cover (the largest overlap when several).
    fn crossing(state: &RegenState, spec: &ThreadSpec, cf: &CylFace, pl: &Placement) -> Option<(String, f64, f64)> {
        let mut best: Option<(String, f64, f64)> = None;
        for (tid, e) in state.result.threads.iter() {
            if e.get_bool("modeled") != Some(true) {
                continue;
            }
            let (Some(st), Some(dr), Some(len), Some(pitch), Some(dia)) = (pt(e.get("start")), pt(e.get("dir")), e.get_f64("length"), e.get_f64("pitch"), e.get_f64("diameter")) else {
                continue;
            };
            let along = dr.dot(pl.dir);
            if along.abs() < 1.0 - 1e-6 || (dia - 2.0 * cf.radius).abs() > 1e-4 * dia.max(1.0) {
                continue;
            }
            let off = st - pl.start;
            if (off - pl.dir * off.dot(pl.dir)).len() > 1e-4 * dia.max(1.0) {
                continue;
            }
            let a = off.dot(pl.dir);
            let (lo, hi) = if along > 0.0 { (a, a + len) } else { (a - len, a) };
            let ov = hi.min(pl.length) - lo.max(0.0);
            if ov <= 0.0 {
                continue;
            }
            let (ot, nt) = (ov / pitch, ov / spec.pitch);
            if best.as_ref().map_or(true, |b| ot * nt > b.1 * b.2) {
                best = Some((tid.clone(), ot, nt));
            }
        }
        best
    }

    #[allow(clippy::too_many_arguments)]
    fn try_cut(br: &mut Brep, id: &str, suffix: &str, spec: &ThreadSpec, cf: &CylFace, pl: &Placement, left: bool, phase: f64, before: &Body, v0: f64) -> Result<(), (bool, String)> {
        let (mut tool, gr) = tool_at(id, spec, cf, pl, left, phase).map_err(|e| (false, e))?;
        if !suffix.is_empty() {
            tool.push_instance(suffix);
        }
        if let Err(e) = br.combine(&tool, Combine::Cut, false) {
            return Err((true, format!("the groove could not be cut ({})", e.describe())));
        }
        let after = br.body.as_ref().unwrap();
        let v1 = ck_topo::mass::mass_props(after).volume;
        // the removed volume must be close to the analytic groove (per pitch x turns of the threaded length)
        let want = gr.per_pitch * pl.length / spec.pitch;
        let dv = v0 - v1;
        if !(dv > 0.4 * want && dv < 1.6 * want) {
            return Err((true, format!("the cut removed {} mm3, expected about {}", super::fmt(dv), super::fmt(want))));
        }
        if ck_check::validate(after, 1e-6).len() > ck_check::validate(before, 1e-6).len() {
            return Err((true, "the cut produced an invalid solid".to_string()));
        }
        if after.num_lumps() != before.num_lumps() {
            return Err((true, "the cut split the body".to_string()));
        }
        Ok(())
    }

    /// `explicit: {o, axis, x, profile: [[r, s], ...], angle, rise, op: "add" | "cut"}` (a thread read back from a
    /// file, e.g. a SolidWorks modelled thread; no face, standard or size): the closed polygon `profile` (radius
    /// from the axis along `x`, distance along `axis` from `o`) carried by a screw motion about the axis through `o`
    /// (turn `angle` radians about `axis`, advance `rise` along it; both signed, so the hand is the sign of
    /// `angle * rise`) and united with the body (`add`) or cut from it (`cut`). Faces `<id>.T<k>`.
    pub fn explicit(br: &mut Brep, _state: &mut RegenState, f: &Feature, ex: &Json) -> Result<(), FeatureError> {
        let bad = |field: &str| FeatureError::new(codes::INVALID_VALUE).with("field", Json::Str(field.to_string()));
        let v3 = |k: &str| ex.get(k).and_then(|j| j.as_vec3()).map(|a| Vec3::new(a[0], a[1], a[2])).ok_or_else(|| bad(k));
        let (o, axis, x) = (v3("o")?, v3("axis")?.try_normalize().ok_or_else(|| bad("axis"))?, v3("x")?);
        let x = (x - axis * x.dot(axis)).try_normalize().ok_or_else(|| bad("x"))?;
        let (angle, rise) = (ex.get_f64("angle").ok_or_else(|| bad("angle"))?, ex.get_f64("rise").ok_or_else(|| bad("rise"))?);
        if !(angle.abs() > 1e-9) || !angle.is_finite() || !rise.is_finite() || angle.abs() / std::f64::consts::TAU > 200.0 {
            return Err(bad("angle"));
        }
        let pts: Vec<(f64, f64)> = ex
            .get_arr("profile")
            .ok_or_else(|| bad("profile"))?
            .iter()
            .map(|p| p.as_arr().and_then(|a| Some((a.first()?.as_f64()?, a.get(1)?.as_f64()?))))
            .collect::<Option<_>>()
            .ok_or_else(|| bad("profile"))?;
        if pts.len() < 3 {
            return Err(bad("profile"));
        }
        let add = ex.get_str("op") != Some("cut");
        let fail = |why: String| FeatureError::new(THREAD_MODEL_FALLBACK).with("reason", Json::Str(why.clone())).with("hint", Json::Str(format!("the thread {} could not be built: {why}", f.id)));
        let n = pts.len();
        // `tail` (turns): the last turns are swept and united as a piece of their own. One tool of 60 turns is as easy
        // to unite as a short one until a face of the body (a shoulder the thread runs into) cuts across its end:
        // the intersection curves of its long free-form faces then do not close, those of a short tool do
        let turns = angle.abs() / std::f64::consts::TAU;
        let tail = ex.get_f64("tail").filter(|t| *t > 0.0 && *t < turns).unwrap_or(0.0);
        let cuts: Vec<f64> = if tail > 0.0 { vec![0.0, 1.0 - tail / turns, 1.0] } else { vec![0.0, 1.0] };
        let e2 = axis.cross(x);
        let mut tools = vec![];
        for i in 0..cuts.len() - 1 {
            let (f0, f1) = (cuts[i], cuts[i + 1]);
            let (t0, r0) = (angle * f0, rise * f0);
            let (xi, oi) = (x * t0.cos() + e2 * t0.sin(), o + axis * r0);
            let fr = Frame { o: oi, x: xi, y: axis, z: xi.cross(axis) };
            let segs: Vec<ProfileSeg> = (0..n).map(|i| ProfileSeg::line(&format!("t{i}"), Vec2::new(pts[i].0, pts[i].1), Vec2::new(pts[(i + 1) % n].0, pts[(i + 1) % n].1))).collect();
            let prof = Profile::new(fr, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized();
            let mut tool = sweep_motion(&f.id, &prof, Motion::Screw { o: oi, a: axis, angle: angle * (f1 - f0), rise: rise * (f1 - f0) }).map_err(fail)?;
            for fc in tool.faces.iter_mut().filter(|fc| fc.alive) {
                let k = match &fc.name.role {
                    Role::Side(t) => t.trim_start_matches('t').parse::<u32>().unwrap_or(0),
                    Role::Cap(k) => n as u32 + *k,
                    _ => continue,
                };
                fc.name = FaceName::other(&f.id, &if i == 0 { format!("T{k}") } else { format!("T{k}p{i}") });
            }
            tools.push(tool);
        }
        let before = br.body.clone().ok_or_else(missing)?;
        let (lumps, bad_faces) = (before.num_lumps(), ck_check::validate(&before, 1e-6).len());
        let v0 = ck_topo::mass::mass_props(&before).volume;
        let restore = |br: &mut Brep, b: &Body, why: String| {
            br.body = Some(b.clone());
            Err(fail(why))
        };
        for tool in &tools {
            if let Err(e) = br.combine(tool, if add { Combine::Add } else { Combine::Cut }, false) {
                return restore(br, &before, format!("the {} failed ({})", if add { "union" } else { "cut" }, e.describe()));
            }
        }
        let after = br.body.as_ref().unwrap();
        let v1 = ck_topo::mass::mass_props(after).volume;
        if (add && !(v1 > v0)) || (!add && !(v1 < v0)) {
            return restore(br, &before, format!("the volume went from {v0} to {v1}"));
        }
        if ck_check::validate(after, 1e-6).len() > bad_faces {
            return restore(br, &before, "the result is not a valid solid".to_string());
        }
        if after.num_lumps() != lumps {
            return restore(br, &before, "the result has a different number of lumps".to_string());
        }
        Ok(())
    }
}
