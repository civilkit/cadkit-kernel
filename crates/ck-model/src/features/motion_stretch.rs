//! `stretch` mate: a display-only axial scale of one part (a spring) between two parallel planar faces on other parts (the seat on
//! the head, `toA`, and the retainer, `toB`, on a part that moves).
//!
//! The mate adds no unknown to the solve. At creation it measures the part's extremes along the shared normal of the two faces
//! (from a fine mesh of the part, so a coil whose wire only touches the faces tangentially works: it needs no face of its own): the
//! free length `L0` between the two extremes and the gap from each extreme to its face. After each motion pose is solved, the
//! distance `D` between the posed faces gives the scale `s = (D - gapA - gapB) / L0`, applied along the axis about the seat-end
//! extreme, so the seat end stays where it is and the retainer end stays on the retainer.
//!
//! Every stretched pose is checked independently of that formula before it is returned: the part's mesh points are moved exactly as
//! the viewer will draw them (`place * T(about) * S(axis, s) * T(-about)`) and the extremes measured against the posed faces must
//! keep their gaps; the scale must lie in `[minScale, maxScale]`. Any doubt refuses the pose with a specific reason.
//!
//! Display only: contact, mass, measurements, `sweepDriver` and exports keep the rigid part.

use super::mate::{find_ref, plane_normal, sub_body, Assembly, MateRec, Xf, MATE_GEOMETRY};
use super::mate_kinds::inv;
use super::Brep;
use crate::regen::{self, FeatureError, RegenState};
use crate::Feature;
use ck_core::linalg::Vec3;
use ck_json::{Json, Obj};
use ck_topo::body::Body;
use std::sync::Arc;

/// `toA` and `toB` are not parallel (at creation, or at a pose where their parts turned apart).
pub const MATE_STRETCH_TARGETS_NOT_PARALLEL: &str = "mateStretchTargetsNotParallel";
/// The mate's `axis` does not agree with the shared normal of `toA` and `toB`.
pub const MATE_STRETCH_AXIS_MISMATCH: &str = "mateStretchAxisMismatch";
/// The scale a pose needs is outside `[minScale, maxScale]`, or the two faces met or crossed.
pub const MATE_STRETCH_SCALE_OUT_OF_BAND: &str = "mateStretchScaleOutOfBand";
/// The independent check of the stretched part failed: its ends do not land on the faces.
pub const MATE_STRETCH_CHECK_FAILED: &str = "mateStretchCheckFailed";
/// The stretched part is moved by a driver, or moved relative to the part of `toA`.
pub const MATE_STRETCH_PART_MOVED: &str = "mateStretchPartMoved";
/// The stretched part lies on a closed loop of mates.
pub const MATE_STRETCH_IN_LOOP: &str = "mateStretchInLoop";
/// A second stretch mate on a part that already has one.
pub const MATE_STRETCH_TWICE: &str = "mateStretchTwice";
/// A face of the stretch (`toA` / `toB`) is on a part that is itself stretched, or the stretched part carries a face of another
/// stretch: the drawn face would not be where its mates hold it.
pub const MATE_STRETCH_STACKED: &str = "mateStretchStacked";
/// At creation an end of the part is farther from its face than `tol` (an air gap or an overlap).
pub const MATE_STRETCH_GAP_TOO_LARGE: &str = "mateStretchGapTooLarge";
/// An end of the part does not sit on its face: its point projected onto the face's plane lies outside the face's outline.
pub const MATE_STRETCH_OFF_FACE: &str = "mateStretchOffFace";

/// Two normals (or the axis and a normal) count as parallel within this angle (radians).
pub const ANGLE_TOL: f64 = 1e-6;
/// The stretched part may move this far (mm, plus 1e-9 of its size) relative to the part of `toA` and still count as held.
pub const MOVE_TOL: f64 = 1e-6;
const DEFAULT_MIN: f64 = 0.2;
const DEFAULT_MAX: f64 = 5.0;

/// A `stretch` mate as created.
#[derive(Debug, Clone)]
pub struct StretchRec {
    pub id: String,
    /// The stretched component.
    pub part: usize,
    pub to_a: String,
    pub to_b: String,
    /// Components of `toA` and `toB`.
    pub ca: usize,
    pub cb: usize,
    /// The part's placement in the frame of `ca` at creation (`inv(place ca) * place part`).
    pub rel: Xf,
    /// Unit stretch direction in the part's own frame, seat end toward retainer end.
    pub axis: Vec3,
    /// The seat-end extreme in the part's own frame (the point the scale is about).
    pub about: Vec3,
    /// Distance between the two extremes along the axis at creation (mm).
    pub free_length: f64,
    /// Seat extreme to `toA`, `toB` to retainer extreme, along the axis at creation (mm; positive = a gap).
    pub gap_a: f64,
    pub gap_b: f64,
    pub min: f64,
    pub max: f64,
    /// How far each end extreme may lie from its face (mm): `tol`, or by default `max(10 x chord, 1e-3 x free length)`.
    pub tol: f64,
    /// `tol` was given on the mate (an intended air gap), not the default.
    pub tol_given: bool,
    /// Mesh chord of the measurement (mm).
    pub chord: f64,
    /// The part's mesh points (own frame) and their bounding box.
    pub pts: Arc<Vec<Vec3>>,
    pub lo: Vec3,
    pub hi: Vec3,
}

impl StretchRec {
    fn diag(&self) -> f64 {
        (self.hi - self.lo).len()
    }
}

/// The stretch of one part at one pose (reply: `places[k].stretch`). `axis` and `about` are in the part's own frame.
#[derive(Debug, Clone, PartialEq)]
pub struct Stretched {
    pub mate: String,
    pub part: usize,
    pub axis: Vec3,
    pub about: Vec3,
    pub s: f64,
    pub free_length: f64,
}

impl Stretched {
    pub fn to_json(&self) -> Json {
        let v = |p: Vec3| Json::Arr(vec![Json::Num(p.x), Json::Num(p.y), Json::Num(p.z)]);
        Obj::new().put("axis", v(self.axis)).put("about", v(self.about)).put("s", self.s).put("freeLength", self.free_length).put("displayOnly", true).build()
    }
}

/// Why a stretch is refused: `error` code, the stretch mate (`mate`), the mates involved (`mates`, the stretch first) and `detail`.
#[derive(Debug, Clone, PartialEq)]
pub struct StretchRefusal {
    pub code: &'static str,
    pub mate: String,
    pub mates: Vec<String>,
    pub detail: String,
}

impl StretchRefusal {
    fn new(code: &'static str, mate: &str, others: Vec<String>, detail: String) -> StretchRefusal {
        StretchRefusal { code, mate: mate.to_string(), mates: std::iter::once(mate.to_string()).chain(others).collect(), detail }
    }
    pub fn to_error(&self) -> FeatureError {
        FeatureError::new(self.code).with("detail", Json::Str(self.detail.clone())).with("mates", Json::Arr(self.mates.iter().cloned().map(Json::Str).collect()))
    }
}

thread_local! {
    static TEST_HOOK: std::cell::Cell<Option<fn(&mut Stretched)>> = const { std::cell::Cell::new(None) };
}

/// Test switch (this thread): `hook` changes every computed stretch before the independent check sees it, so a test can show that
/// a wrong stretch is refused and never returned.
pub fn set_stretch_test_hook(hook: Option<fn(&mut Stretched)>) {
    TEST_HOOK.with(|c| c.set(hook));
}

/// A planar face: (point, unit normal).
fn plane(b: &Body, id: &str) -> Option<(Vec3, Vec3)> {
    let f = find_ref(b, id)?;
    match &b.face(f).surface {
        ck_geom::surface::Surface::Plane { frame } => Some((frame.o, plane_normal(frame, b.face(f).sense))),
        _ => None,
    }
}

/// The first of `feet` (points on face `id`'s plane) that lies outside the face's outline (its own trimming, not the infinite
/// plane) by more than `tol`; `Some` of any point when the face is gone.
fn off_face(b: &Body, id: &str, feet: &[Vec3], tol: f64) -> Option<Vec3> {
    use ck_ops::boolean::classify::{point_in_face_cached, Where};
    let Some(f) = find_ref(b, id) else { return feet.first().copied().or(Some(Vec3::new(0.0, 0.0, 0.0))) };
    let mut cache = Default::default();
    feet.iter().copied().find(|p| point_in_face_cached(b, f, *p, tol, &mut cache) == Where::Out)
}

/// Refusals between stretch mates: a second stretch of one part (`mateStretchTwice`), a face of the new stretch on a stretched
/// part, or the new stretched part carrying a face of another stretch (`mateStretchStacked`). `new` is (id, part, ca, cb).
pub fn pairs(br: &Brep, earlier: &[StretchRec], (id, k, ca, cb): (&str, usize, usize, usize)) -> Option<StretchRefusal> {
    let name = |c: usize| br.asm.components[c].id.as_str();
    for r in earlier {
        if r.part == k {
            let detail = format!("stretch {id}: part {} already has stretch {}; one stretch per part", name(k), r.id);
            return Some(StretchRefusal::new(MATE_STRETCH_TWICE, id, vec![r.id.clone()], detail));
        }
        if r.part == ca || r.part == cb {
            let which = if r.part == ca { "toA" } else { "toB" };
            let detail = format!(
                "stretch {id}: {which} is on part {}, which stretch {} stretches; its drawn face does not stay where its mates hold it",
                name(r.part),
                r.id
            );
            return Some(StretchRefusal::new(MATE_STRETCH_STACKED, id, vec![r.id.clone()], detail));
        }
        if r.ca == k || r.cb == k {
            let detail = format!(
                "stretch {id}: part {} carries a face of stretch {}; a stretched part cannot be the seat or the retainer of another stretch",
                name(k),
                r.id
            );
            return Some(StretchRefusal::new(MATE_STRETCH_STACKED, id, vec![r.id.clone()], detail));
        }
    }
    None
}

/// Angle between two lines (unsigned directions), radians.
fn line_angle(a: Vec3, b: Vec3) -> f64 {
    a.cross(b).len().atan2(a.dot(b).abs())
}

/// The mesh points of component `k` (world): every mesh vertex of every face and every vertex of the part. A face that does not
/// mesh refuses (its extremes would be unknown).
fn part_points(body: &Body, asm: &Assembly, k: usize, chord: f64) -> Result<Vec<Vec3>, String> {
    let sb = sub_body(body, &asm.components[k].range);
    let tess = ck_tess::mesh::tessellate_with(&sb, &ck_tess::curvature::Tol::new(chord, 0.2));
    if !tess.mesh.failed.is_empty() {
        return Err(format!("{} of its faces could not be meshed to find its ends", tess.mesh.failed.len()));
    }
    let mut pts: Vec<Vec3> = tess.faces.iter().flatten().flat_map(|f| f.pts.iter().copied()).collect();
    pts.extend(sb.vertices.iter().filter(|v| v.alive).map(|v| v.p));
    if pts.is_empty() {
        return Err("it has no faces".into());
    }
    Ok(pts)
}

fn geo_err(detail: String) -> FeatureError {
    FeatureError::new(MATE_GEOMETRY).with("detail", Json::Str(detail))
}

fn opt_num(state: &RegenState, f: &Feature, key: &str) -> Result<Option<f64>, FeatureError> {
    if f.raw.get(key).is_some_and(|v| !matches!(v, Json::Null)) {
        Ok(Some(state.num(f, key, 0.0)?))
    } else {
        Ok(None)
    }
}

fn invalid(field: &str, detail: String) -> FeatureError {
    FeatureError::new(regen::codes::INVALID_VALUE).with("field", Json::Str(field.into())).with("detail", Json::Str(detail))
}

/// The component the mate's other end is on (`None` when its face is gone).
fn target_of(br: &Brep, m: &MateRec) -> Option<usize> {
    match m.ext.as_deref() {
        Some(e) => Some(e.tc),
        None => br.component_of(&m.target),
    }
}

/// Structural refusals of the stretch of `part`: a driver moves the part (`mateStretchPartMoved`), or a mate of the part lies on
/// a closed loop (`mateStretchInLoop`). `on_loop` per mate (see `motion::loop_mates`).
pub fn structure(br: &Brep, on_loop: &[bool], id: &str, part: usize) -> Option<StretchRefusal> {
    let asm = &br.asm;
    let name = &asm.components[part].id;
    for m in &asm.mates {
        if m.mover == part && super::motion::driver_kind(m.kind).is_some() {
            let detail = format!("stretch {id}: part {name} is driven by {}; a stretched part must stay where it is on the part of toA", m.id);
            return Some(StretchRefusal::new(MATE_STRETCH_PART_MOVED, id, vec![m.id.clone()], detail));
        }
    }
    let looped: Vec<String> = asm
        .mates
        .iter()
        .enumerate()
        .filter(|(i, m)| on_loop.get(*i).copied().unwrap_or(false) && (m.mover == part || target_of(br, m) == Some(part)))
        .map(|(_, m)| m.id.clone())
        .collect();
    if !looped.is_empty() {
        let detail = format!("stretch {id}: part {name} lies on a closed loop of mates ({}); a stretched part must hang off the part of toA only", looped.join(", "));
        return Some(StretchRefusal::new(MATE_STRETCH_IN_LOOP, id, looped, detail));
    }
    None
}

/// `{type:'mate', kind:'stretch', part, toA, toB, minScale?, maxScale?, axis?, tol?}`.
pub fn exec_stretch(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let id = f.id.clone();
    if f.raw.get("a").is_some() || f.raw.get("b").is_some() {
        return Err(geo_err(format!(
            "stretch {id}: faces a and b on the part are not supported; its ends are its extremes along the axis (give part, toA and toB)"
        )));
    }
    let s = |k: &str| f.raw.get(k).and_then(Json::as_str).map(str::to_string);
    let missing = |d: String| FeatureError::new(regen::codes::MISSING_REFERENCE).with("detail", Json::Str(d));
    let (Some(part), Some(ta), Some(tb)) = (s("part"), s("toA"), s("toB")) else {
        return Err(missing(format!("stretch {id}: give part (the part to stretch), toA and toB (planar faces on other parts)")));
    };
    let Some(k) = br.component_by_id(&part).or_else(|| br.component_of(&part)) else { return Err(missing(format!("stretch {id}: no part {part}"))) };
    let Some(ca) = br.component_of(&ta) else { return Err(missing(format!("stretch {id}: face {ta} (toA) not found"))) };
    let Some(cb) = br.component_of(&tb) else { return Err(missing(format!("stretch {id}: face {tb} (toB) not found"))) };
    if ca == k || cb == k {
        return Err(geo_err(format!("stretch {id}: toA and toB must be faces of parts other than the stretched part")));
    }
    if let Some(r) = pairs(br, &br.asm.stretches, (&id, k, ca, cb)) {
        return Err(r.to_error());
    }
    // options
    let min = opt_num(state, f, "minScale")?.unwrap_or(DEFAULT_MIN);
    let max = opt_num(state, f, "maxScale")?.unwrap_or(DEFAULT_MAX);
    if !(min.is_finite() && max.is_finite() && min > 0.0 && min <= max) {
        return Err(invalid("minScale", format!("stretch {id}: minScale and maxScale must be finite, minScale above 0 and not above maxScale (got {min} and {max})")));
    }
    // (a plain number only: an expression such as "0/0" would be read as 0)
    let tol = match f.raw.get("tol") {
        None | Some(Json::Null) => None,
        // (+ 0.0: a -0 reads as 0)
        Some(Json::Num(t)) if t.is_finite() && *t >= 0.0 => Some(*t + 0.0),
        Some(other) => return Err(invalid("tol", format!("stretch {id}: tol must be a number of mm, 0 or more (got {})", ck_json::to_string(other)))),
    };
    let axis = match f.raw.get("axis").filter(|v| !matches!(v, Json::Null)) {
        None => None,
        Some(j) => {
            let v = super::move_body::vec3(state, Some(j))?;
            match v.and_then(|v| v.try_normalize()) {
                Some(v) => Some(v),
                None => return Err(invalid("axis", format!("stretch {id}: axis must be three numbers, not all zero"))),
            }
        }
    };
    let body = br.body.as_ref().unwrap();
    let Some((oa, na)) = plane(body, &ta) else { return Err(geo_err(format!("stretch {id}: toA ({ta}) must be a planar face"))) };
    let Some((ob, nb)) = plane(body, &tb) else { return Err(geo_err(format!("stretch {id}: toB ({tb}) must be a planar face"))) };
    let ang = line_angle(na, nb);
    if ang > ANGLE_TOL {
        return Err(StretchRefusal::new(
            MATE_STRETCH_TARGETS_NOT_PARALLEL,
            &id,
            vec![],
            format!("stretch {id}: toA and toB are {:.4} degrees out of parallel; pick two faces square to one axis", ang.to_degrees()),
        )
        .to_error());
    }
    // the axis: toA's normal, pointing from toA toward toB
    let u = if (ob - oa).dot(na) < 0.0 { -na } else { na };
    let d0 = (ob - oa).dot(u);
    let place = br.asm.components[k].place;
    let (blo, bhi) = super::mate::comp_box(body, &br.asm.components[k].range).ok_or_else(|| geo_err(format!("stretch {id}: part {part} has no faces")))?;
    let size = (bhi - blo).len().max(d0.abs()).max(1e-3);
    if !(d0 > 1e-9 * size) {
        return Err(geo_err(format!("stretch {id}: toA and toB lie in one plane; pick the seat and the retainer face")));
    }
    // the direction the extremes are taken along: the mate's axis (in the part's frame) when given
    let ue = match axis {
        None => u,
        Some(a) => {
            let w = place.vec(a).normalize();
            let ang = line_angle(w, u);
            if ang > ANGLE_TOL {
                return Err(StretchRefusal::new(
                    MATE_STRETCH_AXIS_MISMATCH,
                    &id,
                    vec![],
                    format!("stretch {id}: axis is {:.4} degrees off the normal of toA and toB; give the part's axis square to both faces", ang.to_degrees()),
                )
                .to_error());
            }
            if w.dot(u) < 0.0 {
                -w
            } else {
                w
            }
        }
    };
    let chord = ((bhi - blo).len() * 1e-4).clamp(0.001, 0.05);
    let pts = part_points(body, &br.asm, k, chord).map_err(|why| geo_err(format!("stretch {id}: part {part}: {why}")))?;
    let (mut lo, mut hi) = (0, 0);
    for (i, p) in pts.iter().enumerate() {
        if p.dot(ue) < pts[lo].dot(ue) {
            lo = i;
        }
        if p.dot(ue) > pts[hi].dot(ue) {
            hi = i;
        }
    }
    let (plo, phi) = (pts[lo], pts[hi]);
    let free_length = (phi - plo).dot(u);
    if !(free_length > 1e-9 * size) {
        return Err(geo_err(format!("stretch {id}: part {part} has no length along the axis")));
    }
    let gap_a = (plo - oa).dot(u);
    let gap_b = (ob - phi).dot(u);
    // the ends must sit on the faces: within `tol`, by default a small distance (an intended air gap needs `tol`)
    let tol_given = tol.is_some();
    if let Some(t) = tol.filter(|t| *t > free_length) {
        return Err(invalid(
            "tol",
            format!("stretch {id}: tol {t} mm is more than the part's free length {free_length:.4} mm; an air gap that large is not a spring on its seat"),
        ));
    }
    let tol = tol.unwrap_or((10.0 * chord).max(1e-3 * free_length));
    if gap_a.abs() > tol || gap_b.abs() > tol {
        let what = |g: f64| if g < 0.0 { format!("overlaps by {:.4} mm", -g) } else { format!("is {g:.4} mm away") };
        let detail = format!(
            "stretch {id}: the part's seat end {} from toA and its retainer end {} from toB, more than tol {tol:.4} mm; \
             place the stretch mate after the mates that put the part and the faces in place, or set tol if an air gap is intended",
            what(gap_a),
            what(gap_b)
        );
        return Err(StretchRefusal::new(MATE_STRETCH_GAP_TOO_LARGE, &id, vec![], detail).to_error());
    }
    let pinv = inv(&place);
    let local: Vec<Vec3> = pts.iter().map(|p| pinv.point(*p)).collect();
    let (mut llo, mut lhi) = (local[0], local[0]);
    for p in &local {
        llo = Vec3::new(llo.x.min(p.x), llo.y.min(p.y), llo.z.min(p.z));
        lhi = Vec3::new(lhi.x.max(p.x), lhi.y.max(p.y), lhi.z.max(p.z));
    }
    let rec = StretchRec {
        id: id.clone(),
        part: k,
        to_a: ta,
        to_b: tb,
        ca,
        cb,
        rel: inv(&br.asm.components[ca].place).compose(&place),
        axis: pinv.vec(ue).normalize(),
        about: pinv.point(plo),
        free_length,
        gap_a,
        gap_b,
        min,
        max,
        tol,
        tol_given,
        chord,
        pts: Arc::new(local),
        lo: llo,
        hi: lhi,
    };
    // the drivers and loops among the mates so far (motion studies check all the mates of the document again)
    let on_loop = super::motion::loop_mates(br);
    if let Some(r) = structure(br, &on_loop, &id, k) {
        return Err(r.to_error());
    }
    // the creation pose must pass the same check as every motion pose (s = 1 within the band, the ends on the faces)
    evaluate(br.body.as_ref().unwrap(), &br.asm, &rec).map_err(|r| r.to_error())?;
    br.asm.stretches.push(rec);
    Ok(())
}

/// The stretch of `rec` at the assembly's current placement, checked; or the reason it is refused.
pub fn evaluate(body: &Body, asm: &Assembly, rec: &StretchRec) -> Result<Stretched, StretchRefusal> {
    let id = rec.id.as_str();
    let pf = asm.components[rec.part].place;
    let pa = asm.components[rec.ca].place;
    let name = |k: usize| asm.components[k].id.as_str();
    let movers = || asm.mates.iter().filter(|m| m.mover == rec.part).map(|m| m.id.clone()).collect::<Vec<_>>();
    // the part must still sit where it was on the part of toA
    let rel = inv(&pa).compose(&pf);
    let mut moved: f64 = 0.0;
    for i in 0..8 {
        let c = Vec3::new(if i & 1 == 0 { rec.lo.x } else { rec.hi.x }, if i & 2 == 0 { rec.lo.y } else { rec.hi.y }, if i & 4 == 0 { rec.lo.z } else { rec.hi.z });
        moved = moved.max((rel.point(c) - rec.rel.point(c)).len());
    }
    if !(moved <= MOVE_TOL + 1e-9 * rec.diag()) {
        let detail = format!(
            "stretch {id}: part {} moved {moved:.3e} mm relative to {}, the part of toA; a stretched part must stay where it is on that part",
            name(rec.part),
            name(rec.ca)
        );
        return Err(StretchRefusal::new(MATE_STRETCH_PART_MOVED, id, movers(), detail));
    }
    let lost = |which: &str, face: &str| StretchRefusal::new(MATE_STRETCH_CHECK_FAILED, id, vec![], format!("stretch {id}: {which} ({face}) is no longer a planar face"));
    let Some((oa, na)) = plane(body, &rec.to_a) else { return Err(lost("toA", &rec.to_a)) };
    let Some((ob, nb)) = plane(body, &rec.to_b) else { return Err(lost("toB", &rec.to_b)) };
    let ang = line_angle(na, nb);
    if ang > ANGLE_TOL {
        let detail = format!("stretch {id}: toA and toB are {:.4} degrees out of parallel at this pose; the parts that carry them turned apart", ang.to_degrees());
        return Err(StretchRefusal::new(MATE_STRETCH_TARGETS_NOT_PARALLEL, id, vec![], detail));
    }
    // the axis in the world, and toA's normal pointing the same way
    let ax = pf.vec(rec.axis);
    let u = if na.dot(ax) < 0.0 { -na } else { na };
    let d = (ob - oa).dot(u);
    if !(d > 0.0) {
        let detail = format!("stretch {id}: toB has reached toA (they are {d:.4} mm apart along the axis); nothing is left to stretch");
        return Err(StretchRefusal::new(MATE_STRETCH_SCALE_OUT_OF_BAND, id, vec![], detail));
    }
    let s = (d - rec.gap_a - rec.gap_b) / rec.free_length;
    if !(s >= rec.min && s <= rec.max) {
        let detail = format!(
            "stretch {id}: the faces are {d:.4} mm apart, which needs scale {s:.4}, outside {} to {} (free length {:.4} mm)",
            rec.min, rec.max, rec.free_length
        );
        return Err(StretchRefusal::new(MATE_STRETCH_SCALE_OUT_OF_BAND, id, vec![], detail));
    }
    let mut out = Stretched { mate: rec.id.clone(), part: rec.part, axis: rec.axis, about: rec.about, s, free_length: rec.free_length };
    if let Some(h) = TEST_HOOK.with(|c| c.get()) {
        h(&mut out);
    }
    check(body, rec, &out, &pf, (oa, na), (ob, nb)).map_err(|(code, why)| StretchRefusal::new(code, id, vec![], format!("stretch {id}: {why}")))?;
    Ok(out)
}

/// The independent check of a stretch (it does not use the formula's distance or scale derivation): the part's mesh points are
/// moved as the viewer draws them, `place * T(about) * S(axis, s) * T(-about)`, and their extremes measured against the posed
/// faces. The seat-end extreme must keep its gap to `toA` and the retainer-end extreme its gap to `toB`, within the rounding and
/// angle tolerance (`t`); each must lie on its face within `tol` plus the mesh chord times the scale (the true extreme lies at
/// most one chord beyond the mesh's), and project inside the face's outline (its trimming, within the same distance); and the
/// scale must lie in the band.
fn check(body: &Body, rec: &StretchRec, out: &Stretched, pf: &Xf, (oa, na): (Vec3, Vec3), (ob, nb): (Vec3, Vec3)) -> Result<(), (&'static str, String)> {
    let failed = |why: String| (MATE_STRETCH_CHECK_FAILED, why);
    let s = out.s;
    if !(s.is_finite() && s >= rec.min && s <= rec.max) {
        return Err(failed(format!("scale {s} is outside {} to {}", rec.min, rec.max)));
    }
    if !((out.axis.len() - 1.0).abs() <= 1e-12) || !out.about.x.is_finite() || !out.about.y.is_finite() || !out.about.z.is_finite() {
        return Err(failed("the axis is not a unit direction or the scale centre is not a point".into()));
    }
    // both normals oriented from toA toward toB
    let ua = if (ob - oa).dot(na) < 0.0 { -na } else { na };
    let ub = if (ob - oa).dot(nb) < 0.0 { -nb } else { nb };
    let drawn = |p: &Vec3| pf.point(*p + out.axis * ((s - 1.0) * (*p - out.about).dot(out.axis)));
    let (mut da, mut db) = (f64::INFINITY, f64::INFINITY);
    let mut reach: f64 = 0.0;
    for p in rec.pts.iter() {
        let w = drawn(p);
        da = da.min((w - oa).dot(ua));
        db = db.min((ob - w).dot(ub));
        reach = reach.max((w - oa).len()).max((w - ob).len());
    }
    let mag = Vec3::new(oa.x.abs(), oa.y.abs(), oa.z.abs()).len() + reach;
    let t = 1e-9 * mag + 2.0 * ANGLE_TOL * reach;
    if !((da - rec.gap_a).abs() <= t && (db - rec.gap_b).abs() <= t) {
        return Err(failed(format!(
            "the stretched part's ends are {da:.6} and {db:.6} mm from toA and toB, not {:.6} and {:.6} as at creation (tolerance {t:.2e} mm)",
            rec.gap_a, rec.gap_b
        )));
    }
    let land = rec.tol + rec.chord * s.max(1.0) + t;
    if !(da.abs() <= land && db.abs() <= land) {
        return Err(failed(format!("the part's ends are {da:.4} and {db:.4} mm from toA and toB, more than the tolerance {land:.4} mm")));
    }
    // each end must sit on its face, not just on its plane: every point of the end (the drawn points within `lat` of its extreme
    // along the axis), projected onto the face, lies inside the face's outline within `lat`, the mesh and rounding error only (an
    // axial `tol` does not let an end hang off the side of its face)
    let lat = rec.chord * s.max(1.0) + t;
    let (mut ends_a, mut ends_b) = (vec![], vec![]);
    for p in rec.pts.iter() {
        let w = drawn(p);
        let (ea, eb) = ((w - oa).dot(ua), (ob - w).dot(ub));
        if ea <= da + lat {
            ends_a.push(w - ua * ea);
        }
        if eb <= db + lat {
            ends_b.push(w + ub * eb);
        }
    }
    for (which, face, feet) in [("seat", rec.to_a.as_str(), &ends_a), ("retainer", rec.to_b.as_str(), &ends_b)] {
        if let Some(foot) = off_face(body, face, feet, lat) {
            return Err((
                MATE_STRETCH_OFF_FACE,
                format!("the part's {which} end at [{:.3}, {:.3}, {:.3}] is not over face {face}; put the part between the two faces", foot.x, foot.y, foot.z),
            ));
        }
    }
    Ok(())
}
