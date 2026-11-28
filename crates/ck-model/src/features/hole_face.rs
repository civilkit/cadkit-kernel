//! `hole` placed ON a face (no sketch plane): every location is a point of the face with the local surface normal, and
//! the hole is drilled along the inward normal there (`exec_hole` in hole.rs does the drilling).
//!
//! ```json
//! {"type":"hole","id":"H3","face":"F2.S.e2","at":[x,y,z],"size":"M3","fit":"normal","end":"blind","depth":17}
//! ```
//!
//! * `face`: a face name (a stale name is relinked when its family is unambiguous, with warning `holeFaceRelinked`; otherwise
//!   `missingReference {hint}` lists the faces it may have become).
//! * Locations (any mix): `at`, one world point or a list of them, each snapped to the nearest point of the face's surface
//!   (it must lie inside the trimmed face: `holePointOffFace {at, nearest, hint}`); `points`, the same as a list;
//!   for a CYLINDER face `around` (degrees, right-handed about the axis, the axis pointing to its largest positive
//!   world component) and `alongAxis` (mm). With `at` they move that point (turn about the axis, slide along it);
//!   without it they are absolute: `around` is counted from the radial direction of the first world axis (x, then y, then z)
//!   that is not parallel to the axis, `alongAxis` is the world coordinate along the axis (default: the middle of the face).
//! * Frame: `z = -(outward normal)` at the snapped point; `flip` drills outwards. Depth, `through`, `upToNext` count along that
//!   normal. A counterbore floor or a countersink cone is perpendicular to the hole axis.
//! * Faces and diameters are those of the sketch hole (`F3.S.h0` ... with `~k` per location).
//! * Warning `holeNearEdge {point, distance, hint}`: the head of the hole reaches an edge of its face, where the normal
//!   may change: the hole may leave the face into its neighbour.

use super::extrude;
use crate::regen::{codes, FeatureError, RegenError, RegenState};
use crate::Feature;
use ck_core::linalg::Vec3;
use ck_geom::surface::Surface;
use ck_json::Json;
use ck_topo::body::Body;

pub const HOLE_POINT_OFF_FACE: &str = "holePointOffFace";
pub const HOLE_FACE_RELINKED: &str = "holeFaceRelinked";
pub const HOLE_NEAR_EDGE: &str = "holeNearEdge";

/// One drilling location: a point of the face and the outward unit normal there.
pub struct Site {
    pub p: Vec3,
    pub n: Vec3,
    /// How far above the surface (along `n`) the tool starts: the surface rises or falls away from its tangent plane under
    /// the head of the hole, and a tool whose top disc lies exactly on the surface at one point (a crest) is a tangent contact
    /// the boolean cannot close, while in a trough it would leave a skin of material over the hole. 0 on a plane.
    pub lift: f64,
}

/// Is this a hole on a face (a `face` and no `sketch`)?
pub fn is_face_hole(f: &Feature) -> bool {
    let given = |k: &str| f.raw.get(k).is_some_and(|v| !matches!(v, Json::Null));
    given("face") && !given("sketch")
}

fn s(x: &str) -> Json {
    Json::Str(x.to_string())
}
fn v3(p: Vec3) -> Json {
    Json::Arr(vec![Json::Num(p.x), Json::Num(p.y), Json::Num(p.z)])
}
fn point(j: &Json) -> Option<Vec3> {
    let a = j.as_arr().filter(|a| a.len() == 3)?;
    Some(Vec3::new(a[0].as_f64()?, a[1].as_f64()?, a[2].as_f64()?))
}
fn bad(field: &str, detail: &str, hint: &str) -> FeatureError {
    FeatureError::new(super::hole::HOLE_INVALID).with("field", s(field)).with("detail", s(detail)).with("hint", s(hint))
}

/// The world points listed in `at` (one point or a list) and `points`.
fn listed(f: &Feature) -> Result<Vec<Vec3>, FeatureError> {
    let mut out = vec![];
    for key in ["at", "points"] {
        match f.raw.get(key) {
            None | Some(Json::Null) => {}
            Some(j) => {
                if let Some(p) = point(j) {
                    out.push(p);
                } else if let Some(a) = j.as_arr() {
                    for e in a {
                        out.push(point(e).ok_or_else(|| bad(key, &format!("`{key}` holds something that is not a point [x, y, z]"), "give world points as [x, y, z] numbers"))?);
                    }
                } else {
                    return Err(bad(key, &format!("`{key}` must be a point [x, y, z] or a list of points"), "give world points as [x, y, z] numbers"));
                }
            }
        }
    }
    Ok(out)
}

fn rotate(v: Vec3, axis: Vec3, deg: f64) -> Vec3 {
    let (sn, cs) = deg.to_radians().sin_cos();
    v * cs + axis.cross(v) * sn + axis * (axis.dot(v) * (1.0 - cs))
}

/// Nearest distance from `p` to the edges of face `fid` (None: no edges).
fn edge_distance(body: &Body, fid: ck_topo::body::FaceId, p: Vec3) -> Option<f64> {
    let mut best: Option<f64> = None;
    for e in body.face_edges(fid) {
        if body.is_seam(e) {
            continue;
        }
        let ed = body.edge(e);
        let (_, q) = ed.curve.closest_point(p);
        let d = q.dist(p);
        best = Some(best.map_or(d, |b| b.min(d)));
    }
    best
}

/// The height of the surface of face `fid` above the tangent plane at `p` (normal `n`) within `head_r` of `p`, plus a margin
/// of a tenth of a millimetre or a tenth of the head radius (the larger).
/// The lift for a sketch-plane hole whose start point `p` lies on a curved face of the body (within a few microns): the sketch
/// plane then touches that face at a crest or along a line, the same tangent contact `head_lift` clears for a hole placed on
/// the face. `down` is the drilling direction; 0 when no curved face is that close (the plane cuts into material or is clear).
pub(super) fn sketch_lift(body: &Body, p: Vec3, down: Vec3, head_r: f64) -> f64 {
    let n = -down;
    let mut lift: f64 = 0.0;
    for fid in body.face_ids() {
        let surf = &body.face(fid).surface;
        if matches!(surf, Surface::Plane { .. }) {
            continue;
        }
        let (_, _, q) = surf.closest_point(p);
        if q.dist(p) < 1e-3 {
            lift = lift.max(head_lift(body, fid, p, n, head_r));
        }
    }
    lift
}

fn head_lift(body: &Body, fid: ck_topo::body::FaceId, p: Vec3, n: Vec3, head_r: f64) -> f64 {
    let e1 = {
        let seed = if n.x.abs() < 0.6 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
        (seed - n * seed.dot(n)).normalize()
    };
    let e2 = n.cross(e1);
    let surf = &body.face(fid).surface;
    let mut rise: f64 = 0.0;
    for ring in [0.5, 1.0, 1.5] {
        for k in 0..16 {
            let a = std::f64::consts::TAU * k as f64 / 16.0;
            let s = p + (e1 * a.cos() + e2 * a.sin()) * (head_r * ring);
            let (_, _, q) = surf.closest_point(s);
            rise = rise.max((q - p).dot(n));
        }
    }
    rise + (0.1f64).max(0.1 * head_r)
}

/// The faces the name may mean: the exact face, or (a stale name) every face of its `~k` family, which a later feature
/// split (`F2.S.e2` became `F2.S.e2~1`, `F2.S.e2~2`). The flag tells the second case. Unknown: `missingReference {hint}`.
pub(super) fn candidates(f: &Feature, body: &Body) -> Result<(Vec<ck_topo::body::FaceId>, bool, String), FeatureError> {
    let name = match f.raw.get("face") {
        Some(Json::Str(n)) => n.clone(),
        Some(o @ Json::Obj(_)) => o.get_str("id").or_else(|| o.get_str("face")).unwrap_or("").to_string(),
        _ => return Err(FeatureError::new(codes::MISSING_REFERENCE).with("field", s("face"))),
    };
    if let Some(fid) = body.find_face(&name) {
        return Ok((vec![fid], false, name));
    }
    let base = name.split('~').next().unwrap_or(&name).to_string();
    let fam: Vec<_> = body.face_ids().filter(|&x| extrude::strip_region(&body.face(x).name) == base).collect();
    if fam.is_empty() {
        return Err(stale_face_error(body, FeatureError::new(codes::MISSING_REFERENCE).with("field", s("face")), &name));
    }
    Ok((fam, true, name))
}

/// The outward normal at the point of the faces `cands` nearest to `p`, when `p` lies within 0.01 of the surface of one of them (the
/// trimmed face is not asked: the seed's own hole, already cut, has taken the face away at the seed's place).
pub(super) fn normal_near(body: &Body, cands: &[ck_topo::body::FaceId], p: Vec3) -> Option<Vec3> {
    let mut best: Option<(f64, Vec3)> = None;
    for &c in cands {
        let (u, v, q) = body.face(c).surface.closest_point(p);
        let d = q.dist(p);
        if d > 1e-2 {
            continue;
        }
        if best.as_ref().map_or(true, |b| d < b.0) {
            best = Some((d, body.outward_normal(c, u, v)));
        }
    }
    best.map(|b| b.1)
}

/// `missingReference` for a face name that no longer exists: names the faces of the same family (`F2.S.e2` became
/// `F2.S.e2~1`, `F2.S.e2~2` when a later feature split it), so a stale reference tells where to point instead.
pub fn stale_face_error(body: &Body, e: FeatureError, name: &str) -> FeatureError {
    let base = name.split('~').next().unwrap_or(name);
    let mut fam: Vec<String> = body.face_ids().map(|f| body.face_id_str(f)).filter(|n| n.split('~').next().unwrap_or(n) == base && n != name).collect();
    fam.sort();
    let e = e.with("face", s(name));
    if fam.is_empty() {
        e.with("hint", s(&format!("no face is named `{name}` (a later feature may have renamed or removed it); list the part's faces and pick one by its current name")))
    } else {
        let shown: Vec<&str> = fam.iter().take(8).map(|x| x.as_str()).collect();
        e.with("candidates", Json::Arr(shown.iter().map(|x| s(x)).collect())).with(
            "hint",
            s(&format!("`{name}` was split or renumbered by a later feature; the faces that came from it are {}: pick the one the feature is on, or give a point (`at`) on it", shown.join(", "))),
        )
    }
}

/// The drilling locations of face hole `f` on `body`: a point of the face and its outward normal each.
pub fn sites(state: &mut RegenState, f: &Feature, body: &Body, head_r: f64) -> Result<Vec<Site>, FeatureError> {
    let listed = listed(f)?;
    let given = |k: &str| f.raw.get(k).is_some_and(|v| !matches!(v, Json::Null));
    let (g_around, g_along) = (given("around"), given("alongAxis"));
    let (cands, relinked, name) = candidates(f, body)?;
    let face = body.face(cands[0]);
    // the world points to snap
    let mut want: Vec<Vec3> = vec![];
    if g_around || g_along {
        let Surface::Cylinder { frame, .. } = &face.surface else {
            return Err(bad("around", "`around` / `alongAxis` place a hole on a cylinder face; this face is not one", "use `at` (a world point) for a face of another kind"));
        };
        let around = state.num(f, "around", 0.0)?;
        let along = state.num(f, "alongAxis", 0.0)?;
        let mut a = frame.z.normalize();
        let big = [a.x, a.y, a.z].iter().cloned().fold(0.0f64, |m, c| if c.abs() > m.abs() { c } else { m });
        if big < 0.0 {
            a = -a;
        }
        if !listed.is_empty() {
            for p in &listed {
                want.push(rotate(*p - frame.o, a, around) + frame.o + a * along);
            }
        } else {
            let e0 = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0)]
                .into_iter()
                .find(|w| a.dot(*w).abs() < 0.9)
                .map(|w| (w - a * a.dot(w)).normalize())
                .unwrap();
            let z = if g_along {
                along
            } else {
                let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
                for e in cands.iter().flat_map(|&c| body.face_edges(c)) {
                    let ed = body.edge(e);
                    for k in 0..=4 {
                        let z = a.dot(ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / 4.0));
                        lo = lo.min(z);
                        hi = hi.max(z);
                    }
                }
                0.5 * (lo + hi)
            };
            let Surface::Cylinder { r, .. } = &face.surface else { unreachable!() };
            let d = rotate(e0, a, around);
            let axis_pt = frame.o + a * (z - a.dot(frame.o));
            want.push(axis_pt + d * *r);
        }
    } else {
        want = listed;
    }
    if want.is_empty() {
        return Err(FeatureError::new(super::hole::HOLE_NO_POINTS).with("hint", s("give the places on the face: `at` (a world point or a list), or `around` / `alongAxis` on a cylinder face")));
    }
    let mut out = vec![];
    let mut warns = vec![];
    let mut used: Vec<ck_topo::body::FaceId> = vec![];
    for (k, w) in want.iter().enumerate() {
        // the member of the family whose face holds the snapped point (the nearest one when none does)
        let mut best: Option<(f64, ck_topo::body::FaceId, f64, f64, Vec3)> = None;
        let mut off_q = None;
        for &c in &cands {
            let (u, v, q) = body.face(c).surface.closest_point(*w);
            if ck_ops::boolean::classify::point_in_face(body, c, q, 1e-5) == ck_ops::boolean::classify::Where::Out {
                off_q.get_or_insert(q);
                continue;
            }
            let d = q.dist(*w);
            if best.as_ref().map_or(true, |b| d < b.0) {
                best = Some((d, c, u, v, q));
            }
        }
        let Some((_, fid, u, v, q)) = best else {
            return Err(FeatureError::new(HOLE_POINT_OFF_FACE)
                .with("at", v3(*w))
                .with("nearest", v3(off_q.unwrap_or(*w)))
                .with("face", s(&name))
                .with("point", Json::Num(k as f64 + 1.0))
                .with("hint", s("the point snaps to the face's surface outside the face itself (past its edge or inside a hole of it); move it onto the face, `nearest` is where it lands")));
        };
        if !used.contains(&fid) {
            used.push(fid);
        }
        let n = body.outward_normal(fid, u, v);
        if let Some(d) = edge_distance(body, fid, q) {
            if d < head_r - 1e-6 {
                warns.push(
                    FeatureError::new(HOLE_NEAR_EDGE)
                        .with("point", Json::Num(k as f64 + 1.0))
                        .with("distance", Json::Num(d))
                        .with("hint", s("this hole is closer to an edge of its face than its radius: the surface normal changes across the edge, so the hole may not stay round or may leave the face; move it inward")),
                );
            }
        }
        let lift = if matches!(body.face(fid).surface, Surface::Plane { .. }) { 0.0 } else { head_lift(body, fid, q, n, head_r) };
        out.push(Site { p: q, n, lift });
    }
    if relinked {
        let to: Vec<Json> = used.iter().map(|&x| s(&body.face_id_str(x))).collect();
        let w = FeatureError::new(HOLE_FACE_RELINKED).with("from", s(&name)).with("to", Json::Arr(to));
        state.result.warnings.push(RegenError { feature: f.id.clone(), error: w });
    }
    for w in warns {
        state.result.warnings.push(RegenError { feature: f.id.clone(), error: w });
    }
    Ok(out)
}

/// A `missingReference` without a hint, from a feature whose fields name faces that are gone: the stale names with the faces of
/// their family (`F2.S.e2` -> `F2.S.e2~1`, `F2.S.e2~2`, after a later fillet split it) as `stale` / `candidates` and a hint.
/// Errors that already carry a hint, and features that name no stale face, come back as they were.
pub(super) fn stale_name_hint(body: &Body, f: &Feature, e: FeatureError) -> FeatureError {
    if e.params.iter().any(|(k, _)| k == "hint") {
        return e;
    }
    fn walk(j: &Json, out: &mut Vec<String>) {
        match j {
            Json::Str(x) => out.push(x.clone()),
            Json::Arr(a) => a.iter().for_each(|v| walk(v, out)),
            Json::Obj(m) => m.iter().for_each(|(_, v)| walk(v, out)),
            _ => {}
        }
    }
    let mut strs = vec![];
    walk(&f.raw, &mut strs);
    let mut stale: Vec<String> = vec![];
    let mut cands: Vec<String> = vec![];
    for x in strs {
        // face names look like `F2.S.e2`, `F2.C0`, `F5.S.h1~3`
        let looks = x.contains(".S.") || (x.contains(".C") && x.split('.').next_back().is_some_and(|t| t.starts_with('C') && t[1..].chars().all(|c| c.is_ascii_digit())));
        if !looks || body.find_face(&x).is_some() || stale.contains(&x) {
            continue;
        }
        let base = x.split('~').next().unwrap_or(&x).to_string();
        let fam: Vec<String> = body.face_ids().map(|f| body.face_id_str(f)).filter(|n| n.split('~').next().unwrap_or(n) == base).collect();
        if fam.is_empty() {
            continue;
        }
        stale.push(x);
        cands.extend(fam);
    }
    if stale.is_empty() {
        return e;
    }
    cands.sort();
    cands.dedup();
    let shown: Vec<&str> = cands.iter().take(8).map(|x| x.as_str()).collect();
    e.with("stale", Json::Arr(stale.iter().map(|x| s(x)).collect()))
        .with("candidates", Json::Arr(shown.iter().map(|x| s(x)).collect()))
        .with("hint", s(&format!("{} no longer names a face: a later feature split or renumbered it. The faces that came from it are {}; point the reference at the one you mean", stale.join(", "), shown.join(", "))))
}
