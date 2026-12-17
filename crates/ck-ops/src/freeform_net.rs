//! The `freeformNet` query: the control net that the Freeform feature would rebuild a face as, for a given degree and
//! number of spans, without building anything.
//!
//! `freeformNet {face, degreeU?, degreeV?, spansU?, spansV?}` (defaults 3, 3, 2, 2, as the feature's) finds the face
//! the way the feature does (the surface bodies first, then the solid), runs the feature's own refit
//! ([`crate::surfacing::rebuild::face_net`], the function [`crate::surfacing::rebuild::rebuild`] calls for each face)
//! on the body as it is (the body is borrowed, never changed; nothing is cached), and answers the net in world
//! coordinates, point `[i, j]` at `points[i * size[1] + j]`: the same numbers, bit for bit, as the `net` of the
//! feature's marker when the feature then runs with the same settings and no edits.
//!
//! Refusals are the feature's: `rebuildTooFine` (spans above 50 or degree above 25, refused before any work),
//! `rebuildPeriodicFace` (a face on a surface that repeats), `rebuildFailed` (no window, a failed fit, an edge outside
//! the net's window, or the net strays from the face by more than the feature's tolerance); plus `notFound` (no such
//! face) and `invalidValue` (a degree or span count that is not a whole number of at least 1: the feature truncates
//! such values, 2.7 to 2 and 0 to 1, the query does not guess).
//!
//! Strictness: the refit is accepted (by the feature and so here) only after [`crate::surfacing::rebuild::check`], a
//! proof: the face's surface in an exact polynomial form and the net are cut into Bezier patches on the merged knot grid,
//! and the largest difference of their control points bounds the distance everywhere (`maxDeviation`, over `cells`).
//! Faces with no exact polynomial form (rational, offset, sweep, blend, screw, extrusions of other curves) and planar faces
//! with an edge whose extent has no certified bound are refused `rebuildFailed`.

use crate::surface_net::Refusal;
use crate::surfacing::rebuild;
use ck_core::linalg::EPS_LINEAR;
use ck_geom::Vec2;
use ck_json::{Json, Obj};
use ck_topo::body::{Body, FaceId};

/// The Freeform feature's tolerance (`ck_model::features::TOL`; a test keeps the two equal).
pub const TOL: f64 = EPS_LINEAR;

fn pair(a: f64, b: f64) -> Json {
    Json::Arr(vec![Json::Num(a), Json::Num(b)])
}

fn nums(v: &[f64]) -> Json {
    Json::Arr(v.iter().map(|&x| Json::Num(x)).collect())
}

/// The face `id` as the Freeform feature finds it: on the first surface body that has it, else on the solid.
fn lookup<'a>(solid: &'a Body, surfaces: &'a [(String, Body)], id: &str) -> Option<(&'a Body, FaceId, Option<&'a str>)> {
    surfaces.iter().find_map(|(sid, b)| b.find_face(id).map(|f| (b, f, Some(sid.as_str())))).or_else(|| solid.find_face(id).map(|f| (solid, f, None)))
}

/// A count of the request (`degreeU` ...): absent is the feature's default; else a whole number of at least 1.
fn count(msg: &Json, key: &str, default: usize) -> Result<usize, Refusal> {
    match msg.get(key) {
        None | Some(Json::Null) => Ok(default),
        Some(j) => match j.as_f64() {
            Some(x) if x.is_finite() && x.fract() == 0.0 && x >= 1.0 => Ok(if x > 1e9 { usize::MAX } else { x as usize }),
            _ => Err(Refusal::new(
                "invalidValue",
                format!("{key} is {}: a control net size (degree or spans) must be a whole number of at least 1", ck_json::to_string(j)),
                "give degreeU, degreeV, spansU and spansV as whole numbers of 1 or more",
            )
            .with("field", key)),
        },
    }
}

/// A refusal of the rebuild, with its detail (the rebuild's own, else one for the code).
fn rebuild_refusal(e: rebuild::RebuildError) -> Refusal {
    let (detail, hint) = match e.code {
        "rebuildTooFine" if e.detail.contains("work bound") => (e.detail.clone(), "use fewer spans or a lower degree"),
        "rebuildTooFine" if e.detail.contains("degree") => (e.detail.clone(), "use a degree of 25 or less each way"),
        "rebuildTooFine" => (e.detail.clone(), "use 50 spans or fewer each way"),
        "rebuildPeriodicFace" => (e.detail.clone(), "pick a face on a flat or free-form surface"),
        _ if e.detail.contains("strays") => (e.detail.clone(), "use more spans, or a degree between 2 and 5 (a high degree on few spans oscillates)"),
        _ if e.detail.contains("no exact polynomial form") => (e.detail.clone(), "pick a flat face, a control-point face or an extruded spline face"),
        _ if e.detail.contains("no certified bound") => (e.detail.clone(), "pick another face, or draw that edge with lines, arcs or splines"),
        _ => (if e.detail.is_empty() { "the face could not be rebuilt".to_string() } else { e.detail.clone() }, "pick another face, or repair the part"),
    };
    Refusal::new(e.code, detail, hint)
}

// ------------------------------------------------------------------------------------------------ the query

/// The `freeformNet` reply: the record, or a refusal `{error, detail, hint, ...}`.
pub fn reply(solid: &Body, surfaces: &[(String, Body)], msg: &Json) -> Json {
    match freeform_net(solid, surfaces, msg) {
        Ok(j) => j,
        Err(r) => r.json(),
    }
}

/// [`reply`] as a result.
pub fn freeform_net(solid: &Body, surfaces: &[(String, Body)], msg: &Json) -> Result<Json, Refusal> {
    let Some(id) = msg.get_str("face") else {
        return Err(Refusal::new("notFound", "the request has no face: give face as the face's name", "give face, the name of a face of the part"));
    };
    let Some((b, f, body_id)) = lookup(solid, surfaces, id) else {
        return Err(Refusal::new("notFound", format!("no body of the part has a face named {id}"), "give the name of a face of the part").with("face", id));
    };
    let du = count(msg, "degreeU", 3).map_err(|r| r.with("face", id))?;
    let dv = count(msg, "degreeV", 3).map_err(|r| r.with("face", id))?;
    let su = count(msg, "spansU", 2).map_err(|r| r.with("face", id))?;
    let sv = count(msg, "spansV", 2).map_err(|r| r.with("face", id))?;
    rebuild::check_sizes(du, dv, su, sv).map_err(|e| rebuild_refusal(e).with("face", id))?;
    let fnet = rebuild::face_net(b, f, du, dv, su, sv, TOL).map_err(|e| rebuild_refusal(e).with("face", id))?;
    let net = &fnet.net;
    let ((a0, a1), (b0, b1)) = net.domain();
    let face = b.face(f);
    let (uw, vw) = (fnet.uw, fnet.vw);
    let to_net = |p: Vec2| pair((p.x - uw.0) / (uw.1 - uw.0) * su as f64, (p.y - vw.0) / (vw.1 - vw.0) * sv as f64);
    let polys = crate::boolean::classify::face_loops_uv(b, f);
    let loops: Vec<Json> = polys.iter().filter(|l| !l.is_empty()).map(|l| Json::Arr(l.iter().map(|&p| to_net(p)).collect())).collect();
    // some boundary point strictly inside the window: the face is not the window's rectangle
    let (eu, ev) = (1e-7 * (uw.1 - uw.0) + 1e-12, 1e-7 * (vw.1 - vw.0) + 1e-12);
    let trimmed = polys.iter().flatten().any(|p| p.x > uw.0 + eu && p.x < uw.1 - eu && p.y > vw.0 + ev && p.y < vw.1 - ev);
    let mut o = Obj::new().put("face", id);
    if let Some(sid) = body_id {
        o = o.put("body", sid);
    }
    Ok(o.put("kind", face.surface.kind())
        .put("degree", vec![net.deg_u as f64, net.deg_v as f64])
        .put("spans", vec![su as f64, sv as f64])
        .put("knots", Json::Arr(vec![nums(&net.knots_u), nums(&net.knots_v)]))
        .put("size", vec![net.nu as f64, net.nv as f64])
        .put("points", Json::Arr(net.ctrl.iter().map(|p| Json::Arr(vec![Json::Num(p.x), Json::Num(p.y), Json::Num(p.z)])).collect()))
        .put("weights", Json::Null)
        .put("domain", Json::Arr(vec![pair(a0, a1), pair(b0, b1)]))
        .put("window", Json::Arr(vec![pair(uw.0, uw.1), pair(vw.0, vw.1)]))
        .put("reversed", !face.sense)
        .put("trimmed", trimmed)
        .put("loops", Json::Arr(loops))
        .put("maxDeviation", fnet.max_dev)
        .put("cells", fnet.cells as f64)
        .put("tol", TOL)
        .build())
}
