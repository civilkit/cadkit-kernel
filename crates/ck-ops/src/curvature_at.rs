//! The `curvatureAt` request: principal curvatures of a face's surface at the
//! point closest to a probe point.
//!
//! `{points:[{face, p:[x,y,z]}]}` -> one record per point:
//! `{p, n, k1, k2, d1, d2, gaussian, mean}` (the projected point on the
//! UNTRIMMED surface, the outward normal, principal curvatures `k1 >= k2`
//! with their tangent directions; positive where the surface bends away from
//! the normal) or `{"error":"notFound"}` for an unknown face / malformed
//! entry. Numerics: [`ck_geom::analysis::surface_curvature`].

use ck_core::linalg::Vec3;
use ck_geom::analysis::surface_curvature;
use ck_json::{Json, Obj};
use ck_topo::body::Body;

fn arr(v: Vec3) -> Json {
    Json::Arr(vec![Json::Num(v.x), Json::Num(v.y), Json::Num(v.z)])
}

pub fn not_found() -> Json {
    Obj::new().put("error", "notFound").build()
}

/// One probe -> record.
pub fn probe(body: &Body, entry: &Json) -> Json {
    let face = entry.get_str("face").and_then(|id| body.find_face(id));
    let p = entry.get("p").and_then(Json::as_vec3);
    let (Some(f), Some(p)) = (face, p) else { return not_found() };
    let face = body.face(f);
    let (u, v, pt) = face.surface.closest_point(Vec3::from_array(p));
    // (Su x Sv is against the surface's normal past a torus's axis)
    let flip = face.sense == face.surface.past_axis(v);
    let mut k = surface_curvature(&face.surface.derivs2(u, v), flip);
    if k.singular {
        // oracle (sphere poles): evaluate the frame a hair inside the
        // domain, 1e-7 of its extent, while `p` stays the projected point
        let (_, (v0, v1)) = face.surface.domain();
        if v0.is_finite() && v1.is_finite() {
            let eps = (v1 - v0) * 1e-7;
            let nv = if (v - v0).abs() < 1e-9 {
                v + eps
            } else if (v - v1).abs() < 1e-9 {
                v - eps
            } else {
                v
            };
            if nv != v {
                k = surface_curvature(&face.surface.derivs2(u, nv), flip);
            }
        }
    }
    let mut o = Obj::new().put("p", arr(pt));
    if k.singular {
        o = o.put("singular", true);
    }
    o.put("n", arr(k.n))
        .put("k1", k.k1)
        .put("k2", k.k2)
        .put("d1", arr(k.d1))
        .put("d2", arr(k.d2))
        .put("gaussian", k.gaussian)
        .put("mean", k.mean)
        .build()
}

/// The `curvatureAt` reply (`points` not an array -> `[]`).
pub fn reply(body: &Body, msg: &Json) -> Json {
    Json::Arr(msg.get_arr("points").unwrap_or(&[]).iter().map(|e| probe(body, e)).collect())
}

/// A refused probe on a surface body: `{error, detail, body}`.
fn refused(code: &str, detail: String, body_id: &str) -> Json {
    Obj::new().put("error", code).put("detail", detail).put("body", body_id).build()
}

/// One probe on face `f` of the surface body `body_id` (a sheet or open shell that is not part of the solid). The
/// record is the solid's `{p, n, k1, k2, d1, d2, gaussian, mean}` (with `singular: true` after the pole nudge) plus
/// `body`, and it is returned only when an independent check confirms it
/// ([`ck_geom::curvature_check::confirm`]). Refusals, each with a `detail`:
/// - `degenerateFace`: the surface does not evaluate to finite values at the projected point;
/// - `outsideFace`: the closest point of the (untrimmed) surface lies outside the face's trimmed region;
/// - `singularPoint`: the tangent plane degenerates there and a hair inside the range (pole, apex, collapsed edge);
/// - `curvatureUnconfirmed`: the exact values disagree with their independent check.
pub fn probe_sheet(body: &Body, f: ck_topo::body::FaceId, p: Vec3, body_id: &str) -> Json {
    let face = body.face(f);
    let s = &face.surface;
    let (u, v, pt) = s.closest_point(p);
    if !(u.is_finite() && v.is_finite() && pt.x.is_finite() && pt.y.is_finite() && pt.z.is_finite()) {
        return refused("degenerateFace", "the face's surface does not evaluate to a finite point near the probe".into(), body_id);
    }
    if matches!(crate::boolean::classify::point_in_face(body, f, pt, 1e-4), crate::boolean::classify::Where::Out) {
        return refused(
            "outsideFace",
            format!("the closest point of the face's surface, {:?}, lies outside the face's trimmed region: the face has no point there; probe a point over the face", [pt.x, pt.y, pt.z]),
            body_id,
        );
    }
    let mut nv = v;
    let flip = face.sense == s.past_axis(v);
    let mut k = surface_curvature(&s.derivs2(u, v), flip);
    if k.singular {
        let (_, (v0, v1)) = s.domain();
        if v0.is_finite() && v1.is_finite() {
            let eps = (v1 - v0) * 1e-7;
            nv = if (v - v0).abs() < 1e-9 {
                v + eps
            } else if (v - v1).abs() < 1e-9 {
                v - eps
            } else {
                v
            };
            if nv != v {
                k = surface_curvature(&s.derivs2(u, nv), flip);
            }
        }
        if k.singular {
            return refused(
                "singularPoint",
                format!("the surface's tangent plane degenerates at {:?} (a pole, apex or collapsed edge): the curvature is not defined there", [pt.x, pt.y, pt.z]),
                body_id,
            );
        }
    }
    let at = s.eval(u, nv);
    if let Err(e) = ck_geom::curvature_check::confirm(s, flip, u, nv, &k, at) {
        return refused("curvatureUnconfirmed", format!("the curvature at {:?} could not be confirmed: {e}", [pt.x, pt.y, pt.z]), body_id);
    }
    let mut o = Obj::new().put("p", arr(pt));
    if nv != v {
        o = o.put("singular", true);
    }
    o.put("n", arr(k.n))
        .put("k1", k.k1)
        .put("k2", k.k2)
        .put("d1", arr(k.d1))
        .put("d2", arr(k.d2))
        .put("gaussian", k.gaussian)
        .put("mean", k.mean)
        .put("body", body_id)
        .build()
}

/// The `curvatureAt` reply over the solid and the surface bodies `(id, body)`: a face of the solid answers exactly as
/// [`reply`] (byte for byte), a face found only on a surface body answers [`probe_sheet`].
pub fn reply_with_surfaces(solid: &Body, surfaces: &[(String, Body)], msg: &Json) -> Json {
    Json::Arr(
        msg.get_arr("points")
            .unwrap_or(&[])
            .iter()
            .map(|e| {
                let id = e.get_str("face");
                if id.is_none_or(|id| solid.find_face(id).is_some()) || surfaces.is_empty() {
                    return probe(solid, e);
                }
                let id = id.unwrap();
                let Some(p) = e.get("p").and_then(Json::as_vec3) else { return not_found() };
                match surfaces.iter().find_map(|(sid, b)| b.find_face(id).map(|f| (sid, b, f))) {
                    Some((sid, b, f)) => probe_sheet(b, f, Vec3::from_array(p), sid),
                    None => not_found(),
                }
            })
            .collect(),
    )
}
