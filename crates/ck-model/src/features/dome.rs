//! `dome`: smooth G1-tangent or elliptical bullet dome on a planar face.
//!
//! Wire shape:
//! ```json
//! {"type":"dome","id":"F4","face":"F2.C1","height":5,"tangent":true,"flip":false,"elliptical":null}
//! ```

use super::{Brep, TOL};
use crate::regen::{codes, FeatureError, RegenState};
use crate::Feature;
use ck_geom::curve::Curve;
use ck_geom::surface::Surface;
use ck_json::Json;
use ck_ops::dome::{dome, DomeOpts};

/// Returns `true` when the feature should use the general NURBS / thin-plate dome builder
/// (`ck_ops::dome::dome`) rather than the legacy circular spherical-cap builder in `solids.rs`.
///
/// Legacy circular spherical-cap dome is preserved for single-circle planar faces (no holes)
/// unless `elliptical` is explicitly specified, so existing files that carried ignored `flip` or
/// `tangent` fields keep their exact original geometry.
pub(super) fn should_use_general_dome(br: &Brep, f: &Feature) -> bool {
    let Some(body) = br.body.as_ref() else { return false };
    let face_name = f.raw.get_str("face").or_else(|| {
        let a = f.raw.get("faces").and_then(Json::as_arr)?;
        (a.len() == 1).then(|| a[0].as_str()).flatten()
    });
    let Some(name) = face_name else { return false };
    let Some((fid, _)) = super::extrude::resolve_face(body, name, None) else { return false };
    if !matches!(body.face(fid).surface, Surface::Plane { .. }) {
        return false;
    }
    // Single-circle planar face with no holes stays on the legacy spherical cap builder unless
    // `elliptical: true` is explicitly requested (avoids changing existing files, including
    // files that carry `"elliptical": false`).
    if body.face(fid).loops.len() == 1 {
        let edges = body.face_edges(fid);
        if edges.len() == 1 && matches!(body.edge(edges[0]).curve, Curve::Circle { .. }) {
            return f.raw.get_bool("elliptical") == Some(true);
        }
    }
    true
}

pub(super) fn exec_dome(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let Some(body) = br.body.as_ref() else {
        return Err(crate::messages::no_body());
    };

    let face_name = match (f.raw.get_str("face"), f.raw.get("faces").and_then(Json::as_arr)) {
        (Some(s), _) => s.to_string(),
        (None, Some(a)) if a.len() == 1 => a[0]
            .as_str()
            .ok_or_else(|| FeatureError::new(codes::INVALID_VALUE))?
            .to_string(),
        (None, Some(_)) => {
            return Err(FeatureError::new(codes::INVALID_VALUE)
                .with("detail", Json::Str("a dome takes one face".into())));
        }
        (None, None) => return Err(FeatureError::new(codes::NOTHING_TO_CUT)),
    };

    let raw_h = state.num(f, "height", 0.0)?;
    if !raw_h.is_finite() || raw_h == 0.0 {
        return Err(FeatureError::new(codes::INVALID_VALUE)
            .with("detail", Json::Str("the height of a dome is not 0".into())));
    }
    let flip = (f.raw.get_bool("flip").unwrap_or(false) || f.raw.get_bool("reverse").unwrap_or(false)) ^ (raw_h < 0.0);
    let height = raw_h.abs();
    let tangent = f.raw.get_bool("tangent").unwrap_or(true);
    let elliptical = f.raw.get_bool("elliptical");

    let opts = DomeOpts { height, flip, tangent, elliptical };
    let out = dome(body, &face_name, &opts, &f.id, TOL).map_err(|e| {
        FeatureError::new(&e.code).with("detail", Json::Str(e.detail))
    })?;
    let m = ck_tess::mesh::tessellate(&out).mesh;
    if let Some((fa, fb)) = ck_check::tessellation::crossing_faces(
        &out,
        &m.positions,
        &m.tri_face,
        ck_tess::mesh::body_tol(&out).chord,
        true,
    ) {
        return Err(FeatureError::new("domeSelfIntersects").with(
            "detail",
            Json::Str(format!(
                "dome intersects another face of the body ({} x {}); reduce the height",
                out.face_id_str(fa),
                out.face_id_str(fb)
            )),
        ));
    }
    br.body = Some(out);
    Ok(())
}
