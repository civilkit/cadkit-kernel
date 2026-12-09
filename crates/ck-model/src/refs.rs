//! Reference resolution against the current body: face ids -> faces, planar
//! faces -> sketch/plane frames.
//!
//! Face frames (`{"kind":"face","id":"F2.C1"}` sketch planes and plane-feature
//! bases) are pinned by oracle probes on extruded boxes / prisms:
//! * `z` = the face's OUTWARD normal;
//! * `o` = the world origin projected onto the face plane (`z·(z·p)`);
//! * `x` = `normalize(Y × z)`, except when `|z.y| > 0.99` (bisected between
//!   0.98997 and 0.99002), where `x = X` exactly — NOT projected into the
//!   plane, so near-horizontal faces get a slightly skew frame (oracle:
//!   `z = (0.0994, 0.995, 0)` -> `x = (1,0,0)`);
//! * `y = z × x`, unnormalised (oracle: `y = (0,0,-0.995)` in that case).
//!
//! This reproduces the std frames for axis-aligned faces (front/top/right,
//! and for the opposite normals x is mirrored except on ±Y).
//! Non-planar or unknown faces -> `None` (`missingReference`).

use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec3};
use crate::regen::FeatureError;
use ck_json::Json;
use ck_topo::body::{Body, FaceId};

/// The live face named `id`.
pub fn find_face(body: &Body, id: &str) -> Option<FaceId> {
    body.find_face(id)
}

/// The faces a selection by the face name `id` (and the point `at`, when given) stands for. The live face of that name;
/// else, for a name no face has any more because a later feature cut the face in pieces (a `split` or a cut leaves
/// `F2.S.e1~1`, `F2.S.e1~2` where `F2.S.e1` was), its pieces: with `at`, the pieces `at` lies on (within 1e-4 mm), without
/// it every piece. A piece name (`F2.S.e1~2`) that is gone finds the other pieces of its face the same way. Empty: nothing
/// of that name is left (or `at` lies on none of its pieces).
pub fn face_pieces(body: &Body, id: &str, at: Option<Vec3>) -> Vec<FaceId> {
    if let Some(f) = body.find_face(id) {
        return vec![f];
    }
    let base = id.split('~').next().unwrap_or(id);
    let fam: Vec<FaceId> = body.face_ids().filter(|&f| crate::features::extrude::strip_region(&body.face(f).name) == base).collect();
    match at {
        None => fam,
        Some(p) => fam
            .into_iter()
            .filter(|&f| body.face(f).surface.distance(p) <= 1e-4 && ck_ops::boolean::classify::point_in_face(body, f, p, 1e-5) != ck_ops::boolean::classify::Where::Out)
            .collect(),
    }
}

/// Frame of the planar face `id` (see module docs).
pub fn face_frame(body: &Body, id: &str) -> Option<Frame> {
    let f = find_face(body, id)?;
    let Surface::Plane { frame } = &body.face(f).surface else {
        // GUESS: only analytic planes count as planar for sketching.
        return None;
    };
    let z = body.planar_normal(f);
    let o = z * z.dot(frame.o);
    let x = if z.y.abs() > 0.99 { Vec3::X } else { Vec3::Y.cross(z).normalize() };
    let y = z.cross(x);
    Some(Frame { o, x, y, z })
}

/// Centroid-anchored frame of a face (planar, cylindrical, conical, or spherical)
/// for Mate Connectors (`type: "connector"`).
pub fn face_connector_frame(body: &Body, id: &str) -> Option<Frame> {
    use ck_geom::curve::Curve;
    let f = find_face(body, id).or_else(|| crate::features::mate::find_ref(body, id))?;
    // Compute the bounding box center of the face's edges (handles both straight
    // polygons and circular caps/cylinders accurately).
    let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for e in body.face_edges(f) {
        let ed = body.edge(e);
        match &ed.curve {
            Curve::Line { o, d } => {
                let a = *o + *d * ed.t0;
                let b = *o + *d * ed.t1;
                lo = lo.min(a).min(b);
                hi = hi.max(a).max(b);
            }
            Curve::Circle { frame, r } => {
                // Full circle or arc: sample 16 points + endpoints for exact center on full circles
                let n = 16usize;
                for i in 0..=n {
                    let t = ed.t0 + (ed.t1 - ed.t0) * (i as f64 / n as f64);
                    let p = frame.o + frame.x * (r * t.cos()) + frame.y * (r * t.sin());
                    lo = lo.min(p);
                    hi = hi.max(p);
                }
            }
            c => {
                for p in c.sample(ed.t0, ed.t1, 16) {
                    lo = lo.min(p);
                    hi = hi.max(p);
                }
            }
        }
    }
    let center = (lo.x <= hi.x && lo.x.is_finite() && hi.x.is_finite()).then(|| (lo + hi).scale(0.5));
    match &body.face(f).surface {
        Surface::Plane { frame } => {
            let z = body.planar_normal(f);
            let o = match center {
                Some(c) => c - z * (c - frame.o).dot(z),
                None => frame.o,
            };
            let x = if z.y.abs() > 0.99 {
                Vec3::X.reject(z).try_normalize().unwrap_or(Vec3::X)
            } else {
                Vec3::Y.cross(z).try_normalize().unwrap_or(Vec3::X)
            };
            let y = z.cross(x);
            Some(Frame { o, x, y, z })
        }
        Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => {
            let z = frame.z.try_normalize()?;
            let o = match center {
                Some(c) => frame.o + z * (c - frame.o).dot(z),
                None => frame.o,
            };
            let x = frame.x.reject(z).try_normalize().unwrap_or_else(|| z.any_perp().normalize());
            let y = z.cross(x);
            Some(Frame { o, x, y, z })
        }
        Surface::Sphere { frame, .. } => {
            let z = frame.z.try_normalize().unwrap_or(Vec3::Z);
            let x = frame.x.reject(z).try_normalize().unwrap_or_else(|| z.any_perp().normalize());
            let y = z.cross(x);
            Some(Frame { o: frame.o, x, y, z })
        }
        _ => None,
    }
}

/// Edit distance between two face ids (to put the likeliest candidates first).
fn distance(a: &str, b: &str) -> usize {
    let (a, b): (Vec<char>, Vec<char>) = (a.chars().collect(), b.chars().collect());
    let mut row: Vec<usize> = (0..=b.len()).collect();
    for (i, ca) in a.iter().enumerate() {
        let mut prev = row[0];
        row[0] = i + 1;
        for (j, cb) in b.iter().enumerate() {
            let cur = row[j + 1];
            row[j + 1] = (prev + usize::from(ca != cb)).min(row[j] + 1).min(row[j + 1] + 1);
            prev = cur;
        }
    }
    row[b.len()]
}

/// `missingReference` for the face id `id` that no face of `bodies` carries, with what is there instead so the reference can
/// be repaired in one step: params `ref` (the id), `candidates` (up to six live face ids, those of the same feature first,
/// closest name first; else the three closest names of the whole model) and `hint`.
pub fn missing_face<'a>(bodies: impl IntoIterator<Item = &'a Body>, id: &str) -> FeatureError {
    let feat = id.split('.').next().unwrap_or(id);
    let names: Vec<String> = bodies.into_iter().flat_map(|b| b.face_ids().map(|f| b.face_id_str(f)).collect::<Vec<_>>()).collect();
    let mut same: Vec<&String> = names.iter().filter(|n| n.split('.').next() == Some(feat)).collect();
    same.sort_by_key(|n| (distance(n, id), n.as_str()));
    let (cands, hint): (Vec<String>, String) = if !same.is_empty() {
        let c: Vec<String> = same.iter().take(6).map(|n| (*n).clone()).collect();
        let h = format!("face {id} no longer exists; the faces of {feat} now are {}", c.join(", "));
        (c, h)
    } else {
        let mut all: Vec<&String> = names.iter().collect();
        all.sort_by_key(|n| (distance(n, id), n.as_str()));
        let c: Vec<String> = all.iter().take(3).map(|n| (*n).clone()).collect();
        let h = if c.is_empty() {
            format!("face {id} no longer exists and the model has no faces at this step")
        } else {
            format!("no face of {feat} exists at this step (the feature was removed, moved below this one, or consumed); the closest names are {}", c.join(", "))
        };
        (c, h)
    };
    // a SubD face named by its cage face id (`F2.S7.1`) whose cage face has no faces left: the face was deleted from the
    // cage (or the cage rebuilt); say so instead of pointing at a neighbour
    if let Some((sfeat, key)) = subd_face_key(id) {
        let prefix = format!("{sfeat}.S{key}.");
        let stable = |n: &String| n.split('.').next() == Some(sfeat) && subd_face_key(n).is_some();
        if names.iter().any(stable) && !names.iter().any(|n| n.starts_with(&prefix)) {
            let c: Vec<String> = cands.iter().filter(|n| stable(*n)).cloned().collect();
            let hint = format!(
                "face {id} was made from cage face {key} of {sfeat}, which is no longer in its cage (deleted, or the cage was rebuilt): pick a face of a cage face that remains{}, or undo the cage edit",
                if c.is_empty() { String::new() } else { format!(" ({})", c.join(", ")) }
            );
            return FeatureError::new(crate::regen::codes::MISSING_REFERENCE)
                .with("ref", Json::Str(id.to_string()))
                .with("candidates", Json::Arr(c.into_iter().map(Json::Str).collect()))
                .with("subdFace", Json::Str(key.to_string()))
                .with("hint", Json::Str(hint));
        }
    }
    FeatureError::new(crate::regen::codes::MISSING_REFERENCE)
        .with("ref", Json::Str(id.to_string()))
        .with("candidates", Json::Arr(cands.into_iter().map(Json::Str).collect()))
        .with("hint", Json::Str(hint))
}

/// `(feature, key)` of a SubD face named by its cage face id, `<feature>.S<key>.<sub>` (features/subd.rs: `key` a cage
/// face id, `m<id>`, `i<key>` or `w<key>e<k>`; `sub` a whole number), an instance suffix (`@...`) allowed; None for any
/// other name (`F2.S14`, a side face `F1.S.e2`).
pub fn subd_face_key(id: &str) -> Option<(&str, &str)> {
    let (feat, rest) = id.split_once('.')?;
    let rest = rest.split('@').next().unwrap_or(rest);
    let body = rest.strip_prefix('S')?;
    let (key, sub) = body.rsplit_once('.')?;
    let ok_key = !key.is_empty() && key.bytes().all(|b| b.is_ascii_digit() || matches!(b, b'm' | b'i' | b'w' | b'e')) && key.bytes().last().is_some_and(|b| b.is_ascii_digit());
    let ok_sub = !sub.is_empty() && sub.bytes().all(|b| b.is_ascii_digit());
    (ok_key && ok_sub).then_some((feat, key))
}

/// `missingEdge` for the pick between faces `a` and `b` that no edge joins any more. Says why: a name that no face carries
/// (with the missing-face candidates, params `gone`, `candidates`), or two live faces that no longer meet (params
/// `neighbours`: the faces `a` now meets). Params `faces` and `hint` always.
pub fn missing_edge(body: &Body, a: &str, b: &str) -> FeatureError {
    let base = FeatureError::new("missingEdge").with("faces", Json::Arr(vec![Json::Str(a.into()), Json::Str(b.into())]));
    let gone: Vec<&str> = [a, b].into_iter().filter(|n| body.find_face(n).is_none()).collect();
    if let Some(first) = gone.first() {
        let m = missing_face([body], first);
        let hint = m.params.iter().find(|(k, _)| k == "hint").and_then(|(_, v)| v.as_str()).unwrap_or("").to_string();
        let cands = m.params.iter().find(|(k, _)| k == "candidates").map(|(_, v)| v.clone()).unwrap_or(Json::Arr(vec![]));
        return base
            .with("gone", Json::Arr(gone.iter().map(|n| Json::Str((*n).to_string())).collect()))
            .with("candidates", cands)
            .with("hint", Json::Str(format!("the edge between {a} and {b} is gone: {hint}")));
    }
    let fa = body.find_face(a).expect("checked above");
    let mut near: Vec<String> = vec![];
    for e in body.face_edges(fa) {
        for g in body.edge_faces(e) {
            if g != fa {
                let n = body.face_id_str(g);
                if !near.contains(&n) {
                    near.push(n);
                }
            }
        }
    }
    near.sort_by_key(|n| (distance(n, b), n.clone()));
    near.truncate(6);
    let hint = if near.is_empty() {
        format!("{a} and {b} both exist but no edge joins them any more ({a} has no neighbour faces)")
    } else {
        format!("{a} and {b} both exist but no edge joins them any more; {a} now meets {}", near.join(", "))
    };
    base.with("neighbours", Json::Arr(near.into_iter().map(Json::Str).collect())).with("hint", Json::Str(hint))
}

#[cfg(test)]
mod tests {
    use super::distance;
    #[test]
    fn closest_names_come_first() {
        assert_eq!(distance("F3.S.e2", "F3.S.e2"), 0);
        assert!(distance("F3.S.e2", "F3.S.e3") < distance("F3.S.e2", "F3.C1"));
        assert_eq!(distance("", "ab"), 2);
    }
}
