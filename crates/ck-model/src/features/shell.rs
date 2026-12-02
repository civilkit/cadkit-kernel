//! `shell` feature -> ck-ops shell. Errors: invalidValue (thickness <= 0),
//! missingReference (unknown face), nothingToCut (no body), shellTooThick /
//! shellUnsupported / shellFailed / offsetTooLarge / offsetUnsupported
//! (`params.detail`). `faceThickness: [{face, thickness}]` gives faces their own wall (errors invalidValue for a value
//! <= 0, missingReference, shellFaceOpen, shellFaceRepeat, shellFaceUnsupported; `maxSize` names one field, see `per_face_max`).
//! A wall too thick for the shape also carries `maxSize` (thickness), see max_size.rs.
//! With `faceThickness` the refusal's `maxSize` is for ONE field, see `per_face_max`.

use super::{boolean_span, Brep, FeatureKind};
use crate::regen::{FeatureError, RegenState};
use crate::Feature;
use ck_json::Json;
use ck_topo::body::Body;

pub fn exec_shell(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let FeatureKind::Shell { faces, outward, .. } = &f.kind else { unreachable!() };
    let t = state.size(f, "thickness", 0.0)?;
    let Some(body) = br.body.as_ref() else { return Err(crate::messages::no_body()) };
    if !(t > 0.0) {
        return Err(FeatureError::new(crate::regen::codes::INVALID_VALUE));
    }
    // per-face walls: names and values, checked before any work (ids are resolved against the body that is shelled)
    let mut per_face: Vec<(String, f64)> = vec![];
    let bad = |field: String, detail: &str| FeatureError::new(crate::regen::codes::INVALID_VALUE).with("field", Json::Str(field)).with("detail", Json::Str(detail.into()));
    let rows = match f.raw.get("faceThickness") {
        None | Some(Json::Null) => None,
        Some(Json::Arr(rows)) => Some(rows),
        Some(_) => return Err(bad("faceThickness".into(), "faceThickness is a list of {face, thickness} rows")),
    };
    if let Some(rows) = rows {
        for (i, row) in rows.iter().enumerate() {
            if !matches!(row, Json::Obj(_)) {
                return Err(bad(format!("faceThickness[{i}]"), "each faceThickness row is an object {face, thickness}"));
            }
            let Some(name) = row.get("face").and_then(|v| v.as_str()).filter(|n| !n.is_empty()).map(str::to_string) else {
                return Err(bad(format!("faceThickness[{i}].face"), "each faceThickness row names its face as a text"));
            };
            if matches!(row.get("thickness"), None | Some(Json::Null)) {
                return Err(bad(format!("faceThickness[{i}].thickness"), &format!("the row for face {name} has no thickness")));
            }
            let v = crate::expr::eval_field(row.get("thickness"), &state.vars, 0.0).map_err(FeatureError::new)?;
            if !(v > 0.0) || !v.is_finite() {
                return Err(FeatureError::new(crate::regen::codes::INVALID_VALUE)
                    .with("field", Json::Str(format!("faceThickness[{i}].thickness")))
                    .with("detail", Json::Str(format!("the wall of face {name} must be greater than 0, not {v}"))));
            }
            body.find_face(&name).ok_or_else(|| crate::refs::missing_face([body], &name))?;
            if faces.iter().any(|r| r.as_str() == name) {
                return Err(FeatureError::new("shellFaceOpen")
                    .with("face", Json::Str(name.clone()))
                    .with("detail", Json::Str(format!("face {name} is opened, so it has no wall of its own"))));
            }
            if per_face.iter().any(|(n, _)| *n == name) {
                return Err(FeatureError::new("shellFaceRepeat")
                    .with("face", Json::Str(name.clone()))
                    .with("detail", Json::Str(format!("face {name} is in the faceThickness list more than once"))));
            }
            per_face.push((name, v));
        }
    }
    if !per_face.is_empty() && *outward {
        return Err(FeatureError::new("shellFaceUnsupported").with("detail", Json::Str("a per-face thickness is only supported for an inward shell".into())));
    }
    let mut open = vec![];
    let mut single: Option<Body> = None;
    for r in faces {
        let id = body.find_face(r.as_str()).ok_or_else(|| crate::refs::missing_face([body], r.as_str()))?;
        // an opened face that is neither flat nor free-form is refused before any work: a round (blend face), cone or
        // cylinder wall has no opening the shell can build yet
        if !matches!(body.face(id).surface, ck_geom::surface::Surface::Plane { .. } | ck_geom::surface::Surface::BSpline(_)) && !(!*outward && (ck_ops::shell::is_through_hole_wall(body, id) || ck_ops::shell::is_convex_cap(body, id))) {
            let name = body.face_id_str(id);
            if !*outward && ck_ops::shell::is_blind_hole_wall(body, id) {
                return Err(FeatureError::new("shellUnsupported")
                    .with("face", Json::Str(name.clone()))
                    .with("detail", Json::Str(format!("opened face {name} is the wall of a blind hole: opening a blind hole is not supported, only a hole that goes right through")))
                    .with(
                        "hint",
                        Json::Str("pick the flat face the hole is cut into (the shell opens there and the hole stays a pocket in the wall), make the hole go through, or shell the body closed".into()),
                    ));
            }
            return Err(FeatureError::new("shellUnsupported")
                .with("face", Json::Str(name.clone()))
                .with("detail", Json::Str(format!("opened face {name} is not planar or the wall of a through hole")))
                .with(
                    "hint",
                    Json::Str("a shell can be opened at a flat face, a free-form face or the wall of a through hole; a round, cone or other cylinder face cannot be removed: pick a flat face next to it, or shell the body closed".into()),
                ));
        }
        open.push(id);
    }
    // with several lumps (bodies), only the lump that holds the open faces is shelled: another lump, a coincident
    // copy for one, would otherwise take part in the cavity boolean
    let mut lump_of_open: Vec<_> = open.iter().map(|&g| body.face_lump(g)).collect();
    lump_of_open.sort_unstable();
    lump_of_open.dedup();
    let others: Option<Body> = if body.lump_ids().count() > 1 && lump_of_open.len() == 1 {
        let mine = ck_topo::mass::lump_faces(body, lump_of_open[0]);
        let rest: Vec<_> = body.face_ids().filter(|g| !mine.contains(g)).collect();
        let mut sub = ck_ops::boolean::assemble::rebuild_in_order(body, &mine);
        ck_topo::region::rebuild_lumps(&mut sub);
        let names: Vec<String> = open.iter().map(|&g| body.face(g).name.id()).collect();
        let mut ids = vec![];
        for n in &names {
            ids.push(sub.find_face(n).ok_or_else(|| crate::refs::missing_face([&sub], n))?);
        }
        open = ids;
        let mut others = ck_ops::boolean::assemble::rebuild_in_order(body, &rest);
        ck_topo::region::rebuild_lumps(&mut others);
        single = Some(sub);
        Some(others)
    } else {
        None
    };
    let target = single.as_ref().unwrap_or(body);
    let started = ck_core::budget::mark();
    let mut over = vec![];
    for (n, v) in &per_face {
        // (a face of another lump than the opened one is not part of this shell)
        let id = target.find_face(n).ok_or_else(|| {
            FeatureError::new("shellFaceUnsupported")
                .with("face", Json::Str(n.clone()))
                .with("detail", Json::Str(format!("face {n} is not on the body that holds the opened faces")))
        })?;
        over.push((id, *v));
    }
    let shelled = if over.is_empty() { ck_ops::shell::shell(target, &open, t, *outward, super::TOL) } else { ck_ops::shell::shell_per_face(target, &open, t, &over, super::TOL) };
    let out = shelled.map_err(|e| {
        if !over.is_empty() {
            // the limit the offset named is for one wall of `t`: with own walls it would mislead, so only the cause is kept
            let mut fe = FeatureError::new(&e.code);
            if let Some(d) = e.detail {
                fe = fe.with("detail", Json::Str(d));
            }
            if e.code == "shellTooThick" || e.code == "offsetTooLarge" || e.code == "shellFailed" {
                fe = fe.with("hint", Json::Str("lower the default thickness or the thickness of the faces in faceThickness; the faces named in the detail are the thin spot".into()));
                let slow = ck_core::budget::since(started) > ck_ops::shell::SEARCH_SKIP_MS;
                if !slow && super::max_size::blend_search_enabled() {
                    if let Some((field, face, m)) = per_face_max(target, &open, t, &over, &per_face) {
                        if let Some(n) = face {
                            fe = fe.with("face", Json::Str(n));
                        }
                        fe = super::max_size::with_max_size(fe, &field, m, "mm");
                    }
                }
            }
            return fe;
        }
        // a refusal that took longer than the search window (the shell itself skipped its own search) gets no verification
        // builds either: each would cost as much again
        let slow = ck_core::budget::since(started) > ck_ops::shell::SEARCH_SKIP_MS;
        // a curvature refusal the shell made without building its wall (the body at the asked wall was not valid): the wall
        // it names is not built here either, each try would cost seconds and fail
        let unbuilt = e.detail.as_deref().is_some_and(|d| d.ends_with(&format!("({})", ck_ops::shell::UNBUILT_NOTE)));
        // a wall too thick for the shape: the largest that builds, from the thickness the shell named (verified, then
        // pushed towards the refused one). Without a named thickness the shell's own search found none: say nothing.
        let named = e.limit.as_ref().map(|l| l.max_thickness).filter(|m| *m > 0.0);
        let max = match (e.code.as_str(), named) {
            ("shellTooThick" | "shellFailed" | "offsetTooLarge", Some(m)) if !slow && !unbuilt => {
                let before = ck_check::validate(target, super::TOL).len();
                super::max_size::largest_that_builds(t, Some(m), |v| {
                    ck_ops::shell::shell_once(target, &open, v, *outward, super::TOL).is_ok_and(|b| ck_check::validate(&b, super::TOL).len() <= before)
                })
            }
            _ => None,
        };
        let mut fe = FeatureError::new(&e.code);
        let mut detail = None;
        if let Some(mut d) = e.detail {
            // the thickness the shell named in its own words is a bound it computed, not one it built; once a verified size is
            // known, the sentence says that one (so "use at most" never disagrees with `maxSize`, nor offers a wall that fails)
            if let Some(m) = max {
                d = say_verified_limit(&d, m);
            }
            fe = fe.with("detail", Json::Str(d.clone()));
            detail = Some(d);
        }
        // a thickness the shell named that does not build a valid body is not offered (the solidcore #1528 plate: the
        // offset named 1.18 mm, which built a body with a vertex off its edge)
        let unverified = named.is_some() && max.is_none() && !slow && matches!(e.code.as_str(), "shellTooThick" | "shellFailed" | "offsetTooLarge");
        if let Some(l) = &e.limit {
            fe = super::offset_limit_params(fe, l);
            if unverified || unbuilt || (slow && named.is_some()) {
                fe.params.retain(|(k, _)| k != "maxThickness");
            } else if let Some(m) = max {
                for (k, v) in fe.params.iter_mut() {
                    if k == "maxThickness" {
                        *v = Json::Num(m);
                    }
                }
            }
        }
        if unverified {
            fe = fe.with(
                "hint",
                Json::Str("no thinner wall builds a valid body for this shape either, so the thickness in the detail does not help: shell before adding holes or cut-outs that cross curved walls, or change the shape".into()),
            );
        }
        if e.code == "offsetUnsupported" {
            if let Some(d) = detail {
                fe = super::offset_unsupported_hint(fe, &d);
            }
        }
        match max {
            Some(m) => super::max_size::with_max_size(fe, "thickness", m, "mm"),
            None => fe,
        }
    })?;
    let (before, after) = (body.num_faces(), out.num_faces());
    br.spans.push(boolean_span(ck_ops::boolean::Op::Cut, before, before, after));
    match others {
        Some(rest) => {
            br.body = Some(rest);
            br.append_body(&out);
        }
        None => br.body = Some(out),
    }
    Ok(())
}

/// `detail` with the number after its last "use at most" replaced by `m` (a thickness that was built).
fn say_verified_limit(detail: &str, m: f64) -> String {
    const KEY: &str = "use at most ";
    match detail.rfind(KEY) {
        Some(i) => {
            let rest = &detail[i + KEY.len()..];
            let end = rest.find(" mm").unwrap_or(rest.len());
            format!("{}{KEY}{m}{}", &detail[..i], &rest[end..])
        }
        None => detail.to_string(),
    }
}

/// The largest value of the wall that is thickest (the default `thickness`, or the `faceThickness` row with the largest value;
/// the others kept as they are) for which the shell builds a valid body no worse than the input. Returns `(field, face, value)`:
/// `field` is `"thickness"` or `"faceThickness[i].thickness"` (`i` = the row's position in the list the user wrote), `face` the
/// row's face. The value is one that was built, so writing it into that field gives a body. The next thickest walls are tried
/// when lowering the thickest one cannot help (three fields at most). A body above the big-body face threshold uses the
/// reduced [`super::max_size::BigBudget`]. `None` when no value of any of those fields builds.
fn per_face_max(target: &Body, open: &[ck_topo::body::FaceId], t: f64, over: &[(ck_topo::body::FaceId, f64)], rows: &[(String, f64)]) -> Option<(String, Option<String>, f64)> {
    // (row index or None for the default, asked value), thickest first; a tie keeps the default first
    let mut cands: Vec<(Option<usize>, f64)> = vec![(None, t)];
    cands.extend(over.iter().enumerate().map(|(i, (_, v))| (Some(i), *v)));
    cands.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal));
    let before = ck_check::validate(target, super::TOL).len();
    let big = target.num_faces() > super::max_size::big_body_faces();
    let mut budget = super::max_size::BigBudget::new();
    let started = ck_core::budget::mark();
    for (row, asked) in cands.into_iter().take(3) {
        if ck_core::budget::since(started) > super::max_size::SEARCH_MS {
            break;
        }
        let mut ok = |v: f64| {
            if big && !budget.allow() {
                return false;
            }
            let (mut def, mut own) = (t, over.to_vec());
            match row {
                None => def = v,
                Some(i) => own[i].1 = v,
            }
            ck_ops::shell::shell_per_face(target, open, def, &own, super::TOL).is_ok_and(|b| ck_check::validate(&b, super::TOL).len() <= before)
        };
        if let Some(m) = super::max_size::largest_that_builds(asked, None, &mut ok) {
            return Some(match row {
                None => ("thickness".to_string(), None, m),
                Some(i) => (format!("faceThickness[{i}].thickness"), Some(rows[i].0.clone()), m),
            });
        }
    }
    None
}
