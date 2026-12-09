//! `matchSurface`: move the control rows of a sheet face next to one of its edges so that it meets a reference face
//! at G0..G3 (ck-ops `surfacing/match_surface.rs`; docs/match-surface.md).
//!
//! Wire: `{type:"matchSurface", id, target:{faces:[f], at}, reference:{faces:[g(, h)], at}, continuity:"G0".."G3",
//! scope?, tangentMode?:"keepParam"|"project", weight?:0, tol?:{gap, angle, curvature, rate}}`.
//! The result replaces the target's surface body under the feature id (face names kept). The regen reply's
//! `markers` carry `[id, {matchSurface:{.., measured:{gap, angle, curvature, rate}, reached, ..}, faces:[net]}]`.

use super::surfaces::{pick_edge, Slot};
use super::Brep;
use crate::regen::{codes, FeatureError, RegenState};
use crate::Feature;
use ck_geom::Vec3;
use ck_json::{Json, Obj};
use ck_ops::surfacing::match_surface as ms;

fn invalid(field: &str, detail: &str, hint: &str) -> FeatureError {
    let mut e = FeatureError::new(codes::INVALID_VALUE).with("field", Json::Str(field.into())).with("detail", Json::Str(detail.into()));
    if !hint.is_empty() {
        e = e.with("hint", Json::Str(hint.into()));
    }
    e
}

/// `{faces, at}` of a field.
fn edge_ref(f: &Feature, key: &str) -> Result<(Vec<String>, Option<Vec3>), FeatureError> {
    let r = f.raw.get(key).and_then(crate::EdgeRef::from_json).ok_or_else(|| FeatureError::new(codes::MISSING_REFERENCE).with("field", Json::Str(key.into())))?;
    if r.faces.is_empty() {
        return Err(FeatureError::new(codes::MISSING_REFERENCE).with("field", Json::Str(key.into())));
    }
    Ok((r.faces, r.at.map(|p| Vec3::new(p[0], p[1], p[2]))))
}

fn level_of(f: &Feature) -> Result<u8, FeatureError> {
    match f.raw.get("continuity") {
        None | Some(Json::Null) => Ok(2),
        Some(Json::Str(s)) => match s.to_ascii_uppercase().as_str() {
            "G0" => Ok(0),
            "G1" => Ok(1),
            "G2" => Ok(2),
            "G3" => Ok(3),
            _ => Err(invalid("continuity", &format!("unknown continuity {s}"), "Use G0, G1, G2 or G3.")),
        },
        Some(_) => Err(invalid("continuity", "continuity is a text", "Use G0, G1, G2 or G3.")),
    }
}

fn measured_json(m: &ms::Measured) -> Json {
    Obj::new()
        .put("gap", m.gap)
        .put("angle", m.angle)
        .put("curvature", m.curvature)
        .put("rate", m.rate.map_or(Json::Null, Json::Num))
        .put("samples", m.samples as f64)
        .put("rateSamples", m.rate_samples as f64)
        .build()
}

fn reached_json(r: Option<u8>) -> Json {
    r.map_or(Json::Null, |l| Json::Str(format!("G{l}")))
}

fn pair(a: usize, b: usize) -> Json {
    Json::Arr(vec![Json::Num(a as f64), Json::Num(b as f64)])
}

fn tol_json(t: &[f64; 4]) -> Json {
    Obj::new().put("gap", t[0]).put("angle", t[1]).put("curvature", t[2]).put("rate", t[3]).build()
}

pub fn exec_match_surface(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let (tfaces, tat) = edge_ref(f, "target")?;
    let (rfaces, rat) = edge_ref(f, "reference")?;
    let level = level_of(f)?;
    let mode = match f.raw.get("tangentMode") {
        None | Some(Json::Null) => ms::TangentMode::KeepParam,
        Some(Json::Str(s)) if s == "keepParam" => ms::TangentMode::KeepParam,
        Some(Json::Str(s)) if s == "project" => ms::TangentMode::Project,
        Some(_) => return Err(invalid("tangentMode", "tangentMode is keepParam or project", "")),
    };
    let scope = match f.raw.get("scope") {
        None | Some(Json::Null) => None,
        Some(_) => {
            let s = state.num(f, "scope", 0.0)?;
            if !(s >= 1.0 && s.fract() == 0.0 && s <= 1000.0) {
                return Err(invalid("scope", "scope is a whole number of rows, 1 or more", "Leave scope out for the minimum the continuity needs."));
            }
            Some(s as usize)
        }
    };
    // the reference is never moved: only weight 0 (all the movement on the target)
    if f.raw.get("weight").is_some_and(|w| !matches!(w, Json::Null)) {
        let w = state.num(f, "weight", 0.0)?;
        if w != 0.0 {
            return Err(invalid("weight", "the reference surface is never moved; only weight 0 is supported", "Leave weight out, or match the reference to the target in a second feature."));
        }
    }
    let mut tol = ck_ops::continuity::Settings::default().tol;
    if let Some(t) = f.raw.get("tol") {
        for (i, k) in ["gap", "angle", "curvature", "rate"].iter().enumerate() {
            if let Some(v) = t.get_f64(k) {
                if !(v > 0.0 && v.is_finite()) {
                    return Err(invalid("tol", &format!("tol.{k} must be above 0"), ""));
                }
                tol[i] = v;
            }
        }
    }
    let (tslot, tedge) = pick_edge(br, &tfaces, tat)?;
    let (rslot, redge) = pick_edge(br, &rfaces, rat)?;
    let tbody = br.slot_body(tslot).ok_or_else(|| FeatureError::new(codes::MISSING_REFERENCE))?.clone();
    let rbody = br.slot_body(rslot).ok_or_else(|| FeatureError::new(codes::MISSING_REFERENCE))?.clone();
    let tface = tbody.find_face(&tfaces[0]).ok_or_else(|| br.missing_face(&tfaces[0]))?;
    let rface = rbody.find_face(&rfaces[0]).ok_or_else(|| br.missing_face(&rfaces[0]))?;
    if tslot == rslot && tface == rface {
        return Err(invalid("reference", "the target and the reference are the same face", "Pick a face of another surface as the reference."));
    }
    if tslot == Slot::Solid {
        return Err(FeatureError::new("matchTargetShared")
            .with("detail", Json::Str("the target is a face of a solid; only a free sheet face can be moved".into()))
            .with("hint", Json::Str("Match a surface body's face, or delete the face from the solid first.".into())));
    }
    let spec = ms::Spec { level, scope, mode, tol };
    let tp = ms::Pick { body: &tbody, face: tface, edge: tedge };
    let rp = ms::Pick { body: &rbody, face: rface, edge: redge };
    let res = ms::match_surface(tp, rp, &spec, super::TOL);
    let m = match res {
        Ok(m) => m,
        Err(e) => {
            let mut fe = FeatureError::new(e.code).with("detail", Json::Str(e.detail.clone()));
            if !e.hint.is_empty() {
                fe = fe.with("hint", Json::Str(e.hint.clone()));
            }
            if matches!(e.code, "matchNeedsMoreFreedom" | "matchNotReached") {
                fe = fe.with("requested", Json::Str(format!("G{level}"))).with("reached", reached_json(e.measured.as_ref().and_then(|m| m.reached)));
                if let Some(h) = e.have {
                    fe = fe
                        .with("degreeU", Json::Num(h.degree.0 as f64))
                        .with("degreeV", Json::Num(h.degree.1 as f64))
                        .with("spansU", Json::Num(h.spans.0 as f64))
                        .with("spansV", Json::Num(h.spans.1 as f64));
                }
                fe = fe.with(
                    "needed",
                    e.needed.map_or(Json::Null, |n| Obj::new().put("degree", pair(n.degree.0, n.degree.1)).put("spans", pair(n.spans.0, n.spans.1)).build()),
                );
                fe = fe.with("measured", e.measured.as_ref().map_or(Json::Null, measured_json)).with("tol", tol_json(&tol));
            }
            if let Some((p, ang)) = e.at {
                fe = fe.with("at", Json::Arr(vec![Json::Num(p.x), Json::Num(p.y), Json::Num(p.z)])).with("angle", Json::Num(ang));
            }
            return Err(fe);
        }
    };
    // the reply: what was matched and the measured continuity, then the net (as freeform's marker)
    let mut net = vec![];
    if let ck_geom::surface::Surface::BSpline(bs) = &m.body.face(tface).surface {
        let pts = bs.ctrl.iter().map(|p| Json::Arr(vec![Json::Num(p.x), Json::Num(p.y), Json::Num(p.z)])).collect();
        net.push(
            Obj::new()
                .put("face", tfaces[0].as_str())
                .put("degree", pair(m.net.degree.0, m.net.degree.1))
                .put("spans", pair(m.net.spans.0, m.net.spans.1))
                .put("size", pair(m.size.0, m.size.1))
                .put("net", Json::Arr(pts))
                .build(),
        );
    }
    let info = Obj::new()
        .put("target", tfaces[0].as_str())
        .put("reference", rfaces[0].as_str())
        .put("continuity", format!("G{level}"))
        .put("reached", reached_json(m.measured.reached))
        .put("measured", measured_json(&m.measured))
        .put("tol", tol_json(&tol))
        .put("side", m.side.name())
        .put("reversed", m.reversed)
        .put("rows", m.rows as f64)
        .put("scope", m.scope as f64)
        .put("tangentMode", if mode == ms::TangentMode::Project { "project" } else { "keepParam" })
        .build();
    state.result.markers.push(Json::Arr(vec![Json::Str(f.id.clone()), Obj::new().put("matchSurface", info).put("faces", Json::Arr(net)).build()]));
    br.replace_slot(tslot, &f.id, m.body);
    Ok(())
}
