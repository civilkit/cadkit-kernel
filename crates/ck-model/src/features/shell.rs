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
        if !matches!(body.face(id).surface, ck_geom::surface::Surface::Plane { .. } | ck_geom::surface::Surface::BSpline(_)) && !((!*outward && ck_ops::shell::is_through_hole_wall(body, id)) || ck_ops::shell::is_convex_cap(body, id) || ck_ops::shell::is_convex_cylinder_side(body, id)) {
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
                .with("detail", Json::Str(format!("opened face {name} is not planar, a dome or cone cap, or the wall of a through hole")))
                .with(
                    "hint",
                    Json::Str("a shell can be opened at a flat face, a free-form face, a dome, hemisphere or cone cap, or (inward only) the wall of a through hole; a round, torus or part-cylinder face cannot be removed: pick a flat face next to it, or shell the body closed".into()),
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
    let consumed = if *outward { None } else { consumed_rounds_shell(target, &open, t, &over) };
    let shelled = match consumed {
        Some(r) => r,
        None if over.is_empty() => ck_ops::shell::shell(target, &open, t, *outward, super::TOL),
        None => ck_ops::shell::shell_per_face(target, &open, t, &over, super::TOL),
    };
    // a closed inward shell of a convex turned body that the shell refuses (a ball tip or a round the wall passes): its cavity
    // is the body shrunk by the wall, which for a body with no concave edge is the moved faces run on until they meet; built
    // from the half-section (offsetBody's turned path) and cut from the body
    let shelled = match shelled {
        Err(e) if !*outward && open.is_empty() && over.is_empty() => turned_closed_shell(target, t).map_or(Err(e), Ok),
        Err(e) if !*outward && !open.is_empty() && over.is_empty() => turned_open_shell_fallback(target, &open, t).map_or(Err(e), Ok),
        r => r,
    };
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
    // walls that run past each other inside the material (a wall thicker than half the floor under a blind hole) pass the
    // loop checks and mesh closed, also as two lumps that overlap (the wall round a hole in an opened face): the shell is refused, with the largest wall under it that does not
    if let Some((a, b)) = super::move_face::crossed(&out, true) {
        if super::move_face::crossed(target, true).is_none() {
            let fe = FeatureError::new("shellTooThick").with(
                "detail",
                Json::Str(format!("the walls run through each other ({a} and {b} cross): the wall is more than half as thick as the material between two faces, so use a thinner one")),
            );
            let max = (over.is_empty() && ck_core::budget::since(started) <= ck_ops::shell::SEARCH_SKIP_MS)
                .then(|| {
                    super::max_size::largest_that_builds(t, None, |v| {
                        ck_ops::shell::shell_once(target, &open, v, *outward, super::TOL).is_ok_and(|x| ck_check::validate(&x, super::TOL).is_empty() && super::move_face::crossed(&x, true).is_none())
                    })
                })
                .flatten();
            return Err(match max {
                Some(m) => super::max_size::with_max_size(fe, "thickness", m, "mm"),
                None => fe,
            });
        }
    }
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

/// The convex rounds turned about an axis (a quarter torus round on the rim of a puck or a frustum) that an inward wall of
/// at least their tube radius consumes: the torus moved in by the wall turns inside out, and the faces it runs tangent into,
/// turned about the same axis (planes square to it, cylinders and cones on it), run on to meet sharply. A neighbour in `also`
/// (a straight round consumed with it: the torus is the corner where the round of a top edge turns round a vertical round)
/// goes with it and is not counted.
fn vanishing_ring_rounds(src: &Body, wall: &dyn Fn(ck_topo::body::FaceId) -> f64, also: &[ck_topo::body::FaceId]) -> Vec<ck_topo::body::FaceId> {
    use ck_geom::surface::Surface;
    src.face_ids()
        .filter(|&f| {
            let face = src.face(f);
            let w = wall(f);
            if !(w > 0.0) {
                return false;
            }
            if let Surface::Torus { frame, minor, major } = &face.surface {
                if !face.sense || w + 1e-9 < *minor {
                    return false;
                }
                let (o, z) = (frame.o, frame.z);
                let (mut n, mut with_also) = (0, false);
                for e in src.face_edges(f) {
                    let fs = src.edge_faces(e);
                    // (the round's own seam)
                    let Some(&g) = fs.iter().find(|&&g| g != f) else { continue };
                    if also.contains(&g) {
                        with_also = true;
                        continue;
                    }
                    let ok = match &src.face(g).surface {
                        Surface::Plane { frame: pf } => pf.z.cross(z).len() < 1e-9,
                        Surface::Cylinder { frame: cf, .. } | Surface::Cone { frame: cf, .. } => cf.z.cross(z).len() < 1e-9 && (cf.o - o).cross(z).len() < 1e-9 * (1.0 + major),
                        _ => false,
                    };
                    if !ok {
                        return false;
                    }
                    n += 1;
                }
                // (a corner torus between consumed rounds may be a spindle, its tube wider than its ring: it goes with them)
                return if with_also { n >= 1 } else { n >= 2 && *major > *minor };
            }
            // the ball corner where three consumed rounds meet (a block with every edge rounded, or a vertical round as wide as
            // the top rounds): consumed with them
            if let Surface::Sphere { r, .. } = &face.surface {
                if !face.sense || w + 1e-9 < *r || also.is_empty() {
                    return false;
                }
                let mut any = false;
                for e in src.face_edges(f) {
                    let fs = src.edge_faces(e);
                    let Some(&g) = fs.iter().find(|&&g| g != f) else { continue };
                    if !also.contains(&g) && !matches!(src.face(g).surface, Surface::Plane { .. }) {
                        return false;
                    }
                    any |= also.contains(&g);
                }
                return any;
            }
            if matches!(face.surface, Surface::BSpline(_)) && matches!(face.name.role, ck_topo::body::Role::Blend(_)) {
                let Some(r) = ck_ops::offset::face_min_radius(src, f, -w) else { return false };
                if r > w + 1e-6 * (1.0 + r) {
                    return false;
                }
                let mut sides: Vec<ck_topo::body::FaceId> = vec![];
                for e in src.face_edges(f) {
                    let fs = src.edge_faces(e);
                    let Some(&g) = fs.iter().find(|&&g| g != f) else { continue };
                    if src.face(g).name == face.name {
                        continue;
                    }
                    let m = src.edge_mid(e);
                    if super::offset_body::normal_at(src, f, m).dot(super::offset_body::normal_at(src, g, m)) <= 1.0 - 1e-5 {
                        return false;
                    }
                    if !sides.contains(&g) {
                        sides.push(g);
                    }
                }
                return sides.len() == 2;
            }
            false
        })
        .collect()
}

/// The closed inward shell of a turned body none of whose edges is concave, its cavity the body shrunk by `t` from the
/// half-section (see the call), checked: the cavity lies inside, its volume is the body's less the shell's and every sampled
/// point of the cavity's wall is `t` from the outside. `None` when the body is not such a body or a check fails.
fn turned_closed_shell(target: &Body, t: f64) -> Option<Body> {
    if !ck_ops::offset_turned::is_turned(target) {
        return None;
    }
    for e in target.edge_ids() {
        if super::offset_body::edge_convex(target, e) == Some(false) {
            // a concave edge: not smooth (tangent faces count as neither)
            let fs = target.edge_faces(e);
            let m = target.edge_mid(e);
            if fs.len() == 2 && super::offset_body::normal_at(target, fs[0], m).dot(super::offset_body::normal_at(target, fs[1], m)) < 1.0 - 1e-6 {
                return None;
            }
        }
    }
    let cavity = ck_ops::offset_turned::turned_offset(target, -t, "S").ok()?;
    let v_body = ck_topo::mass::mass_props(target).volume;
    let v_cav = ck_topo::mass::mass_props(&cavity).volume;
    if !(v_cav > 0.0 && v_cav < v_body) {
        return None;
    }
    // the cavity's wall is t from the body's outside
    let cs = ck_ops::contain::Containment::new(target, super::TOL);
    let mesh = ck_tess::mesh::tessellate(&cavity).mesh;
    let n = mesh.positions.len() / 3;
    for i in (0..n).step_by((n / 500).max(1)) {
        let p = ck_geom::Vec3::new(mesh.positions[3 * i] as f64, mesh.positions[3 * i + 1] as f64, mesh.positions[3 * i + 2] as f64);
        let (dist, _, _) = cs.nearest(p)?;
        if (dist - t).abs() > 2e-3 * t + 1e-6 {
            return None;
        }
    }
    let out = ck_ops::boolean::boolean(target, &cavity, ck_ops::boolean::Op::Cut, super::TOL).ok()?;
    let v_out = ck_topo::mass::mass_props(&out.body).volume;
    if out.mismatch.is_some() || ((v_body - v_cav) - v_out).abs() > 1e-9 * v_body || !ck_check::validate(&out.body, super::TOL).is_empty() {
        return None;
    }
    // (and it meshes closed for display, as offsetBody's results must)
    if super::move_face::mesh_open(&out.body) > super::move_face::mesh_open(target) {
        return None;
    }
    Some(out.body)
}

/// The open inward shell of a turned body none of whose edges is concave, built from the half-section and independently checked.
fn turned_open_shell_fallback(target: &Body, open: &[ck_topo::body::FaceId], t: f64) -> Option<Body> {
    if !open.iter().all(|&f| matches!(target.face(f).surface, ck_geom::surface::Surface::Plane { .. })) || !ck_ops::offset_turned::is_turned(target) {
        return None;
    }
    for e in target.edge_ids() {
        if super::offset_body::edge_convex(target, e) == Some(false) {
            let fs = target.edge_faces(e);
            let m = target.edge_mid(e);
            if fs.len() == 2 && super::offset_body::normal_at(target, fs[0], m).dot(super::offset_body::normal_at(target, fs[1], m)) < 1.0 - 1e-6 {
                return None;
            }
        }
    }
    let closed_faces: Vec<ck_topo::body::FaceId> = target.face_ids().filter(|f| !open.contains(f)).collect();
    let cs = ck_ops::contain::Containment::new(target, super::TOL);
    // An interior wall point must be at least `t` from every trimmed closed face (no wall thinner than `t`)
    // and lie on the exact `-t` offset surface of at least one closed face (its carrier distance equals `t`).
    let wall_ok = |p: ck_geom::Vec3| -> bool {
        let tol_w = 2e-3 * t + 1e-6;
        let trimmed = match cs.nearest(p) {
            Some((d, f, _)) if !open.contains(&f) => d,
            _ => closed_faces
                .iter()
                .map(|&f| {
                    let s = &target.face(f).surface;
                    let (u, v) = s.closest_param(p);
                    let foot = s.eval(u, v);
                    if ck_ops::boolean::classify::point_in_face(target, f, foot, super::TOL) != ck_ops::boolean::classify::Where::Out {
                        return foot.dist(p);
                    }
                    target
                        .face_edges(f)
                        .into_iter()
                        .map(|e| {
                            let ed = target.edge(e);
                            ck_ops::boolean::imprint::dist_in_range(&ed.curve, (ed.t0, ed.t1), p).1
                        })
                        .fold(f64::INFINITY, f64::min)
                })
                .fold(f64::INFINITY, f64::min),
        };
        if trimmed < t - tol_w {
            return false;
        }
        closed_faces.iter().any(|&f| {
            let s = &target.face(f).surface;
            let (u, v) = s.closest_param(p);
            (s.eval(u, v).dist(p) - t).abs() <= tol_w
        })
    };
    let v_body = ck_topo::mass::mass_props(target).volume;
    let built = ck_ops::offset_turned::turned_open_shell(target, open, t, "S").ok()?;
    match built {
        ck_ops::offset_turned::TurnedShell::Cavity(cavity) => {
            let v_cav = ck_topo::mass::mass_props(&cavity).volume;
            if !(v_cav > 0.0 && v_cav < v_body) {
                return None;
            }
            let mesh = ck_tess::mesh::tessellate(&cavity).mesh;
            let n = mesh.positions.len() / 3;
            for i in (0..n).step_by((n / 500).max(1)) {
                let p = ck_geom::Vec3::new(mesh.positions[3 * i] as f64, mesh.positions[3 * i + 1] as f64, mesh.positions[3 * i + 2] as f64);
                if cs.classify_point(p, super::TOL) != ck_ops::contain::Loc::In || !wall_ok(p) {
                    return None;
                }
            }
            let out = ck_ops::boolean::boolean(target, &cavity, ck_ops::boolean::Op::Cut, super::TOL).ok()?;
            let v_out = ck_topo::mass::mass_props(&out.body).volume;
            if out.mismatch.is_some() || ((v_body - v_cav) - v_out).abs() > 1e-9 * v_body || !ck_check::validate(&out.body, super::TOL).is_empty() {
                return None;
            }
            if super::move_face::mesh_open(&out.body) > super::move_face::mesh_open(target) {
                return None;
            }
            Some(out.body)
        }
        ck_ops::offset_turned::TurnedShell::Direct(out) => {
            let v_out = ck_topo::mass::mass_props(&out).volume;
            if !(v_out > 0.0 && v_out < v_body) || !ck_check::validate(&out, super::TOL).is_empty() {
                return None;
            }
            if super::move_face::mesh_open(&out) > super::move_face::mesh_open(target) {
                return None;
            }
            let mesh = ck_tess::mesh::tessellate(&out).mesh;
            let n = mesh.positions.len() / 3;
            for i in (0..n).step_by((n / 500).max(1)) {
                let p = ck_geom::Vec3::new(mesh.positions[3 * i] as f64, mesh.positions[3 * i + 1] as f64, mesh.positions[3 * i + 2] as f64);
                let (dist_any, _, _) = cs.nearest(p)?;
                if dist_any > 1e-3 * t + 1e-6 {
                    // interior wall point: must lie inside target at distance t from its closed faces
                    if cs.classify_point(p, super::TOL) != ck_ops::contain::Loc::In || !wall_ok(p) {
                        return None;
                    }
                }
            }
            Some(out)
        }
    }
}

fn consumed_failed(detail: String) -> ck_ops::shell::ShellError {
    ck_ops::shell::ShellError { code: "shellFailed".into(), detail: Some(detail), limit: None }
}

/// Inward shell of a body with straight convex rounds whose wall is at least their radius (a plate with rounded corners shelled
/// thicker than the rounds, shell/round-consumed, round-shrunk-to-an-edge). The cavity is the inward offset of the faces; a
/// round moved in by its radius or more is no face of it, the walls on either side run on and meet in a sharp edge. That
/// cavity is the offset of the body with those rounds deleted and their neighbours meeting sharply (`deleteFace` heal): the
/// rounds' other edges are convex, so they stay sharp in the offset. The cavity is cut from the body as it is.
///
/// `None` when no round is consumed (the ordinary shell). Otherwise the hollowed body or a refusal; never a body that fails the
/// check: the volume the cavity takes from the body, and the area it changes, must be those it takes from the healed body
/// when that is shelled the ordinary way (the same cavity, cut by a separate boolean from a body without the rounds).
fn consumed_rounds_shell(target: &Body, open: &[ck_topo::body::FaceId], t: f64, over: &[(ck_topo::body::FaceId, f64)]) -> Option<Result<Body, ck_ops::shell::ShellError>> {
    use ck_topo::body::FaceId;
    let wall = |f: FaceId| over.iter().find(|(g, _)| *g == f).map_or(t, |&(_, v)| v);
    let mut rounds = ck_ops::offset::vanishing_rounds(target, &|f| if open.contains(&f) { 0.0 } else { -wall(f) });
    let straight = rounds.clone();
    rounds.extend(vanishing_ring_rounds(target, &|f| if open.contains(&f) { 0.0 } else { wall(f) }, &straight));
    if rounds.is_empty() {
        return None;
    }
    let names = || rounds.iter().map(|&f| target.face_id_str(f)).collect::<Vec<_>>().join(", ");
    // a consumed round that is a fitted free-form blend between two analytic faces (the rim of a ball on a plane, rounded by
    // the free-form builder): its exact form is analytic (a torus about the axis) and the fitted one is about 1e-6 off it. The
    // hollowed body keeps that round on its outside, and the check below only compares the cavity, so the result would carry
    // an error no check here measures: refused with the reason
    if let Some(f) = rounds.iter().copied().find(|&f| fitted_round_between_analytic_faces(target, f)) {
        return Some(Err(consumed_failed(format!(
            "the wall ({}) consumes the round {}, a fitted free-form surface between faces whose exact round is a torus: the hollowed body would keep that fitted round, which is not the exact round and cannot be checked against it here, so the result is not returned; hollow the body before rounding the rim",
            wall(f),
            target.face_id_str(f)
        ))));
    }
    // every edge of a round other than its two tangent sides is convex (it stays sharp when the faces move in), and no face
    // beside a round is opened
    for &f in &rounds {
        for e in target.face_edges(f) {
            let fs = target.edge_faces(e);
            let Some(&g) = fs.iter().find(|&&g| g != f) else { continue };
            if rounds.contains(&g) {
                continue;
            }
            let m = target.edge_mid(e);
            let tangent = super::offset_body::normal_at(target, f, m).dot(super::offset_body::normal_at(target, g, m)) > 1.0 - 1e-6;
            if tangent && open.contains(&g) {
                return Some(Err(consumed_failed(format!(
                    "the round {} runs tangent into the opened face {} and the wall ({}) is at least its radius: an opening whose rim is a round the wall consumes is not built; shell first and round the rim afterwards, or use a wall thinner than the round",
                    target.face_id_str(f),
                    target.face_id_str(g),
                    wall(f)
                ))));
            }
            if !tangent && super::offset_body::edge_convex(target, e) != Some(true) {
                return Some(Err(consumed_failed(format!(
                    "the round {} is consumed by the wall ({}) but its edge with {} is not convex: the cavity there is not the sharp corner of its neighbours, which is not built; use a wall thinner than the round",
                    target.face_id_str(f),
                    wall(f),
                    target.face_id_str(g)
                ))));
            }
        }
    }
    // The healed body's cavity is the right one only where a consumed round has the same wall as every face it runs tangent
    // into and every consumed round it touches: a ball of that wall rolled inside the body then reaches into no corner a round
    // cut off (the rounded body is the sharp one opened by a ball no larger than the wall). Where the walls differ the thinner
    // neighbour's offset passes inside the round's circle, and the healed cavity would leave a wall thinner than any asked
    // behind the round (a crown's lid at 1.5 and its top rounds of 3 at the default 4 leave 1.2): refused.
    if let Some(e) = consumed_round_walls_differ(target, open, &rounds, &wall) {
        return Some(Err(e));
    }
    let sharp = match super::delete_face_heal::heal_faces(target, &rounds) {
        Ok(b) => b,
        Err(e) => {
            return Some(Err(consumed_failed(format!(
                "the wall consumes the rounds {} (radius at most the wall), so the cavity has sharp corners there, but the rounds could not be removed to build it: {}; use a wall thinner than the rounds",
                names(),
                e.detail
            ))))
        }
    };
    // faces of the healed body by name: the opened faces and the faces with their own wall
    let find = |f: FaceId| sharp.find_face(&target.face_id_str(f));
    let mut sharp_open = vec![];
    for &f in open {
        match find(f) {
            Some(g) => sharp_open.push(g),
            None => return Some(Err(consumed_failed(format!("the opened face {} was lost removing the consumed rounds {}", target.face_id_str(f), names())))),
        }
    }
    let mut sharp_over = vec![];
    for &(f, v) in over {
        match find(f) {
            Some(g) => sharp_over.push((g, v)),
            None => return Some(Err(consumed_failed(format!("the face {} was lost removing the consumed rounds {}", target.face_id_str(f), names())))),
        }
    }
    let sharp_wall = |g: FaceId| sharp_over.iter().find(|(h, _)| *h == g).map_or(t, |&(_, v)| v);
    let out = match ck_ops::shell::shell_with_cavity_of(target, &sharp, &sharp_open, &sharp_wall, super::TOL) {
        Ok(b) => b,
        Err(e) => return Some(Err(e)),
    };
    // check: the ordinary shell of the healed body (no round to consume) takes the same cavity out of it
    let reference = if sharp_over.is_empty() {
        ck_ops::shell::shell_once(&sharp, &sharp_open, t, false, super::TOL)
    } else {
        ck_ops::shell::shell_per_face(&sharp, &sharp_open, t, &sharp_over, super::TOL)
    };
    let reference = match reference {
        Ok(b) => b,
        Err(e) => {
            return Some(Err(consumed_failed(format!(
                "the wall consumes the rounds {}; the body without them does not shell to check the cavity against ({}{}), so the result is not returned",
                names(),
                e.code,
                e.detail.map(|d| format!(": {d}")).unwrap_or_default()
            ))))
        }
    };
    let m = |b: &Body| ck_topo::mass::mass_props(b);
    let (m0, m1, s0, s1) = (m(target), m(&out), m(&sharp), m(&reference));
    let (dv, dv_ref) = (m0.volume - m1.volume, s0.volume - s1.volume);
    let (da, da_ref) = (m1.area - m0.area, s1.area - s0.area);
    if std::env::var_os("CK_OFFSET_DEBUG").is_some() {
        eprintln!("consumed rounds {}: volume {} area {} (removed {dv} vs {dv_ref}, area change {da} vs {da_ref})", names(), m1.volume, m1.area);
    }
    if !(dv > 0.0) || (dv - dv_ref).abs() > 1e-9 * m0.volume.abs() || (da - da_ref).abs() > 1e-9 * m0.area.abs() {
        return Some(Err(consumed_failed(format!(
            "the wall consumes the rounds {}; the cavity cut from the body (volume {dv:.9}, area change {da:.9}) does not match the same cavity cut from the body without them (volume {dv_ref:.9}, area change {da_ref:.9}), so the result is not returned",
            names()
        ))));
    }
    // The check above compares the cavity with the healed body's own shell, so it cannot see the wall a deleted round had.
    // Independent of the heal and of the offset: every sampled point of the cavity's walls is at least its wall from each
    // kept face of the body as it is (the rounds included) and its wall from one of them.
    if let Err(why) = ck_ops::shell::cavity_walls_hold(target, &out, open, &wall, super::TOL) {
        return Some(Err(consumed_failed(format!(
            "the wall consumes the rounds {}; the hollowed body's walls do not hold the thickness asked: {why}; so the result is not returned",
            names()
        ))));
    }
    Some(Ok(out))
}

/// The refusal for a consumed round whose wall differs from that of a face it runs tangent into, or of another consumed round
/// it touches (along an edge or at a corner); `None` when the walls agree (always, with one wall for every face).
fn consumed_round_walls_differ(target: &Body, open: &[ck_topo::body::FaceId], rounds: &[ck_topo::body::FaceId], wall: &dyn Fn(ck_topo::body::FaceId) -> f64) -> Option<ck_ops::shell::ShellError> {
    use ck_topo::body::FaceId;
    let differ = |a: f64, b: f64| (a - b).abs() > 1e-12 * (1.0 + a.abs().max(b.abs()));
    let refuse = |f: FaceId, g: FaceId, how: &str| ck_ops::shell::ShellError {
        code: "shellFaceUnsupported".into(),
        detail: Some(format!(
            "the wall ({}) consumes the round {} (its radius is at most the wall), but {}, {how}, has a wall of {}: where the walls differ across a round the wall consumes, the thinner wall's cavity runs inside the round and would leave a wall thinner than any asked behind it, so the shell is not built; give the round and the faces beside it the same wall, or give the round a wall thinner than its radius",
            wall(f),
            target.face_id_str(f),
            target.face_id_str(g),
            wall(g)
        )),
        limit: None,
    };
    let verts = |f: FaceId| -> Vec<ck_topo::body::VertexId> {
        let mut v: Vec<_> = target.face_edges(f).into_iter().flat_map(|e| [target.edge(e).v0, target.edge(e).v1]).collect();
        v.sort();
        v.dedup();
        v
    };
    for &f in rounds {
        let wf = wall(f);
        for e in target.face_edges(f) {
            let fs = target.edge_faces(e);
            let Some(&g) = fs.iter().find(|&&g| g != f) else { continue };
            if open.contains(&g) {
                continue;
            }
            let m = target.edge_mid(e);
            let tangent = super::offset_body::normal_at(target, f, m).dot(super::offset_body::normal_at(target, g, m)) > 1.0 - 1e-6;
            if (tangent || rounds.contains(&g)) && differ(wall(g), wf) {
                return Some(refuse(f, g, if tangent { "which it runs tangent into" } else { "a consumed round beside it" }));
            }
        }
        let vf = verts(f);
        for &g in rounds {
            if g != f && differ(wall(g), wf) && verts(g).iter().any(|v| vf.binary_search(v).is_ok()) {
                return Some(refuse(f, g, "a consumed round that meets it at a corner"));
            }
        }
    }
    None
}

/// `f` is a B-spline blend face of `b` (a fitted round) whose tangent neighbours other than its own patches are all analytic
/// surfaces (plane, cylinder, cone, sphere, torus): a round whose exact form is analytic, stored fitted.
fn fitted_round_between_analytic_faces(b: &Body, f: ck_topo::body::FaceId) -> bool {
    use ck_geom::surface::Surface;
    let face = b.face(f);
    if !matches!(face.surface, Surface::BSpline(_)) || !matches!(face.name.role, ck_topo::body::Role::Blend(_)) {
        return false;
    }
    let mut sides = 0;
    for e in b.face_edges(f) {
        let fs = b.edge_faces(e);
        let Some(&g) = fs.iter().find(|&&g| g != f) else { continue };
        if b.face(g).name == face.name {
            continue;
        }
        if !matches!(b.face(g).surface, Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } | Surface::Torus { .. }) {
            return false;
        }
        sides += 1;
    }
    sides >= 2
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
