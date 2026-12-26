//! Stable SubD face names (features/subd.rs): with `cage.faceIds` a converted face is `<id>.S<key>.<sub>`, named by its
//! cage face's id, so edits elsewhere in the cage leave its name and its geometry as they were; without them it is
//! `<id>.S<n>` by position, exactly as before. The edited cages come from the part-model cage helpers
//! (fixtures/subd_face_names.json, written by tools/subd/names_fixtures.mjs): an edge loop, an extrusion, a deleted face, a
//! level change, symmetry added, a thickness, a rebuild from sections.
mod solids_common;
use ck_geom::subd::{Bezier, Leaves};
use ck_json::Json;
use ck_model::features::subd as sd;
use ck_topo::body::Body;
use solids_common::*;
use std::collections::HashMap;

const FIXTURE: &str = include_str!("fixtures/subd_face_names.json");

struct Case {
    base: Json,
    after: Json,
    untouched: Vec<u32>,
}

fn case(name: &str) -> Case {
    let j = ck_json::parse(FIXTURE).unwrap();
    let c = j.get("cases").and_then(|c| c.get(name)).unwrap_or_else(|| panic!("no case {name}"));
    Case {
        base: c.get("base").unwrap().clone(),
        after: c.get("after").unwrap().clone(),
        untouched: c.get_arr("untouched").unwrap().iter().map(|x| x.as_usize().unwrap() as u32).collect(),
    }
}

/// `f` with `key` set to `v` (or removed with None), at the top level or, with `cage`, inside the cage.
fn with(f: &Json, cage: bool, key: &str, v: Option<Json>) -> Json {
    let mut f = f.clone();
    let obj = if cage { f.get_mut("cage").unwrap() } else { &mut f };
    if let Json::Obj(kv) = obj {
        kv.retain(|(k, _)| k != key);
        if let Some(v) = v {
            kv.push((key.to_string(), v));
        }
    }
    f
}

fn legacy(f: &Json) -> Json {
    let f = with(f, true, "faceIds", None);
    let f = with(&f, true, "nextFaceId", None);
    with(&f, true, "splitFrom", None)
}

struct Out {
    codes: Vec<String>,
    errors: Vec<(String, ck_model::regen::FeatureError)>,
    vol: f64,
    /// the solid, else the sheet F1
    body: Option<Body>,
    report: Option<Json>,
}

fn regen(feats: &[Json]) -> Out {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, feats.iter().map(ck_json::to_string).collect::<Vec<_>>().join(","));
    let part = ck_model::Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(ck_model::features::Brep::new());
    let r = ck_model::regen::regen(&part, &ck_model::regen::RegenOpts::default(), &mut ex);
    let body = ex.0.body.clone().or_else(|| ex.0.surfs.iter().find(|(id, _)| id == "F1").map(|x| x.1.clone()));
    let vol = ex.0.body.as_ref().map_or(0.0, |b| ck_topo::mass::mass_props(b).volume);
    Out {
        codes: r.errors.iter().map(|e| e.error.code.clone()).collect(),
        errors: r.errors.iter().map(|e| (e.feature.clone(), e.error.clone())).collect(),
        vol,
        body,
        report: r.subd.iter().find(|x| x.0 == "F1").map(|x| x.1.clone()),
    }
}

fn names_of(b: &Body) -> Vec<String> {
    let mut v: Vec<String> = b.face_ids().map(|f| b.face_id_str(f)).collect();
    v.sort();
    v
}

/// The converted faces of a payload (no thickness), worked out as the feature does: name -> (exact, patch), and the
/// names in leaf order.
fn leaves(f: &Json) -> (HashMap<String, (bool, Bezier)>, Vec<String>, Leaves) {
    let (cage, mirrored) = sd::whole_cage(f, &|_| None).unwrap();
    let level = f.get_f64("level").unwrap_or(1.0) as u32;
    let (l, _) = sd::leaves_auto(&cage, level, sd::DEFAULT_REFINE).unwrap();
    let half = mirrored.as_ref().map_or(cage.f.len(), |m| m.half_faces);
    let keys = sd::face_ids_of(f, half).unwrap().map(|ids| sd::face_keys(&ids, mirrored.is_some(), &cage, false));
    let names: Vec<String> = sd::leaf_names(&cage, level, &l, keys.as_deref()).into_iter().map(|n| format!("F1.{n}")).collect();
    let map = names.iter().zip(&l.leaves).map(|(n, lf)| (n.clone(), (lf.exact, lf.bez))).collect();
    (map, names, l)
}

fn bez_dist(a: &Bezier, b: &Bezier) -> f64 {
    let mut d = 0.0f64;
    for i in 0..4 {
        for j in 0..4 {
            d = d.max(a[i][j].dist(b[i][j]));
        }
    }
    d
}

/// Cage face id of a stable name `F1.S<key>.<sub>` (`m<id>` too).
fn id_of(name: &str) -> Option<u32> {
    let (_, key) = ck_model::refs::subd_face_key(name)?;
    key.trim_start_matches('m').parse().ok()
}

/// Every face of an untouched cage face keeps its name, and an exact one its patch (to 1e-9 mm); returns how many exact
/// faces were compared.
fn untouched_keep(c: &Case, what: &str) -> usize {
    let (before, bn, _) = leaves(&c.base);
    let (after, _, _) = leaves(&c.after);
    let mut exact = 0;
    for n in bn.iter().filter(|n| id_of(n).is_some_and(|i| c.untouched.contains(&i))) {
        let (ex, p) = before[n];
        let Some((ex2, q)) = after.get(n) else { panic!("{what}: {n} is gone") };
        if ex && *ex2 {
            exact += 1;
            assert!(bez_dist(&p, q) < 1e-9, "{what}: {n} moved by {}", bez_dist(&p, q));
        }
    }
    eprintln!("{what}: {exact} exact faces of {} untouched cage faces kept their names and patches", c.untouched.len());
    exact
}

// ---------------------------------------------------------------- backward compatibility

/// A cage without faceIds is named exactly as before: `S<n>`, n the leaf's position. Pinned on the example documents
/// (tools/subd/examples) made before face ids existed.
#[test]
fn documents_without_face_ids_keep_their_names() {
    for (name, count, doc) in [
        ("subd-boss", 488, include_str!("../../../tools/subd/examples/subd-boss.ckpart")),
        ("subd-creased-box", 64, include_str!("../../../tools/subd/examples/subd-creased-box.ckpart")),
        ("subd-rounded-cylinder", 448, include_str!("../../../tools/subd/examples/subd-rounded-cylinder.ckpart")),
    ] {
        let j = ck_json::parse(doc).unwrap();
        let f = j.get_arr("features").unwrap()[0].clone();
        assert!(f.get("cage").unwrap().get("faceIds").is_none());
        let o = regen(std::slice::from_ref(&f));
        assert!(o.errors.is_empty(), "{name}: {:?}", o.codes);
        let b = o.body.unwrap();
        let (_, names, l) = leaves(&f);
        // S0, S1, .. in leaf order, each with its leaf's patch
        for (i, n) in names.iter().enumerate() {
            assert_eq!(n, &format!("F1.S{i}"), "{name}");
            let fid = b.find_face(n).unwrap_or_else(|| panic!("{name}: no face {n}"));
            let ck_geom::surface::Surface::BSpline(s) = &b.face(fid).surface else { panic!("{name}: {n} is not a B-spline") };
            let p = &l.leaves[i].bez;
            let d = (0..16).map(|k| s.ctrl[k].dist(p[k / 4][k % 4])).fold(0.0, f64::max);
            assert!(d == 0.0, "{name}: {n} is not leaf {i} ({d})");
        }
        assert_eq!(names_of(&b), { let mut v = names.clone(); v.sort(); v }, "{name}");
        eprintln!("{name}: {} faces S0..S{}", names.len(), names.len() - 1);
        assert_eq!(names.len(), count, "{name}: face count as before face ids");
    }
}

/// Default ids (0..n-1) change only the names: the same faces, the same patches, the same volume (to the last bit).
#[test]
fn default_ids_rename_only() {
    let c = case("loop");
    let old = legacy(&c.base);
    let (a, b) = (regen(std::slice::from_ref(&old)), regen(std::slice::from_ref(&c.base)));
    assert!(a.errors.is_empty() && b.errors.is_empty(), "{:?} {:?}", a.codes, b.codes);
    assert_eq!(a.vol.to_bits(), b.vol.to_bits(), "{} {}", a.vol, b.vol);
    let (_, on, ol) = leaves(&old);
    let (_, nn, nl) = leaves(&c.base);
    assert_eq!(on.len(), nn.len());
    for i in 0..on.len() {
        assert_eq!(ol.leaves[i].bez, nl.leaves[i].bez);
        // a torus at level 1: cage face c's quad k is leaf 4c + k, now S<c>.<k>
        assert_eq!(on[i], format!("F1.S{i}"));
        assert_eq!(nn[i], format!("F1.S{}.{}", i / 4, i % 4));
    }
    let (bb, nb) = (b.body.unwrap(), names_of(&a.body.unwrap()));
    assert_eq!(nb.len(), names_of(&bb).len());
    // the report: faceKeys only with ids
    assert!(a.report.unwrap().get("faceKeys").is_none());
    let keys = b.report.unwrap().get_arr("faceKeys").unwrap().to_vec();
    assert_eq!(keys.len(), 48);
    assert_eq!(keys[47], Json::Str("47".into()));
}

/// Part JSON round trip keeps faceIds (and nextFaceId, splitFrom) when the cage has them and adds nothing when it has not.
#[test]
fn round_trip_keeps_face_ids_only_when_present() {
    let c = case("loop");
    for (f, has) in [(c.after.clone(), true), (legacy(&c.after), false)] {
        let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, ck_json::to_string(&f));
        let p = ck_model::Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
        let back = p.to_json();
        let cage = back.get_arr("features").unwrap()[0].get("cage").unwrap().clone();
        assert_eq!(cage.get("faceIds").is_some(), has);
        assert_eq!(cage.get("splitFrom").is_some(), has);
        assert_eq!(cage.get("faceIds"), f.get("cage").unwrap().get("faceIds"));
        let again = ck_model::Part::from_json(&back).unwrap().to_json();
        assert_eq!(ck_json::to_string(&again), ck_json::to_string(&back));
    }
}

#[test]
fn bad_face_ids_are_refused() {
    let c = case("loop");
    let n = c.base.get("cage").unwrap().get_arr("faces").unwrap().len();
    let ids = |v: Vec<f64>| Some(Json::Arr(v.into_iter().map(Json::Num).collect()));
    for (what, f) in [
        ("short", with(&c.base, true, "faceIds", ids((0..n - 1).map(|x| x as f64).collect()))),
        ("twice", with(&c.base, true, "faceIds", ids((0..n).map(|x| (x.min(n - 2)) as f64).collect()))),
        ("fraction", with(&c.base, true, "faceIds", ids((0..n).map(|x| x as f64 + 0.5).collect()))),
        ("nextFaceId", with(&c.base, true, "nextFaceId", Some(Json::Num(3.0)))),
    ] {
        let o = regen(&[f]);
        assert_eq!(o.codes, ["subdInvalid"], "{what}");
    }
}

// ---------------------------------------------------------------- edits keep the untouched faces

/// An edge loop round one column of a torus: the faces two columns away keep their names and patches; under the old
/// names they would not (the split faces come first in the cage order, so every later position moved). A feature that
/// refers to one of them still builds.
#[test]
fn an_edge_loop_leaves_the_other_faces_named() {
    let c = case("loop");
    assert_eq!(untouched_keep(&c, "loop"), 30 * 4);
    // the old scheme: the same position now holds another patch
    let (ob, on, _) = leaves(&legacy(&c.base));
    let (oa, _, _) = leaves(&legacy(&c.after));
    let moved = on.iter().filter(|n| oa.get(*n).is_some_and(|q| bez_dist(&ob[*n].1, &q.1) > 1e-6)).count();
    assert!(moved > 100, "{moved}");
    // a reference into an untouched face, before and after
    let refer = Json::Obj(vec![("type".into(), Json::Str("deleteFace".into())), ("id".into(), Json::Str("F2".into())), ("faces".into(), Json::Arr(vec![Json::Str("F1.S20.1".into())]))]);
    for f in [&c.base, &c.after] {
        let o = regen(&[f.clone(), refer.clone()]);
        assert!(o.errors.is_empty(), "{:?}", o.errors.iter().map(|e| e.1.describe()).collect::<Vec<_>>());
    }
    // the split faces: 6 kept their id, 6 are new (48..53), all 54 named
    let o = regen(std::slice::from_ref(&c.after));
    assert!(o.errors.is_empty(), "{:?}", o.codes);
    let names = names_of(&o.body.unwrap());
    assert_eq!(names.len(), 54 * 4);
    for id in [0u32, 5, 48, 53] {
        assert_eq!(names.iter().filter(|n| id_of(n) == Some(id)).count(), 4, "id {id}");
    }
}

#[test]
fn an_extrusion_leaves_the_other_faces_named() {
    let c = case("extrude");
    assert_eq!(untouched_keep(&c, "extrude"), 30 * 4);
    let o = regen(std::slice::from_ref(&c.after));
    assert!(o.errors.is_empty(), "{:?}", o.codes);
    // the extruded face keeps id 2, the side quads are 48..51
    let names = names_of(&o.body.unwrap());
    for id in [2u32, 48, 51] {
        assert!(names.iter().any(|n| id_of(n) == Some(id)), "id {id}");
    }
}

/// A deleted cage face: the others keep their names; a feature that refers to one of its faces fails with
/// missingReference, and the hint says the cage face was deleted (not a nearest-name guess).
#[test]
fn deleting_a_referenced_face_is_an_error_with_a_hint() {
    let c = case("delete");
    assert_eq!(untouched_keep(&c, "delete"), 30 * 4);
    let refer = |face: &str| Json::Obj(vec![("type".into(), Json::Str("deleteFace".into())), ("id".into(), Json::Str("F2".into())), ("faces".into(), Json::Arr(vec![Json::Str(face.into())]))]);
    // before the delete both references resolve
    for face in ["F1.S2.0", "F1.S20.1"] {
        let o = regen(&[c.base.clone(), refer(face)]);
        assert!(o.errors.is_empty(), "{face}: {:?}", o.codes);
    }
    let o = regen(&[c.after.clone(), refer("F1.S20.1")]);
    assert!(o.errors.is_empty(), "{:?}", o.codes);
    let o = regen(&[c.after.clone(), refer("F1.S2.0")]);
    assert_eq!(o.codes, ["missingReference"]);
    let e = &o.errors[0];
    assert_eq!(e.0, "F2");
    let p = |k: &str| e.1.params.iter().find(|(n, _)| n == k).map(|x| x.1.clone());
    assert_eq!(p("ref"), Some(Json::Str("F1.S2.0".into())));
    assert_eq!(p("subdFace"), Some(Json::Str("2".into())));
    let hint = p("hint").and_then(|h| h.as_str().map(String::from)).unwrap();
    assert!(hint.contains("cage face 2 of F1") && hint.contains("no longer in its cage"), "{hint}");
    // the candidates are faces of cage faces that remain
    let cands = p("candidates").unwrap();
    assert!(!cands.as_arr().unwrap().is_empty() && cands.as_arr().unwrap().iter().all(|n| id_of(n.as_str().unwrap()).is_some_and(|i| i != 2)), "{}", ck_json::to_string(&cands));
}

/// Level 1 -> 2: every cage face keeps its id; its faces are subdivided once more (the sub numbers change), and the
/// corners of its level-1 faces are corners of its level-2 faces (the same limit surface).
#[test]
fn a_level_change_keeps_the_cage_face_ids() {
    let c = case("level");
    let (a, an, _) = leaves(&c.base);
    let (b, bn, _) = leaves(&c.after);
    assert_eq!(an.len() * 4, bn.len());
    for id in &c.untouched {
        let corners = |m: &HashMap<String, (bool, Bezier)>, names: &[String]| -> Vec<ck_core::linalg::Vec3> {
            names.iter().filter(|n| id_of(n) == Some(*id)).flat_map(|n| { let p = m[n].1; [p[0][0], p[0][3], p[3][0], p[3][3]] }).collect()
        };
        let (c1, c2) = (corners(&a, &an), corners(&b, &bn));
        assert_eq!(c1.len(), 16);
        assert_eq!(c2.len(), 64);
        for p in &c1 {
            assert!(c2.iter().any(|q| q.dist(*p) < 1e-9), "cage face {id}: corner {p:?} is not on its level-2 faces");
        }
    }
}

/// Symmetry added to a half panel: the given faces away from the seam keep their names and patches; the mirror images
/// are `Sm<id>.<sub>`, the reflections of `S<id>.*`. With a thickness the inner skin is `Si..`/`Sim..`, the wall `Sw..`.
#[test]
fn symmetry_names_the_mirror_images_m_id() {
    let c = case("symmetry");
    assert!(untouched_keep(&c, "symmetry") >= 24 * 4 / 2, "most far faces are exact");
    let (m, names, _) = leaves(&c.after);
    let ids: Vec<u32> = (0..36).collect();
    for id in &ids {
        let own: Vec<&String> = names.iter().filter(|n| n.starts_with(&format!("F1.S{id}."))).collect();
        let mir: Vec<&String> = names.iter().filter(|n| n.starts_with(&format!("F1.Sm{id}."))).collect();
        assert_eq!(own.len(), mir.len(), "id {id}");
        assert!(!own.is_empty());
        let pts = |v: &[&String]| -> Vec<ck_core::linalg::Vec3> { v.iter().flat_map(|n| { let p = m[*n].1; [p[0][0], p[0][3], p[3][0], p[3][3]] }).collect() };
        let (a, b) = (pts(&own), pts(&mir));
        for p in &a {
            let r = ck_core::linalg::Vec3::new(p.x, -p.y, p.z);
            assert!(b.iter().any(|q| q.dist(r) < 1e-9), "Sm{id}: no reflection of {p:?}");
        }
    }
    let o = regen(std::slice::from_ref(&c.after));
    assert!(o.errors.is_empty(), "{:?}", o.codes);
    let keys = o.report.unwrap().get_arr("faceKeys").unwrap().to_vec();
    assert_eq!(keys.len(), 72);
    assert_eq!((keys[0].clone(), keys[36].clone(), keys[71].clone()), (Json::Str("0".into()), Json::Str("m0".into()), Json::Str("m35".into())));
    let mut all = names_of(&o.body.unwrap());
    let mut want = names.clone();
    all.sort();
    want.sort();
    assert_eq!(all, want);
    // with a thickness: a valid solid with the skin and wall faces named after the sheet's faces
    let t = case("thickness");
    let o = regen(std::slice::from_ref(&t.after));
    assert!(o.errors.is_empty(), "{:?}", o.errors.iter().map(|e| e.1.describe()).collect::<Vec<_>>());
    assert!(o.vol > 0.0);
    let names = names_of(&o.body.unwrap());
    let count = |pre: &str| names.iter().filter(|n| n.starts_with(pre) && ck_model::refs::subd_face_key(n).is_some()).count();
    let (outer, inner, wall) = (names.iter().filter(|n| n.as_bytes().get(4).is_some_and(|b| b.is_ascii_digit()) || n.starts_with("F1.Sm")).count(), count("F1.Si"), count("F1.Sw"));
    eprintln!("thickness: {outer} sheet faces, {inner} inner skin faces, {wall} wall faces");
    assert!(outer > 0 && inner > 0 && wall > 0, "{outer} {inner} {wall}");
    assert_eq!(outer + inner + wall, names.len(), "every face named by a key");
}

/// Rebuilt from sections with the last section raised: the ids carry over (same grid), and the rows far from it keep
/// their faces' names and patches.
#[test]
fn a_rebuild_from_sections_keeps_the_far_rows() {
    let c = case("sections");
    assert!(untouched_keep(&c, "sections") >= 24 * 4 / 2);
    let o = regen(std::slice::from_ref(&c.after));
    assert!(o.errors.is_empty(), "{:?}", o.codes);
}

#[test]
fn stable_names_read_back() {
    use ck_model::refs::subd_face_key as k;
    assert_eq!(k("F2.S7.1"), Some(("F2", "7")));
    assert_eq!(k("F2.Sm7.0"), Some(("F2", "m7")));
    assert_eq!(k("F2.Swim3e2.4@F9.1"), Some(("F2", "wim3e2")));
    assert_eq!(k("F2.S14"), None);
    assert_eq!(k("F1.S.e2"), None);
    assert_eq!(k("F1.C0"), None);
}
