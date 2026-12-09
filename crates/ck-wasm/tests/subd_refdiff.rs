//! `refDiff` over SubD cage edits (stable face ids, features/subd.rs): a cage face the edit split is reported as
//! `splitInto`, a deleted one as `removed`, both in `subdFaces` and on the warnings of the references into them. The
//! cages are those of crates/ck-model/tests/fixtures/subd_face_names.json (made by the part-model cage helpers).

use ck_json::Json;

const FIXTURE: &str = include_str!("../../ck-model/tests/fixtures/subd_face_names.json");

fn call(msg: &str) -> Json {
    ck_wasm::engine::install();
    let r = ck_server::handle(format!(r#"{{"id":1,"msg":{msg}}}"#).as_bytes());
    let jl = u32::from_le_bytes([r[0], r[1], r[2], r[3]]) as usize;
    let j = ck_json::parse(std::str::from_utf8(&r[4..4 + jl]).unwrap()).unwrap();
    assert_eq!(j.get("ok"), Some(&Json::Bool(true)), "{}", ck_json::to_string(&j));
    j.get("result").unwrap().clone()
}

fn cage(case: &str, which: &str) -> Json {
    ck_json::parse(FIXTURE).unwrap().get("cases").unwrap().get(case).unwrap().get(which).unwrap().clone()
}

fn without_ids(f: &Json) -> Json {
    let mut f = f.clone();
    if let Some(Json::Obj(kv)) = f.get_mut("cage") {
        kv.retain(|(k, _)| k != "faceIds" && k != "nextFaceId" && k != "splitFrom");
    }
    f
}

fn doc(subd: &Json, face: &str) -> String {
    format!(
        r#"{{"format":"ck-part","version":1,"features":[{},{{"type":"deleteFace","id":"F2","faces":["{face}"]}}]}}"#,
        ck_json::to_string(subd)
    )
}

fn ref_diff(base: &str, part: &str, extra: &str) -> Json {
    call(&format!(r#"{{"type":"refDiff","base":{base},"part":{part},"noCache":true{extra}}}"#))
}

/// An edge loop round column 0 of a torus cage: the six faces of that column are split (each keeps its id and gives a
/// new one); a reference into one of them is flagged with `subd.splitInto`, one into a face two columns away is not.
#[test]
fn an_edge_loop_reports_split_into() {
    let (b, a) = (cage("loop", "base"), cage("loop", "after"));
    let r = ref_diff(&doc(&b, "F1.S0.1"), &doc(&a, "F1.S0.1"), "");
    eprintln!("{}", ck_json::to_string(&r));
    let sf = r.get_arr("subdFaces").expect("subdFaces");
    assert_eq!(sf.len(), 6);
    for (j, c) in sf.iter().enumerate() {
        assert_eq!(c.get_str("feature"), Some("F1"));
        assert_eq!(c.get_f64("face"), Some(j as f64));
        let into: Vec<f64> = c.get_arr("splitInto").unwrap().iter().map(|x| x.as_f64().unwrap()).collect();
        assert_eq!(into, vec![j as f64, 48.0 + j as f64]);
        assert!(c.get("removed").is_none());
    }
    let w = r.get_arr("warnings").unwrap();
    assert_eq!(w.len(), 1, "{}", ck_json::to_string(&r));
    assert!(matches!(w[0].get_str("code"), Some("referenceSplit") | Some("referenceChanged")), "{}", ck_json::to_string(&w[0]));
    assert_eq!(w[0].get_str("feature"), Some("F2"));
    let tag = w[0].get("subd").unwrap();
    assert_eq!(tag.get_f64("face"), Some(0.0));
    assert_eq!(tag.get_arr("splitInto").unwrap().len(), 2);
    // a reference two columns away: nothing to say about it
    let r = ref_diff(&doc(&b, "F1.S20.1"), &doc(&a, "F1.S20.1"), "");
    assert_eq!(r.get_arr("warnings").unwrap().len(), 0, "{}", ck_json::to_string(&r));
    assert_eq!(r.get("ok"), Some(&Json::Bool(true)));
    assert_eq!(r.get_arr("subdFaces").unwrap().len(), 6);
}

/// A deleted cage face: `removed` in subdFaces, and the reference into it is lost, flagged `subd.removed`; the
/// regeneration error is missingReference on the referring feature. (refDiff follows references into the solid only, so
/// the reference warning is checked on a closed cage: the edge loop of `loop` taken out again, faces 48..53 removed.)
#[test]
fn a_deleted_face_is_reported_removed() {
    let (b, a) = (cage("delete", "base"), cage("delete", "after"));
    let r = ref_diff(&doc(&b, "F1.S2.0"), &doc(&a, "F1.S2.0"), "");
    let sf = r.get_arr("subdFaces").unwrap();
    assert_eq!(sf.len(), 1);
    assert_eq!(sf[0].get_f64("face"), Some(2.0));
    assert_eq!(sf[0].get("removed"), Some(&Json::Bool(true)));
    assert_eq!(ck_json::to_string(r.get("errors").unwrap()), r#"[["F2","missingReference"]]"#);
    // the loop taken out: the faces it added are removed
    let (b, a) = (cage("loop", "after"), cage("loop", "base"));
    let r = ref_diff(&doc(&b, "F1.S48.1"), &doc(&a, "F1.S48.1"), "");
    eprintln!("{}", ck_json::to_string(&r));
    let sf = r.get_arr("subdFaces").unwrap();
    assert_eq!(sf.iter().map(|c| c.get_f64("face").unwrap()).collect::<Vec<_>>(), vec![48.0, 49.0, 50.0, 51.0, 52.0, 53.0]);
    assert!(sf.iter().all(|c| c.get("removed") == Some(&Json::Bool(true))));
    let w = r.get_arr("warnings").unwrap();
    assert_eq!(w.len(), 1);
    assert_eq!(w[0].get_str("code"), Some("referenceLost"));
    assert_eq!(w[0].get("subd").unwrap().get_f64("face"), Some(48.0));
    assert_eq!(w[0].get("subd").unwrap().get("removed"), Some(&Json::Bool(true)));
    assert_eq!(ck_json::to_string(r.get("errors").unwrap()), r#"[["F2","missingReference"]]"#);
}

/// Without ids on either side nothing is reported by cage face (positions mean nothing across an edit).
#[test]
fn cages_without_ids_report_no_subd_faces() {
    let (b, a) = (without_ids(&cage("loop", "base")), without_ids(&cage("loop", "after")));
    let r = ref_diff(&doc(&b, "F1.S81"), &doc(&a, "F1.S81"), "");
    assert!(r.get("subdFaces").is_none(), "{}", ck_json::to_string(&r));
}

/// The first id-carrying edit of an old document renames its SubD faces (`S<n>` -> `S<id>.<sub>`); the reference to an
/// untouched face is lost and refDiff's repair relinks it to the same face under its new name.
#[test]
fn an_old_reference_is_repaired_to_the_new_name() {
    let (b, a) = (without_ids(&cage("loop", "base")), cage("loop", "after"));
    // legacy S81 = cage face 20, quad 1 (a torus at level 1: leaf 4c + k)
    let r = ref_diff(&doc(&b, "F1.S81"), &doc(&a, "F1.S81"), r#","repair":true"#);
    eprintln!("{}", ck_json::to_string(r.get("warnings").unwrap()));
    let w = r.get_arr("warnings").unwrap();
    assert_eq!(w.len(), 1);
    assert_eq!(w[0].get_str("code"), Some("referenceLost"));
    assert_eq!(w[0].get("suggest").and_then(|s| s.get_str("id")), Some("F1.S20.1"), "{}", ck_json::to_string(&w[0]));
    let fixed = r.get("repaired").unwrap();
    let f2 = fixed.get_arr("features").unwrap().iter().find(|f| f.get_str("id") == Some("F2")).unwrap();
    assert_eq!(ck_json::to_string(f2.get("faces").unwrap()), r#"["F1.S20.1"]"#);
}
