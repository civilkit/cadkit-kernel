//! `importBrep` through the full server path: OCCT BRep text (a shape stored in a FreeCAD document) -> the tag's body, with
//! `importStep`'s reply plus `import.sourceIndex` (the file's numbering of faces and edges).
use ck_json::Json;

fn call(msg: &str) -> Json {
    ck_wasm::engine::install();
    let body = format!(r#"{{"id":1,"msg":{msg}}}"#);
    let r = ck_server::handle(body.as_bytes());
    let jl = u32::from_le_bytes([r[0], r[1], r[2], r[3]]) as usize;
    ck_json::parse(std::str::from_utf8(&r[4..4 + jl]).unwrap()).unwrap()
}

fn fixture(name: &str) -> String {
    std::fs::read_to_string(format!("{}/../ck-io/tests/fixtures/brep/{name}", env!("CARGO_MANIFEST_DIR"))).unwrap()
}

fn import(tag: &str, text: &str, extra: &str) -> Json {
    let msg = ck_json::to_string(&Json::Obj(vec![("type".into(), Json::Str("importBrep".into())), ("tag".into(), Json::Str(tag.into())), ("data".into(), Json::Str(text.into()))]));
    // splice the extra options into the object
    let msg = if extra.is_empty() { msg } else { format!("{},{extra}}}", &msg[..msg.len() - 1]) };
    let r = call(&msg);
    assert_eq!(r.get_bool("ok"), Some(true), "{r:?}");
    r.get("result").cloned().unwrap()
}

fn num(j: &Json, k: &str) -> f64 {
    j.get(k).and_then(Json::as_f64).unwrap_or(f64::NAN)
}

#[test]
fn a_box_comes_in_as_a_valid_solid_with_the_files_numbering() {
    let res = import("b1", &fixture("box_20x30x10.brp"), "");
    assert!(res.get_arr("errors").unwrap().is_empty(), "{:?}", res.get("errors"));
    let faces = res.get("body").unwrap().get_arr("faces").unwrap();
    assert_eq!(faces.len(), 6);
    let imp = res.get("import").unwrap();
    assert_eq!(imp.get_str("format"), Some("brep"));
    assert_eq!(imp.get_str("root"), Some("solid"));
    assert_eq!(num(imp, "solids"), 1.0);
    assert_eq!(num(imp, "unitScale"), 1.0);
    let parts = imp.get_arr("parts").unwrap();
    assert_eq!(parts[0].get_str("outcome"), Some("solid"));
    let src = imp.get("sourceIndex").unwrap();
    let sf = src.get_arr("faces").unwrap();
    assert_eq!(sf.len(), 6);
    let ids: Vec<&str> = sf.iter().map(|f| f.get_str("id").unwrap()).collect();
    for (k, f) in sf.iter().enumerate() {
        assert_eq!(num(f, "index"), (k + 1) as f64);
        assert_eq!(f.get_str("status"), Some("built"));
        // each id is a face of the body
        assert!(faces.iter().any(|b| b.get_str("id") == Some(ids[k])), "{} not in the body", ids[k]);
    }
    let se = src.get_arr("edges").unwrap();
    assert_eq!(se.len(), 12);
    assert!(se.iter().all(|e| e.get_arr("faces").unwrap().len() == 2));
    let mp = call(r#"{"type":"massProps","tag":"b1"}"#);
    let m = mp.get("result").unwrap();
    assert!((num(m, "volume") - 6000.0).abs() < 1e-6, "{m:?}");
    let v = call(r#"{"type":"validate","tag":"b1"}"#);
    assert!(v.get("result").and_then(|r| r.get_arr("issues").or(r.as_arr())).map_or(true, |i| i.is_empty()), "{v:?}");
}

#[test]
fn heal_and_unit_are_the_import_step_options() {
    let t = fixture("cylinder_r8_h10.brp");
    let res = import("c1", &t, r#""heal":true"#);
    assert!(res.get_arr("errors").unwrap().is_empty(), "{:?}", res.get("errors"));
    assert!(res.get("import").unwrap().get("heal").is_some(), "heal report missing");
    let res = import("c2", &t, r#""unit":"mm""#);
    assert!(res.get_arr("errors").unwrap().is_empty());
    let res = import("c3", &t, r#""unit":"in""#);
    let e = &res.get_arr("errors").unwrap()[0];
    assert_eq!(e.as_arr().unwrap()[1].get_str("code"), Some("brepUnit"), "{e:?}");
}

#[test]
fn a_lone_face_is_a_surface_body_with_the_step_warning() {
    let res = import("p1", &fixture("rational_patch.brp"), "");
    assert!(res.get_arr("errors").unwrap().is_empty(), "{:?}", res.get("errors"));
    let s = res.get_arr("surfaces").unwrap();
    assert_eq!(s.len(), 1, "{:?}", res.get("surfaces").map(|_| ()));
    let w = res.get_arr("warnings").unwrap();
    assert_eq!(w[0].as_arr().unwrap()[1].get_str("code"), Some("importStepParts"));
    assert_eq!(num(res.get("import").unwrap(), "faces"), 1.0);
}

#[test]
fn text_that_is_not_brep_is_an_import_error_and_keeps_the_tag() {
    let res = import("b1", &fixture("box_20x30x10.brp"), "");
    assert!(res.get_arr("errors").unwrap().is_empty());
    let bad = import("b1", "ISO-10303-21;", "");
    let e = &bad.get_arr("errors").unwrap()[0];
    assert_eq!(e.as_arr().unwrap()[1].get_str("code"), Some("brepParse"), "{e:?}");
    // the previous state of the tag is kept
    let mp = call(r#"{"type":"massProps","tag":"b1"}"#);
    assert!((num(mp.get("result").unwrap(), "volume") - 6000.0).abs() < 1e-6);
}
