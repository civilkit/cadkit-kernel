//! `importXt` on the synthetic bare Parasolid files (a named 10 mm cube and a 10 x 10 mm sheet body), and the saved form:
//! `importBody` of format `xt` must give the same solids and surface bodies.

use ck_json::Json;

fn request(msg: Vec<(String, Json)>) -> Json {
    ck_wasm::engine::install();
    let body = ck_json::to_string(&Json::Obj(vec![("id".into(), Json::Num(1.0)), ("msg".into(), Json::Obj(msg))]));
    let r = ck_server::handle(body.as_bytes());
    let (j, _) = ck_server::reply::decode(&r).unwrap();
    ck_json::parse(j).unwrap().get("result").cloned().expect("a result")
}

fn import(tag: &str, bytes: &[u8]) -> Json {
    request(vec![("type".into(), "importXt".into()), ("tag".into(), tag.into()), ("name".into(), "file".into()), ("data".into(), ck_text::base64_encode(bytes).into())])
}

fn mass(tag: &str) -> (f64, f64) {
    let r = request(vec![("type".into(), "massProps".into()), ("tag".into(), tag.into())]);
    (r.get("volume").and_then(|v| v.as_f64()).unwrap(), r.get("area").and_then(|v| v.as_f64()).unwrap())
}

/// (faces of the body, ids and face counts of the surface bodies)
fn shape(r: &Json) -> (usize, Vec<(String, usize)>) {
    let faces = |b: &Json| b.get("faces").and_then(|f| f.as_arr()).map_or(0, |f| f.len());
    let surfaces = r.get("surfaces").and_then(|s| s.as_arr()).unwrap_or(&[]);
    let surfaces = surfaces.iter().map(|s| s.as_arr().unwrap()).map(|s| (s[0].as_str().unwrap().split('.').next_back().unwrap().to_string(), faces(&s[1]))).collect();
    (r.get("body").map_or(0, faces), surfaces)
}

#[test]
fn a_bare_file_imports_and_reopens_from_the_saved_part() {
    for (file, encoding) in [("synthetic_cube_sheet.x_t", "text"), ("synthetic_cube_sheet.x_b", "binary")] {
        let bytes = std::fs::read(format!("{}/../ck-sldprt/tests/fixtures/{file}", env!("CARGO_MANIFEST_DIR"))).unwrap();
        let r = import("x", &bytes);
        let info = r.get("import").unwrap();
        assert_eq!(info.get_str("format"), Some("xt"));
        assert_eq!(info.get_str("encoding"), Some(encoding));
        assert_eq!(info.get("solids").and_then(|v| v.as_f64()), Some(1.0));
        assert_eq!(info.get("sheets").and_then(|v| v.as_f64()), Some(1.0));
        assert_eq!(shape(&r), (6, vec![("P2".to_string(), 1)]), "{file}");
        let (volume, area) = mass("x");
        assert!((volume - 1000.0).abs() < 1e-6 && (area - 600.0).abs() < 1e-6, "{volume} {area}");

        // the part the app saves
        let blob = ck_text::base64_encode(&bytes);
        let key = ck_model::features::import_step::blob_key(&blob);
        let feature = Json::Obj(vec![("type".into(), "importBody".into()), ("id".into(), "F1".into()), ("format".into(), "xt".into()), ("blob".into(), key.as_str().into())]);
        let part = Json::Obj(vec![("format".into(), "ck-part".into()), ("version".into(), Json::Num(1.0)), ("blobs".into(), Json::Obj(vec![(key.clone(), blob.as_str().into())])), ("features".into(), Json::Arr(vec![feature]))]);
        let back = request(vec![("type".into(), "regen".into()), ("tag".into(), "back".into()), ("part".into(), part)]);
        assert_eq!(back.get("errors").and_then(|e| e.as_arr()).map(|e| e.len()), Some(0), "{}", ck_json::to_string(&back));
        assert_eq!(shape(&back), shape(&r), "{file}");
        assert_eq!(mass("back"), (volume, area));
    }
}

#[test]
fn a_refused_file_says_why_in_plain_words_and_leaves_the_tag_alone() {
    let good = std::fs::read(format!("{}/../ck-sldprt/tests/fixtures/synthetic_cube_sheet.x_b", env!("CARGO_MANIFEST_DIR"))).unwrap();
    import("y", &good);
    let r = import("y", &good[..good.len() / 2]);
    assert!(matches!(r.get("body"), Some(Json::Null)));
    let errors = r.get("errors").and_then(|e| e.as_arr()).unwrap();
    let e = &errors[0].as_arr().unwrap()[1];
    let message = e.get("params").and_then(|p| p.get_str("message")).unwrap();
    assert!(message.starts_with("This file is damaged or incomplete"), "{message}");
    assert!((mass("y").0 - 1000.0).abs() < 1e-6);
}
