//! `meshToFeatures` (issue 10): meshes exported by our own kernel (`exportMesh`, f32 triangle soup like an STL) of solids with known
//! volumes come back as editable features: a plate with a bore as extrude + hole, a stepped shaft as a revolve. The answer is accepted
//! only inside the volume tolerance.

use ck_json::Json;

fn call(msg: &Json) -> (Json, Vec<u8>) {
    ck_wasm::engine::install();
    let body = ck_json::to_string(&Json::Obj(vec![("id".into(), Json::Num(1.0)), ("msg".into(), msg.clone())]));
    let r = ck_server::handle(body.as_bytes());
    let (j, bin) = ck_server::reply::decode(&r).unwrap();
    (ck_json::parse(j).unwrap(), bin.to_vec())
}

fn obj(kv: Vec<(&str, Json)>) -> Json {
    Json::Obj(kv.into_iter().map(|(k, v)| (k.to_string(), v)).collect())
}

/// Regenerate `features` on a tag and export its mesh: the positions of a triangle soup (f32 values).
fn exported_soup(features: &str) -> Vec<f64> {
    let part = ck_json::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#)).unwrap();
    let (r, _) = call(&obj(vec![("type", "regen".into()), ("tag", "src".into()), ("part", part)]));
    assert_eq!(r.get("ok"), Some(&Json::Bool(true)), "{r:?}");
    let (r, bin) = call(&obj(vec![("type", "exportMesh".into()), ("tag", "src".into())]));
    assert_eq!(r.get("ok"), Some(&Json::Bool(true)), "{r:?}");
    let res = r.get("result").unwrap();
    let (po, pl) = (res.get("positions").unwrap().get_f64("offset").unwrap() as usize, res.get("positions").unwrap().get_f64("len").unwrap() as usize);
    (0..pl).map(|i| f32::from_le_bytes(bin[po + 4 * i..po + 4 * i + 4].try_into().unwrap()) as f64).collect()
}

fn features(soup: &[f64], opts: &str) -> Json {
    let pos = Json::Arr(soup.iter().map(|&x| Json::Num(x)).collect());
    let msg = obj(vec![("type", "meshToFeatures".into()), ("positions", pos), ("opts", ck_json::parse(opts).unwrap())]);
    ck_wasm::mesh_features::run(&msg)
}

fn types(r: &Json) -> Vec<String> {
    r.get_arr("features").map(|a| a.iter().filter_map(|f| f.get_str("type").map(String::from)).collect()).unwrap_or_default()
}

const RECT: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p1","x":-30,"y":-20},{"id":"p2","x":30,"y":-20},{"id":"p3","x":30,"y":20},{"id":"p4","x":-30,"y":20}],"entities":[{"id":"e1","type":"line","p1":"p1","p2":"p2"},{"id":"e2","type":"line","p1":"p2","p2":"p3"},{"id":"e3","type":"line","p1":"p3","p2":"p4"},{"id":"e4","type":"line","p1":"p4","p2":"p1"}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#;
const HOLE: &str = r#"{"type":"sketch","id":"F3","plane":{"kind":"face","id":"F2.C1"},"points":[{"id":"k","x":5,"y":3}],"entities":[{"id":"pt1","type":"point","p":"k"}],"constraints":[]},
{"type":"hole","id":"F4","sketch":"F3","kind":"simple","diameter":6,"end":"through"}"#;

#[test]
fn plate_with_a_bore_is_an_extrude_and_a_hole() {
    let rect = RECT;
    let soup = exported_soup(&format!("{rect},{HOLE}"));
    let r = features(&soup, "{}");
    eprintln!("{}", ck_json::to_string(&r));
    let truth = 60.0 * 40.0 * 10.0 - std::f64::consts::PI * 9.0 * 10.0;
    let v = r.get("volumes").expect("volumes");
    eprintln!("volumes {v:?} truth {truth}");
    assert_eq!(r.get_bool("accepted"), Some(true), "{}", ck_json::to_string(&r));
    let t = types(&r);
    assert!(t.iter().any(|x| x == "extrude"), "{t:?}");
    assert!(t.iter().any(|x| x == "hole"), "{t:?}");
    assert!((v.get_f64("rebuilt").unwrap() - truth).abs() < 0.01 * truth);
}

#[test]
fn stepped_shaft_is_a_revolve() {
    let pts = [(0.0, 0.0), (10.0, 0.0), (10.0, 20.0), (6.0, 20.0), (6.0, 40.0), (0.0, 40.0)];
    let mut p: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    p.push(r#"{"id":"a1","x":0,"y":-100}"#.into());
    p.push(r#"{"id":"a2","x":0,"y":100}"#.into());
    let mut e: Vec<String> = (0..pts.len()).map(|i| format!(r#"{{"id":"e{i}","type":"line","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % pts.len())).collect();
    e.push(r#"{"id":"ax","type":"line","p1":"a1","p2":"a2","construction":true}"#.into());
    let src = format!(
        r#"{{"type":"sketch","id":"S","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{}],"constraints":[]}},{{"type":"revolve","id":"R","op":"add","sketch":"S","axis":"ax","angle":360}}"#,
        p.join(","),
        e.join(",")
    );
    let soup = exported_soup(&src);
    let r = features(&soup, "{}");
    eprintln!("{}", ck_json::to_string(&r));
    let truth = std::f64::consts::PI * (100.0 * 20.0 + 36.0 * 20.0);
    assert_eq!(r.get_bool("accepted"), Some(true), "{}", ck_json::to_string(&r));
    assert!(types(&r).iter().any(|x| x == "revolve"), "{:?}", types(&r));
    let v = r.get("volumes").unwrap();
    assert!((v.get_f64("rebuilt").unwrap() - truth).abs() < 0.01 * truth, "{v:?} {truth}");
}

#[test]
fn a_tight_tolerance_refuses_with_the_reason() {
    let rect = RECT;
    let soup = exported_soup(&format!("{rect},{HOLE}"));
    // the bore is a 6 mm polygon in the mesh: a one-in-a-million volume limit cannot hold
    let r = features(&soup, r#"{"volumeTol":1e-9}"#);
    assert_eq!(r.get_bool("accepted"), Some(false));
    assert!(r.get_str("reason").unwrap().contains("volume"), "{}", ck_json::to_string(&r));
}

/// A disc with a rounded top rim: the round is a torus in the refit; the rebuilt part is an extrude of the disc with the round kept
/// as a fillet feature.
#[test]
fn rounded_disc_round_is_a_torus_and_the_answer_is_honest() {
    let src = r#"{"type":"sketch","id":"S","plane":{"kind":"std","id":"front"},"points":[{"id":"p0","x":0,"y":0},{"id":"p1","x":20,"y":0},{"id":"p2","x":20,"y":6},{"id":"c","x":14,"y":6},{"id":"p3","x":14,"y":12},{"id":"p4","x":0,"y":12},{"id":"a1","x":0,"y":-100},{"id":"a2","x":0,"y":100}],"entities":[{"id":"e0","type":"line","p1":"p0","p2":"p1"},{"id":"e1","type":"line","p1":"p1","p2":"p2"},{"id":"e2","type":"arc","c":"c","p1":"p2","p2":"p3"},{"id":"e3","type":"line","p1":"p3","p2":"p4"},{"id":"e4","type":"line","p1":"p4","p2":"p0"},{"id":"ax","type":"line","p1":"a1","p2":"a2","construction":true}],"constraints":[]},{"type":"revolve","id":"R","op":"add","sketch":"S","axis":"ax","angle":360}"#;
    let soup = exported_soup(src);
    let r = features(&soup, "{}");
    eprintln!("accepted {:?} reason {:?} types {:?} volumes {:?}", r.get_bool("accepted"), r.get_str("reason"), types(&r), r.get("volumes"));
    assert!(r.get("import").unwrap().get("analytic").is_some());
    assert_eq!(r.get_bool("accepted"), Some(true), "{}", ck_json::to_string(&r));
    assert!(types(&r).iter().any(|x| x == "fillet"), "{:?}", types(&r));
    assert!(r.get("volumes").unwrap().get_f64("relativeError").unwrap() <= 0.01);
}
