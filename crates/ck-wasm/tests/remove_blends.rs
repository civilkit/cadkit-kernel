//! `removeBlends` through the server: a plate with four rounded corners comes back as the sharp plate under `<tag>.sharp`.
use ck_json::Json;

fn call(msg: &Json) -> Json {
    ck_wasm::engine::install();
    let body = ck_json::to_string(&Json::Obj(vec![("id".into(), Json::Num(1.0)), ("msg".into(), msg.clone())]));
    let r = ck_server::handle(body.as_bytes());
    let (j, _) = ck_server::reply::decode(&r).unwrap();
    ck_json::parse(j).unwrap()
}

fn obj(kv: Vec<(&str, Json)>) -> Json {
    Json::Obj(kv.into_iter().map(|(k, v)| (k.to_string(), v)).collect())
}

const RECT: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p1","x":-30,"y":-20},{"id":"p2","x":30,"y":-20},{"id":"p3","x":30,"y":20},{"id":"p4","x":-30,"y":20}],"entities":[{"id":"e1","type":"line","p1":"p1","p2":"p2"},{"id":"e2","type":"line","p1":"p2","p2":"p3"},{"id":"e3","type":"line","p1":"p3","p2":"p4"},{"id":"e4","type":"line","p1":"p4","p2":"p1"}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#;
const FILLETS: &str = r#"{"type":"fillet","id":"F5","radius":5,"edges":[{"faces":["F2.S.e1","F2.S.e2"]},{"faces":["F2.S.e2","F2.S.e3"]},{"faces":["F2.S.e3","F2.S.e4"]},{"faces":["F2.S.e4","F2.S.e1"]}]}"#;

#[test]
fn rounded_plate_becomes_the_sharp_plate() {
    let part = ck_json::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{RECT},{FILLETS}]}}"#)).unwrap();
    let r = call(&obj(vec![("type", "regen".into()), ("tag", "p".into()), ("part", part)]));
    assert_eq!(r.get("ok"), Some(&Json::Bool(true)), "{r:?}");
    let r = call(&obj(vec![("type", "recognize".into()), ("tag", "p".into())]));
    let blends = r.get("result").unwrap().get_arr("blends").unwrap();
    assert_eq!(blends.len(), 4, "{r:?}");
    let r = call(&obj(vec![("type", "removeBlends".into()), ("tag", "p".into())]));
    let res = r.get("result").unwrap();
    assert_eq!(res.get_bool("applied"), Some(true), "{r:?}");
    assert_eq!(res.get_arr("removed").unwrap().len(), 4);
    assert_eq!(res.get_arr("refused").unwrap().len(), 0);
    let m = call(&obj(vec![("type", "massProps".into()), ("tag", "p.sharp".into())]));
    let v = m.get("result").unwrap().get_f64("volume").unwrap();
    assert!((v - 24000.0).abs() < 1e-3, "{v}");
    // the tag's own body is untouched
    let m = call(&obj(vec![("type", "massProps".into()), ("tag", "p".into())]));
    assert!(m.get("result").unwrap().get_f64("volume").unwrap() < 23800.0);
    // a radius window with no blend in it: nothing applied, a reason in plain words
    let r = call(&obj(vec![("type", "removeBlends".into()), ("tag", "p".into()), ("opts", obj(vec![("minRadius", Json::Num(9.0))]))]));
    let res = r.get("result").unwrap();
    assert_eq!(res.get_bool("applied"), Some(false));
    assert!(res.get_str("reason").unwrap().contains("no fillets"));
}
