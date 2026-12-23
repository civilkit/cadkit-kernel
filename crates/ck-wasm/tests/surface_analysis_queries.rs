//! The analysis queries through the request handler on a document whose result is a surface body (a box with its top
//! deleted: the sheet `F3`): `curvatureMap` gains an entry with the sheet's id, `curvatureAt` and `continuity` find
//! the sheet's faces and mark their entries with `body`, free boundary edges are marked, and a filleted sheet's
//! G1 edge is judged.

use ck_json::Json;

fn call(msg: &str) -> (Json, Vec<u8>) {
    ck_wasm::engine::install();
    let body = format!(r#"{{"id":1,"msg":{msg}}}"#);
    let r = ck_server::handle(body.as_bytes());
    let (j, bin) = ck_server::reply::decode(&r).unwrap();
    (ck_json::parse(j).unwrap(), bin.to_vec())
}

fn result(msg: &str) -> Json {
    let (r, _) = call(msg);
    assert_eq!(r.get_bool("ok"), Some(true), "{}", ck_json::to_string(&r));
    r.get("result").unwrap().clone()
}

const BOX: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":40,"y":0},{"id":"p3","x":40,"y":20},{"id":"p4","x":0,"y":20}],"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#;

fn regen(tag: &str, extra: &str) {
    let r = result(&format!(r#"{{"type":"regen","tag":"{tag}","part":{{"format":"ck-part","version":1,"features":[{BOX}{extra}]}}}}"#));
    assert!(r.get_arr("errors").unwrap().is_empty(), "{:?}", r.get("errors"));
    assert!(!r.get_arr("surfaces").unwrap().is_empty(), "a surface body");
}

#[test]
fn open_box_sheet() {
    regen("sheet", r#",{"type":"deleteFace","id":"F3","faces":["F2.C1"],"mode":"delete"}"#);
    // curvatureMap: the solid entry (empty) and the sheet's, all five faces confirmed flat
    let (r, bin) = call(r#"{"type":"curvatureMap","tag":"sheet"}"#);
    let res = r.get("result").unwrap();
    let bodies = res.get_arr("bodies").unwrap();
    let sheet = bodies.iter().find(|b| b.get_str("id") == Some("F3")).expect("sheet entry");
    assert_eq!(sheet.get_arr("faces").unwrap().len(), 5);
    assert!(sheet.get("refused").is_none() && res.get_arr("failed").unwrap().is_empty());
    let k = sheet.get("mesh").unwrap().get("k").unwrap();
    let (ofs, len) = (k.get_f64("offset").unwrap() as usize, k.get_f64("len").unwrap() as usize);
    assert!(len > 0);
    for i in 0..len {
        assert_eq!(f32::from_le_bytes(bin[ofs + 4 * i..ofs + 4 * i + 4].try_into().unwrap()), 0.0);
    }
    // curvatureAt on the bottom of the sheet: flat, with the body; an unknown face stays notFound
    let r = result(r#"{"type":"curvatureAt","tag":"sheet","points":[{"face":"F2.C0","p":[20,10,-3]},{"face":"nope","p":[0,0,0]}]}"#);
    let a = r.as_arr().unwrap();
    assert_eq!(a[0].get_str("body"), Some("F3"), "{}", ck_json::to_string(&a[0]));
    assert_eq!((a[0].get_f64("k1"), a[0].get_f64("k2")), (Some(0.0), Some(0.0)));
    assert_eq!(ck_json::to_string(&a[1]), r#"{"error":"notFound"}"#);
    // continuity round a side: the top's edge is free now, the corners to the other sides are corners
    let r = result(r#"{"type":"continuity","tag":"sheet","refs":[{"kind":"face","id":"F2.S.e1"}]}"#);
    let edges = r.get_arr("edges").unwrap();
    assert_eq!(edges.len(), 4);
    assert!(edges.iter().all(|e| e.get_str("body") == Some("F3")));
    let free = edges.iter().filter(|e| e.get_bool("free") == Some(true)).count();
    let corners = edges.iter().filter(|e| e.get_str("kind") == Some("corner")).count();
    assert_eq!((free, corners), (1, 3), "{}", ck_json::to_string(&r));
}

#[test]
fn filleted_sheet_g1_edge() {
    regen(
        "fil",
        r#",{"type":"fillet","id":"F4","radius":2,"edges":[{"faces":["F2.S.e1","F2.C1"],"at":[20,0,10]}]},{"type":"deleteFace","id":"F5","faces":["F2.C0"],"mode":"delete"}"#,
    );
    let r = result(r#"{"type":"continuity","tag":"fil","whole":true,"required":"G1"}"#);
    let edges = r.get_arr("edges").unwrap();
    assert!(edges.len() >= 2, "{}", ck_json::to_string(&r));
    for e in edges {
        assert_eq!(e.get_str("body"), Some("F5"));
        assert_eq!((e.get_str("kind"), e.get_str("status")), (Some("judged"), Some("ok")), "{}", ck_json::to_string(e));
    }
    let r = result(r#"{"type":"continuity","tag":"fil","whole":true}"#);
    assert!(r.get_arr("edges").unwrap().iter().all(|e| e.get_str("status") == Some("fail")));
}

#[test]
fn an_unsupported_continuity_level_is_refused_by_name() {
    regen("lvl", r#",{"type":"deleteFace","id":"F3","faces":["F2.C1"],"mode":"delete"}"#);
    for (required, named) in [(r#""G4""#, "required \\\"G4\\\""), (r#""C2""#, "required \\\"C2\\\""), ("5", "required 5")] {
        let (r, _) = call(&format!(r#"{{"type":"continuity","tag":"lvl","whole":true,"required":{required}}}"#));
        let txt = ck_json::to_string(&r);
        assert_eq!(r.get_bool("ok"), Some(false), "{txt}");
        assert!(txt.contains(named) && txt.contains("use G0, G1, G2 or G3"), "{txt}");
    }
    // either case and no level at all are judged as before
    for (tail, level) in [(r#","required":"g3""#, "G3"), (r#","required":null"#, "G2"), ("", "G2")] {
        let r = result(&format!(r#"{{"type":"continuity","tag":"lvl","whole":true{tail}}}"#));
        assert_eq!(r.get_str("required"), Some(level));
    }
}
