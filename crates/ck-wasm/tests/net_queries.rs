//! `surfaceNet`, `freeformNet` and `netCurvature` through the request handler: a box face's net, a face of a surface body (a box with
//! its top deleted), refusals carrying the registry's cause and action, and the stateless net curvature.

use ck_json::Json;

fn result(msg: &str) -> Json {
    ck_wasm::engine::install();
    let body = format!(r#"{{"id":1,"msg":{msg}}}"#);
    let r = ck_server::handle(body.as_bytes());
    let (j, _) = ck_server::reply::decode(&r).unwrap();
    let r = ck_json::parse(j).unwrap();
    assert_eq!(r.get_bool("ok"), Some(true), "{}", ck_json::to_string(&r));
    r.get("result").unwrap().clone()
}

const BOX: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":40,"y":0},{"id":"p3","x":40,"y":20},{"id":"p4","x":0,"y":20}],"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#;

fn regen(tag: &str, extra: &str) {
    let r = result(&format!(r#"{{"type":"regen","tag":"{tag}","part":{{"format":"ck-part","version":1,"features":[{BOX}{extra}]}}}}"#));
    assert!(r.get_arr("errors").unwrap().is_empty(), "{:?}", r.get("errors"));
}

#[test]
fn surface_net_of_a_box_face_and_a_sheet_face() {
    regen("netbox", "");
    let r = result(r#"{"type":"surfaceNet","tag":"netbox","face":"F2.C1"}"#);
    assert!(r.get("error").is_none(), "{}", ck_json::to_string(&r));
    assert_eq!(r.get_str("kind"), Some("plane"));
    assert_eq!(r.get("degree").and_then(Json::as_f64_vec), Some(vec![1.0, 1.0]));
    assert_eq!(r.get_arr("points").unwrap().len(), 4);
    assert_eq!(r.get("weights"), Some(&Json::Null));
    assert!(r.get("body").is_none());
    // the net's corners are the corners of the 40 x 20 top: all at half its diagonal from their centre
    let p: Vec<[f64; 3]> = r.get_arr("points").unwrap().iter().map(|p| p.as_vec3().unwrap()).collect();
    let c = [0, 1, 2].map(|k| p.iter().map(|q| q[k]).sum::<f64>() / 4.0);
    let half = (40.0f64 * 40.0 + 20.0 * 20.0).sqrt() / 2.0;
    for q in &p {
        let d = ((q[0] - c[0]).powi(2) + (q[1] - c[1]).powi(2) + (q[2] - c[2]).powi(2)).sqrt();
        assert!((d - half).abs() < 1e-9, "{q:?}");
    }
    // an unknown face: notFound, with the developer detail and a hint
    let r = result(r#"{"type":"surfaceNet","tag":"netbox","face":"nope"}"#);
    assert_eq!(r.get_str("error"), Some("notFound"));
    assert!(r.get_str("hint").is_some());
    // a face of a surface body carries the body's id
    regen("netsheet", r#",{"type":"deleteFace","id":"F3","faces":["F2.C1"],"mode":"delete"}"#);
    let r = result(r#"{"type":"surfaceNet","tag":"netsheet","face":"F2.C0"}"#);
    assert!(r.get("error").is_none(), "{}", ck_json::to_string(&r));
    assert_eq!(r.get_str("body"), Some("F3"));
    // a tag that was never regenerated: the envelope's noState, as the other body queries
    let r = ck_server::handle(br#"{"id":1,"msg":{"type":"surfaceNet","tag":"netnothing","face":"F2.C0"}}"#);
    let (j, _) = ck_server::reply::decode(&r).unwrap();
    let j = ck_json::parse(j).unwrap();
    assert_eq!(j.get_bool("ok"), Some(false), "{}", ck_json::to_string(&j));
}

#[test]
fn net_curvature_is_stateless_and_refusals_carry_the_registry_text() {
    let r = result(r#"{"type":"netCurvature","degree":[1,1],"knots":[[0,0,1,1],[0,0,1,1]],"points":[[0,0,0],[0,5,0],[5,0,0],[5,5,0]],"grid":[3,3]}"#);
    assert!(r.get("error").is_none(), "{}", ck_json::to_string(&r));
    assert_eq!(r.get_f64("confirmed"), Some(9.0));
    assert!(r.get_arr("k1").unwrap().iter().all(|k| k.as_f64() == Some(0.0)));
    assert_eq!(r.get_arr("normals").unwrap()[4].as_vec3(), Some([0.0, 0.0, 1.0]));
    let r = result(r#"{"type":"netCurvature","degree":[1,1],"knots":[[0,1,0,1],[0,0,1,1]],"points":[[0,0,0],[0,5,0],[5,0,0],[5,5,0]]}"#);
    assert_eq!(r.get_str("error"), Some("netKnotsInvalid"));
    assert!(r.get_str("cause").is_some() && r.get_str("action").is_some() && r.get_str("severity") == Some("error"), "{}", ck_json::to_string(&r));
}

#[test]
fn freeform_net_is_the_net_the_feature_builds_and_refusals_carry_the_registry_text() {
    regen("ffbox", "");
    let q = result(r#"{"type":"freeformNet","tag":"ffbox","face":"F2.C1","degreeU":2,"degreeV":3,"spansU":4,"spansV":1}"#);
    assert!(q.get("error").is_none(), "{}", ck_json::to_string(&q));
    assert_eq!(q.get("size").and_then(Json::as_f64_vec), Some(vec![6.0, 4.0]));
    // the feature with the same settings, through the same handler: its marker's net is the query's points, as text
    let r = result(&format!(
        r#"{{"type":"regen","tag":"ffdone","part":{{"format":"ck-part","version":1,"features":[{BOX},{{"type":"freeform","id":"F3","faces":["F2.C1"],"degreeU":2,"degreeV":3,"spansU":4,"spansV":1,"edits":[]}}]}}}}"#
    ));
    assert!(r.get_arr("errors").unwrap().is_empty(), "{:?}", r.get("errors"));
    let mk = r.get_arr("markers").unwrap().iter().find(|m| m.as_arr().and_then(|a| a.first()).and_then(Json::as_str) == Some("F3")).expect("marker").clone();
    let mf = mk.as_arr().unwrap()[1].get_arr("faces").unwrap()[0].clone();
    assert_eq!(ck_json::to_string(q.get("points").unwrap()), ck_json::to_string(mf.get("net").unwrap()));
    // the query left the first document as it was: asked again, the same reply
    let again = result(r#"{"type":"freeformNet","tag":"ffbox","face":"F2.C1","degreeU":2,"degreeV":3,"spansU":4,"spansV":1}"#);
    assert_eq!(ck_json::to_string(&q), ck_json::to_string(&again));
    // refusals carry the registry's own row for the case
    let r = result(r#"{"type":"freeformNet","tag":"ffbox","face":"F2.C1","spansU":51}"#);
    assert_eq!(r.get_str("error"), Some("rebuildTooFine"));
    assert_eq!(r.get_str("cause"), Some("More than 50 spans were asked for in one direction."), "{}", ck_json::to_string(&r));
    assert_eq!(r.get_str("severity"), Some("error"));
    let r = result(r#"{"type":"freeformNet","tag":"ffbox","face":"F2.C1","degreeV":30}"#);
    assert_eq!(r.get_str("cause"), Some("The degree asked for is above 25, the most a rebuilt face can have."), "{}", ck_json::to_string(&r));
    let r = result(r#"{"type":"freeformNet","tag":"ffbox","face":"F2.C1","degreeU":0}"#);
    assert_eq!(r.get_str("error"), Some("invalidValue"));
    assert_eq!(r.get_str("cause"), Some("The degree and spans of a control net must be whole numbers of at least 1."), "{}", ck_json::to_string(&r));
    let r = result(r#"{"type":"freeformNet","tag":"ffbox","face":"nope"}"#);
    assert_eq!(r.get_str("error"), Some("notFound"));
    let r = ck_server::handle(br#"{"id":1,"msg":{"type":"freeformNet","tag":"ffnothing","face":"F2.C0"}}"#);
    let (j, _) = ck_server::reply::decode(&r).unwrap();
    assert_eq!(ck_json::parse(j).unwrap().get_bool("ok"), Some(false));
}
