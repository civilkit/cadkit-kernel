//! A lever whose bore is cut again, flush: a tube (radius 12, bore 8, height 20) with an arm united into the bore, then
//! the bore cut again with the same radius about the same axis. The second cut's side lies exactly on what is left of
//! the first bore's wall. The result is the tube with the part of the arm outside the bore joined to it:
//! V = pi (12^2 - 8^2) 20 + 10 (400 - 5 sqrt(119) - 144 asin(5/12)). A uv polygon of a cylinder face that started one
//! period off (a seam sample whose angle rounded to 2 pi instead of 0) once lost both bores (V = 10543).
use ck_json::Json;

fn call(msg: &str) -> Json {
    ck_wasm::engine::install();
    let body = format!(r#"{{"id":1,"msg":{msg}}}"#);
    let r = ck_server::handle(body.as_bytes());
    let jl = u32::from_le_bytes([r[0], r[1], r[2], r[3]]) as usize;
    ck_json::parse(std::str::from_utf8(&r[4..4 + jl]).unwrap()).unwrap()
}

fn result(r: Json) -> Json {
    assert_eq!(r.get("ok"), Some(&Json::Bool(true)), "{}", ck_json::to_string(&r));
    r.get("result").unwrap().clone()
}

const DOC: &str = r#"{
 "format": "ck-part", "version": 1, "name": "lever-bored-again-flush",
 "features": [
  {"type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "c0", "x": 0, "y": 0}], "entities": [{"type": "circle", "id": "e1", "c": "c0", "r": 12}, {"type": "circle", "id": "e2", "c": "c0", "r": 8}], "constraints": []},
  {"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 20},
  {"type": "plane", "id": "F3", "mode": "frame", "origin": [0, 0, 5], "xDir": [1, 0, 0], "yDir": [0, 1, 0]},
  {"type": "sketch", "id": "F4", "plane": {"kind": "feature", "id": "F3"}, "points": [{"id": "p0", "x": 0, "y": -5}, {"id": "p1", "x": 40, "y": -5}, {"id": "p2", "x": 40, "y": 5}, {"id": "p3", "x": 0, "y": 5}], "entities": [{"type": "line", "id": "e1", "p1": "p0", "p2": "p1"}, {"type": "line", "id": "e2", "p1": "p1", "p2": "p2"}, {"type": "line", "id": "e3", "p1": "p2", "p2": "p3"}, {"type": "line", "id": "e4", "p1": "p3", "p2": "p0"}], "constraints": []},
  {"type": "extrude", "id": "F5", "op": "add", "sketch": "F4", "end": "blind", "depth": 10},
  {"type": "plane", "id": "F6", "mode": "frame", "origin": [0, 0, -1], "xDir": [1, 0, 0], "yDir": [0, 1, 0]},
  {"type": "sketch", "id": "F7", "plane": {"kind": "feature", "id": "F6"}, "points": [{"id": "c0", "x": 0, "y": 0}], "entities": [{"type": "circle", "id": "e1", "c": "c0", "r": 8}], "constraints": []},
  {"type": "extrude", "id": "F8", "op": "cut", "sketch": "F7", "end": "blind", "depth": 22, "flip": true}
 ]
}"#;

#[test]
fn flush_rebore_keeps_the_bore() {
    let regen = result(call(&format!(r#"{{"type":"regen","tag":"lever","part":{DOC}}}"#)));
    assert!(regen.get_arr("errors").is_none_or(|e| e.is_empty()), "{}", ck_json::to_string(&regen));
    let mass = result(call(r#"{"type":"massProps","tag":"lever"}"#));
    let v = mass.get_f64("volume").expect("volume");
    let a = mass.get_f64("area").expect("area");
    let want = std::f64::consts::PI * (144.0 - 64.0) * 20.0 + 10.0 * (400.0 - 5.0 * 119f64.sqrt() - 144.0 * (5.0f64 / 12.0).asin());
    assert!((want - 7862.236018933363).abs() < 1e-9);
    // the area adds the bore wall 2 pi 8 20 that the wrong result lost
    let want_a = 4161.746156278339;
    assert!((v - want).abs() <= 1e-6 * want && (a - want_a).abs() <= 1e-6 * want_a, "volume {v} (want {want}), area {a} (want {want_a})");
    let check = result(call(r#"{"type":"validate","tag":"lever"}"#));
    assert_eq!(check.get("ok"), Some(&Json::Bool(true)), "{}", ck_json::to_string(&check));
}
