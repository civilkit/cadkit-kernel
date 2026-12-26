//! A run of fillets (docs/blend-notes.md, "Fillets added one after another") and the regen cache: the state after a
//! fillet depends on whether a plain fillet follows it, so every edit of the history with the cache warm must reply as a
//! cold regen of the same document in a fresh kernel instance (a thread here) does: adding the fillets of a corner one at
//! a time, suppressing, deleting or replacing the fillet after the corner, `rollback` and `upTo` to the corner, a sketch
//! between the fillets.
//! Block: x 0..40, y 0..10, z -20..0; `a`, `b` the top edges at the corner x = 0, z = 0, `v` the vertical edge under it,
//! `w` the far vertical edge.

use ck_json::Json;

fn raw(msg: &str) -> Vec<u8> {
    ck_wasm::engine::install();
    ck_server::handle(format!(r#"{{"id":1,"msg":{msg}}}"#).as_bytes())
}

fn parse(r: &[u8]) -> Json {
    let jl = u32::from_le_bytes([r[0], r[1], r[2], r[3]]) as usize;
    ck_json::parse(std::str::from_utf8(&r[4..4 + jl]).unwrap()).unwrap()
}

const BOX: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":40,"y":0},{"id":"p3","x":40,"y":20},{"id":"p4","x":0,"y":20}],
"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#;

const SKETCH: &str = r#"{"type":"sketch","id":"K","plane":{"kind":"std","id":"front"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":5,"y":0}],"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"}],"constraints":[]}"#;

fn pick(c: char) -> &'static str {
    match c {
        'a' => r#""faces":["F2.C1","F2.S.e1"],"at":[20,10,0]"#,
        'b' => r#""faces":["F2.C1","F2.S.e4"],"at":[0,10,-10]"#,
        'v' => r#""faces":["F2.S.e1","F2.S.e4"],"at":[0,5,0]"#,
        'w' => r#""faces":["F2.S.e1","F2.S.e2"],"at":[40,5,0]"#,
        _ => unreachable!(),
    }
}

/// A fillet `id` of radius 3 on these edges (`extra`: more fields).
fn fillet(id: &str, edges: &str, extra: &str) -> String {
    let e: Vec<String> = edges.chars().map(|c| format!("{{{}}}", pick(c))).collect();
    format!(r#"{{"type":"fillet","id":"{id}","radius":3,"edges":[{}]{extra}}}"#, e.join(","))
}

fn doc(feats: &[String], extra: &str) -> String {
    let mut s = String::from(BOX);
    for f in feats {
        s.push(',');
        s.push_str(f);
    }
    format!(r#"{{"format":"ck-part","version":1,{extra}"features":[{s}]}}"#)
}

fn regen(part: &str, opts: &str) -> Vec<u8> {
    raw(&format!(r#"{{"type":"regen","tag":"main","part":{part},"opts":{opts}}}"#))
}

fn cold(part: &str, opts: &str) -> Vec<u8> {
    let (p, o) = (part.to_string(), opts.to_string());
    std::thread::spawn(move || regen(&p, &o)).join().unwrap()
}

/// The volume and warning codes of a reply (for the failure message).
fn sum(r: &[u8]) -> String {
    let j = parse(r);
    let res = j.get("result");
    let codes = |k: &str| -> Vec<String> {
        res.and_then(|r| r.get(k)).and_then(|w| w.as_arr()).map(|a| a.iter().filter_map(|w| w.get("code").and_then(|c| c.as_str()).map(str::to_string)).collect()).unwrap_or_default()
    };
    let vol = res.and_then(|r| r.get("mass")).and_then(|m| m.get("volume")).and_then(|v| v.as_f64());
    format!("volume {vol:?}, errors {:?}, warnings {:?}", codes("errors"), codes("warnings"))
}

/// Regenerate `steps` in order on one warm kernel; each reply must be the cold reply of its document.
fn warm_matches_cold(steps: &[(String, &str)]) {
    let steps: Vec<(String, String)> = steps.iter().map(|(p, o)| (p.clone(), o.to_string())).collect();
    std::thread::spawn(move || {
        for (i, (p, o)) in steps.iter().enumerate() {
            let w = regen(p, o);
            let c = cold(p, o);
            assert!(w == c, "step {i} ({o}): warm {} against cold {}", sum(&w), sum(&c));
        }
    })
    .join()
    .unwrap();
}

/// The fillets of a corner added one at a time, as a user adds them, then edited back.
#[test]
fn adding_the_fillets_of_a_corner_one_at_a_time() {
    let a = fillet("F3", "a", "");
    let b = fillet("F4", "b", "");
    let v = fillet("F5", "v", "");
    let w = fillet("F6", "w", "");
    warm_matches_cold(&[
        (doc(&[a.clone()], ""), "{}"),
        (doc(&[a.clone(), b.clone()], ""), "{}"),
        (doc(&[a.clone(), b.clone(), v.clone()], ""), "{}"),
        (doc(&[a.clone(), b.clone(), v.clone(), w.clone()], ""), "{}"),
        (doc(&[a.clone(), b.clone(), v.clone()], ""), "{}"),
        (doc(&[a.clone(), b.clone()], ""), "{}"),
        (doc(&[a.clone(), b.clone(), v.clone()], ""), "{}"),
    ]);
}

/// The fillet after the corner suppressed, deleted, replaced by a shell; `rollback` and `upTo` to the corner.
#[test]
fn the_fillet_after_the_corner_suppressed_deleted_replaced_or_rolled_back() {
    let a = fillet("F3", "a", "");
    let bv = fillet("F4", "bv", "");
    let w = fillet("F5", "w", "");
    let ws = fillet("F5", "w", r#","suppressed":true"#);
    let shell = r#"{"type":"shell","id":"F5","faces":["F2.C0"],"thickness":1}"#.to_string();
    let full = doc(&[a.clone(), bv.clone(), w.clone()], "");
    for (p, o) in [
        (doc(&[a.clone(), bv.clone(), ws.clone()], ""), "{}"),
        (doc(&[a.clone(), bv.clone()], ""), "{}"),
        (doc(&[a.clone(), bv.clone(), w.clone()], r#""rollback":4,"#), "{}"),
        (full.clone(), r#"{"upTo":4}"#),
        (doc(&[a.clone(), bv.clone(), shell.clone()], ""), "{}"),
    ] {
        warm_matches_cold(&[(full.clone(), "{}"), (p.clone(), o), (full.clone(), "{}")]);
    }
}

/// A sketch between the fillets is passed over: the run goes on through it, with the cache warm as cold.
#[test]
fn a_sketch_between_the_fillets() {
    let a = fillet("F3", "a", "");
    let b = fillet("F4", "b", "");
    let v = fillet("F5", "v", "");
    warm_matches_cold(&[
        (doc(&[a.clone(), b.clone(), SKETCH.to_string()], ""), "{}"),
        (doc(&[a.clone(), b.clone(), SKETCH.to_string(), v.clone()], ""), "{}"),
        (doc(&[a.clone(), b.clone(), SKETCH.to_string()], ""), "{}"),
    ]);
}
