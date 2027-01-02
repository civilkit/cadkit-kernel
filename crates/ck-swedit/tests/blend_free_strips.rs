//! A round along the foot of an oval boss on a slanted block: every strip lies between a round wall and a plane that is not
//! square to it, so all of them are free-form patches, and each runs into the next. Read from the file's own solid after
//! the feature such strips are edges, not the corner patches they look like beside round strips.

use ck_json::Json;
use ck_recog::rebuild;
use ck_sldprt::meta::{SwDim, SwFeature};
use ck_swedit::{rebuild_history, Status, Tagged};

/// A block 80 x 60 whose top rises from 10 to 18, an oval of four tangent arcs (radii 30 and 10) drawn up 35 through it, and
/// the foot of the oval rounded.
const SRC: &str = r#"[
{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"a","x":-40,"y":0},{"id":"b","x":40,"y":0},{"id":"c","x":40,"y":18},{"id":"d","x":-40,"y":10}],"entities":[{"type":"line","id":"e1","p1":"a","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"c"},{"type":"line","id":"e3","p1":"c","p2":"d"},{"type":"line","id":"e4","p1":"d","p2":"a"}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":60},
{"type":"sketch","id":"F3","plane":{"kind":"std","id":"top"},"points":[{"id":"a","x":18,"y":-22},{"id":"b","x":-18,"y":-22},{"id":"c","x":-18,"y":-38},{"id":"d","x":18,"y":-38},{"id":"m1","x":0,"y":-46},{"id":"m2","x":-12,"y":-30},{"id":"m3","x":0,"y":-14},{"id":"m4","x":12,"y":-30}],"entities":[{"type":"arc","id":"e1","c":"m1","p1":"a","p2":"b"},{"type":"arc","id":"e2","c":"m2","p1":"b","p2":"c"},{"type":"arc","id":"e3","c":"m3","p1":"c","p2":"d"},{"type":"arc","id":"e4","c":"m4","p1":"d","p2":"a"}],"constraints":[]},
{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"blind","depth":35},
{"type":"fillet","id":"F5","radius":1.5,"edges":[{"faces":["F4.S.e1","F2.S.e3"],"at":[0,14,16]},{"faces":["F4.S.e2","F2.S.e3"],"at":[-22,11.8,30]},{"faces":["F4.S.e3","F2.S.e3"],"at":[0,14,44]},{"faces":["F4.S.e4","F2.S.e3"],"at":[22,16.2,30]}]}
]"#;

#[test]
fn free_form_strips_end_to_end_are_read_as_the_edges_they_round() {
    let Json::Arr(fs) = ck_json::parse(SRC).unwrap() else { panic!("array") };
    let (body, errs) = rebuild::rebuild(&fs).unwrap();
    assert!(errs.is_empty(), "{errs:?}");
    let body = body.unwrap();
    let strips: Vec<_> = body.face_ids().filter(|&f| body.face(f).name.feature == "F5").collect();
    assert!(strips.len() >= 2 && strips.iter().all(|&f| matches!(body.face(f).surface, ck_geom::surface::Surface::BSpline(_))), "free-form strips only");
    let mut tags = vec![vec![]; body.faces.len()];
    for f in body.face_ids() {
        tags[f.idx()] = vec![(body.face(f).name.feature[1..].parse::<i64>().unwrap(), 0)];
    }
    let d = |v: f64| vec![SwDim { name: "D1".into(), text: v.to_string(), value: Some(v) }];
    let f = |id: i64, name: &str, kind: &str, dims: Vec<SwDim>| SwFeature { id, name: name.into(), kind: kind.into(), dims };
    let sw = [f(1, "Sketch1", "Sketch", vec![]), f(2, "Boss-Extrude1", "Boss-Extrude", d(60.0)), f(3, "Sketch3", "Sketch", vec![]), f(4, "Boss-Extrude2", "Extrusion", d(35.0)), f(5, "Fillet1", "Fillet", d(1.5))];
    let t = Tagged { body: &body, tags, features: &sw, unit_mm: 1.0, start: None };
    let was = ck_swedit::blend::from_state(true);
    let out = rebuild_history(&t);
    ck_swedit::blend::from_state(was);
    let steps: Vec<String> = out.steps.iter().map(|s| format!("{} {:?} {}", s.name, s.status, s.note)).collect();
    let round = out.steps.iter().find(|s| s.name == "Fillet1").unwrap();
    assert!(round.status == Status::Rebuilt, "{steps:#?}");
    // (the solid keeps some strips in two pieces: each edge is listed once all the same, which the kernel insists on. The foot
    // has five: the end the oval's outline starts at is cut there)
    assert!(strips.len() > 5 && round.note.contains("; 5 edge(s)"), "{} strips, {}", strips.len(), round.note);
    assert!(out.fallback.is_none() && out.verify.as_ref().is_some_and(|v| v.close), "{:?} {:?}\n{steps:#?}", out.fallback, out.verify.as_ref().map(|v| (v.rel, v.area_rel)));
}
