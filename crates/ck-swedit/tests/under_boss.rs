//! A convex round whose contact line runs under a boss standing on its support: SolidWorks carries the boss's walls on
//! down to the round (the material under the boss's footprint stays). The file's body is made here as our round plus
//! the boss's sketch extruded back into the round, with the faces of that extrusion tagged as the boss's (as the file
//! tags them); the history read back must rebuild it exactly.

use ck_json::Json;
use ck_recog::rebuild;
use ck_sldprt::meta::{SwDim, SwFeature};
use ck_swedit::{rebuild_history, Tagged};

const SRC: &str = r#"[
{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":15,"y":-15},{"id":"p2","x":-15,"y":-15},{"id":"p3","x":-15,"y":15},{"id":"p4","x":15,"y":15}],"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20},
{"type":"plane","id":"F3","mode":"offset","base":{"kind":"std","id":"front"},"offset":15},
{"type":"sketch","id":"F4","plane":{"kind":"feature","id":"F3"},"points":[{"id":"p1","x":6,"y":6},{"id":"p2","x":6,"y":19},{"id":"p3","x":-6,"y":19},{"id":"p4","x":-6,"y":6}],"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
{"type":"extrude","id":"F5","op":"add","sketch":"F4","end":"blind","depth":8},
{"type":"fillet","id":"F6","radius":6,"edges":[{"faces":["F2.C1","F2.S.e1"],"at":[0,20,15]}]},
{"type":"extrude","id":"F7","op":"add","sketch":"F4","end":"blind","depth":6,"flip":true}
]"#;

#[test]
fn boss_walls_run_down_to_the_round() {
    let fs: Vec<Json> = match ck_json::parse(SRC).unwrap() {
        Json::Arr(a) => a,
        _ => unreachable!(),
    };
    let (body, errs) = rebuild::rebuild(&fs).unwrap();
    assert!(errs.is_empty(), "{errs:?}");
    let body = body.unwrap();
    let (plain, _) = rebuild::rebuild(&fs[..6]).unwrap();
    let v_plain = ck_topo::mass::mass_props(&plain.unwrap()).volume;
    let v_file = ck_topo::mass::mass_props(&body).volume;
    assert!(v_file > v_plain + 1.0, "the patch adds material under the boss: {v_plain} {v_file}");
    // (the walls the patch made carry the boss's tag)
    let mut tags = vec![vec![]; body.faces.len()];
    for fid in body.face_ids() {
        if let Ok(t) = body.face(fid).name.feature[1..].parse::<i64>() {
            tags[fid.idx()] = vec![(if t == 7 { 5 } else { t }, 0)];
        }
    }
    let d = |n: &str, v: f64| SwDim { name: n.into(), text: v.to_string(), value: Some(v) };
    let sw = vec![
        SwFeature { id: 1, name: "Sketch1".into(), kind: "Sketch".into(), dims: vec![] },
        SwFeature { id: 2, name: "Boss-Extrude2".into(), kind: "Boss-Extrude".into(), dims: vec![d("D1", 20.0)] },
        SwFeature { id: 3, name: "Plane3".into(), kind: "Plane".into(), dims: vec![] },
        SwFeature { id: 4, name: "Sketch4".into(), kind: "Sketch".into(), dims: vec![] },
        SwFeature { id: 5, name: "Boss-Extrude5".into(), kind: "Boss-Extrude".into(), dims: vec![d("D1", 8.0)] },
        SwFeature { id: 6, name: "Fillet6".into(), kind: "Fillet".into(), dims: vec![d("D1", 6.0)] },
    ];
    let out = rebuild_history(&Tagged { body: &body, tags, features: &sw, unit_mm: 1.0, start: None });
    let steps: Vec<String> = out.steps.iter().map(|s| format!("{} {:?} {}", s.name, s.status, s.note)).collect();
    assert!(out.fallback.is_none(), "{:?}\n{steps:#?}", out.fallback);
    assert!(out.verify.as_ref().is_some_and(|v| v.exact), "{:?}\n{steps:#?}", out.verify.as_ref().map(|v| v.rel));
    // (read from the final body alone, the boss can also be read after the round, deeper, which is the same solid;
    // read in the file's order, from its saved states, the round's step carries the boss's walls down)
    let fillet = out.steps.iter().find(|s| s.name == "Fillet6").unwrap();
    let boss = out.steps.iter().find(|s| s.name == "Boss-Extrude5").unwrap();
    assert!(fillet.note.contains("carried on down to the round") || boss.note.contains("after Fillet6"), "{steps:#?}");
}
