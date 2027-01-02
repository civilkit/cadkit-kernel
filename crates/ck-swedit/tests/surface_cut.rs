//! A cut with a surface: the file names the feature and the faces it left, not the surface or a sketch. A round wall or a
//! cone is read back as the extruded cut that leaves it; a free-form one is not, and says so.

use ck_json::Json;
use ck_recog::rebuild;
use ck_sldprt::meta::{SwDim, SwFeature};
use ck_swedit::{rebuild_history, Outcome, Status, Tagged};

/// A block 60 x 40, 30 high, and a cut from `profile` (a sketch on its foot) that runs out past its top: only the block and
/// the cut are listed, the cut without a dimension.
fn cut_block(profile: &str, draft: f64) -> Outcome {
    let d = if draft != 0.0 { format!(r#","draft":{draft}"#) } else { String::new() };
    let src = format!(
        r#"[{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":-30,"y":-20}},{{"id":"p2","x":30,"y":-20}},{{"id":"p3","x":30,"y":20}},{{"id":"p4","x":-30,"y":20}}],"entities":[{{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"line","p1":"p2","p2":"p3"}},{{"id":"e3","type":"line","p1":"p3","p2":"p4"}},{{"id":"e4","type":"line","p1":"p4","p2":"p1"}}],"constraints":[]}},
        {{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":30}},
        {{"type":"sketch","id":"F3","plane":{{"kind":"std","id":"top"}},{profile},"constraints":[]}},
        {{"type":"extrude","id":"F4","op":"cut","flip":true,"sketch":"F3","end":"blind","depth":40{d}}}]"#
    );
    let Json::Arr(fs) = ck_json::parse(&src).unwrap() else { panic!("array") };
    let (body, errs) = rebuild::rebuild(&fs).unwrap();
    assert!(errs.is_empty(), "{errs:?}");
    let body = body.unwrap();
    let mut tags = vec![vec![]; body.faces.len()];
    for f in body.face_ids() {
        tags[f.idx()] = vec![(body.face(f).name.feature[1..].parse::<i64>().unwrap(), 0)];
    }
    let f = |id: i64, name: &str, kind: &str, dims: Vec<SwDim>| SwFeature { id, name: name.into(), kind: kind.into(), dims };
    let height = vec![SwDim { name: "D1".into(), text: "30".into(), value: Some(30.0) }];
    let sw = [f(1, "Sketch1", "Sketch", vec![]), f(2, "Boss-Extrude1", "Boss-Extrude", height), f(4, "SurfaceCut1", "SurfaceCut", vec![])];
    rebuild_history(&Tagged { body: &body, tags, features: &sw, unit_mm: 1.0, start: None })
}

fn assert_read_as(o: &Outcome, how: &str) {
    let steps: Vec<String> = o.steps.iter().map(|s| format!("{} {:?} {}", s.name, s.status, s.note)).collect();
    assert!(o.fallback.is_none(), "{:?}\n{steps:#?}\n{}", o.fallback, ck_json::to_string(&Json::Arr(o.features.clone())));
    let v = o.verify.as_ref().unwrap();
    assert!(v.exact, "rel {} area {} bbox {}\n{steps:#?}", v.rel, v.area_rel, v.bbox_dev);
    let cut = o.steps.iter().find(|s| s.name == "SurfaceCut1").unwrap();
    assert!(cut.status == Status::Rebuilt && cut.note.contains(how), "{steps:#?}");
}

#[test]
fn a_cut_along_a_round_wall_is_read_as_an_extruded_cut() {
    // a corner of the block past a wall of radius 65 about the opposite one (some of each face beside it stays: from the
    // finished solid alone nothing else says how far the block went)
    let o = cut_block(
        r#""points":[{"id":"a","x":35,"y":-20},{"id":"b","x":60,"y":-20},{"id":"c","x":60,"y":60},{"id":"d","x":-30,"y":60},{"id":"e","x":-30,"y":45},{"id":"m","x":-30,"y":-20}],"entities":[{"id":"e1","type":"line","p1":"a","p2":"b"},{"id":"e2","type":"line","p1":"b","p2":"c"},{"id":"e3","type":"line","p1":"c","p2":"d"},{"id":"e4","type":"line","p1":"d","p2":"e"},{"id":"e5","type":"arc","c":"m","p1":"a","p2":"e"}]"#,
        0.0,
    );
    assert_read_as(&o, "a cut with a surface, as an extruded cut");
}

#[test]
fn a_cut_along_a_cone_is_read_as_a_drafted_cut() {
    let o = cut_block(r#""points":[{"id":"m","x":-35,"y":0}],"entities":[{"id":"e1","type":"circle","c":"m","r":16}]"#, 3.0);
    assert_read_as(&o, "draft 3.0000 deg");
}

#[test]
fn a_cut_along_a_free_form_wall_is_not_read() {
    let o = cut_block(
        r#""points":[{"id":"a","x":18,"y":-40},{"id":"b","x":60,"y":-40},{"id":"c","x":60,"y":40},{"id":"d","x":18,"y":40},{"id":"q1","x":24,"y":15},{"id":"q2","x":12,"y":-12}],"entities":[{"id":"e1","type":"line","p1":"a","p2":"b"},{"id":"e2","type":"line","p1":"b","p2":"c"},{"id":"e3","type":"line","p1":"c","p2":"d"},{"id":"e4","type":"spline","pts":["d","q1","q2","a"]}]"#,
        0.0,
    );
    let steps: Vec<String> = o.steps.iter().map(|s| format!("{} {:?} {}", s.name, s.status, s.note)).collect();
    let cut = o.steps.iter().find(|s| s.name == "SurfaceCut1").unwrap();
    assert!(cut.status != Status::Rebuilt && cut.note.contains("a cut with a free-form surface"), "{steps:#?}");
}
