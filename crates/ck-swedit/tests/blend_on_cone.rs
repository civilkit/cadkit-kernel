//! The edge a round is read back as is given by its two faces and a point on it. Beside a cone that point comes from the
//! round's own section, on the other side of the ball for the edge of a boss than for its foot.
use ck_json::Json;
use ck_recog::rebuild;
use ck_sldprt::meta::{SwDim, SwFeature};
use ck_swedit::{rebuild_history, Status, Tagged};

/// A plate 80 x 80 x 6, a drafted post of radius 20 and 15 high on it, the top edge of the post rounded with 2 and its foot with 3.
const SRC: &str = r#"[
{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"a","x":-40,"y":-40},{"id":"b","x":40,"y":-40},{"id":"c","x":40,"y":40},{"id":"d","x":-40,"y":40}],"entities":[{"type":"line","id":"e1","p1":"a","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"c"},{"type":"line","id":"e3","p1":"c","p2":"d"},{"type":"line","id":"e4","p1":"d","p2":"a"}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":6},
{"type":"sketch","id":"F3","plane":{"kind":"face","id":"F2.C1"},"points":[{"id":"m","x":4,"y":3}],"entities":[{"type":"circle","id":"e1","c":"m","r":20}],"constraints":[]},
{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"blind","depth":15,"draft":5},
{"type":"fillet","id":"F5","radius":2,"edges":[{"faces":["F4.S.e1","F4.C1"]}]},
{"type":"fillet","id":"F6","radius":3,"edges":[{"faces":["F4.S.e1","F2.C1"]}]}
]"#;

#[test]
fn the_point_of_a_round_beside_a_cone_is_on_its_edge() {
    let Json::Arr(fs) = ck_json::parse(SRC).unwrap() else { panic!("array") };
    let (body, errs) = rebuild::rebuild(&fs).unwrap();
    assert!(errs.is_empty(), "{errs:?}");
    let body = body.unwrap();
    let mut tags = vec![vec![]; body.faces.len()];
    for f in body.face_ids() {
        tags[f.idx()] = vec![(body.face(f).name.feature[1..].parse::<i64>().unwrap(), 0)];
    }
    let f = |id: i64, name: &str, kind: &str, d: Option<f64>| SwFeature { id, name: name.into(), kind: kind.into(), dims: d.map(|v| SwDim { name: "D1".into(), text: v.to_string(), value: Some(v) }).into_iter().collect() };
    let sw = [f(1, "Sketch1", "Sketch", None), f(2, "Boss-Extrude1", "Boss-Extrude", Some(6.0)), f(3, "Sketch3", "Sketch", None), f(4, "Boss-Extrude2", "Extrusion", Some(15.0)), f(5, "Fillet1", "Fillet", Some(2.0)), f(6, "Fillet2", "Fillet", Some(3.0))];
    let out = rebuild_history(&Tagged { body: &body, tags, features: &sw, unit_mm: 1.0, start: None });
    let steps: Vec<String> = out.steps.iter().map(|s| format!("{} {:?} {}", s.name, s.status, s.note)).collect();
    assert!(out.fallback.is_none() && out.steps.iter().all(|s| s.status == Status::Rebuilt), "{:?}\n{steps:#?}", out.fallback);
    let mut seen = 0;
    for (i, step) in out.features.iter().enumerate().filter(|x| x.1.get_str("type") == Some("fillet")) {
        let before = rebuild::rebuild(&out.features[..i]).unwrap().0.unwrap();
        let Some(Json::Arr(edges)) = step.get("edges") else { panic!("edges") };
        for e in edges {
            let Some(Json::Arr(at)) = e.get("at") else { panic!("a point") };
            let v: Vec<f64> = at.iter().map(|x| x.as_f64().unwrap()).collect();
            let p = ck_geom::Vec3::new(v[0], v[1], v[2]);
            let off = before.edge_ids().map(|e| before.edge(e).curve.eval(before.edge(e).curve.closest_param(p)).dist(p)).fold(f64::INFINITY, f64::min);
            assert!(off < 1e-5, "{}: the point {p:?} is {off} from the nearest edge", ck_json::to_string(step));
            seen += 1;
        }
    }
    assert_eq!(seen, 2);
}
