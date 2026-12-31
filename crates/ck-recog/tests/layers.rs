//! Bodies read off their sections (`layers.rs`, `turned.rs`): made with a feature program, looked at as history-free
//! solids, and rebuilt from what is read. Every reading here must rebuild the body exactly with no face left over.
use ck_json::Json;
use ck_recog::{rebuild, request};

const FRONT: &str = r#"{"kind":"std","id":"front"}"#;

fn body(src: &str) -> ck_topo::body::Body {
    let Json::Arr(f) = ck_json::parse(src).unwrap() else { panic!("array expected") };
    let (b, errs) = rebuild::rebuild(&f).unwrap();
    assert!(errs.is_empty(), "the test's own body: {errs:?}");
    b.expect("body")
}

fn poly(id: &str, plane: &str, loops: &[&[(f64, f64)]]) -> String {
    let (mut ps, mut es) = (vec![], vec![]);
    for (l, pts) in loops.iter().enumerate() {
        for (i, p) in pts.iter().enumerate() {
            ps.push(format!(r#"{{"id":"p{l}_{i}","x":{},"y":{}}}"#, p.0, p.1));
            es.push(format!(r#"{{"id":"e{l}_{i}","type":"line","p1":"p{l}_{i}","p2":"p{l}_{}"}}"#, (i + 1) % pts.len()));
        }
    }
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{}],"entities":[{}],"constraints":[]}}"#, ps.join(","), es.join(","))
}

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> [(f64, f64); 4] {
    [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
}

fn circle(id: &str, plane: &str, x: f64, y: f64, r: f64) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{{"id":"c","x":{x},"y":{y}}}],"entities":[{{"id":"e1","type":"circle","c":"c","r":{r}}}],"constraints":[]}}"#)
}

/// Every bore wall of `b` in two faces, as files often keep them.
fn halves(b: &mut ck_topo::body::Body) {
    use ck_geom::{curve::Curve, surface::Surface};
    let walls: Vec<_> = b.face_ids().filter(|&f| matches!(b.face(f).surface, Surface::Cylinder { .. })).collect();
    for f in walls {
        let rings: Vec<_> = b.face_edges(f).into_iter().filter(|&e| matches!(b.edge(e).curve, Curve::Circle { .. })).collect();
        assert_eq!(rings.len(), 2);
        // (the point across from the seam on each ring)
        let mut vs = vec![];
        for e in rings {
            let t = (b.edge(e).t0 + b.edge(e).t1) / 2.0;
            vs.push(ck_topo::edit::split_edge(b, e, t).0);
        }
        let (p, q) = (b.vertex(vs[0]).p, b.vertex(vs[1]).p);
        let name = b.face(f).name.clone();
        ck_topo::edit::split_face(b, f, vs[0], vs[1], Curve::Line { o: p, d: (q - p).normalize() }, 0.0, (q - p).len(), None, name).unwrap();
    }
}

fn extrude(id: &str, op: &str, sketch: &str, depth: f64) -> String {
    format!(r#"{{"type":"extrude","id":"{id}","op":"{op}","sketch":"{sketch}","end":"blind","depth":{depth}}}"#)
}

fn offset(id: &str, base: &str, d: f64) -> String {
    format!(r#"{{"type":"plane","id":"{id}","mode":"offset","base":{{"kind":"std","id":"{base}"}},"offset":{d}}}"#)
}

fn on(id: &str) -> String {
    format!(r#"{{"kind":"feature","id":"{id}"}}"#)
}

/// The types of the features read (without the planes), after checking that they rebuild the body.
fn read(b: &ck_topo::body::Body) -> (Vec<String>, Vec<Json>, &'static str) {
    let f = request::search(b);
    let doc = ck_json::to_string(&Json::Arr(f.rec.features.clone()));
    assert!(f.exact(), "{} rel {:?} errors {:?} left {} note {:?}\n{doc}", f.rec.strategy, f.verify.as_ref().map(|v| (v.rel, v.area_rel)), f.errors, f.rec.unexplained.len(), f.rec.note);
    let ty = f.rec.features.iter().filter_map(|x| x.get_str("type")).filter(|t| *t != "plane").map(String::from).collect();
    (ty, f.rec.features, f.rec.strategy)
}

fn count(v: &[String], t: &str) -> usize {
    v.iter().filter(|x| *x == t).count()
}

/// A plate with a window, a notch let into its side half way up (its side wall meets more than two walls) and two
/// pockets of one depth: the window is a loop of the plate's sketch, the pockets are one cut.
#[test]
fn plate_with_window_side_notch_and_pockets() {
    let src = [
        poly("F1", FRONT, &[&rect(-40.0, -25.0, 40.0, 25.0), &rect(-5.0, -5.0, 5.0, 8.0)]),
        extrude("F2", "add", "F1", 12.0),
        offset("F3", "front", 9.0),
        poly("F4", &on("F3"), &[&rect(-10.0, 18.0, 6.0, 30.0)]),
        extrude("F5", "cut", "F4", 5.0),
        offset("F6", "front", 12.0),
        poly("F7", &on("F6"), &[&rect(-30.0, -15.0, -20.0, 0.0), &rect(20.0, -15.0, 32.0, 4.0)]),
        extrude("F8", "cut", "F7", 3.0),
    ];
    let (ty, fs, strategy) = read(&body(&format!("[{}]", src.join(","))));
    assert_eq!(strategy, "layers");
    // (the notch is a cut of its own: the outline is drawn once)
    assert_eq!(ty, ["sketch", "extrude", "sketch", "extrude", "sketch", "extrude"]);
    let lines: Vec<usize> = fs.iter().filter_map(|f| f.get_arr("entities")).map(|e| e.len()).collect();
    assert!(lines.contains(&8), "two loops in a sketch: {lines:?}");
}

/// A bore kept as two half cylinders is one hole, and two bores of one size are one feature.
#[test]
fn split_bores_are_one_hole_feature() {
    let src = [poly("F1", FRONT, &[&rect(-30.0, -10.0, 30.0, 10.0)]), extrude("F2", "add", "F1", 8.0), circle("F3", FRONT, -15.0, 2.0, 3.0), format!("{},\"flip\":true}}", extrude("F4", "cut", "F3", 8.0).trim_end_matches('}')), circle("F5", FRONT, 15.0, -1.0, 3.0), format!("{},\"flip\":true}}", extrude("F6", "cut", "F5", 8.0).trim_end_matches('}'))];
    let mut b = body(&format!("[{}]", src.join(",")));
    halves(&mut b);
    assert_eq!(b.num_faces(), 6 + 4, "the bores are kept in halves");
    let (ty, fs, _) = read(&b);
    assert_eq!(ty, ["sketch", "extrude", "sketch", "hole"]);
    let h = fs.last().unwrap();
    assert_eq!((h.get_f64("diameter"), h.get_str("end")), (Some(6.0), Some("through")));
}

/// A plate that lies along no principal axis: its sketches are on frame planes.
#[test]
fn tilted_plate() {
    let plane = r#"{"type":"plane","id":"F1","mode":"frame","origin":[12,-7,30],"xDir":[0.8,0.6,0],"yDir":[-0.36,0.48,0.8]}"#;
    let src = [plane.to_string(), poly("F2", &on("F1"), &[&rect(-20.0, -12.0, 25.0, 14.0)]), extrude("F3", "add", "F2", 6.0), circle("F4", &on("F1"), 8.0, 1.0, 2.5), format!("{},\"flip\":true}}", extrude("F5", "cut", "F4", 6.0).trim_end_matches('}'))];
    let (ty, _, strategy) = read(&body(&format!("[{}]", src.join(","))));
    assert_eq!(strategy, "layers");
    assert_eq!(ty, ["sketch", "extrude", "sketch", "hole"]);
}

/// A wall that is an extruded spline comes out as the same spline.
#[test]
fn spline_wall() {
    let sk = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"a","x":0,"y":0},{"id":"b","x":40,"y":0},{"id":"c","x":40,"y":15},{"id":"q1","x":28,"y":26},{"id":"q2","x":12,"y":6},{"id":"d","x":0,"y":15}],"entities":[{"id":"e1","type":"line","p1":"a","p2":"b"},{"id":"e2","type":"line","p1":"b","p2":"c"},{"id":"e3","type":"cvspline","pts":["c","q1","q2","d"],"degree":3,"knots":[0,0,0,0,1,1,1,1]},{"id":"e4","type":"line","p1":"d","p2":"a"}],"constraints":[]}"#;
    let (ty, fs, strategy) = read(&body(&format!("[{sk},{}]", extrude("F2", "add", "F1", 5.0))));
    assert_eq!(strategy, "layers");
    assert_eq!(ty, ["sketch", "extrude"]);
    assert!(fs[0].get_arr("entities").unwrap().iter().any(|e| e.get_str("type") == Some("cvspline")));
}

/// A slot with round ends let into the side of a block, across it: a base shape and one cut from the side.
#[test]
fn round_ended_slot_in_a_side() {
    let slot = r#"{"type":"sketch","id":"F4","plane":{"kind":"feature","id":"F3"},"points":[{"id":"c1","x":-8,"y":10},{"id":"c2","x":8,"y":10},{"id":"a","x":-8,"y":13},{"id":"b","x":-8,"y":7},{"id":"c","x":8,"y":7},{"id":"d","x":8,"y":13}],"entities":[{"id":"e1","type":"arc","c":"c1","p1":"a","p2":"b"},{"id":"e2","type":"line","p1":"b","p2":"c"},{"id":"e3","type":"arc","c":"c2","p1":"c","p2":"d"},{"id":"e4","type":"line","p1":"d","p2":"a"}],"constraints":[]}"#;
    let src = [poly("F1", r#"{"kind":"std","id":"top"}"#, &[&rect(-25.0, -15.0, 25.0, 15.0)]), extrude("F2", "add", "F1", 20.0), offset("F3", "front", 15.0), slot.into(), extrude("F5", "cut", "F4", 6.0)];
    let b = body(&format!("[{}]", src.join(",")));
    assert!(b.num_faces() > 6, "the slot cuts the block");
    let (ty, _, _) = read(&b);
    assert_eq!((count(&ty, "extrude"), count(&ty, "sketch")), (2, 2), "{ty:?}");
}

/// Two separate solids of one import: each is read by itself, the second as a body of its own, and the hole that belongs
/// to the second leaves the first as it is.
#[test]
fn two_solids() {
    let hole = r#"{"type":"extrude","id":"F6","op":"cut","sketch":"F5","end":"blind","depth":5,"flip":true}"#;
    let src = [
        poly("F1", FRONT, &[&rect(0.0, 0.0, 20.0, 20.0)]),
        extrude("F2", "add", "F1", 5.0),
        poly("F3", FRONT, &[&rect(30.0, 0.0, 50.0, 20.0)]),
        extrude("F4", "add", "F3", 5.0),
        circle("F5", FRONT, 40.0, 10.0, 4.0),
        hole.to_string(),
    ];
    let b = body(&format!("[{}]", src.join(",")));
    assert_eq!(b.num_lumps(), 2);
    let (ty, fs, strategy) = read(&b);
    assert_eq!(strategy, "bodies");
    assert_eq!((count(&ty, "extrude"), count(&ty, "hole")), (2, 1));
    assert!(fs.iter().any(|f| f.get_str("op") == Some("newBody") && f.get_str("body") == Some("Body 2")));
    let ids: Vec<&str> = fs.iter().filter_map(|f| f.get_str("id")).collect();
    assert_eq!(ids, (1..=fs.len()).map(|i| format!("F{i}")).collect::<Vec<_>>(), "one numbering for the document");
}

const TURNED: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"a","x":0,"y":0},{"id":"b","x":12,"y":0},{"id":"c","x":12,"y":18},{"id":"d","x":8,"y":24},{"id":"e","x":0,"y":24}],"entities":[{"id":"e1","type":"line","p1":"a","p2":"b"},{"id":"e2","type":"line","p1":"b","p2":"c"},{"id":"e3","type":"line","p1":"c","p2":"d"},{"id":"e4","type":"line","p1":"d","p2":"e"},{"id":"ax","type":"line","p1":"e","p2":"a"}],"constraints":[]}"#;

/// A stepped shaft reads as two discs, one on the other, and as one half section turned: it is the turned shape. A plain
/// disc stays an extrude.
#[test]
fn stepped_shaft_is_turned_and_a_disc_is_extruded() {
    let (one, two) = ([circle("F1", FRONT, 0.0, 0.0, 10.0), extrude("F2", "add", "F1", 20.0)], [offset("F3", "front", 20.0), circle("F4", &on("F3"), 0.0, 0.0, 6.0), extrude("F5", "add", "F4", 20.0)]);
    let (ty, _, _) = read(&body(&format!("[{},{}]", one.join(","), two.join(","))));
    assert_eq!(ty, ["sketch", "revolve"]);
    let (ty, _, _) = read(&body(&format!("[{}]", one.join(","))));
    assert_eq!(ty, ["sketch", "extrude"]);
}

/// A turned body with a flat milled on its side: the turned shape and one cut.
#[test]
fn turned_body_with_a_flat() {
    let rev = r#"{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","angle":360}"#;
    let src = [TURNED.to_string(), rev.into(), offset("F3", "front", 9.0), poly("F4", &on("F3"), &[&rect(-15.0, 4.0, 15.0, 14.0)]), format!("{},\"flip\":true}}", extrude("F5", "cut", "F4", 8.0).trim_end_matches('}'))];
    let b = body(&format!("[{}]", src.join(",")));
    assert!(b.num_faces() > 4, "the flat cuts the body");
    let (ty, _, _) = read(&b);
    assert_eq!(count(&ty, "revolve"), 1, "{ty:?}");
    assert!(ty.len() <= 6, "{ty:?}");
}

/// A pin hole across a turned body: the turned shape and one cut from the side.
#[test]
fn turned_body_with_a_cross_bore() {
    let rev = r#"{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","angle":360}"#;
    let src = [TURNED.to_string(), rev.into(), offset("F3", "front", 20.0), circle("F4", &on("F3"), 0.0, 9.0, 2.0), extrude("F5", "cut", "F4", 40.0)];
    let b = body(&format!("[{}]", src.join(",")));
    assert_eq!(b.num_faces(), 5, "bottom, wall, cone, top and the bore");
    let (ty, _, _) = read(&b);
    assert_eq!((count(&ty, "revolve"), count(&ty, "extrude"), count(&ty, "sketch")), (1, 1, 2), "{ty:?}");
}

/// A sleeve whose narrow end reads as a hole of its own: the outline does not close without it, so it is a line of the
/// outline, and the sleeve is one turned shape.
#[test]
fn sleeve_with_a_narrow_end_is_one_turned_shape() {
    let sk = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"a","x":3,"y":0},{"id":"b","x":12,"y":0},{"id":"c","x":12,"y":3},{"id":"d","x":7,"y":3},{"id":"e","x":7,"y":30},{"id":"f","x":2,"y":30},{"id":"g","x":2,"y":27},{"id":"h","x":3,"y":27},{"id":"o","x":0,"y":0},{"id":"p","x":0,"y":30}],"entities":[{"id":"e1","type":"line","p1":"a","p2":"b"},{"id":"e2","type":"line","p1":"b","p2":"c"},{"id":"e3","type":"line","p1":"c","p2":"d"},{"id":"e4","type":"line","p1":"d","p2":"e"},{"id":"e5","type":"line","p1":"e","p2":"f"},{"id":"e6","type":"line","p1":"f","p2":"g"},{"id":"e7","type":"line","p1":"g","p2":"h"},{"id":"e8","type":"line","p1":"h","p2":"a"},{"id":"ax","type":"line","p1":"o","p2":"p","construction":true}],"constraints":[]}"#;
    let rev = r#"{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","angle":360}"#;
    let b = body(&format!("[{sk},{rev}]"));
    let ax = ck_recog::layers::candidates(&ck_recog::model::Model::analytic(&b)).0;
    let turned = ax.iter().find(|r| r.strategy == "turned").expect("a turned reading");
    let ty: Vec<&str> = turned.features.iter().filter_map(|f| f.get_str("type")).collect();
    assert_eq!(ty, ["sketch", "revolve"]);
    read(&b);
}

/// A step with a fillet at its foot and a low boss beside it: the layer between the floor and the top of the boss lies
/// inside the fillet's height, where the ends of the block follow the fillet's own ends.
#[test]
fn layer_inside_the_height_of_a_fillet() {
    let plane = |id: &str, z: f64| offset(id, "front", z);
    let fillet = r#"{"type":"fillet","id":"F9","radius":5,"edges":[{"faces":["F2.C1","F5.S.e0_3"],"at":[10,0,10]}]}"#;
    let src = [
        poly("F1", FRONT, &[&rect(-30.0, -10.0, 30.0, 10.0)]),
        extrude("F2", "add", "F1", 10.0),
        plane("F3", 10.0),
        poly("F4", &on("F3"), &[&rect(10.0, -10.0, 30.0, 10.0)]),
        extrude("F5", "add", "F4", 20.0),
        poly("F6", &on("F3"), &[&rect(-25.0, -5.0, -15.0, 5.0)]),
        extrude("F7", "add", "F6", 2.0),
        fillet.to_string(),
    ];
    let (ty, fs, strategy) = read(&body(&format!("[{}]", src.join(","))));
    assert_eq!(strategy, "layers");
    assert_eq!((count(&ty, "extrude"), count(&ty, "fillet")), (3, 1), "{ty:?}");
    assert_eq!(fs.last().unwrap().get_f64("radius"), Some(5.0));
}

