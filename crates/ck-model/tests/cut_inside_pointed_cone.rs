//! A small tool wholly inside a pointed revolved cone (a plane base and one cone face that closes at an apex) touches no
//! face of the cone, so containment alone decides the cut. It must leave a sealed cavity, not report `cutNoEffect`.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use std::f64::consts::PI;

struct Exec(Brep);
impl regen::FeatureExec for Exec {
    fn face_count(&self) -> Option<usize> {
        self.0.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.0.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.0.exec(s, f)
    }
}

/// Triangle (0,0),(10,0),(0,30) on the front plane revolved 360 deg about its (0,0)-(0,30) side: base radius 10 at y = 0,
/// apex at y = 30.
const CONE: &str = r#"{"type":"sketch","id":"S1","plane":{"kind":"std","id":"front"},"points":[{"id":"a","x":0,"y":0},{"id":"b","x":10,"y":0},{"id":"c","x":0,"y":30}],
  "entities":[{"type":"line","id":"l1","p1":"a","p2":"b"},{"type":"line","id":"l2","p1":"b","p2":"c"},{"type":"line","id":"ax","p1":"c","p2":"a"}],"constraints":[]},
 {"type":"revolve","id":"R1","op":"add","sketch":"S1","axis":"ax","angle":360}"#;

const V_CONE: f64 = PI * 100.0 * 30.0 / 3.0;

/// The same cone standing on its apex: apex at the origin, base radius 10 at y = 30.
const CONE_DOWN: &str = r#"{"type":"sketch","id":"S1","plane":{"kind":"std","id":"front"},"points":[{"id":"a","x":0,"y":0},{"id":"b","x":10,"y":30},{"id":"c","x":0,"y":30}],
  "entities":[{"type":"line","id":"l1","p1":"a","p2":"b"},{"type":"line","id":"l2","p1":"b","p2":"c"},{"type":"line","id":"ax","p1":"c","p2":"a"}],"constraints":[]},
 {"type":"revolve","id":"R1","op":"add","sketch":"S1","axis":"ax","angle":360}"#;

fn run(tool: &str) -> (Vec<String>, f64, usize, usize) {
    run_on(CONE, tool)
}

fn run_on(cone: &str, tool: &str) -> (Vec<String>, f64, usize, usize) {
    let feats = if tool.is_empty() { cone.to_string() } else { format!("{cone},{tool}") };
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{feats}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errors = res.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect();
    let b = ex.0.body.as_ref().expect("body");
    let bad = ck_check::validate(b, 1e-6).len();
    (errors, ck_topo::mass::mass_props(b).volume, b.face_ids().count(), bad)
}

fn check(tool: &str, removed: f64, extra_faces: usize) {
    check_on(CONE, tool, removed, extra_faces)
}

fn check_on(cone: &str, tool: &str, removed: f64, extra_faces: usize) {
    let run = |t: &str| run_on(cone, t);
    let (_, v0, f0, _) = run("");
    assert_eq!(f0, 2, "the pointed cone is a base plane and one cone face");
    assert!((v0 - V_CONE).abs() < 1e-6 * V_CONE, "cone volume {v0} (want {V_CONE})");
    let (errors, v, f, bad) = run(tool);
    assert!(errors.is_empty(), "{tool}: {errors:?}");
    assert!((v - (V_CONE - removed)).abs() < 1e-3 * removed + 1e-6 * V_CONE, "{tool}: volume {v} (want {})", V_CONE - removed);
    assert_eq!(f, f0 + extra_faces, "{tool}: faces");
    assert_eq!(bad, 0, "{tool}: invalid result");
}

#[test]
fn sphere_cut_inside_a_pointed_cone_makes_a_cavity() {
    let r: f64 = 0.5;
    let vs = 4.0 / 3.0 * PI * r.powi(3);
    // the cone's radius at height y is 10 (1 - y/30)
    for c in [[0.0, 5.0, 0.0], [0.0, 15.0, 0.0], [0.0, 26.0, 0.0], [0.0, 28.0, 0.0], [3.0, 5.0, -2.0], [0.0, 1.0, 0.0]] {
        let tool = format!(r#"{{"type":"sphere","id":"H","op":"cut","center":[{},{},{}],"radius":{r}}}"#, c[0], c[1], c[2]);
        check(&tool, vs, 1);
    }
}

#[test]
fn box_and_cylinder_cut_inside_a_pointed_cone_make_cavities() {
    check(r#"{"type":"box","id":"H","op":"cut","center":[0,10,0],"size":[1,2,1]}"#, 2.0, 6);
    check(r#"{"type":"box","id":"H","op":"cut","center":[0,25,0],"size":[0.5,1,0.5]}"#, 0.25, 6);
    // a cylinder on the axis (a rectangle revolved about the cone's axis), y in [12, 16], radius 1
    check(
        r#"{"type":"sketch","id":"S2","plane":{"kind":"std","id":"front"},"points":[{"id":"a","x":0,"y":12},{"id":"b","x":1,"y":12},{"id":"c","x":1,"y":16},{"id":"d","x":0,"y":16}],
  "entities":[{"type":"line","id":"l1","p1":"a","p2":"b"},{"type":"line","id":"l2","p1":"b","p2":"c"},{"type":"line","id":"l3","p1":"c","p2":"d"},{"type":"line","id":"ax","p1":"d","p2":"a"}],"constraints":[]},
 {"type":"revolve","id":"R2","op":"cut","sketch":"S2","axis":"ax","angle":360}"#,
        PI * 4.0,
        3,
    );
    // a cylinder across the axis: a circle about (2, 8) on the front plane cut 1 each side of it
    check(
        r#"{"type":"sketch","id":"S2","plane":{"kind":"std","id":"front"},"points":[{"id":"o","x":2,"y":8}],
  "entities":[{"type":"circle","id":"c","c":"o","r":1}],"constraints":[]},
 {"type":"extrude","id":"E2","op":"cut","sketch":"S2","end":"mid","depth":2}"#,
        PI * 2.0,
        3,
    );
}


#[test]
fn sphere_cut_inside_a_cone_standing_on_its_apex_makes_a_cavity() {
    let r: f64 = 0.5;
    let vs = 4.0 / 3.0 * PI * r.powi(3);
    for c in [[0.0, 2.0, 0.0], [0.0, 4.0, 0.0], [0.0, 15.0, 0.0], [2.0, 25.0, 1.0]] {
        let tool = format!(r#"{{"type":"sphere","id":"H","op":"cut","center":[{},{},{}],"radius":{r}}}"#, c[0], c[1], c[2]);
        check_on(CONE_DOWN, &tool, vs, 1);
    }
}
