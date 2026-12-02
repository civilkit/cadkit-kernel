//! What a body-level intersect leaves behind and what a feature after it may say (the Python importer builds an
//! intersect as two named `newBody` extrudes plus a `combine`, then puts holes and cuts after it). Pins the naming
//! rules: the result keeps the target's name, the tool's name is gone, a feature without `body` works on the
//! result, and one name on several lumps selects all of them.

use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, RegenResult};
use ck_model::Part;

struct Exec(Brep);
impl FeatureExec for Exec {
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

struct Run {
    result: RegenResult,
    body: Option<ck_topo::body::Body>,
}
impl Run {
    fn errors(&self) -> Vec<String> {
        self.result.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect()
    }
    fn warnings(&self) -> Vec<String> {
        self.result.warnings.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect()
    }
    fn volume(&self) -> f64 {
        self.body.as_ref().map_or(0.0, |b| ck_topo::mass::mass_props(b).volume)
    }
    fn names(&self) -> Vec<Option<String>> {
        let b = self.body.as_ref().unwrap();
        b.lump_ids().map(|l| b.lump(l).name.clone()).collect()
    }
}

fn run(features: &str) -> Run {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let result = regen::regen(&part, &RegenOpts::default(), &mut ex);
    Run { result, body: ex.0.body.clone() }
}

/// A box [x0,x1] x [0,10] on the top plane, extruded 10, as its own named lump.
fn named_box(id: &str, name: &str, x0: f64, x1: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"S{id}","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":{x0},"y":0}},{{"id":"p2","x":{x1},"y":0}},{{"id":"p3","x":{x1},"y":10}},{{"id":"p4","x":{x0},"y":10}}],
          "entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}},
         {{"type":"extrude","id":"{id}","op":"newBody","body":"{name}","sketch":"S{id}","end":"blind","depth":10}}"#
    )
}

fn intersect(target: &str, tool: &str) -> String {
    format!(r#"{{"type":"combine","id":"C","op":"intersect","target":{{"body":"{target}"}},"tools":[{{"body":"{tool}"}}]}}"#)
}

/// A blind hole of diameter 2, depth 5, at (x, y) of a plane on the top face of the boxes (offset 10).
fn hole(x: f64, y: f64) -> String {
    format!(
        r#"{{"type":"plane","id":"PH","mode":"offset","base":{{"kind":"std","id":"top"}},"offset":10,"visible":false}},
         {{"type":"sketch","id":"SH","plane":{{"kind":"feature","id":"PH"}},"points":[{{"id":"p1","x":{x},"y":{y}}}],"entities":[{{"type":"point","id":"e1","p":"p1"}}],"constraints":[]}},
         {{"type":"hole","id":"H","sketch":"SH","diameter":2,"end":"blind","depth":5}}"#
    )
}

fn base() -> String {
    format!("{},{},{}", named_box("A", "root", 0.0, 10.0), named_box("B", "tool", 5.0, 15.0), intersect("root", "tool"))
}

#[test]
fn the_result_keeps_the_target_name_and_the_tool_name_is_gone() {
    let r = run(&base());
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    assert!((r.volume() - 500.0).abs() < 1e-6, "{}", r.volume());
    assert_eq!(r.names(), vec![Some("root".to_string())]);
    // naming the consumed tool afterwards is a missingReference, naming the result works
    let gone = run(&format!(r#"{},{{"type":"combine","id":"D","op":"union","target":{{"body":"tool"}},"tools":[{{"body":"root"}}]}}"#, base()));
    assert_eq!(gone.errors(), vec!["D:missingReference"]);
    let again = run(&format!(r#"{},{{"type":"combine","id":"D","op":"cut","target":{{"body":"root"}},"tools":[{{"body":"root2"}}]}}"#, base()));
    assert_eq!(again.errors(), vec!["D:missingReference"]); // the name it wants is the unknown one, not `root`
}

#[test]
fn a_hole_after_the_intersect_needs_no_body_name() {
    // the intersect is x in [5,10]; a hole inside it removes material
    let r = run(&format!("{},{}", base(), hole(7.5, 5.0)));
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    assert!(r.volume() < 500.0 - 1.0, "{}", r.volume());
    // the same hole where the result has no material (x = 2 lies in the consumed part of the target) is cutNoEffect:
    // this is how a hole position given in the wrong frame shows up
    let miss = run(&format!("{},{}", base(), hole(2.0, 5.0)));
    assert!(miss.errors().is_empty() && miss.warnings().iter().any(|w| w.ends_with("cutNoEffect")) || miss.errors() == vec!["H:cutNoEffect"], "{:?} {:?}", miss.errors(), miss.warnings());
    assert!((miss.volume() - 500.0).abs() < 1e-6);
}

#[test]
fn one_name_on_several_lumps_is_one_body() {
    // a newBody extrude whose sketch has two separate loops makes two lumps that share the body name
    let two = r#"{"type":"sketch","id":"S2","plane":{"kind":"std","id":"top"},"points":[{"id":"a1","x":0,"y":0},{"id":"a2","x":4,"y":0},{"id":"a3","x":4,"y":4},{"id":"a4","x":0,"y":4},{"id":"b1","x":6,"y":0},{"id":"b2","x":10,"y":0},{"id":"b3","x":10,"y":4},{"id":"b4","x":6,"y":4}],
        "entities":[{"type":"line","id":"a1e","p1":"a1","p2":"a2"},{"type":"line","id":"a2e","p1":"a2","p2":"a3"},{"type":"line","id":"a3e","p1":"a3","p2":"a4"},{"type":"line","id":"a4e","p1":"a4","p2":"a1"},
                    {"type":"line","id":"b1e","p1":"b1","p2":"b2"},{"type":"line","id":"b2e","p1":"b2","p2":"b3"},{"type":"line","id":"b3e","p1":"b3","p2":"b4"},{"type":"line","id":"b4e","p1":"b4","p2":"b1"}],"constraints":[]},
        {"type":"extrude","id":"T2","op":"newBody","body":"pair","sketch":"S2","end":"blind","depth":10}"#;
    // ... and the combine target `pair` is both of them: each is intersected with the tool, both keep the name
    let r = run(&format!("{},{},{}", named_box("B", "tool", 0.0, 10.0), two, intersect("pair", "tool")));
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    assert_eq!(r.names(), vec![Some("pair".to_string()), Some("pair".to_string())]);
}

/// KNOWN KERNEL LIMIT (not fixed): a hollow sphere (r5 minus r4.7, concentric) intersected with a box whose side face
/// passes through the sphere centre (here the plane x = 0) fails (`booleanVolumeMismatch`, a negative volume);
/// the box face z = 0 gives `booleanFailed`. A solid sphere, a hollow sphere with the plane 0.001 off centre, and the
/// plane y = 0 all work. Run with `--ignored` to see it.
#[test]
#[ignore = "known kernel limit: hollow sphere cut through its centre by a box face"]
fn hollow_sphere_halved_through_the_centre() {
    let f = r#"{"type":"sphere","id":"A","op":"newBody","body":"o","center":[0,0,0],"radius":5},
      {"type":"sphere","id":"I","op":"cut","center":[0,0,0],"radius":4.7},
      {"type":"plane","id":"Bp","mode":"offset","base":{"kind":"std","id":"front"},"offset":-10,"visible":false},
      {"type":"sketch","id":"Bs","plane":{"kind":"feature","id":"Bp"},"points":[{"id":"p1","x":-10,"y":-10},{"id":"p2","x":0,"y":-10},{"id":"p3","x":0,"y":10},{"id":"p4","x":-10,"y":10}],
       "entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
      {"type":"extrude","id":"B","op":"newBody","body":"h","sketch":"Bs","end":"blind","depth":20},
      {"type":"combine","id":"C","op":"intersect","target":{"body":"o"},"tools":[{"body":"h"}]}"#;
    let r = run(f);
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    let full = 4.0 / 3.0 * std::f64::consts::PI * (125.0 - 4.7f64.powi(3));
    assert!((r.volume() - full / 2.0).abs() < 1e-3, "{}", r.volume());
}
