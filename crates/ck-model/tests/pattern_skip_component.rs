//! `skip` on a component `cpattern` of an assembly (`seeds: []`, `bodies: [{face}]`): the copies listed are not made, the
//! others keep their numbers (`@<pattern>.<k>`) and place.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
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

/// A 10 x 10 x 5 box in the quarter x, y >= 0, inserted as an assembly part and patterned round the Z axis.
fn assembly(extra: &str) -> String {
    let boxp = r#"{"format":"ck-part","version":1,"features":[
{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":1,"y":1},{"id":"p2","x":11,"y":1},{"id":"p3","x":11,"y":11},{"id":"p4","x":1,"y":11}],
"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":5}]}"#;
    format!(
        r#"{{"format":"ck-part","version":1,"features":[
{{"type":"insertPart","id":"F4","name":"F4","part":{boxp}}},
{{"type":"cpattern","id":"F6","seeds":[],"bodies":[{{"face":"F2.C0@F4.1"}}],"axis":{{"kind":"axis","axis":"z"}},"count":4,"angle":360{extra}}}]}}"#
    )
}

fn volume_and_errors(src: &str) -> (f64, Vec<String>) {
    let part = Part::parse(src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs: Vec<String> = r.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect();
    let v = ex.0.body.as_ref().map(|b| ck_topo::mass::mass_props(b).volume).unwrap_or(0.0);
    (v, errs)
}

#[test]
fn skipping_copies_of_a_component_pattern_leaves_those_boxes_out() {
    let one = 10.0 * 10.0 * 5.0;
    let (all, e) = volume_and_errors(&assembly(""));
    assert!(e.is_empty(), "{e:?}");
    assert!((all - 4.0 * one).abs() < 1e-6, "four boxes, got {all}");
    let (two, e) = volume_and_errors(&assembly(r#","skip":[2]"#));
    assert!(e.is_empty(), "{e:?}");
    assert!((two - 3.0 * one).abs() < 1e-6, "copy 2 left out: three boxes, got {two}");
    let (seed, e) = volume_and_errors(&assembly(r#","skip":[1,2,3]"#));
    assert!(e.is_empty(), "{e:?}");
    assert!((seed - one).abs() < 1e-6, "every copy left out: the seed only, got {seed}");
    // an empty list is the same as no field
    let (empty, e) = volume_and_errors(&assembly(r#","skip":[]"#));
    assert!(e.is_empty(), "{e:?}");
    assert!((empty - all).abs() < 1e-9);
}

#[test]
fn a_bad_skip_entry_of_a_component_pattern_is_refused() {
    for bad in [r#","skip":[0]"#, r#","skip":[4]"#, r#","skip":[2,2]"#] {
        let (_, e) = volume_and_errors(&assembly(bad));
        assert!(e.len() == 1 && e[0].contains("skip"), "{bad} must be refused as a bad skip list, got {e:?}");
    }
}
