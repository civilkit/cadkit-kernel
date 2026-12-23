//! A spline that crosses itself does not bound a region: the feature is refused by name, not built into a solid whose
//! faces run through each other (issue: a gear outline whose root fillets overlapped was accepted with no error).
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;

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

/// A notch outline: a spline down to the root and up again, closed by a line across the top. `root` are the x of the two
/// root points, in the order the spline visits them.
fn run(root: [f64; 2], tail: &str) -> (Option<String>, bool) {
    let src = format!(
        r#"{{"format":"ck-part","version":1,"name":"notch","features":[
  {{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"front"}},"points":[
     {{"id":"a","x":0,"y":10}},{{"id":"b","x":2,"y":4}},{{"id":"c","x":{},"y":0}},{{"id":"d","x":{},"y":0}},
     {{"id":"e","x":6,"y":4}},{{"id":"f","x":8,"y":10}}],
   "entities":[{{"type":"spline","id":"e1","pts":["a","b","c","d","e","f"]}},{{"type":"line","id":"e2","p1":"f","p2":"a"}}],
   "constraints":[]}},
  {{"type":"extrude","id":"E2","op":"add","sketch":"S1","end":"blind","depth":5{tail}}}
 ]}}"#,
        root[0], root[1]
    );
    let p = Part::parse(&src).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&p, &RegenOpts::default(), &mut ex);
    (res.errors.iter().find(|e| e.feature == "E2").map(|e| e.error.code.clone()), ex.0.body.is_some())
}

#[test]
fn a_spline_that_doubles_back_is_refused() {
    for tail in ["", r#","regions":["e1"]"#] {
        assert_eq!(run([4.2, 3.8], tail), (Some("profileSelfIntersect".into()), false), "{tail}");
    }
}

#[test]
fn the_same_outline_without_the_loop_builds() {
    for tail in ["", r#","regions":["e1"]"#] {
        assert_eq!(run([3.8, 4.2], tail), (None, true), "{tail}");
    }
}
