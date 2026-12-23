//! A shell whose walls would pass through each other under a blind hole is refused: the floor left under the hole must
//! hold two walls, or the material there stays solid (a case this kernel does not build).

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

/// A 40 x 30 x 20 plate with a hole of radius 5 from the top down to z = 5, shelled with the top open.
fn part(wall: Option<f64>) -> String {
    let sketch = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p1","x":-20,"y":-15},{"id":"p2","x":20,"y":-15},{"id":"p3","x":20,"y":15},{"id":"p4","x":-20,"y":15}],"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]}"#;
    let hole = r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20},{"type":"plane","id":"F3","mode":"frame","origin":[0,0,5],"xDir":[1,0,0],"yDir":[0,1,0]},{"type":"sketch","id":"F4","plane":{"kind":"feature","id":"F3"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c","r":5}],"constraints":[]},{"type":"extrude","id":"F5","op":"cut","sketch":"F4","end":"blind","depth":15,"flip":true}"#;
    let shell = wall.map_or(String::new(), |t| format!(r#",{{"type":"shell","id":"S","faces":["F2.C1"],"thickness":{t}}}"#));
    format!(r#"{{"format":"ck-part","version":1,"name":"t","features":[{sketch},{hole}{shell}]}}"#)
}

/// (the errors as text, the volume) of the part.
fn run(wall: Option<f64>) -> (String, f64) {
    let part = Part::from_json(&ck_json::parse(&part(wall)).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errors = r.errors.iter().map(|e| format!("{} {}", e.error.code, e.error.describe())).collect::<Vec<_>>().join("; ");
    (errors, ck_topo::mass::mass_props(ex.0.body.as_ref().unwrap()).volume)
}

#[test]
fn walls_that_fit_under_the_hole_leave_the_closed_form() {
    let (errors, v0) = run(None);
    assert!(errors.is_empty(), "{errors}");
    for t in [1.0, 2.4] {
        let (errors, v) = run(Some(t));
        assert!(errors.is_empty(), "wall {t}: {errors}");
        // the plate's cavity, less the hole with its wall down to the floor's offset, plus the layer under the floor
        let want = (40.0 - 2.0 * t) * (30.0 - 2.0 * t) * (20.0 - t) - std::f64::consts::PI * (5.0 + t) * (5.0 + t) * (15.0 + t);
        assert!((v0 - v - want).abs() < 1e-3, "wall {t}: removed {} against {want}", v0 - v);
    }
}

#[test]
fn walls_that_pass_through_each_other_under_the_hole_are_refused() {
    for t in [2.6, 2.8, 4.0] {
        let (errors, _) = run(Some(t));
        assert!(errors.contains("shellTooThick"), "wall {t}: {errors}");
    }
}
