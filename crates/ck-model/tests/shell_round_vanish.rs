//! Bench cases shell/round-consumed and shell/round-shrunk-to-an-edge: a 20 x 14 x 10 plate with its vertical edges rounded
//! to R2, shelled inward open at the top. A wall at least the radius moves the inside rounds to zero or negative radius: the
//! cavity is the sharp box and has no rounded face. Volume and area are the closed forms of the case documents.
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

const SKETCH: &str = r#"{"type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "a", "x": 2, "y": 0}, {"id": "b", "x": 18, "y": 0}, {"id": "cb", "x": 18, "y": 2}, {"id": "c", "x": 20, "y": 2}, {"id": "d", "x": 20, "y": 12}, {"id": "cd", "x": 18, "y": 12}, {"id": "e", "x": 18, "y": 14}, {"id": "f", "x": 2, "y": 14}, {"id": "cf", "x": 2, "y": 12}, {"id": "g", "x": 0, "y": 12}, {"id": "h", "x": 0, "y": 2}, {"id": "ch", "x": 2, "y": 2}], "entities": [{"type": "line", "id": "e1", "p1": "a", "p2": "b"}, {"type": "arc", "id": "e2", "c": "cb", "p1": "b", "p2": "c"}, {"type": "line", "id": "e3", "p1": "c", "p2": "d"}, {"type": "arc", "id": "e4", "c": "cd", "p1": "d", "p2": "e"}, {"type": "line", "id": "e5", "p1": "e", "p2": "f"}, {"type": "arc", "id": "e6", "c": "cf", "p1": "f", "p2": "g"}, {"type": "line", "id": "e7", "p1": "g", "p2": "h"}, {"type": "arc", "id": "e8", "c": "ch", "p1": "h", "p2": "a"}], "constraints": []},
{"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 10}"#;

fn run(t: f64) -> (Vec<String>, f64, f64, usize, usize, usize) {
    let text = format!(r#"{{"format":"ck-part","version":1,"features":[{SKETCH},{{"type":"shell","id":"F3","faces":["F2.C1"],"thickness":{t}}}]}}"#);
    let part = Part::parse(&text).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs: Vec<String> = res.errors.iter().map(|e| e.error.describe()).collect();
    let Some(b) = ex.0.body.as_ref() else { return (errs, 0.0, 0.0, 0, 0, 0) };
    let m = ck_topo::mass::mass_props(b);
    (errs, m.volume, m.area, ck_topo::check::check(b, 1e-6).len(), b.lump_ids().count(), b.face_ids().count())
}

#[test]
fn round_consumed_wall_3() {
    let pi = std::f64::consts::PI;
    let (errs, vol, area, issues, lumps, faces) = run(3.0);
    eprintln!("faces {faces}");
    assert!(errs.is_empty(), "{errs:?}");
    assert_eq!((issues, lumps), (0, 1));
    assert!((vol - (1856.0 + 40.0 * pi)).abs() < 1e-6 * vol, "volume {vol}");
    assert!((area - (1356.0 + 48.0 * pi)).abs() < 1e-6 * area, "area {area} want {}", 1356.0 + 48.0 * pi);
}

#[test]
fn round_shrunk_to_an_edge_wall_2() {
    let pi = std::f64::consts::PI;
    let (errs, vol, area, issues, lumps, faces) = run(2.0);
    eprintln!("faces {faces}");
    assert!(errs.is_empty(), "{errs:?}");
    assert_eq!((issues, lumps), (0, 1));
    assert!((vol - (1360.0 + 40.0 * pi)).abs() < 1e-6 * vol, "volume {vol}");
    assert!((area - (1464.0 + 48.0 * pi)).abs() < 1e-6 * area, "area {area} want {}", 1464.0 + 48.0 * pi);
}
