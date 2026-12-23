//! A 60 x 40 x 20 block with a blind hole (r 8, 14 deep), so 6 of floor under it. Offsetting or moving faces past that floor
//! makes the hole's wall pass through the bottom without an edge: the loop checks and the mesh closure accept such a body,
//! so it used to be returned. Every one of these must be refused, and the walls that fit must still build.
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

const BASE: &str = r#"{"type":"box","id":"F1","op":"add","center":[0,0,-10],"size":[60,40,20]},
{"type":"sketch","id":"F2","plane":{"kind":"std","id":"front"},"points":[{"id":"c","x":12,"y":4}],"entities":[{"id":"e","type":"circle","c":"c","r":8}],"constraints":[]},
{"type":"extrude","id":"F3","op":"cut","sketch":"F2","end":"blind","depth":14}"#;

/// Error codes and the volume after the base block and `feature`.
fn run(feature: &str) -> (Vec<String>, f64) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{BASE},{feature}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs = r.errors.iter().map(|e| e.error.describe().to_string()).collect();
    let b = ex.0.body.as_ref().unwrap();
    assert!(ck_check::validate(b, 1e-6).is_empty());
    (errs, ck_topo::mass::mass_props(b).volume)
}

#[test]
fn faces_run_past_the_floor_under_a_blind_hole_are_refused() {
    let block = 60.0 * 40.0 * 20.0 - std::f64::consts::PI * 64.0 * 14.0;
    for (feature, code) in [
        (r#"{"type":"shell","id":"F4","faces":["F1.C1"],"thickness":4}"#, "shellTooThick"),
        (r#"{"type":"shell","id":"F4","faces":["F1.S.e2"],"thickness":4}"#, "shellTooThick"),
        (r#"{"type":"shell","id":"F4","faces":[],"thickness":4}"#, "shellTooThick"),
        (r#"{"type":"offsetBody","id":"F4","distance":-4,"corners":"sharp"}"#, "moveFaceFailed"),
        (r#"{"type":"moveFace","id":"F4","faces":["F3.C0"],"distance":-8}"#, "moveFaceFailed"),
    ] {
        let (errs, v) = run(feature);
        assert!(errs.len() == 1 && errs[0].contains(code), "{feature}: {errs:?}");
        assert!((v - block).abs() < 1e-6 * block, "{feature}: body changed, volume {v}");
    }
}

#[test]
fn walls_that_fit_still_build() {
    let pi = std::f64::consts::PI;
    let block = 60.0 * 40.0 * 20.0 - pi * 64.0 * 14.0;
    // shell open on top: the cavity is the inset block less the hole grown by the wall, down to the hole floor less the wall
    let cavity = 55.0 * 35.0 * 17.5 - pi * 10.5 * 10.5 * 16.5;
    let (errs, v) = run(r#"{"type":"shell","id":"F4","faces":["F1.C1"],"thickness":2.5}"#);
    assert!(errs.is_empty(), "{errs:?}");
    assert!(v < block && v > block - 55.0 * 35.0 * 17.5, "volume {v} cavity {cavity}");
    // the hole floor moved down but not through the bottom
    let (errs, v) = run(r#"{"type":"moveFace","id":"F4","faces":["F3.C0"],"distance":-5}"#);
    assert!(errs.is_empty(), "{errs:?}");
    assert!((v - (block - pi * 64.0 * 5.0)).abs() < 1e-6 * block, "volume {v}");
}

/// The same with the hole in the opened face: the wall round the hole is its own lump (the face that joined it to the
/// outer walls is gone), and past half the floor it used to overlap the floor plate, as two lumps with no error.
#[test]
fn a_hole_wall_lump_that_runs_into_the_floor_plate_is_refused() {
    let feats = r#"{"type":"box","id":"F1","op":"add","center":[0,0,-20],"size":[200,198,40]},
{"type":"sketch","id":"F2","plane":{"kind":"std","id":"front"},"points":[{"id":"c","x":52,"y":26}],"entities":[{"id":"e","type":"circle","c":"c","r":24}],"constraints":[]},
{"type":"extrude","id":"F3","op":"cut","sketch":"F2","end":"blind","depth":30}"#;
    for (t, refused) in [(4.9, false), (5.4, true), (10.0, true)] {
        let src = format!(r#"{{"format":"ck-part","version":1,"features":[{feats},{{"type":"shell","id":"F4","faces":["F1.C1"],"thickness":{t}}}]}}"#);
        let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
        let mut ex = Exec(Brep::new());
        let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
        let errs: Vec<String> = r.errors.iter().map(|e| e.error.describe().to_string()).collect();
        assert_eq!(errs.len(), usize::from(refused), "t={t}: {errs:?}");
        assert!(!refused || errs[0].contains("shellTooThick"), "t={t}: {errs:?}");
    }
}
