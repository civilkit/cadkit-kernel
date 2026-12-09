//! Feature-level checks of the polytope blends: `cornerStyle: "flat"` chamfers, the all-edges round whose corners no ball rule
//! covers, and a chamfer whose two faces carry their own varying distances. Closed-form volumes.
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

/// (errors, warnings, volume, validity issues) of the part made of `features` (JSON text, comma separated).
fn run_all(features: &str) -> (Vec<String>, Vec<String>, f64, usize) {
    let text = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::parse(&text).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs: Vec<String> = res.errors.iter().map(|e| e.error.code.clone()).collect();
    let warns: Vec<String> = res.warnings.iter().map(|e| e.error.code.clone()).collect();
    let b = ex.0.body.as_ref().unwrap();
    (errs, warns, ck_topo::mass::mass_props(b).volume, ck_topo::check::check(b, 1e-6).len())
}


const CUBE: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p0","x":0,"y":0},{"id":"p1","x":10,"y":0},{"id":"p2","x":10,"y":10},{"id":"p3","x":0,"y":10}],
"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#;

const ALL_EDGES: &str = r#"[{"faces":["F2.C0","F2.S.e1"],"at":[5,0,0]},{"faces":["F2.C0","F2.S.e2"],"at":[10,5,0]},{"faces":["F2.C0","F2.S.e3"],"at":[5,10,0]},{"faces":["F2.C0","F2.S.e4"],"at":[0,5,0]},
{"faces":["F2.C1","F2.S.e1"],"at":[5,0,10]},{"faces":["F2.C1","F2.S.e2"],"at":[10,5,10]},{"faces":["F2.C1","F2.S.e3"],"at":[5,10,10]},{"faces":["F2.C1","F2.S.e4"],"at":[0,5,10]},
{"faces":["F2.S.e1","F2.S.e4"],"at":[0,0,5]},{"faces":["F2.S.e1","F2.S.e2"],"at":[10,0,5]},{"faces":["F2.S.e3","F2.S.e2"],"at":[10,10,5]},{"faces":["F2.S.e3","F2.S.e4"],"at":[0,10,5]}]"#;

#[test]
fn a_flat_cornered_chamfer_of_every_edge_of_a_cube() {
    // V = a^3 - 6 a d^2 + 16/3 d^3 = 2408/3 for a = 10, d = 2; 26 faces
    let f = format!(r#"{CUBE},{{"type":"chamfer","id":"F3","chamferType":"equal","distance":2,"cornerStyle":"flat","edges":{ALL_EDGES}}}"#);
    let (errs, _, vol, issues) = run_all(&f);
    assert!(errs.is_empty(), "{errs:?}");
    assert_eq!(issues, 0);
    assert!((vol - 2408.0 / 3.0).abs() < 1e-6, "{vol}");
}

#[test]
fn the_mitred_default_is_unchanged() {
    // the same chamfer without cornerStyle: three chamfers meet in a point, no corner face (more volume than the flat corner)
    let f = format!(r#"{CUBE},{{"type":"chamfer","id":"F3","chamferType":"equal","distance":2,"edges":{ALL_EDGES}}}"#);
    let (errs, _, vol, _) = run_all(&f);
    assert!(errs.is_empty(), "{errs:?}");
    assert!(vol > 2408.0 / 3.0 + 1e-3 && vol < 1000.0, "{vol}");
}

#[test]
fn a_flat_corner_on_a_curved_body_is_refused_not_guessed() {
    let f = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"o","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"o","r":5}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10},
{"type":"chamfer","id":"F3","chamferType":"equal","distance":1,"cornerStyle":"flat","edges":[{"faces":["F2.C1","F2.S.e1"],"at":[5,0,10]}]}"#;
    let (errs, _, _, _) = run_all(f);
    assert_eq!(errs, vec!["unsupported".to_string()]);
}

#[test]
fn a_variable_chamfer_with_its_own_distances_on_each_face() {
    // edge x = 10, y = 10: 1 -> 3 on x = 10, 2 on y = 10: V = 1000 - 20
    let f = format!(
        r#"{CUBE},{{"type":"chamfer","id":"F3","chamferType":"variable","startDistance":1,"endDistance":3,"startDistance2":2,"endDistance2":2,"edges":[{{"faces":["F2.S.e2","F2.S.e3"],"at":[10,10,0.5]}}]}}"#
    );
    let (errs, _, vol, issues) = run_all(&f);
    assert!(errs.is_empty(), "{errs:?}");
    assert_eq!(issues, 0);
    assert!((vol - 980.0).abs() < 1e-6, "{vol}");
}
