//! A plate with a round boss standing proud of its face, a pocket cut into that face whose closed-spline outline starts on
//! the boss's rim with the rim's tangent (the pocket wall touches the boss along a line), then a lip as wide as the boss,
//! coaxial, joined over the boss's proud part and a little into the plate. The lip lies inside the part, so the union
//! changes nothing; it failed with nonManifoldEdge at the touch (the rebuilt part left a piece of the boss's rim a few
//! tolerances long there, shared by four faces).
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

fn plane(id: &str, x: f64) -> String {
    format!(r#"{{"type":"plane","id":"{id}","mode":"offset","base":{{"kind":"std","id":"right"}},"offset":{x}}}"#)
}

fn circle_sketch(id: &str, plane: &str, cy: f64, r: f64) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"feature","id":"{plane}"}},"points":[{{"id":"c","x":0,"y":{cy}}}],"entities":[{{"id":"e1","type":"circle","c":"c","r":{r}}}],"constraints":[]}}"#)
}

/// A closed spline through `pts` (sketch x, y) on `plane`.
fn spline_sketch(id: &str, plane: &str, pts: &[(f64, f64)]) -> String {
    let p: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    let ids: Vec<String> = (0..pts.len()).map(|i| format!(r#""p{i}""#)).collect();
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"feature","id":"{plane}"}},"points":[{}],"entities":[{{"id":"e1","type":"spline","pts":[{}],"closed":true}}],"constraints":[]}}"#, p.join(","), ids.join(","))
}

fn extrude(id: &str, sketch: &str, depth: f64, flip: bool, body: &str) -> String {
    format!(r#"{{"type":"extrude","id":"{id}","op":"newBody","sketch":"{sketch}","end":"blind","depth":{depth},"flip":{flip},"body":"{body}"}}"#)
}

fn combine(id: &str, op: &str, tool: &str) -> String {
    format!(r#"{{"type":"combine","id":"{id}","op":"{op}","target":{{"body":"Part"}},"tools":[{{"body":"{tool}"}}],"keepTools":false}}"#)
}

fn regen_part(features: &[String]) -> (Vec<String>, f64) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(",\n"));
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let b = ex.0.body.as_ref().unwrap();
    assert!(ck_check::validate(b, 1e-6).is_empty());
    (r.errors.iter().map(|e| e.error.describe()).collect(), ck_topo::mass::mass_props(b).volume)
}

fn base() -> Vec<String> {
    // plate x -40..-10 (a closed spline outline round the boss), boss r 40 about y = 100 from x = -44 to -10, pocket x -40..-32
    // whose outline starts at the boss's top (y = 140) with a horizontal tangent, lip r 40 from x = -44 to -39
    let plate: Vec<(f64, f64)> = vec![(0.0, 50.0), (25.0, 60.0), (36.0, 100.0), (30.0, 150.0), (20.0, 200.0), (0.0, 215.0), (-20.0, 200.0), (-30.0, 150.0), (-36.0, 100.0), (-25.0, 60.0)];
    let pocket: Vec<(f64, f64)> = vec![(0.0, 140.0), (10.0, 155.0), (9.0, 185.0), (0.0, 195.0), (-9.0, 185.0), (-10.0, 155.0)];
    vec![
        plane("F1", -40.0),
        spline_sketch("F2", "F1", &plate),
        extrude("F3", "F2", 30.0, false, "Part"),
        plane("F4", -10.0),
        circle_sketch("F5", "F4", 100.0, 40.0),
        extrude("F6", "F5", 34.0, true, "__boss"),
        combine("F7", "union", "__boss"),
        spline_sketch("F8", "F1", &pocket),
        extrude("F9", "F8", 8.0, false, "__pocket"),
        combine("F10", "cut", "__pocket"),
    ]
}

/// The lip wholly inside the part: the union changes nothing.
#[test]
fn lip_inside_a_boss_touched_by_a_pocket() {
    let mut f = base();
    let (errs, before) = regen_part(&f);
    assert!(errs.is_empty(), "{errs:?}");
    f.extend([plane("F11", -39.0), circle_sketch("F12", "F11", 100.0, 40.0), extrude("F13", "F12", 5.0, true, "__lip"), combine("F14", "union", "__lip")]);
    let (errs, after) = regen_part(&f);
    assert!(errs.is_empty(), "{errs:?}");
    assert!((after - before).abs() < 1e-9 * before, "volume {after}, before the lip {before}");
}

/// The lip 1 longer than the boss's proud part, so it adds a disc: its wall still touches the pocket's wall along the
/// line, now through the general path. The tangent line of the pocket wall and the lip was marched and found 2e-5 off
/// the rim's touch point (the same nonManifoldEdge).
#[test]
fn lip_past_a_boss_touched_by_a_pocket() {
    let mut f = base();
    let (errs, before) = regen_part(&f);
    assert!(errs.is_empty(), "{errs:?}");
    f.extend([plane("F11", -39.0), circle_sketch("F12", "F11", 100.0, 40.0), extrude("F13", "F12", 6.0, true, "__lip"), combine("F14", "union", "__lip")]);
    let (errs, after) = regen_part(&f);
    assert!(errs.is_empty(), "{errs:?}");
    let want = before + std::f64::consts::PI * 40.0 * 40.0;
    assert!((after - want).abs() < 1e-6 * want, "volume {after}, want {want}");
}
