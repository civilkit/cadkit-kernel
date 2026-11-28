//! A fillet on the rim of a smooth closed spline wall still builds after an earlier boolean (a second spline boss stacked on a
//! first extrude, a circular boss or hole on the top): the boolean rebuilds the wall's pcurves, and the rim fillet needs the
//! exact straight ones an extrusion wall has.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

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

fn run(features: &str) -> (Option<Body>, Vec<String>) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::parse(&src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    (ex.0.body.clone(), r.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect())
}

fn spline(id: &str, plane: &str, pts: &[[f64; 2]]) -> String {
    let points: Vec<String> = pts.iter().enumerate().map(|(i, p)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, p[0], p[1])).collect();
    let ids: Vec<String> = (0..pts.len()).map(|i| format!(r#""p{i}""#)).collect();
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{plane},"constraints":[],"points":[{}],"entities":[{{"type":"spline","id":"e1","pts":[{}],"closed":true}}]}}"#,
        points.join(","),
        ids.join(",")
    )
}
fn ext(id: &str, sk: &str, d: f64, op: &str) -> String {
    format!(r#"{{"type":"extrude","id":"{id}","op":"{op}","sketch":"{sk}","end":"blind","depth":{d}}}"#)
}
fn circle(id: &str, plane: &str, r: f64) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"constraints":[],"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}]}}"#)
}
fn fillet(id: &str, wall: &str, cap: &str, r: f64) -> String {
    format!(r#"{{"type":"fillet","id":"{id}","radius":{r},"edges":[{{"faces":["{wall}.{cap}","{wall}.S.e1~1"]}},{{"faces":["{wall}.{cap}","{wall}.S.e1~2"]}}]}}"#)
}

const P: [[f64; 2]; 8] = [[50.0, 0.0], [35.0, 22.0], [0.0, 30.0], [-30.0, 22.0], [-50.0, 0.0], [-30.0, -22.0], [0.0, -30.0], [35.0, -22.0]];
const P2: [[f64; 2]; 8] = [[48.0, 0.0], [35.0, 20.0], [0.0, 27.0], [-30.0, 20.0], [-47.0, 0.0], [-30.0, -20.0], [0.0, -27.0], [35.0, -20.0]];
const TOP: &str = r#"{"kind":"std","id":"top"}"#;
const FACE: &str = r#"{"kind":"face","id":"E1.C1"}"#;

fn check(feats: &str, what: &str) {
    let (b, errs) = run(feats);
    assert!(errs.is_empty(), "{what}: {errs:?}");
    let issues = ck_check::validate(&b.unwrap(), ck_model::features::TOL);
    assert!(issues.is_empty(), "{what}: {:?}", issues.iter().map(|i| format!("{} {}", i.code, i.entity)).collect::<Vec<_>>());
}

fn base() -> String {
    format!("{},{}", spline("S1", TOP, &P), ext("E1", "S1", 20.0, "add"))
}

#[test]
fn fillet_on_a_spline_rim_alone_builds() {
    for r in [0.3, 1.0, 2.0] {
        check(&format!("{},{}", base(), fillet("F2", "E1", "C1", r)), &format!("alone r{r}"));
    }
}

#[test]
fn fillet_on_the_rim_of_a_spline_boss_stacked_on_a_spline_extrude_builds() {
    let stack = format!("{},{},{}", base(), spline("S2", FACE, &P2), ext("E3", "S2", 10.0, "add"));
    for r in [0.3, 1.0, 2.0] {
        check(&format!("{stack},{}", fillet("F4", "E3", "C1", r)), &format!("stacked r{r}"));
    }
}

#[test]
fn fillet_on_the_spline_rim_after_a_circular_boss_or_hole_builds() {
    for op in ["add", "cut"] {
        let feats = format!("{},{},{},{}", base(), circle("S2", FACE, 5.0), ext("E3", "S2", 5.0, op), fillet("F4", "E1", "C1", 1.0));
        check(&feats, &format!("circular {op}"));
    }
}

fn junction(id: &str, r: f64) -> String {
    format!(r#"{{"type":"fillet","id":"{id}","radius":{r},"edges":[{{"faces":["E1.C1","E3.S.e1~1"]}},{{"faces":["E1.C1","E3.S.e1~2"]}}]}}"#)
}
fn volume(feats: &str) -> f64 {
    let (b, errs) = run(feats);
    assert!(errs.is_empty(), "{errs:?}");
    ck_topo::mass::mass_props(&b.unwrap()).volume
}

/// The concave junction of a spline boss on a spline base (the boss wall meets the base top): the round is built in place like
/// the rim round (the wall contact is the junction moved up the wall, the base contact the junction offset outward on the base).
#[test]
fn fillet_on_the_junction_of_a_spline_boss_and_a_spline_base_builds() {
    let stack = format!("{},{},{}", base(), spline("S2", FACE, &P2), ext("E3", "S2", 10.0, "add"));
    let v0 = volume(&stack);
    for r in [0.5, 1.0, 1.5] {
        let feats = format!("{stack},{}", junction("F4", r));
        check(&feats, &format!("junction r{r}"));
        let added = volume(&feats) - v0;
        let a = (1.0 - std::f64::consts::FRAC_PI_4) * r * r;
        assert!(added > a * 230.0 * 0.8 && added < a * 290.0 * 1.2, "junction r{r}: added {added:.2}, section {a:.3}");
    }
}

/// A junction round wider than the margin of the base top (here 2 mm between the boss and the base's edge) is refused with the size
/// that fits, not built into the base's rim.
#[test]
fn a_junction_round_wider_than_the_base_margin_is_refused_with_the_size_that_fits() {
    let stack = format!("{},{},{}", base(), spline("S2", FACE, &P2), ext("E3", "S2", 10.0, "add"));
    let (_, errs) = run(&format!("{stack},{}", junction("F4", 3.0)));
    assert!(errs.iter().any(|e| e.contains("blendTooLarge") && e.contains("largest radius that builds")), "{errs:?}");
}
