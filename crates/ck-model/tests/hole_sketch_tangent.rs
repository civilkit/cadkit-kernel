//! A countersunk `hole` drilled from a sketch plane that touches a curved face at one line (a plane tangent to a cylinder) must
//! remove the same material as the same hole drilled from a plane a hair away: the tool's top disc may not sit exactly on the
//! crest (a tangent contact the boolean cannot close), so the sketch route lifts the tool like the placed-on-face route does.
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

fn volume(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

/// A ring (inner R 988, outer R 1000 + eps, height 90) and a sketch plane at x = 1000 with one point; `hole` is the feature
/// after it (empty for the bare ring).
fn ring(eps: f64, hole: &str) -> String {
    let outer = 1000.0 + eps;
    format!(
        r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"top"}},"constraints":[],"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{outer}}},{{"type":"circle","id":"e2","c":"c","r":988}}]}},
{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":90}},
{{"type":"plane","id":"P1","mode":"offset","base":{{"kind":"std","id":"right"}},"offset":1000}},
{{"type":"sketch","id":"S2","plane":{{"kind":"feature","id":"P1"}},"constraints":[],"points":[{{"id":"h","x":0,"y":45}}],"entities":[{{"type":"point","id":"e1","p":"h"}}]}}{hole}"#
    )
}

const CSINK: &str = r#",{"type":"hole","id":"H1","sketch":"S2","standard":"iso","size":"M6","fit":"normal","kind":"countersink","end":"through","cskDiameter":12.4,"cskAngle":90}"#;

fn removed(eps: f64) -> f64 {
    let (bare, e0) = run(&ring(eps, ""));
    assert!(e0.is_empty(), "{e0:?}");
    let (drilled, e1) = run(&ring(eps, CSINK));
    assert!(e1.is_empty(), "{e1:?}");
    volume(&bare.unwrap()) - volume(&drilled.unwrap())
}

#[test]
fn countersink_from_a_plane_tangent_to_a_cylinder_removes_the_same_volume() {
    // a plane 0.1 micron outside the wall is already clear of the crest: the reference (the wall is thicker by that much, a
    // few thousandths of a cubic millimetre)
    let reference = removed(1e-4);
    for eps in [0.0, 1e-8, 4e-7, 7e-7, 1.1e-6, 2e-6] {
        let r = removed(eps);
        assert!((r - reference).abs() < 0.05, "eps {eps}: removed {r}, reference {reference}");
    }
}
