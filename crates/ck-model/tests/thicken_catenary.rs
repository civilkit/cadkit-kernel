//! A catenary revolved through a full turn and thickened came back with no error and offset layers of no area
//! (volume 186 where it is 282). The sheet `rho = 4 cosh t, z = 4 t`, `|t| <= 1`, is a minimal surface: its mean
//! curvature is zero, so a wall of thickness `w` holds `w A + c w^3` with `A = 32 pi (1 + sinh(2) / 2)`, the
//! total Gaussian curvature `G = -4 pi tanh(1)`, `c = G / 3` on one side and `G / 12` on both.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use std::f64::consts::PI;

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

fn run(angle: f64, thickness: f64, side: &str) -> (Vec<String>, Option<ck_topo::body::Body>) {
    let text = format!(
        r#"{{"format":"ck-part","version":1,"features":[{{"type":"plane","id":"F1","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,0,1]}},{{"type":"sketch","id":"F2","plane":{{"kind":"feature","id":"F1"}},"points":[{{"id":"a0","x":0,"y":0}},{{"id":"a1","x":0,"y":1}}],"entities":[{{"type":"spline","id":"e1","pts":[],"equation":{{"x":"4*cosh(t)","y":"4*t","t":[-1,1],"tol":0.00001}}}},{{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}}],"constraints":[]}},{{"type":"surfaceRevolve","id":"F3","sketch":"F2","axis":"ax","angle":{angle}}},{{"type":"thicken","id":"F4","surface":"F3","thickness":{thickness},"side":"{side}"}}]}}"#
    );
    let part = Part::parse(&text).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    (res.errors.iter().map(|e| e.error.describe()).collect(), ex.0.body.clone())
}

fn volume(angle: f64, w: f64, side: &str) -> f64 {
    let a = 32.0 * PI * (1.0 + 2f64.sinh() / 2.0);
    let g = -4.0 * PI * 1f64.tanh();
    let c = if side == "both" { g / 12.0 } else { g / 3.0 };
    (w * a + c * w * w * w) * angle / 360.0
}

fn check(angle: f64, w: f64, side: &str) {
    let (errs, body) = run(angle, w, side);
    assert!(errs.is_empty(), "{angle} {w} {side}: {errs:?}");
    let b = body.unwrap();
    assert!(ck_check::validate(&b, 1e-6).is_empty(), "{angle} {w} {side}: {:?}", ck_check::validate(&b, 1e-6));
    // the sheet is a spline within 1e-5 of the catenary, not the minimal surface itself: its mean curvature is not quite
    // zero, which moves a one-sided wall by up to 1.1e-4 (opposite ways for the two sides, so both sides together agree)
    let (got, want) = (ck_topo::mass::mass_props(&b).volume, volume(angle, w, side));
    let tol = if side == "both" { 1e-5 } else { 2e-4 };
    assert!((got - want).abs() < tol * want, "{angle} {w} {side}: volume {got} want {want}");
    // the same sheet through half a turn is built another way (fitted offset surfaces): twice it is the full turn
    if angle == 360.0 {
        let (errs, half) = run(180.0, w, side);
        assert!(errs.is_empty(), "180 {w} {side}: {errs:?}");
        let half = ck_topo::mass::mass_props(&half.unwrap()).volume;
        assert!((got - 2.0 * half).abs() < 1e-5 * got, "{w} {side}: full turn {got}, half turn {half}");
    }
}

#[test]
fn full_turn_both_sides() {
    check(360.0, 1.0, "both");
    check(360.0, 0.5, "both");
}

#[test]
fn full_turn_one_side() {
    for side in ["front", "back"] {
        check(360.0, 1.0, side);
        check(360.0, 0.5, side);
    }
}

#[test]
fn half_turn_is_unchanged() {
    check(180.0, 1.0, "both");
}

#[test]
fn past_the_waist_radius_is_refused() {
    // the waist has radius 4 and curvature radius 4: 4.5 each way passes it
    let (errs, body) = run(360.0, 9.0, "both");
    assert!(!errs.is_empty() && body.is_none(), "{errs:?}");
}
