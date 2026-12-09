//! `sweepBody` of round bodies turned about a parallel axis (`ck_ops::sweep_turned`): every built case against a closed form
//! worked out here from the body's own dimensions (volume and area), and every other turned round body refused with its reason.
//!
//! The closed forms: a body of revolution about an axis at distance `d` from the turn axis, its slices discs of radius `R(t)`,
//! turned by `theta` fills `vol S + theta 2 d int R dt` (the body, and its section through both axes swept round: Pappus) and
//! is bounded by `area S + 2 theta d L`, `L` the half profile's length (meridian, steps, end radii). These are derived again
//! below per body from elementary geometry, not taken from the kernel.

use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, RegenResult, Tracer};
use ck_model::Part;
use std::f64::consts::PI;

#[derive(Default)]
struct Noop;
impl Tracer for Noop {
    fn begin(&mut self, _label: &str) -> usize {
        0
    }
    fn relabel(&mut self, _id: usize, _label: &str) {}
    fn end(&mut self, _id: usize) {}
}
struct Exec {
    brep: Brep,
    labels: Noop,
}
impl FeatureExec for Exec {
    fn tracer(&mut self) -> Option<&mut dyn Tracer> {
        Some(&mut self.labels)
    }
    fn face_count(&self) -> Option<usize> {
        self.brep.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.brep.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.brep.exec(s, f)
    }
}

struct Run {
    result: RegenResult,
    body: Option<ck_topo::body::Body>,
    volume: f64,
    area: f64,
}

impl Run {
    fn errors(&self) -> Vec<String> {
        self.result.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.describe())).collect()
    }
    fn code(&self) -> Option<String> {
        self.result.errors.first().map(|e| e.error.code.clone())
    }
}

fn run(features: &str) -> Run {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let result = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let mp = ex.brep.body.as_ref().map(|b| ck_topo::mass::mass_props(b));
    Run { result, body: ex.brep.body.clone(), volume: mp.as_ref().map_or(0.0, |m| m.volume), area: mp.as_ref().map_or(0.0, |m| m.area) }
}

fn close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol * b.abs().max(1.0)
}

fn swept(base: &str, motion: &str) -> Run {
    run(&format!(r#"{base},{{"type":"sweepBody","id":"F9",{motion}}}"#))
}

fn turn_z(deg: f64) -> String {
    format!(r#""rotate":{{"axis":"z","origin":[0,0,0],"angle":{deg}}}"#)
}

fn expect_built(r: &Run, want_v: f64, want_a: f64, what: &str) {
    assert!(r.errors().is_empty(), "{what}: {:?}", r.errors());
    let b = r.body.as_ref().unwrap();
    assert!(ck_check::validate(b, 1e-6).is_empty(), "{what}: invalid body");
    assert!(close(r.volume, want_v, 1e-7), "{what}: volume {} vs {want_v}", r.volume);
    assert!(close(r.area, want_a, 1e-6), "{what}: area {} vs {want_a}", r.area);
    let mut ids: Vec<String> = b.face_ids().map(|f| b.face_id_str(f)).collect();
    let n = ids.len();
    ids.sort();
    ids.dedup();
    assert_eq!(ids.len(), n, "{what}: repeated face ids {ids:?}");
}

fn expect_refused(r: &Run, why: &str) {
    assert_eq!(r.code().as_deref(), Some("sweepBodyUnsupported"), "{:?}", r.errors());
    let all = r.errors().join(" | ");
    assert!(all.contains(why), "expected the reason to mention {why:?}: {all}");
}

const BALL: &str = r#"{"type":"sphere","id":"F1","op":"add","center":[10,0,0],"radius":2}"#;

#[test]
fn a_ball_turned_about_a_parallel_axis_fills_a_partial_torus_with_round_ends() {
    // r = 2 at d = 10: the ball, plus the disc of radius 2 swept theta about the axis (theta pi r^2 d), and the surface: the
    // sphere (two halves at the two ends) plus the torus wall theta (2 pi r) d
    let (r, d) = (2.0f64, 10.0f64);
    for deg in [90.0f64, 170.0, -90.0, 270.0] {
        let th = deg.abs().to_radians();
        let v = 4.0 / 3.0 * PI * r.powi(3) + th * PI * r * r * d;
        let a = 4.0 * PI * r * r + th * 2.0 * PI * r * d;
        expect_built(&swept(BALL, &turn_z(deg)), v, a, &format!("ball {deg}"));
    }
}

#[test]
fn a_ball_turned_a_whole_revolution_is_the_torus() {
    let (r, d) = (2.0f64, 10.0f64);
    expect_built(&swept(BALL, &turn_z(360.0)), 2.0 * PI * PI * d * r * r, 4.0 * PI * PI * d * r, "ball 360");
}

/// A solid of revolution about the vertical line through (10, 0): the closed profile `pts` (sketch x = distance from that line, y = z),
/// its segments lines except `arc` (the index of a segment drawn as an arc about `centre`, counter-clockwise).
fn revolved(pts: &[(f64, f64)], arc: Option<(usize, (f64, f64))>) -> String {
    let mut points: Vec<String> = pts.iter().enumerate().map(|(i, p)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, p.0, p.1)).collect();
    points.push(r#"{"id":"a0","x":0,"y":0},{"id":"a1","x":0,"y":1}"#.into());
    let mut ents = vec![];
    for i in 0..pts.len() {
        let j = (i + 1) % pts.len();
        match arc {
            Some((k, c)) if k == i => {
                points.push(format!(r#"{{"id":"c","x":{},"y":{}}}"#, c.0, c.1));
                ents.push(format!(r#"{{"type":"arc","id":"e{i}","c":"c","p1":"p{i}","p2":"p{j}"}}"#));
            }
            _ => ents.push(format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{j}"}}"#)),
        }
    }
    ents.push(r#"{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}"#.into());
    format!(
        r#"{{"type":"plane","id":"F1","mode":"frame","origin":[10,0,0],"xDir":[1,0,0],"yDir":[0,0,1]}},
 {{"type":"sketch","id":"F2","plane":{{"kind":"feature","id":"F1"}},"points":[{}],"entities":[{}],"constraints":[]}},
 {{"type":"revolve","id":"F3","op":"add","sketch":"F2","axis":"ax","angle":360}}"#,
        points.join(","),
        ents.join(",")
    )
}

#[test]
fn a_drill_turned_about_a_parallel_axis_matches_pappus() {
    // the drill of the bench's drill-swung-partway case: a 118 degree point at z = -0.8 under a cylinder of radius 1 up to z = 3
    let k = 59f64.to_radians();
    let hc = 1.0 / k.tan();
    let zr = -0.8 + hc;
    let body = revolved(&[(0.0, -0.8), (1.0, zr), (1.0, 3.0), (0.0, 3.0)], None);
    let d = 10.0;
    let h = 3.0 - zr;
    let slant = 1.0 / k.sin();
    let vol_s = PI * hc / 3.0 + PI * h;
    let area_s = PI * slant + 2.0 * PI * h + PI;
    let int_r = hc / 2.0 + h;
    let plen = slant + h + 1.0;
    for deg in [170.0f64, -120.0, 300.0] {
        let th = deg.abs().to_radians();
        expect_built(&swept(&body, &turn_z(deg)), vol_s + th * 2.0 * d * int_r, area_s + 2.0 * th * d * plen, &format!("drill {deg}"));
    }
}

#[test]
fn a_dome_ended_mill_turned_about_a_parallel_axis_matches_pappus() {
    // the bench's domed mill: a cylinder of radius 1 up to z = 3 ended below by the cap of the sphere of radius 2 about z = 1.2
    let zr = 1.2 - 3f64.sqrt();
    let body = revolved(&[(0.0, -0.8), (1.0, zr), (1.0, 3.0), (0.0, 3.0)], Some((0, (0.0, 1.2))));
    let d = 10.0;
    let hcap = zr + 0.8; // 2 - sqrt 3
    let h = 3.0 - zr;
    let vol_s = PI * hcap * hcap * (3.0 * 2.0 - hcap) / 3.0 + PI * h;
    let area_s = 2.0 * PI * 2.0 * hcap + 2.0 * PI * h + PI;
    // int R over the cap: half the circular segment of the radius-2 circle cut sqrt 3 from its centre
    let int_r = (2.0 * PI / 3.0 - 3f64.sqrt()) / 2.0 + h;
    let plen = 2.0 * PI / 6.0 + h + 1.0;
    for deg in [170.0f64, -45.0] {
        let th = deg.abs().to_radians();
        expect_built(&swept(&body, &turn_z(deg)), vol_s + th * 2.0 * d * int_r, area_s + 2.0 * th * d * plen, &format!("domed mill {deg}"));
    }
}

/// Half the drum of radius 1 about the vertical line through (10, 0), 1 high: the half with y <= 0.
const HALF_DRUM: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"c","x":10,"y":0},{"id":"p","x":9,"y":0},{"id":"q","x":11,"y":0}],
 "entities":[{"type":"arc","id":"e1","c":"c","p1":"p","p2":"q"},{"type":"line","id":"e2","p1":"q","p2":"p"}],"constraints":[]},
 {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":1}"#;

#[test]
fn a_half_drum_turned_leading_or_trailing_with_its_flat_face() {
    // the half drum (pi / 2) and the ring sector between radii 9 and 11, 1 high, of the turn (theta (121 - 81) / 2); its surface:
    // the half drum's (two half discs, the half side, the 2 x 1 flat), the sector's floor and roof 2 theta 20 and walls theta (9 + 11)
    for deg in [30.0f64, 170.0, -30.0, -170.0, 250.0] {
        let th = deg.abs().to_radians();
        let v = PI / 2.0 + 20.0 * th;
        let a = (PI + PI + 2.0) + 40.0 * th + 20.0 * th;
        expect_built(&swept(HALF_DRUM, &turn_z(deg)), v, a, &format!("half drum {deg}"));
    }
}

fn drum_at(x: f64, r: f64, hole: Option<f64>) -> String {
    let (pts, ents) = match hole {
        None => (format!(r#"{{"id":"c","x":{x},"y":0}}"#), format!(r#"{{"type":"circle","id":"c1","c":"c","r":{r}}}"#)),
        Some(h) => (format!(r#"{{"id":"c","x":{x},"y":0}}"#), format!(r#"{{"type":"circle","id":"c1","c":"c","r":{r}}},{{"type":"circle","id":"c2","c":"c","r":{h}}}"#)),
    };
    format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{pts}],"entities":[{ents}],"constraints":[]}},
 {{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":2}}"#
    )
}

#[test]
fn a_plain_drum_turned_past_a_half_turn_is_exact() {
    // radius 1 at d = 10, 2 high, turned 200 degrees: the drum and the ring sector between 9 and 11
    let th = 200f64.to_radians();
    let v = PI * 2.0 + th * (121.0 - 81.0) / 2.0 * 2.0;
    let a = (2.0 * PI + 2.0 * PI * 2.0) + 2.0 * th * 10.0 * (1.0 + 2.0 + 1.0);
    expect_built(&swept(&drum_at(10.0, 1.0, None), &turn_z(200.0)), v, a, "drum 200");
}

#[test]
fn a_turn_that_runs_into_its_own_start_is_refused() {
    // a ball of radius 2 at d = 3 spans 2 asin(2/3) = 83.6 degrees about the axis: a turn of 300 degrees closes on its start
    let r = swept(r#"{"type":"sphere","id":"F1","op":"add","center":[3,0,0],"radius":2}"#, &turn_z(300.0));
    expect_refused(&r, "into its own start");
}

#[test]
fn a_ball_screwed_is_the_tube_about_its_helix() {
    // (built by sweep_along since the lift4 merge) the centre runs a quarter turn of radius 10 rising 3: helix length
    // L = sqrt((10 pi / 2)^2 + 3^2); the tube of radius 2 about it (curvature radius above 2, no fold) plus the ball:
    // V = pi r^2 L + 4/3 pi r^3, A = 2 pi r L + 4 pi r^2
    let r = swept(BALL, r#""rotate":{"axis":"z","origin":[0,0,0],"angle":90,"rise":3}"#);
    let l = ((10.0 * PI / 2.0).powi(2) + 9.0f64).sqrt();
    expect_built(&r, PI * 4.0 * l + 4.0 / 3.0 * PI * 8.0, 2.0 * PI * 2.0 * l + 16.0 * PI, "screwed ball");
}

#[test]
fn a_cone_tilted_to_the_turn_is_refused() {
    // a drafted drum whose axis is the y axis (the `top` sketch plane), turned about the vertical line through (20, 0)
    let cone = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"c1","c":"c","r":5}],"constraints":[]},
 {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20,"draft":10}"#;
    let r = swept(cone, r#""rotate":{"axis":"z","origin":[20,0,0],"angle":30}"#);
    expect_refused(&r, "tilted");
}

#[test]
fn a_tube_turned_about_a_parallel_axis_is_refused() {
    // a circle about the turn axis meets the tube's slice (an annulus) in two arcs: refused, not built wrong
    let r = swept(&drum_at(10.0, 1.0, Some(0.5)), &turn_z(90.0));
    expect_refused(&r, "not one disc");
}

#[test]
fn a_drum_the_turn_axis_runs_through_is_its_level_area_times_its_height() {
    // the bench's end mill: radius 3 about the vertical line through (1.5, 0), 2 high, turned 120 degrees about the z axis,
    // which runs through it (built by sweep_along::turned_across). Each level covers the same area: the disc spread by the turn,
    // int rho min(2 pi, 2 w(rho) + 2 pi / 3) drho over 0..4.5 (cos w = (rho^2 + 1.5^2 - 9) / (3 rho)), 46.62433070047186 by
    // adaptive quadrature offline (scipy, split at the kinks, error estimate 5e-13); the bench's OCCT/cadrs value for the
    // end mill case gives the same, (2000 - 1906.7513385990563) / 2.
    let r = swept(&drum_at(1.5, 3.0, None), &turn_z(120.0));
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    assert!(ck_check::validate(r.body.as_ref().unwrap(), 1e-6).is_empty());
    let want = 2.0 * 46.62433070047186;
    assert!(close(r.volume, want, 1e-8), "{} vs {want}", r.volume);
}

#[test]
fn a_ball_turned_about_a_line_through_its_centre_is_refused_as_nothing_to_sweep() {
    let r = swept(r#"{"type":"sphere","id":"F1","op":"add","center":[0,0,5],"radius":2}"#, &turn_z(90.0));
    expect_refused(&r, "about the turn axis itself");
}
