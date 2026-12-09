//! Chamfers that take a whole face away on a ball rim: a leg that ends exactly on the axis of a flat disc (the cone to
//! the disc's centre) beside a ball, and a leg as long as a bore (the cone from the bore's far rim). Each volume is an
//! independent closed form (sector / segment of the ball minus or plus the cone), checked with validity.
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

/// (errors as `code detail`, volume, validity issues)
fn run(features: &str) -> (Vec<String>, f64, usize) {
    let text = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::parse(&text).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs = res.errors.iter().map(|e| format!("{} {}", e.error.code, ck_json::to_string(&ck_json::Json::Obj(e.error.params.clone())))).collect();
    match ex.0.body.as_ref() {
        Some(b) => (errs, ck_topo::mass::mass_props(b).volume, ck_topo::check::check(b, 1e-6).len()),
        None => (errs, 0.0, 0),
    }
}

fn exact(features: &str, want: f64) {
    let (errs, v, issues) = run(features);
    assert!(errs.is_empty(), "{errs:?}");
    assert_eq!(issues, 0);
    assert!((v - want).abs() < 1e-6 * want, "volume {v} vs {want}");
}

const HEMI: &str = r#"{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]},
{"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "r", "x": 5, "y": 0}, {"id": "t", "x": 0, "y": 5}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "o", "p2": "r"}, {"type": "arc", "id": "e2", "c": "o", "p1": "r", "p2": "t"}, {"type": "line", "id": "e3", "p1": "t", "p2": "o"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []},
{"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 360}"#;

#[test]
fn hemisphere_rim_chamfered_to_its_centre_is_a_spherical_sector() {
    // sector 2 pi R^3 (1 - cos a) / 3, R = 5, cos a = 3 sqrt(11) / 50
    let want = 250.0 * PI * (1.0 - 3.0 * 11f64.sqrt() / 50.0) / 3.0;
    exact(&format!(r#"{HEMI},
{{"type": "chamfer", "id": "F4", "chamferType": "distances", "edges": [{{"faces": ["F3.S.e1", "F3.S.e2"], "at": [5, 0, 0]}}], "distance": 5, "distance2": 1}}"#), want);
}

#[test]
fn hemisphere_chamfer_past_the_centre_is_still_refused() {
    let (errs, _, _) = run(&format!(r#"{HEMI},
{{"type": "chamfer", "id": "F4", "chamferType": "distances", "edges": [{{"faces": ["F3.S.e1", "F3.S.e2"], "at": [5, 0, 0]}}], "distance": 5.5, "distance2": 1}}"#));
    assert_eq!(errs.len(), 1);
    assert!(errs[0].starts_with("blendOverflow"), "{}", errs[0]);
}

#[test]
fn ball_segment_rim_chamfered_to_its_centre() {
    // the ball below z1 under the cone from (rho1, z1) up to the apex (0, 3)
    let (rho1, z1) = (98.0 / 25.0 + 9.0 * 11f64.sqrt() / 50.0, 147.0 / 50.0 - 6.0 * 11f64.sqrt() / 25.0);
    let want = PI * (25.0 * (z1 + 5.0) - (z1.powi(3) + 125.0) / 3.0) + PI * rho1 * rho1 * (3.0 - z1) / 3.0;
    exact(
        r#"{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]},
{"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "s", "x": 0, "y": -5}, {"id": "r", "x": 4, "y": 3}, {"id": "t", "x": 0, "y": 3}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "arc", "id": "e1", "c": "o", "p1": "s", "p2": "r"}, {"type": "line", "id": "e2", "p1": "r", "p2": "t"}, {"type": "line", "id": "e3", "p1": "t", "p2": "s"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []},
{"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 360},
{"type": "chamfer", "id": "F4", "chamferType": "distances", "edges": [{"faces": ["F3.S.e2", "F3.S.e1"], "at": [4, 0, 3]}], "distance": 4, "distance2": 1}"#,
        want,
    );
}

#[test]
fn bored_ball_rim_chamfered_through_its_bore() {
    // the ball between z = -sqrt(21) and z1, less the frustum from the lower rim (2, -sqrt21) to the circle (rho1, z1)
    let (rho1, z1) = (49.0 / 25.0 + 3.0 * 231f64.sqrt() / 50.0, 49.0 * 21f64.sqrt() / 50.0 - 3.0 * 11f64.sqrt() / 25.0);
    let h = z1 + 21f64.sqrt();
    let want = PI * (25.0 * h - (z1.powi(3) + 21.0 * 21f64.sqrt()) / 3.0) - PI * h * (4.0 + 2.0 * rho1 + rho1 * rho1) / 3.0;
    exact(
        r#"{"type": "sphere", "id": "F1", "op": "add", "center": [0, 0, 0], "radius": 5},
{"type": "plane", "id": "F2", "mode": "frame", "origin": [0, 0, -6], "xDir": [1, 0, 0], "yDir": [0, 1, 0]},
{"type": "sketch", "id": "F3", "plane": {"kind": "feature", "id": "F2"}, "points": [{"id": "c0", "x": 0, "y": 0}], "entities": [{"type": "circle", "id": "e1", "c": "c0", "r": 2}], "constraints": []},
{"type": "extrude", "id": "F4", "op": "cut", "sketch": "F3", "end": "blind", "depth": 12, "flip": true},
{"type": "chamfer", "id": "F5", "chamferType": "distances", "edges": [{"faces": ["F4.S.e1", "F1.S.e1"], "at": [2, 0, 4.58257569495584]}], "distance": 9.16515138991168, "distance2": 1}"#,
        want,
    );
}

#[test]
fn elliptic_section_round_of_a_cylinder_rim() {
    // a = 1 across the top, b = 3 down the side: the section's area a b (1 - pi/4), its moment about the side a^2 b (5/6 - pi/4)
    let (a, b3) = (1.0, 3.0);
    let want = 250.0 * PI - 2.0 * PI * (5.0 * a * b3 * (1.0 - PI / 4.0) - a * a * b3 * (5.0 / 6.0 - PI / 4.0));
    exact(
        r#"{"type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "c0", "x": 0, "y": 0}], "entities": [{"type": "circle", "id": "e1", "c": "c0", "r": 5}], "constraints": []},
{"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 10},
{"type": "fillet", "id": "F3", "radius": 1, "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [5, 0, 10]}], "filletType": "distances", "distance": 1, "distance2": 3}"#,
        want,
    );
}

#[test]
fn knife_edge_of_five_degrees_rounded() {
    // 6 (50 tan b - r^2 (cot(b/2) - (pi - b)/2)), b = 5 degrees, r = 0.1: the ball touches each face r cot(b/2) back from the edge
    let (b5, r) = (5f64.to_radians(), 0.1);
    let want = 6.0 * (50.0 * b5.tan() - r * r * ((0.5 * b5).tan().recip() - (PI - b5) / 2.0));
    exact(
        r#"{"type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "p0", "x": 0, "y": 0}, {"id": "p1", "x": 10, "y": 0}, {"id": "p2", "x": 10, "y": 0.8748866352592399}], "entities": [{"type": "line", "id": "e1", "p1": "p0", "p2": "p1"}, {"type": "line", "id": "e2", "p1": "p1", "p2": "p2"}, {"type": "line", "id": "e3", "p1": "p2", "p2": "p0"}], "constraints": []},
{"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 6},
{"type": "fillet", "id": "F3", "radius": 0.1, "edges": [{"faces": ["F2.S.e1", "F2.S.e3"], "at": [0, 0, 3]}]}"#,
        want,
    );
}

#[test]
fn nurbs_cylinder_rim_rounded() {
    // Pappus: pi R^2 h - 2 pi (R - d) (1 - pi/4) r^2, d = r (10 - 3 pi) / (12 - 3 pi), R = 5, h = 10, r = 1
    let d = (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI);
    let want = PI * 25.0 * 10.0 - 2.0 * PI * (5.0 - d) * (1.0 - PI / 4.0);
    exact(
        r#"{"type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "q0", "x": 5, "y": 0}, {"id": "q1", "x": 5, "y": 5}, {"id": "q2", "x": 0, "y": 5}, {"id": "q3", "x": -5, "y": 5}, {"id": "q4", "x": -5, "y": 0}, {"id": "q5", "x": -5, "y": -5}, {"id": "q6", "x": 0, "y": -5}, {"id": "q7", "x": 5, "y": -5}], "entities": [{"type": "cvspline", "id": "e1", "pts": ["q0", "q1", "q2", "q3", "q4", "q5", "q6", "q7", "q0"], "degree": 2, "knots": [0, 0, 0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1, 1, 1], "weights": [1, 0.7071067811865476, 1, 0.7071067811865476, 1, 0.7071067811865476, 1, 0.7071067811865476, 1]}], "constraints": []},
{"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 10},
{"type": "fillet", "id": "F3", "radius": 1, "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [0, 5, 10]}]}"#,
        want,
    );
}

/// Perimeter of the ellipse with semi-axes a, b (a periodic integrand: the midpoint rule converges geometrically).
fn perimeter(a: f64, b: f64) -> f64 {
    let n = 20000;
    (0..n).map(|k| {
        let t = 2.0 * PI * (k as f64 + 0.5) / n as f64;
        (a * a * t.sin().powi(2) + b * b * t.cos().powi(2)).sqrt()
    }).sum::<f64>() * 2.0 * PI / n as f64
}

const ELL_CYL: &str = r#"{"type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "c", "x": 0, "y": 0}, {"id": "p", "x": 10, "y": 0}], "entities": [{"type": "ellipse", "id": "e1", "c": "c", "p": "p", "r": 6}], "constraints": []},
{"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 8}"#;

const ELL_HOLE: &str = r#"{"type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "p0", "x": -15, "y": -10}, {"id": "p1", "x": 15, "y": -10}, {"id": "p2", "x": 15, "y": 10}, {"id": "p3", "x": -15, "y": 10}], "entities": [{"type": "line", "id": "e1", "p1": "p0", "p2": "p1"}, {"type": "line", "id": "e2", "p1": "p1", "p2": "p2"}, {"type": "line", "id": "e3", "p1": "p2", "p2": "p3"}, {"type": "line", "id": "e4", "p1": "p3", "p2": "p0"}], "constraints": []},
{"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 4},
{"type": "plane", "id": "F3", "mode": "frame", "origin": [0, 0, -1], "xDir": [1, 0, 0], "yDir": [0, 1, 0]},
{"type": "sketch", "id": "F4", "plane": {"kind": "feature", "id": "F3"}, "points": [{"id": "c", "x": 0, "y": 0}, {"id": "p", "x": 6, "y": 0}], "entities": [{"type": "ellipse", "id": "e1", "c": "c", "p": "p", "r": 3}], "constraints": []},
{"type": "extrude", "id": "F5", "op": "cut", "sketch": "F4", "end": "blind", "depth": 6, "flip": true}"#;

#[test]
fn elliptic_cylinder_rim_chamfer_by_pappus() {
    let (d, l) = (2.0, perimeter(10.0, 6.0));
    let want = 480.0 * PI - (d * d * l / 2.0 - 2.0 * PI * d.powi(3) / 6.0);
    exact(&format!(r#"{ELL_CYL},
{{"type": "chamfer", "id": "F3", "chamferType": "equal", "edges": [{{"faces": ["F2.C1", "F2.S.e1"], "at": [10, 0, 8]}}], "distance": 2}}"#), want);
}

#[test]
fn elliptic_cylinder_rim_fillet_by_pappus() {
    let (r, l) = (2.0, perimeter(10.0, 6.0));
    let want = 480.0 * PI - ((1.0 - PI / 4.0) * r * r * l - 2.0 * PI * (5.0 / 6.0 - PI / 4.0) * r.powi(3));
    exact(&format!(r#"{ELL_CYL},
{{"type": "fillet", "id": "F3", "radius": 2, "edges": [{{"faces": ["F2.C1", "F2.S.e1"], "at": [10, 0, 8]}}]}}"#), want);
}

#[test]
fn elliptic_hole_rim_chamfer_by_pappus() {
    let (d, l) = (1.0, perimeter(6.0, 3.0));
    let want = 2400.0 - 72.0 * PI - (d * d * l / 2.0 + 2.0 * PI * d.powi(3) / 6.0);
    exact(&format!(r#"{ELL_HOLE},
{{"type": "chamfer", "id": "F6", "chamferType": "equal", "edges": [{{"faces": ["F2.C1", "F5.S.e1"], "at": [6, 0, 4]}}], "distance": 1}}"#), want);
}

#[test]
fn elliptic_hole_rim_fillet_by_pappus() {
    let (r, l) = (1.0, perimeter(6.0, 3.0));
    let want = 2400.0 - 72.0 * PI - ((1.0 - PI / 4.0) * r * r * l + 2.0 * PI * (5.0 / 6.0 - PI / 4.0) * r.powi(3));
    exact(&format!(r#"{ELL_HOLE},
{{"type": "fillet", "id": "F6", "radius": 1, "edges": [{{"faces": ["F2.C1", "F5.S.e1"], "at": [6, 0, 4]}}]}}"#), want);
}

#[test]
fn elliptic_chamfer_past_the_bend_is_refused() {
    // least radius of curvature of the 10 x 6 ellipse is 3.6: a chamfer of 3.7 would fold
    let (errs, _, _) = run(&format!(r#"{ELL_CYL},
{{"type": "chamfer", "id": "F3", "chamferType": "equal", "edges": [{{"faces": ["F2.C1", "F2.S.e1"], "at": [10, 0, 8]}}], "distance": 3.7}}"#));
    assert_eq!(errs.len(), 1, "{errs:?}");
}

#[test]
#[ignore]
fn probe() {
    for n in std::env::var("PROBE").unwrap().split(',') {
        let p = format!("{}/{n}.ckpart", std::env::var("PROBE_DIR").unwrap());
        let text = std::fs::read_to_string(&p).unwrap();
        let part = Part::parse(&text).unwrap();
        let mut ex = Exec(Brep::new());
        let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
        for e in &res.errors { println!("{n}: ERR {} {}", e.error.code, ck_json::to_string(&ck_json::Json::Obj(e.error.params.clone()))); }
        if let Some(b) = ex.0.body.as_ref() {
            let mp = ck_topo::mass::mass_props(b);
            println!("{n}: vol {:.9} chk {}", mp.volume, ck_topo::check::check(b, 1e-6).len());
        }
    }
}
