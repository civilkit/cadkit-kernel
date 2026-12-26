//! Booleans whose surfaces touch at a node (two branches of the intersection crossing where both are tangent), against the
//! closed forms of the benchmark corpus cases: a tube tangent to a bigger one, Viviani's curve, balls whose circles meet.
//! The documents are the cases' own. Each asserts the exact volume and a valid body, or a named refusal, never a wrong solid.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, Tracer};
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

/// (errors, volume, area, validity issues) of the part the document builds.
fn run(src: &str) -> (Vec<String>, f64, f64, usize) {
    let part = Part::from_json(&ck_json::parse(src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errors = r.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect();
    let b = ex.brep.body.as_ref().unwrap();
    let m = ck_topo::mass::mass_props(b);
    (errors, m.volume, m.area, ck_topo::check::check(b, 1e-6).len())
}

/// The part must build with no error, be valid, and have the closed-form volume and area.
fn exact(src: &str, volume: f64, area: f64, rel: f64) {
    let (errors, v, a, issues) = run(src);
    assert!(errors.is_empty(), "{errors:?}");
    assert_eq!(issues, 0, "the body is invalid");
    assert!((v - volume).abs() <= rel * volume, "volume {v}, want {volume}");
    assert!((a - area).abs() <= rel * area, "area {a}, want {area}");
}

#[test]
fn tee_common() {
    let (volume, area) = {
    let l = (6f64.sqrt() / 2.0).asinh();
    (96.0 * 15f64.sqrt() - 128.0 * l, 64.0 * 15f64.sqrt() - 32.0 * l)
    };
    exact(r#"{"format":"ck-part","version":1,"features":[{"type":"plane","id":"F1","mode":"frame","origin":[-15,0,0],"xDir":[0,1,0],"yDir":[0,0,1]},{"type":"sketch","id":"F2","plane":{"kind":"feature","id":"F1"},"points":[{"id":"c0","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c0","r":5}],"constraints":[]},{"type":"extrude","id":"F3","op":"newBody","sketch":"F2","end":"blind","depth":30,"body":"A"},{"type":"plane","id":"F4","mode":"frame","origin":[0,-15,2],"xDir":[1,0,0],"yDir":[0,0,-1]},{"type":"sketch","id":"F5","plane":{"kind":"feature","id":"F4"},"points":[{"id":"c0","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c0","r":3}],"constraints":[]},{"type":"extrude","id":"F6","op":"newBody","sketch":"F5","end":"blind","depth":30,"body":"B"},{"type":"combine","id":"F7","op":"intersect","target":{"body":"A"},"tools":[{"body":"B"}]}]}"#, volume, area, 1e-5);
}

#[test]
fn tee_union() {
    let (volume, area) = {
    let l = (6f64.sqrt() / 2.0).asinh();
    (1020.0 * PI - 96.0 * 15f64.sqrt() + 128.0 * l, 548.0 * PI - 64.0 * 15f64.sqrt() + 32.0 * l)
    };
    exact(r#"{"format":"ck-part","version":1,"features":[{"type":"plane","id":"F1","mode":"frame","origin":[-15,0,0],"xDir":[0,1,0],"yDir":[0,0,1]},{"type":"sketch","id":"F2","plane":{"kind":"feature","id":"F1"},"points":[{"id":"c0","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c0","r":5}],"constraints":[]},{"type":"extrude","id":"F3","op":"add","sketch":"F2","end":"blind","depth":30},{"type":"plane","id":"F4","mode":"frame","origin":[0,-15,2],"xDir":[1,0,0],"yDir":[0,0,-1]},{"type":"sketch","id":"F5","plane":{"kind":"feature","id":"F4"},"points":[{"id":"c0","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c0","r":3}],"constraints":[]},{"type":"extrude","id":"F6","op":"add","sketch":"F5","end":"blind","depth":30}]}"#, volume, area, 1e-5);
}

#[test]
fn viviani_common() {
    let (volume, area) = {
    (2000.0 * PI / 3.0 - 8000.0 / 9.0, 200.0 * PI)
    };
    exact(r#"{"format":"ck-part","version":1,"features":[{"type":"sphere","id":"F1","op":"newBody","center":[0,0,0],"radius":10,"body":"A"},{"type":"plane","id":"F2","mode":"frame","origin":[5,0,-12],"xDir":[1,0,0],"yDir":[0,1,0]},{"type":"sketch","id":"F3","plane":{"kind":"feature","id":"F2"},"points":[{"id":"c0","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c0","r":5}],"constraints":[]},{"type":"extrude","id":"F4","op":"newBody","sketch":"F3","end":"blind","depth":24,"body":"B"},{"type":"combine","id":"F5","op":"intersect","target":{"body":"A"},"tools":[{"body":"B"}]}]}"#, volume, area, 1e-5);
}

#[test]
fn viviani_cut() {
    let (volume, area) = {
    (2000.0 * PI / 3.0 + 8000.0 / 9.0, 200.0 * PI + 800.0)
    };
    exact(r#"{"format":"ck-part","version":1,"features":[{"type":"sphere","id":"F1","op":"add","center":[0,0,0],"radius":10},{"type":"plane","id":"F2","mode":"frame","origin":[5,0,-12],"xDir":[1,0,0],"yDir":[0,1,0]},{"type":"sketch","id":"F3","plane":{"kind":"feature","id":"F2"},"points":[{"id":"c0","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c0","r":5}],"constraints":[]},{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"blind","depth":24,"flip":true}]}"#, volume, area, 1e-5);
}

#[test]
fn viviani_union() {
    let (volume, area) = {
    (3800.0 * PI / 3.0 + 8000.0 / 9.0, 490.0 * PI)
    };
    exact(r#"{"format":"ck-part","version":1,"features":[{"type":"sphere","id":"F1","op":"add","center":[0,0,0],"radius":10},{"type":"plane","id":"F2","mode":"frame","origin":[5,0,-12],"xDir":[1,0,0],"yDir":[0,1,0]},{"type":"sketch","id":"F3","plane":{"kind":"feature","id":"F2"},"points":[{"id":"c0","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c0","r":5}],"constraints":[]},{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"blind","depth":24}]}"#, volume, area, 1e-5);
}

/// Two balls of radius `r` (default sphere feature: poles along y) whose centres are `d` apart along a line `deg` degrees
/// off the poles' axis: the lens circle encloses a pole of each ball when the angle is under asin(d / 2r) complement.
fn two_balls(r: f64, d: f64, deg: f64) -> String {
    let a = deg.to_radians();
    let (x, y) = (d * a.sin(), d * a.cos());
    format!(
        r#"{{"format":"ck-part","version":1,"features":[
{{"type":"sphere","id":"F1","op":"add","center":[0,0,0],"radius":{r}}},
{{"type":"sphere","id":"F2","op":"add","center":[{x},{y},0],"radius":{r}}}]}}"#
    )
}

/// Volume of two balls of radius `r`, centres `d` apart, united: 2 V - lens, lens = pi (4r + d)(2r - d)^2 / 12.
fn two_balls_union(r: f64, d: f64) -> f64 {
    2.0 * 4.0 / 3.0 * PI * r * r * r - PI * (4.0 * r + d) * (2.0 * r - d) * (2.0 * r - d) / 12.0
}

#[test]
fn balls_whose_lens_circle_encloses_a_pole() {
    let (r, d) = (3.0, 5.176380902050415);
    let mut bad = vec![];
    for deg in (0..=90).step_by(5) {
        let (errors, v, _, issues) = run(&two_balls(r, d, deg as f64));
        let want = two_balls_union(r, d);
        if !errors.is_empty() || issues != 0 || (v - want).abs() > 1e-6 * want {
            bad.push(format!("{deg} deg: {errors:?} issues {issues} volume {v} want {want}"));
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

/// Balls of radius 3 on the circle of radius 10 about z, centres at 30 degree steps `from..=to`, united in order.
fn ring(from: usize, to: usize) -> String {
    let balls: Vec<String> = (from..=to)
        .enumerate()
        .map(|(i, k)| {
            let a = (30.0 * k as f64).to_radians();
            format!(r#"{{"type":"sphere","id":"F{}","op":"add","center":[{},{},0],"radius":3}}"#, i + 1, 10.0 * a.cos(), 10.0 * a.sin())
        })
        .collect();
    format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, balls.join(","))
}

/// The volume of `n` balls of radius 3 in a chain, neighbours `d` apart overlapping in lenses, none else meeting.
fn chain_volume(n: usize) -> f64 {
    let (r, d) = (3.0, 20.0 * (15f64).to_radians().sin());
    let lens = PI * (4.0 * r + d) * (2.0 * r - d) * (2.0 * r - d) / 12.0;
    n as f64 * 4.0 / 3.0 * PI * r * r * r - (n as f64 - 1.0) * lens
}

#[test]
fn chains_of_overlapping_balls_along_a_ring() {
    let mut bad = vec![];
    for (from, to) in [(5, 7), (6, 7), (4, 7), (0, 6), (0, 7), (1, 8), (0, 11)] {
        let (errors, v, _, issues) = run(&ring(from, to));
        let n = to - from + 1;
        let want = if to - from == 11 { 12.0 * 4.0 / 3.0 * PI * 27.0 - 12.0 * PI * (12.0 + 20.0 * (15f64).to_radians().sin()) * (6.0 - 20.0 * (15f64).to_radians().sin()).powi(2) / 12.0 } else { chain_volume(n) };
        if !errors.is_empty() || issues != 0 || (v - want).abs() > 1e-6 * want {
            bad.push(format!("balls {from}..={to}: {errors:?} issues {issues} volume {v} want {want}"));
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}


/// Two spherical sectors sharing an apex (half angle 45 degrees, radius 10 k, axes 60 degrees apart), intersected: the cones meet
/// in two rays from the apex. Solid angle of the lens: pi - 2 sqrt2 psi, psi = acos(1/sqrt3); volume R^3 omega / 3,
/// area R^2 (pi - sqrt2 psi).
fn sectors(src: &str, k: f64) {
    let psi = (1.0 / 3f64.sqrt()).acos();
    let omega = PI - 2.0 * 2f64.sqrt() * psi;
    let r = 10.0 * k;
    exact(src, r.powi(3) * omega / 3.0, r * r * (PI - 2f64.sqrt() * psi), 1e-5);
}

#[test]
fn sectors_sharing_an_apex() {
    sectors(r#"{"format":"ck-part","version":1,"features":[{"type":"plane","id":"F1","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,0,1]},{"type":"sketch","id":"F2","plane":{"kind":"feature","id":"F1"},"points":[{"id":"o","x":0,"y":0},{"id":"q","x":7.071067811865475,"y":7.071067811865475},{"id":"t","x":0,"y":10},{"id":"a0","x":0,"y":0},{"id":"a1","x":0,"y":1}],"entities":[{"type":"line","id":"e1","p1":"o","p2":"q"},{"type":"arc","id":"e2","c":"o","p1":"q","p2":"t"},{"type":"line","id":"e3","p1":"t","p2":"o"},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},{"type":"revolve","id":"F3","op":"newBody","sketch":"F2","axis":"ax","angle":360,"body":"A"},{"type":"plane","id":"F4","mode":"frame","origin":[0,0,0],"xDir":[0.4999999999999998,0,-0.8660254037844389],"yDir":[0.8660254037844387,0,0.5000000000000001]},{"type":"sketch","id":"F5","plane":{"kind":"feature","id":"F4"},"points":[{"id":"o","x":0,"y":0},{"id":"q","x":7.071067811865475,"y":7.071067811865475},{"id":"t","x":0,"y":10},{"id":"a0","x":0,"y":0},{"id":"a1","x":0,"y":1}],"entities":[{"type":"line","id":"e1","p1":"o","p2":"q"},{"type":"arc","id":"e2","c":"o","p1":"q","p2":"t"},{"type":"line","id":"e3","p1":"t","p2":"o"},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},{"type":"revolve","id":"F6","op":"newBody","sketch":"F5","axis":"ax","angle":360,"body":"B"},{"type":"combine","id":"F7","op":"intersect","target":{"body":"A"},"tools":[{"body":"B"}]}]}"#, 1.0);
}

#[test]
fn sectors_sharing_an_apex_ten_times_larger() {
    sectors(r#"{"format":"ck-part","version":1,"features":[{"type":"plane","id":"F1","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,0,1]},{"type":"sketch","id":"F2","plane":{"kind":"feature","id":"F1"},"points":[{"id":"o","x":0,"y":0},{"id":"q","x":70.71067811865474,"y":70.71067811865474},{"id":"t","x":0,"y":100},{"id":"a0","x":0,"y":0},{"id":"a1","x":0,"y":1}],"entities":[{"type":"line","id":"e1","p1":"o","p2":"q"},{"type":"arc","id":"e2","c":"o","p1":"q","p2":"t"},{"type":"line","id":"e3","p1":"t","p2":"o"},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},{"type":"revolve","id":"F3","op":"newBody","sketch":"F2","axis":"ax","angle":360,"body":"A"},{"type":"plane","id":"F4","mode":"frame","origin":[0,0,0],"xDir":[0.4999999999999998,0,-0.8660254037844389],"yDir":[0.8660254037844387,0,0.5000000000000001]},{"type":"sketch","id":"F5","plane":{"kind":"feature","id":"F4"},"points":[{"id":"o","x":0,"y":0},{"id":"q","x":70.71067811865474,"y":70.71067811865474},{"id":"t","x":0,"y":100},{"id":"a0","x":0,"y":0},{"id":"a1","x":0,"y":1}],"entities":[{"type":"line","id":"e1","p1":"o","p2":"q"},{"type":"arc","id":"e2","c":"o","p1":"q","p2":"t"},{"type":"line","id":"e3","p1":"t","p2":"o"},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},{"type":"revolve","id":"F6","op":"newBody","sketch":"F5","axis":"ax","angle":360,"body":"B"},{"type":"combine","id":"F7","op":"intersect","target":{"body":"A"},"tools":[{"body":"B"}]}]}"#, 10.0);
}

/// The chain of three balls (radii 5, 4, 3) halved by the plane through their centres: the plane holds every ball's poles,
/// so each sphere is cut along a great circle through both poles. Bench values (the `.md` of boolean/chain-of-three-balls-halved).
#[test]
fn chain_of_three_balls_halved() {
    exact(r#"{"format":"ck-part","version":1,"features":[{"type":"sphere","id":"F1","op":"add","center":[0,0,0],"radius":5},{"type":"sphere","id":"F2","op":"add","center":[7,0,0],"radius":4},{"type":"sphere","id":"F3","op":"add","center":[10,4,0],"radius":3},{"type":"plane","id":"F4","mode":"frame","origin":[0,0,-20],"xDir":[1,0,0],"yDir":[0,1,0]},{"type":"sketch","id":"F5","plane":{"kind":"feature","id":"F4"},"points":[{"id":"p0","x":-20,"y":-20},{"id":"p1","x":20,"y":-20},{"id":"p2","x":20,"y":20},{"id":"p3","x":-20,"y":20}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"}],"constraints":[]},{"type":"extrude","id":"F6","op":"cut","sketch":"F5","end":"blind","depth":20,"flip":true}]}"#, 429.8895547312204, 407.7455565115006, 1e-5);
}

/// Two half balls of one ball, overlapping on a quarter of the sphere (coincident sphere faces with different poles):
/// three quarters of the ball. Bench values of tangent/half-balls-overlapping.
#[test]
fn half_balls_of_one_ball_overlapping() {
    exact(r#"{"format":"ck-part","version":1,"features":[{"type":"plane","id":"F1","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,0,1]},{"type":"sketch","id":"F2","plane":{"kind":"feature","id":"F1"},"points":[{"id":"o","x":0,"y":0},{"id":"r","x":5,"y":0},{"id":"t","x":0,"y":5},{"id":"a0","x":0,"y":0},{"id":"a1","x":0,"y":1}],"entities":[{"type":"line","id":"e1","p1":"o","p2":"r"},{"type":"arc","id":"e2","c":"o","p1":"r","p2":"t"},{"type":"line","id":"e3","p1":"t","p2":"o"},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},{"type":"revolve","id":"F3","op":"add","sketch":"F2","axis":"ax","angle":360},{"type":"plane","id":"F4","mode":"frame","origin":[0,0,0],"xDir":[0,0,1],"yDir":[1,0,0]},{"type":"sketch","id":"F5","plane":{"kind":"feature","id":"F4"},"points":[{"id":"o","x":0,"y":0},{"id":"r","x":5,"y":0},{"id":"t","x":0,"y":5},{"id":"a0","x":0,"y":0},{"id":"a1","x":0,"y":1}],"entities":[{"type":"line","id":"e1","p1":"o","p2":"r"},{"type":"arc","id":"e2","c":"o","p1":"r","p2":"t"},{"type":"line","id":"e3","p1":"t","p2":"o"},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},{"type":"revolve","id":"F6","op":"add","sketch":"F5","axis":"ax","angle":360}]}"#, 392.69908169872415, 314.159_265_358_979_3, 1e-5);
}

/// The Reuleaux tetrahedron: four balls of radius 10 whose centres are the corners of a regular tetrahedron of edge 10,
/// intersected; each ball's surface passes through the other three centres, so the circles of three balls meet at the
/// poles of the lens faces. Bench values of boolean/reuleaux-tetrahedron.
#[test]
fn reuleaux_tetrahedron() {
    exact(r#"{"format":"ck-part","version":1,"features":[{"type":"sphere","id":"F1","op":"newBody","center":[0,0,0],"radius":10,"body":"A"},{"type":"sphere","id":"F2","op":"newBody","center":[10,0,0],"radius":10,"body":"B"},{"type":"sphere","id":"F3","op":"newBody","center":[5,8.660254037844386,0],"radius":10,"body":"C"},{"type":"sphere","id":"F4","op":"newBody","center":[5,2.8867513459481287,8.16496580927726],"radius":10,"body":"D"},{"type":"combine","id":"F5","op":"intersect","target":{"body":"A"},"tools":[{"body":"B"},{"body":"C"},{"body":"D"}]}]}"#, 422.1577331158267, 297.5471716584401, 1e-5);
}

/// A torus cut by the plane tangent to it along its two Villarceau circles, at ten thousand times the size (radius 5e4, tube 3e4): the quartic of a ray through the torus lost roots at that size, and the interior points of the cut were classified outside. Bench values of scale/villarceau-half-torus-ten-thousand-times-larger.
#[test]
fn villarceau_half_torus_ten_thousand_times_larger() {
    exact(r#"{"format":"ck-part","version":1,"features":[{"type":"plane","id":"F1","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,0,1]},{"type":"sketch","id":"F2","plane":{"kind":"feature","id":"F1"},"points":[{"id":"c0","x":50000,"y":0},{"id":"a0","x":0,"y":-1},{"id":"a1","x":0,"y":1}],"entities":[{"type":"circle","id":"e1","c":"c0","r":30000},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},{"type":"revolve","id":"F3","op":"add","sketch":"F2","axis":"ax","angle":360},{"type":"plane","id":"F4","mode":"frame","origin":[0,0,0],"xDir":[0.8,0,0.6],"yDir":[0,1,0]},{"type":"sketch","id":"F5","plane":{"kind":"feature","id":"F4"},"points":[{"id":"p0","x":-200000,"y":-200000},{"id":"p1","x":200000,"y":-200000},{"id":"p2","x":200000,"y":200000},{"id":"p3","x":-200000,"y":200000}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"}],"constraints":[]},{"type":"extrude","id":"F6","op":"cut","sketch":"F5","end":"blind","depth":200000,"flip":true}]}"#, 444132198049021.1, 40843824291.2009, 1e-5);
}

/// The same cut at unit scale (torus 5, tube 3). Bench values of tangent/villarceau-half-torus.
#[test]
fn villarceau_half_torus() {
    exact(r#"{"format":"ck-part","version":1,"features":[{"type":"plane","id":"F1","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,0,1]},{"type":"sketch","id":"F2","plane":{"kind":"feature","id":"F1"},"points":[{"id":"c0","x":5,"y":0},{"id":"a0","x":0,"y":-1},{"id":"a1","x":0,"y":1}],"entities":[{"type":"circle","id":"e1","c":"c0","r":3},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},{"type":"revolve","id":"F3","op":"add","sketch":"F2","axis":"ax","angle":360},{"type":"plane","id":"F4","mode":"frame","origin":[0,0,0],"xDir":[0.8,0,0.6],"yDir":[0,1,0]},{"type":"sketch","id":"F5","plane":{"kind":"feature","id":"F4"},"points":[{"id":"p0","x":-20,"y":-20},{"id":"p1","x":20,"y":-20},{"id":"p2","x":20,"y":20},{"id":"p3","x":-20,"y":20}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"}],"constraints":[]},{"type":"extrude","id":"F6","op":"cut","sketch":"F5","end":"blind","depth":20,"flip":true}]}"#, 444.13219804902116, 408.4382429120092, 1e-5);
}
