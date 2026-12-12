//! `offsetBody` and the closed `shell` of a turned body (every face a plane across the axis or a surface of revolution about
//! it) where the face-by-face offset cannot be built: a corner that becomes a sphere about an apex or a pole, a round or a
//! hole that the offset closes up. The result is the revolve of the offset of the body's half-section (exact: the nearest
//! point of a turned body lies in the same half-plane through the axis). Checked against closed forms: Pappus where the
//! section is short to write down, otherwise the benchmark corpus case's closed form.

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
}

impl Run {
    fn errors(&self) -> Vec<String> {
        self.result.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.describe())).collect()
    }
    fn volume(&self) -> f64 {
        ck_topo::mass::mass_props(self.body.as_ref().unwrap()).volume
    }
    fn area(&self) -> f64 {
        ck_topo::mass::mass_props(self.body.as_ref().unwrap()).area
    }
    fn valid(&self) -> bool {
        ck_check::validate(self.body.as_ref().unwrap(), 1e-6).is_empty()
    }
    fn closed_mesh(&self) -> bool {
        let b = self.body.as_ref().unwrap();
        let m = ck_tess::mesh::tessellate(b).mesh;
        ck_check::tessellation::check_mesh_why(b, &m.positions, &m.tri_face, &m.failed, &m.failed_why).is_empty()
    }
}

fn run(features: &str) -> Run {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let result = regen::regen(&part, &RegenOpts::default(), &mut ex);
    Run { result, body: ex.brep.body.clone() }
}

fn offset(base: &str, d: f64, corners: &str) -> Run {
    run(&format!(r#"{base},{{"type":"offsetBody","id":"F9","distance":{d},"corners":"{corners}"}}"#))
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-6 * b.abs().max(1.0)
}

/// Built and exactly the closed form (volume, and area when given), valid and closed when meshed.
fn exact(name: &str, r: &Run, v: f64, a: Option<f64>) {
    assert!(r.errors().is_empty(), "{name}: {:?}", r.errors());
    assert!(r.valid(), "{name}: not valid");
    if !r.closed_mesh() {
        let b = r.body.as_ref().unwrap();
        let m = ck_tess::mesh::tessellate(b).mesh;
        let why = ck_check::tessellation::check_mesh_why(b, &m.positions, &m.tri_face, &m.failed, &m.failed_why);
        // the edges used by one triangle, with the faces of those triangles
        let key = |i: usize| {
            let q = |k: usize| (m.positions[3 * i + k] as f64 * 1e4).round() as i64;
            (q(0), q(1), q(2))
        };
        let mut uses: std::collections::HashMap<((i64, i64, i64), (i64, i64, i64)), Vec<usize>> = Default::default();
        for t in 0..m.positions.len() / 9 {
            for k in 0..3 {
                let (u, v) = (key(3 * t + k), key(3 * t + (k + 1) % 3));
                uses.entry(if u < v { (u, v) } else { (v, u) }).or_default().push(t);
            }
        }
        let faces: Vec<_> = b.face_ids().collect();
        for (e, ts) in uses.iter().filter(|(_, ts)| ts.len() == 1) {
            let f = m.tri_face[ts[0]] as usize;
            eprintln!("open edge {:?} tri face {} {}", e, faces.get(f).map(|&f| b.face_id_str(f)).unwrap_or_default(), faces.get(f).map(|&f| b.face(f).surface.kind()).unwrap_or_default());
        }
        panic!("{name}: open mesh {:?}", why.iter().take(4).collect::<Vec<_>>());
    }
    eprintln!("{name}: volume {:.9} closed form {v:.9}; area {:.9} closed form {:?}", r.volume(), r.area(), a);
    assert!(near(r.volume(), v), "{name}: volume {} vs {v}", r.volume());
    if let Some(a) = a {
        assert!(near(r.area(), a), "{name}: area {} vs {a}", r.area());
    }
}

/// Refused by F9 with `code` and a detail containing `why`, the body left as the features before it made it (volume `v0`).
fn refused(name: &str, r: &Run, code: &str, why: &str, v0: f64) {
    let e = r.result.errors.iter().find(|e| e.feature == "F9").unwrap_or_else(|| panic!("{name}: built, volume {}", r.volume()));
    assert_eq!(e.error.code, code, "{name}: {}", e.error.describe());
    assert!(e.error.describe().contains(why), "{name}: {}", e.error.describe());
    assert!(near(r.volume(), v0), "{name}: the model changed: {} vs {v0}", r.volume());
}

const CONE_BALL: &str = r#"{"type":"plane","id":"F1","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,0,1]},{"type":"sketch","id":"F2","plane":{"kind":"feature","id":"F1"},"points":[{"id":"p0","x":0,"y":0},{"id":"p1","x":6,"y":0},{"id":"p2","x":0.8944271909999159,"y":10.211145618000169},{"id":"p3","x":0,"y":10.76393202250021},{"id":"c2","x":0,"y":9.76393202250021},{"id":"a0","x":0,"y":-1},{"id":"a1","x":0,"y":1}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"arc","id":"e3","c":"c2","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},{"type":"revolve","id":"F3","op":"add","sketch":"F2","axis":"ax","angle":360}"#;
const CONE: &str = r#"{"type":"sketch","id":"SF1","plane":{"kind":"std","id":"front"},"points":[{"id":"p0","x":0,"y":0},{"id":"p1","x":3,"y":0},{"id":"p2","x":0,"y":4},{"id":"a0","x":0,"y":-1},{"id":"a1","x":0,"y":1}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p0"},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},{"type":"revolve","id":"F1","op":"add","sketch":"SF1","axis":"ax","angle":360}"#;
const FLANGED: &str = r#"{"type":"sketch","id":"SF1","plane":{"kind":"std","id":"front"},"points":[{"id":"p0","x":0,"y":0},{"id":"p1","x":8,"y":0},{"id":"p2","x":8,"y":2.2},{"id":"p3","x":11,"y":2.2},{"id":"p4","x":11,"y":3.8},{"id":"p5","x":8,"y":3.8},{"id":"p6","x":8,"y":6},{"id":"p7","x":0,"y":6},{"id":"a0","x":0,"y":-1},{"id":"a1","x":0,"y":1}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p4"},{"type":"line","id":"e5","p1":"p4","p2":"p5"},{"type":"line","id":"e6","p1":"p5","p2":"p6"},{"type":"line","id":"e7","p1":"p6","p2":"p7"},{"type":"line","id":"e8","p1":"p7","p2":"p0"},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},{"type":"revolve","id":"F1","op":"add","sketch":"SF1","axis":"ax","angle":360}"#;
const GROOVED: &str = r#"{"type":"sketch","id":"SF1","plane":{"kind":"std","id":"front"},"points":[{"id":"p0","x":0,"y":0},{"id":"p1","x":10,"y":0},{"id":"p2","x":10,"y":4.2},{"id":"p3","x":7,"y":4.2},{"id":"p4","x":7,"y":5.8},{"id":"p5","x":10,"y":5.8},{"id":"p6","x":10,"y":10},{"id":"p7","x":0,"y":10},{"id":"a0","x":0,"y":-1},{"id":"a1","x":0,"y":1}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p4"},{"type":"line","id":"e5","p1":"p4","p2":"p5"},{"type":"line","id":"e6","p1":"p5","p2":"p6"},{"type":"line","id":"e7","p1":"p6","p2":"p7"},{"type":"line","id":"e8","p1":"p7","p2":"p0"},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},{"type":"revolve","id":"F1","op":"add","sketch":"SF1","axis":"ax","angle":360}"#;
const FRUSTUM_ROUNDED: &str = r#"{"type":"plane","id":"F1","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,0,1]},{"type":"sketch","id":"F2","plane":{"kind":"feature","id":"F1"},"points":[{"id":"p0","x":0,"y":0},{"id":"p1","x":6,"y":0},{"id":"p2","x":3,"y":6},{"id":"p3","x":0,"y":6},{"id":"a0","x":0,"y":-1},{"id":"a1","x":0,"y":1}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},{"type":"revolve","id":"F3","op":"add","sketch":"F2","axis":"ax","angle":360},{"type":"fillet","id":"F4","radius":1.5,"edges":[{"faces":["F3.S.e2","F3.S.e3"],"at":[3,0,6]},{"faces":["F3.S.e1","F3.S.e2"],"at":[6,0,0]}]}"#;
const NAPKIN: &str = r#"{"type":"sphere","id":"F1","op":"add","center":[0,0,0],"radius":5},{"type":"sketch","id":"S2","plane":{"kind":"std","id":"front"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"c1","c":"c","r":3}],"constraints":[]},{"type":"extrude","id":"F2","op":"cut","sketch":"S2","end":"throughBoth","depth":0}"#;
const NURBS_BALL: &str = r#"{"type":"plane","id":"F1","mode":"frame","origin":[0.0,0.0,0.0],"xDir":[1,0.0,0.0],"yDir":[0.0,0.0,1]},{"type":"sketch","id":"F2","plane":{"kind":"feature","id":"F1"},"points":[{"id":"q0","x":0.0,"y":-5},{"id":"q1","x":5.0,"y":-5},{"id":"q2","x":5.0,"y":0},{"id":"q3","x":5.0,"y":5},{"id":"q4","x":0.0,"y":5},{"id":"ax0","x":0.0,"y":-6},{"id":"ax1","x":0.0,"y":6}],"entities":[{"type":"cvspline","id":"e1","pts":["q0","q1","q2","q3","q4"],"degree":2,"knots":[0,0,0,0.5,0.5,1,1,1],"weights":[1,0.7071067811865476,1,0.7071067811865476,1]},{"type":"line","id":"e2","p1":"q4","p2":"q0"},{"type":"line","id":"ax","p1":"ax0","p2":"ax1","construction":true}],"constraints":[]},{"type":"revolve","id":"F3","op":"add","sketch":"F2","axis":"ax","angle":360}"#;
const CONE_BALL_SHELL: &str = r#"{"type":"plane","id":"F1","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,0,1]},{"type":"sketch","id":"F2","plane":{"kind":"feature","id":"F1"},"points":[{"id":"o","x":0,"y":0},{"id":"b","x":6,"y":0},{"id":"k","x":0.8944271909999159,"y":10.211145618000169},{"id":"c","x":0,"y":9.76393202250021},{"id":"t","x":0,"y":10.76393202250021},{"id":"a0","x":0,"y":0},{"id":"a1","x":0,"y":1}],"entities":[{"type":"line","id":"e1","p1":"o","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"k"},{"type":"arc","id":"e3","c":"c","p1":"k","p2":"t"},{"type":"line","id":"e4","p1":"t","p2":"o"},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},{"type":"revolve","id":"F3","op":"add","sketch":"F2","axis":"ax","angle":360}"#;
const FRUSTUM_BOTH_ROUNDED: &str = r#"{"type":"plane","id":"F1","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,0,1]},{"type":"sketch","id":"F2","plane":{"kind":"feature","id":"F1"},"points":[{"id":"o","x":0,"y":0},{"id":"b","x":6,"y":0},{"id":"s","x":3,"y":6},{"id":"t","x":0,"y":6},{"id":"a0","x":0,"y":0},{"id":"a1","x":0,"y":1}],"entities":[{"type":"line","id":"e1","p1":"o","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"s"},{"type":"line","id":"e3","p1":"s","p2":"t"},{"type":"line","id":"e4","p1":"t","p2":"o"},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},{"type":"revolve","id":"F3","op":"add","sketch":"F2","axis":"ax","angle":360},{"type":"fillet","id":"F4","radius":1.5,"edges":[{"faces":["F3.S.e1","F3.S.e2"],"at":[6,0,0]},{"faces":["F3.S.e3","F3.S.e2"],"at":[3,0,6]}]}"#;
const PUCK_ROUNDED: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"c0","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c0","r":6}],"constraints":[]},{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10},{"type":"fillet","id":"F3","radius":2,"edges":[{"faces":["F2.C0","F2.S.e1"],"at":[6,0,0]},{"faces":["F2.C1","F2.S.e1"],"at":[6,0,10]}]}"#;

fn shell(base: &str, t: f64) -> Run {
    run(&format!(r#"{base},{{"type":"shell","id":"F9","faces":[],"thickness":{t}}}"#))
}

/// The disc of radius `rho` centred at x = `c` (> 0) in the half-plane x >= 0, revolved about x = 0: volume and area of the
/// solid (Pappus; the part of the disc past the axis is a circular segment, its own centroid subtracted).
fn revolved_disc_clipped(c: f64, rho: f64) -> (f64, f64) {
    let (mut moment, mut arc_moment) = (PI * rho * rho * c, 2.0 * PI * rho * c);
    if rho > c {
        let th = (c / rho).acos();
        let seg = rho * rho * th - c * (rho * rho - c * c).sqrt();
        let seg_x = c - 2.0 * (rho * rho - c * c).powf(1.5) / (3.0 * seg);
        moment -= seg * seg_x;
        arc_moment -= rho * (2.0 * th * c - 2.0 * rho * th.sin());
    }
    (2.0 * PI * moment, 2.0 * PI * arc_moment)
}

#[test]
fn torus_grown_past_its_hole_is_the_spindle_torus_of_the_grown_tube() {
    // major 4, minor 2, grown 3: the tube of radius 5 about the circle of radius 4 runs past the axis, the hole is gone
    let r = offset(r#"{"type":"torus","id":"F1","op":"add","center":[0,0,0],"axis":"z","majorRadius":4,"minorRadius":2}"#, 3.0, "round");
    let (v, a) = revolved_disc_clipped(4.0, 5.0);
    exact("torus grown 3", &r, v, Some(a));
}

#[test]
fn nurbs_ball_grown_is_the_ball_of_the_grown_radius() {
    // the rational quadratic meridian is an exact semicircle of radius 5: grown by 1 and 2 the balls of radius 6 and 7
    for d in [1.0, 2.0] {
        let r = offset(NURBS_BALL, d, "round");
        let rr: f64 = 5.0 + d;
        exact(&format!("nurbs ball grown {d}"), &r, 4.0 * PI * rr.powi(3) / 3.0, Some(4.0 * PI * rr * rr));
    }
}

#[test]
fn cone_grown_rounds_its_apex_with_a_sphere() {
    exact("cone grown 1", &offset(CONE, 1.0, "round"), 150.72175801789774, Some(154.83585886827183));
}

#[test]
fn ball_tipped_cone_shrunk_past_its_tip() {
    exact("ball-tipped cone shrunk 1.5", &offset(CONE_BALL, -1.5, "round"), 95.52984460032289, Some(129.7839975661082));
    exact("ball-tipped cone shrunk 2", &offset(CONE_BALL, -2.0, "round"), 44.22223482313369, Some(77.66444154901866));
}

#[test]
fn flanged_drum_shrunk_and_grooved_drum_grown() {
    exact("flanged drum shrunk 1", &offset(FLANGED, -1.0, "round"), 624.3662286501782, Some(496.6023797475794));
    exact("grooved drum grown 1", &offset(GROOVED, 1.0, "round"), 4519.350146936107, Some(1545.4237620122985));
}

#[test]
fn rounded_frustum_shrunk_to_a_stub() {
    exact("rounded frustum shrunk", &offset(FRUSTUM_ROUNDED, -2.5, "round"), 9.197227964105187, Some(30.632967520756587));
}

#[test]
fn napkin_ring_grown() {
    exact("napkin ring grown 1", &offset(NAPKIN, 1.0, "round"), 737.0776973335801, Some(535.8663887950087));
}

#[test]
fn rounded_puck_hollowed_past_its_rounds() {
    // radius 6, height 10, both rims rounded 2; a closed wall of 3: the cavity is the cylinder of radius 3 and height 4
    // (the rounds' centres are 2 in, so the cavity's corners are sharp)
    let rr: f64 = 2.0;
    let spandrel = rr * rr * (1.0 - PI / 4.0);
    let spandrel_x = 6.0 - (10.0 - 3.0 * PI) * rr / (3.0 * (4.0 - PI));
    let outer_v = PI * 36.0 * 10.0 - 2.0 * 2.0 * PI * spandrel * spandrel_x;
    let quarter_tube = 2.0 * PI * (4.0 + 2.0 * rr / PI) * (PI * rr / 2.0);
    let outer_a = 2.0 * PI * 16.0 + 2.0 * PI * 6.0 * 6.0 + 2.0 * quarter_tube;
    let (cav_v, cav_a) = (PI * 9.0 * 4.0, 2.0 * PI * 9.0 + 2.0 * PI * 3.0 * 4.0);
    exact("rounded puck hollowed 3", &shell(PUCK_ROUNDED, 3.0), outer_v - cav_v, Some(outer_a + cav_a));
}

#[test]
fn rounded_frustum_hollowed_past_its_rounds() {
    exact("rounded frustum hollowed 2", &shell(FRUSTUM_BOTH_ROUNDED, 2.0), 316.73927263788545, Some(325.36680328498096));
}

#[test]
fn ball_tipped_cone_hollowed_past_its_tip() {
    exact("ball-tipped cone hollowed 1.5", &shell(CONE_BALL_SHELL, 1.5), 356.14396672658424, Some(493.62807104273763));
}

#[test]
fn filleted_ball_on_plate_grown_past_its_fillet() {
    let base = |r: f64| {
        format!(
            r#"{{"type":"plane","id":"F1","mode":"frame","origin":[0,0,-2],"xDir":[1,0,0],"yDir":[0,1,0]}},{{"type":"sketch","id":"F2","plane":{{"kind":"feature","id":"F1"}},"points":[{{"id":"c0","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c0","r":8}}],"constraints":[]}},{{"type":"extrude","id":"F3","op":"add","sketch":"F2","end":"blind","depth":2}},{{"type":"sphere","id":"F4","op":"add","center":[0,0,1],"radius":3}},{{"type":"fillet","id":"F5","radius":{r},"edges":[{{"faces":["F3.C1","F4.S.e1"],"at":[2.8284271247461903,0,0]}}]}}"#
        )
    };
    exact("ball on plate grown 2", &offset(&base(1.0), 2.0, "round"), 1966.210681520697, Some(944.1458715528181));
    exact("ball on plate grown 3", &offset(&base(1.5), 3.0, "round"), 3024.9181050229154, Some(1177.4577656564027));
}
