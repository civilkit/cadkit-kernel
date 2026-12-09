//! `sweepBody` `along` (a ball or an upright solid of revolution carried along a path) and a ball under a screw: the swept
//! volume against closed forms (Pappus: section area times path length, plus the tool), validity, and the refusals.

use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, RegenResult, Tracer};
use ck_model::Part;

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
}

impl Run {
    fn errors(&self) -> Vec<String> {
        self.result.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.describe())).collect()
    }
    fn faces(&self) -> Vec<String> {
        let b = self.body.as_ref().unwrap();
        let mut v: Vec<String> = b.face_ids().map(|f| b.face_id_str(f)).collect();
        v.sort();
        v
    }
    fn bbox(&self) -> ([f64; 3], [f64; 3]) {
        let (a, b) = self.body.as_ref().unwrap().bbox();
        ([a.x, a.y, a.z], [b.x, b.y, b.z])
    }
    fn valid(&self) -> bool {
        ck_check::validate(self.body.as_ref().unwrap(), 1e-6).is_empty()
    }
    fn first_error(&self) -> Option<&ck_model::regen::FeatureError> {
        self.result.errors.first().map(|e| &e.error)
    }
}

fn run(features: &str) -> Run {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let result = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let mp = ex.brep.body.as_ref().map(|b| ck_topo::mass::mass_props(b));
    Run { result, body: ex.brep.body.clone(), volume: mp.as_ref().map_or(0.0, |m| m.volume) }
}

fn close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol * b.abs().max(1.0)
}


use std::f64::consts::PI;

fn code(r: &Run) -> Option<String> {
    r.first_error().map(|e| e.code.clone())
}

fn expect_ok(r: &Run) {
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    assert!(r.valid(), "invalid body");
}

/// The cubic Bezier (0,0,0), (10,0,0), (20,20,0), (30,20,0) as a sketch3d control-point spline.
const BEZIER: &str = r#"{"type":"sketch3d","id":"P","points":[{"id":"p0","x":0,"y":0,"z":0},{"id":"p1","x":10,"y":0,"z":0},{"id":"p2","x":20,"y":20,"z":0},{"id":"p3","x":30,"y":20,"z":0}],"entities":[{"type":"cvspline","id":"e1","pts":["p0","p1","p2","p3"],"degree":3}],"constraints":[]}"#;
/// Its arc length, by 60-point Gauss-Legendre over 200 steps of the Bezier's own speed (computed offline, independent of
/// the kernel's quadrature).
const BEZIER_LENGTH: f64 = 36.89725310705664;
/// The arc length of the trochoid (5 cos(pi t) + 25 t, 5 sin(pi t)), t in [0, 1], by 40-point Gauss-Legendre over 400 steps
/// (computed offline).
const TROCHOID_LENGTH: f64 = 18.187140112880424;
/// A face swept along a spline is a B-spline through rows doubled until its tracks are within 1e-8 mm of the true ones, so
/// the volume agrees to well under 1e-7 (measured 6e-8 with the two balls, 3e-9 for the groove).
const SPLINE_MASS: f64 = 1e-7;

/// The bull-nose mill: a cylinder of radius 2 from z = -1.5 to 5 about the z axis, its bottom corner rounded to 0.5.
const MILL: &str = r#"{"type":"plane","id":"M0","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,0,1]},
{"type":"sketch","id":"M1","plane":{"kind":"feature","id":"M0"},"points":[{"id":"p0","x":0,"y":-1.5},{"id":"p1","x":1.5,"y":-1.5},{"id":"p2","x":2,"y":-1},{"id":"p3","x":2,"y":5},{"id":"p4","x":0,"y":5},{"id":"c","x":1.5,"y":-1},{"id":"a0","x":0,"y":0},{"id":"a1","x":0,"y":1}],
 "entities":[{"type":"line","p1":"p0","p2":"p1","id":"e1"},{"type":"arc","c":"c","p1":"p1","p2":"p2","id":"e2"},{"type":"line","p1":"p2","p2":"p3","id":"e3"},{"type":"line","p1":"p3","p2":"p4","id":"e4"},{"type":"line","p1":"p4","p2":"p0","id":"e5"},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},
{"type":"revolve","id":"M2","op":"newBody","body":"Tool","sketch":"M1","axis":"ax","angle":360}"#;

/// The mill's axial section area, `2 (0.75 + pi/16 + 12)`, and its volume `pi (1.125 + 3 pi / 16 + 1/12) + 24 pi`.
fn mill_section() -> f64 {
    25.5 + PI / 8.0
}
fn mill_volume() -> f64 {
    PI * (1.125 + 3.0 * PI / 16.0 + 1.0 / 12.0) + 24.0 * PI
}

/// A path along x to (20, 0), a quarter turn about (20, 10) to (30, 10), along y to (30, 30): a top-plane sketch chain.
const LINE_ARC_LINE: &str = r#"{"type":"plane","id":"Q0","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,1,0]},
{"type":"sketch","id":"Q1","plane":{"kind":"feature","id":"Q0"},"points":[{"id":"a","x":0,"y":0},{"id":"b","x":20,"y":0},{"id":"c","x":20,"y":10},{"id":"d","x":30,"y":10},{"id":"e","x":30,"y":30}],
 "entities":[{"type":"line","id":"l1","p1":"a","p2":"b"},{"type":"arc","id":"k","c":"c","p1":"b","p2":"d"},{"type":"line","id":"l2","p1":"d","p2":"e"}],"constraints":[]}"#;

#[test]
fn a_ball_along_a_bezier_is_its_tube_with_a_ball_at_each_end() {
    let r = run(&format!(
        r#"{BEZIER},{{"type":"sphere","id":"F1","op":"newBody","body":"Ball","center":[0,0,0],"radius":3}},
        {{"type":"sweepBody","id":"F9","bodies":[{{"body":"Ball"}}],"along":{{"path":{{"kind":"sketch","id":"P"}},"carry":"frame"}}}}"#
    ));
    expect_ok(&r);
    let want = PI * 9.0 * BEZIER_LENGTH + 4.0 / 3.0 * PI * 27.0;
    println!("ball along bezier: {} want {want} rel {:e}", r.volume, (r.volume - want) / want);
    assert!(close(r.volume, want, SPLINE_MASS), "{} vs {want}", r.volume);
}

#[test]
fn a_ball_along_a_bezier_cut_from_a_block_is_the_groove() {
    // the box (-6,-6,-8)-(36,26,0) less the swept ball: half the tube and two quarter balls below the top
    let r = run(&format!(
        r#"{BEZIER},{{"type":"box","id":"F0","op":"newBody","body":"Block","center":[15,10,-4],"size":[42,32,8]}},
        {{"type":"sphere","id":"F1","op":"newBody","body":"Ball","center":[0,0,0],"radius":3}},
        {{"type":"sweepBody","id":"F9","bodies":[{{"body":"Ball"}}],"along":{{"path":{{"kind":"sketch","id":"P"}}}}}},
        {{"type":"combine","id":"F10","op":"cut","target":{{"body":"Block"}},"tools":[{{"body":"Ball"}}]}}"#
    ));
    expect_ok(&r);
    let want = 42.0 * 32.0 * 8.0 - (PI * 9.0 / 2.0 * BEZIER_LENGTH + 2.0 / 3.0 * PI * 27.0);
    println!("groove: {} want {want} rel {:e}", r.volume, (r.volume - want) / want);
    assert!(close(r.volume, want, SPLINE_MASS), "{} vs {want}", r.volume);
}

#[test]
fn a_bull_nose_along_line_arc_line_is_its_section_carried_with_the_mill_at_each_end() {
    let r = run(&format!(
        r#"{MILL},{LINE_ARC_LINE},{{"type":"sweepBody","id":"F9","bodies":[{{"body":"Tool"}}],"along":{{"path":{{"kind":"sketch","id":"Q1"}},"carry":"frame"}}}}"#
    ));
    expect_ok(&r);
    let length = 40.0 + 5.0 * PI;
    let want = mill_section() * length + mill_volume();
    println!("bull-nose swept: {} want {want} rel {:e}", r.volume, (r.volume - want) / want);
    assert!(close(r.volume, want, 1e-7), "{} vs {want}", r.volume);
}

#[test]
fn a_ball_screwed_six_turns_is_the_tube_about_its_helix() {
    // ball of radius 1 at (5,0,-2), six turns about z rising 24: tube of length 6 sqrt((10 pi)^2 + 16) and the two half balls
    let r = run(r#"{"type":"sphere","id":"F1","op":"add","center":[5,0,-2],"radius":1},
        {"type":"sweepBody","id":"F9","rotate":{"axis":"z","origin":[0,0,0],"angle":2160,"rise":24}}"#);
    expect_ok(&r);
    let length = 6.0 * ((10.0 * PI) * (10.0 * PI) + 16.0).sqrt();
    let want = PI * length + 4.0 / 3.0 * PI;
    println!("screwed ball: {} want {want} rel {:e}", r.volume, (r.volume - want) / want);
    assert!(close(r.volume, want, 1e-7), "{} vs {want}", r.volume);
}

#[test]
fn a_ball_on_a_helix_tighter_than_itself_is_refused() {
    // helix radius 1.5 rising 3 a turn: radius of curvature about 1.65, less than the ball's 2
    let r = run(r#"{"type":"sphere","id":"F1","op":"add","center":[1.5,0,0],"radius":2},
        {"type":"sweepBody","id":"F9","rotate":{"axis":"z","origin":[0,0,0],"angle":720,"rise":6}}"#);
    assert_eq!(code(&r).as_deref(), Some("sweepBodyUnsupported"), "{:?}", r.errors());
    assert!(r.first_error().unwrap().describe().contains("folds"), "{:?}", r.errors());
}

#[test]
fn a_ball_off_the_path_start_is_refused() {
    let r = run(&format!(
        r#"{BEZIER},{{"type":"sphere","id":"F1","op":"newBody","body":"Ball","center":[1,0,0],"radius":3}},
        {{"type":"sweepBody","id":"F9","bodies":[{{"body":"Ball"}}],"along":{{"path":{{"kind":"sketch","id":"P"}}}}}}"#
    ));
    assert_eq!(code(&r).as_deref(), Some("sweepBodyUnsupported"), "{:?}", r.errors());
}

#[test]
fn a_box_along_a_path_is_refused() {
    let r = run(&format!(
        r#"{BEZIER},{{"type":"box","id":"F0","op":"newBody","body":"Key","center":[0,0,0.5],"size":[3,1.6,4]}},
        {{"type":"sweepBody","id":"F9","bodies":[{{"body":"Key"}}],"along":{{"path":{{"kind":"sketch","id":"P"}},"carry":"frame"}}}}"#
    ));
    assert_eq!(code(&r).as_deref(), Some("sweepBodyUnsupported"), "{:?}", r.errors());
}

/// The volume of the body as its STEP file gives it (written, read back with its B-splines kept).
fn step_volume(r: &Run) -> f64 {
    let text = ck_io::step::write::write_step(r.body.as_ref().unwrap(), "t", &ck_io::step::write::StepOpts { unix_ms: 0.0 });
    let imp = ck_io::step::read::read_step_plain(&text).unwrap();
    assert!(imp.parts.iter().all(|p| p.refused.is_empty()), "faces refused on reading back");
    ck_topo::mass::mass_props(&imp.body).volume
}

#[test]
fn the_exported_groove_measures_to_its_closed_form() {
    let r = run(&format!(
        r#"{BEZIER},{{"type":"box","id":"F0","op":"newBody","body":"Block","center":[15,10,-4],"size":[42,32,8]}},
        {{"type":"sphere","id":"F1","op":"newBody","body":"Ball","center":[0,0,0],"radius":3}},
        {{"type":"sweepBody","id":"F9","bodies":[{{"body":"Ball"}}],"along":{{"path":{{"kind":"sketch","id":"P"}}}}}},
        {{"type":"combine","id":"F10","op":"cut","target":{{"body":"Block"}},"tools":[{{"body":"Ball"}}]}}"#
    ));
    expect_ok(&r);
    let want = 42.0 * 32.0 * 8.0 - (PI * 9.0 / 2.0 * BEZIER_LENGTH + 2.0 / 3.0 * PI * 27.0);
    let v = step_volume(&r);
    println!("exported groove: {v} want {want} rel {:e}", (v - want) / want);
    assert!(close(v, want, 1e-6), "{v} vs {want}");
}

/// The four swept-volume documents this feature was written for, built whole (the cut from the stock included), against
/// their closed forms; with `CK_SWEEP_ALONG_STEP_DIR` set, their STEP files are written there for an outside measurer.
#[test]
fn grooves_cut_with_sweep_body_match_their_closed_forms() {
    let length = 40.0 + 5.0 * PI;
    // the mill below the block's top (z from -1.5 to 0): section area 2 (0.75 + pi/16 + 2), volume pi (1.125 + 3 pi/16 + 1/12) + 4 pi
    let below_area = 2.0 * (0.75 + PI / 16.0 + 2.0);
    let below_volume = PI * (1.125 + 3.0 * PI / 16.0 + 1.0 / 12.0) + 4.0 * PI;
    let thread_volume = 1343.0088854765736; // independent builds agree to 8e-11 (no closed form: the tube's cut with the rod)
    let cases: [(&str, String, f64); 4] = [
        (
            "groove",
            format!(
                r#"{{"type":"box","id":"F0","op":"newBody","body":"Block","center":[15,10,-4],"size":[42,32,8]}},{BEZIER},
                {{"type":"sphere","id":"F2","op":"newBody","body":"Ball","center":[0,0,0],"radius":3}},
                {{"type":"sweepBody","id":"F3","bodies":[{{"body":"Ball"}}],"along":{{"path":{{"kind":"sketch","id":"P"}}}}}},
                {{"type":"combine","id":"F4","op":"cut","target":{{"body":"Block"}},"tools":[{{"body":"Ball"}}]}}"#
            ),
            42.0 * 32.0 * 8.0 - (PI * 9.0 / 2.0 * BEZIER_LENGTH + 2.0 / 3.0 * PI * 27.0),
        ),
        (
            "bullnose",
            format!(
                r#"{{"type":"box","id":"F1","op":"newBody","body":"Block","center":[15,15,-5],"size":[50,50,10]}},{MILL},{LINE_ARC_LINE},
                {{"type":"sweepBody","id":"F7","bodies":[{{"body":"Tool"}}],"along":{{"path":{{"kind":"sketch","id":"Q1"}},"carry":"frame"}}}},
                {{"type":"combine","id":"F8","op":"cut","target":{{"body":"Block"}},"tools":[{{"body":"Tool"}}]}}"#
            ),
            50.0 * 50.0 * 10.0 - (below_area * length + below_volume),
        ),
        (
            "thread",
            r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p0","x":0,"y":0}],"entities":[{"type":"circle","id":"c1","c":"p0","r":5}],"constraints":[]},
                {"type":"extrude","id":"F2","op":"newBody","sketch":"F1","end":"blind","depth":20,"body":"Rod"},
                {"type":"sphere","id":"F3","op":"newBody","body":"Ball","center":[5,0,-2],"radius":1},
                {"type":"sweepBody","id":"F4","bodies":[{"body":"Ball"}],"rotate":{"axis":"z","origin":[0,0,0],"angle":2160,"rise":24}},
                {"type":"combine","id":"F5","op":"cut","target":{"body":"Rod"},"tools":[{"body":"Ball"}]}"#
                .to_string(),
            thread_volume,
        ),
        (
            "trochoid",
            r#"{"type":"sphere","id":"F1","op":"newBody","body":"Ball","center":[5,0,0],"radius":1},
                {"type":"sweepBody","id":"F2","bodies":[{"body":"Ball"}],"rotate":{"axis":"z","origin":[0,0,0],"angle":180},"translate":[25,0,0]}"#
                .to_string(),
            PI * TROCHOID_LENGTH + 4.0 / 3.0 * PI,
        ),
    ];
    let dir = std::env::var("CK_SWEEP_ALONG_STEP_DIR").ok();
    let mut bad = vec![];
    for (name, doc, want) in &cases {
        let r = run(doc);
        if !r.errors().is_empty() || r.body.is_none() {
            bad.push(format!("{name}: {:?}", r.errors()));
            continue;
        }
        let rel = (r.volume - want) / want;
        println!("{name}: volume {} want {want} rel {rel:e} valid {}", r.volume, r.valid());
        if let Some(d) = &dir {
            let text = ck_io::step::write::write_step(r.body.as_ref().unwrap(), name, &ck_io::step::write::StepOpts { unix_ms: 0.0 });
            std::fs::create_dir_all(d).unwrap();
            std::fs::write(format!("{d}/{name}.step"), text).unwrap();
        }
        if !(rel.abs() <= 1e-7) || !r.valid() {
            bad.push(format!("{name}: volume {} want {want} rel {rel:e}", r.volume));
        }
        // what the STEP file holds (its B-splines read back), which is what an outside measurer sees
        let vs = step_volume(&r);
        let rs = (vs - want) / want;
        println!("{name}: exported volume {vs} rel {rs:e}");
        if !(rs.abs() <= 1e-7) {
            bad.push(format!("{name}: exported volume {vs} want {want} rel {rs:e}"));
        }
    }
    assert!(bad.is_empty(), "{bad:?}");
}

#[test]
fn a_ball_turned_while_slid_is_the_tube_about_its_trochoid() {
    // ball of radius 1 at (5,0,0) turned 180 degrees about z while slid by (25,0,0): its centre runs along the curtate trochoid
    // c(t) = (5 cos(pi t) + 25 t, 5 sin(pi t), 0); the solid is the tube about it with a half ball at each end
    let r = run(r#"{"type":"sphere","id":"F1","op":"add","center":[5,0,0],"radius":1},
        {"type":"sweepBody","id":"F9","rotate":{"axis":"z","origin":[0,0,0],"angle":180},"translate":[25,0,0]}"#);
    expect_ok(&r);
    // arc length of the trochoid by 40-point Gauss-Legendre over 400 steps of |c'(t)| (computed offline)
    let length = TROCHOID_LENGTH;
    let want = PI * length + 4.0 / 3.0 * PI;
    println!("ball turned while slid: {} want {want} rel {:e}", r.volume, (r.volume - want) / want);
    assert!(close(r.volume, want, 1e-7), "{} vs {want}", r.volume);
}

#[test]
fn a_box_turned_while_slid_is_invalid_as_before() {
    let r = run(r#"{"type":"box","id":"F0","op":"add","center":[5,0,0],"size":[1,1,1]},
        {"type":"sweepBody","id":"F9","rotate":{"axis":"z","origin":[0,0,0],"angle":180},"translate":[25,0,0]}"#);
    assert_eq!(code(&r).as_deref(), Some("invalidValue"), "{:?}", r.errors());
}

/// The V bit: a solid cone about the upright line through (5, 0), its point at (5, 0, -2), opening at 45 degrees to a flat
/// top of radius 5 at z = 3.
const VBIT: &str = r#"{"type":"plane","id":"V0","mode":"frame","origin":[5,0,0],"xDir":[1,0,0],"yDir":[0,0,1]},
{"type":"sketch","id":"V1","plane":{"kind":"feature","id":"V0"},"points":[{"id":"p0","x":0,"y":-2},{"id":"p1","x":5,"y":3},{"id":"p2","x":0,"y":3},{"id":"a0","x":0,"y":0},{"id":"a1","x":0,"y":1}],
 "entities":[{"type":"line","p1":"p0","p2":"p1","id":"e1"},{"type":"line","p1":"p1","p2":"p2","id":"e2"},{"type":"line","p1":"p2","p2":"p0","id":"e3"},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},
{"type":"revolve","id":"V2","op":"newBody","body":"Bit","sketch":"V1","axis":"ax","angle":360}"#;

#[test]
fn a_cone_slid_square_to_its_axis_engraves_a_v_with_half_cones_at_the_ends() {
    // the block (0,-10,-10)-(30,10,0) less the bit slid by 15 along x: a V 4 wide and 2 deep along 15, and one cone of
    // radius 2 and height 2 below the top (a half at each end)
    let r = run(&format!(
        r#"{{"type":"box","id":"F0","op":"newBody","body":"Block","center":[15,0,-5],"size":[30,20,10]}},{VBIT},
        {{"type":"sweepBody","id":"F9","bodies":[{{"body":"Bit"}}],"translate":[15,0,0]}},
        {{"type":"combine","id":"F10","op":"cut","target":{{"body":"Block"}},"tools":[{{"body":"Bit"}}]}}"#
    ));
    expect_ok(&r);
    let want = 6000.0 - 60.0 - 8.0 * PI / 3.0;
    println!("v bit: {} want {want} rel {:e}", r.volume, (r.volume - want) / want);
    assert!(close(r.volume, want, 1e-9), "{} vs {want}", r.volume);
    let vs = step_volume(&r);
    println!("v bit exported: {vs} rel {:e}", (vs - want) / want);
    assert!(close(vs, want, 1e-7), "{vs} vs {want}");
}

#[test]
fn a_cone_slid_along_its_axis_is_not_taken_here() {
    // along the axis: not square to it, so the general sweep decides (it refuses a cone)
    let r = run(&format!(r#"{VBIT},{{"type":"sweepBody","id":"F9","bodies":[{{"body":"Bit"}}],"translate":[0,0,4]}}"#));
    assert_eq!(code(&r).as_deref(), Some("sweepBodyUnsupported"), "{:?}", r.errors());
}

/// 16-point Gauss-Legendre over [a, b] in n panels (for the independent level-by-level volumes below).
fn gauss16(a: f64, b: f64, n: usize, f: &dyn Fn(f64) -> f64) -> f64 {
    const X: [f64; 8] = [
        0.0950125098376374, 0.2816035507792589, 0.4580167776572274, 0.6178762444026438, 0.7554044083550030, 0.8656312023878318,
        0.9445750230732326, 0.9894009349916499,
    ];
    const W: [f64; 8] = [
        0.1894506104550685, 0.1826034150449236, 0.1691565193950025, 0.1495959888165767, 0.1246289712555339, 0.0951585116824928,
        0.0622535239386479, 0.0271524594117541,
    ];
    let h = (b - a) / n as f64;
    let mut s = 0.0;
    for i in 0..n {
        let (m, r) = (a + h * (i as f64 + 0.5), h / 2.0);
        for k in 0..8 {
            s += W[k] * r * (f(m - r * X[k]) + f(m + r * X[k]));
        }
    }
    s
}

#[test]
fn a_ring_slid_flat_short_of_its_hole_keeps_the_lens_of_its_hole() {
    // A torus (tube centres on the circle of radius 6 about z, tube radius 2) slid 6 along x. Independent value, level by level:
    // at height z = 2 sin(t) the ring is the annulus between R = 6 + 2 cos t and r = 6 - 2 cos t; slid by l = 6 it sweeps the
    // stadium of its rim, pi R^2 + 2 R l, less the lens its hole covers at both ends, 2 r^2 acos(l / 2r) - (l / 2) sqrt(4 r^2 - l^2)
    // (l < 2r on every level), integrated with dz = 2 cos t dt.
    let r = run(r#"{"type":"torus","id":"F1","op":"newBody","center":[0,0,0],"axis":[0,0,1],"majorRadius":6,"minorRadius":2,"body":"Ring"},
 {"type":"sweepBody","id":"F2","bodies":[{"body":"Ring"}],"translate":[6,0,0]}"#);
    // Built on macOS; with glibc's libm the torus-torus boolean of the lens leaves one validity problem and the sweep is
    // refused (checked, never a wrong body). Either is accepted; a built body must be exact.
    if !r.errors().is_empty() {
        assert_eq!(code(&r).as_deref(), Some("sweepBodyFailed"), "{:?}", r.errors());
        return;
    }
    expect_ok(&r);
    let l: f64 = 6.0;
    let level = |t: f64| {
        let (big, small) = (6.0 + 2.0 * t.cos(), 6.0 - 2.0 * t.cos());
        let lens = 2.0 * small * small * (l / (2.0 * small)).acos() - 0.5 * l * (4.0 * small * small - l * l).sqrt();
        (PI * big * big + 2.0 * big * l - lens) * 2.0 * t.cos()
    };
    let want = gauss16(-PI / 2.0, PI / 2.0, 32, &level);
    // (1031.8762370262 by adaptive quadrature offline; next.BREP and cad-kernel agree on 1031.876234895, 2e-9 from it, and the
    // torus-torus intersection curves of the lens are fitted, so the built solid is held to 1e-8)
    assert!((want - 1031.8762370262).abs() < 1e-7, "{want}");
    assert!(close(r.volume, want, 1e-8), "{} vs {want}", r.volume);
    let b = r.body.as_ref().unwrap();
    assert!(ck_check::validate(b, 1e-6).is_empty());
}

#[test]
fn a_v_wheel_with_a_bore_slid_past_its_bore_cuts_a_v_groove() {
    // The wheel (rim radius 6, flanks 30 degrees either side of its mid-plane back to a bore of radius 3) slid 36 square to its axis:
    // more than twice the bore, so every point of the bore is passed over by the ring and the sweep is that of the wheel with its
    // bore filled. Cut from the block 20 x 10 x 10, 2 below its top: the V groove 20 long, 2 deep, 4 tan 30 wide at the top.
    let r = run(r#"{"type":"box","id":"F1","op":"newBody","size":[20,10,10],"body":"Block","center":[10,0,5]},
 {"type":"plane","id":"F2","mode":"frame","origin":[-8,0,0],"xDir":[0,1,0],"yDir":[0,0,1]},
 {"type":"sketch","id":"F3","plane":{"kind":"feature","id":"F2"},"points":[{"id":"p0","x":0,"y":8},{"id":"p1","x":-1.7320508075688767,"y":11},{"id":"p2","x":1.7320508075688767,"y":11},{"id":"a0","x":-3,"y":14},{"id":"a1","x":3,"y":14}],
  "entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p0"},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},
 {"type":"revolve","id":"F4","op":"newBody","sketch":"F3","axis":"ax","angle":360,"body":"Wheel"},
 {"type":"sweepBody","id":"F5","bodies":[{"body":"Wheel"}],"translate":[36,0,0]},
 {"type":"combine","id":"F6","op":"cut","target":{"body":"Block"},"tools":[{"body":"Wheel"}]}"#);
    expect_ok(&r);
    let want = 2000.0 - 20.0 * 4.0 * (PI / 6.0).tan();
    assert!(close(r.volume, want, 1e-9), "{} vs {want}", r.volume);
}

#[test]
fn a_wheel_with_a_bore_slid_less_than_its_bore_keeps_the_lens() {
    // The same wheel slid 4 (less than its bore's width 6): each level r in [3, R(z)] keeps the lens of its bore, so the solid is
    // the stadium sweep of the filled wheel less the lens of the bore: level by level (bore r = 3 on every level of the wheel,
    // |z| <= sqrt(3)) pi R^2 + 2 R l - (2 r^2 acos(l / 2r) - (l / 2) sqrt(4 r^2 - l^2)), R(z) = 6 - sqrt(3) |z|.
    let r = run(r#"{"type":"plane","id":"F2","mode":"frame","origin":[-8,0,0],"xDir":[0,1,0],"yDir":[0,0,1]},
 {"type":"sketch","id":"F3","plane":{"kind":"feature","id":"F2"},"points":[{"id":"p0","x":0,"y":8},{"id":"p1","x":-1.7320508075688767,"y":11},{"id":"p2","x":1.7320508075688767,"y":11},{"id":"a0","x":-3,"y":14},{"id":"a1","x":3,"y":14}],
  "entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p0"},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},
 {"type":"revolve","id":"F4","op":"newBody","sketch":"F3","axis":"ax","angle":360,"body":"Wheel"},
 {"type":"sweepBody","id":"F5","bodies":[{"body":"Wheel"}],"translate":[4,0,0]}"#);
    let l: f64 = 4.0;
    let s3 = 3f64.sqrt();
    let lens = 2.0 * 9.0 * (l / 6.0).acos() - 0.5 * l * (36.0 - l * l).sqrt();
    let level = |z: f64| {
        let big = 6.0 - s3 * z.abs();
        PI * big * big + 2.0 * big * l - lens
    };
    let want = gauss16(-s3, 0.0, 8, &level) + gauss16(0.0, s3, 8, &level);
    if r.errors().is_empty() {
        assert!(close(r.volume, want, 1e-8), "{} vs {want}", r.volume);
    } else {
        // refused rather than wrong (the lens's boolean), never a wrong body
        assert_eq!(code(&r).as_deref(), Some("sweepBodyFailed"), "{:?}", r.errors());
    }
}

#[test]
fn a_ball_swung_about_a_line_through_it_matches_its_level_by_level_volume() {
    // Ball radius 2 about (1, 0, 0), turned 120 degrees about z. Independent value: at height h the ball is the disc of radius
    // R = sqrt(4 - h^2) about (1, 0); the circle of radius rho about the axis meets it in an arc of half angle w
    // (cos w = (rho^2 + 1 - R^2) / (2 rho)), which the turn spreads to min(2 pi, 2 w + phi). Integrated here by nested Gauss with
    // the square-root ends taken out by sin^2 substitutions; OCCT and cadrs agree on 59.3331943709 (8e-10 apart).
    let r = run(r#"{"type":"sphere","id":"F1","op":"newBody","body":"Ball","center":[1,0,0],"radius":2},
 {"type":"sweepBody","id":"F2","bodies":[{"body":"Ball"}],"rotate":{"axis":"z","origin":[0,0,0],"angle":120}}"#);
    expect_ok(&r);
    let phi = 2.0 * PI / 3.0;
    let level = |t: f64| {
        let h = 2.0 * t.sin();
        disc_turned_area(1.0, (4.0 - h * h).max(0.0).sqrt(), phi) * 2.0 * t.cos()
    };
    let want = gauss16(-PI / 2.0, PI / 2.0, 64, &level);
    assert!((want - 59.3331943709).abs() < 1e-7, "{want}");
    assert!(close(r.volume, want, 1e-8), "{} vs {want}", r.volume);
    assert!(ck_check::validate(r.body.as_ref().unwrap(), 1e-6).is_empty());
}

/// The area a disc of radius `big`, centre `d` from the axis, covers turned by `phi` about it: the circle of radius `rho` meets
/// the disc in an arc of half angle `w` (`cos w = (rho^2 + d^2 - big^2) / (2 rho d)`), which the turn spreads to
/// `min(2 pi, 2 w + phi)`; integrated in `rho` piecewise between the kinks, with `sin^2` steps for the square-root ends.
fn disc_turned_area(d: f64, big: f64, phi: f64) -> f64 {
    if big <= 0.0 {
        return 0.0;
    }
    let (lo, hi) = ((d - big).max(0.0), d + big);
    let tot = |rho: f64| {
        let c = ((rho * rho + d * d - big * big) / (2.0 * rho * d)).clamp(-1.0, 1.0);
        rho * (2.0 * c.acos() + phi).min(2.0 * PI)
    };
    let mut cuts = vec![lo, hi];
    if big > d {
        cuts.push(big - d);
    }
    let k = (PI - phi / 2.0).cos();
    let disc = d * d * k * k - (d * d - big * big);
    if disc >= 0.0 {
        for rr in [d * k + disc.sqrt(), d * k - disc.sqrt()] {
            if rr > lo && rr < hi {
                cuts.push(rr);
            }
        }
    }
    cuts.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let mut s = 0.0;
    for w in cuts.windows(2) {
        let (a, b) = (w[0], w[1]);
        s += gauss16(0.0, PI / 2.0, 8, &|u: f64| tot(a + (b - a) * u.sin().powi(2)) * (b - a) * 2.0 * u.sin() * u.cos());
    }
    s
}

#[test]
fn an_end_mill_turned_about_a_line_through_its_end_cuts_its_level_area_down_its_depth() {
    // A drum of radius 3 about the upright through (1.5, 0), from z = -2 to 4, turned 120 degrees about z, cut from the block
    // 20 x 20 x 5 (top at z = 0): every level of the cut is the same, so the block loses 2 times the level's area.
    let r = run(r#"{"type":"box","id":"F1","op":"newBody","size":[20,20,5],"body":"Plate","center":[0,0,-2.5]},
 {"type":"sketch","id":"F3","plane":{"kind":"std","id":"front"},"points":[{"id":"p0","x":1.5,"y":0}],"entities":[{"type":"circle","id":"c1","c":"p0","r":3}],"constraints":[]},
 {"type":"extrude","id":"F4","op":"newBody","sketch":"F3","end":"blind","depth":6,"body":"Tool"},
 {"type":"moveBody","id":"F5","bodies":[{"body":"Tool"}],"translate":[0,0,-2]},
 {"type":"sweepBody","id":"F6","bodies":[{"body":"Tool"}],"rotate":{"axis":"z","origin":[0,0,0],"angle":120}},
 {"type":"combine","id":"F7","op":"cut","target":{"body":"Plate"},"tools":[{"body":"Tool"}]}"#);
    expect_ok(&r);
    let want = 2000.0 - 2.0 * disc_turned_area(1.5, 3.0, 2.0 * PI / 3.0);
    assert!(close(r.volume, want, 1e-9), "{} vs {want}", r.volume);
    assert!(ck_check::validate(r.body.as_ref().unwrap(), 1e-6).is_empty());
}

#[test]
fn a_ring_swung_about_a_far_axis_sweeps_as_its_filled_self() {
    // A torus (centre (10, 0, 0), axis z, major radius 1, tube 0.4) turned 170 degrees about z: the turn carries every point of
    // its hole out through the ring, so it sweeps as the ring with its hole filled. Closed form, level by level: the filled level
    // is the disc of radius R(z) = 1 + sqrt(0.16 - z^2), 10 from the axis, which a turn phi (no overlap: far from a whole turn)
    // sweeps to pi R^2 + 2 phi 10 R. So V = pi int R^2 + 20 phi int R, int R = 2 b c + pi b^2 / 2,
    // int R^2 = 2 b c^2 + pi c b^2 + 4 b^3 / 3 (c = 1, b = 0.4).
    let r = run(r#"{"type":"torus","id":"F1","op":"newBody","center":[10,0,0],"axis":[0,0,1],"majorRadius":1,"minorRadius":0.4,"body":"Ring"},
 {"type":"sweepBody","id":"F2","bodies":[{"body":"Ring"}],"rotate":{"axis":"z","origin":[0,0,0],"angle":170}}"#);
    expect_ok(&r);
    let (b, c, phi) = (0.4f64, 1.0f64, 170f64.to_radians());
    let want = PI * (2.0 * b * c * c + PI * c * b * b + 4.0 * b.powi(3) / 3.0) + 20.0 * phi * (2.0 * b * c + PI * b * b / 2.0);
    assert!(close(r.volume, want, 1e-9), "{} vs {want}", r.volume);
    assert!(ck_check::validate(r.body.as_ref().unwrap(), 1e-6).is_empty());
}
