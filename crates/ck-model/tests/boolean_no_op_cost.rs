//! The cost of the overlap check a boolean runs before it answers "nothing removed" (`ck_ops::boolean::overlap`).
//!
//! The check samples points on the operands' faces and tests them against the other solid. Sampling every face of a body
//! with many faces, and searching all of them for the nearest boundary feature of every point, made a no-op cut next to a
//! perforated plate cost about 1.5 s (60 times the boolean's own cost), and 500 such cuts ran for minutes. Only the faces
//! near the other operand are sampled now, the grid shrinks when many are, and the number of points tested is capped: the
//! work is bounded whatever the face count. The deterministic test asserts those bounds; the timing test is run by hand.
use ck_geom::Vec3;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_ops::boolean::{boolean, Op};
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

fn body_of(features: &str) -> Body {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(r.errors.is_empty(), "{:?}", r.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    ex.0.body.clone().unwrap()
}

fn ball(c: Vec3, r: f64) -> Body {
    body_of(&format!(r#"{{"type":"sphere","id":"T1","op":"add","center":[{},{},{}],"radius":{r}}}"#, c.x, c.y, c.z))
}

/// A 200 x 200 x 5 plate (top at z = 5) with a 10 x 10 grid of round holes of radius 3, 20 apart.
fn perforated_plate() -> Body {
    let mut pts = vec![];
    let mut ents = vec![];
    for i in 0..10 {
        for j in 0..10 {
            let k = 10 * i + j;
            pts.push(format!(r#"{{"id":"c{k}","x":{},"y":{}}}"#, -90 + 20 * i, -90 + 20 * j));
            ents.push(format!(r#"{{"type":"circle","id":"k{k}","c":"c{k}","r":3}}"#));
        }
    }
    body_of(&format!(
        r#"{{"type":"box","id":"B0","op":"add","center":[0,0,2.5],"size":[200,200,5]}},
{{"type":"sketch","id":"S2","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{}],"constraints":[]}},
{{"type":"extrude","id":"X2","op":"cut","sketch":"S2","end":"mid","depth":40}}"#,
        pts.join(","),
        ents.join(",")
    ))
}

/// A 60 x 40 x 4 block (top at z = 4) with a grid of 2 x 2 square cells (web 1, margin 2) cut through it.
fn cell_block() -> Body {
    body_of(
        r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":60,"y":0},{"id":"p3","x":60,"y":40},{"id":"p4","x":0,"y":40}],
"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":4},
{"type":"cellGrid","id":"G","face":"F2.C1","shape":"rect","size":[2,2],"web":1,"margin":2}"#,
    )
}

/// No-op cuts beside bodies of a few hundred faces: no witness, and the work the check did stays within its caps (at most
/// 400 points screened and 64 confirmed per side; only the faces near the tool sampled).
#[test]
fn no_op_overlap_check_work_is_bounded() {
    let plate = perforated_plate();
    let cells = cell_block();
    assert!(plate.num_faces() > 100 && cells.num_faces() > 500, "faces {} / {}", plate.num_faces(), cells.num_faces());
    let scenes = [
        ("ball 0.5 above the plate", &plate, Vec3::new(-27.1, -50.0, 6.5), 1.0),
        ("ball clear inside a hole of the plate", &plate, Vec3::new(-90.0, -90.0, 2.5), 2.0),
        ("ball 0.5 above the cell block", &cells, Vec3::new(30.0, 20.0, 5.5), 1.0),
        ("ball beside the cell block", &cells, Vec3::new(-2.0, 20.0, 2.0), 1.0),
    ];
    for (what, body, c, r) in scenes {
        let tool = ball(c, r);
        let out = boolean(body, &tool, Op::Cut, 1e-6).unwrap_or_else(|e| panic!("{what}: {e}"));
        assert!(out.no_effect, "{what}: the cut changed the body");
        let (w, st) = ck_ops::boolean::overlap::witness_counted(body, &tool, 1e-6);
        eprintln!("{what}: {st:?} of {} faces", body.num_faces() + tool.num_faces());
        assert!(w.is_none(), "{what}: witness {w:?}");
        assert!(st.screened <= 800 && st.confirmed <= 128, "{what}: {st:?}");
        assert!(st.grid_points <= 2 * 24_000 + 2 * 400, "{what}: {st:?}");
        // only the faces near the tool: the tool's own face and a handful of the body's
        assert!(st.faces_sampled < 20, "{what}: {st:?}");
    }
    // the check still finds a real overlap among many faces
    let (w, _) = ck_ops::boolean::overlap::witness_counted(&plate, &ball(Vec3::new(-40.0, -40.0, 5.0), 1.0), 1e-6);
    assert!(w.is_some(), "ball sunk into the plate: no witness");
}

/// 500 no-op cuts of a ball 0.5 above the perforated plate. Wall clock, so run by hand (`--ignored`, a release-speed
/// profile): about 10 s on the kernel before the check, and it timed out after 600 s with the check sampling every face.
#[test]
#[ignore = "timing: wall clock, run by hand with --ignored and --profile fast"]
fn five_hundred_no_op_cuts_over_a_perforated_plate() {
    let plate = perforated_plate();
    let t0 = std::time::Instant::now();
    for k in 0..500 {
        let tool = ball(Vec3::new(-95.0 + 0.38 * k as f64, -50.0 + 0.1 * (k % 7) as f64, 6.5), 1.0);
        let out = boolean(&plate, &tool, Op::Cut, 1e-6).unwrap();
        assert!(out.no_effect, "ball {k}");
    }
    let s = t0.elapsed().as_secs_f64();
    eprintln!("500 no-op cuts: {s:.1} s");
    assert!(s < 60.0, "500 no-op cuts took {s:.1} s");
}
