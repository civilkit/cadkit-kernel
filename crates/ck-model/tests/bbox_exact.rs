//! F05: the bounding box a caller reads (the agent facts / `bbox` expectation / Inspect) must reach the extreme of a
//! face that bulges between its edges (a sphere cap, a torus piece, a smooth loft), never less than the true extent.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, Tracer};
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

fn body(features: &str) -> ck_topo::body::Body {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let opts = RegenOpts::from_json(Some(&ck_json::parse(r#"{"solveSketches":true}"#).unwrap()));
    let r = regen::regen(&part, &opts, &mut ex);
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    ex.brep.body.expect("a body")
}

fn boxes(b: &ck_topo::body::Body) -> ((ck_core::linalg::Vec3, ck_core::linalg::Vec3), (ck_core::linalg::Vec3, ck_core::linalg::Vec3)) {
    ({ let (l, h, _) = ck_ops::agent::exact_bbox(b, false); (l, h) }, ck_tess::mesh::tessellate(b).mesh.bbox().expect("a mesh"))
}

/// The box must hold every mesh vertex (the mesh lies on the surface) and stay within `slack` of it (the mesh only
/// misses the peaks by its chord sag).
fn assert_holds_mesh(name: &str, b: &ck_topo::body::Body, slack: f64) {
    let ((lo, hi), (ml, mh)) = boxes(b);
    for (a, m, up) in [(lo.x, ml.x, false), (lo.y, ml.y, false), (lo.z, ml.z, false), (hi.x, mh.x, true), (hi.y, mh.y, true), (hi.z, mh.z, true)] {
        let ok = if up { a >= m - 1e-4 && a <= m + slack } else { a <= m + 1e-4 && a >= m - slack };
        assert!(ok, "{name}: box {lo:?} {hi:?} vs mesh {ml:?} {mh:?}");
    }
}

/// A sphere of radius 10 cut at z = 5, the cap kept: its pole (z = 10) is inside the face, the cut circle (radius
/// sqrt(75)) is the only boundary. Oracle: the analytic box.
#[test]
fn a_sphere_cap_reports_its_pole() {
    let cap = body(r#"{"type":"sphere","id":"F1","op":"add","center":[0,0,0],"radius":10},{"type":"split","id":"F2","plane":{"kind":"std","id":"front"},"offset":5,"keep":"above"}"#);
    let (l, h) = cap.bbox();
    assert!(h.z < 5.0 + 1e-9, "the edge box is blind to the pole: {h:?}");
    let ((lo, hi), _) = boxes(&cap);
    let r = 75f64.sqrt();
    assert!((hi.z - 10.0).abs() < 1e-6 && (lo.z - 5.0).abs() < 1e-6, "{lo:?} {hi:?}");
    assert!((hi.x - r).abs() < 1e-6 && (lo.x + r).abs() < 1e-6 && (hi.y - r).abs() < 1e-6, "{lo:?} {hi:?} {l:?}");
    assert_holds_mesh("cap", &cap, 0.01);
}

/// A torus (major 20, tube 5) cut at z = 2: box inside the analytic outer box, reaching it where the face does.
#[test]
fn a_torus_piece_reports_its_crest() {
    let t = body(r#"{"type":"torus","id":"F1","op":"add","center":[0,0,0],"radius":20,"tubeRadius":5},{"type":"split","id":"F2","plane":{"kind":"std","id":"front"},"offset":2,"keep":"above"}"#);
    let ((lo, hi), _) = boxes(&t);
    for v in [lo.x, lo.y, lo.z, hi.x, hi.y, hi.z] {
        assert!(v.abs() <= 25.0 + 1e-6, "{lo:?} {hi:?}");
    }
    assert_holds_mesh("torus", &t, 0.05);
}

/// A whole sphere: exactly the ball box.
#[test]
fn a_whole_sphere_is_its_ball_box() {
    let s = body(r#"{"type":"sphere","id":"F1","op":"add","center":[1,2,3],"radius":10}"#);
    let ((lo, hi), _) = boxes(&s);
    for (a, c) in [(lo.x, 1.0), (lo.y, 2.0), (lo.z, 3.0)] {
        assert!((a - (c - 10.0)).abs() < 1e-6, "{lo:?} {hi:?}");
    }
    for (a, c) in [(hi.x, 1.0), (hi.y, 2.0), (hi.z, 3.0)] {
        assert!((a - (c + 10.0)).abs() < 1e-6, "{lo:?} {hi:?}");
    }
}

/// A cylinder (a box here: planes only) keeps the analytic box and costs nothing.
#[test]
fn a_box_stays_exact() {
    let b = body(r#"{"type":"box","id":"F1","op":"add","center":[0,0,5],"size":[10,20,10]}"#);
    let ((lo, hi), _) = boxes(&b);
    assert!((hi.x - 5.0).abs() < 1e-9 && (hi.y - 10.0).abs() < 1e-9 && (lo.z).abs() < 1e-9 && (hi.z - 10.0).abs() < 1e-9, "{lo:?} {hi:?}");
}

/// The extent of the curved faces asks, for every face, whether a loop only walks seams: once per face, not once per sampled
/// point (the pattern search asks about thousands of points of one face, and the check is quadratic in the loop's edges).
#[test]
fn the_seam_check_runs_once_per_face_not_once_per_point() {
    let cap = body(r#"{"type":"sphere","id":"F1","op":"add","center":[0,0,0],"radius":10},{"type":"split","id":"F2","plane":{"kind":"std","id":"front"},"offset":5,"keep":"above"}"#);
    let before = ck_ops::boolean::classify::seam_checks();
    let _ = boxes(&cap);
    let loops: usize = cap.face_ids().map(|f| cap.face(f).loops.len()).sum();
    let used = ck_ops::boolean::classify::seam_checks() - before;
    assert!(used <= 2 * loops, "{used} seam checks for a body of {loops} loops");
}

thread_local! { static NOW: std::cell::Cell<f64> = const { std::cell::Cell::new(0.0) }; static STEP: std::cell::Cell<f64> = const { std::cell::Cell::new(0.0) }; }
fn fake_clock() -> f64 {
    NOW.with(|n| {
        let v = n.get();
        n.set(v + STEP.with(|s| s.get()));
        v
    })
}

/// K-L7: the face widening obeys the work budget. With the feature limit already spent, the sphere cap's pole is
/// not searched for (the box keeps the edge extent); before the budget it always ran to the end.
#[test]
fn widening_stops_when_the_budget_is_spent() {
    let cap = body(r#"{"type":"sphere","id":"F1","op":"add","center":[0,0,0],"radius":10},{"type":"split","id":"F2","plane":{"kind":"std","id":"front"},"offset":5,"keep":"above"}"#);
    NOW.with(|n| n.set(0.0));
    STEP.with(|s| s.set(10.0));
    ck_core::budget::set_clock(fake_clock);
    let _scope = ck_core::budget::Scope::start(ck_core::budget::Which::Feature, Some(5.0));
    let ((_, hi), _) = boxes(&cap);
    assert!(hi.z < 5.0 + 1e-6, "the search ran past a spent budget: {hi:?}");
    // the short box says so, in the function and in the facts reply
    assert!(!ck_ops::agent::exact_bbox(&cap, false).2, "a box cut short by the budget must not claim to be complete");
    let reply = ck_ops::agent::check(&cap, &ck_json::parse(r#"{"expect":[{"kind":"faces","equals":1}]}"#).unwrap(), &|| 0);
    assert_eq!(reply.get("measured").and_then(|m| m.get_bool("boundsPartial")), Some(true), "{reply:?}");
}

/// K-L7: a budget that is not spent changes nothing (same box as with no clock at all).
#[test]
fn a_roomy_budget_leaves_the_box_unchanged() {
    let cap = body(r#"{"type":"sphere","id":"F1","op":"add","center":[0,0,0],"radius":10},{"type":"split","id":"F2","plane":{"kind":"std","id":"front"},"offset":5,"keep":"above"}"#);
    let ((lo0, hi0), _) = boxes(&cap);
    NOW.with(|n| n.set(0.0));
    STEP.with(|s| s.set(0.0));
    ck_core::budget::set_clock(fake_clock);
    let _scope = ck_core::budget::Scope::start(ck_core::budget::Which::Feature, Some(1e6));
    let ((lo1, hi1), _) = boxes(&cap);
    assert_eq!((lo0, hi0), (lo1, hi1));
    assert!(ck_ops::agent::exact_bbox(&cap, false).2, "a budget that is not spent leaves the box complete");
    let reply = ck_ops::agent::check(&cap, &ck_json::parse(r#"{"expect":[{"kind":"faces","equals":1}]}"#).unwrap(), &|| 0);
    assert!(reply.get("measured").is_some_and(|m| m.get("boundsPartial").is_none()), "{reply:?}");
    assert!((hi1.z - 10.0).abs() < 1e-6);
}
