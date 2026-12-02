//! The feature time budget stops a cell grid that runs long (a hang must not be possible in the host: the budget fires inside the cut).
//! A real clock is installed, so this is its own test binary.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;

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

#[test]
fn a_long_cell_grid_stops_at_the_feature_budget() {
    static T0: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    T0.get_or_init(std::time::Instant::now);
    ck_core::budget::set_clock(|| T0.get().unwrap().elapsed().as_secs_f64() * 1e3);
    let src = r#"{"format":"ck-part","version":1,"features":[
      {"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p1","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"p1","r":25}],"constraints":[]},
      {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":40,"thin":{"thickness":5,"side":"inside"}},
      {"type":"cellGrid","id":"G","face":"F2.S.e1.W1","shape":"hex","size":3,"web":1,"stagger":true,"margin":3}]}"#;
    let part = Part::from_json(&ck_json::parse(src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let t = std::time::Instant::now();
    let r = regen::regen(&part, &RegenOpts { feature_time_ms: Some(1500.0), ..RegenOpts::default() }, &mut ex);
    let s = t.elapsed().as_secs_f64();
    let codes: Vec<_> = r.errors.iter().map(|e| e.error.code.clone()).collect();
    assert!(s < 20.0, "the grid ran {s} s past a 1.5 s budget; errors {codes:?}");
    assert!(codes.iter().any(|c| c.contains("Budget")), "expected a budget refusal, got {codes:?} after {s} s");
}

/// A full ring of about 900 small cells: the checks before the tool is built (profiles overlap, off the face) and the tool build
/// itself used to run to the end past any limit (about 2 s + 8 s native, much more in wasm). Each must poll the clock.
#[test]
fn a_dense_ring_stops_within_a_second_of_a_short_feature_budget() {
    static T0: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    T0.get_or_init(std::time::Instant::now);
    ck_core::budget::set_clock(|| T0.get().unwrap().elapsed().as_secs_f64() * 1e3);
    let src = r#"{"format":"ck-part","version":1,"features":[
      {"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p1","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"p1","r":25}],"constraints":[]},
      {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":40,"thin":{"thickness":2,"side":"inside"}},
      {"type":"cellGrid","id":"G","face":"F2.S.e1.W1","shape":"hex","size":1.6,"web":0.6,"stagger":true,"margin":0.6,"area":{"height":28},"depth":"through"}]}"#;
    let part = Part::from_json(&ck_json::parse(src).unwrap()).unwrap();
    for limit_ms in [300.0, 1200.0] {
        let mut ex = Exec(Brep::new());
        let t = std::time::Instant::now();
        let r = regen::regen(&part, &RegenOpts { feature_time_ms: Some(limit_ms), ..RegenOpts::default() }, &mut ex);
        let s = t.elapsed().as_secs_f64();
        let codes: Vec<_> = r.errors.iter().map(|e| e.error.code.clone()).collect();
        assert!(codes.iter().any(|c| c.contains("Budget")), "limit {limit_ms} ms: expected a budget refusal, got {codes:?} after {s} s");
        assert!(s < limit_ms / 1e3 + 1.0, "limit {limit_ms} ms: the feature ran {s} s");
    }
}
