//! The feature time budget stops a cell grid that runs long (a hang must not be possible in the host: the budget fires inside the cut).
//!
//! The clock the budget reads runs on counted effort (`effort`), not on wall time: a limit falls at the same point of the build on
//! every machine, and what is bounded is how much more the feature does once its limit has passed. (In seconds that bound measured the load
//! of the machine too.)
mod effort;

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

/// Builds the document with a feature limit of `ms`: the error codes, and the effort spent past the limit.
fn run(src: &str, ms: f64) -> (Vec<String>, i64) {
    ck_core::budget::set_clock(effort::clock_ms);
    let part = Part::from_json(&ck_json::parse(src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let e = effort::effort();
    let r = regen::regen(&part, &RegenOpts { feature_time_ms: Some(ms), ..RegenOpts::default() }, &mut ex);
    let past = (effort::effort() - e) as i64 - (ms * effort::PER_MS) as i64;
    let codes: Vec<String> = r.errors.iter().map(|e| e.error.code.clone()).collect();
    eprintln!("limit {ms} ms: {codes:?}, effort {past} past it");
    (codes, past)
}

#[test]
fn a_long_cell_grid_stops_at_the_feature_budget() {
    let src = r#"{"format":"ck-part","version":1,"features":[
      {"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p1","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"p1","r":25}],"constraints":[]},
      {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":40,"thin":{"thickness":5,"side":"inside"}},
      {"type":"cellGrid","id":"G","face":"F2.S.e1.W1","shape":"hex","size":3,"web":1,"stagger":true,"margin":3}]}"#;
    // the limit falls in the volume check of the cut's tool, which is most of the time of this grid (the whole build: effort 25 million)
    let (codes, past) = run(src, 1800.0);
    assert_eq!(codes, ["booleanBudgetExceeded"], "effort {past} past the limit");
    // measured 420 000; 3.1 million when that check does not poll
    assert!(past < 1_000_000, "the grid went on for an effort of {past} past its limit");
}

/// A full ring of about 500 small cells: the checks before the tool is built (profiles overlap, off the face) and the tool build
/// itself used to run to the end past any limit. Each must poll the clock.
#[test]
fn a_dense_ring_stops_soon_after_a_short_feature_budget() {
    let src = r#"{"format":"ck-part","version":1,"features":[
      {"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p1","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"p1","r":25}],"constraints":[]},
      {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":40,"thin":{"thickness":2,"side":"inside"}},
      {"type":"cellGrid","id":"G","face":"F2.S.e1.W1","shape":"hex","size":1.6,"web":0.6,"stagger":true,"margin":0.6,"area":{"height":16},"depth":"through"}]}"#;
    // limits that fall in the overlap check (it ends at about 2770 ms), the off-face check (to 2810) and the tool build (to 2920):
    // measured 7 000 to 10 000 past each; 4.3 million, 76 000 and 202 000 when that stage does not poll
    for ms in [1000.0, 2780.0, 2840.0] {
        let (codes, past) = run(src, ms);
        assert_eq!(codes, ["featureBudgetExceeded"], "limit {ms} ms");
        assert!(past < 30_000, "limit {ms} ms: the feature went on for an effort of {past} past it");
    }
    // the boolean starts just after: when this fails, the stages have moved and the limits above have to be placed again
    let (codes, _) = run(src, 2960.0);
    assert_eq!(codes, ["booleanBudgetExceeded"], "the tool build no longer ends before 2960 ms");
}
