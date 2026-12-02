//! A blend build keeps the caller's work budget: the blend's own 15 s cap (an inner feature scope) must not replace a
//! `featureTimeMs` or `regenTimeMs` that ends sooner. Before, a 4 s feature budget beside a 9 s regen budget let a slow blend
//! run on to the regen limit and stop with `regenBudgetExceeded`. The host clock is faked (it jumps a fixed step per reading,
//! per thread), so no real time passes.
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


const BOX: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[
  {"id":"p1","x":0,"y":0},{"id":"p2","x":40,"y":0},{"id":"p3","x":40,"y":20},{"id":"p4","x":0,"y":20}],
 "entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},
  {"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
 {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#;


/// The codes of the errors of the fillet `F90`.
fn run_with(opts: RegenOpts) -> Vec<String> {
    ck_core::budget::set_clock(step_clock);
    let src = format!(
        r#"{{"format":"ck-part","version":1,"features":[{BOX},{{"type":"fillet","id":"F90","radius":2,"edges":[{{"faces":["F2.C1","F2.S.e1"],"at":[20,0,10]}}]}}]}}"#
    );
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    regen::regen(&part, &opts, &mut ex).errors.iter().filter(|e| e.feature == "F90").map(|e| e.error.code.clone()).collect()
}

/// The fake host clock: 300 ms per reading.
fn step_clock() -> f64 {
    thread_local!(static T: std::cell::Cell<f64> = const { std::cell::Cell::new(0.0) });
    T.with(|t| {
        t.set(t.get() + 300.0);
        t.get()
    })
}

/// The feature budget (1 s) ends the build, as `featureBudgetExceeded`, though the blend's own cap is 15 s and the regen limit 9 s.
#[test]
fn the_feature_budget_ends_a_blend_before_its_own_cap_and_the_regen_limit() {
    let codes = run_with(RegenOpts { feature_time_ms: Some(1000.0), regen_time_ms: Some(9000.0), ..RegenOpts::default() });
    assert_eq!(codes, vec!["featureBudgetExceeded".to_string()], "{codes:?}");
}

/// A regen limit that ends sooner than the blend's cap is reported as the regen's.
#[test]
fn the_regen_budget_ends_a_blend_when_it_is_the_nearer_limit() {
    let codes = run_with(RegenOpts { feature_time_ms: Some(60000.0), regen_time_ms: Some(1000.0), ..RegenOpts::default() });
    assert_eq!(codes, vec!["regenBudgetExceeded".to_string()], "{codes:?}");
}
