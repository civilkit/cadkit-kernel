//! A blend refusal that took seconds to come back is returned as it is, without the search for the largest radius that
//! builds (each probe would take as long again): the refusal of a slow rim round came back after 37 s, 9 s of it its own and
//! the rest the search. A quick refusal still names the radius. The slow case is made with a host clock that jumps 4 s
//! per reading (the clock is per thread; no real time passes).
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

fn run_box_fillet(r: f64) -> Vec<regen::RegenError> {
    ck_model::features::max_size::set_blend_search(true);
    let src = format!(
        r#"{{"format":"ck-part","version":1,"features":[{BOX},{{"type":"fillet","id":"F90","radius":{r},"edges":[{{"faces":["F2.C1","F2.S.e1"],"at":[20,0,10]}}]}}]}}"#
    );
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    // (no whole-regen limit: the clocks below jump seconds per reading, and this is about the feature's own refusal)
    regen::regen(&part, &RegenOpts { regen_time_ms: Some(0.0), ..RegenOpts::default() }, &mut ex).errors
}

fn has_max_size(errors: &[regen::RegenError]) -> bool {
    assert_eq!(errors.len(), 1, "{:?}", errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    errors[0].error.params.iter().any(|(k, _)| k == "maxSize")
}

#[test]
fn a_quick_refusal_names_the_radius_and_a_slow_one_does_not() {
    // no clock: the build time reads 0, the search runs
    assert!(has_max_size(&run_box_fillet(30.0)), "a quick refusal names the largest radius");
    // a clock that jumps 4 s per reading: the refused build looks slow, the refusal comes back as it is
    ck_core::budget::set_clock(|| {
        thread_local!(static T: std::cell::Cell<f64> = const { std::cell::Cell::new(0.0) });
        T.with(|t| {
            t.set(t.get() + 4000.0);
            t.get()
        })
    });
    let e = run_box_fillet(30.0);
    assert!(!has_max_size(&e), "a slow refusal skips the search: {}", e[0].error.describe());
}

/// A blend build that overruns its clock limit (`BLEND_BUILD_MS`) is refused as a whole, whatever it built: here a clock
/// that jumps a whole limit per reading makes even a plain round overrun.
#[test]
fn a_build_past_its_budget_is_refused() {
    ck_core::budget::set_clock(|| {
        thread_local!(static T: std::cell::Cell<f64> = const { std::cell::Cell::new(0.0) });
        T.with(|t| {
            t.set(t.get() + ck_ops::blend::BLEND_BUILD_MS);
            t.get()
        })
    });
    let src = format!(
        r#"{{"format":"ck-part","version":1,"features":[{BOX},{{"type":"fillet","id":"F90","radius":2,"edges":[{{"faces":["F2.C1","F2.S.e1"],"at":[20,0,10]}}]}}]}}"#
    );
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let opts = RegenOpts { feature_time_ms: Some(1e12), regen_time_ms: Some(0.0), ..RegenOpts::default() };
    let errors = regen::regen(&part, &opts, &mut ex).errors;
    assert_eq!(errors.len(), 1, "{:?}", errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    assert!(errors[0].error.describe().contains("did not finish"), "{}", errors[0].error.describe());
}
