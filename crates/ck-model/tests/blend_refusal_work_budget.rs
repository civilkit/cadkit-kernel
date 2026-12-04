//! A refused fillet fails fast by a deterministic work budget, not the wall clock: no host clock is installed here (as in a
//! native read of a part file), so only the work counts of `ck_core::budget` bound the search for a size that builds.
//! A trial build that runs past its work share is cut and counted as refused; the whole search stops after its work; a
//! refusal whose own build did more than the slow-refusal work comes back without any search. The same inputs take the
//! same course on every machine.
use ck_core::budget::{self, WorkScope};
use ck_model::features::max_size::{self, largest_that_builds, SearchClock, SEARCH_WORK, TRIAL_WORK};
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;

/// A build that never ends by itself: it works (polls) until a limit stops it, as a blend near its limit can.
fn endless_build() -> bool {
    while !budget::poll() {}
    false
}

#[test]
fn trials_are_cut_by_work_and_the_search_stops_after_its_work() {
    let w0 = budget::work();
    let search = SearchClock::new();
    let mut trials = 0;
    let found = largest_that_builds(12.0, None, |_| {
        let Some(_limits) = search.trial() else { return false };
        trials += 1;
        endless_build()
    });
    let spent = budget::work() - w0;
    assert_eq!(found, None);
    assert!(trials >= 1, "no trial ran");
    // every trial was cut at its share, and none started once the search's work was used
    assert!(spent <= SEARCH_WORK + TRIAL_WORK, "{spent} units of work for {trials} trials");
    assert!(trials as u64 <= SEARCH_WORK / TRIAL_WORK + 1, "{trials} trials");
    // the limits ended with the trials
    assert!(!budget::expired());
    assert!(!budget::poll());
}

#[test]
fn a_work_scope_inside_another_cannot_outlast_it() {
    let _outer = WorkScope::start(100);
    let _inner = WorkScope::start(1_000_000);
    let mut n = 0;
    while !budget::poll() {
        n += 1;
        assert!(n < 1_000, "the inner scope ran past the outer one");
    }
    assert!(n <= 101, "{n}");
}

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

const BOX: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[
  {"id":"p1","x":0,"y":0},{"id":"p2","x":40,"y":0},{"id":"p3","x":40,"y":20},{"id":"p4","x":0,"y":20}],
 "entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},
  {"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
 {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#;

fn refused_box_fillet() -> regen::RegenError {
    max_size::set_blend_search(true);
    let src = format!(
        r#"{{"format":"ck-part","version":1,"features":[{BOX},{{"type":"fillet","id":"F90","radius":30,"edges":[{{"faces":["F2.C1","F2.S.e1"],"at":[20,0,10]}}]}}]}}"#
    );
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let mut errors = regen::regen(&part, &RegenOpts::default(), &mut ex).errors;
    assert_eq!(errors.len(), 1, "{:?}", errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    errors.remove(0)
}

#[test]
fn a_refusal_whose_build_did_much_work_is_not_searched() {
    let has_max = |e: &regen::RegenError| e.error.params.iter().any(|(k, _)| k == "maxSize");
    // a quick refusal names the largest radius that builds
    let e = refused_box_fillet();
    assert!(has_max(&e), "{}", e.error.describe());
    // the same refusal, its build now counted as slow: returned as it is (the limit is lowered below what any build does)
    max_size::set_slow_refusal_work(1);
    let e = refused_box_fillet();
    max_size::set_slow_refusal_work(max_size::SLOW_REFUSAL_WORK);
    assert!(!has_max(&e), "a slow refusal skips the search: {}", e.error.describe());
}
