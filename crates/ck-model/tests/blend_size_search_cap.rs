//! A refused fillet does not spend minutes looking for a size to name. The search for the largest radius that builds takes a
//! small share of the feature's time and every trial build runs under its own short limit, so a slow trial (a blend near its
//! limit can run for the whole 40 s cap of a blend build) is refused instead of waited for. Real wall clock, so this is its
//! own test binary (the budget clock is per process).
use ck_core::budget::{self, Scope, Which};
use ck_model::features::max_size::{largest_that_builds, SearchClock, SEARCH_MS, TRIAL_MS};
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;

fn clock() {
    static T0: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    T0.get_or_init(std::time::Instant::now);
    budget::set_clock(|| T0.get().unwrap().elapsed().as_secs_f64() * 1e3);
}

/// A build that never succeeds quickly: it works until a budget limit stops it, as a blend near its limit does (and it takes
/// the blend's own cap of 20 s when no shorter limit runs, like `blend::rounds`).
fn slow_build() -> bool {
    let _own = budget::remaining_ms().is_none_or(|left| left > 20_000.0).then(|| Scope::start(Which::Feature, Some(20_000.0)));
    while !budget::expired() {
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
    false
}

#[test]
fn slow_trial_builds_are_cut_short_and_the_search_stays_in_its_share() {
    clock();
    let _feature = Scope::start(Which::Feature, Some(120_000.0));
    let t = std::time::Instant::now();
    let search = SearchClock::new();
    let mut builds = 0;
    let found = largest_that_builds(12.0, None, |_| {
        builds += 1;
        let Some(_trial) = search.trial() else { return false };
        slow_build()
    });
    let ms = t.elapsed().as_secs_f64() * 1e3;
    assert_eq!(found, None);
    // (unbounded, 8 trials of 20 s each: 160 s)
    assert!(ms < SEARCH_MS + TRIAL_MS + 500.0, "{ms} ms for {builds} builds");
    // the trial limits ended with the trials: the feature itself is not out of time
    assert!(!budget::expired(), "the feature limit was marked as run out by a trial");
    assert!(budget::remaining_ms().unwrap() > 100_000.0);
}

#[test]
fn the_search_takes_a_tenth_of_what_is_left_of_a_short_feature_limit() {
    clock();
    let _feature = Scope::start(Which::Feature, Some(5_000.0));
    let t = std::time::Instant::now();
    let search = SearchClock::new();
    let found = largest_that_builds(12.0, None, |_| search.trial().is_some_and(|_t| slow_build()));
    let ms = t.elapsed().as_secs_f64() * 1e3;
    assert_eq!(found, None);
    assert!(ms < 0.1 * 5_000.0 + 400.0, "{ms} ms");
    assert!(!budget::expired());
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

/// A too-large round on the top rim of a drafted frustum is refused `blendOverflow` with the size that builds, under the
/// default feature budget and a real clock, in well under a second or two: the plain refusal code and hint are kept.
#[test]
fn a_refused_round_on_a_drafted_cone_keeps_its_refusal_and_comes_back_fast() {
    clock();
    let f = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c","r":10}],"constraints":[]},{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20,"draft":10},{"type":"fillet","id":"F3","radius":30,"edges":[{"faces":["F2.C1","F2.S.e1"],"at":[10,0,20]}]}"#;
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{f}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let t = std::time::Instant::now();
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let s = t.elapsed().as_secs_f64();
    assert_eq!(r.errors.len(), 1, "{:?}", r.errors.iter().map(|e| e.error.code.clone()).collect::<Vec<_>>());
    let e = &r.errors[0].error;
    assert_eq!(e.code, "blendOverflow");
    let has = |k: &str| e.params.iter().any(|(n, _)| n == k);
    assert!(has("maxSize") && has("hint") && has("detail"), "{:?}", e.params.iter().map(|(k, _)| k.clone()).collect::<Vec<_>>());
    assert!(s < 10.0, "{s} s");
}
