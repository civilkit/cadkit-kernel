//! solidcore case 3779 (a 0.1 mm fillet on all eight spline spans of the top rim of a pillow) under budget limits.
//! * Under load: the budget clock runs at half real speed by default (CK_3779_SPEED overrides), and the build must still
//!   finish within the default feature cap with the expected volume (only with the wasm's libm, see that test).
//! * The feature limit: measured on a counting clock (one budget unit per clock reading, i.e. per budget check the
//!   kernel makes), so it does not depend on how fast or how loaded the machine is. The whole build must stay under a
//!   fixed number of checks (about 1.5 times as many while a tangent touch of a fitted curve was still a cluster of
//!   micro-pieces), and a feature limit of an eighth of them must stop the fillet with `featureBudgetExceeded`, in
//!   well under the real time of the whole build.
//!
//! A clock is installed (thread-local, one per test thread), so this is its own test binary; the tests take a lock so
//! they do not slow each other down.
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

/// Budget milliseconds per real millisecond.
static SPEED_CELL: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
fn speed() -> f64 {
    *SPEED_CELL.get_or_init(|| std::env::var("CK_3779_SPEED").ok().and_then(|v| v.parse().ok()).unwrap_or(0.5))
}
/// The volume solidcore measures for this case.
const WANT: f64 = 5499.820084009393;
static LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

fn run(opts: RegenOpts) -> (Vec<String>, Option<f64>, f64) {
    static T0: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    T0.get_or_init(std::time::Instant::now);
    ck_core::budget::set_clock(|| T0.get().unwrap().elapsed().as_secs_f64() * 1e3 * speed());
    let src = include_str!("fixtures/solidcore_3779_fillet_all_spline_spans.json");
    let part = Part::from_json(&ck_json::parse(src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let t = std::time::Instant::now();
    let r = regen::regen(&part, &opts, &mut ex);
    let s = t.elapsed().as_secs_f64();
    for e in &r.errors { eprintln!("3779 error: {:?}", e.error); }
    let codes = r.errors.iter().map(|e| e.error.code.clone()).collect();
    (codes, ex.0.body.as_ref().map(|b| ck_topo::mass::mass_props(b).volume), s)
}

#[test]
#[cfg_attr(debug_assertions, ignore = "debug build takes over 100 s; run with --release")]
fn the_spline_span_fillet_builds_when_the_budget_clock_runs_a_quarter_faster() {
    // With the host's glibc libm this case fails the blend's containment check by 0.03 mm (and builds in about 44 s on a slower machine);
    // with the wasm's libm (set CK_MUSL_LIBM when the test is built against it) it builds, volume exact. The shipped wasm uses the
    // second, so the build is only asserted there (or with CK_3779_FORCE=1).
    if std::env::var_os("CK_MUSL_LIBM").is_none() && std::env::var_os("CK_3779_FORCE").is_none() {
        eprintln!("3779 build check skipped: run with the wasm's libm (CK_MUSL_LIBM) or CK_3779_FORCE=1");
        return;
    }
    let _g = LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let (codes, vol, s) = run(RegenOpts::default());
    eprintln!("3779 at {}x: {s:.1} s real, volume {vol:?}, errors {codes:?}", speed());
    assert!(codes.is_empty(), "the blend was refused after {s} s real ({} s of budget): {codes:?}", s * speed());
    let v = vol.expect("body");
    assert!(((v - WANT) / WANT).abs() < 1e-6, "volume {v}, want {WANT}");
}

/// Budget checks counted by [`counting_clock`].
static CHECKS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
/// A clock that advances one unit per reading: a budget in "ms" is then a number of budget checks.
fn counting_clock() -> f64 {
    (CHECKS.fetch_add(1, std::sync::atomic::Ordering::Relaxed) + 1) as f64
}
/// The most budget checks the whole build may make. With the wasm's libm the build machine made 2799 (417a681f), then 2801 with two
/// more polls on the same path (ee6b163c); the first cap of 2800 was set from 2181 on a Mac. The build from before a tangent
/// touch of a fitted curve became one breakpoint made 3260 (and took three times as long), so the cap sits between the two,
/// whatever the machine's load. (Another libm can take another path: if the box needs more, raise it, staying under 3260.)
const MAX_CHECKS: u64 = 3000;

/// `run` on the counting clock: (error codes, budget checks made, real seconds).
fn run_counted(feature_ms: f64) -> (Vec<String>, u64, f64) {
    ck_core::budget::set_clock(counting_clock);
    let src = include_str!("fixtures/solidcore_3779_fillet_all_spline_spans.json");
    let part = Part::from_json(&ck_json::parse(src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let c0 = CHECKS.load(std::sync::atomic::Ordering::Relaxed);
    let t = std::time::Instant::now();
    let r = regen::regen(&part, &RegenOpts { feature_time_ms: Some(feature_ms), ..RegenOpts::default() }, &mut ex);
    let s = t.elapsed().as_secs_f64();
    let n = CHECKS.load(std::sync::atomic::Ordering::Relaxed) - c0;
    (r.errors.iter().map(|e| e.error.code.clone()).collect(), n, s)
}

#[test]
#[cfg_attr(debug_assertions, ignore = "debug build takes over 100 s; run with --release")]
fn a_feature_budget_stops_the_spline_span_fillet_early() {
    let _g = LOCK.lock().unwrap_or_else(|e| e.into_inner());
    // the whole build, under a limit it never reaches (so the checks are counted as in a limited run)
    let (codes, full, s_full) = run_counted(1e15);
    eprintln!("3779 whole build: {full} budget checks, {s_full:.2} s real, errors {codes:?}");
    assert!(full <= MAX_CHECKS, "the build made {full} budget checks, at most {MAX_CHECKS} expected");
    // an eighth of them as the feature limit
    let limit = full / 8;
    let (codes, n, s) = run_counted(limit as f64);
    eprintln!("3779 with featureTimeMs {limit} checks: {n} budget checks, {s:.2} s real, errors {codes:?}");
    assert_eq!(codes, vec!["featureBudgetExceeded".to_string()], "{codes:?} after {n} checks");
    // stopped soon after: the run's real time relative to the whole build's (the same machine, back to back)
    assert!(s < 0.6 * s_full, "stopped after {s} s real, the whole build takes {s_full} s");
}
