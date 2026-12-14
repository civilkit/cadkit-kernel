//! The central result check and the regen's time limits, on a fake host clock: a feature that succeeds only after its own
//! limit has passed is not judged (`resultUnchecked`, no count), not judged on a cut-short volume (it read 0, a false
//! `VOLUME_NONPOSITIVE`: a false `resultInvalid`, a false refusal in error mode, and a false baseline that let an inside-out
//! fillet after it through). A blend past its own limit is still judged, on a clean budget, and a limit passing while the
//! check runs does not cut it short. Each fake-clock case runs with every result checked and with only the deciding checks
//! (a skipped result's check owed to the next judged feature): a result past its limit is not owed either. Without a clock, or with one that keeps within the limits, nothing changes.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, RegenResult, ValidateMode};
use ck_model::Part;
use ck_topo::body::Body;
use std::cell::Cell;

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

thread_local! {
    /// The fake clock's reading (ms) and how far each reading moves it on.
    static NOW: Cell<f64> = const { Cell::new(1000.0) };
    static STEP: Cell<f64> = const { Cell::new(0.0) };
    /// Run with only the deciding checks (`Brep::only_deciding_checks`, as a nested part is regenerated).
    static DECIDING: Cell<bool> = const { Cell::new(false) };
}

fn fake_clock() -> f64 {
    NOW.with(|t| {
        t.set(t.get() + STEP.with(|s| s.get()));
        t.get()
    })
}

/// Move the fake clock on by `ms`.
fn jump(ms: f64) {
    NOW.with(|t| t.set(t.get() + ms));
}

struct Run {
    res: RegenResult,
    body: Option<Body>,
    /// The verdict left: (tier-1 count, tier-2 count), `None` when not judged.
    verdict: Option<(usize, Option<usize>)>,
    /// A skipped result's check is owed (only the deciding checks).
    owed: bool,
}
impl Run {
    fn warnings(&self) -> Vec<String> {
        self.res.warnings.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect()
    }
    fn errors(&self) -> Vec<String> {
        self.res.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect()
    }
    fn first_error_check(&self) -> Option<String> {
        self.res.errors.first()?.error.params.iter().find(|(n, _)| n == "check").and_then(|(_, v)| v.as_str().map(String::from))
    }
    fn faces(&self) -> usize {
        self.body.as_ref().map_or(0, |b| b.num_faces())
    }
}

/// Regen a 40 x 30 x 10 box (`F1`, 6 faces) and, with `fillet`, a round on one of its vertical edges (`FI`, 7 faces), with
/// a feature limit of 1 s and no regen limit. `hook` runs on the body after every feature that succeeded, before the check.
fn run(fillet: bool, validate: ValidateMode, hook: Option<fn(&mut Body)>) -> Run {
    let mut fs = vec![
        r#"{"type":"sketch","id":"S1","plane":{"kind":"std","id":"top"},"points":[{"id":"a","x":0,"y":0},{"id":"b","x":40,"y":0},{"id":"c","x":40,"y":30},{"id":"d","x":0,"y":30}],"entities":[{"type":"line","id":"e1","p1":"a","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"c"},{"type":"line","id":"e3","p1":"c","p2":"d"},{"type":"line","id":"e4","p1":"d","p2":"a"}],"constraints":[]}"#,
        r#"{"type":"extrude","id":"F1","op":"add","sketch":"S1","end":"blind","depth":10}"#,
    ];
    if fillet {
        fs.push(r#"{"type":"fillet","id":"FI","radius":2,"edges":[{"faces":["F1.S.e1","F1.S.e2"]}]}"#);
    }
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, fs.join(","));
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut brep = Brep::new();
    brep.corrupt_for_test = hook;
    brep.only_deciding_checks = DECIDING.with(|d| d.get());
    let mut ex = Exec(brep);
    let opts = RegenOpts { validate, feature_time_ms: Some(1000.0), regen_time_ms: Some(0.0), ..RegenOpts::default() };
    let res = regen::regen(&part, &opts, &mut ex);
    let verdict = ex.0.validated.map(|v| (v.n1, v.n2));
    Run { res, body: ex.0.body.clone(), verdict, owed: ex.0.owed.is_some() }
}

/// Run `f` on threads of their own with the fake clock installed (the clock and the limits are per thread): once with every
/// result checked, once with only the deciding checks (a skipped result's check owed to the next judged feature).
fn on_fake_clock(f: impl Fn() + Send + Sync + Copy + 'static) {
    for deciding in [false, true] {
        std::thread::spawn(move || {
            ck_core::budget::set_clock(fake_clock);
            DECIDING.with(|d| d.set(deciding));
            f()
        })
        .join()
        .unwrap_or_else(|_| panic!("failed with only the deciding checks: {deciding}"));
    }
}

fn inside_out(b: &mut Body) {
    let all: Vec<_> = b.face_ids().collect();
    for f in all {
        ck_topo::orient::flip_face(b, f);
    }
}

/// The box takes 5 s (its limit is 1 s) and still succeeds.
fn slow_box(b: &mut Body) {
    if b.num_faces() == 6 {
        jump(5000.0);
    }
}
/// The box takes 5 s; the fillet's result is inside out.
fn slow_box_then_inside_out_fillet(b: &mut Body) {
    slow_box(b);
    if b.num_faces() == 7 {
        inside_out(b);
    }
}
/// The fillet takes 5 s and still succeeds.
fn slow_fillet(b: &mut Body) {
    if b.num_faces() == 7 {
        jump(5000.0);
    }
}
/// The fillet takes 5 s and its result is inside out.
fn slow_inside_out_fillet(b: &mut Body) {
    if b.num_faces() == 7 {
        jump(5000.0);
        inside_out(b);
    }
}

#[test]
fn a_feature_that_succeeds_past_its_limit_is_not_judged() {
    on_fake_clock(|| {
        for mode in [ValidateMode::Warn, ValidateMode::Error] {
            let r = run(false, mode, Some(slow_box));
            // was: F1 resultInvalid VOLUME_NONPOSITIVE (warn), refused (error)
            assert!(r.errors().is_empty(), "{mode:?}: {:?}", r.errors());
            assert_eq!(r.warnings(), vec!["F1:resultUnchecked"], "{mode:?}");
            assert_eq!(r.faces(), 6, "{mode:?}: the box is kept");
            assert_eq!(r.verdict, None, "{mode:?}: no count is recorded, so none can be a baseline");
            assert!(!r.owed, "{mode:?}: nor is a check owed, to be settled later on a fresh budget as a clean verdict");
        }
    });
}

#[test]
fn an_inside_out_fillet_after_a_feature_past_its_limit_is_refused() {
    on_fake_clock(|| {
        let r = run(true, ValidateMode::Warn, Some(slow_box_then_inside_out_fillet));
        // was: kept with no error and no warning (the box's false count of 1 was the fillet's baseline)
        assert_eq!(r.errors(), vec!["FI:blendResultInvalid"], "warnings {:?}", r.warnings());
        assert_eq!(r.first_error_check().as_deref(), Some("VOLUME_NONPOSITIVE"));
        assert_eq!(r.warnings(), vec!["F1:resultUnchecked"]);
        let b = r.body.as_ref().expect("the box is kept");
        assert_eq!(b.num_faces(), 6);
        assert!(ck_check::validate(b, 1e-6).is_empty());
    });
}

#[test]
fn a_valid_fillet_after_a_feature_past_its_limit_is_kept_and_judged() {
    on_fake_clock(|| {
        let r = run(true, ValidateMode::Warn, Some(slow_box));
        assert!(r.errors().is_empty(), "{:?}", r.errors());
        assert_eq!(r.warnings(), vec!["F1:resultUnchecked"]);
        assert_eq!(r.faces(), 7);
        assert_eq!(r.verdict, Some((0, Some(0))), "the fillet's own result is judged clean");
    });
}

#[test]
fn a_blend_that_succeeds_past_its_own_limit_is_still_judged() {
    on_fake_clock(|| {
        // a valid round: was refused (`blendResultInvalid` VOLUME_NONPOSITIVE from a volume cut short)
        let r = run(true, ValidateMode::Warn, Some(slow_fillet));
        assert!(r.errors().is_empty() && r.warnings().is_empty(), "{:?} {:?}", r.errors(), r.warnings());
        assert_eq!(r.faces(), 7);
        assert_eq!(r.verdict, Some((0, Some(0))));
        // an inside-out round is refused for its real fault
        let r = run(true, ValidateMode::Warn, Some(slow_inside_out_fillet));
        assert_eq!(r.errors(), vec!["FI:blendResultInvalid"], "warnings {:?}", r.warnings());
        assert_eq!(r.first_error_check().as_deref(), Some("VOLUME_NONPOSITIVE"));
        assert_eq!(r.faces(), 6);
    });
}

#[test]
fn a_limit_passing_while_the_check_runs_does_not_cut_it_short() {
    /// The box ends 0.5 ms before its limit; from then on every clock reading takes 0.1 ms, so the feature limit passes
    /// within the check's first few readings, long before the check's own 300 ms.
    fn box_ends_at_its_limit(b: &mut Body) {
        if b.num_faces() == 6 {
            NOW.with(|t| t.set(1000.0 + 999.5));
            STEP.with(|s| s.set(0.1));
        }
    }
    on_fake_clock(|| {
        for mode in [ValidateMode::Warn, ValidateMode::Error] {
            NOW.with(|t| t.set(1000.0));
            STEP.with(|s| s.set(0.0));
            let r = run(false, mode, Some(box_ends_at_its_limit));
            assert!(r.errors().is_empty() && r.warnings().is_empty(), "{mode:?}: {:?} {:?}", r.errors(), r.warnings());
            if DECIDING.with(|d| d.get()) && mode == ValidateMode::Warn {
                // the box's check is skipped and owed (no later feature settles it)
                assert!(r.owed && r.verdict.is_none(), "{mode:?}");
            } else {
                assert_eq!(r.verdict, Some((0, Some(0))), "{mode:?}");
            }
        }
    });
}

/// No clock, and a clock that keeps within the limits: the same replies as before (clean results pass, an inside-out
/// fillet is refused, an inside-out box is `resultInvalid` / refused in error mode).
#[test]
fn runs_within_their_limits_are_unchanged() {
    fn inside_out_box(b: &mut Body) {
        if b.num_faces() == 6 {
            inside_out(b);
        }
    }
    fn inside_out_fillet(b: &mut Body) {
        if b.num_faces() == 7 {
            inside_out(b);
        }
    }
    let cases: [(&str, bool, ValidateMode, Option<fn(&mut Body)>); 6] = [
        ("clean box", false, ValidateMode::Warn, None),
        ("clean fillet", true, ValidateMode::Warn, None),
        ("inside-out box, warn", false, ValidateMode::Warn, Some(inside_out_box)),
        ("inside-out box, error", false, ValidateMode::Error, Some(inside_out_box)),
        ("inside-out fillet", true, ValidateMode::Warn, Some(inside_out_fillet)),
        ("inside-out fillet, error", true, ValidateMode::Error, Some(inside_out_fillet)),
    ];
    let expect = |what: &str, r: &Run| -> (Vec<String>, Vec<String>, usize, Option<(usize, Option<usize>)>) {
        let out = (r.errors(), r.warnings(), r.faces(), r.verdict);
        let want: (Vec<&str>, Vec<&str>, usize, Option<(usize, Option<usize>)>) = match what {
            "clean box" => (vec![], vec![], 6, Some((0, Some(0)))),
            "clean fillet" => (vec![], vec![], 7, Some((0, Some(0)))),
            "inside-out box, warn" => (vec![], vec!["F1:resultInvalid"], 6, Some((1, Some(0)))),
            "inside-out box, error" => (vec!["F1:resultInvalid"], vec![], 0, None),
            _ => (vec!["FI:blendResultInvalid"], vec![], 6, Some((0, Some(0)))),
        };
        let strs = |v: &[&str]| v.iter().map(|s| s.to_string()).collect::<Vec<String>>();
        assert_eq!(out.0, strs(&want.0), "{what}: errors");
        assert_eq!(out.1, strs(&want.1), "{what}: warnings");
        assert_eq!(out.2, want.2, "{what}: faces");
        if what.starts_with("clean") {
            assert_eq!(out.3, want.3, "{what}: verdict");
        }
        out
    };
    let all = move || format!("{:?}", cases.iter().map(|(w, fl, m, h)| expect(w, &run(*fl, *m, *h))).collect::<Vec<_>>());
    let no_clock = std::thread::spawn(all).join().unwrap();
    let clocked = std::thread::spawn(move || {
        ck_core::budget::set_clock(fake_clock);
        all()
    })
    .join()
    .unwrap();
    assert_eq!(clocked, no_clock, "a clock that keeps within the limits changes nothing");
}
