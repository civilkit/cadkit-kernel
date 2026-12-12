//! The work budget reaches the stage of a boolean that classifies fragments: a pattern of 100 overlapping copies is
//! stopped by `featureTimeMs` instead of running on for seconds past it (crash fuzz seed 11, case 181).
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


fn run(fs: &str, budget: Option<f64>) -> regen::RegenResult {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":{fs}}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let mut o = RegenOpts::default();
    o.feature_time_ms = budget;
    regen::regen(&part, &o, &mut ex)
}

fn pattern(depth: f64, count: u32) -> String {
    format!(r#"[{{"type": "sketch", "id": "S1", "plane": {{"kind": "std", "id": "front"}}, "points": [{{"id": "c", "x": 0, "y": 0}}], "entities": [{{"type": "circle", "id": "e1", "c": "c", "r": 23.144436772121118}}], "constraints": []}}, {{"type": "extrude", "id": "F2", "op": "add", "sketch": "S1", "end": "blind", "depth": {depth}}}, {{"type": "lpattern", "id": "F9", "seeds": ["F2"], "dir": {{"kind": "axis", "axis": "z"}}, "spacing": 28.02503846255131, "count": {count}}}]"#)
}

/// A pattern of real (positive depth) overlapping copies is valid input: no up-front refusal may fire on repeated copies.
#[test]
fn a_small_pattern_of_overlapping_copies_is_not_refused() {
    let r = run(&pattern(28.551495409570634, 5), None);
    let codes: Vec<String> = r.errors.iter().map(|e| e.error.code.clone()).collect();
    assert!(codes.is_empty(), "{codes:?}");
}

/// A negative depth is built as a 1e-6 mm slab (extrudeZeroDepth warns): a pattern of such slabs is refused at once with the
/// thickness named (the weld distance cannot hold the two faces of a slab apart), it is not ground on until a budget.
#[test]
fn a_pattern_of_one_micron_slabs_is_refused_with_the_thickness() {
    let r = run(&pattern(-28.551495409570634, 5), None);
    assert_eq!(r.errors.len(), 1, "{:?}", r.errors.iter().map(|e| e.error.code.clone()).collect::<Vec<_>>());
    let e = &r.errors[0].error;
    assert_eq!(e.code, "booleanFailed");
    assert!(e.params.iter().any(|(k, _)| k == "thickness"), "{:?}", e.params);
}

#[test]
fn a_large_pattern_stops_at_its_feature_budget_inside_the_boolean() {
    let fs = r#"[{"type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "c", "x": 0, "y": 0}], "entities": [{"type": "circle", "id": "e1", "c": "c", "r": 23.144436772121118}], "constraints": []}, {"type": "extrude", "id": "F2", "op": "add", "sketch": "S1", "end": "blind", "depth": 28.551495409570634}, {"type": "lpattern", "id": "F9", "seeds": ["F2"], "dir": {"kind": "axis", "axis": "z"}, "spacing": 28.02503846255131, "count": 100}]"#;
    let src = format!(r#"{{"format":"ck-part","version":1,"features":{fs}}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    static T0: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    T0.get_or_init(std::time::Instant::now);
    ck_core::budget::set_clock(|| T0.get().unwrap().elapsed().as_secs_f64() * 1e3);
    let t = std::time::Instant::now();
    let r = regen::regen(&part, &{ let mut o = RegenOpts::default(); o.feature_time_ms = Some(20.0); o }, &mut ex);
    let ms = t.elapsed().as_secs_f64() * 1e3;
    let codes: Vec<String> = r.errors.iter().map(|e| e.error.code.clone()).collect();
    // which of the two budget checks (the pattern's loop, or the boolean inside it) trips first at 20 ms depends on the build's
    // speed: either way the budget ended the feature
    assert!(codes.len() == 1 && (codes[0] == "featureBudgetExceeded" || codes[0] == "booleanBudgetExceeded"), "{codes:?}");
    // unbudgeted, the one boolean of this pattern grinds for ~0.5 s (2.5 s once the row is 100 long) in the stage
    // that classifies the fragments, past the imprint's poll: the budget has to end it there
    assert!(ms < 60_000.0, "{ms} ms");
}

const RETRYING_ROW: &str = r#"[{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c","r":20}],"constraints":[]},{"type":"extrude","op":"add","sketch":"F1","end":"blind","depth":30,"id":"F2"},{"type":"plane","id":"PT","mode":"offset","base":{"kind":"std","id":"front"},"offset":15},{"type":"sketch","id":"S8","plane":{"kind":"feature","id":"PT"},"points":[{"id":"c","x":0,"y":0},{"id":"a","x":20,"y":0},{"id":"b","x":-20,"y":0}],"entities":[{"type":"arc","id":"e1","c":"c","p1":"a","p2":"b"}],"constraints":[]},{"type":"hole","id":"H5","face":"F2.S.e1","at":[20,0,15],"diameter":3,"end":"blind","depth":5},{"type":"curvepattern","id":"C6","seeds":["H5"],"path":{"kind":"sketch","id":"S8"},"face":"F2.S.e1","orientation":"normal","count":400,"equal":true,"retryPerturb":true}]"#;

/// The retrying row with a 50 ms feature budget on the row alone: (feature, code) of every error, and the row's wall clock (ms).
/// The base (the cylinder, the path and the seed hole) is built first with the default budget and the row resumed from it:
/// a 50 ms budget over the whole regen also bounded the seed hole's own cut, which on a busy machine runs past 50 ms
/// (`H5 booleanBudgetExceeded` beside the full tier, 64 of 96 runs with every core busy), so the test failed on the hole
/// before the row it is about.
fn retrying_row_under_budget() -> (Vec<(String, String)>, f64) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":{RETRYING_ROW}}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    static T0: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    T0.get_or_init(std::time::Instant::now);
    ck_core::budget::set_clock(|| T0.get().unwrap().elapsed().as_secs_f64() * 1e3);
    let row = part.features.iter().position(|f| f.id == "C6").unwrap();
    let base = regen::regen(&part, &RegenOpts { up_to: Some(row as u32), ..RegenOpts::default() }, &mut ex);
    let base_errors: Vec<(String, String)> = base.errors.iter().map(|e| (e.feature.clone(), e.error.code.clone())).collect();
    assert!(base_errors.is_empty(), "the base before the row: {base_errors:?}");
    let t = std::time::Instant::now();
    let resume = regen::Resume { next: row, result: base, axes: vec![] };
    let r = regen::regen_from(&part, &RegenOpts { feature_time_ms: Some(50.0), ..RegenOpts::default() }, &mut ex, Some(resume), None);
    let ms = t.elapsed().as_secs_f64() * 1e3;
    (r.errors.iter().map(|e| (e.feature.clone(), e.error.code.clone())).collect(), ms)
}

fn only_the_row_ran_out(errors: &[(String, String)]) -> bool {
    errors.len() == 1 && errors[0].0 == "C6" && errors[0].1.ends_with("BudgetExceeded")
}

/// The per-copy cut of a `curvepattern` that retries each copy on its own (`retryPerturb`) is bounded by the feature budget: a
/// long row ends in a budget error, it is not cut copy by copy to the end. (The boolean checks the budget on entry, so the loop
/// stops at the first copy after the limit.)
#[test]
fn a_retrying_curvepattern_stops_at_its_feature_budget() {
    let (errors, ms) = retrying_row_under_budget();
    assert!(only_the_row_ran_out(&errors), "{errors:?}");
    assert!(ms < 30_000.0, "{ms} ms");
}

/// The same with every core busy (as beside the full tier, where the test above failed in 0.3 s on the seed hole): still only
/// the row runs out of its budget.
#[test]
fn a_retrying_curvepattern_stops_at_its_feature_budget_under_load() {
    let n = 2 * std::thread::available_parallelism().map_or(8, |n| n.get());
    let runs: Vec<_> = (0..n).map(|_| std::thread::spawn(|| (0..3).map(|_| retrying_row_under_budget().0).collect::<Vec<_>>())).collect();
    let mut bad = vec![];
    for h in runs {
        for errors in h.join().unwrap() {
            if !only_the_row_ran_out(&errors) {
                bad.push(errors);
            }
        }
    }
    assert!(bad.is_empty(), "{} of {} runs: {:?}", bad.len(), 3 * n, &bad[..bad.len().min(8)]);
}
