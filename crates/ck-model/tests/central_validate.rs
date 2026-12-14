//! The central result check (`opts.validate`, features/central_validate.rs): a valid result gives no warning, a
//! damaged one gives `resultInvalid`, big bodies skip the deeper checks, `off` emits nothing, `error` refuses.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, RegenResult, ValidateMode};
use ck_model::Part;
use ck_topo::body::Body;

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

struct Run {
    res: RegenResult,
    body: Option<Body>,
}
impl Run {
    fn warnings(&self) -> Vec<String> {
        self.res.warnings.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect()
    }
    fn errors(&self) -> Vec<String> {
        self.res.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect()
    }
}

fn run(features: &str, validate: ValidateMode, corrupt: Option<fn(&mut Body)>) -> Run {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut brep = Brep::new();
    brep.corrupt_for_test = corrupt;
    let mut ex = Exec(brep);
    let res = regen::regen(&part, &RegenOpts { validate, ..RegenOpts::default() }, &mut ex);
    Run { res, body: ex.0.body.clone() }
}

/// A polygon with `n` corners (a rectangle for 4) on the top plane, extruded 10.
fn prism(n: usize) -> String {
    let pts: Vec<(f64, f64)> = if n == 4 {
        vec![(0.0, 0.0), (40.0, 0.0), (40.0, 30.0), (0.0, 30.0)]
    } else {
        (0..n).map(|i| (50.0 * (i as f64 * std::f64::consts::TAU / n as f64).cos(), 50.0 * (i as f64 * std::f64::consts::TAU / n as f64).sin())).collect()
    };
    let points: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    let lines: Vec<String> = (0..n).map(|i| format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % n)).collect();
    format!(
        r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"top"}},"points":[{}],"entities":[{}],"constraints":[]}},
         {{"type":"extrude","id":"F1","op":"add","sketch":"S1","end":"blind","depth":10}}"#,
        points.join(","),
        lines.join(",")
    )
}

fn drop_a_face(b: &mut Body) {
    let f = b.face_ids().next().unwrap();
    b.faces[f.idx()].alive = false;
    for l in b.faces[f.idx()].loops.clone() {
        b.loops[l.idx()].alive = false;
        for c in b.loops[l.idx()].coedges.clone() {
            b.coedges[c.idx()].alive = false;
        }
    }
}

fn turn_inside_out(b: &mut Body) {
    let all: Vec<_> = b.face_ids().collect();
    for f in all {
        ck_topo::orient::flip_face(b, f);
    }
}

#[test]
fn a_valid_result_gives_no_warning() {
    let r = run(&prism(4), ValidateMode::Warn, None);
    assert!(r.errors().is_empty() && r.warnings().is_empty(), "{:?} {:?}", r.errors(), r.warnings());
}

#[test]
fn an_open_result_gives_result_invalid_and_is_kept() {
    let r = run(&prism(4), ValidateMode::Warn, Some(drop_a_face));
    assert_eq!(r.warnings(), vec!["F1:resultInvalid"]);
    assert!(r.errors().is_empty());
    assert!(r.body.is_some());
    let w = &r.res.warnings[0].error;
    let p = |k: &str| w.params.iter().find(|(n, _)| n == k).map(|(_, v)| v.clone());
    assert!(p("check").and_then(|v| v.as_str().map(String::from)).is_some_and(|c| c.starts_with("SHELL_") || c.starts_with("LOOP_") || c.starts_with("EDGE_")));
    assert!(p("count").is_some() && p("entity").is_some());
}

#[test]
fn an_inside_out_result_gives_result_invalid() {
    let r = run(&prism(4), ValidateMode::Warn, Some(turn_inside_out));
    assert_eq!(r.warnings(), vec!["F1:resultInvalid"]);
    let d = r.res.warnings[0].error.params.iter().find(|(n, _)| n == "check").and_then(|(_, v)| v.as_str().map(String::from));
    assert_eq!(d.as_deref(), Some("VOLUME_NONPOSITIVE"));
}

#[test]
fn validate_off_emits_nothing() {
    let r = run(&prism(4), ValidateMode::Off, Some(drop_a_face));
    assert!(r.warnings().is_empty() && r.errors().is_empty(), "{:?} {:?}", r.errors(), r.warnings());
}

#[test]
fn validate_error_fails_the_feature_and_rolls_back() {
    let r = run(&prism(4), ValidateMode::Error, Some(drop_a_face));
    assert_eq!(r.errors(), vec!["F1:resultInvalid"]);
    assert!(r.warnings().is_empty());
    assert!(r.body.is_none(), "the damaged body must not be kept");
}

#[test]
fn a_big_body_skips_the_deeper_checks() {
    // a tier-2 fault (a vertex off its edge curve) is found on a small body and not on a big one
    fn nudge_vertex(b: &mut Body) {
        let v = b.edges.iter().find(|e| true && e.t1 > e.t0).map(|e| e.v0).unwrap();
        b.vertices[v.idx()].p.z += 0.01;
    }
    let small = run(&prism(4), ValidateMode::Warn, Some(nudge_vertex));
    assert_eq!(small.warnings(), vec!["F1:resultSuspect"], "{:?}", small.warnings());
    let big = run(&prism(320), ValidateMode::Warn, Some(nudge_vertex));
    assert!(big.body.as_ref().unwrap().num_faces() >= ck_model::features::central_validate::DEEP_FACES);
    assert!(big.warnings().is_empty(), "{:?}", big.warnings());
}

#[test]
fn a_fault_already_present_is_not_blamed_on_the_next_feature() {
    // the first feature's body is damaged (reported once); a later harmless feature adds no message
    let two = format!(
        r#"{},{{"type":"sketch","id":"S2","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"a","x":5,"y":5}},{{"id":"b","x":10,"y":5}},{{"id":"c","x":10,"y":10}},{{"id":"d","x":5,"y":10}}],
          "entities":[{{"type":"line","id":"l1","p1":"a","p2":"b"}},{{"type":"line","id":"l2","p1":"b","p2":"c"}},{{"type":"line","id":"l3","p1":"c","p2":"d"}},{{"type":"line","id":"l4","p1":"d","p2":"a"}}],"constraints":[]}},
         {{"type":"extrude","id":"F2","op":"cut","sketch":"S2","end":"blind","depth":4}}"#,
        prism(4)
    );
    fn only_first(b: &mut Body) {
        // damage the body only while it still has the 6 faces of the plate
        if b.num_faces() == 6 {
            drop_a_face(b)
        }
    }
    let r = run(&two, ValidateMode::Warn, Some(only_first));
    assert_eq!(r.warnings().iter().filter(|w| w.starts_with("F1:")).count(), 1, "{:?}", r.warnings());
    assert!(r.warnings().iter().all(|w| !w.starts_with("F2:")), "{:?}", r.warnings());
}

#[test]
fn the_option_parses() {
    let p = |s: &str| RegenOpts::from_json(Some(&ck_json::parse(s).unwrap())).validate;
    assert_eq!(p(r#"{}"#), ValidateMode::Warn);
    assert_eq!(p(r#"{"validate":"off"}"#), ValidateMode::Off);
    assert_eq!(p(r#"{"validate":false}"#), ValidateMode::Off);
    assert_eq!(p(r#"{"validate":"error"}"#), ValidateMode::Error);
    assert_eq!(p(r#"{"validate":"bogus"}"#), ValidateMode::Warn);
}

/// Cost of the check (diagnostic, run by hand): `cargo test -p ck-model --profile fast --test central_validate -- --ignored --nocapture`.
#[test]
#[ignore = "diagnostic: timing print-out"]
fn cost_of_the_check() {
    for (name, n) in [("plate", 4usize), ("625-face prism", 623)] {
        let src = prism(n);
        let time = |mode| {
            let reps = 20;
            let t = std::time::Instant::now();
            for _ in 0..reps {
                run(&src, mode, None);
            }
            t.elapsed().as_secs_f64() * 1000.0 / reps as f64
        };
        let (off, warn) = (time(ValidateMode::Off), time(ValidateMode::Warn));
        println!("{name}: off {off:.2} ms, warn {warn:.2} ms, check {:.2} ms", warn - off);
    }
}

/// Regression: a feature whose result is open or inside out is named, with the first fault, however the feature got there.
#[test]
fn the_warning_names_the_first_fault() {
    for (hook, check) in [(drop_a_face as fn(&mut Body), "SHELL_OPEN"), (turn_inside_out, "VOLUME_NONPOSITIVE")] {
        let r = run(&prism(4), ValidateMode::Warn, Some(hook));
        let p = |k: &str| r.res.warnings[0].error.params.iter().find(|(n, _)| n == k).map(|(_, v)| v.clone());
        let c = p("check").and_then(|v| v.as_str().map(String::from)).unwrap_or_default();
        assert!(c == check || ck_check::is_tier1(&c), "{c}");
        assert!(p("count").and_then(|v| v.as_f64()).is_some_and(|n| n >= 1.0));
    }
}

thread_local! {
    static NOW: std::cell::Cell<f64> = const { std::cell::Cell::new(0.0) };
    static LATE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}
/// A fake host clock: still until armed, then 1000 ms per reading, so any limit has run out by the second reading.
fn fake_clock() -> f64 {
    NOW.with(|t| {
        if LATE.with(|l| l.get()) {
            t.set(t.get() + 1000.0);
        }
        t.get()
    })
}
fn inside_out_on_a_slow_clock(b: &mut Body) {
    turn_inside_out(b);
    LATE.with(|l| l.set(true));
}

/// when the clock ran out before tier 1 finished, the verdict is "not judged" (one `resultUnchecked`
/// warning), not "0 faults", and the next feature is not blamed for what the unchecked one left.
#[test]
fn a_tier1_stage_skipped_on_the_clock_is_not_judged() {
    ck_core::budget::set_clock(fake_clock);
    let r = run(&prism(4), ValidateMode::Warn, Some(inside_out_on_a_slow_clock));
    assert_eq!(r.warnings(), vec!["F1:resultUnchecked"], "{:?}", r.warnings());
    // error mode does not refuse what it could not judge
    LATE.with(|l| l.set(false));
    let r = run(&prism(4), ValidateMode::Error, Some(inside_out_on_a_slow_clock));
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    assert_eq!(r.warnings(), vec!["F1:resultUnchecked"], "{:?}", r.warnings());
    // the same body on a clock that keeps time is judged
    LATE.with(|l| l.set(false));
    let r = run(&prism(4), ValidateMode::Warn, Some(turn_inside_out));
    assert_eq!(r.warnings(), vec!["F1:resultInvalid"], "{:?}", r.warnings());
}

/// A blend is held to a valid result in the default (`warn`) mode: a fillet whose body comes out damaged (open, or a vertex
/// 0.05 off its edge, past the blend's weld accuracy) is refused with `blendResultInvalid` naming the check, and the body
/// stays the valid input; a vertex 2e-3 off keeps the `resultSuspect` warning.
/// It was reported as a success (`resultInvalid` / `resultSuspect` only as warnings) with the invalid body kept.
#[test]
fn a_blend_with_an_invalid_result_is_refused_in_warn_mode() {
    let fillet = format!(r#"{},{{"type":"fillet","id":"FI","radius":2,"edges":[{{"faces":["F1.S.e0","F1.S.e1"]}}]}}"#, prism(4));
    // (the hooks damage only the filleted body: the plate has 6 faces, the fillet adds one)
    fn open_after_fillet(b: &mut Body) {
        if b.num_faces() == 7 {
            drop_a_face(b)
        }
    }
    fn vertex_off_after_fillet(b: &mut Body) {
        if b.num_faces() == 7 {
            let v = b.edges.iter().find(|e| e.t1 > e.t0).map(|e| e.v0).unwrap();
            b.vertices[v.idx()].p.z += 0.05;
        }
    }
    // (a vertex 2e-3 off: within the blend's weld accuracy, kept with the warning)
    fn vertex_slightly_off_after_fillet(b: &mut Body) {
        if b.num_faces() == 7 {
            let v = b.edges.iter().find(|e| e.t1 > e.t0).map(|e| e.v0).unwrap();
            b.vertices[v.idx()].p.z += 0.002;
        }
    }
    let slight = run(&fillet, ValidateMode::Warn, Some(vertex_slightly_off_after_fillet));
    assert!(slight.errors().is_empty(), "{:?}", slight.errors());
    assert_eq!(slight.warnings(), vec!["FI:resultSuspect"]);
    let clean = run(&fillet, ValidateMode::Warn, None);
    assert!(clean.errors().is_empty() && clean.warnings().is_empty(), "{:?} {:?}", clean.errors(), clean.warnings());
    for hook in [open_after_fillet as fn(&mut Body), vertex_off_after_fillet] {
        let r = run(&fillet, ValidateMode::Warn, Some(hook));
        assert_eq!(r.errors(), vec!["FI:blendResultInvalid"], "warnings {:?}", r.warnings());
        assert!(r.warnings().iter().all(|w| !w.starts_with("FI:")), "{:?}", r.warnings());
        let b = r.body.as_ref().expect("the input body is kept");
        assert_eq!(b.num_faces(), 6);
        assert!(ck_check::validate(b, 1e-6).is_empty());
        let check = r.res.errors[0].error.params.iter().find(|(n, _)| n == "check").and_then(|(_, v)| v.as_str().map(String::from));
        assert!(check.is_some(), "the refusal names the failing check");
    }
    // `off` stays off
    let r = run(&fillet, ValidateMode::Off, Some(open_after_fillet));
    assert!(r.errors().is_empty(), "{:?}", r.errors());
}

/// A small part: a 20 x 20 x 10 plate with a round boss and a through hole.
fn small_part() -> String {
    r#"{"format":"ck-part","version":1,"features":[
 {"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"a","x":0,"y":0},{"id":"b","x":20,"y":0},{"id":"c","x":20,"y":20},{"id":"d","x":0,"y":20}],"entities":[{"type":"line","id":"e1","p1":"a","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"c"},{"type":"line","id":"e3","p1":"c","p2":"d"},{"type":"line","id":"e4","p1":"d","p2":"a"}],"constraints":[]},
 {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10},
 {"type":"sketch","id":"F3","plane":{"kind":"std","id":"top"},"points":[{"id":"o","x":10,"y":10}],"entities":[{"type":"circle","id":"e1","c":"o","r":5}],"constraints":[]},
 {"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"blind","depth":16},
 {"type":"sketch","id":"F5","plane":{"kind":"std","id":"top"},"points":[{"id":"o","x":10,"y":10}],"entities":[{"type":"circle","id":"e1","c":"o","r":2}],"constraints":[]},
 {"type":"extrude","id":"F6","op":"cut","sketch":"F5","end":"throughBoth"}]}"#
        .to_string()
}

/// Inserts of the small part at x offsets `dx` (the plate is 20 wide: 20 apart touches, less overlaps).
fn inserts(dx: &[f64]) -> String {
    let p = small_part();
    dx.iter()
        .enumerate()
        .map(|(i, x)| {
            let fixed = if i == 0 { r#","fixed":true"# } else { "" };
            format!(r#"{{"type":"insertPart","id":"F{}","name":"P{}","part":{p},"dx":{x},"dy":0{fixed}}}"#, i + 1, i + 1)
        })
        .collect::<Vec<_>>()
        .join(",")
}

/// `run` with the whole-body check forced or not; also the verdict left and how many results were judged by their appended part.
fn run_check(features: &str, validate: ValidateMode, corrupt: Option<fn(&mut Body)>, whole: bool) -> (Run, String, usize) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut brep = Brep::new();
    brep.corrupt_for_test = corrupt;
    brep.whole_check_for_test = whole;
    let mut ex = Exec(brep);
    let res = regen::regen(&part, &RegenOpts { validate, ..RegenOpts::default() }, &mut ex);
    let v = format!("{:?}", ex.0.validated);
    let n = ex.0.appended_checks;
    (Run { res, body: ex.0.body.clone() }, v, n)
}

fn drop_last_face(b: &mut Body) {
    let f = b.face_ids().last().unwrap();
    b.faces[f.idx()].alive = false;
    for l in b.faces[f.idx()].loops.clone() {
        b.loops[l.idx()].alive = false;
        for c in b.loops[l.idx()].coedges.clone() {
            b.coedges[c.idx()].alive = false;
        }
    }
}

fn last_lump_inside_out(b: &mut Body) {
    let l = b.lump_ids().last().unwrap();
    for f in ck_topo::mass::lump_faces(b, l) {
        ck_topo::orient::flip_face(b, f);
    }
}

/// An assembly of inserted parts (apart, touching, overlapping, coincident) is judged the same whether each insert's result
/// is checked whole or by the part it appended: same warnings, errors, body and verdict, with and without a damaged part
/// (the new part, or the parts already there), in warn and error mode. Without damage, every insert after the first is
/// judged by its part alone.
#[test]
fn inserted_parts_are_judged_the_same_by_their_part_alone_as_by_the_whole_body() {
    let feats = inserts(&[0.0, 60.0, 20.0, 10.0, 0.0, 200.0]);
    let hooks: [(&str, Option<fn(&mut Body)>); 4] =
        [("none", None), ("new part open", Some(drop_last_face)), ("new part inside out", Some(last_lump_inside_out)), ("first part open", Some(drop_a_face))];
    for mode in [ValidateMode::Warn, ValidateMode::Error] {
        for (what, hook) in hooks {
            let (a, va, na) = run_check(&feats, mode, hook, false);
            let (b, vb, nb) = run_check(&feats, mode, hook, true);
            assert_eq!(nb, 0);
            assert_eq!(a.warnings(), b.warnings(), "{what} {mode:?}");
            assert_eq!(a.errors(), b.errors(), "{what} {mode:?}");
            assert_eq!(format!("{:?}", a.res.warnings), format!("{:?}", b.res.warnings), "{what} {mode:?}");
            assert_eq!(format!("{:?}", a.res.errors), format!("{:?}", b.res.errors), "{what} {mode:?}");
            assert_eq!(va, vb, "{what} {mode:?}");
            assert!(a.body == b.body, "{what} {mode:?}");
            match what {
                "none" => {
                    assert_eq!(na, 5, "{mode:?}");
                    assert!(a.warnings().is_empty() && a.errors().is_empty(), "{:?} {:?}", a.warnings(), a.errors());
                }
                _ => {
                    assert_eq!(na, 0, "{what} {mode:?}: a damaged result is judged whole");
                    assert!(!a.warnings().is_empty() || !a.errors().is_empty(), "{what} {mode:?}");
                }
            }
        }
    }
}

/// `run` with only the deciding checks (as a nested part's regen) or every check: (errors in full, warnings of the blends
/// and inserts, the body's key).
fn run_deciding(features: &str, corrupt: Option<fn(&mut Body)>, only_deciding: bool) -> (String, Vec<String>, String) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut brep = Brep::new();
    brep.corrupt_for_test = corrupt;
    brep.only_deciding_checks = only_deciding;
    let mut ex = Exec(brep);
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let deciding: Vec<&str> = part.features.iter().filter(|f| matches!(f.type_name.as_str(), "fillet" | "chamfer" | "insertPart")).map(|f| f.id.as_str()).collect();
    let warnings = res.warnings.iter().filter(|w| deciding.contains(&w.feature.as_str())).map(|w| format!("{w:?}")).collect();
    let key = format!("{:?}", ex.0.body.as_ref().map(ck_model::features::central_validate::key));
    (format!("{:?}", res.errors), warnings, key)
}

/// Only the deciding checks (a nested part's regen, `Brep::only_deciding_checks`): a blend after unjudged features is held
/// to exactly what it is held to when every result is judged (its baseline is the verdict the skipped feature would have
/// left), whether the blend's own result is damaged (refused), slightly off (kept with the warning) or valid, the body
/// before it is invalid (an open cut, a block inside out), or a feature before it failed; the errors and the body are the same both ways.
#[test]
fn only_the_deciding_checks_give_the_same_errors_blend_verdicts_and_bodies() {
    fn open_at_7(b: &mut Body) {
        if b.num_faces() == 7 {
            drop_last_face(b)
        }
    }
    fn vertex_off_at_7(b: &mut Body) {
        if b.num_faces() == 7 {
            let v = b.edges.iter().find(|e| e.t1 > e.t0).map(|e| e.v0).unwrap();
            b.vertices[v.idx()].p.z += 0.05;
        }
    }
    fn vertex_slightly_off_at_7(b: &mut Body) {
        if b.num_faces() == 7 {
            let v = b.edges.iter().find(|e| e.t1 > e.t0).map(|e| e.v0).unwrap();
            b.vertices[v.idx()].p.z += 0.002;
        }
    }
    let fillet = r#"{"type":"fillet","id":"FI","radius":2,"edges":[{"faces":["F1.S.e0","F1.S.e1"]}]}"#;
    let chamfer = r#"{"type":"chamfer","id":"CH","distance":1,"edges":[{"faces":["F1.C1","F1.S.e2"],"at":[20,30,10]}]}"#;
    let hole = r#"{"type":"sketch","id":"S2","plane":{"kind":"std","id":"top"},"points":[{"id":"o","x":30,"y":15}],"entities":[{"type":"circle","id":"e1","c":"o","r":3}],"constraints":[]},
         {"type":"extrude","id":"F2","op":"cut","sketch":"S2","end":"throughBoth"}"#;
    let failing = r#"{"type":"extrude","id":"F3","op":"add","sketch":"S9","end":"blind","depth":5}"#;
    // a separate block as a new body: 12 faces with the plate (the hook turns it inside out there), then the fillet (13)
    let block = r#"{"type":"sketch","id":"S3","plane":{"kind":"std","id":"top"},"points":[{"id":"a","x":60,"y":0},{"id":"b","x":70,"y":0},{"id":"c","x":70,"y":10},{"id":"d","x":60,"y":10}],"entities":[{"type":"line","id":"e1","p1":"a","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"c"},{"type":"line","id":"e3","p1":"c","p2":"d"},{"type":"line","id":"e4","p1":"d","p2":"a"}],"constraints":[]},
         {"type":"extrude","id":"F4","op":"newBody","sketch":"S3","end":"blind","depth":10}"#;
    fn block_inside_out_at_12(b: &mut Body) {
        if b.num_faces() == 12 {
            last_lump_inside_out(b)
        }
    }
    let docs = [
        format!("{},{fillet},{chamfer}", prism(4)),
        format!("{},{hole},{chamfer}", prism(4)),
        format!("{},{failing},{fillet}", prism(4)),
        format!("{},{chamfer},{hole},{fillet}", prism(4)),
        inserts(&[0.0, 30.0]),
        format!("{},{block},{fillet}", prism(4)),
    ];
    let hooks: [(&str, Option<fn(&mut Body)>); 5] =
        [("none", None), ("open", Some(open_at_7)), ("vertex off", Some(vertex_off_at_7)), ("vertex slightly off", Some(vertex_slightly_off_at_7)), ("block inside out", Some(block_inside_out_at_12))];
    let mut refused = 0;
    for (i, doc) in docs.iter().enumerate() {
        for (what, hook) in hooks {
            let every = run_deciding(doc, hook, false);
            let deciding = run_deciding(doc, hook, true);
            assert_eq!(every, deciding, "doc {i}, {what}");
            refused += every.0.matches("blendResultInvalid").count();
            if i == 5 && what == "block inside out" {
                // the fillet's result keeps the block's fault, which it did not add: kept, not refused
                assert_eq!(every.0, "[]", "{:?}", every);
            }
        }
    }
    assert!(refused >= 2, "the damaged blends must be refused ({refused})");
}
