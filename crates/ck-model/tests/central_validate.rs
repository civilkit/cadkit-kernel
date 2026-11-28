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
