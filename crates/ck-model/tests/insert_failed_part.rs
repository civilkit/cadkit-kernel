//! A part inserted into an assembly that fails to build keeps its place: the body its own build reached (the features
//! that built, the failing ones left out) is placed as the component, marked `partial`, when it passes every check of the
//! central check run in full under a work limit (never the clock), and the insert still reports `insertPartErrors`. It is
//! not placed (`notPlaced` in plain words, `notPlacedDetail` for developers) when that check finds a fault or is cut short,
//! when a feature of the part ran out of time, when the part's first solid feature failed, or when the placed part does
//! not check clean in the assembly. The check of the next feature keeps its baseline after a placed failed part.
use std::cell::Cell;

use ck_json::Json;
use ck_model::features::{mate, Brep};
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

/// A 10 x 10 x 5 box (500 mm³), the features of a part document without its closing `]}`.
const BOX: &str = r#"{"format":"ck-part","version":1,"features":[
{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":1,"y":1},{"id":"p2","x":11,"y":1},{"id":"p3","x":11,"y":11},{"id":"p4","x":1,"y":11}],
"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":5}"#;

/// A feature that fails: an extrude of a sketch that does not exist.
const FAILS: &str = r#",{"type":"extrude","id":"F3","op":"add","sketch":"NOPE","end":"blind","depth":5}"#;

const TOP: &str = r#"{"kind":"std","id":"top"}"#;

fn rect(sk: &str, ext: &str, x: f64, y: f64, w: f64, h: f64, op: &str, end: &str) -> String {
    let p = [(x, y), (x + w, y), (x + w, y + h), (x, y + h)];
    let pts: Vec<String> = p.iter().enumerate().map(|(i, (a, b))| format!(r#"{{"id":"p{i}","x":{a},"y":{b}}}"#)).collect();
    let es: Vec<String> = (0..4).map(|i| format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % 4)).collect();
    format!(
        r#"{{"type":"sketch","id":"{sk}","plane":{TOP},"points":[{}],"entities":[{}],"constraints":[]}},{{"type":"extrude","id":"{ext}","op":"{op}","sketch":"{sk}",{end}}}"#,
        pts.join(","),
        es.join(",")
    )
}

fn circle(sk: &str, ext: &str, x: f64, y: f64, r: f64, op: &str, end: &str) -> String {
    format!(
        r#"{{"type":"sketch","id":"{sk}","plane":{TOP},"points":[{{"id":"o","x":{x},"y":{y}}}],"entities":[{{"type":"circle","id":"e1","c":"o","r":{r}}}],"constraints":[]}},{{"type":"extrude","id":"{ext}","op":"{op}","sketch":"{sk}",{end}}}"#
    )
}

const BLIND10: &str = r#""end":"blind","depth":10"#;
const THROUGH: &str = r#""end":"throughBoth""#;

fn part(features: &[String]) -> String {
    format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","))
}

fn ins(id: &str, p: &str, extra: &str) -> String {
    format!(r#"{{"type":"insertPart","id":"{id}","name":"{id}","part":{p}{extra}}}"#)
}

fn asm(fs: &[String]) -> String {
    format!(r#"{{"format":"ck-part","version":1,"kind":"assembly","features":[{}]}}"#, fs.join(","))
}

struct Run {
    res: RegenResult,
    volume: f64,
    components: Vec<Json>,
    appended_checks: usize,
}

impl Run {
    fn errors(&self) -> Vec<String> {
        self.res.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.code)).collect()
    }
    fn param(&self, feature: &str, k: &str) -> Option<Json> {
        let e = self.res.errors.iter().find(|e| e.feature == feature)?;
        e.error.params.iter().find(|(n, _)| n == k).map(|(_, v)| v.clone())
    }
    fn text(&self, feature: &str, k: &str) -> String {
        self.param(feature, k).and_then(|v| v.as_str().map(str::to_string)).unwrap_or_default()
    }
    fn cause(&self) -> String {
        let wire = self.res.errors[0].error.wire_params(ck_model::messages::Sev::Error);
        wire.iter().find(|(k, _)| k == "cause").and_then(|(_, v)| v.as_str().map(str::to_string)).unwrap_or_default()
    }
    /// Everything a client sees, for comparing two runs.
    fn reply(&self) -> String {
        let errs: Vec<String> = self.res.errors.iter().map(|e| format!("{}:{} {}", e.feature, e.error.code, ck_json::to_string(&Json::Obj(e.error.wire_params(ck_model::messages::Sev::Error))))).collect();
        let warns: Vec<String> = self.res.warnings.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect();
        format!("{errs:?} {warns:?} {:?} {:.6}", self.components.iter().map(ck_json::to_string).collect::<Vec<_>>(), self.volume)
    }
}

fn run_doc(src: &str, validate: ValidateMode, outer_hook: Option<fn(&mut Body)>) -> Run {
    let part = Part::parse(src).unwrap();
    let mut brep = Brep::new();
    brep.corrupt_for_test = outer_hook;
    let mut ex = Exec(brep);
    let res = regen::regen(&part, &RegenOpts { validate, ..RegenOpts::default() }, &mut ex);
    let volume = ex.0.body.as_ref().map(|b| ck_topo::mass::mass_props(b).volume).unwrap_or(0.0);
    Run { res, volume, components: ex.0.components_json(), appended_checks: ex.0.appended_checks }
}

/// An assembly of `inserts`, each `(id, extra features of the box part, extra insert fields)`.
fn run(inserts: &[(&str, &str, &str)]) -> Run {
    let fs: Vec<String> = inserts.iter().map(|(id, extra, fields)| format!(r#"{{"type":"insertPart","id":"{id}","name":"{id}","part":{BOX}{extra}]}}{fields}}}"#)).collect();
    run_doc(&format!(r#"{{"format":"ck-part","version":1,"kind":"assembly","features":[{}]}}"#, fs.join(",")), ValidateMode::Warn, None)
}

fn partial(c: &Json) -> bool {
    matches!(c.get("partial"), Some(Json::Bool(true)))
}

#[test]
fn a_part_that_fails_keeps_the_body_it_reached_and_reports_the_error() {
    let r = run(&[("F4", "", "")]);
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    assert_eq!(r.components.len(), 1);
    assert!(!partial(&r.components[0]) && r.components[0].get("partial").is_none(), "a part that builds carries no flag");
    assert!((r.volume - 500.0).abs() < 1e-6, "{}", r.volume);
    // a second extrude from a sketch that does not exist fails; the first box is still placed, and the error says so
    let r = run(&[("F4", FAILS, "")]);
    assert_eq!(r.errors(), vec!["F4: insertPartErrors".to_string()]);
    assert_eq!(r.text("F4", "detail"), "F3: missingSketch");
    assert_eq!(r.param("F4", "shownFaces").and_then(|v| v.as_f64()), Some(6.0));
    assert!(r.param("F4", "notPlaced").is_none());
    assert_eq!(r.components.len(), 1, "the failed part is still a component");
    assert!(partial(&r.components[0]), "{}", ck_json::to_string(&r.components[0]));
    assert!((r.volume - 500.0).abs() < 1e-6, "the box before the failing feature is on screen: {}", r.volume);
    let cause = r.cause();
    assert!(cause.contains("as far as it builds"), "{cause}");
}

/// The body placed is the one the part itself shows: a feature after the failing one that builds is in it.
#[test]
fn the_placed_body_has_every_feature_that_built() {
    let later = r#",{"type":"extrude","id":"F5","op":"add","sketch":"F1","end":"blind","depth":7}"#;
    let r = run(&[("F4", &format!("{FAILS}{later}"), "")]);
    assert_eq!(r.errors(), vec!["F4: insertPartErrors".to_string()]);
    assert_eq!(r.components.len(), 1);
    assert!((r.volume - 700.0).abs() < 1e-6, "the box grown to 7 by the extrude after the failing one: {}", r.volume);
}

fn drop_a_face(b: &mut Body) {
    let f = b.face_ids().next().unwrap();
    b.faces[f.idx()].alive = false;
}

/// A reached body that does not check clean (here every nested result loses a face, which the part's own regen does not
/// judge) is not placed: no component, no geometry, and the error says why in plain words.
#[test]
fn a_reached_body_with_a_fault_is_not_placed() {
    mate::set_nested_test_hooks(false, Some(drop_a_face));
    let r = run(&[("F4", FAILS, "")]);
    mate::set_nested_test_hooks(false, None);
    assert_eq!(r.errors(), vec!["F4: insertPartErrors".to_string()]);
    assert!(r.components.is_empty(), "a faulty reached body is not placed");
    assert_eq!(r.volume, 0.0);
    assert!(r.param("F4", "shownFaces").is_none());
    assert_eq!(r.text("F4", "notPlaced"), "what it builds is not a valid solid");
    // the first fault the check names (the open box breaks Euler's count first)
    assert!(r.text("F4", "notPlacedDetail").contains("euler"), "{}", r.text("F4", "notPlacedDetail"));
    assert_eq!(r.cause(), "The inserted part has features that don't build, and it is not shown: what it builds is not a valid solid.");
}

/// A placed failed part is judged like an insert that builds, so the verdict stays linked: the next insert is still judged
/// by its appended part alone, and the two parts make one 1000 mm³ assembly with no warning.
#[test]
fn the_check_after_a_placed_failed_part_keeps_its_baseline() {
    let r = run(&[("F4", FAILS, ""), ("F6", "", r#","dx":50"#)]);
    assert_eq!(r.errors(), vec!["F4: insertPartErrors".to_string()]);
    assert_eq!(r.components.len(), 2);
    assert!(partial(&r.components[0]) && !partial(&r.components[1]));
    assert!((r.volume - 1000.0).abs() < 1e-6, "{}", r.volume);
    assert_eq!(r.appended_checks, 1, "the insert after the failed part is judged against the failed part's verdict");
    assert!(r.res.warnings.is_empty(), "{:?}", r.res.warnings.iter().map(|w| &w.error.code).collect::<Vec<_>>());
}

thread_local! {
    static NOW: Cell<f64> = const { Cell::new(1000.0) };
    static STEP: Cell<f64> = const { Cell::new(0.0) };
    static ARM: Cell<f64> = const { Cell::new(0.0) };
}
fn fake_clock() -> f64 {
    NOW.with(|t| {
        t.set(t.get() + STEP.with(|s| s.get()));
        t.get()
    })
}
/// At 7 faces (a plate with its hole): one vertex 0.05 mm off, and from then on the clock runs at ARM ms a reading.
fn off_and_slow_at_7(b: &mut Body) {
    if b.num_faces() == 7 {
        let v = b.edges.iter().find(|e| e.t1 > e.t0).map(|e| e.v0).unwrap();
        b.vertices[v.idx()].p.z += 0.05;
        STEP.with(|s| s.set(ARM.with(|a| a.get())));
    }
}

/// `src` regenerated in a thread of its own on the fake clock, with the nested hook armed at `arm` ms a reading.
fn clocked(src: String, arm: f64, hook: fn(&mut Body)) -> Run {
    std::thread::Builder::new()
        .stack_size(64 << 20)
        .spawn(move || {
            ck_core::budget::set_clock(fake_clock);
            NOW.with(|t| t.set(1000.0));
            ARM.with(|a| a.set(arm));
            STEP.with(|s| s.set(0.0));
            mate::set_nested_test_hooks(false, Some(hook));
            let r = run_doc(&src, ValidateMode::Warn, None);
            mate::set_nested_test_hooks(false, None);
            r
        })
        .unwrap()
        .join()
        .unwrap()
}

/// The placement check does not read the clock: a plate whose hole left a vertex 0.05 mm off, then a failing feature,
/// gives the same refusal on a fast machine (0 ms a reading), a busy one (40) and a slow one (120). The check of the
/// central check judged by the clock placed it, with no warning, at 40 ms a reading.
#[test]
fn placement_does_not_depend_on_the_clock() {
    let holed_then_fails = part(&[
        rect("F1", "F2", 0.0, 0.0, 40.0, 30.0, "add", BLIND10),
        circle("F3", "F4", 10.0, 10.0, 3.0, "cut", THROUGH),
        r#"{"type":"extrude","id":"F7","op":"add","sketch":"NOPE","end":"blind","depth":5}"#.to_string(),
    ]);
    let doc = asm(&[ins("I1", &holed_then_fails, r#","fixed":true"#)]);
    let runs: Vec<Run> = [0.0, 40.0, 120.0].iter().map(|&arm| clocked(doc.clone(), arm, off_and_slow_at_7)).collect();
    for (r, arm) in runs.iter().zip([0, 40, 120]) {
        assert!(r.components.is_empty() && r.volume == 0.0, "{arm} ms: {}", r.reply());
        assert_eq!(r.text("I1", "notPlaced"), "what it builds is not a valid solid", "{arm} ms: {}", r.reply());
        assert!(r.text("I1", "notPlacedDetail").contains("vertex_off_curve"), "{arm} ms: {}", r.reply());
    }
    assert_eq!(runs[0].reply(), runs[1].reply());
    assert_eq!(runs[0].reply(), runs[2].reply());
}

/// At 7 faces the clock jumps far past every time limit: the part's next feature runs out of time, and what it reached
/// is not placed (it would depend on the machine).
fn out_of_time_at_7(b: &mut Body) {
    if b.num_faces() == 7 {
        STEP.with(|s| s.set(1.0e9));
    }
}

#[test]
fn a_part_that_ran_out_of_time_is_not_placed() {
    let doc = asm(&[ins("I1", &part(&[rect("F1", "F2", 0.0, 0.0, 40.0, 30.0, "add", BLIND10), circle("F3", "F4", 10.0, 10.0, 3.0, "cut", THROUGH), circle("F5", "F6", 30.0, 20.0, 3.0, "cut", THROUGH)]), "")]);
    let r = clocked(doc, 0.0, out_of_time_at_7);
    assert!(!r.res.errors.is_empty(), "{}", r.reply());
    assert!(r.components.is_empty() && r.volume == 0.0, "{}", r.reply());
}

/// The part's first solid feature fails and a separate block after it builds: the block is not the part, so nothing is
/// placed; a part where nothing builds places nothing either.
#[test]
fn a_part_whose_first_solid_feature_fails_is_not_placed() {
    let base_fails = part(&[
        rect("F1", "F2", 0.0, 0.0, 40.0, 30.0, "add", BLIND10).replace(r#""sketch":"F1""#, r#""sketch":"NOPE""#),
        rect("F3", "F4", 50.0, 0.0, 5.0, 5.0, "add", BLIND10),
    ]);
    let r = run_doc(&asm(&[ins("I1", &base_fails, "")]), ValidateMode::Warn, None);
    assert_eq!(r.errors(), vec!["I1: insertPartErrors".to_string()]);
    assert!(r.components.is_empty() && r.volume == 0.0, "{}", r.reply());
    assert_eq!(r.text("I1", "notPlaced"), "its first solid feature did not build");
    let nothing = part(&[r#"{"type":"extrude","id":"F2","op":"add","sketch":"NOPE","end":"blind","depth":5}"#.to_string()]);
    let r = run_doc(&asm(&[ins("I1", &nothing, "")]), ValidateMode::Warn, None);
    assert!(r.components.is_empty() && r.param("I1", "notPlaced").is_none() && r.param("I1", "shownFaces").is_none(), "{}", r.reply());
}

/// A failing part inside a sub-assembly: the error names the path down to the feature that failed; the sub-assembly is
/// placed (its first component failing is not a stand-in for it), marked partial.
#[test]
fn a_failure_inside_a_sub_assembly_names_its_path() {
    let bracket = part(&[rect("F1", "F2", 0.0, 0.0, 40.0, 30.0, "add", BLIND10), circle("F3", "F4", 10.0, 10.0, 3.0, "cut", THROUGH).replace(r#""sketch":"F3""#, r#""sketch":"NOPE""#)]);
    let pin = part(&[circle("F1", "F2", 0.0, 0.0, 2.9, "add", r#""end":"blind","depth":20"#)]);
    let sub = asm(&[ins("J1", &bracket, r#","fixed":true"#), ins("J2", &pin, r#","dx":100"#)]);
    let r = run_doc(&asm(&[ins("I1", &sub, r#","fixed":true"#)]), ValidateMode::Warn, None);
    assert_eq!(r.errors(), vec!["I1: insertPartErrors".to_string()]);
    assert_eq!(r.text("I1", "detail"), "J1: insertPartErrors");
    assert_eq!(r.text("I1", "innerDetail"), "J1 > F4: missingSketch");
    assert_eq!(r.components.len(), 1);
    assert!(partial(&r.components[0]));
}

/// The placed part is checked again in the assembly (the central check): when that refuses it (error mode) or finds a fault
/// (warn mode), it is taken off again, with no warning left about a body that is not there. Here a test hook drops a
/// face of the placed part after the placement check passed.
#[test]
fn a_placed_part_that_does_not_check_clean_in_the_assembly_is_taken_off() {
    for mode in [ValidateMode::Error, ValidateMode::Warn] {
        let r = run_doc(&asm(&[ins("I1", &format!("{BOX}{FAILS}]}}"), "")]), mode, Some(drop_a_face));
        assert_eq!(r.errors(), vec!["I1: insertPartErrors".to_string()], "{mode:?}");
        assert!(r.components.is_empty() && r.volume == 0.0, "{mode:?}: {}", r.reply());
        assert!(r.param("I1", "shownFaces").is_none(), "{mode:?}");
        assert_eq!(r.text("I1", "notPlaced"), "what it builds is not a valid solid", "{mode:?}");
        assert!(r.res.warnings.is_empty(), "{mode:?}: {}", r.reply());
    }
}

/// What a regen leaves in the assembly: (component ids, their face ranges, the appended-body face and edge ranges, the
/// body's face count, the errors, the warnings).
fn asm_state(src: &str, mode: ValidateMode, hook: Option<fn(&mut Body)>) -> (Vec<String>, Vec<(usize, usize)>, usize, usize, usize, Vec<String>, Vec<String>) {
    let part = Part::parse(src).unwrap();
    let mut brep = Brep::new();
    brep.corrupt_for_test = hook;
    let mut ex = Exec(brep);
    let res = regen::regen(&part, &RegenOpts { validate: mode, ..RegenOpts::default() }, &mut ex);
    let b = &ex.0;
    (
        b.asm.components.iter().map(|c| c.id.clone()).collect(),
        b.asm.components.iter().map(|c| c.range.faces).collect(),
        b.asm.face_ranges.len(),
        b.asm.edge_ranges.len(),
        b.body.as_ref().map_or(0, |x| x.faces.len()),
        res.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.code)).collect(),
        res.warnings.iter().map(|e| format!("{}: {}", e.feature, e.error.code)).collect(),
    )
}

/// Turns the last lump inside out: a topology (tier-1) fault, which error mode refuses (a dropped face alone reads as a
/// tier-2 finding of the central check, a warning in either mode).
fn last_lump_inside_out(b: &mut Body) {
    let l = b.lump_ids().last().unwrap();
    for f in ck_topo::mass::lump_faces(b, l) {
        ck_topo::orient::flip_face(b, f);
    }
}

/// An insert whose part builds but that the central check refuses in the assembly (error mode; a test hook turns the last
/// lump of every result inside out) has its body put back, and its component and its appended ranges go with it: no component is left that
/// points at faces the body does not have. Two such inserts leave nothing; the same document gives the same state again.
/// In warn mode the body stays, with the warning, and so does its component.
#[test]
fn a_built_insert_the_check_refuses_leaves_no_component() {
    let one = asm(&[ins("I1", &format!("{BOX}]}}"), "")]);
    let two = asm(&[ins("I1", &format!("{BOX}]}}"), ""), ins("I2", &format!("{BOX}]}}"), r#","dx":50"#)]);
    for doc in [&one, &two] {
        let s = asm_state(doc, ValidateMode::Error, Some(last_lump_inside_out));
        assert!(s.5.iter().all(|e| e.ends_with("resultInvalid")) && !s.5.is_empty(), "{:?} {:?}", s.5, s.6);
        assert!(s.0.is_empty(), "no component without its body: {:?}", s.0);
        assert_eq!((s.2, s.3, s.4), (0, 0, 0), "no ranges and no body: {s:?}");
        assert_eq!(s, asm_state(doc, ValidateMode::Error, Some(last_lump_inside_out)), "the same again");
    }
    // the same document without the hook: both inserts are placed, with ranges inside the body
    let s = asm_state(&two, ValidateMode::Error, None);
    assert_eq!(s.0, vec!["I1".to_string(), "I2".to_string()]);
    assert_eq!((s.2, s.3), (2, 2));
    assert!(s.1.iter().all(|r| r.1 <= s.4), "{s:?}");
    // warn mode: the faulty result stays, so does its component, and the ranges match the body
    let s = asm_state(&one, ValidateMode::Warn, Some(last_lump_inside_out));
    assert_eq!(s.0, vec!["I1".to_string()], "{s:?}");
    assert!(s.6.iter().any(|w| w == "I1: resultInvalid"), "{:?}", s.6);
    assert_eq!((s.2, s.3), (1, 1));
    assert!(s.1[0].1 <= s.4, "{s:?}");
}
