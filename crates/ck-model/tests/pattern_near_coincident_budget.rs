//! The work budget reaches the trimming of the imprint: 12 copies of a revolved body a hair apart are stopped
//! by `featureTimeMs` instead of grinding for seconds past it (crash fuzz seed 11, case 525). The case's profile line ran
//! out to 3.7e7 mm, a cone the revolve now refuses (its edges would lie up to 1e-2 off it, `revolveDegenerate`); at a
//! tenth of that radius the cone is held within the tolerance and the pattern still runs ~7 s unbudgeted.
//!
//! The clock the budget reads runs on counted effort (`effort`), not on wall time: the limit falls at the same point of the build on
//! every machine, whatever its load (on wall time a stall could use the limit up before the boolean had started).
mod effort;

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

#[test]
fn near_coincident_copies_stop_at_the_budget_inside_the_imprint() {
    let fs = r#"[{"type": "sketch", "id": "S1", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "p0", "x": 15.19005023187492, "y": 0}, {"id": "p1", "x": 3680018.555671228, "y": 22.885029329848475}, {"id": "p2", "x": 0, "y": 22.885029329848475}, {"id": "p3", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 0}, {"id": "a2", "x": 0, "y": 22.885029329848475}], "entities": [{"type": "line", "id": "e1", "p1": "p0", "p2": "p1"}, {"type": "line", "id": "e2", "p1": "p1", "p2": "p2"}, {"type": "line", "id": "e3", "p1": "p2", "p2": "p3"}, {"type": "line", "id": "e4", "p1": "p3", "p2": "p0"}, {"type": "line", "id": "ax", "p1": "a1", "p2": "a2", "construction": true}], "constraints": []}, {"type": "revolve", "id": "F2", "op": "add", "sketch": "S1", "axis": "ax", "angle": 67.51865050359629}, {"type": "lpattern", "id": "F9", "seeds": ["F2"], "dir": {"kind": "axis", "axis": "x"}, "spacing": 1.1795727105332206e-05, "count": 12}]"#;
    let src = format!(r#"{{"format":"ck-part","version":1,"features":{fs}}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    ck_core::budget::set_clock(effort::clock_ms);
    // (the whole build: effort 54 million, nearly all of it in the imprints of the pattern's booleans; this limit falls early in the
    // second one, which ends at about 32 million)
    let ms = 6_000.0;
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let e = effort::effort();
    let r = regen::regen(&part, &RegenOpts { feature_time_ms: Some(ms), ..RegenOpts::default() }, &mut ex);
    let past = (effort::effort() - e) as i64 - (ms * effort::PER_MS) as i64;
    let codes: Vec<String> = r.errors.iter().map(|e| e.error.code.clone()).collect();
    eprintln!("{codes:?}, effort {past} past the limit");
    assert_eq!(codes, ["booleanBudgetExceeded"]);
    // measured 920 000, and at most 1.9 million for a limit up to 6 % to either side (the marching of one pair of cones between two
    // readings of the clock); 3.4 million, and at least 2.5 million there, when the imprint does not poll
    assert!(past < 2_200_000, "the pattern went on for an effort of {past} past its limit");
}
