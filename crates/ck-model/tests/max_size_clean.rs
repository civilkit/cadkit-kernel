//! The size a refused chamfer or fillet offers as `maxSize` builds cleanly: no `blendRanOffFace` warning, valid result.
//! A 20 x 10 x 8 block asked for 30 on an edge between the 10 mm and the 8 mm faces used to answer 9.83 (right for the
//! 10 mm face), which runs off the 8 mm face.
use ck_json::Json;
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


const BLOCK: &str = r#"{"type":"box","id":"F1","op":"add","center":[0,0,4],"size":[20,10,8]}"#;

fn run(features: &str) -> regen::RegenResult {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    r
}

fn blend(kind: &str, size: f64, a: &str, b: &str) -> String {
    let field = if kind == "chamfer" { format!(r#""chamferType":"equal","distance":{size}"#) } else { format!(r#""radius":{size}"#) };
    format!(r#"{BLOCK},{{"type":"{kind}","id":"F2",{field},"edges":[{{"faces":["{a}","{b}"]}}]}}"#)
}

fn max_of(r: &regen::RegenResult) -> f64 {
    let e = &r.errors[0].error;
    e.params.iter().find(|(k, _)| k == "maxSize").and_then(|(_, v)| v.get("value").and_then(|v| v.as_f64())).unwrap_or_else(|| panic!("no maxSize: {}", e.describe()))
}

#[test]
fn the_offered_size_of_a_chamfer_or_fillet_runs_off_no_face() {
    // the edges of the 8 mm high walls and the top: each has an adjoining face narrower than the 10 mm one
    for kind in ["chamfer", "fillet"] {
        for (a, b) in [("F1.C1", "F1.S.e1"), ("F1.C0", "F1.S.e1"), ("F1.C1", "F1.S.e2"), ("F1.S.e1", "F1.S.e2")] {
            let r = run(&blend(kind, 30.0, a, b));
            assert!(!r.errors.is_empty(), "{kind} {a}|{b}: 30 must be refused");
            let m = max_of(&r);
            let r2 = run(&blend(kind, m, a, b));
            assert!(r2.errors.is_empty(), "{kind} {a}|{b} at {m}: {:?}", r2.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
            assert!(!r2.warnings.iter().any(|w| w.error.code == "blendRanOffFace"), "{kind} {a}|{b} at {m}: runs off a face");
        }
    }
}
