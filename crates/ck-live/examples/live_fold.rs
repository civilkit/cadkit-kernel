//! How long frames of an outline of `n` points take that folds over itself between two samples: `live_fold <n>`.
use ck_json::Json;
use ck_live::Path;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use std::rc::Rc;
struct Ex(Brep);
impl FeatureExec for Ex {
    fn face_count(&self) -> Option<usize> {
        self.0.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, f: &str) -> Option<ck_core::linalg::Frame> {
        self.0.face_frame(s, f)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.0.exec(s, f)
    }
}
fn main() {
    let n: usize = std::env::args().nth(1).map_or(1500, |x| x.parse().unwrap());
    let mut p = Path::default();
    for (s, turn, waves) in [(0.0, 0.0, 7.0), (1.0, 3.1415926, 40.0)] {
        let at = |i: usize| {
            let t = i as f64 / n as f64 * std::f64::consts::TAU;
            let r = 30.0 + 2.0 * f64::sin(waves * t);
            (r * f64::cos(t + turn), r * f64::sin(t + turn))
        };
        let pts: Vec<String> = (0..n).map(|i| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, at(i).0, at(i).1)).collect();
        let es: Vec<String> = (0..n).map(|i| format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % n)).collect();
        let doc: Json = ck_json::parse(&format!(r#"{{"format":"ck-part","version":1,"upAxis":"z","name":"t","features":[{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{}],"entities":[{}],"constraints":[]}},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}}]}}"#, pts.join(","), es.join(","))).unwrap();
        let mut ex = Ex(Brep::new());
        regen::regen(&ck_model::Part::from_json(&doc).unwrap(), &RegenOpts::default(), &mut ex);
        p.add(s, Rc::new(ex.0.body.unwrap()), "");
    }
    for s in [0.5, 0.4999, 0.45, 0.3, 0.55, 0.51] {
        for mesh in [false, true] {
            let t = std::time::Instant::now();
            let f = p.frame(s, mesh, None, false);
            println!("{s} mesh {mesh}: {:.1} ms, picture {}, {:?}", t.elapsed().as_secs_f64() * 1e3, f.mesh.is_some(), f.why);
        }
    }
}
