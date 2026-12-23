//! A chamfer or fillet of an edge whose end face carries a small boss inside the blend's band must not take the boss with it:
//! the boss stands beyond the face the edge ends on, where a blend of that edge takes nothing.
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

fn square(id: &str, plane: &str, a: f64, b: f64) -> String {
    let pts = [(a, a), (b, a), (b, b), (a, b)];
    let p: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{}","x":{x},"y":{y}}}"#, i + 1)).collect();
    let l: Vec<String> = (0..4).map(|i| format!(r#"{{"id":"e{}","type":"line","p1":"p{}","p2":"p{}"}}"#, i + 1, i + 1, (i + 1) % 4 + 1)).collect();
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{}],"entities":[{}],"constraints":[]}}"#, p.join(","), l.join(","))
}

/// A 20 x 20 x 10 box with a 1 x 1 x 5 boss on top from (at, at), its edge at x = y = 0 blended: (error codes, volume).
fn run(at: f64, blend: &str) -> (Vec<String>, f64) {
    let mut f = vec![
        square("F1", r#"{"kind":"std","id":"front"}"#, 0.0, 20.0),
        r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#.to_string(),
        r#"{"type":"plane","id":"F3","mode":"frame","origin":[0,0,10],"xDir":[1,0,0],"yDir":[0,1,0]}"#.to_string(),
        square("F4", r#"{"kind":"feature","id":"F3"}"#, at, at + 1.0),
        r#"{"type":"extrude","id":"F5","op":"add","sketch":"F4","end":"blind","depth":5}"#.to_string(),
    ];
    if !blend.is_empty() {
        f.push(format!(r#"{{{blend},"id":"B","edges":[{{"faces":["F2.S.e4","F2.S.e1"],"at":[0,0,5]}}]}}"#));
    }
    let part = Part::from_json(&ck_json::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, f.join(","))).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs = r.errors.iter().map(|e| e.error.code.to_string()).collect();
    (errs, ck_topo::mass::mass_props(ex.0.body.as_ref().unwrap()).volume)
}

#[test]
fn a_boss_inside_the_band_is_not_taken() {
    for blend in [r#""type":"chamfer","distance":5"#, r#""type":"chamfer","distance":8"#, r#""type":"fillet","radius":8"#] {
        let (errs, v) = run(0.5, blend);
        // refused, leaving the part as it was; a result would have to keep the boss (4000 less the corner, plus 5)
        assert!(!errs.is_empty(), "{blend}: built, volume {v}");
        assert!((v - 4005.0).abs() < 1e-6, "{blend}: {v}");
    }
}

#[test]
fn a_boss_clear_of_the_band_stays_and_the_blend_builds() {
    let (errs, v) = run(2.0, r#""type":"chamfer","distance":5"#);
    assert!(errs.is_empty(), "{errs:?}");
    assert!((v - 3880.0).abs() < 1e-6, "{v}");
    let (errs, v) = run(0.5, r#""type":"chamfer","distance":2"#);
    assert!(errs.is_empty(), "{errs:?}");
    assert!((v - 3985.0).abs() < 1e-6, "{v}");
}
