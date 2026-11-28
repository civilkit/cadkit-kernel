//! S07: a refused round-over on a body above the face threshold (it used to get no `maxSize` at all above 600 faces) still
//! names a radius that was built, within a budget of six builds and no verification sweep.
//! (The default threshold is used: no test here changes the process-wide setting.)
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

/// Regen `features`; the errors.
fn run(features: &str) -> Vec<regen::RegenError> {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    regen::regen(&part, &RegenOpts::default(), &mut ex).errors
}

/// The one error's `maxSize` as (param, value, unit), and its hint.
fn max_size(errors: &[regen::RegenError]) -> (String, f64, String, String) {
    assert_eq!(errors.len(), 1, "{:?}", errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    let e = &errors[0].error;
    let get = |k: &str| e.params.iter().find(|(n, _)| n == k).map(|(_, v)| v.clone());
    let m = get("maxSize").unwrap_or_else(|| panic!("no maxSize: {}", e.describe()));
    let param = m.get("param").and_then(|v| v.as_str()).expect("param").to_string();
    let value = m.get("value").and_then(|v| v.as_f64()).expect("value");
    let unit = m.get("unit").and_then(|v| v.as_str()).expect("unit").to_string();
    let hint = match get("hint") {
        Some(Json::Str(h)) => h,
        _ => panic!("no hint: {}", e.describe()),
    };
    assert!(hint.contains(&format!("{value} {unit}")), "the hint names the size: {hint}");
    (param, value, unit, hint)
}


/// A plate whose outline is a 620-tooth saw along one side (over 600 faces, the old cut-off): the same too-big round on its
/// straight back edge names a radius that was built.
#[test]
fn a_body_above_the_default_face_threshold_still_names_a_built_radius() {
    let n = 620usize;
    let mut pts = String::new();
    for i in 0..=n {
        pts += &format!(r#"{{"id":"p{i}","x":{},"y":{}}},"#, i as f64 * 0.5, (i % 2) as f64);
    }
    pts += &format!(r#"{{"id":"pa","x":{},"y":30}},{{"id":"pb","x":0,"y":30}}"#, n as f64 * 0.5);
    let mut ents = String::new();
    for i in 0..n {
        ents += &format!(r#"{{"type":"line","id":"e{}","p1":"p{i}","p2":"p{}"}},"#, i + 1, i + 1);
    }
    ents += &format!(r#"{{"type":"line","id":"e{}","p1":"p{n}","p2":"pa"}},"#, n + 1);
    ents += &format!(r#"{{"type":"line","id":"e{}","p1":"pa","p2":"pb"}},"#, n + 2);
    ents += &format!(r#"{{"type":"line","id":"e{}","p1":"pb","p2":"p0"}}"#, n + 3);
    let sketch = format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{pts}],"entities":[{ents}],"constraints":[]}},
 {{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":2}}"#
    );
    let back = n + 2;
    let fillet = |r: f64| {
        run(&format!(
            r#"{sketch},{{"type":"fillet","id":"F90","radius":{r},"edges":[{{"faces":["F2.C1","F2.S.e{back}"],"at":[155,30,2]}}]}}"#
        ))
    };
    let errs = fillet(35.0);
    let (_, v, _, _) = max_size(&errs);
    assert!(v > 1.0 && v < 2.0, "{v}");
    assert!(fillet(v).is_empty(), "builds at {v}");
}
