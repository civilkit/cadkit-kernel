//! Booleans of parts a millimetre or less across, through the combine feature, against closed forms.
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


fn run(src: &str) -> (Vec<String>, f64) {
    let part = Part::from_json(&ck_json::parse(src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errors = r.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect();
    let b = ex.brep.body.as_ref().unwrap();
    (errors, ck_topo::mass::mass_props(b).volume)
}

/// Two cylinders (radius `r`, height `h`), the second slid `d` along x, made as bodies A and B and combined with `op`
/// (benchmark corpus tangent/small-cylinder-slid-a-fiftieth-*): the lens of the circles is 2 r^2 acos(d / 2r) - (d / 2) sqrt(4 r^2 - d^2).
fn slid(k: f64, op: &str) -> (Vec<String>, f64, f64) {
    let (r, d, h) = (0.75 * k, 0.015 * k, 1.5 * k);
    let lens = (2.0 * r * r * (d / (2.0 * r)).acos() - 0.5 * d * (4.0 * r * r - d * d).sqrt()) * h;
    let cyl = std::f64::consts::PI * r * r * h;
    let want = match op {
        "cut" => cyl - lens,
        "intersect" => lens,
        _ => 2.0 * cyl - lens,
    };
    let src = format!(
        r#"{{"format":"ck-part","version":1,"features":[
 {{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"c0","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c0","r":{r}}}],"constraints":[]}},
 {{"type":"extrude","id":"F2","op":"newBody","sketch":"F1","end":"blind","depth":{h},"body":"A"}},
 {{"type":"plane","id":"F3","mode":"frame","origin":[{d},0,0],"xDir":[1,0,0],"yDir":[0,1,0]}},
 {{"type":"sketch","id":"F4","plane":{{"kind":"feature","id":"F3"}},"points":[{{"id":"c0","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c0","r":{r}}}],"constraints":[]}},
 {{"type":"extrude","id":"F5","op":"newBody","sketch":"F4","end":"blind","depth":{h},"body":"B"}},
 {{"type":"combine","id":"F6","op":"{op}","target":{{"body":"A"}},"tools":[{{"body":"B"}}]}}]}}"#
    );
    let (errors, v) = run(&src);
    (errors, v, want)
}

/// The feature path (not only the boolean): the model's own sliver and retry steps must follow the size of the part too.
#[test]
fn slid_small_cylinders_combine_to_the_closed_form_at_any_size() {
    for k in [1e-3, 1.0, 1e3] {
        for op in ["cut", "intersect", "union"] {
            let (errors, v, want) = slid(k, op);
            assert!(errors.is_empty(), "k={k:e} {op}: {errors:?}");
            assert!((v - want).abs() <= 1e-6 * want, "k={k:e} {op}: volume {v:e} against {want:e}");
        }
    }
}
