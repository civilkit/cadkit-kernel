// A loft whose surface passes through itself keeps a closed shell and a positive volume, so it is refused by
// `ck_check::cross` (the loft's validity gate). Sound lofts, twisted ones included, are still built.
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

pub struct Out {
    pub brep: Brep,
    pub errors: Vec<regen::RegenError>,
    pub warnings: Vec<regen::RegenError>,
}

pub fn run_part(src: &str) -> Out {
    let part = Part::from_json(&ck_json::parse(src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let opts = RegenOpts::from_json(Some(&ck_json::parse(r#"{"solveSketches":true}"#).unwrap()));
    let r = regen::regen(&part, &opts, &mut ex);
    Out { brep: ex.brep, errors: r.errors, warnings: r.warnings }
}

const H: f64 = 40.0;
const CIRCLE: &str = r#""points":[{"id":"O","x":0,"y":0}],"entities":[{"id":"e1","type":"circle","c":"O","r":25}]"#;

/// A `w` x `h` rectangle about the origin, turned by `deg`.
fn rect(w: f64, h: f64, deg: f64) -> String {
    let (s, c) = f64::to_radians(deg).sin_cos();
    let pts: Vec<String> = [(-w, -h), (w, -h), (w, h), (-w, h)]
        .iter()
        .enumerate()
        .map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, (x * c - y * s) / 2.0, (x * s + y * c) / 2.0))
        .collect();
    let es: Vec<String> = (0..4).map(|i| format!(r#"{{"type":"line","id":"l{i}","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % 4)).collect();
    format!(r#""points":[{}],"entities":[{}]"#, pts.join(","), es.join(","))
}

fn loft2(a: &str, b: &str, extra: &str) -> Out {
    let front = r#"{"kind":"std","id":"front"}"#;
    let f = [
        format!(r#"{{"type":"plane","id":"P1","mode":"offset","base":{front},"offset":{H}}}"#),
        format!(r#"{{"type":"sketch","id":"S0","plane":{front},{a},"constraints":[]}}"#),
        format!(r#"{{"type":"sketch","id":"S1","plane":{{"kind":"feature","id":"P1"}},{b},"constraints":[]}}"#),
        format!(r#"{{"type":"loft","id":"F","op":"add","sketches":["S0","S1"]{extra}}}"#),
    ];
    run_part(&format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, f.join(",")))
}

#[track_caller]
fn refused(o: Out) {
    let e = &o.errors.first().expect("a loft that crosses itself was built").error;
    assert_eq!(e.code, "loftInvalidResult", "{e:?}");
    assert!(format!("{e:?}").contains("crosses itself"), "{e:?}");
}

#[track_caller]
fn built(o: Out) {
    assert!(o.errors.is_empty(), "{:?}", o.errors);
}

#[test]
fn start_points_that_cross_the_walls_are_refused() {
    let r = rect(60.0, 60.0, 0.0);
    refused(loft2(CIRCLE, &r, r#","connectors":[0.45,0.25]"#));
    refused(loft2(CIRCLE, &rect(50.0, 30.0, 0.0), r#","connectors":[0.45,0.25]"#));
}

#[test]
fn a_half_turn_that_pinches_the_loft_is_refused() {
    // squares: the walls cancel and the body encloses nothing
    let q = rect(40.0, 40.0, 0.0);
    refused(loft2(&q, &q, r#","connectors":[0,0.5]"#));
    let e = r#""points":[{"id":"c","x":0,"y":0},{"id":"q","x":30,"y":0}],"entities":[{"id":"e1","type":"ellipse","c":"c","p":"q","r":12}]"#;
    refused(loft2(e, e, r#","connectors":[0,0.5]"#));
}

/// 60 square, 10 square 3 mm above, 60 square 60 mm up: the natural rails swing past the narrow section and the walls
/// pass through each other.
fn waisted(extra: &str) -> Out {
    let front = r#"{"kind":"std","id":"front"}"#;
    let mut f = vec![];
    for (id, z) in [("P1", 3.0), ("P2", 60.0)] {
        f.push(format!(r#"{{"type":"plane","id":"{id}","mode":"offset","base":{front},"offset":{z}}}"#));
    }
    for (id, plane, w) in [("S0", front, 60.0), ("S1", r#"{"kind":"feature","id":"P1"}"#, 10.0), ("S2", r#"{"kind":"feature","id":"P2"}"#, 60.0)] {
        f.push(format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},{},"constraints":[]}}"#, rect(w, w, 0.0)));
    }
    f.push(format!(r#"{{"type":"loft","id":"F","op":"add","sketches":["S0","S1","S2"]{extra}}}"#));
    run_part(&format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, f.join(",")))
}

#[track_caller]
fn built_with(o: Out, warned: bool) {
    assert!(o.errors.is_empty(), "{:?}", o.errors);
    assert_eq!(o.warnings.iter().any(|w| w.error.code == "loftSelfCross"), warned, "{:?}", o.warnings);
}

#[test]
fn a_crossing_without_start_points_is_built_with_a_warning_and_with_them_refused() {
    built_with(waisted(""), true);
    built_with(loft2(CIRCLE, &rect(60.0, 60.0, 0.0), ""), false);
    refused(waisted(r#","connectors":[0,0,0]"#));
}

#[test]
fn sound_and_twisted_lofts_are_built() {
    let (r, q) = (rect(60.0, 60.0, 0.0), rect(40.0, 40.0, 0.0));
    built(loft2(CIRCLE, &r, ""));
    built(loft2(CIRCLE, &r, r#","connectors":[0.25,null]"#));
    for deg in [30.0, 45.0, 80.0] {
        built(loft2(&q, &rect(40.0, 40.0, deg), ""));
    }
    built(loft2(&q, &q, r#","connectors":[0,0.125]"#));
    built(loft2(&q, &q, r#","connectors":[0,0.25]"#));
    // the twisted mode turns the rails about the axis: a half turn keeps every section whole
    for deg in [90, 180] {
        built(loft2(&q, &q, &format!(r#","twist":{deg}"#)));
    }
}
