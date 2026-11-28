//! `maxSize` on the refusal of a shell with per-face walls (`faceThickness`). The search varies ONE field, the one with the
//! thickest wall (the default `thickness`, or the row of `faceThickness` with the largest value), the others kept as they are:
//! `maxSize.param` is that field ("thickness" or "faceThickness[i].thickness"), so "use largest" writes the value back into
//! the field the user can edit. The value it names builds a valid body; a value a little above it is refused.
//X: `faceThickness: [{face, thickness}]` gives some faces of a shell their own wall; every
//! other face keeps `thickness`. Volumes are checked against the closed form of the hollowed block / cylinder.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, Tracer};
use ck_model::Part;
use std::f64::consts::PI;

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


const BOX: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"a","x":0,"y":0},{"id":"b","x":40,"y":0},{"id":"c","x":40,"y":40},{"id":"d","x":0,"y":40}],"entities":[{"type":"line","id":"e1","p1":"a","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"c"},{"type":"line","id":"e3","p1":"c","p2":"d"},{"type":"line","id":"e4","p1":"d","p2":"a"}],"constraints":[]},{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20}"#;
const CYL: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c","r":20}],"constraints":[]},{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":30}"#;

fn regen_src(src: &str) -> (Exec, Vec<String>) {
    let part = Part::from_json(&ck_json::parse(src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errors = r.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect();
    (ex, errors)
}


fn doc(base: &str, shell: &str) -> String {
    format!(r#"{{"format":"ck-part","version":1,"features":[{base},{shell}]}}"#)
}

/// Name of the planar face of `base` that lies at `value` on the axis `axis` (0 x, 1 y, 2 z) and is flat there.
fn flat_face(base: &str, axis: usize, value: f64) -> String {
    let (ex, errors) = regen_src(&format!(r#"{{"format":"ck-part","version":1,"features":[{base}]}}"#));
    assert!(errors.is_empty(), "{errors:?}");
    let b = ex.brep.body.as_ref().unwrap();
    for f in b.face_ids() {
        let (lo, hi) = b.bbox_of_faces(&[f]);
        let (l, h) = ([lo.x, lo.y, lo.z][axis], [hi.x, hi.y, hi.z][axis]);
        if (l - value).abs() < 1e-6 && (h - value).abs() < 1e-6 {
            return b.face_id_str(f);
        }
    }
    panic!("no flat face at axis {axis} = {value}");
}

/// The axis the block / cylinder was extruded along: the one whose extent is `len`.
fn extrude_axis(base: &str, len: f64) -> usize {
    let (ex, _) = regen_src(&format!(r#"{{"format":"ck-part","version":1,"features":[{base}]}}"#));
    let (lo, hi) = ex.brep.body.as_ref().unwrap().bbox();
    [hi.x - lo.x, hi.y - lo.y, hi.z - lo.z].iter().position(|e| (e - len).abs() < 1e-6).unwrap()
}

fn lo_of(base: &str, axis: usize) -> f64 {
    let (ex, _) = regen_src(&format!(r#"{{"format":"ck-part","version":1,"features":[{base}]}}"#));
    let (lo, _) = ex.brep.body.as_ref().unwrap().bbox();
    [lo.x, lo.y, lo.z][axis]
}


fn shell_json(open: &str, t: f64, rows: &[(&str, f64)]) -> String {
    let r: Vec<String> = rows.iter().map(|(f, t)| format!(r#"{{"face":"{f}","thickness":{t}}}"#)).collect();
    format!(r#"{{"type":"shell","id":"S","faces":["{open}"],"thickness":{t},"faceThickness":[{}]}}"#, r.join(","))
}

/// (errors of the shell feature, valid) of base + shell.
fn run(base: &str, shell: &str) -> (Vec<regen::FeatureError>, bool) {
    let part = Part::from_json(&ck_json::parse(&doc(base, shell)).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let valid = ex.brep.body.as_ref().is_some_and(|b| ck_check::validate(b, 1e-6).is_empty());
    (r.errors.into_iter().map(|e| e.error).collect(), valid)
}

/// (param, value) of the `maxSize` of the single refusal.
fn max_size(errors: &[regen::FeatureError]) -> (String, f64) {
    assert_eq!(errors.len(), 1, "{:?}", errors.iter().map(|e| e.describe()).collect::<Vec<_>>());
    let m = errors[0].params.iter().find(|(k, _)| k == "maxSize").unwrap_or_else(|| panic!("no maxSize: {}", errors[0].describe())).1.clone();
    assert_eq!(m.get("unit").and_then(|u| u.as_str()), Some("mm"));
    (m.get("param").and_then(|p| p.as_str()).unwrap().to_string(), m.get("value").and_then(|v| v.as_f64()).unwrap())
}

/// Refuse with a maxSize on `field`; that value builds clean; 10 % above it is refused again.
fn check(base: &str, open: &str, t: f64, rows: &[(&str, f64)], want_param: &str) {
    let (errors, _) = run(base, &shell_json(open, t, rows));
    let (param, v) = max_size(&errors);
    assert_eq!(param, want_param);
    assert!(errors[0].params.iter().any(|(k, _)| k == "hint"));
    let with = |x: f64| -> String {
        if param == "thickness" {
            shell_json(open, x, rows)
        } else {
            let i: usize = param["faceThickness[".len()..param.find(']').unwrap()].parse().unwrap();
            let mut r: Vec<(&str, f64)> = rows.to_vec();
            r[i].1 = x;
            shell_json(open, t, &r)
        }
    };
    let (e, valid) = run(base, &with(v));
    assert!(e.is_empty(), "maxSize {v} does not build: {:?}", e.iter().map(|e| e.describe()).collect::<Vec<_>>());
    assert!(valid, "maxSize {v} builds an invalid body");
    let (e, _) = run(base, &with(v * 1.1));
    assert!(!e.is_empty(), "{} is built although maxSize is {v}", v * 1.1);
}

#[test]
fn a_box_floor_too_thick_names_its_largest_wall() {
    let ax = extrude_axis(BOX, 20.0);
    let z0 = lo_of(BOX, ax);
    let (top, floor) = (flat_face(BOX, ax, z0 + 20.0), flat_face(BOX, ax, z0));
    check(BOX, &top, 2.0, &[(&floor, 25.0)], "faceThickness[0].thickness");
}

#[test]
fn a_cylinder_cap_too_thick_names_its_largest_wall() {
    let ax = extrude_axis(CYL, 30.0);
    let z0 = lo_of(CYL, ax);
    let (top, floor) = (flat_face(CYL, ax, z0 + 30.0), flat_face(CYL, ax, z0));
    check(CYL, &top, 2.0, &[(&floor, 35.0)], "faceThickness[0].thickness");
}

/// The thickest wall is the default: the field to lower is `thickness`.
#[test]
fn a_default_wall_too_thick_names_the_default_field() {
    let ax = extrude_axis(BOX, 20.0);
    let z0 = lo_of(BOX, ax);
    let (top, floor) = (flat_face(BOX, ax, z0 + 20.0), flat_face(BOX, ax, z0));
    check(BOX, &top, 25.0, &[(&floor, 2.0)], "thickness");
}

/// The second row is the thickest.
#[test]
fn the_row_with_the_thickest_wall_is_named() {
    let ax = extrude_axis(BOX, 20.0);
    let z0 = lo_of(BOX, ax);
    let s = (ax + 1) % 3;
    let (top, floor, side) = (flat_face(BOX, ax, z0 + 20.0), flat_face(BOX, ax, z0), flat_face(BOX, s, lo_of(BOX, s)));
    check(BOX, &top, 2.0, &[(&side, 3.0), (&floor, 25.0)], "faceThickness[1].thickness");
}
