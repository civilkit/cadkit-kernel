//! Per-face shell thickness (F03): `faceThickness: [{face, thickness}]` gives some faces of a shell their own wall; every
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

/// (errors, volume, valid) of `base` + the shell feature `shell`.
fn build(base: &str, shell: &str) -> (Vec<String>, f64, bool) {
    let (ex, errors) = regen_src(&doc(base, shell));
    let b = ex.brep.body.as_ref().unwrap();
    (errors, ck_topo::mass::mass_props(b).volume, ck_check::validate(b, 1e-6).is_empty())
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

fn shell(open: &str, t: f64, per_face: &str) -> String {
    format!(r#"{{"type":"shell","id":"S","faces":["{open}"],"thickness":{t}{per_face}}}"#)
}

fn ft(rows: &[(&str, f64)]) -> String {
    let r: Vec<String> = rows.iter().map(|(f, t)| format!(r#"{{"face":"{f}","thickness":{t}}}"#)).collect();
    format!(r#","faceThickness":[{}]"#, r.join(","))
}

/// Block 40 x 40 x 20 open at the face on the high end of the extrusion axis, floor 5 and walls 2.
#[test]
fn box_with_a_thicker_floor() {
    let ax = extrude_axis(BOX, 20.0);
    let z0 = lo_of(BOX, ax);
    let (top, floor) = (flat_face(BOX, ax, z0 + 20.0), flat_face(BOX, ax, z0));
    let (errors, v, valid) = build(BOX, &shell(&top, 2.0, &ft(&[(&floor, 5.0)])));
    assert!(errors.is_empty(), "{errors:?}");
    assert!(valid, "invalid body");
    let want = 40.0 * 40.0 * 20.0 - 36.0 * 36.0 * 15.0;
    assert!((v - want).abs() < 0.05, "volume {v}, expected {want}");
}

/// Two different walls: floor 5, one side 4, the other three sides 2.
#[test]
fn box_with_a_floor_and_a_thick_side() {
    let ax = extrude_axis(BOX, 20.0);
    let z0 = lo_of(BOX, ax);
    let side_axis = (ax + 1) % 3;
    let s0 = lo_of(BOX, side_axis);
    let (top, floor, side) = (flat_face(BOX, ax, z0 + 20.0), flat_face(BOX, ax, z0), flat_face(BOX, side_axis, s0));
    let (errors, v, valid) = build(BOX, &shell(&top, 2.0, &ft(&[(&floor, 5.0), (&side, 4.0)])));
    assert!(errors.is_empty(), "{errors:?}");
    assert!(valid, "invalid body");
    let want = 40.0 * 40.0 * 20.0 - 34.0 * 36.0 * 15.0;
    assert!((v - want).abs() < 0.05, "volume {v}, expected {want}");
}

/// A thinner wall than the default works the same way.
#[test]
fn box_with_a_thinner_side() {
    let ax = extrude_axis(BOX, 20.0);
    let z0 = lo_of(BOX, ax);
    let side_axis = (ax + 2) % 3;
    let s0 = lo_of(BOX, side_axis);
    let (top, side) = (flat_face(BOX, ax, z0 + 20.0), flat_face(BOX, side_axis, s0));
    let (errors, v, valid) = build(BOX, &shell(&top, 3.0, &ft(&[(&side, 1.0)])));
    assert!(errors.is_empty(), "{errors:?}");
    assert!(valid);
    let want = 40.0 * 40.0 * 20.0 - 36.0 * 34.0 * 17.0;
    assert!((v - want).abs() < 0.05, "volume {v}, expected {want}");
}

/// Absent, empty, and a row equal to the default thickness all give the plain shell.
#[test]
fn absent_empty_and_equal_rows_are_the_uniform_shell() {
    let ax = extrude_axis(BOX, 20.0);
    let z0 = lo_of(BOX, ax);
    let (top, floor) = (flat_face(BOX, ax, z0 + 20.0), flat_face(BOX, ax, z0));
    let want = 40.0 * 40.0 * 20.0 - 36.0 * 36.0 * 18.0;
    for extra in [String::new(), r#","faceThickness":[]"#.to_string(), ft(&[(&floor, 2.0)])] {
        let (errors, v, valid) = build(BOX, &shell(&top, 2.0, &extra));
        assert!(errors.is_empty() && valid, "{errors:?}");
        assert!((v - want).abs() < 0.05, "{extra}: volume {v}, expected {want}");
    }
}

/// A cylinder shell with a thicker end cap (the open end is the other cap).
#[test]
fn cylinder_with_a_thicker_end_cap() {
    let ax = extrude_axis(CYL, 30.0);
    let z0 = lo_of(CYL, ax);
    let (top, floor) = (flat_face(CYL, ax, z0 + 30.0), flat_face(CYL, ax, z0));
    let (errors, v, valid) = build(CYL, &shell(&top, 2.0, &ft(&[(&floor, 6.0)])));
    assert!(errors.is_empty(), "{errors:?}");
    assert!(valid, "invalid body");
    let want = PI * 400.0 * 30.0 - PI * 18.0 * 18.0 * 24.0;
    assert!((v - want).abs() < 0.2, "volume {v}, expected {want}");
}

/// The curved wall of a cylinder can have its own thickness too.
#[test]
fn cylinder_with_a_thicker_round_wall() {
    let ax = extrude_axis(CYL, 30.0);
    let z0 = lo_of(CYL, ax);
    let top = flat_face(CYL, ax, z0 + 30.0);
    let (ex, _) = regen_src(&format!(r#"{{"format":"ck-part","version":1,"features":[{CYL}]}}"#));
    let b = ex.brep.body.as_ref().unwrap();
    let wall = b.face_ids().find(|&f| matches!(b.face(f).surface, ck_geom::surface::Surface::Cylinder { .. })).map(|f| b.face_id_str(f)).unwrap();
    let (errors, v, valid) = build(CYL, &shell(&top, 2.0, &ft(&[(&wall, 4.0)])));
    assert!(errors.is_empty(), "{errors:?}");
    assert!(valid, "invalid body");
    let want = PI * 400.0 * 30.0 - PI * 16.0 * 16.0 * 28.0;
    assert!((v - want).abs() < 0.2, "volume {v}, expected {want}");
}

fn refused(per_face: &str, code: &str) {
    let ax = extrude_axis(BOX, 20.0);
    let z0 = lo_of(BOX, ax);
    let top = flat_face(BOX, ax, z0 + 20.0);
    let (errors, _, _) = build(BOX, &shell(&top, 2.0, per_face));
    assert_eq!(errors.len(), 1, "{errors:?}");
    assert!(errors[0].starts_with("S:") && errors[0].contains(code), "{errors:?}");
}

#[test]
fn unknown_face_is_refused() {
    refused(&ft(&[("F2.S.nope", 4.0)]), "missingReference");
}

#[test]
fn zero_and_negative_thickness_are_refused() {
    let ax = extrude_axis(BOX, 20.0);
    let z0 = lo_of(BOX, ax);
    let floor = flat_face(BOX, ax, z0);
    refused(&ft(&[(&floor, 0.0)]), "invalidValue");
    refused(&ft(&[(&floor, -3.0)]), "invalidValue");
}

#[test]
fn an_override_on_the_opened_face_is_refused() {
    let ax = extrude_axis(BOX, 20.0);
    let z0 = lo_of(BOX, ax);
    let top = flat_face(BOX, ax, z0 + 20.0);
    refused(&ft(&[(&top, 4.0)]), "shellFaceOpen");
}

#[test]
fn the_same_face_twice_is_refused() {
    let ax = extrude_axis(BOX, 20.0);
    let z0 = lo_of(BOX, ax);
    let floor = flat_face(BOX, ax, z0);
    refused(&ft(&[(&floor, 4.0), (&floor, 5.0)]), "shellFaceRepeat");
}

#[test]
fn an_outward_shell_with_overrides_is_refused() {
    let ax = extrude_axis(BOX, 20.0);
    let z0 = lo_of(BOX, ax);
    let (top, floor) = (flat_face(BOX, ax, z0 + 20.0), flat_face(BOX, ax, z0));
    let s = format!(r#"{{"type":"shell","id":"S","faces":["{top}"],"thickness":2,"outward":true{}}}"#, ft(&[(&floor, 4.0)]));
    let (errors, _, _) = build(BOX, &s);
    assert_eq!(errors.len(), 1, "{errors:?}");
    assert!(errors[0].contains("shellFaceUnsupported"), "{errors:?}");
}

/// A floor as thick as the whole block leaves no cavity: refused by name, never an invalid body.
#[test]
fn a_floor_too_thick_for_the_body_is_refused() {
    let ax = extrude_axis(BOX, 20.0);
    let z0 = lo_of(BOX, ax);
    let (top, floor) = (flat_face(BOX, ax, z0 + 20.0), flat_face(BOX, ax, z0));
    let (errors, _, _) = build(BOX, &shell(&top, 2.0, &ft(&[(&floor, 25.0)])));
    assert_eq!(errors.len(), 1, "{errors:?}");
    assert!(errors[0].starts_with("S:"), "{errors:?}");
}

/// A faceThickness of the wrong shape is never ignored (which would give a plain uniform shell): it is `invalidValue` naming the
/// field and the offending row.
#[test]
fn a_malformed_face_thickness_is_refused_by_field() {
    let ax = extrude_axis(BOX, 20.0);
    let z0 = lo_of(BOX, ax);
    let (top, floor) = (flat_face(BOX, ax, z0 + 20.0), flat_face(BOX, ax, z0));
    let cases: Vec<(String, &str)> = vec![
        (format!(r#"{{"face":"{floor}","thickness":4}}"#), "faceThickness"), // an object, not a list
        (r#""thicker""#.to_string(), "faceThickness"),
        ("4".to_string(), "faceThickness"),
        (format!(r#"[{{"face":"{floor}","thickness":4}},"{floor}"]"#), "faceThickness[1]"),
        (format!(r#"[{{"face":"{floor}","thickness":4}},[1,2]]"#), "faceThickness[1]"),
        (r#"[{"thickness":4}]"#.to_string(), "faceThickness[0].face"),
        (r#"[{"face":7,"thickness":4}]"#.to_string(), "faceThickness[0].face"),
        (format!(r#"[{{"face":"{floor}"}}]"#), "faceThickness[0].thickness"),
        (format!(r#"[{{"face":"{floor}","thickness":null}}]"#), "faceThickness[0].thickness"),
        (format!(r#"[{{"face":"{floor}","thickness":true}}]"#), "faceThickness[0].thickness"),
        (format!(r#"[{{"face":"{floor}","thickness":-1}}]"#), "faceThickness[0].thickness"),
    ];
    for (ft, field) in cases {
        let s = format!(r#"{{"type":"shell","id":"S","faces":["{top}"],"thickness":2,"faceThickness":{ft}}}"#);
        let part = Part::from_json(&ck_json::parse(&doc(BOX, &s)).unwrap()).unwrap();
        let mut ex = Exec { brep: Brep::new(), labels: Noop };
        let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
        assert_eq!(r.errors.len(), 1, "{ft}: {:?}", r.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
        let e = &r.errors[0].error;
        assert_eq!(e.code, "invalidValue", "{ft}: {}", e.describe());
        let got = e.params.iter().find(|(k, _)| *k == "field").map(|(_, v)| format!("{v:?}"));
        assert_eq!(got.as_deref(), Some(format!("Str({field:?})").as_str()), "{ft}: {}", e.describe());
    }
    // an empty list or null is the plain shell
    for ft in ["[]", "null"] {
        let s = format!(r#"{{"type":"shell","id":"S","faces":["{top}"],"thickness":2,"faceThickness":{ft}}}"#);
        let (errors, _, valid) = build(BOX, &s);
        assert!(errors.is_empty() && valid, "{ft}: {errors:?}");
    }
}
