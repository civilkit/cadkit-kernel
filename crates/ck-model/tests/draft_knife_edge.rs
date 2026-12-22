//! A shelled tub whose outer sides are drafted in by exactly the wall thickness ends in a knife edge at the top: the rim face
//! between the outer and inner walls has no width left. The draft used to keep it (a face of zero area whose two loops run over
//! each other edge for edge), and `validate` failed the body; the rim face now goes and each drafted side meets its inner wall
//! along one edge. Only a rim of no width goes (its loops coincide to rounding): a rim 5e-7 wide is a face of the exact body,
//! and dropping it lost a strip of that width.
use ck_check::tessellation::check_mesh_why;
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;

struct Exec(Brep);
impl regen::FeatureExec for Exec {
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

/// Block `a x b x c`, hollowed to `t` with the top open, the four outer sides drafted about the bottom by `slope` per unit height.
fn tub(a: f64, b: f64, c: f64, t: f64, slope: f64) -> String {
    let deg = slope.atan().to_degrees();
    format!(
        r#"{{"format":"ck-part","version":1,"name":"tub","features":[
{{"id":"F1","type":"box","name":"A","op":"newBody","body":"A","center":[{ca},{cb},{cc}],"size":[{a},{b},{c}]}},
{{"id":"F2","type":"shell","name":"Shell","faces":["F1.C1"],"thickness":{t}}},
{{"id":"F3","type":"plane","name":"Plane","mode":"frame","origin":[0,0,0],"xDir":[0,1,0],"yDir":[-1,0,0],"visible":false}},
{{"id":"F4","type":"draft","name":"Draft","faces":["F1.S.e4~1","F1.S.e2~2","F1.S.e1~1","F1.S.e3~2"],"neutral":{{"kind":"feature","id":"F3"}},"angle":{deg}}}],
"seq":5,"rollback":null,"material":"steel","counters":{{}}}}"#,
        ca = a / 2.0,
        cb = b / 2.0,
        cc = c / 2.0
    )
}

fn check(json: &str, expected: f64) {
    check_faces(json, expected, 10)
}

/// Regenerates `json`: volume `expected` (to 1e-9), `faces` faces, and nothing for `validate` to report.
fn check_faces(json: &str, expected: f64, faces: usize) {
    let part = Part::parse(json).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(res.errors.is_empty(), "{:?}", res.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    let body = ex.0.body.clone().unwrap();
    let v = ck_topo::mass::mass_props(&body).volume;
    assert!(((v - expected) / expected).abs() < 1e-9, "volume {v}, expected {expected}");
    // the knife: outer bottom, four drafted sides, inner bottom, four inner walls (no rim face)
    assert_eq!(body.face_ids().count(), faces);
    let mut p: Vec<String> = ck_check::validate_strict(&body, 1e-6).into_iter().map(|i| format!("{} {}: {}", i.code, i.entity, i.detail)).collect();
    let m = ck_tess::mesh::tessellate_check(&body).mesh;
    p.extend(check_mesh_why(&body, &m.positions, &m.tri_face, &m.failed, &m.failed_why).into_iter().map(|i| format!("{} {}: {}", i.code, i.entity, i.detail)));
    assert!(p.is_empty(), "{p:?}");
}

/// 0.6 x 0.4 x 0.25, walls 0.03, sides leaning 0.12 per unit: exact volume 1551/125000.
#[test]
fn small_tub_drafted_to_a_knife_edge() {
    check(&tub(0.6, 0.4, 0.25, 0.03, 0.12), 1551.0 / 125000.0);
}

/// The same a hundred times the size: exact volume 12408.
#[test]
fn tub_drafted_to_a_knife_edge() {
    check(&tub(60.0, 40.0, 25.0, 3.0, 0.12), 12408.0);
}

/// Leaning in by less than the wall keeps a rim of some width: the rim face stays (11 faces).
#[test]
fn tub_drafted_short_of_a_knife_edge_keeps_its_rim() {
    let part = Part::parse(&tub(60.0, 40.0, 25.0, 3.0, 0.1)).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(res.errors.is_empty());
    let body = ex.0.body.clone().unwrap();
    assert_eq!(body.face_ids().count(), 11);
    assert!(ck_check::validate_strict(&body, 1e-6).is_empty());
}

/// Volume of the tub whose four outer sides lean in by `slope` per unit height about its bottom: the drafted block less the
/// cavity (exact while the rim keeps a width, `slope c <= t`).
fn tub_exact(a: f64, b: f64, c: f64, t: f64, slope: f64) -> f64 {
    let k = 2.0 * slope;
    a * b * c - k * (a + b) * c * c / 2.0 + k * k * c * c * c / 3.0 - (a - 2.0 * t) * (b - 2.0 * t) * (c - t)
}

/// Drafted to 5e-7 short of the knife edge (at 0.6 and at 60 mm): the rim face stays, 5e-7 wide, and the volume is exact
/// (it came out 2.96e-6 short at 0.6 mm when the rim was dropped within the draft's tolerance).
#[test]
fn tub_drafted_to_5e_7_short_of_a_knife_edge_keeps_its_rim() {
    for s in [0.01, 1.0] {
        let (a, b, c, t) = (60.0 * s, 40.0 * s, 25.0 * s, 3.0 * s);
        let slope = (t - 5e-7) / c;
        check_faces(&tub(a, b, c, t, slope), tub_exact(a, b, c, t, slope), 11);
    }
}
