//! Every edge of a box with one corner cut off aslant, rounded in one fillet: the union of every ball of radius `r` inside
//! it, so a sphere patch at each corner of the shrunk solid and the Steiner polynomial for volume and area. The box is
//! 24 x 18 x 12, the cut x/8 + y/6 + z/4 >= 1. Also: an add of a block a hair larger than the body says why it changed
//! nothing.
use ck_geom::surface::Surface;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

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

fn run(features: &str) -> (Body, Vec<String>, Vec<String>) {
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"bodyRules":2,"features":[{features}]}}"#)).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs = res.errors.iter().map(|e| e.error.code.clone()).collect();
    let warns = res.warnings.iter().map(|e| e.error.code.clone()).collect();
    (ex.0.body.clone().expect("a body"), errs, warns)
}

const CUT_BOX: &str = r#"{"type":"box","id":"F1","op":"add","center":[12,9,6],"size":[24,18,12]},
{"type":"plane","id":"F2","mode":"frame","origin":[8,0,0],"xDir":[-8,6,0],"yDir":[-8,0,4]},
{"type":"split","id":"F3","plane":{"kind":"feature","id":"F2"},"keep":"above"}"#;

const EDGES: [(&str, &str); 15] = [
    ("F1.C1", "F1.S.e1~2"), ("F1.C1", "F1.S.e2"), ("F1.C1", "F1.S.e3"), ("F1.C1", "F1.S.e4~2"), ("F1.C0~2", "F1.S.e2"),
    ("F1.S.e2", "F1.S.e3"), ("F1.S.e1~2", "F1.S.e2"), ("F1.C0~2", "F1.S.e3"), ("F1.S.e3", "F1.S.e4~2"), ("F1.C0~2", "F1.S.e4~2"),
    ("F1.C0~2", "F1.S.e1~2"), ("F1.C0~2", "F3.C0~2"), ("F1.S.e1~2", "F1.S.e4~2"), ("F1.S.e1~2", "F3.C0~2"), ("F1.S.e4~2", "F3.C0~2"),
];

/// Volume and area of the union of the balls: the shrunk box less its corner tetrahedron (the cut's triangle shrinks to
/// `s = 1 - r / r0` of its size, `r0` the radius at which it closes to a point), grown by `r`.
fn steiner(r: f64) -> (f64, f64) {
    let pi = std::f64::consts::PI;
    let (p, q, t) = (8.0f64, 6.0f64, 4.0f64);
    let len = (1.0f64 / (p * p) + 1.0 / (q * q) + 1.0 / (t * t)).sqrt();
    let n = [1.0 / (p * len), 1.0 / (q * len), 1.0 / (t * len)];
    // the plane n.x = 1 / len moved in by r cuts the corner (r, r, r) of the shrunk box
    let s = ((1.0 / len + r - r * (n[0] + n[1] + n[2])) / (1.0 / len)).max(0.0);
    let (a, b, c) = (24.0 - 2.0 * r, 18.0 - 2.0 * r, 12.0 - 2.0 * r);
    let (x, y, z) = (p * s, q * s, t * s);
    let tri = 0.5 * ((x * y).powi(2) + (y * z).powi(2) + (x * z).powi(2)).sqrt();
    let v = a * b * c - x * y * z / 6.0;
    let area = 2.0 * (a * b + b * c + c * a) - (x * y + y * z + x * z) / 2.0 + tri;
    // the edges' length times exterior angle: the box's, less the corner's three legs, plus the triangle's three sides
    let right = pi / 2.0;
    let m = right * (4.0 * (a + b + c) - x - y - z)
        + x.hypot(y) * n[2].acos()
        + y.hypot(z) * n[0].acos()
        + x.hypot(z) * n[1].acos();
    (v + area * r + 0.5 * m * r * r + 4.0 / 3.0 * pi * r * r * r, area + m * r + 4.0 * pi * r * r)
}

#[test]
fn every_edge_of_a_box_with_a_corner_cut_aslant_rounds_to_the_union_of_the_balls() {
    let edges: Vec<String> = EDGES.iter().map(|(a, b)| format!(r#"{{"faces":["{a}","{b}"]}}"#)).collect();
    // the radius at which the cut's triangle closes to a point: the ball in the box corner touches the plane
    let len = (1.0f64 / 64.0 + 1.0 / 36.0 + 1.0 / 16.0).sqrt();
    let closes = (1.0 / len) / ((1.0 / 8.0 + 1.0 / 6.0 + 1.0 / 4.0) / len - 1.0);
    for r in [0.5, 1.5, 2.5, closes] {
        let (body, errs, _) = run(&format!(r#"{CUT_BOX},{{"type":"fillet","id":"F4","radius":{r},"edges":[{}]}}"#, edges.join(",")));
        assert!(errs.is_empty(), "r {r}: {errs:?}");
        let issues = ck_topo::check::check(&body, 1e-6);
        assert!(issues.is_empty(), "r {r}: {issues:?}");
        let (want_v, want_a) = steiner(r);
        let mass = ck_topo::mass::mass_props(&body);
        assert!((mass.volume - want_v).abs() < 1e-8 * want_v, "r {r}: volume {} vs {want_v}", mass.volume);
        assert!((mass.area - want_a).abs() < 1e-8 * want_a, "r {r}: area {} vs {want_a}", mass.area);
        let count = |f: &dyn Fn(&Surface) -> bool| body.face_ids().filter(|&i| f(&body.face(i).surface)).count();
        let spheres = count(&|s| matches!(s, Surface::Sphere { .. }));
        let planes = count(&|s| matches!(s, Surface::Plane { .. }));
        let want = if r < closes { (10, 7) } else { (8, 6) };
        assert_eq!((spheres, planes), want, "r {r}");
        // the faces keep the names saved references use: the box's, the cut's and the rounds'
        let names: Vec<String> = body.face_ids().map(|i| body.face_id_str(i)).collect();
        let mut unique = names.clone();
        unique.sort();
        unique.dedup();
        assert_eq!(unique.len(), names.len(), "r {r}: {names:?}");
        for n in ["F1.C1", "F1.S.e2", "F1.S.e3", "F4.B0", "F4.B12", "F4.V0"] {
            assert!(names.iter().any(|x| x == n), "r {r}: no {n} in {names:?}");
        }
    }
}

#[test]
fn an_add_a_hair_larger_than_the_body_warns_that_the_difference_is_below_tolerance() {
    let (body, errs, warns) = run(
        r#"{"type":"box","id":"A","op":"add","center":[5,3,2],"size":[10,6,4]},
{"type":"box","id":"B","op":"add","center":[5,3,2],"size":[10.000002,5.9999998,4.00001]}"#,
    );
    assert!(errs.is_empty(), "{errs:?}");
    assert_eq!(warns, ["addNoEffect"]);
    let v = ck_topo::mass::mass_props(&body).volume;
    assert!((v - 240.0).abs() < 1e-3, "{v}");
}
