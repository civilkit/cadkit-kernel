//! `scale`: volumes (the determinant of the factors), validity (pcurves included), persistent names, the fixed point,
//! and the refusals that leave the body as it was.

use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, RegenResult, Tracer};
use ck_core::linalg::Vec3;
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

struct Run {
    result: RegenResult,
    body: Option<ck_topo::body::Body>,
    volume: f64,
    com: Vec3,
}

impl Run {
    fn errors(&self) -> Vec<String> {
        self.result.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.describe())).collect()
    }
    fn faces(&self) -> Vec<String> {
        let b = self.body.as_ref().unwrap();
        let mut v: Vec<String> = b.face_ids().map(|f| b.face_id_str(f)).collect();
        v.sort();
        v
    }
    fn bbox(&self) -> ([f64; 3], [f64; 3]) {
        let (a, b) = self.body.as_ref().unwrap().bbox();
        ([a.x, a.y, a.z], [b.x, b.y, b.z])
    }
    fn valid(&self) -> bool {
        ck_check::validate(self.body.as_ref().unwrap(), 1e-6).is_empty()
    }
    fn first_error(&self) -> Option<&ck_model::regen::FeatureError> {
        self.result.errors.first().map(|e| &e.error)
    }
}

fn run(features: &str) -> Run {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let result = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let mp = ex.brep.body.as_ref().map(|b| ck_topo::mass::mass_props(b));
    Run { result, body: ex.brep.body.clone(), volume: mp.as_ref().map_or(0.0, |m| m.volume), com: mp.map_or(Vec3::ZERO, |m| m.com) }
}

fn close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol * b.abs().max(1.0)
}

const BLOCK: &str = r#"
 {"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":40,"y":0},{"id":"p3","x":40,"y":20},{"id":"p4","x":0,"y":20}],
  "entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
 {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#;

/// Cylinder of radius 5, height 30 along y.
const ROD: &str = r#"
 {"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"c1","c":"c","r":5}],"constraints":[]},
 {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":30}"#;

/// The same rod with a 10 degree draft: a cone.
const CONE: &str = r#"
 {"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"c1","c":"c","r":5}],"constraints":[]},
 {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20,"draft":10}"#;

/// The block with a 6 mm hole through it along y.
const HOLED: &str = r#"
 {"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":40,"y":0},{"id":"p3","x":40,"y":20},{"id":"p4","x":0,"y":20}],
  "entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
 {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10},
 {"type":"sketch","id":"F3","plane":{"kind":"std","id":"top"},"points":[{"id":"c","x":20,"y":10}],"entities":[{"type":"circle","id":"c1","c":"c","r":3}],"constraints":[]},
 {"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"throughBoth","depth":0}"#;

const SPHERE: &str = r#"{"type":"sphere","id":"F1","op":"add","center":[1,2,3],"radius":10}"#;

fn scaled(base: &str, scale: &str) -> Run {
    run(&format!(r#"{base},{{"type":"scale","id":"F9",{scale}}}"#))
}

/// Scaled by `f` along the axes: no error, the volume times the product, a valid body, the same face names.
fn check_exact(base: &str, scale: &str, f: [f64; 3]) {
    let before = run(base);
    let r = scaled(base, scale);
    assert!(r.errors().is_empty(), "{scale}: {:?}", r.errors());
    assert!(close(r.volume, before.volume * f[0] * f[1] * f[2], 1e-9), "{scale}: volume {} vs {}", r.volume, before.volume * f[0] * f[1] * f[2]);
    assert!(r.valid(), "{scale}: {:?}", ck_check::validate(r.body.as_ref().unwrap(), 1e-6));
    assert_eq!(r.faces(), before.faces(), "{scale}: persistent names survive");
}

/// Refused with a detail and a hint, and the body is as it was.
fn check_refused(base: &str, scale: &str) {
    let before = run(base);
    let r = scaled(base, scale);
    let e = r.first_error().unwrap_or_else(|| panic!("{scale}: not refused"));
    assert_eq!(e.code, "invalidValue", "{scale}");
    let text = e.describe();
    assert!(text.contains("detail") && text.contains("hint"), "{scale}: {text}");
    assert!(close(r.volume, before.volume, 1e-12), "{scale}: the body changed");
    assert_eq!(r.faces(), before.faces());
}

#[test]
fn a_block_scales_along_each_axis_and_all_of_them() {
    for f in [[2.0, 1.0, 1.0], [1.0, 3.0, 1.0], [1.0, 1.0, 0.5], [1.5, 2.0, 0.75], [2.0, 2.0, 2.0]] {
        check_exact(BLOCK, &format!(r#""factor":[{},{},{}],"at":[0,0,0]"#, f[0], f[1], f[2]), f);
    }
}

#[test]
fn the_fixed_point_stays_put() {
    let before = run(BLOCK);
    let (lo, hi) = before.bbox();
    let r = scaled(BLOCK, r#""factor":2,"at":[10,0,0]"#);
    let (rlo, rhi) = r.bbox();
    assert!(close(rlo[0], 10.0 + 2.0 * (lo[0] - 10.0), 1e-9) && close(rhi[0], 10.0 + 2.0 * (hi[0] - 10.0), 1e-9), "{:?}", r.bbox());
    assert!(close(rlo[1], 2.0 * lo[1], 1e-9) && close(rhi[2], 2.0 * hi[2], 1e-9));
}

#[test]
fn without_a_point_it_scales_about_the_centre_of_mass() {
    let before = run(BLOCK);
    for s in [r#""factor":[2,1,3]"#, r#""factor":[2,1,3],"about":"centroid""#] {
        let r = scaled(BLOCK, s);
        assert!(r.errors().is_empty(), "{:?}", r.errors());
        assert!((r.com - before.com).len() < 1e-9, "{s}: {:?} vs {:?}", r.com, before.com);
    }
    let o = scaled(BLOCK, r#""factor":2,"about":"origin""#);
    assert!((o.com - before.com * 2.0).len() < 1e-9);
}

#[test]
fn a_cylinder_stretches_along_its_axis_and_scales_uniformly() {
    check_exact(ROD, r#""factor":[1,1.5,1],"at":[0,0,0]"#, [1.0, 1.5, 1.0]);
    check_exact(ROD, r#""factor":[1,0.4,1],"at":[3,7,1]"#, [1.0, 0.4, 1.0]);
    check_exact(ROD, r#""factor":2,"at":[0,0,0]"#, [2.0, 2.0, 2.0]);
    check_exact(ROD, r#""factor":[2,1,2],"at":[0,0,0]"#, [2.0, 1.0, 2.0]);
    let r = scaled(ROD, r#""factor":[1,1.5,1],"at":[0,0,0]"#);
    let (lo, hi) = r.bbox();
    assert!(close(hi[1] - lo[1], 45.0, 1e-9) && close(hi[0] - lo[0], 10.0, 1e-6), "{:?}", r.bbox());
}

#[test]
fn a_cone_keeps_its_shape_under_each_exact_scale() {
    check_exact(CONE, r#""factor":[1,1.5,1],"at":[0,0,0]"#, [1.0, 1.5, 1.0]);
    check_exact(CONE, r#""factor":[2,1,2],"at":[0,0,0]"#, [2.0, 1.0, 2.0]);
    check_exact(CONE, r#""factor":3,"at":[1,2,3]"#, [3.0, 3.0, 3.0]);
}

/// Stretched across the axis of a round face: the face becomes its rational B-spline patch with the net mapped (an elliptic
/// cylinder or cone), the volume is the old one times the product of the factors and the face names stay.
fn check_stretched(base: &str, scale: &str, f: [f64; 3]) {
    let before = run(base);
    let r = scaled(base, scale);
    assert!(r.errors().is_empty(), "{scale}: {:?}", r.errors());
    assert!(close(r.volume, before.volume * f[0] * f[1] * f[2], 1e-7), "{scale}: volume {} vs {}", r.volume, before.volume * f[0] * f[1] * f[2]);
    assert!(r.valid(), "{scale}: {:?}", ck_check::validate(r.body.as_ref().unwrap(), 1e-6));
    assert_eq!(r.faces(), before.faces(), "{scale}: persistent names survive");
}

#[test]
fn a_cylinder_stretched_across_its_axis_becomes_elliptic() {
    check_stretched(ROD, r#""factor":[2,1,1],"at":[0,0,0]"#, [2.0, 1.0, 1.0]);
    check_stretched(ROD, r#""factor":[1,1,3],"at":[0,0,0]"#, [1.0, 1.0, 3.0]);
    check_stretched(ROD, r#""factor":[2,1,3],"at":[0,0,0]"#, [2.0, 1.0, 3.0]);
    check_stretched(CONE, r#""factor":[2,1,1],"at":[0,0,0]"#, [2.0, 1.0, 1.0]);
    let r = scaled(ROD, r#""factor":[2,1,1],"at":[0,0,0]"#);
    let (lo, hi) = r.bbox();
    // the rod runs along y (the sketch plane `top` is the x-z plane): x doubles, z stays
    assert!(close(hi[0] - lo[0], 20.0, 1e-9) && close(hi[2] - lo[2], 10.0, 1e-9) && close(hi[1] - lo[1], 30.0, 1e-9), "{:?}", r.bbox());
}

#[test]
fn a_cylinder_cut_on_a_slant_and_stretched_across_its_axis_is_refused() {
    // a plane through the middle of the rod, leaning against its axis (y): the cut leaves an elliptic trim on the cylinder
    // that is no iso line of its B-spline form
    let slanted = format!(
        r#"{ROD},{{"type":"plane","id":"P1","mode":"frame","origin":[0,15,0],"xDir":[1,0,0],"yDir":[0,0.5,1]}},{{"type":"sketch","id":"S9","plane":{{"kind":"feature","id":"P1"}},"points":[{{"id":"a","x":-20,"y":-20}},{{"id":"b","x":20,"y":-20}},{{"id":"c","x":20,"y":20}},{{"id":"d","x":-20,"y":20}}],"entities":[{{"type":"line","id":"l1","p1":"a","p2":"b"}},{{"type":"line","id":"l2","p1":"b","p2":"c"}},{{"type":"line","id":"l3","p1":"c","p2":"d"}},{{"type":"line","id":"l4","p1":"d","p2":"a"}}],"constraints":[]}},{{"type":"extrude","id":"X9","op":"cut","sketch":"S9","end":"blind","depth":30}}"#
    );
    let before = run(&slanted);
    assert!(before.errors().is_empty(), "{:?}", before.errors());
    let rod = run(ROD);
    assert!(before.volume < rod.volume * 0.9 && before.volume > rod.volume * 0.1, "the cut takes a slanted part: {} of {}", before.volume, rod.volume);
    check_refused(&slanted, r#""factor":[2,1,1],"at":[0,0,0]"#);
}

#[test]
fn a_block_with_a_hole_along_y() {
    check_exact(HOLED, r#""factor":[1,2,1],"at":[0,0,0]"#, [1.0, 2.0, 1.0]);
    check_exact(HOLED, r#""factor":[2,2,2],"at":[5,5,5]"#, [2.0, 2.0, 2.0]);
    check_exact(HOLED, r#""factor":[2,1,2],"at":[0,0,0]"#, [2.0, 1.0, 2.0]);
    check_stretched(HOLED, r#""factor":[2,1,1],"at":[0,0,0]"#, [2.0, 1.0, 1.0]);
}

/// A torus under unequal factors: its rational patch with the net mapped (volume 2 pi^2 R r^2 times the product).
#[test]
fn a_torus_stretched_unevenly() {
    let torus = r#"{"type":"torus","id":"F1","op":"add","center":[0,0,0],"axis":[0,0,1],"majorRadius":30,"minorRadius":8}"#;
    let before = run(torus);
    assert!(before.errors().is_empty(), "{:?}", before.errors());
    check_stretched(torus, r#""factor":[1,1,2],"at":[0,0,0]"#, [1.0, 1.0, 2.0]);
    check_stretched(torus, r#""factor":[2,1,1],"at":[0,0,0]"#, [2.0, 1.0, 1.0]);
}

#[test]
fn a_sphere_scales_uniformly_or_becomes_an_ellipsoid() {
    check_exact(SPHERE, r#""factor":2,"at":[0,0,0]"#, [2.0, 2.0, 2.0]);
    check_exact(SPHERE, r#""factor":0.3,"at":[1,2,3]"#, [0.3, 0.3, 0.3]);
    // unequal factors: the exact rational B-spline form of the sphere with its net mapped
    let r = scaled(SPHERE, r#""factor":[1,2,1],"at":[0,0,0]"#);
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    assert!(r.valid(), "{:?}", ck_check::validate(r.body.as_ref().unwrap(), 1e-6));
    assert!(close(r.volume, 4.0 / 3.0 * std::f64::consts::PI * 1000.0 * 2.0, 1e-6), "{}", r.volume);
}

/// The ellipsoid of semi-axes 6, 4, 3 (volume 96 pi) and its upper half (48 pi): a unit ball, cut at its equator, scaled.
#[test]
fn an_ellipsoid_and_its_half() {
    let ball = r#"{"type":"sphere","id":"F1","op":"add","center":[0,0,0],"radius":1}"#;
    let r = scaled(ball, r#""factor":[6,4,3],"at":[0,0,0]"#);
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    assert!(r.valid(), "{:?}", ck_check::validate(r.body.as_ref().unwrap(), 1e-6));
    let pi = std::f64::consts::PI;
    assert!(close(r.volume, 96.0 * pi, 1e-6), "{}", r.volume);
    let cut = format!(r#"{ball},{{"type":"box","id":"F2","op":"cut","center":[0,0,-2],"size":[8,8,4]}}"#);
    let r = scaled(&cut, r#""factor":[6,4,3],"at":[0,0,0]"#);
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    assert!(r.valid(), "{:?}", ck_check::validate(r.body.as_ref().unwrap(), 1e-6));
    assert!(close(r.volume, 48.0 * pi, 1e-6), "{}", r.volume);
}

#[test]
fn bad_factors_and_no_body() {
    for s in [r#""factor":0"#, r#""factor":-1"#, r#""factor":[1,-2,1]"#, r#""factor":[1,2]"#, r#""factor":"x""#, r#""at":[0,0,0]"#] {
        let r = scaled(BLOCK, s);
        assert_eq!(r.first_error().map(|e| e.code.as_str()), Some("invalidValue"), "{s}: {:?}", r.errors());
    }
    let r = run(r#"{"type":"scale","id":"F1","factor":2}"#);
    assert_eq!(r.first_error().map(|e| e.code.as_str()), Some("nothingToCut"));
}

#[test]
fn factor_one_changes_nothing() {
    let before = run(BLOCK);
    let r = scaled(BLOCK, r#""factor":1"#);
    assert!(r.errors().is_empty());
    assert!(close(r.volume, before.volume, 1e-12));
}

/// A cone to its apex (a right triangle revolved about its leg), stretched across its axis: an elliptic cone of the same
/// height, volume pi r^2 h / 3 times the factors.
#[test]
fn a_pointed_cone_stretched_across_its_axis() {
    let cone = r#"
 {"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p1","x":0,"y":-10},{"id":"p2","x":10,"y":-10},{"id":"p3","x":0,"y":10},{"id":"a1","x":0,"y":-10,"fixed":true},{"id":"a2","x":0,"y":10}],
  "entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p1"},{"type":"line","id":"ax","p1":"a1","p2":"a2","construction":true}],"constraints":[]},
 {"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","end":"blind","angle":360}"#;
    let before = run(cone);
    assert!(before.errors().is_empty(), "{:?}", before.errors());
    assert!(close(before.volume, std::f64::consts::PI * 100.0 * 20.0 / 3.0, 1e-9), "{}", before.volume);
    check_stretched(cone, r#""factor":[2,1,1],"at":[0,0,0]"#, [2.0, 1.0, 1.0]);
}

/// Cut after the stretch: half of an elliptic rod and of an unevenly stretched torus. A cut that builds must give exactly
/// half (a refusal is allowed, a wrong body is not); prints which happened.
#[test]
fn halves_cut_after_an_uneven_stretch_are_exact_or_refused() {
    let torus = r#"{"type":"torus","id":"F1","op":"add","center":[0,0,0],"axis":[0,0,1],"majorRadius":30,"minorRadius":8}"#;
    for (name, base, fac, cut, whole) in [
        ("rod", ROD, "[2,1,1]", r#"{"type":"box","id":"K1","op":"cut","center":[20,15,0],"size":[40,60,40]}"#, 2.0 * std::f64::consts::PI * 25.0 * 30.0),
        ("torus", torus, "[1,1,2]", r#"{"type":"box","id":"K1","op":"cut","center":[38,0,0],"size":[76,152,152]}"#, 2.0 * 2.0 * std::f64::consts::PI.powi(2) * 30.0 * 64.0),
    ] {
        let r = run(&format!(r#"{base},{{"type":"scale","id":"F9","factor":{fac},"at":[0,0,0]}},{cut}"#));
        if r.errors().is_empty() {
            assert!(r.valid(), "{name}: {:?}", ck_check::validate(r.body.as_ref().unwrap(), 1e-6));
            assert!(close(r.volume, whole / 2.0, 1e-7), "{name}: volume {} vs {}", r.volume, whole / 2.0);
            eprintln!("{name}: half built exactly");
        } else {
            eprintln!("{name}: refused {:?}", r.errors());
        }
    }
}

/// A horn torus (a circle touching the axis, revolved) stretched across its axis: its rational patch is valid and holds the
/// old volume times the factors, but its one face gives no triangles (review repro). Refused, the body as it was.
#[test]
fn a_stretched_horn_torus_that_does_not_mesh_is_refused() {
    let horn = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"c","x":10,"y":0},{"id":"a1","x":0,"y":-30},{"id":"a2","x":0,"y":30}],"entities":[{"type":"circle","id":"e1","c":"c","r":10},{"type":"line","id":"ax","p1":"a1","p2":"a2","construction":true}],"constraints":[]},{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","end":"blind","angle":360}"#;
    let before = run(horn);
    assert!(before.errors().is_empty(), "{:?}", before.errors());
    assert!(close(before.volume, 2000.0 * std::f64::consts::PI.powi(2), 1e-9), "{}", before.volume);
    check_refused(horn, r#""factor":[2,1,1],"at":[0,0,0]"#);
}

/// A torus cut on a meridian (a half) and to a quarter, stretched. The mass integral of these trimmed patches is good to about
/// 1e-6 only (they read 2.3e-7 and 1.1e-7 off), so the volume alone cannot confirm them: they build when every mesh vertex of
/// a converted face, mapped back, lies on the old torus. Checked here on its own: the volume to 1e-5, a valid body with a
/// closed mesh, the same names, and every mesh vertex of the result, mapped back, on the surface of the face of the same name
/// before the stretch.
#[test]
fn torus_halves_on_a_meridian_and_quarters_stretch_exactly() {
    let torus = r#"{"type":"torus","id":"F1","op":"add","center":[0,0,0],"axis":[0,0,1],"majorRadius":30,"minorRadius":8}"#;
    let half = format!(r#"{torus},{{"type":"box","id":"K1","op":"cut","center":[-50,0,0],"size":[100,200,200]}}"#);
    let quarter = format!(r#"{half},{{"type":"box","id":"K2","op":"cut","center":[0,-50,0],"size":[200,100,200]}}"#);
    let pi2 = std::f64::consts::PI.powi(2);
    for (name, base, f, whole) in [("half", half.as_str(), [2.0, 1.0, 1.0], pi2 * 30.0 * 64.0), ("quarter", quarter.as_str(), [1.0, 2.0, 3.0], 0.5 * pi2 * 30.0 * 64.0)] {
        let before = run(base);
        assert!(before.errors().is_empty(), "{name}: {:?}", before.errors());
        assert!(close(before.volume, whole, 1e-6), "{name}: {} vs {whole}", before.volume);
        let r = scaled(base, &format!(r#""factor":[{},{},{}],"at":[0,0,0]"#, f[0], f[1], f[2]));
        assert!(r.errors().is_empty(), "{name}: {:?}", r.errors());
        assert!(r.valid(), "{name}: {:?}", ck_check::validate(r.body.as_ref().unwrap(), 1e-6));
        assert!(close(r.volume, whole * f[0] * f[1] * f[2], 1e-5), "{name}: volume {} vs {}", r.volume, whole * f[0] * f[1] * f[2]);
        assert_eq!(r.faces(), before.faces(), "{name}");
        let (b, o) = (r.body.as_ref().unwrap(), before.body.as_ref().unwrap());
        let m = ck_tess::mesh::tessellate(b).mesh;
        let open = ck_check::tessellation::check_mesh_why(b, &m.positions, &m.tri_face, &m.failed, &m.failed_why);
        assert!(open.is_empty(), "{name}: {:?}", open.iter().map(|i| i.detail.clone()).collect::<Vec<_>>());
        let ids: Vec<_> = b.face_ids().collect();
        let mut worst = 0.0f64;
        for (t, &fi) in m.tri_face.iter().enumerate() {
            let g = o.find_face(&b.face_id_str(ids[fi as usize])).expect("the face had this name before");
            for k in 0..3 {
                let i = 9 * t + 3 * k;
                let q = Vec3::new(m.positions[i] as f64 / f[0], m.positions[i + 1] as f64 / f[1], m.positions[i + 2] as f64 / f[2]);
                let (_, _, s) = o.face(g).surface.closest_point(q);
                worst = worst.max(s.dist(q));
            }
        }
        assert!(worst < 1e-4, "{name}: a mesh vertex mapped back lies {worst:e} off its face's old surface");
    }
}

/// A ball has no vertex or edge off the plane of its seam, so the box of those alone did not see it flattened: it came back
/// as a disc covered twice (or as a speck whose faces do not mesh) with no error.
#[test]
fn a_flattened_or_vanishing_ball_is_refused() {
    let ball = r#"{"type":"sphere","id":"F1","op":"add","center":[0,0,0],"radius":5}"#;
    let want = 4.0 / 3.0 * std::f64::consts::PI * 125.0;
    for factor in ["[1,1,1e-12]", "[1,1,1e-9]", "[1,1e-9,1]", "[1e-9,1,1]", "1e-5"] {
        let r = scaled(ball, &format!(r#""factor":{factor},"at":[0,0,0]"#));
        assert_eq!(r.errors().len(), 1, "{factor}: {:?} volume {}", r.errors(), r.volume);
        assert!((r.volume - want).abs() < 1e-6 * want && r.valid(), "{factor}: body changed, volume {}", r.volume);
    }
    let r = scaled(ball, r#""factor":[1,1,0.0001],"at":[0,0,0]"#);
    assert!(r.errors().is_empty() && r.valid(), "{:?}", r.errors());
}
