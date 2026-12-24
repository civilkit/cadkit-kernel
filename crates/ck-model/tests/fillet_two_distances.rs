//! Two-distance fillet (`filletType: "distances"`, `distance` on the first face of the pick, `distance2` on the second): the
//! round meets each face at its own distance from the edge, its section the ellipse arc tangent to both faces there.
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

fn run(features: &str) -> (Option<Body>, Vec<(String, String)>) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::parse(&src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    (ex.0.body.clone(), r.errors.iter().map(|e| (e.error.code.to_string(), e.error.describe())).collect())
}

/// A block 60 x 40 x 30 on the top plane (world: x 0..60, z -40..0, y 0..30; `E1.C1` the top at y = 30, `E1.S.e1` the side at
/// z = 0).
fn block() -> String {
    r#"{"type":"sketch","id":"S1","plane":{"kind":"std","id":"top"},"constraints":[],"points":[{"id":"p0","x":0,"y":0},{"id":"p1","x":60,"y":0},{"id":"p2","x":60,"y":40},{"id":"p3","x":0,"y":40}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"}]},{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":30}"#.to_string()
}

const BLOCK_VOL: f64 = 60.0 * 40.0 * 30.0;

fn fillet(fields: &str) -> String {
    format!(r#"{},{{"type":"fillet","id":"F2","filletType":"distances",{fields},"edges":[{{"faces":["E1.C1","E1.S.e1"],"at":[30,30,0]}}]}}"#, block())
}

fn vol(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

fn clean(b: &Body) {
    let issues = ck_check::validate(b, ck_model::features::TOL);
    assert!(issues.is_empty(), "{:?}", issues.iter().map(|i| format!("{} {}", i.code, i.entity)).collect::<Vec<_>>());
    let m = ck_tess::mesh::tessellate(b).mesh;
    let open = ck_check::tessellation::check_mesh_why(b, &m.positions, &m.tri_face, &m.failed, &m.failed_why);
    assert!(open.is_empty(), "{:?}", open.iter().map(|i| i.detail.clone()).collect::<Vec<_>>());
}

#[test]
fn a_two_distance_fillet_meets_each_face_at_its_own_distance() {
    let (b, errs) = run(&fillet(r#""distance":20,"distance2":15"#));
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    clean(&b);
    // a quarter ellipse with semi-axes 20 (along the top) and 15 (down the side) taken off a 60 long edge
    let want = BLOCK_VOL - 20.0 * 15.0 * (1.0 - std::f64::consts::FRAC_PI_4) * 60.0;
    assert!((vol(&b) - want).abs() < 1e-6 * BLOCK_VOL, "{} vs {want}", vol(&b));
    // the round leaves the top 20 from the edge and the side 15 below it
    let pts: Vec<ck_geom::Vec3> = b.vertex_ids().map(|v| b.vertex(v).p).collect();
    let top = |p: &&ck_geom::Vec3| (p.y - 30.0).abs() < 1e-9;
    let side = |p: &&ck_geom::Vec3| p.z.abs() < 1e-9;
    assert!(pts.iter().filter(top).all(|p| p.z < -20.0 + 1e-6), "{pts:?}");
    assert!(pts.iter().filter(top).any(|p| (p.z + 20.0).abs() < 1e-6), "{pts:?}");
    assert!(pts.iter().filter(side).all(|p| p.y < 15.0 + 1e-6), "{pts:?}");
    assert!(pts.iter().filter(side).any(|p| (p.y - 15.0).abs() < 1e-6), "{pts:?}");
    assert!(b.face_ids().any(|f| b.face_id_str(f) == "F2.B0"), "{:?}", b.face_ids().map(|f| b.face_id_str(f)).collect::<Vec<_>>());
}

#[test]
fn equal_distances_on_a_right_angle_are_the_circular_round() {
    let (b, errs) = run(&fillet(r#""distance":6"#));
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    clean(&b);
    let (c, errs) = run(&format!(r#"{},{{"type":"fillet","id":"F2","radius":6,"edges":[{{"faces":["E1.C1","E1.S.e1"],"at":[30,30,0]}}]}}"#, block()));
    assert!(errs.is_empty(), "{errs:?}");
    let want = vol(&c.unwrap());
    assert!((vol(&b) - want).abs() < 1e-6 * BLOCK_VOL, "{} vs {want}", vol(&b));
}

#[test]
fn the_pick_order_of_the_faces_decides_which_distance_goes_where() {
    let (b, errs) = run(&format!(r#"{},{{"type":"fillet","id":"F2","filletType":"distances","distance":20,"distance2":15,"edges":[{{"faces":["E1.S.e1","E1.C1"],"at":[30,30,0]}}]}}"#, block()));
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    clean(&b);
    let pts: Vec<ck_geom::Vec3> = b.vertex_ids().map(|v| b.vertex(v).p).collect();
    assert!(pts.iter().any(|p| (p.y - 30.0).abs() < 1e-9 && (p.z + 15.0).abs() < 1e-6), "{pts:?}");
    assert!(pts.iter().any(|p| p.z.abs() < 1e-9 && (p.y - 10.0).abs() < 1e-6), "{pts:?}");
}

#[test]
fn bad_distances_and_curved_edges_are_refused() {
    for fields in [r#""distance":0,"distance2":4"#, r#""distance":5,"distance2":-1"#, r#""distance2":4"#] {
        let (_, errs) = run(&fillet(fields));
        assert_eq!(errs.len(), 1, "{fields}: {errs:?}");
        assert_eq!(errs[0].0, "invalidValue", "{fields}: {errs:?}");
    }
    // a too large distance: the contact would leave the 30 high side
    let (_, errs) = run(&fillet(r#""distance":10,"distance2":35"#));
    assert_eq!(errs.len(), 1, "{errs:?}");
    // the rim of a cone (a drafted cylinder): not a straight edge between planes, nor the rim of a wall square to the cap
    let cone = r#"{"type":"sketch","id":"S1","plane":{"kind":"std","id":"top"},"constraints":[],"points":[{"id":"c0","x":0,"y":0}],"entities":[{"type":"circle","id":"k0","c":"c0","r":10}]},{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","draft":3,"depth":20}"#;
    let (_, errs) = run(&format!(r#"{cone},{{"type":"fillet","id":"F2","filletType":"distances","distance":3,"distance2":2,"edges":[{{"faces":["E1.C1","E1.S.k0"],"at":[10,0,20]}}]}}"#));
    assert_eq!(errs.len(), 1, "{errs:?}");
    assert_eq!(errs[0].0, "blendUnsupported", "{errs:?}");
}

/// The whole rim of a cylinder (R 10, 20 tall) is built by the rim builder (`spline_rim::try_rim_distances`): a quarter ellipse
/// with the leg 3 on the top and 2 down the side, swept round the axis. Pappus, by hand: the section's area a b (1 - pi/4) and its
/// moment about the side a^2 b (5/6 - pi/4) (a = 3 across the top, b = 2 down the side), so the round takes away
/// 2 pi (R A - m) = 75.4816464002 mm3.
#[test]
fn a_two_distance_round_of_a_cylinder_rim_is_exact_by_pappus() {
    use std::f64::consts::PI;
    let cyl = r#"{"type":"sketch","id":"S1","plane":{"kind":"std","id":"top"},"constraints":[],"points":[{"id":"c0","x":0,"y":0}],"entities":[{"type":"circle","id":"k0","c":"c0","r":10}]},{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":20}"#;
    let (b, errs) = run(&format!(r#"{cyl},{{"type":"fillet","id":"F2","filletType":"distances","distance":3,"distance2":2,"edges":[{{"faces":["E1.C1","E1.S.k0"],"at":[10,0,20]}}]}}"#));
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    clean(&b);
    let (a, h) = (3.0, 2.0);
    let removed = 2.0 * PI * (10.0 * a * h * (1.0 - PI / 4.0) - a * a * h * (5.0 / 6.0 - PI / 4.0));
    let want = PI * 100.0 * 20.0 - removed;
    assert!((vol(&b) - want).abs() < 1e-6 * removed, "{} vs {want} (off {:.3e})", vol(&b), vol(&b) - want);
}

/// A two-distance fillet and a full round read no `profile`: asked for one, they build exactly what they build without it
/// (a saved feature must not start failing) and say so with `filletProfileIgnored`. Circular, the default, warns nothing.
#[test]
fn a_profile_a_two_distance_fillet_or_a_full_round_cannot_use_is_reported() {
    let go = |features: String| {
        let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#)).unwrap();
        let mut ex = Exec(Brep::new());
        let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
        assert!(r.errors.is_empty(), "{:?}", r.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
        let warns: Vec<String> = r.warnings.iter().filter(|w| w.error.code == "filletProfileIgnored").map(|w| w.feature.clone()).collect();
        (vol(ex.0.body.as_ref().unwrap()), warns)
    };
    let distances = |extra: &str| fillet(&format!(r#""distance":2,"distance2":4{extra}"#));
    let full = |extra: &str| format!(r#"{},{{"type":"fillet","id":"F2","filletType":"fullRound","side1":"E1.S.e1","center":"E1.C1","side2":"E1.S.e3"{extra}}}"#, block());
    for (name, doc) in [("distances", &distances as &dyn Fn(&str) -> String), ("fullRound", &full)] {
        let (plain, warns) = go(doc(""));
        assert!(warns.is_empty(), "{name}: {warns:?}");
        let (v, warns) = go(doc(r#","profile":"circular""#));
        assert!(v == plain && warns.is_empty(), "{name} circular: {v} vs {plain}, {warns:?}");
        for extra in [r#","profile":"conic","rho":0.7"#, r#","profile":"curvature""#, r#","profile":"chord""#] {
            let (v, warns) = go(doc(extra));
            assert!(v == plain, "{name} {extra}: {v} vs {plain}");
            assert_eq!(warns, ["F2"], "{name} {extra}");
        }
    }
}
