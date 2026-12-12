//! benchmark corpus cases that came out wrong or refused on a run of main: each built from its features, held to its closed
//! form (or to the reference the case names), valid, one lump, closed when meshed, and where the side or the kind of a
//! face is the point, probed for it.
//!
//! * `swept/tetrahedron-screwed`: the sweep's acceptance check called a corner of the tetrahedron outside the result
//!   while the corner's helix is an edge of it (ray parity at a point on the boundary).
//! * `offset/napkin-ring-grown`: the rims were rounded by fitted free-form surfaces, within about 1e-6 of the tori they
//!   are; the turned body's exact offset (tori) is now used. When that exact build fails, the fitted result is refused
//!   (forced with `offset_body::with_turned_build_refused`).
//! * `offset/nurbs-ball-grown`: grown by 2 (the case's distance) and by 1 (what its document asked), balls of radius 7
//!   and 6.
//! * `thicken/bent-flange` and `-past-its-bend`: `front` is along the sheet's face normal, which on this sheet points
//!   away from the bend's axis (out of the bend): front by 1 is the bracket with the bend's radii 2 and 3; back by 1 the
//!   one inside, radii 1 and 2; back by 3 (past the bend's radius) is refused.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use std::f64::consts::PI;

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

/// Regenerate the features; the errors and the body.
fn run(features: &str) -> (Vec<String>, Option<ck_topo::body::Body>) {
    let text = format!(r#"{{"format":"ck-part","version":1,"features":{features}}}"#);
    let part = Part::parse(&text).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    (res.errors.iter().map(|e| format!("{} {}", e.feature, e.error.describe())).collect(), ex.0.body)
}

/// Built, valid, one lump, closed when meshed, volume and area within `rel` of the given values.
fn check(name: &str, features: &str, vol: f64, area: f64, rel: f64) -> ck_topo::body::Body {
    let (errs, b) = run(features);
    assert!(errs.is_empty(), "{name}: {errs:?}");
    let b = b.unwrap_or_else(|| panic!("{name}: no body"));
    let issues = ck_check::validate(&b, ck_model::features::TOL);
    assert!(issues.is_empty(), "{name}: {:?}", issues.iter().map(|i| format!("{} {}", i.code, i.entity)).collect::<Vec<_>>());
    assert_eq!(b.lump_ids().count(), 1, "{name}");
    let m = ck_tess::mesh::tessellate(&b).mesh;
    let open = ck_check::tessellation::check_mesh_why(&b, &m.positions, &m.tri_face, &m.failed, &m.failed_why);
    assert!(open.is_empty(), "{name}: {:?}", open.iter().map(|i| i.detail.clone()).collect::<Vec<_>>());
    let mp = ck_topo::mass::mass_props(&b);
    eprintln!("{name}: volume {:.12} want {vol:.12}; area {:.12} want {area:.12}", mp.volume, mp.area);
    assert!((mp.volume - vol).abs() <= rel * vol, "{name}: volume {} want {vol}", mp.volume);
    assert!((mp.area - area).abs() <= rel * area, "{name}: area {} want {area}", mp.area);
    b
}

/// Inside (`true`) or outside the body, never on it.
fn inside(b: &ck_topo::body::Body, p: [f64; 3]) -> bool {
    use ck_ops::contain::{Containment, Loc};
    match Containment::new(b, 1e-7).classify_point(ck_core::linalg::Vec3::new(p[0], p[1], p[2]), 1e-7) {
        Loc::In => true,
        Loc::Out => false,
        Loc::On => panic!("{p:?} is on the boundary"),
    }
}

#[test]
fn tetrahedron_screwed() {
    let features = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/tetrahedron_screwed.json")).unwrap();
    // the case's reference: three kernels agree to 2e-10 (volume) and 7e-11 (area)
    check("tetrahedron screwed", &features, 153.4631140397, 324.9050838577, 1e-6);
}

const NAPKIN: &str = r#"{"type":"sphere","id":"F1","op":"add","center":[0,0,0],"radius":5},{"type":"sketch","id":"S2","plane":{"kind":"std","id":"front"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"c1","c":"c","r":3}],"constraints":[]},{"type":"extrude","id":"F2","op":"cut","sketch":"S2","end":"throughBoth","depth":0},{"type":"offsetBody","id":"F9","distance":1,"corners":"round"}"#;

#[test]
fn napkin_ring_grown_has_exact_torus_rims() {
    let (r, rr, h, d) = (3.0f64, 5.0f64, 8.0f64, 1.0f64);
    let th = (4.0f64 / 3.0).atan();
    let vol = PI * h.powi(3) / 6.0 + 2.0 * PI * (2.0 * ((rr + d).powi(3) - rr.powi(3)) * th.sin() / 3.0 + h * (2.0 * r * d - d * d) / 2.0 + r * (PI - th) * d * d - 2.0 * d.powi(3) * th.sin() / 3.0);
    let area = 2.0 * PI * (2.0 * (rr + d).powi(2) * th.sin() + (r - d) * h + 2.0 * r * (PI - th) * d - 2.0 * d * d * th.sin());
    let b = check("napkin ring grown", &format!("[{NAPKIN}]"), vol, area, 1e-9);
    let kinds: Vec<&str> = b.face_ids().map(|f| b.face(f).surface.kind()).collect();
    assert!(kinds.iter().all(|k| ["sphere", "cylinder", "torus"].contains(k)), "{kinds:?}");
    assert!(kinds.contains(&"torus"), "{kinds:?}");
    // the STEP file carries the tori as tori
    let step = ck_io::step::write::write_step(&b, "napkin", &ck_io::step::write::StepOpts { unix_ms: 0.0 });
    assert!(step.contains("TOROIDAL_SURFACE") && !step.contains("B_SPLINE_SURFACE"));
}

/// The fall-back when the turned body's exact build fails, forced with the test seam (no bench case reaches it): the general
/// build rounds the rims with fitted free-form surfaces, within about 1e-6 of the tori they should be, which no check can
/// tell from the exact offset without the exact build. It is refused with the reason, not returned. Without the seam the
/// same document builds the exact offset: two tori, the grown ball and the grown bore, no free-form face.
#[test]
fn napkin_ring_grown_refuses_fitted_rims_when_the_turned_build_fails() {
    let (errs, _) = ck_model::features::offset_body::with_turned_build_refused(|| run(&format!("[{NAPKIN}]")));
    assert!(
        errs.len() == 1 && errs[0].starts_with("F9 offsetBodyInexact") && errs[0].contains("fitted free-form surfaces") && errs[0].contains("exact build from its half-section failed"),
        "{errs:?}"
    );
    let (errs, b) = run(&format!("[{NAPKIN}]"));
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    assert!((ck_topo::mass::mass_props(&b).volume - 737.0776973335801).abs() < 1e-9 * 737.0776973335801);
    let mut kinds: Vec<&str> = b.face_ids().map(|f| b.face(f).surface.kind()).collect();
    kinds.sort();
    assert_eq!(kinds, ["cylinder", "sphere", "torus", "torus"]);
    let step = ck_io::step::write::write_step(&b, "napkin", &ck_io::step::write::StepOpts { unix_ms: 0.0 });
    let count = |k: &str| step.matches(&format!("{k}(")).count();
    assert_eq!((count("TOROIDAL_SURFACE"), count("SPHERICAL_SURFACE"), count("CYLINDRICAL_SURFACE")), (2, 1, 1));
    assert!(!step.contains("B_SPLINE_SURFACE"));
}

const NURBS_BALL: &str = r#"{"type":"plane","id":"F1","mode":"frame","origin":[0.0,0.0,0.0],"xDir":[1,0.0,0.0],"yDir":[0.0,0.0,1]},{"type":"sketch","id":"F2","plane":{"kind":"feature","id":"F1"},"points":[{"id":"q0","x":0.0,"y":-5},{"id":"q1","x":5.0,"y":-5},{"id":"q2","x":5.0,"y":0},{"id":"q3","x":5.0,"y":5},{"id":"q4","x":0.0,"y":5},{"id":"ax0","x":0.0,"y":-6},{"id":"ax1","x":0.0,"y":6}],"entities":[{"type":"cvspline","id":"e1","pts":["q0","q1","q2","q3","q4"],"degree":2,"knots":[0,0,0,0.5,0.5,1,1,1],"weights":[1,0.7071067811865476,1,0.7071067811865476,1]},{"type":"line","id":"e2","p1":"q4","p2":"q0"},{"type":"line","id":"ax","p1":"ax0","p2":"ax1","construction":true}],"constraints":[]},{"type":"revolve","id":"F3","op":"add","sketch":"F2","axis":"ax","angle":360}"#;

#[test]
fn nurbs_ball_grown_by_its_distance() {
    for d in [2.0f64, 1.0] {
        let r = 5.0 + d;
        check(&format!("nurbs ball grown {d}"), &format!(r#"[{NURBS_BALL},{{"type":"offsetBody","id":"F9","distance":{d},"corners":"round"}}]"#), 4.0 * PI * r.powi(3) / 3.0, 4.0 * PI * r * r, 1e-9);
    }
}

const FLANGE: &str = r#"{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]}, {"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "a", "x": -10, "y": 0}, {"id": "o", "x": 0, "y": 0}, {"id": "c", "x": 0, "y": 2}, {"id": "q", "x": 2, "y": 2}, {"id": "b", "x": 2, "y": 12}], "entities": [{"type": "line", "id": "e1", "p1": "a", "p2": "o"}, {"type": "arc", "id": "e2", "c": "c", "p1": "o", "p2": "q"}, {"type": "line", "id": "e3", "p1": "q", "p2": "b"}], "constraints": []}, {"type": "surfaceExtrude", "id": "F3", "sketch": "F2", "end": "blind", "depth": 8, "flip": true}"#;

fn flange(side: &str, t: f64) -> String {
    format!(r#"[{FLANGE}, {{"type": "thicken", "id": "F4", "surface": "F3", "thickness": {t}, "side": "{side}"}}]"#)
}

/// Points 0.5 from the sheet at y = 4: below and above the floor, beyond and in front of the wall, out of and into the bend.
const OUT_OF_BEND: [[f64; 3]; 3] = [[-5.0, 4.0, -0.5], [2.5, 4.0, 7.0], [2.5 * 0.7071067811865476, 4.0, 2.0 - 2.5 * 0.7071067811865476]];
const INTO_BEND: [[f64; 3]; 3] = [[-5.0, 4.0, 0.5], [1.5, 4.0, 7.0], [1.5 * 0.7071067811865476, 4.0, 2.0 - 1.5 * 0.7071067811865476]];

#[test]
fn bent_flange_thickened_out_of_its_bend() {
    // front: along the face normal, out of the bend: w(2lt + pi((R + t)^2 - R^2)/4), l = 10, R = 2, t = 1, w = 8
    let b = check("bent flange front 1", &flange("front", 1.0), 191.41592653589794, 446.68583470577033, 1e-9);
    assert!(OUT_OF_BEND.iter().all(|&p| inside(&b, p)) && INTO_BEND.iter().all(|&p| !inside(&b, p)));
    // front by 3: the bend's radii 2 and 5
    check("bent flange front 3", &flange("front", 3.0), 8.0 * (60.0 + 21.0 * PI / 4.0), 2.0 * (60.0 + 21.0 * PI / 4.0) + 8.0 * (40.0 + PI * 7.0 / 2.0 + 6.0), 1e-9);
}

#[test]
fn bent_flange_thickened_into_its_bend() {
    // back: against the face normal, into the bend: w(2lt + pi(R^2 - (R - t)^2)/4), the bend's radii 1 and 2
    let b = check("bent flange back 1", &flange("back", 1.0), 8.0 * (20.0 + 3.0 * PI / 4.0), 2.0 * (20.0 + 3.0 * PI / 4.0) + 8.0 * (40.0 + PI * 3.0 / 2.0 + 2.0), 1e-9);
    assert!(INTO_BEND.iter().all(|&p| inside(&b, p)) && OUT_OF_BEND.iter().all(|&p| !inside(&b, p)));
    // past the bend's radius (thicken/bent-flange-past-its-bend): the bend's offset turns inside out; refused with the reason
    let (errs, _) = run(&flange("back", 3.0));
    assert!(errs.len() == 1 && errs[0].starts_with("F4 offsetTooLarge") && errs[0].contains("centre of curvature"), "{errs:?}");
}
