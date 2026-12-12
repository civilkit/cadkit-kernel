//! benchmark corpus `edit/*` cases (deleteFace heal, moveFace) with closed-form volume and area.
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

fn run(src: &str) -> (Option<Body>, Vec<(String, String)>) {
    let part = Part::parse(src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    (ex.0.body.clone(), r.errors.iter().map(|e| (e.error.code.to_string(), e.error.describe())).collect())
}

/// Build the case, assert it builds clean, valid, closed, and matches the closed-form volume and area.
fn check(src: &str, vol: f64, area: f64) {
    let (b, errs) = run(src);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    let issues = ck_check::validate(&b, ck_model::features::TOL);
    assert!(issues.is_empty(), "{:?}", issues.iter().map(|i| format!("{} {}", i.code, i.entity)).collect::<Vec<_>>());
    let m = ck_tess::mesh::tessellate(&b).mesh;
    let open = ck_check::tessellation::check_mesh_why(&b, &m.positions, &m.tri_face, &m.failed, &m.failed_why);
    assert!(open.is_empty(), "{:?}", open.iter().map(|i| i.detail.clone()).collect::<Vec<_>>());
    let mp = ck_topo::mass::mass_props(&b);
    assert!((mp.volume - vol).abs() <= 1e-6 * vol, "volume {} vs {}", mp.volume, vol);
    let a = ck_topo::mass::mass_props(&b).area;
    assert!((a - area).abs() <= 1e-6 * area, "area {} vs {}", a, area);
}

macro_rules! case {
    ($(#[$m:meta])* $name:ident, $file:literal, $v:expr, $a:expr) => {
        #[test]
        $(#[$m])*
        fn $name() {
            check(include_str!(concat!("fixtures/face_delete/", $file, ".ckpart")), $v, $a);
        }
    };
}

const PI: f64 = std::f64::consts::PI;
case!(box_every_round_deleted, "box_every_round_deleted", 3840.0, 1504.0);
case!(cube_corner_rounds_deleted, "cube_corner_rounds_deleted", 1000.0, 600.0);
case!(#[ignore = "heal leaves VERTEX_OFF_CURVE (open)"] open_slot_deleted, "open_slot_deleted", 2000.0, 1000.0);
case!(#[ignore = "heal leaves VERTEX_OFF_CURVE (open)"] shaft_flat_deleted, "shaft_flat_deleted", 500.0 * PI, 250.0 * PI);
case!(#[ignore = "setup fillet refused (fillet area)"] hemisphere_rim_round_deleted, "hemisphere_rim_round_deleted", 250.0 * PI / 3.0, 75.0 * PI);
case!(#[ignore = "offset edge fit tolerance on cylinder/sphere circle (open)"] domed_post_round_deleted, "domed_post_round_deleted", 340.0 * PI / 3.0, 84.0 * PI);
case!(#[ignore = "offset edge fit tolerance (open)"] domed_post_cap_turned_rounds_deleted, "domed_post_cap_turned_rounds_deleted", 340.0 * PI / 3.0, 84.0 * PI);
case!(#[ignore = "healed faces do not close (open)"] ball_on_plate_root_round_deleted, "ball_on_plate_root_round_deleted", 464.0 * PI / 3.0, 176.0 * PI);
case!(#[ignore = "setup chamfer builds wrong volume (chamfer area)"] ball_on_plate_root_bevel_deleted, "ball_on_plate_root_bevel_deleted", 464.0 * PI / 3.0, 176.0 * PI);
case!(#[ignore = "setup fillet refused (fillet area)"] half_torus_outer_rim_round_deleted, "half_torus_outer_rim_round_deleted", 24.0 * PI * PI, 24.0 * PI * PI + 48.0 * PI);
case!(#[ignore = "setup fillet refused (fillet area)"] half_torus_both_rims_rounds_deleted, "half_torus_both_rims_rounds_deleted", 24.0 * PI * PI, 24.0 * PI * PI + 48.0 * PI);
// draft past closing (opt-in `closing: true`): hip roof, volume 2000/sqrt(3), area 3ab = 900
case!(box_top_drafted_away, "box_top_drafted_away", 2000.0 / 3f64.sqrt(), 900.0);

#[test]
fn draft_without_closing_still_refuses() {
    let src = include_str!("fixtures/face_delete/box_top_drafted_away.ckpart").replace(", \"closing\": true", "");
    let (_, errs) = run(&src);
    assert!(errs.iter().any(|(c, _)| c == "draftTooLarge"), "{errs:?}");
}
