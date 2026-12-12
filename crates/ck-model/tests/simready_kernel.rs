//! Reduced cases from the SimReady corpus (Sand3D programs through the app's Python import), one per kernel gap
//! fixed. Each part is the smallest feature list that still showed the failure (fixtures under `fixtures/simready/`);
//! every test checks the result against something independent of the construction (a closed form, or the same
//! cut made on one body at a time).
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;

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

/// (volume, lumps) of the regenerated part; no feature errors and a valid body.
fn build(part: &Part) -> (f64, usize) {
    let mut ex = Exec(Brep::new());
    let r = regen::regen(part, &RegenOpts::default(), &mut ex);
    let errs: Vec<String> = r.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect();
    assert!(errs.is_empty(), "{errs:?}");
    let b = ex.0.body.expect("body");
    let iss = ck_check::validate(&b, 1e-6);
    assert!(iss.is_empty(), "{:?}", iss.iter().map(|i| format!("{} {}", i.code, i.detail)).collect::<Vec<_>>());
    (ck_topo::mass::mass_props(&b).volume, b.num_lumps())
}

fn without(src: &str, ids: &[&str]) -> Part {
    let mut p = Part::parse(src).unwrap();
    p.features.iter_mut().filter(|f| ids.contains(&f.id.as_str())).for_each(|f| f.suppressed = true);
    p
}

const HOLE_TWO_BODIES: &str = include_str!("fixtures/simready/hole_overlapping_bodies.ckpart.json");

/// A through hole (d 12) drilled across two bodies made with `newBody` that share volume: a triangular fin standing on
/// a rounded plate (air filter box, "other shapes"). The cut of the whole body failed (`booleanFailed`, the faces of one
/// body lie inside the other); a hole cuts each body, so the result is the two bodies each cut on its own.
#[test]
fn hole_through_overlapping_new_bodies() {
    let (v, lumps) = build(&Part::parse(HOLE_TWO_BODIES).unwrap());
    // each body drilled alone (the other one's extrude suppressed): a one-lump cut, the path that always worked
    let (fin, _) = build(&without(HOLE_TWO_BODIES, &["F4126"]));
    let (plate, _) = build(&without(HOLE_TWO_BODIES, &["F4085"]));
    // the plate in closed form: a 38 x 54 rounded rectangle (corner r 3), 5 thick, less the d 12 hole through its middle
    let pi = std::f64::consts::PI;
    let plate_cf = 5.0 * (38.0 * 54.0 - (4.0 - pi) * 9.0 - pi * 36.0);
    assert!((plate - plate_cf).abs() < 1e-6 * plate_cf, "plate {plate} vs {plate_cf}");
    // the fin: a 30 x 24 right triangle, 3 thick, less what the hole takes of its corner, so below 1080 and above 0
    assert!(fin > 0.0 && fin < 1080.0, "fin {fin}");
    assert!((v - (fin + plate)).abs() < 1e-6 * v, "both {v} vs {fin} + {plate}");
    assert!(lumps >= 2, "the two bodies stay apart: {lumps}");
}

/// The body of the regenerated part, with no feature errors (validity not asked).
fn body_of(part: &Part) -> ck_topo::body::Body {
    let mut ex = Exec(Brep::new());
    let r = regen::regen(part, &RegenOpts::default(), &mut ex);
    let errs: Vec<String> = r.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect();
    assert!(errs.is_empty(), "{errs:?}");
    ex.0.body.expect("body")
}

const ELLIPSE_NOTCH: &str = include_str!("fixtures/simready/ellipse_notch_long_bar.ckpart.json");

/// A 6754 mm bar (600 x 161) notched along its whole length at one corner by an extruded ellipse (semi-axes 27.5 across,
/// 32.5 up, centre 1.5 inside the side wall and 20 below the floor; a T-slot extrusion profile). The side wall and the
/// floor run along the ellipse's rulings; marched, their lines were lost (the step followed the 6.8 m overlap box, not
/// the ellipse) and the cut failed (`booleanFailed`). The volume: the bar less the notch's section, which is the part of
/// the ellipse inside the bar's corner, integrated here, times the length.
#[test]
fn ellipse_notch_along_long_bar() {
    let (v, _) = build(&Part::parse(ELLIPSE_NOTCH).unwrap());
    let (cx, cz, a, b) = (-298.5_f64, 172.0_f64, 27.5_f64, 32.5_f64);
    let n = 400_000;
    let (z0, z1) = (192.0, cz + b);
    let h = (z1 - z0) / n as f64;
    let notch: f64 = (0..n)
        .map(|i| {
            let z = z0 + (i as f64 + 0.5) * h;
            let w = 1.0 - ((z - cz) / b).powi(2);
            if w <= 0.0 {
                return 0.0;
            }
            let hw = a * w.sqrt();
            ((cx + hw) - (cx - hw).max(-300.0)).max(0.0) * h
        })
        .sum();
    let want = 6754.0 * (600.0 * 161.0 - notch);
    assert!(notch > 200.0 && notch < 215.0, "notch section {notch}");
    assert!((v - want).abs() < 1e-6 * want, "volume {v} vs {want}");
}

const SPLINE_ROOF: &str = include_str!("fixtures/simready/beam_under_spline_roof.ckpart.json");

/// A 6 m roof extruded from a profile with a spline underside, and a 5600 x 300 x 220 beam added below it whose top
/// face runs along the roof's rulings and crosses the spline (structure ceiling). Marched, the lines were lost (the step
/// follows the 6 m overlap box) and the add failed (`booleanFailed`). Checked: valid, and inclusion-exclusion with the
/// two operands and their intersection (a separate boolean); the beam against its closed form.
#[test]
fn beam_under_long_spline_roof() {
    let (v, _) = build(&Part::parse(SPLINE_ROOF).unwrap());
    let roof = body_of(&without(SPLINE_ROOF, &["F1010"]));
    let beam = body_of(&without(SPLINE_ROOF, &["F1007"]));
    let vol = |x: &ck_topo::body::Body| ck_topo::mass::mass_props(x).volume;
    let vb = vol(&beam);
    assert!((vb - 5600.0 * 300.0 * 220.0).abs() < 1e-6 * vb, "beam {vb}");
    let common = ck_ops::boolean::boolean(&roof, &beam, ck_ops::boolean::Op::Intersect, 1e-6).expect("intersect");
    let vc = vol(&common.body);
    let sum = vol(&roof) + vb;
    assert!(vc > 0.0 && vc < vb, "common {vc}");
    assert!((v + vc - sum).abs() < 1e-6 * sum, "union {v} + common {vc} vs {sum}");
}
