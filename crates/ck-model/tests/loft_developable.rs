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

/// Volume and area of the part's solid, after the kernel's own validity check.
fn measure(src: &str) -> (f64, f64) {
    let o = run_part(src);
    assert!(o.errors.is_empty(), "regen errors: {:?}", o.errors.iter().map(|e| (&e.feature, &e.error.code, &e.error.params)).collect::<Vec<_>>());
    let b = o.brep.body.as_ref().expect("a solid");
    let issues = ck_check::validate(b, 1e-6);
    assert!(issues.is_empty(), "invalid: {:?}", issues.iter().map(|i| (&i.code, &i.entity)).collect::<Vec<_>>());
    let m = ck_topo::mass::mass_props(b);
    (m.volume, m.area)
}

fn rel(got: f64, want: f64) -> f64 {
    (got - want).abs() / want.abs()
}

// Closed forms. Section at height z = h t of a hull of two parallel sections S, D is the Minkowski combination
// (1 - t) S + t D, of area (1 - t)^2 |S| + 2 t (1 - t) M + t^2 |D| (M the mixed area), so the volume is
// h (|S| + M + |D|) / 3.

/// Square 40 -> octagon (the square 28 with its corners cut at |x| + |y| = 20), 30 apart: volume 30 (1600 + 1120 + 656) / 3 = 33760;
/// area 1600 + 656 + four trapezoids + four triangles = 2256 + 624 sqrt 26 + 160 sqrt 22.
#[test]
fn square_to_octagon_is_the_hull() {
    let (v, a) = measure(include_str!("loft_lift/square_to_octagon.json"));
    assert!(rel(v, 33760.0) < 1e-9, "volume {v}");
    let area = 2256.0 + 624.0 * 26f64.sqrt() + 160.0 * 22f64.sqrt();
    assert!(rel(a, area) < 1e-9, "area {a} vs {area}");
}

/// Square 40 -> circle r 15, 30 apart: volume 28000 + 2250 pi; area 1600 + 225 pi + 400 sqrt 37 + four oblique cone pieces.
#[test]
fn square_to_round_is_the_hull() {
    let (v, a) = measure(include_str!("loft_lift/square_to_round.json"));
    let vol = 28000.0 + 2250.0 * std::f64::consts::PI;
    assert!(rel(v, vol) < 1e-7, "volume {v} vs {vol}");
    // the cones' area has no closed form: bounded by the flat parts and by an independent mesh-free integral below
    let flat = 1600.0 + 225.0 * std::f64::consts::PI + 400.0 * 37f64.sqrt();
    assert!(a > flat && a < flat + 4.0 * 1500.0, "area {a}");
    // two independent references (an OCCT build and a second kernel, from the bench's description) agree on 6241.37284 to 6e-11
    assert!(rel(a, 6241.372840065616) < 1e-6, "area {a}");
    // the same hull three times larger scales volume by 27 and area by 9
    let (v3, a3) = measure(include_str!("loft_lift/square_to_round_three_times_larger.json"));
    assert!(rel(v3, 27.0 * v) < 1e-9, "scaled volume {v3}");
    assert!(rel(a3, 9.0 * a) < 1e-9, "scaled area {a3}");
}

// ---- twisted tapering square (spiral rails)

/// A square of side 30 turning half a turn into a square of side 10 over 40: the section at height z is a square of
/// side s = 30 - z/2, its turn changing nothing of its area, so V = integral of s^2 = 52000/3. The wall area is the
/// reference's W-sum (the area element of a wall point u along the side is sqrt(1 + (k u - c)^2), k = pi/40, c = -1/4).
#[test]
fn twisted_tapering_square_has_the_closed_form_volume() {
    let (v, a) = measure(include_str!("loft_lift/twisted_tapering_square.json"));
    assert!(rel(v, 52000.0 / 3.0) < 1e-7, "volume {v}");
    // independent numeric integral of the wall area: 4 walls, W = int_0^40 int_-h^h sqrt(1 + (k u - c)^2) du dz
    let (k, n) = (std::f64::consts::PI / 40.0, 4000usize);
    let mut w = 0.0;
    for iz in 0..n {
        let z = (iz as f64 + 0.5) * 40.0 / n as f64;
        let h = 15.0 - z / 4.0;
        let m = 400;
        for iu in 0..m {
            let u = -h + (iu as f64 + 0.5) * 2.0 * h / m as f64;
            w += (1.0 + (k * u + 0.25).powi(2)).sqrt() * (2.0 * h / m as f64) * (40.0 / n as f64);
        }
    }
    let area = 900.0 + 100.0 + 4.0 * w;
    assert!(rel(a, area) < 1e-5, "area {a} vs {area}");
}

// ---- exact guide curves

/// The slab pinched on four cubic guides (bench loft/slab-pinched-on-four-guides): V = 426312/175, area 300 + 4 * 15.2 * 30.
#[test]
fn slab_on_four_exact_guides() {
    let (v, a) = measure(include_str!("loft_lift/slab_pinched_on_four_guides.json"));
    assert!(rel(v, 426312.0 / 175.0) < 1e-9, "volume {v} vs {}", 426312.0 / 175.0);
    assert!(rel(a, 300.0 + 4.0 * 15.2 * 30.0) < 1e-9, "area {a}");
}

/// The square spire on four guides ending at the apex (bench loft/square-spire-on-four-guides): V = 329832/35, area 11988/5.
#[test]
fn square_spire_on_four_exact_guides() {
    let (v, a) = measure(include_str!("loft_lift/square_spire_on_four_guides.json"));
    assert!(rel(v, 329832.0 / 35.0) < 1e-9, "volume {v} vs {}", 329832.0 / 35.0);
    assert!(rel(a, 11988.0 / 5.0) < 1e-9, "area {a}");
}
