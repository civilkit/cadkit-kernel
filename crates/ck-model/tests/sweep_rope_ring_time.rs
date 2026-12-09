//! A rope ring lashing (the pycad `wire` along a closed spline loop, gridded fifteen times): thirty circles of
//! diameter 6 swept along the two halves of the loop, each a body of its own. Guards the regen time of profile sweeps along
//! a spline (the row doubling to fit the tracks), and the volume of the thirty tubes.

use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, Tracer};
use ck_model::Part;
use std::time::Instant;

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

const DOC: &str = include_str!("fixtures/rope_ring_lashing.ckpart.json");

#[test]
fn rope_ring_lashing_thirty_tubes_in_time() {
    let part = Part::from_json(&ck_json::parse(DOC).unwrap()).unwrap();
    let t0 = Instant::now();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let result = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let t_regen = t0.elapsed().as_secs_f64();
    let errors: Vec<String> = result.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.describe())).collect();
    assert!(errors.is_empty(), "{errors:?}");
    let body = ex.brep.body.as_ref().expect("a body");
    let volume = ck_topo::mass::mass_props(body).volume;
    let t_all = t0.elapsed().as_secs_f64();
    eprintln!("rope ring: regen {t_regen:.2} s, with mass {t_all:.2} s, lumps {}, volume {volume:.3}", body.num_lumps());
    assert_eq!(body.num_lumps(), 30);
    // the closed polygon through the loop's eight points is a lower bound of the ring's length; the smooth ring is a
    // little longer (as the kit's pycad test)
    let p = [[-40.0f64, 0.0], [-32.0, 50.0], [0.0, 50.0], [32.0, 50.0], [40.0, 0.0], [32.0, -50.0], [0.0, -50.0], [-32.0, -50.0]];
    let poly: f64 = (0..8).map(|i| (p[i][0] - p[(i + 1) % 8][0]).hypot(p[i][1] - p[(i + 1) % 8][1])).sum();
    let one = volume / 15.0 / (std::f64::consts::PI * 9.0);
    assert!(one > poly * 0.98 && one < poly * 1.12, "one ring's length {one} against the polygon's {poly}");
    // Pappus: each tube is pi r^2 times its path's length (the radius is well under the path's least radius of curvature),
    // the two halves' lengths by 30-point Gauss-Legendre per cubic piece of the same chord-length splines (offline)
    let want = 15.0 * std::f64::consts::PI * 9.0 * (169.45418947209768 + 169.45416043326338);
    assert!((volume - want).abs() <= 1e-6 * want, "volume {volume} against Pappus {want} ({:e})", (volume - want) / want);
    // measured on the build machine: 799 s when the doubling ran each half to ~3600 rows (one smooth quintic through the pieces'
    // meetings converged at second order), 34 s at 160 rows (piece by piece). Loose, so a loaded box passes.
    assert!(t_all < 120.0, "the thirty tubes took {t_all:.1} s");
}
