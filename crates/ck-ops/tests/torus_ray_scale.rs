//! A line through a torus meets it in the same (scaled) parameters whatever the torus' size: the quartic's root
//! finder has absolute floors, and returned one root of four for a torus of radius 5e4 (the interior points of a
//! ten-thousand-times-larger torus were classified Out by their rays).
use ck_geom::{surface::Surface, Frame, Vec3};

#[test]
fn ray_roots_scale_with_the_torus() {
    let dirs = [Vec3::new(0.3, 0.5, 0.8).normalize(), Vec3::X, Vec3::Y, Vec3::new(-0.6, -0.48, 0.64)];
    let q0 = Vec3::new(3.3638517216606796, 5.102407326037925, 2.5228887912455096);
    for d in dirs {
        let base = ck_ops::intersect::cs::line_params(q0, d, &Surface::Torus { frame: Frame::identity(), major: 5.0, minor: 3.0 }, 1e-6).unwrap();
        for k in [1e-3, 1.0, 1e2, 1e4, 1e6] {
            let tor = Surface::Torus { frame: Frame::identity(), major: 5.0 * k, minor: 3.0 * k };
            let got = ck_ops::intersect::cs::line_params(q0 * k, d, &tor, 1e-6).unwrap();
            assert_eq!(got.len(), base.len(), "k={k} d={d:?}: {got:?} vs {base:?}");
            for (g, b) in got.iter().zip(&base) {
                assert!((g - b * k).abs() < 1e-8 * k, "k={k}: {g} vs {}", b * k);
            }
        }
    }
}
