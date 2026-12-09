//! Chamfer with a distance that varies linearly along one edge on each face independently (a ruled chamfer face).
use ck_geom::Vec3;
use ck_ops::blend::chamfer_var::chamfer_two_laws;
use ck_ops::blend::vertex::polyhedron;
use ck_topo::body::{Body, FaceName};

fn cube(a: f64) -> Body {
    let v = |x: f64, y: f64, z: f64| Vec3::new(x * a, y * a, z * a);
    let q = |pts: [Vec3; 4], i: usize| (pts.to_vec(), FaceName::side("F1", &format!("P{i}")));
    // counter-clockwise about the outward normals
    let polys = vec![
        q([v(0., 0., 0.), v(0., 1., 0.), v(1., 1., 0.), v(1., 0., 0.)], 0), // z = 0
        q([v(0., 0., 1.), v(1., 0., 1.), v(1., 1., 1.), v(0., 1., 1.)], 1), // z = 1
        q([v(0., 0., 0.), v(1., 0., 0.), v(1., 0., 1.), v(0., 0., 1.)], 2), // y = 0
        q([v(0., 1., 0.), v(0., 1., 1.), v(1., 1., 1.), v(1., 1., 0.)], 3), // y = 1
        q([v(0., 0., 0.), v(0., 0., 1.), v(0., 1., 1.), v(0., 1., 0.)], 4), // x = 0
        q([v(1., 0., 0.), v(1., 1., 0.), v(1., 1., 1.), v(1., 0., 1.)], 5), // x = 1
    ];
    polyhedron(&polys)
}

fn vol(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

#[test]
fn one_distance_grows_while_the_other_stays() {
    // cube of side 10; edge x = 10, y = 10; distance on x = 10 face 1 + z/5 (1 at the bottom, 3 at the top), 2 on y = 10.
    // V = 1000 - integral d1 d2 / 2 dz = 1000 - 20 = 980; area 584.6818133753055 (ruled surface, hyperbolic paraboloid)
    let b = cube(10.0);
    let out = chamfer_two_laws(&b, &("F1.S.P5".to_string(), "F1.S.P3".to_string(), Vec3::new(10.0, 10.0, 0.5)), [1.0, 3.0], [2.0, 2.0], "F2", 1e-6).expect("built");
    assert!(ck_topo::check::check(&out, 1e-6).is_empty());
    assert!((vol(&out) - 980.0).abs() < 1e-7, "{}", vol(&out));
    let a = ck_topo::mass::mass_props(&out).area;
    assert!((a - 584.6818133753055).abs() < 1e-5, "{a}");
    assert_eq!(out.face_ids().count(), 7);
}

#[test]
fn equal_ratio_laws_give_a_plane() {
    // d1 = 1 -> 3 and d2 = 2 -> 6 keep the ratio: planar chamfer face, V = 1000 - integral d1 d2 / 2 = 1000 - 10 * (2 + 6 + 4 ... )
    // d1 d2 / 2 = (1 + 2 z/10)(2 + 4 z/10)/2 = (1 + 0.2 z)^2 ; integral over 0..10 = 10 * (1 + 2 + 4... ) = (3^3 - 1) / (3 * 0.2) = 26 / 0.6
    let b = cube(10.0);
    let out = chamfer_two_laws(&b, &("F1.S.P5".to_string(), "F1.S.P3".to_string(), Vec3::new(10.0, 10.0, 0.5)), [1.0, 3.0], [2.0, 6.0], "F2", 1e-6).expect("built");
    assert!(ck_topo::check::check(&out, 1e-6).is_empty());
    let want = 1000.0 - 26.0 / 0.6;
    assert!((vol(&out) - want).abs() < 1e-7, "{} vs {want}", vol(&out));
}
