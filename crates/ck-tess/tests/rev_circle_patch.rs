//! A rectangular patch of a surface of revolution whose profile is a circle (a quarter-round blend band as an exporter writes it: a
//! "spun" circle, not a torus) tessellates to its own area, for a profile that sits well off the axis and one that nearly touches it.
use ck_geom::curve::Curve;
use ck_geom::pcurve::pcurve_of;
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec3};
use ck_tess::mesh::tessellate;
use ck_topo::body::{Body, FaceName};
use std::f64::consts::FRAC_PI_2;

fn area(r_major: f64, a: f64, b: f64) -> (f64, f64, usize) {
    let profile = Curve::Circle { frame: Frame { o: Vec3::new(r_major, 0.0, 0.0), x: Vec3::new(1.0, 0.0, 0.0), y: Vec3::new(0.0, 0.0, 1.0), z: Vec3::new(0.0, -1.0, 0.0) }, r: 1.0 };
    let surface = Surface::Revolution { profile: Box::new(profile), axis_o: Vec3::ZERO, axis: Vec3::new(0.0, 0.0, 1.0) };
    let arc = |th: f64| Curve::Circle { frame: Frame { o: Vec3::new(r_major * th.cos(), r_major * th.sin(), 0.0), x: Vec3::new(th.cos(), th.sin(), 0.0), y: Vec3::new(0.0, 0.0, 1.0), z: Vec3::new(th.sin(), -th.cos(), 0.0) }, r: 1.0 };
    let at = |th: f64, v: f64| surface.eval(th, v);
    let mut body = Body::new();
    let lump = body.add_lump();
    let shell = body.add_shell(lump);
    let (p00, p01, p10, p11) = (body.add_vertex(at(a, 0.0)), body.add_vertex(at(a, FRAC_PI_2)), body.add_vertex(at(b, 0.0)), body.add_vertex(at(b, FRAC_PI_2)));
    let e_b = body.add_edge(arc(b), 0.0, FRAC_PI_2, p10, p11);
    let e_top = body.add_edge(Curve::Circle { frame: Frame { o: Vec3::new(0.0, 0.0, 1.0), x: Vec3::new(1.0, 0.0, 0.0), y: Vec3::new(0.0, 1.0, 0.0), z: Vec3::new(0.0, 0.0, 1.0) }, r: r_major }, a, b, p01, p11);
    let e_a = body.add_edge(arc(a), 0.0, FRAC_PI_2, p00, p01);
    let e_bot = body.add_edge(Curve::Circle { frame: Frame::identity(), r: r_major + 1.0 }, a, b, p00, p10);
    let f = body.add_face(shell, surface.clone(), true, FaceName::other("test", "rev"));
    let lp = body.add_loop(f);
    for (e, rev) in [(e_bot, false), (e_b, false), (e_top, true), (e_a, true)] {
        let ed = body.edge(e).clone();
        let pc = pcurve_of(&surface, &ed.curve, ed.t0, ed.t1, 1e-9).ok();
        assert!(pc.is_some(), "no pcurve for an edge");
        body.add_coedge(lp, e, rev, pc);
    }
    let want = (b - a) * (r_major * FRAC_PI_2 + 1.0);
    let t = tessellate(&body);
    if !t.mesh.failed.is_empty() { println!("r_major {r_major}: {:?}", t.mesh.failed_why); return (0.0, want, 0); }
    let got: f64 = t
        .mesh
        .positions
        .chunks_exact(9)
        .map(|p| {
            let q: Vec<Vec3> = (0..3).map(|k| Vec3::new(p[3 * k] as f64, p[3 * k + 1] as f64, p[3 * k + 2] as f64)).collect();
            0.5 * (q[1] - q[0]).cross(q[2] - q[0]).len()
        })
        .sum();
    (got, want, t.mesh.positions.len() / 9)
}

#[test]
fn a_circle_profile_revolution_patch_meshes_to_its_area() {
    for r_major in [3.0, 1.5, 1.1, 1.01, 1.001, 1.0002] {
        let (got, want, tris) = area(r_major, 0.15, 1.55);
        assert!((got / want - 1.0).abs() < 0.05, "r_major {r_major}: mesh area {got} ({tris} triangles), exact {want}");
    }
}
