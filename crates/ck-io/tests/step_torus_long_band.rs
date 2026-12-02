//! A torus face that is a band of more than half the tube (a rolled rim): two circles round the ring, the face on the
//! long side of them. The reader joins the two bounds with a seam and has to pick which of the two bands between the
//! circles is the face; taking the nearer copy (the shorter arc) read such a rim back as its complement, 146 188 mm3
//! off on each of two ring bodies of a multi-body part. The bounds' orientation (the face lies to the left of a loop
//! seen against the face normal) decides it.
use ck_geom::{Frame, Vec2, Vec3};
use ck_io::step::{read_step, write_step, StepOpts};
use ck_topo::make::revolve::revolve;
use ck_topo::make::{Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::f64::consts::TAU;

const RING: f64 = 264.5;

fn pol(r: f64, a: f64) -> Vec2 {
    Vec2::new(RING + r * a.cos(), r * a.sin())
}

/// The ring section revolved a full turn about Y: an annular sector between tube radii `ro` and `ri` (`ri` = 0: a
/// disc sector) spanning `deg` degrees of the tube, centred on the direction `mid` (radians, 0 = away from the axis).
fn rim(ro: f64, ri: f64, deg: f64, mid: f64) -> ck_topo::body::Body {
    let h = 0.5 * deg.to_radians();
    let (a0, a1) = (mid - h, mid + h);
    let c = Vec2::new(RING, 0.0);
    let segs = if ri > 0.0 {
        vec![
            ProfileSeg::arc("o", c, pol(ro, a0), pol(ro, a1)),
            ProfileSeg::line("e1", pol(ro, a1), pol(ri, a1)),
            ProfileSeg::arc("i", c, pol(ri, a0), pol(ri, a1)).reversed(),
            ProfileSeg::line("e0", pol(ri, a0), pol(ro, a0)),
        ]
    } else {
        vec![ProfileSeg::arc("o", c, pol(ro, a0), pol(ro, a1)), ProfileSeg::line("e1", pol(ro, a1), c), ProfileSeg::line("e0", c, pol(ro, a0))]
    };
    let p = Profile::new(Frame::identity(), vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]);
    revolve("F1", &p, Vec3::ZERO, Vec3::Y, 0.0, TAU).unwrap()
}

#[test]
fn torus_band_over_half_the_tube_reads_back_whole() {
    for (ro, ri, deg, mid) in [(8.0, 6.0, 255.5, 0.0), (8.0, 6.0, 255.5, 2.0), (8.0, 0.0, 255.5, -1.0), (8.0, 6.0, 300.0, 3.1), (8.0, 6.0, 120.0, 0.5)] {
        let tag = format!("tube {ro}/{ri}, {deg} deg about {mid}");
        let mut b = rim(ro, ri, deg, mid);
        ck_topo::region::rebuild_lumps(&mut b);
        let v0 = ck_topo::mass::mass_props(&b).volume;
        // Pappus: the section's area times the path of its centroid
        let (h, rr) = (0.5 * deg.to_radians(), ro * ro - ri * ri);
        let area = h * rr;
        let cx = RING + (2.0 / 3.0) * (ro.powi(3) - ri.powi(3)) * h.sin() / (h * rr) * mid.cos();
        let exact = area * TAU * cx;
        assert!((v0 - exact).abs() <= 1e-9 * exact, "{tag}: body {v0} against {exact}");
        let r = read_step(&write_step(&b, "rim", &StepOpts::default())).unwrap();
        assert!(r.parts.iter().all(|p| p.refused.is_empty() && p.error.is_none()), "{tag}");
        assert_eq!(r.body.num_faces(), b.num_faces(), "{tag}");
        let v1 = ck_topo::mass::mass_props(&r.body).volume;
        assert!((v1 - v0).abs() <= 1e-9 * v0, "{tag}: volume {v0} -> {v1}");
        assert!(ck_check::validate(&r.body, 1e-6).is_empty(), "{tag}");
    }
}
