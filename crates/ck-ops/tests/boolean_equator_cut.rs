//! A ball cut out of a rod, then the cavity opened by a wider cylinder cut whose cap lies on the ball's equator plane.
//! The ball's poles lie on that plane, so the cap meets the ball in a great circle through both poles and the half of the
//! cavity that stays is bounded by meridians. Its loop was written with meridian lines running v past the poles, which
//! bound no region in uv: the face integrals read the face as the other half turned inside out. Opened forwards, the cut
//! added the whole ball's volume (booleanVolumeMismatch); opened backwards, the half cavity that stays (the one holding
//! the ball's seam) came out 7 percent off with no error.
use ck_core::xform::Xform;
use ck_geom::{Frame, Vec2, Vec3};
use ck_ops::boolean::{boolean, Op};
use ck_topo::body::Body;
use ck_topo::check::check;
use ck_topo::mass::mass_props;
use ck_topo::make::revolve::revolve;
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::f64::consts::{PI, TAU};

/// A sketch plane through the origin with normal +X.
fn yz() -> Frame {
    Frame { o: Vec3::ZERO, x: Vec3::new(0.0, 0.0, -1.0), y: Vec3::Y, z: Vec3::X }
}

/// A circle of radius `r` about the X axis, extruded from x = s0 to x = s1, moved by `at`.
fn rod(feature: &str, r: f64, s0: f64, s1: f64, at: Vec3) -> Body {
    let lp = ProfileLoop::new(vec![ProfileSeg::circle("e1", Vec2::ZERO, r)]);
    let mut b = extrude(feature, &Profile::new(yz(), vec![ProfileRegion { outer: lp, holes: vec![] }]), ExtrudeOpts { s0, s1, dir: None, draft: 0.0 }).unwrap();
    b.transform(&Xform::translation(at));
    b
}

/// The sphere feature's ball: a half disc revolved about +Y through `c` (poles along Y, so a plane x = const through `c`
/// holds both poles; the seam is the meridian towards +X).
fn ball(feature: &str, c: Vec3, r: f64) -> Body {
    let frame = Frame { o: c, x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
    let half = ProfileLoop::new(vec![ProfileSeg::arc("e1", Vec2::ZERO, Vec2::new(0.0, -r), Vec2::new(0.0, r)), ProfileSeg::line("e2", Vec2::new(0.0, r), Vec2::new(0.0, -r))]);
    revolve(feature, &Profile::new(frame, vec![ProfileRegion { outer: half, holes: vec![] }]), c, Vec3::Y, 0.0, TAU).unwrap()
}

fn cap(r: f64, h: f64) -> f64 {
    PI * h * h * (3.0 * r - h) / 3.0
}

/// Rod r 12 (x -50 to -15) joined to a socket r 20 (x -15 to 15), a ball r 15.5 cut at x = 0 (it pokes 0.5 out of the
/// socket's front), then a cylinder r 18 cut from the ball's equator plane x = 0 forwards to x = 20 or backwards to
/// x = -20: the result, with the volume it must have.
fn socket(at: Vec3, forward: bool) -> (Body, f64) {
    let rack = boolean(&rod("F1", 12.0, -50.0, -15.0, at), &rod("F2", 20.0, -15.0, 15.0, at), Op::Union, 1e-6).unwrap();
    assert!(rack.mismatch.is_none());
    let cavity = boolean(&rack.body, &ball("F3", at, 15.5), Op::Cut, 1e-6).unwrap();
    assert!(cavity.mismatch.is_none(), "{:?}", cavity.mismatch);
    let tool = if forward { rod("F4", 18.0, 0.0, 20.0, at) } else { rod("F4", 18.0, -20.0, 0.0, at) };
    let r = boolean(&cavity.body, &tool, Op::Cut, 1e-6).expect("opening cut");
    assert!(r.mismatch.is_none(), "forward {forward}: {:?}", r.mismatch);
    let half_ball = 2.0 / 3.0 * PI * 15.5f64.powi(3);
    let want = if forward {
        // rod, the socket's back half whole, its front half a ring 18..20, less the back half of the ball
        PI * 144.0 * 35.0 + PI * 400.0 * 15.0 + PI * (400.0 - 324.0) * 15.0 - half_ball
    } else {
        // rod up to x = -20, the socket's back half a ring 18..20, its front half whole, less the front half of the ball
        // inside the socket
        PI * 144.0 * 30.0 + PI * (400.0 - 324.0) * 15.0 + PI * 400.0 * 15.0 - (half_ball - cap(15.5, 0.5))
    };
    (r.body, want)
}

#[test]
fn opening_on_the_equator_keeps_the_half_cavity() {
    // at the origin and far from it (the half that stays is told apart from the other only off the ball's centre)
    for forward in [true, false] {
        for at in [Vec3::ZERO, Vec3::new(400.0, 140.0, 195.0)] {
            let (b, want) = socket(at, forward);
            assert!(check(&b, 1e-6).is_empty(), "{:?}", check(&b, 1e-6));
            let got = mass_props(&b).volume;
            assert!((got - want).abs() < 1e-6 * want, "forward {forward} at {at:?}: volume {got}, want {want}");
            // the half ball that stays is the one on the far side of the cap, and it meshes as that half
            let f = b.face_ids().find(|&f| b.face_id_str(f) == "F3.S.e1").expect("the cavity face");
            let t = ck_tess::mesh::tessellate(&b);
            let m = t.faces[f.idx()].as_ref().expect("cavity face meshes");
            let side = if forward { -1.0 } else { 1.0 };
            let (mut area, mut wrong) = (0.0, f64::NEG_INFINITY);
            for tri in &m.tris {
                let [p, q, r] = tri.map(|i| m.pts[i as usize]);
                area += 0.5 * (q - p).cross(r - p).len();
                wrong = wrong.max(-side * (p.x - at.x)).max(-side * (q.x - at.x)).max(-side * (r.x - at.x));
            }
            let half = 2.0 * PI * 15.5 * 15.5 - if forward { 0.0 } else { 2.0 * PI * 15.5 * 0.5 };
            assert!((area - half).abs() < 1e-2 * half && wrong < 1e-6, "forward {forward} at {at:?}: cavity mesh area {area} (want {half}), reaches {wrong} across the cap");
        }
    }
}
