//! Mass properties of spherical caps against their closed forms, the caps built two ways: revolved (the rim a latitude
//! circle of the sphere, exact pcurve) and cut from a ball by a boolean (the rim a circle that is not a latitude of the
//! sphere's own frame, its pcurve a fitted B-spline). The fitted pcurve's error was a fixed share of the cap's area: a cap
//! of height 1e-4 of the radius came out 1.8e-6 short of its volume (6.6e-7 of its area), 1e-2 still 2.3e-7. The boundary
//! of such a face is now integrated at the closed-form parameters of the exact 3D rim circle.
//!
//! Closed forms (independent of the kernel): a cap of height h on a sphere of radius R has volume pi h^2 (3R - h) / 3, curved
//! area 2 pi R h, flat disc pi a^2 with a^2 = h (2R - h), centroid 3 (2R - h)^2 / (4 (3R - h)) from the sphere's centre and
//! moment of inertia pi h^3 (20 R^2 - 15 R h + 3 h^2) / 30 about its axis (h = R: the hemisphere, 4 pi R^5 / 15).
use ck_core::xform::Xform;
use ck_geom::{Frame, Vec2, Vec3};
use ck_ops::boolean::{boolean, Op};
use ck_topo::body::Body;
use ck_topo::make::revolve::revolve;
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use ck_topo::mass::{mass_props, MassProps};
use std::f64::consts::{PI, TAU};

const R: f64 = 10.0;
const RATIOS: [f64; 5] = [1e-4, 1e-3, 1e-2, 0.5, 1.0];
const TOL: f64 = 1e-9;

fn v(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}

/// The profile revolved a full turn about +Y.
fn rev(outer: ProfileLoop) -> Body {
    revolve("F1", &Profile::new(Frame::identity(), vec![ProfileRegion { outer, holes: vec![] }]), Vec3::ZERO, Vec3::Y, 0.0, TAU).unwrap()
}

/// Revolved cap of height h on the sphere of radius R about the origin, its pole at +Y.
fn cap_revolved(h: f64) -> Body {
    let a = (h * (2.0 * R - h)).sqrt();
    rev(ProfileLoop::new(vec![
        ProfileSeg::line("e1", v(0.0, R - h), v(a, R - h)),
        ProfileSeg::arc("e2", Vec2::ZERO, v(a, R - h), v(0.0, R)),
        ProfileSeg::line("e3", v(0.0, R), v(0.0, R - h)),
    ]))
}

/// Revolved ball less its polar cap of height h at +Y.
fn ball_less_cap_revolved(h: f64) -> Body {
    let a = (h * (2.0 * R - h)).sqrt();
    rev(ProfileLoop::new(vec![
        ProfileSeg::arc("e1", Vec2::ZERO, v(0.0, -R), v(a, R - h)),
        ProfileSeg::line("e2", v(a, R - h), v(0.0, R - h)),
        ProfileSeg::line("e3", v(0.0, R - h), v(0.0, -R)),
    ]))
}

fn ball() -> Body {
    rev(ProfileLoop::new(vec![ProfileSeg::arc("e1", Vec2::ZERO, v(0.0, -R), v(0.0, R)), ProfileSeg::line("e2", v(0.0, R), v(0.0, -R))]))
}

/// Block x, y in [-3R, 3R], z in [z0, z1], turned by `turn` about an axis through the origin.
fn block(z0: f64, z1: f64, turn: Option<(Vec3, f64)>) -> Body {
    let s = 3.0 * R;
    let p = [v(-s, -s), v(s, -s), v(s, s), v(-s, s)];
    let lp = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(&format!("b{i}"), p[i], p[(i + 1) % 4])).collect());
    let mut b = extrude("F2", &Profile::new(Frame::identity(), vec![ProfileRegion { outer: lp, holes: vec![] }]), ExtrudeOpts { s0: z0, s1: z1, dir: None, draft: 0.0 }).unwrap();
    if let Some((axis, ang)) = turn {
        b.transform(&Xform::rotation(Vec3::ZERO, axis.normalize(), ang));
    }
    b
}

fn tilt() -> Option<(Vec3, f64)> {
    Some((Vec3::new(0.3, 0.8, 0.2), 0.7))
}

struct Cap {
    vol: f64,
    curved: f64,
    disc: f64,
    zc: f64,
    iz: f64,
}

fn cap(h: f64) -> Cap {
    Cap {
        vol: PI * h * h * (3.0 * R - h) / 3.0,
        curved: 2.0 * PI * R * h,
        disc: PI * h * (2.0 * R - h),
        zc: 3.0 * (2.0 * R - h).powi(2) / (4.0 * (3.0 * R - h)),
        iz: PI * h.powi(3) * (20.0 * R * R - 15.0 * R * h + 3.0 * h * h) / 30.0,
    }
}

fn rel(got: f64, want: f64) -> f64 {
    ((got - want) / want).abs()
}

/// Volume, area, the centroid along `axis` and the moment of inertia about `axis` (through the centroid) of a cap.
fn check_cap(name: &str, m: &MassProps, c: &Cap, axis: Vec3) {
    assert!(rel(m.volume, c.vol) < TOL, "{name}: volume {} want {} rel {:.3e}", m.volume, c.vol, rel(m.volume, c.vol));
    let area = c.curved + c.disc;
    assert!(rel(m.area, area) < TOL, "{name}: area {} want {area} rel {:.3e}", m.area, rel(m.area, area));
    let zc = m.com.dot(axis);
    assert!(rel(zc, c.zc) < TOL, "{name}: centroid {zc} want {} rel {:.3e}", c.zc, rel(zc, c.zc));
    let i = (0..3).map(|r| (0..3).map(|s| [axis.x, axis.y, axis.z][r] * m.inertia[r][s] * [axis.x, axis.y, axis.z][s]).sum::<f64>()).sum::<f64>();
    assert!(rel(i, c.iz) < 1e-8, "{name}: axial inertia {i} want {} rel {:.3e}", c.iz, rel(i, c.iz));
}

/// Revolved caps (exact latitude rim): the reference the boolean caps must meet.
#[test]
fn revolved_caps_match_closed_forms() {
    for k in RATIOS {
        check_cap(&format!("revolved cap h/R={k}"), &mass_props(&cap_revolved(k * R)), &cap(k * R), Vec3::Y);
    }
}

/// A ball less a block below the plane z = R - h (and the same block turned about the centre: the cap's axis turns
/// with it): the cap's rim is not a latitude of the ball's sphere, its pcurve a fitted B-spline. Intersecting with the
/// block above the plane gives the same cap. The hemisphere is h/R = 1.
#[test]
fn boolean_caps_match_closed_forms() {
    let b = ball();
    for k in RATIOS {
        let (h, c) = (k * R, cap(k * R));
        let out = boolean(&b, &block(-3.0 * R, R - h, None), Op::Cut, 1e-6).expect("cut");
        check_cap(&format!("cut cap h/R={k}"), &mass_props(&out.body), &c, Vec3::Z);
        let out = boolean(&b, &block(R - h, 3.0 * R, None), Op::Intersect, 1e-6).expect("intersect");
        check_cap(&format!("intersect cap h/R={k}"), &mass_props(&out.body), &c, Vec3::Z);
        let (ax, ang) = tilt().unwrap();
        let axis = Xform::rotation(Vec3::ZERO, ax.normalize(), ang).apply_vec(Vec3::Z);
        let out = boolean(&b, &block(-3.0 * R, R - h, tilt()), Op::Cut, 1e-6).expect("tilted cut");
        check_cap(&format!("tilted cap h/R={k}"), &mass_props(&out.body), &c, axis);
    }
}

/// A ball with a polar cap cut off: revolved, and by a boolean (the big face holds the small rim).
#[test]
fn ball_less_polar_cap_matches_closed_forms() {
    let (ball_v, ball_a) = (4.0 / 3.0 * PI * R.powi(3), 4.0 * PI * R * R);
    let b = ball();
    for k in RATIOS {
        let (h, c) = (k * R, cap(k * R));
        let (vol, area) = (ball_v - c.vol, ball_a - c.curved + c.disc);
        let m = mass_props(&ball_less_cap_revolved(h));
        assert!(rel(m.volume, vol) < TOL && rel(m.area, area) < TOL, "revolved h/R={k}: {} {} want {vol} {area}", m.volume, m.area);
        let out = boolean(&b, &block(R - h, 3.0 * R, None), Op::Cut, 1e-6).expect("cut the cap off");
        let m = mass_props(&out.body);
        assert!(rel(m.volume, vol) < TOL, "boolean h/R={k}: volume {} want {vol} rel {:.3e}", m.volume, rel(m.volume, vol));
        assert!(rel(m.area, area) < TOL, "boolean h/R={k}: area {} want {area} rel {:.3e}", m.area, rel(m.area, area));
        // the centroid of what is left sits below the centre by the cap's moment
        let zc = -c.vol * c.zc / vol;
        assert!((m.com.z - zc).abs() < TOL * R, "boolean h/R={k}: centroid {} want {zc}", m.com.z);
    }
}
