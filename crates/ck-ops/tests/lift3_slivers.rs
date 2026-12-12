//! benchmark corpus tangent gap cases, at the boolean (lift round 3): thin walls, caps, lenses and wedges of 1e-6 to 1e-4 against
//! their closed forms. Run with `CK_BOOL_DBG=1` to print the stages.
use ck_geom::{Frame, Vec2, Vec3};
use ck_ops::boolean::{boolean, Op};
use ck_topo::body::Body;
use ck_topo::make::revolve::revolve;
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use ck_topo::mass::mass_props;
use std::f64::consts::{PI, TAU};

fn v(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}
fn frame() -> Frame {
    Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, z: Vec3::Z }
}
fn cyl(r: f64, z0: f64, z1: f64) -> Body {
    let outer = ProfileLoop::new(vec![ProfileSeg::circle("e1", v(0.0, 0.0), r)]);
    extrude("E", &Profile::new(frame(), vec![ProfileRegion { outer, holes: vec![] }]), ExtrudeOpts { s0: z0, s1: z1, dir: None, draft: 0.0 }).unwrap()
}
fn prism(fr: Frame, half: f64, s0: f64, s1: f64) -> Body {
    let p = [v(-half, -half), v(half, -half), v(half, half), v(-half, half)];
    let lp = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(&format!("e{}", i + 1), p[i], p[(i + 1) % 4])).collect());
    extrude("E", &Profile::new(fr, vec![ProfileRegion { outer: lp, holes: vec![] }]), ExtrudeOpts { s0, s1, dir: None, draft: 0.0 }).unwrap()
}
/// A whole ball of radius `r` centred at (cx, 0, 0).
fn ball(cx: f64, r: f64) -> Body {
    let top = Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::new(0.0, 0.0, -1.0), z: Vec3::Y };
    let outer = ProfileLoop::new(vec![ProfileSeg::arc("e1", v(cx, 0.0), v(cx, -r), v(cx, r)), ProfileSeg::line("e2", v(cx, r), v(cx, -r))]);
    revolve("F", &Profile::new(top, vec![ProfileRegion { outer, holes: vec![] }]), Vec3::new(cx, 0.0, 0.0), Vec3::new(0.0, 0.0, -1.0), 0.0, TAU).unwrap()
}
fn probe(name: &str, a: &Body, b: &Body, op: Op) {
    match boolean(a, b, op, 1e-6) {
        Ok(r) => {
            let mp = mass_props(&r.body);
            eprintln!("PROBE {name}: faces {} volume {:.15e} area {:.15e} mismatch {:?} no_effect {}", r.body.num_faces(), mp.volume, mp.area, r.mismatch, r.no_effect);
        }
        Err(e) => eprintln!("PROBE {name}: refused {e}"),
    }
}

#[test]
fn probe_all() {
    probe("bored 1e-4 (want 3.14156e-2)", &cyl(5.0, 0.0, 10.0), &cyl(4.9999, 0.0, 10.0), Op::Cut);
    probe("bored 3e-5", &cyl(5.0, 0.0, 10.0), &cyl(4.99997, 0.0, 10.0), Op::Cut);
    probe("lens 1e-6 (want 7.853981372e-12)", &ball(0.0, 5.0), &ball(9.999999, 5.0), Op::Intersect);
    // wedge: the cube [-5,5]^2 x [-10,0] cut by the prism below the plane z = 1e-6 y
    let n = Vec3::new(0.0, -1e-6, 1.0).try_normalize().unwrap();
    let y = Vec3::new(0.0, 1.0, 1e-6).try_normalize().unwrap();
    let fr = Frame { o: Vec3::ZERO, x: Vec3::X, y, z: n };
    let cube = prism(Frame { o: Vec3::new(0.0, 0.0, -10.0), x: Vec3::X, y: Vec3::Y, z: Vec3::Z }, 5.0, 0.0, 10.0);
    probe("wedge common half space (want 1.25e-4)", &cube, &prism(fr, 10.0, 0.0, 20.0), Op::Intersect);
    probe("wedge cut (want 1.25e-4)", &cube, &prism(fr, 10.0, -20.0, 0.0), Op::Cut);
    let _ = (PI,);
}

/// tangent/cylinder-bored-to-a-ten-thousandth-wall and ...-thirty-thousandth-wall: V = pi h (R^2 - r^2), A = 2 pi (R^2 - r^2) + 2 pi h (R + r).
/// Never the empty body, which is what a welding distance as wide as the wall gave: the wall, or a refusal.
#[test]
fn cylinder_bored_to_a_thin_wall() {
    for r in [4.9999, 4.99997] {
        let (big, h) = (5.0f64, 10.0f64);
        match boolean(&cyl(big, 0.0, h), &cyl(r, 0.0, h), Op::Cut, 1e-6) {
            Ok(o) => {
                assert!(o.mismatch.is_some() || o.body.num_faces() > 0, "r {r}: empty result with no mismatch");
                if o.mismatch.is_none() {
                    let mp = mass_props(&o.body);
                    let (v, a) = (PI * h * (big * big - r * r), 2.0 * PI * (big * big - r * r) + 2.0 * PI * h * (big + r));
                    assert!((mp.volume - v).abs() <= 1e-6 * v, "r {r}: volume {} against {v}", mp.volume);
                    assert!((mp.area - a).abs() <= 1e-6 * a, "r {r}: area {} against {a}", mp.area);
                }
            }
            Err(e) => eprintln!("r {r}: refused {e}"),
        }
    }
}
