//! Torus cut by planes through (or near) its centre, including the bitangent "Villarceau" plane
//! (tilt asin(r/R)): the section is two circles of radius R that cross at the two tangent points.
//! Every case prints a one-line report (`--nocapture`); the assertions are the correctness contract.
use ck_geom::{Frame, Vec2, Vec3};
use ck_ops::boolean::{boolean, Op};
use ck_topo::body::Body;
use ck_topo::check::check;
use ck_topo::make::revolve::revolve;
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::f64::consts::TAU;

const R: f64 = 10.0;
const RR: f64 = 3.0;

fn v(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}

/// Torus about the world z axis (profile plane = world XZ).
fn torus() -> Body {
    let fr = Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::new(0.0, 0.0, -1.0), z: Vec3::Y };
    let outer = ProfileLoop::new(vec![ProfileSeg::circle("c", v(R, 0.0), RR)]);
    let prof = Profile::new(fr, vec![ProfileRegion { outer, holes: vec![] }]);
    revolve("F1", &prof, Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0), 0.0, TAU).unwrap()
}

/// Half-space block {n.p >= d} as a big slab (n = (0, -sin t, cos t)).
fn slab(tilt: f64, d: f64) -> Body {
    let n = Vec3::new(0.0, -tilt.sin(), tilt.cos());
    let x = Vec3::X;
    let y = n.cross(x);
    let fr = Frame { o: n * d, x, y, z: n };
    let l = 100.0;
    let p = [v(-l, -l), v(l, -l), v(l, l), v(-l, l)];
    let lp = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(&format!("e{}", i + 1), p[i], p[(i + 1) % 4])).collect());
    let prof = Profile::new(fr, vec![ProfileRegion { outer: lp, holes: vec![] }]);
    extrude("F2", &prof, ExtrudeOpts { s0: 0.0, s1: 50.0, dir: None, draft: 0.0 }).unwrap()
}

/// Timing (native release): `CK_TIMING=1 cargo test --release -p ck-model --test torus_villarceau_timing -- --nocapture`
/// Cuts the torus by a slab through its centre, 20 repetitions per case, reports the median in ms.
#[test]
fn time_torus_cuts() {
    if std::env::var("CK_TIMING").is_err() {
        return;
    }
    let vill = (RR / R).asin();
    let t = torus();
    for (name, tilt) in [("villarceau", vill), ("tilt30deg", 30f64.to_radians())] {
        let s = slab(tilt, 0.0);
        let mut ms = vec![];
        for _ in 0..20 {
            let t0 = std::time::Instant::now();
            let r = boolean(&t, &s, Op::Cut, 1e-6).unwrap();
            ms.push(t0.elapsed().as_secs_f64() * 1e3);
            assert!(check(&r.body, 1e-6).is_empty());
        }
        ms.sort_by(|a, b| a.partial_cmp(b).unwrap());
        println!("TIMING {name}: median {:.2} ms (min {:.2}, max {:.2})", ms[10], ms[0], ms[19]);
    }
}
