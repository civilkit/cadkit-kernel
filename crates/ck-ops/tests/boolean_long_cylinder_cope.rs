//! A round tube (outer 28.6, wall 1.2) ended square on the axis of a 35 tube that it meets at 57 degrees, coped by that
//! tube's outside grown by 0.01 (a cylinder of radius 17.51 whose axis crosses the tube's axis at its end). The marching
//! step of the tube-side x tool-side intersection follows the box of the faces, so it grows with the tool's length: at a
//! 14 to 18 mm step (tools some 600 to 1000 mm long) the trace hopped between the two loops where the tube enters and
//! leaves the cylinder (some 24 mm apart at the sides), never closed, and the cut took seconds to minutes or never
//! returned. Every tool length must cut in milliseconds and give the short tool's volume.
use ck_geom::{Frame, Vec2, Vec3};
use ck_ops::boolean::{boolean, Op};
use ck_topo::body::Body;
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::sync::mpsc;
use std::time::{Duration, Instant};

/// The tube: axis from the origin along `d` (in the xz plane), 585.235 long.
fn tube() -> Body {
    let d = Vec3::new(-0.2904816036236987, 0.0, 0.9568805766427722);
    let x = Vec3::new(0.0, -1.0, 0.0);
    let y = d.cross(x);
    let fr = Frame { o: Vec3::ZERO, x, y, z: d };
    let prof = Profile::new(
        fr,
        vec![ProfileRegion {
            outer: ProfileLoop::new(vec![ProfileSeg::circle("e1", Vec2::ZERO, 14.3)]),
            holes: vec![ProfileLoop::new(vec![ProfileSeg::circle("i1", Vec2::ZERO, 13.1).reversed()])],
        }],
    )
    .normalized();
    extrude("M1", &prof, ExtrudeOpts { s0: 0.0, s1: 585.2349955359813, dir: None, draft: 0.0 }).unwrap()
}

/// The cutting cylinder: radius 17.51, axis through the origin at 57.1 degrees to the tube's, from `s0` to `s1` along it.
fn tool(s0: f64, s1: f64) -> Body {
    let d = Vec3::new(0.6459422414661738, 0.0, 0.7633862853691146);
    let x = Vec3::new(0.0, 1.0, 0.0);
    let y = d.cross(x);
    let fr = Frame { o: Vec3::ZERO, x, y, z: d };
    let prof = Profile::new(fr, vec![ProfileRegion { outer: ProfileLoop::new(vec![ProfileSeg::circle("e1", Vec2::ZERO, 17.51)]), holes: vec![] }]).normalized();
    extrude("C1", &prof, ExtrudeOpts { s0, s1, dir: None, draft: 0.0 }).unwrap()
}

/// The cut on a thread of its own: (volume or error, seconds), or None when it has not returned within `limit`.
fn cut(s0: f64, s1: f64, limit: Duration) -> Option<(Result<f64, String>, f64)> {
    let (tx, rx) = mpsc::channel();
    std::thread::spawn(move || {
        let t = Instant::now();
        let r = boolean(&tube(), &tool(s0, s1), Op::Cut, 1e-6).map(|o| {
            let issues = ck_topo::check::check(&o.body, 1e-6);
            assert!(issues.is_empty(), "{issues:?}");
            ck_topo::mass::mass_props(&o.body).volume
        });
        let _ = tx.send((r.map_err(|e| format!("{e:?}")), t.elapsed().as_secs_f64()));
    });
    rx.recv_timeout(limit).ok()
}

#[test]
fn cope_by_a_very_long_cylinder_returns() {
    let limit = Duration::from_secs(20);
    let short = cut(-120.0, 120.0, limit).expect("the short tool returns");
    eprintln!("short tool: {:?}", short);
    let v = short.0.expect("the short tool cuts");
    // spans of 1000, 2700 and 6800 mm, centred and run on far to one side
    for (s0, s1) in [(-300.0, 300.0), (-500.0, 500.0), (-1350.0, 1350.0), (-5437.76, -5437.76 + 6800.0), (-1362.24, 5437.76)] {
        let r = cut(s0, s1, limit).unwrap_or_else(|| panic!("tool {s0}..{s1}: no result within {limit:?}"));
        eprintln!("tool {s0}..{s1}: {:?}", r);
        let w = r.0.unwrap_or_else(|e| panic!("tool {s0}..{s1}: {e}"));
        assert!((w - v).abs() < 1e-6 * v, "tool {s0}..{s1}: volume {w} vs {v}");
    }
}


