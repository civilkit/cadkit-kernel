//! Shell cases from the benchmark corpus corpus whose closed forms pin the walls at a step (a concave edge where a wall that
//! rises past the opened face meets it). The cavity's overshoot beyond the opened plane must not cut into that wall.
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_ops::shell::shell;
use ck_topo::body::{Body, FaceId};
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use ck_topo::mass::mass_props;

fn v(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}

/// The L outline (0,0) (20,0) (20,20) (15,20) (15,5) (0,5) extruded 20 along z, scaled by `k`.
fn l_block(k: f64) -> Body {
    let pts = [v(0.0, 0.0), v(20.0, 0.0), v(20.0, 20.0), v(15.0, 20.0), v(15.0, 5.0), v(0.0, 5.0)].map(|p| p * k);
    let n = pts.len();
    let outer = ProfileLoop::new((0..n).map(|i| ProfileSeg::line(&format!("e{}", i + 1), pts[i], pts[(i + 1) % n])).collect());
    let frame = Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
    extrude("E1", &Profile::new(frame, vec![ProfileRegion { outer, holes: vec![] }]), ExtrudeOpts { s0: 0.0, s1: 20.0 * k, dir: None, draft: 0.0 }).unwrap()
}

/// The planar face with outward normal `n` through the point `p`.
fn face_at(b: &Body, n: Vec3, p: Vec3) -> FaceId {
    b.face_ids()
        .find(|&f| match &b.face(f).surface {
            Surface::Plane { frame } => {
                let o = if b.face(f).sense { frame.z } else { -frame.z };
                o.dot(n) > 1.0 - 1e-9 && (p - frame.o).dot(o).abs() < 1e-9
            }
            _ => false,
        })
        .expect("face")
}

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs()
}

/// Inward, wall 1, open at the step face y = 5: the cavity is the outline (1,1) (19,1) (19,19) (16,19) (16,5) (1,5) from z = 1
/// to 19, area 114: volume 3500 - 18 * 114 = 1448 and the area 1650 + 48 + 1272 = 2970 (benchmark corpus shell/l-block-open-at-its-step-sharp).
#[test]
fn l_block_open_at_its_step_inward() {
    for k in [1e-3, 1.0, 1e3] {
        let b = l_block(k);
        let open = face_at(&b, Vec3::Y, Vec3::new(0.0, 5.0 * k, 0.0));
        let r = shell(&b, &[open], 1.0 * k, false, 1e-6 * k).unwrap_or_else(|e| panic!("k={k}: {e:?}"));
        let m = mass_props(&r);
        assert!(close(m.volume, 1448.0 * k * k * k, 1e-9), "k={k}: volume {} against {}", m.volume, 1448.0 * k * k * k);
        assert!(close(m.area, 2970.0 * k * k, 1e-9), "k={k}: area {} against {}", m.area, 2970.0 * k * k);
        assert!(ck_check::validate(&r, 1e-6 * k).is_empty(), "k={k}");
    }
}

/// Outward, wall 1: the base is the outline (-1,-1) (21,-1) (21,21) (14,21) (14,5) (-1,5) over z -1..21 (area 244), less the body:
/// 244 * 22 - 3500 = 1868; the area is 3814 (benchmark corpus shell/l-block-open-at-its-step-outward-sharp).
#[test]
fn l_block_open_at_its_step_outward() {
    let b = l_block(1.0);
    let open = face_at(&b, Vec3::Y, Vec3::new(0.0, 5.0, 0.0));
    let r = shell(&b, &[open], 1.0, true, 1e-6).unwrap_or_else(|e| panic!("{e:?}"));
    let m = mass_props(&r);
    assert!(close(m.volume, 1868.0, 1e-9), "volume {}", m.volume);
    assert!(close(m.area, 3814.0, 1e-9), "area {}", m.area);
}
