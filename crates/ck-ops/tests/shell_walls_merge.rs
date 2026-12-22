//! Shell of a box with a through hole near a side wall, opened at the top: the tube the wall leaves around the hole
//! (radius r + t) runs into the side wall's offset, or misses it by a hair. The cavity is the inner box less that tube;
//! where the tube crosses the side wall's offset the two walls merge. Volumes are closed form.
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_ops::boolean::{boolean, Op};
use ck_ops::shell::shell;
use ck_topo::body::{Body, FaceId};
use ck_topo::mass::mass_props;
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::f64::consts::PI;

fn at(o: Vec3) -> Frame {
    Frame { o, x: Vec3::X, y: Vec3::Y, z: Vec3::Z }
}
fn v(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}
fn rect(w: f64, d: f64) -> ProfileLoop {
    let p = [v(0.0, 0.0), v(w, 0.0), v(w, d), v(0.0, d)];
    ProfileLoop::new((0..4).map(|i| ProfileSeg::line(&format!("r{}", i + 1), p[i], p[(i + 1) % 4])).collect())
}
/// Box a x b x c at `o`, through hole of radius r (axis z) at (o.x + hx, o.y + b/2), cut as the cut feature does.
fn holed_box(o: Vec3, a: f64, b: f64, c: f64, r: f64, hx: f64) -> Body {
    let reg = |l: ProfileLoop| vec![ProfileRegion { outer: l, holes: vec![] }];
    let bx = extrude("A", &Profile::new(at(o), reg(rect(a, b))), ExtrudeOpts { s0: 0.0, s1: c, dir: None, draft: 0.0 }).unwrap();
    let cyl = extrude("H", &Profile::new(at(o + Vec3::new(hx, 0.5 * b, 0.0)), reg(ProfileLoop::new(vec![ProfileSeg::circle("c", v(0.0, 0.0), r)]))), ExtrudeOpts { s0: 0.0, s1: c, dir: None, draft: 0.0 }).unwrap();
    boolean(&bx, &cyl, Op::Cut, 1e-6).unwrap().body
}
fn top(b: &Body) -> FaceId {
    b.face_ids()
        .filter(|&f| matches!(&b.face(f).surface, Surface::Plane { frame } if (if b.face(f).sense { frame.z } else { -frame.z }).dot(Vec3::Z) > 1.0 - 1e-9))
        .max_by(|&f, &g| {
            let z = |f: FaceId| match &b.face(f).surface {
                Surface::Plane { frame } => frame.o.z,
                _ => 0.0,
            };
            z(f).total_cmp(&z(g))
        })
        .unwrap()
}
/// Closed form: box less hole less (inner box less the tube r + t), the tube crossing the plane x = t by `-g`.
fn want(a: f64, b: f64, c: f64, r: f64, t: f64, g: f64) -> f64 {
    let rr = r + t;
    let d = -g;
    let seg = if d > 0.0 { rr * rr * ((rr - d) / rr).acos() - (rr - d) * (2.0 * rr * d - d * d).sqrt() } else { 0.0 };
    a * b * c - PI * r * r * c - (c - t) * ((a - 2.0 * t) * (b - 2.0 * t) - (PI * rr * rr - seg))
}

fn case(o: Vec3, s: f64, g: f64) -> Result<(f64, f64), String> {
    let (a, b, c, r, t) = (60.0 * s, 40.0 * s, 25.0 * s, 5.0 * s, 3.0 * s);
    let body = holed_box(o, a, b, c, r, r + 2.0 * t + g);
    let open = top(&body);
    let out = shell(&body, &[open], t, false, 1e-6).map_err(|e| format!("{} {:?}", e.code, e.detail))?;
    let issues = ck_check::validate(&out, 1e-6);
    if !issues.is_empty() {
        return Err(format!("invalid: {} {}", issues[0].code, issues[0].detail));
    }
    Ok((mass_props(&out).volume, want(a, b, c, r, t, g)))
}

/// The corpus cases that must build: overlaps of 1 down to 2e-5 and gaps of 2e-5 and 1e-4, at the origin and far away, at
/// unit and 1/100 scale (gaps in absolute units, as the corpus gives them).
#[test]
fn hole_tube_meeting_a_side_wall_builds_exactly() {
    let far = Vec3::new(100000.0, -200000.0, 50000.0);
    let mut fails = vec![];
    for (o, s, g) in [
        (Vec3::ZERO, 1.0, -1.0),
        (Vec3::ZERO, 1.0, -0.01),
        (far, 1.0, -0.0001),
        (Vec3::ZERO, 1.0, -0.00002),
        (Vec3::ZERO, 1.0, 0.00002),
        (far, 1.0, 0.0001),
        (Vec3::ZERO, 0.01, -0.0001),
        (Vec3::ZERO, 0.01, -0.00002),
        (Vec3::ZERO, 0.01, 0.00002),
        (far, 0.01, -0.01 * 0.01),
        (Vec3::ZERO, 0.01, 0.0001),
        (Vec3::ZERO, 1.0, 0.5),
    ] {
        match case(o, s, g) {
            Ok((got, want)) => {
                eprintln!("DIAG s={s} g={g} far={}: {got:.12} vs {want:.12}", o != Vec3::ZERO);
                if !((got - want).abs() <= 1e-8 * want) {
                    fails.push(format!("s={s} g={g}: volume {got} vs {want}"));
                }
            }
            Err(e) => {
                eprintln!("DIAG s={s} g={g} far={}: {e}", o != Vec3::ZERO);
                fails.push(format!("s={s} g={g}: {e}"));
            }
        }
    }
    assert!(fails.is_empty(), "{fails:#?}");
}

/// A tube exactly tangent to the side wall's offset pinches the cavity to a line: still refused.
#[test]
fn hole_tube_tangent_to_a_side_wall_is_refused() {
    for s in [1.0, 0.01] {
        let r = case(Vec3::ZERO, s, 0.0);
        eprintln!("DIAG tangent s={s}: {r:?}");
        let e = r.err().unwrap_or_else(|| panic!("s={s}: tangent tube must be refused"));
        assert!(e.starts_with("shellTooThick"), "{e}");
    }
}

/// As [`holed_box`] with the hole's axis leaning `tilt` (radians) in the y-z plane, its axis through (hx, b/2) at mid height.
fn holed_box_leaning(a: f64, b: f64, c: f64, r: f64, hx: f64, tilt: f64) -> Body {
    let reg = |l: ProfileLoop| vec![ProfileRegion { outer: l, holes: vec![] }];
    let bx = extrude("A", &Profile::new(at(Vec3::ZERO), reg(rect(a, b))), ExtrudeOpts { s0: 0.0, s1: c, dir: None, draft: 0.0 }).unwrap();
    let z = Vec3::new(0.0, tilt.sin(), tilt.cos());
    let fr = Frame { o: Vec3::new(hx, 0.5 * b, 0.5 * c), x: Vec3::X, y: z.cross(Vec3::X), z };
    let cyl = extrude("H", &Profile::new(fr, reg(ProfileLoop::new(vec![ProfileSeg::circle("c", v(0.0, 0.0), r)]))), ExtrudeOpts { s0: -c, s1: c, dir: None, draft: 0.0 }).unwrap();
    boolean(&bx, &cyl, Op::Cut, 1e-6).unwrap().body
}

/// The check of the merged wall does bounded work at any scale and pose, counted (deterministic: curve and surface
/// evaluations and the points it classifies, not seconds). The ray classifier does the same work at any scale; a point where it
/// disagrees with the closed form gets a second opinion from the nearest-feature classifier, whose winding-number fallback
/// costs much more at small scale (gap -1e-3 at a scale of 0.001 spends millions of evaluations on its few second opinions).
/// Those are capped at HOLE_CHECK_SECOND_OPINION_EVALS (past it the check fails), so a shell here makes at most four times
/// its work at scale 1 plus twice that cap (the cap and the one opinion that crosses it); at scale 1 at most 1.5 million.
/// Points: on this box (one wall beside the tube) the grid's 14^3 points and three 8 x 8 patches across the merged strip; a
/// body with more walls or cavity corners near the tube adds 3 x 64 points for each (a hexagonal ring classifies about 15000).
/// The first take of this branch classified the grid with the nearest-feature classifier alone: about 10 million evaluations
/// at scale 1 (2.5 s), 75 to 97 s a shell at 0.001, 50 s leaning.
#[test]
fn the_merged_wall_check_costs_the_same_at_any_scale() {
    let effort = |body: Body, t: f64| -> (u64, u64, Result<f64, String>) {
        let open = top(&body);
        let (e0, c0, s0) = (ck_core::budget::evals(), ck_ops::shell::hole_check_classifications(), ck_ops::shell::hole_check_second_opinions());
        let r = shell(&body, &[open], t, false, 1e-6).map(|b| mass_props(&b).volume).map_err(|e| format!("{} {:?}", e.code, e.detail));
        eprintln!("DIAG second opinions {}", ck_ops::shell::hole_check_second_opinions() - s0);
        (ck_core::budget::evals() - e0, ck_ops::shell::hole_check_classifications() - c0, r)
    };
    // (the grid, 14^3, and three 8 x 8 patches across the strip where the tube meets the side wall's offset)
    const MAX_POINTS: u64 = 14 * 14 * 14 + 3 * 64;
    let cap = 2 * ck_ops::shell::HOLE_CHECK_SECOND_OPINION_EVALS;
    let far = Vec3::new(100000.0, -200000.0, 50000.0);
    let unit = |o: Vec3, s: f64, g: f64| {
        let (a, b, c, r, t) = (60.0 * s, 40.0 * s, 25.0 * s, 5.0 * s, 3.0 * s);
        (holed_box(o, a, b, c, r, r + 2.0 * t + g), t, want(a, b, c, r, t, g))
    };
    let (body, t, w1) = unit(Vec3::ZERO, 1.0, -1e-4);
    let (e1, c1, v1) = effort(body, t);
    eprintln!("DIAG scale 1: evals {e1}, classified {c1}, {v1:?} want {w1}");
    assert!(v1.as_ref().is_ok_and(|v| (v - w1).abs() <= 1e-8 * w1), "scale 1: {v1:?} want {w1}");
    assert!(c1 > 0 && c1 <= MAX_POINTS, "scale 1: {c1} points classified");
    assert!(e1 <= 1_500_000, "scale 1: {e1} evaluations");
    let mut bad = vec![];
    for (name, o, s, g) in [
        ("scale 0.001", Vec3::ZERO, 0.001, -1e-4),
        ("scale 0.001, 1e-3 into the wall", Vec3::ZERO, 0.001, -1e-3),
        ("scale 0.001 far away", far, 0.001, -1e-4),
        ("scale 0.01 far away", far, 0.01, -1e-4),
        ("scale 0.01", Vec3::ZERO, 0.01, -1e-4),
    ] {
        let (body, t, w) = unit(o, s, g);
        let (e, c, v) = effort(body, t);
        eprintln!("DIAG {name}: evals {e} ({:.2} x scale 1), classified {c}, {v:?} want {w}", e as f64 / e1 as f64);
        if !v.as_ref().is_ok_and(|v| (v - w).abs() <= 1e-8 * w) || c == 0 || c > MAX_POINTS || e > 4 * e1 + cap {
            bad.push(format!("{name}: evals {e} vs {e1} at scale 1, classified {c}, {v:?} want {w}"));
        }
    }
    // the hole leaning 10 degrees, its tube 1e-4 into the side wall's offset
    let tilt = 10.0f64.to_radians();
    let (e, c, v) = effort(holed_box_leaning(60.0, 40.0, 25.0, 5.0, 11.0 - 1e-4, tilt), 3.0);
    eprintln!("DIAG leaning 10 degrees: evals {e} ({:.2} x scale 1), classified {c}, {v:?}", e as f64 / e1 as f64);
    if v.is_err() || c == 0 || c > MAX_POINTS || e > 8 * e1 + cap {
        bad.push(format!("leaning: evals {e} vs {e1} at scale 1, classified {c}, {v:?}"));
    }
    assert!(bad.is_empty(), "{bad:#?}");
}
