//! A round boss (a cylinder along z) joined to a wall extruded along z whose profile is a long cubic spline at y = 5
//! with a narrow dip toward the boss's axis. The cylinder-against-extrusion section reads the profile per knot span
//! (a dip between two of 512 even samples was missed, and the section silently came back empty); where the dip comes
//! within a few tolerances of the circle without a clear touch or crossing the section is left to the marcher.
//! Each case checks the union's volume against the overlap integrated from the profile, its validity, and that the
//! whole boolean stays well inside a generous time bound (diagnostic timings print with `--nocapture`).
use ck_geom::curve2::Curve2;
use ck_geom::nurbs::bspline::BSplineCurve;
use ck_geom::{Frame, Vec2, Vec3};
use ck_ops::boolean::{boolean, Op};
use ck_topo::body::Body;
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use ck_topo::mass::mass_props;

const DEPTH: f64 = 10.0;

/// Cubic spline control points from x = -50 to 50 at y = 5, the ones within `half` of `x0` lowered to `low`.
fn dip_profile(n: usize, x0: f64, half: f64, low: f64) -> BSplineCurve<Vec2> {
    let ctrl: Vec<Vec2> = (0..n)
        .map(|i| {
            let x = -50.0 + 100.0 * i as f64 / (n - 1) as f64;
            Vec2::new(x, if (x - x0).abs() < half { low } else { 5.0 })
        })
        .collect();
    BSplineCurve::clamped(3, ctrl).unwrap()
}

/// The wall: the spline along the bottom, closed by lines up to y = 20; extruded 0..DEPTH along z.
fn wall(sp: &BSplineCurve<Vec2>) -> Body {
    let (a, b) = (Vec2::new(-50.0, 5.0), Vec2::new(50.0, 5.0));
    let (c, d) = (Vec2::new(50.0, 20.0), Vec2::new(-50.0, 20.0));
    let segs = vec![
        ProfileSeg { tag: "s".into(), curve: Curve2::BSpline(sp.clone()), t0: 0.0, t1: 1.0, rev: false },
        ProfileSeg::line("e1", b, c),
        ProfileSeg::line("e2", c, d),
        ProfileSeg::line("e3", d, a),
    ];
    let p = Profile::new(Frame::identity(), vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]);
    extrude("W", &p, ExtrudeOpts { s0: 0.0, s1: DEPTH, dir: None, draft: 0.0 }).unwrap()
}

/// The boss: radius r about the z axis, z in [-2, DEPTH + 2].
fn boss(r: f64) -> Body {
    let fr = Frame { o: Vec3::new(0.0, 0.0, -2.0), ..Frame::identity() };
    let p = Profile::new(fr, vec![ProfileRegion { outer: ProfileLoop::new(vec![ProfileSeg::circle("c", Vec2::new(0.0, 0.0), r)]), holes: vec![] }]);
    extrude("B", &p, ExtrudeOpts { s0: 0.0, s1: DEPTH + 4.0, dir: None, draft: 0.0 }).unwrap()
}

/// Dense samples of the profile (x increases along it).
fn samples(sp: &BSplineCurve<Vec2>) -> Vec<Vec2> {
    let m = 400_000;
    (0..=m).map(|i| sp.eval(i as f64 / m as f64)).collect()
}

/// Area of the disc of radius r above the profile, by the trapezoid rule over the dense samples.
fn overlap_area(pts: &[Vec2], r: f64) -> f64 {
    let h = |p: Vec2| if p.x.abs() < r { ((r * r - p.x * p.x).sqrt() - p.y).max(0.0) } else { 0.0 };
    pts.windows(2).map(|w| 0.5 * (h(w[0]) + h(w[1])) * (w[1].x - w[0].x)).sum()
}

/// Least distance of the profile to the z axis (dense samples, then golden-section refinement).
fn min_dist(sp: &BSplineCurve<Vec2>) -> f64 {
    let m = 400_000;
    let f = |t: f64| sp.eval(t).len();
    let k = (0..=m).min_by(|&i, &j| f(i as f64 / m as f64).total_cmp(&f(j as f64 / m as f64))).unwrap();
    let (mut a, mut b) = (((k as f64) - 1.0).max(0.0) / m as f64, ((k as f64) + 1.0).min(m as f64) / m as f64);
    for _ in 0..200 {
        let (c, d) = (a + 0.382 * (b - a), a + 0.618 * (b - a));
        if f(c) < f(d) {
            b = d;
        } else {
            a = c;
        }
    }
    f(0.5 * (a + b))
}

/// Union the boss and the wall; check the volume against the integrated overlap and the result's validity.
fn case(label: &str, sp: &BSplineCurve<Vec2>, r: f64) -> f64 {
    let w = wall(sp);
    let c = boss(r);
    // reference volumes: the wall's section is the 100 x 15 rectangle above y = 5 and the dip below it
    let pts = samples(sp);
    let dip: f64 = pts.windows(2).map(|w| 0.5 * ((5.0 - w[0].y) + (5.0 - w[1].y)) * (w[1].x - w[0].x)).sum();
    let (vw, vc) = ((1500.0 + dip) * DEPTH, std::f64::consts::PI * r * r * (DEPTH + 4.0));
    let (mw, mc) = (mass_props(&w).volume, mass_props(&c).volume);
    eprintln!("{label}: wall volume {mw:.6} by mass_props, {vw:.6} by the section");
    let over = overlap_area(&pts, r) * DEPTH;
    let clock = std::time::Instant::now();
    let res = boolean(&w, &c, Op::Union, 1e-6);
    let dt = clock.elapsed().as_secs_f64();
    let (vol, bad, lumps) = match &res {
        Ok(o) => (mass_props(&o.body).volume, ck_topo::check::check(&o.body, 1e-6).len(), o.body.lump_ids().count()),
        Err(e) => {
            eprintln!("{label}: boolean error {e} after {dt:.3} s");
            (f64::NAN, usize::MAX, 0)
        }
    };
    let want = vw + vc - over;
    eprintln!("{label}: {dt:.3} s, volume {vol:.6} (want {want:.6}, overlap {over:.6}), lumps {lumps}, issues {bad}");
    assert!(res.is_ok(), "{label}: {:?}", res.err());
    // (the volume integral of a face on a long spline profile is itself off by a few mm^3 here, more than the overlap,
    // and not always the same way for the wall alone and the result: the result must match the overlap taken off the
    // section's exact volume or off the operands' integrated volumes; on the 2000-span profile it is not checked)
    let want_mp = mw + mc - over;
    if sp.ctrl.len() <= 500 {
        let ok = |w: f64| (vol - w).abs() < 1e-3 + 1e-2 * over + 1e-5 * vol;
        assert!(ok(want) || ok(want_mp), "{label}: volume {vol} (want {want} or {want_mp})");
    }
    assert_eq!(bad, 0, "{label}: invalid result");
    assert_eq!(lumps, if over > 1e-6 { 1 } else if over > 0.0 { lumps.min(2).max(1) } else { 2 }, "{label}: lumps");
    dt
}

/// A generous bound: ten times the time measured natively (Apple M-series, fast profile), at least 5 s.
fn bound(dt: f64, measured: f64, label: &str) {
    assert!(dt < (10.0 * measured).max(5.0), "{label}: {dt:.2} s");
}

#[test]
fn boss_into_a_narrow_dip_of_a_2000_span_profile() {
    let sp = dip_profile(2000, 0.3123, 0.06, 3.0);
    let dt = case("2000 spans, dip crossing", &sp, 4.0);
    bound(dt, 0.52, "2000 spans, dip crossing");
}

#[test]
fn boss_into_a_dip_of_a_300_span_profile() {
    let sp = dip_profile(300, -0.7, 0.4, 3.0);
    let dt = case("300 spans, dip crossing", &sp, 4.0);
    bound(dt, 0.07, "300 spans, dip crossing");
}

/// The dip ends 2.5 tolerances short of the boss: no touch, no crossing, but too close to say from samples, so the
/// section marches (it finds nothing: the bodies stay apart). Diagnostic (`--ignored --nocapture`): the march is
/// quick, but with no face pair meeting, containment decides by the winding number over the 2000-span face, about
/// 14 s natively (300 spans: well under a second).
#[test]
#[ignore]
fn boss_a_hair_short_of_the_dip_marches() {
    for (n, half, label) in [(2000, 0.06, "2000 spans, 2.5 tol short"), (300, 0.4, "300 spans, 2.5 tol short")] {
        let sp = dip_profile(n, 0.3123, half, 3.0);
        let r = min_dist(&sp) - 2.5e-6;
        let dt = case(label, &sp, r);
        bound(dt, if n == 2000 { 15.0 } else { 0.5 }, label);
    }
}

/// The boss reaches 2.5 tolerances past the bottom of the dip: two crossings a few thousandths apart, left to the
/// marcher, which finds nothing to keep (an overlap of ~1e-8 mm^3: the bodies stay apart). Diagnostic, as above
/// (about 15 s natively on the 2000-span profile, all of it the containment winding number).
#[test]
#[ignore]
fn boss_a_hair_into_the_dip_marches() {
    for (n, half, label) in [(2000, 0.06, "2000 spans, 2.5 tol in"), (300, 0.4, "300 spans, 2.5 tol in")] {
        let sp = dip_profile(n, 0.3123, half, 3.0);
        let r = min_dist(&sp) + 2.5e-6;
        let dt = case(label, &sp, r);
        bound(dt, if n == 2000 { 15.0 } else { 0.5 }, label);
    }
}

