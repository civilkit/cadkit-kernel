//! Interval bounds that are an exact zero stay zero (`certified::Iv`): before, every operation widened its result by
//! one ulp, an exact zero too, which turned it into a subnormal; on a planar profile (a twisted extrude's section) one
//! coordinate of every control point difference is such a zero, and the subnormals then ran through every later
//! operation on that coordinate, at many times the cost of normal arithmetic on some CPUs. Differential check of the
//! two rules on synthetic multi-span surfaces: every interval evaluation is the same bits or tighter (the only
//! differences are subnormal bounds that became zero), and every certificate (points, spans, whole marched curves,
//! near-tangent pairs and boxes over the domain edges included) is the same.
use ck_geom::convert::surface_to_nurbs;
use ck_geom::curve::Curve;
use ck_geom::nurbs::bspline::BSplineCurve;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::surface::Surface;
use ck_geom::{frame_from, Vec3};
use ck_ops::intersect::certified::{certify_point, certify_span, check_curves, ideriv, set_widen_exact_zero, Iv};
use ck_ops::intersect::ss::{intersect, Bounds, MPt, SsCurve, SsResult};

/// Runs `f` with the old rule (`true`: exact zeros widened) or the new one, on this thread.
fn with_rule<T>(widen: bool, f: impl FnOnce() -> T) -> T {
    set_widen_exact_zero(widen);
    let r = f();
    set_widen_exact_zero(false);
    r
}

struct Lcg(u64);
impl Lcg {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
}

/// A gear-like planar section in z = 0: an open cubic B-spline of `n` control points (`n - 3` spans) on a wavy arc.
fn section(n: usize) -> Curve {
    let mut knots = vec![0.0; 4];
    for i in 1..n - 3 {
        knots.push(i as f64);
    }
    knots.extend([(n - 3) as f64; 4]);
    let ctrl: Vec<Vec3> = (0..n)
        .map(|i| {
            let a = 1.2 * i as f64 / (n - 1) as f64;
            let r = 20.0 + 1.5 * (17.0 * a).sin();
            Vec3::new(r * a.cos(), r * a.sin(), 0.0)
        })
        .collect();
    Curve::BSpline(BSplineCurve::new(3, knots, ctrl).unwrap())
}

/// One half of a herringbone: the section screwed about z by up to `theta` while rising `rise` per radian
/// (u in [-theta, theta], v along the section).
fn screw(prof: &Curve, theta: f64, rise: f64) -> Surface {
    Surface::Screw { profile: Box::new(prof.clone()), axis_o: Vec3::ZERO, axis: Vec3::new(0.0, 0.0, 1.0), rise, urange: (-theta, theta), vrange: prof.range() }
}

/// A bicubic patch over [-4, 4]^2 on an `n` x `n` net with heights `h(x, y)`.
fn patch(n: usize, h: impl Fn(f64, f64) -> f64) -> Surface {
    let knots = |n: usize| {
        let mut k = vec![0.0; 4];
        for i in 1..n - 3 {
            k.push(i as f64 / (n - 3) as f64);
        }
        k.extend([1.0; 4]);
        k
    };
    let mut ctrl = vec![];
    for i in 0..n {
        for j in 0..n {
            let (x, y) = (-4.0 + 8.0 * i as f64 / (n - 1) as f64, -4.0 + 8.0 * j as f64 / (n - 1) as f64);
            ctrl.push(Vec3::new(x, y, h(x, y)));
        }
    }
    Surface::BSpline(Box::new(BSplineSurface::new(3, 3, knots(n), knots(n), n, n, ctrl, None).unwrap()))
}

fn subnormal(x: f64) -> bool {
    x != 0.0 && x.abs() < f64::MIN_POSITIVE
}

/// `new` is `old` or tighter, and any bound that moved was a subnormal before. Counts the subnormal bounds of each.
fn same_or_tighter(old: &Iv, new: &Iv, counts: &mut [usize; 2], what: &str) {
    assert!(new.lo >= old.lo && new.hi <= old.hi, "{what}: {new:?} not inside {old:?}");
    for (o, n) in [(old.lo, new.lo), (old.hi, new.hi)] {
        assert!(o.to_bits() == n.to_bits() || subnormal(o) || (o == 0.0 && n == 0.0), "{what}: bound {o:e} became {n:e}");
        counts[0] += subnormal(o) as usize;
        counts[1] += subnormal(n) as usize;
    }
}

/// Interval evaluations over random boxes (points, tiny and wide boxes, boxes reaching past the domain): returns the
/// subnormal bound counts (old rule, new rule).
fn compare_ideriv(s: &Surface, seed: u64, n: usize) -> [usize; 2] {
    let ((u0, u1), (v0, v1)) = s.domain();
    let mut rng = Lcg(seed);
    let mut counts = [0usize; 2];
    let widths = [0.0, 1e-12, 1e-9, 1e-6, 1e-3, 0.02, 0.1, 0.4];
    for k in 0..n {
        let uc = u0 - 0.05 * (u1 - u0) + 1.1 * (u1 - u0) * rng.next();
        let vc = v0 - 0.05 * (v1 - v0) + 1.1 * (v1 - v0) * rng.next();
        let (wu, wv) = (widths[k % widths.len()] * (u1 - u0), widths[(k / widths.len()) % widths.len()] * (v1 - v0));
        let (u, v) = (Iv::new(uc - wu, uc + wu), Iv::new(vc - wv, vc + wv));
        let old = with_rule(true, || ideriv(s, u, v));
        let new = with_rule(false, || ideriv(s, u, v));
        assert_eq!(old.is_some(), new.is_some(), "box {k}: one rule evaluates, the other does not");
        if let (Some(o), Some(nw)) = (old, new) {
            for (a, b) in [(o.p, nw.p), (o.du, nw.du), (o.dv, nw.dv)] {
                for i in 0..3 {
                    same_or_tighter(&a[i], &b[i], &mut counts, &format!("box {k} ({u:?}, {v:?})"));
                }
            }
        }
    }
    counts
}

/// Marched intersection of `a` and `b` in `bx`; the points of each fitted curve with their parameters.
fn traces(a: &Surface, b: &Surface, bx: Bounds) -> (SsResult, Vec<Vec<MPt>>) {
    let r = intersect(a, b, Some(bx), 1e-7);
    let mut out = vec![];
    for c in r.curves() {
        let SsCurve::Fitted { pts, .. } = c else { continue };
        out.push(
            pts.iter()
                .map(|&p| {
                    let (u1, v1) = a.closest_param(p);
                    let (u2, v2) = b.closest_param(p);
                    MPt { p, uv: [u1, v1, u2, v2] }
                })
                .collect(),
        );
    }
    (r, out)
}

/// Certificates under both rules: every point, every span between points 1, 2, 4 and 8 apart, and the whole check.
/// Returns (certificates compared, of them certified).
fn compare_certificates(a: &Surface, b: &Surface, bx: Bounds) -> (usize, usize) {
    let (r, tr) = traces(a, b, bx);
    let (mut n, mut ok) = (0, 0);
    for pts in &tr {
        // (the first 40 points of each curve: seconds, not minutes, under the old rule)
        for (i, p) in pts.iter().enumerate().take(40) {
            for dir in [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.3, 0.9, 0.1)] {
                let o = with_rule(true, || certify_point(a, b, p.uv, dir));
                let w = with_rule(false, || certify_point(a, b, p.uv, dir));
                assert_eq!(o, w, "point {i}");
                n += 1;
                ok += o.is_certified() as usize;
            }
            for stride in [1, 2, 4, 8] {
                let Some(q) = pts.get(i + stride) else { continue };
                let t = q.p - p.p;
                let o = with_rule(true, || certify_span(a, b, p, q, t));
                let w = with_rule(false, || certify_span(a, b, p, q, t));
                assert_eq!(o, w, "span {i}..{}", i + stride);
                n += 1;
                ok += o.is_certified() as usize;
            }
        }
    }
    let o = with_rule(true, || check_curves(a, b, &r));
    let w = with_rule(false, || check_curves(a, b, &r));
    assert_eq!(o, w, "check_curves");
    (n, ok)
}

fn bounds(c: f64) -> Bounds {
    Bounds { lo: Vec3::new(-c, -c, -c), hi: Vec3::new(c, c, c) }
}

#[test]
fn exact_zero_bounds_screws_of_a_planar_section() {
    let prof = section(40);
    let theta = 0.052;
    let (a, b) = (screw(&prof, theta, 5.0 / theta), screw(&prof, theta, -5.0 / theta));
    // the work measure: subnormal bounds out of the evaluations (each costs a slow operation, and more downstream)
    let [old_a, new_a] = compare_ideriv(&a, 1, 200);
    let [old_b, new_b] = compare_ideriv(&b, 2, 200);
    eprintln!("screw ideriv subnormal bounds: old {} new {}", old_a + old_b, new_a + new_b);
    assert!(old_a + old_b > 100, "the old rule's subnormals: {}", old_a + old_b);
    assert_eq!(new_a + new_b, 0);
    // the two halves meet along the section at u = 0 at a shallow angle (the herringbone's mid-plane flanks)
    let (n, ok) = compare_certificates(&a, &b, Bounds { lo: Vec3::new(-25.0, -25.0, -0.6), hi: Vec3::new(25.0, 25.0, 0.6) });
    eprintln!("screw pair: {n} certificates compared, {ok} certified");
    assert!(n > 40 && ok > 0, "{n} {ok}");
    // a screw half cut by a tilted plane and by a cylinder about z (analytic partners)
    let pl = Surface::Plane { frame: frame_from(Vec3::new(0.0, 0.0, 0.5), Vec3::new(0.05, 0.02, 1.0).normalize(), Vec3::new(1.0, 0.0, 0.0)) };
    assert!(compare_certificates(&a, &pl, bounds(30.0)).0 > 0);
    let cy = Surface::Cylinder { frame: frame_from(Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0)), r: 20.5 };
    assert!(compare_certificates(&a, &cy, bounds(30.0)).0 > 0);
}

#[test]
fn exact_zero_bounds_spline_patches() {
    // a flat patch (every control point's z the same: the planar case) cutting a hill in a loop, a tilted patch across
    // the hill, and a rational patch (an exact cylinder as NURBS)
    let hill = patch(10, |x, y| 2.0 * (-(x * x + y * y) / 6.0).exp());
    let flat = patch(8, |_, _| 1.0);
    let tilted = patch(9, |x, y| 0.8 + 0.15 * x + 0.05 * y * y);
    let [o1, n1] = compare_ideriv(&hill, 3, 300);
    let [o2, n2] = compare_ideriv(&flat, 4, 300);
    eprintln!("patch ideriv subnormal bounds: old {} new {}", o1 + o2, n1 + n2);
    assert!(o2 > 0 && n1 + n2 <= o1 + o2);
    let (n, ok) = compare_certificates(&hill, &flat, bounds(5.0));
    eprintln!("hill x flat: {n} compared, {ok} certified");
    assert!(n > 40 && ok > 0, "{n} {ok}");
    let (n, _) = compare_certificates(&hill, &tilted, bounds(5.0));
    assert!(n > 0);
    let cyl = Surface::Cylinder { frame: frame_from(Vec3::new(0.0, 0.0, -1.0), Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)), r: 2.5 };
    let ncyl = Surface::BSpline(Box::new(surface_to_nurbs(&cyl, (0.0, std::f64::consts::TAU), (-4.0, 4.0)).unwrap()));
    compare_ideriv(&ncyl, 5, 200);
    let (n, _) = compare_certificates(&hill, &ncyl, bounds(5.0));
    eprintln!("hill x NURBS cylinder: {n} compared");
}
