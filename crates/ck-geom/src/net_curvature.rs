//! Exact curvature of a bare control net (the `netCurvature` query): no document, no face, cheap enough for every
//! drag frame of a net edit.
//!
//! A net (degrees, knots, control points, optional weights) is checked first; a malformed one is refused with a code
//! and a hint, never evaluated. On a `gu x gv` grid over its domain each sample gets the exact principal curvatures,
//! directions, normal, Gaussian and mean curvature ([`crate::analysis::surface_curvature`] on the net's analytic
//! second partials, normal `Su x Sv`). Every value is confirmed by finite differences of point evaluations only,
//! with the stencil kept inside the knot span that holds the sample ([`crate::curvature_check::fd_partials_within`]),
//! so a knot line where the curvature jumps is checked from the side the exact value is taken on (the span to the
//! right, as `find_span`). A sample whose values cannot be confirmed is refused (`curvatureUnconfirmed`), a sample
//! where the tangent plane degenerates (a pole, an apex, a collapsed edge) is flagged singular; neither carries
//! numbers.

use crate::analysis::{surface_curvature, SurfCurvature};
use crate::curvature_check::{confirm_with, fd_partials_within};
use crate::nurbs::basis::find_span;
use crate::nurbs::bsurf::BSplineSurface;
use crate::surface::Surface;
use crate::Vec3;

/// Largest net, control points per direction.
pub const MAX_NET: usize = 64;
/// Largest grid, samples per direction.
pub const MAX_GRID: usize = 256;
/// Largest degree.
pub const MAX_DEGREE: usize = 11;

/// A refused net: the code, what is wrong, and what to change.
#[derive(Debug, Clone)]
pub struct NetRefusal {
    pub code: &'static str,
    pub detail: String,
    pub hint: &'static str,
}

fn refuse(code: &'static str, detail: String, hint: &'static str) -> NetRefusal {
    NetRefusal { code, detail, hint }
}

pub const NET_INVALID: &str = "netInvalid";
pub const NET_KNOTS_INVALID: &str = "netKnotsInvalid";
pub const NET_SIZE_MISMATCH: &str = "netSizeMismatch";
pub const NET_NOT_FINITE: &str = "netNotFinite";
pub const NET_WEIGHT_INVALID: &str = "netWeightInvalid";
pub const NET_TOO_LARGE: &str = "netTooLarge";
pub const CURVATURE_UNCONFIRMED: &str = "curvatureUnconfirmed";

/// Check one direction's knots against its degree and control-point count.
fn check_knots(dir: &str, knots: &[f64], degree: usize, n: usize) -> Result<(), NetRefusal> {
    if let Some(i) = knots.iter().position(|k| !k.is_finite()) {
        return Err(refuse(NET_NOT_FINITE, format!("knot {i} in {dir} is not a finite number"), "give every knot, point and weight as a finite number"));
    }
    if knots.len() != n + degree + 1 {
        return Err(refuse(
            NET_SIZE_MISMATCH,
            format!("{dir} has {} knots, but {n} control points of degree {degree} need {} (points + degree + 1)", knots.len(), n + degree + 1),
            "give points + degree + 1 knots in each direction, and size [nu, nv] matching the points",
        ));
    }
    if let Some(i) = knots.windows(2).position(|w| w[1] < w[0]) {
        return Err(refuse(NET_KNOTS_INVALID, format!("the knots in {dir} decrease at index {}", i + 1), "list the knots in non-decreasing order"));
    }
    if !(knots[degree] < knots[n]) {
        return Err(refuse(NET_KNOTS_INVALID, format!("the parameter domain in {dir} is empty (knot {degree} = knot {n})"), "spread the knots so the domain between knot [degree] and knot [points] is not empty"));
    }
    // inside the domain, a knot repeated more than the degree breaks the surface apart
    let (lo, hi) = (knots[degree], knots[n]);
    let mut i = 0;
    while i < knots.len() {
        let mut j = i;
        while j + 1 < knots.len() && knots[j + 1] == knots[i] {
            j += 1;
        }
        let m = j - i + 1;
        if knots[i] > lo && knots[i] < hi && m > degree {
            return Err(refuse(
                NET_KNOTS_INVALID,
                format!("the knot {} in {dir} is repeated {m} times, more than the degree {degree}: the surface breaks apart there", knots[i]),
                "repeat an inner knot at most degree times, or split the net into two",
            ));
        }
        if m > degree + 1 {
            return Err(refuse(NET_KNOTS_INVALID, format!("the knot {} in {dir} is repeated {m} times, more than degree + 1", knots[i]), "repeat an end knot at most degree + 1 times"));
        }
        i = j + 1;
    }
    Ok(())
}

/// The net `(degree, knots, size, points, weights)` as a surface, or the reason it is refused. `points` is row-major
/// (`i * nv + j`, `i` along u); `size` defaults to the counts the knots give.
pub fn net_surface(degree: [usize; 2], knots: [&[f64]; 2], size: Option<[usize; 2]>, points: &[Vec3], weights: Option<&[f64]>) -> Result<BSplineSurface, NetRefusal> {
    for (d, name) in degree.iter().zip(["u", "v"]) {
        if *d < 1 || *d > MAX_DEGREE {
            return Err(refuse(NET_INVALID, format!("the degree in {name} is {d}; it must be 1 to {MAX_DEGREE}"), "use a degree from 1 to 11"));
        }
    }
    let counts = [knots[0].len().saturating_sub(degree[0] + 1), knots[1].len().saturating_sub(degree[1] + 1)];
    let [nu, nv] = size.unwrap_or(counts);
    if nu > MAX_NET || nv > MAX_NET {
        return Err(refuse(NET_TOO_LARGE, format!("the net is {nu} x {nv} control points; at most {MAX_NET} x {MAX_NET} are taken"), "use a net of at most 64 x 64 points"));
    }
    if nu < degree[0] + 1 || nv < degree[1] + 1 {
        return Err(refuse(NET_SIZE_MISMATCH, format!("a {nu} x {nv} net cannot carry degree {} x {}: each direction needs at least degree + 1 points", degree[0], degree[1]), "give at least degree + 1 points in each direction"));
    }
    if points.len() != nu * nv {
        return Err(refuse(NET_SIZE_MISMATCH, format!("{} control points given for a {nu} x {nv} net ({} expected)", points.len(), nu * nv), "give nu x nv points, row by row (index i * nv + j)"));
    }
    check_knots("u", knots[0], degree[0], nu)?;
    check_knots("v", knots[1], degree[1], nv)?;
    if let Some(i) = points.iter().position(|p| !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite())) {
        return Err(refuse(NET_NOT_FINITE, format!("control point {i} is not finite"), "give every knot, point and weight as a finite number"));
    }
    if let Some(w) = weights {
        if w.len() != nu * nv {
            return Err(refuse(NET_SIZE_MISMATCH, format!("{} weights given for {} control points", w.len(), nu * nv), "give one weight per control point, or none"));
        }
        if let Some(i) = w.iter().position(|x| !x.is_finite()) {
            return Err(refuse(NET_NOT_FINITE, format!("weight {i} is not finite"), "give every knot, point and weight as a finite number"));
        }
        if let Some(i) = w.iter().position(|&x| !(x > 0.0)) {
            return Err(refuse(NET_WEIGHT_INVALID, format!("weight {i} is {}; every weight must be above 0", w[i]), "make every weight greater than 0"));
        }
    }
    BSplineSurface::new(degree[0], degree[1], knots[0].to_vec(), knots[1].to_vec(), nu, nv, points.to_vec(), weights.map(<[f64]>::to_vec))
        .map_err(|e| refuse(NET_INVALID, format!("the net is not a valid spline surface: {e}"), "check the degrees, knots, size and points"))
}

/// What one grid sample gives.
#[derive(Debug, Clone)]
pub enum SampleValue {
    /// Confirmed exact values; `knot`: the sample lies on a knot line where the curvature may jump (values are those
    /// of the span to the right / above).
    Ok { c: SurfCurvature, knot: bool },
    /// The tangent plane degenerates (pole, apex, collapsed edge): no curvature there.
    Singular,
    /// The values could not be confirmed (`curvatureUnconfirmed`), with the reason.
    Refused(String),
}

#[derive(Debug, Clone)]
pub struct Sample {
    pub u: f64,
    pub v: f64,
    pub p: Vec3,
    pub value: SampleValue,
}

/// The grid sizes `gu x gv`, or the reason they are refused.
pub fn check_grid(gu: f64, gv: f64) -> Result<(usize, usize), NetRefusal> {
    let ok = |g: f64| g.is_finite() && g.fract() == 0.0 && (2.0..=MAX_GRID as f64).contains(&g);
    if !(ok(gu) && ok(gv)) {
        return Err(refuse(NET_INVALID, format!("the grid is [{gu}, {gv}]; each count must be a whole number from 2 to {MAX_GRID}"), "give grid as [nu, nv], each from 2 to 256"));
    }
    Ok((gu as usize, gv as usize))
}

/// The knot span `[knots[s], knots[s + 1]]` that holds `x` (the span `find_span` evaluates `x` in), and whether `x`
/// lies on an inner knot where the derivatives up to the second may jump (multiplicity above degree - 2).
fn span_of(knots: &[f64], degree: usize, n: usize, x: f64) -> ((f64, f64), bool) {
    let s = find_span(n - 1, degree, x, knots);
    let (lo, hi) = (knots[s], knots[s + 1]);
    let (d0, d1) = (knots[degree], knots[n]);
    let on = x == lo && x > d0 && x < d1;
    let m = knots.iter().filter(|&&k| k == lo).count();
    ((lo, hi), on && m + 2 > degree)
}

/// Exact curvature on the `gu x gv` grid over the net's domain (ends included), each value confirmed or refused.
/// Samples are row-major (`i * gv + j`, `i` along u).
pub fn grid(net: &BSplineSurface, gu: usize, gv: usize) -> Vec<Sample> {
    let ((u0, u1), (v0, v1)) = net.domain();
    let s = Surface::BSpline(Box::new(net.clone()));
    let at = |a: f64, b: f64, k: usize, n: usize| if k + 1 == n { b } else { a + (b - a) * k as f64 / (n - 1) as f64 };
    let mut out = Vec::with_capacity(gu * gv);
    for i in 0..gu {
        let u = at(u0, u1, i, gu);
        let (su, ku) = span_of(&net.knots_u, net.deg_u, net.nu, u);
        for j in 0..gv {
            let v = at(v0, v1, j, gv);
            let (sv, kv) = span_of(&net.knots_v, net.deg_v, net.nv, v);
            let d = net.derivs2(u, v);
            let c = surface_curvature(&d, false);
            let value = if !(d.p.x.is_finite() && d.p.y.is_finite() && d.p.z.is_finite()) {
                SampleValue::Refused("the net does not evaluate to a finite point here".into())
            } else if c.singular {
                SampleValue::Singular
            } else {
                match fd_partials_within(&s, u, v, su, sv) {
                    None => SampleValue::Refused("the knot span holding this sample is too short, or the net cannot be sampled round it, for the finite-difference check".into()),
                    Some(fd) => match confirm_with(&c, fd, false) {
                        Ok(()) => SampleValue::Ok { c, knot: ku || kv },
                        Err(e) => SampleValue::Refused(e),
                    },
                }
            };
            out.push(Sample { u, v, p: d.p, value });
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::convert::surface_to_nurbs;
    use crate::Frame;
    use std::f64::consts::{FRAC_PI_2, TAU};

    fn frame() -> Frame {
        Frame { o: Vec3::new(1.0, 2.0, -3.0), x: Vec3::X, y: Vec3::Y, z: Vec3::Z }
    }

    #[test]
    fn a_sphere_net_has_one_over_r_both_ways_and_poles() {
        let n = surface_to_nurbs(&Surface::Sphere { frame: frame(), r: 4.0 }, (0.0, TAU), (-FRAC_PI_2, FRAC_PI_2)).unwrap();
        let g = grid(&n, 9, 9);
        let (mut ok, mut sing) = (0, 0);
        for s in &g {
            match &s.value {
                SampleValue::Ok { c, .. } => {
                    ok += 1;
                    assert!((c.k1.abs() - 0.25).abs() < 1e-9 && (c.k2.abs() - 0.25).abs() < 1e-9, "{c:?}");
                    assert!(((s.p - frame().o).len() - 4.0).abs() < 1e-9);
                }
                SampleValue::Singular => sing += 1,
                SampleValue::Refused(e) => panic!("refused at ({}, {}): {e}", s.u, s.v),
            }
        }
        // the two pole rows are singular
        assert_eq!(sing, 18);
        assert_eq!(ok, 81 - 18);
    }

    #[test]
    fn a_cylinder_net_has_one_over_r_and_zero() {
        let n = surface_to_nurbs(&Surface::Cylinder { frame: frame(), r: 2.5 }, (0.3, 4.0), (0.0, 3.0)).unwrap();
        for s in grid(&n, 7, 5) {
            let SampleValue::Ok { c, .. } = s.value else { panic!("{:?}", s.value) };
            assert!((c.k1.abs().max(c.k2.abs()) - 0.4).abs() < 1e-9 && c.k1.abs().min(c.k2.abs()) < 1e-9, "{c:?}");
        }
    }

    #[test]
    fn malformed_nets_are_refused_with_their_code() {
        let p: Vec<Vec3> = (0..9).map(|k| Vec3::new((k / 3) as f64, (k % 3) as f64, 0.0)).collect();
        let k = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        assert!(net_surface([2, 2], [&k, &k], None, &p, None).is_ok());
        let code = |r: Result<BSplineSurface, NetRefusal>| r.unwrap_err().code;
        assert_eq!(code(net_surface([2, 2], [&k, &[0.0, 0.0, 1.0, 1.0, 1.0]], None, &p, None)), NET_SIZE_MISMATCH);
        assert_eq!(code(net_surface([2, 2], [&k, &[0.0, 0.0, 0.0, 1.0, 0.5, 1.0]], Some([3, 3]), &p, None)), NET_KNOTS_INVALID);
        assert_eq!(code(net_surface([2, 2], [&k, &k], None, &p[..8], None)), NET_SIZE_MISMATCH);
        let mut q = p.clone();
        q[4].z = f64::NAN;
        assert_eq!(code(net_surface([2, 2], [&k, &k], None, &q, None)), NET_NOT_FINITE);
        assert_eq!(code(net_surface([2, 2], [&k, &k], None, &p, Some(&[1.0, 1.0, 1.0, 1.0, 0.0, 1.0, 1.0, 1.0, 1.0]))), NET_WEIGHT_INVALID);
        assert_eq!(code(net_surface([0, 2], [&k, &k], None, &p, None)), NET_INVALID);
        assert!(check_grid(1.0, 5.0).is_err() && check_grid(2.5, 5.0).is_err() && check_grid(300.0, 5.0).is_err());
    }

    #[test]
    fn a_knot_line_of_reduced_continuity_is_checked_from_its_own_side() {
        // a quadratic in u with a simple knot at 0.5: flat before, bent after (C1, the curvature jumps there)
        let mut ctrl = vec![];
        for (i, z) in [0.0, 0.0, 0.0, 12.0].iter().enumerate() {
            for j in 0..3 {
                ctrl.push(Vec3::new(10.0 * i as f64, 10.0 * j as f64, *z));
            }
        }
        let n = BSplineSurface::new(2, 2, vec![0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0], vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], 4, 3, ctrl, None).unwrap();
        let g = grid(&n, 5, 3);
        for s in &g {
            let SampleValue::Ok { c, knot } = &s.value else { panic!("({}, {}): {:?}", s.u, s.v, s.value) };
            assert_eq!(*knot, s.u == 0.5);
            if s.u < 0.5 {
                assert!(c.k1.abs() < 1e-12 && c.k2.abs() < 1e-12);
            } else {
                assert!(c.k1.abs().max(c.k2.abs()) > 1e-4);
            }
        }
    }
}
