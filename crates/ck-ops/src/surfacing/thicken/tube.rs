//! The swept-normal (tube) formula for a thickened smooth sheet, and the thicken of a full-turn surface of
//! revolution built on it.
//!
//! The wall between the offsets `d0 < d1` along the sheet's natural normal holds
//! `∫∫ (1 - 2H s + K s²) ds dA` over `s` in `[d0, d1]`, and its layer at `d` has the area element
//! `(1 - 2H d + K d²) dA`. Both come from the sheet alone, so they test a built body independently of how it
//! was built. Sheets with creases are outside the formula (the miters add to it) and are not checked here.
//!
//! A sheet that closes on itself about an axis (`surfaceRevolve` of a spline through a full turn) is not built
//! by fitting offset surfaces: a fitted patch is not periodic, and its two seam coedges land on the same side of
//! it (the layer came back with no area). Its wall is the meridian curve and its offset closed by the two normal
//! segments, revolved.

use super::{sheet_rims, side_check, Side, ThickenError};
use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::fit::interpolate_with;
use ck_geom::nurbs::bspline::BSplineCurve;
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::{Body, FaceId, FaceName, Role};
use ck_topo::make::{Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::cell::Cell;
use std::f64::consts::TAU;

/// Relative agreement asked between the built volume / layer areas and the tube formula. Good builds agree to
/// about 1e-5 (the offset fit tolerance); a layer that lost part of its area is off by a percent or more.
const REL: f64 = 1e-3;

/// Mean and Gaussian curvature of `s` at `(u, v)` with respect to its natural normal (`H < 0` on a sphere seen
/// from outside). `None` where the normal is undefined (a pole).
fn curvatures(s: &Surface, u: f64, v: f64) -> Option<(f64, f64)> {
    let d = s.derivs2(u, v);
    let n = d.du.cross(d.dv).try_normalize()?;
    let (e, f, g) = (d.du.dot(d.du), d.du.dot(d.dv), d.dv.dot(d.dv));
    let (l, m, nn) = (d.duu.dot(n), d.duv.dot(n), d.dvv.dot(n));
    let det = e * g - f * f;
    if !(det > 1e-20 * (e * g)) {
        return None;
    }
    Some(((e * nn - 2.0 * f * m + g * l) / (2.0 * det), (l * nn - m * m) / det))
}

/// `[volume, area of the layer at d0, area of the layer at d1]` of the wall on face `f`, from the sheet alone.
fn expected(sheet: &Body, f: FaceId, d_lo: &dyn Fn(Vec3) -> f64, d_hi: &dyn Fn(Vec3) -> f64) -> [f64; 3] {
    let s = &sheet.face(f).surface;
    ck_topo::mass::face_integral_vpoly::<3>(sheet, f, 1, &|p, n| {
        let (u, v, _) = s.closest_point(p);
        let (h, k) = curvatures(s, u, v).unwrap_or((0.0, 0.0));
        let (a, b, da) = (d_lo(p), d_hi(p), n.len());
        let layer = |d: f64| (1.0 - 2.0 * h * d + k * d * d) * da;
        [((b - a) - h * (b * b - a * a) + k * (b * b * b - a * a * a) / 3.0) * da, layer(a), layer(b)]
    })
}

fn area_of(b: &Body, f: FaceId) -> f64 {
    ck_topo::mass::face_integral_vpoly::<1>(b, f, 1, &|_, n| [n.len()])[0].abs()
}

/// Refuse `out` unless its volume and every layer face's area agree with the sheet. `layers[k]` is, for the k-th
/// face of the sheet, the two faces of `out` at `d_lo` and `d_hi`. A layer whose distance varies over the face
/// (`thicknessAt`) is also sloped to the sheet, which the area element above leaves out: its area is not compared
/// (the volume formula holds for any distances).
pub(super) fn tube_check(sheet: &Body, out: &Body, layers: &[[FaceId; 2]], d_lo: &dyn Fn(Vec3) -> f64, d_hi: &dyn Fn(Vec3) -> f64) -> Result<(), ThickenError> {
    let refuse = |what: String, got: f64, want: f64| {
        Err(ThickenError::hint(
            "thickenFailed",
            format!("the thickened body does not agree with the sheet: {what} is {got:.6} where the sheet's area and curvature give {want:.6}; it is not built"),
            "try a smaller thickness, or split the sheet (for example revolve it through less than a full turn)",
        ))
    };
    let mut volume = 0.0;
    for (f, pair) in sheet.face_ids().zip(layers) {
        // the range of each layer's distance over the points the integral visits
        let range = [Cell::new((f64::INFINITY, f64::NEG_INFINITY)), Cell::new((f64::INFINITY, f64::NEG_INFINITY))];
        let seen = |k: usize, d: f64| {
            let (lo, hi) = range[k].get();
            range[k].set((lo.min(d), hi.max(d)));
            d
        };
        let [v, a0, a1] = expected(sheet, f, &|p| seen(0, d_lo(p)), &|p| seen(1, d_hi(p)));
        volume += v.abs();
        for ((g, want), r) in pair.iter().zip([a0.abs(), a1.abs()]).zip(&range) {
            let (lo, hi) = r.get();
            if hi - lo > 1e-9 * (1.0 + hi.abs()) {
                continue;
            }
            let got = area_of(out, *g);
            if !((got - want).abs() <= REL * want) {
                return refuse(format!("the area of the layer on {}", sheet.face_id_str(f)), got, want);
            }
        }
    }
    let got = ck_topo::mass::mass_props(out).volume;
    if !((got - volume).abs() <= REL * volume) {
        return refuse("its volume".into(), got, volume);
    }
    Ok(())
}

/// Whether two segments of the closed polyline cross (neighbours share a point and are not compared).
fn self_crossing(p: &[Vec2]) -> bool {
    let n = p.len();
    let side = |a: Vec2, b: Vec2, c: Vec2| (b - a).cross(c - a);
    (0..n).any(|i| {
        let (a, b) = (p[i], p[(i + 1) % n]);
        (i + 2..n).filter(|&j| (j + 1) % n != i).any(|j| {
            let (c, d) = (p[j], p[(j + 1) % n]);
            side(a, b, c) * side(a, b, d) < 0.0 && side(c, d, a) * side(c, d, b) < 0.0
        })
    })
}

/// `None` when the sheet is not one face of revolution closed through a full turn over a whole range of its
/// meridian (the free-form path handles it).
pub(super) fn thicken_full_turn(
    sheet: &Body,
    feature: &str,
    d_lo: &dyn Fn(Vec3) -> f64,
    d_hi: &dyn Fn(Vec3) -> f64,
    side: Side,
    thickness: f64,
    tol: f64,
) -> Option<Result<Body, ThickenError>> {
    let faces: Vec<FaceId> = sheet.face_ids().collect();
    let [f] = faces[..] else { return None };
    let face = sheet.face(f);
    let surf = &face.surface;
    let Surface::Revolution { axis_o, axis, .. } = surf else { return None };
    let (axis_o, axis) = (*axis_o, axis.normalize());
    if !sheet.face_edges(f).iter().any(|&e| sheet.is_seam(e)) {
        return None;
    }
    let rims = sheet_rims(sheet, &faces);
    let mid_v = |e: ck_topo::body::EdgeId| {
        let ed = sheet.edge(e);
        surf.closest_point(ed.curve.eval(0.5 * (ed.t0 + ed.t1))).1
    };
    let (mut v0, mut v1) = (f64::INFINITY, f64::NEG_INFINITY);
    for e in sheet.face_edges(f) {
        let ed = sheet.edge(e);
        for k in 0..=32 {
            let v = surf.closest_point(ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / 32.0)).1;
            (v0, v1) = (v0.min(v), v1.max(v));
        }
    }
    if !(v1 - v0 > 1e-9) || rims.is_empty() || rims.len() > 2 {
        return None;
    }
    // every rim runs along one end of the meridian: a hole or a slanted trim, however small, is not a wall of revolution
    let along_an_end = |e: ck_topo::body::EdgeId| {
        let ed = sheet.edge(e);
        let at = |k: usize| surf.closest_point(ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / 32.0)).1;
        [v0, v1].iter().any(|end| (0..=32).all(|k| (at(k) - end).abs() <= 1e-6 * (v1 - v0)))
    };
    if !rims.iter().all(|r| along_an_end(r.0)) {
        return None;
    }
    let rho = |p: Vec3| {
        let q = p - axis_o;
        (q - axis * q.dot(axis)).len()
    };
    // the face must be the whole band: its area against the meridian's (midpoint rule, fine enough for 1e-4)
    let m = 4096;
    let band: f64 = (0..m)
        .map(|k| {
            let v = v0 + (v1 - v0) * (k as f64 + 0.5) / m as f64;
            TAU * rho(surf.eval(0.0, v)) * surf.derivs2(0.0, v).dv.len() * (v1 - v0) / m as f64
        })
        .sum();
    if !((area_of(sheet, f) - band).abs() <= 1e-4 * band) {
        return None;
    }
    // a thickness that varies round the axis does not give a wall of revolution
    let varies = (0..=64).any(|k| {
        let v = v0 + (v1 - v0) * k as f64 / 64.0;
        let p = surf.eval(0.0, v);
        (1..16).any(|i| {
            let q = surf.eval(TAU * i as f64 / 16.0, v);
            (d_lo(q) - d_lo(p)).abs() > 1e-9 || (d_hi(q) - d_hi(p)).abs() > 1e-9
        })
    });
    if varies {
        return None;
    }
    Some(build(sheet, feature, f, axis_o, axis, (v0, v1), &rims.iter().map(|r| mid_v(r.0)).collect::<Vec<_>>(), d_lo, d_hi, side, thickness, tol))
}

#[allow(clippy::too_many_arguments)]
fn build(
    sheet: &Body,
    feature: &str,
    f: FaceId,
    axis_o: Vec3,
    axis: Vec3,
    (v0, v1): (f64, f64),
    rim_v: &[f64],
    d_lo: &dyn Fn(Vec3) -> f64,
    d_hi: &dyn Fn(Vec3) -> f64,
    side: Side,
    thickness: f64,
    tol: f64,
) -> Result<Body, ThickenError> {
    let face = sheet.face(f);
    let surf = &face.surface;
    let fail = |m: String| ThickenError::detail("thickenFailed", m);
    let q = surf.eval(0.0, 0.5 * (v0 + v1)) - axis_o;
    let rad = (q - axis * q.dot(axis)).try_normalize().ok_or_else(|| fail("the sheet's meridian runs along its axis".into()))?;
    let pf = Frame { o: axis_o, x: rad, y: axis, z: rad.cross(axis) };
    let to2 = |p: Vec3| Vec2::new((p - pf.o).dot(pf.x), (p - pf.o).dot(pf.y));
    let pole = |v: f64| (v1 - v0) * 1e-9 + v;
    let normal = |v: f64| {
        let n = surf.normal(0.0, v);
        // at a pole the normal is that of the neighbouring parameter
        n.try_normalize().unwrap_or_else(|| surf.normal(0.0, if v < 0.5 * (v0 + v1) { pole(v) } else { v - (v1 - v0) * 1e-9 }).normalize())
    };
    let layer_d: [&dyn Fn(Vec3) -> f64; 2] = [d_lo, d_hi];
    let at = |li: usize, v: f64| {
        let p = surf.eval(0.0, v);
        to2(p + normal(v) * layer_d[li](p))
    };

    // the offset must not pass a centre of curvature, nor cross the axis
    for k in 0..=512 {
        let v = v0 + (v1 - v0) * k as f64 / 512.0;
        let p = surf.eval(0.0, v);
        for (li, d) in layer_d.iter().enumerate() {
            let d = d(p);
            if let Some((h, gk)) = curvatures(surf, 0.0, v) {
                let w = (h * h - gk).max(0.0).sqrt();
                if 1.0 - (h + w) * d <= 1e-6 || 1.0 - (h - w) * d <= 1e-6 {
                    return Err(ThickenError::detail("offsetTooLarge", "the offset passes the surface's centre of curvature"));
                }
            }
            if at(li, v).x < -1e-9 {
                return Err(ThickenError::hint("offsetTooLarge", "the thickened wall would cross the axis of the revolved sheet", "use a smaller thickness, or thicken towards the other side"));
            }
        }
    }

    // Each layer's meridian, over s = (v - v0) / (v1 - v0) in [0, 1] (the sheet's own v is an angle or a length for
    // conic and imported meridians). It is fitted piece by piece between the knots of the sheet's meridian: a spline
    // meridian has jumps in its higher derivatives there, and the offset (which takes the normal) has them one
    // derivative lower, so a fit running smoothly across a knot converges too slowly to reach its tolerance.
    let mut breaks = vec![v0];
    if let Surface::Revolution { profile, .. } = surf {
        if let Curve::BSpline(b) = &**profile {
            let eps = 1e-9 * (v1 - v0);
            for &k in &b.knots {
                if k > breaks[breaks.len() - 1] + eps && k < v1 - eps {
                    breaks.push(k);
                }
            }
        }
    }
    breaks.push(v1);
    let spans = breaks.len() - 1;
    let curve = |li: usize| -> Result<Curve2, ThickenError> {
        // stations per piece (a cubic takes at least four points)
        let mut m = 48usize.div_ceil(spans).max(4);
        loop {
            let (mut knots, mut ctrl) = (vec![0.0; 4], Vec::<Vec2>::new());
            let mut dev = 0.0f64;
            for (i, w) in breaks.windows(2).enumerate() {
                let ss: Vec<f64> = (0..=m).map(|k| k as f64 / m as f64).collect();
                let v_of = |s: f64| w[0] + (w[1] - w[0]) * s;
                let pts: Vec<Vec2> = ss.iter().map(|&s| at(li, v_of(s))).collect();
                let c = interpolate_with(&pts, 3, &ss, ck_geom::fit::averaged_knots(&ss, 3)).map_err(|e| fail(format!("meridian fit: {e}")))?;
                let piece = Curve2::BSpline(c.clone());
                // (a deviation that is not a number counts as the worst: `f64::max` would drop it)
                for k in 0..m {
                    let s = 0.5 * (ss[k] + ss[k + 1]);
                    let d = piece.eval(s).dist(at(li, v_of(s)));
                    dev = dev.max(if d.is_nan() { f64::INFINITY } else { d });
                }
                // the pieces joined end to end: a triple knot between neighbours, their shared end point once
                let (a, b) = ((w[0] - v0) / (v1 - v0), (w[1] - v0) / (v1 - v0));
                knots.extend(c.knots[4..c.knots.len() - 4].iter().map(|k| a + (b - a) * k));
                if i + 1 < spans {
                    knots.extend([b; 3]);
                }
                ctrl.extend(c.ctrl.iter().skip(usize::from(i > 0)).copied());
            }
            if dev <= 2e-6 {
                knots.extend([1.0; 4]);
                return Ok(Curve2::BSpline(BSplineCurve { degree: 3, knots, ctrl, weights: None }));
            }
            if m * spans >= 6144 {
                return Err(fail(format!("the offset of the meridian could not be fitted (off by {dev:.2e} mm)")));
            }
            m *= 2;
        }
    };
    let (c0, c1) = (curve(0)?, curve(1)?);
    let seg = |tag: &str, c: &Curve2| ProfileSeg { tag: tag.into(), curve: c.clone(), t0: 0.0, t1: 1.0, rev: false };
    let (s0, s1) = (seg("L0", &c0), seg("L1", &c1));
    let (a0, a1, b0, b1) = (c0.eval(0.0), c0.eval(1.0), c1.eval(0.0), c1.eval(1.0));
    let segs = vec![s0, ProfileSeg::line("w1", a1, b1), s1.reversed(), ProfileSeg::line("w0", b0, a0)];

    // a wall that runs into itself is not a solid
    let poly: Vec<Vec2> = segs
        .iter()
        .flat_map(|s| {
            let n = if matches!(s.curve, Curve2::Line { .. }) { 1 } else { 256 };
            (0..n).map(move |k| s.curve.eval(s.t_start() + (s.t_end() - s.t_start()) * k as f64 / n as f64))
        })
        .collect();
    if self_crossing(&poly) {
        return Err(ThickenError::hint("offsetTooLarge", "the thickened wall runs into itself", "use a smaller thickness"));
    }

    let profile = Profile::new(pf, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized();
    let mut out = ck_topo::make::revolve::revolve(feature, &profile, axis_o, axis, 0.0, TAU).map_err(|e| fail(format!("the revolved wall could not be built: {e}")))?;
    let mut layer_faces: [Option<FaceId>; 2] = [None, None];
    for g in out.face_ids().collect::<Vec<_>>() {
        let Role::Side(tag) = out.face(g).name.role.clone() else { return Err(fail("the revolved wall has an unexpected face".into())) };
        let name = match tag.as_str() {
            "L0" | "L1" => {
                let li = usize::from(tag == "L1");
                layer_faces[li] = Some(g);
                let mut nm = face.name.clone();
                nm.region = Some(li as u32 + 1);
                nm
            }
            _ => {
                let end = if tag == "w0" { v0 } else { v1 };
                let w = rim_v.iter().position(|v| (v - end).abs() <= 1e-6 * (v1 - v0)).ok_or_else(|| fail("a wall has no rim on the sheet".into()))?;
                FaceName { feature: feature.into(), role: Role::Other(format!("W{w}")), region: None, suffix: String::new() }
            }
        };
        out.faces[g.idx()].name = name;
    }
    let [Some(l0), Some(l1)] = layer_faces else { return Err(fail("a layer of the revolved wall is missing".into())) };
    tube_check(sheet, &out, &[[l0, l1]], d_lo, d_hi)?;
    side_check(sheet, &out, thickness, side, tol)?;
    let issues = ck_check::validate(&out, tol);
    if !issues.is_empty() {
        return Err(fail(format!("the thickened body did not check out ({} issue(s), the first {:?}); it is not built", issues.len(), issues[0])));
    }
    Ok(out)
}
