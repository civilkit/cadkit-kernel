//! Raw BRep geometry records -> `ck-geom` curves, 2D curves and surfaces, in world coordinates.
//!
//! Parameters are kept as OCCT has them wherever the kernel's own parameterisation agrees (lines, circles, ellipses,
//! B-splines, planes, cylinders, spheres, tori, extrusions, revolutions), so the edge ranges and the pcurves of the file
//! stay valid. Where it differs they are converted here and the change is reported in [`SurfMap`]:
//! - a left-handed placement (Y is not Z x X) is read as the right-handed frame with Y reversed: the surface's `u` runs the
//!   other way (`su = -1`) and its natural normal is opposite;
//! - a cone's `v` runs along the generator in OCCT and along the axis here (`sv = cos(semi angle)`).

use super::parse::*;
use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::nurbs::bspline::BSplineCurve;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::surface::Surface;
use ck_geom::{frame_from, Frame, Vec2, Vec3};

pub type G<T> = Result<T, String>;

fn v3(p: P3) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

fn pt(m: &M, p: P3) -> Vec3 {
    v3(apply_pt(m, p))
}

fn dir(m: &M, p: P3) -> Vec3 {
    v3(apply_dir(m, p))
}

/// How the kernel's surface parameters follow the file's: `(u, v)_here = (su * u, sv * v)_file`.
#[derive(Debug, Clone, Copy)]
pub struct SurfMap {
    pub su: f64,
    pub sv: f64,
}

impl SurfMap {
    pub const SAME: SurfMap = SurfMap { su: 1.0, sv: 1.0 };
    /// The kernel's natural normal is opposite to the file's.
    pub fn flips_normal(&self) -> bool {
        self.su * self.sv < 0.0
    }
    pub fn is_same(&self) -> bool {
        self.su == 1.0 && self.sv == 1.0
    }
}

// ------------------------------------------------------------------------------------------------ B-splines

/// Flat knot vector from knots and multiplicities.
fn flat(knots: &[f64], mults: &[usize]) -> G<Vec<f64>> {
    if knots.len() != mults.len() || knots.is_empty() {
        return Err("knots and multiplicities do not match".into());
    }
    let total: usize = mults.iter().sum();
    if total > (1 << 22) {
        return Err("knot vector too long".into());
    }
    let mut f = Vec::with_capacity(total);
    for (k, &m) in knots.iter().zip(mults) {
        for _ in 0..m {
            f.push(*k);
        }
    }
    Ok(f)
}

/// Insert `u` into the flat knot vector `k` of homogeneous poles `p` (one insertion, Boehm).
fn insert_knot(k: &mut Vec<f64>, p: &mut Vec<Vec<f64>>, deg: usize, u: f64, eps: f64) {
    let m = k.iter().filter(|&&x| (x - u).abs() < eps).count();
    let kk = (0..k.len() - 1).filter(|&i| k[i] <= u + eps).max().unwrap_or(0);
    let mut np: Vec<Vec<f64>> = Vec::with_capacity(p.len() + 1);
    for i in 0..=p.len() {
        if i + deg <= kk {
            np.push(p[i].clone());
        } else if i + m <= kk {
            let d = k[i + deg] - k[i];
            let a = if d != 0.0 { (u - k[i]) / d } else { 0.0 };
            np.push(p[i].iter().zip(&p[i - 1]).map(|(x, y)| a * x + (1.0 - a) * y).collect());
        } else {
            np.push(p[i - 1].clone());
        }
    }
    k.insert(kk + 1, u);
    *p = np;
}

/// Make a flat knot vector clamped at both ends of its domain (end multiplicity `deg + 1`) and cut to the domain.
fn clamp(deg: usize, mut k: Vec<f64>, mut p: Vec<Vec<f64>>) -> G<(Vec<f64>, Vec<Vec<f64>>)> {
    if k.len() < 2 * deg + 2 || p.len() + deg + 1 != k.len() {
        return Err("inconsistent B-spline data".into());
    }
    let a0 = k[deg];
    let a1 = k[k.len() - deg - 1];
    let eps = 1e-12 * (1.0 + a0.abs() + a1.abs());
    for u in [a0, a1] {
        let mut guard = 0;
        while k.iter().filter(|&&x| (x - u).abs() < eps).count() < deg + 1 {
            insert_knot(&mut k, &mut p, deg, u, eps);
            guard += 1;
            if guard > deg + 2 {
                return Err("cannot clamp B-spline".into());
            }
        }
    }
    let s = k.iter().position(|&x| (x - a0).abs() < eps).ok_or("cannot clamp B-spline")?;
    k.drain(..s);
    p.drain(..s);
    let e = k.iter().rposition(|&x| (x - a1).abs() < eps).ok_or("cannot clamp B-spline")?;
    k.truncate(e + 1);
    let want = k.len().saturating_sub(deg + 1);
    p.truncate(want);
    Ok((k, p))
}

/// A periodic spline (OCCT keeps `n` poles that wrap) as an ordinary clamped one over the same domain.
fn unwrap_periodic(deg: usize, knots: &[f64], mults: &[usize], poles: Vec<Vec<f64>>, shift: Option<usize>) -> G<(Vec<f64>, Vec<Vec<f64>>)> {
    let f = flat(knots, mults)?;
    let n = f.len() - *mults.last().unwrap_or(&0);
    if n == 0 || n != poles.len() || deg == 0 || n < deg {
        return Err("inconsistent periodic B-spline".into());
    }
    let period = f[f.len() - 1] - f[0];
    if !(period > 0.0) {
        return Err("periodic B-spline without a period".into());
    }
    let pk = |i: i64| -> f64 {
        let q = i.div_euclid(n as i64);
        let r = i.rem_euclid(n as i64) as usize;
        f[r] + q as f64 * period
    };
    let k: Vec<f64> = (0..(n + 2 * deg + 1) as i64).map(|j| pk(j - deg as i64)).collect();
    // pole j of the unwrapped net is pole (j - deg + m0) of the periodic one, m0 the multiplicity of the first knot (a curve's
    // edge can try other shifts: the vertices say which one is right)
    let m0 = shift.unwrap_or(mults[0]) as i64;
    let ext: Vec<Vec<f64>> = (0..n + deg).map(|j| poles[(j as i64 - deg as i64 + m0).rem_euclid(n as i64) as usize].clone()).collect();
    clamp(deg, k, ext)
}

fn homog3(poles: &[P3], w: &Option<Vec<f64>>) -> G<Vec<Vec<f64>>> {
    if let Some(w) = w {
        if w.len() != poles.len() {
            return Err("weights do not match poles".into());
        }
    }
    Ok(poles
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let wi = w.as_ref().map_or(1.0, |w| w[i]);
            vec![p[0] * wi, p[1] * wi, p[2] * wi, wi]
        })
        .collect())
}

fn dehomog3(h: &[Vec<f64>], rational: bool) -> G<(Vec<Vec3>, Option<Vec<f64>>)> {
    let mut pts = Vec::with_capacity(h.len());
    let mut w = Vec::with_capacity(h.len());
    for r in h {
        let wi = r[3];
        if !(wi.abs() > 1e-300) || !wi.is_finite() {
            return Err("a pole has weight zero".into());
        }
        pts.push(Vec3::new(r[0] / wi, r[1] / wi, r[2] / wi));
        w.push(wi);
    }
    let rat = rational || w.iter().any(|x| (x - 1.0).abs() > 1e-12);
    Ok((pts, rat.then_some(w)))
}

fn spline3(deg: usize, periodic: bool, poles: &[P3], w: &Option<Vec<f64>>, knots: &[f64], mults: &[usize], xf: Option<&M>, shift: Option<usize>) -> G<BSplineCurve<Vec3>> {
    let mut h = homog3(poles, w)?;
    if let Some(m) = xf {
        // affine: transform the Euclidean part, the weight is unchanged
        for r in h.iter_mut() {
            let wi = r[3];
            let p = apply_pt(m, [r[0] / wi, r[1] / wi, r[2] / wi]);
            *r = vec![p[0] * wi, p[1] * wi, p[2] * wi, wi];
        }
    }
    let (kf, h) = if periodic { unwrap_periodic(deg, knots, mults, h, shift)? } else { (flat(knots, mults)?, h) };
    let (pts, wt) = dehomog3(&h, w.is_some())?;
    let r = match wt {
        Some(w) => BSplineCurve::new_rational(deg, kf, pts, w),
        None => BSplineCurve::new(deg, kf, pts),
    };
    r.map_err(|e| format!("invalid B-spline curve: {e}"))
}

fn spline2(deg: usize, periodic: bool, poles: &[P2], w: &Option<Vec<f64>>, knots: &[f64], mults: &[usize], su: f64, sv: f64) -> G<BSplineCurve<Vec2>> {
    if let Some(w) = w {
        if w.len() != poles.len() {
            return Err("weights do not match poles".into());
        }
    }
    let h: Vec<Vec<f64>> = poles
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let wi = w.as_ref().map_or(1.0, |w| w[i]);
            vec![p[0] * su * wi, p[1] * sv * wi, wi]
        })
        .collect();
    let (kf, h) = if periodic { unwrap_periodic(deg, knots, mults, h, None)? } else { (flat(knots, mults)?, h) };
    let mut pts = Vec::with_capacity(h.len());
    let mut wt = Vec::with_capacity(h.len());
    for r in &h {
        if !(r[2].abs() > 1e-300) {
            return Err("a pole has weight zero".into());
        }
        pts.push(Vec2::new(r[0] / r[2], r[1] / r[2]));
        wt.push(r[2]);
    }
    let rat = w.is_some() || wt.iter().any(|x| (x - 1.0).abs() > 1e-12);
    let r = if rat { BSplineCurve::new_rational(deg, kf, pts, wt) } else { BSplineCurve::new(deg, kf, pts) };
    r.map_err(|e| format!("invalid B-spline pcurve: {e}"))
}

// ------------------------------------------------------------------------------------------------ 3D curves

fn conic_frame(a: &Ax3, xf: &M) -> (Vec3, Vec3, Vec3) {
    let o = pt(xf, a.o);
    let x = dir(xf, a.x).normalize();
    let y = dir(xf, a.y).normalize();
    (o, x, y)
}

/// A file curve in world coordinates: the curve and the edge range `[t0, t1]` for the file's `[first, last]`.
pub fn curve_to_ck(c: &RCurve, xf: &M, first: f64, last: f64) -> G<(Curve, f64, f64)> {
    curve_to_ck_shift(c, xf, first, last, None)
}

/// [`curve_to_ck`] with the pole shift of a periodic spline given (see `unwrap_periodic`).
pub fn curve_to_ck_shift(c: &RCurve, xf: &M, first: f64, last: f64, shift: Option<usize>) -> G<(Curve, f64, f64)> {
    match c {
        RCurve::Line { o, d } => {
            let dd = dir(xf, *d);
            let l = dd.len();
            if !(l > 0.0) {
                return Err("a line without a direction".into());
            }
            // the file's parameter is a length along a unit direction
            Ok((Curve::Line { o: pt(xf, *o), d: dd / l }, first * l, last * l))
        }
        RCurve::Circle { a, r } => {
            let (o, x, y) = conic_frame(a, xf);
            if !(*r > 0.0) {
                return Err("a circle without a radius".into());
            }
            Ok((Curve::Circle { frame: Frame { o, x, y, z: x.cross(y) }, r: *r }, first, last))
        }
        RCurve::Ellipse { a, major, minor } => {
            let (o, x, y) = conic_frame(a, xf);
            if !(*major > 0.0 && *minor > 0.0) {
                return Err("an ellipse without radii".into());
            }
            Ok((Curve::Ellipse { frame: Frame { o, x, y, z: x.cross(y) }, a: *major, b: *minor }, first, last))
        }
        RCurve::Parabola { a, f } => {
            let (o, x, y) = conic_frame(a, xf);
            if !(*f > 0.0) {
                return Err("a parabola without a focal distance".into());
            }
            let at = |t: f64| o + x * (t * t / (4.0 * f)) + y * t;
            conic_edge(Frame { o: o + x * *f, x: -x, y: x.cross(y).cross(-x), z: x.cross(y) }, 2.0 * f, 1.0, at(first), at(last))
        }
        RCurve::Hyperbola { a, major, minor } => {
            let (o, x, y) = conic_frame(a, xf);
            if !(*major > 0.0 && *minor > 0.0) {
                return Err("a hyperbola without radii".into());
            }
            let cc = (major * major + minor * minor).sqrt();
            let at = |t: f64| o + x * (major * t.cosh()) + y * (minor * t.sinh());
            let z = x.cross(y);
            conic_edge(Frame { o: o + x * cc, x: -x, y: z.cross(-x), z }, minor * minor / major, cc / major, at(first), at(last))
        }
        RCurve::Spline { deg, periodic, poles, w, knots, mults } => {
            let b = spline3(*deg, *periodic, poles, w, knots, mults, Some(xf), shift)?;
            Ok((Curve::BSpline(b), first, last))
        }
        RCurve::Unsupported(s) => Err(s.clone()),
    }
}

/// The kernel's conic is parameterised by polar angle: take the edge range from the two end points.
fn conic_edge(frame: Frame, p: f64, e: f64, p0: Vec3, p1: Vec3) -> G<(Curve, f64, f64)> {
    let mut c = Curve::Conic { frame, p, e };
    let (mut t0, mut t1) = (c.closest_param(p0), c.closest_param(p1));
    if t1 < t0 {
        c = c.reversed();
        t0 = c.closest_param(p0);
        t1 = c.closest_param(p1);
    }
    if !(t0.is_finite() && t1.is_finite() && t1 > t0) {
        return Err("an edge on a parabola or hyperbola has no extent".into());
    }
    Ok((c, t0, t1))
}

/// A curve whose parameter must stay as in the file (the profile of an extrusion or revolution).
fn profile_to_ck(c: &RCurve, xf: &M) -> G<Curve> {
    match c {
        RCurve::Parabola { .. } | RCurve::Hyperbola { .. } => Err("a parabola or hyperbola as the profile of a swept surface".into()),
        _ => curve_to_ck(c, xf, 0.0, 1.0).map(|x| x.0),
    }
}

// ------------------------------------------------------------------------------------------------ pcurves

/// A pcurve in the kernel's surface parameters (`(su * u, sv * v)`), or `None` when it cannot be mapped exactly.
pub fn curve2_to_ck(c: &RCurve2, m: SurfMap) -> G<Option<Curve2>> {
    Ok(match c {
        RCurve2::Line { o, d } => {
            if !(d[0] * d[0] + d[1] * d[1] > 0.0) {
                return Err("a pcurve line without a direction".into());
            }
            Some(Curve2::Line { o: Vec2::new(o[0] * m.su, o[1] * m.sv), d: Vec2::new(d[0] * m.su, d[1] * m.sv) })
        }
        RCurve2::Circle { c, x, y, r } => {
            if m.sv != 1.0 || !(*r > 0.0) {
                return Ok(None);
            }
            let ccw = x[0] * y[1] - x[1] * y[0] > 0.0;
            let (xx, ccw) = if m.su < 0.0 { ([-x[0], x[1]], !ccw) } else { ([x[0], x[1]], ccw) };
            let l = (xx[0] * xx[0] + xx[1] * xx[1]).sqrt();
            Some(Curve2::Circle { c: Vec2::new(c[0] * m.su, c[1]), x: Vec2::new(xx[0] / l, xx[1] / l), r: *r, ccw })
        }
        RCurve2::Ellipse { c, x, y, major, minor } => {
            if m.sv != 1.0 || !(*major > 0.0 && *minor > 0.0) {
                return Ok(None);
            }
            let ccw = x[0] * y[1] - x[1] * y[0] > 0.0;
            let (xx, ccw) = if m.su < 0.0 { ([-x[0], x[1]], !ccw) } else { ([x[0], x[1]], ccw) };
            let l = (xx[0] * xx[0] + xx[1] * xx[1]).sqrt();
            Some(Curve2::Ellipse { c: Vec2::new(c[0] * m.su, c[1]), x: Vec2::new(xx[0] / l, xx[1] / l), a: *major, b: *minor, ccw })
        }
        RCurve2::Spline { deg, periodic, poles, w, knots, mults } => Some(Curve2::BSpline(spline2(*deg, *periodic, poles, w, knots, mults, m.su, m.sv)?)),
        RCurve2::Parabola { .. } | RCurve2::Hyperbola { .. } | RCurve2::Unsupported(_) => None,
    })
}

/// A point of a file pcurve that has no kernel counterpart (a 2D parabola or hyperbola), in the kernel's parameters.
pub fn conic2_eval(c: &RCurve2, t: f64, m: SurfMap) -> Option<Vec2> {
    let (c0, x, y, u, v) = match c {
        RCurve2::Parabola { c, x, y, f } if *f > 0.0 => (c, x, y, t * t / (4.0 * f), t),
        RCurve2::Hyperbola { c, x, y, major, minor } if *major > 0.0 && *minor > 0.0 => (c, x, y, major * t.cosh(), minor * t.sinh()),
        _ => return None,
    };
    let p = [c0[0] + u * x[0] + v * y[0], c0[1] + u * x[1] + v * y[1]];
    Some(Vec2::new(p[0] * m.su, p[1] * m.sv))
}

/// The file's parameter of a point of a 3D parabola or hyperbola (given by its world frame): what the file's pcurves are
/// parameterised by, where the kernel's conics use the polar angle.
#[derive(Debug, Clone, Copy)]
pub struct ConicParam {
    pub o: Vec3,
    pub y: Vec3,
    /// Some(b) for a hyperbola (semi imaginary axis), None for a parabola.
    pub hyperbola_b: Option<f64>,
}

impl ConicParam {
    pub fn t_of(&self, p: Vec3) -> f64 {
        let s = (p - self.o).dot(self.y);
        match self.hyperbola_b {
            Some(b) => (s / b).asinh(),
            None => s,
        }
    }
}

/// The parameter map of a 3D curve of the file when the kernel's differs (parabola, hyperbola).
pub fn conic_param(c: &RCurve, xf: &M) -> Option<ConicParam> {
    match c {
        RCurve::Parabola { a, .. } => {
            let (o, _x, y) = conic_frame(a, xf);
            Some(ConicParam { o, y, hyperbola_b: None })
        }
        RCurve::Hyperbola { a, minor, .. } => {
            let (o, _x, y) = conic_frame(a, xf);
            Some(ConicParam { o, y, hyperbola_b: Some(*minor) })
        }
        _ => None,
    }
}

// ------------------------------------------------------------------------------------------------ surfaces

fn placed(a: &Ax3, xf: &M) -> (Vec3, Vec3, Vec3, Vec3, bool) {
    let o = pt(xf, a.o);
    let n = dir(xf, a.n).normalize();
    let x = dir(xf, a.x).normalize();
    let y = dir(xf, a.y).normalize();
    let direct = x.cross(y).dot(n) > 0.0;
    (o, n, x, y, direct)
}

fn spline_surface(s: &RSurface, xf: &M, shift: (Option<usize>, Option<usize>)) -> G<Surface> {
    let RSurface::Spline { deg_u, deg_v, per_u, per_v, nu, nv, poles, w, ku, mu, kv, mv } = s else { return Err("not a spline surface".into()) };
    let (mut nu, mut nv) = (*nu, *nv);
    if poles.len() != nu * nv {
        return Err("the control net does not match its size".into());
    }
    if let Some(w) = w {
        if w.len() != poles.len() {
            return Err("weights do not match the control net".into());
        }
    }
    let mut h: Vec<Vec<f64>> = poles
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let wi = w.as_ref().map_or(1.0, |w| w[i]);
            let q = apply_pt(xf, *p);
            vec![q[0] * wi, q[1] * wi, q[2] * wi, wi]
        })
        .collect();
    let (mut kuf, mut kvf) = (flat(ku, mu)?, flat(kv, mv)?);
    if *per_u {
        // every column (fixed v) is a periodic curve in u
        let mut cols: Vec<Vec<Vec<f64>>> = vec![];
        let mut kk = vec![];
        for j in 0..nv {
            let col: Vec<Vec<f64>> = (0..nu).map(|i| h[i * nv + j].clone()).collect();
            let (k2, c2) = unwrap_periodic(*deg_u, ku, mu, col, shift.0)?;
            kk = k2;
            cols.push(c2);
        }
        nu = cols[0].len();
        kuf = kk;
        h = (0..nu).flat_map(|i| (0..nv).map(|j| (i, j)).collect::<Vec<_>>()).map(|(i, j)| cols[j][i].clone()).collect();
    }
    if *per_v {
        let mut rows: Vec<Vec<Vec<f64>>> = vec![];
        let mut kk = vec![];
        for i in 0..nu {
            let row: Vec<Vec<f64>> = (0..nv).map(|j| h[i * nv + j].clone()).collect();
            let (k2, r2) = unwrap_periodic(*deg_v, kv, mv, row, shift.1)?;
            kk = k2;
            rows.push(r2);
        }
        nv = rows[0].len();
        kvf = kk;
        h = rows.into_iter().flatten().collect();
    }
    let (pts, wt) = dehomog3(&h, w.is_some())?;
    BSplineSurface::new(*deg_u, *deg_v, kuf, kvf, nu, nv, pts, wt).map(|b| Surface::BSpline(Box::new(b))).map_err(|e| format!("invalid B-spline surface: {e}"))
}

/// A file surface in world coordinates, with how its parameters map to the kernel's.
pub fn surface_to_ck(s: &RSurface, xf: &M) -> G<(Surface, SurfMap)> {
    surface_to_ck_shift(s, xf, (None, None))
}

/// How many pole shifts a periodic spline surface has to try in each direction (`None` for a direction that is not periodic).
pub fn surface_shift_counts(s: &RSurface) -> (Option<usize>, Option<usize>) {
    match s {
        RSurface::Spline { per_u, per_v, nu, nv, .. } => (per_u.then_some(*nu), per_v.then_some(*nv)),
        RSurface::Offset { base, .. } => surface_shift_counts(base),
        _ => (None, None),
    }
}

/// [`surface_to_ck`] with the pole shifts of a periodic spline surface given (see `unwrap_periodic`).
pub fn surface_to_ck_shift(s: &RSurface, xf: &M, shift: (Option<usize>, Option<usize>)) -> G<(Surface, SurfMap)> {
    match s {
        RSurface::Plane(a) => {
            let (o, _n, x, y, _) = placed(a, xf);
            Ok((Surface::Plane { frame: Frame { o, x, y, z: x.cross(y) } }, SurfMap::SAME))
        }
        RSurface::Cylinder(a, r) => {
            let (o, n, x, _y, direct) = placed(a, xf);
            if !(*r > 0.0) {
                return Err("a cylinder without a radius".into());
            }
            Ok((Surface::Cylinder { frame: frame_from(o, n, x), r: *r }, SurfMap { su: if direct { 1.0 } else { -1.0 }, sv: 1.0 }))
        }
        RSurface::Cone(a, r, sa) => {
            let (o, n, x, _y, direct) = placed(a, xf);
            if !(r.is_finite() && *r >= 0.0 && sa.abs() > 1e-12 && sa.abs() < std::f64::consts::FRAC_PI_2) {
                return Err("a cone with an invalid radius or semi angle".into());
            }
            Ok((Surface::Cone { frame: frame_from(o, n, x), r: *r, semi_angle: *sa }, SurfMap { su: if direct { 1.0 } else { -1.0 }, sv: sa.cos() }))
        }
        RSurface::Sphere(a, r) => {
            let (o, n, x, _y, direct) = placed(a, xf);
            if !(*r > 0.0) {
                return Err("a sphere without a radius".into());
            }
            Ok((Surface::Sphere { frame: frame_from(o, n, x), r: *r }, SurfMap { su: if direct { 1.0 } else { -1.0 }, sv: 1.0 }))
        }
        RSurface::Torus(a, big, small) => {
            let (o, n, x, _y, direct) = placed(a, xf);
            if !(*big > 1e-12 && *small > 1e-12) {
                return Err("a torus without radii".into());
            }
            Ok((Surface::Torus { frame: frame_from(o, n, x), major: *big, minor: *small }, SurfMap { su: if direct { 1.0 } else { -1.0 }, sv: 1.0 }))
        }
        RSurface::Extrusion { dir: d, curve } => {
            let p = profile_to_ck(curve, xf)?;
            let dd = dir(xf, *d).normalize();
            Ok((Surface::Extrusion { profile: Box::new(p), dir: dd }, SurfMap::SAME))
        }
        RSurface::Revolution { o, dir: d, curve } => {
            let p = profile_to_ck(curve, xf)?;
            Ok((Surface::Revolution { profile: Box::new(p), axis_o: pt(xf, *o), axis: dir(xf, *d).normalize() }, SurfMap::SAME))
        }
        RSurface::Spline { .. } => Ok((spline_surface(s, xf, shift)?, SurfMap::SAME)),
        RSurface::Offset { dist, base } => {
            let (b, m) = surface_to_ck_shift(base, xf, shift)?;
            if !m.is_same() {
                return Err("an offset of a cone or of a left-handed surface".into());
            }
            if !dist.is_finite() {
                return Err("an offset surface without a distance".into());
            }
            Ok((Surface::Offset { base: Box::new(b), dist: *dist }, m))
        }
        RSurface::Unsupported(s) => Err(s.clone()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn periodic_quadratic_circle_of_four_poles_unwraps_to_a_clamped_spline() {
        // uniform periodic degree-2 B-spline through the corners of a square of poles: the curve closes
        let poles = vec![vec![1.0, 0.0, 0.0, 1.0], vec![0.0, 1.0, 0.0, 1.0], vec![-1.0, 0.0, 0.0, 1.0], vec![0.0, -1.0, 0.0, 1.0]];
        let (k, p) = unwrap_periodic(2, &[0.0, 1.0, 2.0, 3.0, 4.0], &[1, 1, 1, 1, 1], poles, None).unwrap();
        assert_eq!(k.len(), p.len() + 3);
        let pts: Vec<Vec3> = p.iter().map(|r| Vec3::new(r[0], r[1], r[2])).collect();
        let c = BSplineCurve::new(2, k, pts).unwrap();
        let (a, b) = c.domain();
        assert!((a - 0.0).abs() < 1e-12 && (b - 4.0).abs() < 1e-12);
        // closed
        assert!(c.eval(a).dist(c.eval(b)) < 1e-9);
    }
}
