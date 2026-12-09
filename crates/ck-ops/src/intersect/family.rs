//! Cylinder against cylinder or sphere where the surfaces touch: the branches in closed form.
//!
// Adapted from springrep v2.2.1 (04ec834), src/boolean/ssi/sweep.rs.
// Copyright (c) 2026 Springcraft, Inc. MIT OR Apache-2.0 (used here under MIT).
// Changes: types mapped onto ck-core / ck-geom (Vec3, Frame, Surface), the intersection curves are fitted
// with our cubic B-spline interpolation (uniform parameter, refined by doubling until the spline holds a
// hundredth of the tolerance against the closed form), only the cylinder-generator families are kept
// (the torus meridian families are not lifted), and the solver answers only when the surfaces touch at
// a node (two branches crossing where both are tangent: Viviani's curve, a small tube tangent to a big
// one), because the plain marcher is right everywhere else and traces badly through a node.
//
//! A cylinder's generators each meet a second cylinder, or a sphere, in at most two points. Written
//! with `c = cos θ` for the generator at angle `θ`, the member's margin (how far its nearest point
//! lies inside the other surface, and how far its farthest point lies outside it, each monotone in
//! `c`) has one maximum over `c`, so the contact is decided from the margin at that maximum and at
//! `c = +-1`. A margin within the tolerance of zero at `c = +-1` is a node: the two branches cross on
//! the touching point, and here both end exactly on it (the fits are bent by the chord the margin
//! leaves). The branches are evaluated along the family, never traced, so a node is a vertex they
//! share.

use super::ss::SsCurve;
use ck_geom::curve::Curve;
use ck_geom::fit::{interpolate, Param};
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec3};
use std::f64::consts::{PI, TAU};

trait Family {
    /// The member's two margins at `c = cos θ`, each monotone in `c`; it meets the other surface where
    /// both are at least zero. An unused margin is `+inf`.
    fn margins(&self, c: f64) -> [f64; 2];
    /// The member's meetings with the other surface at `θ`: `mid +- dir * sqrt(h2)`, `h2` negative where it misses.
    fn chord(&self, theta: f64) -> (Vec3, Vec3, f64);
}

fn margin(f: &dyn Family, c: f64) -> f64 {
    let [m1, m2] = f.margins(c);
    m1.min(m2)
}

fn bisect(f: &dyn Fn(f64) -> f64, mut lo: f64, mut hi: f64) -> f64 {
    let mut flo = f(lo);
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        let fm = f(mid);
        if (fm > 0.0) == (flo > 0.0) {
            lo = mid;
            flo = fm;
        } else {
            hi = mid;
        }
        if hi - lo < 1e-15 {
            break;
        }
    }
    0.5 * (lo + hi)
}

/// The `c` in [-1, 1] where the margin is largest: where its two monotone parts cross when they run opposite
/// ways, otherwise at an end.
fn peak(f: &dyn Family) -> f64 {
    let ([a0, b0], [a1, b1]) = (f.margins(-1.0), f.margins(1.0));
    let (da, db) = (a1 - a0, b1 - b0);
    let finite = a0.is_finite() && b0.is_finite();
    if finite && (da > 0.0) != (db > 0.0) && ((a0 - b0) > 0.0) != ((a1 - b1) > 0.0) {
        return bisect(
            &|c| {
                let [a, b] = f.margins(c);
                a - b
            },
            -1.0,
            1.0,
        );
    }
    if margin(f, 1.0) >= margin(f, -1.0) {
        1.0
    } else {
        -1.0
    }
}

#[derive(Clone, Copy, Debug)]
enum End {
    /// The two meetings join smoothly: the member turns tangent to the other surface there.
    Turn,
    /// The two branches cross where the surfaces touch; `h2` is the chord there, taken out along the arc so
    /// that both branches end exactly on the touching point.
    Node(f64),
    /// A cut in the middle of an arc whose ends are one node, so neither branch starts and ends on one point;
    /// the chord correction there is `h2`.
    Split(f64),
}

fn snap(m: f64, tol: f64) -> i8 {
    if m > tol {
        1
    } else if m < -tol {
        -1
    } else {
        0
    }
}

/// [`snap`] for a node at θ = 0 or π, where two branches are bent to end on one point: the bend takes the node's
/// margin out of their chords, which moves their points off the other surface by up to the margin, and their fit
/// holds a hundredth of the tolerance on top of that. So a node's margin is within half the tolerance; past it the
/// members miss or cross there, by the margin's sign.
fn node_snap(m: f64, tol: f64) -> i8 {
    match snap(m, tol) {
        0 if m > 0.5 * tol => 1,
        0 if m < -0.5 * tol => -1,
        s => s,
    }
}

fn at(f: &dyn Family, theta: f64, sheet: f64, corr: f64) -> Vec3 {
    let (mid, dir, h2) = f.chord(theta);
    if sheet == 0.0 {
        return mid;
    }
    mid + dir * (sheet * (h2 - corr).max(0.0).sqrt())
}

/// The meeting point at `θ` with the squared half chords `corrs` of the arc's nodes taken out where the chord is
/// as short as theirs, and less in proportion as it grows.
fn at_closed(f: &dyn Family, theta: f64, sheet: f64, corrs: [f64; 2]) -> Vec3 {
    let h2 = f.chord(theta).2;
    let corr = corrs.iter().map(|&c| if h2 > c { c * (c / h2) } else { c }).fold(0.0, f64::max);
    at(f, theta, sheet, corr)
}

struct Out<'a> {
    curves: Vec<SsCurve>,
    surfaces: (&'a Surface, &'a Surface),
    tol: f64,
}

/// The distance of `p` from a surface, by the closed forms of the two surfaces this module handles.
fn off(s: &Surface, p: Vec3) -> f64 {
    match s {
        Surface::Cylinder { frame, r } => ((p - frame.o).reject(frame.z)).len() - r,
        Surface::Sphere { frame, r } => (p - frame.o).len() - r,
        _ => 0.0,
    }
}

impl Out<'_> {
    /// Fit `sample` over `s` in [0, 1] by a cubic interpolating spline with a uniform parameter, doubling the number of
    /// data points until the spline's mid-span points agree with the closed form to a hundredth of the tolerance.
    fn fit(&mut self, sample: &dyn Fn(f64) -> Vec3) -> Option<()> {
        let mut n = 32usize;
        let mut best = None;
        for _ in 0..6 {
            let pts: Vec<Vec3> = (0..=n).map(|k| sample(k as f64 / n as f64)).collect();
            let bs = interpolate(&pts, 3, Param::Uniform).ok()?;
            let (lo, hi) = (bs.knots[0], *bs.knots.last()?);
            let worst = (0..n)
                .map(|k| {
                    let s = (k as f64 + 0.5) / n as f64;
                    bs.eval(lo + (hi - lo) * s).dist(sample(s))
                })
                .fold(0.0, f64::max);
            best = Some((pts, bs, worst));
            if worst <= 1e-2 * self.tol {
                break;
            }
            n *= 2;
        }
        let (pts, bs, worst) = best?;
        // the fit must also lie on both surfaces: a closed form that does not (a margin the bend moved) is refused
        let (a, b) = self.surfaces;
        let dev = pts.iter().map(|&p| off(a, p).abs().max(off(b, p).abs())).fold(0.0, f64::max);
        if worst > self.tol || dev > 2.0 * self.tol {
            return None;
        }
        self.curves.push(SsCurve::Fitted { pts, curve: Curve::BSpline(bs), closed: false });
        Some(())
    }

    /// The branches over the arc `θ` in [t0, t1].
    fn arc(&mut self, f: &dyn Family, (t0, t1): (f64, f64), (k0, k1): (End, End)) -> Option<()> {
        if let (End::Node(h0), End::Node(_)) = (k0, k1) {
            if t1 - t0 > 1.5 * PI {
                let m = 0.5 * (t0 + t1);
                self.arc(f, (t0, m), (k0, End::Split(h0)))?;
                return self.arc(f, (m, t1), (End::Split(h0), k1));
            }
        }
        let corr = |k: End| match k {
            End::Node(h2) | End::Split(h2) => h2,
            End::Turn => 0.0,
        };
        let (c0, c1) = (corr(k0), corr(k1));
        let theta = |s: f64| match (k0, k1) {
            (End::Turn, _) => t0 + (t1 - t0) * (1.0 - (0.5 * PI * s).cos()),
            (_, End::Turn) => t0 + (t1 - t0) * (0.5 * PI * s).sin(),
            _ => t0 + (t1 - t0) * s,
        };
        for sheet in [1.0, -1.0] {
            self.fit(&|s| at_closed(f, theta(s), sheet, [c0, c1]))?;
        }
        Some(())
    }
}

/// The branches of the pair when its surfaces touch at a node, `None` when they do not (or the family cannot decide).
fn solve(f: &dyn Family, a: &Surface, b: &Surface, tol: f64) -> Option<Vec<SsCurve>> {
    let c_peak = peak(f);
    if snap(margin(f, c_peak), tol) < 1 {
        // a member that does not enter the other surface, or only touches it at one point: not a node
        return None;
    }
    let end = |e: f64| -> Option<(f64, End)> {
        match node_snap(margin(f, e), tol) {
            1 => None,
            0 => Some((e, End::Node(f.chord(if e > 0.0 { 0.0 } else { PI }).2))),
            _ => Some((bisect(&|c| margin(f, c), e.min(c_peak), e.max(c_peak)), End::Turn)),
        }
    };
    let (lo, hi) = (end(-1.0), end(1.0));
    let is_node = |e: &Option<(f64, End)>| matches!(e, Some((_, End::Node(_))));
    if !is_node(&lo) && !is_node(&hi) {
        return None;
    }
    let mut out = Out { curves: vec![], surfaces: (a, b), tol };
    match (lo, hi) {
        (None, None) => return None,
        (Some((lo, kl)), None) => {
            let t = lo.acos();
            out.arc(f, (-t, t), (kl, kl))?;
        }
        (None, Some((hi, kh))) => {
            let t = hi.acos();
            out.arc(f, (t, TAU - t), (kh, kh))?;
        }
        (Some((lo, kl)), Some((hi, kh))) => {
            let (tl, th) = (lo.acos(), hi.acos());
            out.arc(f, (th, tl), (kh, kl))?;
            out.arc(f, (-tl, -th), (kl, kh))?;
        }
    }
    Some(out.curves)
}

/// Two unit vectors square to each other and to `z`, the first along `x` where it has a part square to `z`.
fn basis(z: Vec3, x: Vec3) -> (Vec3, Vec3) {
    let e1 = (x - z * x.dot(z)).try_normalize().unwrap_or_else(|| z.any_perp());
    (e1, z.cross(e1))
}

/// A cylinder's generators against a cylinder whose axis is not parallel to them.
struct GeneratorsCylinder {
    origin: Vec3,
    axis: Vec3,
    radius: f64,
    e1: Vec3,
    e2: Vec3,
    other: (Frame, f64),
    /// The axes' signed distance along `e1`, their common normal.
    delta: f64,
}

impl Family for GeneratorsCylinder {
    fn margins(&self, c: f64) -> [f64; 2] {
        let s = self.delta + self.radius * c;
        [self.other.1 - s, self.other.1 + s]
    }

    fn chord(&self, theta: f64) -> (Vec3, Vec3, f64) {
        let a1 = self.other.0.z;
        let base = self.origin + (self.e1 * theta.cos() + self.e2 * theta.sin()) * self.radius;
        let w = base - self.other.0.o;
        let g = w - a1 * w.dot(a1);
        let h = self.axis - a1 * self.axis.dot(a1);
        let hh = h.len2();
        let t0 = -g.dot(h) / hh;
        let d = (self.delta + self.radius * theta.cos()).abs();
        let r = self.other.1;
        (base + self.axis * t0, self.axis, (r - d) * (r + d) / hh)
    }
}

/// A cylinder's generators against a sphere whose centre is off the axis.
struct GeneratorsSphere {
    origin: Vec3,
    axis: Vec3,
    radius: f64,
    e1: Vec3,
    e2: Vec3,
    centre: Vec3,
    big: f64,
    /// The centre's distance from the axis, along `e1`.
    sigma: f64,
}

impl Family for GeneratorsSphere {
    fn margins(&self, c: f64) -> [f64; 2] {
        let (s, r) = (self.sigma, self.radius);
        let d2 = s * s + r * r + 2.0 * s * r * c;
        [self.big - d2.max(0.0).sqrt(), f64::INFINITY]
    }

    fn chord(&self, theta: f64) -> (Vec3, Vec3, f64) {
        let base = self.origin + (self.e1 * theta.cos() + self.e2 * theta.sin()) * self.radius;
        let w = base - self.centre;
        let t0 = -w.dot(self.axis);
        let foot = base + self.axis * t0;
        let d = foot.dist(self.centre);
        (foot, self.axis, (self.big - d) * (self.big + d))
    }
}

/// Two cylinders with axes that are not near parallel, meeting at a node: the branches, else `None`.
pub fn cylinder_cylinder(a: (&Frame, f64), b: (&Frame, f64), sa: &Surface, sb: &Surface, tol: f64) -> Option<Vec<SsCurve>> {
    // The smaller one sweeps: its generators cross the other's axis at the steeper angle.
    let (sweep, other) = if a.1 <= b.1 { (a, b) } else { (b, a) };
    let n = other.0.z.cross(sweep.0.z);
    // loops of metres for axes a hair off parallel: the marcher, which keeps to the region, takes those
    if n.len() < 0.05 {
        return None;
    }
    let n = n.normalize();
    let mut delta = (sweep.0.o - other.0.o).dot(n);
    let n = if delta < 0.0 {
        delta = -delta;
        -n
    } else {
        n
    };
    let (e1, e2) = basis(sweep.0.z, n);
    let f = GeneratorsCylinder { origin: sweep.0.o, axis: sweep.0.z, radius: sweep.1, e1, e2, other: (*other.0, other.1), delta };
    solve(&f, sa, sb, tol)
}

/// A cylinder and a sphere whose centre is off the axis, meeting at a node: the branches, else `None`.
pub fn cylinder_sphere(c: (&Frame, f64), s: (&Frame, f64), sa: &Surface, sb: &Surface, tol: f64) -> Option<Vec<SsCurve>> {
    let w = s.0.o - c.0.o;
    let q = w - c.0.z * w.dot(c.0.z);
    let sigma = q.len();
    if sigma <= tol {
        return None;
    }
    let (e1, e2) = basis(c.0.z, -q);
    let f = GeneratorsSphere { origin: c.0.o, axis: c.0.z, radius: c.1, e1, e2, centre: s.0.o, big: s.1, sigma };
    solve(&f, sa, sb, tol)
}
