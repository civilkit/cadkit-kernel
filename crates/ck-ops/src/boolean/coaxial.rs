//! Booleans of two solids of revolution about one axis, done on their meridian profiles.
//!
//! When every face of both operands is a whole turn about one common axis (planes square to it, and cylinders,
//! cones, spheres and tori about it), each operand is the revolution of a region of the half plane (radius `rho`
//! >= 0, height `z` along the axis) and so is the result: the boolean of the two regions, revolved. In the half
//! plane the boundaries are straight segments and circular arcs whose crossings have closed forms, so a remnant
//! thinner than the general boolean's welding band (a cylinder 2e-5 inside a cone's base, a sphere 2e-5 short of a
//! torus's outer equator, a bore 0.01 inside a ball) comes out as the exact solid.
//!
//! It is a fallback: the feature layer calls it only after the general boolean refused (or came back empty or
//! outside its volume bounds), so every result that builds today is unchanged. Nothing is returned unless checks
//! independent of the construction agree:
//! - each operand's region, revolved by Pappus, has the operand's own volume (the 3D integrator);
//! - the result's volume (3D integrator) is the Pappus volume of the result region, inside the bounds the operands'
//!   volumes allow;
//! - a point inside every piece of the result region lies, in 3D, inside A and outside B for a cut (inside either for a
//!   union, inside both for an intersection), and for a cut a point inside every piece of A that was dropped lies in B;
//! - the result validates clean, strictly, and its display mesh is watertight (the validate request's checks).
//!
//! Faces keep the names of the faces they come from (a face cut into several pieces gets the usual `~k` from the
//! caller); a piece along the axis makes no face.

use super::Op;
use crate::contain::{Containment, Loc};
use ck_geom::curve::Curve;
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::{Body, FaceId, FaceName, Role};
use ck_topo::make::{Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::f64::consts::{FRAC_PI_2, TAU};

#[derive(Clone, Copy, Debug)]
struct Axis {
    o: Vec3,
    d: Vec3,
}

impl Axis {
    fn z(&self, p: Vec3) -> f64 {
        (p - self.o).dot(self.d)
    }
    fn radial(&self, p: Vec3) -> Vec3 {
        let q = p - self.o;
        q - self.d * q.dot(self.d)
    }
    fn to2(&self, p: Vec3) -> Vec2 {
        Vec2::new(self.radial(p).len(), self.z(p))
    }
}

/// A boundary piece in the half plane: a segment, or an arc about `c` of radius `r` run counter-clockwise (`ccw`) or
/// clockwise from its start to its end.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Geo {
    Line,
    Arc { c: Vec2, r: f64, ccw: bool },
}

#[derive(Clone, Copy, Debug)]
struct Piece {
    a: usize,
    b: usize,
    geo: Geo,
    /// the face it bounds (an index into the names), `None` along the axis
    src: Option<usize>,
}

/// Points of the half plane, merged within `tol`; a point within `tol` of the axis is put on it.
struct Pool {
    pts: Vec<Vec2>,
    tol: f64,
}

impl Pool {
    fn id(&mut self, p: Vec2) -> usize {
        let p = if p.x.abs() <= self.tol { Vec2::new(0.0, p.y) } else { p };
        if let Some(i) = self.pts.iter().position(|q| q.dist(p) <= self.tol) {
            return i;
        }
        self.pts.push(p);
        self.pts.len() - 1
    }
}

fn ang(c: Vec2, p: Vec2) -> f64 {
    (p.y - c.y).atan2(p.x - c.x)
}

fn wrap(a: f64) -> f64 {
    a.rem_euclid(TAU)
}

impl Piece {
    fn pa(&self, pool: &Pool) -> Vec2 {
        pool.pts[self.a]
    }
    fn pb(&self, pool: &Pool) -> Vec2 {
        pool.pts[self.b]
    }
    /// The arc's start angle and its sweep (> 0, a full turn when it closes on itself).
    fn arc_span(&self, pool: &Pool) -> (f64, f64) {
        let Geo::Arc { c, ccw, .. } = self.geo else { return (0.0, 0.0) };
        let (t0, t1) = (ang(c, self.pa(pool)), ang(c, self.pb(pool)));
        let s = if self.a == self.b {
            TAU
        } else if ccw {
            wrap(t1 - t0)
        } else {
            wrap(t0 - t1)
        };
        (t0, if s <= 0.0 { TAU } else { s })
    }
    /// The point at the fraction `f` of the way along.
    fn at(&self, pool: &Pool, f: f64) -> Vec2 {
        match self.geo {
            Geo::Line => self.pa(pool).lerp(self.pb(pool), f),
            Geo::Arc { c, r, ccw } => {
                let (t0, s) = self.arc_span(pool);
                let t = if ccw { t0 + f * s } else { t0 - f * s };
                c + Vec2::new(t.cos(), t.sin()) * r
            }
        }
    }
    /// Unit tangent (in the direction of travel) at the fraction `f`.
    fn tangent(&self, pool: &Pool, f: f64) -> Vec2 {
        match self.geo {
            Geo::Line => (self.pb(pool) - self.pa(pool)).normalize(),
            Geo::Arc { c, ccw, .. } => {
                let p = self.at(pool, f);
                let t = (p - c).perp().normalize();
                if ccw {
                    t
                } else {
                    -t
                }
            }
        }
    }
    /// The fraction along the piece of a point on it (None when it is not within the piece's span).
    fn frac(&self, pool: &Pool, p: Vec2, tol: f64) -> Option<f64> {
        match self.geo {
            Geo::Line => {
                let (a, b) = (self.pa(pool), self.pb(pool));
                let e = b - a;
                let l2 = e.len2();
                if !(l2 > 0.0) {
                    return None;
                }
                let f = (p - a).dot(e) / l2;
                let len = l2.sqrt();
                (f * len >= -tol && f * len <= len + tol).then_some(f.clamp(0.0, 1.0))
            }
            Geo::Arc { c, r, ccw } => {
                let (t0, s) = self.arc_span(pool);
                let t = ang(c, p);
                let rel = if ccw { wrap(t - t0) } else { wrap(t0 - t) };
                // the end of a closed arc is its start, at either end of the span
                if rel * r <= s * r + tol {
                    Some((rel / s).clamp(0.0, 1.0))
                } else if (TAU - rel) * r <= tol {
                    Some(0.0)
                } else {
                    None
                }
            }
        }
    }
    /// Distance from `p` to the piece.
    fn dist(&self, pool: &Pool, p: Vec2) -> f64 {
        let (a, b) = (self.pa(pool), self.pb(pool));
        match self.geo {
            Geo::Line => {
                let e = b - a;
                let l2 = e.len2();
                let f = if l2 > 0.0 { ((p - a).dot(e) / l2).clamp(0.0, 1.0) } else { 0.0 };
                p.dist(a.lerp(b, f))
            }
            Geo::Arc { c, r, .. } => match self.frac(pool, p, 0.0) {
                Some(_) => (p.dist(c) - r).abs(),
                None => p.dist(a).min(p.dist(b)),
            },
        }
    }
    fn reversed(&self) -> Piece {
        let geo = match self.geo {
            Geo::Arc { c, r, ccw } => Geo::Arc { c, r, ccw: !ccw },
            g => g,
        };
        Piece { a: self.b, b: self.a, geo, src: self.src }
    }
    fn length(&self, pool: &Pool) -> f64 {
        match self.geo {
            Geo::Line => self.pa(pool).dist(self.pb(pool)),
            Geo::Arc { r, .. } => r * self.arc_span(pool).1,
        }
    }
}

// ---- the region of an operand --------------------------------------------------------------------------------

/// The common axis of the two operands: every cylinder, cone and torus on one line, every sphere centred on it, every
/// plane square to it; any other surface, or no axis at all, is not this case.
fn common_axis(bodies: [&Body; 2], tol: f64) -> Option<Axis> {
    let mut axis: Option<Axis> = None;
    for b in bodies {
        for f in b.face_ids() {
            if let Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } | Surface::Torus { frame, .. } = &b.face(f).surface {
                let d = frame.z.try_normalize()?;
                match axis {
                    None => axis = Some(Axis { o: frame.o, d }),
                    Some(ax) => {
                        if ax.d.cross(d).len() > 1e-9 || ax.radial(frame.o).len() > tol {
                            return None;
                        }
                    }
                }
            }
        }
    }
    let ax = axis?;
    for b in bodies {
        for f in b.face_ids() {
            match &b.face(f).surface {
                Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Torus { .. } => {}
                Surface::Sphere { frame, .. } => {
                    if ax.radial(frame.o).len() > tol {
                        return None;
                    }
                }
                Surface::Plane { frame } => {
                    if frame.z.normalize().cross(ax.d).len() > 1e-9 {
                        return None;
                    }
                }
                _ => return None,
            }
        }
    }
    Some(ax)
}

/// Do the two bodies have the faces of solids of revolution about one common axis (the cheap test; the profiles are
/// worked out by [`coaxial`])?
pub fn shares_axis(a: &Body, b: &Body, tol: f64) -> bool {
    common_axis([a, b], tol).is_some()
}

/// The face's boundary circles about the axis (`(rho, z)` of each), or None when an edge of the face is neither such a
/// whole circle, nor a seam of the face, nor of no length.
fn face_circles(b: &Body, f: FaceId, ax: &Axis, tol: f64) -> Option<Vec<Vec2>> {
    let mut out = vec![];
    for e in b.face_edges(f) {
        let ed = b.edge(e);
        let uses = b.edge_coedges(e).iter().filter(|&&c| b.coedge_face(c) == f).count();
        if uses >= 2 {
            continue; // a seam
        }
        let (p, q) = (ed.curve.eval(ed.t0), ed.curve.eval(ed.t1));
        if p.dist(q) <= tol && ed.curve.length_between(ed.t0, ed.t1) <= tol {
            continue; // no length (a pole)
        }
        let Curve::Circle { frame, r } = &ed.curve else { return None };
        if frame.z.normalize().cross(ax.d).len() > 1e-9 || ax.radial(frame.o).len() > tol || ((ed.t1 - ed.t0) - TAU).abs() > 1e-9 {
            return None;
        }
        out.push(Vec2::new(*r, ax.z(frame.o)));
    }
    Some(out)
}

/// The generator of one face in the half plane, oriented with the solid on its left (outward normal on its right):
/// a piece, or a whole circle (a torus face with no boundary). Pieces are given by their end points and geometry.
enum Gen {
    Open { a: Vec2, b: Vec2, geo: Geo },
    Circle { c: Vec2, r: f64, ccw: bool },
}

/// A point of a whole-turn face and its outward normal, from the face's circles alone where they fix it (a plane annulus
/// or disc, a cylinder or cone band, a whole sphere or torus); `None` where a point of the face itself must decide (a
/// sphere cap, a torus band), and the generic interior point is used (it can miss a small face far from the origin).
fn analytic_point(b: &Body, f: FaceId, ax: &Axis, circles: &[Vec2], tol: f64) -> Option<(Vec3, Vec3)> {
    let x0 = ck_geom::any_perp(ax.d).try_normalize()?;
    let at = |rho: f64, z: f64| ax.o + ax.d * z + x0 * rho;
    let zs = {
        let mut zs: Vec<f64> = vec![];
        for c in circles {
            if !zs.iter().any(|z| (z - c.y).abs() <= tol) {
                zs.push(c.y);
            }
        }
        zs.sort_by(f64::total_cmp);
        zs
    };
    let p = match &b.face(f).surface {
        Surface::Plane { frame } => {
            let z = ax.z(frame.o);
            let (lo, hi) = match circles.len() {
                1 => (0.0, circles[0].x),
                2 => (circles[0].x.min(circles[1].x), circles[0].x.max(circles[1].x)),
                _ => return None,
            };
            at(0.5 * (lo + hi), z)
        }
        Surface::Cylinder { r, .. } => {
            if zs.len() != 2 {
                return None;
            }
            at(*r, 0.5 * (zs[0] + zs[1]))
        }
        Surface::Cone { frame, r, semi_angle } => {
            let s = frame.z.normalize().dot(ax.d);
            let (z0, k) = (ax.z(frame.o), semi_angle.tan());
            if !(k.abs() > 1e-12) {
                return None;
            }
            let rho = |z: f64| r + (z - z0) * s * k;
            let (za, zb) = match zs.len() {
                2 => (zs[0], zs[1]),
                1 => (zs[0], z0 - r / (s * k)),
                _ => return None,
            };
            let zm = 0.5 * (za + zb);
            at(rho(zm), zm)
        }
        Surface::Sphere { frame, r } if circles.is_empty() => at(*r, ax.z(frame.o)),
        Surface::Torus { frame, major, minor } if circles.is_empty() => at(major + minor, ax.z(frame.o)),
        _ => return None,
    };
    let (u, v) = b.face(f).surface.closest_param(p);
    let q = b.face(f).surface.eval(u, v);
    if !(q.dist(p) <= tol) {
        return None;
    }
    Some((p, b.outward_normal(f, u, v)))
}

fn generator(b: &Body, f: FaceId, ax: &Axis, tol: f64) -> Option<Gen> {
    let circles = face_circles(b, f, ax, tol)?;
    let (p, n) = analytic_point(b, f, ax, &circles, tol).or_else(|| crate::draft::interior_point(b, f, tol))?;
    let p2 = ax.to2(p);
    let rhat = ax.radial(p).try_normalize();
    let n2 = Vec2::new(rhat.map_or(0.0, |r| n.dot(r)), n.dot(ax.d));
    // orient a piece so that its right normal (t.y, -t.x) points along the outward normal at the face's point
    let orient = |a: Vec2, bb: Vec2, geo: Geo, t: Vec2| -> Gen {
        if Vec2::new(t.y, -t.x).dot(n2) >= 0.0 {
            Gen::Open { a, b: bb, geo }
        } else {
            let geo = match geo {
                Geo::Arc { c, r, ccw } => Geo::Arc { c, r, ccw: !ccw },
                g => g,
            };
            Gen::Open { a: bb, b: a, geo }
        }
    };
    let heights = |cs: &[Vec2]| -> Vec<f64> {
        let mut zs: Vec<f64> = vec![];
        for c in cs {
            if !zs.iter().any(|z| (z - c.y).abs() <= tol) {
                zs.push(c.y);
            }
        }
        zs.sort_by(f64::total_cmp);
        zs
    };
    match &b.face(f).surface {
        Surface::Plane { frame } => {
            let z = ax.z(frame.o);
            let mut rs: Vec<f64> = vec![];
            for c in &circles {
                if (c.y - z).abs() > tol {
                    return None;
                }
                if !rs.iter().any(|r| (r - c.x).abs() <= tol) {
                    rs.push(c.x);
                }
            }
            rs.sort_by(f64::total_cmp);
            let (lo, hi) = match rs.len() {
                1 => (0.0, rs[0]),
                2 => (rs[0], rs[1]),
                _ => return None,
            };
            if !(p2.x >= lo - tol && p2.x <= hi + tol) {
                return None;
            }
            let (a, bb) = (Vec2::new(lo, z), Vec2::new(hi, z));
            Some(orient(a, bb, Geo::Line, Vec2::new(1.0, 0.0)))
        }
        Surface::Cylinder { r, .. } => {
            let zs = heights(&circles);
            if zs.len() != 2 || circles.iter().any(|c| (c.x - r).abs() > tol) {
                return None;
            }
            let (a, bb) = (Vec2::new(*r, zs[0]), Vec2::new(*r, zs[1]));
            Some(orient(a, bb, Geo::Line, Vec2::new(0.0, 1.0)))
        }
        Surface::Cone { frame, r, semi_angle } => {
            // radius r + v tan along the cone's own z (= +-d)
            let s = frame.z.normalize().dot(ax.d);
            let z0 = ax.z(frame.o);
            let k = semi_angle.tan();
            let rho = |z: f64| r + (z - z0) * s * k;
            let zs = heights(&circles);
            if circles.iter().any(|c| (c.x - rho(c.y)).abs() > tol) || !(k.abs() > 1e-12) {
                return None;
            }
            let (za, zb) = match zs.len() {
                2 => (zs[0], zs[1]),
                1 => {
                    // the other end is the apex
                    let zap = z0 - r / (s * k);
                    (zs[0].min(zap), zs[0].max(zap))
                }
                _ => return None,
            };
            if !(p2.y >= za - tol && p2.y <= zb + tol) || rho(za) < -tol || rho(zb) < -tol {
                return None;
            }
            let (a, bb) = (Vec2::new(rho(za).max(0.0), za), Vec2::new(rho(zb).max(0.0), zb));
            Some(orient(a, bb, Geo::Line, bb - a))
        }
        Surface::Sphere { frame, r } => {
            let zc = ax.z(frame.o);
            let c = Vec2::new(0.0, zc);
            let phi = |z: f64| ((z - zc) / r).clamp(-1.0, 1.0).asin();
            let zs = heights(&circles);
            let pm = phi(p2.y);
            let (lo, hi) = match zs.len() {
                0 => (-FRAC_PI_2, FRAC_PI_2),
                1 => {
                    let q = phi(zs[0]);
                    if pm > q {
                        (q, FRAC_PI_2)
                    } else {
                        (-FRAC_PI_2, q)
                    }
                }
                2 => (phi(zs[0]), phi(zs[1])),
                _ => return None,
            };
            if !(pm >= lo - 1e-9 && pm <= hi + 1e-9) {
                return None;
            }
            let pt = |t: f64| c + Vec2::new(t.cos(), t.sin()) * *r;
            let tm = 0.5 * (lo + hi);
            Some(orient(pt(lo), pt(hi), Geo::Arc { c, r: *r, ccw: true }, Vec2::new(-tm.sin(), tm.cos())))
        }
        Surface::Torus { frame, major, minor } => {
            let c = Vec2::new(*major, ax.z(frame.o));
            let th = |q: Vec2| ang(c, q);
            let tm = th(p2);
            let ccw_out = Vec2::new(tm.cos(), tm.sin()).dot(n2) >= 0.0;
            let mut ts: Vec<f64> = vec![];
            for q in &circles {
                if (q.dist(c) - minor).abs() > tol {
                    return None;
                }
                let t = th(*q);
                if !ts.iter().any(|x| (wrap(x - t) * minor).min((TAU - wrap(x - t)) * minor) <= tol) {
                    ts.push(t);
                }
            }
            match ts.len() {
                0 => Some(Gen::Circle { c, r: *minor, ccw: ccw_out }),
                2 => {
                    // the arc between the two circles that holds the face's point
                    let (t0, t1) = (ts[0], ts[1]);
                    let (start, end) = if wrap(tm - t0) < wrap(t1 - t0) { (t0, t1) } else { (t1, t0) };
                    let pt = |t: f64| c + Vec2::new(t.cos(), t.sin()) * *minor;
                    let mid = start + 0.5 * wrap(end - start);
                    Some(orient(pt(start), pt(end), Geo::Arc { c, r: *minor, ccw: true }, Vec2::new(-mid.sin(), mid.cos())))
                }
                _ => None,
            }
        }
        _ => None,
    }
}

/// The operand's region: closed loops of pieces (generators joined, along the axis where they reach it).
fn region(b: &Body, ax: &Axis, pool: &mut Pool, names: &mut Vec<FaceName>, tol: f64) -> Option<Vec<Vec<Piece>>> {
    let mut open: Vec<Piece> = vec![];
    let mut loops: Vec<Vec<Piece>> = vec![];
    for f in b.face_ids() {
        let g = generator(b, f, ax, tol)?;
        names.push(b.face(f).name.clone());
        let src = Some(names.len() - 1);
        match g {
            Gen::Open { a, b: bb, geo } => {
                let (ia, ib) = (pool.id(a), pool.id(bb));
                if ia == ib {
                    return None;
                }
                open.push(Piece { a: ia, b: ib, geo, src });
            }
            Gen::Circle { c, r, ccw } => {
                let i = pool.id(c + Vec2::new(r, 0.0));
                loops.push(vec![Piece { a: i, b: i, geo: Geo::Arc { c, r, ccw }, src }]);
            }
        }
    }
    // chain: each end meets the start of the next piece, or reaches the axis and runs down it to the next start there
    let mut used = vec![false; open.len()];
    while let Some(first) = used.iter().position(|u| !u) {
        let mut lp: Vec<Piece> = vec![];
        let mut cur = first;
        loop {
            used[cur] = true;
            lp.push(open[cur]);
            let end = open[cur].b;
            if end == open[first].a && lp.len() > 1 {
                break;
            }
            if let Some(nx) = (0..open.len()).find(|&j| !used[j] && open[j].a == end) {
                cur = nx;
                continue;
            }
            let pe = pool.pts[end];
            if pe.x != 0.0 {
                return None;
            }
            // down the axis to the nearest start below (or the loop's own start)
            let cands = (0..open.len()).filter(|&j| (!used[j] || j == first) && pool.pts[open[j].a].x == 0.0 && pool.pts[open[j].a].y < pe.y);
            let nx = cands.max_by(|&i, &j| pool.pts[open[i].a].y.total_cmp(&pool.pts[open[j].a].y))?;
            lp.push(Piece { a: end, b: open[nx].a, geo: Geo::Line, src: None });
            if nx == first {
                break;
            }
            cur = nx;
        }
        if lp.last().map(|p| p.b) != Some(open[first].a) {
            return None;
        }
        loops.push(lp);
    }
    Some(loops)
}

// ---- measures of a region ------------------------------------------------------------------------------------

/// Signed area of a loop (counter-clockwise > 0).
fn area(lp: &[Piece], pool: &Pool) -> f64 {
    let mut s = 0.0;
    for p in lp {
        let (a, b) = (p.pa(pool), p.pb(pool));
        s += 0.5 * a.cross(b);
        if let Geo::Arc { c, r, ccw } = p.geo {
            // the arc's x dy - y dx is c x (b - a) + r^2 dtheta; the chord gives a x b
            let sweep = p.arc_span(pool).1 * if ccw { 1.0 } else { -1.0 };
            s += 0.5 * (c.cross(b - a) + r * r * sweep - a.cross(b));
        }
    }
    s
}

/// `(Pappus volume / 2 pi, sum of the magnitudes of the terms)` of loops: the integral of rho^2 / 2 dz round them.
fn pappus(loops: &[Vec<Piece>], pool: &Pool) -> (f64, f64) {
    let (mut v, mut mag) = (0.0, 0.0);
    for lp in loops {
        for p in lp {
            let (a, b) = (p.pa(pool), p.pb(pool));
            let t = match p.geo {
                Geo::Line => (b.y - a.y) / 6.0 * (a.x * a.x + a.x * b.x + b.x * b.x),
                Geo::Arc { c, r, ccw } => {
                    let (t0, s) = p.arc_span(pool);
                    let t1 = if ccw { t0 + s } else { t0 - s };
                    let f = |t: f64| {
                        let (sn, cs) = t.sin_cos();
                        0.5 * r * (c.x * c.x * sn + c.x * r * (t + sn * cs) + r * r * (sn - sn * sn * sn / 3.0))
                    };
                    f(t1) - f(t0)
                }
            };
            v += t;
            mag += t.abs();
        }
    }
    (v, mag)
}

// ---- the boolean of two regions ------------------------------------------------------------------------------

/// Crossing points of two pieces (including where one ends on the other, and the ends of an overlap).
fn crossings(p: &Piece, q: &Piece, pool: &Pool, tol: f64) -> Vec<Vec2> {
    let mut out: Vec<Vec2> = vec![];
    let mut push = |x: Vec2| {
        if p.frac(pool, x, tol).is_some() && q.frac(pool, x, tol).is_some() && p.dist(pool, x) <= tol && q.dist(pool, x) <= tol {
            out.push(x);
        }
    };
    // ends of each on the other (touches and overlaps)
    for x in [q.pa(pool), q.pb(pool)] {
        if p.dist(pool, x) <= tol {
            push(x);
        }
    }
    for x in [p.pa(pool), p.pb(pool)] {
        if q.dist(pool, x) <= tol {
            push(x);
        }
    }
    match (p.geo, q.geo) {
        (Geo::Line, Geo::Line) => {
            let (a, e) = (p.pa(pool), p.pb(pool) - p.pa(pool));
            let (b, f) = (q.pa(pool), q.pb(pool) - q.pa(pool));
            let den = e.cross(f);
            if den.abs() > 1e-12 * e.len() * f.len() {
                let t = (b - a).cross(f) / den;
                push(a + e * t);
            }
        }
        (Geo::Line, Geo::Arc { c, r, .. }) | (Geo::Arc { c, r, .. }, Geo::Line) => {
            let l = if matches!(p.geo, Geo::Line) { p } else { q };
            let (a, e) = (l.pa(pool), l.pb(pool) - l.pa(pool));
            let el = e.len();
            if el > 0.0 {
                let u = e * (1.0 / el);
                let tc = (c - a).dot(u);
                let foot = a + u * tc;
                let h = foot.dist(c);
                if h <= r + tol {
                    let s = ((r - h).max(0.0) * (r + h)).sqrt();
                    push(foot + u * s);
                    push(foot - u * s);
                }
            }
        }
        (Geo::Arc { c: c1, r: r1, .. }, Geo::Arc { c: c2, r: r2, .. }) => {
            let dv = c2 - c1;
            let d = dv.len();
            if d > tol && d <= r1 + r2 + tol && d >= (r1 - r2).abs() - tol {
                let u = dv * (1.0 / d);
                let a = ((r1 - r2) * (r1 + r2) + d * d) / (2.0 * d);
                let h = ((r1 - a).max(0.0) * (r1 + a)).sqrt();
                let m = c1 + u * a;
                push(m + u.perp() * h);
                push(m - u.perp() * h);
            }
        }
    }
    out
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Side {
    In,
    Out,
    /// on the other boundary, running the same way
    Same,
    /// on the other boundary, running the other way
    Opposite,
}

/// Winding number of loops about `m` (a ray off the axes; ends count on the side where the piece starts).
fn winding(loops: &[Vec<Piece>], pool: &Pool, m: Vec2) -> i32 {
    let u = Vec2::new(0.8191520442889918, 0.573_576_436_351_046); // 35 degrees
    let mut w = 0;
    for lp in loops {
        for p in lp {
            match p.geo {
                Geo::Line => {
                    let (a, e) = (p.pa(pool), p.pb(pool) - p.pa(pool));
                    let den = u.cross(e);
                    if den.abs() <= 1e-300 {
                        continue;
                    }
                    let s = (a - m).cross(e) / den;
                    let t = (a - m).cross(u) / den;
                    if s > 0.0 && (0.0..1.0).contains(&t) {
                        w += if den > 0.0 { 1 } else { -1 };
                    }
                }
                Geo::Arc { c, r, ccw } => {
                    let bq = u.dot(m - c);
                    let k = (m - c).len2() - r * r;
                    let disc = bq * bq - k;
                    if disc <= 0.0 {
                        continue;
                    }
                    let sq = disc.sqrt();
                    let (t0, span) = p.arc_span(pool);
                    for s in [-bq - sq, -bq + sq] {
                        if s <= 0.0 {
                            continue;
                        }
                        let q = m + u * s;
                        let tq = ang(c, q);
                        let rel = if ccw { wrap(tq - t0) } else { wrap(t0 - tq) };
                        if rel < span {
                            let tan = (q - c).perp() * (if ccw { 1.0 } else { -1.0 });
                            w += if u.cross(tan) > 0.0 { 1 } else { -1 };
                        }
                    }
                }
            }
        }
    }
    w
}

/// Where the piece lies against the other region; None when that is not clear (its middle within two tolerances of the
/// other boundary without lying on it).
fn side_of(p: &Piece, other: &[Vec<Piece>], pool: &Pool, tol: f64) -> Option<Side> {
    let m = p.at(pool, 0.5);
    let mut near: Option<(f64, &Piece)> = None;
    for q in other.iter().flatten() {
        let d = q.dist(pool, m);
        if near.is_none_or(|(e, _)| d < e) {
            near = Some((d, q));
        }
    }
    if let Some((d, q)) = near {
        if d <= tol {
            // on it all along (an overlap), or only touching at the middle: decide by the quarter points too
            let on = [0.25, 0.75].iter().all(|&f| other.iter().flatten().any(|o| o.dist(pool, p.at(pool, f)) <= tol));
            if !on {
                return None;
            }
            let fq = q.frac(pool, m, tol)?;
            return Some(if p.tangent(pool, 0.5).dot(q.tangent(pool, fq)) > 0.0 { Side::Same } else { Side::Opposite });
        }
        if d <= 2.0 * tol {
            return None;
        }
    }
    Some(if winding(other, pool, m) != 0 { Side::In } else { Side::Out })
}

/// Split every piece of `loops` at its crossings with the pieces of `others`.
fn split(loops: &[Vec<Piece>], others: &[Vec<Piece>], pool: &mut Pool, tol: f64) -> Vec<Piece> {
    let mut out = vec![];
    for p in loops.iter().flatten() {
        let mut cuts: Vec<(f64, usize)> = vec![];
        for q in others.iter().flatten() {
            for x in crossings(p, q, pool, tol) {
                let Some(f) = p.frac(pool, x, tol) else { continue };
                let id = pool.id(x);
                if id != p.a && id != p.b && !cuts.iter().any(|c| c.1 == id) {
                    cuts.push((f, id));
                }
            }
        }
        cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut from = p.a;
        for (_, id) in cuts {
            out.push(Piece { a: from, b: id, ..*p });
            from = id;
        }
        out.push(Piece { a: from, b: p.b, ..*p });
    }
    out.retain(|p| p.a != p.b || matches!(p.geo, Geo::Arc { .. }));
    out
}

/// Consecutive pieces of one face on one line or circle made one again (where the other region only touched them).
fn merge_runs(lp: Vec<Piece>, pool: &Pool) -> Vec<Piece> {
    let same = |p: &Piece, q: &Piece| {
        p.src.is_some()
            && p.src == q.src
            && match (p.geo, q.geo) {
                (Geo::Arc { c: c1, r: r1, ccw: w1 }, Geo::Arc { c: c2, r: r2, ccw: w2 }) => w1 == w2 && c1.dist(c2) <= 1e-12 * (1.0 + c1.len()) && (r1 - r2).abs() <= 1e-12 * (1.0 + r1),
                (Geo::Line, Geo::Line) => {
                    let (e, f) = (p.pb(pool) - p.pa(pool), q.pb(pool) - q.pa(pool));
                    e.cross(f).abs() <= 1e-12 * e.len() * f.len() && e.dot(f) > 0.0
                }
                _ => false,
            }
    };
    let mut out: Vec<Piece> = vec![];
    for p in lp {
        if let Some(last) = out.last_mut() {
            if same(last, &p) {
                last.b = p.b;
                continue;
            }
        }
        out.push(p);
    }
    if out.len() > 1 {
        let (first, last) = (out[0], out[out.len() - 1]);
        if same(&last, &first) {
            out[0].a = last.a;
            out.pop();
        }
    }
    out
}

/// Chain pieces into closed loops (None at a branch or an open end).
fn chain(pieces: Vec<Piece>) -> Option<Vec<Vec<Piece>>> {
    let mut used = vec![false; pieces.len()];
    let mut loops = vec![];
    for k in 0..pieces.len() {
        if used[k] {
            continue;
        }
        let mut lp = vec![];
        let mut cur = k;
        loop {
            used[cur] = true;
            lp.push(pieces[cur]);
            if pieces[cur].b == pieces[k].a {
                break;
            }
            let end = pieces[cur].b;
            let next: Vec<usize> = (0..pieces.len()).filter(|&j| !used[j] && pieces[j].a == end).collect();
            if next.len() != 1 {
                return None;
            }
            cur = next[0];
        }
        loops.push(lp);
    }
    Some(loops)
}

/// The boolean of two regions: the loops of the result, with the pieces of A that were dropped (for a cut, to check
/// that B covers them).
fn combine(a: &[Vec<Piece>], b: &[Vec<Piece>], op: Op, pool: &mut Pool, tol: f64) -> Option<(Vec<Vec<Piece>>, Vec<Piece>)> {
    let pa = split(a, b, pool, tol);
    let pb = split(b, a, pool, tol);
    // the split pieces as loops of the other side, for the winding tests (the winding needs closed loops only)
    let (la, lb) = (vec![pa.clone()], vec![pb.clone()]);
    let mut keep: Vec<Piece> = vec![];
    let mut dropped: Vec<Piece> = vec![];
    for p in &pa {
        let s = side_of(p, &lb, pool, tol)?;
        let k = match op {
            Op::Cut => matches!(s, Side::Out | Side::Opposite),
            Op::Union => matches!(s, Side::Out | Side::Same),
            Op::Intersect => matches!(s, Side::In | Side::Same),
        };
        if k {
            keep.push(*p);
        } else {
            dropped.push(*p);
        }
    }
    for p in &pb {
        let s = side_of(p, &la, pool, tol)?;
        match (op, s) {
            (Op::Cut, Side::In) => keep.push(p.reversed()),
            (Op::Union, Side::Out) | (Op::Intersect, Side::In) => keep.push(*p),
            _ => {}
        }
    }
    keep.retain(|p| p.length(pool) > tol);
    Some((chain(keep)?, dropped))
}

// ---- back to 3D ---------------------------------------------------------------------------------------------

fn seg_of(p: &Piece, pool: &Pool, tag: &str) -> ProfileSeg {
    let (a, b) = (p.pa(pool), p.pb(pool));
    match p.geo {
        Geo::Line => ProfileSeg::line(tag, a, b),
        Geo::Arc { c, r, ccw } => {
            if p.a == p.b {
                let s = ProfileSeg::circle(tag, c, r);
                if ccw {
                    s
                } else {
                    s.reversed()
                }
            } else if ccw {
                ProfileSeg::arc(tag, c, a, b)
            } else {
                ProfileSeg::arc(tag, c, b, a).reversed()
            }
        }
    }
}

/// A point inside the region next to the piece: from its middle, half way across to the next boundary along the inward
/// normal (None when the region is thinner there than a few tolerances).
fn probe(p: &Piece, loops: &[Vec<Piece>], pool: &Pool, tol: f64) -> Option<Vec2> {
    let m = p.at(pool, 0.5);
    let t = p.tangent(pool, 0.5);
    let n = Vec2::new(-t.y, t.x);
    // the nearest crossing of the ray m + s n (s > tol) with the boundary
    let mut best = f64::INFINITY;
    for q in loops.iter().flatten() {
        let hits: Vec<f64> = match q.geo {
            Geo::Line => {
                let (a, e) = (q.pa(pool), q.pb(pool) - q.pa(pool));
                let den = n.cross(e);
                if den.abs() <= 1e-300 {
                    vec![]
                } else {
                    let s = (a - m).cross(e) / den;
                    let w = (a - m).cross(n) / den;
                    if (-1e-12..=1.0 + 1e-12).contains(&w) {
                        vec![s]
                    } else {
                        vec![]
                    }
                }
            }
            Geo::Arc { c, r, .. } => {
                let bq = n.dot(m - c);
                let disc = bq * bq - ((m - c).len2() - r * r);
                if disc < 0.0 {
                    vec![]
                } else {
                    let sq = disc.sqrt();
                    [-bq - sq, -bq + sq].into_iter().filter(|&s| q.frac(pool, m + n * s, tol).is_some()).collect()
                }
            }
        };
        for s in hits {
            if s > tol && s < best {
                best = s;
            }
        }
    }
    (best.is_finite() && best > 4.0 * tol).then(|| m + n * (0.5 * best))
}

/// [`probe`], but no farther from the piece than a twentieth of its length (at least 3 tolerances).
fn probe_near(p: &Piece, loops: &[Vec<Piece>], pool: &Pool, tol: f64) -> Option<Vec2> {
    let q = probe(p, loops, pool, tol)?;
    let m = p.at(pool, 0.5);
    let d = q.dist(m);
    let cap = (0.05 * p.length(pool)).max(3.0 * tol);
    Some(if d > cap { m + (q - m) * (cap / d) } else { q })
}

/// The point of the half plane at angle `w` about the axis.
fn lift(ax: &Axis, x: Vec3, q: Vec2, w: f64) -> Vec3 {
    let y = ax.d.cross(x);
    ax.o + (x * w.cos() + y * w.sin()) * q.x + ax.d * q.y
}

/// `a op b` for two solids of revolution about one axis, checked (see the module notes); None when the operands are not
/// that, the result is empty, or a check fails.
pub fn coaxial(a: &Body, b: &Body, op: Op, tol: f64) -> Option<Body> {
    coaxial_why(a, b, op, tol).ok()
}

/// [`coaxial`], with the step that gave up named.
pub fn coaxial_why(a: &Body, b: &Body, op: Op, tol: f64) -> Result<Body, String> {
    let ax = common_axis([a, b], tol).ok_or("no common axis")?;
    let mut pool = Pool { pts: vec![], tol };
    let mut names: Vec<FaceName> = vec![];
    for (side, body) in [("a", a), ("b", b)] {
        for f in body.face_ids() {
            if generator(body, f, &ax, tol).is_none() {
                let s = &body.face(f).surface;
                return Err(format!(
                    "face {} of {side} ({}): no generator; circles {:?}; interior point {}",
                    body.face_id_str(f),
                    s.kind(),
                    face_circles(body, f, &ax, tol),
                    crate::draft::interior_point(body, f, tol).is_some()
                ));
            }
        }
    }
    let ra = region(a, &ax, &mut pool, &mut names, tol).ok_or("region of a")?;
    let rb = region(b, &ax, &mut pool, &mut names, tol).ok_or("region of b")?;
    // each operand's region is the operand: its Pappus volume is the body's own
    let agrees = |v3: f64, (v2, mag): (f64, f64)| (v3 - TAU * v2).abs() <= 1e-7 * v3.abs() + 1e-11 * TAU * mag + 1e-12;
    let (va, vb) = (ck_topo::mass::mass_props(a).volume, ck_topo::mass::mass_props(b).volume);
    if !(va > 0.0 && vb > 0.0) || !agrees(va, pappus(&ra, &pool)) || !agrees(vb, pappus(&rb, &pool)) {
        return Err(format!("operand volumes {va} {vb} vs regions {} {}", TAU * pappus(&ra, &pool).0, TAU * pappus(&rb, &pool).0));
    }
    let (loops, dropped) = combine(&ra, &rb, op, &mut pool, tol).ok_or("combine")?;
    if loops.is_empty() {
        return Err("empty".into());
    }
    let loops: Vec<Vec<Piece>> = loops.into_iter().map(|lp| merge_runs(lp, &pool)).collect();
    // regions: counter-clockwise loops with the clockwise ones inside them
    let mut outers: Vec<(Vec<Piece>, Vec<Vec<Piece>>)> = vec![];
    let mut holes: Vec<Vec<Piece>> = vec![];
    for lp in &loops {
        let s = area(lp, &pool);
        if s > 0.0 {
            outers.push((lp.clone(), vec![]));
        } else if s < 0.0 {
            holes.push(lp.clone());
        } else {
            return Err("loop of no area".into());
        }
    }
    for h in holes {
        let m = h[0].at(&pool, 0.5);
        let k = outers.iter().position(|(o, _)| winding(std::slice::from_ref(o), &pool, m) != 0).ok_or("hole outside")?;
        outers[k].1.push(h);
    }
    // a radial direction for the profile plane: the first off-axis vertex
    let x = {
        let mut x = None;
        for f in a.face_ids() {
            if let Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } | Surface::Torus { frame, .. } = &a.face(f).surface {
                x = (frame.x - ax.d * frame.x.dot(ax.d)).try_normalize();
                break;
            }
        }
        x.or_else(|| ck_geom::any_perp(ax.d).try_normalize()).ok_or("no radial direction")?
    };
    let frame = Frame { o: ax.o, x, y: ax.d, z: x.cross(ax.d) };
    let tag = |p: &Piece| match p.src {
        Some(i) => format!("s{i}"),
        None => "axis".to_string(),
    };
    let regions: Vec<ProfileRegion> = outers
        .iter()
        .map(|(o, hs)| ProfileRegion {
            outer: ProfileLoop::new(o.iter().map(|p| seg_of(p, &pool, &tag(p))).collect()),
            holes: hs.iter().map(|h| ProfileLoop::new(h.iter().map(|p| seg_of(p, &pool, &tag(p))).collect())).collect(),
        })
        .collect();
    let profile = Profile::new(frame, regions);
    let mut out = ck_topo::make::revolve::revolve("~coaxial", &profile, ax.o, ax.d, 0.0, TAU).map_err(|e| format!("revolve: {e}"))?;
    for f in out.face_ids().collect::<Vec<_>>() {
        let name = match &out.face(f).name.role {
            Role::Side(t) => t.strip_prefix('s').and_then(|i| i.parse::<usize>().ok()).and_then(|i| names.get(i)).cloned(),
            _ => None,
        }
        .ok_or("a face of the revolve has no source")?;
        out.faces[f.idx()].name = name;
    }
    // checks: the volume of the solid is the Pappus volume of the region, inside the operands' bounds
    let vr = ck_topo::mass::mass_props(&out).volume;
    let all: Vec<Vec<Piece>> = outers.iter().flat_map(|(o, hs)| std::iter::once(o.clone()).chain(hs.iter().cloned())).collect();
    // The 3D integrator must measure the result as its region: here, and again on a copy turned and moved 1e5 (any
    // rigid motion keeps the volume). A remnant below what the integrator resolves at its size (a ring 2e-5 thick,
    // 3e4 across) measures wrong in one pose or the other and is refused rather than returned measuring wrong.
    let want = TAU * pappus(&all, &pool).0;
    let moved = {
        let mut c = out.clone();
        let (x, y) = (Vec3::new(0.6, 0.8, 0.0), Vec3::new(-0.224, 0.168, 0.96));
        let z = x.cross(y);
        let r = ck_core::linalg::Mat3::from_cols(x, y, z);
        c.transform(&ck_core::xform::Xform { r, t: Vec3::new(1e5, -2e5, 5e4) });
        ck_topo::mass::mass_props(&c).volume
    };
    for (what, v) in [("here", vr), ("turned and moved", moved)] {
        if !(want > 0.0 && (v - want).abs() <= 2e-2 * want) {
            return Err(format!("the remnant is below what the volume integrator resolves at this size: it measures {v} {what}, its profile gives {want}"));
        }
    }
    let slack = 1e-9 * (va + vb);
    let bounded = match op {
        Op::Cut => vr <= va + slack && vr >= va - vb - slack,
        Op::Union => vr >= va.max(vb) - slack && vr <= va + vb + slack,
        Op::Intersect => vr <= va.min(vb) + slack,
    };
    if !bounded {
        return Err(format!("result volume {vr} out of bounds ({va}, {vb})"));
    }
    // points inside every piece of the result, at two angles, against the operands in 3D
    let (ca, cb) = (Containment::new(a, tol), Containment::new(b, tol));
    let mut probes = 0;
    for p in all.iter().flatten().filter(|p| p.src.is_some()) {
        let Some(q) = probe(p, &all, &pool, tol) else { continue };
        for w in [0.0, 2.0] {
            let pt = lift(&ax, x, q, w);
            let (ina, inb) = (ca.classify_point(pt, tol), cb.classify_point(pt, tol));
            let ok = match op {
                Op::Cut => ina == Loc::In && inb == Loc::Out,
                Op::Union => ina == Loc::In || inb == Loc::In,
                Op::Intersect => ina == Loc::In && inb == Loc::In,
            };
            if !ok {
                return Err(format!("probe {pt:?} of a piece of face {:?}: {ina:?} in a, {inb:?} in b", p.src));
            }
            probes += 1;
        }
    }
    if probes == 0 {
        return Err("no probe".into());
    }
    // a cut drops only what B covers
    if matches!(op, Op::Cut) {
        for p in dropped.iter().filter(|p| p.src.is_some()) {
            // next to the dropped piece (not half way across A, which may leave B)
            let Some(q) = probe_near(p, &ra, &pool, tol) else { continue };
            if cb.classify_point(lift(&ax, x, q, 1.0), tol) == Loc::Out {
                return Err("a dropped piece of a is outside b".into());
            }
        }
    }
    // the validate request's own checks: the strict validator and its witness, a watertight display mesh
    let mut iss = ck_check::validate_strict(&out, tol);
    if iss.is_empty() {
        let m = ck_tess::mesh::tessellate_check(&out).mesh;
        iss = ck_check::tessellation::check_mesh_why(&out, &m.positions, &m.tri_face, &m.failed, &m.failed_why);
    }
    match iss.first() {
        None => Ok(out),
        Some(i) => Err(format!("validate: {} {} {}", i.code, i.entity, i.detail)),
    }
}
