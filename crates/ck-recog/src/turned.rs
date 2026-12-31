//! Turned bodies read off one half section: every face about an axis gives the curve it is turned from.
//!
//! Unlike [`crate::revolve`], a face need not be a full ring (files keep a turned wall in two halves), and faces that are
//! not turned about the axis can be read past: the base shape is then the turned body without its side pockets.

use crate::layers::{Axes, Piece, Shape, P2};
use crate::model::*;
use ck_geom::Vec3;
use ck_ops::boolean::classify::{point_in_face, Where};
use ck_topo::body::FaceId;
use std::collections::HashSet;
use std::f64::consts::{PI, TAU};

/// An axis with the sketch plane its half section is drawn in.
#[derive(Clone)]
pub struct Axis {
    pub o: Vec3,
    pub a: Vec3,
    /// In the sketch plane, away from the axis.
    out: Vec3,
    pub plane: Axes,
}

impl Axis {
    pub fn new(o: Vec3, a: Vec3, centre: Vec3) -> Axis {
        // (the point of the axis nearest the body's centre: small numbers)
        let o = o + a * (centre - o).dot(a);
        // a standard plane when one holds the direction
        let z = match principal(a) {
            Some((i, _)) => axis_vec(if i == 2 { 1 } else { 2 }),
            None => a.cross(if a.z.abs() < 0.9 { Vec3::Z } else { Vec3::X }).normalize(),
        };
        let plane = Axes::new(z, o);
        let out = plane.z.cross(a).normalize();
        Axis { o, a, out, plane }
    }
    pub fn level(&self) -> f64 {
        self.plane.level(self.o)
    }
    fn half(&self, p: Vec3) -> P2 {
        let s = (p - self.o).dot(self.a);
        (s, ((p - self.o) - self.a * s).len())
    }
    /// A point of the half section in the sketch plane.
    pub fn xy(&self, p: P2) -> P2 {
        self.plane.xy(self.o + self.a * p.0 + self.out * p.1)
    }
}

/// Whether `f` is turned about the axis.
pub fn about(m: &Model, f: FaceId, ax: &Axis) -> bool {
    let on = |p: Vec3| dist_to_line(p, ax.o, ax.a) < 1e-6 * (1.0 + (p - ax.o).len());
    match m.kind(f) {
        Kind::Plane { n, .. } => par(*n, ax.a),
        Kind::Cyl { o, a, .. } | Kind::Cone { o, a, .. } | Kind::Torus { c: o, a, .. } => par(*a, ax.a) && on(*o),
        Kind::Sphere { c, .. } => on(*c),
        Kind::Other(_) => false,
    }
}

/// The piece of the half section `f` is turned from, material on its left, in (height, distance) coordinates.
fn piece(m: &Model, f: FaceId, ax: &Axis) -> Result<Piece, &'static str> {
    let mut ps: Vec<P2> = vec![];
    for e in m.b.face_edges(f) {
        let ed = m.b.edge(e);
        ps.extend((0..=16).map(|i| ax.half(ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * i as f64 / 16.0))));
    }
    let (ip, n) = ck_ops::draft::interior_point(m.b, f, 1e-6).ok_or("a face without a point inside")?;
    let mid = ax.half(ip);
    let axis_pt = |s: f64| ax.o + ax.a * s;
    let holds = |s: f64| !matches!(point_in_face(m.b, f, axis_pt(s), 1e-6), Where::Out);
    // where along the curve each point is, and the point there
    let radial = ((ip - ax.o) - ax.a * mid.0).normalize();
    let nn: P2 = (n.dot(ax.a), n.dot(radial));
    let line = |ps: &[P2]| {
        // (the farthest pair along the line)
        let d = (nn.1, -nn.0);
        let k = |p: &P2| p.0 * d.0 + p.1 * d.1;
        let lo = ps.iter().min_by(|x, y| k(x).total_cmp(&k(y))).copied();
        let hi = ps.iter().max_by(|x, y| k(x).total_cmp(&k(y))).copied();
        lo.zip(hi).ok_or("a turned face without edges")
    };
    let arc = |c: P2, r: f64, ps: &[P2]| -> Result<(P2, P2), &'static str> {
        let at = |p: P2| (p.1 - c.1).atan2(p.0 - c.0);
        let a0 = at(mid);
        let rel = |p: P2| {
            let d = (at(p) - a0) % TAU;
            if d > PI {
                d - TAU
            } else if d <= -PI {
                d + TAU
            } else {
                d
            }
        };
        let lo = ps.iter().map(|&p| rel(p)).fold(0.0, f64::min);
        let hi = ps.iter().map(|&p| rel(p)).fold(0.0, f64::max);
        if hi - lo < 1e-9 || hi - lo > TAU - 1e-6 {
            return Err("a round without ends");
        }
        let p = |t: f64| (c.0 + r * (a0 + t).cos(), c.1 + r * (a0 + t).sin());
        Ok((p(lo), p(hi)))
    };
    let snap = |p: P2| if p.1.abs() < 1e-7 { (p.0, 0.0) } else { p };
    let (a, b, g) = match m.kind(f) {
        Kind::Plane { .. } => {
            if holds(mid.0) {
                ps.push((mid.0, 0.0));
            }
            let (a, b) = line(&ps)?;
            (a, b, Shape::Line)
        }
        Kind::Cyl { .. } => {
            let (a, b) = line(&ps)?;
            (a, b, Shape::Line)
        }
        Kind::Cone { o, a, r0, half, .. } => {
            let tip = ax.half(*o - *a * (r0 / half.tan())).0;
            if holds(tip) {
                ps.push((tip, 0.0));
            }
            let (a, b) = line(&ps)?;
            (a, b, Shape::Line)
        }
        Kind::Sphere { c, r, convex } => {
            let c = (ax.half(*c).0, 0.0);
            for s in [c.0 - r, c.0 + r] {
                if holds(s) {
                    ps.push((s, 0.0));
                }
            }
            let (a, b) = arc(c, *r, &ps)?;
            (a, b, Shape::Arc { c, r: *r, ccw: *convex })
        }
        Kind::Torus { c, major, minor, convex, .. } => {
            let c = (ax.half(*c).0, *major);
            let (a, b) = arc(c, *minor, &ps)?;
            (a, b, Shape::Arc { c, r: *minor, ccw: *convex })
        }
        Kind::Other(_) => return Err("a face that is not turned"),
    };
    let (a, b) = (snap(a), snap(b));
    // travel with the outward normal on the right
    let forward = match &g {
        Shape::Arc { ccw, .. } => *ccw,
        _ => (b.0 - a.0) * -nn.1 + (b.1 - a.1) * nn.0 > 0.0,
    };
    let (a, b) = if forward { (a, b) } else { (b, a) };
    Ok(Piece { a, b, g, faces: vec![f] })
}

/// The half section as pieces in (height, distance) coordinates, each once however many faces hold it.
pub fn pieces(m: &Model, taken: &HashSet<FaceId>, ax: &Axis) -> Result<Vec<Piece>, &'static str> {
    let mut out: Vec<Piece> = vec![];
    for &f in m.faces.iter().filter(|f| !taken.contains(f) && about(m, **f, ax)) {
        let p = piece(m, f, ax)?;
        let near = |x: P2, y: P2| (x.0 - y.0).abs() < 1e-5 && (x.1 - y.1).abs() < 1e-5;
        if near(p.a, p.b) {
            continue;
        }
        match out.iter_mut().find(|q| near(p.a, q.a) && near(p.b, q.b)) {
            Some(q) => q.faces.push(f),
            None => out.push(p),
        }
    }
    Ok(out)
}

/// The axes most faces are turned about, best first.
pub fn axes(m: &Model, taken: &HashSet<FaceId>, centre: Vec3) -> Vec<Axis> {
    let mut v: Vec<(usize, Axis)> = vec![];
    for &f in m.faces.iter().filter(|f| !taken.contains(f)) {
        let (o, a) = match m.kind(f) {
            Kind::Cyl { o, a, .. } | Kind::Cone { o, a, .. } | Kind::Torus { c: o, a, .. } => (*o, *a),
            _ => continue,
        };
        // (an axis the file writes twice, a little apart, is one)
        if v.iter().any(|(_, x)| about(m, f, x) || (x.a.cross(a).len() < 1e-5 && dist_to_line(o, x.o, x.a) < 1e-4)) {
            continue;
        }
        let a = if a.x + a.y + a.z < 0.0 { -a } else { a };
        let ax = Axis::new(o, a, centre);
        let k = m.faces.iter().filter(|g| !taken.contains(g) && !matches!(m.kind(**g), Kind::Plane { .. }) && about(m, **g, &ax)).count();
        v.push((k, ax));
    }
    v.sort_by(|x, y| y.0.cmp(&x.0));
    v.into_iter().map(|x| x.1).take(2).collect()
}
