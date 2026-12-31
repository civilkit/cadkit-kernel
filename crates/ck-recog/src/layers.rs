//! Layered bodies read off their sections, along any direction.
//!
//! A body whose faces are walls along a direction and planes across it is a stack of layers: between two neighbouring
//! plane levels its section does not change. The section is taken half way up each layer: every wall crossed there gives
//! directed pieces (material on their left) between the points where its boundary crosses the height, and the pieces
//! join at those points into closed loops. This needs no walk from wall to wall, so a wall that meets more than two
//! others (a slot let into its side, a boss that starts half way along it) is no special case, and a wall kept in several
//! faces (the two halves of a bore) comes out as one line or one circle.
//!
//! A loop that stays the same over neighbouring layers is one extrusion over all of them. Loops of one height range make
//! one sketch: a plate with its windows is one sketch and one extrude, pockets of one depth are one cut. Holes (native
//! `hole` features, one per size) and the blends between a level and a wall are read beside the layers, and the caller
//! compares the rebuild with the body (`rebuild::verify`), so a wrong reading is never taken.

use crate::emit::*;
use crate::holes::{self, Hole};
use crate::model::*;
use crate::turned::Axis;
use crate::{finish, Item, Recognition};
use ck_geom::curve::Curve;
use ck_geom::nurbs::bspline::BSplineCurve;
use ck_geom::surface::Surface;
use ck_geom::Vec3;
use ck_json::{Json, Obj};
use ck_topo::body::{CoedgeId, EdgeId, FaceId};
use std::collections::{HashMap, HashSet};
use std::f64::consts::TAU;

/// Two heights are one level, two section points one corner.
const JOIN: f64 = 1e-5;

pub(crate) type P2 = (f64, f64);

fn near(a: P2, b: P2) -> bool {
    (a.0 - b.0).abs() < JOIN && (a.1 - b.1).abs() < JOIN
}

/// The sketch axes of a direction: the standard plane's when it is a principal axis, else a frame of its own.
#[derive(Clone)]
pub struct Axes {
    std: Option<PlaneSpec>,
    /// The in-plane origin (zero for a standard plane; near the body for a tilted one, so that its numbers stay small).
    o: Vec3,
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
}

impl Axes {
    pub fn new(d: Vec3, centre: Vec3) -> Axes {
        if let Some((i, _)) = principal(d) {
            let s = PlaneSpec::for_axis(i);
            return Axes { std: Some(s), o: Vec3::ZERO, x: s.xs, y: s.ys, z: s.zs };
        }
        // (the sign that points up, or along the larger component, so that a direction and its opposite are one)
        let big = (0..3).max_by(|&i, &j| comp(d, i).abs().total_cmp(&comp(d, j).abs())).unwrap();
        let z = if comp(d, big) < 0.0 { -d.normalize() } else { d.normalize() };
        let x = Vec3::Z.cross(z).normalize();
        let y = z.cross(x);
        Axes { std: None, o: centre - z * centre.dot(z), x, y, z }
    }
    pub fn xy(&self, p: Vec3) -> P2 {
        ((p - self.o).dot(self.x), (p - self.o).dot(self.y))
    }
    pub fn level(&self, p: Vec3) -> f64 {
        p.dot(self.z)
    }
}

/// The document under construction: one plane feature per level and direction, however many sketches lie on it.
#[derive(Default, Clone)]
struct Doc {
    tree: Tree,
    planes: Vec<(Vec3, f64, Json)>,
}

impl Doc {
    fn plane(&mut self, ax: &Axes, level: f64) -> Json {
        if let Some(p) = self.planes.iter().find(|p| (p.0 - ax.z).len() < 1e-9 && (p.1 - level).abs() < 1e-7) {
            return p.2.clone();
        }
        let j = match &ax.std {
            Some(s) => self.tree.plane(s, level),
            None => {
                let id = self.tree.ids.next();
                let o = ax.o + ax.z * level;
                self.tree.push(
                    Obj::new().put("type", "plane").put("id", id.as_str()).put("mode", "frame").put("origin", vec3(o)).put("xDir", exact(ax.x)).put("yDir", exact(ax.y)).build(),
                );
                Obj::new().put("kind", "feature").put("id", id.as_str()).build()
            }
        };
        self.planes.push((ax.z, level, j.clone()));
        j
    }
}

/// A direction in full precision (a direction rounded to 1e-9 turns a plane by as much).
fn exact(v: Vec3) -> Json {
    arr(vec![Json::Num(v.x), Json::Num(v.y), Json::Num(v.z)])
}

/// `LAYERS_DEBUG=1`: the base shapes and the rounds that were not taken for blends, on stderr.
fn debug() -> bool {
    std::env::var_os("LAYERS_DEBUG").is_some()
}

// ---------------------------------------------------------------- sections

#[derive(Clone, Debug)]
pub(crate) enum Shape {
    Line,
    Arc { c: P2, r: f64, ccw: bool },
    Circle { c: P2, r: f64, ccw: bool },
    /// In the sketch plane, running from the piece's start to its end.
    Spline(Box<BSplineCurve<Vec3>>),
}

/// A piece of a section, material on its left.
#[derive(Clone, Debug)]
pub(crate) struct Piece {
    pub a: P2,
    pub b: P2,
    pub g: Shape,
    pub faces: Vec<FaceId>,
}

fn angle(c: P2, p: P2) -> f64 {
    (p.1 - c.1).atan2(p.0 - c.0)
}

fn turn(from: f64, to: f64) -> f64 {
    let r = (to - from) % TAU;
    if r < 0.0 {
        r + TAU
    } else {
        r
    }
}

fn sweep_of(p: &Piece) -> f64 {
    match &p.g {
        Shape::Arc { c, ccw, .. } => {
            let (ta, tb) = (angle(*c, p.a), angle(*c, p.b));
            if *ccw {
                turn(ta, tb)
            } else {
                turn(tb, ta)
            }
        }
        Shape::Circle { .. } => TAU,
        _ => 0.0,
    }
}

fn sample(p: &Piece, out: &mut Vec<P2>) {
    match &p.g {
        Shape::Line => out.push(p.a),
        Shape::Arc { c, r, ccw } | Shape::Circle { c, r, ccw } => {
            let t0 = angle(*c, p.a);
            let s = if *ccw { sweep_of(p) } else { -sweep_of(p) };
            for i in 0..24 {
                let t = t0 + s * i as f64 / 24.0;
                out.push((c.0 + r * t.cos(), c.1 + r * t.sin()));
            }
        }
        Shape::Spline(c) => {
            let (u0, u1) = c.domain();
            for i in 0..32 {
                let q = c.eval(u0 + (u1 - u0) * i as f64 / 32.0);
                out.push((q.x, q.y));
            }
        }
    }
}

fn signed_area(poly: &[P2]) -> f64 {
    (0..poly.len())
        .map(|i| {
            let (p, q) = (poly[i], poly[(i + 1) % poly.len()]);
            p.0 * q.1 - q.0 * p.1
        })
        .sum::<f64>()
        / 2.0
}

fn encloses(poly: &[P2], p: P2) -> bool {
    let mut c = false;
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[j]);
        if (a.1 > p.1) != (b.1 > p.1) && p.0 < (b.0 - a.0) * (p.1 - a.1) / (b.1 - a.1) + a.0 {
            c = !c;
        }
        j = i;
    }
    c
}

/// Neighbouring pieces of one line, or of one circle, as one piece.
fn merged(mut ps: Vec<Piece>) -> Vec<Piece> {
    let one = |p: &Piece, q: &Piece| -> Option<Piece> {
        let faces: Vec<FaceId> = p.faces.iter().chain(&q.faces).copied().collect();
        match (&p.g, &q.g) {
            (Shape::Line, Shape::Line) => {
                let (u, v) = ((p.b.0 - p.a.0, p.b.1 - p.a.1), (q.b.0 - q.a.0, q.b.1 - q.a.1));
                let (lu, lv) = (u.0.hypot(u.1), v.0.hypot(v.1));
                let (cr, dt) = (u.0 * v.1 - u.1 * v.0, u.0 * v.0 + u.1 * v.1);
                (dt > 0.0 && cr.abs() < 1e-7 * lu.max(lv).min(1.0) * lu.min(lv)).then(|| Piece { a: p.a, b: q.b, g: Shape::Line, faces })
            }
            (Shape::Arc { c, r, ccw }, Shape::Arc { c: c2, r: r2, ccw: w2 }) if near(*c, *c2) && (r - r2).abs() < JOIN && ccw == w2 => {
                let s = sweep_of(p) + sweep_of(q);
                if s > TAU + 1e-6 {
                    None
                } else if s > TAU - 1e-6 {
                    Some(Piece { a: p.a, b: p.a, g: Shape::Circle { c: *c, r: *r, ccw: *ccw }, faces })
                } else {
                    Some(Piece { a: p.a, b: q.b, g: Shape::Arc { c: *c, r: *r, ccw: *ccw }, faces })
                }
            }
            _ => None,
        }
    };
    loop {
        let n = ps.len();
        if n < 2 {
            return ps;
        }
        let Some((i, m)) = (0..n).find_map(|i| one(&ps[i], &ps[(i + 1) % n]).map(|m| (i, m))) else { return ps };
        ps[i] = m;
        ps.remove((i + 1) % n);
    }
}

/// Pieces joined end to start into closed loops; with `bridge` the gaps are closed as well ([`close`]).
fn join(ps: Vec<Piece>, bridge: bool) -> Result<Vec<Vec<Piece>>, &'static str> {
    let mut left = ps;
    let mut loops = vec![];
    let mut open: Vec<Vec<Piece>> = vec![];
    while let Some(first) = left.pop() {
        if matches!(first.g, Shape::Circle { .. }) {
            loops.push(vec![first]);
            continue;
        }
        let start = first.a;
        let mut lp = vec![first];
        while !near(lp.last().unwrap().b, start) {
            let end = lp.last().unwrap().b;
            let Some(k) = left.iter().position(|p| !matches!(p.g, Shape::Circle { .. }) && near(p.a, end)) else { break };
            lp.push(left.swap_remove(k));
        }
        if near(lp.last().unwrap().b, start) {
            loops.push(merged(lp));
            continue;
        }
        if !bridge {
            return Err("an open section");
        }
        // (and back from its start)
        while let Some(k) = left.iter().position(|p| !matches!(p.g, Shape::Circle { .. }) && near(p.b, lp[0].a)) {
            lp.insert(0, left.swap_remove(k));
        }
        open.push(lp);
    }
    close(open, &mut loops)?;
    Ok(loops)
}

/// How an open end runs on to an open start: along the one line or circle both lie on, or to where their lines meet.
/// The length of the gap and the pieces that fill it.
fn gap(p: &Piece, q: &Piece) -> Option<(f64, Vec<Piece>)> {
    let (a, b) = (p.b, q.a);
    let unit = |x: P2, y: P2| {
        let l = (y.0 - x.0).hypot(y.1 - x.1);
        ((y.0 - x.0) / l, (y.1 - x.1) / l)
    };
    let line = |a: P2, b: P2| Piece { a, b, g: Shape::Line, faces: vec![] };
    match (&p.g, &q.g) {
        (Shape::Line, Shape::Line) => {
            let (u, w) = (unit(p.a, p.b), unit(q.a, q.b));
            let v = (b.0 - a.0, b.1 - a.1);
            let c = u.0 * w.1 - u.1 * w.0;
            if c.abs() < 1e-7 {
                let d = u.0 * v.0 + u.1 * v.1;
                return ((u.0 * v.1 - u.1 * v.0).abs() < JOIN && u.0 * w.0 + u.1 * w.1 > 0.0 && d > 0.0).then(|| (d, vec![line(a, b)]));
            }
            // a + s u = b - t w
            let s = (v.0 * w.1 - v.1 * w.0) / c;
            let t = (u.0 * v.1 - u.1 * v.0) / c;
            if s < -JOIN || t < -JOIN {
                return None;
            }
            let x = (a.0 + s * u.0, a.1 + s * u.1);
            Some((s + t, [(a, x), (x, b)].into_iter().filter(|e| !near(e.0, e.1)).map(|e| line(e.0, e.1)).collect()))
        }
        (Shape::Arc { c, r, ccw }, Shape::Arc { c: c2, r: r2, ccw: w2 }) if near(*c, *c2) && (r - r2).abs() < JOIN && ccw == w2 => {
            let d = if *ccw { turn(angle(*c, a), angle(*c, b)) } else { turn(angle(*c, b), angle(*c, a)) };
            (d > 1e-9).then(|| (d * r, vec![Piece { a, b, g: Shape::Arc { c: *c, r: *r, ccw: *ccw }, faces: vec![] }]))
        }
        _ => None,
    }
}

/// Close the open chains of a section. An end runs on to a start, its own or another chain's; the walls of a side
/// pocket reach in from both and are left off when the outline closes over them. The shortest closing first.
fn close(mut open: Vec<Vec<Piece>>, loops: &mut Vec<Vec<Piece>>) -> Result<(), &'static str> {
    let len = |p: &Piece| match &p.g {
        Shape::Arc { r, .. } => r * sweep_of(p),
        _ => (p.a.0 - p.b.0).hypot(p.a.1 - p.b.1),
    };
    while !open.is_empty() {
        // (chain, pieces kept from its start; chain, pieces left off its start)
        let mut best: Option<(f64, usize, usize, usize, usize, Vec<Piece>)> = None;
        for (x, p) in open.iter().enumerate() {
            for (y, q) in open.iter().enumerate() {
                let mut off_end = 0.0;
                for i in (0..p.len()).rev() {
                    let mut off = off_end;
                    for j in 0..q.len() {
                        if x == y && j > i {
                            break;
                        }
                        if !(x == y && i == j && p.len() > 1) {
                            if let Some((g, fill)) = gap(&p[i], &q[j]) {
                                if best.as_ref().is_none_or(|b| g + off < b.0) {
                                    best = Some((g + off, x, i + 1, y, j, fill));
                                }
                            }
                        }
                        off += len(&q[j]);
                    }
                    off_end += len(&p[i]);
                }
            }
        }
        let Some((_, x, keep, y, skip, fill)) = best else {
            // (what no wall runs on from is a side pocket's own, or the outline is not that of a prism)
            return if loops.is_empty() { Err("an open section") } else { Ok(()) };
        };
        if x == y {
            let mut c: Vec<Piece> = open.swap_remove(x)[skip..keep].to_vec();
            c.extend(fill);
            loops.push(merged(c));
            continue;
        }
        let mut c: Vec<Piece> = open[x][..keep].to_vec();
        c.extend(fill);
        c.extend(open[y][skip..].iter().cloned());
        open[x] = c;
        open.swap_remove(y);
    }
    Ok(())
}

fn same_loop(p: &[Piece], q: &[Piece]) -> bool {
    let n = p.len();
    let same = |x: &Piece, y: &Piece| {
        match (&x.g, &y.g) {
            // (a circle starts where its faces happen to)
            (Shape::Circle { c, r, ccw }, Shape::Circle { c: c2, r: r2, ccw: w2 }) => return near(*c, *c2) && (r - r2).abs() < JOIN && ccw == w2,
            (Shape::Line, Shape::Line) => {}
            (Shape::Arc { c, ccw, .. }, Shape::Arc { c: c2, ccw: w2, .. }) => {
                if !near(*c, *c2) || ccw != w2 {
                    return false;
                }
            }
            (Shape::Spline(c), Shape::Spline(d)) => {
                let (m, k) = (c.eval(0.5 * (c.domain().0 + c.domain().1)), d.eval(0.5 * (d.domain().0 + d.domain().1)));
                if (m - k).len() > JOIN {
                    return false;
                }
            }
            _ => return false,
        }
        near(x.a, y.a) && near(x.b, y.b)
    };
    n == q.len() && (0..n).any(|k| (0..n).all(|i| same(&p[i], &q[(i + k) % n])))
}

/// A blend between a level (a plane across the direction) and a wall.
struct Blend {
    faces: Vec<FaceId>,
    fillet: bool,
    size: f64,
    cap: FaceId,
    wall: FaceId,
    level: f64,
    /// On the sharp edge: the wall rail's middle moved to the level.
    at: Vec3,
}

struct Reader<'a> {
    m: &'a Model<'a>,
    ax: Axes,
    /// Faces read elsewhere (holes): they do not bound the section, and neither do the edges they cut into a wall.
    out: &'a HashSet<FaceId>,
    /// The heights each face counts at (a wall runs on to the level behind its blend).
    range: HashMap<FaceId, (f64, f64)>,
    /// The heights each face really has.
    own: HashMap<FaceId, (f64, f64)>,
    /// The faces of blends between a level and a wall, with that level.
    rounds: HashMap<FaceId, f64>,
    /// Read past faces that are neither along nor across, and close the gaps they leave in a section: the body without
    /// its side pockets and side bosses, or a tool whose open side ends on a curved face.
    bridge: bool,
}

/// A loop over the heights it keeps its shape.
struct Run {
    ps: Vec<Piece>,
    za: f64,
    zb: f64,
    outer: bool,
    level: usize,
    poly: Vec<P2>,
}

impl Reader<'_> {
    fn is_wall(&self, f: FaceId) -> bool {
        match self.m.kind(f) {
            Kind::Plane { n, .. } => n.dot(self.ax.z).abs() < 1e-7,
            Kind::Cyl { a, .. } => par(*a, self.ax.z),
            Kind::Other("extrusion") => matches!(&self.m.b.face(f).surface, Surface::Extrusion { dir, .. } if par(dir.normalize(), self.ax.z)),
            _ => false,
        }
    }

    fn is_level(&self, f: FaceId) -> bool {
        matches!(self.m.kind(f), Kind::Plane { n, .. } if par(*n, self.ax.z))
    }

    fn z(&self, p: Vec3) -> f64 {
        self.ax.level(p)
    }

    fn z_range(m: &Model, ax: &Axes, f: FaceId) -> (f64, f64) {
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for e in m.b.face_edges(f) {
            let ed = m.b.edge(e);
            let k = if matches!(ed.curve, Curve::Line { .. }) { 1 } else { 16 };
            for i in 0..=k {
                let z = ax.level(ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * i as f64 / k as f64));
                lo = lo.min(z);
                hi = hi.max(z);
            }
        }
        (lo, hi)
    }

    /// Where the boundary of `f` crosses the height: the point and whether the coedge runs up there.
    fn crossings(&self, f: FaceId, z: f64) -> Result<Vec<(Vec3, bool)>, &'static str> {
        let b = self.m.b;
        // (behind a blend a wall goes on as it is where it ends)
        let (lo, hi) = self.own[&f];
        let m = (1e-3 * (hi - lo)).min(1e-3);
        let z = z.clamp(lo + m, hi - m);
        let mut v = vec![];
        for &l in &b.face(f).loops {
            for &c in &b.lp(l).coedges {
                let c: CoedgeId = c;
                let e: EdgeId = b.coedge(c).edge;
                let other = self.m.across(e, f);
                if b.is_seam(e) || other.is_some_and(|g| self.out.contains(&g)) {
                    continue;
                }
                let ed = b.edge(e);
                let up = !b.coedge(c).rev;
                // (the end of a blend that runs out on this wall: without the blend the corner is where it starts)
                if let Some(&level) = other.and_then(|g| self.rounds.get(&g)) {
                    let (p, q) = (ed.curve.eval(ed.t0), ed.curve.eval(ed.t1));
                    let (zp, zq) = (self.z(p), self.z(q));
                    if (zp > z) != (zq > z) {
                        v.push((if (zp - level).abs() > (zq - level).abs() { p } else { q }, (zq > zp) == up));
                    }
                    continue;
                }
                let line = matches!(ed.curve, Curve::Line { .. });
                let k = if line { 1 } else { 24 };
                let pt = |i: usize| ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * i as f64 / k as f64);
                for i in 0..k {
                    let (p, q) = (pt(i), pt(i + 1));
                    let (zp, zq) = (self.z(p), self.z(q));
                    if (zp > z) == (zq > z) {
                        continue;
                    }
                    if !line || (self.ax.xy(p).0 - self.ax.xy(q).0).hypot(self.ax.xy(p).1 - self.ax.xy(q).1) > JOIN {
                        if self.bridge {
                            // (an end the bridge closes: only its place along the wall counts)
                            v.push((p + (q - p) * ((z - zp) / (zq - zp)), (zq > zp) == up));
                            continue;
                        }
                        return Err("a wall that does not end square");
                    }
                    v.push((p, (zq > zp) == up));
                }
            }
        }
        Ok(v)
    }

    /// The pieces of the section at height `z` on one wall. The face lies left of its boundary (seen from outside), so a
    /// coedge that runs down starts a piece and one that runs up ends it, travelling with the material on the left.
    fn pieces(&self, f: FaceId, z: f64, out: &mut Vec<Piece>) -> Result<(), &'static str> {
        let cs = self.crossings(f, z)?;
        let starts: Vec<Vec3> = cs.iter().filter(|c| !c.1).map(|c| c.0).collect();
        let ends: Vec<Vec3> = cs.iter().filter(|c| c.1).map(|c| c.0).collect();
        if starts.len() != ends.len() {
            return Err("a wall with an odd boundary");
        }
        // (`along`: how far the travel from a start to an end is)
        let mut pair = |along: &dyn Fn(P2, P2) -> f64, g: &dyn Fn(P2, P2) -> Result<Shape, &'static str>| -> Result<(), &'static str> {
            let mut free: Vec<P2> = ends.iter().map(|&e| self.ax.xy(e)).collect();
            for s in &starts {
                let a = self.ax.xy(*s);
                let Some(k) = (0..free.len()).filter(|&k| along(a, free[k]) > 1e-9).min_by(|&i, &j| along(a, free[i]).total_cmp(&along(a, free[j]))) else {
                    return Err("a wall whose boundary does not close");
                };
                let b = free.swap_remove(k);
                out.push(Piece { a, b, g: g(a, b)?, faces: vec![f] });
            }
            Ok(())
        };
        match self.m.kind(f) {
            Kind::Plane { n, .. } => {
                if starts.is_empty() {
                    return Err("a wall without ends");
                }
                let t = self.ax.z.cross(*n);
                let (tx, ty) = (t.dot(self.ax.x), t.dot(self.ax.y));
                pair(&|a, b| (b.0 - a.0) * tx + (b.1 - a.1) * ty, &|_, _| Ok(Shape::Line))
            }
            Kind::Cyl { o, r, convex, .. } => {
                let (c, r, ccw) = (self.ax.xy(*o), *r, *convex);
                if starts.is_empty() {
                    let a = (c.0 + r, c.1);
                    out.push(Piece { a, b: a, g: Shape::Circle { c, r, ccw }, faces: vec![f] });
                    return Ok(());
                }
                pair(&|a, b| if ccw { turn(angle(c, a), angle(c, b)) } else { turn(angle(c, b), angle(c, a)) }, &|_, _| Ok(Shape::Arc { c, r, ccw }))
            }
            _ => {
                let Surface::Extrusion { profile, .. } = &self.m.b.face(f).surface else { return Err("a curved wall") };
                let Curve::BSpline(c) = &**profile else { return Err("a curved wall") };
                if c.weights.as_ref().is_some_and(|w| w.iter().any(|x| (x - w[0]).abs() > 1e-12)) {
                    return Err("a rational spline wall");
                }
                let (&[s], &[e]) = (starts.as_slice(), ends.as_slice()) else { return Err("a spline wall in several pieces") };
                // the profile in the sketch plane
                let flat = BSplineCurve { degree: c.degree, knots: c.knots.clone(), ctrl: c.ctrl.iter().map(|&p| { let q = self.ax.xy(p); Vec3::new(q.0, q.1, 0.0) }).collect(), weights: None };
                let (a, b) = (self.ax.xy(s), self.ax.xy(e));
                let at = |p: P2| flat.closest_param(Vec3::new(p.0, p.1, 0.0));
                let (u0, u1) = (at(a), at(b));
                for (u, p) in [(u0, a), (u1, b)] {
                    let q = flat.eval(u);
                    if (q.x - p.0).hypot(q.y - p.1) > 1e-4 {
                        return Err("a spline wall off its profile");
                    }
                }
                if (u1 - u0).abs() < 1e-9 {
                    return Err("a closed spline wall");
                }
                let g = if u0 < u1 { flat.segment(u0, u1) } else { flat.segment(u1, u0).reversed() };
                out.push(Piece { a, b, g: Shape::Spline(Box::new(g.clamp_ends())), faces: vec![f] });
                Ok(())
            }
        }
    }

    /// The closed loops of the section at height `z`.
    fn section(&self, z: f64) -> Result<Vec<Vec<Piece>>, &'static str> {
        let mut ps: Vec<Piece> = vec![];
        for &f in &self.m.faces {
            if self.out.contains(&f) || !self.range.get(&f).is_some_and(|r| r.0 < z - 1e-9 && r.1 > z + 1e-9) {
                continue;
            }
            if self.is_wall(f) {
                self.pieces(f, z, &mut ps)?;
            } else if !self.bridge {
                return Err("a face that is neither along nor across");
            }
        }
        if ps.is_empty() {
            return Err("an empty section");
        }
        join(ps, self.bridge)
    }

    fn blend(&self, f: FaceId) -> Option<Blend> {
        let (m, nv) = (self.m, self.ax.z);
        // (a round can end on more than one level or wall: the pair it is tangent to)
        let (mut caps, mut walls): (Vec<(FaceId, EdgeId)>, Vec<(FaceId, EdgeId)>) = (vec![], vec![]);
        let ring = matches!(m.kind(f), Kind::Torus { .. } | Kind::Cone { .. });
        match m.kind(f) {
            Kind::Cyl { a, .. } if a.dot(nv).abs() < 1e-7 => {}
            Kind::Plane { n, .. } if n.dot(nv).abs() > 1e-6 && n.dot(nv).abs() < 1.0 - 1e-6 => {}
            Kind::Torus { a, .. } | Kind::Cone { a, .. } if par(*a, nv) => {}
            _ => return None,
        }
        for e in m.edges(f) {
            // (a rail runs at one height, whatever curve it is written as)
            let ed = m.b.edge(e);
            let z0 = self.z(ed.curve.eval(ed.t0));
            let flat = (1..=8).all(|i| (self.z(ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * i as f64 / 8.0)) - z0).abs() < 1e-6);
            if !flat || ring == matches!(m.curve(e), Curve::Line { .. }) {
                continue;
            }
            let Some(g) = m.across(e, f) else { continue };
            if self.is_level(g) {
                caps.push((g, e));
            } else if self.is_wall(g) && !self.out.contains(&g) {
                walls.push((g, e));
            }
        }
        let found = caps.iter().flat_map(|&c| walls.iter().map(move |&w| (c, w))).find_map(|(c, w)| self.blend_between(f, c, w));
        if debug() && found.is_none() {
            eprintln!("LAYERS_DEBUG {f:?} {}: no blend between the levels {caps:?} and the walls {walls:?}", m.kind(f).name());
        }
        found
    }

    /// `f` as the blend between a level and a wall, each given with the edge it shares with `f`.
    fn blend_between(&self, f: FaceId, (cg, ce): (FaceId, EdgeId), (wg, we): (FaceId, EdgeId)) -> Option<Blend> {
        let (m, nv) = (self.m, self.ax.z);
        let level = self.z(m.p0(ce));
        let ed = m.b.edge(we);
        let rail = m.curve(we).eval(0.5 * (ed.t0 + ed.t1));
        let tangent = |g: FaceId, p: Vec3| {
            let n = |f: FaceId| {
                let (u, v) = m.b.face(f).surface.closest_param(p);
                m.b.outward_normal(f, u, v)
            };
            n(f).cross(n(g)).len() < 1e-4
        };
        let (fillet, size) = match m.kind(f) {
            Kind::Cyl { r, .. } | Kind::Torus { minor: r, .. } => {
                if !tangent(wg, rail) || !tangent(cg, m.b.edge_mid(ce)) {
                    return None;
                }
                (true, *r)
            }
            _ => {
                // (how far each rail is from the other face)
                let dz = (self.z(rail) - level).abs();
                let c = m.b.edge_mid(ce);
                let dw = match m.kind(wg) {
                    Kind::Plane { n, d } => (n.dot(c) - d).abs(),
                    Kind::Cyl { o, a, r, .. } => (dist_to_line(c, *o, *a) - r).abs(),
                    _ => return None,
                };
                if (dz - dw).abs() > 1e-5 || dz < 1e-6 {
                    return None;
                }
                (false, dz)
            }
        };
        Some(Blend { faces: vec![f], fillet, size, cap: cg, wall: wg, level, at: rail + nv * (level - self.z(rail)) })
    }

    /// The loops of all layers, each over the heights it keeps its shape, with their nesting.
    fn runs(&self, levels: &[f64], rails: &[f64]) -> Result<Vec<Run>, &'static str> {
        let mut runs: Vec<Run> = vec![];
        for w in levels.windows(2) {
            let (lo, hi) = (w[0], w[1]);
            // (clear of the heights where blends start; the widest clear stretch first)
            let mut cuts: Vec<f64> = rails.iter().copied().filter(|z| *z > lo + JOIN && *z < hi - JOIN).chain([lo, hi]).collect();
            cuts.sort_by(f64::total_cmp);
            let mut mids: Vec<(f64, f64)> = cuts.windows(2).map(|c| (c[1] - c[0], 0.5 * (c[0] + c[1]))).filter(|c| c.0 > JOIN).collect();
            mids.sort_by(|a, b| b.0.total_cmp(&a.0));
            let mut got = Err("a layer without height");
            for (_, z) in mids.iter().take(4) {
                got = self.section(*z);
                if got.is_ok() {
                    break;
                }
            }
            let loops = got?;
            let polys: Vec<Vec<P2>> = loops
                .iter()
                .map(|l| {
                    let mut v = vec![];
                    l.iter().for_each(|p| sample(p, &mut v));
                    v
                })
                .collect();
            for (i, ps) in loops.iter().enumerate() {
                let outer = signed_area(&polys[i]) > 0.0;
                let level = (0..loops.len()).filter(|&j| j != i && encloses(&polys[j], polys[i][0])).count();
                if (level % 2 == 0) != outer {
                    return Err("loops that do not nest");
                }
                if let Some(r) = runs.iter_mut().find(|r| (r.zb - lo).abs() < 1e-9 && r.outer == outer && same_loop(&r.ps, ps)) {
                    r.zb = hi;
                    r.level = r.level.max(level);
                    // (the faces of each stretch: a wall can change its face from one layer to the next)
                    for p in r.ps.iter_mut() {
                        if let Some(q) = ps.iter().find(|q| matches!(q.g, Shape::Circle { .. }) || (near(q.a, p.a) && near(q.b, p.b))) {
                            for g in &q.faces {
                                if !p.faces.contains(g) {
                                    p.faces.push(*g);
                                }
                            }
                        }
                    }
                    continue;
                }
                runs.push(Run { ps: ps.clone(), za: lo, zb: hi, outer, level, poly: polys[i].clone() });
            }
        }
        Ok(runs)
    }
}

// ---------------------------------------------------------------- one outline and what is cut from it

fn reversed(p: &Piece) -> Piece {
    let g = match &p.g {
        Shape::Arc { c, r, ccw } => Shape::Arc { c: *c, r: *r, ccw: !ccw },
        Shape::Circle { c, r, ccw } => Shape::Circle { c: *c, r: *r, ccw: !ccw },
        Shape::Spline(c) => Shape::Spline(Box::new(c.reversed())),
        Shape::Line => Shape::Line,
    };
    Piece { a: p.b, b: p.a, g, faces: p.faces.clone() }
}

/// `p` in parts, cut at the points that lie on it (a line or an arc; a circle or a spline stays whole).
fn split(p: &Piece, at: &[P2]) -> Vec<Piece> {
    // where along the piece a point is, 0 to 1
    let place = |q: P2| -> Option<f64> {
        let t = match &p.g {
            Shape::Line => {
                let d = (p.b.0 - p.a.0, p.b.1 - p.a.1);
                let l2 = d.0 * d.0 + d.1 * d.1;
                let v = (q.0 - p.a.0, q.1 - p.a.1);
                if (d.0 * v.1 - d.1 * v.0).abs() / l2.sqrt() > JOIN {
                    return None;
                }
                (v.0 * d.0 + v.1 * d.1) / l2
            }
            Shape::Arc { c, r, ccw } => {
                if ((q.0 - c.0).hypot(q.1 - c.1) - r).abs() > JOIN {
                    return None;
                }
                let s = if *ccw { turn(angle(*c, p.a), angle(*c, q)) } else { turn(angle(*c, q), angle(*c, p.a)) };
                s / sweep_of(p)
            }
            _ => return None,
        };
        (t > 0.0 && t < 1.0 && !near(q, p.a) && !near(q, p.b)).then_some(t)
    };
    let mut cuts: Vec<(f64, P2)> = at.iter().filter_map(|&q| place(q).map(|t| (t, q))).collect();
    cuts.sort_by(|x, y| x.0.total_cmp(&y.0));
    cuts.dedup_by(|x, y| near(x.1, y.1));
    let mut out = vec![];
    let mut a = p.a;
    for q in cuts.into_iter().map(|c| c.1).chain([p.b]) {
        out.push(Piece { a, b: q, g: p.g.clone(), faces: p.faces.clone() });
        a = q;
    }
    out
}

/// What the outline `whole` holds that the outline `part` does not, as closed loops; `None` when `part` reaches past it.
/// The walls the two share drop out, and are noted on the pieces of `whole` (a layer can keep them in a face of its own).
fn minus(whole: &mut [Piece], poly: &[P2], part: &[Piece]) -> Option<Vec<Vec<Piece>>> {
    let corners = |v: &[Piece]| v.iter().map(|p| p.a).collect::<Vec<_>>();
    let (wc, pc) = (corners(whole), corners(part));
    let mut left: Vec<Piece> = part.iter().flat_map(|p| split(p, &wc)).collect();
    let mut out: Vec<Piece> = vec![];
    for w in whole.iter_mut() {
        for x in split(w, &pc) {
            match left.iter().position(|q| same_loop(std::slice::from_ref(q), std::slice::from_ref(&x))) {
                Some(k) => {
                    let q = left.swap_remove(k);
                    w.faces.extend(q.faces.iter().filter(|f| !w.faces.contains(f)).copied().collect::<Vec<_>>());
                }
                None => out.push(x),
            }
        }
    }
    for p in &left {
        let mut mid = vec![];
        sample(p, &mut mid);
        let m = if let Shape::Line = p.g { ((p.a.0 + p.b.0) / 2.0, (p.a.1 + p.b.1) / 2.0) } else { mid[mid.len() / 2] };
        if !encloses(poly, m) {
            return None;
        }
        out.push(reversed(p));
    }
    if out.is_empty() {
        return Some(vec![]);
    }
    join(out, false).ok()
}

/// Drawing effort: the lines and arcs to draw and the features they go into.
fn effort(runs: &[Run]) -> usize {
    3 * groups(runs).len() + runs.iter().map(|r| r.ps.len()).sum::<usize>()
}

/// The stack of outlines as one outline through the whole height and the pockets cut from it, when an outline holds all the
/// others and that is less to draw: a plate with a notch in its side is a plate and a cut, not three plates.
fn filled(runs: &[Run], lo: f64, hi: f64) -> Option<Vec<Run>> {
    let outer: Vec<usize> = (0..runs.len()).filter(|&i| runs[i].level == 0).collect();
    if outer.len() < 2 {
        return None;
    }
    let area = |r: &Run| signed_area(&r.poly).abs();
    let big = *outer.iter().max_by(|&&a, &&b| area(&runs[a]).total_cmp(&area(&runs[b])))?;
    let mut base = Run { ps: runs[big].ps.clone(), za: lo, zb: hi, outer: true, level: 0, poly: runs[big].poly.clone() };
    let mut out: Vec<Run> = vec![];
    let mut covered = 0.0;
    let mut order = outer.clone();
    order.sort_by(|&a, &b| runs[a].za.total_cmp(&runs[b].za));
    for (k, &i) in order.iter().enumerate() {
        let r = &runs[i];
        // (one outline at a time, from end to end)
        if k > 0 && (runs[order[k - 1]].zb - r.za).abs() > JOIN {
            return None;
        }
        covered += r.zb - r.za;
        if i == big || same_loop(&r.ps, &runs[big].ps) {
            for p in base.ps.iter_mut() {
                for q in r.ps.iter().filter(|q| matches!(q.g, Shape::Circle { .. }) || (near(q.a, p.a) && near(q.b, p.b))) {
                    p.faces.extend(q.faces.iter().filter(|f| !p.faces.contains(f)).copied().collect::<Vec<_>>());
                }
            }
            continue;
        }
        for l in minus(&mut base.ps, &runs[big].poly, &r.ps)? {
            let l = merged(l);
            let mut poly = vec![];
            l.iter().for_each(|p| sample(p, &mut poly));
            if signed_area(&poly) <= 0.0 {
                return None;
            }
            match out.iter_mut().find(|x| (x.zb - r.za).abs() < JOIN && same_loop(&x.ps, &l)) {
                Some(x) => {
                    x.zb = r.zb;
                    for (p, q) in x.ps.iter_mut().zip(&l) {
                        p.faces.extend(q.faces.iter().copied());
                    }
                }
                None => out.push(Run { ps: l, za: r.za, zb: r.zb, outer: false, level: 1, poly }),
            }
        }
    }
    if (covered - (hi - lo)).abs() > JOIN {
        return None;
    }
    out.push(base);
    for r in runs.iter().filter(|r| r.level > 0) {
        out.push(Run { ps: r.ps.clone(), za: r.za, zb: r.zb, outer: r.outer, level: r.level, poly: r.poly.clone() });
    }
    (effort(&out) < effort(runs)).then_some(out)
}

// ---------------------------------------------------------------- the document

fn draw(sk: &mut Sk, ps: &[Piece]) -> Vec<String> {
    if let [Piece { g: Shape::Circle { c, r, .. }, .. }] = ps {
        let pc = sk.point(c.0, c.1);
        return vec![sk.circle(&pc, *r)];
    }
    let pts: Vec<String> = ps.iter().map(|p| sk.point(p.a.0, p.a.1)).collect();
    ps.iter()
        .enumerate()
        .map(|(i, p)| {
            let (pa, pb) = (pts[i].clone(), pts[(i + 1) % pts.len()].clone());
            match &p.g {
                Shape::Line => sk.line(&pa, &pb, false),
                Shape::Arc { c, ccw, .. } | Shape::Circle { c, ccw, .. } => {
                    let pc = sk.point(c.0, c.1);
                    if *ccw {
                        sk.arc(&pc, &pa, &pb)
                    } else {
                        sk.arc(&pc, &pb, &pa)
                    }
                }
                Shape::Spline(c) => {
                    let n_ctrl = c.ctrl.len();
                    let ids: Vec<Json> = c
                        .ctrl
                        .iter()
                        .enumerate()
                        .map(|(k, q)| {
                            if k == 0 {
                                s(&pa)
                            } else if k + 1 == n_ctrl {
                                s(&pb)
                            } else {
                                s(&sk.point(q.x, q.y))
                            }
                        })
                        .collect();
                    let id = format!("cv{}", sk.entities.len() + 1);
                    sk.entities.push(Obj::new().put("type", "cvspline").put("id", id.as_str()).put("pts", arr(ids)).put("degree", n(c.degree as f64)).put("knots", arr(c.knots.iter().map(|&k| Json::Num(k)).collect())).build());
                    id
                }
            }
        })
        .collect()
}

/// Loops of one height range that go into one sketch.
struct Group {
    za: f64,
    zb: f64,
    level: usize,
    runs: Vec<usize>,
}

fn groups(runs: &[Run]) -> Vec<Group> {
    let mut order: Vec<usize> = (0..runs.len()).collect();
    order.sort_by(|&a, &b| runs[a].level.cmp(&runs[b].level).then(runs[a].za.total_cmp(&runs[b].za)).then(runs[a].zb.total_cmp(&runs[b].zb)));
    let mut out: Vec<Group> = vec![];
    for i in order {
        let r = &runs[i];
        // the loop just around it (over all of its height: it sits inside it in every layer)
        let parent = (0..runs.len())
            .filter(|&j| j != i && runs[j].level < r.level && runs[j].za < r.za + JOIN && runs[j].zb > r.zb - JOIN && encloses(&runs[j].poly, r.poly[0]))
            .max_by_key(|&j| runs[j].level);
        let fits = |g: &Group| {
            (g.za - r.za).abs() < JOIN
                && (g.zb - r.zb).abs() < JOIN
                && (g.level == r.level || parent.is_some_and(|p| runs[p].level + 1 == r.level && g.runs.contains(&p)))
        };
        match out.iter_mut().find(|g| fits(g)) {
            Some(g) => g.runs.push(i),
            None => out.push(Group { za: r.za, zb: r.zb, level: r.level, runs: vec![i] }),
        }
    }
    out
}

/// The holes that are native `hole` features, one per size and entry level; the faces they explain.
fn emit_holes(doc: &mut Doc, m: &Model, hs: &[Hole], centre: Vec3, items: &mut Vec<Item>, explained: &mut HashSet<FaceId>) {
    if hs.is_empty() {
        return;
    }
    let clear = holes::Bores::new(m);
    // a bore with nothing further along its line is one through hole, however many walls it pierces
    let mut done: Vec<bool> = vec![false; hs.len()];
    let mut hv: Vec<(usize, bool, Vec<FaceId>)> = vec![];
    for i in 0..hs.len() {
        if done[i] {
            continue;
        }
        done[i] = true;
        let h = &hs[i];
        let all = h.through && clear.clear(h);
        let mut faces = h.faces.clone();
        let mut first = i;
        if all && h.cbore.is_none() && h.csk.is_none() {
            for j in i + 1..hs.len() {
                let k = &hs[j];
                if !done[j] && k.through && k.cbore.is_none() && k.csk.is_none() && (k.d - h.d).abs() < 1e-6 && par(k.axis_in, h.axis_in) && dist_to_line(k.centre, h.centre, h.axis_in) < 1e-6 {
                    done[j] = true;
                    faces.extend(k.faces.iter().copied());
                    // (drilled from the outermost mouth)
                    if (k.centre - hs[first].centre).dot(hs[first].axis_in) < 0.0 && k.axis_in.dot(hs[first].axis_in) > 0.0 {
                        first = j;
                    }
                }
            }
        }
        hv.push((first, all, faces));
    }
    type Key = [i64; 13];
    let q = |v: f64| (v * 1e5).round() as i64;
    let key = |i: usize, all: bool| -> Key {
        let h = &hs[i];
        let (cd, ch) = h.cbore.unwrap_or((0.0, 0.0));
        let (sd, sa, _) = h.csk.unwrap_or((0.0, 0.0, 0.0));
        [q(h.axis_in.x), q(h.axis_in.y), q(h.axis_in.z), q(h.centre.dot(h.axis_in)), q(h.d), all as i64, if all { 0 } else { q(h.depth) }, h.tip as i64, q(cd), q(ch), q(sd), q(sa), 0]
    };
    let mut gs: Vec<(Key, Vec<usize>)> = vec![];
    for (k, (i, all, _)) in hv.iter().enumerate() {
        let ky = key(*i, *all);
        match gs.iter_mut().find(|g| g.0 == ky) {
            Some(g) => g.1.push(k),
            None => gs.push((ky, vec![k])),
        }
    }
    for (_, ks) in gs {
        let (i0, all, _) = &hv[ks[0]];
        let h0 = &hs[*i0];
        let ax = Axes::new(h0.axis_in, centre);
        let plane = doc.plane(&ax, ax.level(h0.centre));
        let sid = doc.tree.ids.next();
        let mut sk = Sk::new(sid.clone(), plane);
        let mut faces = vec![];
        for &k in &ks {
            let c = ax.xy(hs[hv[k].0].centre);
            let p = sk.point(c.0, c.1);
            sk.point_entity(&p);
            faces.extend(hv[k].2.iter().copied());
        }
        doc.tree.push(sk.json());
        let hid = doc.tree.ids.next();
        let kind = h0.kind();
        let mut o = Obj::new().put("type", "hole").put("id", hid.as_str()).put("sketch", sid.as_str()).put("kind", if kind == "csk" { "countersink" } else { kind }).put("diameter", n(h0.d));
        o = if *all { o.put("end", "through") } else { o.put("end", "blind").put("depth", n(h0.depth)) };
        if h0.tip {
            o = o.put("tip", true);
        }
        if h0.axis_in.dot(ax.z) > 0.0 {
            o = o.put("flip", true);
        }
        if let Some((d, t)) = h0.cbore {
            o = o.put("cboreDiameter", n(d)).put("cboreDepth", n(t));
        }
        if let Some((d, a, _)) = h0.csk {
            o = o.put("cskDiameter", n(d)).put("cskAngle", n(a));
        }
        doc.tree.push(o.build());
        explained.extend(faces.iter().copied());
        let params = Obj::new().put("diameter", h0.d).put("through", *all).put("depth", if *all { Json::Null } else { Json::Num(h0.depth) }).put("count", ks.len() as f64).build();
        items.push(Item { id: hid, ty: "hole", kind: kind.into(), faces, confidence: 0.9, params });
    }
}

/// How many faces of each kind are in the way, for the reason.
fn kinds(m: &Model, fs: &[FaceId], what: &str) -> String {
    let mut n = std::collections::BTreeMap::<&str, usize>::new();
    fs.iter().for_each(|&f| *n.entry(m.kind(f).name()).or_default() += 1);
    format!("{} {what}", n.iter().map(|(k, c)| format!("{c} {k}")).collect::<Vec<_>>().join(", "))
}

/// The document so far and what it explains.
#[derive(Clone)]
struct Built {
    doc: Doc,
    items: Vec<Item>,
    explained: HashSet<FaceId>,
}

/// The levels and the reader of `m` along `ax`, with the blends between levels and walls taken into account.
fn reader<'a>(m: &'a Model<'a>, ax: Axes, taken: &'a HashSet<FaceId>, bridge: bool, with_blends: bool) -> Result<(Reader<'a>, Vec<Blend>, Vec<f64>, Vec<f64>), String> {
    let range: HashMap<FaceId, (f64, f64)> = m.faces.iter().map(|&f| (f, Reader::z_range(m, &ax, f))).collect();
    let mut rd = Reader { m, ax, out: taken, own: range.clone(), rounds: HashMap::new(), range, bridge };
    // blends between a level and a wall: the wall runs on to the level without them
    let mut blends: Vec<Blend> = if with_blends { m.faces.iter().filter(|f| !taken.contains(f) && !rd.is_wall(**f) && !rd.is_level(**f)).filter_map(|&f| rd.blend(f)).collect() } else { vec![] };
    let mut in_blend: HashSet<FaceId> = blends.iter().flat_map(|b| b.faces.iter().copied()).collect();
    for &f in &m.faces {
        // the ball in a corner of three rounds of one radius
        let Kind::Sphere { r, .. } = m.kind(f) else { continue };
        let nb = m.b.face_neighbors(f);
        if !in_blend.contains(&f) && !nb.is_empty() {
            if let Some(b) = blends.iter_mut().find(|b| b.fillet && (b.size - r).abs() < 1e-6 && nb.contains(&b.faces[0])) {
                b.faces.push(f);
                in_blend.insert(f);
            }
        }
    }
    let mut rails = vec![];
    for b in &blends {
        let (lo, hi) = rd.range[&b.wall];
        rails.extend([lo, hi]);
        rd.range.insert(b.wall, (lo.min(b.level), hi.max(b.level)));
        // (and so do the walls beside it, that end on the blend's own ends)
        let (r0, r1) = (rd.own[&b.faces[0]].0, rd.own[&b.faces[0]].1);
        for g in m.b.face_neighbors(b.faces[0]) {
            if g != b.wall && rd.is_wall(g) {
                let (lo, hi) = rd.range[&g];
                let inside = |z: f64| z > r0 + JOIN && z < r1 - JOIN;
                rd.range.insert(g, (if inside(lo) { lo.min(b.level) } else { lo }, if inside(hi) { hi.max(b.level) } else { hi }));
            }
        }
    }
    rd.rounds = blends.iter().flat_map(|b| b.faces.iter().map(|&f| (f, b.level))).collect();
    let other: Vec<FaceId> = m.faces.iter().copied().filter(|f| !taken.contains(f) && !in_blend.contains(f) && !rd.is_wall(*f) && !rd.is_level(*f)).collect();
    if !other.is_empty() && !bridge {
        return Err(kinds(m, &other, "neither along it nor across"));
    }
    for f in &other {
        rails.extend([rd.range[f].0, rd.range[f].1]);
    }
    let mut levels: Vec<f64> = m.faces.iter().filter(|f| !taken.contains(f) && rd.is_level(**f)).map(|&f| rd.range[&f].0).collect();
    levels.sort_by(f64::total_cmp);
    levels.dedup_by(|a, b| (*a - *b).abs() < JOIN);
    // (the faces of blends do not count in a section: it is taken clear of them)
    for f in &in_blend {
        rd.range.remove(f);
    }
    Ok((rd, blends, levels, rails))
}

/// How the runs of one direction go into the document.
struct Part<'p> {
    runs: &'p [Run],
    /// The runs of a tool that cuts, not of material.
    cuts: bool,
    /// The end levels of the body (a cut from one to the other goes through all); none for a side tool.
    span: Option<(f64, f64)>,
    /// The levels where a side tool comes out of the body.
    open: &'p [f64],
}

/// One sketch and one extrude per height range. Each wall's (feature, entity) name and the ends of each extrusion
/// (feature, adds, level of the sketch, level of the other end, outline) are added to the lists.
#[allow(clippy::type_complexity)]
fn emit_runs(b: &mut Built, ax: &Axes, part: &Part, names: &mut HashMap<FaceId, (String, String)>, ends: &mut Vec<(String, bool, f64, f64, Vec<P2>)>) {
    let at = |z: f64, l: f64| (z - l).abs() < JOIN;
    for g in groups(part.runs) {
        let add = (g.level % 2 == 0) != part.cuts;
        // a cut is sketched where it opens: at the bottom when it goes in from there
        let (up, through) = match part.span {
            Some((lo, hi)) => (!add && at(g.za, lo) && !at(g.zb, hi), !add && at(g.za, lo) && at(g.zb, hi)),
            None => (!add && part.open.iter().any(|&l| at(g.za, l)) && !part.open.iter().any(|&l| at(g.zb, l)), false),
        };
        let level = if add || up { g.za } else { g.zb };
        let plane = b.doc.plane(ax, level);
        let sid = b.doc.tree.ids.next();
        let mut sk = Sk::new(sid.clone(), plane);
        let mut ents: Vec<(Vec<FaceId>, String)> = vec![];
        for &i in &g.runs {
            for (e, p) in draw(&mut sk, &part.runs[i].ps).into_iter().zip(&part.runs[i].ps) {
                ents.push((p.faces.clone(), e));
            }
        }
        b.doc.tree.push(sk.json());
        let eid = b.doc.tree.ids.next();
        b.doc.tree.push(extrude(&eid, &sid, if add { "add" } else { "cut" }, g.zb - g.za, up, through));
        let mut faces = vec![];
        for (fs, e) in ents {
            for f in fs {
                names.entry(f).or_insert((eid.clone(), e.clone()));
                faces.push(f);
            }
        }
        // (its first sketch loop stands for the outline: where a level lies on this extrusion)
        ends.push((eid.clone(), add, level, if add || up { g.zb } else { g.za }, part.runs[g.runs[0]].poly.clone()));
        faces.sort();
        faces.dedup();
        let kind = if !add {
            "pocket"
        } else if part.span.is_some_and(|s| at(g.za, s.0)) {
            "base"
        } else {
            "boss"
        };
        let params = Obj::new().put("from", g.za).put("to", g.zb).put("depth", g.zb - g.za).put("loops", g.runs.len() as f64).put("nesting", g.level as f64).build();
        // (the faces of a side tool are those of the tool, not of the body)
        if part.span.is_some() {
            b.explained.extend(faces.iter().copied());
        } else {
            faces.clear();
        }
        b.items.push(Item { id: eid, ty: "extrude", kind: kind.into(), faces, confidence: 0.9, params });
    }
}

/// The body as layers along `d`; the reason when it is not. With `bridge` its side pockets and side bosses are read
/// past, and the document is that of the body without them.
fn analyze(m: &Model, hs: &[Hole], taken: &HashSet<FaceId>, d: Vec3, centre: Vec3, bridge: bool) -> Result<Vec<Built>, String> {
    let (rd, blends, levels, rails) = reader(m, Axes::new(d, centre), taken, bridge, true)?;
    if levels.len() < 2 {
        return Err("no two levels".into());
    }
    let (zmin, zmax) = (levels[0], *levels.last().unwrap());
    if !bridge && rd.range.iter().any(|(f, r)| !taken.contains(f) && (r.0 < zmin - JOIN || r.1 > zmax + JOIN)) {
        return Err("a face beyond the end levels".into());
    }
    let runs = rd.runs(&levels, &rails)?;
    let one = filled(&runs, zmin, zmax);
    Ok(one.iter().chain([&runs]).map(|r| document(&rd, hs, taken, &blends, r, (zmin, zmax), centre)).collect())
}

/// The document of the layers `runs`: the extrusions, the holes, the blends.
fn document(rd: &Reader, hs: &[Hole], taken: &HashSet<FaceId>, blends: &[Blend], runs: &[Run], (zmin, zmax): (f64, f64), centre: Vec3) -> Built {
    let m = rd.m;
    let mut b = Built { doc: Doc::default(), items: vec![], explained: HashSet::new() };
    let mut names: HashMap<FaceId, (String, String)> = HashMap::new();
    let mut ends = vec![];
    emit_runs(&mut b, &rd.ax, &Part { runs, cuts: false, span: Some((zmin, zmax)), open: &[] }, &mut names, &mut ends);
    // the levels are where the layers end
    b.explained.extend(m.faces.iter().copied().filter(|&f| !taken.contains(&f) && rd.is_level(f)));

    emit_holes(&mut b.doc, m, hs, centre, &mut b.items, &mut b.explained);

    // blends, one feature per kind and size
    let mut sizes: Vec<(bool, f64)> = vec![];
    for x in blends {
        if !sizes.iter().any(|s| s.0 == x.fillet && (s.1 - x.size).abs() < 1e-6) {
            sizes.push((x.fillet, x.size));
        }
    }
    for (fillet, size) in sizes {
        let (mut edges, mut faces) = (vec![], vec![]);
        for x in blends.iter().filter(|x| x.fillet == fillet && (x.size - size).abs() < 1e-6) {
            let Some((we, wn)) = names.get(&x.wall) else { continue };
            // the level's face: an end of the wall's own extrusion, else of the one it stands on. The end that faces the
            // way the level does: the top of the layer below and the bottom of the one above are at the same height
            let own = ends.iter().find(|e| e.0 == *we);
            let up = matches!(m.kind(x.cap), Kind::Plane { n, .. } if n.dot(rd.ax.z) > 0.0);
            let end = |e: &(String, bool, f64, f64, Vec<P2>)| {
                let (c0, c1) = if e.1 { (!up, up) } else { (false, up == (e.3 < e.2)) };
                if c1 && (e.3 - x.level).abs() < JOIN {
                    Some(format!("{}.C1", e.0))
                } else if c0 && (e.2 - x.level).abs() < JOIN {
                    Some(format!("{}.C0", e.0))
                } else {
                    None
                }
            };
            let cap = own.and_then(end).or_else(|| {
                let p = m.b.edge_mid(m.edges(x.cap)[0]);
                ends.iter().filter(|e| e.1 && encloses(&e.4, rd.ax.xy(p))).find_map(end).or_else(|| ends.iter().find_map(end))
            });
            let Some(cap) = cap else { continue };
            edges.push(Obj::new().put("faces", arr(vec![s(&cap), s(&format!("{we}.S.{wn}"))])).put("at", vec3(x.at)).build());
            faces.extend(x.faces.iter().copied());
        }
        if edges.is_empty() {
            continue;
        }
        let id = b.doc.tree.ids.next();
        let ty = if fillet { "fillet" } else { "chamfer" };
        let o = Obj::new().put("type", ty).put("id", id.as_str());
        let o = if fillet { o.put("radius", n(size)) } else { o.put("chamferType", "equal").put("distance", n(size)) };
        b.doc.tree.push(o.put("edges", arr(edges)).build());
        b.explained.extend(faces.iter().copied());
        b.items.push(Item { id, ty, kind: ty.into(), faces, confidence: 0.85, params: Obj::new().put(if fillet { "radius" } else { "distance" }, size).build() });
    }
    b
}

// ---------------------------------------------------------------- side pockets and bosses

/// The most pieces of difference looked at: a base shape that leaves more is not the body's.
const TOOLS: usize = 60;

/// Pieces of the difference between the body and its base shape that go into the document together.
enum Tool {
    /// Along one direction; `open` are the levels where a piece ends on the base shape, not on the body.
    Along { ax: Axes, cuts: bool, runs: Vec<Run>, open: Vec<f64> },
    /// Turned about an axis: the half sections.
    About { axis: Axis, cuts: bool, loops: Vec<Vec<Piece>> },
}

/// The directions a piece can run along: its faces' own, and across every two of its planes (a slot whose ends both lie on
/// curved faces of the base shape has no face across it).
fn tool_directions(m: &Model, own: &HashSet<FaceId>) -> Vec<Vec3> {
    let mut ds = directions(m, 0);
    let ns: Vec<Vec3> = m.faces.iter().filter_map(|&f| if let Kind::Plane { n, .. } = m.kind(f) { Some((own.contains(&f), *n)) } else { None }).filter(|x| x.0).map(|x| x.1).chain(ds.clone()).collect();
    for (i, a) in ns.iter().enumerate() {
        for b in &ns[i + 1..] {
            let c = a.cross(*b);
            if c.len() > 1e-3 && ds.len() < 12 && !ds.iter().any(|d| par(*d, c.normalize())) {
                ds.push(c.normalize());
            }
        }
    }
    ds
}

/// A lump of difference as layers or turned: `own` faces are the body's and must be read; the others are where the piece
/// was cut off by the base shape, and only bound it.
fn tool(m: &Model, own: &HashSet<FaceId>, cuts: bool, centre: Vec3) -> Result<Tool, String> {
    let none = HashSet::new();
    let mut why = "a side shape without a direction".to_string();
    let mut best: Option<(usize, Tool)> = None;
    for d in tool_directions(m, own) {
        let ax = Axes::new(d, centre);
        let Ok((rd, _, mut levels, rails)) = reader(m, ax, &none, true, false) else { continue };
        let other: Vec<FaceId> = m.faces.iter().copied().filter(|f| own.contains(f) && !rd.is_wall(*f) && !rd.is_level(*f)).collect();
        if !other.is_empty() {
            why = kinds(m, &other, "neither along the side shape nor across");
            continue;
        }
        let ext = rd.own.values().fold((f64::INFINITY, f64::NEG_INFINITY), |a, r| (a.0.min(r.0), a.1.max(r.1)));
        let mut open: Vec<f64> = m.faces.iter().filter(|f| !own.contains(f) && rd.is_level(**f)).map(|f| rd.own[f].0).collect();
        for z in [ext.0, ext.1] {
            if !levels.iter().any(|l| (l - z).abs() < JOIN) {
                levels.push(z);
                open.push(z);
            }
        }
        // (a level face of the body at the same height: the tool ends there)
        open.retain(|&z| !m.faces.iter().any(|f| own.contains(f) && rd.is_level(*f) && (rd.own[f].0 - z).abs() < JOIN));
        levels.sort_by(f64::total_cmp);
        match rd.runs(&levels, &rails) {
            Ok(runs) => {
                let size = runs.iter().map(|r| 2 + r.ps.len()).sum::<usize>();
                if best.as_ref().is_none_or(|b| size < b.0) {
                    best = Some((size, Tool::Along { ax: rd.ax.clone(), cuts, runs, open }));
                }
            }
            Err(e) => why = e.into(),
        }
    }
    if let Some((_, t)) = best {
        return Ok(t);
    }
    // turned: the body's own faces about one axis, the outline closed over the base shape's side
    for axis in crate::turned::axes(m, &none, centre) {
        if m.faces.iter().any(|&f| own.contains(&f) && !crate::turned::about(m, f, &axis)) {
            continue;
        }
        let Ok(ps) = crate::turned::pieces(m, &none, &axis) else { continue };
        if let Ok(loops) = half_section(ps, true) {
            return Ok(Tool::About { axis, cuts, loops });
        }
    }
    Err(why)
}

/// The closed outlines of a half section. Where it reaches the axis it is closed along it: from each end there to the next
/// start. With `bridge` one gap left is closed straight.
fn half_section(mut ps: Vec<Piece>, bridge: bool) -> Result<Vec<Vec<Piece>>, String> {
    let line = |a: P2, b: P2| Piece { a, b, g: Shape::Line, faces: vec![] };
    let mut ends: Vec<P2> = ps.iter().map(|p| p.b).filter(|p| p.1 == 0.0).collect();
    let mut starts: Vec<P2> = ps.iter().map(|p| p.a).filter(|p| p.1 == 0.0).collect();
    if ends.len() != starts.len() {
        return Err("a half section open at the axis".into());
    }
    ends.sort_by(|a, b| a.0.total_cmp(&b.0));
    starts.sort_by(|a, b| a.0.total_cmp(&b.0));
    ps.extend(ends.into_iter().zip(starts).map(|(a, b)| line(a, b)));
    // (the edges of a file can miss each other by more than the join allows: a line ends where the arc it meets does)
    let (at, bt): (Vec<P2>, Vec<P2>) = ps.iter().filter(|p| !matches!(p.g, Shape::Line)).map(|p| (p.a, p.b)).unzip();
    let snap = |p: P2, to: &[P2]| to.iter().copied().find(|q| !near(*q, p) && (q.0 - p.0).hypot(q.1 - p.1) < 1e-3).unwrap_or(p);
    let (sa, sb): (Vec<P2>, Vec<P2>) = ps.iter().map(|p| (p.a, p.b)).unzip();
    for p in ps.iter_mut().filter(|p| matches!(p.g, Shape::Line)) {
        if !sb.iter().any(|q| near(*q, p.a)) {
            p.a = snap(p.a, &bt);
        }
        if !sa.iter().any(|q| near(*q, p.b)) {
            p.b = snap(p.b, &at);
        }
    }
    if bridge {
        let end: Vec<P2> = ps.iter().map(|p| p.b).filter(|e| !ps.iter().any(|q| near(q.a, *e))).collect();
        let start: Vec<P2> = ps.iter().map(|p| p.a).filter(|s| !ps.iter().any(|q| near(q.b, *s))).collect();
        if let ([a], [b]) = (&end[..], &start[..]) {
            ps.push(line(*a, *b));
        }
    }
    let loops = join(ps, bridge)?;
    let area = |l: &[Piece]| {
        let mut v = vec![];
        l.iter().for_each(|p| sample(p, &mut v));
        signed_area(&v)
    };
    if loops.iter().filter(|l| area(l) > 0.0).count() != 1 {
        return Err("a half section of several outlines".into());
    }
    Ok(loops)
}

/// One sketch and one revolve about `axis`; the faces its lines were read from.
fn emit_turned(b: &mut Built, axis: &Axis, loops: &[Vec<Piece>], op: &str) -> Vec<FaceId> {
    let plane = b.doc.plane(&axis.plane, axis.level());
    let sid = b.doc.tree.ids.next();
    let mut sk = Sk::new(sid.clone(), plane);
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    // (drawn in the sketch plane, where the half section may be a mirror image)
    let (x, y, z) = (axis.xy((0.0, 0.0)), axis.xy((1.0, 0.0)), axis.xy((0.0, 1.0)));
    let turned_over = (y.0 - x.0) * (z.1 - x.1) - (y.1 - x.1) * (z.0 - x.0) < 0.0;
    let mut faces = vec![];
    for l in loops {
        let flat: Vec<Piece> = l
            .iter()
            .map(|p| {
                lo = lo.min(p.a.0);
                hi = hi.max(p.a.0);
                faces.extend(p.faces.iter().copied());
                let g = match &p.g {
                    Shape::Arc { c, r, ccw } => Shape::Arc { c: axis.xy(*c), r: *r, ccw: *ccw != turned_over },
                    Shape::Circle { c, r, ccw } => Shape::Circle { c: axis.xy(*c), r: *r, ccw: *ccw != turned_over },
                    g => g.clone(),
                };
                Piece { a: axis.xy(p.a), b: axis.xy(p.b), g, faces: vec![] }
            })
            .collect();
        draw(&mut sk, &flat);
    }
    let (p, q) = (axis.xy((lo, 0.0)), axis.xy((hi, 0.0)));
    let (p, q) = (sk.point(p.0, p.1), sk.point(q.0, q.1));
    let line = sk.line(&p, &q, true);
    b.doc.tree.push(sk.json());
    let id = b.doc.tree.ids.next();
    b.doc.tree.push(revolve(&id, &sid, op, &line));
    let params = Obj::new().put("axis", vec3(axis.a)).put("segments", loops.iter().map(|l| l.len()).sum::<usize>() as f64).build();
    b.items.push(Item { id, ty: "revolve", kind: if op == "cut" { "pocket" } else { "base" }.into(), faces: vec![], confidence: 0.9, params });
    faces
}

/// The body as a turned shape about `axis`; with `bridge`, without what is not turned about it.
fn turned(m: &Model, hs: &[Hole], taken: &HashSet<FaceId>, axis: &Axis, centre: Vec3, bridge: bool) -> Result<Built, String> {
    let other: Vec<FaceId> = m.faces.iter().copied().filter(|&f| !taken.contains(&f) && !crate::turned::about(m, f, axis)).collect();
    if !bridge && !other.is_empty() {
        return Err(kinds(m, &other, "not turned about it"));
    }
    // (a bore along the axis is a hole when the outline closes without it, else a line of the outline)
    let along = |h: &Hole| par(h.axis_in, axis.a) && dist_to_line(h.centre, axis.o, axis.a) < JOIN;
    let section = |taken: &HashSet<FaceId>, bridge: bool| half_section(crate::turned::pieces(m, taken, axis)?, bridge);
    let whole = section(taken, false);
    let (drawn, loops) = if whole.is_err() && hs.iter().any(along) {
        let own: HashSet<FaceId> = hs.iter().filter(|h| along(h)).flat_map(|h| h.faces.iter().copied()).collect();
        (true, section(&taken.difference(&own).copied().collect(), bridge)?)
    } else if bridge {
        (false, section(taken, true)?)
    } else {
        (false, whole?)
    };
    let hs: Vec<Hole> = hs.iter().filter(|h| !drawn || !along(h)).cloned().collect();
    let mut b = Built { doc: Doc::default(), items: vec![], explained: HashSet::new() };
    let faces = emit_turned(&mut b, axis, &loops, "add");
    b.explained.extend(faces.iter().copied());
    b.items.last_mut().unwrap().faces = faces;
    emit_holes(&mut b.doc, m, &hs, centre, &mut b.items, &mut b.explained);
    Ok(b)
}

/// A base shape with pockets and bosses from other directions: the base `b` was read past them; it is rebuilt, and what
/// it has too much or too little is read piece by piece.
fn with_sides(m: &Model, mut b: Built, centre: Vec3) -> Result<Recognition, String> {
    if debug() {
        b.doc.tree.feats.iter().for_each(|f| eprintln!("LAYERS_DEBUG {}", ck_json::to_string(f)));
    }
    let (mut base, mut errs) = crate::rebuild::rebuild(&b.doc.tree.feats)?;
    // (a blend that does not build is left out: what it adds or takes is read as a side piece)
    let blend = |f: &Json| matches!(f.get_str("type"), Some("fillet" | "chamfer"));
    let failed: Vec<String> = b.doc.tree.feats.iter().filter(|f| blend(f)).filter_map(|f| f.get_str("id")).filter(|id| errs.iter().any(|e| e.starts_with(&format!("{id}:")))).map(String::from).collect();
    if !failed.is_empty() && failed.len() == errs.len() {
        b.doc.tree.feats.retain(|f| !f.get_str("id").is_some_and(|id| failed.iter().any(|x| x == id)));
        b.items.retain(|i| !failed.contains(&i.id));
        (base, errs) = crate::rebuild::rebuild(&b.doc.tree.feats)?;
    }
    let Some(base) = base else { return Err("the base shape does not build".into()) };
    if let Some(e) = errs.first() {
        return Err(format!("the base shape does not build ({e})"));
    }
    let vol = |b: &ck_topo::body::Body| ck_topo::mass::mass_props(b).volume;
    let v0 = vol(m.b);
    let mut tools: Vec<Tool> = vec![];
    let here = ck_ops::contain::Containment::new(m.b, 1e-6);
    // (what is missing first: a pocket can go into a boss)
    for cuts in [false, true] {
        let (x, y) = if cuts { (&base, m.b) } else { (m.b, &base) };
        let diff = ck_ops::boolean::boolean(x, y, ck_ops::boolean::Op::Cut, 1e-6).map_err(|_| "the base shape cannot be compared with the body".to_string())?;
        if diff.no_effect && !cuts {
            return Err("the base shape misses the body".into());
        }
        if diff.no_effect || diff.body.num_faces() == 0 {
            continue;
        }
        if vol(&diff.body).abs() > 0.5 * v0 {
            return Err("the base shape is far from the body".into());
        }
        let lumps: Vec<_> = diff.body.lump_ids().collect();
        if lumps.len() + tools.len() > TOOLS {
            return Err(format!("the base shape leaves {} pieces", lumps.len()));
        }
        for l in lumps {
            let piece = ck_ops::interference::extract_lump(&diff.body, l);
            if vol(&piece).abs() < 1e-9 * v0.max(1.0) {
                continue;
            }
            let pm = Model::analytic(&piece);
            let own: HashSet<FaceId> = pm.faces.iter().copied().filter(|&f| ck_ops::draft::interior_point(&piece, f, 1e-6).is_none_or(|(p, _)| here.classify_point(p, 1e-5) == ck_ops::contain::Loc::On)).collect();
            let t = tool(&pm, &own, cuts, centre).map_err(|e| {
                let (lo, hi) = piece.bbox();
                let c = (lo + hi) * 0.5;
                format!("{} at ({:.2}, {:.2}, {:.2}): {e}", if cuts { "a side pocket" } else { "a side boss" }, c.x, c.y, c.z)
            })?;
            // (pieces of one direction go into the document together: those of one height range share a sketch; a turned
            // piece the base shape cuts in several, a chamfer over the corners of a hexagon, is one)
            let mut t = Some(t);
            for o in tools.iter_mut() {
                match (o, t.as_mut()) {
                    (Tool::Along { ax, cuts, runs, open }, Some(Tool::Along { ax: ax2, cuts: c2, runs: r2, open: o2 })) if cuts == c2 && (ax.z - ax2.z).len() < 1e-9 => {
                        runs.append(r2);
                        open.append(o2);
                    }
                    (Tool::About { axis, cuts, loops }, Some(Tool::About { axis: a2, cuts: c2, loops: l2 })) if cuts == c2 && par(axis.a, a2.a) && dist_to_line(a2.o, axis.o, axis.a) < JOIN && loops.len() == l2.len() && loops.iter().zip(&*l2).all(|(x, y)| same_loop(x, y)) => {}
                    _ => continue,
                }
                t = None;
                break;
            }
            tools.extend(t);
        }
    }
    Ok(with_tools(m, b, &tools))
}

/// The base shape with its side pieces.
fn with_tools(m: &Model, mut b: Built, tools: &[Tool]) -> Recognition {
    let (mut names, mut ends) = (HashMap::new(), vec![]);
    for t in tools {
        match t {
            Tool::Along { ax, cuts, runs, open } => emit_runs(&mut b, ax, &Part { runs, cuts: *cuts, span: None, open }, &mut names, &mut ends),
            Tool::About { axis, cuts, loops } => {
                emit_turned(&mut b, axis, loops, if *cuts { "cut" } else { "add" });
            }
        }
    }
    // (the pieces are the whole difference, so the faces they leave are explained when the rebuild is the body; that is
    // for the comparison to say)
    if !tools.is_empty() {
        b.explained.extend(m.faces.iter().copied());
    }
    finish(&m.faces, b.doc.tree, b.items, b.explained, "layers and sides", None)
}

/// The side pieces when all the base shape leaves are round bores (a pin hole across a shaft): read from the faces
/// themselves, without the difference, which takes long when most of the base shape's surface is the body's.
fn bores(m: &Model, b: &Built, centre: Vec3) -> Option<Vec<Tool>> {
    let mut left: Vec<FaceId> = m.faces.iter().copied().filter(|f| !b.explained.contains(f)).collect();
    let mut tools: Vec<Tool> = vec![];
    while let Some((o, a, r)) = left.iter().find_map(|&f| if let Kind::Cyl { o, a, r, convex: false } = m.kind(f) { Some((*o, *a, *r)) } else { None }) {
        if tools.len() >= TOOLS {
            return None;
        }
        let walls: Vec<FaceId> = left.iter().copied().filter(|&f| matches!(m.kind(f), Kind::Cyl { o: o2, a: a2, r: r2, convex: false } if par(a, *a2) && dist_to_line(*o2, o, a) < JOIN && (r - r2).abs() < JOIN)).collect();
        let ax = Axes::new(a, centre);
        let (za, zb) = walls.iter().map(|&f| Reader::z_range(m, &ax, f)).fold((f64::INFINITY, f64::NEG_INFINITY), |x, y| (x.0.min(y.0), x.1.max(y.1)));
        // the floor: a face across the bore at one of its ends
        let mut open = vec![za, zb];
        let floors: Vec<FaceId> = left.iter().copied().filter(|&f| matches!(m.kind(f), Kind::Plane { n, .. } if par(*n, a)) && m.edges(f).iter().any(|&e| m.across(e, f).is_some_and(|g| walls.contains(&g)))).collect();
        for &f in &floors {
            let z = Reader::z_range(m, &ax, f).0;
            open.retain(|o| (o - z).abs() > JOIN);
        }
        left.retain(|f| !walls.contains(f) && !floors.contains(f));
        // (past the wall it comes out of, to a round number: an end that only touches a curved wall leaves slivers)
        let step = 10f64.powf(r.log10().floor());
        let past = |z: f64, s: f64| if open.contains(&z) { s * ((s * z + 0.1 * r) / step).ceil() * step } else { z };
        let (za, zb) = (past(za, -1.0), past(zb, 1.0));
        let open = [za, zb].into_iter().filter(|z| !floors.iter().any(|&f| (Reader::z_range(m, &ax, f).0 - z).abs() < JOIN)).collect();
        let c = ax.xy(o);
        let start = (c.0 + r, c.1);
        let ps = vec![Piece { a: start, b: start, g: Shape::Circle { c, r, ccw: true }, faces: walls }];
        let mut poly = vec![];
        sample(&ps[0], &mut poly);
        tools.push(Tool::Along { ax, cuts: true, runs: vec![Run { ps, za, zb, outer: true, level: 0, poly }], open });
    }
    (left.is_empty() && !tools.is_empty()).then_some(tools)
}

/// The directions worth trying: those along or across which the most faces lie, with at least `least` faces across.
fn directions(m: &Model, least: usize) -> Vec<Vec3> {
    let mut ds: Vec<Vec3> = vec![];
    for &f in &m.faces {
        let d = match m.kind(f) {
            Kind::Plane { n, .. } => *n,
            Kind::Cyl { a, .. } | Kind::Cone { a, .. } => *a,
            _ => continue,
        };
        if !ds.iter().any(|x| par(*x, d)) {
            ds.push(d);
        }
    }
    // (a part with many tilted faces: the first few directions by size of their plane faces are enough)
    let count = |d: Vec3| {
        let (mut fit, mut across) = (0usize, 0usize);
        for &f in &m.faces {
            match m.kind(f) {
                Kind::Plane { n, .. } if par(*n, d) => {
                    fit += 1;
                    across += 1;
                }
                Kind::Plane { n, .. } if n.dot(d).abs() < 1e-7 => fit += 1,
                Kind::Cyl { a, .. } if par(*a, d) => fit += 1,
                Kind::Other("extrusion") if matches!(&m.b.face(f).surface, Surface::Extrusion { dir, .. } if par(dir.normalize(), d)) => fit += 1,
                _ => {}
            }
        }
        (across >= least).then_some(fit)
    };
    let mut v: Vec<(usize, Vec3)> = ds.into_iter().filter_map(|d| count(d).map(|c| (c, d))).collect();
    v.sort_by(|a, b| b.0.cmp(&a.0));
    v.into_iter().map(|x| x.1).take(4).collect()
}

/// The holes of a body, what they explain, and its middle: what every reading starts from.
struct Start {
    holes: Vec<Hole>,
    taken: HashSet<FaceId>,
    centre: Vec3,
}

fn start(m: &Model) -> Start {
    let mut taken = HashSet::new();
    let holes = holes::find_holes(m, &mut taken);
    let (lo, hi) = m.b.bbox();
    Start { holes, taken, centre: (lo + hi) * 0.5 }
}

fn reason(what: &str, d: Vec3, e: String) -> String {
    format!("{what} ({:.3}, {:.3}, {:.3}): {e}", d.x, d.y, d.z)
}

/// Every reading of the body as layers or as one turned shape, the least to draw first (a turned part as turned, before two
/// or more layers of circles), and why the others are none.
pub fn candidates(m: &Model) -> (Vec<Recognition>, Vec<String>) {
    let st = start(m);
    let (mut out, mut why) = (vec![], vec![]);
    let mut keep = |b: Result<Vec<Built>, String>, what: &str, d: Vec3, strategy: &'static str| match b {
        Ok(v) => out.extend(v.into_iter().map(|b| finish(&m.faces, b.doc.tree, b.items, b.explained, strategy, None))),
        Err(e) => why.push(reason(what, d, e)),
    };
    for d in directions(m, 2) {
        keep(analyze(m, &st.holes, &st.taken, d, st.centre, false), "along", d, "layers");
    }
    for ax in crate::turned::axes(m, &st.taken, st.centre) {
        keep(turned(m, &st.holes, &st.taken, &ax, st.centre, false).map(|b| vec![b]), "about", ax.a, "turned");
    }
    // (a stepped shaft is one half section turned, even where its discs also read as layers: the rule of `crate::candidates`)
    let shaft = crate::revolve::analyze(m).is_some();
    let discs = |r: &Recognition| shaft && r.features.iter().filter(|f| f.get_str("type") == Some("extrude")).count() > 1;
    out.sort_by_key(|r| (r.unexplained.len(), discs(r), r.features.iter().map(|f| 2 + f.get_arr("entities").map_or(0, |e| e.len())).sum::<usize>()));
    (out, why)
}

/// The readings as a base shape with side pockets and bosses, one after the other until `done` takes one. Each builds its
/// base shape and compares it with the body, inside `limits`; when those run out the rest is not tried.
pub fn sides(m: &Model, limits: &dyn Fn() -> crate::request::Limits, done: &mut dyn FnMut(Recognition) -> bool) -> Vec<String> {
    let st = start(m);
    let mut why = vec![];
    let mut bases: Vec<(&str, Vec3, Built)> = vec![];
    for d in directions(m, 2) {
        match analyze(m, &st.holes, &st.taken, d, st.centre, true) {
            // (one base shape a direction: the shorter one)
            Ok(mut v) => bases.push(("along", d, v.swap_remove(0))),
            Err(e) => why.push(reason("along", d, e)),
        }
    }
    for ax in crate::turned::axes(m, &st.taken, st.centre) {
        match turned(m, &st.holes, &st.taken, &ax, st.centre, true) {
            Ok(b) => bases.push(("about", ax.a, b)),
            Err(e) => why.push(reason("about", ax.a, e)),
        }
    }
    // (the shortest first, a face left to a side pocket or boss counted as a feature)
    bases.sort_by_key(|(_, _, b)| b.doc.tree.feats.len() + m.faces.len() - b.explained.len().min(m.faces.len()));
    for (what, d, b) in bases {
        let (t0, seen) = (ck_core::budget::mark(), b.explained.len());
        if let Some(tools) = bores(m, &b, st.centre) {
            if done(with_tools(m, b.clone(), &tools)) {
                return why;
            }
        }
        let (r, out_of_time) = {
            let _l = limits();
            (with_sides(m, b, st.centre), ck_core::budget::ran_out())
        };
        if debug() {
            let (n, ms) = (m.faces.len(), ck_core::budget::since(t0));
            eprintln!("LAYERS_DEBUG base {what} {d:?}: {seen} of {n} faces, {ms:.0} ms, {:?}", r.as_ref().map(|r| r.features.len()));
        }
        match r {
            Ok(r) => {
                if done(r) {
                    return why;
                }
            }
            Err(e) => why.push(reason(what, d, e)),
        }
        if out_of_time {
            why.push("the comparison with a base shape took too long: no other was tried".into());
            break;
        }
    }
    why
}

/// The document's ids moved up by `k`: `F3`, `F3.C1`, `F3.S.l1`.
fn shifted(j: &Json, k: usize) -> Json {
    match j {
        Json::Str(t) => {
            let digits = t.strip_prefix('F').map_or(0, |r| r.chars().take_while(|c| c.is_ascii_digit()).count());
            let rest = &t[(1 + digits).min(t.len())..];
            if digits == 0 || !(rest.is_empty() || rest.starts_with('.')) {
                return j.clone();
            }
            Json::Str(format!("F{}{rest}", t[1..=digits].parse::<usize>().unwrap_or(0) + k))
        }
        Json::Arr(v) => Json::Arr(v.iter().map(|x| shifted(x, k)).collect()),
        Json::Obj(kv) => Json::Obj(kv.iter().map(|(n, v)| (n.clone(), shifted(v, k))).collect()),
        _ => j.clone(),
    }
}

/// A body of several separate solids: each read on its own, one after the other in one document. The first feature of
/// every later solid starts a named body (`newBody`), and what adds to or cuts it acts on that body alone.
/// The reason when a solid has no reading that rebuilds it exactly.
pub fn of_bodies(body: &ck_topo::body::Body, compare: crate::request::Compare) -> Result<Recognition, String> {
    let lumps: Vec<_> = body.lump_ids().collect();
    let mut all = Recognition { features: vec![], items: vec![], unexplained: vec![], strategy: "bodies", note: None };
    for (i, &l) in lumps.iter().enumerate() {
        let f = crate::request::search_with(&ck_ops::interference::extract_lump(body, l), compare);
        if !f.exact() {
            return Err(format!("solid {} of {} ({} faces): {}", i + 1, lumps.len(), ck_topo::mass::lump_faces(body, l).len(), f.rec.note.unwrap_or_else(|| "no exact reading".into())));
        }
        let k = all.features.len();
        let name = format!("Body {}", i + 1);
        let mut begun = false;
        for x in &f.rec.features {
            let Json::Obj(mut kv) = shifted(x, k) else { continue };
            let ty = x.get_str("type").unwrap_or("");
            if i > 0 && matches!(ty, "extrude" | "revolve" | "hole") {
                if begun {
                    kv.push(("target".into(), Obj::new().put("body", name.as_str()).build()));
                } else {
                    kv.retain(|(n, _)| n != "op");
                    kv.push(("op".into(), s("newBody")));
                    kv.push(("body".into(), s(&name)));
                    begun = true;
                }
            }
            all.features.push(Json::Obj(kv));
        }
        for mut it in f.rec.items {
            if let Json::Str(id) = shifted(&s(&it.id), k) {
                it.id = id;
            }
            all.items.push(it);
        }
    }
    Ok(all)
}
