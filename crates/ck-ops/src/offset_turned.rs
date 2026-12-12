//! The offset of a solid of revolution (a turned part) by a distance, corners rounded: the Minkowski sum with a ball of
//! radius `d` (grow), or the points at least `|d|` inside (shrink), built from its half-section.
//!
//! For a solid S of revolution about an axis, with half-section M in the half-plane (rho >= 0, z), the distance from a point
//! (rho, z, theta) to S (and to its complement) is the plane distance from (rho, z) to M (to the half-plane less M): the
//! nearest point of a turned set lies in the point's own meridian half-plane. So the offset of S is the offset of M in the
//! plane, cut at the axis, turned about the axis. In the plane the offset of a region bounded by lines and circular arcs is
//! bounded by lines and arcs again: each boundary piece moved by `d` (lines stay lines, arcs keep their centres) and an arc
//! of radius `|d|` about each corner. Where pieces close up, cross or pass the axis (a hole that fills, a ball tip shrunk
//! past its radius, a torus grown past its hole, a neck that pinches off) the candidates are cut where they meet and each
//! piece is kept exactly when its points are at distance `|d|` from M's boundary and on the right side of M: nothing
//! decides the topology but the distance.
//!
//! The kept pieces are chained into loops (closed along the axis where they reach it) and turned a full turn: planes,
//! cylinders, cones, spheres and tori, exact. Only bodies whose faces are all planes square to the axis, cylinders, cones,
//! spheres and tori about it, and whose edges are circles about the axis or lie in a plane through it, are taken.
//!
//! Not a lift: the reduction to the half-section is the classic one for turned parts; the plane offset is written here.

use crate::contain::{Containment, Loc};
use ck_geom::curve::Curve;
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::{Body, FaceId};
use ck_topo::make::{Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::f64::consts::{PI, TAU};

/// A piece of a half-section boundary or of an offset candidate: a segment, an arc (counter-clockwise from `t0` to `t1`,
/// `t1 > t0`) or a whole circle.
#[derive(Clone, Copy, Debug)]
enum Piece {
    Line { a: Vec2, b: Vec2 },
    Arc { c: Vec2, r: f64, t0: f64, t1: f64 },
}

impl Piece {
    fn eval(&self, s: f64) -> Vec2 {
        match *self {
            Piece::Line { a, b } => a.lerp(b, s),
            Piece::Arc { c, r, t0, t1 } => {
                let t = t0 + (t1 - t0) * s;
                c + Vec2::new(t.cos(), t.sin()) * r
            }
        }
    }
    /// Unit tangent at the normalised parameter `s`, in the direction of travel.
    fn tangent(&self, s: f64) -> Vec2 {
        match *self {
            Piece::Line { a, b } => (b - a).normalize(),
            Piece::Arc { t0, t1, .. } => {
                let t = t0 + (t1 - t0) * s;
                Vec2::new(-t.sin(), t.cos())
            }
        }
    }
    fn start(&self) -> Vec2 {
        self.eval(0.0)
    }
    fn end(&self) -> Vec2 {
        self.eval(1.0)
    }
    /// Distance from `p` to the piece.
    fn dist(&self, p: Vec2) -> f64 {
        match *self {
            Piece::Line { a, b } => {
                let ab = b - a;
                let l2 = ab.len2();
                let s = if l2 > 0.0 { ((p - a).dot(ab) / l2).clamp(0.0, 1.0) } else { 0.0 };
                p.dist(a + ab * s)
            }
            Piece::Arc { c, r, t0, t1 } => {
                let w = p - c;
                if w.len() > 0.0 && (t1 - t0 >= TAU - 1e-12 || in_range(ang(w), t0, t1)) {
                    (w.len() - r).abs()
                } else {
                    p.dist(self.start()).min(p.dist(self.end()))
                }
            }
        }
    }
    /// The normalised parameter of `p` (a point on the piece's carrier line or circle), not clamped.
    fn param(&self, p: Vec2) -> f64 {
        match *self {
            Piece::Line { a, b } => (p - a).dot(b - a) / (b - a).len2(),
            Piece::Arc { c, t0, t1, .. } => {
                let t = t0 + (ang(p - c) - t0).rem_euclid(TAU);
                (t - t0) / (t1 - t0)
            }
        }
    }
    /// The sub-piece from normalised parameter `s0` to `s1`.
    fn sub(&self, s0: f64, s1: f64) -> Piece {
        match *self {
            Piece::Line { .. } => Piece::Line { a: self.eval(s0), b: self.eval(s1) },
            Piece::Arc { c, r, t0, t1 } => Piece::Arc { c, r, t0: t0 + (t1 - t0) * s0, t1: t0 + (t1 - t0) * s1 },
        }
    }
}

/// A kept piece and its direction of travel (the region on its left).
#[derive(Clone, Copy, Debug)]
struct Rev {
    p: Piece,
    rev: bool,
}

impl Rev {
    fn start(&self) -> Vec2 {
        if self.rev { self.p.end() } else { self.p.start() }
    }
    fn end(&self) -> Vec2 {
        if self.rev { self.p.start() } else { self.p.end() }
    }
}

/// The polar angle of `v`.
fn ang(v: Vec2) -> f64 {
    v.y.atan2(v.x)
}

/// `t` lies on the counter-clockwise range from `t0` to `t1`.
fn in_range(t: f64, t0: f64, t1: f64) -> bool {
    (t - t0).rem_euclid(TAU) <= (t1 - t0) + 1e-12
}

/// The points where the carriers of `p` and `q` meet (lines: infinite; arcs: whole circles), tangencies within `tol` as one.
fn carrier_meets(p: &Piece, q: &Piece, tol: f64) -> Vec<Vec2> {
    match (*p, *q) {
        (Piece::Line { a, b }, Piece::Line { a: c, b: d }) => {
            let (u, v) = (b - a, d - c);
            let den = u.cross(v);
            if den.abs() < 1e-14 * u.len() * v.len() {
                return vec![];
            }
            let s = (c - a).cross(v) / den;
            vec![a + u * s]
        }
        (Piece::Line { a, b }, Piece::Arc { c, r, .. }) | (Piece::Arc { c, r, .. }, Piece::Line { a, b }) => {
            let u = (b - a).normalize();
            let f = a + u * (c - a).dot(u);
            let h = c.dist(f);
            if h > r + tol {
                return vec![];
            }
            if h > r - tol {
                // tangent: the foot, pulled onto the circle
                let w = f - c;
                return vec![if w.len() > 0.0 { c + w.normalize() * r } else { f }];
            }
            let k = (r * r - h * h).sqrt();
            vec![f - u * k, f + u * k]
        }
        (Piece::Arc { c: c1, r: r1, .. }, Piece::Arc { c: c2, r: r2, .. }) => {
            let w = c2 - c1;
            let dd = w.len();
            if dd < 1e-12 * (1.0 + r1 + r2) {
                return vec![];
            }
            if dd > r1 + r2 + tol || dd < (r1 - r2).abs() - tol {
                return vec![];
            }
            let e = w * (1.0 / dd);
            let x = (dd * dd + r1 * r1 - r2 * r2) / (2.0 * dd);
            let h2 = r1 * r1 - x * x;
            if h2 <= (tol * (r1 + r2)).max(0.0) {
                return vec![c1 + e * x];
            }
            let h = h2.sqrt();
            vec![c1 + e * x + e.perp() * h, c1 + e * x - e.perp() * h]
        }
    }
}

/// The half-section of a turned body: its boundary pieces (no piece on the axis) and the axis.
struct Section {
    o: Vec3,
    a: Vec3,
    pieces: Vec<Piece>,
    /// outward unit normal (in the plane) at each piece's middle
    out: Vec<Vec2>,
    /// faces of the body whose meridian or disc contributed to each piece
    faces: Vec<Vec<FaceId>>,
    scale: f64,
}

/// The axis of the body when every face is a surface of revolution about one axis (planes square to it); `Err` says why not.
/// The centre of the circle through three points, `None` when they are (nearly) on a line.
fn circle_through(p: Vec2, q: Vec2, r: Vec2) -> Option<Vec2> {
    let (b, c) = (q - p, r - p);
    let d = 2.0 * b.cross(c);
    if d.abs() <= 1e-12 * (b.len2() + c.len2()) {
        return None;
    }
    let (b2, c2) = (b.len2(), c.len2());
    Some(p + Vec2::new(c.y * b2 - b.y * c2, b.x * c2 - c.x * b2) * (1.0 / d))
}

fn axis_of(b: &Body, tol: f64) -> Result<(Vec3, Vec3), String> {
    let mut ax: Option<(Vec3, Vec3)> = None;
    for f in b.face_ids() {
        match &b.face(f).surface {
            Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } | Surface::Torus { frame, .. } => {
                ax = Some((frame.o, frame.z.normalize()));
                break;
            }
            Surface::Revolution { axis_o, axis, .. } => {
                ax = Some((*axis_o, axis.normalize()));
                break;
            }
            _ => {}
        }
    }
    if ax.is_none() {
        // spheres and planes only: the circles of the edges
        for e in b.edge_ids() {
            if let Some((c, n, _)) = b.edge(e).curve.circle_info() {
                let n = n.normalize();
                // (a meridian arc of a sphere lies in a plane through the axis: its normal is no axis)
                if b.face_ids().any(|f| matches!(&b.face(f).surface, Surface::Plane { frame } if frame.z.cross(n).len() < 1e-9)) {
                    ax = Some((c, n));
                    break;
                }
            }
        }
    }
    let (o, a) = ax.ok_or("no axis")?;
    let on_axis = |p: Vec3| (p - o).cross(a).len() <= tol;
    for f in b.face_ids() {
        let ok = match &b.face(f).surface {
            Surface::Plane { frame } => frame.z.cross(a).len() < 1e-9,
            Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } | Surface::Torus { frame, .. } => frame.z.cross(a).len() < 1e-9 && on_axis(frame.o),
            Surface::Sphere { frame, .. } => on_axis(frame.o),
            Surface::Revolution { axis_o, axis, .. } => axis.normalize().cross(a).len() < 1e-9 && on_axis(*axis_o),
            _ => false,
        };
        if !ok {
            return Err(format!("face {} is not turned about the axis", b.face_id_str(f)));
        }
    }
    Ok((o, a))
}

fn section(b: &Body) -> Result<Section, String> {
    let (lo, hi) = b.bbox();
    let scale = (hi - lo).len().max(1e-9);
    let tol = 1e-9 * scale;
    let (o, a) = axis_of(b, 1e-7 * scale)?;
    let rz = |p: Vec3| {
        let w = p - o;
        let z = w.dot(a);
        Vec2::new((w - a * z).len(), z)
    };
    let mut pieces: Vec<(Piece, FaceId, Vec3)> = vec![];
    for f in b.face_ids() {
        let surf = &b.face(f).surface;
        if let Surface::Plane { .. } = surf {
            // the radii of its circles (one circle: a disc from the axis)
            let mut rs: Vec<f64> = vec![];
            let mut z = None;
            for e in b.face_edges(f) {
                let ed = b.edge(e);
                let Some((c, n, r)) = ed.curve.circle_info() else {
                    // a line along a radius (the seam a revolve leaves on a disc, a border between two halves): the ring's
                    // radii come from its circles
                    let (q0, q1) = (ed.curve.eval(ed.t0), ed.curve.eval(ed.t1));
                    let radial = matches!(ed.curve, Curve::Line { .. }) && (q1 - q0).dot(a).abs() <= tol * 10.0 && {
                        let w = (q0 - o).cross(a) + (q1 - o).cross(a);
                        w.try_normalize().map_or(true, |w| (q1 - q0).dot(w).abs() <= tol * 10.0)
                    };
                    if radial {
                        continue;
                    }
                    return Err(format!("plane {} has an edge that is no circle about the axis", b.face_id_str(f)));
                };
                if n.cross(a).len() > 1e-9 || (c - o).cross(a).len() > 1e-7 * scale {
                    return Err(format!("plane {} has an edge that is no circle about the axis", b.face_id_str(f)));
                }
                z = Some(rz(c).y);
                rs.push(r);
            }
            let z = z.ok_or("plane without edges")?;
            let (r0, r1) = match rs.len() {
                1 => (0.0, rs[0]),
                2 => (rs[0].min(rs[1]), rs[0].max(rs[1])),
                _ => return Err(format!("plane {} is not a disc or a ring", b.face_id_str(f))),
            };
            let mid3 = o + a * z + a.any_perp().normalize() * (0.5 * (r0 + r1));
            pieces.push((Piece::Line { a: Vec2::new(r0, z), b: Vec2::new(r1, z) }, f, mid3));
            continue;
        }
        // a curved face: its meridian is the curve of an edge in a plane through the axis (a seam, or the border with another
        // part of the same surface)
        let mut found = None;
        for e in b.face_edges(f) {
            let ed = b.edge(e);
            let (p0, p1) = (ed.curve.eval(ed.t0), ed.curve.eval(ed.t1));
            let pm = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
            // in a plane through the axis: the three points and the axis are coplanar
            let n = (pm - o).cross(a);
            let meridian = match n.try_normalize() {
                Some(n) => (p0 - o).dot(n).abs() <= tol * 10.0 && (p1 - o).dot(n).abs() <= tol * 10.0 && ed.curve.circle_info().map_or(true, |(_, cn, _)| cn.cross(n).len() < 1e-9),
                None => false,
            };
            if !meridian {
                continue;
            }
            // a free-form meridian that is a circular arc (a rational spline drawn as one, a NURBS ball's profile): its circle,
            // through three of its points and checked along it
            let spline_arc = || -> Option<(Vec3, f64)> {
                let Curve::BSpline(_) = &ed.curve else { return None };
                let (q0, qm, q1) = (rz(p0), rz(pm), rz(p1));
                let c2 = circle_through(q0, qm, q1)?;
                let r = (q0 - c2).len();
                let ok = (0..=32).all(|k| {
                    let t = ed.t0 + (ed.t1 - ed.t0) * k as f64 / 32.0;
                    ((rz(ed.curve.eval(t)) - c2).len() - r).abs() <= 1e-9 * scale
                });
                let n = n.try_normalize()?;
                // the 3D centre: on the meridian half-plane of pm
                let radial = (pm - o) - a * (pm - o).dot(a);
                let radial = radial.try_normalize().unwrap_or(n.cross(a));
                ok.then(|| (o + radial * c2.x + a * c2.y, r))
            };
            let circle = match &ed.curve {
                Curve::Circle { frame, r } => Some((frame.o, *r)),
                _ => spline_arc(),
            };
            let piece = match (&ed.curve, circle) {
                (Curve::Line { .. }, _) => Piece::Line { a: rz(p0), b: rz(p1) },
                (_, Some((co, r))) => {
                    let r = &r;
                    let c = rz(co);
                    // (the circle's centre may lie on the axis or off it; in the half-plane it maps exactly)
                    let c = if (co - o).cross(a).len() <= 1e-7 * scale { Vec2::new(0.0, c.y) } else { c };
                    let ang = |p: Vec3| ang(rz(p) - c);
                    if ed.v0 == ed.v1 {
                        Piece::Arc { c, r: *r, t0: 0.0, t1: TAU }
                    } else {
                        let (ta, tb, tm) = (ang(p0), ang(p1), ang(pm));
                        // the counter-clockwise range from ta to tb through tm, else the one from tb to ta
                        let span = (tb - ta).rem_euclid(TAU);
                        if (tm - ta).rem_euclid(TAU) <= span {
                            Piece::Arc { c, r: *r, t0: ta, t1: ta + span }
                        } else {
                            Piece::Arc { c, r: *r, t0: tb, t1: tb + (TAU - span) }
                        }
                    }
                }
                _ => return Err(format!("face {} has a meridian edge that is no line or arc", b.face_id_str(f))),
            };
            found = Some((piece, pm));
            break;
        }
        // no seam (a periodic face closed round the axis, bounded by two circles about it): the meridian runs between the two
        // circles along the surface's own generator (a cylinder's or cone's line, a sphere's arc about its centre)
        if found.is_none() {
            // (a circle about the axis, whatever curve type stores it: an intersection of the sphere with a coaxial cylinder)
            let ends: Vec<Vec3> = b.face_edges(f).into_iter().filter_map(|e| {
                let ed = b.edge(e);
                let q = rz(ed.curve.eval(ed.t0));
                let round = (1..=16).all(|k| {
                    let t = ed.t0 + (ed.t1 - ed.t0) * k as f64 / 16.0;
                    (rz(ed.curve.eval(t)) - q).len() <= 1e-5 * scale
                });
                round.then(|| ed.curve.eval(ed.t0))
            }).collect();
            // (a circle split in arcs by a seam counts once)
            let mut ends_u: Vec<Vec3> = vec![];
            for p in ends {
                if !ends_u.iter().any(|q| (rz(*q) - rz(p)).len() <= 1e-5 * scale) {
                    ends_u.push(p);
                }
            }
            // (more than two: a circle inside the face, as the border of two halves of a sphere; a meridian of these
            // surfaces runs monotonically along the axis, so it spans the lowest to the highest)
            ends_u.sort_by(|p, q| rz(*p).y.total_cmp(&rz(*q).y));
            if ends_u.len() > 2 {
                ends_u = vec![ends_u[0], ends_u[ends_u.len() - 1]];
            }
            // A sphere cap whose polar axis is tilted (no seam along the turned axis) is bounded by
            // a single latitude circle about `a`; its other end is whichever pole `frame.o ± a * r`
            // lies inside the face.
            if let ([p0], Surface::Sphere { frame, r }) = (&ends_u[..], &b.face(f).surface) {
                let p_hi = frame.o + a * *r;
                let p_lo = frame.o - a * *r;
                let in_hi = crate::boolean::classify::point_in_face(b, f, p_hi, 1e-5 * scale) != crate::boolean::classify::Where::Out;
                let in_lo = crate::boolean::classify::point_in_face(b, f, p_lo, 1e-5 * scale) != crate::boolean::classify::Where::Out;
                if in_hi != in_lo {
                    let pole = if in_hi { p_hi } else { p_lo };
                    ends_u = if rz(pole).y < rz(*p0).y { vec![pole, *p0] } else { vec![*p0, pole] };
                }
            }
            if let [p0, p1] = ends_u[..] {
                let (q0, q1) = (rz(p0), rz(p1));
                // the meridian plane through a non-axis endpoint, and the point halfway along the surface between the circles
                let p_rad = if ((p0 - o) - a * (p0 - o).dot(a)).len() >= ((p1 - o) - a * (p1 - o).dot(a)).len() { p0 } else { p1 };
                let radial = ((p_rad - o) - a * (p_rad - o).dot(a)).try_normalize();
                found = match (&b.face(f).surface, radial) {
                    (Surface::Cylinder { .. } | Surface::Cone { .. }, Some(rd)) => {
                        let m = (q0 + q1) * 0.5;
                        Some((Piece::Line { a: q0, b: q1 }, o + rd * m.x + a * m.y))
                    }
                    (Surface::Sphere { frame, r }, Some(rd)) => {
                        let c = Vec2::new(0.0, rz(frame.o).y);
                        let (t0, t1) = (ang(q0 - c), ang(q1 - c));
                        // the arc in the half-plane x >= 0: angles in [-pi/2, pi/2]
                        let (t0, t1) = (t0.min(t1), t0.max(t1));
                        if t0 >= -PI / 2.0 - 1e-9 && t1 <= PI / 2.0 + 1e-9 {
                            let tm = 0.5 * (t0 + t1);
                            let m = c + Vec2::new(tm.cos(), tm.sin()) * *r;
                            Some((Piece::Arc { c, r: *r, t0, t1 }, o + rd * m.x + a * m.y))
                        } else {
                            None
                        }
                    }
                    _ => None,
                };
            }
        }
        let (piece, mid3) = found.ok_or_else(|| {
            let kinds: Vec<String> = b
                .face_edges(f)
                .into_iter()
                .map(|e| {
                    let ed = b.edge(e);
                    let q = |t: f64| rz(ed.curve.eval(t));
                    let (q0, qm, q1) = (q(ed.t0), q(0.5 * (ed.t0 + ed.t1)), q(ed.t1));
                    format!("{} ({:.3},{:.3})-({:.3},{:.3})-({:.3},{:.3})", ed.curve.kind(), q0.x, q0.y, qm.x, qm.y, q1.x, q1.y)
                })
                .collect();
            format!("face {} has no edge along its meridian (its edges: {})", b.face_id_str(f), kinds.join(", "))
        })?;
        pieces.push((piece, f, mid3));
    }
    // every other edge is a circle about the axis
    for e in b.edge_ids() {
        let ed = b.edge(e);
        if let Some((c, n, _)) = ed.curve.circle_info() {
            if n.cross(a).len() < 1e-5 && (c - o).cross(a).len() <= 1e-5 * scale {
                continue;
            }
        }
        // the seam of a sphere about another of its diameters is no edge of the shape
        if b.is_seam(e) && b.edge_faces(e).first().is_some_and(|&f| matches!(b.face(f).surface, Surface::Sphere { .. })) {
            continue;
        }
        let q = rz(ed.curve.eval(ed.t0));
        if (1..=16).all(|k| (rz(ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / 16.0)) - q).len() <= 1e-5 * scale) {
            continue;
        }
        let pm = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
        let n = (pm - o).cross(a);
        let ok = n.try_normalize().is_some_and(|n| (ed.curve.eval(ed.t0) - o).dot(n).abs() <= 10.0 * tol);
        if !ok {
            return Err("an edge is neither a circle about the axis nor in a plane through it".into());
        }
    }
    // the same meridian piece from two halves of one surface counts once
    let mut out_pieces: Vec<Piece> = vec![];
    let mut outs: Vec<Vec2> = vec![];
    let mut out_faces: Vec<Vec<FaceId>> = vec![];
    for (p, f, mid3) in pieces {
        let m = p.eval(0.5);
        if let Some(idx) = out_pieces.iter().position(|q| q.dist(m) < 1e-7 * scale && q.dist(p.start()) < 1e-7 * scale && q.dist(p.end()) < 1e-7 * scale) {
            out_faces[idx].push(f);
            continue;
        }
        let (u, v) = b.face(f).surface.closest_param(mid3);
        let n3 = b.outward_normal(f, u, v);
        let w = mid3 - o;
        let radial = (w - a * w.dot(a)).try_normalize().unwrap_or_else(|| a.any_perp().normalize());
        let n2 = Vec2::new(n3.dot(radial), n3.dot(a));
        let n2 = if n2.len() > 0.0 { n2.normalize() } else { return Err("degenerate normal".into()) };
        out_pieces.push(p);
        outs.push(n2);
        out_faces.push(vec![f]);
    }
    Ok(Section { o, a, pieces: out_pieces, out: outs, faces: out_faces, scale })
}

/// The offset of the turned body `b` by `d` (positive grows), corners rounded; `feature` names the faces. `Err` when the body
/// is not turned (every face a surface of revolution about one axis, see the module) or the offset is empty.
pub fn turned_offset(b: &Body, d: f64, feature: &str) -> Result<Body, String> {
    let sec = section(b)?;
    let scale = sec.scale;
    let tol = 1e-9 * scale;
    let ad = d.abs();
    // candidates: every piece moved by d along its outward normal, an arc of radius |d| about every corner
    let mut cands: Vec<Piece> = vec![];
    for (p, n) in sec.pieces.iter().zip(&sec.out) {
        match *p {
            Piece::Line { a, b } => {
                let t = (b - a).normalize();
                let side = if t.perp().dot(*n) >= 0.0 { t.perp() } else { -t.perp() };
                cands.push(Piece::Line { a: a + side * d, b: b + side * d });
            }
            Piece::Arc { c, r, t0, t1 } => {
                let tm = 0.5 * (t0 + t1);
                let away = Vec2::new(tm.cos(), tm.sin()).dot(*n) > 0.0;
                let r2 = if away { r + d } else { r - d };
                if r2 > 1e-9 * scale {
                    cands.push(Piece::Arc { c, r: r2, t0, t1 });
                }
            }
        }
    }
    let mut corners: Vec<Vec2> = vec![];
    for p in &sec.pieces {
        for q in [p.start(), p.end()] {
            if p.start().dist(p.end()) < tol && matches!(p, Piece::Arc { .. }) {
                continue; // a whole circle has no corner
            }
            if !corners.iter().any(|c| c.dist(q) < 1e-7 * scale) {
                corners.push(q);
            }
        }
    }
    for c in &corners {
        cands.push(Piece::Arc { c: *c, r: ad, t0: 0.0, t1: TAU });
    }
    // the axis splits as well (nothing is kept on its far side)
    let big = 10.0 * (scale + ad);
    let axis = Piece::Line { a: Vec2::new(0.0, -big), b: Vec2::new(0.0, big) };
    let cont = Containment::new(b, 1e-9 * scale);
    let to3 = |p: Vec2| {
        let x = sec.a.any_perp().normalize();
        sec.o + x * p.x + sec.a * p.y
    };
    let dist_m = |p: Vec2| sec.pieces.iter().map(|q| q.dist(p)).fold(f64::INFINITY, f64::min);
    let inside = |p: Vec2| -> Option<bool> {
        match cont.classify_point(to3(p), 1e-9 * scale) {
            Loc::In => Some(true),
            Loc::Out => Some(false),
            Loc::On => None,
        }
    };
    // in the offset set: within |d| of M (grow), or at least |d| inside it (shrink)
    let in_set = |p: Vec2| -> Option<bool> {
        if p.x < 0.0 {
            return Some(false);
        }
        let dm = dist_m(p);
        if d > 0.0 {
            if dm < ad {
                return Some(true);
            }
            inside(p)
        } else {
            if dm < ad {
                return Some(false);
            }
            inside(p)
        }
    };
    let ptol = 1e-7 * scale;
    let mut kept: Vec<Rev> = vec![];
    for (i, c) in cands.iter().enumerate() {
        // split at every meeting with another candidate or the axis, and at the other candidates' ends on it
        let mut ss: Vec<f64> = vec![0.0, 1.0];
        let others = cands.iter().enumerate().filter(|&(j, _)| j != i).map(|(_, q)| *q).chain(std::iter::once(axis));
        for q in others {
            let mut pts = carrier_meets(c, &q, 1e-9 * scale);
            pts.push(q.start());
            pts.push(q.end());
            for x in pts {
                if c.dist(x) > ptol || q.dist(x) > ptol {
                    continue;
                }
                let s = c.param(x);
                if s > 1e-12 && s < 1.0 - 1e-12 {
                    ss.push(s);
                }
            }
        }
        ss.sort_by(f64::total_cmp);
        ss.dedup_by(|x, y| (*x - *y).abs() < 1e-12);
        for w in ss.windows(2) {
            let sub = c.sub(w[0], w[1]);
            if sub.start().dist(sub.end()) < ptol && w[1] - w[0] < 0.5 {
                continue;
            }
            let m = sub.eval(0.5);
            if m.x <= ptol {
                continue;
            }
            // on the offset's boundary: |d| from M's boundary (it is never farther), on the side the offset keeps
            if dist_m(m) < ad - 1e-7 * scale {
                continue;
            }
            let want_inside = d < 0.0;
            match inside(m) {
                Some(x) if x == want_inside => {}
                _ => continue,
            }
            // orient: the offset set on the left
            let left = m + sub.tangent(0.5).perp() * (1e-5 * scale.max(ad));
            let right = m - sub.tangent(0.5).perp() * (1e-5 * scale.max(ad));
            let (l, r) = (in_set(left), in_set(right));
            let rev = match (l, r) {
                (Some(true), Some(false)) => false,
                (Some(false), Some(true)) => true,
                _ => return Err("an offset piece has the offset on both sides or neither".into()),
            };
            // the same piece from two candidates once
            if kept.iter().any(|k| k.p.eval(0.5).dist(m) < ptol && k.start().dist(if rev { sub.end() } else { sub.start() }) < ptol) {
                continue;
            }
            kept.push(Rev { p: sub, rev });
        }
    }
    if kept.is_empty() {
        return Err("the offset is empty".into());
    }
    revolve_kept(&sec, &kept, ptol, feature)
}

/// Chain oriented half-section boundary pieces into closed loops (closing along the axis where they reach it) and revolve.
fn revolve_kept(sec: &Section, kept: &[Rev], ptol: f64, feature: &str) -> Result<Body, String> {
    let mut used = vec![false; kept.len()];
    let mut loops: Vec<Vec<ProfileSeg>> = vec![];
    let on_axis = |p: Vec2| p.x.abs() <= ptol;
    let mut k = 0usize;
    while let Some(first) = used.iter().position(|u| !u) {
        let mut segs: Vec<ProfileSeg> = vec![];
        let mut cur = first;
        let start = kept[first].start();
        for _ in 0..=kept.len() + 1 {
            used[cur] = true;
            let r = kept[cur];
            segs.push(seg(&r, &format!("o{k}")));
            k += 1;
            let e = r.end();
            if e.dist(start) < ptol {
                break;
            }
            let next = (0..kept.len()).filter(|&j| !used[j] || j == first).find(|&j| kept[j].start().dist(e) < ptol);
            match next {
                Some(j) if j == first => break,
                Some(j) => cur = j,
                None if on_axis(e) => {
                    // down the axis to the nearest start on it below
                    let below = (0..kept.len())
                        .filter(|&j| (!used[j] || j == first) && on_axis(kept[j].start()) && kept[j].start().y < e.y - ptol)
                        .max_by(|&i, &j| kept[i].start().y.total_cmp(&kept[j].start().y));
                    let Some(j) = below else { return Err("an offset run on the axis does not close".into()) };
                    let s = kept[j].start();
                    segs.push(ProfileSeg::line(&format!("x{k}"), Vec2::new(0.0, e.y), Vec2::new(0.0, s.y)));
                    k += 1;
                    if j == first {
                        break;
                    }
                    cur = j;
                }
                None => return Err(format!("the offset's boundary does not close at ({:.6}, {:.6})", e.x, e.y)),
            }
        }
        loops.push(segs);
    }
    // outer loops run counter-clockwise, holes clockwise; each hole goes to the smallest outer loop around it
    let area = |l: &ProfileLoop| l.signed_area();
    let mut outers: Vec<(ProfileLoop, Vec<ProfileLoop>)> = vec![];
    let mut holes: Vec<ProfileLoop> = vec![];
    for segs in loops {
        let l = ProfileLoop::new(segs);
        if area(&l) > 0.0 {
            outers.push((l, vec![]));
        } else {
            holes.push(l);
        }
    }
    for h in holes {
        let p = h.segs[0].start();
        let host = outers
            .iter()
            .enumerate()
            .filter(|(_, (o, _))| winding(o, p))
            .min_by(|x, y| area(&x.1 .0).total_cmp(&area(&y.1 .0)))
            .map(|(i, _)| i)
            .ok_or("a hole of the offset lies in no outer loop")?;
        outers[host].1.push(h);
    }
    let x = sec.a.any_perp().normalize();
    let frame = Frame { o: sec.o, x, y: sec.a, z: x.cross(sec.a) };
    let regions = outers.into_iter().map(|(outer, holes)| ProfileRegion { outer, holes }).collect();
    let prof = Profile::new(frame, regions);
    ck_topo::make::revolve::revolve(feature, &prof, sec.o, sec.a, 0.0, TAU)
}

/// Result of [`turned_open_shell`]: either the complete open shell revolved directly from the 2D half-section (when the cavity
/// breaks through an opened face), or a strictly interior closed cavity to subtract from the body (when the wall seals every
/// opened face, e.g. `shell/sphere-opening-sealed`).
pub enum TurnedShell {
    Direct(Body),
    Cavity(Body),
}

/// Inward open shell of a convex turned body `b` with wall thickness `t` and opened faces `open`.
pub fn turned_open_shell(b: &Body, open: &[FaceId], t: f64, feature: &str) -> Result<TurnedShell, String> {
    if !(t > 0.0) || open.is_empty() {
        return Err("invalid turned_open_shell args".into());
    }
    let sec = section(b)?;
    let scale = sec.scale;
    let tol = 1e-9 * scale;
    let ptol = 1e-7 * scale;
    let big = 10.0 * (scale + t);

    let mut is_open = vec![false; sec.pieces.len()];
    for (i, fs) in sec.faces.iter().enumerate() {
        let n_op = fs.iter().filter(|f| open.contains(f)).count();
        if n_op > 0 && n_op < fs.len() {
            return Err("only part of a revolved surface is opened".into());
        }
        is_open[i] = n_op > 0;
    }
    if !is_open.iter().any(|&x| x) || !is_open.iter().any(|&x| !x) {
        return Err("no mix of open and closed pieces".into());
    }
    let open_pieces: Vec<Piece> = sec.pieces.iter().enumerate().filter(|&(i, _)| is_open[i]).map(|(_, &p)| p).collect();
    let on_open = |q: Vec2| open_pieces.iter().any(|op| op.dist(q) <= ptol);

    // Extend closed pieces where they meet an opened face so the inner wall meets the opened face cleanly without rounding
    // around the opening rim. Record `away` (whether an arc's outward normal points away from its centre) before extending.
    let mut closed_ext: Vec<(Piece, Vec2, bool)> = vec![];
    for (i, (&p, &n)) in sec.pieces.iter().zip(&sec.out).enumerate() {
        if is_open[i] {
            continue;
        }
        let (ext, away) = match p {
            Piece::Line { a, b } => {
                let d = (b - a).normalize();
                let a2 = if on_open(a) { a - d * big } else { a };
                let b2 = if on_open(b) { b + d * big } else { b };
                (Piece::Line { a: a2, b: b2 }, false)
            }
            Piece::Arc { c, r, t0, t1 } => {
                let tm = 0.5 * (t0 + t1);
                let away = Vec2::new(tm.cos(), tm.sin()).dot(n) > 0.0;
                if on_open(p.start()) || on_open(p.end()) {
                    (Piece::Arc { c, r, t0: 0.0, t1: TAU }, away)
                } else {
                    (Piece::Arc { c, r, t0, t1 }, away)
                }
            }
        };
        closed_ext.push((ext, n, away));
    }

    // Offset candidates of closed pieces at -t.
    let mut off_cands: Vec<Piece> = vec![];
    for &(p, n, away) in &closed_ext {
        match p {
            Piece::Line { a, b } => {
                let dir = (b - a).normalize();
                let side = if dir.perp().dot(n) >= 0.0 { dir.perp() } else { -dir.perp() };
                off_cands.push(Piece::Line { a: a - side * t, b: b - side * t });
            }
            Piece::Arc { c, r, t0, t1 } => {
                let r2 = if away { r - t } else { r + t };
                if r2 > 1e-9 * scale {
                    off_cands.push(Piece::Arc { c, r: r2, t0, t1 });
                }
            }
        }
    }
    // Corner arcs only at interior corners between closed pieces (not at open-face rims).
    let mut corners: Vec<Vec2> = vec![];
    for (i, &p) in sec.pieces.iter().enumerate() {
        if is_open[i] {
            continue;
        }
        for q in [p.start(), p.end()] {
            if on_open(q) || (p.start().dist(p.end()) < tol && matches!(p, Piece::Arc { .. })) {
                continue;
            }
            if !corners.iter().any(|c| c.dist(q) < ptol) {
                corners.push(q);
            }
        }
    }
    for c in &corners {
        off_cands.push(Piece::Arc { c: *c, r: t, t0: 0.0, t1: TAU });
    }

    let axis = Piece::Line { a: Vec2::new(0.0, -big), b: Vec2::new(0.0, big) };
    let cont = Containment::new(b, tol);
    let x_ax = sec.a.any_perp().normalize();
    let to3 = |p: Vec2| sec.o + x_ax * p.x + sec.a * p.y;
    let dist_closed = |p: Vec2| closed_ext.iter().map(|(q, _, _)| q.dist(p)).fold(f64::INFINITY, f64::min);
    let inside = |p: Vec2| -> Option<bool> {
        match cont.classify_point(to3(p), tol) {
            Loc::In => Some(true),
            Loc::Out => Some(false),
            Loc::On => None,
        }
    };

    // Helper: split `cands` against each other + `axis`, keep sub-pieces on the boundary of `in_region`.
    let extract = |cands: &[Piece], in_region: &dyn Fn(Vec2) -> Option<bool>| -> Result<Vec<Rev>, String> {
        let mut kept: Vec<Rev> = vec![];
        let eps = 1e-5 * scale.max(t);
        for (i, c) in cands.iter().enumerate() {
            let mut ss: Vec<f64> = vec![0.0, 1.0];
            let others = cands.iter().enumerate().filter(|&(j, _)| j != i).map(|(_, q)| *q).chain(std::iter::once(axis));
            for q in others {
                let mut pts = carrier_meets(c, &q, tol);
                pts.push(q.start());
                pts.push(q.end());
                for x in pts {
                    if c.dist(x) > ptol || q.dist(x) > ptol {
                        continue;
                    }
                    let s = c.param(x);
                    if s > 1e-12 && s < 1.0 - 1e-12 {
                        ss.push(s);
                    }
                }
            }
            ss.sort_by(f64::total_cmp);
            ss.dedup_by(|x, y| (*x - *y).abs() < 1e-12);
            for w in ss.windows(2) {
                let sub = c.sub(w[0], w[1]);
                if sub.start().dist(sub.end()) < ptol && w[1] - w[0] < 0.5 {
                    continue;
                }
                let m = sub.eval(0.5);
                if m.x <= ptol {
                    continue;
                }
                let perp = sub.tangent(0.5).perp();
                let (l, r) = (in_region(m + perp * eps), in_region(m - perp * eps));
                let rev = match (l, r) {
                    (Some(true), Some(false)) => false,
                    (Some(false), Some(true)) => true,
                    _ => continue,
                };
                if kept.iter().any(|k| k.p.eval(0.5).dist(m) < ptol && k.start().dist(if rev { sub.end() } else { sub.start() }) < ptol) {
                    continue;
                }
                kept.push(Rev { p: sub, rev });
            }
        }
        Ok(kept)
    };

    // First build the cavity C = { p in M : dist_closed(p) > t } to see whether it breaks through any opened face.
    let in_cav = |p: Vec2| -> Option<bool> {
        if p.x < 0.0 {
            return Some(false);
        }
        let ins = inside(p)?;
        if !ins {
            return Some(false);
        }
        Some(dist_closed(p) > t)
    };
    let mut cav_cands = off_cands.clone();
    cav_cands.extend_from_slice(&open_pieces);
    let cav_kept = extract(&cav_cands, &in_cav)?;
    if cav_kept.is_empty() {
        return Err("the turned open shell cavity is empty".into());
    }
    let touches_open = cav_kept.iter().any(|k| on_open(k.p.eval(0.5)));
    if !touches_open {
        // The wall seals every opened face: return the closed interior cavity for boolean Cut.
        return Ok(TurnedShell::Cavity(revolve_kept(&sec, &cav_kept, ptol, feature)?));
    }

    // The cavity breaks through at least one opened face: revolve the shell S = M \ C directly!
    let in_shell = |p: Vec2| -> Option<bool> {
        if p.x < 0.0 {
            return Some(false);
        }
        let ins = inside(p)?;
        if !ins {
            return Some(false);
        }
        Some(dist_closed(p) < t)
    };
    let mut sh_cands = sec.pieces.clone();
    sh_cands.extend(off_cands);
    let sh_kept = extract(&sh_cands, &in_shell)?;
    if sh_kept.is_empty() {
        return Err("the turned open shell is empty".into());
    }
    Ok(TurnedShell::Direct(revolve_kept(&sec, &sh_kept, ptol, feature)?))
}

/// The profile segment of a kept piece, in its direction of travel.
fn seg(r: &Rev, tag: &str) -> ProfileSeg {
    match r.p {
        Piece::Line { .. } => ProfileSeg::line(tag, r.start(), r.end()),
        Piece::Arc { c, r: rad, t0, t1 } => {
            if t1 - t0 >= TAU - 1e-12 {
                let s = ProfileSeg::circle(tag, c, rad);
                return if r.rev { s.reversed() } else { s };
            }
            let s = ProfileSeg::arc(tag, c, r.p.start(), r.p.end());
            if r.rev { s.reversed() } else { s }
        }
    }
}

/// `p` is inside the loop (ray crossing on the loop sampled finely).
fn winding(l: &ProfileLoop, p: Vec2) -> bool {
    let mut pts: Vec<Vec2> = vec![];
    for s in &l.segs {
        let n = 64;
        for k in 0..n {
            let t = s.t_start() + (s.t_end() - s.t_start()) * k as f64 / n as f64;
            pts.push(s.curve.eval(t));
        }
    }
    let mut inside = false;
    for i in 0..pts.len() {
        let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
        if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x) {
            inside = !inside;
        }
    }
    inside
}

/// Every face of `b` is a surface of revolution about one axis (planes square to it): the bodies [`turned_offset`] takes.
pub fn is_turned(b: &Body) -> bool {
    let (lo, hi) = b.bbox();
    axis_of(b, 1e-7 * (hi - lo).len().max(1e-9)).is_ok()
}
