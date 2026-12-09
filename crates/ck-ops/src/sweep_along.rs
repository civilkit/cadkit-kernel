//! `sweep_along`: the solid a body fills while it is carried along a path (the tool of a groove run along a curve), and the
//! solid a ball fills under a screw.
//!
//! What is built, exactly, and only this:
//!
//! * A ball whose centre is the path's start, carried along any path (a translation, or a frame riding the path: a ball does
//!   not care how it turns). Every instant's ball touches what it sweeps along the great circle square to the path, so the
//!   swept solid is the tube of the ball's radius about the path (its circle carried square to the path, the existing sweep
//!   of a profile along a path) with the ball at each end.
//! * A solid of revolution (faces: planes square to its axis, cylinders, cones, spheres and tori about that axis) whose axis
//!   passes through the path's start and stays square to the plane the whole path lies in, carried by translation or by the
//!   frame riding the path (it then turns about its own axis, which leaves it where it is). Each level of the tool is a disc
//!   of radius `R(z)` whose centre runs along the path in that level's plane; the disc sweeps the band of half-width `R(z)`
//!   about the path, closed by the disc at each end. So the solid is the tool's axial section (the region `|x| <= R(z)`)
//!   carried square to the path, with the tool at each end.
//!   Every level must be one disc (the section's outline runs one way along the axis): a level with a hole sweeps more than
//!   its outline carried along, and is refused.
//! * A ball under a screw (a turn with a rise): its centre runs along a helix, so it is the first case along that helix.
//! * A solid of revolution with a cone, sphere or torus face slid square to its axis: the second case along the straight
//!   path of the slide (plain drums keep their own construction in `sweep_solid`).
//! * A ball turned and slid at once: the first case along its centre's path, fitted as a spline (see [`rolled_ball`]).
//! * A solid of revolution with a bore (each level a ring), or a whole ring torus, slid square to its axis: the filled tool's
//!   sweep less the common part of the bore at the start and at the end (see [`slid_turned`]).
//! * A ball, or a solid of revolution whose axis is parallel to the turn axis, turned (no rise) about an axis that passes
//!   through it: its section on its own side of the turn axis turned, with its trailing half at the start and its leading half
//!   at the end (see [`turned_ball`], [`turned_across`]); checked against the volume integrated level by level.
//! * A tool with a bore, its axis parallel to the turn axis and clear of it, turned far enough that its bore is carried out
//!   through the tool: the turn of the filled tool (see [`turned_bored_tool`]).
//!
//! Both are exact only while the band does not fold or meet itself: the path must turn no tighter than the widest level of
//! the tool (radius of curvature above `max R`), and its parts more than a half turn of that radius apart must stay `2 max R`
//! apart. Checked rather than trusted: the swept solid's volume must be the section's area times the path's length plus the
//! tool's own volume (Pappus' theorem for the band, and the two half tools sticking out at the ends), to `1e-6` relative; the tool's volume must be that of its section turned about its axis. Anything else, or any check that fails, is refused with
//! the reason: a nearly right body is never returned.
//!
//! The arc length quadrature (`gauss5`, `arc_length`) is adapted from springrep v2.2.1 (04ec834), src/sweep/curve.rs (`arc`,
//! `arc_length`): five-point Gauss-Legendre per step, 256 steps per piece.
//! Copyright (c) 2026 Springcraft, Inc. MIT OR Apache-2.0 (used here under MIT).
//! Changes: evaluated on our path pieces (`PathSeg`); the swept solid is assembled with our own boolean, not springrep's.

use crate::boolean::{boolean, Op};
use crate::sweep::{Motion, PathSeg};
use crate::sweep_solid::{SweepSolidError, SweptSolid};
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::{Body, FaceId};
use ck_topo::make::{Profile, ProfileLoop, ProfileRegion, ProfileSeg};

/// How the body is carried along the path.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Carry {
    /// Slid without turning: every point moves by `path(s) - path(start)`.
    Translate,
    /// Carried rigidly by a frame riding the path: its x axis the path's tangent, its z axis the plane path's normal (`up`).
    Frame,
}

const HINT: &str = "sweepBody along a path carries a ball whose centre is the path's start, or a solid of revolution whose axis passes through the path's start square to the plane of a plane path; build other tools' sweeps from a sketch with sweep, or split the tool";

fn unsupported(detail: String) -> SweepSolidError {
    SweepSolidError::Unsupported { detail, hint: HINT.to_string() }
}

fn failed(detail: String) -> SweepSolidError {
    SweepSolidError::Failed(detail)
}

// ------------------------------------------------------------------ the path

/// The parameter range of a piece (`rev` pieces are walked by the same parameters, in reverse: only the set matters here).
fn range(seg: &PathSeg) -> (f64, f64) {
    match seg {
        PathSeg::Line { .. } => (0.0, 1.0),
        PathSeg::Arc { a0, a1, .. } => (a0.min(*a1), a0.max(*a1)),
        PathSeg::Helix { h, .. } => (0.0, h.angle),
        PathSeg::Spline { sp, .. } => (0.0, sp.length()),
    }
}

/// Point, first and second derivative of a piece at parameter `t` of [`range`].
fn jet(seg: &PathSeg, t: f64) -> (Vec3, Vec3, Vec3) {
    match seg {
        PathSeg::Line { a, b } => (*a + (*b - *a) * t, *b - *a, Vec3::ZERO),
        PathSeg::Arc { frame, r, .. } => {
            let (s, c) = t.sin_cos();
            (frame.o + (frame.x * c + frame.y * s) * *r, (frame.y * c - frame.x * s) * *r, (frame.x * c + frame.y * s) * -*r)
        }
        PathSeg::Helix { h, .. } => {
            let d = h.derivs(t);
            (d[0], d[1], d[2])
        }
        PathSeg::Spline { sp, .. } => (sp.eval(t), sp.d1(t), sp.d2(t)),
    }
}

/// Five-point Gauss-Legendre of the speed over `[a, b]` (adapted from springrep `arc`).
fn gauss5(seg: &PathSeg, a: f64, b: f64) -> f64 {
    const X: [f64; 5] = [-0.906_179_845_938_664, -0.538_469_310_105_683, 0.0, 0.538_469_310_105_683, 0.906_179_845_938_664];
    const W: [f64; 5] = [0.236_926_885_056_189, 0.478_628_670_499_366, 0.568_888_888_888_889, 0.478_628_670_499_366, 0.236_926_885_056_189];
    let (m, h) = (0.5 * (a + b), 0.5 * (b - a));
    X.iter().zip(W).map(|(&x, w)| w * h * jet(seg, m + h * x).1.len()).sum()
}

/// Arc length of the whole path: closed forms for lines, arcs and helices; a spline by [`gauss5`] over 256 steps per span
/// (adapted from springrep `arc_length`).
pub fn arc_length(path: &[PathSeg]) -> f64 {
    path.iter()
        .map(|seg| match seg {
            PathSeg::Line { a, b } => a.dist(*b),
            PathSeg::Arc { r, a0, a1, .. } => r * (a1 - a0).abs(),
            PathSeg::Helix { h, .. } => h.angle * (h.r * h.r + h.k * h.k).sqrt(),
            PathSeg::Spline { sp, .. } => {
                let n = 256 * sp.spans().max(1);
                let (a, b) = range(seg);
                (0..n).map(|k| gauss5(seg, a + (b - a) * k as f64 / n as f64, a + (b - a) * (k + 1) as f64 / n as f64)).sum()
            }
        })
        .sum()
}

/// Points of the path with their arc length from its start, `per` samples per piece (lines: their ends).
fn samples(path: &[PathSeg], per: usize) -> Vec<(Vec3, f64)> {
    let mut out = vec![];
    let mut s0 = 0.0;
    for seg in path {
        let (a, b) = range(seg);
        let n = if matches!(seg, PathSeg::Line { .. }) { 1 } else { per };
        let mut s = s0;
        let mut prev = a;
        for k in 0..=n {
            let t = a + (b - a) * k as f64 / n as f64;
            if k > 0 {
                s += gauss5(seg, prev, t);
            }
            prev = t;
            out.push((jet(seg, t).0, s));
        }
        s0 = s;
    }
    out
}

/// The smallest radius of curvature of the path (lines: infinite; arcs and helices in closed form; a spline sampled densely).
fn min_radius(path: &[PathSeg]) -> f64 {
    let mut m = f64::INFINITY;
    for seg in path {
        let r = match seg {
            PathSeg::Line { .. } => f64::INFINITY,
            PathSeg::Arc { r, .. } => *r,
            PathSeg::Helix { h, .. } => (h.r * h.r + h.k * h.k) / h.r,
            PathSeg::Spline { sp, .. } => {
                let n = 512 * sp.spans().max(1);
                let (a, b) = range(seg);
                (0..=n)
                    .map(|k| {
                        let (_, d1, d2) = jet(seg, a + (b - a) * k as f64 / n as f64);
                        let c = d1.cross(d2).len();
                        if c <= 0.0 {
                            f64::INFINITY
                        } else {
                            d1.len().powi(3) / c
                        }
                    })
                    .fold(f64::INFINITY, f64::min)
            }
        };
        m = m.min(r);
    }
    m
}

/// `Err` when the band of half-width `w` about the path folds (the path turns tighter than `w`, kept 1e-6 clear) or its parts
/// more than half a turn of radius `w` apart along it come within `2 w` of each other (sampled).
fn band_clear(path: &[PathSeg], w: f64) -> Result<(), SweepSolidError> {
    let rmin = min_radius(path);
    if !(rmin > w * (1.0 + 1e-6)) {
        return Err(unsupported(format!(
            "the path turns with a radius of {rmin:.6}, no wider than the tool's half width {w:.6}: the tool's sweep folds through itself there"
        )));
    }
    let pts = samples(path, 256);
    let gap = std::f64::consts::PI * w;
    for i in 0..pts.len() {
        for j in i + 1..pts.len() {
            if pts[j].1 - pts[i].1 > gap && pts[i].0.dist(pts[j].0) < 2.0 * w * (1.0 + 1e-6) {
                return Err(unsupported(format!(
                    "the path comes back within {:.6} of itself (at ({:.4}, {:.4}, {:.4})), less than the tool's width {:.6}: its sweep meets itself",
                    pts[i].0.dist(pts[j].0),
                    pts[i].0.x,
                    pts[i].0.y,
                    pts[i].0.z,
                    2.0 * w
                )));
            }
        }
    }
    Ok(())
}

/// The unit normal of the plane the whole path lies in, `None` when it does not lie in one plane (sampled at 64 points a
/// piece, every point within `1e-9` of the scale). Lines alone: `None` (no plane is fixed).
fn path_plane(path: &[PathSeg]) -> Option<Vec3> {
    let pts: Vec<Vec3> = samples(path, 64).into_iter().map(|p| p.0).collect();
    let o = pts[0];
    let scale = pts.iter().map(|p| p.dist(o)).fold(0.0, f64::max).max(1e-9);
    let mut n = None;
    'find: for i in 1..pts.len() {
        for j in i + 1..pts.len() {
            let c = (pts[i] - o).cross(pts[j] - o);
            if c.len() > 1e-3 * scale * scale {
                n = Some(c.normalize());
                break 'find;
            }
        }
    }
    let n = n?;
    pts.iter().all(|p| (*p - o).dot(n).abs() <= 1e-9 * scale).then_some(n)
}

// ------------------------------------------------------------------ the tool

/// A solid of revolution: a point of its axis, the unit axis, and its half section `(r, z)` in the axis frame as a chain of
/// pieces from the axis to the axis (r >= 0), each a line or an arc (centre, ccw).
struct Turned {
    o: Vec3,
    a: Vec3,
    chain: Vec<Piece>,
}

#[derive(Clone, Copy, Debug)]
enum Piece {
    Line(Vec2, Vec2),
    /// From, to, centre, counter-clockwise in (r, z).
    Arc(Vec2, Vec2, Vec2, bool),
}

impl Piece {
    fn ends(&self) -> (Vec2, Vec2) {
        match *self {
            Piece::Line(p, q) | Piece::Arc(p, q, _, _) => (p, q),
        }
    }
    fn reversed(&self) -> Piece {
        match *self {
            Piece::Line(p, q) => Piece::Line(q, p),
            Piece::Arc(p, q, c, ccw) => Piece::Arc(q, p, c, !ccw),
        }
    }
    fn mirrored(&self) -> Piece {
        let m = |v: Vec2| Vec2::new(-v.x, v.y);
        match *self {
            Piece::Line(p, q) => Piece::Line(m(p), m(q)),
            Piece::Arc(p, q, c, ccw) => Piece::Arc(m(p), m(q), m(c), !ccw),
        }
    }
    fn seg(&self, tag: &str) -> ProfileSeg {
        match *self {
            Piece::Line(p, q) => ProfileSeg::line(tag, p, q),
            Piece::Arc(p, q, c, true) => ProfileSeg::arc(tag, c, p, q),
            Piece::Arc(p, q, c, false) => {
                let mut s = ProfileSeg::arc(tag, c, q, p);
                s.rev = true;
                s
            }
        }
    }
    /// The largest `|r|` along the piece.
    fn reach(&self) -> f64 {
        match *self {
            Piece::Line(p, q) => p.x.abs().max(q.x.abs()),
            Piece::Arc(p, q, c, ccw) => {
                let rad = c.dist(p);
                let ang = |v: Vec2| (v.y - c.y).atan2(v.x - c.x);
                let (a0, mut a1) = (ang(p), ang(q));
                if ccw {
                    while a1 <= a0 {
                        a1 += std::f64::consts::TAU;
                    }
                } else {
                    while a1 >= a0 {
                        a1 -= std::f64::consts::TAU;
                    }
                }
                // the arc passes angle 0 (r largest) when 0 or a whole turn lies between its ends
                let (lo, hi) = (a0.min(a1), a0.max(a1));
                let k = (lo / std::f64::consts::TAU).ceil();
                let through0 = k * std::f64::consts::TAU <= hi;
                let m = p.x.abs().max(q.x.abs());
                if through0 {
                    m.max(c.x + rad)
                } else {
                    m
                }
            }
        }
    }
}

fn rz(o: Vec3, a: Vec3, p: Vec3) -> Vec2 {
    let d = p - o;
    let z = d.dot(a);
    Vec2::new((d - a * z).len(), z)
}

/// The axis of a surface of revolution (point, unit direction), `None` for other kinds.
fn axis_of(s: &Surface) -> Option<(Vec3, Vec3)> {
    match s {
        Surface::Plane { frame } => Some((frame.o, frame.z.normalize())),
        Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } | Surface::Sphere { frame, .. } | Surface::Torus { frame, .. } => {
            Some((frame.o, frame.z.normalize()))
        }
        _ => None,
    }
}

/// The circles (parallels) bounding a face, as `(r, z)`: edges whose ends and middle keep the same `(r, z)`.
fn parallels(b: &Body, f: FaceId, o: Vec3, a: Vec3, eps: f64) -> Vec<Vec2> {
    let mut out: Vec<Vec2> = vec![];
    for &l in &b.face(f).loops {
        for &c in &b.lp(l).coedges {
            let ed = b.edge(b.coedge(c).edge);
            let ps: Vec<Vec2> = [0.0, 0.37, 0.5, 1.0].iter().map(|&s| rz(o, a, ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * s))).collect();
            if ps.iter().all(|p| p.dist(ps[0]) <= eps) && !out.iter().any(|q| q.dist(ps[0]) <= eps) {
                out.push(ps[0]);
            }
        }
    }
    out
}

/// The tool as a solid of revolution, or why it is not one this sweep reads.
fn turned(b: &Body, tol: f64) -> Result<Turned, String> {
    let (o, a, chain, eps, scale) = turned_pieces(b, tol)?;
    chain_axis_to_axis(o, a, chain, eps, scale)
}

/// The pieces of the half section `(r, z)` of a solid of revolution (one per face, in face order), with its axis, and the
/// tolerances used to read them.
fn turned_pieces(b: &Body, tol: f64) -> Result<(Vec3, Vec3, Vec<Piece>, f64, f64), String> {
    let faces: Vec<FaceId> = b.face_ids().collect();
    let (lo, hi) = b.bbox();
    let scale = (hi - lo).len().max(1.0);
    let eps = 1e-9 * scale;
    // the axis: that of the first face that is not a plane
    let (o, a) = faces
        .iter()
        .find(|&&f| !matches!(b.face(f).surface, Surface::Plane { .. }))
        .and_then(|&f| axis_of(&b.face(f).surface))
        .ok_or("the tool has no round face to take an axis from")?;
    let mut chain: Vec<Piece> = vec![];
    for &f in &faces {
        let s = &b.face(f).surface;
        let (so, sa) = axis_of(s).ok_or_else(|| format!("face {} is not a plane or a surface of revolution", b.face_id_str(f)))?;
        let on_axis = |p: Vec3| ((p - o) - a * (p - o).dot(a)).len() <= eps;
        if sa.cross(a).len() > 1e-12 || !matches!(s, Surface::Plane { .. }) && !on_axis(so) {
            return Err(format!("face {} is not about the tool's axis", b.face_id_str(f)));
        }
        let ps = parallels(b, f, o, a, eps);
        let centre = rz(o, a, so);
        let piece = match (s, &ps[..]) {
            (Surface::Plane { .. }, [p, q]) => Piece::Line(*p, *q),
            (Surface::Plane { .. }, [p]) => Piece::Line(*p, Vec2::new(0.0, p.y)),
            (Surface::Cylinder { .. }, [p, q]) | (Surface::Cone { .. }, [p, q]) => Piece::Line(*p, *q),
            (Surface::Cone { frame, r, semi_angle }, [p]) => {
                // the apex: where the radius r + v tan(semi) is 0
                let t = semi_angle.tan();
                if t.abs() < 1e-12 {
                    return Err("a cone face without an apex has one rim".into());
                }
                let apex = frame.o + frame.z.normalize() * (-r / t);
                Piece::Line(*p, rz(o, a, apex))
            }
            (Surface::Sphere { r, .. }, [p, q]) | (Surface::Torus { minor: r, .. }, [p, q]) => {
                let c = match s {
                    Surface::Torus { major, .. } => Vec2::new(*major, centre.y),
                    _ => Vec2::new(0.0, centre.y),
                };
                if (c.dist(*p) - r).abs() > 1e-7 * scale || (c.dist(*q) - r).abs() > 1e-7 * scale {
                    return Err(format!("the rims of face {} are not on its meridian circle", b.face_id_str(f)));
                }
                // which way round: the arc whose middle lies on the body's boundary
                let mid = |ccw: bool| {
                    let ang = |v: Vec2| (v.y - c.y).atan2(v.x - c.x);
                    let (a0, mut a1) = (ang(*p), ang(*q));
                    if ccw {
                        while a1 <= a0 {
                            a1 += std::f64::consts::TAU;
                        }
                    } else {
                        while a1 >= a0 {
                            a1 -= std::f64::consts::TAU;
                        }
                    }
                    let m = 0.5 * (a0 + a1);
                    Vec2::new(c.x + r * m.cos(), c.y + r * m.sin())
                };
                let x = if a.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
                let x = (x - a * x.dot(a)).normalize();
                let on = |m: Vec2| m.x >= -eps && matches!(ck_topo::region::classify_near(b, o + x * m.x + a * m.y, 1e-6 * scale), ck_topo::region::Containment::On);
                match (on(mid(true)), on(mid(false))) {
                    (true, false) => Piece::Arc(*p, *q, c, true),
                    (false, true) => Piece::Arc(*p, *q, c, false),
                    _ => return Err(format!("which way face {} runs round its meridian is not clear", b.face_id_str(f))),
                }
            }
            _ => return Err(format!("face {} has {} rims, which this sweep does not read", b.face_id_str(f), ps.len())),
        };
        // a degenerate piece (a plane face's rim on the axis) adds nothing
        let (p, q) = piece.ends();
        if p.dist(q) > eps {
            chain.push(piece);
        }
    }
    let _ = tol;
    Ok((o, a, chain, eps, scale))
}

/// The half section chained from the axis to the axis, each level one disc (see [`turned`]).
fn chain_axis_to_axis(o: Vec3, a: Vec3, chain: Vec<Piece>, eps: f64, scale: f64) -> Result<Turned, String> {
    // chain the pieces from the axis to the axis
    let start = (0..chain.len())
        .flat_map(|i| [(i, false), (i, true)])
        .find(|&(i, rev)| {
            let (p, q) = chain[i].ends();
            let s = if rev { q } else { p };
            s.x.abs() <= eps
        })
        .ok_or("the tool's section does not reach its axis")?;
    let mut left: Vec<Piece> = chain.clone();
    let first = left.remove(start.0);
    let mut out = vec![if start.1 { first.reversed() } else { first }];
    while !left.is_empty() {
        let end = out.last().unwrap().ends().1;
        if end.x.abs() <= eps {
            break;
        }
        let k = (0..left.len())
            .flat_map(|i| [(i, false), (i, true)])
            .find(|&(i, rev)| {
                let (p, q) = left[i].ends();
                (if rev { q } else { p }).dist(end) <= 1e-7 * scale
            })
            .ok_or("the tool's section does not close")?;
        let pc = left.remove(k.0);
        out.push(if k.1 { pc.reversed() } else { pc });
    }
    if !left.is_empty() || out.last().unwrap().ends().1.x.abs() > eps {
        return Err("the tool's section is not one chain from its axis to its axis".into());
    }
    // every level of the tool must be one disc: the chain runs one way along the axis (levels with a hole, or two rims,
    // sweep more than their outline carried along)
    let mut zs: Vec<f64> = vec![];
    for p in &out {
        match *p {
            Piece::Line(a0, b0) => zs.extend([a0.y, b0.y]),
            Piece::Arc(a0, b0, c, ccw) => {
                let rad = c.dist(a0);
                let ang = |v: Vec2| (v.y - c.y).atan2(v.x - c.x);
                let (t0, mut t1) = (ang(a0), ang(b0));
                if ccw {
                    while t1 <= t0 {
                        t1 += std::f64::consts::TAU;
                    }
                } else {
                    while t1 >= t0 {
                        t1 -= std::f64::consts::TAU;
                    }
                }
                zs.extend((0..=32).map(|k| c.y + rad * (t0 + (t1 - t0) * k as f64 / 32.0).sin()));
            }
        }
    }
    let up = zs.windows(2).all(|w| w[1] >= w[0] - eps);
    let down = zs.windows(2).all(|w| w[1] <= w[0] + eps);
    if !(up || down) {
        return Err("a level of the tool is not one disc (its section turns back along the axis)".into());
    }
    Ok(Turned { o, a, chain: out })
}

/// A solid of revolution with a bore (its half section a closed loop clear of the axis, each level one ring): the same tool
/// with the bore filled (each level the disc of the ring's outer rim) and the largest radius of the bore. Its section's lowest
/// and highest points must be ends of pieces, and the two chains between them must each run one way along the axis.
fn turned_bored(b: &Body, tol: f64) -> Result<Bored, String> {
    let faces: Vec<FaceId> = b.face_ids().collect();
    // a whole ring (one torus face, its tube clear of the axis): its section is the tube's circle
    let ring = match &faces[..] {
        [f] => match &b.face(*f).surface {
            Surface::Torus { frame, major, minor } if *major > *minor * (1.0 + 1e-9) => Some((frame.o, frame.z.normalize(), *major, *minor)),
            _ => None,
        },
        _ => None,
    };
    let (o, a, pieces, eps, scale) = match ring {
        Some((o, a, big, r)) => {
            let (lo, hi, c) = (Vec2::new(big, -r), Vec2::new(big, r), Vec2::new(big, 0.0));
            let scale = (big + r).max(1.0);
            (o, a, vec![Piece::Arc(lo, hi, c, true), Piece::Arc(hi, lo, c, true)], 1e-9 * scale, scale)
        }
        None => turned_pieces(b, tol)?,
    };
    if pieces.is_empty() {
        return Err("the tool has no section".into());
    }
    if pieces.iter().any(|p| p.ends().0.x.abs() <= eps || p.ends().1.x.abs() <= eps) {
        return Err("the tool's section reaches its axis".into());
    }
    // chain into one closed loop
    let mut left = pieces.clone();
    let mut lp = vec![left.remove(0)];
    while !left.is_empty() {
        let end = lp.last().unwrap().ends().1;
        let k = (0..left.len())
            .flat_map(|i| [(i, false), (i, true)])
            .find(|&(i, rev)| {
                let (p, q) = left[i].ends();
                (if rev { q } else { p }).dist(end) <= 1e-7 * scale
            })
            .ok_or("the tool's section does not close")?;
        let pc = left.remove(k.0);
        lp.push(if k.1 { pc.reversed() } else { pc });
    }
    if lp.last().unwrap().ends().1.dist(lp[0].ends().0) > 1e-7 * scale {
        return Err("the tool's section is not one loop".into());
    }
    // z along a piece, sampled (arcs bulge)
    let zs_of = |p: &Piece| -> Vec<Vec2> {
        match *p {
            Piece::Line(a0, b0) => vec![a0, b0],
            Piece::Arc(a0, b0, c, ccw) => {
                let rad = c.dist(a0);
                let ang = |v: Vec2| (v.y - c.y).atan2(v.x - c.x);
                let (t0, mut t1) = (ang(a0), ang(b0));
                if ccw {
                    while t1 <= t0 {
                        t1 += std::f64::consts::TAU;
                    }
                } else {
                    while t1 >= t0 {
                        t1 -= std::f64::consts::TAU;
                    }
                }
                (0..=64).map(|k| {
                    let t = t0 + (t1 - t0) * k as f64 / 64.0;
                    Vec2::new(c.x + rad * t.cos(), c.y + rad * t.sin())
                }).collect()
            }
        }
    };
    let n = lp.len();
    let starts: Vec<Vec2> = lp.iter().map(|p| p.ends().0).collect();
    let zmin = lp.iter().flat_map(&zs_of).map(|v| v.y).fold(f64::INFINITY, f64::min);
    let zmax = lp.iter().flat_map(&zs_of).map(|v| v.y).fold(f64::NEG_INFINITY, f64::max);
    // the lowest and highest points: piece starts (where several, the one of largest r)
    let pick = |z: f64| -> Option<usize> {
        (0..n).filter(|&i| (starts[i].y - z).abs() <= eps).max_by(|&i, &j| starts[i].x.total_cmp(&starts[j].x))
    };
    let (Some(i0), Some(i1)) = (pick(zmin), pick(zmax)) else {
        return Err("the tool's section has its lowest or highest point inside a piece".into());
    };
    let run = |from: usize, to: usize| -> Vec<Piece> {
        let mut out = vec![];
        let mut k = from;
        while k != to {
            out.push(lp[k]);
            k = (k + 1) % n;
        }
        out
    };
    let (c1, c2) = (run(i0, i1), run(i1, i0));
    let mono = |c: &[Piece], up: bool| {
        let pts: Vec<Vec2> = c.iter().flat_map(&zs_of).collect();
        pts.windows(2).all(|w| if up { w[1].y >= w[0].y - eps } else { w[1].y <= w[0].y + eps })
    };
    if !(mono(&c1, true) && mono(&c2, false)) {
        return Err("a level of the tool is not one ring (its section turns back along the axis)".into());
    }
    // the outer chain is the one farther from the axis at mid height
    let mid_r = |c: &[Piece]| -> f64 {
        let zm = 0.5 * (zmin + zmax);
        let pts: Vec<Vec2> = c.iter().flat_map(&zs_of).collect();
        pts.iter().min_by(|p, q| (p.y - zm).abs().total_cmp(&(q.y - zm).abs())).map_or(0.0, |p| p.x)
    };
    let (outer, inner) = if mid_r(&c1) >= mid_r(&c2) { (c1, c2.iter().rev().map(|p| p.reversed()).collect::<Vec<_>>()) } else { (c2.iter().rev().map(|p| p.reversed()).collect(), c1) };
    // outer runs from the lowest point up to the highest
    let bore = inner.iter().map(|p| p.reach()).fold(0.0, f64::max);
    let close = |c: Vec<Piece>| -> Vec<Piece> {
        let (pl, ph) = (c.first().unwrap().ends().0, c.last().unwrap().ends().1);
        let mut chain = vec![Piece::Line(Vec2::new(0.0, pl.y), pl)];
        chain.extend(c);
        chain.push(Piece::Line(ph, Vec2::new(0.0, ph.y)));
        chain
    };
    let filled = chain_axis_to_axis(o, a, close(outer.clone()), eps, scale)?;
    let hole = chain_axis_to_axis(o, a, close(inner.clone()), eps, scale)?;
    Ok(Bored { filled, hole, outer, inner, bore })
}

/// A tool with a bore read as two solids of revolution: `filled` (every level the disc of its outer rim) and `hole` (every
/// level the disc of its bore), with the two chains of its section (each from its lowest point to its highest) and the bore's
/// largest radius.
struct Bored {
    filled: Turned,
    hole: Turned,
    outer: Vec<Piece>,
    inner: Vec<Piece>,
    bore: f64,
}

/// `int F(r) dz` along a chain of pieces (from its lowest point to its highest), by 5-point Gauss on `n` steps a piece.
fn chain_integral(chain: &[Piece], n: usize, f: &dyn Fn(f64) -> f64) -> f64 {
    const X: [f64; 5] = [-0.906_179_845_938_664, -0.538_469_310_105_683, 0.0, 0.538_469_310_105_683, 0.906_179_845_938_664];
    const W: [f64; 5] = [0.236_926_885_056_189, 0.478_628_670_499_366, 0.568_888_888_888_889, 0.478_628_670_499_366, 0.236_926_885_056_189];
    let mut s = 0.0;
    for p in chain {
        // (r, dz/dt) at the parameter t in [t0, t1]
        let (t0, t1, at): (f64, f64, Box<dyn Fn(f64) -> (f64, f64)>) = match *p {
            Piece::Line(a0, b0) => (0.0, 1.0, Box::new(move |t: f64| (a0.x + (b0.x - a0.x) * t, b0.y - a0.y))),
            Piece::Arc(a0, b0, c, ccw) => {
                let rad = c.dist(a0);
                let ang = |v: Vec2| (v.y - c.y).atan2(v.x - c.x);
                let (u0, mut u1) = (ang(a0), ang(b0));
                if ccw {
                    while u1 <= u0 {
                        u1 += std::f64::consts::TAU;
                    }
                } else {
                    while u1 >= u0 {
                        u1 -= std::f64::consts::TAU;
                    }
                }
                (u0, u1, Box::new(move |t: f64| (c.x + rad * t.cos(), rad * t.cos())))
            }
        };
        for k in 0..n {
            let (a0, b0) = (t0 + (t1 - t0) * k as f64 / n as f64, t0 + (t1 - t0) * (k + 1) as f64 / n as f64);
            let (m, h) = (0.5 * (a0 + b0), 0.5 * (b0 - a0));
            for (x, w) in X.iter().zip(W) {
                let (r, dz) = at(m + h * x);
                s += w * h * f(r) * dz;
            }
        }
    }
    s
}

/// The swept volume of a tool with a bore slid by `l` square to its axis, level by level: each level is a ring of outer radius
/// `R` and bore `r`, which sweeps the stadium of its rim (`pi R^2 + 2 R l`) less the lens of its bore at the start and at the end
/// (two discs of radius `r` with centres `l` apart: `2 r^2 acos(l / 2r) - (l / 2) sqrt(4 r^2 - l^2)` while `l < 2r`).
fn bored_slide_volume(t: &Bored, l: f64) -> f64 {
    let stadium = |r: f64| std::f64::consts::PI * r * r + 2.0 * r * l;
    let lens = |r: f64| if l < 2.0 * r { 2.0 * r * r * (l / (2.0 * r)).acos() - 0.5 * l * (4.0 * r * r - l * l).sqrt() } else { 0.0 };
    chain_integral(&t.outer, 2048, &stadium) - chain_integral(&t.inner, 2048, &lens)
}

/// The solid of revolution of a tool's half section (closed along the axis).
fn turned_body(feature: &str, t: &Turned) -> Result<Body, String> {
    let x = {
        let x = if t.a.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
        (x - t.a * x.dot(t.a)).normalize()
    };
    let frame = Frame { o: t.o, x, y: t.a, z: x.cross(t.a) };
    let mut segs: Vec<ProfileSeg> = t.chain.iter().enumerate().map(|(i, p)| p.seg(&format!("f{i}"))).collect();
    let (end, start) = (t.chain.last().unwrap().ends().1, t.chain[0].ends().0);
    segs.push(ProfileSeg::line("fa", end, start));
    let prof = Profile::new(frame, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized();
    ck_topo::make::revolve::revolve(feature, &prof, t.o, t.a, 0.0, std::f64::consts::TAU).map_err(|e| format!("the filled tool cannot be built: {e}"))
}

/// The section of the turned tool in the plane through its axis holding `x` (unit, square to the axis), centred on the
/// point `at` of the axis, as a profile with its frame normal `x cross a` (the half section and its mirror), its area, and
/// the tool's half width.
fn axial_section(t: &Turned, at: Vec3, x: Vec3) -> (Profile, f64, f64) {
    let shift = (at - t.o).dot(t.a);
    let sh = |p: Piece| -> Piece {
        let m = |v: Vec2| Vec2::new(v.x, v.y - shift);
        match p {
            Piece::Line(a, b) => Piece::Line(m(a), m(b)),
            Piece::Arc(a, b, c, ccw) => Piece::Arc(m(a), m(b), m(c), ccw),
        }
    };
    let half: Vec<Piece> = t.chain.iter().map(|&p| sh(p)).collect();
    let mut segs: Vec<ProfileSeg> = half.iter().enumerate().map(|(i, p)| p.seg(&format!("m{i}"))).collect();
    for (i, p) in half.iter().rev().enumerate() {
        segs.push(p.mirrored().reversed().seg(&format!("n{i}")));
    }
    let w = half.iter().map(|p| p.reach()).fold(0.0, f64::max);
    let frame = Frame { o: at, x, y: t.a, z: x.cross(t.a) };
    let lp = ProfileLoop::new(segs);
    let area = lp.signed_area().abs();
    (Profile::new(frame, vec![ProfileRegion { outer: lp, holes: vec![] }]).normalized(), area, w)
}

/// The tool's volume by Pappus: the half section's area times the path of its centroid, `2 pi int r dA`, by Green's theorem
/// on the closed half section (the chain and the axis back).
fn turned_volume(t: &Turned) -> f64 {
    // int r dA = -int r z dr... use  int r dA = oint (r^2 / 2) dz  over the closed boundary (ccw)
    let mut s = 0.0;
    for p in &t.chain {
        match *p {
            Piece::Line(a, b) => {
                // r(t) = a.r + t dr, dz = (b.z - a.z) dt
                let (dr, dz) = (b.x - a.x, b.y - a.y);
                s += 0.5 * dz * (a.x * a.x + a.x * dr + dr * dr / 3.0);
            }
            Piece::Arc(a, b, c, ccw) => {
                let rad = c.dist(a);
                let ang = |v: Vec2| (v.y - c.y).atan2(v.x - c.x);
                let (t0, mut t1) = (ang(a), ang(b));
                if ccw {
                    while t1 <= t0 {
                        t1 += std::f64::consts::TAU;
                    }
                } else {
                    while t1 >= t0 {
                        t1 -= std::f64::consts::TAU;
                    }
                }
                // r = cx + R cos, z = cz + R sin, dz = R cos dt: int (r^2/2) dz by Gauss on 64 steps (a smooth integrand)
                let n = 64;
                for k in 0..n {
                    let (u0, u1) = (t0 + (t1 - t0) * k as f64 / n as f64, t0 + (t1 - t0) * (k + 1) as f64 / n as f64);
                    const X: [f64; 5] = [-0.906_179_845_938_664, -0.538_469_310_105_683, 0.0, 0.538_469_310_105_683, 0.906_179_845_938_664];
                    const W: [f64; 5] = [0.236_926_885_056_189, 0.478_628_670_499_366, 0.568_888_888_888_889, 0.478_628_670_499_366, 0.236_926_885_056_189];
                    let (m, h) = (0.5 * (u0 + u1), 0.5 * (u1 - u0));
                    for (x, w) in X.iter().zip(W) {
                        let u = m + h * x;
                        let r = c.x + rad * u.cos();
                        s += w * h * 0.5 * r * r * rad * u.cos();
                    }
                }
            }
        }
    }
    // the axis closes the boundary (r = 0 adds nothing); the sign follows the chain's sense
    2.0 * std::f64::consts::PI * s.abs()
}

fn volume(b: &Body) -> f64 {
    ck_topo::mass::signed_volume(b, &b.face_ids().collect::<Vec<FaceId>>())
}

fn unite(a: &Body, b: &Body, tol: f64) -> Result<Body, String> {
    let o = boolean(a, b, Op::Union, tol).map_err(|e| e.to_string())?;
    if let Some(m) = o.mismatch {
        return Err(format!("the union's {} {:.6} is outside {:.6} to {:.6}", m.what, m.got, m.expected_min, m.expected_max));
    }
    Ok(o.body)
}

/// Relative agreement used by the closed-form checks (the kernel's own integration of the result against the closed form):
/// a band that folds or meets itself, or a tool joined wrongly, is off by far more.
const CHECK: f64 = 1e-6;

fn close(got: f64, want: f64) -> bool {
    (got - want).abs() <= CHECK * want.abs().max(1e-12)
}

/// The band (the section carried along the path) united with the tool at the start and at the end; checked against
/// `area * length + tool volume`.
fn assemble(feature: &str, body: &Body, ends: Option<(Body, Body)>, profile: &Profile, area: f64, path: &[PathSeg], join_tol: f64, tol: f64) -> Result<SweptSolid, SweepSolidError> {
    let length = arc_length(path);
    let band = crate::sweep::sweep_joined(feature, profile, path, 0.0, join_tol).map_err(|e| failed(format!("the sweep of the tool's section along the path failed: {e}")))?;
    let vb = volume(&band);
    if !close(vb, area * length) {
        return Err(failed(format!(
            "the tool's section carried along the path has volume {vb:.9}, not its area times the path's length {:.9}",
            area * length
        )));
    }
    let start = path.first().unwrap().start();
    let end = path.last().unwrap().end();
    let vt = volume(body);
    // the tool at each end, or (a ball) the half ball behind the start and the half ball ahead of the end, which meet
    // the band on its flat end caps
    let (first, last) = match ends {
        Some(e) => e,
        None => {
            let mut last = body.clone();
            last.transform(&ck_core::xform::Xform::translation(end - start));
            (body.clone(), last)
        }
    };
    let mut why = String::new();
    for order in [[0usize, 1], [1, 0]] {
        let ends = [&first, &last];
        let r = unite(&band, ends[order[0]], tol).and_then(|u| unite(&u, ends[order[1]], tol));
        match r {
            Ok(out) => {
                let v = volume(&out);
                let want = area * length + vt;
                if !close(v, want) {
                    if why.is_empty() {
                        why = format!("the swept volume {v:.9} is not the band's {:.9} plus the tool's {vt:.9}", area * length);
                    }
                    continue;
                }
                let issues = ck_topo::check::check(&out, tol);
                if !issues.is_empty() {
                    if why.is_empty() {
                        why = format!("the swept body is not a valid closed solid ({} problems)", issues.len());
                    }
                    continue;
                }
                return Ok(SweptSolid { body: out, pieces: vec![vb, vt, vt] });
            }
            Err(e) if why.is_empty() => why = e,
            Err(_) => {}
        }
    }
    Err(failed(why))
}

/// The half of the ball of radius `r` about `c` on the side `d` (unit) points to: a quarter disc turned about the line
/// through `c` along `d`, its flat face the disc square to `d` through `c`.
fn half_ball(feature: &str, c: Vec3, d: Vec3, r: f64) -> Result<Body, String> {
    let x = if d.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let x = (x - d * x.dot(d)).normalize();
    let frame = Frame { o: c, x, y: d, z: x.cross(d) };
    let p = |u: f64, w: f64| Vec2::new(u, w);
    let segs = vec![
        ProfileSeg::arc("hb", p(0.0, 0.0), p(r, 0.0), p(0.0, r)),
        ProfileSeg::line("hc", p(0.0, r), p(0.0, 0.0)),
        ProfileSeg::line("ha", p(0.0, 0.0), p(r, 0.0)),
    ];
    let prof = Profile::new(frame, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized();
    ck_topo::make::revolve::revolve(feature, &prof, c, d, 0.0, std::f64::consts::TAU).map_err(|e| format!("the half ball cannot be built: {e}"))
}

/// The solid `body` fills while it is carried along `path` (see the module doc).
pub fn sweep_along(feature: &str, body: &Body, path: &[PathSeg], carry: Carry, join_tol: f64, tol: f64) -> Result<SweptSolid, SweepSolidError> {
    // the tool at the start and at the end carry the same names: told apart as for the other sweeps
    sweep_along_raw(feature, body, path, carry, join_tol, tol).map(|mut s| {
        crate::sweep_solid::dedupe_names(&mut s.body, feature);
        s
    })
}

fn sweep_along_raw(feature: &str, body: &Body, path: &[PathSeg], carry: Carry, join_tol: f64, tol: f64) -> Result<SweptSolid, SweepSolidError> {
    let _ = carry; // both carries leave the tools this builds in the same places (see the module doc)
    if path.is_empty() {
        return Err(failed("the path has no pieces".into()));
    }
    let start = path[0].start();
    let end = path.last().unwrap().end();
    if start.dist(end) <= join_tol {
        return Err(unsupported("the path is closed: a tool carried round a closed path is not built".into()));
    }
    let t0 = path[0].start_tangent().ok_or_else(|| failed("the path does not start moving".into()))?;
    let faces: Vec<FaceId> = body.face_ids().collect();
    let (lo, hi) = body.bbox();
    let scale = (hi - lo).len().max(1.0);
    // a ball: its great circle square to the path, carried along it
    if let [f] = &faces[..] {
        if let Surface::Sphere { frame, r } = &body.face(*f).surface {
            if frame.o.dist(start) > 1e-9 * scale.max(start.len()) {
                return Err(unsupported(format!(
                    "the ball's centre ({:.6}, {:.6}, {:.6}) is not the path's start ({:.6}, {:.6}, {:.6})",
                    frame.o.x, frame.o.y, frame.o.z, start.x, start.y, start.z
                )));
            }
            band_clear(path, *r)?;
            let x = {
                let x = if t0.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
                (x - t0 * x.dot(t0)).normalize()
            };
            let frame = Frame { o: start, x, y: t0.cross(x), z: t0 };
            let c = Vec2::new(0.0, 0.0);
            let segs = vec![ProfileSeg::arc("ca", c, Vec2::new(*r, 0.0), Vec2::new(-*r, 0.0)), ProfileSeg::arc("cb", c, Vec2::new(-*r, 0.0), Vec2::new(*r, 0.0))];
            let prof = Profile::new(frame, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized();
            let area = std::f64::consts::PI * r * r;
            let t1 = path.last().unwrap().reversed().start_tangent().map(|d| -d).ok_or_else(|| failed("the path does not end moving".into()))?;
            let behind = half_ball(feature, start, -t0, *r).map_err(failed)?;
            let ahead = half_ball(feature, end, t1, *r).map_err(failed)?;
            return assemble(feature, body, Some((behind, ahead)), &prof, area, path, join_tol, tol);
        }
    }
    // a solid of revolution upright on a plane path
    let t = turned(body, tol).map_err(|why| unsupported(format!("the tool is neither a ball nor a solid of revolution this sweep reads: {why}")))?;
    let vt = volume(body);
    let vp = turned_volume(&t);
    if !close(vt, vp) {
        return Err(unsupported(format!("the tool's volume {vt:.9} is not that of its section turned about its axis ({vp:.9}): it is not read as a solid of revolution")));
    }
    let foot = t.o + t.a * (start - t.o).dot(t.a);
    if foot.dist(start) > 1e-9 * scale.max(start.len()) {
        return Err(unsupported("the tool's axis does not pass through the path's start".into()));
    }
    let up = match path_plane(path) {
        Some(n) => n,
        // straight lines alone: any plane through them; the axis must be square to the line
        None if path.iter().all(|s| matches!(s, PathSeg::Line { .. })) && path.len() == 1 => t.a,
        None => return Err(unsupported("the path does not lie in one plane: a solid of revolution is carried only along a plane path square to its axis".into())),
    };
    if up.cross(t.a).len() > 1e-9 || t0.dot(t.a).abs() > 1e-9 {
        return Err(unsupported("the tool's axis is not square to the plane of the path".into()));
    }
    let x = t.a.cross(t0).normalize();
    let (prof, area, w) = axial_section(&t, start, x);
    band_clear(path, w)?;
    assemble(feature, body, None, &prof, area, path, join_tol, tol)
}

/// A ball turned (no rise) about an axis that passes through it: `Some` with the solid, else `None`.
///
/// Each circle about the axis meets the ball in one arc (a circle and the ball's disc at that height meet in at most two points),
/// centred on the half plane through the axis that holds the ball's centre. Turned by `phi`, the arcs sweep on by `phi`, so the
/// solid is the ball at the start, the ball at the end, and the part of the ball's section through the axis on its centre's side
/// (a disc cut by the axis) turned by `phi` between them. The ball's halves behind the start and ahead of the end meet that turned
/// section on its flat ends (a whole ball there would meet it tangentially along a great circle); the halves' discs reach past the
/// axis, and what they leave there is inside the balls at the two ends, which the halves cover on their own sides. Checked against
/// the volume level by level (see [`turned_ball_volume`]).
pub fn turned_ball(feature: &str, body: &Body, motion: Motion, tol: f64) -> Option<Result<SweptSolid, SweepSolidError>> {
    let Motion::Screw { o, a, angle, rise } = motion else { return None };
    if rise.abs() > 1e-12 || angle == 0.0 {
        return None;
    }
    let faces: Vec<FaceId> = body.face_ids().collect();
    let [f] = &faces[..] else { return None };
    let Surface::Sphere { frame, r } = &body.face(*f).surface else { return None };
    let (a, phi) = if angle < 0.0 { (-a.normalize(), -angle) } else { (a.normalize(), angle) };
    let (c, r) = (frame.o, *r);
    let foot = o + a * (c - o).dot(a);
    let d = c.dist(foot);
    // clear of the axis: sweep_turned's construction; on the axis: the turn leaves the ball where it is
    if !(d < r * (1.0 - 1e-9)) || d < 1e-9 * r {
        return None;
    }
    Some(turned_ball_build(feature, body, foot, a, (c - foot) * (1.0 / d), d, r, phi.min(std::f64::consts::TAU), tol))
}

#[allow(clippy::too_many_arguments)]
fn turned_ball_build(feature: &str, body: &Body, foot: Vec3, a: Vec3, x: Vec3, d: f64, r: f64, phi: f64, tol: f64) -> Result<SweptSolid, SweepSolidError> {
    use std::f64::consts::TAU;
    let s = (r * r - d * d).sqrt();
    // the section's part on the centre's side, in (x, a) about the foot of the centre on the axis
    let frame = Frame { o: foot, x, y: a, z: x.cross(a) };
    let segs = vec![
        ProfileSeg::arc("ta", Vec2::new(d, 0.0), Vec2::new(0.0, -s), Vec2::new(0.0, s)),
        ProfileSeg::line("tb", Vec2::new(0.0, s), Vec2::new(0.0, -s)),
    ];
    let prof = Profile::new(frame, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized();
    let turned = ck_topo::make::revolve::revolve(feature, &prof, foot, a, 0.0, phi).map_err(|e| failed(format!("the turned section of the ball cannot be built: {e}")))?;
    let want = turned_ball_volume(d, r, phi);
    let out = if phi >= TAU * (1.0 - 1e-12) {
        turned
    } else {
        let c = foot + x * d;
        let rot = ck_topo::make::revolve::rotation(foot, a, phi);
        let xe = rot.apply_vec(x);
        let ce = rot.apply_point(c);
        // behind the start: the side of the plane through the axis and the centre that the turn leaves (-(a x x))
        let behind = half_ball(feature, c, -a.cross(x), r).map_err(failed)?;
        let ahead = half_ball(feature, ce, a.cross(xe), r).map_err(failed)?;
        let mut why = String::new();
        let mut got = None;
        for order in [[0usize, 1], [1, 0]] {
            let ends = [&behind, &ahead];
            match unite(&turned, ends[order[0]], tol).and_then(|u| unite(&u, ends[order[1]], tol)) {
                Ok(u) if close(volume(&u), want) && ck_topo::check::check(&u, tol).is_empty() => {
                    got = Some(u);
                    break;
                }
                Ok(u) if why.is_empty() => why = format!("the swept volume {:.9} is not the level-by-level volume {want:.9}", volume(&u)),
                Err(e) if why.is_empty() => why = e,
                _ => {}
            }
        }
        got.ok_or_else(|| failed(why))?
    };
    let mut out = out;
    crate::sweep_solid::dedupe_names(&mut out, feature);
    let v = volume(&out);
    if !close(v, want) {
        return Err(failed(format!("the swept volume {v:.9} is not the level-by-level volume {want:.9}")));
    }
    let _ = body;
    Ok(SweptSolid { body: out, pieces: vec![v] })
}

/// The volume a ball (radius `r`, centre `d` from the axis) fills turned by `phi` about the axis, level by level: at height `h`
/// the ball is the disc of radius `R = sqrt(r^2 - h^2)` whose centre is `d` from the axis; the circle of radius `rho` meets it in
/// the arc of half angle `w` (`cos w = (rho^2 + d^2 - R^2) / (2 rho d)`), which the turn spreads to `min(2 pi, 2 w + phi)`. So the
/// level's area is the disc's (`int 2 w rho drho = pi R^2`) plus `phi (rho_max^2 - rho_min^2) / 2` less the overlap past a whole
/// turn, `int rho max(0, 2 w + phi - 2 pi) drho`, integrated numerically with `rho = rho_1 + (rho_2 - rho_1) sin^2` substitutions
/// that take out the square-root ends of `w`.
pub fn turned_ball_volume(d: f64, r: f64, phi: f64) -> f64 {
    use std::f64::consts::PI;
    // h = r sin t, dh = r cos t dt (the ends of the ball are square-root ends in h)
    gauss_n(-PI / 2.0, PI / 2.0, 256, &|t: f64| {
        let h = r * t.sin();
        turned_disc_area(d, (r * r - h * h).max(0.0).sqrt(), phi) * r * t.cos()
    })
}

fn gauss_n(lo: f64, hi: f64, n: usize, f: &dyn Fn(f64) -> f64) -> f64 {
    const X: [f64; 5] = [-0.906_179_845_938_664, -0.538_469_310_105_683, 0.0, 0.538_469_310_105_683, 0.906_179_845_938_664];
    const W: [f64; 5] = [0.236_926_885_056_189, 0.478_628_670_499_366, 0.568_888_888_888_889, 0.478_628_670_499_366, 0.236_926_885_056_189];
    let mut s = 0.0;
    for k in 0..n {
        let (a0, b0) = (lo + (hi - lo) * k as f64 / n as f64, lo + (hi - lo) * (k + 1) as f64 / n as f64);
        let (m, h) = (0.5 * (a0 + b0), 0.5 * (b0 - a0));
        for (x, w) in X.iter().zip(W) {
            s += w * h * f(m + h * x);
        }
    }
    s
}

/// The area a disc of radius `big` whose centre is `d` from the axis covers turned by `phi` about it: the circle of radius
/// `rho` about the axis meets the disc in the arc of half angle `w` (`cos w = (rho^2 + d^2 - big^2) / (2 rho d)`), which the
/// turn spreads to `min(2 pi, 2 w + phi)`. So the area is the disc's plus `phi (rho_max^2 - rho_min^2) / 2` less the overlap
/// past a whole turn, `int rho max(0, 2 w + phi - 2 pi) drho`, taken numerically where it is not zero (`w > pi - phi / 2`), with
/// a `sin^2` step that takes out the square-root end of `w` where it reaches `pi`.
fn turned_disc_area(d: f64, big: f64, phi: f64) -> f64 {
    use std::f64::consts::{PI, TAU};
    if big <= 0.0 {
        return 0.0;
    }
    if phi >= TAU {
        let lo = (d - big).max(0.0);
        return PI * ((d + big) * (d + big) - lo * lo);
    }
    let (lo, hi) = ((d - big).max(0.0), d + big);
    let mut area = PI * big * big + 0.5 * phi * (hi * hi - lo * lo);
    let k = PI - phi / 2.0;
    let wof = |rho: f64| -> f64 { ((rho * rho + d * d - big * big) / (2.0 * rho * d)).clamp(-1.0, 1.0).acos() };
    let over = |rho: f64| rho * (2.0 * wof(rho) + phi - TAU).max(0.0);
    // w > k between the roots of rho^2 - 2 rho d cos k + d^2 - big^2 = 0 (below the smaller one, when big > d, w = pi)
    let ck = k.cos();
    let disc = d * d * ck * ck - (d * d - big * big);
    if disc < 0.0 {
        return area;
    }
    let r2 = d * ck + disc.sqrt();
    if big > d {
        let r1 = big - d;
        area -= 0.5 * phi * r1 * r1; // w = pi on [0, r1]: the overlap is rho phi
        if r2 > r1 {
            area -= gauss_n(0.0, PI / 2.0, 64, &|u: f64| {
                let rho = r1 + (r2 - r1) * u.sin().powi(2);
                over(rho) * (r2 - r1) * 2.0 * u.sin() * u.cos()
            });
        }
    } else {
        let r1 = d * ck - disc.sqrt();
        if r2 > r1 {
            area -= gauss_n(r1, r2, 64, &over);
        }
    }
    area
}

/// A solid of revolution (each level one disc) turned, without rise, about an axis parallel to its own that passes through it:
/// `Some` with the solid, else `None`. As for [`turned_ball`]: the part of its section through both axes on its own side of the
/// turn axis turned by the angle, with the halves of the tool behind the start and ahead of the end. Checked against the
/// volume level by level.
pub fn turned_across(feature: &str, body: &Body, motion: Motion, tol: f64) -> Option<Result<SweptSolid, SweepSolidError>> {
    use std::f64::consts::TAU;
    let Motion::Screw { o, a, angle, rise } = motion else { return None };
    if rise.abs() > 1e-12 || angle == 0.0 || body.face_ids().count() < 2 {
        return None;
    }
    let t = turned(body, tol).ok()?;
    let (a, phi) = if angle < 0.0 { (-a.normalize(), -angle) } else { (a.normalize(), angle) };
    if t.a.cross(a).len() > 1e-9 {
        return None;
    }
    let foot = o + a * (t.o - o).dot(a);
    let dv = t.o - foot;
    let d = dv.len();
    let reach = t.chain.iter().map(|p| p.reach()).fold(0.0, f64::max);
    if d <= 1e-9 * reach.max(1.0) || d >= reach * (1.0 - 1e-9) {
        return None;
    }
    let x = dv * (1.0 / d);
    let phi = phi.min(TAU);
    Some((|| {
        let (prof, _, _) = axial_section(&t, t.o, x);
        let clipped = crate::sweep_solid::clip_positive(&prof, Vec2::new(1.0, 0.0), d)
            .ok_or_else(|| failed("the tool's section could not be cut at the turn axis".into()))?;
        let turned_sec = ck_topo::make::revolve::revolve(feature, &clipped, foot, a, 0.0, phi)
            .map_err(|e| failed(format!("the turned section of the tool cannot be built: {e}")))?;
        let want = chain_integral(&t.chain, 1024, &|big: f64| turned_disc_area(d, big, phi)).abs();
        let mut out = if phi >= TAU * (1.0 - 1e-12) {
            turned_sec
        } else {
            let behind = half_turned(feature, &t, -x, a).map_err(failed)?;
            let mut ahead = half_turned(feature, &t, x, a).map_err(failed)?;
            ahead.transform(&ck_topo::make::revolve::rotation(foot, a, phi));
            let mut why = String::new();
            let mut got = None;
            for (p, q) in [(&behind, &ahead), (&ahead, &behind)] {
                match unite(&turned_sec, p, tol).and_then(|u| unite(&u, q, tol)) {
                    Ok(u) if close(volume(&u), want) && ck_topo::check::check(&u, tol).is_empty() => {
                        got = Some(u);
                        break;
                    }
                    Ok(u) if why.is_empty() => why = format!("the swept volume {:.9} is not the level-by-level volume {want:.9}", volume(&u)),
                    Err(e) if why.is_empty() => why = e,
                    _ => {}
                }
            }
            got.ok_or_else(|| failed(why))?
        };
        crate::sweep_solid::dedupe_names(&mut out, feature);
        let v = volume(&out);
        if !close(v, want) {
            return Err(failed(format!("the swept volume {v:.9} is not the level-by-level volume {want:.9}")));
        }
        Ok(SweptSolid { body: out, pieces: vec![v] })
    })())
}

/// A tool with a bore (or a ring), its axis parallel to the turn axis and clear of it, turned (no rise) far enough that every
/// point of its bore leaves the bore: `Some` with the sweep of the tool with its bore filled, else `None`. At each level the bore
/// is surrounded by the tool, so a point of the bore that the turn carries out of it is passed over by the tool on its way; a
/// point at distance `rho >= d - r` from the axis (`d` the axes' distance, `r` the bore's radius) is carried out of the bore once
/// its chord, `2 rho sin(turn / 2)`, is the bore's width.
pub fn turned_bored_tool(feature: &str, body: &Body, motion: Motion, tol: f64) -> Option<Result<SweptSolid, SweepSolidError>> {
    use std::f64::consts::PI;
    let Motion::Screw { o, a, angle, rise } = motion else { return None };
    if rise.abs() > 1e-12 || angle == 0.0 {
        return None;
    }
    if body.face_ids().all(|f| matches!(body.face(f).surface, Surface::Plane { .. } | Surface::Cylinder { .. })) {
        return None;
    }
    let bored = turned_bored(body, tol).ok()?;
    let t = &bored.filled;
    let a = a.normalize();
    if t.a.cross(a).len() > 1e-9 {
        return None;
    }
    let foot = o + a * (t.o - o).dot(a);
    let d = (t.o - foot).len();
    let reach = t.chain.iter().map(|p| p.reach()).fold(0.0, f64::max);
    let r = bored.bore;
    if d <= reach * (1.0 + 1e-9) || 2.0 * (d - r) * (angle.abs().min(PI) / 2.0).sin() < 2.0 * r * (1.0 + 1e-9) {
        return None;
    }
    let filled = match turned_body(feature, t) {
        Ok(b) => b,
        Err(e) => return Some(Err(failed(e))),
    };
    crate::sweep_turned::turned_round(feature, &filled, motion, tol)
}

/// Half of a turned tool: its half section in the plane through its axis along `x` turned half a turn about `a` (parallel to
/// its axis), so the half on the side `a x x` points to.
fn half_turned(feature: &str, t: &Turned, x: Vec3, a: Vec3) -> Result<Body, String> {
    let frame = Frame { o: t.o, x, y: t.a, z: x.cross(t.a) };
    let mut segs: Vec<ProfileSeg> = t.chain.iter().enumerate().map(|(i, p)| p.seg(&format!("f{i}"))).collect();
    let (end, start) = (t.chain.last().unwrap().ends().1, t.chain[0].ends().0);
    segs.push(ProfileSeg::line("fa", end, start));
    let prof = Profile::new(frame, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized();
    ck_topo::make::revolve::revolve(feature, &prof, t.o, a, 0.0, std::f64::consts::PI).map_err(|e| format!("half the tool cannot be built: {e}"))
}

/// A ball under a screw (a turn with a rise): `Some` with the solid when `body` is one ball and the motion has a rise, else
/// `None` (the general sweep takes it).
pub fn screwed_ball(feature: &str, body: &Body, motion: Motion, tol: f64) -> Option<Result<SweptSolid, SweepSolidError>> {
    let Motion::Screw { o, a, angle, rise } = motion else { return None };
    if rise.abs() < 1e-12 || angle == 0.0 {
        return None;
    }
    let faces: Vec<FaceId> = body.face_ids().collect();
    let [f] = &faces[..] else { return None };
    let Surface::Sphere { frame, .. } = &body.face(*f).surface else { return None };
    let (a, angle, rise) = if angle < 0.0 { (-a.normalize(), -angle, -rise) } else { (a.normalize(), angle, rise) };
    let c = frame.o;
    let foot = o + a * (c - o).dot(a);
    let r = c.dist(foot);
    let path = if r < 1e-9 * c.len().max(1.0) {
        // on the axis the centre slides
        vec![PathSeg::Line { a: c, b: c + a * rise }]
    } else {
        let x = (c - foot) * (1.0 / r);
        let h = crate::helix::Helix { o: foot, a, x, y: a.cross(x), r, k: rise / angle, angle };
        vec![PathSeg::Helix { h, rev: false }]
    };
    Some(sweep_along(feature, body, &path, Carry::Translate, crate::sweep::JOIN_TOL, tol))
}

/// How near the spline through a rolled ball's centre path must stay to the path itself (relative to the path's size).
const ROLLED_FIT: f64 = 1e-9;

/// A ball turned by `angle` about the axis (`o`, unit `a`) with a rise `rise` along it while it slides by `v`, all at a steady
/// rate (at `t` in [0, 1]: turned by `angle t` and raised `rise t`, then slid by `v t`). Its centre runs along
/// `c(t) = o + R(angle t)(c0 - o) + a rise t + v t` (a trochoid when the slide is square to the axis); that path has no exact
/// piece of ours, so it is a spline through its points with its end tangents, its samples doubled until the spline stays
/// within `1e-9` of the path's size of the path between them (checked by the closest point on the path), and the ball
/// is then carried along it ([`sweep_along`]). `Unsupported` for any other body.
#[allow(clippy::too_many_arguments)]
pub fn rolled_ball(feature: &str, body: &Body, o: Vec3, a: Vec3, angle: f64, rise: f64, v: Vec3, tol: f64) -> Result<SweptSolid, SweepSolidError> {
    let faces: Vec<FaceId> = body.face_ids().collect();
    let c0 = match &faces[..] {
        [f] => match &body.face(*f).surface {
            Surface::Sphere { frame, .. } => frame.o,
            _ => return Err(unsupported("a turn and a slide at once are taken for a ball only".into())),
        },
        _ => return Err(unsupported("a turn and a slide at once are taken for a ball only".into())),
    };
    let rot = |t: f64, p: Vec3| ck_topo::make::revolve::rotation(o, a, angle * t).apply_point(p);
    let c = |t: f64| rot(t, c0) + a * (rise * t) + v * t;
    // c'(t) = angle a x (R(c0) - o) + a rise + v; c''(t) = angle^2 a x (a x (R(c0) - o))
    let d1 = |t: f64| a.cross(rot(t, c0) - o) * angle + a * rise + v;
    let d2 = |t: f64| a.cross(a.cross(rot(t, c0) - o)) * (angle * angle);
    let scale = (0..=64).map(|k| c(k as f64 / 64.0).dist(c0)).fold(1.0, f64::max);
    let near_path = |q: Vec3, t0: f64| {
        // closest point of the path to q by Newton on |c(t) - q|^2 from t0
        let mut t = t0;
        for _ in 0..30 {
            let (p, p1, p2) = (c(t), d1(t), d2(t));
            let g = (p - q).dot(p1);
            let h = p1.dot(p1) + (p - q).dot(p2);
            if !(h > 0.0) {
                break;
            }
            let step = g / h;
            t = (t - step).clamp(0.0, 1.0);
            if step.abs() < 1e-15 {
                break;
            }
        }
        c(t).dist(q)
    };
    let mut n = 256;
    loop {
        let pts: Vec<Vec3> = (0..=n).map(|k| c(k as f64 / n as f64)).collect();
        let sp = crate::spline_path::SplinePath::new(&pts, Some(d1(0.0)), Some(d1(1.0)))
            .ok_or_else(|| failed("the ball's centre does not move".into()))?;
        // the spline between its points against the path
        let mut worst = 0.0f64;
        let len = sp.length();
        let mut s_acc = 0.0;
        for k in 0..n {
            let h = pts[k].dist(pts[k + 1]);
            for f in [0.25, 0.5, 0.75] {
                let q = sp.eval((s_acc + h * f).min(len));
                worst = worst.max(near_path(q, (k as f64 + f) / n as f64));
            }
            s_acc += h;
        }
        if worst <= ROLLED_FIT * scale {
            let path = vec![PathSeg::Spline { sp: std::sync::Arc::new(sp), rev: false }];
            return sweep_along(feature, body, &path, Carry::Translate, crate::sweep::JOIN_TOL, tol);
        }
        if n >= 8192 {
            return Err(unsupported(format!(
                "the ball's centre path cannot be followed by a spline within {:.1e} of its size (it strays {worst:.3e})",
                ROLLED_FIT
            )));
        }
        n *= 2;
    }
}

/// A solid of revolution slid square to its axis (`translate`): `Some` with the solid when the body is one this module reads
/// and has a face other than planes and cylinders (plain drums keep their own construction in `sweep_solid`); else `None`.
pub fn slid_turned(feature: &str, body: &Body, v: Vec3, tol: f64) -> Option<Result<SweptSolid, SweepSolidError>> {
    if !(v.len() > 0.0) || body.face_ids().all(|f| matches!(body.face(f).surface, Surface::Plane { .. } | Surface::Cylinder { .. })) {
        return None;
    }
    if body.face_ids().count() == 1 && !body.face_ids().all(|f| matches!(body.face(f).surface, Surface::Torus { .. })) {
        return None;
    }
    if let Ok(t) = turned(body, tol) {
        if t.a.dot(v).abs() > 1e-12 * v.len() {
            return None;
        }
        let path = vec![PathSeg::Line { a: t.o, b: t.o + v }];
        return Some(sweep_along(feature, body, &path, Carry::Translate, crate::sweep::JOIN_TOL, tol));
    }
    // a tool with a bore (each level a ring) slid square to its axis by at least the bore's width: every point of the bore is
    // passed over by the ring (along the slide a point of the bore leaves the bore, and to get clear of the tool it must cross
    // the ring), unless it lies in the bore at the start and at the end, which a slide of at least twice the bore's largest
    // radius rules out. So it sweeps what the tool with its bore filled sweeps.
    // A shorter slide leaves, at each level, the lens its bore covers at the start and at the end (a point there stays in the
    // bore all along, the bore being convex), and nothing else: so the solid is the filled tool's sweep less the common part of
    // the hole (the solid of revolution of the bore) at the start and at the end. Checked against the level-by-level volume.
    let bored = turned_bored(body, tol).ok()?;
    let t = &bored.filled;
    if t.a.dot(v).abs() > 1e-12 * v.len() {
        return None;
    }
    Some(slid_bored(feature, &bored, v, tol))
}

fn slid_bored(feature: &str, bored: &Bored, v: Vec3, tol: f64) -> Result<SweptSolid, SweepSolidError> {
    let t = &bored.filled;
    let filled = turned_body(feature, t).map_err(failed)?;
    let path = vec![PathSeg::Line { a: t.o, b: t.o + v }];
    // the filled tool at the start and at the end carry the same names: told apart as for the other sweeps
    let mut s = sweep_along(feature, &filled, &path, Carry::Translate, crate::sweep::JOIN_TOL, tol)?;
    if v.len() >= 2.0 * bored.bore * (1.0 + 1e-9) {
        crate::sweep_solid::dedupe_names(&mut s.body, feature);
        return Ok(s);
    }
    let hole = turned_body(&format!("{feature}h"), &bored.hole).map_err(failed)?;
    let mut moved = hole.clone();
    moved.transform(&ck_core::xform::Xform::translation(v));
    let lens = boolean(&hole, &moved, Op::Intersect, tol).map_err(|e| failed(format!("the bore's lens could not be built: {e}")))?;
    if lens.mismatch.is_some() {
        return Err(failed("the bore's lens did not come out right".into()));
    }
    let out = boolean(&s.body, &lens.body, Op::Cut, tol).map_err(|e| failed(format!("the bore's lens could not be cut from the sweep: {e}")))?;
    if out.mismatch.is_some() {
        return Err(failed("cutting the bore's lens from the sweep did not come out right".into()));
    }
    let mut body = out.body;
    crate::sweep_solid::dedupe_names(&mut body, feature);
    let got = volume(&body);
    let want = bored_slide_volume(bored, v.len());
    if !close(got, want) {
        return Err(failed(format!("the swept volume {got:.9} is not the level-by-level volume {want:.9}")));
    }
    let issues = ck_topo::check::check(&body, tol);
    if !issues.is_empty() {
        return Err(failed(format!("the swept body is not a valid closed solid ({} problems)", issues.len())));
    }
    Ok(SweptSolid { body, pieces: vec![got] })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn helix_length_is_closed_form() {
        let h = crate::helix::Helix { o: Vec3::ZERO, a: Vec3::Z, x: Vec3::X, y: Vec3::Y, r: 5.0, k: 4.0 / std::f64::consts::TAU, angle: 3.0 * std::f64::consts::TAU };
        let l = arc_length(&[PathSeg::Helix { h, rev: false }]);
        let want = 3.0 * (std::f64::consts::TAU * std::f64::consts::TAU * 25.0 + 16.0).sqrt();
        assert!((l - want).abs() < 1e-12 * want, "{l} {want}");
    }

    #[test]
    fn bezier_length_matches_a_fine_polyline() {
        let p = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 0.0), Vec3::new(30.0, 20.0, 0.0)];
        let sp = crate::spline_path::SplinePath::from_cubic_bezier(p).unwrap();
        let l = arc_length(&[PathSeg::Spline { sp: std::sync::Arc::new(sp), rev: false }]);
        // independent value: the arc length of this Bezier by 60-point Gauss-Legendre over 200 steps (offline)
        assert!((l - 36.89725310705664).abs() < 1e-9, "{l}");
    }
}
