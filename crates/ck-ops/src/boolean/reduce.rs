//! Exact booleans of analytic solids that reduce to a plane problem, for the pairs where the general boolean loses the
//! shared part (a lens 2e-5 thick, a cone tip 1e-4 into a plate, coaxial tori that overlap by 0.01, operands 1e5 from the
//! origin) and would report that the solids share nothing.
//!
//! - Two solids of revolution about one axis (balls, ring tori, cylinders and cones between two caps or an apex, and a
//!   box with a face square to the axis whose sides stay clear of the result): their meridian sections are convex
//!   regions bounded by lines and circles. The common part of the sections is found exactly in the plane and revolved.
//! - Two prisms along one direction (cylinders, boxes): their sections are intersected in the plane and extruded over
//!   the heights both span; a cylinder cut by a cylinder that spans its height is the section minus the other's.
//!
//! The solids are recognised from their faces alone (every face on one sphere, one torus, one turned surface and its
//! caps, or six planes), each confirmed by its closed-form volume. A result is checked independently of how it was
//! built before it is returned: its volume integrated over its faces against the closed form of the plane region
//! (Pappus' rule, or area times height), `ck_check::validate` clean, one solid, and no more volume than the smaller
//! operand. Its faces carry the names of the operand faces they lie on.

use ck_core::linalg::{Frame, Vec3};
use ck_geom::surface::Surface;
use ck_geom::Vec2;
use ck_topo::body::{Body, FaceId};
use ck_topo::make::revolve::revolve;
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::f64::consts::{PI, TAU};

/// What [`intersect`] or [`cut`] found.
#[derive(Debug)]
pub enum Reduced {
    /// The pair is not one this module reduces (or an operand is not a recognised solid): the caller decides.
    NotReducible,
    /// The operands share no volume (the plane regions do not overlap, or meet only on their boundary).
    Empty,
    /// The shared part exists but is below what a solid can hold here (thinner than the tolerance), or the exact
    /// construction did not pass its checks: the reason, in words.
    Unbuildable(String),
    /// The exact result, checked.
    Built(Body),
}

/// The feature name the constructions give their faces before the faces take the operands' names.
const MADE: &str = "ck.reduce";

// ------------------------------------------------------------------ recognised solids

#[derive(Clone, Copy, Debug)]
enum Kind {
    Sphere { c: Vec3, r: f64 },
    Torus { c: Vec3, z: Vec3, big: f64, small: f64 },
    /// A cylinder or cone about the line through `o` along `z`: radius `r0` at height `h0`, `r1` at `h1` (`h0 < h1`,
    /// heights along `z` from `o`); a zero radius is an apex (no cap there).
    Turned { o: Vec3, z: Vec3, r0: f64, r1: f64, h0: f64, h1: f64 },
    /// `lo..hi` in the coordinates of the orthonormal frame `f`.
    Block { f: Frame, lo: [f64; 3], hi: [f64; 3] },
}

/// A recognised solid: its kind, its faces by role (Sphere / Torus: `[0]` the round face; Turned: `[0]` the side,
/// `[1]` the cap at `h0`, `[2]` the cap at `h1`; Block: `[2k]` the face at `lo[k]`, `[2k + 1]` the one at `hi[k]`)
/// and its volume.
#[derive(Clone, Debug)]
struct Solid3 {
    kind: Kind,
    roles: Vec<Vec<FaceId>>,
    volume: f64,
}

fn orthonormal(f: &Frame) -> bool {
    let unit = |v: Vec3| (v.len() - 1.0).abs() <= 1e-9;
    unit(f.x) && unit(f.y) && unit(f.z) && f.x.dot(f.y).abs() <= 1e-9 && f.y.dot(f.z).abs() <= 1e-9 && f.z.dot(f.x).abs() <= 1e-9
}

fn parallel(a: Vec3, b: Vec3) -> bool {
    a.cross(b).len() <= 1e-12
}

/// Distance from `p` to the line through `o` along unit `z`.
fn off_line(p: Vec3, o: Vec3, z: Vec3) -> f64 {
    let w = p - o;
    (w - z * w.dot(z)).len()
}

fn near_rel(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * a.abs().max(b.abs()).max(1e-300)
}

/// A single closed solid whose faces are all of one of the recognised kinds, confirmed by its closed-form volume.
fn recognise(b: &Body) -> Option<Solid3> {
    if b.num_faces() == 0 || b.num_lumps() != 1 || b.edge_ids().any(|e| b.edge_coedges(e).len() != 2) {
        return None;
    }
    let faces: Vec<FaceId> = b.face_ids().collect();
    // faces of one surface carry the same frame up to rounding: a tolerance of the solid's own size, plus the rounding of
    // coordinates far from the origin (1e-15 |p|, a few ulps), never one that grows with the distance (1e-9 |p| took two
    // balls 1e-5 apart at 1e5 out for one)
    let scale = |p: Vec3, r: f64| 1e-12 * (1.0 + r.abs()) + 1e-15 * p.len();
    let mut planes: Vec<(FaceId, Frame)> = vec![];
    let mut round: Vec<(FaceId, Surface)> = vec![];
    for &f in &faces {
        match &b.face(f).surface {
            Surface::Plane { frame } if orthonormal(frame) => planes.push((f, *frame)),
            s @ (Surface::Sphere { frame, .. } | Surface::Torus { frame, .. } | Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. }) if orthonormal(frame) => {
                round.push((f, s.clone()))
            }
            _ => return None,
        }
    }
    let kind = match round.first().map(|x| &x.1) {
        None => block(&planes)?,
        Some(Surface::Sphere { frame, r }) => {
            let (c, r) = (frame.o, *r);
            if !planes.is_empty() || !round.iter().all(|(_, s)| matches!(s, Surface::Sphere { frame: f2, r: r2 } if f2.o.dist(c) <= scale(c, r) && near_rel(*r2, r, 1e-12))) {
                return None;
            }
            Kind::Sphere { c, r: r.abs() }
        }
        Some(Surface::Torus { frame, major, minor }) => {
            let (c, z, big, small) = (frame.o, frame.z, *major, minor.abs());
            if !planes.is_empty() || !(big > small && small > 0.0) {
                return None;
            }
            let same = |s: &Surface| matches!(s, Surface::Torus { frame: f2, major: m2, minor: n2 } if f2.o.dist(c) <= scale(c, big) && parallel(f2.z, z) && near_rel(*m2, big, 1e-12) && near_rel(n2.abs(), small, 1e-12));
            if !round.iter().all(|(_, s)| same(s)) {
                return None;
            }
            Kind::Torus { c, z, big, small }
        }
        Some(s0) => turned(s0, &round, &planes, scale)?,
    };
    let roles = roles_of(b, &kind, &planes, &round)?;
    // (measured only once the faces say what solid it is)
    let volume = ck_topo::mass::mass_props(b).volume;
    if !(volume > 0.0 && volume.is_finite()) {
        return None;
    }
    let closed = match kind {
        Kind::Sphere { r, .. } => 4.0 / 3.0 * PI * r * r * r,
        Kind::Torus { big, small, .. } => 2.0 * PI * PI * big * small * small,
        Kind::Turned { r0, r1, h0, h1, .. } => PI * (h1 - h0) * (r0 * r0 + r0 * r1 + r1 * r1) / 3.0,
        Kind::Block { lo, hi, .. } => (hi[0] - lo[0]) * (hi[1] - lo[1]) * (hi[2] - lo[2]),
    };
    near_rel(volume, closed, 1e-6).then_some(Solid3 { kind, roles, volume })
}

/// Six planes in three square pairs: a block in the frame of their normals.
fn block(planes: &[(FaceId, Frame)]) -> Option<Kind> {
    if planes.len() != 6 {
        return None;
    }
    let x = planes[0].1.z;
    let y0 = planes.iter().map(|p| p.1.z).find(|n| n.dot(x).abs() <= 1e-12)?;
    let z = x.cross(y0).normalize();
    let y = z.cross(x);
    let f = Frame { o: Vec3::ZERO, x, y, z };
    let axes = [x, y, z];
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    let mut count = [0usize; 3];
    for (_, pf) in planes {
        let k = axes.iter().position(|a| parallel(*a, pf.z))?;
        let s = pf.o.dot(axes[k]);
        lo[k] = lo[k].min(s);
        hi[k] = hi[k].max(s);
        count[k] += 1;
    }
    (count == [2, 2, 2] && (0..3).all(|k| hi[k] - lo[k] > 0.0)).then_some(Kind::Block { f, lo, hi })
}

/// Cylinder or cone faces about one axis with one or two caps square to it.
fn turned(s0: &Surface, round: &[(FaceId, Surface)], planes: &[(FaceId, Frame)], scale: impl Fn(Vec3, f64) -> f64) -> Option<Kind> {
    let (frame, r, k) = match s0 {
        Surface::Cylinder { frame, r } => (*frame, *r, 0.0),
        Surface::Cone { frame, r, semi_angle } => (*frame, *r, semi_angle.tan()),
        _ => return None,
    };
    if !k.is_finite() {
        return None;
    }
    let same = |s: &Surface| match s {
        Surface::Cylinder { frame: f2, r: r2 } => k == 0.0 && parallel(f2.z, frame.z) && off_line(f2.o, frame.o, frame.z) <= scale(frame.o, r) && near_rel(*r2, r, 1e-12),
        Surface::Cone { frame: f2, r: r2, semi_angle } => {
            // the same cone: same axis, slope and radius where its own origin sits
            k != 0.0 && f2.o.dist(frame.o) <= scale(frame.o, r) && f2.z.dist(frame.z) <= 1e-12 && near_rel(semi_angle.tan(), k, 1e-12) && near_rel(*r2, r, 1e-12)
        }
        _ => false,
    };
    if !round.iter().all(|(_, s)| same(s)) || planes.is_empty() || planes.len() > 2 {
        return None;
    }
    let (o, z) = (frame.o, frame.z);
    let radius = |h: f64| r + h * k;
    let mut hs = vec![];
    for (_, pf) in planes {
        if !parallel(pf.z, z) {
            return None;
        }
        hs.push((pf.o - o).dot(z));
    }
    hs.sort_by(f64::total_cmp);
    let (h0, h1) = match hs.as_slice() {
        [a, b] => (*a, *b),
        [a] if k != 0.0 => {
            let apex = -r / k;
            if apex > *a {
                (*a, apex)
            } else {
                (apex, *a)
            }
        }
        _ => return None,
    };
    let (r0, r1) = (radius(h0), radius(h1));
    // (radii at the apex are exactly zero; elsewhere a cap of no size is not a cap)
    let snap = |x: f64| if x.abs() <= 1e-12 * (1.0 + r.abs()) { 0.0 } else { x };
    let (r0, r1) = (snap(r0), snap(r1));
    if !(h1 > h0 && r0 >= 0.0 && r1 >= 0.0 && r0 + r1 > 0.0) || (r0 == 0.0 && hs.len() == 2) || (r1 == 0.0 && hs.len() == 2) {
        return None;
    }
    Some(Kind::Turned { o, z, r0, r1, h0, h1 })
}

fn roles_of(b: &Body, kind: &Kind, planes: &[(FaceId, Frame)], round: &[(FaceId, Surface)]) -> Option<Vec<Vec<FaceId>>> {
    let _ = b;
    Some(match kind {
        Kind::Sphere { .. } | Kind::Torus { .. } => vec![round.iter().map(|x| x.0).collect()],
        Kind::Turned { o, z, h0, h1, .. } => {
            let mut r = vec![round.iter().map(|x| x.0).collect(), vec![], vec![]];
            for (f, pf) in planes {
                let h = (pf.o - *o).dot(*z);
                let i = if (h - h0).abs() <= (h - h1).abs() { 1 } else { 2 };
                r[i].push(*f);
            }
            r
        }
        Kind::Block { f, lo, hi } => {
            let axes = [f.x, f.y, f.z];
            let mut r = vec![vec![]; 6];
            for (fc, pf) in planes {
                let k = axes.iter().position(|a| parallel(*a, pf.z))?;
                let s = pf.o.dot(axes[k]);
                r[2 * k + usize::from((s - hi[k]).abs() < (s - lo[k]).abs())].push(*fc);
            }
            r
        }
    })
}

// ------------------------------------------------------------------ convex regions in the plane

/// One condition of a convex region: `n·p <= c` (unit `n`), or `|p - m| <= r`.
#[derive(Clone, Copy, Debug)]
enum Con {
    Half { n: Vec2, c: f64 },
    Disc { m: Vec2, r: f64 },
}

/// A condition and the operand face (side 0 / 1, role) whose surface its boundary sweeps; `role == LATERAL` is the
/// sideways bound of a box taken as a slab, `role == AXIS` the axis of a revolution: neither may bound a result face.
#[derive(Clone, Copy, Debug)]
struct Tagged {
    con: Con,
    side: usize,
    role: usize,
}

const LATERAL: usize = usize::MAX;
const AXIS: usize = usize::MAX - 1;

fn excess(c: &Con, p: Vec2) -> f64 {
    match *c {
        Con::Half { n, c } => n.dot(p) - c,
        Con::Disc { m, r } => p.dist(m) - r,
    }
}

/// Points where the boundaries of two conditions meet.
fn meet(a: &Con, b: &Con) -> Vec<Vec2> {
    let perp = |v: Vec2| Vec2::new(-v.y, v.x);
    match (*a, *b) {
        (Con::Half { n: n1, c: c1 }, Con::Half { n: n2, c: c2 }) => {
            let det = n1.x * n2.y - n1.y * n2.x;
            if det.abs() < 1e-14 {
                return vec![];
            }
            vec![Vec2::new((c1 * n2.y - c2 * n1.y) / det, (n1.x * c2 - n2.x * c1) / det)]
        }
        (Con::Half { n, c }, Con::Disc { m, r }) | (Con::Disc { m, r }, Con::Half { n, c }) => {
            let d = c - n.dot(m);
            if d.abs() > r {
                return vec![];
            }
            let h = ((r - d) * (r + d)).max(0.0).sqrt();
            let f = m + n * d;
            let t = perp(n);
            vec![f + t * h, f - t * h]
        }
        (Con::Disc { m: m1, r: r1 }, Con::Disc { m: m2, r: r2 }) => {
            let w = m2 - m1;
            let d = w.len();
            if !(d > 0.0) || d > r1 + r2 || d < (r1 - r2).abs() {
                return vec![];
            }
            let e = w * (1.0 / d);
            // (r1 - a)(r1 + a) with r1 - a in a form that keeps its digits when the overlap r1 + r2 - d is small
            let a = (d * d + (r1 - r2) * (r1 + r2)) / (2.0 * d);
            let r1_a = (r2 - d + r1) * (r2 + d - r1) / (2.0 * d);
            let h = (r1_a * (r1 + a)).max(0.0).sqrt();
            let base = m1 + e * a;
            vec![base + perp(e) * h, base - perp(e) * h]
        }
    }
}

/// One piece of a region's boundary: along `cons[con]` from `a` to `b` (counter-clockwise about the centre of a disc).
#[derive(Clone, Copy, Debug)]
struct Piece {
    con: usize,
    a: Vec2,
    b: Vec2,
}

#[derive(Debug)]
enum Region {
    Empty,
    /// The whole disc of `cons[i]` (no other boundary meets it).
    Disc(usize),
    Loop(Vec<Piece>),
}

fn angle(m: Vec2, p: Vec2) -> f64 {
    (p.y - m.y).atan2(p.x - m.x)
}

/// The boundary of the convex region where every condition holds, walked counter-clockwise. `None` when the walk does
/// not close (a tangency, coincident boundaries the walk cannot order): no answer rather than a wrong one.
fn region(cons: &[Con], eps: f64) -> Option<Region> {
    let inside_all = |p: Vec2| cons.iter().all(|c| excess(c, p) <= eps);
    // vertices: where two boundaries meet inside all the others
    let mut verts: Vec<Vec2> = vec![];
    for i in 0..cons.len() {
        for j in i + 1..cons.len() {
            for p in meet(&cons[i], &cons[j]) {
                if p.x.is_finite() && p.y.is_finite() && inside_all(p) && !verts.iter().any(|q| q.dist(p) <= 4.0 * eps) {
                    verts.push(p);
                }
            }
        }
    }
    if verts.len() < 2 {
        // a disc that no other boundary meets, or meets at one point only (touching it from inside or outside): inside
        // all the others, or the region has no area
        for (i, c) in cons.iter().enumerate() {
            if let Con::Disc { m, r } = *c {
                let held = cons.iter().enumerate().all(|(j, o)| {
                    j == i
                        || match *o {
                            Con::Half { n, c } => n.dot(m) + r <= c + eps,
                            Con::Disc { m: m2, r: r2 } => m.dist(m2) + r <= r2 + eps,
                        }
                });
                if held {
                    return Some(Region::Disc(i));
                }
            }
        }
        return Some(Region::Empty);
    }
    let on = |k: usize, p: Vec2| excess(&cons[k], p).abs() <= 4.0 * eps;
    let mut out: Vec<Piece> = vec![];
    let start = 0usize;
    let mut cur = start;
    for _ in 0..=2 * verts.len() + 2 {
        let v = verts[cur];
        let mut step: Option<(usize, usize)> = None;
        for k in 0..cons.len() {
            if !on(k, v) {
                continue;
            }
            // the next vertex along the boundary of k, walking with the region on the left
            let mut best: Option<(f64, usize)> = None;
            for (w, &q) in verts.iter().enumerate() {
                if w == cur || !on(k, q) {
                    continue;
                }
                let key = match cons[k] {
                    Con::Half { n, .. } => {
                        let s = (q - v).dot(Vec2::new(-n.y, n.x));
                        if s <= eps {
                            continue;
                        }
                        s
                    }
                    Con::Disc { m, .. } => {
                        let d = (angle(m, q) - angle(m, v)).rem_euclid(TAU);
                        if d <= 1e-15 {
                            continue;
                        }
                        d
                    }
                };
                if best.map_or(true, |(b, _)| key < b) {
                    best = Some((key, w));
                }
            }
            let Some((_, w)) = best else { continue };
            let q = verts[w];
            let mid = match cons[k] {
                Con::Half { .. } => (v + q) * 0.5,
                Con::Disc { m, r } => {
                    let (a0, d) = (angle(m, v), (angle(m, q) - angle(m, v)).rem_euclid(TAU));
                    let t = a0 + 0.5 * d;
                    m + Vec2::new(t.cos(), t.sin()) * r
                }
            };
            if inside_all(mid) {
                step = Some((k, w));
                break;
            }
        }
        let (k, w) = step?;
        out.push(Piece { con: k, a: v, b: verts[w] });
        cur = w;
        if cur == start {
            return (out.len() >= 2).then_some(Region::Loop(out));
        }
    }
    None
}

/// `θ - sin θ`, by its series where θ is small (no cancellation).
fn theta_minus_sin(t: f64) -> f64 {
    if t < 0.1 {
        let t2 = t * t;
        t * t2 / 6.0 * (1.0 - t2 / 20.0 * (1.0 - t2 / 42.0 * (1.0 - t2 / 72.0)))
    } else {
        t - t.sin()
    }
}

/// `∫∫ dA` and `∫∫ x dA` over the region a counter-clockwise loop bounds, exact for lines and arcs: a fan of triangles from
/// `at` (a point near the region), each arc adding the circular segment between its chord and itself, whose moment
/// `½ r² (θ - sin θ) m.x + c³/12 · (the x of the arc's middle direction)` has no cancelling terms. So a lens 2e-5 thick
/// on circles 8000 in radius keeps its digits (the plain Green integrals of its arcs cancel to 1e-4 of the result).
fn area_moment(cons: &[Con], pieces: &[Piece], at: Vec2) -> (f64, f64) {
    let (mut area, mut mx) = (0.0, 0.0);
    for p in pieces {
        let (a, b) = (p.a - at, p.b - at);
        let tri = 0.5 * a.cross(b);
        area += tri;
        mx += tri * (a.x + b.x) / 3.0;
        if let Con::Disc { m, r } = cons[p.con] {
            let c = p.a.dist(p.b);
            let t0 = angle(m, p.a);
            let wide = (angle(m, p.b) - t0).rem_euclid(TAU);
            // (the angle from the chord where it is small: atan2 differences lose digits there)
            let th = if wide < 1.0 { 2.0 * (0.5 * c / r).min(1.0).asin() } else { wide };
            let seg = 0.5 * r * r * theta_minus_sin(th);
            let mid = t0 + 0.5 * th;
            area += seg;
            mx += seg * (m.x - at.x) + mid.cos() * c * c * c / 12.0;
        }
    }
    (area, mx + at.x * area)
}

fn disc_area_moment(cons: &[Con], i: usize) -> (f64, f64) {
    match cons[i] {
        Con::Disc { m, r } => (PI * r * r, PI * r * r * m.x),
        Con::Half { .. } => (0.0, 0.0),
    }
}

// ------------------------------------------------------------------ revolution

/// The conditions of a solid's meridian section in the plane (u radial, h along `z` from `o`): the full section,
/// mirrored across the axis, for a solid on the axis; the disc on the +u side for a ring torus. `None` when the solid
/// is not about this axis.
fn meridian(s: &Solid3, side: usize, o: Vec3, z: Vec3, tol: f64, out: &mut Vec<Tagged>) -> Option<bool> {
    let h_of = |p: Vec3| (p - o).dot(z);
    fn push(out: &mut Vec<Tagged>, con: Con, side: usize, role: usize) {
        out.push(Tagged { con, side, role });
    }
    match s.kind {
        Kind::Sphere { c, r } => {
            if off_line(c, o, z) > tol {
                return None;
            }
            push(out, Con::Disc { m: Vec2::new(0.0, h_of(c)), r }, side, 0);
            Some(true)
        }
        Kind::Torus { c, z: zt, big, small } => {
            if !parallel(zt, z) || off_line(c, o, z) > tol {
                return None;
            }
            push(out, Con::Disc { m: Vec2::new(big, h_of(c)), r: small }, side, 0);
            Some(false)
        }
        Kind::Turned { o: ot, z: zt, r0, r1, h0, h1 } => {
            if !parallel(zt, z) || off_line(ot, o, z) > tol {
                return None;
            }
            let sg = zt.dot(z).signum();
            let base = h_of(ot);
            // heights along z, low end first, with their radii and cap roles
            let (mut lo, mut hi) = ((base + sg * h0, r0, 1usize), (base + sg * h1, r1, 2usize));
            if lo.0 > hi.0 {
                std::mem::swap(&mut lo, &mut hi);
            }
            if lo.1 > 0.0 {
                push(out, Con::Half { n: Vec2::new(0.0, -1.0), c: -lo.0 }, side, lo.2);
            }
            if hi.1 > 0.0 {
                push(out, Con::Half { n: Vec2::new(0.0, 1.0), c: hi.0 }, side, hi.2);
            }
            // the side lines u = ±(radius at h), outward normals
            for sgn in [1.0, -1.0] {
                let (a, b) = (Vec2::new(sgn * lo.1, lo.0), Vec2::new(sgn * hi.1, hi.0));
                let d = b - a;
                let mut n = Vec2::new(d.y, -d.x).normalize();
                if n.x * sgn < 0.0 {
                    n = -n;
                }
                push(out, Con::Half { n, c: n.dot(a) }, side, 0);
            }
            Some(true)
        }
        Kind::Block { f, lo, hi } => {
            let axes = [f.x, f.y, f.z];
            let k = axes.iter().position(|a| parallel(*a, z))?;
            let sg = axes[k].dot(z).signum();
            // (the block's frame sits at the origin: its plane offsets are absolute)
            let oz = o.dot(z);
            let (a, b) = (sg * lo[k] - oz, sg * hi[k] - oz);
            let ((hlo, rlo), (hhi, rhi)) = if a < b { ((a, 2 * k), (b, 2 * k + 1)) } else { ((b, 2 * k + 1), (a, 2 * k)) };
            push(out, Con::Half { n: Vec2::new(0.0, -1.0), c: -hlo }, side, rlo);
            push(out, Con::Half { n: Vec2::new(0.0, 1.0), c: hhi }, side, rhi);
            // sideways: the largest cylinder about the axis inside the box's other two pairs of faces
            let mut lat = f64::INFINITY;
            for j in 0..3 {
                if j == k {
                    continue;
                }
                let s = o.dot(axes[j]);
                lat = lat.min(s - lo[j]).min(hi[j] - s);
            }
            if !(lat > 0.0) {
                return None;
            }
            push(out, Con::Half { n: Vec2::new(1.0, 0.0), c: lat }, side, LATERAL);
            push(out, Con::Half { n: Vec2::new(-1.0, 0.0), c: lat }, side, LATERAL);
            Some(true)
        }
    }
}

/// The axis two solids of revolution share: a ball's centre lies on the other's axis, two balls take the line through
/// their centres, a box needs a face square to it (taken from the other solid).
fn common_axis(a: &Solid3, b: &Solid3, tol: f64) -> Option<(Vec3, Vec3)> {
    let axis = |s: &Solid3| match s.kind {
        Kind::Torus { c, z, .. } => Some((c, z)),
        Kind::Turned { o, z, .. } => Some((o, z)),
        _ => None,
    };
    match (axis(a), axis(b)) {
        (Some(x), _) => Some(x),
        (None, Some(y)) => Some(y),
        (None, None) => match (a.kind, b.kind) {
            (Kind::Sphere { c: ca, .. }, Kind::Sphere { c: cb, .. }) => {
                let d = cb - ca;
                let z = if d.len() > tol { d.normalize() } else { Vec3::new(0.0, 0.0, 1.0) };
                Some((ca, z))
            }
            // a ball and a box: the axis through the centre along the box's face normal that the ball sits nearest
            // the middle of is as good as any; the exactness check decides
            (Kind::Sphere { c, .. }, Kind::Block { f, .. }) | (Kind::Block { f, .. }, Kind::Sphere { c, .. }) => Some((c, f.z)),
            _ => None,
        },
    }
}

/// `a ∩ b` for two solids of revolution about one axis.
fn revolve_intersect(a: &Solid3, b: &Solid3, tol: f64) -> Option<(Body, f64, Vec<Tagged>)> {
    let (o, z) = common_axis(a, b, tol)?;
    let mut tags = vec![];
    let on_axis_a = meridian(a, 0, o, z, tol, &mut tags)?;
    let on_axis_b = meridian(b, 1, o, z, tol, &mut tags)?;
    if on_axis_a && on_axis_b {
        // both sections are mirrored about the axis: keep the +u half
        tags.push(Tagged { con: Con::Half { n: Vec2::new(-1.0, 0.0), c: 0.0 }, side: 0, role: AXIS });
    }
    let cons: Vec<Con> = tags.iter().map(|t| t.con).collect();
    let size = cons
        .iter()
        .map(|c| match *c {
            Con::Half { c, .. } => c.abs(),
            Con::Disc { m, r } => m.len() + r,
        })
        .fold(0.0f64, f64::max);
    let eps = 1e-12 * (1.0 + size);
    let reg = region(&cons, eps)?;
    let x = any_perp(z);
    let frame = Frame { o, x, y: z, z: x.cross(z) };
    match reg {
        Region::Empty => Some((Body::new(), 0.0, tags)),
        Region::Disc(i) => {
            // a whole torus section inside the other solid: the torus itself
            let Con::Disc { m, r } = cons[i] else { return None };
            let seg = ProfileSeg::circle(&format!("k{i}"), m, r);
            let prof = Profile::new(frame, vec![ProfileRegion { outer: ProfileLoop::new(vec![seg]), holes: vec![] }]);
            let body = revolve(MADE, &prof, o, z, 0.0, TAU).ok()?;
            let (_, mx) = disc_area_moment(&cons, i);
            Some((body, TAU * mx, tags))
        }
        Region::Loop(pieces) => {
            if pieces.iter().any(|p| tags[p.con].role == LATERAL) {
                return None;
            }
            let (area, mx) = area_moment(&cons, &pieces, pieces[0].a);
            if !(area > 0.0) {
                return Some((Body::new(), 0.0, tags));
            }
            let segs: Vec<ProfileSeg> = pieces
                .iter()
                .map(|p| match cons[p.con] {
                    Con::Half { .. } => ProfileSeg::line(&format!("k{}", p.con), p.a, p.b),
                    Con::Disc { m, .. } => ProfileSeg::arc(&format!("k{}", p.con), m, p.a, p.b),
                })
                .collect();
            let prof = Profile::new(frame, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]);
            let body = revolve(MADE, &prof, o, z, 0.0, TAU).ok()?;
            Some((body, TAU * mx, tags))
        }
    }
}

fn any_perp(z: Vec3) -> Vec3 {
    let e = if z.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
    (e - z * e.dot(z)).normalize()
}

// ------------------------------------------------------------------ prisms

/// A prism along `z`: its section's conditions in the plane `(o, x, y)` and its height range along `z` from `o`, with
/// the roles of its two end faces.
fn section(s: &Solid3, side: usize, o: Vec3, x: Vec3, y: Vec3, z: Vec3, out: &mut Vec<Tagged>) -> Option<((f64, usize), (f64, usize))> {
    let uv = |p: Vec3| Vec2::new((p - o).dot(x), (p - o).dot(y));
    match s.kind {
        Kind::Turned { o: ot, z: zt, r0, r1, h0, h1 } if r0 == r1 && parallel(zt, z) => {
            out.push(Tagged { con: Con::Disc { m: uv(ot), r: r0 }, side, role: 0 });
            let sg = zt.dot(z).signum();
            let base = (ot - o).dot(z);
            let (a, b) = ((base + sg * h0, 1usize), (base + sg * h1, 2usize));
            Some(if a.0 < b.0 { (a, b) } else { (b, a) })
        }
        Kind::Block { f, lo, hi } => {
            let axes = [f.x, f.y, f.z];
            let k = axes.iter().position(|a| parallel(*a, z))?;
            for j in 0..3 {
                if j == k {
                    continue;
                }
                let n = Vec2::new(axes[j].dot(x), axes[j].dot(y));
                let off = o.dot(axes[j]);
                out.push(Tagged { con: Con::Half { n, c: hi[j] - off }, side, role: 2 * j + 1 });
                out.push(Tagged { con: Con::Half { n: -n, c: off - lo[j] }, side, role: 2 * j });
            }
            let sg = axes[k].dot(z).signum();
            let oz = o.dot(z);
            let (a, b) = ((sg * lo[k] - oz, 2 * k), (sg * hi[k] - oz, 2 * k + 1));
            Some(if a.0 < b.0 { (a, b) } else { (b, a) })
        }
        _ => None,
    }
}

/// The direction two prisms share: the cylinder's axis, else a face normal of the box that the other box shares.
fn prism_dir(a: &Solid3, b: &Solid3) -> Option<(Vec3, Vec3)> {
    let cyl = |s: &Solid3| match s.kind {
        Kind::Turned { o, z, r0, r1, .. } if r0 == r1 => Some((o, z)),
        _ => None,
    };
    if let Some(x) = cyl(a).or_else(|| cyl(b)) {
        return Some(x);
    }
    match (a.kind, b.kind) {
        (Kind::Block { f: fa, lo, .. }, Kind::Block { f: fb, .. }) => {
            [fa.x, fa.y, fa.z].into_iter().find(|n| [fb.x, fb.y, fb.z].iter().any(|m| parallel(*n, *m))).map(|n| (fa.x * lo[0] + fa.y * lo[1] + fa.z * lo[2], n))
        }
        _ => None,
    }
}

/// `a ∩ b` (`cut == false`) or `a − b` (`cut`, a cylinder from a cylinder that spans its height) for two prisms along
/// one direction. The `f64` is the closed-form volume.
fn prism_op(a: &Solid3, b: &Solid3, cut: bool) -> Option<(Body, f64, Vec<Tagged>, [(usize, usize); 2])> {
    let (o, z) = prism_dir(a, b)?;
    let x = any_perp(z);
    let y = z.cross(x);
    let mut tags = vec![];
    let (alo, ahi) = section(a, 0, o, x, y, z, &mut tags)?;
    let na = tags.len();
    let (blo, bhi) = section(b, 1, o, x, y, z, &mut tags)?;
    let cons: Vec<Con> = tags.iter().map(|t| t.con).collect();
    let size = cons
        .iter()
        .map(|c| match *c {
            Con::Half { c, .. } => c.abs(),
            Con::Disc { m, r } => m.len() + r,
        })
        .fold(0.0f64, f64::max)
        .max(alo.0.abs().max(ahi.0.abs()));
    let eps = 1e-12 * (1.0 + size);
    let frame = Frame { o, x, y, z };
    let mk = |segs: Vec<ProfileSeg>, s0: f64, s1: f64| -> Option<Body> {
        let prof = Profile::new(frame, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]);
        extrude(MADE, &prof, ExtrudeOpts { s0, s1, dir: None, draft: 0.0 }).ok()
    };
    let seg = |p: &Piece| match cons[p.con] {
        Con::Half { .. } => ProfileSeg::line(&format!("k{}", p.con), p.a, p.b),
        Con::Disc { m, .. } => ProfileSeg::arc(&format!("k{}", p.con), m, p.a, p.b),
    };
    if !cut {
        let (lo, hi) = (if alo.0 >= blo.0 { (alo.0, (0, alo.1)) } else { (blo.0, (1, blo.1)) }, if ahi.0 <= bhi.0 { (ahi.0, (0, ahi.1)) } else { (bhi.0, (1, bhi.1)) });
        if !(hi.0 - lo.0 > eps) {
            return Some((Body::new(), 0.0, tags, [lo.1, hi.1]));
        }
        let reg = region(&cons, eps)?;
        let (segs, area) = match reg {
            Region::Empty => return Some((Body::new(), 0.0, tags, [lo.1, hi.1])),
            Region::Disc(i) => {
                let Con::Disc { m, r } = cons[i] else { return None };
                (vec![ProfileSeg::circle(&format!("k{i}"), m, r)], PI * r * r)
            }
            Region::Loop(pieces) => {
                let (area, _) = area_moment(&cons, &pieces, pieces[0].a);
                if !(area > 0.0) {
                    return Some((Body::new(), 0.0, tags, [lo.1, hi.1]));
                }
                (pieces.iter().map(seg).collect(), area)
            }
        };
        let body = mk(segs, lo.0, hi.0)?;
        return Some((body, area * (hi.0 - lo.0), tags, [lo.1, hi.1]));
    }
    // a − b: a disc less a disc that spans its whole height
    let (Con::Disc { m: ma, r: ra }, Con::Disc { m: mb, r: rb }) = (cons[0], cons[na]) else { return None };
    if cons.len() != 2 || blo.0 > alo.0 + eps || bhi.0 < ahi.0 - eps {
        return None;
    }
    let pts = meet(&cons[0], &cons[1]);
    if pts.len() != 2 || pts[0].dist(pts[1]) <= 4.0 * eps {
        // no crossing: apart (nothing removed), or one inside the other (not a single loop): not reduced here
        return (ma.dist(mb) >= ra + rb - eps).then(|| (Body::new(), 0.0, tags.clone(), [(0, alo.1), (0, ahi.1)]));
    }
    // the arc of a outside b (counter-clockwise about a's centre), then the arc of b inside a, run backwards
    let arc_mid = |m: Vec2, r: f64, p: Vec2, q: Vec2| {
        let (t0, d) = (angle(m, p), (angle(m, q) - angle(m, p)).rem_euclid(TAU));
        m + Vec2::new((t0 + 0.5 * d).cos(), (t0 + 0.5 * d).sin()) * r
    };
    let (s, e) = if arc_mid(ma, ra, pts[0], pts[1]).dist(mb) > rb { (pts[0], pts[1]) } else { (pts[1], pts[0]) };
    // b's arc from s to e counter-clockwise must be the one inside a
    if arc_mid(mb, rb, s, e).dist(ma) >= ra {
        return None;
    }
    let pa = Piece { con: 0, a: s, b: e };
    let pb_ccw = Piece { con: 1, a: s, b: e };
    let segs = vec![ProfileSeg::arc("k0", ma, s, e), ProfileSeg::arc("k1", mb, s, e).reversed()];
    let (a1, _) = area_moment(&cons, &[pa], s);
    let (a2, _) = area_moment(&cons, &[pb_ccw], s);
    // (the closed loop: a's arc s→e, then b's arc e→s clockwise, i.e. minus b's counter-clockwise arc s→e)
    let area = a1 - a2;
    if !(area > 0.0) {
        return None;
    }
    let body = mk(segs, alo.0, ahi.0)?;
    Some((body, area * (ahi.0 - alo.0), tags, [(0, alo.1), (0, ahi.1)]))
}

// ------------------------------------------------------------------ naming and checks

/// The faces of `r` take the names of the operand faces they lie on: a side face made from condition `k` the face of
/// the role that condition stands for; a prism's end cap (`C0` / `C1`) the end face `caps` names.
fn rename(r: &mut Body, tags: &[Tagged], ops: [&Solid3; 2], bodies: [&Body; 2], caps: Option<[(usize, usize); 2]>) -> Option<()> {
    use ck_topo::body::Role;
    for f in r.face_ids().collect::<Vec<_>>() {
        let (side, role) = match &r.face(f).name.role {
            Role::Side(tag) => {
                let k: usize = tag.strip_prefix('k')?.parse().ok()?;
                let t = tags.get(k)?;
                (t.side, t.role)
            }
            Role::Cap(c) => caps?[usize::try_from(*c).ok()?.min(1)],
            _ => return None,
        };
        if role == LATERAL || role == AXIS {
            return None;
        }
        let src = *ops[side].roles.get(role)?.first()?;
        let face = bodies[side].face(src);
        let (name, absorbed) = (face.name.clone(), face.absorbed.clone());
        let g = &mut r.faces[f.idx()];
        g.name = name;
        g.absorbed = absorbed;
    }
    Some(())
}

/// The result passes when its volume over its faces is the closed form `v` (to 1e-6 of it), it is one solid that
/// validates clean, and it holds no more than `at_most`.
fn check(r: &Body, v: f64, at_most: f64, tol: f64) -> Result<(), String> {
    if r.num_lumps() != 1 {
        return Err(format!("the exact construction gave {} solids", r.num_lumps()));
    }
    let got = ck_topo::mass::mass_props(r).volume;
    if !(got > 0.0 && (got - v).abs() <= 1e-6 * v) {
        return Err(format!("the exact construction's volume {got:.6e} is not the closed form {v:.6e}"));
    }
    if got > at_most * (1.0 + 1e-9) {
        return Err(format!("the exact construction's volume {got:.6e} exceeds an operand's {at_most:.6e}"));
    }
    let issues = ck_check::validate(r, tol);
    if !issues.is_empty() {
        return Err(format!("the exact construction is not a valid solid ({} issues, first {:?})", issues.len(), issues[0]));
    }
    // the validate request's witness too: the display mesh closes and covers each face's area (a band 3e-3 wide on a ball
    // of radius 0.22 meshed to 111% of its face: refused rather than returned as a body that fails validate)
    let mesh = ck_tess::mesh::tessellate(r).mesh;
    let mi = ck_check::tessellation::check_mesh_why(r, &mesh.positions, &mesh.tri_face, &mesh.failed, &mesh.failed_why);
    if let Some(i) = mi.first() {
        return Err(format!("the exact construction does not mesh cleanly ({}: {})", i.code, i.detail));
    }
    Ok(())
}

/// `a ∩ b` when the pair reduces to the plane (see the module comment). `tol` is the welding tolerance (the axis test
/// and the validation).
pub fn intersect(a: &Body, b: &Body, tol: f64) -> Reduced {
    let (Some(sa), Some(sb)) = (recognise(a), recognise(b)) else { return Reduced::NotReducible };
    let rev = revolve_intersect(&sa, &sb, tol.max(1e-9)).map(|(r, v, t)| (r, v, t, None));
    let made = match rev {
        Some(x) => Some(x),
        None => prism_op(&sa, &sb, false).map(|(r, v, t, c)| (r, v, t, Some(c))),
    };
    let Some((mut r, v, tags, caps)) = made else { return Reduced::NotReducible };
    if r.num_faces() == 0 {
        return Reduced::Empty;
    }
    finish(&mut r, v, &tags, [&sa, &sb], [a, b], caps, sa.volume.min(sb.volume), tol)
}

/// `a − b` when the pair reduces to the plane: a cylinder less a parallel cylinder that spans its height.
pub fn cut(a: &Body, b: &Body, tol: f64) -> Reduced {
    let (Some(sa), Some(sb)) = (recognise(a), recognise(b)) else { return Reduced::NotReducible };
    let Some((mut r, v, tags, caps)) = prism_op(&sa, &sb, true) else { return Reduced::NotReducible };
    if r.num_faces() == 0 {
        return Reduced::Empty;
    }
    finish(&mut r, v, &tags, [&sa, &sb], [a, b], Some(caps), sa.volume, tol)
}

/// The two pieces of a prism (a cylinder, or a box) that the plane through `p` with unit normal `n` crosses square to
/// its axis: `(below, above)` (above on the side `n` points to), each its section extruded over its part of the height,
/// whatever thin a piece is (a slab 2e-5 thick under a face, which the boolean merges away). The faces in the plane take
/// `cut`'s name, the others the names of the faces they lie on. Each piece checked as [`intersect`]'s results are, and
/// the two volumes must add up to the body's. `None`: not such a prism, the plane does not cross it, or a check failed.
pub fn split_prism(b: &Body, p: Vec3, n: Vec3, tol: f64, cut: &ck_topo::body::FaceName) -> Option<(Body, Body)> {
    let s = recognise(b)?;
    let z = n.normalize();
    let x = any_perp(z);
    let y = z.cross(x);
    let mut tags = vec![];
    let (lo, hi) = section(&s, 0, p, x, y, z, &mut tags)?;
    let cons: Vec<Con> = tags.iter().map(|t| t.con).collect();
    let size = cons
        .iter()
        .map(|c| match *c {
            Con::Half { c, .. } => c.abs(),
            Con::Disc { m, r } => m.len() + r,
        })
        .fold(lo.0.abs().max(hi.0.abs()), f64::max);
    let eps = 1e-12 * (1.0 + size);
    if !(lo.0 < -eps && hi.0 > eps) {
        return None;
    }
    let (segs, area) = match region(&cons, eps)? {
        Region::Disc(i) => {
            let Con::Disc { m, r } = cons[i] else { return None };
            (vec![ProfileSeg::circle(&format!("k{i}"), m, r)], PI * r * r)
        }
        Region::Loop(pieces) => {
            let (area, _) = area_moment(&cons, &pieces, pieces[0].a);
            let segs = pieces
                .iter()
                .map(|q| match cons[q.con] {
                    Con::Half { .. } => ProfileSeg::line(&format!("k{}", q.con), q.a, q.b),
                    Con::Disc { m, .. } => ProfileSeg::arc(&format!("k{}", q.con), m, q.a, q.b),
                })
                .collect();
            (segs, area)
        }
        Region::Empty => return None,
    };
    if !(area > 0.0) {
        return None;
    }
    let frame = Frame { o: p, x, y, z };
    let prof = Profile::new(frame, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]);
    let piece = |s0: f64, s1: f64, ends: [Option<usize>; 2]| -> Option<Body> {
        let mut r = extrude(MADE, &prof, ExtrudeOpts { s0, s1, dir: None, draft: 0.0 }).ok()?;
        for f in r.face_ids().collect::<Vec<_>>() {
            let role = match &r.face(f).name.role {
                ck_topo::body::Role::Side(tag) => tags.get(tag.strip_prefix('k')?.parse::<usize>().ok()?)?.role,
                ck_topo::body::Role::Cap(c) => match ends[usize::try_from(*c).ok()?.min(1)] {
                    Some(role) => role,
                    None => {
                        // the face in the plane
                        r.faces[f.idx()].name = cut.clone();
                        r.faces[f.idx()].absorbed.clear();
                        continue;
                    }
                },
                _ => return None,
            };
            if role == LATERAL || role == AXIS {
                return None;
            }
            let face = b.face(*s.roles.get(role)?.first()?);
            r.faces[f.idx()].name = face.name.clone();
            r.faces[f.idx()].absorbed = face.absorbed.clone();
        }
        check(&r, area * (s1 - s0), s.volume, tol).ok()?;
        Some(r)
    };
    let below = piece(lo.0, 0.0, [Some(lo.1), None])?;
    let above = piece(0.0, hi.0, [None, Some(hi.1)])?;
    let (vb, va) = (ck_topo::mass::mass_props(&below).volume, ck_topo::mass::mass_props(&above).volume);
    near_rel(vb + va, s.volume, 1e-9).then_some((below, above))
}

#[allow(clippy::too_many_arguments)]
fn finish(r: &mut Body, v: f64, tags: &[Tagged], ops: [&Solid3; 2], bodies: [&Body; 2], caps: Option<[(usize, usize); 2]>, at_most: f64, tol: f64) -> Reduced {
    if rename(r, tags, ops, bodies, caps).is_none() {
        return Reduced::Unbuildable("the faces of the exact construction could not be named after the operands".into());
    }
    match check(r, v, at_most, tol) {
        Ok(()) => Reduced::Built(std::mem::take(r)),
        Err(why) => Reduced::Unbuildable(why),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lens_cons(d: f64, r1: f64, r2: f64) -> Vec<Con> {
        vec![Con::Disc { m: Vec2::new(0.0, 0.0), r: r1 }, Con::Disc { m: Vec2::new(0.0, d), r: r2 }, Con::Half { n: Vec2::new(-1.0, 0.0), c: 0.0 }]
    }

    /// Half a lens of two balls (r 10 and 6, centres 16 - g apart): two arcs and the axis; Pappus gives the cap volumes.
    #[test]
    fn half_lens_of_two_balls_has_the_cap_volumes() {
        for g in [1.0, 1e-2, 1e-4, 2e-5] {
            let (r1, r2) = (10.0, 6.0);
            let d = r1 + r2 - g;
            let cons = lens_cons(d, r1, r2);
            let Some(Region::Loop(p)) = region(&cons, 1e-12 * 20.0) else { panic!("g {g}: no loop") };
            assert_eq!(p.len(), 3, "g {g}: {p:?}");
            let (_, mx) = area_moment(&cons, &p, p[0].a);
            let a = (d * d + r1 * r1 - r2 * r2) / (2.0 * d);
            let (h1, h2) = (r1 - a, r2 - (d - a));
            let cap = |r: f64, h: f64| PI * h * h * (3.0 * r - h) / 3.0;
            let want = cap(r1, h1) + cap(r2, h2);
            assert!((TAU * mx - want).abs() <= 1e-6 * want, "g {g}: {} vs {want}", TAU * mx);
        }
    }

    /// A disc inside the other's: the whole disc; discs apart: empty.
    #[test]
    fn nested_and_apart_discs() {
        let cons = vec![Con::Disc { m: Vec2::new(0.0, 0.0), r: 1.0 }, Con::Disc { m: Vec2::new(0.1, 0.0), r: 3.0 }];
        assert!(matches!(region(&cons, 1e-12), Some(Region::Disc(0))));
        let cons = vec![Con::Disc { m: Vec2::new(0.0, 0.0), r: 1.0 }, Con::Disc { m: Vec2::new(3.0, 0.0), r: 1.0 }];
        assert!(matches!(region(&cons, 1e-12), Some(Region::Empty)));
    }

    /// A disc touching another boundary at one point from inside is the whole disc (a pin against a cylinder's wall, a
    /// torus section on a box floor); touching from outside it is empty.
    #[test]
    fn a_disc_touching_from_inside_is_whole() {
        let cons = vec![Con::Disc { m: Vec2::new(5.0, 0.0), r: 5.0 }, Con::Disc { m: Vec2::new(0.0, 0.0), r: 10.0 }];
        assert!(matches!(region(&cons, 1e-12), Some(Region::Disc(0))));
        let cons = vec![Con::Disc { m: Vec2::new(30.0, 0.0), r: 8.0 }, Con::Half { n: Vec2::new(0.0, -1.0), c: 8.0 }, Con::Half { n: Vec2::new(0.0, 1.0), c: 10.0 }];
        assert!(matches!(region(&cons, 1e-12), Some(Region::Disc(0))));
        let cons = vec![Con::Disc { m: Vec2::new(0.0, 0.0), r: 1.0 }, Con::Disc { m: Vec2::new(2.0, 0.0), r: 1.0 }];
        assert!(matches!(region(&cons, 1e-12), Some(Region::Empty)));
    }

    /// A triangle (a cone's half section) cut by a slab: the tip above the plane, area h * (r h / H) / 2.
    #[test]
    fn cone_tip_above_a_plane() {
        let (r0, hh) = (15.0, 20.0);
        for g in [0.1, 1e-4, 2e-5] {
            let side = {
                let (a, b) = (Vec2::new(r0, 0.0), Vec2::new(0.0, hh));
                let d = b - a;
                let n = Vec2::new(d.y, -d.x).normalize();
                Con::Half { n, c: n.dot(a) }
            };
            let cons = vec![Con::Half { n: Vec2::new(0.0, -1.0), c: 0.0 }, side, Con::Half { n: Vec2::new(-1.0, 0.0), c: 0.0 }, Con::Half { n: Vec2::new(0.0, -1.0), c: -(hh - g) }];
            let Some(Region::Loop(p)) = region(&cons, 1e-12 * 30.0) else { panic!("g {g}") };
            let (area, mx) = area_moment(&cons, &p, p[0].a);
            let rt = r0 * g / hh;
            assert!((area - 0.5 * rt * g).abs() <= 1e-9 * area, "g {g}: area {area}");
            let vol = PI * rt * rt * g / 3.0;
            assert!((TAU * mx - vol).abs() <= 1e-6 * vol, "g {g}: {} vs {vol}", TAU * mx);
        }
    }
}
