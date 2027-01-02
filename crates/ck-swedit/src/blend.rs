//! Fillets and chamfers read back from their strip faces.
//!
//! Every strip face (a cylinder or torus for a fillet, a plane or cone for a chamfer) lies between two support
//! faces: for a fillet the two neighbours it is tangent to, for a chamfer the two neighbours it shares its longest
//! edges with. The sharp edge the supports would meet at is reconstructed geometrically (the pick point `at` of our
//! edge selection), the supports are named by the faces' names in the rebuilt document; `ck-ops` resolves the pick
//! by the supports' features and the point even when the names shifted.

use crate::{dim_note, Cx};
use ck_geom::Vec3;
use ck_json::{Json, Obj};
use ck_recog::emit::{arr, n, s, vec3};
use ck_recog::model::{Kind, Model};
use ck_sldprt::meta::SwFeature;
use ck_topo::body::{EdgeId, FaceId};
use std::collections::HashSet;

/// The two faces lie on one surface (kind and parameters).
/// Support `g` of the file's body is the rebuilt face `h`: the same analytic surface, or for free-form faces (a drafted
/// extruded ellipse: the file and the kernel each approximate it, about 3e-3 mm apart) the points of `g` within 1e-4 of
/// the part's size from `h`'s surface.
fn same_support(m: &Model, g: FaceId, pm: &Model, h: FaceId) -> bool {
    match (m.kind(g), pm.kind(h)) {
        (Kind::Other(_), Kind::Other(_)) => {
            let pts = crate::face_points(m, g);
            let size = 1.0 + pts.iter().map(|p| p.len()).fold(0.0, f64::max);
            let sf = &pm.b.face(h).surface;
            !pts.is_empty() && pts.iter().all(|&p| sf.distance(p) < 1e-4 * size)
        }
        (a, b) => same_surface(a, b),
    }
}

pub(crate) fn same_surface(x: &Kind, y: &Kind) -> bool {
    let c = |a: f64, b: f64| (a - b).abs() < 1e-6 * (1.0 + a.abs());
    match (x, y) {
        (Kind::Plane { n: n1, d: d1 }, Kind::Plane { n: n2, d: d2 }) => (*n1 - *n2).len() < 1e-7 && c(*d1, *d2),
        (Kind::Cyl { o: o1, a: a1, r: r1, .. }, Kind::Cyl { o: o2, a: a2, r: r2, .. }) => a1.cross(*a2).len() < 1e-7 && (*o2 - *o1).cross(*a1).len() < 1e-5 * (1.0 + r1) && c(*r1, *r2),
        (Kind::Cone { o: o1, a: a1, half: h1, .. }, Kind::Cone { o: o2, a: a2, half: h2, .. }) => a1.cross(*a2).len() < 1e-7 && (*o2 - *o1).cross(*a1).len() < 1e-5 && c(h1.abs(), h2.abs()),
        (Kind::Sphere { c: c1, r: r1, .. }, Kind::Sphere { c: c2, r: r2, .. }) => (*c1 - *c2).len() < 1e-5 && c(*r1, *r2),
        (Kind::Torus { c: c1, a: a1, major: m1, minor: n1, .. }, Kind::Torus { c: c2, a: a2, major: m2, minor: n2, .. }) => {
            (*c1 - *c2).len() < 1e-5 && a1.cross(*a2).len() < 1e-7 && c(*m1, *m2) && c(*n1, *n2)
        }
        _ => false,
    }
}

/// Outward normal of face `f` at the point of it nearest `p`.
fn normal_near(m: &Model, f: FaceId, p: Vec3) -> Vec3 {
    let (u, v) = m.b.face(f).surface.closest_param(p);
    m.b.outward_normal(f, u, v)
}

fn point_near(m: &Model, f: FaceId, p: Vec3) -> Vec3 {
    let (u, v) = m.b.face(f).surface.closest_param(p);
    m.b.face(f).surface.eval(u, v)
}

/// The two support faces of a strip: neighbours outside `own` ranked by `score` (sum over shared edges). A neighbour
/// a later feature made (no name in the rebuilt document yet: a later blend that trimmed the strip, a cut through
/// it) is no support, unless that leaves fewer than two.
fn supports(cx: &Cx, f: FaceId, own: &HashSet<FaceId>, score: impl Fn(EdgeId, FaceId) -> f64) -> Vec<(FaceId, EdgeId, f64)> {
    let all = supports_of(cx.m, f, own, &score, &|_| true);
    let known = supports_of(cx.m, f, own, &score, &|g| cx.lookup(g).is_some());
    if known.len() >= 2 || known.len() >= all.len() {
        known
    } else {
        all
    }
}

fn supports_of(m: &Model, f: FaceId, own: &HashSet<FaceId>, score: &dyn Fn(EdgeId, FaceId) -> f64, keep: &dyn Fn(FaceId) -> bool) -> Vec<(FaceId, EdgeId, f64)> {
    let mut acc: Vec<(FaceId, EdgeId, f64)> = vec![];
    for e in m.edges(f) {
        let Some(g) = m.across(e, f) else { continue };
        if own.contains(&g) || !keep(g) {
            continue;
        }
        let sc = score(e, g);
        if sc <= 0.0 {
            continue;
        }
        match acc.iter_mut().find(|a| a.0 == g) {
            Some(a) => {
                a.2 += sc;
                if m.b.edge_length(e) > m.b.edge_length(a.1) {
                    a.1 = e;
                }
            }
            None => acc.push((g, e, sc)),
        }
    }
    acc.sort_by(|x, y| y.2.total_cmp(&x.2));
    acc
}

/// Point of the sharp edge between planes `a` and `b` nearest `g`.
fn plane_plane_corner(m: &Model, a: FaceId, b: FaceId, g: Vec3) -> Option<Vec3> {
    let (Kind::Plane { n: na, d: da }, Kind::Plane { n: nb, d: db }) = (m.kind(a).clone(), m.kind(b).clone()) else { return None };
    // g + s na + t nb on both planes
    let (aa, ab, bb) = (na.dot(na), na.dot(nb), nb.dot(nb));
    let det = aa * bb - ab * ab;
    if det.abs() < 1e-9 {
        return None;
    }
    let (ra, rb) = (da - na.dot(g), db - nb.dot(g));
    let s_ = (ra * bb - rb * ab) / det;
    let t = (aa * rb - ab * ra) / det;
    Some(g + na * s_ + nb * t)
}

/// Point of the sharp edge between a plane and a cylinder (a circle) nearest `g`.
fn plane_cyl_corner(m: &Model, a: FaceId, b: FaceId, g: Vec3) -> Option<Vec3> {
    let (plane, cyl) = match (m.kind(a), m.kind(b)) {
        (Kind::Plane { .. }, Kind::Cyl { .. }) => (a, b),
        (Kind::Cyl { .. }, Kind::Plane { .. }) => (b, a),
        _ => return None,
    };
    let (Kind::Plane { n: np, d: dp }, Kind::Cyl { o, a: ax, r, .. }) = (m.kind(plane).clone(), m.kind(cyl).clone()) else { return None };
    let p = g - np * (np.dot(g) - dp);
    let foot = o + ax * (p - o).dot(ax);
    let v = p - foot;
    if v.len() < 1e-9 {
        return None;
    }
    Some(foot + v.normalize() * r)
}

thread_local! {
    static ALL_EDGES: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

thread_local! {
    static FROM_STATE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// The feature is read from the file's own solid after it (`staged.rs`), so that solid's volume is the step's target
/// ([`under_boss`] is tried only then). Returns the previous setting.
pub fn from_state(on: bool) -> bool {
    FROM_STATE.with(|x| x.replace(on))
}

/// Whether a blend takes every edge of the rebuilt body that lies under one of its strips, not only the one at the strip's
/// pick point (returns the previous setting; on for the reading from the file's states, `staged.rs`).
pub fn all_edges(on: bool) -> bool {
    ALL_EDGES.with(|x| x.replace(on))
}

struct Pick {
    a: FaceId,
    b: FaceId,
    at: Vec3,
    /// Radius, or the chamfer distance on `a`; for a variable fillet the radius at the end of the edge nearer `at`.
    param: f64,
    /// Chamfer distance on `b` (equal to `param` for a fillet); for a variable fillet the radius at the far end.
    param2: f64,
    /// A variable fillet: its radius law (`"smooth"` or `"linear"`).
    law: Option<&'static str>,
}

/// The pick of a strip of a variable-radius fillet (`VarFillet`) between two planes: the radius along the strip is
/// solved from its rail on the first support (a section circle in the plane normal to the edge, tangent to both
/// planes, touches the first at the rail point: `r = |s_b(p)| / (1 - n_a . n_b)`), placed along the sharp edge, and
/// fitted by both laws the kernel builds (`linear`, `smooth`: `r0 + (r1 - r0)(3s^2 - 2s^3)`, constant past the edge's
/// ends); the law that fits is taken. The edge's ends are where the sharp edge meets the strip's end faces. The pick
/// point lies a quarter of the edge from its first end, which takes the first radius (`radii: [near, far]`). `dims`:
/// the radii the file lists (mm); a fitted radius within 1e-6 of one is that value (the listed value can be rounded: 0.5079 in for a stored 0.507855 in).
fn var_pick(cx: &Cx, f: FaceId, own: &HashSet<FaceId>, dims: &[f64]) -> Result<Pick, String> {
    let m = cx.m;
    let tangent = |e: EdgeId, g: FaceId| {
        let p = m.mid(e);
        let (nf, ng) = (normal_near(m, f, p), normal_near(m, g, p));
        nf.cross(ng).len() < 3e-3
    };
    let sup = supports(cx, f, own, |e, g| if tangent(e, g) { m.b.edge_length(e) } else { 0.0 });
    if sup.len() < 2 {
        return Err(format!("variable fillet strip with {} tangent support(s)", sup.len()));
    }
    let (a, ea, b) = (sup[0].0, sup[0].1, sup[1].0);
    let (Kind::Plane { n: na, d: _ }, Kind::Plane { n: nb, d: db }) = (m.kind(a).clone(), m.kind(b).clone()) else {
        return Err(format!("variable fillet between a {} and a {}: only straight edges between two planes are read", m.kind(a).name(), m.kind(b).name()));
    };
    let k = 1.0 - na.dot(nb);
    if na.cross(nb).len() < 1e-6 || k < 1e-6 {
        return Err("variable fillet between parallel planes".into());
    }
    let dir = na.cross(nb).normalize();
    let o = plane_plane_corner(m, a, b, m.mid(ea)).ok_or("variable fillet: the supports do not meet")?;
    let radius = |p: Vec3| (nb.dot(p) - db).abs() / k;
    // the rail: points of the strip's edge on the first support
    let ed = m.b.edge(ea);
    let rail: Vec<Vec3> = (0..=64).map(|i| ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * i as f64 / 64.0)).collect();
    // the ends of the sharp edge: the line meets the strip's end faces (planes other than the supports) near the rail's
    // ends; else the rail's ends projected on the line
    let along = |p: Vec3| (p - o).dot(dir);
    let end_at = |q: Vec3| -> f64 {
        let mut best: Option<(f64, f64)> = None;
        for e in m.edges(f) {
            let Some(h) = m.across(e, f) else { continue };
            if h == a || h == b || own.contains(&h) {
                continue;
            }
            let Kind::Plane { n: nh, d: dh } = m.kind(h).clone() else { continue };
            let off = (nh.dot(q) - dh).abs();
            if off > 1e-6 * (1.0 + q.len()) || nh.dot(dir).abs() < 1e-6 {
                continue;
            }
            let t = (dh - nh.dot(o)) / nh.dot(dir);
            if best.is_none_or(|x| off < x.0) {
                best = Some((off, t));
            }
        }
        best.map_or(along(q), |x| x.1)
    };
    let (mut t0, mut t1) = (end_at(rail[0]), end_at(rail[64]));
    if t1 < t0 {
        std::mem::swap(&mut t0, &mut t1);
    }
    let len = t1 - t0;
    if len < 1e-9 {
        return Err("variable fillet on an edge of no length".into());
    }
    let samples: Vec<(f64, f64)> = rail.iter().map(|&p| (((along(p) - t0) / len).clamp(0.0, 1.0), radius(p))).collect();
    // least squares of r = r0 (1 - h(s)) + r1 h(s) for each law, and the largest residual
    let fit = |h: &dyn Fn(f64) -> f64| -> (f64, f64, f64) {
        let (mut s00, mut s01, mut s11, mut b0, mut b1) = (0.0, 0.0, 0.0, 0.0, 0.0);
        for &(s, r) in &samples {
            let (u, w) = (1.0 - h(s), h(s));
            s00 += u * u;
            s01 += u * w;
            s11 += w * w;
            b0 += u * r;
            b1 += w * r;
        }
        let det = s00 * s11 - s01 * s01;
        if det.abs() < 1e-12 {
            return (b0 / s00.max(1e-12), b0 / s00.max(1e-12), f64::INFINITY);
        }
        let (r0, r1) = ((b0 * s11 - b1 * s01) / det, (s00 * b1 - s01 * b0) / det);
        let res = samples.iter().map(|&(s, r)| (r0 + (r1 - r0) * h(s) - r).abs()).fold(0.0, f64::max);
        (r0, r1, res)
    };
    let lin = fit(&|s| s);
    let smo = fit(&|s| s * s * (3.0 - 2.0 * s));
    let (law, (r0, r1, res)) = if smo.2 <= lin.2 { ("smooth", smo) } else { ("linear", lin) };
    if std::env::var("SW_VARFILLET_DEBUG").is_ok() {
        eprintln!("varfillet strip {}: edge {len:.5} (rail {:.5} .. {:.5} on it), smooth {:.6} -> {:.6} off {:.2e}, linear {:.6} -> {:.6} off {:.2e}", m.b.face_id_str(f), along(rail[0]) - t0, along(rail[64]) - t0, smo.0, smo.1, smo.2, lin.0, lin.1, lin.2);
    }
    let scale = 1.0 + r0.abs().max(r1.abs());
    if !(res <= 1e-3 * (r1 - r0).abs() + 1e-5 * scale) {
        return Err(format!(
            "the radius along the variable fillet strip follows neither law the kernel builds (off by {:.2e} mm smooth, {:.2e} mm linear; radii at inner points are not read)",
            smo.2, lin.2
        ));
    }
    let snap = |r: f64| dims.iter().copied().find(|d| (d - r).abs() <= 1e-6 * scale).unwrap_or(r);
    let (r0, r1) = (snap(r0), snap(r1));
    if !(r0 > 0.0 && r1 > 0.0) {
        return Err(format!("variable fillet radii {r0:.4} / {r1:.4}"));
    }
    let at = o + dir * (t0 + 0.25 * len);
    Ok(Pick { a, b, at, param: r0, param2: r1, law: Some(law) })
}

/// The pick of a spline strip tangent to two plane / cylinder supports that are not strips of this feature (a fillet
/// along the groin of two cylinders): the radius is that of the round strips and corner spheres next to it; `None`
/// when the patch is a corner of the strips beside it. `any`: whatever its two supports are and the strips next to it (a
/// round along the edges of a drafted part: free-form strips between cones and planes, end to end), at the listed radius.
fn spline_pick(cx: &Cx, f: FaceId, own: &HashSet<FaceId>, listed: Option<f64>, any: bool) -> Result<Option<Pick>, String> {
    let m = cx.m;
    let tangent = |e: EdgeId, g: FaceId| {
        let p = m.mid(e);
        let (nf, ng) = (normal_near(m, f, p), normal_near(m, g, p));
        // (the spline of an imported file may carry the opposite orientation: the direction is not compared)
        nf.cross(ng).len() < 3e-3
    };
    let mut sup = supports(cx, f, own, |e, g| if tangent(e, g) { m.b.edge_length(e) } else { 0.0 });
    if any {
        // (a rail over several faces of one surface is one support: the longest of them, and the longest on another)
        let other = sup.iter().position(|x| x.0 != sup[0].0 && !same_support(m, x.0, m, sup[0].0));
        sup = match other {
            Some(k) => vec![sup[0], sup[k]],
            None => return Ok(None),
        };
    }
    let round = |g: FaceId| matches!(m.kind(g), Kind::Plane { .. } | Kind::Cyl { .. });
    // a strip that touches nothing but its two supports (a round right round the foot of a drafted boss: a cone or a
    // drafted elliptical wall on a drafted wall) is an edge of its own whatever the supports are, at the listed radius
    let alone = sup.len() == 2 && m.edges(f).into_iter().filter_map(|e| m.across(e, f)).all(|g| sup.iter().any(|x| x.0 == g));
    if sup.len() != 2 || !(sup.iter().all(|x| round(x.0)) || ((alone || any) && listed.is_some())) {
        return Ok(None);
    }
    let r = m.edges(f).into_iter().filter_map(|e| m.across(e, f)).filter(|g| own.contains(g)).find_map(|g| match m.kind(g) {
        Kind::Cyl { r, .. } | Kind::Sphere { r, .. } => Some(*r),
        Kind::Torus { minor, .. } => Some(*minor),
        _ => None,
    });
    let Some(r) = (if any { listed } else { r.or(listed.filter(|_| alone)) }) else { return Ok(None) };
    let (a, b) = (sup[0].0, sup[1].0);
    // the ball centre off a rail point, then the nearest point of both supports (alternating projections)
    let pa = m.mid(sup[0].1);
    let c = pa + normal_near(m, a, pa) * r;
    let mut q = c;
    for _ in 0..40 {
        q = point_near(m, a, q);
        q = point_near(m, b, q);
    }
    let tol = 1e-6 * (1.0 + q.len());
    if point_near(m, a, q).dist(q) > tol || point_near(m, b, q).dist(q) > tol {
        return Ok(None);
    }
    Ok(Some(Pick { a, b, at: q, param: r, param2: r, law: None }))
}

/// The torus a stored surface of revolution is, when its profile is an arc of a circle in a plane through the axis:
/// `(centre, axis, major, minor)`. A file keeps a torus whose tube is wider than its ring this way (the round of an
/// edge where it turns a corner of a radius less than twice the round's).
fn spun_torus(sf: &ck_geom::surface::Surface) -> Option<(Vec3, Vec3, f64, f64)> {
    let ck_geom::surface::Surface::Revolution { profile, axis_o, axis } = sf else { return None };
    let a = axis.normalize();
    let off = |p: Vec3| {
        let v = p - *axis_o;
        v - a * v.dot(a)
    };
    let (t0, t1) = profile.range();
    let pts: Vec<Vec3> = (0..=16).map(|i| profile.eval(t0 + (t1 - t0) * i as f64 / 16.0)).collect();
    // the profile's half plane: through the axis and the sample farthest from it
    let far = pts.iter().map(|&p| off(p)).max_by(|x, y| x.len().total_cmp(&y.len()))?;
    let size = pts.iter().map(|p| (*p - *axis_o).len()).fold(0.0, f64::max);
    let tol = 1e-7 * (1.0 + size);
    if far.len() < tol {
        return None;
    }
    let dp = far.normalize();
    let side = a.cross(dp);
    if pts.iter().any(|&p| off(p).dot(side).abs() > tol) {
        return None;
    }
    // (s along the axis, rho across it, signed)
    let q: Vec<(f64, f64)> = pts.iter().map(|&p| ((p - *axis_o).dot(a), off(p).dot(dp))).collect();
    // (three samples that stay apart on a whole circle too)
    let ((ax, ay), (bx, by), (cx, cy)) = (q[0], q[5], q[11]);
    let dd = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
    if dd.abs() < 1e-12 {
        return None;
    }
    let sq = |x: f64, y: f64| x * x + y * y;
    let (us, ur) = ((sq(ax, ay) * (by - cy) + sq(bx, by) * (cy - ay) + sq(cx, cy) * (ay - by)) / dd, (sq(ax, ay) * (cx - bx) + sq(bx, by) * (ax - cx) + sq(cx, cy) * (bx - ax)) / dd);
    let r = (ax - us).hypot(ay - ur);
    if !(r > tol && ur > tol) || q.iter().any(|&(x, y)| ((x - us).hypot(y - ur) - r).abs() > tol) {
        return None;
    }
    Some((*axis_o + a * us, a, ur, r))
}

/// The pick of a ball face (centre `c`, radius `r`) where a round follows the rim of a cylinder as wide as itself: the top
/// edges of a block whose upright edges have the same round already. The strip along that arc is a torus with no ring left, a
/// piece of a ball; it borders the cylinder, and touches the plane the round's other strips run along at one point.
/// `None` for the ball in the corner of three rounds of this feature.
fn ball_pick(m: &Model, f: FaceId, own: &HashSet<FaceId>, c: Vec3, r: f64) -> Option<Pick> {
    let tol = 1e-6 * (1.0 + c.len());
    let beside = |f: FaceId| m.edges(f).into_iter().filter_map(move |e| Some((e, m.across(e, f)?)));
    let (e, cyl, axis) = beside(f).filter(|x| !own.contains(&x.1)).find_map(|(e, g)| match m.kind(g) {
        Kind::Cyl { o, a, r: rc, .. } if (rc - r).abs() < tol && (c - *o).cross(*a).len() < tol => Some((e, g, *a)),
        _ => None,
    })?;
    let strips = beside(f).filter(|x| own.contains(&x.1)).map(|x| x.1);
    let (top, n) = strips.flat_map(beside).filter(|x| !own.contains(&x.1)).find_map(|(_, g)| match m.kind(g) {
        Kind::Plane { n, d } if n.dot(axis).abs() > 1.0 - 1e-9 && (d - c.dot(*n) - r).abs() < tol => Some((g, *n)),
        _ => None,
    })?;
    Some(Pick { a: top, b: cyl, at: m.mid(e) + n * r, param: r, param2: r, law: None })
}

/// `f` is the strip of a round of radius `r` on its own (two tangent supports that are not part of it): the image of a
/// seed fillet's face in a pattern or mirror copy.
pub(crate) fn lone_round(cx: &Cx, f: FaceId, r: f64) -> bool {
    let own: HashSet<FaceId> = [f].into_iter().collect();
    matches!(fillet_pick(cx, f, &own, None), Ok(Some(p)) if (p.param - r).abs() < 1e-6 * (1.0 + r))
}

fn fillet_pick(cx: &Cx, f: FaceId, own: &HashSet<FaceId>, listed: Option<f64>) -> Result<Option<Pick>, String> {
    let m = cx.m;
    // (a torus the file keeps as a spun arc reads as the torus it is)
    let spun = if matches!(m.kind(f), Kind::Other(_)) { spun_torus(&m.b.face(f).surface) } else { None };
    let kind = match spun {
        Some((c, a, major, minor)) => Kind::Torus { c, a, major, minor, convex: true },
        None => m.kind(f).clone(),
    };
    let is_torus = matches!(kind, Kind::Torus { .. });
    let (r, centre): (f64, Box<dyn Fn(Vec3) -> Vec3>) = match kind {
        Kind::Cyl { o, a, r, .. } => (r, Box::new(move |p: Vec3| o + a * (p - o).dot(a))),
        Kind::Torus { c, a, major, minor, .. } => (
            minor,
            Box::new(move |p: Vec3| {
                let q = p - a * (p - c).dot(a);
                let v = q - c;
                if v.len() < 1e-9 {
                    c
                } else {
                    c + v.normalize() * major
                }
            }),
        ),
        Kind::Sphere { c, r, .. } => return Ok(ball_pick(m, f, own, c, r)),
        // a blend between two non-coaxial rounds is a spline patch: a corner of the strips next to it. A spline strip
        // that rests on two supports of its own (the groin where two round rods meet) is a fillet edge itself
        Kind::Other(_) if matches!(m.b.face(f).surface, ck_geom::surface::Surface::BSpline(_)) => return spline_pick(cx, f, own, listed, false),
        k => return Err(format!("fillet face is a {}", k.name())),
    };
    // supports: the neighbours the strip is tangent to along their shared edge
    let sup = supports(cx, f, own, |e, g| {
        let p = m.mid(e);
        let (nf, ng) = (normal_near(m, f, p), normal_near(m, g, p));
        if nf.cross(ng).len() < 1e-3 && nf.dot(ng) > 0.0 {
            m.b.edge_length(e)
        } else {
            0.0
        }
    });
    // (a spun arc only as the round of a plane / cylinder / cone edge, the cases the kernel's fillet builds: a round about
    // the drafted corner of a pocket, a cone on its floor, is a torus whose tube is wider than its ring)
    if spun.is_some() && !(sup.len() >= 2 && sup.iter().take(2).all(|x| matches!(m.kind(x.0), Kind::Plane { .. } | Kind::Cyl { .. } | Kind::Cone { .. }))) {
        return Err("fillet face is a revolution".into());
    }
    if sup.len() >= 2 && is_torus && sup.iter().take(2).any(|x| !cx.lookup(x.0).is_some()) {
        // a torus between a support and a face a later feature made (a corner the later blend rounds) is a corner
        // patch of the strips next to it, which carry the edge picks
        return Ok(None);
    }
    if sup.len() < 2 && is_torus && !sup.is_empty() {
        // a torus resting on one support, its other tangent neighbours all strips of this same fillet (a round of the
        // rim of a concave edge round: the vertex where a concave round meets the rounds of the faces it ends on) is
        // a corner patch of those strips
        let tangent_own = |g: FaceId| {
            m.edges(f).into_iter().any(|e| {
                m.across(e, f) == Some(g) && {
                    let p = m.mid(e);
                    let (nf, ng) = (normal_near(m, f, p), normal_near(m, g, p));
                    nf.cross(ng).len() < 1e-3 && nf.dot(ng) > 0.0
                }
            })
        };
        let others = m.edges(f).into_iter().filter_map(|e| m.across(e, f)).filter(|g| *g != sup[0].0);
        if others.clone().all(|g| own.contains(&g) && tangent_own(g)) {
            return Ok(None);
        }
    }
    if sup.len() < 2 {
        return Err(format!(
            "fillet strip with {} tangent support(s) (the other support is gone from the final body: the round overflowed onto a face it is not tangent to, or a later feature consumed the support)",
            sup.len()
        ));
    }
    let (a, ea) = (sup[0].0, sup[0].1);
    let b = sup[1].0;
    let pa = m.mid(ea);
    let c = centre(pa);
    let pb = point_near(m, b, c);
    let (na, nb) = (normal_near(m, a, pa), normal_near(m, b, pb));
    let k = 1.0 + na.dot(nb);
    if k < 0.05 {
        return Err("fillet between nearly tangent supports".into());
    }
    // the sharp edge nearest the ball's centre: on both support surfaces (plane / plane, plane / cylinder), else
    // from the normals
    let on_both = |q: Vec3| point_near(m, a, q).dist(q) < 1e-6 * (1.0 + q.len()) && point_near(m, b, q).dist(q) < 1e-6 * (1.0 + q.len());
    // (the ball lies in the material of a convex edge, outside that of a concave one)
    let side = if (c - pa).dot(na) < 0.0 { -1.0 } else { 1.0 };
    let met = |mut q: Vec3| {
        for _ in 0..40 {
            if on_both(q) {
                break;
            }
            q = point_near(m, b, point_near(m, a, q));
        }
        q
    };
    let at = plane_plane_corner(m, a, b, c).or_else(|| plane_cyl_corner(m, a, b, c)).filter(|&q| on_both(q)).unwrap_or_else(|| {
        let q = c - (na + nb) * (side * r / k);
        // (from the normals: on a curved support only nearly)
        Some(met(q)).filter(|&p| on_both(p) && p.dist(q) < r).unwrap_or(q)
    });
    Ok(Some(Pick { a, b, at, param: r, param2: r, law: None }))
}

/// The section of a concave round between a cylinder and a sphere about one axis, as a revolve (added): the arc of
/// the round from its tangent point on the cylinder to its tangent point on the sphere, then straight out to the
/// cylinder's radius at the level of the second point and back along the cylinder. `None` when the pick is no
/// such round; the strip is named after the arc.
fn round_revolve(cx: &mut Cx, p: &Pick, strip: FaceId) -> Option<Result<(), String>> {
    let m = cx.m;
    let (cyl, sph) = match (m.kind(p.a).clone(), m.kind(p.b).clone()) {
        (Kind::Cyl { .. }, Kind::Sphere { .. }) => (p.a, p.b),
        (Kind::Sphere { .. }, Kind::Cyl { .. }) => (p.b, p.a),
        _ => return None,
    };
    let (Kind::Cyl { o, a, r: rc, .. }, Kind::Sphere { c: sc, .. }, Kind::Torus { c: tc, a: ta, major, .. }) = (m.kind(cyl).clone(), m.kind(sph).clone(), m.kind(strip).clone()) else { return None };
    let tol = 1e-6 * (1.0 + rc);
    let on_axis = |q: Vec3| (q - o - a * (q - o).dot(a)).len() < tol;
    if !on_axis(sc) || !on_axis(tc) || ta.cross(a).len() > 1e-9 {
        return None;
    }
    Some((|| {
        let foot = o + a * (p.at - o).dot(a);
        let v = p.at - foot;
        if v.len() < 1e-9 {
            return Err("round on the axis".to_string());
        }
        // (any half plane through the axis does: a principal one keeps the sketch on a standard plane)
        let u0 = [Vec3::X, Vec3::Y, Vec3::Z].into_iter().find(|e| e.dot(a).abs() < 1e-9).unwrap_or_else(|| v.normalize());
        let first = cx.tree.feats.len();
        let c3 = o + a * (tc - o).dot(a) + u0 * major;
        let p1 = o + a * (c3 - o).dot(a) + u0 * rc;
        let p2 = point_near(m, sph, c3);
        let q = o + a * (p2 - o).dot(a) + u0 * rc;
        let z = a.cross(u0).normalize();
        let fr = cx.frame(z, o);
        let sid = cx.tree.ids.next();
        let mut sk = ck_recog::emit::Sk::new(sid.clone(), fr.plane.clone());
        let xy = |w: Vec3| fr.xy(w);
        let (x1, x2, xq, xc) = (xy(p1), xy(p2), xy(q), xy(c3));
        let (n1, n2, nq, nc) = (sk.point(x1.0, x1.1), sk.point(x2.0, x2.1), sk.point(xq.0, xq.1), sk.point(xc.0, xc.1));
        // the short arc about the tube centre, counter-clockwise
        let (u, w) = ((x1.0 - xc.0, x1.1 - xc.1), (x2.0 - xc.0, x2.1 - xc.1));
        let arc = if u.0 * w.1 - u.1 * w.0 > 0.0 { sk.arc(&nc, &n1, &n2) } else { sk.arc(&nc, &n2, &n1) };
        sk.line(&n2, &nq, false);
        sk.line(&nq, &n1, false);
        let (xa, xb) = (xy(o), xy(o + a));
        let (pa, pb) = (sk.point(xa.0, xa.1), sk.point(xb.0, xb.1));
        let axis = sk.line(&pa, &pb, true);
        cx.tree.push(sk.json());
        let rid = cx.tree.ids.next();
        cx.tree.push(Obj::new().put("type", "revolve").put("id", rid.as_str()).put("op", "add").put("sketch", sid.as_str()).put("axis", axis.as_str()).put("angle", n(360.0)).build());
        cx.names.insert(strip, format!("{rid}.S.{arc}"));
        // the filler goes in right after the later of the two supports: the holes and cuts between interrupt the round
        // in the file, and run after it here
        if let (Some(t1), Some(t2)) = (cx.tag_of(cyl), cx.tag_of(sph)) {
            let after = t1.max(t2) as f64;
            for f in cx.tree.feats[first..].iter_mut() {
                if let Json::Obj(kv) = f {
                    kv.push(("swHoistAfter".to_string(), Json::Num(after)));
                }
            }
        }
        Ok(())
    })())
}

/// The supports of a planar chamfer strip: two plane neighbours whose intersection line runs in the strip's plane,
/// both meeting the strip along edges parallel to that line (the rails); the pair with the longest rails. A cap
/// across the strip's end (a plane the strip meets at its short edges) never qualifies.
fn plane_rails(cx: &Cx, f: FaceId, own: &HashSet<FaceId>) -> Vec<(FaceId, EdgeId, FaceId, EdgeId)> {
    let m = cx.m;
    let Kind::Plane { n: ns, .. } = m.kind(f).clone() else { return vec![] };
    // neighbours (known faces first, as for the other supports) with their line edges on the strip
    let mut nb: Vec<(FaceId, Vec3, Vec<(EdgeId, Vec3)>)> = vec![];
    for e in m.edges(f) {
        let Some(g) = m.across(e, f) else { continue };
        if own.contains(&g) || !cx.lookup(g).is_some() {
            continue;
        }
        let Kind::Plane { n, .. } = m.kind(g).clone() else { continue };
        let (p0, p1) = (m.p0(e), m.p1(e));
        if !matches!(m.curve(e), ck_geom::curve::Curve::Line { .. }) || p0.dist(p1) < 1e-9 {
            continue;
        }
        let d = (p1 - p0).normalize();
        match nb.iter_mut().find(|x| x.0 == g) {
            Some(x) => x.2.push((e, d)),
            None => nb.push((g, n, vec![(e, d)])),
        }
    }
    let mut cands: Vec<(f64, FaceId, EdgeId, FaceId, EdgeId)> = vec![];
    for i in 0..nb.len() {
        for j in i + 1..nb.len() {
            let c = nb[i].1.cross(nb[j].1);
            if c.len() < 1e-6 {
                continue;
            }
            let dir = c.normalize();
            if dir.dot(ns).abs() > 1e-6 {
                continue;
            }
            let rails = |k: usize| -> Option<(f64, EdgeId)> {
                let rs: Vec<&(EdgeId, Vec3)> = nb[k].2.iter().filter(|(_, d)| d.cross(dir).len() < 1e-6).collect();
                let e = rs.iter().max_by(|x, y| m.b.edge_length(x.0).total_cmp(&m.b.edge_length(y.0)))?.0;
                Some((rs.iter().map(|x| m.b.edge_length(x.0)).sum(), e))
            };
            let (Some((la, ea)), Some((lb, eb))) = (rails(i), rails(j)) else { continue };
            cands.push((la + lb, nb[i].0, ea, nb[j].0, eb));
        }
    }
    cands.sort_by(|x, y| y.0.total_cmp(&x.0));
    cands.into_iter().map(|b| (b.1, b.2, b.3, b.4)).collect()
}

fn chamfer_pick(cx: &Cx, f: FaceId, own: &HashSet<FaceId>, want: Option<f64>) -> Result<Option<Pick>, String> {
    let m = cx.m;
    match m.kind(f) {
        Kind::Plane { .. } | Kind::Cone { .. } => {}
        k => return Err(format!("chamfer face is a {}", k.name())),
    }
    let dist_of = |a: FaceId, ea: EdgeId, b: FaceId, eb: EdgeId| (point_near(m, b, m.mid(ea)).dist(m.mid(ea)), point_near(m, a, m.mid(eb)).dist(m.mid(eb)));
    let rails = plane_rails(cx, f, own);
    // the longest rails, unless a later cut left a ledge of the body alongside the strip: a pair of supports at the
    // distance the file lists is then the one the chamfer was made between
    let mut pick = rails.first().copied();
    if let Some(want) = want {
        let hit = |(a, ea, b, eb): &(FaceId, EdgeId, FaceId, EdgeId)| {
            let (da, db) = dist_of(*a, *ea, *b, *eb);
            (da - want).abs() < 1e-4 * (1.0 + want) || (db - want).abs() < 1e-4 * (1.0 + want)
        };
        if !pick.as_ref().is_some_and(&hit) {
            if let Some(p) = rails.iter().find(|p| hit(p)) {
                pick = Some(*p);
            }
        }
    }
    let (a, ea, b, eb) = match pick {
        Some(p) => p,
        None => {
            let sup = supports(cx, f, own, |e, _| m.b.edge_length(e));
            if sup.len() < 2 {
                return Err(format!("chamfer strip with {} support(s)", sup.len()));
            }
            (sup[0].0, sup[0].1, sup[1].0, sup[1].1)
        }
    };
    let g = m.mid(ea);
    let on_both = |q: Vec3| point_near(m, a, q).dist(q) < 1e-6 * (1.0 + q.len()) && point_near(m, b, q).dist(q) < 1e-6 * (1.0 + q.len());
    let at = plane_plane_corner(m, a, b, g)
        .or_else(|| plane_cyl_corner(m, a, b, g))
        .filter(|&q| on_both(q))
        .ok_or_else(|| format!("chamfer between a {} and a {} that do not meet near the strip", m.kind(a).name(), m.kind(b).name()))?;
    // equal-distance chamfer: each rail is as far from the other support's surface
    let (da, db) = (point_near(m, b, m.mid(ea)).dist(m.mid(ea)), point_near(m, a, m.mid(eb)).dist(m.mid(eb)));
    Ok(Some(Pick { a, b, at, param: da, param2: db, law: None }))
}

/// Read a fillet (`chamfer` false) or chamfer back from its strip faces and emit one feature per distinct size.
pub fn blend(cx: &mut Cx, f: &SwFeature, faces: &[FaceId], chamfer: bool) -> Result<String, String> {
    let own: HashSet<FaceId> = faces.iter().copied().collect();
    let mut picks: Vec<Pick> = vec![];
    let mut strip: Vec<FaceId> = vec![]; // the strip face of every pick
    let mut corners = 0usize;
    // a variable-radius fillet: its strips that are not round (a spline or cone whose radius runs along the edge) are read
    // by their radius law; the radii the file lists snap the fitted ones
    let var = !chamfer && f.kind == "VarFillet";
    let var_dims: Vec<f64> = if var { f.dims.iter().filter_map(|d| d.value).map(|v| v * cx.unit_mm).collect() } else { vec![] };
    for &g in faces {
        let p = if chamfer {
            chamfer_pick(cx, g, &own, crate::dim(cx, f, "D1"))?
        } else if var && !matches!(cx.m.kind(g), Kind::Cyl { .. } | Kind::Torus { .. } | Kind::Sphere { .. }) {
            let mut p = var_pick(cx, g, &own, &var_dims)?;
            if (p.param - p.param2).abs() < 1e-9 * (1.0 + p.param.abs()) {
                p.law = None;
            }
            Some(p)
        } else {
            fillet_pick(cx, g, &own, crate::dim(cx, f, "D1"))?
        };
        match p {
            Some(p) => {
                picks.push(p);
                strip.push(g);
            }
            None => corners += 1,
        }
    }
    // no strip between planes and cylinders: the free-form ones, whatever they rest on (only against the file's own solid
    // after the feature, which tells a strip from a corner patch taken for one)
    if picks.is_empty() && !chamfer && !var && FROM_STATE.with(|x| x.get()) {
        let listed = crate::dim(cx, f, "D1");
        for &g in faces.iter().filter(|&&g| matches!(cx.m.b.face(g).surface, ck_geom::surface::Surface::BSpline(_))) {
            if let Some(p) = spline_pick(cx, g, &own, listed, true)? {
                picks.push(p);
                strip.push(g);
                corners -= 1;
            }
        }
    }
    if picks.is_empty() {
        return Err("no strip face".into());
    }
    // a concave round between a boss's cylinder and a sphere about the same axis (a dome on the boss: the round takes
    // the flat ring between them whole) is no fillet pick the kernel runs: the filler is the revolve of the round's
    // section, added to the body
    if !chamfer {
        let mut k = picks.len();
        while k > 0 {
            k -= 1;
            if let Some(res) = round_revolve(cx, &picks[k], strip[k]) {
                res?;
                picks.remove(k);
                strip.remove(k);
                corners += 1;
            }
        }
        if picks.is_empty() {
            return Ok(format!("{}; the round read back as the revolve of its section", dim_note(cx, f, "D1", "radius", 0.0)));
        }
    }
    // group by size (a chamfer with two distances: the first face of every pick carries `distance`)
    let same = |x: f64, y: f64| (x - y).abs() < 1e-6 * (1.0 + x.abs());
    // (the variable picks of one law are one feature, each pick with its own radii)
    let mut groups: Vec<(f64, f64, Option<&'static str>, Vec<usize>)> = vec![];
    for (i, p) in picks.iter().enumerate() {
        match groups.iter_mut().find(|(r, r2, law, _)| *law == p.law && (law.is_some() || (same(*r, p.param) && same(*r2, p.param2)))) {
            Some((_, _, _, v)) => v.push(i),
            None => groups.push((p.param, p.param2, p.law, vec![i])),
        }
    }
    // the supports as the document rebuilt so far names them: the faces of its edge at the pick point (a support
    // flush with another feature's face is one face of the rebuilt body, under one of the two names; a face a
    // boolean split carries a region suffix), else the names the read-back gave them
    let prefix = cx.sess.borrow_mut().rebuild(&cx.tree.feats).ok().and_then(|(b, _)| b);
    let pm = prefix.as_ref().map(Model::new);
    // (a point of each edge and its length: no point of it lies nearer to `p` than the one less the other. With hundreds of
    // strips and thousands of edges the exact distance of every pair is most of the reading)
    let reach: Vec<(EdgeId, Vec3, f64)> = prefix.as_ref().map_or(vec![], |pb| pb.edge_ids().map(|e| (e, pb.edge_mid(e), pb.edge_length(e))).collect());
    let within = |p: Vec3, d: f64| reach.iter().filter(move |(_, mid, len)| !(mid.dist(p) - 1.001 * len > d)).map(|x| x.0);
    let rebuilt_names = |p: &Pick| -> Option<(EdgeId, String, String)> {
        let (pb, pm) = (prefix.as_ref()?, pm.as_ref()?);
        // (a free-form support of the file and the rebuilt one are two approximations of one surface, some 3e-3 apart:
        // the pick point lies that far off the rebuilt edge)
        let tol = if matches!(cx.m.kind(p.a), Kind::Other(_)) || matches!(cx.m.kind(p.b), Kind::Other(_)) { 1e-4 } else { 1e-6 } * (1.0 + p.at.len());
        for e in within(p.at, tol) {
            let fs = pb.edge_faces(e);
            if fs.len() != 2 {
                continue;
            }
            let ed = pb.edge(e);
            if ck_ops::boolean::imprint::dist_in_range(&ed.curve, (ed.t0, ed.t1), p.at).1 > tol {
                continue;
            }
            let (sa, sb) = (same_support(cx.m, p.a, pm, fs[0]), same_support(cx.m, p.b, pm, fs[1]));
            let (ta, tb) = (same_support(cx.m, p.a, pm, fs[1]), same_support(cx.m, p.b, pm, fs[0]));
            if sa && sb {
                return Some((e, pb.face_id_str(fs[0]), pb.face_id_str(fs[1])));
            }
            if ta && tb {
                return Some((e, pb.face_id_str(fs[1]), pb.face_id_str(fs[0])));
            }
        }
        // (the strip of a short edge runs on past the end of it, and its middle with it: the nearest edge of the two supports)
        let size = p.param.max(p.param2);
        let mut best: Option<(f64, EdgeId, String, String)> = None;
        for e in within(p.at, 2.0 * size) {
            let fs = pb.edge_faces(e);
            if fs.len() != 2 {
                continue;
            }
            let ed = pb.edge(e);
            let d = ck_ops::boolean::imprint::dist_in_range(&ed.curve, (ed.t0, ed.t1), p.at).1;
            if d > 2.0 * size || best.as_ref().is_some_and(|x| x.0 <= d) {
                continue;
            }
            if same_support(cx.m, p.a, pm, fs[0]) && same_support(cx.m, p.b, pm, fs[1]) {
                best = Some((d, e, pb.face_id_str(fs[0]), pb.face_id_str(fs[1])));
            } else if same_support(cx.m, p.a, pm, fs[1]) && same_support(cx.m, p.b, pm, fs[0]) {
                best = Some((d, e, pb.face_id_str(fs[1]), pb.face_id_str(fs[0])));
            }
        }
        best.map(|(_, e, a, b)| (e, a, b))
    };
    // the other edges a strip replaced (`all_edges`): the rebuilt body's edges between the strip's two supports that lie
    // under the strip (one strip of the file can run over several edges of the rebuilt body: arcs of one circle that cuts
    // divide, the stretches of a line a mirror seam breaks)
    let mut more: Vec<Vec<Json>> = vec![vec![]; picks.len()];
    if ALL_EDGES.with(|x| x.get()) {
        if let (Some(pb), Some(pm)) = (prefix.as_ref(), pm.as_ref()) {
            let mut taken: HashSet<EdgeId> = HashSet::new();
            for (i, p) in picks.iter().enumerate() {
                // (a variable round takes its one edge: the radius law runs from end to end of it)
                if p.law.is_some() {
                    continue;
                }
                let tol = if matches!(cx.m.kind(p.a), Kind::Other(_)) || matches!(cx.m.kind(p.b), Kind::Other(_)) { 1e-4 } else { 1e-6 } * (1.0 + p.at.len());
                for e in pb.edge_ids() {
                    let fs = pb.edge_faces(e);
                    if fs.len() != 2 || taken.contains(&e) {
                        continue;
                    }
                    let ed = pb.edge(e);
                    let on = ck_ops::boolean::imprint::dist_in_range(&ed.curve, (ed.t0, ed.t1), p.at).1 <= tol;
                    let (sa, sb) = (same_support(cx.m, p.a, pm, fs[0]), same_support(cx.m, p.b, pm, fs[1]));
                    let (ta, tb) = (same_support(cx.m, p.a, pm, fs[1]), same_support(cx.m, p.b, pm, fs[0]));
                    if !((sa && sb) || (ta && tb)) {
                        continue;
                    }
                    if on {
                        taken.insert(e);
                        continue;
                    }
                    let mid = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
                    let q = point_near(cx.m, strip[i], mid);
                    if q.dist(mid) > 1.05 * p.param.max(p.param2) || matches!(ck_ops::boolean::classify::point_in_face(cx.m.b, strip[i], q, 1e-6), ck_ops::boolean::classify::Where::Out) {
                        continue;
                    }
                    taken.insert(e);
                    let (na, nb) = if sa && sb { (pb.face_id_str(fs[0]), pb.face_id_str(fs[1])) } else { (pb.face_id_str(fs[1]), pb.face_id_str(fs[0])) };
                    more[i].push(Obj::new().put("faces", arr(vec![s(&na), s(&nb)])).put("at", vec3(mid)).build());
                }
            }
        }
    }
    let mut ids = vec![];
    let mut count = 0;
    for (param, param2, law, idx) in &groups {
        let mut edges: Vec<Json> = vec![];
        // (a strip the file keeps in pieces is one edge of the rebuilt body, listed once; where each pick's edge stands)
        let mut listed: Vec<(EdgeId, usize)> = vec![];
        let mut at_edge: Vec<usize> = vec![];
        for &i in idx {
            let p = &picks[i];
            let (na, nb) = match rebuilt_names(p) {
                Some((e, na, nb)) => {
                    if let Some(&(_, k)) = listed.iter().find(|x| x.0 == e && law.is_none()) {
                        at_edge.push(k);
                        continue;
                    }
                    listed.push((e, edges.len()));
                    (na, nb)
                }
                // (a support a later step changed: the starting body of an imported part still has it)
                None => {
                    let name = |g: FaceId| cx.name_of(g).or_else(|e| cx.start_names.get(&g).cloned().ok_or(e));
                    (name(p.a)?, name(p.b)?)
                }
            };
            let e = Obj::new().put("faces", arr(vec![s(&na), s(&nb)])).put("at", vec3(p.at));
            at_edge.push(edges.len());
            edges.push(if law.is_some() { e.put("radii", arr(vec![n(p.param), n(p.param2)])).build() } else { e.build() });
        }
        // (after the picks: the blend names its faces by the order of its edges)
        for &i in idx {
            edges.extend(more[i].iter().cloned());
        }
        let id = cx.tree.ids.next();
        let o = Obj::new().put("type", if chamfer { "chamfer" } else { "fillet" }).put("id", id.as_str());
        let o = if let Some(law) = law {
            o.put("filletType", "variable").put("radii", arr(vec![n(*param), n(*param2)])).put("radiusLaw", *law)
        } else if !chamfer {
            o.put("radius", n(*param))
        } else if same(*param, *param2) {
            o.put("chamferType", "equal").put("distance", n(*param))
        } else {
            o.put("chamferType", "distances").put("distance", n(*param)).put("distance2", n(*param2))
        };
        count += edges.len();
        cx.tree.push(o.put("edges", arr(edges)).build());
        // the blend names its faces by the order of its edges
        for (&k, &i) in at_edge.iter().zip(idx) {
            cx.names.insert(strip[i], format!("{id}.B{k}"));
        }
        ids.push(id);
    }
    // corner patches: a face of the first blend (a pick on them resolves by feature and position)
    for &g in faces {
        cx.names.entry(g).or_insert_with(|| format!("{}.B0", ids[0]));
    }
    let walls = if chamfer || var { 0 } else { under_boss(cx, &picks, &strip, &own) };
    let what = if chamfer { "distance" } else { "radius" };
    let mut note = match groups[0].2 {
        Some(law) => format!("variable radius {:.4} to {:.4}, {law} law (file lists {})", groups[0].0, groups[0].1, { let mut t: Vec<&str> = f.dims.iter().map(|d| d.text.as_str()).collect(); t.dedup(); t.sort(); t.dedup(); t.join(", ") }),
        None => dim_note(cx, f, "D1", what, groups[0].0),
    };
    if chamfer && !same(groups[0].0, groups[0].1) {
        note.push_str(&format!(" / {:.4}", groups[0].1));
    }
    note.push_str(&format!("; {count} edge(s)"));
    if groups.len() > 1 {
        note.push_str(&format!(", {} sizes", groups.len()));
    }
    if corners > 0 {
        note.push_str(&format!(", {corners} corner patch(es)"));
    }
    if walls > 0 {
        note.push_str(&format!("; the walls of {walls} boss(es) carried on down to the round"));
    }
    Ok(note)
}

/// A convex round whose contact line on a support plane runs under a boss standing on that plane: SolidWorks carries
/// the boss's walls on down to the round (the material under the boss's footprint stays), where the kernel's round cuts
/// the whole wedge and leaves the boss overhanging. Seen as a wall of the boss in the file that is square to the
/// support plane, borders the strip and reaches below the plane. The footprint is put back by the boss's own sketch
/// extruded the other way, the round's radius deep, kept only when it adds material that lies inside the file's solid.
/// Returns the number of bosses so carried down.
fn under_boss(cx: &mut Cx, picks: &[Pick], strip: &[FaceId], own: &HashSet<FaceId>) -> usize {
    let m = cx.m;
    let mut cands: Vec<(String, f64)> = vec![];
    for (p, &g) in picks.iter().zip(strip) {
        if p.law.is_some() {
            continue;
        }
        let planes: Vec<(Vec3, f64)> = [p.a, p.b].iter().filter_map(|&s| if let Kind::Plane { n, d } = m.kind(s) { Some((*n, *d)) } else { None }).collect();
        if planes.len() != 2 {
            continue;
        }
        for e in m.edges(g) {
            for h in m.b.edge_faces(e) {
                if h == g || h == p.a || h == p.b || own.contains(&h) {
                    continue;
                }
                let Kind::Plane { n: nh, .. } = m.kind(h) else { continue };
                let pts = crate::face_points(m, h);
                let below = planes.iter().any(|&(np, dp)| nh.dot(np).abs() < 1e-7 && pts.iter().any(|q| q.dot(np) - dp < -1e-6 * (1.0 + dp.abs())));
                if !below {
                    continue;
                }
                let Some(name) = cx.names.get(&h) else { continue };
                let eid = name.split('.').next().unwrap_or("").to_string();
                if !cands.iter().any(|c| c.0 == eid) {
                    cands.push((eid, p.param));
                }
            }
        }
    }
    if cands.is_empty() || !FROM_STATE.with(|x| x.get()) {
        return 0;
    }
    // (read from the file's solid after this feature: the patch must bring the step's volume nearer to that solid's)
    let target = ck_topo::mass::mass_props(m.b).volume;
    let Ok((Some(before), _)) = cx.sess.borrow_mut().rebuild(&cx.tree.feats) else { return 0 };
    let mut done = 0;
    let mut base = before;
    for (eid, r) in cands {
        let Some(boss) = cx.tree.feats.iter().find(|j| j.get_str("id") == Some(eid.as_str()) && j.get_str("type") == Some("extrude") && j.get_str("op") == Some("add") && j.get_str("end") == Some("blind")).cloned() else { continue };
        let Some(sketch) = boss.get_str("sketch").map(str::to_string) else { continue };
        let flip = !boss.get_bool("flip").unwrap_or(false);
        let patch = |id: &str| {
            let o = Obj::new().put("type", "extrude").put("id", id).put("op", "add").put("sketch", sketch.as_str()).put("end", "blind").put("depth", n(r));
            if flip { o.put("flip", true).build() } else { o.build() }
        };
        let mut trial = cx.tree.feats.clone();
        trial.push(patch("Fpatch"));
        let Ok((Some(after), errs)) = cx.sess.borrow_mut().rebuild(&trial) else { continue };
        if !errs.is_empty() {
            continue;
        }
        let (v0, v1) = (ck_topo::mass::mass_props(&base).volume, ck_topo::mass::mass_props(&after).volume);
        if v1 <= v0 + 1e-9 * (1.0 + v0.abs()) || (v1 - target).abs() >= (v0 - target).abs() {
            continue;
        }
        // (the material the patch adds lies inside the file's solid)
        let Ok(diff) = ck_ops::boolean::boolean(&after, &base, ck_ops::boolean::Op::Cut, 1e-6) else { continue };
        if diff.body.num_faces() == 0 {
            continue;
        }
        let c = ck_topo::mass::mass_props(&diff.body).com;
        if !matches!(ck_ops::boolean::classify::classify_point(m.b, c, Vec3::Z, 1e-6), ck_ops::boolean::classify::Class::In) {
            continue;
        }
        let id = cx.tree.ids.next();
        cx.tree.push(patch(id.as_str()));
        base = after;
        done += 1;
    }
    // (the session runs the tree as it now stands again: the trial list is not the document)
    let _ = cx.sess.borrow_mut().rebuild(&cx.tree.feats);
    done
}

#[cfg(test)]
mod tests {
    use super::*;
    use ck_geom::curve::Curve;
    use ck_geom::surface::Surface;
    use ck_geom::Frame;

    /// A circle of radius 2 about a point 1 off the z axis, in a plane through the axis, spun about it: the torus with
    /// ring radius 1 and tube radius 2 (a file keeps such a torus as the spun curve).
    #[test]
    fn spun_arc_is_its_torus() {
        let plane = |o: Vec3| Frame { o, x: Vec3::X, y: Vec3::Z, z: Vec3::X.cross(Vec3::Z) };
        let spun = |profile: Curve| Surface::Revolution { profile: Box::new(profile), axis_o: Vec3::ZERO, axis: Vec3::Z };
        let (c, a, major, minor) = spun_torus(&spun(Curve::Circle { frame: plane(Vec3::new(1.0, 0.0, 5.0)), r: 2.0 })).expect("a torus");
        assert!((c - Vec3::new(0.0, 0.0, 5.0)).len() < 1e-9 && (a - Vec3::Z).len() < 1e-9, "{c:?} {a:?}");
        assert!((major - 1.0).abs() < 1e-9 && (minor - 2.0).abs() < 1e-9, "{major} {minor}");
        // (an ellipse is no arc; a circle in a plane that does not hold the axis is no profile of a torus)
        assert!(spun_torus(&spun(Curve::Ellipse { frame: plane(Vec3::new(4.0, 0.0, 5.0)), a: 2.0, b: 1.0 })).is_none());
        assert!(spun_torus(&spun(Curve::Circle { frame: plane(Vec3::new(4.0, 1.0, 5.0)), r: 2.0 })).is_none());
        assert!(spun_torus(&Surface::Plane { frame: plane(Vec3::ZERO) }).is_none());
    }
}
