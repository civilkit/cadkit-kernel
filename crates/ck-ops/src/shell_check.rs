//! Sanity checks on a shelled body: walls that meet inside the cavity.
//!
//! The cavity of a shell is the body offset inward. Where two of its offset surfaces touch (the
//! offset of a hole is tangent to the offset of a wall) or cross (it overshoots a wall by a hair),
//! the cut leaves a cavity pinched to zero width, or two overlapping offset patches. The result
//! then passes the topology checks although the wall is not `t` thick there. These checks look at
//! the loops of the result's faces: a planar face never has two loops (or two coplanar faces never
//! have boundaries) that meet without sharing an edge.

use crate::boolean::imprint::dist_in_range;
use ck_geom::surface::Surface;
use ck_geom::Vec3;
use ck_topo::body::{Body, EdgeId, FaceId, LoopId};

const SAMPLES: usize = 2048;

struct Lp {
    face: FaceId,
    edges: Vec<EdgeId>,
    /// Sample points of every edge, and the box around all of them.
    pts: Vec<Vec<Vec3>>,
    lo: Vec3,
    hi: Vec3,
}

fn plane_key(b: &Body, f: FaceId) -> Option<(Vec3, f64)> {
    match &b.face(f).surface {
        Surface::Plane { frame } => {
            let n = if b.face(f).sense { frame.z } else { -frame.z };
            Some((n, frame.o.dot(n)))
        }
        _ => None,
    }
}

fn sample_loop(b: &Body, face: FaceId, l: LoopId) -> Lp {
    let (mut lo, mut hi) = (Vec3::new(f64::MAX, f64::MAX, f64::MAX), Vec3::new(f64::MIN, f64::MIN, f64::MIN));
    let (mut edges, mut pts) = (vec![], vec![]);
    for &c in &b.lp(l).coedges {
        let e = b.coedge(c).edge;
        let ed = b.edge(e);
        let n = if matches!(ed.curve, ck_geom::curve::Curve::Line { .. }) { 2 } else { SAMPLES };
        let p: Vec<Vec3> = (0..=n).map(|k| ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / n as f64)).collect();
        for q in &p {
            lo = Vec3::new(lo.x.min(q.x), lo.y.min(q.y), lo.z.min(q.z));
            hi = Vec3::new(hi.x.max(q.x), hi.y.max(q.y), hi.z.max(q.z));
        }
        edges.push(e);
        pts.push(p);
    }
    Lp { face, edges, pts, lo, hi }
}

fn boxes_near(a: &Lp, c: &Lp, eps: f64) -> bool {
    a.lo.x <= c.hi.x + eps && c.lo.x <= a.hi.x + eps && a.lo.y <= c.hi.y + eps && c.lo.y <= a.hi.y + eps && a.lo.z <= c.hi.z + eps && c.lo.z <= a.hi.z + eps
}

/// The closest approach of two loops is below `eps` (exact distance from samples of one to the
/// curves of the other).
fn loops_meet(b: &Body, a: &Lp, c: &Lp, eps: f64) -> bool {
    for (i, &ea) in a.edges.iter().enumerate() {
        for (j, &ec) in c.edges.iter().enumerate() {
            if ea == ec {
                continue;
            }
            let ed = b.edge(ec);
            let (lo, hi) = c.pts[j].iter().fold((c.pts[j][0], c.pts[j][0]), |(lo, hi), q| (Vec3::new(lo.x.min(q.x), lo.y.min(q.y), lo.z.min(q.z)), Vec3::new(hi.x.max(q.x), hi.y.max(q.y), hi.z.max(q.z))));
            for p in &a.pts[i] {
                if p.x < lo.x - eps || p.x > hi.x + eps || p.y < lo.y - eps || p.y > hi.y + eps || p.z < lo.z - eps || p.z > hi.z + eps {
                    continue;
                }
                if dist_in_range(&ed.curve, (ed.t0, ed.t1), *p).1 < eps {
                    return true;
                }
            }
        }
    }
    false
}

/// A description of the first place where the boundaries of planar faces meet without sharing an
/// edge (two loops of one face, or two coplanar faces), `None` when there is none. `eps` is the
/// smallest cavity width that counts as open.
pub fn pinched_wall(b: &Body, eps: f64) -> Option<String> {
    let mut loops: Vec<(Lp, (Vec3, f64))> = vec![];
    for f in b.face_ids() {
        let Some(key) = plane_key(b, f) else { continue };
        for &l in &b.face(f).loops {
            if b.lp(l).alive && !b.lp(l).coedges.is_empty() {
                loops.push((sample_loop(b, f, l), key));
            }
        }
    }
    for i in 0..loops.len() {
        for j in i + 1..loops.len() {
            let ((a, ka), (c, kc)) = (&loops[i], &loops[j]);
            if ka.0.dot(kc.0) < 1.0 - 1e-9 || (ka.1 - kc.1).abs() > 1e-6 * (1.0 + ka.1.abs()) || !boxes_near(a, c, eps) {
                continue;
            }
            if a.face != c.face {
                // faces that share an edge are neighbours (split faces), not a pinch
                let fa = b.face_edges(a.face);
                if b.face_edges(c.face).iter().any(|e| fa.contains(e)) {
                    continue;
                }
            }
            if loops_meet(b, a, c, eps) || loops_meet(b, c, a, eps) {
                return Some(format!("{} and {}", b.face_id_str(a.face), b.face_id_str(c.face)));
            }
        }
    }
    None
}

/// Points over a face of `b`: an `n` x `n` grid over the box of its uv loops, those inside the face. The polygon of the loops
/// only picks candidates: a point inside a curved edge's chord sag passes it though it is off the face (a point in a hole's
/// disc was taken for one of the cavity's walls), so each is kept only when the exact face test puts it inside, clear of the
/// boundary by `tol`.
fn face_samples(b: &Body, f: FaceId, n: usize, tol: f64, out: &mut Vec<Vec3>) {
    let loops = crate::boolean::classify::face_loops_uv(b, f);
    if loops.iter().all(|l| l.len() < 3) {
        return;
    }
    let (mut u0, mut u1, mut v0, mut v1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
    for p in loops.iter().flatten() {
        u0 = u0.min(p.x);
        u1 = u1.max(p.x);
        v0 = v0.min(p.y);
        v1 = v1.max(p.y);
    }
    if !(u0.is_finite() && v0.is_finite() && u1 >= u0 && v1 >= v0) {
        return;
    }
    let surf = &b.face(f).surface;
    let mut cache = std::collections::HashMap::new();
    for i in 0..n {
        for j in 0..n {
            // (offsets that keep the grid off the middle lines of a symmetric face)
            let uv = ck_geom::Vec2::new(u0 + (u1 - u0) * ((i as f64 + 0.41) / n as f64), v0 + (v1 - v0) * ((j as f64 + 0.59) / n as f64));
            if crate::boolean::classify::in_face_loops(b, f, uv, &loops) {
                let p = surf.eval(uv.x, uv.y);
                if crate::boolean::classify::point_in_face_cached(b, f, p, tol, &mut cache) == crate::boolean::classify::Where::In {
                    out.push(p);
                }
            }
        }
    }
}

/// Distance from `p` to the box `bx` (0 inside it).
fn box_dist(bx: &crate::bvh::Aabb, p: Vec3) -> f64 {
    let c = |v: f64, lo: f64, hi: f64| if v < lo { lo - v } else if v > hi { v - hi } else { 0.0 };
    let (dx, dy, dz) = (c(p.x, bx.min.x, bx.max.x), c(p.y, bx.min.y, bx.max.y), c(p.z, bx.min.z, bx.max.z));
    (dx * dx + dy * dy + dz * dz).sqrt()
}

/// An independent check of the walls of `out`, a hollowed `body`: every sampled point of the cavity's walls (the vertices,
/// edge midpoints and face points of `out` that are not on `body`'s outside) must be at least the wall `wall(f)` from every
/// kept face `f` of `body` (no wall is thinner than asked) and its wall from one of them, within the tolerance (no wall is
/// thicker than asked: the point lies on that face's offset). The distances are to the faces as they are trimmed (the
/// closest point of the face or of its edges), so nothing of the cavity, the offset or the boolean that built `out` is used.
/// `Ok` with the number of cavity points checked; `Err` names the first point that fails and by how much.
pub fn cavity_walls_hold(body: &Body, out: &Body, open: &[FaceId], wall: &dyn Fn(FaceId) -> f64, tol: f64) -> Result<usize, String> {
    // both moved to the body's box centre first: far from the origin the closest points on curved faces lose the tolerance to
    // rounding, and a point of the outside was taken for one of the cavity's walls (a rounded box 1e5 away)
    let (lo, hi) = body.bbox();
    let c0 = (lo + hi) * 0.5;
    let to_local = ck_core::xform::Xform::translation(-c0);
    let (mut b, mut o) = (body.clone(), out.clone());
    b.transform(&to_local);
    o.transform(&to_local);
    walls_hold(&b, &o, open, wall, tol, c0, true)
}

/// The half of [`cavity_walls_hold`] that holds for every inward shell: no sampled point of the result's surface that is off
/// `body`'s outside is nearer a kept face, measured square to it, than that face's wall. Two walls that have passed through each other (a floor too
/// thin for twice the wall, under a blind hole or a pocket) leave such points, while the result is still a closed body
/// whose volume and topology checks pass. Only for bodies of analytic faces (their offsets are exact); the caller leaves
/// out a tangent opening, whose cavity keeps the round inside its wall.
pub(crate) fn cavity_walls_not_thinner(body: &Body, out: &Body, open: &[FaceId], wall: &dyn Fn(FaceId) -> f64, tol: f64) -> Result<(), String> {
    let analytic = |b: &Body| b.face_ids().all(|f| matches!(b.face(f).surface, Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } | Surface::Torus { .. }));
    if !analytic(body) || !analytic(out) {
        return Ok(());
    }
    let (lo, hi) = body.bbox();
    let c0 = (lo + hi) * 0.5;
    let to_local = ck_core::xform::Xform::translation(-c0);
    let (mut b, mut o) = (body.clone(), out.clone());
    b.transform(&to_local);
    o.transform(&to_local);
    walls_hold(&b, &o, open, wall, tol, c0, false).map(|_| ())
}

/// [`cavity_walls_hold`] on the body and the result moved by `-c0` (points are reported moved back). `exact`: every cavity
/// point must also be at its wall from some face, and there must be one.
fn walls_hold(body: &Body, out: &Body, open: &[FaceId], wall: &dyn Fn(FaceId) -> f64, tol: f64, c0: Vec3, exact: bool) -> Result<usize, String> {
    let cs = crate::contain::Containment::new(body, tol);
    let (lo, hi) = body.bbox();
    let size = (hi - lo).len();
    let pos = lo.len().max(hi.len());
    let freeform = |b: &Body| b.face_ids().any(|f| !matches!(b.face(f).surface, Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } | Surface::Torus { .. }));
    // every face of the body: (index in `cs`, face, its wall or `None` when it is opened, box)
    let faces: Vec<(usize, FaceId, Option<f64>, crate::bvh::Aabb)> =
        cs.faces().iter().enumerate().map(|(i, &f)| (i, f, (!open.contains(&f)).then(|| wall(f)), crate::bvh::face_box(body, f))).collect();
    let walls = || faces.iter().filter_map(|k| k.2);
    let wmin = walls().fold(f64::INFINITY, f64::min);
    let wmax = walls().fold(0.0f64, f64::max);
    if walls().next().is_none() || !(wmin > 0.0) || !wmax.is_finite() {
        return Err("no kept face with a wall".into());
    }
    // a point this near the body's outside is on it (the outside of `out` is the body's); the cavity's walls are a wall away
    let base = 1e-9 * pos + 1e-7 * size + 10.0 * tol;
    let on = base.min(0.25 * wmin);
    // how far a cavity point may be off its wall: the build tolerance, wider for fitted free-form offsets
    let tol_w = if freeform(body) || freeform(out) { base + 1e-5 * size + 2e-3 * wmax } else { base }.min(0.05 * wmin);
    let mut pts: Vec<Vec3> = out.vertex_ids().map(|v| out.vertex(v).p).collect();
    for e in out.edge_ids() {
        let ed = out.edge(e);
        if ed.t1 > ed.t0 {
            pts.push(ed.curve.eval(0.5 * (ed.t0 + ed.t1)));
        }
    }
    for f in out.face_ids() {
        face_samples(out, f, 12, 10.0 * tol, &mut pts);
    }
    let mut n = 0usize;
    let mut near: Vec<(FaceId, f64, f64, Vec3)> = vec![];
    for p in pts {
        // the distance to every face near enough to matter, in one pass: a kept face within its wall (and the tolerance), any
        // face within `on` (a point that near the body's outside is on it, not on the cavity's walls). A face whose box is
        // farther than that cannot be too near the point, nor at its wall.
        near.clear();
        let mut d0 = f64::INFINITY;
        for &(i, f, w, ref bx) in &faces {
            if box_dist(bx, p) > w.map_or(on, |w| (w + tol_w).max(on)) {
                continue;
            }
            let Some((d, q)) = cs.face_nearest(i, p) else { continue };
            d0 = d0.min(d);
            if let Some(w) = w {
                near.push((f, w, d, q));
            }
        }
        if d0 <= on {
            continue;
        }
        // on the surface of an opened face but outside it: the underside of a wall that ends in the opening's plane (a boss
        // on an opened cap), which is the mouth's rim and no wall of the cavity
        let in_opening = || {
            open.iter().any(|&f| {
                let sf = &body.face(f).surface;
                let (u, v, _) = sf.closest_point(p);
                sf.eval(u, v).dist(p) <= on
            })
        };
        if !exact && in_opening() {
            continue;
        }
        n += 1;
        let mut at_wall = false;
        for &(f, w, d, q) in &near {
            // (not `exact`: only a wall measured square to the face counts. Past an edge the sharp corner of two offsets is
            // nearer that edge than the thicker of two walls, and is not a thin wall)
            let square = || {
                let sf = &body.face(f).surface;
                let (u, v, _) = sf.closest_point(q);
                (p - q).dot(sf.normal(u, v).normalize()).abs() >= d - tol_w
            };
            if d < w - tol_w && (exact || square()) {
                let p = p + c0;
                return Err(format!(
                    "the point ({:.6}, {:.6}, {:.6}) of the cavity's wall is {d:.6} from {}, whose wall is {w}",
                    p.x,
                    p.y,
                    p.z,
                    body.face_id_str(f)
                ));
            }
            at_wall |= (d - w).abs() <= tol_w;
        }
        if exact && !at_wall {
            let p = p + c0;
            return Err(format!("the point ({:.6}, {:.6}, {:.6}) of the cavity's wall is farther than its wall from every face (the wall there is thicker than asked)", p.x, p.y, p.z));
        }
    }
    if exact && n == 0 {
        return Err("no point of the cavity's walls was found".into());
    }
    Ok(n)
}
