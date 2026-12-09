//! Chamfer of one straight convex edge between two planes whose distance on each face runs linearly along the edge,
//! independently: `d1(s)` on the first picked face, `d2(s)` on the second. Each section square to the edge is a straight
//! line between the point `d1(s)` out along face 1 and the point `d2(s)` out along face 2, so the chamfer face is the
//! ruled surface between the two contact lines: a plane where the two distances keep their ratio, otherwise a
//! hyperbolic paraboloid (a bilinear patch, a degree 1 by 1 B-spline surface). The tool is the region between the edge and
//! that surface, with its sections run on past each end vertex until they clear the end face, and is cut from the body.
//!
//! Geometry and refusals follow the closed forms of springrep v2.2.1 `blend/shaped/variable.rs` (`chamfer_variable`:
//! "the blend surface is exactly the ruled surface between the two end sections"; sizes run on evenly past the vertex;
//! size 0, a closed edge and sections that fold are refused). The construction is rewritten on ck-geom / ck-topo types.
//!
//! Adapted from springrep v2.2.1 (04ec834), src/blend/shaped/variable.rs (idea and closed forms only).
//! Copyright (c) 2026 Springcraft, Inc. MIT OR Apache-2.0 (used here under MIT).

use super::apply::apply_tool;
use super::BlendError;
use crate::boolean::Op;
use ck_geom::curve::Curve;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::pcurve::pcurve_of;
use ck_geom::surface::Surface;
use ck_geom::{frame_from, Vec3};
use ck_topo::body::{Body, EdgeId, FaceId, FaceName, VertexId};

/// One face of a tool: its corners counter-clockwise about the outward normal, its name, and a surface when it is not the
/// plane through them.
struct ToolFace {
    pts: Vec<Vec3>,
    name: FaceName,
    surface: Option<Surface>,
}

/// Closed solid of straight-edged faces; a face may carry a curved surface (a bilinear patch) whose boundary is still four lines.
fn tool_body(faces: &[ToolFace], tol: f64) -> Result<Body, BlendError> {
    let mut b = Body::new();
    let lump = b.add_lump();
    let shell = b.add_shell(lump);
    let mut verts: Vec<(Vec3, VertexId)> = vec![];
    let mut edges: Vec<((usize, usize), EdgeId)> = vec![];
    for f in faces {
        let pts = &f.pts;
        let surf = match &f.surface {
            Some(s) => s.clone(),
            None => {
                let mut n = Vec3::ZERO;
                for i in 0..pts.len() {
                    let (p, q) = (pts[i], pts[(i + 1) % pts.len()]);
                    n = n + Vec3::new((p.y - q.y) * (p.z + q.z), (p.z - q.z) * (p.x + q.x), (p.x - q.x) * (p.y + q.y));
                }
                Surface::Plane { frame: frame_from(pts[0], n.normalize(), pts[1] - pts[0]) }
            }
        };
        let face = b.add_face(shell, surf.clone(), true, f.name.clone());
        let lp = b.add_loop(face);
        for i in 0..pts.len() {
            let (p, q) = (pts[i], pts[(i + 1) % pts.len()]);
            let mut vid = |b: &mut Body, p: Vec3| -> (usize, VertexId) {
                if let Some(k) = verts.iter().position(|(x, _)| x.dist(p) < 1e-12) {
                    return (k, verts[k].1);
                }
                let v = b.add_vertex(p);
                verts.push((p, v));
                (verts.len() - 1, v)
            };
            let (ka, va) = vid(&mut b, p);
            let (kq, vq) = vid(&mut b, q);
            let key = (ka.min(kq), ka.max(kq));
            let rev = ka > kq;
            let e = match edges.iter().find(|(k, _)| *k == key) {
                Some((_, e)) => *e,
                None => {
                    let (lo, hi, vlo, vhi) = if rev { (q, p, vq, va) } else { (p, q, va, vq) };
                    let len = lo.dist(hi);
                    let e = b.add_edge(Curve::Line { o: lo, d: (hi - lo) / len }, 0.0, len, vlo, vhi);
                    edges.push((key, e));
                    e
                }
            };
            let ed = b.edge(e).clone();
            let pc = pcurve_of(&surf, &ed.curve, ed.t0, ed.t1, tol).map_err(|m| BlendError::detail("blendUnsupported", &format!("tool face has no parametrisation ({m})")))?;
            b.add_coedge(lp, e, rev, Some(pc));
        }
    }
    ck_topo::region::rebuild_lumps(&mut b);
    Ok(b)
}

/// Orient `pts` counter-clockwise about the direction away from `inside`.
fn outward(pts: Vec<Vec3>, inside: Vec3) -> Vec<Vec3> {
    let n = (pts[1] - pts[0]).cross(pts[2] - pts[0]);
    if n.dot(inside - pts[0]) > 0.0 {
        pts.into_iter().rev().collect()
    } else {
        pts
    }
}

fn refuse(detail: &str) -> BlendError {
    BlendError::detail("blendUnsupported", detail)
}

/// Where along the edge a section line leaves through the end face: the signed distance `s` (from the end vertex, along
/// the edge direction `u`) at which the point `end + s u + (d + k s) t` reaches the end plane of outward normal `n`.
fn leave(n: Vec3, u: Vec3, t: Vec3, d: f64, k: f64) -> Option<f64> {
    let den = n.dot(u) + k * n.dot(t);
    (den.abs() > 1e-12).then(|| -d * n.dot(t) / den)
}

/// Variable chamfer of the straight convex edge picked by `(face a, face b, point)`: distance `d1[0] -> d1[1]` on face a and
/// `d2[0] -> d2[1]` on face b, from the end of the edge nearer the pick point to the other end.
pub fn chamfer_two_laws(b: &Body, pick: &(String, String, Vec3), d1: [f64; 2], d2: [f64; 2], feature: &str, tol: f64) -> Result<Body, BlendError> {
    if d1.iter().chain(d2.iter()).any(|d| !(*d > 0.0) || !d.is_finite()) {
        return Err(BlendError::code("invalidValue"));
    }
    let e = super::find::find_edge(b, &pick.0, &pick.1, pick.2).ok_or_else(|| BlendError::code("missingEdge"))?;
    let ed = b.edge(e);
    if !matches!(ed.curve, Curve::Line { .. }) || ed.v0 == ed.v1 {
        return Err(refuse("only a straight edge is chamfered with a distance that changes along it"));
    }
    let fs = b.edge_faces(e);
    if fs.len() != 2 {
        return Err(refuse("the edge does not lie between two faces"));
    }
    let (f1, f2): (FaceId, FaceId) = if b.face_id_str(fs[0]) == pick.0 || b.face_id_str(fs[1]) == pick.1 { (fs[0], fs[1]) } else { (fs[1], fs[0]) };
    for f in [f1, f2] {
        if !matches!(b.face(f).surface, Surface::Plane { .. }) {
            return Err(refuse("a distance that changes along the edge is built between two planar faces"));
        }
    }
    if super::torus_corner::edge_concave(b, e) != Some(false) {
        return Err(refuse("a distance that changes along the edge is built on a convex edge"));
    }
    let (n1, n2) = (b.planar_normal(f1), b.planar_normal(f2));
    let (va, vb) = (b.vertex(ed.v0).p, b.vertex(ed.v1).p);
    let near_is_v0 = pick.2.dist(va) <= pick.2.dist(vb);
    let (vn, vf, p_near, p_far) = if near_is_v0 { (ed.v0, ed.v1, va, vb) } else { (ed.v1, ed.v0, vb, va) };
    let len = p_near.dist(p_far);
    let u = (p_far - p_near) / len;
    // the direction inside each face, square to the edge, away from the other face
    let mut t1 = u.cross(n1);
    if t1.dot(n2) > 0.0 {
        t1 = -t1;
    }
    let mut t2 = u.cross(n2);
    if t2.dot(n1) > 0.0 {
        t2 = -t2;
    }
    let (t1, t2) = (t1.normalize(), t2.normalize());
    if t1.dot(n2) > -1e-9 || t2.dot(n1) > -1e-9 {
        return Err(refuse("the faces of the edge are tangent or fold back"));
    }
    // the end faces: a planar third face at each end vertex of a three-valent convex vertex
    let end_normal = |v: VertexId| -> Result<Vec3, BlendError> {
        let inc: Vec<EdgeId> = b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v).collect();
        let mut others: Vec<FaceId> = vec![];
        for x in inc.iter() {
            for f in b.edge_faces(*x) {
                if f != f1 && f != f2 && !others.contains(&f) {
                    others.push(f);
                }
            }
        }
        if inc.len() != 3 || others.len() != 1 || !matches!(b.face(others[0]).surface, Surface::Plane { .. }) {
            return Err(refuse("a distance that changes along the edge needs a planar end face at each end of the edge (a three-edged vertex)"));
        }
        Ok(b.planar_normal(others[0]))
    };
    let (ne_near, ne_far) = (end_normal(vn)?, end_normal(vf)?);
    let (k1, k2) = ((d1[1] - d1[0]) / len, (d2[1] - d2[0]) / len);
    let dmax = d1.iter().chain(d2.iter()).cloned().fold(0.0, f64::max);
    // how far each section must run on to clear its end face
    let mut ext = [0.0f64; 2];
    for (end, (ne, dd1, dd2, sgn)) in [(ne_near, d1[0], d2[0], -1.0), (ne_far, d1[1], d2[1], 1.0)].into_iter().enumerate() {
        // slopes seen from the end going outward (s measured along `u` for the far end, against it for the near end)
        let uo = u * sgn;
        let (s1, s2) = (sgn * k1, sgn * k2);
        let a = leave(ne, uo, t1, dd1, s1).ok_or_else(|| refuse("a section runs along an end face"))?;
        let c = leave(ne, uo, t2, dd2, s2).ok_or_else(|| refuse("a section runs along an end face"))?;
        ext[end] = a.max(c).max(0.0) + 0.1 * dmax;
    }
    let (s0, s1) = (-ext[0], len + ext[1]);
    let law = |d: [f64; 2], s: f64| d[0] + (d[1] - d[0]) * s / len;
    for s in [s0, s1] {
        if law(d1, s) <= 1e-9 || law(d2, s) <= 1e-9 {
            return Err(BlendError::detail("blendTooLarge", "the distance would run through zero before the end face: the chamfer pinches to a point"));
        }
    }
    let at = |s: f64| p_near + u * s;
    let a = |s: f64| at(s) + t1 * law(d1, s);
    let c = |s: f64| at(s) + t2 * law(d2, s);
    let (e0, e1, a0, a1, b0, b1) = (at(s0), at(s1), a(s0), a(s1), c(s0), c(s1));
    let cen = (e0 + e1 + a0 + a1 + b0 + b1) / 6.0;
    let mid_out = (a0 + a1 + b0 + b1) * 0.25;
    // the ruled face: a plane when its four corners are coplanar, else the bilinear patch
    let pn = (a1 - a0).cross(b0 - a0);
    let planar = pn.try_normalize().is_some_and(|n| (b1 - a0).dot(n).abs() < 1e-9 * (1.0 + dmax));
    let flip = pn.dot(mid_out - cen) < 0.0;
    let surf = if planar {
        None
    } else {
        // S(u, v) with u along the edge and v from face 1's contact line to face 2's; swap v when the normal points at the edge
        let ctrl = if flip { vec![b0, a0, b1, a1] } else { vec![a0, b0, a1, b1] };
        Some(Surface::BSpline(Box::new(BSplineSurface {
            deg_u: 1,
            deg_v: 1,
            knots_u: vec![0.0, 0.0, 1.0, 1.0],
            knots_v: vec![0.0, 0.0, 1.0, 1.0],
            nu: 2,
            nv: 2,
            ctrl,
            weights: None,
        })))
    };
    let name = FaceName::blend(feature, 0);
    let faces = vec![
        ToolFace { pts: outward(vec![a0, a1, b1, b0], cen), name: name.clone(), surface: surf },
        ToolFace { pts: outward(vec![e0, e1, a1, a0], cen), name: FaceName::side(feature, "t1"), surface: None },
        ToolFace { pts: outward(vec![e0, e1, b1, b0], cen), name: FaceName::side(feature, "t2"), surface: None },
        ToolFace { pts: outward(vec![e0, a0, b0], cen), name: FaceName::side(feature, "t3"), surface: None },
        ToolFace { pts: outward(vec![e1, a1, b1], cen), name: FaceName::side(feature, "t4"), surface: None },
    ];
    let tool = tool_body(&faces, tol)?;
    let hint = vec![b.face_id_str(f1), b.face_id_str(f2)];
    let (out, _) = apply_tool(b, &tool, Op::Cut, &name, hint, tol)?;
    if !ck_topo::check::check(&out, tol).is_empty() {
        return Err(BlendError::detail("blendResultInvalid", "the variable chamfer is not a valid solid"));
    }
    Ok(out)
}
