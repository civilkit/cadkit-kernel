//! Deleting faces of a convex polytope of planar faces: the faces left run on until they meet, which for planes is the
//! polytope of the remaining face planes. Used by `deleteFace` heal when the gap is bordered by runs of faces that the
//! pairwise gluing cannot take (a box with every edge round deleted, a cube corner with three rounds and a ball).
//!
//! Half-space polytope enumeration (every three planes' intersection inside all half-spaces, faces ordered about their
//! centre) is lifted from cadrs `native/convex_chamfer.rs`, the same adaptation as `blend/polytope.rs`.
//!
//! Adapted from cadrs 0.2.10 (a257230), crates/cadrs_kernel/src/native/convex_chamfer.rs.
//! Copyright (c) 2026 Rouan van der Ende. MIT OR Apache-2.0 (used here under MIT).
//! Changes: nalgebra replaced by ck-core/ck-geom types, bodies built with `blend::vertex::polyhedron`; the reading of the
//! surviving faces and the containment checks are new.

use crate::blend::vertex::polyhedron;
use ck_geom::surface::Surface;
use ck_geom::{frame_from, Vec3};
use ck_topo::body::{Body, FaceId, FaceName};

struct Poly {
    verts: Vec<Vec3>,
    faces: Vec<Vec<usize>>,
}

/// The polytope `{ x : n_i . x <= d_i }`, or `None` when it is empty or flat. `scale` is the size of the part.
fn polytope(halves: &[(Vec3, f64)], scale: f64) -> Option<Poly> {
    let inside = 1e-9 * scale;
    let merge = 1e-8 * scale;
    let mut verts: Vec<Vec3> = vec![];
    let m = halves.len();
    for i in 0..m {
        for j in i + 1..m {
            for k in j + 1..m {
                let Some(p) = crate::intersect::solve3([halves[i].0, halves[j].0, halves[k].0], [halves[i].1, halves[j].1, halves[k].1]) else {
                    continue;
                };
                if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
                    continue;
                }
                if halves.iter().any(|(n, d)| n.dot(p) > d + inside) {
                    continue;
                }
                if verts.iter().any(|q| q.dist(p) < merge) {
                    continue;
                }
                verts.push(p);
            }
        }
    }
    if verts.len() < 4 {
        return None;
    }
    let mut faces = vec![];
    for (n, d) in halves {
        let mut ids: Vec<usize> = (0..verts.len()).filter(|&v| (n.dot(verts[v]) - d).abs() <= merge).collect();
        if ids.len() < 3 {
            // no face: the plane misses the polytope (no vertex) or touches it in a point or an edge
            faces.push(ids);
            continue;
        }
        let c = ids.iter().fold(Vec3::ZERO, |a, &v| a + verts[v]) / ids.len() as f64;
        let fr = frame_from(c, *n, verts[ids[0]] - c);
        ids.sort_by(|&a, &b| {
            let (pa, pb) = (verts[a] - c, verts[b] - c);
            let ang = |p: Vec3| p.dot(fr.y).atan2(p.dot(fr.x));
            ang(pa).total_cmp(&ang(pb))
        });
        faces.push(ids);
    }
    Some(Poly { verts, faces })
}


/// `src` with `del` removed and the planar faces left run on until they meet, or `None` when the surviving faces are not all
/// planes of one convex polytope that holds the whole of `src` (then the caller refuses). The result keeps the faces' names.
pub fn close_convex(src: &Body, del: &[FaceId]) -> Option<Body> {
    if src.num_lumps() != 1 {
        return None;
    }
    let (lo, hi) = src.bbox();
    let scale = (hi - lo).len().max(1e-9);
    let mut keep: Vec<(Vec3, f64, FaceName)> = vec![];
    for f in src.face_ids() {
        if del.contains(&f) {
            continue;
        }
        let face = src.face(f);
        if !matches!(face.surface, Surface::Plane { .. }) || face.loops.len() != 1 {
            return None;
        }
        let n = src.planar_normal(f);
        let c0 = *src.lp(face.loops[0]).coedges.first()?;
        let p = src.vertex(src.coedge_start(c0)).p;
        keep.push((n, n.dot(p), face.name.clone()));
    }
    if keep.len() < 4 {
        return None;
    }
    let halves: Vec<(Vec3, f64)> = keep.iter().map(|(n, d, _)| (*n, *d)).collect();
    let poly = polytope(&halves, scale)?;
    // every surviving plane keeps a face, and none of the old body lies outside the planes (a non-convex body is refused)
    if poly.faces.iter().any(|f| f.len() < 3) {
        return None;
    }
    for v in src.vertex_ids() {
        let p = src.vertex(v).p;
        if halves.iter().any(|(n, d)| n.dot(p) > d + 1e-7 * scale) {
            return None;
        }
    }
    let mut polys = vec![];
    for (i, ids) in poly.faces.iter().enumerate() {
        polys.push((ids.iter().map(|&v| poly.verts[v]).collect::<Vec<_>>(), keep[i].2.clone()));
    }
    Some(polyhedron(&polys))
}

/// Does the draft turn an edge of `body` over? `after[k]` is the outward normal of face `ids[k]` after the draft (a kept
/// face keeps its own). An edge between faces f and g keeps its turn (convex stays convex, reflex stays reflex) exactly when
/// `n_f' x n_g'` points the way `n_f x n_g` did. A convex edge that turns reflex (a wall drafted past a kept slanted face it
/// meets, its hinge on that face's plane) makes the true draft non-convex there, so the half-space intersection of the planes
/// would cut away material on both sides of the edge; a reflex edge that turns convex makes a union of convex pieces add
/// material. Tangent edges (the faces' normals within 1e-9 of each other) say nothing. `None` when an edge does not have two
/// faces among `ids`.
fn turns_reflex(body: &Body, ids: &[FaceId], after: &[Vec3]) -> Option<bool> {
    for e in body.edge_ids() {
        let fs = body.edge_faces(e);
        if fs.len() != 2 {
            return None;
        }
        let (i, j) = (ids.iter().position(|&x| x == fs[0])?, ids.iter().position(|&x| x == fs[1])?);
        let c0 = body.planar_normal(fs[0]).cross(body.planar_normal(fs[1]));
        let c1 = after[i].cross(after[j]);
        if c0.len() > 1e-9 && c0.dot(c1) < 0.0 {
            return Some(true);
        }
    }
    Some(false)
}

/// A convex polytope of planar faces drafted past the angle at which its faces close over each other (`draft` with
/// `closing: true`): the solid is what lies under all the drafted planes and the planes left alone, so a face that is
/// consumed (the top of a box whose long sides meet below it) has no face in the result. `None` when a face is not a
/// plane, the body is not convex, an edge turns over (the true draft is then not convex: see `turns_reflex`), or no face
/// is left over to bound the result.
pub fn draft_convex(body: &Body, neutral: Vec3, dir: Vec3, faces: &[FaceId], angle: f64) -> Option<Body> {
    draft_convex_with(body, neutral, dir, faces, angle).map(|(b, _)| b)
}

/// [`draft_convex`] when the drafted planes close EXACTLY over the faces they take away: every face left without an area
/// still touches the result in a point or a line (the top of a box drafted until it is a ridge or an apex), so no material of
/// the body is lost that any smaller angle keeps; the result is the limit of the drafts that build. `None` when a face is
/// consumed (its plane no longer touches the result), or as [`draft_convex`].
pub fn draft_convex_exact(body: &Body, neutral: Vec3, dir: Vec3, faces: &[FaceId], angle: f64) -> Option<Body> {
    draft_convex_with(body, neutral, dir, faces, angle).and_then(|(b, touch)| touch.then_some(b))
}

fn draft_convex_with(body: &Body, neutral: Vec3, dir: Vec3, faces: &[FaceId], angle: f64) -> Option<(Body, bool)> {
    if body.num_lumps() != 1 {
        return None;
    }
    let d = dir.normalize();
    let (lo, hi) = body.bbox();
    let scale = (hi - lo).len().max(1e-9);
    let mut keep: Vec<(Vec3, f64, FaceName)> = vec![];
    for f in body.face_ids() {
        let face = body.face(f);
        let Surface::Plane { frame } = &face.surface else { return None };
        if face.loops.len() != 1 {
            return None;
        }
        let old = body.planar_normal(f);
        if faces.contains(&f) {
            let Ok(Surface::Plane { frame: nf }) = crate::draft::draft_plane(frame, face.sense, d, neutral, angle) else { return None };
            let n = if nf.z.dot(old) < 0.0 { nf.z * -1.0 } else { nf.z };
            keep.push((n, n.dot(nf.o), face.name.clone()));
        } else {
            let c0 = *body.lp(face.loops[0]).coedges.first()?;
            let p = body.vertex(body.coedge_start(c0)).p;
            keep.push((old, old.dot(p), face.name.clone()));
        }
    }
    // the body must itself be convex: every vertex inside the planes it had
    for v in body.vertex_ids() {
        let p = body.vertex(v).p;
        for f in body.face_ids() {
            let n = body.planar_normal(f);
            let c0 = *body.lp(body.face(f).loops[0]).coedges.first()?;
            if n.dot(p) > n.dot(body.vertex(body.coedge_start(c0)).p) + 1e-7 * scale {
                return None;
            }
        }
    }
    // and so must the true draft: no edge may turn over (`keep` is in face order)
    let ids: Vec<FaceId> = body.face_ids().collect();
    let after: Vec<Vec3> = keep.iter().map(|(n, _, _)| *n).collect();
    if turns_reflex(body, &ids, &after)? {
        return None;
    }
    let halves: Vec<(Vec3, f64)> = keep.iter().map(|(n, d, _)| (*n, *d)).collect();
    let poly = polytope(&halves, scale)?;
    let polys: Vec<_> = poly.faces.iter().enumerate().filter(|(_, ids)| ids.len() >= 3).map(|(i, ids)| (ids.iter().map(|&v| poly.verts[v]).collect::<Vec<_>>(), keep[i].2.clone())).collect();
    // a plane without a face still touches the polytope (a vertex or an edge on it): it closed exactly
    let touch = poly.faces.iter().all(|ids| !ids.is_empty());
    (polys.len() >= 4).then(|| (polyhedron(&polys), touch))
}

/// A body of planar faces that is not convex (an L or a T prism) drafted past the angle at which its faces close over
/// each other: the body is the union of the convex pieces that each choice of one face at every concave edge bounds (the
/// L is its two arms), and each piece is drafted as [`draft_convex`] drafts a convex body, the faces of the body keeping
/// their drafted planes in every piece; the result is the union of the drafted pieces. Taken only when the undrafted
/// pieces' union has the body's own volume (they cover it exactly), with at most four concave edges. `None` otherwise.
pub fn draft_planar_union(body: &Body, neutral: Vec3, dir: Vec3, faces: &[FaceId], angle: f64, tol: f64) -> Option<Body> {
    if body.num_lumps() != 1 {
        return None;
    }
    let d = dir.normalize();
    let (lo, hi) = body.bbox();
    let scale = (hi - lo).len().max(1e-9);
    let ids: Vec<FaceId> = body.face_ids().collect();
    // each face's plane before and after the draft (outward normal, offset)
    let mut before: Vec<(Vec3, f64)> = vec![];
    let mut after: Vec<(Vec3, f64)> = vec![];
    for &f in &ids {
        let face = body.face(f);
        let Surface::Plane { frame } = &face.surface else { return None };
        if face.loops.len() != 1 {
            return None;
        }
        let old = body.planar_normal(f);
        let c0 = *body.lp(face.loops[0]).coedges.first()?;
        let p = body.vertex(body.coedge_start(c0)).p;
        before.push((old, old.dot(p)));
        if faces.contains(&f) {
            let Ok(Surface::Plane { frame: nf }) = crate::draft::draft_plane(frame, face.sense, d, neutral, angle) else { return None };
            let n = if nf.z.dot(old) < 0.0 { nf.z * -1.0 } else { nf.z };
            after.push((n, n.dot(nf.o)));
        } else {
            after.push((old, old.dot(p)));
        }
    }
    // concave edges: along the edge (as face i's loop runs it, face i on its left), the other face's outward normal
    // points into face i
    let mut concave: Vec<(usize, usize)> = vec![];
    for e in body.edge_ids() {
        let fs = body.edge_faces(e);
        if fs.len() != 2 {
            return None;
        }
        let (i, j) = (ids.iter().position(|&x| x == fs[0])?, ids.iter().position(|&x| x == fs[1])?);
        let c = *body.edge_coedges(e).iter().find(|&&c| body.coedge_face(c) == fs[0])?;
        let ed = body.edge(e);
        let t = ed.curve.tangent(0.5 * (ed.t0 + ed.t1)).normalize();
        let t = if body.coedge(c).rev { t * -1.0 } else { t };
        let into_i = before[i].0.cross(t);
        if before[j].0.dot(into_i) > 1e-9 && !concave.contains(&(i.min(j), i.max(j))) {
            concave.push((i.min(j), i.max(j)));
        }
    }
    if concave.is_empty() || concave.len() > 4 {
        return None;
    }
    // every piece is drafted as a convex polytope: an edge that turns over makes the pieces wrong (see `turns_reflex`)
    let after_n: Vec<Vec3> = after.iter().map(|(n, _)| *n).collect();
    if turns_reflex(body, &ids, &after_n)? {
        return None;
    }
    let pieces = |planes: &[(Vec3, f64)]| -> Option<Vec<Body>> {
        let mut out: Vec<Body> = vec![];
        for mask in 0..(1usize << concave.len()) {
            let dropped: Vec<usize> = concave.iter().enumerate().map(|(k, &(a, b))| if (mask >> k) & 1 == 0 { a } else { b }).collect();
            let keep: Vec<usize> = (0..planes.len()).filter(|i| !dropped.contains(i)).collect();
            let halves: Vec<(Vec3, f64)> = keep.iter().map(|&i| planes[i]).collect();
            let Some(poly) = polytope(&halves, scale) else { continue };
            let polys: Vec<_> = poly
                .faces
                .iter()
                .enumerate()
                .filter(|(_, v)| v.len() >= 3)
                .map(|(k, v)| (v.iter().map(|&x| poly.verts[x]).collect::<Vec<_>>(), body.face(ids[keep[k]]).name.clone()))
                .collect();
            if polys.len() >= 4 {
                out.push(polyhedron(&polys));
            }
        }
        (!out.is_empty()).then_some(out)
    };
    let union = |bs: Vec<Body>| -> Option<Body> {
        let mut it = bs.into_iter();
        let mut acc = it.next()?;
        for b in it {
            acc = crate::boolean::boolean(&acc, &b, crate::boolean::Op::Union, tol).ok()?.body;
        }
        Some(acc)
    };
    // the pieces must cover the body exactly before the draft
    let whole = union(pieces(&before)?)?;
    let (v0, v1) = (ck_topo::mass::mass_props(body).volume, ck_topo::mass::mass_props(&whole).volume);
    if (v0 - v1).abs() > 1e-9 * v0.abs() || whole.num_lumps() != 1 {
        return None;
    }
    let out = union(pieces(&after)?)?;
    (out.num_lumps() == 1 && ck_topo::mass::mass_props(&out).volume > 0.0).then_some(out)
}
