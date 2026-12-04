//! Mixed vertices: a 3-valent vertex of planar faces whose three edges are all selected for one
//! constant-radius fillet, two convex and one concave (the rim of a pocket where its inner corner
//! edge meets the top face).
//!
//! The rolling ball cannot touch all three faces at once there, so the blend is built in the order
//! in which the surfaces really depend on each other (and the answer no longer depends on the order
//! of the selection):
//!
//! 1. the concave edge is filleted first (a cylinder that fills the inner corner). Its blend face
//!    ends in the top face along a circular arc, tangent to the two rim edges;
//! 2. the two rim edges and that arc form one tangent chain of convex edges and are filleted
//!    together: the ball rolls along the rims, around the filled corner (a torus patch of major
//!    radius `2 r` about the axis of the corner cylinder) and along the other rim.
//!
//! This is the surface structure OCCT's `BRepFilletAPI_MakeFillet` produces (two cylinders, a torus,
//! the corner cylinder): volume agreement with it to the precision of the reference (corpus cases
//! `pocket_mixed_*` in tools/blend_corpus.mjs).
//!
//! Blend names keep the selection numbering: `B<k>` is the blend of pick `k`; the arcs, which no pick
//! asked for, are numbered after the picks.

use super::build::{blend_edges, find_edge, FilletProfile, Spec};
use super::BlendError;
use ck_geom::curve::Curve;
use ck_geom::surface::Surface;
use ck_geom::Vec3;
use ck_topo::body::{Body, EdgeId, FaceId, Role};

/// `Some(true)` for a concave straight edge between two planar faces, `Some(false)` for a convex one.
pub(super) fn line_edge_concave(b: &Body, e: EdgeId) -> Option<bool> {
    let ed = b.edge(e);
    if !matches!(ed.curve, Curve::Line { .. }) {
        return None;
    }
    let fs = b.edge_faces(e);
    if fs.len() != 2 || fs.iter().any(|&f| !matches!(b.face(f).surface, Surface::Plane { .. })) {
        return None;
    }
    let d = (b.vertex(ed.v1).p - b.vertex(ed.v0).p).normalize();
    let co = b.edge_coedges(e).into_iter().find(|&c| b.coedge_face(c) == fs[0])?;
    let tdir = if b.coedge(co).rev { -d } else { d };
    let s = b.planar_normal(fs[0]).cross(tdir).dot(b.planar_normal(fs[1]));
    if s.abs() < 1e-9 {
        return None;
    }
    Some(s > 0.0)
}

/// Fillet of `edges` (radius `r`) when the selection holds mixed vertices (see the module doc);
/// `None` when it does not (the caller uses the ordinary path).
pub fn fillet_mixed(b: &Body, edges: &[(String, String, Vec3)], radii: &[f64], feature: &str, tol: f64) -> Option<Result<Body, BlendError>> {
    let n = edges.len();
    let eids: Vec<EdgeId> = edges.iter().map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect::<Option<_>>()?;
    let lines: Vec<Option<bool>> = eids.iter().map(|&e| line_edge_concave(b, e)).collect();
    let all_lines = lines.iter().all(|c| c.is_some());
    let conc: Vec<bool> = if all_lines {
        lines.iter().map(|c| c.unwrap()).collect()
    } else {
        // curved outlines (a flank meeting a hub, arcs in the rim): see super::torus_corner
        if let Some(res) = super::torus_corner::fillet_mixed_curved(b, edges, radii, feature, tol) {
            return Some(res);
        }
        // curved edges elsewhere in the selection (the round foot of another boss) do not keep a straight foot corner
        // (concave-concave-convex, below) from the two-stage build: they only need a side, convex or concave
        eids.iter().zip(&lines).map(|(&e, c)| c.or_else(|| super::torus_corner::edge_concave(b, e))).collect::<Option<Vec<bool>>>()?
    };
    if !conc.iter().any(|&c| c) || conc.iter().all(|&c| c) {
        return None;
    }
    // mixed vertices: all three edges selected, two convex and one concave
    let mut wall = vec![false; n];
    let mut tops: Vec<(usize, FaceId)> = vec![]; // (concave pick, the face the two convex edges share)
    for v in b.vertex_ids() {
        let inc: Vec<EdgeId> = b.edge_ids().filter(|&e| b.edge(e).v0 == v || b.edge(e).v1 == v).collect();
        if inc.len() != 3 {
            continue;
        }
        let picks: Vec<usize> = (0..n).filter(|&i| inc.contains(&eids[i])).collect();
        if !all_lines || picks.len() != 3 || picks.iter().filter(|&&i| conc[i]).count() != 1 {
            continue;
        }
        let cv: Vec<usize> = picks.iter().copied().filter(|&i| !conc[i]).collect();
        let w = picks.iter().copied().find(|&i| conc[i])?;
        let (f0, f1) = (b.edge_faces(eids[cv[0]]), b.edge_faces(eids[cv[1]]));
        let common: Vec<FaceId> = f0.iter().copied().filter(|f| f1.contains(f)).collect();
        if common.len() != 1 {
            continue;
        }
        wall[w] = true;
        tops.push((w, common[0]));
    }
    // both kinds in one selection (a drafted shell's wall kink: outside, the corner edge concave between two convex foot
    // edges; inside, convex between two concave floor edges): the convex corner edge of each concave-concave-convex vertex is
    // rounded in the first stage too, its round cut by the floor it stands on, and the arc where it meets the floor joins the
    // floor rounds' chain in the second stage, as the concave corner's arc joins the foot rounds
    let mut end_planes: Vec<(Vec3, Vec3, Vec3)> = vec![];
    if !tops.is_empty() {
        for v in b.vertex_ids() {
            let inc: Vec<EdgeId> = b.edge_ids().filter(|&e| b.edge(e).v0 == v || b.edge(e).v1 == v).collect();
            if inc.len() != 3 {
                continue;
            }
            let picks: Vec<usize> = (0..n).filter(|&i| inc.contains(&eids[i])).collect();
            if !all_lines || picks.len() != 3 || picks.iter().filter(|&&i| conc[i]).count() != 2 {
                continue;
            }
            let Some(cx) = picks.iter().copied().find(|&i| !conc[i]) else { continue };
            let cc: Vec<usize> = picks.iter().copied().filter(|&i| conc[i]).collect();
            let (f0, f1) = (b.edge_faces(eids[cc[0]]), b.edge_faces(eids[cc[1]]));
            let common: Vec<FaceId> = f0.iter().copied().filter(|f| f1.contains(f)).collect();
            if common.len() != 1 || b.edge_faces(eids[cx]).contains(&common[0]) || wall[cx] {
                continue;
            }
            let Surface::Plane { frame } = &b.face(common[0]).surface else { continue };
            wall[cx] = true;
            tops.push((cx, common[0]));
            let _ = frame;
            end_planes.push((b.vertex(v).p, b.vertex(v).p, b.planar_normal(common[0])));
        }
    }
    if tops.is_empty() {
        // concave-concave-convex: the foot of a tower on a wall. The convex edge is filleted first (with every other
        // convex edge); its band ends on the wall W, and the wall edges of the tower plus that arc form a tangent chain
        // of concave edges that is filleted next (torus of major radius r_convex + r_concave round the band's end)
        for v in b.vertex_ids() {
            let inc: Vec<EdgeId> = b.edge_ids().filter(|&e| b.edge(e).v0 == v || b.edge(e).v1 == v).collect();
            if inc.len() != 3 {
                continue;
            }
            let picks: Vec<usize> = (0..n).filter(|&i| inc.contains(&eids[i])).collect();
            if picks.len() != 3 || picks.iter().filter(|&&i| conc[i]).count() != 2 || picks.iter().any(|&i| lines[i].is_none()) {
                continue;
            }
            let cx = picks.iter().copied().find(|&i| !conc[i])?;
            let cc: Vec<usize> = picks.iter().copied().filter(|&i| conc[i]).collect();
            let (f0, f1) = (b.edge_faces(eids[cc[0]]), b.edge_faces(eids[cc[1]]));
            let common: Vec<FaceId> = f0.iter().copied().filter(|f| f1.contains(f)).collect();
            if common.len() != 1 || b.edge_faces(eids[cx]).contains(&common[0]) {
                continue;
            }
            tops.push((cx, common[0]));
        }
        if tops.is_empty() {
            return None;
        }
        for i in 0..n {
            wall[i] = !conc[i];
        }
    }
    // a failure of the two-stage build is not final: the ordinary builder may still manage the selection
    // one radius for the concave edges of mixed vertices, one for everything else (the rim ball rolls round the
    // corner cylinder: torus of major radius r_wall + r_rim)
    let same = |v: Vec<f64>| v.first().copied().filter(|x| v.iter().all(|y| (y - x).abs() <= 1e-12 * (1.0 + x.abs())));
    let rw = same((0..n).filter(|&i| wall[i]).map(|i| radii[i]).collect())?;
    let rr = same((0..n).filter(|&i| !wall[i]).map(|i| radii[i]).collect())?;
    let mut out = match run_spec(b, edges, &wall, &tops, &end_planes, [Spec::Fillet(rw, FilletProfile::Circular), Spec::Fillet(rr, FilletProfile::Circular)], feature, tol) {
        Ok(x) => x,
        Err(e) => {
            super::diag::dbg_fail(&format!("mixed: staged build refused: {} {:?}", e.code, e.detail));
            return None;
        }
    };
    // overhang corners (four selected edges at one vertex, two collinear pairs flipping convex/concave): the two
    // stages above never see all four edges at once, so each of the corner's stripes ends in a planar step.
    // The corner patch replaces the zone about the vertex in the finished body, as in the ordinary path.
    for (i, oh) in super::overhang::detect(b, &eids, radii).iter().enumerate() {
        if !oh.patch_ok {
            return Some(Err(oh.refusal(None)));
        }
        match super::overhang::splice(&out, oh, feature, i, tol) {
            Ok(spliced) => out = spliced,
            Err(e) => {
                super::diag::dbg_fail(&format!("overhang patch at ({:.3},{:.3},{:.3}): {} {:?}", oh.v.x, oh.v.y, oh.v.z, e.code, e.detail));
                let why = e.detail.as_deref().map(|d| d.trim_start_matches("overhang corner: ")).unwrap_or(&e.code).to_string();
                return Some(Err(oh.refusal(Some(&why))));
            }
        }
    }
    Some(Ok(out))
}

pub(super) fn run(b: &Body, edges: &[(String, String, Vec3)], wall: &[bool], tops: &[(usize, FaceId)], r: [f64; 2], feature: &str, tol: f64) -> Result<Body, BlendError> {
    run_spec(b, edges, wall, tops, &[], [Spec::Fillet(r[0], FilletProfile::Circular), Spec::Fillet(r[1], FilletProfile::Circular)], feature, tol)
}

/// [`run`] with the spec of each stage given (fillets, or equal-distance chamfers: [`chamfer_mixed`]). `end_planes`: the ends
/// of convex first-stage edges that are cut by the face they stand on (`analytic::CONVEX_END_ON_PLANE`).
#[allow(clippy::too_many_arguments)]
pub(super) fn run_spec(b: &Body, edges: &[(String, String, Vec3)], wall: &[bool], tops: &[(usize, FaceId)], end_planes: &[(Vec3, Vec3, Vec3)], specs: [Spec; 2], feature: &str, tol: f64) -> Result<Body, BlendError> {
    let n = edges.len();
    let chamfer = matches!(specs[0], Spec::Chamfer(..));
    let (spec_a, spec_b) = (specs[0], specs[1]);
    // stage A: the concave edges of mixed vertices
    let a_idx: Vec<usize> = (0..n).filter(|&i| wall[i]).collect();
    let pre = format!("{feature}_a");
    let sel_a: Vec<(String, String, Vec3)> = a_idx.iter().map(|&i| edges[i].clone()).collect();
    let prev_planes = super::analytic::CONVEX_END_ON_PLANE.with(|c| std::mem::replace(&mut *c.borrow_mut(), end_planes.to_vec()));
    let body1 = blend_edges(b, &sel_a, spec_a, &pre, tol);
    super::analytic::CONVEX_END_ON_PLANE.with(|c| *c.borrow_mut() = prev_planes);
    let body1 = body1?;
    // stage B: everything else, plus the arc where the corner cylinder meets the top face
    let mut b_idx: Vec<usize> = (0..n).filter(|&i| !wall[i]).collect();
    let mut sel_b: Vec<(String, String, Vec3)> = b_idx.iter().map(|&i| edges[i].clone()).collect();
    let mut next = n;
    for &(w, top) in tops {
        let top_name = b.face_id_str(top);
        let pos = a_idx.iter().position(|&i| i == w).unwrap();
        let blend_name = ck_topo::body::FaceName::blend(&pre, pos as u32).id();
        let (Some(ft), Some(fbl)) = (body1.find_face(&top_name), body1.find_face(&blend_name)) else {
            return Err(BlendError::detail("blendFailed", &format!("mixed: no face {top_name} or {blend_name} after the first stage")));
        };
        let arc = body1.edge_ids().find(|&e| {
            let fs = body1.edge_faces(e);
            fs.len() == 2 && fs.contains(&ft) && fs.contains(&fbl)
        });
        let Some(arc) = arc else { return Err(BlendError::detail("blendFailed", &format!("mixed: {blend_name} does not meet {top_name} after the first stage"))) };
        let ed = body1.edge(arc);
        let at = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
        sel_b.push((top_name, blend_name, at));
        b_idx.push(next);
        next += 1;
    }
    // (the strip of a chamfer ends on the top face in a straight line that is not tangent to the edges it meets: the
    // chamfers of that chain run as an ordinary selection, their joints mitred)
    let arcs_free = !chamfer && sel_b[sel_b.len() - tops.len()..].iter().any(|(fa, fb, at)| find_edge(&body1, fa, fb, *at).is_some_and(|e| super::freeform::needs_freeform(&body1, e)));
    let mut out = if chamfer {
        blend_edges(&body1, &sel_b, spec_b, feature, tol)?
    } else if arcs_free {
        // the arcs are not circles (the corner round's axis leans off the face's normal, a drafted wall: its foot on the face is
        // an ellipse) and take the free-form builder, which does not take a branching selection: the other picks first, their
        // tools stopping flush where the arcs go on from them tangentially, then the arcs, each ending flush in its own end
        // sections, where the rounds on either side ended
        staged_arcs(&body1, &sel_b, tops.len(), spec_b, feature, tol)?
    } else {
        super::build::blend_edges_tangent_chain(&body1, &sel_b, spec_b, feature, tol)?
    };
    // blend names follow the selection: stage A's `B<j>` is pick `a_idx[j]`, stage B's `B<j>` is `b_idx[j]`
    // (a face past the selection, made by the tangent chain, takes a fresh index after all picks)
    let mut spare = next as u32;
    let mut renames: Vec<(usize, u32)> = vec![];
    for f in out.face_ids() {
        let nm = &out.face(f).name;
        let (list, is_a) = match nm.role {
            Role::Blend(_) if nm.feature == pre => (&a_idx, true),
            Role::Blend(_) if nm.feature == feature => (&b_idx, false),
            _ => continue,
        };
        let Role::Blend(k) = nm.role else { continue };
        let _ = is_a;
        renames.push((f.idx(), list.get(k as usize).map_or_else(|| { spare += 1; spare - 1 }, |&i| i as u32)));
    }
    for (fi, k) in renames {
        out.faces[fi].name.feature = feature.to_string();
        out.faces[fi].name.role = Role::Blend(k);
    }
    Ok(out)
}

/// Stage B of [`run_spec`] in two passes: `sel[..sel.len() - arcs]` (the picks) with their tangent ends flush, then the last
/// `arcs` picks (the arcs) with flush section ends. Blend faces `B<j>` keep the numbering of `sel`.
fn staged_arcs(b: &Body, sel: &[(String, String, Vec3)], arcs: usize, spec: Spec, feature: &str, tol: f64) -> Result<Body, BlendError> {
    let k = sel.len() - arcs;
    // the arcs' ends, each with the plane the straight round that goes on from it there is cut by (through the corner round's
    // spring line on the wall, square to the wall, `ends::spring_line_end`): the arc's tool runs on to the same plane
    let picks: Vec<EdgeId> = sel[..k].iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect();
    let mut arc_ends: Vec<(Vec3, Option<(Vec3, Vec3)>)> = vec![];
    for e in sel[k..].iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)) {
        for v in [b.edge(e).v0, b.edge(e).v1] {
            let pv = b.vertex(v).p;
            let cut = picks.iter().find_map(|&x| {
                let ex = b.edge(x);
                let other = if ex.v0 == v { ex.v1 } else if ex.v1 == v { ex.v0 } else { return None };
                let od = (pv - b.vertex(other).p).normalize();
                super::ends::spring_line_end(b, v, &b.edge_faces(x), od).map(|n| (pv, -n))
            });
            arc_ends.push((pv, cut));
        }
    }
    let first = format!("{feature}_b");
    let second = format!("{feature}_c");
    let body2 = if k > 0 { super::build::blend_edges_tangent_chain(b, &sel[..k], spec, &first, tol)? } else { b.clone() };
    // (where the cut ends do not close into a valid solid, the arcs' tools end flush in their own end sections instead: a sliver
    // of the straight round's cut face may then stay between the two, but the result is valid)
    let flush: Vec<(Vec3, Option<(Vec3, Vec3)>)> = arc_ends.iter().map(|(p, _)| (*p, None)).collect();
    let prev = super::freeform::FLUSH_SECTION_ENDS.with(|c| std::mem::replace(&mut *c.borrow_mut(), arc_ends));
    let mut body3 = blend_edges(&body2, &sel[k..], spec, &second, tol);
    if body3.is_err() {
        super::freeform::FLUSH_SECTION_ENDS.with(|c| *c.borrow_mut() = flush);
        body3 = blend_edges(&body2, &sel[k..], spec, &second, tol);
    }
    super::freeform::FLUSH_SECTION_ENDS.with(|c| *c.borrow_mut() = prev);
    let mut out = body3?;
    for fi in 0..out.faces.len() {
        let nm = &out.faces[fi].name;
        let off = if nm.feature == first {
            0
        } else if nm.feature == second {
            k as u32
        } else {
            continue;
        };
        let role = match &nm.role {
            Role::Blend(j) => Role::Blend(j + off),
            r => r.clone(),
        };
        out.faces[fi].name.feature = feature.to_string();
        out.faces[fi].name.role = role;
    }
    Ok(out)
}

/// Equal-distance chamfer of a selection that holds a foot vertex (concave-concave-convex, all three edges picked: the foot of a
/// tower on a wall, the corner under an overhang). Chamfered one edge after the other the result depends on the pick order
/// (the strips of the concave pair stop in planar steps or leave tool faces, in most orders), so it is built in the order the
/// surfaces depend on each other, as the fillet is: the convex edges first (each strip ends on the wall in a straight edge), then
/// the concave edges together with those end edges as one selection, the chamfers of that chain mitred at their joints.
/// Overhang corners of the selection are spliced in afterwards, as for a fillet. `None` when the selection has no such vertex
/// or the staged build does not close (the caller then builds the selection in one pass).
pub fn chamfer_mixed(b: &Body, edges: &[(String, String, Vec3)], d: f64, feature: &str, tol: f64) -> Option<Result<Body, BlendError>> {
    let n = edges.len();
    let eids: Vec<EdgeId> = edges.iter().map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect::<Option<_>>()?;
    let conc: Vec<bool> = eids.iter().map(|&e| line_edge_concave(b, e)).collect::<Option<_>>()?;
    if !conc.iter().any(|&c| c) || conc.iter().all(|&c| c) {
        return None;
    }
    let mut tops: Vec<(usize, FaceId)> = vec![];
    for v in b.vertex_ids() {
        let inc: Vec<EdgeId> = b.edge_ids().filter(|&e| b.edge(e).v0 == v || b.edge(e).v1 == v).collect();
        if inc.len() != 3 {
            continue;
        }
        let picks: Vec<usize> = (0..n).filter(|&i| inc.contains(&eids[i])).collect();
        if picks.len() != 3 || picks.iter().filter(|&&i| conc[i]).count() != 2 {
            continue;
        }
        let cx = picks.iter().copied().find(|&i| !conc[i])?;
        let cc: Vec<usize> = picks.iter().copied().filter(|&i| conc[i]).collect();
        let (f0, f1) = (b.edge_faces(eids[cc[0]]), b.edge_faces(eids[cc[1]]));
        let common: Vec<FaceId> = f0.iter().copied().filter(|f| f1.contains(f)).collect();
        if common.len() != 1 || b.edge_faces(eids[cx]).contains(&common[0]) {
            continue;
        }
        tops.push((cx, common[0]));
    }
    if tops.is_empty() {
        return None;
    }
    let wall: Vec<bool> = conc.iter().map(|&c| !c).collect();
    let spec = Spec::Chamfer(d, super::model::ChamferLeg::Dist(d));
    let mut out = run_spec(b, edges, &wall, &tops, &[], [spec, spec], feature, tol).ok()?;
    let mut ohs = super::overhang::detect(b, &eids, &vec![d; n]);
    for (i, oh) in ohs.iter_mut().enumerate() {
        oh.chamfer = true;
        if !oh.patch_ok {
            return Some(Err(oh.refusal(None)));
        }
        match super::overhang::splice(&out, oh, feature, i, tol) {
            Ok(spliced) => out = spliced,
            Err(_) => return None,
        }
    }
    Some(Ok(out))
}

/// A finished equal-distance chamfer of a selection with corners (an overhang corner, or a convex and a concave pick meeting at a
/// vertex) is checked for what the validators cannot see: a face of the tool left in the part (`<feature>.S.*`: a flap or ledge
/// where two strips were cut apart), or an overhang corner whose patch is missing. Such a body is refused (`blendCorner`) with
/// the vertex, the reason and a hint, never returned.
pub(super) fn guard_corners(b: &Body, edges: &[(String, String, Vec3)], d: f64, out: &Body, feature: &str) -> Result<(), BlendError> {
    let Some(eids) = edges.iter().map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect::<Option<Vec<EdgeId>>>() else { return Ok(()) };
    let ohs = super::overhang::detect(b, &eids, &vec![d; eids.len()]);
    // vertices where a selected convex and a selected concave straight edge meet
    let conc: Vec<Option<bool>> = eids.iter().map(|&e| line_edge_concave(b, e)).collect();
    let mut corners: Vec<Vec3> = ohs.iter().map(|c| c.v).collect();
    for i in 0..eids.len() {
        for j in i + 1..eids.len() {
            if let (Some(x), Some(y)) = (conc[i], conc[j]) {
                if x != y {
                    let (ei, ej) = (b.edge(eids[i]), b.edge(eids[j]));
                    for v in [ei.v0, ei.v1] {
                        if v == ej.v0 || v == ej.v1 {
                            corners.push(b.vertex(v).p);
                        }
                    }
                }
            }
        }
    }
    if corners.is_empty() {
        return Ok(());
    }
    let prefix = format!("{feature}.S.");
    let tool: Vec<FaceId> = out.face_ids().filter(|&f| out.face_id_str(f).starts_with(&prefix)).collect();
    let patches = out.face_ids().filter(|&f| out.face_id_str(f).starts_with(&format!("{feature}.P"))).count();
    let missing = patches < ohs.len();
    if tool.is_empty() && !missing {
        return Ok(());
    }
    // the corner nearest to the leftover face (or the first corner when only a patch is missing)
    let at = |p: Vec3| corners.iter().copied().fold(None::<(f64, Vec3)>, |m, c| if m.map_or(true, |(dm, _)| p.dist(c) < dm) { Some((p.dist(c), c)) } else { m });
    let probe = tool.first().and_then(|&f| out.face_edges(f).first().map(|&e| out.vertex(out.edge(e).v0).p));
    let v = probe.and_then(at).map(|(_, c)| c).unwrap_or(corners[0]);
    let why = if tool.is_empty() { "the corner patch is missing" } else { "a face of the cutting tool is left in the part there (a planar flap where two strips were cut apart)" };
    Err(BlendError {
        detail: Some(format!(
            "the chamfers meeting at ({:.3}, {:.3}, {:.3}), where a convex and a concave edge meet and not every edge of the corner is picked, do not close into a clean corner: {why}",
            v.x, v.y, v.z
        )),
        params: vec![(
            "hint".into(),
            "pick all the edges at that vertex (all three, or all four at an overhang corner), chamfer the convex and the concave edges in separate features, or leave the edges at this vertex out of the selection".into(),
        )],
        ..BlendError::code("blendCorner")
    })
}
