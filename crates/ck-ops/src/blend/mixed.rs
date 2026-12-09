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
    if let Some(out) = towers_apart(b, edges, &eids, radii, feature, tol) {
        return Some(Ok(out));
    }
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
    // (the tower path below: its convex rounds end square at the foot, not on the wall, so the arcs stage B finds are not where a
    // round meets the wall, and the exact joints with them are not tried)
    let tower = tops.is_empty();
    let mut tower_planes: Vec<(Vec3, Vec3, Vec3)> = vec![];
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
            // (the convex round's foot on a wall that is not square to it is an ellipse: the wall chain is built whole, its
            // convex rounds cut by the wall, below)
            if b.edge_faces(eids[cx]).len() == 2 && is_line_dir_off_normal(b, eids[cx], common[0]) {
                tower_planes.push((b.vertex(v).p, b.vertex(v).p, b.planar_normal(common[0])));
            }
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
    let specs = [Spec::Fillet(rw, FilletProfile::Circular), Spec::Fillet(rr, FilletProfile::Circular)];
    // tower feet on walls not square to their convex edges (drafted): the convex rounds cut by the wall and the wall chain
    // built whole ([`whole_chain_stage`]); where that does not build, the staged build of before
    let mut res = None;
    if tower && !tower_planes.is_empty() {
        let prev = WHOLE_CHAIN.with(|c| c.replace(2));
        let r = run_spec(b, edges, &wall, &tops, &tower_planes, specs, false, feature, tol);
        WHOLE_CHAIN.with(|c| c.set(prev));
        match r {
            Ok(x) => res = Some(Ok(x)),
            Err(e) => super::diag::dbg_fail(&format!("mixed: the tower feet's wall chain did not build whole: {} {:?}", e.code, e.detail)),
        }
    }
    let res = res.unwrap_or_else(|| {
        let prev = WHOLE_CHAIN.with(|c| c.replace(if tower { 0 } else { 1 }));
        let r = run_spec(b, edges, &wall, &tops, &end_planes, specs, !tower, feature, tol);
        WHOLE_CHAIN.with(|c| c.set(prev));
        r
    });
    let mut out = match res {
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

thread_local! {
    /// Set while [`towers_apart`] builds part of a selection (it does not split again).
    static APART: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// Drafted tower feet that share no vertex with the rest of the selection (a bracket standing on a drafted wall, picked with the
/// other edges of the feature): each such group of picks is built first on its own ([`fillet_mixed`], where its wall chain
/// is built whole), then the rest of the selection ([`fillet_mixed`], else the ordinary builder). `None` when the selection
/// has no such group besides other picks, the radii differ, or a step fails (the caller goes on as before).
fn towers_apart(b: &Body, edges: &[(String, String, Vec3)], eids: &[EdgeId], radii: &[f64], feature: &str, tol: f64) -> Option<Body> {
    let n = edges.len();
    if APART.with(|c| c.get()) || n < 4 || radii.iter().any(|&r| (r - radii[0]).abs() > 1e-12 * (1.0 + r.abs())) {
        return None;
    }
    // groups of picks joined by shared vertices
    let ends = |i: usize| [b.edge(eids[i]).v0, b.edge(eids[i]).v1];
    let mut group: Vec<usize> = (0..n).collect();
    fn root(g: &mut [usize], i: usize) -> usize {
        let mut r = i;
        while g[r] != r {
            r = g[r];
        }
        g[i] = r;
        r
    }
    for i in 0..n {
        for j in 0..i {
            if ends(i).iter().any(|v| ends(j).contains(v)) {
                let (ri, rj) = (root(&mut group, i), root(&mut group, j));
                group[ri] = rj;
            }
        }
    }
    let roots: Vec<usize> = (0..n).map(|i| root(&mut group, i)).collect();
    let mut comps: Vec<Vec<usize>> = vec![];
    for i in 0..n {
        match comps.iter_mut().find(|c| roots[c[0]] == roots[i]) {
            Some(c) => c.push(i),
            None => comps.push(vec![i]),
        }
    }
    // a tower group: straight edges between planes only, with a concave-concave-convex vertex on a wall the convex edge
    // leans on (not square to it)
    let tower = |c: &[usize]| -> bool {
        let conc: Vec<Option<bool>> = c.iter().map(|&i| line_edge_concave(b, eids[i])).collect();
        if conc.iter().any(|x| x.is_none()) {
            return false;
        }
        c.iter().any(|&i| {
            conc[c.iter().position(|&k| k == i).unwrap()] == Some(false)
                && ends(i).iter().any(|&v| {
                    let inc: Vec<EdgeId> = b.edge_ids().filter(|&e| b.edge(e).v0 == v || b.edge(e).v1 == v).collect();
                    let picks: Vec<usize> = c.iter().copied().filter(|&k| inc.contains(&eids[k])).collect();
                    if inc.len() != 3 || picks.len() != 3 {
                        return false;
                    }
                    let cc: Vec<usize> = picks.iter().copied().filter(|&k| k != i).collect();
                    if cc.iter().any(|&k| line_edge_concave(b, eids[k]) != Some(true)) {
                        return false;
                    }
                    let (f0, f1) = (b.edge_faces(eids[cc[0]]), b.edge_faces(eids[cc[1]]));
                    let common: Vec<FaceId> = f0.iter().copied().filter(|f| f1.contains(f)).collect();
                    common.len() == 1 && !b.edge_faces(eids[i]).contains(&common[0]) && is_line_dir_off_normal(b, eids[i], common[0])
                })
        })
    };
    let towers: Vec<usize> = (0..comps.len()).filter(|&k| tower(&comps[k])).collect();
    if towers.is_empty() || towers.len() == comps.len() {
        return None;
    }
    let prev = APART.with(|c| c.replace(true));
    let out = (|| -> Option<Body> {
        let mut cur = b.clone();
        let mut done: Vec<usize> = vec![];
        // (where no group builds by its two-stage build, the selection goes on as before; where some do, a group whose own
        // fails is still built on its own, by the ordinary builder: with the rest, that builder left an edge of it 5e-3 off
        // its faces on the sample part; a group that fails that too stays with the rest)
        let mut t = 0;
        let mut failed: Vec<usize> = vec![];
        for &k in &towers {
            let sel: Vec<(String, String, Vec3)> = comps[k].iter().map(|&i| edges[i].clone()).collect();
            let tmp = format!("{feature}_t{t}");
            match fillet_mixed(&cur, &sel, &vec![radii[0]; sel.len()], &tmp, tol) {
                Some(Ok(x)) => cur = x,
                other => {
                    super::diag::dbg_fail(&format!("mixed: tower group {k} on its own: {:?}", other.map(|r| r.err().map(|e| (e.code, e.detail)))));
                    failed.push(k);
                    continue;
                }
            }
            relabel_group(&mut cur, &tmp, feature, &comps[k], n, t);
            done.extend(&comps[k]);
            t += 1;
        }
        if t == 0 {
            return None;
        }
        for k in failed {
            let sel: Vec<(String, String, Vec3)> = comps[k].iter().map(|&i| edges[i].clone()).collect();
            let tmp = format!("{feature}_t{t}");
            match blend_edges(&cur, &sel, Spec::Fillet(radii[0], FilletProfile::Circular), &tmp, tol) {
                Ok(x) => cur = x,
                Err(e) => {
                    super::diag::dbg_fail(&format!("mixed: tower group {k} by the ordinary builder: {} {:?}", e.code, e.detail));
                    continue;
                }
            }
            relabel_group(&mut cur, &tmp, feature, &comps[k], n, t);
            done.extend(&comps[k]);
            t += 1;
        }
        let rest: Vec<usize> = (0..n).filter(|i| !done.contains(i)).collect();
        let sel: Vec<(String, String, Vec3)> = rest.iter().map(|&i| edges[i].clone()).collect();
        let tmp = format!("{feature}_r");
        let r = match fillet_mixed(&cur, &sel, &vec![radii[0]; sel.len()], &tmp, tol) {
            Some(r) => r,
            None => blend_edges(&cur, &sel, Spec::Fillet(radii[0], FilletProfile::Circular), &tmp, tol),
        };
        match r {
            Ok(x) => cur = x,
            Err(e) => {
                super::diag::dbg_fail(&format!("mixed: the picks besides the tower groups: {} {:?}", e.code, e.detail));
                return None;
            }
        }
        relabel_group(&mut cur, &tmp, feature, &rest, n, t);
        Some(cur)
    })();
    APART.with(|c| c.set(prev));
    out
}

/// After a part `map` of a selection of `n` picks was built as feature `tmp` (number `t` of the parts): its blend faces become
/// `feature`'s, numbered as the selection; the other faces of `tmp` and its helper features (`tmp_a` ...) keep their roles
/// under `feature_p<t>` (`feature_p<t>_a` ...).
fn relabel_group(b: &mut Body, tmp: &str, feature: &str, map: &[usize], n: usize, t: usize) {
    for fi in 0..b.faces.len() {
        let f = b.faces[fi].name.feature.clone();
        let Some(suffix) = f.strip_prefix(tmp) else { continue };
        if suffix.is_empty() {
            if let Role::Blend(j) = b.faces[fi].name.role {
                b.faces[fi].name.role = Role::Blend(map.get(j as usize).map_or(n as u32 + j + 100 * t as u32, |&i| i as u32));
                b.faces[fi].name.feature = feature.to_string();
                continue;
            }
        }
        b.faces[fi].name.feature = format!("{feature}_p{t}{suffix}");
    }
}

thread_local! {
    /// Stage B builds the concave chain along the wall at tower feet whole ([`whole_chain_stage`]): 0 never, 1 where it applies
    /// (else, or when it fails, the staged build), 2 only that (an error where it does not apply or fails). [`fillet_mixed`]
    /// sets 2 for drafted tower feet and 1 for other selections (a drafted shell's kink, the rest of a feature whose brackets
    /// were built apart); every whole chain is checked ([`check_wall_chain`]).
    static WHOLE_CHAIN: std::cell::Cell<u8> = const { std::cell::Cell::new(0) };
}

/// The straight edge `e` does not run along the normal of the plane face `wall` (its round's foot on the wall is an ellipse).
fn is_line_dir_off_normal(b: &Body, e: EdgeId, wall: FaceId) -> bool {
    let ed = b.edge(e);
    let d = (b.vertex(ed.v1).p - b.vertex(ed.v0).p).normalize();
    matches!(b.face(wall).surface, Surface::Plane { .. }) && d.cross(b.planar_normal(wall)).len() > 1e-9
}

pub(super) fn run(b: &Body, edges: &[(String, String, Vec3)], wall: &[bool], tops: &[(usize, FaceId)], r: [f64; 2], feature: &str, tol: f64) -> Result<Body, BlendError> {
    // (a tower group's only-whole mode does not reach a selection built while it runs: there the staged build is the fallback)
    let prev = WHOLE_CHAIN.with(|c| c.replace(c.get().min(1)));
    let out = run_spec(b, edges, wall, tops, &[], [Spec::Fillet(r[0], FilletProfile::Circular), Spec::Fillet(r[1], FilletProfile::Circular)], true, feature, tol);
    WHOLE_CHAIN.with(|c| c.set(prev));
    out
}

/// [`run`] with the spec of each stage given (fillets, or equal-distance chamfers: [`chamfer_mixed`]). `end_planes`: the ends
/// of convex first-stage edges that are cut by the face they stand on (`analytic::CONVEX_END_ON_PLANE`). `exact_joints`: elliptical
/// arcs of stage B try the exact joints with the straight rounds first ([`staged_arcs`]).
#[allow(clippy::too_many_arguments)]
pub(super) fn run_spec(b: &Body, edges: &[(String, String, Vec3)], wall: &[bool], tops: &[(usize, FaceId)], end_planes: &[(Vec3, Vec3, Vec3)], specs: [Spec; 2], exact_joints: bool, feature: &str, tol: f64) -> Result<Body, BlendError> {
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
    let k0 = sel_b.len();
    // (the top each arc pick belongs to)
    let mut arc_owner: Vec<usize> = vec![];
    for (top_i, &(w, top)) in tops.iter().enumerate() {
        let top_name = b.face_id_str(top);
        let pos = a_idx.iter().position(|&i| i == w).unwrap();
        let blend_name = ck_topo::body::FaceName::blend(&pre, pos as u32).id();
        let (Some(ft), Some(fbl)) = (body1.find_face(&top_name), body1.find_face(&blend_name)) else {
            return Err(BlendError::detail("blendFailed", &format!("mixed: no face {top_name} or {blend_name} after the first stage")));
        };
        let arcs: Vec<EdgeId> = body1.edge_ids().filter(|&e| {
            let fs = body1.edge_faces(e);
            fs.len() == 2 && fs.contains(&ft) && fs.contains(&fbl)
        }).collect();
        let Some(&arc) = arcs.first() else { return Err(BlendError::detail("blendFailed", &format!("mixed: {blend_name} does not meet {top_name} after the first stage"))) };
        // (the whole-chain build takes every piece of the arc: the round's foot may be split on the wall)
        let tower_top = !chamfer && WHOLE_CHAIN.with(|c| c.get()) > 0 && find_edge(b, &edges[w].0, &edges[w].1, edges[w].2).and_then(|e| line_edge_concave(b, e)) == Some(false);
        let pieces = if tower_top { arcs.clone() } else { vec![arc] };
        arc_owner.extend(std::iter::repeat(top_i).take(pieces.len()));
        for arc in pieces {
            let ed = body1.edge(arc);
            let at = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
            sel_b.push((top_name.clone(), blend_name.clone(), at));
            b_idx.push(next);
            next += 1;
        }
    }
    let plain = |body: &Body, sel: &[(String, String, Vec3)], arcs: usize| -> Result<Body, BlendError> {
        // (the strip of a chamfer ends on the top face in a straight line that is not tangent to the edges it meets: the
        // chamfers of that chain run as an ordinary selection, their joints mitred)
        let arcs_free = !chamfer && sel[sel.len() - arcs..].iter().any(|(fa, fb, at)| find_edge(body, fa, fb, *at).is_some_and(|e| super::freeform::needs_freeform(body, e)));
        if chamfer {
            blend_edges(body, sel, spec_b, feature, tol)
        } else if arcs_free {
            // the arcs are not circles (the corner round's axis leans off the face's normal, a drafted wall: its foot on the face
            // is an ellipse) and take the free-form builder, which does not take a branching selection: the other picks first,
            // their tools stopping flush where the arcs go on from them tangentially, then the arcs, each ending flush in its own
            // end sections, where the rounds on either side ended
            staged_arcs(body, sel, arcs, spec_b, exact_joints, feature, tol)
        } else if sel.is_empty() {
            Ok(body.clone())
        } else {
            super::build::blend_edges_tangent_chain(body, sel, spec_b, feature, tol)
        }
    };
    let whole_mode = if chamfer { 0 } else { WHOLE_CHAIN.with(|c| c.get()) };
    let chain = if whole_mode > 0 { wall_chain(b, &body1, edges, tops, &sel_b, k0, &arc_owner) } else { None };
    let mut out = match chain {
        Some(ch) => match whole_chain_stage(&body1, &sel_b, k0, &ch, &plain, spec_b, feature, tol) {
            Ok(x) => x,
            Err(e) if whole_mode == 1 => {
                super::diag::dbg_fail(&format!("mixed: the wall chain did not build whole: {} {:?}", e.code, e.detail));
                plain(&body1, &sel_b, sel_b.len() - k0)?
            }
            Err(e) => return Err(e),
        },
        None if whole_mode == 2 => return Err(BlendError::detail("blendFailed", "mixed: no wall chain at the tower feet")),
        None => plain(&body1, &sel_b, sel_b.len() - k0)?,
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

/// The concave chains along the wall at the tower feet of `tops`, each as its edges on `body1` with the pick of `sel` each
/// comes from: the arcs where a convex first-stage round meets the wall (`arc_owner` gives each arc pick at `k0..` its top) and
/// the concave straight picks on that wall that join them end to end, every piece of each (a pick's edge may be split on the
/// wall). `None` when no top is a tower foot (its first-stage edge convex) or none of its arcs is free-form (a circular arc stays with the staged build).
#[allow(clippy::too_many_arguments)]
fn wall_chain(b: &Body, body1: &Body, edges: &[(String, String, Vec3)], tops: &[(usize, FaceId)], sel: &[(String, String, Vec3)], k0: usize, arc_owner: &[usize]) -> Option<Vec<Vec<(usize, EdgeId)>>> {
    let tower: Vec<bool> = tops.iter().map(|&(w, _)| find_edge(b, &edges[w].0, &edges[w].1, edges[w].2).and_then(|e| line_edge_concave(b, e)) == Some(false)).collect();
    let arcs: Vec<usize> = (k0..sel.len()).filter(|&i| tower[arc_owner[i - k0]]).collect();
    if super::diag::on() {
        for &i in &arcs {
            let e = find_edge(body1, &sel[i].0, &sel[i].1, sel[i].2);
            eprintln!("mixed: wall chain arc {i} {}|{} free-form {:?}", sel[i].0, sel[i].1, e.map(|e| super::freeform::needs_freeform(body1, e)));
        }
        eprintln!("mixed: wall chain: {} tops, {} tower, {} arcs", tops.len(), tower.iter().filter(|&&t| t).count(), arcs.len());
    }
    if arcs.is_empty() {
        return None;
    }
    // every edge between the two faces of pick i
    let pieces = |i: usize| -> Vec<EdgeId> {
        // (the faces of the edge the pick finds: a face the first stage split carries a suffix)
        let Some(e0) = find_edge(body1, &sel[i].0, &sel[i].1, sel[i].2) else { return vec![] };
        let f0 = body1.edge_faces(e0);
        if f0.len() != 2 {
            return vec![e0];
        }
        let (fa, fb) = (f0[0], f0[1]);
        body1.edge_ids().filter(|&e| {
            let fs = body1.edge_faces(e);
            fs.len() == 2 && fs.contains(&fa) && fs.contains(&fb)
        }).collect()
    };
    let mut all: Vec<(usize, EdgeId)> = vec![];
    for &i in &arcs {
        let e = find_edge(body1, &sel[i].0, &sel[i].1, sel[i].2)?;
        // (a circular arc, a wall square to its round, stays with the staged build)
        if !super::freeform::needs_freeform(body1, e) {
            continue;
        }
        if !all.iter().any(|x| x.1 == e) {
            all.push((i, e));
        }
    }
    let walls: Vec<String> = arcs.iter().map(|&i| sel[i].0.clone()).collect();
    let ends = |e: EdgeId| [body1.edge(e).v0, body1.edge(e).v1];
    loop {
        let verts: Vec<ck_topo::body::VertexId> = all.iter().flat_map(|x| ends(x.1)).collect();
        let grow = (0..k0).filter(|&i| walls.contains(&sel[i].0) || walls.contains(&sel[i].1)).find_map(|i| {
            pieces(i).into_iter().find(|&e| !all.iter().any(|x| x.1 == e) && line_edge_concave(body1, e) == Some(true) && ends(e).iter().any(|v| verts.contains(v))).map(|e| (i, e))
        });
        let Some(x) = grow else { break };
        all.push(x);
    }
    if all.is_empty() {
        return None;
    }
    // connected chains
    let mut out: Vec<Vec<(usize, EdgeId)>> = vec![];
    let mut left = all;
    while let Some(first) = left.pop() {
        let mut comp = vec![first];
        loop {
            let vs: Vec<ck_topo::body::VertexId> = comp.iter().flat_map(|x| ends(x.1)).collect();
            let Some(k) = left.iter().position(|x| ends(x.1).iter().any(|v| vs.contains(v))) else { break };
            comp.push(left.remove(k));
        }
        out.push(comp);
    }
    Some(out)
}

/// Stage B with the wall chains `chains` (from [`wall_chain`]) built whole: the other picks first (`plain`, the arcs among them
/// at `k0..` last), then each chain as one free-form chain of lines and arcs, the ball rolling from the tower's side on round
/// the convex round's foot onto its bottom and on, so no two tools meet in a cut section there (the section of a cut concave
/// round touches both faces, and its imprint where it touches them is not resolved: tangential). The ball's feet are taken on
/// the faces of the station's link and its neighbours (`freeform::LOCAL_FEET`), and the tool is cut at every crossing of the
/// plane it is trimmed to (`freeform::MULTI_CUT`: the chain leaves the wall's top and comes back to it). Blend faces `B<j>`
/// keep the numbering of `sel`.
#[allow(clippy::too_many_arguments)]
fn whole_chain_stage(body1: &Body, sel: &[(String, String, Vec3)], k0: usize, chains: &[Vec<(usize, EdgeId)>], plain: &dyn Fn(&Body, &[(String, String, Vec3)], usize) -> Result<Body, BlendError>, spec: Spec, feature: &str, tol: f64) -> Result<Body, BlendError> {
    let rest: Vec<usize> = (0..sel.len()).filter(|i| !chains.iter().flatten().any(|x| x.0 == *i)).collect();
    let rest_sel: Vec<(String, String, Vec3)> = rest.iter().map(|&i| sel[i].clone()).collect();
    let rest_arcs = rest.iter().filter(|&&i| i >= k0).count();
    let mut body = plain(body1, &rest_sel, rest_arcs)?;
    relabel(&mut body, feature, feature, &rest, sel.len());
    let tmp = format!("{feature}_w");
    for chain in chains {
        // (the picks by their faces and a point on each piece: the earlier chains do not touch this one's edges)
        let chain_sel: Vec<(String, String, Vec3)> = chain
            .iter()
            .map(|&(i, e)| {
                let ed = body1.edge(e);
                (sel[i].0.clone(), sel[i].1.clone(), ed.curve.eval(0.5 * (ed.t0 + ed.t1)))
            })
            .collect();
        if super::diag::on() {
            for (k, &(i, e)) in chain.iter().enumerate() {
                let ed = body1.edge(e);
                eprintln!("mixed: wall chain piece {k} pick {i} {}|{} {} {:?} -> {:?}", sel[i].0, sel[i].1, ed.curve.kind(), body1.vertex(ed.v0).p, body1.vertex(ed.v1).p);
            }
        }
        let prev = super::freeform::LOCAL_FEET.with(|c| c.replace(true));
        let prev_cut = super::freeform::MULTI_CUT.with(|c| c.replace(true));
        let out = blend_edges(&body, &chain_sel, spec, &tmp, tol);
        super::freeform::LOCAL_FEET.with(|c| c.set(prev));
        super::freeform::MULTI_CUT.with(|c| c.set(prev_cut));
        let out = out?;
        let edges: Vec<EdgeId> = chain.iter().map(|x| x.1).collect();
        check_wall_chain(body1, &edges, &body, &out, &tmp, spec.size())?;
        body = out;
        let map: Vec<usize> = chain.iter().map(|x| x.0).collect();
        relabel(&mut body, &tmp, feature, &map, sel.len());
    }
    Ok(body)
}

/// Relative slack of [`check_wall_chain`] on the swept estimate, on top of the chain's ends.
const WALL_CHAIN_SLACK: f64 = 0.02;

/// The whole wall chain `edges` of `body1` rounded (radius `r`, feature `tmp`) took `before` to `after`: the volume it added
/// and the area of its round faces are checked against an estimate made from the chain's edges and faces alone, not from
/// the tool ([`concave_round_estimate`]): within [`WALL_CHAIN_SLACK`] of the estimate plus, at each end of the chain, the
/// section times `r` (where the round stops on a face up to 45 degrees off square to the edge). Measured: the chains of NIST
/// CTC 02 Fillet3 added 3487.01 mm3 against 3488.07 and made 3341.69 mm2 against 3337.76; the test bracket 88.01 against
/// 88.06. Else the chain is refused with the numbers: a tool that missed a stretch of the chain, ran on past it, or was
/// trimmed in the wrong place.
fn check_wall_chain(body1: &Body, edges: &[EdgeId], before: &Body, after: &Body, tmp: &str, r: f64) -> Result<(), BlendError> {
    let refuse = |what: String| BlendError::detail("blendResultInvalid", &format!("mixed: the wall chain at the tower feet {what}"));
    let Some(est) = concave_round_estimate(body1, edges, r) else { return Err(refuse("has an edge whose faces cannot be read".into())) };
    // (the chain's ends: the vertices only one of its edges has)
    let mut ends = 0usize;
    for &e in edges {
        for v in [body1.edge(e).v0, body1.edge(e).v1] {
            if edges.iter().filter(|&&x| body1.edge(x).v0 == v || body1.edge(x).v1 == v).count() == 1 {
                ends += 1;
            }
        }
    }
    let dv = ck_topo::mass::volume_difference_unshared(after, before);
    let faces: Vec<FaceId> = after.face_ids().filter(|&f| after.face(f).name.feature == tmp && matches!(after.face(f).name.role, Role::Blend(_))).collect();
    let area = ck_topo::mass::faces_moments(after, &faces, Vec3::ZERO).area;
    let vol_tol = WALL_CHAIN_SLACK * est.volume + ends as f64 * est.section_max * r + 1e-9;
    let area_tol = WALL_CHAIN_SLACK * est.area + ends as f64 * est.arc_max * r + 1e-9;
    if super::diag::on() {
        eprintln!("mixed: wall chain check: {} edges, {ends} ends: volume added {dv:.4} (estimate {:.4} +- {vol_tol:.4}), round area {area:.4} (estimate {:.4} +- {area_tol:.4})", edges.len(), est.volume, est.area);
    }
    if !(dv > 0.0 && (dv - est.volume).abs() <= vol_tol) {
        return Err(refuse(format!("added {dv:.4} mm3, but its edges and faces give {:.4} (+- {vol_tol:.4})", est.volume)));
    }
    if !((area - est.area).abs() <= area_tol) {
        return Err(refuse(format!("made round faces of {area:.4} mm2, but its edges and faces give {:.4} (+- {area_tol:.4})", est.area)));
    }
    Ok(())
}

/// A round's volume and face area estimated from its edges and their faces alone, see [`concave_round_estimate`].
struct RoundEstimate {
    volume: f64,
    area: f64,
    /// the largest section area and the largest arc length of the section
    section_max: f64,
    arc_max: f64,
}

/// The volume a concave round of radius `r` adds along `edges` of `b`, and the area of its face, by Pappus: at samples along
/// each edge the section between the two faces' tangent lines and the circle tangent to both (turning angle `a` of the outward
/// normals: area `r^2 (tan(a/2) - a/2)`, arc `r a`), swept along the path of its centroid, which is the edge's length corrected
/// by the edge's curvature towards or away from the centroid. Exact for planes meeting along a line and for a plane meeting a
/// cylinder along a circle square to its axis; a drafted wall's ellipse is close to that. `None` where a face normal cannot be read.
fn concave_round_estimate(b: &Body, edges: &[EdgeId], r: f64) -> Option<RoundEstimate> {
    let mut est = RoundEstimate { volume: 0.0, area: 0.0, section_max: 0.0, arc_max: 0.0 };
    let n = 48;
    for &e in edges {
        let fs = b.edge_faces(e);
        if fs.len() != 2 {
            return None;
        }
        let ed = b.edge(e);
        let at = |i: f64| ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * i / n as f64);
        for i in 0..n {
            let (pa, pm, pb) = (at(i as f64), at(i as f64 + 0.5), at(i as f64 + 1.0));
            let (da, db) = (pa.dist(pm), pb.dist(pm));
            if !(da > 0.0 && db > 0.0) {
                continue;
            }
            let ds = da + db;
            let nrm = |f: FaceId| {
                let (u, v) = b.face(f).surface.closest_param(pm);
                b.outward_normal(f, u, v).try_normalize()
            };
            let (n1, n2) = (nrm(fs[0])?, nrm(fs[1])?);
            let a = n1.dot(n2).clamp(-1.0, 1.0).acos();
            if a < 1e-3 || a > std::f64::consts::PI - 1e-3 {
                continue;
            }
            // (outward bisector: the added material lies on its side of a concave edge)
            let bis = (n1 + n2).try_normalize()?;
            // (curvature vector of the edge at pm from three points: towards the centre of curvature, 1/radius long)
            let kappa = ((pa - pm) * (1.0 / da) + (pb - pm) * (1.0 / db)) * (2.0 / ds);
            let k = kappa.dot(bis);
            let (h, s, c) = (0.5 * a, (0.5 * a).sin(), (0.5 * a).cos());
            let section = r * r * (h.tan() - h);
            let (l, d) = (r * h.tan(), r / c);
            // (centroids along the bisector from the edge: the kite edge-tangent point-centre-tangent point less the sector)
            let kite_moment = r * l * (l * s + d) / 3.0;
            let sector_moment = r * r * h * (d - 4.0 * r * s / (3.0 * a));
            let xc = if section > 1e-12 * r * r { (kite_moment - sector_moment) / section } else { 0.0 };
            let x_arc = d - r * s / h;
            est.volume += section * (1.0 - k * xc) * ds;
            est.area += r * a * (1.0 - k * x_arc) * ds;
            est.section_max = est.section_max.max(section);
            est.arc_max = est.arc_max.max(r * a);
        }
    }
    Some(est)
}

/// Faces of feature `from` with blend index `j` become feature `to` with index `map[j]` (an index past `map` goes past `n`).
fn relabel(b: &mut Body, from: &str, to: &str, map: &[usize], n: usize) {
    for fi in 0..b.faces.len() {
        if b.faces[fi].name.feature != from {
            continue;
        }
        if let Role::Blend(j) = b.faces[fi].name.role {
            b.faces[fi].name.role = Role::Blend(map.get(j as usize).map_or(n as u32 + j, |&i| i as u32));
        }
        b.faces[fi].name.feature = to.to_string();
    }
}

/// Stage B of [`run_spec`] in two passes: `sel[..sel.len() - arcs]` (the picks) with their tangent ends flush, then the last
/// `arcs` picks (the arcs) with flush section ends. Blend faces `B<j>` keep the numbering of `sel`.
///
/// Where a straight round ends on the corner round's spring line, it and the arc's round meet first in their exact joint (the
/// circular section square to the straight edge where the ball touches the spring line, `ends::spring_line_junction`): both
/// tools are cut by that plane. Where that does not close into a valid solid, the build of before is the fallback: both cut by
/// the plane through the spring line square to the wall, else the arcs' tools ending flush in their own end sections.
fn staged_arcs(b: &Body, sel: &[(String, String, Vec3)], arcs: usize, spec: Spec, exact_joints: bool, feature: &str, tol: f64) -> Result<Body, BlendError> {
    if !exact_joints {
        return staged_arcs_with(b, sel, arcs, spec, feature, tol, false);
    }
    staged_arcs_with(b, sel, arcs, spec, feature, tol, true).or_else(|e| {
        super::diag::dbg_fail(&format!("mixed: the arcs' exact joints did not close: {} {:?}", e.code, e.detail));
        staged_arcs_with(b, sel, arcs, spec, feature, tol, false)
    })
}

/// [`staged_arcs`] with the exact joints (`exact`) or the spring-line planes and the flush fallback.
fn staged_arcs_with(b: &Body, sel: &[(String, String, Vec3)], arcs: usize, spec: Spec, feature: &str, tol: f64, exact: bool) -> Result<Body, BlendError> {
    let k = sel.len() - arcs;
    // the arcs' ends, each with the plane the straight round that goes on from it there is cut by: the arc's tool runs on to
    // the same plane
    let picks: Vec<EdgeId> = sel[..k].iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect();
    let mut arc_ends: Vec<(Vec3, Option<(Vec3, Vec3)>)> = vec![];
    let mut joints = 0;
    for e in sel[k..].iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)) {
        for v in [b.edge(e).v0, b.edge(e).v1] {
            let pv = b.vertex(v).p;
            let cut = picks.iter().find_map(|&x| {
                let ex = b.edge(x);
                let other = if ex.v0 == v { ex.v1 } else if ex.v1 == v { ex.v0 } else { return None };
                let od = (pv - b.vertex(other).p).normalize();
                // (the exact joint with the straight round; the straight round is cut there too, `analytic::SPRING_JUNCTION_EXACT`)
                if exact {
                    if let Some(convex) = line_edge_concave(b, x).map(|c| !c) {
                        if let Some((c, n)) = super::ends::spring_line_junction(b, v, &b.edge_faces(x), od, spec.size(), convex) {
                            joints += 1;
                            if super::diag::on() {
                                let feet: Vec<String> = b.edge_faces(x).iter().map(|&f| {
                                    let (u, w) = b.face(f).surface.closest_param(c);
                                    format!("{} {:?}", b.face_id_str(f), b.face(f).surface.eval(u, w))
                                }).collect();
                                eprintln!("mixed: exact joint at {pv:?}: centre {c:?} plane normal {:?} feet {feet:?}", -n);
                            }
                            return Some((c, -n));
                        }
                    }
                }
                // (else the plane through the corner round's spring line on the wall, square to the wall, `ends::spring_line_end`)
                super::ends::spring_line_end(b, v, &b.edge_faces(x), od).map(|n| (pv, -n))
            });
            arc_ends.push((pv, cut));
        }
    }
    if exact && joints == 0 {
        return Err(BlendError::detail("blendFailed", "mixed: no exact joint at the arcs' ends"));
    }
    let first = format!("{feature}_b");
    let second = format!("{feature}_c");
    let prev_exact = super::analytic::SPRING_JUNCTION_EXACT.with(|c| c.replace(exact));
    let body2 = if k > 0 { super::build::blend_edges_tangent_chain(b, &sel[..k], spec, &first, tol) } else { Ok(b.clone()) };
    super::analytic::SPRING_JUNCTION_EXACT.with(|c| c.set(prev_exact));
    let body2 = body2?;
    // (where the cut ends do not close into a valid solid, the arcs' tools end flush in their own end sections instead: a sliver
    // of the straight round's cut face may then stay between the two, but the result is valid; not after exact joints, where
    // the straight rounds may end short of the arcs' ends)
    let flush: Vec<(Vec3, Option<(Vec3, Vec3)>)> = arc_ends.iter().map(|(p, _)| (*p, None)).collect();
    let prev = super::freeform::FLUSH_SECTION_ENDS.with(|c| std::mem::replace(&mut *c.borrow_mut(), arc_ends));
    let mut body3 = blend_edges(&body2, &sel[k..], spec, &second, tol);
    if body3.is_err() && !exact {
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
    let mut out = run_spec(b, edges, &wall, &tops, &[], [spec, spec], false, feature, tol).ok()?;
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
