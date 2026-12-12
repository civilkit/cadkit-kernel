//! `deleteFace` with `mode: "heal"`: remove faces of a solid and close the gap by letting the neighbouring faces meet.
//!
//! Wire shape:
//!
//! ```json
//! {"type":"deleteFace","id":"D1","faces":["F2.B1"],"mode":"heal"}
//! ```
//!
//! Method: the faces are deleted, which leaves loops of free edges. Per group of deleted faces that are connected to each other:
//!
//! * every loop lies wholly on one surviving face that has other loops (a hole wall, a boss with its cap, a pocket with its
//!   floor): the loop is dropped from that face, which then covers the gap itself;
//! * two loops, each on one face (a ring-shaped round, a counterbore step): the two rings are glued edge to edge;
//! * one loop of two to four runs of edges (a fillet or chamfer along an edge: two long runs on the faces it blended, one short run
//!   at each end): the two blended faces are glued along their runs and the end runs collapse to corners. With four runs
//!   either opposite pair can be the blended faces, so both are tried and the valid result with the smaller volume change wins.
//!
//! When every gap is a hole dropped from its faces (through-hole walls, a whole boss or pocket) nothing moved and nothing is
//! re-solved: the body is only checked, so faces elsewhere on the part (free-form, tolerant) are left exactly as they were.
//!
//! The faces keep their surfaces. Otherwise the topology is re-solved with the existing offset machinery at distance 0 (corners are
//! re-solved on the incident surfaces, edges follow), which is what extends the neighbours to their mutual intersection:
//! plane / plane, plane / cylinder, cylinder / cone and so on. The result is checked (valid, closed when meshed, positive volume,
//! same number of lumps); any group that cannot be closed is refused with `healGap`, naming the neighbours that do not meet.
//! Free-form neighbours (B-spline, extruded or lofted spline walls, blends) go through the same offset machinery, which refits them
//! with their own extension; the result is accepted only when it passes the same checks, otherwise `healGap`. A ring that is one edge on
//! one face and two on the other (a rim split at a seam) is paired by splitting the shorter ring at the other's corners.
//!
//! Errors (the model is unchanged on any): `healGap {detail, faces}` (the neighbours of the deleted faces do not meet: parallel
//! faces, or a result that is not a valid solid; `faces` names the neighbours that stop it, so the caller can offer to add the
//! neighbouring feature faces), `healUnsupported {detail}` (a surface body, an open body, deleted faces that
//! meet only at a corner, more than four runs of edges around one gap).

use super::{move_face, TOL};
use crate::regen::FeatureError;
use ck_geom::curve::Curve;
use ck_geom::surface::Surface;
use ck_json::Json;
use ck_topo::body::{Body, CoedgeId, EdgeId, FaceId, LoopId, VertexId};

#[derive(Debug)]
pub struct HealError {
    pub detail: String,
    pub faces: Vec<String>,
    pub unsupported: bool,
}

impl HealError {
    fn gap(detail: impl Into<String>, faces: Vec<String>) -> HealError {
        HealError { detail: detail.into(), faces, unsupported: false }
    }
    fn unsupported(detail: impl Into<String>) -> HealError {
        HealError { detail: detail.into(), faces: vec![], unsupported: true }
    }
    pub fn into_feature_error(self) -> FeatureError {
        let code = if self.unsupported { "healUnsupported" } else { "healGap" };
        let mut fe = FeatureError::new(code).with("detail", Json::Str(self.detail));
        if !self.faces.is_empty() {
            fe = fe.with("faces", Json::Arr(self.faces.into_iter().map(Json::Str).collect()));
        }
        fe
    }
}

/// One loop of free edges around a gap, in traversal order of the surviving faces.
struct GapLoop {
    coedges: Vec<CoedgeId>,
    faces: Vec<FaceId>,
}

impl GapLoop {
    /// Runs of consecutive coedges on one face (cyclic): `(face, coedges)`.
    fn chains(&self) -> Vec<(FaceId, Vec<CoedgeId>)> {
        let n = self.coedges.len();
        // start at a run boundary
        let start = (0..n).find(|&i| self.faces[i] != self.faces[(i + n - 1) % n]).unwrap_or(0);
        let mut out: Vec<(FaceId, Vec<CoedgeId>)> = vec![];
        for k in 0..n {
            let i = (start + k) % n;
            match out.last_mut() {
                Some((f, cs)) if *f == self.faces[i] => cs.push(self.coedges[i]),
                _ => out.push((self.faces[i], vec![self.coedges[i]])),
            }
        }
        out
    }
}

/// Merge vertex `from` into `to` (every live edge that ends at `from` ends at `to`).
fn merge_vertex(b: &mut Body, from: VertexId, to: VertexId) {
    if from == to {
        return;
    }
    let (p, q) = (b.vertices[from.idx()].p, b.vertices[to.idx()].p);
    b.vertices[to.idx()].p = (p + q).scale(0.5);
    for e in b.edges.iter_mut() {
        if e.v0 == from {
            e.v0 = to;
        }
        if e.v1 == from {
            e.v1 = to;
        }
    }
    b.vertices[from.idx()].alive = false;
}

/// Drop a coedge (and its edge, which has no other use) from its loop.
fn drop_coedge(b: &mut Body, c: CoedgeId) {
    let (lp, e) = (b.coedge(c).lp, b.coedge(c).edge);
    b.loops[lp.idx()].coedges.retain(|&x| x != c);
    b.coedges[c.idx()].alive = false;
    b.edges[e.idx()].coedges.retain(|&x| x != c);
    if b.edge_coedges(e).is_empty() {
        b.edges[e.idx()].alive = false;
    }
}

/// Collapse a run of free edges to one corner.
fn collapse_chain(b: &mut Body, chain: &[CoedgeId]) {
    let keep = b.coedge_start(chain[0]);
    let vs: Vec<VertexId> = chain.iter().flat_map(|&c| [b.coedge_start(c), b.coedge_end(c)]).collect();
    for &c in chain {
        drop_coedge(b, c);
    }
    for v in vs {
        merge_vertex(b, v, keep);
    }
}

/// Glue the free coedge `cb` onto the edge of `ca` (the two faces then share that edge); the vertices of `cb`'s edge are merged
/// into those of `ca`'s.
fn glue(b: &mut Body, ca: CoedgeId, cb: CoedgeId) {
    let (ea, eb) = (b.coedge(ca).edge, b.coedge(cb).edge);
    if ea == eb {
        return;
    }
    // the two faces run the shared edge in opposite directions
    let (sa, ta) = (b.coedge_start(ca), b.coedge_end(ca));
    let (sb, tb) = (b.coedge_start(cb), b.coedge_end(cb));
    merge_vertex(b, sb, ta);
    merge_vertex(b, tb, sa);
    b.edges[eb.idx()].coedges.retain(|&x| x != cb);
    b.edges[eb.idx()].alive = false;
    let rev = !b.coedge(ca).rev;
    let c = &mut b.coedges[cb.idx()];
    c.edge = ea;
    c.rev = rev;
    c.pcurve = None;
    b.edges[ea.idx()].coedges.push(cb);
}

/// What a group of deleted faces needs.
#[derive(Clone, Copy, Debug)]
enum Plan {
    /// Every loop is a hole of one face: drop the loops.
    DropLoops,
    /// Two single-run loops (rings): glue them.
    Band,
    /// One loop: `pairing` picks which opposite runs are glued (4 runs only).
    Runs(usize),
}

struct Group {
    loops: Vec<GapLoop>,
    plan: Vec<Plan>,
    /// How many pairings the group has (1 = no choice).
    options: usize,
}

fn name(b: &Body, f: FaceId) -> String {
    b.face_id_str(f)
}

fn apply_group(b: &mut Body, g: &Group, opt: usize) -> Result<(), HealError> {
    match g.plan[0] {
        Plan::DropLoops => {
            for l in &g.loops {
                let lp: LoopId = b.coedge(l.coedges[0]).lp;
                let f = l.faces[0];
                b.faces[f.idx()].loops.retain(|&x| x != lp);
                b.loops[lp.idx()].alive = false;
                for c in b.loops[lp.idx()].coedges.clone() {
                    let e = b.coedge(c).edge;
                    b.coedges[c.idx()].alive = false;
                    b.edges[e.idx()].coedges.retain(|&x| x != c);
                }
            }
            ck_topo::edit::gc(b);
        }
        Plan::Band => {
            let (mut la, mut lb) = (g.loops[0].coedges.clone(), g.loops[1].coedges.clone());
            // a closed rim on one side against a rim split in two at a seam on the other: split the shorter ring where the longer
            // one has its corners, so the two rings pair edge to edge
            if la.len() < lb.len() {
                split_to_match(b, &mut la, &lb);
            } else if lb.len() < la.len() {
                split_to_match(b, &mut lb, &la);
            }
            let (fa, fb) = (g.loops[0].faces[0], g.loops[1].faces[0]);
            let n = la.len();
            if n != lb.len() {
                return Err(HealError::gap(
                    format!("{} and {} have {} and {} edges where the gap is, so they cannot be joined edge to edge", name(b, fa), name(b, fb), n, lb.len()),
                    vec![name(b, fa), name(b, fb)],
                ));
            }
            // pair a_i with b_(s-i) so that the ring corners lie closest together
            let d = |s: usize| -> f64 { (0..n).map(|i| b.vertex(b.coedge_start(la[i])).p.dist(b.vertex(b.coedge_end(lb[(s + n - i) % n])).p)).sum() };
            let s = (0..n).min_by(|&x, &y| d(x).total_cmp(&d(y))).unwrap_or(0);
            let pairs: Vec<(CoedgeId, CoedgeId)> = (0..n).map(|i| (la[i], lb[(s + n - i) % n])).collect();
            for (ca, cb) in pairs {
                glue(b, ca, cb);
            }
        }
        Plan::Runs(_) => {
            let l = &g.loops[0];
            let ch = l.chains();
            match ch.len() {
                2 => glue_runs(b, &ch[0].1, &ch[1].1, &ch[0].0, &ch[1].0)?,
                3 => {
                    for (_, cs) in &ch {
                        collapse_chain(b, cs);
                    }
                }
                4 => {
                    // opt 0: glue runs 0 and 2, collapse 1 and 3; opt 1: the other way round
                    let (keep, drop) = if opt == 0 { ([0, 2], [1, 3]) } else { ([1, 3], [0, 2]) };
                    for &k in &drop {
                        collapse_chain(b, &ch[k].1);
                    }
                    glue_runs(b, &ch[keep[0]].1, &ch[keep[1]].1, &ch[keep[0]].0, &ch[keep[1]].0)?;
                }
                _ => unreachable!(),
            }
        }
    }
    Ok(())
}

/// Split edges of the ring `short` (free coedges in traversal order) until it has as many as `long`, at the points nearest the
/// corners of `long` that `short` has no corner near.
fn split_to_match(b: &mut Body, short: &mut Vec<CoedgeId>, long: &[CoedgeId]) {
    while short.len() < long.len() {
        let corners: Vec<ck_geom::Vec3> = short.iter().map(|&c| b.vertex(b.coedge_start(c)).p).collect();
        // the corner of the long ring farthest from every corner of the short one
        let Some((q, _)) = long
            .iter()
            .map(|&c| b.vertex(b.coedge_start(c)).p)
            .map(|p| (p, corners.iter().map(|&k| k.dist(p)).fold(f64::INFINITY, f64::min)))
            .max_by(|x, y| x.1.total_cmp(&y.1))
        else {
            return;
        };
        // the edge of the short ring nearest to it
        let mut best: Option<(usize, f64, f64)> = None;
        for (i, &c) in short.iter().enumerate() {
            let ed = b.edge(b.coedge(c).edge);
            let (t, pt) = ed.curve.closest_point(q);
            let (lo, hi) = (ed.t0.min(ed.t1), ed.t0.max(ed.t1));
            let t = t.clamp(lo, hi);
            let d = ed.curve.eval(t).dist(q).min(pt.dist(q));
            if hi - lo > 1e-9 && t > lo + 1e-9 * (hi - lo) && t < hi - 1e-9 * (hi - lo) && best.map_or(true, |(_, _, bd)| d < bd) {
                best = Some((i, t, d));
            }
        }
        let Some((i, t, _)) = best else { return };
        let c = short[i];
        let e = b.coedge(c).edge;
        let rev = b.coedge(c).rev;
        let (_, ne) = ck_topo::edit::split_edge(b, e, t);
        let nc = b.edge_coedges(ne)[0];
        short.insert(if rev { i } else { i + 1 }, nc);
    }
}

fn glue_runs(b: &mut Body, a: &[CoedgeId], c: &[CoedgeId], fa: &FaceId, fc: &FaceId) -> Result<(), HealError> {
    // collapsing the end runs may have removed edges of these runs only if they were the same run: not the case here
    let a: Vec<CoedgeId> = a.iter().copied().filter(|&x| b.coedge(x).alive).collect();
    let c: Vec<CoedgeId> = c.iter().copied().filter(|&x| b.coedge(x).alive).collect();
    if a.len() != c.len() {
        return Err(HealError::gap(
            format!("{} and {} have {} and {} edges where the gap is, so they cannot be joined edge to edge", name(b, *fa), name(b, *fc), a.len(), c.len()),
            vec![name(b, *fa), name(b, *fc)],
        ));
    }
    let k = a.len();
    for i in 0..k {
        glue(b, a[i], c[k - 1 - i]);
    }
    Ok(())
}

/// Heal the gap left by deleting `del` from the closed solid `src`. When the pairwise closing refuses, a convex polytope of
/// planes is closed as a whole (`ck_ops::heal_polytope`, lifted from cadrs convex_chamfer.rs a257230).
pub fn heal_faces(src: &Body, del: &[FaceId]) -> Result<Body, HealError> {
    match heal_pairwise(src, del) {
        Ok(b) => Ok(b),
        Err(e) => {
            if let Some(out) = ck_ops::heal_polytope::close_convex(src, del) {
                let gap = |d: String| HealError::gap(d, vec![]);
                // material is only added by running faces on: the polytope holds the whole old body
                if let Ok(out) = check_healed(out, src, &gap) {
                    if move_face::volume(&out) >= move_face::volume(src) - 1e-9 * move_face::volume(src).abs() {
                        return Ok(out);
                    }
                }
            }
            Err(e)
        }
    }
}

fn heal_pairwise(src: &Body, del: &[FaceId]) -> Result<Body, HealError> {
    if src.edge_ids().any(|e| src.edge_coedges(e).len() == 1) {
        return Err(HealError::unsupported("the body is already open, so there is nothing to close the gap against"));
    }
    // connected groups of deleted faces
    let mut comp: Vec<usize> = (0..del.len()).collect();
    for i in 0..del.len() {
        for j in 0..i {
            if src.face_neighbors(del[i]).contains(&del[j]) {
                let (a, b2) = (comp[i], comp[j]);
                for c in comp.iter_mut() {
                    if *c == a {
                        *c = b2;
                    }
                }
            }
        }
    }
    let mut b = src.clone();
    for &f in del {
        ck_topo::edit::delete_face(&mut b, f);
    }
    let free: Vec<CoedgeId> = b.edge_ids().filter(|&e| b.edge_coedges(e).len() == 1).map(|e| b.edge_coedges(e)[0]).collect();
    if free.is_empty() {
        return Err(HealError::unsupported("the faces to delete are the whole body"));
    }
    // trace the loops of free edges (surviving faces run head to tail around a gap)
    let mut used: Vec<CoedgeId> = vec![];
    let mut loops: Vec<GapLoop> = vec![];
    for &c0 in &free {
        if used.contains(&c0) {
            continue;
        }
        let mut seq = vec![c0];
        used.push(c0);
        loop {
            let end = b.coedge_end(*seq.last().unwrap());
            if end == b.coedge_start(c0) {
                break;
            }
            let next: Vec<CoedgeId> = free.iter().copied().filter(|&c| !used.contains(&c) && b.coedge_start(c) == end).collect();
            if next.len() != 1 {
                return Err(HealError::unsupported("the deleted faces touch the rest of the body at a single corner, so the gap has no clear outline"));
            }
            used.push(next[0]);
            seq.push(next[0]);
        }
        let faces = seq.iter().map(|&c| b.coedge_face(c)).collect();
        loops.push(GapLoop { coedges: seq, faces });
    }
    // which group of deleted faces each loop belongs to (the dead coedge across the free edge)
    let mut groups: Vec<(usize, Vec<GapLoop>)> = vec![];
    for l in loops {
        let mut owner: Option<usize> = None;
        for &c in &l.coedges {
            let e = b.coedge(c).edge;
            let dead = b.edges[e.idx()].coedges.iter().copied().find(|&x| !b.coedge(x).alive);
            let Some(dc) = dead else { continue };
            let df = b.loops[b.coedge(dc).lp.idx()].face;
            let Some(k) = del.iter().position(|&x| x == df) else { continue };
            match owner {
                None => owner = Some(comp[k]),
                Some(o) if o != comp[k] => return Err(HealError::unsupported("the loop around the gap runs along two separate deleted regions")),
                _ => {}
            }
        }
        let o = owner.ok_or_else(|| HealError::unsupported("the gap has no outline"))?;
        match groups.iter_mut().find(|(k, _)| *k == o) {
            Some((_, v)) => v.push(l),
            None => groups.push((o, vec![l])),
        }
    }
    let mut plans: Vec<Group> = vec![];
    for (_, ls) in groups {
        let all_holes = ls.iter().all(|l| {
            let f = l.faces[0];
            let lp = b.coedge(l.coedges[0]).lp;
            l.faces.iter().all(|&x| x == f) && l.coedges.iter().all(|&c| b.coedge(c).lp == lp) && b.lp(lp).coedges.len() == l.coedges.len() && b.face(f).loops.len() >= 2
        });
        if all_holes {
            plans.push(Group { loops: ls, plan: vec![Plan::DropLoops], options: 1 });
            continue;
        }
        if ls.len() == 2 {
            plans.push(Group { loops: ls, plan: vec![Plan::Band], options: 1 });
            continue;
        }
        if ls.len() == 1 {
            let m = ls[0].chains().len();
            let blockers: Vec<String> = ls[0].chains().iter().map(|(f, _)| name(&b, *f)).collect();
            match m {
                2 | 3 => plans.push(Group { loops: ls, plan: vec![Plan::Runs(0)], options: 1 }),
                4 => plans.push(Group { loops: ls, plan: vec![Plan::Runs(0)], options: 2 }),
                1 => {
                    return Err(HealError::gap(
                        format!("the deleted faces leave one outline on {} alone, so there is no other face to meet", blockers[0]),
                        blockers,
                    ))
                }
                _ => {
                    return Err(HealError::unsupported(format!("the gap is bordered by {m} separate runs of faces; heal handles up to four (for example a fillet and its two ends)")));
                }
            }
            continue;
        }
        let names: Vec<String> = ls.iter().flat_map(|l| l.faces.iter().map(|&f| name(&b, f))).collect::<Vec<_>>();
        let mut dedup: Vec<String> = vec![];
        for n in names {
            if !dedup.contains(&n) {
                dedup.push(n);
            }
        }
        return Err(HealError::gap("the deleted faces leave several separate outlines that do not pair up".to_string(), dedup));
    }
    // try every pairing choice, keep the valid result with the smallest change of volume
    let choosers: Vec<usize> = (0..plans.len()).filter(|&i| plans[i].options > 1).collect();
    if choosers.len() > 4 {
        return Err(HealError::unsupported("too many gaps with several readings at once; delete fewer faces"));
    }
    let v0 = move_face::volume(src);
    let mut best: Option<(f64, Body)> = None;
    let mut first_err: Option<HealError> = None;
    let cap = candidate_cap(src.face_ids().count());
    let total = 1usize << choosers.len();
    let mut tried = 0usize;
    let mut best_mask = 0usize;
    for mask in reading_order(choosers.len()) {
        // each candidate is an offset, a validation and a tessellation: a count (never a clock, so a result does not depend on the
        // machine) and the host's feature budget bound them; one candidate always runs
        if tried >= cap || (tried > 0 && ck_core::budget::expired()) {
            break;
        }
        tried += 1;
        let mut cand = b.clone();
        let mut res = Ok(());
        for (i, g) in plans.iter().enumerate() {
            let opt = choosers.iter().position(|&c| c == i).map_or(0, |k| (mask >> k) & 1);
            if let Err(e) = apply_group(&mut cand, g, opt) {
                res = Err(e);
                break;
            }
        }
        let r = res.and_then(|_| solve(&cand, src, &plans, del));
        match r {
            Ok(out) => {
                let dv = (move_face::volume(&out) - v0).abs();
                // equal change of volume: the lower reading number wins, as when they ran in that order
                if best.as_ref().map_or(true, |(d, _)| dv < *d || (dv == *d && mask < best_mask)) {
                    best = Some((dv, out));
                    best_mask = mask;
                }
            }
            Err(e) => {
                if first_err.is_none() {
                    first_err = Some(e);
                }
            }
        }
    }
    match best {
        Some((_, out)) => Ok(out),
        None => {
            let mut e = first_err.unwrap();
            if tried < total {
                e.detail = format!("{} (stopped after {tried} of {total} readings)", e.detail);
            }
            Err(e)
        }
    }
}

/// The order the pairing readings of `n` gaps are tried in: the first reading, then the ones that differ from it in the fewest gaps
/// (one gap read the other way, then two, ...), lowest numbers first. When a big body or the budget stops the search early, the
/// readings tried are the likeliest ones.
fn reading_order(n: usize) -> Vec<usize> {
    let mut v: Vec<usize> = (0..1usize << n).collect();
    v.sort_by_key(|m| (m.count_ones(), *m));
    v
}

/// Most pairing candidates (each a full offset, validation and tessellation) built for a body of `faces` faces: all 16 readings of
/// four gaps on an ordinary part, [`BIG_CANDIDATES`] above the size at which a refused fillet's size search is also reduced.
pub fn candidate_cap(faces: usize) -> usize {
    if faces > super::max_size::big_body_faces() {
        BIG_CANDIDATES
    } else {
        16
    }
}

/// Candidates tried on a big body (see [`candidate_cap`]).
pub const BIG_CANDIDATES: usize = 4;

/// The names of the neighbours around the gaps (for the refusal).
fn neighbour_names(b: &Body, plans: &[Group]) -> Vec<String> {
    let mut out: Vec<String> = vec![];
    for g in plans {
        for l in &g.loops {
            for &f in &l.faces {
                let n = name(b, f);
                if !out.contains(&n) {
                    out.push(n);
                }
            }
        }
    }
    out
}

/// Re-solve the corners and edges on the kept surfaces and check the result.
fn solve(cand: &Body, src: &Body, plans: &[Group], _del: &[FaceId]) -> Result<Body, HealError> {
    let blockers = neighbour_names(src, plans);
    let gap = |detail: String| HealError::gap(detail, blockers.clone());
    // only holes dropped from the faces round them (through-hole walls, whole bosses, pockets): no corner or edge moved, so
    // the body is complete as it is and nothing is re-solved. Re-solving would run every face of the part through the offset
    // machinery, which a part with faces it cannot take (tolerant or free-form ones far from the holes) then refuses.
    if plans.iter().all(|g| matches!(g.plan[0], Plan::DropLoops)) {
        return check_healed(cand.clone(), src, &gap);
    }
    // rings glued between faces turned about one axis (a round deleted from the rim of a puck or a post): the
    // faces meet in a circle found in their common half-section, exactly
    if plans.iter().all(|g| matches!(g.plan[0], Plan::DropLoops | Plan::Band)) {
        if let Some(out) = close_coaxial_bands(cand, src, plans) {
            if let Ok(out) = check_healed(out, src, &gap) {
                return Ok(out);
            }
        }
    }
    // runs glued between two edges on the same plane or cylinder (a shaft flat or open slot deleted):
    // project the collapsed ends onto the adjacent rim curves and run the seam along the shared surface
    if plans.iter().all(|g| matches!(g.plan[0], Plan::DropLoops | Plan::Runs(_))) {
        if let Some(out) = close_same_surface_runs(cand) {
            if let Ok(out) = check_healed(out, src, &gap) {
                return Ok(out);
            }
        }
    }
    let unrolled = ck_ops::offset::single_lap_body(cand);
    let mut out = ck_ops::offset::offset_body(&unrolled, &|_| 0.0).map_err(|e| {
        gap(format!(
            "the neighbouring faces do not meet where the deleted faces were ({})",
            e.detail.clone().unwrap_or_else(|| e.code.to_string())
        ))
    })?;
    // the old pcurves only pick the lap on a periodic face (a seam's second side sits one period over)
    move_face::restore_pcurves(&mut out, &unrolled);
    check_healed(out, src, &gap)
}

/// A face's surface as a curve in the half-section of a surface of revolution about the axis `(o, z)`: `(ρ, h)` with `ρ`
/// the distance from the axis and `h` the height along it. `None` when the surface is not turned about that axis.
#[derive(Clone, Copy, Debug)]
enum Meridian {
    /// The points `p + t d`.
    Line { p: (f64, f64), d: (f64, f64) },
    Circle { c: (f64, f64), r: f64 },
}

fn meridian(s: &Surface, o: ck_geom::Vec3, z: ck_geom::Vec3, eps: f64) -> Option<Meridian> {
    let on_axis = |fo: ck_geom::Vec3, fz: ck_geom::Vec3| fz.cross(z).len() < 1e-9 && (fo - o).cross(z).len() < eps;
    let h = |fo: ck_geom::Vec3| (fo - o).dot(z);
    match s {
        Surface::Plane { frame } if frame.z.cross(z).len() < 1e-9 => Some(Meridian::Line { p: (0.0, h(frame.o)), d: (1.0, 0.0) }),
        Surface::Cylinder { frame, r } if on_axis(frame.o, frame.z) => Some(Meridian::Line { p: (*r, 0.0), d: (0.0, 1.0) }),
        Surface::Cone { frame, r, semi_angle } if on_axis(frame.o, frame.z) => {
            Some(Meridian::Line { p: (*r, h(frame.o)), d: (semi_angle.tan(), frame.z.dot(z).signum()) })
        }
        Surface::Torus { frame, major, minor } if on_axis(frame.o, frame.z) => Some(Meridian::Circle { c: (*major, h(frame.o)), r: *minor }),
        Surface::Sphere { frame, r } if (frame.o - o).cross(z).len() < eps => Some(Meridian::Circle { c: (0.0, h(frame.o)), r: *r }),
        _ => None,
    }
}

/// Where two half-section curves cross (`ρ > 0` only).
fn meridian_crossings(a: Meridian, b: Meridian) -> Vec<(f64, f64)> {
    use Meridian::*;
    let line_circle = |p: (f64, f64), d: (f64, f64), c: (f64, f64), r: f64| -> Vec<(f64, f64)> {
        let (fx, fy) = (p.0 - c.0, p.1 - c.1);
        let (qa, qb, qc) = (d.0 * d.0 + d.1 * d.1, 2.0 * (fx * d.0 + fy * d.1), fx * fx + fy * fy - r * r);
        let disc = qb * qb - 4.0 * qa * qc;
        if disc < -1e-12 * (qb * qb).max(1.0) {
            return vec![];
        }
        let s = disc.max(0.0).sqrt();
        [(-qb - s) / (2.0 * qa), (-qb + s) / (2.0 * qa)].iter().map(|&t| (p.0 + t * d.0, p.1 + t * d.1)).collect()
    };
    let pts = match (a, b) {
        (Line { p: p1, d: d1 }, Line { p: p2, d: d2 }) => {
            let det = d1.0 * (-d2.1) - d1.1 * (-d2.0);
            if det.abs() < 1e-12 {
                vec![]
            } else {
                let (rx, ry) = (p2.0 - p1.0, p2.1 - p1.1);
                let t = (rx * (-d2.1) - ry * (-d2.0)) / det;
                vec![(p1.0 + t * d1.0, p1.1 + t * d1.1)]
            }
        }
        (Line { p, d }, Circle { c, r }) | (Circle { c, r }, Line { p, d }) => line_circle(p, d, c, r),
        (Circle { c: c1, r: r1 }, Circle { c: c2, r: r2 }) => {
            let (dx, dy) = (c2.0 - c1.0, c2.1 - c1.1);
            let dd = (dx * dx + dy * dy).sqrt();
            if dd < 1e-12 || dd > r1 + r2 + 1e-12 || dd < (r1 - r2).abs() - 1e-12 {
                vec![]
            } else {
                let a = (r1 * r1 - r2 * r2 + dd * dd) / (2.0 * dd);
                let hh = (r1 * r1 - a * a).max(0.0).sqrt();
                let (mx, my) = (c1.0 + a * dx / dd, c1.1 + a * dy / dd);
                vec![(mx - hh * dy / dd, my + hh * dx / dd), (mx + hh * dy / dd, my - hh * dx / dd)]
            }
        }
    };
    pts.into_iter().filter(|p| p.0 > 1e-9).collect()
}

/// Close every glued ring of `plans` exactly when the two faces it joins are turned about the ring's own axis: their
/// half-sections cross at the corner the ring must move to (the crossing nearest the two old rings), the ring's edges
/// become that circle, and the seams and other edges that end on it are run on or cut back to it. `None` when a ring is
/// not of that kind (the offset machinery then closes it).
fn close_coaxial_bands(cand: &Body, src: &Body, plans: &[Group]) -> Option<Body> {
    let mut out = cand.clone();
    let mut moved: Vec<(VertexId, ck_geom::Vec3)> = vec![];
    let mut rings: Vec<EdgeId> = vec![];
    for g in plans {
        if !matches!(g.plan[0], Plan::Band) {
            continue;
        }
        let (fa, fb) = (g.loops[0].faces[0], g.loops[1].faces[0]);
        // a sphere whose polar axis is not the ring's axis is rejected by `meridian` below and left to the offset machinery
        if fa == fb {
            return None;
        }
        // the old rings, for the crossing nearest to them
        let ring_of = |l: &GapLoop| -> Option<ck_geom::Vec3> {
            let e = src.edge(src.coedge(l.coedges[0]).edge);
            let Curve::Circle { frame, r } = &e.curve else { return None };
            Some(frame.o + frame.x * *r)
        };
        let glued: Vec<EdgeId> = cand.edge_ids().filter(|&e| {
            let fs = cand.edge_faces(e);
            fs.len() == 2 && fs.contains(&fa) && fs.contains(&fb)
        }).collect();
        let Curve::Circle { frame: f0, .. } = &cand.edge(*glued.first()?).curve else { return None };
        let (o, z) = (f0.o, f0.z);
        let r0 = cand.edge(glued[0]).curve.eval(0.0).dist(o);
        let eps = 1e-7 * (1.0 + r0);
        // Fillet trim circles on curved surfaces can carry ~1e-5 chord/axis noise across
        // split arcs; allow up to 1e-4 when matching the old ring, then project every
        // replaced arc onto the exact new circle and snap shared vertex parameters.
        let ring_tol = 1e-4 * (1.0 + r0);
        if glued.iter().any(|&e| match &cand.edge(e).curve {
            Curve::Circle { frame, .. } => frame.z.cross(z).len() > 1e-5 || (frame.o - o).cross(z).len() > ring_tol,
            _ => true,
        }) {
            return None;
        }
        let (ma, mb) = (meridian(&cand.face(fa).surface, o, z, ring_tol)?, meridian(&cand.face(fb).surface, o, z, ring_tol)?);
        let half = |p: ck_geom::Vec3| ((p - o).cross(z).len(), (p - o).dot(z));
        let (pa, pb) = (half(ring_of(&g.loops[0])?), half(ring_of(&g.loops[1])?));
        let mid = (0.5 * (pa.0 + pb.0), 0.5 * (pa.1 + pb.1));
        let reach = (pa.0 - pb.0).hypot(pa.1 - pb.1);
        let best = meridian_crossings(ma, mb)
            .into_iter()
            .min_by(|p, q| (p.0 - mid.0).hypot(p.1 - mid.1).total_cmp(&(q.0 - mid.0).hypot(q.1 - mid.1)))?;
        // the faces must meet near where the deleted faces were, not across the part
        if (best.0 - mid.0).hypot(best.1 - mid.1) > 4.0 * reach + eps {
            return None;
        }
        for &e in &glued {
            let ed = out.edges[e.idx()].clone();
            let Curve::Circle { frame, .. } = ed.curve else { unreachable!() };
            let nz = if frame.z.dot(z) >= 0.0 { z } else { -z };
            let nx = (frame.x - nz * frame.x.dot(nz)).try_normalize()?;
            let nf = ck_geom::Frame { o: o + z * best.1, x: nx, y: nz.cross(nx), z: nz };
            let curve = Curve::Circle { frame: nf, r: best.0 };
            let mut nt = (ed.t0, ed.t1);
            let snap_t = |q: ck_geom::Vec3, near: f64| -> f64 {
                let d = q - nf.o;
                let a = d.dot(nf.y).atan2(d.dot(nf.x));
                let tau = std::f64::consts::TAU;
                a + ((near - a) / tau).round() * tau
            };
            for (end_i, (v, t)) in [(ed.v0, ed.t0), (ed.v1, ed.t1)].into_iter().enumerate() {
                let p = curve.eval(t);
                match moved.iter().find(|(w, _)| *w == v) {
                    Some((_, q)) if q.dist(p) > ring_tol => return None,
                    Some((_, q)) => {
                        let qt = snap_t(*q, t);
                        if end_i == 0 { nt.0 = qt; } else { nt.1 = qt; }
                    }
                    None => moved.push((v, p)),
                }
            }
            if !(nt.1 > nt.0) {
                return None;
            }
            out.edges[e.idx()].curve = curve;
            out.edges[e.idx()].t0 = nt.0;
            out.edges[e.idx()].t1 = nt.1;
            rings.push(e);
        }
    }
    if rings.is_empty() {
        return None;
    }
    for &(v, p) in &moved {
        out.vertices[v.idx()].p = p;
    }
    // every other edge that ends on a moved corner runs on (or back) along its own curve to it
    for e in out.edge_ids().collect::<Vec<_>>() {
        if rings.contains(&e) {
            continue;
        }
        let ed = out.edge(e).clone();
        let at0 = moved.iter().find(|(v, _)| *v == ed.v0).map(|x| x.1);
        let at1 = moved.iter().find(|(v, _)| *v == ed.v1).map(|x| x.1);
        if at0.is_none() && at1.is_none() {
            continue;
        }
        let param = |p: ck_geom::Vec3, near: f64| -> Option<f64> {
            match &ed.curve {
                Curve::Line { o, d } => Some((p - *o).dot(*d) / d.len2()),
                Curve::Circle { frame, r } => {
                    let q = p - frame.o;
                    if q.dot(frame.z).abs() > 1e-7 * (1.0 + r) || (q.len() - r).abs() > 1e-7 * (1.0 + r) {
                        return None;
                    }
                    let a = q.dot(frame.y).atan2(q.dot(frame.x));
                    let tau = std::f64::consts::TAU;
                    Some(a + ((near - a) / tau).round() * tau)
                }
                _ => None,
            }
        };
        let mut nt = (ed.t0, ed.t1);
        if let Some(p) = at0 {
            nt.0 = param(p, ed.t0)?;
        }
        if let Some(p) = at1 {
            nt.1 = param(p, ed.t1)?;
        }
        if !(nt.1 > nt.0) {
            return None;
        }
        let ed2 = &mut out.edges[e.idx()];
        ed2.t0 = nt.0;
        ed2.t1 = nt.1;
        if ed2.curve.eval(nt.0).dist(out.vertices[ed.v0.idx()].p) > 1e-7 || out.edges[e.idx()].curve.eval(nt.1).dist(out.vertices[ed.v1.idx()].p) > 1e-7 {
            return None;
        }
    }
    // the pcurves of edges that moved are found again (the old ones only pick the lap on a periodic face)
    for c in 0..out.coedges.len() {
        let ed = out.edge(out.coedges[c].edge);
        if moved.iter().any(|(v, _)| *v == ed.v0 || *v == ed.v1) {
            out.coedges[c].pcurve = None;
        }
    }
    move_face::restore_pcurves(&mut out, cand);
    // A sphere face whose polar axis is not the ring's axis and that had no seam edge
    // before healing can extend past its own poles when the ring moves (e.g. a ball on
    // a plate whose root fillet trimmed it at or above its poles). In `(u, v)` the moved
    // ring then bounds the complement cap (negative signed uv area), so it becomes a hole
    // inside a newly added full-domain meridian seam loop.
    for g in plans {
        if !matches!(g.plan[0], Plan::Band) {
            continue;
        }
        for f in [g.loops[0].faces[0], g.loops[1].faces[0]] {
            let Surface::Sphere { frame, r } = out.face(f).surface.clone() else { continue };
            if out.face_edges(f).iter().any(|&e| out.is_seam(e)) {
                continue;
            }
            let sense = out.face(f).sense;
            let ring_lp = match out.face(f).loops.first().copied() {
                Some(lp) if out.face(f).loops.len() == 1 => lp,
                _ => continue,
            };
            // Re-fit ring pcurves directly on [0, 2pi) without inheriting stale pre-heal laps
            // across the poles, so all arcs of the moved ring sit on one continuous sheet.
            let ring_cs = out.lp(ring_lp).coedges.clone();
            for &cid in &ring_cs {
                let ed = out.edge(out.coedge(cid).edge).clone();
                if let Some(pc) = ck_geom::pcurve::exact_pcurve(&out.face(f).surface, &ed.curve, super::TOL * 10.0)
                    .or_else(|| ck_geom::pcurve::pcurve_of_dense(&out.face(f).surface, &ed.curve, ed.t0, ed.t1, super::TOL, super::TOL).ok())
                {
                    out.coedges[cid.idx()].pcurve = Some(pc);
                }
            }
            let area = ck_topo::orient::loop_uv_area(&out, ring_lp);
            let sg = if sense { 1.0 } else { -1.0 };
            if area * sg < -1e-6 {
                let p_lo = frame.o - frame.z * r;
                let p_hi = frame.o + frame.z * r;
                let v_lo = out.add_vertex(p_lo);
                let v_hi = out.add_vertex(p_hi);
                let seam_frame = ck_geom::Frame { o: frame.o, x: frame.x, y: frame.z, z: frame.x.cross(frame.z) };
                let seam_curve = Curve::Circle { frame: seam_frame, r };
                let seam_edge = out.add_edge(seam_curve, -std::f64::consts::FRAC_PI_2, std::f64::consts::FRAC_PI_2, v_lo, v_hi);
                let seam_lp = out.add_loop(f);
                // Move seam_lp to index 0 (outer loop) before the hole ring_lp.
                out.faces[f.idx()].loops.pop();
                out.faces[f.idx()].loops.insert(0, seam_lp);
                let pc0 = ck_geom::curve2::Curve2::Line { o: ck_geom::Vec2::new(0.0, 0.0), d: ck_geom::Vec2::new(0.0, 1.0) };
                let pc2 = ck_geom::curve2::Curve2::Line { o: ck_geom::Vec2::new(std::f64::consts::TAU, 0.0), d: ck_geom::Vec2::new(0.0, 1.0) };
                if sense {
                    out.add_coedge(seam_lp, seam_edge, false, Some(pc2));
                    out.add_coedge(seam_lp, seam_edge, true, Some(pc0));
                } else {
                    out.add_coedge(seam_lp, seam_edge, false, Some(pc0));
                    out.add_coedge(seam_lp, seam_edge, true, Some(pc2));
                }
            }
        }
    }
    Some(out)
}

fn same_surface(a: &Surface, b: &Surface) -> bool {
    match (a, b) {
        (Surface::Plane { frame: fa }, Surface::Plane { frame: fb }) => {
            fa.z.cross(fb.z).len() < 1e-9 && (fb.o - fa.o).dot(fa.z).abs() < 1e-7
        }
        (Surface::Cylinder { frame: fa, r: ra }, Surface::Cylinder { frame: fb, r: rb }) => {
            (ra - rb).abs() < 1e-7 && fa.z.cross(fb.z).len() < 1e-9 && (fb.o - fa.o).cross(fa.z).len() < 1e-7
        }
        _ => false,
    }
}

/// Close glued runs whose two sides lie on the same plane or cylinder (e.g. a deleted shaft flat or open slot):
/// the collapsed end vertices only have two distinct incident surfaces, so `offset_body` cannot intersect 3 surfaces
/// to place them. Project each collapsed end onto its incident rim curve (line or circle), re-seat the seam line
/// along the shared surface, and trim the incident rim edges to meet there.
fn close_same_surface_runs(cand: &Body) -> Option<Body> {
    let mut out = cand.clone();
    // Find glued seam edges: edges whose two coedges lie on the same plane/cylinder AND at least one endpoint is off
    // an incident rim curve (so untouched seams elsewhere on the body are left alone).
    let mut seams: Vec<EdgeId> = vec![];
    for e in cand.edge_ids() {
        let cs = cand.edge_coedges(e);
        if cs.len() != 2 {
            continue;
        }
        let (fa, fb) = (cand.coedge_face(cs[0]), cand.coedge_face(cs[1]));
        if !same_surface(&cand.face(fa).surface, &cand.face(fb).surface) {
            continue;
        }
        let ed = cand.edge(e);
        let off = [ed.v0, ed.v1].iter().any(|&v| {
            let vp = cand.vertex(v).p;
            cand.edge_ids().any(|o| {
                if o == e {
                    return false;
                }
                let oe = cand.edge(o);
                (oe.v0 == v && oe.curve.eval(oe.t0).dist(vp) > 1e-6) || (oe.v1 == v && oe.curve.eval(oe.t1).dist(vp) > 1e-6)
            })
        });
        if off {
            seams.push(e);
        }
    }
    if seams.is_empty() {
        return None;
    }
    let project_on_curve = |c: &Curve, p: ck_geom::Vec3| -> Option<ck_geom::Vec3> {
        match c {
            Curve::Line { o, d } => {
                let l2 = d.len2();
                if l2 < 1e-18 {
                    return None;
                }
                Some(*o + *d * ((p - *o).dot(*d) / l2))
            }
            Curve::Circle { frame, r } => {
                let q = p - frame.o;
                let qp = q - frame.z * q.dot(frame.z);
                let l = qp.len();
                if l < 1e-12 {
                    return None;
                }
                Some(frame.o + qp * (*r / l))
            }
            _ => None,
        }
    };
    let mut moved: Vec<(VertexId, ck_geom::Vec3)> = vec![];
    for &se in &seams {
        let cs = cand.edge_coedges(se);
        let surf = &cand.face(cand.coedge_face(cs[0])).surface;
        let ed = cand.edge(se);
        for v in [ed.v0, ed.v1] {
            if moved.iter().any(|(w, _)| *w == v) {
                continue;
            }
            let vp = cand.vertex(v).p;
            // Find an incident rim edge (not a seam) and project `vp` onto its curve.
            let rim = cand.edge_ids().find(|&o| !seams.contains(&o) && (cand.edge(o).v0 == v || cand.edge(o).v1 == v))?;
            let p = project_on_curve(&cand.edge(rim).curve, vp)?;
            if surf.closest_point(p).2.dist(p) > 1e-6 {
                return None;
            }
            moved.push((v, p));
        }
    }
    for &(v, p) in &moved {
        out.vertices[v.idx()].p = p;
    }
    // Re-seat each seam edge as a straight line between its two moved endpoints, checking the midpoint lies on the surface.
    for &se in &seams {
        let cs = cand.edge_coedges(se);
        let surf = cand.face(cand.coedge_face(cs[0])).surface.clone();
        let (v0, v1) = (out.edge(se).v0, out.edge(se).v1);
        let (p0, p1) = (out.vertex(v0).p, out.vertex(v1).p);
        let len = p0.dist(p1);
        if len < 1e-7 {
            return None;
        }
        let mid = (p0 + p1).scale(0.5);
        if surf.closest_point(mid).2.dist(mid) > 1e-6 {
            return None;
        }
        let ed = &mut out.edges[se.idx()];
        ed.curve = Curve::Line { o: p0, d: (p1 - p0) * (1.0 / len) };
        ed.t0 = 0.0;
        ed.t1 = len;
    }
    // Trim/extend every non-seam edge incident to a moved vertex along its own curve.
    for e in out.edge_ids().collect::<Vec<_>>() {
        if seams.contains(&e) {
            continue;
        }
        let ed = out.edge(e).clone();
        let at0 = moved.iter().find(|(v, _)| *v == ed.v0).map(|x| x.1);
        let at1 = moved.iter().find(|(v, _)| *v == ed.v1).map(|x| x.1);
        if at0.is_none() && at1.is_none() {
            continue;
        }
        let param = |p: ck_geom::Vec3, near: f64| -> Option<f64> {
            match &ed.curve {
                Curve::Line { o, d } => Some((p - *o).dot(*d) / d.len2()),
                Curve::Circle { frame, r } => {
                    let q = p - frame.o;
                    if q.dot(frame.z).abs() > 1e-6 * (1.0 + r) || (q.len() - r).abs() > 1e-6 * (1.0 + r) {
                        return None;
                    }
                    let a = q.dot(frame.y).atan2(q.dot(frame.x));
                    let tau = std::f64::consts::TAU;
                    Some(a + ((near - a) / tau).round() * tau)
                }
                _ => None,
            }
        };
        let mut nt = (ed.t0, ed.t1);
        if let Some(p) = at0 {
            nt.0 = param(p, ed.t0)?;
        }
        if let Some(p) = at1 {
            nt.1 = param(p, ed.t1)?;
        }
        if ed.v0 == ed.v1 && matches!(ed.curve, Curve::Circle { .. }) {
            nt.1 = nt.0 + std::f64::consts::TAU;
        }
        if !(nt.1 > nt.0) {
            return None;
        }
        let ed2 = &mut out.edges[e.idx()];
        ed2.t0 = nt.0;
        ed2.t1 = nt.1;
        if ed2.curve.eval(nt.0).dist(out.vertices[ed.v0.idx()].p) > 1e-6 || out.edges[e.idx()].curve.eval(nt.1).dist(out.vertices[ed.v1.idx()].p) > 1e-6 {
            return None;
        }
    }
    for c in 0..out.coedges.len() {
        let e = out.coedges[c].edge;
        let ed = out.edge(e);
        if seams.contains(&e) || moved.iter().any(|(v, _)| *v == ed.v0 || *v == ed.v1) {
            out.coedges[c].pcurve = None;
        }
    }
    move_face::restore_pcurves(&mut out, cand);
    // When a seam edge joins a cylinder face to itself (`fa == fb`), set exact unwrapped `(u, v)` pcurves
    // on the seam and its full-circle rims so the two seam coedges sit `2*pi` apart in `u`.
    for &se in &seams {
        let cs = out.edge_coedges(se);
        if cs.len() != 2 || out.coedge_face(cs[0]) != out.coedge_face(cs[1]) {
            continue;
        }
        let f = out.coedge_face(cs[0]);
        let Surface::Cylinder { frame, .. } = out.face(f).surface.clone() else { continue };
        let sense = out.face(f).sense;
        let ed = out.edge(se).clone();
        let (p0, p1) = (out.vertex(ed.v0).p, out.vertex(ed.v1).p);
        let q0 = p0 - frame.o;
        let u_seam = q0.dot(frame.y).atan2(q0.dot(frame.x));
        let z0 = q0.dot(frame.z);
        let dz = (p1 - p0).dot(frame.z) / p0.dist(p1);
        let tau = std::f64::consts::TAU;
        for &c in &cs {
            let goes_up = (dz > 0.0) ^ out.coedge(c).rev;
            let u = if goes_up == sense { u_seam + tau } else { u_seam };
            out.coedges[c.idx()].pcurve = Some(ck_geom::curve2::Curve2::Line {
                o: ck_geom::Vec2::new(u, z0),
                d: ck_geom::Vec2::new(0.0, dz),
            });
        }
        for &lp in &out.face(f).loops.clone() {
            for &c in &out.lp(lp).coedges.clone() {
                let e = out.coedge(c).edge;
                if e == se {
                    continue;
                }
                let re = out.edge(e).clone();
                if let Curve::Circle { frame: cf, .. } = &re.curve {
                    if re.v0 == re.v1 && (re.v0 == ed.v0 || re.v0 == ed.v1) {
                        let du = if cf.z.dot(frame.z) > 0.0 { 1.0 } else { -1.0 };
                        let u_start = if du > 0.0 { u_seam } else { u_seam + tau };
                        let zr = (cf.o - frame.o).dot(frame.z);
                        out.coedges[c.idx()].pcurve = Some(ck_geom::curve2::Curve2::Line {
                            o: ck_geom::Vec2::new(u_start - du * re.t0, zr),
                            d: ck_geom::Vec2::new(du, 0.0),
                        });
                    }
                }
            }
        }
    }
    Some(out)
}

/// The checks every healed body passes: edges that did not collapse, two faces at every edge, valid, closed when meshed, a
/// positive volume and as many lumps as before.
fn check_healed(out: Body, src: &Body, gap: &dyn Fn(String) -> HealError) -> Result<Body, HealError> {
    for e in out.edge_ids() {
        let ed = out.edge(e);
        let p = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
        if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) || !(ed.t1 - ed.t0 > 0.0) {
            return Err(gap("an edge of the healed body collapsed".into()));
        }
    }
    for e in out.edge_ids().collect::<Vec<EdgeId>>() {
        if out.edge_coedges(e).len() != 2 {
            return Err(gap("the healed faces do not all meet along shared edges".into()));
        }
    }
    let issues = ck_check::validate(&out, TOL);
    if !issues.is_empty() {
        let i = &issues[0];
        return Err(gap(format!("the healed body is not valid ({} {})", i.code, i.entity)));
    }
    // (memoised per face, bit-identical: the result's faces are meshed again for the view)
    let m = ck_tess::mesh::tessellate_memo(&out).mesh;
    if !ck_check::tessellation::check_mesh_why(&out, &m.positions, &m.tri_face, &m.failed, &m.failed_why).is_empty() {
        return Err(gap("the healed faces do not close into a solid".into()));
    }
    let v = move_face::volume(&out);
    if !v.is_finite() || v <= 0.0 {
        return Err(gap(format!("the healed body has a volume of {v:.3}")));
    }
    if out.lump_ids().count() != src.lump_ids().count() {
        return Err(gap("the healed body would fall into separate pieces".into()));
    }
    Ok(out)
}

/// Feature entry: resolve the faces of the solid and heal.
pub fn heal(body: &Body, ids: &[FaceId]) -> Result<Body, FeatureError> {
    heal_faces(body, ids).map_err(HealError::into_feature_error)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn readings_are_tried_fewest_flips_first() {
        assert_eq!(reading_order(0), vec![0]);
        assert_eq!(reading_order(2), vec![0, 1, 2, 3]);
        let o = reading_order(4);
        assert_eq!(&o[..5], &[0, 1, 2, 4, 8]);
        assert_eq!(o.len(), 16);
        assert!(o.windows(2).all(|w| w[0].count_ones() <= w[1].count_ones()));
        // the first four cover three of the four gaps, not just two as the plain counting order does
        assert_eq!(o[..4].iter().fold(0, |a, m| a | m), 0b0111);
    }

    #[test]
    fn a_big_body_gets_a_smaller_candidate_budget_and_an_ordinary_one_all_sixteen() {
        assert_eq!(candidate_cap(usize::MAX), BIG_CANDIDATES);
        assert!(BIG_CANDIDATES < 16);
        // up to four gaps with two readings each is 16 candidates: an ordinary part is never cut short
        assert_eq!(candidate_cap(1), 16);
    }
}
