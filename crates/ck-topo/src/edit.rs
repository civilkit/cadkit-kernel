//! Local topology edits (first pass): split edge, split face by a curve,
//! delete face, merge coplanar faces.

use crate::body::{Body, CoedgeId, Coedge, EdgeId, FaceId, FaceName, LoopId, VertexId};
use crate::make::plane_pcurve;
use crate::orient::fix_planar_loops;
use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::surface::Surface;
use ck_geom::Vec2;

/// Split edge `e` at parameter `t` (t0 < t < t1). The original edge keeps
/// [t0, t]; returns (new vertex, new edge [t, t1]). Every coedge of `e`
/// gets a partner coedge inserted next to it in its loop.
pub fn split_edge(b: &mut Body, e: EdgeId, t: f64) -> (VertexId, EdgeId) {
    let (curve, v1) = {
        let ed = b.edge(e);
        (ed.curve.clone(), ed.v1)
    };
    let p = curve.eval(t);
    let v = b.add_vertex(p);
    let t1 = b.edge(e).t1;
    b.edges[e.idx()].t1 = t;
    b.edges[e.idx()].v1 = v;
    let ne = b.add_edge(curve, t, t1, v, v1);
    let et = b.edge(e).tol;
    b.edges[ne.idx()].tol = et;
    b.vertices[v.idx()].tol = et;
    for c in b.edge_coedges(e) {
        let ce = b.coedge(c).clone();
        b.coedges.push(Coedge { edge: ne, rev: ce.rev, lp: ce.lp, pcurve: ce.pcurve.clone(), alive: true });
        let nc = CoedgeId(b.coedges.len() as u32 - 1);
        b.edges[ne.idx()].coedges.push(nc);
        let lc = &mut b.loops[ce.lp.idx()].coedges;
        let pos = lc.iter().position(|&x| x == c).unwrap();
        // forward: c (t0..t) then nc (t..t1); reversed: nc (t1..t) then c
        if ce.rev {
            lc.insert(pos, nc);
        } else {
            lc.insert(pos + 1, nc);
        }
    }
    (v, ne)
}

/// Undo the splits that divide nothing: a vertex between two edges alone that run on along one curve, between the same two
/// faces (the point an extruded circle started at, left on a rim after a cut took the seam away). The edge that arrives
/// there goes on to the end of the other, which is dropped. Returns how many were joined.
pub fn join_split_edges(b: &mut Body) -> usize {
    let mut joined = 0;
    for v in b.vertex_ids().collect::<Vec<_>>() {
        let at: Vec<EdgeId> = b.edge_ids().filter(|&e| b.edge(e).v0 == v || b.edge(e).v1 == v).collect();
        let [x, y] = at[..] else { continue };
        let (e, g) = if b.edge(x).v1 == v { (x, y) } else { (y, x) };
        let (ed, go) = (b.edge(e).clone(), b.edge(g).clone());
        // (one arrives, the other leaves, and together they are not a ring: a ring needs its vertex)
        if ed.v1 != v || go.v0 != v || ed.v0 == v || go.v1 == v || ed.v0 == go.v1 {
            continue;
        }
        let (mut fe, mut fg) = (b.edge_faces(e), b.edge_faces(g));
        fe.sort();
        fg.sort();
        if fe != fg || b.is_seam(e) || b.is_seam(g) {
            continue;
        }
        let by = ed.curve.period().map_or(0.0, |p| ((ed.t1 - go.t0) / p).round() * p);
        let size = 1.0 + b.vertex(v).p.len();
        let end = go.t1 + by;
        let on = |k: usize| {
            let t = go.t0 + (go.t1 - go.t0) * k as f64 / 4.0;
            ed.curve.eval(t + by).dist(go.curve.eval(t)) < 1e-9 * size
        };
        if (ed.t1 - go.t0 - by).abs() > 1e-9 * (1.0 + ed.t1.abs()) || !(0..=4).all(on) {
            continue;
        }
        // (a coedge's parameter curve serves the longer edge when it runs on into the other's)
        let (ce, cg) = (b.edge_coedges(e), b.edge_coedges(g));
        for &c in &ce {
            let surf = &b.face(b.coedge_face(c)).surface;
            let fits = b.coedge(c).pcurve.as_ref().is_some_and(|p| {
                (1..=4).all(|k| {
                    let t = go.t0 + by + (go.t1 - go.t0) * k as f64 / 4.0;
                    let uv = p.eval(t);
                    surf.eval(uv.x, uv.y).dist(ed.curve.eval(t)) < 1e-7 * size
                })
            });
            if !fits {
                b.coedges[c.idx()].pcurve = None;
            }
        }
        for o in cg {
            let lp = b.coedge(o).lp;
            b.loops[lp.idx()].coedges.retain(|&x| x != o);
            b.coedges[o.idx()].alive = false;
        }
        b.edges[e.idx()].t1 = end;
        b.edges[e.idx()].v1 = go.v1;
        b.edges[e.idx()].tol = ed.tol.max(go.tol);
        b.edges[g.idx()].alive = false;
        b.vertices[v.idx()].alive = false;
        joined += 1;
    }
    joined
}

/// Reverse a LINE edge's parameterisation (t -> -t): swaps its vertices,
/// flips its coedges and their (line) pcurves. Returns false if `e` is not
/// a line or carries a non-line pcurve.
pub fn reverse_line_edge(b: &mut Body, e: EdgeId) -> bool {
    let cs = b.edge_coedges(e);
    if !matches!(b.edge(e).curve, Curve::Line { .. })
        || cs.iter().any(|&c| matches!(b.coedge(c).pcurve, Some(ref p) if !matches!(p, Curve2::Line { .. })))
    {
        return false;
    }
    let ed = &mut b.edges[e.idx()];
    if let Curve::Line { o, d } = ed.curve {
        ed.curve = Curve::Line { o, d: -d };
    }
    let (t0, t1) = (ed.t0, ed.t1);
    ed.t0 = -t1;
    ed.t1 = -t0;
    std::mem::swap(&mut ed.v0, &mut ed.v1);
    for c in cs {
        let ce = &mut b.coedges[c.idx()];
        ce.rev = !ce.rev;
        if let Some(Curve2::Line { o, d }) = ce.pcurve {
            ce.pcurve = Some(Curve2::Line { o, d: -d });
        }
    }
    true
}

/// Delete a face (leaves its edges open). Edges / vertices left unused
/// are flagged dead.
pub fn delete_face(b: &mut Body, f: FaceId) {
    if !b.faces[f.idx()].alive {
        return;
    }
    b.faces[f.idx()].alive = false;
    let sh = b.faces[f.idx()].shell;
    b.shells[sh.idx()].faces.retain(|&x| x != f);
    for l in b.faces[f.idx()].loops.clone() {
        b.loops[l.idx()].alive = false;
        for c in b.loops[l.idx()].coedges.clone() {
            b.coedges[c.idx()].alive = false;
        }
    }
    gc(b);
}

/// Flag edges without live coedges and vertices without live edges dead.
pub fn gc(b: &mut Body) {
    for i in 0..b.edges.len() {
        if b.edges[i].alive && b.edge_coedges(EdgeId(i as u32)).is_empty() {
            b.edges[i].alive = false;
        }
    }
    let mut used = vec![false; b.vertices.len()];
    for e in b.edge_ids() {
        used[b.edge(e).v0.idx()] = true;
        used[b.edge(e).v1.idx()] = true;
    }
    for (i, u) in used.into_iter().enumerate() {
        if !u {
            b.vertices[i].alive = false;
        }
    }
}

/// Collapse every edge shorter than `lim` into one vertex at its midpoint, dropping the edge
/// from both loops: the slivers a boolean leaves where a face touches another tangentially
/// (a cylinder whose top line lies in a plane meets it in a micrometre arc). An edge is kept
/// when its loop would drop below three edges, when it is closed, or when another edge joins
/// the same two vertices. Returns how many edges were collapsed.
pub fn collapse_short_edges(b: &mut Body, lim: f64) -> usize {
    let mut n = 0;
    for i in 0..b.edges.len() {
        let e = EdgeId(i as u32);
        if !b.edges[i].alive || !(b.edge_length(e) < lim) {
            continue;
        }
        let (v0, v1) = (b.edges[i].v0, b.edges[i].v1);
        if v0 == v1 {
            continue;
        }
        let parallel = b.edge_ids().any(|g| g != e && ((b.edge(g).v0 == v0 && b.edge(g).v1 == v1) || (b.edge(g).v0 == v1 && b.edge(g).v1 == v0)));
        let cs = b.edge_coedges(e);
        let short_loop = cs.iter().any(|&c| b.loops[b.coedges[c.idx()].lp.idx()].coedges.iter().filter(|&&x| b.coedges[x.idx()].alive).count() < 3);
        if parallel || short_loop {
            continue;
        }
        b.vertices[v0.idx()].p = (b.vertices[v0.idx()].p + b.vertices[v1.idx()].p).scale(0.5);
        for ed in b.edges.iter_mut() {
            if ed.v0 == v1 {
                ed.v0 = v0;
            }
            if ed.v1 == v1 {
                ed.v1 = v0;
            }
        }
        for c in cs {
            b.coedges[c.idx()].alive = false;
            let lp = b.coedges[c.idx()].lp;
            b.loops[lp.idx()].coedges.retain(|&x| x != c);
        }
        b.edges[i].alive = false;
        b.vertices[v1.idx()].alive = false;
        n += 1;
    }
    n
}

/// Split face `f` with a new edge `curve[t0,t1]` from vertex `va` (at t0)
/// to `vb` (at t1); both must lie on the same loop of `f`. The original
/// face keeps the part containing the loop run va→vb; the other part
/// becomes a new face named `name` (same surface/sense). `pc` = the new
/// edge's pcurve on the surface (computed for planes when None).
#[allow(clippy::too_many_arguments)]
pub fn split_face(
    b: &mut Body,
    f: FaceId,
    va: VertexId,
    vb: VertexId,
    curve: Curve,
    t0: f64,
    t1: f64,
    pc: Option<Curve2>,
    name: FaceName,
) -> Result<(EdgeId, FaceId), String> {
    let loops = b.face(f).loops.clone();
    let (li, i, j) = loops
        .iter()
        .enumerate()
        .find_map(|(k, &l)| {
            let cs = &b.lp(l).coedges;
            let i = cs.iter().position(|&c| b.coedge_start(c) == va)?;
            let j = cs.iter().position(|&c| b.coedge_start(c) == vb)?;
            Some((k, i, j))
        })
        .ok_or_else(|| "splitFaceVerticesNotOnLoop".to_string())?; // GUESS: error string
    let l = loops[li];
    let cs = b.lp(l).coedges.clone();
    let n = cs.len();
    let run = |from: usize, to: usize| -> Vec<CoedgeId> {
        let mut out = vec![];
        let mut k = from;
        while k != to {
            out.push(cs[k]);
            k = (k + 1) % n;
        }
        out
    };
    let (run1, run2) = (run(i, j), run(j, i));
    let pc = pc.or_else(|| match &b.face(f).surface {
        Surface::Plane { frame } => plane_pcurve(frame, &curve),
        _ => None,
    });
    let e = b.add_edge(curve, t0, t1, va, vb);
    // loop 1 (stays on f): run1 then e reversed
    b.loops[l.idx()].coedges = run1;
    b.add_coedge(l, e, true, pc.clone());
    // loop 2 (new face): run2 then e forward
    let (surf, sense, shell) = {
        let fc = b.face(f);
        (fc.surface.clone(), fc.sense, fc.shell)
    };
    let nf = b.add_face(shell, surf, sense, name);
    let nl = b.add_loop(nf);
    for c in run2 {
        b.coedges[c.idx()].lp = nl;
        b.loops[nl.idx()].coedges.push(c);
    }
    b.add_coedge(nl, e, false, pc);
    // re-home inner loops that fall inside the new face (uv test)
    let poly2 = loop_uv_polygon(b, nl);
    for &h in loops.iter().filter(|&&x| x != l) {
        let probe = loop_uv_polygon(b, h)[0];
        if point_in_poly(probe, &poly2) {
            b.faces[f.idx()].loops.retain(|&x| x != h);
            b.faces[nf.idx()].loops.push(h);
            b.loops[h.idx()].face = nf;
        }
    }
    Ok((e, nf))
}

fn loop_uv_polygon(b: &Body, l: LoopId) -> Vec<Vec2> {
    let mut out = vec![];
    let mut prev = None;
    for &c in &b.lp(l).coedges {
        let (ta, tb) = b.coedge_params(c);
        for k in 0..8 {
            let uv = b.coedge_uv(c, ta + (tb - ta) * k as f64 / 8.0, prev);
            prev = Some(uv);
            out.push(uv);
        }
    }
    out
}

fn point_in_poly(p: Vec2, poly: &[Vec2]) -> bool {
    let mut inside = false;
    let n = poly.len();
    for i in 0..n {
        let (a, c) = (poly[i], poly[(i + 1) % n]);
        if (a.y > p.y) != (c.y > p.y) && p.x < a.x + (p.y - a.y) * (c.x - a.x) / (c.y - a.y) {
            inside = !inside;
        }
    }
    inside
}

/// Merge pairs of adjacent coplanar planar faces (same plane, same outward
/// normal, same shell). The lower face id survives (keeps its name).
/// Returns the number of merges.
pub fn merge_coplanar(b: &mut Body, tol: f64) -> usize {
    let mut merges = 0;
    loop {
        let mut pair = None;
        'search: for e in b.edge_ids() {
            let fs = b.edge_faces(e);
            if fs.len() != 2 {
                continue;
            }
            let (f, g) = (fs[0].min(fs[1]), fs[0].max(fs[1]));
            if b.face(f).shell != b.face(g).shell {
                continue;
            }
            if let (Surface::Plane { frame: pf }, Surface::Plane { frame: pg }) = (&b.face(f).surface, &b.face(g).surface) {
                let nf = b.planar_normal(f);
                let ng = b.planar_normal(g);
                if nf.dot(ng) > 1.0 - 1e-12 && (pg.o - pf.o).dot(pf.z).abs() < tol {
                    pair = Some((f, g));
                    break 'search;
                }
            }
        }
        let Some((f, g)) = pair else { break };
        merge_faces(b, f, g);
        merges += 1;
    }
    merges
}

/// Merge planar face `g` into coplanar face `f` (removing shared edges).
pub fn merge_faces(b: &mut Body, f: FaceId, g: FaceId) {
    let frame = match &b.face(f).surface {
        Surface::Plane { frame } => *frame,
        _ => return,
    };
    // drop shared edges
    for e in b.face_edges(g) {
        let fs = b.edge_faces(e);
        if fs.len() == 2 && fs.contains(&f) && fs.contains(&g) {
            for c in b.edge_coedges(e) {
                b.coedges[c.idx()].alive = false;
            }
            b.edges[e.idx()].alive = false;
        }
    }
    // collect remaining coedges of both faces
    let mut pool: Vec<CoedgeId> = vec![];
    for &face in &[f, g] {
        for l in b.face(face).loops.clone() {
            b.loops[l.idx()].alive = false;
            pool.extend(b.lp(l).coedges.iter().copied().filter(|&c| b.coedges[c.idx()].alive));
        }
    }
    for &c in &pool {
        if b.coedge_face(c) == g {
            let e = b.coedge(c).edge;
            b.coedges[c.idx()].pcurve = plane_pcurve(&frame, &b.edge(e).curve.clone());
        }
    }
    b.faces[f.idx()].loops.clear();
    // re-trace loops by chaining end -> start
    let mut used = vec![false; pool.len()];
    for s in 0..pool.len() {
        if used[s] {
            continue;
        }
        let nl = b.add_loop(f);
        let mut k = s;
        loop {
            used[k] = true;
            let c = pool[k];
            b.coedges[c.idx()].lp = nl;
            b.loops[nl.idx()].coedges.push(c);
            let end = b.coedge_end(c);
            match (0..pool.len()).find(|&m| !used[m] && b.coedge_start(pool[m]) == end) {
                Some(m) => k = m,
                None => break,
            }
        }
    }
    b.faces[g.idx()].alive = false;
    let sh = b.face(g).shell;
    b.shells[sh.idx()].faces.retain(|&x| x != g);
    fix_planar_loops(b, f);
    gc(b);
}

/// The vertices and edges of `dst`, a body an operation built from `src`, that the operation did not touch: vertices at the
/// place of one of `src` (to 1e-6) where the same surfaces meet, and edges with the end points and the midpoint of an edge of
/// `src` that end at two such vertices. An edge the operation cut short still ends at its far corner as it did, so that corner
/// and the other edges there are untouched. A clean-up of the result leaves these as they are.
pub fn untouched(src: &Body, dst: &Body) -> (std::collections::HashSet<VertexId>, std::collections::HashSet<EdgeId>) {
    use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
    let around = |b: &Body| {
        let mut at: BTreeMap<VertexId, BTreeSet<FaceId>> = BTreeMap::new();
        for e in b.edge_ids() {
            for v in [b.edge(e).v0, b.edge(e).v1] {
                at.entry(v).or_default().extend(b.edge_faces(e));
            }
        }
        at
    };
    let mut old: HashMap<PointKey, Vec<BTreeSet<FaceId>>> = HashMap::new();
    for (v, fs) in around(src) {
        old.entry(point_key(src.vertex(v).p)).or_default().push(fs);
    }
    let mut known: HashMap<(FaceId, FaceId), bool> = HashMap::new();
    let mut same = |f: FaceId, g: FaceId| *known.entry((f, g)).or_insert_with(|| src.face(f).surface == dst.face(g).surface);
    let mut verts = HashSet::new();
    for (v, gs) in around(dst) {
        let Some(at) = old.get(&point_key(dst.vertex(v).p)) else { continue };
        // each face of the one corner has its own face of the other
        if at.iter().any(|fs| {
            let mut left: Vec<FaceId> = fs.iter().copied().collect();
            fs.len() == gs.len() && gs.iter().all(|&g| left.iter().position(|&f| same(f, g)).map(|i| left.swap_remove(i)).is_some())
        }) {
            verts.insert(v);
        }
    }
    let keys: HashSet<_> = src.edge_ids().map(|e| edge_key(src, e)).collect();
    let whole = |e: &EdgeId| verts.contains(&dst.edge(*e).v0) && verts.contains(&dst.edge(*e).v1) && keys.contains(&edge_key(dst, *e));
    let edges = dst.edge_ids().filter(whole).collect();
    (verts, edges)
}

type PointKey = (i64, i64, i64);

fn point_key(p: ck_geom::Vec3) -> PointKey {
    ((p.x * 1e6).round() as i64, (p.y * 1e6).round() as i64, (p.z * 1e6).round() as i64)
}

/// An edge by its end points and its midpoint, whichever way it runs.
fn edge_key(b: &Body, e: EdgeId) -> (PointKey, PointKey, PointKey) {
    let ed = b.edge(e);
    let (a, c) = (point_key(b.vertex(ed.v0).p), point_key(b.vertex(ed.v1).p));
    (a.min(c), a.max(c), point_key(ed.curve.eval(0.5 * (ed.t0 + ed.t1))))
}

/// Give the edges of `dst` the tolerance of the edge of `src` that has the same two end points and the same midpoint (to 1e-6),
/// and its vertices the tolerance of the vertex of `src` at the same place: an operation that rebuilds a body (a boolean, a
/// blend) drops the tolerances `src` recorded (a shelled loft's creases lie a few 1e-4 off their faces, a corner of an imported
/// solid up to 1e-2 off the ends of its edges), and an edge or a corner it left untouched is as far off as it was. So is a piece
/// of an edge it cut in two, and an edge that ends on such a piece stops as far short of it as the piece is off their common
/// face. Edges and vertices that match nothing (new, moved) keep their own. Returns how many received a tolerance.
pub fn carry_tols(src: &Body, dst: &mut Body) -> usize {
    use std::collections::HashMap;
    let mut n = 0;
    let mut at: HashMap<_, f64> = HashMap::new();
    for v in src.vertex_ids().map(|v| src.vertex(v)).filter(|v| v.tol > 0.0) {
        let t = at.entry(point_key(v.p)).or_insert(0.0);
        *t = t.max(v.tol);
    }
    if !at.is_empty() {
        for v in dst.vertex_ids().collect::<Vec<_>>() {
            if let Some(&t) = at.get(&point_key(dst.vertex(v).p)).filter(|&&t| t > dst.vertex(v).tol) {
                dst.vertices[v.idx()].tol = t;
                n += 1;
            }
        }
    }
    let mut tols: HashMap<_, f64> = HashMap::new();
    for e in src.edge_ids() {
        if src.edge(e).tol > 0.0 {
            let t = tols.entry(edge_key(src, e)).or_insert(0.0);
            *t = t.max(src.edge(e).tol);
        }
    }
    if tols.is_empty() {
        return n;
    }
    let curve_key = |c: &Curve| {
        let mut key = vec![];
        c.push_key(&mut key);
        key
    };
    // (a piece keeps its edge's curve; a line or a circle can carry edges with nothing to do with each other)
    let mut cut: HashMap<_, (f64, f64, f64)> = HashMap::new();
    for ed in src.edge_ids().map(|e| src.edge(e)).filter(|ed| ed.tol > 0.0 && matches!(ed.curve, Curve::BSpline(_))) {
        cut.entry(curve_key(&ed.curve)).or_insert((ed.t0, ed.t1, ed.tol));
    }
    let mut ends: HashMap<VertexId, f64> = HashMap::new();
    for e in dst.edge_ids().collect::<Vec<_>>() {
        let ed = dst.edge(e);
        let piece = || matches!(ed.curve, Curve::BSpline(_)).then(|| cut.get(&curve_key(&ed.curve))).flatten().filter(|c| ed.t0 >= c.0 && ed.t1 <= c.1);
        let whole = tols.get(&edge_key(dst, e)).copied();
        let Some(t) = whole.or_else(|| piece().map(|c| c.2)) else { continue };
        if whole.is_none() {
            for v in [ed.v0, ed.v1] {
                let m = ends.entry(v).or_insert(0.0);
                *m = m.max(t);
            }
        }
        if t > ed.tol {
            dst.edges[e.idx()].tol = t;
            n += 1;
        }
    }
    if ends.is_empty() {
        return n;
    }
    let mut short: HashMap<VertexId, f64> = HashMap::new();
    for ed in dst.edge_ids().map(|e| dst.edge(e)) {
        for (v, t) in [(ed.v0, ed.t0), (ed.v1, ed.t1)] {
            if ends.contains_key(&v) {
                let m = short.entry(v).or_insert(0.0);
                *m = m.max(dst.vertex(v).p.dist(ed.curve.eval(t)));
            }
        }
    }
    for (v, d) in short {
        // (no farther than a cut at a slant takes it)
        if d > 1e-6 && d > dst.vertex(v).tol && d <= 4.0 * ends[&v] {
            dst.vertices[v.idx()].tol = d * 1.05;
            n += 1;
        }
    }
    n
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::check::check;
    use crate::make::tests::box_body;
    use crate::mass::mass_props;
    use ck_geom::Vec3;

    #[test]
    fn split_edge_keeps_validity_and_mass() {
        let mut b = box_body();
        let e = b.wire_edges()[4]; // C0|S.e1 bottom edge (0,0,0)->(40,0,0)
        let (v, ne) = split_edge(&mut b, e, 15.0);
        assert!(check(&b, 1e-9).is_empty(), "{:?}", check(&b, 1e-9));
        assert!(b.vertex(v).p.dist(Vec3::new(15.0, 0.0, 0.0)) < 1e-12);
        assert_eq!(b.edge_faces(ne).len(), 2);
        assert!((mass_props(&b).volume - 8000.0).abs() < 1e-9);
    }

    #[test]
    fn split_then_merge_face() {
        let mut b = box_body();
        // split the C1 cap (y=10) along x=15 by first splitting its two long edges
        let es = b.wire_edges();
        let (e_a, e_b) = (es[5], es[9]); // C1|e1 (0,10,0)->(40,10,0), C1|e3 (40,10,-20)->(0,10,-20)
        let (va, _) = split_edge(&mut b, e_a, 15.0);
        let (vb, _) = split_edge(&mut b, e_b, 25.0);
        let c = Curve::line_through(b.vertex(vb).p, b.vertex(va).p);
        let len = b.vertex(va).p.dist(b.vertex(vb).p);
        let (_, nf) = split_face(&mut b, FaceId(1), vb, va, c, 0.0, len, None, FaceName::cap("F2", 1, Some(2))).unwrap();
        assert!(check(&b, 1e-9).is_empty(), "{:?}", check(&b, 1e-9));
        assert_eq!(b.num_faces(), 7);
        assert!((mass_props(&b).volume - 8000.0).abs() < 1e-9);
        assert!((mass_props(&b).area - 2800.0).abs() < 1e-9);
        assert_eq!(b.face_id_str(nf), "F2.C1~2");
        assert_eq!(merge_coplanar(&mut b, 1e-9), 1);
        assert_eq!(b.num_faces(), 6);
        assert!(check(&b, 1e-9).is_empty(), "{:?}", check(&b, 1e-9));
        assert!((mass_props(&b).volume - 8000.0).abs() < 1e-9);
    }

    #[test]
    fn delete_face_opens_body() {
        let mut b = box_body();
        delete_face(&mut b, FaceId(1));
        assert_eq!(b.num_faces(), 5);
        assert_eq!(b.wire_edges().len(), 12);
    }
}
