// Adapted from brepkit v2.129.15 (MIT OR Apache-2.0), crates/heal/src/fix/small_face.rs
// and crates/heal/src/fix/wireframe.rs (degenerate edge removal).
//! Degenerate edge and face removal. An edge shorter than the tolerance
//! whose ends were merged is dropped from every loop; a face left without
//! a loop is deleted (never the last face of a shell, as in brepkit).
//! A sliver face (two edges, next to no width) that lies on the same
//! surface as a neighbour is merged into that neighbour.

use crate::Fixed;
use ck_geom::Vec3;
use ck_topo::body::{Body, CoedgeId, EdgeId, FaceId};
use ck_topo::edit::{delete_face, gc};

pub fn remove_degenerate(b: &mut Body, tol: f64, out: &mut Vec<Fixed>) -> usize {
    let mut n = 0;
    let es: Vec<EdgeId> = b.edge_ids().collect();
    let mut touched: Vec<FaceId> = vec![];
    for e in es {
        if b.edge(e).v0 != b.edge(e).v1 {
            continue;
        }
        let len = b.edge_length(e);
        if len >= tol {
            continue;
        }
        for c in b.edge_coedges(e) {
            let l = b.coedge(c).lp;
            b.loops[l.idx()].coedges.retain(|&x| x != c);
            b.coedges[c.idx()].alive = false;
            let f = b.lp(l).face;
            if !touched.contains(&f) {
                touched.push(f);
            }
        }
        b.edges[e.idx()].alive = false;
        out.push(Fixed {
            code: "EDGE_REMOVED",
            entity: format!("edge#{}", e.idx()),
            detail: format!("degenerate edge (length {len:.3e} < {tol:.1e}) dropped"),
        });
        n += 1;
    }
    for &f in &touched {
        if !b.face(f).alive {
            continue;
        }
        let mut outer_gone = false;
        for (i, l) in b.face(f).loops.clone().into_iter().enumerate() {
            if b.lp(l).coedges.is_empty() {
                b.loops[l.idx()].alive = false;
                b.faces[f.idx()].loops.retain(|&x| x != l);
                outer_gone |= i == 0;
            }
        }
        if outer_gone || b.face(f).loops.is_empty() {
            let sh = b.face(f).shell;
            if b.shell(sh)
                .faces
                .iter()
                .filter(|&&g| b.face(g).alive)
                .count()
                > 1
            {
                out.push(Fixed {
                    code: "FACE_REMOVED",
                    entity: b.face_id_str(f),
                    detail: "small face collapsed below tolerance".into(),
                });
                delete_face(b, f);
                n += 1;
            }
        }
    }
    // zero-area bigons: a two-edge loop whose edges trace the same curve
    for f in touched {
        if !b.face(f).alive || b.face(f).loops.len() != 1 {
            continue;
        }
        let cs: Vec<_> = b.lp(b.face(f).loops[0]).coedges.iter().copied().filter(|&c| b.coedge(c).alive).collect();
        if cs.len() != 2 {
            continue;
        }
        let (ea, eb) = (b.coedge(cs[0]).edge, b.coedge(cs[1]).edge);
        let (a, c) = (b.edge(ea), b.edge(eb));
        let pair = |e: &ck_topo::body::Edge| (e.v0.min(e.v1), e.v0.max(e.v1));
        let sh = b.face(f).shell;
        if ea != eb && pair(a) == pair(c) && crate::sew::coincide(b, ea, eb, tol).is_some() && b.shell(sh).faces.iter().filter(|&&g| b.face(g).alive).count() > 1 {
            out.push(Fixed { code: "FACE_REMOVED", entity: b.face_id_str(f), detail: "zero-area two-edge face dropped".into() });
            delete_face(b, f);
            n += 1;
        }
    }
    gc(b);
    n
}

/// Widest two-edge face (mm) that [`merge_slivers`] takes for a leftover. The merge is exact whatever the width (see
/// there); the bound only says which faces are not meant to be faces of their own.
pub const SLIVER_WIDTH: f64 = 0.01;

/// Merge sliver faces into the neighbour they are a part of. A face with one loop of two edges between the same two
/// vertices, nowhere wider than [`SLIVER_WIDTH`], whose neighbour across one of the edges has the very same surface and
/// sense, is a strip of that surface between two curves that run along each other (a split line fitted twice). The edge
/// between the two faces is dropped and the neighbour takes the sliver's other edge, with the sliver's pcurve: no
/// geometry is moved and no tolerance changes, the two faces just become one. A sliver on a surface of its own is left
/// alone. The neighbour keeps its name and remembers the sliver's.
pub fn merge_slivers(b: &mut Body, out: &mut Vec<Fixed>) -> usize {
    let mut n = 0;
    for f in b.face_ids().collect::<Vec<_>>() {
        if merge_sliver(b, f, out) {
            n += 1;
        }
    }
    if n > 0 {
        gc(b);
    }
    n
}

fn merge_sliver(b: &mut Body, f: FaceId, out: &mut Vec<Fixed>) -> bool {
    let face = b.face(f);
    if !face.alive || face.loops.len() != 1 {
        return false;
    }
    let lp = face.loops[0];
    let cs = b.lp(lp).coedges.clone();
    if cs.len() != 2 {
        return false;
    }
    let es = [b.coedge(cs[0]).edge, b.coedge(cs[1]).edge];
    let ends = |e: EdgeId| (b.edge(e).v0.min(b.edge(e).v1), b.edge(e).v0.max(b.edge(e).v1));
    if es[0] == es[1] || ends(es[0]) != ends(es[1]) || ends(es[0]).0 == ends(es[0]).1 {
        return false;
    }
    if es.iter().any(|&e| b.edge_coedges(e).len() != 2) {
        return false;
    }
    let other = |e: EdgeId| b.edge_coedges(e).into_iter().find(|&c| b.coedge_face(c) != f);
    let (Some(o0), Some(o1)) = (other(es[0]), other(es[1])) else { return false };
    // the neighbour of one edge only: a face on both sides would be left with the sliver as a slit
    if b.coedge_face(o0) == b.coedge_face(o1) {
        return false;
    }
    // `drop`: the edge shared with the same-surface neighbour; `keep`: the sliver's other edge
    let Some((drop, keep)) = [(0, o0), (1, o1)].into_iter().find_map(|(i, o)| {
        let g = b.face(b.coedge_face(o));
        (g.sense == face.sense && g.surface == face.surface).then_some((i, 1 - i))
    }) else {
        return false;
    };
    let theirs = if drop == 0 { o0 } else { o1 };
    let mine = cs[keep];
    // the two faces must run the same way along their new common boundary
    if b.coedge_start(mine) != b.coedge_start(theirs) || width(b, es[0], es[1]) > SLIVER_WIDTH {
        return false;
    }
    // two curves that run along each other can also bound all the rest of a closed surface
    let len = b.edge_length(es[0]).max(b.edge_length(es[1]));
    if !(ck_topo::mass::face_area(b, f).abs() <= 2.0 * SLIVER_WIDTH * len) {
        return false;
    }
    // on a closed surface the sliver's pcurve must be on the same turn as the one it replaces
    let mid = |c: CoedgeId| {
        let e = b.edge(b.coedge(c).edge);
        b.coedge_uv(c, 0.5 * (e.t0 + e.t1), None)
    };
    let (pu, pv) = ck_geom::pcurve::closed_periods(&face.surface);
    let d = mid(mine) - mid(theirs);
    if pu.is_some_and(|p| d.x.abs() > 0.5 * p) || pv.is_some_and(|p| d.y.abs() > 0.5 * p) {
        return false;
    }

    let g = b.coedge_face(theirs);
    let (dropped, kept, gl) = (es[drop], es[keep], b.coedge(theirs).lp);
    let (name, absorbed) = (b.face_id_str(f), b.face(f).absorbed.clone());
    for c in &mut b.loops[gl.idx()].coedges {
        if *c == theirs {
            *c = mine;
        }
    }
    b.coedges[mine.idx()].lp = gl;
    b.loops[lp.idx()].coedges.retain(|&c| c != mine);
    b.coedges[theirs.idx()].alive = false;
    b.edges[dropped.idx()].coedges.retain(|&c| c != theirs);
    out.push(Fixed {
        code: "SLIVER_MERGED",
        entity: name.clone(),
        detail: format!("sliver face merged into {} (same surface): edge#{} stands for edge#{}", b.face_id_str(g), kept.idx(), dropped.idx()),
    });
    for a in std::iter::once(name).chain(absorbed) {
        if !b.faces[g.idx()].absorbed.contains(&a) {
            b.faces[g.idx()].absorbed.push(a);
        }
    }
    // takes the sliver's loop and its coedge on the dropped edge; `merge_slivers` collects the edge
    delete_face(b, f);
    true
}

/// The widest gap (mm) between two edges: from samples of each to the polyline of the other.
fn width(b: &Body, ea: EdgeId, eb: EdgeId) -> f64 {
    let points = |e: EdgeId, n: usize| -> Vec<Vec3> {
        let ed = b.edge(e);
        (0..=n).map(|i| ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * i as f64 / n as f64)).collect()
    };
    let far = |from: EdgeId, to: EdgeId| {
        let line = points(to, 512);
        let mut worst = 0.0f64;
        for p in points(from, 64) {
            let near = line.windows(2).map(|s| {
                let (d, w) = (s[1] - s[0], p - s[0]);
                let t = if d.dot(d) > 0.0 { (w.dot(d) / d.dot(d)).clamp(0.0, 1.0) } else { 0.0 };
                (w - d * t).len()
            });
            worst = worst.max(near.fold(f64::INFINITY, f64::min));
            if worst > SLIVER_WIDTH {
                break;
            }
        }
        worst
    };
    far(ea, eb).max(far(eb, ea))
}
