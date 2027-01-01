//! Pieces of one face whose numbers a rebuild gives by chance.
//!
//! A rebuild numbers the pieces of a split face (`~1`, `~2`) by the mean of the corners along their rims. One of these corners may
//! only cut a curve in two, at a place that a march came upon ([`crate::conform::Free::cut`]); it moves the mean, so where two pieces lie
//! about equally far along x, the next rebuild may number them the other way round. The shape is right, but a frame cannot know the names.
//! Only asked where a rebuild did cut a curve elsewhere ([`crate::conform::strays`]).

use crate::conform::Free;
use ck_topo::body::*;

/// Means nearer than this count as equal in a rebuild (mm).
const EQUAL: f64 = 1e-9;

/// The pairs of pieces of one face of `b` of which one has such a corner on its rim.
pub fn pairs(b: &Body, free: &[Free]) -> Vec<(FaceId, FaceId)> {
    let mut touched = vec![false; b.faces.len()];
    for f in free.iter().filter(|f| f.cut != [false; 2]) {
        f.c.iter().for_each(|&c| touched[b.coedge_face(c).idx()] = true);
    }
    let base = |f: FaceId| {
        let n = &b.face(f).name;
        (n.feature.clone(), format!("{:?}", n.role), n.suffix.clone())
    };
    let pieces: Vec<_> = b.face_ids().filter(|&f| b.face(f).name.region.is_some()).map(|f| (f, base(f))).collect();
    let mut out = vec![];
    for (i, (f, x)) in pieces.iter().enumerate() {
        for (g, y) in &pieces[i + 1..] {
            if x == y && (touched[f.idx()] || touched[g.idx()]) {
                out.push((*f, *g));
            }
        }
    }
    out
}

/// Whether a rebuild may number any of `pairs` either way round.
pub fn any(b: &Body, free: &[Free], pairs: &[(FaceId, FaceId)]) -> bool {
    pairs.iter().any(|&t| unsure(b, free, t))
}

/// Whether a rebuild may number the two pieces either way round.
fn unsure(b: &Body, free: &[Free], (f, g): (FaceId, FaceId)) -> bool {
    let (Some(x), Some(y)) = (means(b, free, f), means(b, free, g)) else { return true };
    for ((a, z), (c, d)) in x.into_iter().zip(y) {
        if z + EQUAL < c || d + EQUAL < a {
            return false;
        }
        if z - a > EQUAL || d - c > EQUAL {
            return true;
        }
    }
    false
}

/// Between what the mean of the corners along the outer rim of `f` may be, for each axis.
fn means(b: &Body, free: &[Free], f: FaceId) -> Option<[(f64, f64); 3]> {
    let l = b.lp(*b.face(f).loops.first()?);
    let cut = |v: VertexId| free.iter().any(|f| f.cut[0] && b.edge(f.e).v0 == v || f.cut[1] && b.edge(f.e).v1 == v);
    let mut sum = [(0.0, 0.0); 3];
    for &c in &l.coedges {
        let ce = b.coedge(c);
        let ed = b.edge(ce.edge);
        let v = if ce.rev { ed.v1 } else { ed.v0 };
        // (a corner that only cuts may be anywhere along the pieces beside it)
        let ps: Vec<_> = if cut(v) {
            let on = free.iter().filter(|f| f.cut != [false; 2] && (b.edge(f.e).v0 == v || b.edge(f.e).v1 == v));
            on.flat_map(|f| (0..=16).map(|i| b.edge(f.e).curve.eval(i as f64 / 16.0))).collect()
        } else {
            vec![b.vertex(v).p]
        };
        for (k, s) in sum.iter_mut().enumerate() {
            let at = |p: &ck_geom::Vec3| [p.x, p.y, p.z][k];
            s.0 += ps.iter().map(at).fold(f64::INFINITY, f64::min);
            s.1 += ps.iter().map(at).fold(f64::NEG_INFINITY, f64::max);
        }
    }
    let n = l.coedges.len() as f64;
    Some(sum.map(|(a, z)| (a / n, z / n)))
}
