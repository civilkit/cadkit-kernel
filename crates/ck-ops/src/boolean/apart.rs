//! Whether two solids share no volume, proved from their geometry alone: what an intersect that found nothing may say
//! (`intersectNoOverlap`) instead of that the shared part could not be computed.
//!
//! Proved when a plane separates them ([`crate::separation`]; touching within the tolerance counts as apart), or when
//! no face of one comes near a face of the other (each pair of faces separated the same way, by their support bounds)
//! and neither lies inside the other (a point of each boundary is outside the other solid: boundaries that do not meet
//! leave the solids nested or apart). A tool in the cavity of a hollow body is apart by the second rule.

use crate::contain::{Containment, Loc};
use crate::separation::{face_support, separation};
use ck_core::linalg::Vec3;
use ck_topo::body::{Body, FaceId};

/// Most face pairs the second rule examines (beyond that, nothing is proved).
const MAX_PAIRS: usize = 200_000;

/// `a` and `b` share no volume (see the module comment). `false` means not proved, not that they overlap.
pub fn proven_apart(a: &Body, b: &Body, tol: f64) -> bool {
    if a.num_faces() == 0 || b.num_faces() == 0 {
        return true;
    }
    if separation(a, b).is_some_and(|s| s.gap >= -tol) {
        return true;
    }
    boundaries_apart(a, b, tol) && outside_each_other(a, b, tol)
}

const AXES: [Vec3; 3] = [Vec3 { x: 1.0, y: 0.0, z: 0.0 }, Vec3 { x: 0.0, y: 1.0, z: 0.0 }, Vec3 { x: 0.0, y: 0.0, z: 1.0 }];

/// The face's proved box: `[max along +x, +y, +z, max along -x, -y, -z]`.
fn face_box(b: &Body, f: FaceId) -> Option<[f64; 6]> {
    let mut out = [0.0; 6];
    for (i, n) in AXES.iter().enumerate() {
        out[i] = face_support(b, f, *n)?;
        out[i + 3] = face_support(b, f, -*n)?;
    }
    Some(out)
}

/// The face's unit normal when it is planar.
fn plane_normal(b: &Body, f: FaceId) -> Option<Vec3> {
    match &b.face(f).surface {
        ck_geom::surface::Surface::Plane { frame } => Some(frame.z),
        _ => None,
    }
}

/// No face of `a` reaches a face of `b`: every pair is separated (to within `tol`) along an axis, a planar face's
/// normal, or the line between the centres of their boxes.
fn boundaries_apart(a: &Body, b: &Body, tol: f64) -> bool {
    let fa: Vec<FaceId> = a.face_ids().collect();
    let fb: Vec<FaceId> = b.face_ids().collect();
    if fa.len().saturating_mul(fb.len()) > MAX_PAIRS {
        return false;
    }
    let boxes = |x: &Body, fs: &[FaceId]| -> Option<Vec<[f64; 6]>> { fs.iter().map(|&f| face_box(x, f)).collect() };
    let (Some(ba), Some(bb)) = (boxes(a, &fa), boxes(b, &fb)) else { return false };
    for (i, &f) in fa.iter().enumerate() {
        for (j, &g) in fb.iter().enumerate() {
            let (p, q) = (&ba[i], &bb[j]);
            // along each axis: b above a, or a above b
            if (0..3).any(|k| -q[k + 3] - p[k] >= -tol || -p[k + 3] - q[k] >= -tol) {
                continue;
            }
            let centre = |x: &[f64; 6]| Vec3::new(0.5 * (x[0] - x[3]), 0.5 * (x[1] - x[4]), 0.5 * (x[2] - x[5]));
            let mut dirs: Vec<Vec3> = vec![];
            dirs.extend(plane_normal(a, f));
            dirs.extend(plane_normal(b, g));
            let d = centre(q) - centre(p);
            if d.len() > 1e-300 {
                dirs.push(d.normalize());
            }
            let apart = dirs.iter().any(|&n| {
                [n, -n].iter().any(|&m| match (face_support(a, f, m), face_support(b, g, -m)) {
                    (Some(top), Some(neg_bottom)) => -neg_bottom - top >= -tol,
                    _ => false,
                })
            });
            if !apart {
                return false;
            }
        }
    }
    true
}

/// Points on the boundary of each solid (the middle of every edge, so every shell is asked) are outside the other, and
/// none is inside it. (Bodies of more than `MAX_EDGES` edges are not asked: nothing proved.)
fn outside_each_other(a: &Body, b: &Body, tol: f64) -> bool {
    const MAX_EDGES: usize = 4000;
    let one_way = |x: &Body, y: &Body| -> bool {
        // (a face with no edge would leave its shell unasked)
        if x.edge_ids().count() > MAX_EDGES || x.face_ids().any(|f| x.face_edges(f).is_empty()) {
            return false;
        }
        let c = Containment::new(y, tol);
        let mut out = false;
        for e in x.edge_ids() {
            let ed = x.edge(e);
            let p = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
            match c.classify_point(p, tol) {
                Loc::In => return false,
                Loc::Out => out = true,
                Loc::On => {}
            }
        }
        out
    };
    one_way(a, b) && one_way(b, a)
}
