// Adapted from brepkit v2.129.15 (MIT OR Apache-2.0), crates/check/src/validate/edge.rs
//! Vertex-on-curve and edge-on-surface (pcurve vs 3D curve) deviation.

use crate::{edge_ent, face_ent, Issue};
use ck_topo::body::Body;

/// Largest distance from the edge curve to the faces that use it, over `n`+1
/// samples per coedge (pcurve evaluation when the coedge has one, else
/// closest-point projection).
pub fn face_deviation(b: &Body, e: ck_topo::body::EdgeId, n: usize) -> f64 {
    let ed = b.edge(e);
    let mut dev: f64 = 0.0;
    for c in b.edge_coedges(e) {
        let surf = &b.face(b.coedge_face(c)).surface;
        let mut prev = None;
        for k in 0..=n {
            let t = ed.t0 + (ed.t1 - ed.t0) * k as f64 / n as f64;
            let uv = b.coedge_uv(c, t, prev);
            prev = Some(uv);
            dev = dev.max(surf.eval(uv.x, uv.y).dist(ed.curve.eval(t)));
        }
    }
    dev
}

/// Distance of the edge's two vertices to its curve ends.
pub fn vertex_deviation(b: &Body, e: ck_topo::body::EdgeId) -> [f64; 2] {
    let ed = b.edge(e);
    [b.vertex(ed.v0).p.dist(ed.curve.eval(ed.t0)), b.vertex(ed.v1).p.dist(ed.curve.eval(ed.t1))]
}

pub fn check(b: &Body, tol: f64, cap: f64, ctl: &crate::Ctl, out: &mut Vec<Issue>) {
    check_with(b, tol, cap, false, ctl, out)
}

/// Twice the exact area of analytic face `f` over its boundary length: the face's width (a band 0.01 across gives about
/// 0.01). Infinite for any other face, and for one without boundary or area.
pub fn face_width(b: &Body, f: ck_topo::body::FaceId) -> f64 {
    use ck_geom::surface::Surface;
    if !matches!(b.face(f).surface, Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } | Surface::Torus { .. }) {
        return f64::INFINITY;
    }
    let rim: f64 = b.face_edges(f).into_iter().map(|e| b.edge_length(e)).sum();
    let area = ck_topo::mass::face_integral_vpoly::<1>(b, f, 1, &|_, n| [n.len()])[0].abs();
    let w = 2.0 * area / rim;
    if w.is_finite() && w > 0.0 {
        w
    } else {
        f64::INFINITY
    }
}

/// 64 ulp of a coordinate, relative to its size.
const ROUND: f64 = 64.0 * f64::EPSILON;

/// [`check`]; `narrow` (the `validate` request, not the central check of a regen) also holds an edge to within 2e-4
/// of the width of each analytic face it bounds that is narrower than the display chord (a hundredth let a 0.01 inner round
/// whose minor radius was made 0.0101, its edges 1e-4 off a face 1.57e-2 wide, pass with its volume 0.103 mm3 off, and a
/// thousandth the same round moved 1e-5 along its axis). The plain bound grows with the
/// distance from the origin (10 tol (1 + |p|): 1.8e-4 to 3.8e-4 for a part 17 to 38 from it) and so can exceed a narrow face
/// itself: an inner round 1e-4 in radius whose surface was moved 1e-5 off its edges, or given a 10 percent larger radius,
/// passed it, and the display mesh cannot see a face that narrow. Such a face's edges must lie on it to 2e-4 of its
/// own width, or to the precision fitted curves are made to (1e-9 of the part's size: a section fitted on a part 76 m across
/// is good to 7.6e-5), whichever is larger, and never less than the rounding of a point at its distance from the origin
/// (64 ulp), so that moving a body does not change the verdict. (A face wider than the chord is seen by the mesh; far from
/// the origin a fitted section of a sound body runs 0.14 off a face 8.8 wide.)
pub fn check_with(b: &Body, tol: f64, cap: f64, narrow: bool, ctl: &crate::Ctl, out: &mut Vec<Issue>) {
    // per face (by index): its width, worked out the first time an edge of it is off it by more than rounding
    let mut width: Vec<Option<f64>> = vec![None; if narrow { b.faces.len() } else { 0 }];
    // the fit precision, and the display chord (`ck_tess::mesh::body_tol`: 4e-4 of the box diagonal, at least 1e-3)
    let (fit, chord) = if narrow {
        let (lo, hi) = b.bbox();
        let d = (hi - lo).len();
        if d.is_finite() {
            (1e-9 * d, (4e-4 * d).max(1e-3))
        } else {
            (0.0, 0.0)
        }
    } else {
        (0.0, 0.0)
    };
    for e in b.edge_ids() {
        if ctl.poll() {
            return;
        }
        let ed = b.edge(e);
        if !(ed.t1 > ed.t0) {
            out.push(Issue { code: "EDGE_RANGE", entity: edge_ent(b, e), detail: format!("t0={} >= t1={}", ed.t0, ed.t1) });
            continue;
        }
        let scale = 1.0 + ed.curve.eval(ed.t0).len();
        // a tolerant edge (set by ck_heal) may deviate up to its own tolerance
        if ed.tol > cap {
            out.push(Issue { code: "EDGE_TOLERANCE_EXCEEDED", entity: edge_ent(b, e), detail: format!("edge tolerance {:.3e} exceeds the cap {cap:.3e}", ed.tol) });
        }
        let lim = (tol * scale * 10.0).max(ed.tol);
        for (v, t, w) in [(ed.v0, ed.t0, "start"), (ed.v1, ed.t1, "end")] {
            let vt = b.vertex(v).tol;
            if vt > cap {
                out.push(Issue { code: "VERTEX_TOLERANCE_EXCEEDED", entity: edge_ent(b, e), detail: format!("vertex tolerance {vt:.3e} exceeds the cap {cap:.3e}") });
            }
            let d = b.vertex(v).p.dist(ed.curve.eval(t));
            if d > lim.max(vt) {
                out.push(Issue { code: "VERTEX_OFF_CURVE", entity: edge_ent(b, e), detail: format!("{w} vertex {d:.3e} off curve") });
            }
        }
        if b.edge_length(e) < tol {
            out.push(Issue { code: "EDGE_DEGENERATE", entity: edge_ent(b, e), detail: "zero-length edge".into() });
        }
        for c in b.edge_coedges(e) {
            let f = b.coedge_face(c);
            let surf = &b.face(f).surface;
            let mut dev: f64 = 0.0;
            let mut prev = None;
            for k in 0..=8 {
                let t = ed.t0 + (ed.t1 - ed.t0) * k as f64 / 8.0;
                let uv = b.coedge_uv(c, t, prev);
                prev = Some(uv);
                dev = dev.max(surf.eval(uv.x, uv.y).dist(ed.curve.eval(t)));
            }
            let what = if b.coedge(c).pcurve.is_some() { "pcurve" } else { "projection" };
            if dev > lim.max(1e-6 * scale).max(ed.tol) {
                out.push(Issue {
                    code: "EDGE_OFF_SURFACE",
                    entity: face_ent(b, f),
                    detail: format!("{} {what} deviates {dev:.3e}", edge_ent(b, e)),
                });
            } else if narrow && dev > (ROUND * scale).max(fit) && dev > ed.tol {
                let w = *width[f.idx()].get_or_insert_with(|| face_width(b, f));
                if w < chord && dev > (w / 5000.0).max(fit).max(ROUND * scale) {
                    out.push(Issue {
                        code: "EDGE_OFF_SURFACE",
                        entity: face_ent(b, f),
                        detail: format!("{} {what} deviates {dev:.3e}, over 2e-4 of the face's width {w:.3e}", edge_ent(b, e)),
                    });
                }
            }
        }
    }
}
