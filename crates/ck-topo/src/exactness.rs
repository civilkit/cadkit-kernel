//! The exact-geometry invariant: an edge whose curve and face surface admit an exact pcurve (a line or a circle on a plane, a
//! generator or a coaxial circle on a cylinder, ...: `ck_geom::pcurve::exact_pcurve`) must keep it as an analytic `Curve2`
//! through booleans, offsets and lofts. A coedge that stores a sampled B-spline for such an edge has been "demoted": the
//! builders that need the exact form (the spline rim builder wants `Curve2::Line` with `o.x = 0, d = (1, 0)` on an extrusion wall)
//! then decline silently, which is how the boss-fillet bug hid. [`demoted_pcurves`] lists those coedges. It is a pure query
//! (nothing calls it in a release path); tests and the debug builds' checks call it.

use crate::body::{Body, CoedgeId, EdgeId, FaceId};
use ck_geom::curve2::Curve2;
use ck_geom::pcurve::exact_pcurve;

/// A coedge whose stored pcurve is a sampled B-spline although an exact one exists.
#[derive(Clone, Debug)]
pub struct Demotion {
    pub edge: EdgeId,
    pub coedge: CoedgeId,
    pub face: FaceId,
    /// e.g. `"line on extrusion"`: the edge's curve kind and the face's surface kind.
    pub what: String,
}

/// The demoted coedges of `b` (empty when the invariant holds). `tol` is the distance within which the edge must lie on the
/// face for the exact pcurve to exist (1e-7 is the kernel's own threshold for this).
pub fn demoted_pcurves(b: &Body, tol: f64) -> Vec<Demotion> {
    let mut out = vec![];
    for e in b.edge_ids() {
        for c in b.edge_coedges(e) {
            let co = b.coedge(c);
            let Some(Curve2::BSpline(_)) = &co.pcurve else { continue };
            let face = b.coedge_face(c);
            let surf = &b.face(face).surface;
            let ed = b.edge(e);
            if matches!(exact_pcurve(surf, &ed.curve, tol), Some(p) if !matches!(p, Curve2::BSpline(_))) {
                out.push(Demotion { edge: e, coedge: c, face, what: format!("{} on {}", ed.curve.kind(), surf.kind()) });
            }
        }
    }
    out
}

/// Debug builds only: panics, listing them, when `b` has demoted pcurves. A no-op in release builds.
pub fn debug_assert_exact(b: &Body, context: &str) {
    if cfg!(debug_assertions) {
        let d = demoted_pcurves(b, 1e-7);
        assert!(d.is_empty(), "{context}: {} exact pcurve(s) stored as sampled B-splines: {:?}", d.len(), d.iter().map(|x| x.what.as_str()).collect::<Vec<_>>());
    }
}
