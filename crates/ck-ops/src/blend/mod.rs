//! Fillets and chamfers (ck-ops/src/blend/*, 17 files in rs_paths.txt).
//!
//! Implemented (RECONSTRUCTED from oracle probes, not ported from the
//! 2 MB of rolling-ball C in march.rs / rolling.rs / stripe.rs ...):
//! [`build::fillet`] / [`build::chamfer`]: constant-radius fillets and
//! equal-distance chamfers along straight edges between planar faces and
//! along circle edges between coaxial plane / cylinder / cone faces
//! (convex / concave), blend faces `B<k>`, as a boolean with a tool (extruded
//! or revolved corner profile); multi-edge selections in rounds; and
//! [`vertex::chamfer_vertex`] (3-valent corner cut) and
//! [`corner::sphere_corner_tool`] (the `V<k>` sphere patch of three equal
//! fillets at a convex planar corner). [`freeform`]: rolling-ball fillets along
//! chains of free-form edges, also built as a boolean tool. Every result passes
//! [`validity`] before it is returned. The file layout is described in
//! docs/ck-ops-stubs.md; the oracle's own `cap`, `overlap`, `sheet`, `stripe` and
//! `surface` stages have no counterpart here (superseded by the tool + boolean
//! construction, or deferred).
//!
//! Feature-level codes (kernel.strings): `filletChamfer`, `filletType`,
//! `chamferType`, `chamferVertexEdges`, `nothingToBlend`, `missingEdge`,
//! `blendFailed`, `blendTooLarge`, `blendTooLargeMax`, `blendUnsupported`,
//! `blendCorner`, `blendOverflow`, `blendTangent`, `blendSmoothEdge`,
//! `blendNonManifold`, `blendWidthTooLarge(Max)`, `blendSize`,
//! `filletShape` ("largest radius that fits", ": radius … does not fit;
//! about …"). Detail strings: "edge between X shrinks to nothing", "the
//! chain through X runs into itself", "both must move by the same
//! distance", "edge of blend X is gone after an earlier blend",
//! "X collapses and cannot be removed", "blends overlap: a spring not in
//! its blend's face", "blends overlap: the blend of another edge consumed
//! the face beside the edge between X and Y" (`blendOverflow`: a pick an
//! earlier tool of the same blend took away), "the faces X and Y are tangent
//! all along the picked edge between them" (`blendUnsupported`: a smooth
//! pick, refused before any tool runs), "… spring leaves its face away from its edges"
//! (pinned: `F3.B0: spring leaves its face away from its edges` for r=30 on
//! a 10 mm box edge; a convex round or chamfer that runs off one face while its other contact stays on its own face is NOT
//! refused: it is built on the supports continued and cut from the body, with the warning `blendRanOffFace`), "a convex and a concave blended edge meet at …",
//! "… blended edges meet at …". A result that the joint guard (`guard.rs`) refuses carries `blendResultInvalid`
//! with the failing check (`extent`, `crossing`, `containment`, `sliver`) in `params.check`.
//! [`cross`]: the two edges of one strip face rounded with radii summing to more than its width build the intersection of
//! the two rounded profiles (a sharp crease); the feature warns `blendRoundsCross`. [`cross_multi`]: the same over several walls
//! of a prism at once (all top and bottom edges of a plate): two groups of picks, each built by the ordinary blend, intersected.

mod analytic;
#[doc(hidden)]
pub use analytic::set_no_floor_cut;
mod apply;
pub mod build;
pub mod chamfer_var;
mod chain;
pub mod cliff;
mod concave_vertex;
pub mod corner;
pub mod corner_g1;
pub mod corner_patch;
pub mod cross;
pub mod cross_multi;
mod diag;
pub mod dispatch;
mod ends;
mod find;
pub mod freeform;
mod inplace;
mod junction;
pub mod g2;
pub mod guard;
pub mod horn_corner;
pub mod interp;
mod layout;
pub mod mixed;
mod model;
pub mod overhang;
pub mod polytope;
mod radius_check;
pub use radius_check::{forget_unchecked, take_unchecked};
mod rim_reflex;
pub mod spline_rim;
mod spline_vertical;
mod rounds;
mod torus_corner;
pub mod validity;
pub mod vertex;

/// Feature error `{code, params:{detail?}}` (oracle: regen `errors[]`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BlendError {
    /// Extra error params (`blendG2TooLargeMax`: `max`, `shape`).
    pub params: Vec<(String, String)>,
    pub code: String,
    pub detail: Option<String>,
}

impl BlendError {
    pub fn code(c: &str) -> BlendError {
        BlendError { code: c.into(), detail: None, params: vec![] }
    }
    /// A build that came apart without saying why (the boolean did not close, or no blend face came out): no limit, no size,
    /// no advice. Another attempt's refusal of a built round says more.
    pub fn is_generic_failure(&self) -> bool {
        self.code == "blendFailed"
            && !self.params.iter().any(|(k, _)| k == "hint")
            && self.detail.as_deref().is_some_and(|d| ["check:", "select:", "sanity at tol", "no blend face in result"].iter().any(|p| d.starts_with(p)))
    }
    pub fn detail(c: &str, d: &str) -> BlendError {
        BlendError { code: c.into(), detail: Some(d.into()), params: vec![] }
    }
}

pub use build::fillet;
pub use rounds::{BLEND_BUILD_MS, BLEND_BUILD_WORK};
pub use dispatch::{path_log, reset_path_log, BlendPath, Decline, PathTrace};
