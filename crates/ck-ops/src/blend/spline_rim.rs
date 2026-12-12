//! A round or chamfer on the rim of an extruded closed profile made of free-form curves (closed or open splines, ellipse-like
//! blobs, a D, a circle with a flat) and straight lines and arcs: built in place, with no tool and no boolean.
//!
//! The rim between a plane cap and a straight extruded wall is a plain geometry. With `C(t)` the rim (a curve on the cap plane),
//! `n(t)` its outward normal in that plane and `u` the unit direction from the rim into the wall (away from the cap):
//!
//! ```text
//!   wall contact   W(t) = C(t) + r u        (the rim moved down the wall: exact)
//!   corner         M(t) = C(t)
//!   cap contact    T(t) = C(t) - r n(t)     (the rim offset inward on the cap)
//!   round          S(t, w) = the quarter arc W - M - T  (rational quadratic, weights 1, 1/sqrt 2, 1), one arc per t
//!   chamfer        S(t, w) = the segment W - T
//! ```
//!
//! so the blend face is a tensor-product B-spline whose three control rows are curves of the profile: two of them exact, the
//! third (the offset) a piecewise cubic Hermite fit to a few 1e-7 mm. The topology is edited where it stands: the rim edge
//! becomes the wall contact edge, a new edge carries the cap contact, the seam edges between the wall's faces are shortened,
//! and each seam vertex is split into the wall vertex and the cap vertex.
//!
//! * At a tangent-continuous vertex the two are joined by the quarter-circle edge (the chamfer's straight edge) shared by the two
//!   neighbouring blend faces.
//! * At a sharp convex corner (a spline meeting a line at an angle, a mitre) the two blend faces cross: the edge between them is
//!   the intersection of the two strips, found by Newton's method on the strips' own formulas (the same function the surfaces are
//!   fitted to), and carried as an interpolating B-spline with its two pcurves; both cap contact edges end at the point where the
//!   two offset curves meet.
//! * A link that is an arc of radius equal to the size (a vertical edge rounded with the same radius as the rim) collapses its cap
//!   contact to the arc's centre: its blend face is a spherical triangle.
//!
//! The pattern is recognised first (`None` hands the selection to the other builders): every edge of the cap's outer loop a
//! B-spline on a straight extruded wall perpendicular to the cap, a straight line on a plane wall, or an arc on a cylinder wall
//! (at least one B-spline), every joint tangent-continuous or a sharp convex corner, the seam edges plain lines. One pick of a
//! smooth ring rounds the whole ring; a ring with a sharp corner is built when every edge of it is picked.
//!
//! The vertical corner edges of such a profile (between the walls of two links, with or without the rim in the same selection) are
//! rounded or chamfered here too (`spline_vertical.rs`), which leaves a loop of lines and arcs the rim builder then rounds.

use super::diag::{dbg, unsupported_hint};
use super::find::find_edge;
use super::model::{ChamferLeg, FilletProfile, Spec};
use super::BlendError;
use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::fit::{interpolate, Param};
use ck_geom::nurbs::bspline::BSplineCurve;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::{Body, CoedgeId, EdgeId, FaceId, FaceName, VertexId};
use std::collections::{HashMap, HashSet};

/// Accuracy of the fitted cap contact curve (mm).
const FIT_TOL: f64 = 1e-6;
/// Accuracy of the cubic pieces of an arc (mm).
const ARC_TOL: f64 = 5e-8;
/// Samples along a mitre edge.
const MITRE_N: usize = 24;

thread_local! {
    /// Set while [`try_rim_distances`] looks for its ring: a ring of a single circle on a cylinder wall is taken too.
    static ALLOW_PURE_CYL: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

pub(super) enum Miss {
    /// Not this pattern: the other builders take the selection.
    NotMine,
    /// This pattern, and the round cannot be made as asked.
    Refuse(BlendError),
}
pub(super) type R<T> = Result<T, Miss>;

/// Not this pattern, for `reason` (a short stable string: the failed precondition; it is what the dispatcher reports).
pub(super) fn nm<T>(reason: &'static str) -> R<T> {
    Err(miss(reason))
}

pub(super) fn miss(reason: &'static str) -> Miss {
    dbg(&format!("spline rim: not the pattern ({reason})"));
    super::dispatch::note_rim_reason(reason);
    Miss::NotMine
}

pub(super) fn refuse<T>(detail: &str, hint: &str) -> R<T> {
    Err(Miss::Refuse(unsupported_hint(detail, hint)))
}

/// A refusal because the size is larger than the rim allows (`blendTooLarge`): the feature layer offers the largest size that
/// builds with it. `bound` is the size the rim itself names as its limit (the wall's height, the tightest bend's radius), when it
/// does: the layer tries a size just under it before any search.
pub(super) fn refuse_big<T>(detail: &str, hint: &str) -> R<T> {
    refuse_big_at(detail, hint, None)
}

pub(super) fn refuse_big_at<T>(detail: &str, hint: &str, bound: Option<f64>) -> R<T> {
    dbg(detail);
    let mut params = vec![("hint".to_string(), hint.to_string()), (RIM_REFUSAL.to_string(), "1".to_string())];
    if let Some(b) = bound {
        params.push((RIM_BOUND.to_string(), format!("{b}")));
    }
    Err(Miss::Refuse(BlendError { code: "blendTooLarge".into(), detail: Some(detail.into()), params }))
}

/// The param name that carries a rim's own size limit from the builder to the feature layer (removed there).
pub const RIM_BOUND: &str = "rimBound";

/// Marks a size refusal of the spline rim (removed in the feature layer, which then searches for the largest size that builds).
pub const RIM_REFUSAL: &str = "rimRefusal";

/// What is not supported yet on a spline rim for a spec other than the circular round or the equal-distance chamfer:
/// the message and the hint.
pub(super) fn spec_not_supported(spec: Spec) -> (String, String) {
    let what = match spec {
        Spec::Fillet(_, FilletProfile::Conic(_)) => "a conic round",
        Spec::Fillet(_, FilletProfile::Chord) => "a chordal round",
        Spec::Fillet(_, FilletProfile::Curvature(_)) => "a curvature-continuous (G2) round",
        Spec::Fillet(_, _) => "this kind of round",
        Spec::Chamfer(_, ChamferLeg::Dist(_)) => "a two-distance chamfer",
        Spec::Chamfer(_, _) => "a distance-and-angle chamfer",
    };
    let works = if matches!(spec, Spec::Chamfer(..)) { "an equal-distance chamfer works" } else { "a circular round works" };
    (format!("{what} on a spline rim is not supported yet; {works}"), "use a circular round or an equal-distance chamfer on this rim, or change the profile of the rim first".into())
}

/// `Some` when the selection is the rim of an extruded free-form profile (a ring) or rings of such profiles, with or without the
/// vertical corner edges of the profile.
pub(super) fn try_rim(b: &Body, edges: &[(String, String, Vec3)], spec: Spec, feature: &str, tol: f64) -> Option<Result<Body, BlendError>> {
    super::dispatch::take_rim_reason();
    let res = try_rim_inner(b, edges, spec, feature, tol);
    if res.is_none() {
        // a decline with no recorded reason is one of the early exits below (bad size, picks not found)
        let reason = super::dispatch::take_rim_reason().unwrap_or("a pick was not found or the size is not a positive number");
        super::dispatch::decline(super::dispatch::BlendPath::SplineRim, reason);
    }
    res
}

fn try_rim_inner(b: &Body, edges: &[(String, String, Vec3)], spec: Spec, feature: &str, tol: f64) -> Option<Result<Body, BlendError>> {
    let (r, chamfer, hw) = match spec {
        Spec::Fillet(r, FilletProfile::Circular) => (r, false, None),
        Spec::Chamfer(d, ChamferLeg::Dist(d2)) if (d - d2).abs() <= 1e-12 * d.abs().max(1.0) => (d, true, None),
        Spec::Chamfer(..) => {
            // legs on the two faces of the pick: the cap leg is the distance on the cap (offset on the cap), the other down the wall
            let picks: Vec<EdgeId> = edges.iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect();
            if picks.is_empty() || picks.len() != edges.len() {
                return None;
            }
            let mut legs: Option<(f64, f64)> = None;
            let mut mine = false;
            for ((fa, fb, _), &e) in edges.iter().zip(&picks) {
                let Ok(ring) = find_ring(b, e) else { continue };
                mine = true;
                let (a, c) = match cap_wall_legs(b, &ring, e, fa, fb, spec) {
                    Ok(x) => x,
                    Err(Miss::Refuse(x)) => return Some(Err(x)),
                    Err(Miss::NotMine) => return None,
                };
                match legs {
                    None => legs = Some((a, c)),
                    Some((a0, c0)) if (a0 - a).abs() <= 1e-12 * a0.max(1.0) && (c0 - c).abs() <= 1e-12 * c0.max(1.0) => {}
                    Some(_) => {
                        return Some(Err(unsupported_hint(
                            "the two distances of this chamfer would fall on the cap and on the wall differently from one picked edge to the next",
                            "name the face the first distance is measured on (every edge must border it), or chamfer the edges in separate features",
                        )))
                    }
                }
            }
            let Some((cap, wall)) = legs else { return unsupported_on_rim(b, edges, spec) };
            let _ = mine;
            if !(cap > 0.0) || !(wall > 0.0) || !cap.is_finite() || !wall.is_finite() {
                return None;
            }
            if (cap - wall).abs() <= 1e-12 * cap.max(1.0) {
                (cap, true, None)
            } else {
                (cap, true, Some(wall))
            }
        }
        _ => return unsupported_on_rim(b, edges, spec),
    };
    if !(r > 0.0) || !r.is_finite() {
        return None;
    }
    let picks: Vec<EdgeId> = edges.iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect();
    if picks.is_empty() || picks.len() != edges.len() {
        return None;
    }
    run(b, &picks, &vec![r; picks.len()], hw, chamfer, feature, tol)
}

/// A two-distance round (`filletType: "distances"`, `d1` from the edge on the first face of each pick, `d2` on the second) of the
/// whole rim of a smooth closed edge (a circle or ellipse on a cylinder or extruded wall, one edge in its ring): the round's
/// section is the quarter ellipse tangent to the cap and the wall at those distances, the affine image of the circular round
/// (the rational quadratic of the round with its two legs unequal). `None` when the selection is not that pattern.
pub fn try_rim_distances(b: &Body, edges: &[(String, String, Vec3)], d1: f64, d2: f64, feature: &str, tol: f64) -> Option<Result<Body, BlendError>> {
    super::dispatch::take_rim_reason();
    if !(d1 > 0.0 && d2 > 0.0) || !d1.is_finite() || !d2.is_finite() {
        return None;
    }
    let old = ALLOW_PURE_CYL.with(|c| c.replace(true));
    let res = rim_distances_inner(b, edges, d1, d2, feature, tol);
    ALLOW_PURE_CYL.with(|c| c.set(old));
    res
}

fn rim_distances_inner(b: &Body, edges: &[(String, String, Vec3)], d1: f64, d2: f64, feature: &str, tol: f64) -> Option<Result<Body, BlendError>> {
    let spec = Spec::Chamfer(d1, ChamferLeg::Dist(d2));
    let picks: Vec<EdgeId> = edges.iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect();
    if picks.is_empty() || picks.len() != edges.len() {
        return None;
    }
    let mut legs: Option<(f64, f64)> = None;
    for ((fa, fb, _), &e) in edges.iter().zip(&picks) {
        let ring = find_ring(b, e).ok()?;
        // (one smooth closed edge: no corner of the profile, whose mitre this builder makes only for chamfers)
        if ring.links.len() != 1 || !matches!(b.edge(e).curve, Curve::Circle { .. } | Curve::Ellipse { .. }) {
            return None;
        }
        let (a, c) = match cap_wall_legs(b, &ring, e, fa, fb, spec) {
            Ok(x) => x,
            Err(Miss::Refuse(x)) => return Some(Err(x)),
            Err(Miss::NotMine) => return None,
        };
        match legs {
            None => legs = Some((a, c)),
            Some((a0, c0)) if (a0 - a).abs() <= 1e-12 * a0.max(1.0) && (c0 - c).abs() <= 1e-12 * c0.max(1.0) => {}
            Some(_) => return None,
        }
    }
    let (cap, wall) = legs?;
    let hw = if (cap - wall).abs() <= 1e-12 * cap.max(1.0) { None } else { Some(wall) };
    run(b, &picks, &vec![cap; picks.len()], hw, false, feature, tol)
}

/// `(cap leg, wall leg)` of a chamfer with two legs (distance and distance, or distance and angle) on the pick `(fa, fb)` of a
/// ring: the first leg belongs to the face `fa` (or to the face named by `chamfer_legs_on_face`), as in the analytic builder. The
/// wall stands square to the cap, so the angle form is `x = a tan(angle)` for the other leg.
fn cap_wall_legs(b: &Body, ring: &Ring, e: EdgeId, fa: &str, fb: &str, spec: Spec) -> R<(f64, f64)> {
    let fs = b.edge_faces(e);
    let wall = if fs[0] == ring.cap { fs[1] } else { fs[0] };
    let (na, nb) = (super::find::faces_named(b, fa), super::find::faces_named(b, fb));
    let (fa_id, fb_id) = if na.contains(&ring.cap) && nb.contains(&wall) {
        (ring.cap, wall)
    } else if na.contains(&wall) && nb.contains(&ring.cap) {
        (wall, ring.cap)
    } else {
        return nm("pick faces are not the ring cap and its wall");
    };
    let swap_first = super::rounds::CHAMFER_FIRST.with(|c| {
        c.borrow().as_ref().map_or(false, |(name, flip)| {
            let mut n = b.face(fb_id).name.clone();
            n.region = None;
            (n == *name) ^ *flip
        })
    });
    let (ch1, ch2) = match spec {
        Spec::Chamfer(a, ChamferLeg::Dist(d)) => {
            if swap_first {
                (d, a)
            } else {
                (a, d)
            }
        }
        Spec::Chamfer(a, ChamferLeg::Angle(al) | ChamferLeg::AngleRev(al)) => {
            if !(al > 0.0) || !al.is_finite() {
                return Err(Miss::Refuse(BlendError::code("invalidValue")));
            }
            if !(al < std::f64::consts::FRAC_PI_2 - 1e-9) {
                return Err(Miss::Refuse(BlendError::detail("blendSize", "no chamfer fits between the faces at this angle: it must be under 90 degrees")));
            }
            let x = a * al.tan();
            if matches!(spec, Spec::Chamfer(_, ChamferLeg::AngleRev(_))) != swap_first {
                (x, a)
            } else {
                (a, x)
            }
        }
        _ => return nm("spec has no cap and wall legs"),
    };
    // ch1 lies on the face `fa`, ch2 on `fb`
    if ring.cap == fa_id {
        Ok((ch1, ch2))
    } else if ring.cap == fb_id {
        Ok((ch2, ch1))
    } else {
        nm("ring cap is neither named face")
    }
}

/// A spec the spline rim does not take (a conic, chordal or G2 round, a two-distance or angle chamfer): when every pick is
/// an edge of a ring that has an extruded free-form link, the refusal says what is not supported yet, at once; else `None`
/// and the other builders take the selection.
fn unsupported_on_rim(b: &Body, edges: &[(String, String, Vec3)], spec: Spec) -> Option<Result<Body, BlendError>> {
    let picks: Vec<EdgeId> = edges.iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect();
    if picks.is_empty() || picks.len() != edges.len() {
        return None;
    }
    let spline = picks.iter().all(|&e| find_ring(b, e).is_ok_and(|ring| ring.links.iter().any(|l| l.wall == Wall::Ext)));
    if !spline {
        return None;
    }
    let (detail, hint) = spec_not_supported(spec);
    Some(Err(unsupported_hint(&detail, &hint)))
}

/// True when every picked edge is an edge of a ring of the pattern of this file with an extruded free-form link (the rim of an
/// extruded free-form profile): the selections whose two-distance and distance-and-angle chamfers are built here.
pub fn is_rim_selection(b: &Body, edges: &[(String, String, Vec3)]) -> bool {
    let picks: Vec<EdgeId> = edges.iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect();
    !picks.is_empty() && picks.len() == edges.len() && picks.iter().all(|&e| find_ring(b, e).is_ok_and(|ring| ring.links.iter().any(|l| l.wall == Wall::Ext)))
}

/// [`try_rim`] with a size for each pick (a vertical edge rounded with another radius than the rim).
pub fn try_mixed(b: &Body, edges: &[(String, String, Vec3)], sizes: &[f64], chamfer: bool, feature: &str, tol: f64) -> Option<Result<Body, BlendError>> {
    if sizes.iter().any(|r| !(*r > 0.0) || !r.is_finite()) {
        return None;
    }
    let picks: Vec<EdgeId> = edges.iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect();
    if picks.is_empty() || picks.len() != edges.len() || sizes.len() != picks.len() {
        return None;
    }
    run(b, &picks, sizes, None, chamfer, feature, tol)
}

thread_local! {
    /// Set by `apply_ring` when only part of a ring with sharp corners is rounded (a round that ends on the wall of an unrounded
    /// edge, see [`end_meet`]).
    static PARTIAL: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// Set with a neck refusal (two rounded parts of the rim closer than twice the size) of such a partial ring.
    static NECK: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// The neck refusal of a partial ring handed on to the other builders: the dispatch returns it when they fail too
    /// ([`take_partial_refusal`]).
    static HANDED_ON: std::cell::RefCell<Option<BlendError>> = const { std::cell::RefCell::new(None) };
}

/// The size refusal of a partly rounded rim that was handed on to the other builders (see `run`), if any; cleared.
pub(super) fn take_partial_refusal() -> Option<BlendError> {
    HANDED_ON.with(|c| c.borrow_mut().take())
}

/// Puts back a refusal taken with [`take_partial_refusal`] (a nested dispatch must not take its caller's).
pub(super) fn put_partial_refusal(e: Option<BlendError>) {
    HANDED_ON.with(|c| *c.borrow_mut() = e);
}

fn run(b: &Body, picks: &[EdgeId], sizes: &[f64], hw: Option<f64>, chamfer: bool, feature: &str, tol: f64) -> Option<Result<Body, BlendError>> {
    PARTIAL.with(|c| c.set(false));
    NECK.with(|c| c.set(false));
    match build(b, picks, sizes, hw, chamfer, feature, tol) {
        Ok(out) => Some(Ok(out)),
        Err(Miss::NotMine) => None,
        // two rounded parts of a partly rounded rim closer than twice the size: the general builder may still make the rounds meet
        // in a crest over the neck (it did before this builder took partial rims); when it cannot, this refusal is the answer
        Err(Miss::Refuse(e)) if NECK.with(|c| c.get()) => {
            dbg(&format!("spline rim: partial ring neck ({}), handed on", e.detail.as_deref().unwrap_or("")));
            let _ = miss("the rounds of a partly rounded rim meet across a neck");
            HANDED_ON.with(|c| *c.borrow_mut() = Some(e));
            None
        }
        // a round that ends on the wall of an unrounded edge and failed here for another reason than its size: the general
        // builder gets the selection, as it did before this builder took such ends
        Err(Miss::Refuse(e)) if PARTIAL.with(|c| c.get()) && !e.params.iter().any(|(k, _)| k == RIM_REFUSAL) => {
            dbg(&format!("spline rim: partial ring refused ({} {}), handed on", e.code, e.detail.as_deref().unwrap_or("")));
            let _ = miss("a round that ends on an unrounded edge did not build in place");
            None
        }
        Err(Miss::Refuse(e)) => Some(Err(e)),
    }
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub(super) enum Wall {
    /// extruded B-spline
    Ext,
    Plane,
    Cyl,
}

/// One edge of a ring and what the build needs of it.
pub(super) struct Link {
    pub e: EdgeId,
    /// coedge of the edge on the cap, and on the wall
    pub c_cap: CoedgeId,
    pub c_wall: CoedgeId,
    /// sign of the outward normal: n = sig * (C' x dir) / |C' x dir|
    pub sig: f64,
    pub wall: Wall,
    /// the wall pcurve moves by `(ax[0] . u_in, ax[1] . u_in) r` when the contact moves down the wall
    pub ax: [Vec3; 2],
}

pub(super) struct Ring {
    pub cap: FaceId,
    pub links: Vec<Link>,
    /// unit direction along the extrusion (the cap normal, up to sign)
    pub dir: Vec3,
    /// into the wall, away from the cap
    pub u_in: Vec3,
    /// cap outward normal
    pub ncap: Vec3,
    /// seam edge at each ring vertex
    pub seam: HashMap<VertexId, EdgeId>,
    /// the wall stands on the cap's outer side (a boss on a base top: the junction, a concave edge): the round adds material,
    /// its cap contact is the ring offset away from the wall
    pub concave: bool,
}

pub(super) fn find_ring(b: &Body, e0: EdgeId) -> R<Ring> {
    let fs = b.edge_faces(e0);
    if fs.len() != 2 {
        return nm("pick edge does not have two faces");
    }
    for &cap in &fs {
        if !matches!(b.face(cap).surface, Surface::Plane { .. }) {
            continue;
        }
        match find_ring_cap(b, e0, cap) {
            Err(Miss::NotMine) => continue,
            other => return other,
        }
    }
    nm("no planar cap face with a ring around the pick")
}

/// Read a wall coedge's pcurve as `o + d * t`, accepting both `Curve2::Line` and a straight-line `Curve2::BSpline`
/// (which a boolean imprint produces on a split extruded ellipse/spline rim).
fn wall_line_pcurve(pc: &Option<Curve2>, t0: f64, t1: f64) -> Option<(Vec2, Vec2)> {
    match pc.as_ref()? {
        Curve2::Line { o, d } => Some((*o, *d)),
        Curve2::BSpline(bs) => {
            let dt = t1 - t0;
            if dt.abs() <= 1e-12 {
                return None;
            }
            let p0 = bs.eval(t0);
            let p1 = bs.eval(t1);
            let d = (p1 - p0) * (1.0 / dt);
            let o = p0 - d * t0;
            for i in 1..10 {
                let t = t0 + dt * (i as f64) / 10.0;
                if bs.eval(t).dist(o + d * t) > 1e-6 {
                    return None;
                }
            }
            Some((o, d))
        }
        _ => None,
    }
}

fn find_ring_cap(b: &Body, e0: EdgeId, cap: FaceId) -> R<Ring> {
    let ncap = b.outward_normal(cap, 0.0, 0.0);
    // the cap's loop that holds the edge
    let lp = b.face(cap).loops.iter().copied().find(|&l| b.lp(l).alive && b.lp(l).coedges.iter().any(|&c| b.coedge(c).edge == e0));
    let Some(lp) = lp else { return nm("pick edge is not in a live loop of its cap") };
    let dir = ncap;
    let mut links: Vec<Link> = vec![];
    for &c_cap in &b.lp(lp).coedges {
        let e = b.coedge(c_cap).edge;
        let ed = b.edge(e);
        let faces = b.edge_faces(e);
        if faces.len() != 2 || !faces.contains(&cap) {
            return nm("cap loop edge is not between the cap and one wall face");
        }
        let wall_f = if faces[0] == cap { faces[1] } else { faces[0] };
        let Some(c_wall) = b.edge_coedges(e).into_iter().find(|&c| b.coedge_face(c) == wall_f) else { return nm("cap loop edge has no coedge on its wall face") };
        if b.edge_coedges(e).iter().filter(|&&c| b.coedge_face(c) == wall_f).count() != 1 {
            return nm("wall face meets the cap edge more than once");
        }
        let Some((o, d)) = wall_line_pcurve(&b.coedge(c_wall).pcurve, ed.t0, ed.t1) else { return nm("wall pcurve is not a Curve2::Line") };
        let pc = Curve2::Line { o, d };
        let (wall, ax) = match (&ed.curve, &b.face(wall_f).surface) {
            (Curve::BSpline(_) | Curve::Ellipse { .. }, Surface::Extrusion { dir: wd, profile }) => {
                // (an ellipse rim on an extruded ellipse is a smooth profile like a spline: the same strips, its wall contact exact)
                if !matches!((&ed.curve, &**profile), (Curve::BSpline(_), Curve::BSpline(_)) | (Curve::Ellipse { .. }, Curve::Ellipse { .. })) {
                    return nm("extrusion profile is not a B-spline");
                }
                let wdir = wd.normalize();
                if (wd.len() - 1.0).abs() > 1e-9 || wdir.dot(ncap).abs() < 1.0 - 1e-9 {
                    return nm("extrusion direction is not a unit vector along the cap normal");
                }
                // (an ellipse whose frame runs against the profile's, the wall of a hole: the wall pcurve runs against the edge, u = c - t)
                let ellipse = matches!(ed.curve, Curve::Ellipse { .. });
                let ptol = if matches!(b.coedge(c_wall).pcurve, Some(Curve2::BSpline(_))) { 1e-5 } else { 1e-9 };
                if (ellipse && ((d.x.abs() - 1.0).abs() > ptol || d.y.abs() > ptol)) || (!ellipse && ((d.x - 1.0).abs() > ptol || d.y.abs() > ptol || o.x.abs() > ptol)) {
                    return nm("wall pcurve is not exactly Line o.x=0 d=(1,0)");
                }
                (Wall::Ext, [Vec3::ZERO, wdir])
            }
            (Curve::Line { .. }, Surface::Plane { frame }) => {
                if frame.z.dot(ncap).abs() > 1e-9 {
                    return nm("plane wall is not square to the cap");
                }
                (Wall::Plane, [frame.x, frame.y])
            }
            (Curve::Circle { frame: cf, .. }, Surface::Cylinder { frame, .. }) => {
                if frame.z.dot(ncap).abs() < 1.0 - 1e-9 || cf.z.dot(ncap).abs() < 1.0 - 1e-9 {
                    return nm("cylinder axis or rim circle is not along the cap normal");
                }
                if (d.x.abs() - 1.0).abs() > 1e-9 || d.y.abs() > 1e-9 {
                    return nm("cylinder wall pcurve is not along u");
                }
                (Wall::Cyl, [Vec3::ZERO, frame.z])
            }
            _ => return nm("link is not a B-spline on an extrusion, a line on a plane or a circle on a cylinder"),
        };
        // the sign of n: toward the wall's outward normal at the middle of the edge
        let tm = 0.5 * (ed.t0 + ed.t1);
        let [_, g] = ed.curve.derivs1_arr(tm);
        let gx = g.cross(dir);
        if gx.len() < 1e-12 {
            return nm("rim tangent is parallel to the extrusion direction");
        }
        let uv = pc.eval(tm);
        let on = b.outward_normal(wall_f, uv.x, uv.y);
        let sig = if gx.dot(on) >= 0.0 { 1.0 } else { -1.0 };
        links.push(Link { e, c_cap, c_wall, sig, wall, ax });
    }
    if links.is_empty() || (!links.iter().any(|l| l.wall == Wall::Ext) && !ALLOW_PURE_CYL.with(|c| c.get())) {
        return nm("ring has no extruded B-spline link");
    }
    // the seam edge at each ring vertex: one straight edge along the extrusion, 3-valent vertices
    let ring_edges: Vec<EdgeId> = links.iter().map(|l| l.e).collect();
    let mut seam: HashMap<VertexId, EdgeId> = HashMap::new();
    let mut u_in = Vec3::ZERO;
    let mut concave = false;
    for l in &links {
        for v in [b.edge(l.e).v0, b.edge(l.e).v1] {
            if seam.contains_key(&v) {
                continue;
            }
            let inc: Vec<EdgeId> = b.edge_ids().filter(|&x| b.edge_coedges(x).len() > 0 && (b.edge(x).v0 == v || b.edge(x).v1 == v)).collect();
            let others: Vec<EdgeId> = inc.iter().copied().filter(|x| !ring_edges.contains(x)).collect();
            // a vertex inside one wall face (the boolean split the ring there): two ring edges, no seam
            if others.is_empty() && inc.len() == 2 && links.iter().filter(|l| b.edge(l.e).v0 == v || b.edge(l.e).v1 == v).map(|l| b.coedge_face(l.c_wall)).collect::<HashSet<_>>().len() == 1 {
                continue;
            }
            if others.len() != 1 || inc.len() - others.len() > 2 {
                dbg(&format!(
                    "spline rim: vertex {:?} has {} edges, {} off the ring: {:?}",
                    b.vertex(v).p,
                    inc.len(),
                    others.len(),
                    inc.iter().map(|&x| (b.edge(x).curve.kind(), b.edge_coedges(x).len(), ring_edges.contains(&x))).collect::<Vec<_>>()
                ));
                return nm("ring vertex has no single seam edge");
            }
            let s = others[0];
            let sd = b.edge(s);
            if sd.v0 == sd.v1 {
                return nm("seam edge is not a unit line along the extrusion, or is closed");
            }
            match &sd.curve {
                Curve::Line { d, .. } => {
                    if (d.len() - 1.0).abs() > 1e-9 || d.dot(dir).abs() < 1.0 - 1e-9 {
                        return nm("seam edge is not a unit line along the extrusion, or is closed");
                    }
                }
                Curve::BSpline(_) => {
                    let p0 = sd.curve.eval(sd.t0);
                    let p1 = sd.curve.eval(sd.t1);
                    let seg = p1 - p0;
                    let sl = seg.len();
                    if sl < 1e-9 || (seg * (1.0 / sl)).dot(dir).abs() < 1.0 - 1e-6 {
                        return nm("seam edge is not a line");
                    }
                    let u_seg = seg * (1.0 / sl);
                    for i in 1..10 {
                        let t = sd.t0 + (sd.t1 - sd.t0) * (i as f64) / 10.0;
                        let q = sd.curve.eval(t) - p0;
                        let perp = q - u_seg * q.dot(u_seg);
                        if perp.len() > 1e-5 * (1.0 + sl) {
                            return nm("seam edge is not a line");
                        }
                    }
                }
                _ => return nm("seam edge is not a line"),
            }
            // into the wall: from this vertex to the seam's other end; a convex rim has the wall below the cap
            let other = if sd.v0 == v { sd.v1 } else { sd.v0 };
            let dv = b.vertex(other).p - b.vertex(v).p;
            let len = dv.len();
            if len < 1e-9 {
                return nm("seam edge has zero length");
            }
            let ui = dv * (1.0 / len);
            // a convex rim has the wall below the cap, a junction (concave) has it standing on the cap
            let along = ui.dot(ncap);
            if along > -1.0 + 1e-9 && along < 1.0 - 1e-9 {
                return nm("seam is not along or against the cap normal");
            }
            if u_in != Vec3::ZERO && (along > 0.0) != concave {
                return nm("seam side contradicts the convex or concave ring");
            }
            concave = along > 0.0;
            if u_in == Vec3::ZERO {
                u_in = ui;
            } else if u_in.dot(ui) < 1.0 - 1e-9 {
                return nm("seams of the ring disagree on the wall direction");
            }
            seam.insert(v, s);
        }
    }
    if u_in == Vec3::ZERO {
        return nm("ring has no wall direction");
    }
    if concave {
        // the cap contact lies on the side away from the wall: the offset normal points the other way round
        for l in &mut links {
            l.sig = -l.sig;
        }
    }
    Ok(Ring { cap, links, dir, u_in, ncap, seam, concave })
}

/// Outward normal in the cap plane and the speed of `C` at `t` (unit `n`, `|C'|`), with the derivative of `n`.
pub(super) fn offset_terms(c: &Curve, t: f64, dir: Vec3, sig: f64) -> (Vec3, Vec3, Vec3, Vec3, f64) {
    let [p, g, g2] = c.derivs2_arr(t);
    let gx = g.cross(dir);
    let m = gx.len();
    let n = gx * (sig / m);
    let gx2 = g2.cross(dir);
    let dn = (gx2 * (1.0 / m) - gx * (g.dot(g2) / (m * m * m))) * sig;
    (p, n, dn, g, m)
}

/// Bezier pieces of one row, on common breakpoints.
struct Rows {
    breaks: Vec<f64>,
    w: Vec<[Vec3; 4]>,
    m: Vec<[Vec3; 4]>,
    t: Vec<[Vec3; 4]>,
    /// smallest `1 - r kappa` (the speed of the offset over the speed of the rim) met
    fmin: f64,
    /// stretches where the offset is trimmed (a bend tighter than the size)
    fans: Vec<Fan>,
}

/// Polar form of a cubic Bezier at three parameters (the control points of a sub-interval are its values).
fn blossom(p: &[Vec3; 4], a: f64, b: f64, c: f64) -> Vec3 {
    let l = |x: Vec3, y: Vec3, t: f64| x * (1.0 - t) + y * t;
    let q0 = [l(p[0], p[1], a), l(p[1], p[2], a), l(p[2], p[3], a)];
    let q1 = [l(q0[0], q0[1], b), l(q0[1], q0[2], b)];
    l(q1[0], q1[1], c)
}

fn bez(p: &[Vec3; 4], s: f64) -> Vec3 {
    let (a, b) = (1.0 - s, s);
    p[0] * (a * a * a) + p[1] * (3.0 * a * a * b) + p[2] * (3.0 * a * b * b) + p[3] * (b * b * b)
}

/// Offset `T(t) = C - r n`, its velocity and the speed ratio `1 - r kappa` (negative where the offset runs backwards).
fn offset_at(c: &Curve, t: f64, r: f64, dir: Vec3, sig: f64) -> (Vec3, Vec3, f64) {
    let (p, n, dn, g, _) = offset_terms(c, t, dir, sig);
    let td = g - dn * r;
    (p - n * r, td, td.dot(g) / g.dot(g))
}

/// A stretch `[ta, tb]` of an edge where the inward offset has a swallowtail (the rim bends tighter than the size), with the
/// point `p` where the two surviving branches of the offset meet.
#[derive(Clone, Copy)]
struct Fan {
    ta: f64,
    tb: f64,
    p: Vec3,
}

fn seg_cross(a0: (f64, f64), a1: (f64, f64), b0: (f64, f64), b1: (f64, f64)) -> bool {
    let o = |p: (f64, f64), q: (f64, f64), s: (f64, f64)| (q.0 - p.0) * (s.1 - p.1) - (q.1 - p.1) * (s.0 - p.0);
    let (d1, d2, d3, d4) = (o(b0, b1, a0), o(b0, b1, a1), o(a0, a1, b0), o(a0, a1, b1));
    d1 * d2 <= 0.0 && d3 * d4 <= 0.0 && (d1 != d2 || d3 != d4)
}

/// The rim of one ring as one closed curve `u` in `[0, K)` (link `k` covers `[k, k+1]`, in loop order), so that a swallowtail of the
/// inward offset may run across the vertex between two edges, or across the seam of a closed one.
struct Comp<'a> {
    links: Vec<(&'a Curve, f64, f64, bool, f64)>,
    r: f64,
    dir: Vec3,
}

impl Comp<'_> {
    fn k(&self) -> f64 {
        self.links.len() as f64
    }
    /// (offset point, its derivative in `u`, `1 - r kappa`)
    fn at(&self, u: f64) -> (Vec3, Vec3, f64) {
        let kk = self.k();
        let u = u.rem_euclid(kk);
        let k = (u.floor() as usize).min(self.links.len() - 1);
        let (c, t0, t1, rev, sig) = self.links[k];
        let frac = u - k as f64;
        let (t, dt) = if rev { (t0 + (t1 - t0) * (1.0 - frac), -(t1 - t0)) } else { (t0 + (t1 - t0) * frac, t1 - t0) };
        let (p, td, f) = offset_at(c, t, self.r, self.dir, sig);
        (p, td * dt, f)
    }
}

/// Where the rim's convex bend is tighter than `r` the offset runs backwards between two cusps and crosses itself; the true
/// offset (the boundary of the rim's erosion by `r`) skips the loop. Returns the stretches `[ua, ub]` of `u` between the two
/// crossing branches (`ub - ua < K`, `ua` may be negative) and the crossing point. A loop that does not close is refused.
fn find_fans(cm: &Comp) -> R<Vec<(f64, f64, Vec3)>> {
    const PER: usize = 2000;
    let (r, dir) = (cm.r, cm.dir);
    let kk = cm.links.len();
    let m = PER * kk;
    let uu = |i: usize| i as f64 / PER as f64;
    let neg: Vec<bool> = (0..m).map(|i| cm.at(uu(i)).2 < 0.0).collect();
    let Some(s0) = neg.iter().position(|&x| !x) else {
        return refuse_big(&format!("the round {r} is larger than this rim allows: the whole rim bends tighter than the size"), "use a smaller size");
    };
    let e1 = if dir.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
    let e1 = (e1 - dir * e1.dot(dir)).normalize();
    let e2 = dir.cross(e1);
    let xy = |p: Vec3| (p.dot(e1), p.dot(e2));
    let mut fans: Vec<(f64, f64, Vec3)> = vec![];
    let mut k = 1;
    while k <= m {
        let i = (s0 + k) % m;
        if !neg[i] {
            k += 1;
            continue;
        }
        // a run of negative samples s0+ka ..= s0+kb (unwrapped indices)
        let ka = k;
        while k <= m && neg[(s0 + k) % m] {
            k += 1;
        }
        let kb = k - 1;
        let (ia, ib) = (s0 + ka, s0 + kb);
        let f = |u: f64| cm.at(u).2;
        let bis = |mut lo: f64, mut hi: f64, lo_neg: bool| {
            for _ in 0..70 {
                let mid = 0.5 * (lo + hi);
                if (f(mid) < 0.0) == lo_neg { lo = mid } else { hi = mid }
            }
            0.5 * (lo + hi)
        };
        let tc1 = bis(uu(ia - 1), uu(ia), false);
        let tc2 = bis(uu(ib), uu(ib + 1), true);
        let mut delta = (tc2 - tc1).max(1.0 / PER as f64);
        let mut found: Option<(f64, f64)> = None;
        let kf = kk as f64;
        for _ in 0..20 {
            let dl = delta.min(0.5 * kf - 0.5 * (tc2 - tc1)).max(0.0);
            let (alo, bhi) = (tc1 - dl, tc2 + dl);
            let n = 1500usize;
            let sa: Vec<f64> = (0..=n).map(|i| alo + (tc1 - alo) * i as f64 / n as f64).collect();
            let sb: Vec<f64> = (0..=n).map(|i| tc2 + (bhi - tc2) * i as f64 / n as f64).collect();
            let pa: Vec<(f64, f64)> = sa.iter().map(|&t| xy(cm.at(t).0)).collect();
            let pb: Vec<(f64, f64)> = sb.iter().map(|&t| xy(cm.at(t).0)).collect();
            let mut best: Option<(f64, usize, usize)> = None;
            for i in 0..n {
                let (a0, a1) = (pa[i], pa[i + 1]);
                let (ax0, ax1, ay0, ay1) = (a0.0.min(a1.0), a0.0.max(a1.0), a0.1.min(a1.1), a0.1.max(a1.1));
                for j in 0..n {
                    let (b0, b1) = (pb[j], pb[j + 1]);
                    if b0.0.max(b1.0) < ax0 || b0.0.min(b1.0) > ax1 || b0.1.max(b1.1) < ay0 || b0.1.min(b1.1) > ay1 {
                        continue;
                    }
                    if seg_cross(a0, a1, b0, b1) {
                        let span = sb[j] - sa[i];
                        if best.map_or(true, |(s, _, _)| span < s) {
                            best = Some((span, i, j));
                        }
                    }
                }
            }
            if let Some((_, i, j)) = best {
                found = Some((0.5 * (sa[i] + sa[i + 1]), 0.5 * (sb[j] + sb[j + 1])));
                break;
            }
            if dl >= 0.5 * kf - 0.5 * (tc2 - tc1) - 1e-12 {
                break;
            }
            delta *= 2.0;
        }
        let Some((mut ta, mut tb)) = found else {
            dbg(&format!("spline rim: no crossing for cusps {tc1} {tc2} size {r}"));
            return refuse_big(
                &format!("the round {r} is larger than this rim allows: the inside offset of a tight bend of the rim does not close its loop (the rim is too short round the bend)"),
                "use a smaller size",
            );
        };
        for _ in 0..40 {
            let (pa, da, _) = cm.at(ta);
            let (pb, db, _) = cm.at(tb);
            let res = pa - pb;
            let (a11, a12, a22) = (da.dot(da), -da.dot(db), db.dot(db));
            let (b1, b2) = (-da.dot(res), db.dot(res));
            let det = a11 * a22 - a12 * a12;
            if det.abs() < 1e-300 {
                break;
            }
            let (dta, dtb) = ((b1 * a22 - a12 * b2) / det, (a11 * b2 - a12 * b1) / det);
            ta += dta;
            tb += dtb;
            if dta.abs() + dtb.abs() < 1e-14 {
                break;
            }
        }
        let (pa, _, fa) = cm.at(ta);
        let (pb, _, fb) = cm.at(tb);
        if pa.dist(pb) > 1e-7 || !(ta < tc1) || !(tb > tc2) || fa <= 0.0 || fb <= 0.0 || tb - ta >= cm.k() {
            dbg(&format!("spline rim: swallowtail crossing not resolved ta {ta} tb {tb} cusps {tc1} {tc2} gap {}", pa.dist(pb)));
            return refuse_big(&format!("the round {r} is larger than this rim allows: the inside offset of a tight bend of the rim could not be trimmed"), "use a smaller size");
        }
        dbg(&format!("spline rim: tight bend, offset loop cusps {tc1:.6} {tc2:.6} trimmed at {ta:.6} {tb:.6} (of {kk} edges), meeting point {pa:?}"));
        fans.push((ta, tb, (pa + pb) * 0.5));
    }
    Ok(fans)
}

/// Per link the stretches of its parameter inside a fan, and the vertices that lie inside one (their cap point is the meeting
/// point). A fan that swallows a whole edge is refused.
fn ring_fans(b: &Body, ring: &Ring, r: f64, chamfer: bool, sharp: &HashSet<VertexId>) -> R<(Vec<Vec<Fan>>, HashMap<VertexId, Vec3>)> {
    let links: Vec<(&Curve, f64, f64, bool, f64)> = ring.links.iter().map(|l| (&b.edge(l.e).curve, b.edge(l.e).t0, b.edge(l.e).t1, b.coedge(l.c_cap).rev, l.sig)).collect();
    let cm = Comp { links, r, dir: ring.dir };
    let found = find_fans(&cm)?;
    let kk = ring.links.len();
    let mut per: Vec<Vec<Fan>> = vec![vec![]; kk];
    let mut vp: HashMap<VertexId, Vec3> = HashMap::new();
    let what = if chamfer { "chamfer" } else { "round" };
    for &(ua, ub, p) in &found {
        for shift in [-(kk as f64), 0.0, kk as f64] {
            let (a, bb) = (ua + shift, ub + shift);
            for (k, l) in ring.links.iter().enumerate() {
                let (lo, hi) = (a.max(k as f64), bb.min(k as f64 + 1.0));
                if hi - lo < 1e-9 {
                    continue;
                }
                let ed = b.edge(l.e);
                let rev = b.coedge(l.c_cap).rev;
                let to_t = |u: f64| {
                    let fr = u - k as f64;
                    ed.t0 + (ed.t1 - ed.t0) * if rev { 1.0 - fr } else { fr }
                };
                let (x, y) = (to_t(lo), to_t(hi));
                let (ta, tb) = (x.min(y), x.max(y));
                if !matches!(ed.curve, Curve::BSpline(_)) {
                    return refuse_big(
                        &format!("the {what} {r} is larger than this rim allows: a tight bend of the rim reaches into a straight or circular edge of the profile"),
                        "use a smaller size",
                    );
                }
                if ta <= ed.t0 + 1e-9 && tb >= ed.t1 - 1e-9 {
                    return refuse_big(
                        &format!("the {what} {r} is larger than this rim allows: a tight bend of the rim lies inside one short edge of the profile"),
                        "use a smaller size",
                    );
                }
                per[k].push(Fan { ta, tb, p });
            }
            // the vertices strictly inside the fan: the start vertex of link m is at u = m
            for (m, l) in ring.links.iter().enumerate() {
                let u = m as f64;
                let sv = {
                    let ed = b.edge(l.e);
                    if b.coedge(l.c_cap).rev { ed.v1 } else { ed.v0 }
                };
                if sharp.contains(&sv) && u > a - 1e-9 && u < bb + 1e-9 {
                    return refuse_big(
                        &format!("the {what} {r} is larger than this rim allows: a tight bend of the rim reaches a sharp corner of the profile"),
                        "use a smaller size",
                    );
                }
                if u > a + 1e-9 && u < bb - 1e-9 {
                    let ed = b.edge(l.e);
                    let v = if b.coedge(l.c_cap).rev { ed.v1 } else { ed.v0 };
                    vp.insert(v, p);
                }
            }
        }
    }
    Ok((per, vp))
}

/// The rim edge's curve over `[t0, t1]` as clamped cubic Bezier pieces (parameter `t`): a B-spline's own pieces, a line as one
/// piece, an arc as Hermite pieces fine enough for `ARC_TOL`.
fn base_pieces(c: &Curve, t0: f64, t1: f64) -> R<Vec<BSplineCurve>> {
    let piece = |x0: f64, x1: f64| -> R<BSplineCurve> {
        let [pa, da] = c.derivs1_arr(x0);
        let [pb, db] = c.derivs1_arr(x1);
        let h = x1 - x0;
        BSplineCurve::new(3, vec![x0, x0, x0, x0, x1, x1, x1, x1], vec![pa, pa + da * (h / 3.0), pb - db * (h / 3.0), pb]).map_err(|_| miss("curve or surface construction failed"))
    };
    match c {
        // a rational spline (the exact circle of a NURBS cylinder is one) has no cubic Bezier pieces: Hermite pieces between its own
        // knots, each halved until the middle of the piece and two more points lie within `ARC_TOL` of the curve
        Curve::BSpline(bs) if bs.weights.is_some() => {
            let (da, db) = bs.domain();
            if t0 < da - 1e-9 || t1 > db + 1e-9 || t1 - t0 < 1e-9 {
                return nm("edge range is outside the curve domain");
            }
            let mut cuts: Vec<f64> = vec![t0];
            cuts.extend(bs.knots.iter().copied().filter(|&k| k > t0 + 1e-9 && k < t1 - 1e-9));
            cuts.push(t1);
            cuts.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
            let mut out = vec![];
            for w in cuts.windows(2) {
                let mut n = 1usize;
                loop {
                    let ok = (0..n).all(|k| {
                        let (x0, x1) = (w[0] + (w[1] - w[0]) * k as f64 / n as f64, w[0] + (w[1] - w[0]) * (k + 1) as f64 / n as f64);
                        match piece(x0, x1) {
                            Ok(q) => [0.25, 0.5, 0.75].iter().all(|&f| {
                                let x = x0 + (x1 - x0) * f;
                                q.eval(x).dist(c.eval(x)) <= ARC_TOL
                            }),
                            Err(_) => false,
                        }
                    });
                    if ok || n >= 4096 {
                        break;
                    }
                    n *= 2;
                }
                for k in 0..n {
                    out.push(piece(w[0] + (w[1] - w[0]) * k as f64 / n as f64, w[0] + (w[1] - w[0]) * (k + 1) as f64 / n as f64)?);
                }
            }
            Ok(out)
        }
        Curve::BSpline(bs) => {
            let cl = bs.clamp_ends();
            let (da, db) = cl.domain();
            let eps = 1e-9 * (db - da).abs().max(1.0);
            if t0 < da - eps || t1 > db + eps || t1 - t0 < 1e-9 {
                dbg(&format!("spline rim: edge range ({t0}, {t1}) outside the curve's domain ({da}, {db})"));
                return nm("edge range is outside the curve domain");
            }
            let (t0, t1) = (t0.max(da), t1.min(db));
            let seg = if t0 - da < eps && db - t1 < eps { cl } else if t0 - da < eps { cl.split(t1).0 } else if db - t1 < eps { cl.split(t0).1 } else { cl.segment(t0, t1) };
            // (the rows below take four control points per piece: a piece of lower degree is raised to cubic, exactly; one of higher
            // degree is not this pattern)
            if seg.degree > 3 {
                return nm("a rim spline of degree above 3");
            }
            let up = 3 - seg.degree;
            let pieces: Vec<BSplineCurve> = seg.bezier_segments().into_iter().filter(|q| q.domain().1 - q.domain().0 > 1e-9).map(|q| if up == 0 { q } else { q.elevate(up) }).collect();
            if pieces.iter().any(|q| q.ctrl.len() != 4) {
                return nm("a rim spline piece that is not a cubic Bezier");
            }
            Ok(pieces)
        }
        Curve::Line { .. } => Ok(vec![piece(t0, t1)?]),
        Curve::Circle { .. } | Curve::Ellipse { .. } => {
            let r = match c {
                Curve::Circle { r, .. } => *r,
                Curve::Ellipse { a, b, .. } => a.abs().max(b.abs()),
                _ => unreachable!(),
            };
            let per_rad = (r.abs().max(1.0) / (384.0 * ARC_TOL)).powf(0.25);
            let n = (((t1 - t0).abs() * per_rad).ceil() as usize).clamp(1, 4000);
            (0..n).map(|k| piece(t0 + (t1 - t0) * k as f64 / n as f64, t0 + (t1 - t0) * (k + 1) as f64 / n as f64)).collect()
        }
        _ => nm("link curve kind has no exact cap contact fit"),
    }
}

/// Sorts the parameters at which a stretch of the rim is cut. A parameter that is not a number (a degenerate rim piece) is a
/// refusal by name, not a panic.
fn sort_cuts(cuts: &mut [f64]) -> R<()> {
    if cuts.iter().any(|x| x.is_nan()) {
        return refuse("the round cannot be built on this rim: a piece of the rim has no usable parameter range", "use another size, or reshape the rim near its tightest bend");
    }
    cuts.sort_by(|p, q| p.total_cmp(q));
    Ok(())
}

fn rows(c: &Curve, t0: f64, t1: f64, r: f64, h_wall: f64, dir: Vec3, sig: f64, u_in: Vec3, fans: Vec<Fan>) -> R<Rows> {
    let base = base_pieces(c, t0, t1)?;
    let in_fan = |t: f64| fans.iter().any(|f| t > f.ta && t < f.tb);
    dbg(&format!("spline rim: pieces {} range ({t0}, {t1})", base.len()));
    let mut best: Option<Rows> = None;
    for sub in [1usize, 2, 4, 8, 16, 32, 64] {
        let mut breaks = vec![];
        let mut pm: Vec<[Vec3; 4]> = vec![];
        let mut pt: Vec<[Vec3; 4]> = vec![];
        let mut worst = 0.0f64;
        let mut fmin = f64::INFINITY;
        for piece in &base {
            let (a, bb) = piece.domain();
            let pc = [piece.ctrl[0], piece.ctrl[1], piece.ctrl[2], piece.ctrl[3]];
            for j in 0..sub {
                let (xa, xb) = (a + (bb - a) * j as f64 / sub as f64, a + (bb - a) * (j + 1) as f64 / sub as f64);
                // the stretch, cut where a fan starts or ends
                let mut cuts = vec![xa];
                for f in &fans {
                    for q in [f.ta, f.tb] {
                        if q > xa + 1e-9 && q < xb - 1e-9 {
                            cuts.push(q);
                        }
                    }
                }
                cuts.push(xb);
                sort_cuts(&mut cuts)?;
                for w in cuts.windows(2) {
                    let (x0, x1) = (w[0], w[1]);
                    if x1 - x0 < 1e-12 {
                        continue;
                    }
                    let (s0, s1) = ((x0 - a) / (bb - a), (x1 - a) / (bb - a));
                    let analytic = matches!(c, Curve::Circle { .. } | Curve::Ellipse { .. });
                    let h = x1 - x0;
                    let cp = if analytic {
                        let [p0, g0, _] = c.derivs2_arr(x0);
                        let [p1, g1, _] = c.derivs2_arr(x1);
                        [p0, p0 + g0 * (h / 3.0), p1 - g1 * (h / 3.0), p1]
                    } else if x0 == a && x1 == bb {
                        pc
                    } else {
                        [blossom(&pc, s0, s0, s0), blossom(&pc, s0, s0, s1), blossom(&pc, s0, s1, s1), blossom(&pc, s1, s1, s1)]
                    };
                    if breaks.is_empty() {
                        breaks.push(x0);
                    }
                    breaks.push(x1);
                    let fan = fans.iter().find(|f| 0.5 * (x0 + x1) > f.ta && 0.5 * (x0 + x1) < f.tb);
                    if let Some(f) = fan {
                        // the cap contact stands still at the meeting point; the section is an elliptic quarter arc to it
                        pm.push(cp);
                        pt.push([f.p; 4]);
                        continue;
                    }
                    // one-sided derivatives from this piece's own control polygon (or exact on analytic curves, where a
                    // fixed cubic's 2nd derivative cannot shrink under subdivision)
                    let (d0, d1, ta, tda, tb, tdb) = if analytic {
                        let (pa, na, dna, ga, _) = offset_terms(c, x0, dir, sig);
                        let (pb, nb, dnb, gb, _) = offset_terms(c, x1, dir, sig);
                        (ga, gb, pa - na * r, ga - dna * r, pb - nb * r, gb - dnb * r)
                    } else {
                        let d0 = (cp[1] - cp[0]) * (3.0 / h);
                        let d1 = (cp[3] - cp[2]) * (3.0 / h);
                        let dd0 = (cp[2] - cp[1] * 2.0 + cp[0]) * (6.0 / (h * h));
                        let dd1 = (cp[3] - cp[2] * 2.0 + cp[1]) * (6.0 / (h * h));
                        let end = |p: Vec3, g: Vec3, g2: Vec3| {
                            let gx = g.cross(dir);
                            let m = gx.len();
                            let n = gx * (sig / m);
                            let dn = (g2.cross(dir) * (1.0 / m) - gx * (g.dot(g2) / (m * m * m))) * sig;
                            (p - n * r, g - dn * r)
                        };
                        let (ta, tda) = end(cp[0], d0, dd0);
                        let (tb, tdb) = end(cp[3], d1, dd1);
                        (d0, d1, ta, tda, tb, tdb)
                    };
                    for (g, td) in [(d0, tda), (d1, tdb)] {
                        fmin = fmin.min(td.dot(g) / g.dot(g));
                    }
                    let tp = [ta, ta + tda * (h / 3.0), tb - tdb * (h / 3.0), tb];
                    for s in [0.25, 0.5, 0.75] {
                        let tt = x0 + h * s;
                        let (p, n, _, _, _) = offset_terms(c, tt, dir, sig);
                        worst = worst.max(bez(&tp, s).dist(p - n * r));
                    }
                    pm.push(cp);
                    pt.push(tp);
                }
            }
        }
        // the curvature factor at the interior samples (outside the trimmed stretches)
        for piece in &base {
            let (a, bb) = piece.domain();
            for k in 0..=32 {
                let tt = a + (bb - a) * k as f64 / 32.0;
                if in_fan(tt) {
                    continue;
                }
                let (_, _, dn, g, _) = offset_terms(c, tt, dir, sig);
                let td = g - dn * r;
                fmin = fmin.min(td.dot(g) / g.dot(g));
            }
        }
        let pw: Vec<[Vec3; 4]> = pm.iter().map(|q| [q[0] + u_in * h_wall, q[1] + u_in * h_wall, q[2] + u_in * h_wall, q[3] + u_in * h_wall]).collect();
        best = Some(Rows { breaks, w: pw, m: pm, t: pt, fmin, fans: fans.clone() });
        if worst <= FIT_TOL {
            break;
        }
    }
    best.ok_or_else(|| miss("edge or coedge lookup failed"))
}

fn curve_of(breaks: &[f64], pieces: &[[Vec3; 4]]) -> R<BSplineCurve> {
    let s = pieces.len();
    let mut knots = vec![breaks[0]; 4];
    for b in &breaks[1..s] {
        knots.extend([*b, *b, *b]);
    }
    knots.extend([breaks[s]; 4]);
    let mut ctrl = vec![pieces[0][0]];
    for p in pieces {
        ctrl.extend([p[1], p[2], p[3]]);
    }
    BSplineCurve::new(3, knots, ctrl).map_err(|_| miss("curve or surface construction failed"))
}

fn project(frame: &Frame, c: &BSplineCurve) -> Curve2 {
    Curve2::BSpline(c.map(|p| {
        let q = p - frame.o;
        Vec2::new(q.dot(frame.x), q.dot(frame.y))
    }))
}

// ---------------------------------------------------------------------------------------------------------------- the mitre

/// The strip of one link as a function: `q(t, w)` the section point, with the derivatives the mitre's Newton needs.
pub(super) struct Sec<'a> {
    pub c: &'a Curve,
    pub dir: Vec3,
    pub sig: f64,
    pub u_in: Vec3,
    pub r: f64,
    /// distance down the wall (the cap leg is `r`; equal for a round and an equal chamfer)
    pub h: f64,
    pub chamfer: bool,
}

impl Sec<'_> {
    /// (section point, d/dt, d/dw)
    fn q(&self, t: f64, w: f64) -> (Vec3, Vec3, Vec3) {
        let (p, n, dn, g, _) = offset_terms(self.c, t, self.dir, self.sig);
        let wv = p + self.u_in * self.h;
        let tv = p - n * self.r;
        let dtv = g - dn * self.r;
        if self.chamfer {
            (wv * (1.0 - w) + tv * w, g * (1.0 - w) + dtv * w, tv - wv)
        } else {
            let c = std::f64::consts::FRAC_1_SQRT_2;
            let (n0, n1, n2) = ((1.0 - w) * (1.0 - w), 2.0 * w * (1.0 - w), w * w);
            let (d0, d1, d2) = (-2.0 * (1.0 - w), 2.0 * (1.0 - 2.0 * w), 2.0 * w);
            let den = n0 + c * n1 + n2;
            let num = wv * n0 + p * (c * n1) + tv * n2;
            let q = num / den;
            let dnum = wv * d0 + p * (c * d1) + tv * d2;
            let dden = d0 + c * d1 + d2;
            let dqw = (dnum - q * dden) / den;
            let dqt = (g * (n0 + c * n1) + dtv * n2) / den;
            (q, dqt, dqw)
        }
    }
    /// The cap contact point and its derivative.
    pub(super) fn top(&self, t: f64) -> (Vec3, Vec3) {
        let (p, n, dn, g, _) = offset_terms(self.c, t, self.dir, self.sig);
        (p - n * self.r, g - dn * self.r)
    }
}

fn solve3(a: [[f64; 3]; 3], b: [f64; 3]) -> Option<[f64; 3]> {
    let det = |m: &[[f64; 3]; 3]| m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    let d = det(&a);
    if d.abs() < 1e-300 || !d.is_finite() {
        return None;
    }
    let mut out = [0.0; 3];
    for k in 0..3 {
        let mut m = a;
        for i in 0..3 {
            m[i][k] = b[i];
        }
        out[k] = det(&m) / d;
    }
    Some(out)
}

/// One end of a link at a ring vertex.
#[derive(Clone, Copy, Debug)]
struct End {
    link: usize,
    /// the vertex is the link's `v1` (parameter `t1`)
    hi: bool,
}

/// A sharp convex corner between two links: where the two offset curves meet, and the intersection of the two strips.
struct Miter {
    ends: [End; 2],
    /// the cap contact point both links' offsets pass through
    p: Vec3,
    /// parameter of each link at that point
    tc: [f64; 2],
    /// points of the intersection edge from the wall vertex (w = 0 on both strips) to the cap vertex (w = 1)
    xs: Vec<Vec3>,
    /// (t, w) of the intersection on each link's strip, same samples
    uv: [Vec<(f64, f64)>; 2],
}

/// Where the two offsets of the cap contact (the centres of the balls rolling on the cap and the two walls) of two links meet: the
/// parameters (t on `a`, s on `b`). `ta0` / `tb0` are the parameters at the corner, `ia` / `ib` the signs that go into each edge.
pub(super) fn offset_meet(a: &Sec, ta0: f64, ia: f64, b: &Sec, tb0: f64, ib: f64, cos_th: f64) -> R<(f64, f64)> {
    let fail = |why: &str| -> R<(f64, f64)> {
        dbg(&format!("spline rim: mitre failed: {why}"));
        refuse_big(&format!("the corner of this rim cannot be rounded at this size: {why}"), "use a smaller size, or round the vertical corner edge first")
    };
    let tan_half = ((1.0 - cos_th) / (1.0 + cos_th)).max(0.0).sqrt();
    let delta = a.r * tan_half;
    let (_, ga) = a.top(ta0);
    let (_, gb) = b.top(tb0);
    let mut t = ta0 + ia * delta / ga.len().max(1e-12);
    let mut s = tb0 + ib * delta / gb.len().max(1e-12);
    let (_, e1, _, _, _) = offset_terms(a.c, ta0, a.dir, a.sig);
    let e2 = a.dir.cross(e1);
    for _ in 0..60 {
        let (pa, da) = a.top(t);
        let (pb, db) = b.top(s);
        let f = pa - pb;
        let fx = [f.dot(e1), f.dot(e2)];
        if fx[0].abs() + fx[1].abs() < 1e-13 {
            return Ok((t, s));
        }
        let j = [[da.dot(e1), -db.dot(e1)], [da.dot(e2), -db.dot(e2)]];
        let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
        if det.abs() < 1e-14 {
            return fail("the two offset curves are tangent there");
        }
        t -= (fx[0] * j[1][1] - fx[1] * j[0][1]) / det;
        s -= (j[0][0] * fx[1] - j[1][0] * fx[0]) / det;
    }
    fail("the offset curves of the two edges do not meet")
}

fn miter(a: &Sec, ta0: f64, ia: f64, b: &Sec, tb0: f64, ib: f64, cos_th: f64) -> R<([f64; 2], Vec<Vec3>, [Vec<(f64, f64)>; 2])> {
    let fail = |why: &str| -> R<_> {
        dbg(&format!("spline rim: mitre failed: {why}"));
        refuse_big(&format!("the corner of this rim cannot be rounded at this size: {why}"), "use a smaller size, or round the vertical corner edge first")
    };
    // 1. where the two offsets of the cap contact meet (2D Newton in the cap plane)
    let (t, s) = offset_meet(a, ta0, ia, b, tb0, ib, cos_th)?;
    let p = a.top(t).0;
    let tc = [t, s];
    // 2. the intersection of the strips, from the wall vertex up to the cap contact point
    let n = MITRE_N;
    let mut xs = vec![a.q(ta0, 0.0).0];
    let mut ua = vec![(ta0, 0.0)];
    let mut ub = vec![(tb0, 0.0)];
    let (mut ca, mut cb, mut cw) = (ta0, tb0, 0.0f64);
    for k in 1..n {
        let wa = k as f64 / n as f64;
        let (mut tt, mut ss, mut ww) = (ca, cb, cw.max(1e-3).min(1.0 - 1e-3));
        // a guess along the straight line between the two ends of the intersection
        tt += (tc[0] - ta0) / n as f64;
        ss += (tc[1] - tb0) / n as f64;
        ww = (ww + 1.0 / n as f64).min(1.0);
        let mut conv = false;
        for _ in 0..60 {
            let (qa, dta, _) = a.q(tt, wa);
            let (qb, dsb, dwb) = b.q(ss, ww);
            let f = qa - qb;
            if f.len() < 1e-12 {
                conv = true;
                break;
            }
            let Some(d) = solve3([[dta.x, -dsb.x, -dwb.x], [dta.y, -dsb.y, -dwb.y], [dta.z, -dsb.z, -dwb.z]], [f.x, f.y, f.z]) else {
                return fail("the strips are tangent there");
            };
            // damped step: the parameters stay in range
            let mut lam = 1.0;
            while lam > 1e-3 && (ww - lam * d[2] < -0.05 || ww - lam * d[2] > 1.05) {
                lam *= 0.5;
            }
            tt -= lam * d[0];
            ss -= lam * d[1];
            ww -= lam * d[2];
        }
        if !conv {
            return fail("the two blend faces do not meet in a clean curve there");
        }
        xs.push(a.q(tt, wa).0);
        ua.push((tt, wa));
        ub.push((ss, ww));
        ca = tt;
        cb = ss;
        cw = ww;
    }
    xs.push(p);
    ua.push((tc[0], 1.0));
    ub.push((tc[1], 1.0));
    Ok((tc, xs, [ua, ub]))
}

fn build(b: &Body, picks: &[EdgeId], sizes: &[f64], hw: Option<f64>, chamfer: bool, feature: &str, tol: f64) -> R<Body> {
    let mut out = b.clone();
    // rim edges (a ring of the pattern passes through them) and vertical corner edges (a seam of such a ring)
    let mut rim: Vec<usize> = vec![];
    let mut vert: Vec<usize> = vec![];
    for (i, &e) in picks.iter().enumerate() {
        match find_ring(&out, e) {
            Ok(_) => rim.push(i),
            Err(Miss::Refuse(x)) => return Err(Miss::Refuse(x)),
            Err(Miss::NotMine) => {
                if super::spline_vertical::is_vertical(&out, e) {
                    vert.push(i);
                } else {
                    return nm("a pick is neither a rim edge nor a vertical edge of a ring");
                }
            }
        }
    }
    if rim.is_empty() && vert.is_empty() {
        return nm("no rim or vertical pick");
    }
    let mut picked: Vec<EdgeId> = rim.iter().map(|&i| picks[i]).collect();
    let mut spare = picks.len() as u32;
    if !vert.is_empty() && hw.is_some() {
        return refuse(
            "a two-distance or distance-and-angle chamfer of the rim of a free-form profile cannot take the profile's vertical edges in the same selection",
            "chamfer the vertical edges with an equal-distance chamfer first (or in a separate feature), then the rim",
        );
    }
    if !vert.is_empty() {
        let list: Vec<(EdgeId, f64, u32)> = vert.iter().map(|&i| (picks[i], sizes[i], i as u32)).collect();
        let made = super::spline_vertical::round(&mut out, &list, chamfer, feature)?;
        picked.extend(made);
    }
    let seeds: Vec<EdgeId> = rim.iter().map(|&i| picks[i]).collect();
    let r = match seeds.first() {
        Some(_) => sizes[rim[0]],
        None => 0.0,
    };
    if rim.iter().any(|&i| (sizes[i] - r).abs() > 1e-12 * (1.0 + r)) {
        return nm("rim picks have different sizes");
    }
    let mut left: Vec<EdgeId> = seeds;
    // the volume each ring of one smooth closed edge takes away (convex) or adds (concave), by the tube formula; `None` once a
    // ring of several links (or vertical edges) is in the selection, which the check below then leaves alone
    let mut tube: Option<f64> = vert.is_empty().then_some(0.0);
    while let Some(&e0) = left.first() {
        let ring = find_ring(&out, e0)?;
        tube = match (tube, ring.links.as_slice()) {
            (Some(sum), [l]) => {
                let ed = out.edge(l.e);
                let x = tube_volume(&ed.curve, ed.t0, ed.t1, ring.dir, l.sig, r, hw.unwrap_or(r), chamfer);
                Some(sum + if ring.concave { x } else { -x })
            }
            _ => None,
        };
        let ids: Vec<EdgeId> = ring.links.iter().map(|l| l.e).collect();
        let numbering: Vec<u32> = ring
            .links
            .iter()
            .map(|l| match picks.iter().position(|&p| p == l.e) {
                Some(i) => i as u32,
                None => {
                    spare += 1;
                    spare - 1
                }
            })
            .collect();
        apply_ring(&mut out, &ring, &numbering, r, hw.unwrap_or(r), chamfer, feature, &picked, vert.is_empty())?;
        left.retain(|e| !ids.contains(e));
    }
    // the result must be a closed, valid solid
    let issues = ck_check::validate(&out, tol.max(1e-6));
    if !issues.is_empty() {
        let codes: Vec<&str> = issues.iter().map(|i| i.code).collect();
        dbg(&format!("spline rim: result invalid {:?}", issues.iter().map(|i| format!("{} {} {}", i.code, i.entity, i.detail)).collect::<Vec<_>>()));
        return Err(Miss::Refuse(BlendError::detail("blendFailed", &format!("the rounded rim of the free-form profile did not pass the validity check: {codes:?}"))));
    }
    if let Some(change) = tube {
        tube_volume_check(b, &out, change)?;
    }
    Ok(out)
}

/// The volume a round (or chamfer) of the whole rim of one smooth closed edge `c` (over `[t0, t1]`) takes away or adds: the
/// section, with the leg `cap` on the cap and `wall` down the wall, swept square to the rim. With `x` the distance from the wall
/// towards the cap contact (along `-n`, `n = sig (C' x dir) / |C'|` as in the builder) the sweep's volume element is
/// `(|C'| - x n'.C'/|C'|) dA dt`, so the volume is `A L - m K`: `A` and `m` the section's area and first moment about the
/// wall (closed forms: quarter ellipse `a b (1 - pi/4)`, `a^2 b (5/6 - pi/4)`; triangle `a b / 2`, `a^2 b / 6`), `L` the rim's
/// length and `K` the turn of `n` along it (+-2 pi). `L` and `K` are integrated from the input rim curve alone (Gauss-Legendre,
/// 8 points on each of 512 spans), nothing of the built round is used.
#[allow(clippy::too_many_arguments)]
fn tube_volume(c: &Curve, t0: f64, t1: f64, dir: Vec3, sig: f64, cap: f64, wall: f64, chamfer: bool) -> f64 {
    let (a, m) = if chamfer { (0.5 * cap * wall, cap * cap * wall / 6.0) } else { let q = std::f64::consts::FRAC_PI_4; (cap * wall * (1.0 - q), cap * cap * wall * (5.0 / 6.0 - q)) };
    let n = 512;
    let (mut len, mut turn) = (0.0, 0.0);
    for i in 0..n {
        let (s0, s1) = (t0 + (t1 - t0) * i as f64 / n as f64, t0 + (t1 - t0) * (i + 1) as f64 / n as f64);
        let h = 0.5 * (s1 - s0);
        for (x, w) in ck_topo::mass::GL {
            let [_, g, g2] = c.derivs2_arr(0.5 * (s0 + s1) + h * x);
            let gg = g.dot(g);
            len += w * h * gg.sqrt();
            turn += w * h * sig * g2.cross(dir).dot(g) / gg;
        }
    }
    a * len.abs() - m * turn * (t1 - t0).signum()
}

/// The independent check of a rounded rim made of smooth closed edges: the built body's volume (measured on its faces) must be the
/// input's plus `change` (the tube volumes, [`tube_volume`]) within 1e-5 of the change (the fitted cap contact is good to about
/// 1e-6 mm; a missing or doubled face is off by far more). Else `blendFailed` with the numbers: no body is returned.
fn tube_volume_check(b: &Body, out: &Body, change: f64) -> R<()> {
    let v_in = ck_topo::mass::mass_props(b).volume;
    let v_out = ck_topo::mass::mass_props(out).volume;
    let want = v_in + change;
    let off = v_out - want;
    let tol = 1e-5 * change.abs() + 1e-10 * v_in.abs();
    dbg(&format!("spline rim: tube check {v_out} vs {want} (change {change}, off {off:.3e})"));
    if off.is_finite() && off.abs() <= tol {
        return Ok(());
    }
    Err(Miss::Refuse(BlendError {
        detail: Some(format!(
            "the rounded rim's volume {v_out:.6} mm3 is {off:.3e} mm3 off {want:.6} mm3, the volume the round's section swept along the rim gives (change {change:.6} mm3): the round was not built exactly"
        )),
        params: vec![("hint".into(), "try a slightly different size, or round the rim in a separate feature".into())],
        ..BlendError::code("blendFailed")
    }))
}

/// What a vertex of the ring is: tangent-continuous (one normal) or a sharp convex corner.
enum Join {
    Smooth(Vec3),
    Sharp(Miter),
    /// a sharp corner with the smooth corner patch (`corner_g1.rs`)
    G1(G1c),
    /// a sharp corner where the round of one link ends on the wall of the other, which is not rounded
    End(EndJoin),
    /// a vertex between two links that are not rounded
    Skip,
}

/// The end of the round of link `a` on the wall of the unrounded link `b` (see [`end_meet`]).
struct EndJoin {
    #[allow(dead_code)]
    a: End,
    b: End,
    /// the cap vertex: where the cap contact of `a` meets the rim of `b`
    p: Vec3,
    /// its parameter on `a` and on `b`
    t: f64,
    s: f64,
    /// points of the end edge from the wall vertex (w = 0) to `p` (w = 1)
    xs: Vec<Vec3>,
    /// (t, w) of those points on the strip of `a`
    uv: Vec<(f64, f64)>,
    /// (s, depth down the wall) of those points on the wall of `b`
    sh: Vec<(f64, f64)>,
}

struct EndMeet {
    p: Vec3,
    t: f64,
    s: f64,
    xs: Vec<Vec3>,
    uv: Vec<(f64, f64)>,
    sh: Vec<(f64, f64)>,
}

impl EndMeet {
    fn with_ends(self, a: End, b: End) -> EndJoin {
        EndJoin { a, b, p: self.p, t: self.t, s: self.s, xs: self.xs, uv: self.uv, sh: self.sh }
    }
}

/// The end of the round (or chamfer) of a link at a sharp convex corner whose other link is not rounded: the strip of the round runs
/// on until it meets that link's wall (an extruded wall, square to the cap: a point lies on it when it lies on the rim curve moved
/// down the wall). `a` is the strip, `ta0` its parameter at the corner and `ia` the sign that goes into its edge; `cb` / `sig_b` /
/// `tb0` / `ib` the same of the unrounded link's rim; `cos_th` / `sin_th` the turn of the outward normals at the corner.
///
/// 1. Where the cap contact of the strip meets the rim of `b` (2D Newton in the cap plane): the cap vertex. At an obtuse corner
///    (the normals turn by less than a right angle) it lies past the corner, on the strip run on beyond its edge.
/// 2. The end edge, from the wall vertex (the corner moved down the wall by the wall leg) to the cap vertex: per section `w` the
///    point of the strip on the wall of `b` (3D Newton in (t, s, depth)).
#[allow(clippy::too_many_arguments)]
fn end_meet(a: &Sec, ta0: f64, ia: f64, cb: &Curve, sig_b: f64, tb0: f64, ib: f64, cos_th: f64, sin_th: f64, what: &str) -> R<EndMeet> {
    let fail = |why: &str| -> R<EndMeet> {
        dbg(&format!("spline rim: end on an unrounded edge failed: {why}"));
        refuse(&format!("the {what} cannot end at this corner on the edge beyond it, which is not in the selection: {why}"), "add that edge to the selection, or round it in the same feature")
    };
    let b = Sec { c: cb, dir: a.dir, sig: sig_b, u_in: a.u_in, r: 0.0, h: 0.0, chamfer: true };
    let (_, ga) = a.top(ta0);
    let [_, gb] = cb.derivs1_arr(tb0);
    let x = a.r * cos_th / sin_th;
    let mut t = ta0 - ia * x / ga.len().max(1e-12);
    let mut s = tb0 + ib * (a.r / sin_th) / gb.len().max(1e-12);
    let (_, e1, _, _, _) = offset_terms(a.c, ta0, a.dir, a.sig);
    let e2 = a.dir.cross(e1);
    let mut met = false;
    for _ in 0..60 {
        let (pa, da) = a.top(t);
        let (pb, db) = b.top(s);
        let f = pa - pb;
        let fx = [f.dot(e1), f.dot(e2)];
        if fx[0].abs() + fx[1].abs() < 1e-12 {
            met = true;
            break;
        }
        let j = [[da.dot(e1), -db.dot(e1)], [da.dot(e2), -db.dot(e2)]];
        let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
        if det.abs() < 1e-14 {
            return fail("the cap contact runs along the rim of that edge");
        }
        t -= (fx[0] * j[1][1] - fx[1] * j[0][1]) / det;
        s -= (j[0][0] * fx[1] - j[1][0] * fx[0]) / det;
    }
    if !met || !t.is_finite() || !s.is_finite() {
        return fail("the cap contact does not meet the rim of that edge");
    }
    if (s - tb0) * ib <= 0.0 {
        return fail("the cap contact meets the rim of that edge behind the corner");
    }
    let p = a.top(t).0;
    let h0 = a.h;
    let n = MITRE_N;
    let mut xs = vec![a.q(ta0, 0.0).0];
    let mut uv = vec![(ta0, 0.0)];
    let mut sh = vec![(tb0, h0)];
    let (mut ct, mut cs, mut ch) = (ta0, tb0, h0);
    for k in 1..n {
        let w = k as f64 / n as f64;
        let (mut tt, mut ss, mut hh) = (ct + (t - ta0) / n as f64, cs + (s - tb0) / n as f64, (ch - h0 / n as f64).max(0.0));
        let mut conv = false;
        for _ in 0..60 {
            let (q, dqt, _) = a.q(tt, w);
            let [pb, db] = cb.derivs1_arr(ss);
            let f = q - (pb + a.u_in * hh);
            if f.len() < 1e-12 {
                conv = true;
                break;
            }
            let Some(d) = solve3([[dqt.x, -db.x, -a.u_in.x], [dqt.y, -db.y, -a.u_in.y], [dqt.z, -db.z, -a.u_in.z]], [f.x, f.y, f.z]) else {
                return fail("the strip runs along that edge's wall");
            };
            tt -= d[0];
            ss -= d[1];
            hh -= d[2];
        }
        if !conv || hh < -1e-9 || hh > h0 + 1e-9 {
            return fail("the strip does not meet that edge's wall in a clean curve");
        }
        xs.push(a.q(tt, w).0);
        uv.push((tt, w));
        sh.push((ss, hh));
        ct = tt;
        cs = ss;
        ch = hh;
    }
    xs.push(p);
    uv.push((t, 1.0));
    sh.push((s, 0.0));
    Ok(EndMeet { p, t, s, xs, uv, sh })
}

/// `c` over `[t0, t1]` run on by `d0` before `t0` and `d1` past `t1` (parameter lengths), with the range it covers: a line or an arc
/// is its own continuation; a B-spline gets its first and last cubic pieces continued (the same polynomials).
fn extend_curve(c: &Curve, t0: f64, t1: f64, d0: f64, d1: f64) -> R<(Curve, f64, f64)> {
    match c {
        Curve::Line { .. } | Curve::Circle { .. } => Ok((c.clone(), t0 - d0, t1 + d1)),
        Curve::BSpline(bs) => {
            if bs.weights.is_some() {
                return nm("a rational rim spline cannot be run on past a corner");
            }
            let pieces = base_pieces(c, t0, t1)?;
            let mut breaks: Vec<f64> = vec![];
            let mut ps: Vec<[Vec3; 4]> = vec![];
            for q in &pieces {
                let (a, bb) = q.domain();
                if breaks.is_empty() {
                    breaks.push(a);
                }
                breaks.push(bb);
                ps.push([q.ctrl[0], q.ctrl[1], q.ctrl[2], q.ctrl[3]]);
            }
            if ps.is_empty() {
                return nm("edge range is outside the curve domain");
            }
            if d0 > 0.0 {
                let p = ps[0];
                let s = -d0 / (breaks[1] - breaks[0]);
                ps.insert(0, [blossom(&p, s, s, s), blossom(&p, s, s, 0.0), blossom(&p, s, 0.0, 0.0), p[0]]);
                breaks.insert(0, breaks[0] - d0);
            }
            if d1 > 0.0 {
                let m = ps.len();
                let p = ps[m - 1];
                let s = 1.0 + d1 / (breaks[m] - breaks[m - 1]);
                ps.push([p[3], blossom(&p, 1.0, 1.0, s), blossom(&p, 1.0, s, s), blossom(&p, s, s, s)]);
                breaks.push(breaks[m] + d1);
            }
            Ok((Curve::BSpline(curve_of(&breaks, &ps)?), t0 - d0, t1 + d1))
        }
        _ => nm("link curve kind has no exact cap contact fit"),
    }
}

struct G1c {
    ends: [End; 2],
    p: Vec3,
    tc: [f64; 2],
    n: [Vec3; 2],
}

#[allow(clippy::too_many_arguments)]
fn apply_ring(b: &mut Body, ring: &Ring, numbering: &[u32], r: f64, hw: f64, chamfer: bool, feature: &str, picked: &[EdgeId], ends_ok: bool) -> R<()> {
    let dir = ring.dir;
    let u_in = ring.u_in;
    let what = if chamfer { "chamfer" } else { "round" };
    let cap_frame = match &b.face(ring.cap).surface {
        Surface::Plane { frame } => *frame,
        _ => return nm("cap is not a plane"),
    };
    // the wall must be taller than the round (the seam edge keeps a part of its length)
    let seam_len = |s: EdgeId| -> f64 {
        let sd = b.edge(s);
        if matches!(sd.curve, Curve::Line { .. }) {
            sd.t1 - sd.t0
        } else {
            b.vertex(sd.v0).p.dist(b.vertex(sd.v1).p)
        }
    };
    let wall_min = ring.seam.values().map(|&s| seam_len(s)).fold(f64::INFINITY, f64::min);
    for (&v, &s) in &ring.seam {
        let len = seam_len(s);
        if len <= hw * (1.0 + 1e-6) {
            return refuse_big_at(
                &format!("the {what} {r} is larger than this rim allows: the wall under this rim is only {len:.3} high (at ({:.3}, {:.3}, {:.3}))", b.vertex(v).p.x, b.vertex(v).p.y, b.vertex(v).p.z),
                "use a smaller size, or make the extrusion taller",
                Some(wall_min),
            );
        }
    }
    let nl = ring.links.len();
    // an arc whose radius equals the size: its cap contact collapses to the centre
    let mut collapsed = vec![false; nl];
    for (k, l) in ring.links.iter().enumerate() {
        let ed = b.edge(l.e);
        if let Curve::Circle { frame, r: rho } = &ed.curve {
            let tm = 0.5 * (ed.t0 + ed.t1);
            let (p, n, _, _, _) = offset_terms(&ed.curve, tm, dir, l.sig);
            let s = if n.dot(p - frame.o) >= 0.0 { 1.0 } else { -1.0 };
            collapsed[k] = (rho - s * r).abs() <= 1e-7 * rho.max(1.0);
        }
    }
    // the sharp corners of the ring (the two outward normals differ): the offset is not one curve across them
    let mut sharp: HashSet<VertexId> = HashSet::new();
    {
        let mut nv: HashMap<VertexId, Vec3> = HashMap::new();
        for l in &ring.links {
            let ed = b.edge(l.e);
            for (v, t) in [(ed.v0, ed.t0), (ed.v1, ed.t1)] {
                let (_, n, _, _, _) = offset_terms(&ed.curve, t, dir, l.sig);
                match nv.get(&v) {
                    Some(m) if (*m - n).len() * r >= 3e-7 => {
                        sharp.insert(v);
                    }
                    Some(_) => {}
                    None => {
                        nv.insert(v, n);
                    }
                }
            }
        }
    }
    if ring.concave && !sharp.is_empty() {
        // a junction with a corner in its outline: the corner patch of a concave edge is not built here
        // Refused here, not handed on: the general free-form path builds a tool for this ring but its join with the body never
        // closes (open edges at every size), and it spends minutes in the boolean (and again in each size of the search and in
        // the corner-split retry) before it says so. The detail names the corner patch, which keeps the size search off.
        return refuse(
            "a junction round whose ring has a sharp corner in the outline: the corner patch of a concave edge is not built here",
            "round the sharp corners of the outline first (a fillet in the sketch at each corner), or leave this junction edge sharp",
        );
    }
    // ---- the links at each vertex of the ring
    let mut inc: Vec<(VertexId, Vec<End>)> = vec![];
    for (k, l) in ring.links.iter().enumerate() {
        let ed = b.edge(l.e);
        for (v, hi) in [(ed.v0, false), (ed.v1, true)] {
            match inc.iter_mut().find(|(x, _)| *x == v) {
                Some((_, list)) => list.push(End { link: k, hi }),
                None => inc.push((v, vec![End { link: k, hi }])),
            }
        }
    }
    // ---- the links that are rounded: the picked ones and every link joined to one of them tangentially (one pick of a smooth
    // run rounds the run). Where a rounded link meets one that is not at a sharp convex corner, its round ends on that link's wall
    // (`end_meet`).
    let mut active: Vec<bool> = ring.links.iter().map(|l| picked.contains(&l.e)).collect();
    loop {
        let mut grew = false;
        for (v, list) in &inc {
            if list.len() == 2 && !sharp.contains(v) && active[list[0].link] != active[list[1].link] {
                active[list[0].link] = true;
                active[list[1].link] = true;
                grew = true;
            }
        }
        if !grew {
            break;
        }
    }
    let partial = active.iter().any(|&a| !a);
    if partial && !ends_ok {
        return nm("sharp-corner ring with an unpicked edge");
    }
    if partial {
        PARTIAL.with(|c| c.set(true));
    }
    for (k, a) in active.iter().enumerate() {
        if !a {
            collapsed[k] = false;
        }
    }
    // how far past a corner where its round ends on an unrounded link each rounded link's rows must run: at an obtuse corner
    // (the outward normals turn by less than a right angle) the cap contact meets the next wall beyond the vertex
    let mut ext = vec![(0.0f64, 0.0f64); nl];
    for (_, list) in &inc {
        if list.len() != 2 || active[list[0].link] == active[list[1].link] {
            continue;
        }
        let (ea, eb) = if active[list[0].link] { (list[0], list[1]) } else { (list[1], list[0]) };
        let (la, lb) = (&ring.links[ea.link], &ring.links[eb.link]);
        let (eda, edb) = (b.edge(la.e), b.edge(lb.e));
        let (_, na, dna, ga, _) = offset_terms(&eda.curve, if ea.hi { eda.t1 } else { eda.t0 }, dir, la.sig);
        let (_, nb, _, _, _) = offset_terms(&edb.curve, if eb.hi { edb.t1 } else { edb.t0 }, dir, lb.sig);
        let (c, s) = (na.dot(nb).clamp(-1.0, 1.0), na.cross(nb).len());
        if s < 0.17 {
            return refuse(
                &format!("the {what} cannot end at this corner: the edge beyond it, which is not in the selection, turns by only {:.1} degrees, so the {what} would run far along it before it meets that edge's face", s.asin().to_degrees()),
                "add the next edge to the selection, or round it in the same feature",
            );
        }
        let x = r * c / s;
        if x > 0.0 {
            // (in the parameter of the cap contact, which runs slower than the rim on a convex bend)
            let speed = (ga - dna * r).len().min(ga.len());
            if speed < 1e-3 * ga.len() {
                return refuse_big(&format!("the {what} {r} is larger than this rim allows: it bends with a radius of about the size where the {what} ends"), "use a smaller size");
            }
            let dt = (2.0 * x + 0.2 * r) / speed;
            if ea.hi {
                ext[ea.link].1 = ext[ea.link].1.max(dt);
            } else {
                ext[ea.link].0 = ext[ea.link].0.max(dt);
            }
        }
    }
    // each link's curve and the range its rows cover (the edge's own, or run on past an obtuse end)
    let mut curves: Vec<(Curve, f64, f64)> = vec![];
    for (k, l) in ring.links.iter().enumerate() {
        let ed = b.edge(l.e);
        curves.push(if active[k] && ext[k] != (0.0, 0.0) { extend_curve(&ed.curve, ed.t0, ed.t1, ext[k].0, ext[k].1)? } else { (ed.curve.clone(), ed.t0, ed.t1) });
    }
    // A convex bend tighter than the size (the inward offset has a swallowtail) is trimmed where it lies on B-spline links of a
    // ring with no collapsed arc (see `find_fans`); a fan that would reach into a line or an arc, or across a sharp corner, is refused.
    // In every other ring a bend tighter than the size is refused below, as before (and in a ring only part of which is rounded).
    let fans_on = !collapsed.iter().any(|&c| c) && !partial;
    let (link_fans, vert_fan) = if fans_on { ring_fans(b, ring, r, chamfer, &sharp)? } else { (vec![vec![]; nl], HashMap::new()) };
    // pieces of every rounded link
    let mut all: Vec<Rows> = vec![];
    for (k, (l, fans)) in ring.links.iter().zip(link_fans).enumerate() {
        if !active[k] {
            all.push(Rows { breaks: vec![], w: vec![], m: vec![], t: vec![], fmin: f64::INFINITY, fans: vec![] });
            continue;
        }
        let (c, t0, t1) = &curves[k];
        all.push(rows(c, *t0, *t1, r, hw, dir, l.sig, u_in, fans)?);
    }
    // the inward offset turns inside out where the rim bends tighter than the size: 1 - r kappa <= 0 (outside the trimmed stretches)
    let fmin = all.iter().zip(&collapsed).filter(|(_, &c)| !c).map(|(x, _)| x.fmin).fold(f64::INFINITY, f64::min);
    if fmin < 0.02 {
        // tightest bend radius met: 1/k = r / (1 - fmin)
        let rho = r / (1.0 - fmin);
        if fans_on && fmin < -0.02 {
            // the offset still runs backwards outside the trimmed stretches: the rim has a bend much tighter than the size
            // (not a size near the bend's radius), so say what is true
            return refuse_big_at(
                &format!("the {what} {r} is larger than this rim allows: the rim has a bend with a radius of about {rho:.3}, much tighter than the {what}, where the inside offset could not be trimmed"),
                &format!("use a size below {:.3}, or soften the tightest bend of the profile", (rho * 0.95).max(0.0)),
                Some(rho * 0.95),
            );
        }
        if fans_on {
            // a bend tighter than the size was trimmed; what is left is a size within a hair of a bend's radius, where the
            // offset's speed is nearly zero and its loop too small to trim
            return refuse(
                &format!("the {what} {r} is almost exactly the radius of the tightest bend of the rim (about {rho:.3}), where the inside offset degenerates"),
                &format!("use a size below {:.3} or above {:.3}", rho * 0.97, rho * 1.03),
            );
        }
        return refuse_big_at(
            &format!("the {what} {r} is larger than this rim allows: it bends with a radius of about {rho:.3} on the inside of the round"),
            &format!("use a size below {:.3}, or soften the tightest bend of the profile", (rho * 0.95).max(0.0)),
            Some(rho * 0.95),
        );
    }
    // ---- the vertices of the ring: smooth or a sharp convex corner
    let secs: Vec<Sec> = ring.links.iter().enumerate().map(|(k, l)| Sec { c: &curves[k].0, dir, sig: l.sig, u_in, r, h: hw, chamfer }).collect();
    let mut joins: Vec<Join> = vec![];
    let mut lo: Vec<f64> = ring.links.iter().map(|l| b.edge(l.e).t0).collect();
    let mut hi: Vec<f64> = ring.links.iter().map(|l| b.edge(l.e).t1).collect();
    // the trimmed range of each unrounded link (its rim ends where a round that ends on its wall meets it)
    let mut keep_lo: Vec<f64> = lo.clone();
    let mut keep_hi: Vec<f64> = hi.clone();
    for (v, list) in &inc {
        if list.len() != 2 {
            return nm("ring vertex does not have exactly two links");
        }
        if !active[list[0].link] && !active[list[1].link] {
            joins.push(Join::Skip);
            continue;
        }
        let at = |e: End| {
            let ed = b.edge(ring.links[e.link].e);
            let t = if e.hi { ed.t1 } else { ed.t0 };
            let (_, n, _, g, _) = offset_terms(&ed.curve, t, dir, ring.links[e.link].sig);
            (t, n, g.normalize() * if e.hi { -1.0 } else { 1.0 })
        };
        let ((ta, na, tga), (tb, nb, tgb)) = (at(list[0]), at(list[1]));
        if (na - nb).len() * r < 3e-7 {
            if active[list[0].link] != active[list[1].link] {
                return nm("a smooth joint between a rounded and an unrounded edge");
            }
            joins.push(Join::Smooth(na));
            continue;
        }
        // a sharp corner: convex when each edge leaves on the inner side of the other's wall
        if tgb.dot(na) > -1e-9 || tga.dot(nb) > -1e-9 {
            dbg("spline rim: reflex corner");
            return nm("reflex corner");
        }
        if active[list[0].link] != active[list[1].link] {
            // the round of one link ends on the wall of the other
            let (ea, eb, t_a, t_b, n_a, n_b) = if active[list[0].link] { (list[0], list[1], ta, tb, na, nb) } else { (list[1], list[0], tb, ta, nb, na) };
            let ia = if ea.hi { -1.0 } else { 1.0 };
            let ib = if eb.hi { -1.0 } else { 1.0 };
            let lb = &ring.links[eb.link];
            let m = end_meet(&secs[ea.link], t_a, ia, &b.edge(lb.e).curve, lb.sig, t_b, ib, n_a.dot(n_b).clamp(-1.0, 1.0), n_a.cross(n_b).len(), what)?;
            if ea.hi {
                hi[ea.link] = m.t;
            } else {
                lo[ea.link] = m.t;
            }
            if eb.hi {
                keep_hi[eb.link] = keep_hi[eb.link].min(m.s);
            } else {
                keep_lo[eb.link] = keep_lo[eb.link].max(m.s);
            }
            joins.push(Join::End(m.with_ends(ea, eb)));
            let _ = v;
            continue;
        }
        let cos_th = na.dot(nb).clamp(-1.0, 1.0);
        let ia = if list[0].hi { -1.0 } else { 1.0 };
        let ib = if list[1].hi { -1.0 } else { 1.0 };
        if super::corner_g1::smooth() {
            if chamfer {
                return refuse("a smooth corner (cornerStyle smooth) is not available for a chamfer: its faces are not tangent to the walls", "use cornerStyle mitre for a chamfer, or round the rim");
            }
            let (t, s) = offset_meet(&secs[list[0].link], ta, ia, &secs[list[1].link], tb, ib, cos_th)?;
            let tc = [t, s];
            for (e, t) in list.iter().zip(tc) {
                if e.hi {
                    hi[e.link] = hi[e.link].min(t);
                } else {
                    lo[e.link] = lo[e.link].max(t);
                }
            }
            let p = secs[list[0].link].top(t).0;
            joins.push(Join::G1(G1c { ends: [list[0], list[1]], p, tc, n: [na, nb] }));
            continue;
        }
        let (tc, xs, uv) = miter(&secs[list[0].link], ta, ia, &secs[list[1].link], tb, ib, cos_th)?;
        for (e, t) in list.iter().zip(tc) {
            if e.hi {
                hi[e.link] = hi[e.link].min(t);
            } else {
                lo[e.link] = lo[e.link].max(t);
            }
        }
        let p = xs[xs.len() - 1];
        joins.push(Join::Sharp(Miter { ends: [list[0], list[1]], p, tc, xs, uv }));
        let _ = v;
    }
    for (k, l) in ring.links.iter().enumerate() {
        let ed = b.edge(l.e);
        let min_len = 1e-6 * (ed.t1 - ed.t0).abs().max(1e-3);
        if !active[k] {
            if keep_hi[k] - keep_lo[k] < min_len {
                return refuse_big(&format!("the {what} {r} is larger than this rim allows: it runs past the far end of an edge beyond its end, which is not in the selection"), "use a smaller size, or add that edge to the selection");
            }
            continue;
        }
        if hi[k] - lo[k] < min_len || hi[k] > curves[k].2 + 1e-9 || lo[k] < curves[k].1 - 1e-9 {
            return refuse_big(&format!("the {what} {r} is larger than this rim allows: an edge of this rim is shorter than the mitres at its two ends need"), "use a smaller size");
        }
    }
    // where a round ends on the wall of an unrounded link, its cap contact runs into that link's rim: that is its end, not a neck
    let end_zones: Vec<(Vec3, f64)> = inc
        .iter()
        .zip(&joins)
        .filter_map(|((v, _), j)| match j {
            Join::End(m) => Some((b.vertex(*v).p, b.vertex(*v).p.dist(m.p) + 1.5 * r)),
            _ => None,
        })
        .collect();
    // the offset must not run into another part of the rim or into a neighbour on the cap (the rim of a link that is not rounded
    // only must not be reached: the cap face between it and the round keeps some width)
    let mut rim_pts: Vec<Vec3> = vec![];
    let mut bare_pts: Vec<Vec3> = vec![];
    let step = (r / 6.0).max(0.05);
    for (k, l) in ring.links.iter().enumerate() {
        let pts = b.sample_edge(l.e, step * step / 8.0);
        if active[k] {
            rim_pts.extend(pts);
        } else {
            bare_pts.extend(pts.into_iter().filter(|p| !end_zones.iter().any(|(c, rad)| p.dist(*c) < *rad)));
        }
    }
    let mut t_pts: Vec<Vec3> = vec![];
    for (k, rw) in all.iter().enumerate() {
        for (j, q) in rw.t.iter().enumerate() {
            if rw.breaks[j + 1] <= lo[k] + 1e-9 || rw.breaks[j] >= hi[k] - 1e-9 {
                continue;
            }
            for s in [0.0, 0.5] {
                let par = rw.breaks[j] + s * (rw.breaks[j + 1] - rw.breaks[j]);
                if par >= lo[k] - 1e-9 && par <= hi[k] + 1e-9 {
                    t_pts.push(bez(q, s));
                }
            }
        }
    }
    let limit = r * 0.97;
    // a spatial grid keeps this near-linear
    let cell = r.max(0.05);
    let key = |p: Vec3| ((p.x / cell).floor() as i64, (p.y / cell).floor() as i64, (p.z / cell).floor() as i64);
    let mut grid: HashMap<(i64, i64, i64), Vec<Vec3>> = HashMap::new();
    for &p in &rim_pts {
        grid.entry(key(p)).or_default().push(p);
    }
    for &tp in &t_pts {
        let (kx, ky, kz) = key(tp);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(v) = grid.get(&(kx + dx, ky + dy, kz + dz)) {
                        if v.iter().any(|p| p.dist(tp) < limit) {
                            dbg(&format!("spline rim: offset point {tp:?} is within {:.4} of the rim (size {r})", v.iter().map(|p| p.dist(tp)).fold(f64::INFINITY, f64::min)));
                            NECK.with(|c| c.set(partial));
                            return refuse_big(
                                &format!("the {what} {r} is larger than this rim allows: the inside of the round runs into another part of the same rim (a neck narrower than twice the size)"),
                                "use a smaller size",
                            );
                        }
                    }
                }
            }
        }
    }
    if !bare_pts.is_empty() {
        let near = 0.05 * r + 1e-4;
        let mut grid: HashMap<(i64, i64, i64), Vec<Vec3>> = HashMap::new();
        for &p in &bare_pts {
            grid.entry(key(p)).or_default().push(p);
        }
        for &tp in &t_pts {
            let (kx, ky, kz) = key(tp);
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if grid.get(&(kx + dx, ky + dy, kz + dz)).is_some_and(|v| v.iter().any(|p| p.dist(tp) < near)) {
                            return refuse_big(&format!("the {what} {r} is larger than this rim allows: the inside of the round reaches an edge of the rim that is not in the selection"), "use a smaller size");
                        }
                    }
                }
            }
        }
    }
    // the cap contact curves of two far apart parts of the ring must not touch (the cap face between them would have no width: a
    // neck of exactly twice the size)
    {
        let mut ts: Vec<(Vec3, f64)> = vec![];
        let mut acc = 0.0;
        for (k, rw) in all.iter().enumerate() {
            // the samples of this link in the order the cap's loop runs along it
            let mut mine: Vec<Vec3> = vec![];
            for (j, q) in rw.t.iter().enumerate() {
                // fine enough that two curves closer than the width are caught: a sample every half size or so
                let chord = q[0].dist(q[1]) + q[1].dist(q[2]) + q[2].dist(q[3]);
                let m = ((chord / (0.25 * r)).ceil() as usize).clamp(2, 200);
                for i in 0..m {
                    let s = i as f64 / m as f64;
                    let par = rw.breaks[j] + s * (rw.breaks[j + 1] - rw.breaks[j]);
                    if par >= lo[k] - 1e-9 && par <= hi[k] + 1e-9 {
                        mine.push(bez(q, s));
                    }
                }
            }
            if b.coedge(ring.links[k].c_cap).rev {
                mine.reverse();
            }
            for p in mine {
                if let Some((pp, _)) = ts.last() {
                    acc += pp.dist(p);
                }
                ts.push((p, acc));
            }
        }
        let total = acc;
        let width = 0.05 * r + 1e-4;
        let cellw = (2.0 * r).max(0.05);
        let keyw = |p: Vec3| ((p.x / cellw).floor() as i64, (p.y / cellw).floor() as i64, (p.z / cellw).floor() as i64);
        let mut gridw: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
        for (i, (p, _)) in ts.iter().enumerate() {
            gridw.entry(keyw(*p)).or_default().push(i);
        }
        for (i, (p, si)) in ts.iter().enumerate() {
            let (kx, ky, kz) = keyw(*p);
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        for &j in gridw.get(&(kx + dx, ky + dy, kz + dz)).into_iter().flatten() {
                            let (q, sj) = ts[j];
                            let gap = (si - sj).abs();
                            // far apart along the curve, both ways round the ring
                            if gap > 3.0 * r && total - gap > 3.0 * r && p.dist(q) < width && j != i {
                                NECK.with(|c| c.set(partial));
                                return refuse_big(
                                    &format!("the {what} {r} is larger than this rim allows: two parts of this rim are less than twice the size apart, the cap face between them would be reduced to nothing"),
                                    "use a smaller size",
                                );
                            }
                        }
                    }
                }
            }
        }
    }
    // other loops of the cap must stay clear of the round's cap contact
    for &lp in &b.face(ring.cap).loops {
        if b.lp(lp).coedges.iter().any(|&c| ring.links.iter().any(|l| l.e == b.coedge(c).edge)) {
            continue;
        }
        for &c in &b.lp(lp).coedges {
            for p in b.sample_edge(b.coedge(c).edge, 1e-3) {
                if t_pts.iter().any(|q| q.dist(p) < 1.0e-3 + 0.0) || rim_pts.iter().any(|q| q.dist(p) < r * 1.0) {
                    return refuse_big("the round reaches another edge of the same face", "use a smaller size, or round the other edges first");
                }
            }
        }
    }
    // ---- vertices: the old one becomes the wall vertex; a new cap vertex and the edge between them
    // (arcs that collapse put the cap vertices of their two ends together)
    let verts: Vec<VertexId> = inc.iter().map(|(v, _)| *v).collect();
    let mut leader: HashMap<VertexId, VertexId> = verts.iter().map(|&v| (v, v)).collect();
    fn root(m: &HashMap<VertexId, VertexId>, mut v: VertexId) -> VertexId {
        while m[&v] != v {
            v = m[&v];
        }
        v
    }
    for (k, l) in ring.links.iter().enumerate() {
        if collapsed[k] {
            let (a, c) = (root(&leader, b.edge(l.e).v0), root(&leader, b.edge(l.e).v1));
            if a != c {
                leader.insert(c, a);
            }
        }
    }
    let mut cap_of_leader: HashMap<VertexId, VertexId> = HashMap::new();
    let mut cap_v: HashMap<VertexId, VertexId> = HashMap::new();
    let mut join_e: HashMap<VertexId, EdgeId> = HashMap::new();
    for ((v, _), j) in inc.iter().zip(&joins) {
        if matches!(j, Join::Skip) {
            continue;
        }
        let p = b.vertex(*v).p;
        let wp = p + u_in * hw;
        let tp = match j {
            Join::Smooth(n) => vert_fan.get(v).copied().unwrap_or(p - *n * r),
            Join::Sharp(m) => m.p,
            Join::G1(g) => g.p,
            Join::End(m) => m.p,
            Join::Skip => unreachable!(),
        };
        let ld = root(&leader, *v);
        let tv = match cap_of_leader.get(&ld) {
            Some(&t) => t,
            None => {
                let t = b.add_vertex(tp);
                cap_of_leader.insert(ld, t);
                t
            }
        };
        b.vertices[v.idx()].p = wp;
        cap_v.insert(*v, tv);
        let ae = match j {
            Join::G1(_) | Join::Skip => None,
            Join::Sharp(Miter { xs, .. }) | Join::End(EndJoin { xs, .. }) => {
                let curve = interpolate(xs, 3, Param::Uniform).map_err(|_| miss("curve or surface construction failed"))?;
                Some(b.add_edge(Curve::BSpline(curve), 0.0, 1.0, *v, tv))
            }
            Join::Smooth(n) => {
                Some(if chamfer {
                    let dv = tp - wp;
                    b.add_edge(Curve::Line { o: wp, d: dv.normalize() }, 0.0, dv.len(), *v, tv)
                } else {
                    // the quarter circle as the rational quadratic of the blend face's own section (parameter w in [0, 1]), so that the
                    // edge and the face's boundary line u = const agree to the last bit
                    let _ = n;
                    let q = BSplineCurve::new_rational(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], vec![wp, p, tp], vec![1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0]).map_err(|_| miss("curve or surface construction failed"))?;
                    b.add_edge(Curve::BSpline(q), 0.0, 1.0, *v, tv)
                })
            }
        };
        if let Some(ae) = ae {
            join_e.insert(*v, ae);
        }
        // the seam edge loses the first r of its length at this end
        if let Some(&s) = ring.seam.get(v) {
            let is_line = matches!(b.edge(s).curve, Curve::Line { .. });
            if is_line {
                if b.edge(s).v1 == *v {
                    b.edges[s.idx()].t1 -= hw;
                } else {
                    b.edges[s.idx()].t0 += hw;
                }
            } else {
                let (t_new, _) = crate::boolean::imprint::dist_in_range(&b.edge(s).curve, (b.edge(s).t0, b.edge(s).t1), wp);
                if b.edge(s).v1 == *v {
                    b.edges[s.idx()].t1 = t_new;
                } else {
                    b.edges[s.idx()].t0 = t_new;
                }
            }
        }
        // a round that ends on the wall of an unrounded link: that link's rim now starts at the cap vertex, and the end edge
        // joins its wall's loop between the seam and the rim
        if let (Join::End(m), Some(ae)) = (j, ae) {
            let lb = &ring.links[m.b.link];
            {
                let e = &mut b.edges[lb.e.idx()];
                if m.b.hi {
                    e.v1 = tv;
                    e.t1 = m.s;
                } else {
                    e.v0 = tv;
                    e.t0 = m.s;
                }
            }
            let c_rim = lb.c_wall;
            let lpw = b.coedge(c_rim).lp;
            let pos = b.lp(lpw).coedges.iter().position(|&c| c == c_rim).ok_or_else(|| miss("edge or coedge lookup failed"))?;
            // on the wall: the rim's pcurve, moved down the wall by the depth of each point
            let pc = match wall_line_pcurve(&b.coedge(c_rim).pcurve, b.edge(lb.e).t0, b.edge(lb.e).t1) {
                Some((o, d)) => {
                    let pc = Curve2::Line { o, d };
                    let pts: Vec<Vec2> = m.sh.iter().map(|&(sb, h)| pc.eval(sb) + Vec2::new(lb.ax[0].dot(u_in) * h, lb.ax[1].dot(u_in) * h)).collect();
                    interpolate(&pts, 3, Param::Uniform).ok().map(Curve2::BSpline)
                }
                None => None,
            };
            let starts_here = b.coedge_start(c_rim) == tv;
            let c = b.add_coedge(lpw, ae, !starts_here, pc);
            let list = &mut b.loops[lpw.idx()].coedges;
            list.pop();
            list.insert(if starts_here { pos } else { pos + 1 }, c);
        }
    }
    // ---- links
    let sh = cap_frame;
    // smooth corners: each link's end section (the arc and its new wall vertex) and the rows the patch is cut from
    let mut g1_end: HashMap<(usize, bool), (VertexId, EdgeId)> = HashMap::new();
    let mut g1_rows: Vec<Option<(BSplineCurve, BSplineCurve)>> = vec![None; nl];
    for (k, (l, rw)) in ring.links.iter().zip(&all).enumerate() {
        if !active[k] {
            continue;
        }
        let ed = b.edge(l.e).clone();
        let (t0, t1) = (ed.t0, ed.t1);
        let wc = curve_of(&rw.breaks, &rw.w)?;
        let mc = curve_of(&rw.breaks, &rw.m)?;
        let tc = curve_of(&rw.breaks, &rw.t)?;
        for hi_end in [false, true] {
            let v = if hi_end { ed.v1 } else { ed.v0 };
            let ix = inc.iter().position(|(x, _)| *x == v).unwrap();
            if let Join::G1(g) = &joins[ix] {
                let side = if g.ends[0].link == k && g.ends[0].hi == hi_end { 0 } else { 1 };
                let arc = super::corner_g1::end_arc(&wc, &mc, g.tc[side], g.p)?;
                let wa = b.add_vertex(arc.eval(0.0));
                let ae = b.add_edge(Curve::BSpline(arc), 0.0, 1.0, wa, cap_v[&v]);
                g1_end.insert((k, hi_end), (wa, ae));
                g1_rows[k] = Some((wc.clone(), mc.clone()));
            }
        }
        // the surface: u = t, v = 0 at the first row
        let nu = mc.ctrl.len();
        let (rows3, wts): (Vec<&BSplineCurve>, Vec<f64>) = if chamfer { (vec![&wc, &tc], vec![]) } else { (vec![&wc, &mc, &tc], vec![1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0]) };
        let build_surface = |flip: bool| -> R<BSplineSurface> {
            let mut order: Vec<usize> = (0..rows3.len()).collect();
            if flip {
                order.reverse();
            }
            let nv = rows3.len();
            let mut ctrl = Vec::with_capacity(nu * nv);
            let mut weights = Vec::with_capacity(nu * nv);
            for i in 0..nu {
                for &j in &order {
                    ctrl.push(rows3[j].ctrl[i]);
                    weights.push(if chamfer { 1.0 } else { wts[j] });
                }
            }
            let (deg_v, kv) = if chamfer { (1, vec![0.0, 0.0, 1.0, 1.0]) } else { (2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0]) };
            BSplineSurface::new(3, deg_v, mc.knots.clone(), kv, nu, nv, ctrl, if chamfer { None } else { Some(weights) }).map_err(|_| miss("curve or surface construction failed"))
        };
        // natural normal against the outward one at the middle of the face
        let tm = 0.5 * (lo[k] + hi[k]);
        let (_, n_mid, _, _, _) = offset_terms(&ed.curve, tm, dir, l.sig);
        let want = if ring.concave { (ring.ncap - n_mid).normalize() } else { (n_mid + ring.ncap).normalize() };
        let mut surf = build_surface(false)?;
        let mut flipped = false;
        let nat = Surface::BSpline(Box::new(surf.clone())).normal(tm, 0.5);
        if nat.dot(want) < 0.0 {
            surf = build_surface(true)?;
            flipped = true;
        }
        // the old edge becomes the wall contact, the new one the cap contact (exact where the rim is a line or an arc)
        let cap_curve: Curve;
        {
            let e = &mut b.edges[l.e.idx()];
            match &ed.curve {
                Curve::Line { o, d } => {
                    e.curve = Curve::Line { o: *o + u_in * hw, d: *d };
                    cap_curve = Curve::Line { o: *o - n_mid * r, d: *d };
                }
                Curve::Circle { frame, r: rho } => {
                    let (p, n, _, _, _) = offset_terms(&ed.curve, tm, dir, l.sig);
                    let s = if n.dot(p - frame.o) >= 0.0 { 1.0 } else { -1.0 };
                    e.curve = Curve::Circle { frame: Frame { o: frame.o + u_in * hw, ..*frame }, r: *rho };
                    cap_curve = Curve::Circle { frame: *frame, r: (rho - s * r).max(0.0) };
                }
                Curve::Ellipse { frame, a, b: bb } => {
                    // the wall contact of an elliptic rim is the same ellipse moved down the wall (exact), the cap contact the fitted offset
                    e.curve = Curve::Ellipse { frame: Frame { o: frame.o + u_in * hw, ..*frame }, a: *a, b: *bb };
                    cap_curve = Curve::BSpline(tc.clone());
                }
                _ => {
                    e.curve = Curve::BSpline(wc.clone());
                    cap_curve = Curve::BSpline(tc.clone());
                }
            }
        }
        // the wall coedge: the line at the new v
        if let Some((o, d)) = wall_line_pcurve(&b.coedge(l.c_wall).pcurve, ed.t0, ed.t1) {
            let sh2 = Vec2::new(l.ax[0].dot(u_in) * hw, l.ax[1].dot(u_in) * hw);
            b.coedges[l.c_wall.idx()].pcurve = Some(Curve2::Line { o: o + sh2, d });
        }
        // the cap contact edge
        let (v0, v1) = (ed.v0, ed.v1);
        let ce: Option<EdgeId> = if collapsed[k] {
            // no edge: the coedge leaves the cap's loop
            let c = l.c_cap;
            let old = b.coedge(c).edge;
            b.edges[old.idx()].coedges.retain(|&x| x != c);
            let lpid = b.coedge(c).lp;
            b.loops[lpid.idx()].coedges.retain(|&x| x != c);
            b.coedges[c.idx()].alive = false;
            None
        } else {
            let ce = b.add_edge(cap_curve.clone(), lo[k], hi[k], cap_v[&v0], cap_v[&v1]);
            let old = b.coedge(l.c_cap).edge;
            b.edges[old.idx()].coedges.retain(|&c| c != l.c_cap);
            b.coedges[l.c_cap.idx()].edge = ce;
            b.coedges[l.c_cap.idx()].pcurve = match &cap_curve {
                Curve::BSpline(c) => Some(project(&sh, c)),
                other => ck_topo::make::plane_pcurve(&sh, other),
            };
            b.edges[ce.idx()].coedges.push(l.c_cap);
            Some(ce)
        };
        // the blend face
        let shell = b.face(ring.cap).shell;
        let fid = b.add_face(shell, Surface::BSpline(Box::new(surf)), true, FaceName::blend(feature, numbering[k]));
        let lp = b.add_loop(fid);
        let line_u = |w: f64| Curve2::Line { o: Vec2::new(0.0, w), d: Vec2::new(1.0, 0.0) };
        // bottom (w = 0) forward, right up, top (w = 1) backward, left down
        let (bottom_e, top_e) = if flipped { (ce, Some(l.e)) } else { (Some(l.e), ce) };
        let (vb, vt) = if flipped { (1.0, 0.0) } else { (0.0, 1.0) };
        let _ = (vb, vt);
        if let Some(e) = bottom_e {
            b.add_coedge(lp, e, false, Some(line_u(0.0)));
        }
        // the edge at one end of the face: the shared arc or the mitre
        let end_pc = |b: &Body, hi_end: bool| -> R<Curve2> {
            let v = if hi_end { v1 } else { v0 };
            let ix = inc.iter().position(|(x, _)| *x == v).unwrap();
            match &joins[ix] {
                Join::Smooth(_) => {
                    let u = if hi_end { t1 } else { t0 };
                    let span = b.edge(join_e[&v]).t1;
                    Ok(if flipped { Curve2::Line { o: Vec2::new(u, 1.0), d: Vec2::new(0.0, -1.0 / span) } } else { Curve2::Line { o: Vec2::new(u, 0.0), d: Vec2::new(0.0, 1.0 / span) } })
                }
                Join::G1(g) => {
                    let side = if g.ends[0].link == k && g.ends[0].hi == hi_end { 0 } else { 1 };
                    let u = g.tc[side];
                    Ok(if flipped { Curve2::Line { o: Vec2::new(u, 1.0), d: Vec2::new(0.0, -1.0) } } else { Curve2::Line { o: Vec2::new(u, 0.0), d: Vec2::new(0.0, 1.0) } })
                }
                Join::Sharp(m) => {
                    // which of the corner's two ends is this link's (a link meeting itself takes the matching end)
                    let side = if m.ends[0].link == k && m.ends[0].hi == hi_end { 0 } else { 1 };
                    let pts: Vec<Vec2> = m.uv[side].iter().map(|&(t, w)| Vec2::new(t, if flipped { 1.0 - w } else { w })).collect();
                    interpolate(&pts, 3, Param::Uniform).map(Curve2::BSpline).map_err(|_| miss("curve or surface construction failed"))
                }
                Join::End(m) => {
                    let pts: Vec<Vec2> = m.uv.iter().map(|&(t, w)| Vec2::new(t, if flipped { 1.0 - w } else { w })).collect();
                    interpolate(&pts, 3, Param::Uniform).map(Curve2::BSpline).map_err(|_| miss("curve or surface construction failed"))
                }
                Join::Skip => Err(miss("edge or coedge lookup failed")),
            }
        };
        let (pc1, pc0) = (end_pc(b, true)?, end_pc(b, false)?);
        let end_e = |hi_end: bool, v: VertexId| g1_end.get(&(k, hi_end)).map_or_else(|| join_e[&v], |x| x.1);
        b.add_coedge(lp, end_e(true, v1), flipped, Some(pc1));
        if let Some(e) = top_e {
            b.add_coedge(lp, e, true, Some(line_u(1.0)));
        }
        b.add_coedge(lp, end_e(false, v0), !flipped, Some(pc0));
    }
    // ---- the smooth corner patches
    for (ix, (v, _)) in inc.iter().enumerate() {
        let Join::G1(g) = &joins[ix] else { continue };
        let mk = |side: usize| -> super::corner_g1::End {
            let e = g.ends[side];
            let (wa, arc) = g1_end[&(e.link, e.hi)];
            let (wc, mc) = g1_rows[e.link].clone().unwrap();
            super::corner_g1::End { wall_edge: ring.links[e.link].e, c_wall: ring.links[e.link].c_wall, hi: e.hi, tc: g.tc[side], wa, arc, wc, mc, n: g.n[side] }
        };
        let tcorner = |side: usize| {
            let ed = b.edge(ring.links[g.ends[side].link].e);
            if g.ends[side].hi { ed.t1 } else { ed.t0 }
        };
        let (ta, tb) = (tcorner(0), tcorner(1));
        let shell = b.face(ring.cap).shell;
        super::corner_g1::finish(b, shell, feature, *v, cap_v[v], [mk(0), mk(1)], ring.ncap, ta, tb)?;
    }
    Ok(())
}

#[cfg(test)]
mod nan_tests {
    use super::*;

    #[test]
    fn cuts_sort_and_a_nan_is_a_refusal_not_a_panic() {
        let mut ok = [0.7, 0.1, 0.4];
        assert!(sort_cuts(&mut ok).is_ok());
        assert_eq!(ok, [0.1, 0.4, 0.7]);
        let mut bad = [0.7, f64::NAN, 0.4];
        assert!(matches!(sort_cuts(&mut bad), Err(Miss::Refuse(e)) if e.code == "blendUnsupported"));
    }
}
