//! The selection driver: tangent-chain retries, rounds of non-conflicting edges, one blend op per round.

use super::BlendError;
use crate::boolean::Op;
use ck_geom::{surface::Surface, Vec3};
use ck_topo::body::{Body, EdgeId, FaceId, FaceName, Role};
use super::{analytic::*, apply::*, chain::*, diag::*, ends::*, find::*, layout::*, model::*};

/// Shared fillet / chamfer driver (see [`fillet`]).
pub fn blend_edges(b: &Body, edges: &[(String, String, Vec3)], spec: Spec, feature: &str, tol: f64) -> Result<Body, BlendError> {
    let _scope = super::dispatch::begin();
    if super::dispatch::outermost() {
        GROUP_OVERFLOW.with(|c| *c.borrow_mut() = None);
    }
    // a build that cannot finish (a rim round whose tool never settles ran 19 s to its refusal) is cut: the intersection
    // searches poll the limits and find nothing once one has passed, and whatever the build then returns is replaced by a
    // refusal that says why. There are two limits, and the first to pass ends the build: a work count, the same on every
    // machine, and a clock limit where the host has one. At the rates measured the clock passes first, so load can still
    // decide whether a slow build finishes
    let _work = super::dispatch::outermost().then(|| ck_core::budget::WorkScope::start(BLEND_BUILD_WORK));
    // (a limit the caller already runs that ends sooner is left to govern: a nested feature scope would replace it, and the build
    // would then run past the caller's featureTimeMs / regenTimeMs; its expiry is reported by the feature as a budget error)
    let own_cap = super::dispatch::outermost() && ck_core::budget::remaining_ms().is_none_or(|left| left > BLEND_BUILD_MS);
    let _budget = own_cap.then(|| ck_core::budget::Scope::start(ck_core::budget::Which::Feature, Some(BLEND_BUILD_MS)));
    // (the points of the feature's own picks, for the builders that work on part of it: `ALL_PICKS`)
    let outer = super::dispatch::outermost();
    if outer {
        ALL_PICKS.with(|a| *a.borrow_mut() = edges.iter().map(|x| x.2).collect());
        FEATURE_START.with(|o| *o.borrow_mut() = Some(b.clone()));
    }
    // a chordal round whose edges all turn by one angle is the circular round of the matching radius: built as that (a corner of
    // chordal rounds of different radii is refused)
    let converted = chord_as_circular(b, edges, spec);
    if converted.is_err() {
        super::dispatch::chosen(super::dispatch::BlendPath::Analytic);
    }
    // (a partly rounded spline rim refused for a neck is handed on; its refusal is the answer when the other builders fail too)
    let caller = super::spline_rim::take_partial_refusal();
    let r = converted.and_then(|spec| blend_edges_paths(b, edges, spec, feature, tol));
    let handed = super::spline_rim::take_partial_refusal();
    super::spline_rim::put_partial_refusal(caller);
    let r = match (r, handed) {
        (Err(_), Some(e)) => Err(e),
        (r, _) => r,
    };
    if outer {
        ALL_PICKS.with(|a| a.borrow_mut().clear());
        FEATURE_START.with(|o| *o.borrow_mut() = None);
    }
    let r = if ck_core::budget::expired() {
        // (`report` names a clock limit; without one it was a work limit)
        let limit = match ck_core::budget::report() {
            Some((_, ms, _)) => format!("{} s", ms / 1000.0),
            None => "its work limit".into(),
        };
        Err(BlendError::detail("blendFailed", &format!("the blend did not finish within {limit}; try fewer edges, a smaller radius, or round in separate steps")))
    } else {
        r
    };
    super::dispatch::finish(r.is_ok());
    r
}

/// The angle `phi` by which the faces of a straight or circular edge turn (between their outward normals), when it is the same
/// at the edge's two ends and its middle (to 1e-9 rad); `None` for another edge, a face other than a plane, cylinder, cone,
/// sphere or torus, or an angle that changes along the edge.
fn constant_turn_angle(b: &Body, e: EdgeId) -> Option<f64> {
    let ed = b.edge(e);
    let fs = b.edge_faces(e);
    if fs.len() != 2 || fs[0] == fs[1] || !(matches!(ed.curve, ck_geom::curve::Curve::Line { .. }) || ed.curve.circle_info().is_some()) {
        return None;
    }
    let nrm = |f: FaceId, p: Vec3| -> Option<Vec3> {
        match &b.face(f).surface {
            Surface::Plane { .. } => Some(b.planar_normal(f).normalize()),
            sf @ (Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } | Surface::Torus { .. }) => {
                let (u, v) = sf.closest_param(p);
                Some(b.outward_normal(f, u, v).normalize())
            }
            _ => None,
        }
    };
    let mut phi: Option<f64> = None;
    for k in 0..3 {
        let p = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * 0.5 * k as f64);
        let a = nrm(fs[0], p)?.dot(nrm(fs[1], p)?).clamp(-1.0, 1.0).acos();
        if !a.is_finite() {
            return None;
        }
        match phi {
            None => phi = Some(a),
            Some(x) if (x - a).abs() <= 1e-9 => {}
            Some(_) => return None,
        }
    }
    phi
}

/// A chordal round (`FilletProfile::Chord`, its size the chord width `w`) is, on an edge whose faces turn by `phi`, the circular
/// round of radius `w / (2 sin(phi / 2))` (`analytic.rs` builds each edge so). When every picked edge turns by the same angle
/// the whole selection IS the circular round of that one radius, corners and ends included: it is built as that round (and
/// judged by the circular round's volume bounds). Picks that turn by different angles get rounds of different radii; where
/// three of them meet at a corner the ball that joins them would need one radius for all three, so such a corner is refused
/// with the reason (before, the ball was built with the chord width as its radius: a sphere standing out of the rounds, the
/// rounds cut short beside it). Any other spec is returned unchanged.
fn chord_as_circular(b: &Body, edges: &[(String, String, Vec3)], spec: Spec) -> Result<Spec, BlendError> {
    let Spec::Fillet(w, FilletProfile::Chord) = spec else { return Ok(spec) };
    if !(w > 0.0) || !w.is_finite() || EDGE_RADII.with(|c| c.borrow().is_some()) {
        return Ok(spec);
    }
    let Some(eids) = edges.iter().map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect::<Option<Vec<EdgeId>>>() else { return Ok(spec) };
    let fits = |p: f64| p > 1e-9 && p < std::f64::consts::PI - 1e-9;
    let phis: Vec<Option<f64>> = eids.iter().map(|&e| constant_turn_angle(b, e)).collect();
    if let Some(Some(p0)) = phis.first().copied() {
        if fits(p0) && phis.iter().all(|p| p.is_some_and(|p| (p - p0).abs() <= 1e-9)) {
            return Ok(Spec::Fillet(w / (2.0 * (0.5 * p0).sin()), FilletProfile::Circular));
        }
    }
    if let Some(c) = super::corner::find_corner(b, &eids).first() {
        let vp = b.vertex(c.vertex).p;
        let radii: Vec<String> = c
            .edges
            .iter()
            .map(|&e| constant_turn_angle(b, e).filter(|p| fits(*p)).map_or_else(|| "not constant".to_string(), |p| format!("{:.6}", w / (2.0 * (0.5 * p).sin()))))
            .collect();
        return Err(BlendError {
            detail: Some(format!(
                "a chordal round of width {w} where three picked edges meet at ({:.3}, {:.3}, {:.3}): a corner of chordal rounds is built only when every picked edge turns by the same angle between its faces (it is then the circular round of radius w / (2 sin(angle / 2))); here the picks turn by different angles, and the rounds at this corner would have the radii {}",
                vp.x,
                vp.y,
                vp.z,
                radii.join(", ")
            )),
            params: vec![("hint".into(), "use the circular profile for these edges (with a radius for each edge where they differ), or round the edges that meet at this corner in a feature of their own".into())],
            ..BlendError::code("blendCorner")
        });
    }
    Ok(spec)
}

thread_local! {
    /// A point on every edge the feature picked (set by the outermost `blend_edges`): the staged builders blend part of the
    /// selection at a time, and a tool can still tell whether an edge at its end belongs to the feature.
    pub(super) static ALL_PICKS: std::cell::RefCell<Vec<Vec3>> = const { std::cell::RefCell::new(Vec::new()) };
    /// The body the feature started from (set with `ALL_PICKS`).
    pub(super) static FEATURE_START: std::cell::RefCell<Option<Body>> = const { std::cell::RefCell::new(None) };
}

/// Host-clock ms after which a failed attempt of the selection driver starts no alternative attempt (each rebuilds the
/// whole selection): a selection that took this long to fail is refused with that failure. (Set well above what a part
/// on a slow host spends before an alternative attempt that builds: 6 s risked cutting those off on the wasm build.)
pub const RETRY_MS: f64 = 20_000.0;

/// Most work ([`ck_core::budget::work`]) one blend build may do. The builds measured do 0.3 to 1.5 million units a second
/// (native), the largest that succeeds about 20 million: this is what the fastest of them does in 100 s.
pub const BLEND_BUILD_WORK: u64 = 150_000_000;

/// Longest one blend build may run (ms of the host clock; no limit where the host has none). At the measured rates this
/// passes before [`BLEND_BUILD_WORK`] does, except for loops that count work very fast. It is the default feature limit, so inside a regeneration with default options the feature's own
/// limit governs, whose `featureBudgetExceeded` is never kept in the regen cache.
pub const BLEND_BUILD_MS: f64 = ck_core::budget::DEFAULT_FEATURE_MS;

/// The dispatch proper: the builders are tried in this order, and each that declines records why (`dispatch.rs`).
fn blend_edges_paths(b: &Body, edges: &[(String, String, Vec3)], spec: Spec, feature: &str, tol: f64) -> Result<Body, BlendError> {
    use super::dispatch::{chosen, decline, BlendPath};
    // prototype: a concave vertical edge that ends against a rim fillet, built in place (CK_BLEND_INPLACE=1)
    if super::inplace::enabled() && matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) {
        match super::inplace::try_pick(b, edges, spec.size(), feature) {
            Some(res) => {
                let res = res.and_then(|out| super::validity::check(b, out, edges, spec, tol));
                if res.is_ok() {
                    chosen(BlendPath::Inplace);
                    return res;
                }
                decline(BlendPath::Inplace, "its build was refused or failed the validity gate");
            }
            None => decline(BlendPath::Inplace, "not a single concave edge ending under a rim fillet"),
        }
    }
    // the rim of an extruded smooth closed free-form profile: built in place (spline_rim.rs)
    if let Some(res) = super::spline_rim::try_rim(b, edges, spec, feature, tol) {
        chosen(BlendPath::SplineRim);
        return res;
    }
    // a fillet on a procedural (sweep or blend) face is made on its B-spline, so that the guard judges the result against it too
    if matches!(spec, Spec::Fillet(..)) {
        if let Some(c) = super::freeform::procedural_to_bspline(b, edges) {
            chosen(BlendPath::ProceduralRetry);
            return blend_edges(&c, edges, spec, feature, tol);
        }
        decline(BlendPath::ProceduralRetry, "no pick lies on a procedural (sweep or blend) face");
    }
    // a plane-plane-cylinder corner whose patch does not fit at this radius is refused up front, in every pick order, with its
    // reason: a retry (the free-form strip for the vertical edge) would otherwise build the same selection as a mitre in some orders
    if matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) && EDGE_RADII.with(|c| c.borrow().is_none()) {
        let eids: Vec<EdgeId> = with_ring_siblings(b, edges).iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect();
        for corner in super::corner::find_corner(b, &eids).into_iter().filter(|c| c.curved) {
            if let Err(mut e) = super::corner::cyl_corner_geom(b, &corner, spec.size()) {
                e.params.push(("hint".into(), "use a smaller radius, or round the rim and the wall edges in separate features".into()));
                return Err(e);
            }
        }
    }
    // Every attempt is judged by the validity gate: a result that is not a closed valid solid, or that changed the volume
    // by more than the blends can explain, is an error (and lets the next attempt run).
    let rejected: std::cell::RefCell<Option<BlendError>> = std::cell::RefCell::new(None);
    // the alternative attempts below rebuild the whole selection; once the attempts so far used [`RETRY_MS`] of the host clock
    // they are not started (a rim of a lofted dome whose closed ring tool never fits took 12 s per attempt and 30 s to refuse)
    let started = ck_core::budget::mark();
    let more = || ck_core::budget::since(started) < RETRY_MS;
    // the first attempt (on these same picks) that built a round and refused it as off its radius
    let off_radius: std::cell::RefCell<Option<BlendError>> = std::cell::RefCell::new(None);
    let attempt = || {
        let out = blend_edges_inner(b, edges, spec, feature, tol).inspect_err(|e| {
            if e.code == "blendRadiusMismatch" {
                off_radius.borrow_mut().get_or_insert_with(|| e.clone());
            }
        })?;
        super::validity::check(b, out, edges, spec, tol).inspect_err(|e| {
            rejected.borrow_mut().get_or_insert_with(|| e.clone());
        })
    };
    // A fillet or chamfer along a chain of edges that continue each other tangentially (a line into an arc of a rounded outline) must
    // stop every tool flush at the tangent vertex: a tool that runs on past it (a straight prism into the arc, a revolved
    // tool into the straight run) leaves a planar step between the two blend faces. Tried first; the ordinary ends are the
    // fallback.
    // (the arcs of a split ring that a picked arc brings in count: `blend_edges_inner` rounds them with it, and the seam between
    // them must end flush, or it leaves slivers)
    let mates_in = |e: &[(String, String, Vec3)]| if matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) { has_tangent_mates(b, &with_ring_siblings(b, e)) } else { has_tangent_mates(b, e) };
    if edges.len() > 1 && !TANGENT_FLUSH.with(|c| c.get()) && mates_in(edges) {
        TANGENT_FLUSH.with(|c| c.set(true));
        let flush = attempt();
        TANGENT_FLUSH.with(|c| c.set(false));
        if flush.is_ok() || !more() {
            return match (flush, rejected.into_inner()) {
                (Err(_), Some(gate)) => Err(gate),
                (r, _) => r,
            };
        }
    }
    // free-form picks and lines or circles between analytic faces far apart from them (the round foot of a boss and the
    // rounds of a pocket or another boss's foot elsewhere): the free-form builder would get the whole selection, analytic
    // corners and all, so the groups are built one after the other first (the same rounds, as they do not meet)
    if matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) && EDGE_RADII.with(|c| c.borrow().is_none()) && !GROUPED.with(|c| c.get()) && mixed_builders(b, edges) {
        if let Some(out) = build_groups(b, edges, spec, feature, tol) {
            return Ok(out);
        }
    }
    let first = attempt();
    // The band over the creases of a rib that runs into a boss (`junction.rs`) is a retry: a selection the builders above
    // make keeps their result (their rounds are exact cylinders and tori).
    // (the retry is the band alone: where the band declines, the attempt ends at once and does not build the selection the
    // ordinary way a second time, which would use up the time of the retries below)
    if matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) && first.is_err() && more() && JUNCTION_RETRY.with(|c| c.get()) == 0 {
        JUNCTION_RETRY.with(|c| c.set(1));
        let r = attempt();
        JUNCTION_RETRY.with(|c| c.set(0));
        if r.is_ok() {
            return r;
        }
    }
    // A selection that is a chain of tangent edges (a rounded outline picked edge by edge) fails when a tool runs on past
    // the junction into the arc's band: retry with the ends of tangent-continuing edges stopping flush. Selections that
    // worked keep their result.
    if first.is_err() && more() && edges.len() > 1 && !TANGENT_FLUSH.with(|c| c.get()) {
        TANGENT_FLUSH.with(|c| c.set(true));
        let second = attempt();
        TANGENT_FLUSH.with(|c| c.set(false));
        if second.is_ok() {
            return second;
        }
    }
    // a straight round that runs into a vertex where an edge left sharp is concave (the corner edge of a base meeting the
    // flared faces above it at a kink): its tool runs on past the vertex and cuts the base below the flare (the extent check
    // refuses it). Retry with such ends cut by the waist plane at the vertex ([`kink_waist_plane`]), else flush; selections
    // that worked keep their result
    if first.is_err() && more() && matches!(spec, Spec::Fillet(..)) && !KINK_FLUSH.with(|c| c.get()) && has_kink_ends(b, edges) {
        let waists = kink_waists(b, edges);
        if !waists.is_empty() {
            KINK_FLUSH.with(|c| c.set(true));
            let prev = KINK_WAIST.with(|c| std::mem::replace(&mut *c.borrow_mut(), waists));
            let r = attempt();
            KINK_WAIST.with(|c| *c.borrow_mut() = prev);
            KINK_FLUSH.with(|c| c.set(false));
            if r.is_ok() {
                return r;
            }
        }
    }
    if first.is_err() && more() && matches!(spec, Spec::Fillet(..)) && !KINK_FLUSH.with(|c| c.get()) && has_kink_ends(b, edges) {
        KINK_FLUSH.with(|c| c.set(true));
        let r = attempt();
        KINK_FLUSH.with(|c| c.set(false));
        if r.is_ok() {
            return r;
        }
    }
    // a concave corner of three planes at other than right angles (a pocket's inner corner between drafted walls): its tools
    // end on the planes through the ball's centre square to them, as at an oblique convex corner (run to the vertex or to
    // the spring lines of the rounds before them, they leave slivers along those lines)
    if first.is_err() && more() && matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) && EDGE_RADII.with(|c| c.borrow().is_none()) && has_oblique_concave_corner(b, edges, spec.size()) {
        let prev = OBLIQUE_CONCAVE.with(|c| c.replace(true));
        let r = attempt();
        OBLIQUE_CONCAVE.with(|c| c.set(prev));
        if r.is_ok() {
            return r;
        }
    }
    // chamfers: a vertex where edges of both convexities meet closes in some round orders only; the first valid result
    // of concave-first, then convex-first wins (the selection's own order keeps priority when it works)
    if first.is_err() && more() && edges.len() > 1 && matches!(spec, Spec::Chamfer(..)) {
        for alt in [1u8, 2] {
            CHAMFER_ORDER.with(|c| c.set(alt));
            let r = attempt();
            CHAMFER_ORDER.with(|c| c.set(0));
            if r.is_ok() {
                return r;
            }
        }
    }
    // a selection with wall lines the analytic builder refused: the free-form strips, as before that builder took them
    if first.is_err() && more() && edges.iter().any(|(fa, fb, at)| find_edge(b, fa, fb, *at).is_some_and(|e| super::freeform::needs_freeform(b, e) && super::torus_corner::analytic_wall_edge(b, e))) {
        if let Ok(x) = super::torus_corner::free_walls(attempt) {
            chosen(BlendPath::FreeWalls);
            return Ok(x);
        }
    }
    // when every attempt failed and the gate refused one of them, that refusal says more than a later attempt's failure
    let res = match (first, rejected.into_inner()) {
        (Err(_), Some(gate)) => Err(gate),
        (r, _) => r,
    };
    // the edges of strip faces whose rounds are wider together than the strip: built as crossing rounds (cross.rs),
    // only when the ordinary build refused it as an overflow
    if res.as_ref().is_err_and(|e| e.code == "blendOverflow") && matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) && edges.len() >= 2 {
        let radii = EDGE_RADII.with(|c| c.borrow().clone()).filter(|v| v.len() == edges.len()).unwrap_or_else(|| vec![spec.size(); edges.len()]);
        if edges.len() == 2 {
            if let Some(Ok(out)) = super::cross::try_crossing(b, edges, [radii[0], radii[1]], feature, tol) {
                chosen(BlendPath::CrossPair);
                return Ok(out);
            }
        }
        // several walls at once (cross_multi.rs)
        if let Some(Ok(out)) = super::cross_multi::try_crossing_multi(b, edges, &radii, feature, tol) {
            chosen(BlendPath::CrossMulti);
            return Ok(out);
        }
    }
    // a selection of several groups of edges far apart (the foot of a boss on the floor, rounds in a pocket on a side wall,
    // the feet of bosses on the walls) whose builders could not take it in one pass: each group is built on its own, one
    // after the other. The groups share no vertex and their rounds do not come near each other, so the order does not
    // change the result; a group that fails fails the whole selection with the first refusal, as before.
    if res.is_err() && more() && matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) && EDGE_RADII.with(|c| c.borrow().is_none()) && !GROUPED.with(|c| c.get()) {
        if let Some(out) = build_groups(b, edges, spec, feature, tol) {
            return Ok(out);
        }
    }
    if res.is_err() && matches!(spec, Spec::Fillet(..)) {
        if let Some(e) = curved_corner_refusal(b, edges, spec.size()) {
            return Err(e);
        }
    }
    // a selection that failed as a whole, one of whose groups was refused as an overflow on its own: that refusal (it names the
    // size limit) instead of the whole build's failure
    if res.as_ref().is_err_and(|e| e.code == "blendFailed" || e.code == "blendRadiusMismatch") {
        if let Some(e) = GROUP_OVERFLOW.with(|c| c.borrow_mut().take()) {
            return Err(e);
        }
    }
    // a later attempt built a round that is off its radius and the one reported only came apart: the former is the reason
    let off = off_radius.borrow().clone();
    match res {
        Err(e) if e.is_generic_failure() => Err(off.unwrap_or(e)),
        res => res,
    }
}

/// Some picks of `edges` take the free-form builder and some do not, and they fall in separate groups ([`pick_groups`]).
fn mixed_builders(b: &Body, edges: &[(String, String, Vec3)]) -> bool {
    let ff: Vec<bool> = edges.iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).map(|e| super::freeform::needs_freeform(b, e) && !super::torus_corner::analytic_wall_edge(b, e)).collect();
    ff.len() == edges.len() && ff.iter().any(|x| *x) && ff.iter().any(|x| !*x)
}

thread_local! {
    /// Set while the groups of a selection are built one by one ([`build_groups`]): a group is not split again.
    static GROUPED: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// The overflow refusal of a group of picks built on its own ([`build_groups`]): a size limit of that group (the rounds of a
    /// thin wall's two rims, wider together than the wall), which says more than the whole selection's failure.
    static GROUP_OVERFLOW: std::cell::RefCell<Option<BlendError>> = const { std::cell::RefCell::new(None) };
}

/// Whether the pick `e` ends at a vertex where three or more of the picks `eids` meet.
fn ends_at_corner(b: &Body, eids: &[EdgeId], e: EdgeId) -> bool {
    [b.edge(e).v0, b.edge(e).v1].into_iter().any(|v| eids.iter().filter(|&&x| b.edge(x).v0 == v || b.edge(x).v1 == v).count() >= 3)
}

/// The picks of `edges` in groups: two picks are in one group when their edges share a vertex, or come within a few radii of
/// each other (their boxes grown by `2.5 r`) and take the same builder (both lines and circles between analytic faces: a
/// free-form pick sends its whole selection to the free-form builder, which takes no branching selection, so the round foot of
/// a boss is not grouped with the rounds of a pocket beside it), or both take the free-form builder. A run of analytic picks
/// with a corner of three or more is never grouped with free-form picks it does not touch. `None` when an edge is not found or
/// everything is one group.
fn pick_groups(b: &Body, edges: &[(String, String, Vec3)], r: f64) -> Option<Vec<Vec<usize>>> {
    let eids: Vec<EdgeId> = edges.iter().map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect::<Option<_>>()?;
    let n = eids.len();
    let ff: Vec<bool> = eids.iter().map(|&e| super::freeform::needs_freeform(b, e) && !super::torus_corner::analytic_wall_edge(b, e)).collect();
    let pad = 2.5 * r;
    let boxes: Vec<(Vec3, Vec3)> = eids
        .iter()
        .map(|&e| {
            let ed = b.edge(e);
            let (mut lo, mut hi) = (Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY), Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY));
            for k in 0..=16 {
                let p = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / 16.0);
                lo = lo.min(p);
                hi = hi.max(p);
            }
            (lo - Vec3::new(pad, pad, pad), hi + Vec3::new(pad, pad, pad))
        })
        .collect();
    let mut root: Vec<usize> = (0..n).collect();
    fn find(root: &mut Vec<usize>, i: usize) -> usize {
        let mut i = i;
        while root[i] != i {
            root[i] = root[root[i]];
            i = root[i];
        }
        i
    }
    let mut near = vec![];
    for i in 0..n {
        for j in i + 1..n {
            let (ei, ej) = (b.edge(eids[i]), b.edge(eids[j]));
            let touch = [ei.v0, ei.v1].iter().any(|v| *v == ej.v0 || *v == ej.v1);
            let (a, c) = (boxes[i], boxes[j]);
            if a.0.x <= c.1.x && c.0.x <= a.1.x && a.0.y <= c.1.y && c.0.y <= a.1.y && a.0.z <= c.1.z && c.0.z <= a.1.z {
                near.push((i, j));
            }
            // (the free-form picks stay together: that builder takes the ring of a boss's foot split in two edges as one
            // closed chain, and two such rings in one call built where either alone gave a ring tool turned inside out)
            if touch || (ff[i] && ff[j]) {
                let (ri, rj) = (find(&mut root, i), find(&mut root, j));
                root[ri] = rj;
            }
        }
    }
    // (an analytic run with a corner of three or more picks keeps out of a run with free-form picks near it: the free-form
    // builder has no patch for that corner, so the rim of a wedge's sloping face, its lines near the lines of the next rim, sent
    // the box corners of that rim to be mitred into creases. The analytic runs are joined first, then those without a corner
    // join the free-form one, so the order of the picks does not matter)
    let (mut free, mut corner) = (vec![false; n], vec![false; n]);
    for i in 0..n {
        let r0 = find(&mut root, i);
        free[r0] |= ff[i];
        corner[r0] |= ends_at_corner(b, &eids, eids[i]);
    }
    for with_free in [false, true] {
        for &(i, j) in &near {
            let (ri, rj) = (find(&mut root, i), find(&mut root, j));
            let apart = (free[ri] && !free[rj] && corner[rj]) || (free[rj] && !free[ri] && corner[ri]);
            if ri != rj && ff[i] == ff[j] && (free[ri] || free[rj]) == with_free && !apart {
                root[ri] = rj;
                free[rj] |= free[ri];
                corner[rj] |= corner[ri];
            }
        }
    }
    // the groups with such a corner whose rounds come near a free-form group's
    let mut before = vec![false; n];
    for &(i, j) in &near {
        let (ri, rj) = (find(&mut root, i), find(&mut root, j));
        before[ri] |= free[rj] && !free[ri] && corner[ri];
        before[rj] |= free[ri] && !free[rj] && corner[rj];
    }
    let mut groups: Vec<Vec<usize>> = vec![];
    let mut of_root: Vec<Option<usize>> = vec![None; n];
    for i in 0..n {
        let r0 = find(&mut root, i);
        match of_root[r0] {
            Some(g) => groups[g].push(i),
            None => {
                of_root[r0] = Some(groups.len());
                groups.push(vec![i]);
            }
        }
    }
    // (the free-form groups first: their builder judges its supports by the faces as they are, and an analytic group built
    // before it on the same wall leaves that wall cut into pieces; the analytic builder takes the walls as it finds them. But
    // the groups with a corner near the free-form one before it: both run over the same corner rounds, and from half the radius
    // of such a round on, the analytic rounds do not close on one that the free-form round has cut, or only with a hole)
    groups.sort_by_key(|g| if before[find(&mut root, g[0])] { 0 } else { 1 + !g.iter().any(|&i| ff[i]) as usize });
    (groups.len() >= 2).then_some(groups)
}

/// The selection built group by group ([`pick_groups`]); the blend faces keep the selection's numbering (`B<k>` is pick `k`),
/// other faces a group made are named `G<group><role>`. `None` when there is one group or a group does not build.
fn build_groups(b: &Body, edges: &[(String, String, Vec3)], spec: Spec, feature: &str, tol: f64) -> Option<Body> {
    let groups = pick_groups(b, edges, spec.size())?;
    if super::diag::on() {
        for (gi, g) in groups.iter().enumerate() {
            eprintln!("{feature}: group {gi}: {:?}", g.iter().map(|&i| format!("{}|{}", edges[i].0, edges[i].1)).collect::<Vec<_>>());
        }
    }
    let prev = GROUPED.with(|c| c.replace(true));
    let mut out = b.clone();
    let mut ok = true;
    for (gi, g) in groups.iter().enumerate() {
        let sub = format!("{feature}_g{gi}");
        let sel: Vec<(String, String, Vec3)> = g.iter().map(|&i| edges[i].clone()).collect();
        match blend_edges(&out, &sel, spec, &sub, tol) {
            Ok(next) => out = next,
            Err(e) => {
                dbg_fail(&format!("group {gi} of {} ({} picks): {} {:?}", groups.len(), g.len(), e.code, e.detail));
                if e.code == "blendOverflow" {
                    let mut e = e;
                    // (the group's own feature name is not the user's)
                    e.detail = e.detail.map(|d| d.replace(&format!("{sub}."), &format!("{feature}.")));
                    GROUP_OVERFLOW.with(|c| *c.borrow_mut() = Some(e));
                }
                ok = false;
                break;
            }
        }
        for fi in 0..out.faces.len() {
            let nm = &mut out.faces[fi].name;
            if nm.feature != sub {
                continue;
            }
            nm.feature = feature.to_string();
            nm.role = match std::mem::replace(&mut nm.role, Role::Blend(0)) {
                Role::Blend(k) => Role::Blend(g.get(k as usize).map_or(k + edges.len() as u32, |&i| i as u32)),
                Role::Other(x) => Role::Other(format!("G{gi}{x}")),
                Role::Cap(k) => Role::Other(format!("G{gi}C{k}")),
                Role::Side(x) => Role::Other(format!("G{gi}S.{x}")),
            };
        }
    }
    GROUPED.with(|c| c.set(prev));
    if ok && super::diag::on() {
        eprintln!("{feature}: built in {} groups of picks, one after the other", groups.len());
    }
    ok.then_some(out)
}

/// The end vertices of picked straight convex edges where an edge that is not picked is concave (see [`KINK_FLUSH`]).
pub(super) fn kink_ends(b: &Body, sel: &[EdgeId]) -> Vec<Vec3> {
    use super::torus_corner::edge_concave;
    let mut out = vec![];
    for &e in sel {
        let ed = b.edge(e);
        if !matches!(ed.curve, ck_geom::curve::Curve::Line { .. }) || edge_concave(b, e) != Some(false) {
            continue;
        }
        for v in [ed.v0, ed.v1] {
            let kink = b.edge_ids().filter(|&x| !sel.contains(&x) && (b.edge(x).v0 == v || b.edge(x).v1 == v)).any(|x| edge_concave(b, x) == Some(true));
            if kink && !out.iter().any(|q: &Vec3| q.dist(b.vertex(v).p) < 1e-9) {
                out.push(b.vertex(v).p);
            }
        }
    }
    out
}

/// The waist plane at a kink end `v` of the straight edge `e` (see [`KINK_WAIST`]): `v` has four edges, `e`, one more convex
/// edge and two straight concave ones; the plane through `v` spanned by the two concave edges, its normal pointing along
/// `e` away from `v`. Near `v` the body is the union of two wedges, `W` (the faces of `e`) and `U` (the faces of the other
/// convex edge), each holding the other on its side of this plane. Rounding both convex edges by the rolling ball (its
/// surface the union of `W` and `U` each rounded along its whole edge line) removes `e`'s sliver on `e`'s side of the plane
/// only, short of a thin piece next to the waist edges that the other round keeps (a 1e-2 mm3 per corner on a round of
/// radius 3 at a 14 degree kink).
pub(super) fn kink_waist_plane(b: &Body, v: ck_topo::body::VertexId, e: EdgeId) -> Option<Vec3> {
    use super::torus_corner::edge_concave;
    let inc: Vec<EdgeId> = b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v).collect();
    if inc.len() != 4 || !inc.contains(&e) {
        return None;
    }
    let pv = b.vertex(v).p;
    let away = |x: EdgeId| {
        let ed = b.edge(x);
        (b.vertex(if ed.v0 == v { ed.v1 } else { ed.v0 }).p - pv).normalize()
    };
    let straight = |x: EdgeId| matches!(b.edge(x).curve, ck_geom::curve::Curve::Line { .. });
    let (concave, convex): (Vec<EdgeId>, Vec<EdgeId>) = inc.iter().filter(|&&x| x != e).partition(|&&x| edge_concave(b, x) == Some(true));
    if concave.len() != 2 || convex.len() != 1 || !concave.iter().all(|&x| straight(x)) || edge_concave(b, convex[0]) != Some(false) {
        return None;
    }
    let n = away(concave[0]).cross(away(concave[1]));
    if n.len() < 1e-6 {
        return None;
    }
    let n = n.normalize();
    let d = away(e);
    // the edge and its partner lie on either side of the plane
    // (and the edge not nearly in the plane: its run-on past the vertex grows as the tangent of its tilt)
    if (n.dot(d) * n.dot(away(convex[0]))) >= 0.0 || n.dot(d).abs() < 0.3 {
        return None;
    }
    Some(if n.dot(d) > 0.0 { n } else { -n })
}

/// A kink end of the selection with a waist plane ([`KINK_WAIST`]), found on the body before the feature: the vertex, the
/// direction away from it along the picked edge and the plane's normal (pointing along that direction).
#[derive(Clone, Copy, Debug)]
pub(super) struct KinkWaist {
    pub(super) p: Vec3,
    pub(super) away: Vec3,
    pub(super) n: Vec3,
}

fn kink_waists(b: &Body, edges: &[(String, String, Vec3)]) -> Vec<KinkWaist> {
    let eids: Vec<EdgeId> = edges.iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect();
    let ends = kink_ends(b, &eids);
    let mut out = vec![];
    for &e in &eids {
        let ed = b.edge(e);
        for (v, o) in [(ed.v0, ed.v1), (ed.v1, ed.v0)] {
            let p = b.vertex(v).p;
            if !ends.iter().any(|q| q.dist(p) < 1e-9 * (1.0 + p.len())) {
                continue;
            }
            // (only where both convex edges of the kink are rounded: one alone keeps the flush end of the older retry)
            let partner_picked = eids.iter().any(|&x| x != e && (b.edge(x).v0 == v || b.edge(x).v1 == v) && super::torus_corner::edge_concave(b, x) == Some(false));
            if let Some(n) = kink_waist_plane(b, v, e).filter(|_| partner_picked) {
                out.push(KinkWaist { p, away: (b.vertex(o).p - p).normalize(), n });
            }
        }
    }
    out
}

fn has_oblique_concave_corner(b: &Body, edges: &[(String, String, Vec3)], r: f64) -> bool {
    let eids: Vec<EdgeId> = edges.iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect();
    let prev = OBLIQUE_CONCAVE.with(|c| c.replace(true));
    let any = super::corner::find_corner(b, &eids).iter().any(|c| c.concave && super::corner::oblique_corner_centre(b, c, r).is_some());
    OBLIQUE_CONCAVE.with(|c| c.set(prev));
    any
}

fn has_kink_ends(b: &Body, edges: &[(String, String, Vec3)]) -> bool {
    let eids: Vec<EdgeId> = edges.iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect();
    !kink_ends(b, &eids).is_empty()
}

/// A refused fillet whose selection has all three edges of a vertex, where a face or an edge there is curved (the rim arc,
/// the wall-top edge and a vertical wall edge of a stepped disc). Two planes and a cylinder have a vertex patch
/// (`corner::cyl_corner_tool`); the reason it cannot be built at this radius is the refusal's detail. Any other curved corner
/// has no patch (`corner.rs` takes planar faces only), and the tools of its three edges leave it open: say so, instead of the
/// open-edge check or a size hint that does not hold (such a corner builds at some sizes and not at others).
fn curved_corner_refusal(b: &Body, edges: &[(String, String, Vec3)], r: f64) -> Option<BlendError> {
    let eids: Vec<EdgeId> = edges.iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect();
    for v in b.vertex_ids() {
        let inc: Vec<EdgeId> = b.edge_ids().filter(|&e| b.edge(e).v0 == v || b.edge(e).v1 == v).collect();
        if inc.len() != 3 || !inc.iter().all(|e| eids.contains(e)) {
            continue;
        }
        let straight = inc.iter().all(|&e| matches!(b.edge(e).curve, ck_geom::curve::Curve::Line { .. }));
        let planar = inc.iter().flat_map(|&e| b.edge_faces(e)).all(|f| matches!(b.face(f).surface, ck_geom::surface::Surface::Plane { .. }));
        if straight && planar {
            continue;
        }
        let p = b.vertex(v).p;
        if let Some(c) = super::corner::find_corner(b, &eids).into_iter().find(|c| c.curved && c.vertex == v) {
            let mut e = match super::corner::cyl_corner_geom(b, &c, r) {
                Err(e) => e,
                Ok(_) => BlendError::detail(
                    "blendUnsupported",
                    &format!("the corner of two planes and a cylinder at ({:.3}, {:.3}, {:.3}) could not be built at radius {r}: its three rounds do not join the corner patch cleanly", p.x, p.y, p.z),
                ),
            };
            e.params.push(("hint".into(), "use a smaller radius, or round the rim and the wall edges in separate features".into()));
            return Some(e);
        }
        let mut e = BlendError::detail(
            "blendUnsupported",
            &format!("three rounded edges meet at a corner with a curved face or edge ({:.3}, {:.3}, {:.3}); the corner patch is only built where all three faces are planar, or two planes and a cylinder", p.x, p.y, p.z),
        );
        e.params.push(("hint".into(), "round the rim and the wall edges in separate features, or leave one of the three edges at that corner out of the selection".into()));
        return Some(e);
    }
    None
}

/// Two of the selected edges continue each other tangentially at a shared vertex.
pub(super) fn has_tangent_mates(b: &Body, edges: &[(String, String, Vec3)]) -> bool {
    let eids: Vec<EdgeId> = edges.iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect();
    eids.len() > 1 && !tangent_flush_vertices(b, &eids).is_empty()
}

/// Chamfer of a selection that holds overhang corners: stage one the picks at the corners (`at_corner`), stage two
/// the others on the result, blend names following the selection. `None` when either stage fails (the caller
/// builds the selection in one pass, the corners then ending in planar steps).
fn chamfer_corners_first(b: &Body, edges: &[(String, String, Vec3)], at_corner: &[bool], spec: Spec, feature: &str, tol: f64) -> Option<Body> {
    let idx1: Vec<usize> = (0..edges.len()).filter(|&i| at_corner[i]).collect();
    let idx2: Vec<usize> = (0..edges.len()).filter(|&i| !at_corner[i]).collect();
    let sel1: Vec<_> = idx1.iter().map(|&i| edges[i].clone()).collect();
    let sel2: Vec<_> = idx2.iter().map(|&i| edges[i].clone()).collect();
    let mut body1 = blend_edges_inner(b, &sel1, spec, feature, tol).ok()?;
    let renum = |body: &mut Body, from: &str, map: &[usize], spare: &mut u32| {
        for f in body.face_ids().collect::<Vec<_>>() {
            let nm = body.face(f).name.clone();
            if nm.feature != from {
                continue;
            }
            body.faces[f.idx()].name.feature = feature.to_string();
            if let Role::Blend(k) = nm.role {
                let new = map.get(k as usize).map_or_else(|| { *spare += 1; *spare - 1 }, |&i| i as u32);
                body.faces[f.idx()].name.role = Role::Blend(new);
            }
        }
    };
    // stage one already carries the feature's name: renumber its blend faces to the selection's numbers first
    let mut spare = edges.len() as u32;
    for f in body1.face_ids().collect::<Vec<_>>() {
        let nm = body1.face(f).name.clone();
        if nm.feature == feature {
            if let Role::Blend(k) = nm.role {
                if let Some(&i) = idx1.get(k as usize) {
                    body1.faces[f.idx()].name.role = Role::Blend(i as u32);
                }
            }
        }
    }
    let tmp = format!("{feature}_b");
    let mut body2 = blend_edges_inner(&body1, &sel2, spec, &tmp, tol).ok()?;
    renum(&mut body2, &tmp, &idx2, &mut spare);
    Some(body2)
}

pub(super) fn blend_edges_inner(b: &Body, edges: &[(String, String, Vec3)], spec: Spec, feature: &str, tol: f64) -> Result<Body, BlendError> {
    SWEPT.with(|w| w.borrow_mut().clear());
    COLLINEAR_FOLLOWERS.with(|c| c.borrow_mut().clear());
    CYL_CORNER.with(|c| c.set(false));
    ORIGINAL.with(|o| *o.borrow_mut() = Some(b.clone()));
    let r = spec.size();
    if !(r > 0.0) || !r.is_finite() {
        return Err(BlendError::code("invalidValue"));
    }
    let opts = blend_opts();
    for (field, v) in [("startOffset", opts.start_offset), ("endOffset", opts.end_offset), ("setback", opts.setback)] {
        if let Some(x) = v.filter(|x| !x.is_finite() || *x < 0.0) {
            return Err(offset_error(field, format!("{field} is {x}: it must be a distance of 0 or more"), "give 0 (or leave it out) or a positive distance in mm", None));
        }
    }
    if edges.is_empty() {
        return Err(BlendError::code("missingEdge"));
    }
    if matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) && !has_partial_offsets() {
        // a concave round along one face across the faces of a rib that runs into it (convex creases between them): one tool
        // along the ball's centre curve, pivoting on the creases
        // (only as the retry of a selection the ordinary build could not make, see `blend_edges_paths`)
        let retry = JUNCTION_RETRY.with(|c| c.get());
        if retry != 0 {
            // (1: the selection of the retry itself; 2: the builds the band makes for its stages, which go on to the
            // ordinary builders)
            JUNCTION_RETRY.with(|c| c.set(2));
            let done = super::junction::try_fillet(b, edges, r, feature, tol);
            JUNCTION_RETRY.with(|c| c.set(retry));
            if let Some(Ok(done)) = done {
                super::dispatch::chosen(super::dispatch::BlendPath::Junction);
                return Ok(done);
            }
            if retry == 1 {
                return Err(BlendError::code("blendUnsupported"));
            }
        }
        // a concave vertex of three equal fillets with a free-form edge: staged build with a sphere patch
        if let Some(Ok(done)) = super::concave_vertex::try_fillet(b, edges, r, feature, tol) {
            super::dispatch::chosen(super::dispatch::BlendPath::ConcaveVertex);
            return Ok(done);
        }
    }
    if matches!(spec, Spec::Fillet(..)) {
        let free = edges.iter().any(|(fa, fb, at)| find_edge(b, fa, fb, *at).is_some_and(|e| super::freeform::needs_freeform(b, e) && !super::torus_corner::analytic_wall_edge(b, e)));
        if free && has_partial_offsets() {
            return Err(super::diag::unsupported_hint(
                "startOffset / endOffset on a free-form edge",
                "a partial-edge blend is built on straight and circular edges between planes, cylinders and cones: drop the offsets or pick another edge",
            ));
        }
        if free {
            super::dispatch::chosen(super::dispatch::BlendPath::Freeform);
            // (the free-form builder rolls a circular ball of radius `r`: a conic, chordal or curvature section would silently
            // become a circular round of the size given, a chord width taken for a radius)
            if !matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) {
                return Err(super::diag::unsupported_hint(
                    "a conic, chordal or curvature-continuous round on an edge between free-form faces: the free-form builder rounds with a circular section only",
                    "use the circular profile on this edge",
                ));
            }
            return super::freeform::fillet_freeform(b, edges, r, feature, tol);
        }
        super::dispatch::decline(super::dispatch::BlendPath::Freeform, "every pick is a line or circle between analytic faces");
    }
    // an equal-distance chamfer of free-form edges whose faces keep one angle along them (a cap edge of an extruded spline
    // outline that the spline rim builder does not take: a part of a rim, or a rim later features cut into): the rolling-ball
    // build with a flat section
    if let Spec::Chamfer(d, ChamferLeg::Dist(d2)) = spec {
        let free = |e: EdgeId| matches!(b.edge(e).curve, ck_geom::curve::Curve::BSpline(_)) && super::freeform::needs_freeform(b, e);
        if (d - d2).abs() <= 1e-12 * d.abs().max(1.0) && !has_partial_offsets() && edges.iter().all(|(fa, fb, at)| find_edge(b, fa, fb, *at).is_some_and(free)) {
            // (a build that fails here, such as an end against a third face that the tool's boolean does not close on, leaves
            // the refusal of the spline rim builder below: it names what does build, where this failure would only list
            // the check's codes and start a size search a smaller distance does not help)
            match super::freeform::chamfer_freeform(b, edges, d, feature, tol) {
                Some(Ok(done)) => {
                    super::dispatch::chosen(super::dispatch::BlendPath::Freeform);
                    return Ok(done);
                }
                // (an end that runs into a curved face of joined material names that face: the rim builder's refusal
                // below would only say the pick is not a whole rim)
                Some(Err(e)) if e.detail.as_deref().is_some_and(|d| d.contains(super::freeform::END_INTO_CURVED)) => return Err(e),
                Some(Err(e)) => {
                    dbg(&format!("free-form chamfer failed: {} {}", e.code, e.detail.as_deref().unwrap_or("")));
                    super::dispatch::decline(super::dispatch::BlendPath::Freeform, "the free-form chamfer did not build");
                }
                None => super::dispatch::decline(super::dispatch::BlendPath::Freeform, "the faces of a free-form chamfer edge do not keep one angle"),
            }
        }
    }
    super::dispatch::chosen(super::dispatch::BlendPath::Analytic);
    // a circle split in arcs by a seam (a lofted cone's rim is two arcs on one surface) is one smooth edge: selecting
    // one arc selects the whole ring, so the blend runs all the way round instead of stopping at the seam vertex
    let expanded;
    // (a chamfer of a circular rim against a ball too: a sphere's own seam splits its rim circle the same way; a curve on a
    // ball that is not a circle, such as an off-axis cut, does not turn the expansion on for the rest of the selection)
    let ball_chamfer = chamfer_only(spec)
        && edges.iter().any(|(fa, fb, at)| find_edge(b, fa, fb, *at).is_some_and(|e| b.edge(e).curve.circle_info().is_some() && b.edge_faces(e).iter().any(|&f| matches!(b.face(f).surface, Surface::Sphere { .. }))));
    let edges = if !has_partial_offsets() && (matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) || ball_chamfer) && EDGE_RADII.with(|c| c.borrow().is_none()) {
        expanded = with_ring_siblings(b, edges);
        &expanded[..]
    } else {
        edges
    };
    if edges.len() > 1 {
        // Oracle (box probes): the selection runs in ROUNDS, each round one
        // blend op (untouched faces, touched in first-touch order, new
        // faces) numbering its edges in place; blend names stay
        // selection-indexed. An edge joins the round unless it conflicts
        // with an edge already in it or with an earlier-selected edge that
        // was deferred. Chamfers conflict with any edge sharing an end
        // vertex; fillets only with one they PRECEDE in the chain
        // (v1 -> v0 links; positions relative to the chain's first
        // selected edge, so a closed ring is a single op).
        let fwd: Vec<(String, String, Vec3)> = edges.iter().map(|(fa, fb, at)| forward_first(b, fa, fb, *at)).collect();
        let eids: Vec<EdgeId> = fwd
            .iter()
            .map(|(fa, fb, at)| find_edge(b, fa, fb, *at).ok_or_else(|| BlendError::code("missingEdge")))
            .collect::<Result<_, BlendError>>()?;
        let ends: Vec<[usize; 2]> = eids.iter().map(|&e| [b.edge(e).v0.idx(), b.edge(e).v1.idx()]).collect();
        let n = edges.len();
        // two spline sections (conic / curvature) meeting at a vertex need a corner patch: the
        // spline x spline intersection is not closed by the marcher (documented gap)
        if matches!(spec, Spec::Fillet(_, FilletProfile::Conic(_) | FilletProfile::Curvature(_)))
            && (0..n).any(|i| (i + 1..n).any(|j| ends[i].iter().any(|v| ends[j].contains(v))))
        {
            return Err(BlendError::detail("blendUnsupported", "adjacent edges with a conic or curvature profile"));
        }
        // overhang corners: four selected edges as two collinear pairs that flip convex/concave;
        // their stripes are trimmed by the zone swap after the rounds (see super::overhang).
        // A structural corner with skewed pair directions cannot take the patch (the zone box and
        // the boundary chains are built for perpendicular pairs): refuse it with a hint instead of
        // silently leaving the stepped stripes, and keep the ordinary path for every other shape.
        // per-pair radii come from the selection (`EDGE_RADII`, set by fillet_unequal);
        // a constant selection is one radius for every edge
        let eir: Vec<f64> = EDGE_RADII
            .with(|c| c.borrow().clone())
            .filter(|v| v.len() == eids.len())
            .unwrap_or_else(|| vec![r; eids.len()]);
        // chamfers of equal distance take the same corner (its zone and hexagon are those of a fillet of radius d);
        // any other chamfer at such a corner is refused below
        let overhangs_all: Vec<super::overhang::Corner> = match spec {
            Spec::Fillet(..) => super::overhang::detect(b, &eids, &eir),
            Spec::Chamfer(d, ChamferLeg::Dist(d2)) if (d - d2).abs() < 1e-12 => super::overhang::detect(b, &eids, &vec![d; n])
                .into_iter()
                .map(|mut c| {
                    c.chamfer = true;
                    c
                })
                .collect(),
            Spec::Chamfer(..) => {
                // structural test only (the radius does not matter for it)
                if let Some(c) = super::overhang::detect(b, &eids, &vec![1.0; n]).first() {
                    return Err(BlendError {
                        detail: Some(format!(
                            "a chamfer with two different distances or an angle cannot meet the corner at ({:.3}, {:.3}, {:.3}) where a convex and a concave edge pair all four selected: the corner patch is a mitre through the ends of the four strips, and with unequal legs the strips of the concave pair and of the convex pair stop at different distances on the shared faces, so their ends do not meet and the strips would stop in planar steps",
                            c.v.x, c.v.y, c.v.z
                        )),
                        params: vec![(
                            "hint".into(),
                            "use an equal-distance chamfer for these four edges, chamfer the concave pair and the convex pair in separate features, or leave the four edges at this vertex out of the selection".into(),
                        )],
                        ..BlendError::code("blendCorner")
                    });
                }
                vec![]
            }
        };
        if let Some(c) = overhangs_all.iter().find(|c| !c.patch_ok) {
            return Err(c.refusal(None));
        }
        let overhangs: Vec<super::overhang::Corner> = overhangs_all;
        // chamfers: the edges of the overhang corners are built first, on their own (each corner's zone is rebuilt from
        // its four strips), and the rest of the selection is chamfered on that body. Built in one pass the other chamfers
        // (a vertex of mixed convexity's, say) reshape the body about a corner and its patch cannot be joined.
        if chamfer_only(spec) && !overhangs.is_empty() {
            let at_corner: Vec<bool> = eids.iter().map(|e| overhangs.iter().any(|c| c.edges.contains(e))).collect();
            if at_corner.iter().any(|&c| !c) {
                if let Some(done) = chamfer_corners_first(b, edges, &at_corner, spec, feature, tol) {
                    return Ok(done);
                }
            }
        }
        let rounds: Vec<Vec<usize>> = match spec {
            Spec::Chamfer(..) => {
                let mut done = vec![false; n];
                let mut rounds = vec![];
                // G1 (tangent) edges go first: their sliver cut is only
                // stable on a body no other chamfer has touched yet. Blend
                // names stay selection-indexed.
                let tang: Vec<bool> = eids.iter().map(|&e| is_tangent_edge(b, e)).collect();
                let mut order: Vec<usize> = (0..n).collect();
                let mut alt = CHAMFER_ORDER.with(|c| c.get());
                let concave: Vec<bool> = eids.iter().map(|&e| super::mixed::line_edge_concave(b, e).unwrap_or(false)).collect();
                // a convex and a concave pick that share a vertex whose other edge is not picked: chamfered in the order of the
                // selection the first strip's end is cut by the second tool in one order (a tool face or a planar step is left
                // in the part) and ends in a clean cap in the other, so the result depended on the pick order. The convex pick
                // goes first, whatever the selection's order (a stable sort: the other picks keep theirs)
                if alt == 0 && has_mixed_pair(b, &eids, &concave) {
                    alt = 2;
                }
                order.sort_by_key(|&i| (!tang[i], match alt { 1 => !concave[i], 2 => concave[i], _ => false }));
                while done.iter().any(|d| !d) {
                    // an edge joins the round unless it shares a vertex with an
                    // edge in it or with an earlier-selected deferred edge
                    let mut round: Vec<usize> = vec![];
                    let mut blocked: Vec<usize> = vec![];
                    for &i in &order {
                        if done[i] {
                            continue;
                        }
                        if blocked.iter().any(|&j| ends[i].iter().any(|v| ends[j].contains(v))) {
                            blocked.push(i);
                        } else {
                            round.push(i);
                            blocked.push(i);
                        }
                    }
                    for &i in &round {
                        done[i] = true;
                    }
                    rounds.push(round);
                }
                rounds
            }
            Spec::Fillet(..) => {
                // consecutive groups of the selection: an edge joins the
                // current group when it is not in the group's chain, or lies
                // after (v1 -> v0 links; positions relative to the chain's
                // first selected edge) at least one member of it
                let pos = chain_positions(&ends);
                // the three edges of a vertex blend are one op
                let mates = |i: usize| -> Vec<usize> {
                    let mut out = vec![];
                    for v in ends[i] {
                        let at: Vec<usize> = (0..n).filter(|&j| ends[j].contains(&v)).collect();
                        if at.len() == 3 {
                            out.extend(at.into_iter().filter(|&j| j != i));
                        }
                    }
                    out
                };
                let mut rounds: Vec<Vec<usize>> = vec![];
                let mut cur: Vec<usize> = vec![];
                for i in 0..n {
                    let same: Vec<i64> = cur.iter().filter(|&&j| pos[j].0 == pos[i].0).map(|&j| pos[j].1).collect();
                    if cur.is_empty() || same.is_empty() || pos[i].1 > *same.iter().min().unwrap() || mates(i).iter().any(|j| cur.contains(j)) {
                        cur.push(i);
                    } else {
                        rounds.push(std::mem::take(&mut cur));
                        cur.push(i);
                    }
                }
                rounds.push(cur);
                rounds
            }
        };
        let mut rounds = rounds;
        // (a plane-plane-cylinder corner is built from one round, whatever order the edges were picked in: see `seq` in
        // `blend_edges_at`; the trims are set just below)
        let curved_corner = matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) && EDGE_RADII.with(|c| c.borrow().is_none()) && super::corner::find_corner(b, &eids).iter().any(|c| c.curved);
        if curved_corner {
            rounds = vec![(0..n).collect()];
        }
        if !overhangs.is_empty() && !chamfer_only(spec) {
            // the four edges of a corner are one round whatever their chain links say
            let oh: Vec<usize> = overhangs.iter().flat_map(|c| c.edges.iter().filter_map(|&e| eids.iter().position(|&x| x == e))).collect();
            if let Some(first) = rounds.iter().position(|rd| rd.iter().any(|i| oh.contains(i))) {
                let mut moved: Vec<usize> = vec![];
                for (ri, rd) in rounds.iter_mut().enumerate() {
                    if ri == first {
                        continue;
                    }
                    rd.retain(|i| {
                        if oh.contains(i) {
                            moved.push(*i);
                            false
                        } else {
                            true
                        }
                    });
                }
                moved.sort_unstable();
                for i in moved {
                    if !rounds[first].contains(&i) {
                        rounds[first].push(i);
                    }
                }
                rounds[first].sort_unstable();
            }
        }
        // a convex corner of two planes and a cylinder with all three edges selected: the tools end on the planes through the
        // ball's centre (they would otherwise cross each other in a curve the booleans cannot follow) and the vertex blend
        // (`corner::cyl_corner_tool`) joins them after the rounds
        let _trims = TrimGuard;
        if matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) && EDGE_RADII.with(|c| c.borrow().is_none()) {
            for corner in super::corner::find_corner(b, &eids).into_iter().filter(|c| c.curved) {
                // (a corner the patch cannot be built at is refused with its own reason, see `curved_corner_refusal`)
                let g = super::corner::cyl_corner_geom(b, &corner, r)?;
                CYL_CORNER.with(|c| c.set(true));
                let vp = b.vertex(corner.vertex).p;
                CORNER_TRIMS.with(|t| {
                    for i in 0..3 {
                        t.borrow_mut().push(CornerTrim { p: vp, arc: i == 0, dir: g.u[i], amount: g.along[i], centre: None });
                    }
                });
            }
        }
        // a convex corner of three planes at other than right angles (the vertical edge of a trapezoid prism between two
        // slanted walls and its two top edges): the same trims, see `corner::oblique_corner_centre`
        if matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) && EDGE_RADII.with(|c| c.borrow().is_none()) {
            for corner in super::corner::find_corner(b, &eids) {
                if let Some((c, u)) = super::corner::oblique_corner_centre(b, &corner, r) {
                    let vp = b.vertex(corner.vertex).p;
                    CORNER_TRIMS.with(|t| {
                        for i in 0..3 {
                            t.borrow_mut().push(CornerTrim { p: vp, arc: false, dir: u[i], amount: 0.0, centre: Some(c) });
                        }
                    });
                }
            }
        }
        // a convex or concave corner of three planes whose rounds have different radii: the tools end on the planes square to
        // their edges at the automatic setback, and the G1 setback patch (`corner::setback_corner_tool`) joins them after
        // the rounds (a tool run on to the vertex would take material the patch keeps)
        // (the same for a `setback` asked for, at any radii, when the G1 patch takes it)
        if let (Spec::Fillet(r_all, FilletProfile::Circular), false) = (spec, NO_AUTO_CORNER.with(|c| c.get())) {
            let radii = EDGE_RADII.with(|c| c.borrow().clone()).unwrap_or_else(|| vec![r_all; eids.len()]);
            let explicit = corner_setback();
            {
                for corner in super::corner::find_corner(b, &eids).into_iter().filter(|c| !c.curved) {
                    let rs: Vec<f64> = corner.edges.iter().filter_map(|e| eids.iter().position(|x| x == e)).map(|i| radii[i]).collect();
                    if rs.len() != 3 || (explicit.is_none() && rs.iter().all(|x| (x - rs[0]).abs() <= 1e-12 * (1.0 + rs[0]))) {
                        continue;
                    }
                    if let Some((u, ends)) = super::corner::setback_ends(b, &corner, [rs[0], rs[1], rs[2]], explicit, tol) {
                        let vp = b.vertex(corner.vertex).p;
                        CORNER_TRIMS.with(|t| {
                            for i in 0..3 {
                                t.borrow_mut().push(CornerTrim { p: vp, arc: false, dir: u[i], amount: 0.0, centre: Some(ends[i]) });
                            }
                        });
                    }
                }
            }
        }
        // junction vertices of the whole selection (an earlier round shortens the edges that follow)
        let mut junc = if matches!(spec, Spec::Fillet(..)) {
            let mut j = junction_vertices(b, &eids, tol);
            j.flush.extend(open_tangent_ends(b, &eids));
            j
        } else {
            // chamfer: the ends of a tangent chain stop flush, and so do the ends that run on tangentially into an edge
            // that is not selected (a tool that runs on there cuts into the continuing edge's material)
            let mut flush = if TANGENT_FLUSH.with(|c| c.get()) { tangent_flush_vertices(b, &eids) } else { vec![] };
            for p in open_tangent_ends(b, &eids) {
                if !flush.iter().any(|q| q.dist(p) < 1e-9) {
                    flush.push(p);
                }
            }
            EndConditions { ext: vec![], flush, mitre: vec![], patch: vec![], shared: super::ends::shared_ends(b, &eids), sel_pts: super::ends::selection_points(b, &eids) }
        };
        // (the radius of each edge of the selection; per-edge radii that cannot be matched to the edges give none)
        let sel_radii: Option<Vec<f64>> = match EDGE_RADII.with(|c| c.borrow().clone()) {
            None => Some(vec![r; eids.len()]),
            Some(v) => (v.len() == eids.len()).then_some(v),
        };
        let fillet_radii = if matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) { sel_radii.as_deref() } else { None };
        junc.mitre = mitre_pairs(b, &eids, matches!(spec, Spec::Chamfer(d, ChamferLeg::Dist(d2)) if (d - d2).abs() < 1e-12), fillet_radii);
        junc.patch.extend(overhangs.iter().map(|c| c.v));
        // reflex rim corners of a curved outline: both rim tools stop flush there, a wedge cut joins them afterwards
        let reflex = if matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) && EDGE_RADII.with(|c| c.borrow().is_none()) { super::rim_reflex::corners(b, &eids) } else { vec![] };
        junc.flush.extend(reflex.iter().map(|c| c.v));
        let mut out = b.clone();
        let mut earlier: Vec<String> = vec![];
        // chamfer: arcs of one split ring (a lofted cap rim cut in two at the
        // seam) are ONE revolved cut, named for the first arc
        // later pieces of a straight run a sketch split in collinear pieces: an earlier tool's strip over the run covers them
        let followers: Vec<bool> = collinear_run_followers(b, &eids);
        COLLINEAR_FOLLOWERS.with(|c| *c.borrow_mut() = (0..n).filter(|&i| followers[i]).map(|i| fwd[i].2).collect());
        let (ring_lead, ring_skip) = if !has_partial_offsets() && (chamfer_only(spec) || matches!(spec, Spec::Fillet(_, FilletProfile::Circular))) { split_rings(b, &eids) } else { (vec![false; n], vec![false; n]) };
        for round in rounds {
            // (an edge an earlier round's tool already blended is gone: the other arc of a concave arc split by a seam,
            // which that tool swept over, see analytic.rs)
            let round: Vec<usize> = round
                .into_iter()
                .filter(|&i| !ring_skip[i])
                .filter(|&i| {
                    let (fa, fb, at) = &fwd[i];
                    // (a horn joint's flush ends leave a stub of the run's edge at the corner, in the wall's plane: the pick
                    // still finds it, though the run's tool has covered the piece)
                    if !super::horn_corner::flush_ends().is_empty() && covered_follower(&out, feature, *at, 2.0 * r) {
                        return false;
                    }
                    find_pick(&out, fa, fb, *at).is_some() || !(blended_by_earlier_tool(&out, fa, fb, feature) || swept_pick(*at) || covered_follower(&out, feature, *at, 2.0 * r))
                })
                .collect();
            if round.is_empty() {
                continue;
            }
            // a pick of this round that an earlier round's tool took away (the selection had it: `eids`): an overflow
            if let Some(&i) = round.iter().find(|&&i| find_pick(&out, &fwd[i].0, &fwd[i].1, fwd[i].2).is_none()) {
                return Err(super::diag::consumed_by_earlier(feature, i as u32, &fwd[i].0, &fwd[i].1));
            }
            let rings: Vec<bool> = round.iter().map(|&i| ring_lead[i]).collect();
            let idx: Vec<u32> = round.iter().map(|&i| i as u32).collect();
            let sel: Vec<(String, String, Vec3)> = round.iter().map(|&i| fwd[i].clone()).collect();
            let (raw, round_refs, touched) = blend_edges_at(&out, &sel, spec, feature, tol, &idx, &earlier, &rings, &junc)?;
            if super::diag::on() {
                eprintln!("round {:?}: touched {:?} -> faces {:?}", round, touched, raw.face_ids().map(|f| raw.face_id_str(f)).collect::<Vec<_>>());
            }
            for t in touched {
                if !earlier.contains(&t) {
                    earlier.push(t);
                }
            }
            if matches!(spec, Spec::Chamfer(..)) {
                // chamfers number their edges round by round
                out = in_place_layout(&out, &raw, &round_refs, tol);
            } else {
                // fillets: one global in-place numbering (junction layout)
                out = raw;
            }
        }
        for c in &reflex {
            // the wedge must join as a valid solid; where its boolean does not close (a corner zone a few hundredths of a
            // millimetre long at a small radius) the two rounds keep their flush ends, as long as the step between them
            // is small (the zone reaches less than r / 2 past the corner); else the corner is refused
            let joined = super::rim_reflex::cut_wedge(&out, c, r, feature, c.line as u32, c.arc as u32, tol).and_then(|w| super::validity::check_solid(&out, &w, tol).map(|_| w));
            match joined {
                Ok(w) => out = w,
                Err(e) if c.zone_reach(r) <= 0.5 * r => {
                    dbg_fail(&format!("reflex rim corner at ({:.3},{:.3},{:.3}): the wedge did not join ({} {:?}); the rounds end flush", c.v.x, c.v.y, c.v.z, e.code, e.detail));
                }
                Err(e) => {
                    return Err(BlendError {
                        code: "blendCorner".into(),
                        detail: Some(format!(
                            "the rounds of a straight edge and an arc that meet at ({:.3}, {:.3}, {:.3}), where the wall edge between them is left sharp, could not be joined ({})",
                            c.v.x, c.v.y, c.v.z,
                            e.detail.unwrap_or(e.code)
                        )),
                        params: vec![("hint".into(), "use a different radius, round the sketch corner before the cut (or round the wall edge too), or round the two edges in separate features".into())],
                    });
                }
            }
        }
        // overhang corners: replace the zone box about the vertex with the corner patch solid
        // (a splice that fails is refused: the striped body would end each stripe in a planar step)
        for (i, oh) in overhangs.iter().enumerate() {
            match super::overhang::splice(&out, oh, feature, i, tol) {
                Ok(spliced) => out = spliced,
                Err(e) => {
                    dbg_fail(&format!("overhang patch at ({:.3},{:.3},{:.3}): {} {:?}", oh.v.x, oh.v.y, oh.v.z, e.code, e.detail));
                    let why = e.detail.as_deref().map(|d| d.trim_start_matches("overhang corner: ")).unwrap_or(&e.code).to_string();
                    return Err(oh.refusal(Some(&why)));
                }
            }
        }
        if matches!(spec, Spec::Fillet(..)) {
            // three fillets meeting at a convex planar corner: the rolling
            // ball's sphere patch `V<k>` (or setback B-spline patch) replaces the miter
            let mut corners: Vec<Vec3> = vec![];
            let explicit_setback = corner_setback();
            let b_opts = blend_opts();
            let partial = b_opts.start_offset.is_some_and(|v| v > 0.0) || b_opts.end_offset.is_some_and(|v| v > 0.0);
            for corner in super::corner::find_corner(b, &eids) {
                // If partial-edge offsets stop any of the corner's three edges short of this vertex,
                // the strips do not meet at the vertex.
                if partial
                    && corner.edges.iter().any(|&e| {
                        let ed = b.edge(e);
                        let pick = eids.iter().position(|&x| x == e).map(|i| edges[i].2);
                        let (at_v0, at_v1) = offsets_by_end(b.vertex(ed.v0).p, b.vertex(ed.v1).p, pick);
                        (ed.v0 == corner.vertex && at_v0 > 0.0) || (ed.v1 == corner.vertex && at_v1 > 0.0)
                    })
                {
                    continue;
                }
                let rs_vec: Vec<f64> = EDGE_RADII.with(|c| {
                    c.borrow().as_ref().map_or_else(
                        || vec![r; 3],
                        |v| corner.edges.iter().filter_map(|e| eids.iter().position(|x| x == e)).map(|i| v[i]).collect(),
                    )
                });
                if rs_vec.len() != 3 {
                    continue;
                }
                let rs = [rs_vec[0], rs_vec[1], rs_vec[2]];
                let equal_radii = rs.iter().all(|x| (x - rs[0]).abs() <= 1e-12 * (1.0 + rs[0]));
                // different radii and no setback asked for: the G1 setback patch at the smallest setback; where it
                // cannot be built or cut the rounds keep their mitre (`cornerNotTangent`)
                let auto = !equal_radii && explicit_setback.is_none();
                if auto && NO_AUTO_CORNER.with(|c| c.get()) {
                    continue;
                }
                // the rounds of this corner were cut short for the patch: a patch that cannot be made means the whole
                // selection is built again without it (the rounds then end in their mitre, `cornerNotTangent`)
                let redo = |why: String| -> Result<Body, BlendError> {
                    dbg_fail(&format!("unequal corner at {:?}: {why}; built again with the mitre", b.vertex(corner.vertex).p));
                    CORNER_TRIMS.with(|t| t.borrow_mut().clear());
                    NO_AUTO_CORNER.with(|c| c.set(true));
                    let r = blend_edges_inner(b, edges, spec, feature, tol);
                    NO_AUTO_CORNER.with(|c| c.set(false));
                    // the mitre of rounds of different radii is the rounds crossing each other; a tool that ended short of the
                    // vertex leaves its flat end face in the body (a step at the corner): that is not a mitre, refused
                    let r = r?;
                    if let Some(f) = r.face_ids().find(|&f| {
                        let n = &r.face(f).name;
                        n.feature == feature && matches!(n.role, Role::Cap(_))
                    }) {
                        let vp = b.vertex(corner.vertex).p;
                        return Err(BlendError {
                            detail: Some(format!(
                                "the rounds of radii {:.6}, {:.6} and {:.6} that meet at the corner ({:.3}, {:.3}, {:.3}) cannot be joined: a corner patch tangent to them does not fit ({why}), and their mitre leaves the flat end {} of a round in the body",
                                rs[0], rs[1], rs[2], vp.x, vp.y, vp.z, r.face_id_str(f)
                            )),
                            params: vec![("hint".into(), "use radii closer together or longer edges at this corner, or round the edges that meet at it in separate features".into())],
                            ..BlendError::code("blendCorner")
                        });
                    }
                    Ok(r)
                };
                let name = FaceName::other(feature, &format!("V{}", corners.len()));
                let (tool, setback_patch) = match explicit_setback {
                    _ if auto => match super::corner::setback_corner_tool(b, &corner, rs, None, feature, &name, tol) {
                        Ok(t) => t,
                        Err(e) => return redo(format!("tool: {} {:?}", e.code, e.detail)),
                    },
                    Some(sb) => match super::corner::setback_corner_tool(b, &corner, rs, Some(sb), feature, &name, tol) {
                        Ok(t) => t,
                        Err(e) => {
                            dbg_fail(&format!("setback corner tool at {:?}: {} {:?}", b.vertex(corner.vertex).p, e.code, e.detail));
                            // an explicit setback that cannot be built is refused, not dropped (the corner would silently be a mitre)
                            let why = e.detail.clone().unwrap_or_else(|| e.code.clone());
                            return Err(BlendError::detail(&e.code, &format!("the corner setback of {sb} cannot be built at the vertex {:?}: {why}", b.vertex(corner.vertex).p)));
                        }
                    },
                    None => match super::corner::sphere_corner_tool(b, &corner, rs[0], feature, &name, tol) {
                        Ok(t) => (t, None),
                        Err(e) => {
                            dbg_fail(&format!("corner tool at {:?}: {} {:?}", b.vertex(corner.vertex).p, e.code, e.detail));
                            continue;
                        }
                    },
                };
                let op = if corner.concave { Op::Union } else { Op::Cut };
                let mut cut = if let Some(patch) = &setback_patch {
                    let names = patch.names(&name);
                    let patch_f: Vec<FaceId> = tool.face_ids().filter(|&f| names.contains(&tool.face_id_str(f))).collect();
                    let hook = |_f: FaceId, g: FaceId| -> Option<Vec<ck_geom::curve::Curve>> { patch_f.contains(&g).then(Vec::new) };
                    let made = apply_tool_hooked(&out, &tool, op, &name, vec![], tol, Some(&hook)).and_then(|(mut c, _)| {
                        super::corner::fix_setback_pcurves_named(&mut c, &name.id(), patch);
                        if auto {
                            super::validity::check_solid(&out, &c, tol)?;
                        }
                        Ok(c)
                    });
                    let c = match made {
                        Ok(c) => c,
                        Err(e) if auto => return redo(format!("cut: {} {:?}", e.code, e.detail)),
                        Err(e) => {
                            dbg_fail(&format!("setback corner cut at {:?}: {} {:?}", b.vertex(corner.vertex).p, e.code, e.detail));
                            return Err(BlendError::detail(&e.code, &format!("the corner setback of {} cannot be cut at the vertex {:?}", explicit_setback.unwrap_or(0.0), b.vertex(corner.vertex).p)));
                        }
                    };
                    c
                } else {
                    let mut c = match apply_tool(&out, &tool, op, &name, vec![], tol) {
                        Ok((c, _)) => c,
                        Err(e) => {
                            dbg_fail(&format!("corner cut at {:?}: {} {:?}", b.vertex(corner.vertex).p, e.code, e.detail));
                            continue;
                        }
                    };
                    if !corner.curved {
                        super::corner::fix_sphere_pcurves(&mut c, &name.id());
                    }
                    c
                };
                let _ = &mut cut;
                // faces: the input order, then the new vertex blends
                let order: Vec<FaceId> = {
                    let key = |f: FaceId| -> usize {
                        let n = cut.face_id_str(f);
                        out.face_ids().position(|g| out.face_id_str(g) == n).unwrap_or(usize::MAX)
                    };
                    let mut o: Vec<FaceId> = cut.face_ids().collect();
                    o.sort_by_cached_key(|&f| key(f));
                    o
                };
                out = crate::boolean::assemble::rebuild_in_order(&cut, &order);
                corners.push(b.vertex(corner.vertex).p);
            }
            let mut all: Vec<BlendRef> = vec![];
            for (k, (fa, fb, at)) in fwd.iter().enumerate() {
                let e = find_edge(b, fa, fb, *at).ok_or_else(|| BlendError::code("missingEdge"))?;
                let ed = b.edge(e);
                all.push(BlendRef { name: FaceName::blend(feature, k as u32).id(), faces: [fa.clone(), fb.clone()], ends: [b.vertex(ed.v0).p, b.vertex(ed.v1).p] });
            }
            out = in_place_layout_opts(b, &out, &all, tol, &LayoutOpts { corners, ..Default::default() });
        }
        return Ok(out);
    }
    let idx: Vec<u32> = (0..edges.len() as u32).collect();
    let mut junc = EndConditions::default();
    {
        let eids: Vec<EdgeId> = edges.iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect();
        junc.flush = open_tangent_ends(b, &eids);
        if KINK_FLUSH.with(|c| c.get()) {
            junc.flush.extend(kink_ends(b, &eids));
        }
        junc.sel_pts = super::ends::selection_points(b, &eids);
    }
    let (raw, refs, _) = blend_edges_at(b, edges, spec, feature, tol, &idx, &[], &[], &junc)?;
    Ok(in_place_layout(b, &raw, &refs, tol))
}

/// The edge of a corner whose two planar faces meet at the smallest turn, when it is the only one (`None` for a corner
/// whose edges all have the same dihedral, such as a box corner).
fn flattest_edge(b: &Body, c: &super::corner::Corner) -> Option<EdgeId> {
    let dots: Vec<f64> = c.edges.iter().map(|&e| {
        let fs = b.edge_faces(e);
        if fs.len() == 2 { b.planar_normal(fs[0]).normalize().dot(b.planar_normal(fs[1]).normalize()) } else { f64::NAN }
    }).collect();
    if dots.iter().any(|d| !d.is_finite()) {
        return None;
    }
    let i = (0..3).max_by(|&i, &j| dots[i].total_cmp(&dots[j]))?;
    (0..3).all(|j| j == i || dots[i] > dots[j] + 1e-6).then_some(c.edges[i])
}

thread_local! {
    /// The selection is being built again without the automatic G1 corner of different radii (it could not be made).
    static NO_AUTO_CORNER: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// Radius of the fillet of selection index `k` (see [`fillet_unequal`]).
    pub(super) static EDGE_RADII: std::cell::RefCell<Option<Vec<f64>>> = const { std::cell::RefCell::new(None) };
    /// Partial-edge start/end offsets and explicit corner setback distance (see [`super::build::BlendOptsGuard`]).
    pub(super) static BLEND_OPTS: std::cell::Cell<BlendOpts> = const { std::cell::Cell::new(BlendOpts { start_offset: None, end_offset: None, setback: None }) };
}

pub(super) fn blend_opts() -> BlendOpts {
    BLEND_OPTS.with(|c| c.get())
}

thread_local! {
    /// The pick point of the edge whose tool is being built: `startOffset` counts from the end of the edge nearer to it.
    pub(super) static BLEND_PICK: std::cell::Cell<Option<Vec3>> = const { std::cell::Cell::new(None) };
    /// What the corner setback did in this feature (see [`super::build::take_setback_report`]).
    pub(super) static SETBACK_REPORT: std::cell::RefCell<super::model::SetbackReport> = const { std::cell::RefCell::new(super::model::SetbackReport { used: 0, adjusted: Vec::new() }) };
}

/// `(start, end)` offsets as they apply to the ends `(first, last)` of an edge, given where the edge was picked: `start`
/// is the offset of the end nearer the pick, so a feature means the same whichever way the edge runs in the model.
pub(super) fn offsets_by_end(first: Vec3, last: Vec3, pick: Option<Vec3>) -> (f64, f64) {
    let o = blend_opts();
    let (s, e) = (o.start_offset.unwrap_or(0.0), o.end_offset.unwrap_or(0.0));
    match pick {
        Some(at) if at.dist(last) < at.dist(first) => (e, s),
        _ => (s, e),
    }
}

/// An `invalidValue` refusal of an offset or setback: `field` names the wire field, with the reason and what to change.
pub(super) fn offset_error(field: &str, detail: String, hint: &str, length: Option<f64>) -> BlendError {
    let mut params = vec![("field".to_string(), field.to_string()), ("hint".to_string(), hint.to_string())];
    if let Some(l) = length {
        params.push(("length".to_string(), format!("{}", (l * 1e6).round() / 1e6)));
    }
    BlendError { code: "invalidValue".into(), detail: Some(detail), params }
}

pub(super) fn has_partial_offsets() -> bool {
    let o = blend_opts();
    o.start_offset.is_some_and(|v| v > 0.0) || o.end_offset.is_some_and(|v| v > 0.0)
}

pub(super) fn corner_setback() -> Option<f64> {
    blend_opts().setback.filter(|&s| s > 0.0)
}

thread_local! {
    /// The face a chamfer's first leg lies on (and whether to take the other one instead), see
    /// [`chamfer_legs_on_face`].
    pub(super) static CHAMFER_FIRST: std::cell::RefCell<Option<(FaceName, bool)>> = const { std::cell::RefCell::new(None) };
}

thread_local! {
    /// While set, the ends of selected edges that continue each other tangentially stop flush (see
    /// [`junction_vertices`]); used by [`super::mixed`] for the chain rim - arc - rim.
    pub(super) static TANGENT_FLUSH: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// Retry: a straight convex round ends flush at a vertex where an edge that is not rounded is concave (a corner edge
    /// running into a flared top: run on, its tool cuts into the material below the flare).
    pub(super) static KINK_FLUSH: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// Retry: concave corners of three planes at other than right angles get the trims of `corner::oblique_corner_centre`.
    pub(super) static OBLIQUE_CONCAVE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// With [`KINK_FLUSH`]: a kink end whose two other sharp edges are concave ([`kink_waist_plane`]) runs on past the vertex
    /// and is cut by the waist plane there, instead of stopping square to the edge.
    /// Every such end, found on the body before the feature (the tools are built in turn on a body the earlier ones changed).
    pub(super) static KINK_WAIST: std::cell::RefCell<Vec<KinkWaist>> = const { std::cell::RefCell::new(Vec::new()) };
    /// Retry: the band over creases (`junction.rs`) is tried before the other builders (0: off; 1: for the selection of
    /// the retry, which ends there if the band declines; 2: inside the band's own staged builds).
    pub(super) static JUNCTION_RETRY: std::cell::Cell<u8> = const { std::cell::Cell::new(0) };
    /// Chamfer round order of a retry: 0 = the selection's order, 1 = concave edges first, 2 = convex edges first (a chamfer
    /// built edge by edge cuts a body the earlier ones changed, and where three edges of mixed convexity meet at a vertex
    /// only some orders close).
    pub(super) static CHAMFER_ORDER: std::cell::Cell<u8> = const { std::cell::Cell::new(0) };
}

/// One blend op over `edges`; `idx[k]` is the blend number (`B<idx>`) of edge k.
pub(super) fn blend_edges_at(
    b: &Body,
    edges: &[(String, String, Vec3)],
    spec: Spec,
    feature: &str,
    tol: f64,
    idx: &[u32],
    skip_end: &[String],
    rings: &[bool],
    junc: &EndConditions,
) -> Result<(Body, Vec<BlendRef>, Vec<String>), BlendError> {
    let edges: Vec<(String, String, Vec3)> = edges.iter().map(|(fa, fb, at)| forward_first(b, fa, fb, *at)).collect();
    // blend references on the INPUT body (for the in-place numbering)
    let mut refs: Vec<BlendRef> = vec![];
    let mut sel_edges: Vec<EdgeId> = vec![];
    for (k, (fa, fb, at)) in edges.iter().enumerate() {
        let e = find_pick(b, fa, fb, *at).ok_or_else(|| BlendError::code("missingEdge"))?;
        sel_edges.push(e);
        let ed = b.edge(e);
        // a tolerant edge (imported geometry that did not fit exactly) has no exact face intersection to roll along
        if ed.tol > 0.0 {
            return Err(BlendError::detail("blendTolerantEdge", &format!("edge#{} between {fa} and {fb} carries a tolerance of {:.3e} mm (imported geometry); the blend needs an exact edge", e.idx(), ed.tol)));
        }
        refs.push(BlendRef {
            name: FaceName::blend(feature, idx[k]).id(),
            faces: [fa.clone(), fb.clone()],
            ends: [b.vertex(ed.v0).p, b.vertex(ed.v1).p],
        });
    }
    let mut out = b.clone();
    let mut touched: Vec<String> = vec![];
    // At a convex corner of three selected edges whose dihedrals differ (the vertical edge of an octagonal boss between
    // two rim edges), the flattest edge's tool is built first: built after a rim tool has cut into the corner, it ends
    // short of the ball centre and leaves a sliver of the mitre the corner's sphere patch does not remove.
    let mut seq: Vec<usize> = (0..edges.len()).collect();
    if matches!(spec, Spec::Fillet(..)) {
        let first: Vec<EdgeId> = super::corner::find_corner(b, &sel_edges).iter().filter(|c| !c.concave).filter_map(|c| flattest_edge(b, c)).collect();
        seq.sort_by_key(|&k| !first.contains(&sel_edges[k]));
        // a plane-plane-cylinder corner (CORNER_TRIMS): the straight tools first, the rim arcs last, whatever order the edges
        // were picked in. Each tool is the same solid either way (they end on the planes through the ball's centre), but the
        // booleans of the rim tool first meet the end of the wall-top edge at the far wall corner in a coincidence that only
        // the other order survives when the split plane is a hair off the centre
        if !CORNER_TRIMS.with(|t| t.borrow().is_empty()) {
            seq.sort_by_key(|&k| (matches!(b.edge(sel_edges[k]).curve, ck_geom::curve::Curve::Circle { .. }), sel_edges[k].idx()));
        }
        // the mitre of a convex corner whose rounds have different radii (no corner patch fits, see `redo` in
        // `blend_edges_inner`): the edges of the corner are built smallest radius first. Built after a larger round has cut
        // into the corner, a smaller round's tool ends short of the vertex on a flat end and leaves a step of material that
        // neither round removes (a box 100 x 100 x 60, rim 30, vertical edges 10: 0.98 mm^3 at each corner); built first,
        // it runs on past the vertex and the larger rounds cross it in the mitre (the volume is then the box less the
        // three rounds' grooves, crossing, to 1e-9)
        if NO_AUTO_CORNER.with(|c| c.get()) {
            if let Some(radii) = EDGE_RADII.with(|c| c.borrow().clone()) {
                let rad = |k: usize| radii.get(idx[k] as usize).copied().unwrap_or(f64::NAN);
                for c in super::corner::find_corner(b, &sel_edges).iter().filter(|c| !c.concave) {
                    let pos: Vec<usize> = (0..seq.len()).filter(|&i| c.edges.contains(&sel_edges[seq[i]])).collect();
                    let mut ks: Vec<usize> = pos.iter().map(|&i| seq[i]).collect();
                    if ks.iter().any(|&k| !rad(k).is_finite()) {
                        continue;
                    }
                    ks.sort_by(|&x, &y| rad(x).total_cmp(&rad(y)));
                    for (&i, k) in pos.iter().zip(ks) {
                        seq[i] = k;
                    }
                }
            }
        }
    }
    for k in seq {
        let (fa, fb, at) = &edges[k];
        // (an arc an earlier tool's chain swept over is blended: what the pick finds on its faces now, away from the pick,
        // is another piece of the circle, the end of the rim the corner patch takes, not this edge)
        // (a horn joint's flush ends leave a stub of a split run's edge past the corner, in the wall's plane: a covered
        // piece's pick finds it)
        let stub = !super::horn_corner::flush_ends().is_empty() && covered_follower(&out, feature, *at, 2.0 * spec.size());
        let found = find_pick(&out, fa, fb, *at).filter(|_| !stub).filter(|&x| {
            !swept_pick(*at) || crate::boolean::imprint::dist_in_range(&out.edge(x).curve, (out.edge(x).t0.min(out.edge(x).t1), out.edge(x).t0.max(out.edge(x).t1)), *at).1 <= 1e-6 * (1.0 + at.len())
        });
        let Some(e) = found else {
            // an earlier tool of this feature already blended it: collinear edges
            // separated by a notch (a hole centred on the edge line) are cut by one
            // tool, whose margin runs on over the notch; the edge is gone but both of
            // its faces now border that feature's blend face
            if blended_by_earlier_tool(&out, fa, fb, feature) || swept_pick(*at) || covered_follower(&out, feature, *at, 2.0 * spec.size()) {
                // only a pick whose face pair another pick shares is one tool's run on (the notch's two halves). A pick on
                // another pair of faces that an earlier round's tool swallowed whole (a round wider than the wall it
                // runs over, the concave edge beside it) was not blended: building the part without it would drop it
                // silently, so it is refused as overlapping
                // convex or concave in the input: a swallowed pick of the same sense as another pick is one tool's run on
                // (a split edge), one of the opposite sense (a concave round beside a convex one) is not
                let convex_in = |ga: &str, gb: &str, p: Vec3| -> Option<bool> {
                    let e = find_edge(b, ga, gb, p)?;
                    let fs = b.edge_faces(e);
                    if fs.len() != 2 {
                        return None;
                    }
                    let ed = b.edge(e);
                    let d = b.vertex(ed.v1).p - b.vertex(ed.v0).p;
                    if !(d.len() > 1e-9) {
                        return None;
                    }
                    let n = |f: FaceId| match &b.face(f).surface {
                        ck_geom::surface::Surface::Plane { .. } => Some(b.planar_normal(f).normalize()),
                        _ => None,
                    };
                    let (n1, n2) = (n(fs[0])?, n(fs[1])?);
                    let co = b.edge_coedges(e).into_iter().find(|&c| b.coedge_face(c) == fs[0])?;
                    let t = if b.coedge(co).rev { -d } else { d }.normalize();
                    Some(n1.cross(t).dot(n2) < 0.0)
                };
                let mine = convex_in(fa, fb, *at);
                let opposite = mine.is_some() && edges.iter().enumerate().any(|(j, (ga, gb, p))| j != k && convex_in(ga, gb, *p).is_some_and(|c| Some(!c) == mine));
                if opposite && !swept_pick(*at) {
                    dbg_fail(&format!("edge {k} ({fa} | {fb}) was taken by the blend of another edge"));
                    return Err(BlendError::detail("blendOverflow", &format!("{feature}.B{}: blends overlap: the blend of another edge covers the edge between {fa} and {fb}", idx[k])));
                }
                // the pick is only skipped when an earlier tool's strip really runs along it: else part of the selection
                // would be dropped without a word
                if !swept_pick(*at) && !blend_runs_anywhere(&out, feature, *at, 4.0 * spec.size()) {
                    dbg_fail(&format!("edge {k} ({fa} | {fb}) was not blended by an earlier tool"));
                    return Err(super::diag::failed_hint(
                        &format!("{feature}.B{}: the edge between {fa} and {fb} could not be blended: it runs on from another selected edge and no tool covered it", idx[k]),
                        "pick every piece of the edge, or turn propagate on",
                    ));
                }
                dbg_fail(&format!("edge {k} ({fa} | {fb}) was blended by an earlier tool"));
                continue;
            }
            // the edge was found on this round's input (`refs` above): an earlier tool of the round took it away
            return Err(super::diag::consumed_by_earlier(feature, idx[k], fa, fb));
        };
        let own = out.edge_faces(e);
        let (f1, f2) = match (out.find_face(fa), out.find_face(fb)) {
            // the names must still be the edge's faces (a saved selection can name a face the edge found by
            // position no longer borders)
            (Some(f1), Some(f2)) if own.len() == 2 && own.contains(&f1) && own.contains(&f2) => (f1, f2),
            _ => {
                // a face split into regions by an earlier tool: the edge's own faces, in selection order
                let fs = out.edge_faces(e);
                let base = |f: FaceId| {
                    let mut n = out.face(f).name.clone();
                    n.region = None;
                    n.id()
                };
                if base(fs[0]) == *fa || base(fs[1]) == *fb { (fs[0], fs[1]) } else { (fs[1], fs[0]) }
            }
        };
        let spec_k = match spec {
            Spec::Fillet(_, p) => EDGE_RADII.with(|c| c.borrow().as_ref().and_then(|v| v.get(idx[k] as usize).copied())).map_or(spec, |r| Spec::Fillet(r, p)),
            _ => spec,
        };
        BLEND_PICK.with(|c| c.set(Some(*at)));
        let built = blend_edge_hint(&out, e, [f1, f2], spec_k, feature, idx[k], tol, rings.get(k).copied().unwrap_or(false), junc);
        BLEND_PICK.with(|c| c.set(None));
        let (body, hint) = built?;
        if super::diag::on() {
            eprintln!("tool B{} ({fa} | {fb}) -> faces {:?}", idx[k], body.face_ids().map(|f| format!("{}:{}", body.face_id_str(f), body.face(f).surface.kind())).collect::<Vec<_>>());
        }
        // end faces at a junction with another selected edge are that
        // edge's own faces, not extra touches (oracle: the ring's face
        // order is e1 e2 e3 e4, the open chain's C1 e1 e4 e2 e3)
        let junction_faces: Vec<&String> = (0..edges.len())
            .filter(|&j| j != k && refs[j].ends.iter().any(|&q| refs[k].ends.iter().any(|&p| p.dist(q) <= tol * 10.0)))
            .flat_map(|j| refs[j].faces.iter())
            .collect();
        for (n, h) in hint.into_iter().enumerate() {
            if n >= 2 && junction_faces.iter().any(|f| **f == h) {
                continue;
            }
            // fillets: an end face an earlier round already touched stays put
            if n >= 2 && matches!(spec, Spec::Fillet(..)) && skip_end.contains(&h) {
                continue;
            }
            if !touched.contains(&h) {
                touched.push(h);
            }
        }
        out = body;
    }
    let earlier_blends = b.face_ids().any(|f| {
        let n = &b.face(f).name;
        n.feature == feature && matches!(n.role, Role::Blend(_))
    });
    if edges.len() == 1 && !earlier_blends {
        return Ok((out, refs, touched));
    }
    // two edges leaving the same vertex (a bottom edge and the rail on its
    // start, probes b<k>,v<k>): the face they share goes after the rest
    let mut touched = touched;
    for i in 0..refs.len() {
        for j in i + 1..refs.len() {
            let full_corner = (0..refs.len()).filter(|&k| refs[k].ends.iter().any(|q| q.dist(refs[i].ends[0]) <= tol * 10.0)).count() >= 3;
            if !full_corner && refs[i].ends[0].dist(refs[j].ends[0]) <= tol * 10.0 {
                for f in refs[i].faces.iter().filter(|f| refs[j].faces.contains(f)) {
                    if let Some(p) = touched.iter().position(|t| t == f) {
                        let t = touched.remove(p);
                        touched.push(t);
                    }
                }
            }
        }
    }
    // a face whose whole boundary is blended (the top of a filleted ring)
    // is rebuilt rather than trimmed: oracle order puts it after the other
    // touched faces
    let replaced = |id: &String| {
        b.find_face(id).is_some_and(|f| {
            let es = b.face_edges(f);
            !es.is_empty() && es.iter().all(|e| sel_edges.contains(e))
        })
    };
    let (rep, mut keep): (Vec<String>, Vec<String>) = touched.iter().cloned().partition(|t| replaced(t));
    keep.extend(rep);
    let touched = keep;
    // one blend op over all edges: untouched faces, touched faces in
    // first-touch order, blend faces (probe fil2)
    let base = |id: &str| FaceName::parse(id).map(|mut n| {
        n.region = None;
        n.id()
    });
    let rank = |f: FaceId| -> (usize, usize) {
        let name = &out.face(f).name;
        if name.feature == feature {
            if let Role::Blend(i) = name.role {
                // chamfer blends of earlier rounds are ordinary faces; fillet
                // blends always sit at the end, by blend number
                if idx.contains(&i) || matches!(spec, Spec::Fillet(..)) {
                    return (2, i as usize);
                }
            }
        }
        match touched.iter().position(|t| base(t) == base(&name.id())) {
            Some(p) => (1, p),
            // untouched faces keep the INPUT body's order (a face the cut
            // modified but the oracle did not count as touched sits at its
            // old place)
            None => (0, b.face_ids().position(|g| base(&b.face_id_str(g)) == base(&name.id())).unwrap_or(usize::MAX)),
        }
    };
    let mut order: Vec<FaceId> = out.face_ids().collect();
    order.sort_by_cached_key(|&f| rank(f)); // stable: keeps relative order within ties (each key computed once)
    let out = crate::boolean::assemble::rebuild_in_order(&out, &order);
    Ok((out, refs, touched))
}

/// A vertex where a selected straight convex edge and a selected straight concave edge meet (the picks of a corner that is
/// not fully selected: the third edge of a 3-valent vertex, or the others of a 4-valent one, are left sharp).
fn has_mixed_pair(b: &Body, eids: &[EdgeId], concave: &[bool]) -> bool {
    let lines: Vec<bool> = eids.iter().map(|&e| super::mixed::line_edge_concave(b, e).is_some()).collect();
    for (i, &a) in eids.iter().enumerate() {
        for (j, &c) in eids.iter().enumerate().skip(i + 1) {
            if !(lines[i] && lines[j]) || concave[i] == concave[j] {
                continue;
            }
            let (ea, ec) = (b.edge(a), b.edge(c));
            if [ea.v0, ea.v1].iter().any(|v| *v == ec.v0 || *v == ec.v1) {
                return true;
            }
        }
    }
    false
}

thread_local! {
    /// Pick points of the later pieces of collinear runs in the selection being blended.
    static COLLINEAR_FOLLOWERS: std::cell::RefCell<Vec<Vec3>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// A pick that is a later piece of a collinear run (see [`collinear_run_followers`]) with a strip of `feature` along its
/// point: an earlier tool covered the run (its face names are no longer the pick's: the walls were merged).
fn covered_follower(out: &Body, feature: &str, at: Vec3, reach: f64) -> bool {
    COLLINEAR_FOLLOWERS.with(|c| c.borrow().iter().any(|p| p.dist(at) < 1e-9)) && blend_runs_anywhere(out, feature, at, reach)
}
