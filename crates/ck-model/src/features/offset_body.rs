//! `offsetBody`: offset a whole solid by a distance, the corners rounded the way a ball rolled over it rounds them.
//!
//! ```json
//! {"type":"offsetBody","id":"F5","distance":1}                      // grow by 1, convex edges and corners rounded (radius 1)
//! {"type":"offsetBody","id":"F5","distance":-1}                     // shrink by 1, concave edges rounded (radius 1)
//! {"type":"offsetBody","id":"F5","distance":1,"corners":"sharp"}    // every face moved, the edges kept sharp (as moveFace on all faces)
//! ```
//!
//! * `distance` (required): positive grows the solid (every face moves outward by it), negative shrinks it. Every lump of the
//!   part is offset (there is no body selection).
//! * `corners`: `"round"` (default) or `"sharp"`. A string, not the number arrays other features call `corners`.
//!
//! The grown set is the Minkowski sum of the solid with a ball of radius `d`: a face moves by `d`, a convex edge becomes a
//! cylinder of radius `d` about the old edge and a convex vertex a sphere of radius `d` about the old vertex; concave edges
//! stay sharp. A shrunk set is the same for the complement, so the concave edges are rounded and the convex stay sharp.
//! Built as the sharp offset (every face moved by `d`, as `moveFace`) followed by a fillet of radius `|d|` on the edges that
//! round: the rolling ball of that fillet is centred on the old edge, so the result is the exact offset.
//!
//! Face names: every moved face keeps its name (as `moveFace`); the round faces are named as a fillet `<id>` of the rounded
//! edges, `<id>.B<k>` for the edge rounds and `<id>.V<k>` for corner patches, with the edges taken in the order of their
//! (face, face) name pairs, so the names do not depend on the order the body stores its edges in.
//!
//! Faces the offset closes up (a cylinder whose offset radius, or a torus whose tube radius, is zero or negative: `|d|` at
//! least the radius):
//!
//! * a round (cylinder or torus tangent to two faces along its sides) with `corners: "round"`: the round vanishes and its two
//!   neighbours meet sharply. Built as the offset of the body with the round deleted (as `deleteFace` heal), which is exact when
//!   the round's other edges stay sharp in the offset (convex when shrinking, concave when growing): a convex round shrunk by its
//!   radius or more, a ring fillet at the foot of a post grown by its radius or more. A round whose end edges the offset rounds
//!   as well (an inside fillet of a plate that grows) is refused (`offsetBodyRoundFailed`): the offset there is a
//!   self-intersecting tube. With sharp corners a closing round keeps the sharp offset's refusal.
//! * a hole (a concave cylinder ending at two planes square to its axis, each a rim, the circle a whole inner loop of the
//!   plane, or a floor, a disc bounded by the circle alone; at least one rim) grown by its radius or more: the hole fills (the
//!   planes lose the inner loops, the floor goes), checked against the hole's volume `pi r^2 L`. With `corners: "sharp"` only
//!   a through hole is built (the area checked against the rate the volume grows). With round corners the filled body is
//!   grown and, over each open end, the dimple the rim leaves is cut: a point there is within `d` of the body only within `d`
//!   of the rim circle (or of a shallow floor), so the grown top dips in the inner side of a horn (`d = r`) or spindle torus
//!   about the rim down to a point on the axis (or to the floor moved up by `d`). The dimple is turned from its half-section
//!   and cut from the grown body; the result passes the checks below.
//! * a turned body (every face a plane square to one axis, or a cylinder, cone, sphere or torus about it) whose regular build
//!   fails or fails its checks (a ball tip shrunk past its radius, a torus grown past its hole, a cone apex grown into a
//!   spherical cap, a groove that closes): built from its half-section, offset in the plane and turned (see
//!   `ck_ops::offset_turned`), held to the same checks. The turned build is tried first; when it fails and the regular build
//!   rounds a rim with a fitted free-form surface (the exact round is a torus), that result cannot be checked against the
//!   exact offset and is refused (`offsetBodyInexact`).
//!
//! Refused (the model is unchanged on any): `nothingToCut` (no solid), `invalidValue` with `field` (`distance` missing, not
//! finite or zero; `corners` not `round` / `sharp`), `moveFaceUnsupported` / `moveFaceFailed` (the sharp offset cannot be made:
//! a surface kind that cannot move, an edge that collapses or a face that is used up, an offset past a centre of curvature or
//! a hole closing other than the above; a free-form face that closes to a point, as an ellipsoid, a sphere scaled unevenly,
//! does, is `moveFaceUnsupported` with that reason), `offsetBodyRoundFailed` (the round of the corners does not build, or a cone apex would need a spherical
//! cap; no `maxSize` is offered), `offsetBodyInexact` (the rounded result fails a check against the offset it must be: a
//! point of its boundary not at `|d|` from the source, a sample point inside or outside where it should not be, a face area
//! that is not the rate its volume grows with the distance, or a mesh that does not close; it is not returned).

use super::Brep;
use crate::regen::{codes, FeatureError, RegenState};
use crate::Feature;
use ck_core::linalg::Vec3;
use ck_json::Json;
use ck_topo::body::{Body, EdgeId, FaceId};

/// Edges at or below this normal angle (radians) are smooth joins, never rounded.
const SMOOTH: f64 = 1e-3;

fn round_failed(detail: impl Into<String>) -> FeatureError {
    FeatureError::new("offsetBodyRoundFailed").with("detail", Json::Str(detail.into()))
}

/// The picks (face, face, point) of every edge of `b` between two faces that is convex (`convex`) or concave and not smooth,
/// sorted by their face-name pair (then by the point) so the round faces' `B<k>` names follow the names, not the edge order.
fn corner_picks(b: &Body, convex: bool) -> Vec<(String, String, Vec3)> {
    let mut out = vec![];
    for e in b.edge_ids() {
        let fs = b.edge_faces(e);
        if fs.len() != 2 || fs[0] == fs[1] {
            continue;
        }
        let m = b.edge_mid(e);
        let n = |f| {
            let (u, v) = b.face(f).surface.closest_param(m);
            b.outward_normal(f, u, v).normalize()
        };
        let (n0, n1) = (n(fs[0]), n(fs[1]));
        if n0.dot(n1).clamp(-1.0, 1.0).acos() < SMOOTH {
            continue;
        }
        let pick = (b.face_id_str(fs[0]), b.face_id_str(fs[1]), m);
        let one = [pick.clone()];
        let (cv, cc) = ck_ops::blend::validity::convexity(b, &one);
        if (convex && cv) || (!convex && cc) {
            out.push(super::blends::forward_first(b, &pick.0, &pick.1, m));
        }
    }
    let key = |p: &(String, String, Vec3)| if p.0 <= p.1 { (p.0.clone(), p.1.clone()) } else { (p.1.clone(), p.0.clone()) };
    out.sort_by(|a, b| key(a).cmp(&key(b)).then(a.2.x.total_cmp(&b.2.x)).then(a.2.y.total_cmp(&b.2.y)).then(a.2.z.total_cmp(&b.2.z)));
    out
}

/// The offset of `body` by `d` (sharp or rounded corners), verified. The pure geometric core, also used by the tests.
pub fn offset_body(body: &Body, d: f64, round: bool, id: &str) -> Result<Body, FeatureError> {
    // Exact analytic Minkowski sum `K + Ball(d)` for any convex polyhedron (checked against Steiner volume & area to 1e-6).
    if round && d > 0.0 {
        if let Some(Ok(out)) = ck_ops::blend::polytope::grow_polytope(body, d, id, super::TOL) {
            return Ok(out);
        }
    }
    // Exact analytic half-section offset for turned (axisymmetric) bodies: avoids running
    // the general 3D move-face + fillet + 3D Steiner build (which either fails or produces
    // fitted B-spline rounds). Held to the exact same `verify_with` checks; falls back to the
    // general 3D path on any error.
    let is_turned = round && ck_ops::offset_turned::is_turned(body);
    let mut turned_err = None;
    if is_turned {
        match build(body, d, round, id, true).and_then(|out| verify_with(body, &out, d, id, true).map(|_| out)) {
            Ok(out) => return Ok(out),
            Err(e) => turned_err = Some(e),
        }
    }
    let first: Result<Body, FeatureError> = (|| {
        let out = build(body, d, round, id, false)?;
        if round {
            verify_with(body, &out, d, id, false)?;
        } else if !closing_faces(body, d, round).is_empty() {
            // a sharp offset whose topology changed (a hole filled): its area must be the rate its volume grows with the distance
            area_check(body, &out, d, false, id, false)?;
        }
        Ok(out)
    })();
    match (first, turned_err) {
        // a turned body whose exact build failed and whose general build rounds an edge with a fitted free-form surface: the
        // exact round is a torus (or sphere) about the axis, the fitted one is within about 1e-6 of it, which the checks above
        // cannot tell apart, and there is no exact offset to check it against, so it is refused rather than returned
        (Ok(out), Some(te)) if has_fitted_face(&out) => Err(FeatureError::new("offsetBodyInexact").with(
            "detail",
            Json::Str(format!(
                "the rounds of this turned body's offset were built as fitted free-form surfaces ({}) where the exact rounds are tori about its axis, and the exact build from its half-section failed ({}), so the fitted result cannot be checked against the exact offset and is not returned",
                fitted_faces(&out).join(", "),
                te.describe()
            )),
        )),
        (r, _) => r,
    }
}

/// The faces of `b` on a surface that is not a plane, cylinder, cone, sphere or torus (fitted rounds).
fn fitted_faces(b: &Body) -> Vec<String> {
    use ck_geom::surface::Surface;
    b.face_ids()
        .filter(|&f| !matches!(b.face(f).surface, Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } | Surface::Torus { .. }))
        .map(|f| b.face_id_str(f))
        .collect()
}

fn has_fitted_face(b: &Body) -> bool {
    !fitted_faces(b).is_empty()
}

thread_local! {
    /// Set by [`with_turned_build_refused`] on this thread.
    static TURNED_REFUSED: std::cell::Cell<u32> = const { std::cell::Cell::new(0) };
}

/// Test seam: run `f` with the exact build of a turned body's offset from its half-section refused on this thread (as when
/// the half-section offset cannot be made), so the path taken after it fails can be tested on a body where it builds.
#[doc(hidden)]
pub fn with_turned_build_refused<T>(f: impl FnOnce() -> T) -> T {
    struct Guard;
    impl Drop for Guard {
        fn drop(&mut self) {
            TURNED_REFUSED.with(|n| n.set(n.get() - 1));
        }
    }
    TURNED_REFUSED.with(|n| n.set(n.get() + 1));
    let _g = Guard;
    f()
}

/// The name of a cone face of `b` whose apex is a vertex of the body (the offset there is a spherical cap about the apex, which the
/// edge rounding does not build).
fn cone_apex(b: &Body) -> Option<String> {
    let tol = super::TOL * (1.0 + body_scale(b));
    for f in b.face_ids() {
        let ck_geom::surface::Surface::Cone { frame, .. } = &b.face(f).surface else { continue };
        for v in b.vertex_ids() {
            let p = b.vertex(v).p;
            let off = p - frame.o;
            let along = off.dot(frame.z);
            if (off - frame.z * along).len() > tol {
                continue;
            }
            let (_, _, q) = b.face(f).surface.closest_point(p);
            if q.dist(p) < tol {
                return Some(b.face_id_str(f));
            }
        }
    }
    None
}

/// The outward normal of face `f` of `b` at the point of its surface nearest `p`.
pub(crate) fn normal_at(b: &Body, f: FaceId, p: Vec3) -> Vec3 {
    let (u, v) = b.face(f).surface.closest_param(p);
    b.outward_normal(f, u, v).normalize()
}

/// The edge `e` (between two different faces) is convex: the material angle across it is under 180 degrees.
pub(crate) fn edge_convex(b: &Body, e: EdgeId) -> Option<bool> {
    let fs = b.edge_faces(e);
    if fs.len() != 2 || fs[0] == fs[1] {
        return None;
    }
    let ed = b.edge(e);
    let pm = b.edge_mid(e);
    let co = b.edge_coedges(e).into_iter().find(|&c| b.coedge_face(c) == fs[0])?;
    let t = ed.curve.tangent(0.5 * (ed.t0 + ed.t1)).try_normalize()?;
    let tdir = if b.coedge(co).rev { -t } else { t };
    Some(normal_at(b, fs[0], pm).cross(tdir).dot(normal_at(b, fs[1], pm)) < 0.0)
}

/// Tangent (G1) join across an edge: the outward normals agree at its midpoint.
const TANGENT_DOT: f64 = 1.0 - 1e-6;

/// What happens to a face whose offset by `d` reaches or passes its centre of curvature (the offset radius of a cylinder or the
/// tube radius of a torus is zero or negative).
enum Closing {
    /// A round (cylinder or torus) running tangent into two other faces along its sides, whose other edges stay sharp in the
    /// offset (convex ones when shrinking, concave ones when growing). The offset of the body is the offset of the body with the
    /// round deleted and its two neighbours meeting sharply: the round is the rolling-ball blend of that sharp edge, and a ball
    /// of radius `|d| >= r` reaches no point of the sliver the round cut off (or filled) that it does not reach with the round.
    Round,
    /// The wall of a through hole (a cylinder whose two rims are whole inner loops of two planes square to its axis) that a
    /// grow of at least its radius closes. Only built with sharp corners; `Err` carries why the round result is not.
    Hole { len: f64, r: f64, ends: Vec<HoleEnd>, floors: Vec<FaceId> },
}

/// An open end of a hole an offset fills (see [`Closing::Hole`]).
#[derive(Clone, Debug)]
struct HoleEnd {
    /// The centre of the rim circle (on the axis).
    c: Vec3,
    /// Unit axis direction out of the hole at this end.
    w: Vec3,
    /// The depth of the floor below this rim, for a blind hole.
    floor: Option<f64>,
}

/// The faces of `b` that an offset by `d` closes up (their offset radius is zero or negative), each with how the offset can be
/// built without it, or the reason it cannot. Only cylinders and tori are looked at; any other face the offset collapses keeps
/// the sharp offset's own refusal.
fn closing_faces(b: &Body, d: f64, round: bool) -> Vec<(FaceId, Result<Closing, String>)> {
    use ck_geom::surface::Surface;
    // the offset radius r + nat is zero or negative; d == r exactly closes the face onto its axis (or its tube onto the spine)
    let closes = |f: FaceId| {
        let face = b.face(f);
        let nat = if face.sense { d } else { -d };
        match &face.surface {
            Surface::Cylinder { r, .. } => (r + nat <= 1e-9 * (1.0 + r)).then_some((*r, "cylinder")),
            Surface::Torus { minor, .. } => (minor + nat <= 1e-9 * (1.0 + minor)).then_some((*minor, "torus")),
            Surface::Sphere { r, .. } => (r + nat <= 1e-9 * (1.0 + r)).then_some((*r, "sphere")),
            Surface::BSpline(_) if matches!(face.name.role, ck_topo::body::Role::Blend(_)) => {
                ck_ops::offset::face_min_radius(b, f, d)
                    .filter(|&r| r <= d.abs() + 1e-6 * (1.0 + r))
                    .map(|r| (r, "blend"))
            }
            _ => None,
        }
    };
    let all: Vec<FaceId> = b.face_ids().filter(|&f| closes(f).is_some()).collect();
    let grow = d > 0.0;
    let mut out = vec![];
    for &f in &all {
        let face = b.face(f);
        let (r, kind) = closes(f).unwrap();
        let name = b.face_id_str(f);
        let mut sides: Vec<FaceId> = vec![];
        let mut ends: Vec<EdgeId> = vec![];
        for e in b.face_edges(f) {
            let fs = b.edge_faces(e);
            let Some(&g) = fs.iter().find(|&&g| g != f) else { continue };
            if kind == "blend" && b.face(g).name == face.name {
                continue;
            }
            let m = b.edge_mid(e);
            if normal_at(b, f, m).dot(normal_at(b, g, m)) > TANGENT_DOT {
                if !sides.contains(&g) {
                    sides.push(g);
                }
            } else {
                ends.push(e);
            }
        }
        if kind == "sphere" {
            // a ball round of a point (the rounded tip of a cone, a ball corner): tangent to every face around it, it is the
            // rolling-ball round of the sharp point its neighbours meet at, so as for a round the offset is the offset of the
            // body with it deleted. A sphere with a sharp edge, or none tangent, is left to the sharp offset's refusal.
            if !round || !ends.is_empty() || sides.is_empty() {
                continue;
            }
            let res = match sides.iter().find(|g| all.contains(g)) {
                Some(g) => Err(format!("the sphere round {name} and {} beside it both close up under an offset of {d}, which is not built", b.face_id_str(*g))),
                None => Ok(Closing::Round),
            };
            out.push((f, res));
            continue;
        }
        if sides.len() == 2 {
            // a round: only built with round corners (sharp corners keep the sharp offset's refusal). Its end edges must stay
            // sharp in the offset (concave when growing, convex when shrinking): a round whose ends are rounded too (the top arc
            // of an inside fillet when the plate grows) has a self-intersecting tube there, which is not built.
            if !round {
                continue;
            }
            let res = if let Some(g) = sides.iter().find(|g| all.contains(g)) {
                Err(format!("the {kind} round {name} and {} beside it both close up under an offset of {d}, which is not built", b.face_id_str(*g)))
            } else if let Some(&e) = ends.iter().find(|&&e| edge_convex(b, e) != Some(!grow)) {
                let other = b.edge_faces(e).into_iter().find(|&g| g != f).map(|g| b.face_id_str(g)).unwrap_or_default();
                Err(format!(
                    "the {kind} round {name} (radius {r}) closes up under an offset of {d}, and its edge with {other} would be rounded by the offset as well: there the offset is a tube about a curve tighter than the offset distance (a self-intersecting torus piece), which is not built"
                ))
            } else {
                Ok(Closing::Round)
            };
            out.push((f, res));
            continue;
        }
        // a hole: a concave cylinder, grown, ending at two planes square to its axis, each either a rim (the circle a whole
        // inner loop of the plane) or a floor (a disc, the plane bounded by the circle alone); at least one end is a rim
        let hole = (|| -> Result<Closing, &'static str> {
            let Surface::Cylinder { frame, r } = &face.surface else { return Err("no cylinder") };
            if face.sense || !grow || !sides.is_empty() {
                return Err("not a concave cylinder grown");
            }
            // the rim edges (seams left out) group into two planes, each a circle or arcs of one about the axis
            let mut centres: Vec<(FaceId, Vec3)> = vec![];
            for e in b.face_edges(f) {
                let Some(g) = b.edge_faces(e).into_iter().find(|&g| g != f) else { continue };
                let Surface::Plane { frame: pf } = &b.face(g).surface else { return Err("an end is no plane") };
                if pf.z.cross(frame.z).len() > 1e-9 {
                    return Err("an end plane is not square to the axis");
                }
                let (c, _, rr) = b.edge(e).curve.circle_info().ok_or("an end edge is no circle")?;
                if (rr - r).abs() > 1e-9 * (1.0 + r) || (c - frame.o).cross(frame.z).len() > 1e-9 * (1.0 + r) {
                    return Err("an end circle is off the axis");
                }
                match centres.iter().find(|(h, _)| *h == g) {
                    Some((_, c0)) if c0.dist(c) > 1e-9 * (1.0 + r) => return Err("two circles on one end plane"),
                    Some(_) => {}
                    None => centres.push((g, c)),
                }
            }
            if centres.len() != 2 {
                return Err("not two end planes");
            }
            // a floor: one loop, every edge of it shared with the cylinder
            let floor = |g: FaceId| b.face(g).loops.len() == 1 && b.face_edges(g).into_iter().all(|e| b.edge_faces(e).contains(&f));
            let mut ends = vec![];
            let mut floors = vec![];
            for (k, &(g, c)) in centres.iter().enumerate() {
                let other = centres[1 - k].1;
                if floor(g) {
                    floors.push(g);
                } else if b.face(g).loops.len() >= 2 {
                    ends.push(HoleEnd { c, w: (c - other).normalize(), floor: None });
                } else {
                    return Err("an end is neither a rim nor a floor");
                }
            }
            if ends.is_empty() || (!floors.is_empty() && !round) {
                // (a closed cylindrical void fills whole; with sharp corners only a through hole is built)
                return Err("no rim, or a floor with sharp corners");
            }
            let len = (centres[1].1 - centres[0].1).dot(frame.z).abs();
            if !floors.is_empty() {
                ends[0].floor = Some(len);
            }
            Ok(Closing::Hole { len, r: *r, ends, floors })
        })();
        if std::env::var_os("CK_OFFSET_DEBUG").is_some() {
            eprintln!("closing {name} {kind}: sides {} ends {} hole {:?}", sides.len(), ends.len(), hole.as_ref().err());
        }
        let res = match hole {
            Ok(h) => Ok(h),
            Err(_) => continue,
        };
        out.push((f, res));
    }
    out
}

/// `body` with the faces an offset by `d` closes up deleted (see [`Closing`]), or `None` when there are none. `Err` names the
/// first that cannot be handled.
fn without_closing(body: &Body, d: f64, round: bool) -> Result<Option<Body>, FeatureError> {
    let closing = closing_faces(body, d, round);
    if closing.is_empty() {
        return Ok(None);
    }
    let fail = |m: String| if round { round_failed(m) } else { super::move_face::failed(m) };
    let mut del = vec![];
    let mut holes = 0.0;
    for (f, c) in &closing {
        match c {
            Ok(Closing::Round) => {}
            Ok(Closing::Hole { len, r, floors, .. }) => {
                holes += std::f64::consts::PI * r * r * len;
                del.extend(floors.iter().copied());
            }
            Err(why) => return Err(fail(why.clone())),
        }
        del.push(*f);
    }
    let healed = super::delete_face_heal::heal_faces(body, &del).map_err(|e| {
        fail(format!("the faces this offset closes up ({}) could not be removed: {}", del.iter().map(|&f| body.face_id_str(f)).collect::<Vec<_>>().join(", "), e.detail))
    })?;
    // a filled through hole adds exactly its cylinder (checked against the closed form, independent of the heal)
    if holes > 0.0 {
        let (v0, v1) = (super::move_face::volume(body), super::move_face::volume(&healed));
        if ((v1 - v0) - holes).abs() > 1e-6 * v1.abs().max(1.0) {
            return Err(fail(format!("filling the holes this offset closes added {:.6} instead of their volume {holes:.6}", v1 - v0)));
        }
    }
    Ok(Some(healed))
}

fn build(body: &Body, d: f64, round: bool, id: &str, turned: bool) -> Result<Body, FeatureError> {
    if turned {
        if TURNED_REFUSED.with(|n| n.get() > 0) {
            return Err(round_failed("the offset of the turned body from its half-section: refused by the test seam"));
        }
        return ck_ops::offset_turned::turned_offset(body, d, id).map_err(|m| round_failed(format!("the offset of the turned body from its half-section: {m}")));
    }
    let healed = without_closing(body, d, round)?;
    let mut out = build_on(healed.as_ref().unwrap_or(body), d, round, id)?;
    if round && healed.is_some() {
        let mut k = 0;
        for (_, c) in closing_faces(body, d, round) {
            let Ok(Closing::Hole { r, ends, .. }) = c else { continue };
            for end in &ends {
                out = cut_dimple(&out, end, r, d, id, k)?;
                k += 1;
            }
        }
    }
    Ok(out)
}

/// Over the open end of a hole that a grow by `d` (at least the hole's radius `r`) fills, a point is within `d` of the body
/// only when it is within `d` of the rim circle (or of the floor of a shallow blind hole): the grown top dips there. In the
/// meridian plane (`rho` from the axis, `z` along `w` from the rim's plane) the points left out are those over the rim
/// (`rho <= r`, `z <= d`) farther than `d` from the rim point `(r, 0)` and, for a floor `l` below the rim, above `z = d - l`.
/// The dimple's surface is the inner part of the tube of radius `d` about the rim (a horn torus when `d = r`, a spindle torus
/// past it, reaching the axis at `z = sqrt(d^2 - r^2)`) and the floor moved up by `d`. The region is revolved about the axis
/// (continued `d / 2` above the grown top, where there is no material) and cut from the grown body of the filled hole.
fn cut_dimple(out: &Body, end: &HoleEnd, r: f64, d: f64, id: &str, k: usize) -> Result<Body, FeatureError> {
    use ck_geom::{Frame, Vec2};
    use ck_topo::make::{Profile, ProfileLoop, ProfileRegion, ProfileSeg};
    let fail = |m: String| round_failed(format!("the dimple over the filled hole could not be cut: {m}"));
    let w = end.w;
    let x = if w.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
    let x = (x - w * x.dot(w)).normalize();
    let frame = Frame { o: end.c, x, y: w, z: x.cross(w) };
    let v = Vec2::new;
    let q = (d * d - r * r).max(0.0).sqrt();
    let top = d + 0.5 * d;
    let centre = v(r, 0.0);
    let tag = |s: &str| format!("D{k}{s}");
    let segs = match end.floor.map(|l| d - l).filter(|&zf| zf > q + 1e-9 * d) {
        // the floor moved up by d cuts the tube off: a flat bottom out to rho1, then the tube up to the grown top
        Some(zf) if zf < d => {
            let rho1 = r - (d * d - zf * zf).sqrt();
            vec![
                ProfileSeg::line(&tag("f"), v(0.0, zf), v(rho1, zf)),
                ProfileSeg::arc(&tag("t"), centre, v(r, d), v(rho1, zf)).reversed(),
                ProfileSeg::line(&tag("w"), v(r, d), v(r, top)),
                ProfileSeg::line(&tag("c"), v(r, top), v(0.0, top)),
                ProfileSeg::line(&tag("a"), v(0.0, top), v(0.0, zf)),
            ]
        }
        // the floor's offset is level with the grown top or above it: no dimple
        Some(_) => return Ok(out.clone()),
        None => vec![
            ProfileSeg::arc(&tag("t"), centre, v(r, d), v(0.0, q)).reversed(),
            ProfileSeg::line(&tag("w"), v(r, d), v(r, top)),
            ProfileSeg::line(&tag("c"), v(r, top), v(0.0, top)),
            ProfileSeg::line(&tag("a"), v(0.0, top), v(0.0, q)),
        ],
    };
    let prof = Profile::new(frame, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]);
    let tool = ck_topo::make::revolve::revolve(id, &prof, end.c, w, 0.0, std::f64::consts::TAU).map_err(fail)?;
    let o = ck_ops::boolean::boolean(out, &tool, ck_ops::boolean::Op::Cut, super::TOL).map_err(|e| fail(e.to_string()))?;
    if o.mismatch.is_some() || o.no_effect {
        return Err(fail("the cut did not remove the dimple".into()));
    }
    Ok(o.body)
}

/// A free-form face of `b` that closes to a point (an ellipsoid's pole, a revolved spline's tip).
fn freeform_pole(b: &Body) -> Option<String> {
    use ck_geom::surface::Surface;
    b.face_ids()
        .find(|&f| matches!(b.face(f).surface, Surface::BSpline(_) | Surface::Revolution { .. }) && ck_ops::offset::pole_sides(&b.face(f).surface).iter().any(|&p| p))
        .map(|f| b.face_id_str(f))
}

fn build_on(body: &Body, d: f64, round: bool, id: &str) -> Result<Body, FeatureError> {
    if round && d > 0.0 {
        if let Some(face) = cone_apex(body) {
            return Err(round_failed(format!("the apex of cone face {face} is a point: its offset is a spherical cap about the apex, which is not built (only edges are rounded)")));
        }
    }
    let ids: Vec<_> = body.face_ids().collect();
    let sharp = super::move_face::move_faces(body, &ids, &vec![d; ids.len()]).map_err(|e| match freeform_pole(body) {
        // (an ellipsoid, a sphere scaled unevenly, is such a face: its offset is no ellipsoid, and the fitted one does not close)
        Some(face) if e.code.starts_with("moveFace") => super::move_face::unsupported(format!(
            "{face} is a free-form surface that closes to a point (a pole, as on an ellipsoid): its offset is not a surface the kernel stores exactly and the fitted offset does not close at the pole, so it is not built ({})",
            e.params.iter().find(|(k, _)| k == "detail").and_then(|(_, v)| v.as_str()).unwrap_or(&e.code)
        )),
        _ => e,
    })?;
    if !round {
        return Ok(sharp);
    }
    let picks = corner_picks(&sharp, d > 0.0);
    if picks.is_empty() {
        return Ok(sharp);
    }
    let mut br = Brep::new();
    br.body = Some(sharp);
    // (the fillet's own search for a radius that builds is off: its answer would be replaced by offsetBodyRoundFailed below)
    super::max_size::without_blend_search(|| super::blends::fillet_picks(&mut br, id, &picks, d.abs())).map_err(|e| {
        if e.code.starts_with("blend") {
            round_failed(format!("{} ({})", e.describe(), "the corners of the offset could not be rounded"))
        } else {
            e
        }
    })?;
    let out = br.body.take().ok_or_else(|| round_failed("no body"))?;
    Ok(out)
}

/// The checks a rounded offset must pass before it is returned (see [`offset_body`]); public so the tests can show that it
/// refuses a body that is not the offset.
pub fn verify_all(body: &Body, out: &Body, d: f64, id: &str) -> Result<(), FeatureError> {
    verify_with(body, out, d, id, false)
}

/// [`verify_all`], the area checked against offsets built the same way (`turned`: from the half-section).
fn verify_with(body: &Body, out: &Body, d: f64, id: &str, turned: bool) -> Result<(), FeatureError> {
    let out_mesh = ck_tess::mesh::tessellate_memo(out).mesh;
    let out_open = ck_check::tessellation::check_mesh_why(out, &out_mesh.positions, &out_mesh.tri_face, &out_mesh.failed, &out_mesh.failed_why).len();
    let src_open = verify(body, out, d, &out_mesh, out_open == 0)?;
    area_check(body, out, d, true, id, turned)?;
    // a result whose display mesh has more open edges than the source's is refused
    if out_open > src_open {
        return Err(FeatureError::new("offsetBodyInexact").with("detail", Json::Str("the rounded result is not a closed solid (its faces do not meet along every edge)".into())));
    }
    Ok(())
}

/// Fast closed-mesh ray parity accelerator for [`verify`]. Used only when the display mesh is watertight
/// (zero open edges); any grazing/edge hit returns `None` and falls back to exact B-rep `Containment::classify_point`.
struct MeshParity {
    pos: Vec<Vec3>,
    tris: Vec<[u32; 3]>,
    bvh: ck_ops::bvh::Bvh,
    lo: Vec3,
    hi: Vec3,
    len: f64,
}

impl MeshParity {
    fn from_mesh(mesh: &ck_tess::mesh::Mesh) -> Option<Self> {
        if mesh.positions.len() < 9 {
            return None;
        }
        let pos: Vec<Vec3> = mesh
            .positions
            .chunks_exact(3)
            .map(|c| Vec3::new(c[0] as f64, c[1] as f64, c[2] as f64))
            .collect();
        let n_tris = pos.len() / 3;
        let tris: Vec<[u32; 3]> = (0..n_tris as u32).map(|i| [3 * i, 3 * i + 1, 3 * i + 2]).collect();
        let bvh = ck_ops::bvh::triangle_bvh(&pos, &tris);
        let (mut lo, mut hi) = (Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY), Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY));
        for &p in &pos {
            lo = lo.min(p);
            hi = hi.max(p);
        }
        let len = (hi - lo).len() * 2.0 + 1.0;
        Some(MeshParity { pos, tris, bvh, lo, hi, len })
    }

    fn classify(&self, q: Vec3) -> Option<bool> {
        if q.x < self.lo.x || q.x > self.hi.x || q.y < self.lo.y || q.y > self.hi.y || q.z < self.lo.z || q.z > self.hi.z {
            return Some(false);
        }
        let d = Vec3::new(0.5773502691896258, 0.5773502691896257, 0.577350269189626);
        let mut hits = 0u32;
        for (ti, _) in self.bvh.query_ray(q, d, 0.0, self.len) {
            let t = self.tris[ti];
            let (a, b, c) = (self.pos[t[0] as usize], self.pos[t[1] as usize], self.pos[t[2] as usize]);
            let e1 = b - a;
            let e2 = c - a;
            let p = d.cross(e2);
            let det = e1.dot(p);
            if det.abs() < 1e-12 {
                continue;
            }
            let inv = 1.0 / det;
            let s = q - a;
            let u = s.dot(p) * inv;
            if !(-1e-6..=1.0 + 1e-6).contains(&u) {
                continue;
            }
            let r = s.cross(e1);
            let v = d.dot(r) * inv;
            if v < -1e-6 || u + v > 1.0 + 1e-6 {
                continue;
            }
            let th = e2.dot(r) * inv;
            if th < -1e-6 {
                continue;
            }
            if th <= 1e-6 || u < 1e-5 || v < 1e-5 || u + v > 1.0 - 1e-5 {
                return None;
            }
            hits += 1;
        }
        Some(hits % 2 == 1)
    }
}

/// Sample points on a grid over `out`: each must be inside `out` exactly when it is within `|d|` of `src` (grown) or at least
/// `|d|` inside `src` (shrunk). A point near that boundary (a few percent of `d`) or on a surface is not judged. Refuses with
/// `offsetBodyInexact` when any sample disagrees: a rounded offset that is not the offset is never returned.
fn verify(src: &Body, out: &Body, d: f64, out_mesh: &ck_tess::mesh::Mesh, out_closed: bool) -> Result<usize, FeatureError> {
    use ck_ops::contain::{Containment, Loc};
    // the grid only catches errors larger than its step (at least |d| / 2): a cheap coarse check of the inside, where the
    // surface check below looks only at the boundary (a void or a lump left inside the result has no boundary point near
    // the source's offset surface that is wrong, but its samples are)
    let tol = super::TOL;
    surface_check(src, out_mesh, d)?;
    let (src_lo, src_hi) = src.bbox();
    let (lo, hi) = {
        let (a, b) = out.bbox();
        (Vec3::new(a.x.min(src_lo.x), a.y.min(src_lo.y), a.z.min(src_lo.z)), Vec3::new(b.x.max(src_hi.x), b.y.max(src_hi.y), b.z.max(src_hi.z)))
    };
    let ext = hi - lo;
    // about 3000 samples, no finer than d / 2
    let vol = (ext.x * ext.y * ext.z).max(1e-12);
    let step = (vol / 3000.0).cbrt().max(d.abs() / 2.0).max(ext.x.max(ext.y).max(ext.z) / 60.0);
    let n = |e: f64| ((e / step).ceil() as usize).max(1);
    let (nx, ny, nz) = (n(ext.x), n(ext.y), n(ext.z));
    let (cs, co) = (Containment::new(src, tol), Containment::new(out, tol));
    let src_tess = ck_tess::mesh::tessellate_memo(src).mesh;
    let src_open = ck_check::tessellation::check_mesh_why(src, &src_tess.positions, &src_tess.tri_face, &src_tess.failed, &src_tess.failed_why).len();
    let src_mesh = if src_open == 0 { MeshParity::from_mesh(&src_tess) } else { None };
    let out_mesh_parity = if out_closed { MeshParity::from_mesh(out_mesh) } else { None };
    let band = 0.03 * d.abs();
    let grow_pad = d.abs() + band + 1e-3 * ext.len();
    let mut bad = 0usize;
    let mut first: Option<Vec3> = None;
    for i in 0..=nx {
        for j in 0..=ny {
            for k in 0..=nz {
                // an irrational offset of the grid keeps samples off symmetry planes
                let q = Vec3::new(lo.x + ext.x * (i as f64 + 0.137) / (nx as f64 + 0.27), lo.y + ext.y * (j as f64 + 0.291) / (ny as f64 + 0.27), lo.z + ext.z * (k as f64 + 0.419) / (nz as f64 + 0.27));
                let in_src = match src_mesh.as_ref().and_then(|m| m.classify(q)) {
                    Some(v) => v,
                    None => match cs.classify_point(q, tol) {
                        Loc::On => continue,
                        l => l == Loc::In,
                    },
                };
                // is the sample expected inside the offset?
                let want = if d > 0.0 {
                    if in_src {
                        true
                    } else if q.x < src_lo.x - grow_pad || q.x > src_hi.x + grow_pad || q.y < src_lo.y - grow_pad || q.y > src_hi.y + grow_pad || q.z < src_lo.z - grow_pad || q.z > src_hi.z + grow_pad {
                        false
                    } else {
                        let Some((dist, _, _)) = cs.nearest(q) else { continue };
                        if (dist - d).abs() < band {
                            continue;
                        }
                        dist < d
                    }
                } else if !in_src {
                    false
                } else {
                    let Some((dist, _, _)) = cs.nearest(q) else { continue };
                    if (dist + d).abs() < band {
                        continue;
                    }
                    dist > -d
                };
                let got = match out_mesh_parity.as_ref().and_then(|m| m.classify(q)) {
                    Some(v) => v,
                    None => match co.classify_point(q, tol) {
                        Loc::On => continue,
                        l => l == Loc::In,
                    },
                };
                if got != want {
                    let in_src_ex = match cs.classify_point(q, tol) {
                        Loc::On => continue,
                        l => l == Loc::In,
                    };
                    let want_ex = if d > 0.0 {
                        if in_src_ex {
                            true
                        } else {
                            let Some((dist, _, _)) = cs.nearest(q) else { continue };
                            if (dist - d).abs() < band {
                                continue;
                            }
                            dist < d
                        }
                    } else if !in_src_ex {
                        false
                    } else {
                        let Some((dist, _, _)) = cs.nearest(q) else { continue };
                        if (dist + d).abs() < band {
                            continue;
                        }
                        dist > -d
                    };
                    let got_ex = match co.classify_point(q, tol) {
                        Loc::On => continue,
                        l => l == Loc::In,
                    };
                    if got_ex != want_ex {
                        bad += 1;
                        first.get_or_insert(q);
                    }
                }
            }
        }
    }
    if bad > 0 {
        let q = first.unwrap();
        return Err(FeatureError::new("offsetBodyInexact")
            .with("detail", Json::Str(format!("{bad} sample points disagree with the offset (first at {:.3}, {:.3}, {:.3}); the corners of this solid cannot be rounded exactly", q.x, q.y, q.z))));
    }
    Ok(src_open)
}

fn bad(field: &str, detail: String, hint: &str) -> FeatureError {
    FeatureError::new(codes::INVALID_VALUE).with("field", Json::Str(field.into())).with("detail", Json::Str(detail)).with("hint", Json::Str(hint.into()))
}

pub fn exec_offset_body(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let Some(body) = br.body.as_ref() else { return Err(crate::messages::no_body()) };
    // a missing (or misspelt) distance must not regenerate as a feature that does nothing
    if f.raw.get("distance").is_none() {
        return Err(bad("distance", "offsetBody has no distance".into(), "give a distance in mm: positive grows the solid, negative shrinks it"));
    }
    let d = state.num(f, "distance", f64::NAN)?;
    if !d.is_finite() {
        return Err(bad("distance", format!("distance {d} is not a finite number"), "give a distance in mm: positive grows the solid, negative shrinks it"));
    }
    if d == 0.0 {
        return Err(bad("distance", "a distance of 0 offsets nothing".into(), "give a positive distance to grow the solid or a negative one to shrink it"));
    }
    let round = match f.raw.get_str("corners").unwrap_or("round") {
        "round" => true,
        "sharp" => false,
        c => return Err(bad("corners", format!("unknown corners {c}"), "set corners to \"round\" or \"sharp\"")),
    };
    let out = offset_body(body, d, round, &f.id)?;
    br.body = Some(out);
    Ok(())
}

/// Every point of the boundary of an offset lies at exactly `|d|` from the source's boundary. Mesh vertices of `out` (up to 1500,
/// evenly strided) are measured against `src`: a face that runs on past where it should (the canal of a rim that was cut short, a
/// patch on the wrong surface) has points nearer than `|d|`. Refuses with `offsetBodyInexact`.
fn surface_check(src: &Body, mesh: &ck_tess::mesh::Mesh, d: f64) -> Result<(), FeatureError> {
    let n = mesh.positions.len() / 3;
    if n == 0 {
        return Ok(());
    }
    let cs = ck_ops::contain::Containment::new(src, super::TOL);
    let stride = (n / 1500).max(1);
    let (mut bad, mut worst, mut at) = (0usize, 0.0f64, Vec3::ZERO);
    for i in (0..n).step_by(stride) {
        let p = Vec3::new(mesh.positions[3 * i] as f64, mesh.positions[3 * i + 1] as f64, mesh.positions[3 * i + 2] as f64);
        let Some((dist, _, _)) = cs.nearest(p) else { continue };
        let err = (dist - d.abs()).abs();
        // relative to d, but never below what the kernel tolerance and the f32 mesh positions can resolve at this point
        // (a part far from the origin or a tiny d would otherwise be refused for rounding alone)
        let coord = p.x.abs().max(p.y.abs()).max(p.z.abs());
        let tol = (2e-3 * d.abs()).max(10.0 * super::TOL + 4.0 * f32::EPSILON as f64 * coord);
        if err > tol {
            bad += 1;
            if err > worst {
                (worst, at) = (err, p);
            }
        }
    }
    if bad > 0 {
        return Err(FeatureError::new("offsetBodyInexact").with(
            "detail",
            Json::Str(format!("{bad} points of the result are not {:.4} from the source (worst off by {worst:.4} near {:.3}, {:.3}, {:.3})", d.abs(), at.x, at.y, at.z)),
        ));
    }
    Ok(())
}

/// The diagonal of `b`'s bounding box.
fn body_scale(b: &Body) -> f64 {
    let (lo, hi) = b.bbox();
    (hi - lo).len()
}

/// The area of an offset is the derivative of its volume with the distance (Steiner: V(d) = V0 + A d + M d^2 + ..., so dV/dd = A at
/// the surface). The result's face area must equal the central difference of the volumes of the same offset built a few percent
/// either side of `d` (one-sided where the other side cannot be built), to 0.3 %. A face that overlaps its neighbour or is counted twice (volume and every sampled point still
/// right) breaks that. When a neighbouring distance cannot be built the check cannot be made and the result is refused.
fn area_check(src: &Body, out: &Body, d: f64, round: bool, id: &str, turned: bool) -> Result<(), FeatureError> {
    let exact = ck_topo::mass::surface_area(out);
    let body_vol = |b: &Body| {
        let faces: Vec<_> = b.face_ids().collect();
        ck_topo::mass::signed_volume(b, &faces)
    };
    let vol = |x: f64| build(src, x, round, id, turned).map(|b| body_vol(&b));
    let cannot = || FeatureError::new("offsetBodyInexact").with("detail", Json::Str("the offset at distances near this one cannot be built, so the area of the result cannot be checked".into()));
    let one_sided = |e: f64| -> Result<f64, FeatureError> {
        let v0 = body_vol(out);
        let (v1, v2) = (vol(d + e).map_err(|_| cannot())?, vol(d + 2.0 * e).map_err(|_| cannot())?);
        Ok((-3.0 * v0 + 4.0 * v1 - v2) / (2.0 * e))
    };
    let est = if turned || !closing_faces(src, d, round).is_empty() {
        // faces closed up at this distance (a round vanished, a hole filled): the volume's second derivative jumps where they
        // close, so the difference is taken on the far side only, where the same faces are closed
        // (a turned result is built exactly from its half-section, with no fitting noise, so its step is finer: the
        // second-order error of a 3 % step is past the tolerance where the section changes quickly, as a stub shrinking away)
        one_sided(if turned { 0.005 } else { 0.03 } * d)?
    } else {
        let (lo, hi) = (d * 0.97, d * 1.03);
        let (a, b) = if d > 0.0 { (lo, hi) } else { (hi, lo) };
        match (vol(a), vol(b)) {
            (Ok(va), Ok(vb)) => (vb - va) / (b - a),
            // one side cannot be built (a hole that closes just past `d`): the second-order one-sided difference on the side that
            // did build (`a` is the side toward zero)
            (Ok(_), Err(_)) => one_sided(-0.03 * d)?,
            (Err(_), Ok(_)) => one_sided(0.03 * d)?,
            _ => return Err(cannot()),
        }
    };
    if !(exact.is_finite() && est.is_finite()) || (exact - est).abs() > 3e-3 * exact.max(est) {
        return Err(FeatureError::new("offsetBodyInexact")
            .with("detail", Json::Str(format!("the area of the result ({exact:.4}) is not the rate its volume grows with the distance ({est:.4}): a face overlaps another"))));
    }
    Ok(())
}
