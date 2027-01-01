//! The analytic builder: one planar / cylindrical / conical edge blended by a swept tool (extruded or revolved
//! section) applied by boolean.

use super::BlendError;
use crate::boolean::classify::{point_in_face, Where};
use crate::boolean::Op;
use ck_geom::curve::Curve;
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::{Body, EdgeId, FaceId, FaceName, Role};
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use super::{apply::*, diag::*, ends::*, model::*, rounds::*};

thread_local! {
    static NO_FLOOR_CUT: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// Leave out the cut of a convex round at the floor its edge stands on at a slant (per thread; for the test that the
/// result check refuses the body that cut leaves wrong, never in the product).
#[doc(hidden)]
pub fn set_no_floor_cut(on: bool) {
    NO_FLOOR_CUT.with(|c| c.set(on));
}

thread_local! {
    /// Edges of the selection an arc's tool swept over besides its own (the other arcs of a seam-split arc),
    /// as (curve, range) on the body they were found in: they are blended, whatever an earlier tool did to their faces.
    pub(super) static SWEPT: std::cell::RefCell<Vec<(Curve, f64, f64)>> = const { std::cell::RefCell::new(Vec::new()) };
    /// The body the selection started from: a convex chamfer's contact point that an earlier tool of the same selection took
    /// out of its face (the corner where two chamfers meet) still lies on that face of the input.
    pub(super) static ORIGINAL: std::cell::RefCell<Option<Body>> = const { std::cell::RefCell::new(None) };
    /// Where the tools of the edges at a vertex blend (`corner::CylGeom`) end: short of the vertex, on the planes through the
    /// ball's centre.
    pub(super) static CORNER_TRIMS: std::cell::RefCell<Vec<CornerTrim>> = const { std::cell::RefCell::new(Vec::new()) };
    /// The attempt in progress built a plane-plane-cylinder corner (the validity gate then judges the geometry too).
    pub(super) static CYL_CORNER: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// The concave arc tool of this attempt reaches a little way into the material behind both its faces (retry of a tool
    /// whose overflow clip, a cylinder tangent to the wall the round leans on, found its face coincident with the wall's).
    static INTO_MATERIAL: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// Ids of the faces the blends of the build in progress ran off (a convex round or chamfer bigger than the face it rolls
    /// onto, see [`take_ran_off`]).
    static RAN_OFF: std::cell::RefCell<Vec<String>> = const { std::cell::RefCell::new(Vec::new()) };
    /// Ends of convex straight edges that end on a planar face, given as (end vertex, a point of that face's plane, its outward
    /// normal): the tool runs on past the vertex and is cut by that plane, so the round ends ON the face even where the face is
    /// not square to the edge (the corner round of a drafted pocket wall standing on its floor, `mixed.rs`). A square flush end
    /// there leaves the tool's cap a hair under the face, as a notch.
    pub(super) static CONVEX_END_ON_PLANE: std::cell::RefCell<Vec<(Vec3, Vec3, Vec3)>> = const { std::cell::RefCell::new(Vec::new()) };
    /// Set while the straight picks of a chain are built ahead of the arcs that go on from them (`mixed::staged_arcs`): a round
    /// that ends on an earlier round's spring line ends in the exact joint with the arc's round (`ends::spring_line_junction`),
    /// the circular section square to the edge, not in the plane through the spring line.
    pub(super) static SPRING_JUNCTION_EXACT: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// The faces the blends built since the last call ran off (and forgets them): a convex round or chamfer larger than the face
/// or wall it runs onto is built on the continued supports, and the face is used up or cut back. The feature layer clears it
/// before a build and reads it after the build succeeded, for the warning `blendRanOffFace`.
pub fn take_ran_off() -> Vec<String> {
    RAN_OFF.with(|r| std::mem::take(&mut *r.borrow_mut()))
}

/// A tool that ends `amount` short of the vertex `p`: a length along the line leaving it in direction `dir`, or the angle
/// (radians) of an arc (`arc`).
#[derive(Clone)]
pub(super) struct CornerTrim {
    pub p: Vec3,
    pub arc: bool,
    pub dir: Vec3,
    pub amount: f64,
    /// A planar corner's ball centre: the tool of the edge through `p` along `dir` ends on the plane through it square to
    /// the edge, wherever the edge's own end has got to after earlier tools (`amount` is unused).
    pub centre: Option<Vec3>,
}

/// Clears [`CORNER_TRIMS`] when the selection is done, whatever way it ends.
pub(super) struct TrimGuard;
impl Drop for TrimGuard {
    fn drop(&mut self) {
        CORNER_TRIMS.with(|t| t.borrow_mut().clear());
    }
}

/// Does the pick point `at` lie on an edge an earlier tool of this selection swept over ([`SWEPT`])?
pub(super) fn swept_pick(at: Vec3) -> bool {
    SWEPT.with(|w| w.borrow().iter().any(|(c, t0, t1)| crate::boolean::imprint::near_in_range(c, (*t0, *t1), at, 1e-6 * (1.0 + at.len()))))
}

pub(super) fn chamfer_only(spec: Spec) -> bool {
    matches!(spec, Spec::Chamfer(..))
}

/// One straight edge between two planar faces.
pub fn fillet_line_edge(b: &Body, e: EdgeId, faces: [FaceId; 2], r: f64, feature: &str, k: u32, tol: f64) -> Result<Body, BlendError> {
    blend_edge_hint(b, e, faces, Spec::Fillet(r, FilletProfile::Circular), feature, k, tol, false, &EndConditions::default()).map(|x| x.0)
}

/// A planar face the circle edge `e` stands on: the plane contains the circle, is normal to its axis, and the
/// face covers the edge's start point in its interior (a wall that only touches a plate along a line: the edge
/// is the foot of the wall, not a free rim). Not one of the edge's own faces.
pub(super) fn foot_plane(b: &Body, e: EdgeId, faces: [FaceId; 2], tol: f64) -> Option<FaceId> {
    let ed = b.edge(e);
    let (c, axis, rad) = ed.curve.circle_info()?;
    let axis = axis.normalize();
    let p0 = ed.curve.eval(ed.t0.min(ed.t1));
    b.face_ids().find(|&g| {
        if faces.contains(&g) {
            return false;
        }
        let Surface::Plane { frame } = &b.face(g).surface else { return false };
        // (the plane of the edge's own planar face again, e.g. the half of a boss's base that overhangs the plate it stands on:
        // that is not a plate the wall stands on, the round belongs between the wall and the edge's own face)
        let twin = faces.iter().any(|&f| matches!(&b.face(f).surface, Surface::Plane { frame: fr } if fr.z.cross(frame.z).len() < 1e-9 && (fr.o - frame.o).dot(frame.z).abs() <= 1e-7 * (1.0 + rad)));
        if twin {
            return false;
        }
        frame.z.cross(axis).len() < 1e-9
            && (p0 - frame.o).dot(frame.z).abs() <= 1e-7 * (1.0 + rad)
            && (c - p0).dot(frame.z).abs() <= 1e-7 * (1.0 + rad)
            && point_in_face(b, g, p0, tol) != Where::Out
    })
}

/// As [`fillet_line_edge`], also returning the touched-face order hint
/// (edge faces, then end faces).
///
/// A circular fillet on the foot of a wall that stands on a plane is the concave fillet between the wall and that
/// plane (tangent to both, adding material), not a round-over of the wall's own base edge: tried first with each of
/// the edge's faces in turn; the ordinary blend of the edge's two faces is the fallback.
pub(super) fn blend_edge_hint(
    b: &Body,
    e: EdgeId,
    faces: [FaceId; 2],
    spec: Spec,
    feature: &str,
    k: u32,
    tol: f64,
    ring: bool,
    junc: &EndConditions,
) -> Result<(Body, Vec<String>), BlendError> {
    if matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) {
        if let Some(plane) = foot_plane(b, e, faces, tol) {
            for cand in [faces[0], faces[1]] {
                if !matches!(b.face(cand).surface, Surface::Cone { .. } | Surface::Cylinder { .. }) {
                    continue;
                }
                match blend_edge_hint_inner(b, e, [cand, plane], spec, feature, k, tol, ring, junc) {
                    Ok(x) => {
                        if super::diag::on() {
                            eprintln!("foot blend on {} and {} ok", b.face_id_str(cand), b.face_id_str(plane));
                        }
                        return Ok(x);
                    }
                    Err(err) => dbg_fail(&format!("foot blend on {} and {} failed: {}", b.face_id_str(cand), b.face_id_str(plane), err.code)),
                }
            }
        }
    }
    blend_edge_hint_inner(b, e, faces, spec, feature, k, tol, ring, junc)
}

pub(super) fn blend_edge_hint_inner(
    b: &Body,
    e: EdgeId,
    faces: [FaceId; 2],
    spec: Spec,
    feature: &str,
    k: u32,
    tol: f64,
    ring: bool,
    junc: &EndConditions,
) -> Result<(Body, Vec<String>), BlendError> {
    let mark = RAN_OFF.with(|r| r.borrow().len());
    let first = blend_edge_hint_inner0(b, e, faces, spec, feature, k, tol, ring, junc);
    // (what a failed attempt ran off is not the build's)
    if first.is_err() {
        RAN_OFF.with(|r| r.borrow_mut().truncate(mark));
    }
    let first = first.map(|(mut out, hint)| {
        if RAN_OFF.with(|r| r.borrow().len()) > mark {
            name_surviving_legs(b, faces, feature, &mut out);
        }
        (out, hint)
    });
    // a concave arc tool whose overflow clip could not be assembled (the clip cylinder is tangent to the wall face the tool's
    // own face lies on): once more with the tool reaching into the material behind its faces, so that none of its faces is
    // coincident with the wall
    if first.as_ref().is_err_and(|x| x.code == "blendFailed" && x.detail.is_none()) && !INTO_MATERIAL.with(|c| c.get()) && matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) {
        INTO_MATERIAL.with(|c| c.set(true));
        let second = blend_edge_hint_inner0(b, e, faces, spec, feature, k, tol, ring, junc);
        INTO_MATERIAL.with(|c| c.set(false));
        if second.is_ok() {
            return second;
        }
    }
    first
}

/// A blend that ran off its face leaves a leg of its tool standing in the result: the continued wall below a pocket's floor, the
/// groove the chamfer cut round it. That face lies on the surface of the support face it continues, so it takes that face's name
/// (as the second piece, `~2`, when the face itself is still there) instead of the tool's scratch name `<feature>.S.l1`.
fn name_surviving_legs(b: &Body, faces: [FaceId; 2], feature: &str, out: &mut Body) {
    let same = |x: &Surface, y: &Surface| match (x, y) {
        (Surface::Plane { frame: f }, Surface::Plane { frame: g }) => f.z.cross(g.z).len() < 1e-9 && (g.o - f.o).dot(f.z).abs() < 1e-6 * (1.0 + g.o.len()),
        (Surface::Cylinder { frame: f, r: ra }, Surface::Cylinder { frame: g, r: rb }) => {
            f.z.cross(g.z).len() < 1e-9 && (ra - rb).abs() < 1e-9 * (1.0 + ra) && (g.o - f.o).cross(f.z).len() < 1e-6 * (1.0 + g.o.len())
        }
        _ => false,
    };
    let ids: Vec<_> = out.face_ids().collect();
    for f in ids {
        let n = out.face(f).name.clone();
        if n.feature != feature || !matches!(&n.role, Role::Side(s) if s.starts_with('l')) {
            continue;
        }
        if let Some(&sup) = faces.iter().find(|&&g| same(&out.face(f).surface, &b.face(g).surface)) {
            let mut nn = b.face(sup).name.clone();
            // (the wall itself used up by the blend: nothing to tell it from)
            let alive = out.face_ids().any(|x| x != f && out.face(x).name == nn);
            if alive && nn.region.is_none() {
                nn.region = Some(2);
            }
            out.faces[f.idx()].name = nn;
        }
    }
}

fn blend_edge_hint_inner0(
    b: &Body,
    e: EdgeId,
    faces: [FaceId; 2],
    spec: Spec,
    feature: &str,
    k: u32,
    tol: f64,
    ring: bool,
    junc: &EndConditions,
) -> Result<(Body, Vec<String>), BlendError> {
    let ed = b.edge(e).clone();
    let r = spec.size();
    let chamfer = matches!(spec, Spec::Chamfer(..));
    // `ext`: chamfer through curved geometry (a cylinder / lofted cone face,
    // a tangent edge, a spline edge that is a circle). The tool then reaches
    // OUT of the part past both legs, so no tool face is coincident with a
    // body face of a different surface type.
    let mut ext = false;
    // angle swept by a circle edge (from its start point, ccw about the axis)
    let mut sweep = 0.0f64;
    // a circle edge's first and last vertex along the swept arc (the chain's, see below)
    let mut arc_ends: Option<(ck_topo::body::VertexId, ck_topo::body::VertexId)> = None;
    // a convex arc chain's tool: the angles of the arcs at its first and last vertex (each end runs on as that arc's own tool did)
    let mut end_spans: Option<[f64; 2]> = None;
    // Geometry at the working point P0 (line: edge midpoint; circle: its
    // start vertex, which is also the faces' seam point).
    let (p0, p1, dir, n1, n2, circ): (Vec3, Vec3, Vec3, Vec3, Vec3, Option<(Vec3, Vec3)>) = match ed.curve {
        Curve::Line { .. } => {
            let p0 = b.vertex(ed.v0).p;
            let p1 = b.vertex(ed.v1).p;
            let dir = (p1 - p0) / p0.dist(p1);
            let pm = (p0 + p1) * 0.5;
            for f in faces {
                match &b.face(f).surface {
                    Surface::Plane { .. } => {}
                    Surface::Cylinder { frame, .. } if chamfer && frame.z.cross(dir).len() < 1e-9 => ext = true,
                    // a flank meeting a hub (super::torus_corner): exact section from `wall_section`
                    Surface::Cylinder { .. } if !chamfer && super::torus_corner::analytic_wall_edge(b, e) => {}
                    other => {
                        dbg_fail(&format!("line edge on {} face", other.kind()));
                        if chamfer && matches!(other, Surface::Screw { .. }) {
                            return Err(super::diag::unsupported_hint(
                                "a chamfer on an edge of a twisted extrude face: chamfers need planar faces (or a cylinder along its axis)",
                                "use a fillet, chamfer before the twist, or build the bevel with other features",
                            ));
                        }
                        let what = if chamfer { "chamfer" } else { "round" };
                        let kind = other.kind();
                        let hint = if chamfer && matches!(other, Surface::BSpline(_)) {
                            "a round of the same edge is built on free-form faces, a chamfer is not yet: use a round, or chamfer before the free-form face is made"
                        } else {
                            "a straight edge is blended between planar faces, or a plane and a cylinder along the edge: round or chamfer another edge, or change the faces beside this one"
                        };
                        return Err(super::diag::unsupported_hint(&format!("a {what} on this straight edge is not supported: one of its faces is a {kind} surface"), hint));
                    }
                }
            }
            let nrm = |f: FaceId| match &b.face(f).surface {
                Surface::Plane { .. } => b.planar_normal(f),
                sf => {
                    let (u, v) = sf.closest_param(pm);
                    b.outward_normal(f, u, v).normalize()
                }
            };
            (p0, p1, dir, nrm(faces[0]), nrm(faces[1]), None)
        }
        _ => {
            // circle between coaxial plane / cylinder / cone faces
            let (c, axis, rad, span) = match ed.curve.circle_info() {
                Some((c, axis, rad)) => (c, axis.normalize(), rad, (ed.t1 - ed.t0).abs()),
                None => match chamfer.then(|| fit_circle(&ed.curve, ed.t0.min(ed.t1), ed.t0.max(ed.t1))).flatten() {
                    Some(x) => {
                        ext = true;
                        x
                    }
                    None => {
                        dbg_fail(&format!("non-circle edge {}", ed.curve.kind()));
                        if chamfer && matches!(ed.curve, Curve::BSpline(_)) {
                            // an equal-distance chamfer of a smooth spline rim is built elsewhere (spline_rim.rs); the other forms say so
                            // (an equal-distance chamfer is the form the spline rim builder takes: when the request is that, the edge is
                            // refused for the reason the builder gave, not for the form of the chamfer)
                            if let (Spec::Chamfer(d, super::model::ChamferLeg::Dist(d2)), Some(why)) = (spec, super::dispatch::declined_reason(super::dispatch::BlendPath::SplineRim)) {
                                if (d - d2).abs() <= 1e-12 * d.abs().max(1.0) {
                                    return Err(super::diag::unsupported_hint(
                                        &format!("an equal-distance chamfer is not built on this free-form edge: the spline rim builder does not take it ({why})"),
                                        "chamfer only whole rims of an extruded smooth outline, or use a round, or chamfer before the free-form face is made",
                                    ));
                                }
                            }
                            let (detail, hint) = super::spline_rim::spec_not_supported(spec);
                            return Err(super::diag::unsupported_hint(&detail, &hint));
                        }
                        return Err(super::diag::unsupported_hint(
                            &format!("a {} on this {} edge is not supported: only straight and circular edges are blended this way", if chamfer { "chamfer" } else { "round" }, ed.curve.kind()),
                            "a round runs along free-form chains of edges; a chamfer needs a straight or circular edge",
                        ));
                    }
                },
            };
            sweep = if ring { std::f64::consts::TAU } else { span };
            let t_start = ed.t0.min(ed.t1);
            let mut p0 = ed.curve.eval(t_start);
            arc_ends = Some(if ed.t0 <= ed.t1 { (ed.v0, ed.v1) } else { (ed.v1, ed.v0) });
            // a concave arc that a seam of the face it lies on split in several edges (arc_chain_siblings, selected
            // with it) is one smooth edge: its tool is revolved over the whole chain, from the chain's first vertex
            // to its last, so no flush cap is left at the seam vertex for the next arc's tool to glue onto (with an end
            // that runs out through a side wall, that glue and the clip at the wall did not assemble). The other arcs
            // are then blended by this tool. A convex arc split so is one smooth edge too: one tool, one round face over
            // the chain where an arc each left two faces of one torus side by side (NIST FTC 10 Fillet1, a boss's rim
            // split at its cylinder's seam).
            if !ring && matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) {
                let sibs = super::chain::arc_chain_siblings(b, e);
                let (mut vs, mut ve) = arc_ends.unwrap();
                let (mut back, mut fwd) = (0.0, 0.0);
                let mut used = vec![e];
                let mut spans = [span, span];
                loop {
                    let before = used.len();
                    for &x in &sibs {
                        if used.contains(&x) {
                            continue;
                        }
                        let xe = b.edge(x);
                        let sp = (xe.t1 - xe.t0).abs();
                        let (a0, a1) = (xe.v0, xe.v1);
                        if a0 == ve || a1 == ve {
                            ve = if a0 == ve { a1 } else { a0 };
                            fwd += sp;
                            spans[1] = sp;
                            used.push(x);
                        } else if a0 == vs || a1 == vs {
                            vs = if a0 == vs { a1 } else { a0 };
                            back += sp;
                            spans[0] = sp;
                            used.push(x);
                        }
                    }
                    if used.len() == before {
                        break;
                    }
                }
                // (a convex chain keeps one tool per arc where its end is a corner of three picked edges whose arc is a pick,
                // the corner patch joins the rounds of the picks that meet there by name, and where its end meets another pick
                // at an angle, whose junction is built in the selection's order)
                let convex_arc = !concave_circle_edge(b, e, faces);
                let chained = back + fwd > 0.0 && span + back + fwd < std::f64::consts::TAU - 1e-9;
                let per_arc = chained && convex_arc && (convex_chain_at_corner(b, e, junc, tol) || convex_chain_meets_pick(b, e, junc, tol));
                if per_arc && super::diag::on() {
                    eprintln!("convex arc chain of {} edges: one tool per arc (a corner or a junction with another pick at an end)", used.len());
                }
                if chained && !per_arc {
                    let v = p0 - c;
                    let (s, k) = ((-back).sin(), (-back).cos());
                    p0 = c + v * k + axis.cross(v) * s + axis * (axis.dot(v) * (1.0 - k));
                    sweep = span + back + fwd;
                    arc_ends = Some((vs, ve));
                    if convex_arc {
                        end_spans = Some(spans);
                    }
                    SWEPT.with(|w| w.borrow_mut().extend(used.iter().skip(1).map(|&x| {
                        let xe = b.edge(x);
                        (xe.curve.clone(), xe.t0.min(xe.t1), xe.t0.max(xe.t1))
                    })));
                    if super::diag::on() {
                        eprintln!("arc chain of {} edges: one tool over {:.4} rad", used.len(), sweep);
                    }
                }
            }
            let mut spline_face = false;
            let mut coaxial = |f: FaceId| match &b.face(f).surface {
                Surface::Plane { frame } => frame.z.cross(axis).len() < 1e-9,
                Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => {
                    frame.z.cross(axis).len() < 1e-9 && (frame.o - c).cross(axis).len() < 1e-7 * (1.0 + rad)
                }
                // a ball whose centre is on the axis (a rod standing in a ball): a circular fillet's section is solved in the
                // meridian plane (`sphere_section`)
                Surface::Sphere { frame, .. } if chamfer || matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) => (frame.o - c).cross(axis).len() < 1e-7 * (1.0 + rad),
                Surface::BSpline(_) if chamfer => {
                    let ok = bspline_coaxial_cone(&b.face(f).surface, c, axis);
                    spline_face |= ok;
                    ok
                }
                _ => false,
            };
            if !coaxial(faces[0]) || !coaxial(faces[1]) || !(rad > 0.0) {
                dbg_fail(&format!("circle edge not coaxial: {} {}", b.face(faces[0]).surface.kind(), b.face(faces[1]).surface.kind()));
                return Err(super::diag::unsupported_hint(
                    &format!(
                        "a {} on this circular edge is not supported: its faces ({} and {}) are not planes or surfaces of revolution about the circle's own axis",
                        if chamfer { "chamfer" } else { "round" },
                        b.face(faces[0]).surface.kind(),
                        b.face(faces[1]).surface.kind()
                    ),
                    "a circular edge is blended between planes, cylinders, cones (and spheres for a round or a chamfer) that share its axis: pick another edge, or change the faces beside it",
                ));
            }
            ext |= spline_face;
            let nrm = |f: FaceId| {
                let (u, v) = b.face(f).surface.closest_param(p0);
                b.outward_normal(f, u, v).normalize()
            };
            // (the arc runs counter-clockwise about the axis from p0, the start of the chain)
            let d0 = ed.curve.tangent(t_start).normalize();
            let dir = if p0.dist(ed.curve.eval(t_start)) > 1e-12 {
                let tg = axis.cross(p0 - c).normalize();
                if d0.dot(axis.cross(ed.curve.eval(t_start) - c)) >= 0.0 { tg } else { -tg }
            } else {
                d0
            };
            (p0, p0, dir, nrm(faces[0]), nrm(faces[1]), Some((c, axis)))
        }
    };
    let len = p0.dist(p1);
    // `startOffset` counts from the end of the edge nearer the pick, `endOffset` from the other (here: `p0`'s end, `p1`'s end)
    let (s_start, s_end) = {
        let last = match circ {
            Some((c, axis)) => {
                let (v, al) = (p0 - c, sweep);
                c + v * al.cos() + axis.cross(v) * al.sin() + axis * (axis.dot(v) * (1.0 - al.cos()))
            }
            None => p1,
        };
        super::rounds::offsets_by_end(p0, last, super::rounds::BLEND_PICK.with(|c| c.get()))
    };
    let (has_start, has_end) = (s_start > 0.0, s_end > 0.0);
    if has_start || has_end {
        let o = super::rounds::blend_opts();
        let length = match circ {
            Some((c, _)) => sweep * (p0 - c).len(),
            None => len,
        };
        if !(length > 0.0) || s_start + s_end >= length - 10.0 * tol {
            let field = if o.start_offset.unwrap_or(0.0) >= length - 10.0 * tol { "startOffset" } else { "endOffset" };
            return Err(super::rounds::offset_error(
                field,
                format!(
                    "startOffset {} + endOffset {} leave nothing of the {:.6} mm long edge to blend",
                    o.start_offset.unwrap_or(0.0),
                    o.end_offset.unwrap_or(0.0),
                    length
                ),
                "the two offsets must add up to less than the length of the edge (a blend of at least a few tolerances remains)",
                Some(length),
            ));
        }
    }
    let c12 = n1.dot(n2);
    let tangent = (1.0 - c12).abs() < 1e-9;
    // turning angle of the edge; a CHORD fillet is the circular fillet whose
    // arc has that chord width
    let phi = c12.clamp(-1.0, 1.0).acos();
    let (spec, r) = match spec {
        Spec::Fillet(w, FilletProfile::Chord) if phi > 1e-9 && phi < std::f64::consts::PI - 1e-9 => {
            let rr = w / (2.0 * (0.5 * phi).sin());
            (Spec::Fillet(rr, FilletProfile::Circular), rr)
        }
        _ => (spec, r),
    };
    // `chamfer_legs_on_face`: the first leg belongs to the named face, whichever side of the pick it is on
    let swap_first = CHAMFER_FIRST.with(|c| {
        c.borrow().as_ref().is_some_and(|(name, flip)| {
            let base = |f: FaceId| {
                let mut n = b.face(f).name.clone();
                n.region = None;
                n
            };
            (base(faces[1]) == *name) ^ *flip
        })
    });
    // chamfer legs on the first / second face
    // a chamfer of a circular edge against a ball: the legs are chords of the ball and the angle meets it in a circle,
    // solved in the meridian plane (`sphere_chamfer_contacts`); the lengths here are placeholders
    let sph_ch = chamfer && circ.is_some() && faces.iter().any(|&f| matches!(b.face(f).surface, Surface::Sphere { .. }));
    let (mut ch1, mut ch2) = match spec {
        Spec::Chamfer(a, ChamferLeg::Dist(b)) => if swap_first { (b, a) } else { (a, b) },
        Spec::Chamfer(a, ChamferLeg::Angle(_) | ChamferLeg::AngleRev(_)) if sph_ch => (a, a),
        Spec::Chamfer(a, ChamferLeg::Angle(al) | ChamferLeg::AngleRev(al)) => {
            // triangle corner / first contact / second contact: law of sines with the interior angle
            let psi = std::f64::consts::PI - phi;
            let den = (al + psi).sin();
            if !(al > 0.0) {
                return Err(BlendError::code("invalidValue"));
            }
            if !(den > 1e-9) {
                return Err(BlendError::detail("blendSize", &format!("{}: no blend fits between the faces", FaceName::blend(feature, k).id())));
            }
            let x = a * al.sin() / den;
            if matches!(spec, Spec::Chamfer(_, ChamferLeg::AngleRev(_))) != swap_first {
                (x, a)
            } else {
                (a, x)
            }
        }
        _ => (r, r),
    };
    let r = r.max(ch1).max(ch2);
    // curvature-continuous profile: the contact points lie `g2d` from the edge
    let g2d = match spec {
        Spec::Fillet(_, FilletProfile::Curvature(sh)) => super::g2::tangent_distance(r, sh, phi).ok_or_else(|| BlendError::code("blendUnsupported"))?,
        _ => 0.0,
    };
    if (1.0 + c12).abs() < 1e-9 || (tangent && !(ext && circ.is_none())) {
        dbg_fail("tangent / folded faces");
        return Err(super::diag::unsupported_hint(
            "the two faces of this edge are tangent or folded onto each other, so there is no corner to blend",
            "an edge between tangent faces has nothing to round; pick the edge where the faces meet at an angle",
        ));
    }
    // convex iff the direction into F1 (left of its coedge about the
    // outward normal) points against n2
    let pm = if circ.is_some() { p0 } else { p0 + dir * (0.5 * (s_start + len - s_end)) };
    let co = b.edge_coedges(e).into_iter().find(|&c| b.coedge_face(c) == faces[0]).ok_or_else(|| BlendError::code("missingEdge"))?;
    let tdir = if b.coedge(co).rev { -dir } else { dir };
    let up = |f: FaceId, q: Vec3| -> Vec3 {
        // on-face point nearest `q` (planes are exact already)
        match &b.face(f).surface {
            Surface::Plane { .. } => q,
            sf => sf.closest_point(q).2,
        }
    };
    let (leg1, leg2) = (n1.cross(tdir).normalize(), -n2.cross(tdir).normalize());
    let convex = if tangent {
        // G1 edge: convex iff a curved face falls away from the shared
        // tangent plane on the leg side (the cut then removes a sliver)
        let away = |f: FaceId, n: Vec3, leg: Vec3| {
            let q = pm + leg * r;
            !matches!(b.face(f).surface, Surface::Plane { .. }) && (q - up(f, q)).dot(n) > 1e-12 * (1.0 + r)
        };
        let cv = away(faces[0], n1, leg1) || away(faces[1], n2, leg2);
        if !cv {
            dbg_fail("concave tangent edge");
            return Err(super::diag::unsupported_hint(
                "this edge joins two faces tangentially and is concave, so there is no corner to blend",
                "a tangent edge is only blended where a curved face falls away from the shared plane; pick another edge",
            ));
        }
        true
    } else {
        n1.cross(tdir).dot(n2) < 0.0
    };
    let sph_contacts = match circ {
        Some((c, axis)) if sph_ch => {
            let kind = match spec {
                Spec::Chamfer(a, ChamferLeg::Angle(al)) => ChamferAt::Angle { start: if swap_first { 1 } else { 0 }, a, al },
                Spec::Chamfer(a, ChamferLeg::AngleRev(al)) => ChamferAt::Angle { start: if swap_first { 0 } else { 1 }, a, al },
                _ => ChamferAt::Dist([ch1, ch2]),
            };
            match sphere_chamfer_contacts(b, faces, [leg1, leg2], p0, c, axis, kind) {
                Ok((ta0, tb0)) => {
                    ch1 = ta0.dist(p0);
                    ch2 = tb0.dist(p0);
                    Some((ta0, tb0))
                }
                Err((code, why, hint)) => {
                    dbg_fail(&format!("sphere chamfer: {why}"));
                    return Err(BlendError { code: code.into(), detail: Some(format!("{}: {why}", FaceName::blend(feature, k).id())), params: vec![("hint".into(), hint.into())] });
                }
            }
        }
        _ => None,
    };
    if super::diag::on() && sph_contacts.is_some() {
        eprintln!("ball chamfer: edge {:?}, contacts {:?} and {:?} (convex {convex})", p0, sph_contacts.map(|x| x.0), sph_contacts.map(|x| x.1));
    }
    // a contact that lands exactly on another circle edge of its face (a chamfer as long as the whole bore, ending on the bore's
    // far rim) takes that face away entirely: the tool would only touch the far rim along a line, which no boolean resolves
    if let (Some((ta0, tb0)), Some((c, axis))) = (sph_contacts, circ) {
        for (f, t) in [(faces[0], ta0), (faces[1], tb0)] {
            let hit = b.face_edges(f).into_iter().filter(|&x| x != e).any(|x| {
                let xe = b.edge(x);
                xe.curve.circle_info().is_some_and(|(c2, a2, _)| a2.normalize().cross(axis).len() < 1e-7 && (c2 - c).cross(axis).len() < 1e-6 * (1.0 + (c2 - c).len()))
                    && crate::boolean::imprint::near_in_range(&xe.curve, (xe.t0.min(xe.t1), xe.t0.max(xe.t1)), t, 10.0 * tol)
            });
            // (a leg as long as a bore, on the cylinder of a hole through the ball: the cone then runs from the bore's far rim and the
            // bore wall is gone; it builds with the tool's cone passing through that rim, the rim circle being the new edge)
            let whole_bore = convex && matches!(b.face(f).surface, Surface::Cylinder { .. });
            if hit && !whole_bore {
                return Err(BlendError {
                    code: "blendOverflow".into(),
                    detail: Some(format!(
                        "{}: the chamfer ends exactly on the far edge of {}, which would take that face away entirely",
                        FaceName::blend(feature, k).id(),
                        b.face_id_str(f)
                    )),
                    params: vec![("hint".into(), "use a slightly shorter distance, or remove the face's far edge first: a chamfer that consumes a whole face is not built".into())],
                });
            }
        }
        // a contact must lie on its own face: not on or past the axis (a chord longer than a cap's rim-to-apex chord ends on
        // the far side of the apex; a leg across a disc runs past its centre) and not past the face's far boundary (a
        // distance longer than the bore). Checked in the meridians of a few points of the picked edge, which borders both
        // faces all along (the contacts there are the same offsets from the edge, the faces being coaxial)
        let er = ((p0 - c) - axis * axis.dot(p0 - c)).normalize();
        let rad0 = (p0 - c).dot(er);
        let pe = b.edge(e);
        for (f, t) in [(faces[0], ta0), (faces[1], tb0)] {
            let (dr, dz) = ((t - p0).dot(er), (t - p0).dot(axis));
            // (a leg that ends exactly on the axis of a flat disc is the cone to the disc's centre, which the disc rule below
            // builds: the disc is taken away whole and the cone's apex is the centre. Past the axis, or on a curved face, refused)
            let to_centre = matches!(b.face(f).surface, Surface::Plane { .. }) && (rad0 + dr).abs() <= 1e-9 * rad0 + tol;
            if rad0 + dr <= 1e-6 * rad0 + 10.0 * tol && !to_centre {
                dbg_fail(&format!("ball chamfer contact on the axis: radius {}", rad0 + dr));
                return Err(BlendError {
                    code: "blendOverflow".into(),
                    detail: Some(format!(
                        "{}: the chamfer on {} reaches the axis of the edge or runs past it, so it would take that face away",
                        FaceName::blend(feature, k).id(),
                        b.face_id_str(f)
                    )),
                    params: vec![("hint".into(), "use a smaller distance: the chamfer must end on the face before the face reaches the axis".into())],
                });
            }
            let off_face = [0.1, 0.5, 0.9].into_iter().any(|s| {
                let q = pe.curve.eval(pe.t0 + (pe.t1 - pe.t0) * s);
                let qr = ((q - c) - axis * axis.dot(q - c)).normalize();
                point_in_face(b, f, q + qr * dr + axis * dz, 10.0 * tol) == Where::Out
            });
            if off_face {
                dbg_fail("ball chamfer contact off its face");
                return Err(BlendError {
                    code: "blendOverflow".into(),
                    detail: Some(format!(
                        "{}: the chamfer runs past the end of {}, the face beside its edge, and would take that face away",
                        FaceName::blend(feature, k).id(),
                        b.face_id_str(f)
                    )),
                    params: vec![("hint".into(), "use a smaller distance: the chamfer must end on the face beside the edge".into())],
                });
            }
        }
    }
    let r = if sph_contacts.is_some() { r.max(ch1).max(ch2) } else { r };
    // a chamfer leg across a flat disc face longer than the disc's radius runs past its axis: there is no face beyond it to
    // meet (the cone to the centre is the largest), so it is refused here instead of building a body whose rim leaves its surface
    if let (Some((c, _)), true) = (circ, chamfer && convex) {
        let rad = (p0 - c).len();
        for (f, leg, d) in [(faces[0], leg1, ch1), (faces[1], leg2, ch2)] {
            if matches!(b.face(f).surface, Surface::Plane { .. }) && leg.dot(c - p0) > 0.0 && d > rad * (1.0 + 1e-6) {
                dbg_fail(&format!("chamfer leg {d} on a disc of radius {rad}"));
                return Err(BlendError {
                    code: "blendOverflow".into(),
                    detail: Some(format!(
                        "{}: the chamfer is wider than the face beside its edge and would take that face away, but cannot meet the face beyond it",
                        FaceName::blend(feature, k).id()
                    )),
                    params: vec![("hint".into(), format!("the face is a disc of radius {rad:.6} mm: the largest distance on it is {rad:.6} mm, a cone to its centre"))],
                });
            }
        }
    }
    let s = if convex { -1.0 } else { 1.0 };
    // contact points on the two faces, the ball centre (fillet) and the
    // chamfer legs (in-face directions away from the edge: n x coedge dir)
    let off = if tangent { Vec3::ZERO } else { (n1 + n2) * (s * r / (1.0 + c12)) };
    let (ta, tb) = match spec {
        Spec::Fillet(_, FilletProfile::Curvature(_)) => (up(faces[0], pm + leg1 * g2d), up(faces[1], pm + leg2 * g2d)),
        Spec::Fillet(..) => (pm + off - n1 * (s * r), pm + off - n2 * (s * r)),
        Spec::Chamfer(..) => (up(faces[0], pm + leg1 * ch1), up(faces[1], pm + leg2 * ch2)),
    };
    let (ta, tb) = sph_contacts.unwrap_or((ta, tb));
    // a plane meeting a cylinder along the line: the ball centre is at r from the plane and R + r from the axis
    let (off, ta, tb) = if circ.is_none() && !chamfer && faces.iter().any(|&f| matches!(b.face(f).surface, Surface::Cylinder { .. })) {
        match super::torus_corner::wall_section(b, faces, pm, dir, r, convex) {
            Some((c, a, bb)) if (!convex || super::torus_corner::is_convex_wall_line(b, e) || super::torus_corner::is_convex_cyl_line(b, e)) && matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) => (c - pm, a, bb),
            _ => {
                dbg_fail("wall line: no exact section");
                return Err(super::diag::unsupported_hint(
                    "a round on this straight edge between a plane and a cylinder is not supported: no exact rolling-ball section is built for this layout",
                    "round the edge before the cylinder is joined, change the radius, or pick the cylinder's circular edge instead",
                ));
            }
        }
    } else {
        (off, ta, tb)
    };
    // a circle edge against a ball: the meridian section is a line (or a circle) against a circle, no longer a straight corner
    let (off, ta, tb) = match circ {
        Some((c, axis)) if !chamfer && faces.iter().any(|&f| matches!(b.face(f).surface, Surface::Sphere { .. })) => match sphere_section(b, faces, [n1, n2], p0, c, axis, r, convex) {
            Some((ctr, a, bb)) => (ctr - p0, a, bb),
            None => {
                dbg_fail("ball section: the rolling ball does not settle");
                return Err(super::diag::unsupported_hint(
                    "a round on this circular edge against a sphere is not supported: the rolling ball does not settle between the faces",
                    "try a smaller radius, or round the edge before the sphere is joined",
                ));
            }
        },
        _ => (off, ta, tb),
    };
    // (the run-on of a concave arc's tool past end `i` lies in the material: the tool's section inside the round's
    // corner, swept on past the vertex as far as the run-on goes, stays in the body; checked at a few angles)
    let runs_on_in_material = |i: usize| -> bool {
        let Some((c, axis)) = circ else { return false };
        let rad = (p0 - c).cross(axis).len();
        if !(rad > 0.0) || off.len() <= r {
            return false;
        }
        let mo = (r.max(sweep * rad * 0.05) + 1.0) / rad;
        let inner = p0 + off * (0.5 * (1.0 - r / off.len()));
        let rot = |p: Vec3, al: f64| {
            let v = p - c;
            c + v * al.cos() + axis.cross(v) * al.sin() + axis * (axis.dot(v) * (1.0 - al.cos()))
        };
        let solid = crate::contain::Containment::new(b, tol);
        [0.25, 0.5, 0.75, 1.0].iter().all(|&k| {
            let al = if i == 0 { -k * mo } else { sweep + k * mo };
            solid.classify_point(rot(inner, al), tol) != crate::contain::Loc::Out
        })
    };
    // (the face that ends the arc at `v` is one this feature's own tools left: the flat end of the neighbouring edge's
    // tool, built before this one. That is a junction of the selection, not a wall of the body: the arc ends there as
    // the junction says, it does not run on behind it)
    let ends_on_own_tool = |v: ck_topo::body::VertexId| -> bool {
        b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v).flat_map(|x| b.edge_faces(x)).any(|f| !faces.contains(&f) && b.face(f).name.feature == feature)
    };
    // a concave arc that runs into a planar wall which is not radial (its plane does not contain the axis, e.g. the
    // side of a bar a boss joins at an angle): the swept tool runs on past that end and is clipped by the wall's
    // plane, so the blend ends on the wall instead of stopping short of it
    let mut circ_clips: Vec<(Vec3, Vec3)> = vec![];
    let mut circ_oblique = [false; 2];
    let mut circ_surface_clips: Vec<(FaceId, OverflowClip)> = vec![];
    if !convex && sweep > 0.0 && sweep < std::f64::consts::TAU - 1e-9 {
        if let (Some((c, axis)), Some((vs, ve))) = (circ, arc_ends) {
            let ccw = |v: ck_topo::body::VertexId| axis.cross(b.vertex(v).p - c).normalize();
            for (i, (v, out)) in [(vs, -ccw(vs)), (ve, ccw(ve))].into_iter().enumerate() {
                if let Some((pv, n)) = oblique_end_plane(b, v, &faces, out) {
                    // (both ends on one plane, a pocket breaking out through a wall: one clip; a second one on the
                    // same plane would cut the tool along its own clip face)
                    let same = circ_clips.iter().any(|&(q, m)| (m + n).len() < 1e-9 && (pv - q).dot(n).abs() < 1e-9 * (1.0 + r));
                    if !same {
                        circ_clips.push((pv, -n));
                    }
                    circ_oblique[i] = true;
                } else if let Some((g, clip)) = matches!(spec, Spec::Fillet(_, FilletProfile::Circular)).then(|| oblique_end_surface(b, v, &faces, out, b.bbox())).flatten() {
                    if !circ_surface_clips.iter().any(|x: &(FaceId, OverflowClip)| x.0 == g) {
                        circ_surface_clips.push((g, clip));
                    }
                    circ_oblique[i] = true;
                } else if matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) && !ends_on_own_tool(v) && concave_reflex_end(b, v, &faces, out) && runs_on_in_material(i) {
                    // a concave arc that runs into a wall leaning over it (the sharp tip of a lens-shaped pocket, where
                    // the other arc's wall closes the pocket): past the vertex the tool lies in the material behind that
                    // wall, where the union adds nothing, so it runs on and the wall trims the round
                    circ_oblique[i] = true;
                }
            }
        }
    }
    // which end of the edge meets a curved face or an oblique wall (named in the hint of a refusal)
    let cyl_end = |v, od| convex && circ.is_none() && end_cylinder_solid(b, v, od, &faces, (Vec3::ZERO, Vec3::ZERO)).is_some();
    let ends_curved = if circ.is_some() { circ_oblique } else { [cyl_end(ed.v0, -dir), cyl_end(ed.v1, dir)] };
    let curved_end = match ends_curved {
        [true, true] => Some("both"),
        [true, false] => Some("start"),
        [false, true] => Some("end"),
        _ => None,
    };
    // contact (spring) lines must stay on their faces
    let name = FaceName::blend(feature, k);
    // (a contact point that runs along an end face which is perpendicular to the
    // edge up to the data precision -- sketch coordinates carry 4 decimals, so an
    // "exactly radial" end line of a clip is off by 1e-5 -- lies on that face's
    // boundary line within `ptol`, not outside the face)
    let ptol = (10.0 * tol).max(2e-5 * (b.bbox().1 - b.bbox().0).len()).min(0.25 * r);
    // (a section whose start end is clipped by an oblique wall is checked half way along the arc: its contact on the
    // face the wall bounds leaves that face through the wall by design)
    // (likewise a convex arc whose start vertex is where it breaks out through an end face it crosses obliquely, a
    // round pocket cut through the side of a plate: the contact on the face the end face bounds lies past the end face,
    // outside the body, and the end face trims the round there; the tool runs on past both ends and the cut trims it)
    let breaks_out = convex && !chamfer && sweep > 0.0 && sweep < std::f64::consts::TAU - 1e-9 && circ.is_some() && {
        let v = arc_ends.map_or(ed.v0, |x| x.0);
        let pv = b.vertex(v).p;
        let mut ends: Vec<FaceId> = vec![];
        for x in b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v) {
            for f in b.edge_faces(x) {
                if !faces.contains(&f) && !ends.contains(&f) {
                    ends.push(f);
                }
            }
        }
        let past_end = |t: Vec3| {
            ends.iter().any(|&g| {
                let (u, w) = b.face(g).surface.closest_param(pv);
                (t - pv).dot(b.outward_normal(g, u, w).normalize()) > 1e-9 * (1.0 + r)
            })
        };
        // (or the face goes on tangentially into the end face there, a flat ring into a corner round: the round ends
        // flush at that vertex, see `g1_end`)
        !ends.is_empty() && [(faces[0], ta), (faces[1], tb)].iter().any(|&(f, t)| point_in_face(b, f, t, tol) == Where::Out && (past_end(t) || g1_end(b, v, &faces).is_some_and(|x| x == f)))
    };
    let rot = |p: Vec3| -> Vec3 {
        match circ {
            Some((c, axis)) if has_start || has_end => {
                let rad = (p0 - c).len().max(1e-12);
                let a0 = s_start / rad;
                let a1 = sweep - s_end / rad;
                let (v, al) = (p - c, 0.5 * (a0 + a1));
                c + v * al.cos() + axis.cross(v) * al.sin() + axis * (axis.dot(v) * (1.0 - al.cos()))
            }
            Some((c, axis)) if circ_oblique[0] || breaks_out => {
                let (v, al) = (p - c, 0.5 * sweep);
                c + v * al.cos() + axis.cross(v) * al.sin() + axis * (axis.dot(v) * (1.0 - al.cos()))
            }
            _ => p,
        }
    };
    let (pm_c, ta_c, tb_c) = (rot(pm), rot(ta), rot(tb));
    // a concave fillet whose contact runs off a narrow face over its convex far edge: trimmed by the next face continued
    let mut overflow: Vec<OverflowClip> = vec![];
    // (the section at the far end of a swept arc too, in the retry that reaches into the material: its contact may leave the face
    // there as well, over the same kind of edge)
    let mut sections = vec![(pm_c, [(faces[0], ta_c), (faces[1], tb_c)])];
    // the middle of the stretch of a straight edge's contact line (through `t`) between the faces the edge ends on, where those
    // lean from square or are round walls
    let slid = |t: Vec3| -> Option<Vec3> {
        let end = |v: ck_topo::body::VertexId, od: Vec3| -> Option<f64> {
            let pv = b.vertex(v).p;
            if let Some((_, ns)) = super::ends::oblique_end_planes(b, v, &faces, od) {
                let [n] = ns[..] else { return None };
                return Some((pv - t).dot(n) / dir.dot(n));
            }
            let (g, _) = oblique_end_surface(b, v, &faces, od, b.bbox())?;
            let w = (t - pv).reject(dir);
            Some((pv + w - t).dot(dir) + od.dot(dir) * super::ends::line_to_surface(b, v, g, od, w)?)
        };
        let (s0, s1) = (end(ed.v0, -dir)?, end(ed.v1, dir)?);
        (s1 > s0 + 1e-9).then(|| t + dir * (0.5 * (s0 + s1)))
    };
    if let (Some((c, axis)), true) = (circ, INTO_MATERIAL.with(|c| c.get()) && !convex && sweep > 0.0 && sweep < std::f64::consts::TAU - 1e-9) {
        let turn = |p: Vec3| {
            let (v, al) = (p - c, sweep);
            c + v * al.cos() + axis.cross(v) * al.sin() + axis * (axis.dot(v) * (1.0 - al.cos()))
        };
        sections.push((turn(pm), [(faces[0], turn(ta)), (faces[1], turn(tb))]));
    }
    for (pm_s, fts) in sections {
    for (f, t) in fts {
        let on_boundary = || {
            b.face_edges(f).into_iter().any(|e2| {
                let x = b.edge(e2);
                crate::boolean::imprint::near_in_range(&x.curve, (x.t0, x.t1), t, ptol)
            })
        };
        if point_in_face(b, f, t, tol) == Where::Out && !on_boundary() {
            // (a straight edge across a leaning sheet, the corner of a window cut in it: the contact runs between the same two
            // leaning end faces as the edge, but further along, and the point level with the edge's middle may lie past its end)
            if circ.is_none() && slid(t).is_some_and(|q| point_in_face(b, f, q, tol) == Where::In) {
                continue;
            }
            if convex && chamfer && ORIGINAL.with(|o| o.borrow().as_ref().is_some_and(|ob| ob.find_face(&b.face_id_str(f)).is_some_and(|fo| point_in_face(ob, fo, t, tol) != Where::Out))) {
                continue;
            }
            if !convex && !tangent && matches!(spec, Spec::Fillet(_, FilletProfile::Circular) | Spec::Chamfer(..)) {
                if let Some(c) = overflow_clip(b, f, e, pm_s, t, b.bbox(), &junc.sel_pts, chamfer, tol) {
                    if super::diag::on() {
                        eprintln!("{}: contact leaves {} past its far edge; trimmed by the next face continued", name.id(), b.face_id_str(f));
                    }
                    for c in c {
                        // (the same plane twice would cut the tool along its own clip face)
                        let again = matches!(&c, OverflowClip::Half(o, n) if overflow.iter().any(|x| matches!(x, OverflowClip::Half(o2, n2) if (*n - *n2).len() < 1e-9 && (*o - *o2).dot(*n).abs() < 1e-9 * (1.0 + r))));
                        if !again {
                            overflow.push(c);
                        }
                    }
                    continue;
                }
            }
            // a convex round or chamfer that runs past the face it rolls onto, over a convex far edge, while its other contact
            // stays on its own face: the wedge on the continued supports cut from the body is the removed region
            let cliff = if convex && !matches!(spec, Spec::Fillet(_, FilletProfile::Curvature(_))) && fts.iter().any(|&(f2, t2)| f2 != f && point_in_face(b, f2, t2, tol) != Where::Out) {
                super::ends::leaves_over_convex_edge(b, f, e, pm_s, t, b.bbox(), tol)
            } else {
                None
            };
            // a round or chamfer on a whole rim circle of a tube's flat end (an annulus between two rim circles: the end of a
            // pipe's wall) that runs off that end over its other rim: the blend goes through the end into the far side of the
            // wall all the way round, and the end is used up. Refused as an overflow, so that the size search offers the largest
            // size that stays on the end (as for the tilted end's ellipse rim, `freeform::ran_over_ellipse_rim`). A rim round
            // that runs off a curved wall (a disc's rim past its thickness, a hole's rim past the plate) is still built
            let whole = |x: EdgeId| {
                let xd = b.edge(x);
                xd.v0 == xd.v1 && xd.curve.circle_info().is_some() && (xd.t1 - xd.t0).abs() >= std::f64::consts::TAU - 1e-9
            };
            // (the end: a flat face bounded by circles about the pick's axis only, the far one among them)
            let tube_end = |far: EdgeId| {
                let Some((c, axis)) = circ else { return false };
                let coaxial = |x: EdgeId| b.edge(x).curve.circle_info().is_some_and(|(c2, a2, _)| a2.normalize().cross(axis).len() < 1e-7 && (c2 - c).cross(axis).len() < 1e-6 * (1.0 + (c2 - c).len()));
                matches!(b.face(f).surface, Surface::Plane { .. }) && (ring || whole(e)) && coaxial(far) && b.face_edges(f).into_iter().all(coaxial)
            };
            if let Some((true, far)) = cliff.filter(|&(_, far)| tube_end(far)) {
                dbg_fail(&format!("{}: the rim's blend runs off the flat end {} over its other rim {:?}", name.id(), b.face_id_str(f), far));
                let mut err = BlendError::detail(
                    "blendOverflow",
                    &format!("{}: the blend of the whole rim is wider than the flat end {} beside it, and runs over that end's other edge all the way round", name.id(), b.face_id_str(f)),
                );
                err.params.push(("hint".into(), "use a smaller size: the blend must stay on the faces beside the edge".into()));
                return Err(err);
            }
            if cliff.is_some() {
                if super::diag::on() {
                    eprintln!("{}: contact leaves {} over its far edge; the wedge on the continued supports is cut", name.id(), b.face_id_str(f));
                }
                RAN_OFF.with(|r| {
                    let id = b.face_id_str(f);
                    if !r.borrow().contains(&id) {
                        r.borrow_mut().push(id);
                    }
                });
                continue;
            }
            if let Spec::Fillet(_, FilletProfile::Curvature(sh)) = spec {
                // the largest radius whose contact points still lie on their faces
                let fits = |rr: f64| -> bool {
                    let Some(d) = super::g2::tangent_distance(rr, sh, phi) else { return false };
                    [(faces[0], leg1), (faces[1], leg2)].iter().all(|&(f, leg)| point_in_face(b, f, up(f, pm + leg * d), tol) != Where::Out)
                };
                let (mut lo, mut hi) = (0.0, r);
                for _ in 0..40 {
                    let mid = 0.5 * (lo + hi);
                    if fits(mid) {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                let mut e = BlendError::detail("blendG2TooLargeMax", &format!("{}: spring ends out of order", name.id()));
                e.params = vec![("max".into(), format!("{lo:.2}")), ("shape".into(), format!("{sh}"))];
                return Err(e);
            }
            dbg_fail(&format!("spring leaves face {} at {:?} (edge {:?} t=({:.4},{:.4}) corev {}, p0 {:?}, dir {:?}, leg1 {:?} leg2 {:?}, circ {})", b.face_id_str(f), t, e, ed.t0, ed.t1, b.coedge(co).rev, p0, dir, leg1, leg2, circ.is_some()));
            // the largest size whose contact points (linear in the size about the section's edge point) still lie on
            // their faces, and where along the edge the failing section is
            let fits = |rr: f64| -> bool {
                [(faces[0], ta_c), (faces[1], tb_c)].iter().all(|&(f, t)| {
                    let q = up(f, pm_c + (t - pm_c) * (rr / r));
                    point_in_face(b, f, q, tol) != Where::Out
                })
            };
            let mut err = BlendError::detail("blendOverflow", &format!("{}: spring leaves its face away from its edges", name.id()));
            // the contact runs off `f` over the edge it shares with a round an earlier feature made (a concave round on a
            // plate's top, running on up to the round a vertical edge of that plate got): the ball would have to roll on
            // over that round, which is not a plane or a cylinder this builder continues
            let near_round = b
                .face_edges(f)
                .into_iter()
                .filter(|&x| x != e)
                .filter_map(|x| {
                    let other = b.edge_faces(x).into_iter().find(|&h| h != f && !faces.contains(&h))?;
                    let xe = b.edge(x);
                    let d = crate::boolean::imprint::dist_in_range(&xe.curve, (xe.t0.min(xe.t1), xe.t0.max(xe.t1)), t).1;
                    Some((other, d))
                })
                .filter(|&(h, _)| matches!(b.face(h).name.role, Role::Blend(_)) && b.face(h).name.feature != feature)
                .min_by(|x, y| x.1.total_cmp(&y.1));
            if let Some((h, _)) = near_round.filter(|&(_, d)| d <= 1.5 * r) {
                err = BlendError::detail(
                    "blendOverflow",
                    &format!(
                        "{}: the round's contact leaves {} where that face ends on {}, a round of an earlier feature: the ball would have to roll on over that round, which is not a plane or cylinder it can be continued across",
                        name.id(),
                        b.face_id_str(f),
                        b.face_id_str(h)
                    ),
                );
                err.params.push((
                    "hint".into(),
                    "do this round before the earlier round, or leave the edge where the two rounds meet out of one of them (a corner of two rounds is not built)".into(),
                ));
            }
            if curved_end.is_some() && r > 0.0 && fits(r * 1e-3) {
                let (mut lo, mut hi) = (r * 1e-3, r);
                for _ in 0..40 {
                    let mid = 0.5 * (lo + hi);
                    if fits(mid) {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                err.params.push(("max".into(), format!("{:.4}", lo * 0.999)));
            }
            if let Some(end) = curved_end {
                err.params.push(("curvedEnd".into(), end.into()));
            }
            return Err(err);
        }
    }
    }
    // tool profile in the plane perpendicular to dir through p0 - dir*margin
    // (line) or in the meridian plane through P0 (circle: revolved about the
    // axis). convex: the tool pierces the end faces (the cut trims it);
    // concave: GUESS end faces perpendicular to the edge, the tool ends
    // flush with them
    let margin = if convex && circ.is_none() { r.max(len * 0.05) + 1.0 } else { 0.0 };
    // concave: an end at a junction vertex runs on past the shortened edge end
    // to just inside the wall behind the original vertex
    let (mut m0, mut m1) = (margin, margin);
    let mut kink_clips: Vec<(Vec3, Vec3)> = vec![];
    // (end, run-on, clip plane) of an end run on to a leaning end face, see below
    let mut lean_clips: Vec<(usize, f64, Vec3, Vec3)> = vec![];
    if convex && circ.is_none() && !chamfer {
        // the tool pierces an end only if the body ends there; an end face that
        // leans toward the material (the edge runs into a reflex corner, e.g. a
        // pocket rim edge into the pocket wall) bounds the tool flush
        let flush_end = |v: ck_topo::body::VertexId, out: Vec3| -> bool {
            let mut ends: Vec<FaceId> = vec![];
            for x in b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v) {
                for f in b.edge_faces(x) {
                    if !faces.contains(&f) && !ends.contains(&f) {
                        ends.push(f);
                    }
                }
            }
            (ends.len() == 1 && matches!(b.face(ends[0]).surface, Surface::Plane { .. }) && b.planar_normal(ends[0]).dot(out) < -1e-9)
                // (or the round wall of a hole that leans over the end: the chord of a D-shaped hole into its arc)
                || hole_wall_reflex_end(b, v, &faces, out)
        };
        let near = |q: Vec3, p: Vec3, o: Vec3| (q - p).cross(dir).len() <= 1e-6 && q.dist(p) < q.dist(o);
        // the edge goes on past the vertex as a smooth (G1) edge of the same
        // line: nothing there to round, so the tool stops at the vertex
        // (e.g. a slot cut through a rounded end leaves the rim edge between
        // the slot walls, continued by the tangent rim of the round)
        let smooth_run_on = |v: ck_topo::body::VertexId, out: Vec3| -> bool {
            let pv = b.vertex(v).p;
            b.edge_ids().filter(|&x| x != e && (b.edge(x).v0 == v || b.edge(x).v1 == v)).any(|x| {
                let ex = b.edge(x);
                let away = if ex.v0 == v { ex.curve.tangent(ex.t0) } else { -ex.curve.tangent(ex.t1) };
                if away.len() < 1e-12 || away.normalize().cross(out).len() > 1e-6 || away.normalize().dot(out) < 0.5 {
                    return false;
                }
                let fs = b.edge_faces(x);
                if fs.len() != 2 {
                    return false;
                }
                let nrm = |f: FaceId| {
                    let (u, w) = b.face(f).surface.closest_param(pv);
                    b.outward_normal(f, u, w).normalize()
                };
                (1.0 - nrm(fs[0]).dot(nrm(fs[1]))).abs() < 1e-9
            })
        };
        if flush_end(ed.v0, -dir) || smooth_run_on(ed.v0, -dir) || junc.flush.iter().any(|&q| near(q, p0, p1)) {
            m0 = 0.0;
        }
        if flush_end(ed.v1, dir) || smooth_run_on(ed.v1, dir) || junc.flush.iter().any(|&q| near(q, p1, p0)) {
            m1 = 0.0;
        }
        // an end on a floor the edge stands on at a slant (a drafted boss's corner edge on the plate it stands on): the
        // body goes on past that floor's plane, so a tool stopped flush at the vertex, square to the edge, dug its tilted
        // cap into the floor on one side (0.156 deep for a 3 degree draft at r 3) and stood short of it on the other. The
        // tool runs on until the plane has cut all of its section and is cut by the floor's plane, keeping the edge's side
        for (v, pe, od, which, other) in [(ed.v0, p0, -dir, 0usize, p1), (ed.v1, p1, dir, 1usize, p0)] {
            // (`junc.flush` holds such a vertex for the same reason, the one planar end face facing back along the edge; a
            // vertex where picks meet, which it also holds, is left flush by the filter on `junc.shared` below)
            if (if which == 0 { m0 } else { m1 }) != 0.0 || !flush_end(v, od) || smooth_run_on(v, od) || other.dist(pe) == 0.0 || NO_FLOOR_CUT.with(|c| c.get()) {
                continue;
            }
            if b.vertex(v).p.dist(pe) > 1e-6 * (1.0 + pe.len()) {
                continue;
            }
            // (a foot: every other edge at the vertex is concave, the edge's two faces meeting the floor, so the floor's
            // material lies past its plane all round. The rim of a pocket's corner, the other wall's top edge convex, is not
            // one: run on to that wall's plane, the round went 1.73 r past its edge at a 120 degree pocket corner)
            let foot = b.edge_ids().filter(|&x| x != e && !b.edge_coedges(x).is_empty() && (b.edge(x).v0 == v || b.edge(x).v1 == v)).all(|x| super::validity::edge_info(b, x).is_some_and(|i| !i.convex && i.alpha > 1e-3));
            if !foot {
                continue;
            }
            let Some((pv, n)) = super::ends::oblique_floor_plane(b, v, &faces, od).filter(|(pv, _)| !junc.shared.iter().any(|q| q.dist(*pv) < 1e-6 * (1.0 + pv.len()))) else { continue };
            let on = od.dot(n);
            let reach = [Vec3::ZERO, ta - pm, tb - pm].iter().map(|w| ((pv - pe) - *w).dot(n) / on).fold(0.0f64, f64::max);
            let m = margin.max(reach + 0.05 * r);
            if super::diag::on() {
                eprintln!("{}: the edge stands on the floor at {pv:?} at a slant: the tool runs on {m:.6} and is cut at the floor's plane", name.id());
            }
            if which == 0 { m0 = m } else { m1 = m }
            kink_clips.push((pv, n));
        }
        // an end on a face it stands on at a slant (CONVEX_END_ON_PLANE): run on, cut by the face's plane
        CONVEX_END_ON_PLANE.with(|c| {
            for &(v, o, n) in c.borrow().iter() {
                for (pe, which) in [(p0, 0usize), (p1, 1usize)] {
                    if v.dist(pe) <= 1e-6 * (1.0 + pe.len()) {
                        if which == 0 { m0 = margin } else { m1 = margin }
                        kink_clips.push((o, n));
                    }
                }
            }
        });
        // a kink end (`KINK_WAIST`): run on past the vertex far enough for the whole section to cross the waist plane there,
        // and keep this edge's side of it
        let waists = KINK_WAIST.with(|c| c.borrow().clone());
        for (pe, out, which) in [(p0, -dir, 0usize), (p1, dir, 1usize)] {
            if (if which == 0 { m0 } else { m1 }) != 0.0 {
                continue;
            }
            // (the end vertex as found before the feature: on this edge's line at this end, the edge running away from it)
            let other = if which == 0 { p1 } else { p0 };
            let Some(w) = waists.iter().find(|w| near(w.p, pe, other) && (w.away + out).len() < 1e-6) else { continue };
            let tilt = w.n.cross(out).len() / w.n.dot(out).abs();
            let m = 3.0 * r * tilt + 0.1 * r + (w.p - pe).dot(out).max(0.0);
            if which == 0 { m0 = m } else { m1 = m }
            kink_clips.push((w.p, w.n));
        }
        // an end face that leans from square (the body ends at one plane oblique to the edge): the tool runs on until that
        // plane has cut all of its section, `-(w . n) / (o . n)` past the vertex for the section's corner and contacts `w`
        // (`r tan(lean)` on a square edge: 17 mm for r 3 at 80 degrees). A run-on of `margin` (r + 1, or 5% of the edge) left
        // a notch standing in front of a far-leaning face. The tool is cut by the end plane itself: the round ends there, and
        // the run-on cannot take material the body has beyond that plane (a step that goes on past a short end face; a cut
        // a twentieth of the radius past the plane carved that deep into it, and the plain run-on of main carved up to r + 1).
        // At a corner of two rounds whose edges end on each other's walls, the second tool's run-on past the first's wall
        // met the first round there and its boolean kept material of the second round (2.18 mm3 at a 60 degree corner,
        // radii 2 and 2.001); ended at the plane it does not reach the first round's far side
        for (v, pe, od, which) in [(ed.v0, p0, -dir, 0usize), (ed.v1, p1, dir, 1usize)] {
            if (if which == 0 { m0 } else { m1 }) != margin || kink_clips.iter().any(|c| c.0.dist(pe) <= 1e-6 * (1.0 + pe.len())) {
                continue;
            }
            let Some((pv, n)) = super::ends::oblique_end_plane(b, v, &faces, od).or_else(|| original_end_plane(b, &faces, pe, dir, od)) else { continue };
            let on = od.dot(n);
            // (how far past this end the plane through `pv` has cut the section's corner and each contact)
            let reach = [Vec3::ZERO, ta - pm, tb - pm].iter().map(|w| ((pv - pe) - *w).dot(n) / on).fold(0.0f64, f64::max);
            let m = margin.max(reach + 0.05 * r);
            if super::diag::on() {
                eprintln!("{}: the end face at {pv:?} leans: the tool runs on {m:.6} (margin {margin:.6}) and is cut at the end plane", name.id());
            }
            if which == 0 { m0 = m } else { m1 = m }
            lean_clips.push((which, m, pv, -n));
        }
    } else if convex && circ.is_none() && !junc.flush.is_empty() {
        // chamfer: only the ends where a tangent chain goes on stop flush
        let near = |q: Vec3, p: Vec3, o: Vec3| (q - p).cross(dir).len() <= 1e-6 && q.dist(p) < q.dist(o);
        if junc.flush.iter().any(|&q| near(q, p0, p1)) {
            m0 = 0.0;
        }
        if junc.flush.iter().any(|&q| near(q, p1, p0)) {
            m1 = 0.0;
        }
    }
    // chamfer: an end face that leans away from square (the body ends at one plane oblique to the edge), as for the round
    // above: the tool runs on until that plane has cut all of its section and is cut by the plane. Stopped `margin` past the
    // vertex it left a notch in front of a face leaning 80 degrees (194.10 removed against 205.52 at d 3)
    if convex && circ.is_none() && chamfer {
        for (v, pe, od, which) in [(ed.v0, p0, -dir, 0usize), (ed.v1, p1, dir, 1usize)] {
            if (if which == 0 { m0 } else { m1 }) != margin || kink_clips.iter().any(|c| c.0.dist(pe) <= 1e-6 * (1.0 + pe.len())) {
                continue;
            }
            let Some((pv, n)) = super::ends::oblique_end_plane(b, v, &faces, od) else { continue };
            let on = od.dot(n);
            let reach = [Vec3::ZERO, ta - pm, tb - pm].iter().map(|w| ((pv - pe) - *w).dot(n) / on).fold(0.0f64, f64::max);
            let m = margin.max(reach + 0.05 * r);
            if super::diag::on() {
                eprintln!("{}: the chamfer's end face at {pv:?} leans: the tool runs on {m:.6} (margin {margin:.6}) and is cut at the end plane", name.id());
            }
            if which == 0 { m0 = m } else { m1 = m }
            lean_clips.push((which, m, pv, -n));
        }
    }
    // a convex straight edge that runs into a round or conical boss: the tool is cut by the boss's solid (a cylinder where the
    // tool is cut below, `end_cylinder_solid`; a cone here), and it runs on far enough for the wall to end all of its section.
    // Not cut by a cone, the run-on took a slot out of a drafted boss; stopped `margin` past the vertex, it left a step in
    // front of a wall met at a steep slant
    let mut cone_ends: Vec<OverflowClip> = vec![];
    if convex && circ.is_none() {
        for (v, pe, od, which) in [(ed.v0, p0, -dir, 0usize), (ed.v1, p1, dir, 1usize)] {
            if (if which == 0 { m0 } else { m1 }) != margin || b.vertex(v).p.dist(pe) > 1e-6 * (1.0 + pe.len()) || kink_clips.iter().any(|c| c.0.dist(pe) <= 1e-6 * (1.0 + pe.len())) {
                continue;
            }
            let Some((g, clip @ OverflowClip::Cut(_))) = super::ends::standing_end_surface(b, v, &faces, od, b.bbox()) else { continue };
            let far = super::ends::run_on_to_surface(b, v, g, od, &[Vec3::ZERO, ta - pm, tb - pm], 4.0 * r).unwrap_or(0.0);
            let m = margin.max(far + 0.05 * r);
            if super::diag::on() {
                eprintln!("{}: the edge runs into a boss at {pe:?}: the tool runs on {m:.6} (margin {margin:.6}) and is cut by it", name.id());
            }
            if which == 0 { m0 = m } else { m1 = m }
            if matches!(b.face(g).surface, Surface::Cone { .. }) {
                cone_ends.push(clip);
            }
        }
    }
    // chamfer: an end whose only other face is a plane square to the edge that leans toward the material (a vertical edge that
    // stops on the top of the lower step): the tool stops flush on it; run on, it cuts into the material behind
    // (an end face that leans toward the material AND is oblique to the edge, a tapered pocket's sloped end wall under the
    // rim edge: the tool runs on past the vertex and is trimmed by that wall's plane, on the void side, so the chamfer ends on the
    // wall at every depth, not on a square plane through the vertex)
    let mut oblique_reflex: Vec<(Vec3, Vec3)> = vec![];
    if convex && circ.is_none() && chamfer {
        for (v, out, which) in [(ed.v0, -dir, 0usize), (ed.v1, dir, 1usize)] {
            match reflex_end_plane(b, v, &faces, out) {
                Some(n) if n.cross(dir).len() < 1e-9 => {
                    if which == 0 { m0 = 0.0 } else { m1 = 0.0 }
                }
                Some(n) => oblique_reflex.push((b.vertex(v).p, n)),
                None => {}
            }
        }
        // (only a rim edge that leans into such a wall at BOTH ends, a tapered pocket's rim, a lone pick with no junction)
        if oblique_reflex.len() != 2 || !junc.flush.is_empty() || junc.sel_pts.len() != 1 || !junc.shared.is_empty() {
            oblique_reflex.clear();
        }
    }
    // an end that runs into the blend faces of an earlier feature (the convex rim of a tower after its wall coves were rounded):
    // the tool must not reach past the plane of the wall those blends are tangent to
    if convex && circ.is_none() {
        for (v, od, which) in [(ed.v0, -dir, 0usize), (ed.v1, dir, 1usize)] {
            let cur = if which == 0 { m0 } else { m1 };
            if cur == 0.0 {
                continue;
            }
            let pv = b.vertex(v).p;
            let mut end_faces: Vec<FaceId> = vec![];
            for x in b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v) {
                for f in b.edge_faces(x) {
                    if !faces.contains(&f) && !end_faces.contains(&f) {
                        end_faces.push(f);
                    }
                }
            }
            if end_faces.is_empty() || !end_faces.iter().all(|&f| matches!(b.face(f).name.role, Role::Blend(_))) {
                continue;
            }
            let mut best: Option<f64> = None;
            for &f in &end_faces {
                for g in b.face_neighbors(f) {
                    if let Surface::Plane { frame } = &b.face(g).surface {
                        let n = b.planar_normal(g);
                        if n.cross(od).len() < 1e-6 {
                            let t = (frame.o - pv).dot(od);
                            if t > -1e-9 && t < cur && best.is_none_or(|x| t < x) {
                                best = Some(t.max(0.0));
                            }
                        }
                    }
                }
            }
            if let Some(t) = best {
                if which == 0 { m0 = t } else { m1 = t }
            }
        }
    }
    // a flush end vertex of the selection that now lies inside the edge: an earlier tool of this feature lengthened the
    // edge past it (at a reflex rim corner the hub tool's flush end face lies in the flank's plane and merges into it,
    // so the flank's rim edge runs on into the hub). The tool still ends at that vertex, not at the edge's new end:
    // each tool is the same solid whatever order the edges are applied in.
    if convex && circ.is_none() && !chamfer {
        for &q in &junc.flush {
            if (q - p0).cross(dir).len() > 1e-6 || kink_clips.iter().any(|c| c.0.dist(q) < 1e-9 * (1.0 + q.len())) {
                continue;
            }
            let t = (q - p0).dot(dir);
            if t > 1e-6 && t < 0.5 * len {
                m0 = -t;
            } else if t < len - 1e-6 && t > 0.5 * len {
                m1 = -(len - t);
            } else {
                continue;
            }
            if super::diag::on() {
                eprintln!("{}: tool ends at the flush vertex {q:?}, {t:.6} along an edge of length {len:.6}", FaceName::blend(feature, k).id());
            }
        }
    }
    // reflex corner shared with another selected edge: run on past the vertex, clip to the bisector plane
    let mut clips: Vec<(Vec3, Vec3)> = oblique_reflex;
    clips.extend(kink_clips.iter().copied());
    if circ.is_none() {
        let mm = if convex { margin } else { r.max(len * 0.05) + 1.0 };
        for &(q, da, db) in &junc.mitre {
            let n = da - db;
            if n.len() < 1e-9 {
                continue;
            }
            // the two rounds meet on the bisector out to where both reach their full width: r / tan(theta / 2) past the
            // vertex for edges theta apart (7.6 r at 15 degrees). A tool that stops short of that leaves its flat end
            // standing in the mitre as a step
            let cs = da.normalize().dot(db.normalize()).clamp(-1.0, 1.0);
            let half_tan = ((1.0 - cs) / (1.0 + cs).max(1e-12)).sqrt();
            let mm = mm.max(r * (1.2 / half_tan.max(0.02)) + r);
            if q.dist(p0) < 1e-6 && (da - dir).len() < 1e-6 {
                m0 = mm;
                clips.push((q, n.normalize()));
            } else if q.dist(p1) < 1e-6 && (da + dir).len() < 1e-6 {
                m1 = mm;
                clips.push((q, n.normalize()));
            }
        }
    }
    if !convex && circ.is_none() && !chamfer {
        // per end, the junction vertex it was shortened from: the one on the edge's line nearest that end (beyond it,
        // or already on the edge when an earlier tool lengthened it). Another junction further along the same line,
        // the corner of a second boss in line with this one, is no end of this edge: running on to it would bridge
        // the gap between the bosses
        let (mut e0, mut e1): (Option<(f64, bool)>, Option<(f64, bool)>) = (None, None);
        for &(q, behind) in &junc.ext {
            if (q - p0).cross(dir).len() > 1e-6 {
                continue;
            }
            let (t0, t1) = ((p0 - q).dot(dir), (q - p1).dot(dir));
            if t0.abs() < t1.abs() {
                if e0.is_none_or(|x| t0.abs() < x.0.abs()) {
                    e0 = Some((t0, behind));
                }
            } else if e1.is_none_or(|x| t1.abs() < x.0.abs()) {
                e1 = Some((t1, behind));
            }
        }
        let (e0, e1) = (e0.filter(|x| x.0 > 1e-6), e1.filter(|x| x.0 > 1e-6));
        let more = |behind: bool| if behind { 0.25 * r } else { 0.0 };
        if let Some((t, behind)) = e0 {
            m0 = m0.max(t + more(behind));
        }
        if let Some((t, behind)) = e1 {
            m1 = m1.max(t + more(behind));
        }
    }
    // a concave straight edge that runs into an oblique planar end face (a rib's free face slanting across the corner
    // the rib stands in): the tool runs on past that end and is clipped by the end face's plane, so the blend ends on
    // it (as for a concave arc above) instead of on a plane square to the edge
    if !convex && circ.is_none() && !chamfer {
        for (v, od, which) in [(ed.v0, -dir, 0usize), (ed.v1, dir, 1usize)] {
            if (if which == 0 { m0 } else { m1 }) > 0.0 {
                continue;
            }
            if let Some((pv, ns)) = oblique_end_planes(b, v, &faces, od) {
                // (far enough for the end planes to cut all of the section: `-(w . n) / (o . n)` past the vertex for its
                // contacts `w`, `r tan(lean)` on a square edge; r + 1 stopped short of a rib end leaning more than about 53
                // degrees and left the round short there)
                let reach = ns.iter().flat_map(|&n| [ta - pm, tb - pm].map(|w| -w.dot(n) / od.dot(n))).fold(0.0f64, f64::max);
                let mm = (r.max(len * 0.05) + 1.0).max(reach + 0.05 * r);
                if which == 0 {
                    m0 = mm;
                } else {
                    m1 = mm;
                }
                clips.extend(ns.into_iter().map(|n| (pv, -n)));
            } else if let Some((pv, n)) = oblique_floor_plane(b, v, &faces, od).filter(|(pv, _)| !junc.shared.iter().any(|q| q.dist(*pv) < 1e-6 * (1.0 + pv.len()))) {
                // (the end face is a floor the edge stands on at a slant, a drafted pocket wall's corner on its floor: the
                // tool runs on into the floor and is cut by its plane, so the round ends on the floor at every point and
                // leaves no square cap standing on it; not where picked edges meet at the vertex, a corner of rounds)
                let tilt = n.cross(od).len() / n.dot(od).abs();
                let m = 3.0 * r * tilt + 0.1 * r;
                if which == 0 {
                    m0 = m;
                } else {
                    m1 = m;
                }
                clips.push((pv, n));
            }
        }
    }
    // a concave straight round that ends on a round or conical wall (a rib standing out to the edge of a boss, a step cut
    // across a round bar): the tool runs on until the wall has cut all of its section and is trimmed to the wall's material
    // side, so the round ends on the wall. Stopped at the vertex, square to the edge, it fell short of a wall met at a slant
    // and left a flat cap standing there. The same where the edge runs into such a wall (a rib's foot against a round boss),
    // on the wall's open side
    let mut wall_ends = [false; 2];
    if !convex && circ.is_none() && matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) {
        let ctr = pm + off;
        let mid = ctr + ((ta - ctr).normalize() + (tb - ctr).normalize()).normalize() * r;
        let section = [Vec3::ZERO, (ta - pm) * 0.5, ta - pm, (tb - pm) * 0.5, tb - pm, mid - pm];
        for (v, od, which) in [(ed.v0, -dir, 0usize), (ed.v1, dir, 1usize)] {
            let pv = b.vertex(v).p;
            if (if which == 0 { m0 } else { m1 }) != 0.0
                || (if which == 0 { has_start } else { has_end })
                || pv.dist(if which == 0 { p0 } else { p1 }) > 1e-6 * (1.0 + pv.len())
                || junc.shared.iter().any(|q| q.dist(pv) < 1e-6 * (1.0 + pv.len()))
                || ends_on_own_tool(v)
            {
                continue;
            }
            let Some((g, clip)) = oblique_end_surface(b, v, &faces, od, b.bbox()).or_else(|| super::ends::standing_end_surface(b, v, &faces, od, b.bbox())) else { continue };
            let Some(far) = super::ends::run_on_to_surface(b, v, g, od, &section, 4.0 * r) else { continue };
            let m = far + 0.05 * r;
            if super::diag::on() {
                eprintln!("{}: the end at {pv:?} is on a round wall: the tool runs on {m:.6} and is trimmed to it", name.id());
            }
            if which == 0 { m0 = m } else { m1 = m }
            wall_ends[which] = true;
            if !circ_surface_clips.iter().any(|x| x.0 == g) {
                circ_surface_clips.push((g, clip));
            }
        }
    }
    // a concave straight round whose end face goes on tangentially into a cylinder under the round's footprint (a plate's top
    // rolling up into a bend beside the edge): the round follows the chain, bounded by the cylinder carried on along its axis,
    // not by the plane of the end face. The tool runs on past that end and the air beyond the chain is cut from it
    let mut chain_cuts: Vec<Body> = vec![];
    if !convex && circ.is_none() && matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) {
        let section = [ta - pm, tb - pm, Vec3::ZERO];
        for (v, od, which) in [(ed.v0, -dir, 0usize), (ed.v1, dir, 1usize)] {
            if (if which == 0 { m0 } else { m1 }) != 0.0 || (if which == 0 { has_start } else { has_end }) {
                continue;
            }
            if let Some((run_on, cut)) = tangent_chain_end(b, v, &faces, od, &section, tol) {
                if super::diag::on() {
                    eprintln!("{}: the end at {:?} goes on tangentially into a cylinder: the tool runs on {run_on:.6} and follows it", name.id(), b.vertex(v).p);
                }
                if which == 0 {
                    m0 = run_on;
                } else {
                    m1 = run_on;
                }
                chain_cuts.push(cut);
            }
        }
    }
    if circ.is_none() {
        CORNER_TRIMS.with(|t| {
            for tr in t.borrow().iter().filter(|tr| !tr.arc) {
                if let Some(c) = tr.centre {
                    // on the line of the edge, the vertex at or behind the end; the end face is exactly on the plane through
                    // the centre, as the vertex blend's inner face (an overlap makes two cylinders meet in a short mitre
                    // curve round the ball's contact point)
                    // (behind the end by no more than twice the trim's setback, the most an earlier round of the corner
                    // shortens the edge by: a corner further along the same line, the mirror image of this one across the
                    // part, belongs to another edge. The nearest corner on the line is not enough: an edge whose own end
                    // is not a corner of three rounds, the cap edge beside a wall's corner edge that runs on past it, has
                    // only such far corners)
                    let hair = 0.0;
                    let reach = 2.0 * (c - tr.p).dot(tr.dir).abs() + 1e-6;
                    if (tr.p - p0).cross(dir).len() < 1e-6 && tr.dir.dot(dir) > 1.0 - 1e-6 && (tr.p - p0).dot(dir) <= 1e-6 && (tr.p - p0).dot(dir) >= -reach {
                        m0 = hair - (c - p0).dot(dir);
                    } else if (tr.p - p1).cross(dir).len() < 1e-6 && tr.dir.dot(-dir) > 1.0 - 1e-6 && (tr.p - p1).dot(dir) >= -1e-6 && (tr.p - p1).dot(dir) <= reach {
                        m1 = hair - (c - p1).dot(-dir);
                    }
                    continue;
                }
                if p0.dist(tr.p) < 1e-6 && tr.dir.dot(dir) > 1.0 - 1e-6 {
                    m0 = -tr.amount;
                } else if p1.dist(tr.p) < 1e-6 && tr.dir.dot(-dir) > 1.0 - 1e-6 {
                    m1 = -tr.amount;
                }
            }
        });
    }
    // a straight round that ends flush on the spring line of an earlier round: one face of the edge goes on tangentially into
    // that round's cylinder across a straight edge through the vertex that is not square to the edge (a waist between a
    // drafted base and its flare, ending on the round of the base's drafted corner; the top edge of a drafted wall ending on
    // the cove between that wall and the next). A flush end square to the edge leaves a sliver between its cap and the spring
    // line; the tool runs on a little and is cut by the plane through the spring line square to that face, so the round ends
    // on the spring line
    if circ.is_none() && matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) {
        let reach = (ta - pm).len().max((tb - pm).len());
        for (v, od, which) in [(ed.v0, -dir, 0usize), (ed.v1, dir, 1usize)] {
            // (also over a corner trim that ends the tool within a tenth of the radius of that end: the corner's third edge
            // runs on past the corner, and its round's drafted spring line is the end)
            // (not where a picked edge goes on from this one tangentially, a chain of picks: that end keeps its own condition)
            let pv = b.vertex(v).p;
            let selected_end = picked_chain_goes_on(b, e, v, &junc.sel_pts, tol);
            if (if which == 0 { m0 } else { m1 }).abs() > 0.1 * r || (if which == 0 { has_start } else { has_end }) || selected_end {
                continue;
            }
            let Some(n) = spring_line_end(b, v, &faces, od) else { continue };
            let tilt = n.cross(od).len() / n.dot(od).abs();
            // (square to the edge within the tolerance over the section: the flush end is already on the spring line)
            if reach * tilt <= tol {
                continue;
            }
            // (the chain goes on past the spring line in an arc's round built after this one: the exact joint, square to the edge)
            let exact = if SPRING_JUNCTION_EXACT.with(|c| c.get()) { super::ends::spring_line_junction(b, v, &faces, od, r, convex) } else { None };
            let (m, o, n) = match exact {
                Some((c, n)) => ((c - pv).dot(od).max(0.0) + 0.05 * r, c, n),
                None => (reach * tilt + 0.05 * r, pv, n),
            };
            if super::diag::on() {
                eprintln!("{}: the end at {:?} is the spring line of a round, {tilt:.3e} off square: the tool runs on {m:.6} and is cut there (exact joint {})", name.id(), b.vertex(v).p, exact.is_some());
            }
            if which == 0 { m0 = m } else { m1 = m }
            clips.push((o, n));
        }
    }
    // a concave straight round whose end vertex is where one of its planes goes on smoothly into a curved face that is not
    // rounded (a pocket wall into the large round of the pocket's corner, whose spring line on the wall leans back over the
    // edge as it rises): the tool's leg on that plane would reach past the curved face's boundary and lie over it (a sliver
    // tangent to it, which the union leaves open). The tool ends where that boundary first comes within the leg's width of
    // the edge, a little short of the vertex. (A straight spring line on a cylinder is ended exactly by the spring-line end
    // above; a cone's or a free-form face's boundary comes here.) Not where a picked edge goes on from this one tangentially
    // (a chain of picks): those ends have their own conditions
    if !convex && circ.is_none() && matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) {
        let lat = |q: Vec3| (q - pm) - dir * (q - pm).dot(dir);
        let legs = [lat(ta).len(), lat(tb).len()];
        for (v, od, which) in [(ed.v0, -dir, 0usize), (ed.v1, dir, 1usize)] {
            let pv = b.vertex(v).p;
            let selected_end = picked_chain_goes_on(b, e, v, &junc.sel_pts, tol);
            if (if which == 0 { m0 } else { m1 }) != 0.0 || (if which == 0 { has_start } else { has_end }) || selected_end {
                continue;
            }
            let mut back = 0.0f64;
            for (i, &f) in faces.iter().enumerate() {
                let Surface::Plane { .. } = b.face(f).surface else { continue };
                let nf = b.planar_normal(f).normalize();
                for x in b.face_edges(f) {
                    let ex = b.edge(x);
                    if x == e || !(ex.v0 == v || ex.v1 == v) {
                        continue;
                    }
                    let Some(g) = b.edge_faces(x).into_iter().find(|&g| g != f) else { continue };
                    if faces.contains(&g) || matches!(b.face(g).surface, Surface::Plane { .. }) {
                        continue;
                    }
                    let (u, w) = b.face(g).surface.closest_param(pv);
                    if b.outward_normal(g, u, w).normalize().dot(nf) < 1.0 - 1e-9 {
                        continue;
                    }
                    // (samples within the leg's width, and the point where the curve leaves it, found by bisection)
                    let side = |t: f64| {
                        let q = ex.curve.eval(t);
                        ((q - pv) - dir * (q - pv).dot(dir)).len()
                    };
                    let within = |t: f64| side(t) <= legs[i] * (1.0 + 1e-6) + tol;
                    let n = 512;
                    let ts: Vec<f64> = (0..=n).map(|j| ex.t0 + (ex.t1 - ex.t0) * j as f64 / n as f64).collect();
                    for (j, &t) in ts.iter().enumerate() {
                        if within(t) {
                            back = back.min((ex.curve.eval(t) - pv).dot(od));
                        }
                        if j > 0 && within(ts[j - 1]) != within(t) {
                            let (mut a, mut c) = if within(ts[j - 1]) { (ts[j - 1], t) } else { (t, ts[j - 1]) };
                            for _ in 0..60 {
                                let mid = 0.5 * (a + c);
                                if within(mid) { a = mid } else { c = mid }
                            }
                            back = back.min((ex.curve.eval(a) - pv).dot(od));
                        }
                    }
                }
            }
            if back < -tol {
                let m = back - 1e-4 * r;
                if super::diag::on() {
                    eprintln!("{}: the end at {pv:?} runs on smoothly into a curved face whose boundary leans back over the edge: the tool ends {:.6} short", name.id(), -m);
                }
                if which == 0 { m0 = m } else { m1 = m }
            }
        }
    }
    // a convex round or chamfer whose end face is a plane square to the edge, with a wall rising from that plane inside the
    // footprint of the tool (a ledge's corner edge, the wall standing on the ledge flush with it): the tool that pierces the end
    // would run on into the wall and cut it. It stops flush on the end plane instead.
    if convex && circ.is_none() && matches!(spec, Spec::Fillet(_, FilletProfile::Circular) | Spec::Chamfer(..)) {
        let mut cont: Option<crate::contain::Containment> = None;
        for (v, od, which) in [(ed.v0, -dir, 0usize), (ed.v1, dir, 1usize)] {
            if (if which == 0 { m0 } else { m1 }) <= 0.0 {
                continue;
            }
            let pv = b.vertex(v).p;
            let mut ends: Vec<FaceId> = vec![];
            for x in b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v) {
                for f in b.edge_faces(x) {
                    if !faces.contains(&f) && !ends.contains(&f) {
                        ends.push(f);
                    }
                }
            }
            let [g] = ends[..] else { continue };
            if !matches!(b.face(g).surface, Surface::Plane { .. }) || b.planar_normal(g).dot(od) < 1.0 - 1e-9 {
                continue;
            }
            // (cheap test first: a face next to the end face across an edge that reaches past the end plane)
            let rises = b.face_edges(g).into_iter().any(|x2| {
                b.edge_faces(x2).into_iter().filter(|&h| h != g).any(|h| {
                    b.face_edges(h).into_iter().any(|x3| [b.edge(x3).v0, b.edge(x3).v1].iter().any(|&w| (b.vertex(w).p - pv).dot(od) > 1e-6 * (1.0 + r)))
                })
            });
            if !rises {
                continue;
            }
            let s = 1e-3 * (b.bbox().1 - b.bbox().0).len().max(1.0);
            let shift = (pv - pm) + od * s;
            let cont = cont.get_or_insert_with(|| crate::contain::Containment::new(b, tol));
            // (the removed strip hugs the arc, or the chord of a chamfer, on the corner's side)
            let (ctr, ra, rb) = (pm + off, ta - (pm + off), tb - (pm + off));
            let hit = (1..16).any(|i| {
                let f = i as f64 / 16.0;
                let q = if chamfer {
                    ta + (tb - ta) * f
                } else {
                    let w = (ra * (1.0 - f) + rb * f).normalize();
                    ctr + w * r
                };
                // (nudged from the arc towards the corner, where the tool takes material)
                let toward = (pm - q).normalize();
                cont.classify_point(q + toward * (2.0 * s) + shift, tol) == crate::contain::Loc::In
            });
            if hit {
                if super::diag::on() {
                    eprintln!("{}: the end at {pv:?} meets a wall rising from its end plane inside the tool: the tool stops flush on the plane", FaceName::blend(feature, k).id());
                }
                if which == 0 { m0 = 0.0 } else { m1 = 0.0 }
            }
        }
    }
    // an end that stopped flush at a tangent run-on (the edge's face goes on into a cylinder, its rim into a tangent edge) where
    // that cylinder's wall RISES over the strip (a boss standing on the plate): the round ends on the wall, not on the plane
    // through the tangent point. The tool runs on and is cut by the cylinder's column below (the plate under the boss is not
    // cut away, which a flush tool does and leaves the boss overhanging)
    let mut wall_cut = [false; 2];
    if convex && circ.is_none() {
        for (v, od, which) in [(ed.v0, -dir, 0usize), (ed.v1, dir, 1usize)] {
            let (m, pv) = (if which == 0 { m0 } else { m1 }, b.vertex(v).p);
            if m > 0.0 || junc.shared.iter().any(|q| q.dist(pv) < 1e-6) || !end_wall_overhangs(b, v, od, &faces, tol) {
                continue;
            }
            if super::diag::on() {
                eprintln!("{}: the end at {pv:?} runs into a wall that rises over the strip: the tool runs on, cut by the column", FaceName::blend(feature, k).id());
            }
            // (the whole straight run the vertex splits, so that one tool takes it: a second tool would start flush on the first's end)
            let mm = margin + collinear_run_beyond(b, e, v, od);
            if which == 0 { m0 = mm } else { m1 = mm }
            wall_cut[which] = true;
        }
    }
    if circ.is_none() {
        if has_start {
            m0 = -s_start;
            wall_cut[0] = false;
            clips.retain(|&(q, _)| q.dist(p0) >= 1e-6);
        }
        if has_end {
            m1 = -s_end;
            wall_cut[1] = false;
            clips.retain(|&(q, _)| q.dist(p1) >= 1e-6);
        }
    }
    // a horn joint's end: the tool stops on the plane through the horn vertex, whatever else would run it on. An earlier
    // tool's flat end lies in the wall's plane there and lengthens the edge past the vertex. Only the edge that reaches the
    // vertex: a collinear one further along the line (across a slot) keeps its own ends
    if circ.is_none() {
        for (q, away) in super::horn_corner::flush_ends() {
            let t = (q - p0).dot(dir);
            if away.cross(dir).len() > 1e-6 || (q - p0).cross(dir).len() > 1e-6 || t < -1e-6 || t > len + 1e-6 {
                continue;
            }
            let (which, end) = if away.dot(dir) > 0.0 { (0, p0) } else { (1, p1) };
            if which == 0 { m0 = -t } else { m1 = t - len }
            wall_cut[which] = false;
            clips.retain(|&(c, _)| c.dist(end) >= 1e-6 && c.dist(q) >= 1e-6);
        }
    }
    // (a leaning end's clip, while that end still runs on as far as the lean asked: a later condition, a partial edge or a
    // flush end, ends the tool short of the end face and needs no clip)
    for &(which, want, o, n) in &lean_clips {
        if (if which == 0 { m0 } else { m1 }) == want {
            clips.push((o, n));
        }
    }
    if super::diag::on() && circ.is_none() {
        eprintln!("{}: straight tool along {p0:?} -> {p1:?}, run-on {m0:.6} / {m1:.6}, clip planes {:?}", name.id(), clips);
    }
    let o = p0 - dir * m0;
    let fr = match circ {
        None => Frame::from_normal(o, dir),
        Some((c, axis)) => {
            let rad = (p0 - c).normalize();
            ck_geom::frame_from(c, rad.cross(axis), rad)
        }
    };
    let uv = |p: Vec3| {
        let q = fr.world_to_uv(p);
        Vec2::new(q.x, q.y)
    };
    let (cp, t1, t2) = (uv(p0), uv(ta), uv(tb));
    let cc = uv(p0 + off);
    let lp = if ext {
        // chord t1-t2 plus an outer rim a margin beyond both faces
        let k = r;
        let dn = |n: Vec3| uv(p0 + n) - cp;
        let (d1, d2) = (dn(n1), dn(n2));
        let mut pts = vec![t1, t2, t2 + d2 * k];
        if !tangent {
            pts.push(cp + (d1 + d2).normalize() * (k * 1.5));
        }
        pts.push(t1 + d1 * k);
        let tags = ["arc", "o1", "o2", "o3", "o4"];
        let n = pts.len();
        ProfileLoop::new((0..n).map(|i| ProfileSeg::line(tags[i], pts[i], pts[(i + 1) % n])).collect())
    } else if let Some(seg) = match spec {
        Spec::Fillet(_, FilletProfile::Conic(rho)) => super::g2::conic_segment(rho, t1, cp, t2),
        Spec::Fillet(_, FilletProfile::Curvature(sh)) => super::g2::g2_segment(r, sh, phi, t1, cp, t2),
        _ => None,
    } {
        ProfileLoop::new(vec![ProfileSeg::line("l2", t2, cp), ProfileSeg::line("l1", cp, t1), seg])
    } else if matches!(spec, Spec::Chamfer(..)) && sph_contacts.is_some() {
        // a chamfer against a ball. Convex: the ball's side of the section is an arc, not the chord `t2 - cp`, which would
        // leave the circular segment between them standing, so the tool reaches out past both faces (along their outward
        // normals) to where nothing of the body lies. On a bore the outward normal points at the axis: each point's reach
        // stops at a quarter of the smallest radius of the section, never across the axis (which would sweep the far side of
        // the bore). Concave: the tool reaches a little into the material behind both faces, so that no tool face runs along
        // the ball between the two contact circles (the chord cone would meet the ball only on them), never through a thin
        // wall. Either way the reach is halved until every outer point lies where it must (outside the body for a cut,
        // inside for a fill) in the meridians round the arc, and the chamfer is refused when no reach does.
        let outn = |f: FaceId, q: Vec3| -> Vec3 {
            match &b.face(f).surface {
                Surface::Plane { .. } => b.planar_normal(f).normalize(),
                sf => {
                    let (u, w) = sf.closest_param(q);
                    b.outward_normal(f, u, w).normalize()
                }
            }
        };
        let (o1, o2) = (outn(faces[0], ta), outn(faces[1], tb));
        let (c1, c2) = (outn(faces[0], p0), outn(faces[1], p0));
        let sg = if convex { 1.0 } else { -1.0 };
        let (d1, d2, dc) = ((uv(ta + o1) - t1) * sg, (uv(tb + o2) - t2) * sg, ((uv(p0 + c1) - cp) + (uv(p0 + c2) - cp)) * sg);
        // (`uv` x is the distance from the axis in the meridian plane through `p0`, y the height along it)
        let rmin = 0.25 * t1.x.min(t2.x).min(cp.x);
        let reach = |t: Vec2, d: Vec2, k: f64| if t.x + d.x * k >= rmin || d.x >= 0.0 { k } else { ((rmin - t.x) / d.x).max(0.0) };
        let want = if convex { crate::contain::Loc::Out } else { crate::contain::Loc::In };
        let solid = crate::contain::Containment::new(b, tol);
        let (ca, ax) = circ.expect("a ball chamfer is of a circular edge");
        let rot = |p: Vec3, al: f64| {
            let v = p - ca;
            ca + v * al.cos() + ax.cross(v) * al.sin() + ax * (ax.dot(v) * (1.0 - al.cos()))
        };
        let cross2 = |a: Vec2, b: Vec2| a.x * b.y - a.y * b.x;
        let proper = |a0: Vec2, a1: Vec2, b0: Vec2, b1: Vec2| {
            let (da, db) = (a1 - a0, b1 - b0);
            let (s1, s2) = (cross2(da, b0 - a0), cross2(da, b1 - a0));
            let (s3, s4) = (cross2(db, a0 - b0), cross2(db, a1 - b0));
            s1 * s2 < 0.0 && s3 * s4 < 0.0
        };
        let mut kr = if convex { r + 1.0 } else { 0.05 * (ta - p0).len().min((tb - p0).len()).max(1e-3) };
        let mut found = None;
        for _ in 0..6 {
            let (k1, k2, kc) = (reach(t1, d1, kr), reach(t2, d2, kr), reach(cp, dc, kr));
            let (t1o, t2o, cpo) = (t1 + d1 * k1, t2 + d2 * k2, cp + dc * kc);
            let lp = [t1, t2, t2o, cpo, t1o];
            let simple = (0..5).all(|i| (i + 2..5).all(|j| (i == 0 && j == 4) || !proper(lp[i], lp[(i + 1) % 5], lp[j], lp[(j + 1) % 5])));
            let short = k1.min(k2).min(kc) <= 10.0 * tol;
            let placed = simple && !short && {
                // the outer polyline t2 - t2o - cpo - t1o - t1, its ends on the faces left out
                let mut pts = vec![];
                for (a, z) in [(t2, t2o), (t2o, cpo), (cpo, t1o), (t1o, t1)] {
                    for s in [0.25, 0.5, 0.75, 1.0] {
                        pts.push(a + (z - a) * s);
                    }
                }
                pts.pop();
                let span = if sweep > 0.0 { sweep } else { std::f64::consts::TAU };
                (0..4).all(|j| {
                    let al = span * j as f64 / 4.0;
                    pts.iter().all(|&q| solid.classify_point(rot(fr.o + fr.x * q.x + fr.y * q.y, al), tol) == want)
                })
            };
            if placed {
                found = Some((t1o, t2o, cpo));
                break;
            }
            kr *= 0.5;
        }
        let Some((t1o, t2o, cpo)) = found else {
            dbg_fail("ball chamfer: no tool reach clears the body");
            return Err(super::diag::unsupported_hint(
                &format!(
                    "{}: the chamfer against the ball cannot be cut here: other material of the body lies {} the faces beside the edge",
                    FaceName::blend(feature, k).id(),
                    if convex { "just beyond" } else { "close behind" }
                ),
                "chamfer the edge before the nearby features are added, or use a fillet",
            ));
        };
        ProfileLoop::new(vec![
            ProfileSeg::line("o2", t2, t2o),
            ProfileSeg::line("o3", t2o, cpo),
            ProfileSeg::line("o4", cpo, t1o),
            ProfileSeg::line("o1", t1o, t1),
            ProfileSeg::line("arc", t1, t2),
        ])
    } else if matches!(spec, Spec::Chamfer(..)) {
        ProfileLoop::new(vec![ProfileSeg::line("l2", t2, cp), ProfileSeg::line("l1", cp, t1), ProfileSeg::line("arc", t1, t2)])
    } else {
        let short_ccw = (t1 - cc).cross(t2 - cc) > 0.0;
        let arc = if short_ccw {
            ProfileSeg::arc("arc", cc, t1, t2)
        } else if !convex {
            // concave: the tool's cap arcs ARE the end arcs; the oracle runs
            // them from the forward face's spring to the other one, n = (s1 -
            // c) x (s2 - c) (bracket F12 on S.e8|S.e9 along +x: n = -x)
            let x = (t1 - cc).normalize();
            let (a, b) = (t1 - cc, t2 - cc);
            let sweep = -(a.cross(b)).atan2(a.dot(b));
            ProfileSeg { tag: "arc".into(), curve: ck_geom::curve2::Curve2::Circle { c: cc, x, r: cc.dist(t1), ccw: false }, t0: 0.0, t1: sweep, rev: false }
        } else {
            ProfileSeg::arc("arc", cc, t2, t1).reversed()
        };
        if circ.is_some() && !convex && !chamfer && INTO_MATERIAL.with(|c| c.get()) && !overflow.is_empty() {
            // (the tool reaches `k` into the material behind both faces; the section stays the corner between the contacts)
            let k = 0.02 * r;
            let outn = |f: FaceId, q: Vec3| -> Vec3 {
                match &b.face(f).surface {
                    Surface::Plane { .. } => b.planar_normal(f).normalize(),
                    sf => {
                        let (u, w) = sf.closest_param(q);
                        b.outward_normal(f, u, w).normalize()
                    }
                }
            };
            let (o1, o2) = (outn(faces[0], ta), outn(faces[1], tb));
            let (c1, c2) = (outn(faces[0], p0), outn(faces[1], p0));
            let t1o = t1 - (uv(ta + o1) - t1) * k;
            let t2o = t2 - (uv(tb + o2) - t2) * k;
            let cpo = cp - ((uv(p0 + c1) - cp) + (uv(p0 + c2) - cp)) * k;
            ProfileLoop::new(vec![
                ProfileSeg::line("o2", t2, t2o),
                ProfileSeg::line("o3", t2o, cpo),
                ProfileSeg::line("o4", cpo, t1o),
                ProfileSeg::line("o1", t1o, t1),
                arc,
            ])
        } else if circ.is_none() && convex && !chamfer && faces.iter().any(|&f| matches!(b.face(f).surface, Surface::Cylinder { .. })) {
            // a plane meeting a convex cylinder along a line: the cylinder's side of the section is an arc, not the chord
            // `t2 - cp`, which would leave the lens between them standing as a sliver. The tool reaches out past both faces
            // instead (nothing lies there), so no tool face is coincident with the cylinder.
            let k = r + 1.0;
            let outn = |f: FaceId, q: Vec3| -> Vec3 {
                match &b.face(f).surface {
                    Surface::Plane { .. } => b.planar_normal(f).normalize(),
                    sf => {
                        let (u, w) = sf.closest_param(q);
                        b.outward_normal(f, u, w).normalize()
                    }
                }
            };
            let (o1, o2) = (outn(faces[0], ta), outn(faces[1], tb));
            let (c1, c2) = (outn(faces[0], p0), outn(faces[1], p0));
            let t1o = t1 + (uv(ta + o1) - t1) * k;
            let t2o = t2 + (uv(tb + o2) - t2) * k;
            let cpo = cp + ((uv(p0 + c1) - cp) + (uv(p0 + c2) - cp)) * k;
            ProfileLoop::new(vec![
                ProfileSeg::line("o2", t2, t2o),
                ProfileSeg::line("o3", t2o, cpo),
                ProfileSeg::line("o4", cpo, t1o),
                ProfileSeg::line("o1", t1o, t1),
                arc,
            ])
        } else if let Some(iw) = (circ.is_none() && !convex && !chamfer && super::torus_corner::is_rim_wall_line(b, e))
            .then(|| (0..2).find(|&i| matches!(b.face(faces[i]).surface, Surface::Cylinder { .. })))
            .flatten()
        {
            // a plane meeting the inside of a ring (a concave cylinder) along a line: the wall's side of the section is an
            // arc bulging into the material, not the chord to the corner, which would leave the lens between them standing
            // as a sliver of gap. The tool reaches on into the material behind the wall by a little more than that lens is
            // deep (it must not come out through a thin wall), so no tool face is coincident with the cylinder.
            let tw = if iw == 0 { ta } else { tb };
            let (u, w) = b.face(faces[iw]).surface.closest_param(tw);
            let wn = b.outward_normal(faces[iw], u, w).normalize();
            let (u0, w0) = b.face(faces[iw]).surface.closest_param(p0);
            let wc = b.outward_normal(faces[iw], u0, w0).normalize();
            let rcyl = match &b.face(faces[iw]).surface {
                Surface::Cylinder { r, .. } => *r,
                _ => unreachable!(),
            };
            let half = 0.5 * tw.dist(p0);
            let sag = rcyl - (rcyl * rcyl - half * half).max(0.0).sqrt();
            let dd = 3.0 * sag + 0.02 * r;
            let twi = uv(tw - wn * dd);
            let cpi = uv(p0 - wc * dd);
            if iw == 1 {
                ProfileLoop::new(vec![ProfileSeg::line("o2", t2, twi), ProfileSeg::line("o3", twi, cpi), ProfileSeg::line("o4", cpi, cp), ProfileSeg::line("l1", cp, t1), arc])
            } else {
                ProfileLoop::new(vec![ProfileSeg::line("l2", t2, cp), ProfileSeg::line("o4", cp, cpi), ProfileSeg::line("o3", cpi, twi), ProfileSeg::line("o1", twi, t1), arc])
            }
        } else {
            ProfileLoop::new(vec![ProfileSeg::line("l2", t2, cp), ProfileSeg::line("l1", cp, t1), arc])
        }
    };
    let prof = Profile::new(fr, vec![ProfileRegion { outer: lp, holes: vec![] }]).normalized();
    let made = match circ {
        None => extrude(feature, &prof, ExtrudeOpts { s0: 0.0, s1: len + m0 + m1, dir: None, draft: 0.0 }),
        Some((c, axis)) => {
            // a partial arc sweeps only its own angle (convex: a margin more at
            // both ends so the tool pierces the adjacent faces; concave:
            // flush, like the straight edge); a full circle is one turn
            use std::f64::consts::TAU;
            let span = sweep;
            let rad = (p0 - c).len();
            let (a0, a1) = if has_start || has_end {
                if has_start && has_end {
                    circ_clips.clear();
                    circ_surface_clips.clear();
                }
                (s_start / rad, span - s_end / rad)
            } else if span >= TAU - 1e-9 {
                (0.0, TAU)
            } else {
                let m = if convex { (r.max(span * rad * 0.05) + 1.0) / rad } else { 0.0 };
                // (a chain's end runs on as far as the tool of the arc there alone would)
                let m_at = |i: usize| end_spans.map_or(m, |sp| (r.max(sp[i] * rad * 0.05) + 1.0) / rad);
                let mo = (r.max(span * rad * 0.05) + 1.0) / rad;
                // an end that runs on into another arc of the same circle (a
                // split ring) stops flush: that arc is cut by its own tool
                let ends = match arc_ends {
                    Some((vs, ve)) => [b.vertex(vs).p, b.vertex(ve).p],
                    None => [p0, ed.curve.eval(ed.t0.max(ed.t1))],
                };
                let flush = |q: Vec3| (ext && (continues_circle(b, e, q, c, axis, rad) || meets_own_blend(b, e, q, feature, tol))) || junc.flush.iter().any(|f| f.dist(q) < 1e-6 * (1.0 + rad));
                // a convex arc whose face goes on tangentially into the end face (a flat ring into a corner round): the
                // tool stops flush there, as at a smooth run-on of a straight edge (run on, it would notch the round)
                // (not where the edge itself goes on smoothly into the next one, the rim of a rounded outline: that run
                // is a chain and ends as one)
                let smooth_on = |v: ck_topo::body::VertexId| {
                    let pv = b.vertex(v).p;
                    let d = axis.cross(pv - c).normalize();
                    b.edge_ids().filter(|&x| x != e && (b.edge(x).v0 == v || b.edge(x).v1 == v)).any(|x| {
                        let ex = b.edge(x);
                        let t = ex.curve.tangent(if ex.v0 == v { ex.t0 } else { ex.t1 });
                        t.len() > 1e-12 && t.normalize().cross(d).len() < 1e-6
                    })
                };
                let g1 = |i: usize| {
                    convex && !chamfer && arc_ends.is_some_and(|(vs, ve)| {
                        let v = if i == 0 { vs } else { ve };
                        g1_end(b, v, &faces).is_some() && !smooth_on(v)
                    })
                };
                let (mut m0, mut m1) = (
                    if circ_oblique[0] { mo } else if flush(ends[0]) || g1(0) { 0.0 } else { m_at(0) },
                    if circ_oblique[1] { mo } else if flush(ends[1]) || g1(1) { 0.0 } else { m_at(1) },
                );
                CORNER_TRIMS.with(|t| {
                    for tr in t.borrow().iter().filter(|tr| tr.arc) {
                        if ends[0].dist(tr.p) < 1e-6 {
                            m0 = -tr.amount;
                        } else if ends[1].dist(tr.p) < 1e-6 {
                            m1 = -tr.amount;
                        }
                    }
                });
                // a convex arc that runs into a reflex corner (a hub arc's rim into the wall of a petal whose rim is
                // not rounded): the only other face there is a plane that leans toward the material, so the tool must
                // not run on into the wall. It ends on that plane: flush when the plane is radial (it contains the
                // axis), else run on and clipped by it (while the clip plane cannot reach the tool's other end).
                if convex && span + m0 + m1 < TAU {
                    let (vs, ve) = arc_ends.unwrap_or(if ed.t0 <= ed.t1 { (ed.v0, ed.v1) } else { (ed.v1, ed.v0) });
                    // (the ends of the arc chain the tool sweeps, which may be other arcs' ends: the circle's tangent there)
                    let ccw = |v: ck_topo::body::VertexId| axis.cross(b.vertex(v).p - c).normalize();
                    let outs = [(vs, -ccw(vs)), (ve, ccw(ve))];
                    for (i, (v, out)) in outs.into_iter().enumerate() {
                        let mi = if i == 0 { m0 } else { m1 };
                        if mi == 0.0 || circ_oblique[i] {
                            continue;
                        }
                        // (the round wall of another hole arc leaning over the end, the cusp of two overlapping holes: flush)
                        if !chamfer && hole_wall_reflex_end(b, v, &faces, out) {
                            if i == 0 { m0 = 0.0 } else { m1 = 0.0 }
                            continue;
                        }
                        let Some(n) = reflex_end_plane(b, v, &faces, out) else { continue };
                        let pv = b.vertex(v).p;
                        let radial = n.dot(axis).abs() < 1e-9 && (pv - c).dot(n).abs() < 1e-7 * (1.0 + rad);
                        // (a chamfer only stops flush on a radial plane: an end plane that is off radial by the sketch precision
                        // keeps its margin, which is the result the reference cases were recorded with)
                        if chamfer && !radial {
                            continue;
                        }
                        if radial || span + m0 + m1 >= std::f64::consts::PI {
                            if i == 0 { m0 = 0.0 } else { m1 = 0.0 }
                        } else {
                            circ_clips.push((pv, n));
                        }
                    }
                }
                if span + m0 + m1 >= TAU { (0.0, TAU) } else { (-m0, span + m1) }
            };
            ck_topo::make::revolve::revolve(feature, &prof, c, axis, a0, a1)
        }
    };
    let mut tool = made.map_err(|e| {
        dbg_fail(&format!("tool: {e}"));
        BlendError::code("blendFailed")
    })?;
    for f in &mut tool.faces {
        if f.name.role == Role::Side("arc".into()) {
            f.name = name.clone();
        } else if k > 0 && (has_start || has_end) {
            if let Role::Cap(c) = f.name.role {
                f.name.role = Role::Cap(2 * k + c);
            }
        }
    }
    for (o, n) in clips {
        tool = clip_halfspace(&tool, o, n, tol)?;
    }
    for (o, n) in circ_clips {
        tool = clip_halfspace(&tool, o, n, tol)?;
    }
    for (_, c) in &circ_surface_clips {
        tool = c.apply(&tool, tol)?;
    }
    for c in overflow.iter().chain(&cone_ends) {
        tool = c.apply(&tool, tol)?;
    }
    for cut in &chain_cuts {
        tool = crate::boolean::boolean(&tool, cut, Op::Cut, tol).map(|r| r.body).map_err(|_| BlendError::code("blendFailed"))?;
    }
    // an overhang corner's vertex: the tool must not run on past it (a convex tool's margin
    // would cut material on the far side of the vertex outside the zone, where the corner
    // rebuild does not repair it); the zone swap trims the stripe to distance r afterwards
    if circ.is_none() {
        for &qv in &junc.patch {
            if p0.dist(qv) <= 1e-6 && m0 > 0.0 {
                tool = clip_halfspace(&tool, qv, dir, tol)?;
            }
            if p1.dist(qv) <= 1e-6 && m1 > 0.0 {
                tool = clip_halfspace(&tool, qv, -dir, tol)?;
            }
        }
    }
    // an end that runs into a convex cylinder (a joined boss): the tool ends on its surface
    if convex && circ.is_none() {
        for (v, od, m, wc) in [(ed.v0, -dir, m0, wall_cut[0]), (ed.v1, dir, m1, wall_cut[1])] {
            if m > 0.0 {
                if let Some(cyl) = if wc { end_cylinder_tangent(b, v, od, &faces, tool.bbox()) } else { end_cylinder_solid(b, v, od, &faces, tool.bbox()) } {
                    tool = crate::boolean::boolean(&tool, &cyl, Op::Cut, tol).map(|r| r.body).map_err(|_| BlendError::code("blendFailed"))?;
                }
            }
        }
    }
    // a concave (filling) straight tool whose edge ends on a round wall: its end must not stand out past the wall
    if !convex && circ.is_none() {
        for (v, od, skip) in [(ed.v0, -dir, has_start || wall_ends[0]), (ed.v1, dir, has_end || wall_ends[1])] {
            if skip {
                continue;
            }
            if let Some(cyl) = super::ends::end_cylinder_keep(b, v, od, &faces, tool.bbox()) {
                tool = crate::boolean::boolean(&tool, &cyl, Op::Intersect, tol).map(|r| r.body).map_err(|_| BlendError::code("blendFailed"))?;
            }
        }
    }
    if super::diag::on() && sph_contacts.is_some() {
        eprintln!("ball chamfer tool: volume {:.6}, sweep {:.6}, ring {ring}, has_start {has_start}", ck_topo::mass::mass_props(&tool).volume, sweep);
    }
    if super::diag::on_level(2) {
        eprintln!("{}: tool faces (convex {convex}):", name.id());
        for f in tool.face_ids() {
            eprintln!("  {} {} ({} edges)", tool.face_id_str(f), tool.face(f).surface.kind(), tool.face_edges(f).len());
        }
    }
    let op = if convex { Op::Cut } else { Op::Union };
    // order: untouched; edge faces (ref order), end faces (start, end);
    // other touched faces; blend
    let end_vs = match arc_ends {
        Some((vs, ve)) => [vs, ve],
        None => [ed.v0, ed.v1],
    };
    let ends: Vec<FaceId> = end_vs
        .iter()
        .flat_map(|&v| {
            b.edge_ids()
                .filter(move |&x| b.edge(x).v0 == v || b.edge(x).v1 == v)
                .flat_map(|x| b.edge_faces(x))
                .filter(|f| !faces.contains(f))
                .collect::<Vec<_>>()
        })
        .collect();
    let mut hint: Vec<String> = faces.iter().map(|&f| b.face_id_str(f)).collect();
    for f in ends {
        let id = b.face_id_str(f);
        if !hint.contains(&id) {
            hint.push(id);
        }
    }
    if matches!(spec, Spec::Fillet(_, FilletProfile::Conic(_) | FilletProfile::Curvature(_))) {
        // the spline section touches the two faces tangentially along its end rulings (their
        // contact lines are the edges it shares with the tool's flat legs): no marching
        let blend_f = tool.face_ids().find(|&f| tool.face(f).name == name);
        let hook = |f: FaceId, g: FaceId| -> Option<Vec<Curve>> { (Some(g) == blend_f && faces.contains(&f)).then(Vec::new) };
        return apply_tool_hooked(b, &tool, op, &name, hint, tol, Some(&hook));
    }
    let out = apply_tool(b, &tool, op, &name, hint, tol)?;
    if let (Some((ta0, tb0)), Some((c, axis))) = (sph_contacts, circ) {
        // a chamfer against a ball is only kept when the body it gives agrees with the closed form of its section, worked out
        // from the faces and the contacts alone (not from the tool): the volume taken away (convex) or added (concave) is the
        // swept angle times the section's first moment about the axis (Pappus), and the chamfer face is the cone frustum
        // between the contact circles. Material the tool met beyond the section, a tool through a wall or across the axis,
        // an arc on the wrong side of the ball: any of these shows here, and the chamfer is refused.
        let rad = (p0 - c).len();
        let span = if has_start || has_end {
            sweep - (s_start + s_end) / rad
        } else if sweep > 0.0 {
            sweep
        } else {
            std::f64::consts::TAU
        };
        let refuse = |what: &str| -> Result<(Body, Vec<String>), BlendError> {
            dbg_fail(&format!("ball chamfer check: {what}"));
            Err(BlendError {
                code: "blendVolumeMismatch".into(),
                detail: Some(format!("{}: the chamfer against the ball came out with {what}", FaceName::blend(feature, k).id())),
                params: vec![],
            })
        };
        let Some(m) = ball_chamfer_section_moment(b, faces, [leg1, leg2], p0, c, axis, [ta0, tb0]) else {
            return refuse("a section that does not close");
        };
        let want = if convex { -span * m } else { span * m };
        let (v0, v1) = (ck_topo::mass::mass_props(b).volume, ck_topo::mass::mass_props(&out.0).volume);
        let got = v1 - v0;
        if super::diag::on() {
            eprintln!("ball chamfer check: volume change {got:.12}, section {want:.12}");
        }
        if !((got - want).abs() <= 1e-5 * want.abs() + 1e-8 * v0.abs()) {
            return refuse(&format!("a volume change of {got:.9}, where its section gives {want:.9}"));
        }
        let er = |q: Vec3| ((q - c) - axis * axis.dot(q - c)).len();
        let area_want = span * ta0.dist(tb0) * 0.5 * (er(ta0) + er(tb0));
        let area: f64 = out
            .0
            .face_ids()
            .filter(|&f| out.0.face(f).name == name)
            // (the integral carries the sign of the parametrisation's orientation on some cones: the area is its size)
            .map(|f| ck_topo::mass::face_integral_vpoly::<1>(&out.0, f, 1, &|_, n| [n.len()])[0].abs())
            .sum();
        if super::diag::on() {
            eprintln!("ball chamfer check: face area {area:.12}, frustum {area_want:.12}");
        }
        if !((area - area_want).abs() <= 1e-5 * area_want) {
            return refuse(&format!("a chamfer face of area {area:.9}, where the frustum between its contacts has {area_want:.9}"));
        }
    }
    Ok(out)
}

/// The first moment about the axis (the integral of the distance from the axis over the area) of the meridian section of a
/// chamfer against a ball: the region between the two faces, from the edge point `p0` to the contacts `t[0]` on `faces[0]` and
/// `t[1]` on `faces[1]`, closed by the chamfer's chord. A straight face (plane, cylinder, cone) is a line in the meridian
/// plane, a ball its circle, followed from the edge in the direction of the face's leg. By Green's theorem the moment is the
/// contour integral of x^2/2 dz. `None` when a ball's arc cannot be followed (a point off its circle).
fn ball_chamfer_section_moment(b: &Body, faces: [FaceId; 2], legs: [Vec3; 2], p0: Vec3, c: Vec3, axis: Vec3, t: [Vec3; 2]) -> Option<f64> {
    let er = ((p0 - c) - axis * axis.dot(p0 - c)).try_normalize()?;
    let to2 = |q: Vec3| ((q - c).dot(er), (q - c).dot(axis));
    // (Gauss-Legendre on [0, 1], 8 points on each of 4 pieces of an arc: its integrand is a trigonometric polynomial)
    const GX: [f64; 8] = [0.0198550717512319, 0.1016667612931866, 0.2372337950418355, 0.4082826787521751, 0.591_717_321_247_825, 0.7627662049581645, 0.8983332387068134, 0.9801449282487681];
    const GW: [f64; 8] = [0.0506142681451881, 0.1111905172266872, 0.1568533229389436, 0.1813418916871811, 0.1813418916871811, 0.1568533229389436, 0.1111905172266872, 0.0506142681451881];
    let line = |a: (f64, f64), z: (f64, f64)| (z.1 - a.1) * (a.0 * a.0 + a.0 * z.0 + z.0 * z.0) / 6.0;
    // the integral along face `i` from the edge to its contact
    let side = |i: usize| -> Option<f64> {
        let (a, z) = (to2(p0), to2(t[i]));
        let Surface::Sphere { frame, r } = &b.face(faces[i]).surface else { return Some(line(a, z)) };
        let (o, rr) = (to2(frame.o), *r);
        let (v0, v1) = ((a.0 - o.0, a.1 - o.1), (z.0 - o.0, z.1 - o.1));
        if (v0.0.hypot(v0.1) - rr).abs() > 1e-6 * rr || (v1.0.hypot(v1.1) - rr).abs() > 1e-6 * rr {
            return None;
        }
        let a0 = v0.1.atan2(v0.0);
        let mut da = (v0.0 * v1.1 - v0.1 * v1.0).atan2(v0.0 * v1.0 + v0.1 * v1.1);
        // the arc leaves the edge along the face's leg: counterclockwise when the leg turns that way
        let l = (legs[i].dot(er), legs[i].dot(axis));
        let ccw = -v0.1 * l.0 + v0.0 * l.1 > 0.0;
        if ccw && da < 0.0 {
            da += std::f64::consts::TAU;
        } else if !ccw && da > 0.0 {
            da -= std::f64::consts::TAU;
        }
        let mut s = 0.0;
        for p in 0..4 {
            for j in 0..8 {
                let th = a0 + da * (p as f64 + GX[j]) / 4.0;
                s += GW[j] * 0.5 * (o.0 + rr * th.cos()).powi(2) * rr * th.cos() * da / 4.0;
            }
        }
        Some(s)
    };
    // the loop: p0 to t0 along face 0, the chord t0 to t1, t1 back to p0 along face 1
    Some((side(0)? + line(to2(t[0]), to2(t[1])) - side(1)?).abs())
}

/// How a chamfer of a circular edge against a ball is sized.
#[derive(Clone, Copy)]
enum ChamferAt {
    /// Straight-line distances from the edge to the contact on each face.
    Dist([f64; 2]),
    /// A distance `a` on face `start`, then the chamfer leaves that face at angle `al` (to the face, from the edge side).
    Angle { start: usize, a: f64, al: f64 },
}

/// Contact points of a chamfer of the circle edge through `p0` (axis `axis`, centre `c`) when a face is a ball centred on the
/// axis. Everything happens in the meridian plane through `p0`: a plane, cone or cylinder is a straight line along its leg
/// (`legs`), a ball a circle. A distance is a straight-line chord from the edge (the circle of that radius about the edge meets
/// the face on the leg's side); an angle is measured from a straight face, the chamfer line is cast from the distance point and
/// meets the other face where it first crosses it. `Err` carries the refusal when the chamfer finds no contact: its code, the
/// reason and a hint (a chord longer than the ball is a size refusal, an angle measured from the ball is not supported, a
/// chamfer line that never meets the other face cannot be built at this angle).
fn sphere_chamfer_contacts(b: &Body, faces: [FaceId; 2], legs: [Vec3; 2], p0: Vec3, c: Vec3, axis: Vec3, at: ChamferAt) -> Result<(Vec3, Vec3), (&'static str, String, &'static str)> {
    const NO_MEET: &str = "use another angle or distance: the chamfer line must meet the face on the other side of the edge";
    let er = (p0 - c) - axis * (axis.dot(p0 - c));
    if er.len() < 1e-12 {
        return Err(("blendUnsupported", "the circular edge has no radius".into(), "pick an edge with a radius"));
    }
    let er = er.normalize();
    let to2 = |v: Vec3| (v.dot(er), v.dot(axis));
    let from2 = |x: f64, z: f64| p0 + er * x + axis * z;
    let cross = |a: (f64, f64), b: (f64, f64)| a.0 * b.1 - a.1 * b.0;
    let dot = |a: (f64, f64), b: (f64, f64)| a.0 * b.0 + a.1 * b.1;
    let sub = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0, a.1 - b.1);
    // each face's meridian curve: None is a straight line through the edge point (along its leg), Some((centre, radius)) a circle
    let circle = |f: FaceId| match &b.face(f).surface {
        Surface::Sphere { frame, r } => Some((to2(frame.o - p0), *r)),
        _ => None,
    };
    let leg2d = [to2(legs[0]), to2(legs[1])];
    let leg2d = [0, 1].map(|i| {
        let l = leg2d[i];
        let n = dot(l, l).sqrt().max(1e-300);
        (l.0 / n, l.1 / n)
    });
    // the point of face `i` a straight-line `d` from the edge, on the leg's side
    let at_distance = |i: usize, d: f64| -> Result<(f64, f64), (&'static str, String, &'static str)> {
        match circle(faces[i]) {
            None => Ok((leg2d[i].0 * d, leg2d[i].1 * d)),
            Some((o, rr)) => {
                if d > 2.0 * rr * (1.0 - 1e-12) {
                    return Err(("blendOverflow", format!("the distance {d:.6} is longer than a chord of the ball of radius {rr:.6}"), "use a smaller distance: on a ball the distance is a straight chord from the edge"));
                }
                let th = 2.0 * (d / (2.0 * rr)).asin();
                let v = sub((0.0, 0.0), o);
                let rot = |s: f64| {
                    let (sn, cs) = (s * th).sin_cos();
                    (o.0 + v.0 * cs - v.1 * sn, o.1 + v.0 * sn + v.1 * cs)
                };
                let (x1, x2) = (rot(1.0), rot(-1.0));
                if dot(x1, leg2d[i]) >= dot(x2, leg2d[i]) { Ok(x1) } else { Ok(x2) }
            }
        }
    };
    let (t1, t2) = match at {
        ChamferAt::Dist([d1, d2]) => (at_distance(0, d1)?, at_distance(1, d2)?),
        ChamferAt::Angle { start, a, al } => {
            if circle(faces[start]).is_some() {
                return Err((
                    "blendUnsupported",
                    "an angle measured from a ball is not supported".into(),
                    "measure the angle from the flat or conical face (name it with `face`), or use two distances",
                ));
            }
            let other = 1 - start;
            let s = at_distance(start, a)?;
            let to_edge = sub((0.0, 0.0), s);
            let n = dot(to_edge, to_edge).sqrt();
            if !(n > 1e-12) {
                return Err(("invalidValue", "the distance is zero".into(), "give a distance greater than zero"));
            }
            let to_edge = (to_edge.0 / n, to_edge.1 / n);
            let lo = (leg2d[other].0 * 1e-3, leg2d[other].1 * 1e-3);
            let side = cross(to_edge, sub(lo, s));
            let ang = if side >= 0.0 { al } else { -al };
            let (sn, cs) = ang.sin_cos();
            let u = (to_edge.0 * cs - to_edge.1 * sn, to_edge.0 * sn + to_edge.1 * cs);
            let hit = match circle(faces[other]) {
                None => {
                    let l = leg2d[other];
                    let den = cross(u, l);
                    if den.abs() < 1e-12 {
                        return Err(("blendFailed", "the chamfer line runs parallel to the other face".into(), NO_MEET));
                    }
                    let tt = cross(sub((0.0, 0.0), s), l) / den;
                    if !(tt > 1e-12) {
                        return Err(("blendFailed", "the chamfer line does not meet the other face".into(), NO_MEET));
                    }
                    (s.0 + u.0 * tt, s.1 + u.1 * tt)
                }
                Some((o, rr)) => {
                    let w = sub(s, o);
                    let bq = dot(u, w);
                    let cq = dot(w, w) - rr * rr;
                    let disc = bq * bq - cq;
                    if disc < 0.0 {
                        return Err(("blendFailed", "the chamfer line does not meet the ball".into(), NO_MEET));
                    }
                    let sq = disc.sqrt();
                    let (r1, r2) = (-bq - sq, -bq + sq);
                    let tt = [r1, r2].into_iter().filter(|&x| x > 1e-9).fold(f64::INFINITY, f64::min);
                    if !tt.is_finite() {
                        return Err(("blendFailed", "the chamfer line does not meet the ball".into(), NO_MEET));
                    }
                    (s.0 + u.0 * tt, s.1 + u.1 * tt)
                }
            };
            if start == 0 { (s, hit) } else { (hit, s) }
        }
    };
    Ok((from2(t1.0, t1.1), from2(t2.0, t2.1)))
}

/// The rolling ball of radius `r` between two coaxial faces at the circle edge through `p0` (centre `c`, axis `axis`), one of
/// them a sphere centred on the axis, the other a plane, a cylinder or a sphere: its centre, and the contact point on each face.
/// The section is planar (the meridian plane through `p0`), so the centre `q` solves two equations there: its signed distance
/// from each face (along the outward normal, positive outside the material) is `r` for a concave edge and `-r` for a convex one.
/// Newton from the corner of the two normals, the finite-difference Jacobian in the plane; `None` when it does not settle.
fn sphere_section(b: &Body, faces: [FaceId; 2], ns: [Vec3; 2], p0: Vec3, c: Vec3, axis: Vec3, r: f64, convex: bool) -> Option<(Vec3, Vec3, Vec3)> {
    let er = (p0 - c) - axis * (axis.dot(p0 - c));
    if er.len() < 1e-12 {
        return None;
    }
    let er = er.normalize();
    // distance of `q` from a face's surface, signed so that it grows away from the surface along `g` (its gradient at p0)
    let dist = |f: FaceId, q: Vec3| -> Option<f64> {
        Some(match &b.face(f).surface {
            Surface::Plane { frame } => (q - frame.o).dot(frame.z),
            Surface::Cylinder { frame, r } => {
                let v = q - frame.o;
                (v - frame.z * v.dot(frame.z)).len() - r
            }
            Surface::Sphere { frame, r } => (q - frame.o).len() - r,
            _ => return None,
        })
    };
    let grad = |f: FaceId| -> Option<Vec3> {
        Some(match &b.face(f).surface {
            Surface::Plane { frame } => frame.z,
            Surface::Cylinder { frame, .. } => {
                let v = p0 - frame.o;
                (v - frame.z * v.dot(frame.z)).normalize()
            }
            Surface::Sphere { frame, .. } => (p0 - frame.o).normalize(),
            _ => return None,
        })
    };
    let sg = [0, 1].map(|i| grad(faces[i]).map(|g| if g.dot(ns[i]) >= 0.0 { 1.0 } else { -1.0 }));
    let (s0, s1) = (sg[0]?, sg[1]?);
    let want = if convex { -r } else { r };
    let at = |a: f64, z: f64| c + er * a + axis * z;
    let res = |a: f64, z: f64| -> Option<[f64; 2]> {
        let q = at(a, z);
        Some([s0 * dist(faces[0], q)? - want, s1 * dist(faces[1], q)? - want])
    };
    // start: the corner of the two normals
    let c12 = ns[0].dot(ns[1]);
    let q0 = p0 + (ns[0] + ns[1]) * (if convex { -r } else { r } / (1.0 + c12));
    let (mut a, mut z) = ((q0 - c).dot(er), (q0 - c).dot(axis));
    for _ in 0..60 {
        let f = res(a, z)?;
        if f[0].abs().max(f[1].abs()) < 1e-12 * (1.0 + r) {
            let q = at(a, z);
            let on = |f: FaceId| b.face(f).surface.closest_point(q).2;
            if super::diag::on() {
                eprintln!("ball section: p0 {p0:?} centre {q:?} contacts {:?} {:?} convex {convex} r {r}", on(faces[0]), on(faces[1]));
            }
            return Some((q, on(faces[0]), on(faces[1])));
        }
        let h = 1e-7 * (1.0 + r);
        let (fa, fz) = (res(a + h, z)?, res(a, z + h)?);
        let j = [[(fa[0] - f[0]) / h, (fz[0] - f[0]) / h], [(fa[1] - f[1]) / h, (fz[1] - f[1]) / h]];
        let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
        if det.abs() < 1e-14 {
            return None;
        }
        let da = (f[0] * j[1][1] - f[1] * j[0][1]) / det;
        let dz = (j[0][0] * f[1] - j[1][0] * f[0]) / det;
        a -= da;
        z -= dz;
    }
    None
}

/// The one of `faces` that goes on tangentially (G1) into the only other face at vertex `v` (their outward normals agree
/// there), if any.
fn g1_end(b: &Body, v: ck_topo::body::VertexId, faces: &[FaceId; 2]) -> Option<FaceId> {
    let mut ends: Vec<FaceId> = vec![];
    for x in b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v) {
        for f in b.edge_faces(x) {
            if !faces.contains(&f) && !ends.contains(&f) {
                ends.push(f);
            }
        }
    }
    if ends.len() != 1 {
        return None;
    }
    let pv = b.vertex(v).p;
    let n = |f: FaceId| {
        let (u, w) = b.face(f).surface.closest_param(pv);
        b.outward_normal(f, u, w).normalize()
    };
    let ng = n(ends[0]);
    faces.iter().copied().find(|&f| (1.0 - n(f).dot(ng)).abs() < 1e-9)
}

/// Does the arc chain of the convex circle edge `e` (it and the arcs that carry it on between the same faces) end at a corner
/// where two more picked straight edges meet, on the body the selection started from (earlier rounds of the feature may already have
/// taken those edges away in `b`)? Such a corner's patch joins the rounds of the picks by name, one per arc.
fn convex_chain_at_corner(b: &Body, e: EdgeId, junc: &EndConditions, tol: f64) -> bool {
    let picks: Vec<Vec3> = junc.sel_pts.iter().copied().chain(ALL_PICKS.with(|a| a.borrow().clone())).collect();
    let probe = |body: &Body, x: EdgeId| -> bool {
        let xe = body.edge(x);
        // (pick points lie on their edges; a loose tolerance would take a pick just past an arc's end for that arc)
        let _ = tol;
        picks.iter().any(|&q| crate::boolean::imprint::dist_in_range(&xe.curve, (xe.t0.min(xe.t1), xe.t0.max(xe.t1)), q).1 <= 1e-6 * (1.0 + q.len()))
    };
    // (the arc must be one the user picked: the selection also lists the arcs it brings in, at their midpoints)
    let own: Vec<Vec3> = ALL_PICKS.with(|a| a.borrow().clone());
    let own_pick = |body: &Body, x: EdgeId| -> bool {
        let xe = body.edge(x);
        own.iter().any(|&q| crate::boolean::imprint::dist_in_range(&xe.curve, (xe.t0.min(xe.t1), xe.t0.max(xe.t1)), q).1 <= 1e-6 * (1.0 + q.len()))
    };
    let at_corner = |body: &Body, x: EdgeId| -> bool {
        let mut chain = super::chain::arc_chain_siblings(body, x);
        chain.push(x);
        // (the corner of two planes and a cylinder, `corner::cyl_corner_tool`: the arc there is itself a pick, and two picked
        // straight edges meet it that do not carry it on; a picked edge that does, the straight side of a slot, makes no such
        // corner, and an arc the selection only brings in, never picked, has no round the patch looks for by name)
        chain.iter().flat_map(|&y| [(y, body.edge(y).v0), (y, body.edge(y).v1)]).any(|(y, v)| {
            own_pick(body, y) && body.edge_ids()
                .filter(|&z| !chain.contains(&z) && (body.edge(z).v0 == v || body.edge(z).v1 == v) && matches!(body.edge(z).curve, Curve::Line { .. }) && probe(body, z) && !super::freeform::continues_at(body, y, z, v))
                .count()
                >= 2
        })
    };
    if at_corner(b, e) {
        return true;
    }
    let ed = b.edge(e);
    let mid = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
    FEATURE_START.with(|cell| {
        let guard = cell.borrow();
        let Some(o) = guard.as_ref() else { return false };
        let hit = o
            .edge_ids()
            .find(|&x| {
                let xe = o.edge(x);
                matches!(xe.curve, Curve::Circle { .. }) && crate::boolean::imprint::dist_in_range(&xe.curve, (xe.t0.min(xe.t1), xe.t0.max(xe.t1)), mid).1 <= 10.0 * tol * (1.0 + mid.len())
            })
            .is_some_and(|x| at_corner(o, x));
        hit
    })
}

/// Does an end of the arc chain of the convex circle edge `e` meet exactly one other picked edge at an angle (a two-edge junction,
/// the third edge there unpicked)? Judged on the body the feature started from. The rounds of such a junction meet in a mitre that depends on
/// the order the tools are built in (the bore-end arc of a slotted ring and the lip edge of the slot wall; the rim arc and the
/// wall-top edge of a raised half disc): a tool over the whole chain would build that junction ahead of its turn, so such a chain
/// keeps one tool per arc. Where two more picks meet the chain's end (a corner of three picked edges) the corner's own patch joins
/// the rounds, and a pick that carries the chain on tangentially is no junction.
fn convex_chain_meets_pick(b: &Body, e: EdgeId, junc: &EndConditions, tol: f64) -> bool {
    let picks: Vec<Vec3> = junc.sel_pts.iter().copied().chain(ALL_PICKS.with(|a| a.borrow().clone())).collect();
    let meets = |body: &Body, x: EdgeId| -> bool {
        let mut chain = super::chain::arc_chain_siblings(body, x);
        chain.push(x);
        let mut ends: Vec<(EdgeId, ck_topo::body::VertexId)> = vec![];
        for &y in &chain {
            for v in [body.edge(y).v0, body.edge(y).v1] {
                // (a chain end: no other arc of the chain goes on from it)
                if chain.iter().filter(|&&z| body.edge(z).v0 == v || body.edge(z).v1 == v).count() == 1 && !ends.iter().any(|x| x.1 == v) {
                    ends.push((y, v));
                }
            }
        }
        ends.into_iter().any(|(y, v)| {
            body.edge_ids()
                .filter(|&z| {
                    let ze = body.edge(z);
                    !chain.contains(&z)
                        && (ze.v0 == v || ze.v1 == v)
                        && picks.iter().any(|&q| crate::boolean::imprint::dist_in_range(&ze.curve, (ze.t0.min(ze.t1), ze.t0.max(ze.t1)), q).1 <= 1e-6 * (1.0 + q.len()))
                        && !super::freeform::continues_at(body, y, z, v)
                })
                .count()
                == 1
        })
    };
    let ed = b.edge(e);
    let mid = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
    FEATURE_START.with(|cell| {
        let guard = cell.borrow();
        let Some(o) = guard.as_ref() else { return meets(b, e) };
        let hit = o.edge_ids().find(|&x| {
            let xe = o.edge(x);
            matches!(xe.curve, Curve::Circle { .. }) && crate::boolean::imprint::dist_in_range(&xe.curve, (xe.t0.min(xe.t1), xe.t0.max(xe.t1)), mid).1 <= 10.0 * tol * (1.0 + mid.len())
        });
        
        match hit {
            Some(x) => meets(o, x),
            None => meets(b, e),
        }
    })
}

/// Is the circle edge `e` between `faces` concave (the material angle is over 180 degrees), judged at its midpoint?
fn concave_circle_edge(b: &Body, e: EdgeId, faces: [FaceId; 2]) -> bool {
    let ed = b.edge(e);
    let tm = 0.5 * (ed.t0 + ed.t1);
    let (p, d) = (ed.curve.eval(tm), ed.curve.tangent(tm).normalize());
    let Some(co) = b.edge_coedges(e).into_iter().find(|&c| b.coedge_face(c) == faces[0]) else { return false };
    let tdir = if b.coedge(co).rev { -d } else { d };
    let n = |f: FaceId| {
        let (u, v) = b.face(f).surface.closest_param(p);
        b.outward_normal(f, u, v).normalize()
    };
    n(faces[0]).cross(tdir).dot(n(faces[1])) > 1e-9
}

/// Circle through a curve's samples on `[t0, t1]`: `(centre, axis, radius,
/// swept angle)`, the axis oriented so increasing `t` runs counter-clockwise.
/// `None` unless every sample lies on that circle (1e-6 relative).
pub(super) fn fit_circle(c: &Curve, t0: f64, t1: f64) -> Option<(Vec3, Vec3, f64, f64)> {
    const N: usize = 48;
    let p = |i: usize| c.eval(t0 + (t1 - t0) * i as f64 / N as f64);
    let (a, m, d) = (p(0), p(N / 3), p(2 * N / 3));
    let (u, v) = (m - a, d - a);
    let w = u.cross(v);
    let w2 = w.dot(w);
    if w2 < 1e-24 {
        return None;
    }
    let ctr = a + (v.cross(w) * u.dot(u) + w.cross(u) * v.dot(v)) / (2.0 * w2);
    let axis = w.normalize();
    let rad = a.dist(ctr);
    if !(rad > 0.0) {
        return None;
    }
    let (mut ang, mut prev) = (0.0, a - ctr);
    for i in 1..=N {
        let q = p(i) - ctr;
        if (q.len() - rad).abs() > 1e-6 * rad || q.dot(axis).abs() > 1e-6 * rad {
            return None;
        }
        ang += prev.cross(q).dot(axis).atan2(prev.dot(q));
        prev = q;
    }
    (ang > 1e-6).then_some((ctr, axis, rad, ang.min(std::f64::consts::TAU)))
}

/// Is this B-spline face a cone / cylinder about the axis `(c, axis)`
/// (radius linear in height over a sample grid, 1e-6 relative)? A lofted
/// side between two coaxial circles is one.
pub(super) fn bspline_coaxial_cone(sf: &Surface, c: Vec3, axis: Vec3) -> bool {
    let ((u0, u1), (v0, v1)) = sf.domain();
    if ![u0, u1, v0, v1].iter().all(|x| x.is_finite()) {
        return false;
    }
    let mut hr: Vec<(f64, f64)> = vec![];
    for i in 0..=8 {
        for j in 0..=8 {
            let q = sf.eval(u0 + (u1 - u0) * i as f64 / 8.0, v0 + (v1 - v0) * j as f64 / 8.0) - c;
            let h = q.dot(axis);
            hr.push((h, (q - axis * h).len()));
        }
    }
    let (lo, hi) = hr.iter().fold((f64::MAX, f64::MIN), |(l, h), x| (l.min(x.0), h.max(x.0)));
    let scale = hr.iter().map(|x| x.1.max(x.0.abs())).fold(0.0, f64::max);
    if !(hi - lo > 1e-6 * scale) {
        return false;
    }
    let a = hr.iter().find(|x| x.0 == lo).unwrap();
    let z = hr.iter().find(|x| x.0 == hi).unwrap();
    let slope = (z.1 - a.1) / (z.0 - a.0);
    hr.iter().all(|x| (a.1 + slope * (x.0 - a.0) - x.1).abs() < 1e-6 * scale)
}

/// Do the two faces of `e` meet tangentially (G1) along it?
pub(super) fn is_tangent_edge(b: &Body, e: EdgeId) -> bool {
    let fs = b.edge_faces(e);
    if fs.len() != 2 {
        return false;
    }
    let ed = b.edge(e);
    let pm = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
    let n = |f: FaceId| {
        let (u, v) = b.face(f).surface.closest_param(pm);
        b.outward_normal(f, u, v).normalize()
    };
    (1.0 - n(fs[0]).dot(n(fs[1]))).abs() < 1e-9
}

/// Does another edge of `b` leave the point `q` on the same circle
/// `(c, axis, rad)` as edge `e` (a ring split in several edges)?
pub(super) fn continues_circle(b: &Body, e: EdgeId, q: Vec3, c: Vec3, axis: Vec3, rad: f64) -> bool {
    b.edge_ids().filter(|&x| x != e).any(|x| {
        let ed = b.edge(x);
        let (t0, t1) = (ed.t0.min(ed.t1), ed.t0.max(ed.t1));
        if ed.curve.eval(t0).dist(q) > 1e-7 * (1.0 + rad) && ed.curve.eval(t1).dist(q) > 1e-7 * (1.0 + rad) {
            return false;
        }
        let fit = ed.curve.circle_info().map(|(c2, a2, r2)| (c2, a2.normalize(), r2)).or_else(|| fit_circle(&ed.curve, t0, t1).map(|x| (x.0, x.1, x.2)));
        fit.is_some_and(|(c2, a2, r2)| (c2 - c).len() < 1e-7 * (1.0 + rad) && a2.cross(axis).len() < 1e-7 && (r2 - rad).abs() < 1e-7 * (1.0 + rad))
    })
}

/// Does another edge of `b` leave `q` along a face blended by `feature`
/// earlier in this feature (the ring's previous arc, already chamfered: its blend
/// face or the flush end wall the tool left)?
pub(super) fn meets_own_blend(b: &Body, e: EdgeId, q: Vec3, feature: &str, tol: f64) -> bool {
    b.edge_ids().filter(|&x| x != e).any(|x| {
        let ed = b.edge(x);
        (b.vertex(ed.v0).p.dist(q) <= tol.max(1e-7) * 10.0 || b.vertex(ed.v1).p.dist(q) <= tol.max(1e-7) * 10.0)
            && b.edge_faces(x).iter().any(|&f| {
                let n = &b.face(f).name;
                n.feature == feature && matches!(n.role, Role::Blend(_) | Role::Cap(_))
            })
    })
}

/// A picked edge goes on from `e` at its vertex `v` tangentially (a chain of picks: the outline of a top rounded at its
/// corners, picked line and arc): an edge of `b` at `v` other than `e`, G1 with it there, through one of the selection's
/// points `sel_pts` (found on the body before the feature).
fn picked_chain_goes_on(b: &Body, e: EdgeId, v: ck_topo::body::VertexId, sel_pts: &[Vec3], tol: f64) -> bool {
    let away = |x: EdgeId| {
        let ed = b.edge(x);
        let t = if ed.v0 == v { ed.curve.tangent(ed.t0) } else { -ed.curve.tangent(ed.t1) };
        t.try_normalize()
    };
    let Some(de) = away(e) else { return false };
    b.edge_ids().filter(|&x| x != e && (b.edge(x).v0 == v || b.edge(x).v1 == v)).any(|x| {
        let ed = b.edge(x);
        away(x).is_some_and(|dx| (dx + de).len() < 1e-6)
            && sel_pts.iter().any(|&q| crate::boolean::imprint::dist_in_range(&ed.curve, (ed.t0.min(ed.t1), ed.t0.max(ed.t1)), q).1 <= 10.0 * tol * (1.0 + q.len()))
    })
}

/// The end of a straight edge that an earlier round of this feature shortened (the edge now ends on that round's face):
/// the plane of the face the edge ended on in the body the feature started from, when that is the one other face at the
/// original vertex and leans from square, `(a point on it, its outward normal)`. Two rounds of two radii at an obtuse
/// corner: the second edge is shortened to the first round's spring line, far from the corner (11.5 mm at 170 degrees,
/// r 2), and a run-on of `margin` from there left a notch of the second round inside the union (5.1 mm3 at 170 degrees,
/// radii 2 and 2.002); run on to the first edge's wall, the tool covers its round up to that wall.
fn original_end_plane(b: &Body, faces: &[FaceId], pe: Vec3, dir: Vec3, od: Vec3) -> Option<(Vec3, Vec3)> {
    ORIGINAL.with(|o| {
        let ob = o.borrow();
        let ob = ob.as_ref()?;
        let name = |f: FaceId| {
            let id = b.face_id_str(f);
            ob.find_face(&id).or_else(|| ob.find_face(id.split('~').next().unwrap_or(&id)))
        };
        let of: Vec<FaceId> = faces.iter().map(|&f| name(f)).collect::<Option<_>>()?;
        if of.len() != 2 || of[0] == of[1] {
            return None;
        }
        let on_line = |q: Vec3| (q - pe).cross(dir).len() <= 1e-6 * (1.0 + q.len());
        let oe = ob.edge_ids().find(|&x| {
            let fs = ob.edge_faces(x);
            let xe = ob.edge(x);
            fs.len() == 2 && of.iter().all(|f| fs.contains(f)) && matches!(xe.curve, ck_geom::curve::Curve::Line { .. }) && on_line(ob.vertex(xe.v0).p) && on_line(ob.vertex(xe.v1).p)
        })?;
        let xe = ob.edge(oe);
        let ov = if (ob.vertex(xe.v0).p - pe).dot(od) > (ob.vertex(xe.v1).p - pe).dot(od) { xe.v0 } else { xe.v1 };
        // (only an end the earlier round moved: the original vertex lies beyond it along the edge)
        if (ob.vertex(ov).p - pe).dot(od) <= 1e-6 * (1.0 + pe.len()) {
            return None;
        }
        super::ends::oblique_end_plane(ob, ov, &of, od)
    })
}
