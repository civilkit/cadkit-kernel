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
    /// Edges of the selection a concave arc's tool swept over besides its own (the other arcs of a seam-split arc),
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
            // are then blended by this tool.
            if !ring && matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) && concave_circle_edge(b, e, faces) {
                let sibs = super::chain::arc_chain_siblings(b, e);
                let (mut vs, mut ve) = arc_ends.unwrap();
                let (mut back, mut fwd) = (0.0, 0.0);
                let mut used = vec![e];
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
                            used.push(x);
                        } else if a0 == vs || a1 == vs {
                            vs = if a0 == vs { a1 } else { a0 };
                            back += sp;
                            used.push(x);
                        }
                    }
                    if used.len() == before {
                        break;
                    }
                }
                if back + fwd > 0.0 && span + back + fwd < std::f64::consts::TAU - 1e-9 {
                    let v = p0 - c;
                    let (s, k) = ((-back).sin(), (-back).cos());
                    p0 = c + v * k + axis.cross(v) * s + axis * (axis.dot(v) * (1.0 - k));
                    sweep = span + back + fwd;
                    arc_ends = Some((vs, ve));
                    SWEPT.with(|w| w.borrow_mut().extend(used.iter().skip(1).map(|&x| {
                        let xe = b.edge(x);
                        (xe.curve.clone(), xe.t0.min(xe.t1), xe.t0.max(xe.t1))
                    })));
                    if super::diag::on() {
                        eprintln!("concave arc chain of {} edges: one tool over {:.4} rad", used.len(), sweep);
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
                Surface::Sphere { frame, .. } if !chamfer && matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) => (frame.o - c).cross(axis).len() < 1e-7 * (1.0 + rad),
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
                    "a circular edge is blended between planes, cylinders, cones (and spheres for a round) that share its axis: pick another edge, or change the faces beside it",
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
        c.borrow().as_ref().map_or(false, |(name, flip)| {
            let base = |f: FaceId| {
                let mut n = b.face(f).name.clone();
                n.region = None;
                n
            };
            (base(faces[1]) == *name) ^ *flip
        })
    });
    // chamfer legs on the first / second face
    let (ch1, ch2) = match spec {
        Spec::Chamfer(a, ChamferLeg::Dist(b)) => if swap_first { (b, a) } else { (a, b) },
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
            if convex
                && !matches!(spec, Spec::Fillet(_, FilletProfile::Curvature(_)))
                && fts.iter().any(|&(f2, t2)| f2 != f && point_in_face(b, f2, t2, tol) != Where::Out)
                && super::ends::leaves_over_convex_edge(b, f, e, pm_s, t, b.bbox(), tol)
            {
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
                            if t > -1e-9 && t < cur && best.map_or(true, |x| t < x) {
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
                if e0.map_or(true, |x| t0.abs() < x.0.abs()) {
                    e0 = Some((t0, behind));
                }
            } else if e1.map_or(true, |x| t1.abs() < x.0.abs()) {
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
                let mm = r.max(len * 0.05) + 1.0;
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
            let m = reach * tilt + 0.05 * r;
            if super::diag::on() {
                eprintln!("{}: the end at {:?} is the spring line of a round, {tilt:.3e} off square: the tool runs on {m:.6} and is cut there", name.id(), b.vertex(v).p);
            }
            if which == 0 { m0 = m } else { m1 = m }
            clips.push((b.vertex(v).p, n));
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
                    if circ_oblique[0] { mo } else if flush(ends[0]) || g1(0) { 0.0 } else { m },
                    if circ_oblique[1] { mo } else if flush(ends[1]) || g1(1) { 0.0 } else { m },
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
                    let (t_lo, t_hi) = (ed.t0.min(ed.t1), ed.t0.max(ed.t1));
                    let (vs, ve) = arc_ends.unwrap_or(if ed.t0 <= ed.t1 { (ed.v0, ed.v1) } else { (ed.v1, ed.v0) });
                    let outs = [(vs, -ed.curve.tangent(t_lo).normalize()), (ve, ed.curve.tangent(t_hi).normalize())];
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
    for c in &overflow {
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
        for (v, od, skip) in [(ed.v0, -dir, has_start), (ed.v1, dir, has_end)] {
            if skip {
                continue;
            }
            if let Some(cyl) = super::ends::end_cylinder_keep(b, v, od, &faces, tool.bbox()) {
                tool = crate::boolean::boolean(&tool, &cyl, Op::Intersect, tol).map(|r| r.body).map_err(|_| BlendError::code("blendFailed"))?;
            }
        }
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
    apply_tool(b, &tool, op, &name, hint, tol)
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
        fit.map_or(false, |(c2, a2, r2)| (c2 - c).len() < 1e-7 * (1.0 + rad) && a2.cross(axis).len() < 1e-7 && (r2 - rad).abs() < 1e-7 * (1.0 + rad))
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
