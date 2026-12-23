//! Thicken: turn a sheet (open shell) into a solid wall.
//!
//! Semantics pinned by oracle probes (square-tube `surfaceExtrude` + thicken
//! t=2 front/back/both, single planar sheet front/back/both, cylinder tube
//! front — all with massProps):
//! - Material is added on the natural-normal side (`front`), the opposite
//!   side (`back`), or both (`both`); for `both` the surface itself is not
//!   part of the result.
//! - Face order: the layer whose natural normal points INTO the material
//!   (the smaller-d layer) first — its faces end up sense-flipped relative
//!   to natural — then the other layer, then the rim walls `F3.W0…` in
//!   (sheet-face order × open-rim order).
//! - Layer suffixes `~k`: layers sorted by `d·s` ascending (d = signed
//!   offset along the natural normal, s = +1 when the normal points along a
//!   positive world axis / radially outward). Probe: tube e1 (normal −y):
//!   front copy y=−2 → `~1`, original → `~2`; e2 (normal +x): original
//!   `~1`, copy x=12 → `~2`.
//! - The offset copy of a closed planar shell is EXTENDED at convex corners
//!   to the miter lines (tube: offset rails at (−2,−2), rim edges extended
//!   x −2..12). Walls run between the first layer's rim edge and the second
//!   layer's extended rim edge, closed by straight connectors created while
//!   walking each wall CCW about its outward normal `u × nf` (this pins the
//!   connector edge order: probe W0 → end connector first, W1 → start
//!   first). Closed rim edges (cylinder) give annulus walls (two loops).
//! - Errors: non-positive thickness → `invalidValue`; offset past the
//!   centre of curvature → `offsetTooLarge` ("the offset passes the
//!   surface's centre of curvature"); miter past a face → `thickenReach`;
//!   anything not closing → `thickenFailed`.
//!
//! HOW TO WIRE (ck-model, Gate B): feature `thicken {surface, thickness,
//! side: front|back|both}` → resolve the surface body (`missingReference`),
//! then `thicken::thicken(&sheet, &feat_id, thickness, side, 1e-6)`; map
//! `ThickenError {code, detail}` onto the FeatureError (strings are
//! kernel-verbatim). The solid is registered under the feature id. The
//! optional `thicknessAt {along: [x,y,z], stops: [[s,t], ...]}` (2..=6 stops,
//! linear between them) thickens with a thickness that varies along `along`:
//! parse it with `thicken::ThicknessRamp::new` and call
//! `thicken::thicken_variable`; its `hint` is surfaced as the error's `hint`
//! param, and a constant ramp is the constant-thickness body itself.

use crate::surfacing::knit::BodyExt;
use ck_geom::curve::Curve;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec3};
use ck_topo::body::{Body, EdgeId, FaceId, FaceName, LoopId, Role, ShellId, VertexId};
use std::ops::Add;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    Front,
    Back,
    Both,
}

impl Side {
    pub fn parse(s: &str) -> Option<Side> {
        match s {
            "front" => Some(Side::Front),
            "back" => Some(Side::Back),
            "both" => Some(Side::Both),
            _ => None,
        }
    }
}

#[derive(Debug, Clone)]
pub struct ThickenError {
    pub code: &'static str,
    pub detail: String,
    /// What to do about it, in words (surfaced as the error's `hint` param).
    pub hint: Option<String>,
    /// Why the offset is impossible, in numbers (`maxThickness` is the thickness that would work).
    pub limit: Option<crate::offset::OffsetLimit>,
}

impl ThickenError {
    fn code(code: &'static str) -> ThickenError {
        ThickenError { code, detail: String::new(), hint: None, limit: None }
    }
    fn detail(code: &'static str, detail: impl Into<String>) -> ThickenError {
        ThickenError { code, detail: detail.into(), hint: None, limit: None }
    }
    fn hint(code: &'static str, detail: impl Into<String>, hint: impl Into<String>) -> ThickenError {
        ThickenError { code, detail: detail.into(), hint: Some(hint.into()), limit: None }
    }
}

impl std::fmt::Display for ThickenError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if self.detail.is_empty() {
            write!(f, "{}", self.code)
        } else {
            write!(f, "{}: {}", self.code, self.detail)
        }
    }
}

/// Natural (sense-independent) surface normal. For cylinders this is the
/// radial direction at the domain middle, oriented positively (the layer
/// suffix and wall-side rules treat a radial normal as +1, probe-pinned).
pub(crate) fn natural_normal(s: &Surface) -> Vec3 {
    let n = match s {
        Surface::Plane { frame } => frame.z,
        Surface::Cylinder { frame, .. } => {
            let ((u0, u1), _) = s.domain();
            let u = (u0 + u1) * 0.5;
            let p = s.eval(u, 0.0);
            let n = (p - closest_axis_point(frame, p)).normalize();
            // a radial normal counts as positive regardless of direction
            if positive_axis_sign(n) < 0.0 {
                n.scale(-1.0)
            } else {
                n
            }
        }
        _ => {
            let ((u0, u1), (v0, v1)) = s.domain();
            // an infinite v-domain (cone) has no midpoint: sample the reference v = 0
            let v = if v0.is_finite() && v1.is_finite() { (v0 + v1) * 0.5 } else { 0.0 };
            s.normal((u0 + u1) * 0.5, v).normalize()
        }
    };
    n
}

/// Unit radial direction of `p` about the axis of `frame`.
fn radial_of(frame: &Frame, p: Vec3) -> Vec3 {
    let q = p - frame.o;
    (q - frame.z.scale(q.dot(frame.z))).try_normalize().unwrap_or(frame.x)
}

/// Unit normal of a cone along the generator through the radial direction `rad`: constant along the generator.
fn cone_normal_dir(frame: &Frame, semi_angle: f64, rad: Vec3) -> Vec3 {
    rad.scale(semi_angle.cos()) - frame.z.scale(semi_angle.sin())
}

/// +1 when the face's oriented normal is the cone's outward normal (sense true), else -1. A cone patch built by a
/// loft whose section runs clockwise about the loft direction keeps the orientation the free-form surface had.
fn cone_sign(sheet: &Body, f: FaceId) -> f64 {
    if sheet.face(f).sense {
        1.0
    } else {
        -1.0
    }
}

/// A face on a cone, or on a cylinder that shares an edge with another face of the same cylinder (a loft's two
/// half-cylinders): the frame and semi-angle (0 for a cylinder) whose generator normal turns with the angle, so the
/// per-point normal of [`normal_at`] is needed.
fn cone_like(sheet: &Body, f: FaceId) -> Option<(Frame, f64)> {
    match &sheet.face(f).surface {
        Surface::Cone { frame, semi_angle, .. } => Some((frame.clone(), *semi_angle)),
        Surface::Cylinder { frame, r } => {
            let mine = &sheet.face(f).surface;
            let split = sheet.face(f).loops.iter().filter(|&&l| sheet.lp(l).alive).any(|&l| {
                sheet.lp(l).coedges.iter().any(|&c| {
                    let co = sheet.coedge(c);
                    co.alive && sheet.edge_faces(co.edge).iter().any(|&g| g != f && same_cylinder(mine, &sheet.face(g).surface))
                })
            });
            let _ = r;
            split.then(|| (frame.clone(), 0.0))
        }
        _ => None,
    }
}

fn same_cylinder(a: &Surface, b: &Surface) -> bool {
    match (a, b) {
        (Surface::Cylinder { frame: fa, r: ra }, Surface::Cylinder { frame: fb, r: rb }) => {
            let scale = 1.0 + ra.abs().max(rb.abs());
            fa.z.cross(fb.z).len() < 1e-9 && (fb.o - fa.o).cross(fa.z).len() < 1e-9 * scale && (ra - rb).abs() < 1e-9 * scale
        }
        _ => false,
    }
}

/// Mid angle (about the cone axis) of the points a face's boundary covers; a full ring has no mid.
fn face_mid_radial(sheet: &Body, f: FaceId, frame: &Frame) -> Vec3 {
    let mut acc = Vec3::ZERO;
    for &l in &sheet.face(f).loops {
        if !sheet.lp(l).alive {
            continue;
        }
        for &c in &sheet.lp(l).coedges {
            let co = sheet.coedge(c);
            if !co.alive {
                continue;
            }
            let e = sheet.edge(co.edge);
            for k in 0..=8 {
                let t = e.t0 + (e.t1 - e.t0) * k as f64 / 8.0;
                acc = acc + radial_of(frame, e.curve.eval(t));
            }
        }
    }
    acc.try_normalize().unwrap_or(frame.x)
}

/// The face's normal as thicken uses it: the surface's natural normal; for a cone, the oriented normal at the
/// middle of the patch (the cone's normal turns with the angle, one fixed direction is wrong for a patch that
/// spans a large angle).
fn face_normal(sheet: &Body, f: FaceId) -> Vec3 {
    match cone_like(sheet, f) {
        Some((frame, semi)) => cone_normal_dir(&frame, semi, face_mid_radial(sheet, f, &frame)).scale(cone_sign(sheet, f)),
        None => natural_normal(&sheet.face(f).surface),
    }
}

/// The face's normal at the point `p` of its boundary (`fallback` for a surface whose normal is constant).
fn normal_at(sheet: &Body, f: FaceId, p: Vec3, fallback: Vec3) -> Vec3 {
    match cone_like(sheet, f) {
        Some((frame, semi)) => cone_normal_dir(&frame, semi, radial_of(&frame, p)).scale(cone_sign(sheet, f)),
        // a cylinder moves out by `d` (radius r + d): its normal at `p` is the radial direction there, not the one at the
        // middle of its domain (a bend between a floor and a wall meets each of them square to its own radius)
        None => match &sheet.face(f).surface {
            Surface::Cylinder { frame, .. } => radial_of(frame, p),
            _ => fallback,
        },
    }
}

/// Signed offset along the surface's own normal (`d` along the face's oriented normal).
fn surface_offset(sheet: &Body, f: FaceId, d: f64) -> f64 {
    match cone_like(sheet, f) {
        Some(_) => d * cone_sign(sheet, f),
        None => d,
    }
}

fn same_cone(a: &Surface, b: &Surface) -> bool {
    match (a, b) {
        (Surface::Cone { frame: fa, r: ra, semi_angle: sa }, Surface::Cone { frame: fb, r: rb, semi_angle: sb }) => {
            let scale = 1.0 + ra.abs().max(rb.abs());
            fa.z.cross(fb.z).len() < 1e-9
                && fa.z.dot(fb.z) > 0.0
                && (fb.o - fa.o).cross(fa.z).len() < 1e-9 * scale
                && (sa - sb).abs() < 1e-9
                && ((fb.o - fa.o).dot(fa.z) * sa.tan() + rb - ra).abs() < 1e-9 * scale
        }
        _ => false,
    }
}

/// Closest point on the cylinder axis through `frame.o` along `frame.z`.
fn closest_axis_point(frame: &Frame, p: Vec3) -> Vec3 {
    frame.o + frame.z.scale((p - frame.o).dot(frame.z))
}

/// Offset `s` by `d` along its natural normal (None when the offset
/// collapses the surface or the type is unsupported here).
fn offset_surface(s: &Surface, d: f64) -> Option<Surface> {
    match s {
        Surface::Plane { frame } => Some(Surface::Plane {
            frame: Frame { o: frame.o + frame.z.scale(d), ..frame.clone() },
        }),
        Surface::Cylinder { frame, r } => {
            let r2 = r + d;
            (r2 > 1e-9).then(|| Surface::Cylinder { frame: frame.clone(), r: r2 })
        }
        Surface::Cone { frame, r, semi_angle } => {
            let r2 = r + d / semi_angle.cos();
            (r2 > 1e-9).then(|| Surface::Cone { frame: frame.clone(), r: r2, semi_angle: *semi_angle })
        }
        Surface::Sphere { frame, r } => {
            let r2 = r + d;
            (r2 > 1e-9).then(|| Surface::Sphere { frame: frame.clone(), r: r2 })
        }
        Surface::Torus { frame, major, minor } => {
            let m2 = major + d;
            (m2 > *minor + 1e-9).then(|| Surface::Torus { frame: frame.clone(), major: m2, minor: *minor })
        }
        _ => None,
    }
}

/// +1 when the unit normal points along a positive canonical axis (world
/// axis or radial outward), else −1. Pins the `~1/~2` layer suffix order.
fn positive_axis_sign(n: Vec3) -> f64 {
    let (ax, ay, az) = (n.x.abs(), n.y.abs(), n.z.abs());
    let m = ax.max(ay).max(az);
    let dom = if m == ax {
        n.x
    } else if m == ay {
        n.y
    } else {
        n.z
    };
    if dom < 0.0 {
        -1.0
    } else {
        1.0
    }
}

/// Layer suffix `~k` of layer `li`: rank by `d·s` ascending (probe-pinned).
fn layer_suffix(layers: &[(f64, bool)], li: usize, n: Vec3) -> u32 {
    let s = positive_axis_sign(n);
    let mut keyed: Vec<(f64, usize)> = layers.iter().enumerate().map(|(i, &(d, _))| (d * s, i)).collect();
    keyed.sort_by(|a, b| a.0.total_cmp(&b.0));
    keyed.iter().position(|&(_, i)| i == li).map_or(1, |p| p as u32 + 1)
}

struct Layer {
    /// signed offset along the face's natural normal
    d: f64,
    original: bool,
    edges: std::collections::HashMap<EdgeId, EdgeId>,
}

/// Translate a curve by `disp` (exact for line/circle, straight fallback).
fn translate_curve(c: &Curve, t0: f64, t1: f64, disp: Vec3) -> (Curve, f64, f64) {
    match c {
        Curve::Line { o, d } => (Curve::Line { o: *o + disp, d: *d }, t0, t1),
        Curve::Circle { frame, r } => {
            let frame = Frame { o: frame.o + disp, ..frame.clone() };
            (Curve::Circle { frame, r: *r }, t0, t1)
        }
        _ => {
            let a = c.eval(t0) + disp;
            let b = c.eval(t1) + disp;
            (Curve::line_through(a, b), 0.0, (b - a).len())
        }
    }
}

/// Rim edge of a cylinder patch moved onto the cylinder offset by `d` (radius r + d): a circle coaxial with the
/// cylinder keeps its frame and gets radius + d; a line parallel to the axis slides radially outwards by d.
fn offset_cylinder_rim(c: &Curve, t0: f64, t1: f64, cf: &Frame, _r: f64, d: f64, tol: f64) -> Option<(Curve, f64, f64)> {
    match c {
        Curve::Circle { frame, r } => {
            let coaxial = frame.z.cross(cf.z).len() < 1e-9 && closest_axis_point(cf, frame.o).dist(frame.o) < tol.max(1e-9) * 10.0;
            coaxial.then(|| (Curve::Circle { frame: frame.clone(), r: r + d }, t0, t1))
        }
        Curve::Line { o, d: dir } => {
            if dir.cross(cf.z).len() > 1e-9 {
                return None;
            }
            let radial = *o - closest_axis_point(cf, *o);
            let l = radial.len();
            if l < 1e-12 {
                return None;
            }
            Some((Curve::Line { o: *o + radial.scale(d / l), d: *dir }, t0, t1))
        }
        _ => None,
    }
}

/// Plane constant `n·p = c` of a face (planes exactly, others at their
/// domain middle).
fn plane_const(s: &Surface, n: Vec3) -> f64 {
    match s {
        Surface::Plane { frame } => n.dot(frame.o),
        _ => {
            let ((u0, u1), (v0, v1)) = s.domain();
            // an infinite v-domain (cone) has no midpoint: sample the reference v = 0
            let v = if v0.is_finite() && v1.is_finite() { (v0 + v1) * 0.5 } else { 0.0 };
            n.dot(s.eval((u0 + u1) * 0.5, v))
        }
    }
}

fn miter_disp(nf: Vec3, ng: Vec3, d: f64) -> Option<Vec3> {
    let denom = 1.0 + nf.dot(ng);
    (denom.abs() > 1e-9).then(|| nf.add(ng).scale(d / denom))
}

/// Where three or more flat faces of the sheet meet at a vertex (the corner of a tray's floor and two walls), each
/// shared edge's miter line ends at its own two-plane point, and the lines miss one another there. The offset corner
/// is the one point `d` off every one of those planes: move the ends of the miter lines at that vertex onto it, so
/// that the layer's loops close.
fn corner_miters(
    sheet: &Body,
    faces: &[FaceId],
    normals: &[Vec3],
    d: f64,
    shared_miter: &mut std::collections::HashMap<EdgeId, (Vec3, Vec3)>,
    images: &mut std::collections::HashMap<EdgeId, (Curve, f64, f64)>,
) {
    let mut at: std::collections::BTreeMap<usize, Vec<(EdgeId, bool)>> = Default::default();
    for &e in shared_miter.keys() {
        let se = sheet.edge(e);
        at.entry(se.v0.idx()).or_default().push((e, false));
        at.entry(se.v1.idx()).or_default().push((e, true));
    }
    for (_, ends) in at {
        let mut ns: Vec<Vec3> = Vec::new();
        let mut flat = true;
        for &(e, _) in &ends {
            for f in sheet.edge_faces(e) {
                let Some(fi) = faces.iter().position(|&x| x == f) else { continue };
                flat &= matches!(sheet.face(f).surface, Surface::Plane { .. });
                let n = normals[fi];
                if !ns.iter().any(|m| m.dist(n) < 1e-9) {
                    ns.push(n);
                }
            }
        }
        if !flat || ns.len() < 3 {
            continue;
        }
        // three independent normals fix the point; the rest must agree with it
        let m = ns.len();
        let mut triple = None;
        'find: for i in 0..m {
            for j in i + 1..m {
                for k in j + 1..m {
                    if ns[i].cross(ns[j]).dot(ns[k]).abs() > 1e-6 {
                        triple = Some((i, j, k));
                        break 'find;
                    }
                }
            }
        }
        let Some((a, b, c)) = triple else {
            continue;
        };
        let (na, nb, nc) = (ns[a], ns[b], ns[c]);
        let det = na.cross(nb).dot(nc);
        // x with na·x = nb·x = nc·x = d
        let disp = (nb.cross(nc).scale(d) + nc.cross(na).scale(d) + na.cross(nb).scale(d)).scale(1.0 / det);
        if ns.iter().any(|n| (n.dot(disp) - d).abs() > 1e-9 * (1.0 + d.abs())) {
            continue;
        }
        for (e, end1) in ends {
            let se = sheet.edge(e);
            let p = (if end1 { se.curve.eval(se.t1) } else { se.curve.eval(se.t0) }) + disp;
            let Some(m) = shared_miter.get_mut(&e) else { continue };
            if end1 {
                m.1 = p;
            } else {
                m.0 = p;
            }
            let (a, b) = *m;
            images.insert(e, (Curve::line_through(a, b), 0.0, (b - a).len()));
        }
    }
}

/// Open rim edges of the sheet: (edge, face) in face order, loop order.
fn sheet_rims(b: &Body, faces: &[FaceId]) -> Vec<(EdgeId, FaceId)> {
    let mut rims = Vec::new();
    for &f in faces {
        for l in &b.face(f).loops {
            if !b.lp(*l).alive {
                continue;
            }
            for &c in &b.lp(*l).coedges {
                let co = b.coedge(c);
                if !co.alive {
                    continue;
                }
                let live = b.edge_coedges(co.edge).iter().filter(|&&cc| b.coedge(cc).alive).count();
                if live == 1 {
                    rims.push((co.edge, f));
                }
            }
        }
    }
    rims
}

/// A sheet of planes and cylinders whose faces' own normals do not all agree with their senses. The layers move a
/// plane along its frame's z and a cylinder out to radius r + d, whatever the face's sense, so a tray left by deleting
/// a cube's top (the floor a cap facing into the cube, the walls facing out) or a bent flange whose bend faces in
/// towards its axis gets layers that do not meet. The copy makes every face's own normal its oriented one: when the
/// bends face in, the whole sheet is turned over first; then every plane still reversed is turned over (frame
/// (x, -y, -z), sense true, its pcurves made again). The second value: every plane's normal was reversed, so `front`
/// and `back` swap (the side is the one the planes' own normals named). `None` when nothing needs turning,
/// or the faces are not all planes and cylinders, or the bends disagree. A sheet of planes alone is turned only when
/// its senses differ (one sense for all keeps the frame's z as its front).
fn planes_facing_out(sheet: &Body, faces: &[FaceId], tol: f64) -> Option<(Body, bool)> {
    if !faces.iter().all(|&f| matches!(sheet.face(f).surface, Surface::Plane { .. } | Surface::Cylinder { .. })) {
        return None;
    }
    let cyl: Vec<bool> = faces.iter().filter(|&&f| matches!(sheet.face(f).surface, Surface::Cylinder { .. })).map(|&f| sheet.face(f).sense).collect();
    if cyl.iter().any(|&c| c != cyl.first().copied().unwrap_or(true)) {
        return None;
    }
    // a sheet of bends alone keeps the cylinders' own outward normal as its front
    if cyl.len() == faces.len() {
        return None;
    }
    let turn = cyl.first() == Some(&false);
    if cyl.is_empty() {
        let s0 = sheet.face(faces[0]).sense;
        if faces.iter().all(|&f| sheet.face(f).sense == s0) {
            return None;
        }
    } else if !turn && faces.iter().all(|&f| sheet.face(f).sense) {
        return None;
    }
    let mut out = sheet.clone();
    if turn {
        for &f in faces {
            ck_topo::orient::flip_face(&mut out, f);
        }
    }
    for &f in faces {
        if out.face(f).sense {
            continue;
        }
        let Surface::Plane { frame } = out.face(f).surface.clone() else { return None };
        let nf = Frame { o: frame.o, x: frame.x, y: -frame.y, z: -frame.z };
        out.faces[f.idx()].surface = Surface::Plane { frame: nf };
        out.faces[f.idx()].sense = true;
        let surf = out.face(f).surface.clone();
        for l in out.face(f).loops.clone() {
            for c in out.lp(l).coedges.clone() {
                let ed = out.edge(out.coedge(c).edge);
                let pc = ck_geom::pcurve::pcurve_of(&surf, &ed.curve, ed.t0, ed.t1, tol).ok()?;
                out.coedges[c.idx()].pcurve = Some(pc);
            }
        }
    }
    // `front` is the side the planes' own normals point to: when every plane was turned over, so is the side
    let normal_of = |b: &Body, f: FaceId| match &b.face(f).surface {
        Surface::Plane { frame } => Some(frame.z),
        _ => None,
    };
    let all_turned = faces.iter().filter_map(|&f| Some(normal_of(sheet, f)?.dot(normal_of(&out, f)?))).all(|c| c < 0.0);
    Some((out, all_turned))
}

/// Thicken an open sheet into a solid. A sheet of planes, cylinders and cones thickened by layers (not the free-form,
/// revolved or turned builds) is checked against the sheet by [`side_check`], independently of how it was built.
pub fn thicken(sheet: &Body, feature: &str, thickness: f64, side: Side, tol: f64) -> Result<Body, ThickenError> {
    thicken_built(sheet, feature, thickness, side, tol)
}

/// The check every thickened body passes, from the sheet and the result alone: the material lies on one side of the
/// sheet. For each face of the sheet a point inside it, moved half the thickness along the face's oriented normal and
/// against it, is classified against the result: with `front` or `back` exactly one of the two is inside, and it is the
/// same side (along the oriented normal, or against it) for every face; with `both` the points a quarter of the
/// thickness each way are both inside. A body whose faces were moved to different sides (a bend moved to the inside of
/// a sheet whose flats moved to the outside) is refused. Faces where a probe is on the result's boundary, or where both
/// or neither probe is inside (a wall that runs into another part of the sheet), tell nothing and are skipped.
fn side_check(sheet: &Body, out: &Body, thickness: f64, side: Side, tol: f64) -> Result<(), ThickenError> {
    use crate::contain::{Containment, Loc};
    let ptol = tol.max(1e-9 * (1.0 + thickness));
    let cont = Containment::new(out, ptol);
    let depth = match side {
        Side::Both => 0.25 * thickness,
        _ => 0.5 * thickness,
    };
    // (face, which side the material is on: +1 along the oriented normal, -1 against it)
    let mut seen: Vec<(FaceId, i8)> = vec![];
    for f in sheet.face_ids() {
        let Some((p, n)) = crate::draft::interior_point(sheet, f, ptol) else { continue };
        let Some(n) = n.try_normalize() else { continue };
        let (plus, minus) = (cont.classify_point(p + n.scale(depth), ptol), cont.classify_point(p - n.scale(depth), ptol));
        if plus == Loc::On || minus == Loc::On {
            continue;
        }
        let name = sheet.face_id_str(f);
        match side {
            Side::Both => {
                if plus != Loc::In || minus != Loc::In {
                    return Err(ThickenError::detail(
                        "thickenFailed",
                        format!("the thickened body does not hold the sheet's face {name} on both sides (the points {depth:.6} off it either way must be inside); it is not built"),
                    ));
                }
            }
            _ => match (plus, minus) {
                (Loc::In, Loc::Out) => seen.push((f, 1)),
                (Loc::Out, Loc::In) => seen.push((f, -1)),
                (Loc::Out, Loc::Out) => {
                    return Err(ThickenError::detail(
                        "thickenFailed",
                        format!("the thickened body does not lie against the sheet's face {name} (no point {depth:.6} off it on either side is inside); it is not built"),
                    ))
                }
                _ => {}
            },
        }
    }
    if let (Some(&(f0, s0)), Some(&(f1, _))) = (seen.first(), seen.iter().find(|x| x.1 != seen[0].1)) {
        let along = |s: i8| if s > 0 { "along" } else { "against" };
        return Err(ThickenError::detail(
            "thickenFailed",
            format!(
                "the thickened body lies on different sides of the sheet: {} {} its normal, {} {} its normal (the faces were moved to different sides); it is not built",
                sheet.face_id_str(f0),
                along(s0),
                sheet.face_id_str(f1),
                along(-s0)
            ),
        ));
    }
    Ok(())
}

fn thicken_built(sheet: &Body, feature: &str, thickness: f64, side: Side, tol: f64) -> Result<Body, ThickenError> {
    if !(thickness > 0.0) || !thickness.is_finite() {
        return Err(ThickenError::code("invalidValue"));
    }
    let faces: Vec<FaceId> = sheet.face_ids().collect();
    if faces.is_empty() {
        return Err(ThickenError::code("missingReference"));
    }
    if faces.iter().any(|&f| !matches!(sheet.face(f).surface, Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } | Surface::Torus { .. })) {
        return freeform::thicken_freeform(sheet, feature, thickness, side, tol);
    }
    if let Some(r) = revolved::thicken_revolved(sheet, feature, thickness, side) {
        return r;
    }
    if let Some(r) = revolved::thicken_cylinder_to_axis(sheet, feature, thickness, side, tol) {
        return r;
    }
    if let Some(r) = turned::thicken_turned(sheet, feature, thickness, side) {
        return r;
    }
    let given = sheet;
    let normalized = planes_facing_out(sheet, &faces, tol);
    let sheet = normalized.as_ref().map_or(sheet, |(b, _)| b);
    let asked = side;
    let side = match (normalized.as_ref().is_some_and(|(_, t)| *t), side) {
        (true, Side::Front) => Side::Back,
        (true, Side::Back) => Side::Front,
        (_, s) => s,
    };
    let normals: Vec<Vec3> = faces.iter().map(|&f| face_normal(sheet, f)).collect();
    let rims = sheet_rims(sheet, &faces);
    if rims.is_empty() {
        return Err(ThickenError::detail("thickenFailed", "the thickened body is not closed"));
    }

    let layers: Vec<(f64, bool)> = match side {
        Side::Front => vec![(0.0, true), (thickness, false)],
        Side::Back => vec![(0.0, true), (-thickness, false)],
        // both: half the thickness each way (probe: t=2 → layers at ±1)
        Side::Both => vec![(-thickness * 0.5, false), (thickness * 0.5, false)],
    };

    let mut out = Body::new();
    let lump = out.add_lump();
    let shell = out.add_shell(lump);

    // build the smaller-d (material-facing, flipped) layer first
    let order: Vec<usize> = {
        let mut o: Vec<usize> = (0..layers.len()).collect();
        o.sort_by(|&a, &b| layers[a].0.total_cmp(&layers[b].0));
        o
    };
    let mut ls: Vec<Layer> = layers
        .iter()
        .map(|&(d, original)| Layer { d, original, edges: Default::default() })
        .collect();
    let flipped_of = |li: usize| layers[li].0 < layers[1 - li].0 || layers.len() == 1;
    for &li in &order {
        build_layer(&mut out, shell, sheet, &faces, &normals, &rims, &layers, &mut ls, li, flipped_of(li), tol)?;
    }

    // walls: one per open rim edge, in (face order, rim order)
    let mut w = 0u32;
    for &(e, f) in &rims {
        build_wall(&mut out, shell, sheet, &faces, &normals, &ls, e, f, &mut w, feature)?;
    }

    weld_vertices(&mut out, tol);
    for fi in out.face_ids().collect::<Vec<_>>() {
        if matches!(out.face(fi).surface, Surface::Plane { .. }) {
            ck_topo::orient::fix_planar_loops(&mut out, fi);
        }
    }
    // a cone's loops are built from the sheet's and the rim walks, with no promise about their turn about the cone's own
    // normal: the face keeps the sense that makes its outer loop run CCW about the outward normal (planes were
    // repaired above by reordering their loops)
    for fi in out.face_ids().collect::<Vec<_>>() {
        if matches!(out.face(fi).surface, Surface::Cone { .. } | Surface::Cylinder { .. }) && !ck_topo::orient::loops_consistent(&out, fi) {
            let sense = out.face(fi).sense;
            out.faces[fi.idx()].sense = !sense;
        }
    }
    ck_topo::orient::orient_body(&mut out);
    for e in out.edge_ids() {
        if out.edge_coedges(e).len() != 2 {
            if std::env::var("CK_THICKEN_DEBUG").is_ok() {
                eprintln!("DBG open edge {} coedges {:?}", e.idx(), out.edge_coedges(e).iter().map(|&c| (c.idx(), out.coedge_face(c).idx())).collect::<Vec<_>>());
            }
            return Err(ThickenError::detail(
                "thickenFailed",
                format!(
                    "the thickened body is not closed: an edge is used by {} face(s) instead of 2 (offset boundary vertices did not weld within tolerance {tol:e}); hint: this happens for sheets that are extremely large or small, or thicknesses extremely small, relative to the model tolerance: rescale the sheet or use a thickness of at least a few tolerances",
                    out.edge_coedges(e).len()
                ),
            ));
        }
    }
    let vol = ck_topo::mass::signed_volume(&out, &out.face_ids().collect::<Vec<_>>());
    if std::env::var("CK_THICKEN_DEBUG").is_ok() {
        eprintln!("DBG vol={vol} faces={}", out.num_faces());
    }
    if (!vol.is_finite() || vol <= 0.0) && std::env::var("CK_THICKEN_DEBUG").is_err() {
        return Err(ThickenError::detail(
            "thickenFailed",
            format!("the thickened body has no positive volume ({vol:e}); hint: reduce the thickness, or flip `side`, so the offset does not pass through the sheet's own geometry"),
        ));
    }
    // (the side the caller asked for, before the turn-over of `planes_facing_out` swapped it)
    side_check(given, &out, thickness, asked, tol)?;
    Ok(out)
}

/// Variable thickness along a world direction: linear between 2..=6 stops.
///
/// The wire form is `thicknessAt {along: [x, y, z], stops: [[s, t], ...]}`: the
/// thickness at a sheet point `p` is the stop list interpolated at `s = p·â`
/// (`â` the unit `along`), clamped to the first and last stop — a margin sample
/// past the sheet keeps the end thickness. A blade lofted along `z` tapers root
/// to tip with `along: [0, 0, 1]` and stops `[[z0, t0], [z1, t1]]`. A stop list
/// whose stops all share one thickness is [`ThicknessRamp::const_value`], and
/// the thickened body is then exactly the constant-thickness one.
#[derive(Debug, Clone)]
pub struct ThicknessRamp {
    along: Vec3,
    stops: Vec<(f64, f64)>,
}

impl ThicknessRamp {
    /// `invalidValue` (with a hint) for a stop list the kernel cannot use: not
    /// 2..=6 stops, a zero direction, a non-finite number, a non-positive
    /// thickness, or stops that do not ascend.
    pub fn new(along: Vec3, stops: Vec<(f64, f64)>) -> Result<Self, ThickenError> {
        let bad = |detail: String, hint: &str| ThickenError::hint("invalidValue", detail, hint);
        let Some(dir) = along.try_normalize() else {
            return Err(bad(
                "thicknessAt.along must be a non-zero direction".into(),
                "give the direction the thickness varies along, for example [0,0,1] for a ramp along z (root to tip of a blade lofted along z)",
            ));
        };
        if !(2..=6).contains(&stops.len()) {
            return Err(bad(
                format!("thicknessAt has {} stop(s); a ramp needs 2 to 6", stops.len()),
                "list [s, thickness] pairs ascending in s: two for a linear ramp (root and tip), up to six for a shaped one",
            ));
        }
        for &(s, t) in &stops {
            if !s.is_finite() || !t.is_finite() {
                return Err(bad(
                    format!("thicknessAt stop [{s}, {t}] is not finite"),
                    "every stop is [s, thickness] with finite numbers",
                ));
            }
            if !(t > 0.0) {
                return Err(bad(
                    format!("thicknessAt stop at s={s} has thickness {t}; thickness must be positive"),
                    "use a positive thickness at every stop: a wall cannot be zero or negative",
                ));
            }
        }
        for w in stops.windows(2) {
            if w[1].0 <= w[0].0 {
                return Err(bad(
                    "thicknessAt stops must ascend along `along`".into(),
                    "sort the stops by s ascending and do not repeat an s",
                ));
            }
        }
        Ok(ThicknessRamp { along: dir, stops })
    }

    /// The stop parameter of a point (`p·â`).
    pub fn project(&self, p: Vec3) -> f64 {
        p.dot(self.along)
    }

    /// The thickness at a point: the stops interpolated at `p·â`, clamped to
    /// the first and last stop (the sheet's extent is refused separately).
    pub fn at(&self, p: Vec3) -> f64 {
        let s = self.project(p);
        let st = &self.stops;
        if s <= st[0].0 {
            return st[0].1;
        }
        if s >= st[st.len() - 1].0 {
            return st[st.len() - 1].1;
        }
        for w in st.windows(2) {
            if s <= w[1].0 {
                return w[0].1 + (s - w[0].0) / (w[1].0 - w[0].0) * (w[1].1 - w[0].1);
            }
        }
        st[st.len() - 1].1
    }

    /// `Some(t)` when every stop shares one thickness: the result is then the
    /// constant-thickness body, bit for bit.
    pub fn const_value(&self) -> Option<f64> {
        self.stops.windows(2).all(|w| w[0].1 == w[1].1).then_some(self.stops[0].1)
    }

    /// The largest stop thickness (messages and limits are phrased in it).
    pub fn max(&self) -> f64 {
        self.stops.iter().map(|x| x.1).fold(0.0f64, f64::max)
    }

    /// The covered range of `p·â`.
    pub fn span(&self) -> (f64, f64) {
        (self.stops[0].0, self.stops[self.stops.len() - 1].0)
    }

    /// The unit direction the thickness varies along.
    pub fn along(&self) -> Vec3 {
        self.along
    }
}

/// Thicken a sheet whose thickness varies along a world direction, linear
/// between the ramp's stops. The offset of every point of the sheet (edges,
/// rim walls and the layer surfaces alike) is its own local thickness along
/// the face normal, so a blade tapers root to tip; creases miter at the local
/// thickness and the walls run along the varying normals. A constant ramp is
/// [`thicken`] itself, bit-identical. The stops must cover the sheet.
pub fn thicken_variable(sheet: &Body, feature: &str, ramp: &ThicknessRamp, side: Side, tol: f64) -> Result<Body, ThickenError> {
    let faces: Vec<FaceId> = sheet.face_ids().collect();
    if faces.is_empty() {
        return Err(ThickenError::code("missingReference"));
    }
    if let Some(t) = ramp.const_value() {
        return thicken(sheet, feature, t, side, tol);
    }
    let (s0, s1) = ramp.span();
    let (lo, hi) = sheet_s_range(sheet, &faces, ramp);
    let eps = 1e-6 * (s1 - s0).max(1.0);
    if lo < s0 - eps || hi > s1 + eps {
        let a = ramp.along();
        return Err(ThickenError::hint(
            "invalidValue",
            format!(
                "the thicknessAt stops cover {:.6}..{:.6} along [{}, {}, {}], but the sheet spans {:.6}..{:.6}",
                s0, s1, a.x, a.y, a.z, lo, hi
            ),
            "the ramp must cover the whole sheet: add a stop at each end of the sheet along the direction",
        ));
    }
    freeform::thicken_freeform_by(sheet, feature, &|p| ramp.at(p), ramp.max(), true, side, tol).map_err(|mut e| {
        if e.code == "offsetTooLarge" && e.hint.is_none() {
            e.hint = Some(match &e.limit {
                Some(l) => format!(
                    "reduce the thicknessAt stops to at most {:.2} mm on this side, or thicken the other way",
                    l.max_thickness
                ),
                None => "reduce the thicknessAt stops on this side, or thicken the other way".into(),
            });
        }
        e
    })
}

/// The range of `p·ramp.along()` over the sheet: its vertices, samples along
/// every edge, and a coarse grid over every face (a curved face's interior can
/// reach past its own boundary along the direction).
fn sheet_s_range(sheet: &Body, faces: &[FaceId], ramp: &ThicknessRamp) -> (f64, f64) {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    let mut see = |p: Vec3| {
        let s = ramp.project(p);
        lo = lo.min(s);
        hi = hi.max(s);
    };
    for v in sheet.vertex_ids() {
        see(sheet.vertex(v).p);
    }
    for e in sheet.edge_ids().collect::<Vec<_>>() {
        let ed = sheet.edge(e);
        for k in 0..=16 {
            see(ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / 16.0));
        }
    }
    for &f in faces {
        let s = &sheet.face(f).surface;
        // the (u, v) box of the face's own boundary samples, then a coarse grid over it
        let mut bu = (f64::INFINITY, f64::NEG_INFINITY);
        let mut bv = (f64::INFINITY, f64::NEG_INFINITY);
        for &l in &sheet.face(f).loops {
            if !sheet.lp(l).alive {
                continue;
            }
            for &c in &sheet.lp(l).coedges {
                if !sheet.coedge(c).alive {
                    continue;
                }
                let ed = sheet.edge(sheet.coedge(c).edge);
                for k in 0..=8 {
                    let t = ed.t0 + (ed.t1 - ed.t0) * k as f64 / 8.0;
                    let (u, v, _) = s.closest_point(ed.curve.eval(t));
                    bu = (bu.0.min(u), bu.1.max(u));
                    bv = (bv.0.min(v), bv.1.max(v));
                }
            }
        }
        if !bu.0.is_finite() || !bv.0.is_finite() {
            continue;
        }
        let ((du0, du1), (dv0, dv1)) = s.domain();
        let (u0, u1) = (bu.0.max(du0).min(du1), bu.1.max(du0).min(du1));
        let (v0, v1) = (bv.0.max(dv0).min(dv1), bv.1.max(dv0).min(dv1));
        if !(u1 > u0 && v1 > v0) {
            continue;
        }
        for i in 0..=4 {
            for j in 0..=4 {
                let p = s.eval(u0 + (u1 - u0) * i as f64 / 4.0, v0 + (v1 - v0) * j as f64 / 4.0);
                see(p);
            }
        }
    }
    (lo, hi)
}

/// Build one layer: edges in sheet edge order, then faces with loops.
#[allow(clippy::too_many_arguments)]
fn build_layer(
    out: &mut Body,
    shell: ShellId,
    sheet: &Body,
    faces: &[FaceId],
    normals: &[Vec3],
    rims: &[(EdgeId, FaceId)],
    layers: &[(f64, bool)],
    ls: &mut [Layer],
    li: usize,
    flipped: bool,
    tol: f64,
) -> Result<(), ThickenError> {
    let d = ls[li].d;

    // edge images (sheet edge -> (curve, t0, t1))
    let mut images: std::collections::HashMap<EdgeId, (Curve, f64, f64)> = Default::default();
    if ls[li].original {
        for e in sheet.edge_ids().collect::<Vec<_>>() {
            if !sheet.edge(e).alive {
                continue;
            }
            let se = sheet.edge(e);
            images.insert(e, (se.curve.clone(), se.t0, se.t1));
        }
    } else {
        // shared edges: miter segments between the two offset planes
        let mut shared_miter: std::collections::HashMap<EdgeId, (Vec3, Vec3)> = Default::default();
        for e in sheet.edge_ids().collect::<Vec<_>>() {
            if !sheet.edge(e).alive {
                continue;
            }
            let fs = sheet.edge_faces(e);
            if fs.len() != 2 {
                continue;
            }
            let (Some(fi), Some(gi)) = (faces.iter().position(|&x| x == fs[0]), faces.iter().position(|&x| x == fs[1])) else {
                return Err(ThickenError::code("thickenFailed"));
            };
            let se = sheet.edge(e);
            let pm = se.curve.eval(0.5 * (se.t0 + se.t1));
            let (nf, ng) = (normal_at(sheet, fs[0], pm, normals[fi]), normal_at(sheet, fs[1], pm, normals[gi]));
            let Some(disp) = miter_disp(nf, ng, d) else {
                return Err(ThickenError::code("thickenReach"));
            };
            let a = se.curve.eval(se.t0) + disp;
            let b = se.curve.eval(se.t1) + disp;
            shared_miter.insert(e, (a, b));
            images.insert(e, (Curve::line_through(a, b), 0.0, (b - a).len()));
        }
        corner_miters(sheet, faces, normals, d, &mut shared_miter, &mut images);
        // open edges: translated, extended to the miter lines at corners
        // that touch a shared edge. Closed rims of quadric faces offset to
        // a new closed curve (cylinder: radius r+d) instead of translating.
        for &(e, f) in rims {
            if images.contains_key(&e) {
                continue;
            }
            let se = sheet.edge(e);
            let closed_edge = se.curve.eval(se.t0).dist(se.curve.eval(se.t1)) < 1e-9;
            match (&se.curve, &sheet.face(f).surface) {
                (Curve::Circle { frame, r }, Surface::Cylinder { .. }) if closed_edge => {
                    images.insert(e, (Curve::Circle { frame: frame.clone(), r: r + d }, se.t0, se.t1));
                    continue;
                }
                // an arc of the bend's section (the end of a bent flange): the same arc at radius r + d, its ends on the
                // miter lines of the flats beside it
                (Curve::Circle { frame, r }, Surface::Cylinder { frame: cf, r: cr })
                    if frame.z.cross(cf.z).len() < 1e-9 && (frame.o - cf.o).cross(cf.z).len() < 1e-9 * (1.0 + cr) && (r - cr).abs() < 1e-9 * (1.0 + cr) =>
                {
                    images.insert(e, (Curve::Circle { frame: frame.clone(), r: r + d }, se.t0, se.t1));
                    continue;
                }
                _ => {}
            }
            let Some(fi) = faces.iter().position(|&x| x == f) else {
                return Err(ThickenError::code("thickenFailed"));
            };
            extend_open_edge(sheet, f, e, normals[fi], d, faces, normals, &shared_miter, &mut images, tol)?;
        }
        // a cylinder's seam (two coedges, one face) moves radially with the surface
        for e in sheet.edge_ids().collect::<Vec<_>>() {
            if !sheet.edge(e).alive || images.contains_key(&e) || !sheet.is_seam(e) {
                continue;
            }
            let Some(&f) = sheet.edge_faces(e).first() else { continue };
            let Surface::Cylinder { frame, .. } = &sheet.face(f).surface else { continue };
            let se = sheet.edge(e);
            let delta = surface_offset(sheet, f, d);
            let radial = |p: Vec3| {
                let v = p - closest_axis_point(frame, p);
                if v.len() < 1e-12 { v } else { v.normalize().scale(delta) }
            };
            let (p0, p1) = (se.curve.eval(se.t0), se.curve.eval(se.t1));
            let (a, b) = (p0 + radial(p0), p1 + radial(p1));
            if (b - a).len() < 1e-12 {
                return Err(ThickenError::detail("offsetTooLarge", "the offset collapses the cylinder's seam edge"));
            }
            images.insert(e, (Curve::line_through(a, b), 0.0, (b - a).len()));
        }
    }

    // edges in sheet edge order
    for e in sheet.edge_ids().collect::<Vec<_>>() {
        if !sheet.edge(e).alive {
            continue;
        }
        let Some(&(ref curve, t0, t1)) = images.get(&e) else {
            // every live sheet edge must have an image (shared miter, rim, or cylinder seam)
            return Err(ThickenError::detail(
                "thickenFailed",
                format!(
                    "a sheet edge of {} has no offset image ({} face(s), {} coedge(s)): the sheet has a non-manifold or dangling edge; thicken needs a manifold open sheet",
                    sheet.edge_faces(e).first().map(|&f| sheet.face_id_str(f)).unwrap_or_else(|| "the sheet".into()),
                    sheet.edge_faces(e).len(),
                    sheet.edge_coedges(e).len()
                ),
            ));
        };
        let v0 = out.add_vertex(curve.eval(t0));
        let v1 = out.add_vertex(curve.eval(t1));
        let ne = out.add_edge(curve.clone(), t0, t1, v0, v1);
        ls[li].edges.insert(e, ne);
    }
    // merge duplicate corner vertices before chaining loops
    weld_vertices(out, tol);

    // faces
    for (fi, &f) in faces.iter().enumerate() {
        let surface = if ls[li].original {
            sheet.face(f).surface.clone()
        } else {
            match offset_surface(&sheet.face(f).surface, surface_offset(sheet, f, d)) {
                Some(s) => s,
                None if !matches!(sheet.face(f).surface, Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } | Surface::Torus { .. }) => {
                    // not a curvature failure: thicken only offsets analytic sheets, a free-form
                    // (B-spline) sheet has no offset here at any thickness
                    return Err(ThickenError::detail(
                        "offsetUnsupported",
                        format!(
                            "{}: thicken does not offset free-form (B-spline) sheets yet, at any thickness; close the surface into a solid (cap the ends, or loft closed sections) and use shell",
                            sheet.face_id_str(f)
                        ),
                    ));
                }
                None => {
                    return Err(ThickenError::detail(
                        "offsetTooLarge",
                        "the offset passes the surface's centre of curvature",
                    ))
                }
            }
        };
        // periodic faces with two closed-ring boundaries get a seam rail
        // (like ck-topo revolves): one loop [ring0, seam, ring1, seam] with
        // uv pcurves, so mass/orientation integrate the closed uv strip.
        let loops: Vec<ck_topo::body::LoopId> =
            sheet.face(f).loops.iter().copied().filter(|&l| sheet.lp(l).alive).collect();
        let seamable = matches!(surface, Surface::Cylinder { .. })
            && loops.len() == 2
            && loops.iter().all(|&l| {
                let cs: Vec<_> = sheet.lp(l).coedges.iter().filter(|&&c| sheet.coedge(c).alive).collect();
                cs.len() == 1 && {
                    ls[li].edges.get(&sheet.coedge(*cs[0]).edge).is_some_and(|ne| {
                        let e = &out.edges[ne.idx()];
                        e.curve.eval(e.t0).dist(e.curve.eval(e.t1)) < 1e-9
                    })
                }
            });
        let mut nf: Option<FaceId> = None;
        if seamable {
            let mut name = sheet.face(f).name.clone();
            name.region = Some(layer_suffix(layers, li, normals[fi]));
            let nfi = out.add_face(shell, surface.clone(), sheet.face(f).sense != flipped, name);
            let Surface::Cylinder { frame, .. } = &surface else { unreachable!() };
            let ring_edges: Vec<EdgeId> = loops
                .iter()
                .map(|&l| {
                    let c = sheet.lp(l).coedges.iter().find(|&&c| sheet.coedge(c).alive).ok_or_else(|| ThickenError::code("thickenFailed"))?;
                    layer_edge(ls, li, sheet, sheet.coedge(*c).edge)
                })
                .collect::<Result<_, _>>()?;
            let tau = std::f64::consts::TAU;
            let vs: Vec<f64> = ring_edges
                .iter()
                .map(|&ne| (out.edges[ne.idx()].curve.eval(out.edges[ne.idx()].t0) - frame.o).dot(frame.z))
                .collect();
            let rim_pc = |v: f64| ck_geom::curve2::Curve2::Line { o: ck_geom::Vec2::new(0.0, v), d: ck_geom::Vec2::new(1.0, 0.0) };
            // seam rail between the rings' start vertices
            let p0 = out.edges[ring_edges[0].idx()].curve.eval(out.edges[ring_edges[0].idx()].t0);
            let p1 = out.edges[ring_edges[1].idx()].curve.eval(out.edges[ring_edges[1].idx()].t0);
            let (Some(v0), Some(v1)) = (
                out.vertex_ids().find(|&v| out.vertex(v).p.dist(p0) <= 1e-9),
                out.vertex_ids().find(|&v| out.vertex(v).p.dist(p1) <= 1e-9),
            ) else {
                return Err(ThickenError::code("thickenFailed"));
            };
            let seam = out.add_edge(Curve::line_through(p0, p1), 0.0, (p1 - p0).len(), v0, v1);
            let up_pc = ck_geom::curve2::Curve2::Line { o: ck_geom::Vec2::new(tau, vs[0]), d: ck_geom::Vec2::new(0.0, 1.0) };
            let down_pc = ck_geom::curve2::Curve2::Line { o: ck_geom::Vec2::new(0.0, vs[0]), d: ck_geom::Vec2::new(0.0, 1.0) };
            let nloop = out.add_loop(nfi);
            let r = flipped;
            out.add_coedge(nloop, ring_edges[0], r, Some(rim_pc(vs[0])));
            out.add_coedge(nloop, seam, r, Some(up_pc));
            out.add_coedge(nloop, ring_edges[1], !r, Some(rim_pc(vs[1])));
            out.add_coedge(nloop, seam, !r, Some(down_pc));
            continue;
        }
        for &lid in &loops {
            if nf.is_none() {
                let mut name = sheet.face(f).name.clone();
                name.region = Some(layer_suffix(layers, li, normals[fi]));
                nf = Some(out.add_face(shell, surface.clone(), sheet.face(f).sense != flipped, name));
            }
            let nloop = out.add_loop(nf.unwrap());
            // a loop holding a cylinder seam keeps the sheet's own order and directions: the seam is walked twice
            // and the closed rings have no end vertices to chain by, so head-to-tail chaining cannot orient them
            let has_seam = sheet.lp(lid).coedges.iter().any(|&c| sheet.coedge(c).alive && sheet.is_seam(sheet.coedge(c).edge));
            if ls[li].original || has_seam {
                // a flipped layer runs the loop backwards: reverse the coedge
                // order as well as each direction so the loop still chains
                let cl = &sheet.lp(lid).coedges;
                let ordered: Vec<_> = if flipped { cl.iter().rev().copied().collect() } else { cl.to_vec() };
                for cid in ordered {
                    let co = sheet.coedge(cid);
                    if !co.alive {
                        continue;
                    }
                    let ne = layer_edge(ls, li, sheet, co.edge)?;
                    out.add_coedge(nloop, ne, co.rev != flipped, co.pcurve.clone());
                }
            } else {
                // extensions/trims change the edges' extents: re-chain the
                // loop head-to-tail from the image edges. Loops of closed
                // rings (periodic faces) chain trivially.
                let all_closed = sheet
                    .lp(lid)
                    .coedges
                    .iter()
                    .filter(|&&c| sheet.coedge(c).alive)
                    .all(|&c| {
                        ls[li].edges.get(&sheet.coedge(c).edge).is_some_and(|ne| {
                            let e = &out.edges[ne.idx()];
                            e.curve.eval(e.t0).dist(e.curve.eval(e.t1)) < 1e-9
                        })
                    });
                if all_closed {
                    let loop_i = out.face(nf.unwrap()).loops.len() - 1;
                    for &c in &sheet.lp(lid).coedges {
                        if sheet.coedge(c).alive {
                            out.add_coedge(nloop, layer_edge(ls, li, sheet, sheet.coedge(c).edge)?, (loop_i % 2 == 1) != flipped, None);
                        }
                    }
                    continue;
                }
                let mut used: Vec<(EdgeId, bool)> = Vec::new();
                let mut remaining: Vec<EdgeId> = sheet
                    .lp(lid)
                    .coedges
                    .iter()
                    .filter(|&&c| sheet.coedge(c).alive)
                    .map(|&c| layer_edge(ls, li, sheet, sheet.coedge(c).edge))
                    .collect::<Result<_, _>>()?;
                if remaining.is_empty() {
                    continue;
                }
                let first = remaining.swap_remove(0);
                used.push((first, false));
                // the first edge may need to run reversed for the chain
                if !remaining.iter().any(|&x| out.edge(x).v0 == out.edge(used[0].0).v1 || out.edge(x).v1 == out.edge(used[0].0).v1) {
                    used[0].1 = true;
                }
                while !remaining.is_empty() {
                    let tail = edge_end(out, *used.last().unwrap());
                    // a seam is walked twice: after walking it, do not walk straight back along it
                    let last = used.last().map(|u| u.0);
                    let touches = |x: EdgeId| out.edge(x).v0 == tail || out.edge(x).v1 == tail;
                    let Some(nxt) = remaining.iter().position(|&x| touches(x) && Some(x) != last).or_else(|| remaining.iter().position(|&x| touches(x))) else {
                        return Err(ThickenError::detail(
                            "thickenFailed",
                            "the offset boundary of a sheet face does not chain into a closed loop; the sheet's boundary edges are not connected end to end (hint: thicken needs a face whose boundary is a single closed loop per hole)",
                        ));
                    };
                    let ne = remaining.swap_remove(nxt);
                    let fwd = out.edge(ne).v0 == tail;
                    used.push((ne, !fwd));
                }
                for (ne, rev) in used {
                    out.add_coedge(nloop, ne, rev, None);
                }
            }
        }
    }

    Ok(())
}

/// The layer's image of a sheet edge, or a structured error when the layer has none.
fn layer_edge(ls: &[Layer], li: usize, sheet: &Body, e: EdgeId) -> Result<EdgeId, ThickenError> {
    ls[li].edges.get(&e).copied().ok_or_else(|| {
        let face = sheet.edge_faces(e).first().map(|&f| sheet.face_id_str(f)).unwrap_or_else(|| "the sheet".into());
        ThickenError::detail("thickenFailed", format!("{face}: a boundary edge has no offset image in this layer; the sheet topology is not supported by thicken"))
    })
}

/// Walk-end vertex of an edge traversed `rev` (false = v0→v1).
fn edge_end(b: &Body, (e, rev): (EdgeId, bool)) -> VertexId {
    if rev {
        b.edge(e).v0
    } else {
        b.edge(e).v1
    }
}

/// Image of one open rim edge: translated by `d·nf`, its ends carried onto the layer's corners —
/// the miter image of a crease the end sits on (shared with the crease's own image, so the three
/// edges meet in one vertex), the plain normal offset where there is no crease.
#[allow(clippy::too_many_arguments)]
fn extend_open_edge(
    sheet: &Body,
    f: FaceId,
    e: EdgeId,
    nf: Vec3,
    d: f64,
    faces: &[FaceId],
    normals: &[Vec3],
    shared_miter: &std::collections::HashMap<EdgeId, (Vec3, Vec3)>,
    images: &mut std::collections::HashMap<EdgeId, (Curve, f64, f64)>,
    tol: f64,
) -> Result<(), ThickenError> {
    let se = sheet.edge(e);
    // A stand-alone cylinder patch (no neighbour sheet face): its rim offsets radially, so the offset
    // face's boundary lies on the offset cylinder. A plain translation by the mid-patch normal leaves
    // arcs and end lines off the surface (the display mesh then fills with sliver triangles).
    if let Surface::Cylinder { frame, r } = &sheet.face(f).surface {
        let stand_alone = sheet.face(f).loops.iter().filter(|&&l| sheet.lp(l).alive).all(|&l| {
            sheet.lp(l).coedges.iter().all(|&c| !sheet.coedge(c).alive || sheet.edge_faces(sheet.coedge(c).edge).len() == 1)
        });
        if stand_alone {
            if let Some(img) = offset_cylinder_rim(&se.curve, se.t0, se.t1, frame, *r, d, tol) {
                images.insert(e, img);
                return Ok(());
            }
        }
    }
    // A rim circle of a cone patch moves onto the offset cone: the centre slides along the axis and the radius
    // changes by the normal's components (the patch's other boundary edges are generators of the same cone, which
    // end exactly on the offset circles, so there is no corner to extend).
    if let (Some((frame, _)), Curve::Circle { frame: cf, r: rc }) = (cone_like(sheet, f), &se.curve) {
        let frame = &frame;
        let coaxial = cf.z.cross(frame.z).len() < 1e-9 && (cf.o - frame.o).cross(frame.z).len() < 1e-7 * (1.0 + rc);
        let neighbours_same = [se.t0, se.t1].iter().all(|&t| {
            let p = se.curve.eval(t);
            sheet.face(f).loops.iter().filter(|&&l| sheet.lp(l).alive).all(|&l| {
                sheet.lp(l).coedges.iter().all(|&c| {
                    let co = sheet.coedge(c);
                    if !co.alive || co.edge == e {
                        return true;
                    }
                    let e2 = sheet.edge(co.edge);
                    let near = e2.curve.eval(e2.t0).dist(p) <= tol || e2.curve.eval(e2.t1).dist(p) <= tol;
                    !near || sheet.edge_faces(co.edge).iter().all(|&g| g == f || same_cone(&sheet.face(f).surface, &sheet.face(g).surface) || same_cylinder(&sheet.face(f).surface, &sheet.face(g).surface))
                })
            })
        });
        if coaxial && neighbours_same {
            let p = se.curve.eval(se.t0);
            let n = normal_at(sheet, f, p, nf);
            let rad = radial_of(frame, p);
            let r2 = rc + d * n.dot(rad);
            if !(r2 > 1e-9) {
                return Err(ThickenError::detail("offsetTooLarge", "the offset passes the surface's centre of curvature"));
            }
            let nf_ = Frame { o: cf.o + frame.z.scale(d * n.dot(frame.z)), ..cf.clone() };
            images.insert(e, (Curve::Circle { frame: nf_, r: r2 }, se.t0, se.t1));
            return Ok(());
        }
    }
    let (translated, t0x, t1x) = translate_curve(&se.curve, se.t0, se.t1, nf.scale(d));
    // the layer's corners at the rim's ends: the plain normal offset of the sheet's corner until a
    // crease's miter says otherwise (the image must share its vertex with the crease's image)
    let mut corners = [translated.eval(t0x), translated.eval(t1x)];
    let mut cornered = [false, false];
    for end in [0usize, 1] {
        let te = if end == 0 { se.t0 } else { se.t1 };
        let p = se.curve.eval(te);
        let u = {
            let q = se.curve.eval(if end == 0 { se.t1 } else { se.t0 });
            let u = q - p;
            let l = u.len();
            (l > 1e-12).then(|| u.scale(1.0 / l))
        };
        let Some(u) = u else { continue };
        // the face's shared edge at this corner (the neighbour)
        let mut other_shared: Option<EdgeId> = None;
        'outer: for &lid in &sheet.face(f).loops {
            if !sheet.lp(lid).alive {
                continue;
            }
            for &cid in &sheet.lp(lid).coedges {
                let co = sheet.coedge(cid);
                if !co.alive || co.edge == e {
                    continue;
                }
                let e2 = sheet.edge(co.edge);
                let near = e2.curve.eval(e2.t0).dist(p) <= tol || e2.curve.eval(e2.t1).dist(p) <= tol;
                if near && sheet.edge_faces(co.edge).len() == 2 {
                    other_shared = Some(co.edge);
                    break 'outer;
                }
            }
        }
        let Some(se2) = other_shared else { continue };
        let Some(g) = sheet.edge_faces(se2).iter().copied().find(|&g| g != f) else {
            return Err(ThickenError::code("thickenFailed"));
        };
        let Some(gi) = faces.iter().position(|&x| x == g) else {
            return Err(ThickenError::code("thickenFailed"));
        };
        let ng = normals[gi];
        let (ma, mb) = shared_miter[&se2];
        // The rim's end sitting on an end of the shared edge: its corner is that end's miter
        // image, so the rim's image, the crease's image and the neighbour's rim image all carry
        // the same sheet corner. Solving the two offset planes for the corner misses that vertex
        // by the shift along the crease (the corner of a sheet whose sections are not perpendicular
        // to their rails), which is what the original reports as `thickenReach`.
        let s2 = sheet.edge(se2);
        let d0 = s2.curve.eval(s2.t0).dist(p);
        let d1 = s2.curve.eval(s2.t1).dist(p);
        let q = if d0 <= tol || d1 <= tol {
            if d0 <= d1 { ma } else { mb }
        } else {
            let denom = u.dot(ng);
            if denom.abs() < 1e-9 {
                return Err(ThickenError::code("thickenReach"));
            }
            // the translated rim meets the neighbour's offset plane (the start point is already
            // offset by nf·d, which contributes ng·nf·d there)
            let s = (plane_const(&sheet.face(g).surface, ng) + d - ng.dot(p) - d * ng.dot(nf)) / denom;
            let q = p + nf.scale(d) + u.scale(s);
            // q must lie within the neighbour pair's miter segment
            let along = (mb - ma).normalize();
            let sq = (q - ma).dot(along);
            let len = (mb - ma).len();
            if sq < -tol || sq > len + tol {
                return Err(ThickenError::detail("thickenReach", "the offset reaches past a face"));
            }
            q
        };
        corners[end] = q;
        cornered[end] = true;
    }
    // the image: the translated rim when its corners are the plain offsets (the usual case), else
    // the straight edge between the two corners (a straight rim) or the corrections blended along
    // a curved one, so the rim's ends land exactly on the crease's miter corners
    let (curve, t0, t1) = if !cornered[0] && !cornered[1] {
        (translated, t0x, t1x)
    } else {
        let e0 = corners[0] - translated.eval(t0x);
        let e1 = corners[1] - translated.eval(t1x);
        if e0.len() <= tol && e1.len() <= tol {
            (translated, t0x, t1x)
        } else if matches!(translated, Curve::Line { .. }) {
            let (a, b) = (corners[0], corners[1]);
            if (b - a).len() < 1e-9 {
                return Err(ThickenError::detail("thickenTooThick", "an edge vanishes"));
            }
            (Curve::line_through(a, b), 0.0, (b - a).len())
        } else {
            blend_rim(&translated, t0x, t1x, e0, e1, tol)?
        }
    };
    images.insert(e, (curve, t0, t1));
    Ok(())
}

/// A curved rim edge whose ends are shifted onto their miter corners: the corrections `e0`, `e1`
/// blended linearly along the translated curve, refit until the interpolant follows the points.
fn blend_rim(c: &Curve, t0: f64, t1: f64, e0: Vec3, e1: Vec3, tol: f64) -> Result<(Curve, f64, f64), ThickenError> {
    let point = |s: f64| c.eval(t0 + (t1 - t0) * s) + e0.scale(1.0 - s) + e1.scale(s);
    let mut n = 16usize;
    loop {
        let pts: Vec<Vec3> = (0..=n).map(|k| point(k as f64 / n as f64)).collect();
        let fitted = ck_geom::fit::interpolate(&pts, 3, ck_geom::fit::Param::ChordLength)
            .map_err(|m| ThickenError::detail("offsetUnsupported", format!("rim fit: {m}")))?;
        let (a, b) = fitted.domain();
        let mut dev = 0.0f64;
        for k in 0..n {
            let exact = point((k as f64 + 0.5) / n as f64);
            dev = dev.max(fitted.eval(fitted.closest_param(exact)).dist(exact));
        }
        if dev <= tol.max(2e-6) || n >= 512 {
            return Ok((Curve::BSpline(fitted), a, b));
        }
        n *= 2;
    }
}

/// Merge coincident vertices (miter corners) and kill leftovers.
fn weld_vertices(b: &mut Body, tol: f64) {
    let ids: Vec<VertexId> = b.vertex_ids().collect();
    let n = ids.len();
    let mut parent: Vec<usize> = (0..n).collect();
    for i in 0..n {
        for j in (i + 1)..n {
            if b.vertex(ids[i]).p.dist(b.vertex(ids[j]).p) <= tol {
                let (mut a, mut c) = (i, j);
                while parent[a] != a {
                    a = parent[a];
                }
                while parent[c] != c {
                    c = parent[c];
                }
                if a != c {
                    parent[c] = a;
                }
            }
        }
    }
    let root = |mut x: usize, p: &[usize]| {
        while p[x] != x {
            x = p[x];
        }
        x
    };
    let roots: Vec<usize> = (0..n).map(|i| root(i, &parent)).collect();
    for i in 0..n {
        if roots[i] == i {
            continue;
        }
        let v = ids[i];
        let target = ids[roots[i]];
        for e in b.edge_ids().collect::<Vec<_>>() {
            if b.edge(e).v0 == v {
                b.edge_mut(e).v0 = target;
            }
            if b.edge(e).v1 == v {
                b.edge_mut(e).v1 = target;
            }
        }
        b.vertex_mut(v).alive = false;
    }
}

/// One wall: strip/annulus between the two layers' images of the rim edge.
/// The loop walks the first layer's edge (CCW about the outward normal
/// `u × nf`), then the connector, the second layer's edge reversed, the
/// connector back — this pins the connector creation order to the oracle.
#[allow(clippy::too_many_arguments)]
fn build_wall(
    out: &mut Body,
    shell: ShellId,
    sheet: &Body,
    faces: &[FaceId],
    normals: &[Vec3],
    ls: &[Layer],
    e: EdgeId,
    f: FaceId,
    w: &mut u32,
    feature: &str,
) -> Result<(), ThickenError> {
    let img: Vec<EdgeId> = (0..ls.len()).map(|li| layer_edge(ls, li, sheet, e)).collect::<Result<_, _>>()?;
    let (ca, cb, ta0, ta1, tb0, tb1) = {
        let (ea, eb) = (&out.edges[img[0].idx()], &out.edges[img[1].idx()]);
        (ea.curve.clone(), eb.curve.clone(), ea.t0, ea.t1, eb.t0, eb.t1)
    };
    let p00 = ca.eval(ta0);
    let p01 = ca.eval(ta1);
    let p10 = cb.eval(tb0);
    let p11 = cb.eval(tb1);
    let closed = p00.dist(p01) < 1e-9 && p10.dist(p11) < 1e-9;

    let name =
        FaceName { feature: feature.into(), role: Role::Other(format!("W{}", w)), region: None, suffix: String::new() };
    *w += 1;

    if closed {
        if let Some(()) = closed_tube_wall(out, shell, &ca, &cb, (ta0, ta1), (tb0, tb1), (img[0], img[1]), &name) {
            return Ok(());
        }
        // annulus wall: plane through both circles, frame aligned with the
        // circles', exact uv circle pcurves (the projection fallback's
        // 48-gon loses ~0.3%)
        let (fa, ra, rb) = match (&ca, &cb) {
            (Curve::Circle { frame: fa, r: ra }, Curve::Circle { r: rb, .. }) => (fa, *ra, *rb),
            _ => return Err(ThickenError::code("thickenFailed")),
        };
        let frame = Frame { o: fa.o, x: fa.x, y: fa.y, z: fa.z };
        let surface = Surface::Plane { frame };
        let wf = out.add_face(shell, surface, true, name);
        let (outer, inner, ro, ri_) = if ra >= rb { (img[0], img[1], ra, rb) } else { (img[1], img[0], rb, ra) };
        let pc = |r: f64| {
            ck_geom::curve2::Curve2::Circle {
                c: ck_geom::Vec2::ZERO,
                x: ck_geom::Vec2::X,
                r,
                ccw: true,
            }
        };
        let l0 = out.add_loop(wf);
        out.add_coedge(l0, outer, false, Some(pc(ro)));
        let l1 = out.add_loop(wf);
        out.add_coedge(l1, inner, true, Some(pc(ri_)));
        return Ok(());
    }

    let n1 = (p01 - p00).cross(p10 - p00);
    let n2 = (p01 - p00).cross(p11 - p00);
    // two coplanar circle arcs (the rims of a cylinder patch): the wall is the planar ring sector they bound.
    // Their end points can be collinear (half circles), so the plane comes from the circles, not the corners.
    let arc_plane = match (&ca, &cb) {
        (Curve::Circle { frame: fa, .. }, Curve::Circle { frame: fb, .. })
            if fa.z.cross(fb.z).len() < 1e-9 && (fb.o - fa.o).dot(fa.z).abs() < 1e-9 =>
        {
            Some(Surface::Plane { frame: Frame { o: fa.o, x: fa.x, y: fa.y, z: fa.z } })
        }
        _ => None,
    };
    // two coaxial arcs in different planes (the rims of a cone patch): the wall is the cone through both
    let arc_cone = match (&ca, &cb) {
        (Curve::Circle { frame: fa, r: ra }, Curve::Circle { frame: fb, r: rb }) if arc_plane.is_none() && fa.z.cross(fb.z).len() < 1e-9 && (fb.o - fa.o).cross(fa.z).len() < 1e-7 * (1.0 + ra) => {
            let vb = (fb.o - fa.o).dot(fa.z);
            // the cone opens along +z: a ring that grows against the circle's axis uses the flipped frame
            (vb.abs() > 1e-9).then(|| {
                let semi = ((rb - ra) / vb).atan();
                if semi >= 0.0 {
                    Surface::Cone { frame: Frame { o: fa.o, x: fa.x, y: fa.y, z: fa.z }, r: *ra, semi_angle: semi }
                } else {
                    Surface::Cone { frame: Frame { o: fa.o, x: fa.x, y: fa.y.scale(-1.0), z: fa.z.scale(-1.0) }, r: *ra, semi_angle: -semi }
                }
            })
        }
        _ => None,
    };
    let surface = if let Some(pl) = arc_plane {
        pl
    } else if let Some(c) = arc_cone {
        c
    } else if n1.len2() > 1e-18 && n1.normalize().dist(n2.normalize()) < 1e-6 {
        Surface::plane(p00, n1.normalize())
    } else {
        Surface::BSpline(Box::new(BSplineSurface::bilinear(p00, p01, p10, p11)))
    };
    let wf = out.add_face(shell, surface, true, name);

    let Some(fi) = faces.iter().position(|&x| x == f) else {
        return Err(ThickenError::code("thickenFailed"));
    };
    let nf = normals[fi];
    let se = sheet.edge(e);
    let u = (se.curve.eval(se.t1) - se.curve.eval(se.t0)).normalize();
    let outward = u.cross(nf);
    // B endpoint nearest the A walk-end
    let near = |p: Vec3, q0: Vec3, q1: Vec3| if (q1 - p).len2() < (q0 - p).len2() { q1 } else { q0 };
    let a_fwd = {
        let b1 = near(p01, p10, p11);
        (p01 - p00).cross(b1 - p00).dot(outward) >= 0.0
    };
    let (rev0, rev1) = if a_fwd { (false, true) } else { (true, false) };
    let wl = out.add_loop(wf);
    out.add_coedge(wl, img[0], rev0, None);
    // connector at the A walk end (curve stored A->B, walked A->B)
    let (a_end, b_near) = if a_fwd { (p01, near(p01, p10, p11)) } else { (p00, near(p00, p10, p11)) };
    connector(out, wl, a_end, b_near, false);
    // second layer's edge, opposite direction
    out.add_coedge(wl, img[1], rev1, None);
    // connector back at the A walk start (curve stored A->B, walked B->A)
    let (a_start, b_start) = if a_fwd { (p00, near(p00, p10, p11)) } else { (p01, near(p01, p10, p11)) };
    connector(out, wl, a_start, b_start, true);
    Ok(())
}

/// The wall a closed circular rim sweeps when its two layer images are coaxial circles of one radius in parallel
/// planes (a round hole through a flat sheet, thickened square to it): the cylinder between them, closed by one seam
/// line joining the circles' start points. `None` when the images are not such a pair (the annulus or another wall
/// is built instead).
#[allow(clippy::too_many_arguments)]
fn closed_tube_wall(
    out: &mut Body,
    shell: ShellId,
    ca: &Curve,
    cb: &Curve,
    (ta0, ta1): (f64, f64),
    (tb0, tb1): (f64, f64),
    (ea, eb): (EdgeId, EdgeId),
    name: &FaceName,
) -> Option<()> {
    let (Curve::Circle { frame: fa, r: ra }, Curve::Circle { frame: fb, r: rb }) = (ca, cb) else { return None };
    let (ra, rb) = (*ra, *rb);
    let axis = fb.o - fa.o;
    let h = axis.len();
    if h < 1e-9 || (ra - rb).abs() > 1e-9 * (1.0 + ra) || fa.z.cross(fb.z).len() > 1e-9 || axis.cross(fa.z).len() > 1e-9 * (1.0 + h) {
        return None;
    }
    let (pa, pb) = (ca.eval(ta0), cb.eval(tb0));
    let z = axis.scale(1.0 / h);
    // the seam joins the two start points: they must lie on one ruling
    if ((pb - pa) - z.scale(h)).len() > 1e-9 * (1.0 + h + ra) {
        return None;
    }
    let x = (pa - fa.o).normalize();
    let y = z.cross(x);
    let frame = Frame { o: fa.o, x, y, z };
    // u along each circle: +1 when the circle turns the cylinder's way about z
    let sa = if fa.z.dot(z) > 0.0 { 1.0 } else { -1.0 };
    let sb = if fb.z.dot(z) > 0.0 { 1.0 } else { -1.0 };
    let tau = std::f64::consts::TAU;
    if (ta1 - ta0 - tau).abs() > 1e-9 || (tb1 - tb0 - tau).abs() > 1e-9 {
        return None;
    }
    let (va, vb) = (out.edge(ea).v0, out.edge(eb).v0);
    let seam = out.add_edge(Curve::line_through(pa, pb), 0.0, h, va, vb);
    let wf = out.add_face(shell, Surface::Cylinder { frame, r: ra }, true, name.clone());
    use ck_geom::curve2::Curve2;
    use ck_geom::Vec2;
    // pcurves in each edge's own parameter. A forward runs u 0 -> 2π·sa at v = 0; the seam runs up at u = 2π·sa;
    // B comes back to u = 0 at v = h (walked against its direction when it turns the way A does, along it when
    // it turns the other way); the seam runs down at u = 0.
    let pc_a = Curve2::Line { o: Vec2::new(-sa * ta0, 0.0), d: Vec2::new(sa, 0.0) };
    let (b_rev, ub0) = if sb == sa { (true, 0.0) } else { (false, sa * tau) };
    let pc_b = Curve2::Line { o: Vec2::new(ub0 - sb * tb0, h), d: Vec2::new(sb, 0.0) };
    let up = Curve2::Line { o: Vec2::new(sa * tau, 0.0), d: Vec2::new(0.0, 1.0) };
    let down = Curve2::Line { o: Vec2::new(0.0, 0.0), d: Vec2::new(0.0, 1.0) };
    let l = out.add_loop(wf);
    out.add_coedge(l, ea, false, Some(pc_a));
    out.add_coedge(l, seam, false, Some(up));
    out.add_coedge(l, eb, b_rev, Some(pc_b));
    out.add_coedge(l, seam, true, Some(down));
    Some(())
}

/// Connector edge between the layers at a rim corner. The curve always
/// runs a -> b (the A-layer vertex to the B-layer vertex, oracle-pinned);
/// `rev` = the wall's loop traverses it backwards.
fn connector(out: &mut Body, l: LoopId, a: Vec3, b: Vec3, rev: bool) {
    if a.dist(b) <= 1e-12 {
        return;
    }
    let find = |out: &Body, p: Vec3| out.vertex_ids().find(|&v| out.vertex(v).p.dist(p) <= 1e-9);
    let (va, vb) = match (find(out, a), find(out, b)) {
        (Some(x), Some(y)) => (x, y),
        _ => return,
    };
    // reuse the connector edge when an adjacent wall already created it
    let existing: Option<EdgeId> = {
        let ids: Vec<EdgeId> = out.edge_ids().collect();
        ids.into_iter().find(|&x| {
            let ed = out.edge(x);
            (ed.v0 == va && ed.v1 == vb) || (ed.v0 == vb && ed.v1 == va)
        })
    };
    let ce = match existing {
        Some(ce) => ce,
        None => out.add_edge(Curve::line_through(a, b), 0.0, (b - a).len(), va, vb),
    };
    out.add_coedge(l, ce, rev, None);
}

mod freeform;
mod revolved;
mod tube;
mod turned;

#[cfg(test)]
mod tests {
    use super::*;
    use ck_topo::body::Role;

    fn name(feat: &str, role: &str) -> FaceName {
        FaceName { feature: feat.into(), role: Role::Other(role.into()), region: None, suffix: String::new() }
    }

    /// One planar sheet face: rectangle o..o+dx+dy at natural normal
    /// dx×dy, loops CCW about the normal, all 4 edges open rims.
    fn sheet_square(feat: &str, o: Vec3, dx: Vec3, dy: Vec3) -> Body {
        let mut b = Body::new();
        let lump = b.add_lump();
        let shell = b.add_shell(lump);
        let n = dx.cross(dy).normalize();
        let f = b.add_face(shell, Surface::plane(o, n), true, name(feat, "P"));
        let p = |i: usize| o + dx.scale([0.0, 1.0, 1.0, 0.0][i]) + dy.scale([0.0, 0.0, 1.0, 1.0][i]);
        let lp = b.add_loop(f);
        let vs: Vec<_> = (0..4).map(|i| b.add_vertex(p(i))).collect();
        for i in 0..4 {
            let a = p(i);
            let c = p((i + 1) % 4);
            let e = b.add_edge(Curve::line_through(a, c), 0.0, (c - a).len(), vs[i], vs[(i + 1) % 4]);
            b.add_coedge(lp, e, false, None);
        }
        b
    }

    /// Closed square tube: 4 planar sides (entity order like the sketch:
    /// e1 (0,0)→(10,0) at y=0 normal −y, e2 (10,0)→(10,10) at x=10 normal
    /// +x, e3 (10,10)→(0,10) at y=10 normal +y, e4 (0,10)→(0,0) at x=0
    /// normal −x), open at z=0 and z=10.
    pub(crate) fn tube_square(feat: &str, z0: f64, z1: f64) -> Body {
        let mut b = Body::new();
        let lump = b.add_lump();
        let shell = b.add_shell(lump);
        let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)];
        let mut rails = Vec::new();
        let mut vbottom = Vec::new();
        let mut vtop = Vec::new();
        for &(x, y) in &corners {
            vbottom.push(b.add_vertex(Vec3::new(x, y, z0)));
            vtop.push(b.add_vertex(Vec3::new(x, y, z1)));
        }
        for i in 0..4 {
            let e = b.add_edge(
                Curve::line_through(Vec3::new(corners[i].0, corners[i].1, z0), Vec3::new(corners[i].0, corners[i].1, z1)),
                0.0,
                z1 - z0,
                vbottom[i],
                vtop[i],
            );
            rails.push(e);
        }
        // sides: entity k runs corner k -> k+1 (e1: (5,0)->(5,10)? no:
        // sketch e1 travels +x at y=0). Side k loops: rail[k], rim z0
        // (corner k -> k+1), rail[k+1], rim z1 (k+1 -> k).
        for k in 0..4 {
            let (x0, y0) = corners[k];
            let (x1, y1) = corners[(k + 1) % 4];
            // natural normal: travel × +z
            let travel = Vec3::new(x1 - x0, y1 - y0, 0.0).normalize();
            let nn = travel.cross(Vec3::new(0.0, 0.0, 1.0));
            let f = b.add_face(shell, Surface::plane(Vec3::new(x0, y0, z0), nn), true, FaceName::side(feat, &format!("e{}", k + 1)));
            let lp = b.add_loop(f);
            let r0 = b.add_vertex(Vec3::new(x0, y0, z0));
            let r1 = b.add_vertex(Vec3::new(x1, y1, z0));
            let r2 = b.add_vertex(Vec3::new(x1, y1, z1));
            let r3 = b.add_vertex(Vec3::new(x0, y0, z1));
            let rim0 = b.add_edge(Curve::line_through(Vec3::new(x0, y0, z0), Vec3::new(x1, y1, z0)), 0.0, (Vec3::new(x1 - x0, y1 - y0, 0.0)).len(), r0, r1);
            let rim1 = b.add_edge(Curve::line_through(Vec3::new(x1, y1, z1), Vec3::new(x0, y0, z1)), 0.0, (Vec3::new(x0 - x1, y1 - y0, 0.0)).len(), r2, r3);
            b.add_coedge(lp, rim0, false, None);
            b.add_coedge(lp, rails[(k + 1) % 4], false, None);
            b.add_coedge(lp, rim1, false, None);
            b.add_coedge(lp, rails[k], true, None);
        }
        b
    }

    /// Closed cylinder tube r=5, z 0..10, natural normal radially outward,
    /// two closed rim circles (no seam).
    pub(crate) fn tube_cyl(feat: &str, r: f64, z0: f64, z1: f64) -> Body {
        let mut b = Body::new();
        let lump = b.add_lump();
        let shell = b.add_shell(lump);
        let c = Vec3::new(0.0, 0.0, z0);
        let f = b.add_face(
            shell,
            Surface::Cylinder { frame: Frame { o: c, x: Vec3::X, y: Vec3::Y, z: Vec3::Z }, r },
            true,
            FaceName::side(feat, "e1"),
        );
        let v0 = b.add_vertex(c + Vec3::new(r, 0.0, 0.0));
        let v1 = b.add_vertex(Vec3::new(0.0, 0.0, z1) + Vec3::new(r, 0.0, 0.0));
        let e0 = b.add_edge(Curve::circle(c, Vec3::Z, r), 0.0, std::f64::consts::TAU, v0, v0);
        let e1 = b.add_edge(Curve::circle(Vec3::new(0.0, 0.0, z1), Vec3::Z, r), 0.0, std::f64::consts::TAU, v1, v1);
        let l0 = b.add_loop(f);
        b.add_coedge(l0, e0, false, None);
        let l1 = b.add_loop(f);
        b.add_coedge(l1, e1, true, None);
        b
    }

    fn keys(b: &Body) -> Vec<String> {
        b.edge_ids().map(|e| b.face_id_str_pair(e)).collect()
    }

    trait KeyPair {
        fn face_id_str_pair(&self, e: ck_topo::body::EdgeId) -> String;
    }
    impl KeyPair for Body {
        fn face_id_str_pair(&self, e: ck_topo::body::EdgeId) -> String {
            let fs = self.edge_faces(e);
            let mut ids: Vec<String> = fs.iter().map(|&f| self.face(f).name.id()).collect();
            ids.sort();
            ids.join("|")
        }
    }

    fn endpoints(b: &Body, e: ck_topo::body::EdgeId) -> (Vec3, Vec3) {
        let ed = b.edge(e);
        (ed.curve.eval(ed.t0), ed.curve.eval(ed.t1))
    }

    #[test]
    fn thicken_sheet_front_oracle() {
        // oracle probe: surfacePlanar square 10×10 z=0 + thicken t=2 front
        let sheet = sheet_square("F2", Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0), Vec3::new(0.0, 10.0, 0.0));
        let b = thicken(&sheet, "F3", 2.0, Side::Front, 1e-6).unwrap();
        let fids: Vec<String> = b.face_ids().map(|f| b.face(f).name.id()).collect();
        assert_eq!(
            fids,
            ["F2.P~1", "F2.P~2", "F3.W0", "F3.W1", "F3.W2", "F3.W3"]
                .iter()
                .map(|s| s.to_string())
                .collect::<Vec<_>>()
        );
        // edges in order
        let eids: Vec<EdgeId> = b.edge_ids().collect();
        assert_eq!(eids.len(), 12);
        let want: &[(&str, &str, [f64; 3], [f64; 3])] = &[
            ("F2.P~1|F3.W0", "", [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]),
            ("F2.P~1|F3.W1", "", [10.0, 0.0, 0.0], [10.0, 10.0, 0.0]),
            ("F2.P~1|F3.W2", "", [10.0, 10.0, 0.0], [0.0, 10.0, 0.0]),
            ("F2.P~1|F3.W3", "", [0.0, 10.0, 0.0], [0.0, 0.0, 0.0]),
            ("F2.P~2|F3.W0", "", [0.0, 0.0, 2.0], [10.0, 0.0, 2.0]),
            ("F2.P~2|F3.W1", "", [10.0, 0.0, 2.0], [10.0, 10.0, 2.0]),
            ("F2.P~2|F3.W2", "", [10.0, 10.0, 2.0], [0.0, 10.0, 2.0]),
            ("F2.P~2|F3.W3", "", [0.0, 10.0, 2.0], [0.0, 0.0, 2.0]),
            ("F3.W0|F3.W1", "", [10.0, 0.0, 0.0], [10.0, 0.0, 2.0]),
            ("F3.W0|F3.W3", "", [0.0, 0.0, 0.0], [0.0, 0.0, 2.0]),
            ("F3.W1|F3.W2", "", [10.0, 10.0, 0.0], [10.0, 10.0, 2.0]),
            ("F3.W2|F3.W3", "", [0.0, 10.0, 0.0], [0.0, 10.0, 2.0]),
        ];
        for (i, (key, _, a, c)) in want.iter().enumerate() {
            assert_eq!(&keys(&b)[i], key, "edge {i} got {:?}", keys(&b));
            let (p, q) = endpoints(&b, eids[i]);
            assert!(p.dist(Vec3::new(a[0], a[1], a[2])) < 1e-9 && q.dist(Vec3::new(c[0], c[1], c[2])) < 1e-9, "edge {i} got {p:?} {q:?}");
        }
        let mp = ck_topo::mass::mass_props(&b);
        assert!((mp.volume - 200.0).abs() < 1e-7, "volume {}", mp.volume);
        assert!((mp.area - 280.0).abs() < 1e-7, "area {}", mp.area);
    }

    #[test]
    fn thicken_sheet_back_oracle() {
        let sheet = sheet_square("F2", Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0), Vec3::new(0.0, 10.0, 0.0));
        let b = thicken(&sheet, "F3", 2.0, Side::Back, 1e-6).unwrap();
        let fids: Vec<String> = b.face_ids().map(|f| b.face(f).name.id()).collect();
        assert_eq!(fids[0], "F2.P~1");
        assert_eq!(fids[1], "F2.P~2");
        // ~1 = offset copy at z=-2 (lower), ~2 = original
        let layer_at = |id: &str| -> f64 {
            let f = b.face_ids().find(|&f| b.face(f).name.id() == id).unwrap();
            let e = b.face_edges(f)[0];
            endpoints(&b, e).0.z
        };
        assert!((layer_at("F2.P~1") + 2.0).abs() < 1e-9);
        assert!(layer_at("F2.P~2").abs() < 1e-9);
        let mp = ck_topo::mass::mass_props(&b);
        assert!((mp.volume - 200.0).abs() < 1e-7, "{}", mp.volume);
    }

    #[test]
    fn thicken_sheet_both_oracle() {
        let sheet = sheet_square("F2", Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0), Vec3::new(0.0, 10.0, 0.0));
        let b = thicken(&sheet, "F3", 2.0, Side::Both, 1e-6).unwrap();
        let fids: Vec<String> = b.face_ids().map(|f| b.face(f).name.id()).collect();
        assert_eq!(fids.len(), 6);
        assert_eq!(fids[0], "F2.P~1");
        assert_eq!(fids[1], "F2.P~2");
        let layer_at = |id: &str| -> f64 {
            let f = b.face_ids().find(|&f| b.face(f).name.id() == id).unwrap();
            let e = b.face_edges(f)[0];
            endpoints(&b, e).0.z
        };
        assert!((layer_at("F2.P~1") + 1.0).abs() < 1e-9, "~1 at -1");
        assert!((layer_at("F2.P~2") - 1.0).abs() < 1e-9, "~2 at +1");
        let mp = ck_topo::mass::mass_props(&b);
        assert!((mp.volume - 200.0).abs() < 1e-7, "{}", mp.volume);
    }

    #[test]
    fn thicken_tube_front_oracle() {
        // oracle probe: surfaceExtrude square tube (sides 10×10, z 0..10) +
        // thicken t=2 side=front: 16 faces, 32 edges, volume 960
        let sheet = tube_square("F2", 0.0, 10.0);
        let b = thicken(&sheet, "F3", 2.0, Side::Front, 1e-6).unwrap();
        let fids: Vec<String> = b.face_ids().map(|f| b.face(f).name.id()).collect();
        assert_eq!(
            fids,
            [
                "F2.S.e1~2", "F2.S.e2~1", "F2.S.e3~1", "F2.S.e4~2", "F2.S.e1~1", "F2.S.e2~2", "F2.S.e3~2", "F2.S.e4~1",
                "F3.W0", "F3.W1", "F3.W2", "F3.W3", "F3.W4", "F3.W5", "F3.W6", "F3.W7"
            ]
            .iter()
            .map(|s| s.to_string())
            .collect::<Vec<_>>()
        );
        let eids: Vec<EdgeId> = b.edge_ids().collect();
        assert_eq!(eids.len(), 32);
        let want_keys = [
            "F2.S.e1~2|F2.S.e4~2", "F2.S.e1~2|F2.S.e2~1", "F2.S.e2~1|F2.S.e3~1", "F2.S.e3~1|F2.S.e4~2",
            "F2.S.e1~2|F3.W0", "F2.S.e1~2|F3.W1", "F2.S.e2~1|F3.W2", "F2.S.e2~1|F3.W3", "F2.S.e3~1|F3.W4",
            "F2.S.e3~1|F3.W5", "F2.S.e4~2|F3.W6", "F2.S.e4~2|F3.W7", "F2.S.e1~1|F2.S.e4~1", "F2.S.e1~1|F2.S.e2~2",
            "F2.S.e2~2|F2.S.e3~2", "F2.S.e3~2|F2.S.e4~1", "F2.S.e1~1|F3.W0", "F2.S.e1~1|F3.W1", "F2.S.e2~2|F3.W2",
            "F2.S.e2~2|F3.W3", "F2.S.e3~2|F3.W4", "F2.S.e3~2|F3.W5", "F2.S.e4~1|F3.W6", "F2.S.e4~1|F3.W7",
            "F3.W0|F3.W2", "F3.W0|F3.W6", "F3.W1|F3.W7", "F3.W1|F3.W3", "F3.W2|F3.W4", "F3.W3|F3.W5", "F3.W4|F3.W6",
            "F3.W5|F3.W7",
        ];
        for (i, k) in want_keys.iter().enumerate() {
            assert_eq!(&keys(&b)[i], k, "edge {i}");
        }
        // spot-check geometry: offset rails at the miters, extended rims
        let (p, q) = endpoints(&b, eids[12]);
        assert!(p.dist(Vec3::new(-2.0, -2.0, 0.0)) < 1e-9 && q.dist(Vec3::new(-2.0, -2.0, 10.0)) < 1e-9);
        let (p, q) = endpoints(&b, eids[16]);
        assert!(p.dist(Vec3::new(-2.0, -2.0, 0.0)) < 1e-9 && q.dist(Vec3::new(12.0, -2.0, 0.0)) < 1e-9);
        let (p, q) = endpoints(&b, eids[24]);
        assert!(p.dist(Vec3::new(10.0, 0.0, 0.0)) < 1e-9 && q.dist(Vec3::new(12.0, -2.0, 0.0)) < 1e-9);
        let mp = ck_topo::mass::mass_props(&b);
        assert!((mp.volume - 960.0).abs() < 1e-6, "volume {}", mp.volume);
        assert!((mp.area - 1152.0).abs() < 1e-6, "area {}", mp.area);
    }

    /// The side check refuses a body that does not lie on one side of the sheet: the tube thickened to its front, checked
    /// against the tube with one face turned over (that face's material is then against its normal, the rest along it),
    /// and checked as a thickening to both sides (the points inside the tube are not in it).
    #[test]
    fn side_check_refuses_material_on_mixed_sides() {
        let sheet = tube_square("F2", 0.0, 10.0);
        let b = thicken(&sheet, "F3", 2.0, Side::Front, 1e-6).unwrap();
        assert!(side_check(&sheet, &b, 2.0, Side::Front, 1e-6).is_ok());
        let mut turned = sheet.clone();
        let f0 = turned.face_ids().next().unwrap();
        ck_topo::orient::flip_face(&mut turned, f0);
        let e = side_check(&turned, &b, 2.0, Side::Front, 1e-6).unwrap_err();
        assert!(e.detail.contains("different sides"), "{e}");
        let e = side_check(&sheet, &b, 2.0, Side::Both, 1e-6).unwrap_err();
        assert!(e.detail.contains("both sides"), "{e}");
    }

    #[test]
    fn thicken_cyl_front_oracle() {
        // oracle probe: circle tube r=5 + thicken t=1.5 front: volume
        // pi*(6.5^2-5^2)*10 = 541.92…, area 830.95…
        let sheet = tube_cyl("F2", 5.0, 0.0, 10.0);
        let b = thicken(&sheet, "F3", 1.5, Side::Front, 1e-6).unwrap();
        let fids: Vec<String> = b.face_ids().map(|f| b.face(f).name.id()).collect();
        assert_eq!(fids, ["F2.S.e1~1", "F2.S.e1~2", "F3.W0", "F3.W1"].iter().map(|s| s.to_string()).collect::<Vec<_>>());
        let eids: Vec<EdgeId> = b.edge_ids().filter(|&e| !b.is_seam(e)).collect();
        assert_eq!(eids.len(), 4);
        for (i, r) in [5.0, 5.0, 6.5, 6.5].iter().enumerate() {
            match &b.edge(eids[i]).curve {
                Curve::Circle { frame, r: cr } => {
                    assert!((cr - r).abs() < 1e-9, "edge {i} r={cr}");
                    assert!(frame.z.dist(Vec3::Z) < 1e-9);
                }
                _ => panic!("edge {i} not a circle"),
            }
        }
        let mp = ck_topo::mass::mass_props(&b);
        let want = std::f64::consts::PI * (6.5 * 6.5 - 25.0) * 10.0;
        assert!((mp.volume - want).abs() < 1e-6, "volume {} want {want}", mp.volume);
        let want_area = 2.0 * std::f64::consts::PI * (6.5 + 5.0) * 10.0 + 2.0 * std::f64::consts::PI * 17.25;
        assert!((mp.area - want_area).abs() < 1e-6, "area {}", mp.area);
    }

    /// Half-cylinder patch (an open C-shaped sheet), axis Z, angles 0..pi.
    fn half_cyl(feat: &str, r: f64, z0: f64, z1: f64) -> Body {
        let mut b = Body::new();
        let lump = b.add_lump();
        let shell = b.add_shell(lump);
        let f = b.add_face(
            shell,
            Surface::Cylinder { frame: Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, z: Vec3::Z }, r },
            true,
            FaceName::side(feat, "e1"),
        );
        let pi = std::f64::consts::PI;
        let (a0, a1) = (Vec3::new(r, 0.0, z0), Vec3::new(-r, 0.0, z0));
        let (b0, b1) = (Vec3::new(r, 0.0, z1), Vec3::new(-r, 0.0, z1));
        let (va0, va1, vb0, vb1) = (b.add_vertex(a0), b.add_vertex(a1), b.add_vertex(b0), b.add_vertex(b1));
        let ea = b.add_edge(Curve::circle_x(Vec3::new(0.0, 0.0, z0), Vec3::Z, Vec3::X, r), 0.0, pi, va0, va1);
        let eb = b.add_edge(Curve::circle_x(Vec3::new(0.0, 0.0, z1), Vec3::Z, Vec3::X, r), 0.0, pi, vb0, vb1);
        let e1 = b.add_edge(Curve::line_through(a1, b1), 0.0, (b1 - a1).len(), va1, vb1);
        let e0 = b.add_edge(Curve::line_through(a0, b0), 0.0, (b0 - a0).len(), va0, vb0);
        let l = b.add_loop(f);
        b.add_coedge(l, ea, false, None);
        b.add_coedge(l, e1, false, None);
        b.add_coedge(l, eb, true, None);
        b.add_coedge(l, e0, true, None);
        b
    }

    #[test]
    fn thicken_half_cylinder_stays_on_the_offset_surface() {
        // an open C-shaped sheet thickened outwards: every rim edge of the offset layer must lie on the
        // offset cylinder (radius r + t), and the display mesh must cover the exact areas.
        let (r, t, h) = (30.0, 3.0, 20.0);
        let sheet = half_cyl("F2", r, 0.0, h);
        let b = thicken(&sheet, "F3", t, Side::Front, 1e-6).unwrap();
        let pi = std::f64::consts::PI;
        let want = pi * ((r + t) * (r + t) - r * r) / 2.0 * h;
        let mp = ck_topo::mass::mass_props(&b);
        assert!((mp.volume - want).abs() < 1e-3 * want, "volume {} want {want}", mp.volume);
        for e in b.edge_ids() {
            let ed = b.edge(e);
            if matches!(&ed.curve, Curve::Line { d, .. } if d.cross(Vec3::Z).len() > 1e-9) {
                continue; // the radial connectors between the layers
            }
            for p in ed.curve.sample(ed.t0, ed.t1, 9) {
                let rad = (p.x * p.x + p.y * p.y).sqrt();
                assert!((rad - r).abs() < 1e-9 || (rad - r - t).abs() < 1e-9, "edge point off both cylinders: radius {rad}");
            }
        }
        let tess = ck_tess::mesh::tessellate(&b);
        assert!(tess.mesh.failed.is_empty());
        let mut area = vec![0.0f64; b.num_faces()];
        let mut count = vec![0usize; b.num_faces()];
        for (ti, &fi) in tess.mesh.tri_face.iter().enumerate() {
            let p = &tess.mesh.positions[ti * 9..ti * 9 + 9];
            let v = |k: usize| Vec3::new(p[k * 3] as f64, p[k * 3 + 1] as f64, p[k * 3 + 2] as f64);
            area[fi as usize] += (v(1) - v(0)).cross(v(2) - v(0)).len() * 0.5;
            count[fi as usize] += 1;
        }
        let want_area = [pi * r * h, pi * (r + t) * h, pi * ((r + t) * (r + t) - r * r) / 2.0, t * h, pi * ((r + t) * (r + t) - r * r) / 2.0, t * h];
        let total: f64 = area.iter().sum();
        let want_total: f64 = want_area.iter().sum();
        assert!((total - want_total).abs() < 0.01 * want_total, "mesh area {total} want {want_total}: {area:?}");
        assert!(count.iter().all(|&c| c < 2000), "sliver blow-up: {count:?}");
    }

    #[test]
    fn thicken_errors() {
        let sheet = sheet_square("F2", Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0), Vec3::new(0.0, 10.0, 0.0));
        // oracle: thickness 0 / negative -> invalidValue
        assert_eq!(thicken(&sheet, "F3", 0.0, Side::Front, 1e-6).unwrap_err().code, "invalidValue");
        assert_eq!(thicken(&sheet, "F3", -1.0, Side::Front, 1e-6).unwrap_err().code, "invalidValue");
        // oracle: cylinder r=5 back t=6 -> offsetTooLarge ("…centre of
        // curvature")
        let cyl = tube_cyl("F2", 5.0, 0.0, 10.0);
        let e = thicken(&cyl, "F3", 6.0, Side::Back, 1e-6).unwrap_err();
        assert_eq!(e.code, "offsetTooLarge");
        assert!(e.detail.contains("centre of curvature"), "{}", e.detail);
    }

    #[test]
    fn thickness_ramp_rejects_bad_stop_lists() {
        let bad = |along: Vec3, stops: Vec<(f64, f64)>| {
            let e = ThicknessRamp::new(along, stops).unwrap_err();
            assert_eq!(e.code, "invalidValue", "{}", e.detail);
            assert!(e.hint.is_some(), "hint on {}", e.detail);
            e
        };
        bad(Vec3::X, vec![(0.0, 1.0)]);
        bad(Vec3::X, (0..7).map(|i| (i as f64, 1.0)).collect());
        bad(Vec3::ZERO, vec![(0.0, 1.0), (1.0, 2.0)]);
        bad(Vec3::X, vec![(0.0, 1.0), (1.0, 0.0)]);
        bad(Vec3::X, vec![(0.0, 1.0), (1.0, -2.0)]);
        bad(Vec3::X, vec![(1.0, 2.0), (0.0, 1.0)]);
        bad(Vec3::X, vec![(0.0, 1.0), (0.0, 2.0)]);
        // linear between stops, clamped outside them
        let r = ThicknessRamp::new(Vec3::X, vec![(0.0, 4.0), (10.0, 1.0), (20.0, 2.0)]).unwrap();
        assert_eq!(r.at(Vec3::new(-5.0, 0.0, 0.0)), 4.0);
        assert!((r.at(Vec3::new(5.0, 0.0, 0.0)) - 2.5).abs() < 1e-12, "{}", r.at(Vec3::new(5.0, 0.0, 0.0)));
        assert_eq!(r.at(Vec3::new(30.0, 0.0, 0.0)), 2.0);
        assert_eq!(ThicknessRamp::new(Vec3::X, vec![(0.0, 2.0), (10.0, 2.0)]).unwrap().const_value(), Some(2.0));
        assert_eq!(r.const_value(), None);
    }

    #[test]
    fn ramp_stops_must_cover_the_sheet() {
        let sheet = sheet_square("F2", Vec3::ZERO, Vec3::new(100.0, 0.0, 0.0), Vec3::new(0.0, 50.0, 0.0));
        // the sheet spans 0..100 along x; the stops only reach 50
        let ramp = ThicknessRamp::new(Vec3::X, vec![(0.0, 1.0), (50.0, 3.0)]).unwrap();
        let e = thicken_variable(&sheet, "F3", &ramp, Side::Front, 1e-6).unwrap_err();
        assert_eq!(e.code, "invalidValue");
        assert!(e.detail.contains("cover") && e.detail.contains("100"), "{}", e.detail);
        assert!(e.hint.is_some(), "{}", e.detail);
    }

    #[test]
    fn ramp_beyond_the_cylinder_radius_is_refused_with_a_limit() {
        // same refusal as the constant path (r=5, back, t=6 above), reached from the ramp: the
        // stop at z=10 asks for 6 mm against a radius of 5
        let cyl = tube_cyl("F2", 5.0, 0.0, 10.0);
        let ramp = ThicknessRamp::new(Vec3::Z, vec![(0.0, 1.0), (10.0, 6.0)]).unwrap();
        let e = thicken_variable(&cyl, "F3", &ramp, Side::Back, 1e-6).unwrap_err();
        assert_eq!(e.code, "offsetTooLarge");
        let l = e.limit.expect("a curvature limit");
        assert_eq!(l.kind, "curvature");
        assert!((l.min_radius - 5.0).abs() < 1e-6, "minRadius {}", l.min_radius);
        assert!(l.max_thickness > 0.0 && l.max_thickness < 6.0, "maxThickness {}", l.max_thickness);
        assert!(e.hint.is_some(), "{}", e.detail);
    }
}
