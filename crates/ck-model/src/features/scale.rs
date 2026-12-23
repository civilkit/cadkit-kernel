//! `scale`: scale one or more bodies about a point, the same factor on every axis or one per axis.
//!
//! ```json
//! {"type":"scale","id":"F9","factor":2,"at":[0,0,0],"bodies":[{"body":"Shaft"}]}
//! {"type":"scale","id":"F9","factor":[1,1.09,1],"at":[177,0,165],"bodies":[{"body":"Shaft"}]}
//! ```
//!
//! * `factor`: one number (uniform) or `[sx, sy, sz]` along the world axes (`factors` is read as a synonym); every
//!   factor is a number or an expression and must be finite and above zero (a negative one would mirror the body).
//! * `at` (`origin` too): the fixed point; without one `about` says: `"origin"`, or `"centroid"` (the default, as
//!   the builder writes it): the centre of mass of the selection. The map is `x -> at + F (x - at)`.
//! * the selection is the one of `moveBody` (`bodies`, `body`, `target`; none: every lump of the solid body).
//!
//! The body is changed in place and every entity keeps its name. The geometry stays exact: a plane stays a plane; a
//! cylinder or cone stretched along its own axis (and by one factor across it) stays one; a sphere or torus under a
//! uniform factor stays one; B-spline faces and edges map their control points; a circle becomes an ellipse where the
//! section is stretched. What cannot be kept exact is refused as `invalidValue` with a `detail` and a `hint`, and
//! the body is left as it was: a sphere, torus, or a cylinder or cone stretched across its axis, trimmed along a curve
//! that is not an iso line at a knot of its rational B-spline form (those faces become that patch with its control net
//! mapped, exact under the affine map, and the result is checked: valid, volume times the product of the factors), and a revolution, extrusion or screw surface (uniform or not, not yet), and an offset surface under a non-uniform factor.

use super::move_body::{select, vec3};
use super::Brep;
use crate::regen::{codes, FeatureError, RegenState};
use crate::Feature;
use ck_core::linalg::{Frame, Mat3};
use ck_core::xform::Xform;
use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::surface::Surface;
use ck_geom::{Vec2, Vec3};
use ck_json::Json;
use ck_topo::body::{Body, CoedgeId, EdgeId, FaceId};

fn invalid(detail: &str) -> FeatureError {
    FeatureError::new(codes::INVALID_VALUE).with("detail", Json::Str(detail.into()))
}

fn refuse(detail: &str, hint: &str) -> FeatureError {
    invalid(detail).with("hint", Json::Str(hint.into()))
}

/// Largest extent (mm) a scaled body may have along an axis: 10 km.
const MAX_SIZE: f64 = 1e7;

const HINT_ACROSS: &str = "scale it by one factor on all three axes, or only along the axis of the round faces (a cylinder stretched along its own axis stays exact)";

fn num(state: &RegenState, j: Option<&Json>) -> Result<f64, FeatureError> {
    crate::expr::eval_field(j, &state.vars, f64::NAN).map_err(FeatureError::new)
}

/// `factor` / `factors`: one number or three.
fn factors(state: &RegenState, raw: &Json) -> Result<[f64; 3], FeatureError> {
    let j = raw.get("factors").filter(|j| j.as_arr().is_some()).or_else(|| raw.get("factor"));
    let f = match j {
        Some(Json::Arr(a)) if a.len() == 3 => [num(state, a.first())?, num(state, a.get(1))?, num(state, a.get(2))?],
        Some(Json::Arr(_)) => return Err(invalid("a scale factor needs one number or three")),
        Some(Json::Null) | None => return Err(invalid("scale needs a factor")),
        Some(one) => {
            let s = num(state, Some(one))?;
            [s, s, s]
        }
    };
    if !f.iter().all(|v| v.is_finite()) {
        return Err(invalid("non-finite scale factor"));
    }
    if f.iter().any(|v| *v <= 0.0) {
        return Err(refuse("a scale factor must be above zero", "a negative factor would mirror the body: use mirror"));
    }
    Ok(f)
}

/// 2 x 2 linear map of a face's (u, v), applied to its pcurves.
#[derive(Clone, Copy)]
struct Uv {
    a: f64,
    b: f64,
    c: f64,
    d: f64,
}

impl Uv {
    const ID: Uv = Uv { a: 1.0, b: 0.0, c: 0.0, d: 1.0 };
    fn diag(u: f64, v: f64) -> Uv {
        Uv { a: u, b: 0.0, c: 0.0, d: v }
    }
    fn apply(&self, q: Vec2) -> Vec2 {
        Vec2::new(self.a * q.x + self.b * q.y, self.c * q.x + self.d * q.y)
    }
    fn is_identity(&self) -> bool {
        self.a == 1.0 && self.b == 0.0 && self.c == 0.0 && self.d == 1.0
    }
    /// The same factor on both parameters (a circle stays a circle).
    fn similarity(&self) -> Option<f64> {
        (self.b.abs() <= 1e-12 * self.a.abs() && self.c.abs() <= 1e-12 * self.a.abs() && same(self.a, self.d)).then_some(self.a)
    }
}

fn same(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-9 * a.abs().max(b.abs())
}

fn orthogonal(a: Vec3, b: Vec3) -> bool {
    a.dot(b).abs() <= 1e-9 * a.len() * b.len()
}

/// The map: linear part `m`, and the factor of a uniform scale (`None` when the axes differ).
struct Map {
    x: Xform,
    uniform: Option<f64>,
}

impl Map {
    fn p(&self, q: Vec3) -> Vec3 {
        self.x.apply_point(q)
    }
    fn v(&self, d: Vec3) -> Vec3 {
        self.x.apply_vec(d)
    }
    /// The frame whose axes are the unit images of the given frame's, if it stays orthogonal.
    fn frame(&self, f: &Frame) -> Option<(Frame, f64, f64)> {
        let (x, y) = (self.v(f.x), self.v(f.y));
        if !orthogonal(x, y) {
            return None;
        }
        let (kx, ky) = (x.len(), y.len());
        let (xh, yh) = (x * (1.0 / kx), y * (1.0 / ky));
        Some((Frame { o: self.p(f.o), x: xh, y: yh, z: xh.cross(yh) }, kx, ky))
    }
}

/// An edge curve mapped, with the factor its parameter scales by (a line's is its length factor).
fn map_curve(c: &Curve, m: &Map) -> Result<(Curve, f64), FeatureError> {
    Ok(match c {
        Curve::Line { o, d } => {
            let d2 = m.v(*d);
            let l = d2.len();
            (Curve::Line { o: m.p(*o), d: d2 * (1.0 / l) }, l)
        }
        Curve::Circle { frame, r } => {
            let (fr, kx, ky) = m.frame(frame).ok_or_else(|| refuse("a circle edge would be sheared", HINT_ACROSS))?;
            if same(kx, ky) {
                (Curve::Circle { frame: fr, r: r * kx }, 1.0)
            } else {
                (Curve::Ellipse { frame: fr, a: r * kx, b: r * ky }, 1.0)
            }
        }
        Curve::Ellipse { frame, a, b } => {
            let (fr, kx, ky) = m.frame(frame).ok_or_else(|| refuse("an ellipse edge would be sheared", HINT_ACROSS))?;
            (Curve::Ellipse { frame: fr, a: a * kx, b: b * ky }, 1.0)
        }
        Curve::BSpline(s) => (Curve::BSpline(s.map(|q| m.p(q))), 1.0),
        Curve::Conic { .. } | Curve::Sinusoid { .. } => {
            let k = m.uniform.ok_or_else(|| refuse("a conic or sinusoid edge needs one factor on all axes", HINT_ACROSS))?;
            let t = c.transform(|q| m.p(q), |d| m.v(d));
            (t, if matches!(c, Curve::Sinusoid { .. }) { k } else { 1.0 })
        }
        _ => return Err(refuse("a procedural edge (composite, offset, projected or on-surface curve) cannot be scaled yet", HINT_ACROSS)),

    })
}

/// A pcurve under the face's (u, v) map; `lam` is the factor its edge's parameter scales by (the pcurve is read at the
/// edge's parameter, so a line edge that grows takes its pcurve's speed down by the same factor).
fn map_pcurve(c: &Curve2, uv: &Uv, lam: f64) -> Result<Curve2, FeatureError> {
    let bad = || refuse("a pcurve would change shape", HINT_ACROSS);
    Ok(match c {
        Curve2::Line { o, d } => Curve2::Line { o: uv.apply(*o), d: uv.apply(*d) * (1.0 / lam) },
        Curve2::BSpline(s) if lam == 1.0 => Curve2::BSpline(s.map(|q| uv.apply(q))),
        Curve2::Circle { c, x, r, ccw } if lam == 1.0 => match uv.similarity() {
            Some(k) => Curve2::Circle { c: uv.apply(*c), x: *x, r: r * k, ccw: *ccw },
            None => {
                // unequal factors in the face: the image is the ellipse whose axes are the images of the circle's two
                // radii, when those stay square (the 3D edge is the matching ellipse, read at the same angle)
                let y = if *ccw { x.perp() } else { -x.perp() };
                let (xi, yi) = (uv.apply(*x), uv.apply(y));
                if xi.dot(yi).abs() > 1e-9 * xi.len() * yi.len() {
                    return Err(bad());
                }
                Curve2::Ellipse { c: uv.apply(*c), x: xi * (1.0 / xi.len()), a: r * xi.len(), b: r * yi.len(), ccw: *ccw }
            }
        },
        Curve2::Ellipse { c, x, a, b, ccw } if lam == 1.0 => {
            let k = uv.similarity().ok_or_else(bad)?;
            Curve2::Ellipse { c: uv.apply(*c), x: *x, a: a * k, b: b * k, ccw: *ccw }
        }
        _ => return Err(bad()),
    })
}

/// A surface mapped, with the (u, v) map of its pcurves.
fn map_surface(s: &Surface, m: &Map) -> Result<(Surface, Uv), FeatureError> {
    // a round face keeps its section when the two directions across the axis are scaled alike and stay square to it
    let round = |frame: &Frame| -> Result<(Frame, f64, f64), FeatureError> {
        let (x, y, z) = (m.v(frame.x), m.v(frame.y), m.v(frame.z));
        let ok = orthogonal(x, y) && orthogonal(x, z) && orthogonal(y, z) && same(x.len(), y.len());
        if !ok {
            return Err(refuse("a round face (cylinder or cone) would be stretched across its axis", HINT_ACROSS));
        }
        let k = x.len();
        Ok((Frame { o: m.p(frame.o), x: x * (1.0 / k), y: y * (1.0 / k), z: z * (1.0 / z.len()) }, k, z.len()))
    };
    let uniform = |what: &str| m.uniform.ok_or_else(|| refuse(&format!("a {what} needs one factor on all axes"), HINT_ACROSS));
    Ok(match s {
        Surface::Plane { frame } => {
            // any plane stays a plane: x, then the image normal, then y; (u, v) maps by the image of the old x and y
            let (x, y) = (m.v(frame.x), m.v(frame.y));
            let xh = x * (1.0 / x.len());
            let zh = x.cross(y);
            let zh = zh * (1.0 / zh.len());
            let yh = zh.cross(xh);
            let uv = Uv { a: xh.dot(x), b: xh.dot(y), c: yh.dot(x), d: yh.dot(y) };
            (Surface::Plane { frame: Frame { o: m.p(frame.o), x: xh, y: yh, z: zh } }, uv)
        }
        Surface::Cylinder { frame, r } => {
            let (fr, k, sz) = round(frame)?;
            (Surface::Cylinder { frame: fr, r: r * k }, Uv::diag(1.0, sz))
        }
        Surface::Cone { frame, r, semi_angle } => {
            let (fr, k, sz) = round(frame)?;
            (Surface::Cone { frame: fr, r: r * k, semi_angle: (semi_angle.tan() * k / sz).atan() }, Uv::diag(1.0, sz))
        }
        Surface::Sphere { frame, r } => {
            let k = uniform("sphere")?;
            let (fr, _, _) = m.frame(frame).ok_or_else(|| refuse("a sphere would be sheared", HINT_ACROSS))?;
            (Surface::Sphere { frame: fr, r: r * k }, Uv::ID)
        }
        Surface::Torus { frame, major, minor } => {
            let k = uniform("torus")?;
            let (fr, _, _) = m.frame(frame).ok_or_else(|| refuse("a torus would be sheared", HINT_ACROSS))?;
            (Surface::Torus { frame: fr, major: major * k, minor: minor * k }, Uv::ID)
        }
        Surface::BSpline(b) => {
            let mut b = b.clone();
            b.ctrl.iter_mut().for_each(|q| *q = m.p(*q));
            (Surface::BSpline(b), Uv::ID)
        }
        // B + d·n scales to (k B) + (k d)·n: the base's image with the distance scaled, parameters and pcurves kept
        Surface::Offset { base, dist } => {
            let k = uniform("offset surface")?;
            let (b, uv) = map_surface(base, m)?;
            (Surface::Offset { base: Box::new(b), dist: dist * k }, uv)
        }
        Surface::Revolution { .. } | Surface::Extrusion { .. } | Surface::Screw { .. } | Surface::Sweep(_) | Surface::Blend(_) => {
            return Err(refuse(
                "this face is a revolution, extrusion, screw, sweep or blend surface, whose scaling is not built yet",
                "rebuild the body from a sketch at the size you need, or scale a body made of planes, cylinders, cones, spheres and free-form faces",
            ))
        }
    })
}

/// A round face that unequal factors would stretch out of its kind (a sphere into an ellipsoid, a cylinder or cone across its
/// axis into an elliptic one, a torus under any unequal factors) is written as its exact rational B-spline patch (poles kept,
/// corner and knot parameters equal to the surface's angles; along a cylinder or cone the patch spans the face's own range),
/// then the control net is mapped: a rational patch maps exactly under an affine map. Only when every pcurve of the face is an
/// iso line at a knot of the net (a seam, a rim, an equator, a pole, a cut along a knot circle), so the face's trims stay where
/// they are; any other trim (a slanted cut) is refused rather than moved. The scaled body is checked afterwards (valid, the
/// volume times the product of the factors), see `exec_scale`.
fn sphere_as_nurbs(b: &Body, f: FaceId, m: &Map) -> Result<Option<Surface>, FeatureError> {
    use std::f64::consts::{FRAC_PI_2, TAU};
    let sph = &b.face(f).surface;
    if m.uniform.is_some() {
        return Ok(None);
    }
    // the pcurves' v range (a cylinder or cone patch spans the face, so its rims are the patch's end knots)
    let v_range = || -> Option<(f64, f64)> {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for &l in &b.face(f).loops {
            for &c in &b.lp(l).coedges {
                let Some(Curve2::Line { o, d }) = &b.coedge(c).pcurve else { return None };
                let (t0, t1) = b.coedge_params(c);
                for t in [t0, t1] {
                    let y = o.y + d.y * t;
                    lo = lo.min(y);
                    hi = hi.max(y);
                }
            }
        }
        (hi > lo + 1e-12).then_some((lo, hi))
    };
    let what = sph.kind();
    // the patch's turn starts where the face's own parameters do (the smallest u its trims reach: a seam, or a side of a
    // quarter round), so the recomputed pcurves keep the face's u values inside the patch's range and its meridian trims
    // fall on knots wherever the surface's frame puts its zero angle
    let mut u0 = f64::INFINITY;
    for &l in &b.face(f).loops {
        for &c in &b.lp(l).coedges {
            if let Some(Curve2::Line { o, d }) = &b.coedge(c).pcurve {
                let (t0, t1) = b.coedge_params(c);
                u0 = u0.min(o.x + d.x * t0).min(o.x + d.x * t1);
            }
        }
    }
    let u0 = if u0.is_finite() { u0 } else { 0.0 };
    // a torus is periodic in v as well: its patch starts at the smallest v of the face the same way
    let v0 = v_range().map_or(0.0, |(lo, _)| lo);
    let (u_dom, v_dom, v_period) = match sph {
        Surface::Sphere { .. } => ((u0, u0 + TAU), (-FRAC_PI_2, FRAC_PI_2), None),
        Surface::Torus { major, minor, .. } => {
            // A tube that reaches the axis (a horn torus, minor = major; a spindle, minor > major) pinches to a point on it where
            // major + minor cos v = 0. On the patch that point is a whole row of the net collapsed inside the domain, which the
            // mesher cannot fill (the face gives no triangles, after a long search): refused when the face runs across it. A
            // face that stays clear of it (a band on a spindle's outer part) goes on.
            if *minor >= *major * (1.0 - 1e-12) {
                let pinch = (-*major / *minor).clamp(-1.0, 1.0).acos();
                if let Some((lo, hi)) = v_range() {
                    let across = [pinch, -pinch].iter().any(|&s| (-2..=2).any(|k| {
                        let v = s + k as f64 * TAU;
                        v > lo + 1e-9 && v < hi - 1e-9
                    }));
                    if across {
                        return Err(refuse(
                            "a torus whose tube reaches its axis pinches to a point there, and stretched unevenly that point cannot be meshed",
                            "scale it by one factor on all three axes, or cut the torus clear of its axis before the stretch",
                        ));
                    }
                }
            }
            ((u0, u0 + TAU), (v0, v0 + TAU), Some(TAU))
        }
        Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => {
            // only when the section would not stay round (otherwise the face stays a cylinder or cone)
            let (x, y, z) = (m.v(frame.x), m.v(frame.y), m.v(frame.z));
            if orthogonal(x, y) && orthogonal(x, z) && orthogonal(y, z) && same(x.len(), y.len()) {
                return Ok(None);
            }
            let Some(vr) = v_range() else {
                return Err(refuse(&format!("a {what} face stretched across its axis has a trim that is not a straight line in its parameters, so it cannot be carried to an elliptic {what}"), HINT_ACROSS));
            };
            ((u0, u0 + TAU), vr, None)
        }
        _ => return Ok(None),
    };
    let n = ck_geom::convert::surface_to_nurbs(sph, u_dom, v_dom).map_err(|e| refuse(&format!("a {what} face could not be written as a B-spline patch: {e}"), HINT_ACROSS))?;
    let on_knots = |knots: &[f64], v: f64, period: Option<f64>| {
        knots.iter().any(|k| match period {
            Some(p) => {
                let d = (v - k).rem_euclid(p);
                d < 1e-9 || p - d < 1e-9
            }
            None => (k - v).abs() < 1e-9,
        })
    };
    for &l in &b.face(f).loops {
        for &c in &b.lp(l).coedges {
            let ok = match &b.coedge(c).pcurve {
                Some(Curve2::Line { o, d }) if d.x.abs() < 1e-12 => on_knots(&n.knots_u, o.x, Some(TAU)),
                Some(Curve2::Line { o, d }) if d.y.abs() < 1e-12 => on_knots(&n.knots_v, o.y, v_period),
                _ => false,
            };
            if !ok {
                let at = match &b.coedge(c).pcurve {
                    Some(Curve2::Line { o, d }) => format!(" (a line through u = {:.6}, v = {:.6} along ({:.3}, {:.3}))", o.x, o.y, d.x, d.y),
                    Some(_) => " (a curve)".to_string(),
                    None => " (no pcurve)".to_string(),
                };
                return Err(refuse(
                    &format!("a {what} face is trimmed along a curve that is not a meridian or a parallel through a knot of its B-spline form{at}, so the trim cannot be carried through a non-uniform scale"),
                    "cut the round face along an axis plane or a circle a quarter turn apart before the non-uniform scale, or scale first and cut afterwards",
                ));
            }
        }
    }
    Ok(Some(Surface::BSpline(Box::new(n))))
}

/// Scale the entities of whole lumps (every vertex, edge and face of `faces` belongs to them alone). All is checked
/// before anything changes: a refused face leaves the body as it was.
fn scale_faces(b: &mut Body, faces: &[FaceId], m: &Map) -> Result<bool, FeatureError> {
    let mut vs = vec![false; b.vertices.len()];
    let mut es: Vec<Option<(Curve, f64)>> = vec![None; b.edges.len()];
    let mut surfaces = Vec::with_capacity(faces.len());
    let mut converted: Vec<bool> = Vec::with_capacity(faces.len());
    let mut coedges: Vec<(CoedgeId, FaceId, Curve2)> = vec![];
    let mut edge_ids: Vec<EdgeId> = vec![];
    for &f in faces {
        let conv = sphere_as_nurbs(b, f, m)?;
        converted.push(conv.is_some());
        let src = conv.unwrap_or_else(|| b.face(f).surface.clone());
        surfaces.push(map_surface(&src, m)?);
        for &l in &b.face(f).loops.clone() {
            for &c in &b.lp(l).coedges.clone() {
                let e = b.coedge(c).edge;
                if es[e.idx()].is_none() {
                    let ed = b.edge(e);
                    es[e.idx()] = Some(map_curve(&ed.curve, m)?);
                    vs[ed.v0.idx()] = true;
                    vs[ed.v1.idx()] = true;
                    edge_ids.push(e);
                }
            }
        }
    }
    // pcurves, now that every edge's parameter factor is known
    for (k, (&f, (sf, uv))) in faces.iter().zip(&surfaces).enumerate() {
        for &l in &b.face(f).loops.clone() {
            for &c in &b.lp(l).coedges.clone() {
                let Some(pc) = &b.coedge(c).pcurve else { continue };
                let lam = es[b.coedge(c).edge.idx()].as_ref().map_or(1.0, |e| e.1);
                if converted[k] {
                    // the sphere's angles are not the rational patch's parameters between knots: the edge's pcurve is
                    // found again on the patch (a pole edge, a single point, keeps its iso line)
                    let ed = b.edge(b.coedge(c).edge);
                    let (cv, _) = es[b.coedge(c).edge.idx()].as_ref().unwrap();
                    let (a0, a1) = (ed.t0 * lam, ed.t1 * lam);
                    if cv.eval(a0).dist(cv.eval(0.5 * (a0 + a1))) > 1e-9 {
                        let pc2 = ck_geom::pcurve::pcurve_of(sf, cv, a0, a1, 1e-9)
                            .map_err(|e| refuse(&format!("a trim of the sphere could not be found again on its B-spline form: {e}"), HINT_ACROSS))?;
                        // a seam is two coedges of one edge: each keeps its own turn of u (0 or 2 pi) from the old pcurve
                        let q_old = pc.eval(a0 / lam);
                        let q_new = pc2.eval(a0);
                        let turn = ((q_old.x - q_new.x) / std::f64::consts::TAU).round() * std::f64::consts::TAU;
                        // a torus is periodic in v too: its v seam keeps its own turn the same way
                        let turn_v = if matches!(b.face(f).surface, Surface::Torus { .. }) {
                            ((q_old.y - q_new.y) / std::f64::consts::TAU).round() * std::f64::consts::TAU
                        } else {
                            0.0
                        };
                        let pc2 = match pc2 {
                            Curve2::BSpline(sp) => Curve2::BSpline(sp.map(|q| Vec2::new(q.x + turn, q.y + turn_v))),
                            Curve2::Line { o, d } => Curve2::Line { o: Vec2::new(o.x + turn, o.y + turn_v), d },
                            other => other,
                        };
                        coedges.push((c, f, pc2));
                        continue;
                    }
                }
                if uv.is_identity() && lam == 1.0 {
                    continue;
                }
                coedges.push((c, f, map_pcurve(pc, uv, lam)?));
            }
        }
    }
    // ---- apply
    let kmax = m.v(Vec3::X).len().max(m.v(Vec3::Y).len()).max(m.v(Vec3::Z).len());
    for (i, v) in b.vertices.iter_mut().enumerate() {
        if vs[i] {
            v.p = m.p(v.p);
            v.tol *= kmax;
        }
    }
    for e in edge_ids {
        let (curve, lam) = es[e.idx()].take().unwrap();
        let ed = &mut b.edges[e.idx()];
        ed.curve = curve;
        ed.t0 *= lam;
        ed.t1 *= lam;
        ed.tol *= kmax;
    }
    for (c, _, pc) in coedges {
        b.coedges[c.idx()].pcurve = Some(pc);
    }
    for (&f, (s, _)) in faces.iter().zip(surfaces) {
        b.faces[f.idx()].surface = s;
    }
    Ok(converted.iter().any(|&c| c))
}

/// Is every face of `faces` that became a rational patch (`b` before the scale, `c` after) the image of the round surface it
/// had? Every vertex of its triangles in the result's own tessellation, mapped back by the inverse of the scale
/// (`x -> at + (x - at) / f`), must lie on the old surface (its closest point, untrimmed, from the surface's closed form), and
/// every such face must have triangles. Independent of the control net that built the patch; it says nothing about where the
/// face is trimmed (the volume and the closed mesh judge that). The vertices are single precision, so each is first put back on
/// the new patch in double precision (its closest point there); the bound is then 1e-7 of the old body's size, measured from
/// the scale point, whatever the distance from the origin or the factors.
fn maps_back(b: &Body, c: &Body, faces: &[FaceId], fac: [f64; 3], at: Vec3) -> bool {
    let round = |f: FaceId| {
        matches!(b.face(f).surface, Surface::Sphere { .. } | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Torus { .. })
            && matches!(c.face(f).surface, Surface::BSpline(_))
    };
    let mine: Vec<FaceId> = faces.iter().copied().filter(|&f| round(f)).collect();
    if mine.is_empty() {
        return false;
    }
    let m = ck_tess::mesh::tessellate_memo(c).mesh;
    let ids: Vec<FaceId> = c.face_ids().collect();
    let (lo, hi) = b.bbox();
    let size = (hi - lo).len();
    let mut seen = vec![false; c.faces.len()];
    let step = (m.tri_face.len() / 3000).max(1);
    for (t, &fi) in m.tri_face.iter().enumerate() {
        let Some(&f) = ids.get(fi as usize) else { continue };
        if !mine.contains(&f) {
            continue;
        }
        seen[f.idx()] = true;
        // (one vertex per triangle, at most about 3000 triangles in all: the closest-point search on a patch is not free)
        if t % step != 0 {
            continue;
        }
        {
            let k = t % 3;
            let i = 9 * t + 3 * k;
            let Some(xyz) = m.positions.get(i..i + 3) else { return false };
            let (_, _, p) = c.face(f).surface.closest_point(Vec3::new(xyz[0] as f64, xyz[1] as f64, xyz[2] as f64));
            let d = Vec3::new((p.x - at.x) / fac[0], (p.y - at.y) / fac[1], (p.z - at.z) / fac[2]);
            let (_, _, s) = b.face(f).surface.closest_point(at + d);
            if !((s - at - d).len() <= 1e-7 * size) {
                return false;
            }
        }
    }
    mine.iter().all(|f| seen[f.idx()])
}

/// The fixed point when none is given (`about: "centroid"`, the default): the centre of mass of the selected solids, or
/// the centre of the box of the selected surface bodies when there is no solid.
fn centroid(br: &Brep, solid_faces: &[FaceId], surf_hit: &[usize]) -> Vec3 {
    if let (Some(b), false) = (&br.body, solid_faces.is_empty()) {
        let mut c = ck_ops::boolean::assemble::rebuild_in_order(b, solid_faces);
        ck_topo::region::rebuild_lumps(&mut c);
        let com = ck_topo::mass::mass_props(&c).com;
        if com.x.is_finite() && com.y.is_finite() && com.z.is_finite() {
            return com;
        }
    }
    let boxes = surf_hit.iter().map(|&i| br.surfs[i].1.bbox());
    let (lo, hi) = boxes.fold((None, None), |(lo, hi): (Option<Vec3>, Option<Vec3>), (a, b)| (Some(lo.map_or(a, |l| l.min(a))), Some(hi.map_or(b, |h| h.max(b)))));
    match (lo, hi) {
        (Some(l), Some(h)) => (l + h) * 0.5,
        _ => Vec3::ZERO,
    }
}

/// [`Body::bbox_of_faces`] widened by the mesh of the faces.
fn surface_box(b: &Body, faces: &[FaceId]) -> (Vec3, Vec3) {
    let (mut lo, mut hi) = b.bbox_of_faces(faces);
    let mesh = ck_tess::mesh::tessellate_memo(b).mesh;
    let chosen: ck_core::fxhash::FxHashSet<FaceId> = faces.iter().copied().collect();
    let ids: Vec<FaceId> = b.face_ids().collect();
    for (t, &w) in mesh.positions.chunks_exact(9).zip(&mesh.tri_face) {
        if ids.get(w as usize).is_some_and(|f| chosen.contains(f)) {
            for p in t.chunks_exact(3) {
                let q = Vec3::new(p[0] as f64, p[1] as f64, p[2] as f64);
                lo = lo.min(q);
                hi = hi.max(q);
            }
        }
    }
    (lo, hi)
}

pub fn exec_scale(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    if br.body.is_none() && br.surfs.is_empty() {
        return Err(crate::messages::no_body());
    }
    let fac = factors(state, &f.raw)?;
    let (solid_faces, surf_hit) = select(br, f)?;
    let at = match vec3(state, f.raw.get("at"))? {
        Some(a) => a,
        None => match vec3(state, f.raw.get("origin"))? {
            Some(a) => a,
            None if f.raw.get_str("about") == Some("origin") => Vec3::ZERO,
            None => centroid(br, &solid_faces, &surf_hit),
        },
    };
    if fac == [1.0, 1.0, 1.0] {
        return Ok(());
    }
    let lin = Mat3 { c: [Vec3::new(fac[0], 0.0, 0.0), Vec3::new(0.0, fac[1], 0.0), Vec3::new(0.0, 0.0, fac[2])] };
    let x = Xform { r: lin, t: at - (Xform { r: lin, t: Vec3::ZERO }).apply_vec(at) };
    let uniform = (same(fac[0], fac[1]) && same(fac[1], fac[2])).then_some(fac[0]);
    let m = Map { x, uniform };
    // every selected body is checked before the first changes
    let mut trial: Vec<Body> = vec![];
    let work = |b: &Body, faces: &[FaceId], closed: bool| -> Result<Body, FeatureError> {
        // A factor that squashes the selection below the model tolerance along an axis (its edges collapse, its volume
        // goes to 0: a flat, rank-2 image), or blows it past any model size (the numbers overflow), gives no body worth
        // keeping: refused with the size it would have.
        // The box of vertices and edges misses the bulge of a round face (a sphere has no extent across the plane of its
        // seam), so the mesh of the faces is measured too.
        let (lo, hi) = surface_box(b, faces);
        let ext = [hi.x - lo.x, hi.y - lo.y, hi.z - lo.z];
        for (k, axis) in ["x", "y", "z"].iter().enumerate() {
            let e = ext[k] * fac[k];
            if ext[k] > 0.0 && e < 10.0 * super::TOL {
                return Err(refuse(
                    &format!("the factor {:e} along {axis} squashes the body to {e:.1e} mm across, below the model tolerance, so it would be flat", fac[k]),
                    "use a factor that keeps the body thicker than 0.00001 mm along every axis",
                ));
            }
            if !e.is_finite() || e > MAX_SIZE {
                return Err(refuse(
                    &format!("the factor {:e} along {axis} makes the body {e:.1e} mm across, past the largest model size of {MAX_SIZE:.0e} mm", fac[k]),
                    "use a smaller factor",
                ));
            }
        }
        let mut c = b.clone();
        if scale_faces(&mut c, faces, &m)? {
            // round faces were rewritten as B-spline patches: the result must be as valid as before, and a closed
            // selection must hold its old volume times the product of the factors (measured on the new faces)
            let before = ck_check::validate(b, super::TOL).len();
            let issues = ck_check::validate(&c, super::TOL);
            if issues.len() > before {
                let i = &issues[0];
                return Err(refuse(&format!("the stretched round faces do not close into a valid body ({} {})", i.code, i.entity), HINT_ACROSS));
            }
            let vol = |x: &Body| {
                let mut l = ck_ops::boolean::assemble::rebuild_in_order(x, faces);
                ck_topo::region::rebuild_lumps(&mut l);
                ck_topo::mass::mass_props(&l).volume
            };
            let (v0, v1) = (vol(b), vol(&c));
            let want = v0 * fac[0] * fac[1] * fac[2];
            let off = (v1 - want).abs() / want.abs();
            // (the mass integral of trimmed rational patches is good to about 1e-6: a torus cut on a meridian reads 2.3e-7 off,
            // a quarter torus 1.1e-7. Past 1e-7 and within 1e-5 the body stands only when its shape checks out on its own.)
            if closed && v0.is_finite() && v0.abs() > 0.0 && !(off <= 1e-7 || (off <= 1e-5 && maps_back(b, &c, faces, fac, at))) {
                return Err(refuse(&format!("the stretched body measures {v1:.9e} instead of {want:.9e}"), HINT_ACROSS));
            }
        }
        // and it must mesh as closed as it did: a stretched horn torus (its tube touching the axis) is valid and holds the
        // right volume, yet its one face gives no triangles, and so does a ball shrunk to a few tolerances across
        let open = super::move_face::mesh_open(&c);
        if open > 0 && open > super::move_face::mesh_open(b) {
            return Err(refuse("the scaled faces do not mesh into a closed surface (a face gives no triangles, or its triangles leave a gap)", "use a factor nearer 1, or one factor on all three axes"));
        }
        Ok(c)
    };
    let solid = match (&br.body, solid_faces.is_empty()) {
        (Some(b), false) => Some(work(b, &solid_faces, true)?),
        _ => None,
    };
    for &i in &surf_hit {
        let b = &br.surfs[i].1;
        let faces: Vec<FaceId> = b.face_ids().collect();
        trial.push(work(b, &faces, false)?);
    }
    if let Some(s) = solid {
        br.body = Some(s);
    }
    for (i, b) in surf_hit.into_iter().zip(trial) {
        br.surfs[i].1 = b;
    }
    Ok(())
}
