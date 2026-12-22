//! Extension of a face on a cylinder or a cone whose boundary is made of rims (circles or arcs about the axis, each at
//! one height) and rails (lines along the rulings): the side wall of an extruded circle or arc, the wall a revolved line
//! makes, closed round the axis by a seam or open.
//!
//! - Across a rim, by a distance measured along the ruling: the rim moves along the axis to the height that distance
//!   reaches (`d cos(semi-angle)` on a cone, `d` on a cylinder) and the rails stretch to it. A cone's rim moves on its
//!   own ruling, so its radius follows the cone; an extension that would reach the apex is refused.
//! - Across a rail of a cylinder, by a distance measured along the circle: the rail turns about the axis by `d / r` and
//!   the two rim arcs grow to it. A turn that would close the wall on itself (a full turn or more) is refused.
//!
//! The face keeps its surface, sense and name; the moved edge and the edges that end on it are rebuilt (fresh edges,
//! the same directions, their pcurves moved with them), the other edges stay. The result is checked independently of
//! the construction: the face's area, integrated over the new face, must equal the closed form of the rectangle in
//! the surface's parameters, and the face must validate clean.
//!
//! The analytic cases `extend_face` already takes (a plane's straight edge, a cylinder rim on a face that is not
//! closed round its axis) do not come here, so their results stay as they were.

use super::{End, ExtendError};
use crate::surfacing::knit::BodyExt;
use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::{Body, CoedgeId, EdgeId, FaceId, VertexId};
use std::f64::consts::TAU;

fn unsupported(detail: impl Into<String>) -> ExtendError {
    ExtendError::detail("extendUnsupported", detail)
}

/// The surface as an axis and a radius law: radius `r + k h` at the height `h` along `frame.z` from `frame.o`
/// (`k` = tan(semi-angle), 0 on a cylinder).
struct Axial {
    frame: Frame,
    r: f64,
    k: f64,
}

impl Axial {
    fn of(s: &Surface) -> Option<Axial> {
        let (frame, r, k) = match s {
            Surface::Cylinder { frame, r } => (*frame, *r, 0.0),
            Surface::Cone { frame, r, semi_angle } => (*frame, *r, semi_angle.tan()),
            _ => return None,
        };
        // an orthonormal frame only (a scaled or sheared one is not a circular cylinder or cone)
        let unit = |v: Vec3| (v.len() - 1.0).abs() <= 1e-9;
        let ortho = frame.x.dot(frame.y).abs() <= 1e-9 && frame.x.dot(frame.z).abs() <= 1e-9 && frame.y.dot(frame.z).abs() <= 1e-9;
        (unit(frame.x) && unit(frame.y) && unit(frame.z) && ortho && r.is_finite() && k.is_finite()).then_some(Axial { frame, r, k })
    }
    fn h(&self, p: Vec3) -> f64 {
        (p - self.frame.o).dot(self.frame.z)
    }
    fn rad(&self, h: f64) -> f64 {
        self.r + self.k * h
    }
    /// The point's offset from the axis (perpendicular to it).
    fn radial(&self, p: Vec3) -> Vec3 {
        let q = p - self.frame.o;
        q - self.frame.z * q.dot(self.frame.z)
    }
    /// Distance along a ruling per unit of height.
    fn slant(&self) -> f64 {
        (1.0 + self.k * self.k).sqrt()
    }
}

#[derive(Clone, Copy, Debug)]
enum Kind {
    /// a circle or arc about the axis at height `h`
    Rim { h: f64 },
    /// a line along one ruling
    Rail,
}

fn classify(ax: &Axial, b: &Body, e: EdgeId, tol: f64) -> Option<Kind> {
    let ed = b.edge(e);
    match &ed.curve {
        Curve::Circle { frame: cf, r: rc } => {
            if cf.z.cross(ax.frame.z).len() > 1e-9 {
                return None;
            }
            let h = ax.h(cf.o);
            if ax.radial(cf.o).len() > tol || (rc - ax.rad(h)).abs() > tol || !(*rc > tol) {
                return None;
            }
            Some(Kind::Rim { h })
        }
        Curve::Line { .. } => {
            let (p, q) = (ed.curve.eval(ed.t0), ed.curve.eval(ed.t1));
            // both ends on the surface, at one angle about the axis: the segment is on that ruling
            let (rp, rq) = (ax.radial(p), ax.radial(q));
            let on = |x: Vec3, rx: Vec3| (rx.len() - ax.rad(ax.h(x))).abs() <= tol;
            if !(on(p, rp) && on(q, rq)) || !(rp.len() > tol && rq.len() > tol) {
                return None;
            }
            let (up, uq) = (rp.normalize(), rq.normalize());
            (up.dot(uq) > 0.0 && up.cross(uq).len() * rp.len().min(rq.len()) <= tol).then_some(Kind::Rail)
        }
        _ => None,
    }
}

/// The face's live coedges in loop order (one loop only).
fn single_loop(b: &Body, f: FaceId) -> Option<Vec<CoedgeId>> {
    let loops: Vec<_> = b.face(f).loops.iter().copied().filter(|&l| b.lp(l).alive).collect();
    if loops.len() != 1 {
        return None;
    }
    Some(b.lp(loops[0]).coedges.iter().copied().filter(|&c| b.coedge(c).alive).collect())
}

/// Area of a face (the generic integrator over its pcurves, unsigned).
fn area(b: &Body, f: FaceId) -> f64 {
    ck_topo::mass::face_integral::<1>(b, f, 2, &|_, n| [n.len()])[0].abs()
}

/// A pcurve that is a line of constant `v` (a rim) moved to height `v`, or None.
fn rim_pcurve(pc: &Option<Curve2>, v: f64) -> Option<Curve2> {
    match pc {
        Some(Curve2::Line { o, d }) if d.y.abs() <= 1e-12 * d.len().max(1e-300) => Some(Curve2::Line { o: Vec2::new(o.x, v), d: *d }),
        _ => None,
    }
}

/// The pcurve of a rail rebuilt as `line` (unit speed): the old pcurve's `u` kept (the seam's two uses differ by a
/// turn), `v` the height along the line.
fn rail_pcurve(ax: &Axial, pc: &Option<Curve2>, line: &Curve, u: Option<f64>) -> Option<Curve2> {
    let Some(Curve2::Line { o, d }) = pc else { return None };
    if d.x.abs() > 1e-12 * d.len().max(1e-300) {
        return None;
    }
    let Curve::Line { o: lo, d: ld } = line else { return None };
    Some(Curve2::Line { o: Vec2::new(u.unwrap_or(o.x), ax.h(*lo)), d: Vec2::new(0.0, ld.dot(ax.frame.z)) })
}

/// Extend `e` of face `f` when the face is on a cylinder or a cone and the case is one `extend_face`'s analytic code
/// does not build (a face closed round its axis, any cone face, a cylinder's rail). `None`: not such a case.
pub(super) fn try_extend(out: &mut Body, f: FaceId, e: EdgeId, end: &End, tol: f64) -> Option<Result<(), ExtendError>> {
    let ax = Axial::of(&out.face(f).surface)?;
    let cone = matches!(out.face(f).surface, Surface::Cone { .. });
    let cos = single_loop(out, f)?;
    // every edge of the face is its own: used by this face only (a seam twice)
    let mut seam = false;
    for &c in &cos {
        let x = out.coedge(c).edge;
        let cs = out.edge_coedges(x);
        if cs.iter().any(|&k| out.coedge_face(k) != f) {
            return None;
        }
        seam |= cs.len() == 2;
    }
    let rail_move = matches!(out.edge(e).curve, Curve::Line { .. });
    if !(cone || seam || rail_move) {
        return None;
    }
    Some(extend_axial(out, f, e, end, tol, &ax, &cos, cone))
}

fn extend_axial(out: &mut Body, f: FaceId, e: EdgeId, end: &End, tol: f64, ax: &Axial, cos: &[CoedgeId], cone: bool) -> Result<(), ExtendError> {
    let d = match end {
        End::Distance(d) => *d,
        End::Surface(_) => return Err(unsupported("a face on a cylinder or a cone extends by a distance only")),
    };
    if !(d.is_finite() && d > tol) {
        return Err(unsupported("the extension distance must be larger than the tolerance"));
    }
    let mut kinds: Vec<(EdgeId, Kind)> = vec![];
    for &c in cos {
        let x = out.coedge(c).edge;
        if kinds.iter().any(|(y, _)| *y == x) {
            continue;
        }
        let Some(k) = classify(ax, out, x, tol) else {
            return Err(unsupported("the face is not bounded by circles about its axis and lines along its rulings"));
        };
        kinds.push((x, k));
    }
    let kind_of = |x: EdgeId| kinds.iter().find(|(y, _)| *y == x).map(|(_, k)| *k).unwrap();
    let before = area(out, f);
    let rebuilt = match kind_of(e) {
        Kind::Rim { h } => move_rim(out, e, h, d, tol, ax, &kinds)?,
        Kind::Rail if !cone => turn_rail(out, e, d, tol, ax, &kinds)?,
        Kind::Rail => return Err(unsupported("a cone's straight side does not extend: pick one of its circular edges")),
    };
    // rebuild the face: same surface, sense, name and coedge order; the rebuilt edges in place of the old ones
    let (surface, sense, name, shell) = {
        let fc = out.face(f);
        (fc.surface.clone(), fc.sense, fc.name.clone(), fc.shell)
    };
    let uses: Vec<(EdgeId, bool, Option<Curve2>)> = cos.iter().map(|&c| (out.coedge(c).edge, out.coedge(c).rev, out.coedge(c).pcurve.clone())).collect();
    let nf = out.add_face(shell, surface, sense, name);
    let nl = out.add_loop(nf);
    for (x, rev, pc) in uses {
        match rebuilt.iter().find(|r| r.old == x) {
            Some(r) => {
                let pc = (r.pcurve)(&pc);
                out.add_coedge(nl, r.new, rev, pc);
            }
            None => {
                out.add_coedge(nl, x, rev, pc);
            }
        }
    }
    for &c in cos {
        out.coedge_mut(c).alive = false;
    }
    for &l in &out.face(f).loops.clone() {
        out.lp_mut(l).alive = false;
    }
    out.face_mut(f).alive = false;
    for r in &rebuilt {
        out.edge_mut(r.old).alive = false;
    }
    for v in rebuilt.iter().flat_map(|r| r.dead_vertices.iter().copied()).collect::<Vec<_>>() {
        out.vertex_mut(v).alive = false;
    }
    // independent checks: the area of the new face against the closed form, and a clean face
    let after = area(out, nf);
    let want = before + rebuilt.iter().map(|r| r.added_area).sum::<f64>();
    if !((after - want).abs() <= 1e-7 * want.max(1e-300) + 1e-9) {
        return Err(unsupported(format!("the extended face did not check out: area {after} where the extension gives {want}")));
    }
    if let Some(i) = face_issues(out, nf, tol).first() {
        return Err(unsupported(format!("the extended face did not check out: {} {} {}", i.code, i.entity, i.detail)));
    }
    Ok(())
}

/// The validator's findings on the face alone, less those every open sheet has (its free edges, the Euler count of a
/// closed shell, a volume).
fn face_issues(b: &Body, f: FaceId, tol: f64) -> Vec<ck_check::Issue> {
    let probe = crate::surfacing::sheet::sheet(b, &[f]);
    ck_check::validate(&probe, tol)
        .into_iter()
        .filter(|i| !matches!(i.code, "SHELL_OPEN" | "EULER" | "VOLUME_NONPOSITIVE" | "SOLID_MULTIPLE_OUTERS" | "SHELL_DISCONNECTED"))
        .collect()
}

/// An edge rebuilt by the extension.
struct Rebuilt {
    old: EdgeId,
    new: EdgeId,
    /// the pcurve of a use of the new edge from the old use's
    pcurve: Box<dyn Fn(&Option<Curve2>) -> Option<Curve2>>,
    /// vertices only the old edges used (dead once they are)
    dead_vertices: Vec<VertexId>,
    /// the area the face gains through this edge (counted on the moved edge only)
    added_area: f64,
}

/// Move rim `e` (at height `h`) away from the face by `d` along the ruling; stretch the rails that end on it.
fn move_rim(out: &mut Body, e: EdgeId, h: f64, d: f64, tol: f64, ax: &Axial, kinds: &[(EdgeId, Kind)]) -> Result<Vec<Rebuilt>, ExtendError> {
    // the face spans two heights: the moved rim's and the far one's
    let mut far: Option<f64> = None;
    for &(x, k) in kinds {
        if let Kind::Rim { h: hx } = k {
            if (hx - h).abs() <= tol {
                if x != e {
                    return Err(unsupported("the face has another edge along this circle: extend a face whose edge here is one circle or arc"));
                }
            } else if far.is_some_and(|g: f64| (g - hx).abs() > tol) {
                return Err(unsupported("the face's circular edges lie at more than two heights"));
            } else {
                far = Some(hx);
            }
        }
    }
    let Some(hf) = far else { return Err(unsupported("the face has no circular edge across from this one")) };
    let dir = if h > hf { 1.0 } else { -1.0 };
    let dh = d / ax.slant();
    let hn = h + dir * dh;
    let (r0, rn) = (ax.rad(h), ax.rad(hn));
    if !(r0 > tol && rn > 10.0 * tol) {
        return Err(unsupported(format!(
            "the cone narrows to its apex {:.6} mm along the wall from this edge, before the extension ends: it does not grow across the apex",
            if ax.k != 0.0 { (r0 / ax.k.abs()) * ax.slant() } else { 0.0 }
        )));
    }
    let ed = out.edge(e).clone();
    let Curve::Circle { frame: cf, .. } = ed.curve else { unreachable!() };
    let moved = Curve::Circle { frame: Frame { o: cf.o + ax.frame.z * (hn - h), ..cf }, r: rn };
    let n0 = out.add_vertex(moved.eval(ed.t0));
    let n1 = if ed.v1 == ed.v0 { n0 } else { out.add_vertex(moved.eval(ed.t1)) };
    let span = (ed.t1 - ed.t0).abs();
    // closed-form area gained: a band of the cone (or cylinder) between the two heights over the rim's angle
    let added = span * 0.5 * (r0 + rn) * d;
    let ne = out.add_edge(moved, ed.t0, ed.t1, n0, n1);
    let mut out_list = vec![Rebuilt {
        old: e,
        new: ne,
        pcurve: Box::new(move |pc: &Option<Curve2>| rim_pcurve(pc, hn)),
        dead_vertices: if ed.v1 == ed.v0 { vec![ed.v0] } else { vec![ed.v0, ed.v1] },
        added_area: added,
    }];
    // the rails that end on the moved rim: from the moved corner to their far end, in their own direction
    for &(x, k) in kinds {
        if x == e || !matches!(k, Kind::Rail) {
            continue;
        }
        let xe = out.edge(x).clone();
        let at0 = xe.v0 == ed.v0 || xe.v0 == ed.v1;
        let at1 = xe.v1 == ed.v0 || xe.v1 == ed.v1;
        if at0 && at1 {
            return Err(unsupported("a straight edge of the face starts and ends on the moved edge"));
        }
        if !(at0 || at1) {
            continue;
        }
        let corner = |v: VertexId| if v == ed.v0 { n0 } else { n1 };
        let (a, bv) = if at0 { (corner(xe.v0), xe.v1) } else { (xe.v0, corner(xe.v1)) };
        let (pa, pb) = (out.vertex(a).p, out.vertex(bv).p);
        if !(pa.dist(pb) > tol) {
            return Err(unsupported("a stretched straight edge would have no length"));
        }
        let line = Curve::line_through(pa, pb);
        let len = pa.dist(pb);
        let nx = out.add_edge(line.clone(), 0.0, len, a, bv);
        let axc = Axial { frame: ax.frame, r: ax.r, k: ax.k };
        out_list.push(Rebuilt {
            old: x,
            new: nx,
            pcurve: Box::new(move |pc: &Option<Curve2>| rail_pcurve(&axc, pc, &line, None)),
            dead_vertices: vec![],
            added_area: 0.0,
        });
    }
    Ok(out_list)
}

/// Turn rail `e` of a cylinder face away from the face by the angle `d / r`; grow the two rim arcs that end on it.
fn turn_rail(out: &mut Body, e: EdgeId, d: f64, tol: f64, ax: &Axial, kinds: &[(EdgeId, Kind)]) -> Result<Vec<Rebuilt>, ExtendError> {
    let r = ax.r;
    if !(r > tol) {
        return Err(unsupported("the cylinder has no radius"));
    }
    let dt = d / r;
    let ed = out.edge(e).clone();
    if ed.v0 == ed.v1 {
        return Err(unsupported("the straight edge has one vertex"));
    }
    // the arc at each end of the rail
    let mut arcs: Vec<(EdgeId, bool, VertexId)> = vec![];
    for &(x, k) in kinds {
        if x == e {
            continue;
        }
        let xe = out.edge(x);
        let hits: Vec<VertexId> = [ed.v0, ed.v1].into_iter().filter(|&v| xe.v0 == v || xe.v1 == v).collect();
        if hits.is_empty() {
            continue;
        }
        if !matches!(k, Kind::Rim { .. }) || hits.len() != 1 || xe.v0 == xe.v1 {
            return Err(unsupported("the straight edge must run between two arcs about the axis"));
        }
        // the end of the arc on the rail: t1 (grows with t) or t0 (grows against t)
        arcs.push((x, xe.v1 == hits[0], hits[0]));
    }
    if arcs.len() != 2 || arcs[0].2 == arcs[1].2 {
        return Err(unsupported("the straight edge must run between two arcs about the axis"));
    }
    let mut list = vec![];
    let mut corner: Vec<(VertexId, VertexId, f64)> = vec![]; // (old rail vertex, new vertex, new arc parameter there)
    for &(x, at_t1, v) in &arcs {
        let xe = out.edge(x).clone();
        let (t0, t1) = if at_t1 { (xe.t0, xe.t1 + dt) } else { (xe.t0 - dt, xe.t1) };
        if !(t1 - t0 < TAU - tol / r) {
            return Err(ExtendError::detail("extendFolds", "the extension would wrap the wall round its axis onto itself: extend it by less than the rest of the turn"));
        }
        let tn = if at_t1 { t1 } else { t0 };
        let nv = out.add_vertex(xe.curve.eval(tn));
        let (v0, v1) = if at_t1 { (xe.v0, nv) } else { (nv, xe.v1) };
        let nx = out.add_edge(xe.curve.clone(), t0, t1, v0, v1);
        corner.push((v, nv, tn));
        list.push(Rebuilt { old: x, new: nx, pcurve: Box::new(|pc: &Option<Curve2>| pc.clone()), dead_vertices: vec![], added_area: 0.0 });
    }
    // the rail at its new angle, in its own direction
    let at = |v: VertexId| corner.iter().find(|c| c.0 == v).map(|c| c.1).unwrap();
    let (a, bv) = (at(ed.v0), at(ed.v1));
    let (pa, pb) = (out.vertex(a).p, out.vertex(bv).p);
    let height = pa.dist(pb);
    if !(height > tol) {
        return Err(unsupported("the straight edge has no length"));
    }
    let line = Curve::line_through(pa, pb);
    let nx = out.add_edge(line.clone(), 0.0, height, a, bv);
    // the rail's u on the surface: read off an arc's pcurve at its new end (the arcs' pcurves run with their parameter)
    let arc_pc: Vec<(EdgeId, f64)> = arcs.iter().zip(corner.iter()).map(|(&(x, _, _), c)| (x, c.2)).collect();
    let uses: Vec<(Option<Curve2>, f64)> = arc_pc
        .iter()
        .filter_map(|&(x, t)| out.edge(x).coedges.iter().copied().find(|&c| out.coedge(c).alive).map(|c| (out.coedge(c).pcurve.clone(), t)))
        .collect();
    let u_new = uses.iter().find_map(|(pc, t)| pc.as_ref().map(|p| p.eval(*t).x));
    let axc = Axial { frame: ax.frame, r: ax.r, k: ax.k };
    list.push(Rebuilt {
        old: e,
        new: nx,
        pcurve: Box::new(move |pc: &Option<Curve2>| rail_pcurve(&axc, pc, &line, u_new).filter(|_| u_new.is_some())),
        dead_vertices: vec![ed.v0, ed.v1],
        added_area: dt * r * height,
    });
    Ok(list)
}

#[cfg(test)]
mod tests {
    use super::super::{extend, Shape};
    use super::*;
    use ck_topo::body::{FaceName, Role};
    use std::f64::consts::PI;

    fn side(feat: &str) -> FaceName {
        FaceName { feature: feat.into(), role: Role::Side("e1".into()), region: None, suffix: String::new() }
    }

    /// A full turn of a cylinder (r, heights 0..hgt) about `fr.z` with a seam on `fr.x`, built like an extruded circle.
    fn tube(fr: Frame, r: f64, hgt: f64) -> Body {
        let mut b = Body::new();
        let lump = b.add_lump();
        let shell = b.add_shell(lump);
        let f = b.add_face(shell, Surface::Cylinder { frame: fr, r }, true, side("F2"));
        let rim = |z: f64| Curve::Circle { frame: Frame { o: fr.o + fr.z * z, ..fr }, r };
        let p0 = fr.o + fr.x * r;
        let p1 = p0 + fr.z * hgt;
        let (v0, v1) = (b.add_vertex(p0), b.add_vertex(p1));
        let bottom = b.add_edge(rim(0.0), 0.0, TAU, v0, v0);
        let top = b.add_edge(rim(hgt), 0.0, TAU, v1, v1);
        let seam = b.add_edge(Curve::line_through(p0, p1), 0.0, hgt, v0, v1);
        let lp = b.add_loop(f);
        b.add_coedge(lp, bottom, false, Some(Curve2::Line { o: Vec2::new(0.0, 0.0), d: Vec2::new(1.0, 0.0) }));
        b.add_coedge(lp, seam, false, Some(Curve2::Line { o: Vec2::new(TAU, 0.0), d: Vec2::new(0.0, 1.0) }));
        b.add_coedge(lp, top, true, Some(Curve2::Line { o: Vec2::new(0.0, hgt), d: Vec2::new(1.0, 0.0) }));
        b.add_coedge(lp, seam, true, Some(Curve2::Line { o: Vec2::new(0.0, 0.0), d: Vec2::new(0.0, 1.0) }));
        b
    }

    fn rim_at(b: &Body, fr: &Frame, z: f64) -> EdgeId {
        b.edge_ids()
            .find(|&e| {
                let ed = b.edge(e);
                matches!(ed.curve, Curve::Circle { .. }) && ((ed.curve.eval(ed.t0) - fr.o).dot(fr.z) - z).abs() < 1e-6
            })
            .unwrap()
    }

    fn face_area(b: &Body) -> f64 {
        b.face_ids().map(|f| area(b, f)).sum()
    }

    fn turned(o: Vec3) -> Frame {
        // the corpus rotation (an exact rational rotation matrix), its columns as the frame
        let x = Vec3::new(0.6, 0.8, 0.0);
        let y = Vec3::new(-0.224, 0.168, 0.96);
        Frame { o, x, y, z: x.cross(y) }
    }

    #[test]
    fn closed_tube_rim_grows_along_the_axis() {
        for (s, o) in [(1.0, Vec3::ZERO), (1.0, Vec3::new(1e5, -2e5, 5e4)), (0.01, Vec3::ZERO), (1000.0, Vec3::ZERO), (0.01, Vec3::new(1e5, -2e5, 5e4))] {
            for fr in [Frame { o, x: Vec3::X, y: Vec3::Y, z: Vec3::Z }, turned(o)] {
                let (r, hgt, d) = (10.0 * s, 30.0 * s, 12.0 * s);
                let body = tube(fr, r, hgt);
                let top = rim_at(&body, &fr, hgt);
                let out = extend(&body, &[top], Shape::Same, &End::Distance(d), "F4", 1e-6).unwrap();
                let a = face_area(&out);
                let want = TAU * r * (hgt + d);
                assert!((a - want).abs() <= 1e-8 * want, "scale {s} at {o:?}: area {a} want {want}");
                assert!(out.face_ids().all(|f| face_issues(&out, f, 1e-6).is_empty()), "{:?}", out.face_ids().map(|f| face_issues(&out, f, 1e-6)).collect::<Vec<_>>());
                let rims: Vec<f64> = out.edge_ids().filter(|&e| matches!(out.edge(e).curve, Curve::Circle { .. })).map(|e| (out.edge(e).curve.eval(0.0) - fr.o).dot(fr.z)).collect();
                assert_eq!(rims.len(), 2);
                assert!(rims.iter().any(|z| (z - (hgt + d)).abs() < 1e-9 * (1.0 + o.len())), "{rims:?}");
                // the bottom rim the other way
                let bottom = rim_at(&body, &fr, 0.0);
                let out = extend(&body, &[bottom], Shape::Same, &End::Distance(d), "F4", 1e-6).unwrap();
                assert!((face_area(&out) - want).abs() <= 1e-8 * want);
            }
        }
    }

    /// A full cone wall: radius `r0` at height 0 to `r1` at `hgt`, seam on `fr.x`.
    fn cone_wall(fr: Frame, r0: f64, r1: f64, hgt: f64) -> Body {
        let mut b = Body::new();
        let lump = b.add_lump();
        let shell = b.add_shell(lump);
        let semi = ((r1 - r0) / hgt).atan();
        let f = b.add_face(shell, Surface::Cone { frame: fr, r: r0, semi_angle: semi }, true, side("F2"));
        let p0 = fr.o + fr.x * r0;
        let p1 = fr.o + fr.x * r1 + fr.z * hgt;
        let (v0, v1) = (b.add_vertex(p0), b.add_vertex(p1));
        let bottom = b.add_edge(Curve::Circle { frame: fr, r: r0 }, 0.0, TAU, v0, v0);
        let top = b.add_edge(Curve::Circle { frame: Frame { o: fr.o + fr.z * hgt, ..fr }, r: r1 }, 0.0, TAU, v1, v1);
        let len = p0.dist(p1);
        let seam = b.add_edge(Curve::line_through(p0, p1), 0.0, len, v0, v1);
        let dv = hgt / len;
        let lp = b.add_loop(f);
        b.add_coedge(lp, bottom, false, Some(Curve2::Line { o: Vec2::new(0.0, 0.0), d: Vec2::new(1.0, 0.0) }));
        b.add_coedge(lp, seam, false, Some(Curve2::Line { o: Vec2::new(TAU, 0.0), d: Vec2::new(0.0, dv) }));
        b.add_coedge(lp, top, true, Some(Curve2::Line { o: Vec2::new(0.0, hgt), d: Vec2::new(1.0, 0.0) }));
        b.add_coedge(lp, seam, true, Some(Curve2::Line { o: Vec2::new(0.0, 0.0), d: Vec2::new(0.0, dv) }));
        b
    }

    #[test]
    fn cone_rim_moves_along_its_ruling() {
        for (s, o) in [(1.0, Vec3::ZERO), (1.0, Vec3::new(1e5, -2e5, 5e4)), (0.01, Vec3::ZERO), (1000.0, Vec3::ZERO), (0.01, Vec3::new(1e5, -2e5, 5e4))] {
            for fr in [Frame { o, x: Vec3::X, y: Vec3::Y, z: Vec3::Z }, turned(o)] {
                // radius 20 at 0 to 8 at 16 (slant 20); 5 past the bottom: radius 23 at -4
                let body = cone_wall(fr, 20.0 * s, 8.0 * s, 16.0 * s);
                let bottom = rim_at(&body, &fr, 0.0);
                let out = extend(&body, &[bottom], Shape::Same, &End::Distance(5.0 * s), "F4", 1e-6).unwrap();
                let lateral = |ra: f64, rb: f64, l: f64| PI * (ra + rb) * l;
                let want = lateral(23.0 * s, 8.0 * s, 25.0 * s);
                let a = face_area(&out);
                assert!((a - want).abs() <= 1e-8 * want, "scale {s}: area {a} want {want}");
                assert!(out.face_ids().all(|f| face_issues(&out, f, 1e-6).is_empty()), "{:?}", out.face_ids().map(|f| face_issues(&out, f, 1e-6)).collect::<Vec<_>>());
                let low = out
                    .edge_ids()
                    .filter_map(|e| match &out.edge(e).curve {
                        Curve::Circle { frame, r } => Some(((frame.o - fr.o).dot(fr.z), *r)),
                        _ => None,
                    })
                    .fold((f64::INFINITY, 0.0), |m, x| if x.0 < m.0 { x } else { m });
                let tl = 1e-9 * (1.0 + o.len());
                assert!((low.0 + 4.0 * s).abs() < tl && (low.1 - 23.0 * s).abs() < tl, "{low:?}");
                // toward the apex: 15 along the slant from the top passes it (radius 8, 10 to the apex)
                let top = rim_at(&body, &fr, 16.0 * s);
                let err = extend(&body, &[top], Shape::Same, &End::Distance(15.0 * s), "F4", 1e-6).unwrap_err();
                assert!(err.code == "extendUnsupported" && err.detail.contains("does not grow across"), "{err}");
                // short of it: 5 along the slant, radius 8 - 3 = 5 at height 20
                let out = extend(&body, &[top], Shape::Same, &End::Distance(5.0 * s), "F4", 1e-6).unwrap();
                let want = lateral(20.0 * s, 5.0 * s, 25.0 * s);
                assert!((face_area(&out) - want).abs() <= 1e-8 * want);
            }
        }
    }

    /// A quarter of a cylinder wall: the arc from `fr.x` to `fr.y` (radius r), heights 0..hgt; rails at both ends.
    fn quarter(fr: Frame, r: f64, hgt: f64) -> Body {
        let mut b = Body::new();
        let lump = b.add_lump();
        let shell = b.add_shell(lump);
        let f = b.add_face(shell, Surface::Cylinder { frame: fr, r }, true, side("F2"));
        let arc = |z: f64| Curve::Circle { frame: Frame { o: fr.o + fr.z * z, ..fr }, r };
        let p = [fr.o + fr.x * r, fr.o + fr.y * r, fr.o + fr.y * r + fr.z * hgt, fr.o + fr.x * r + fr.z * hgt];
        let vs: Vec<VertexId> = p.iter().map(|&q| b.add_vertex(q)).collect();
        let a0 = b.add_edge(arc(0.0), 0.0, PI / 2.0, vs[0], vs[1]);
        let r1 = b.add_edge(Curve::line_through(p[1], p[2]), 0.0, hgt, vs[1], vs[2]);
        let a1 = b.add_edge(arc(hgt), 0.0, PI / 2.0, vs[3], vs[2]);
        let r0 = b.add_edge(Curve::line_through(p[0], p[3]), 0.0, hgt, vs[0], vs[3]);
        let lp = b.add_loop(f);
        b.add_coedge(lp, a0, false, Some(Curve2::Line { o: Vec2::new(0.0, 0.0), d: Vec2::new(1.0, 0.0) }));
        b.add_coedge(lp, r1, false, Some(Curve2::Line { o: Vec2::new(PI / 2.0, 0.0), d: Vec2::new(0.0, 1.0) }));
        b.add_coedge(lp, a1, true, Some(Curve2::Line { o: Vec2::new(0.0, hgt), d: Vec2::new(1.0, 0.0) }));
        b.add_coedge(lp, r0, true, Some(Curve2::Line { o: Vec2::new(0.0, 0.0), d: Vec2::new(0.0, 1.0) }));
        b
    }

    #[test]
    fn cylinder_rail_turns_about_the_axis() {
        for (s, o) in [(1.0, Vec3::ZERO), (1.0, Vec3::new(1e5, -2e5, 5e4)), (0.01, Vec3::ZERO), (1000.0, Vec3::ZERO), (0.01, Vec3::new(1e5, -2e5, 5e4))] {
            for fr in [Frame { o, x: Vec3::X, y: Vec3::Y, z: Vec3::Z }, turned(o)] {
                let (r, hgt) = (10.0 * s, 30.0 * s);
                let body = quarter(fr, r, hgt);
                let rail = body
                    .edge_ids()
                    .find(|&e| matches!(body.edge(e).curve, Curve::Line { .. }) && body.edge(e).curve.eval(0.0).dist(fr.o + fr.y * r) < 1e-6 * (1.0 + o.len()))
                    .unwrap();
                let out = extend(&body, &[rail], Shape::Same, &End::Distance(5.0 * s), "F4", 1e-6).unwrap();
                let want = (PI / 2.0 + 0.5) * r * hgt;
                let a = face_area(&out);
                assert!((a - want).abs() <= 1e-8 * want, "scale {s}: area {a} want {want}");
                assert!(out.face_ids().all(|f| face_issues(&out, f, 1e-6).is_empty()), "{:?}", out.face_ids().map(|f| face_issues(&out, f, 1e-6)).collect::<Vec<_>>());
                // the rail moved to angle pi/2 + 0.5
                let want_p = fr.o + (fr.x * (PI / 2.0 + 0.5).cos() + fr.y * (PI / 2.0 + 0.5).sin()) * r;
                assert!(out.edge_ids().any(|e| matches!(out.edge(e).curve, Curve::Line { .. }) && out.edge(e).curve.eval(out.edge(e).t0).dist(want_p) < 1e-9 * (1.0 + o.len())));
                // a turn past the rest of the circle folds
                let err = extend(&body, &[rail], Shape::Same, &End::Distance(1.6 * PI * r), "F4", 1e-6).unwrap_err();
                assert_eq!(err.code, "extendFolds", "{err}");
            }
        }
    }
}
