//! The shape graph of a BRep text file -> a `ck-topo` `Body`.
//!
//! The walk follows OCCT's own conventions so that the numbering of faces and edges is the one a FreeCAD document uses
//! (`Face5`, `Edge12`): sub-shapes are numbered in order of first appearance in a depth-first walk of the root, a shape
//! being the same as another when it is the same record placed by the same location (orientation does not count).

use super::geom::*;
use super::parse::*;
use crate::step::read::edge_pcurve;
use crate::step::{ImportError, Imported, SolidRead};
use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::surface::Surface;
use ck_geom::Vec3;
use ck_topo::body::{Body, EdgeId, FaceId, FaceName, ShellId, VertexId};
use std::collections::{HashMap, HashSet};
use std::rc::Rc;

type Key = (usize, [i64; 12]);

/// Tolerances above this are kept as tolerances of the vertex or edge (mm); below it the geometry counts as exact.
const EXACT: f64 = 1e-6;
/// Position within which two vertices are one (mm), as in the STEP reader.
const VTOL: f64 = 1e-7;
const CELL: f64 = 1e-4;
const MAX_DEPTH: usize = 64;
/// Most shape visits either walk makes (a crafted file can list a compound twice per level, so the paths grow as 2^depth).
pub const MAX_VISITS: usize = 200_000;
/// Largest tolerance taken from the file (mm), as for the tolerant-geometry pass.
const TOL_CAP: f64 = ck_check::DEFAULT_TOL_CAP;

/// A face of the file, in map order.
#[derive(Debug, Clone)]
pub struct FaceSource {
    /// OCCT map index, from 1 (FreeCAD's `Face<n>`).
    pub index: u32,
    /// The part (solid or surface) it was read into, from 1; 0 when it belongs to no part.
    pub part: usize,
    /// The id the face has in the body (`I<part>.F<index>`).
    pub name: String,
    /// The surface kind in the file.
    pub kind: &'static str,
    /// Built, or why it was left out.
    pub status: Result<FaceId, String>,
}

/// An edge of the file, in map order.
#[derive(Debug, Clone)]
pub struct EdgeSource {
    /// OCCT map index, from 1 (FreeCAD's `Edge<n>`).
    pub index: u32,
    /// Map indices of the faces that use it.
    pub faces: Vec<u32>,
    pub mid: [f64; 3],
    pub start: [f64; 3],
    pub end: [f64; 3],
    pub degenerate: bool,
    /// The curve kind in the file.
    pub kind: &'static str,
    /// Length of the curve between the ends (0 for a degenerate edge).
    pub length: f64,
}

/// The result of reading a BRep text file.
#[derive(Debug)]
pub struct BrepImport {
    /// The same shape as a STEP import's, so the importers share their sorting and reporting.
    pub imported: Imported,
    pub faces: Vec<FaceSource>,
    pub edges: Vec<EdgeSource>,
    /// What the root shape is: `solid`, `compound`, `compsolid`, `shell`, `face`, ...
    pub root: &'static str,
    /// Wires, edges and vertices of the file that belong to no face (a sketch's shape is only these).
    pub free_curves: usize,
}

// ---------------------------------------------------------------------------------------------- numbering

struct FaceInst {
    shape: usize,
    loc: M,
    index: u32,
    kind: &'static str,
}

#[derive(Default)]
struct Numbering {
    faces: Vec<FaceInst>,
    face_ix: HashMap<Key, usize>,
    edges: Vec<(Key, usize, M)>,
    edge_ix: HashMap<Key, usize>,
    /// Map indices of the faces using each edge (by position in `edges`).
    edge_faces: Vec<Vec<u32>>,
    seen: HashSet<Key>,
    visits: usize,
}

fn key(shape: usize, m: &M) -> Key {
    (shape, loc_key(m))
}

fn kind_name(s: &RSurface) -> &'static str {
    match s {
        RSurface::Plane(_) => "plane",
        RSurface::Cylinder(..) => "cylinder",
        RSurface::Cone(..) => "cone",
        RSurface::Sphere(..) => "sphere",
        RSurface::Torus(..) => "torus",
        RSurface::Extrusion { .. } => "extrusion",
        RSurface::Revolution { .. } => "revolution",
        RSurface::Spline { .. } => "spline",
        RSurface::Offset { .. } => "offset",
        RSurface::Unsupported(_) => "unsupported",
    }
}

fn curve_kind(c: &RCurve) -> &'static str {
    match c {
        RCurve::Line { .. } => "line",
        RCurve::Circle { .. } => "circle",
        RCurve::Ellipse { .. } => "ellipse",
        RCurve::Parabola { .. } => "parabola",
        RCurve::Hyperbola { .. } => "hyperbola",
        RCurve::Spline { .. } => "spline",
        RCurve::Unsupported(_) => "unsupported",
    }
}

fn bad(e: Option<u32>, msg: impl Into<String>) -> ImportError {
    ImportError::new("badEntity", e, msg)
}

fn too_many() -> ImportError {
    bad(None, "the shape lists the same parts so many times that reading it would not finish (more than 200000 placements)")
}

/// Depth first over the whole shape in the order OCCT's explorer reaches things, numbering faces and edges.
fn number(raw: &Raw, n: &mut Numbering, shape: usize, loc: &M, depth: usize, face: Option<u32>) -> Result<(), ImportError> {
    if depth > MAX_DEPTH {
        return Err(bad(None, "the shape nests too deeply"));
    }
    n.visits += 1;
    if n.visits > MAX_VISITS {
        return Err(too_many());
    }
    let sh = &raw.shapes[shape];
    match sh.kind {
        Kind::Vertex => {}
        Kind::Edge => {
            let k = key(shape, loc);
            let i = match n.edge_ix.get(&k) {
                Some(&i) => i,
                None => {
                    n.edges.push((k, shape, *loc));
                    n.edge_faces.push(vec![]);
                    n.edge_ix.insert(k, n.edges.len() - 1);
                    n.edges.len() - 1
                }
            };
            if let Some(f) = face {
                if !n.edge_faces[i].contains(&f) {
                    n.edge_faces[i].push(f);
                }
            }
        }
        Kind::Face => {
            let k = key(shape, loc);
            if n.face_ix.contains_key(&k) {
                return Ok(());
            }
            let index = n.faces.len() as u32 + 1;
            n.face_ix.insert(k, n.faces.len());
            let kind = raw.surfaces.get(sh.face.0).map_or("unsupported", kind_name);
            n.faces.push(FaceInst { shape, loc: *loc, index, kind });
            for kid in &sh.kids {
                number(raw, n, kid.idx, &mat_mul(loc, &raw.locs[kid.loc]), depth + 1, Some(index))?;
            }
        }
        _ => {
            // (a shape reached again by the same placement has all its parts numbered already)
            if !n.seen.insert(key(shape, loc)) {
                return Ok(());
            }
            for kid in &sh.kids {
                number(raw, n, kid.idx, &mat_mul(loc, &raw.locs[kid.loc]), depth + 1, face)?;
            }
        }
    }
    Ok(())
}

// ---------------------------------------------------------------------------------------------- parts

#[derive(Clone, Copy, PartialEq, Eq)]
enum PartKind {
    Solid,
    /// A shell outside any solid.
    Shell,
    /// Faces directly in a compound.
    Faces,
}

struct PartSpec {
    kind: PartKind,
    /// Per shell, its faces (position in `Numbering::faces`) with the orientation the part uses them in.
    shells: Vec<Vec<(usize, Ori)>>,
}

/// Compounds already walked (shape, placement, orientation) and the visits so far.
#[derive(Default)]
struct PartWalk {
    seen: HashSet<(Key, u8)>,
    visits: usize,
}

fn ori_code(o: Ori) -> u8 {
    match o {
        Ori::Fwd => 0,
        Ori::Rev => 1,
        Ori::Internal => 2,
        Ori::External => 3,
    }
}

#[allow(clippy::too_many_arguments)]
fn collect_parts(raw: &Raw, n: &Numbering, w: &mut PartWalk, parts: &mut Vec<PartSpec>, free: &mut usize, shape: usize, loc: &M, ori: Ori, depth: usize, loose: &mut Vec<(usize, Ori)>) -> Result<(), ImportError> {
    if depth > MAX_DEPTH {
        return Err(bad(None, "the shape nests too deeply"));
    }
    w.visits += 1;
    if w.visits > MAX_VISITS {
        return Err(too_many());
    }
    let sh = &raw.shapes[shape];
    let face_of = |s: usize, l: &M| n.face_ix.get(&key(s, l)).copied();
    match sh.kind {
        Kind::Vertex | Kind::Edge | Kind::Wire => *free += 1,
        Kind::Face => {
            if let Some(f) = face_of(shape, loc) {
                loose.push((f, ori));
            }
        }
        Kind::Shell => {
            let mut faces = vec![];
            for kid in &sh.kids {
                let cl = mat_mul(loc, &raw.locs[kid.loc]);
                if raw.shapes[kid.idx].kind == Kind::Face {
                    let o = ori.compose(kid.ori);
                    if !matches!(o, Ori::Internal | Ori::External) {
                        if let Some(f) = face_of(kid.idx, &cl) {
                            faces.push((f, o));
                        }
                    }
                } else {
                    *free += 1;
                }
            }
            parts.push(PartSpec { kind: PartKind::Shell, shells: vec![faces] });
        }
        Kind::Solid => {
            let mut shells = vec![];
            for kid in &sh.kids {
                let cl = mat_mul(loc, &raw.locs[kid.loc]);
                let so = ori.compose(kid.ori);
                let cs = &raw.shapes[kid.idx];
                if cs.kind != Kind::Shell || matches!(so, Ori::Internal | Ori::External) {
                    continue;
                }
                let mut faces = vec![];
                for fk in &cs.kids {
                    if raw.shapes[fk.idx].kind != Kind::Face {
                        continue;
                    }
                    let o = so.compose(fk.ori);
                    if matches!(o, Ori::Internal | Ori::External) {
                        continue;
                    }
                    if let Some(f) = face_of(fk.idx, &mat_mul(&cl, &raw.locs[fk.loc])) {
                        faces.push((f, o));
                    }
                }
                shells.push(faces);
            }
            parts.push(PartSpec { kind: PartKind::Solid, shells });
        }
        Kind::Compound | Kind::CompSolid => {
            // (the same compound reached again by the same placement and orientation holds the same parts)
            if !w.seen.insert((key(shape, loc), ori_code(ori))) {
                return Ok(());
            }
            for kid in &sh.kids {
                collect_parts(raw, n, w, parts, free, kid.idx, &mat_mul(loc, &raw.locs[kid.loc]), ori.compose(kid.ori), depth + 1, loose)?;
            }
        }
    }
    Ok(())
}

// ---------------------------------------------------------------------------------------------- edges

/// Geometry of one edge, in world coordinates.
struct EdgeGeom {
    curve: Option<Curve>,
    t0: f64,
    t1: f64,
    /// Start (the FORWARD vertex) and end (the REVERSED vertex).
    p0: Vec3,
    p1: Vec3,
    k0: Key,
    k1: Key,
    tol: f64,
    vtol0: f64,
    vtol1: f64,
    conic: Option<ConicParam>,
}

struct Ctx<'a> {
    raw: &'a Raw,
    geom: HashMap<Key, Result<Rc<EdgeGeom>, String>>,
    /// For the edges on a parabola or hyperbola: the file's parameter of a point (its pcurves use it, the kernel's conic does not).
    conic: HashMap<EdgeId, ConicParam>,
}

struct Built {
    id: EdgeId,
    v0: VertexId,
    v1: VertexId,
}

#[derive(Default)]
struct PartState {
    verts: HashMap<Key, VertexId>,
    vgrid: HashMap<(i64, i64, i64), Vec<VertexId>>,
    edges: HashMap<Key, Option<Built>>,
}

impl PartState {
    fn vertex(&mut self, b: &mut Body, k: Key, p: Vec3, tol: f64) -> VertexId {
        let v = if let Some(&v) = self.verts.get(&k) {
            v
        } else {
            let v = self.vertex_at(b, p);
            self.verts.insert(k, v);
            v
        };
        if tol > EXACT {
            let t = tol.min(TOL_CAP);
            if b.vertices[v.idx()].tol < t {
                b.vertices[v.idx()].tol = t;
            }
        }
        v
    }

    fn vertex_at(&mut self, b: &mut Body, p: Vec3) -> VertexId {
        let cell = |p: Vec3| ((p.x / CELL).floor() as i64, (p.y / CELL).floor() as i64, (p.z / CELL).floor() as i64);
        let (kx, ky, kz) = cell(p);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(l) = self.vgrid.get(&(kx.saturating_add(dx), ky.saturating_add(dy), kz.saturating_add(dz))) {
                        for &v in l {
                            if b.vertex(v).p.dist(p) <= VTOL {
                                return v;
                            }
                        }
                    }
                }
            }
        }
        let v = b.add_vertex(p);
        self.vgrid.entry((kx, ky, kz)).or_default().push(v);
        v
    }
}

impl<'a> Ctx<'a> {
    fn edge_geom(&mut self, shape: usize, loc: &M) -> Result<Rc<EdgeGeom>, String> {
        let k = key(shape, loc);
        if let Some(r) = self.geom.get(&k) {
            return r.clone();
        }
        let r = self.edge_geom_uncached(shape, loc).map(Rc::new);
        self.geom.insert(k, r.clone());
        r
    }

    fn edge_geom_uncached(&self, shape: usize, loc: &M) -> Result<EdgeGeom, String> {
        let raw = self.raw;
        let sh = &raw.shapes[shape];
        let e = &sh.edge;
        let mut vf: Option<(Vec3, Key, f64)> = None;
        let mut vr: Option<(Vec3, Key, f64)> = None;
        for kid in &sh.kids {
            let vs = &raw.shapes[kid.idx];
            if vs.kind != Kind::Vertex {
                continue;
            }
            let vl = mat_mul(loc, &raw.locs[kid.loc]);
            if !is_rigid(&vl) {
                return Err("a location with scale or mirror is not supported".into());
            }
            let p = Vec3::new(0.0, 0.0, 0.0) + {
                let q = apply_pt(&vl, vs.xyz);
                Vec3::new(q[0], q[1], q[2])
            };
            let rec = (p, key(kid.idx, &vl), vs.tol);
            match kid.ori {
                Ori::Fwd => {
                    vf.get_or_insert(rec);
                }
                Ori::Rev => {
                    vr.get_or_insert(rec);
                }
                _ => {}
            }
        }
        let (f, r) = match (vf, vr) {
            (Some(f), Some(r)) => (f, r),
            (Some(a), None) | (None, Some(a)) => (a, a),
            (None, None) => return Err("the edge has no vertices".into()),
        };
        if e.degenerated {
            return Ok(EdgeGeom { curve: None, t0: 0.0, t1: 0.0, p0: f.0, p1: r.0, k0: f.1, k1: r.1, tol: e.tol, vtol0: f.2, vtol1: r.2, conic: None });
        }
        let Some((c, cl, first, last)) = e.c3 else { return Err("the edge has no 3D curve".into()) };
        if c == 0 {
            return Err("the edge has no 3D curve".into());
        }
        let xc = mat_mul(loc, &raw.locs[cl]);
        if !is_rigid(&xc) {
            return Err("a location with scale or mirror is not supported".into());
        }
        // the curve has to reach its vertices (to the tolerances the file gives them): a larger miss means the file was
        // read wrongly (a location, a parameter)
        let lim = 1e-3 + 10.0 * (e.tol + f.2.max(r.2));
        let miss = |curve: &Curve, t0: f64, t1: f64| curve.eval(t0).dist(f.0).max(curve.eval(t1).dist(r.0));
        let rc = &raw.curves[c];
        let what = |m: String| format!("the 3D curve ({}): {m}", curve_kind(rc));
        let (mut curve, mut t0, mut t1) = curve_to_ck(rc, &xc, first, last).map_err(what)?;
        if let RCurve::Spline { periodic: true, poles, .. } = rc {
            // a periodic spline's poles wrap; which one the curve starts at depends on the first knot's multiplicity and degree
            // in a way the file does not spell out: the vertices decide
            if !(miss(&curve, t0, t1) <= lim) {
                for shift in 0..poles.len() {
                    if let Ok((c2, a, b)) = curve_to_ck_shift(rc, &xc, first, last, Some(shift)) {
                        if miss(&c2, a, b) <= lim {
                            (curve, t0, t1) = (c2, a, b);
                            break;
                        }
                    }
                }
            }
        }
        if !(t0.is_finite() && t1.is_finite() && t1 > t0) {
            return Err("the edge has no extent on its curve".into());
        }
        let d = miss(&curve, t0, t1);
        if !(d <= lim) {
            return Err(format!("the edge's curve ends {d:.3e} mm from its vertex"));
        }
        Ok(EdgeGeom { curve: Some(curve), t0, t1, p0: f.0, p1: r.0, k0: f.1, k1: r.1, tol: e.tol, vtol0: f.2, vtol1: r.2, conic: conic_param(rc, &xc) })
    }

    /// The kernel edge for an edge of the file within one part (None for a degenerate edge).
    fn part_edge(&mut self, ps: &mut PartState, b: &mut Body, shape: usize, loc: &M) -> Result<Option<(EdgeId, VertexId, VertexId)>, String> {
        let k = key(shape, loc);
        if let Some(r) = ps.edges.get(&k) {
            return Ok(r.as_ref().map(|x| (x.id, x.v0, x.v1)));
        }
        let g = self.edge_geom(shape, loc)?;
        let Some(curve) = &g.curve else {
            ps.edges.insert(k, None);
            return Ok(None);
        };
        let v0 = ps.vertex(b, g.k0, g.p0, g.vtol0);
        let v1 = ps.vertex(b, g.k1, g.p1, g.vtol1);
        let id = b.add_edge(curve.clone(), g.t0, g.t1, v0, v1);
        if let Some(cp) = g.conic {
            self.conic.insert(id, cp);
        }
        if g.tol > EXACT {
            b.edges[id.idx()].tol = g.tol.min(TOL_CAP);
        }
        ps.edges.insert(k, Some(Built { id, v0, v1 }));
        Ok(Some((id, v0, v1)))
    }
}

// ---------------------------------------------------------------------------------------------- faces

/// An edge use in a loop, before the loop is closed up.
struct Use {
    shape: usize,
    eloc: M,
    edge: EdgeId,
    /// Natural orientation of the use (before the face's own orientation is applied).
    ori: Ori,
    start: VertexId,
    end: VertexId,
    pc: Option<Curve2>,
    /// The pcurve was computed here (the file's was missing or did not check out).
    computed: bool,
}

/// Largest deviation between a pcurve on a surface and the edge curve, over a few samples.
fn pcurve_dev(s: &Surface, c: &Curve, t0: f64, t1: f64, pc: &Curve2) -> f64 {
    let mut worst: f64 = 0.0;
    for k in 0..=6 {
        let t = t0 + (t1 - t0) * k as f64 / 6.0;
        let uv = pc.eval(t);
        let d = s.eval(uv.x, uv.y).dist(c.eval(t));
        if !d.is_finite() {
            return f64::INFINITY;
        }
        worst = worst.max(d);
    }
    worst
}

impl<'a> Ctx<'a> {
    /// The loops of one face: edge uses chained head to tail, in the natural orientation of the face.
    #[allow(clippy::too_many_arguments)]
    fn build_face(&mut self, ps: &mut PartState, b: &mut Body, shell: ShellId, fi: &FaceInst, ori: Ori, name: FaceName) -> Result<(FaceId, Surface, bool), (String, Option<(Surface, bool)>)> {
        let raw = self.raw;
        let fs = &raw.shapes[fi.shape];
        let (si, sl) = fs.face;
        if si == 0 {
            return Err(("the face has no surface".into(), None));
        }
        let xs = mat_mul(&fi.loc, &raw.locs[sl]);
        if !is_rigid(&xs) {
            return Err(("a location with scale or mirror is not supported".into(), None));
        }
        let (mut surface, mut map) = surface_to_ck(&raw.surfaces[si], &xs).map_err(|m| (format!("the surface ({}): {m}", fi.kind), None))?;
        let sense = (ori != Ori::Rev) != map.flips_normal();
        let known = Some((surface.clone(), sense));
        let fail = |m: String| (m, known.clone());

        // the wires, each as a list of edge uses in its natural traversal
        let mut cycles: Vec<Vec<Use>> = vec![];
        for wk in &fs.kids {
            let ws = &raw.shapes[wk.idx];
            if ws.kind != Kind::Wire || matches!(wk.ori, Ori::Internal | Ori::External) {
                continue;
            }
            let wl = mat_mul(&fi.loc, &raw.locs[wk.loc]);
            let mut uses: Vec<Use> = vec![];
            for ek in &ws.kids {
                let es = &raw.shapes[ek.idx];
                let ne = wk.ori.compose(ek.ori);
                if es.kind != Kind::Edge || matches!(ne, Ori::Internal | Ori::External) {
                    continue;
                }
                let el = mat_mul(&wl, &raw.locs[ek.loc]);
                let Some((id, v0, v1)) = self.part_edge(ps, b, ek.idx, &el).map_err(|m| fail(format!("an edge cannot be read: {m}")))? else { continue };
                let (start, end) = if ne == Ori::Rev { (v1, v0) } else { (v0, v1) };
                uses.push(Use { shape: ek.idx, eloc: el, edge: id, ori: ne, start, end, pc: None, computed: false });
            }
            if wk.ori == Ori::Rev {
                uses.reverse();
            }
            if uses.is_empty() {
                continue;
            }
            cycles.extend(chain(uses));
        }
        if cycles.is_empty() {
            return Err(("the face has no usable boundary".into(), known));
        }
        // the file's pcurves, in the kernel's parameters; a periodic spline surface is unwrapped with the pole shift that makes
        // them land on the edges (the file does not say which one it means)
        if !self.fill_pcurves(b, &mut cycles, si, &xs, &surface, map) {
            let (cu, cv) = surface_shift_counts(&raw.surfaces[si]);
            if cu.is_some() || cv.is_some() {
                let range = |c: Option<usize>| -> Vec<Option<usize>> { c.map_or(vec![None], |n| (0..n).map(Some).collect()) };
                'search: for a in range(cu) {
                    for c in range(cv) {
                        if let Ok((s2, m2)) = surface_to_ck_shift(&raw.surfaces[si], &xs, (a, c)) {
                            if self.fill_pcurves(b, &mut cycles, si, &xs, &s2, m2) {
                                (surface, map) = (s2, m2);
                                break 'search;
                            }
                        }
                    }
                }
                if !self.fill_pcurves(b, &mut cycles, si, &xs, &surface, map) {
                    // none fits: the default stays, and what has no pcurve is computed below
                }
            }
        }
        // a pcurve the file lacks (or that did not check out) is computed; on a periodic surface it is then moved by whole
        // periods to join its neighbours
        let (pu, pv) = ck_geom::pcurve::closed_periods(&surface);
        for c in cycles.iter_mut() {
            let mut any = false;
            for u in c.iter_mut() {
                if u.pc.is_none() {
                    u.pc = edge_pcurve(b, u.edge, &surface);
                    if u.pc.is_none() {
                        return Err(("no pcurve could be found for an edge of the face".into(), known));
                    }
                    u.computed = true;
                    any = true;
                }
            }
            if any && (pu.is_some() || pv.is_some()) {
                unwrap_computed(b, c, pu, pv);
            }
        }
        let f = b.add_face(shell, surface.clone(), sense, name);
        let mut loops: Vec<Vec<Use>> = cycles;
        if ori == Ori::Rev {
            // the kernel's loops run counter-clockwise about the outward normal
            for l in loops.iter_mut() {
                l.reverse();
            }
        }
        // the outer loop first (OCCT does not insist on it): the loop that encloses most
        if loops.len() > 1 && !matches!(surface, Surface::Plane { .. }) {
            let area = |l: &[Use]| -> f64 {
                let mut pts = vec![];
                for u in l {
                    let Some(pc) = &u.pc else { return 0.0 };
                    let e = b.edge(u.edge);
                    let (a, z) = if (u.ori == Ori::Rev) != (ori == Ori::Rev) { (e.t1, e.t0) } else { (e.t0, e.t1) };
                    for k in 0..8 {
                        pts.push(pc.eval(a + (z - a) * k as f64 / 8.0));
                    }
                }
                let mut s = 0.0;
                for i in 0..pts.len() {
                    s += pts[i].cross(pts[(i + 1) % pts.len()]);
                }
                0.5 * s
            };
            let areas: Vec<f64> = loops.iter().map(|l| area(l).abs()).collect();
            if let Some(big) = (0..loops.len()).max_by(|&i, &j| areas[i].total_cmp(&areas[j])) {
                loops.swap(0, big);
            }
        }
        for l in loops {
            let lp = b.add_loop(f);
            for u in l {
                // a use is reversed when the loop (after the face's own orientation) runs against the edge
                let rev = (u.ori == Ori::Rev) != (ori == Ori::Rev);
                b.add_coedge(lp, u.edge, rev, u.pc);
            }
        }
        if matches!(surface, Surface::Plane { .. }) {
            ck_topo::orient::fix_planar_loops(b, f);
        }
        Ok((f, surface, sense))
    }

    /// Set the pcurves of the uses from the file's; true when every use that has one in the file got one that checks out.
    fn fill_pcurves(&self, b: &Body, cycles: &mut [Vec<Use>], si: usize, xs: &M, surface: &Surface, map: SurfMap) -> bool {
        let raw = self.raw;
        let mut all = true;
        for c in cycles.iter_mut() {
            for u in c.iter_mut() {
                u.pc = self.pcurve_for(b, u.edge, u.shape, &u.eloc, u.ori, si, xs, surface, map);
                let has = raw.shapes[u.shape].edge.pcs.iter().any(|r| r.surf == si && same_loc(&mat_mul(&u.eloc, &raw.locs[r.loc]), xs));
                if has && u.pc.is_none() {
                    all = false;
                }
            }
        }
        all
    }

    /// The pcurve the file gives the edge on this face's surface, in the kernel's parameters, when it checks out.
    #[allow(clippy::too_many_arguments)]
    fn pcurve_for(&self, b: &Body, id: EdgeId, shape: usize, eloc: &M, ne: Ori, si: usize, xs: &M, surface: &Surface, map: SurfMap) -> Option<Curve2> {
        let raw = self.raw;
        let e = &raw.shapes[shape].edge;
        if !e.same_parameter {
            return None;
        }
        let rep = e.pcs.iter().find(|r| r.surf == si && same_loc(&mat_mul(eloc, &raw.locs[r.loc]), xs))?;
        let pi = if rep.pc2 != 0 && ne == Ori::Rev { rep.pc2 } else { rep.pc1 };
        if pi == 0 {
            return None;
        }
        let ed = b.edge(id);
        let lim = 2e-4 + 20.0 * ed.tol.max(e.tol);
        let rc2 = &raw.curves2[pi];
        let conic = self.conic.get(&id);
        let direct = curve2_to_ck(rc2, map).ok()?;
        // the file's pcurve of an edge on a parabola or hyperbola is parameterised by the file's parameter of the conic, and
        // a 2D parabola or hyperbola has no kernel curve: the kernel's pcurve is then the file's, sampled along the edge
        // (kernel parameter) and interpolated
        let pc = match (direct, conic) {
            (Some(pc), None) => pc,
            (direct, conic) => {
                let file_uv = |tau: f64| -> Option<ck_geom::Vec2> {
                    let t = match conic {
                        Some(cp) => cp.t_of(ed.curve.eval(tau)),
                        None => tau,
                    };
                    match &direct {
                        Some(pc) => Some(pc.eval(t)),
                        None => conic2_eval(rc2, t, map),
                    }
                };
                let n = 48usize;
                let us: Vec<f64> = (0..=n).map(|k| ed.t0 + (ed.t1 - ed.t0) * k as f64 / n as f64).collect();
                let pts: Option<Vec<ck_geom::Vec2>> = us.iter().map(|&u| file_uv(u)).collect();
                let pts = pts?;
                let knots = ck_geom::fit::averaged_knots(&us, 3);
                let bs = ck_geom::fit::interpolate_with(&pts, 3, &us, knots).ok()?;
                Curve2::BSpline(bs)
            }
        };
        let dev = pcurve_dev(surface, &ed.curve, ed.t0, ed.t1, &pc);
        (dev <= lim).then_some(pc)
    }
}

fn translate(pc: &Curve2, d: ck_geom::Vec2) -> Curve2 {
    match pc {
        Curve2::Line { o, d: dd } => Curve2::Line { o: *o + d, d: *dd },
        Curve2::Circle { c, x, r, ccw } => Curve2::Circle { c: *c + d, x: *x, r: *r, ccw: *ccw },
        Curve2::Ellipse { c, x, a, b, ccw } => Curve2::Ellipse { c: *c + d, x: *x, a: *a, b: *b, ccw: *ccw },
        Curve2::BSpline(b) => Curve2::BSpline(b.map(|p| p + d)),
    }
}

/// Computed pcurves of a loop on a periodic surface come out in the principal period: move each by whole periods so that it
/// starts where the use before it ends (a jump of half a period is a pole and stays). The loop is walked from a use whose
/// pcurve is the file's (it fixes the window), else from its first.
fn unwrap_computed(b: &Body, l: &mut [Use], pu: Option<f64>, pv: Option<f64>) {
    let n = l.len();
    let anchor = (0..n).find(|&i| !l[i].computed).unwrap_or(0);
    let ends = |u: &Use| -> (f64, f64) {
        let e = b.edge(u.edge);
        if u.ori == Ori::Rev {
            (e.t1, e.t0)
        } else {
            (e.t0, e.t1)
        }
    };
    let mut prev: Option<ck_geom::Vec2> = l[anchor].pc.as_ref().map(|p| p.eval(ends(&l[anchor]).1));
    for k in 1..n {
        let i = (anchor + k) % n;
        let (a, z) = ends(&l[i]);
        let Some(pc) = l[i].pc.clone() else {
            prev = None;
            continue;
        };
        if l[i].computed {
            if let Some(p) = prev {
                let s = pc.eval(a);
                let mut d = ck_geom::Vec2::new(0.0, 0.0);
                if let Some(per) = pu {
                    let r = (p.x - s.x) / per;
                    d.x = if r.abs() <= 0.5 + 1e-9 { 0.0 } else { r.round() * per };
                }
                if let Some(per) = pv {
                    let r = (p.y - s.y) / per;
                    d.y = if r.abs() <= 0.5 + 1e-9 { 0.0 } else { r.round() * per };
                }
                if d.x != 0.0 || d.y != 0.0 {
                    l[i].pc = Some(translate(&pc, d));
                }
            }
        }
        prev = l[i].pc.as_ref().map(|p| p.eval(z));
    }
}

/// Order the uses of a wire head to tail. OCCT does not keep a wire's edges in order, so a cylinder's may be stored as
/// seam, top circle, bottom circle, seam: the order is searched for (depth first, the stored order preferred) so that one
/// closed loop uses them all. A wire that cannot be one loop is split into the closed loops it holds.
fn chain(uses: Vec<Use>) -> Vec<Vec<Use>> {
    let n = uses.len();
    if (0..n).all(|i| uses[i].end == uses[(i + 1) % n].start) {
        return vec![uses];
    }
    // one loop through all of them
    fn dfs(uses: &[Use], used: &mut Vec<bool>, order: &mut Vec<usize>, begin: VertexId, steps: &mut usize) -> bool {
        let n = uses.len();
        if order.len() == n {
            return uses[*order.last().unwrap()].end == begin;
        }
        *steps += 1;
        if *steps > 200_000 {
            return false;
        }
        let cur = uses[*order.last().unwrap()].end;
        let last = *order.last().unwrap();
        for d in 1..=n {
            let j = (last + d) % n;
            if !used[j] && uses[j].start == cur {
                used[j] = true;
                order.push(j);
                if dfs(uses, used, order, begin, steps) {
                    return true;
                }
                order.pop();
                used[j] = false;
            }
        }
        false
    }
    let mut used = vec![false; n];
    let mut order = vec![0usize];
    used[0] = true;
    let mut steps = 0;
    if dfs(&uses, &mut used, &mut order, uses[0].start, &mut steps) {
        let mut slots: Vec<Option<Use>> = uses.into_iter().map(Some).collect();
        return vec![order.into_iter().filter_map(|i| slots[i].take()).collect()];
    }
    // not one loop: the closed loops it holds, each closed as soon as it returns to its start
    let mut used = vec![false; n];
    let mut groups: Vec<Vec<usize>> = vec![];
    while let Some(first) = (0..n).find(|&i| !used[i]) {
        used[first] = true;
        let mut cyc = vec![first];
        let mut cur = uses[first].end;
        let begin = uses[first].start;
        let mut last = first;
        while cur != begin {
            match (1..=n).map(|d| (last + d) % n).find(|&j| !used[j] && uses[j].start == cur) {
                Some(j) => {
                    used[j] = true;
                    cyc.push(j);
                    cur = uses[j].end;
                    last = j;
                }
                None => break,
            }
        }
        groups.push(cyc);
    }
    let mut slots: Vec<Option<Use>> = uses.into_iter().map(Some).collect();
    groups.into_iter().map(|c| c.into_iter().filter_map(|i| slots[i].take()).collect()).collect()
}

// ---------------------------------------------------------------------------------------------- driver

fn root_name(raw: &Raw, root: Kid) -> &'static str {
    raw.shapes[root.idx].kind.name()
}

thread_local! {
    static LAST_VISITS: std::cell::Cell<[usize; 2]> = const { std::cell::Cell::new([0, 0]) };
}

/// The shape visits of the numbering walk and of the parts walk in the last [`build`] on this thread (each stops just past
/// [`MAX_VISITS`]; a walk not reached counts 0): for tests, which bound the work rather than the time.
pub fn last_visits() -> [usize; 2] {
    LAST_VISITS.with(|v| v.get())
}

/// Read a parsed BRep file into a body.
pub fn build(raw: &Raw) -> Result<BrepImport, ImportError> {
    LAST_VISITS.with(|v| v.set([0, 0]));
    let Some(root) = raw.root else { return Err(ImportError::new("noSolid", None, "the BRep text has no shape (the root reference is missing)")) };
    let rloc = raw.locs[root.loc];
    let mut num = Numbering::default();
    let r = number(raw, &mut num, root.idx, &rloc, 0, None);
    LAST_VISITS.with(|v| v.set([num.visits, 0]));
    r?;
    let mut parts: Vec<PartSpec> = vec![];
    let mut free = 0usize;
    let mut loose: Vec<(usize, Ori)> = vec![];
    let mut walk = PartWalk::default();
    let r = collect_parts(raw, &num, &mut walk, &mut parts, &mut free, root.idx, &rloc, root.ori, 0, &mut loose);
    LAST_VISITS.with(|v| v.set([num.visits, walk.visits]));
    r?;
    if !loose.is_empty() {
        parts.push(PartSpec { kind: PartKind::Faces, shells: vec![loose] });
    }
    if parts.is_empty() {
        let what = raw.shapes[root.idx].kind.name();
        return Err(ImportError::new("noSolid", None, format!("the BRep text holds {} ({} wires, edges or vertices) and no face or solid", what, free)));
    }
    let mut ctx = Ctx { raw, geom: HashMap::new(), conic: HashMap::new() };
    let mut body = Body::new();
    let mut reads: Vec<SolidRead> = vec![];
    let mut face_src: Vec<FaceSource> = vec![];
    let mut warnings: Vec<ImportError> = vec![];
    let mut solids = 0usize;
    for (pi, part) in parts.iter().enumerate() {
        if part.kind == PartKind::Solid {
            solids += 1;
        }
        let k = pi + 1;
        let mut read = SolidRead {
            entity: k as u32,
            name: String::new(),
            color: None,
            face_colors: HashMap::new(),
            faces_total: 0,
            faces: vec![],
            refused: vec![],
            refused_surfaces: vec![],
            error: None,
            surface_model: part.kind != PartKind::Solid,
        };
        let lump = body.add_lump();
        let mut ps = PartState::default();
        let feature = format!("I{k}");
        for faces in &part.shells {
            let shell = body.add_shell(lump);
            for &(fp, ori) in faces {
                let fi = &num.faces[fp];
                read.faces_total += 1;
                let fname = FaceName::other(&feature, &format!("F{}", fi.index));
                let id = fname.id();
                match ctx.build_face(&mut ps, &mut body, shell, fi, ori, fname) {
                    Ok((f, _, _)) => {
                        read.faces.push(f);
                        face_src.push(FaceSource { index: fi.index, part: k, name: id, kind: fi.kind, status: Ok(f) });
                    }
                    Err((msg, surf)) => {
                        let code = if surf.is_some() || msg.contains("surface") { "unsupported" } else { "badEntity" };
                        read.refused.push(ImportError::new(code, Some(fi.index), msg.clone()));
                        if let Some((s, sense)) = surf {
                            read.refused_surfaces.push((fi.index, s, sense));
                        }
                        face_src.push(FaceSource { index: fi.index, part: k, name: id, kind: fi.kind, status: Err(msg) });
                    }
                }
            }
        }
        if read.faces.is_empty() && read.faces_total == 0 {
            read.error = Some(ImportError::new("noSolid", Some(k as u32), "the solid has no faces"));
        }
        reads.push(read);
    }
    if num.faces.len() > face_src.len() {
        warnings.push(ImportError::new("skipped", None, format!("{} face(s) of the file belong to no solid, shell or compound walked from the root", num.faces.len() - face_src.len())));
    }
    if free > 0 {
        warnings.push(ImportError::new("skipped", None, format!("{free} wire(s), edge(s) or vertex(es) that belong to no face were left out")));
    }
    face_src.sort_by_key(|f| (f.index, f.part));
    // the edges, in map order
    let mut edge_src = vec![];
    for (i, (k, shape, loc)) in num.edges.iter().enumerate() {
        let _ = k;
        let kind = raw.shapes[*shape].edge.c3.map_or("none", |(c, _, _, _)| curve_kind(&raw.curves[c]));
        let mut faces = num.edge_faces[i].clone();
        faces.sort_unstable();
        match ctx.edge_geom(*shape, loc) {
            Ok(g) => {
                let (mid, length) = match &g.curve {
                    Some(c) => (c.eval(0.5 * (g.t0 + g.t1)), c.length_between(g.t0, g.t1)),
                    None => (g.p0, 0.0),
                };
                edge_src.push(EdgeSource {
                    index: i as u32 + 1,
                    faces,
                    mid: [mid.x, mid.y, mid.z],
                    start: [g.p0.x, g.p0.y, g.p0.z],
                    end: [g.p1.x, g.p1.y, g.p1.z],
                    degenerate: g.curve.is_none(),
                    kind,
                    length,
                });
            }
            Err(_) => edge_src.push(EdgeSource { index: i as u32 + 1, faces, mid: [f64::NAN; 3], start: [f64::NAN; 3], end: [f64::NAN; 3], degenerate: false, kind, length: 0.0 }),
        }
    }
    let imported = Imported { body, solids, length_scale: 1.0, warnings, parts: reads };
    Ok(BrepImport { imported, faces: face_src, edges: edge_src, root: root_name(raw, root), free_curves: free })
}
