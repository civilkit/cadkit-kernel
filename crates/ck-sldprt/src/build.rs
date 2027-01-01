//! Phase C: IR -> ck-topo [`Body`] (millimetres).
//!
//! Follows the structure of `ck-io`'s ACIS importer (seam insertion for periodic faces, loop ordering, pcurves
//! from the shared helpers): the XT half-edge graph is read by vertex geometry, so edge parameter ranges are
//! derived from the vertices on the carrier curve and the fin senses are mapped to coedge reversals.
//!
//! Extra passes: void-region skip (done in the IR: only solid regions' shells are read), shell orientation (outer
//! shell outward, cavity shells inward), unit scaling (file metres -> mm), edge splitting where a periodic face
//! needs a seam between two loops that have no vertex at a common angle (a first pass records the split points,
//! the second pass builds with them), full sphere / torus faces, cone apex seams, approximated carriers reported
//! with their maximum deviation.

use crate::error::{Limits, SldprtError, R};
use crate::ir::*;
use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::fit::{self, Param};
use ck_geom::nurbs::bspline::BSplineCurve;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::pcurve::pcurve_of_dense;
use ck_geom::surface::Surface;
use ck_geom::{frame_from, Vec2, Vec3};
use ck_topo::body::{Body, EdgeId, FaceId, FaceName, ShellId, VertexId};
use std::cell::RefCell;
use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::rc::Rc;

/// Metres -> millimetres.
pub const SCALE: f64 = 1000.0;

/// An approximated carrier that stays further than this from the exact geometry is refused (an error, not a silently wrong
/// body).
pub const MAX_APPROX_MM: f64 = 0.05;

/// The most a fit through an intersection curve's chart may stay from its supports on the strength of the chart's chordal error.
const CHORD_CAP_MM: f64 = 0.5;

/// A carrier that is an approximation of the exact curve in the file.
#[derive(Debug, Clone)]
pub struct Approx {
    pub what: String,
    pub max_err_mm: f64,
}

#[derive(Debug)]
pub struct Built {
    pub body: Body,
    pub solids: usize,
    pub approx: Vec<Approx>,
    pub notes: Vec<String>,
    /// What became of each solid region, in file order.
    pub parts: Vec<PartRead>,
}

/// One solid region of the file as built. A face that cannot be built is left out (named in `refused`) instead of failing
/// the whole file; whether the faces that came in make a valid solid is judged afterwards (`ck_heal::honest`).
#[derive(Debug, Clone)]
pub struct PartRead {
    /// XT body id.
    pub body: i64,
    /// Faces the file gives the region.
    pub faces_total: usize,
    /// Faces built (ids in `Built::body`).
    pub faces: Vec<FaceId>,
    /// The XT face each entry of `faces` came from (its colour and feature tag are on the IR face).
    pub face_xt: Vec<i64>,
    /// Faces left out: (XT face id, reason).
    pub refused: Vec<(i64, SldprtError)>,
    /// The surface and sense of each refused face whose surface could be built: what a repair rebuilds the face on.
    pub refused_surfaces: Vec<(i64, Surface, bool)>,
    /// The faces make a sheet body of the file (not a solid region): an open surface, whatever it encloses.
    pub sheet: bool,
    /// The largest tolerance (mm) the file itself declares on the edges and vertices of this region's faces, read from
    /// the file's own records (the IR) before the builder changes any tolerance: a tolerance the builder raises while
    /// fitting curves (`tolerant_edges`, the chordal cap of an intersection curve) is not counted. 0 when the file
    /// declares none.
    pub declared_tol: f64,
    /// A shell of a bare Parasolid file encloses its volume the wrong way about: a face's sense is wrong in the file.
    pub inside_out: bool,
}

/// How far (relative) a measured deviation may exceed a tolerance the file declares and still be that tolerance: the
/// file's figure is exact only to its digits. The tolerance given to such an edge is at most the declared figure times
/// `1 + DECLARED_DIGITS_SLACK`, so the rule that judges a part against its declared maximum allows the same slack.
pub const DECLARED_DIGITS_SLACK: f64 = 1e-3;

/// The largest tolerance (mm) the file declares on the edges, and on the vertices at their ends, of `faces`.
fn declared_tol_of(ir: &Ir, faces: &[IrFace]) -> f64 {
    let vertex_tol = |v: Option<usize>| v.and_then(|v| ir.vertices.get(v)).and_then(|v| v.tol).unwrap_or(0.0);
    let mut m = 0.0f64;
    for f in faces {
        for l in &f.loops {
            m = m.max(vertex_tol(l.vertex));
            for fin in &l.fins {
                if let Some(e) = ir.edges.get(fin.edge) {
                    m = m.max(vertex_tol(e.start)).max(vertex_tol(e.end)).max(e.tol.unwrap_or(0.0));
                }
            }
        }
    }
    if m.is_finite() { m * SCALE } else { 0.0 }
}

fn v3(a: V3) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}
fn pt(a: V3) -> Vec3 {
    v3(a) * SCALE
}
fn gerr(msg: impl Into<String>) -> SldprtError {
    SldprtError::new("geometry.invalid", msg)
}
fn uerr(msg: impl Into<String>) -> SldprtError {
    SldprtError::new("unsupported.geometry", msg)
}
fn terr(msg: impl Into<String>) -> SldprtError {
    SldprtError::new("topology.invalid", msg)
}

/// Distance tolerance (mm) between a vertex and its curve / face surface.
fn geo_tol(p: Vec3) -> f64 {
    2e-3 + 1e-5 * p.len()
}

/// A point this close (mm) to a curve is on it for the validator at model tolerance 1e-6 (which accepts 1e-5 (1 + |p|)),
/// with room for our own fitted carriers.
fn on_curve(p: Vec3) -> f64 {
    2e-6 * (1.0 + p.len())
}

#[derive(Clone)]
struct FwCurve {
    curve: Curve,
    /// Parameter period of circles / ellipses.
    period: Option<f64>,
    /// The edge runs along increasing curve parameter (before looking at the vertices).
    dir_inc: bool,
    /// A closed B-spline (start == end).
    closed_spline: bool,
}

#[derive(Clone)]
struct Ce {
    edge: EdgeId,
    /// IR edge this coedge came from (`usize::MAX` for synthesised seams).
    ir_edge: usize,
    rev: bool,
    pole_jump: bool,
    /// Explicit pcurve (synthesised periodic loops).
    pc: Option<Curve2>,
    /// A seam along the profile of a surface of revolution, to or from a pole on the axis: its pcurve is the line of
    /// constant angle where the loop arrives (leaves, for the `pole_jump` one), with the edge's parameter as the other
    /// coordinate. (The angle of a point on the axis is not defined, so the line is not found by projecting the edge.)
    meridian: bool,
}

impl Ce {
    fn new(edge: EdgeId, rev: bool) -> Ce {
        Ce { edge, ir_edge: usize::MAX, rev, pole_jump: false, pc: None, meridian: false }
    }
    fn jump(edge: EdgeId, rev: bool) -> Ce {
        Ce { edge, ir_edge: usize::MAX, rev, pole_jump: true, pc: None, meridian: false }
    }
}

/// An IR edge as built: kernel edges in increasing parameter order (several when split).
#[derive(Clone)]
struct EdgeInfo {
    segs: Vec<EdgeId>,
    /// The XT edge direction is opposite to our increasing parameter.
    flip: bool,
}

struct B<'a> {
    ir: &'a Ir,
    body: Body,
    /// The carriers, surfaces and blend supports built, kept over the passes of [`build`] (see [`GeoMemo`]).
    geo: Rc<std::cell::RefCell<GeoMemo>>,
    /// The memo entries this pass has already taken whose answer the pass keeps ([`GKey::kept`]).
    touched: std::collections::HashSet<GKey>,
    /// The events of the memo entries being built (innermost last).
    frames: Vec<Vec<Ev>>,
    verts: HashMap<usize, (VertexId, Vec3)>,
    edges: HashMap<usize, EdgeInfo>,
    approx: Vec<Approx>,
    notes: Vec<String>,
    /// Split points (mm) per IR edge, from the previous pass.
    splits: HashMap<usize, Vec<Vec3>>,
    /// Split points this pass needed.
    need_split: Vec<(usize, Vec3)>,
    parts: Vec<PartRead>,
    /// IR edges at each IR vertex (filled on first use).
    vedges: Option<HashMap<usize, Vec<usize>>>,
    /// The balls found for the blends held to their charts, by surface ([`Balls`]).
    balls: HashMap<usize, Rc<Balls>>,
}

/// Where the ball of a blend held to its chart rolls. The blend is built several times over the same sections (its own arc, wider
/// ones as the support of another blend or for a vertex off it, a window of its tube), and the search for a ball costs far more
/// than the surface through them.
struct Balls {
    /// The supports the balls were asked for on, and the ones they were found on ([`B::support_at`]).
    asked_on: [Rc<Surface>; 2],
    on: [Rc<Surface>; 2],
    /// Centre and contacts of each, in the order they were found.
    found: RefCell<Vec<Ball>>,
    /// The answer for a point and the distance the centre may be from it, bit for bit.
    asked: RefCell<HashMap<[u64; 4], Option<Vec3>>>,
}

type Ball = (Vec3, [(f64, f64); 2]);

#[cfg(test)]
thread_local! {
    /// The blends built, and whether each was held to its chart.
    static BLENDS_BUILT: RefCell<Vec<(usize, bool)>> = const { RefCell::new(vec![]) };
}

type ProjectKey = (u64, u64, [u64; 2], [u64; 3]);

/// A carrier, surface or blend support of one IR, as [`B`] builds it: a pure function of the IR (it reads no vertex, edge
/// or split), so the passes of [`build`] (which differ only in their edge splits) share them instead of building each again.
#[derive(Clone, PartialEq, Eq, Hash)]
enum GKey {
    /// [`B::curve_t`]
    Curve(usize, Option<(u64, u64)>),
    /// [`B::surface`]
    Surface(usize),
    /// [`B::support`]
    Support(usize),
    /// [`B::blend_surface`] ([`Arcs::key`])
    Blend(usize, [u64; 2]),
    /// [`B::tube`]
    Tube(usize),
    /// [`B::intersection_curve`] (ext, relaxed)
    Inter(usize, bool, bool),
    /// [`B::intersection_held`]
    Held(usize),
}

impl GKey {
    /// A pass keeps the answer of the first call that succeeds (the others are built again on every call).
    fn kept(&self) -> bool {
        matches!(self, GKey::Curve(..) | GKey::Surface(..) | GKey::Support(..) | GKey::Tube(..))
    }
}

#[derive(Clone)]
enum GVal {
    Curve(Rc<FwCurve>),
    Surface(Rc<Surface>),
}

/// What building a memo entry did besides its answer, in order: an approximation recorded, another entry taken.
enum Ev {
    Push(Approx),
    Touch(GKey),
}

struct GEntry {
    val: Result<GVal, SldprtError>,
    log: Rc<Vec<Ev>>,
}

/// The entries built so far (one memo per IR, for all the passes of one [`build`]). Taking an entry the pass has not
/// taken yet (or one the pass does not keep) does again what building it did: its approximations are recorded again, in
/// the same order, and the entries it took are taken, so every pass records exactly what it recorded when it built them
/// all itself.
#[derive(Default)]
struct GeoMemo {
    entries: HashMap<GKey, GEntry>,
    /// The content of the IR's nodes ([`B::node_key`]), and the node of each content.
    keys: HashMap<Node, Option<PcurveKey>>,
    nodes: HashMap<PcurveKey, Node>,
}

/// A node of an IR by its index.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
enum Node {
    Surface(usize),
    Curve(usize),
}

/// A [`GKey`] by content instead of by index (which kind, the node's content, the rest of the key): the same in every IR that
/// has the node and all it is built from, as the solids of one file at its saved states have most of theirs.
type FileKey = (u8, PcurveKey, [u64; 3]);

/// An [`Ev`] by content.
enum FileEv {
    Push(Approx),
    Touch(FileKey),
}
thread_local! {
    /// Ball-centre projections already found ([`B::project_offsets`]); emptied at the start of every build.
    static PROJECT_MEMO: std::cell::RefCell<HashMap<ProjectKey, Option<Vec3>>> = std::cell::RefCell::new(HashMap::new());
    /// The start grid of [`B::far_foot`] per (support, offset): the offset points do not depend on the point the foot is
    /// sought for. Emptied at the start of every build.
    static FAR_GRID: std::cell::RefCell<HashMap<(u64, u64), Rc<Vec<(f64, f64, Vec3)>>>> = std::cell::RefCell::new(HashMap::new());
    /// Ball feet already found ([`B::blend_foot`]): the cross-sections of a blend built again for other arcs (as a
    /// support, as a wider face surface) stand at the same centres. Emptied at the start of every build.
    static FOOT_MEMO: std::cell::RefCell<HashMap<FootKey, (f64, f64, Vec3)>> = std::cell::RefCell::new(HashMap::new());
    /// The entries of [`GeoMemo`] by content, for the builds to come: filled inside [`keeping_memos`] only.
    static FILE_MEMO: std::cell::RefCell<HashMap<FileKey, (Result<GVal, SldprtError>, Rc<Vec<FileEv>>)>> = std::cell::RefCell::new(HashMap::new());
}

fn push_v3s(w: &mut Vec<u64>, v: &[V3]) {
    w.push(v.len() as u64);
    w.extend(v.iter().flatten().map(|x| x.to_bits()));
}

fn push_f64s(w: &mut Vec<u64>, v: &[f64]) {
    w.push(v.len() as u64);
    w.extend(v.iter().map(|x| x.to_bits()));
}

fn push_text(w: &mut Vec<u64>, t: &str) {
    w.push(t.len() as u64);
    w.extend(t.bytes().map(u64::from));
}

fn push_nurbs(w: &mut Vec<u64>, c: &NurbsCurveIr) {
    let NurbsCurveIr { degree, dim, ctrl, weights, knots, periodic, closed } = c;
    w.extend([*degree as u64, *dim as u64, *periodic as u64, *closed as u64, weights.is_some() as u64, ctrl.len() as u64]);
    for p in ctrl {
        push_f64s(w, p);
    }
    push_f64s(w, weights.as_deref().unwrap_or(&[]));
    push_f64s(w, knots);
}

/// Every field of a surface node but the nodes it refers to, which are given beside (for [`B::node_key`]).
fn surface_words(n: &IrSurfaceNode) -> (Vec<u64>, Vec<Option<Node>>) {
    let IrSurfaceNode { id, geom, sense_plus } = n;
    let mut w = vec![1, *id as u64, *sense_plus as u64];
    let mut refs = vec![];
    match geom {
        IrSurface::Plane { o, n, x } => {
            w.push(0);
            push_v3s(&mut w, &[*o, *n, *x]);
        }
        IrSurface::Cylinder { o, axis, r, x } => {
            w.extend([1, r.to_bits()]);
            push_v3s(&mut w, &[*o, *axis, *x]);
        }
        IrSurface::Cone { o, axis, r, sin, cos, x } => {
            w.extend([2, r.to_bits(), sin.to_bits(), cos.to_bits()]);
            push_v3s(&mut w, &[*o, *axis, *x]);
        }
        IrSurface::Sphere { c, r, axis, x } => {
            w.extend([3, r.to_bits()]);
            push_v3s(&mut w, &[*c, *axis, *x]);
        }
        IrSurface::Torus { c, axis, major, minor, x } => {
            w.extend([4, major.to_bits(), minor.to_bits()]);
            push_v3s(&mut w, &[*c, *axis, *x]);
        }
        IrSurface::Nurbs(s) => {
            let NurbsSurfIr { du, dv, nu, nv, ctrl, weights, uknots, vknots, u_periodic, v_periodic } = s;
            w.extend([5, *du as u64, *dv as u64, *nu as u64, *nv as u64, *u_periodic as u64, *v_periodic as u64, weights.is_some() as u64]);
            push_v3s(&mut w, ctrl);
            push_f64s(&mut w, weights.as_deref().unwrap_or(&[]));
            push_f64s(&mut w, uknots);
            push_f64s(&mut w, vknots);
        }
        IrSurface::Swept { section, dir } => {
            w.push(6);
            push_v3s(&mut w, &[*dir]);
            refs.push(section.map(Node::Curve));
        }
        IrSurface::Spun { profile, base, axis } => {
            w.push(7);
            push_v3s(&mut w, &[*base, *axis]);
            refs.push(profile.map(Node::Curve));
        }
        IrSurface::Offset { base, dist } => {
            w.extend([8, dist.to_bits()]);
            refs.push(base.map(Node::Surface));
        }
        IrSurface::Blend { supports, support_plus, spine, spine_plus, range, limits } => {
            w.extend([9, support_plus[0] as u64, support_plus[1] as u64, *spine_plus as u64, range[0].to_bits(), range[1].to_bits()]);
            for l in limits {
                push_v3s(&mut w, l.as_slice());
            }
            refs.extend([supports[0].map(Node::Surface), supports[1].map(Node::Surface), spine.map(Node::Curve)]);
        }
        IrSurface::Unsupported(t) => {
            w.push(10);
            push_text(&mut w, t);
        }
    }
    (w, refs)
}

/// As [`surface_words`], of a curve node.
fn curve_words(n: &IrCurveNode) -> (Vec<u64>, Vec<Option<Node>>) {
    let IrCurveNode { id, geom, sense_plus } = n;
    let mut w = vec![2, *id as u64, *sense_plus as u64];
    let mut refs = vec![];
    match geom {
        IrCurve::Line { o, d } => {
            w.push(0);
            push_v3s(&mut w, &[*o, *d]);
        }
        IrCurve::Circle { c, n, x, r } => {
            w.extend([1, r.to_bits()]);
            push_v3s(&mut w, &[*c, *n, *x]);
        }
        IrCurve::Ellipse { c, n, x, a, b } => {
            w.extend([2, a.to_bits(), b.to_bits()]);
            push_v3s(&mut w, &[*c, *n, *x]);
        }
        IrCurve::BCurve(c) => {
            w.push(3);
            push_nurbs(&mut w, c);
        }
        IrCurve::Trimmed { basis, p1, p2, t1, t2 } => {
            w.extend([4, t1.to_bits(), t2.to_bits()]);
            push_v3s(&mut w, &[*p1, *p2]);
            refs.push(basis.map(Node::Curve));
        }
        IrCurve::Intersection { pts, surfaces, bounds, chordal } => {
            w.extend([5, chordal.to_bits(), bounds[0].map_or(0, |b| b.1 as u64), bounds[1].map_or(0, |b| b.1 as u64)]);
            push_v3s(&mut w, pts);
            refs.extend(surfaces.iter().chain(&bounds.map(|b| b.map(|b| b.0))).map(|s| s.map(Node::Surface)));
        }
        IrCurve::Sp { surface, uv } => {
            w.extend([6, uv.is_some() as u64]);
            if let Some(c) = uv {
                push_nurbs(&mut w, c);
            }
            refs.push(surface.map(Node::Surface));
        }
        IrCurve::Unsupported(t) => {
            w.push(7);
            push_text(&mut w, t);
        }
    }
    (w, refs)
}

/// The surface, curve and range of a coedge's parameter curve ([`B::face`]), by content: two independent 64-bit hashes
/// of their `push_key` words (the words of a long fitted curve are too many to keep per coedge).
type PcurveKey = (u64, u64, usize);

fn pcurve_key(words: &[u64]) -> PcurveKey {
    use std::hash::{Hash, Hasher};
    let mut a = std::collections::hash_map::DefaultHasher::new();
    words.hash(&mut a);
    let mut b = std::collections::hash_map::DefaultHasher::new();
    0x9e37_79b9_7f4a_7c15u64.hash(&mut b);
    for w in words.iter().rev() {
        w.hash(&mut b);
    }
    (a.finish(), b.finish(), words.len())
}

thread_local! {
    /// The parameter curves of the coedges already found: the passes of [`build`] rebuild every face, and most of its
    /// coedges are the same curve on the same surface in each. Emptied at the start of every build.
    static PCURVE_MEMO: std::cell::RefCell<HashMap<PcurveKey, Option<Curve2>>> = std::cell::RefCell::new(HashMap::new());
}

/// (support, offset, centre, hint, far) of [`B::blend_foot`].
type FootKey = (u64, u64, [u64; 3], Option<[u64; 2]>, bool);

thread_local! {
    /// Depth of [`keeping_memos`] scopes: while above 0, [`build`] keeps the content memos above from one build to the next.
    static KEEP_MEMOS: std::cell::Cell<u32> = const { std::cell::Cell::new(0) };
}

fn clear_memos() {
    PROJECT_MEMO.with(|m| m.borrow_mut().clear());
    FAR_GRID.with(|m| m.borrow_mut().clear());
    FOOT_MEMO.with(|m| m.borrow_mut().clear());
    PCURVE_MEMO.with(|m| m.borrow_mut().clear());
    FILE_MEMO.with(|m| m.borrow_mut().clear());
}

/// Runs `f` with the content memos of [`build`] (surfaces and curves, pcurves, ball feet, offset projections, far-foot grids)
/// kept from one build to the next, and empties them when the outermost scope ends. For a caller that builds many bodies of one file (the
/// file's intermediate solids, read while its history is rebuilt): most of their faces are the faces of the others, and
/// each memo entry is a pure function of its key (the content), so the bodies built are the very same.
pub fn keeping_memos<T>(f: impl FnOnce() -> T) -> T {
    struct Scope;
    impl Drop for Scope {
        fn drop(&mut self) {
            if KEEP_MEMOS.with(|k| {
                k.set(k.get() - 1);
                k.get() == 0
            }) {
                clear_memos();
            }
        }
    }
    KEEP_MEMOS.with(|k| k.set(k.get() + 1));
    let _scope = Scope;
    f()
}

/// Build the kernel body of one or more IRs (all solid bodies end up as lumps of one body).
pub fn build(irs: &[&Ir], limits: &Limits) -> R<Built> {
    let _ = limits;
    if KEEP_MEMOS.with(|k| k.get()) == 0 {
        clear_memos();
    }
    let mut splits: HashMap<(usize, usize), Vec<Vec3>> = HashMap::new();
    let mut last_err = None;
    let geo: Vec<Rc<std::cell::RefCell<GeoMemo>>> = irs.iter().map(|_| Rc::default()).collect();
    for pass in 0..4 {
        // every IR keeps its own split table (edge indices are per IR)
        let mut need_all: Vec<Vec<(usize, Vec3)>> = vec![];
        let mut body = Body::new();
        let (mut solids, mut approx, mut notes, mut parts) = (0usize, vec![], vec![], vec![]);
        let mut err: Option<SldprtError> = None;
        for (k, ir) in irs.iter().enumerate() {
            let mut b = B { ir, body, geo: geo[k].clone(), touched: Default::default(), frames: vec![], verts: HashMap::new(), edges: HashMap::new(), approx: vec![], notes: vec![], splits: filter_splits(&splits, k), need_split: vec![], parts: vec![], vedges: None, balls: HashMap::new() };
            let r = b.run(&mut solids);
            need_all.push(std::mem::take(&mut b.need_split));
            approx.extend(b.approx);
            notes.extend(b.notes);
            parts.extend(b.parts);
            body = b.body;
            if let Err(e) = r {
                err = Some(e);
                break;
            }
        }
        let any_need = need_all.iter().any(|n| !n.is_empty());
        if !any_need {
            if let Some(e) = err {
                return Err(e);
            }
            if body.num_faces() == 0 {
                // nothing came in: the first face's reason when a face was refused
                if let Some((_, e)) = parts.iter().find_map(|p: &PartRead| p.refused.first()) {
                    return Err(e.clone());
                }
                return Err(SldprtError::new("unsupported.body", format!("no solid faces imported ({})", notes.join("; "))));
            }
            return Ok(Built { body, solids, approx, notes, parts });
        }
        for (k, need) in need_all.into_iter().enumerate() {
            for (e, p) in need {
                let v = splits.entry((k, e)).or_default();
                if !v.iter().any(|q| q.dist(p) < 1e-6) {
                    v.push(p);
                }
            }
        }
        last_err = err;
        let _ = pass;
    }
    Err(last_err.unwrap_or_else(|| uerr("edge splitting for periodic faces did not converge")))
}

// (the key is a (body, edge) pair: a packed `body * 1e9 + edge` in a usize overflows on wasm32 from the sixth body on)
fn filter_splits(all: &HashMap<(usize, usize), Vec<Vec3>>, k: usize) -> HashMap<usize, Vec<Vec3>> {
    all.iter().filter(|((b, _), _)| *b == k).map(|((_, e), v)| (*e, v.clone())).collect()
}

#[cfg(test)]
mod split_key_tests {
    use super::*;
    #[test]
    fn splits_of_later_bodies_do_not_mix() {
        let mut all: HashMap<(usize, usize), Vec<Vec3>> = HashMap::new();
        for k in [0usize, 5, 6, 76] {
            all.insert((k, 3), vec![Vec3::new(k as f64, 0.0, 0.0)]);
        }
        for k in [0usize, 5, 6, 76] {
            let m = filter_splits(&all, k);
            assert_eq!(m.len(), 1);
            assert_eq!(m[&3][0].x, k as f64);
        }
    }
}

fn bbox_of(pts: &[Vec3]) -> (Vec3, Vec3) {
    let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for p in pts {
        lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
        hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
    }
    (lo, hi)
}

impl<'a> B<'a> {
    fn run(&mut self, solids: &mut usize) -> R<()> {
        let ir = self.ir;
        for body in &ir.bodies {
            let sheet = body.kind == BodyKind::Sheet && ir.import_sheets;
            if body.kind != BodyKind::Solid && !sheet {
                self.notes.push(format!("body #{} is a {:?} body (not imported)", body.id, body.kind));
                continue;
            }
            for reg in &body.regions {
                if (!reg.solid && !sheet) || reg.shells.iter().all(|s| s.faces.is_empty()) {
                    continue; // void region: the infinite outside
                }
                let lump = self.body.add_lump();
                let mut shells: Vec<(ShellId, f64)> = vec![];
                let mut part = PartRead { body: body.id, faces_total: 0, faces: vec![], face_xt: vec![], refused: vec![], refused_surfaces: vec![], sheet: body.kind == BodyKind::Sheet, declared_tol: 0.0, inside_out: false };
                for sh in &reg.shells {
                    if sh.faces.is_empty() {
                        continue;
                    }
                    let s = self.body.add_shell(lump);
                    part.declared_tol = part.declared_tol.max(declared_tol_of(ir, &sh.faces));
                    let mut all: Vec<Vec3> = vec![];
                    for f in &sh.faces {
                        part.faces_total += 1;
                        let n0 = self.body.faces.len();
                        match self.face(s, f) {
                            Ok(pts) => {
                                all.extend(pts);
                                part.faces.extend((n0..self.body.faces.len()).map(|i| FaceId(i as u32)));
                                part.face_xt.resize(part.faces.len(), f.id);
                            }
                            Err(e) => {
                                // a face whose surface can be built keeps it, for a repair to rebuild the face on
                                if let Some(si) = f.surface {
                                    if let Ok(sf) = self.surface(si) {
                                        part.refused_surfaces.push((f.id, (*sf).clone(), f.same_sense ^ f.back));
                                    }
                                }
                                part.refused.push((f.id, e));
                            }
                        }
                    }
                    let (lo, hi) = bbox_of(&all);
                    shells.push((s, if lo.x <= hi.x { lo.dist(hi) } else { 0.0 }));
                }
                // (a pass that has asked for edge splits is thrown away whole by `build`, which builds every face again
                // with the splits: its shells are not oriented, nor its edges given tolerances, for nothing)
                if !sheet {
                    if self.need_split.is_empty() {
                        // a bare Parasolid file says which way its faces point: a shell that comes out the other way
                        // about is reported, not turned over (a part file's shells are turned: some need it)
                        part.inside_out = self.orient_shells(&shells, part.refused.is_empty(), ir.import_sheets);
                    }
                    *solids += 1;
                }
                self.parts.push(part);
            }
        }
        if self.need_split.is_empty() {
            self.tolerant_edges();
        }
        Ok(())
    }

    // ------------------------------------------------------------ orientation
    /// Largest shell outward (positive volume), the others (cavities) inward.
    /// A tolerant edge of the file (one with a stored tolerance, often a curve on one of its faces only) may be off its
    /// faces by up to that tolerance, and any edge may be off them by up to the tolerance of a tolerant vertex it ends at
    /// (the seam of a periodic face run to such a vertex, say): when a built edge is off its faces by more than the
    /// validator accepts at model tolerance, and by no more than that file tolerance, it is given its deviation (with a
    /// margin, at most the file's tolerance) as its own tolerance.
    fn tolerant_edges(&mut self) {
        let ir = self.ir;
        let mut file_tol: HashMap<EdgeId, f64> = HashMap::new();
        for (ei, info) in &self.edges {
            if let Some(t) = ir.edges[*ei].tol {
                for &e in &info.segs {
                    file_tol.insert(e, t * SCALE);
                }
            }
        }
        for e in self.body.edge_ids().collect::<Vec<_>>() {
            let ed = self.body.edge(e);
            let t = file_tol.get(&e).copied().unwrap_or(0.0).max(self.body.vertex(ed.v0).tol).max(self.body.vertex(ed.v1).tol);
            if !(t > 0.0) || ed.tol > 0.0 {
                continue;
            }
            let (t0, t1) = (ed.t0, ed.t1);
            let mut dev = 0.0f64;
            let mut lim = f64::INFINITY;
            for c in self.body.edge_coedges(e) {
                let surf = &self.body.face(self.body.coedge_face(c)).surface;
                let mut prev = None;
                for k in 0..=16 {
                    let s = t0 + (t1 - t0) * k as f64 / 16.0;
                    let uv = self.body.coedge_uv(c, s, prev);
                    prev = Some(uv);
                    let q = ed.curve.eval(s);
                    dev = dev.max(surf.eval(uv.x, uv.y).dist(q));
                    lim = lim.min(on_curve(q));
                }
            }
            // the deviation measured here is a few nm above the file's own figure when the file's tolerance is
            // exact to its digits: a deviation within 0.1% of the declared tolerance is the declared one
            if dev > lim && dev <= t * (1.0 + DECLARED_DIGITS_SLACK) {
                self.body.edges[e.idx()].tol = if dev <= t { (dev * 1.5).min(t) } else { (dev * 1.05).min(t * (1.0 + DECLARED_DIGITS_SLACK)) };
            }
        }
    }

    /// The outer shell is the one that holds the most: the largest volume where all the faces are there (the box of the
    /// vertices says little of a curved shell), else the largest box.
    /// With `keep`, nothing is turned over in a solid with all its faces, and `true` says a shell would have been.
    fn orient_shells(&mut self, shells: &[(ShellId, f64)], whole: bool, keep: bool) -> bool {
        // only the sign and the order are used: the coarse memoised quadrature (good to about 1e-6 of the faces' shares)
        // decides unless the total is lost among the shares (then the exact integral does)
        let mut order: Vec<(ShellId, f64, f64)> = shells
            .iter()
            .map(|&(s, size)| {
                let faces: Vec<FaceId> = self.body.shell(s).faces.clone();
                (s, size, ck_topo::mass::signed_volume_quick(&self.body, &faces))
            })
            .collect();
        let held = |v: f64| if whole && shells.len() > 1 && v.is_finite() { v.abs() } else { 0.0 };
        order.sort_by(|a, b| held(b.2).total_cmp(&held(a.2)).then(b.1.total_cmp(&a.1)));
        let turned = |i: usize, vol: f64| vol.is_finite() && (vol > 0.0) != (i == 0) && vol.abs() > 1e-12;
        if keep && whole && order.iter().enumerate().any(|(i, &(_, _, vol))| turned(i, vol)) {
            return true;
        }
        for (i, &(s, _, vol)) in order.iter().enumerate() {
            let faces: Vec<FaceId> = self.body.shell(s).faces.clone();
            if turned(i, vol) {
                for &f in &faces {
                    ck_topo::orient::flip_face(&mut self.body, f);
                }
            }
        }
        false
    }

    // ------------------------------------------------------------ curves
    fn bspline_curve(&self, nc: &NurbsCurveIr) -> R<BSplineCurve> {
        if nc.dim != 3 {
            return Err(uerr("2D B-curve used as a 3D carrier"));
        }
        let ctrl: Vec<Vec3> = nc.ctrl.iter().map(|c| Vec3::new(c[0], c[1], c[2]) * SCALE).collect();
        let r = match &nc.weights {
            Some(w) => BSplineCurve::new_rational(nc.degree, nc.knots.clone(), ctrl, w.clone()),
            None => BSplineCurve::new(nc.degree, nc.knots.clone(), ctrl),
        };
        r.map_err(|e| gerr(format!("bad B-curve: {e}")))
    }

    fn fit_points(&self, pts: &[Vec3]) -> R<BSplineCurve> {
        if pts.len() < 2 {
            return Err(gerr("fewer than two points to fit"));
        }
        let deg = 3.min(pts.len() - 1);
        fit::interpolate(pts, deg, Param::ChordLength).map_err(|e| gerr(format!("curve fit failed: {e}")))
    }

    fn is_closed(bs: &BSplineCurve) -> bool {
        bs.start().dist(bs.end()) < 1e-6 * (1.0 + bs.start().len())
    }

    fn curve(&mut self, ci: usize) -> R<Rc<FwCurve>> {
        self.curve_t(ci, None)
    }

    /// The carrier of IR curve `ci`, restricted to the parameter range `trim` (of its own parameterisation) when the
    /// curve is a B-spline or an SP-curve; analytic curves are bounded by their edge's vertices instead.
    fn curve_t(&mut self, ci: usize, trim: Option<(f64, f64)>) -> R<Rc<FwCurve>> {
        let key = GKey::Curve(ci, trim.map(|(a, b)| (a.to_bits(), b.to_bits())));
        match self.memo(key, |b| b.curve_t_built(ci, trim).map(GVal::Curve))? {
            GVal::Curve(c) => Ok(c),
            GVal::Surface(_) => unreachable!(),
        }
    }

    fn curve_t_built(&mut self, ci: usize, trim: Option<(f64, f64)>) -> R<Rc<FwCurve>> {
        let node = &self.ir.curves[ci];
        let sense = node.sense_plus;
        let fc = match &node.geom {
            IrCurve::Line { o, d } => {
                if v3(*d).len() < 1e-12 {
                    return Err(gerr("line with zero direction"));
                }
                FwCurve { curve: Curve::line(pt(*o), v3(*d)), period: None, dir_inc: sense, closed_spline: false }
            }
            IrCurve::Circle { c, n, x, r } => {
                if v3(*n).len() < 1e-12 || v3(*x).len() < 1e-12 || !(*r > 0.0) {
                    return Err(gerr("degenerate circle"));
                }
                FwCurve { curve: Curve::circle_x(pt(*c), v3(*n), v3(*x), r * SCALE), period: Some(TAU), dir_inc: sense, closed_spline: false }
            }
            IrCurve::Ellipse { c, n, x, a, b } => {
                if v3(*n).len() < 1e-12 || v3(*x).len() < 1e-12 || !(*a > 0.0) || !(*b > 0.0) {
                    return Err(gerr("degenerate ellipse"));
                }
                let curve = if (a - b).abs() < 1e-12 * a { Curve::circle_x(pt(*c), v3(*n), v3(*x), a * SCALE) } else { Curve::ellipse(pt(*c), v3(*n), v3(*x), a * SCALE, b * SCALE) };
                FwCurve { curve, period: Some(TAU), dir_inc: sense, closed_spline: false }
            }
            IrCurve::BCurve(nc) => {
                let mut bs = self.bspline_curve(nc)?;
                if let Some((a, b)) = trim {
                    let (d0, d1) = bs.domain();
                    let (a, b) = (a.max(d0), b.min(d1));
                    if b > a && (a > d0 + 1e-12 || b < d1 - 1e-12) {
                        bs = bs.segment(a, b);
                    }
                }
                let closed = Self::is_closed(&bs);
                FwCurve { curve: Curve::BSpline(bs), period: None, dir_inc: sense, closed_spline: closed }
            }
            IrCurve::Trimmed { basis, t1, t2, .. } => {
                let bi = basis.ok_or_else(|| gerr("trimmed curve without basis"))?;
                let b = self.curve_t(bi, Some((t1.min(*t2), t1.max(*t2))))?;
                FwCurve { curve: b.curve.clone(), period: b.period, dir_inc: sense == (t2 > t1), closed_spline: b.closed_spline }
            }
            IrCurve::Intersection { surfaces, .. } => {
                // a chart can run past the end of a bounded spline support (and a face's vertices with it, see
                // [`Self::face`]): where the curve cannot be made on the supports as they are, they are taken continued
                // past their domain as a blend's support is
                let extendable = surfaces.iter().flatten().any(|&si| self.surface(si).is_ok_and(|sf| extended_support(&sf).is_some()));
                // the supports as they are and to the strict limit first, then continued, and only then with the fit allowed
                // to stay its chart's chordal error from the supports
                let mut r = self.intersection_curve_m(ci, false, false);
                if r.is_err() && extendable {
                    if let Ok(c) = self.intersection_curve_m(ci, true, false) {
                        r = Ok(c);
                    }
                }
                if r.is_err() {
                    if let Ok(c) = self.intersection_curve_m(ci, false, true) {
                        r = Ok(c);
                    } else if extendable {
                        if let Ok(c) = self.intersection_curve_m(ci, true, true) {
                            r = Ok(c);
                        }
                    }
                }
                if r.is_err() {
                    if let Ok(c) = self.intersection_held_m(ci) {
                        r = Ok(c);
                    }
                }
                r?
            }
            IrCurve::Sp { surface, uv } => {
                let (Some(si), Some(uv)) = (surface, uv) else { return Err(gerr("SP-curve without surface or parameter curve")) };
                let sf = self.surface(*si)?;
                if uv.dim != 2 {
                    return Err(gerr("SP-curve parameter curve is not 2D"));
                }
                let ctrl: Vec<Vec2> = uv.ctrl.iter().map(|c| Vec2::new(c[0], c[1])).collect();
                let c2 = match &uv.weights {
                    Some(w) => BSplineCurve::<Vec2>::new_rational(uv.degree, uv.knots.clone(), ctrl, w.clone()),
                    None => BSplineCurve::<Vec2>::new(uv.degree, uv.knots.clone(), ctrl),
                }
                .map_err(|e| gerr(format!("bad SP-curve: {e}")))?;
                let (mut t0, mut t1) = c2.domain();
                if let Some((a, b)) = trim {
                    if b.min(t1) > a.max(t0) {
                        t0 = a.max(t0);
                        t1 = b.min(t1);
                    }
                }
                let n = (8 * uv.ctrl.len()).clamp(32, 400);
                // the parameter curve is in the file's unit: lengths in (u, v) scale to mm, angles and spline parameters do not
                // (an offset surface is parameterised as its base: the unit follows the base, however deep)
                let mut base_sf: &Surface = &sf;
                while let Surface::Offset { base, .. } = base_sf {
                    base_sf = base;
                }
                let (su, sv) = match base_sf {
                    Surface::Plane { .. } => (SCALE, SCALE),
                    Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Extrusion { .. } => (1.0, SCALE),
                    _ => (1.0, 1.0),
                };
                // a spun surface's parameters are (profile, angle about the file's axis): ours are (angle about the
                // opposite axis, profile)
                let mut base_si = *si;
                while let IrSurface::Offset { base: Some(b), .. } = self.ir.surfaces[base_si].geom {
                    base_si = b;
                }
                let spun = matches!(self.ir.surfaces[base_si].geom, IrSurface::Spun { .. });
                let eval_t = |t: f64| {
                    let q = c2.eval(t);
                    if spun {
                        sf.eval(-q.y, q.x)
                    } else {
                        sf.eval(q.x * su, q.y * sv)
                    }
                };
                // sample, fit, and add samples where the fit strays from the surface curve
                let mut tp: Vec<(f64, Vec3)> = vec![];
                for i in 0..=n {
                    let t = t0 + (t1 - t0) * i as f64 / n as f64;
                    let p = eval_t(t);
                    if tp.last().is_none_or(|l| l.1.dist(p) > 1e-9) {
                        tp.push((t, p));
                    }
                }
                let mut clean: Vec<Vec3> = tp.iter().map(|x| x.1).collect();
                let mut bs = self.fit_points(&clean)?;
                for _ in 0..5 {
                    if tp.len() > 3000 {
                        break;
                    }
                    let mut ins: Vec<(usize, (f64, Vec3))> = vec![];
                    for i in 0..tp.len() - 1 {
                        if tp[i].1.dist(tp[i + 1].1) < 1e-7 {
                            continue;
                        }
                        let tm = 0.5 * (tp[i].0 + tp[i + 1].0);
                        let pm = eval_t(tm);
                        if bs.closest_point(pm).1.dist(pm) > 1e-4 && pm.dist(tp[i].1) > 1e-9 && pm.dist(tp[i + 1].1) > 1e-9 {
                            ins.push((i, (tm, pm)));
                        }
                    }
                    if ins.is_empty() {
                        break;
                    }
                    for (i, e) in ins.into_iter().rev() {
                        tp.insert(i + 1, e);
                    }
                    clean = tp.iter().map(|x| x.1).collect();
                    bs = self.fit_points(&clean)?;
                }
                let closed = Self::is_closed(&bs);
                let curve = Curve::BSpline(bs);
                let mut worst = 0.0f64;
                let (a, b) = curve.range();
                for k in 0..48 {
                    let t = a + (b - a) * (k as f64 + 0.37) / 48.0;
                    worst = worst.max(sf.distance(curve.eval(t)));
                }
                if worst > MAX_APPROX_MM {
                    return Err(gerr(format!("SP-curve #{}: the sampled curve stays {worst:.3e} mm from its surface", node.id)));
                }
                self.push_approx(Approx { what: format!("SP-curve #{} sampled through {} points", node.id, clean.len()), max_err_mm: worst });
                FwCurve { curve, period: None, dir_inc: true, closed_spline: closed }
            }
            IrCurve::Unsupported(m) => return Err(uerr(format!("curve #{}: {m}", node.id))),
        };
        Ok(Rc::new(fc))
    }

    /// Record an approximation (and, while a memo entry is being built, in its events).
    fn push_approx(&mut self, a: Approx) {
        if let Some(f) = self.frames.last_mut() {
            f.push(Ev::Push(a.clone()));
        }
        self.approx.push(a);
    }

    /// The memo entry `key`, built by `build` when no pass has built it yet. See [`GeoMemo`].
    fn memo(&mut self, key: GKey, build: impl FnOnce(&mut Self) -> R<GVal>) -> R<GVal> {
        if let Some(f) = self.frames.last_mut() {
            f.push(Ev::Touch(key.clone()));
        }
        if self.known(&key) {
            return self.retake(&key);
        }
        self.frames.push(vec![]);
        let val = build(self);
        let log = self.frames.pop().unwrap_or_default();
        if key.kept() && val.is_ok() {
            self.touched.insert(key.clone());
        }
        self.keep_by_content(&key, &val, &log);
        self.geo.borrow_mut().entries.insert(key, GEntry { val: val.clone(), log: Rc::new(log) });
        val
    }

    /// Whether the entry `key` is built: by this build, or by an earlier one from the same content (then it is this build's
    /// from here on, with the entries it took).
    fn known(&mut self, key: &GKey) -> bool {
        if self.geo.borrow().entries.contains_key(key) {
            return true;
        }
        if KEEP_MEMOS.with(|k| k.get()) == 0 {
            return false;
        }
        let Some((val, log)) = self.file_key(key).and_then(|k| FILE_MEMO.with(|m| m.borrow().get(&k).cloned())) else { return false };
        let mut evs = vec![];
        for ev in log.iter() {
            evs.push(match ev {
                FileEv::Push(a) => Ev::Push(a.clone()),
                FileEv::Touch(k) => match self.index_key(k) {
                    Some(k) if self.known(&k) => Ev::Touch(k),
                    _ => return false,
                },
            });
        }
        self.geo.borrow_mut().entries.insert(key.clone(), GEntry { val, log: Rc::new(evs) });
        true
    }

    /// Keeps a finished entry for the builds to come, where there will be any ([`keeping_memos`]) and no limit cut it short.
    fn keep_by_content(&mut self, key: &GKey, val: &R<GVal>, log: &[Ev]) {
        if KEEP_MEMOS.with(|k| k.get()) == 0 || ck_core::budget::work_ran_out() || ck_core::budget::time_ran_out() {
            return;
        }
        let Some(k) = self.file_key(key) else { return };
        let evs: Option<Vec<FileEv>> = log
            .iter()
            .map(|ev| match ev {
                Ev::Push(a) => Some(FileEv::Push(a.clone())),
                Ev::Touch(t) => self.file_key(t).map(FileEv::Touch),
            })
            .collect();
        if let Some(evs) = evs {
            FILE_MEMO.with(|m| m.borrow_mut().insert(k, (val.clone(), Rc::new(evs))));
        }
    }

    fn file_key(&mut self, key: &GKey) -> Option<FileKey> {
        let (kind, node, rest) = match *key {
            GKey::Curve(c, trim) => (0, Node::Curve(c), trim.map_or([0; 3], |(a, b)| [1, a, b])),
            GKey::Inter(c, ext, relaxed) => (1, Node::Curve(c), [ext as u64, relaxed as u64, 0]),
            GKey::Held(c) => (2, Node::Curve(c), [0; 3]),
            GKey::Surface(s) => (3, Node::Surface(s), [0; 3]),
            GKey::Support(s) => (4, Node::Surface(s), [0; 3]),
            GKey::Tube(s) => (5, Node::Surface(s), [0; 3]),
            GKey::Blend(s, [a, b]) => (6, Node::Surface(s), [a, b, 0]),
        };
        Some((kind, self.node_key(node)?, rest))
    }

    /// The key of this IR for one by content ([`Self::file_key`], the other way).
    fn index_key(&self, k: &FileKey) -> Option<GKey> {
        let node = self.geo.borrow().nodes.get(&k.1).copied()?;
        Some(match (k.0, node, k.2) {
            (0, Node::Curve(c), [some, a, b]) => GKey::Curve(c, (some == 1).then_some((a, b))),
            (1, Node::Curve(c), [ext, relaxed, _]) => GKey::Inter(c, ext == 1, relaxed == 1),
            (2, Node::Curve(c), _) => GKey::Held(c),
            (3, Node::Surface(s), _) => GKey::Surface(s),
            (4, Node::Surface(s), _) => GKey::Support(s),
            (5, Node::Surface(s), _) => GKey::Tube(s),
            (6, Node::Surface(s), [a, b, _]) => GKey::Blend(s, [a, b]),
            _ => return None,
        })
    }

    /// The content of an IR node: its id and every field, with the content of the nodes it refers to in place of their
    /// indices. `None` for a node that refers to itself through others (or to a node that does).
    fn node_key(&mut self, node: Node) -> Option<PcurveKey> {
        if let Some(k) = self.geo.borrow().keys.get(&node) {
            return *k;
        }
        // (while its own nodes are asked for)
        self.geo.borrow_mut().keys.insert(node, None);
        let (mut w, refs) = match node {
            Node::Surface(s) => surface_words(&self.ir.surfaces[s]),
            Node::Curve(c) => curve_words(&self.ir.curves[c]),
        };
        for r in refs {
            match r {
                None => w.push(0),
                Some(n) => {
                    let k = self.node_key(n)?;
                    w.extend([1, k.0, k.1, k.2 as u64]);
                }
            }
        }
        let key = pcurve_key(&w);
        let mut g = self.geo.borrow_mut();
        g.keys.insert(node, Some(key));
        g.nodes.insert(key, node);
        Some(key)
    }

    /// Take a memo entry already built: what building it did, again, unless this pass took it before and keeps it.
    fn retake(&mut self, key: &GKey) -> R<GVal> {
        let (val, log) = {
            let g = self.geo.borrow();
            let e = &g.entries[key];
            (e.val.clone(), e.log.clone())
        };
        if key.kept() && val.is_ok() && !self.touched.insert(key.clone()) {
            return val;
        }
        for ev in log.iter() {
            match ev {
                Ev::Push(a) => self.approx.push(a.clone()),
                Ev::Touch(k) => {
                    let _ = self.retake(k);
                }
            }
        }
        val
    }

    /// [`Self::intersection_curve`], memoised.
    fn intersection_curve_m(&mut self, ci: usize, ext: bool, relaxed: bool) -> R<FwCurve> {
        match self.memo(GKey::Inter(ci, ext, relaxed), |b| b.intersection_curve(ci, ext, relaxed).map(|c| GVal::Curve(Rc::new(c))))? {
            GVal::Curve(c) => Ok((*c).clone()),
            GVal::Surface(_) => unreachable!(),
        }
    }

    /// [`Self::intersection_held`], memoised.
    fn intersection_held_m(&mut self, ci: usize) -> R<FwCurve> {
        match self.memo(GKey::Held(ci), |b| b.intersection_held(ci).map(|c| GVal::Curve(Rc::new(c))))? {
            GVal::Curve(c) => Ok((*c).clone()),
            GVal::Surface(_) => unreachable!(),
        }
    }

    /// The intersection curve `ci` from those of its chart points that are on its supports: a chart can run on far past the
    /// end of a bounded support (its last point is then nowhere near the curve), or along a blend past the arcs it is built
    /// with. The curve between them is followed on the supports, and on towards the points left out for as long as it is on
    /// both. Where one of the two is the boundary of a blend, the curve is where the blend's ball touches the support: the
    /// end of the blend's own sections.
    fn intersection_held(&mut self, ci: usize) -> R<FwCurve> {
        let node = &self.ir.curves[ci];
        let nid = node.id;
        let IrCurve::Intersection { pts, surfaces, bounds, chordal } = &node.geom else { return Err(gerr("not an intersection curve")) };
        let chart: Vec<Vec3> = pts.iter().map(|q| pt(*q)).collect();
        let off_both = || gerr(format!("intersection curve #{nid}: its chart is not on its supports"));
        // a curve through `at(0)..at(1)`, sampled until its fit is on them
        let fitted = |b: &Self, at: &dyn Fn(f64) -> Option<Vec3>| -> R<BSplineCurve> {
            let mut p: Vec<(f64, Vec3)> = (0..=32).map(|k| k as f64 / 32.0).filter_map(|t| at(t).map(|q| (t, q))).collect();
            p.dedup_by(|a, b| a.1.dist(b.1) <= 1e-9);
            for round in 0.. {
                let bs = b.fit_points(&p.iter().map(|x| x.1).collect::<Vec<_>>())?;
                let ins: Vec<(usize, (f64, Vec3))> = (0..p.len() - 1).filter(|&i| p[i].1.dist(p[i + 1].1) > 1e-6).filter_map(|i| {
                    let t = 0.5 * (p[i].0 + p[i + 1].0);
                    at(t).filter(|q| bs.closest_point(*q).1.dist(*q) > 1e-6 * (1.0 + q.len())).map(|q| (i, (t, q)))
                }).collect();
                if ins.is_empty() || round >= 6 || p.len() > 1500 {
                    return Ok(bs);
                }
                for (i, e) in ins.into_iter().rev() {
                    p.insert(i + 1, e);
                }
            }
            unreachable!()
        };
        let bound = match (*surfaces, *bounds) {
            ([Some(a), None], [None, Some((b, _))]) | ([None, Some(a)], [Some((b, _)), None]) => Some((a, b)),
            _ => None,
        };
        let (bs, on) = if let Some((a, b)) = bound {
            let (sa, sb) = (self.support(a)?, self.surface(b)?);
            let Surface::BSpline(bb) = &*sb else { return Err(off_both()) };
            let ((u0, u1), (v0, v1)) = bb.domain();
            // the side of the blend the chart is on, and where along it
            let mut sides = [vec![], vec![]];
            for q in &chart {
                let (u, _) = bb.closest_param(*q);
                for (k, v) in [v0, v1].into_iter().enumerate() {
                    if bb.eval(u, v).dist(*q) <= MAX_APPROX_MM {
                        sides[k].push((u, *q));
                    }
                }
            }
            let k = if sides[0].len() >= sides[1].len() { 0 } else { 1 };
            let (v, seen) = ([v0, v1][k], &sides[k]);
            let Some(&(u_seen, q_seen)) = seen.first() else { return Err(off_both()) };
            let foot = |u: f64| {
                let e = bb.eval(u, v);
                let f = sa.closest_point(e).2;
                (f.dist(e) <= MAX_APPROX_MM).then_some(f)
            };
            // as far both ways as the blend's boundary is on the support
            let reach = |end: f64| {
                let (mut good, mut bad) = (u_seen, None);
                for k in 1..=64 {
                    let u = u_seen + (end - u_seen) * k as f64 / 64.0;
                    if foot(u).is_none() {
                        bad = Some(u);
                        break;
                    }
                    good = u;
                }
                if let Some(mut bad) = bad {
                    for _ in 0..40 {
                        let m = 0.5 * (good + bad);
                        if foot(m).is_some() { good = m } else { bad = m }
                    }
                }
                good
            };
            let (lo, hi) = (reach(u0), reach(u1));
            if !(hi - lo > 1e-9 * (u1 - u0)) {
                return Err(off_both());
            }
            // the way the chart runs
            let forward = match seen.last() {
                Some(l) if (l.0 - u_seen).abs() > 1e-9 * (u1 - u0) && sides[k].len() > 1 => l.0 > u_seen,
                _ => {
                    let h = 1e-3 * (hi - lo);
                    let t = bb.eval((u_seen + h).min(u1), v) - bb.eval((u_seen - h).max(u0), v);
                    let i = chart.iter().position(|q| *q == q_seen).unwrap_or(0);
                    let way = if i + 1 < chart.len() { chart[i + 1] - q_seen } else { q_seen - chart[i.max(1) - 1] };
                    t.dot(way) >= 0.0
                }
            };
            let (from, to) = if forward { (lo, hi) } else { (hi, lo) };
            (fitted(self, &|t| foot(from + (to - from) * t))?, vec![sa])
        } else {
            let [Some(a), Some(b)] = *surfaces else { return Err(off_both()) };
            let mut sup = [self.meeting_support(a, true)?, self.meeting_support(b, true)?];
            let near = |s: &Surface| chart.iter().filter(|q| s.distance(**q) <= MAX_APPROX_MM).count();
            for (k, si) in [a, b].into_iter().enumerate() {
                if matches!(self.ir.surfaces[si].geom, IrSurface::Blend { range, .. } if range != [0.0, 0.0]) && near(&sup[k]) < chart.len() {
                    if let Ok(t) = self.tube(si) {
                        if near(&t) > near(&sup[k]) {
                            sup[k] = t;
                        }
                    }
                }
            }
            let on_both = |c: Vec3| sup.iter().all(|s| s.distance(c) <= 1e-6 * (1.0 + c.len()));
            let meet = |q: Vec3, within: f64| Self::project_meet(&sup, [0.0, 0.0], q).filter(|c| c.dist(q) <= within && on_both(*c));
            // the longest run of chart points on both
            let good: Vec<Option<Vec3>> = chart.iter().map(|q| meet(*q, MAX_APPROX_MM)).collect();
            let (mut i0, mut i1, mut i) = (0, 0, 0);
            while i < good.len() {
                let j = good[i..].iter().position(|g| g.is_none()).map_or(good.len(), |n| i + n);
                if j - i > i1 - i0 {
                    (i0, i1) = (i, j);
                }
                i = j.max(i + 1);
            }
            if i1 - i0 < 2 {
                return Err(off_both());
            }
            let mut p: Vec<Vec3> = good[i0..i1].iter().map(|g| g.unwrap()).collect();
            p.dedup_by(|a, b| a.dist(*b) <= 1e-9);
            if p.len() < 2 {
                return Err(off_both());
            }
            // on towards the chart points left out
            for front in [true, false] {
                let total = if front { if i0 > 0 { chart[i0].dist(chart[i0 - 1]) } else { 0.0 } } else if i1 < chart.len() { chart[i1].dist(chart[i1 - 1]) } else { 0.0 };
                let (mut last, prev) = if front { (p[0], p[1]) } else { (p[p.len() - 1], p[p.len() - 2]) };
                let mut d = (last - prev).normalize();
                let (mut step, mut gone, mut more) = (total / 24.0, 0.0, vec![]);
                while gone < total && more.len() < 48 && step > 1e-4 * total {
                    match meet(last + d * step, 0.5 * step).filter(|c| (*c - last).dot(d) > 0.1 * step) {
                        Some(c) => {
                            gone += last.dist(c);
                            d = (c - last).normalize();
                            last = c;
                            more.push(c);
                        }
                        None => step *= 0.5,
                    }
                }
                if front {
                    more.reverse();
                    p.splice(0..0, more);
                } else {
                    p.extend(more);
                }
            }
            // between two of them, the point of the curve nearest the middle of the fit so far, or where nothing is found
            // near that the curve walked from the one to the other
            let most = 4.0 * chordal * SCALE;
            let way = if p.windows(2).map(|w| (Self::across(&sup, w[0]) + Self::across(&sup, w[1])).dot(w[1] - w[0])).sum::<f64>() < 0.0 { -1.0 } else { 1.0 };
            let mut lost: Vec<Vec3> = vec![];
            let mut bs = self.fit_points(&p)?;
            for _ in 0..12 {
                let params = fit::params(&p, Param::ChordLength);
                let (d0, d1) = bs.domain();
                let mut ins: Vec<(usize, Vec<Vec3>)> = vec![];
                for i in 0..p.len() - 1 {
                    let (a, b) = (p[i], p[i + 1]);
                    let gap = a.dist(b);
                    let m = bs.eval(d0 + (d1 - d0) * 0.5 * (params[i] + params[i + 1]));
                    // (between them, and where the curve runs from the one to the other)
                    let between = |q: &Vec3| q.dist(a).max(q.dist(b)) <= gap && Self::across(&sup, *q).dot(b - a) * way >= 0.0;
                    match meet(m, 0.5 * gap).filter(between) {
                        Some(q) if q.dist(m) > 0.5e-6 * (1.0 + m.len()) && q.dist(a) > 1e-6 && q.dist(b) > 1e-6 => ins.push((i, vec![q])),
                        Some(_) => {}
                        None if gap > 1e-3 && !lost.contains(&a) => match Self::walk(&sup, a, way, b, most.max(4.0 * gap)) {
                            Some(w) if !w.is_empty() => ins.push((i, w)),
                            _ => lost.push(a),
                        },
                        None => {}
                    }
                }
                if ins.is_empty() || p.len() > 1500 {
                    break;
                }
                for (i, q) in ins.into_iter().rev() {
                    p.splice(i + 1..i + 1, q);
                }
                bs = self.fit_points(&p)?;
            }
            (bs, sup.to_vec())
        };
        let closed = Self::is_closed(&bs);
        let curve = Curve::BSpline(bs);
        let (d0, d1) = curve.range();
        // (between every two of the points it goes through, and evenly along it)
        let knots: Vec<f64> = match &curve {
            Curve::BSpline(b) => b.knots.windows(2).filter(|k| k[1] > k[0]).map(|k| 0.5 * (k[0] + k[1])).collect(),
            _ => vec![],
        };
        let even = (0..96).map(|k| d0 + (d1 - d0) * (k as f64 + 0.37) / 96.0);
        let worst = knots.into_iter().chain(even).map(|t| curve.eval(t)).map(|q| on.iter().map(|s| s.distance(q)).fold(0.0, f64::max)).fold(0.0, f64::max);
        if worst > MAX_APPROX_MM {
            return Err(gerr(format!("intersection curve #{nid}: the fit through its chart points on its supports stays {worst:.3e} mm from them")));
        }
        self.push_approx(Approx { what: format!("intersection curve #{nid} (followed on its supports from {} chart points)", chart.len()), max_err_mm: worst });
        Ok(FwCurve { curve, period: None, dir_inc: true, closed_spline: closed })
    }

    /// [`Self::blend_surface`], memoised.
    fn blend_surface_m(&mut self, si: usize, arcs: Arcs) -> R<Surface> {
        match self.memo(GKey::Blend(si, arcs.key()), |b| b.blend_surface(si, arcs).map(|s| GVal::Surface(Rc::new(s))))? {
            GVal::Surface(s) => Ok((*s).clone()),
            GVal::Curve(_) => unreachable!(),
        }
    }

    /// The intersection curve `ci` fitted through its chart points and refined onto its supports (`ext`: the supports
    /// continued past the domain of a bounded spline; `relaxed`: the fit may stay its chart's chordal error, to a cap, from
    /// the supports).
    fn intersection_curve(&mut self, ci: usize, ext: bool, relaxed: bool) -> R<FwCurve> {
        let node = &self.ir.curves[ci];
        let IrCurve::Intersection { pts, surfaces, bounds, chordal } = &node.geom else { return Err(gerr("not an intersection curve")) };
        let mut p: Vec<Vec3> = pts.iter().map(|q| pt(*q)).collect();
        // chart points are put exactly on both supports and the fit is refined until it stays on them
        let sups = match (surfaces[0], surfaces[1]) {
            (Some(a), Some(b)) => match (self.meeting_support(a, ext), self.meeting_support(b, ext)) {
                (Ok(sa), Ok(sb)) => Some([sa, sb]),
                _ => None,
            },
            _ => None,
        };
        // one support and the boundary of a blend on it: the curve is where the blend's cross-sections end on
        // that support (the end of the blend's cross-section nearer the support, put onto the support)
        let bound = match (*surfaces, *bounds) {
            ([Some(a), None], [None, Some((b, _))]) | ([None, Some(a)], [Some((b, _)), None]) => match (if ext { self.support(a) } else { self.surface(a) }, self.surface(b)) {
                (Ok(sa), Ok(sb)) if matches!(&*sb, Surface::BSpline(_)) => Some((sa, sb)),
                _ => None,
            },
            _ => None,
        };
        let fine = |q: Vec3| 1e-6 * (1.0 + q.len());
        let sup_keys = sups.as_ref().map(Self::supports_keys);
        let onto = |q: Vec3| -> Option<Vec3> {
            if let (Some(sup), Some(keys)) = (&sups, sup_keys) {
                // alternating projection settles slowly where the supports meet at a shallow angle (a blend run
                // out onto another): where it leaves the point off a support, Newton on the tangent planes
                // (`distance` with each spline's fingerprint taken once, not once per point: the same distances)
                let fps = [0, 1].map(|k| if matches!(*sup[k], Surface::BSpline(_)) { keys[k] } else { None });
                let off_by = |c: Vec3| sup[0].closest_point_fp(c, fps[0]).2.dist(c).max(sup[1].closest_point_fp(c, fps[1]).2.dist(c));
                let a = Self::project_offsets_keyed(sup, keys, [0.0, 0.0], q);
                if a.is_none_or(|c| off_by(c) > fine(c)) {
                    if let Some(m) = Self::project_meet(sup, [0.0, 0.0], q) {
                        if a.is_none_or(|c| off_by(m) < off_by(c)) {
                            return Some(m);
                        }
                    }
                }
                return a;
            }
            let (sa, sb) = bound.as_ref()?;
            let Surface::BSpline(bb) = &**sb else { return None };
            let (u, _) = bb.closest_param(q);
            // past the end of the blend's cross-sections the nearest one is not where the curve is
            let (u0, u1) = bb.domain().0;
            if u <= u0 + 1e-9 * (u1 - u0) || u >= u1 - 1e-9 * (u1 - u0) {
                return None;
            }
            let (v0, v1) = bb.domain().1;
            let (e0, e1) = (bb.eval(u, v0), bb.eval(u, v1));
            let e = if sa.distance(e0) <= sa.distance(e1) { e0 } else { e1 };
            Some(sa.closest_point(e).2)
        };
        let can = sups.is_some() || bound.is_some();
        let mut bs = self.fit_points(&p)?;
        // the fit is refined until it is on the supports to a tenth of what the validator accepts at model
        // tolerance 1e-6 (10 * 1e-6 * (1 + |p|) mm): a curve that stays further off puts its edges off their faces
        let strays = can && {
            let (a, b) = bs.domain();
            (0..48).any(|k| {
                let q = bs.eval(a + (b - a) * (k as f64 + 0.37) / 48.0);
                onto(q).is_some_and(|c| c.dist(q) > fine(q))
            })
        };
        if strays {
            // a chart point may be off the curve by the chart's chordal error
            let snap = 1e-2f64.max(1.5 * chordal * SCALE);
            for q in p.iter_mut() {
                if let Some(c) = onto(*q) {
                    if c.dist(*q) < snap {
                        *q = c;
                    }
                }
            }
            p.dedup_by(|a, b| a.dist(*b) <= 1e-9);
            bs = self.fit_points(&p)?;
            for _ in 0..6 {
                if p.len() > 2000 {
                    break;
                }
                let params = fit::params(&p, Param::ChordLength);
                let (d0, d1) = bs.domain();
                let mut ins: Vec<(usize, Vec3)> = vec![];
                for i in 0..p.len() - 1 {
                    let m = bs.eval(d0 + (d1 - d0) * 0.5 * (params[i] + params[i + 1]));
                    if let Some(q) = onto(m) {
                        let e = q.dist(m);
                        if e > 0.5 * fine(m) && e < 0.5 * p[i].dist(p[i + 1]) && q.dist(p[i]) > 1e-9 && q.dist(p[i + 1]) > 1e-9 {
                            ins.push((i, q));
                        }
                    }
                }
                if ins.is_empty() {
                    break;
                }
                for (i, q) in ins.into_iter().rev() {
                    p.insert(i + 1, q);
                }
                bs = self.fit_points(&p)?;
            }
        }
        let closed = Self::is_closed(&bs);
        let curve = Curve::BSpline(bs);
        // deviation from the support surfaces at 48 samples
        let mut worst = 0.0f64;
        let mut checked = 0;
        let refined_bound = strays && bound.is_some();
        for s in surfaces.iter().flatten().chain(bounds.iter().flatten().map(|b| &b.0).filter(|_| refined_bound)) {
            if let Ok(sf) = self.meeting_support(*s, ext) {
                let (a, b) = curve.range();
                // (`distance` with a spline's fingerprint taken once: the same distances)
                let fp = Self::fp_of(&sf);
                for k in 0..48 {
                    let t = a + (b - a) * (k as f64 + 0.37) / 48.0;
                    let q = curve.eval(t);
                    let d = sf.closest_point_fp(q, fp).2.dist(q);
                    // the file's chart runs on past the end of a bounded patch (the intersection with the surface
                    // continued): that stretch is not the support's, and the edges that use the curve stop inside it
                    if d > MAX_APPROX_MM && Self::beyond_patch(&sf, q) {
                        continue;
                    }
                    worst = worst.max(d);
                }
                checked += 1;
            }
        }
        // a chart is within its own chordal error of the curve: a fit may stay that far from the supports (to a cap)
        let limit = if relaxed { MAX_APPROX_MM.max((chordal * SCALE).min(CHORD_CAP_MM)) } else { MAX_APPROX_MM };
        if worst > limit {
            return Err(gerr(format!("intersection curve #{}: the fit stays {worst:.3e} mm from its support surfaces", node.id)));
        }
        self.push_approx(Approx { what: format!("intersection curve #{} ({} chart points, {} support surfaces checked)", node.id, pts.len(), checked), max_err_mm: worst });
        Ok(FwCurve { curve, period: None, dir_inc: true, closed_spline: closed })
    }

    // ------------------------------------------------------------ surfaces
    fn surface(&mut self, si: usize) -> R<Rc<Surface>> {
        match self.memo(GKey::Surface(si), |b| b.surface_built(si).map(GVal::Surface))? {
            GVal::Surface(s) => Ok(s),
            GVal::Curve(_) => unreachable!(),
        }
    }

    fn surface_built(&mut self, si: usize) -> R<Rc<Surface>> {
        let node = &self.ir.surfaces[si];
        let s = match &node.geom {
            IrSurface::Plane { o, n, x } => {
                if v3(*n).len() < 1e-12 {
                    return Err(gerr("plane with zero normal"));
                }
                Surface::Plane { frame: frame_from(pt(*o), v3(*n), v3(*x)) }
            }
            IrSurface::Cylinder { o, axis, r, x } => {
                if !(*r > 0.0) || v3(*axis).len() < 1e-12 {
                    return Err(gerr("degenerate cylinder"));
                }
                Surface::Cylinder { frame: frame_from(pt(*o), v3(*axis), v3(*x)), r: r * SCALE }
            }
            IrSurface::Cone { o, axis, r, sin, cos, x } => {
                if v3(*axis).len() < 1e-12 {
                    return Err(gerr("cone with zero axis"));
                }
                let half = sin.atan2(*cos);
                Surface::Cone { frame: frame_from(pt(*o), v3(*axis), v3(*x)), r: r * SCALE, semi_angle: half }
            }
            IrSurface::Sphere { c, r, axis, x } => {
                if !(*r > 0.0) {
                    return Err(gerr("degenerate sphere"));
                }
                Surface::Sphere { frame: frame_from(pt(*c), v3(*axis), v3(*x)), r: r * SCALE }
            }
            IrSurface::Torus { c, axis, major, minor, x } => {
                // a negative major radius (smaller than the minor) is a lemon: the tube circle's centre is across the axis
                // and the face is the arc on this side of it, revolved (the same build as the apple sheet below)
                if !(*minor > 0.0) || -*major >= *minor || v3(*axis).len() < 1e-12 {
                    return Err(uerr(format!("degenerate torus, major {major}, minor {minor}")));
                }
                if minor >= major {
                    // self-intersecting (apple / lemon) torus: no kernel torus, but the same surface is the revolution
                    // of the part of the tube circle that is on one side of the axis (a rational quadratic arc of two
                    // spans: the surface the faces lie on is this outer sheet, and a profile that crosses the axis
                    // would defeat the surface-of-revolution foot search)
                    let fr = frame_from(pt(*c), v3(*axis), v3(*x));
                    let (xr, ax) = (fr.x, fr.z);
                    let (m, r) = (major * SCALE, minor * SCALE);
                    let t0 = (-m / r).acos(); // the circle meets the axis at t = +-t0 from the outer direction
                    let ctr = fr.o + xr * m;
                    let make = |dir: Vec3| -> R<Surface> {
                        let th = t0; // half-sweep of each span is t0 (two spans over -t0..t0)
                        let w = (0.5 * th).cos();
                        let at = |t: f64| ctr + (xr * t.cos() + dir * t.sin()) * r;
                        // middle control point of a span from a to b: the tangent intersection
                        let mid = |a: f64, b: f64| {
                            let h = 0.5 * (b - a);
                            let c = 0.5 * (a + b);
                            ctr + (xr * c.cos() + dir * c.sin()) * (r / h.cos())
                        };
                        let ctrl = vec![at(-t0), mid(-t0, 0.0), at(0.0), mid(0.0, t0), at(t0)];
                        let prof = BSplineCurve::new_rational(2, vec![0.0, 0.0, 0.0, 0.5, 0.5, 1.0, 1.0, 1.0], ctrl, vec![1.0, w, 1.0, w, 1.0]).map_err(|e| gerr(format!("apple torus arc: {e}")))?;
                        Ok(Surface::Revolution { profile: Box::new(Curve::BSpline(prof)), axis_o: fr.o, axis: ax })
                    };
                    let mut rev = make(ax)?;
                    // the natural normal of a torus points out of the tube
                    let (u, v) = (0.3f64, 0.4f64);
                    let tube = fr.o + (xr * u.cos() + fr.y * u.sin()) * m;
                    if rev.normal(u, v).dot(rev.eval(u, v) - tube) < 0.0 {
                        rev = make(-ax)?;
                    }
                    return Ok(Rc::new(rev));
                }
                Surface::Torus { frame: frame_from(pt(*c), v3(*axis), v3(*x)), major: major * SCALE, minor: minor * SCALE }
            }
            IrSurface::Nurbs(ns) => {
                let ctrl: Vec<Vec3> = ns.ctrl.iter().map(|c| pt(*c)).collect();
                let s = BSplineSurface::new(ns.du, ns.dv, ns.uknots.clone(), ns.vknots.clone(), ns.nu, ns.nv, ctrl, ns.weights.clone()).map_err(|e| gerr(format!("bad B-surface #{}: {e}", node.id)))?;
                Surface::BSpline(Box::new(s))
            }
            IrSurface::Swept { section, dir } => {
                let ci = section.ok_or_else(|| gerr("swept surface without section"))?;
                let c = self.curve(ci)?;
                if v3(*dir).len() < 1e-12 {
                    return Err(gerr("swept surface with zero direction"));
                }
                Surface::Extrusion { profile: Box::new(c.curve.clone()), dir: v3(*dir).normalize() }
            }
            IrSurface::Spun { profile, base, axis } => {
                let ci = profile.ok_or_else(|| gerr("spun surface without profile"))?;
                let c = self.curve(ci)?;
                if v3(*axis).len() < 1e-12 {
                    return Err(gerr("spun surface with zero axis"));
                }
                // the file's spun surface is parameterised (profile, angle), ours (angle, profile): about the opposite axis
                // the natural normal is the file's (the side face senses, offsets and blend ranges refer to)
                Surface::Revolution { profile: Box::new(c.curve.clone()), axis_o: pt(*base), axis: -v3(*axis).normalize() }
            }
            IrSurface::Offset { base, dist } => {
                let bi = base.ok_or_else(|| gerr("offset surface without base"))?;
                let b = self.surface(bi)?;
                Surface::Offset { base: Box::new((*b).clone()), dist: dist * SCALE }
            }
            IrSurface::Blend { .. } => self.blend_surface(si, Arcs::Past(0.0))?,
            IrSurface::Unsupported(m) => return Err(uerr(format!("surface #{}: {m}", node.id))),
        };
        Ok(Rc::new(s))
    }

    // ------------------------------------------------------------ rolling-ball blends
    /// Surface `si` as a blend's support: spline surfaces and profiles continued past their domain ([`extended_support`]),
    /// a blend (a blend on a blend) with its cross-section arcs continued past its contact lines, where the ball of the
    /// other blend can touch it.
    fn support(&mut self, si: usize) -> R<Rc<Surface>> {
        match self.memo(GKey::Support(si), |b| b.support_built(si).map(GVal::Surface))? {
            GVal::Surface(s) => Ok(s),
            GVal::Curve(_) => unreachable!(),
        }
    }

    fn support_built(&mut self, si: usize) -> R<Rc<Surface>> {
        if let IrSurface::Blend { range: [0.0, 0.0], spine: Some(sp), .. } = self.ir.surfaces[si].geom {
            // a zero-radius blend is the sharp edge along its spine: the ball touches the edge itself, so the support is
            // a pipe of negligible radius round it (the ball's centre is at the blend radius from the edge)
            let s = match self.curve(sp)?.curve {
                Curve::Line { o, d } => Surface::Cylinder { frame: frame_from(o, d, d.cross(Vec3::new(0.0, 0.0, 1.0)) + d.cross(Vec3::new(1.0, 0.0, 0.0))), r: EDGE_PIPE },
                Curve::Circle { ref frame, r } => Surface::Torus { frame: *frame, major: r, minor: EDGE_PIPE },
                ref c @ Curve::BSpline(_) => match spline_pipe(c) {
                    Some(s) => s,
                    None => return Err(gerr(format!("blend #{}: a support is a sharp edge along a spline that the pipe round it could not be built on", self.ir.surfaces[si].id))),
                },
                _ => return Err(uerr(format!("blend #{}: a support is a sharp edge along a {} (only lines, circles and splines)", self.ir.surfaces[si].id, self.curve(sp)?.curve.kind()))),
            };
            return Ok(Rc::new(s));
        }
        let s = if matches!(self.ir.surfaces[si].geom, IrSurface::Blend { .. }) {
            // and continued a little past the ends of its spine (the other ball can touch it just past them)
            let b = self.blend_surface_m(si, Arcs::Past(0.5))?;
            let e = match &b {
                Surface::BSpline(bs) => extend_surface_u(bs, SUPPORT_EXTENSION).map(|e| Surface::BSpline(Box::new(e))),
                _ => None,
            };
            Rc::new(e.unwrap_or(b))
        } else {
            let s = self.surface(si)?;
            extended_support(&s).map_or(s, Rc::new)
        };
        Ok(s)
    }

    /// The blend `si` as a support by its whole tube, not only its arcs and a little more: the ball of another blend can
    /// touch it anywhere round it.
    fn tube(&mut self, si: usize) -> R<Rc<Surface>> {
        match self.memo(GKey::Tube(si), |b| {
            let s = b.blend_surface(si, Arcs::Window(-0.5 * TUBE_ARC, 0.5 * TUBE_ARC))?;
            let e = match &s {
                Surface::BSpline(bs) => extend_surface_u(bs, SUPPORT_EXTENSION).map(|e| Surface::BSpline(Box::new(e))),
                _ => None,
            };
            Ok(GVal::Surface(Rc::new(e.unwrap_or(s))))
        })? {
            GVal::Surface(s) => Ok(s),
            GVal::Curve(_) => unreachable!(),
        }
    }

    /// The support `si` of a blend; a blend by its whole tube, where the ball at more of the chart points `at` touches that
    /// at its radius.
    fn support_at(&mut self, si: usize, off: f64, at: &[Vec3]) -> R<Rc<Surface>> {
        let first = self.support(si)?;
        if !matches!(self.ir.surfaces[si].geom, IrSurface::Blend { range, .. } if range != [0.0, 0.0]) {
            return Ok(first);
        }
        let touches = |s: &Surface| {
            let fp = Self::fp_of(s);
            at.iter().filter(|&&q| Self::ball_contact(s, off, q, None, fp, 1e-3 * off.abs()).is_some()).count()
        };
        let k = touches(&first);
        if k < at.len() {
            if let Ok(t) = self.tube(si) {
                if touches(&t) > k {
                    return Ok(t);
                }
            }
        }
        Ok(first)
    }

    /// Whether `q`, off the patch `sf`, has its nearest point on an edge of the patch's parameter domain: `q` is past the
    /// end of a bounded B-spline patch (or an offset of one), not a point the patch fails to reach on its interior.
    fn beyond_patch(sf: &Surface, q: Vec3) -> bool {
        let mut base = sf;
        while let Surface::Offset { base: b, .. } = base {
            base = b;
        }
        // (a swept or spun section is bounded the same way; the analytic surfaces are not, or are periodic)
        if !matches!(base, Surface::BSpline(_) | Surface::Extrusion { .. } | Surface::Revolution { .. }) {
            return false;
        }
        let ((u0, u1), (v0, v1)) = sf.domain();
        let (u, v) = sf.closest_param(q);
        let at = |x: f64, a: f64, c: f64| (x - a).abs() <= 1e-6 * (c - a).abs() || (x - c).abs() <= 1e-6 * (c - a).abs();
        at(u, u0, u1) || at(v, v0, v1)
    }

    /// Surface `si` as one of the two supports of an intersection curve: a blend (one blend run out onto another) is
    /// continued past its ends like a blend's own support, since the curve can run on past the end of the section it was built to.
    /// `ext`: every support is taken as a blend's support (a bounded spline continued past its domain).
    fn meeting_support(&mut self, si: usize, ext: bool) -> R<Rc<Surface>> {
        if ext || matches!(self.ir.surfaces[si].geom, IrSurface::Blend { .. }) {
            self.support(si)
        } else {
            self.surface(si)
        }
    }

    /// Tangent foot of a rolling ball of offset `off` centred at `q` on `sup`. When a cylinder or sphere is offset
    /// inward past its axis/centre (`off < -r`), the ball encloses the support and its tangent foot is on the far
    /// (antipodal) side rather than the nearest point.
    fn blend_foot(sup: &Surface, off: f64, q: Vec3, hint: Option<(f64, f64)>, fp: Option<u64>, far: bool) -> (f64, f64, Vec3) {
        // a pure function of the support's content, the offset, the centre and the hint: remembered for the spline supports,
        // whose feet are the cost (the content key is the fingerprint the caller took)
        let key = match (sup, fp) {
            (Surface::BSpline(_), Some(k)) => Some((k, off.to_bits(), [q.x.to_bits(), q.y.to_bits(), q.z.to_bits()], hint.map(|h| [h.0.to_bits(), h.1.to_bits()]), far)),
            _ => None,
        };
        if let Some(k) = &key {
            if let Some(r) = FOOT_MEMO.with(|m| m.borrow().get(k).copied()) {
                return r;
            }
        }
        let r = Self::blend_foot_search(sup, off, q, hint, fp, far);
        if let Some(k) = key {
            FOOT_MEMO.with(|m| {
                let mut m = m.borrow_mut();
                if m.len() >= 1 << 18 {
                    m.clear();
                }
                m.insert(k, r);
            });
        }
        r
    }

    fn blend_foot_search(sup: &Surface, off: f64, q: Vec3, hint: Option<(f64, f64)>, fp: Option<u64>, far: bool) -> (f64, f64, Vec3) {
        let near = Self::blend_foot_near(sup, off, q, hint, fp);
        if far && matches!(sup, Surface::BSpline(_)) && off != 0.0 && (near.2.dist(q) - off.abs()).abs() > 0.02 * off.abs() {
            // the nearest point is not at the ball's radius: the ball is larger than the support's local radius of curvature
            // and touches it on the far side (as on a cylinder offset past its axis)
            if let Some(f) = Self::far_foot(sup, off, q, hint) {
                return f;
            }
        }
        near
    }

    /// The point of `sup` whose offset by `off` along the normal is `q`, by Gauss-Newton on `S + off n - q` from `hint`
    /// (or the best of a grid of starts).
    fn far_foot(sup: &Surface, off: f64, q: Vec3, hint: Option<(f64, f64)>) -> Option<(f64, f64, Vec3)> {
        let ((u0, u1), (v0, v1)) = sup.domain();
        if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite()) {
            return None;
        }
        let o = |u: f64, v: f64| sup.eval(u, v) + sup.normal(u, v).normalize() * off;
        let solve = |u: f64, v: f64| -> Option<(f64, f64)> {
            let (u, v, r) = Self::nearest_on_offset(sup, off, q, u, v)?;
            (r < 1e-7 * (1.0 + q.len())).then_some((u, v))
        };
        // the hint first; the grid of starts only when it does not settle (the grid's offset points are the same for every
        // `q`: kept per support and offset)
        if let Some((u, v)) = hint.and_then(|h| solve(h.0, h.1)) {
            return Some((u, v, sup.eval(u, v)));
        }
        let n = 24;
        let key = Self::support_key(sup).map(|k| (k, off.to_bits()));
        let made = key.and_then(|k| FAR_GRID.with(|m| m.borrow().get(&k).cloned()));
        let pts = made.unwrap_or_else(|| {
            let mut pts = Vec::with_capacity((n + 1) * (n + 1));
            for i in 0..=n {
                for j in 0..=n {
                    let (u, v) = (u0 + (u1 - u0) * i as f64 / n as f64, v0 + (v1 - v0) * j as f64 / n as f64);
                    pts.push((u, v, o(u, v)));
                }
            }
            let pts = Rc::new(pts);
            if let Some(k) = key {
                FAR_GRID.with(|m| {
                    let mut m = m.borrow_mut();
                    if m.len() >= 256 {
                        m.clear();
                    }
                    m.insert(k, pts.clone());
                });
            }
            pts
        });
        let mut grid: Vec<(f64, f64, f64)> = pts.iter().map(|&(u, v, p)| ((p - q).len(), u, v)).collect();
        grid.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (u, v) in grid.iter().take(3).map(|g| (g.1, g.2)) {
            if let Some((u, v)) = solve(u, v) {
                return Some((u, v, sup.eval(u, v)));
            }
        }
        None
    }

    /// The point of `sup`'s offset by `off` nearest `q`, by Gauss-Newton from `(u, v)` inside the domain, and how far
    /// it is from `q` (zero where `q` is on the offset).
    fn nearest_on_offset(sup: &Surface, off: f64, q: Vec3, mut u: f64, mut v: f64) -> Option<(f64, f64, f64)> {
        let ((u0, u1), (v0, v1)) = sup.domain();
        // the offset point and its derivatives, from the support's own up to the second (by differences that is five evaluations
        // of point and normal at every step: only at a pole of the support, where its derivatives give no normal)
        let o = |u: f64, v: f64| sup.eval(u, v) + sup.normal(u, v).normalize() * off;
        let (hu, hv) = (1e-6 * (u1 - u0), 1e-6 * (v1 - v0));
        let at = |u: f64, v: f64| -> (Vec3, Vec3, Vec3) {
            let d = sup.derivs2(u, v);
            let m = d.du.cross(d.dv);
            let len = m.len();
            if !(len > 1e-9 * d.du.len2().max(d.dv.len2())) {
                let ju = (o((u + hu).min(u1), v) - o((u - hu).max(u0), v)) / ((u + hu).min(u1) - (u - hu).max(u0));
                let jv = (o(u, (v + hv).min(v1)) - o(u, (v - hv).max(v0))) / ((v + hv).min(v1) - (v - hv).max(v0));
                return (o(u, v), ju, jv);
            }
            let n = m / len;
            let turn = |mu: Vec3| (mu - n * n.dot(mu)) / len;
            let (mu, mv) = (d.duu.cross(d.dv) + d.du.cross(d.duv), d.duv.cross(d.dv) + d.du.cross(d.dvv));
            (d.p + n * off, d.du + turn(mu) * off, d.dv + turn(mv) * off)
        };
        let mut lam = 1e-3;
        let (c, mut ju, mut jv) = at(u, v);
        let mut r = c - q;
        for _ in 0..40 {
            let (a, b, c) = (ju.dot(ju), ju.dot(jv), jv.dot(jv));
            let (g0, g1) = (ju.dot(r), jv.dot(r));
            let (a2, c2) = (a * (1.0 + lam), c * (1.0 + lam));
            let det = a2 * c2 - b * b;
            if !(det.abs() >= 1e-300) {
                return None;
            }
            let du = -(c2 * g0 - b * g1) / det;
            let dv = -(a2 * g1 - b * g0) / det;
            let (nu, nv) = ((u + du).clamp(u0, u1), (v + dv).clamp(v0, v1));
            let (no, nju, njv) = at(nu, nv);
            let nr = no - q;
            if nr.len() < r.len() {
                (u, v, r, ju, jv) = (nu, nv, nr, nju, njv);
                lam = (lam * 0.3).max(1e-9);
                if r.len() < 1e-10 * (1.0 + q.len()) {
                    break;
                }
            } else {
                lam *= 10.0;
                if lam > 1e9 {
                    break;
                }
            }
        }
        Some((u, v, r.len()))
    }

    fn blend_foot_near(sup: &Surface, off: f64, q: Vec3, hint: Option<(f64, f64)>, fp: Option<u64>) -> (f64, f64, Vec3) {
        match sup {
            Surface::Cylinder { r, .. } if off < -*r => {
                let (u, v, _) = sup.closest_point(q);
                let u = u + PI;
                (u, v, sup.eval(u, v))
            }
            Surface::Sphere { frame, r } if off < -*r => {
                let d = q - frame.o;
                let len = d.len();
                if len > 1e-12 {
                    let p = frame.o - d * (*r / len);
                    let (u, v) = sup.closest_param(p);
                    (u, v, p)
                } else {
                    sup.closest_point(q)
                }
            }
            _ => match hint {
                Some(h) => sup.closest_point_near_fp(q, h, fp),
                None => sup.closest_point_fp(q, fp),
            },
        }
    }

    /// The content hash of a B-spline support, taken once per projection (not once per foot: the closest-point search
    /// would hash the whole control net on every call). `None` for the other surfaces.
    fn fp_of(s: &Surface) -> Option<u64> {
        match s {
            Surface::BSpline(b) => Some(b.fingerprint()),
            _ => None,
        }
    }

    /// Alternating projection of `p` onto the two support surfaces offset by `off` along their natural normals
    /// (the locus of the rolling ball's centre).
    fn project_offsets(sup: &[Rc<Surface>; 2], off: [f64; 2], p: Vec3) -> Option<Vec3> {
        Self::project_offsets_keyed(sup, Self::supports_keys(sup), off, p)
    }

    /// The content keys of two supports ([`Self::support_key`]), taken once by a caller that projects many points.
    fn supports_keys(sup: &[Rc<Surface>; 2]) -> [Option<u64>; 2] {
        [Self::support_key(&sup[0]), Self::support_key(&sup[1])]
    }

    /// [`Self::project_offsets`] with the supports' keys taken by the caller (the same answers: the keys are
    /// what it would take itself; a B-spline's key is its fingerprint).
    fn project_offsets_keyed(sup: &[Rc<Surface>; 2], keys: [Option<u64>; 2], off: [f64; 2], p: Vec3) -> Option<Vec3> {
        // The projection is a pure function of the two supports' content, the offsets and the point, and it is asked for
        // again and again: a blend that is the support of another is built a second time for it, and a face whose
        // vertices are off its blend builds it again wider. Memoised per content (a B-spline by its fingerprint, an
        // analytic surface by its parameters), for supports of those kinds only and only when one of them is a B-spline
        // (the analytic pairs are cheap). The answers are the very ones the search gives.
        let memo_key = match (keys[0], keys[1]) {
            (Some(a), Some(b)) if matches!(*sup[0], Surface::BSpline(_)) || matches!(*sup[1], Surface::BSpline(_)) => {
                Some((a, b, [off[0].to_bits(), off[1].to_bits()], [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]))
            }
            _ => None,
        };
        if let Some(k) = memo_key {
            if let Some(r) = PROJECT_MEMO.with(|m| m.borrow().get(&k).copied()) {
                return r;
            }
        }
        // (a B-spline's fingerprint is its key)
        let fps = [0, 1].map(|k| if matches!(*sup[k], Surface::BSpline(_)) { keys[k] } else { None });
        let mut r = Self::project_offsets_search_fp(sup, fps, off, p, false);
        if r.is_none() && (0..2).any(|k| matches!(*sup[k], Surface::BSpline(_)) && off[k] != 0.0) {
            r = Self::project_offsets_search_fp(sup, fps, off, p, true);
        }
        if let Some(k) = memo_key {
            PROJECT_MEMO.with(|m| {
                let mut m = m.borrow_mut();
                if m.len() >= 1 << 20 {
                    m.clear();
                }
                m.insert(k, r);
            });
        }
        r
    }

    /// Whether the search for the ball's centres leaves the points of the spine's chart, which are on the locus, by more
    /// than the reader accepts: the blend it gives is another one of the same two supports.
    fn off_chart(&mut self, si: usize) -> bool {
        let IrSurface::Blend { supports: [Some(a), Some(b)], support_plus, spine: Some(sc), range, .. } = self.ir.surfaces[si].geom else { return false };
        let IrCurve::Intersection { pts, .. } = &self.ir.curves[sc].geom else { return false };
        let (Ok(sa), Ok(sb)) = (self.support(a), self.support(b)) else { return false };
        let sup = [sa, sb];
        let keys = Self::supports_keys(&sup);
        let off = [0, 1].map(|k| range[k] * SCALE * if support_plus[k] { 1.0 } else { -1.0 });
        off.iter().all(|o| *o != 0.0) && pts.iter().any(|q| {
            let q = pt(*q);
            Self::project_offsets_keyed(&sup, keys, off, q).is_none_or(|c| c.dist(q) > MAX_APPROX_MM)
        })
    }

    /// Where a ball about `q` touches `sup`, its centre `off` along the normal there, or comes nearest to touching it, by
    /// `miss` at most: from `hint` when that leads to such a point, or else the nearest point of `sup`, or the best of the
    /// starts all over it ([`Self::far_foot`]).
    fn ball_contact(sup: &Surface, off: f64, q: Vec3, hint: Option<(f64, f64)>, fp: Option<u64>, miss: f64) -> Option<(f64, f64)> {
        if !matches!(sup, Surface::BSpline(_)) {
            let (u, v, _) = Self::blend_foot_near(sup, off, q, None, fp);
            return ((sup.eval(u, v) + sup.normal(u, v).normalize() * off).dist(q) <= miss).then_some((u, v));
        }
        let from = |h: (f64, f64)| Self::nearest_on_offset(sup, off, q, h.0, h.1).filter(|c| c.2 <= miss).map(|c| (c.0, c.1));
        hint.and_then(from).or_else(|| Self::far_foot(sup, off, q, None).map(|f| (f.0, f.1))).or_else(|| {
            let (u, v, _) = Self::blend_foot_near(sup, off, q, None, fp);
            from((u, v))
        })
    }

    /// The ball's centre on the locus of the two supports nearest `p`, `within` that of it, and its contacts: Newton steps
    /// from `p` straight across the locus, on the contacts found first (from each of `hints` in turn, those of balls nearby,
    /// until one leads there) and followed from there.
    fn ball_near(sup: &[Rc<Surface>; 2], fps: [Option<u64>; 2], off: [f64; 2], p: Vec3, hints: &[[(f64, f64); 2]], within: f64) -> Option<(Vec3, [(f64, f64); 2])> {
        let from = |hint: Option<[(f64, f64); 2]>| -> Option<(Vec3, [(f64, f64); 2])> {
            let mut at = [(0.0, 0.0); 2];
            for k in 0..2 {
                at[k] = Self::ball_contact(&sup[k], off[k], p, hint.map(|h| h[k]), fps[k], within)?;
            }
            let mut c = p;
            for _ in 0..30 {
                let mut n = [Vec3::new(0.0, 0.0, 0.0); 2];
                let mut d = [0.0; 2];
                for k in 0..2 {
                    let (u, v) = at[k];
                    n[k] = sup[k].normal(u, v).normalize();
                    d[k] = (c - sup[k].eval(u, v)).dot(n[k]) - off[k];
                }
                // the shortest step onto both offset tangent planes
                let g = n[0].dot(n[1]);
                let det = 1.0 - g * g;
                if !(det > 1e-8) {
                    return None;
                }
                let step = n[0] * (-(d[0] - g * d[1]) / det) + n[1] * (-(d[1] - g * d[0]) / det);
                c = c + step;
                if !(c.dist(p) <= within) {
                    return None;
                }
                for k in 0..2 {
                    at[k] = Self::ball_contact(&sup[k], off[k], c, Some(at[k]), fps[k], within)?;
                }
                if step.len() < 1e-9 * (1.0 + c.len()) {
                    let on = (0..2).all(|k| {
                        let (u, v) = at[k];
                        (sup[k].eval(u, v) + sup[k].normal(u, v).normalize() * off[k]).dist(c) <= 1e-5 * (1.0 + off[k].abs())
                    });
                    return on.then_some((c, at));
                }
            }
            None
        };
        hints.iter().find_map(|h| from(Some(*h))).or_else(|| from(None))
    }

    /// Content key of a support for [`Self::project_offsets`]'s memo: the fingerprint of a B-spline, a hash of the
    /// parameters of a plane, cylinder, cone, sphere or torus; `None` for any other surface.
    fn support_key(s: &Surface) -> Option<u64> {
        use std::hash::{Hash, Hasher};
        match s {
            Surface::BSpline(b) => Some(b.fingerprint()),
            Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } | Surface::Torus { .. } => {
                let mut h = std::collections::hash_map::DefaultHasher::new();
                format!("{s:?}").hash(&mut h);
                Some(h.finish())
            }
            _ => None,
        }
    }

    fn project_offsets_search(sup: &[Rc<Surface>; 2], off: [f64; 2], p: Vec3, far: bool) -> Option<Vec3> {
        Self::project_offsets_search_fp(sup, [Self::fp_of(&sup[0]), Self::fp_of(&sup[1])], off, p, far)
    }

    fn project_offsets_search_fp(sup: &[Rc<Surface>; 2], fps: [Option<u64>; 2], off: [f64; 2], p: Vec3, far: bool) -> Option<Vec3> {
        let mut hint: [Option<(f64, f64)>; 2] = [None, None];
        let mut c = p;
        // the first foot on each support is the global closest point; the iteration moves the centre a little each
        // round, so the later feet are found by Newton from the previous one (`closest_point_near` takes the global
        // search again whenever that foot is not a stationary point of the distance)
        let foot_of = |k: usize, q: Vec3, hint: &mut [Option<(f64, f64)>; 2]| -> (f64, f64, Vec3) {
            let r = Self::blend_foot(&sup[k], off[k], q, hint[k], fps[k], far);
            hint[k] = Some((r.0, r.1));
            r
        };
        // Alternating projection converges only linearly, slowly where the two offsets meet at a shallow angle (it
        // ran all 60 rounds on many spine points without settling). After a few rounds the centre is near the
        // locus: Newton steps on the two offset tangent planes there (as `project_meet`, but from feet found by
        // Newton near the previous ones) settle it in a few more. Abandoned for plain rounds when a step does not
        // reduce the residual or the planes are nearly parallel.
        // A centre is taken when each foot is at the offset along its normal and not much further off across it.
        let fits = |k: usize, c: Vec3, (foot, n): (Vec3, Vec3)| {
            !(((c - foot).dot(n) - off[k]).abs() > 1e-5 * (1.0 + off[k].abs()) || (c - foot).len() > off[k].abs() * 1.05 + 1e-6)
        };
        const ALT_ROUNDS: usize = 4;
        let mut newton = true;
        let mut stepped = false;
        let mut prev_res = f64::INFINITY;
        let mut before = c;
        // the centre and feet where the Newton steps start, to take the plain rounds up again from there
        let mut resume = (c, hint);
        let mut first = 0;
        let feet = loop {
            for round in first..60 {
                let c0 = c;
                if newton && round >= ALT_ROUNDS {
                    if round == ALT_ROUNDS {
                        resume = (c, hint);
                    }
                    let mut f = [Vec3::new(0.0, 0.0, 0.0); 2];
                    let mut n = f;
                    for k in 0..2 {
                        let (u, v, foot) = foot_of(k, c, &mut hint);
                        let nn = sup[k].normal(u, v);
                        if nn.len() < 1e-12 {
                            return None;
                        }
                        f[k] = foot;
                        n[k] = nn.normalize();
                    }
                    let (d0, d1) = (n[0].dot(c - f[0]) - off[0], n[1].dot(c - f[1]) - off[1]);
                    let res = d0.abs().max(d1.abs());
                    if res < 1e-12 * (1.0 + c.len()) {
                        break;
                    }
                    let g = n[0].dot(n[1]);
                    let det = 1.0 - g * g;
                    if det < 1e-10 || !(res < prev_res) {
                        // back to the centre before the step that did not help, and on by plain rounds
                        newton = false;
                        c = before;
                        continue;
                    }
                    prev_res = res;
                    before = c;
                    stepped = true;
                    c = c + n[0] * ((-d0 + g * d1) / det) + n[1] * ((-d1 + g * d0) / det);
                    if c.dist(c0) < 1e-10 {
                        break;
                    }
                    continue;
                }
                for k in 0..2 {
                    let (u, v, foot) = foot_of(k, c, &mut hint);
                    let n = sup[k].normal(u, v);
                    if n.len() < 1e-12 {
                        return None;
                    }
                    c = foot + n.normalize() * off[k];
                }
                if c.dist(c0) < 1e-10 {
                    break;
                }
            }
            let mut feet = [(Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 0.0)); 2];
            let mut edge = [false; 2];
            for k in 0..2 {
                let (u, v, foot) = foot_of(k, c, &mut hint);
                feet[k] = (foot, sup[k].normal(u, v).normalize());
                let ((u0, u1), (v0, v1)) = sup[k].domain();
                edge[k] = [(u, u0, u1), (v, v0, v1)].iter().any(|&(t, a, b)| a.is_finite() && b.is_finite() && (t - a).abs().min((b - t).abs()) <= 1e-12 * (b - a).abs().max(1.0));
            }
            // Newton settles on the locus of the two offset tangent planes. Where a foot is held at the edge of a
            // support's domain those planes run on past the edge, and the centre found is not one the ball reaches: the
            // foot is then not square under it (a foot found square under the centre is so to about 1e-13, these are off
            // by 1e-7 and more). Such an answer is not taken: the plain rounds go on from where the Newton steps began,
            // as they did before there were any (unless the answer fails the test below anyway, as it mostly does
            // there, and the plain rounds would crawl along the edge to no use).
            let across = |k: usize| {
                let (foot, n) = feet[k];
                (c - foot - n * (c - foot).dot(n)).len()
            };
            if stepped && (0..2).any(|k| edge[k] && across(k) > 1e-9 * (1.0 + off[k].abs())) {
                if !(0..2).all(|k| fits(k, c, feet[k])) {
                    return None; // refused by the plain rounds' own test as well: no search again for it
                }
                (c, hint) = resume;
                newton = false;
                stepped = false;
                first = ALT_ROUNDS;
                continue;
            }
            break feet;
        };
        (0..2).all(|k| fits(k, c, feet[k])).then_some(c)
    }

    /// [`Self::project_offsets`] by Newton steps on the two (offset) tangent planes: quadratic where the supports cross
    /// at a shallow angle, which alternating projection approaches too slowly to settle.
    fn project_meet(sup: &[Rc<Surface>; 2], off: [f64; 2], p: Vec3) -> Option<Vec3> {
        let mut c = p;
        for _ in 0..40 {
            let mut f = [Vec3::new(0.0, 0.0, 0.0); 2];
            let mut n = f;
            for k in 0..2 {
                let (u, v, foot) = sup[k].closest_point(c);
                let nn = sup[k].normal(u, v);
                if nn.len() < 1e-12 {
                    return None;
                }
                f[k] = foot;
                n[k] = nn.normalize();
            }
            let (d0, d1) = (n[0].dot(c - f[0]) - off[0], n[1].dot(c - f[1]) - off[1]);
            if d0.abs().max(d1.abs()) < 1e-10 * (1.0 + c.len()) {
                break;
            }
            let g = n[0].dot(n[1]);
            let det = 1.0 - g * g;
            if det < 1e-10 {
                return None; // tangent supports: no transversal meeting point
            }
            let a = (-d0 + g * d1) / det;
            let b = (-d1 + g * d0) / det;
            c = c + n[0] * a + n[1] * b;
            if !(c.dist(p) < 1e3) {
                return None;
            }
        }
        for k in 0..2 {
            let (u, v, foot) = sup[k].closest_point(c);
            let n = sup[k].normal(u, v).normalize();
            if ((c - foot).dot(n) - off[k]).abs() > 1e-6 * (1.0 + c.len() + off[k].abs()) || (c - foot).len() > off[k].abs() * 1.05 + 1e-6 * (1.0 + c.len()) {
                return None;
            }
        }
        Some(c)
    }

    /// The direction of the intersection of two surfaces at the point `c` of it: across both normals, so the same way all
    /// along one curve, and the other way on the far side of a groove it runs along and back. (Not a unit vector: it
    /// vanishes where the surfaces touch.)
    fn across(sup: &[Rc<Surface>; 2], c: Vec3) -> Vec3 {
        let n = [0, 1].map(|k| {
            let (u, v, _) = sup[k].closest_point(c);
            sup[k].normal(u, v).normalize()
        });
        n[0].cross(n[1])
    }

    /// The intersection of two surfaces walked from the point `a` of it to the point `b`, `way` (1 or -1) times
    /// [`Self::across`]: the points between them, or `None` when the walk does not come to `b` within `most` mm.
    fn walk(sup: &[Rc<Surface>; 2], a: Vec3, way: f64, b: Vec3, most: f64) -> Option<Vec<Vec3>> {
        let tangent = |c: Vec3| Some(Self::across(sup, c)).filter(|t| t.len() > 1e-7).map(|t| t.normalize() * way);
        let top = 0.25 * a.dist(b).max(0.02 * most);
        let (mut c, mut d, mut step, mut gone, mut out) = (a, tangent(a)?, top, 0.0, vec![]);
        while gone < most && out.len() < 3000 {
            let to = b - c;
            if to.len() <= 1.5 * step && to.dot(d) > 0.8 * to.len() {
                return Some(out);
            }
            let next = Self::project_meet(sup, [0.0, 0.0], c + d * step).filter(|q| q.dist(c + d * step) <= 0.2 * step && sup.iter().all(|s| s.distance(*q) <= 1e-6 * (1.0 + q.len())));
            // (a turn of the curve is followed in steps short enough for its direction to change by a little at each)
            match next.and_then(|q| tangent(q).map(|t| (q, t))).filter(|(_, t)| t.dot(d) > 0.9) {
                Some((q, t)) => {
                    gone += c.dist(q);
                    (c, d) = (q, t);
                    out.push(q);
                    step = (1.5 * step).min(top);
                }
                None => {
                    step *= 0.5;
                    if step < 1e-5 {
                        return None;
                    }
                }
            }
        }
        None
    }

    /// The point of the ball-centre locus midway between the two centres `ca` and `cb` of it: in the plane through the
    /// middle of their chord square to it, by Newton on the two offset tangent planes and that plane. The feet on a
    /// spline support are followed from those at `ca`: where the ball touches it on the far side (a radius past the
    /// support's own curvature), the nearest point to a centre off the locus is not the ball's foot, and projecting the
    /// chord's middle ([`Self::project_offsets`]) slides along the locus past `ca` or `cb`.
    fn locus_across(sup: &[Rc<Surface>; 2], off: [f64; 2], ca: Vec3, cb: Vec3) -> Option<Vec3> {
        let (m, t) = (ca.lerp(cb, 0.5), (cb - ca).normalize());
        let at_ca = [0, 1].map(|k| Self::blend_foot(&sup[k], off[k], ca, None, Self::fp_of(&sup[k]), true));
        let mut uv = [(at_ca[0].0, at_ca[0].1), (at_ca[1].0, at_ca[1].1)];
        let mut c = m;
        for _ in 0..40 {
            let mut n = [t; 2];
            let mut d = [0.0; 2];
            for k in 0..2 {
                uv[k] = if matches!(*sup[k], Surface::BSpline(_)) {
                    let f = Self::nearest_on_offset(&sup[k], off[k], c, uv[k].0, uv[k].1)?;
                    (f.0, f.1)
                } else {
                    let f = Self::blend_foot(&sup[k], off[k], c, None, None, true);
                    (f.0, f.1)
                };
                n[k] = sup[k].normal(uv[k].0, uv[k].1).normalize();
                d[k] = n[k].dot(c - sup[k].eval(uv[k].0, uv[k].1)) - off[k];
            }
            let det = n[0].dot(n[1].cross(t));
            if !(det.abs() >= 1e-6) {
                return None;
            }
            let step = (n[1].cross(t) * -d[0] + t.cross(n[0]) * -d[1] + n[0].cross(n[1]) * -t.dot(c - m)) / det;
            c = c + step;
            if !(c.dist(m) <= ca.dist(cb)) {
                return None;
            }
            if step.len() < 1e-10 {
                return Some(c);
            }
        }
        None
    }

    /// Cross-section arc points about `c` (n points, equal angle steps): `arcs` of the circle from `f0` to `f1`.
    fn blend_row(c: Vec3, f0: Vec3, f1: Vec3, n: usize, arcs: Arcs) -> Vec<Vec3> {
        let r = 0.5 * (c.dist(f0) + c.dist(f1));
        let xv = (f0 - c).normalize();
        let d1 = f1 - c;
        let yv = d1 - xv * d1.dot(xv);
        if yv.len() < 1e-7 * r {
            return vec![c + xv * r; n];
        }
        let yv = yv.normalize();
        let ang = d1.dot(yv).atan2(d1.dot(xv));
        if ang <= 1e-9 {
            return vec![c + xv * r; n];
        }
        let (from, to) = match arcs {
            Arcs::Past(w) => {
                let w = w.min(0.5 * (5.0 - ang / PI)).max(0.0); // the whole arc stays under 300 degrees
                (-w * ang, (1.0 + w) * ang)
            }
            Arcs::Window(a, b) => (0.5 * ang + a, 0.5 * ang + b),
        };
        (0..n).map(|k| {
            let a = from + (to - from) * k as f64 / (n - 1) as f64;
            c + xv * (r * a.cos()) + yv * (r * a.sin())
        }).collect()
    }

    /// The ball-centre locus between consecutive chart centres that lie more than two blend radii apart, followed in
    /// steps of about one radius: each step goes along the locus's tangent (across both supports' normals at their feet)
    /// and is projected back onto the locus. A chart with a large chordal error has its points far apart; the centre
    /// projected from a chord's midpoint where the locus bends slides along it, and the sections refined from such
    /// projections lap over each other. Where a step cannot be taken (no feet, no tangent, or it does not move on
    /// towards the next chart centre), that stretch keeps its two chart centres alone.
    fn march_locus(sup: &[Rc<Surface>; 2], keys: [Option<u64>; 2], off: [f64; 2], centres: &[Vec3], radius: f64) -> Option<Vec<Vec3>> {
        // the sections it would make, at most: none past [`MAX_MARCH`] (a long spine on a small ball would make millions)
        let planned: usize = centres.len() + centres.windows(2).map(|w| { let d = w[0].dist(w[1]); if d > 2.0 * radius { ((d / radius).ceil() as usize).min(64) - 1 } else { 0 } }).sum::<usize>();
        if planned > MAX_MARCH {
            return None;
        }
        let fps = [0, 1].map(|k| if matches!(*sup[k], Surface::BSpline(_)) { keys[k] } else { None });
        let tangent = |c: Vec3| -> Option<Vec3> {
            let n: Vec<Vec3> = (0..2).map(|k| {
                let (u, v, _) = Self::blend_foot(&sup[k], off[k], c, None, fps[k], true);
                sup[k].normal(u, v)
            }).collect();
            let t = n[0].cross(n[1]);
            (t.len() > 1e-9 * n[0].len() * n[1].len()).then(|| t.normalize())
        };
        let mut out: Vec<Vec3> = centres.first().copied().into_iter().collect();
        for w in centres.windows(2) {
            let (a, b) = (w[0], w[1]);
            let d = a.dist(b);
            if d > 2.0 * radius {
                let n = ((d / radius).ceil() as usize).min(64);
                let mut c = a;
                let mut walked = vec![];
                for k in 1..n {
                    let Some(t) = tangent(c) else { break };
                    let to = b - c;
                    let t = if t.dot(to) < 0.0 { -t } else { t };
                    let h = to.len() / (n - k + 1) as f64;
                    let Some(next) = Self::project_offsets_keyed(sup, keys, off, c + t * h) else { break };
                    // on towards b, by about the step, and still short of b
                    let s = next - c;
                    if !(s.dot(to) > 0.25 * h * to.len()) || s.len() > 2.0 * h || next.dist(b) >= c.dist(b) {
                        break;
                    }
                    walked.push(next);
                    c = next;
                }
                if walked.len() == n - 1 {
                    out.extend(walked);
                }
            }
            out.push(b);
        }
        Some(out)
    }

    /// How far the contact lines of a fitted rolling-ball blend are from its supports, at the quarter, half and three
    /// quarter points of every interval between its sections (`params`): the arc ends at v = w/(1+2w) and (1+w)/(1+2w)
    /// for the widening w, on support 0 and 1 (`swapped`: on 1 and 0). Infinite when a distance cannot be had.
    fn blend_contact_off(surf: &BSplineSurface, params: &[f64], sup: &[Rc<Surface>; 2], widen: f64, swapped: bool) -> f64 {
        let w = widen.max(0.0);
        let ((_, _), (v0, v1)) = surf.domain();
        let vf = [w / (1.0 + 2.0 * w), (1.0 + w) / (1.0 + 2.0 * w)].map(|f| v0 + (v1 - v0) * f);
        let on = if swapped { [1, 0] } else { [0, 1] };
        let fps = [0, 1].map(|k| Self::fp_of(&sup[k]));
        let mut worst = 0.0f64;
        // (the contact found last on each support is a start for the next: a point near enough by it needs no search of the whole
        // support, whose nearest point is no further)
        let mut last: [Option<(f64, f64)>; 2] = [None; 2];
        for win in params.windows(2) {
            for fr in [0.25, 0.5, 0.75] {
                let u = win[0] + (win[1] - win[0]) * fr;
                for e in 0..2 {
                    let p = surf.eval(u, vf[e]);
                    let k = on[e];
                    let near = last[k].map(|h| sup[k].closest_point_near_fp(p, h, fps[k])).filter(|q| q.2.dist(p) <= 0.1 * MAX_APPROX_MM);
                    let (a, b, q) = near.unwrap_or_else(|| sup[k].closest_point_fp(p, fps[k]));
                    last[k] = Some((a, b));
                    let d = q.dist(p);
                    if !d.is_finite() {
                        return f64::INFINITY;
                    }
                    worst = worst.max(d);
                }
            }
        }
        worst
    }

    /// Where the cross-section `row` (arc points at equal steps of v over [0, 1]) lies on `surf` between the sections
    /// at `ua` and `ub`: the u at which the surface's iso-u curve comes nearest the row (golden-section search on the
    /// squared distances at five of the row's points). Not the chord fraction of the row's centre between its
    /// neighbours: where the spine bends, that fraction is not the surface's own parameter there, and the distance
    /// measured at it is the parameter's error, which refining the sections hardly reduces.
    fn section_param(surf: &BSplineSurface, row: &[Vec3], ua: f64, ub: f64) -> f64 {
        let n = row.len();
        let ks = [0, n / 4, n / 2, (3 * n) / 4, n - 1];
        let f = |u: f64| ks.iter().map(|&k| surf.eval(u, k as f64 / (n - 1) as f64).dist2(row[k])).sum::<f64>();
        let g = 0.5 * (5f64.sqrt() - 1.0);
        let (mut a, mut b) = (ua, ub);
        let (mut x1, mut x2) = (b - g * (b - a), a + g * (b - a));
        let (mut f1, mut f2) = (f(x1), f(x2));
        for _ in 0..36 {
            if f1 <= f2 {
                b = x2;
                x2 = x1;
                f2 = f1;
                x1 = b - g * (b - a);
                f1 = f(x1);
            } else {
                a = x1;
                x1 = x2;
                f1 = f2;
                x2 = a + g * (b - a);
                f2 = f(x2);
            }
            if b - a <= 1e-12 * (1.0 + ub.abs()) {
                break;
            }
        }
        if f1 <= f2 { x1 } else { x2 }
    }

    /// A rolling-ball blend as an interpolated B-spline surface: u along the spine, v along the circular
    /// cross-section from the foot on support 0 to the foot on support 1 (swapped when the spine is reversed).
    /// The maximum deviation from the exact cross-sections between the sections is recorded.
    /// A blend on a chart spine that cannot be reproduced from the chart's own centres is tried again with the
    /// locus followed between them ([`Self::march_locus`]); the blends that read without it are built as before.
    fn blend_surface(&mut self, si: usize, arcs: Arcs) -> R<Surface> {
        let charted = match &self.ir.surfaces[si].geom {
            IrSurface::Blend { spine: Some(sc), .. } => matches!(self.ir.curves[*sc].geom, IrCurve::Intersection { .. }),
            _ => false,
        };
        // a blend whose centres, searched for, leave the chart is built with them held to it. (Asked first: it does not depend
        // on the surface, and building that by the search only to build it again was a third of the time of a body of a
        // thousand rounds.) The others as before; the ones that cannot be reproduced so are tried again with their sections
        // measured where the surface comes nearest them, then (on a chart spine) with the locus followed between the chart
        // points, and then held to the chart as well
        let mut held = false;
        if charted && self.off_chart(si) {
            held = true;
            if let Ok(s) = self.blend_surface_from(si, arcs, BlendTry { nearest: true, march: false, chart: true }) {
                return Ok(s);
            }
        }
        let mut first = None;
        let mut found = None;
        for (nearest, march) in [(false, false), (true, false), (true, true)] {
            if march && !charted {
                break;
            }
            match self.blend_surface_from(si, arcs, BlendTry { nearest, march, chart: false }) {
                Ok(s) => {
                    found = Some(s);
                    break;
                }
                Err(e) if first.is_none() && e.code != "geometry.invalid" => return Err(e),
                Err(e) => {
                    first.get_or_insert(e);
                }
            }
        }
        if charted && !held && found.is_none() {
            if let Ok(s) = self.blend_surface_from(si, arcs, BlendTry { nearest: true, march: false, chart: true }) {
                return Ok(s);
            }
        }
        if let Some(s) = found {
            return Ok(s);
        }
        let first = first.unwrap_or_else(|| gerr("no way to build a blend"));
        Err(first)
    }

    fn blend_surface_from(&mut self, si: usize, arcs: Arcs, how: BlendTry) -> R<Surface> {
        let BlendTry { nearest, march, chart } = how;
        #[cfg(test)]
        BLENDS_BUILT.with(|m| m.borrow_mut().push((si, chart)));
        let narc: usize = match arcs {
            Arcs::Past(w) => if w > 0.0 { 21 } else { 13 },
            Arcs::Window(a, b) => ((48.0 * (b - a) / TUBE_ARC).ceil() as usize).clamp(12, 48) + 1,
        };
        let node = &self.ir.surfaces[si];
        let IrSurface::Blend { supports, support_plus, spine, spine_plus, range, limits } = &node.geom else { unreachable!() };
        let nid = node.id;
        let (Some(a), Some(b)) = (supports[0], supports[1]) else { return Err(uerr(format!("blend #{nid}: a support is a blend boundary or a cliff edge"))) };
        let mut sup = [self.support(a)?, self.support(b)?];
        let sg = |p: bool| if p { 1.0 } else { -1.0 };
        let mut off = [range[0] * SCALE * sg(support_plus[0]), range[1] * SCALE * sg(support_plus[1])];
        let expect = range[0].abs().max(range[1].abs()) * SCALE;
        for (k, s) in [a, b].into_iter().enumerate() {
            if matches!(self.ir.surfaces[s].geom, IrSurface::Blend { range: [0.0, 0.0], .. }) {
                off[k] = expect - EDGE_PIPE; // out from the edge
            }
        }
        let sci = spine.ok_or_else(|| gerr(format!("blend #{nid} without spine")))?;
        // a chart point is on the locus to the chart's chordal error
        let mut held = 0.0;
        let mut balls = Rc::new(Balls { asked_on: sup.clone(), on: sup.clone(), found: Default::default(), asked: Default::default() });
        if let (true, IrCurve::Intersection { pts, chordal, .. }) = (chart, &self.ir.curves[sci].geom) {
            held = (2.0 * chordal * SCALE).max(MAX_APPROX_MM);
            let known = self.balls.get(&si).filter(|b| (0..2).all(|k| Rc::ptr_eq(&b.asked_on[k], &sup[k]))).cloned();
            let known = match known {
                Some(known) => {
                    // (a tube taken for a support is part of this blend each time it is built: see [`Self::retake`])
                    for (k, s) in [a, b].into_iter().enumerate() {
                        if !Rc::ptr_eq(&known.on[k], &known.asked_on[k]) {
                            self.tube(s)?;
                        }
                    }
                    known
                }
                None => {
                    let at: Vec<Vec3> = pts.iter().map(|q| pt(*q)).collect();
                    let on = [self.support_at(a, off[0], &at)?, self.support_at(b, off[1], &at)?];
                    let b = Rc::new(Balls { asked_on: sup.clone(), on, found: Default::default(), asked: Default::default() });
                    self.balls.insert(si, b.clone());
                    b
                }
            };
            sup = known.on.clone();
            balls = known;
        }
        let keys = Self::supports_keys(&sup);
        let fps = [0, 1].map(|k| if matches!(*sup[k], Surface::BSpline(_)) { keys[k] } else { None });
        // held to the chart, every ball starts from the contacts of the nearest ones found before it (more than one: across
        // the seam of a closed support only the ones on the far side lead to it)
        let centre = |p: Vec3, within: f64| -> Option<Vec3> {
            if !chart {
                return Self::project_offsets_keyed(&sup, keys, off, p);
            }
            let ask = [p.x.to_bits(), p.y.to_bits(), p.z.to_bits(), within.to_bits()];
            if let Some(c) = balls.asked.borrow().get(&ask) {
                return *c;
            }
            let mut near: Vec<(f64, [(f64, f64); 2])> = balls.found.borrow().iter().map(|b| (b.0.dist(p), b.1)).collect();
            if near.len() > 4 {
                near.select_nth_unstable_by(3, |a, b| a.0.total_cmp(&b.0));
                near.truncate(4);
            }
            near.sort_by(|a, b| a.0.total_cmp(&b.0));
            let hints: Vec<_> = near.into_iter().map(|b| b.1).collect();
            let b = Self::ball_near(&sup, fps, off, p, &hints, within);
            balls.asked.borrow_mut().insert(ask, b.map(|b| b.0));
            balls.found.borrow_mut().extend(b);
            b.map(|b| b.0)
        };
        let swap = !*spine_plus;
        // spine centres
        let mut centres: Vec<Vec3> = vec![];
        let mut analytic: Option<(Curve, f64, f64)> = None;
        // how far the chart runs on, at either end, to its next point past the end of a support
        let mut beyond = [0.0; 2];
        match &self.ir.curves[sci].geom {
            IrCurve::Intersection { pts, .. } => {
                let mut kept: Vec<usize> = vec![];
                for (i, q) in pts.iter().enumerate() {
                    if let Some(c) = centre(pt(*q), held) {
                        kept.push(i);
                        if centres.last().is_none_or(|l| l.dist(c) > 1e-9) {
                            centres.push(c);
                        }
                    }
                }
                if let (Some(&i), Some(&j)) = (kept.first(), kept.last()) {
                    let gap = |a: usize, b: usize| pt(pts[a]).dist(pt(pts[b]));
                    beyond = [if i > 0 { gap(i - 1, i) } else { 0.0 }, if j + 1 < pts.len() { gap(j, j + 1) } else { 0.0 }];
                }
                if march && expect > 0.0 {
                    centres = Self::march_locus(&sup, keys, off, &centres, expect).ok_or_else(|| gerr(format!("blend #{nid}: its spine is too long for its radius to be followed in at most {MAX_MARCH} sections")))?;
                }
            }
            _ => {
                let fc = self.curve(sci)?;
                let curve = fc.curve.clone();
                let (mut t0, mut t1) = curve.range();
                if let (Some(l0), Some(l1)) = (limits[0], limits[1]) {
                    let (mut ta, mut tb) = (curve.closest_param(pt(l0)), curve.closest_param(pt(l1)));
                    if let Some(per) = fc.period {
                        // the limits run along the spine's own direction: against the carrier's parameter when the
                        // curve is stored reversed, so the arc is the one from l1 round to l0 (not the complement)
                        if !fc.dir_inc {
                            std::mem::swap(&mut ta, &mut tb);
                        }
                        if tb <= ta {
                            tb += per;
                        }
                    }
                    t0 = ta;
                    t1 = tb;
                } else if !t0.is_finite() || !t1.is_finite() {
                    t0 = -1000.0;
                    t1 = 1000.0;
                }
                for i in 0..=64 {
                    centres.push(curve.eval(t0 + (t1 - t0) * i as f64 / 64.0));
                }
                analytic = Some((curve, t0, t1));
            }
        }
        if centres.len() < 2 {
            return Err(gerr(format!("blend #{nid}: spine too short")));
        }
        let feet_of = |c: Vec3| -> Option<(Vec3, Vec3)> {
            let f = if chart {
                let known = balls.found.borrow().iter().rev().find(|b| b.0 == c).map(|b| b.1)?;
                [0, 1].map(|k| sup[k].eval(known[k].0, known[k].1))
            } else {
                [0, 1].map(|k| Self::blend_foot(&sup[k], off[k], c, None, fps[k], true).2)
            };
            let (f0, f1) = if swap { (f[1], f[0]) } else { (f[0], f[1]) };
            let (r0, r1) = (c.dist(f0), c.dist(f1));
            let ok = (r0 - r1).abs() <= 0.02 * r0.max(r1) + 1e-9 && (expect == 0.0 || ((r0 - expect).abs() <= 0.02 * expect && (r1 - expect).abs() <= 0.02 * expect));
            ok.then_some((f0, f1))
        };
        // longest run of valid cross-sections
        let flags: Vec<Option<(Vec3, Vec3)>> = centres.iter().map(|&c| feet_of(c)).collect();
        let (mut best, mut i) = ((0usize, 0usize), 0usize);
        while i < flags.len() {
            if flags[i].is_some() {
                let mut j = i;
                while j < flags.len() && flags[j].is_some() {
                    j += 1;
                }
                if j - i > best.1 - best.0 {
                    best = (i, j);
                }
                i = j;
            } else {
                i += 1;
            }
        }
        let nvalid = best.1 - best.0;
        if nvalid < 2 || (nvalid as f64) < 0.5 * flags.len() as f64 {
            return Err(gerr(format!("blend #{nid}: support feet are not at the blend radius along the spine ({nvalid} of {} cross-sections valid)", flags.len())));
        }
        // entries: (centre, row, spine fraction)
        type Entry = (Vec3, Vec<Vec3>, f64);
        let nsamp = flags.len();
        let mut entries: Vec<(Vec3, Vec<Vec3>, f64)> = (best.0..best.1).map(|i| {
            let (f0, f1) = flags[i].unwrap();
            (centres[i], Self::blend_row(centres[i], f0, f1, narc, arcs), i as f64 / (nsamp - 1) as f64)
        }).collect();
        entries.dedup_by(|b, a| a.0.dist(b.0) <= 1e-10);
        // the chart of an intersection spine is within its chordal error of the curve, and its end points are put back
        // onto the ball-centre locus, so the faces on the blend can run on a little past the last cross-section:
        // continue the spine past both ends (a quarter radius at a time, up to one radius) while the ball still
        // touches both supports. A closed spine (its chart ends where it starts: the blend runs all the way round) has no
        // ends to continue: sections added past the closing point would lap the surface over itself, it would no longer
        // close, and the band between the face's two rim loops would get no seam
        let closed_spine = entries.len() >= 4 && entries[0].0.dist(entries[entries.len() - 1].0) <= 1e-6;
        if analytic.is_none() && entries.len() >= 2 && expect > 0.0 && !closed_spine {
            for front in [false, true] {
                let n = entries.len();
                let step = 0.25 * expect;
                // the direction to continue in, from the end section and the first one a little way in (the chart's
                // terminator and its first point can be a fraction of a micrometre apart, and the chord between them
                // points anywhere: on a tightly curved spine the sections added along it ran back over the blend)
                let last = if front { entries[0].0 } else { entries[n - 1].0 };
                let inward: Vec<Vec3> = if front { entries.iter().skip(1).map(|e| e.0).collect() } else { entries.iter().rev().skip(1).map(|e| e.0).collect() };
                let prev = inward.iter().copied().find(|p| p.dist(last) > 0.05 * step).unwrap_or(inward[0]);
                let mut last = last;
                let mut d = (last - prev).normalize();
                let mut more: Vec<Entry> = vec![];
                // the spine can be part of a small closed curve (a round about a post): the sections stop short of the ones
                // that are there already, all but those within `step` of the end that is continued
                let there: Vec<Vec3> = if front { entries.iter().map(|e| e.0).collect() } else { entries.iter().rev().map(|e| e.0).collect() };
                let laps = |more: &[Entry], c: Vec3, step: f64| {
                    let path: Vec<Vec3> = more.iter().rev().map(|e| e.0).chain(there.iter().copied()).collect();
                    let mut gone = 0.0;
                    path.windows(2).any(|w| {
                        let len = w[0].dist(w[1]);
                        let t = ((c - w[0]).dot(w[1] - w[0]) / (len * len)).clamp(0.0, 1.0);
                        let back = gone + t * len;
                        gone += len;
                        back > 2.0 * step && w[0].lerp(w[1], t).dist(c) < step
                    })
                };
                if chart {
                    // held to the chart: on towards its next point, where that is past the end of a support, for as long as
                    // the ball touches both, and one radius more. (Past the end of a support the ball can be found
                    // elsewhere on it: a section is taken only near where it is expected, and with one halfway to it.)
                    let total = beyond[if front { 0 } else { 1 }] + expect;
                    let mut step = (0.25 * expect).max(total / 24.0);
                    let mut gone = 0.0;
                    while gone < total && more.len() < 48 && step >= 0.02 * expect {
                        let next = centre(last + d * step, 0.5 * step).filter(|c| (*c - last).dot(d) >= 0.1 * step && centre(last.lerp(*c, 0.5), 0.5 * last.dist(*c)).is_some());
                        if next.is_some_and(|c| laps(&more, c, step)) {
                            break;
                        }
                        let Some((c, (f0, f1))) = next.and_then(|c| feet_of(c).map(|f| (c, f))) else {
                            step *= 0.5;
                            continue;
                        };
                        more.push((c, Self::blend_row(c, f0, f1, narc, arcs), if front { 0.0 } else { 1.0 }));
                        gone += last.dist(c);
                        d = (c - last).normalize();
                        last = c;
                    }
                }
                for _ in 0..if chart { 0 } else { 4 } {
                    let Some(c) = centre(last + d * step, step) else { break };
                    let Some((f0, f1)) = feet_of(c) else { break };
                    if (c - last).dot(d) < 0.1 * step || laps(&more, c, step) {
                        break;
                    }
                    more.push((c, Self::blend_row(c, f0, f1, narc, arcs), if front { 0.0 } else { 1.0 }));
                    last = c;
                }
                if front {
                    more.reverse();
                    entries.splice(0..0, more);
                } else {
                    entries.extend(more);
                }
            }
        }
        // the natural normal of a rolling-ball blend points away from the ball's centre: v runs so that du x dv does
        let outward = |ents: &[(Vec3, Vec<Vec3>, f64)]| -> Option<bool> {
            if ents.len() < 2 {
                return None;
            }
            let i = ents.len() / 2;
            let (a, b) = (i.saturating_sub(1), (i + 1).min(ents.len() - 1));
            let du = ents[b].0 - ents[a].0;
            let m = narc / 2;
            let dv = ents[i].1[m + 1] - ents[i].1[m - 1];
            let d = du.cross(dv).dot(ents[i].1[m] - ents[i].0);
            (d.abs() > 0.0).then_some(d > 0.0)
        };
        let flip_v = outward(&entries) == Some(false);
        if flip_v {
            for e in entries.iter_mut() {
                e.1.reverse();
            }
        }
        let build = |ents: &[(Vec3, Vec<Vec3>, f64)]| -> R<(BSplineSurface, Vec<f64>)> {
            let mut u = vec![0.0];
            for k in 1..ents.len() {
                u.push(u[k - 1] + ents[k - 1].0.dist(ents[k].0));
            }
            let grid: Vec<Vec<Vec3>> = ents.iter().map(|e| e.1.clone()).collect();
            let v: Vec<f64> = (0..narc).map(|k| k as f64 / (narc - 1) as f64).collect();
            let s = fit::grid_surface(&grid, &u, &v, 3, 3).map_err(|e| gerr(format!("blend #{nid}: surface fit failed: {e}")))?;
            Ok((s, u))
        };
        // How far the surface is from the exact cross-section in the middle of each interval between two sections (the
        // largest), and the sections to insert there. An interval whose middle section cannot be found (no centre on the
        // locus near its middle, or no feet at the radius) is not measured: it counts as infinitely far off, so a blend is
        // never taken on intervals no one has looked at. (Coincident sections have no interval between them.)
        let measure = |surf: &BSplineSurface, params: &[f64], entries: &[Entry]| -> (f64, Vec<(usize, f64, Entry)>) {
            let mut inserts: Vec<(usize, f64, Entry)> = vec![];
            let mut round_worst = 0.0f64;
            for i in 0..entries.len() - 1 {
                let (ca, cb) = (entries[i].0, entries[i + 1].0);
                if ca.dist(cb) < 1e-7 {
                    continue;
                }
                let m = ca.lerp(cb, 0.5);
                let tm = 0.5 * (entries[i].2 + entries[i + 1].2);
                let q = match &analytic {
                    Some((c, t0, t1)) => Some(c.eval(t0 + (t1 - t0) * tm)),
                    None => centre(m, 0.5 * ca.dist(cb)),
                };
                let between = |q: &Vec3| !(q.dist(m) > 0.5 * ca.dist(cb) || q.dist(ca) < 1e-9 || q.dist(cb) < 1e-9);
                let q = q.filter(between).or_else(|| if analytic.is_none() && !chart { Self::locus_across(&sup, off, ca, cb).filter(between) } else { None });
                let Some(q) = q else {
                    round_worst = f64::INFINITY;
                    continue;
                };
                let Some((f0, f1)) = feet_of(q) else {
                    round_worst = f64::INFINITY;
                    continue;
                };
                let mut row = Self::blend_row(q, f0, f1, narc, arcs);
                if flip_v {
                    row.reverse();
                }
                // at the section's chord fraction between its neighbours; when retried (`nearest`), also where the surface
                // comes nearest it (`section_param`), whichever is nearer. (The search only where the difference can
                // matter: a section within a hundredth of the tolerance at its chord fraction is within it.)
                let off_at = |um: f64| (0..narc).map(|k| surf.eval(um, k as f64 / (narc - 1) as f64).dist(row[k])).fold(0.0f64, f64::max);
                let chord_u = {
                    let d = cb - ca;
                    let fr = ((q - ca).dot(d) / d.len2()).clamp(0.0, 1.0);
                    params[i] + fr * (params[i + 1] - params[i])
                };
                let at_chord = off_at(chord_u);
                let worst = if nearest && at_chord > 0.01 * MAX_APPROX_MM { at_chord.min(off_at(Self::section_param(surf, &row, params[i], params[i + 1]))) } else { at_chord };
                round_worst = round_worst.max(worst);
                if worst > 2e-6 {
                    inserts.push((i, worst, (q, row, tm)));
                }
            }
            (round_worst, inserts)
        };
        let (mut surf, mut params) = build(&entries)?;
        let mut worst_final = f64::INFINITY;
        let mut measured = false;
        let mut prev_worst = f64::INFINITY;
        // refinement stops when a round no longer gains much (a quarter): where the sections stay further off than the
        // reader accepts, it goes on while a round still gains a little (near a crease of a support, where a spline
        // support has a double knot, the error only halves with each halving of the spacing)
        for (rounds, stall) in [(0..6, 0.75), (6..12, 0.95)] {
            if rounds.start > 0 && !(worst_final > MAX_APPROX_MM) {
                break;
            }
            // (measured where the surface is nearest: each stage refines at least once; the second is entered on the round
            // that stalled the first, which it would otherwise measure again and stop on at once, without a section added)
            if nearest {
                prev_worst = f64::INFINITY;
            }
            for round in rounds {
                if entries.len() >= 400 {
                    break;
                }
                let (round_worst, inserts) = measure(&surf, &params, &entries);
                worst_final = round_worst;
                measured = true;
                if inserts.is_empty() || (round > 0 && round_worst > stall * prev_worst) {
                    break;
                }
                prev_worst = round_worst;
                let mut inserts = inserts;
                inserts.sort_by(|a, b| b.1.total_cmp(&a.1));
                let room = 400usize.saturating_sub(entries.len());
                let mut chosen: Vec<_> = inserts.into_iter().take(room).collect();
                chosen.sort_by_key(|c| c.0);
                for (i, _, e) in chosen.into_iter().rev() {
                    entries.insert(i + 1, e);
                }
                let (s, p) = build(&entries)?;
                surf = s;
                params = p;
                measured = false;
            }
        }
        // the surface taken is the one measured last: when the refinement stopped on sections it added (or never ran, at
        // 400 sections or more), it is measured once more
        if !measured {
            worst_final = measure(&surf, &params, &entries).0;
        }
        if worst_final.is_infinite() {
            return Err(gerr(format!("blend #{nid}: the rolling-ball surface could not be measured between two of its sections (no cross-section of the ball found there)")));
        }
        if worst_final > MAX_APPROX_MM {
            return Err(gerr(format!("blend #{nid}: the rolling-ball surface could not be reproduced within {MAX_APPROX_MM} mm (best {worst_final:.3e} mm)")));
        }
        // and, checked apart from the sections: between every two of them, the surface's contact lines (the ends of the
        // ball's arc, inside the widened arc) are on the supports
        // (a window need not have them; it is built to the sections of the blend itself, and those are checked when it is)
        let contact = match arcs {
            Arcs::Past(w) => Self::blend_contact_off(&surf, &params, &sup, w, swap != flip_v),
            Arcs::Window(..) => 0.0,
        };
        if !(contact <= MAX_APPROX_MM) {
            return Err(gerr(format!("blend #{nid}: the rolling-ball surface's contact lines are {contact:.3e} mm off its supports")));
        }
        self.push_approx(Approx { what: format!("rolling-ball blend #{nid}{} ({} sections x {narc} arc points, cubic interpolation)", if arcs == Arcs::Past(0.0) { "" } else { " as a support" }, entries.len()), max_err_mm: worst_final });
        Ok(Surface::BSpline(Box::new(surf)))
    }

    // ------------------------------------------------------------ vertices / edges
    fn vertex(&mut self, vi: usize) -> (VertexId, Vec3) {
        if let Some(v) = self.verts.get(&vi) {
            return *v;
        }
        let (p, tol) = self.vertex_position(vi);
        let id = self.body.add_vertex(p);
        self.body.vertices[id.idx()].tol = tol;
        self.verts.insert(vi, (id, p));
        (id, p)
    }

    /// Where a vertex is put, and its tolerance (mm, 0 = exact). A tolerant vertex (one with a stored tolerance) can be off
    /// the curves that meet there by up to its tolerance. When those curves come together at one point (their nearest
    /// points to the stored position agree to within [`on_curve`]), the vertex goes to that point and is exact; otherwise
    /// it stays where the file puts it and keeps the file's tolerance, as long as every curve passes within it. A tolerance
    /// larger than a valid body may have ([`MAX_APPROX_MM`]) is not needed where the curves come nearer to each other than
    /// that somewhere else within it: the vertex goes to the point nearest them all.
    fn vertex_position(&mut self, vi: usize) -> (Vec3, f64) {
        let v = &self.ir.vertices[vi];
        let p = pt(v.p);
        let Some(tol) = v.tol.map(|t| t * SCALE) else { return (p, 0.0) };
        if self.vedges.is_none() {
            let mut m: HashMap<usize, Vec<usize>> = HashMap::new();
            for (k, e) in self.ir.edges.iter().enumerate() {
                for w in [e.start, e.end].into_iter().flatten() {
                    let l = m.entry(w).or_default();
                    if !l.contains(&k) {
                        l.push(k);
                    }
                }
            }
            self.vedges = Some(m);
        }
        let es = self.vedges.as_ref().and_then(|m| m.get(&vi)).cloned().unwrap_or_default();
        let mut feet: Vec<Vec3> = vec![];
        let mut on: Vec<Curve> = vec![];
        for ei in es {
            let e = &self.ir.edges[ei];
            let Some(ci) = e.curve.or(e.fin_curve) else { return (p, 0.0) };
            // (an SP-curve on a blend is placed by its vertices, not they by it)
            if self.sp_on_blend(ci) {
                continue;
            }
            let Ok(fc) = self.curve(ci) else { return (p, 0.0) };
            let t = fc.curve.closest_param(p);
            feet.push(fc.curve.eval(t));
            on.push(fc.curve.clone());
        }
        let worst = feet.iter().map(|f| f.dist(p)).fold(0.0, f64::max);
        // on its curves to well within what the validator accepts at model tolerance 1e-6 (1e-5 (1 + |p|) mm): exact;
        // our own carriers (fitted intersection curves) may add up to `geo_tol` to the file's gap
        if feet.is_empty() || worst <= on_curve(p) || worst > tol + geo_tol(p) {
            return (p, 0.0);
        }
        let m = feet.iter().fold(Vec3::new(0.0, 0.0, 0.0), |a, f| a + *f) * (1.0 / feet.len() as f64);
        if feet.iter().all(|f| f.dist(m) <= on_curve(m)) {
            return (m, 0.0);
        }
        if tol > MAX_APPROX_MM {
            let (q, d) = Self::nearest_all(&on, m);
            if q.dist(p) <= tol && d <= MAX_APPROX_MM {
                return (q, if d <= on_curve(q) { 0.0 } else { d * (1.0 + 1e-6) });
            }
        }
        (p, tol.max(worst * (1.0 + 1e-9)))
    }

    /// The point nearest all of `curves` (least squares, from `x` on), and how far the furthest of them is from it.
    fn nearest_all(curves: &[Curve], mut x: Vec3) -> (Vec3, f64) {
        let furthest = |x: Vec3| curves.iter().map(|c| c.eval(c.closest_param(x)).dist(x)).fold(0.0, f64::max);
        let mut best = (x, furthest(x));
        for _ in 0..30 {
            // each curve is its tangent line near its nearest point, or that point where it ends there
            let ax = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0)];
            let (mut m, mut g) = (ax.map(|a| a * 1e-9), Vec3::new(0.0, 0.0, 0.0));
            for c in curves {
                let t = c.closest_param(x);
                let (f, d) = (c.eval(t), c.deriv(t).normalize());
                let (t0, t1) = c.range();
                let ends = !matches!(c, Curve::Line { .. }) && (t - t0).min(t1 - t) <= 1e-9 * (t1 - t0);
                let across = |v: Vec3| if ends { v } else { v - d * v.dot(d) };
                for k in 0..3 {
                    m[k] = m[k] + across(ax[k]);
                }
                g = g + across(f - x);
            }
            let det = m[0].dot(m[1].cross(m[2]));
            if !(det.abs() > 1e-24) {
                break;
            }
            let step = Vec3::new(g.dot(m[1].cross(m[2])), m[0].dot(g.cross(m[2])), m[0].dot(m[1].cross(g))) * (1.0 / det);
            x = x + step;
            let d = furthest(x);
            if d < best.1 {
                best = (x, d);
            }
            if !(step.len() > 1e-9) {
                break;
            }
        }
        best
    }

    /// How far a carrier fitted through the chart points of IR curve `ci` may stay from what it is meant to lie on: the
    /// default, or the chart's own chordal error when that is larger (to a cap).
    fn fit_limit(&self, ci: usize) -> f64 {
        match &self.ir.curves[ci].geom {
            IrCurve::Intersection { chordal, .. } => MAX_APPROX_MM.max((chordal * SCALE).min(CHORD_CAP_MM)),
            IrCurve::Trimmed { basis: Some(b), .. } => self.fit_limit(*b),
            _ => MAX_APPROX_MM,
        }
    }

    /// Whether the carrier of IR curve `ci` is fitted through chart points (an intersection curve, or a trim of one).
    fn is_fitted(&self, ci: usize) -> bool {
        match &self.ir.curves[ci].geom {
            IrCurve::Intersection { .. } => true,
            IrCurve::Trimmed { basis: Some(b), .. } => self.is_fitted(*b),
            _ => false,
        }
    }

    /// What kind of curve IR curve `ci` is (for messages): a trimmed curve names its basis.
    fn curve_kind(&self, ci: usize) -> String {
        match &self.ir.curves[ci].geom {
            IrCurve::Line { .. } => "line".into(),
            IrCurve::Circle { .. } => "circle".into(),
            IrCurve::Ellipse { .. } => "ellipse".into(),
            IrCurve::BCurve(n) => format!("b-curve degree {} {} ctrl{}{}", n.degree, n.ctrl.len(), if n.periodic { " periodic" } else { "" }, if n.weights.is_some() { " rational" } else { "" }),
            IrCurve::Trimmed { basis, .. } => format!("trimmed {}", basis.map_or("?".to_string(), |b| self.curve_kind(b))),
            IrCurve::Intersection { pts, .. } => format!("intersection curve of {} chart points", pts.len()),
            IrCurve::Sp { surface, uv } => {
                let on = surface.map_or("?", |si| match &self.ir.surfaces[si].geom {
                    IrSurface::Plane { .. } => "plane",
                    IrSurface::Cylinder { .. } => "cylinder",
                    IrSurface::Cone { .. } => "cone",
                    IrSurface::Sphere { .. } => "sphere",
                    IrSurface::Torus { .. } => "torus",
                    IrSurface::Nurbs(_) => "b-surface",
                    IrSurface::Swept { .. } => "swept surface",
                    IrSurface::Spun { .. } => "spun surface",
                    IrSurface::Offset { .. } => "offset surface",
                    IrSurface::Blend { .. } => "blend",
                    IrSurface::Unsupported(_) => "unsupported surface",
                });
                match uv {
                    Some(u) => format!("SP-curve degree {} {} ctrl on a {on}", u.degree, u.ctrl.len()),
                    None => format!("SP-curve on a {on}"),
                }
            }
            IrCurve::Unsupported(_) => "unsupported".into(),
        }
    }

    /// Whether the curve `ci` (or the curve a trimmed curve `ci` is on) is an SP-curve on a rolling-ball blend: its
    /// parameters are the file's (along the spine, round the section), not the built surface's.
    fn sp_on_blend(&self, ci: usize) -> bool {
        match &self.ir.curves[ci].geom {
            IrCurve::Trimmed { basis: Some(b), .. } => self.sp_on_blend(*b),
            IrCurve::Sp { surface: Some(s), .. } => matches!(self.ir.surfaces[*s].geom, IrSurface::Blend { .. }),
            _ => false,
        }
    }

    /// The SP-curve `ci` (or the trimmed curve on one) of the file on a rolling-ball blend, between the points `a` and `b`
    /// it joins, as a carrier: the file's parameters along the spine are not the built surface's (see [`Self::edge`]), but
    /// both run with the length along it, and both across it with the angle of the section. So the parameters of `a` and `b`
    /// on the built surface (the narrowest that has them both) are joined the way the file's are: a straight line for a
    /// section or a boundary, or the file's parameter curve moved onto those ends. (`tol`: how far they may be off it.)
    fn sp_on_blend_between(&mut self, ci: usize, a: Vec3, b: Vec3, tol: f64) -> Option<FwCurve> {
        let mut cj = ci;
        let mut ends = None;
        if let IrCurve::Trimmed { basis: Some(bi), p1, p2, t1, t2 } = &self.ir.curves[cj].geom {
            let (p1, p2) = (pt(*p1), pt(*p2));
            ends = Some(if p1.dist(a) + p2.dist(b) <= p1.dist(b) + p2.dist(a) { (*t1, *t2) } else { (*t2, *t1) });
            cj = *bi;
        }
        let IrCurve::Sp { surface: Some(si), uv: Some(uv) } = &self.ir.curves[cj].geom else { return None };
        let (si, straight) = (*si, uv.ctrl.len() == 2 && uv.degree == 1);
        let IrSurface::Blend { spine, .. } = &self.ir.surfaces[si].geom else { return None };
        // how the file's parameter grows along the spine, in mm
        let along = spine.and_then(|sc| match &self.ir.curves[sc].geom {
            IrCurve::Intersection { .. } | IrCurve::Line { .. } => Some(SCALE),
            IrCurve::Circle { r, .. } => Some(r * SCALE),
            _ => None,
        });
        let bent = if straight {
            None
        } else {
            if uv.dim != 2 {
                return None;
            }
            let ctrl: Vec<Vec2> = uv.ctrl.iter().map(|c| Vec2::new(c[0], c[1])).collect();
            let c = match &uv.weights {
                Some(w) => BSplineCurve::<Vec2>::new_rational(uv.degree, uv.knots.clone(), ctrl, w.clone()),
                None => BSplineCurve::<Vec2>::new(uv.degree, uv.knots.clone(), ctrl),
            }
            .ok()?;
            Some((c, ends?, along?))
        };
        let on = |sf: Rc<Surface>| {
            let ((ua, va, pa), (ub, vb, pb)) = (sf.closest_point(a), sf.closest_point(b));
            (pa.dist(a) <= tol && pb.dist(b) <= tol).then_some((sf, (ua, va), (ub, vb)))
        };
        let near = [0.0].into_iter().chain(WIDTHS).find_map(|w| {
            on(if w == 0.0 { self.surface(si).ok()? } else { Rc::new(self.blend_surface_m(si, Arcs::Past(w)).ok()?) })
        });
        let (sf, (ua, va), (ub, vb)) = match near {
            Some(n) => n,
            // further round the ball, one of its sections only (the angle the file's parameter counts in differs along it)
            None => {
                let (sf, (ua, mut va), (ub, mut vb)) = on(self.tube(si).ok()?)?;
                if (ua - ub).abs() > MAX_APPROX_MM || !straight {
                    return None;
                }
                // the tube covers a little of the ball twice: the shorter way
                let (_, (v0, v1)) = sf.domain();
                let turn = 2.0 * PI / TUBE_ARC * (v1 - v0);
                if (va - vb).abs() > 0.5 * turn {
                    let (lo, hi) = if va < vb { (&mut va, &mut vb) } else { (&mut vb, &mut va) };
                    if *lo + turn <= v1 { *lo += turn } else if *hi - turn >= v0 { *hi -= turn } else { return None }
                }
                (sf, (ua, va), (ub, vb))
            }
        };
        if (ua - ub).abs() + (va - vb).abs() < 1e-9 {
            return None;
        }
        let mut n = 32;
        // the parameters on the built surface at the fraction `s` of the way
        let at: Box<dyn Fn(f64) -> (f64, f64)> = match bent {
            None => Box::new(move |s| (ua + (ub - ua) * s, va + (vb - va) * s)),
            Some((c, (ta, tb), along)) => {
                n = (8 * c.ctrl.len()).clamp(32, 200);
                let (qa, qb) = (c.eval(ta), c.eval(tb));
                // the ends the file's curve has and the ones it is moved to: the same along the spine but for where each
                // counts from
                let (du, dv) = ((ub - ua) - along * (qb.x - qa.x), qb.y - qa.y);
                if du.abs() > 0.05 * (ub - ua).abs() + 10.0 * MAX_APPROX_MM {
                    return None;
                }
                Box::new(move |s| {
                    let q = c.eval(ta + (tb - ta) * s);
                    let v = if dv.abs() > 1e-6 { va + (vb - va) * (q.y - qa.y) / dv } else { va + (vb - va) * s };
                    (ua + along * (q.x - qa.x) + du * s, v)
                })
            }
        };
        let pts: Vec<Vec3> = (0..=n).map(|k| {
            let (u, v) = at(k as f64 / n as f64);
            sf.eval(u, v)
        }).collect();
        let bs = self.fit_points(&pts).ok()?;
        let closed = Self::is_closed(&bs);
        let curve = Curve::BSpline(bs);
        let (d0, d1) = curve.range();
        let worst = (0..48).map(|k| sf.distance(curve.eval(d0 + (d1 - d0) * (k as f64 + 0.37) / 48.0))).fold(0.0, f64::max);
        if worst > MAX_APPROX_MM {
            return None;
        }
        self.push_approx(Approx { what: format!("SP-curve #{} on a blend, taken between its vertices", self.ir.curves[cj].id), max_err_mm: worst });
        Some(FwCurve { curve, period: None, dir_inc: true, closed_spline: closed })
    }

    /// The intersection curve `ci` (or the intersection curve a trimmed curve `ci` is on) built on its supports continued
    /// past the domain of a bounded spline ([`Self::intersection_curve`] with `ext`), with `ci`'s direction; `None` when
    /// `ci` is no such curve, no support can be continued, or the curve cannot be built so.
    fn intersection_on_extended(&mut self, ci: usize) -> Option<FwCurve> {
        let (cj, dir_inc) = self.basis_of(ci);
        let IrCurve::Intersection { surfaces, .. } = &self.ir.curves[cj].geom else { return None };
        let surfaces = *surfaces;
        if !surfaces.iter().flatten().any(|&si| self.surface(si).is_ok_and(|sf| extended_support(&sf).is_some())) {
            return None;
        }
        let c = self.intersection_curve_m(cj, true, false).ok()?;
        Some(FwCurve { dir_inc, ..c })
    }

    /// The curve a trimmed curve `ci` is on, and whether `ci` runs the way it does (another curve: itself).
    fn basis_of(&self, ci: usize) -> (usize, bool) {
        match &self.ir.curves[ci].geom {
            IrCurve::Trimmed { basis: Some(b), t1, t2, .. } => (*b, self.ir.curves[ci].sense_plus == (t2 > t1)),
            _ => (ci, true),
        }
    }

    /// Build an IR edge (split where the previous pass asked for it).
    fn edge(&mut self, ei: usize) -> R<EdgeInfo> {
        if let Some(e) = self.edges.get(&ei) {
            return Ok(e.clone());
        }
        let e = &self.ir.edges[ei];
        let eid = e.id;
        let ci = e.curve.or(e.fin_curve).ok_or_else(|| terr(format!("edge #{eid} has neither a curve nor fin curves")))?;
        let mut fc = self.curve(ci)?;
        if let (Some(sv), Some(ev)) = (e.start, e.end) {
            // an SP-curve on a rolling-ball blend is in the file's (spine parameter, section fraction): the surface built
            // here runs along its own station spacing, so the stored curve lands off its vertices; the same line
            // through the vertices' own parameters is on the surface
            let ((vs, ps), (ve, pe)) = (self.vertex(sv), self.vertex(ev));
            let vtol = self.body.vertex(vs).tol.max(self.body.vertex(ve).tol);
            let miss = fc.curve.eval(fc.curve.closest_param(ps)).dist(ps).max(fc.curve.eval(fc.curve.closest_param(pe)).dist(pe));
            if miss > geo_tol(ps).max(geo_tol(pe)).max(vtol) {
                if let Some(alt) = self.sp_on_blend_between(ci, ps, pe, vtol.max(MAX_APPROX_MM)) {
                    fc = Rc::new(alt);
                } else if let Some(alt) = (miss > MAX_APPROX_MM || !self.is_fitted(ci)).then(|| self.intersection_on_extended(ci)).flatten() {
                    // a chart that runs past the end of a bounded spline support could not be refined onto it there, and
                    // the vertices are further off it than a fitted carrier may be: the same curve on the supports
                    // continued past their domain, when it is nearer the vertices
                    let m = alt.curve.eval(alt.curve.closest_param(ps)).dist(ps).max(alt.curve.eval(alt.curve.closest_param(pe)).dist(pe));
                    if m < miss {
                        fc = Rc::new(alt);
                    }
                }
                // a fit that is off the vertices by less can still cross the next edge of a sharp corner: the curve
                // followed on its supports, when it comes much nearer them
                let miss = |c: &Curve| c.eval(c.closest_param(ps)).dist(ps).max(c.eval(c.closest_param(pe)).dist(pe));
                if miss(&fc.curve) > geo_tol(ps).max(geo_tol(pe)).max(vtol) {
                    let (cj, dir_inc) = self.basis_of(ci);
                    if matches!(self.ir.curves[cj].geom, IrCurve::Intersection { .. }) {
                        if let Ok(alt) = self.intersection_held_m(cj) {
                            if miss(&alt.curve) < 0.5 * miss(&fc.curve) {
                                fc = Rc::new(FwCurve { dir_inc, ..alt });
                            }
                        }
                    }
                }
            }
        }
        // An edge of a closed spline between two vertices away from its closing point may run the long way round, over
        // the closing point (the other edges of the same cut take the arc between them the short way): the carrier is
        // then the curve rotated to run through the closing point, so that the edge is one interval of it.
        if fc.closed_spline {
            if let (Some(sv), Some(ev), Curve::BSpline(bs)) = (e.start, e.end, &fc.curve) {
                let ((vs, ps), (ve, pe)) = (self.vertex(sv), self.vertex(ev));
                let (d0, d1) = fc.curve.range();
                let close = fc.curve.eval(d0);
                let (ta, tb) = (fc.curve.closest_param(ps), fc.curve.closest_param(pe));
                let away = close.dist(ps) > geo_tol(ps) && close.dist(pe) > geo_tol(pe);
                let wraps = if fc.dir_inc { ta > tb } else { ta < tb };
                if away && wraps && vs != ve && ps.dist(pe) > 1e-9 {
                    let (lo, hi) = if fc.dir_inc { (ta, tb) } else { (tb, ta) };
                    let tail = bs.segment(lo, d1);
                    let head = bs.segment(d0, hi);
                    let head = head.reparam(d1, d1 + (hi - d0));
                    let joined = ck_geom::procedural::join_nurbs(vec![tail, head]);
                    fc = Rc::new(FwCurve { curve: Curve::BSpline(joined), period: None, dir_inc: fc.dir_inc, closed_spline: false });
                }
            }
        }
        let curve = &fc.curve;
        // (lo, hi, vertex at lo, vertex at hi, flip)
        let (lo, hi, v_lo, v_hi, flip): (f64, f64, VertexId, VertexId, bool) = match (e.start, e.end) {
            (Some(sv), Some(ev)) => {
                let (vs, ps) = self.vertex(sv);
                let (ve, pe) = self.vertex(ev);
                let (mut ta, mut tb) = (curve.closest_param(ps), curve.closest_param(pe));
                if fc.closed_spline {
                    // a vertex at the closing point (within the vertex tolerance, not exactly) projects a little inside
                    // either end of the range: put it on the end it is nearer, for `closing_ends` to see it there
                    let (d0, d1) = curve.range();
                    let close = curve.eval(d0);
                    let near = [close.dist(ps) <= geo_tol(ps), close.dist(pe) <= geo_tol(pe)];
                    for (k, t) in [&mut ta, &mut tb].into_iter().enumerate() {
                        if near[k] && !near[1 - k] {
                            *t = if *t - d0 <= d1 - *t { d0 } else { d1 };
                        }
                    }
                }
                let miss = curve.eval(ta).dist(ps).max(curve.eval(tb).dist(pe));
                let vtol = self.body.vertex(vs).tol.max(self.body.vertex(ve).tol);
                // a tolerant edge has no exact curve of its own, only its fins' curves, each within the edge's tolerance of
                // the edge: the carrier taken from a fin can be that far from the edge's vertices (to the most the reader
                // takes of any carrier: a file may give an edge any tolerance at all)
                let edge_tol = e.tol.map_or(0.0, |t| t * SCALE).min(MAX_APPROX_MM);
                if miss > geo_tol(ps).max(geo_tol(pe)).max(vtol) && ((miss <= self.fit_limit(ci) && self.is_fitted(ci)) || miss <= edge_tol) {
                    // a carrier fitted through the file's chart points is within the chart's error of the exact curve, so
                    // the file's vertices can be that far off it: they take it as their tolerance
                    for (v, p, t) in [(vs, ps, ta), (ve, pe, tb)] {
                        let d = curve.eval(t).dist(p);
                        if d > self.body.vertex(v).tol {
                            self.body.vertices[v.idx()].tol = d * (1.0 + 1e-6);
                        }
                    }
                } else if miss > geo_tol(ps).max(geo_tol(pe)).max(vtol) {
                    let (d0, d1) = curve.range();
                    let kind = self.curve_kind(ci);
                    return Err(gerr(format!("edge #{eid}: curve misses its vertices by {miss:.3e} mm ({kind}; parameters {ta:.4e} {tb:.4e} in {d0:.4e}..{d1:.4e}; vertex gap {:.3e} mm)", ps.dist(pe))));
                }
                let tie = vs == ve || ps.dist(pe) < 1e-9;
                if let Some(per) = fc.period {
                    let norm = |t: f64| t.rem_euclid(per);
                    let (a, b) = (norm(ta), norm(tb));
                    if fc.dir_inc {
                        let mut end = b;
                        while end <= a + 1e-9 {
                            end += per;
                        }
                        (a, end, vs, ve, false)
                    } else {
                        let mut end = a;
                        while end <= b + 1e-9 {
                            end += per;
                        }
                        (b, end, ve, vs, true)
                    }
                } else if tie {
                    if !fc.closed_spline {
                        return Err(terr(format!("edge #{eid}: both ends at one vertex on an open curve")));
                    }
                    let (d0, d1) = curve.range();
                    (d0, d1, vs, ve, !fc.dir_inc)
                } else if let Some((a, b)) = fc.closed_spline.then(|| closing_ends(curve.range(), ta, tb, fc.dir_inc)).flatten() {
                    // an end at the closing point of a closed spline: the end of the range the edge runs towards
                    if fc.dir_inc {
                        (a, b, vs, ve, false)
                    } else {
                        (b, a, ve, vs, true)
                    }
                } else if ta <= tb {
                    (ta, tb, vs, ve, false)
                } else {
                    (tb, ta, ve, vs, true)
                }
            }
            (None, None) => {
                // ring edge on a closed curve: synthesise a vertex at the start of the parameter range
                let (d0, d1) = match fc.period {
                    Some(p) => (0.0, p),
                    None => {
                        if !fc.closed_spline {
                            return Err(terr(format!("edge #{eid} without vertices on an open curve")));
                        }
                        curve.range()
                    }
                };
                let v = self.body.add_vertex(curve.eval(d0));
                (d0, d1, v, v, !fc.dir_inc)
            }
            _ => return Err(terr(format!("edge #{eid} has only one vertex"))),
        };
        if !(hi - lo > 1e-12) {
            return Err(terr(format!("edge #{eid} has zero extent")));
        }
        // split points inside (lo, hi)
        let mut ts: Vec<f64> = vec![];
        if let Some(pts) = self.splits.get(&ei) {
            for p in pts {
                let mut t = curve.closest_param(*p);
                if let Some(per) = fc.period {
                    while t < lo - 1e-9 {
                        t += per;
                    }
                    while t > hi + 1e-9 {
                        t -= per;
                    }
                }
                if curve.eval(t).dist(*p) < 10.0 * geo_tol(*p) && t > lo + 1e-7 && t < hi - 1e-7 {
                    ts.push(t);
                }
            }
        }
        ts.sort_by(|a, b| a.total_cmp(b));
        ts.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        let mut segs = vec![];
        let mut bounds = vec![lo];
        bounds.extend(ts.iter().copied());
        bounds.push(hi);
        let mut vprev = v_lo;
        for k in 0..bounds.len() - 1 {
            let vnext = if k + 2 == bounds.len() { v_hi } else { self.body.add_vertex(curve.eval(bounds[k + 1])) };
            segs.push(self.body.add_edge(curve.clone(), bounds[k], bounds[k + 1], vprev, vnext));
            vprev = vnext;
        }
        let info = EdgeInfo { segs, flip };
        self.edges.insert(ei, info.clone());
        Ok(info)
    }

    // ------------------------------------------------------------ faces
    fn samples(&self, ce: &Ce) -> usize {
        match &self.body.edge(ce.edge).curve {
            Curve::BSpline(_) => 512,
            _ => 16,
        }
    }

    fn ce_points(&self, ce: &Ce, n: usize) -> Vec<Vec3> {
        let e = self.body.edge(ce.edge);
        let (a, b) = if ce.rev { (e.t1, e.t0) } else { (e.t0, e.t1) };
        (0..=n).map(|i| e.curve.eval(a + (b - a) * i as f64 / n as f64)).collect()
    }

    fn ce_start(&self, ce: &Ce) -> VertexId {
        let e = self.body.edge(ce.edge);
        if ce.rev {
            e.v1
        } else {
            e.v0
        }
    }

    fn vpos(&self, v: VertexId) -> Vec3 {
        self.body.vertices[v.idx()].p
    }

    fn vertex_at(&mut self, p: Vec3) -> VertexId {
        for (i, v) in self.body.vertices.iter().enumerate() {
            if v.p.dist(p) < 1e-7 {
                return VertexId(i as u32);
            }
        }
        self.body.add_vertex(p)
    }

    /// The blend `si` by the part of its ball's circle that the edges of `loops` run over: a face can go far round the ball
    /// on one side. `None` when that is all but a whole turn (such a surface would lap itself), or they are not on the ball.
    fn blend_window(&mut self, si: usize, loops: &[Vec<Ce>]) -> Option<Surface> {
        let tube = self.tube(si).ok()?;
        let (_, (v0, v1)) = tube.domain();
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for lp in loops {
            let mut last: Option<f64> = lo.is_finite().then(|| 0.5 * (lo + hi));
            for p in lp.iter().flat_map(|c| self.ce_points(c, 32)) {
                let (u, v) = tube.closest_param(p);
                if tube.eval(u, v).dist(p) > MAX_APPROX_MM {
                    return None;
                }
                let a = TUBE_ARC * ((v - v0) / (v1 - v0) - 0.5);
                let a = last.map_or(a, |l| a + 2.0 * PI * ((l - a) / (2.0 * PI)).round());
                last = Some(a);
                (lo, hi) = (lo.min(a), hi.max(a));
            }
        }
        let spare = 1.96 * PI - (hi - lo);
        if !(spare > 0.0) {
            return None;
        }
        let m = (0.1 * (hi - lo)).min(0.5 * spare);
        // (the built surface may run across the section the other way about)
        let along: Vec<Vec3> = loops.iter().flatten().flat_map(|c| self.ce_points(c, 8)).collect();
        let on = |s: &Surface| along.iter().all(|p| s.distance(*p) <= MAX_APPROX_MM);
        for w in [Arcs::Window(lo - m, hi + m), Arcs::Window(-hi - m, -lo + m)] {
            if let Ok(s) = self.blend_surface(si, w) {
                if on(&s) {
                    return Some(s);
                }
            }
        }
        None
    }

    /// Build one face; returns the vertex positions seen (shell extent).
    fn face(&mut self, shell: ShellId, f: &IrFace) -> R<Vec<Vec3>> {
        let fid = f.id;
        let si = f.surface.ok_or_else(|| terr(format!("face #{fid} has no surface")))?;
        let mut surface = (*self.surface(si)?).clone();
        let mut loops: Vec<Vec<Ce>> = vec![];
        let mut pts: Vec<Vec3> = vec![];
        for lp in &f.loops {
            if lp.fins.is_empty() {
                continue; // isolated vertex loop (pole): implicit
            }
            let mut ring = vec![];
            for fin in &lp.fins {
                let info = self.edge(fin.edge)?;
                let rev = (!fin.forward) ^ info.flip;
                let order: Vec<EdgeId> = if rev { info.segs.iter().rev().copied().collect() } else { info.segs.clone() };
                for id in order {
                    ring.push(Ce { edge: id, ir_edge: fin.edge, rev, pole_jump: false, pc: None, meridian: false });
                    let e = self.body.edge(id);
                    pts.push(self.vpos(e.v0));
                    pts.push(self.vpos(e.v1));
                }
            }
            if f.back {
                ring.reverse();
                for c in ring.iter_mut() {
                    c.rev = !c.rev;
                }
            }
            loops.push(ring);
        }
        let sense = f.same_sense ^ f.back;

        // A spun circle whose centre lies on the revolution axis and whose plane contains the axis is a sphere; as a
        // Surface::Revolution it double-covers the sphere (u, v) == (u + pi, pi - v), which breaks pcurve projection.
        if let Surface::Revolution { profile, axis_o, axis } = &surface {
            if let Curve::Circle { frame: cf, r } = profile.as_ref() {
                if cf.z.dot(*axis).abs() < 1e-7 && (cf.o - *axis_o).cross(*axis).len() < 1e-7 * (1.0 + cf.o.len()) {
                    let z = -*axis;
                    let x = if cf.x.cross(z).len() > 1e-6 { cf.x } else { cf.y };
                    surface = Surface::Sphere { frame: frame_from(cf.o, z, x), r: *r };
                }
            }
        }

        // every vertex must lie on the surface
        let mut checked: Vec<Vec3> = pts.clone();
        checked.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)).then(a.z.total_cmp(&b.z)));
        checked.dedup_by(|a, b| a.x == b.x && a.y == b.y && a.z == b.z);
        if matches!(self.ir.surfaces[si].geom, IrSurface::Blend { .. }) {
            // (the edges between them can run further out over the ball than they do)
            let along: Vec<Vec3> = loops.iter().flatten().flat_map(|c| self.ce_points(c, 8)).collect();
            let off = |s: &Surface| checked.iter().any(|p| s.distance(*p) > 20.0 * geo_tol(*p));
            let away = |s: &Surface| along.iter().any(|p| s.distance(*p) > MAX_APPROX_MM);
            if off(&surface) || away(&surface) {
                let mut taken = None;
                for w in WIDTHS {
                    if let Ok(wider) = self.blend_surface_m(si, Arcs::Past(w)) {
                        if !off(&wider) && !away(&wider) {
                            taken = Some(wider);
                            break;
                        }
                    }
                }
                if taken.is_none() {
                    taken = self.blend_window(si, &loops).filter(|s| !off(s) && !away(s));
                }
                if let Some(s) = taken {
                    surface = s;
                }
            }
        }
        let is_spline = matches!(surface, Surface::BSpline(_));
        // a face can run on past the domain of its bounded spline surface (or the base of an offset of one), on the
        // surface's natural continuation (the end spans' polynomials): the surface is taken continued, when every vertex
        // is on that continuation and some vertex is off the surface as it is
        {
            let tol_of = |p: Vec3| if is_spline { 20.0 * geo_tol(p) } else { 5.0 * geo_tol(p) };
            let off = |s: &Surface| checked.iter().any(|p| s.distance(*p) > tol_of(*p));
            let spline_based = {
                let mut b = &surface;
                while let Surface::Offset { base, .. } = b {
                    b = base;
                }
                matches!(b, Surface::BSpline(_))
            };
            if spline_based && off(&surface) {
                if let Some(ext) = extended_support(&surface) {
                    if !off(&ext) {
                        surface = ext;
                    }
                }
            }
        }
        for p in &checked {
            let d = surface.distance(*p);
            let mut tol = if is_spline { 20.0 * geo_tol(*p) } else { 5.0 * geo_tol(*p) };
            if d > tol {
                // a tolerant vertex may be off the faces that meet at it by its tolerance
                let own = self.verts.values().filter(|v| v.1.dist(*p) == 0.0).map(|v| self.body.vertex(v.0).tol).fold(0.0, f64::max);
                tol = tol.max(own * (1.0 + 1e-6));
            }
            if d > tol {
                return Err(gerr(format!("face #{fid}: vertex ({:.4}, {:.4}, {:.4}) is {d:.3e} mm off its {} surface", p.x, p.y, p.z, surface.kind())));
            }
        }
        if loops.is_empty() {
            match &surface {
                Surface::Sphere { .. } | Surface::Torus { .. } | Surface::Revolution { .. } => {
                    loops.push(self.full_periodic_loop(&surface, sense).ok_or_else(|| terr(format!("face #{fid} has no loop on a non-closed {} surface", surface.kind())))?);
                }
                _ => return Err(terr(format!("face #{fid} has no loop on a non-closed {} surface", surface.kind()))),
            }
        }

        // a sphere face bounded by holes only is taken first: what follows chooses axes and seams about the file's frame,
        // whose pole may lie just inside a hole
        let mut loops = loops;
        let mut sense = sense;
        let mut holed = self.close_holed_sphere(fid, &mut surface, sense, &mut loops)?;
        if holed.is_none() {
            self.reaxis_sphere(&mut surface, &loops);
            // A swept surface whose section is a closed spline is closed round the section, and a face with loops that run
            // right round it (the wall of an extruded closed spline, between two rings) has no seam edge in the file. Such
            // a face takes the same surface, over the face's own extent along the sweep, as a B-spline surface closed in
            // u (same parameters), which gets its seam along the closing isoline like any closed spline face.
            let (mut as_spline, asked) = (false, self.need_split.len());
            if let Some(bs) = self.swept_closed_as_spline(&surface, &loops) {
                surface = bs;
                as_spline = true;
            }
            let wound = self.closed_spline_face(&mut surface, std::mem::take(&mut loops));
            if as_spline {
                // a split asked for where the edge is already split would be asked for again in every pass (the vertex made
                // there is not taken as lying on the closing isoline) and fail the whole file: it is dropped, and this face
                // comes in without its seam
                let (splits, need) = (&self.splits, &mut self.need_split);
                let mut k = asked;
                while k < need.len() {
                    if splits.get(&need[k].0).is_some_and(|v| v.iter().any(|q| q.dist(need[k].1) < 1e-6)) {
                        need.remove(k);
                    } else {
                        k += 1;
                    }
                }
            }
            let seamed = self.seam_wrapping(fid, &mut surface, sense, wound)?;
            loops = self.order_loops(fid, &surface, sense, seamed)?;
            // a face on a torus (or any surface closed both ways) bounded by holes only is given the seams of the whole
            // surface as its outer bound
            holed = self.close_holed(fid, &mut surface, &mut sense, &mut loops)?;
        }

        let name = FaceName::other("sldprt", &format!("F{fid}"));
        let face = self.body.add_face(shell, surface.clone(), sense, name);
        let (pu, pv) = surface.periods();
        let mut skey: Vec<u64> = vec![];
        surface.push_key(&mut skey);
        // (per loop: its coedges with their pcurves and the uv points they start and end at)
        let mut rings: Vec<Vec<(Ce, Option<Curve2>, Option<(Vec2, Vec2)>, bool)>> = vec![];
        for ring in loops {
            let mut out = vec![];
            let mut prev_end: Option<Vec2> = None;
            let mut loop_start: Option<Vec2> = None;
            for ce in ring {
                let e = self.body.edge(ce.edge);
                let (t0, t1, curve) = (e.t0, e.t1, e.curve.clone());
                let (ts, te) = if ce.rev { (t1, t0) } else { (t0, t1) };
                let explicit = ce.pc.is_some();
                // (a seam to a pole of a surface of revolution: the line at the angle the loop has there)
                let at = if ce.pole_jump { loop_start } else { prev_end };
                let mut pc = match (ce.pc.clone(), ce.meridian, at) {
                    (Some(p), _, _) => Some(p),
                    (None, true, Some(q)) => Some(Curve2::Line { o: Vec2::new(q.x, 0.0), d: Vec2::new(0.0, 1.0) }),
                    _ => {
                        // (a pure function of the surface, the curve and its range: remembered for the next passes)
                        let mut words = skey.clone();
                        curve.push_key(&mut words);
                        words.extend([t0.to_bits(), t1.to_bits()]);
                        let key = pcurve_key(&words);
                        match PCURVE_MEMO.with(|m| m.borrow().get(&key).cloned()) {
                            Some(pc) => pc,
                            None => {
                                let pc = pcurve_of_dense(&surface, &curve, t0, t1, 1e-6, 1e-6).ok();
                                PCURVE_MEMO.with(|m| {
                                    let mut m = m.borrow_mut();
                                    if m.len() >= 1 << 16 {
                                        m.clear();
                                    }
                                    m.insert(key, pc.clone());
                                });
                                pc
                            }
                        }
                    }
                };
                if let (Some(c), false) = (pc.as_mut(), explicit) {
                    if ce.pole_jump {
                        if let Some(ls) = loop_start {
                            let s = c.eval(te);
                            let du = pu.map_or(0.0, |p| ((ls.x - s.x) / p).round() * p);
                            if du != 0.0 {
                                *c = shift_pc(c, du, 0.0);
                            }
                        }
                    } else if let Some(pe) = prev_end {
                        let s = c.eval(ts);
                        let du = pu.map_or(0.0, |p| ((pe.x - s.x) / p).round() * p);
                        let dv = pv.map_or(0.0, |p| ((pe.y - s.y) / p).round() * p);
                        if du != 0.0 || dv != 0.0 {
                            *c = shift_pc(c, du, dv);
                        }
                    }
                }
                let ends = pc.as_ref().map(|c| (c.eval(ts), c.eval(te)));
                if let Some((a, b)) = ends {
                    if loop_start.is_none() {
                        loop_start = Some(a);
                    }
                    prev_end = Some(b);
                }
                out.push((ce, pc, ends, explicit));
            }
            rings.push(out);
        }
        // A band of a torus between two rings that each wrap the tube and not the axis (a bend of a tube) has no seam,
        // and each ring's pcurve is found on its own: a ring lands on either side of the period, and on the wrong one
        // the two rings bound the rest of the torus instead of the band. The face lies to the left of its loops (to the
        // right for a reversed face), so the ring that runs up the tube is the band's high side: it is moved by whole
        // periods to lie less than one above the other. A ring of several edges closes in (u, v) only as well as its
        // edges meet (the file's tolerance) and its pcurves are fitted, so its turns are counted to the nearest whole
        // one; and a ring that is no meridian has no single u, so the rings are compared by their mean u over the tube
        // angle (the difference of the two means is the band's area in (u, v) over the tube's period).
        if let (Surface::Torus { .. }, Some(per), Some(pvv), 2) = (&surface, pu, pv, rings.len()) {
            let body = &self.body;
            // (net (du, dv) of the ring, the integral of u dv along it)
            let net = |r: &[(Ce, Option<Curve2>, Option<(Vec2, Vec2)>, bool)]| {
                if r.is_empty() || r.iter().any(|x| x.2.is_none() || x.3) {
                    return None;
                }
                let (mut d, mut udv) = ((0.0, 0.0), 0.0);
                for (ce, pc, ends, _) in r {
                    let (c, (s, e), edge) = (pc.as_ref()?, (*ends)?, body.edge(ce.edge));
                    d = (d.0 + e.x - s.x, d.1 + e.y - s.y);
                    let (ts, te) = if ce.rev { (edge.t1, edge.t0) } else { (edge.t0, edge.t1) };
                    let n = if matches!(c, Curve2::Line { .. }) { 1 } else { 64 };
                    let mut p = s;
                    for k in 1..=n {
                        let q = c.eval(ts + (te - ts) * k as f64 / n as f64);
                        udv += 0.5 * (p.x + q.x) * (q.y - p.y);
                        p = q;
                    }
                }
                Some((d, udv))
            };
            if let (Some(((du0, dv0), i0)), Some(((du1, dv1), i1))) = (net(&rings[0]), net(&rings[1])) {
                let off = |d: f64, p: f64, turns: f64| (d - turns * p).abs() < 1e-3;
                let wraps = |du: f64, dv: f64| off(du, per, 0.0) && off(dv.abs(), pvv, 1.0);
                if wraps(du0, dv0) && wraps(du1, dv1) && dv0 * dv1 < 0.0 {
                    // (index and mean u of the high ring, mean u of the low one)
                    let (u0, u1) = (i0 / dv0, i1 / dv1);
                    let (hi, uh, ul) = if (dv0 > 0.0) == sense { (0, u0, u1) } else { (1, u1, u0) };
                    let d = uh - ul;
                    let want = d.rem_euclid(per);
                    if want > 1e-9 && (want - d).abs() > 1e-9 {
                        for x in rings[hi].iter_mut() {
                            if let Some(c) = x.1.as_mut() {
                                *c = shift_pc(c, want - d, 0.0);
                            }
                        }
                    }
                }
            }
        }
        if let Some(at) = holed {
            for ring in rings.iter_mut().skip(1) {
                let Some((a, _)) = ring.first().and_then(|x| x.2) else { continue };
                let turns = |x: f64, from: f64| (x - from).rem_euclid(TAU) - (x - from);
                let du = turns(a.x, at.x);
                let dv = if pv.is_some() { turns(a.y, at.y) } else { 0.0 };
                for x in ring.iter_mut() {
                    x.1 = x.1.as_ref().map(|c| shift_pc(c, du, dv));
                }
            }
        }
        for ring in rings {
            let lp = self.body.add_loop(face);
            for (ce, pc, _, _) in ring {
                self.body.add_coedge(lp, ce.edge, ce.rev, pc);
            }
        }
        Ok(pts)
    }

    /// A sphere face whose loops all cut holes out of it has no outer bound in the file: the full sphere's seam, on an axis
    /// that misses every hole, is put first. Each loop is judged as a cap from its points alone, whatever axis the file
    /// gives the sphere. Returns the (u, v) the seam starts at.
    fn close_holed_sphere(&mut self, fid: i64, surface: &mut Surface, sense: bool, loops: &mut Vec<Vec<Ce>>) -> R<Option<Vec2>> {
        let Surface::Sphere { frame, r } = surface.clone() else { return Ok(None) };
        if loops.is_empty() || loops.iter().flatten().any(|c| c.pc.is_some()) {
            return Ok(None);
        }
        // each hole as a cap: the mean direction of its points and the largest angle from it
        let (mut caps, mut coaxial, mut planes) = (vec![], loops.len() <= 2, vec![]);
        for l in loops.iter() {
            let dirs: Vec<Vec3> = l.iter().flat_map(|ce| self.ce_points(ce, self.samples(ce))).map(|p| (p - frame.o).normalize()).collect();
            let sum = dirs.iter().fold(Vec3::ZERO, |s, &d| s + d);
            if !(sum.len() > 1e-6) {
                return Ok(None);
            }
            let mid = sum.normalize();
            let angle = dirs.iter().map(|d| d.dot(mid).clamp(-1.0, 1.0).acos()).fold(0.0, f64::max);
            // the solid angle to the left of the loop, signed: negative where the face is outside the small cap
            let left: f64 = dirs
                .iter()
                .zip(dirs.iter().cycle().skip(1))
                .map(|(&a, &b)| 2.0 * mid.dot(a.cross(b)).atan2(1.0 + mid.dot(a) + a.dot(b) + b.dot(mid)))
                .sum();
            if !(angle < FRAC_PI_2 - 1e-3) {
                return Ok(None);
            }
            // (about pi times the square of the angle: a hole a ten-millionth of a radian across is still a hole)
            if left * if sense { 1.0 } else { -1.0 } >= -1e-15 {
                if loops.len() == 1 {
                    self.cap_off_pole(surface, l, mid, angle);
                }
                return Ok(None);
            }
            let (lo, hi) = dirs.iter().map(|d| d.dot(frame.z)).fold((1.0f64, -1.0f64), |(lo, hi), z| (lo.min(z), hi.max(z)));
            coaxial &= hi - lo < 1e-9;
            // the normal of the loop's mean plane (exact for a circle, however its samples are spaced)
            planes.push(dirs.iter().zip(dirs.iter().cycle().skip(1)).fold(Vec3::ZERO, |s, (&a, &b)| s + a.cross(b)).normalize());
            caps.push((mid, angle + (0.5 * (FRAC_PI_2 - angle)).min(2e-3)));
        }
        // circles about the sphere's own axis (the flat of a ball, a hole drilled along it) take a seam to the pole, as ever
        if coaxial {
            return Ok(None);
        }
        let none = || uerr(format!("face #{fid}: a sphere face bounded by holes only, with no place for a seam between them"));
        // axes spread evenly over the sphere (the ball is the same whatever its axis), each with a few azimuths
        let golden = PI * (3.0 - 5f64.sqrt());
        for k in 0..128 {
            let h = 1.0 - (k as f64 + 0.5) / 64.0;
            let (sn, cs) = (golden * k as f64).sin_cos();
            let rho = (1.0 - h * h).max(0.0).sqrt();
            let z = Vec3::new(rho * cs, rho * sn, h);
            let other = if z.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
            let e1 = (other - z * other.dot(z)).normalize();
            let e2 = z.cross(e1);
            for j in 0..16 {
                let (sj, cj) = (TAU * j as f64 / 16.0).sin_cos();
                let x = e1 * cj + e2 * sj;
                let y = z.cross(x);
                // (angle from a cap's middle to the seam meridian, the half circle on the +x side)
                let clear = caps.iter().all(|&(m, angle)| {
                    let (mx, my, mz) = (m.dot(x), m.dot(y), m.dot(z));
                    (if mx > 0.0 { my.abs().min(1.0).asin() } else { mz.abs().min(1.0).acos() }) > angle
                });
                if clear {
                    *surface = Surface::Sphere { frame: ck_geom::Frame { o: frame.o, x, y, z }, r };
                    let outer = self.full_periodic_loop(surface, sense).ok_or_else(none)?;
                    loops.insert(0, outer);
                    return Ok(Some(Vec2::new(0.0, 0.0)));
                }
            }
        }
        // the two rims of a zone between parallel flats have no room for a seam between their caps: as ever
        if planes.len() == 2 && planes[0].dot(planes[1]).abs() > 1.0 - 1e-9 {
            return Ok(None);
        }
        Err(none())
    }

    /// A cap of a sphere (one loop, the face inside it) with a pole of the frame inside it and close to its rim: the
    /// boundary runs nearly through the pole, where its pcurve cannot follow. The sphere takes an axis that stands clear.
    fn cap_off_pole(&self, surface: &mut Surface, rim: &[Ce], mid: Vec3, angle: f64) {
        let Surface::Sphere { frame, r } = surface.clone() else { return };
        let pole = if mid.dot(frame.z) >= 0.0 { frame.z } else { -frame.z };
        if mid.dot(pole).clamp(-1.0, 1.0).acos() >= angle {
            return;
        }
        let dirs: Vec<Vec3> = rim.iter().flat_map(|ce| self.ce_points(ce, 64)).map(|p| (p - frame.o).normalize()).collect();
        // how close the rim comes to either pole of an axis, as the cosine
        let near = |axis: Vec3| dirs.iter().map(|d| d.dot(axis).abs()).fold(0.0f64, f64::max);
        if near(pole) < 5f64.to_radians().cos() {
            return;
        }
        // an axis at right angles to the cap's middle, the seam meridian on the far side
        let other = if mid.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
        let z = (other - mid * other.dot(mid)).normalize();
        // (a cap of nearly half the sphere comes closer to the new poles than it came to the old one: it stays)
        if near(z) >= near(pole) {
            return;
        }
        let x = -mid;
        *surface = Surface::Sphere { frame: ck_geom::Frame { o: frame.o, x, y: z.cross(x), z }, r };
    }

    /// A face of a surface closed both ways (a torus, however the file writes it) whose loops all cut holes out of it
    /// (none goes round the surface, and each runs the way a hole does) has no outer bound in the file: the full surface's
    /// seams, placed clear of every hole, are put first. A torus written as a spun circle becomes a torus; on another such
    /// surface the face is refused, as its seams cannot be placed. Returns the (u, v) the seams start at.
    fn close_holed(&mut self, fid: i64, surface: &mut Surface, sense: &mut bool, loops: &mut Vec<Vec<Ce>>) -> R<Option<Vec2>> {
        let Some((pu, pv)) = closed_both_ways(surface) else { return Ok(None) };
        if loops.is_empty() || loops.iter().flatten().any(|c| c.pc.is_some()) {
            return Ok(None);
        }
        let points: Vec<Vec<Vec3>> = loops.iter().map(|l| l.iter().flat_map(|ce| self.ce_points(ce, self.samples(ce))).collect()).collect();
        // each loop's extent in (u, v), and the area of all of them
        let (mut area, mut spans) = (0.0, vec![]);
        for l in &points {
            let mut uv: Vec<Vec2> = Vec::with_capacity(l.len() + 1);
            for &p in l.iter().chain(l.first()) {
                let (u, v) = surface.closest_param(p);
                let near = |x: f64, last: f64, per: f64| last + (x - last + 0.5 * per).rem_euclid(per) - 0.5 * per;
                uv.push(uv.last().map_or(Vec2::new(u, v), |q| Vec2::new(near(u, q.x, pu), near(v, q.y, pv))));
            }
            let (Some(&a), Some(&z)) = (uv.first(), uv.last()) else { return Ok(None) };
            if (z.x - a.x).abs() > 0.25 * pu || (z.y - a.y).abs() > 0.25 * pv {
                return Ok(None);
            }
            area += uv.windows(2).map(|w| 0.5 * ((w[0].x - a.x) * (w[1].y - a.y) - (w[1].x - a.x) * (w[0].y - a.y))).sum::<f64>();
            let (lo, hi) = uv.iter().fold((a, a), |(lo, hi), q| (Vec2::new(lo.x.min(q.x), lo.y.min(q.y)), Vec2::new(hi.x.max(q.x), hi.y.max(q.y))));
            spans.push((lo, hi));
        }
        if area * if *sense { 1.0 } else { -1.0 } >= -1e-10 * pu * pv {
            return Ok(None);
        }
        if let Some(torus) = spun_torus(surface) {
            // the same points with the normal the other way about: the face's sense turns with it
            let (p, n) = (surface.eval(0.0, 0.0), surface.normal(0.0, 0.0));
            let (u, v) = torus.closest_param(p);
            if torus.normal(u, v).dot(n) < 0.0 {
                *sense = !*sense;
            }
            *surface = torus;
            return self.close_holed(fid, surface, sense, loops);
        }
        let sense = *sense;
        let kind = surface.kind();
        let none = || uerr(format!("face #{fid}: a {kind} face bounded by holes only, with no place for a seam between them"));
        match surface.clone() {
            Surface::Torus { frame, major, minor } => {
                // the first of 64 angles that no hole covers
                let free = |of: &dyn Fn(&(Vec2, Vec2)) -> (f64, f64)| {
                    (0..64).map(|k| TAU * k as f64 / 64.0).find(|&a| spans.iter().map(of).all(|(lo, hi)| (a - lo).rem_euclid(TAU) > hi - lo + 2e-3 && (a - lo).rem_euclid(TAU) < TAU - 1e-3))
                };
                let (Some(u0), Some(v0)) = (free(&|s| (s.0.x, s.1.x)), free(&|s| (s.0.y, s.1.y))) else { return Err(none()) };
                let (su, cu) = u0.sin_cos();
                let x = frame.x * cu + frame.y * su;
                *surface = Surface::Torus { frame: ck_geom::Frame { o: frame.o, x, y: frame.z.cross(x), z: frame.z }, major, minor };
                // the two seam circles, through the point at u = u0, v = v0
                let (sv, cv) = v0.sin_cos();
                let tube = Curve::Circle { frame: ck_geom::Frame { o: frame.o + x * major, x, y: frame.z, z: x.cross(frame.z) }, r: minor };
                let ring = Curve::Circle { frame: ck_geom::Frame { o: frame.o + frame.z * (minor * sv), x, y: frame.z.cross(x), z: frame.z }, r: major + minor * cv };
                let v = self.vertex_at(tube.eval(v0));
                let es = self.body.add_edge(tube, v0, v0 + TAU, v, v);
                let er = self.body.add_edge(ring, 0.0, TAU, v, v);
                let line = |o: Vec2, d: Vec2| Some(Curve2::Line { o, d });
                let mut outer = vec![
                    Ce { pc: line(Vec2::new(0.0, v0), Vec2::new(1.0, 0.0)), ..Ce::new(er, false) },
                    Ce { pc: line(Vec2::new(TAU, 0.0), Vec2::new(0.0, 1.0)), ..Ce::new(es, false) },
                    Ce { pc: line(Vec2::new(0.0, v0 + TAU), Vec2::new(1.0, 0.0)), ..Ce::new(er, true) },
                    Ce { pc: line(Vec2::new(0.0, 0.0), Vec2::new(0.0, 1.0)), ..Ce::new(es, true) },
                ];
                if !sense {
                    outer.reverse();
                    outer.iter_mut().for_each(|c| c.rev = !c.rev);
                }
                loops.insert(0, outer);
                Ok(Some(Vec2::new(0.0, v0)))
            }
            _ => Err(none()),
        }
    }

    /// Loop of a full sphere (`[S, S^-1]`, pole-to-pole meridian) or torus (`[R, S, R^-1, S^-1]`, both seams) with
    /// explicit pcurves, counter-clockwise in uv for `sense`.
    fn full_periodic_loop(&mut self, surf: &Surface, sense: bool) -> Option<Vec<Ce>> {
        let line = |o: Vec2, d: Vec2| Curve2::Line { o, d };
        let mut l = match surf {
            Surface::Sphere { frame, r } => {
                let c = Curve::Circle { frame: ck_geom::Frame { o: frame.o, x: frame.x, y: frame.z, z: frame.x.cross(frame.z) }, r: *r };
                let (s, n) = (frame.o - frame.z * *r, frame.o + frame.z * *r);
                let (vs, vn) = (self.vertex_at(s), self.vertex_at(n));
                let e = self.body.add_edge(c, -FRAC_PI_2, FRAC_PI_2, vs, vn);
                vec![
                    Ce { pc: Some(line(Vec2::new(TAU, 0.0), Vec2::new(0.0, 1.0))), ..Ce::new(e, false) },
                    Ce { pc: Some(line(Vec2::new(0.0, 0.0), Vec2::new(0.0, 1.0))), ..Ce::new(e, true) },
                ]
            }
            Surface::Torus { frame, major, minor } => {
                // seam S: meridian circle at u = 0; ring R: circle of radius major + minor at v = 0
                let sc = Curve::Circle { frame: ck_geom::Frame { o: frame.o + frame.x * *major, x: frame.x, y: frame.z, z: frame.x.cross(frame.z) }, r: *minor };
                let rc = Curve::Circle { frame: ck_geom::Frame { o: frame.o, x: frame.x, y: frame.y, z: frame.z }, r: major + minor };
                let v = self.vertex_at(sc.eval(0.0));
                let es = self.body.add_edge(sc, 0.0, TAU, v, v);
                let er = self.body.add_edge(rc, 0.0, TAU, v, v);
                vec![
                    Ce { pc: Some(line(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0))), ..Ce::new(er, false) },
                    Ce { pc: Some(line(Vec2::new(TAU, 0.0), Vec2::new(0.0, 1.0))), ..Ce::new(es, false) },
                    Ce { pc: Some(line(Vec2::new(0.0, TAU), Vec2::new(1.0, 0.0))), ..Ce::new(er, true) },
                    Ce { pc: Some(line(Vec2::new(0.0, 0.0), Vec2::new(0.0, 1.0))), ..Ce::new(es, true) },
                ]
            }
            Surface::Revolution { profile, axis_o, axis } => {
                if let Curve::Ellipse { frame: cf, a, b } = profile.as_ref() {
                    if cf.z.dot(*axis).abs() < 1e-7 && (cf.o - *axis_o).cross(*axis).len() < 1e-6 * (1.0 + cf.o.len()) {
                        // closed ellipsoid: two pole vertices where the ellipse crosses the axis
                        let e_perp = cf.z.cross(*axis).normalize();
                        let va = (-a * cf.x.dot(e_perp)).atan2(b * cf.y.dot(e_perp));
                        let vb = va + PI;
                        let (pa, pb) = (profile.eval(va), profile.eval(vb));
                        let (v0, v1) = (self.vertex_at(pa), self.vertex_at(pb));
                        let e = self.body.add_edge((**profile).clone(), va, vb, v0, v1);
                        vec![
                            Ce { pc: Some(line(Vec2::new(TAU, 0.0), Vec2::new(0.0, 1.0))), ..Ce::new(e, false) },
                            Ce { pc: Some(line(Vec2::new(0.0, 0.0), Vec2::new(0.0, 1.0))), ..Ce::new(e, true) },
                        ]
                    } else {
                        return None;
                    }
                } else {
                    return None;
                }
            }
            _ => return None,
        };
        if !sense {
            l.reverse();
            for c in &mut l {
                c.rev = !c.rev;
            }
        }
        Some(l)
    }

    /// A spherical patch that does not wrap the sphere's axis but touches (or nearly touches) a pole gets a new axis away
    /// from its points: the pole of the file's frame would make the uv boundary jump. The surface is the same sphere (the
    /// outward normal does not depend on the axis).
    fn reaxis_sphere(&self, surface: &mut Surface, loops: &[Vec<Ce>]) {
        if !matches!(surface, Surface::Sphere { .. }) {
            return;
        }
        if loops.is_empty() || loops.iter().flatten().any(|c| c.pc.is_some()) {
            return; // nothing to do, or a synthesised loop whose pcurves belong to this frame
        }
        let wraps = self.windings(&*surface, loops).iter().any(|&w| w != 0);
        let Surface::Sphere { frame, r } = &*surface else { return };
        let dirs: Vec<Vec3> = loops.iter().flatten().flat_map(|ce| self.ce_points(ce, 16)).map(|p| (p - frame.o).normalize()).collect();
        // normals of the great circles among the boundary arcs: an axis in such a plane makes the arc a meridian whose
        // pcurve may run over the pole
        let normals: Vec<Vec3> = loops
            .iter()
            .flatten()
            .filter_map(|ce| match &self.body.edge(ce.edge).curve {
                Curve::Circle { frame: cf, r: cr } if (cr - r).abs() < 1e-6 * r && cf.o.dist(frame.o) < 1e-6 * r => Some(cf.z),
                _ => None,
            })
            .collect();
        let near_pole = |a: Vec3| dirs.iter().map(|d| d.dot(a).abs()).fold(0.0f64, f64::max);
        let meridian = |a: Vec3| normals.iter().map(|n| n.dot(a).abs()).fold(f64::INFINITY, f64::min);
        let need = (!wraps && near_pole(frame.z) >= 0.9) || meridian(frame.z) <= 0.05;
        if dirs.is_empty() || !need {
            return;
        }
        // best of a fixed spread of candidate axes: far from the patch's points and from every great-circle plane
        let n = 96;
        let best = (0..n)
            .map(|i| {
                let z = 1.0 - 2.0 * (i as f64 + 0.5) / n as f64;
                let rr = (1.0 - z * z).sqrt();
                let ph = i as f64 * 2.399_963_229_728_653;
                Vec3::new(rr * ph.cos(), rr * ph.sin(), z)
            })
            .map(|a| ((if wraps { 1.0 } else { 0.97 - near_pole(a) }).min(meridian(a).min(1.0) - 0.1), a))
            .fold((f64::NEG_INFINITY, Vec3::ZERO), |b, c| if c.0 > b.0 { c } else { b });
        if best.0 > 0.0 {
            let (o, r) = (frame.o, *r);
            *surface = Surface::Sphere { frame: frame_from(o, best.1, ck_geom::any_perp(best.1)), r };
        }
    }

    /// The swept surface `surface` of a closed spline section as a B-spline surface (degree of the section by 1, the
    /// section's parameter and the distance along the sweep, as the swept surface has them), over the extent of `loops`
    /// along the sweep with a margin: only when some loop runs right round the section (`None` otherwise, and for any
    /// other surface).
    fn swept_closed_as_spline(&self, surface: &Surface, loops: &[Vec<Ce>]) -> Option<Surface> {
        let Surface::Extrusion { profile, dir } = surface else { return None };
        // (an extruded ellipse, the wall of an elliptical boss, as its exact rational B-spline section: its two rings
        // otherwise leave the face with no region, area 0)
        let conic;
        let sec = match profile.as_ref() {
            Curve::BSpline(sec) => sec,
            Curve::Ellipse { .. } => {
                conic = ck_geom::convert::curve_to_nurbs(profile, 0.0, std::f64::consts::TAU);
                &conic
            }
            _ => return None,
        };
        if !Self::is_closed(sec) || loops.is_empty() || loops.iter().flatten().any(|c| c.pc.is_some()) {
            return None;
        }
        let sec = sec.clamp_ends();
        let o = sec.start();
        let rings: Vec<Vec<Vec3>> = loops
            .iter()
            .map(|ring| {
                let mut pts: Vec<Vec3> = vec![];
                for ce in ring {
                    let mut p = self.ce_points(ce, 64);
                    p.pop();
                    pts.extend(p);
                }
                pts
            })
            .collect();
        let (mut v0, mut v1) = (f64::INFINITY, f64::NEG_INFINITY);
        for p in rings.iter().flatten() {
            let v = (*p - o).dot(*dir);
            v0 = v0.min(v);
            v1 = v1.max(v);
        }
        if !(v0.is_finite() && v1.is_finite()) {
            return None;
        }
        let pad = 0.05 * (v1 - v0) + 1e-3 * (1.0 + o.len());
        let (v0, v1) = (v0 - pad, v1 + pad);
        let ctrl: Vec<Vec3> = sec.ctrl.iter().flat_map(|c| [*c + *dir * v0, *c + *dir * v1]).collect();
        let weights = sec.weights.as_ref().map(|w| w.iter().flat_map(|x| [*x, *x]).collect());
        let bs = BSplineSurface::new(sec.degree, 1, sec.knots.clone(), vec![v0, v0, v1, v1], sec.ctrl.len(), 2, ctrl, weights).ok()?;
        let out = Surface::BSpline(Box::new(bs));
        let (d0, d1) = sec.domain();
        let per = d1 - d0;
        let wraps = rings.iter().any(|pts| {
            if pts.is_empty() {
                return false;
            }
            let mut closed = pts.clone();
            closed.push(pts[0]);
            let uv = ck_geom::pcurve::project_points(&out, &closed);
            ((uv[uv.len() - 1].x - uv[0].x) / per).round() != 0.0
        });
        wraps.then_some(out)
    }

    /// B-spline faces closed in one parameter (a blend round a closed spine, a spun spline) have no seam edge in
    /// the file either, and the surface's closing isoline is wherever its knot vector starts. A face that does not
    /// wrap the closed parameter but crosses that isoline gets the same surface with the isoline moved into a gap of
    /// the face (its pcurves would otherwise run off the domain). A band between two loops that each wrap once gets a
    /// seam edge along the closing isoline, moved through a vertex of the first loop; the other loop is split where
    /// it crosses (recorded for the next pass), and the loops get explicit pcurves on the two sides of the seam.
    fn closed_spline_face(&mut self, surface: &mut Surface, mut loops: Vec<Vec<Ce>>) -> Vec<Vec<Ce>> {
        if !matches!(surface, Surface::BSpline(_)) || loops.iter().flatten().any(|c| c.pc.is_some()) {
            return loops;
        }
        let (d, per) = match ck_geom::pcurve::closed_periods(surface) {
            (Some(p), None) => (0usize, p),
            (None, Some(p)) => (1usize, p),
            _ => return loops,
        };
        let lo_of = |s: &Surface| match s {
            Surface::BSpline(b) => if d == 0 { b.domain().0 .0 } else { b.domain().1 .0 },
            _ => 0.0,
        };
        let comp = move |q: Vec2| if d == 0 { q.x } else { q.y };
        let mut winds: Vec<i32> = vec![];
        let mut xs: Vec<f64> = vec![];
        for ring in &loops {
            let mut pts = vec![];
            for ce in ring {
                let mut p = self.ce_points(ce, 64);
                p.pop();
                pts.extend(p);
            }
            if pts.is_empty() {
                return loops;
            }
            pts.push(pts[0]);
            let uv = ck_geom::pcurve::project_points(surface, &pts);
            let w = (comp(uv[uv.len() - 1]) - comp(uv[0])) / per;
            if (w - w.round()).abs() > 0.1 {
                return loops;
            }
            winds.push(w.round() as i32);
            // (a loop that wraps the closed parameter spans all of it wherever the isoline is: only the others place it)
            if w.round() as i32 == 0 {
                xs.extend(uv.iter().map(|q| comp(*q)));
            }
        }
        let lo = lo_of(surface);
        // no loop wraps (the closing isoline goes into a gap of the face), or exactly one does: a band round the
        // closed parameter with holes in it, whose closed edges must not straddle the isoline
        if winds.iter().all(|&w| w == 0) || (winds.iter().filter(|&&w| w != 0).count() == 1 && !xs.is_empty()) {
            // the widest gap between the face's parameters, folded into one period
            let mut f: Vec<f64> = xs.iter().map(|x| (x - lo).rem_euclid(per)).collect();
            f.sort_by(f64::total_cmp);
            let mut best = (0.0f64, 0.0f64, false);
            for i in 0..f.len() {
                let last = i + 1 == f.len();
                let (a, b) = (f[i], if last { f[0] + per } else { f[i + 1] });
                if b - a > best.0 {
                    best = (b - a, a + 0.5 * (b - a), last);
                }
            }
            // (the widest gap already holds the closing isoline: nothing to move)
            if best.2 || best.0 < 1e-3 * per {
                return loops;
            }
            if let Some(s) = rotate_closed(surface, d, lo + best.1) {
                *surface = s;
                // the one loop that wraps runs once round the closed parameter, so it crosses the isoline wherever that
                // is put: split it there (the next pass), so that each of its edges stays inside the surface's domain
                if let Some(w) = winds.iter().position(|&w| w != 0) {
                    let lo2 = lo_of(surface);
                    let on_iso = |p: Vec3| {
                        let (u, v) = surface.closest_param(p);
                        let x = (comp(Vec2::new(u, v)) - lo2).rem_euclid(per);
                        x.min(per - x) < 1e-7 * per && surface.eval(u, v).dist(p) < 1e-3
                    };
                    // (with a vertex on the isoline the loop starts there, so that it runs the whole width of the domain)
                    if let Some(k) = (0..loops[w].len()).find(|&k| on_iso(self.vpos(self.ce_start(&loops[w][k])))) {
                        loops[w].rotate_left(k);
                    } else {
                        for ce in &loops[w] {
                            if ce.ir_edge == usize::MAX {
                                continue;
                            }
                            if let Some(p) = self.iso_crossing(surface, d, per, lo2, ce) {
                                self.need_split.push((ce.ir_edge, p));
                                break;
                            }
                        }
                    }
                }
            }
            return loops;
        }
        let wrap: Vec<usize> = (0..loops.len()).filter(|&i| winds[i] != 0).collect();
        if wrap.len() != 2 || winds[wrap[0]].abs() != 1 || winds[wrap[0]] != -winds[wrap[1]] {
            return loops;
        }
        // closing isoline through a vertex of the first loop: one with a partner at the same parameter on the other
        // loop when there is one, else the first (and the other loop is split where it crosses)
        let xof = |p: Vec3| {
            let (u, v) = surface.closest_param(p);
            comp(Vec2::new(u, v))
        };
        let xa_all: Vec<f64> = loops[wrap[0]].iter().map(|c| xof(self.vpos(self.ce_start(c)))).collect();
        let xb_all: Vec<f64> = loops[wrap[1]].iter().map(|c| xof(self.vpos(self.ce_start(c)))).collect();
        let near = |x: f64, y: f64| {
            let r = (x - y).rem_euclid(per);
            r.min(per - r) < 1e-7 * per
        };
        let ka = (0..xa_all.len()).find(|&i| xb_all.iter().any(|&y| near(xa_all[i], y))).unwrap_or(0);
        let mut a = loops[wrap[0]].clone();
        a.rotate_left(ka);
        let xa = xa_all[ka];
        let mut surf = surface.clone();
        if !near(xa, lo) {
            match rotate_closed(&surf, d, lo + (xa - lo).rem_euclid(per)) {
                Some(s) => surf = s,
                None => return loops,
            }
        }
        let lo = lo_of(&surf);
        let on_iso = |p: Vec3| {
            let (u, v) = surf.closest_param(p);
            let x = (comp(Vec2::new(u, v)) - lo).rem_euclid(per);
            x.min(per - x) < 1e-7 * per && surf.eval(u, v).dist(p) < 1e-3
        };
        // the second loop: a vertex on the isoline, else a split where it crosses it
        let mut b = loops[wrap[1]].clone();
        match (0..b.len()).find(|&k| on_iso(self.vpos(self.ce_start(&b[k])))) {
            Some(k) => b.rotate_left(k),
            None => {
                for ce in &b {
                    if ce.ir_edge == usize::MAX {
                        continue;
                    }
                    if let Some(p) = self.iso_crossing(&surf, d, per, lo, ce) {
                        self.need_split.push((ce.ir_edge, p));
                        break;
                    }
                }
                return loops;
            }
        }
        if !on_iso(self.vpos(self.ce_start(&a[0]))) {
            return loops;
        }
        let Some(mut pa_c) = self.chain_pcurves(&surf, d, per, &a, lo) else { return loops };
        let (ta0, _) = self.ce_ends(&a[0]);
        let (_, ta1) = self.ce_ends(&a[a.len() - 1]);
        let mut end_a = comp(pa_c[pa_c.len() - 1].eval(ta1));
        if (end_a - (lo - per)).abs() < 1e-6 * per {
            pa_c = pa_c.iter().map(|c| shift_pc(c, if d == 0 { per } else { 0.0 }, if d == 1 { per } else { 0.0 })).collect();
            end_a += per;
        }
        let start_a = comp(pa_c[0].eval(ta0));
        if (end_a - start_a).abs() < 0.5 * per {
            return loops;
        }
        let Some(pb_c) = self.chain_pcurves(&surf, d, per, &b, end_a) else { return loops };
        let (tb0, _) = self.ce_ends(&b[0]);
        let (_, tb1) = self.ce_ends(&b[b.len() - 1]);
        if (comp(pb_c[pb_c.len() - 1].eval(tb1)) - start_a).abs() > 1e-6 * per {
            return loops;
        }
        let other = |q: Vec2| if d == 0 { q.y } else { q.x };
        let (ya, yb) = (other(pa_c[0].eval(ta0)), other(pb_c[0].eval(tb0)));
        if (ya - yb).abs() < 1e-12 {
            return loops;
        }
        let Surface::BSpline(bs) = &surf else { return loops };
        let iso = if d == 0 { bs.iso_u(lo) } else { bs.iso_v(lo) };
        let (va, vb) = (self.ce_start(&a[0]), self.ce_start(&b[0]));
        if iso.eval(ya).dist(self.vpos(va)) > 1e-3 || iso.eval(yb).dist(self.vpos(vb)) > 1e-3 {
            return loops;
        }
        let (y0, y1, v0, v1) = if ya < yb { (ya, yb, va, vb) } else { (yb, ya, vb, va) };
        let seam = self.body.add_edge(Curve::BSpline(iso), y0, y1, v0, v1);
        let line = |x: f64| if d == 0 { Curve2::Line { o: Vec2::new(x, 0.0), d: Vec2::new(0.0, 1.0) } } else { Curve2::Line { o: Vec2::new(0.0, x), d: Vec2::new(1.0, 0.0) } };
        let up = ya < yb;
        let mut joined: Vec<Ce> = a.into_iter().zip(pa_c).map(|(c, p)| Ce { pc: Some(p), ..c }).collect();
        joined.push(Ce { pc: Some(line(end_a)), ..Ce::new(seam, !up) });
        joined.extend(b.into_iter().zip(pb_c).map(|(c, p)| Ce { pc: Some(p), ..c }));
        joined.push(Ce { pc: Some(line(start_a)), ..Ce::new(seam, up) });
        *surface = surf;
        let mut out = vec![joined];
        for (i, l) in loops.into_iter().enumerate() {
            if !wrap.contains(&i) {
                out.push(l);
            }
        }
        out
    }

    /// Start and end parameter of a coedge along its own direction.
    fn ce_ends(&self, ce: &Ce) -> (f64, f64) {
        let e = self.body.edge(ce.edge);
        if ce.rev {
            (e.t1, e.t0)
        } else {
            (e.t0, e.t1)
        }
    }

    /// Pcurves of a chain of coedges on a surface closed in parameter `d`, joined up by whole periods, the first
    /// starting nearest `start` in that parameter. Each is fitted through projections taken along the coedge, every one
    /// on the branch nearest the one before (an end on the closing isoline projects to either side of it).
    /// `None` when a pcurve cannot be made or strays from its edge.
    fn chain_pcurves(&self, surf: &Surface, d: usize, per: f64, ring: &[Ce], start: f64) -> Option<Vec<Curve2>> {
        let mut out = vec![];
        let mut at = start;
        let x = |q: Vec2| if d == 0 { q.x } else { q.y };
        for ce in ring {
            let e = self.body.edge(ce.edge);
            let n = if matches!(e.curve, Curve::BSpline(_)) { 160 } else { 48 };
            let (ts, te) = self.ce_ends(ce);
            let mut tv: Vec<(f64, Vec2)> = Vec::with_capacity(n + 1);
            for i in 0..=n {
                let t = ts + (te - ts) * i as f64 / n as f64;
                let (u, v) = surf.closest_param(e.curve.eval(t));
                let mut q = Vec2::new(u, v);
                let near = tv.last().map_or(at, |l| x(l.1));
                let k = ((near - x(q)) / per).round() * per;
                if d == 0 {
                    q.x += k;
                } else {
                    q.y += k;
                }
                tv.push((t, q));
            }
            at = x(tv[n].1);
            if ts > te {
                tv.reverse();
            }
            let (t0, t1) = (e.t0, e.t1);
            let u: Vec<f64> = tv.iter().map(|p| (p.0 - t0) / (t1 - t0)).collect();
            let uv: Vec<Vec2> = tv.iter().map(|p| p.1).collect();
            let knots = fit::averaged_knots(&u, 3);
            let bc = fit::interpolate_with(&uv, 3, &u, knots).ok()?;
            let pc = Curve2::BSpline(bc.reparam(t0, t1));
            let lo = match surf {
                Surface::BSpline(b) => if d == 0 { b.domain().0 .0 } else { b.domain().1 .0 },
                _ => 0.0,
            };
            for i in 0..=32 {
                let t = t0 + (t1 - t0) * (i as f64 + 0.5) / 33.0;
                let mut q = pc.eval(t);
                if d == 0 {
                    q.x = lo + (q.x - lo).rem_euclid(per);
                } else {
                    q.y = lo + (q.y - lo).rem_euclid(per);
                }
                if surf.eval(q.x, q.y).dist(e.curve.eval(t)) > MAX_APPROX_MM {
                    return None;
                }
            }
            out.push(pc);
        }
        Some(out)
    }

    /// Where a coedge crosses the closing isoline (`lo` + whole periods) of a surface closed in parameter `d`.
    fn iso_crossing(&self, surf: &Surface, d: usize, per: f64, lo: f64, ce: &Ce) -> Option<Vec3> {
        let e = self.body.edge(ce.edge);
        let n = 256;
        let ts: Vec<f64> = (0..=n).map(|i| e.t0 + (e.t1 - e.t0) * i as f64 / n as f64).collect();
        let pts: Vec<Vec3> = ts.iter().map(|&t| e.curve.eval(t)).collect();
        let uv = ck_geom::pcurve::project_points(surf, &pts);
        let x = |q: Vec2| if d == 0 { q.x } else { q.y };
        let level = |v: f64| ((v - lo) / per).floor();
        for i in 0..n {
            let (xa, xb) = (x(uv[i]), x(uv[i + 1]));
            if level(xa) == level(xb) {
                continue;
            }
            let target = lo + level(xa.max(xb)) * per;
            let (mut a, mut b, mut fa) = (ts[i], ts[i + 1], xa);
            for _ in 0..60 {
                let m = 0.5 * (a + b);
                let (pu, pv) = surf.closest_param(e.curve.eval(m));
                let xm = ck_geom::pcurve::unwrap_near(x(Vec2::new(pu, pv)), 0.5 * (fa + xb), per);
                if (xm - target).signum() == (fa - target).signum() {
                    a = m;
                    fa = xm;
                } else {
                    b = m;
                }
            }
            return Some(e.curve.eval(0.5 * (a + b)));
        }
        None
    }

    /// Total u-winding (in turns) of each loop on a u-periodic surface.
    fn windings(&self, surface: &Surface, loops: &[Vec<Ce>]) -> Vec<i32> {
        let Some(frame) = axis_frame(surface) else { return vec![0; loops.len()] };
        let frame = &frame;
        loops
            .iter()
            .map(|ring| {
                if ring.iter().any(|c| c.pc.is_some()) {
                    return 0;
                }
                let mut total = 0.0;
                let mut last: Option<f64> = None;
                for ce in ring {
                    for p in self.ce_points(ce, self.samples(ce)) {
                        let d = p - frame.o;
                        if d.dot(frame.x).hypot(d.dot(frame.y)) < 1e-9 * (1.0 + d.len()) {
                            continue;
                        }
                        let u = d.dot(frame.y).atan2(d.dot(frame.x));
                        if let Some(l) = last {
                            let mut du = u - l;
                            while du > PI {
                                du -= TAU;
                            }
                            while du < -PI {
                                du += TAU;
                            }
                            total += du;
                        }
                        last = Some(u);
                    }
                }
                (total / TAU).round() as i32
            })
            .collect()
    }

    /// Find a vertex of `ring` at azimuth `ua` (about `frame`); if none, record a split of the coedge that passes
    /// through that azimuth and return `None`.
    fn vertex_at_azimuth(&mut self, ring: &[Ce], frame: &ck_geom::Frame, ua: f64) -> Option<usize> {
        let ang = |p: Vec3| {
            let d = p - frame.o;
            d.dot(frame.y).atan2(d.dot(frame.x))
        };
        let wrap = |x: f64| {
            let mut d = x % TAU;
            if d > PI {
                d -= TAU;
            }
            if d < -PI {
                d += TAU;
            }
            d
        };
        let on_axis = |p: Vec3| {
            let d = p - frame.o;
            d.dot(frame.x).hypot(d.dot(frame.y)) < 1e-9 * (1.0 + d.len())
        };
        for (k, ce) in ring.iter().enumerate() {
            let p = self.vpos(self.ce_start(ce));
            if !on_axis(p) && wrap(ang(p) - ua).abs() < 1e-6 {
                return Some(k);
            }
        }
        // no vertex there: look for the coedge whose interior passes through the azimuth
        for ce in ring {
            if ce.ir_edge == usize::MAX {
                continue;
            }
            let e = self.body.edge(ce.edge);
            let n = 720;
            let at = |i: usize| e.curve.eval(e.t0 + (e.t1 - e.t0) * i as f64 / n as f64);
            let mut prev = wrap(ang(at(0)) - ua);
            for i in 1..=n {
                let cur = wrap(ang(at(i)) - ua);
                if prev.signum() != cur.signum() && prev.abs() + cur.abs() < 1.0 {
                    // bisect
                    let (mut a, mut b) = (e.t0 + (e.t1 - e.t0) * (i - 1) as f64 / n as f64, e.t0 + (e.t1 - e.t0) * i as f64 / n as f64);
                    let sa = wrap(ang(e.curve.eval(a)) - ua).signum();
                    for _ in 0..60 {
                        let m = 0.5 * (a + b);
                        if wrap(ang(e.curve.eval(m)) - ua).signum() == sa {
                            a = m;
                        } else {
                            b = m;
                        }
                    }
                    let p = e.curve.eval(0.5 * (a + b));
                    self.need_split.push((ce.ir_edge, p));
                    return None;
                }
                prev = cur;
            }
        }
        None
    }

    /// Parasolid periodic faces have no seam edge: the boundary loops of a cylinder / cone / torus each wrap the axis.
    /// Join two of them with a seam. A cone or sphere cap with a single wrapping loop gets a seam to the apex / pole.
    fn seam_wrapping(&mut self, fid: i64, surface: &mut Surface, sense: bool, mut loops: Vec<Vec<Ce>>) -> R<Vec<Vec<Ce>>> {
        if surface.periods().0.is_none() {
            return Ok(loops);
        }
        // A cone loop that already visits the apex (either a full cone that already carries a seam edge to the apex, or
        // a partial cone whose ruling edges meet at the apex) needs no synthetic seam: orient the cone towards the apex
        // as `cone_cap_seam` does, rotate the loop so the coedge leaving the apex is last, and mark it `pole_jump` so
        // its u-period aligns with the loop's start rather than the arrival ruling.
        if let Surface::Cone { frame, r, semi_angle } = surface.clone() {
            let tan = semi_angle.tan();
            if tan.abs() > 1e-9 {
                let apex = frame.o + frame.z * (-r / tan);
                let tol = 1e-6 * (1.0 + apex.len());
                let mut touched_apex = false;
                for ring in &mut loops {
                    let n = ring.len();
                    if let Some(k) = (0..n).find(|&k| {
                        self.vpos(self.ce_start(&ring[k])).dist(apex) <= tol
                            && self.vpos(self.ce_start(&ring[(k + 1) % n])).dist(apex) > tol
                    }) {
                        ring.rotate_left((k + 1) % n);
                        if let Some(last) = ring.last_mut() {
                            last.pole_jump = true;
                        }
                        touched_apex = true;
                    }
                }
                if touched_apex {
                    if semi_angle > 0.0 {
                        if let Surface::Cone { frame, semi_angle, .. } = surface {
                            *frame = ck_geom::Frame { o: frame.o, x: frame.x, y: -frame.y, z: -frame.z };
                            *semi_angle = -*semi_angle;
                        }
                    }
                    return Ok(loops);
                }
            }
        }
        let w = self.windings(surface, &loops);
        let wrap: Vec<usize> = (0..loops.len()).filter(|&i| w[i] != 0).collect();
        if wrap.is_empty() {
            return Ok(loops);
        }
        if let Surface::Sphere { .. } = surface {
            return self.sphere_seam(fid, surface, sense, loops, &wrap, &w);
        }
        let frame = match surface {
            Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } | Surface::Torus { frame, .. } => *frame,
            Surface::Revolution { .. } if wrap.len() == 2 => axis_frame(surface).expect("revolution frame"),
            Surface::Revolution { .. } if wrap.len() == 1 && w[wrap[0]].abs() == 1 => return self.revolution_cap_seam(fid, surface, sense, loops, wrap[0]),
            _ => return Err(uerr(format!("face #{fid}: {} face with a loop wrapping its axis (needs poles/seams)", surface.kind()))),
        };
        if wrap.len() == 1 {
            if let Surface::Cone { r, semi_angle, .. } = surface.clone() {
                return self.cone_cap_seam(fid, surface, loops, wrap[0], r, semi_angle);
            }
        }
        if wrap.len() != 2 || w[wrap[0]].abs() != 1 || w[wrap[1]].abs() != 1 {
            return Err(uerr(format!("face #{fid}: {} face with {} wrapping loops (a seam needs exactly two)", surface.kind(), wrap.len())));
        }
        if w[wrap[0]] == w[wrap[1]] {
            return Err(SldprtError::new("topology.orientation", format!("face #{fid}: both wrapping loops run the same way round the axis")));
        }
        let ang = |p: Vec3| {
            let d = p - frame.o;
            d.dot(frame.y).atan2(d.dot(frame.x))
        };
        let a = loops[wrap[0]].clone();
        let mut bl = loops[wrap[1]].clone();
        let va = self.ce_start(&a[0]);
        let pa = self.vpos(va);
        let ua = ang(pa);
        let Some(k) = self.vertex_at_azimuth(&bl, &frame, ua) else {
            if self.need_split.is_empty() {
                return Err(uerr(format!("face #{fid}: periodic face whose two loops have no vertices at a common angle (seam needs an edge split)")));
            }
            // first pass: the split is recorded, the face is built in the next pass
            return Ok(loops);
        };
        bl.rotate_left(k);
        let vb = self.ce_start(&bl[0]);
        let pb = self.vpos(vb);
        let len = pa.dist(pb);
        if !(len > 1e-9) {
            return Err(gerr(format!("face #{fid}: zero-length seam")));
        }
        if let Surface::Revolution { profile, axis_o, axis } = &*surface {
            // the profile turned to the seam's azimuth, between the two loops' points on it
            let (u, ta) = surface.closest_param(pa);
            let (_, tb) = surface.closest_param(pb);
            let (o, z) = (*axis_o, *axis);
            let (su, cu) = u.sin_cos();
            let rot = move |w: Vec3| w * cu + z * (z.dot(w) * (1.0 - cu)) + z.cross(w) * su;
            let curve = profile.transform(|p| o + rot(p - o), rot);
            if curve.eval(ta).dist(pa) > 10.0 * geo_tol(pa) || curve.eval(tb).dist(pb) > 10.0 * geo_tol(pb) || (ta - tb).abs() < 1e-12 {
                return Err(gerr(format!("face #{fid}: revolution seam does not meet its loops")));
            }
            let (lo, hi, vlo, vhi) = if ta < tb { (ta, tb, va, vb) } else { (tb, ta, vb, va) };
            let e = self.body.add_edge(curve, lo, hi, vlo, vhi);
            let fwd_rev = ta > tb;
            let mut joined = a;
            joined.push(Ce::new(e, fwd_rev));
            joined.extend(bl);
            joined.push(Ce::new(e, !fwd_rev));
            let mut out = vec![joined];
            for (i, l) in loops.drain(..).enumerate() {
                if i != wrap[0] && i != wrap[1] {
                    out.push(l);
                }
            }
            return Ok(out);
        }
        let seam = if let Surface::Torus { major, minor, .. } = surface {
            // meridian circle at azimuth ua, on the side of the first loop the face lies on: to the left of a loop (to
            // the right for a reversed face), so up the tube from a loop that runs with the azimuth and down from one
            // that runs against it. (The shorter of the two arcs is the wrong one for a band of more than half the tube.)
            let radial = frame.x * ua.cos() + frame.y * ua.sin();
            let cc = frame.o + radial * *major;
            let n = radial.cross(frame.z);
            let _ = minor;
            let tv = |p: Vec3| (p - cc).dot(frame.z).atan2((p - cc).dot(radial));
            let (ta, tb) = (tv(pa), tv(pb));
            let up = (w[wrap[0]] > 0) == sense;
            let tb = if up { ta + (tb - ta).rem_euclid(TAU) } else { ta - (ta - tb).rem_euclid(TAU) };
            if (ta - tb).abs() < 1e-9 {
                return Err(gerr(format!("face #{fid}: zero-length seam")));
            }
            let curve = Curve::circle_x(cc, n, radial, (pa - cc).len());
            let (lo, hi, vlo, vhi) = if ta < tb { (ta, tb, va, vb) } else { (tb, ta, vb, va) };
            let e = self.body.add_edge(curve, lo, hi, vlo, vhi);
            let fwd_rev = ta > tb;
            let mut joined = a;
            joined.push(Ce::new(e, fwd_rev));
            joined.extend(bl);
            joined.push(Ce::new(e, !fwd_rev));
            let mut out = vec![joined];
            for (i, l) in loops.drain(..).enumerate() {
                if i != wrap[0] && i != wrap[1] {
                    out.push(l);
                }
            }
            return Ok(out);
        } else {
            self.body.add_edge(Curve::line_through(pa, pb), 0.0, len, va, vb)
        };
        let mut joined = a;
        joined.push(Ce::new(seam, false));
        joined.extend(bl);
        joined.push(Ce::new(seam, true));
        let mut out = vec![joined];
        for (i, l) in loops.drain(..).enumerate() {
            if i != wrap[0] && i != wrap[1] {
                out.push(l);
            }
        }
        Ok(out)
    }

    /// A cone face bounded by one loop around the axis reaches the apex: seam out to the apex and back.
    fn cone_cap_seam(&mut self, fid: i64, surface: &mut Surface, loops: Vec<Vec<Ce>>, wi: usize, r: f64, semi: f64) -> R<Vec<Vec<Ce>>> {
        // Same cone, expressed with the axis pointing towards the apex (negative semi-angle, apex at v > 0): the
        // layout the kernel's own revolved cones have (u and v both reverse, so the natural normal is unchanged).
        let (r, semi) = if semi > 0.0 {
            if let Surface::Cone { frame, semi_angle, .. } = surface {
                *frame = ck_geom::Frame { o: frame.o, x: frame.x, y: -frame.y, z: -frame.z };
                *semi_angle = -*semi_angle;
            }
            (r, -semi)
        } else {
            (r, semi)
        };
        let Surface::Cone { frame, .. } = &*surface else { unreachable!() };
        let tan = semi.tan();
        if tan.abs() < 1e-9 {
            return Err(gerr(format!("face #{fid}: cone without taper")));
        }
        let apex = frame.o + frame.z * (-r / tan);
        let ring = loops[wi].clone();
        let va = self.ce_start(&ring[0]);
        let pa = self.vpos(va);
        let len = pa.dist(apex);
        if !(len > 1e-9) {
            return Err(gerr(format!("face #{fid}: cone loop lies on the apex")));
        }
        let vapex = self.vertex_at(apex);
        let seam = self.body.add_edge(Curve::line_through(apex, pa), 0.0, len, vapex, va);
        let mut joined = ring;
        joined.push(Ce::new(seam, true));
        joined.push(Ce::jump(seam, false));
        let mut out = vec![joined];
        for (i, l) in loops.into_iter().enumerate() {
            if i != wi {
                out.push(l);
            }
        }
        Ok(out)
    }

    /// A face of a surface of revolution bounded by one loop round the axis reaches the axis where its profile ends on it
    /// (a dished end; the file marks the pole with a loop of one vertex and no edge): seam along the profile, at the
    /// azimuth of the loop's first vertex, to the pole and back. The pole is the end of the profile on the side of the
    /// loop the face lies on (to the left of the loop, to the right for a reversed face).
    fn revolution_cap_seam(&mut self, fid: i64, surface: &Surface, sense: bool, loops: Vec<Vec<Ce>>, wi: usize) -> R<Vec<Vec<Ce>>> {
        let Surface::Revolution { profile, axis_o, axis } = surface else { unreachable!() };
        let (o, z) = (*axis_o, *axis);
        let (a, b) = profile.range();
        let ring = loops[wi].clone();
        let va = self.ce_start(&ring[0]);
        let pa = self.vpos(va);
        let (u, ta) = surface.closest_param(pa);
        let (su, cu) = u.sin_cos();
        let rot = move |w: Vec3| w * cu + z * (z.dot(w) * (1.0 - cu)) + z.cross(w) * su;
        let curve = profile.transform(|p| o + rot(p - o), rot);
        if !(a.is_finite() && b.is_finite()) || curve.eval(ta).dist(pa) > 10.0 * geo_tol(pa) {
            return Err(gerr(format!("face #{fid}: revolution seam does not meet its loop")));
        }
        let pts = self.ce_points(&ring[0], 8);
        let n = if sense { surface.normal(u, ta) } else { -surface.normal(u, ta) };
        let tp = if n.cross(pts[1] - pts[0]).dot(curve.deriv(ta)) > 0.0 { b } else { a };
        let pole = curve.eval(tp);
        if (pole - o).cross(z).len() > 10.0 * geo_tol(pole) {
            return Err(uerr(format!("face #{fid}: revolution face with one loop wrapping its axis whose profile does not reach the axis on the face's side (needs poles/seams)")));
        }
        if !((tp - ta).abs() > 1e-12) {
            return Err(gerr(format!("face #{fid}: zero-length seam")));
        }
        let vp = self.vertex_at(pole);
        let (lo, hi, vlo, vhi) = if ta < tp { (ta, tp, va, vp) } else { (tp, ta, vp, va) };
        let e = self.body.add_edge(curve, lo, hi, vlo, vhi);
        let to_pole_rev = ta > tp;
        let mut joined = ring;
        joined.push(Ce { meridian: true, ..Ce::new(e, to_pole_rev) });
        joined.push(Ce { meridian: true, ..Ce::jump(e, !to_pole_rev) });
        let mut out = vec![joined];
        for (i, l) in loops.into_iter().enumerate() {
            if i != wi {
                out.push(l);
            }
        }
        Ok(out)
    }

    fn sphere_seam(&mut self, fid: i64, surface: &Surface, sense: bool, loops: Vec<Vec<Ce>>, wrap: &[usize], w: &[i32]) -> R<Vec<Vec<Ce>>> {
        let Surface::Sphere { frame, r } = surface else { unreachable!() };
        let (c, axis) = (frame.o, frame.z);
        if wrap.iter().any(|&i| w[i].abs() != 1) || wrap.len() > 2 {
            return Err(uerr(format!("face #{fid}: sphere face with {} wrapping loop(s)", wrap.len())));
        }
        let azimuth = |p: Vec3| -> R<Vec3> {
            let d = p - c;
            let h = d - axis * d.dot(axis);
            if h.len() < 1e-9 * r.max(1.0) {
                return Err(uerr(format!("face #{fid}: sphere face bounded by a great circle through the poles")));
            }
            Ok(h.normalize())
        };
        let mut out: Vec<Vec<Ce>> = vec![];
        let azimuth_ok = |p: Vec3| {
            let d = p - c;
            (d - axis * d.dot(axis)).len() >= 1e-9 * r.max(1.0)
        };
        let off_axis = |this: &Self, ring: &mut Vec<Ce>| {
            if let Some(k) = (0..ring.len()).find(|&k| azimuth_ok(this.vpos(this.ce_start(&ring[k])))) {
                ring.rotate_left(k);
            }
        };
        if wrap.len() == 1 {
            let mut ring = loops[wrap[0]].clone();
            off_axis(self, &mut ring);
            let va = self.ce_start(&ring[0]);
            let pa = self.vpos(va);
            // the face lies to the left of the loop seen along its normal: north of a loop that goes round the axis the
            // positive way on an outward face. The way round is that of the whole loop, not of one edge's tangent (on a
            // notched rim an edge can run along a meridian, or back against the rim)
            let mut turn = 0.0;
            for ce in &ring {
                let pts = self.ce_points(ce, 8);
                for p in pts.windows(2) {
                    let h = |p: Vec3| (p - c) - axis * (p - c).dot(axis);
                    let (a, b) = (h(p[0]), h(p[1]));
                    turn += a.cross(b).dot(axis).atan2(a.dot(b));
                }
            }
            let north = (turn > 0.0) == sense;
            let xdir = if north { axis } else { -axis };
            let e = azimuth(pa)?;
            let t0 = (pa - c).dot(e).atan2((pa - c).dot(xdir));
            if !(t0 > 1e-9) {
                return Err(gerr(format!("face #{fid}: sphere cap loop lies on the pole")));
            }
            let pole = self.body.add_vertex(c + xdir * *r);
            let seam = self.body.add_edge(Curve::circle_x(c, xdir.cross(e), xdir, *r), 0.0, t0, pole, va);
            let mut joined = ring;
            joined.push(Ce::new(seam, true));
            joined.push(Ce::jump(seam, false));
            out.push(joined);
        } else {
            if w[wrap[0]] == w[wrap[1]] {
                return Err(SldprtError::new("topology.orientation", format!("face #{fid}: both wrapping loops run the same way round the axis")));
            }
            let mut a = loops[wrap[0]].clone();
            off_axis(self, &mut a);
            let mut bl = loops[wrap[1]].clone();
            let va = self.ce_start(&a[0]);
            let pa = self.vpos(va);
            let ea = azimuth(pa)?;
            let ua = (pa - c).dot(frame.y).atan2((pa - c).dot(frame.x));
            let Some(k) = self.vertex_at_azimuth(&bl, frame, ua) else {
                if self.need_split.is_empty() {
                    return Err(uerr(format!("face #{fid}: sphere band whose two loops have no vertices at a common azimuth")));
                }
                return Ok(loops);
            };
            bl.rotate_left(k);
            let vb = self.ce_start(&bl[0]);
            let pb = self.vpos(vb);
            let ang = |p: Vec3| (p - c).dot(ea).atan2((p - c).dot(axis));
            let (ta, tb) = (ang(pa), ang(pb));
            if (ta - tb).abs() < 1e-9 {
                return Err(gerr(format!("face #{fid}: zero-length seam")));
            }
            let curve = Curve::circle_x(c, axis.cross(ea), axis, *r);
            let (lo, hi, vlo, vhi) = if ta < tb { (ta, tb, va, vb) } else { (tb, ta, vb, va) };
            let seam = self.body.add_edge(curve, lo, hi, vlo, vhi);
            let fwd_rev = ta > tb;
            let mut joined = a;
            joined.push(Ce::new(seam, fwd_rev));
            joined.extend(bl);
            joined.push(Ce::new(seam, !fwd_rev));
            out.push(joined);
        }
        for (i, l) in loops.into_iter().enumerate() {
            if !wrap.contains(&i) {
                out.push(l);
            }
        }
        Ok(out)
    }

    /// Outer loop first. Planar faces: by signed area about the outward normal (a negative outer area is an
    /// orientation error); other faces: by extent of the loop's bounding box.
    fn order_loops(&self, fid: i64, surface: &Surface, sense: bool, loops: Vec<Vec<Ce>>) -> R<Vec<Vec<Ce>>> {
        if let Surface::Plane { frame } = surface {
            let n = if sense { frame.z } else { -frame.z };
            let mut areas: Vec<(f64, Vec<Ce>)> = loops
                .into_iter()
                .map(|ring| {
                    let mut poly: Vec<Vec3> = vec![];
                    for ce in &ring {
                        let mut p = self.ce_points(ce, self.samples(ce));
                        p.pop();
                        poly.extend(p);
                    }
                    let mut acc = Vec3::ZERO;
                    for i in 0..poly.len() {
                        acc = acc + poly[i].cross(poly[(i + 1) % poly.len()]);
                    }
                    (0.5 * acc.dot(n), ring)
                })
                .collect();
            areas.sort_by(|a, b| b.0.total_cmp(&a.0));
            if let Some((a, _)) = areas.first() {
                if *a < 0.0 && a.abs() > 1e-9 {
                    return Err(SldprtError::new("topology.orientation", format!("face #{fid}: planar face loop runs clockwise about the face's outward normal")));
                }
            }
            return Ok(areas.into_iter().map(|(_, r)| r).collect());
        }
        if loops.len() < 2 {
            return Ok(loops);
        }
        let mut ext: Vec<(f64, Vec<Ce>)> = loops
            .into_iter()
            .map(|ring| {
                let pts: Vec<Vec3> = ring.iter().flat_map(|ce| self.ce_points(ce, 8)).collect();
                let (lo, hi) = bbox_of(&pts);
                (lo.dist(hi), ring)
            })
            .collect();
        ext.sort_by(|a, b| b.0.total_cmp(&a.0));
        Ok(ext.into_iter().map(|(_, r)| r).collect())
    }
}

/// Start and end parameter (in travel order) of an edge from `ta` to `tb` on a closed spline over `range`, running
/// with increasing parameter when `inc`, when one end sits at the closing point and must be read as the other end of the
/// range for the edge to run its way (`None`: the plain order already does, or neither end is at the closing point).
fn closing_ends((d0, d1): (f64, f64), ta: f64, tb: f64, inc: bool) -> Option<(f64, f64)> {
    let at = |t: f64, d: f64| (t - d).abs() <= 1e-7 * (d1 - d0);
    match inc {
        true if ta > tb && at(tb, d0) => Some((ta, d1)),
        true if ta > tb && at(ta, d1) => Some((d0, tb)),
        false if ta < tb && at(ta, d0) => Some((d1, tb)),
        false if ta < tb && at(tb, d1) => Some((ta, d0)),
        _ => None,
    }
}

/// Frame about the axis of a surface periodic in u (z along the axis): azimuths for loop windings and seams.
fn axis_frame(surface: &Surface) -> Option<ck_geom::Frame> {
    match surface {
        Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } | Surface::Sphere { frame, .. } | Surface::Torus { frame, .. } => Some(*frame),
        Surface::Revolution { profile, axis_o, axis } => {
            let (a, b) = profile.range();
            let t = if a.is_finite() && b.is_finite() { 0.5 * (a + b) } else { 0.0 };
            let off = profile.eval(t) - *axis_o;
            Some(frame_from(*axis_o, *axis, off))
        }
        _ => None,
    }
}

/// The same surface, closed in parameter `d`, with its closing isoline moved to `s` (the parameter range becomes
/// `[s, s + period]`): the knot `s` is raised to multiplicity `degree` and the two halves of the net swap places. Only for a
/// clamped net whose end rows coincide; `None` when the result does not reproduce the surface.
fn rotate_closed(surface: &Surface, d: usize, s: f64) -> Option<Surface> {
    let Surface::BSpline(orig) = surface else { return None };
    let bs: BSplineSurface = if d == 0 { (**orig).clone() } else { orig.transposed() };
    let bs = clamp_u(&bs)?;
    let (p, n) = (bs.deg_u, bs.nu);
    let k = &bs.knots_u;
    let (u0, u1) = (k[p], k[n]);
    let per = u1 - u0;
    if !(s > u0 + 1e-9 * per && s < u1 - 1e-9 * per) || k[..=p].iter().any(|&x| x != u0) || k[n..].iter().any(|&x| x != u1) {
        return None;
    }
    let m = k.iter().filter(|&&x| (x - s).abs() <= 1e-12 * per).count();
    if m > p {
        return None;
    }
    let ins = if m < p { bs.insert_knot_u(s, p - m) } else { bs.clone() };
    let kk = &ins.knots_u;
    let j = kk.iter().position(|&x| (x - s).abs() <= 1e-12 * per)?;
    let n2 = ins.nu;
    let nv = ins.nv;
    let mut knots = vec![s; p + 1];
    knots.extend(kk[j + p..n2].iter().copied());
    knots.extend(std::iter::repeat_n(u1, p));
    knots.extend(kk[p + 1..j].iter().map(|x| x + per));
    knots.extend(std::iter::repeat_n(s + per, p + 1));
    let rows: Vec<usize> = (j - 1..n2).chain(1..j).collect();
    if rows.len() != n2 || knots.len() != n2 + p + 1 {
        return None;
    }
    let ctrl: Vec<Vec3> = rows.iter().flat_map(|&i| (0..nv).map(move |c| (i, c))).map(|(i, c)| ins.cp(i, c)).collect();
    let weights = ins.weights.as_ref().map(|_| rows.iter().flat_map(|&i| (0..nv).map(move |c| (i, c))).map(|(i, c)| ins.weight(i, c)).collect());
    let out = BSplineSurface::new(p, ins.deg_v, knots, ins.knots_v.clone(), n2, nv, ctrl, weights).ok()?;
    // the same surface: u maps to u (or u + period below s)
    let ((_, _), (v0, v1)) = out.domain();
    let scale = 1.0 + bs.eval(u0, v0).len();
    for a in 0..12 {
        for b in 0..5 {
            let u = u0 + per * (a as f64 + 0.31) / 12.0;
            let v = v0 + (v1 - v0) * (b as f64 + 0.43) / 5.0;
            let un = if u < s { u + per } else { u };
            if out.eval(un, v).dist(bs.eval(u, v)) > 1e-9 * scale {
                return None;
            }
        }
    }
    let out = if d == 0 { out } else { out.transposed() };
    Some(Surface::BSpline(Box::new(out)))
}

/// The same surface with a clamped knot vector in u (an unclamped, periodic-style net is cut to its domain).
fn clamp_u(bs: &BSplineSurface) -> Option<BSplineSurface> {
    let (u0, u1) = bs.domain().0;
    let s = reverse_u(&clamp_start_u(&reverse_u(&clamp_start_u(bs)?))?);
    // the same surface over the same domain
    let ((_, _), (v0, v1)) = s.domain();
    let scale = 1.0 + bs.eval(u0, v0).len();
    for a in 0..=10 {
        for b in 0..5 {
            let (u, v) = (u0 + (u1 - u0) * a as f64 / 10.0, v0 + (v1 - v0) * (b as f64 + 0.43) / 5.0);
            if s.eval(u, v).dist(bs.eval(u, v)) > 1e-9 * scale {
                return None;
            }
        }
    }
    Some(s)
}

/// Knots at the start of the u domain raised to multiplicity `degree + 1` (the net cut there).
fn clamp_start_u(bs: &BSplineSurface) -> Option<BSplineSurface> {
    let p = bs.deg_u;
    let u0 = bs.domain().0 .0;
    let tol = 1e-12 * (1.0 + u0.abs() + (bs.domain().0 .1 - u0).abs());
    let mult = |k: &[f64]| k.iter().filter(|&&y| (y - u0).abs() <= tol).count();
    if bs.knots_u[..=p].iter().all(|&x| (x - u0).abs() <= tol) {
        return Some(bs.clone());
    }
    let m = mult(&bs.knots_u);
    let s = if m < p { bs.insert_knot_u(u0, p - m) } else { bs.clone() };
    let k = &s.knots_u;
    let j0 = k.iter().position(|&y| (y - u0).abs() <= tol)?;
    if mult(k) != p || j0 == 0 {
        return None;
    }
    let i0 = j0 - 1;
    let mut knots = vec![u0; p + 1];
    knots.extend(k[j0 + p..].iter().copied());
    let nu = s.nu - i0;
    let nv = s.nv;
    let ctrl: Vec<Vec3> = s.ctrl[i0 * nv..].to_vec();
    let weights = s.weights.as_ref().map(|w| w[i0 * nv..].to_vec());
    BSplineSurface::new(p, s.deg_v, knots, s.knots_v.clone(), nu, nv, ctrl, weights).ok()
}

/// The same surface with u running the other way (u -> -u).
fn reverse_u(bs: &BSplineSurface) -> BSplineSurface {
    let nv = bs.nv;
    let rows: Vec<usize> = (0..bs.nu).rev().collect();
    BSplineSurface {
        knots_u: bs.knots_u.iter().rev().map(|x| -x).collect(),
        ctrl: rows.iter().flat_map(|&i| bs.ctrl[i * nv..(i + 1) * nv].iter().copied()).collect(),
        weights: bs.weights.as_ref().map(|w| rows.iter().flat_map(|&i| w[i * nv..(i + 1) * nv].iter().copied()).collect()),
        ..bs.clone()
    }
}

/// Radius (mm) of the pipe that stands for a sharp edge a blend's ball runs along.
const EDGE_PIPE: f64 = 1e-7;

/// The pipe of radius [`EDGE_PIPE`] round `c` as a B-spline surface (u along the curve, v once round, the natural normal
/// pointing out), on cross-sections taken at equal steps of the parameter in a frame carried along the curve
/// (parallel transport).
fn spline_pipe(c: &Curve) -> Option<Surface> {
    let (t0, t1) = c.range();
    if !(t0.is_finite() && t1.is_finite() && t1 > t0) {
        return None;
    }
    let Curve::BSpline(bs) = c else { return None };
    let n = (4 * bs.ctrl.len()).clamp(64, 400);
    let m = 9usize;
    let mut grid: Vec<Vec<Vec3>> = vec![];
    let mut u: Vec<f64> = vec![];
    let mut frame: Option<(Vec3, Vec3)> = None;
    let mut last: Option<Vec3> = None;
    for i in 0..=n {
        let t = t0 + (t1 - t0) * i as f64 / n as f64;
        let p = c.eval(t);
        let tan = c.deriv(t);
        if tan.len() < 1e-12 {
            return None;
        }
        let tan = tan.normalize();
        let (n1, n2) = match frame {
            None => {
                let a = if tan.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
                let n1 = (a - tan * a.dot(tan)).normalize();
                (n1, tan.cross(n1))
            }
            Some((p1, _)) => {
                let n1 = (p1 - tan * p1.dot(tan)).normalize();
                (n1, tan.cross(n1))
            }
        };
        frame = Some((n1, n2));
        if let Some(l) = last {
            if l.dist(p) < 1e-6 {
                continue;
            }
            u.push(u[u.len() - 1] + l.dist(p));
        } else {
            u.push(0.0);
        }
        last = Some(p);
        grid.push((0..m).map(|k| {
            let a = -TAU * k as f64 / (m - 1) as f64;
            p + (n1 * a.cos() + n2 * a.sin()) * EDGE_PIPE
        }).collect());
    }
    if grid.len() < 4 {
        return None;
    }
    let v: Vec<f64> = (0..m).map(|k| k as f64 / (m - 1) as f64).collect();
    fit::grid_surface(&grid, &u, &v, 3, 3).ok().map(|s| Surface::BSpline(Box::new(s)))
}

/// The most cross-sections a blend's spine is followed in between its chart points ([`B::march_locus`]).
const MAX_MARCH: usize = 2000;

/// How a rolling-ball blend is built: `nearest`, its refined sections measured also where the surface comes nearest
/// them; `march`, its chart spine followed between the chart points; `chart`, its centres held to the chart points: of the
/// near and the far side of a support the one the chart is on, a blend as a support by its whole tube, and no centre at a
/// chart point past the end of a support.
#[derive(Clone, Copy, Default)]
struct BlendTry {
    nearest: bool,
    march: bool,
    chart: bool,
}

/// The part of the ball's circle the cross-sections of a blend's surface are.
#[derive(Clone, Copy, PartialEq, Debug)]
enum Arcs {
    /// From contact to contact, and on past both by this fraction of the angle between them.
    Past(f64),
    /// From one angle to another, both measured from the middle between the contacts: any part of the circle.
    Window(f64, f64),
}

impl Arcs {
    fn key(self) -> [u64; 2] {
        match self {
            Arcs::Past(w) => [w.to_bits(), u64::MAX],
            Arcs::Window(a, b) => [a.to_bits(), b.to_bits()],
        }
    }
}

/// The angle a blend's arcs have when it is the support of another as a tube ([`B::tube`]): a whole turn and a little
/// more, so that no contact is at the end of the arcs.
const TUBE_ARC: f64 = 2.25 * PI;
/// How far a blend is taken past its contacts for a face or an edge, narrowest first, until its vertices are on it.
const WIDTHS: [f64; 2] = [0.25, 0.5];

/// Fraction of a B-spline's parameter range added at each end when it is extended as a blend support.
const SUPPORT_EXTENSION: f64 = 0.5;

/// `c` with its end span continued as the same polynomial (rational: in homogeneous coordinates) by `len` past the end of
/// the domain, at most by the end span's own length (further out the polynomial wanders off); unchanged on the domain.
fn extend_curve_hi(c: &BSplineCurve, len: f64) -> Option<BSplineCurve> {
    let p = c.degree;
    let c = c.clamp_ends();
    let (a, b) = c.domain();
    let k = c.knots.iter().copied().filter(|&k| k < b && k > a).fold(a, f64::max);
    let len = len.min(b - k);
    if p == 0 || !(len > 0.0) || !(b > a) {
        return None;
    }
    let (left, right) = if k > a { let (l, r) = c.split(k); (Some(l), r) } else { (None, c.clone()) };
    if right.ctrl.len() != p + 1 {
        return None;
    }
    let mut q: Vec<[f64; 4]> = (0..=p).map(|i| {
        let w = right.weight(i);
        let x = right.ctrl[i];
        [x.x * w, x.y * w, x.z * w, w]
    }).collect();
    let t = (b + len - k) / (b - k);
    let mut ext = vec![q[0]];
    for r in 1..=p {
        for i in 0..=p - r {
            for d in 0..4 {
                q[i][d] = (1.0 - t) * q[i][d] + t * q[i + 1][d];
            }
        }
        ext.push(q[0]);
    }
    if ext.iter().any(|h| !(h[3] > 1e-9)) {
        return None; // a weight would vanish: no extension
    }
    let (mut ctrl, mut wts, mut knots) = (vec![], vec![], vec![]);
    if let Some(l) = &left {
        for i in 0..l.ctrl.len() - 1 {
            ctrl.push(l.ctrl[i]);
            wts.push(l.weight(i));
        }
        knots.extend_from_slice(&l.knots[..l.ctrl.len()]);
        knots.extend(std::iter::repeat_n(k, p));
    } else {
        knots.extend(std::iter::repeat_n(k, p + 1));
    }
    for h in &ext {
        ctrl.push(Vec3::new(h[0] / h[3], h[1] / h[3], h[2] / h[3]));
        wts.push(h[3]);
    }
    knots.extend(std::iter::repeat_n(b + len, p + 1));
    if c.weights.is_some() { BSplineCurve::new_rational(p, knots, ctrl, wts).ok() } else { BSplineCurve::new(p, knots, ctrl).ok() }
}

/// `c` continued past both ends of its domain by `frac` of its parameter range (the end spans' polynomials).
fn extend_curve(c: &BSplineCurve, frac: f64) -> Option<BSplineCurve> {
    let (a, b) = c.domain();
    let len = (b - a) * frac;
    let hi = extend_curve_hi(c, len)?;
    let (_, b2) = hi.domain();
    let lo = extend_curve_hi(&hi.reversed(), len)?.reversed();
    // the two reversals move every parameter up by the low end's extension: shift back so that the old domain keeps its
    // parameters
    let shift = lo.domain().1 - b2;
    let mut out = lo;
    for k in out.knots.iter_mut() {
        *k -= shift;
    }
    Some(out)
}

/// `s` continued past both ends of its u domain (each row of the control net as a curve in u).
fn extend_surface_u(s: &BSplineSurface, frac: f64) -> Option<BSplineSurface> {
    let mut rows = vec![];
    for j in 0..s.nv {
        let ctrl: Vec<Vec3> = (0..s.nu).map(|i| s.cp(i, j)).collect();
        let c = match &s.weights {
            Some(_) => BSplineCurve::new_rational(s.deg_u, s.knots_u.clone(), ctrl, (0..s.nu).map(|i| s.weight(i, j)).collect()).ok()?,
            None => BSplineCurve::new(s.deg_u, s.knots_u.clone(), ctrl).ok()?,
        };
        rows.push(extend_curve(&c, frac)?);
    }
    let (nu, knots) = (rows[0].ctrl.len(), rows[0].knots.clone());
    if rows.iter().any(|r| r.ctrl.len() != nu || r.knots != knots) {
        return None;
    }
    let mut ctrl = vec![Vec3::new(0.0, 0.0, 0.0); nu * s.nv];
    let mut w = vec![1.0; nu * s.nv];
    for (j, r) in rows.iter().enumerate() {
        for i in 0..nu {
            ctrl[i * s.nv + j] = r.ctrl[i];
            w[i * s.nv + j] = r.weight(i);
        }
    }
    BSplineSurface::new(s.deg_u, s.deg_v, knots, s.knots_v.clone(), nu, s.nv, ctrl, s.weights.as_ref().map(|_| w)).ok()
}

/// A blend support as the blend sees it: B-spline profiles and surfaces continued past their domain (a blend's spine can
/// run on past the end of a support's spline, where its contact is on the support's natural extension). `None` when
/// nothing needs extending (analytic surfaces) or the extension cannot be made.
fn extended_support(s: &Surface) -> Option<Surface> {
    let ext_c = |c: &Curve| match c {
        Curve::BSpline(b) if b.start().dist(b.end()) > 1e-6 => extend_curve(b, SUPPORT_EXTENSION).map(Curve::BSpline),
        _ => None,
    };
    match s {
        Surface::Extrusion { profile, dir } => Some(Surface::Extrusion { profile: Box::new(ext_c(profile)?), dir: *dir }),
        Surface::Revolution { profile, axis_o, axis } => Some(Surface::Revolution { profile: Box::new(ext_c(profile)?), axis_o: *axis_o, axis: *axis }),
        Surface::BSpline(b) => {
            // a direction in which the surface closes up is not extended (the continuation would leave the surface)
            let ((u0, u1), (v0, v1)) = b.domain();
            let closed_u = (0..=8).all(|k| {
                let v = v0 + (v1 - v0) * k as f64 / 8.0;
                b.eval(u0, v).dist(b.eval(u1, v)) < 1e-6
            });
            let closed_v = (0..=8).all(|k| {
                let u = u0 + (u1 - u0) * k as f64 / 8.0;
                b.eval(u, v0).dist(b.eval(u, v1)) < 1e-6
            });
            let mut e = (**b).clone();
            if !closed_u {
                e = extend_surface_u(&e, SUPPORT_EXTENSION)?;
            }
            if !closed_v {
                e = extend_surface_u(&e.transposed(), SUPPORT_EXTENSION)?.transposed();
            }
            (!closed_u || !closed_v).then(|| Surface::BSpline(Box::new(e)))
        }
        Surface::Offset { base, dist } => Some(Surface::Offset { base: Box::new(extended_support(base)?), dist: *dist }),
        _ => None,
    }
}

/// The periods of a surface that closes on itself in both parameters.
fn closed_both_ways(s: &Surface) -> Option<(f64, f64)> {
    match s {
        Surface::Offset { base, .. } => closed_both_ways(base),
        Surface::BSpline(b) => {
            let ((u0, u1), (v0, v1)) = b.domain();
            let meet = |a: Vec3, z: Vec3| a.dist(z) <= 1e-6 * (1.0 + a.len());
            let closed = (0..=8).all(|k| {
                let (u, v) = (u0 + (u1 - u0) * k as f64 / 8.0, v0 + (v1 - v0) * k as f64 / 8.0);
                meet(s.eval(u0, v), s.eval(u1, v)) && meet(s.eval(u, v0), s.eval(u, v1))
            });
            closed.then_some((u1 - u0, v1 - v0))
        }
        _ => match s.periods() {
            (Some(u), Some(v)) => Some((u, v)),
            _ => None,
        },
    }
}

/// The torus a spun circle is, where the circle's plane holds the axis and stays clear of it.
fn spun_torus(s: &Surface) -> Option<Surface> {
    let Surface::Revolution { profile, axis_o, axis } = s else { return None };
    let Curve::Circle { frame: c, r } = profile.as_ref() else { return None };
    let from = c.o - *axis_o;
    let along = *axis * from.dot(*axis);
    let out = from - along;
    let major = out.len();
    if c.z.dot(*axis).abs() > 1e-9 || from.dot(c.z).abs() > 1e-9 * (1.0 + major) || major <= r * (1.0 + 1e-9) {
        return None;
    }
    Some(Surface::Torus { frame: frame_from(*axis_o + along, *axis, out), major, minor: *r })
}

fn shift_pc(pc: &Curve2, du: f64, dv: f64) -> Curve2 {
    let d = Vec2::new(du, dv);
    match pc {
        Curve2::Line { o, d: dd } => Curve2::Line { o: *o + d, d: *dd },
        Curve2::Circle { c, x, r, ccw } => Curve2::Circle { c: *c + d, x: *x, r: *r, ccw: *ccw },
        Curve2::Ellipse { c, x, a, b, ccw } => Curve2::Ellipse { c: *c + d, x: *x, a: *a, b: *b, ccw: *ccw },
        Curve2::BSpline(b) => Curve2::BSpline(b.map(|p| p + d)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A closed cubic tube with uniform (unclamped) knots in u: rows wrap round, the last three repeat the first.
    fn periodic_tube() -> BSplineSurface {
        let m = 8; // distinct rows
        let p = 3;
        let nu = m + p;
        let mut ctrl = vec![];
        for i in 0..nu {
            let a = TAU * (i % m) as f64 / m as f64;
            for j in 0..2 {
                ctrl.push(Vec3::new(10.0 * a.cos(), 7.0 * a.sin(), 5.0 * j as f64));
            }
        }
        let knots_u: Vec<f64> = (0..nu + p + 1).map(|k| k as f64).collect();
        BSplineSurface::new(p, 1, knots_u, vec![0.0, 0.0, 1.0, 1.0], nu, 2, ctrl, None).unwrap()
    }

    #[test]
    fn closing_isoline_moves_and_the_surface_stays() {
        let bs = periodic_tube();
        let s0 = Surface::BSpline(Box::new(bs.clone()));
        let (cu, cv) = ck_geom::pcurve::closed_periods(&s0);
        assert!(cu.is_some() && cv.is_none());
        let (u0, u1) = bs.domain().0;
        let c = clamp_u(&bs).unwrap();
        assert_eq!(c.domain().0, (u0, u1));
        for s in [u0 + 0.37 * (u1 - u0), u0 + 0.5 * (u1 - u0), u0 + 1.0] {
            let Some(Surface::BSpline(r)) = rotate_closed(&s0, 0, s) else { panic!("rotation at {s}") };
            assert!((r.domain().0 .0 - s).abs() < 1e-12 && (r.domain().0 .1 - s - (u1 - u0)).abs() < 1e-12);
            for k in 0..40 {
                let u = u0 + (u1 - u0) * (k as f64 + 0.5) / 40.0;
                let un = if u < s { u + (u1 - u0) } else { u };
                assert!(r.eval(un, 0.3).dist(bs.eval(u, 0.3)) < 1e-9);
            }
            // still closed, now at s
            assert!(ck_geom::pcurve::closed_periods(&Surface::BSpline(r.clone())).0.is_some());
        }
        // the same in v
        let t = Surface::BSpline(Box::new(bs.transposed()));
        let Some(Surface::BSpline(r)) = rotate_closed(&t, 1, u0 + 1.5) else { panic!("rotation in v") };
        assert!(r.eval(0.3, u0 + 2.0).dist(bs.eval(u0 + 2.0, 0.3)) < 1e-9);
    }

    /// A barrel: a lemon torus (negative major radius, the tube centre across the axis) between two planar caps, all
    /// in one shell. Every face is built (the lemon read as a revolution with a seam between its two rims) and the
    /// volume is the integral of the barrel's cross-sections.
    #[test]
    fn lemon_torus_barrel_is_a_closed_solid_with_its_volume() {
        let (m, rr, h) = (-0.03f64, 0.04f64, 0.02f64);
        let rad = |z: f64| m + (rr * rr - z * z).sqrt();
        let sn = |id, geom| IrSurfaceNode { id, geom, sense_plus: true };
        let surfaces = vec![
            sn(1, IrSurface::Torus { c: [0.0; 3], axis: [0.0, 0.0, 1.0], major: m, minor: rr, x: [1.0, 0.0, 0.0] }),
            sn(2, IrSurface::Plane { o: [0.0, 0.0, h], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0] }),
            sn(3, IrSurface::Plane { o: [0.0, 0.0, -h], n: [0.0, 0.0, -1.0], x: [1.0, 0.0, 0.0] }),
        ];
        let circle = |id, z: f64| IrCurveNode { id, geom: IrCurve::Circle { c: [0.0, 0.0, z], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0], r: rad(z) }, sense_plus: true };
        let curves = vec![circle(10, h), circle(11, -h)];
        let vertices = vec![IrVertex { id: 20, p: [rad(h), 0.0, h], tol: None }, IrVertex { id: 21, p: [rad(-h), 0.0, -h], tol: None }];
        let edges = vec![IrEdge { id: 30, curve: Some(0), start: Some(0), end: Some(0), fin_curve: None, tol: None }, IrEdge { id: 31, curve: Some(1), start: Some(1), end: Some(1), fin_curve: None, tol: None }];
        let lp = |id, edge, forward| IrLoop { id, fins: vec![IrFin { edge, forward }], vertex: None };
        let face = |id, surface, loops| IrFace { id, surface: Some(surface), same_sense: true, loops, back: false, colour: None, sw_id: None, sw_ids: vec![] };
        let faces = vec![face(40, 0, vec![lp(50, 0, false), lp(51, 1, true)]), face(41, 1, vec![lp(52, 0, true)]), face(42, 2, vec![lp(53, 1, false)])];
        let shell = IrShell { id: 60, faces };
        let body = IrBody { id: 70, kind: BodyKind::Solid, regions: vec![IrRegion { solid: true, shells: vec![shell] }], density: None, last_feature: None };
        let ir = Ir { schema: "test".into(), bodies: vec![body], surfaces, curves, vertices, edges, notes: vec![], import_sheets: false };
        let built = build(&[&ir], &Limits::default()).unwrap();
        assert!(built.parts[0].refused.is_empty(), "{:?}", built.parts[0].refused);
        assert_eq!(built.body.num_faces(), 3);
        let mut body = built.body;
        assert!(ck_check::validate(&body, 1e-6).is_empty(), "{:?}", ck_check::validate(&body, 1e-6));
        // Simpson over the cross-section areas (mm)
        let n = 2000;
        let dz = 2.0 * h / n as f64;
        let mut want = 0.0;
        for k in 0..=n {
            let z = -h + dz * k as f64;
            let w = if k == 0 || k == n { 1.0 } else if k % 2 == 1 { 4.0 } else { 2.0 };
            want += w * PI * rad(z).powi(2);
        }
        want *= dz / 3.0 * SCALE.powi(3);
        let got = ck_topo::mass::mass_props(&body).volume;
        assert!((got - want).abs() < 1e-6 * want, "volume {got} vs {want}");
        ck_topo::orient::flip_face(&mut body, FaceId(0));
        assert!(!ck_check::validate(&body, 1e-6).is_empty(), "a flipped face is caught");
    }

    /// A point near where a plane cuts a torus just below its crown (the two meet at a shallow angle): the meeting
    /// point found by Newton steps lies on both.
    #[test]
    fn shallow_meeting_point_lies_on_both_supports() {
        let fr = frame_from(Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0));
        let torus = Rc::new(Surface::Torus { frame: fr, major: 100.0, minor: 15.0 });
        let plane = Rc::new(Surface::Plane { frame: frame_from(Vec3::new(0.0, 0.0, 14.99), Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0)) });
        let sup = [torus.clone(), plane.clone()];
        for p in [Vec3::new(100.6, 3.0, 14.99), Vec3::new(99.0, -2.0, 14.98), Vec3::new(70.0, 70.0, 14.995)] {
            let c = B::project_meet(&sup, [0.0, 0.0], p).expect("meeting point");
            assert!(torus.distance(c) < 1e-6 && plane.distance(c) < 1e-6, "{c:?}");
            assert!(c.dist(p) < 2.0);
            // the rolling-ball centre 2 mm off both along their normals
            let c = B::project_meet(&sup, [2.0, 2.0], p + Vec3::new(0.0, 0.0, 2.0)).expect("offset meeting point");
            assert!((torus.distance(c) - 2.0).abs() < 1e-6 && (plane.distance(c) - 2.0).abs() < 1e-6, "{c:?}");
        }
    }


    /// A ball centre asked for again is answered from the memo with exactly what the search found, a different offset
    /// or point is not mistaken for a remembered one, and the support content (not its address) is the key.
    #[test]
    fn a_remembered_ball_centre_is_the_one_the_search_found() {
        let ctrl = vec![
            Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 10.0, 1.0), Vec3::new(0.0, 20.0, 0.0),
            Vec3::new(10.0, 0.0, 1.0), Vec3::new(10.0, 10.0, 2.0), Vec3::new(10.0, 20.0, 1.0),
            Vec3::new(20.0, 0.0, 0.0), Vec3::new(20.0, 10.0, 1.0), Vec3::new(20.0, 20.0, 0.0),
        ];
        let kv = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let patch = Rc::new(Surface::BSpline(Box::new(BSplineSurface::new(2, 2, kv.clone(), kv, 3, 3, ctrl, None).unwrap())));
        let wall = Rc::new(Surface::Plane { frame: frame_from(Vec3::new(5.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)) });
        let sup = [patch.clone(), wall.clone()];
        // (a copy of the same surface at another address)
        let sup2 = [Rc::new((*patch).clone()), Rc::new((*wall).clone())];
        let mut found = 0;
        let mut seen = vec![];
        for off in [[1.0, 1.0], [1.5, 1.0]] {
            for k in 0..8 {
                let p = Vec3::new(5.0, 2.0 + 2.0 * k as f64, 1.0);
                let fresh = B::project_offsets_search(&sup, off, p, false);
                assert_eq!(fresh, B::project_offsets(&sup, off, p));
                assert_eq!(fresh, B::project_offsets(&sup, off, p));
                assert_eq!(fresh, B::project_offsets(&sup2, off, p));
                found += fresh.is_some() as usize;
                seen.push(fresh);
            }
        }
        assert!(found >= 8, "only {found} ball centres found: {seen:?}");
        let both: Vec<_> = (0..8).filter_map(|k| Some((seen[k]?, seen[8 + k]?))).collect();
        assert!(both.iter().any(|(a, b)| a.dist(*b) > 1e-6), "an offset of 1.5 gave the answers of 1.0");
    }

    /// A tube face closed in u whose boundary is one ring round the tube plus a closed hole straddling the closing
    /// isoline (the end of a rounded wire with a dimple on the seam): the isoline moves into the gap beside the hole, the
    /// ring (which crosses it wherever it is) is split there for the next pass, and every pcurve then stays inside the
    /// domain -- none is dropped and nothing is loosened. Before, the hole's pcurve ran out of the domain below u = 0.
    #[test]
    fn a_closed_hole_on_the_seam_of_a_band_with_one_wrapping_ring_moves_the_isoline() {
        let h = std::f64::consts::FRAC_1_SQRT_2;
        let ring_pts = [(1., 0., 1.), (1., 1., h), (0., 1., 1.), (-1., 1., h), (-1., 0., 1.), (-1., -1., h), (0., -1., 1.), (1., -1., h), (1., 0., 1.)];
        let mut ctrl = vec![];
        let mut ws = vec![];
        for &(x, y, w) in &ring_pts {
            for z in [0.0, 4.0] {
                ctrl.push(Vec3::new(x, y, z));
                ws.push(w);
            }
        }
        let ku = vec![0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0];
        let tube = BSplineSurface::new(2, 1, ku, vec![0.0, 0.0, 1.0, 1.0], 9, 2, ctrl, Some(ws)).unwrap();
        let mut surface = Surface::BSpline(Box::new(tube));
        assert!(ck_geom::pcurve::closed_periods(&surface).0.is_some());
        let ir = Ir { schema: "test".into(), ..Default::default() };
        let mut b = builder(&ir);
        // the ring: a circle of the tube at z = 1, its vertex a quarter turn from the closing isoline (angle 0)
        let at = |a: f64, z: f64| Vec3::new(a.cos(), a.sin(), z);
        let rv = b.body.add_vertex(at(std::f64::consts::FRAC_PI_2, 1.0));
        let circle = Curve::circle_x(Vec3::new(0.0, 0.0, 1.0), Vec3::new(0.0, 0.0, 1.0), Vec3::new(0.0, 1.0, 0.0), 1.0);
        let ring = b.body.add_edge(circle, 0.0, TAU, rv, rv);
        // the hole: a closed curve on the tube round the point (angle 0, z = 2.5), 0.4 rad across
        let pts: Vec<Vec3> = (0..=24).map(|k| {
            let f = TAU * (k % 24) as f64 / 24.0;
            at(0.4 * f.cos(), 2.5 + 0.5 * f.sin())
        }).collect();
        let fit = b.fit_points(&pts).unwrap();
        let (t0, t1) = fit.domain();
        let hv = b.body.add_vertex(pts[0]);
        let hole = b.body.add_edge(Curve::BSpline(fit), t0, t1, hv, hv);
        let loops = vec![vec![Ce { ir_edge: 0, ..Ce::new(ring, false) }], vec![Ce { ir_edge: 1, ..Ce::new(hole, false) }]];
        let out = b.closed_spline_face(&mut surface, loops);
        assert_eq!(out.len(), 2);
        // the isoline is now away from the hole: all of its points lie inside one turn of the new domain, no jump
        let Surface::BSpline(bs) = &surface else { panic!("still a spline") };
        let ((u0, u1), _) = bs.domain();
        assert!((u1 - u0 - 1.0).abs() < 1e-9, "one turn: [{u0}, {u1}]");
        let us: Vec<f64> = pts.iter().map(|p| surface.closest_param(*p).0).collect();
        assert!(us.iter().all(|&u| u > u0 + 1e-3 && u < u1 - 1e-3), "{us:?} in [{u0}, {u1}]");
        let spread = us.iter().cloned().fold(f64::NEG_INFINITY, f64::max) - us.iter().cloned().fold(f64::INFINITY, f64::min);
        assert!(spread < 0.5, "the hole is one piece in uv: spread {spread}");
        // the ring crosses the closing isoline: one split asked for, on the ring, on the isoline
        assert_eq!(b.need_split.len(), 1, "{:?}", b.need_split);
        let p = b.need_split[0].1;
        assert!((p.z - 1.0).abs() < 1e-6 && (p.x * p.x + p.y * p.y - 1.0).abs() < 1e-6, "{p:?}");
        let (u, _) = surface.closest_param(p);
        let x = (u - u0).rem_euclid(1.0);
        assert!(x.min(1.0 - x) < 1e-6, "split at u = {u}, isoline at {u0}");
    }

    #[test]
    fn an_edge_ending_at_the_closing_point_runs_its_own_way() {
        // forward from 0.79 to the closing point (found at 0): the short arc up to 1, not back down to 0
        assert_eq!(closing_ends((0.0, 1.0), 0.79, 1e-16, true), Some((0.79, 1.0)));
        assert_eq!(closing_ends((0.0, 1.0), 1.0, 0.2, true), Some((0.0, 0.2)));
        assert_eq!(closing_ends((0.0, 1.0), 0.0, 0.3, false), Some((1.0, 0.3)));
        assert_eq!(closing_ends((0.0, 1.0), 0.3, 1.0, false), Some((0.3, 0.0)));
        // already in order, or no end at the closing point
        assert_eq!(closing_ends((0.0, 1.0), 0.0, 0.21, true), None);
        assert_eq!(closing_ends((0.0, 1.0), 0.6, 0.2, true), None);
    }

    /// A builder over `ir` with nothing built yet.
    fn builder(ir: &Ir) -> B<'_> {
        B { ir, body: Body::new(), geo: Rc::default(), touched: Default::default(), frames: vec![], verts: HashMap::new(), edges: HashMap::new(), approx: vec![], notes: vec![], splits: HashMap::new(), need_split: vec![], parts: vec![], vedges: None, balls: HashMap::new() }
    }

    fn sn(id: i64, geom: IrSurface) -> IrSurfaceNode {
        IrSurfaceNode { id, geom, sense_plus: true }
    }

    fn cn(id: i64, geom: IrCurve) -> IrCurveNode {
        IrCurveNode { id, geom, sense_plus: true }
    }

    #[test]
    fn an_extended_spline_is_its_end_spans_polynomial() {
        // a cubic Bezier: the extension is the same cubic (Bernstein form evaluated past 1)
        let ctrl = vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 2.0, 0.0), Vec3::new(3.0, 2.0, 1.0), Vec3::new(4.0, 0.0, 0.0)];
        let bez = BSplineCurve::bezier(ctrl.clone());
        let cubic = |t: f64| {
            let s = 1.0 - t;
            ctrl[0] * (s * s * s) + ctrl[1] * (3.0 * s * s * t) + ctrl[2] * (3.0 * s * t * t) + ctrl[3] * (t * t * t)
        };
        let e = extend_curve(&bez, 0.25).unwrap();
        assert_eq!(e.domain(), (-0.25, 1.25));
        for k in 0..=30 {
            let t = -0.25 + 1.5 * k as f64 / 30.0;
            assert!(e.eval(t).dist(cubic(t)) < 1e-12, "t {t}");
        }
        // several spans: unchanged on the domain, continued by at most the end span's length
        let knots = vec![0.0, 0.0, 0.0, 0.0, 0.25, 0.5, 1.0, 1.0, 1.0, 1.0];
        let ctrl: Vec<Vec3> = (0..6).map(|i| Vec3::new(i as f64, (i as f64 * 0.7).sin() * 3.0, (i * i) as f64 * 0.1)).collect();
        let c = BSplineCurve::new(3, knots, ctrl).unwrap();
        let e = extend_curve(&c, 0.5).unwrap();
        assert_eq!(e.domain(), (-0.25, 1.5));
        for k in 0..=40 {
            let t = k as f64 / 40.0;
            assert!(e.eval(t).dist(c.eval(t)) < 1e-12, "t {t}");
        }
        // smooth across the old ends
        for t in [0.0, 1.0] {
            let (a, b) = (e.eval(t - 1e-6), e.eval(t + 1e-6));
            let d = c.derivs(t, 1)[1];
            assert!(((b - a) * (1.0 / 2e-6) - d).len() < 1e-4 * d.len(), "tangent at {t}");
        }
    }

    #[test]
    fn a_spun_surface_has_the_files_natural_normal() {
        // the file's spun surface is (profile t, angle): its natural normal dP/dt x dP/dangle points into the axis for a
        // profile running up the axis, whatever our own parameter order
        let r = 0.02;
        let surfaces = vec![sn(1, IrSurface::Spun { profile: Some(0), base: [0.0; 3], axis: [0.0, 0.0, 1.0] })];
        let curves = vec![cn(2, IrCurve::Line { o: [r, 0.0, 0.0], d: [0.0, 0.0, 1.0] })];
        let ir = Ir { schema: "test".into(), surfaces, curves, ..Default::default() };
        let mut b = builder(&ir);
        let s = b.surface(0).unwrap();
        for p in [Vec3::new(20.0, 0.0, 5.0), Vec3::new(0.0, -20.0, -3.0), Vec3::new(-12.0, 16.0, 1.0)] {
            let (u, v, q) = s.closest_point(p);
            assert!(q.dist(p) < 1e-3, "{q:?}");
            let n = s.normal(u, v).normalize();
            let inward = Vec3::new(-p.x, -p.y, 0.0).normalize();
            assert!(n.dot(inward) > 0.999, "normal {n:?} at {p:?}");
        }
    }

    /// Two planes at right angles (z = 0 facing +z, x = 0 facing +x) and a 1 mm round between them along y.
    fn round_ir(support1: IrSurface) -> Ir {
        let r = 0.001;
        let surfaces = vec![
            sn(1, IrSurface::Plane { o: [0.0; 3], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0] }),
            sn(2, support1),
            sn(3, IrSurface::Blend { supports: [Some(0), Some(1)], support_plus: [true, true], spine: Some(0), spine_plus: true, range: [r, r], limits: [Some([r, -0.01, r]), Some([r, 0.01, r])] }),
        ];
        let curves = vec![cn(4, IrCurve::Line { o: [r, 0.0, r], d: [0.0, 1.0, 0.0] }), cn(5, IrCurve::Line { o: [0.0, 0.0, 0.0], d: [0.0, 1.0, 0.0] })];
        Ir { schema: "test".into(), surfaces, curves, ..Default::default() }
    }

    #[test]
    fn a_rolling_ball_blend_faces_away_from_its_ball() {
        let ir = round_ir(IrSurface::Plane { o: [0.0; 3], n: [1.0, 0.0, 0.0], x: [0.0, 1.0, 0.0] });
        let mut b = builder(&ir);
        let s = b.surface(2).unwrap();
        let ((u0, u1), (v0, v1)) = match &*s {
            Surface::BSpline(bs) => bs.domain(),
            _ => panic!("blend as a spline"),
        };
        for (fu, fv) in [(0.5, 0.5), (0.2, 0.1), (0.8, 0.9)] {
            let (u, v) = (u0 + (u1 - u0) * fu, v0 + (v1 - v0) * fv);
            let p = s.eval(u, v);
            let centre = Vec3::new(1.0, p.y, 1.0);
            assert!((p.dist(centre) - 1.0).abs() < 1e-5, "{p:?} on the ball");
            assert!(s.normal(u, v).normalize().dot((p - centre).normalize()) > 0.999, "normal at {p:?}");
        }
        // the same blend with its feet swapped (the spine reversed) still faces away from the ball
        let mut ir2 = ir.clone();
        if let IrSurface::Blend { spine_plus, .. } = &mut ir2.surfaces[2].geom {
            *spine_plus = false;
        }
        let mut b = builder(&ir2);
        let s = b.surface(2).unwrap();
        let Surface::BSpline(bs) = &*s else { panic!() };
        let ((u0, u1), (v0, v1)) = bs.domain();
        let (u, v) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        let p = s.eval(u, v);
        assert!(s.normal(u, v).normalize().dot((p - Vec3::new(1.0, p.y, 1.0)).normalize()) > 0.999);
    }

    /// The solids of one file at its saved states number their nodes differently and have most of them in common: a blend is
    /// built once for all of them, and taken by content with what building it recorded. One whose support has moved is not
    /// the same blend though its own node says the same, and nothing is kept outside [`keeping_memos`].
    #[test]
    fn a_blend_of_another_state_of_the_file_is_taken_by_content() {
        let wall = |x: f64| round_ir(IrSurface::Plane { o: [x, 0.0, 0.0], n: [1.0, 0.0, 0.0], x: [0.0, 1.0, 0.0] });
        // the same file with one more surface and one more curve in front of the others
        let shifted = |ir: &Ir| {
            let mut ir = ir.clone();
            ir.surfaces.insert(0, sn(90, IrSurface::Plane { o: [0.5, 0.0, 0.0], n: [0.0, 1.0, 0.0], x: [1.0, 0.0, 0.0] }));
            ir.curves.insert(0, cn(91, IrCurve::Line { o: [0.5, 0.0, 0.0], d: [1.0, 0.0, 0.0] }));
            for n in &mut ir.surfaces {
                if let IrSurface::Blend { supports, spine, .. } = &mut n.geom {
                    supports.iter_mut().chain([spine]).flatten().for_each(|i| *i += 1);
                }
            }
            ir
        };
        let rec = |b: &B| b.approx.iter().map(|a| format!("{} {:e}", a.what, a.max_err_mm)).collect::<Vec<_>>();
        let built = |ir: &Ir, s: usize| {
            let mut b = builder(ir);
            let out = (b.surface(s).unwrap(), b.support(s).unwrap());
            (out, rec(&b))
        };
        clear_memos();
        let (plain, want) = built(&wall(0.0), 2);
        assert_eq!(want.len(), 2, "{want:?}");
        assert!(FILE_MEMO.with(|m| m.borrow().is_empty()), "nothing kept for a file built once");
        keeping_memos(|| {
            let (first, r1) = built(&wall(0.0), 2);
            let (again, r2) = built(&shifted(&wall(0.0)), 3);
            assert!(Rc::ptr_eq(&first.0, &again.0) && Rc::ptr_eq(&first.1, &again.1), "built twice");
            assert!(*first.0 == *plain.0 && *first.1 == *plain.1, "not the blend built alone");
            assert!(r1 == want && r2 == want, "{r1:?} {r2:?} {want:?}");
            // the wall 1e-5 m further out: the same blend node, another blend
            let (moved, _) = built(&wall(-1e-5), 2);
            assert!(!Rc::ptr_eq(&first.0, &moved.0));
            let (alone, _) = std::thread::scope(|t| t.spawn(|| { let ((a, b), r) = built(&wall(-1e-5), 2); ((Surface::clone(&a), Surface::clone(&b)), r) }).join().unwrap());
            assert!(*moved.0 == alone.0 && *moved.1 == alone.1, "not the blend of the moved wall");
        });
        assert!(FILE_MEMO.with(|m| m.borrow().is_empty()), "emptied when the scope ends");
    }

    /// Nodes that refer to each other in a ring have no content key (and asking for one comes to an end).
    #[test]
    fn nodes_in_a_ring_are_not_taken_by_content() {
        let offset = |id: i64, base: usize| sn(id, IrSurface::Offset { base: Some(base), dist: 0.001 });
        let ir = Ir { schema: "test".into(), surfaces: vec![offset(1, 1), offset(2, 0), sn(3, IrSurface::Plane { o: [0.0; 3], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0] }), offset(4, 2)], ..Default::default() };
        let mut b = builder(&ir);
        let keys = [0, 1, 2, 3].map(|s| b.node_key(Node::Surface(s)).is_some());
        assert_eq!(keys, [false, false, true, true]);
    }

    #[test]
    fn a_pass_that_takes_built_geometry_records_what_building_it_recorded() {
        // the passes of `build` share the surfaces they build (`GeoMemo`): a pass that takes them from the memo records
        // the same approximations, in the same order, as the pass that built them, and gets the very same surfaces
        let ir = round_ir(IrSurface::Plane { o: [0.0; 3], n: [1.0, 0.0, 0.0], x: [0.0, 1.0, 0.0] });
        let rec = |b: &B| b.approx.iter().map(|a| format!("{} {:e}", a.what, a.max_err_mm)).collect::<Vec<_>>();
        let mut first = builder(&ir);
        let s = first.surface(2).unwrap();
        let w = first.support(2).unwrap();
        first.surface(2).unwrap();
        first.support(2).unwrap();
        let want = rec(&first);
        assert_eq!(want.len(), 2, "{want:?}: the blend, and the blend as a support, once each");
        let mut second = builder(&ir);
        second.geo = first.geo.clone();
        let s2 = second.surface(2).unwrap();
        let w2 = second.support(2).unwrap();
        second.surface(2).unwrap();
        second.support(2).unwrap();
        assert_eq!(rec(&second), want);
        assert!(Rc::ptr_eq(&s, &s2) && Rc::ptr_eq(&w, &w2));
        // taken in the other order, the records follow that order, as a fresh build would make them
        let mut fresh = builder(&ir);
        fresh.support(2).unwrap();
        fresh.surface(2).unwrap();
        let mut third = builder(&ir);
        third.geo = first.geo.clone();
        third.support(2).unwrap();
        third.surface(2).unwrap();
        assert_eq!(rec(&third), rec(&fresh));
    }

    #[test]
    fn a_pipe_round_a_spline_edge_is_on_the_edge_and_faces_out() {
        // a quarter of a circle of radius 10 as a spline: every point of the pipe is EDGE_PIPE from the curve, and a point
        // outside the bend is on the pipe's positive side
        let pts: Vec<Vec3> = (0..=24).map(|k| { let a = 0.5 * PI * k as f64 / 24.0; Vec3::new(10.0 * a.cos(), 10.0 * a.sin(), 0.0) }).collect();
        let bs = fit::interpolate(&pts, 3, Param::ChordLength).unwrap();
        let curve = Curve::BSpline(bs);
        let pipe = spline_pipe(&curve).expect("a pipe");
        let q = Vec3::new(12.0 * (0.4f64).cos(), 12.0 * (0.4f64).sin(), 0.0);
        assert!((pipe.distance(q) - (2.0 - EDGE_PIPE)).abs() < 1e-6, "{}", pipe.distance(q));
        let (u, v, foot) = pipe.closest_point(q);
        assert!(foot.dist(Vec3::new(10.0 * (0.4f64).cos(), 10.0 * (0.4f64).sin(), 0.0)) < 1e-3, "{foot:?}");
        let n = pipe.normal(u, v);
        assert!(n.dot(q - foot) > 0.99 * (q - foot).len(), "the natural normal points out");
    }

    #[test]
    fn a_ball_along_a_sharp_edge_touches_the_edge() {
        // support 1 is a zero-radius blend: the sharp edge along y through (1, 0, 1) mm; the 1 mm ball on the plane
        // z = 0 that touches the edge has its centre at (0, y, 1) and its arc runs from the plane's foot to the edge
        let mut ir = round_ir(IrSurface::Blend { supports: [None, None], support_plus: [true, true], spine: Some(1), spine_plus: true, range: [0.0, 0.0], limits: [None, None] });
        if let IrSurface::Blend { limits, .. } = &mut ir.surfaces[2].geom {
            *limits = [Some([0.0, -0.01, 0.001]), Some([0.0, 0.01, 0.001])];
        }
        ir.curves[0].geom = IrCurve::Line { o: [0.0, 0.0, 0.001], d: [0.0, 1.0, 0.0] };
        ir.curves[1].geom = IrCurve::Line { o: [0.001, 0.0, 0.001], d: [0.0, 1.0, 0.0] };
        let mut b = builder(&ir);
        let pipe = b.support(1).unwrap();
        assert!((pipe.distance(Vec3::new(0.0, 3.0, 1.0)) - 1.0).abs() < 1e-6);
        let s = b.surface(2).unwrap();
        let Surface::BSpline(bs) = &*s else { panic!("blend as a spline") };
        let ((u0, u1), (v0, v1)) = bs.domain();
        let um = 0.5 * (u0 + u1);
        let ends = [s.eval(um, v0), s.eval(um, v1)];
        assert!(ends.iter().any(|e| (e.x - 1.0).hypot(e.z - 1.0) < 1e-5), "an arc end on the edge: {ends:?}");
        assert!(ends.iter().any(|e| e.x.hypot(e.z) < 1e-5), "an arc end on the plane: {ends:?}");
    }

    #[test]
    fn a_blend_round_a_closed_chart_spine_closes_on_itself() {
        // a 2 mm round where a 20 mm boss meets the plane z = 0: the ball's centre runs round the circle of radius 22 mm
        // at z = 2, given as a closed intersection chart (it ends where it starts). The surface must close on itself in
        // u, not lap past the closing point: the face between its two rim circles gets its seam from that
        let (rc, r) = (0.02, 0.002);
        let surfaces = vec![
            sn(1, IrSurface::Plane { o: [0.0; 3], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0] }),
            sn(2, IrSurface::Cylinder { o: [0.0; 3], axis: [0.0, 0.0, 1.0], r: rc, x: [1.0, 0.0, 0.0] }),
            sn(3, IrSurface::Blend { supports: [Some(0), Some(1)], support_plus: [true, true], spine: Some(0), spine_plus: true, range: [r, r], limits: [None, None] }),
        ];
        let n = 24;
        let pts: Vec<V3> = (0..=n).map(|k| {
            let a = TAU * (k % n) as f64 / n as f64;
            [(rc + r) * a.cos(), (rc + r) * a.sin(), r]
        }).collect();
        let curves = vec![cn(4, IrCurve::Intersection { pts, surfaces: [None, None], bounds: [None, None], chordal: 0.0 })];
        let ir = Ir { schema: "test".into(), surfaces, curves, ..Default::default() };
        let mut b = builder(&ir);
        let s = b.surface(2).unwrap();
        let (pu, pv) = ck_geom::pcurve::closed_periods(&s);
        let per = pu.expect("closed along the spine");
        assert!(pv.is_none());
        assert!((per - TAU * 22.0).abs() < 0.1, "one turn of the spine, not more: {per}");
        let Surface::BSpline(bs) = &*s else { panic!("blend as a spline") };
        let ((u0, u1), (v0, v1)) = bs.domain();
        for i in 0..40 {
            for j in 0..=4 {
                let p = s.eval(u0 + (u1 - u0) * i as f64 / 40.0, v0 + (v1 - v0) * j as f64 / 4.0);
                let d = (p.x.hypot(p.y) - 22.0).hypot(p.z - 2.0);
                assert!((d - 2.0).abs() < 1e-4, "{p:?} on the ball");
            }
        }
    }

    /// A round of radius `r` where a boss of radius `rc` (metres) meets the plane z = 0, its spine given as the chart
    /// `pts` (the ball's centre on the circle of radius rc + r at z = r).
    fn boss_round_ir(rc: f64, r: f64, pts: Vec<V3>) -> Ir {
        let surfaces = vec![
            sn(1, IrSurface::Plane { o: [0.0; 3], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0] }),
            sn(2, IrSurface::Cylinder { o: [0.0; 3], axis: [0.0, 0.0, 1.0], r: rc, x: [1.0, 0.0, 0.0] }),
            sn(3, IrSurface::Blend { supports: [Some(0), Some(1)], support_plus: [true, true], spine: Some(0), spine_plus: true, range: [r, r], limits: [None, None] }),
        ];
        let curves = vec![cn(4, IrCurve::Intersection { pts, surfaces: [None, None], bounds: [None, None], chordal: 0.0 })];
        Ir { schema: "test".into(), surfaces, curves, ..Default::default() }
    }

    fn boss_chart(rc: f64, r: f64, n: usize, turn: f64) -> Vec<V3> {
        (0..n).map(|k| {
            let a = turn * k as f64 / (n - 1) as f64;
            [(rc + r) * a.cos(), (rc + r) * a.sin(), r]
        }).collect()
    }

    #[test]
    fn a_round_with_a_small_spine_stops_short_of_itself() {
        // a 9 mm ball rolling round inside a 10.4 mm hole on the plane z = 0: its centre runs on a circle of radius 1.4 mm,
        // charted over half a turn. The sections are continued past both ends of the chart by up to a ball's radius, which is
        // more than the whole circle: they must not go round it a second time
        let (rc, r) = (0.0104, 0.009);
        let mut ir = boss_round_ir(rc, r, vec![]);
        if let IrSurface::Blend { support_plus, .. } = &mut ir.surfaces[2].geom {
            *support_plus = [true, false];
        }
        let pts: Vec<V3> = (0..9).map(|k| PI * k as f64 / 8.0).map(|a| [(rc - r) * a.cos(), (rc - r) * a.sin(), r]).collect();
        for chordal in [0.0, 1e-6] {
            if let IrCurve::Intersection { pts: q, chordal: c, .. } = &mut ir.curves[0].geom {
                (*q, *c) = (pts.clone(), chordal);
            }
            for how in [BlendTry::default(), BlendTry { nearest: true, march: false, chart: true }] {
                let s = builder(&ir).blend_surface_from(2, Arcs::Past(0.0), how).expect("the round");
                let ((u0, u1), (v0, v1)) = s.domain();
                let mid = |u: f64| s.eval(u, 0.5 * (v0 + v1));
                let turned: f64 = (0..200).map(|k| {
                    let at = |k: usize| { let q = mid(u0 + (u1 - u0) * k as f64 / 200.0); q.y.atan2(q.x) };
                    let d = at(k + 1) - at(k);
                    d - TAU * (d / TAU).round()
                }).sum::<f64>().abs();
                assert!(turned > PI && turned < TAU, "{:.0} degrees", turned.to_degrees());
            }
        }
    }

    /// The 1 mm round of [`round_ir`] as a surface, and a second ball of 2 mm that rolls along the far side of its tube and
    /// under the plane z = 5: its centre is 3 mm from the round's own centre line (x = z = 1) at z = 3.
    fn far_side_ir() -> (Ir, f64) {
        let mut ir = round_ir(IrSurface::Plane { o: [0.0; 3], n: [1.0, 0.0, 0.0], x: [0.0, 1.0, 0.0] });
        let x = 1.0 + 5f64.sqrt();
        ir.surfaces.push(sn(6, IrSurface::Plane { o: [0.0, 0.0, 0.005], n: [0.0, 0.0, -1.0], x: [1.0, 0.0, 0.0] }));
        ir.surfaces.push(sn(7, IrSurface::Blend { supports: [Some(2), Some(3)], support_plus: [true, true], spine: Some(2), spine_plus: true, range: [0.002, 0.002], limits: [None, None] }));
        let pts = (0..5).map(|k| [x * 1e-3, -0.004 + 0.002 * k as f64, 0.003]).collect();
        ir.curves.push(cn(8, IrCurve::Intersection { pts, surfaces: [None, None], bounds: [None, None], chordal: 0.0 }));
        (ir, x)
    }

    #[test]
    fn a_ball_that_touches_a_round_on_the_far_side_of_its_tube_is_found_there() {
        let (ir, x) = far_side_ir();
        let mut b = builder(&ir);
        // (the round's own arc and what it is widened by do not reach there)
        let foot = Vec3::new(1.0 + 5f64.sqrt() / 3.0, 0.0, 1.0 + 2.0 / 3.0);
        assert!(b.support(2).unwrap().distance(foot) > 0.5 && b.tube(2).unwrap().distance(foot) < 1e-4);
        let s = b.surface(4).unwrap_or_else(|e| panic!("{e:?}"));
        let ((u0, u1), (v0, v1)) = s.domain();
        for (fu, fv) in [(0.3, 0.0), (0.5, 0.5), (0.7, 1.0)] {
            let p = s.eval(u0 + (u1 - u0) * fu, v0 + (v1 - v0) * fv);
            assert!((p.dist(Vec3::new(x, p.y, 3.0)) - 2.0).abs() < 1e-4, "{p:?} on the ball");
        }
        let ends = [v0, v1].map(|v| s.eval(0.5 * (u0 + u1), v));
        assert!(ends.iter().any(|p| (p.z - 5.0).abs() < 1e-3) && ends.iter().any(|p| ((p.x - 1.0).hypot(p.z - 1.0) - 1.0).abs() < 1e-3), "{ends:?}");
    }

    #[test]
    fn a_blend_whose_search_leaves_its_chart_is_built_on_the_chart_at_once() {
        // the search finds the ball on the near side of the tube, not where the chart has it
        let (ir, _) = far_side_ir();
        let mut b = builder(&ir);
        assert!(b.off_chart(4));
        let built = |b: &mut B, arcs: Arcs| {
            BLENDS_BUILT.with(|m| m.borrow_mut().clear());
            let s = b.blend_surface_m(4, arcs).unwrap_or_else(|e| panic!("{e:?}"));
            (s, BLENDS_BUILT.with(|m| m.borrow().iter().filter(|x| x.0 == 4).copied().collect::<Vec<_>>()))
        };
        let (_, first) = built(&mut b, Arcs::Past(0.0));
        assert_eq!(first, [(4, true)], "one build, held to the chart");
        // the same ball rolls under the wider arc: the balls of the first build are there for the second, and give the
        // surface a builder that never made the first one gets
        let known = b.balls[&4].found.borrow().len();
        let (wide, second) = built(&mut b, Arcs::Past(0.5));
        assert_eq!(second, [(4, true)]);
        let mut fresh = builder(&ir);
        let (alone, _) = built(&mut fresh, Arcs::Past(0.5));
        let (all, own) = (b.balls[&4].found.borrow().len(), fresh.balls[&4].found.borrow().len());
        assert!(known > 0 && own > 0 && all < known + own, "{known} and {own} balls, {all} in all");
        let ((u0, u1), (v0, v1)) = alone.domain();
        for i in 0..=20 {
            for j in 0..=6 {
                let (u, v) = (u0 + (u1 - u0) * i as f64 / 20.0, v0 + (v1 - v0) * j as f64 / 6.0);
                assert!(wide.eval(u, v).dist(alone.eval(u, v)) < 1e-7, "at {u} {v}");
            }
        }
        // the tube that stands for the support is part of both builds, also where the balls were known: a later pass that
        // takes only the second one takes the tube's own notes with it
        for arcs in [Arcs::Past(0.0), Arcs::Past(0.5)] {
            let g = b.geo.borrow();
            assert!(g.entries[&GKey::Blend(4, arcs.key())].log.iter().any(|e| matches!(e, Ev::Touch(GKey::Tube(2)))), "{arcs:?}");
        }
    }

    #[test]
    fn a_blend_whose_search_stays_on_its_chart_is_built_by_the_search() {
        let (rc, r) = (0.004, 0.001);
        let ir = boss_round_ir(rc, r, boss_chart(rc, r, 9, FRAC_PI_2));
        let mut b = builder(&ir);
        assert!(!b.off_chart(2));
        BLENDS_BUILT.with(|m| m.borrow_mut().clear());
        b.blend_surface(2, Arcs::Past(0.0)).expect("the round");
        assert_eq!(BLENDS_BUILT.with(|m| m.borrow().clone()), [(2, false)]);
    }

    #[test]
    fn the_foot_under_an_offset_point_is_found_from_a_start_beside_it() {
        // a saddle, and a cap whose first row is one point (a pole). The centre is on the offset of a known point: near the
        // support, and past its radius of curvature, where the nearest point is another one
        let net = |z: &dyn Fn(f64, f64) -> Vec3| -> Surface {
            let ctrl = (0..16).map(|k| z((k / 4) as f64 / 3.0, (k % 4) as f64 / 3.0)).collect();
            let k = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
            Surface::BSpline(Box::new(BSplineSurface::new(3, 3, k.clone(), k, 4, 4, ctrl, None).unwrap()))
        };
        let saddle = net(&|u, v| Vec3::new(10.0 * u, 10.0 * v, 6.0 * (u - 0.5) * (u - 0.5) - 4.0 * (v - 0.5) * (v - 0.5) + u * v));
        let cap = net(&|u, v| Vec3::new(8.0 * u * (1.2 * v).cos(), 8.0 * u * (1.2 * v).sin(), 5.0 - 4.0 * u * u));
        for (s, (u, v)) in [(&saddle, (0.35, 0.6)), (&saddle, (0.8, 0.2)), (&cap, (0.5, 0.4)), (&cap, (0.15, 0.7))] {
            for off in [0.5, -0.5, 3.0, -3.0, 40.0] {
                let q = s.eval(u, v) + s.normal(u, v).normalize() * off;
                let (fu, fv, miss) = B::nearest_on_offset(s, off, q, u + 0.03, v - 0.03).expect("a foot");
                assert!(miss < 1e-9 * (1.0 + q.len()), "{off}: missed by {miss:e}");
                assert!((fu - u).abs() < 1e-6 && (fv - v).abs() < 1e-6, "{off}: {fu} {fv}");
            }
        }
        // from the pole itself, whose derivatives give no normal, the answer is a number or none
        let q = cap.eval(0.2, 0.5) + cap.normal(0.2, 0.5).normalize() * 0.5;
        if let Some((u, v, miss)) = B::nearest_on_offset(&cap, 0.5, q, 0.0, 0.5) {
            assert!(u.is_finite() && v.is_finite() && miss <= (cap.eval(0.0, 0.5) + cap.normal(0.0, 0.5).normalize() * 0.5).dist(q));
        }
    }

    #[test]
    fn a_face_far_round_the_ball_on_one_side_gets_a_surface_of_that_side() {
        // on the 1 mm round's tube, a face of 240 degrees that starts in the middle of the round's own quarter: no arc
        // widened alike on both sides of the quarter has it all without lapping itself
        let mut ir = round_ir(IrSurface::Plane { o: [0.0; 3], n: [1.0, 0.0, 0.0], x: [0.0, 1.0, 0.0] });
        let at = |a: f64, y: f64| [0.001 * (1.0 + a.cos()), y, 0.001 * (1.0 + a.sin())];
        for (from, way) in [(1.25 * PI, 1.0), (1.25 * PI, -1.0)] {
            let to = from + way * 4.0 / 3.0 * PI;
            ir.vertices = vec![vtx(1, at(from, -0.004)), vtx(2, at(to, -0.004)), vtx(3, at(to, 0.004)), vtx(4, at(from, 0.004))];
            ir.curves.truncate(2);
            for y in [-0.004, 0.004] {
                // (from x towards -z for a circle about +y)
                ir.curves.push(cn(20, IrCurve::Circle { c: [0.001, y, 0.001], n: [0.0, -way, 0.0], x: [1.0, 0.0, 0.0], r: 0.001 }));
            }
            for a in [from, to] {
                ir.curves.push(cn(21, IrCurve::Line { o: at(a, 0.0), d: [0.0, 1.0, 0.0] }));
            }
            let edge = |id, curve, start, end| IrEdge { id, curve: Some(curve), start: Some(start), end: Some(end), fin_curve: None, tol: None };
            ir.edges = vec![edge(30, 2, 0, 1), edge(31, 5, 1, 2), edge(32, 3, 3, 2), edge(33, 4, 0, 3)];
            let fins = [(0, true), (1, true), (2, false), (3, false)].map(|(edge, forward)| IrFin { edge, forward }).to_vec();
            let face = IrFace { id: 1, surface: Some(2), same_sense: way > 0.0, loops: vec![IrLoop { id: 2, fins, vertex: None }], back: false, colour: None, sw_id: None, sw_ids: vec![] };
            let mut b = builder(&ir);
            let l = b.body.add_lump();
            let sh = b.body.add_shell(l);
            b.face(sh, &face).unwrap_or_else(|e| panic!("{e:?}"));
            let f = b.body.face_ids().next().expect("a face");
            let area = ck_topo::mass::face_area(&b.body, f);
            assert!((area - 4.0 / 3.0 * PI * 8.0).abs() < 1e-3 * area, "way {way}: area {area}");
        }
    }

    #[test]
    fn a_spine_that_would_take_too_many_sections_to_follow_is_refused() {
        // a 1 um ball round a 1000 m boss, its spine charted by 100 points over half a turn: following the locus a
        // radius at a time would take millions of sections. The march is refused, not taken on sections no one measured
        let (rc, r) = (1000.0, 1e-6);
        let ir = boss_round_ir(rc, r, boss_chart(rc, r, 100, PI));
        let mut b = builder(&ir);
        assert!(b.blend_surface_from(2, Arcs::Past(0.0), BlendTry { nearest: true, march: true, chart: false }).is_err());
    }

    #[test]
    fn a_blend_of_four_hundred_sections_or_more_is_measured_before_it_is_taken() {
        // 450 chart points over a quarter turn of a 1 mm round on a 4 mm boss: past the refinement's 400 sections, so
        // the surface is not refined; it is still measured. Spread evenly, the sections give the round; crowded into the
        // first degree, with one more at the end of the quarter turn, the surface through them cuts across the long
        // stretch between, and is refused (built again with the locus followed along that stretch, it is the round)
        let (rc, r) = (0.004, 0.001);
        let pts = boss_chart(rc, r, 450, FRAC_PI_2);
        let ir = boss_round_ir(rc, r, pts.clone());
        let mut b = builder(&ir);
        let s = b.blend_surface(2, Arcs::Past(0.0)).expect("the round");
        let Surface::BSpline(bs) = &s else { panic!("blend as a spline") };
        let ((u0, u1), (v0, v1)) = bs.domain();
        for i in 0..=100 {
            for j in 0..=4 {
                let p = s.eval(u0 + (u1 - u0) * i as f64 / 100.0, v0 + (v1 - v0) * j as f64 / 4.0);
                assert!(((p.x.hypot(p.y) - 5.0).hypot(p.z - 1.0) - 1.0).abs() < 1e-3, "{p:?} on the ball");
            }
        }
        let mut crowded = boss_chart(rc, r, 449, 1f64.to_radians());
        crowded.push(*pts.last().unwrap());
        let ir = boss_round_ir(rc, r, crowded);
        let mut b = builder(&ir);
        assert!(b.blend_surface_from(2, Arcs::Past(0.0), BlendTry::default()).is_err(), "a blend measured off its ball is not taken");
        let s = b.blend_surface(2, Arcs::Past(0.0)).expect("the round, followed");
        let Surface::BSpline(bs) = &s else { panic!("blend as a spline") };
        let ((u0, u1), (v0, v1)) = bs.domain();
        for i in 0..=100 {
            for j in 0..=4 {
                let p = s.eval(u0 + (u1 - u0) * i as f64 / 100.0, v0 + (v1 - v0) * j as f64 / 4.0);
                assert!(((p.x.hypot(p.y) - 5.0).hypot(p.z - 1.0) - 1.0).abs() < 1e-3, "{p:?} on the ball");
            }
        }
    }

    /// A 0.1 mm round between the plane x = 0 and a floor at z = 0 that is flat but for a profile along y (pairs of y
    /// and height, metres, from y = -41 mm to 41 mm), its ball rolling along y from -40 mm to 40 mm: 65 sections 1.25 mm
    /// apart, one at y = 0 and the next at y = 1.25 mm.
    fn floor_round_ir(profile: &[(f64, f64)]) -> Ir {
        let rb = 1e-4;
        let mut ys = vec![(-0.041, 0.0)];
        ys.extend_from_slice(profile);
        ys.push((0.041, 0.0));
        let nv = ys.len();
        let mut ctrl = vec![];
        for x in [-0.002, 0.004] {
            for &(y, z) in &ys {
                ctrl.push([x, y, z]);
            }
        }
        let mut vknots = vec![0.0, 0.0];
        vknots.extend(ys[1..nv - 1].iter().map(|(y, _)| (y + 0.041) / 0.082));
        vknots.extend([1.0, 1.0]);
        let floor = IrSurface::Nurbs(NurbsSurfIr { du: 1, dv: 1, nu: 2, nv, ctrl, weights: None, uknots: vec![0.0, 0.0, 1.0, 1.0], vknots, u_periodic: false, v_periodic: false });
        let surfaces = vec![
            sn(1, floor),
            sn(2, IrSurface::Plane { o: [0.0; 3], n: [1.0, 0.0, 0.0], x: [0.0, 1.0, 0.0] }),
            sn(3, IrSurface::Blend { supports: [Some(0), Some(1)], support_plus: [true, true], spine: Some(0), spine_plus: true, range: [rb, rb], limits: [Some([rb, -0.04, rb]), Some([rb, 0.04, rb])] }),
        ];
        let curves = vec![cn(4, IrCurve::Line { o: [rb, 0.0, rb], d: [0.0, 1.0, 0.0] })];
        Ir { schema: "test".into(), surfaces, curves, ..Default::default() }
    }

    #[test]
    fn a_blend_is_not_taken_on_an_interval_it_could_not_measure() {
        // a step 4 um high in the floor between the sections at y = 0 and 1.25 mm, clear of both balls there: wherever
        // the reader looks for a section in between, the ball's feet are 4 % off its radius, so there is no section to
        // measure the interval by. The surface is not taken (it is within 4 um of the floor, but no one measured it)
        let ir = floor_round_ir(&[(0.00012, 0.0), (0.00014, 4e-6), (0.00111, 4e-6), (0.00113, 0.0)]);
        let mut b = builder(&ir);
        let e = b.blend_surface(2, Arcs::Past(0.0)).expect_err("an unmeasured interval");
        assert!(e.message.contains("could not be measured"), "{}", e.message);
        // without the step it is the round
        let ir = floor_round_ir(&[]);
        assert!(builder(&ir).blend_surface(2, Arcs::Past(0.0)).is_ok());
    }

    #[test]
    fn a_blend_touching_a_spline_support_on_its_far_side_is_measured_between_its_sections() {
        // a ball of radius 3.5 mm on a floor and on the far side of a spline cylinder of radius 1: its centre runs on the
        // circle of radius 2.5. The middle of a chord of that circle is off the cylinder's offset, where the nearest point
        // of the cylinder is not the ball's foot, so no section was found there and the blend was refused as unmeasured
        let (rc, r) = (0.001, 0.0035);
        let h = std::f64::consts::FRAC_1_SQRT_2;
        let circle = [(1.0, 0.0, 1.0), (1.0, 1.0, h), (0.0, 1.0, 1.0), (-1.0, 1.0, h), (-1.0, 0.0, 1.0), (-1.0, -1.0, h), (0.0, -1.0, 1.0), (1.0, -1.0, h), (1.0, 0.0, 1.0)];
        let (mut ctrl, mut weights) = (vec![], vec![]);
        for (x, y, w) in circle {
            for z in [-0.002, 0.012] {
                ctrl.push([rc * x, rc * y, z]);
                weights.push(w);
            }
        }
        let uknots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 3.0, 3.0, 4.0, 4.0, 4.0];
        let post = IrSurface::Nurbs(NurbsSurfIr { du: 2, dv: 1, nu: 9, nv: 2, ctrl, weights: Some(weights), uknots, vknots: vec![0.0, 0.0, 1.0, 1.0], u_periodic: false, v_periodic: false });
        let surfaces = vec![
            sn(1, post),
            sn(2, IrSurface::Plane { o: [0.0; 3], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0] }),
            sn(3, IrSurface::Blend { supports: [Some(0), Some(1)], support_plus: [false, true], spine: Some(0), spine_plus: true, range: [r, r], limits: [None, None] }),
        ];
        let pts: Vec<V3> = (0..5).map(|k| {
            let a = (200.0 + 20.0 * k as f64).to_radians();
            [(r - rc) * a.cos(), (r - rc) * a.sin(), r]
        }).collect();
        let curves = vec![cn(4, IrCurve::Intersection { pts, surfaces: [None, None], bounds: [None, None], chordal: 0.0 })];
        let ir = Ir { schema: "test".into(), surfaces, curves, ..Default::default() };
        let s = builder(&ir).blend_surface(2, Arcs::Past(0.0)).expect("the blend");
        let ((u0, u1), (v0, v1)) = s.domain();
        for i in 0..=200 {
            let u = u0 + (u1 - u0) * i as f64 / 200.0;
            // the ball's centre at this section: on the circle, under the floor contact
            let floor = [s.eval(u, v0), s.eval(u, v1)].into_iter().min_by(|a, b| a.z.abs().total_cmp(&b.z.abs())).unwrap();
            assert!(floor.z.abs() < MAX_APPROX_MM, "floor contact {floor:?}");
            let a = floor.y.atan2(floor.x);
            let c = Vec3::new(2.5 * a.cos(), 2.5 * a.sin(), 3.5);
            for j in 0..=12 {
                let p = s.eval(u, v0 + (v1 - v0) * j as f64 / 12.0);
                assert!((p.dist(c) - 3.5).abs() < MAX_APPROX_MM, "{p:?} is {} from the centre", p.dist(c));
            }
        }
    }

    #[test]
    fn a_blend_whose_contact_line_leaves_its_support_between_sections_is_not_taken() {
        // a ridge 0.5 mm high in the floor round y = 0.31 mm, a quarter of the way between the sections at y = 0 and 1.25
        // mm and clear of the balls there and half way: every section is exact and the surface through them is the
        // straight round, but its contact line runs 0.19 mm under the ridge
        let ir = floor_round_ir(&[(0.00011, 0.0), (0.0003125, 5e-4), (0.00052, 0.0)]);
        let mut b = builder(&ir);
        let e = b.blend_surface(2, Arcs::Past(0.0)).expect_err("off the floor");
        assert!(e.message.contains("contact lines"), "{}", e.message);
    }

    #[test]
    fn a_blend_that_stalls_measured_at_chord_fractions_is_read_measured_where_the_surface_is_nearest() {
        // a 2.97 mm round between the plane z = 0 and a wall along a quarter circle of radius 1.86 mm that runs on
        // straight for 2.44 mm, its spine charted by four points. Measured only at the chord fractions of its sections the
        // refinement stalls above the tolerance; measured also where the surface comes nearest them it is read, and it
        // is on the ball everywhere
        let (rc, r, len) = (0.00186, 0.00297, 0.00244);
        let prof = |t: f64| -> (f64, f64, f64, f64) {
            if t <= 1.0 { let a = FRAC_PI_2 * t; (rc * a.cos(), rc * a.sin(), a.cos(), a.sin()) } else { (-(t - 1.0) * len, rc, 0.0, 1.0) }
        };
        let pp: Vec<Vec3> = (0..=40).map(|k| { let (x, y, _, _) = prof(2.0 * k as f64 / 40.0); Vec3::new(x, y, 0.0) }).collect();
        let bc = fit::interpolate(&pp, 3, Param::ChordLength).unwrap();
        let mut ctrl = vec![];
        for c in &bc.ctrl {
            ctrl.push([c.x, c.y, -0.01]);
            ctrl.push([c.x, c.y, 0.01]);
        }
        let (k0, k1) = (bc.knots[0], bc.knots[bc.knots.len() - 1]);
        let uknots: Vec<f64> = bc.knots.iter().map(|k| (k - k0) / (k1 - k0)).collect();
        let wall = IrSurface::Nurbs(NurbsSurfIr { du: 3, dv: 1, nu: bc.ctrl.len(), nv: 2, ctrl, weights: None, uknots, vknots: vec![0.0, 0.0, 1.0, 1.0], u_periodic: false, v_periodic: false });
        let pts: Vec<V3> = [0.05, 0.75, 1.32, 1.95].iter().map(|&t| { let (x, y, nx, ny) = prof(t); [x + nx * r, y + ny * r, r] }).collect();
        let surfaces = vec![
            sn(1, IrSurface::Plane { o: [0.0; 3], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0] }),
            sn(2, wall),
            sn(3, IrSurface::Blend { supports: [Some(0), Some(1)], support_plus: [true, true], spine: Some(0), spine_plus: true, range: [r, r], limits: [None, None] }),
        ];
        let curves = vec![cn(4, IrCurve::Intersection { pts, surfaces: [None, None], bounds: [None, None], chordal: 0.0 })];
        let ir = Ir { schema: "test".into(), surfaces, curves, ..Default::default() };
        let mut b = builder(&ir);
        assert!(b.blend_surface_from(2, Arcs::Past(0.0), BlendTry::default()).is_err(), "stalls at chord fractions");
        let s = b.blend_surface(2, Arcs::Past(0.0)).expect("read measured where nearest");
        let Surface::BSpline(bs) = &s else { panic!("blend as a spline") };
        let ((u0, u1), (v0, v1)) = bs.domain();
        // on the ball: r from the centre locus (the wall's profile offset by r, at z = r; the wall runs on straight past
        // both ends of its profile, as a blend's support does, and the blend's sections a little past the chart's)
        let (rc, r) = (rc * SCALE, r * SCALE);
        let locus = |p: Vec3| -> f64 {
            let a = p.y.atan2(p.x);
            let c = if (0.0..=FRAC_PI_2).contains(&a) { Vec3::new((rc + r) * a.cos(), (rc + r) * a.sin(), r) } else if p.x < 0.0 { Vec3::new(p.x, rc + r, r) } else { Vec3::new(rc + r, p.y, r) };
            p.dist(c)
        };
        let mut worst = 0.0f64;
        for i in 0..=100 {
            for j in 0..=6 {
                let p = s.eval(u0 + (u1 - u0) * i as f64 / 100.0, v0 + (v1 - v0) * j as f64 / 6.0);
                worst = worst.max((locus(p) - 2.97).abs());
            }
        }
        assert!(worst < MAX_APPROX_MM, "{worst:e} mm off the ball");
    }

    #[test]
    fn the_contact_lines_of_a_blend_are_checked_against_its_supports() {
        // the round of `round_ir` touches the plane z = 0 and the plane x = 0: its contact lines are on them; the same
        // surface moved 0.1 mm up is not
        let ir = round_ir(IrSurface::Plane { o: [0.0; 3], n: [1.0, 0.0, 0.0], x: [0.0, 1.0, 0.0] });
        let mut b = builder(&ir);
        let s = b.surface(2).unwrap();
        let Surface::BSpline(bs) = &*s else { panic!("blend as a spline") };
        let sup = [b.support(0).unwrap(), b.support(1).unwrap()];
        let params: Vec<f64> = (0..=10).map(|k| bs.domain().0 .0 + (bs.domain().0 .1 - bs.domain().0 .0) * k as f64 / 10.0).collect();
        let near = [false, true].map(|sw| B::blend_contact_off(bs, &params, &sup, 0.0, sw));
        assert!(near.iter().copied().fold(f64::INFINITY, f64::min) < 1e-6, "{near:?}");
        let mut moved = (**bs).clone();
        for c in moved.ctrl.iter_mut() {
            c.z += 0.1;
        }
        let off = [false, true].map(|sw| B::blend_contact_off(&moved, &params, &sup, 0.0, sw));
        assert!(off.iter().all(|d| *d > MAX_APPROX_MM), "{off:?}");
    }

    #[test]
    fn a_section_is_measured_where_the_surface_comes_nearest_it() {
        // a quarter of a tube of radius 1 round a spine circle of radius 5, through sections at 0, 10, 30, 60, 80 and 90 degrees
        // (u by chord length between their centres, as a blend's). The exact section at 37 degrees lies between those at 30
        // and 60, but its centre's chord fraction is not the surface's u there: measured at the u where
        // the surface comes nearest, the section is on the surface to the fit's own accuracy; at the chord fraction it is
        // much further off
        let n = 9;
        let row = |deg: f64| -> (Vec3, Vec<Vec3>) {
            let a = deg.to_radians();
            let (e, z) = (Vec3::new(a.cos(), a.sin(), 0.0), Vec3::new(0.0, 0.0, 1.0));
            let c = e * 5.0;
            (c, (0..n).map(|k| { let t = PI * k as f64 / (n - 1) as f64; c + e * t.cos() + z * t.sin() }).collect())
        };
        let ents: Vec<(Vec3, Vec<Vec3>)> = [0.0, 10.0, 30.0, 60.0, 80.0, 90.0].iter().map(|&d| row(d)).collect();
        let mut u = vec![0.0];
        for k in 1..ents.len() {
            u.push(u[k - 1] + ents[k - 1].0.dist(ents[k].0));
        }
        let grid: Vec<Vec<Vec3>> = ents.iter().map(|e| e.1.clone()).collect();
        let v: Vec<f64> = (0..n).map(|k| k as f64 / (n - 1) as f64).collect();
        let surf = fit::grid_surface(&grid, &u, &v, 3, 3).unwrap();
        let (q, r) = row(37.0);
        let off_at = |um: f64| (0..n).map(|k| surf.eval(um, k as f64 / (n - 1) as f64).dist(r[k])).fold(0.0f64, f64::max);
        let (ca, cb) = (ents[2].0, ents[3].0);
        let d = cb - ca;
        let chord_u = u[2] + ((q - ca).dot(d) / d.len2()).clamp(0.0, 1.0) * (u[3] - u[2]);
        let at_chord = off_at(chord_u);
        let at_nearest = off_at(B::section_param(&surf, &r, u[2], u[3]));
        assert!(at_nearest < 2e-3 && at_nearest < 0.2 * at_chord, "nearest {at_nearest:e} chord fraction {at_chord:e}");
        // other sections in that stretch are found on the surface too, inside it, to the accuracy of a fit through
        // sections 30 degrees apart (about a micrometre on this 1 mm tube)
        for deg in [31.0, 45.0, 59.0] {
            let (_, r) = row(deg);
            let sp = B::section_param(&surf, &r, u[2], u[3]);
            assert!(sp > u[2] && sp < u[3]);
            let off = (0..n).map(|k| surf.eval(sp, k as f64 / (n - 1) as f64).dist(r[k])).fold(0.0f64, f64::max);
            assert!(off < 2e-3, "{deg}: {off:e}");
        }
    }

    #[test]
    fn a_sparse_spine_chart_is_followed_along_the_ball_centre_locus() {
        // a 1 mm ball rolling where a 4 mm boss meets the plane z = 0: its centre runs round the circle of radius 5 at
        // z = 1. Three chart centres over half a turn are 7 mm apart; the march fills each stretch with centres on the
        // locus, about a radius apart, in order
        let sup = [
            Rc::new(Surface::Plane { frame: frame_from(Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0)) }),
            Rc::new(Surface::Cylinder { frame: frame_from(Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0)), r: 4.0 }),
        ];
        let keys = B::supports_keys(&sup);
        let chart: Vec<Vec3> = [0.0, 0.5 * PI, PI].iter().map(|a: &f64| Vec3::new(5.0 * a.cos(), 5.0 * a.sin(), 1.0)).collect();
        let c = B::march_locus(&sup, keys, [1.0, 1.0], &chart, 1.0).expect("a march");
        assert!(c.len() >= 15, "{} centres", c.len());
        assert_eq!(c[0], chart[0]);
        assert_eq!(*c.last().unwrap(), chart[2]);
        let mut prev = -1.0;
        for p in &c {
            assert!((p.x.hypot(p.y) - 5.0).abs() < 1e-7 && (p.z - 1.0).abs() < 1e-7, "{p:?} on the locus");
            let a = p.y.atan2(p.x);
            assert!(a > prev - 1e-12, "in order");
            prev = a;
        }
        for w in c.windows(2) {
            assert!(w[0].dist(w[1]) < 1.2, "{} apart", w[0].dist(w[1]));
        }
        // chart centres close together are left as they are
        let close: Vec<Vec3> = [0.0, 0.2, 0.4].iter().map(|a: &f64| Vec3::new(5.0 * a.cos(), 5.0 * a.sin(), 1.0)).collect();
        assert_eq!(B::march_locus(&sup, keys, [1.0, 1.0], &close, 1.0), Some(close));
    }

    #[test]
    fn a_tolerant_vertex_goes_where_its_curves_meet() {
        // two lines meet at (10, 0, 0) mm; the file puts their common vertex 3 um above it, within its 10 um tolerance
        let curves = vec![cn(1, IrCurve::Line { o: [0.0; 3], d: [1.0, 0.0, 0.0] }), cn(2, IrCurve::Line { o: [0.01, 0.0, 0.0], d: [0.0, 1.0, 0.0] }), cn(3, IrCurve::Line { o: [0.01, 0.0, 0.0], d: [0.0, 0.0, 1.0] })];
        let off = 3e-6;
        let vertices = vec![IrVertex { id: 10, p: [0.0; 3], tol: None }, IrVertex { id: 11, p: [0.01, 0.0, off], tol: Some(1e-5) }, IrVertex { id: 12, p: [0.01, 0.01, 0.0], tol: None }, IrVertex { id: 13, p: [0.01, 4e-6, 0.01], tol: None }];
        let edge = |id, curve, start, end| IrEdge { id, curve: Some(curve), start: Some(start), end: Some(end), fin_curve: None, tol: None };
        let ir = Ir { schema: "test".into(), curves: curves.clone(), vertices: vertices.clone(), edges: vec![edge(20, 0, 0, 1), edge(21, 1, 1, 2)], ..Default::default() };
        let mut b = builder(&ir);
        let e = b.edge(0).unwrap();
        let v = b.body.edge(e.segs[0]).v1;
        assert!(b.body.vertex(v).p.dist(Vec3::new(10.0, 0.0, 0.0)) < 1e-9 && b.body.vertex(v).tol == 0.0);
        // a third line that does not pass through that point: the vertex stays and keeps the file's tolerance
        let mut curves3 = curves;
        curves3[2].geom = IrCurve::Line { o: [0.01, 4e-6, 0.0], d: [0.0, 0.0, 1.0] };
        let ir = Ir { schema: "test".into(), curves: curves3, vertices, edges: vec![edge(20, 0, 0, 1), edge(21, 1, 1, 2), edge(22, 2, 1, 3)], ..Default::default() };
        let mut b = builder(&ir);
        let e = b.edge(0).unwrap();
        let v = b.body.edge(e.segs[0]).v1;
        assert!(b.body.vertex(v).p.dist(Vec3::new(10.0, 0.0, off * SCALE)) < 1e-9);
        assert!((b.body.vertex(v).tol - 1e-2).abs() < 1e-12);
        assert!(ck_check::validate_edges(&b.body, 1e-6, ck_check::DEFAULT_TOL_CAP).is_empty());
    }

    #[test]
    fn a_vertex_of_a_large_tolerance_goes_where_its_curves_come_nearest() {
        // three lines that pass within 3 um of each other near (10, 0, 0) mm; the file puts their vertex 0.3 mm away with a
        // tolerance of 0.8 mm. No valid body has a tolerance that size, and none is needed
        let curves = vec![cn(1, IrCurve::Line { o: [0.0; 3], d: [1.0, 0.0, 0.0] }), cn(2, IrCurve::Line { o: [0.01, 0.0, 3e-6], d: [0.0, 1.0, 0.0] }), cn(3, IrCurve::Line { o: [0.01, 2e-6, 0.0], d: [0.0, 0.0, 1.0] })];
        let vertices = vec![IrVertex { id: 10, p: [0.0; 3], tol: None }, IrVertex { id: 11, p: [0.0102, 1e-4, 2e-4], tol: Some(8e-4) }, IrVertex { id: 12, p: [0.01, 0.01, 3e-6], tol: None }, IrVertex { id: 13, p: [0.01, 2e-6, 0.01], tol: None }];
        let edge = |id, curve, start, end| IrEdge { id, curve: Some(curve), start: Some(start), end: Some(end), fin_curve: None, tol: None };
        let mut ir = Ir { schema: "test".into(), curves, vertices, edges: vec![edge(20, 0, 0, 1), edge(21, 1, 1, 2), edge(22, 2, 1, 3)], ..Default::default() };
        let mut b = builder(&ir);
        for i in 0..3 {
            b.edge(i).unwrap_or_else(|e| panic!("{e:?}"));
        }
        let v = b.vertex(1).0;
        assert!(b.body.vertex(v).p.dist(Vec3::new(10.0, 0.0, 0.0)) < 5e-3, "{:?}", b.body.vertex(v).p);
        assert!(b.body.vertex(v).tol > 0.0 && b.body.vertex(v).tol < 5e-3, "{}", b.body.vertex(v).tol);
        assert!(ck_check::validate_edges(&b.body, 1e-6, ck_check::DEFAULT_TOL_CAP).is_empty());
        // curves that stay further apart than that: the vertex and its tolerance are the file's
        ir.curves[2].geom = IrCurve::Line { o: [0.01, 4e-4, 0.0], d: [0.0, 0.0, 1.0] };
        let mut b = builder(&ir);
        let (v, p) = b.vertex(1);
        assert!(p.dist(Vec3::new(10.2, 0.1, 0.2)) < 1e-9 && b.body.vertex(v).tol >= 0.8);
    }

    #[test]
    fn the_curve_of_a_tolerant_edge_may_miss_its_vertices_by_the_edges_tolerance() {
        // a 10 mm line edge whose end vertex (exact: the file gives it no tolerance of its own) is 20 um off the line. As an
        // exact edge it is refused; as a tolerant edge of 30 um it is read, its vertex taking the distance as its tolerance;
        // a tolerant edge of 10 um is still refused
        let curves = vec![cn(1, IrCurve::Line { o: [0.0; 3], d: [1.0, 0.0, 0.0] })];
        let vertices = vec![IrVertex { id: 10, p: [0.0; 3], tol: None }, IrVertex { id: 11, p: [0.01, 0.0, 2e-5], tol: None }];
        let with = |tol: Option<f64>| Ir { schema: "test".into(), curves: curves.clone(), vertices: vertices.clone(), edges: vec![IrEdge { id: 20, curve: Some(0), start: Some(0), end: Some(1), fin_curve: None, tol }], ..Default::default() };
        let ir = with(None);
        assert!(builder(&ir).edge(0).is_err(), "an exact edge whose curve misses its vertex");
        let ir = with(Some(1e-5));
        assert!(builder(&ir).edge(0).is_err(), "missed by more than the edge's tolerance");
        let ir = with(Some(3e-5));
        let mut b = builder(&ir);
        let e = b.edge(0).expect("within the edge's tolerance");
        let v = b.body.edge(e.segs[0]).v1;
        assert!((b.body.vertex(v).tol - 2e-2).abs() < 1e-6, "{}", b.body.vertex(v).tol);
        assert!(ck_check::validate_edges(&b.body, 1e-6, ck_check::DEFAULT_TOL_CAP).is_empty());
    }

    #[test]
    fn a_tolerant_edge_is_not_taken_on_a_tolerance_past_what_the_reader_accepts() {
        // the file may give an edge any tolerance: one of 1 mm does not let its curve miss a vertex by 0.2 mm
        let curves = vec![cn(1, IrCurve::Line { o: [0.0; 3], d: [1.0, 0.0, 0.0] })];
        let vertices = vec![IrVertex { id: 10, p: [0.0; 3], tol: None }, IrVertex { id: 11, p: [0.01, 0.0, 2e-4], tol: None }];
        let ir = Ir { schema: "test".into(), curves, vertices, edges: vec![IrEdge { id: 20, curve: Some(0), start: Some(0), end: Some(1), fin_curve: None, tol: Some(1e-3) }], ..Default::default() };
        assert!(builder(&ir).edge(0).is_err());
    }

    /// A tolerant vertex a fraction of a micrometre off the curves that meet there (well inside the file's
    /// tolerance, but more than the validator accepts of an exact vertex) goes where they meet, or keeps the tolerance.
    #[test]
    fn a_tolerant_vertex_just_off_its_curves_is_on_them_or_tolerant() {
        let curves = vec![cn(1, IrCurve::Line { o: [0.0; 3], d: [1.0, 0.0, 0.0] }), cn(2, IrCurve::Line { o: [0.01, 0.0, 0.0], d: [0.0, 1.0, 0.0] }), cn(3, IrCurve::Line { o: [0.01, 3e-7, 0.0], d: [0.0, 0.0, 1.0] })];
        let off = 2e-7; // 0.2 um
        let vertices = vec![IrVertex { id: 10, p: [0.0; 3], tol: None }, IrVertex { id: 11, p: [0.01, 0.0, off], tol: Some(1e-6) }, IrVertex { id: 12, p: [0.01, 0.01, 0.0], tol: None }, IrVertex { id: 13, p: [0.01, 3e-7, 0.01], tol: None }];
        let edge = |id, curve, start, end| IrEdge { id, curve: Some(curve), start: Some(start), end: Some(end), fin_curve: None, tol: None };
        let ir = Ir { schema: "test".into(), curves: curves.clone(), vertices: vertices.clone(), edges: vec![edge(20, 0, 0, 1), edge(21, 1, 1, 2)], ..Default::default() };
        let mut b = builder(&ir);
        let e = b.edge(0).unwrap();
        let v = b.body.edge(e.segs[0]).v1;
        assert!(b.body.vertex(v).p.dist(Vec3::new(10.0, 0.0, 0.0)) < 1e-9 && b.body.vertex(v).tol == 0.0);
        b.edge(1).unwrap();
        assert!(ck_check::validate_edges(&b.body, 1e-6, ck_check::DEFAULT_TOL_CAP).is_empty());
        // with a third line 0.3 um away the curves do not meet in one point: the vertex keeps a tolerance
        let ir = Ir { schema: "test".into(), curves, vertices, edges: vec![edge(20, 0, 0, 1), edge(21, 1, 1, 2), edge(22, 2, 1, 3)], ..Default::default() };
        let mut b = builder(&ir);
        for k in 0..3 {
            b.edge(k).unwrap();
        }
        let v = b.body.edge(b.edges[&0].segs[0]).v1;
        assert!(b.body.vertex(v).tol > 0.0 && b.body.vertex(v).tol <= 1e-3);
        assert!(ck_check::validate_edges(&b.body, 1e-6, ck_check::DEFAULT_TOL_CAP).is_empty());
    }

    /// The fit through a few chart points of an intersection (here a plane at 30 degrees through a cylinder) is refined
    /// until it lies on both supports to well within what the validator accepts at model tolerance 1e-6.
    #[test]
    fn an_intersection_fit_lies_on_both_supports() {
        let (r, a) = (0.002f64, 30f64.to_radians());
        let surfaces = vec![
            sn(1, IrSurface::Cylinder { o: [0.0; 3], axis: [0.0, 0.0, 1.0], r, x: [1.0, 0.0, 0.0] }),
            sn(2, IrSurface::Plane { o: [0.0; 3], n: [0.0, a.sin(), a.cos()], x: [1.0, 0.0, 0.0] }),
        ];
        let at = |th: f64| [r * th.cos(), r * th.sin(), -a.tan() * r * th.sin()];
        let pts: Vec<V3> = (0..5).map(|k| at(0.4 * k as f64)).collect();
        let curves = vec![cn(3, IrCurve::Intersection { pts, surfaces: [Some(0), Some(1)], bounds: [None, None], chordal: 0.0 })];
        let ir = Ir { schema: "test".into(), surfaces, curves, ..Default::default() };
        let mut b = builder(&ir);
        let c = b.curve(0).unwrap();
        let (s0, s1) = (b.surface(0).unwrap(), b.surface(1).unwrap());
        let (t0, t1) = c.curve.range();
        let worst = (0..=400).map(|k| {
            let p = c.curve.eval(t0 + (t1 - t0) * k as f64 / 400.0);
            s0.distance(p).max(s1.distance(p)) / (1.0 + p.len())
        }).fold(0.0, f64::max);
        assert!(worst < 2e-6, "the fit is {worst:.3e} (1 + |p|) mm off its supports");
    }

    /// An intersection curve whose chart (two points: a chord of the curve) runs past the end of a bounded spline
    /// support is made on that support continued past its domain: on both supports, not the chord (which is 0.2 mm off
    /// the cylinder and could not be refined onto the patch, whose nearest point there is on its rim).
    #[test]
    fn an_intersection_chart_past_the_end_of_a_spline_patch_is_on_its_continuation() {
        let r = 0.01f64; // m
        // the plane z = 0.3 x as a bilinear patch over x in [-1, 1] mm (the chart runs from x = 1.7 to -1.8 mm)
        let z = |x: f64| 0.3 * x;
        let ctrl = vec![[-0.001, -0.02, z(-0.001)], [-0.001, 0.02, z(-0.001)], [0.001, -0.02, z(0.001)], [0.001, 0.02, z(0.001)]];
        let patch = NurbsSurfIr { du: 1, dv: 1, nu: 2, nv: 2, ctrl, weights: None, uknots: vec![0.0, 0.0, 1.0, 1.0], vknots: vec![0.0, 0.0, 1.0, 1.0], u_periodic: false, v_periodic: false };
        let surfaces = vec![sn(1, IrSurface::Nurbs(patch)), sn(2, IrSurface::Cylinder { o: [0.0; 3], axis: [0.0, 0.0, 1.0], r, x: [1.0, 0.0, 0.0] })];
        let at = |th: f64| [r * th.cos(), r * th.sin(), z(r * th.cos())];
        let pts: Vec<V3> = vec![at(1.40), at(1.75)];
        let curves = vec![cn(3, IrCurve::Intersection { pts, surfaces: [Some(0), Some(1)], bounds: [None, None], chordal: 0.0 })];
        let ir = Ir { schema: "test".into(), surfaces, curves, ..Default::default() };
        let mut b = builder(&ir);
        let c = b.curve(0).unwrap();
        let (t0, t1) = c.curve.range();
        let worst = (0..=400).map(|k| {
            let p = c.curve.eval(t0 + (t1 - t0) * k as f64 / 400.0);
            let on_plane = (p.z - 0.3 * p.x).abs() / (1.0f64 + 0.09).sqrt();
            let on_cyl = ((p.x * p.x + p.y * p.y).sqrt() - r * SCALE).abs();
            on_plane.max(on_cyl) / (1.0 + p.len())
        }).fold(0.0, f64::max);
        assert!(worst < 2e-6, "the curve is {worst:.3e} (1 + |p|) mm off its supports");
    }

    #[test]
    fn a_chart_that_runs_on_past_the_end_of_a_round_gives_the_curve_to_its_end() {
        // the round's contact line on the plane z = 0, from y = -10 to 10 mm, charted by points of which the last is far past
        // its end and nowhere near the plane: the curve is the contact line, the way the chart runs
        let mut ir = round_ir(IrSurface::Plane { o: [0.0; 3], n: [1.0, 0.0, 0.0], x: [0.0, 1.0, 0.0] });
        for turned in [false, true] {
            let mut pts: Vec<V3> = [(-0.008, 0.0), (0.0, 0.0), (0.008, 0.0), (0.04, 0.02)].iter().map(|(y, z)| [0.001, *y, *z]).collect();
            if turned {
                pts.reverse();
            }
            ir.curves.truncate(2);
            ir.curves.push(cn(6, IrCurve::Intersection { pts, surfaces: [Some(0), None], bounds: [None, Some((2, 0))], chordal: 0.0 }));
            let mut b = builder(&ir);
            let c = b.curve(2).unwrap_or_else(|e| panic!("{e:?}"));
            let (t0, t1) = c.curve.range();
            let (a, z) = (c.curve.eval(t0), c.curve.eval(t1));
            let (lo, hi) = if turned { (z, a) } else { (a, z) };
            assert!(lo.dist(Vec3::new(1.0, -10.0, 0.0)) < 0.01 && hi.dist(Vec3::new(1.0, 10.0, 0.0)) < 0.01, "{a:?} {z:?}");
        }
    }

    #[test]
    fn a_curve_along_a_groove_and_back_stays_on_the_side_its_chart_is_on() {
        // a plane that dips under the top line of a 10 mm cylinder as it goes: they meet in a curve that comes back along
        // the cylinder a millimetre or two from where it went out, round a tip at x = -10. The chart has few points on the
        // way back, far apart: what is found between them must be the way back too, not the way out next to it
        let surfaces = vec![
            sn(1, IrSurface::Cylinder { o: [0.0; 3], axis: [1.0, 0.0, 0.0], r: 0.01, x: [0.0, 1.0, 0.0] }),
            sn(2, IrSurface::Plane { o: [-0.01, 0.0, 0.01], n: [0.001 / (1.0f64 + 1e-6).sqrt(), 0.0, 1.0 / (1.0f64 + 1e-6).sqrt()], x: [0.0, 1.0, 0.0] }),
        ];
        let z = |x: f64| 10.0 - 0.001 * (x + 10.0);
        let y = |x: f64| (100.0 - z(x) * z(x)).max(0.0).sqrt();
        let pts: Vec<V3> = [(100.0, 1.0), (40.0, 1.0), (0.0, 1.0), (-8.0, 1.0), (-10.0, 0.0), (-8.0, -1.0), (90.0, -1.0), (190.0, -1.0)].iter().map(|(x, side)| [x * 1e-3, side * y(*x) * 1e-3, z(*x) * 1e-3]).collect();
        let curves = vec![cn(3, IrCurve::Intersection { pts: pts.clone(), surfaces: [Some(0), Some(1)], bounds: [None, None], chordal: 0.002 })];
        let ir = Ir { schema: "test".into(), surfaces, curves, ..Default::default() };
        let c = builder(&ir).intersection_held(0).unwrap_or_else(|e| panic!("{e:?}"));
        let (t0, t1) = c.curve.range();
        let on: Vec<Vec3> = (0..=2000).map(|k| c.curve.eval(t0 + (t1 - t0) * k as f64 / 2000.0)).collect();
        let tip = on.iter().position(|p| p.y < 0.0).expect("a way back");
        for (k, p) in on.iter().enumerate() {
            assert!((p.y.hypot(p.z) - 10.0).abs() < 2e-3 && (p.z - z(p.x)).abs() < 2e-3, "{p:?} on both");
            assert!((k < tip) == (p.y >= 0.0), "{p:?} changes sides");
        }
        for w in on.windows(2) {
            assert!(w[0].dist(w[1]) < 1.0, "no jumps");
        }
    }

    /// An edge whose file tolerance covers its distance from a face (a tolerant edge: here a cap circle 0.3 um below the
    /// cap's plane) takes that deviation as its tolerance and the solid is valid; an exact edge that far off is not.
    #[test]
    fn a_tolerant_edge_may_be_off_its_face_within_the_files_tolerance() {
        let (r, h, d) = (0.01f64, 0.005f64, 3e-7f64);
        let mk = |tol: Option<f64>| {
            let surfaces = vec![
                sn(1, IrSurface::Cylinder { o: [0.0; 3], axis: [0.0, 0.0, 1.0], r, x: [1.0, 0.0, 0.0] }),
                sn(2, IrSurface::Plane { o: [0.0, 0.0, h + d], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0] }),
                sn(3, IrSurface::Plane { o: [0.0, 0.0, -h], n: [0.0, 0.0, -1.0], x: [1.0, 0.0, 0.0] }),
            ];
            let circle = |id, z: f64| cn(id, IrCurve::Circle { c: [0.0, 0.0, z], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0], r });
            let curves = vec![circle(10, h), circle(11, -h)];
            let vertices = vec![IrVertex { id: 20, p: [r, 0.0, h], tol: None }, IrVertex { id: 21, p: [r, 0.0, -h], tol: None }];
            let edges = vec![IrEdge { id: 30, curve: Some(0), start: Some(0), end: Some(0), fin_curve: None, tol }, IrEdge { id: 31, curve: Some(1), start: Some(1), end: Some(1), fin_curve: None, tol: None }];
            let lp = |id, edge, forward| IrLoop { id, fins: vec![IrFin { edge, forward }], vertex: None };
            let face = |id, surface, loops| IrFace { id, surface: Some(surface), same_sense: true, loops, back: false, colour: None, sw_id: None, sw_ids: vec![] };
            let faces = vec![face(40, 0, vec![lp(50, 0, false), lp(51, 1, true)]), face(41, 1, vec![lp(52, 0, true)]), face(42, 2, vec![lp(53, 1, false)])];
            let body = IrBody { id: 70, kind: BodyKind::Solid, regions: vec![IrRegion { solid: true, shells: vec![IrShell { id: 60, faces }] }], density: None, last_feature: None };
            let ir = Ir { schema: "test".into(), bodies: vec![body], surfaces, curves, vertices, edges, notes: vec![], import_sheets: false };
            build(&[&ir], &Limits::default()).unwrap().body
        };
        let exact = mk(None);
        assert!(ck_check::validate(&exact, 1e-6).iter().any(|i| i.code == "EDGE_OFF_SURFACE"));
        let tolerant = mk(Some(1e-6));
        assert!(ck_check::validate(&tolerant, 1e-6).is_empty(), "{:?}", ck_check::validate(&tolerant, 1e-6));
        // a deviation a hair above the declared figure (the figure is exact to its digits only) gets at most that figure
        // plus the digits' slack, so a rule that judges the part against its declared maximum is not exceeded by it
        let hair = mk(Some(d * (1.0 - 5e-4)));
        let t = hair.edge_ids().map(|e| hair.edge(e).tol).fold(0.0, f64::max);
        assert!(t >= d * SCALE * 0.999 && t <= d * (1.0 - 5e-4) * SCALE * (1.0 + DECLARED_DIGITS_SLACK) * (1.0 + 1e-12), "edge tolerance {t}");
        let t = tolerant.edge_ids().map(|e| tolerant.edge(e).tol).fold(0.0, f64::max);
        assert!(t >= d * SCALE && t <= 1e-3, "edge tolerance {t}");
    }

    #[test]
    fn a_vertex_just_off_the_closing_point_ends_the_short_way() {
        // a closed cubic loop; the edge runs forward from just past the closing point (found a little inside the end of
        // the range) to a point a little further on: the short piece, not the rest of the loop
        let n = 8;
        let ctrl: Vec<Vec<f64>> = (0..=n).map(|i| {
            let a = TAU * (i % n) as f64 / n as f64;
            vec![0.01 * a.cos(), 0.01 * a.sin(), 0.0]
        }).collect();
        let mut knots = vec![0.0; 4];
        knots.extend((1..n - 2).map(|k| k as f64 / (n - 2) as f64));
        knots.extend([1.0; 4]);
        let nc = NurbsCurveIr { degree: 3, dim: 3, ctrl, weights: None, knots, periodic: false, closed: true };
        let curves = vec![cn(1, IrCurve::BCurve(nc))];
        let ir0 = Ir { schema: "test".into(), curves: curves.clone(), ..Default::default() };
        let c = builder(&ir0).curve(0).unwrap();
        let (d0, d1) = c.curve.range();
        let start = c.curve.eval(d1 - 1e-6); // 0.1 um before the closing point
        let end = c.curve.eval(d0 + 0.05 * (d1 - d0));
        let m = |p: Vec3| [p.x / SCALE, p.y / SCALE, p.z / SCALE];
        let vertices = vec![IrVertex { id: 10, p: m(start), tol: None }, IrVertex { id: 11, p: m(end), tol: None }];
        let ir = Ir { schema: "test".into(), curves, vertices, edges: vec![IrEdge { id: 20, curve: Some(0), start: Some(0), end: Some(1), fin_curve: None, tol: None }], ..Default::default() };
        let mut b = builder(&ir);
        let e = b.edge(0).unwrap();
        let len: f64 = e.segs.iter().map(|&s| b.body.edge_length(s)).sum();
        let short = c.curve.length_between(d0, d0 + 0.05 * (d1 - d0));
        assert!((len - short).abs() < 1e-3 * short, "edge length {len}, the short way {short}");
    }

    /// A sheet body (one disc, no solid) is built as an open surface only when asked, and then it is a part marked as a
    /// sheet that counts no solid.
    #[test]
    fn a_sheet_body_is_a_surface_part_when_asked() {
        let sn = |id, geom| IrSurfaceNode { id, geom, sense_plus: true };
        let surfaces = vec![sn(1, IrSurface::Plane { o: [0.0, 0.0, 0.0], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0] })];
        let curves = vec![IrCurveNode { id: 10, geom: IrCurve::Circle { c: [0.0; 3], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0], r: 0.01 }, sense_plus: true }];
        let vertices = vec![IrVertex { id: 20, p: [0.01, 0.0, 0.0], tol: None }];
        let edges = vec![IrEdge { id: 30, curve: Some(0), start: Some(0), end: Some(0), fin_curve: None, tol: None }];
        let lp = IrLoop { id: 50, fins: vec![IrFin { edge: 0, forward: true }], vertex: None };
        let face = IrFace { id: 40, surface: Some(0), same_sense: true, loops: vec![lp], back: false, colour: None, sw_id: None, sw_ids: vec![] };
        let body = IrBody { id: 70, kind: BodyKind::Sheet, regions: vec![IrRegion { solid: false, shells: vec![IrShell { id: 60, faces: vec![face] }] }], density: None, last_feature: None };
        let mut ir = Ir { schema: "test".into(), bodies: vec![body], surfaces, curves, vertices, edges, notes: vec![], import_sheets: false };
        assert_eq!(ir.sheet_faces(), 1);
        assert_eq!(ir.sheet_bodies(), 1);
        assert_eq!(ir.solid_faces(), 0);
        assert!(build(&[&ir], &Limits::default()).is_err(), "sheets are not built unless asked");
        ir.import_sheets = true;
        let built = build(&[&ir], &Limits::default()).unwrap();
        assert_eq!(built.solids, 0);
        assert_eq!(built.body.num_faces(), 1);
        assert!(built.parts[0].sheet && built.parts[0].refused.is_empty());
        let m = ck_topo::mass::mass_props(&built.body);
        assert!((m.area - PI * 100.0).abs() < 1e-6 * PI * 100.0, "area {}", m.area);
    }

    #[test]
    fn the_declared_tolerance_is_the_files_largest_edge_or_vertex_figure() {
        let mut ir = Ir { schema: "test".into(), ..Default::default() };
        ir.vertices = vec![IrVertex { id: 1, p: [0.0; 3], tol: Some(2e-5) }, IrVertex { id: 2, p: [0.01, 0.0, 0.0], tol: None }];
        ir.edges = vec![IrEdge { id: 3, curve: None, start: Some(0), end: Some(1), fin_curve: None, tol: Some(6e-5) }, IrEdge { id: 4, curve: None, start: Some(1), end: Some(1), fin_curve: None, tol: None }];
        let lp = |edge| IrLoop { id: 9, fins: vec![IrFin { edge, forward: true }], vertex: None };
        let face = |loops| IrFace { id: 1, surface: None, same_sense: true, loops, back: false, colour: None, sw_id: None, sw_ids: vec![] };
        assert!((declared_tol_of(&ir, &[face(vec![lp(0)])]) - 6e-5 * SCALE).abs() < 1e-12);
        // an exact edge ending at exact vertices declares nothing
        assert_eq!(declared_tol_of(&ir, &[face(vec![lp(1)])]), 0.0);
        // a vertex alone (no edge tolerance) is counted at its own figure
        ir.edges[0].tol = None;
        assert!((declared_tol_of(&ir, &[face(vec![lp(0)])]) - 2e-5 * SCALE).abs() < 1e-12);
    }

    fn vtx(id: i64, p: [f64; 3]) -> IrVertex {
        IrVertex { id, p, tol: None }
    }

    /// A tolerant edge (no curve of its own, a fin curve) from vertex 0 to vertex 1.
    fn fin_edge(curve: usize) -> IrEdge {
        IrEdge { id: 40, curve: None, start: Some(0), end: Some(1), fin_curve: Some(curve), tol: Some(3e-5) }
    }

    #[test]
    fn an_sp_curve_on_a_blend_in_the_files_parameters_is_the_section_through_its_vertices() {
        // the 1 mm round runs 20 mm along y; the file's SP-curve of a section is (spine parameter, 0..1) with the spine
        // parameter its own (7 mm here), not the built surface's arc length (the section at y = 2 is at 12 mm there)
        let mut ir = round_ir(IrSurface::Plane { o: [0.0; 3], n: [1.0, 0.0, 0.0], x: [0.0, 1.0, 0.0] });
        let uv = NurbsCurveIr { degree: 1, dim: 2, ctrl: vec![vec![0.007, 0.0], vec![0.007, 1.0]], weights: None, knots: vec![0.0, 0.0, 1.0, 1.0], periodic: false, closed: false };
        ir.curves.push(cn(6, IrCurve::Sp { surface: Some(2), uv: Some(uv) }));
        ir.curves.push(cn(7, IrCurve::Trimmed { basis: Some(2), p1: [0.0; 3], p2: [0.0; 3], t1: 0.0, t2: 1.0 }));
        ir.vertices = vec![vtx(1, [0.001, 0.002, 0.0]), vtx(2, [0.0, 0.002, 0.001])];
        ir.edges = vec![fin_edge(3)];
        let mut b = builder(&ir);
        let info = b.edge(0).unwrap_or_else(|e| panic!("{e:?}"));
        let ed = b.body.edge(info.segs[0]);
        for (v, p) in [(ed.v0, Vec3::new(1.0, 2.0, 0.0)), (ed.v1, Vec3::new(0.0, 2.0, 1.0))] {
            let q = b.body.vertex(v).p;
            assert!(q.dist(p) < 1e-6 || q.dist(Vec3::new(p.z, p.y, p.x)) < 1e-6, "{q:?}");
        }
        // the carrier stays on the blend and runs along the section (constant y)
        let (a, z) = ed.curve.range();
        for k in 0..=8 {
            let q = ed.curve.eval(a + (z - a) * k as f64 / 8.0);
            assert!((q.y - 2.0).abs() < 1e-3, "{q:?}");
            assert!((q.dist(Vec3::new(1.0, q.y, 1.0)) - 1.0).abs() < 1e-3, "{q:?}");
        }
    }

    #[test]
    fn a_bent_sp_curve_on_a_blend_keeps_its_shape_between_its_vertices() {
        // a curve of degree 2 across the round, in the file's parameters (metres along the spine, counted from 5 mm before
        // y = 0, and the fraction of the quarter): halfway it is at 9.75 mm and 0.4 of the way across
        let mut ir = round_ir(IrSurface::Plane { o: [0.0; 3], n: [1.0, 0.0, 0.0], x: [0.0, 1.0, 0.0] });
        let ctrl = vec![vec![0.007, 0.0], vec![0.010, 0.3], vec![0.012, 1.0]];
        let uv = NurbsCurveIr { degree: 2, dim: 2, ctrl, weights: None, knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], periodic: false, closed: false };
        ir.curves.push(cn(6, IrCurve::Sp { surface: Some(2), uv: Some(uv) }));
        let (p1, p2) = ([0.001, 0.002, 0.0], [0.0, 0.007, 0.001]);
        ir.curves.push(cn(7, IrCurve::Trimmed { basis: Some(2), p1, p2, t1: 0.0, t2: 1.0 }));
        ir.vertices = vec![vtx(1, p1), vtx(2, p2)];
        ir.edges = vec![fin_edge(3)];
        let mut b = builder(&ir);
        let info = b.edge(0).unwrap_or_else(|e| panic!("{e:?}"));
        let c = &b.body.edge(info.segs[0]).curve;
        let a = 0.4 * FRAC_PI_2;
        let q = Vec3::new(1.0 - a.sin(), 4.75, 1.0 - a.cos());
        assert!(c.eval(c.closest_param(q)).dist(q) < 2e-3, "{:?} for {q:?}", c.eval(c.closest_param(q)));
    }

    #[test]
    fn vertices_a_little_off_a_fitted_intersection_curve_take_that_as_tolerance() {
        // the chart of the planes' meeting line is exact, the file's vertices are 0.01 mm off it (the file's own curve is
        // not the chart): they are accepted with a tolerance of the gap, not refused
        let mut ir = round_ir(IrSurface::Plane { o: [0.0; 3], n: [1.0, 0.0, 0.0], x: [0.0, 1.0, 0.0] });
        let pts: Vec<[f64; 3]> = (0..5).map(|k| [0.0, -0.01 + 0.005 * k as f64, 0.0]).collect();
        ir.curves.push(cn(6, IrCurve::Intersection { pts, surfaces: [Some(0), Some(1)], bounds: [None, None], chordal: 0.0 }));
        ir.vertices = vec![vtx(1, [1e-5, -0.005, 0.0]), vtx(2, [1e-5, 0.005, 0.0])];
        ir.edges = vec![IrEdge { id: 40, curve: Some(2), start: Some(0), end: Some(1), fin_curve: None, tol: None }];
        let mut b = builder(&ir);
        let info = b.edge(0).unwrap_or_else(|e| panic!("{e:?}"));
        let ed = b.body.edge(info.segs[0]);
        assert!(b.body.vertex(ed.v0).tol >= 0.0099 && b.body.vertex(ed.v1).tol >= 0.0099);
        // the file declares no tolerance here: the raised vertex tolerances are the builder's, not the file's
        let face = IrFace { id: 1, surface: Some(0), same_sense: true, loops: vec![IrLoop { id: 2, fins: vec![IrFin { edge: 0, forward: true }], vertex: None }], back: false, colour: None, sw_id: None, sw_ids: vec![] };
        assert_eq!(declared_tol_of(&ir, &[face]), 0.0);
        // a gap beyond what a fitted carrier can be off is still refused
        ir.vertices[0].p = [0.5e-3, -0.005, 0.0];
        let mut b = builder(&ir);
        assert!(b.edge(0).is_err());
    }

    #[test]
    fn an_intersection_curve_on_a_blend_run_a_little_past_its_end_is_on_the_blend() {
        // the round ends at y = 10 mm; a plane at y = 10.1 mm meets its continuation in an arc. The curve is fitted to a
        // coarse chart of that arc, and is refined onto the supports: the blend continues past its end for that
        let mut ir = round_ir(IrSurface::Plane { o: [0.0; 3], n: [1.0, 0.0, 0.0], x: [0.0, 1.0, 0.0] });
        ir.surfaces.push(sn(8, IrSurface::Plane { o: [0.0, 0.0101, 0.0], n: [0.0, 1.0, 0.0], x: [1.0, 0.0, 0.0] }));
        let r = 0.001;
        let pts: Vec<[f64; 3]> = (0..4).map(|k| {
            let a = FRAC_PI_2 * k as f64 / 3.0;
            [r - r * a.sin(), 0.0101, r - r * a.cos()]
        }).collect();
        ir.curves.push(cn(6, IrCurve::Intersection { pts, surfaces: [Some(2), Some(3)], bounds: [None, None], chordal: 0.0 }));
        let mut b = builder(&ir);
        let c = b.curve(2).unwrap_or_else(|e| panic!("{e:?}"));
        let (a, z) = c.curve.range();
        for k in 0..=20 {
            let q = c.curve.eval(a + (z - a) * k as f64 / 20.0);
            assert!((q.y - 10.1).abs() < 1e-3 && (q.dist(Vec3::new(1.0, q.y, 1.0)) - 1.0).abs() < 1e-3, "{q:?}");
        }
    }

    #[test]
    fn cone_loop_already_visiting_apex_builds_valid_solid() {
        // Right circular cone of base radius 10 mm at z = 0 and apex at z = 10 mm (semi-angle 45 deg),
        // whose cone face loop already includes a seam edge to the apex and back starting at the apex.
        let r = 0.01;
        let h = 0.01;
        let s = std::f64::consts::FRAC_1_SQRT_2;
        let surfaces = vec![
            sn(1, IrSurface::Cone { o: [0.0, 0.0, 0.0], axis: [0.0, 0.0, -1.0], r, sin: s, cos: s, x: [1.0, 0.0, 0.0] }),
            sn(2, IrSurface::Plane { o: [0.0, 0.0, 0.0], n: [0.0, 0.0, -1.0], x: [1.0, 0.0, 0.0] }),
        ];
        let curves = vec![
            cn(10, IrCurve::Circle { c: [0.0, 0.0, 0.0], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0], r }),
            cn(11, IrCurve::Line { o: [0.0, 0.0, h], d: [s, 0.0, -s] }),
        ];
        let vertices = vec![vtx(20, [0.0, 0.0, h]), vtx(21, [r, 0.0, 0.0])];
        let edges = vec![
            IrEdge { id: 30, curve: Some(0), start: Some(1), end: Some(1), fin_curve: None, tol: None },
            IrEdge { id: 31, curve: Some(1), start: Some(0), end: Some(1), fin_curve: None, tol: None },
        ];
        // Start the cone loop at the apex vertex (the case that used to fail with "cone loop lies on the apex").
        let cone_lp = IrLoop {
            id: 50,
            fins: vec![
                IrFin { edge: 1, forward: true },
                IrFin { edge: 0, forward: true },
                IrFin { edge: 1, forward: false },
            ],
            vertex: None,
        };
        let base_lp = IrLoop { id: 51, fins: vec![IrFin { edge: 0, forward: false }], vertex: None };
        let faces = vec![
            IrFace { id: 40, surface: Some(0), same_sense: true, loops: vec![cone_lp], back: false, colour: None, sw_id: None, sw_ids: vec![] },
            IrFace { id: 41, surface: Some(1), same_sense: true, loops: vec![base_lp], back: false, colour: None, sw_id: None, sw_ids: vec![] },
        ];
        let body = IrBody { id: 70, kind: BodyKind::Solid, regions: vec![IrRegion { solid: true, shells: vec![IrShell { id: 60, faces }] }], density: None, last_feature: None };
        let ir = Ir { schema: "test".into(), bodies: vec![body], surfaces, curves, vertices, edges, notes: vec![], import_sheets: false };
        let built = build(&[&ir], &Limits::default()).unwrap();
        assert!(built.parts[0].refused.is_empty(), "refused: {:?}", built.parts[0].refused);
        assert!(ck_check::validate(&built.body, 1e-6).is_empty(), "issues: {:?}", ck_check::validate(&built.body, 1e-6));
        let mp = ck_topo::mass::mass_props(&built.body);
        let expect = PI * 10.0 * 10.0 * 10.0 / 3.0;
        assert!((mp.volume - expect).abs() < 1e-4 * expect, "vol {} vs {expect}", mp.volume);
    }

    #[test]
    fn rolling_ball_blend_with_antipodal_cylinder_foot() {
        // A 6 mm rolling-ball blend rolling inward (off = -6 mm) over a 1 mm cylinder along X
        // and outward (off = +6 mm) over a 4 mm cylinder along Z (ball encloses the 1 mm cylinder).
        let surfaces = vec![
            sn(1, IrSurface::Cylinder { o: [0.0, 0.0, 0.011], axis: [1.0, 0.0, 0.0], r: 0.001, x: [0.0, 1.0, 0.0] }),
            sn(2, IrSurface::Cylinder { o: [0.0, 0.0095, 0.021], axis: [0.0, 0.0, -1.0], r: 0.004, x: [1.0, 0.0, 0.0] }),
            sn(3, IrSurface::Blend { supports: [Some(0), Some(1)], support_plus: [false, true], spine: Some(0), spine_plus: true, range: [0.006, 0.006], limits: [None, None] }),
        ];
        // Intersection of cylinder (r = 5 mm about (x, 0, 11)) and cylinder (r = 10 mm about (0, 9.5, z)):
        // y in [-0.5, 1.0], x = sqrt(10^2 - (y - 9.5)^2), z = 11 + sqrt(5^2 - y^2).
        let pts: Vec<V3> = [-0.0004f64, 0.0002, 0.0008]
            .into_iter()
            .map(|y| {
                let x = (0.010f64 * 0.010 - (y - 0.0095).powi(2)).sqrt();
                let z = 0.011 + (0.005f64 * 0.005 - y * y).sqrt();
                [x, y, z]
            })
            .collect();
        let curves = vec![cn(10, IrCurve::Intersection { pts, surfaces: [None, None], bounds: [None, None], chordal: 0.0 })];
        let ir = Ir { schema: "test".into(), surfaces, curves, ..Default::default() };
        let mut b = builder(&ir);
        let s = b.surface(2).unwrap_or_else(|e| panic!("antipodal blend failed: {e:?}"));
        // Check a known point on the antipodal contact line at y = -0.5 mm (ball centre (0, -0.5, 15.974937))
        let c = Vec3::new(0.0, -0.5, 11.0 + (25.0f64 - 0.25).sqrt());
        let f1 = Vec3::new(0.0, 9.5 - 4.0, c.z);
        assert!(s.distance(f1) < 1e-2, "dist to s1 foot: {}", s.distance(f1));
    }

    #[test]
    fn spun_circle_on_axis_builds_valid_sphere_solid() {
        // Hemisphere of radius 5 mm represented as a SPUN_SURF of a circle centred on the axis, capped by z = 0.
        let r = 0.005;
        let surfaces = vec![
            sn(1, IrSurface::Spun { profile: Some(0), base: [0.0; 3], axis: [0.0, 0.0, 1.0] }),
            sn(2, IrSurface::Plane { o: [0.0; 3], n: [0.0, 0.0, -1.0], x: [1.0, 0.0, 0.0] }),
        ];
        let curves = vec![
            cn(10, IrCurve::Circle { c: [0.0; 3], n: [0.0, -1.0, 0.0], x: [1.0, 0.0, 0.0], r }),
            cn(11, IrCurve::Circle { c: [0.0; 3], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0], r }),
        ];
        let vertices = vec![vtx(20, [r, 0.0, 0.0])];
        let edges = vec![IrEdge { id: 30, curve: Some(1), start: Some(0), end: Some(0), fin_curve: None, tol: None }];
        let sph_lp = IrLoop { id: 50, fins: vec![IrFin { edge: 0, forward: true }], vertex: None };
        let cap_lp = IrLoop { id: 51, fins: vec![IrFin { edge: 0, forward: false }], vertex: None };
        let faces = vec![
            IrFace { id: 40, surface: Some(0), same_sense: true, loops: vec![sph_lp], back: false, colour: None, sw_id: None, sw_ids: vec![] },
            IrFace { id: 41, surface: Some(1), same_sense: true, loops: vec![cap_lp], back: false, colour: None, sw_id: None, sw_ids: vec![] },
        ];
        let body = IrBody { id: 70, kind: BodyKind::Solid, regions: vec![IrRegion { solid: true, shells: vec![IrShell { id: 60, faces }] }], density: None, last_feature: None };
        let ir = Ir { schema: "test".into(), bodies: vec![body], surfaces, curves, vertices, edges, notes: vec![], import_sheets: false };
        let built = build(&[&ir], &Limits::default()).unwrap();
        assert!(built.parts[0].refused.is_empty(), "refused: {:?}", built.parts[0].refused);
        let issues = ck_check::validate(&built.body, 1e-6);
        assert!(issues.is_empty(), "issues: {issues:?}");
        let mp = ck_topo::mass::mass_props(&built.body);
        let expect = 2.0 / 3.0 * PI * 125.0;
        assert!((mp.volume - expect).abs() < 1e-4 * expect, "vol {} vs {expect}", mp.volume);
    }

    #[test]
    fn loop_free_spun_ellipse_builds_valid_ellipsoid() {
        // Closed ellipsoid with semi-axes 40 mm (equatorial) and 30 mm (polar) represented as a loop-free SPUN_SURF.
        let surfaces = vec![sn(1, IrSurface::Spun { profile: Some(0), base: [0.0, 0.03, 0.0], axis: [0.0, 1.0, 0.0] })];
        let curves = vec![cn(10, IrCurve::Ellipse { c: [0.0; 3], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0], a: 0.04, b: 0.03 })];
        let faces = vec![IrFace { id: 40, surface: Some(0), same_sense: true, loops: vec![], back: false, colour: None, sw_id: None, sw_ids: vec![] }];
        let body = IrBody { id: 70, kind: BodyKind::Solid, regions: vec![IrRegion { solid: true, shells: vec![IrShell { id: 60, faces }] }], density: None, last_feature: None };
        let ir = Ir { schema: "test".into(), bodies: vec![body], surfaces, curves, vertices: vec![], edges: vec![], notes: vec![], import_sheets: false };
        let built = build(&[&ir], &Limits::default()).unwrap();
        assert!(built.parts[0].refused.is_empty(), "refused: {:?}", built.parts[0].refused);
        let issues = ck_check::validate(&built.body, 1e-6);
        assert!(issues.is_empty(), "issues: {issues:?}");
        let mp = ck_topo::mass::mass_props(&built.body);
        let expect = 4.0 / 3.0 * PI * 40.0 * 40.0 * 30.0;
        assert!((mp.volume - expect).abs() < 1e-3 * expect, "vol {} vs {expect}", mp.volume);
    }

    fn memo_sizes() -> [usize; 4] {
        [PCURVE_MEMO.with(|m| m.borrow().len()), FOOT_MEMO.with(|m| m.borrow().len()), PROJECT_MEMO.with(|m| m.borrow().len()), FAR_GRID.with(|m| m.borrow().len())]
    }

    /// Bodies of one file built again and again (the history read builds the file's solid at each saved state, most of
    /// whose faces are those of the others): inside `keeping_memos` a second build of the same faces finds every parameter
    /// curve in the memo (it adds no entry), the bodies are the one built alone, and the memos are emptied at the end.
    #[test]
    fn a_body_built_again_with_the_memos_kept_reuses_them_and_is_the_same() {
        // a closed cubic spline section swept 10 mm along z between two planes, its bottom ring two edges (the walls'
        // parameter curves are fitted: no curve of the file gives them)
        let h = 0.010;
        let poly = [[10.0, 0.0], [10.0, 8.0], [0.0, 12.0], [-10.0, 8.0], [-10.0, -8.0], [0.0, -12.0], [10.0, -8.0], [10.0, 0.0]];
        let knots = vec![0.0, 0.0, 0.0, 0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.0, 1.0, 1.0];
        let sec_mm = BSplineCurve::new(3, knots.clone(), poly.iter().map(|p| Vec3::new(p[0], p[1], 0.0)).collect()).unwrap();
        let section = NurbsCurveIr { degree: 3, dim: 3, ctrl: poly.iter().map(|p| vec![p[0] * 1e-3, p[1] * 1e-3, 0.0]).collect(), weights: None, knots, periodic: false, closed: true };
        let uv = NurbsCurveIr { degree: 1, dim: 2, ctrl: vec![vec![0.0, h], vec![1.0, h]], weights: None, knots: vec![0.0, 0.0, 1.0, 1.0], periodic: false, closed: false };
        let surfaces = vec![
            sn(1, IrSurface::Swept { section: Some(0), dir: [0.0, 0.0, 1.0] }),
            sn(2, IrSurface::Plane { o: [0.0; 3], n: [0.0, 0.0, -1.0], x: [1.0, 0.0, 0.0] }),
            sn(3, IrSurface::Plane { o: [0.0, 0.0, h], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0] }),
        ];
        let curves = vec![cn(10, IrCurve::BCurve(section)), cn(11, IrCurve::Sp { surface: Some(0), uv: Some(uv) })];
        let at = |u: f64| {
            let p = sec_mm.eval(u);
            [p.x * 1e-3, p.y * 1e-3, 0.0]
        };
        let vertices = vec![vtx(20, at(0.3)), vtx(21, at(0.7))];
        let edge = |id: i64, curve: usize, ends: Option<(usize, usize)>| IrEdge { id, curve: Some(curve), start: ends.map(|e| e.0), end: ends.map(|e| e.1), fin_curve: None, tol: None };
        let edges = vec![edge(30, 1, None), edge(31, 0, Some((0, 1))), edge(32, 0, Some((1, 0)))];
        let lp = |id: i64, fins: Vec<(usize, bool)>| IrLoop { id, fins: fins.into_iter().map(|(edge, forward)| IrFin { edge, forward }).collect(), vertex: None };
        let face = |id: i64, surface: usize, loops: Vec<IrLoop>| IrFace { id, surface: Some(surface), same_sense: true, loops, back: false, colour: None, sw_id: None, sw_ids: vec![] };
        let faces = vec![face(40, 0, vec![lp(50, vec![(1, true), (2, true)]), lp(51, vec![(0, false)])]), face(41, 1, vec![lp(52, vec![(2, false), (1, false)])]), face(42, 2, vec![lp(53, vec![(0, true)])])];
        let body = IrBody { id: 70, kind: BodyKind::Solid, regions: vec![IrRegion { solid: true, shells: vec![IrShell { id: 60, faces }] }], density: None, last_feature: None };
        let ir = Ir { schema: "test".into(), bodies: vec![body], surfaces, curves, vertices, edges, notes: vec![], import_sheets: false };
        let faces_of = |b: &Built| b.parts.iter().map(|p| p.faces.clone()).collect::<Vec<_>>();
        let alone = build(&[&ir], &Limits::default()).unwrap();
        assert!(ck_check::validate(&alone.body, 1e-6).is_empty());
        let (first, second, after_first, after_second) = keeping_memos(|| {
            let a = build(&[&ir], &Limits::default()).unwrap();
            let n1 = memo_sizes();
            let b = build(&[&ir], &Limits::default()).unwrap();
            (a, b, n1, memo_sizes())
        });
        assert!(after_first[0] > 0, "the walls' parameter curves are fitted and kept: {after_first:?}");
        assert_eq!(after_first, after_second, "the second build of the same faces found everything in the memos");
        for b in [&first, &second] {
            assert!(b.body == alone.body && faces_of(b) == faces_of(&alone), "the same body as built alone");
        }
        assert_eq!(memo_sizes(), [0; 4], "emptied when the scope ends");
    }

    #[test]
    fn the_wall_of_an_extruded_closed_spline_between_two_rings_is_a_closed_solid() {
        // A closed cubic spline section (clamped, first control point = last, counter-clockwise) swept 10 mm along z,
        // closed by two planes: the swept wall has two loops that each run right round the section and no seam, as the
        // file gives it. The top ring is an SP-curve, a straight line in the swept surface's parameters, sampled all
        // the way round to the closing point. The bottom ring is one ring edge on the section, or two edges between
        // vertices away from the closing point (one of them runs over it and has to be split where the seam goes).
        let h = 0.010;
        let poly = [[10.0, 0.0], [10.0, 8.0], [0.0, 12.0], [-10.0, 8.0], [-10.0, -8.0], [0.0, -12.0], [10.0, -8.0], [10.0, 0.0]];
        let knots = vec![0.0, 0.0, 0.0, 0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.0, 1.0, 1.0];
        let sec_mm = BSplineCurve::new(3, knots.clone(), poly.iter().map(|p| Vec3::new(p[0], p[1], 0.0)).collect()).unwrap();
        let n = 20000;
        let pts: Vec<Vec3> = (0..n).map(|i| sec_mm.eval(i as f64 / n as f64)).collect();
        let (mut area, mut len) = (0.0, 0.0);
        for i in 0..n {
            let (a, b) = (pts[i], pts[(i + 1) % n]);
            area += 0.5 * (a.x * b.y - b.x * a.y);
            len += a.dist(b);
        }
        for two_edges in [false, true] {
            let section = NurbsCurveIr { degree: 3, dim: 3, ctrl: poly.iter().map(|p| vec![p[0] * 1e-3, p[1] * 1e-3, 0.0]).collect(), weights: None, knots: knots.clone(), periodic: false, closed: true };
            let uv = NurbsCurveIr { degree: 1, dim: 2, ctrl: vec![vec![0.0, h], vec![1.0, h]], weights: None, knots: vec![0.0, 0.0, 1.0, 1.0], periodic: false, closed: false };
            let surfaces = vec![
                sn(1, IrSurface::Swept { section: Some(0), dir: [0.0, 0.0, 1.0] }),
                sn(2, IrSurface::Plane { o: [0.0; 3], n: [0.0, 0.0, -1.0], x: [1.0, 0.0, 0.0] }),
                sn(3, IrSurface::Plane { o: [0.0, 0.0, h], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0] }),
            ];
            let curves = vec![cn(10, IrCurve::BCurve(section)), cn(11, IrCurve::Sp { surface: Some(0), uv: Some(uv) })];
            let at = |u: f64| { let p = sec_mm.eval(u); [p.x * 1e-3, p.y * 1e-3, 0.0] };
            let vertices = vec![vtx(20, at(0.3)), vtx(21, at(0.7))];
            let edge = |id: i64, curve: usize, ends: Option<(usize, usize)>| IrEdge { id, curve: Some(curve), start: ends.map(|e| e.0), end: ends.map(|e| e.1), fin_curve: None, tol: None };
            // edges: 0 the top ring; then the bottom ring as one edge, or as two
            let (edges, bottom): (Vec<IrEdge>, Vec<usize>) = if two_edges { (vec![edge(30, 1, None), edge(31, 0, Some((0, 1))), edge(32, 0, Some((1, 0)))], vec![1, 2]) } else { (vec![edge(30, 1, None), edge(31, 0, None)], vec![1]) };
            let lp = |id: i64, fins: Vec<(usize, bool)>| IrLoop { id, fins: fins.into_iter().map(|(edge, forward)| IrFin { edge, forward }).collect(), vertex: None };
            let face = |id: i64, surface: usize, loops: Vec<IrLoop>| IrFace { id, surface: Some(surface), same_sense: true, loops, back: false, colour: None, sw_id: None, sw_ids: vec![] };
            let fwd: Vec<(usize, bool)> = bottom.iter().map(|&e| (e, true)).collect();
            let back: Vec<(usize, bool)> = bottom.iter().rev().map(|&e| (e, false)).collect();
            let faces = vec![face(40, 0, vec![lp(50, fwd), lp(51, vec![(0, false)])]), face(41, 1, vec![lp(52, back)]), face(42, 2, vec![lp(53, vec![(0, true)])])];
            let body = IrBody { id: 70, kind: BodyKind::Solid, regions: vec![IrRegion { solid: true, shells: vec![IrShell { id: 60, faces }] }], density: None, last_feature: None };
            let ir = Ir { schema: "test".into(), bodies: vec![body], surfaces, curves, vertices, edges, notes: vec![], import_sheets: false };
            let built = build(&[&ir], &Limits::default()).unwrap();
            assert!(built.parts[0].refused.is_empty(), "two edges {two_edges}: refused: {:?}", built.parts[0].refused);
            let issues = ck_check::validate(&built.body, 1e-6);
            assert!(issues.is_empty(), "two edges {two_edges}: issues: {issues:?}");
            let wall = built.parts[0].faces[0];
            let wa = ck_topo::mass::faces_moments(&built.body, &[wall], Vec3::ZERO).area.abs();
            assert!((wa - len * 10.0).abs() < 1e-5 * len * 10.0, "two edges {two_edges}: wall area {wa} vs {}", len * 10.0);
            let v = ck_topo::mass::mass_props(&built.body).volume;
            assert!((v - area * 10.0).abs() < 1e-5 * area * 10.0, "two edges {two_edges}: volume {v} vs {}", area * 10.0);
        }
    }

    #[test]
    fn a_dished_end_of_a_spun_spline_with_one_loop_and_a_pole_is_a_closed_solid() {
        // A dished end: the parabola z = h (1 - (r/R)^2) (R = 20 mm, h = 6 mm, a degree 2 B-curve from the rim to the
        // axis) spun about the axis, closed by a disc. The spun face has one loop round the axis (the rim, two arcs)
        // and a loop of one vertex at the pole, as the file gives it; with the file's axis either way along the line,
        // and with the profile running from the rim to the pole or from the pole to the rim.
        let (r, h) = (0.020, 0.006);
        for (az, flip) in [(1.0, false), (-1.0, false), (1.0, true), (-1.0, true)] {
            let surfaces = vec![
                sn(1, IrSurface::Spun { profile: Some(0), base: [0.0, 0.0, 0.1], axis: [0.0, 0.0, az] }),
                sn(2, IrSurface::Plane { o: [0.0; 3], n: [0.0, 0.0, -1.0], x: [1.0, 0.0, 0.0] }),
            ];
            let mut ctrl = vec![vec![r, 0.0, 0.0], vec![0.5 * r, 0.0, h], vec![0.0, 0.0, h]];
            if flip {
                ctrl.reverse();
            }
            let prof = NurbsCurveIr { degree: 2, dim: 3, ctrl, weights: None, knots: vec![0.0, 0.0, 0.0, 0.7, 0.7, 0.7], periodic: false, closed: false };
            let curves = vec![cn(10, IrCurve::BCurve(prof)), cn(11, IrCurve::Circle { c: [0.0; 3], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0], r })];
            let vertices = vec![vtx(20, [0.6 * r, 0.8 * r, 0.0]), vtx(21, [-r, 0.0, 0.0]), vtx(22, [0.0, 0.0, h])];
            let edge = |id: i64, s: usize, e: usize| IrEdge { id, curve: Some(1), start: Some(s), end: Some(e), fin_curve: None, tol: None };
            let edges = vec![edge(30, 0, 1), edge(31, 1, 0)];
            let lp = |id: i64, fins: &[(usize, bool)]| IrLoop { id, fins: fins.iter().map(|&(edge, forward)| IrFin { edge, forward }).collect(), vertex: None };
            let pole = IrLoop { id: 52, fins: vec![], vertex: Some(2) };
            // (the natural normal of the spun surface is the file's: profile direction x direction of the turn about its
            // axis; the face is given the sense that makes it face out of the solid)
            let out = (az > 0.0) == flip;
            let faces = vec![
                IrFace { id: 40, surface: Some(0), same_sense: out, loops: vec![lp(50, &[(0, true), (1, true)]), pole], back: false, colour: None, sw_id: None, sw_ids: vec![] },
                IrFace { id: 41, surface: Some(1), same_sense: true, loops: vec![lp(51, &[(1, false), (0, false)])], back: false, colour: None, sw_id: None, sw_ids: vec![] },
            ];
            let body = IrBody { id: 70, kind: BodyKind::Solid, regions: vec![IrRegion { solid: true, shells: vec![IrShell { id: 60, faces }] }], density: None, last_feature: None };
            let ir = Ir { schema: "test".into(), bodies: vec![body], surfaces, curves, vertices, edges, notes: vec![], import_sheets: false };
            let built = build(&[&ir], &Limits::default()).unwrap();
            assert!(built.parts[0].refused.is_empty(), "axis {az} flip {flip}: refused: {:?}", built.parts[0].refused);
            let issues = ck_check::validate(&built.body, 1e-6);
            assert!(issues.is_empty(), "axis {az} flip {flip}: issues: {issues:?}");
            let dome = built.body.face_ids().find(|&f| matches!(built.body.face(f).surface, Surface::Revolution { .. })).expect("spun face");
            let area = ck_topo::mass::faces_moments(&built.body, &[dome], Vec3::ZERO).area.abs();
            let (rr, hh) = (20.0f64, 6.0f64);
            let expect = PI * rr / (6.0 * hh * hh) * ((rr * rr + 4.0 * hh * hh).powf(1.5) - rr.powi(3));
            assert!((area - expect).abs() < 1e-5 * expect, "axis {az} flip {flip}: dome area {area} vs {expect}");
            let v = ck_topo::mass::mass_props(&built.body).volume;
            let ve = 0.5 * PI * rr * rr * hh;
            assert!((v - ve).abs() < 1e-5 * ve, "axis {az} flip {flip}: volume {v} vs {ve}");
        }
    }

    #[test]
    fn a_torus_band_from_its_closing_isoline_is_the_band_not_the_rest_of_the_torus() {
        // A 15 degree bend of a tube (ring radius 2 mm, tube radius 1 mm) between two meridian circles, one of them on the
        // torus's closing isoline (azimuth 180 degrees), capped by two discs; with the torus axis either way up.
        let (major, minor) = (0.002, 0.001);
        let (s, c) = (195f64.to_radians().sin(), 195f64.to_radians().cos());
        for az in [-1.0, 1.0] {
            let surfaces = vec![
                sn(1, IrSurface::Torus { c: [0.0; 3], axis: [0.0, 0.0, az], major, minor, x: [1.0, 0.0, 0.0] }),
                sn(2, IrSurface::Plane { o: [-major, 0.0, 0.0], n: [0.0, 1.0, 0.0], x: [0.0, 0.0, 1.0] }),
                sn(3, IrSurface::Plane { o: [major * c, major * s, 0.0], n: [-s, c, 0.0], x: [0.0, 0.0, 1.0] }),
            ];
            let curves = vec![
                cn(10, IrCurve::Circle { c: [-major, 0.0, 0.0], n: [0.0, 1.0, 0.0], x: [0.0, 0.0, 1.0], r: minor }),
                cn(11, IrCurve::Circle { c: [major * c, major * s, 0.0], n: [s, -c, 0.0], x: [0.0, 0.0, 1.0], r: minor }),
            ];
            let ring = |id: i64, curve: usize| IrEdge { id, curve: Some(curve), start: None, end: None, fin_curve: None, tol: None };
            let edges = vec![ring(30, 0), ring(31, 1)];
            let lp = |id: i64, edge: usize, forward: bool| IrLoop { id, fins: vec![IrFin { edge, forward }], vertex: None };
            let face = |id: i64, surface: usize, loops: Vec<IrLoop>| IrFace { id, surface: Some(surface), same_sense: true, loops, back: false, colour: None, sw_id: None, sw_ids: vec![] };
            let faces = vec![face(40, 0, vec![lp(50, 1, true), lp(51, 0, false)]), face(41, 1, vec![lp(52, 0, true)]), face(42, 2, vec![lp(53, 1, false)])];
            let body = IrBody { id: 70, kind: BodyKind::Solid, regions: vec![IrRegion { solid: true, shells: vec![IrShell { id: 60, faces }] }], density: None, last_feature: None };
            let ir = Ir { schema: "test".into(), bodies: vec![body], surfaces, curves, vertices: vec![], edges, notes: vec![], import_sheets: false };
            let built = build(&[&ir], &Limits::default()).unwrap();
            assert!(built.parts[0].refused.is_empty(), "refused: {:?}", built.parts[0].refused);
            let band = built.body.face_ids().find(|&f| matches!(built.body.face(f).surface, Surface::Torus { .. })).expect("torus face");
            let area = ck_topo::mass::faces_moments(&built.body, &[band], Vec3::ZERO).area.abs();
            let expect = 4.0 * PI * PI * 2.0 * 1.0 * 15.0 / 360.0;
            assert!((area - expect).abs() < 1e-6 * expect, "axis {az}: band area {area} vs {expect}");
            let v = ck_topo::mass::mass_props(&built.body).volume;
            let ve = PI * 2.0 * 15f64.to_radians();
            assert!((v - ve).abs() < 1e-6 * ve, "axis {az}: volume {v} vs {ve}");
        }
    }

    #[test]
    fn a_torus_band_whose_ring_of_several_edges_closes_only_to_the_files_tolerance_is_the_band() {
        // A 100 degree bend of a tube (ring radius 40 mm, tube radius 20 mm) from azimuth 300 to 40 degrees, across the
        // torus's closing isoline, capped by two discs. The ring at 300 degrees is one circle; the ring at 40 degrees
        // is two arcs that meet at one end only to within 6e-5 mm (two vertices 3e-6 rad apart round the tube), as the
        // edges of a ring cut by other faces do in a file: the ring's pcurves then run 3e-6 rad short of a whole turn.
        let (major, minor, gap) = (0.040, 0.020, 3e-6);
        let (sl, cl) = 300f64.to_radians().sin_cos();
        let (sh, ch) = 40f64.to_radians().sin_cos();
        let surfaces = vec![
            sn(1, IrSurface::Torus { c: [0.0; 3], axis: [0.0, 0.0, 1.0], major, minor, x: [1.0, 0.0, 0.0] }),
            sn(2, IrSurface::Plane { o: [major * cl, major * sl, 0.0], n: [sl, -cl, 0.0], x: [0.0, 0.0, 1.0] }),
            sn(3, IrSurface::Plane { o: [major * ch, major * sh, 0.0], n: [-sh, ch, 0.0], x: [0.0, 0.0, 1.0] }),
        ];
        // (meridian circles whose parameter is the tube angle)
        let curves = vec![
            cn(10, IrCurve::Circle { c: [major * cl, major * sl, 0.0], n: [sl, -cl, 0.0], x: [cl, sl, 0.0], r: minor }),
            cn(11, IrCurve::Circle { c: [major * ch, major * sh, 0.0], n: [sh, -ch, 0.0], x: [ch, sh, 0.0], r: minor }),
        ];
        let on_high = |v: f64| { let r = major + minor * v.cos(); [r * ch, r * sh, minor * v.sin()] };
        let vertices = vec![vtx(20, on_high(0.0)), vtx(21, on_high(PI)), vtx(22, on_high(PI + gap))];
        let edge = |id: i64, curve: usize, ends: Option<(usize, usize)>| IrEdge { id, curve: Some(curve), start: ends.map(|e| e.0), end: ends.map(|e| e.1), fin_curve: None, tol: None };
        let edges = vec![edge(30, 0, None), edge(31, 1, Some((0, 1))), edge(32, 1, Some((2, 0)))];
        let lp = |id: i64, fins: &[(usize, bool)]| IrLoop { id, fins: fins.iter().map(|&(edge, forward)| IrFin { edge, forward }).collect(), vertex: None };
        let face = |id: i64, surface: usize, loops: Vec<IrLoop>| IrFace { id, surface: Some(surface), same_sense: true, loops, back: false, colour: None, sw_id: None, sw_ids: vec![] };
        let faces = vec![
            face(40, 0, vec![lp(50, &[(1, true), (2, true)]), lp(51, &[(0, false)])]),
            face(41, 1, vec![lp(52, &[(0, true)])]),
            face(42, 2, vec![lp(53, &[(2, false), (1, false)])]),
        ];
        let body = IrBody { id: 70, kind: BodyKind::Solid, regions: vec![IrRegion { solid: true, shells: vec![IrShell { id: 60, faces }] }], density: None, last_feature: None };
        let ir = Ir { schema: "test".into(), bodies: vec![body], surfaces, curves, vertices, edges, notes: vec![], import_sheets: false };
        let built = build(&[&ir], &Limits::default()).unwrap();
        assert!(built.parts[0].refused.is_empty(), "refused: {:?}", built.parts[0].refused);
        let band = built.body.face_ids().find(|&f| matches!(built.body.face(f).surface, Surface::Torus { .. })).expect("torus face");
        assert!(built.body.face(band).sense, "the band faces out of the tube");
        let area = ck_topo::mass::faces_moments(&built.body, &[band], Vec3::ZERO).area.abs();
        let expect = 4.0 * PI * PI * 40.0 * 20.0 * 100.0 / 360.0;
        assert!((area - expect).abs() < 1e-4 * expect, "band area {area} vs {expect}");
        let v = ck_topo::mass::mass_props(&built.body).volume;
        let ve = PI * 20.0 * 20.0 * 40.0 * 100f64.to_radians();
        assert!((v - ve).abs() < 1e-4 * ve, "volume {v} vs {ve}");
    }

    #[test]
    fn a_torus_band_round_the_axis_of_more_than_half_the_tube_is_not_the_shorter_one() {
        // A rolled rim: a tube (ring radius 40 mm, tube radius 8 mm) with its top cut off flat 4 mm above its middle.
        // The torus face runs between the two circles of the cut the long way, 240 degrees round the tube through the
        // bottom; the 120 degrees over the top are not part of it.
        let (major, minor) = (0.040, 0.008);
        let (h, w) = (minor * 0.5, minor * 30f64.to_radians().cos());
        let surfaces = vec![
            sn(1, IrSurface::Torus { c: [0.0; 3], axis: [0.0, 0.0, 1.0], major, minor, x: [1.0, 0.0, 0.0] }),
            sn(2, IrSurface::Plane { o: [0.0, 0.0, h], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0] }),
        ];
        let circle = |id: i64, r: f64| cn(id, IrCurve::Circle { c: [0.0, 0.0, h], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0], r });
        let curves = vec![circle(10, major - w), circle(11, major + w)];
        let ring = |id: i64, curve: usize| IrEdge { id, curve: Some(curve), start: None, end: None, fin_curve: None, tol: None };
        let edges = vec![ring(30, 0), ring(31, 1)];
        let lp = |id: i64, edge: usize, forward: bool| IrLoop { id, fins: vec![IrFin { edge, forward }], vertex: None };
        let face = |id: i64, surface: usize, loops: Vec<IrLoop>| IrFace { id, surface: Some(surface), same_sense: true, loops, back: false, colour: None, sw_id: None, sw_ids: vec![] };
        let faces = vec![face(40, 0, vec![lp(50, 0, true), lp(51, 1, false)]), face(41, 1, vec![lp(52, 1, true), lp(53, 0, false)])];
        let body = IrBody { id: 70, kind: BodyKind::Solid, regions: vec![IrRegion { solid: true, shells: vec![IrShell { id: 60, faces }] }], density: None, last_feature: None };
        let ir = Ir { schema: "test".into(), bodies: vec![body], surfaces, curves, vertices: vec![], edges, notes: vec![], import_sheets: false };
        let built = build(&[&ir], &Limits::default()).unwrap();
        assert!(built.parts[0].refused.is_empty(), "refused: {:?}", built.parts[0].refused);
        let band = built.body.face_ids().find(|&f| matches!(built.body.face(f).surface, Surface::Torus { .. })).expect("torus face");
        assert!(built.body.face(band).sense, "the band faces out of the tube");
        let area = ck_topo::mass::faces_moments(&built.body, &[band], Vec3::ZERO).area.abs();
        let expect = 4.0 * PI * PI * 40.0 * 8.0 * 240.0 / 360.0;
        assert!((area - expect).abs() < 1e-6 * expect, "band area {area} vs {expect}");
        let v = ck_topo::mass::mass_props(&built.body).volume;
        let third = TAU / 3.0;
        let ve = TAU * 40.0 * (PI * 64.0 - 32.0 * (third - third.sin()));
        assert!((v - ve).abs() < 1e-6 * ve, "volume {v} vs {ve}");
        let issues = ck_check::validate(&built.body, 1e-6);
        assert!(issues.is_empty(), "issues: {issues:?}");
    }

    /// A sphere face whose only loop is a hole, not round the sphere's axis: the face is all the rest of the sphere.
    #[test]
    fn a_sphere_face_bounded_by_a_hole_only_is_the_rest_of_the_sphere() {
        // a hole beside the poles of the file's sphere frame, and one over a pole with its rim a degree from it
        for tilt in [0.2f64, FRAC_PI_2 - 0.6 + 1f64.to_radians()] {
            let _ = holed_ball(tilt, 0.6, false);
        }
        // a hole a ten-millionth of a radian across is still a hole
        let _ = holed_ball(0.2, 1e-7, false);
        // and the cap itself, with the pole a degree inside its rim
        let _ = holed_ball(FRAC_PI_2 - 0.6 + 1f64.to_radians(), 0.6, true);
        // nearly half the ball, the pole just inside: another axis would bring the poles closer to the rim
        // (its rim is 1.2 degrees from where the new poles would be, and 3 from the old one; in two arcs, to be read as a cap)
        let b = holed_ball_of(FRAC_PI_2 - 1.55 + 3f64.to_radians(), 1.55, true, 2);
        assert!(b.face_ids().all(|f| !matches!(b.face(f).surface, Surface::Sphere { frame, .. } if frame.z.z < 0.999)));
    }

    #[test]
    fn a_zone_of_a_ball_between_two_parallel_flats() {
        // the flats stand across an axis 1.87 from the frame's own; the outer rim is past that axis's equator
        let (r, tilt, a, b) = (10.0f64, 1.869f64, 1.81f64, 0.34f64);
        let n = [tilt.sin(), 0.0, tilt.cos()];
        let x = [0.0, 1.0, 0.0];
        let rim = |id: i64, th: f64| cn(id, IrCurve::Circle { c: [n[0] * r * th.cos(), 0.0, n[2] * r * th.cos()], n, x, r: r * th.sin() });
        let at = |id: i64, th: f64| vtx(id, [n[0] * r * th.cos(), r * th.sin(), n[2] * r * th.cos()]);
        let edge = |id, k| IrEdge { id, curve: Some(k), start: Some(k), end: Some(k), fin_curve: None, tol: None };
        let ring = |id, edge, forward| IrLoop { id, fins: vec![IrFin { edge, forward }], vertex: None };
        let faces = vec![IrFace { id: 40, surface: Some(0), same_sense: true, loops: vec![ring(50, 0, true), ring(51, 1, false)], back: false, colour: None, sw_id: None, sw_ids: vec![] }];
        let body = IrBody { id: 70, kind: BodyKind::Sheet, regions: vec![IrRegion { solid: false, shells: vec![IrShell { id: 60, faces }] }], density: None, last_feature: None };
        let surfaces = vec![IrSurfaceNode { id: 1, geom: IrSurface::Sphere { c: [0.0; 3], axis: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0], r }, sense_plus: true }];
        let ir = Ir { schema: "test".into(), bodies: vec![body], surfaces, curves: vec![rim(10, a), rim(11, b)], vertices: vec![at(20, a), at(21, b)], edges: vec![edge(30, 0), edge(31, 1)], notes: vec![], import_sheets: true };
        let built = build(&[&ir], &Limits::default()).unwrap();
        assert!(built.parts[0].refused.is_empty(), "refused: {:?}", built.parts[0].refused);
        let area: f64 = built.body.face_ids().map(|f| ck_topo::mass::face_area(&built.body, f)).sum();
        let expect = TAU * r * r * (b.cos() - a.cos()) * 1e6; // the file's lengths are metres
        assert!((area - expect).abs() < 2e-3 * expect, "area {area} vs {expect}");
    }

    /// A ball of radius 10 cut by a flat of angular radius `rim` whose axis stands `tilt` above the frame's equator: the
    /// rest of the ball, or with `cap` the piece cut off.
    fn holed_ball(tilt: f64, rim: f64, cap: bool) -> ck_topo::body::Body {
        holed_ball_of(tilt, rim, cap, 1)
    }

    /// [`holed_ball`] with the rim written as `arcs` (1 or 2) edges.
    fn holed_ball_of(tilt: f64, rim: f64, cap: bool, arcs: usize) -> ck_topo::body::Body {
        let (r, d) = (10.0, 10.0 * rim.cos());
        let n = [tilt.cos(), 0.0, tilt.sin()];
        let x = [-tilt.sin(), 0.0, tilt.cos()];
        let o = [n[0] * d, 0.0, n[2] * d];
        let a = 10.0 * rim.sin();
        let out = if cap { [-n[0], -n[1], -n[2]] } else { n };
        let surfaces = vec![
            IrSurfaceNode { id: 1, geom: IrSurface::Sphere { c: [0.0; 3], axis: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0], r }, sense_plus: true },
            IrSurfaceNode { id: 2, geom: IrSurface::Plane { o, n: out, x }, sense_plus: true },
        ];
        let curves = vec![cn(10, IrCurve::Circle { c: o, n, x, r: a })];
        let mut vertices = vec![vtx(20, [o[0] + a * x[0], 0.0, o[2] + a * x[2]])];
        if arcs == 2 {
            vertices.push(vtx(21, [o[0] - a * x[0], 0.0, o[2] - a * x[2]]));
        }
        let edges = (0..arcs).map(|i| IrEdge { id: 30 + i as i64, curve: Some(0), start: Some(i), end: Some((i + 1) % arcs), fin_curve: None, tol: None }).collect();
        let face = |id, surface, forward| {
            let mut fins: Vec<IrFin> = (0..arcs).map(|edge| IrFin { edge, forward }).collect();
            if !forward {
                fins.reverse();
            }
            IrFace { id, surface: Some(surface), same_sense: true, loops: vec![IrLoop { id: id + 10, fins, vertex: None }], back: false, colour: None, sw_id: None, sw_ids: vec![] }
        };
        let faces = vec![face(40, 0, cap), face(41, 1, !cap)];
        let body = IrBody { id: 70, kind: BodyKind::Solid, regions: vec![IrRegion { solid: true, shells: vec![IrShell { id: 60, faces }] }], density: None, last_feature: None };
        let ir = Ir { schema: "test".into(), bodies: vec![body], surfaces, curves, vertices, edges, notes: vec![], import_sheets: false };
        let built = build(&[&ir], &Limits::default()).unwrap();
        assert!(built.parts[0].refused.is_empty(), "refused: {:?}", built.parts[0].refused);
        assert!(ck_check::validate(&built.body, 1e-6).is_empty(), "issues: {:?}", ck_check::validate(&built.body, 1e-6));
        let h = r - d;
        let piece = PI * h * h * (3.0 * r - h) / 3.0;
        let expect = if cap { piece } else { 4.0 / 3.0 * PI * r * r * r - piece };
        let v = ck_topo::mass::mass_props(&built.body).volume;
        let expect = expect * 1e9; // the file's lengths are metres
        assert!((v - expect).abs() < 1e-4 * expect, "vol {v} vs {expect}");
        built.body
    }

    /// The same on a torus: a window in the face, bounded by two arcs round the tube and two round the axis.
    #[test]
    fn a_torus_face_bounded_by_a_hole_only_is_the_rest_of_the_torus() {
        // as a torus, and as a file that writes it as a spun circle
        for spun in [false, true] {
            windowed_ring(spun, 3.0);
        }
        // on a spun ellipse, closed both ways as well, there is no place for the seams: the face is refused
        windowed_ring(true, 2.0);
    }

    /// A ring of radius 10 whose tube is 3 across and `high` up, with a window cut out of it.
    fn windowed_ring(spun: bool, high: f64) {
        let (major, minor) = (10.0, 3.0);
        let (u0, u1, v0, v1) = (-0.3f64, 0.4f64, -0.5f64, 0.6f64);
        let at = |u: f64, v: f64| [(major + minor * v.cos()) * u.cos(), (major + minor * v.cos()) * u.sin(), high * v.sin()];
        let ring = |v: f64| IrCurve::Circle { c: [0.0, 0.0, high * v.sin()], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0], r: major + minor * v.cos() };
        let tube = |u: f64| {
            let (c, n, x) = ([major * u.cos(), major * u.sin(), 0.0], [u.sin(), -u.cos(), 0.0], [u.cos(), u.sin(), 0.0]);
            if high == minor { IrCurve::Circle { c, n, x, r: minor } } else { IrCurve::Ellipse { c, n, x, a: minor, b: high } }
        };
        let curves = vec![cn(10, ring(v0)), cn(11, tube(u1)), cn(12, ring(v1)), cn(13, tube(u0)), // the spun profile, turning the way that gives the surface the torus's outward normal
            cn(14, if high == minor {
                IrCurve::Circle { c: [major, 0.0, 0.0], n: [0.0, 1.0, 0.0], x: [1.0, 0.0, 0.0], r: minor }
            } else {
                IrCurve::Ellipse { c: [major, 0.0, 0.0], n: [0.0, 1.0, 0.0], x: [1.0, 0.0, 0.0], a: minor, b: high }
            })];
        let vertices = vec![vtx(20, at(u0, v0)), vtx(21, at(u1, v0)), vtx(22, at(u1, v1)), vtx(23, at(u0, v1))];
        let edge = |id, curve, a, b| IrEdge { id, curve: Some(curve), start: Some(a), end: Some(b), fin_curve: None, tol: None };
        let edges = vec![edge(30, 0, 0, 1), edge(31, 1, 1, 2), edge(32, 2, 3, 2), edge(33, 3, 0, 3)];
        // the hole runs clockwise in (u, v): up at u0, along v1, down at u1, back along v0
        let fins = vec![IrFin { edge: 3, forward: true }, IrFin { edge: 2, forward: true }, IrFin { edge: 1, forward: false }, IrFin { edge: 0, forward: false }];
        let faces = vec![IrFace { id: 40, surface: Some(0), same_sense: true, loops: vec![IrLoop { id: 50, fins, vertex: None }], back: false, colour: None, sw_id: None, sw_ids: vec![] }];
        let body = IrBody { id: 70, kind: BodyKind::Sheet, regions: vec![IrRegion { solid: false, shells: vec![IrShell { id: 60, faces }] }], density: None, last_feature: None };
        let geom = if spun { IrSurface::Spun { profile: Some(4), base: [0.0; 3], axis: [0.0, 0.0, 1.0] } } else { IrSurface::Torus { c: [0.0; 3], axis: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0], major, minor } };
        let surfaces = vec![IrSurfaceNode { id: 1, geom, sense_plus: true }];
        let ir = Ir { schema: "test".into(), bodies: vec![body], surfaces, curves, vertices, edges, notes: vec![], import_sheets: true };
        if high != minor {
            assert_eq!(build(&[&ir], &Limits::default()).unwrap_err().code, "unsupported.geometry");
            return;
        }
        let built = build(&[&ir], &Limits::default()).unwrap();
        assert!(built.parts[0].refused.is_empty(), "refused: {:?}", built.parts[0].refused);
        assert!(ck_check::validate_edges(&built.body, 1e-6, ck_check::DEFAULT_TOL_CAP).is_empty());
        let window = minor * (u1 - u0) * (major * (v1 - v0) + minor * (v1.sin() - v0.sin()));
        let expect = 4.0 * PI * PI * major * minor - window;
        let a: f64 = built.body.face_ids().map(|f| ck_topo::mass::face_area(&built.body, f)).sum();
        let expect = expect * 1e6;
        assert!((a - expect).abs() < 1e-4 * expect, "area {a} vs {expect}");
    }

    /// A ball with a cube-shaped void: the ball has no vertex to speak of, so the box of the void's is the larger, and
    /// the outer shell is still the ball.
    #[test]
    fn the_outer_shell_is_the_one_that_holds_the_most() {
        let (r, h) = (0.01, 0.004);
        let p = |k: usize| [if k & 1 == 0 { -h } else { h }, if k & 2 == 0 { -h } else { h }, if k & 4 == 0 { -h } else { h }];
        let vertices: Vec<IrVertex> = (0..8).map(|k| vtx(20 + k as i64, p(k))).collect();
        // the faces of the cube as seen from inside the void's solid: clockwise from outside the cube
        let quads = [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]];
        let mut pairs: Vec<(usize, usize)> = vec![];
        let (mut edges, mut curves, mut surfaces, mut faces) = (vec![], vec![], vec![sn(1, IrSurface::Sphere { c: [0.0; 3], axis: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0], r })], vec![]);
        let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
        let unit = |a: [f64; 3]| {
            let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
            [a[0] / l, a[1] / l, a[2] / l]
        };
        for (k, q) in quads.iter().enumerate() {
            let mut fins = vec![];
            for i in 0..4 {
                let (a, b) = (q[i], q[(i + 1) % 4]);
                let e = pairs.iter().position(|&e| e == (b, a)).unwrap_or_else(|| {
                    pairs.push((a, b));
                    curves.push(cn(100 + curves.len() as i64, IrCurve::Line { o: p(a), d: unit(sub(p(b), p(a))) }));
                    edges.push(IrEdge { id: 200 + edges.len() as i64, curve: Some(curves.len() - 1), start: Some(a), end: Some(b), fin_curve: None, tol: None });
                    pairs.len() - 1
                });
                fins.push(IrFin { edge: e, forward: pairs[e] == (a, b) });
            }
            let (x, y) = (unit(sub(p(q[1]), p(q[0]))), unit(sub(p(q[2]), p(q[0]))));
            let n = unit([x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]]);
            surfaces.push(sn(2 + k as i64, IrSurface::Plane { o: p(q[0]), n, x }));
            faces.push(IrFace { id: 40 + k as i64, surface: Some(1 + k), same_sense: true, loops: vec![IrLoop { id: 60 + k as i64, fins, vertex: None }], back: false, colour: None, sw_id: None, sw_ids: vec![] });
        }
        let ball = IrFace { id: 39, surface: Some(0), same_sense: true, loops: vec![], back: false, colour: None, sw_id: None, sw_ids: vec![] };
        let shells = vec![IrShell { id: 80, faces }, IrShell { id: 81, faces: vec![ball] }];
        let body = IrBody { id: 70, kind: BodyKind::Solid, regions: vec![IrRegion { solid: true, shells }], density: None, last_feature: None };
        let ir = Ir { schema: "test".into(), bodies: vec![body], surfaces, curves, vertices, edges, notes: vec![], import_sheets: false };
        let built = build(&[&ir], &Limits::default()).unwrap();
        assert!(built.parts[0].refused.is_empty(), "refused: {:?}", built.parts[0].refused);
        let want = 4.0 / 3.0 * PI * 1000.0 - 512.0;
        let v = ck_topo::mass::mass_props(&built.body).volume;
        assert!((v - want).abs() < 1e-4 * want, "vol {v} vs {want}");
    }
}
