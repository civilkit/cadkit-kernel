//! The neutral B-rep ([`crate::brep::Body`], millimetres) built into a `ck-topo` body: the part
//! of the reader that is ours (upstream's counterpart feeds an OCCT builder).
//!
//! Surfaces: plane, cylinder, cone, sphere, torus, B-spline (a closed one on its one period), extrusion and
//! revolution of a line, circle, ellipse or B-spline, offset of a B-spline, and the ruled surfaces and arc sweeps
//! between B-splines or helices (thread flanks and roots, as the B-spline surface of the sections' B-splines, exact
//! for them). Curves: line, circle, ellipse, B-spline (a periodic one cut at its seam), helix (as its degree-7
//! B-spline, `Helix::bspline`, within nanometres). A face on any other surface (blend, unknown, a self-intersecting
//! torus) or with an edge on any other curve (interpolated, curve on surface, unknown) is left out
//! and reported; so is a face whose geometry the builder cannot make consistent (its vertices off
//! its surface, loops that cannot be closed over a seam). A body that lost a face is not a closed
//! solid, and the caller says so.
//!
//! The neutral model follows OCCT's conventions and ours are the same: an edge runs along
//! increasing parameter from `vertices[0]` to `vertices[1]`, a coedge uses it forward or
//! reversed, a face's loops keep the face on their left against its material normal, and a
//! reversed face has its natural normal turned round. Periodic faces come without seam edges (as
//! ASM stores them): the seam is inserted here, as the SAT importer does (`ck-io`): a straight
//! line between the two loops that wrap a cylinder or cone, a meridian between the two that wrap
//! a sphere or torus, and for a cap (one wrapping loop) the seam to the pole or apex, which stays
//! implicit.

use crate::brep::{self, BSplineCurve as NCurve, BSplineSurface as NSurface, Body as NBody};
use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::nurbs::bspline::BSplineCurve;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::pcurve::pcurve_of;
use ck_geom::surface::Surface;
use ck_geom::{Vec2, Vec3, frame_from};
use ck_topo::body::{Body, EdgeId, FaceName, LumpId, ShellId, VertexId};
use std::collections::HashMap;
use std::f64::consts::{PI, TAU};

/// A face the builder left out, and why in plain words.
#[derive(Clone, Debug, PartialEq)]
pub struct SkippedFace {
    /// The face's index in the neutral body.
    pub face: usize,
    /// A stable code: `unsupportedSurface`, `unsupportedCurve`, `unknownGeometry`, `offSurface`,
    /// `seam`, `orientation`, `geometry`.
    pub code: &'static str,
    pub message: String,
    /// The kind of surface or curve concerned (`ruled`, `helix curve`, ...), when one is.
    pub what: String,
}

/// What building one neutral body gave.
#[derive(Clone, Debug, Default)]
pub struct Built {
    /// The lumps added to the output body, one per neutral lump.
    pub lumps: Vec<LumpId>,
    pub faces_built: usize,
    pub skipped: Vec<SkippedFace>,
    /// Edges and vertices given a tolerance because they deviate from their faces or curves by
    /// more than the strict tolerance (the file's own geometry is fitted to a looser one).
    pub tolerances_set: usize,
    /// Edges and vertices that deviate by more than the largest tolerance that may be set.
    pub over_tolerance: usize,
    /// Edges split so that a periodic face's two loops could be joined by a seam.
    pub splits: usize,
}

/// The import's geometric tolerance (mm): how far a vertex may lie from its edge's curve or from
/// its face's surface before the face is left out. It is the largest tolerance the validator
/// accepts (`ck_check::DEFAULT_TOL_CAP`): a file's own geometry is fitted to a looser tolerance
/// than the strict one (some of the corpus's edges miss their end vertices by 0.01 to 0.03 mm),
/// and what is within it is recorded as tolerances of the edges and vertices
/// (`ck_heal::tolerant_only`), as for any native import.
const IMPORT_TOL: f64 = ck_check::DEFAULT_TOL_CAP;

fn v3(p: brep::P3) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

/// The body's own transform (`p' = m p + t`): rotation and uniform scale only.
#[derive(Clone, Copy)]
struct Xf {
    m: [[f64; 3]; 3],
    t: Vec3,
    /// Length scale.
    s: f64,
}

impl Xf {
    fn of(t: Option<&brep::Transform>) -> Result<Xf, String> {
        let Some(t) = t else {
            return Ok(Xf::identity());
        };
        let m = t.m;
        let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
        if !(det > 0.0) || !det.is_finite() {
            return Err("the body is reflected by its transform".into());
        }
        let s = det.cbrt();
        for i in 0..3 {
            for j in 0..3 {
                let d: f64 = (0..3).map(|k| m[i][k] * m[j][k]).sum();
                if (d - if i == j { s * s } else { 0.0 }).abs() > 1e-9 * s * s {
                    return Err("the body's transform shears or scales unevenly".into());
                }
            }
        }
        Ok(Xf {
            m,
            t: v3(t.t),
            s,
        })
    }
    fn identity() -> Xf {
        Xf {
            m: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            t: Vec3::ZERO,
            s: 1.0,
        }
    }
    /// A direction (turned and scaled; callers normalise where they need to).
    fn dir(&self, p: brep::P3) -> Vec3 {
        let m = &self.m;
        Vec3::new(
            m[0][0] * p[0] + m[0][1] * p[1] + m[0][2] * p[2],
            m[1][0] * p[0] + m[1][1] * p[1] + m[1][2] * p[2],
            m[2][0] * p[0] + m[2][1] * p[1] + m[2][2] * p[2],
        )
    }
    fn pt(&self, p: brep::P3) -> Vec3 {
        self.dir(p) + self.t
    }
    fn unit(&self, p: brep::P3) -> Vec3 {
        self.dir(p).normalize()
    }
}

/// One coedge of a loop being assembled.
#[derive(Clone)]
struct Ce {
    edge: EdgeId,
    rev: bool,
    /// Coedge leaving a pole or apex: its pcurve is aligned by its end to the loop's start
    /// instead of by its start to the previous end (the pole's `v = const` edge adds nothing).
    pole_jump: bool,
}

struct B<'a> {
    src: &'a NBody,
    xf: Xf,
    out: &'a mut Body,
    verts: HashMap<usize, VertexId>,
    edges: HashMap<usize, EdgeId>,
    /// An edge to split (neutral index and parameter) before the pass is run again.
    split: Vec<(usize, f64)>,
    /// Edges made here whose pcurve is known exactly (a meridian to the pole of a closed B-spline surface).
    pc_override: HashMap<EdgeId, Curve2>,
    /// Faces whose closed B-spline surface is built with its seam moved off them (they crossed it).
    reseam: std::collections::HashSet<usize>,
}

/// Why one face was left out: code, message and the kind of surface or curve concerned.
type Why = (&'static str, String, String);

fn why(code: &'static str, message: impl Into<String>) -> Why {
    (code, message.into(), String::new())
}

/// Builds `src` into `out` (its lumps are added). Faces the builder cannot make are left out
/// and listed; the rest are built.
pub fn build_body(out: &mut Body, src: &NBody, tag: &str) -> Result<Built, String> {
    let xf = Xf::of(src.transform.as_ref())?;
    let mut skip: HashMap<usize, Why> = HashMap::new();
    for (i, f) in src.faces.iter().enumerate() {
        if let Some(w) = pre_check(src, f) {
            skip.insert(i, w);
        }
    }
    // The body as edited by edge splits (a copy, made when the first split is asked for). Edges that run
    // across the seam of a periodic B-spline curve are cut there first.
    let mut edited: Option<NBody> = cut_periodic_edges(src);
    let mut splits = 0usize;
    // Faces built on their surface with its seam moved (`face`): those that crossed the seam as the file has it.
    let mut reseam: std::collections::HashSet<usize> = std::collections::HashSet::new();
    // Faces that fail to build are found on a scratch body and left out of the next pass (an
    // edge or loop made for a face that fails would stay behind, unused); an edge a periodic
    // face needs split is split and the pass run again.
    let mut split_passes = 0usize;
    for _ in 0..(4 + MAX_SPLIT_PASSES) {
        let work = edited.as_ref().unwrap_or(src);
        let mut scratch = Body::new();
        let (failed, mut split) = pass(&mut scratch, work, &xf, &skip, &reseam, tag);
        if !split.is_empty() {
            // one split per edge in a pass (a second one on the same edge is asked for again on the split body)
            let mut seen = std::collections::HashSet::new();
            split.retain(|(e, _)| seen.insert(*e));
            split_passes += 1;
            if splits + split.len() > MAX_SPLITS || split_passes > MAX_SPLIT_PASSES {
                return Err("too many edges need splitting to join the loops of periodic faces".into());
            }
            let w = edited.get_or_insert_with(|| src.clone());
            for (edge, t) in split {
                split_edge(w, edge, t);
                splits += 1;
            }
            continue;
        }
        if !failed.is_empty() {
            for (i, w) in failed {
                // a closed B-spline face that crosses its seam: once more with the seam moved off it
                if w.0 == "seam" && matches!(work.surfaces[work.faces[i].surface], brep::Surface::BSpline(_)) && reseam.insert(i) {
                    continue;
                }
                skip.insert(i, w);
            }
            continue;
        }
        let faces_built = scratch.num_faces();
        // what an import does to a solid read from a native file: edges and vertices that deviate
        // from their faces by more than the strict tolerance record how much
        let report = ck_heal::heal_with(&mut scratch, &ck_heal::tolerant_only());
        let tolerances_set = report
            .fixed
            .iter()
            .filter(|f| f.code == "EDGE_TOLERANCE" || f.code == "VERTEX_TOLERANCE")
            .count();
        let over_tolerance = report
            .remaining
            .iter()
            .filter(|i| i.code.ends_with("TOLERANCE_EXCEEDED") || i.code == "EDGE_OFF_SURFACE" || i.code == "VERTEX_OFF_CURVE")
            .count();
        let lumps = out.append(&scratch);
        let mut skipped: Vec<SkippedFace> = skip
            .into_iter()
            .map(|(face, (code, message, what))| SkippedFace {
                face,
                code,
                message,
                what,
            })
            .collect();
        skipped.sort_by_key(|s| s.face);
        return Ok(Built {
            lumps,
            faces_built,
            skipped,
            tolerances_set,
            over_tolerance,
            splits,
        });
    }
    Err("the faces of the body could not be built consistently".into())
}

/// The edges of `src` that run across the seam of a periodic B-spline curve, cut at the seam (each part inside
/// the curve's domain); other edges on such a curve are moved into the domain. `None` when nothing changes.
fn cut_periodic_edges(src: &NBody) -> Option<NBody> {
    let periodic = |e: &brep::Edge| match &src.curves[e.curve] {
        brep::Curve::BSpline(b) if b.periodic && b.is_valid() => Some((b.knots[0], *b.knots.last().unwrap())),
        _ => None,
    };
    let needs = src.edges.iter().any(|e| periodic(e).is_some_and(|(a, z)| e.t[0] < a - 1e-9 || e.t[1] > z + 1e-9));
    if !needs {
        return None;
    }
    let mut w = src.clone();
    for ei in 0..src.edges.len() {
        let e = src.edges[ei].clone();
        let Some((a, z)) = periodic(&e) else { continue };
        let period = z - a;
        if !(period > 0.0) || !(e.t[0] < a - 1e-9 || e.t[1] > z + 1e-9) {
            continue;
        }
        // into the domain: the start in [a, z)
        let k = ((e.t[0] - a) / period).floor();
        let (mut t0, mut t1) = (e.t[0] - k * period, e.t[1] - k * period);
        if t0 >= z - 1e-9 {
            t0 -= period;
            t1 -= period;
            t0 = t0.max(a);
        }
        if t1 <= z + 1e-9 {
            w.edges[ei].t = [t0, t1];
            continue;
        }
        if t1 - t0 > period + 1e-9 {
            continue; // more than a turn: left to the builder's refusal
        }
        // cut at the seam: this edge keeps [t0, z], a new one takes [a, t1 - period]
        let p = w.curves[e.curve].eval(a);
        let vtol = w.vertices[e.vertices[0]].tolerance.max(w.vertices[e.vertices[1]].tolerance);
        let vnew = w.vertices.len();
        w.vertices.push(brep::Vertex { point: p, tolerance: vtol });
        let ej = w.edges.len();
        w.edges.push(brep::Edge { curve: e.curve, t: [a, t1 - period], vertices: [vnew, e.vertices[1]], tolerance: e.tolerance });
        w.edges[ei].t = [t0, z];
        w.edges[ei].vertices[1] = vnew;
        for f in &mut w.faces {
            for lp in &mut f.loops {
                let mut out = Vec::with_capacity(lp.len() + 1);
                for c in lp.drain(..) {
                    if c.edge != ei {
                        out.push(c);
                    } else if c.forward {
                        out.push(brep::Coedge { edge: ei, forward: true });
                        out.push(brep::Coedge { edge: ej, forward: true });
                    } else {
                        out.push(brep::Coedge { edge: ej, forward: false });
                        out.push(brep::Coedge { edge: ei, forward: false });
                    }
                }
                *lp = out;
            }
        }
    }
    Some(w)
}

/// The most edges split in one body, and the most passes that split edges (each pass splits every edge its faces ask
/// for, one split per edge: a body of 763 faces with many cylinders needed more than 64 splits one per pass).
const MAX_SPLITS: usize = 1024;
const MAX_SPLIT_PASSES: usize = 64;

/// Splits edge `ei` of the neutral body at its parameter `t`: the edge keeps the part before,
/// a new edge takes the part after, and every loop that uses it runs through both.
fn split_edge(src: &mut NBody, ei: usize, t: f64) {
    let e = src.edges[ei].clone();
    let p = src.curves[e.curve].eval(t);
    let vtol = src.vertices[e.vertices[0]]
        .tolerance
        .max(src.vertices[e.vertices[1]].tolerance);
    let vnew = src.vertices.len();
    src.vertices.push(brep::Vertex {
        point: p,
        tolerance: vtol,
    });
    let ej = src.edges.len();
    src.edges.push(brep::Edge {
        curve: e.curve,
        t: [t, e.t[1]],
        vertices: [vnew, e.vertices[1]],
        tolerance: e.tolerance,
    });
    src.edges[ei].t[1] = t;
    src.edges[ei].vertices[1] = vnew;
    for f in &mut src.faces {
        for lp in &mut f.loops {
            let mut out = Vec::with_capacity(lp.len() + 1);
            for c in lp.drain(..) {
                if c.edge != ei {
                    out.push(c);
                } else if c.forward {
                    out.push(brep::Coedge { edge: ei, forward: true });
                    out.push(brep::Coedge { edge: ej, forward: true });
                } else {
                    out.push(brep::Coedge { edge: ej, forward: false });
                    out.push(brep::Coedge { edge: ei, forward: false });
                }
            }
            *lp = out;
        }
    }
}

/// The profile of an extrusion or revolution: a curve we make (line, circle, ellipse, B-spline).
fn profile_check(c: &brep::Curve) -> Option<Why> {
    match c {
        brep::Curve::Line { .. } | brep::Curve::Ellipse { .. } | brep::Curve::BSpline(_) => None,
        other => Some((
            "unsupportedSurface",
            format!("its surface is swept from a {} curve, which is not imported", other.kind()),
            format!("swept {} curve", other.kind()),
        )),
    }
}

/// A face the builder cannot make at all, judged before any building.
fn pre_check(src: &NBody, f: &brep::Face) -> Option<Why> {
    match &src.surfaces[f.surface] {
        brep::Surface::Unknown(m) => {
            return Some(why(
                "unknownGeometry",
                format!("its surface could not be read ({m})"),
            ));
        }
        brep::Surface::Plane { .. }
        | brep::Surface::Cone { .. }
        | brep::Surface::Sphere { .. }
        | brep::Surface::Torus { .. }
        | brep::Surface::BSpline(_) => {}
        brep::Surface::Extrusion { curve, .. } | brep::Surface::Revolution { curve, .. } => {
            if let Some(w) = profile_check(curve) {
                return Some(w);
            }
        }
        brep::Surface::Offset { basis, .. } if matches!(**basis, brep::Surface::BSpline(_)) => {}
        // thread flanks and roots: B-spline surfaces of their helices' B-splines (`sections_surface`)
        brep::Surface::Ruled { from, to } if has_ncurve(from) && has_ncurve(to) => {}
        brep::Surface::ArcSweep { sections, .. } if sections.iter().all(has_ncurve) => {}
        other => {
            return Some((
                "unsupportedSurface",
                format!(
                    "its surface is a {}, which is not imported (plane, cylinder, cone, sphere, torus and B-spline surfaces are)",
                    other.kind()
                ),
                other.kind().to_string(),
            ));
        }
    }
    for lp in &f.loops {
        for c in lp {
            let e = &src.edges[c.edge];
            match &src.curves[e.curve] {
                brep::Curve::Line { .. } | brep::Curve::Ellipse { .. } | brep::Curve::BSpline(_) | brep::Curve::Helix(_) => {}
                brep::Curve::Unknown(m) => {
                    return Some(why(
                        "unknownGeometry",
                        format!("an edge's curve could not be read ({m})"),
                    ));
                }
                other => {
                    return Some((
                        "unsupportedCurve",
                        format!(
                            "an edge is a {} curve, which is not imported (line, circle, ellipse and B-spline curves are)",
                            other.kind()
                        ),
                        format!("{} curve", other.kind()),
                    ));
                }
            }
        }
    }
    None
}

/// One building pass over the faces not in `skip`; the faces that failed.
fn pass(
    out: &mut Body,
    src: &NBody,
    xf: &Xf,
    skip: &HashMap<usize, Why>,
    reseam: &std::collections::HashSet<usize>,
    tag: &str,
) -> (Vec<(usize, Why)>, Vec<(usize, f64)>) {
    let mut b = B {
        src,
        xf: *xf,
        out,
        verts: HashMap::new(),
        edges: HashMap::new(),
        split: Vec::new(),
        pc_override: HashMap::new(),
        reseam: reseam.clone(),
    };
    let mut failed = Vec::new();
    for lump in &src.lumps {
        let l = b.out.add_lump();
        for shell in &lump.shells {
            let sh = b.out.add_shell(l);
            for &fi in &shell.faces {
                if skip.contains_key(&fi) {
                    continue;
                }
                let asked = b.split.len();
                if let Err(w) = b.face(sh, fi, tag) {
                    // a face that asked for an edge split is built again on the split body
                    if b.split.len() == asked {
                        failed.push((fi, w));
                    }
                }
            }
        }
    }
    let split = std::mem::take(&mut b.split);
    (failed, split)
}

fn bspline_curve(c: &NCurve, xf: &Xf) -> Result<BSplineCurve, String> {
    if !c.is_valid() {
        return Err("a B-spline curve's knots and poles do not fit".into());
    }
    let mut ks = Vec::new();
    for (k, m) in c.knots.iter().zip(&c.mults) {
        ks.extend(std::iter::repeat_n(*k, *m));
    }
    let poles: Vec<Vec3> = c.poles.iter().map(|p| xf.pt(*p)).collect();
    match &c.weights {
        Some(w) => BSplineCurve::new_rational(c.degree, ks, poles, w.clone()),
        None => BSplineCurve::new(c.degree, ks, poles),
    }
}

fn bspline_surface(s: &NSurface, xf: &Xf) -> Result<BSplineSurface, String> {
    if !s.is_valid() {
        return Err("a B-spline surface's knots and poles do not fit".into());
    }
    let flat = |k: &[f64], m: &[usize]| {
        let mut ks = Vec::new();
        for (k, m) in k.iter().zip(m) {
            ks.extend(std::iter::repeat_n(*k, *m));
        }
        ks
    };
    BSplineSurface::new(
        s.u_degree,
        s.v_degree,
        flat(&s.u_knots, &s.u_mults),
        flat(&s.v_knots, &s.v_mults),
        s.nu,
        s.nv,
        s.poles.iter().map(|p| xf.pt(*p)).collect(),
        s.weights.clone(),
    )
}

/// A self-intersecting torus as the builder makes it (the revolution of its tube's circle, see `surface`): its frame
/// (origin on the axis, z the axis), major and minor radius, so that its faces get the seams of a torus.
fn spindle_torus(s: &Surface) -> Option<(ck_geom::Frame, f64, f64)> {
    let Surface::Revolution { profile, axis_o, axis } = s else { return None };
    let Curve::Circle { frame: cf, r } = &**profile else { return None };
    let d = cf.o - *axis_o;
    let foot = *axis_o + *axis * d.dot(*axis);
    let radial = cf.o - foot;
    // the circle must lie in a plane through the axis, with its centre off it
    if radial.len() < 1e-9 || cf.z.dot(*axis).abs() > 1e-9 || cf.z.dot(radial.normalize()).abs() > 1e-9 {
        return None;
    }
    Some((frame_from(foot, *axis, radial.normalize()), radial.len(), *r))
}

fn has_ncurve(c: &brep::Curve) -> bool {
    matches!(c, brep::Curve::BSpline(_) | brep::Curve::Helix(_))
}

/// The same surface with its u seam at `us` (inside the domain): the part from `us` to the end, then the part from the
/// start to `us` moved on by the period, joined where the old seam was (C0 there). Exact. `None` when the surface is not
/// closed in u (its first and last rows of poles differ) or `us` is not inside.
fn reseam_u(s: &BSplineSurface, us: f64) -> Option<BSplineSurface> {
    let p = s.deg_u;
    let k0 = &s.knots_u;
    let (a, b) = (k0[p], k0[k0.len() - 1 - p]);
    let span = b - a;
    if !(us > a + 1e-9 * span && us < b - 1e-9 * span) {
        return None;
    }
    let nv = s.nv;
    let scale = s.ctrl.iter().fold(0.0f64, |m, c| m.max(c.x.abs()).max(c.y.abs()).max(c.z.abs())).max(1.0);
    let closed = (0..nv).all(|j| s.cp(0, j).dist(s.cp(s.nu - 1, j)) <= 1e-9 * scale && (s.weight(0, j) - s.weight(s.nu - 1, j)).abs() <= 1e-12);
    if !closed {
        return None;
    }
    let have = k0.iter().filter(|k| (**k - us).abs() <= 1e-12 * span).count();
    let t = if have < p { s.insert_knot_u(us, p - have) } else { s.clone() };
    let kt = &t.knots_u;
    let nu = t.nu;
    let j = kt.iter().position(|k| (*k - us).abs() <= 1e-12 * span)?;
    if j < p + 1 || j + p > nu {
        return None;
    }
    let k = j - 1;
    let rows: Vec<usize> = (k..nu).chain(1..=k).collect();
    let mut knots = vec![us; p + 1];
    knots.extend_from_slice(&kt[j + p..nu]);
    knots.extend(std::iter::repeat_n(b, p));
    knots.extend(kt[p + 1..j].iter().map(|x| x + span));
    knots.extend(std::iter::repeat_n(us + span, p + 1));
    let ctrl: Vec<Vec3> = rows.iter().flat_map(|&i| (0..nv).map(move |jj| (i, jj))).map(|(i, jj)| t.cp(i, jj)).collect();
    let weights = t.weights.as_ref().map(|_| rows.iter().flat_map(|&i| (0..nv).map(move |jj| (i, jj))).map(|(i, jj)| t.weight(i, jj)).collect());
    BSplineSurface::new(p, t.deg_v, knots, t.knots_v.clone(), rows.len(), nv, ctrl, weights).ok()
}

/// Where to put the seam of a closed parameter so that the values `us` (a face's boundary, in `[a, a + period)`) do
/// not cross it: the middle of the widest gap between them; `None` when they already do not cross the seam (the widest
/// gap is the one over the seam) or leave no gap (the face wraps round).
fn seam_for(mut us: Vec<f64>, a: f64, period: f64) -> Option<f64> {
    if us.len() < 2 {
        return None;
    }
    us.iter_mut().for_each(|u| *u = a + (*u - a).rem_euclid(period));
    us.sort_by(f64::total_cmp);
    let wrap = us[0] + period - us[us.len() - 1];
    let (gap, at) = us.windows(2).map(|w| (w[1] - w[0], 0.5 * (w[0] + w[1]))).fold((0.0, a), |m, x| if x.0 > m.0 { x } else { m });
    (gap > wrap && gap > 1e-3 * period).then_some(at)
}

/// A curve as a neutral B-spline: a B-spline itself, a helix as [`brep::Helix::bspline`] (its own spans).
fn as_ncurve(c: &brep::Curve) -> Option<NCurve> {
    match c {
        brep::Curve::BSpline(b) => Some(b.clone()),
        brep::Curve::Helix(h) => Some(h.bspline(h.spans)),
        _ => None,
    }
}

/// The B-spline surface whose u rows are the poles of `curves` (one row per curve, along v), of degree `deg_u` over the
/// flat knots `knots_u`, rational with `weights_u` (one per curve) when given. The curves must share their degree, knots and
/// pole count, as the helices of one thread surface do (they are made with the same range and spans): then the surface is
/// exactly the ruled surface or the arc sweep between them.
fn sections_surface(curves: &[NCurve], deg_u: usize, knots_u: &[f64], weights_u: Option<&[f64]>, xf: &Xf) -> Result<BSplineSurface, String> {
    let first = &curves[0];
    if !first.is_valid() {
        return Err("a section's knots and poles do not fit".into());
    }
    let tol = 1e-9 * (1.0 + first.knots.iter().fold(0.0f64, |m, k| m.max(k.abs())));
    for c in &curves[1..] {
        if !c.is_valid()
            || c.degree != first.degree
            || c.mults != first.mults
            || c.poles.len() != first.poles.len()
            || c.knots.iter().zip(&first.knots).any(|(a, b)| (a - b).abs() > tol)
        {
            return Err("the sections of a ruled or swept surface do not share their knots".into());
        }
    }
    let mut kv = Vec::new();
    for (k, m) in first.knots.iter().zip(&first.mults) {
        kv.extend(std::iter::repeat_n(*k, *m));
    }
    let (nu, nv) = (curves.len(), first.poles.len());
    let rational = weights_u.is_some() || curves.iter().any(|c| c.weights.is_some());
    let mut ctrl = Vec::with_capacity(nu * nv);
    let mut w = Vec::with_capacity(nu * nv);
    for (i, c) in curves.iter().enumerate() {
        let wu = weights_u.map_or(1.0, |ws| ws[i]);
        for j in 0..nv {
            ctrl.push(xf.pt(c.poles[j]));
            w.push(wu * c.weights.as_ref().map_or(1.0, |ws| ws[j]));
        }
    }
    BSplineSurface::new(deg_u, first.degree, knots_u.to_vec(), kv, nu, nv, ctrl, rational.then_some(w))
}

impl B<'_> {
    fn vertex(&mut self, vi: usize) -> VertexId {
        if let Some(v) = self.verts.get(&vi) {
            return *v;
        }
        let p = self.xf.pt(self.src.vertices[vi].point);
        let id = self.out.add_vertex(p);
        self.verts.insert(vi, id);
        id
    }

    fn vpos(&self, v: VertexId) -> Vec3 {
        self.out.vertices[v.idx()].p
    }

    /// The curve of an edge in our terms, and the factor from the neutral parameter to ours.
    fn curve(&self, c: &brep::Curve) -> Result<(Curve, f64), Why> {
        let xf = &self.xf;
        match c {
            brep::Curve::Line { origin, dir } => {
                let d = xf.dir(*dir);
                let l = d.len();
                if l < 1e-12 {
                    return Err(why("geometry", "a line edge has no direction"));
                }
                // our lines are parameterised by arc length
                Ok((Curve::line(xf.pt(*origin), d), xf.s))
            }
            brep::Curve::Ellipse {
                center,
                normal,
                major_dir,
                major,
                minor,
            } => {
                let (n, m) = (xf.unit(*normal), xf.unit(*major_dir));
                let (a, b) = (major * xf.s, minor * xf.s);
                if !(a > 1e-12) || !(b > 1e-12) || n.len() < 0.5 {
                    return Err(why("geometry", "a circular or elliptic edge is degenerate"));
                }
                let c = xf.pt(*center);
                if (a - b).abs() <= 1e-12 * a {
                    Ok((Curve::circle_x(c, n, m, a), 1.0))
                } else {
                    Ok((Curve::ellipse(c, n, m, a, b), 1.0))
                }
            }
            brep::Curve::BSpline(b) => bspline_curve(b, xf)
                .map(|c| (Curve::BSpline(c), 1.0))
                .map_err(|e| why("geometry", e)),
            // a helix as its B-spline (degree 7, within nanometres of it, `Helix::bspline`), whose parameter is the helix's angle
            brep::Curve::Helix(_) => bspline_curve(&as_ncurve(c).expect("a helix has a B-spline"), xf)
                .map(|c| (Curve::BSpline(c), 1.0))
                .map_err(|e| why("geometry", e)),
            _ => Err(why("unsupportedCurve", "an edge's curve is not imported")),
        }
    }

    fn edge(&mut self, ei: usize) -> Result<EdgeId, Why> {
        if let Some(e) = self.edges.get(&ei) {
            return Ok(*e);
        }
        let ne = &self.src.edges[ei];
        let (curve, k) = self.curve(&self.src.curves[ne.curve])?;
        let (t0, t1) = (ne.t[0] * k, ne.t[1] * k);
        if !(t1 - t0 > 1e-12) {
            return Err(why("geometry", "an edge has no length"));
        }
        if let Curve::BSpline(b) = &curve {
            let (a, z) = b.domain();
            let slack = 1e-9 * (1.0 + (z - a).abs());
            if t0 < a - slack || t1 > z + slack {
                return Err(why(
                    "seam",
                    "an edge runs across the seam of a periodic B-spline curve, which is not imported",
                ));
            }
        }
        let (v0, v1) = (self.vertex(ne.vertices[0]), self.vertex(ne.vertices[1]));
        let (p0, p1) = (self.vpos(v0), self.vpos(v1));
        let d = curve.eval(t0).dist(p0).max(curve.eval(t1).dist(p1));
        if d > IMPORT_TOL {
            return Err(why(
                "geometry",
                format!("an edge misses its end vertices by {d:.2e} mm"),
            ));
        }
        let id = self.out.add_edge(curve, t0, t1, v0, v1);
        self.edges.insert(ei, id);
        Ok(id)
    }

    fn surface(&self, s: &brep::Surface) -> Result<Surface, Why> {
        let xf = &self.xf;
        let bad = |m: &str| why("geometry", m.to_string());
        match s {
            brep::Surface::Plane {
                origin,
                normal,
                u_dir,
            } => {
                let n = xf.unit(*normal);
                if n.len() < 0.5 {
                    return Err(bad("a plane has no normal"));
                }
                Ok(Surface::Plane {
                    frame: frame_from(xf.pt(*origin), n, xf.unit(*u_dir)),
                })
            }
            brep::Surface::Cone {
                origin,
                axis,
                ref_dir,
                radius,
                half_angle,
            } => {
                let r = radius * xf.s;
                let frame = frame_from(xf.pt(*origin), xf.unit(*axis), xf.unit(*ref_dir));
                if *half_angle == 0.0 {
                    if !(r > 1e-12) {
                        return Err(bad("a cylinder has no radius"));
                    }
                    Ok(Surface::Cylinder { frame, r })
                } else {
                    if r < 0.0 {
                        return Err(bad("a cone has a negative radius"));
                    }
                    Ok(Surface::Cone {
                        frame,
                        r,
                        semi_angle: *half_angle,
                    })
                }
            }
            brep::Surface::Sphere {
                center,
                axis,
                ref_dir,
                radius,
            } => {
                let r = radius * xf.s;
                if !(r > 1e-12) {
                    return Err(bad("a sphere has no radius"));
                }
                Ok(Surface::Sphere {
                    frame: frame_from(xf.pt(*center), xf.unit(*axis), xf.unit(*ref_dir)),
                    r,
                })
            }
            brep::Surface::Torus {
                center,
                axis,
                ref_dir,
                major,
                minor,
            } => {
                let (major, minor) = (major * xf.s, minor * xf.s);
                if !(major > 0.0) || !(minor > 1e-12) {
                    return Err(bad("a torus has no radius"));
                }
                if minor >= major {
                    // A self-intersecting (spindle) torus: the kernel's torus is a ring torus, so the same surface is made as
                    // the revolution of its tube's circle about the axis, exactly; its natural normal is turned to the
                    // torus's (outward from the tube) by the circle's sense.
                    let (c, a, r) = (xf.pt(*center), xf.unit(*axis), xf.unit(*ref_dir));
                    if a.len() < 0.5 || r.len() < 0.5 {
                        return Err(bad("a torus has no axis"));
                    }
                    let tube = c + r * major;
                    let make = |n: Vec3| Surface::Revolution { profile: Box::new(Curve::circle_x(tube, n, r, minor)), axis_o: c, axis: a };
                    let s = make(a.cross(r));
                    // at v = 0 the point is on the outer side of the tube (radial direction `r` rotated by u)
                    let p = s.eval(0.3, 0.0);
                    let radial = (p - c) - a * (p - c).dot(a);
                    let outward = (p - c) - radial.normalize() * major;
                    return Ok(if s.normal(0.3, 0.0).dot(outward) < 0.0 { make(r.cross(a)) } else { s });
                }
                Ok(Surface::Torus {
                    frame: frame_from(xf.pt(*center), xf.unit(*axis), xf.unit(*ref_dir)),
                    major,
                    minor,
                })
            }
            brep::Surface::BSpline(b) => {
                // a closed free-form surface is built on its one period; a face that crosses or wraps
                // its seam is found in `face` (its loops do not close in the parameters) and left out
                bspline_surface(b, xf)
                    .map(|s| Surface::BSpline(Box::new(s)))
                    .map_err(|e| why("geometry", e))
            }
            // C(u) + v dir (OCCT's `Geom_SurfaceOfLinearExtrusion`, natural normal C' x dir)
            brep::Surface::Extrusion { curve, dir } => {
                let (profile, _) = self.curve(curve)?;
                let d = xf.unit(*dir);
                if d.len() < 0.5 {
                    return Err(bad("an extrusion has no direction"));
                }
                Ok(Surface::Extrusion {
                    profile: Box::new(profile),
                    dir: d,
                })
            }
            // the profile swept about the axis (u the angle, v the profile's parameter)
            brep::Surface::Revolution { curve, origin, axis } => {
                let (profile, _) = self.curve(curve)?;
                let a = xf.unit(*axis);
                if a.len() < 0.5 {
                    return Err(bad("a surface of revolution has no axis"));
                }
                Ok(Surface::Revolution {
                    profile: Box::new(profile),
                    axis_o: xf.pt(*origin),
                    axis: a,
                })
            }
            brep::Surface::Ruled { from, to } => {
                // S(u, v) = (1 - u) from(v) + u to(v): degree 1 in u
                let curves = [from, to].map(as_ncurve);
                let [Some(a), Some(b)] = curves else {
                    return Err(why("unsupportedSurface", "its surface is a ruled surface between curves that are not B-splines or helices"));
                };
                sections_surface(&[a, b], 1, &[0.0, 0.0, 1.0, 1.0], None, xf)
                    .map(|s| Surface::BSpline(Box::new(s)))
                    .map_err(|e| why("geometry", e))
            }
            brep::Surface::ArcSweep { sections, weights } => {
                // the rational quadratic arcs through the sections' points, one arc per two sections (u in [0, 1])
                let n = sections.len();
                if n < 3 || n % 2 == 0 || weights.len() != n {
                    return Err(why("geometry", "an arc sweep whose sections do not make arcs"));
                }
                let arcs = (n - 1) / 2;
                let mut ku = vec![0.0; 3];
                for k in 1..arcs {
                    let t = k as f64 / arcs as f64;
                    ku.extend([t, t]);
                }
                ku.extend([1.0; 3]);
                let Some(cs) = sections.iter().map(as_ncurve).collect::<Option<Vec<_>>>() else {
                    return Err(why("unsupportedSurface", "its surface is an arc sweep of curves that are not B-splines or helices"));
                };
                sections_surface(&cs, 2, &ku, Some(weights), xf)
                    .map(|s| Surface::BSpline(Box::new(s)))
                    .map_err(|e| why("geometry", e))
            }
            brep::Surface::Offset { basis, distance } => {
                let base = self.surface(basis)?;
                Ok(Surface::Offset {
                    base: Box::new(base),
                    dist: distance * xf.s,
                })
            }
            _ => Err(why("unsupportedSurface", "its surface is not imported")),
        }
    }

    fn face(&mut self, shell: ShellId, fi: usize, tag: &str) -> Result<(), Why> {
        let nf = &self.src.faces[fi];
        let surface = self.surface(&self.src.surfaces[nf.surface])?;
        let sense = !nf.reversed;

        let mut loops: Vec<Vec<Ce>> = vec![];
        let mut pts: Vec<Vec3> = vec![];
        for lp in &nf.loops {
            let mut ring = vec![];
            for c in lp {
                let id = self.edge(c.edge)?;
                ring.push(Ce {
                    edge: id,
                    rev: !c.forward,
                    pole_jump: false,
                });
                let e = &self.out.edges[id.idx()];
                pts.push(self.out.vertices[e.v0.idx()].p);
                pts.push(self.out.vertices[e.v1.idx()].p);
            }
            if ring.is_empty() {
                return Err(why("geometry", "a face has an empty boundary"));
            }
            loops.push(ring);
        }
        let point_loops: Vec<VertexId> = nf.point_loops.iter().map(|&v| self.vertex(v)).collect();
        for p in &pts {
            let d = surface.distance(*p);
            if d > IMPORT_TOL {
                return Err(why(
                    "offSurface",
                    format!(
                        "a vertex of its boundary lies {d:.2e} mm off its {} surface",
                        surface.kind()
                    ),
                ));
            }
        }
        if loops.is_empty() && !matches!(surface, Surface::Sphere { .. } | Surface::Torus { .. }) {
            return Err(why("geometry", "a face has no boundary on a surface that is not closed"));
        }
        if loops.is_empty() {
            // a whole sphere or torus: no edge in the file, its seams are made as a primitive's
            return self.whole_face(shell, &surface, sense, tag, fi);
        }

        // a closed B-spline surface whose face crosses its seam: the same surface with the seam moved off the face
        let mut surface = surface;
        if self.reseam.contains(&fi)
            && let (Surface::BSpline(bs), brep::Surface::BSpline(src)) = (&surface, &self.src.surfaces[nf.surface])
        {
            let mut moved = (**bs).clone();
            for (dir, closed) in [(0, src.u_periodic || src.u_closed), (1, src.v_periodic || src.v_closed)] {
                if !closed {
                    continue;
                }
                let t = if dir == 0 { moved.clone() } else { moved.transposed() };
                let p = t.deg_u;
                let (a, b) = (t.knots_u[p], t.knots_u[t.knots_u.len() - 1 - p]);
                let mut us = Vec::new();
                for ring in &loops {
                    for ce in ring {
                        for q in self.ce_points(ce, 8) {
                            let (u, v) = moved.closest_param(q);
                            us.push(if dir == 0 { u } else { v });
                        }
                    }
                }
                if let Some(at) = seam_for(us, a, b - a)
                    && let Some(r) = reseam_u(&t, at)
                {
                    moved = if dir == 0 { r } else { r.transposed() };
                }
            }
            if moved != **bs {
                surface = Surface::BSpline(Box::new(moved));
            }
        }
        let loops = match self.bspline_pole_cap(&surface, &self.src.surfaces[nf.surface], &point_loops, &loops) {
            Some(l) => l,
            None => self.seam_wrapping(&surface, sense, loops, &point_loops)?,
        };
        let loops = self.order_planar(&surface, sense, loops)?;

        let (mut pu, mut pv) = surface.periods();
        let closed_bs = match &self.src.surfaces[nf.surface] {
            brep::Surface::BSpline(b) if b.u_periodic || b.v_periodic || b.u_closed || b.v_closed => Some((b.u_periodic || b.u_closed, b.v_periodic || b.v_closed)),
            _ => None,
        };
        let mut seam_gap: Option<f64> = None;
        let ((mut du0, mut du1), (mut dv0, mut dv1)) = surface.domain();
        let (ext_u, ext_v) = ((du1 - du0).abs(), (dv1 - dv0).abs());
        // a closed B-spline surface wraps in its closed direction as a periodic one does: the coedges of a
        // loop are placed one after the other (a seam of the file is a coedge at the start or the end of the domain)
        if let Some((cu, cv)) = closed_bs {
            if cu {
                pu = Some(ext_u);
            }
            if cv {
                pv = Some(ext_v);
            }
        }
        let mut rings: Vec<Vec<(Ce, Option<Curve2>, f64, f64)>> = Vec::with_capacity(loops.len());
        for ring in loops {
            // the coedges' parameter curves, each placed where the one before it ends (a periodic or closed
            // surface: shifted by whole periods)
            let mut prev_end: Option<Vec2> = None;
            let mut loop_start: Option<Vec2> = None;
            let mut placed: Vec<(Ce, Option<Curve2>, f64, f64)> = Vec::with_capacity(ring.len());
            for ce in ring {
                let e = &self.out.edges[ce.edge.idx()];
                let (t0, t1, curve) = (e.t0, e.t1, e.curve.clone());
                let mut pc = match self.out_pc(ce.edge) {
                    Some(c) => Some(c),
                    None => pcurve_of(&surface, &curve, t0, t1, 1e-6).ok(),
                };
                let (ts, te) = if ce.rev { (t1, t0) } else { (t0, t1) };
                if let Some(c) = pc.as_mut() {
                    if ce.pole_jump {
                        if let Some(ls) = loop_start {
                            let s = c.eval(te);
                            let du = pu.map_or(0.0, |p| ((ls.x - s.x) / p).round() * p);
                            let dv = pv.map_or(0.0, |p| ((ls.y - s.y) / p).round() * p);
                            if du != 0.0 || dv != 0.0 {
                                *c = shift_pc(c, du, dv);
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
                    if loop_start.is_none() {
                        loop_start = Some(c.eval(ts));
                    }
                    prev_end = Some(c.eval(te));
                }
                placed.push((ce, pc, ts, te));
            }
            // a closed B-spline surface has one period of domain: a loop placed a whole period beside it (its first
            // coedge runs along the closing isoline, which is at both ends) is moved into it as a whole
            if let Some((cu, cv)) = closed_bs {
                let slack = 1e-6;
                let ends: Vec<Vec2> = placed.iter().filter_map(|(_, pc, ts, te)| pc.as_ref().map(|c| [c.eval(*ts), c.eval(*te)])).flatten().collect();
                let fit = |vals: Vec<f64>, lo: f64, hi: f64, per: f64| -> f64 {
                    let (mn, mx) = vals.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |m, &x| (m.0.min(x), m.1.max(x)));
                    if !(mn.is_finite() && mx.is_finite() && per > 0.0) {
                        return 0.0;
                    }
                    let k = ((lo - mn) / per).round();
                    let sh = k * per;
                    if k != 0.0 && mn + sh >= lo - slack * per && mx + sh <= hi + slack * per { sh } else { 0.0 }
                };
                let du = if cu { fit(ends.iter().map(|q| q.x).collect(), du0.min(du1), du0.max(du1), ext_u) } else { 0.0 };
                let dv = if cv { fit(ends.iter().map(|q| q.y).collect(), dv0.min(dv1), dv0.max(dv1), ext_v) } else { 0.0 };
                if du != 0.0 || dv != 0.0 {
                    for (_, pc, _, _) in placed.iter_mut() {
                        if let Some(c) = pc.as_mut() {
                            *c = shift_pc(c, du, dv);
                        }
                    }
                }
            }
            rings.push(placed);
        }
        // a face of a closed B-spline surface whose loop runs exactly one period (a whole turn, with the file's own
        // seam edges) but not from the surface's seam: the surface's seam is moved to where the loop starts (exact,
        // `reseam_u`) and the loops shifted by whole periods into the new domain
        if let Some((cu, cv)) = closed_bs {
            let slack = 1e-4;
            let ends = |r: &Vec<(Ce, Option<Curve2>, f64, f64)>, d: usize| -> Vec<f64> {
                r.iter().filter_map(|(_, pc, ts, te)| pc.as_ref().map(|c| [c.eval(*ts), c.eval(*te)])).flatten().map(|q| if d == 0 { q.x } else { q.y }).collect()
            };
            let range = |v: &[f64]| v.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |m, &x| (m.0.min(x), m.1.max(x)));
            for (d, closed) in [(0usize, cu), (1, cv)] {
                let (lo, hi) = if d == 0 { ((du0.min(du1)), du0.max(du1)) } else { (dv0.min(dv1), dv0.max(dv1)) };
                let per = hi - lo;
                if !closed || !(per > 0.0) {
                    continue;
                }
                let out_of_domain = rings.iter().any(|r| {
                    let (mn, mx) = range(&ends(r, d));
                    mn < lo - slack * per || mx > hi + slack * per
                });
                // the loop that spans the whole period gives the new seam
                let whole = rings.iter().map(|r| range(&ends(r, d))).find(|(mn, mx)| ((mx - mn) - per).abs() <= slack * per);
                let (Some((start, _)), true) = (whole, out_of_domain) else { continue };
                let us = lo + (start - lo).rem_euclid(per);
                if us - lo <= slack * per || hi - us <= slack * per {
                    continue;
                }
                let Surface::BSpline(bs) = &surface else { continue };
                let t = if d == 0 { (**bs).clone() } else { bs.transposed() };
                let Some(r) = reseam_u(&t, us) else { continue };
                surface = Surface::BSpline(Box::new(if d == 0 { r } else { r.transposed() }));
                let (nlo, nhi) = (us, us + per);
                for r in rings.iter_mut() {
                    let (mn, _) = range(&ends(r, d));
                    let k = ((nlo - mn) / per).round();
                    if k != 0.0 {
                        for (_, pc, _, _) in r.iter_mut() {
                            if let Some(c) = pc.as_mut() {
                                *c = if d == 0 { shift_pc(c, k * per, 0.0) } else { shift_pc(c, 0.0, k * per) };
                            }
                        }
                    }
                }
                if d == 0 {
                    (du0, du1) = (nlo, nhi);
                } else {
                    (dv0, dv1) = (nlo, nhi);
                }
            }
        }
        // (a jump along a collapsed boundary of the surface, a pole of a revolved B-spline, is no gap: the straight
        // uv segment between the ends is one point in space)
        let pole_scale = 1.0 + surface.eval(du0, dv0).len();
        let gap = |a: Vec2, b: Vec2| {
            let g = ((a.x - b.x).abs() / ext_u.max(1e-12)).max((a.y - b.y).abs() / ext_v.max(1e-12));
            if g <= 1e-2 {
                return g;
            }
            let p0 = surface.eval(a.x, a.y);
            if (1..=8).all(|k| {
                let t = f64::from(k) / 8.0;
                surface.eval(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t).dist(p0) <= 1e-7 * pole_scale
            }) {
                0.0
            } else {
                g
            }
        };
        let name = FaceName::other("f3d", &format!("{tag}f{fi}"));
        let f = self.out.add_face(shell, surface.clone(), sense, name);
        for placed in rings {
            let lp = self.out.add_loop(f);
            let mut prev_end: Option<Vec2> = None;
            let mut loop_start: Option<Vec2> = None;
            for (ce, pc, ts, te) in placed {
                if let (Some(c), Some(_)) = (pc.as_ref(), closed_bs) {
                    // (a coedge leaving a pole starts anywhere along the pole: not a junction)
                    if let (Some(pe), false) = (prev_end, ce.pole_jump) {
                        let g = gap(pe, c.eval(ts));
                        seam_gap = Some(seam_gap.unwrap_or(0.0).max(g));
                    }
                    // the placed coedge must lie in the surface's domain, not beyond its seam (a vertex on the seam may
                    // project a hair past it: 1.5e-6 of the period on a bottle cap's thread face; a face that crosses the
                    // seam is out by a large part of the period)
                    let slack = 1e-4;
                    for q in [c.eval(ts), c.eval(te)] {
                        if q.x < du0.min(du1) - slack * ext_u || q.x > du0.max(du1) + slack * ext_u || q.y < dv0.min(dv1) - slack * ext_v || q.y > dv0.max(dv1) + slack * ext_v {
                            seam_gap = Some(seam_gap.unwrap_or(0.0).max(1.0));
                        }
                    }
                }
                if let Some(c) = pc.as_ref() {
                    if loop_start.is_none() {
                        loop_start = Some(c.eval(ts));
                    }
                    prev_end = Some(c.eval(te));
                }
                self.out.add_coedge(lp, ce.edge, ce.rev, pc);
            }
            if closed_bs.is_some()
                && let (Some(a), Some(b)) = (loop_start, prev_end) {
                    seam_gap = Some(seam_gap.unwrap_or(0.0).max(gap(a, b)));
                }
        }
        if let (Some((u, v)), Some(g)) = (closed_bs, seam_gap)
            && g > 1e-2 {
                return Err(why(
                    "seam",
                    format!(
                        "its surface is a B-spline closed in {} and the face crosses or wraps the seam, which is not imported",
                        match (u, v) {
                            (true, true) => "u and v",
                            (true, false) => "u",
                            _ => "v",
                        }
                    ),
                ));
            }
        Ok(())
    }

    fn out_pc(&self, e: EdgeId) -> Option<Curve2> {
        self.pc_override.get(&e).cloned()
    }

    /// A face of a closed B-spline surface (a revolved one) cut off by one closed edge that wraps the closed
    /// direction, the other end of the surface being a pole (all its control points in one): the loop is closed
    /// with the meridian to the pole and back, the pole itself staying implicit, as for a cone's cap.
    fn bspline_pole_cap(&mut self, surface: &Surface, src_surface: &brep::Surface, point_loops: &[VertexId], loops: &[Vec<Ce>]) -> Option<Vec<Vec<Ce>>> {
        let brep::Surface::BSpline(nb) = src_surface else { return None };
        let (cu, cv) = (nb.u_periodic || nb.u_closed, nb.v_periodic || nb.v_closed);
        let Surface::BSpline(bs) = surface else { return None };
        if cu == cv || loops.len() != 1 || loops[0].len() != 1 || !point_loops.is_empty() {
            return None;
        }
        let ce = &loops[0][0];
        let e = &self.out.edges[ce.edge.idx()];
        if e.v0 != e.v1 {
            return None;
        }
        let va = e.v0;
        let pa = self.vpos(va);
        let (uc, vc, _) = surface.closest_point(pa);
        let same = |pts: Vec<Vec3>| pts.windows(2).all(|w| w[0].dist(w[1]) <= 1e-9 * (1.0 + w[0].len()));
        let (nu, nv) = (bs.nu, bs.nv);
        let ((u0, u1), (v0, v1)) = bs.domain();
        // `along`: the coordinate that runs from the pole to the loop; `seam`: the one the loop wraps
        let (curve, a_lo, a_hi, a_loop, seam, pole_at_lo, pole_at_hi) = if cv {
            let row = |i: usize| (0..nv).map(|j| bs.ctrl[i * nv + j]).collect::<Vec<_>>();
            (bs.iso_v(vc), u0, u1, uc, vc, same(row(0)), same(row(nu - 1)))
        } else {
            let col = |j: usize| (0..nu).map(|i| bs.ctrl[i * nv + j]).collect::<Vec<_>>();
            (bs.iso_u(uc), v0, v1, vc, uc, same(col(0)), same(col(nv - 1)))
        };
        if pole_at_lo == pole_at_hi {
            return None;
        }
        let a_pole = if pole_at_lo { a_lo } else { a_hi };
        if (a_pole - a_loop).abs() < 1e-9 {
            return None;
        }
        let ppt = curve.eval(a_pole);
        let pole = self.out.add_vertex(ppt);
        let pole_first = a_pole < a_loop;
        let (t0, t1) = if pole_first { (a_pole, a_loop) } else { (a_loop, a_pole) };
        let (ev0, ev1) = if pole_first { (pole, va) } else { (va, pole) };
        let seam_edge = self.out.add_edge(Curve::BSpline(curve), t0, t1, ev0, ev1);
        let pc = if cv {
            Curve2::Line { o: Vec2::new(0.0, seam), d: Vec2::new(1.0, 0.0) }
        } else {
            Curve2::Line { o: Vec2::new(seam, 0.0), d: Vec2::new(0.0, 1.0) }
        };
        self.pc_override.insert(seam_edge, pc);
        let mut joined = loops[0].clone();
        joined.push(Ce { edge: seam_edge, rev: pole_first, pole_jump: false });
        joined.push(Ce { edge: seam_edge, rev: !pole_first, pole_jump: true });
        Some(vec![joined])
    }

    /// A face that is a whole sphere or torus (the file has no loop for it): made as the revolve of its
    /// meridian, which gives the seams and the poles, and copied into the shell.
    fn whole_face(&mut self, shell: ShellId, surface: &Surface, sense: bool, tag: &str, fi: usize) -> Result<(), Why> {
        use ck_topo::make::{Profile, ProfileLoop, ProfileRegion, ProfileSeg};
        if !sense {
            return Err(why("orientation", "a whole sphere or torus turned inside out is not imported"));
        }
        let (frame, seg_loop) = match surface {
            Surface::Sphere { frame, r } => (
                *frame,
                ProfileLoop::new(vec![
                    ProfileSeg::arc("m", Vec2::ZERO, Vec2::new(0.0, -*r), Vec2::new(0.0, *r)),
                    ProfileSeg::line("a", Vec2::new(0.0, *r), Vec2::new(0.0, -*r)),
                ]),
            ),
            Surface::Torus { frame, major, minor } => (*frame, ProfileLoop::new(vec![ProfileSeg::circle("m", Vec2::new(*major, 0.0), *minor)])),
            _ => unreachable!(),
        };
        let pf = ck_geom::Frame { o: frame.o, x: frame.x, y: frame.z, z: frame.x.cross(frame.z) };
        let profile = Profile::new(pf, vec![ProfileRegion { outer: seg_loop, holes: vec![] }]);
        let made = ck_topo::make::revolve::revolve("w", &profile, frame.o, frame.z, 0.0, TAU)
            .map_err(|e| why("geometry", format!("a whole sphere or torus could not be made: {e}")))?;
        let mut vmap: HashMap<VertexId, VertexId> = HashMap::new();
        let mut emap: HashMap<EdgeId, EdgeId> = HashMap::new();
        for f in made.face_ids() {
            let fc = made.face(f);
            let name = FaceName::other("f3d", &format!("{tag}f{fi}"));
            let nf = self.out.add_face(shell, fc.surface.clone(), fc.sense, name);
            for &lp in &fc.loops {
                let nl = self.out.add_loop(nf);
                for &c in &made.lp(lp).coedges {
                    let co = made.coedge(c);
                    let ne = match emap.get(&co.edge) {
                        Some(&e) => e,
                        None => {
                            let e = made.edge(co.edge);
                            let mut mv = |x: VertexId, out: &mut Body| *vmap.entry(x).or_insert_with(|| out.add_vertex(made.vertex(x).p));
                            let (v0, v1) = (mv(e.v0, self.out), mv(e.v1, self.out));
                            let ne = self.out.add_edge(e.curve.clone(), e.t0, e.t1, v0, v1);
                            emap.insert(co.edge, ne);
                            ne
                        }
                    };
                    self.out.add_coedge(nl, ne, co.rev, co.pcurve.clone());
                }
            }
        }
        Ok(())
    }

    /// Polyline resolution for winding and area estimates: splines may spiral many turns
    /// (threads), so sample them densely.
    fn samples(&self, ce: &Ce) -> usize {
        match &self.out.edges[ce.edge.idx()].curve {
            Curve::BSpline(_) => 1024,
            _ => 16,
        }
    }

    fn ce_points(&self, ce: &Ce, n: usize) -> Vec<Vec3> {
        let e = &self.out.edges[ce.edge.idx()];
        let (a, b) = if ce.rev { (e.t1, e.t0) } else { (e.t0, e.t1) };
        (0..=n)
            .map(|i| e.curve.eval(a + (b - a) * i as f64 / n as f64))
            .collect()
    }

    /// The angle a ring of coedges turns through about the axis at `c` (a whole turn, signed,
    /// for a loop that goes round it once).
    fn turn_about(&self, ring: &[Ce], c: Vec3, axis: Vec3) -> f64 {
        let radial = |p: Vec3| (p - c) - axis * (p - c).dot(axis);
        ring.iter()
            .flat_map(|ce| {
                let pts = self.ce_points(ce, 8);
                pts.windows(2)
                    .map(|p| {
                        let (a, b) = (radial(p[0]), radial(p[1]));
                        a.cross(b).dot(axis).atan2(a.dot(b))
                    })
                    .collect::<Vec<_>>()
            })
            .sum()
    }

    fn ce_start(&self, ce: &Ce) -> VertexId {
        let e = &self.out.edges[ce.edge.idx()];
        if ce.rev { e.v1 } else { e.v0 }
    }

    /// Total u-winding (in turns) of each loop on a u-periodic surface.
    fn windings(&self, surface: &Surface, loops: &[Vec<Ce>]) -> Vec<i32> {
        let rt = spindle_torus(surface);
        let frame = match surface {
            Surface::Cylinder { frame, .. }
            | Surface::Cone { frame, .. }
            | Surface::Sphere { frame, .. }
            | Surface::Torus { frame, .. } => frame,
            _ => match &rt {
                Some((frame, ..)) => frame,
                None => return vec![0; loops.len()],
            },
        };
        loops
            .iter()
            .map(|ring| {
                let mut total = 0.0;
                let mut last: Option<f64> = None;
                for ce in ring {
                    for p in self.ce_points(ce, self.samples(ce)) {
                        let d = p - frame.o;
                        if d.dot(frame.x).hypot(d.dot(frame.y)) < 1e-9 * (1.0 + d.len()) {
                            continue; // on the pole axis: the azimuth is undefined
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

    /// ASM periodic faces have no seam edge: the boundary loops that wrap the axis are joined
    /// with a seam, or closed with one to the pole or apex.
    fn seam_wrapping(
        &mut self,
        surface: &Surface,
        sense: bool,
        mut loops: Vec<Vec<Ce>>,
        point_loops: &[VertexId],
    ) -> Result<Vec<Vec<Ce>>, Why> {
        if surface.periods().0.is_none() {
            return Ok(loops);
        }
        let w = self.windings(surface, &loops);
        let wrap: Vec<usize> = (0..loops.len()).filter(|&i| w[i] != 0).collect();
        if wrap.is_empty() {
            return Ok(loops);
        }
        let kind = surface.kind();
        match surface {
            Surface::Sphere { .. } => return self.sphere_seam(surface, sense, loops, &wrap, &w),
            Surface::Torus { .. } => {}
            Surface::Cylinder { .. } | Surface::Cone { .. } => {}
            _ if spindle_torus(surface).is_some() => {}
            _ => {
                return Err(why(
                    "seam",
                    format!("a {kind} face with a loop wrapping its axis is not imported"),
                ));
            }
        }
        if wrap.len() == 1 && matches!(surface, Surface::Cone { .. }) && w[wrap[0]].abs() == 1 {
            return self.cone_cap(surface, loops, wrap[0], point_loops);
        }
        if wrap.len() != 2 || w[wrap[0]].abs() != 1 || w[wrap[1]].abs() != 1 {
            return Err(why(
                "seam",
                format!(
                    "a {kind} face has {} loop(s) wrapping its axis; a seam needs exactly two",
                    wrap.len()
                ),
            ));
        }
        if w[wrap[0]] == w[wrap[1]] {
            return Err(why(
                "orientation",
                "the two loops that wrap a face's axis run the same way round it",
            ));
        }
        let (frame, torus) = match surface {
            Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => (*frame, None),
            Surface::Torus { frame, major, minor } => (*frame, Some((*major, *minor))),
            _ => match spindle_torus(surface) {
                Some((frame, major, minor)) => (frame, Some((major, minor))),
                None => unreachable!(),
            },
        };
        let a = loops[wrap[0]].clone();
        let mut bl = loops[wrap[1]].clone();
        let va = self.ce_start(&a[0]);
        let pa = self.vpos(va);
        // the azimuth of a point about the axis
        let azimuth = |p: Vec3| {
            let d = p - frame.o;
            d.dot(frame.y).atan2(d.dot(frame.x))
        };
        let ua = azimuth(pa);
        let k = (0..bl.len()).find(|&k| {
            let p = self.vpos(self.ce_start(&bl[k]));
            let mut du = (azimuth(p) - ua).abs() % TAU;
            if du > PI {
                du = TAU - du;
            }
            du < 1e-6
        });
        let Some(k) = k else {
            return Err(self.need_vertex_at(&bl, &frame, ua, kind));
        };
        bl.rotate_left(k);
        let vb = self.ce_start(&bl[0]);
        let pb = self.vpos(vb);
        let (seam, fwd_rev) = if let Some((major, minor)) = torus {
            self.torus_seam(&frame, major, minor, sense, &a, (va, pa), (vb, pb))?
        } else {
            let len = pa.dist(pb);
            if !(len > 1e-9) {
                return Err(why("seam", "the seam of a face would have no length"));
            }
            (self.out.add_edge(Curve::line_through(pa, pb), 0.0, len, va, vb), false)
        };
        let mut joined = a;
        joined.push(Ce {
            edge: seam,
            rev: fwd_rev,
            pole_jump: false,
        });
        joined.extend(bl);
        joined.push(Ce {
            edge: seam,
            rev: !fwd_rev,
            pole_jump: false,
        });
        let mut out = vec![joined];
        for (i, l) in loops.drain(..).enumerate() {
            if i != wrap[0] && i != wrap[1] {
                out.push(l);
            }
        }
        Ok(out)
    }

    /// The two loops of a periodic face have no vertices at a common angle about the axis: asks
    /// for the edge of `ring` that crosses the angle `target` to be split there (the pass then
    /// runs again on the split body), or says that it cannot be.
    fn need_vertex_at(&mut self, ring: &[Ce], frame: &ck_geom::Frame, target: f64, kind: &str) -> Why {
        let azimuth = |p: Vec3| {
            let d = p - frame.o;
            d.dot(frame.y).atan2(d.dot(frame.x))
        };
        let wrap = |a: f64| {
            let mut d = (a - target) % TAU;
            if d > PI {
                d -= TAU;
            } else if d < -PI {
                d += TAU;
            }
            d
        };
        let neutral_of = |id: EdgeId| self.edges.iter().find(|(_, v)| **v == id).map(|(k, _)| *k);
        for ce in ring {
            let e = &self.out.edges[ce.edge.idx()];
            if matches!(e.curve, Curve::Line { .. }) {
                continue;
            }
            const N: usize = 96;
            let at = |i: usize| e.t0 + (e.t1 - e.t0) * i as f64 / N as f64;
            let d: Vec<f64> = (0..=N).map(|i| wrap(azimuth(e.curve.eval(at(i))))).collect();
            for i in 0..N {
                if d[i] * d[i + 1] <= 0.0 && d[i].abs() + d[i + 1].abs() < PI {
                    let (mut lo, mut hi) = (at(i), at(i + 1));
                    let sign = d[i] <= 0.0;
                    for _ in 0..100 {
                        let mid = 0.5 * (lo + hi);
                        if (wrap(azimuth(e.curve.eval(mid))) <= 0.0) == sign {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    let t = 0.5 * (lo + hi);
                    if t > e.t0 + 1e-9 * (e.t1 - e.t0) && t < e.t1 - 1e-9 * (e.t1 - e.t0)
                        && let Some(n) = neutral_of(ce.edge) {
                            self.split.push((n, t));
                            return why("split", "an edge is split so that the loops of a periodic face can be joined");
                        }
                }
            }
        }
        why(
            "seam",
            format!("the two loops of a {kind} face have no vertices at a common angle, and no edge of one crosses the other's angle to split there"),
        )
    }

    /// The meridian between two loops that wrap a torus: the arc of the tube circle that the
    /// face lies on. Returns the edge and whether the coedge from `a`'s vertex to `b`'s runs
    /// against it.
    #[allow(clippy::too_many_arguments)]
    fn torus_seam(
        &mut self,
        frame: &ck_geom::Frame,
        major: f64,
        minor: f64,
        sense: bool,
        first: &[Ce],
        (va, pa): (VertexId, Vec3),
        (vb, pb): (VertexId, Vec3),
    ) -> Result<(EdgeId, bool), Why> {
        let axis = frame.z;
        let radial = |p: Vec3| {
            let d = p - frame.o;
            d - axis * d.dot(axis)
        };
        let (ra, rb) = (radial(pa), radial(pb));
        if ra.len() < 1e-9 || rb.len() < 1e-9 {
            return Err(why("seam", "a torus loop vertex lies on the torus axis"));
        }
        let e = ra.normalize();
        let centre = frame.o + e * major;
        let ang = |p: Vec3| (p - centre).dot(axis).atan2((p - centre).dot(e));
        let (ta, mut tb) = (ang(pa), ang(pb));
        // which way round the tube the face lies from `a`: to the left of the loop seen along
        // the face's material normal, the loop's direction being its net turn about the axis
        let tangent = axis.cross(ra) * self.turn_about(first, frame.o, axis).signum();
        let nrm = {
            let n = (pa - centre).normalize();
            if sense { n } else { -n }
        };
        let into_face = nrm.cross(tangent);
        let tube_tangent = e * -ta.sin() + axis * ta.cos();
        let increasing = into_face.dot(tube_tangent) > 0.0;
        let circle = Curve::circle_x(centre, e.cross(axis), e, minor);
        if increasing {
            while tb <= ta + 1e-12 {
                tb += TAU;
            }
            if tb - ta > TAU - 1e-9 {
                return Err(why("seam", "the seam of a torus face would run all the way round the tube"));
            }
            Ok((self.out.add_edge(circle, ta, tb, va, vb), false))
        } else {
            while tb >= ta - 1e-12 {
                tb -= TAU;
            }
            if ta - tb > TAU - 1e-9 {
                return Err(why("seam", "the seam of a torus face would run all the way round the tube"));
            }
            Ok((self.out.add_edge(circle, tb, ta, vb, va), true))
        }
    }

    /// A cone cut off by one loop and closed at its apex: a seam line from the loop to the
    /// apex and back, the apex itself staying implicit.
    fn cone_cap(
        &mut self,
        surface: &Surface,
        loops: Vec<Vec<Ce>>,
        wrap: usize,
        point_loops: &[VertexId],
    ) -> Result<Vec<Vec<Ce>>, Why> {
        let Surface::Cone { frame, r, semi_angle } = surface else {
            unreachable!()
        };
        let ring = loops[wrap].clone();
        let va = self.ce_start(&ring[0]);
        let pa = self.vpos(va);
        let tan = semi_angle.tan();
        if tan.abs() < 1e-12 {
            return Err(why("seam", "a cone face has no apex"));
        }
        let apex_pos = frame.o - frame.z * (r / tan);
        let apex = match point_loops.first() {
            Some(v) if self.vpos(*v).dist(apex_pos) < 1e-4 + 1e-6 * apex_pos.len() => *v,
            _ => self.out.add_vertex(apex_pos),
        };
        let len = pa.dist(apex_pos);
        if !(len > 1e-9) {
            return Err(why("seam", "the loop of a cone cap lies on its apex"));
        }
        let seam = self
            .out
            .add_edge(Curve::line_through(apex_pos, pa), 0.0, len, apex, va);
        let mut joined = ring;
        joined.push(Ce {
            edge: seam,
            rev: true,
            pole_jump: false,
        });
        joined.push(Ce {
            edge: seam,
            rev: false,
            pole_jump: true,
        });
        let mut out = vec![joined];
        for (i, l) in loops.into_iter().enumerate() {
            if i != wrap {
                out.push(l);
            }
        }
        Ok(out)
    }

    /// Sphere faces whose boundary circles wrap the pole axis: a cap (one wrapping loop; a
    /// meridian seam runs from the loop to the pole and back, the pole itself stays implicit as
    /// in a revolved sphere) or a band (two wrapping loops joined by a meridian arc).
    fn sphere_seam(
        &mut self,
        surface: &Surface,
        sense: bool,
        loops: Vec<Vec<Ce>>,
        wrap: &[usize],
        w: &[i32],
    ) -> Result<Vec<Vec<Ce>>, Why> {
        let Surface::Sphere { frame, r } = surface else {
            unreachable!()
        };
        let (c, axis) = (frame.o, frame.z);
        if wrap.iter().any(|&i| w[i].abs() != 1) || wrap.len() > 2 {
            return Err(why(
                "seam",
                format!(
                    "a sphere face has {} loop(s) wrapping its axis (winding {:?}), which is not imported",
                    wrap.len(),
                    wrap.iter().map(|&i| w[i]).collect::<Vec<_>>()
                ),
            ));
        }
        let azimuth = |p: Vec3| -> Result<Vec3, Why> {
            let d = p - c;
            let h = d - axis * d.dot(axis);
            if h.len() < 1e-9 * r.max(1.0) {
                return Err(why("seam", "a sphere loop vertex lies on the pole axis"));
            }
            Ok(h.normalize())
        };
        let mut out: Vec<Vec<Ce>> = vec![];
        if wrap.len() == 1 {
            let ring = loops[wrap[0]].clone();
            let va = self.ce_start(&ring[0]);
            let pa = self.vpos(va);
            // the face lies to the left of the loop seen along its normal: north of a loop that
            // goes round the axis the positive way on an outward face. The way round is that of the
            // whole loop, not of one edge's tangent (on a notched rim an edge can run along a
            // meridian, or back against the rim)
            let north = (self.turn_about(&ring, c, axis) > 0.0) == sense;
            let xdir = if north { axis } else { -axis };
            let e = azimuth(pa)?;
            let t0 = (pa - c).dot(e).atan2((pa - c).dot(xdir));
            if !(t0 > 1e-9) {
                return Err(why("seam", "a sphere cap's loop lies on the pole"));
            }
            let pole = self.out.add_vertex(c + xdir * *r);
            let seam = self
                .out
                .add_edge(Curve::circle_x(c, xdir.cross(e), xdir, *r), 0.0, t0, pole, va);
            let mut joined = ring;
            joined.push(Ce {
                edge: seam,
                rev: true,
                pole_jump: false,
            });
            joined.push(Ce {
                edge: seam,
                rev: false,
                pole_jump: true,
            });
            out.push(joined);
        } else {
            if w[wrap[0]] == w[wrap[1]] {
                return Err(why(
                    "orientation",
                    "the two loops that wrap a face's axis run the same way round it",
                ));
            }
            let a = loops[wrap[0]].clone();
            let mut bl = loops[wrap[1]].clone();
            let va = self.ce_start(&a[0]);
            let pa = self.vpos(va);
            let ea = azimuth(pa)?;
            let mut k = None;
            for i in 0..bl.len() {
                let p = self.vpos(self.ce_start(&bl[i]));
                if azimuth(p)?.dist(ea) < 1e-6 {
                    k = Some(i);
                    break;
                }
            }
            let Some(k) = k else {
                let ua = (pa - c).dot(frame.y).atan2((pa - c).dot(frame.x));
                return Err(self.need_vertex_at(&bl, frame, ua, "sphere"));
            };
            bl.rotate_left(k);
            let vb = self.ce_start(&bl[0]);
            let pb = self.vpos(vb);
            let ang = |p: Vec3| (p - c).dot(ea).atan2((p - c).dot(axis));
            let (ta, tb) = (ang(pa), ang(pb));
            if (ta - tb).abs() < 1e-9 {
                return Err(why("seam", "the seam of a sphere band would have no length"));
            }
            let curve = Curve::circle_x(c, axis.cross(ea), axis, *r);
            let (lo, hi, vlo, vhi) = if ta < tb { (ta, tb, va, vb) } else { (tb, ta, vb, va) };
            let seam = self.out.add_edge(curve, lo, hi, vlo, vhi);
            let fwd_rev = ta > tb; // the coedge va -> vb runs against the edge
            let mut joined = a;
            joined.push(Ce {
                edge: seam,
                rev: fwd_rev,
                pole_jump: false,
            });
            joined.extend(bl);
            joined.push(Ce {
                edge: seam,
                rev: !fwd_rev,
                pole_jump: false,
            });
            out.push(joined);
        }
        for (i, l) in loops.into_iter().enumerate() {
            if !wrap.contains(&i) {
                out.push(l);
            }
        }
        Ok(out)
    }

    /// Planar faces: the outer loop first (positive area about the outward normal), holes after;
    /// a negative outer area is an orientation error.
    fn order_planar(
        &self,
        surface: &Surface,
        sense: bool,
        loops: Vec<Vec<Ce>>,
    ) -> Result<Vec<Vec<Ce>>, Why> {
        let Surface::Plane { frame } = surface else {
            return Ok(loops);
        };
        if loops.len() < 2 {
            return Ok(loops);
        }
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
        areas.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));
        if let Some((a, _)) = areas.first()
            && *a < 0.0 && a.abs() > 1e-9 {
                return Err(why(
                    "orientation",
                    "a planar face's boundary runs clockwise about its outward normal",
                ));
            }
        Ok(areas.into_iter().map(|(_, r)| r).collect())
    }
}

fn shift_pc(pc: &Curve2, du: f64, dv: f64) -> Curve2 {
    let d = Vec2::new(du, dv);
    match pc {
        Curve2::Line { o, d: dd } => Curve2::Line { o: *o + d, d: *dd },
        Curve2::Circle { c, x, r, ccw } => Curve2::Circle {
            c: *c + d,
            x: *x,
            r: *r,
            ccw: *ccw,
        },
        Curve2::Ellipse { c, x, a, b, ccw } => Curve2::Ellipse {
            c: *c + d,
            x: *x,
            a: *a,
            b: *b,
            ccw: *ccw,
        },
        Curve2::BSpline(b) => Curve2::BSpline(b.map(|p| p + d)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn helix(scale: f64, center: brep::P3) -> brep::Helix {
        brep::Helix {
            center,
            major: [2.0, 0.0, 0.0],
            minor: [0.0, 2.0, 0.0],
            pitch: [0.0, 0.0, 0.5],
            scale,
            growth: 0.0,
            range: [0.0, 3.0 * TAU],
            spans: 36,
        }
    }

    #[test]
    fn a_ruled_surface_between_two_helices_is_their_b_spline_surface() {
        let (a, b) = (helix(1.0, [0.0; 3]), helix(0.8, [0.0, 0.0, 0.1]));
        let cs = [brep::Curve::Helix(a.clone()), brep::Curve::Helix(b.clone())].map(|c| as_ncurve(&c).unwrap());
        let s = sections_surface(&cs, 1, &[0.0, 0.0, 1.0, 1.0], None, &Xf::identity()).unwrap();
        for k in 0..=40 {
            let v = 3.0 * TAU * f64::from(k) / 40.0;
            for u in [0.0, 0.3, 1.0] {
                let (p, q) = (a.eval(v), b.eval(v));
                let want = Vec3::new(p[0] + u * (q[0] - p[0]), p[1] + u * (q[1] - p[1]), p[2] + u * (q[2] - p[2]));
                assert!(s.eval(u, v).dist(want) < 1e-7, "u {u} v {v}");
            }
        }
    }

    #[test]
    fn an_arc_sweep_is_the_rational_arcs_through_its_sections() {
        // a quarter circle of radius 1 about z, swept straight up: sections are vertical lines
        let line = |x: f64, y: f64| NCurve {
            degree: 1,
            knots: vec![0.0, 1.0],
            mults: vec![2, 2],
            poles: vec![[x, y, 0.0], [x, y, 1.0]],
            weights: None,
            periodic: false,
        };
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let s = sections_surface(&[line(1.0, 0.0), line(1.0, 1.0), line(0.0, 1.0)], 2, &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0], Some(&[1.0, w, 1.0]), &Xf::identity()).unwrap();
        for k in 0..=10 {
            let p = s.eval(f64::from(k) / 10.0, 0.5);
            assert!((p.x.hypot(p.y) - 1.0).abs() < 1e-12 && (p.z - 0.5).abs() < 1e-12, "{p:?}");
        }
        // sections that do not share their knots are refused
        let mut other = line(0.0, 1.0);
        other.knots = vec![0.0, 2.0];
        assert!(sections_surface(&[line(1.0, 0.0), line(1.0, 1.0), other], 2, &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0], Some(&[1.0, w, 1.0]), &Xf::identity()).is_err());
    }

    #[test]
    fn a_self_intersecting_torus_is_a_revolution_with_the_torus_normal_and_seams() {
        let (src, mut out) = (NBody::default(), Body::default());
        let b = B { src: &src, xf: Xf::identity(), out: &mut out, verts: HashMap::new(), edges: HashMap::new(), split: Vec::new(), pc_override: HashMap::new(), reseam: Default::default() };
        let t = brep::Surface::Torus { center: [1.0, 2.0, 3.0], axis: [0.0, 0.0, 1.0], ref_dir: [1.0, 0.0, 0.0], major: 1.0, minor: 1.5 };
        let s = b.surface(&t).unwrap();
        let (frame, major, minor) = spindle_torus(&s).expect("seams of a torus");
        assert!((major - 1.0).abs() < 1e-12 && (minor - 1.5).abs() < 1e-12 && frame.z.dot(Vec3::Z) > 0.999);
        let c = Vec3::new(1.0, 2.0, 3.0);
        for (u, v) in [(0.1, 0.2), (2.0, 1.0), (4.0, -0.5)] {
            let p = s.eval(u, v);
            // on the torus, and the normal points away from the tube's centre
            let radial = Vec3::new(p.x - c.x, p.y - c.y, 0.0);
            let tube = c + radial.normalize() * major;
            assert!((p.dist(tube) - minor).abs() < 1e-9);
            assert!(s.normal(u, v).dot(p - tube) > 0.0);
        }
    }

    #[test]
    fn a_closed_b_spline_surface_moved_to_another_seam_is_the_same_surface() {
        // a cylinder of radius 2 and height 3: the rational circle (9 poles, 4 arcs) in u, a line in v
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let circle = [(1.0, 0.0, 1.0), (1.0, 1.0, w), (0.0, 1.0, 1.0), (-1.0, 1.0, w), (-1.0, 0.0, 1.0), (-1.0, -1.0, w), (0.0, -1.0, 1.0), (1.0, -1.0, w), (1.0, 0.0, 1.0)];
        let (mut ctrl, mut ws) = (Vec::new(), Vec::new());
        for &(x, y, wt) in &circle {
            for z in [0.0, 3.0] {
                ctrl.push(Vec3::new(2.0 * x, 2.0 * y, z));
                ws.push(wt);
            }
        }
        let ku = vec![0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0];
        let s = BSplineSurface::new(2, 1, ku, vec![0.0, 0.0, 1.0, 1.0], 9, 2, ctrl, Some(ws)).unwrap();
        let r = reseam_u(&s, 0.6).expect("closed in u");
        assert!((r.knots_u[0] - 0.6).abs() < 1e-12 && (r.knots_u[r.knots_u.len() - 1] - 1.6).abs() < 1e-12);
        for k in 0..=40 {
            let u = 0.6 + f64::from(k) / 40.0;
            for v in [0.0, 0.4, 1.0] {
                let p = r.eval(u, v);
                assert!((p.x.hypot(p.y) - 2.0).abs() < 1e-9 && (p.z - 3.0 * v).abs() < 1e-9, "{u} {v} {p:?}");
                // the same point as the old surface's at the same angle
                let q = s.eval(u.rem_euclid(1.0), v);
                assert!(p.dist(q) < 1e-9, "{u}: {p:?} vs {q:?}");
            }
        }
        // the seam goes to the widest gap of a face's values, if the face crosses it
        assert_eq!(seam_for(vec![0.9, 0.95, 0.05, 0.1], 0.0, 1.0), Some(0.5));
        assert_eq!(seam_for(vec![0.2, 0.3, 0.6], 0.0, 1.0), None);
        // a surface that is not closed is not moved
        let open = BSplineSurface::new(1, 1, vec![0.0, 0.0, 1.0, 1.0], vec![0.0, 0.0, 1.0, 1.0], 2, 2, vec![Vec3::ZERO, Vec3::Y, Vec3::X, Vec3::new(1.0, 1.0, 0.0)], None).unwrap();
        assert!(reseam_u(&open, 0.5).is_none());
    }

    /// A cylinder of radius `r`, height `h` as ASM can store it: the rational circle swept up, closed in u (not periodic).
    fn closed_tube(r: f64, h: f64) -> NSurface {
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let circle = [(1.0, 0.0, 1.0), (1.0, 1.0, w), (0.0, 1.0, 1.0), (-1.0, 1.0, w), (-1.0, 0.0, 1.0), (-1.0, -1.0, w), (0.0, -1.0, 1.0), (1.0, -1.0, w), (1.0, 0.0, 1.0)];
        let (mut poles, mut ws) = (Vec::new(), Vec::new());
        for &(x, y, wt) in &circle {
            for z in [0.0, h] {
                poles.push([r * x, r * y, z]);
                ws.push(wt);
            }
        }
        NSurface {
            u_degree: 2,
            v_degree: 1,
            u_knots: vec![0.0, 0.25, 0.5, 0.75, 1.0],
            u_mults: vec![3, 2, 2, 2, 3],
            v_knots: vec![0.0, 1.0],
            v_mults: vec![2, 2],
            nu: 9,
            nv: 2,
            poles,
            weights: Some(ws),
            u_periodic: false,
            v_periodic: false,
            u_closed: true,
            v_closed: false,
        }
    }

    fn sheet(faces: Vec<brep::Face>, edges: Vec<brep::Edge>, vertices: Vec<brep::Vertex>, curves: Vec<brep::Curve>, surfaces: Vec<brep::Surface>) -> NBody {
        NBody { lumps: vec![brep::Lump { shells: vec![brep::Shell { faces: (0..faces.len()).collect(), wire_edges: vec![] }] }], faces, edges, vertices, curves, surfaces, transform: None }
    }

    /// The whole side of a tube on a closed B-spline surface with the file's own seam edge: its loop starting with that
    /// edge (which lies on the closing isoline, at both ends of the domain) was placed a whole period beside the domain
    /// (a keycap in the Fusion corpus); a seam edge away from the surface's seam made the loop cross it whatever the
    /// period shift (a robot wheel's tyre). Both faces were left out as ones that "cross or wrap the seam".
    #[test]
    fn a_whole_turn_face_with_its_own_seam_edge_is_placed_in_the_domain() {
        let (r, h) = (2.0, 3.0);
        for a in [0.0f64, 0.3, 4.0] {
        let (c, sn) = (a.cos(), a.sin());
        let v = |z: f64| brep::Vertex { point: [r * c, r * sn, z], tolerance: 1e-6 };
        let ring = |z: f64| brep::Curve::Ellipse { center: [0.0, 0.0, z], normal: [0.0, 0.0, 1.0], major_dir: [1.0, 0.0, 0.0], major: r, minor: r };
        let seam = brep::Curve::Line { origin: [r * c, r * sn, 0.0], dir: [0.0, 0.0, 1.0] };
        // edges: 0 bottom ring, 1 top ring, 2 the seam (bottom to top)
        let edges = vec![
            brep::Edge { curve: 0, t: [a, a + TAU], vertices: [0, 0], tolerance: 1e-6 },
            brep::Edge { curve: 1, t: [a, a + TAU], vertices: [1, 1], tolerance: 1e-6 },
            brep::Edge { curve: 2, t: [0.0, h], vertices: [0, 1], tolerance: 1e-6 },
        ];
        let ce = |edge, forward| brep::Coedge { edge, forward };
        // the face's boundary in uv runs bottom +u, seam up, top -u, seam down; every rotation of it
        let full = [ce(0, true), ce(2, true), ce(1, false), ce(2, false)];
        for start in 0..4 {
            let lp: Vec<brep::Coedge> = (0..4).map(|k| full[(start + k) % 4]).collect();
            let face = brep::Face { surface: 0, reversed: false, double_sided: false, loops: vec![lp], point_loops: vec![] };
            let src = sheet(vec![face], edges.clone(), vec![v(0.0), v(h)], vec![ring(0.0), ring(h), seam.clone()], vec![brep::Surface::BSpline(closed_tube(r, h))]);
            let mut out = Body::new();
            let built = build_body(&mut out, &src, "t").unwrap();
            assert!(built.skipped.is_empty(), "seam at {a}, start {start}: {:?}", built.skipped.iter().map(|s| &s.message).collect::<Vec<_>>());
            let area = ck_topo::mass::mass_props(&out).area;
            assert!((area - TAU * r * h).abs() < 1e-6 * area, "seam at {a}, start {start}: area {area}");
        }
        }
    }

    /// Many cylinder faces whose two circles have their vertices at different angles: each needs one edge split for
    /// its seam. Asked for one per pass, a body of a few hundred such faces ran out of passes ("too many edges need
    /// splitting", a 763-face robot base in the Fusion corpus); every split a pass asks for is now made at once.
    #[test]
    fn the_edge_splits_of_many_cylinder_faces_are_made_together() {
        let (r, h, n) = (2.0, 1.0, 70usize);
        let (mut faces, mut edges, mut vertices, mut curves, mut surfaces) = (vec![], vec![], vec![], vec![], vec![]);
        for i in 0..n {
            let z0 = i as f64 * 2.0 * h;
            let (a0, a1) = (0.0, 0.5);
            for (z, a) in [(z0, a0), (z0 + h, a1)] {
                vertices.push(brep::Vertex { point: [r * f64::cos(a), r * f64::sin(a), z], tolerance: 1e-6 });
                curves.push(brep::Curve::Ellipse { center: [0.0, 0.0, z], normal: [0.0, 0.0, 1.0], major_dir: [1.0, 0.0, 0.0], major: r, minor: r });
                edges.push(brep::Edge { curve: curves.len() - 1, t: [a, a + TAU], vertices: [vertices.len() - 1, vertices.len() - 1], tolerance: 1e-6 });
            }
            surfaces.push(brep::Surface::Cone { origin: [0.0, 0.0, z0], axis: [0.0, 0.0, 1.0], ref_dir: [1.0, 0.0, 0.0], radius: r, half_angle: 0.0 });
            let (eb, et) = (edges.len() - 2, edges.len() - 1);
            faces.push(brep::Face {
                surface: surfaces.len() - 1,
                reversed: false,
                double_sided: false,
                loops: vec![vec![brep::Coedge { edge: eb, forward: true }], vec![brep::Coedge { edge: et, forward: false }]],
                point_loops: vec![],
            });
        }
        let src = sheet(faces, edges, vertices, curves, surfaces);
        let mut out = Body::new();
        let built = build_body(&mut out, &src, "t").expect("the splits are made");
        assert!(built.skipped.is_empty(), "{:?}", built.skipped.iter().take(3).map(|s| &s.message).collect::<Vec<_>>());
        assert_eq!(built.faces_built, n);
        assert_eq!(built.splits, n);
    }

    /// A sector of a cone on a B-spline surface closed round its axis (v) whose u = 0 isoline is the apex: the loop
    /// (meridian, rim arc, meridian) closes in space through the apex, and in the parameters by a jump along the
    /// collapsed isoline, which is no gap (the face was left out as one that "crosses or wraps the seam").
    #[test]
    fn a_cone_sector_on_a_closed_b_spline_surface_closes_through_its_apex() {
        let (r, h) = (2.0, 3.0);
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let circle = [(1.0, 0.0, 1.0), (1.0, 1.0, w), (0.0, 1.0, 1.0), (-1.0, 1.0, w), (-1.0, 0.0, 1.0), (-1.0, -1.0, w), (0.0, -1.0, 1.0), (1.0, -1.0, w), (1.0, 0.0, 1.0)];
        let (mut poles, mut ws) = (Vec::new(), Vec::new());
        // u: apex (row 0) to rim (row 1); v: round the axis
        for row in 0..2 {
            for &(x, y, wt) in &circle {
                poles.push(if row == 0 { [0.0, 0.0, h] } else { [r * x, r * y, 0.0] });
                ws.push(wt);
            }
        }
        let cone = NSurface {
            u_degree: 1,
            v_degree: 2,
            u_knots: vec![0.0, 1.0],
            u_mults: vec![2, 2],
            v_knots: vec![0.0, 0.25, 0.5, 0.75, 1.0],
            v_mults: vec![3, 2, 2, 2, 3],
            nu: 2,
            nv: 9,
            poles,
            weights: Some(ws),
            u_periodic: false,
            v_periodic: false,
            u_closed: false,
            v_closed: true,
        };
        let (a, b) = (0.3, 1.5);
        let rim = |t: f64| [r * t.cos(), r * t.sin(), 0.0];
        let meridian = |t: f64| {
            let p = rim(t);
            let l = (p[0] * p[0] + p[1] * p[1] + h * h).sqrt();
            brep::Curve::Line { origin: [0.0, 0.0, h], dir: [p[0] / l, p[1] / l, -h / l] }
        };
        let slant = (r * r + h * h).sqrt();
        let vtx = |p: [f64; 3]| brep::Vertex { point: p, tolerance: 1e-6 };
        let src = sheet(
            vec![brep::Face {
                surface: 0,
                reversed: false,
                double_sided: false,
                loops: vec![vec![brep::Coedge { edge: 0, forward: true }, brep::Coedge { edge: 1, forward: true }, brep::Coedge { edge: 2, forward: false }]],
                point_loops: vec![],
            }],
            vec![
                brep::Edge { curve: 0, t: [0.0, slant], vertices: [0, 1], tolerance: 1e-6 },
                brep::Edge { curve: 1, t: [a, b], vertices: [1, 2], tolerance: 1e-6 },
                brep::Edge { curve: 2, t: [0.0, slant], vertices: [0, 2], tolerance: 1e-6 },
            ],
            vec![vtx([0.0, 0.0, h]), vtx(rim(a)), vtx(rim(b))],
            vec![meridian(a), brep::Curve::Ellipse { center: [0.0; 3], normal: [0.0, 0.0, 1.0], major_dir: [1.0, 0.0, 0.0], major: r, minor: r }, meridian(b)],
            vec![brep::Surface::BSpline(cone)],
        );
        let mut out = Body::new();
        let built = build_body(&mut out, &src, "t").unwrap();
        assert!(built.skipped.is_empty(), "{:?}", built.skipped.iter().map(|s| &s.message).collect::<Vec<_>>());
        // the sector's area: (b - a) / 2pi of the cone's side, pi r slant
        let area = ck_topo::mass::mass_props(&out).area;
        let want = (b - a) / TAU * std::f64::consts::PI * r * slant;
        assert!((area - want).abs() < 1e-4 * want, "area {area} vs {want}");
    }
}
