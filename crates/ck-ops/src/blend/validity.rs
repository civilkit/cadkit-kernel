//! Validity gate for blend results.
//!
//! Every blend is built as a swept tool applied by boolean, so a failure in the tool or in the
//! boolean can come back as an apparently successful body: edges used by four faces, an
//! inside-out solid, or a result that lost (or gained) far more material than the blends can
//! explain. [`check`] judges a finished result against the body it was built from and turns such a
//! result into a `blendFailed` error.
//!
//! What is checked (all relative to the input body, so an input that already carries a defect is
//! not blamed on the blend):
//! - structure: no more edges used by a number of coedges other than two than before, and no new
//!   structural issue of `ck_check::validate` (open or non-manifold shell, open loop, orientation,
//!   a face without a loop, a non-positive solid volume, several outer shells in one solid);
//! - volume: positive when the input's was, and `|dV|` within the analytic bound of
//!   [`volume_bound`]; a selection of only convex edges must not add material, one of only concave
//!   edges must not remove any.
//!
//! The volume bound is deliberately loose (it exists to catch gross over-removal, not to compare
//! with a reference). It is given for circular fillets and distance chamfers (conic, chord and
//! curvature-continuous sections, angle-form chamfers: structure only). A rolling-ball fillet of
//! radius `r` along an edge whose faces turn by `a` changes the volume by `L r^2 (tan(a/2) - a/2) k`,
//! with `L` the edge length and `k` the sweep factor of a section on the far side of a bending edge
//! (1 for straight edges and for sections on the near side); a chamfer by `L d1 d2 / 2 k`. Each vertex
//! that is not a smooth join of the selection adds `d^3` for the corner and end patches. The bound is
//! applied with 2 % slack and `1e-4 V`.

use super::build::{ChamferLeg, FilletProfile, Spec};
use super::BlendError;
use ck_geom::curve::Curve;
use ck_geom::surface::Surface;
use ck_geom::Vec3;
use ck_topo::body::{Body, EdgeId};
use ck_topo::mass::{lump_faces, signed_volume_quick};

/// `ck_check` issue codes that make a blend result a failure when the result has more of them than the input.
const FATAL: &[&str] = &[
    "SHELL_EMPTY", "SHELL_OPEN", "SHELL_NONMANIFOLD", "SHELL_ORIENTATION", "LOOP_OPEN", "LOOP_EMPTY", "FACE_NO_LOOP", "EULER",
    "VOLUME_NONPOSITIVE", "SOLID_MULTIPLE_OUTERS",
];

/// `CK_BLEND_GATE=0` switches the gate off (to compare an engine's raw results; native runs only).
fn enabled() -> bool {
    std::env::var_os("CK_BLEND_GATE").map_or(true, |v| v != "0")
}

/// Total signed volume of all solids of `b`.
pub fn volume(b: &Body) -> f64 {
    b.lump_ids().map(|l| signed_volume_quick(b, &lump_faces(b, l))).sum()
}

fn open_edges(b: &Body) -> usize {
    b.edge_ids().filter(|&e| !b.edge_coedges(e).is_empty() && b.edge_coedges(e).len() != 2).count()
}

fn fatal_counts(b: &Body, tol: f64) -> Vec<(&'static str, usize)> {
    let issues = ck_check::validate_ctl(b, tol, ck_check::DEFAULT_TOL_CAP, true, &ck_check::Ctl::new(None));
    let mut out: Vec<(&'static str, usize)> = vec![];
    for i in issues.iter().filter(|i| FATAL.contains(&i.code)) {
        match out.iter_mut().find(|(c, _)| *c == i.code) {
            Some((_, n)) => *n += 1,
            None => out.push((i.code, 1)),
        }
    }
    out
}

/// Geometric `ck_check` codes judged for the plane-plane-cylinder corner (see [`check`]): a result with more of them than the
/// input has a face or edge off its surface or a loop crossing itself.
const GEOMETRIC: &[&str] = &["EDGE_OFF_SURFACE", "VERTEX_OFF_CURVE", "LOOP_SELF_INTERSECT", "LOOP_CROSS"];

fn geometric_counts(b: &Body, tol: f64) -> Vec<(&'static str, usize)> {
    let issues = ck_check::validate(b, tol);
    let mut out: Vec<(&'static str, usize)> = vec![];
    for i in issues.iter().filter(|i| GEOMETRIC.contains(&i.code)) {
        match out.iter_mut().find(|(c, _)| *c == i.code) {
            Some((_, n)) => *n += 1,
            None => out.push((i.code, 1)),
        }
    }
    out
}

fn mismatch(detail: String) -> BlendError {
    BlendError::detail("blendVolumeMismatch", &detail)
}

fn fail(detail: String) -> BlendError {
    BlendError::detail("blendFailed", &detail)
}

/// Edge geometry the volume bound needs: turning angle of the faces, convexity, length, bend radius.
pub(super) struct EdgeInfo {
    len: f64,
    pub(super) alpha: f64,
    /// the largest turning angle along the edge: `alpha` except on a whole ellipse ring (the rim of a plane cutting a cylinder
    /// obliquely), where the angle between the faces changes round the ring and the section is widest where it is largest
    pub(super) alpha_max: f64,
    pub(super) convex: bool,
    /// radius of the edge curve (infinite for a line, NaN for a curve that is not a circle)
    bend: f64,
    /// `bis . u` for the unit bisector `bis` of the face normals and the unit vector `u` from the circle's axis to the edge
    /// (0 when the edge is not a circle): positive when the blend section lies on the far side of the edge
    far: f64,
    verts: [ck_topo::body::VertexId; 2],
}

pub(super) fn edge_info(b: &Body, e: EdgeId) -> Option<EdgeInfo> {
    let ed = b.edge(e);
    let fs = b.edge_faces(e);
    if fs.len() != 2 {
        return None;
    }
    let pm = b.edge_mid(e);
    let nrm = |f| {
        let sf = &b.face(f).surface;
        let (u, v) = sf.closest_param(pm);
        b.outward_normal(f, u, v).normalize()
    };
    let (n1, n2) = (nrm(fs[0]), nrm(fs[1]));
    let co = b.edge_coedges(e).into_iter().find(|&c| b.coedge_face(c) == fs[0])?;
    let t = ed.curve.tangent(0.5 * (ed.t0 + ed.t1)).normalize();
    let tdir = if b.coedge(co).rev { -t } else { t };
    let alpha = n1.dot(n2).clamp(-1.0, 1.0).acos();
    let (bend, u) = match &ed.curve {
        Curve::Line { .. } => (f64::INFINITY, Vec3::ZERO),
        c => match c.circle_info() {
            Some((cen, axis, r)) => {
                let d = pm - cen;
                (r, (d - axis.normalize() * d.dot(axis.normalize())).try_normalize().unwrap_or(Vec3::ZERO))
            }
            None => (f64::NAN, Vec3::ZERO),
        },
    };
    let convex = n1.cross(tdir).dot(n2) < 0.0;
    // The removed (convex) region lies inside the material, the added (concave) one outside: against / along the bisector of
    // the outward normals. A region on the far side of a bending edge has more volume than the straight sweep.
    let bis = (n1 + n2).try_normalize().unwrap_or(Vec3::ZERO);
    let far = if convex { -bis.dot(u) } else { bis.dot(u) };
    let alpha_max = if matches!(ed.curve, Curve::Ellipse { .. }) && ed.v0 == ed.v1 {
        (0..=32)
            .map(|i| {
                let p = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * i as f64 / 32.0);
                let n = |f| {
                    let sf = &b.face(f).surface;
                    let (u, v) = sf.closest_param(p);
                    b.outward_normal(f, u, v).normalize()
                };
                n(fs[0]).dot(n(fs[1])).clamp(-1.0, 1.0).acos()
            })
            .fold(alpha, f64::max)
    } else {
        alpha
    };
    Some(EdgeInfo { len: b.edge_length(e), alpha, alpha_max, convex, bend, far, verts: [ed.v0, ed.v1] })
}

/// The picked edges and everything a blend propagates to: edges that continue a picked one tangentially at a
/// shared vertex and edges between the same two faces (a ring split by a seam).
pub(super) fn affected(b: &Body, picks: &[(String, String, Vec3)]) -> Vec<EdgeId> {
    let mut out: Vec<EdgeId> = picks.iter().filter_map(|(fa, fb, at)| super::build::find_edge(b, fa, fb, *at)).collect();
    let mut i = 0;
    while i < out.len() {
        let e = out[i];
        i += 1;
        let ed = b.edge(e);
        let fs = b.edge_faces(e);
        for v in [ed.v0, ed.v1] {
            let d0 = away_dir(b, e, v);
            for x in b.edge_ids() {
                if out.contains(&x) || b.edge_coedges(x).is_empty() {
                    continue;
                }
                let xe = b.edge(x);
                let touches = xe.v0 == v || xe.v1 == v;
                let same_faces = {
                    let xf = b.edge_faces(x);
                    xf.len() == 2 && fs.len() == 2 && xf.iter().all(|f| fs.contains(f))
                };
                if (touches && away_dir(b, x, v).dot(d0) < -0.995) || (touches && same_faces) {
                    out.push(x);
                }
            }
        }
    }
    out
}

/// Number of vertices of the selection `sel` that are not the smooth join of exactly two of its edges.
fn chain_ends(b: &Body, sel: &[EdgeId]) -> usize {
    let mut verts: Vec<ck_topo::body::VertexId> = vec![];
    for &e in sel {
        for v in [b.edge(e).v0, b.edge(e).v1] {
            if !verts.contains(&v) {
                verts.push(v);
            }
        }
    }
    verts
        .into_iter()
        .filter(|&v| {
            let inc: Vec<EdgeId> = sel.iter().copied().filter(|&e| b.edge(e).v0 == v || b.edge(e).v1 == v).collect();
            !(inc.len() == 2 && away_dir(b, inc[0], v).dot(away_dir(b, inc[1], v)) < -0.995)
        })
        .count()
}

/// Unit tangent of `e` at its end `v`, pointing along the edge away from `v`.
fn away_dir(b: &Body, e: EdgeId, v: ck_topo::body::VertexId) -> Vec3 {
    let xe = b.edge(e);
    let at_start = xe.v0 == v;
    let d = xe.curve.tangent(if at_start { xe.t0 } else { xe.t1 }).normalize();
    if at_start {
        d
    } else {
        -d
    }
}

/// Upper bound of `|dV|` for blending `picks` of `b` with `spec`, and whether the selection is all convex /
/// all concave. `None`: no bound is known (angle-form chamfers, non-circular fillet sections, edges the bound cannot
/// read).
pub fn volume_bound(b: &Body, picks: &[(String, String, Vec3)], spec: Spec) -> Option<(f64, bool, bool)> {
    let s = volume_bounds(b, picks, spec)?;
    Some((s.total, s.all_convex, s.all_concave))
}

/// The volume bound of [`volume_bound`] split by sense: `add` is the most the concave edges (and the corners) can add, `remove`
/// the most the convex edges (and the corners) can remove, `total` the bound of `|dV|` as a whole.
pub struct VolumeBounds {
    pub total: f64,
    pub add: f64,
    pub remove: f64,
    pub all_convex: bool,
    pub all_concave: bool,
}

pub fn volume_bounds(b: &Body, picks: &[(String, String, Vec3)], spec: Spec) -> Option<VolumeBounds> {
    let r = spec.size();
    let (d1, d2) = match spec {
        Spec::Fillet(_, FilletProfile::Circular) => (r, r),
        // conic, chord and curvature-continuous sections remove more or less than the circular one: only the
        // structural checks apply to them
        Spec::Fillet(..) => return None,
        Spec::Chamfer(a, ChamferLeg::Dist(c)) => (a, c),
        Spec::Chamfer(..) => return None,
    };
    let (mut total, mut add, mut remove) = (0.0, 0.0, 0.0);
    let (mut all_convex, mut all_concave) = (true, true);
    let sel = affected(b, picks);
    for e in sel.iter().copied() {
        let info = edge_info(b, e)?;
    let fs = b.edge_faces(e);
    let mut curve_turn = 0.0f64;
    if let Spec::Fillet(..) = spec {
        let base_tan = (info.alpha_max.max(std::f64::consts::FRAC_PI_2).min(std::f64::consts::PI - 0.05) * 0.5).tan();
        for &f in &fs {
            let face = b.face(f);
            let sr = match &face.surface {
                Surface::Sphere { r: sr, .. } if face.sense == info.convex => Some(*sr),
                Surface::Torus { minor: sr, .. } if face.sense == info.convex => Some(*sr),
                _ => None,
            };
            if let Some(sr) = sr {
                if sr > r {
                    curve_turn += (r * base_tan / (sr - r)).clamp(0.0, 0.99).asin();
                }
            }
        }
    }
    // tangent edges (alpha ~ 0) still remove a sliver; read them as a right angle
    let alpha = (info.alpha_max.max(std::f64::consts::FRAC_PI_2) + curve_turn).min(std::f64::consts::PI - 0.05);
        let area = match spec {
            Spec::Fillet(..) => r * r * ((alpha * 0.5).tan() - alpha * 0.5),
            _ => 0.5 * d1 * d2,
        };
        // the section's centroid lies within half the blend size of the edge
        let k = if info.bend.is_infinite() { 1.0 } else if info.bend.is_finite() { 1.0 + 0.5 * d1.max(d2) * info.far.max(0.0) / info.bend } else { 3.0 };
        let part = info.len * area * k;
        total += part;
        if info.alpha > 1e-3 {
            all_convex &= info.convex;
            all_concave &= !info.convex;
            if info.convex {
                remove += part;
            } else {
                add += part;
            }
        } else {
            all_convex = false;
            all_concave = false;
            add += part;
            remove += part;
        }
    }
    // corners and chain ends: a vertex of the selection that is not an internal point of a tangent chain
    let m = d1.max(d2).max(super::rounds::corner_setback().unwrap_or(0.0));
    let corners = chain_ends(b, &sel) as f64 * m * m * m;
    total += corners;
    Some(VolumeBounds { total, add: add + corners, remove: remove + corners, all_convex, all_concave })
}

/// The exact volume change of a circular fillet of radius `r` on a selection whose every edge is a straight line between two
/// perpendicular planar faces, when every end of every edge is either a corner of three selected edges of one sense, mutually
/// perpendicular (a sphere octant patch), or a free end at a planar face square to the edge with the other two edges there
/// unselected. Along an edge the section is the square-corner round, `r^2 (1 - pi/4)` per unit length, set back by `r` at a
/// corner; a corner adds `r^3 (1 - pi/6)` (the cube of side `r` at the vertex minus the ball octant). Added for concave
/// edges, removed for convex ones. This is independent of how the builders made the result, so a result that adds or
/// removes material elsewhere (a corner tool reaching through a thin wall) is caught. `None` when the selection is outside
/// that class, or when a round's strip does not stay on its face (a contact line off the face, two parallel strips on one
/// face closer than `2 r`: overlapping strips are crossing rounds, whose volume this does not give).
pub fn exact_orthogonal_dv(b: &Body, picks: &[(String, String, Vec3)], spec: Spec, tol: f64) -> Option<f64> {
    use ck_geom::surface::Surface;
    let Spec::Fillet(r, FilletProfile::Circular) = spec else { return None };
    if !(r > 0.0) || !r.is_finite() {
        return None;
    }
    if super::rounds::EDGE_RADII.with(|c| c.borrow().as_ref().is_some_and(|v| v.iter().any(|&x| (x - r).abs() > 1e-12 * r))) {
        return None;
    }
    if super::rounds::has_partial_offsets() || super::rounds::corner_setback().is_some() {
        return None;
    }
    let sel = affected(b, picks);
    if sel.is_empty() {
        return None;
    }
    let is_plane = |f| matches!(b.face(f).surface, Surface::Plane { .. });
    let alive = |e: EdgeId| !b.edge_coedges(e).is_empty();
    let incident = |v: ck_topo::body::VertexId| -> Vec<EdgeId> { b.edge_ids().filter(|&e| alive(e) && (b.edge(e).v0 == v || b.edge(e).v1 == v)).collect() };
    let a_edge = r * r * (1.0 - std::f64::consts::FRAC_PI_4);
    let a_corner = r * r * r * (1.0 - std::f64::consts::PI / 6.0);
    let size = {
        let (lo, hi) = b.bbox();
        (hi - lo).len()
    };
    let ptol = 10.0 * tol + 1e-9 * size;
    // per selected edge: convexity, faces and their normals
    let mut convex_of: Vec<(EdgeId, bool)> = vec![];
    for &e in &sel {
        let ed = b.edge(e);
        if !matches!(ed.curve, Curve::Line { .. }) || ed.v0 == ed.v1 {
            return None;
        }
        let fs = b.edge_faces(e);
        if fs.len() != 2 || !fs.iter().all(|&f| is_plane(f)) {
            return None;
        }
        let (n0, n1) = (b.planar_normal(fs[0]).normalize(), b.planar_normal(fs[1]).normalize());
        if n0.dot(n1).abs() > 1e-9 {
            return None;
        }
        convex_of.push((e, edge_info(b, e)?.convex));
    }
    let convex = |e: EdgeId| convex_of.iter().find(|x| x.0 == e).map(|x| x.1);
    let mut dv = 0.0;
    let mut corners: Vec<ck_topo::body::VertexId> = vec![];
    for &e in &sel {
        let ed = b.edge(e);
        let cv = convex(e)?;
        let sg = if cv { -1.0 } else { 1.0 };
        let fs = b.edge_faces(e);
        let mut setback = [0.0f64; 2];
        for (k, v) in [ed.v0, ed.v1].into_iter().enumerate() {
            let inc = incident(v);
            if inc.len() != 3 {
                return None;
            }
            let picked: Vec<EdgeId> = inc.iter().copied().filter(|x| sel.contains(x)).collect();
            match picked.len() {
                3 => {
                    if picked.iter().any(|&x| convex(x) != Some(cv)) {
                        return None;
                    }
                    let d: Vec<Vec3> = picked.iter().map(|&x| away_dir(b, x, v)).collect();
                    if (0..3).any(|i| d[i].dot(d[(i + 1) % 3]).abs() > 1e-9) {
                        return None;
                    }
                    setback[k] = r;
                    if !corners.contains(&v) {
                        corners.push(v);
                        dv += sg * a_corner;
                    }
                }
                1 => {
                    // the end face: the face at the vertex that is not one of the edge's two
                    let mut ends: Vec<ck_topo::body::FaceId> = vec![];
                    for &x in &inc {
                        for f in b.edge_faces(x) {
                            if !fs.contains(&f) && !ends.contains(&f) {
                                ends.push(f);
                            }
                        }
                    }
                    if ends.len() != 1 || !is_plane(ends[0]) || b.planar_normal(ends[0]).normalize().dot(away_dir(b, e, v)).abs() < 1.0 - 1e-9 {
                        return None;
                    }
                }
                _ => return None,
            }
        }
        let len = b.edge_length(e);
        let run = len - setback[0] - setback[1];
        if run < -ptol {
            return None;
        }
        dv += sg * a_edge * run.max(0.0);
        // the strip stays on each face: its contact line (r into the face, square to the edge) lies on the face
        let (p0, p1) = (b.vertex(ed.v0).p, b.vertex(ed.v1).p);
        let t = (p1 - p0) / len;
        for (i, &f) in fs.iter().enumerate() {
            let other = b.planar_normal(fs[1 - i]).normalize();
            let w = if cv { -other } else { other };
            for k in 0..=4 {
                let s = setback[0] + run.max(0.0) * k as f64 / 4.0;
                let q = p0 + t * s + w * r;
                if crate::boolean::classify::point_in_face(b, f, q, ptol) == crate::boolean::classify::Where::Out {
                    return None;
                }
            }
        }
    }
    // parallel strips on one face must not overlap
    for (i, &e) in sel.iter().enumerate() {
        for &x in &sel[i + 1..] {
            let (fe, fx) = (b.edge_faces(e), b.edge_faces(x));
            if !fe.iter().any(|f| fx.contains(f)) {
                continue;
            }
            let (de, dx) = (away_dir(b, e, b.edge(e).v0), away_dir(b, x, b.edge(x).v0));
            if de.cross(dx).len() > 1e-9 {
                continue;
            }
            let d = b.vertex(b.edge(x).v0).p - b.vertex(b.edge(e).v0).p;
            if (d - de * d.dot(de)).len() < 2.0 * r - ptol {
                return None;
            }
        }
    }
    Some(dv)
}

/// The bounding box of a blend result must lie in the input's: a fillet or chamfer only rounds material off convex edges and
/// fills concave ones, both inside the convex hull of the input. Judged only on inputs of planar faces, where `Body::bbox`
/// (vertices and edges) is the exact box; `Some((axis, by))` names the first axis it grew along and by how much.
pub fn bbox_growth(input: &Body, out: &Body, tol: f64) -> Option<(usize, f64)> {
    if !input.face_ids().all(|f| matches!(input.face(f).surface, ck_geom::surface::Surface::Plane { .. })) {
        return None;
    }
    let ((li, hi), (lo, ho)) = (input.bbox(), out.bbox());
    let pad = 10.0 * tol + 1e-9 * (hi - li).len();
    for (k, (a, b, c, d)) in [(li.x, hi.x, lo.x, ho.x), (li.y, hi.y, lo.y, ho.y), (li.z, hi.z, lo.z, ho.z)].into_iter().enumerate() {
        let by = (a - c).max(d - b);
        if by > pad {
            return Some((k, by));
        }
    }
    None
}

/// The refusal parameter that names the exact (or analytic) limit of the size; the size search tries it first.
pub const EXACT_BOUND: &str = "exactBound";

/// The face name without its region suffix, as text.
fn base_name(b: &Body, f: ck_topo::body::FaceId) -> String {
    let mut n = b.face(f).name.clone();
    n.region = None;
    n.id()
}

/// A round (or chamfer) of convex edges that cut through the wall behind them: a face the blend made meets a face of the input
/// that is not at the blended edges and faces the opposite way to one of their faces, from behind it (the other side of a
/// shelled wall, the wall of a pocket or hole near the edge), or the result fell into more pieces than the input. Either
/// opens the wall where a fillet only rounds it, and the builders cannot tell: the result is a valid solid. Refused as
/// `blendThroughWall`, naming the wall's thickness, where it broke and, for square walls, the largest radius that keeps it.
pub fn through_wall(input: &Body, out: &Body, picks: &[(String, String, Vec3)], spec: Spec) -> Option<BlendError> {
    let sel = affected(input, picks);
    let mut amax: f64 = 0.0;
    let infos: Vec<(EdgeId, bool)> = sel
        .iter()
        .filter_map(|&e| {
            edge_info(input, e).map(|i| {
                let c = i.convex && i.alpha > 1e-3;
                if c {
                    amax = amax.max(i.alpha_max);
                }
                (e, c)
            })
        })
        .collect();
    if !infos.iter().any(|x| x.1) {
        return None;
    }
    let r = spec.size();
    // how deep behind its faces a blend of these convex edges can take material: the tangent distance (r on a square
    // edge); a face deeper than that met by a blend face is a joint with another blend, not a cut through the wall
    let reach = {
        let leg = match spec {
            Spec::Chamfer(a, ChamferLeg::Angle(al) | ChamferLeg::AngleRev(al)) => a * al.tan().abs().clamp(1.0, 20.0),
            Spec::Fillet(r, FilletProfile::Curvature(sh)) => super::g2::tangent_distance(r, sh, std::f64::consts::FRAC_PI_2).map_or(3.0 * r, |d| d.max(r)),
            _ => r,
        };
        leg * (amax.min(3.0) / 2.0).tan().max(1.0) * 1.05 + 1e-6
    };
    let is_fillet = matches!(spec, Spec::Fillet(..));
    let what = if is_fillet { format!("round of radius {}", fmt_mm(r)) } else { format!("chamfer of {}", fmt_mm(r)) };
    let refuse = |detail: String, bound: Option<f64>, wall: Option<f64>| {
        let mut e = BlendError::detail("blendThroughWall", &detail);
        let hint = match (bound, wall) {
            (Some(b), Some(t)) => format!("use a size of {} or less (the most that keeps the {} mm wall), or make the wall thicker", fmt_mm(b), fmt_mm(t)),
            (None, Some(t)) => format!("use a smaller size or make the {} mm wall thicker", fmt_mm(t)),
            _ => "use a smaller size".to_string(),
        };
        e.params.push(("hint".into(), hint));
        if let Some(t) = wall {
            e.params.push(("wall".into(), format!("{}", fmt_mm(t))));
        }
        if let Some(b) = bound {
            e.params.push((EXACT_BOUND.into(), format!("{b}")));
        }
        e
    };
    // the faces at the blended edges: their own two and the faces at their ends
    let mut near: std::collections::HashSet<String> = std::collections::HashSet::new();
    let mut support: Vec<ck_topo::body::FaceId> = vec![];
    for &(e, convex) in &infos {
        for f in input.edge_faces(e) {
            near.insert(input.face_id_str(f));
            if convex && !support.contains(&f) {
                support.push(f);
            }
        }
        let ed = input.edge(e);
        for x in input.edge_ids().filter(|&x| !input.edge_coedges(x).is_empty() && [input.edge(x).v0, input.edge(x).v1].iter().any(|v| *v == ed.v0 || *v == ed.v1)) {
            for f in input.edge_faces(x) {
                near.insert(input.face_id_str(f));
            }
        }
    }
    let old: std::collections::HashSet<String> = input.face_ids().map(|f| base_name(input, f)).collect();
    let normal_at = |b: &Body, f: ck_topo::body::FaceId, p: Vec3| -> (Vec3, Vec3) {
        let sf = &b.face(f).surface;
        let (u, v) = sf.closest_param(p);
        (sf.eval(u, v), b.outward_normal(f, u, v).normalize())
    };
    // the thinnest wall reached through, where; and for each new face the blended edges' faces it reached behind
    let mut worst: Option<(f64, Vec3, String, String)> = None;
    let mut behind: Vec<(ck_topo::body::FaceId, ck_topo::body::FaceId)> = vec![];
    for x in out.edge_ids() {
        let fs = out.edge_faces(x);
        if fs.len() != 2 {
            continue;
        }
        let new = |f| !old.contains(&base_name(out, f));
        let (nf_out, g) = match (new(fs[0]), new(fs[1])) {
            (true, false) => (fs[0], fs[1]),
            (false, true) => (fs[1], fs[0]),
            _ => continue,
        };
        // (the input face it is a piece of: the one of that name whose surface passes through the edge; a shell's inner and
        // outer walls share a name but for the region)
        let gname = base_name(out, g);
        let p = out.edge_mid(x);
        let Some(gi) = input.face_ids().filter(|&f| base_name(input, f) == gname).min_by(|&a, &b| normal_at(input, a, p).0.dist(p).total_cmp(&normal_at(input, b, p).0.dist(p))) else { continue };
        if near.contains(&input.face_id_str(gi)) {
            continue;
        }
        let gname = input.face_id_str(gi);
        let (_, ng) = normal_at(input, gi, p);
        // (a round as wide as its face ends on the far edge of that face, on the face itself: a full round, not a cut
        // through; a cut through the wall meets the face behind it away from the blended edges' faces)
        let eps = 1e-6 * (1.0 + p.dot(p).sqrt());
        if support.iter().any(|&f| normal_at(input, f, p).0.dist(p) < eps) {
            continue;
        }
        for &f in &support {
            let (q, nf) = normal_at(input, f, p);
            let depth = -(p - q).dot(nf);
            if ng.dot(nf) < -0.7 && depth > 0.0 && depth <= reach {
                if !behind.contains(&(nf_out, f)) {
                    behind.push((nf_out, f));
                }
                if worst.as_ref().is_none_or(|w| depth < w.0) {
                    worst = Some((depth, p, input.face_id_str(f), gname.clone()));
                }
            }
        }
    }
    // A round may run off its face onto the face behind it (a round wider than the face, `blendRanOffFace`): that only
    // takes material off. It opens the wall when the part gains a hole through it (its genus grows), falls into more
    // pieces, or one blend face reaches behind both faces of a blended edge (the wall's inner edge is cut away along it).
    let (ci, gi_) = genus(input);
    let (co, go) = genus(out);
    let pieces = co > ci;
    let both = infos.iter().filter(|x| x.1).any(|&(e, _)| {
        let fs = input.edge_faces(e);
        fs.len() == 2 && behind.iter().any(|&(n, f)| f == fs[0] && behind.contains(&(n, fs[1])))
    });
    if !(pieces || go > gi_ || both) {
        return None;
    }
    let Some((t, p, fa, fb)) = worst else {
        let how = if pieces { "cuts the part into separate pieces" } else { "opens a hole through the part" };
        return Some(refuse(format!("the {what} {how}: it runs through the material behind the edges"), None, None));
    };
    // the largest radius that keeps a square wall of thickness t: the inner edge (or corner) of the wall lies on the
    // section's circle (sphere), `(r - t)^2 * k = r^2` for k = 2 at an edge, 3 at a corner of three rounded edges
    let corner = is_fillet && {
        let mut vs: Vec<ck_topo::body::VertexId> = vec![];
        for &(e, c) in &infos {
            if c {
                vs.push(input.edge(e).v0);
                vs.push(input.edge(e).v1);
            }
        }
        vs.iter().any(|v| vs.iter().filter(|w| *w == v).count() >= 3)
    };
    let bound = is_fillet.then(|| {
        let k: f64 = if corner { 3.0 } else { 2.0 };
        let lim = t * k.sqrt() / (k.sqrt() - 1.0);
        (lim * 100.0).floor() / 100.0
    });
    Some(refuse(
        format!(
            "the {what} cuts through the wall between {fa} and {fb}, {} mm thick, at ({:.3}, {:.3}, {:.3}): a fillet only rounds the edges, it does not open the wall behind them",
            fmt_mm(t),
            p.x,
            p.y,
            p.z
        ),
        bound.filter(|b| *b > 0.0 && *b < r),
        Some(t),
    ))
}

/// The number of connected face sets of `b` (pieces) and their total genus, from `V - E + F - (L - F) = 2 (1 - g)` per piece.
fn genus(b: &Body) -> (usize, i64) {
    let faces: Vec<ck_topo::body::FaceId> = b.face_ids().collect();
    let mut by_edge: std::collections::HashMap<EdgeId, Vec<usize>> = std::collections::HashMap::new();
    for (i, &f) in faces.iter().enumerate() {
        for e in b.face_edges(f) {
            by_edge.entry(e).or_default().push(i);
        }
    }
    let mut seen = vec![false; faces.len()];
    let (mut pieces, mut g) = (0usize, 0i64);
    for s in 0..faces.len() {
        if seen[s] {
            continue;
        }
        seen[s] = true;
        let mut stack = vec![s];
        let (mut es, mut vs) = (std::collections::HashSet::new(), std::collections::HashSet::new());
        let (mut nf, mut nl) = (0i64, 0i64);
        while let Some(i) = stack.pop() {
            nf += 1;
            nl += b.face(faces[i]).loops.len() as i64;
            for e in b.face_edges(faces[i]) {
                if es.insert(e) {
                    vs.insert(b.edge(e).v0);
                    vs.insert(b.edge(e).v1);
                }
                for &j in &by_edge[&e] {
                    if !seen[j] {
                        seen[j] = true;
                        stack.push(j);
                    }
                }
            }
        }
        let chi = vs.len() as i64 - es.len() as i64 + nf - (nl - nf);
        pieces += 1;
        g += 1 - chi.div_euclid(2);
    }
    (pieces, g)
}

fn fmt_mm(x: f64) -> String {
    let s = format!("{:.4}", x);
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// Structure and sign of the volume, see the module notes. Returns `(input volume, result volume)`.
pub(super) fn check_solid(input: &Body, out: &Body, tol: f64) -> Result<(f64, f64), BlendError> {
    let (bad_in, bad_out) = (open_edges(input), open_edges(out));
    if bad_out > bad_in {
        let e = out.edge_ids().find(|&e| !out.edge_coedges(e).is_empty() && out.edge_coedges(e).len() != 2).unwrap();
        return Err(fail(format!(
            "the result is not a closed solid: {} edge(s) are not shared by exactly two faces (edge #{} is used by {})",
            bad_out - bad_in,
            e.idx(),
            out.edge_coedges(e).len()
        )));
    }
    let fo = fatal_counts(out, tol);
    if !fo.is_empty() {
        let fi = fatal_counts(input, tol);
        for (code, n) in &fo {
            let before = fi.iter().find(|(c, _)| c == code).map_or(0, |x| x.1);
            if *n > before {
                return Err(fail(format!("the result is not a valid solid ({code})")));
            }
        }
    }
    let (vi, vo) = (volume(input), volume(out));
    if vi > 0.0 && !(vo > 0.0) {
        return Err(fail(format!("the result has no positive volume ({vo:.6e})")));
    }
    Ok((vi, vo))
}

/// Judge `out`, the result of blending `picks` of `input`, see the module notes.
pub fn check(input: &Body, out: Body, picks: &[(String, String, Vec3)], spec: Spec, tol: f64) -> Result<Body, BlendError> {
    // (the blend rebuilds the body: the tolerances the input recorded on its edges, e.g. a shell's creases, carry over)
    let mut out = out;
    ck_topo::edit::carry_edge_tols(input, &mut out);
    if !enabled() {
        return Ok(out);
    }
    let (vi, vo) = check_solid(input, &out, tol)?;
    // a corner of two planes and a cylinder is built from three tools and a sphere patch that must join to the tolerance: a
    // result with an edge off its surface or a face crossing itself is refused here, so that the next attempt (the ends of a
    // tangent chain stopping flush) gets its try
    if matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) && super::analytic::CYL_CORNER.with(|c| c.get()) {
        let go = geometric_counts(&out, tol);
        if !go.is_empty() {
            let gi = geometric_counts(input, tol);
            for (code, n) in &go {
                if *n > gi.iter().find(|(c, _)| c == code).map_or(0, |x| x.1) {
                    return Err(fail(format!("the corner of the round is not a valid solid ({code})")));
                }
            }
        }
    }
    if let Some(e) = through_wall(input, &out, picks, spec) {
        super::diag::dbg(&format!("check: through the wall: {:?}", e.params));
        return Err(e);
    }
    if let Some((k, by)) = bbox_growth(input, &out, tol) {
        super::diag::dbg(&format!("check: bbox grows by {by} along axis {k}"));
        return Err(mismatch(format!(
            "the result reaches {by:.6} past the part's bounds along {} but a fillet or chamfer only takes material off or fills corners inside them",
            ["x", "y", "z"][k]
        )));
    }
    if vi > 0.0 {
        let slack = 1e-4 * vi;
        let dv = vo - vi;
        if let Some(exact) = exact_orthogonal_dv(input, picks, spec, tol) {
            let lim = 0.01 * exact.abs() + slack;
            // (the quick volume is good to about 1e-6 of the face shares; an apparent miss is measured again exactly)
            let exact_dv = || {
                let v = |b: &Body| b.lump_ids().map(|l| ck_topo::mass::signed_volume(b, &lump_faces(b, l))).sum::<f64>();
                v(&out) - v(input)
            };
            if (dv - exact).abs() > lim {
                let dv2 = exact_dv();
                if (dv2 - exact).abs() > lim {
                    super::diag::dbg(&format!("check: volume change {dv2} against exact {exact}"));
                    return Err(mismatch(format!(
                        "the volume changed by {dv2:.6} but rounds of radius {} on these square edges change it by exactly {exact:.6}",
                        spec.size()
                    )));
                }
            }
        }
        if let Some(vb) = volume_bounds(input, picks, spec) {
            let (bound, convex, concave) = (vb.total, vb.all_convex, vb.all_concave);
            // the sense of the change against what each kind of edge can do: concave edges only add material and convex ones
            // only remove it, so a loss beyond what the convex edges (and corners) can remove, or a gain beyond what the
            // concave ones can add, is a wrong body even when the selection is mixed and the total bound holds
            if dv < -(vb.remove * 1.02 + slack) {
                return Err(mismatch(format!("the volume shrank by {:.6} but the convex edges of this blend can remove at most {:.6}", -dv, vb.remove)));
            }
            if dv > vb.add * 1.02 + slack {
                return Err(mismatch(format!("the volume grew by {dv:.6} but the concave edges of this blend can add at most {:.6}", vb.add)));
            }
            if dv.abs() > bound * 1.02 + slack {
                return Err(fail(format!("the volume changed by {dv:.6} but the blend can change it by at most {bound:.6}")));
            }
            if convex && dv > slack {
                return Err(fail(format!("convex edges were blended but the volume grew by {dv:.6}")));
            }
            if concave && dv < -slack {
                return Err(fail(format!("concave edges were blended but the volume shrank by {:.6}", -dv)));
            }
        }
    }
    let (convex, concave) = convexity(input, picks);
    // (an angle chamfer's second leg is `d tan(angle)` on a square edge)
    let size = match spec {
        Spec::Chamfer(a, ChamferLeg::Angle(al) | ChamferLeg::AngleRev(al)) => a * al.tan().abs().clamp(1.0, 20.0),
        // (a curvature-continuous section touches its faces farther out than the circle of its radius: at the tangent
        // distance of a square edge, judged over the sharper edges too)
        Spec::Fillet(r, FilletProfile::Curvature(sh)) => {
            super::g2::tangent_distance(r, sh, std::f64::consts::FRAC_PI_2).map_or(3.0 * r, |d| d.max(r)) * 1.5
        }
        _ => spec.size(),
    };
    super::guard::check(input, &out, picks, size, convex, concave, tol)?;
    Ok(out)
}

/// Whether every edge `picks` blends (with what the blend propagates to) is convex, and whether every one is concave;
/// both false when one cannot be read or is tangent.
pub fn convexity(b: &Body, picks: &[(String, String, Vec3)]) -> (bool, bool) {
    let (mut cv, mut cc) = (true, true);
    let sel = affected(b, picks);
    if sel.is_empty() {
        return (false, false);
    }
    for e in sel {
        match edge_info(b, e) {
            Some(i) if i.alpha > 1e-3 => {
                cv &= i.convex;
                cc &= !i.convex;
            }
            _ => return (false, false),
        }
    }
    (cv, cc)
}

/// The joint guard (see `guard.rs`) on its own, for results of builders that do not run [`check`]: `r` is the largest
/// size of the selection.
pub fn guard(input: &Body, out: &Body, picks: &[(String, String, Vec3)], r: f64, tol: f64) -> Result<(), BlendError> {
    let (convex, concave) = convexity(input, picks);
    super::guard::check(input, out, picks, r, convex, concave, tol)
}

/// Judge the result of cutting the corner of `input` at a vertex with the three distances `dist`: a tetrahedron of
/// volume `d1 d2 d3 sin(...) / 6` is removed, at most `d1 d2 d3 / 6` for a right-angled corner; the bound uses
/// three times that to cover skew corners.
pub fn check_vertex_cut(input: &Body, out: Body, dist: [f64; 3], tol: f64) -> Result<Body, BlendError> {
    if !enabled() {
        return Ok(out);
    }
    let (vi, vo) = check_solid(input, &out, tol)?;
    if vi > 0.0 {
        let slack = 1e-4 * vi;
        let dv = vo - vi;
        let bound = 3.0 * dist[0] * dist[1] * dist[2] / 6.0;
        if dv > slack || -dv > bound * 1.02 + slack {
            return Err(fail(format!("the volume changed by {dv:.6} but a corner cut can remove at most {bound:.6}")));
        }
    }
    Ok(out)
}
