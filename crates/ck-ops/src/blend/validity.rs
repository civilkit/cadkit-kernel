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

thread_local! {
    static BYPASS_FREE_FORM: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// For a test of what happens downstream of a result the free-form refusals would stop (the mesher on a body whose edge is off
/// its surface): lets such a result through on this thread, past the geometric refusal and the radius check. Nothing in the
/// engine calls it.
#[doc(hidden)]
pub fn bypass_free_form_validity_for_tests(on: bool) {
    BYPASS_FREE_FORM.with(|c| c.set(on));
}

/// Whether a test on this thread asked for the free-form refusals to let a result through.
pub(super) fn free_form_bypassed() -> bool {
    BYPASS_FREE_FORM.with(|c| c.get())
}

/// `CK_BLEND_GATE=0` switches the gate off (to compare an engine's raw results; native runs only).
fn enabled() -> bool {
    std::env::var_os("CK_BLEND_GATE").is_none_or(|v| v != "0")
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
    /// What the sections at the edges' own angles come to along them, corners left out: the order of the change to expect.
    pub usual: f64,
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
    let (mut total, mut add, mut remove, mut usual) = (0.0, 0.0, 0.0, 0.0);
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
        let half = 0.5 * info.alpha.min(std::f64::consts::PI - 0.05);
        usual += info.len * if matches!(spec, Spec::Fillet(..)) { r * r * (half.tan() - half) } else { 0.5 * d1 * d2 * (2.0 * half).sin() };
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
    Some(VolumeBounds { total, add: add + corners, remove: remove + corners, all_convex, all_concave, usual })
}

/// The exact volume change of a circular fillet of radius `r` on a selection whose every edge is a straight line between two
/// perpendicular planar faces, when every end of every edge is one of:
/// - a corner of three selected edges of one sense, mutually perpendicular (a sphere octant patch): the round is set back by
///   `r` there and the corner adds `r^3 (1 - pi/6)` (the cube of side `r` at the vertex minus the ball octant);
/// - a free end at one planar face the body ends at (the other two edges there unselected), square to the edge or leaning
///   away from square: the round runs on until that plane has cut all of its section. The section at offset `w` from the edge
///   ends `-(w . n) / (o . n)` past the vertex (`o` the edge's direction out past it, `n` the end face's outward normal), so
///   the end adds `-(n . W) / (o . n)`, `W = A c90 r (u1 + u2)` the section's first moment (`u1`, `u2` the in-face
///   directions away from the edge, `c90 = (10 - 3 pi) / (3 (4 - pi))`): `A c90 r tan(lean)` on a box end leaning by `lean`;
/// - a corner of two selected convex edges that share one face, the third edge there unselected, at an angle `theta` below
///   180 degrees in that face: the two rounds remove their union, which for one radius and walls square to the shared face is
///   their mitre on the bisector plane. Each round's section at offset `u` from its wall stops `u / tan(theta / 2)` short of the
///   vertex, so each edge loses `A c90 r / tan(theta / 2)` (the section's moment about the wall leg over the half angle's
///   tangent);
/// - with `startOffset` / `endOffset` on a single picked edge, the offset end: square, at the offset.
/// Along an edge the section is the square-corner round, `A = r^2 (1 - pi/4)` per unit length. Added for concave edges,
/// removed for convex ones. Everything here comes from the input's faces and the radius alone, independent of how the
/// builders made the result (their run-ons, clips and tool order), so a round that stops short of a leaning end face (a notch)
/// or keeps material inside one of two rounds at an acute corner is caught. `None` when the selection is outside that class,
/// or when a round's strip does not stay on its faces (a contact line off its face out to where the round ends, the cut of
/// the section off the end face, two parallel strips on one face closer than `2 r`: overlapping strips are crossing rounds,
/// whose volume this does not give).
pub fn exact_orthogonal_dv(b: &Body, picks: &[(String, String, Vec3)], spec: Spec, tol: f64) -> Option<f64> {
    use ck_geom::surface::Surface;
    let Spec::Fillet(r, FilletProfile::Circular) = spec else { return None };
    if !(r > 0.0) || !r.is_finite() {
        return None;
    }
    if super::rounds::EDGE_RADII.with(|c| c.borrow().as_ref().is_some_and(|v| v.iter().any(|&x| (x - r).abs() > 1e-12 * r))) {
        return None;
    }
    if super::rounds::corner_setback().is_some() {
        return None;
    }
    let partial = super::rounds::has_partial_offsets();
    // (the picks and the edges that continue them exactly: `affected` also takes an edge that turns off a pick by up to 5.7
    // degrees, the top edge of an end face leaning 85 degrees, which the rounds do not follow; the result is then judged
    // against the picked edges alone, and a build that did round such an edge is refused, not passed)
    let picked: Vec<EdgeId> = picks.iter().filter_map(|(fa, fb, at)| super::build::find_edge(b, fa, fb, *at)).collect();
    let sel: Vec<EdgeId> = affected(b, picks)
        .into_iter()
        .filter(|&x| {
            picked.contains(&x)
                || picked.iter().any(|&e| {
                    let (ee, xe) = (b.edge(e), b.edge(x));
                    [ee.v0, ee.v1].into_iter().filter(|v| *v == xe.v0 || *v == xe.v1).any(|v| away_dir(b, e, v).dot(away_dir(b, x, v)) < -1.0 + 1e-9)
                })
        })
        .collect();
    if sel.is_empty() || (partial && (sel.len() != 1 || picks.len() != 1)) {
        return None;
    }
    let is_plane = |f| matches!(b.face(f).surface, Surface::Plane { .. });
    let alive = |e: EdgeId| !b.edge_coedges(e).is_empty();
    let incident = |v: ck_topo::body::VertexId| -> Vec<EdgeId> { b.edge_ids().filter(|&e| alive(e) && (b.edge(e).v0 == v || b.edge(e).v1 == v)).collect() };
    let a_edge = r * r * (1.0 - std::f64::consts::FRAC_PI_4);
    let a_corner = r * r * r * (1.0 - std::f64::consts::PI / 6.0);
    let c90 = (10.0 - 3.0 * std::f64::consts::PI) / (3.0 * (4.0 - std::f64::consts::PI));
    // the section's first moment about either leg
    let moment = a_edge * c90 * r;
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
    let off_face = |f: ck_topo::body::FaceId, q: Vec3| crate::boolean::classify::point_in_face(b, f, q, ptol) == crate::boolean::classify::Where::Out;
    let mut dv = 0.0;
    let mut corners: Vec<ck_topo::body::VertexId> = vec![];
    for &e in &sel {
        let ed = b.edge(e);
        let cv = convex(e)?;
        let sg = if cv { -1.0 } else { 1.0 };
        let fs = b.edge_faces(e);
        let (p0, p1) = (b.vertex(ed.v0).p, b.vertex(ed.v1).p);
        let len = b.edge_length(e);
        let t = (p1 - p0) / len;
        // the in-face directions away from the edge (on a face square to the other: the other's normal, against it when convex)
        let us: [Vec3; 2] = [0, 1].map(|i| {
            let other = b.planar_normal(fs[1 - i]).normalize();
            if cv { -other } else { other }
        });
        // where the section ends at each end, measured from the vertex out past it: the corner line `ext[k][2]` and the
        // contact on face i `ext[k][i]` (negative: short of the vertex); and the section's end plane, when it is cut by one
        let mut ext = [[0.0f64; 3]; 2];
        let mut end_cuts: Vec<(ck_topo::body::FaceId, ck_topo::body::VertexId, Vec3, Vec3)> = vec![];
        let (off0, off1) = if partial { super::rounds::offsets_by_end(p0, p1, picks.first().map(|p| p.2)) } else { (0.0, 0.0) };
        for (k, v) in [ed.v0, ed.v1].into_iter().enumerate() {
            let off = if k == 0 { off0 } else { off1 };
            if off > 0.0 {
                // (the round stops square at the offset: its whole section ends there)
                ext[k] = [-off; 3];
                continue;
            }
            let inc = incident(v);
            if inc.len() != 3 {
                return None;
            }
            let picked: Vec<EdgeId> = inc.iter().copied().filter(|x| sel.contains(x)).collect();
            let od = -away_dir(b, e, v);
            match picked.len() {
                3 => {
                    if picked.iter().any(|&x| convex(x) != Some(cv)) {
                        return None;
                    }
                    let d: Vec<Vec3> = picked.iter().map(|&x| away_dir(b, x, v)).collect();
                    if (0..3).any(|i| d[i].dot(d[(i + 1) % 3]).abs() > 1e-9) {
                        return None;
                    }
                    ext[k] = [-r; 3];
                    if !corners.contains(&v) {
                        corners.push(v);
                        dv += sg * a_corner;
                    }
                }
                2 => {
                    // two convex rounds at a corner of the face they share, the third edge sharp
                    let x = picked.into_iter().find(|&x| x != e)?;
                    if !cv || convex(x) != Some(true) {
                        return None;
                    }
                    let fx = b.edge_faces(x);
                    let shared: Vec<ck_topo::body::FaceId> = fs.iter().copied().filter(|f| fx.contains(f)).collect();
                    let [c] = shared[..] else { return None };
                    let theta = away_dir(b, e, v).dot(away_dir(b, x, v)).clamp(-1.0, 1.0).acos();
                    if !(theta > 1f64.to_radians() && theta < 179f64.to_radians()) {
                        return None;
                    }
                    // (both turn about the shared face's normal, a convex corner of that face: the other edge leaves the vertex
                    // on the side of this edge's wall that the face lies on)
                    let ic = fs.iter().position(|&f| f == c)?;
                    if away_dir(b, x, v).dot(us[ic]) <= 0.0 {
                        return None;
                    }
                    let back = 1.0 / (0.5 * theta).tan();
                    // (the contact on the shared face stops at the bisector, r / tan(theta / 2) short of the vertex; the one on
                    // the wall, and the corner line, run to the vertex)
                    ext[k][ic] = -r * back;
                    dv += sg * -moment * back;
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
                    let [g] = ends[..] else { return None };
                    if !is_plane(g) {
                        return None;
                    }
                    let n = b.planar_normal(g).normalize();
                    let on = n.dot(od);
                    if on < 1.0 - 1e-9 {
                        // (leaning away from square: the body ends at this plane; one that leans over the material is not in
                        // the class)
                        if on <= 1e-6 {
                            return None;
                        }
                        for i in 0..2 {
                            ext[k][i] = -(us[i] * r).dot(n) / on;
                        }
                        dv += sg * -(n.dot((us[0] + us[1]) * moment)) / on;
                        end_cuts.push((g, v, od, n));
                    }
                }
                _ => return None,
            }
        }
        // the round's length along the corner line, and its contacts' extents
        let run = len + ext[0][2] + ext[1][2];
        if run < -ptol || (0..2).any(|i| len + ext[0][i] + ext[1][i] < -ptol) {
            return None;
        }
        dv += sg * a_edge * run.max(0.0);
        // the strip stays on each face: its contact line (r into the face, square to the edge) lies on the face from where the
        // round starts to where it ends
        for (i, &f) in fs.iter().enumerate() {
            let (s0, s1) = (-ext[0][i], len + ext[1][i]);
            for j in 0..=8 {
                let s = s0 + (s1 - s0) * j as f64 / 8.0;
                if off_face(f, p0 + t * s + us[i] * r) {
                    return None;
                }
            }
        }
        // where the end face cuts the section, the cut lies on the end face: the contacts', and the arc's between them
        for &(g, v, od, n) in &end_cuts {
            let pv = b.vertex(v).p;
            let on = n.dot(od);
            let ctr = (us[0] + us[1]) * r;
            for j in 0..=8 {
                let a = std::f64::consts::FRAC_PI_2 * j as f64 / 8.0;
                let w = ctr - (us[0] * a.cos() + us[1] * a.sin()) * r;
                if off_face(g, pv + w + od * (-w.dot(n) / on)) {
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
            e.params.push(("wall".into(), fmt_mm(t).to_string()));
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

/// A round or chamfer of convex edges takes material only behind the two faces of an edge and between the planes it ends on:
/// a vertex or edge point of the input on the other side of one of those planes, for every blended edge, belongs to
/// something else (a small boss standing on the face the edge ends on, inside the band: the tool runs a little past the end
/// and took the whole of it, leaving a valid solid) and must still be on the result. Judged when every affected edge is
/// convex (a concave one fills over what is near it); an edge with no plane to judge by allows everything.
fn lost_outside_the_blend(input: &Body, out: &Body, picks: &[(String, String, Vec3)], tol: f64) -> Option<BlendError> {
    let sel = affected(input, picks);
    // (point, outward normal) of every plane a blend of each edge stays behind
    let mut limits: Vec<Vec<(Vec3, Vec3)>> = vec![];
    for &e in &sel {
        let info = edge_info(input, e)?;
        if info.alpha <= 1e-3 {
            continue;
        }
        if !info.convex {
            return None;
        }
        let fs = input.edge_faces(e);
        let pm = input.edge_mid(e);
        let ed = input.edge(e);
        let plane = |f: ck_topo::body::FaceId| matches!(input.face(f).surface, Surface::Plane { .. }).then(|| input.planar_normal(f).normalize());
        let mut l: Vec<(Vec3, Vec3)> = fs.iter().filter_map(|&f| plane(f).map(|n| (pm, n))).collect();
        if matches!(ed.curve, Curve::Line { .. }) && l.len() == 2 {
            for v in [ed.v0, ed.v1] {
                let inc: Vec<EdgeId> = input.edge_ids().filter(|&x| !input.edge_coedges(x).is_empty() && (input.edge(x).v0 == v || input.edge(x).v1 == v)).collect();
                if inc.len() != 3 || inc.iter().any(|&x| x != e && sel.contains(&x)) {
                    continue;
                }
                let mut ends = vec![];
                for &x in &inc {
                    for f in input.edge_faces(x) {
                        if !fs.contains(&f) && !ends.contains(&f) {
                            ends.push(f);
                        }
                    }
                }
                let [g] = ends[..] else { continue };
                let Some(n) = plane(g) else { continue };
                let on = -away_dir(input, e, v).dot(n);
                if on.abs() > 1e-6 {
                    // (turned so that the edge is behind it: a floor the edge stands on faces the edge, not away from it)
                    l.push((input.vertex(v).p, n * on.signum()));
                }
            }
        }
        if l.is_empty() {
            return None;
        }
        limits.push(l);
    }
    if limits.is_empty() {
        return None;
    }
    let (lo, hi) = input.bbox();
    let eps = (100.0 * tol).max(1e-7 * (hi - lo).len() + 1e-9 * lo.len().max(hi.len()));
    let mut near: Option<(crate::contain::Containment, Vec<crate::bvh::Aabb>)> = None;
    for x in input.edge_ids().filter(|&x| !input.edge_coedges(x).is_empty()) {
        let ed = input.edge(x);
        // (a healed or imported edge may lie off its faces by its own tolerance)
        let eps = eps.max(2.0 * ed.tol);
        for k in 0..=4 {
            let q = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / 4.0);
            if limits.iter().any(|l| l.iter().all(|&(p, n)| (q - p).dot(n) <= eps)) {
                continue;
            }
            if out.vertex_ids().any(|v| out.vertex(v).p.dist(q) <= eps) {
                continue;
            }
            let (cs, boxes) = near.get_or_insert_with(|| {
                let cs = crate::contain::Containment::new(out, tol);
                let boxes = cs.faces().iter().map(|&f| crate::bvh::face_box(out, f)).collect();
                (cs, boxes)
            });
            let in_box = |b: &crate::bvh::Aabb| {
                q.x >= b.min.x - eps && q.x <= b.max.x + eps && q.y >= b.min.y - eps && q.y <= b.max.y + eps && q.z >= b.min.z - eps && q.z <= b.max.z + eps
            };
            if boxes.iter().enumerate().any(|(i, b)| in_box(b) && cs.face_nearest(i, q).is_some_and(|(d, _)| d <= eps)) {
                continue;
            }
            return Some(mismatch(format!(
                "the blend removed ({:.3}, {:.3}, {:.3}), which is not behind the faces of any blended edge: something standing next to the edge (a small boss or pin) would be lost",
                q.x, q.y, q.z
            )));
        }
    }
    None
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

/// The turn of the faces across an edge (in radians) from which it counts as sharp.
const SHARP: f64 = 0.02;

/// The middle of a picked edge of `input` that `out` still has as it was: its middle and its quarter points lie on edges of
/// `out` between the same two faces, which still turn there by the angle they did. For a result built some other way than by
/// blending `picks` of `input`, which the checks of that build say nothing about. A pick whose faces meet smoothly has
/// nothing to round, and one whose point is on no edge of `input` is not judged.
pub fn left_sharp(input: &Body, out: &Body, picks: &[(String, String, Vec3)]) -> Option<Vec3> {
    let on = |b: &Body, x: EdgeId, p: Vec3| {
        let ed = b.edge(x);
        crate::boolean::imprint::dist_in_range(&ed.curve, (ed.t0, ed.t1), p).1 <= 1e-6 * (1.0 + p.len())
    };
    picks.iter().find_map(|(fa, fb, at)| {
        let e = super::find::find_edge(input, fa, fb, *at).filter(|&e| on(input, e, *at))?;
        let turn = edge_info(input, e)?.alpha;
        if turn < SHARP {
            return None;
        }
        let ed = input.edge(e);
        let point = |k: f64| ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k);
        let stays = |p: Vec3| super::find::find_edge(out, fa, fb, p).is_some_and(|x| on(out, x, p) && edge_info(out, x).is_some_and(|i| (i.alpha - turn).abs() < SHARP));
        [0.5, 0.25, 0.75].into_iter().all(|k| stays(point(k))).then(|| point(0.5))
    })
}

/// Judge `out`, the result of blending `picks` of `input`, see the module notes.
pub fn check(input: &Body, out: Body, picks: &[(String, String, Vec3)], spec: Spec, tol: f64) -> Result<Body, BlendError> {
    // (the blend rebuilds the body: the tolerances the input recorded on its edges and corners, e.g. a shell's creases, carry over)
    let mut out = out;
    ck_topo::edit::carry_tols(input, &mut out);
    // (before the switch below: `CK_BLEND_GATE=0` looks at what the builders return unchecked, and this refusal is not a check of
    // the builders' structure but of the result's geometry, which no environment variable may waive)
    // a round along a free-form edge is a swept tool joined to the body across the seams of its patches: a result with an edge
    // off its surface or a face crossing itself (the join was made, but not to the tolerance of the patches it crosses) is no
    // valid solid, whatever its shell structure says
    // (judged where a face of the pick is a B-spline patch: the patches of a subdivision surface meet only to the tolerance
    // of their fit, and a tool joined across such a seam is the case this guards)
    let free_pick = picks.iter().any(|(a, b, at)| {
        super::find::find_edge(input, a, b, *at).is_some_and(|e| {
            !matches!(input.edge(e).curve, Curve::Line { .. } | Curve::Circle { .. } | Curve::Ellipse { .. })
                && input.edge_faces(e).iter().any(|&f| matches!(input.face(f).surface, Surface::BSpline(_)))
        })
    });
    if free_pick && !BYPASS_FREE_FORM.with(|c| c.get()) {
        let go = geometric_counts(&out, tol);
        if !go.is_empty() {
            let gi = geometric_counts(input, tol);
            for (code, n) in &go {
                if *n > gi.iter().find(|(c, _)| c == code).map_or(0, |x| x.1) {
                    let first = ck_check::validate(&out, tol).into_iter().find(|i| i.code == *code).map(|i| format!(" at {}: {}", i.entity, i.detail)).unwrap_or_default();
                    super::diag::dbg(&format!("check: free-form geometric count {code}: {n} against {} in the input{first}", gi.iter().find(|(c, _)| c == code).map_or(0, |x| x.1)));
                    return Err(fail(format!("the result of the round along the free-form edge is not a valid solid ({code}{first}: the blend does not join the faces it crosses to the tolerance of their seams)")));
                }
            }
        }
    }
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
    if let Some(e) = lost_outside_the_blend(input, &out, picks, tol) {
        return Err(e);
    }
    if matches!(spec, Spec::Fillet(_, FilletProfile::Circular)) {
        if let Some(e) = beyond_end_faces(input, &out, picks, spec, tol) {
            return Err(e);
        }
        if let Some(e) = corner_union_points(input, &out, picks, spec, tol) {
            return Err(e);
        }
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
            // (the builders make these rounds of exact planes, cylinders and spheres: 1e-6 of the change, and 1e-9 of the
            // volume for the integration. It was 1% of the change and 1e-4 of the volume, which passed a notch of 2.8% in
            // front of a leaning end face and 4% left inside the rounds of an acute corner. The volume term is more than the
            // whole change of a round of radius 0.1 on a large part, so the check cannot see an error there; a band of 1e-6
            // of the change alone, with 1e-12 of the volume for the exact integration, refused circular-pattern copies of a
            // round of radius 0.5 off by 1e-6 of the change, the rounding of the rotated copies' faces)
            let lim = 1e-6 * exact.abs() + 1e-9 * vi;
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
            // a body that came back all but unchanged (the boolean kept a sliver of the tool's face and lost the rest)
            if (convex || concave) && dv.abs() < 1e-3 * vb.usual && vb.usual > 1e-9 * vi {
                let v = |b: &Body| b.lump_ids().map(|l| ck_topo::mass::signed_volume(b, &lump_faces(b, l))).sum::<f64>();
                let dv2 = v(&out) - v(input);
                if dv2.abs() < 1e-3 * vb.usual {
                    return Err(fail(format!("the blend left the body as it was: its volume changed by {dv2:.6} where about {:.6} is expected", vb.usual)));
                }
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

/// A round that took material beyond the plane of the face its edge ends on. A convex straight round between two planes,
/// ending at a vertex of three edges where the body ends at one more plane leaning from square, removes material only
/// behind that plane (on the body's side of it): what the body has beyond the plane (a step that goes on past a short end
/// face) belongs to other faces and stays. Points of the input beyond the plane, in the wedge between the edge's faces out
/// to 1.5 times the round's setback and along the edge as far as the plane can cut its section, must still be in the result.
/// Nothing here comes from the builder: the plane, the wedge and the reach are the input's faces and the radius. Points
/// within two setbacks of another blended edge are left out (that edge's round may take them); at most 16 ends are looked
/// at, a body with more leaning ends is not judged here.
fn beyond_end_faces(input: &Body, out: &Body, picks: &[(String, String, Vec3)], spec: Spec, tol: f64) -> Option<BlendError> {
    use crate::boolean::classify::{Class, Solid};
    let r = super::rounds::EDGE_RADII.with(|c| c.borrow().as_ref().map(|v| v.iter().cloned().fold(spec.size(), f64::max))).unwrap_or(spec.size());
    let picked: Vec<EdgeId> = picks.iter().filter_map(|(fa, fb, at)| super::build::find_edge(input, fa, fb, *at)).collect();
    // (the picks themselves: `affected` also takes an edge turning up to 5.7 degrees off a pick, the top edge of an end face
    // leaning 85 degrees, which the rounds do not follow and which hid that end from this check)
    let sel = picked.clone();
    let seg = |e: EdgeId| (input.vertex(input.edge(e).v0).p, input.vertex(input.edge(e).v1).p);
    let seg_dist = |q: Vec3, (a, c): (Vec3, Vec3)| {
        let d = c - a;
        let t = if d.dot(d) > 0.0 { ((q - a).dot(d) / d.dot(d)).clamp(0.0, 1.0) } else { 0.0 };
        q.dist(a + d * t)
    };
    let (mut s_in, mut s_out): (Option<Solid>, Option<Solid>) = (None, None);
    let mut ends = 0;
    for &e in &picked {
        if !matches!(input.edge(e).curve, Curve::Line { .. }) {
            continue;
        }
        let fs = input.edge_faces(e);
        if fs.len() != 2 || fs.iter().any(|&f| !matches!(input.face(f).surface, Surface::Plane { .. })) {
            continue;
        }
        let Some(info) = edge_info(input, e) else { continue };
        if !info.convex || info.alpha < 1e-3 {
            continue;
        }
        // the setback of the round on each face, and the in-face directions away from the edge
        let setback = r / ((std::f64::consts::PI - info.alpha) / 2.0).tan();
        let (n0, n1) = (input.planar_normal(fs[0]).normalize(), input.planar_normal(fs[1]).normalize());
        let inface = |nf: Vec3, ng: Vec3| (ng - nf * ng.dot(nf)).try_normalize().map(|w| -w);
        let (Some(w0), Some(w1)) = (inface(n0, n1), inface(n1, n0)) else { continue };
        let ed = input.edge(e);
        for v in [ed.v0, ed.v1] {
            let inc: Vec<EdgeId> = input.edge_ids().filter(|&x| !input.edge_coedges(x).is_empty() && (input.edge(x).v0 == v || input.edge(x).v1 == v)).collect();
            if inc.len() != 3 || inc.iter().any(|&x| x != e && sel.contains(&x)) {
                continue;
            }
            let mut endf = vec![];
            for &x in &inc {
                for f in input.edge_faces(x) {
                    if !fs.contains(&f) && !endf.contains(&f) {
                        endf.push(f);
                    }
                }
            }
            let [g] = endf[..] else { continue };
            if !matches!(input.face(g).surface, Surface::Plane { .. }) {
                continue;
            }
            let od = -away_dir(input, e, v);
            let n = input.planar_normal(g).normalize();
            let on = od.dot(n);
            // (an end face the body ends at, leaning: `on` > 0, beyond its plane is outside; or a floor the edge stands on at
            // a slant, the body going on past it: `on` < 0, beyond its plane is the floor's material. Square ends are flush)
            if on.abs() <= 1e-6 || on.abs() >= 1.0 - 1e-9 {
                continue;
            }
            // (+1: past the plane is the side its normal points to; -1: the other side)
            let past = on.signum();
            ends += 1;
            if ends > 16 {
                return None;
            }
            let pv = input.vertex(v).p;
            let len = input.vertex(if v == ed.v0 { ed.v1 } else { ed.v0 }).p.dist(pv);
            // (the contacts lie a setback from the edge on each face: the plane has cut all of the section that far past
            // the vertex)
            let reach = setback * [w0, w1].iter().map(|w| -w.dot(n) / on).fold(0.0f64, f64::max);
            // (along the edge the samples crowd toward the plane, quadratically: a floor dug into by a tilted cap is cut only
            // a little way past it, 0.156 deep at r 3 on a 3 degree draft)
            // (the grid spans 1.5 setbacks across the section: the tool takes at most the section's depth,
            // `r - sqrt(r^2 - (r - y)^2)` at `y` from the edge, so a coarser grid stepped over a cut 0.5 r past the plane)
            let ext = 1.5 * setback;
            let others: Vec<(Vec3, Vec3)> = sel.iter().copied().filter(|&x| x != e).map(seg).collect();
            let eps = (1e3 * tol).max(1e-6 * (1.0 + pv.len()));
            // (across the section too the samples crowd toward each face, quadratically: a cut along a face, near the round's
            // contact where its section is thin, was 0.05 to 0.15 from the face)
            let sq = |i: usize, n: usize| ((i as f64 + 0.5) / n as f64).powi(2);
            for i in 0..16 {
                for j in 0..16 {
                    for k in -24i32..=24 {
                        if k == 0 {
                            continue;
                        }
                        let f = k as f64 / 24.0;
                        // (both ways along the edge: the section of a round on an edge leaning over its floor dips below the
                        // floor's plane on the edge's own side of the vertex, so a square cap there digs in short of the
                        // vertex; going back along the edge stops at half its length)
                        let s = if k > 0 { (reach + ext) * f * f } else { -(0.5 * len).min(reach + ext) * f * f };
                        let q = pv + w0 * (ext * sq(i, 16)) + w1 * (ext * sq(j, 16)) + od * s;
                        if past * (q - pv).dot(n) <= eps || others.iter().any(|&sg| seg_dist(q, sg) < ext) {
                            continue;
                        }
                        let si = s_in.get_or_insert_with(|| Solid::new(input, tol));
                        if !matches!(si.classify(q, Vec3::Z), Class::In) {
                            continue;
                        }
                        let so = s_out.get_or_insert_with(|| Solid::new(out, tol));
                        // (unless the majority of the classifier's rays say inside: the first decisive ray alone, up through
                        // the foot of a round on a floor, read a point of the floor as outside. Rays that split still refuse:
                        // a tool's faces left in the floor split them)
                        let gone = !matches!(so.classify(q, Vec3::Z), Class::In) && {
                            let (ins, outs) = so.ray_votes(q);
                            !(ins > outs + 1 || (outs == 0 && ins > 0))
                        };
                        if gone {
                            let d = past * (q - pv).dot(n);
                            super::diag::dbg(&format!("check: material beyond the end face taken at {q:?}, {d} past its plane"));
                            return Some(BlendError::detail(
                                "blendUnsupported",
                                &format!(
                                    "the round would take material beyond the plane of the face its edge ends on, at ({:.3}, {:.3}, {:.3}), {d:.4} past it: the body goes on there, beyond a leaning end face or in the floor its edge stands on at a slant",
                                    q.x, q.y, q.z
                                ),
                            ));
                        }
                    }
                }
            }
        }
    }
    None
}

/// Whether the round of radius `r` on the straight convex edge through `p0` along `d` between planes of outward normals
/// `n1`, `n2`, taken as running on without end, takes `q`: in the wedge of the faces, inside the kite of the edge, the two
/// contacts and the ball's centre in the section, outside the ball.
fn round_takes(q: Vec3, p0: Vec3, d: Vec3, n1: Vec3, n2: Vec3, r: f64) -> bool {
    let w = q - p0;
    let v = w - d * w.dot(d);
    if n1.dot(v) > 0.0 || n2.dot(v) > 0.0 {
        return false;
    }
    let c = (n1 + n2) * (-r / (1.0 + n1.dot(n2)));
    if (v - c).len() <= r {
        return false;
    }
    let (t1, t2) = (c + n1 * r, c + n2 * r);
    let mid = (t1 + t2 + c) * (1.0 / 3.0);
    let same_side = |a: Vec3, b: Vec3, p: Vec3| (b - a).cross(p - a).dot((b - a).cross(mid - a)) >= 0.0;
    same_side(t1, c, v) && same_side(c, t2, v)
}

/// Two picked convex straight rounds at a corner (a vertex of three edges between planes, the third edge not picked), of
/// one radius or two: near the corner the body is the input less the union of the two rounds, each taken as running on
/// along its edge without end. Judged point by point (40 x 12 x 12) over each round's section (out to 1.2 setbacks) along each edge, out
/// to where the other round's spring line crosses it and 2 r more (and 2 r short of either edge's far end; no point within
/// 1.5 r, or 1.5 times its own round's setback, of another pick), skipping points within 1% of the smaller radius of where the union changes. From the input's
/// faces and the radii alone. Cut one after the other, the second round's tool
/// stopped `r + 1` past its edge's end on the first round's spring line, far from an obtuse corner: 5.1 mm3 of the second
/// round stood inside the union at 170 degrees with radii 2 and 2.002, with no warning (per-edge radii have no exact
/// volume).
fn corner_union_points(input: &Body, out: &Body, picks: &[(String, String, Vec3)], spec: Spec, tol: f64) -> Option<BlendError> {
    use crate::boolean::classify::{Class, Solid};
    let picked: Vec<EdgeId> = picks.iter().filter_map(|(fa, fb, at)| super::build::find_edge(input, fa, fb, *at)).collect();
    if picked.len() != picks.len() || picked.len() < 2 {
        return None;
    }
    let radii: Vec<f64> = match super::rounds::EDGE_RADII.with(|c| c.borrow().clone()) {
        None => vec![spec.size(); picked.len()],
        Some(v) if v.len() == picked.len() => v,
        Some(_) => return None,
    };
    let line_planes = |e: EdgeId| -> Option<(Vec3, Vec3)> {
        if !matches!(input.edge(e).curve, Curve::Line { .. }) {
            return None;
        }
        let fs = input.edge_faces(e);
        if fs.len() != 2 || fs.iter().any(|&f| !matches!(input.face(f).surface, Surface::Plane { .. })) {
            return None;
        }
        let i = edge_info(input, e)?;
        (i.convex && i.alpha > 1e-3).then(|| (input.planar_normal(fs[0]).normalize(), input.planar_normal(fs[1]).normalize()))
    };
    let seg = |e: EdgeId| (input.vertex(input.edge(e).v0).p, input.vertex(input.edge(e).v1).p);
    let seg_dist = |q: Vec3, (a, c): (Vec3, Vec3)| {
        let d = c - a;
        let t = if d.dot(d) > 0.0 { ((q - a).dot(d) / d.dot(d)).clamp(0.0, 1.0) } else { 0.0 };
        q.dist(a + d * t)
    };
    let (mut s_in, mut s_out): (Option<Solid>, Option<Solid>) = (None, None);
    let mut corners = 0;
    for (i, &a) in picked.iter().enumerate() {
        for (j, &c) in picked.iter().enumerate().skip(i + 1) {
            let (ea, ec) = (input.edge(a), input.edge(c));
            let Some(v) = [ea.v0, ea.v1].into_iter().find(|&v| ec.v0 == v || ec.v1 == v) else { continue };
            let inc: Vec<EdgeId> = input.edge_ids().filter(|&x| !input.edge_coedges(x).is_empty() && (input.edge(x).v0 == v || input.edge(x).v1 == v)).collect();
            if inc.len() != 3 || inc.iter().any(|&x| x != a && x != c && picked.contains(&x)) {
                continue;
            }
            let (Some((a1, a2)), Some((c1, c2))) = (line_planes(a), line_planes(c)) else { continue };
            let (ra, rc) = (radii[i], radii[j]);
            let pv = input.vertex(v).p;
            // (a convex corner of the face the two edges share: each edge leaves the vertex on the material's side of the
            // other edge's wall. At a reflex corner the rounds meet in a mitre, not in the union of rounds running on)
            let (fa, fc) = (input.edge_faces(a), input.edge_faces(c));
            let Some(&shared) = fa.iter().find(|f| fc.contains(f)) else { continue };
            let (Some(&wa), Some(&wc)) = (fa.iter().find(|&&f| f != shared), fc.iter().find(|&&f| f != shared)) else { continue };
            let (awa, awc) = (away_dir(input, a, v), away_dir(input, c, v));
            if awc.dot(input.planar_normal(wa).normalize()) > -1e-9 || awa.dot(input.planar_normal(wc).normalize()) > -1e-9 {
                continue;
            }
            let rmax = ra.max(rc);
            let (la, lc) = (seg(a), seg(c));
            let (awa_n, awc_n) = (awa.normalize(), awc.normalize());
            // (along each edge out to where the other round's spring line crosses it, `r / sin(phi)` for the edges `phi`
            // apart, and 2 r more; across each round's section out to 1.2 times its setback)
            let sin_phi = awa_n.cross(awc_n).len().max(0.05);
            let lmin = la.0.dist(la.1).min(lc.0.dist(lc.1));
            // (not within 2 r of an edge's far end, where its round ends on another face)
            let reach = (rmax / sin_phi + 2.0 * rmax).min(lmin - 2.0 * rmax);
            // A corner of one radius is exact without this check (the rounds meet in their mitre); a corner of two radii
            // that it cannot judge is refused, not passed: a short second edge at an obtuse corner kept up to 3 mm3 of its
            // round (170 degrees, edge 6 long, radii 2 and 2.002) with no warning
            let unequal = (ra - rc).abs() > 1e-9 * rmax;
            let unjudged = |why: &str| {
                super::diag::dbg(&format!("check: corner of two rounds at {pv:?} not judged: {why}"));
                BlendError::detail(
                    "blendUnsupported",
                    &format!(
                        "at the corner ({:.3}, {:.3}, {:.3}) rounds of radius {ra} and {rc} meet, and {why}: a corner of rounds of unequal radii is built only where it can be checked; give its two edges one radius",
                        pv.x, pv.y, pv.z
                    ),
                )
            };
            if reach < 2.0 * rmax {
                if unequal {
                    return Some(unjudged(&format!("an edge there ({lmin:.3} long) is too short to check the corner independently")));
                }
                continue;
            }
            corners += 1;
            if corners > 24 {
                if unequal {
                    return Some(unjudged("the fillet has more corners than are checked (24)"));
                }
                continue;
            }
            let (da, dc) = ((la.1 - la.0).normalize(), (lc.1 - lc.0).normalize());
            // (the other picks, each with how far its own round can reach from its edge: 1.5 times its setback, or 2 r
            // off two planes; a point within that, or within 1.5 r of the pair's larger radius, may be taken by it)
            let others: Vec<((Vec3, Vec3), f64)> = picked
                .iter()
                .enumerate()
                .filter(|&(_, &x)| x != a && x != c)
                .map(|(k, &x)| {
                    let ro = radii[k];
                    let reach_o = match line_planes(x) {
                        Some((n1, n2)) => {
                            let cn = n1.dot(n2).clamp(-1.0, 1.0);
                            1.5 * ro * ((1.0 - cn) / (1.0 + cn).max(1e-12)).sqrt()
                        }
                        None => 2.0 * ro,
                    };
                    (seg(x), reach_o.max(1.5 * rmax))
                })
                .collect();
            let union = |q: Vec3| round_takes(q, pv, da, a1, a2, ra) || round_takes(q, pv, dc, c1, c2, rc);
            let h = 0.01 * ra.min(rc);
            let axes = [Vec3::X, Vec3::Y, Vec3::Z];
            let inface = |nf: Vec3, ng: Vec3| (ng - nf * ng.dot(nf)).try_normalize().map(|w| -w);
            for (along, n1, n2, r) in [(awa_n, a1, a2, ra), (awc_n, c1, c2, rc)] {
                let (Some(w1), Some(w2)) = (inface(n1, n2), inface(n2, n1)) else { continue };
                // (`r tan(alpha / 2)` for the faces' normals `alpha` apart: r on a square edge)
                let cn = n1.dot(n2).clamp(-1.0, 1.0);
                let setback = r * ((1.0 - cn) / (1.0 + cn).max(1e-12)).sqrt();
                let ext = 1.2 * setback;
                let (kt, ks) = (40, 12);
                for it in 0..kt {
                    for ia in 0..ks {
                        for ib in 0..ks {
                            let q = pv + along * (reach * (it as f64 + 0.5) / kt as f64) + w1 * (ext * (ia as f64 + 0.5) / ks as f64) + w2 * (ext * (ib as f64 + 0.5) / ks as f64);
                            if others.iter().any(|&(sg, ro)| seg_dist(q, sg) < ro) {
                                continue;
                            }
                            let u = union(q);
                            if axes.iter().any(|&x| union(q + x * h) != u || union(q - x * h) != u) {
                                continue;
                            }
                            let si = s_in.get_or_insert_with(|| Solid::new(input, tol));
                            if !matches!(si.classify(q, Vec3::Z), Class::In) {
                                continue;
                            }
                            let so = s_out.get_or_insert_with(|| Solid::new(out, tol));
                            let kept = matches!(so.classify(q, Vec3::Z), Class::In);
                            // (confirmed by the majority of the classifier's rays: its first decisive ray alone read a
                            // point 0.5 inside the mitre of a box's square corner as outside; a point the rays split on
                            // is not judged, and at a corner of two radii that refuses the corner)
                            let kept = if kept == u {
                                let (ins, outs) = so.ray_votes(q);
                                let (vin, vout) = (ins > outs + 1 || (outs == 0 && ins > 0), outs > ins + 1 || (ins == 0 && outs > 0));
                                if !vin && !vout {
                                    if unequal {
                                        return Some(unjudged(&format!("the body could not be classified at ({:.3}, {:.3}, {:.3})", q.x, q.y, q.z)));
                                    }
                                    continue;
                                }
                                vin
                            } else {
                                kept
                            };
                            if kept == u {
                                let what = if u { "material the two rounds take is left in the body" } else { "material outside both rounds is taken" };
                                super::diag::dbg(&format!("check: corner of two rounds at {pv:?}: {what} at {q:?}"));
                                return Some(mismatch(format!(
                                    "at the corner ({:.3}, {:.3}, {:.3}) where two rounds of radius {ra} and {rc} meet, {what} at ({:.3}, {:.3}, {:.3}): the body there must be the input less the union of the two rounds",
                                    pv.x, pv.y, pv.z, q.x, q.y, q.z
                                )));
                            }
                        }
                    }
                }
            }
        }
    }
    None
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
