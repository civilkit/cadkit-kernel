//! Rolling-ball fillets along chains of free-form edges (B-spline,
//! revolution ... faces; spline intersection edges).
//!
//! The ball centre is solved per station along the edge (Newton on the two
//! signed face distances and the plane through the edge point normal to the
//! edge tangent), giving contact curves `A` (on face 1) and `B` (face 2) and
//! the circular cross-section between them. The blend is built as a
//! boolean TOOL like the analytic fillets in `build.rs`: a closed shell
//! swept along the chain with the section polygon
//!
//! ```text
//!   A --arc--> B --> B2 --> Q --> A2 --> A
//! ```
//!
//! (`B2`/`A2` leave the faces along their normals at the contact curves, `Q`
//! is the polygon corner beyond the edge), concave edges UNION the tool
//! (legs run into the material), convex ones CUT it (legs run out of the
//! body). The blend surface and contact legs are tensor-product cubic
//! B-spline fits through the stations that share one parameterisation, so
//! the tool's shared edges coincide exactly. The tool's blend patch is
//! tangent to the two faces along `A`/`B`, which surface/surface
//! intersection cannot resolve, so the imprint is told those curves
//! directly ([`crate::boolean::imprint::PairHook`]).
//!
//! Chain ends: a convex chain's tool is extended past the end by a margin
//! (it pierces the neighbouring face); a concave chain ends flush on a planar
//! neighbour (the end section is projected onto that plane). One G1 chain is
//! one blend face `B<k>` (k = first selected edge of the chain).
//! Closed rings and branching selections are `blendUnsupported`.

use super::build::{apply_tool_hooked, apply_tool_hooked_ring, find_edge};
use super::BlendError;
use crate::boolean::Op;
use ck_geom::curve::Curve;
use ck_geom::fit::{averaged_knots, interpolate_with};
use ck_geom::nurbs::bspline::BSplineCurve;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::surface::Surface;
use ck_geom::curve2::Curve2;
use ck_geom::{Vec2, Vec3};
use crate::surfacing::knit::BodyExt;
use ck_topo::body::{Body, EdgeId, FaceId, FaceName, VertexId};
use super::diag::{dbg, failed, failed_hint, unsupported, unsupported_hint};
use super::model::{Link, Sec, Station, NT, NV};

/// Welding tolerance of the imprint: the trimmed faces' boundary edges are
/// only accurate to about this much against their surfaces.
pub(super) const FF_TOL: f64 = 1e-3;
/// Contact-curve fit tolerance between stations.
pub(super) const FIT_TOL: f64 = 1.2e-5;

/// User-facing hint when the rolling ball cannot be placed on a blade-root chain: the dihedral is too
/// shallow (a sharp trailing edge, a large radius) for the ball to touch both faces.
const BALL_HINT: &str = "try a smaller fillet radius; near a sharp or nearly tangent trailing edge the ball cannot touch both faces, so give the edge a small blunt width or use a smaller radius";

/// Does the (face, face, edge) combination fall outside the analytic fillet
/// builder (so the free-form path must handle it)?
pub fn needs_freeform(b: &Body, e: EdgeId) -> bool {
    let ed = b.edge(e);
    if !matches!(ed.curve, Curve::Line { .. } | Curve::Circle { .. }) {
        return true;
    }
    // a straight edge needs a plane on both sides for the analytic extruded tool (a plane meeting a cylinder or cone along
    // a generator has no analytic section in the line builder)
    if matches!(ed.curve, Curve::Line { .. }) && b.edge_faces(e).iter().any(|&f| !matches!(b.face(f).surface, Surface::Plane { .. })) {
        return true;
    }
    // a circle between a ball centred on its axis and a coaxial plane, cylinder or ball (a rod standing in a ball) is analytic:
    // the rolling ball's section is solved in the meridian plane (`analytic::sphere_section`)
    let fs = b.edge_faces(e);
    if let (Curve::Circle { .. }, Some((c, axis, rad))) = (&ed.curve, ed.curve.circle_info()) {
        let axis = axis.normalize();
        let coaxial_ball = |f: FaceId| matches!(&b.face(f).surface, Surface::Sphere { frame, .. } if (frame.o - c).cross(axis).len() < 1e-7 * (1.0 + rad));
        let coaxial_other = |f: FaceId| match &b.face(f).surface {
            Surface::Plane { frame } => frame.z.cross(axis).len() < 1e-9,
            Surface::Cylinder { frame, .. } => frame.z.cross(axis).len() < 1e-9 && (frame.o - c).cross(axis).len() < 1e-7 * (1.0 + rad),
            Surface::Sphere { .. } => coaxial_ball(f),
            _ => false,
        };
        if fs.len() == 2 && fs.iter().any(|&f| coaxial_ball(f)) && fs.iter().all(|&f| coaxial_other(f)) && concave_circle(b, e, [fs[0], fs[1]]) {
            return false;
        }
    }
    fs.iter().any(|&f| !matches!(b.face(f).surface, Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. }))
}

/// Is the circle edge `e` between `faces` a concave one (the material wraps past a half turn there)? The test of the analytic
/// builder: the direction into the first face, against the second face's outward normal.
fn concave_circle(b: &Body, e: EdgeId, faces: [FaceId; 2]) -> bool {
    let ed = b.edge(e);
    let t = 0.5 * (ed.t0 + ed.t1);
    let p = ed.curve.eval(t);
    let Some(co) = b.edge_coedges(e).into_iter().find(|&c| b.coedge_face(c) == faces[0]) else { return false };
    let d = ed.curve.tangent(t).normalize();
    let tdir = if b.coedge(co).rev { -d } else { d };
    let n = |f: FaceId| {
        let (u, v) = b.face(f).surface.closest_param(p);
        b.outward_normal(f, u, v).normalize()
    };
    let (n1, n2) = (n(faces[0]), n(faces[1]));
    n1.cross(tdir).dot(n2) >= 0.0
}

#[derive(Clone)]
struct Node {
    li: usize,
    s: f64,
    st: Station,
}

struct Ctx<'a> {
    b: &'a Body,
    links: Vec<Link>,
    /// Distinct faces on each side of the chain (the foot of the ball centre
    /// may lie on a neighbouring face of the same G1 skin).
    set1: Vec<FaceId>,
    /// A foot at a seam is solved as the contact of a ball on a crease (only in the build on the wider set of patches).
    crease: bool,
    set2: Vec<FaceId>,
    r: f64,
    /// +1 concave (ball outside the material), -1 convex.
    sg: f64,
}

/// A screw (twisted extrude) face's surface with its profile range padded by `pad` each side: the ball of a chain end
/// that runs on past the face's boundary (the tool's end extension) is still carried by the same surface there, where
/// the foot of the finite patch would clamp to its boundary and the contact would leave the surface.
fn padded_screw(sf: &Surface, pad: f64) -> Option<Surface> {
    match sf {
        Surface::Screw { profile, axis_o, axis, rise, urange: (u0, u1), vrange: (v0, v1) } => {
            // (along the axis too: a ball near the end of a vertical edge has its foot a little past the face's last turn)
            let pu = if rise.abs() > 1e-12 { pad / rise.abs() } else { 0.0 };
            Some(Surface::Screw { profile: profile.clone(), axis_o: *axis_o, axis: *axis, rise: *rise, urange: (u0 - pu, u1 + pu), vrange: (v0 - pad, v1 + pad) })
        }
        _ => None,
    }
}

fn foot(b: &Body, f: FaceId, q: Vec3) -> Option<(Vec3, Vec3)> {
    let sf = &b.face(f).surface;
    let (u, v, pt) = sf.closest_point(q);
    let n = b.outward_normal(f, u, v).try_normalize()?;
    Some((pt, n))
}

thread_local! {
    /// Chain ends (their vertices) where the round goes on along a tangent edge that another tool of the same feature has
    /// already rounded (the arc where a corner round meets a floor, between the floor rounds on either side, `mixed.rs`). With
    /// a plane `(o, n)` (`n` towards the chain): the tool runs on a little past the end and is cut by that plane, where the
    /// other tool was cut (the exact joint, `ends::spring_line_junction`: the straight round's section square to its edge where
    /// the ball touches the corner round's spring line; or the plane through that spring line square to the wall). Without
    /// one: the tool ends flush in its own end section.
    pub(super) static FLUSH_SECTION_ENDS: std::cell::RefCell<Vec<(Vec3, Option<(Vec3, Vec3)>)>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// The [`FLUSH_SECTION_ENDS`] entry of the chain end at `p`: `None` when it is not one, `Some(plane)` when it is.
fn flush_section_end(p: Vec3) -> Option<Option<(Vec3, Vec3)>> {
    FLUSH_SECTION_ENDS.with(|c| c.borrow().iter().find(|(q, _)| q.dist(p) <= 1e-6 * (1.0 + p.len())).map(|x| x.1))
}

thread_local! {
    /// The ball's feet are looked for on the faces of the station's link and its neighbours only (set by `mixed.rs` for the
    /// whole concave chain round a tower foot).
    pub(super) static LOCAL_FEET: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

thread_local! {
    /// `trim_tool` cuts a strip at every crossing of the plane, not the first only (set with [`LOCAL_FEET`] for a tower
    /// foot's chain).
    pub(super) static MULTI_CUT: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

thread_local! {
    /// Last foot parameters per face (warm starts for the next station) and
    /// each face's bounding box (candidates farther than the ball radius
    /// from a face's box are skipped).
    static HINTS: std::cell::RefCell<std::collections::HashMap<u32, (f64, f64, Vec3)>> = Default::default();
    static BOXES: std::cell::RefCell<std::collections::HashMap<u32, crate::bvh::Aabb>> = Default::default();
    static REACH: std::cell::Cell<f64> = const { std::cell::Cell::new(1.0) };
}

/// Drops the warm starts of the faces of `b` that are B-splines closing on themselves (in u or v, no declared period): a start
/// left by a far node can sit on the other side of the closure.
fn forget_closed_spline_hints(b: &Body) {
    HINTS.with(|m| {
        m.borrow_mut().retain(|&k, _| {
            if k as usize >= b.faces.len() {
                return true;
            }
            let sf = &b.face(FaceId(k)).surface;
            let Surface::BSpline(_) = sf else { return true };
            let ((u0, u1), (v0, v1)) = sf.domain();
            if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite()) {
                return true;
            }
            let tol = 1e-6 * (1.0 + sf.eval(u0, v0).len());
            let ks = [0.0, 0.3, 0.7, 1.0];
            let cu = sf.periods().0.is_none() && ks.iter().all(|&k| sf.eval(u0, v0 + (v1 - v0) * k).dist(sf.eval(u1, v0 + (v1 - v0) * k)) <= tol);
            let cv = sf.periods().1.is_none() && ks.iter().all(|&k| sf.eval(u0 + (u1 - u0) * k, v0).dist(sf.eval(u0 + (u1 - u0) * k, v1)) <= tol);
            !(cu || cv)
        })
    });
}

fn foot_hint(b: &Body, f: FaceId, q: Vec3) -> Option<(Vec3, Vec3)> {
    let reach = REACH.with(|r| r.get());
    let bx = BOXES.with(|m| *m.borrow_mut().entry(f.idx() as u32).or_insert_with(|| crate::bvh::face_box(b, f)));
    if !bx.padded(2.5 * reach + 0.05 * bx.diagonal()).contains(q) {
        return None;
    }
    let padded = padded_screw(&b.face(f).surface, 3.0 * reach);
    let sf = padded.as_ref().unwrap_or(&b.face(f).surface);
    let h = HINTS.with(|m| m.borrow().get(&(f.idx() as u32)).copied());
    let (u, v, pt) = match h {
        Some((hu, hv, hq)) if hq.dist(q) < 6.0 * reach => sf.closest_point_near(q, (hu, hv)),
        _ => sf.closest_point(q),
    };
    HINTS.with(|m| m.borrow_mut().insert(f.idx() as u32, (u, v, pt)));
    let n = b.outward_normal(f, u, v).try_normalize()?;
    Some((pt, n))
}

fn foot_set(b: &Body, fs: &[FaceId], q: Vec3) -> Option<(Vec3, Vec3)> {
    struct Foot {
        d: f64,
        f: FaceId,
        pt: Vec3,
        n: Vec3,
        plane: bool,
        inside: bool,
    }
    let plane = |f: FaceId| matches!(b.face(f).surface, ck_geom::surface::Surface::Plane { .. });
    if fs.len() < 2 || fs.iter().all(|&f| plane(f)) {
        let mut best: Option<(f64, Vec3, Vec3)> = None;
        for (pt, n) in fs.iter().filter_map(|&f| foot_hint(b, f, q)) {
            let d = pt.dist(q);
            if best.is_none_or(|x| d < x.0) {
                best = Some((d, pt, n));
            }
        }
        return best.map(|x| (x.1, x.2));
    }
    let mut feet: Vec<Foot> = vec![];
    for &f in fs {
        if let Some((pt, n)) = foot_hint(b, f, q) {
            let inside = crate::boolean::classify::point_in_face(b, f, pt, 1e-6 * (1.0 + pt.len())) != crate::boolean::classify::Where::Out;
            feet.push(Foot { d: pt.dist(q), f, pt, n, plane: plane(f), inside });
        }
    }
    // (the first of equals)
    let least = |of: &dyn Fn(&Foot) -> bool| feet.iter().filter(|x| of(x)).fold(None::<&Foot>, |m, x| if m.is_none_or(|y| x.d < y.d) { Some(x) } else { m });
    let near = least(&|_| true)?;
    // (a foot on a plane of the set outside that face, the plane carried on past a wall's edge where the wall rolls on into
    // a curved face of the set, loses to the curved face's foot when that one lies inside its face: nearer, it would pull
    // the centre off the curved face, and the Newton step swings between the two)
    let pick = if feet.iter().any(|x| !x.plane && x.inside) {
        least(&|x| x.inside)
    } else if !near.inside {
        // (a flat wall the ball is on, where the nearest foot is past the edge of its own face: the cylinder of a wide corner
        // round carried on curls round the ball, nearer than the wall it runs smoothly into; the plane of the wall beyond an
        // inner corner carried on passes through the material, and the ball is before it on the one side and behind the wall
        // on the other. Any other foot, as at a station run on past a chain end, is kept)
        let before = |x: &Foot| (q - x.pt).dot(x.n) >= 0.0;
        least(&|x| x.inside && (before(x) != before(near) || !near.plane && runs_into(b, near.f, x.f)))
    } else {
        None
    };
    let x = pick.unwrap_or(near);
    Some((x.pt, x.n))
}

/// Whether the face `f` runs smoothly into the plane `g`: an edge of both where their normals agree.
fn runs_into(b: &Body, f: FaceId, g: FaceId) -> bool {
    b.face_edges(g).into_iter().any(|e| {
        b.edge_faces(e).contains(&f) && foot(b, f, b.edge_mid(e)).is_some_and(|(_, n)| n.dot(b.planar_normal(g).normalize()) > 1.0 - 1e-5)
    })
}

/// Diagnostic for a `foot_set` miss (only called behind `CK_BLEND_DEBUG`): for
/// every face of the set, the closest point distance, whether the ball centre
/// lies in the padded face box and the outward normal there.
fn explain_foot(b: &Body, fs: &[FaceId], q: Vec3) -> String {
    let reach = REACH.with(|r| r.get());
    let mut s = format!("c=({:.4},{:.4},{:.4})", q.x, q.y, q.z);
    for &f in fs {
        let bx = crate::bvh::face_box(b, f);
        let inside = bx.padded(2.5 * reach + 0.05 * bx.diagonal()).contains(q);
        let sf = &b.face(f).surface;
        let (u, v, pt) = sf.closest_point(q);
        let n = b.outward_normal(f, u, v).try_normalize();
        s += &format!(
            " | {} d={:.3e} box={} n={}",
            b.face_id_str(f),
            pt.dist(q),
            if inside { "in" } else { "OUT" },
            match n {
                Some(x) => format!("({:.2},{:.2},{:.2})", x.x, x.y, x.z),
                None => "NULL".into(),
            }
        );
    }
    s
}

/// Diagnostic for `CK_BLEND_DEBUG`: which face of the set the foot came from and
/// at which `(u, v)`, so a foot that jumps faces or sits on a face boundary is visible.
fn foot_verbose(b: &Body, fs: &[FaceId], q: Vec3) -> String {
    let mut best = f64::INFINITY;
    let mut parts: Vec<(FaceId, f64, f64, f64, Option<Vec3>)> = vec![];
    for &f in fs {
        let sf = &b.face(f).surface;
        let (u, v, pt) = sf.closest_point(q);
        let n = b.outward_normal(f, u, v).try_normalize();
        let d = pt.dist(q);
        if d < best {
            best = d;
        }
        parts.push((f, u, v, d, n));
    }
    parts
        .into_iter()
        .map(|(f, u, v, d, n)| {
            format!(
                "{} d={:.4} uv=({:.3},{:.3}){} n={}",
                b.face_id_str(f),
                d,
                u,
                v,
                if d <= best + 1e-9 { "*" } else { " " },
                n.map(|x| format!("({:.2},{:.2},{:.2})", x.x, x.y, x.z)).unwrap_or_else(|| "NULL".into()),
            )
        })
        .collect::<Vec<_>>()
        .join(" | ")
}

/// Signed distance to the nearest face of the set (the `foot_set` pick), as
/// `(dist, face, closest point, normal)`. Positive means `q` is outside the solid there.
fn signed_dist_set(b: &Body, fs: &[FaceId], q: Vec3) -> Option<(f64, FaceId, Vec3, Vec3)> {
    let mut best: Option<(f64, FaceId, Vec3, Vec3)> = None;
    for &f in fs {
        if let Some((pt, n)) = foot(b, f, q) {
            let d = pt.dist(q);
            if best.as_ref().is_none_or(|x| d < x.0) {
                best = Some((d, f, pt, n));
            }
        }
    }
    best
}

/// Decisive ground truth (behind `CK_BLEND_DEBUG`): sample the hub-offset cylinder
/// (the locus of ball centres exactly `r` from the hub) around `p` and find where
/// the blade is also `r` away, with NO plane constraint. If such a point exists but
/// not in the normal plane, the plane constraint is the culprit (cause 4); if none
/// exists, `r` is too large for the local geometry (cause 3).
fn probe_centre_cyl(b: &Body, set1: &[FaceId], set2: &[FaceId], r: f64, p: Vec3) -> String {
    let Some((o, ax, cr)) = set1.iter().find_map(|&f| match &b.face(f).surface {
        Surface::Cylinder { frame, r } => Some((frame.o, frame.z, *r)),
        _ => None,
    }) else {
        return "no cylinder in set1".into();
    };
    let rad = (p - o) - ax * (p - o).dot(ax);
    let Some(e2) = rad.try_normalize() else { return "p on the axis".into() };
    let e3 = ax.cross(e2);
    let z0 = (p - o).dot(ax);
    let (nr, nz) = (100usize, 50usize);
    let (arange, zrange) = (0.6f64, 4.0 * r);
    let mut best = (f64::INFINITY, 0.0, 0.0, 0.0);
    for i in 0..=nr {
        let dphi = -arange + 2.0 * arange * (i as f64) / (nr as f64);
        for j in 0..=nz {
            let dz = -zrange + 2.0 * zrange * (j as f64) / (nz as f64);
            let c = o + e2 * ((cr + r) * dphi.cos()) + e3 * ((cr + r) * dphi.sin()) + ax * (z0 + dz);
            if let Some((d2, _, _, _)) = signed_dist_set(b, set2, c) {
                let g = (d2 - r).abs();
                if g < best.0 {
                    best = (g, dphi, dz, c.dist(p));
                }
            }
        }
    }
    format!(
        "hub-offset cylinder probe: min|d2-r|={:.3e} at dphi={:.3}rad dz={:.3} |c-p|={:.4}",
        best.0, best.1, best.2, best.3
    )
}

/// Ground truth for a failed station (behind `CK_BLEND_DEBUG`): sample the normal
/// plane `(p, t)` on a grid and find where both face sets are `sg*r` away, so it is
/// visible whether the ball fits there at all. Returns the best residual found.
fn probe_centre(b: &Body, set1: &[FaceId], set2: &[FaceId], sg: f64, r: f64, p: Vec3, t: Vec3) -> String {
    let tn = t.try_normalize().unwrap_or(Vec3::Z);
    let a1 = if tn.x.abs() < 0.9 { tn.cross(Vec3::X) } else { tn.cross(Vec3::Y) };
    let a1 = a1.try_normalize().unwrap_or(Vec3::X);
    let a2 = tn.cross(a1).try_normalize().unwrap_or(Vec3::Y);
    let (n, span) = (100usize, 6.0 * r);
    let mut best = (f64::INFINITY, 0.0, 0.0, 0.0);
    let mut hits = 0usize;
    let mut min1 = f64::INFINITY;
    let mut min2 = f64::INFINITY;
    for i in 0..=n {
        for j in 0..=n {
            let a = -span + 2.0 * span * (i as f64) / (n as f64);
            let bb = -span + 2.0 * span * (j as f64) / (n as f64);
            let c = p + a1 * a + a2 * bb;
            let (Some((d1, _, _, _)), Some((d2, _, _, _))) = (signed_dist_set(b, set1, c), signed_dist_set(b, set2, c)) else { continue };
            let g1 = d1 - sg * r;
            let g2 = d2 - sg * r;
            if g1.abs() < min1 {
                min1 = g1.abs();
            }
            if g2.abs() < min2 {
                min2 = g2.abs();
            }
            let e = g1.abs().max(g2.abs());
            if e < 1e-3 * r {
                hits += 1;
            }
            if e < best.0 {
                best = (e, a, bb, c.dist(p));
            }
        }
    }
    format!(
        "normal-plane probe (span {span:.0}r): min|g1|={min1:.3e} min|g2|={min2:.3e}; best max|g|={:.3e} at a=({:.4},{:.4}), |c-p|={:.4}; cells |g|<1e-3r: {}",
        best.0, best.1, best.2, best.3, hits
    )
}

impl<'a> Ctx<'a> {
    /// Edge point and unit chain tangent at link parameter `s` in [0, 1].
    fn edge_at(&self, li: usize, s: f64) -> (Vec3, Vec3, Vec3) {
        let l = &self.links[li];
        let ed = self.b.edge(l.e);
        let (ta, tb) = if l.fwd { (ed.t0, ed.t1) } else { (ed.t1, ed.t0) };
        let t = ta + (tb - ta) * s;
        let p = ed.curve.eval(t);
        let sign = if tb >= ta { 1.0 } else { -1.0 };
        let tan = ed.curve.tangent(t).try_normalize().unwrap_or(Vec3::X) * sign;
        // edge forward (v0 -> v1) direction
        let fw = if l.fwd { tan } else { -tan };
        (p, tan, fw)
    }

    /// Newton for the ball centre at `s` of link `li`; `guess` warm-starts.
    fn solve(&self, li: usize, s: f64, guess: Option<Vec3>) -> Result<Station, BlendError> {
        self.solve_with(li, s, guess, None)
    }

    /// As [`Self::solve`], with the centre constrained to the plane `(o, n)`
    /// instead of the plane normal to the edge (flush chain ends: the
    /// section then lies in the end face's plane).
    fn solve_with(&self, li: usize, s: f64, guess: Option<Vec3>, plane: Option<(Vec3, Vec3)>) -> Result<Station, BlendError> {
        self.solve_guarded(li, s, guess, plane, None)
    }

    /// As [`Self::solve_with`]; the divergence guard (the centre may stray at most 20 r) is measured from `guard` when given,
    /// else from the edge point (a station marched along the centre curve is far from the edge point at a large radius).
    fn solve_guarded(&self, li: usize, s: f64, guess: Option<Vec3>, plane: Option<(Vec3, Vec3)>, guard: Option<Vec3>) -> Result<Station, BlendError> {
        let l = &self.links[li];
        let _ = l;
        let (p, t, _) = self.edge_at(li, s);
        let (row3, off3) = match plane {
            Some((o, n)) => (n, o),
            None => (t, p),
        };
        let r = self.r;
        // (LOCAL_FEET: the feet only on the faces of this link and the links next to it, not on a face of the chain's
        // skin that lies nearer across the part: a tower foot's chain wall-side, arc, wall-bottom)
        let (loc1, loc2);
        let (set1, set2): (&[FaceId], &[FaceId]) = if LOCAL_FEET.with(|c| c.get()) {
            let near = |side: usize| -> Vec<FaceId> {
                let mut v: Vec<FaceId> = vec![];
                for j in li.saturating_sub(1)..(li + 2).min(self.links.len()) {
                    let f = if side == 0 { self.links[j].f1 } else { self.links[j].f2 };
                    if !v.contains(&f) {
                        v.push(f);
                    }
                }
                v
            };
            loc1 = near(0);
            loc2 = near(1);
            (&loc1, &loc2)
        } else {
            (&self.set1, &self.set2)
        };
        let mut c = match guess {
            Some(c) => c,
            None => {
                let (_, n1) = foot_set(self.b, set1, p).ok_or_else(|| failed("normal 1"))?;
                let (_, n2) = foot_set(self.b, set2, p).ok_or_else(|| failed("normal 2"))?;
                let c12 = n1.dot(n2);
                // the two planes formula p + (n1+n2) r/(1+n1·n2) blows up where the faces are
                // near-opposite (a shallow dihedral, common at a blade root): fall back to the
                // bisector at radius r
                let denom = 1.0 + c12;
                if denom > 0.2 {
                    p + (n1 + n2) * (self.sg * r / denom)
                } else {
                    let dir = (n1 + n2).try_normalize().unwrap_or(n1);
                    p + dir * (self.sg * r)
                }
            }
        };
        for it in 0..80 {
            let (q1, n1) = match foot_set(self.b, set1, c) {
                Some(x) => x,
                None => {
                    dbg(&format!("foot 1 miss: li={li} s={s:.4} {}", explain_foot(self.b, &self.set1, c)));
                    return Err(failed_hint("foot 1", BALL_HINT));
                }
            };
            let (q2, n2) = match foot_set(self.b, set2, c) {
                Some(x) => x,
                None => {
                    dbg(&format!("foot 2 miss: li={li} s={s:.4} {}", explain_foot(self.b, &self.set2, c)));
                    return Err(failed_hint("foot 2", BALL_HINT));
                }
            };
            // The ball's contact with a face is perpendicular (the centre lies along the face normal at the foot), so the
            // gap is `(c - q) . n` and its gradient `n`. A foot at the boundary of a free-form patch that is not perpendicular
            // (the ball touches the seam between two patches whose normals differ by a little: the patches of a subdivision
            // surface meet only to about 1e-4) has no such normal: the gap is then the signed distance `|c - q|` and its
            // gradient the direction from the foot, which is what the contact of a ball on a crease is. (Without it the
            // step flips sign across the seam and the solve never settles.)
            let along = |q: Vec3, n: Vec3| -> (Vec3, f64) {
                let v = c - q;
                let l = v.len();
                if self.crease && l > 1e-12 && v.cross(n).len() > 1e-7 * l {
                    let sgn = if v.dot(n) >= 0.0 { 1.0 } else { -1.0 };
                    (v * (sgn / l), sgn * l)
                } else {
                    (n, v.dot(n))
                }
            };
            let (n1, d1) = along(q1, n1);
            let (n2, d2) = along(q2, n2);
            let g = [d1 - self.sg * r, d2 - self.sg * r, (c - off3).dot(row3)];
            let err = g.iter().fold(0.0f64, |m, x| m.max(x.abs()));
            if super::diag::on() {
                eprintln!(
                    "   it={it} c=({:.4},{:.4},{:.4}) g=[{:.3e},{:.3e},{:.3e}] p1=|c-q1|={:.4} p2=|c-q2|={:.4}",
                    c.x, c.y, c.z, g[0], g[1], g[2], c.dist(q1), c.dist(q2)
                );
                eprintln!("      set1: {}", foot_verbose(self.b, &self.set1, c));
                eprintln!("      set2: {}", foot_verbose(self.b, &self.set2, c));
            }
            if err < 1e-11 * (1.0 + r) {
                if super::diag::on_level(3) {
                    eprintln!("   foot residual: perp1 {:.2e} perp2 {:.2e}", (c - q1).cross(n1).len(), (c - q2).cross(n2).len());
                }
                return Ok(Station { p, a: q1, b: q2, c, t });
            }
            let mut dc = crate::intersect::solve3([n1, n2, row3], [-g[0], -g[1], -g[2]]).ok_or_else(|| unsupported("singular centre system (tangent faces)"))?;
            // damp the step: at a shallow dihedral (a blade root) the three-plane
            // system is near-singular and a full Newton step runs away
            let dl = dc.len();
            if super::diag::on() {
                eprintln!("      dc=({:.4},{:.4},{:.4}) |dc|={:.4}{}", dc.x, dc.y, dc.z, dl, if dl > 2.0 * r { " (clamped to 2r)" } else { "" });
            }
            if dl > 2.0 * r {
                dc = dc * (2.0 * r / dl);
            }
            c = c + dc;
            if !c.is_finite() || c.dist(guard.unwrap_or(p)) > 20.0 * r {
                return Err(failed_hint("centre diverged", BALL_HINT));
            }
        }
        if super::diag::on() {
            eprintln!(
                "   li={li} s={s:.4} did not converge: p=({:.4},{:.4},{:.4}) t=({:.4},{:.4},{:.4}) sg={} r={}",
                p.x, p.y, p.z, t.x, t.y, t.z, self.sg, r
            );
            eprintln!("   at p: set1 {}", foot_verbose(self.b, &self.set1, p));
            eprintln!("   at p: set2 {}", foot_verbose(self.b, &self.set2, p));
            eprintln!("   {}", probe_centre_cyl(self.b, &self.set1, &self.set2, r, p));
            eprintln!("   {}", probe_centre(self.b, &self.set1, &self.set2, self.sg, r, p, t));
        }
        Err(failed_hint("centre did not converge", BALL_HINT))
    }

    /// +1 when concave at `s` of link `li` (ball outside), -1 convex.
    fn sign_at(&self, li: usize, s: f64) -> Result<f64, BlendError> {
        let l = &self.links[li];
        let (p, _, fw) = self.edge_at(li, s);
        let (_, n1) = foot(self.b, l.f1, p).ok_or_else(|| failed("normal 1"))?;
        let (_, n2) = foot(self.b, l.f2, p).ok_or_else(|| failed("normal 2"))?;
        if (1.0 - n1.dot(n2).abs()) < 1e-9 {
            return Err(unsupported("tangent / folded faces"));
        }
        let co = self.b.edge_coedges(l.e).into_iter().find(|&c| self.b.coedge_face(c) == l.f1).ok_or_else(|| BlendError::code("missingEdge"))?;
        let tdir = if self.b.coedge(co).rev { -fw } else { fw };
        Ok(if n1.cross(tdir).dot(n2) < 0.0 { -1.0 } else { 1.0 })
    }
}

/// A station solve that failed (the ball cannot be placed on the planes normal to the rim), as opposed to a refusal of the
/// chain itself (mixed convexity, faces that do not continue, ...).
fn is_station_failure(e: &BlendError) -> bool {
    e.detail.as_deref().is_some_and(|d| d.starts_with("centre") || d.starts_with("foot") || d.starts_with("singular centre"))
}

/// Most stations a spine march may place before it gives up (a ring of the sizes seen needs 20 to 300).
const SPINE_MAX_STATIONS: usize = 3000;

impl<'a> Ctx<'a> {
    /// Parameter in [0, 1] along link `li` of the edge point closest to `q`.
    fn link_param(&self, li: usize, q: Vec3) -> f64 {
        let l = &self.links[li];
        let ed = self.b.edge(l.e);
        let (t, _) = crate::boolean::imprint::dist_in_range(&ed.curve, (ed.t0, ed.t1), q);
        let (ta, tb) = if l.fwd { (ed.t0, ed.t1) } else { (ed.t1, ed.t0) };
        if tb == ta {
            return 0.0;
        }
        ((t - ta) / (tb - ta)).clamp(0.0, 1.0)
    }

    /// Stations of a one-link ring marched ALONG the ball centre's own curve. Each station is solved on the plane through the
    /// previous centre advanced by a step, normal to the centre curve's tangent `(c - a) x (c - b)`, instead of on the plane
    /// normal to the rim edge. Those planes all pass through the rim circle's axis; where the ball centre runs close to
    /// that axis (an oblique tube, a radius near what the rim allows) the plane system is near-singular and Newton lands on
    /// the far root, and past that radius the axis lies outside the centre curve and there is no root at all.
    ///
    /// The step is chosen so the largest move of a contact point or the centre is about `r / 2`; the march closes where the
    /// centre re-crosses the start plane, and the last station is the first. Fails (with the reason) when a solve stalls or
    /// the ring does not close.
    fn spine_march(&self) -> Result<Vec<Node>, BlendError> {
        let r = self.r;
        let tan_of = |st: &Station, like: Vec3| -> Vec3 {
            let t = (st.c - st.a).cross(st.c - st.b).try_normalize().unwrap_or(like);
            if t.dot(like) < 0.0 { -t } else { t }
        };
        let mut start = None;
        for s0 in [0.0, 0.25, 0.5, 0.75] {
            if let Ok(st) = self.solve(0, s0, None) {
                start = Some((s0, st));
                break;
            }
        }
        let (s_start, st0) = start.ok_or_else(|| failed("spine march: no start station"))?;
        let t0 = tan_of(&st0, st0.t);
        let (mut tprev, mut cur) = (t0, st0.clone());
        let mut sts: Vec<Station> = vec![st0.clone()];
        let mut h = 0.25 * r;
        let mut travelled = 0.0;
        // (the centre curve is about as long as the rim, scaled by how far in the ball sits)
        let budget = 6.0 * self.b.edge_length(self.links[0].e) + 40.0 * r;
        let mut closed = false;
        for _ in 0..8 * SPINE_MAX_STATIONS {
            let g = cur.c + tprev * h;
            let Ok(mut st) = self.solve_guarded(0, s_start, Some(g), Some((g, tprev)), Some(g)) else {
                h *= 0.5;
                if h < 1e-5 * r {
                    return Err(failed("spine march stalled"));
                }
                continue;
            };
            let mv = st.a.dist(cur.a).max(st.b.dist(cur.b)).max(st.c.dist(cur.c));
            if mv > 0.7 * r && h > 1e-4 * r {
                h *= (0.5 * r / mv).max(0.25);
                continue;
            }
            // closing: the centre crossed the start plane going forward, back near the start
            let (d0, d1) = ((cur.c - st0.c).dot(t0), (st.c - st0.c).dot(t0));
            if sts.len() > 3 && d0 < 0.0 && d1 >= 0.0 && st.c.dist(st0.c) < 4.0 * mv.max(h) {
                closed = true;
                break;
            }
            travelled += st.c.dist(cur.c);
            if travelled > budget || sts.len() >= SPINE_MAX_STATIONS {
                break;
            }
            tprev = tan_of(&st, tprev);
            st.p = (st.a + st.b) * 0.5;
            st.t = tprev;
            cur = st.clone();
            sts.push(st);
            h = (h * (0.5 * r / mv.max(1e-12)).clamp(0.5, 1.6)).min(r);
        }
        if !closed {
            return Err(failed("spine march did not close"));
        }
        // (no sliver interval before the closing station)
        if sts.len() > 4 {
            let (l, k) = (sts[sts.len() - 1].c, sts[sts.len() - 2].c);
            if l.dist(st0.c) < 0.5 * l.dist(k) {
                sts.pop();
            }
        }
        sts[0].p = (sts[0].a + sts[0].b) * 0.5;
        sts[0].t = t0;
        let last = sts[0].clone();
        sts.push(last);
        let n = sts.len();
        dbg(&format!("spine march: {n} stations"));
        Ok(sts
            .into_iter()
            .enumerate()
            .map(|(i, st)| {
                let s = if i == 0 {
                    s_start
                } else if i == n - 1 {
                    s_start + 1.0
                } else {
                    // (the edge parameter of the contact midpoint, unwrapped past the start)
                    let q = self.link_param(0, st.p);
                    if q < s_start { q + 1.0 } else { q }
                };
                Node { li: 0, s, st }
            })
            .collect())
    }

    /// A station between two marched ones: solved on the plane through the midpoint of their centres, normal to their chord.
    fn spine_between(&self, a: &Node, c: &Node) -> Result<Node, BlendError> {
        let g = (a.st.c + c.st.c) * 0.5;
        let nrm = (c.st.c - a.st.c).try_normalize().unwrap_or(a.st.t);
        let mut st = self.solve_guarded(0, a.s, Some(g), Some((g, nrm)), Some(g))?;
        // a station between two marched ones lies between them: one that does not is the ball on another branch of the centre
        // curve (a radius at the limit of the rim), and a ring fitted through it is garbage
        let r = self.r;
        let near = |x: Vec3, p: Vec3, q: Vec3| x.dist((p + q) * 0.5) <= 0.5 * p.dist(q) + 0.2 * r;
        if !(near(st.c, a.st.c, c.st.c) && near(st.a, a.st.a, c.st.a) && near(st.b, a.st.b, c.st.b)) {
            return Err(failed("centre did not converge (a station between two others left them)"));
        }
        st.p = (st.a + st.b) * 0.5;
        st.t = nrm;
        let q = self.link_param(0, st.p);
        let s = if q < a.s { q + 1.0 } else { q };
        Ok(Node { li: 0, s: s.clamp(a.s, c.s.max(a.s)), st })
    }

    /// The refusal of a ring the ball cannot be marched round at this radius, with the radius (found by marching at smaller
    /// ones, within a time budget) the rim does allow.
    fn spine_refusal(&self, why: &BlendError) -> BlendError {
        let started = ck_core::budget::mark();
        // (a radius is allowed when the ring marches and every interval of the march takes a station between its ends)
        let ok = |r: f64| {
            let c = Ctx { b: self.b, links: self.links.clone(), set1: self.set1.clone(), set2: self.set2.clone(), crease: self.crease, r, sg: self.sg };
            c.spine_march().is_ok_and(|ns| ns.windows(2).all(|w| c.spine_between(&w[0], &w[1]).is_ok()))
        };
        let (mut lo, mut hi) = (0.0f64, self.r);
        let mut r = 0.5 * self.r;
        for _ in 0..5 {
            if ck_core::budget::since(started) > 1500.0 {
                break;
            }
            if ok(r) {
                lo = r;
                break;
            }
            hi = r;
            r *= 0.5;
        }
        if lo > 0.0 {
            for _ in 0..6 {
                if ck_core::budget::since(started) > 2500.0 {
                    break;
                }
                let mid = 0.5 * (lo + hi);
                if ok(mid) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
        }
        // (`lo` is a radius at which the ring marches: floored, never rounded up past it; the size search of the model layer
        // names the radius that builds, this says only what the march allows)
        let limit = if lo > 0.0 {
            format!("; the ball rolls round the rim at a radius of {} mm (larger radii may fail, smaller ones are not guaranteed)", (lo * 100.0).floor() / 100.0)
        } else {
            String::new()
        };
        dbg(&format!("spine refusal: {}", why.detail.as_deref().unwrap_or(&why.code)));
        failed_hint(
            &format!("{RIM_LIMIT}: the ball cannot roll along both faces all the way round the rim{limit}"),
            "use a smaller radius",
        )
    }
}

pub(super) fn section(st: &Station, sg: f64, r: f64, k: f64) -> Result<Sec, BlendError> {
    let a = st.a - st.c;
    let bb = st.b - st.c;
    let cth = (a.dot(bb) / (a.len() * bb.len())).clamp(-1.0, 1.0);
    let th = cth.acos();
    let sin = th.sin();
    if sin < 1e-3 {
        return Err(unsupported("blend arc degenerate (faces tangent or folded)"));
    }
    let flat = FLAT.with(|c| c.get());
    let mut pts = [Vec3::ZERO; NT];
    for j in 0..NV {
        let v = j as f64 / (NV - 1) as f64;
        pts[j] = if flat { st.a + (st.b - st.a) * v } else { st.c + (a * ((1.0 - v) * th).sin() + bb * (v * th).sin()) / sin };
    }
    pts[0] = st.a;
    pts[NV - 1] = st.b;
    let n1 = (st.c - st.a) * (sg / r);
    let n2 = (st.c - st.b) * (sg / r);
    let e2d = st.c + (a + bb) / (1.0 + cth);
    pts[NV] = st.b - n2 * (sg * k);
    pts[NV + 1] = e2d - (n1 + n2) * (sg * k);
    pts[NV + 2] = st.a - n1 * (sg * k);
    let (d0, d1) = if flat { (st.b - st.a, st.b - st.a) } else { ((bb - a * cth) * (th / sin), (bb * cth - a) * (th / sin)) };
    Ok(Sec { pts, d0, d1 })
}

/// Track order of the section polygon: A, B, B2, Q, A2 (column indices).
pub(super) const TRACKS: [usize; 5] = [0, NV - 1, NV, NV + 1, NV + 2];

pub(super) struct Fit {
    pub(super) ku: Vec<f64>,
    pub(super) u: Vec<f64>,
    pub(super) cols: Vec<BSplineCurve>,
    /// Arc end-derivative fields (control points over the same knots).
    t0: BSplineCurve,
    t1: BSplineCurve,
}

pub(super) fn fit_cols(secs: &[Sec], ps: &[Vec3]) -> Result<Fit, BlendError> {
    let n = secs.len();
    let mut u = vec![0.0; n];
    for i in 1..n {
        u[i] = u[i - 1] + ps[i].dist(ps[i - 1]).max(1e-9);
    }
    let tot = u[n - 1];
    for x in &mut u {
        *x /= tot;
    }
    u[n - 1] = 1.0;
    let ku = averaged_knots(&u, 3);
    let mut cols = vec![];
    for j in 0..NT {
        let pts: Vec<Vec3> = secs.iter().map(|s| s.pts[j]).collect();
        cols.push(interpolate_with(&pts, 3, &u, ku.clone()).map_err(|e| failed(&format!("fit: {e}")))?);
    }
    let t0 = interpolate_with(&secs.iter().map(|s| s.d0).collect::<Vec<_>>(), 3, &u, ku.clone()).map_err(|e| failed(&format!("fit: {e}")))?;
    let t1 = interpolate_with(&secs.iter().map(|s| s.d1).collect::<Vec<_>>(), 3, &u, ku.clone()).map_err(|e| failed(&format!("fit: {e}")))?;
    Ok(Fit { ku, u, cols, t0, t1 })
}

pub(super) fn ruled(fit: &Fit, c0: usize, c1: usize) -> Result<BSplineSurface, BlendError> {
    let nu = fit.u.len();
    let mut ctrl = Vec::with_capacity(nu * 2);
    for i in 0..nu {
        ctrl.push(fit.cols[c0].ctrl[i]);
        ctrl.push(fit.cols[c1].ctrl[i]);
    }
    BSplineSurface::new(3, 1, fit.ku.clone(), vec![0.0, 0.0, 1.0, 1.0], nu, 2, ctrl, None).map_err(|e| failed(&format!("ruled: {e}")))
}

pub(super) fn blend_patch(fit: &Fit) -> Result<BSplineSurface, BlendError> {
    let nu = fit.u.len();
    let mut ctrl = vec![];
    let mut kv = vec![];
    let mut nv = 0;
    for i in 0..nu {
        let row: Vec<Vec3> = (0..NV).map(|j| fit.cols[j].ctrl[i]).collect();
        // end derivatives pin the arc's tangent at both contacts (G1 with the faces)
        let c = ck_geom::fit::interpolate_cubic_tangents(&row, fit.t0.ctrl[i], fit.t1.ctrl[i], ck_geom::fit::Param::Uniform).map_err(|e| failed(&format!("blend fit: {e}")))?;
        if i == 0 {
            kv = c.knots.clone();
            nv = c.ctrl.len();
        }
        ctrl.extend(c.ctrl);
    }
    BSplineSurface::new(3, 3, fit.ku.clone(), kv, nu, nv, ctrl, None).map_err(|e| failed(&format!("blend: {e}")))
}

/// Chains of the selected edges (G1 by construction of the selection):
/// ordered links. A chain that returns to its start is a closed ring
/// (`closed = true`); branches are unsupported.
/// Edges `x` and `y` leave their shared vertex `v` along one line (a smooth continuation, not a sharp corner).
pub(super) fn continues_at(b: &Body, x: EdgeId, y: EdgeId, v: ck_topo::body::VertexId) -> bool {
    let dir = |e: EdgeId| {
        let ed = b.edge(e);
        ed.curve.tangent(if ed.v0 == v { ed.t0 } else { ed.t1 }).try_normalize()
    };
    match (dir(x), dir(y)) {
        (Some(a), Some(c)) => a.cross(c).len() < 1e-3,
        _ => false,
    }
}

/// Walk the selected `edges` from `start` into one chain. With `split_sharp` the chain also stops at a vertex where
/// the next selected edge leaves at an angle (a sharp corner): each smooth run is its own chain.
fn build_chain(b: &Body, edges: &[EdgeId], start: usize, split_sharp: bool) -> Result<(Vec<(usize, bool)>, bool), BlendError> {
    let ends = |i: usize| (b.edge(edges[i]).v0, b.edge(edges[i]).v1);
    let deg = |v: ck_topo::body::VertexId| edges.iter().enumerate().filter(|(i, _)| ends(*i).0 == v || ends(*i).1 == v).count();
    let mut chain = vec![(start, true)];
    let mut used = vec![false; edges.len()];
    used[start] = true;
    // forward
    let mut v = ends(start).1;
    let mut last = start;
    loop {
        if deg(v) > 2 && !split_sharp {
            return Err(unsupported("branching blend selection"));
        }
        let Some(nx) = (0..edges.len()).find(|&i| !used[i] && (ends(i).0 == v || ends(i).1 == v) && (!split_sharp || continues_at(b, edges[last], edges[i], v))) else { break };
        used[nx] = true;
        let fwd = ends(nx).0 == v;
        chain.push((nx, fwd));
        v = if fwd { ends(nx).1 } else { ends(nx).0 };
        last = nx;
    }
    // the walk returned to where it started: a closed ring of edges (no ends)
    if v == ends(start).0 && (!split_sharp || continues_at(b, edges[last], edges[start], v)) {
        return Ok((chain, true));
    }
    // backward
    let mut v = ends(start).0;
    if deg(v) > 2 && !split_sharp {
        return Err(unsupported("branching blend selection"));
    }
    let mut first = start;
    loop {
        let Some(pv) = (0..edges.len()).find(|&i| !used[i] && (ends(i).0 == v || ends(i).1 == v) && (!split_sharp || continues_at(b, edges[first], edges[i], v))) else { break };
        used[pv] = true;
        // walking backwards: the link ends at v
        let fwd = ends(pv).1 == v;
        chain.insert(0, (pv, fwd));
        v = if fwd { ends(pv).0 } else { ends(pv).1 };
        first = pv;
    }
    Ok((chain, false))
}

/// Tolerance of the B-spline a procedural face is converted to before it is rounded (mm).
const PROC_TOL: f64 = 1e-4;

/// A copy of `b` whose procedural faces (a sweep or a rolling-ball blend surface) on the picked edges are their certified
/// B-spline (within `PROC_TOL`), or `None` when there is none. Rounded as a procedural face the boolean classifies points
/// against its definition by closest-point search (tens of seconds for one rim) and no seam path can see its closed profile
/// (no declared period); as a B-spline it is a spline face like any other (a seam in v is read through `closed_v_span` in the
/// classifier and `closed_v_width` in the mass integral). The whole blend, its validity gate and its guard see the copy.
pub(super) fn procedural_to_bspline(b: &Body, edges: &[(String, String, Vec3)]) -> Option<Body> {
    let mut conv: Option<Body> = None;
    for (fa, fb, at) in edges {
        let Some(e) = find_edge(b, fa, fb, *at) else { continue };
        for f in b.edge_faces(e) {
            let sf = &b.face(f).surface;
            if !sf.is_procedural() {
                continue;
            }
            let (ur, vr) = sf.domain();
            let Ok((bs, _)) = sf.to_nurbs_within(ur, vr, PROC_TOL) else { continue };
            conv.get_or_insert_with(|| b.clone()).faces[f.idx()].surface = Surface::BSpline(Box::new(bs));
        }
    }
    conv
}

/// Fillet `edges` (free-form capable); see the module docs.
pub fn fillet_freeform(b: &Body, edges: &[(String, String, Vec3)], r: f64, feature: &str, tol: f64) -> Result<Body, BlendError> {
    // The wall of a thickened closed spline is two faces meeting at the seam vertices. A round along its rim crosses the
    // seams (the faces change there), and the blend's tools do not close there (with the wall's booleans fixed, every ring and
    // half rim still came out open or with a grown volume, after 25 s to 15 min): refuse at once, with the reason.
    if let Some(at) = split_skin_rim(b, edges) {
        return Err(failed_hint(
            &format!("the round runs along the rim of a closed-spline wall (a wall split in two faces at a seam, here at ({:.2}, {:.2}, {:.2}))", at.x, at.y, at.z),
            "rounding the rim of a thickened closed spline is not supported yet (the round's tool does not close across the seam between the wall's two halves). Round the edges of the sketch profile before the extrude and thicken (a sketch fillet at the corners), or build the rounded rim with a swept profile",
        ));
    }
    // A closed ring of two or more free-form links with no corner (a closed spline wall, split in two faces at its seam, or
    // G1-joined splines): the round's tool is built, but its boolean with the body does not close across the seams and comes
    // out open at every size, so the size search would only repeat the failure for tens of seconds. Refused at once.
    if smooth_freeform_ring(b, edges) {
        return Err(super::diag::unsupported_hint(
            "the rim is a closed smooth free-form curve; a round on a smooth closed spline rim is not supported yet",
            "close the profile with a short straight line or an arc so the outline has a corner, or use a chamfer-free alternative (draft/offset)",
        ));
    }
    // A pick whose two faces are tangent all along it (the edge where a flat face runs into an earlier round) has no corner
    // to round at any size: the marcher refuses it at its first station. Refused up front, so the answer does not depend
    // on the pick order or the size (picked after an edge whose round consumes the face between them, it was reported as
    // that edge's overflow, or as missing).
    for (fa, fb, at) in edges {
        let Some(e) = find_edge(b, fa, fb, *at) else { continue };
        let fs = b.edge_faces(e);
        if fs.len() != 2 {
            continue;
        }
        let ed = b.edge(e);
        let smooth = [b.vertex(ed.v0).p, b.edge_mid(e), b.vertex(ed.v1).p].iter().all(|&p| match (foot(b, fs[0], p), foot(b, fs[1], p)) {
            (Some((_, n1)), Some((_, n2))) => 1.0 - n1.dot(n2).abs() < 1e-9,
            _ => false,
        });
        if smooth {
            return Err(super::diag::unsupported_hint(
                &format!("the faces {fa} and {fb} are tangent all along the picked edge between them: it is smooth, there is no corner to round"),
                "leave this edge out of the selection: a fillet rounds edges where the faces meet at an angle",
            ));
        }
    }
    // A face that is a procedural surface still here (the conversion of `procedural_to_bspline` failed or was not run) is read
    // through its definition, which the boolean classifies points against by closest-point search: tens of seconds for one
    // rim, and the result then fails its volume check. Refused up front, with the way round it that builds.
    for (fa, fb, at) in edges {
        let Some(e) = find_edge(b, fa, fb, *at) else { continue };
        if b.edge_faces(e).iter().any(|&f| b.face(f).surface.is_procedural()) {
            return Err(super::diag::unsupported_hint(
                &format!("the rounding of the edge between {fa} and {fb} does not depend on the radius: a fillet on a face that is a procedural sweep or blend surface could not be converted to a B-spline"),
                "use a plain sweep feature for the tube (its side face is a torus or a cylinder, which rounds) when the path is a line or an arc, or leave this rim sharp",
            ));
        }
    }
    let started = ck_core::budget::mark();
    let whole = fillet_freeform_chains(b, edges, r, feature, tol, false);
    // A selection that runs round a sharp corner is one chain above, which the solver cannot follow (the ball's two
    // faces change at the corner). Each smooth run on its own is a convex tool that runs on past its end, so the
    // runs meet in a mitre like two plain edge fillets do; retried only when the whole selection failed, and only when
    // two picked edges meet at a vertex (separate rings or runs are the same chains the first pass built: the retry
    // would repeat the failed build, seconds long on a fine free-form tool, and fail the same way).
    let eids_sel: Vec<EdgeId> = edges.iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect();
    // (and only where the runs differ from the whole: two picked edges that meet at an angle, or three at a vertex; edges that
    // all carry on tangentially give the same chains, and the retry would build them again, as long as the first)
    let meets = eids_sel.iter().enumerate().any(|(i, &x)| {
        let xd = b.edge(x);
        [xd.v0, xd.v1].into_iter().any(|v| {
            let at: Vec<EdgeId> = eids_sel.iter().copied().filter(|&y| y != x && (b.edge(y).v0 == v || b.edge(y).v1 == v)).collect();
            let _ = i;
            at.len() >= 2 || at.iter().any(|&y| !continues_at(b, x, y, v))
        })
    });
    // (not after a whole build that already used the driver's retry time: the split runs rebuild every chain)
    if whole.is_err() && edges.len() > 1 && meets && ck_core::budget::since(started) < super::rounds::RETRY_MS {
        match fillet_freeform_chains(b, edges, r, feature, tol, true) {
            Ok(done) => match creased_corner(b, &eids_sel, &done, feature) {
                None => return Ok(done),
                Some(p) => {
                    return Err(unsupported_hint(
                        "branching blend selection",
                        &format!("three or more picked edges meet at ({:.3}, {:.3}, {:.3}) next to a free-form round, where the rounds would meet in sharp creases; round the edges of that corner in a fillet of their own", p.x, p.y, p.z),
                    ));
                }
            },
            // (the split runs built and the round is off its radius: that says more than a whole build that only came apart)
            Err(e) if e.code == "blendRadiusMismatch" && whole.as_ref().is_err_and(|w| w.is_generic_failure()) => return Err(e),
            Err(_) => {}
        }
    }
    // A free-form tool that was built (the ball rolled along the whole edge) but whose boolean with the body could not be
    // assembled, on a rim between a plane and a curved side face that is not a cylinder or a cone (a swept tube is a torus or
    // a procedural sweep surface): the failure comes from the join of the tool with that face, not from the radius, so a
    // smaller radius fails the same way and the caller must not search sizes for it.
    if let Err(e) = &whole {
        let curved_rim = edges.iter().any(|(fa, fb, at)| {
            find_edge(b, fa, fb, *at).is_some_and(|ed| {
                matches!(b.edge(ed).curve, Curve::Circle { .. })
                    && b.edge_faces(ed).iter().any(|&f| !matches!(b.face(f).surface, Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. }))
            })
        });
        if curved_rim && e.code == "blendFailed" && e.detail.as_deref().is_some_and(|d| d.starts_with("select:")) {
            return Err(failed_hint(
                "the rounding of a rim on a curved side face (a swept tube: a torus or sweep surface) could not be joined to that face; this does not depend on the radius",
                "a smaller radius will not help: leave this rim sharp, or build the rounded end into the shape (for example a revolved profile that includes the rounded end)",
            ));
        }
    }
    // A convex chain whose end runs into a curved face with material ahead (the edge of a cap ends where a joined boss's
    // cylinder or another extruded body rises from the cap) and that still failed when its tool was cut back to that face
    // (`blend_chain_inner`'s retry with `trim_tool_face`: a cylinder or an extrusion of a planar profile, nothing else): the
    // tool runs on into that body's material and its boolean does not close there, at every size (on an imported part the size
    // search of a round ran for minutes). Said after one check at a smaller size, so the caller does not search sizes for it.
    if let Err(e) = &whole {
        if e.code == "blendFailed" {
            // (checked once at a quarter of the size: an end that builds smaller is left to the size search as before)
            // (a round that builds and is off its radius has its end closed: not this refusal)
            let at_quarter = || fillet_freeform_chains(b, edges, 0.25 * r, feature, tol, false).is_err_and(|e| e.code != "blendRadiusMismatch");
            if let Some((p, name, kind)) = end_into_curved(b, edges).filter(|_| at_quarter()) {
                let what = if FLAT.with(|c| c.get()) { "chamfer" } else { "round" };
                return Err(failed_hint(
                    &format!("the {what} ends at ({:.3}, {:.3}, {:.3}), {END_INTO_CURVED} {kind} face {name} of material joined to it; the {what}'s end could not be closed against that face (a free-form {what} is cut back at its end to a flat face, a cylinder or the side of an extrusion of a planar profile). This does not depend on the size", p.x, p.y, p.z),
                    &format!("a smaller size will not help: {what} the edge before the body that face belongs to is joined, or leave this edge sharp"),
                ));
            }
        }
    }
    // Faces of a twisted extrude are screw surfaces. A failure there is not the generic "smaller radius" one (a ring of
    // end edges at a twist of 60 degrees and over leaves the last chains' tools open, issue 67).
    if let Err(e) = &whole {
        let on_screw = edges.iter().any(|(fa, fb, at)| find_edge(b, fa, fb, *at).is_some_and(|ed| b.edge_faces(ed).iter().any(|&f| matches!(b.face(f).surface, Surface::Screw { .. }))));
        if on_screw && e.code == "blendFailed" {
            return Err(failed_hint(
                "a fillet on a twisted extrude face: the blend could not be joined to the twisted (screw) side faces",
                "a ring of end edges on a strongly twisted extrude (about 60 degrees and over) may not close: fillet fewer edges at a time, fillet before the twist, or build the rounded edge with other features",
            ));
        }
    }
    if let Ok(out) = &whole {
        if let Some(e) = ran_over_ellipse_rim(b, out, edges, feature, tol) {
            return Err(e);
        }
    }
    // A selection that runs round a sharp corner (two faces of a polygonal profile meet at an angle where the junction
    // turns) is refused by the station solve or the chain walk with a message about the ball; the corner is the cause.
    if let Err(e) = &whole {
        let ball = e.detail.as_deref().is_some_and(|d| d.starts_with("centre did not converge") || d.starts_with("foot ") || d.starts_with("chain faces do not continue"));
        if ball {
            let corner = eids_sel.iter().enumerate().find_map(|(i, &x)| {
                let xd = b.edge(x);
                [xd.v0, xd.v1].into_iter().find(|&v| eids_sel[i + 1..].iter().any(|&y| (b.edge(y).v0 == v || b.edge(y).v1 == v) && !continues_at(b, x, y, v))).map(|v| b.vertex(v).p)
            });
            if let Some(p) = corner {
                let detail = format!(
                    "{} (the selected edges meet at a sharp corner at ({:.3}, {:.3}, {:.3}): a rolling-ball round does not run round a corner where two faces of the profile meet at an angle)",
                    e.detail.as_deref().unwrap_or(""),
                    p.x, p.y, p.z
                );
                let hint = "round the edges of the profile where its faces meet (corner radii in the sketch, or a round of those edges first), then round the junction; or round only the stretches between the corners";
                return Err(if e.code == "blendUnsupported" { unsupported_hint(&detail, hint) } else { failed_hint(&detail, hint) });
            }
        }
    }
    whole
}

/// A corner of `b` where three or more of the picks `eids` meet and the split runs' rounds in `out` meet in a crease (the
/// ball leaves a patch there, a piece of a sphere at a box corner). Each crease between two rounds of `feature` belongs to the
/// nearest corner of the selection; the mitre where two picks meet beside an edge left sharp is right, and the corners of a
/// twisted extrusion's screw faces keep their three mitres (no builder makes their patch). Chamfers meet in creases by nature.
fn creased_corner(b: &Body, eids: &[EdgeId], out: &Body, feature: &str) -> Option<Vec3> {
    if FLAT.with(|c| c.get()) {
        return None;
    }
    let mut corners: Vec<(Vec3, bool)> = vec![];
    for v in eids.iter().flat_map(|&e| [b.edge(e).v0, b.edge(e).v1]) {
        let at: Vec<EdgeId> = eids.iter().copied().filter(|&e| b.edge(e).v0 == v || b.edge(e).v1 == v).collect();
        let p = b.vertex(v).p;
        if at.len() < 2 || (at.len() == 2 && continues_at(b, at[0], at[1], v)) || corners.iter().any(|c| c.0 == p) {
            continue;
        }
        let screw = at.iter().any(|&e| b.edge_faces(e).iter().any(|&f| matches!(b.face(f).surface, Surface::Screw { .. })));
        corners.push((p, at.len() >= 3 && !screw));
    }
    if !corners.iter().any(|c| c.1) {
        return None;
    }
    let prefix = format!("{feature}.B");
    for e in out.edge_ids() {
        let fs = out.edge_faces(e);
        if fs.len() != 2 || !fs.iter().all(|&f| out.face(f).name.id().starts_with(&prefix)) {
            continue;
        }
        let ed = out.edge(e);
        for i in 0..=4 {
            let p = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * i as f64 / 4.0);
            let (Some((_, n1)), Some((_, n2))) = (foot(out, fs[0], p), foot(out, fs[1], p)) else { continue };
            // (2 degrees: the joints along one run are within a few tenths of one)
            if n1.dot(n2) < 0.9994 {
                let near = corners.iter().min_by(|x, y| x.0.dist(p).total_cmp(&y.0.dist(p)))?;
                if near.1 {
                    return Some(near.0);
                }
                break;
            }
        }
    }
    None
}

/// A convex round on an ellipse rim (the end of a straight extrusion cut by a tilted plane) that is wider than a face beside it:
/// the round runs over that face's other edge, which is not picked (the inner rim of a thin wall's tilted end, 1.03 mm wide along
/// the slope, under a round that touches the end 2.14 r from the outer rim where the faces meet at 50 degrees). Built on the
/// faces continued, the result is not the part asked for (or not a valid solid): refused as an overflow, so that the size search
/// offers the largest radius that stays on the face. Only picks that are a whole ellipse ring are judged here, against the
/// other whole rings of their faces.
fn ran_over_ellipse_rim(b: &Body, out: &Body, edges: &[(String, String, Vec3)], feature: &str, tol: f64) -> Option<BlendError> {
    let picks: Vec<EdgeId> = edges.iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect();
    let pick_verts: Vec<_> = picks.iter().flat_map(|&e| [b.edge(e).v0, b.edge(e).v1]).collect();
    for (k, (fa, fb, at)) in edges.iter().enumerate() {
        let Some(e) = find_edge(b, fa, fb, *at) else { continue };
        // (a whole ring: the rim of an extrusion's tilted end; an open piece of an ellipse ends at corners whose patches may
        // take small edges of the faces beside it as they should)
        if !matches!(b.edge(e).curve, Curve::Ellipse { .. }) || b.edge(e).v0 != b.edge(e).v1 || !super::validity::edge_info(b, e).is_some_and(|i| i.convex) {
            continue;
        }
        for f in b.edge_faces(e) {
            // the rounds of two picked rims of one face (the two rims of a thin wall's tilted end) that together are wider than
            // the face: they cross and use the face up (a knife edge where the end was)
            if super::find::faces_named(out, &b.face_id_str(f)).is_empty() {
                super::diag::dbg_fail(&format!("edge {k} ({fa} | {fb}): the face {} is used up", b.face_id_str(f)));
                return Some(BlendError {
                    code: "blendOverflow".into(),
                    detail: Some(format!("{feature}.B{k}: the rounds of the picked edges together are wider than the face {} between them, and use it up", b.face_id_str(f))),
                    params: vec![("hint".into(), "use a smaller size: the rounds must stay on the faces beside their edges".into())],
                });
            }
            for x in b.face_edges(f) {
                let xd = b.edge(x);
                // (only another whole ring of the face: the other rim of a thin wall's end)
                if picks.contains(&x) || b.is_seam(x) || xd.v0 != xd.v1 || pick_verts.contains(&xd.v0) {
                    continue;
                }
                let fs = b.edge_faces(x);
                if fs.len() != 2 {
                    continue;
                }
                let (na, nb) = (b.face_id_str(fs[0]), b.face_id_str(fs[1]));
                // every sample of the edge must still lie on an edge between the same two faces
                let lim = 10.0 * tol + 1e-6 * (1.0 + b.vertex(xd.v0).p.len());
                let gone = (0..16).map(|i| xd.curve.eval(xd.t0 + (xd.t1 - xd.t0) * (i as f64 + 0.5) / 16.0)).find(|&p| {
                    find_edge(out, &na, &nb, p).is_none_or(|y| {
                        let yd = out.edge(y);
                        crate::boolean::imprint::dist_in_range(&yd.curve, (yd.t0, yd.t1), p).1 > lim
                    })
                });
                if let Some(p) = gone {
                    super::diag::dbg_fail(&format!("edge {k} ({fa} | {fb}): its round runs over the edge between {na} and {nb} near ({:.3}, {:.3}, {:.3})", p.x, p.y, p.z));
                    return Some(BlendError {
                        code: "blendOverflow".into(),
                        detail: Some(format!(
                            "{feature}.B{k}: the round of the edge between {fa} and {fb} is wider than the face {} beside it: it runs over that face's edge between {na} and {nb} near ({:.3}, {:.3}, {:.3})",
                            b.face_id_str(f),
                            p.x,
                            p.y,
                            p.z
                        )),
                        params: vec![("hint".into(), "use a smaller size: the round must stay on the faces beside the edge".into())],
                    });
                }
            }
        }
    }
    None
}

/// The words of the refusal of a free-form blend whose end runs into a curved face of joined material (see `end_into_curved`).
pub const END_INTO_CURVED: &str = "where the edge runs into the";

/// The end of a convex picked edge that runs into a curved face with material ahead: the end vertex, that face's id and its
/// surface kind. A face there that is not one of the edge's two, not a plane, whose outward normal at the vertex points back
/// along the edge (the edge, carried on past its end, enters that face's material). Ends of an edge that another picked edge
/// continues are skipped (the chain runs on there).
fn end_into_curved(b: &Body, edges: &[(String, String, Vec3)]) -> Option<(Vec3, String, &'static str)> {
    let sel: Vec<EdgeId> = edges.iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect();
    for &e in &sel {
        let fs = b.edge_faces(e);
        if fs.len() != 2 {
            continue;
        }
        let ed = b.edge(e);
        let normal_at = |f: FaceId, p: Vec3| {
            let (u, v) = b.face(f).surface.closest_param(p);
            b.outward_normal(f, u, v).try_normalize()
        };
        // convex: the direction into the first face (across the edge, in that face) against the second face's outward normal
        let tm = 0.5 * (ed.t0 + ed.t1);
        let pm = ed.curve.eval(tm);
        let Some(co) = b.edge_coedges(e).into_iter().find(|&c| b.coedge_face(c) == fs[0]) else { continue };
        let d = ed.curve.tangent(tm).normalize();
        let tdir = if b.coedge(co).rev { -d } else { d };
        let (Some(n1), Some(n2)) = (normal_at(fs[0], pm), normal_at(fs[1], pm)) else { continue };
        if n1.cross(tdir).dot(n2) >= 0.0 {
            continue;
        }
        for (v, t, sgn) in [(ed.v0, ed.t0, -1.0), (ed.v1, ed.t1, 1.0)] {
            if sel.iter().any(|&x| x != e && (b.edge(x).v0 == v || b.edge(x).v1 == v)) {
                continue;
            }
            let p = b.vertex(v).p;
            let t_out = ed.curve.tangent(t).normalize() * sgn;
            for f in b.face_ids() {
                if fs.contains(&f) || matches!(b.face(f).surface, Surface::Plane { .. }) {
                    continue;
                }
                if !b.face_edges(f).iter().any(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v) {
                    continue;
                }
                if normal_at(f, p).is_some_and(|n| n.dot(t_out) < -0.1) {
                    return Some((p, b.face_id_str(f), b.face(f).surface.kind()));
                }
            }
        }
    }
    None
}

/// An equal-distance chamfer of `d` along free-form edges whose two faces meet at the same angle all along every picked edge
/// (the cap edge of an extruded free-form outline: the wall stands square to the cap). It is the rolling-ball build of
/// [`fillet_freeform`] with the chord between the ball's contacts in place of its arc: a ball of radius `d tan(phi / 2)` (`phi`
/// the angle between the faces inside the corner) touches each face `d` from the edge, measured across the edge on that face,
/// so the chord is the chamfer exactly where the faces are a plane and a wall square to it. `None` when the edges do not keep
/// one angle (the chamfer's legs would not be equal along the edge): the caller refuses as before.
pub fn chamfer_freeform(b: &Body, edges: &[(String, String, Vec3)], d: f64, feature: &str, tol: f64) -> Option<Result<Body, BlendError>> {
    if !(d > 0.0) || !d.is_finite() {
        return None;
    }
    let mut half_tan: Option<f64> = None;
    for (fa, fb, at) in edges {
        let e = find_edge(b, fa, fb, *at)?;
        let fs = b.edge_faces(e);
        if fs.len() != 2 || fs.iter().any(|&f| b.face(f).surface.is_procedural()) {
            return None;
        }
        let ed = b.edge(e);
        let (t0, t1) = (ed.t0, ed.t1);
        const N: usize = 33;
        for i in 0..N {
            let p = ed.curve.eval(t0 + (t1 - t0) * (i as f64 / (N - 1) as f64));
            let (Some((_, n1)), Some((_, n2))) = (foot(b, fs[0], p), foot(b, fs[1], p)) else { return None };
            // the angle inside the corner is pi minus the angle between the outward normals
            let between = n1.dot(n2).clamp(-1.0, 1.0).acos();
            let phi = std::f64::consts::PI - between;
            if !(phi > 1e-3 && phi < std::f64::consts::PI - 1e-3) {
                return None;
            }
            let ht = (0.5 * phi).tan();
            match half_tan {
                None => half_tan = Some(ht),
                Some(h0) if (h0 - ht).abs() <= 1e-6 * h0.max(1.0) => {}
                Some(_) => {
                    dbg("free-form chamfer: the faces do not meet at one angle along the edges");
                    return None;
                }
            }
        }
    }
    let r = d * half_tan?;
    let old = FLAT.with(|c| c.replace(true));
    let res = fillet_freeform(b, edges, r, feature, tol);
    FLAT.with(|c| c.set(old));
    Some(res)
}

/// True when the selected edges include a closed ring of 2 or more links, joined tangentially all round (no corner), every
/// link a free-form curve on an extruded wall.
pub fn smooth_freeform_ring(b: &Body, edges: &[(String, String, Vec3)]) -> bool {
    let eids: Vec<EdgeId> = edges.iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect();
    let mut left: Vec<EdgeId> = eids.clone();
    while !left.is_empty() {
        let Ok((chain, closed)) = build_chain(b, &left, 0, true) else { return false };
        let ring: Vec<EdgeId> = chain.iter().map(|&(i, _)| left[i]).collect();
        // every link a true free-form curve lying on an extruded (ruled) wall: the failing class. A ring that has a straight or
        // circular link, or whose walls are loft faces (the base of a lofted bottle), builds and is left alone.
        let freeform_on_extrusion = |&e: &EdgeId| {
            !matches!(b.edge(e).curve, Curve::Line { .. } | Curve::Circle { .. }) && b.edge_faces(e).iter().any(|&f| matches!(b.face(f).surface, Surface::Extrusion { .. }))
        };
        if closed && ring.len() >= 2 && ring.iter().all(freeform_on_extrusion) {
            return true;
        }
        left.retain(|e| !ring.contains(e));
    }
    false
}

/// A seam vertex of a wall split in two faces (the next edge of the selection, or the rim's other half, carries on tangentially
/// along faces that share no face with this edge's but continue them), if a selected edge meets one.
fn split_skin_rim(b: &Body, edges: &[(String, String, Vec3)]) -> Option<Vec3> {
    let sel: Vec<EdgeId> = edges.iter().filter_map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect();
    for &e in &sel {
        let ed = b.edge(e);
        let fe = b.edge_faces(e);
        if fe.len() != 2 {
            continue;
        }
        for v in [ed.v0, ed.v1] {
            for x in b.edge_ids().filter(|&x| x != e && (b.edge(x).v0 == v || b.edge(x).v1 == v)) {
                let fx = b.edge_faces(x);
                if fx.len() == 2 && !fx.iter().any(|f| fe.contains(f)) && continues_at(b, e, x, v) && continues_smoothly(b, [fe[0], fe[1]], [fx[0], fx[1]]).is_some() {
                    return Some(b.vertex(v).p);
                }
            }
        }
    }
    None
}

fn fillet_freeform_chains(b: &Body, edges: &[(String, String, Vec3)], r: f64, feature: &str, tol: f64, split_sharp: bool) -> Result<Body, BlendError> {
    HINTS.with(|m| m.borrow_mut().clear());
    BOXES.with(|m| m.borrow_mut().clear());
    REACH.with(|c| c.set(r));
    let mut cur = b.clone();
    let mut remaining: Vec<usize> = (0..edges.len()).collect();
    while let Some(&first) = remaining.first() {
        // The per-face caches below are keyed by FaceId. Each chain's blend is a boolean that rebuilds the body, so
        // face ids change meaning between chains; a stale box or warm start would prune the face that now owns the
        // id or aim closest_point_near at another edge's surface. Clear them for each chain (the same chain never
        // changes the body, so its own warm starts stay valid).
        HINTS.with(|m| m.borrow_mut().clear());
        BOXES.with(|m| m.borrow_mut().clear());
        let eids: Vec<EdgeId> = remaining
            .iter()
            .map(|&k| {
                find_edge(&cur, &edges[k].0, &edges[k].1, edges[k].2).ok_or_else(|| {
                    // gone after an earlier chain of this blend although the input has it: that chain's blend consumed
                    // the face beside it (a round wider than the face between two picked edges)
                    if remaining.len() < edges.len() && find_edge(b, &edges[k].0, &edges[k].1, edges[k].2).is_some() {
                        super::diag::consumed_by_earlier(feature, k as u32, &edges[k].0, &edges[k].1)
                    } else {
                        BlendError::code("missingEdge")
                    }
                })
            })
            .collect::<Result<_, _>>()?;
        let (chain, closed) = build_chain(&cur, &eids, 0, split_sharp)?;
        let picked: Vec<usize> = chain.iter().map(|&(i, _)| remaining[i]).collect();
        let links = make_links(&cur, &eids, &chain)?;
        let k = *picked.iter().min().unwrap_or(&first) as u32;
        // (split runs: a later run starts where an earlier blend ended, up to about r short of the corner both meet at;
        // its tool must run back past that corner, or the mitre is left with a ledge)
        // (the radius check judges against the faces of the feature's input, not of `cur`)
        let supports = (!FLAT.with(|c| c.get()))
            .then(|| {
                let on_b: Vec<EdgeId> = picked.iter().map(|&k| find_edge(b, &edges[k].0, &edges[k].1, edges[k].2)).collect::<Option<_>>()?;
                let order: Vec<(usize, bool)> = chain.iter().enumerate().map(|(j, &(_, fwd))| (j, fwd)).collect();
                make_links(b, &on_b, &order).ok()
            })
            .flatten();
        let built = blend_chain(&cur, links, r, feature, k, tol, closed, if split_sharp { 2.5 } else { 0.5 })?;
        // (a circular round only: a chamfer's flat section has no ball to be at distance r from its faces)
        match &supports {
            Some(supports) => super::radius_check::check(b, &built, supports, r, &format!("{feature}.B{k}"))?,
            None if !FLAT.with(|c| c.get()) => super::radius_check::note_unchecked("the chain was not found on the input body"),
            None => {}
        }
        cur = built;
        remaining.retain(|x| !picked.contains(x));
    }
    // The boolean fits a pcurve on the blend surface for each new edge. On the contact edges the two faces are
    // tangent by construction, so `refit_edges_on_faces` leaves the fitted pcurve alone (grazing faces keep their
    // curve); on the daisy petals its deviation (~2e-4) is just over the validator's limit. The contact curves lie
    // on the blend surface exactly, so drop the pcurves on the blend faces and let the validator project instead.
    // A later chain's boolean rebuilds the body and can re-fit pcurves on an earlier chain's blend face, so this
    // runs once at the end over every blend face of this feature, not once per chain. The boolean may rename a
    // split face (`Role::Blend` vs `Role::Other("B0")` both print `F90.B0`), so match the wire id prefix, not the role.
    let prefix = format!("{feature}.B");
    let mut dropped = 0usize;
    for e in cur.edge_ids().collect::<Vec<_>>() {
        let mut touched = false;
        for c in cur.edge(e).coedges.clone() {
            if cur.face(cur.coedge_face(c)).name.id().starts_with(&prefix) {
                cur.coedge_mut(c).pcurve = None;
                dropped += 1;
                touched = true;
            }
        }
        if touched {
            // The contact edge's 3D curve is the boolean's fit of the intersection curve; its disagreement with the
            // B-spline blend surface is ~2e-4 on the daisy petals. Dropping the pcurve leaves the projection with that
            // deviation, which is just over the validator's `tol * scale * 10` limit. The edge tolerance is the
            // designed record of a fitted curve's fit error (see `Edge::tol`), so carry the measured deviation there.
            let dev = ck_check::face_deviation(&cur, e, 8);
            let want = dev * 1.05;
            if want > cur.edge(e).tol && want <= 0.04 {
                cur.edge_mut(e).tol = want;
            }
        }
    }
    dbg(&format!("drop pcurves: prefix {prefix}, dropped {dropped}"));
    Ok(cur)
}

/// Do the faces `next` carry on the faces `prev` of a chain across edges where each pair is tangent-continuous (the
/// same skin split in two)? Returns `next` ordered like `prev`.
pub fn continues_smoothly(b: &Body, prev: [FaceId; 2], next: [FaceId; 2]) -> Option<(FaceId, FaceId)> {
    let smooth = |f: FaceId, g: FaceId| -> bool {
        b.face_edges(f).into_iter().any(|e| {
            let fs = b.edge_faces(e);
            if !(fs.contains(&f) && fs.contains(&g)) {
                return false;
            }
            let ed = b.edge(e);
            let p = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
            match (foot(b, f, p), foot(b, g, p)) {
                (Some((_, n1)), Some((_, n2))) => n1.dot(n2) > 0.995,
                _ => false,
            }
        })
    };
    if smooth(prev[0], next[0]) && smooth(prev[1], next[1]) {
        Some((next[0], next[1]))
    } else if smooth(prev[0], next[1]) && smooth(prev[1], next[0]) {
        Some((next[1], next[0]))
    } else {
        None
    }
}

fn make_links(b: &Body, eids: &[EdgeId], chain: &[(usize, bool)]) -> Result<Vec<Link>, BlendError> {
    let mut links: Vec<Link> = vec![];
    for &(i, fwd) in chain {
        let e = eids[i];
        let fs = b.edge_faces(e);
        if fs.len() != 2 {
            return Err(BlendError::code("blendNonManifold"));
        }
        let (mut f1, mut f2) = (fs[0], fs[1]);
        if let Some(prev) = links.last() {
            let pf: [FaceId; 2] = [prev.f1, prev.f2];
            let has = |f: FaceId| fs.contains(&f);
            if has(pf[0]) && has(pf[1]) {
                (f1, f2) = (pf[0], pf[1]);
            } else if has(pf[1]) {
                f2 = pf[1];
                f1 = if fs[0] == f2 { fs[1] } else { fs[0] };
            } else if has(pf[0]) {
                f1 = pf[0];
                f2 = if fs[0] == f1 { fs[1] } else { fs[0] };
            } else if let Some((a, c)) = continues_smoothly(b, [prev.f1, prev.f2], [fs[0], fs[1]]) {
                // a wall split into several faces of one smooth skin (a thickened closed spline: each wall and each cap is
                // two faces meeting at the seam vertices): the next link's faces carry on the previous ones
                (f1, f2) = (a, c);
            } else {
                return Err(unsupported("chain faces do not continue"));
            }
        }
        links.push(Link { e, fwd, f1, f2 });
    }
    Ok(links)
}

/// One chain's blend. A one-link ring whose blend fails on the planes normal to the rim is built again with the ring marched along
/// the ball centre's own curve (`Ctx::spine_march`): everything that builds on the rim planes is untouched, and a failure of the
/// second attempt is the refusal naming the limit of the radius (not the first attempt's garbage: on an oblique tube the rim
/// planes can "converge" to a ball on the wrong branch of the centre curve and give an inside-out tool).
#[allow(clippy::too_many_arguments)]
fn blend_chain(b: &Body, links: Vec<Link>, r: f64, feature: &str, k: u32, tol: f64, closed: bool, end_ext: f64) -> Result<Body, BlendError> {
    let ring = closed && links.len() == 1;
    let again = if ring { Some(links.clone()) } else { None };
    match blend_chain_inner(b, links, r, feature, k, tol, closed, end_ext, false) {
        Err(e) if ring && (e.code == "blendFailed" || is_station_failure(&e)) && !e.detail.as_deref().is_some_and(|d| d.starts_with(RIM_LIMIT)) => {
            dbg(&format!("rim-plane stations failed ({}): marching the ring along the centre curve", e.detail.as_deref().unwrap_or(&e.code).chars().take(120).collect::<String>()));
            match blend_chain_inner(b, again.unwrap_or_default(), r, feature, k, tol, closed, end_ext, true) {
                Ok(x) => Ok(x),
                Err(e2) if e2.detail.as_deref().is_some_and(|d| d.starts_with(RIM_LIMIT)) => Err(e2),
                Err(_) => Err(e),
            }
        }
        x => x,
    }
}

/// Start of the refusal of a ring the ball cannot be marched round (see `Ctx::spine_refusal`).
const RIM_LIMIT: &str = "the radius exceeds what the rim allows";

#[allow(clippy::too_many_arguments)]
fn blend_chain_inner(b: &Body, links: Vec<Link>, r: f64, feature: &str, k: u32, tol: f64, closed: bool, end_ext: f64, force_spine: bool) -> Result<Body, BlendError> {
    // A chain end on the torus of an earlier round is cut by that torus (see `trim_tool_torus`). Where that does not assemble
    // (a tool that runs into the point the torus meets the wall at, when the round is small), the end is cut flush with the
    // plane the torus rises from, as it was: it builds, the earlier round stops at the plane.
    let first = blend_chain_inner_with(b, links.clone(), r, feature, k, tol, closed, end_ext, force_spine, true);
    let first = match first {
        Err(_) if TORUS_CLIP_USED.with(|c| c.replace(false)) => {
            blend_chain_inner_with(b, links.clone(), r, feature, k, tol, closed, end_ext, force_spine, false)
        }
        other => {
            TORUS_CLIP_USED.with(|c| c.set(false));
            other
        }
    };
    // A convex chain whose end runs into a curved face of joined material (a boss's cylinder, an extruded body rising from
    // the cap): its tool ran on into that material and the boolean did not close. Built again with the tool cut back to that
    // face (`trim_tool_face`). Only after the first build failed, so every chain that built before builds as it did.
    match first {
        // (the cut back to a curved face is made only for a convex chain: a concave one would be built the same again)
        Err(e) if !closed && LAST_CONVEX.with(|c| c.get()) != Some(false) && chain_curved_ends(b, &links).iter().any(|x| x.is_some()) => {
            let old = CURVED_TRIM.with(|c| c.replace(true));
            let again = blend_chain_inner_with(b, links, r, feature, k, tol, closed, end_ext, force_spine, false);
            CURVED_TRIM.with(|c| c.set(old));
            match again {
                Ok(x) => Ok(x),
                Err(e2) => {
                    dbg(&format!("curved end trim failed too: {} {}", e2.code, e2.detail.as_deref().unwrap_or("")));
                    Err(e)
                }
            }
        }
        other => other,
    }
}

/// The face each end of a chain runs into when that end, carried on past the chain, enters the material of a curved face
/// that `trim_tool_face` can cut the tool back to (a cylinder, or an extrusion of a closed planar profile); `None` for an end
/// that does not, or for a chain that is not convex.
fn chain_curved_ends(b: &Body, links: &[Link]) -> [Option<FaceId>; 2] {
    let mut out = [None, None];
    let (Some(first), Some(last)) = (links.first(), links.last()) else { return out };
    // convex: the direction into f1 across the edge against f2's outward normal (as `concave_circle`)
    let ed = b.edge(first.e);
    let tm = 0.5 * (ed.t0 + ed.t1);
    let pm = ed.curve.eval(tm);
    let nrm = |f: FaceId, p: Vec3| {
        let (u, v) = b.face(f).surface.closest_param(p);
        b.outward_normal(f, u, v).try_normalize()
    };
    let Some(co) = b.edge_coedges(first.e).into_iter().find(|&c| b.coedge_face(c) == first.f1) else { return out };
    let d = ed.curve.tangent(tm).normalize();
    let tdir = if b.coedge(co).rev { -d } else { d };
    let (Some(n1), Some(n2)) = (nrm(first.f1, pm), nrm(first.f2, pm)) else { return out };
    if n1.cross(tdir).dot(n2) >= 0.0 {
        return out;
    }
    for end in [0usize, 1] {
        let l = if end == 0 { first } else { last };
        let ed = b.edge(l.e);
        // the vertex at this end of the chain and the direction out of the chain there
        let at_start = (end == 0) == l.fwd;
        let (v, t) = if at_start { (ed.v0, ed.t0) } else { (ed.v1, ed.t1) };
        let tan = ed.curve.tangent(t).normalize();
        let t_out = if at_start { -tan } else { tan };
        let fs: Vec<FaceId> = b
            .face_ids()
            .filter(|&f| f != l.f1 && f != l.f2 && b.face_edges(f).iter().any(|&e| b.edge(e).v0 == v || b.edge(e).v1 == v))
            .collect();
        // (a flat floor there is the plane trim's: left to it)
        if fs.iter().any(|&f| matches!(b.face(f).surface, Surface::Plane { .. }) && b.planar_normal(f).dot(t_out) < -0.1) {
            continue;
        }
        out[end] = curved_floor(b, v, &fs, t_out);
    }
    out
}

/// Among the faces `fs` at the chain end `v`, the curved one whose material lies ahead of the chain (its outward normal at `v`
/// points back along `t_out`, the direction out of the chain), when `trim_tool_face` can cut a tool back to its surface.
fn curved_floor(b: &Body, v: ck_topo::body::VertexId, fs: &[FaceId], t_out: Vec3) -> Option<FaceId> {
    let p = b.vertex(v).p;
    if super::diag::on() {
        for &f in fs {
            let (u, w) = b.face(f).surface.closest_param(p);
            let n = b.outward_normal(f, u, w).normalize();
            let why = match &b.face(f).surface {
                Surface::Extrusion { profile, dir } => match profile.as_ref() {
                    Curve::BSpline(bs) => {
                        let (lo, hi) = bs.domain();
                        format!("bspline closed gap {:.2e}, dir {:?}", bs.eval(lo).dist(bs.eval(hi)), dir)
                    }
                    c => c.kind().to_string(),
                },
                _ => String::new(),
            };
            dbg(&format!("curved end candidate {} {} n.t_out {:.3} trimmable {} {why}", b.face_id_str(f), b.face(f).surface.kind(), n.dot(t_out), trim_solid_kind(&b.face(f).surface)));
        }
    }
    fs.iter()
        .copied()
        .filter(|&f| trim_solid_kind(&b.face(f).surface))
        .filter_map(|f| {
            let (u, w) = b.face(f).surface.closest_param(p);
            let n = b.outward_normal(f, u, w).try_normalize()?;
            let d = n.dot(t_out);
            (d < -0.1).then_some((d, f))
        })
        .min_by(|a, c| a.0.total_cmp(&c.0))
        .map(|x| x.1)
}

/// Can `trim_tool_face` build the solid of this surface's material: a cylinder, or an extrusion of a closed profile that lies in
/// a plane square to the extrusion direction?
fn trim_solid_kind(sf: &Surface) -> bool {
    match sf {
        Surface::Cylinder { .. } => true,
        Surface::Extrusion { profile, dir } => planar_profile(profile, *dir).is_some(),
        _ => false,
    }
}

/// The profile of an extrusion as a planar 2D B-spline in the plane through its start square to `dir`, with that plane's
/// frame and whether it closes; `None` when the profile is not a B-spline in such a plane.
fn planar_profile(profile: &Curve, dir: Vec3) -> Option<(ck_core::linalg::Frame, BSplineCurve<Vec2>, bool)> {
    let Curve::BSpline(bs) = profile else { return None };
    let z = dir.try_normalize()?;
    let o = bs.ctrl[0];
    let (lo, hi) = bs.domain();
    let closed = bs.eval(lo).dist(bs.eval(hi)) <= 1e-9 * (1.0 + o.len());
    let scale = bs.ctrl.iter().fold(0.0f64, |m, p| m.max(p.dist(o))).max(1.0);
    if bs.ctrl.iter().any(|p| (*p - o).dot(z).abs() > 1e-9 * scale) {
        return None;
    }
    let axis = if z.x.abs() < 0.6 { Vec3::X } else { Vec3::Y };
    let x = axis.cross(z).normalize();
    let y = z.cross(x);
    let ctrl: Vec<Vec2> = bs.ctrl.iter().map(|p| Vec2::new((*p - o).dot(x), (*p - o).dot(y))).collect();
    Some((ck_core::linalg::Frame { o, x, y, z }, BSplineCurve { degree: bs.degree, knots: bs.knots.clone(), ctrl, weights: bs.weights.clone() }, closed))
}

thread_local! {
    /// The section is the chord between the contacts, not the ball's arc: an equal-distance chamfer built on the rolling-ball
    /// contacts (`chamfer_freeform`).
    static FLAT: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// The last chain built cut a tool by an earlier round's torus.
    static TORUS_CLIP_USED: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// The backing reach found for a chain (keyed by its radius and nodes), so a retry of the chain does not search again.
    static KK_CACHE: std::cell::RefCell<Vec<((u64, usize, u64, u64), f64)>> = const { std::cell::RefCell::new(Vec::new()) };
    /// A convex chain end that runs into a curved face of joined material has its tool cut back to that face
    /// (`trim_tool_face`); set for the second build of a chain whose first build failed.
    static CURVED_TRIM: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// The sign of the chain the last build looked at: `Some(true)` convex (a cut), `Some(false)` concave.
    static LAST_CONVEX: std::cell::Cell<Option<bool>> = const { std::cell::Cell::new(None) };
}

/// The B-spline patches that carry on the smooth skin of `seed` (the faces along the chain) near the chain: a patch the
/// rim itself does not touch but that the rolling ball does (the round's footprint cuts the corner of a neighbouring cell of
/// a subdivision plate, a patch whose seam the contact crosses). The ball's feet and the tool's contact curve must see it,
/// or the feet clamp to the seam of the patch the rim runs along and the cut is missed on the neighbour.
fn smooth_patch_neighbours(b: &Body, seed: &[FaceId], banned: &[FaceId], links: &[Link], reach: f64) -> Vec<FaceId> {
    let is_patch = |f: FaceId| matches!(b.face(f).surface, Surface::BSpline(_));
    let mut samples: Vec<Vec3> = vec![];
    for l in links {
        let ed = b.edge(l.e);
        for k in 0..=8 {
            samples.push(ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * (k as f64 / 8.0)));
        }
    }
    let mut out: Vec<FaceId> = seed.to_vec();
    let mut queue: Vec<FaceId> = seed.iter().copied().filter(|&f| is_patch(f)).collect();
    while let Some(f) = queue.pop() {
        for g in b.face_neighbors(f) {
            if out.contains(&g) || banned.contains(&g) || !is_patch(g) {
                continue;
            }
            let bx = crate::bvh::face_box(b, g).padded(reach);
            if !samples.iter().any(|&p| bx.contains(p)) {
                continue;
            }
            // tangent-continuous across the edges the two share
            let mut smooth = false;
            for e in b.face_edges(f).into_iter().filter(|&e| b.edge_faces(e).contains(&g)) {
                let ed = b.edge(e);
                let ok = [0.1, 0.5, 0.9].iter().all(|&k| {
                    let p = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k);
                    match (foot(b, f, p), foot(b, g, p)) {
                        (Some((_, n1)), Some((_, n2))) => n1.cross(n2).len() < 0.05,
                        _ => false,
                    }
                });
                smooth |= ok;
            }
            if smooth {
                out.push(g);
                queue.push(g);
            }
        }
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn blend_chain_inner_with(b: &Body, links: Vec<Link>, r: f64, feature: &str, k: u32, tol: f64, closed: bool, end_ext: f64, force_spine: bool, torus_clip: bool) -> Result<Body, BlendError> {
    // The ball's feet and the tool's cut curves are looked for on the faces the chain runs along. On a closed loop over a plate
    // of many B-spline patches the round's footprint also cuts the corners of neighbouring patches the rim does not touch: the
    // build then asks for those too (found from the contacts lying on a patch's seam), and only then.
    // (a chain whose contacts lie on the seam of a patch outside its face sets goes straight to the build on the wider set: the
    // narrow build of such a chain can join across the seam to the tolerance of the patches and return a body that is not the
    // round)
    match blend_chain_inner_support(b, links.clone(), r, feature, k, tol, closed, end_ext, force_spine, torus_clip, 0) {
        Err(e) if e.code == NEED_SUPPORT => match blend_chain_inner_support(b, links.clone(), r, feature, k, tol, closed, end_ext, force_spine, torus_clip, 1) {
            // (the result of the wider set did not validate, as the end of a chain that stops short of a seam can: the faces the
            // chain runs along are what it has always been built on)
            Err(e2) if !ck_core::budget::expired() && e2.detail.as_deref().is_some_and(|d| d.contains("not a valid solid")) => {
                blend_chain_inner_support(b, links, r, feature, k, tol, closed, end_ext, force_spine, torus_clip, 2)
            }
            x => x,
        },
        x => x,
    }
}

/// The marker error of a build that needs the neighbouring patches (see `blend_chain_inner_with`).
const NEED_SUPPORT: &str = "needSupport";

/// Does a contact point of the stations lie on a seam where the next patch is not among the faces the feet are looked for on?
/// Those patches (smooth neighbours of the faces of the set) are what the build is then given.
fn contacts_on_open_seams(b: &Body, ctx: &Ctx, nodes: &[Node], closed: bool) -> bool {
    // (the stations at the ends of an open chain touch the seam to the next piece of the profile whatever the plate is: only
    // those farther than two radii from an end, or than a quarter of the chain where it is shorter than eight radii, say that
    // the footprint reaches patches the chain does not run along)
    let ends = if closed || nodes.is_empty() { None } else { Some((nodes[0].st.p, nodes[nodes.len() - 1].st.p)) };
    let reach = {
        let len: f64 = nodes.windows(2).map(|w| w[0].st.p.dist(w[1].st.p)).sum();
        (2.0 * ctx.r).min(0.25 * len)
    };
    let near_end = |p: Vec3| ends.is_some_and(|(a, z)| p.dist(a) < reach || p.dist(z) < reach);
    let is_patch = |f: FaceId| matches!(b.face(f).surface, Surface::BSpline(_));
    // (looked at every few stations, with a box test before any curve is asked: a ring of spans has thousands of stations, and
    // a closest-point search at each against each seam is budget the build did not use before)
    let step = (nodes.len() / 120).max(1);
    for (set, other, pick) in [(&ctx.set1, &ctx.set2, 0usize), (&ctx.set2, &ctx.set1, 1usize)] {
        // the seams of the set's patches that lead to a patch outside both sets
        let mut seams: Vec<(EdgeId, crate::bvh::Aabb)> = vec![];
        for &f in set.iter().filter(|&&f| is_patch(f)) {
            for e in b.face_edges(f) {
                if b.edge_faces(e).iter().any(|g| !set.contains(g) && !other.contains(g) && is_patch(*g)) && !seams.iter().any(|x| x.0 == e) {
                    seams.push((e, crate::bvh::edge_box(b, e).padded(2e-3)));
                }
            }
        }
        if seams.is_empty() {
            continue;
        }
        for n in nodes.iter().step_by(step) {
            let p = if pick == 0 { n.st.a } else { n.st.b };
            if near_end(n.st.p) {
                continue;
            }
            for (e, bx) in &seams {
                if !bx.contains(p) {
                    continue;
                }
                let ed = b.edge(*e);
                if crate::boolean::imprint::dist_in_range(&ed.curve, (ed.t0, ed.t1), p).1 < 2e-3 {
                    return true;
                }
            }
        }
    }
    false
}

#[allow(clippy::too_many_arguments)]
fn blend_chain_inner_support(b: &Body, links: Vec<Link>, r: f64, feature: &str, k: u32, tol: f64, closed: bool, end_ext: f64, force_spine: bool, torus_clip: bool, mode: u8) -> Result<Body, BlendError> {
    // mode 0: the faces the chain runs along, and a request for more (`NEED_SUPPORT`) when the contacts lie on their seams;
    // 1: those and the smooth patches the footprint reaches; 2: the chain's own faces, whatever the contacts do
    let expand = mode == 1;
    LAST_CONVEX.with(|c| c.set(None));
    let mut set1: Vec<FaceId> = vec![];
    let mut set2: Vec<FaceId> = vec![];
    for l in &links {
        if !set1.contains(&l.f1) {
            set1.push(l.f1);
        }
        if !set2.contains(&l.f2) {
            set2.push(l.f2);
        }
    }
    // (a subdivision plate's patches the round's footprint reaches without the rim touching them)
    // (a closed loop only: an open chain that stops at a patch's seam keeps the faces it always had)
    let (set1, set2) = if expand {
        let (a, c) = (smooth_patch_neighbours(b, &set1, &set2, &links, 4.0 * r), smooth_patch_neighbours(b, &set2, &set1, &links, 4.0 * r));
        (a, c)
    } else {
        (set1, set2)
    };
    dbg(&format!("chain: {} links, closed={closed}, {} + {} faces", links.len(), set1.len(), set2.len()));
    let mut ctx = Ctx { b, links, set1, set2, crease: expand, r, sg: 1.0 };
    let sg = ctx.sign_at(0, 0.5)?;
    ctx.sg = sg;
    for li in 0..ctx.links.len() {
        for s in [0.0, 0.5, 1.0] {
            if ctx.sign_at(li, s)? != sg {
                return Err(unsupported("convex and concave stretches in one chain"));
            }
        }
    }
    let convex = sg < 0.0;
    LAST_CONVEX.with(|c| c.set(Some(convex)));
    let mut kk = 0.5 * r;
    // ---- stations (adaptive)
    // On the planes normal to the rim edge (today's march). A one-link ring that this march cannot place (a station solve
    // fails), or that it places too coarsely (a centre step over `r` where the edge step is 0.5 r, or a first fit that leaves
    // its faces by over 0.1 r), is marched again along its own centre curve (`Ctx::spine_march`): the planes normal to the
    // rim all pass through the rim circle's axis, which an oblique tube's ball centre passes close to or never reaches.
    let spine_ok = closed && ctx.links.len() == 1;
    let mut spine = false;
    let rim_nodes = || -> Result<Vec<Node>, BlendError> {
        let mut nodes: Vec<Node> = vec![];
        let mut prev: Option<Station> = None;
        for li in 0..ctx.links.len() {
            let len = b.edge_length(ctx.links[li].e);
            let n = ((len / (0.5 * r)).ceil() as usize).clamp(4, 400);
            for i in 0..=n {
                if li > 0 && i == 0 {
                    continue;
                }
                let s = i as f64 / n as f64;
                let (p, _, _) = ctx.edge_at(li, s);
                let guess = prev.as_ref().map(|q| q.c + (p - q.p));
                let st = ctx.solve(li, s, guess).inspect_err(|e| {
                    dbg(&format!(
                        "station solve failed li={li} s={s:.4} p=({:.4},{:.4},{:.4}): {}",
                        p.x, p.y, p.z, e.detail.as_deref().unwrap_or(&e.code)
                    ));
                })?;
                prev = Some(st.clone());
                nodes.push(Node { li, s, st });
            }
        }
        Ok(nodes)
    };
    let mut nodes: Vec<Node> = if force_spine {
        spine = true;
        ctx.spine_march().map_err(|se| ctx.spine_refusal(&se))?
    } else {
        rim_nodes()?
    };
    if mode == 0 && !force_spine && contacts_on_open_seams(b, &ctx, &nodes, closed) {
        return Err(BlendError::code(NEED_SUPPORT));
    }
    if spine_ok && !spine {
        // (the edge step is len / n; a centre step over r where it is 0.5 r means the centre runs far faster than the rim)
        let len = b.edge_length(ctx.links[0].e);
        let estep = len / nodes.len().saturating_sub(1).max(1) as f64;
        let cstep = nodes.windows(2).map(|w| w[0].st.c.dist(w[1].st.c)).fold(0.0f64, f64::max);
        // (or both contact points stand still while the edge point moves: a ball on the wrong branch of the centre curve, which
        // the rim planes can "converge" to, near the axis they all pass through)
        let stalled = nodes
            .windows(2)
            .filter(|w| {
                let e = w[0].st.p.dist(w[1].st.p);
                e > 0.2 * r && w[0].st.a.dist(w[1].st.a).max(w[0].st.b.dist(w[1].st.b)) < 0.1 * e
            })
            .count()
            >= 2;
        if (estep <= 0.55 * r && cstep > r) || stalled {
            match ctx.spine_march() {
                Ok(sn) => {
                    dbg(&format!("centre step {cstep:.3} (edge step {estep:.3}, stalled contacts {stalled}): marched along the centre curve"));
                    nodes = sn;
                    spine = true;
                }
                // (stalled contacts are a ball on the wrong branch: the rim planes' tool is garbage and its boolean slow, so
                // the ring is refused here, with the limit, when the centre curve cannot be marched either)
                Err(se) if stalled => return Err(ctx.spine_refusal(&se)),
                Err(_) => {}
            }
        }
    }
    // A concave blend is built as a union with the tool: the section polygon reaches `kk` past the two contact points into the
    // material (and diagonally past the corner). Where the wall is thinner than that (a rim 5 mm thick, a 10 mm round) the
    // tool would come out of the far side and stay there as a bulge, valid but wrong: shorten the reach until the polygon's
    // outer corners lie in the material.
    if !convex {
        // (the stations the check looks at: every other one of the chain, and five points along each outer edge of the polygon,
        // corners included, since a wall that is thin where the surface bends leaves the corners in and the strip out)
        // (judged against the faces near the chain only: the nearest feature of a point within the wall's thickness of the
        // chain is one of them, and a search over every face of the part at each of some thousand samples was most of the time)
        // (the faces near the chain, with their boxes: the boxes are cached with the feet's, and are part of the key below)
        let near_faces: Vec<(FaceId, crate::bvh::Aabb)> = {
            let probe: Vec<Vec3> = nodes.iter().step_by(3).chain(nodes.last()).map(|n| n.st.p).collect();
            b.face_ids()
                .map(|f| (f, BOXES.with(|m| *m.borrow_mut().entry(f.idx() as u32).or_insert_with(|| crate::bvh::face_box(b, f)))))
                .filter(|(_, bx)| { let bx = bx.padded(3.0 * r + 0.5); probe.iter().any(|&p| bx.contains(p)) })
                .collect()
        };
        // (the same chain is built again by the retries of a round, the size search among them: the reach found for it is
        // kept, under a key of the radius, the stations and the boxes of the faces near it, so that a part edited under the
        // same chain, a thinner wall, finds its own)
        let box_sum: f64 = near_faces.iter().map(|(_, bx)| bx.min.x + 2.0 * bx.min.y + 3.0 * bx.min.z + 5.0 * bx.max.x + 7.0 * bx.max.y + 11.0 * bx.max.z).sum();
        let key = (r.to_bits(), nodes.len(), nodes[0].st.c.x.to_bits() ^ nodes[nodes.len() / 2].st.c.y.to_bits().rotate_left(7), box_sum.to_bits());
        if let Some((_, k)) = KK_CACHE.with(|c| c.borrow().iter().find(|x| x.0 == key).cloned()) {
            kk = k;
        } else {
            // A point of the polygon lies within 1.5 k of the nearest contact surface (it is that deep behind a contact point, or
            // on the diagonal between two), so the face that is nearest to it has it inside its box padded by 2 k + 0.05: only
            // those faces are asked, per point (a few instead of every face near the chain). A point none of them reaches is
            // farther than that from the part, which is outside it.
            let outside = |p: Vec3, k: f64| {
                let faces: Vec<FaceId> = near_faces.iter().filter(|(_, bx)| bx.padded(2.0 * k + 0.05).contains(p)).map(|x| x.0).collect();
                let res = ck_topo::region::nearest_boundary_in(b, &faces, p);
                let out = match res {
                    None => true,
                    Some((d, side)) => d > 1e-3 && side >= 0.0,
                };
                if out && super::diag::on() {
                    dbg(&format!("backing reach: k {k:.4} point ({:.4},{:.4},{:.4}) outside: nearest {:?} among {} faces", p.x, p.y, p.z, res, faces.len()));
                }
                out
            };
            let in_material = |k: f64| {
                nodes.iter().step_by(2).chain(nodes.last()).all(|n| match section(&n.st, sg, r, k) {
                    Ok(sc) => {
                        let (b2, q, a2) = (sc.pts[NV], sc.pts[NV + 1], sc.pts[NV + 2]);
                        // (the strips between the corners are straight across the section: they leave a wall that bends
                        // away under them as well, so the outer edges of the polygon are sampled along their length)
                        (0..=4).all(|i| {
                            let t = i as f64 / 4.0;
                            [b2 + (q - b2) * t, q + (a2 - q) * t].iter().all(|&p| !outside(p, k))
                        })
                    }
                    Err(_) => true,
                })
            };
            for f in [1.0, 0.6, 0.35, 0.2, 0.1, 0.05, 0.02] {
                kk = 0.5 * r * f;
                if in_material(kk) {
                    break;
                }
            }
            KK_CACHE.with(|c| {
                let mut c = c.borrow_mut();
                if c.len() >= 32 {
                    c.clear();
                }
                c.push((key, kk));
            });
        }
        dbg(&format!("backing reach kk = {kk:.4} (r = {r})"));
    }
    if super::diag::on_level(2) {
        for n in &nodes {
            let st = &n.st;
            eprintln!("  node l{} s{:.3} p({:.3},{:.3},{:.3}) a({:.3},{:.3},{:.3}) b({:.3},{:.3},{:.3}) c({:.3},{:.3},{:.3})", n.li, n.s, st.p.x, st.p.y, st.p.z, st.a.x, st.a.y, st.a.z, st.b.x, st.b.y, st.b.z, st.c.x, st.c.y, st.c.z);
        }
    }
    if std::env::var("CK_FF_STOP").as_deref() == Ok("1") {
        return Err(failed("stopped"));
    }
    let secs_of = |nodes: &[Node]| -> Result<Vec<Sec>, BlendError> { nodes.iter().map(|n| section(&n.st, sg, r, kk)).collect() };
    for round in 0..16 {
        let secs = secs_of(&nodes)?;
        let ps: Vec<Vec3> = nodes.iter().map(|n| n.st.p).collect();
        let fit = fit_cols(&secs, &ps)?;
        let mut insert: Vec<(usize, usize, f64)> = vec![]; // (node index after which, link, s)
        let mut worst = 0.0f64;
        let mut worst_at = 0usize;
        for i in 0..nodes.len() - 1 {
            let (n0, n1) = (&nodes[i], &nodes[i + 1]);
            let (li, s0) = if n0.li == n1.li { (n1.li, n0.s) } else { (n1.li, 0.0) };
            let sm = 0.5 * (s0 + n1.s);
            // the fitted contact curves must stay on their faces between stations
            let mut dev = 0.0f64;
            for f in [0.25, 0.5, 0.75] {
                let u = fit.u[i] + (fit.u[i + 1] - fit.u[i]) * f;
                for (col, set) in [(0usize, &ctx.set1), (NV - 1, &ctx.set2)] {
                    let q = fit.cols[col].eval(u);
                    if let Some((pt, _)) = foot_set(b, set, q) {
                        dev = dev.max(pt.dist(q));
                    }
                }
            }
            if dev > worst {
                worst_at = i;
            }
            worst = worst.max(dev);
            if dev > FIT_TOL {
                insert.push((i, li, sm));
            }
        }
        dbg(&format!(
            "fit round {round}: {} nodes, worst on-face deviation {worst:.2e} at node {worst_at} (link {} s {:.4}, p=({:.3},{:.3},{:.3}))",
            nodes.len(), nodes[worst_at].li, nodes[worst_at].s, nodes[worst_at].st.p.x, nodes[worst_at].st.p.y, nodes[worst_at].st.p.z
        ));
        // a first fit far off its faces: the stations on the rim planes are too coarse for the ball centre's path
        if round == 0 && spine_ok && !spine && worst > 0.1 * r {
            if let Ok(sn) = ctx.spine_march() {
                dbg(&format!("first fit leaves its faces by {worst:.3}: marched along the centre curve"));
                nodes = sn;
                spine = true;
                continue;
            }
        }
        if insert.is_empty() {
            break;
        }
        let mut inserted: Vec<(usize, Node)> = vec![];
        let mut failed_at: Option<BlendError> = None;
        for &(i, li, sm) in insert.iter().rev() {
            // (the warm starts are those of the last node solved, which is far from this one: stale on a closed spline face; the
            // other faces keep theirs, as every blend before the sweep tube fixes did)
            forget_closed_spline_hints(b);
            let st = if spine {
                ctx.spine_between(&nodes[i], &nodes[i + 1])
            } else {
                let guess = Some((nodes[i].st.c + nodes[i + 1].st.c) * 0.5);
                ctx.solve(li, sm, guess).map(|st| Node { li, s: sm, st })
            };
            match st {
                Ok(nd) => inserted.push((i, nd)),
                Err(e) => {
                    failed_at = Some(e);
                    break;
                }
            }
        }
        if let Some(e) = failed_at {
            // (on the rim planes the caller marches the ring along the centre curve instead; there, it is the refusal)
            return Err(if spine && force_spine { ctx.spine_refusal(&e) } else { e });
        }
        for (i, nd) in inserted {
            nodes.insert(i + 1, nd);
        }
        if nodes.len() > 1500 {
            break;
        }
    }
    if std::env::var("CK_FF_STOP").as_deref() == Ok("2") {
        return Err(failed("stopped after fit"));
    }
    // A ring starts and closes at a vertex of the body, where the faces of a split wall meet. A tool whose seam sits on
    // that vertex has its seam lines run along the body's own edge, and the imprint cannot tell the two apart. Start
    // the ring in the middle of its first link instead.
    let mut ring_start = false;
    // the section where the ring tool's second half starts (the first half starts at section 0): the middle of the
    // opposite link, again away from the body's own vertices
    let mut ring_split = nodes.len() / 2;
    if closed && ctx.links.len() >= 2 {
        let first: Vec<usize> = (0..nodes.len()).filter(|&i| nodes[i].li == 0).collect();
        if first.len() >= 3 {
            let m = first[first.len() / 2];
            nodes.pop();
            nodes.rotate_left(m);
            let head = nodes[0].clone();
            nodes.push(head);
            ring_start = true;
            let opposite: Vec<usize> = (0..nodes.len()).filter(|&i| nodes[i].li == ctx.links.len() / 2).collect();
            if opposite.len() >= 3 {
                ring_split = opposite[opposite.len() / 2];
            }
        }
    }
    let mut secs = secs_of(&nodes)?;
    let mut ps: Vec<Vec3> = nodes.iter().map(|n| n.st.p).collect();
    let end_info = |end: usize| -> (ck_topo::body::VertexId, Vec<FaceId>) {
        let l = &ctx.links[if end == 0 { 0 } else { ctx.links.len() - 1 }];
        let ed = b.edge(l.e);
        let v = if (end == 0) == l.fwd { ed.v0 } else { ed.v1 };
        let fs: Vec<FaceId> = b
            .face_ids()
            .filter(|&f| f != l.f1 && f != l.f2 && b.face_edges(f).iter().any(|&e| b.edge(e).v0 == v || b.edge(e).v1 == v))
            .collect();
        (v, fs)
    };
    // planes that trim the finished tool (a convex chain that ends in a concave corner), stations put before the chain
    let mut trims: Vec<(Vec3, Vec3)> = vec![];
    // the surface of an earlier round (a quarter tube on a plane) that cuts the finished tool: (centre on the axis, up, major, minor)
    let mut torus_clips: Vec<(Vec3, Vec3, f64, f64, FaceName)> = vec![];
    // curved faces of joined material that cut the finished tool (`trim_tool_face`)
    // (with the chain end and how far from it the tool runs into that material)
    let mut curved_trims: Vec<(FaceId, Vec3, f64)> = vec![];
    let mut pre = 0usize;
    // ends whose cap lies in the end face's plane
    let mut plane_caps = [false; 2];
    if closed {
        // a ring has no ends: the sweep closes on itself. Force the last
        // section onto the first so the fitted strip surfaces (and their rails)
        // are exactly closed in u.
        let last = nodes.len() - 1;
        nodes[last].st = nodes[0].st.clone();
        secs[last] = secs[0].clone();
        ps[last] = ps[0];
    } else if convex {
        let m = end_ext * r;
        let shift = |s: &Sec, d: Vec3| Sec { pts: s.pts.map(|p| p + d), d0: s.d0, d1: s.d1 };
        for end in [0usize, 1] {
            let last = nodes.len() - 1;
            let nd = nodes[if end == 0 { 0 } else { last }].clone();
            let t_out = if end == 0 { -nd.st.t } else { nd.st.t };
            if let Some(cut) = flush_section_end(b.vertex(end_info(end).0).p) {
                if let Some((o, n)) = cut {
                    let out = extend_short_beyond(&ctx, &nd, t_out, o, n, r, sg, kk)?;
                    for (sc, p) in out {
                        if end == 0 {
                            secs.insert(0, sc);
                            ps.insert(0, p);
                            pre += 1;
                        } else {
                            secs.push(sc);
                            ps.push(p);
                        }
                    }
                    trims.push((o, n));
                }
                continue;
            }
            // A neighbouring plane whose material lies behind the chain end (the edge runs down into a floor, a concave
            // corner): a prism past the end would cut into that material. The tool then continues along the faces past
            // the plane and is trimmed to it, its cap flush with the plane.
            let (ev, fs) = end_info(end);
            let floor = fs
                .iter()
                .filter_map(|&f| match &b.face(f).surface {
                    Surface::Plane { frame } => Some((b.planar_normal(f).dot(t_out), frame.o, b.planar_normal(f))),
                    _ => None,
                })
                .filter(|x| x.0 < -0.1)
                .min_by(|a, c| a.0.total_cmp(&c.0));
            let idx = if end == 0 { 0 } else { secs.len() - 1 };
            if let Some((_, o, n)) = floor {
                let out = extend_beyond(&ctx, &nd, t_out, o, n, -1.0, r, sg, kk)?;
                for (sc, p) in out {
                    if end == 0 {
                        secs.insert(0, sc);
                        ps.insert(0, p);
                        pre += 1;
                    } else {
                        secs.push(sc);
                        ps.push(p);
                    }
                }
                trims.push((o, n));
            } else if let Some(cf) = CURVED_TRIM.with(|c| c.get()).then(|| curved_floor(b, ev, &fs, t_out)).flatten() {
                // a curved face of joined material ahead (see `trim_tool_face`): the tool runs on until its section lies in
                // that material, and is cut back to the face's surface
                let inside = |p: Vec3| foot(b, cf, p).is_some_and(|(q, n)| (p - q).dot(n) < -1e-3);
                let out = extend_beyond_until(&ctx, &nd, t_out, r, sg, kk, &|sc: &Sec| sc.pts.iter().all(|p| inside(*p)))?;
                let vp = b.vertex(ev).p;
                let reach = out.iter().flat_map(|(sc, _)| sc.pts.iter()).chain(secs[idx].pts.iter()).map(|p| p.dist(vp)).fold(0.0f64, f64::max);
                for (sc, p) in out {
                    if end == 0 {
                        secs.insert(0, sc);
                        ps.insert(0, p);
                        pre += 1;
                    } else {
                        secs.push(sc);
                        ps.push(p);
                    }
                }
                // (one solid serves both ends on one cylinder or closed extrusion: it is the whole of that material)
                let global = !matches!(&b.face(cf).surface, Surface::Extrusion { profile, dir } if planar_profile(profile, *dir).is_some_and(|x| !x.2));
                if !(global && curved_trims.iter().any(|x| x.0 == cf)) {
                    curved_trims.push((cf, vp, reach));
                }
            } else {
                let d = t_out * m;
                // a chain end on a twisted face: the ball is carried on along the faces (a straight shift of the
                // section leaves the twisted face, and its contact curve then misses the face's boundary edge)
                let on_screw = [ctx.links[nd.li].f1, ctx.links[nd.li].f2].iter().any(|&f| matches!(b.face(f).surface, Surface::Screw { .. }));
                let carried = on_screw
                    .then(|| ctx.solve_with(nd.li, nd.s, Some(nd.st.c + d), Some((nd.st.p + d, t_out))).and_then(|st| section(&st, sg, r, kk)))
                    .and_then(|x| x.ok());
                let sh = carried.unwrap_or_else(|| shift(&secs[idx], d));
                if end == 0 {
                    secs.insert(0, sh);
                    ps.insert(0, nd.st.p + d);
                    pre += 1;
                } else {
                    secs.push(sh);
                    ps.push(nd.st.p + d);
                }
            }
        }
    } else {
        for end in [0usize, 1] {
            let (ev, fs) = end_info(end);
            if let Some(cut) = flush_section_end(b.vertex(ev).p) {
                if let Some((o, n)) = cut {
                    let nd = nodes[if end == 0 { 0 } else { nodes.len() - 1 }].clone();
                    let t_out = if end == 0 { -nd.st.t } else { nd.st.t };
                    let out = extend_short_beyond(&ctx, &nd, t_out, o, n, r, sg, kk)?;
                    for (sc, p) in out {
                        if end == 0 {
                            secs.insert(0, sc);
                            ps.insert(0, p);
                            pre += 1;
                        } else {
                            secs.push(sc);
                            ps.push(p);
                        }
                    }
                    trims.push((o, n));
                }
                continue;
            }
            let plane = fs.iter().find_map(|&f| match &b.face(f).surface {
                Surface::Plane { frame } => Some((frame.o, b.planar_normal(f))),
                _ => None,
            });
            let Some((o, n)) = plane else {
                // (name the faces the end runs into: at a blade root it is the hub, at the sharp tip of a drafted
                // pocket the floor or a cone, and the remedy differs)
                let kinds: Vec<&str> = fs.iter().map(|&f| b.face(f).surface.kind()).collect();
                if let Some(tf) = fs.iter().copied().find(|&f| matches!(b.face(f).surface, Surface::Torus { .. })) {
                    // The end runs into the torus of an earlier round. The ball can follow the faces only as far as the
                    // flat face the torus rises from (the plate top an earlier round of its rim edge starts on): past
                    // that plane the contact leaves the plane face the round rolls on. The tool runs on along the faces
                    // to the end and is trimmed to that plane, its cap flush with it.
                    let nd = &nodes[if end == 0 { 0 } else { nodes.len() - 1 }];
                    let t_out = if end == 0 { -nd.st.t } else { nd.st.t };
                    let tedges = b.face_edges(tf);
                    let el = &ctx.links[if end == 0 { 0 } else { ctx.links.len() - 1 }];
                    let base = b.face_ids().filter(|&g| g != tf && g != el.f1 && g != el.f2).find_map(|g| {
                        let Surface::Plane { frame } = &b.face(g).surface else { return None };
                        let n = b.planar_normal(g);
                        let shares = b.face_edges(g).iter().any(|e| tedges.contains(e));
                        (shares && n.dot(t_out) > 0.99).then_some((frame.o, n))
                    });
                    if let Some((o, n)) = base {
                        let behind = (nd.st.p - o).dot(n) > 1e-3 * r;
                        let sec_beyond = secs[if end == 0 { 0 } else { secs.len() - 1 }].pts.iter().all(|p| (*p - o).dot(n) > 1e-6);
                        let inside = nodes.iter().any(|m| (m.st.p - o).dot(n) < -1e-3 * r);
                        if behind && sec_beyond && inside {
                            // The round does not stop at the plate top: it follows the faces on up and over the earlier
                            // round (the plane face the torus rises from is the plate top, the torus a quarter of a
                            // tube standing on it), and is cut off by the surface of that earlier round, so the earlier
                            // round runs on, continuous, along the filled corner. (When the torus is not a quarter
                            // tube on the plane, the cut stays flush with the plane.)
                            if let Surface::Torus { frame, major, minor } = &b.face(tf).surface {
                                let on_plane = torus_clip && ((o - frame.o).dot(n) + *minor).abs() < 1e-6 && n.dot(frame.z).abs() > 1.0 - 1e-9;
                                if on_plane {
                                    let top = b.vertex(ev).p;
                                    let out = extend_beyond(&ctx, nd, t_out, top, n, 1.0, r, sg, kk)?;
                                    for (sc, p) in out {
                                        if end == 0 {
                                            secs.insert(0, sc);
                                            ps.insert(0, p);
                                            pre += 1;
                                        } else {
                                            secs.push(sc);
                                            ps.push(p);
                                        }
                                    }
                                    TORUS_CLIP_USED.with(|c| c.set(true));
                                    torus_clips.push((frame.o, n, *major, *minor, b.face(tf).name.clone()));
                                    continue;
                                }
                            }
                            trims.push((o, -n));
                            continue;
                        }
                    }
                    // the end runs into the torus of an earlier round (a round of the top edge of a plate that this edge
                    // meets): the ball would have to leave the face onto that blend, and no corner patch joins the two
                    let p = b.vertex(ev).p;
                    let hint = format!(
                        "this round ends at ({:.3}, {:.3}, {:.3}) on the torus of an earlier round, and a concave round is only built up to a flat face, not onto another round (at any radius). Leave the edges that run into the earlier round out of this selection (the others, whose ends lie on flat faces, still round), or leave the earlier round off this corner",
                        p.x, p.y, p.z
                    );
                    return Err(unsupported_hint("concave chain end is not on a planar face", &hint));
                }
                let hint = format!(
                    "a concave free-form blend ends only on a plane, and this end meets {} ({}). Select the edges the blend runs on into past this end so the chain is closed (at a blade root: every blade-face / hub edge of the loop), or round the corner first so the edge ends on a flat face (a sharp tip between two walls: give it a small radius in the sketch)",
                    if kinds.len() == 1 { "a curved face" } else { "curved faces" },
                    kinds.join(", ")
                );
                return Err(unsupported_hint("concave chain end is not on a planar face", &hint));
            };
            let idx = if end == 0 { 0 } else { secs.len() - 1 };
            let before = (secs[idx].clone(), ps[idx]);
            let ni = if end == 0 { 0 } else { nodes.len() - 1 };
            // the end station with its centre IN the end plane (its section
            // then lies in that plane, so the cap coincides with the face)
            {
                let nd = &nodes[ni];
                let st = ctx.solve_with(nd.li, nd.s, Some(nd.st.c), Some((o, n)))?;
                secs[idx] = section(&st, sg, r, kk)?;
                ps[idx] = st.p;
            }
            if super::diag::on() {
                for (nm, pt, set) in [("A", secs[idx].pts[0], &ctx.set1), ("B", secs[idx].pts[NV - 1], &ctx.set2)] {
                    for &f in set.iter() {
                        for e in b.face_edges(f) {
                            let ed = b.edge(e);
                            let d = crate::boolean::imprint::dist_in_range(&ed.curve, (ed.t0, ed.t1), pt).1;
                            if d < 1e-2 {
                                dbg(&format!("end {end}: {nm} end is {d:.2e} from edge {:?} of {}", e, b.face_id_str(f)));
                            }
                        }
                    }
                }
            }
            let mut moved = 0.0f64;
            let mut flat = secs[idx].clone();
            for p in flat.pts.iter_mut() {
                let d = (*p - o).dot(n);
                moved = moved.max(d.abs());
                *p = *p - n * d;
            }
            if moved <= 0.02 * r {
                secs[idx] = flat;
                ps[idx] = ps[idx] - n * (ps[idx] - o).dot(n);
                plane_caps[end] = true;
                continue;
            }
            // The faces meet the end plane at an angle (a tapered wall running into a flat end): the section cannot lie
            // in the plane. The tool runs on past the plane along the faces and is trimmed to it.
            secs[idx] = before.0;
            ps[idx] = before.1;
            let nd = nodes[ni].clone();
            let t_out = if end == 0 { -nd.st.t } else { nd.st.t };
            let out = extend_beyond(&ctx, &nd, t_out, o, n, 1.0, r, sg, kk)?;
            for (sc, p) in out {
                if end == 0 {
                    secs.insert(0, sc);
                    ps.insert(0, p);
                    pre += 1;
                } else {
                    secs.push(sc);
                    ps.push(p);
                }
            }
            trims.push((o, -n));
        }
    }
    let fit = fit_cols(&secs, &ps)?;
    // chain parameter of every link junction (a blend face per link, like
    // one fillet per edge): the last station of link L-1
    let mut junction_u: Vec<f64> = (1..ctx.links.len())
        .filter_map(|l| nodes.iter().rposition(|n| n.li == l - 1).map(|i| fit.u[i + pre]))
        .collect();
    if ring_start {
        // (the ring was rotated: a junction is where a link's first station is, and the first link's start is mid-ring)
        junction_u = (1..ctx.links.len()).filter_map(|l| nodes.iter().position(|n| n.li == l).map(|i| fit.u[i + pre])).collect();
        if let Some(i) = nodes.iter().position(|n| n.li == 0 && n.s == 0.0) {
            junction_u.push(fit.u[i + pre]);
        }
        junction_u.sort_by(|a, c| a.total_cmp(c));
    } else if closed {
        // the junction where the ring closes (last link meets the first)
        junction_u.push(1.0);
    }
    // A ring is fitted and built as two sweeps (sections 0 to `m`, `m` back to 0): the strips are B-spline surfaces, which have
    // no period, and a closed one has its first and last rows on one curve, so a point there projects to either end.
    let ring_m = ring_split.clamp(1, secs.len().saturating_sub(2).max(1));
    let halves: Option<[Fit; 2]> = if closed { Some([fit_cols(&secs[..=ring_m], &ps[..=ring_m])?, fit_cols(&secs[ring_m..], &ps[ring_m..])?]) } else { None };
    let mut tool = build_tool(&fit, &secs, feature, k, plane_caps, b, &ctx.links, &end_info, tol, closed, ring_m, halves.as_ref())?;
    for (i, &(o, n)) in trims.iter().enumerate() {
        // (both ends of a chain trimmed by one plane, a wall's top at both ends of a tower foot's chain: the second cut is the
        // first again, and a cut along the cap it left does not close; only there: other chains keep every cut as before)
        if MULTI_CUT.with(|c| c.get()) && trims[..i].iter().any(|&(o2, n2)| n2.dot(n) > 1.0 - 1e-12 && (o2 - o).dot(n).abs() < 1e-9 * (1.0 + o.len())) {
            continue;
        }
        tool = trim_tool(&tool, o, n, &FaceName::blend(feature, k))?;
    }
    for (c, up, major, minor, name) in &torus_clips {
        tool = trim_tool_torus(&tool, *c, *up, *major, *minor, name, &FaceName::blend(feature, k))?;
    }
    for &(cf, at, reach) in &curved_trims {
        let before = ck_topo::mass::mass_props(&tool).volume;
        tool = trim_tool_face(&tool, b, cf, at, reach, &FaceName::blend(feature, k))?;
        if super::diag::on() {
            let names: Vec<String> = tool.face_ids().map(|f| tool.face_id_str(f)).collect();
            dbg(&format!("tool cut back to {}: volume {before:.4} -> {:.4}, faces {names:?}", b.face_id_str(cf), ck_topo::mass::mass_props(&tool).volume));
        }
    }
    if std::env::var("CK_FF_STOP").as_deref() == Ok("3") {
        return Err(failed("stopped after tool"));
    }
    // ---- apply
    let blend_name = FaceName::blend(feature, k);
    let mut hint: Vec<String> = vec![];
    for l in &ctx.links {
        for f in [l.f1, l.f2] {
            let id = b.face_id_str(f);
            if !hint.contains(&id) {
                hint.push(id);
            }
        }
    }
    // (the contact rails are looked for between the faces the chain runs along, as they always were; the faces the wider build
    // adds are part of them only there)
    let f1set: Vec<FaceId> = if expand { ctx.set1.clone() } else { ctx.links.iter().map(|l| l.f1).collect() };
    let f2set: Vec<FaceId> = if expand { ctx.set2.clone() } else { ctx.links.iter().map(|l| l.f2).collect() };
    // (a ring tool has two faces of each name, one per half)
    let named = |n: FaceName| -> Vec<FaceId> { tool.face_ids().filter(|&f| tool.face(f).name == n).collect() };
    let blend_fs = named(blend_name.clone());
    let leg_as = named(FaceName::other(feature, "TA4"));
    let leg_bs = named(FaceName::other(feature, "TA1"));
    let Some(&blend_f) = blend_fs.first() else { return Err(failed("tool lost its blend face")) };
    if leg_as.is_empty() {
        return Err(failed("tool leg A"));
    }
    if leg_bs.is_empty() {
        return Err(failed("tool leg B"));
    }
    // the contact curves, one per tool half (a chain's tool is one piece, a ring's two)
    let (curves_a, curves_b): (Vec<Curve>, Vec<Curve>) = match &halves {
        Some(hs) => (hs.iter().map(|h| Curve::BSpline(h.cols[0].clone())).collect(), hs.iter().map(|h| Curve::BSpline(h.cols[NV - 1].clone())).collect()),
        None => (vec![Curve::BSpline(fit.cols[0].clone())], vec![Curve::BSpline(fit.cols[NV - 1].clone())]),
    };
    let hook = |f: FaceId, g: FaceId| -> Option<Vec<Curve>> {
        if blend_fs.contains(&g) && (f1set.contains(&f) || f2set.contains(&f)) {
            return Some(vec![]);
        }
        // (the tool's face on a curved face it was cut back to lies on that face's own surface: no curves between the two,
        // the other faces of the tool bound it there)
        if !curved_trims.is_empty() && !matches!(b.face(f).surface, Surface::Plane { .. } | Surface::Cylinder { .. }) && tool.face(g).surface == b.face(f).surface {
            return Some(vec![]);
        }
        if let Some(i) = leg_as.iter().position(|&x| x == g) {
            if f1set.contains(&f) {
                return Some(vec![curves_a[i.min(curves_a.len() - 1)].clone()]);
            }
        }
        if let Some(i) = leg_bs.iter().position(|&x| x == g) {
            if f2set.contains(&f) {
                return Some(vec![curves_b[i.min(curves_b.len() - 1)].clone()]);
            }
        }
        None
    };
    let op = if convex { Op::Cut } else { Op::Union };
    let join = |weld: f64| -> Result<(Body, f64), BlendError> {
        // (a ring of several links: a tool of strips fitted to a different wall each)
        let apply = if closed && ctx.links.len() >= 2 { apply_tool_hooked_ring } else { apply_tool_hooked };
        // (an earlier round's torus the tool was cut by: its fragments on both sides of the tool's end merge into one face)
        let old_merge = crate::boolean::assemble::MERGE_TORI.with(|c| c.replace(!torus_clips.is_empty()));
        // (a tool cut back to a curved face of the body has a face on that face's surface: the pieces of the body's face on both
        // sides of the tool's edges are one face again)
        let old_same = crate::boolean::assemble::MERGE_SAME.with(|c| c.replace(!curved_trims.is_empty()));
        let applied = apply(b, &tool, op, &blend_name, hint.clone(), weld, Some(&hook));
        crate::boolean::assemble::MERGE_SAME.with(|c| c.set(old_same));
        crate::boolean::assemble::MERGE_TORI.with(|c| c.set(old_merge));
        let (mut out, _) = applied?;
        // A check that does not depend on how the tool was made: the faces the tool leaves in the result besides the blend (its
        // backing strips) must lie on or inside the part the round was made on. A strip that comes out of the far side of a thin
        // wall stays as material nobody asked for, and the result is closed and valid all the same.
        dbg("tool applied; checking the backing");
        if !convex {
            let prefix = format!("{feature}.TA");
            // (how far a surviving strip may lie off the part: the sag of its fit grows with the size of the round (0.021 on a round of
            // radius 8 on a curved shell that always built), while a strip that came out of a wall of a small round was 0.023 to 0.039
            // outside; 0.5 % of the radius, and 0.02 as the floor)
            let out_tol = 0.02f64.max(0.005 * r);
            for f in out.face_ids().collect::<Vec<_>>() {
                if !out.face_id_str(f).starts_with(&prefix) {
                    continue;
                }
                if super::diag::on() {
                    let area = ck_topo::mass_exact::face_vector_area(&out, f).len();
                    let es: Vec<String> = out
                        .face_edges(f)
                        .into_iter()
                        .map(|e| {
                            let ed = out.edge(e);
                            let (p, q) = (out.vertex(ed.v0).p, out.vertex(ed.v1).p);
                            let dmax = (0..=8).map(|i| ck_topo::region::nearest_boundary_distance(b, ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * (i as f64 / 8.0))).unwrap_or(0.0)).fold(0.0f64, f64::max);
                            format!("{:?} {} ({:.3},{:.3},{:.3})->({:.3},{:.3},{:.3}) dmax {:.4} faces {:?}", e, ed.curve.kind(), p.x, p.y, p.z, q.x, q.y, q.z, dmax, out.edge_faces(e).iter().map(|&g| out.face_id_str(g)).collect::<Vec<_>>())
                        })
                        .collect();
                    dbg(&format!("TA face {} {:?} kind {} area {:.4}: {}", out.face_id_str(f), f, out.face(f).surface.kind(), area, es.join(" ; ")));
                }
                // (the faces of the part near this strip: its distance from the part is at most theirs, within the 0.1 looked at)
                let fb = crate::bvh::face_box(&out, f).padded(0.1);
                let cands: Vec<FaceId> = b.face_ids().filter(|&g| crate::bvh::face_box(b, g).overlaps(&fb)).collect();
                // The strip's own trim region, sampled at a fixed spacing along both its directions, however long the strip is (it
                // may run round the whole loop, or be a sliver in a groove of the part under it): the box of its edges in its surface
                // parameters, a grid over that, the samples inside the face judged by their distance from the part. One sample
                // outside by more than the tolerance refuses the result: a strip left standing in the air is material nobody asked for.
                let sf = &out.face(f).surface;
                let mut uv: Vec<(f64, f64)> = vec![];
                for e in out.face_edges(f) {
                    let ed = out.edge(e);
                    for i in 0..=12 {
                        let (u, v, _) = sf.closest_point(ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * (i as f64 / 12.0)));
                        uv.push((u, v));
                    }
                }
                if uv.is_empty() {
                    continue;
                }
                let (mut u0, mut u1, mut v0, mut v1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
                for &(u, v) in &uv {
                    u0 = u0.min(u);
                    u1 = u1.max(u);
                    v0 = v0.min(v);
                    v1 = v1.max(v);
                }
                let along = |a: (f64, f64), c: (f64, f64)| {
                    let n = 16;
                    (0..n).map(|i| sf.eval(a.0 + (c.0 - a.0) * (i as f64 / n as f64), a.1 + (c.1 - a.1) * (i as f64 / n as f64)).dist(sf.eval(a.0 + (c.0 - a.0) * ((i + 1) as f64 / n as f64), a.1 + (c.1 - a.1) * ((i + 1) as f64 / n as f64)))).sum::<f64>()
                };
                let (lu, lv) = (along((u0, 0.5 * (v0 + v1)), (u1, 0.5 * (v0 + v1))), along((0.5 * (u0 + u1), v0), (0.5 * (u0 + u1), v1)));
                // (a spacing of a fiftieth of the reach, 0.02 at the least, widened only to keep a very large strip to a few thousand samples)
                let h = (0.02f64).max(0.02 * kk).max(((lu * lv) / 4000.0).sqrt());
                let (nu, nv) = (((lu / h).ceil() as usize).clamp(2, 400), ((lv / h).ceil() as usize).clamp(2, 400));
                let mut worst: Option<(f64, Vec3)> = None;
                let mut n_in = 0usize;
                for i in 0..=nu {
                    for j in 0..=nv {
                        let p = sf.eval(u0 + (u1 - u0) * (i as f64 / nu as f64), v0 + (v1 - v0) * (j as f64 / nv as f64));
                        if crate::boolean::classify::point_in_face(&out, f, p, 1e-6) == crate::boolean::classify::Where::Out {
                            continue;
                        }
                        n_in += 1;
                        match ck_topo::region::nearest_boundary_in(b, &cands, p) {
                            // (no face of the part within 0.1 of it: the strip is in the air)
                            None => {
                                worst = Some((f64::INFINITY, p));
                            }
                            Some((away, side)) if away > out_tol && side >= 0.0 && worst.is_none_or(|w| away > w.0) => worst = Some((away, p)),
                            _ => {}
                        }
                    }
                }
                dbg(&format!("backing face {}: {n_in} samples at {h:.3}, worst {:?}", out.face_id_str(f), worst));
                if let Some((away, p)) = worst {
                    let how = if away.is_finite() {
                        format!("lies up to {away:.3} outside the part, the wall is too thin or the surface bends away under it too much for this radius")
                    } else {
                        "stands clear of the part, which the round's size does not fit between its faces".to_string()
                    };
                    return Err(failed_hint(
                        &format!("the round's backing face {} {how} (at ({:.3}, {:.3}, {:.3}))", out.face_id_str(f), p.x, p.y, p.z),
                        "use a smaller radius",
                    ));
                }
            }
        }
        dbg("backing checked");
        // the imprint welded at FF_TOL: put the vertices back on their faces and
        // re-fit edges to them, so the result validates at the model tolerance
        // (the blend surface a junction arc is cut from, and its parameter on it: a ring has one surface per half)
        let (surfs, junctions): (Vec<BSplineSurface>, Vec<(usize, f64)>) = match &halves {
            Some(hs) => {
                let um = fit.u[ring_m];
                let js = junction_u.iter().map(|&u| if u <= um + 1e-12 { (0, u / um) } else { (1, (u - um) / (1.0 - um)) }).collect();
                (hs.iter().filter_map(|h| blend_patch(h).ok()).collect(), js)
            }
            None => (
                match &tool.face(blend_f).surface {
                    Surface::BSpline(bs) => vec![(**bs).clone()],
                    _ => vec![],
                },
                junction_u.iter().map(|&u| (0, u)).collect(),
            ),
        };
        split_blend_at_links(&mut out, &blend_name, &surfs, &junctions, weld);
        // (vertices that coincide with a tool vertex take the tool's exact spot:
        // it lies on all the faces it joins)
        if super::diag::on_level(3) {
            for v in out.vertex_ids() {
                eprintln!("PRE-SNAP VERT {:?} {:?}", v, out.vertex(v).p);
            }
            for v in tool.vertex_ids() {
                eprintln!("TOOL VERT {:?} {:?}", v, tool.vertex(v).p);
            }
        }
        for v in out.vertex_ids().collect::<Vec<_>>() {
            let p = out.vertex(v).p;
            let near = tool.vertex_ids().map(|w| tool.vertex(w).p).filter(|q| q.dist(p) <= 2.0 * FF_TOL).min_by(|a, b| a.dist(p).total_cmp(&b.dist(p)));
            if let Some(q) = near {
                out.vertex_mut(v).p = q;
            }
        }
        // (only slivers the imprint made: a short edge of the input between two of its own vertices, far from the blend
        // or not, is model geometry; collapsing one moved its neighbours' ends by its length and left their edges off
        // their faces, e.g. a 7.5e-4 mm edge of the fan shroud's grille ring)
        let input_verts: Vec<Vec3> = b.vertex_ids().map(|v| b.vertex(v).p).collect();
        collapse_short_edges_keeping(&mut out, 6.0 * FF_TOL, &input_verts);
        let off = settle_round(b, &mut out, tol);
        Ok((out, off))
    };
    let (out, off) = join(tol.max(FF_TOL))?;
    // (a corner between faces that meet nearly flat: the loose weld put it up to 1e-3 away and the clean-up found no spot on all
    // of them near enough. Welded tightly it is where the faces meet)
    if off > 1.0 && !ck_core::budget::expired() {
        dbg(&format!("a corner of the round is {off:.1} times too far off its faces: joined again at a tight weld"));
        if let Ok((tight, o)) = join(0.1 * FF_TOL) {
            if o < off {
                return Ok(tight);
            }
        }
    }
    Ok(out)
}

/// Stations of the chain end `nd` carried on along the faces (the ball centre solved on planes normal to the edge,
/// `t_out` away from the chain) until the whole section lies on the far side of the plane `(o, n)`: `beyond` = -1.0
/// behind it (the material side of a face with outward normal `n`), +1.0 in front of it.
#[allow(clippy::too_many_arguments)]
fn extend_beyond(ctx: &Ctx, nd: &Node, t_out: Vec3, o: Vec3, n: Vec3, beyond: f64, r: f64, sg: f64, kk: f64) -> Result<Vec<(Sec, Vec3)>, BlendError> {
    extend_beyond_until(ctx, nd, t_out, r, sg, kk, &|sc: &Sec| sc.pts.iter().all(|p| beyond * (*p - o).dot(n) > 1e-3))
}

/// [`extend_beyond`] for a plane `(o, n)` (`n` towards the chain) that crosses the end section at a slant of a few thousandths
/// (the spring-line plane of [`FLUSH_SECTION_ENDS`]): the run-on starts at a fiftieth of the radius, not twice it, so the
/// stations stay near the end, where the faces still carry the ball.
#[allow(clippy::too_many_arguments)]
fn extend_short_beyond(ctx: &Ctx, nd: &Node, t_out: Vec3, o: Vec3, n: Vec3, r: f64, sg: f64, kk: f64) -> Result<Vec<(Sec, Vec3)>, BlendError> {
    extend_beyond_from(ctx, nd, t_out, r, sg, kk, &|sc: &Sec| sc.pts.iter().all(|p| (*p - o).dot(n) < -1e-3), 0.02)
}

/// [`extend_beyond`] until the last section passes `clear`.
#[allow(clippy::too_many_arguments)]
fn extend_beyond_until(ctx: &Ctx, nd: &Node, t_out: Vec3, r: f64, sg: f64, kk: f64, clear: &dyn Fn(&Sec) -> bool) -> Result<Vec<(Sec, Vec3)>, BlendError> {
    extend_beyond_from(ctx, nd, t_out, r, sg, kk, clear, 2.0)
}

/// [`extend_beyond_until`] with the first run-on `mult0 * r` (doubled up to `32 r`).
#[allow(clippy::too_many_arguments)]
fn extend_beyond_from(ctx: &Ctx, nd: &Node, t_out: Vec3, r: f64, sg: f64, kk: f64, clear: &dyn Fn(&Sec) -> bool, mult0: f64) -> Result<Vec<(Sec, Vec3)>, BlendError> {
    let mut mult = mult0;
    while mult <= 32.0 {
        let mut out: Vec<(Sec, Vec3)> = vec![];
        let mut prev_c = nd.st.c;
        let mut prev_d = 0.0;
        let mut ok = true;
        // (a run-on to a cut plane, an exact joint with another round's section, that has grown past a tenth of the radius:
        // the tool's surface is fitted through these stations and cut there, and two stations over a run-on of a few
        // tenths of the radius put the cut section ~3e-2 off the rolling ball where the path curves (NIST CTC 02 Fillet3,
        // the arcs of a bracket's inner corners); stations at most a twentieth of the radius apart keep it to the build
        // tolerance. A shorter run-on keeps its two)
        let steps = if mult0 < 0.1 { ((mult / 0.05).ceil() as usize).max(2) } else { 2 };
        for frac in (1..=steps).map(|i| i as f64 / steps as f64) {
            let d = mult * r * frac;
            let shifted = nd.st.p + t_out * d;
            let guess = prev_c + t_out * (d - prev_d);
            match ctx.solve_with(nd.li, nd.s, Some(guess), Some((shifted, t_out))).and_then(|st| section(&st, sg, r, kk).map(|sc| (st, sc))) {
                Ok((st, sc)) => {
                    prev_c = st.c;
                    prev_d = d;
                    out.push((sc, shifted));
                }
                Err(e) => {
                    dbg(&format!("extension at {d:.3} fails: {}", e.code));
                    ok = false;
                    break;
                }
            }
        }
        if ok && out.last().is_some_and(|(sc, _)| clear(sc)) {
            return Ok(out);
        }
        mult *= 2.0;
    }
    Err(unsupported("chain end: the section does not clear the end plane"))
}

/// `tool` cut back to the solid under an earlier round that is a quarter of a tube (`minor`) standing on a plane: the ring
/// of revolution about the axis through `c` along `up`, from the plane (`minor` below `c`) up to the tube's top, with the quarter
/// of the tube's surface as its roof, out to the wall the round ends on. The tool's faces keep their names; its roof there is
/// the earlier round's own surface.
fn trim_tool_torus(tool: &Body, c: Vec3, up: Vec3, major: f64, minor: f64, torus_name: &FaceName, blend: &FaceName) -> Result<Body, BlendError> {
    use ck_core::linalg::Frame;
    use ck_geom::Vec2;
    use ck_topo::make::revolve::revolve;
    use ck_topo::make::{Profile, ProfileLoop, ProfileRegion, ProfileSeg};
    let x = if up.x.abs() < 0.6 { Vec3::X } else { Vec3::Z };
    let x = (x - up * x.dot(up)).normalize();
    let y = up;
    let z = x.cross(y);
    let big = 1e3;
    let (r_in, r_out) = (0.1 * major, major + minor + 10.0);
    let v = |a: f64, h: f64| Vec2::new(a, h);
    let segs = vec![
        ProfileSeg::line("e1", v(r_in, -big), v(r_out, -big)),
        ProfileSeg::line("e2", v(r_out, -big), v(r_out, 0.0)),
        ProfileSeg::line("e3", v(r_out, 0.0), v(major + minor, 0.0)),
        ProfileSeg::arc("e4", v(major, 0.0), v(major, -minor), v(major + minor, 0.0)).reversed(),
        ProfileSeg::line("e5", v(major, -minor), v(r_in, -minor)),
        ProfileSeg::line("e6", v(r_in, -minor), v(r_in, -big)),
    ];
    let prof = Profile::new(Frame { o: c, x, y, z }, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]);
    let solid = revolve("Fr", &prof, c, up, 0.0, std::f64::consts::TAU).map_err(|e| failed(&format!("earlier round's solid: {e}")))?;
    let (mut out, _) = apply_tool_hooked(tool, &solid, Op::Intersect, blend, vec![], FF_TOL, None)?;
    // (the roof is the earlier round's own surface: it carries that round's name and merges into its face)
    for f in out.face_ids().collect::<Vec<_>>() {
        if matches!(out.face(f).surface, Surface::Torus { .. }) {
            out.faces[f.idx()].name = torus_name.clone();
        }
    }
    Ok(out)
}

/// `tool` cut back to the curved face `f` of `b` that a convex chain end runs into (the cylinder of a boss joined over the end
/// of a cap edge, or the side of an extruded body rising from the cap): the material of that face, a solid whose boundary is
/// the face's surface (a cylinder long enough to pass through the tool, or the extrusion of the face's closed profile), is
/// taken off the tool (or the tool is kept inside it, when the material lies outside the surface: a hole). The new face on the
/// surface takes the name of `f`; the curves where the surface meets the tool's strips are handed to the imprint directly.
///
/// An extrusion whose profile is open (a side of the body split by earlier booleans) gives a local solid instead: the profile
/// within `2 reach + r`-ish of the chain end `at` (`reach`: how far from `at` the tool's end sections lie), closed by straight
/// lines run that far into the material.
fn trim_tool_face(tool: &Body, b: &Body, f: FaceId, at: Vec3, reach: f64, blend: &FaceName) -> Result<Body, BlendError> {
    use ck_core::linalg::Frame;
    use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
    let sf = b.face(f).surface.clone();
    let (lo, hi) = tool.bbox();
    let corners: Vec<Vec3> = (0..8).map(|i| Vec3::new(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z })).collect();
    let span = |o: Vec3, z: Vec3| {
        let hs: Vec<f64> = corners.iter().map(|c| (*c - o).dot(z)).collect();
        let pad = 1.0 + 0.1 * (hi - lo).len();
        (hs.iter().cloned().fold(f64::INFINITY, f64::min) - pad, hs.iter().cloned().fold(f64::NEG_INFINITY, f64::max) + pad)
    };
    // a point of the face and its outward normal: which side of the surface the material is on
    let p0 = b.face_edges(f).first().map(|&e| b.edge_mid(e)).ok_or_else(|| failed("trim face has no edges"))?;
    let (q0, n0) = foot(b, f, p0).ok_or_else(|| failed("trim face normal"))?;
    let (solid, material_inside) = match &sf {
        Surface::Cylinder { frame, r } => {
            let z = frame.z.normalize();
            let (h0, h1) = span(frame.o, z);
            let x = (frame.x - z * frame.x.dot(z)).normalize();
            let y = z.cross(x);
            let lp = ProfileLoop::new(vec![ProfileSeg::circle("e1", Vec2::new(0.0, 0.0), *r)]);
            let prof = Profile::new(Frame { o: frame.o + z * h0, x, y, z }, vec![ProfileRegion { outer: lp, holes: vec![] }]);
            let solid = extrude("Ft", &prof, ExtrudeOpts { s0: 0.0, s1: h1 - h0, dir: None, draft: 0.0 }).map_err(|e| failed(&format!("trim cylinder: {e}")))?;
            let radial = q0 - frame.o - z * (q0 - frame.o).dot(z);
            (solid, n0.dot(radial) > 0.0)
        }
        Surface::Extrusion { profile, dir } => {
            let (fr, c2, closed) = planar_profile(profile, *dir).ok_or_else(|| unsupported("trim face: an extrusion of a non-planar profile"))?;
            let (h0, h1) = span(fr.o, fr.z);
            if !closed {
                let (mut solid, w) = open_profile_solid(&fr, &c2, h0, h1, n0, at, reach)?;
                adopt_surface(&mut solid, &sf, h0);
                // (the surface's crossings of the strips that the local solid's face carries: those near the end)
                let keep = |q: Vec3| {
                    let d = q - at;
                    (d - fr.z * d.dot(fr.z)).len() <= w
                };
                return finish_trim(tool, b, f, &sf, solid, true, &keep, blend);
            }
            let (t0, t1) = c2.domain();
            // (the material is inside the closed profile when a point just behind the face is: crossings of a ray in 2D)
            let probe = q0 - n0 * 1e-3 - fr.o;
            let (px, py) = (probe.dot(fr.x), probe.dot(fr.y));
            let ns = 2000;
            let poly: Vec<Vec2> = (0..ns).map(|i| c2.eval(t0 + (t1 - t0) * i as f64 / ns as f64)).collect();
            let mut inside = false;
            for i in 0..ns {
                let (a, c) = (poly[i], poly[(i + 1) % ns]);
                if (a.y > py) != (c.y > py) && px < a.x + (py - a.y) * (c.x - a.x) / (c.y - a.y) {
                    inside = !inside;
                }
            }
            let lp = ProfileLoop::new(vec![ProfileSeg { tag: "e1".into(), curve: Curve2::BSpline(c2), t0, t1, rev: false }]);
            let lp = if lp.signed_area() < 0.0 { lp.reversed() } else { lp };
            let prof = Profile::new(Frame { o: fr.o + fr.z * h0, ..fr }, vec![ProfileRegion { outer: lp, holes: vec![] }]);
            let mut solid = extrude("Ft", &prof, ExtrudeOpts { s0: 0.0, s1: h1 - h0, dir: None, draft: 0.0 }).map_err(|e| failed(&format!("trim extrusion: {e}")))?;
            adopt_surface(&mut solid, &sf, h0);
            (solid, inside)
        }
        _ => return Err(unsupported("trim face: not a cylinder or an extrusion")),
    };
    finish_trim(tool, b, f, &sf, solid, material_inside, &|_| true, blend)
}

/// The tool less the material `solid` of the face `f` (or kept inside it when the material is outside), the new faces
/// named as `f`, the strips' cut curves hooked.
#[allow(clippy::too_many_arguments)]
fn finish_trim(tool: &Body, b: &Body, f: FaceId, sf: &Surface, solid: Body, material_inside: bool, keep: &dyn Fn(Vec3) -> bool, blend: &FaceName) -> Result<Body, BlendError> {
    let side: Vec<FaceId> = solid.face_ids().filter(|&g| solid.face(g).surface == *sf || !matches!(solid.face(g).surface, Surface::Plane { .. })).collect();
    // the signed distance to the surface (its own normal: consistent all over it)
    let g = |p: Vec3| {
        let (u, v, q) = sf.closest_point(p);
        (p - q).dot(sf.normal(u, v))
    };
    let hook = |tf: FaceId, sg: FaceId| -> Option<Vec<Curve>> {
        if !side.contains(&sg) {
            return None;
        }
        let Surface::BSpline(bs) = &tool.face(tf).surface else { return None };
        strip_cut(bs, &g, keep)
    };
    let op = if material_inside { Op::Cut } else { Op::Intersect };
    let (mut out, _) = apply_tool_hooked(tool, &solid, op, blend, vec![], FF_TOL, Some(&hook))?;
    for h in out.face_ids().collect::<Vec<_>>() {
        if out.face(h).name.feature == "Ft" {
            out.faces[h.idx()].name = b.face(f).name.clone();
        }
    }
    Ok(out)
}

/// The faces of `solid` on an extrusion surface that is `sf` up to rounding and a shift `h` along it (the same profile curve and
/// unit direction, the profile moved `h` along the direction: the solid was swept from there) take `sf` itself, their pcurves
/// moved by `h` in v: the boolean then sees the tool's face and the body's on one surface, not two a few 1e-13 apart that it
/// would intersect along every ruling.
fn adopt_surface(solid: &mut Body, sf: &Surface, h: f64) {
    let Surface::Extrusion { profile: p0, dir: d0 } = sf else { return };
    let Curve::BSpline(b0) = p0.as_ref() else { return };
    if (d0.len() - 1.0).abs() > 1e-12 {
        return;
    }
    let shift = *d0 * h;
    let scale = b0.ctrl.iter().fold(1.0f64, |m, p| m.max(p.len()));
    for f in solid.face_ids().collect::<Vec<_>>() {
        let same = match &solid.face(f).surface {
            Surface::Extrusion { profile, dir } => match profile.as_ref() {
                Curve::BSpline(b1) => {
                    b1.degree == b0.degree
                        && b1.knots == b0.knots
                        && b1.weights == b0.weights
                        && b1.ctrl.len() == b0.ctrl.len()
                        && b1.ctrl.iter().zip(&b0.ctrl).all(|(a, c)| a.dist(*c + shift) <= 1e-10 * scale)
                        && (*dir - *d0).len() <= 1e-12 * (1.0 + d0.len())
                }
                _ => false,
            },
            _ => false,
        };
        dbg(&format!("trim solid face {}: same surface as the body's {same}", solid.face_id_str(f)));
        if same {
            solid.faces[f.idx()].surface = sf.clone();
            let dv = Vec2::new(0.0, h);
            for e in solid.face_edges(f) {
                for c in solid.edge_coedges(e) {
                    if solid.coedge_face(c) != f {
                        continue;
                    }
                    if let Some(pc) = solid.coedge(c).pcurve.clone() {
                        solid.coedge_mut(c).pcurve = Some(match pc {
                            Curve2::Line { o, d } => Curve2::Line { o: o + dv, d },
                            Curve2::Circle { c, x, r, ccw } => Curve2::Circle { c: c + dv, x, r, ccw },
                            Curve2::Ellipse { c, x, a, b, ccw } => Curve2::Ellipse { c: c + dv, x, a, b, ccw },
                            Curve2::BSpline(mut bs) => {
                                for p in bs.ctrl.iter_mut() {
                                    *p = *p + dv;
                                }
                                Curve2::BSpline(bs)
                            }
                        });
                    }
                }
            }
        }
    }
}

/// The material behind an open extruded profile near a chain end `at`: the profile's run within `w` of `at` (in the profile's
/// plane), closed by lines that go `w` into the material (the side `n_out`, the face's outward normal at the end, points away
/// from), swept along the extrusion over `[h0, h1]`. Returns the solid and `w`.
#[allow(clippy::too_many_arguments)]
fn open_profile_solid(fr: &ck_core::linalg::Frame, c2: &BSplineCurve<Vec2>, h0: f64, h1: f64, n_out: Vec3, at: Vec3, reach: f64) -> Result<(Body, f64), BlendError> {
    use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
    let to2 = |p: Vec3| {
        let d = p - fr.o;
        Vec2::new(d.dot(fr.x), d.dot(fr.y))
    };
    let a2 = to2(at);
    let m2 = {
        let n = Vec2::new(n_out.dot(fr.x), n_out.dot(fr.y));
        if n.len() < 1e-6 {
            return Err(unsupported("trim face: its normal runs along the extrusion"));
        }
        -n * (1.0 / n.len())
    };
    let w = 2.0 * reach + 1.0;
    let (t0, t1) = c2.domain();
    let ns = 4000;
    let ts: Vec<f64> = (0..=ns).map(|i| t0 + (t1 - t0) * i as f64 / ns as f64).collect();
    let i0 = (0..=ns).min_by(|&i, &j| c2.eval(ts[i]).dist(a2).total_cmp(&c2.eval(ts[j]).dist(a2))).unwrap_or(0);
    // (refined between the samples either side)
    let (mut lo, mut hi) = (ts[i0.saturating_sub(1)], ts[(i0 + 1).min(ns)]);
    for _ in 0..100 {
        let (m1, m2) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
        if c2.eval(m1).dist(a2) < c2.eval(m2).dist(a2) {
            hi = m2;
        } else {
            lo = m1;
        }
    }
    if c2.eval(0.5 * (lo + hi)).dist(a2) > 1e-4 * (1.0 + reach) {
        return Err(failed("trim face: the chain end is not on the profile"));
    }
    let mut ia = i0;
    while ia > 0 && c2.eval(ts[ia - 1]).dist(a2) <= w {
        ia -= 1;
    }
    let mut ib = i0;
    while ib < ns && c2.eval(ts[ib + 1]).dist(a2) <= w {
        ib += 1;
    }
    let (ua, ub) = (ts[ia], ts[ib]);
    if ub - ua < 1e-9 {
        return Err(failed("trim face: no run of the profile near the end"));
    }
    // the material side of the profile at a parameter: the left or right normal, whichever the end's material side is
    let left = |t: f64| {
        let d = c2.tangent(t);
        let d = d * (1.0 / d.len().max(1e-300));
        Vec2::new(-d.y, d.x)
    };
    let sgn = if left(ts[i0]).dot(m2) >= 0.0 { 1.0 } else { -1.0 };
    let (pa, pb) = (c2.eval(ua), c2.eval(ub));
    let (qa, qb) = (pa + left(ua) * (sgn * w), pb + left(ub) * (sgn * w));
    let segs = vec![
        ProfileSeg { tag: "e1".into(), curve: Curve2::BSpline(c2.clone()), t0: ua, t1: ub, rev: false },
        ProfileSeg::line("e2", pb, qb),
        ProfileSeg::line("e3", qb, qa),
        ProfileSeg::line("e4", qa, pa),
    ];
    let lp = ProfileLoop::new(segs);
    let lp = if lp.signed_area() < 0.0 { lp.reversed() } else { lp };
    let prof = Profile::new(ck_core::linalg::Frame { o: fr.o + fr.z * h0, ..*fr }, vec![ProfileRegion { outer: lp, holes: vec![] }]);
    let solid = extrude("Ft", &prof, ExtrudeOpts { s0: 0.0, s1: h1 - h0, dir: None, draft: 0.0 }).map_err(|e| failed(&format!("trim extrusion: {e}")))?;
    Ok((solid, w))
}

/// The curve where a tool strip crosses the zero set of `g` (one crossing on each iso-v line, found along u), or `None` when
/// some iso-v line does not cross it.
fn strip_cut(bs: &BSplineSurface, g: &dyn Fn(Vec3) -> f64, keep: &dyn Fn(Vec3) -> bool) -> Option<Vec<Curve>> {
    let ((u0, u1), (v0, v1)) = bs.domain();
    let nvs = 24;
    let mut rows: Vec<Vec<Vec3>> = vec![];
    for j in 0..=nvs {
        let v = v0 + (v1 - v0) * j as f64 / nvs as f64;
        let gu = |u: f64| g(bs.eval(u, v));
        let nus = 384;
        let mut found: Vec<Vec3> = vec![];
        let mut prev = (u0, gu(u0));
        for i in 1..=nus {
            let u = u0 + (u1 - u0) * i as f64 / nus as f64;
            let x = gu(u);
            if prev.1 == 0.0 || prev.1 * x < 0.0 {
                let (mut a, mut c) = (prev.0, u);
                let mut ga = prev.1;
                for _ in 0..80 {
                    let m = 0.5 * (a + c);
                    let gm = gu(m);
                    if ga * gm <= 0.0 {
                        c = m;
                    } else {
                        a = m;
                        ga = gm;
                    }
                }
                let q = bs.eval(0.5 * (a + c), v);
                if keep(q) {
                    found.push(q);
                }
            }
            prev = (u, x);
        }
        if rows.first().is_some_and(|r0| r0.len() != found.len()) {
            return None;
        }
        rows.push(found);
    }
    let k = rows.first().map_or(0, |r| r.len());
    if k == 0 {
        return None;
    }
    (0..k).map(|i| fit_through(&rows.iter().map(|r| r[i]).collect::<Vec<_>>())).collect()
}

/// A cubic through `pts` (chord-length parameters on [0, 1]).
fn fit_through(pts: &[Vec3]) -> Option<Curve> {
    let mut t = vec![0.0; pts.len()];
    for i in 1..pts.len() {
        t[i] = t[i - 1] + pts[i].dist(pts[i - 1]).max(1e-9);
    }
    let tot = t[pts.len() - 1];
    for x in &mut t {
        *x /= tot;
    }
    let last = t.len() - 1;
    t[last] = 1.0;
    let ku = averaged_knots(&t, 3);
    interpolate_with(pts, 3, &t, ku).ok().map(Curve::BSpline)
}

/// `tool` cut back to the side of the plane `(o, n)` that `n` points to (the air side of a face with outward normal
/// `n`: the tool ran on into the material behind it); the tool's faces keep their names, the new cap is the plane.
/// The curves where the plane meets the tool's strips are handed to the imprint directly (the generic marcher misses
/// them on strips this thin).
fn trim_tool(tool: &Body, o: Vec3, n: Vec3, blend: &FaceName) -> Result<Body, BlendError> {
    use ck_core::linalg::Frame;
    use ck_geom::Vec2;
    use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
    let z = n;
    let axis = if z.x.abs() < 0.6 { Vec3::X } else { Vec3::Y };
    let x = axis.cross(z).normalize();
    let y = z.cross(x);
    let size = 1e3;
    let p = [Vec2::new(-size, -size), Vec2::new(size, -size), Vec2::new(size, size), Vec2::new(-size, size)];
    let lp = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(&format!("e{}", i + 1), p[i], p[(i + 1) % 4])).collect());
    let prof = Profile::new(Frame { o, x, y, z }, vec![ProfileRegion { outer: lp, holes: vec![] }]);
    let half = extrude("Fh", &prof, ExtrudeOpts { s0: 0.0, s1: size, dir: None, draft: 0.0 }).map_err(|e| failed(&format!("half space: {e}")))?;
    let cap = half.face_ids().find(|&f| half.face_id_str(f) == "Fh.C0").ok_or_else(|| failed("half space cap"))?;
    // plane x strip: for samples across v, the u where the strip crosses the plane, joined into a curve (one curve per
    // crossing: a chain that goes down from a wall's top and up to it again crosses the plane at both ends)
    let cut_of = |f: FaceId| -> Vec<Curve> {
        let Surface::BSpline(bs) = &tool.face(f).surface else { return vec![] };
        let ((u0, u1), (v0, v1)) = bs.domain();
        let nvs = 24;
        let mut rows: Vec<Vec<Vec3>> = vec![];
        for j in 0..=nvs {
            let v = v0 + (v1 - v0) * j as f64 / nvs as f64;
            let g = |u: f64| (bs.eval(u, v) - o).dot(n);
            let nus = 96;
            let mut found: Vec<f64> = vec![];
            let mut prev = (u0, g(u0));
            for i in 1..=nus {
                let u = u0 + (u1 - u0) * i as f64 / nus as f64;
                let gu = g(u);
                if prev.1 == 0.0 || prev.1 * gu < 0.0 {
                    let (mut lo, mut hi) = (prev.0, u);
                    let mut glo = prev.1;
                    for _ in 0..80 {
                        let mid = 0.5 * (lo + hi);
                        let gm = g(mid);
                        if glo * gm <= 0.0 {
                            hi = mid;
                        } else {
                            lo = mid;
                            glo = gm;
                        }
                    }
                    found.push(0.5 * (lo + hi));
                    if !MULTI_CUT.with(|c| c.get()) {
                        break;
                    }
                }
                prev = (u, gu);
            }
            if found.is_empty() {
                return vec![];
            }
            rows.push(found.iter().map(|&u| bs.eval(u, v)).collect());
        }
        // (a strip that crosses the plane a different number of times across v: the first crossing only, as before)
        let m = rows[0].len();
        let m = if rows.iter().all(|r| r.len() == m) { m } else { 1 };
        let mut out = vec![];
        for k in 0..m {
            let pts: Vec<Vec3> = rows.iter().map(|r| r[k]).collect();
            let mut t = vec![0.0; pts.len()];
            for i in 1..pts.len() {
                t[i] = t[i - 1] + pts[i].dist(pts[i - 1]).max(1e-9);
            }
            let tot = t[pts.len() - 1];
            for x in &mut t {
                *x /= tot;
            }
            let last = t.len() - 1;
            t[last] = 1.0;
            let ku = averaged_knots(&t, 3);
            match interpolate_with(&pts, 3, &t, ku) {
                Ok(c) => out.push(Curve::BSpline(c)),
                Err(_) => return vec![],
            }
        }
        out
    };
    let hook = |f: FaceId, g: FaceId| -> Option<Vec<Curve>> {
        if g == cap {
            Some(cut_of(f))
        } else {
            Some(vec![])
        }
    };
    let (out, _) = apply_tool_hooked(tool, &half, Op::Intersect, blend, vec![], FF_TOL, Some(&hook))?;
    Ok(out)
}

#[allow(clippy::too_many_arguments)]
fn build_tool(
    fit: &Fit,
    secs: &[Sec],
    feature: &str,
    k: u32,
    plane_caps: [bool; 2],
    b: &Body,
    links: &[Link],
    end_info: &dyn Fn(usize) -> (ck_topo::body::VertexId, Vec<FaceId>),
    _tol: f64,
    closed: bool,
    split: usize,
    halves: Option<&[Fit; 2]>,
) -> Result<Body, BlendError> {
    let nu = secs.len();
    let mut tool = Body::new();
    let lump = tool.add_lump();
    let shell = tool.add_shell(lump);
    let (u0, u1) = (fit.ku[0], fit.ku[fit.ku.len() - 1]);
    let name_of = |s: usize| if s == 0 { FaceName::blend(feature, k) } else { FaceName::other(feature, &format!("TA{s}")) };
    if let (true, Some(halves)) = (closed, halves) {
        // A ring: the sweep closes on itself (`secs` first == last), built as two sweeps (sections 0 to `split`, `split` back
        // to 0), each with its own strips, like the two halves of the walls of a closed spline sketch: ten faces, the cross
        // edges of the two sections shared by the halves, no caps. (A band that closed on itself would be one face with a
        // seam, which a B-spline surface cannot place.)
        let m = split.clamp(1, nu - 2);
        let blends: Vec<BSplineSurface> = halves.iter().map(blend_patch).collect::<Result<_, _>>()?;
        let mut strips: Vec<Vec<Surface>> = vec![];
        for (h, ft) in halves.iter().enumerate() {
            strips.push(vec![
                Surface::BSpline(Box::new(blends[h].clone())),
                Surface::BSpline(Box::new(ruled(ft, TRACKS[1], TRACKS[2])?)),
                Surface::BSpline(Box::new(ruled(ft, TRACKS[2], TRACKS[3])?)),
                Surface::BSpline(Box::new(ruled(ft, TRACKS[3], TRACKS[4])?)),
                Surface::BSpline(Box::new(ruled(ft, TRACKS[4], TRACKS[0])?)),
            ]);
        }
        // the vertices of the two sections, and the rails between them (half 0: section 0 to `split`, half 1: back)
        let sec_v: Vec<[ck_topo::body::VertexId; 5]> = [0usize, m]
            .iter()
            .map(|&i| {
                let mut a = [ck_topo::body::VertexId(0); 5];
                for (t, &c) in TRACKS.iter().enumerate() {
                    a[t] = tool.add_vertex(secs[i].pts[c]);
                }
                a
            })
            .collect();
        let rails: Vec<Vec<EdgeId>> = (0..2)
            .map(|h| {
                (0..5)
                    .map(|t| {
                        let (ta, tb) = (halves[h].ku[0], halves[h].ku[halves[h].ku.len() - 1]);
                        let (va, vb) = if h == 0 { (sec_v[0][t], sec_v[1][t]) } else { (sec_v[1][t], sec_v[0][t]) };
                        tool.add_edge(Curve::BSpline(halves[h].cols[TRACKS[t]].clone()), ta, tb, va, vb)
                    })
                    .collect()
            })
            .collect();
        // the cross edges of a section: the first side is the blend patch's arc at that u, the others straight
        let arcs = [blends[0].iso_u(halves[0].ku[0]), blends[0].iso_u(halves[0].ku[halves[0].ku.len() - 1])];
        let cross: Vec<Vec<EdgeId>> = [0usize, 1]
            .iter()
            .map(|&si| {
                (0..5)
                    .map(|t| {
                        let (va, vb) = (sec_v[si][t], sec_v[si][(t + 1) % 5]);
                        let (pa, pb) = (tool.vertex(va).p, tool.vertex(vb).p);
                        if t == 0 {
                            let arc = arcs[si].clone();
                            let (t0, t1) = (arc.domain().0, arc.domain().1);
                            tool.add_edge(Curve::BSpline(arc), t0, t1, va, vb)
                        } else {
                            let d = pb - pa;
                            let len = d.len();
                            tool.add_edge(Curve::Line { o: pa, d: d / len.max(1e-300) }, 0.0, len, va, vb)
                        }
                    })
                    .collect()
            })
            .collect();
        // pcurves: the rails are iso-v lines of a strip (u is the edge parameter), the cross edges iso-u lines (the
        // first side's arc has v as its parameter, the others run over their length)
        let (va0, va1) = (arcs[0].domain().0, arcs[0].domain().1);
        for h in 0..2 {
            let (ua, ub) = (halves[h].ku[0], halves[h].ku[halves[h].ku.len() - 1]);
            // the section at the start of the half and at its end
            let (sa, sb) = if h == 0 { (0usize, 1usize) } else { (1, 0) };
            for t in 0..5 {
                let name = if t == 4 { FaceName::other(feature, "TA4") } else { name_of(t) };
                let f = tool.add_face(shell, strips[h][t].clone(), true, name);
                let (vlo, vhi) = if t == 0 { (va0, va1) } else { (0.0, 1.0) };
                let rail = |v: f64| Curve2::Line { o: Vec2::new(0.0, v), d: Vec2::new(1.0, 0.0) };
                let clen = |si: usize| if t == 0 { 1.0 } else { (tool.vertex(sec_v[si][(t + 1) % 5]).p - tool.vertex(sec_v[si][t]).p).len().max(1e-300) };
                let across = |u: f64, len: f64| Curve2::Line { o: Vec2::new(u, 0.0), d: Vec2::new(0.0, 1.0 / len) };
                let (la, lb) = (clen(sa), clen(sb));
                let lp = tool.add_loop(f);
                tool.add_coedge(lp, rails[h][t], false, Some(rail(vlo)));
                tool.add_coedge(lp, cross[sb][t], false, Some(across(ub, lb)));
                tool.add_coedge(lp, rails[h][(t + 1) % 5], true, Some(rail(vhi)));
                tool.add_coedge(lp, cross[sa][t], true, Some(across(ua, la)));
            }
        }
        let (_, vol) = ck_topo::orient::orient_body_volume_quick(&mut tool);
        // The faces are bands without a seam edge (their two loops are the closed rails), which the volume integral cannot
        // read: it comes out as rounding noise of either sign, so it cannot say which way the shell faces. The tool lies between
        // the blend arc and the section's far corner: the blend face's outward normal points away from that corner.
        let blend_f = tool.face_ids().find(|&f| tool.face(f).name == FaceName::blend(feature, k)).ok_or_else(|| failed("ring tool lost its blend face"))?;
        // (at the start of the blend face's own domain, where the first section lies: a ring built as two sweeps has a blend
        // face per half, and the middle of the whole fit lies on the other one)
        let (um, vm) = (tool.face(blend_f).surface.domain().0 .0, 0.5);
        let m = tool.face(blend_f).surface.eval(um, vm);
        let n = tool.outward_normal(blend_f, um, vm);
        let corner = secs[0].pts[TRACKS[3]];
        if !vol.is_finite() || n.dot(corner - m) == 0.0 {
            return Err(failed(&format!("ring tool volume {vol}")));
        }
        if n.dot(corner - m) > 0.0 {
            for f in tool.face_ids().collect::<Vec<_>>() {
                ck_topo::orient::flip_face(&mut tool, f);
            }
        }
        if super::diag::on() {
            dbg(&format!("ring tool built: {nu} stations, volume {vol:e} (mass {:e}), issues {:?}", ck_topo::mass::mass_props(&tool).volume, ck_topo::check::check(&tool, 1e-5).len()));
        }
        return Ok(tool);
    }
    // vertices per end per track
    let vs: Vec<[ck_topo::body::VertexId; 5]> = [0usize, nu - 1]
        .iter()
        .map(|&i| {
            let mut a = [ck_topo::body::VertexId(0); 5];
            for (t, &c) in TRACKS.iter().enumerate() {
                a[t] = tool.add_vertex(secs[i].pts[c]);
            }
            a
        })
        .collect();
    // longitudinal edges
    let long: Vec<EdgeId> = (0..5).map(|t| tool.add_edge(Curve::BSpline(fit.cols[TRACKS[t]].clone()), u0, u1, vs[0][t], vs[1][t])).collect();
    // surfaces per strip
    let blend = blend_patch(fit)?;
    let strips: Vec<Surface> = vec![
        Surface::BSpline(Box::new(blend.clone())),
        Surface::BSpline(Box::new(ruled(fit, TRACKS[1], TRACKS[2])?)),
        Surface::BSpline(Box::new(ruled(fit, TRACKS[2], TRACKS[3])?)),
        Surface::BSpline(Box::new(ruled(fit, TRACKS[3], TRACKS[4])?)),
        Surface::BSpline(Box::new(ruled(fit, TRACKS[4], TRACKS[0])?)),
    ];
    // cross edges per end per strip
    let mut cross: Vec<Vec<EdgeId>> = vec![vec![], vec![]];
    for (end, &u) in [u0, u1].iter().enumerate() {
        for s in 0..5 {
            let (va, vb) = (vs[end][s], vs[end][(s + 1) % 5]);
            let (pa, pb) = (tool.vertex(va).p, tool.vertex(vb).p);
            let e = if s == 0 {
                let arc = blend.iso_u(u);
                let (v0, v1) = (arc.domain().0, arc.domain().1);
                tool.add_edge(Curve::BSpline(arc), v0, v1, va, vb)
            } else {
                let d = pb - pa;
                let len = d.len();
                tool.add_edge(Curve::Line { o: pa, d: d / len.max(1e-300) }, 0.0, len, va, vb)
            };
            cross[end].push(e);
        }
    }
    // strip faces (loop: v=0 side forward, end cross forward, v=1 side back, start cross back)
    for s in 0..5 {
        let f = tool.add_face(shell, strips[s].clone(), true, if s == 4 { FaceName::other(feature, "TA4") } else { name_of(s) });
        let lp = tool.add_loop(f);
        tool.add_coedge(lp, long[s], false, None);
        tool.add_coedge(lp, cross[1][s], false, None);
        tool.add_coedge(lp, long[(s + 1) % 5], true, None);
        tool.add_coedge(lp, cross[0][s], true, None);
    }
    // caps
    let mut cap_frames: Vec<(Vec3, Vec3)> = vec![];
    for (end, i) in [0usize, nu - 1].iter().enumerate() {
        let pts: Vec<Vec3> = TRACKS.iter().map(|&c| secs[*i].pts[c]).collect();
        let mut area = Vec3::ZERO;
        for q in 0..5 {
            area = area + pts[q].cross(pts[(q + 1) % 5]);
        }
        let n = area.try_normalize().ok_or_else(|| failed("degenerate cap"))?;
        let mut frame_n = n;
        let mut frame_o = pts[0];
        if plane_caps[end] {
            // flush with the end face: use its exact plane
            let (_, fs) = end_info(end);
            if let Some((o, nn)) = fs.iter().find_map(|&f| match &b.face(f).surface {
                Surface::Plane { frame } => Some((frame.o, frame.z)),
                _ => None,
            }) {
                frame_o = o;
                frame_n = if nn.dot(n) >= 0.0 { nn } else { -nn };
            }
        }
        cap_frames.push((frame_o, frame_n));
        let f = tool.add_face(shell, Surface::plane(frame_o, frame_n), true, FaceName::other(feature, &format!("TC{end}")));
        let lp = tool.add_loop(f);
        for s in 0..5 {
            tool.add_coedge(lp, cross[end][s], false, None);
        }
    }
    let _ = links;
    // (the outward test of the orienting already integrated the volume: no second pass of moments over the same faces)
    let (_, vol) = ck_topo::orient::orient_body_volume_quick(&mut tool);
    if !(vol > 0.0) {
        return Err(failed(&format!("tool volume {vol}")));
    }
    if super::diag::on() {
        // (the validation pass only runs when its line is printed)
        dbg(&format!("tool built: {nu} stations, volume {vol:.3}, issues {:?}", ck_topo::check::check(&tool, 1e-5).len()));
    }
    Ok(tool)
}

/// Re-fit spline edges that drifted off the two faces they join (trimmed
/// intersection curves are only as accurate as their fit): every sample is
/// pulled onto both surfaces by alternating projection and the curve is
/// re-interpolated through them, with the vertices as end points. Edges
/// between grazing (nearly tangent) faces keep their curve (alternating
/// projection does not converge there), and so do edges with a tolerance or
/// an end at a vertex with one: an imported solid's own, as far off as its
/// file says (through the vertices they would leave their faces).
pub fn refit_edges_on_faces(out: &mut Body) {
    refit_edges_on_faces_but(out, &std::collections::HashSet::new());
}

/// The clean-up of `out`, `b` with a round's tool joined to it at the loose weld [`FF_TOL`]: vertices back on their faces,
/// edges re-fitted to them, so that the result validates at the model tolerance. Only what the round touched: an edge or a
/// corner elsewhere on the body is the input's own. (An imported solid has corners up to 1e-2 off, as its file says; settled on
/// their faces they left their edges off them, and the round was refused for it.) Returns how far the round's own corners are
/// still off their faces, in units of what the validator allows there (1 or less: they are on them).
pub(super) fn settle_round(b: &Body, out: &mut Body, tol: f64) -> f64 {
    use crate::surfacing::trim;
    ck_topo::edit::carry_tols(b, out);
    let (verts, edges) = ck_topo::edit::untouched(b, out);
    trim::settle_vertices_but(out, tol, &verts);
    refit_edges_on_faces_but(out, &edges);
    trim::snap_edge_ends_but(out, tol, &edges);
    crate::boolean::assemble::redraw_outlines(out, &edges, tol);
    let off = |v: VertexId, f: FaceId| {
        let v = out.vertex(v);
        out.face(f).surface.distance(v.p) / (1e-5 * (1.0 + v.p.len())).max(v.tol)
    };
    let ends = out.edge_ids().flat_map(|e| [out.edge(e).v0, out.edge(e).v1].map(|v| (v, e))).filter(|(v, _)| !verts.contains(v));
    ends.flat_map(|(v, e)| out.edge_faces(e).into_iter().map(move |f| (v, f))).map(|(v, f)| off(v, f)).fold(0.0, f64::max)
}

/// [`refit_edges_on_faces`], leaving the edges in `keep` as they are.
fn refit_edges_on_faces_but(out: &mut Body, keep: &std::collections::HashSet<ck_topo::body::EdgeId>) {
    for e in out.edge_ids().filter(|e| !keep.contains(e)).collect::<Vec<_>>() {
        let ed = out.edge(e).clone();
        if !matches!(ed.curve, Curve::BSpline(_)) || ed.v0 == ed.v1 || ed.tol.max(out.vertex(ed.v0).tol).max(out.vertex(ed.v1).tol) > 0.0 {
            continue;
        }
        let fs = out.edge_faces(e);
        if fs.len() != 2 {
            continue;
        }
        let (s1, s2) = (out.face(fs[0]).surface.clone(), out.face(fs[1]).surface.clone());
        if s1 == s2 {
            continue; // a split rail inside one surface
        }
        let mid = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
        let nrm = |s: &Surface| -> Option<Vec3> {
            let (u, v, _) = s.closest_point(mid);
            s.normal(u, v).try_normalize()
        };
        let (Some(n1), Some(n2)) = (nrm(&s1), nrm(&s2)) else { continue };
        if n1.cross(n2).len() < 0.3 {
            continue;
        }
        let len = out.edge_length(e);
        let n = ((len / 0.5).ceil() as usize).clamp(24, 600);
        let (mut h1, mut h2): (Option<(f64, f64)>, Option<(f64, f64)>) = (None, None);
        let proj = |s: &Surface, p: Vec3, h: &mut Option<(f64, f64)>| -> Vec3 {
            let (u, v, q) = match *h {
                Some(hh) => s.closest_point_near(p, hh),
                None => s.closest_point(p),
            };
            *h = Some((u, v));
            q
        };
        let mut pts = Vec::with_capacity(n + 1);
        let mut dev = 0.0f64;
        for k in 0..=n {
            let p0 = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / n as f64);
            let mut p = p0;
            for _ in 0..40 {
                let a = proj(&s1, p, &mut h1);
                let b = proj(&s2, a, &mut h2);
                let moved = b.dist(p);
                p = b;
                if moved < 1e-12 {
                    break;
                }
            }
            dev = dev.max(p.dist(p0));
            pts.push(p);
        }
        if dev <= 2e-7 || dev > 5e-2 {
            continue;
        }
        pts[0] = out.vertex(ed.v0).p;
        pts[n] = out.vertex(ed.v1).p;
        pts.dedup_by(|a, b| a.dist(*b) < 1e-10);
        if pts.len() < 4 {
            continue;
        }
        if let Ok(c) = ck_geom::fit::interpolate(&pts, 3, ck_geom::fit::Param::ChordLength) {
            let (a, b) = c.domain();
            let em = out.edge_mut(e);
            em.curve = Curve::BSpline(c);
            em.t0 = a;
            em.t1 = b;
            for co in out.edge(e).coedges.clone() {
                out.coedge_mut(co).pcurve = None;
            }
        }
    }
}

/// Remove closed edges (both ends the same vertex) of length below `max_len`: the wrap-around
/// remnant of a conic edge cut at a seam parameter (a 3e-6 rad ellipse sliver) is an open,
/// degenerate loop member that bounds nothing.
pub fn drop_zero_edges(out: &mut Body, max_len: f64) {
    let cand: Vec<_> = out.edge_ids().filter(|&e| out.edge(e).v0 == out.edge(e).v1 && out.edge_length(e) < max_len).collect();
    for e in cand {
        for c in out.edge(e).coedges.clone() {
            let l = out.coedge(c).lp;
            out.loops[l.idx()].coedges.retain(|&x| x != c);
            out.coedges[c.idx()].alive = false;
        }
        out.edges[e.idx()].alive = false;
        out.edges[e.idx()].coedges.clear();
    }
}

/// Collapse edges shorter than `max_len` whose end vertices coincide to
/// within it (slivers the welding at a loose tolerance leaves where an
/// inexact trimmed edge crosses a tool edge): the edge and its coedges
/// vanish and its second vertex is merged into the first.
pub fn collapse_short_edges(out: &mut Body, max_len: f64) {
    collapse_short_edges_keeping(out, max_len, &[]);
}

/// [`collapse_short_edges`], leaving alone the edges whose two end vertices both sit (within 1e-7) on points of `keep`
/// (the vertices of the body before the operation: such an edge is the input's own geometry, not a welding sliver).
pub fn collapse_short_edges_keeping(out: &mut Body, max_len: f64, keep: &[Vec3]) {
    drop_zero_edges(out, max_len);
    let kept = |p: Vec3| keep.iter().any(|q| q.dist(p) <= 1e-7);
    loop {
        let cand = out.edge_ids().find(|&e| {
            let ed = out.edge(e);
            ed.v0 != ed.v1
                && out.vertex(ed.v0).p.dist(out.vertex(ed.v1).p) < max_len
                && out.edge_length(e) < 3.0 * max_len
                && !(kept(out.vertex(ed.v0).p) && kept(out.vertex(ed.v1).p))
        });
        let Some(e) = cand else { break };
        let (keep, gone) = (out.edge(e).v0, out.edge(e).v1);
        // never collapse an edge that is a whole loop on its own face
        for c in out.edge(e).coedges.clone() {
            let l = out.coedge(c).lp;
            out.loops[l.idx()].coedges.retain(|&x| x != c);
            out.coedges[c.idx()].alive = false;
        }
        out.edges[e.idx()].alive = false;
        out.edges[e.idx()].coedges.clear();
        for ed in out.edges.iter_mut().filter(|d| d.alive) {
            if ed.v0 == gone {
                ed.v0 = keep;
            }
            if ed.v1 == gone {
                ed.v1 = keep;
            }
        }
        out.vertices[gone.idx()].alive = false;
    }
}

/// Cut the blend face of a chain into one face per link along the section
/// arcs at the link junctions (the oracle blends edge by edge: one blend
/// face per edge, all named alike; `~k` numbering follows later).
fn split_blend_at_links(out: &mut Body, name: &FaceName, surfs: &[BSplineSurface], junctions: &[(usize, f64)], tol: f64) {
    for &(h, uj) in junctions {
        let Some(bs) = surfs.get(h) else { continue };
        let arc = bs.iso_u(uj);
        let (a_pt, b_pt, mid) = (arc.eval(arc.domain().0), arc.eval(arc.domain().1), arc.eval(0.5 * (arc.domain().0 + arc.domain().1)));
        let faces: Vec<FaceId> = out.face_ids().filter(|&f| out.face(f).name == *name).collect();
        let Some(f) = faces.into_iter().find(|&f| crate::boolean::classify::point_in_face(out, f, mid, tol) == crate::boolean::classify::Where::In) else {
            dbg("junction arc is not inside a blend face");
            continue;
        };
        let mut ends = vec![];
        for pt in [a_pt, b_pt] {
            // the vertex of f's boundary at the arc end, splitting the edge there when it has none
            let mut found = None;
            for &l in &out.face(f).loops.clone() {
                for &c in &out.lp(l).coedges.clone() {
                    let v = out.coedge_start(c);
                    if out.vertex(v).p.dist(pt) <= 1e-4 {
                        found = Some(v);
                    }
                }
            }
            if found.is_none() {
                let best = out
                    .face_edges(f)
                    .into_iter()
                    .map(|e| {
                        let ed = out.edge(e);
                        let (t, d) = crate::boolean::imprint::dist_in_range(&ed.curve, (ed.t0.min(ed.t1), ed.t0.max(ed.t1)), pt);
                        (d, e, t)
                    })
                    .min_by(|a, b| a.0.total_cmp(&b.0));
                if let Some((d, e, t)) = best {
                    let ed = out.edge(e);
                    if d <= tol && t > ed.t0.min(ed.t1) + 1e-9 && t < ed.t0.max(ed.t1) - 1e-9 {
                        let (v, ne) = ck_topo::edit::split_edge(out, e, t);
                        out.vertex_mut(v).p = pt;
                        // (a copied pcurve that lies on its curve is kept: split_edge keeps the curve and its parameter, so it
                        // fits the half, and the vertex moved at most `tol`. Dropped, the boundary of a ring round's B-spline
                        // face, closed round the ring, was derived by projection across its closure: NIST CTC 02, Fillet3,
                        // 3.3e5 mm3 off. One the imprint's weld left off its curve, a lofted bottle base's rim 2.5e-3 off,
                        // is dropped as before)
                        for x in [e, ne] {
                            for c in out.edge(x).coedges.clone() {
                                let ed = out.edge(x);
                                let surf = &out.face(out.lp(out.coedge(c).lp).face).surface;
                                let off = out.coedge(c).pcurve.as_ref().is_some_and(|pc| {
                                    (0..=8).any(|k| {
                                        let t = ed.t0 + (ed.t1 - ed.t0) * k as f64 / 8.0;
                                        let uv = pc.eval(t);
                                        surf.eval(uv.x, uv.y).dist(ed.curve.eval(t)) > 1e-5
                                    })
                                });
                                if off {
                                    out.coedge_mut(c).pcurve = None;
                                }
                            }
                        }
                        found = Some(v);
                    }
                }
            }
            ends.push(found);
        }
        let (Some(va), Some(vb)) = (ends[0], ends[1]) else {
            dbg("junction arc ends are not on the blend boundary");
            continue;
        };
        let (t0, t1) = arc.domain();
        if let Err(e) = ck_topo::edit::split_face(out, f, va, vb, Curve::BSpline(arc), t0, t1, None, name.clone()) {
            dbg(&format!("junction split failed: {e}"));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::tests::box_body;
    use ck_topo::mass::mass_props;

    /// Replace the plane carrying face `id` by an equal bilinear B-spline
    /// patch (same orientation), so the analytic fillet path steps aside.
    fn splinify(b: &mut Body, id: &str) {
        let f = b.find_face(id).unwrap();
        let Surface::Plane { frame } = b.face(f).surface.clone() else { panic!("not a plane") };
        let c = |u: f64, v: f64| frame.o + frame.x * u + frame.y * v;
        let s = 200.0;
        b.faces[f.idx()].surface = Surface::BSpline(Box::new(BSplineSurface::bilinear(c(-s, -s), c(s, -s), c(-s, s), c(s, s))));
        for l in b.faces[f.idx()].loops.clone() {
            for co in b.loops[l.idx()].coedges.clone() {
                b.coedges[co.idx()].pcurve = None;
            }
        }
    }

    #[test]
    fn convex_edge_of_spline_faces_matches_the_analytic_fillet() {
        let b = box_body("F2", 0.0, 0.0, 40.0, 20.0, 0.0, 10.0);
        let want = mass_props(&super::super::build::fillet(&b, &[("F2.C1".into(), "F2.S.e1".into(), Vec3::new(20., 10., 0.))], 2.0, "F3", 1e-6).unwrap()).volume;
        let mut s = b.clone();
        splinify(&mut s, "F2.C1");
        splinify(&mut s, "F2.S.e1");
        let r = fillet_freeform(&s, &[("F2.C1".into(), "F2.S.e1".into(), Vec3::new(20., 10., 0.))], 2.0, "F3", 1e-6).unwrap();
        let (v, area) = (mass_props(&r).volume, mass_props(&r).area);
        eprintln!("convex: volume {v} (analytic {want}), area {area} (analytic 2763.946891450771)");
        assert!(ck_topo::check::check(&r, 1e-4).is_empty(), "{:?}", ck_topo::check::check(&r, 1e-4));
        let bf = r.find_face("F3.B0").unwrap();
        let Surface::BSpline(bs) = &r.face(bf).surface else { panic!("blend is not a spline") };
        // the rolling ball (r = 2) runs on the axis y = 8, z = -2 (x along the edge)
        let ((u0, u1), (v0, v1)) = bs.domain();
        for i in 0..=10 {
            for j in 0..=10 {
                let p = bs.eval(u0 + (u1 - u0) * i as f64 / 10.0, v0 + (v1 - v0) * j as f64 / 10.0);
                let d = ((p.y - 8.0).powi(2) + (p.z + 2.0).powi(2)).sqrt();
                assert!((d - 2.0).abs() < 1e-5, "blend point {p:?} is {d} from the ball axis");
            }
        }
        // (the spline blend patch is integrated numerically: ~1e-5 relative)
        assert!((v - want).abs() < 2e-5 * want, "{v} vs analytic {want}");
    }

    #[test]
    fn concave_edge_of_spline_faces_matches_the_analytic_fillet() {
        let a = box_body("F2", 0.0, 0.0, 40.0, 20.0, 0.0, 10.0);
        let tool = box_body("F4", 0.0, 0.0, 20.0, 20.0, 5.0, 11.0);
        let l = crate::boolean::boolean(&a, &tool, crate::boolean::Op::Cut, 1e-6).unwrap().body;
        let floor = l.face_ids().find(|&f| l.face_id_str(f).starts_with("F4.C0")).unwrap();
        let (fa, fb) = (l.face_id_str(floor), "F4.S.e2".to_string());
        let at = Vec3::new(20., 5., -10.);
        let want = mass_props(&super::super::build::fillet(&l, &[(fa.clone(), fb.clone(), at)], 1.0, "F5", 1e-6).unwrap()).volume;
        let mut s = l.clone();
        splinify(&mut s, &fa);
        splinify(&mut s, &fb);
        let r = fillet_freeform(&s, &[(fa, fb, at)], 1.0, "F5", 1e-6).unwrap();
        let v = mass_props(&r).volume;
        assert!((v - want).abs() < 2e-4 * want.abs().sqrt(), "{v} vs analytic {want}");
        assert!(ck_topo::check::check(&r, 1e-4).is_empty(), "{:?}", ck_topo::check::check(&r, 1e-4));
    }

    /// The clean-up after a round pulls an edge that drifted off its faces back onto them. Its outline on a free-form face goes
    /// with it: without one the face's area is taken along 48 chords of the edge.
    #[test]
    fn an_edge_the_clean_up_moves_keeps_an_outline() {
        use ck_geom::curve2::Curve2;
        use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
        let v = ck_geom::Vec2::new;
        // a block 200 long whose wall is bulged 40
        let pts: Vec<_> = (0..=24).map(|k| k as f64 / 24.0).map(|t| v(20.0 + 160.0 * t * (1.0 - t), 200.0 * t)).collect();
        let w = ck_geom::fit::interpolate(&pts, 3, ck_geom::fit::Param::ChordLength).unwrap();
        let (t0, t1) = w.domain();
        let p = [v(0.0, 0.0), v(20.0, 0.0), v(20.0, 200.0), v(0.0, 200.0)];
        let segs = vec![
            ProfileSeg::line("a", p[0], p[1]),
            ProfileSeg { tag: "w".into(), curve: Curve2::BSpline(w), t0, t1, rev: false },
            ProfileSeg::line("b", p[2], p[3]),
            ProfileSeg::line("c", p[3], p[0]),
        ];
        let fr = ck_geom::Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
        let pr = Profile::new(fr, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]);
        let a = extrude("A", &pr, ExtrudeOpts { s0: 0.0, s1: 20.0, dir: None, draft: 0.0 }).unwrap();
        let wall = |b: &Body| b.face_ids().find(|&f| b.face_id_str(f) == "A.S.w").unwrap();
        let f = wall(&a);
        // its top edge, 1e-3 up in the middle
        let e = a.face_edges(f).into_iter().find(|&e| (a.edge_mid(e).z - 20.0).abs() < 1e-9).unwrap();
        let mut out = a.clone();
        let ed = a.edge(e);
        let at = |k: usize| ed.t0 + (ed.t1 - ed.t0) * k as f64 / 64.0;
        let off: Vec<Vec3> = (0..=64).map(|k| ed.curve.eval(at(k)) + Vec3::Z * (1e-3 * (std::f64::consts::PI * k as f64 / 64.0).sin())).collect();
        let c = ck_geom::fit::interpolate(&off, 3, ck_geom::fit::Param::ChordLength).unwrap();
        (out.edge_mut(e).t0, out.edge_mut(e).t1) = c.domain();
        out.edge_mut(e).curve = Curve::BSpline(c);
        assert!(settle_round(&a, &mut out, 1e-6) < 1.0);
        let ed = out.edge(e);
        assert!((out.edge_mid(e).z - 20.0).abs() < 1e-6, "the edge is back on the top: {:?}", out.edge_mid(e));
        let co = out.edge_coedges(e).into_iter().find(|&c| out.coedge_face(c) == f).unwrap();
        let pc = out.coedge(co).pcurve.as_ref().expect("an outline on the wall");
        for t in (0..=100).map(|k| ed.t0 + (ed.t1 - ed.t0) * k as f64 / 100.0) {
            let q = pc.eval(t);
            assert!(out.face(f).surface.eval(q.x, q.y).dist(ed.curve.eval(t)) < 1e-4);
        }
        let area = |b: &Body| ck_topo::mass::face_area(b, wall(b));
        assert!((area(&out) - area(&a)).abs() < 1e-6 * area(&a), "{} was {}", area(&out), area(&a));
    }
}
