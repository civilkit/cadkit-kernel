//! Cliff-edge / hold-line rolling-ball fillets (`ck-ops/src/blend/cliff.rs`).
//!
//! Supported scope (strictly guarded; everything outside is refused with a clear `blendUnsupported`
//! error rather than producing wrong geometry):
//! - A **single** straight edge between **two planar faces** (`sel.len() == 1`).
//! - Both adjacent faces must have **no inner loops (holes)** and **uniform width** along the edge
//!   (no tapered/sloped walls or notches intruding into the fillet sweep zone).
//! - Each end of the edge must either be:
//!   - **Open and square**: both faces' boundary edges meeting the endpoint are perpendicular to
//!     the edge axis (no oblique/parallelogram ends), or
//!   - **Fully walled** (concave edge running into a full-height wall): the entire rolling-ball
//!     cross-section is stopped inside solid material at the end, and the trimmed tool stays
//!     strictly inside the base solid's axial bounds (no low end walls that let the tool protrude).
//!
//! Also provides [`largest_smooth_radius`], the exact analytical upper bound on `r` for which the
//! rolling ball stays tangent to both faces along a supported single straight edge.

use super::apply::apply_tool;
use super::build::find_edge;
use super::BlendError;
use crate::boolean::Op;
use crate::contain::{Containment, Loc};
use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::{Body, EdgeId, FaceId, FaceName, VertexId};
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};

/// Solved 2D cross-section of a rolling ball of radius `r` in the plane perpendicular to an edge.
#[derive(Debug, Clone, Copy)]
pub struct CliffSection {
    /// Contact point on side 0 (in 3D, in the mid-section plane).
    pub t0: Vec3,
    /// Contact point on side 1 (in 3D, in the mid-section plane).
    pub t1: Vec3,
    /// Center of the rolling ball (in 3D, in the mid-section plane).
    pub center: Vec3,
    /// Whether side 0 / side 1 is pinned to its cliff edge (`true`) or tangent to the face (`false`).
    pub held: [bool; 2],
}

/// Solve the rolling-ball cross-section in the plane perpendicular to an edge at point `m`.
///
/// - `d0`, `d1`: unit vectors in the cross-section plane pointing from `m` into face 0 and face 1.
/// - `w0`, `w1`: available transverse widths of face 0 and face 1 (distance to each face's far edge).
/// - `r`: requested fillet radius (`> 0`).
pub fn solve_cliff_section(m: Vec3, d0: Vec3, d1: Vec3, w0: f64, w1: f64, r: f64) -> Option<CliffSection> {
    if !(r > 0.0 && r.is_finite() && w0 > 0.0 && w1 > 0.0) {
        return None;
    }
    // Guard against absurd radii that would overflow r*r or produce numerically degenerate arcs.
    if r > 1e4 * (w0 + w1) {
        return None;
    }
    let cos_a = d0.dot(d1).clamp(-1.0, 1.0);
    let alpha = cos_a.acos();
    if alpha < 1e-4 || alpha > std::f64::consts::PI - 1e-4 {
        return None;
    }
    let n_plane = d0.cross(d1).try_normalize()?;
    // In-plane unit normals pointing from each face INTO the wedge between `d0` and `d1`:
    let in_n = |d_this: Vec3, d_other: Vec3| -> Option<Vec3> {
        let mut n = n_plane.cross(d_this);
        if n.dot(d_other) < 0.0 {
            n = -n;
        }
        n.try_normalize()
    };
    let n0 = in_n(d0, d1)?;
    let n1 = in_n(d1, d0)?;

    // 1. Standard tangent-tangent rolling ball (face-face).
    let half = 0.5 * alpha;
    let t_std = r / half.tan();
    let over0 = t_std > w0 + 1e-9;
    let over1 = t_std > w1 + 1e-9;
    if !over0 && !over1 {
        let bis = (d0 + d1).try_normalize()?;
        let c = m + bis * (r / half.sin());
        return Some(CliffSection {
            t0: m + d0 * t_std,
            t1: m + d1 * t_std,
            center: c,
            held: [false, false],
        });
    }

    // Helper: pin side `i` to its far cliff edge `v = d_i * w_i`, keep side `j` tangent to its face.
    let try_hold_one = |d_i: Vec3, w_i: f64, d_j: Vec3, n_j: Vec3, w_j: f64| -> Option<(Vec3, Vec3, Vec3)> {
        let v = d_i * w_i;
        let h = v.dot(n_j);
        if h <= 1e-9 || h >= 2.0 * r - 1e-9 {
            return None;
        }
        let disc = 2.0 * r * h - h * h;
        if disc < 0.0 {
            return None;
        }
        let tj = v.dot(d_j) + disc.sqrt();
        if tj <= 1e-9 || tj > w_j + 1e-9 {
            return None;
        }
        let pt_i = m + v;
        let pt_j = m + d_j * tj;
        let c = pt_j + n_j * r;
        Some((pt_i, pt_j, c))
    };

    // 2. Single cliff-edge hold (edge-face): try pinning the side(s) that overflowed.
    if over0 && !over1 {
        if let Some((t0, t1, center)) = try_hold_one(d0, w0, d1, n1, w1) {
            return Some(CliffSection { t0, t1, center, held: [true, false] });
        }
    } else if over1 && !over0 {
        if let Some((t1, t0, center)) = try_hold_one(d1, w1, d0, n0, w0) {
            return Some(CliffSection { t0, t1, center, held: [false, true] });
        }
    } else {
        if w0 <= w1 {
            if let Some((t0, t1, center)) = try_hold_one(d0, w0, d1, n1, w1) {
                return Some(CliffSection { t0, t1, center, held: [true, false] });
            }
            if let Some((t1, t0, center)) = try_hold_one(d1, w1, d0, n0, w0) {
                return Some(CliffSection { t0, t1, center, held: [false, true] });
            }
        } else {
            if let Some((t1, t0, center)) = try_hold_one(d1, w1, d0, n0, w0) {
                return Some(CliffSection { t0, t1, center, held: [false, true] });
            }
            if let Some((t0, t1, center)) = try_hold_one(d0, w0, d1, n1, w1) {
                return Some(CliffSection { t0, t1, center, held: [true, false] });
            }
        }
    }

    // 3. Double cliff-edge hold (edge-edge): ball passes through both far cliff edges.
    let p0 = m + d0 * w0;
    let p1 = m + d1 * w1;
    let chord = p1 - p0;
    let clen = chord.len();
    if clen < 1e-9 || 2.0 * r < clen - 1e-9 {
        return None;
    }
    let mid = (p0 + p1) * 0.5;
    let mut u = n_plane.cross(chord).try_normalize()?;
    // Center sits on the side of the chord AWAY from the edge corner `m` (so the arc bows toward `m`).
    if u.dot(mid - m) < 0.0 {
        u = -u;
    }
    let h_c = (r * r - 0.25 * clen * clen).max(0.0).sqrt();
    let center = mid + u * h_c;
    Some(CliffSection { t0: p0, t1: p1, center, held: [true, true] })
}

/// Measure distance from point `m` on edge `e` along in-plane unit direction `dir` (perpendicular
/// to `e`, pointing into planar face `f`) to the nearest opposing boundary of `f`.
fn face_width_at(b: &Body, f: FaceId, e: EdgeId, m: Vec3, dir: Vec3) -> Option<f64> {
    let n = b.planar_normal(f).try_normalize()?;
    let perp = n.cross(dir).try_normalize()?;
    let mut best = f64::INFINITY;
    for &l in &b.face(f).loops {
        for &co in &b.loops[l.idx()].coedges {
            let oe = b.coedge(co).edge;
            if oe == e {
                continue;
            }
            let ed = b.edge(oe);
            match &ed.curve {
                Curve::Line { .. } => {
                    let a = b.vertex(ed.v0).p;
                    let c = b.vertex(ed.v1).p;
                    let pa = (a - m).dot(perp);
                    let pc = (c - m).dot(perp);
                    if (pa <= 1e-7 && pc >= -1e-7) || (pc <= 1e-7 && pa >= -1e-7) {
                        let denom = pc - pa;
                        if denom.abs() > 1e-12 {
                            let u = (-pa / denom).clamp(0.0, 1.0);
                            let hit = a + (c - a) * u;
                            let s = (hit - m).dot(dir);
                            if s > 1e-6 && s < best {
                                best = s;
                            }
                        }
                    }
                }
                _ => {
                    let n_samp = 32usize;
                    let mut prev = ed.curve.eval(ed.t0);
                    let mut pp = (prev - m).dot(perp);
                    for i in 1..=n_samp {
                        let t = ed.t0 + (ed.t1 - ed.t0) * (i as f64 / n_samp as f64);
                        let cur = ed.curve.eval(t);
                        let pc = (cur - m).dot(perp);
                        if (pp <= 1e-7 && pc >= -1e-7) || (pc <= 1e-7 && pp >= -1e-7) {
                            let denom = pc - pp;
                            let u = if denom.abs() > 1e-12 { (-pp / denom).clamp(0.0, 1.0) } else { 0.5 };
                            let hit = prev + (cur - prev) * u;
                            let s = (hit - m).dot(dir);
                            if s > 1e-6 && s < best {
                                best = s;
                            }
                        }
                        prev = cur;
                        pp = pc;
                    }
                }
            }
        }
    }
    best.is_finite().then_some(best)
}

/// Geometry of one straight edge between two planar faces.
struct StraightEdgeInfo {
    edge: EdgeId,
    faces: [FaceId; 2],
    v0: VertexId,
    v1: VertexId,
    p0: Vec3,
    p1: Vec3,
    ax: Vec3,
    len: f64,
    /// Unit vectors in the cross-section plane from the edge into face 0 and face 1.
    d: [Vec3; 2],
    /// Outward unit normals of face 0 and face 1.
    out_n: [Vec3; 2],
    /// Constant transverse width of face 0 and face 1 along the edge.
    w: [f64; 2],
    /// True if convex (subtract), false if concave (unite).
    convex: bool,
}

/// Check that the boundary edge of face `f` incident to vertex `v` (other than `e`) is square to `ax`.
fn end_edge_is_square(b: &Body, f: FaceId, e: EdgeId, v: VertexId, ax: Vec3) -> bool {
    let vp = b.vertex(v).p;
    let mut found = false;
    for &l in &b.face(f).loops {
        for &co in &b.loops[l.idx()].coedges {
            let oe = b.coedge(co).edge;
            if oe == e {
                continue;
            }
            let ed = b.edge(oe);
            let t_dir = if ed.v0 == v {
                ed.curve.deriv(ed.t0)
            } else if ed.v1 == v {
                -ed.curve.deriv(ed.t1)
            } else if b.vertex(ed.v0).p.dist(vp) < 1e-6 {
                ed.curve.deriv(ed.t0)
            } else if b.vertex(ed.v1).p.dist(vp) < 1e-6 {
                -ed.curve.deriv(ed.t1)
            } else {
                continue;
            };
            let Some(u) = t_dir.try_normalize() else {
                return false;
            };
            // Must be perpendicular to `ax` (within ~0.06 deg) so the end is square.
            if u.dot(ax).abs() > 1e-3 {
                return false;
            }
            found = true;
        }
    }
    found
}

/// Inspect a single straight edge between two hole-free, constant-width planar faces.
/// Returns `Err(reason)` explaining why the edge is outside the supported cliff-edge scope.
fn inspect_straight_edge(b: &Body, e: EdgeId) -> Result<StraightEdgeInfo, &'static str> {
    let ed = b.edge(e);
    if !matches!(ed.curve, Curve::Line { .. }) {
        return Err("cliff-edge fillet only supports a single straight edge between two planar faces");
    }
    let fs = b.edge_faces(e);
    if fs.len() != 2 || fs[0] == fs[1] {
        return Err("cliff-edge fillet requires a manifold edge between two distinct faces");
    }
    if !matches!(b.face(fs[0]).surface, Surface::Plane { .. }) || !matches!(b.face(fs[1]).surface, Surface::Plane { .. }) {
        return Err("cliff-edge fillet only supports a single straight edge between two planar faces");
    }
    // Reject faces with inner loops (holes) so holes near the hold line are never roofed over.
    if b.face(fs[0]).loops.len() != 1 || b.face(fs[1]).loops.len() != 1 {
        return Err("cliff-edge fillet does not support faces with holes");
    }
    let p0 = b.vertex(ed.v0).p;
    let p1 = b.vertex(ed.v1).p;
    let dv = p1 - p0;
    let len = dv.len();
    if len < 1e-9 {
        return Err("degenerate edge");
    }
    let ax = dv / len;
    let out_n = [b.planar_normal(fs[0]).normalize(), b.planar_normal(fs[1]).normalize()];
    let cos = b.edge_coedges(e);
    let mut d = [Vec3::ZERO; 2];
    for k in 0..2 {
        let co = cos.iter().copied().find(|&c| b.coedge_face(c) == fs[k]).ok_or("missing coedge")?;
        let t = if b.coedge(co).rev { -ax } else { ax };
        d[k] = out_n[k].cross(t).try_normalize().ok_or("degenerate face frame")?;
    }
    let convex = out_n[0].dot(d[1]) < 0.0;

    // Sample width at 9 stations along the edge and require constant width on both faces
    // (refuses tapered / varying-height walls and mid-edge cutouts).
    let stations = [0.02, 0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875, 0.98];
    let mut w_min = [f64::INFINITY; 2];
    let mut w_max = [0.0f64; 2];
    for &frac in &stations {
        let m = p0 + ax * (len * frac);
        for k in 0..2 {
            let wk = face_width_at(b, fs[k], e, m, d[k]).ok_or("could not measure face width")?;
            w_min[k] = w_min[k].min(wk);
            w_max[k] = w_max[k].max(wk);
        }
    }
    for k in 0..2 {
        if !w_min[k].is_finite() || w_min[k] <= 1e-6 {
            return Err("could not measure face width");
        }
        if (w_max[k] - w_min[k]) > 1e-3 * w_min[k] {
            return Err("cliff-edge fillet requires constant face width along the edge");
        }
    }

    // Check that no boundary edge of either face intrudes into the sweep rectangle
    // (0 < axial < len, 0 < transverse < w_min[k]), catching narrow notches/cutouts between stations.
    for k in 0..2 {
        let eps_tr = 1e-3 * w_min[k];
        for &l in &b.face(fs[k]).loops {
            for &co in &b.loops[l.idx()].coedges {
                let oe = b.coedge(co).edge;
                if oe == e {
                    continue;
                }
                let oed = b.edge(oe);
                let n_s = if matches!(oed.curve, Curve::Line { .. }) { 4 } else { 16 };
                for i in 0..=n_s {
                    let t = oed.t0 + (oed.t1 - oed.t0) * (i as f64 / n_s as f64);
                    let q = oed.curve.eval(t);
                    let ax_q = (q - p0).dot(ax);
                    let tr_q = (q - p0).dot(d[k]);
                    if ax_q > 1e-3 * len && ax_q < (1.0 - 1e-3) * len && tr_q > eps_tr && tr_q < w_min[k] - eps_tr {
                        return Err("cliff-edge fillet requires unobstructed faces along the edge");
                    }
                }
            }
        }
    }

    Ok(StraightEdgeInfo {
        edge: e,
        faces: [fs[0], fs[1]],
        v0: ed.v0,
        v1: ed.v1,
        p0,
        p1,
        ax,
        len,
        d,
        out_n,
        w: w_min,
        convex,
    })
}

/// Exact analytical largest smooth radius for which the rolling ball stays tangent to both faces
/// along a single supported straight edge between two constant-width, hole-free planar faces.
///
/// Returns `None` if `sel.len() != 1` or the edge is outside the supported cliff-edge scope.
pub fn largest_smooth_radius(b: &Body, sel: &[(String, String, Vec3)]) -> Option<f64> {
    if sel.len() != 1 {
        return None;
    }
    let (fa, fb, at) = &sel[0];
    let e = find_edge(b, fa, fb, *at)?;
    let info = inspect_straight_edge(b, e).ok()?;
    let alpha = info.d[0].dot(info.d[1]).clamp(-1.0, 1.0).acos();
    if alpha < 1e-4 || alpha > std::f64::consts::PI - 1e-4 {
        return None;
    }
    let k = 1.0 / (0.5 * alpha).tan();
    let lim = info.w[0].min(info.w[1]) / k;
    (lim > 0.0 && lim.is_finite()).then_some(lim)
}

/// Build the 2D cross-section wedge loop in the `(ux, uy)` plane centered at `m`.
fn build_wedge_loop(
    sec: &CliffSection,
    m: Vec3,
    ux: Vec3,
    uy: Vec3,
    convex: bool,
    out_n: [Vec3; 2],
    r: f64,
) -> ProfileLoop {
    let to2 = |p: Vec3| Vec2::new((p - m).dot(ux), (p - m).dot(uy));
    let cp = Vec2::ZERO;
    let t0 = to2(sec.t0);
    let t1 = to2(sec.t1);
    let cc = to2(sec.center);

    let (a, b_pt) = if t0.cross(t1) >= 0.0 { (t0, t1) } else { (t1, t0) };

    let va = a - cc;
    let vb = b_pt - cc;
    let sweep = va.cross(vb).atan2(va.dot(vb));
    let ccw = sweep > 0.0;
    let arc_seg = if ccw {
        ProfileSeg::arc("arc", cc, a, b_pt)
    } else {
        let x = va.normalize();
        ProfileSeg {
            tag: "arc".into(),
            curve: Curve2::Circle { c: cc, x, r: va.len(), ccw: false },
            t0: 0.0,
            t1: -sweep,
            rev: false,
        }
    };

    if convex {
        let back = (0.05 * r).min(0.5);
        let o0 = to2(m + out_n[0] * back);
        let o1 = to2(m + out_n[1] * back);
        let (oa, ob) = if t0.cross(t1) >= 0.0 { (o0, o1) } else { (o1, o0) };
        let a_out = a + oa;
        let b_out = b_pt + ob;
        let cp_out = oa + ob;
        ProfileLoop::new(vec![
            ProfileSeg::line("l1", cp_out, a_out),
            ProfileSeg::line("l2", a_out, a),
            arc_seg,
            ProfileSeg::line("l3", b_pt, b_out),
            ProfileSeg::line("l4", b_out, cp_out),
        ])
    } else {
        ProfileLoop::new(vec![
            ProfileSeg::line("l1", cp, a),
            arc_seg,
            ProfileSeg::line("l2", b_pt, cp),
        ])
    }
}

/// Exact 2D area of the ideal rolling-ball wedge `(m, t0, arc, t1)` in the cross-section plane.
fn exact_wedge_area(sec: &CliffSection, m: Vec3, ux: Vec3, uy: Vec3) -> f64 {
    let to2 = |p: Vec3| Vec2::new((p - m).dot(ux), (p - m).dot(uy));
    let t0 = to2(sec.t0);
    let t1 = to2(sec.t1);
    let cc = to2(sec.center);
    let (a, b_pt) = if t0.cross(t1) >= 0.0 { (t0, t1) } else { (t1, t0) };
    let va = a - cc;
    let vb = b_pt - cc;
    let r = va.len();
    let theta = va.cross(vb).atan2(va.dot(vb)).abs();
    let tri = 0.5 * a.cross(b_pt).abs();
    let seg = 0.5 * r * r * (theta - theta.sin());
    (tri - seg).max(0.0)
}

/// Axial `[s_min, s_max]` extent along `ax` (measured from `p0`) of the end-wall face(s) incident
/// to vertex `v`, excluding `info.faces` and any planar continuation coplanar with them.
fn end_wall_axial_span(
    b: &Body,
    v: VertexId,
    edge_faces: &[FaceId; 2],
    out_n: &[Vec3; 2],
    p0: Vec3,
    ax: Vec3,
) -> Option<(f64, f64)> {
    let vp = b.vertex(v).p;
    let mut s_min = f64::INFINITY;
    let mut s_max = f64::NEG_INFINITY;
    for f in b.face_ids() {
        if f == edge_faces[0] || f == edge_faces[1] {
            continue;
        }
        // Skip planar faces coplanar with either edge face (e.g. a split continuation of the floor or back wall).
        if matches!(b.face(f).surface, Surface::Plane { .. }) {
            let fn_u = b.planar_normal(f).normalize();
            let coplanar = (0..2).any(|k| {
                fn_u.dot(out_n[k]).abs() > 0.999 && (vp - p0).dot(out_n[k]).abs() < 1e-5
            });
            if coplanar {
                continue;
            }
        }
        let mut touches_v = false;
        for &lp in &b.face(f).loops {
            for &co in &b.loops[lp.idx()].coedges {
                let ed = b.edge(b.coedge(co).edge);
                if ed.v0 == v
                    || ed.v1 == v
                    || b.vertex(ed.v0).p.dist(vp) < 1e-6
                    || b.vertex(ed.v1).p.dist(vp) < 1e-6
                {
                    touches_v = true;
                    break;
                }
            }
            if touches_v {
                break;
            }
        }
        if !touches_v {
            continue;
        }
        for &lp in &b.face(f).loops {
            for &co in &b.loops[lp.idx()].coedges {
                let ed = b.edge(b.coedge(co).edge);
                let n_s = if matches!(ed.curve, Curve::Line { .. }) { 2 } else { 16 };
                for i in 0..=n_s {
                    let t = ed.t0 + (ed.t1 - ed.t0) * (i as f64 / n_s as f64);
                    let s = (ed.curve.eval(t) - p0).dot(ax);
                    s_min = s_min.min(s);
                    s_max = s_max.max(s);
                }
            }
        }
    }
    (s_min.is_finite() && s_max.is_finite()).then_some((s_min, s_max))
}

/// Build the 3D extruded rolling-ball wedge tool for one straight edge `info` at radius `r`.
fn build_cliff_tool(b: &Body, info: &StraightEdgeInfo, r: f64, tol: f64) -> Result<(Body, CliffSection, f64), BlendError> {
    let m = (info.p0 + info.p1) * 0.5;
    let sec = solve_cliff_section(m, info.d[0], info.d[1], info.w[0], info.w[1], r)
        .ok_or_else(|| BlendError::detail("blendOverflow", "cliff-edge rolling ball cannot bridge the edge at this radius"))?;

    let contain = Containment::new(b, tol);
    let into = (info.d[0] + info.d[1]).try_normalize().unwrap_or(info.d[0]);
    let eps_wall = (0.05 * info.len).min(1.0).max(1e-4 * info.len);
    let eps_in = 5e-3_f64.min(0.01 * info.w[0].min(info.w[1]));

    // Determine whether each end of a concave edge runs into a wall (solid material past p0 / p1).
    let end_is_walled = |end_pt: Vec3, out_dir: Vec3| -> bool {
        let probe = end_pt + out_dir * eps_wall + into * eps_in;
        contain.classify_point(probe, tol) == Loc::In
    };
    let w_start = !info.convex && end_is_walled(info.p0, -info.ax);
    let w_end = !info.convex && end_is_walled(info.p1, info.ax);

    // Open (unwalled) ends MUST be square to `ax` on both faces (refuses oblique/parallelogram ends).
    let check_open_end = |v: VertexId, walled: bool| -> Result<(), BlendError> {
        if !walled
            && (!end_edge_is_square(b, info.faces[0], info.edge, v, info.ax)
                || !end_edge_is_square(b, info.faces[1], info.edge, v, info.ax))
        {
            return Err(BlendError::detail(
                "blendUnsupported",
                "cliff-edge fillet requires square ends perpendicular to the edge",
            ));
        }
        Ok(())
    };
    check_open_end(info.v0, w_start)?;
    check_open_end(info.v1, w_end)?;

    let ux = info.d[0];
    let uy = info.ax.cross(ux).try_normalize().ok_or_else(|| BlendError::code("blendFailed"))?;
    let prof_loop = build_wedge_loop(&sec, m, ux, uy, info.convex, info.out_n, r);
    let exact_vol = exact_wedge_area(&sec, m, ux, uy) * info.len;

    let (blo, bhi) = b.bbox();
    let diag = (bhi - blo).len().max(info.len);
    let pad = diag.min(2.0 * r + 10.0);
    let ext0 = if w_start { pad } else if info.convex { 0.05 * r.min(1.0) } else { 0.0 };
    let ext1 = if w_end { pad } else if info.convex { 0.05 * r.min(1.0) } else { 0.0 };

    let start_frame = Frame::from_xy(info.p0 - info.ax * ext0, ux, uy);
    let profile = Profile::new(start_frame, vec![ProfileRegion { outer: prof_loop, holes: vec![] }]);
    let mut tool = extrude("CLIFF", &profile, ExtrudeOpts::blind(info.len + ext0 + ext1))
        .map_err(|e| BlendError::detail("blendFailed", &format!("cliff extrude: {e:?}")))?;

    if w_start || w_end {
        let trimmed = crate::boolean::boolean(&tool, b, Op::Cut, tol)
            .map_err(|e| BlendError::detail("blendFailed", &format!("cliff wall trim: {e:?}")))?;
        let mut tb = trimmed.body;
        if tb.num_lumps() > 1 {
            let target = m + into * (0.01 * r.min(info.w[0].min(info.w[1])));
            let lumps: Vec<_> = tb.lump_ids().collect();
            let best_lump = lumps
                .iter()
                .copied()
                .min_by(|&la, &lb| {
                    let fa: Vec<_> = tb.face_ids().filter(|&f| tb.face_lump(f) == la).collect();
                    let fb: Vec<_> = tb.face_ids().filter(|&f| tb.face_lump(f) == lb).collect();
                    let da = ck_topo::region::nearest_boundary_in(&tb, &fa, target).map_or(f64::INFINITY, |x| x.0);
                    let db = ck_topo::region::nearest_boundary_in(&tb, &fb, target).map_or(f64::INFINITY, |x| x.0);
                    da.total_cmp(&db)
                })
                .ok_or_else(|| BlendError::detail("blendFailed", "cliff wall trim left no solid"))?;
            for l in lumps {
                if l != best_lump {
                    for &sh in &tb.lumps[l.idx()].shells {
                        for &f in &tb.shells[sh.idx()].faces {
                            tb.faces[f.idx()].alive = false;
                        }
                        tb.shells[sh.idx()].alive = false;
                    }
                    tb.lumps[l.idx()].alive = false;
                }
            }
        }
        // Check the finished trimmed tool against the body:
        // 1. Must stay within the base solid's bounding box.
        // 2. Must not reach the uncut far cap of the padded extrusion.
        // 3. Must end within the axial extent of the end-wall face(s) incident to the endpoint
        //    (refuses narrow/slanted/cylindrical/low stubs that let the fillet leak past to a far wall).
        let alive_faces: Vec<_> = tb.face_ids().collect();
        let (tlo, thi) = tb.bbox_of_faces(&alive_faces);
        let margin = (1e-3 * diag).min(1e-2).max(tol * 10.0);
        if tlo.x < blo.x - margin || thi.x > bhi.x + margin
            || tlo.y < blo.y - margin || thi.y > bhi.y + margin
            || tlo.z < blo.z - margin || thi.z > bhi.z + margin
        {
            return Err(BlendError::detail(
                "blendUnsupported",
                "end wall does not fully stop the cliff-edge fillet inside the solid",
            ));
        }
        let mut s_min = f64::INFINITY;
        let mut s_max = f64::NEG_INFINITY;
        for &f in &alive_faces {
            for &lp in &tb.face(f).loops {
                for &co in &tb.loops[lp.idx()].coedges {
                    let ed = tb.edge(tb.coedge(co).edge);
                    for i in 0..=4 {
                        let t = ed.t0 + (ed.t1 - ed.t0) * (i as f64 / 4.0);
                        let s = (ed.curve.eval(t) - info.p0).dot(info.ax);
                        s_min = s_min.min(s);
                        s_max = s_max.max(s);
                    }
                }
            }
        }
        if w_start {
            let wall_lo = end_wall_axial_span(b, info.v0, &info.faces, &info.out_n, info.p0, info.ax)
                .map(|(lo, _)| lo)
                .unwrap_or(0.0);
            if s_min <= -ext0 + margin || s_min < wall_lo - margin {
                return Err(BlendError::detail(
                    "blendUnsupported",
                    "end wall does not fully stop the cliff-edge fillet",
                ));
            }
        }
        if w_end {
            let wall_hi = end_wall_axial_span(b, info.v1, &info.faces, &info.out_n, info.p0, info.ax)
                .map(|(_, hi)| hi)
                .unwrap_or(info.len);
            if s_max >= info.len + ext1 - margin || s_max > wall_hi + margin {
                return Err(BlendError::detail(
                    "blendUnsupported",
                    "end wall does not fully stop the cliff-edge fillet",
                ));
            }
        }
        tool = tb;
    }

    Ok((tool, sec, exact_vol))
}

/// Apply a cliff-edge / hold-line fillet of radius `r` along a single straight edge between two
/// constant-width, hole-free planar faces with square (or full-height walled) ends.
pub fn cliff_fillet(b: &Body, sel: &[(String, String, Vec3)], r: f64, feat_id: &str, tol: f64) -> Result<Body, BlendError> {
    if !(r > 0.0 && r.is_finite()) {
        return Err(BlendError::code("invalidValue"));
    }
    if sel.len() != 1 {
        return Err(BlendError::detail(
            "blendUnsupported",
            "cliff-edge fillet only supports a single straight edge between two planar faces",
        ));
    }
    let (fa, fb, at) = &sel[0];
    let e = find_edge(b, fa, fb, *at).ok_or_else(|| BlendError::code("missingEdge"))?;
    let info = inspect_straight_edge(b, e).map_err(|msg| BlendError::detail("blendUnsupported", msg))?;
    let op = if info.convex { Op::Cut } else { Op::Union };
    let name = FaceName::blend(feat_id, 0);

    let v_base = ck_topo::mass::signed_volume(b, &b.face_ids().collect::<Vec<_>>());

    let try_r = |rad: f64| -> Result<Body, BlendError> {
        let (mut tool, _sec, exact_vol) = build_cliff_tool(b, &info, rad, tol)?;
        for f in tool.face_ids().collect::<Vec<_>>() {
            if tool.face_id_str(f).contains(".S.arc") || matches!(tool.face(f).surface, Surface::Cylinder { .. }) {
                tool.faces[f.idx()].name = name.clone();
            }
        }
        let out = match apply_tool(b, &tool, op, &name, vec![], tol) {
            Ok((out, _h)) => out,
            Err(e) if !info.convex && e.detail.as_deref().is_some_and(|d| d.starts_with("sanity at tol")) => {
                // When a walled-end tool was pre-trimmed by `tool - b`, `tool` is disjoint from `b`
                // so `vol(b U tool) == vol(b) + vol(tool)` up to 1-2 ULPs; unite directly and verify.
                let res = crate::boolean::boolean(b, &tool, op, tol)
                    .map_err(|be| BlendError::detail("blendFailed", &format!("cliff boolean: {be:?}")))?;
                let v1 = ck_topo::mass::signed_volume(&res.body, &res.body.face_ids().collect::<Vec<_>>());
                let vt = ck_topo::mass::signed_volume(&tool, &tool.face_ids().collect::<Vec<_>>());
                if (v1 - (v_base + vt)).abs() > 1e-4 * vt.abs().max(1e-12) {
                    return Err(e);
                }
                res.body
            }
            Err(e) => return Err(e),
        };
        // Refuse if any original face of `b` (other than the two faces incident to the filleted
        // edge, which may be consumed when held) vanishes completely from `out`. This catches
        // sliver obstacles (e.g. a 0.05 x 0.05 x 2 mm pin) swallowed inside a convex cut's margin.
        let base_face_name = |body: &Body, f: FaceId| -> FaceName {
            let mut n = body.face(f).name.clone();
            n.region = None;
            n
        };
        let allowed_consumed = [base_face_name(b, info.faces[0]), base_face_name(b, info.faces[1])];
        let out_names: Vec<FaceName> = out.face_ids().map(|f| base_face_name(&out, f)).collect();
        for f in b.face_ids() {
            let bn = base_face_name(b, f);
            if bn == allowed_consumed[0] || bn == allowed_consumed[1] {
                continue;
            }
            if !out_names.contains(&bn) {
                return Err(BlendError::detail(
                    "blendUnsupported",
                    "cliff-edge fillet removed an unrelated face of the solid",
                ));
            }
        }
        if info.convex {
            // For a convex cut, ONLY the blend cylinder (`name`) may cut into the base solid.
            // If any exterior skirt or end-overrun face (`CLIFF.*`) survived in `out`, or if the
            // removed volume differs from the exact ideal wedge (scaled to the wedge/part volume),
            // the overrun gouged adjacent geometry.
            if out.face_ids().any(|f| out.face_id_str(f).starts_with("CLIFF.")) {
                return Err(BlendError::detail(
                    "blendUnsupported",
                    "adjacent geometry obstructs the convex cliff-edge fillet",
                ));
            }
            let v_out = ck_topo::mass::signed_volume(&out, &out.face_ids().collect::<Vec<_>>());
            let removed = v_base - v_out;
            let vol_tol = (1e-4 * exact_vol).max(1e-10 * v_base.abs());
            if (removed - exact_vol).abs() > vol_tol {
                return Err(BlendError::detail(
                    "blendUnsupported",
                    "convex cliff-edge fillet cut outside the expected wedge",
                ));
            }
        }
        let errs = ck_check::validate(&out, tol);
        if !errs.is_empty() {
            return Err(BlendError::detail("blendFailed", &format!("cliff check: {:?}", errs[0])));
        }
        Ok(out)
    };

    match try_r(r) {
        Ok(ok) => Ok(ok),
        Err(first_err) => {
            if first_err.code == "blendUnsupported" || first_err.code == "blendOverflow" {
                return Err(first_err);
            }
            let alpha = info.d[0].dot(info.d[1]).clamp(-1.0, 1.0).acos();
            let k_sp = 1.0 / (0.5 * alpha).tan();
            let near_lim = info.w.iter().any(|&wi| ((r * k_sp) / wi - 1.0).abs() < 1e-3);
            if near_lim {
                try_r(r * (1.0 + 1e-4)).map_err(|_| first_err)
            } else {
                Err(first_err)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn solve_cliff_section_regimes() {
        let m = Vec3::ZERO;
        let d0 = Vec3::X;
        let d1 = Vec3::Z;
        // Normal (r=5 on 20x12 walls): both tangent
        let s = solve_cliff_section(m, d0, d1, 20.0, 12.0, 5.0).unwrap();
        assert_eq!(s.held, [false, false]);
        assert!((s.t0 - Vec3::new(5.0, 0.0, 0.0)).len() < 1e-12);
        assert!((s.t1 - Vec3::new(0.0, 0.0, 5.0)).len() < 1e-12);
        assert!((s.center.dist(s.t0) - 5.0).abs() < 1e-12);
        assert!((s.center.dist(s.t1) - 5.0).abs() < 1e-12);

        // Cliff-edge (r=25 on floor=30, wall=10): pins wall top (0,0,10), tangent to floor
        let s = solve_cliff_section(m, d0, d1, 30.0, 10.0, 25.0).unwrap();
        assert_eq!(s.held, [false, true]);
        let expected_x = (2.0 * 25.0 * 10.0 - 100.0_f64).sqrt(); // 20.0
        assert!((s.t0.x - expected_x).abs() < 1e-12);
        assert!((s.t1 - Vec3::new(0.0, 0.0, 10.0)).len() < 1e-12);
        assert!((s.center.dist(s.t0) - 25.0).abs() < 1e-12);
        assert!((s.center.dist(s.t1) - 25.0).abs() < 1e-12);

        // Edge-edge (r=25 on floor=15, wall=10): pins both edges
        let s = solve_cliff_section(m, d0, d1, 15.0, 10.0, 25.0).unwrap();
        assert_eq!(s.held, [true, true]);
        assert!((s.t0 - Vec3::new(15.0, 0.0, 0.0)).len() < 1e-12);
        assert!((s.t1 - Vec3::new(0.0, 0.0, 10.0)).len() < 1e-12);
        assert!((s.center.dist(s.t0) - 25.0).abs() < 1e-12);
        assert!((s.center.dist(s.t1) - 25.0).abs() < 1e-12);

        // Absurd radius refused
        assert!(solve_cliff_section(m, d0, d1, 30.0, 10.0, f64::MAX / 4.0).is_none());
    }

    #[test]
    fn cliff_fillet_step_wall_exact_and_overflow() {
        let f_yz = Frame::from_xy(Vec3::ZERO, Vec3::X, Vec3::Z);
        let pts = [
            Vec2::new(0.0, 0.0),
            Vec2::new(40.0, 0.0),
            Vec2::new(40.0, 5.0),
            Vec2::new(10.0, 5.0),
            Vec2::new(10.0, 15.0),
            Vec2::new(0.0, 15.0),
        ];
        let tags = ["bot", "front", "floor", "wall", "top", "back"];
        let lp = ProfileLoop::new((0..6).map(|i| ProfileSeg::line(tags[i], pts[i], pts[(i + 1) % 6])).collect());
        let step = extrude("F1", &Profile::new(f_yz, vec![ProfileRegion { outer: lp, holes: vec![] }]), ExtrudeOpts::blind(40.0)).unwrap();
        let vol0 = ck_topo::mass::signed_volume(&step, &step.face_ids().collect::<Vec<_>>());
        let sel = vec![("F1.S.floor".into(), "F1.S.wall".into(), Vec3::new(10.0, -20.0, 5.0))];

        let lim = largest_smooth_radius(&step, &sel).unwrap();
        assert!((lim - 10.0).abs() < 1e-6, "expected 10.0, got {lim}");

        let r10 = cliff_fillet(&step, &sel, 10.0, "F2", 1e-6).unwrap();
        let v10 = ck_topo::mass::signed_volume(&r10, &r10.face_ids().collect::<Vec<_>>());
        let exp10 = (1.0 - std::f64::consts::FRAC_PI_4) * 100.0 * 40.0;
        assert!((v10 - vol0 - exp10).abs() < 2e-3 * exp10, "r=10 added {} vs expected {}", v10 - vol0, exp10);

        let r25 = cliff_fillet(&step, &sel, 25.0, "F2", 1e-6).unwrap();
        let v25 = ck_topo::mass::signed_volume(&r25, &r25.face_ids().collect::<Vec<_>>());
        let theta = (20.0_f64).atan2(15.0);
        let seg_area = 0.5 * 25.0 * 25.0 * (theta - theta.sin());
        let exp25 = (0.5 * 10.0 * 20.0 - seg_area) * 40.0;
        assert!((v25 - vol0 - exp25).abs() < 2e-3 * exp25, "r=25 added {} vs expected {}", v25 - vol0, exp25);
    }

    #[test]
    fn cliff_fillet_convex_edge_face_and_edge_edge() {
        let f_xz = Frame::from_xy(Vec3::ZERO, Vec3::X, Vec3::Z);
        let pts = [Vec2::new(0.0, 0.0), Vec2::new(30.0, 0.0), Vec2::new(30.0, 10.0), Vec2::new(0.0, 10.0)];
        let tags = ["bot", "front", "top", "back"];
        let lp = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(tags[i], pts[i], pts[(i + 1) % 4])).collect());
        let blk = extrude("F1", &Profile::new(f_xz, vec![ProfileRegion { outer: lp, holes: vec![] }]), ExtrudeOpts::blind(40.0)).unwrap();
        let vol0 = ck_topo::mass::signed_volume(&blk, &blk.face_ids().collect::<Vec<_>>());
        let sel = vec![("F1.S.front".into(), "F1.S.top".into(), Vec3::new(30.0, -20.0, 10.0))];

        assert!((largest_smooth_radius(&blk, &sel).unwrap() - 10.0).abs() < 1e-6);

        let r25 = cliff_fillet(&blk, &sel, 25.0, "F2", 1e-6).unwrap();
        let v25 = ck_topo::mass::signed_volume(&r25, &r25.face_ids().collect::<Vec<_>>());
        let theta = (20.0_f64).atan2(15.0);
        let seg_area = 0.5 * 25.0 * 25.0 * (theta - theta.sin());
        let exp25 = (0.5 * 10.0 * 20.0 - seg_area) * 40.0;
        assert!((vol0 - v25 - exp25).abs() < 2e-3 * exp25, "convex r=25 removed {} vs expected {}", vol0 - v25, exp25);

        let pts2 = [Vec2::new(0.0, 0.0), Vec2::new(15.0, 0.0), Vec2::new(15.0, 10.0), Vec2::new(0.0, 10.0)];
        let lp2 = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(tags[i], pts2[i], pts2[(i + 1) % 4])).collect());
        let blk2 = extrude("F1", &Profile::new(f_xz, vec![ProfileRegion { outer: lp2, holes: vec![] }]), ExtrudeOpts::blind(40.0)).unwrap();
        let vol2 = ck_topo::mass::signed_volume(&blk2, &blk2.face_ids().collect::<Vec<_>>());
        let sel2 = vec![("F1.S.front".into(), "F1.S.top".into(), Vec3::new(15.0, -20.0, 10.0))];
        let r25_ee = cliff_fillet(&blk2, &sel2, 25.0, "F2", 1e-6).unwrap();
        let v25_ee = ck_topo::mass::signed_volume(&r25_ee, &r25_ee.face_ids().collect::<Vec<_>>());
        let chord = (15.0_f64 * 15.0 + 10.0 * 10.0).sqrt();
        let half_ang = (0.5 * chord / 25.0).asin();
        let seg_ee = 0.5 * 25.0 * 25.0 * (2.0 * half_ang - (2.0 * half_ang).sin());
        let exp_ee = (0.5 * 15.0 * 10.0 - seg_ee) * 40.0;
        assert!((vol2 - v25_ee - exp_ee).abs() < 2e-3 * exp_ee, "edge-edge r=25 removed {} vs expected {}", vol2 - v25_ee, exp_ee);
    }
}
