//! A smooth (G1) corner for the rim round of an extruded free-form profile at a SHARP convex corner (`cornerStyle: "smooth"`).
//!
//! The default (`"mitre"`) crosses the two blend strips along a crease (`spline_rim.rs`). Here the strips stop where their cap
//! contact curves meet (at the cap vertex `P`, the same parameters the mitre uses) and a corner patch fills the rest. The patch is
//! the same rational section the strips use, with the cap contact row collapsed to the single point `P`:
//!
//! ```text
//!   S(s, w) = rational quadratic (weights 1, 1/sqrt 2, 1) through  B(s),  B(s) + r u^-1 (the rim, lifted),  P
//! ```
//!
//! where `B(s)` runs along the wall contact curve of the first link from its end `W_A` to the wall vertex `W0` (on the vertical
//! edge of the corner), then along the wall contact curve of the second link to its end `W_B`. Every `s` gives a quarter ellipse
//! from `B(s)` (tangent vertical, so tangent to the walls) to `P` (tangent horizontal, so tangent to the cap). At the two ends the
//! ellipse is the strip's own end section (a circle of the round's radius), and `dS/ds` has no component in the section plane
//! there, so the patch is G1 to the strip along it; along `B(s)` the tangent plane is the wall's. The only singular point is `W0`,
//! where the sharp vertical edge ends in the patch (a cone of normals from one wall's to the other's), and the apex `P`.
//!
//! Chamfers have no tangent contact with the walls, so a smooth corner is refused for them by name.
use super::spline_rim::{miss, R};
use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::nurbs::bspline::BSplineCurve;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::surface::Surface;
use ck_geom::{Vec2, Vec3};
use ck_topo::body::{Body, CoedgeId, EdgeId, FaceName, ShellId, VertexId};
use std::cell::Cell;

thread_local! {
    static SMOOTH: Cell<bool> = const { Cell::new(false) };
}

/// Sets the corner style of the rim rounds built while it lives (`smooth`: the G1 corner patch, else the mitre).
pub struct CornerStyleGuard(bool);

impl CornerStyleGuard {
    pub fn new(smooth: bool) -> CornerStyleGuard {
        CornerStyleGuard(SMOOTH.with(|c| c.replace(smooth)))
    }
}

impl Drop for CornerStyleGuard {
    fn drop(&mut self) {
        SMOOTH.with(|c| c.set(self.0));
    }
}

/// Is the smooth corner asked for?
pub(super) fn smooth() -> bool {
    SMOOTH.with(|c| c.get())
}

/// The blend number of the patch at the corner vertex `v` (`FaceName::blend(feature, PATCH_BASE + v)`): above every pick's number.
pub const PATCH_BASE: u32 = 1_000_000;

/// How many smooth corner patches of `feature` the body has (a `cornerStyle: "smooth"` that took effect made at least one).
pub fn smooth_corner_patches(b: &Body, feature: &str) -> usize {
    b.face_ids()
        .filter(|&f| {
            let n = &b.face(f).name;
            n.feature == feature && matches!(n.role, ck_topo::body::Role::Blend(k) if k >= PATCH_BASE)
        })
        .count()
}

/// One link's end at a smooth corner.
pub(super) struct End {
    pub wall_edge: EdgeId,
    pub c_wall: CoedgeId,
    /// the corner is at the edge's `v1` (parameter increases toward it)
    pub hi: bool,
    /// parameter where the strip stops (the cap contact meets `P`)
    pub tc: f64,
    /// new vertex at the wall contact curve's end of the strip
    pub wa: VertexId,
    /// the strip's end section, wall to cap: `wa` to the cap vertex, parameter 0..1
    pub arc: EdgeId,
    pub wc: BSplineCurve,
    pub mc: BSplineCurve,
    /// outward normal in the cap plane at the corner
    pub n: Vec3,
}

/// The strip's end section as a rational quadratic from the wall contact `wc(tc)` over the rim `mc(tc)` to the cap vertex `p`.
pub(super) fn end_arc(wc: &BSplineCurve, mc: &BSplineCurve, tc: f64, p: Vec3) -> R<BSplineCurve> {
    BSplineCurve::new_rational(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], vec![wc.eval(tc), mc.eval(tc), p], vec![1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0]).map_err(|_| miss("curve or surface construction failed"))
}

/// `a` then `b` as one cubic B-spline (C0 at the joint), `a` from `a.domain().0` to its end, `b` shifted to start there.
fn join(a: &BSplineCurve, b: &BSplineCurve) -> BSplineCurve {
    let p = a.degree;
    let (_, ea) = a.domain();
    let (sb, eb) = b.domain();
    let b = b.reparam(ea, ea + (eb - sb));
    let mut knots: Vec<f64> = a.knots[..a.knots.len() - 1].to_vec();
    knots.extend_from_slice(&b.knots[p + 1..]);
    let mut ctrl = a.ctrl.clone();
    ctrl.extend_from_slice(&b.ctrl[1..]);
    BSplineCurve { degree: p, knots, ctrl, weights: None }
}

/// The two rows (wall contact, rim) of the patch: link `a` from `W_A` to the corner, link `b` from the corner to `W_B`, as one
/// curve each in a parameter `u` that runs along them. Returns also how an edge parameter `t` maps to `u` on each side:
/// `u = o + sg t`.
struct URows {
    w: BSplineCurve,
    m: BSplineCurve,
    a: (f64, f64),
    b: (f64, f64),
    u_a0: f64,
    u_joint: f64,
    u_end: f64,
}

fn rows_of(ea: &End, eb: &End, ta_corner: f64, tb_corner: f64) -> URows {
    let piece = |c: &BSplineCurve, t0: f64, t1: f64| c.segment(t0.min(t1), t0.max(t1));
    let (lo_a, hi_a) = (ea.tc.min(ta_corner), ea.tc.max(ta_corner));
    let (lo_b, hi_b) = (eb.tc.min(tb_corner), eb.tc.max(tb_corner));
    // A runs toward the corner: parameter increasing when the corner is its hi end
    let fa = |c: &BSplineCurve| {
        let s = piece(c, ea.tc, ta_corner);
        if ea.hi {
            s
        } else {
            s.reversed()
        }
    };
    let fb = |c: &BSplineCurve| {
        let s = piece(c, eb.tc, tb_corner);
        if eb.hi {
            s.reversed()
        } else {
            s
        }
    };
    let (wa, ma, wb, mb) = (fa(&ea.wc), fa(&ea.mc), fb(&eb.wc), fb(&eb.mc));
    let (da0, da1) = wa.domain();
    let (db0, db1) = wb.domain();
    // u = t on A when the corner is hi, else u = lo + hi - t; B: u_joint + (t - lo_b) when the corner is lo, else u_joint + (hi_b - t)
    let a_map = if ea.hi { (0.0, 1.0) } else { (lo_a + hi_a, -1.0) };
    let b_map = if eb.hi { (da1 + hi_b, -1.0) } else { (da1 - lo_b, 1.0) };
    URows { w: join(&wa, &wb), m: join(&ma, &mb), a: a_map, b: b_map, u_a0: da0, u_joint: da1, u_end: da1 + (db1 - db0) }
}

/// Builds the corner patch and everything around it: the wall contact edges are cut at `W_A` / `W_B`, the pieces from there to the
/// corner become edges of the patch, which is a new face closed by the two strips' end sections.
pub(super) fn finish(b: &mut Body, shell: ShellId, feature: &str, corner: VertexId, tv: VertexId, ends: [End; 2], ncap: Vec3, ta_corner: f64, tb_corner: f64) -> R<()> {
    let ur = rows_of(&ends[0], &ends[1], ta_corner, tb_corner);
    let p = b.vertex(tv).p;
    let nu = ur.w.ctrl.len();
    let c = std::f64::consts::FRAC_1_SQRT_2;
    let build = |flip: bool| -> R<BSplineSurface> {
        let mut ctrl = Vec::with_capacity(nu * 3);
        let mut weights = Vec::with_capacity(nu * 3);
        for i in 0..nu {
            let rowv = [(ur.w.ctrl[i], 1.0), (ur.m.ctrl[i], c), (p, 1.0)];
            let order: [usize; 3] = if flip { [2, 1, 0] } else { [0, 1, 2] };
            for j in order {
                ctrl.push(rowv[j].0);
                weights.push(rowv[j].1);
            }
        }
        BSplineSurface::new(3, 2, ur.w.knots.clone(), vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], nu, 3, ctrl, Some(weights)).map_err(|_| miss("curve or surface construction failed"))
    };
    let want = (ends[0].n + ncap).normalize();
    let um = 0.5 * (ur.u_a0 + ur.u_joint);
    let mut surf = build(false)?;
    let mut flipped = false;
    if Surface::BSpline(Box::new(surf.clone())).normal(um, 0.5).dot(want) < 0.0 {
        surf = build(true)?;
        flipped = true;
    }
    let corner_p = b.vertex(corner).p;
    // 1. cut the wall contact edges, give the stretch to the corner its own edge (and a coedge in the wall's loop)
    let mut pieces: Vec<EdgeId> = vec![];
    for e in &ends {
        let ed = b.edge(e.wall_edge).clone();
        let (t_from, t_to, v0, v1);
        if e.hi {
            (t_from, t_to, v0, v1) = (e.tc, ed.t1, e.wa, corner);
            let m = &mut b.edges[e.wall_edge.idx()];
            m.t1 = e.tc;
            m.v1 = e.wa;
        } else {
            (t_from, t_to, v0, v1) = (ed.t0, e.tc, corner, e.wa);
            let m = &mut b.edges[e.wall_edge.idx()];
            m.t0 = e.tc;
            m.v0 = e.wa;
        }
        let pe = b.add_edge(ed.curve.clone(), t_from, t_to, v0, v1);
        let cw = b.coedge(e.c_wall).clone();
        let lp = cw.lp;
        let nc = b.add_coedge(lp, pe, cw.rev, cw.pcurve.clone());
        // the stretch to the corner follows the cut edge in the traversal, or comes before it
        let after = if e.hi { !cw.rev } else { cw.rev };
        let list = &mut b.loops[lp.idx()].coedges;
        list.pop();
        let pos = list.iter().position(|&x| x == e.c_wall).unwrap();
        list.insert(if after { pos + 1 } else { pos }, nc);
        pieces.push(pe);
    }
    // 2. the patch face
    let k = PATCH_BASE + corner.idx() as u32;
    let fid = b.add_face(shell, Surface::BSpline(Box::new(surf)), true, FaceName::blend(feature, k));
    let lp = b.add_loop(fid);
    let vv = if flipped { 1.0 } else { 0.0 };
    let dv = if flipped { -1.0 } else { 1.0 };
    let side = |ix: usize| -> (f64, f64) {
        if ix == 0 {
            ur.a
        } else {
            ur.b
        }
    };
    // pcurve of an edge piece along the base: u = o + sg t at v = base
    let base_pc = |ix: usize| {
        let (o, sg) = side(ix);
        Curve2::Line { o: Vec2::new(o, vv), d: Vec2::new(sg, 0.0) }
    };
    let arc_pc = |u: f64| Curve2::Line { o: Vec2::new(u, vv), d: Vec2::new(0.0, dv) };
    let (wa, wb) = (ends[0].wa, ends[1].wa);
    // the cycle of the loop: W_A -> corner -> W_B -> P -> W_A (reversed when the surface is flipped)
    let mut cyc: Vec<(VertexId, VertexId, EdgeId, Curve2)> = vec![
        (wa, corner, pieces[0], base_pc(0)),
        (corner, wb, pieces[1], base_pc(1)),
        (wb, tv, ends[1].arc, arc_pc(ur.u_end)),
        (tv, wa, ends[0].arc, arc_pc(ur.u_a0)),
    ];
    if flipped {
        cyc = cyc.into_iter().rev().map(|(a, z, e, pc)| (z, a, e, pc)).collect();
    }
    for (from, _to, e, pc) in cyc {
        let rev = b.edge(e).v0 != from;
        b.add_coedge(lp, e, rev, Some(pc));
    }
    let _ = (corner_p, ur.u_joint);
    Ok(())
}
