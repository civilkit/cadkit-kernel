//! Match surface: move the control rows of a B-spline sheet next to one of its edges so that it meets a
//! reference face along a reference edge at G0, G1, G2 or G3. The reference is never modified.
//!
//! Construction (standard NURBS edge matching, row by row):
//! * the target net is viewed with the matched side as row 0 and the cross parameter `s` running into the
//!   target (`View`); the k-th cross derivative at the edge is `sum_{r <= k} N_r^(k) R_r(t)` (clamped knots: only
//!   rows 0..=k take part), so the rows are solved in order, each a least-squares fit along the edge with the
//!   two end points pinned;
//! * the reference supplies the derivatives of a C^k continuation across the edge: at the edge point Q
//!   (the target's edge parameter mapped linearly onto the reference edge's) the target's cross direction is a uv direction `d` of the reference and
//!   `T_k = D_d^k S_ref(Q)`. Joining C^k to a regular reparametrisation of the reference gives G^k;
//! * `keepParam` keeps the target's cross tangent (its component along the edge and its length) and only turns it
//!   about the edge into the reference tangent plane; `project` lays it along the reference iso-line that is most
//!   across the edge (length kept);
//! * rows beyond the ones the level needs move only when `scope` asks for more: they follow the last matched row with a
//!   linear fall-off. The row on the far side of the net never moves (it carries the opposite edge).
//!
//! Check (independent of the construction): the moved face and the reference face are put in a probe body that
//! shares the reference edge, and [`crate::continuity::judge_edge`] measures gap, angle, curvature and rate; the
//! boundary of the moved face is also measured against the reference edge directly. Nothing is returned unless every
//! level up to the requested one is within tolerance. On a miss the net is re-fitted with more freedom (the way the
//! user would rebuild it) and measured again, so the refusal names freedom that was shown to work.

use crate::continuity;
use crate::surfacing::knit::BodyExt;
use ck_geom::nurbs::basis;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::surface::Surface;
use ck_geom::{Vec2, Vec3};
use ck_topo::body::{Body, CoedgeId, EdgeId, FaceId};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TangentMode {
    KeepParam,
    Project,
}

/// Which side of the target net the matched edge is on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    U0,
    U1,
    V0,
    V1,
}

impl Side {
    pub fn name(self) -> &'static str {
        match self {
            Side::U0 => "u0",
            Side::U1 => "u1",
            Side::V0 => "v0",
            Side::V1 => "v1",
        }
    }
    /// The cross direction is u (the edge runs along v).
    fn cross_is_u(self) -> bool {
        matches!(self, Side::U0 | Side::U1)
    }
}

#[derive(Debug, Clone)]
pub struct Spec {
    /// 0..=3 for G0..G3.
    pub level: u8,
    /// Rows that may move, counted from the edge (None: the level's minimum, level + 1).
    pub scope: Option<usize>,
    pub mode: TangentMode,
    /// Continuity tolerances: gap (mm), angle (deg), curvature (fraction), rate (fraction).
    pub tol: [f64; 4],
}

/// The achieved continuity, measured on the result.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Measured {
    /// Largest gap (mm): the larger of the continuity gap and the moved boundary's distance from the reference edge.
    pub gap: f64,
    /// Largest angle between the normals (degrees).
    pub angle: f64,
    /// Largest relative curvature difference.
    pub curvature: f64,
    /// Largest relative curvature-rate sum; None where the rate could not be measured.
    pub rate: Option<f64>,
    /// Highest level whose numbers (and all lower ones) are within tolerance; None: not even G0.
    pub reached: Option<u8>,
    pub samples: usize,
    /// Samples where the rate was measured (all but at most the two end samples, or `rate` is None).
    pub rate_samples: usize,
}

/// Degree and span count of a net (u, v).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Freedom {
    pub degree: (usize, usize),
    pub spans: (usize, usize),
}

#[derive(Debug, Clone)]
pub struct MatchError {
    pub code: &'static str,
    pub detail: String,
    pub hint: String,
    /// `matchNeedsMoreFreedom` / `matchNotReached`: the target net as it is.
    pub have: Option<Freedom>,
    /// `matchNeedsMoreFreedom`: the smallest net found (re-fitted and measured) that reaches the level.
    pub needed: Option<Freedom>,
    /// The measurement of the attempt at the requested level, when one was built.
    pub measured: Option<Measured>,
    /// `matchReferenceCorner`: where the corner is, and its angle (deg).
    pub at: Option<(Vec3, f64)>,
}

impl MatchError {
    fn new(code: &'static str, detail: impl Into<String>, hint: impl Into<String>) -> MatchError {
        MatchError { code, detail: detail.into(), hint: hint.into(), have: None, needed: None, measured: None, at: None }
    }
}

pub struct Matched {
    pub body: Body,
    pub measured: Measured,
    pub side: Side,
    /// The reference edge runs against the target side.
    pub reversed: bool,
    /// Rows solved for continuity (level + 1) and rows moved in all (scope).
    pub rows: usize,
    pub scope: usize,
    pub net: Freedom,
    /// Control points (nu, nv).
    pub size: (usize, usize),
}

/// A face and one of its edges in a body.
#[derive(Clone, Copy)]
pub struct Pick<'a> {
    pub body: &'a Body,
    pub face: FaceId,
    pub edge: EdgeId,
}

// ------------------------------------------------------------------ the net viewed from the edge

/// The target net with the matched side as row 0: `g[a * nc + r]`, `a` along the edge, `r` across it.
#[derive(Clone)]
struct View {
    side: Side,
    pa: usize,
    ka: Vec<f64>,
    na: usize,
    pc: usize,
    /// Cross knots, reversed for the u1 / v1 sides so that `s` grows into the target.
    kc: Vec<f64>,
    nc: usize,
    g: Vec<Vec3>,
}

impl View {
    fn new(bs: &BSplineSurface, side: Side) -> View {
        let (pa, ka, na, pc, kc, nc) = if side.cross_is_u() {
            (bs.deg_v, bs.knots_v.clone(), bs.nv, bs.deg_u, bs.knots_u.clone(), bs.nu)
        } else {
            (bs.deg_u, bs.knots_u.clone(), bs.nu, bs.deg_v, bs.knots_v.clone(), bs.nv)
        };
        let rev = matches!(side, Side::U1 | Side::V1);
        let kc = if rev {
            let (a, b) = (kc[0], kc[kc.len() - 1]);
            kc.iter().rev().map(|k| a + b - k).collect()
        } else {
            kc
        };
        let mut g = vec![Vec3::ZERO; na * nc];
        for a in 0..na {
            for r in 0..nc {
                g[a * nc + r] = bs.ctrl[Self::index(bs, side, a, r)];
            }
        }
        View { side, pa, ka, na, pc, kc, nc, g }
    }

    /// Index in `bs.ctrl` of view point (a, r).
    fn index(bs: &BSplineSurface, side: Side, a: usize, r: usize) -> usize {
        match side {
            Side::V0 => a * bs.nv + r,
            Side::V1 => a * bs.nv + (bs.nv - 1 - r),
            Side::U0 => r * bs.nv + a,
            Side::U1 => (bs.nu - 1 - r) * bs.nv + a,
        }
    }

    fn write(&self, bs: &BSplineSurface) -> BSplineSurface {
        let mut out = bs.clone();
        for a in 0..self.na {
            for r in 0..self.nc {
                out.ctrl[Self::index(bs, self.side, a, r)] = self.g[a * self.nc + r];
            }
        }
        out
    }

    fn along_domain(&self) -> (f64, f64) {
        (self.ka[self.pa], self.ka[self.na])
    }

    /// Non-zero along basis values at `t`: (first index, values).
    fn along_basis(&self, t: f64) -> (usize, Vec<f64>) {
        let span = basis::find_span(self.na - 1, self.pa, t, &self.ka);
        (span - self.pa, basis::basis_funs(span, t, self.pa, &self.ka))
    }

    /// Row `r` (a curve along the edge) at `t`.
    fn row(&self, r: usize, t: f64) -> Vec3 {
        let (i0, b) = self.along_basis(t);
        let mut p = Vec3::ZERO;
        for (k, w) in b.iter().enumerate() {
            p = p + self.g[(i0 + k) * self.nc + r] * *w;
        }
        p
    }

    /// `N_r^(k)` at the start of the cross knots, k = 0..=kmax, r = 0..=pc.
    fn cross_ders(&self, kmax: usize) -> Vec<Vec<f64>> {
        let s0 = self.kc[self.pc];
        basis::ders_basis_funs(self.pc, s0, self.pc, kmax, &self.kc)
    }

    /// k-th cross derivative at the edge, at `t`.
    fn cross_derivative(&self, ders: &[Vec<f64>], k: usize, t: f64) -> Vec3 {
        let mut p = Vec3::ZERO;
        for r in 0..=k.min(self.pc).min(self.nc - 1) {
            p = p + self.row(r, t) * ders[k][r];
        }
        p
    }
}

fn spans_of(knots: &[f64]) -> usize {
    basis::distinct_knots(knots).len().saturating_sub(1).max(1)
}

fn freedom(bs: &BSplineSurface) -> Freedom {
    Freedom { degree: (bs.deg_u, bs.deg_v), spans: (spans_of(&bs.knots_u), spans_of(&bs.knots_v)) }
}

// ------------------------------------------------------------------ lengths

/// Length of the curve `f` on [a, b] (a chord polygon of `n` pieces).
fn arc_length(f: impl Fn(f64) -> Vec3, a: f64, b: f64, n: usize) -> f64 {
    (1..=n).map(|i| f(a + (b - a) * i as f64 / n as f64).dist(f(a + (b - a) * (i - 1) as f64 / n as f64))).sum()
}

// ------------------------------------------------------------------ the reference

struct Reference<'a> {
    body: &'a Body,
    face: FaceId,
    coedge: CoedgeId,
    t0: f64,
    t1: f64,
    length: f64,
}

/// Point and derivatives of the reference at an edge parameter.
struct RefPoint {
    q: Vec3,
    uv: Vec2,
    su: Vec3,
    sv: Vec3,
    n: Vec3,
    /// Edge tangent (unit, along the edge parameter).
    e: Vec3,
}

impl<'a> Reference<'a> {
    fn new(p: Pick<'a>) -> Result<Reference<'a>, MatchError> {
        let b = p.body;
        let coedge = b
            .edge_coedges(p.edge)
            .into_iter()
            .find(|&c| b.coedge_face(c) == p.face)
            .ok_or_else(|| MatchError::new("missingReference", "the reference edge is not an edge of the reference face", "Pick an edge of the reference face."))?;
        let ed = b.edge(p.edge);
        let (t0, t1) = (ed.t0, ed.t1);
        let curve = ed.curve.clone();
        let length = arc_length(|t| curve.eval(t), t0, t1, 512);
        Ok(Reference { body: b, face: p.face, coedge, t0, t1, length })
    }

    fn surface(&self) -> &Surface {
        &self.body.face(self.face).surface
    }

    fn at(&self, t: f64, near: Option<Vec2>) -> RefPoint {
        let ed = self.body.edge(self.body.coedge(self.coedge).edge);
        // the point is the edge's own; its uv is the coedge's (a fitted pcurve can be a little off), refined by projection
        let q = ed.curve.eval(t);
        let seed = self.body.coedge_uv(self.coedge, t, near);
        let (u, v, _) = self.surface().closest_point_near(q, (seed.x, seed.y));
        let uv = Vec2::new(u, v);
        let d = self.surface().derivs2(uv.x, uv.y);
        let n = d.du.cross(d.dv);
        let n = n.try_normalize().unwrap_or(Vec3::ZERO);
        let e = ed.curve.tangent(t).try_normalize().unwrap_or(Vec3::ZERO);
        RefPoint { q, uv, su: d.du, sv: d.dv, n, e }
    }

    /// k-th derivative along the uv direction `d` at `uv` (k <= 3). Third derivatives: exact on a polynomial
    /// B-spline, else a second-order one-sided difference of the second derivative (stepping back into the face).
    fn dir_derivative(&self, uv: Vec2, d: Vec2, k: usize, h: f64) -> Vec3 {
        let s = self.surface();
        let d2 = |u: f64, v: f64| {
            let x = s.derivs2(u, v);
            x.duu * (d.x * d.x) + x.duv * (2.0 * d.x * d.y) + x.dvv * (d.y * d.y)
        };
        match k {
            0 => s.eval(uv.x, uv.y),
            1 => {
                let x = s.derivs2(uv.x, uv.y);
                x.du * d.x + x.dv * d.y
            }
            2 => d2(uv.x, uv.y),
            _ => {
                if let Surface::BSpline(bs) = s {
                    if !bs.is_rational() {
                        let t = bs.derivs(uv.x, uv.y, 3);
                        let (a, b) = (d.x, d.y);
                        return t[3][0] * (a * a * a) + t[2][1] * (3.0 * a * a * b) + t[1][2] * (3.0 * a * b * b) + t[0][3] * (b * b * b);
                    }
                }
                let g0 = d2(uv.x, uv.y);
                let g1 = d2(uv.x - h * d.x, uv.y - h * d.y);
                let g2 = d2(uv.x - 2.0 * h * d.x, uv.y - 2.0 * h * d.y);
                (g0 * 3.0 - g1 * 4.0 + g2) * (1.0 / (2.0 * h))
            }
        }
    }
}

/// Solve `x Su + y Sv = w` in the least-squares sense (w in or near the tangent plane).
fn to_uv(su: Vec3, sv: Vec3, w: Vec3) -> Option<Vec2> {
    let (a, b, c) = (su.dot(su), su.dot(sv), sv.dot(sv));
    let det = a * c - b * b;
    if !(det.abs() > 1e-20 * (a * c).max(1e-300)) {
        return None;
    }
    let (p, q) = (w.dot(su), w.dot(sv));
    Some(Vec2::new((p * c - q * b) / det, (a * q - b * p) / det))
}

/// Detect a crease of the reference along its edge (normal or edge tangent jumping): sample the edge, take the
/// largest turn between neighbouring samples, and see whether it survives four halvings of the interval.
fn reference_corner(r: &Reference, level: u8) -> Option<(Vec3, f64)> {
    let n = 64;
    let mut hint = None;
    let pts: Vec<RefPoint> = (0..=n)
        .map(|i| {
            let t = r.t0 + (r.t1 - r.t0) * i as f64 / n as f64;
            let p = r.at(t, hint);
            hint = Some(p.uv);
            p
        })
        .collect();
    let turn = |a: &RefPoint, b: &RefPoint| -> f64 {
        let te = a.e.angle(b.e);
        if level >= 1 {
            te.max(a.n.angle(b.n))
        } else {
            te
        }
    };
    let (mut wi, mut wa) = (0, 0.0f64);
    for i in 0..n {
        let a = turn(&pts[i], &pts[i + 1]);
        if a > wa {
            wa = a;
            wi = i;
        }
    }
    if wa.to_degrees() < 0.2 {
        return None;
    }
    // refine: the interval holding the corner keeps its turn as it shrinks; a smooth turn halves each time
    let (mut lo, mut hi) = (r.t0 + (r.t1 - r.t0) * wi as f64 / n as f64, r.t0 + (r.t1 - r.t0) * (wi + 1) as f64 / n as f64);
    let mut a = wa;
    for _ in 0..4 {
        let mid = 0.5 * (lo + hi);
        let (pl, pm, ph) = (r.at(lo, None), r.at(mid, None), r.at(hi, None));
        let (al, ah) = (turn(&pl, &pm), turn(&pm, &ph));
        if al >= ah {
            hi = mid;
            a = al;
        } else {
            lo = mid;
            a = ah;
        }
    }
    (a > 0.5 * wa && a.to_degrees() > 0.5).then(|| (r.at(0.5 * (lo + hi), None).q, a.to_degrees()))
}

// ------------------------------------------------------------------ the target

/// Which net side the edge lies on, checked over the whole edge; the edge must cover the side.
fn find_side(body: &Body, face: FaceId, edge: EdgeId, bs: &BSplineSurface, size: f64) -> Result<Side, MatchError> {
    let ed = body.edge(edge);
    let ((u0, u1), (v0, v1)) = bs.domain();
    let pts: Vec<Vec3> = (0..=16).map(|i| ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * i as f64 / 16.0)).collect();
    let tol = 1e-5 * size.max(1.0);
    let mut best: Option<(Side, f64)> = None;
    for side in [Side::U0, Side::U1, Side::V0, Side::V1] {
        let iso = match side {
            Side::U0 => bs.iso_u(u0),
            Side::U1 => bs.iso_u(u1),
            Side::V0 => bs.iso_v(v0),
            Side::V1 => bs.iso_v(v1),
        };
        let c = ck_geom::curve::Curve::BSpline(iso);
        let dev = pts.iter().map(|p| c.closest_point(*p).1.dist(*p)).fold(0.0f64, f64::max);
        if best.map_or(true, |(_, d)| dev < d) {
            best = Some((side, dev));
        }
    }
    let (side, dev) = best.unwrap();
    let trimmed = || {
        MatchError::new(
            "matchTrimmedTarget",
            "the picked edge is not a whole side of the target's control net (a trimmed or split edge); matching along a trim curve is not supported",
            "Pick an untrimmed side of the surface, or rebuild the trimmed face as a new control net first.",
        )
    };
    if dev > tol {
        return Err(trimmed());
    }
    // the edge must run corner to corner
    let corners = match side {
        Side::U0 => (bs.eval(u0, v0), bs.eval(u0, v1)),
        Side::U1 => (bs.eval(u1, v0), bs.eval(u1, v1)),
        Side::V0 => (bs.eval(u0, v0), bs.eval(u1, v0)),
        Side::V1 => (bs.eval(u0, v1), bs.eval(u1, v1)),
    };
    let (a, b) = (pts[0], pts[16]);
    let covers = (a.dist(corners.0) <= tol && b.dist(corners.1) <= tol) || (a.dist(corners.1) <= tol && b.dist(corners.0) <= tol);
    if !covers {
        return Err(trimmed());
    }
    let _ = face;
    Ok(side)
}

// ------------------------------------------------------------------ construction

/// Least-squares fit of a curve in the along basis to samples `x[m]` at `ts[m]`, the two ends pinned.
fn fit_row(v: &View, ts: &[f64], x: &[Vec3]) -> Option<Vec<Vec3>> {
    let na = v.na;
    let m = ts.len();
    let mut out = vec![Vec3::ZERO; na];
    out[0] = x[0];
    out[na - 1] = x[m - 1];
    if na <= 2 {
        return Some(out);
    }
    let ni = na - 2;
    let mut ata = vec![vec![0.0; ni]; ni];
    let mut atb = vec![Vec3::ZERO; ni];
    for k in 0..m {
        let (i0, b) = v.along_basis(ts[k]);
        let mut full = vec![0.0; na];
        for (j, w) in b.iter().enumerate() {
            full[i0 + j] = *w;
        }
        let rhs = x[k] - out[0] * full[0] - out[na - 1] * full[na - 1];
        for i in 0..ni {
            let bi = full[i + 1];
            if bi == 0.0 {
                continue;
            }
            atb[i] = atb[i] + rhs * bi;
            for j in 0..ni {
                ata[i][j] += bi * full[j + 1];
            }
        }
    }
    let mut cols = [vec![], vec![], vec![]];
    for c in 0..3 {
        let b: Vec<f64> = atb.iter().map(|p| p.get(c)).collect();
        cols[c] = crate::surfacing::rebuild::net::solve(&ata, &b)?;
    }
    for i in 0..ni {
        out[i + 1] = Vec3::new(cols[0][i], cols[1][i], cols[2][i]);
    }
    Some(out)
}

struct Built {
    surface: BSplineSurface,
    rows: usize,
    reversed: bool,
}

/// Solve the rows of `bs` (side `side`) against the reference. `rows` rows (0..rows) are solved for continuity,
/// `scope` rows move in all.
fn construct(bs: &BSplineSurface, side: Side, r: &Reference, spec: &Spec, rows: usize, scope: usize) -> Result<Built, MatchError> {
    let mut v = View::new(bs, side);
    let kmax = rows.saturating_sub(1);
    let ders = v.cross_ders(kmax.max(1));
    let (ta0, ta1) = v.along_domain();
    let m = (10 * v.na).max(64);
    let ts: Vec<f64> = (0..=m).map(|i| ta0 + (ta1 - ta0) * i as f64 / m as f64).collect();
    // orientation: the reference edge start against the row's start
    let r_start = r.at(r.t0, None).q;
    let r_end = r.at(r.t1, None).q;
    let (b0, b1) = (v.row(0, ta0), v.row(0, ta1));
    let reversed = b0.dist(r_end) + b1.dist(r_start) < b0.dist(r_start) + b1.dist(r_end);
    if arc_length(|t| v.row(0, t), ta0, ta1, 64) <= 1e-9 || r.length <= 1e-9 {
        return Err(MatchError::new("matchDegenerateEdge", "the target side or the reference edge has no length", "Pick an edge with a length."));
    }
    // per sample: reference point and the uv direction of the target's cross tangent
    let mut hint: Option<Vec2> = None;
    let mut pts: Vec<RefPoint> = Vec::with_capacity(m + 1);
    for &t in &ts {
        // the target's edge parameter maps linearly onto the reference edge's own parameter: a polynomial row follows
        // the edge best in the edge's own pacing (exact on a spline edge with the same spans; a circle: uniform in angle)
        let f = (t - ta0) / (ta1 - ta0);
        let f = if reversed { 1.0 - f } else { f };
        let tau = r.t0 + (r.t1 - r.t0) * f;
        let p = r.at(tau, hint);
        hint = Some(p.uv);
        pts.push(p);
    }
    // outward: away from the reference face, decided once at the middle sample
    let mid = m / 2;
    let w_at = |p: &RefPoint| p.n.cross(p.e).try_normalize().unwrap_or(Vec3::ZERO);
    let t1_old_mid = v.cross_derivative(&ders, 1, ts[mid]);
    let sign = {
        let p = &pts[mid];
        let w = w_at(p);
        let loops = crate::boolean::classify::face_loops_uv(r.body, r.face);
        let surf = r.surface();
        let step = 1e-3 * r.length.max(1e-6);
        let inside = |s: f64| -> Option<bool> {
            let duv = to_uv(p.su, p.sv, w * (s * step))?;
            Some(crate::boolean::classify::in_loops(surf, p.uv + duv, &loops))
        };
        match (inside(1.0), inside(-1.0)) {
            (Some(true), Some(false)) => -1.0,
            (Some(false), Some(true)) => 1.0,
            // a seam or a tiny face: the side the target is on
            _ => {
                if t1_old_mid.dot(w) >= 0.0 {
                    1.0
                } else {
                    -1.0
                }
            }
        }
    };
    let h_fd = |t1: Vec3| 2e-4 * r.length.max(1e-3) / t1.len().max(1e-12);
    // target derivatives T_k at each sample
    let mut tk: Vec<Vec<Vec3>> = vec![Vec::with_capacity(m + 1); rows];
    for (i, &t) in ts.iter().enumerate() {
        let p = &pts[i];
        if p.n.len2() == 0.0 || p.e.len2() == 0.0 {
            return Err(MatchError::new("matchDegenerateEdge", "the reference surface is degenerate along the edge (a pole or a collapsed side)", "Pick another reference edge."));
        }
        tk[0].push(p.q);
        if rows < 2 {
            continue;
        }
        let w = w_at(p) * sign;
        let t1_old = v.cross_derivative(&ders, 1, t);
        let len = t1_old.len();
        if !(len > 1e-9) {
            return Err(MatchError::new("matchDegenerateEdge", "the target's first rows collapse onto the edge", "Rebuild the target surface so its rows are spread out."));
        }
        let (t1, d) = match spec.mode {
            TangentMode::KeepParam => {
                let alpha = t1_old.dot(p.e);
                let beta2 = len * len - alpha * alpha;
                if beta2 < (0.05 * len).powi(2) {
                    return Err(MatchError::new("matchDegenerateEdge", "the target's rows run along the edge instead of across it", "Rebuild the target surface, or use the project tangent mode."));
                }
                let t1 = p.e * alpha + w * beta2.sqrt();
                let d = to_uv(p.su, p.sv, t1).ok_or_else(|| MatchError::new("matchDegenerateEdge", "the reference surface is degenerate along the edge", "Pick another reference edge."))?;
                (t1, d)
            }
            TangentMode::Project => {
                let au = p.su.dot(w).abs() / p.su.len().max(1e-300);
                let av = p.sv.dot(w).abs() / p.sv.len().max(1e-300);
                let (dir, sx) = if au >= av { (Vec2::new(1.0, 0.0), p.su) } else { (Vec2::new(0.0, 1.0), p.sv) };
                let s = if sx.dot(w) >= 0.0 { 1.0 } else { -1.0 };
                let lam = s * len / sx.len().max(1e-300);
                (sx * lam, Vec2::new(dir.x * lam, dir.y * lam))
            }
        };
        tk[1].push(t1);
        let h = h_fd(t1);
        for k in 2..rows {
            tk[k].push(r.dir_derivative(p.uv, d, k, h));
        }
    }
    // rows in order
    let old = v.clone();
    for k in 0..rows {
        let nk = ders[k][k];
        if nk.abs() < 1e-300 {
            return Err(MatchError::new("matchNeedsMoreFreedom", "the cross degree is below the level", ""));
        }
        let x: Vec<Vec3> = (0..=m)
            .map(|i| {
                let mut lower = Vec3::ZERO;
                for rr in 0..k {
                    lower = lower + v.row(rr, ts[i]) * ders[k][rr];
                }
                (tk[k][i] - lower) * (1.0 / nk)
            })
            .collect();
        let ctrl = fit_row(&v, &ts, &x).ok_or_else(|| MatchError::new("matchFailed", "the row fit is singular", "Rebuild the target surface."))?;
        for a in 0..v.na {
            v.g[a * v.nc + k] = ctrl[a];
        }
    }
    // extra rows follow the last matched row, fading out
    if scope > rows && rows > 0 {
        let last = rows - 1;
        for a in 0..v.na {
            let delta = v.g[a * v.nc + last] - old.g[a * v.nc + last];
            for rr in rows..scope {
                let w = (scope - rr) as f64 / (scope - last) as f64;
                v.g[a * v.nc + rr] = old.g[a * v.nc + rr] + delta * w;
            }
        }
    }
    Ok(Built { surface: v.write(bs), rows, reversed })
}

// ------------------------------------------------------------------ the check

/// The moved face and the reference face in one body, sharing the reference edge; returns the body and that edge.
fn probe(target_body: &Body, tf: FaceId, te: EdgeId, reversed: bool, r: &Reference) -> Result<(Body, EdgeId), MatchError> {
    let mut pb = crate::surfacing::sheet::sheet(r.body, &[r.face]);
    let rface = pb.face_ids().next().ok_or_else(|| MatchError::new("matchFailed", "the probe lost the reference face", ""))?;
    let red = r.body.edge(r.body.coedge(r.coedge).edge);
    let re = pb
        .face_edges(rface)
        .into_iter()
        .find(|&e| {
            let x = pb.edge(e);
            x.t0 == red.t0 && x.t1 == red.t1 && x.curve == red.curve
        })
        .ok_or_else(|| MatchError::new("matchFailed", "the probe lost the reference edge", ""))?;
    let rc = pb.edge_coedges(re)[0];
    let ref_rev = pb.coedge(rc).rev;
    let tmid = {
        let ed = pb.edge(re);
        0.5 * (ed.t0 + ed.t1)
    };
    // the continuity analysis steps into each face along n x T' (T' = T on a reversed coedge, else -T): orient the
    // probe's faces so that this conormal points into the face (a sheet has no inside; only the probe changes)
    if inward(&pb, rface, rc, tmid, r.length) == Some(false) {
        pb.face_mut(rface).sense = !pb.face(rface).sense;
    }
    let tface = target_body.face(tf);
    let shell = pb.shell_ids().next().unwrap();
    let nf = pb.add_face(shell, tface.surface.clone(), tface.sense, tface.name.clone());
    let mut vmap = std::collections::HashMap::new();
    let mut emap = std::collections::HashMap::new();
    let mut tc = None;
    for &l in &tface.loops {
        if !target_body.lp(l).alive {
            continue;
        }
        let nl = pb.add_loop(nf);
        let cs: Vec<CoedgeId> = target_body.lp(l).coedges.iter().copied().filter(|&c| target_body.coedge(c).alive).collect();
        for c in cs {
            let co = target_body.coedge(c);
            if co.edge == te {
                // a manifold edge: the two coedges run opposite ways
                tc = Some(pb.add_coedge(nl, re, !ref_rev, None));
                continue;
            }
            let ed = target_body.edge(co.edge);
            let mut vx = |pb: &mut Body, x: ck_topo::body::VertexId| -> ck_topo::body::VertexId { *vmap.entry(x).or_insert_with(|| pb.add_vertex(target_body.vertex(x).p)) };
            let (v0, v1) = (vx(&mut pb, ed.v0), vx(&mut pb, ed.v1));
            let ne = *emap.entry(co.edge).or_insert_with(|| pb.add_edge(ed.curve.clone(), ed.t0, ed.t1, v0, v1));
            pb.add_coedge(nl, ne, co.rev, None);
        }
    }
    let _ = reversed;
    let tc = tc.ok_or_else(|| MatchError::new("matchFailed", "the probe lost the target edge", ""))?;
    if inward(&pb, nf, tc, tmid, r.length) == Some(false) {
        pb.face_mut(nf).sense = !pb.face(nf).sense;
    }
    // with both conormals inward the outward normals must agree: else the target folds back over the reference
    let normal = |f: FaceId, c: CoedgeId| {
        let uv = pb.coedge_uv(c, tmid, None);
        pb.face(f).surface.normal(uv.x, uv.y) * if pb.face(f).sense { 1.0 } else { -1.0 }
    };
    if normal(nf, tc).dot(normal(rface, rc)) <= 0.0 {
        return Err(MatchError::new(
            "matchFailed",
            "the moved surface folds back over the reference surface",
            "Move the target so it continues away from the reference, or use the project tangent mode.",
        ));
    }
    Ok((pb, re))
}

/// Does the continuity analysis's conormal of coedge `c` (n x T', see `continuity`) point into face `f` at edge
/// parameter `t`? None when the face's loops cannot tell (both or neither side inside).
fn inward(b: &Body, f: FaceId, c: CoedgeId, t: f64, len: f64) -> Option<bool> {
    let face = b.face(f);
    let ed = b.edge(b.coedge(c).edge);
    let uv = b.coedge_uv(c, t, None);
    let d = face.surface.derivs2(uv.x, uv.y);
    let n = face.surface.normal(uv.x, uv.y) * if face.sense { 1.0 } else { -1.0 };
    let tg = ed.curve.tangent(t).try_normalize()?;
    let tp = if b.coedge(c).rev { tg } else { -tg };
    let m = n.cross(tp).try_normalize()?;
    let loops = crate::boolean::classify::face_loops_uv(b, f);
    let step = 1e-3 * len.max(1e-6);
    let side = |s: f64| -> Option<bool> {
        let duv = to_uv(d.du, d.dv, m * (s * step))?;
        Some(crate::boolean::classify::in_loops(&face.surface, uv + duv, &loops))
    };
    match (side(1.0)?, side(-1.0)?) {
        (true, false) => Some(true),
        (false, true) => Some(false),
        _ => None,
    }
}

/// Measure the continuity of the moved face against the reference with the `continuity` analysis.
fn measure(target_body: &Body, tf: FaceId, te: EdgeId, side: Side, reversed: bool, r: &Reference, tol: &[f64; 4]) -> Result<Measured, MatchError> {
    let (pb, re) = probe(target_body, tf, te, reversed, r)?;
    let set = continuity::Settings { tol: *tol, n: 48, required: 3 };
    let rep = continuity::judge_edge(&pb, re, &set);
    if rep.samples.is_empty() {
        return Err(MatchError::new("matchFailed", "the continuity check could not sample the edge", ""));
    }
    let mut m = Measured { samples: rep.samples.len(), ..Default::default() };
    let mut rate_ok = true;
    let mut rate = 0.0f64;
    let last = rep.samples.len() - 1;
    for (i, s) in rep.samples.iter().enumerate() {
        m.gap = m.gap.max(s.gap);
        m.angle = m.angle.max(s.angle);
        m.curvature = m.curvature.max(s.g2);
        if s.rate_ok {
            rate = rate.max(s.g3);
            m.rate_samples += 1;
        } else if i != 0 && i != last {
            // the rate steps across the edge from the sample: at the very ends it may run off a face's corner
            rate_ok = false;
        }
    }
    if let continuity::Kind::Judged { max, .. } = &rep.kind {
        if let Some(x) = max[0] {
            m.gap = m.gap.max(x);
        }
        if let Some(x) = max[1] {
            m.angle = m.angle.max(x);
        }
        if let Some(x) = max[2] {
            m.curvature = m.curvature.max(x);
        }
        if let Some(x) = max[3] {
            rate = rate.max(x);
        }
    }
    m.rate = rate_ok.then_some(rate);
    // the moved boundary itself against the reference edge
    if let Surface::BSpline(bs) = &target_body.face(tf).surface {
        let ((u0, u1), (v0, v1)) = bs.domain();
        let red = r.body.edge(r.body.coedge(r.coedge).edge);
        for i in 0..=48 {
            let f = i as f64 / 48.0;
            let p = match side {
                Side::U0 => bs.eval(u0, v0 + (v1 - v0) * f),
                Side::U1 => bs.eval(u1, v0 + (v1 - v0) * f),
                Side::V0 => bs.eval(u0 + (u1 - u0) * f, v0),
                Side::V1 => bs.eval(u0 + (u1 - u0) * f, v1),
            };
            let (t, q) = red.curve.closest_point(p);
            let q = if t < red.t0 { red.curve.eval(red.t0) } else if t > red.t1 { red.curve.eval(red.t1) } else { q };
            m.gap = m.gap.max(p.dist(q));
        }
    }
    m.reached = reached(&m, tol);
    Ok(m)
}

fn reached(m: &Measured, tol: &[f64; 4]) -> Option<u8> {
    if !(m.gap <= tol[0]) {
        return None;
    }
    if !(m.angle <= tol[1]) {
        return Some(0);
    }
    if !(m.curvature <= tol[2]) {
        return Some(1);
    }
    match m.rate {
        Some(x) if x <= tol[3] => Some(3),
        _ => Some(2),
    }
}

// ------------------------------------------------------------------ attempts

struct Attempt {
    body: Body,
    measured: Measured,
    rows: usize,
    scope: usize,
    reversed: bool,
}

/// Build the match on `bs` (the target face's net, possibly a re-fitted candidate) and measure it.
fn attempt(t: Pick, bs: &BSplineSurface, side: Side, r: &Reference, spec: &Spec, tol: f64) -> Result<Attempt, MatchError> {
    let v = View::new(bs, side);
    let want = spec.level as usize + 1;
    // the far row never moves; rows past the cross degree have no say in the edge derivatives
    let rows = want.min(v.pc + 1).min(v.nc - 1);
    let scope = spec.scope.unwrap_or(want).max(rows).min(v.nc - 1);
    let built = construct(bs, side, r, spec, rows, scope)?;
    let mut body = t.body.clone();
    let mut before = t.body.clone();
    before.face_mut(t.face).surface = Surface::BSpline(Box::new(bs.clone()));
    crate::surfacing::rebuild::replace::replace_face(&mut body, t.face, Surface::BSpline(Box::new(built.surface)));
    crate::surfacing::rebuild::replace::lift_free_edges(&mut body, &[t.face], &before, tol);
    // the edited face must stay as valid as it was
    let issues = |b: &Body| ck_topo::check::check(b, 1e-4).into_iter().filter(|i| !matches!(i, ck_topo::check::Issue::OpenEdge(_))).count();
    if issues(&body) > issues(t.body) {
        return Err(MatchError::new("matchFailed", "the moved face no longer fits its edges", "Ask for a lower continuity, or rebuild the target with more spans."));
    }
    let measured = measure(&body, t.face, t.edge, side, built.reversed, r, &spec.tol)?;
    Ok(Attempt { body, measured, rows: built.rows, scope, reversed: built.reversed })
}

fn passes(m: &Measured, level: u8) -> bool {
    m.reached.map_or(false, |r| r >= level)
}

fn level_name(l: u8) -> String {
    format!("G{l}")
}

/// Match `target`'s edge to `reference`'s edge (see the module doc). `tol` is the model tolerance (edge lifting).
pub fn match_surface(target: Pick, reference: Pick, spec: &Spec, tol: f64) -> Result<Matched, MatchError> {
    if spec.level > 3 {
        return Err(MatchError::new("invalidValue", "continuity is G0, G1, G2 or G3", ""));
    }
    if target.face == reference.face && std::ptr::eq(target.body, reference.body) {
        return Err(MatchError::new("invalidValue", "the target and the reference are the same face", "Pick a face of another surface as the reference."));
    }
    let tb = target.body;
    let face = tb.face(target.face);
    let bs = match &face.surface {
        Surface::BSpline(bs) if !bs.is_rational() => (**bs).clone(),
        Surface::BSpline(_) => {
            return Err(MatchError::new(
                "matchTargetNotSpline",
                "the target is a rational control-point surface; only polynomial nets are matched",
                "Rebuild the face with freeform (degreeU/V, spansU/V) first.",
            ))
        }
        other => {
            return Err(MatchError::new(
                "matchTargetNotSpline",
                format!("the target face is a {} surface, not a control-point net", other.kind()),
                "Rebuild the face with freeform (degreeU/V, spansU/V) first.",
            ))
        }
    };
    // every edge of the target face must be free: a shared edge would be left behind by the moved surface
    for e in tb.face_edges(target.face) {
        if tb.edge_coedges(e).len() != 1 {
            return Err(MatchError::new(
                "matchTargetShared",
                "the target face shares an edge with another face (a knitted or solid face); only a free sheet face can be moved",
                "Match the surface before knitting it, or pick a face of a separate surface body.",
            ));
        }
    }
    let size = bs.ctrl.iter().fold(0.0f64, |m, p| m.max(p.x.abs()).max(p.y.abs()).max(p.z.abs()));
    let side = find_side(tb, target.face, target.edge, &bs, size)?;
    let r = Reference::new(reference)?;
    if spec.level >= 1 {
        if let Some((at, ang)) = reference_corner(&r, spec.level) {
            let mut e = MatchError::new(
                "matchReferenceCorner",
                format!("the reference has a corner of {ang:.1} deg along the edge: no single tangent plane to meet there"),
                "Split the reference edge at the corner and match each part, or ask for G0.",
            );
            e.at = Some((at, ang));
            return Err(e);
        }
    }
    let v = View::new(&bs, side);
    if let Some(s) = spec.scope {
        let want = spec.level as usize + 1;
        if s < want {
            return Err(MatchError::new(
                "invalidValue",
                format!("{} moves {want} rows from the edge; scope {s} is fewer", level_name(spec.level)),
                format!("Use scope {want} or more, or leave scope out."),
            ));
        }
        if s > v.nc - 1 {
            return Err(MatchError::new(
                "invalidValue",
                format!("scope {s} would move the row on the far side of the net; at most {} rows can move", v.nc - 1),
                format!("Use scope {} or less.", v.nc - 1),
            ));
        }
    }
    let have = freedom(&bs);
    let first = match attempt(target, &bs, side, &r, spec, tol) {
        Ok(a) if passes(&a.measured, spec.level) => {
            return Ok(Matched { body: a.body, measured: a.measured, side, reversed: a.reversed, rows: a.rows, scope: a.scope, net: have, size: (bs.nu, bs.nv) });
        }
        Err(e) if e.code != "matchFailed" && e.code != "matchNeedsMoreFreedom" => return Err(e),
        other => other,
    };
    let measured = first.as_ref().ok().map(|a| a.measured.clone());
    // find the smallest net (as freeform would rebuild it) that reaches the level, and say so
    let needed = search_freedom(target, &bs, side, &r, spec, tol);
    let reached = measured.as_ref().and_then(|m| m.reached);
    let reached_s = reached.map_or("none".to_string(), level_name);
    let mut e = match needed {
        Some(n) => {
            let (du, dv) = n.degree;
            let (su, sv) = n.spans;
            MatchError::new(
                "matchNeedsMoreFreedom",
                format!(
                    "{} is not reached with degree {}x{} and {}x{} spans (reached {reached_s}); a net of degree {du}x{dv} with {su}x{sv} spans reaches it",
                    level_name(spec.level),
                    have.degree.0,
                    have.degree.1,
                    have.spans.0,
                    have.spans.1
                ),
                match reached {
                    Some(l) => format!("Rebuild the target with freeform degreeU {du}, degreeV {dv}, spansU {su}, spansV {sv}, or ask for {}.", level_name(l)),
                    None => format!("Rebuild the target with freeform degreeU {du}, degreeV {dv}, spansU {su}, spansV {sv}."),
                },
            )
        }
        None => MatchError::new(
            "matchNotReached",
            format!("{} is not reached (reached {reached_s}), and no rebuilt net up to 50 spans reaches it", level_name(spec.level)),
            "Ask for a lower continuity, or bring the surfaces closer together first.",
        ),
    };
    if let Err(fe) = &first {
        if e.code == "matchNotReached" {
            e.detail = format!("{}; the attempt failed: {}", e.detail, fe.detail);
        }
    }
    e.have = Some(have);
    e.needed = needed;
    e.measured = measured;
    Err(e)
}

/// Re-fit the target (as freeform would) with more freedom across and then along the edge, and return the first
/// net that reaches the level, measured.
fn search_freedom(t: Pick, bs: &BSplineSurface, side: Side, r: &Reference, spec: &Spec, tol: f64) -> Option<Freedom> {
    let have = freedom(bs);
    let level = spec.level as usize;
    let cross_u = side.cross_is_u();
    let (dc, sc, da, sa) = if cross_u {
        (have.degree.0, have.spans.0, have.degree.1, have.spans.1)
    } else {
        (have.degree.1, have.spans.1, have.degree.0, have.spans.0)
    };
    let dc2 = dc.max(level).max(1);
    // the far row stays: level + 2 rows across
    let sc2 = sc.max((level + 2).saturating_sub(dc2)).max(1);
    let mut along: Vec<usize> = vec![sa, sa + 1, sa + 2, sa + 3, 2 * sa, 3 * sa, 4 * sa, 6 * sa, 8 * sa, 12 * sa, 16 * sa];
    along.retain(|&s| s <= 50);
    along.sort_unstable();
    along.dedup();
    let ((u0, u1), (v0, v1)) = bs.domain();
    let orig = Surface::BSpline(Box::new(bs.clone()));
    // along the edge: the degree as it is first, then cubic (a quadratic row cannot follow a cubic edge)
    let mut cands = vec![];
    for da2 in [da, da.max(3)] {
        for &sa2 in &along {
            if !cands.contains(&(da2, sa2)) {
                cands.push((da2, sa2));
            }
        }
    }
    for (da2, sa2) in cands {
        if (dc2, sc2, da2, sa2) == (dc, sc, da, sa) {
            continue;
        }
        let (du, dv, su, sv) = if cross_u { (dc2, da2, sc2, sa2) } else { (da2, dc2, sa2, sc2) };
        let Ok(cand) = crate::surfacing::rebuild::net::fit_surface(&orig, (u0, u1), (v0, v1), du, dv, su, sv) else { continue };
        // the candidate's parameter runs 0..spans; the face's edges stay where they are
        let mut body = t.body.clone();
        crate::surfacing::rebuild::replace::replace_face(&mut body, t.face, Surface::BSpline(Box::new(cand.clone())));
        let p = Pick { body: &body, face: t.face, edge: t.edge };
        let spec2 = Spec { scope: None, ..spec.clone() };
        if let Ok(a) = attempt(p, &cand, side, r, &spec2, tol) {
            if passes(&a.measured, spec.level) {
                return Some(Freedom { degree: (du, dv), spans: (su, sv) });
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn view_round_trip_every_side() {
        let bs = crate::surfacing::rebuild::net::fit_surface(&Surface::plane(Vec3::ZERO, Vec3::Z), (0.0, 10.0), (0.0, 20.0), 3, 2, 2, 3).unwrap();
        for side in [Side::U0, Side::U1, Side::V0, Side::V1] {
            let v = View::new(&bs, side);
            assert_eq!(v.write(&bs).ctrl, bs.ctrl);
            // row 0 is the matched side, and the cross derivative points into the net
            let (a0, a1) = v.along_domain();
            let mid = 0.5 * (a0 + a1);
            let ders = v.cross_ders(1);
            let p = v.row(0, mid);
            let d = v.cross_derivative(&ders, 1, mid);
            let centre = bs.eval(1.0, 1.5);
            assert!((centre - p).dot(d) > 0.0, "{side:?}");
        }
    }

    #[test]
    fn arc_length_of_a_parabola() {
        // x = t^2 on [0, 2]: length 4
        assert!((arc_length(|x| Vec3::new(x * x, 0.0, 0.0), 0.0, 2.0, 400) - 4.0).abs() < 1e-9);
    }
}
