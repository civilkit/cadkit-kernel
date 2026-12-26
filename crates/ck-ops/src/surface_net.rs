//! Control nets: the `surfaceNet` query (the net of any face) and the stateless `netCurvature` query (exact curvature
//! of a bare net on a grid).
//!
//! `surfaceNet {face, fit?, tol?}` finds the face on the solid, then on each surface body (the lookup of the surface
//! analysis queries), and answers the B-spline net of its surface over the face's uv window:
//! - a B-spline face: its stored net, exactly; cut to the face's window by knot insertion when the face covers only
//!   part of its surface (`cut: true`; still exact);
//! - plane, cylinder, cone, sphere, torus, and a revolution or extrusion of a line, circle, ellipse or spline profile:
//!   the exact rational form over the window ([`ck_geom::convert::surface_to_nurbs`]), `reparametrised: true` where
//!   an angle direction is a rational arc (its interior parameters are not the angle; [`ck_geom::convert::arc_param`]
//!   maps them exactly, and `loops` are given in the net's parameters);
//! - screw, offset, procedural sweep and blend faces and revolutions / extrusions of other profiles: refused
//!   `surfaceNetNotExact` unless `fit: true`, which answers the fitted net with `exact: false` and its measured
//!   deviation.
//!
//! Strictness: before it is returned, the net is evaluated against the face's own surface evaluator on a 9 x 9 grid
//! over the window, at the face's boundary (dense samples of every edge, and the extremes of the window), on a 9 x 9
//! grid over the net's own domain mapped back to the face's parameters, and for the five closed-form kinds by the
//! closed-form distance of the net's points to the surface. Above the tolerance (`tol`, default 1e-6 mm; for a fit
//! 1e-6 of the window's size when larger) the query refuses `surfaceNetMismatch` with the deviation and where, and
//! returns no points. The window must also hold the whole face: the face's mesh vertices, projected onto the surface and shifted
//! by periods, is checked against it apart from how it was found ([`face_outside_window`]); `exact: true` means the
//! net reproduces the face's surface over the window and the window holds the face.
//!
//! Flags: `periodic` (the face's surface repeats in u / v), `closed` (the net's first and last lines in a clamped
//! direction are one curve), `seam` (where a closed periodic direction joins), `poles` (boundary lines that collapse
//! to a point) and `ties` (control points that are one point; [`ck_geom::net_ties`]). A face that wraps more than
//! once round a periodic surface, or a B-spline face whose knots are not clamped, is refused `surfaceNetPeriodic`.

use crate::boolean::classify::face_loops_uv;
use ck_core::linalg::{Vec3, EPS_LINEAR};
use ck_geom::Vec2;
use ck_geom::convert::{arc_angle, arc_param, surface_to_nurbs};
use ck_geom::curve::Curve;
use ck_geom::net_curvature::{self, NetRefusal, SampleValue};
use ck_geom::net_ties;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::pcurve::unwrap_near;
use ck_geom::surface::Surface;
use ck_json::{Json, Obj};
use ck_topo::body::{Body, FaceId};

pub const SURFACE_NET_NOT_EXACT: &str = "surfaceNetNotExact";
pub const SURFACE_NET_PERIODIC: &str = "surfaceNetPeriodic";
pub const SURFACE_NET_MISMATCH: &str = "surfaceNetMismatch";
pub const SURFACE_NET_UNBOUNDED: &str = "surfaceNetUnbounded";
pub const SURFACE_NET_FAILED: &str = "surfaceNetFailed";

/// A refused query: the code, what happened (developer / agent text), the hint, and extra fields (numbers, where).
#[derive(Debug, Clone)]
pub struct Refusal {
    pub code: &'static str,
    pub detail: String,
    pub hint: String,
    pub extra: Vec<(String, Json)>,
}

impl Refusal {
    pub(crate) fn new(code: &'static str, detail: impl Into<String>, hint: impl Into<String>) -> Refusal {
        Refusal { code, detail: detail.into(), hint: hint.into(), extra: vec![] }
    }

    pub(crate) fn with(mut self, k: &str, v: impl Into<Json>) -> Refusal {
        self.extra.push((k.to_string(), v.into()));
        self
    }

    /// `{error, detail, hint, ..extra}` (the engine adds the registry's `cause` / `action`).
    pub fn json(&self) -> Json {
        let mut o = Obj::new().put("error", self.code).put("detail", self.detail.as_str()).put("hint", self.hint.as_str());
        for (k, v) in &self.extra {
            o = o.put(k, v.clone());
        }
        o.build()
    }
}

impl From<NetRefusal> for Refusal {
    fn from(r: NetRefusal) -> Refusal {
        Refusal::new(r.code, r.detail, r.hint)
    }
}

fn arr3(v: Vec3) -> Json {
    if !(v.x.is_finite() && v.y.is_finite() && v.z.is_finite()) {
        return Json::Null;
    }
    Json::Arr(vec![Json::Num(v.x), Json::Num(v.y), Json::Num(v.z)])
}

fn pair(a: f64, b: f64) -> Json {
    Json::Arr(vec![Json::Num(a), Json::Num(b)])
}

fn nums(v: &[f64]) -> Json {
    Json::Arr(v.iter().map(|&x| Json::Num(x)).collect())
}

// ------------------------------------------------------------------------------------------------ parameter maps

/// How a face parameter maps to the net's parameter in one direction.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Axis {
    /// The same parameter.
    Same,
    /// A rational arc over the angle range `[t0, t1]` ([`arc_param`]).
    Arc(f64, f64),
}

impl Axis {
    fn to_net(self, x: f64) -> f64 {
        match self {
            Axis::Same => x,
            Axis::Arc(a, b) => arc_param(a, b, x),
        }
    }
    fn to_face(self, t: f64) -> f64 {
        match self {
            Axis::Same => t,
            Axis::Arc(a, b) => arc_angle(a, b, t),
        }
    }
}

/// How the net of a surface over `(ur, vr)` is made: `Ok(axes)` exact, `Err(axes)` a fit; the axes map the face's
/// parameters onto the net's.
fn axes_of(s: &Surface, ur: (f64, f64), vr: (f64, f64)) -> Result<[Axis; 2], [Axis; 2]> {
    let profile_axis = |c: &Curve, r: (f64, f64)| match c {
        Curve::Line { .. } | Curve::BSpline(_) => Some(Axis::Same),
        Curve::Circle { .. } | Curve::Ellipse { .. } => Some(Axis::Arc(r.0, r.1)),
        _ => None,
    };
    let same = [Axis::Same, Axis::Same];
    match s {
        Surface::Plane { .. } | Surface::BSpline(_) => Ok(same),
        Surface::Cylinder { .. } | Surface::Cone { .. } => Ok([Axis::Arc(ur.0, ur.1), Axis::Same]),
        Surface::Sphere { .. } | Surface::Torus { .. } => Ok([Axis::Arc(ur.0, ur.1), Axis::Arc(vr.0, vr.1)]),
        Surface::Revolution { profile, .. } => profile_axis(profile, vr).map(|a| [Axis::Arc(ur.0, ur.1), a]).ok_or(same),
        Surface::Extrusion { profile, .. } => profile_axis(profile, ur).map(|a| [a, Axis::Same]).ok_or(same),
        Surface::Offset { .. } => {
            // the offset of a plane, cylinder, sphere or torus converts to the same family (same angle arcs)
            let mut base = s;
            while let Surface::Offset { base: b, .. } = base {
                base = b;
            }
            Err(match base {
                Surface::Cylinder { .. } => [Axis::Arc(ur.0, ur.1), Axis::Same],
                Surface::Sphere { .. } | Surface::Torus { .. } => [Axis::Arc(ur.0, ur.1), Axis::Arc(vr.0, vr.1)],
                _ => same,
            })
        }
        Surface::Screw { .. } | Surface::Sweep(_) | Surface::Blend(_) => Err(same),
    }
}

// ------------------------------------------------------------------------------------------------ the face's window

/// The face's uv window, which directions it spans a whole period of, its boundary polygons and dense boundary samples
/// (all in the face's parameters, shifted into the window).
struct Window {
    u: (f64, f64),
    v: (f64, f64),
    full: [bool; 2],
    polys: Vec<Vec<Vec2>>,
    boundary: Vec<Vec2>,
}

fn coord(p: Vec2, d: usize) -> f64 {
    if d == 0 {
        p.x
    } else {
        p.y
    }
}

/// Golden-section search for the largest `f` on `[a, b]`; the argument.
fn golden_max(f: &dyn Fn(f64) -> f64, mut a: f64, mut b: f64, iters: usize) -> f64 {
    let g = 0.5 * (5f64.sqrt() - 1.0);
    let (mut c, mut d) = (b - g * (b - a), a + g * (b - a));
    let (mut fc, mut fd) = (f(c), f(d));
    for _ in 0..iters {
        if fc >= fd {
            b = d;
            d = c;
            fd = fc;
            c = b - g * (b - a);
            fc = f(c);
        } else {
            a = c;
            c = d;
            fc = fd;
            d = a + g * (b - a);
            fd = f(d);
        }
    }
    0.5 * (a + b)
}

/// Points of the face itself, independent of its pcurves and of the window: the vertices of the face's tessellation,
/// each projected onto the face's surface (`p` on the surface, `uv` its parameters), the triangle sides between
/// projected vertices, and how many vertices could not be put on the surface. (Not the middles of the triangles: near
/// a boundary that bends within the surface, the foot of a chord's middle can lie a hair outside the face.)
struct FacePoints {
    verts: Vec<(Vec3, Vec2)>,
    sides: Vec<(usize, usize)>,
    unplaced: usize,
}

fn face_points(b: &Body, f: FaceId) -> Option<FacePoints> {
    let s = &b.face(f).surface;
    let t = ck_tess::mesh::tessellate_memo(b);
    let fm = t.faces.iter().flatten().find(|m| m.face == Some(f))?;
    if fm.pts.is_empty() || fm.tris.is_empty() {
        return None;
    }
    let on = |q: Vec3| -> (Vec3, Vec2) {
        let (u, v) = s.closest_param(q);
        (s.eval(u, v), Vec2::new(u, v))
    };
    let mut idx = vec![usize::MAX; fm.pts.len()];
    let (mut verts, mut unplaced) = (vec![], 0);
    // (a periodic surface keeps every vertex: the sides between them choose its window's part of a period; otherwise
    // some 400 spread over the face are enough for the containment check, and a free-form projection costs)
    let periodic = s.periods().0.is_some() || s.periods().1.is_some();
    let step = if periodic { 1 } else { (fm.pts.len() / 400).max(1) };
    for (k, &q) in fm.pts.iter().enumerate().step_by(step) {
        let (p, uv) = on(q);
        if p.dist(q) <= 1e-6 * (1.0 + q.len()) {
            idx[k] = verts.len();
            verts.push((p, uv));
        } else {
            unplaced += 1;
        }
    }
    let mut sides = vec![];
    for t in &fm.tris {
        let [a, c, d] = t.map(|k| k as usize);
        for (x, y) in [(a, c), (c, d), (d, a)] {
            if idx[x] != usize::MAX && idx[y] != usize::MAX {
                sides.push((idx[x], idx[y]));
            }
        }
    }
    Some(FacePoints { verts, sides, unplaced })
}

/// The face's points that the net over the window `(u, v)` does not reach: the largest distance from a face point
/// (a vertex of the face's tessellation, projected onto the surface) to the surface at that point's parameters shifted
/// by whole periods and clamped into the window, and where. The window's extent is taken from the face's edges, not
/// from these points (they only choose which part of a period it covers), so a window that leaves part of the face out
/// shows here. `None`: every point is within `tol`.
pub fn face_outside_window(b: &Body, f: FaceId, u: (f64, f64), v: (f64, f64), tol: f64) -> Result<Option<(f64, Vec3)>, String> {
    let fp = face_points(b, f).ok_or_else(|| "the face has no mesh to check the window against".to_string())?;
    let s = &b.face(f).surface;
    let (pu, pv) = s.periods();
    if fp.unplaced > 0 && (pu.is_some() || pv.is_some()) {
        return Err(format!("{} vertices of the face's mesh are not on its surface, so the window cannot be checked", fp.unplaced));
    }
    let into = |x: f64, (a, z): (f64, f64), per: Option<f64>| -> f64 {
        let x = match per {
            // the period copy nearest the window (inside it when there is one)
            Some(q) => {
                let m = unwrap_near(x, 0.5 * (a + z), q);
                [m - q, m, m + q].into_iter().min_by(|&p, &r| ((a - p).max(p - z).max(0.0)).total_cmp(&(a - r).max(r - z).max(0.0))).unwrap()
            }
            None => x,
        };
        x.clamp(a, z)
    };
    let mut worst: Option<(f64, Vec3)> = None;
    for &(p, uv) in &fp.verts {
        let d = s.eval(into(uv.x, u, pu), into(uv.y, v, pv)).dist(p);
        if !(d <= tol) && worst.is_none_or(|(w, _)| d > w || !d.is_finite()) {
            worst = Some((if d.is_finite() { d } else { f64::INFINITY }, p));
        }
    }
    Ok(worst)
}

fn window(b: &Body, f: FaceId) -> Result<Window, Refusal> {
    let face = b.face(f);
    let s = &face.surface;
    let (pu, pv) = s.periods();
    let per = [pu, pv];
    let ((du0, du1), (dv0, dv1)) = s.domain();
    let polys: Vec<Vec<Vec2>> = face_loops_uv(b, f).into_iter().filter(|p| !p.is_empty()).collect();
    if polys.is_empty() {
        // no bounding loop (a whole sphere or torus, a face given by its surface alone): the surface's domain
        if ![du0, du1, dv0, dv1].iter().all(|x| x.is_finite()) {
            return Err(Refusal::new(
                SURFACE_NET_UNBOUNDED,
                format!("the face has no boundary loop and its {} surface is unbounded, so it has no finite window", kind_name(s)),
                "pick a face that has edges round it",
            ));
        }
        return Ok(Window { u: (du0, du1), v: (dv0, dv1), full: [pu.is_some(), pv.is_some()], polys, boundary: vec![] });
    }
    let finite = |p: &Vec2| p.x.is_finite() && p.y.is_finite();
    // a point where the angle of a periodic direction means nothing (a sphere's or cone's pole)
    let pole = |p: &Vec2| finite(p) && s.is_pole(p.x, p.y);
    // dense samples of every edge, from its pcurve where it has one, as the pcurve gives them
    let mut loops: Vec<Vec<(ck_topo::body::CoedgeId, Vec<f64>, Vec<Vec2>)>> = vec![];
    for &l in &face.loops {
        let mut runs = vec![];
        for &ce in &b.lp(l).coedges {
            if !b.coedge(ce).alive {
                continue;
            }
            let (ta, tb) = b.coedge_params(ce);
            let n = if matches!(b.edge(b.coedge(ce).edge).curve, Curve::Line { .. }) { 8 } else { 64 };
            let ts: Vec<f64> = (0..=n).map(|k| ta + (tb - ta) * k as f64 / n as f64).collect();
            let pts: Vec<Vec2> = ts.iter().map(|&t| b.coedge_uv(ce, t, None)).collect();
            runs.push((ce, ts, pts));
        }
        if !runs.is_empty() {
            loops.push(runs);
        }
    }
    // a loop that winds more than once round a periodic direction (followed continuously; a loop through a pole is not
    // followed, as its angle jumps there): the face would cover parts of its surface twice
    for runs in &loops {
        if runs.iter().any(|r| r.2.iter().any(pole)) {
            continue;
        }
        let mut prev: Option<Vec2> = None;
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for p in runs.iter().flat_map(|r| r.2.iter()).filter(|p| finite(p)) {
            let p = match prev {
                Some(n) => Vec2::new(pu.map_or(p.x, |q| unwrap_near(p.x, n.x, q)), pv.map_or(p.y, |q| unwrap_near(p.y, n.y, q))),
                None => *p,
            };
            prev = Some(p);
            for d in 0..2 {
                lo[d] = lo[d].min(coord(p, d));
                hi[d] = hi[d].max(coord(p, d));
            }
        }
        for d in 0..2 {
            if let Some(q) = per[d] {
                if hi[d] - lo[d] > q * (1.0 + 1e-6) {
                    return Err(Refusal::new(
                        SURFACE_NET_PERIODIC,
                        format!("the face wraps {:.3} times round its {} surface in {}: one net would cover parts of it twice", (hi[d] - lo[d]) / q, kind_name(s), ["u", "v"][d]),
                        "split the face so each piece goes at most once round",
                    ));
                }
            }
        }
    }
    // the edges' own 3D points projected onto the surface, beside the pcurve samples (a fitted pcurve can stray from its
    // edge by more than the tolerance; the face's boundary is the edge)
    let edge_uv = |ce: ck_topo::body::CoedgeId, t: f64| -> Vec2 {
        let q = b.edge(b.coedge(ce).edge).curve.eval(t);
        let (u, v) = s.closest_param(q);
        if s.eval(u, v).dist(q) <= 1e-4 * (1.0 + q.len()) {
            Vec2::new(u, v)
        } else {
            Vec2::new(f64::NAN, f64::NAN)
        }
    };
    let projected: Vec<Vec<(ck_topo::body::CoedgeId, Vec<f64>, Vec<Vec2>)>> =
        loops.iter().map(|runs| runs.iter().map(|(ce, ts, _)| (*ce, ts.clone(), ts.iter().map(|&t| edge_uv(*ce, t)).collect())).collect()).collect();
    // the face's own points (its mesh, projected onto the surface): which part of a period the face covers is read
    // from them and the edge samples, not from following the loops (a loop through a pole has no angle there)
    let fp = face_points(b, f).ok_or_else(|| Refusal::new(SURFACE_NET_FAILED, "the face could not be meshed, so the part of its surface it covers cannot be found", "repair the part, or pick another face"))?;
    let mut start = [None::<f64>; 2];
    let mut full = [false; 2];
    for d in 0..2 {
        let Some(q) = per[d] else { continue };
        let modp = |x: f64| x.rem_euclid(q);
        let mut vals: Vec<f64> = vec![];
        let mut links: Vec<(f64, f64)> = vec![];
        for runs in loops.iter().chain(projected.iter()) {
            for (_, _, pts) in runs {
                let ok: Vec<Option<f64>> = pts.iter().map(|p| (finite(p) && !pole(p)).then(|| coord(*p, d))).collect();
                vals.extend(ok.iter().flatten().map(|&x| modp(x)));
                links.extend(ok.windows(2).filter_map(|w| Some((w[0]?, w[1]?))));
            }
        }
        let vp: Vec<Option<f64>> = fp.verts.iter().map(|(_, uv)| (!pole(uv)).then(|| coord(*uv, d))).collect();
        vals.extend(vp.iter().flatten().map(|&x| modp(x)));
        links.extend(fp.sides.iter().filter_map(|&(a, c)| Some((vp[a]?, vp[c]?))));
        vals.retain(|x| x.is_finite());
        if vals.is_empty() {
            full[d] = true;
            continue;
        }
        vals.sort_by(f64::total_cmp);
        // the gaps between neighbouring values round the period, largest first; the face's window is the rest of the
        // period after the largest gap that no edge piece or mesh side crosses (none: the face goes all the way round)
        let mut gaps: Vec<(f64, f64)> = vals.windows(2).map(|w| (w[0], w[1])).collect();
        gaps.push((vals[vals.len() - 1], vals[0] + q));
        gaps.retain(|g| g.1 - g.0 > 1e-9 * q);
        gaps.sort_by(|a, c| (c.1 - c.0).total_cmp(&(a.1 - a.0)));
        // the arcs the links span (the shorter way round), merged: a link's ends are among the values, so a link that
        // crosses a gap spans all of it, and the gap is crossed exactly when its middle is inside a merged arc
        let mut arcs: Vec<(f64, f64)> = vec![];
        for &(x, y) in &links {
            let x0 = modp(x);
            let dy = unwrap_near(y, x, q) - x;
            let (a, z) = if dy >= 0.0 { (x0, x0 + dy) } else { (x0 + dy, x0) };
            if z > a {
                if a < 0.0 {
                    arcs.push((a + q, q));
                    arcs.push((0.0, z));
                } else if z > q {
                    arcs.push((a, q));
                    arcs.push((0.0, z - q));
                } else {
                    arcs.push((a, z));
                }
            }
        }
        arcs.sort_by(|x, y| x.0.total_cmp(&y.0));
        let mut merged: Vec<(f64, f64)> = vec![];
        for (a, z) in arcs {
            match merged.last_mut() {
                Some(m) if a <= m.1 => m.1 = m.1.max(z),
                _ => merged.push((a, z)),
            }
        }
        let crosses = |(g0, g1): (f64, f64)| {
            let m = modp(0.5 * (g0 + g1));
            let k = merged.partition_point(|x| x.0 < m);
            k > 0 && m < merged[k - 1].1
        };
        match gaps.into_iter().find(|&g| !crosses(g)) {
            Some((_, g1)) => start[d] = Some(g1),
            None => full[d] = true,
        }
    }
    // every point in one period copy: from the window's start (a face that goes all the way round starts at its
    // surface's seam, the domain's start)
    let base = [0, 1].map(|d| start[d].or(if full[d] { Some([du0, dv0][d]) } else { None }));
    let place = |p: Vec2| -> Vec2 {
        let c = |x: f64, d: usize| match (per[d], base[d]) {
            (Some(q), Some(b0)) => b0 - 1e-7 * q + (x - (b0 - 1e-7 * q)).rem_euclid(q),
            _ => x,
        };
        Vec2::new(c(p.x, 0), c(p.y, 1))
    };
    // the extremes of the window refined along the edge that reaches them (a polygon of chords falls short of a curved
    // boundary's extreme)
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    let add = |p: Vec2, lo: &mut [f64; 2], hi: &mut [f64; 2]| {
        for d in 0..2 {
            if per[d].is_some() && pole(&p) {
                continue;
            }
            lo[d] = lo[d].min(coord(p, d));
            hi[d] = hi[d].max(coord(p, d));
        }
    };
    // (the flag: samples of the 3D edge projected, else of the pcurve)
    let placed: Vec<(ck_topo::body::CoedgeId, &Vec<f64>, Vec<Vec2>, bool)> = [(&loops, false), (&projected, true)]
        .into_iter()
        .flat_map(|(ls, e3)| ls.iter().flatten().map(move |(ce, ts, pts)| (*ce, ts, pts.iter().map(|&p| if finite(&p) { place(p) } else { p }).collect(), e3)))
        .collect();
    for p in placed.iter().flat_map(|r| r.2.iter()).filter(|p| finite(p)) {
        add(*p, &mut lo, &mut hi);
    }
    let mut boundary = vec![];
    for (ce, ts, pts, e3) in &placed {
        let n = pts.len() - 1;
        for d in 0..2 {
            let ext = (hi[d] - lo[d]).max(1e-12);
            for sign in [1.0, -1.0] {
                let best = if sign > 0.0 { hi[d] } else { -lo[d] };
                for k in 0..=n {
                    if !finite(&pts[k]) || (per[d].is_some() && pole(&pts[k])) {
                        continue;
                    }
                    let val = sign * coord(pts[k], d);
                    let (pr, nx) = (if k == 0 { f64::NEG_INFINITY } else { sign * coord(pts[k - 1], d) }, if k == n { f64::NEG_INFINITY } else { sign * coord(pts[k + 1], d) });
                    // (a run level at its extreme, an iso line, needs no refining)
                    let peak = !(pr > val) && !(nx > val) && !(pr == val && nx == val);
                    if !peak || !(val >= best - 0.05 * ext) {
                        continue;
                    }
                    let (a, z) = (ts[k.saturating_sub(1)], ts[(k + 1).min(n)]);
                    let at = |t: f64| {
                        let p = if *e3 { edge_uv(*ce, t) } else { b.coedge_uv(*ce, t, None) };
                        Vec2::new(pu.map_or(p.x, |q| unwrap_near(p.x, pts[k].x, q)), pv.map_or(p.y, |q| unwrap_near(p.y, pts[k].y, q)))
                    };
                    // (the extreme's value is second order in the parameter: 40 steps leave 1e-8 of the bracket, 30 for
                    // the projected edge, whose every step is a projection)
                    let t = golden_max(&|t| sign * coord(at(t), d), a.min(z), a.max(z), if *e3 { 30 } else { 40 });
                    let p = at(t);
                    if finite(&p) {
                        boundary.push(p);
                    }
                }
            }
        }
        boundary.extend(pts.iter().copied().filter(|p| finite(p)));
    }
    for p in &boundary {
        add(*p, &mut lo, &mut hi);
    }
    let dom = [(du0, du1), (dv0, dv1)];
    for d in 0..2 {
        if let Some(q) = per[d] {
            if full[d] {
                lo[d] = base[d].unwrap();
                hi[d] = lo[d] + q;
            } else if hi[d] - lo[d] > q * (1.0 - 1e-7) {
                // (refined extremes that close the gap: the face goes round after all)
                full[d] = true;
                hi[d] = lo[d] + q;
            }
        } else if dom[d].0.is_finite() && dom[d].1.is_finite() {
            // the window stays inside a bounded domain (a spline's, a sphere's latitudes), and snaps to its ends (a pole
            // found by projection lies some 1e-8 short of it)
            let span = dom[d].1 - dom[d].0;
            lo[d] = lo[d].max(dom[d].0);
            hi[d] = hi[d].min(dom[d].1);
            if lo[d] - dom[d].0 <= 1e-6 * span {
                lo[d] = dom[d].0;
            }
            if dom[d].1 - hi[d] <= 1e-6 * span {
                hi[d] = dom[d].1;
            }
        }
    }
    if !(lo[0].is_finite() && hi[0].is_finite() && lo[1].is_finite() && hi[1].is_finite() && hi[0] > lo[0] && hi[1] > lo[1]) {
        return Err(Refusal::new(SURFACE_NET_FAILED, "the face's boundary gives no window of positive size in its surface's parameters", "pick another face, or repair the part"));
    }
    Ok(Window { u: (lo[0], hi[0]), v: (lo[1], hi[1]), full, polys, boundary })
}

/// The surface's kind for the reply (screws, sweeps and blends are `spline` on the face wire; named here).
fn kind_name(s: &Surface) -> &'static str {
    match s {
        Surface::Screw { .. } => "screw",
        Surface::Sweep(_) => "sweep",
        Surface::Blend(_) => "blend",
        _ => s.kind(),
    }
}

impl Window {
    /// `p` shifted by whole periods next to the window's middle.
    fn shift(&self, p: Vec2, per: [Option<f64>; 2]) -> Vec2 {
        let m = Vec2::new(0.5 * (self.u.0 + self.u.1), 0.5 * (self.v.0 + self.v.1));
        Vec2::new(per[0].map_or(p.x, |q| unwrap_near(p.x, m.x, q)), per[1].map_or(p.y, |q| unwrap_near(p.y, m.y, q)))
    }

    /// Does some boundary point lie strictly inside the window (off its sides in every direction that has sides)?
    fn trimmed(&self, per: [Option<f64>; 2]) -> bool {
        let sides: Vec<(usize, (f64, f64))> = [(0, self.u), (1, self.v)].into_iter().filter(|(d, _)| !self.full[*d]).collect();
        if sides.is_empty() {
            return false;
        }
        self.polys.iter().flatten().any(|&p| {
            let p = self.shift(p, per);
            sides.iter().all(|&(d, (a, b))| {
                let e = 1e-7 * (b - a) + 1e-12;
                let x = coord(p, d);
                x > a + e && x < b - e
            })
        })
    }
}

// ------------------------------------------------------------------------------------------------ the check

/// The largest distance found between net and face, where, and how many samples were compared; or the reason the
/// comparison could not be made.
struct Measured {
    max: f64,
    at: Vec3,
    uv: Vec2,
    samples: usize,
}

impl Measured {
    fn note(&mut self, d: f64, at: Vec3, uv: Vec2) {
        self.samples += 1;
        // (a deviation that is not a number is the worst there is)
        if !(d <= self.max) {
            self.max = if d.is_finite() { d } else { f64::INFINITY };
            self.at = at;
            self.uv = uv;
        }
    }
}

/// Compare the net with the face's own surface: face samples mapped onto the net, net samples mapped back onto the face,
/// and (closed-form kinds) the distance of net points to the surface. `Err`: a boundary point lies outside the net.
fn measure(s: &Surface, net: &BSplineSurface, axes: [Axis; 2], w: &Window, per: [Option<f64>; 2]) -> Result<Measured, Refusal> {
    let ((a0, a1), (b0, b1)) = net.domain();
    let (sa, sb) = (1e-7 * (a1 - a0).abs() + 1e-12, 1e-7 * (b1 - b0).abs() + 1e-12);
    let mut m = Measured { max: 0.0, at: Vec3::ZERO, uv: Vec2::new(0.0, 0.0), samples: 0 };
    // a face point (u, v) against the net at its mapped parameters; a boundary point must map inside the net's domain
    let on_face = |u: f64, v: f64, boundary: bool, m: &mut Measured| -> Result<(), Refusal> {
        let (a, b) = (axes[0].to_net(u), axes[1].to_net(v));
        let p = s.eval(u, v);
        // (at a pole the angle of the point means nothing: any angle is the same point)
        if boundary && !s.is_pole(u, v) && !(a >= a0 - sa && a <= a1 + sa && b >= b0 - sb && b <= b1 + sb) {
            return Err(Refusal::new(
                SURFACE_NET_MISMATCH,
                format!("the face's boundary at {:?} (face parameters ({u}, {v})) lies outside the net's window", [p.x, p.y, p.z]),
                "report the part: the face's window was not found",
            )
            .with("at", arr3(p)));
        }
        let q = net.eval(a.clamp(a0, a1), b.clamp(b0, b1));
        m.note(p.dist(q), p, Vec2::new(u, v));
        Ok(())
    };
    let g = 9;
    for i in 0..g {
        for j in 0..g {
            let u = w.u.0 + (w.u.1 - w.u.0) * i as f64 / (g - 1) as f64;
            let v = w.v.0 + (w.v.1 - w.v.0) * j as f64 / (g - 1) as f64;
            on_face(u, v, false, &mut m)?;
        }
    }
    for p in w.boundary.iter().chain(w.polys.iter().flatten()) {
        let p = w.shift(*p, per);
        on_face(p.x, p.y, true, &mut m)?;
    }
    let closed_form = matches!(s, Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } | Surface::Torus { .. });
    for i in 0..g {
        for j in 0..g {
            let a = a0 + (a1 - a0) * i as f64 / (g - 1) as f64;
            let b = b0 + (b1 - b0) * j as f64 / (g - 1) as f64;
            let q = net.eval(a, b);
            let (u, v) = (axes[0].to_face(a), axes[1].to_face(b));
            m.note(s.eval(u, v).dist(q), q, Vec2::new(u, v));
            if closed_form {
                m.note(s.distance(q), q, Vec2::new(u, v));
            }
        }
    }
    Ok(m)
}

// ------------------------------------------------------------------------------------------------ surfaceNet

/// The face `id` on the solid, else on the first surface body that has it: `(body, face, surface body id)`.
fn lookup<'a>(solid: &'a Body, surfaces: &'a [(String, Body)], id: &str) -> Option<(&'a Body, FaceId, Option<&'a str>)> {
    solid.find_face(id).map(|f| (solid, f, None)).or_else(|| surfaces.iter().find_map(|(sid, b)| b.find_face(id).map(|f| (b, f, Some(sid.as_str())))))
}

/// The `surfaceNet` reply: the record, or a refusal `{error, detail, hint, ...}` (`notFound` for an unknown face).
pub fn reply(solid: &Body, surfaces: &[(String, Body)], msg: &Json) -> Json {
    match surface_net(solid, surfaces, msg) {
        Ok(j) => j,
        Err(r) => r.json(),
    }
}

/// [`reply`] as a result.
pub fn surface_net(solid: &Body, surfaces: &[(String, Body)], msg: &Json) -> Result<Json, Refusal> {
    let Some(id) = msg.get_str("face") else {
        return Err(Refusal::new("notFound", "the request has no face: give face as the face's name", "give face, the name of a face of the part"));
    };
    let Some((b, f, body_id)) = lookup(solid, surfaces, id) else {
        return Err(Refusal::new("notFound", format!("no body of the part has a face named {id}"), "give the name of a face of the part").with("face", id));
    };
    let fit = msg.get_bool("fit") == Some(true);
    let tol_req = match msg.get("tol") {
        None | Some(Json::Null) => None,
        Some(t) => match t.as_f64() {
            Some(t) if t.is_finite() && t > 0.0 && t <= 1.0 => Some(t),
            _ => return Err(Refusal::new("invalidValue", "the net tolerance tol must be a number of millimetres above 0 and at most 1", "give tol in mm, above 0 and at most 1").with("face", id)),
        },
    };
    let face = b.face(f);
    let s = &face.surface;
    let per = {
        let (a, c) = s.periods();
        [a, c]
    };
    let w = window(b, f).map_err(|r| r.with("face", id))?;
    let axes = axes_of(s, w.u, w.v);
    let exact = axes.is_ok();
    if !exact && !fit {
        return Err(Refusal::new(
            SURFACE_NET_NOT_EXACT,
            format!("a {} face has no exact control net: only a fitted one, which differs from the face", kind_name(s)),
            "ask with fit: true for a fitted net and its measured deviation",
        )
        .with("face", id)
        .with("kind", kind_name(s)));
    }
    let axes = axes.unwrap_or_else(|a| a);
    if let Surface::BSpline(bs) = s {
        for (d, (k, p)) in [(&bs.knots_u, bs.deg_u), (&bs.knots_v, bs.deg_v)].into_iter().enumerate() {
            if !net_ties::clamped(k, p) {
                return Err(Refusal::new(
                    SURFACE_NET_PERIODIC,
                    format!("the face's spline has unclamped knots in {} (a periodic net): its control points are not on its boundary", ["u", "v"][d]),
                    "rebuild the face (freeform) to get a clamped net",
                )
                .with("face", id));
            }
        }
    }
    let net = surface_to_nurbs(s, w.u, w.v).map_err(|e| Refusal::new(SURFACE_NET_FAILED, format!("the {} face could not be converted: {e}", kind_name(s)), "pick another face").with("face", id))?;
    let m = measure(s, &net, axes, &w, per).map_err(|r| r.with("face", id))?;
    // the size of the window, for the default fit tolerance
    let size = {
        let (mut lo, mut hi) = (Vec3::new(f64::MAX, f64::MAX, f64::MAX), Vec3::new(f64::MIN, f64::MIN, f64::MIN));
        for p in &net.ctrl {
            lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
            hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
        }
        (hi - lo).len()
    };
    let tol = tol_req.unwrap_or(if exact { EPS_LINEAR } else { EPS_LINEAR.max(1e-6 * size) });
    if !(m.max <= tol) {
        return Err(Refusal::new(
            SURFACE_NET_MISMATCH,
            format!(
                "the {} net is {:.3e} mm off the face at {:?} (face parameters ({}, {})), above the tolerance {tol:.3e} mm",
                if exact { "exact" } else { "fitted" },
                m.max,
                [m.at.x, m.at.y, m.at.z],
                m.uv.x,
                m.uv.y
            ),
            if exact { "report the part: an exact net should match its face" } else { "ask with a larger tol, or rebuild the face (freeform) first" },
        )
        .with("face", id)
        .with("maxDeviation", if m.max.is_finite() { Json::Num(m.max) } else { Json::Null })
        .with("at", arr3(m.at))
        .with("tol", tol));
    }
    // the window must hold the whole face: checked on the face's own points (its mesh projected onto the surface),
    // independently of how the window was found
    // (a face with no loop is its surface's whole domain, which is the window)
    match if w.polys.is_empty() { Ok(None) } else { face_outside_window(b, f, w.u, w.v, tol) } {
        Ok(None) => {}
        Ok(Some((d, at))) => {
            return Err(Refusal::new(
                SURFACE_NET_MISMATCH,
                format!("part of the face lies outside the net's window: a face point at {:?} is {d:.3e} mm from the net", [at.x, at.y, at.z]),
                "report the part: the face's window was not found; ask with fit: true or split the face",
            )
            .with("face", id)
            .with("maxDeviation", if d.is_finite() { Json::Num(d) } else { Json::Null })
            .with("at", arr3(at))
            .with("tol", tol));
        }
        Err(e) => {
            return Err(Refusal::new(SURFACE_NET_FAILED, format!("the net's window could not be checked against the face: {e}"), "repair the part, or pick another face").with("face", id));
        }
    }
    let ((a0, a1), (b0, b1)) = net.domain();
    let reparametrised = axes.iter().any(|a| matches!(a, Axis::Arc(..)));
    let cut = matches!(s, Surface::BSpline(bs) if bs.domain() != net.domain());
    // ties and flags on the net itself, with a tolerance far below the model's
    let tie_tol = 1e-9 * size.max(1.0);
    let closed = [net_ties::closed(&net, 0, tie_tol), net_ties::closed(&net, 1, tie_tol)];
    let mut seam = vec![];
    for d in 0..2 {
        if closed[d] && w.full[d] {
            seam.push(Obj::new().put("dir", ["u", "v"][d]).put("at", if d == 0 { a0 } else { b0 }).build());
        }
    }
    let loops: Vec<Json> = w
        .polys
        .iter()
        .map(|l| {
            Json::Arr(
                l.iter()
                    .map(|&p| {
                        let p = w.shift(p, per);
                        pair(axes[0].to_net(p.x), axes[1].to_net(p.y))
                    })
                    .collect(),
            )
        })
        .collect();
    let ties: Vec<Json> = net_ties::net_ties(&net, tie_tol).into_iter().map(|g| Json::Arr(g.into_iter().map(|(i, j)| Json::Arr(vec![Json::Num(i as f64), Json::Num(j as f64)])).collect())).collect();
    let mut o = Obj::new().put("face", id);
    if let Some(sid) = body_id {
        o = o.put("body", sid);
    }
    Ok(o.put("kind", kind_name(s))
        .put("exact", exact)
        .put("reparametrised", reparametrised)
        .put("cut", cut)
        .put("periodic", vec![per[0].is_some(), per[1].is_some()])
        .put("closed", vec![closed[0], closed[1]])
        .put("seam", Json::Arr(seam))
        .put("poles", Json::Arr(net_ties::poles(&net, tie_tol).into_iter().map(Json::from).collect()))
        .put("ties", Json::Arr(ties))
        .put("degree", vec![net.deg_u as f64, net.deg_v as f64])
        .put("knots", Json::Arr(vec![nums(&net.knots_u), nums(&net.knots_v)]))
        .put("size", vec![net.nu as f64, net.nv as f64])
        .put("points", Json::Arr(net.ctrl.iter().map(|&p| arr3(p)).collect()))
        .put("weights", net.weights.as_deref().map(nums).unwrap_or(Json::Null))
        .put("domain", Json::Arr(vec![pair(a0, a1), pair(b0, b1)]))
        .put("window", Json::Arr(vec![pair(w.u.0, w.u.1), pair(w.v.0, w.v.1)]))
        .put("reversed", !face.sense)
        .put("trimmed", w.trimmed(per))
        .put("loops", Json::Arr(loops))
        .put("maxDeviation", m.max)
        .put("samples", m.samples as f64)
        .put("tol", tol)
        .build())
}

// ------------------------------------------------------------------------------------------------ netCurvature

fn net_invalid(detail: impl Into<String>) -> Refusal {
    Refusal::new(net_curvature::NET_INVALID, detail, "give degree [du, dv], knots [[..], [..]], points [[x, y, z], ..] (row by row), and optionally weights, size and grid")
}

/// Two whole numbers `[a, b]` at `key`.
fn two_counts(msg: &Json, key: &str) -> Result<Option<[f64; 2]>, Refusal> {
    match msg.get(key) {
        None | Some(Json::Null) => Ok(None),
        Some(j) => match j.as_f64_vec() {
            Some(v) if v.len() == 2 => Ok(Some([v[0], v[1]])),
            _ => Err(net_invalid(format!("{key} must be two numbers [u, v]"))),
        },
    }
}

/// The net of a `netCurvature` request, checked.
fn parse_net(msg: &Json) -> Result<BSplineSurface, Refusal> {
    let whole = |x: f64, what: &str| -> Result<usize, Refusal> {
        if x.is_finite() && x.fract() == 0.0 && (0.0..=1e6).contains(&x) {
            Ok(x as usize)
        } else {
            Err(net_invalid(format!("{what} must be whole numbers, got {x}")))
        }
    };
    let deg = two_counts(msg, "degree")?.ok_or_else(|| net_invalid("the request has no degree [du, dv]"))?;
    let degree = [whole(deg[0], "degree")?, whole(deg[1], "degree")?];
    let size = match two_counts(msg, "size")? {
        Some(s) => Some([whole(s[0], "size")?, whole(s[1], "size")?]),
        None => None,
    };
    let knots = match msg.get_arr("knots") {
        Some(k) if k.len() == 2 => [k[0].as_f64_vec(), k[1].as_f64_vec()],
        _ => return Err(net_invalid("knots must be two arrays of numbers [[u knots], [v knots]]")),
    };
    let [Some(ku), Some(kv)] = knots else { return Err(net_invalid("knots must be two arrays of numbers [[u knots], [v knots]]")) };
    let pts = msg.get_arr("points").ok_or_else(|| net_invalid("the request has no points [[x, y, z], ..]"))?;
    let mut points = Vec::with_capacity(pts.len().min(1 << 16));
    if pts.len() > net_curvature::MAX_NET * net_curvature::MAX_NET {
        return Err(NetRefusal { code: net_curvature::NET_TOO_LARGE, detail: format!("{} control points given; at most 64 x 64 are taken", pts.len()), hint: "use a net of at most 64 x 64 points" }.into());
    }
    for (i, p) in pts.iter().enumerate() {
        let a = p.as_arr().filter(|a| a.len() == 3).ok_or_else(|| net_invalid(format!("point {i} is not [x, y, z]")))?;
        let x: Vec<f64> = a.iter().map(|c| c.as_f64().unwrap_or(f64::NAN)).collect();
        points.push(Vec3::new(x[0], x[1], x[2]));
    }
    let weights = match msg.get("weights") {
        None | Some(Json::Null) => None,
        Some(w) => Some(w.as_f64_vec().ok_or_else(|| net_invalid("weights must be an array of numbers, one per point"))?),
    };
    Ok(net_curvature::net_surface(degree, [&ku, &kv], size, &points, weights.as_deref())?)
}

/// The `netCurvature` reply (stateless): `{size, domain, u, v, points, normals, k1, k2, gaussian, mean, d1, d2,
/// singular, knot, refused, confirmed}` over the grid (row-major, `i * gv + j`), or a refusal of the net.
pub fn net_curvature_reply(msg: &Json) -> Json {
    match net_curvature_json(msg) {
        Ok(j) => j,
        Err(r) => r.json(),
    }
}

fn net_curvature_json(msg: &Json) -> Result<Json, Refusal> {
    let net = parse_net(msg)?;
    let [gu, gv] = two_counts(msg, "grid")?.unwrap_or([17.0, 17.0]);
    let (gu, gv) = net_curvature::check_grid(gu, gv)?;
    let samples = net_curvature::grid(&net, gu, gv);
    let n = samples.len();
    let (mut points, mut normals, mut k1, mut k2, mut gauss, mut mean, mut d1, mut d2) =
        (Vec::with_capacity(n), Vec::with_capacity(n), Vec::with_capacity(n), Vec::with_capacity(n), Vec::with_capacity(n), Vec::with_capacity(n), Vec::with_capacity(n), Vec::with_capacity(n));
    let (mut singular, mut knot, mut refused) = (vec![], vec![], vec![]);
    for (idx, s) in samples.iter().enumerate() {
        points.push(arr3(s.p));
        match &s.value {
            SampleValue::Ok { c, knot: on } => {
                normals.push(arr3(c.n));
                k1.push(Json::Num(c.k1));
                k2.push(Json::Num(c.k2));
                gauss.push(Json::Num(c.gaussian));
                mean.push(Json::Num(c.mean));
                d1.push(arr3(c.d1));
                d2.push(arr3(c.d2));
                if *on {
                    knot.push(Json::Num(idx as f64));
                }
                continue;
            }
            SampleValue::Singular => singular.push(Json::Num(idx as f64)),
            SampleValue::Refused(why) => refused.push(
                Obj::new()
                    .put("i", (idx / gv) as f64)
                    .put("j", (idx % gv) as f64)
                    .put("error", net_curvature::CURVATURE_UNCONFIRMED)
                    .put("detail", format!("the curvature at ({}, {}) could not be confirmed: {why}", s.u, s.v))
                    .build(),
            ),
        }
        for v in [&mut normals, &mut k1, &mut k2, &mut gauss, &mut mean, &mut d1, &mut d2] {
            v.push(Json::Null);
        }
    }
    let ((a0, a1), (b0, b1)) = net.domain();
    let confirmed = n - singular.len() - refused.len();
    Ok(Obj::new()
        .put("size", vec![gu as f64, gv as f64])
        .put("domain", Json::Arr(vec![pair(a0, a1), pair(b0, b1)]))
        .put("u", Json::Arr(samples.iter().step_by(gv).map(|s| Json::Num(s.u)).collect()))
        .put("v", Json::Arr(samples[..gv].iter().map(|s| Json::Num(s.v)).collect()))
        .put("points", Json::Arr(points))
        .put("normals", Json::Arr(normals))
        .put("k1", Json::Arr(k1))
        .put("k2", Json::Arr(k2))
        .put("gaussian", Json::Arr(gauss))
        .put("mean", Json::Arr(mean))
        .put("d1", Json::Arr(d1))
        .put("d2", Json::Arr(d2))
        .put("singular", Json::Arr(singular))
        .put("knot", Json::Arr(knot))
        .put("refused", Json::Arr(refused))
        .put("confirmed", confirmed as f64)
        .build())
}
