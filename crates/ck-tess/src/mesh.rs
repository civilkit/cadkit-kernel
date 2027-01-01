//! Body display mesh, as the wire `body.mesh` / `body.silhouette` expect it.
//!
//! Wire layout (pinned against oracle buffers of box / cylinder / sphere /
//! torus / revolve probes, decoded with tools/meshdump.mjs):
//! - `positions` f32, 9 per triangle (UNWELDED: 3 vertices × xyz).
//! - `normals`   f32, 9 per triangle: exact outward surface normal at each
//!   vertex (planes: the face normal).
//! - `mids`      f32, 9 per triangle: for the triangle edges (v0v1, v1v2,
//!   v2v0) the correction `n(mid) − (n_a + n_b)/2`, where n(mid) is the unit
//!   surface normal at the edge's (u,v) midpoint. The frontend shader uses
//!   `normalize(n + 4(M0·b0b1 + M1·b1b2 + M2·b2b0))` (app.pretty.js line
//!   3648). Pinned: cylinder r=1 → (0.003627035766839981, 0, −0.00174668…),
//!   planes → 0.
//! - `triFace`   i32, 1 per triangle: index into `body.faces[]`.
//! - `silhouette` f32, 12 per candidate edge: `[a xyz, b xyz, nA xyz, nB xyz]`
//!   for every mesh edge shared by two triangles of the SAME face (welded by
//!   position) whose dihedral is strictly convex; `a→b` runs in the later
//!   triangle's direction, `nA` = facet normal of the earlier triangle, `nB`
//!   of the later. Pinned: cylinder = one record per ruling (36 for r=1),
//!   a cylindrical HOLE has none (concave), planes none, sphere 11841 of
//!   13293 edges (all convex ones). GUESS: cross-face smooth edges excluded.
//! - `box` = bounds of the f32 positions (oracle boxes are f32-rounded).
use crate::cdt::StepScope;
use crate::curvature::{self, Tol, MIN_CHORD};
use crate::face::{self, FaceCut, FaceMesh};
use ck_geom::{Vec2, Vec3};
use ck_topo::body::{Body, EdgeId, FaceId};
use ck_core::fxhash::FxHashMap as HashMap;
use std::cell::RefCell;
use std::collections::BTreeMap;
use std::rc::Rc;

/// Shared edge samples: `params[e]` = sorted parameter list of edge `e`.
#[derive(Debug, Clone, Default)]
pub struct EdgeSampling {
    pub params: Vec<Vec<f64>>,
    /// Per edge `(start, end)`: that end is a seam-only junction inside a merged circle chain. The original has ONE edge there, so the
    /// junction vertex is not a sample of the polyline (wire `pts`) nor a vertex of the face polygons.
    pub virt: Vec<(bool, bool)>,
    /// Per edge: u offset of its pcurve on the cylinder in the original. Closed SSI circles (negative start parameter) alternate
    /// -2pi / +2pi in edge order (pinned on the cutHole probe: both give the original's cut). HEURISTIC.
    pub ssi: Vec<f64>,
    /// Periodic cut of every face (indexed by face id).
    pub cuts: Vec<FaceCut>,
}

/// Display mesh with typed arrays ready for `$buf` emission.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Mesh {
    pub positions: Vec<f32>,
    pub normals: Vec<f32>,
    pub mids: Vec<f32>,
    pub tri_face: Vec<i32>,
    pub silhouette: Vec<f32>,
    /// Wire face indices whose triangulation failed (not in the arrays).
    pub failed: Vec<usize>,
    /// Why each entry of `failed` failed (same order; empty text when the failure came out of the face cache).
    pub failed_why: Vec<String>,
    /// Faces whose triangulation is suspect: `(wire face index, text)` (unrecovered trim segments).
    pub notes: Vec<(usize, String)>,
}

impl Mesh {
    pub fn num_tris(&self) -> usize {
        self.tri_face.len()
    }
    /// Bounds of the f32 positions as f64 (wire `box`). None for an empty mesh.
    pub fn bbox(&self) -> Option<(Vec3, Vec3)> {
        if self.positions.is_empty() {
            return None;
        }
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for (i, &x) in self.positions.iter().enumerate() {
            let k = i % 3;
            lo[k] = lo[k].min(x as f64);
            hi[k] = hi[k].max(x as f64);
        }
        Some((Vec3::new(lo[0], lo[1], lo[2]), Vec3::new(hi[0], hi[1], hi[2])))
    }
}

/// Full tessellation: edge samples (for `body.edges[].pts`) + the mesh.
#[derive(Debug, Clone, Default)]
pub struct Tess {
    pub tol: Option<Tol>,
    pub edges: EdgeSampling,
    pub mesh: Mesh,
    /// Per wire face, the face triangulation (None when it failed).
    pub faces: Vec<Option<Rc<FaceMesh>>>,
}

impl Tess {
    /// Polyline of edge `e` (endpoints = its vertices).
    pub fn edge_polyline(&self, body: &Body, e: EdgeId) -> Vec<Vec3> {
        polyline(body, e, &self.edges.params[e.idx()], self.edges.virt[e.idx()])
    }
}

fn polyline(body: &Body, e: EdgeId, ps: &[f64], virt: (bool, bool)) -> Vec<Vec3> {
    let ed = body.edge(e);
    let (a, b) = (body.vertex(ed.v0).p, body.vertex(ed.v1).p);
    if ps.len() < 2 {
        return vec![a, b];
    }
    let n = ps.len();
    let mut pl: Vec<Vec3> = ps
        .iter()
        .enumerate()
        .map(|(i, &t)| if i == 0 { a } else if i + 1 == n { b } else { ed.curve.eval(t) })
        .collect();
    if virt.1 {
        // the next chain member's first point is skipped by the wire concatenation, so drop the junction here
        pl.pop();
    }
    pl
}

/// Regen tolerance of a body (chord from its bbox, angle 0.3).
pub fn body_tol(body: &Body) -> Tol {
    let (lo, hi) = body.bbox();
    let mut t = Tol::for_bbox(lo, hi);
    // The box of a body with curved faces moves in the last bits when an unrelated feature changes, and with it every
    // sample (ties between equal gaps in the periodic cuts are decided by rounding noise): round the chord DOWN to four
    // significant figures so that unchanged faces mesh bit-identically (and the face cache can find them).
    if t.chord.is_finite() && t.chord > 0.0 {
        let q = 10f64.powi(t.chord.log10().floor() as i32 - 3);
        t.chord = ((t.chord / q).floor() * q).max(MIN_CHORD.min(t.chord));
    }
    t
}

/// Mesh quality presets of an export: `(name, chord factor, angle)`. The chord factor scales the body's regen chord, so a preset
/// follows the size of the part; `normal` is exactly what the viewer shows.
pub const EXPORT_QUALITIES: [(&str, f64, f64); 3] = [("coarse", 10.0, 0.6), ("normal", 1.0, curvature::ANGLE), ("fine", 0.25, 0.15)];

/// The tessellation tolerance of an export mesh: a `quality` preset (`coarse`, `normal`, `fine`; default `normal`), and/or an absolute
/// chord height `chord_mm` that replaces the preset's chord (the largest distance of a facet from the true surface, in model units).
/// A chord below one millionth of the body's bounding-box diagonal is raised to that (a mesh finer than that is only noise and size);
/// the second value says whether it was.
pub fn export_tol(body: &Body, quality: Option<&str>, chord_mm: Option<f64>) -> Result<(Tol, bool), String> {
    let base = body_tol(body);
    let (factor, angle) = match quality {
        None => (1.0, base.angle),
        Some(q) => match EXPORT_QUALITIES.iter().find(|(n, _, _)| *n == q) {
            Some(&(_, f, a)) => (f, a),
            None => return Err(format!("quality must be one of {}, not {q:?}", EXPORT_QUALITIES.map(|(n, _, _)| n).join(", "))),
        },
    };
    let Some(c) = chord_mm else { return Ok((Tol { chord: base.chord * factor, angle }, false)) };
    if !(c.is_finite() && c > 0.0) {
        return Err(format!("chord_mm must be a positive number of millimetres, not {c}"));
    }
    let (lo, hi) = body.bbox();
    let floor = if lo.x <= hi.x && lo.y <= hi.y && lo.z <= hi.z { (hi - lo).len() * 1e-6 } else { 0.0 };
    Ok((Tol { chord: c.max(floor), angle }, c < floor))
}

/// Pre-indexed circle edges on a single planar face, for fast exact [`thin_band_tol`].
///
/// If all circles on the planar face share the same radius, `(re - r2).abs() == 0` for every pair
/// so `gap = (re - r2).abs() - dist <= 0` always and the face can be skipped in O(1).
/// Otherwise, circles are sorted by `c.x - r` so only bounding-box-overlapping candidates are tested
/// (whenever `(re - r2).abs() > dist`, we have `dist < re + r2`, so their 3D boxes must overlap).
struct PlaneCircles {
    /// `(x_min, edge, center, radius)` sorted by `x_min = center.x - radius`.
    items: Vec<(f64, EdgeId, ck_geom::Vec3, f64)>,
    uniform_r: bool,
}

impl PlaneCircles {
    fn build(body: &Body, f: FaceId) -> Self {
        let mut items = Vec::new();
        let mut first_r: Option<f64> = None;
        let mut uniform_r = true;
        for &l in &body.face(f).loops {
            for &c2 in &body.lp(l).coedges {
                if !body.coedge(c2).alive {
                    continue;
                }
                let e2 = body.coedge(c2).edge;
                if let ck_geom::curve::Curve::Circle { frame: f2, r: r2 } = &body.edge(e2).curve {
                    if let Some(r0) = first_r {
                        if *r2 != r0 {
                            uniform_r = false;
                        }
                    } else {
                        first_r = Some(*r2);
                    }
                    items.push((f2.o.x - *r2, e2, f2.o, *r2));
                }
            }
        }
        if !uniform_r && items.len() >= 16 {
            items.sort_by(|a, b| a.0.total_cmp(&b.0));
        }
        Self { items, uniform_r }
    }

    fn min_gap(&self, e: EdgeId, center: ck_geom::Vec3, re: f64) -> f64 {
        if self.uniform_r || self.items.len() < 2 {
            return f64::INFINITY;
        }
        let mut h = f64::INFINITY;
        let slice = if self.items.len() >= 16 {
            let x_hi = center.x + re;
            let end = self.items.partition_point(|it| it.0 < x_hi);
            &self.items[..end]
        } else {
            &self.items[..]
        };
        let x_lo = center.x - re;
        for &(_, e2, o2, r2) in slice {
            if e2 == e || r2 == re {
                continue;
            }
            let rsum = re + r2;
            if o2.x + r2 <= x_lo || (o2.y - center.y).abs() >= rsum || (o2.z - center.z).abs() >= rsum {
                continue;
            }
            let gap = (re - r2).abs() - (center - o2).len();
            if gap > 0.0 {
                h = h.min(gap);
            }
        }
        h
    }
}

/// The chord tolerance to sample the circle edge `e` with: the global one, tightened when a face on it is thinner than a few chord
/// heights. A cylinder or cone band thinner than the sagitta is covered by facets that lean by the sagitta (the two rims are
/// sampled apart), so its mesh area is the sagitta's, not the band's; a planar ring that thin has rim polygons that cross each
/// other. Either made a 0.008 mm step ring on a 35 mm radius cover two to five times its area. Such a rim is sampled so its
/// sagitta is a quarter of the band (never finer than a sixteenth of the global chord).
fn thin_band_tol(body: &Body, e: EdgeId, tol: &Tol, plane_cache: &mut [Option<PlaneCircles>]) -> Tol {
    let mut chord = tol.chord;
    let ck_geom::curve::Curve::Circle { frame: fe, r: re } = &body.edge(e).curve else { return *tol };
    if !(tol.chord > 0.0) {
        return *tol;
    }
    for c in body.edge_coedges(e) {
        let f = body.coedge_face(c);
        let mut h = f64::INFINITY;
        match body.face(f).surface {
            ck_geom::surface::Surface::Cylinder { .. } | ck_geom::surface::Surface::Cone { .. } => {
                let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
                for &l in &body.face(f).loops {
                    for &c2 in &body.lp(l).coedges {
                        if !body.coedge(c2).alive {
                            continue;
                        }
                        let e2 = body.edge(body.coedge(c2).edge);
                        for t in [e2.t0, e2.t1] {
                            let v = body.coedge_uv(c2, t, None).y;
                            lo = lo.min(v);
                            hi = hi.max(v);
                        }
                    }
                }
                if hi > lo {
                    h = hi - lo;
                }
            }
            ck_geom::surface::Surface::Plane { .. } => {
                // the gap to the nearest other circle of the face that this one encloses or is enclosed by
                let pc = plane_cache[f.idx()].get_or_insert_with(|| PlaneCircles::build(body, f));
                h = pc.min_gap(e, fe.o, *re);
            }
            _ => {}
        }
        if h.is_finite() && h > 0.0 && h < 4.0 * tol.chord {
            chord = chord.min((0.25 * h).max(tol.chord / 16.0));
        }
    }
    Tol { chord, angle: tol.angle }
}

/// Samples every live edge: curve params, per-coedge uv refinement, per-face
/// normal refinement, then the periodic-face cut params (see curvature.rs).
pub fn sample_edges(body: &Body, tol: &Tol) -> EdgeSampling {
    sample_edges_ftol(body, tol, None)
}

/// [`sample_edges`] with a tolerance per face (by face index, [`tessellate_check`]): an edge is sampled at the finest chord
/// of the faces it bounds, so the faces on both sides of it share its samples.
fn sample_edges_ftol(body: &Body, tol: &Tol, ftol: Option<&[Tol]>) -> EdgeSampling {
    let mut plane_cache: Vec<Option<PlaneCircles>> = (0..body.faces.len()).map(|_| None).collect();
    let mut etol = |e: EdgeId| -> Tol {
        let mut t = thin_band_tol(body, e, tol, &mut plane_cache);
        if let Some(ft) = ftol {
            for c in body.edge_coedges(e) {
                t.chord = t.chord.min(ft[body.coedge_face(c).idx()].chord);
            }
        }
        t
    };
    let face_tol = |f: FaceId| -> Tol { ftol.map_or(*tol, |ft| ft[f.idx()]) };
    let mut params: Vec<Vec<f64>> = vec![vec![]; body.edges.len()];
    let mut virt: Vec<(bool, bool)> = vec![(false, false); body.edges.len()];
    // Circle arcs chained through seam-only vertices are ONE oracle edge: one sample grid over the whole run.
    let mut base: Vec<Option<Vec<f64>>> = vec![None; body.edges.len()];
    for chain in body.wire_chains() {
        if chain.len() < 2 || !chain.iter().all(|&e| matches!(body.edge(e).curve, ck_geom::curve::Curve::Circle { .. })) {
            continue;
        }
        let first = body.edge(chain[0]);
        let p0 = first.t0;
        let total: f64 = chain.iter().map(|&e| body.edge(e).t1 - body.edge(e).t0).sum();
        let chain_tol = chain.iter().map(|&e| etol(e)).fold(*tol, |a, t| Tol { chord: a.chord.min(t.chord), angle: a.angle });
        let grid = curvature::curve_params(&first.curve, p0, p0 + total, &chain_tol);
        let span = total.abs().max(1e-300);
        let mut a = p0; // chain parameter where the member starts
        for (k, &e) in chain.iter().enumerate() {
            let ed = body.edge(e);
            let s = ed.t1 - ed.t0;
            let b = a + s;
            let (lo, hi) = (a.min(b), a.max(b));
            let eps = 1e-12 * span;
            let mut ps = vec![ed.t0];
            let mut on_end = false;
            for &g in &grid {
                if g > lo + eps && g < hi - eps {
                    ps.push(g - a + ed.t0);
                } else if k + 1 < chain.len() && (g - b).abs() <= eps {
                    on_end = true;
                }
            }
            ps.push(ed.t1);
            if s < 0.0 {
                // members run against increasing parameter: keep the list ascending in traversal order
                ps.sort_by(|x, y| y.total_cmp(x));
            }
            base[e.idx()] = Some(ps);
            if k + 1 < chain.len() && !on_end {
                virt[e.idx()].1 = true;
                virt[chain[k + 1].idx()].0 = true;
            }
            a = b;
        }
    }
    let mut ssi = vec![0.0f64; body.edges.len()];
    {
        let mut k = 0usize;
        for e in body.edge_ids() {
            let ed = body.edge(e);
            if ed.t0 < 0.0 && matches!(ed.curve, ck_geom::curve::Curve::Circle { .. }) && !body.is_seam(e) {
                ssi[e.idx()] = if k.is_multiple_of(2) { -std::f64::consts::TAU } else { std::f64::consts::TAU };
                k += 1;
            }
        }
    }
    for e in body.edge_ids() {
        let ed = body.edge(e);
        let mut ps = base[e.idx()].take().unwrap_or_else(|| curvature::curve_params(&ed.curve, ed.t0, ed.t1, &etol(e)));
        let cos = body.edge_coedges(e);
        // uv chord refinement, coedge by coedge
        for &c in &cos {
            if let Some(pc) = &body.coedge(c).pcurve {
                let surf = &body.face(body.coedge_face(c)).surface;
                let uvt = curvature::uv_tol(surf, pc.eval(ps[0]), &face_tol(body.coedge_face(c)));
                ps = curvature::refine_uv(pc, &ps, uvt);
            }
        }
        // normal-angle refinement, coedge by coedge
        for &c in &cos {
            let f = body.coedge_face(c);
            let surf = &body.face(f).surface;
            let uv_at = |t: f64| body.coedge_uv(c, t, None);
            ps = curvature::refine_normals(&uv_at, surf, &ps, tol.angle);
        }
        params[e.idx()] = ps;
    }
    // periodic cuts (computed from the refined samples of every face, then merged)
    let mut cuts = vec![FaceCut::default(); body.faces.len()];
    let mut extra: Vec<Vec<f64>> = vec![vec![]; body.edges.len()];
    for f in body.face_ids() {
        let surf = &body.face(f).surface;
        let (pu, pv) = surf.periods();
        if pu.is_none() && pv.is_none() {
            continue;
        }
        let mut us = vec![];
        let mut vs = vec![];
        let mut cos = vec![];
        for &l in &body.face(f).loops {
            for &c in &body.lp(l).coedges {
                if !body.coedge(c).alive {
                    continue;
                }
                cos.push(c);
                let e = body.coedge(c).edge;
                let (v0, v1) = virt[e.idx()];
                let pe = &params[e.idx()];
                for (k, &t) in pe.iter().enumerate() {
                    if (k == 0 && v0) || (k + 1 == pe.len() && v1) {
                        continue; // junction of a merged chain: not a sample of the original's single edge
                    }
                    let uv = body.coedge_uv(c, t, None);
                        let sh = ssi[e.idx()];
                    us.push(uv.x + sh);
                    vs.push(uv.y);
                }
            }
        }
        let mut cut = FaceCut::default();
        if let Some(p) = pu {
            cut.u = Some(curvature::periodic_cut(&us, p).unwrap_or(0.0));
        }
        if let Some(p) = pv {
            cut.v = Some(curvature::periodic_cut(&vs, p).unwrap_or(0.0));
        }
        cuts[f.idx()] = cut;
        // crossing params of every non-seam coedge
        for &c in &cos {
            let e = body.coedge(c).edge;
            if body.is_seam(e) {
                continue;
            }
            let ps = &params[e.idx()];
            for (dir, per, cv) in [(0usize, pu, cut.u), (1usize, pv, cut.v)] {
                let (Some(p), Some(cv)) = (per, cv) else { continue };
                for t in crossings(body, c, ps, dir, cv, p, &ssi) {
                    extra[e.idx()].push(t);
                }
            }
        }
    }
    for (e, ex) in extra.into_iter().enumerate() {
        if ex.is_empty() {
            continue;
        }
        let ps = &mut params[e];
        ps.extend(ex);
        ps.sort_by(|a, b| a.total_cmp(b));
        let span = (ps[ps.len() - 1] - ps[0]).abs().max(1e-300);
        ps.dedup_by(|a, b| (*a - *b).abs() <= 1e-12 * span);
    }
    EdgeSampling { params, virt, ssi, cuts }
}

/// Params in the open sample range where coordinate `dir` of the coedge's
/// (u,v) equals `cut + k·p`. Lines solved exactly, other pcurves by bisection.
fn crossings(body: &Body, c: ck_topo::body::CoedgeId, ps: &[f64], dir: usize, cut: f64, p: f64, ssi: &[f64]) -> Vec<f64> {
    let mut out = vec![];
    if ps.len() < 2 {
        return out;
    }
    let comp = |v: Vec2| if dir == 0 { v.x } else { v.y };
    let (lo, hi) = (ps[0].min(ps[ps.len() - 1]), ps[0].max(ps[ps.len() - 1]));
    let tiny = 1e-12 * (hi - lo).abs().max(1e-300);
    if let Some(ck_geom::curve2::Curve2::Line { o, d }) = &body.coedge(c).pcurve {
        let (mut o, d) = (comp(*o), comp(*d));
        if dir == 0 && ssi[body.coedge(c).edge.idx()] < 0.0 {
            o += ssi[body.coedge(c).edge.idx()]; // the first SSI circle of a pair sits a period lower in the original
        }
        if d == 0.0 {
            return out;
        }
        // u(t) = o + d t ; u in [u(lo), u(hi)]
        let (ua, ub) = ((o + d * lo).min(o + d * hi), (o + d * lo).max(o + d * hi));
        let k0 = ((ua - cut) / p).floor() as i64;
        let k1 = ((ub - cut) / p).ceil() as i64;
        for k in k0..=k1 {
            let target = cut + k as f64 * p;
            let t = (target - o) / d;
            if t > lo + tiny && t < hi - tiny {
                out.push(t);
            }
        }
        return out;
    }
    // general: scan the (unwrapped) samples
    let mut prev = body.coedge_uv(c, ps[0], None);
    for w in ps.windows(2) {
        let q = body.coedge_uv(c, w[1], Some(prev));
        let (a, b) = (comp(prev), comp(q));
        let (mn, mx) = (a.min(b), a.max(b));
        let k = ((mx - cut) / p).floor();
        let target = cut + k * p;
        if target > mn && target < mx {
            let (mut t0, mut t1) = (w[0], w[1]);
            let f0 = a - target;
            for _ in 0..60 {
                let tm = 0.5 * (t0 + t1);
                let fm = comp(body.coedge_uv(c, tm, Some(prev))) - target;
                if (fm < 0.0) == (f0 < 0.0) {
                    t0 = tm;
                } else {
                    t1 = tm;
                }
            }
            let t = 0.5 * (t0 + t1);
            if t > lo + tiny && t < hi - tiny {
                out.push(t);
            }
        }
        prev = q;
    }
    out
}

/// Polyline of one edge (runs the whole edge-sampling stage; use [`tessellate`]
/// + [`Tess::edge_polyline`] when exporting many edges).
pub fn edge_polyline(body: &Body, e: EdgeId) -> Vec<Vec3> {
    let tol = body_tol(body);
    let s = sample_edges(body, &tol);
    polyline(body, e, &s.params[e.idx()], s.virt[e.idx()])
}

/// Tessellates the body with the regen tolerance.
pub fn tessellate(body: &Body) -> Tess {
    tessellate_with(body, &body_tol(body))
}

/// Tessellates the body with an explicit tolerance.
pub fn tessellate_with(body: &Body, tol: &Tol) -> Tess {
    tessellate_impl(body, tol, None, false)
}

/// Tessellates the body for `validate`'s mesh checks: as [`tessellate`], except that an analytic face narrower than the chord
/// (twice its exact area over its boundary length) is meshed again on its own, its edges sampled at an eighth of its width.
/// The display mesh covers such a face with facets that lean across its two rims (a 0.01 inner round in a 40 mm cup, a strip
/// 1e-5 wide beside a torus seam: each rim sags by more than the face is wide), so its area is any multiple of the exact one
/// and a closed region of the wrong size cannot be told from the right one. Meshed at its own width it is an ordinary mesh
/// again, held to the same area band as every other face. Its neighbours keep their display mesh (from the face cache): the
/// hairline between the two samplings of their common edges is under the chord. Under a budget ([`NARROW_FACE_SAMPLES`] edge
/// samples a face, [`NARROW_BODY_SAMPLES`] in all, the cheapest faces first) and a bound on the work of each
/// ([`NARROW_FACE_WORK`]), both deterministic: a face past either, or that does not mesh at its own width, keeps the display
/// mesh and is judged as before, and the mesh carries a note that it was not checked at its own width. The display mesh is
/// unchanged.
pub fn tessellate_check(body: &Body) -> Tess {
    let tol = body_tol(body);
    let mut ftol = narrow_face_tols(body, &tol);
    // each narrow face's cost: the samples its edges take at its own chord
    let mut cost: Vec<(usize, FaceId)> = body
        .face_ids()
        .filter(|f| ftol[f.idx()].chord < tol.chord)
        .map(|f| {
            let t = ftol[f.idx()];
            let n: usize = body.face_edges(f).into_iter().map(|e| curvature::curve_params(&body.edge(e).curve, body.edge(e).t0, body.edge(e).t1, &t).len()).sum();
            (n, f)
        })
        .collect();
    if cost.is_empty() {
        return tessellate_impl(body, &tol, None, true);
    }
    cost.sort_by_key(|a| a.0);
    let mut total = 0usize;
    let mut skipped: Vec<(FaceId, String)> = vec![];
    for (n, f) in cost {
        if n > NARROW_FACE_SAMPLES || total + n > NARROW_BODY_SAMPLES {
            let w = 8.0 * ftol[f.idx()].chord;
            ftol[f.idx()] = tol;
            skipped.push((f, format!("{} (narrower than the chord {:.3e}, {w:.3e} wide) not meshed at its own width: its {n} edge samples are past the budget ({NARROW_FACE_SAMPLES} a face, {NARROW_BODY_SAMPLES} a body); judged on the display mesh only", NARROW_NOTE, tol.chord)));
        } else {
            total += n;
        }
    }
    let mut t = if total == 0 { tessellate_impl(body, &tol, None, true) } else { tessellate_impl(body, &tol, Some(&ftol), true) };
    if !skipped.is_empty() {
        let pos: HashMap<FaceId, usize> = body.face_ids().enumerate().map(|(i, f)| (f, i)).collect();
        for (f, why) in skipped {
            if let Some(&i) = pos.get(&f) {
                t.mesh.notes.push((i, why));
            }
        }
    }
    t
}

/// Whether two distinct points of a face mesh round to the same single-precision point. The mesh checks of `validate` work
/// on the f32 display buffers: a cylinder of radius 1e-5 2.2e5 from the origin, meshed at its own width, collapses there
/// (an f32 coordinate that far is good to 0.016), and the open-edge check sees a hole that is not in the face.
fn f32_collapses(m: &FaceMesh) -> bool {
    let mut seen: HashMap<[u32; 3], Vec3> = HashMap::default();
    for &p in &m.pts {
        let k = [(p.x as f32).to_bits(), (p.y as f32).to_bits(), (p.z as f32).to_bits()];
        match seen.get(&k) {
            Some(&q) if q.x != p.x || q.y != p.y || q.z != p.z => return true,
            Some(_) => {}
            None => {
                seen.insert(k, p);
            }
        }
    }
    false
}

/// The start of the mesh note for a face narrower than the chord that [`tessellate_check`] did not mesh at its own width.
pub const NARROW_NOTE: &str = "NARROW_FACE_UNCHECKED";

/// The most edge samples [`tessellate_check`] gives one narrow face at its own width (a 1e-4 round 17 mm round takes 4 100, a
/// strip 1e-5 wide beside the seam of a torus R 30 r 8 about 11 000), and all of them together.
pub const NARROW_FACE_SAMPLES: usize = 20_000;
pub const NARROW_BODY_SAMPLES: usize = 40_000;
/// The work ([`ck_core::budget::work`]: the refinement's inserts and the surface projections) a narrow face's mesh at its own
/// width may take, per edge sample of the face, and [`NARROW_FACE_WORK_BASE`] more. A sound narrow face takes up to about 20
/// units a sample (a 1.6e-6 round of a 0.03 mm cup took over 86 000 for 4 100 samples); one whose trims enclose another region refines towards the whole
/// surface at its own chord and stops here instead of at the refinement's own limit (50 inserts a boundary point, on each of
/// the seven ways a wrapping face is tried: 40 s for a torus strip built 2.3e5 from the origin).
pub const NARROW_FACE_WORK: u64 = 64;
pub const NARROW_FACE_WORK_BASE: u64 = 200_000;

/// The tolerance [`tessellate_check`] meshes each face with (by face index): the body's, or for an analytic face narrower than
/// its chord an eighth of the face's width ([`curvature::curve_params`] still caps a curve at 100 000 segments: a 2e-5 round
/// 17 m round is sampled to a sag of 8e-6).
pub fn narrow_face_tols(body: &Body, tol: &Tol) -> Vec<Tol> {
    use ck_geom::surface::Surface;
    let mut out = vec![*tol; body.faces.len()];
    for f in body.face_ids() {
        // (the analytic faces, whose exact area is cheap: the area witness of `validate` looks at no other)
        if !matches!(body.face(f).surface, Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } | Surface::Torus { .. }) {
            continue;
        }
        let rim: f64 = body.face_edges(f).into_iter().map(|e| body.edge_length(e)).sum();
        if !(rim > 0.0) {
            continue;
        }
        let width = 2.0 * ck_topo::mass::face_area(body, f) / rim;
        if width.is_finite() && width > 0.0 && width < tol.chord {
            out[f.idx()] = Tol { chord: width / 8.0, angle: tol.angle };
        }
    }
    out
}

/// Like [`tessellate`], but every face that was meshed before with identical inputs (surface, trim loops, edge samples,
/// tolerance) comes out of the per-thread face cache ([`face_cache_stats`]) instead of being meshed again. The mesh is
/// bit-identical to the uncached one.
pub fn tessellate_memo(body: &Body) -> Tess {
    tessellate_impl(body, &body_tol(body), None, true)
}

/// `ftol`: a tolerance per face (by face index) instead of `tol` ([`tessellate_check`]).
fn tessellate_impl(body: &Body, tol: &Tol, ftol: Option<&[Tol]>, memo: bool) -> Tess {
    let edges = sample_edges(body, tol);
    // the narrow faces' own edge samples (their neighbours keep the display samples: the hairline between them is under
    // the chord, which the open-edge check of `validate` forgives)
    let fine = ftol.map(|ft| sample_edges_ftol(body, tol, Some(ft)));
    let mut outs: Vec<Option<Rc<FaceOut>>> = vec![];
    let mut why: HashMap<usize, String> = HashMap::default();
    let mut narrow_notes: Vec<(usize, String)> = vec![];
    for f in body.face_ids() {
        if let (Some(ft), Some(fe)) = (ftol, &fine) {
            let own = ft[f.idx()];
            if own.chord < tol.chord {
                // (its work bounded, deterministically: [`NARROW_FACE_WORK`])
                let n: u64 = body.face_edges(f).into_iter().map(|e| fe.params[e.idx()].len() as u64).sum();
                let bound = NARROW_FACE_WORK * n + NARROW_FACE_WORK_BASE;
                let (mut r, out) = {
                    let _w = ck_core::budget::WorkScope::start(bound);
                    let r = face::mesh_face(body, f, &fe.params, &fe.virt, &fe.ssi, fe.cuts[f.idx()], &own);
                    (r, ck_core::budget::ran_out())
                };
                let skip = match (&r, out) {
                    (_, true) => Some(format!("its mesh at its own width ran past the work bound ({bound} units)")),
                    (Err(e), _) => Some(format!("it does not mesh at its own width ({})", e.chars().take(120).collect::<String>())),
                    (Ok(m), _) if f32_collapses(m) => Some("its mesh at its own width is finer than the single-precision mesh holds this far from the origin".to_string()),
                    _ => None,
                };
                if let Some(skip) = skip {
                    // (a narrow face that does not mesh at its own width is meshed as the display mesh meshes it, and judged
                    // as before, with a note)
                    narrow_notes.push((outs.len(), format!("{NARROW_NOTE} (narrower than the chord {:.3e}, {:.3e} wide): {skip}; judged on the display mesh only", tol.chord, 8.0 * own.chord)));
                    r = face::mesh_face(body, f, &edges.params, &edges.virt, &edges.ssi, edges.cuts[f.idx()], tol);
                }
                if let Err(e) = &r {
                    why.insert(outs.len(), e.clone());
                }
                outs.push(r.ok().map(|fm| Rc::new(assemble_face(body, f, fm))));
                continue;
            }
        }
        let key = if memo { Some(face_key(body, f, &edges, tol)) } else { None };
        if let Some(k) = &key {
            if let Some((hit, reason)) = FACE_CACHE.with(|c| c.borrow_mut().get(k)) {
                // (a face that did not mesh comes back with its reason, as meshing it again would give)
                if let Some(e) = reason {
                    why.insert(outs.len(), e.to_string());
                }
                outs.push(hit);
                continue;
            }
        }
        let cuts = StepScope::cuts();
        let r = face::mesh_face(body, f, &edges.params, &edges.virt, &edges.ssi, edges.cuts[f.idx()], tol);
        #[cfg(not(target_arch = "wasm32"))]
        if let (Err(e), true) = (&r, std::env::var("CK_TESS_DBG").is_ok()) {
            eprintln!("tessellate: face {} dropped: {e}", body.face_id_str(f));
        }
        if let Err(e) = &r {
            why.insert(outs.len(), e.clone());
        }
        let reason: Option<Rc<str>> = r.as_ref().err().map(|e| Rc::from(e.as_str()));
        let out = r.ok().map(|fm| Rc::new(assemble_face(body, f, fm)));
        // a face whose refinement a caller's limit on time or steps cut short is coarser than the face meshed without one: not kept
        // (asked without counting work or reading the clock, so that asking changes nothing)
        if let (Some(k), false) = (key, ck_core::budget::ran_out() || cuts != StepScope::cuts()) {
            FACE_CACHE.with(|c| c.borrow_mut().put(k, out.clone(), reason));
        }
        outs.push(out);
    }
    let mut mesh = assemble(&outs);
    mesh.notes.extend(narrow_notes);
    for (wi, o) in outs.iter().enumerate() {
        if let Some(o) = o {
            if o.mesh.open {
                mesh.notes.push((wi, "boundary graph has an unclosed loop (odd-degree vertex)".to_string()));
            }
            if o.mesh.unrecovered > 0 {
                mesh.notes.push((wi, format!("{} trim segments not recovered", o.mesh.unrecovered)));
            }
        }
    }
    mesh.failed_why = mesh.failed.iter().map(|i| why.get(i).cloned().unwrap_or_default()).collect();
    let faces = outs.iter().map(|o| o.as_ref().map(|o| o.mesh.clone())).collect();
    Tess { tol: Some(*tol), edges, mesh, faces }
}

/// `body_mesh(&Body, tol)`: the wire mesh only.
pub fn body_mesh(body: &Body, tol: &Tol) -> Mesh {
    tessellate_with(body, tol).mesh
}

fn push3(v: &mut Vec<f32>, p: Vec3) {
    v.push(p.x as f32);
    v.push(p.y as f32);
    v.push(p.z as f32);
}

/// One face's contribution to the display mesh (everything but the wire face index): the triangulation and its
/// f32 buffers. Depends only on the face's own geometry, so it is what the face cache stores.
#[derive(Debug)]
pub struct FaceOut {
    pub mesh: Rc<FaceMesh>,
    pub positions: Vec<f32>,
    pub normals: Vec<f32>,
    pub mids: Vec<f32>,
    pub silhouette: Vec<f32>,
}

impl FaceOut {
    pub fn num_tris(&self) -> usize {
        self.mesh.tris.len()
    }
    fn bytes(&self) -> usize {
        let fm = &self.mesh;
        4 * (self.positions.len() + self.normals.len() + self.mids.len() + self.silhouette.len())
            + fm.uv.len() * 16
            + fm.pts.len() * 24
            + fm.nrm.len() * 24
            + fm.tris.len() * 12
            + 256
    }
}

fn assemble(outs: &[Option<Rc<FaceOut>>]) -> Mesh {
    let mut m = Mesh::default();
    let n: usize = outs.iter().flatten().map(|o| o.num_tris()).sum();
    m.positions.reserve(9 * n);
    m.normals.reserve(9 * n);
    m.mids.reserve(9 * n);
    m.tri_face.reserve(n);
    for (wi, o) in outs.iter().enumerate() {
        let Some(o) = o else {
            m.failed.push(wi);
            continue;
        };
        m.positions.extend_from_slice(&o.positions);
        m.normals.extend_from_slice(&o.normals);
        m.mids.extend_from_slice(&o.mids);
        m.silhouette.extend_from_slice(&o.silhouette);
        m.tri_face.resize(m.tri_face.len() + o.num_tris(), wi as i32);
    }
    m
}

fn assemble_face(body: &Body, f: FaceId, fm: FaceMesh) -> FaceOut {
    let mut m = Mesh::default();
    let face = body.face(f);
    let surf = &face.surface;
    let planar = matches!(surf, ck_geom::surface::Surface::Plane { .. });
    let cut = |uv: Vec2| -> Vec2 {
        // the same wrap the vertex normals use: the far copy of a strip point evaluates at the near edge
        let mut e = uv;
        if let Some((c, p)) = fm.win[0] {
            if e.x >= c + p {
                e.x -= p;
            }
        }
        if let Some((c, p)) = fm.win[1] {
            if e.y >= c + p {
                e.y -= p;
            }
        }
        e
    };
    let mut fnorm: Vec<Vec3> = Vec::with_capacity(fm.tris.len());
    for t in &fm.tris {
        let (a, b, c) = (t[0] as usize, t[1] as usize, t[2] as usize);
        for &k in &[a, b, c] {
            push3(&mut m.positions, fm.pts[k]);
            push3(&mut m.normals, fm.nrm[k]);
        }
        for &(i, j) in &[(a, b), (b, c), (c, a)] {
            let mid = if planar {
                Vec3::ZERO
            } else {
                let uv = cut((fm.uv[i] + fm.uv[j]) * 0.5);
                let nm = FaceMesh::outward(surf, face.sense, uv);
                nm - (fm.nrm[i] + fm.nrm[j]) * 0.5
            };
            push3(&mut m.mids, mid);
        }
        // facet normals come from the f32 display positions (pinned: oracle silhouette normals)
        let r = |p: Vec3| Vec3::new(p.x as f32 as f64, p.y as f32 as f64, p.z as f32 as f64);
        fnorm.push((r(fm.pts[b]) - r(fm.pts[a])).cross(r(fm.pts[c]) - r(fm.pts[a])).normalize());
    }
    if !planar {
        // silhouette candidates: same-face edges welded by position, strictly convex
        let key = |p: Vec3| (p.x.to_bits(), p.y.to_bits(), p.z.to_bits());
        let mut seen: HashMap<((u64, u64, u64), (u64, u64, u64)), usize> = HashMap::default();
        for (ti, t) in fm.tris.iter().enumerate() {
            for k in 0..3 {
                let (ia, ib) = (t[k] as usize, t[(k + 1) % 3] as usize);
                let (pa, pb) = (fm.pts[ia], fm.pts[ib]);
                let (ka, kb) = (key(pa), key(pb));
                if ka == kb {
                    continue;
                }
                // the earlier triangle stored this edge in its own (opposite) direction
                if let Some(&tj) = seen.get(&(kb, ka)) {
                    let (n1, n2) = (fnorm[tj], fnorm[ti]);
                    let opp = fm.pts[t[(k + 2) % 3] as usize];
                    let a0 = fm.pts[fm.tris[tj][0] as usize];
                    let s = n1.dot(opp - a0);
                    if s < 0.0 && n1 != n2 {
                        push3(&mut m.silhouette, pa);
                        push3(&mut m.silhouette, pb);
                        push3(&mut m.silhouette, n1);
                        push3(&mut m.silhouette, n2);
                    }
                } else {
                    seen.insert((ka, kb), ti);
                }
            }
        }
    }
    FaceOut { mesh: Rc::new(fm), positions: m.positions, normals: m.normals, mids: m.mids, silhouette: m.silhouette }
}

// ------------------------------------------------------------------------------------------------ face cache

/// Everything `mesh_face` reads for face `f`, as the exact bits of its inputs: equal keys mean an identical triangulation.
/// Every variable-length part is prefixed with its length, so two different inputs never give the same words.
#[derive(Clone)]
struct FaceKey {
    /// hash of `words`, computed once (the std slice hash feeds the map's hasher byte by byte)
    h: u64,
    words: Rc<[u64]>,
}

impl PartialEq for FaceKey {
    fn eq(&self, o: &FaceKey) -> bool {
        self.h == o.h && (Rc::ptr_eq(&self.words, &o.words) || self.words == o.words)
    }
}
impl Eq for FaceKey {}
impl std::hash::Hash for FaceKey {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        state.write_u64(self.h);
    }
}
impl FaceKey {
    fn new(words: Vec<u64>) -> FaceKey {
        let mut h = 0x9e37_79b9_7f4a_7c15u64 ^ words.len() as u64;
        for &w in &words {
            h = (h.rotate_left(5) ^ w).wrapping_mul(0x517c_c1b7_2722_0a95);
        }
        FaceKey { h, words: words.into() }
    }
}

use ck_topo::facekey::{key_curve2, key_f64s, key_surface};

fn face_key(body: &Body, f: FaceId, edges: &EdgeSampling, tol: &Tol) -> FaceKey {
    let mut k: Vec<u64> = Vec::with_capacity(256);
    let face = body.face(f);
    key_surface(&mut k, &face.surface);
    let cuts = edges.cuts[f.idx()];
    let cut = |c: Option<f64>| [c.is_some() as u64, c.map_or(0, f64::to_bits)];
    k.push(face.sense as u64);
    k.extend(cut(cuts.u));
    k.extend(cut(cuts.v));
    k.extend([tol.chord.to_bits(), tol.angle.to_bits()]);
    for &l in &face.loops {
        let lp = body.lp(l);
        if !lp.alive {
            continue;
        }
        k.push(u64::MAX);
        for &c in &lp.coedges {
            let ce = body.coedge(c);
            if !ce.alive {
                continue;
            }
            let e = ce.edge;
            let ed = body.edge(e);
            k.extend([ce.rev as u64 | (body.is_seam(e) as u64) << 1, edges.virt[e.idx()].0 as u64 | (edges.virt[e.idx()].1 as u64) << 1]);
            ed.curve.push_key(&mut k);
            key_curve2(&mut k, &ce.pcurve);
            k.extend([ed.t0.to_bits(), ed.t1.to_bits(), edges.ssi[e.idx()].to_bits()]);
            key_f64s(&mut k, &edges.params[e.idx()]);
            for p in [body.vertex(body.coedge_start(c)).p, body.vertex(body.coedge_end(c)).p] {
                k.extend([p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]);
            }
        }
    }
    FaceKey::new(k)
}

/// Byte cap of the per-thread face cache.
pub const FACE_CACHE_CAP: usize = 128 << 20;

#[derive(Default, Clone, Copy, Debug)]
pub struct FaceCacheStats {
    pub lookups: u64,
    pub hits: u64,
    pub entries: usize,
    pub bytes: usize,
    pub evicted: u64,
}

/// A cached face: its mesh (`None`: it did not mesh, for the reason given) and its last-used tick.
type FaceEntry = (Option<Rc<FaceOut>>, u64, Option<Rc<str>>);

struct FaceCache {
    map: HashMap<FaceKey, FaceEntry>,
    /// last_used tick -> key, oldest first
    lru: BTreeMap<u64, FaceKey>,
    tick: u64,
    bytes: usize,
    cap: usize,
    stats: FaceCacheStats,
}

impl Default for FaceCache {
    fn default() -> Self {
        FaceCache { map: HashMap::default(), lru: BTreeMap::new(), tick: 0, bytes: 0, cap: FACE_CACHE_CAP, stats: FaceCacheStats::default() }
    }
}

impl FaceCache {
    fn get(&mut self, k: &FaceKey) -> Option<(Option<Rc<FaceOut>>, Option<Rc<str>>)> {
        self.stats.lookups += 1;
        self.tick += 1;
        let t = self.tick;
        let e = self.map.get_mut(k)?;
        self.lru.remove(&e.1);
        e.1 = t;
        self.lru.insert(t, k.clone());
        self.stats.hits += 1;
        Some((e.0.clone(), e.2.clone()))
    }
    fn put(&mut self, k: FaceKey, v: Option<Rc<FaceOut>>, why: Option<Rc<str>>) {
        if self.map.contains_key(&k) {
            return;
        }
        self.tick += 1;
        self.bytes += k.words.len() * 8 + v.as_ref().map_or(64, |o| o.bytes());
        self.lru.insert(self.tick, k.clone());
        self.map.insert(k, (v, self.tick, why));
        while self.bytes > self.cap && self.map.len() > 1 {
            let Some((&t, _)) = self.lru.iter().next() else { break };
            let key = self.lru.remove(&t).unwrap();
            if let Some((o, _, _)) = self.map.remove(&key) {
                self.bytes -= key.words.len() * 8 + o.as_ref().map_or(64, |o| o.bytes());
                self.stats.evicted += 1;
            }
        }
    }
}

thread_local! {
    static FACE_CACHE: RefCell<FaceCache> = RefCell::new(FaceCache::default());
}

pub fn face_cache_stats() -> FaceCacheStats {
    FACE_CACHE.with(|c| {
        let c = c.borrow();
        FaceCacheStats { entries: c.map.len(), bytes: c.bytes, ..c.stats }
    })
}

pub fn set_face_cache_cap(cap: usize) {
    FACE_CACHE.with(|c| c.borrow_mut().cap = cap);
}

pub fn clear_face_cache() {
    FACE_CACHE.with(|c| {
        let mut c = c.borrow_mut();
        c.map.clear();
        c.lru.clear();
        c.bytes = 0;
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_mesh_bbox() {
        assert!(Mesh::default().bbox().is_none());
    }

    /// A face that a limit on the steps left coarse is not what the next one without the limit gets.
    #[test]
    fn a_mesh_cut_short_is_not_remembered() {
        use ck_topo::make::{Profile, ProfileLoop, ProfileRegion, ProfileSeg};
        let fr = ck_geom::Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
        let half = ProfileLoop::new(vec![
            ProfileSeg::arc("e1", ck_geom::Vec2::ZERO, ck_geom::Vec2::new(0.0, -50.0), ck_geom::Vec2::new(0.0, 50.0)),
            ProfileSeg::line("e2", ck_geom::Vec2::new(0.0, 50.0), ck_geom::Vec2::new(0.0, -50.0)),
        ]);
        let ball = ck_topo::make::revolve::revolve("F1", &Profile::new(fr, vec![ProfileRegion { outer: half, holes: vec![] }]), Vec3::ZERO, Vec3::Y, 0.0, std::f64::consts::TAU).unwrap();
        let tol = Tol::new(0.01, 0.5);
        let tris = |memo: bool| tessellate_impl(&ball, &tol, None, memo).mesh.tri_face.len();
        let free = tris(false);
        clear_face_cache();
        let cuts = StepScope::cuts();
        let cut = {
            let _steps = StepScope::start(200_000);
            tris(true)
        };
        assert!(cuts != StepScope::cuts() && cut < free, "{cut} of {free} triangles");
        assert_eq!(tris(true), free);
    }

    /// Once a caller's time limit has run out, the refinement of a face stops (a blend's joint guard meshes the large faces
    /// beside a round, and one such face kept a refused fillet's size-search trial running for seconds past its limit);
    /// without a limit the mesh is the same as ever.
    #[test]
    fn refinement_stops_at_a_spent_time_limit() {
        use ck_core::budget::{self, Scope, Which};
        use ck_topo::make::{Profile, ProfileLoop, ProfileRegion, ProfileSeg};
        let fr = ck_geom::Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
        let half = ProfileLoop::new(vec![
            ProfileSeg::arc("e1", ck_geom::Vec2::ZERO, ck_geom::Vec2::new(0.0, -50.0), ck_geom::Vec2::new(0.0, 50.0)),
            ProfileSeg::line("e2", ck_geom::Vec2::new(0.0, 50.0), ck_geom::Vec2::new(0.0, -50.0)),
        ]);
        let ball = ck_topo::make::revolve::revolve("F1", &Profile::new(fr, vec![ProfileRegion { outer: half, holes: vec![] }]), Vec3::ZERO, Vec3::Y, 0.0, std::f64::consts::TAU).unwrap();
        let tol = Tol::new(0.002, 0.5);
        let tris = |t: &Tess| t.mesh.tri_face.len();
        let free = tris(&tessellate_with(&ball, &tol));
        // (a clock that moves 1 ms per reading, on this test's thread only, and a limit already passed)
        thread_local! { static T: std::cell::Cell<f64> = const { std::cell::Cell::new(0.0) }; }
        budget::set_clock(|| T.with(|t| { t.set(t.get() + 1.0); t.get() }));
        assert_eq!(tris(&tessellate_with(&ball, &tol)), free, "a clock alone changes nothing");
        let _limit = Scope::start(Which::Feature, Some(0.5));
        assert!(budget::expired());
        let cut = tris(&tessellate_with(&ball, &tol));
        assert!(cut * 4 < free, "{cut} triangles under a spent limit, {free} without");
    }

    #[test]
    fn plane_circles_min_gap_matches_naive() {
        use ck_geom::Vec3;
        let naive = |items: &[(EdgeId, Vec3, f64)], e: EdgeId, c: Vec3, re: f64| -> f64 {
            let mut h = f64::INFINITY;
            for &(e2, o2, r2) in items {
                if e2 == e {
                    continue;
                }
                let gap = (re - r2).abs() - (c - o2).len();
                if gap > 0.0 {
                    h = h.min(gap);
                }
            }
            h
        };
        // Uniform radii (20 holes): must always be INF
        let mut items_u = Vec::new();
        for i in 0..20usize {
            items_u.push((EdgeId(i as u32), Vec3::new((i % 5) as f64 * 4.0, (i / 5) as f64 * 4.0, 0.0), 1.0));
        }
        let pc_u = PlaneCircles {
            items: items_u.iter().map(|&(e, o, r)| (o.x - r, e, o, r)).collect(),
            uniform_r: true,
        };
        for &(e, o, r) in &items_u {
            assert_eq!(pc_u.min_gap(e, o, r), naive(&items_u, e, o, r));
        }
        // Mixed radii (>= 16 circles, triggering sorted x-sweep): outer ring, concentric, offset, and tangent-boundary
        let mut items_m = Vec::new();
        items_m.push((EdgeId(0), Vec3::new(0.0, 0.0, 0.0), 20.0));
        items_m.push((EdgeId(1), Vec3::new(0.0, 0.0, 0.0), 19.99));
        items_m.push((EdgeId(2), Vec3::new(5.0, 0.0, 0.0), 15.0)); // |20-15| == dist(5) -> gap == 0
        items_m.push((EdgeId(3), Vec3::new(4.999, 0.0, 0.0), 15.0)); // gap == 0.001
        for i in 4..30usize {
            items_m.push((EdgeId(i as u32), Vec3::new((i as f64) * 3.0 - 40.0, ((i * 7) % 11) as f64, 0.0), 0.5 + (i % 4) as f64 * 0.25));
        }
        let mut sorted: Vec<_> = items_m.iter().map(|&(e, o, r)| (o.x - r, e, o, r)).collect();
        sorted.sort_by(|a, b| a.0.total_cmp(&b.0));
        let pc_m = PlaneCircles { items: sorted, uniform_r: false };
        for &(e, o, r) in &items_m {
            assert_eq!(pc_m.min_gap(e, o, r).to_bits(), naive(&items_m, e, o, r).to_bits());
        }
    }
}
