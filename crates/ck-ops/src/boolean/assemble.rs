//! Assemble (ck-ops/src/boolean/assemble.rs): walk fragment loops in each
//! imprinted face, select fragments by operation, merge coincident
//! same-facing fragments, and build the result `Body`.
//!
//! Loop walk: half-edges = boundary pieces (one direction) + inner cut
//! edges (both directions); at every vertex the next half-edge is the
//! first one clockwise (about the outward normal) from the reversed
//! incoming direction, so every cycle has its face on the left (ck-topo
//! convention: loops CCW about the outward normal). Cycles with positive
//! oriented uv area are outer loops; negative ones are holes, assigned to
//! the smallest containing outer loop.
//!
//! Oracle-pinned output conventions (probes box−cylinder through/blind,
//! slot split, box∪box overlapping/flush; see boolean/README notes in
//! mod.rs):
//! - face order: A untouched, A modified, B untouched, B modified, then
//!   faces created by merging coincident fragments (`F2.C0` of a flush
//!   union comes last);
//! - a face split into k > 1 kept fragments gets `~1..~k`, numbered by
//!   lexicographic (x, y, z) order of the fragment centroid (GUESS: fits
//!   all probes; listed order = walk order, e.g. `F2.S.e3~2` before `~1`);
//! - edges are numbered in face-walk order of the output faces.
//!   GUESS/known mismatch: the oracle numbers kept whole edges first, then
//!   split pieces, then new intersection edges, per face group.

use super::classify::{in_loops, in_polygon, loop_polygon, loop_u_advance, outward, poly_area, Class, Solid};
use super::imprint::{ArrFace, Arrangement};
use super::Op;
use crate::intersect::ss::{self, SsResult};
use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::pcurve::{exact_pcurve_over, pcurve_of, pcurve_of_dense};
use ck_geom::surface::Surface;
use ck_geom::{Vec2, Vec3};
use ck_topo::body::{Body, CoedgeId, EdgeId, FaceName, VertexId};
use std::f64::consts::TAU;

/// Directed arrangement edge.
pub type He = (usize, bool);

/// One fragment of an imprinted face: loops of directed arrangement edges
/// (first = outer).
#[derive(Debug, Clone, PartialEq)]
pub struct Fragment {
    /// index into `Arrangement::faces`
    pub af: usize,
    pub loops: Vec<Vec<He>>,
    /// position of the first original boundary piece it contains
    pub order: usize,
    /// the whole original face (untouched)
    pub whole: bool,
    pub class: Option<Class>,
}

fn he_start(arr: &Arrangement, h: He) -> usize {
    let e = &arr.edges[h.0];
    if h.1 {
        e.v1
    } else {
        e.v0
    }
}
fn he_end(arr: &Arrangement, h: He) -> usize {
    let e = &arr.edges[h.0];
    if h.1 {
        e.v0
    } else {
        e.v1
    }
}
fn he_params(arr: &Arrangement, h: He) -> (f64, f64) {
    let e = &arr.edges[h.0];
    if h.1 {
        (e.t1, e.t0)
    } else {
        (e.t0, e.t1)
    }
}

/// Chord direction leaving the start of `h`.
fn he_out_dir(arr: &Arrangement, h: He) -> Vec3 {
    let e = &arr.edges[h.0];
    let (ta, tb) = he_params(arr, h);
    let p0 = e.curve.eval(ta);
    let d = e.curve.deriv(ta) * (tb - ta).signum();
    // chord over 0.1% of the piece: equals the tangent to O(1e-3 rad) and
    // still orders curves that are tangent at the vertex
    let p1 = e.curve.eval(ta + (tb - ta) * 1e-3);
    (p1 - p0).try_normalize().unwrap_or_else(|| d.normalize())
}

fn pieces<'a>(arr: &'a Arrangement, l: &[He]) -> Vec<(&'a Curve, f64, f64)> {
    l.iter()
        .map(|&h| {
            let (a, b) = he_params(arr, h);
            (&arr.edges[h.0].curve, a, b)
        })
        .collect()
}

/// Walk cycles over `hes` on (surface, sense).
pub fn walk(arr: &Arrangement, s: &Surface, sense: bool, hes: &[He]) -> Vec<Vec<He>> {
    let n = hes.len();
    let mut outs: std::collections::BTreeMap<usize, Vec<usize>> = Default::default();
    for (i, &h) in hes.iter().enumerate() {
        outs.entry(he_start(arr, h)).or_default().push(i);
    }
    let mut used = vec![false; n];
    let mut cycles = vec![];
    for start in 0..n {
        if used[start] {
            continue;
        }
        let mut cyc = vec![];
        let mut cur = start;
        let mut ok = false;
        for _ in 0..=n {
            used[cur] = true;
            cyc.push(hes[cur]);
            let h = hes[cur];
            let v = he_end(arr, h);
            let cands = outs.get(&v).cloned().unwrap_or_default();
            let p = arr.verts[v];
            let nrm = outward(s, sense, p);
            // reversed incoming direction
            let rin = he_out_dir(arr, (h.0, !h.1));
            let e1 = (rin - nrm * nrm.dot(rin)).try_normalize().unwrap_or(rin);
            let mut best: Option<(f64, usize)> = None;
            let mut best_unused: Option<(f64, usize)> = None;
            for &k in &cands {
                let g = hes[k];
                let d = he_out_dir(arr, g);
                let dp = (d - nrm * nrm.dot(d)).try_normalize().unwrap_or(d);
                let ccw = nrm.dot(e1.cross(dp)).atan2(e1.dot(dp));
                let mut cw = (-ccw).rem_euclid(TAU);
                if g.0 == h.0 && g.1 != h.1 || cw < 1e-9 {
                    cw += TAU; // twin / same direction: last resort
                }
                if best.is_none_or(|b| cw < b.0) {
                    best = Some((cw, k));
                }
                // Near-backtrack candidates (cw within 0.05 rad of a full turn) are the "last
                // resort" in disguise; the twin/same-direction bump above only catches exact
                // ones. Substituting one turns a straight continuation into a degenerate loop.
                if !used[k] && cw < TAU - 0.05 && best_unused.is_none_or(|b| cw < b.0) {
                    best_unused = Some((cw, k));
                }
            }
            let Some((_, nx)) = best else { break };
            if nx == start {
                ok = true;
                break;
            }
            // A face walk must use each directed half-edge once. At a degenerate vertex (nearly
            // tangent curves, the blade rail) the first-clockwise pick can be an edge an earlier
            // cycle already took; take the nearest unused genuine edge instead of dropping the
            // chain. A backtrack (twin / same direction, cw >= TAU) is never a substitute: it is
            // the "last resort" the walk would rather revisit an edge than take, and substituting
            // it turns a straight continuation into a degenerate loop. When no genuine unused
            // candidate exists, break as HEAD does and drop the chain.
            let nx = if used[nx] {
                match best_unused {
                    Some((_, k)) => k,
                    _ => break,
                }
            } else {
                nx
            };
            cur = nx;
        }
        if ok {
            cycles.push(cyc);
        }
    }
    cycles
}

/// Group cycles into fragments (outer + holes).
pub fn group(arr: &Arrangement, s: &Surface, sense: bool, cycles: Vec<Vec<He>>) -> Vec<Vec<Vec<He>>> {
    let sg = if sense { 1.0 } else { -1.0 };
    // A seam-only cycle (a revolved sphere's meridian, every half-edge walked
    // both ways) is the outer boundary of the face's whole parameter domain; as
    // sampled it is a zero-area spike, so it would never host the circles that
    // cut the sphere (the cap and the rest would merge into one fragment).
    let ((du0, du1), (dv0, dv1)) = s.domain();
    let whole = [du0, du1, dv0, dv1].iter().all(|x| x.is_finite());
    let seam_cycle = |c: &Vec<He>| whole && !c.is_empty() && c.iter().all(|&(e, r)| c.contains(&(e, !r)));
    let polys: Vec<Vec<Vec2>> = cycles
        .iter()
        .map(|c| {
            if seam_cycle(c) {
                vec![Vec2::new(du0, dv0), Vec2::new(du1, dv0), Vec2::new(du1, dv1), Vec2::new(du0, dv1)]
            } else {
                loop_polygon(s, &pieces(arr, c), sense)
            }
        })
        .collect();
    let areas: Vec<f64> = polys.iter().zip(&cycles).map(|(p, c)| if seam_cycle(c) { poly_area(p).abs() } else { poly_area(p) * sg }).collect();
    super::bool_dbg!("group: {} cycles, areas {:?}", cycles.len(), areas);
    for (i, c) in cycles.iter().enumerate() {
        super::bool_dbg!("group:   cycle {i} area {:.6}: {:?}", areas[i], c);
        #[cfg(not(target_arch = "wasm32"))]
        {
            static BOOL_DBG: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
            if *BOOL_DBG.get_or_init(|| std::env::var("CK_BOOL_DBG").is_ok()) {
                let pl = &polys[i];
                let step = (pl.len() / 14).max(1);
                let pts: Vec<(f64, f64)> = pl.iter().step_by(step).map(|q| ((q.x * 1e3).round() / 1e3, (q.y * 1e3).round() / 1e3)).collect();
                super::bool_dbg!("group:   cycle {i} polygon ({} pts): {:?}", pl.len(), pts);
                let pcs = pieces(arr, c);
                let adv = super::classify::loop_u_advance(s, &pcs, sense);
                super::bool_dbg!("group:   cycle {i} advance {:.4} first {:?} last {:?}", adv, pl.first(), pl.last());
                for (k, h) in c.iter().enumerate() {
                    let (cv, ta, tb) = pcs[k];
                    let (ua, ub) = (s.closest_param(cv.eval(ta)), s.closest_param(cv.eval(tb)));
                    super::bool_dbg!("group:     he {:?} t[{:.3},{:.3}] uv {:?} -> {:?}", h, ta, tb, ua, ub);
                }
            }
        }
    }
    let mut frags: Vec<Vec<Vec<He>>> = vec![];
    let mut outer_of: Vec<usize> = vec![]; // cycle index of each fragment's outer
    for (i, c) in cycles.iter().enumerate() {
        if areas[i] > 0.0 {
            frags.push(vec![c.clone()]);
            outer_of.push(i);
        }
    }
    // On a surface closed in neither direction a point outside an outer polygon's box is outside the polygon: the box test
    // goes first (a plate's face holding the 10000 holes of a 100 x 100 pattern ran the polygon test of every hole against
    // every one of the 10000 hole discs, a quadratic 150 s).
    let flat = s.periods() == (None, None) && super::classify::closed_u_span(s).is_none() && super::classify::closed_v_span(s).is_none();
    let boxes: Vec<(Vec2, Vec2)> = polys
        .iter()
        .map(|p| p.iter().fold((Vec2::new(f64::INFINITY, f64::INFINITY), Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY)), |(lo, hi), q| (Vec2::new(lo.x.min(q.x), lo.y.min(q.y)), Vec2::new(hi.x.max(q.x), hi.y.max(q.y)))))
        .collect();
    let in_box = |o: usize, q: Vec2| {
        let (lo, hi) = boxes[o];
        // (a NaN box or point keeps the polygon test)
        !flat || !(q.x < lo.x || q.y < lo.y || q.x > hi.x || q.y > hi.y)
    };
    let outer_bvh = if flat && outer_of.len() >= 32 {
        let obs: Vec<crate::bvh::Aabb> = outer_of
            .iter()
            .map(|&o| {
                let (lo, hi) = boxes[o];
                crate::bvh::Aabb::new(Vec3::new(lo.x, lo.y, -1.0), Vec3::new(hi.x, hi.y, 1.0))
            })
            .collect();
        Some(crate::bvh::Bvh::build(&obs))
    } else {
        None
    };
    for (i, c) in cycles.iter().enumerate() {
        if areas[i] > 0.0 {
            continue;
        }
        // probe just on the material side of the hole's first segment
        // (left about the outward normal); a vertex of the hole itself is
        // ambiguous against an outer with the same boundary (its twin disk)
        let (p0, p1) = (polys[i][0], polys[i][1 % polys[i].len()]);
        let d = (p1 - p0).normalize();
        let size = polys[i].iter().fold(0.0f64, |m, q| m.max(q.dist(p0))).max(1e-9);
        let probe = (p0 + p1) * 0.5 + d.perp() * (sg * 1e-6 * size);
        let host = if let Some(ref bvh) = outer_bvh {
            if probe.x.is_finite() && probe.y.is_finite() {
                let qbox = crate::bvh::Aabb::new(Vec3::new(probe.x, probe.y, 0.0), Vec3::new(probe.x, probe.y, 0.0));
                bvh.query_box(&qbox)
                    .into_iter()
                    .filter(|&k| {
                        let o = outer_of[k];
                        in_box(o, probe) && in_polygon(s, probe, &polys[o])
                    })
                    .min_by(|&a, &b| areas[outer_of[a]].total_cmp(&areas[outer_of[b]]))
            } else {
                outer_of
                    .iter()
                    .enumerate()
                    .filter(|(_, &o)| in_box(o, probe) && in_polygon(s, probe, &polys[o]))
                    .min_by(|a, b| areas[*a.1].total_cmp(&areas[*b.1]))
                    .map(|(k, _)| k)
            }
        } else {
            outer_of
                .iter()
                .enumerate()
                .filter(|(_, &o)| in_box(o, probe) && in_polygon(s, probe, &polys[o]))
                .min_by(|a, b| areas[*a.1].total_cmp(&areas[*b.1]))
                .map(|(k, _)| k)
        };
        match host {
            Some(k) => frags[k].push(c.clone()),
            None if !frags.is_empty() => frags[0].push(c.clone()), // GUESS fallback
            None => frags.push(vec![c.clone()]),
        }
    }
    frags
}

/// Fragments of arrangement face `fi`.
#[inline(never)]
pub fn fragments(arr: &Arrangement, fi: usize) -> Vec<Fragment> {
    let af = &arr.faces[fi];
    if !af.touched() {
        return vec![Fragment { af: fi, loops: af.bound.clone(), order: 0, whole: true, class: None }];
    }
    let mut hes: Vec<He> = af.bound.iter().flatten().copied().collect();
    // inner edges, minus dangling ones
    let mut inner = af.inner.clone();
    loop {
        let mut deg: std::collections::HashMap<usize, usize> = Default::default();
        for &h in &hes {
            *deg.entry(he_start(arr, h)).or_default() += 1;
            *deg.entry(he_end(arr, h)).or_default() += 1;
        }
        for &e in &inner {
            *deg.entry(arr.edges[e].v0).or_default() += 2;
            *deg.entry(arr.edges[e].v1).or_default() += 2;
        }
        let before = inner.len();
        inner.retain(|&e| {
            let ed = &arr.edges[e];
            let keep = ed.v0 == ed.v1 || (deg[&ed.v0] > 2 && deg[&ed.v1] > 2);
            if !keep {
                let (p0, p1) = (arr.verts[ed.v0], arr.verts[ed.v1]);
                let near = |v: usize| {
                    let p = arr.verts[v];
                    arr.verts.iter().enumerate().filter(|(i, _)| *i != v).map(|(i, q)| (q.dist(p), i)).fold((f64::INFINITY, 0), |a, b| if b.0 < a.0 { b } else { a })
                };
                super::bool_dbg!(
                    "face {fi}: dangling inner edge {e} dropped (v{} {:?} deg {} nearest {:?}; v{} {:?} deg {} nearest {:?})",
                    ed.v0, p0, deg[&ed.v0], near(ed.v0), ed.v1, p1, deg[&ed.v1], near(ed.v1)
                );
            }
            keep
        });
        if inner.len() == before {
            break;
        }
    }
    if inner.is_empty() {
        // only boundary edges split: still the whole face, at its own
        // position in the edge walk (oracle bracket prefix 8: F2.C1, whose
        // C1|S.e9 / C1|S.e8 edges a coplanar gusset splits, keeps #6..#11)
        return vec![Fragment { af: fi, loops: af.bound.clone(), order: 0, whole: true, class: None }];
    }
    for &e in &inner {
        hes.push((e, false));
        hes.push((e, true));
    }
    let cycles = walk(arr, &af.surface, af.sense, &hes);
    let groups = group(arr, &af.surface, af.sense, cycles);
    let flat: Vec<He> = af.bound.iter().flatten().copied().collect();
    let mut out: Vec<Fragment> = groups
        .into_iter()
        .enumerate()
        .map(|(k, loops)| {
            let order = loops.iter().flatten().filter_map(|h| flat.iter().position(|x| x == h)).min().unwrap_or(usize::MAX / 2 + k);
            Fragment { af: fi, loops, order, whole: false, class: None }
        })
        .collect();
    out.sort_by_key(|f| f.order);
    // rotate each loop to start at its first original boundary piece
    for f in &mut out {
        for l in &mut f.loops {
            if let Some((pos, _)) =
                l.iter().enumerate().filter_map(|(i, h)| flat.iter().position(|x| x == h).map(|p| (i, p))).min_by_key(|x| x.1)
            {
                l.rotate_left(pos);
            }
        }
    }
    out
}

/// [`sample_point`] of a whole (untouched) face, memoised by the exact content of everything it reads: the
/// surface and sense, and per loop the directed pieces (curve, range, end vertices; repeated edges by their
/// first position). An untouched face reaches the next boolean of a chain with the same edges, so it is
/// sampled once (its uv polygons are the costly part); a split fragment is sampled as before.
fn sample_point_whole(arr: &Arrangement, f: &Fragment) -> Option<(Vec3, Vec3)> {
    if !f.whole {
        return sample_point(arr, f);
    }
    thread_local! {
        static MEMO: std::cell::RefCell<ck_core::memo::Memo<Option<(Vec3, Vec3)>>> = std::cell::RefCell::new(ck_core::memo::Memo::new(1 << 20));
    }
    let af = &arr.faces[f.af];
    let mut key = Vec::with_capacity(64);
    af.surface.push_key(&mut key);
    key.extend([af.sense as u64, f.loops.len() as u64]);
    let mut seen: Vec<usize> = vec![];
    for l in &f.loops {
        key.push(l.len() as u64);
        for &(e, rev) in l {
            match seen.iter().position(|&x| x == e) {
                Some(i) => key.push((i as u64) << 2 | 2 | rev as u64),
                None => {
                    key.push((seen.len() as u64) << 2 | rev as u64);
                    seen.push(e);
                    let ed = &arr.edges[e];
                    ed.curve.push_key(&mut key);
                    key.extend([ed.t0.to_bits(), ed.t1.to_bits()]);
                    ck_geom::curve::push_vec3(&mut key, arr.verts[ed.v0]);
                    ck_geom::curve::push_vec3(&mut key, arr.verts[ed.v1]);
                }
            }
        }
    }
    ck_core::memo::cached(&MEMO, key, || sample_point(arr, f))
}

/// An interior point of the fragment (on its surface) and the outward
/// normal there.
#[inline(never)]
pub fn sample_point(arr: &Arrangement, f: &Fragment) -> Option<(Vec3, Vec3)> {
    sample_point_with(arr, f, &[3e-2, 1e-2, 3e-3, 1e-3, 1e-4, 3e-5, 1e-5, 3e-6, 1e-6])
}

/// A sample point well inside the fragment (offsets of 30 %, 15 % and 7 % of its size from a boundary piece), for a fragment
/// whose ordinary sample fell within the on-surface band of the other body: a thin cap between near-tangent surfaces (solidcore
/// #1382: a cap 5e-5 high) has its ordinary sample a few micrometres off the plane, a point towards its middle is clearly beyond it.
fn sample_point_deep(arr: &Arrangement, f: &Fragment) -> Option<(Vec3, Vec3)> {
    sample_point_with(arr, f, &[0.3, 0.15, 0.07])
}

/// The largest `p.dist(q)` over all pairs of `pts` (0 for none). Points are visited farthest from the middle of their
/// box first, and `|pq| <= |pm| + |qm|` ends the search: a face with thousands of vertices would otherwise cost millions
/// of distances each time it is sampled. The margin is far above the rounding of the three distances, so no pair that
/// could raise the result is left out, and the result is the all-pairs one to the bit.
fn max_pair_dist(pts: &[Vec3]) -> f64 {
    let (mut lo, mut hi) = (Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY), Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY));
    for &p in pts {
        lo = lo.min(p);
        hi = hi.max(p);
    }
    let mid = (lo + hi) * 0.5;
    let mut by_r: Vec<(f64, Vec3)> = pts.iter().map(|&p| (p.dist(mid), p)).collect();
    by_r.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut best = 0.0f64;
    for (i, &(rp, p)) in by_r.iter().enumerate() {
        if (rp + rp) * (1.0 + 1e-12) < best {
            break;
        }
        for &(rq, q) in &by_r[i + 1..] {
            if (rp + rq) * (1.0 + 1e-12) < best {
                break;
            }
            best = best.max(p.dist(q));
        }
    }
    best
}

fn sample_point_with(arr: &Arrangement, f: &Fragment, epss: &[f64]) -> Option<(Vec3, Vec3)> {
    let af = &arr.faces[f.af];
    let s = &af.surface;
    let seam_only = |l: &Vec<He>| l.iter().all(|&(e, r)| l.contains(&(e, !r)));
    if f.loops.iter().all(|l| l.is_empty() || seam_only(l)) {
        // closed surface without boundary (full sphere / torus, or a
        // revolve sphere bounded only by its meridian seam)
        let ((u0, u1), (v0, v1)) = s.domain();
        let (u, v) = (u0 + 0.37 * (u1 - u0), v0 + 0.41 * (v1 - v0));
        let q = s.eval(u, v);
        return Some((q, outward(s, af.sense, q)));
    }
    // A seam-only loop (a revolved sphere's meridian) is the outer boundary of
    // a face that spans its whole parameter domain: as a polygon it is a
    // spike that encloses nothing, so a fragment "whole sphere minus a cap"
    // (seam loop + the cap's circle) would count the CAP as its inside under
    // the even-odd rule. Use the domain rectangle for it.
    let ((du0, du1), (dv0, dv1)) = s.domain();
    let whole = [du0, du1, dv0, dv1].iter().all(|x| x.is_finite());
    let polys: Vec<Vec<Vec2>> = f
        .loops
        .iter()
        .map(|l| {
            if whole && !l.is_empty() && seam_only(l) {
                vec![Vec2::new(du0, dv0), Vec2::new(du1, dv0), Vec2::new(du1, dv1), Vec2::new(du0, dv1)]
            } else {
                loop_polygon(s, &pieces(arr, l), af.sense)
            }
        })
        .collect();
    let polys = super::classify::merge_strip_loops(s, polys);
    let mut cand: Vec<He> = f.loops.iter().find(|l| !l.is_empty() && !seam_only(l)).unwrap_or(&f.loops[0]).clone();
    let len = |h: &He| {
        let e = &arr.edges[h.0];
        e.curve.eval(e.t0).dist(e.curve.eval(e.t1)).max(e.curve.eval(e.t0).dist(e.curve.eval(0.5 * (e.t0 + e.t1))))
    };
    cand.sort_by(|a, b| len(b).total_cmp(&len(a)));
    let all: Vec<Vec3> = f.loops.iter().flatten().map(|h| arr.verts[he_start(arr, *h)]).collect();
    let size = max_pair_dist(&all).max(len(&cand[0]));
    for h in &cand {
        let e = &arr.edges[h.0];
        let (ta, tb) = he_params(arr, *h);
        for frac in [0.5, 0.37, 0.63] {
            let tm = ta + (tb - ta) * frac;
            let pm = e.curve.eval(tm);
            let td = (e.curve.deriv(tm) * (tb - ta).signum()).normalize();
            let n = outward(s, af.sense, pm);
            let left = n.cross(td).normalize();
            // Offsets run down to a few welding tolerances: a fragment can be a thin band (two coaxial cylinders
            // a few micrometres apart split a shared cap into a disc and a ring that wide), narrower than
            // 1e-4 of the fragment's size.
            for &eps in epss {
                if eps < 1e-4 && eps * size < 8.0 * arr.tol {
                    break;
                }
                let q0 = pm + left * (eps * size);
                let (u, v, q) = s.closest_point(q0);
                if !in_loops(s, Vec2::new(u, v), &polys) {
                    continue;
                }
                // keep away from the other boundary pieces
                let near = f.loops.iter().flatten().any(|g| {
                    let ge = &arr.edges[g.0];
                    let thr = eps * size * 0.25;
                    ge.curve.may_be_within(q, thr) && super::imprint::dist_in_range(&ge.curve, (ge.t0, ge.t1), q).1 < thr
                });
                if near {
                    continue;
                }
                return Some((q, outward(s, af.sense, q)));
            }
        }
    }
    // A band thinner than the offsets above can reach (a wall of 1e-4 on a disc of 10): the uv polygons of its loops are a
    // chord's sagitta apart, so the point is taken from the exact curves instead: half way from a point of a boundary piece
    // to the nearest other boundary piece, on the fragment's side.
    for h in &cand {
        let e = &arr.edges[h.0];
        let (ta, tb) = he_params(arr, *h);
        let tm = ta + (tb - ta) * 0.5;
        let pm = e.curve.eval(tm);
        let td = (e.curve.deriv(tm) * (tb - ta).signum()).normalize();
        let left = outward(s, af.sense, pm).cross(td).normalize();
        let mut dmin = f64::INFINITY;
        for g in f.loops.iter().flatten().filter(|g| g.0 != h.0) {
            let ge = &arr.edges[g.0];
            if ge.curve.may_be_within(pm, dmin) {
                dmin = dmin.min(super::imprint::dist_in_range(&ge.curve, (ge.t0, ge.t1), pm).1);
            }
        }
        if !(dmin.is_finite() && dmin > 4.0 * arr.tol) {
            continue;
        }
        let (u, v, q) = s.closest_point(pm + left * (0.5 * dmin));
        let ok = in_loops(s, Vec2::new(u, v), &polys) || {
            // For a thin curved band (e.g. annulus narrower than the polygon chord sagitta), verify `q` against the exact
            // curves: strictly on the interior side of `h` and at least `0.25 * dmin` from every boundary edge of `f`.
            matches!(e.curve, Curve::Circle { .. } | Curve::Ellipse { .. })
                && super::imprint::dist_in_range(&e.curve, (e.t0, e.t1), q).1 >= 0.25 * dmin
                && f.loops
                    .iter()
                    .flatten()
                    .filter(|g| g.0 != h.0)
                    .all(|g| {
                        let ge = &arr.edges[g.0];
                        !ge.curve.may_be_within(q, 0.25 * dmin) || super::imprint::dist_in_range(&ge.curve, (ge.t0, ge.t1), q).1 >= 0.25 * dmin
                    })
        };
        if ok {
            return Some((q, outward(s, af.sense, q)));
        }
    }
    // degenerate loops (a revolve sphere: one meridian seam between two
    // poles): a grid point of the loops' uv box that is inside
    let (mut lo, mut hi) = (Vec2::new(f64::INFINITY, f64::INFINITY), Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY));
    for p in polys.iter().flatten() {
        lo = Vec2::new(lo.x.min(p.x), lo.y.min(p.y));
        hi = Vec2::new(hi.x.max(p.x), hi.y.max(p.y));
    }
    if lo.x.is_finite() && hi.x.is_finite() {
        for (fu, fv) in [(0.37, 0.41), (0.61, 0.53), (0.23, 0.67), (0.5, 0.5)] {
            let uv = Vec2::new(lo.x + (hi.x - lo.x) * fu, lo.y + (hi.y - lo.y) * fv);
            if in_loops(s, uv, &polys) {
                let q = s.eval(uv.x, uv.y);
                return Some((q, outward(s, af.sense, q)));
            }
        }
    }
    None
}

/// Keep / flip decision for a fragment of side `side`.
fn keep(op: Op, side: usize, c: Class) -> Option<bool> {
    use Class::*;
    match (op, side, c) {
        (Op::Union, _, Out) | (Op::Union, 0, OnSame) => Some(false),
        (Op::Intersect, _, In) | (Op::Intersect, 0, OnSame) => Some(false),
        (Op::Cut, 0, Out) | (Op::Cut, 0, OnOpp) => Some(false),
        (Op::Cut, 1, In) => Some(true),
        _ => None,
    }
}

thread_local! {
    /// While set, fragments on one torus count as coincident (merged when they share an edge).
    pub(crate) static MERGE_TORI: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// While set, fragments on one and the same free-form surface (equal values: the pieces of one face, or a blend tool's
    /// face that took that face's surface) count as coincident (merged when they share an edge): a free-form blend whose
    /// tool was cut back to a curved face of the body (blend::freeform `trim_tool_face`).
    pub(crate) static MERGE_SAME: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

fn coincident(a: &Surface, b: &Surface, tol: f64) -> bool {
    if MERGE_SAME.with(|c| c.get()) && matches!(a, Surface::Extrusion { .. } | Surface::BSpline(_)) && a == b {
        return true;
    }
    match (a, b) {
        (Surface::Plane { frame: f }, Surface::Plane { frame: g }) => {
            f.z.cross(g.z).len() < 1e-9 && (g.o - f.o).dot(f.z).abs() <= tol
        }
        // one torus (the surface/surface intersection does not report coincident tori), only while [`MERGE_TORI`] is
        // set: the two fillet tools of one rim arc meeting at a flush end (blend::rim_reflex)
        (Surface::Torus { frame: f, major: ra, minor: rb }, Surface::Torus { frame: g, major: sa, minor: sb }) if MERGE_TORI.with(|c| c.get()) => {
            f.z.cross(g.z).len() < 1e-9 && f.o.dist(g.o) <= tol && (ra - sa).abs() <= tol && (rb - sb).abs() <= tol
        }
        // Screw patches have finite `urange`s: keep each patch on its own `urange` rather than merging them.
        (Surface::Screw { .. }, Surface::Screw { .. }) => false,
        _ => ss::intersect(a, b, None, tol) == SsResult::Coincident,
    }
}

/// Result face before body construction.
#[derive(Debug, Clone)]
pub struct OutFace {
    pub surface: Surface,
    pub sense: bool,
    pub name: FaceName,
    /// [`ck_topo::body::Face::absorbed`] carried forward (member names merged
    /// into this face plus whatever the members had absorbed).
    pub absorbed: Vec<String>,
    pub loops: Vec<Vec<He>>,
    /// output group (0 A untouched, 1 A modified, 2 B untouched, 3 B modified, 4 merged)
    pub group: usize,
    pub key: (usize, usize, usize),
    /// Edge-numbering walk items: (key, loops). Merged faces contribute
    /// their member fragments at the members' own positions (the oracle
    /// numbers edges before merging coincident faces; probe `union`).
    pub walk: Vec<((usize, usize, usize), Vec<Vec<He>>)>,
}

/// The edge is traversed in both directions by one boundary loop of the
/// original face: the seam of a periodic face, wherever `relocate_seams` put it
/// (a seam moved off u = 0 is not recognised by its parameter).
fn bound_twice(af: &super::imprint::ArrFace, e: usize) -> bool {
    af.bound.iter().any(|l| l.contains(&(e, false)) && l.contains(&(e, true)))
}

/// Is arrangement edge `e` the seam (u = 0 / 2π generator) of periodic `s`?
fn is_seam_edge(arr: &Arrangement, s: &Surface, e: usize) -> bool {
    let ed = &arr.edges[e];
    if !matches!(ed.curve, Curve::Line { .. }) || !matches!(s, Surface::Cylinder { .. } | Surface::Cone { .. }) {
        return false;
    }
    [0.25, 0.5, 0.75].iter().all(|&k| {
        let u = s.closest_param(ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k)).0;
        u.min(TAU - u) < 1e-6
    })
}

/// Classify fragments against the other body and select/flip them.
pub fn select(arr: &Arrangement, bodies: [&Body; 2], op: Op) -> Result<Vec<OutFace>, String> {
    select_class_tol(arr, bodies, op, arr.tol)
}

/// [`select`] classifying fragments with `tol` as the "on the other body's surface" band instead of the
/// arrangement's welding tolerance. A blend tool built at a loose welding tolerance whose rolling-ball surface
/// is tangent to the body's faces along the contact curves (the free-form fillet) would otherwise read every
/// sliver fragment near a contact as lying ON the tool.
pub fn select_class_tol(arr: &Arrangement, bodies: [&Body; 2], op: Op, tol: f64) -> Result<Vec<OutFace>, String> {
    let solids = [Solid::new(bodies[0], tol), Solid::new(bodies[1], tol)];
    select_with(arr, true, None, |side, fi, q, n| {
        let c = solids[1 - side].classify_on(q, n, super::classify::exact_surface(&arr.faces[fi].surface));
        (c, keep(op, side, c))
    })
}

/// [`select_class_tol`] for a cut by a free-form blend tool (`bodies[1]`): the tool's faces are fits, so a ray through
/// the corner of its section within `band` of an edge is ambiguous and the next ray decides (see `Solid::ray_band`).
pub fn select_class_tol_ring(arr: &Arrangement, bodies: [&Body; 2], op: Op, tol: f64, band: f64) -> Result<Vec<OutFace>, String> {
    let mut solids = [Solid::new(bodies[0], tol), Solid::new(bodies[1], tol)];
    solids[1].ray_band = band;
    select_with(arr, true, None, |side, fi, q, n| {
        let c = solids[1 - side].classify_on(q, n, super::classify::exact_surface(&arr.faces[fi].surface));
        (c, keep(op, side, c))
    })
}

/// [`select`] as a split-only pass: coincident same-facing fragments are not re-fused
/// (two cone bands on one cone surface whose seams are at different angles must stay
/// two faces; re-fusing them leaves a degenerate face and drops material).
pub(crate) fn select_split(arr: &Arrangement, bodies: [&Body; 2], op: Op) -> Result<Vec<OutFace>, String> {
    let solids = [Solid::new(bodies[0], arr.tol), Solid::new(bodies[1], arr.tol)];
    select_with(arr, false, None, |side, fi, q, n| {
        let c = solids[1 - side].classify_on(q, n, super::classify::exact_surface(&arr.faces[fi].surface));
        (c, keep(op, side, c))
    })
}

/// [`select`] with the decision supplied by the caller: `decide(side, face
/// index in the arrangement, interior sample point, outward normal)` returns
/// the fragment's class (diagnostics only) and `Some(flip)` to keep it.
/// `merge = false` skips the re-fusing of coincident same-facing fragments
/// (a split-only pass, e.g. the pipe cut, must keep the pieces apart).
/// Fragments of `skip_side` are dropped without a sample point.
pub fn select_with(
    arr: &Arrangement,
    merge: bool,
    skip_side: Option<usize>,
    mut decide: impl FnMut(usize, usize, Vec3, Vec3) -> (Class, Option<bool>),
) -> Result<Vec<OutFace>, String> {
    let tol = arr.tol;
    let mut kept: Vec<(Fragment, bool)> = vec![];
    let mut n_frags: Vec<usize> = vec![0; arr.faces.len()];
    for fi in 0..arr.faces.len() {
        let frs = fragments(arr, fi);
        n_frags[fi] = frs.len();
        for mut fr in frs {
            let side = arr.faces[fi].side;
            if skip_side == Some(side) {
                continue;
            }
            // classifying every fragment is the longest stage of a boolean on a many-faced operand (a pattern of 100
            // copies spent 2.5 s here with no way out): honour the work budget
            if ck_core::budget::poll() {
                return Err(super::apply::BUDGET_EXCEEDED.to_string());
            }
            let (q, n) = sample_point_whole(arr, &fr).ok_or_else(|| {
                super::bool_dbg!("no sample point for a fragment of face {fi} (side {side}, {}, {} loops)", arr.faces[fi].name.id(), fr.loops.len());
                "booleanFailed".to_string()
            })?;
            let (mut c, mut k) = decide(side, fi, q, n);
            if matches!(c, Class::OnSame | Class::OnOpp) {
                // (a fragment on the other body's surface is on it all over: a deeper point that is not, says the fragment is a thin
                // region the first sample sat at the edge of)
                if let Some((q2, n2)) = sample_point_deep(arr, &fr) {
                    let (c2, k2) = decide(side, fi, q2, n2);
                    if !matches!(c2, Class::OnSame | Class::OnOpp) {
                        super::bool_dbg!("fragment of face {fi}: deeper sample {q2:?} is {c2:?}, not {c:?}");
                        (c, k) = (c2, k2);
                    }
                }
            }
            fr.class = Some(c);
            super::bool_dbg!("fragment of face {fi} (side {side}, {}, {} loops): sample {q:?} class {c:?} keep {:?}", arr.faces[fi].name.id(), fr.loops.len(), k);
            if let Some(flip) = k {
                kept.push((fr, flip));
            }
        }
    }
    // ---- membranes: two kept fragments of the same surface, facing opposite ways and bounded by the same
    // edges, enclose no volume (an operand that touches itself along a wall: a disc extruded into the hole
    // of its own plate, both walls surviving). Both go, the material on either side fuses.
    if merge {
        let sets: Vec<Vec<usize>> = kept
            .iter()
            .map(|(f, _)| {
                let mut v: Vec<usize> = f.loops.iter().flatten().map(|h| h.0).collect();
                v.sort_unstable();
                v.dedup();
                v
            })
            .collect();
        let mut by_set: std::collections::BTreeMap<&Vec<usize>, Vec<usize>> = Default::default();
        for (i, s) in sets.iter().enumerate() {
            by_set.entry(s).or_default().push(i);
        }
        let mut gone = vec![false; kept.len()];
        for idx in by_set.values().filter(|v| v.len() > 1) {
            for (a, &i) in idx.iter().enumerate() {
                for &j in &idx[a + 1..] {
                    if gone[i] || gone[j] {
                        continue;
                    }
                    // a kept fragment whose boundary loops all went (a fully clipped tool face, seen when a smaller
                    // radius was searched for a refused blend) has no point to compare: skip it instead of indexing
                    // an empty loop. The result's validity gate decides whether the fragment may stay.
                    let Some(he) = kept[i].0.loops.iter().flatten().next().copied() else {
                        continue;
                    };
                    let (fi, fj) = (&arr.faces[kept[i].0.af], &arr.faces[kept[j].0.af]);
                    if !coincident(&fi.surface, &fj.surface, tol) {
                        continue;
                    }
                    let p = arr.verts[he_start(arr, he)];
                    let ni = outward(&fi.surface, fi.sense ^ kept[i].1, p);
                    let nj = outward(&fj.surface, fj.sense ^ kept[j].1, p);
                    if ni.dot(nj) < -0.5 {
                        super::bool_dbg!("membrane: fragments of faces {} and {} cancel", kept[i].0.af, kept[j].0.af);
                        gone[i] = true;
                        gone[j] = true;
                    }
                }
            }
        }
        if gone.iter().any(|&g| g) {
            let mut k = 0;
            kept.retain(|_| {
                k += 1;
                !gone[k - 1]
            });
        }
    }
    // directed loops after flipping
    let loops_of =|fr: &Fragment, flip: bool| -> Vec<Vec<He>> {
        if !flip {
            return fr.loops.clone();
        }
        // plain reversal; the edge walk of the boolean itself still uses
        // the unflipped loops (oracle bracket slot cut: kept tool side
        // F6.S.e3 numbers F6.S.e3|F6.S.e6 #44 before F6.S.e10|F6.S.e3 #45;
        // the next boolean walks the stored, reversed loop: e10|e3 first)
        fr.loops.iter().map(|l| l.iter().rev().map(|&(e, r)| (e, !r)).collect()).collect()
    };
    // ---- merge coincident same-facing fragments sharing an edge
    let n = kept.len();
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(p: &mut Vec<usize>, i: usize) -> usize {
        let mut i = i;
        while p[i] != i {
            p[i] = p[p[i]];
            i = p[i];
        }
        i
    }
    let edges_of: Vec<Vec<usize>> = kept.iter().map(|(f, _)| f.loops.iter().flatten().map(|h| h.0).collect()).collect();
    // fragments sharing an edge (edge -> fragment indices, ascending): only
    // those pairs can merge, so no all-pairs scan on many-fragment bodies
    let mut by_edge: ck_core::fxhash::FxHashMap<usize, Vec<usize>> = Default::default();
    for (i, es) in edges_of.iter().enumerate() {
        for &e in es {
            let v = by_edge.entry(e).or_default();
            if v.last() != Some(&i) {
                v.push(i);
            }
        }
    }
    for i in 0..n {
        if !merge {
            break;
        }
        let mut js: Vec<usize> = edges_of[i].iter().flat_map(|e| by_edge[e].iter().copied()).filter(|&j| j > i).collect();
        js.sort_unstable();
        js.dedup();
        for j in js {
            let (fi, fj) = (&arr.faces[kept[i].0.af], &arr.faces[kept[j].0.af]);
            let si = fi.sense ^ kept[i].1;
            let sj = fj.sense ^ kept[j].1;
            if !coincident(&fi.surface, &fj.surface, tol) {
                continue;
            }
            let p = arr.verts[he_start(arr, kept[i].0.loops[0][0])];
            let ni = outward(&fi.surface, si, p);
            let nj = outward(&fj.surface, sj, p);
            if ni.dot(nj) <= 0.0 {
                continue;
            }
            let (a, b) = (find(&mut parent, i), find(&mut parent, j));
            if a != b {
                parent[b.max(a)] = a.min(b);
            }
        }
    }
    // ---- region suffixes: count kept, unmerged fragments per original face
    let mut roots: Vec<usize> = (0..n).map(|i| find(&mut parent, i)).collect();
    let mut root_count = vec![0usize; n];
    for &r in &roots {
        root_count[r] += 1;
    }
    let merged: Vec<bool> = (0..n).map(|i| root_count[roots[i]] > 1).collect();
    let mut members_of: Vec<Vec<usize>> = vec![vec![]; n];
    for (j, &r) in roots.iter().enumerate() {
        members_of[r].push(j);
    }
    let mut out: Vec<OutFace> = vec![];
    let mut per_face: std::collections::BTreeMap<usize, Vec<usize>> = Default::default();
    for i in 0..n {
        if !merged[i] {
            per_face.entry(kept[i].0.af).or_default().push(i);
        }
    }
    let mut region: Vec<Option<u32>> = vec![None; n];
    for idx in per_face.values() {
        if idx.len() < 2 {
            continue;
        }
        let mut cs: Vec<(Vec3, usize)> = idx
            .iter()
            .map(|&i| {
                let pts: Vec<Vec3> = kept[i].0.loops[0].iter().map(|h| arr.verts[he_start(arr, *h)]).collect();
                let c = pts.iter().fold(Vec3::ZERO, |a, &p| a + p) / pts.len() as f64;
                (c, i)
            })
            .collect();
        let key = |v: Vec3| (v.x, v.y, v.z);
        cs.sort_by(|a, b| {
            let (x, y) = (key(a.0), key(b.0));
            let cmp = |p: f64, q: f64| if (p - q).abs() <= 1e-9 { std::cmp::Ordering::Equal } else { p.total_cmp(&q) };
            cmp(x.0, y.0).then(cmp(x.1, y.1)).then(cmp(x.2, y.2))
        });
        for (k, (_, i)) in cs.into_iter().enumerate() {
            region[i] = Some(k as u32 + 1);
        }
    }
    for i in 0..n {
        if merged[i] {
            continue;
        }
        let (fr, flip) = &kept[i];
        let af: &ArrFace = &arr.faces[fr.af];
        let mut name = af.name.clone();
        if let (Some(k), None) = (region[i], name.region) {
            name.region = Some(k); // GUESS: nested regions keep the original
        }
        let group = af.side * 2 + if fr.whole { 0 } else { 1 };
        out.push(OutFace {
            surface: af.surface.clone(),
            sense: af.sense ^ flip,
            name,
            absorbed: af.absorbed.clone(),
            loops: loops_of(fr, *flip),
            group,
            key: (group, fr.af, fr.order),
            walk: vec![((group, fr.af, fr.order), fr.loops.clone())],
        });
    }
    // merged groups
    roots.dedup();
    let mut done = vec![false; n];
    // groups still to emit: the union-find groups, and the per-face subgroups of one that cannot be fused (below)
    let mut work: std::collections::VecDeque<Vec<usize>> = Default::default();
    for i in 0..n {
        let r = find(&mut parent, i);
        if !merged[i] || done[r] {
            continue;
        }
        done[r] = true;
        work.push_back(std::mem::take(&mut members_of[r]));
    }
    while let Some(members) = work.pop_front() {
        let lead = members[0];
        let af = &arr.faces[kept[lead].0.af];
        let sense = af.sense ^ kept[lead].1;
        // all fragments of ONE face rejoined (e.g. a touching tool imprint
        // that is kept on both sides): restore the original face
        if members.iter().all(|&m| kept[m].0.af == kept[lead].0.af) && members.len() == n_frags[kept[lead].0.af] {
            let flip = kept[lead].1;
            let whole = Fragment { af: kept[lead].0.af, loops: af.bound.clone(), order: 0, whole: true, class: None };
            // listed with the merged faces (oracle mirrorTwo: F2.C0, which
            // a boss standing on it splits and rejoins, comes last); its
            // edges are still walked at the face's own position
            let group = af.side * 2;
            out.push(OutFace {
                surface: af.surface.clone(),
                sense,
                name: af.name.clone(),
                absorbed: af.absorbed.clone(),
                loops: loops_of(&whole, flip),
                group: 4,
                key: (4, whole.af, 0),
                walk: vec![((group, whole.af, 0), whole.loops.clone())],
            });
            continue;
        }
        let mut tagged: Vec<(usize, He)> = vec![];
        for (mi, &m) in members.iter().enumerate() {
            tagged.extend(loops_of(&kept[m].0, kept[m].1).into_iter().flatten().map(|h| (mi, h)));
        }
        // shared edges cancel (the fragments fuse across them) - except the
        // seam of a periodic face once its two sides are already fused: the
        // seam must stay in a loop to keep the face's uv region simply
        // connected (a ribbon wrapping a cylinder cut by a helical groove)
        let same_face = members.iter().all(|&m| kept[m].0.af == kept[lead].0.af);
        let periodic = af.surface.periods().0.is_some();
        let lead_name = af.name.clone();
        let mut comp: Vec<usize> = (0..members.len()).collect();
        let mut cancelled: Vec<usize> = vec![];
        let mut kept_seams: Vec<usize> = vec![];
        // Seam edges are decided after every other shared edge: whether the
        // two sides of a seam are "already fused" depends on all the other
        // cancellations, not on the order the half-edges happen to be listed
        // (a cylinder band kept on both sides of its seam above a cut, joined
        // to the part below it only along cut edges listed later, lost the
        // seam: a dangling slit and a second loop, lateral area 0).
        for seam_pass in [false, true] {
            for &(mi, h) in &tagged {
                if h.1 {
                    continue;
                }
                let Some(&(mj, _)) = tagged.iter().find(|x| x.1 == (h.0, true)) else { continue };
                // both coedges inside ONE fragment: the seam twin of a periodic
                // face, which is no shared edge (cancelling it would drop the
                // seam of a merged cylinder: its lateral area integrates to 0)
                if mi == mj && periodic {
                    continue;
                }
                // `is_seam_edge` stays ungated: a cross-face merge of two thread walls
                // (motor+motor F20/F25) needs its parametric seam kept even though the
                // members come from different faces. `bound_twice` stays `same_face`-gated:
                // a near-coincident cut double-edge (re-drill, `redrill A`) bounds one
                // merged face twice without being a seam - keeping it splits the wall's
                // uv domain open and the tessellator leaves a hole.
                let seam = periodic && (is_seam_edge(arr, &af.surface, h.0) || (same_face && bound_twice(af, h.0)));
                if seam != seam_pass {
                    continue;
                }
                let (ri, rj) = (find(&mut comp, mi), find(&mut comp, mj));
                if seam && ri == rj {
                    kept_seams.push(h.0);
                    continue;
                }
                comp[ri.max(rj)] = ri.min(rj);
                cancelled.push(h.0);
            }
        }
        // The seam only has to stay where the fused region goes all the way round the axis. A patch that does not (the end
        // of a round added onto a round wall, meeting it along an edge that happens to lie on the wall's seam) has no use for
        // it: kept, it is a slit in the patch, which turned its loop inside out. The region goes round when a loop of what is
        // left without the seam does. (Not on a ball: a patch of it can hold both poles inside a loop that closes, and only the
        // seam then says which side of the loop it is)
        if !kept_seams.is_empty() && matches!(af.surface, Surface::Cylinder { .. } | Surface::Cone { .. }) {
            let rest: Vec<He> = tagged.iter().map(|x| x.1).filter(|h| !cancelled.contains(&h.0) && !kept_seams.contains(&h.0)).collect();
            let pu = af.surface.periods().0.unwrap_or(f64::INFINITY);
            let open = walk(arr, &af.surface, sense, &rest);
            if !open.is_empty() && open.iter().all(|c| loop_u_advance(&af.surface, &pieces(arr, c), sense).abs() < 0.5 * pu) {
                super::bool_dbg!("merged face {}: the patch does not go round the axis, its seam {:?} is cancelled", af.name.id(), kept_seams);
                cancelled.extend(kept_seams);
            }
        }
        let hes: Vec<He> = tagged.iter().map(|x| x.1).filter(|h| !cancelled.contains(&h.0)).collect();
        let cycles = walk(arr, &af.surface, sense, &hes);
        // Fragments of two faces fused across a period: where a cylinder's wall wraps the axis the seam has to stay in
        // the loops, but a wall patch that did not wrap (a bar cut flat, whose seam was cancelled with its two sides)
        // brings none, so a seam that stops where the patch begins leaves a ring loop and an upper loop that each go
        // once round the axis and enclose nothing in the parameter plane (the display mesh covered such a ring 124 to
        // 194 percent). Keep the fragments of each face fused among themselves and the faces apart, sharing the edge
        // the fusing would have removed.
        if periodic && !same_face && cycles.iter().any(|c| loop_u_advance(&af.surface, &pieces(arr, c), sense).abs() > 0.5 * af.surface.periods().0.unwrap_or(f64::INFINITY)) {
            let mut by_face: Vec<(usize, Vec<usize>)> = vec![];
            for &m in &members {
                match by_face.iter_mut().find(|x| x.0 == kept[m].0.af) {
                    Some(x) => x.1.push(m),
                    None => by_face.push((kept[m].0.af, vec![m])),
                }
            }
            super::bool_dbg!("merged face {}: loops go round the axis without a seam, keeping {} faces apart", af.name.id(), by_face.len());
            work.extend(by_face.into_iter().map(|x| x.1));
            continue;
        }
        super::bool_dbg!(
            "merged face {}: members {:?} (faces {:?}), cancelled edges {:?}, remaining {:?}, {} cycles",
            af.name.id(),
            members,
            members.iter().map(|&m| kept[m].0.af).collect::<Vec<_>>(),
            cancelled,
            hes,
            cycles.len()
        );
        for h in &hes {
            let (a, b) = (arr.verts[he_start(arr, *h)], arr.verts[he_end(arr, *h)]);
            super::bool_dbg!("  he {:?}: ({:.3},{:.3},{:.3}) -> ({:.3},{:.3},{:.3}) member {}", h, a.x, a.y, a.z, b.x, b.y, b.z, tagged.iter().find(|x| x.1 == *h).map_or(99, |x| x.0));
        }
        let walk_items: Vec<_> = members
            .iter()
            .map(|&m| {
                let fr = &kept[m].0;
                let g = arr.faces[fr.af].side * 2 + if fr.whole { 0 } else { 1 };
                ((g, fr.af, fr.order), fr.loops.clone())
            })
            .collect();
        // fragments of one periodic face fused across its seam (a ribbon left
        // by a helical groove) stay that face, listed as a modified face of
        // its body (oracle: the bore of a nut cut by a thread)
        let (grp, ord) = if same_face && periodic {
            (af.side * 2 + 1, members.iter().map(|&m| kept[m].0.order).min().unwrap_or(0))
        } else {
            (4, 0)
        };
        let mut absorbed: Vec<String> = arr.faces[kept[lead].0.af].absorbed.clone();
        for &m in &members {
            let maf = &arr.faces[kept[m].0.af];
            let id = maf.name.id();
            if id != lead_name.id() && !absorbed.contains(&id) {
                absorbed.push(id);
            }
            for a in &maf.absorbed {
                if !absorbed.contains(a) {
                    absorbed.push(a.clone());
                }
            }
        }
        for (k, loops) in group(arr, &af.surface, sense, cycles).into_iter().enumerate() {
            out.push(OutFace {
                surface: af.surface.clone(),
                sense,
                name: lead_name.clone(),
                absorbed: absorbed.clone(),
                loops,
                group: grp,
                key: (grp, kept[lead].0.af, ord + k),
                walk: if k == 0 { walk_items.clone() } else { vec![] },
            });
        }
    }
    out.sort_by_key(|f| f.key);
    Ok(out)
}

pub(crate) fn shift2(c: &Curve2, d: Vec2) -> Curve2 {
    match c {
        Curve2::Line { o, d: dd } => Curve2::Line { o: *o + d, d: *dd },
        Curve2::Circle { c, x, r, ccw } => Curve2::Circle { c: *c + d, x: *x, r: *r, ccw: *ccw },
        Curve2::Ellipse { c, x, a, b, ccw } => Curve2::Ellipse { c: *c + d, x: *x, a: *a, b: *b, ccw: *ccw },
        Curve2::BSpline(b) => Curve2::BSpline(b.map(|p| p + d)),
    }
}

/// Build the result body (one lump per connected shell; voids attach to
/// their host via ck-topo `rebuild_lumps`).
/// Join collinear line edges left meeting at a 2-valent vertex between the
/// same two faces (a coplanar merge removed what separated them), the
/// original's simplify pass: walking edges in numbering order, an edge
/// absorbs the other edge at its END vertex (oracle mirrorBody: box with
/// its mirror across x = 0 gives C0|S.e3 [40,0,-20]->[-40,0,-20] as ONE
/// edge #6, while C0|S.e1 [0,0,0]->[40,0,0] and its mirror
/// [0,0,0]->[-40,0,0], which only START there, stay two).
fn join_collinear(arr_in: &Arrangement, faces_in: &[OutFace]) -> Option<(Arrangement, Vec<OutFace>)> {
    let n = arr_in.edges.len();
    let mut users: Vec<Vec<usize>> = vec![vec![]; n];
    for (k, of) in faces_in.iter().enumerate() {
        for &(e, _) in of.loops.iter().flatten() {
            // `k` increases monotonically, so checking `last()` keeps `users[e]` deduplicated and sorted.
            if users[e].last() != Some(&k) {
                users[e].push(k);
            }
        }
    }
    let mut inc: Vec<Vec<usize>> = vec![vec![]; arr_in.verts.len()];
    for e in 0..n {
        if users[e].is_empty() {
            continue;
        }
        inc[arr_in.edges[e].v0].push(e);
        inc[arr_in.edges[e].v1].push(e);
    }
    let mut items: Vec<&((usize, usize, usize), Vec<Vec<He>>)> = faces_in.iter().flat_map(|f| f.walk.iter()).collect();
    items.sort_by_key(|x| x.0);
    let mut order: Vec<usize> = Vec::with_capacity(n);
    // (a flag per edge: a search of `order` per half-edge is quadratic, seconds per cut on a body of thousands of faces)
    let mut queued = vec![false; n];
    for (_, loops) in items {
        for &(e, _) in loops.iter().flatten() {
            if !users[e].is_empty() && !std::mem::replace(&mut queued[e], true) {
                order.push(e);
            }
        }
    }
    let line = |c: &Curve| match c {
        Curve::Line { o, d } => Some((*o, *d)),
        _ => None,
    };
    let merge_same = MERGE_SAME.with(|c| c.get());
    let mut dead = vec![false; n];
    let mut joined = false;
    let mut out_arr: Option<Arrangement> = None;
    for &e in &order {
        if dead[e] {
            continue;
        }
        loop {
            let cur = out_arr.as_ref().unwrap_or(arr_in);
            let v = cur.edges[e].v1;
            let at = &inc[v];
            if at.len() != 2 || cur.edges[e].v0 == v {
                break;
            }
            let f = if at[0] == e { at[1] } else { at[0] };
            if f == e || dead[f] {
                break;
            }
            // (while `MERGE_SAME` is set: two pieces of one edge of an operand, on one curve, that a merge of the faces on
            // both sides left meeting at a 2-valent vertex: one edge again)
            if merge_same && !matches!(cur.edges[e].curve, Curve::Line { .. }) && users[e] == users[f] && cur.edges[e].src.is_some() && cur.edges[e].src == cur.edges[f].src && cur.edges[e].curve == cur.edges[f].curve {
                let (ef, ff) = (&cur.edges[e], &cur.edges[f]);
                let (at_v, far, far_t) = if ff.v0 == v { (ff.t0, ff.v1, ff.t1) } else { (ff.t1, ff.v0, ff.t0) };
                if (at_v - ef.t1).abs() <= 1e-9 * (1.0 + ef.t1.abs()) && far_t > ef.t1 && far != ef.v0 {
                    let arr = out_arr.get_or_insert_with(|| arr_in.clone());
                    arr.edges[e].t1 = far_t;
                    arr.edges[e].v1 = far;
                    dead[f] = true;
                    joined = true;
                    for x in inc[far].iter_mut() {
                        if *x == f {
                            *x = e;
                        }
                    }
                    continue;
                }
                break;
            }
            let (Some((o, d)), Some((_, d2))) = (line(&cur.edges[e].curve), line(&cur.edges[f].curve)) else { break };
            if users[e] != users[f] || d.cross(d2).len() > 1e-12 || (cur.verts[cur.edges[f].v0] - o).cross(d).len() > cur.tol {
                break;
            }
            let far = if cur.edges[f].v0 == v { cur.edges[f].v1 } else { cur.edges[f].v0 };
            let t = (cur.verts[far] - o).dot(d);
            if t <= cur.edges[e].t1 {
                break;
            }
            let arr = out_arr.get_or_insert_with(|| arr_in.clone());
            arr.edges[e].t1 = t;
            arr.edges[e].v1 = far;
            dead[f] = true;
            joined = true;
            // the far vertex now meets e instead of f
            for x in inc[far].iter_mut() {
                if *x == f {
                    *x = e;
                }
            }
        }
    }
    if !joined {
        return None;
    }
    let arr = out_arr.unwrap();
    let mut faces = faces_in.to_vec();
    for of in &mut faces {
        for l in of.loops.iter_mut() {
            l.retain(|h| !dead[h.0]);
        }
        for (_, ls) in of.walk.iter_mut() {
            for l in ls.iter_mut() {
                l.retain(|h| !dead[h.0]);
            }
        }
    }
    Some((arr, faces))
}

pub fn build(arr: &Arrangement, faces: &[OutFace]) -> Body {
    let mut b = build_unlumped(arr, faces);
    ck_topo::region::rebuild_lumps(&mut b);
    b
}

/// [`build`] without the final `rebuild_lumps`: every face in one shell of one lump. The boolean uses it to skip the
/// lump rebuild (a signed volume per component, a full quadrature for an open one) on an assembly that cannot pass
/// its topology check anyway.
pub(crate) fn build_unlumped(arr: &Arrangement, faces: &[OutFace]) -> Body {
    let owned = join_collinear(arr, faces);
    let (arr, faces) = match &owned {
        Some((a, f)) => (a, &f[..]),
        None => (arr, faces),
    };
    let tol = arr.tol;
    let mut b = Body::new();
    let lump = b.add_lump();
    let shell = b.add_shell(lump);
    let mut vmap: Vec<Option<ck_topo::body::VertexId>> = vec![None; arr.verts.len()];
    let mut emap: Vec<Option<ck_topo::body::EdgeId>> = vec![None; arr.edges.len()];
    // edge (and vertex) creation order = walk order
    let mut used = vec![false; arr.edges.len()];
    for of in faces {
        for &(e, _) in of.loops.iter().flatten() {
            used[e] = true;
        }
    }
    let mut items: Vec<&((usize, usize, usize), Vec<Vec<He>>)> = faces.iter().flat_map(|f| f.walk.iter()).collect();
    items.sort_by_key(|x| x.0);
    for (_, loops) in items {
        for &(ei, _) in loops.iter().flatten() {
            if !used[ei] || emap[ei].is_some() {
                continue;
            }
            let ae = &arr.edges[ei];
            let mut vid = |vi: usize, b: &mut Body| match vmap[vi] {
                Some(v) => v,
                None => {
                    let v = b.add_vertex(arr.verts[vi]);
                    vmap[vi] = Some(v);
                    v
                }
            };
            let v0 = vid(ae.v0, &mut b);
            let v1 = vid(ae.v1, &mut b);
            emap[ei] = Some(b.add_edge(ae.curve.clone(), ae.t0, ae.t1, v0, v1));
        }
    }
    for of in faces {
        let f = b.add_face(shell, of.surface.clone(), of.sense, of.name.clone());
        if !of.absorbed.is_empty() {
            b.faces[f.idx()].absorbed = of.absorbed.clone();
        }
        let drawn = arr.drawn_on(&of.surface);
        let (pu, pv) = of.surface.periods();
        // A sphere's latitude: `sphere_meridian` runs v past the pole, so v and v + 2 pi name one point. Without chaining and
        // sheeting v by whole turns a meridian seam coedge at v in [3 pi / 2, 2 pi] was left beside the equator coedges at v = 0
        // (a loop that does not close in uv: the display mesh covered the wrong region).
        // (A closed B-spline's loops are not chained here: the mass integral and the blend sanity volume read their seam
        // twins as they are written, see docs/dead-ends.md 2026-11-21.)
        let sphere = matches!(of.surface, Surface::Sphere { .. });
        let sheet_all: (Option<(f64, f64)>, Option<(f64, f64)>) = (None, if sphere { Some((0.0, TAU)) } else { None });
        // A spline patch closed in u carries no period, but its seam edge still has a copy at each end of the domain, and
        // the mass integral runs along u: both on one end, a drilled face counted for a fraction of itself.
        let lap = matches!(of.surface, Surface::BSpline(_)).then(|| super::classify::closed_u_span(&of.surface)).flatten();
        for l in &of.loops {
            let lp = b.add_loop(f);
            // (only a loop with a piece along the seam has two copies to tell apart; a cut can leave a face with just one
            // of the seam's two traversals)
            let seamed = lap.filter(|&(a, z)| {
                l.iter().any(|&(e, _)| {
                    let ae = &arr.edges[e];
                    [0.25, 0.5, 0.75].iter().all(|&k| {
                        let u = of.surface.closest_param(ae.curve.eval(ae.t0 + (ae.t1 - ae.t0) * k)).0;
                        (u - a).min(z - u) <= 1e-4 * (z - a)
                    })
                })
            });
            let pinned_pu = pu.or(lap.map(|(a, b)| b - a));
            let (chain_pu, chain_pv) = (of.surface.periods().0.or(seamed.map(|(a, b)| b - a)), pv.or(sphere.then_some(TAU)));
            let sheet = (sheet_all.0.or(seamed.map(|(a, b)| (0.5 * (a + b), b - a))), sheet_all.1);
            let mut prev_end: Option<Vec2> = None;
            // (start, end) uv of every coedge's pcurve, for the pole fix below
            let mut ends: Vec<Option<(Vec2, Vec2)>> = vec![];
            // seam edges walked both ways here must have their pcurves one period apart (the copies
            // `loop_polygon` chose); chaining by continuity would collapse the spike. A loop made
            // only of seam twins is the whole parameter boundary and is handled below.
            let twin_only = !l.is_empty() && l.iter().all(|&(e, r)| l.contains(&(e, !r)));
            let forced = if twin_only { vec![] } else { super::classify::seam_spike_u(&of.surface, &pieces(arr, l), of.sense) };
            // (the pcurves before a spike move onto its copy only in a loop that opens on a free seam traversal or on a pole, as
            // the polygon in `classify::loop_polygon_adv`)
            let opens_unanchored = forced.iter().any(|x| x.is_some()) && super::classify::opens_unanchored(&of.surface, &pieces(arr, l), &forced);
            for (k, &(ei, rev)) in l.iter().enumerate() {
                let ae = &arr.edges[ei];
                let eid = match emap[ei] {
                    Some(e) => e,
                    None => {
                        let mut vid = |vi: usize, b: &mut Body| match vmap[vi] {
                            Some(v) => v,
                            None => {
                                let v = b.add_vertex(arr.verts[vi]);
                                vmap[vi] = Some(v);
                                v
                            }
                        };
                        let v0 = vid(ae.v0, &mut b);
                        let v1 = vid(ae.v1, &mut b);
                        let e = b.add_edge(ae.curve.clone(), ae.t0, ae.t1, v0, v1);
                        emap[ei] = Some(e);
                        e
                    }
                };
                // (a time limit that ran out skips the fits, the bulk of a build on free-form faces: the body is then not used, the
                // caller reports the expiry; nothing is memoised for the skipped edges)
                let pc = if ck_core::budget::expired() { None } else { drawn(ae).or_else(|| edge_pcurve(&of.surface, &ae.curve, ae.t0, ae.t1, tol)) };
                let pc = pc.map(|pc| {
                    let (ta, tb) = if rev { (ae.t1, ae.t0) } else { (ae.t0, ae.t1) };
                    let mut pc = pc;
                    if let Some(target) = forced.get(k).copied().flatten() {
                        let du = pinned_pu.map_or(0.0, |p| ((target - pc.eval(ta).x) / p).round() * p);
                        // The first traversal of a spike met after coedges placed by continuity alone (a loop that opens on a
                        // seam traversal that is no part of a spike): the copy it is pinned to may be a period off the one the
                        // chain reached it on. The coedges before it move by whole periods onto the spike's copy, or the
                        // loop's image jumps a period there and closes on the wrong side of the seam (the face integrates
                        // as a sliver: ring-of-balls, a ball cut by a circle round one pole and by a cap against the other).
                        if let (Some(prev), Some(p)) = (prev_end, pinned_pu) {
                            if opens_unanchored && k > 0 && forced[k - 1].is_none() && forced.get(k + 1).copied().flatten().is_some() {
                                let lift = ((pc.eval(ta).x + du - prev.x) / p).round() * p;
                                if lift != 0.0 {
                                    let cs = b.lp(lp).coedges.clone();
                                    for &c in &cs {
                                        if let Some(q) = b.coedges[c.idx()].pcurve.clone() {
                                            b.coedges[c.idx()].pcurve = Some(shift2(&q, Vec2::new(lift, 0.0)));
                                        }
                                    }
                                }
                            }
                        }
                        // (the forced copy fixes u; v still follows the chain: a sphere's meridian runs v a period off)
                        let dv = match (prev_end, chain_pv) {
                            (Some(prev), Some(p)) => ((prev.y - pc.eval(ta).y) / p).round() * p,
                            _ => 0.0,
                        };
                        if du != 0.0 || dv != 0.0 {
                            pc = shift2(&pc, Vec2::new(du, dv));
                        }
                    } else if let Some(prev) = prev_end {
                        let s = pc.eval(ta);
                        let du = chain_pu.map_or(0.0, |p| ((prev.x - s.x) / p).round() * p);
                        let dv = chain_pv.map_or(0.0, |p| ((prev.y - s.y) / p).round() * p);
                        if du != 0.0 || dv != 0.0 {
                            pc = shift2(&pc, Vec2::new(du, dv));
                        }
                    }
                    prev_end = Some(pc.eval(tb));
                    ends.push(Some((pc.eval(ta), pc.eval(tb))));
                    pc
                });
                if pc.is_none() {
                    ends.push(None);
                }
                b.add_coedge(lp, eid, rev, pc);
            }
            // the forced copies already close the loop across the pole line
            if !forced.iter().any(|x| x.is_some()) {
                fix_pole_jump(&mut b, lp, &of.surface, &ends);
                sphere_meridian_loop(&mut b, lp, &of.surface, of.sense);
            }
            // a loop made only of seam twins (revolve sphere meridian, or two
            // merged hemispheres whose equator cancelled): the twins' pcurves
            // must lie one period apart with every coedge going one way on one
            // side and every coedge going the other way on the opposite side,
            // so the loop is CCW about the outward normal (positive uv area
            // when sense) instead of crossing into a zero-area figure-eight.
            if !l.is_empty() && l.iter().all(|&(e, r)| l.contains(&(e, !r))) {
                // (a torus has two seams: the continuity chaining above already
                // places the four twins one period apart, so it is left alone)
                if let (Some(p), None) | (None, Some(p)) = (pu, pv) {
                    let cs = b.lp(lp).coedges.clone();
                    let shift_dir = if pu.is_some() { Vec2::new(p, 0.0) } else { Vec2::new(0.0, p) };
                    let mut shifted = vec![false; l.len()];
                    // Pair each seam edge with its twin: assign every coedge that
                    // advances along the non-periodic axis in the "right side"
                    // direction to +p, and its twin to 0.
                    for (k, &(e, _)) in l.iter().enumerate() {
                        let Some(pc) = b.coedges[cs[k].idx()].pcurve.clone() else { continue };
                        let (ta, tb) = b.coedge_params(cs[k]);
                        let (qa, qb) = (pc.eval(ta), pc.eval(tb));
                        let adv = if pu.is_some() { qb.y - qa.y } else { qb.x - qa.x };
                        let want_pos = if pu.is_some() { of.sense } else { !of.sense };
                        let shift = if adv.abs() > 1e-12 {
                            (adv > 0.0) == want_pos
                        } else {
                            l.iter().position(|&(x, _)| x == e) != Some(k)
                        };
                        if shift {
                            b.coedges[cs[k].idx()].pcurve = Some(shift2(&pc, shift_dir));
                            shifted[k] = true;
                        }
                    }
                    if (ck_topo::orient::loop_uv_area(&b, lp) > 0.0) != of.sense {
                        for (k, &sh) in shifted.iter().enumerate() {
                            if sh {
                                if let Some(pc) = b.coedges[cs[k].idx()].pcurve.clone() {
                                    b.coedges[cs[k].idx()].pcurve = Some(shift2(&pc, shift_dir * -2.0));
                                }
                            }
                        }
                    }
                }
            } else if sheet.0.is_some() || sheet.1.is_some() {
                // the chain is continuous but may sit a period off the surface's own parameter range: put the loop on the sheet
                // its mean lies on
                let cs = b.lp(lp).coedges.clone();
                let (mut sx, mut sy, mut n) = (0.0, 0.0, 0usize);
                for &c in &cs {
                    if b.coedge(c).pcurve.is_some() {
                        let (ta, tb) = b.coedge_params(c);
                        // (a sliver whose ends are all on a spline's seam has only its middle to say which side it is on)
                        let mid = seamed.map(|_| 0.5 * (ta + tb));
                        for t in [ta, tb].into_iter().chain(mid) {
                            let q = b.coedge_uv(c, t, None);
                            sx += q.x;
                            sy += q.y;
                            n += 1;
                        }
                    }
                }
                if n > 0 {
                    let k = |m: f64, d: Option<(f64, f64)>| d.map_or(0.0, |(mid, p)| -((m - mid) / p).round() * p);
                    let d = Vec2::new(k(sx / n as f64, sheet.0), k(sy / n as f64, sheet.1));
                    if d.x != 0.0 || d.y != 0.0 {
                        for &c in &cs {
                            if let Some(pc) = b.coedges[c.idx()].pcurve.clone() {
                                b.coedges[c.idx()].pcurve = Some(shift2(&pc, d));
                            }
                        }
                    }
                }
            }
        }
    }
    split_pinch_vertices(&mut b);
    b
}

/// How far (relative to the curve's distance from the origin, as `pcurve_of_dense` takes it) a dense pcurve fit may stray:
/// 1e-6, or the welding tolerance in space where that is less. 1e-6 of the distance is 0.2 mm on a part 2e5 from the
/// origin: a Viviani curve on a ball 1e4 in radius left the ball's volume, integrated along its pcurves, 5e4 mm³ off (the
/// oracle's band is 1e4), and the circles where a ball on a cone's axis meets the cone 0.13 mm³ off a volume of 2.5e4.
fn dense_rel(c: &Curve, t0: f64, tol: f64) -> f64 {
    let d = c.eval(t0).len();
    if d > 100.0 { (tol / (1.0 + d)).min(1e-6) } else { 1e-6 }
}

/// The pcurve of edge curve `c` over `[t0, t1]` on surface `s` (before any period shift), memoised by the exact
/// inputs: a boolean chain rebuilds every coedge of every result, and the pcurve fits of the edges it did not
/// touch were the bulk of `build` (a pure function of these inputs, so a repeat returns the same curve).
fn edge_pcurve(s: &Surface, c: &Curve, t0: f64, t1: f64, tol: f64) -> Option<Curve2> {
    // Closed-form analytic pcurves are cheaper than building a memo key and hashing it.
    if let Some(p) = exact_pcurve_over(s, c, t0, t1, tol * 10.0, tol) {
        return Some(p);
    }
    thread_local! {
        static MEMO: std::cell::RefCell<ck_core::memo::Memo<Option<Curve2>>> = std::cell::RefCell::new(ck_core::memo::Memo::new(1 << 20));
    }
    let mut key = Vec::with_capacity(48);
    s.push_key(&mut key);
    c.push_key(&mut key);
    key.extend([t0.to_bits(), t1.to_bits(), tol.to_bits()]);
    let fit = || {
        if matches!(s, Surface::BSpline(_) | Surface::Screw { .. } | Surface::Plane { .. }) && matches!(c, Curve::BSpline(_)) {
            // (a long cut curve turning round inside a sweep face is ~1 mm off its
            // 32-sample cubic fit at the tip: refine until it reproduces the curve)
            pcurve_of_dense(s, c, t0, t1, tol, 1e-5).ok()
        } else if matches!(s, Surface::Plane { .. }) {
            pcurve_of(s, c, t0, t1, tol).ok()
        } else {
            // To the welding tolerance in space where the samples allow (`dense_rel`), whatever the curve: a fitted offset
            // edge between two drafted cones is ~1.5e-4 off its 32-sample pcurve; a great circle on a sphere that does not
            // pass through its poles (a rotated sphere cut by an axis plane) has no exact uv line and is ~1e-4 off, more than
            // the validator's tolerance; and on an offset face (the inner skin of a thickened sheet), whose parameter runs
            // as unevenly as that of the sheet, even a straight edge can be 0.1 off, and a 280 mm one was 0.7 off after a cut
            // that did not touch it, the volume integrated along it 500 mm³ different.
            pcurve_of_dense(s, c, t0, t1, tol, dense_rel(c, t0, tol)).ok()
        }
    };
    let words = |pc: &Option<Curve2>| match pc {
        Some(Curve2::BSpline(b)) => 2 * b.ctrl.len() + b.knots.len() + b.weights.as_ref().map_or(0, |w| w.len()),
        _ => 8,
    };
    ck_core::memo::cached_sized(&MEMO, key, fit, words)
}

/// Outlines for the edges of `b` that have none on a free-form face (a clean-up that moves an edge drops them), but for those
/// in `keep`: without one the face's area and volume are taken along 48 chords of the edge, 0.4 mm² off along a 330 mm one.
/// A fit the validator would not pass is left out.
pub(crate) fn redraw_outlines(b: &mut Body, keep: &std::collections::HashSet<EdgeId>, tol: f64) {
    let bare = |b: &Body, c: CoedgeId| b.coedge(c).pcurve.is_none() && super::imprint::keeps_outlines(&b.face(b.coedge_face(c)).surface);
    for e in b.edge_ids().filter(|e| !keep.contains(e)).collect::<Vec<_>>() {
        for c in b.edge_coedges(e).into_iter().filter(|&c| bare(b, c)).collect::<Vec<_>>() {
            let (s, ed) = (&b.face(b.coedge_face(c)).surface, b.edge(e));
            let pc = edge_pcurve(s, &ed.curve, ed.t0, ed.t1, tol).filter(|pc| super::imprint::lies_on(pc, s, &ed.curve, ed.t0, ed.t1));
            b.coedges[c.idx()].pcurve = pc;
        }
    }
}

/// A vertex where the face loops pair only part of its incident edges is a pinch:
/// two boundary branches touch at one point (an exact tangency, e.g. a tool wall
/// grazing the host wall and opening two holes that meet at the tangent point).
/// Split it into one coincident vertex per pairing component, so each loop is
/// manifold again; the geometry is unchanged, only the incidence.
fn split_pinch_vertices(b: &mut Body) {
    use std::collections::HashMap;
    let nv = b.vertices.len();
    let mut inc: HashMap<usize, Vec<usize>> = HashMap::default();
    for e in b.edge_ids() {
        let ed = b.edge(e);
        inc.entry(ed.v0.idx()).or_default().push(e.idx());
        if ed.v1.idx() != ed.v0.idx() {
            inc.entry(ed.v1.idx()).or_default().push(e.idx());
        }
    }
    fn find(up: &mut HashMap<usize, usize>, x: usize) -> usize {
        let p = up[&x];
        if p == x {
            x
        } else {
            let r = find(up, p);
            up.insert(x, r);
            r
        }
    }
    // edges that consecutive loop coedges join at a vertex must keep one vertex:
    // collect those pairs per vertex in one pass over the loops
    let mut joins: HashMap<usize, Vec<(usize, usize)>> = HashMap::default();
    for f in b.face_ids() {
        for &l in &b.face(f).loops {
            let cs = &b.lp(l).coedges;
            let n = cs.len();
            for i in 0..n {
                let (c, d) = (cs[i], cs[(i + 1) % n]);
                let v = b.coedge_end(c).idx();
                joins.entry(v).or_default().push((b.coedge(c).edge.idx(), b.coedge(d).edge.idx()));
            }
        }
    }
    for v in 0..nv {
        let Some(es) = inc.get(&v) else { continue };
        if es.len() < 2 {
            continue;
        }
        let mut up: HashMap<usize, usize> = es.iter().map(|&e| (e, e)).collect();
        if let Some(js) = joins.get(&v) {
            for &(e1, e2) in js {
                if !up.contains_key(&e1) || !up.contains_key(&e2) {
                    continue;
                }
                let (r1, r2) = (find(&mut up, e1), find(&mut up, e2));
                if r1 != r2 {
                    up.insert(r1.max(r2), r1.min(r2));
                }
            }
        }
        let mut groups: HashMap<usize, Vec<usize>> = HashMap::default();
        for &e in es {
            let r = find(&mut up, e);
            groups.entry(r).or_default().push(e);
        }
        if groups.len() < 2 {
            continue;
        }
        let p = b.vertices[v].p;
        let mut gs: Vec<Vec<usize>> = groups.into_values().collect();
        gs.sort();
        let mut rest = gs.into_iter();
        // the edge curve ends of a component do not meet exactly at the pinched point
        // (the SSI is numerically fuzzy there): give the vertex the gap as its tolerance
        let gap = |b: &Body, g: &[usize]| -> f64 {
            g.iter()
                .map(|&e| {
                    let ed = &b.edges[e];
                    let t = if ed.v0.idx() == v { ed.t0 } else { ed.t1 };
                    p.dist(ed.curve.eval(t))
                })
                .fold(0.0, f64::max)
        };
        if let Some(g) = rest.next() {
            b.vertices[v].tol = b.vertices[v].tol.max(gap(b, &g)); // the first component keeps `v`
        }
        for g in rest {
            let nvid: VertexId = b.add_vertex(p);
            b.vertices[nvid.idx()].tol = gap(b, &g);
            for e in g {
                if b.edges[e].v0.idx() == v {
                    b.edges[e].v0 = nvid;
                }
                if b.edges[e].v1.idx() == v {
                    b.edges[e].v1 = nvid;
                }
            }
        }
    }
}

/// A loop through a pole of a periodic surface (a sphere cap bounded by one
/// circle: circle, seam up, seam down) jumps in u at the pole: u is free
/// there, and the loop must close in uv. The pcurves were chained by
/// continuity (u unchanged across the pole), so the coedges after the pole
/// are shifted by the whole periods that make the last end meet the first
/// start.
fn fix_pole_jump(b: &mut Body, lp: ck_topo::body::LoopId, s: &Surface, ends: &[Option<(Vec2, Vec2)>]) {
    let Some(per) = s.periods().0 else { return };
    let n = ends.len();
    if n < 3 || ends.iter().any(|e| e.is_none()) {
        return;
    }
    let is_pole = |q: Vec2| s.is_pole(q.x, q.y);
    let ends: Vec<(Vec2, Vec2)> = ends.iter().map(|e| e.unwrap()).collect();
    let Some(k) = (0..n).find(|&k| is_pole(ends[k].1) && is_pole(ends[(k + 1) % n].0) && k + 1 < n) else { return };
    let gap = ends[0].0.x - ends[n - 1].1.x;
    let d = (gap / per).round() * per;
    if d == 0.0 || (gap - d).abs() > 1e-6 * per {
        return;
    }
    let cs = b.lp(lp).coedges.clone();
    for &c in &cs[k + 1..] {
        if let Some(pc) = b.coedges[c.idx()].pcurve.clone() {
            b.coedges[c.idx()].pcurve = Some(shift2(&pc, Vec2::new(d, 0.0)));
        }
    }
}

/// A loop of a sphere face that runs along a great circle through both poles (the sphere cut by a plane that holds its
/// axis: the cap of a cut lying on a ball's equator plane, the ball's poles on that plane). Its exact pcurves are meridian
/// lines (`sphere_meridian`), and a meridian line runs v past the pole onto the opposite meridian: chained by continuity
/// such a loop advances a full turn in v and bounds no region in uv. The face integrals and the display mesh then read the
/// face as the other half of the sphere, turned inside out (a cut that opened a ball cavity added the whole ball's volume;
/// cut from the other side, the half cavity that stays came out a few percent off with no error).
///
/// Rewritten here when some piece runs past a pole: each such piece moves to the meridian it lies on (u + pi, v reflected
/// about the pole), so every piece stays on the sheet v in [-pi/2, pi/2] and the loop instead jumps in u at the poles. The
/// loop is then split at the pole junctions (a piece ending on a pole followed by one starting there) into runs, each made
/// continuous in u. The u of a run after a pole is free by whole turns: the copies kept are the ones whose loop spans at
/// most one turn and runs the way the face's sense asks (counter-clockwise when `sense`, the face on the left; a loop
/// through a pole is the outer loop of its face), the smallest such region winning, as the display mesh chooses
/// (`pole_loop_fix` in ck-tess). A loop with a piece over a pole, or with no acceptable choice, is left as it was.
fn sphere_meridian_loop(b: &mut Body, lp: ck_topo::body::LoopId, s: &Surface, sense: bool) {
    use std::f64::consts::{FRAC_PI_2, PI};
    if !matches!(s, Surface::Sphere { .. }) {
        return;
    }
    let cs = b.lp(lp).coedges.clone();
    let n = cs.len();
    if n < 2 || cs.iter().any(|&c| b.coedge(c).pcurve.is_none()) {
        return;
    }
    let params: Vec<(f64, f64)> = cs.iter().map(|&c| b.coedge_params(c)).collect();
    let mut pcs: Vec<Curve2> = cs.iter().map(|&c| b.coedge(c).pcurve.clone().unwrap()).collect();
    let eps = 1e-9;
    let mut past = false;
    // 1. every piece onto the sheet v in [-pi/2, pi/2]: whole turns in v, and a meridian piece past a pole reflected
    for (k, pc) in pcs.iter_mut().enumerate() {
        let (ta, tb) = params[k];
        let vm = pc.eval(0.5 * (ta + tb)).y;
        let turns = ((vm + FRAC_PI_2) / TAU).floor() * TAU;
        let mut q = shift2(pc, Vec2::new(0.0, -turns));
        if vm - turns > FRAC_PI_2 {
            let Curve2::Line { o, d } = q else { return };
            if d.x.abs() > 1e-12 * d.len() {
                return;
            }
            q = Curve2::Line { o: Vec2::new(o.x + PI, PI - o.y), d: Vec2::new(0.0, -d.y) };
            past = true;
        }
        // (a piece that still leaves the sheet runs over a pole)
        if (0..=8).any(|i| q.eval(ta + (tb - ta) * i as f64 / 8.0).y.abs() > FRAC_PI_2 + eps) {
            return;
        }
        *pc = q;
    }
    if !past {
        return;
    }
    let pole = |q: Vec2| s.is_pole(q.x, q.y);
    // 2. runs between the pole junctions, each continuous in u from its first piece
    let junction: Vec<bool> = (0..n).map(|k| pole(pcs[k].eval(params[k].1)) && pole(pcs[(k + 1) % n].eval(params[(k + 1) % n].0))).collect();
    let Some(first) = (0..n).find(|&k| junction[(k + n - 1) % n]) else { return };
    let mut runs: Vec<Vec<usize>> = vec![];
    for i in 0..n {
        let k = (first + i) % n;
        if i == 0 || junction[(k + n - 1) % n] {
            runs.push(vec![]);
        }
        runs.last_mut().unwrap().push(k);
    }
    if runs.len() > 5 {
        return;
    }
    for run in &runs {
        for w in run.windows(2) {
            let (prev, st) = (pcs[w[0]].eval(params[w[0]].1), pcs[w[1]].eval(params[w[1]].0));
            let du = ((prev.x - st.x) / TAU).round() * TAU;
            if du != 0.0 {
                pcs[w[1]] = shift2(&pcs[w[1]], Vec2::new(du, 0.0));
            }
        }
    }
    // 3. the whole-turn copy of every run after the first: span at most a turn, the face's orientation, smallest region
    let samples: Vec<Vec<Vec2>> = pcs.iter().zip(&params).map(|(pc, &(ta, tb))| (0..=16).map(|i| pc.eval(ta + (tb - ta) * i as f64 / 16.0)).collect()).collect();
    // (a run's own reference: the u of its first point, so the candidates are whole turns around the previous run's end)
    let m = runs.len() - 1;
    let mut best: Option<(f64, Vec<f64>)> = None;
    for code in 0..5usize.pow(m as u32) {
        let mut shift = vec![0.0; runs.len()];
        for r in 1..runs.len() {
            let prev_end = {
                let k = *runs[r - 1].last().unwrap();
                samples[k].last().unwrap().x + shift[r - 1]
            };
            let start = samples[runs[r][0]][0].x;
            let base = ((prev_end - start) / TAU).round() * TAU;
            shift[r] = base + ((code / 5usize.pow(r as u32 - 1)) % 5) as f64 * TAU - 2.0 * TAU;
        }
        let mut poly: Vec<Vec2> = vec![];
        for (run, &d) in runs.iter().zip(&shift) {
            for &k in run {
                poly.extend(samples[k].iter().map(|q| Vec2::new(q.x + d, q.y)));
            }
        }
        // (the loop closes over a pole line: the runs start and end on poles, where u is free)
        let (lo, hi) = poly.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), q| (lo.min(q.x), hi.max(q.x)));
        if hi - lo > TAU * (1.0 + 1e-9) {
            continue;
        }
        let area = poly_area(&poly);
        if (area > 0.0) != sense {
            continue;
        }
        if best.as_ref().is_none_or(|(a, _)| area.abs() < *a) {
            best = Some((area.abs(), shift));
        }
    }
    let Some((_, shift)) = best else { return };
    for (run, &d) in runs.iter().zip(&shift) {
        for &k in run {
            b.coedges[cs[k].idx()].pcurve = Some(if d != 0.0 { shift2(&pcs[k], Vec2::new(d, 0.0)) } else { pcs[k].clone() });
        }
    }
}

/// Wire-level edge chains (seam-split arcs = one oracle edge; probe
/// `boss`: the boss's bottom arc outside the box is a single edge
/// `F2.C0|F4.S.e1` running through the seam point (43,0,-10)). Moved to
/// ck-topo [`Body::wire_chains`], which `Body::edges_json` now uses.
pub fn wire_chains(b: &Body) -> Vec<Vec<ck_topo::body::EdgeId>> {
    b.wire_chains()
}

/// Copy of `b` with faces in `order` (live faces not listed are dropped);
/// vertices and edges are re-created in face-walk order, pcurves kept.
pub fn rebuild_in_order(b: &Body, order: &[ck_topo::body::FaceId]) -> Body {
    let mut out = copy_in_order(b, order);
    ck_topo::region::rebuild_lumps(&mut out);
    out
}

/// [`rebuild_in_order`] for faces whose lumps in `b` are right and that the copy leaves as they were (the lumps a
/// combine does not touch, or the whole target or tool lump it lifts out): a void shell goes back to the outer shell
/// of its own lump without the containment search (see `rebuild_lumps_with_membership`).
pub fn rebuild_in_order_keeping_lumps(b: &Body, order: &[ck_topo::body::FaceId]) -> Body {
    let mut out = copy_in_order(b, order);
    let key: Vec<Option<usize>> = order.iter().map(|&f| Some(b.face_lump(f).idx())).collect();
    ck_topo::region::rebuild_lumps_with_membership(&mut out, &key);
    out
}

/// The faces of `b` in `order`, copied with their edges and vertices into a body of one shell (face `k` of the copy
/// is `order[k]`). They keep their tolerances.
fn copy_in_order(b: &Body, order: &[ck_topo::body::FaceId]) -> Body {
    let mut out = Body::new();
    let lump = out.add_lump();
    let shell = out.add_shell(lump);
    let mut vmap = vec![None; b.vertices.len()];
    let mut emap = vec![None; b.edges.len()];
    for &f in order {
        let face = b.face(f);
        let nf = out.add_face(shell, face.surface.clone(), face.sense, face.name.clone());
        out.faces[nf.idx()].absorbed = face.absorbed.clone();
        for &l in &face.loops {
            let nl = out.add_loop(nf);
            for &c in &b.lp(l).coedges {
                let ce = b.coedge(c).clone();
                let e = ce.edge;
                let ne = match emap[e.idx()] {
                    Some(x) => x,
                    None => {
                        let ed = b.edge(e).clone();
                        let mut vid = |v: ck_topo::body::VertexId, o: &mut Body| match vmap[v.idx()] {
                            Some(x) => x,
                            None => {
                                let x = o.add_vertex(b.vertex(v).p);
                                o.vertices[x.idx()].tol = b.vertex(v).tol;
                                vmap[v.idx()] = Some(x);
                                x
                            }
                        };
                        let v0 = vid(ed.v0, &mut out);
                        let v1 = vid(ed.v1, &mut out);
                        let x = out.add_edge(ed.curve, ed.t0, ed.t1, v0, v1);
                        out.edges[x.idx()].tol = ed.tol;
                        emap[e.idx()] = Some(x);
                        x
                    }
                };
                out.add_coedge(nl, ne, ce.rev, ce.pcurve);
            }
        }
    }
    out
}

#[cfg(test)]
mod max_pair_dist_tests {
    use super::*;

    #[test]
    fn matches_all_pairs_to_the_bit() {
        let mut x = 0x2545_f491_4f6c_dd1du64;
        let mut next = move || {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            (x >> 11) as f64 / (1u64 << 53) as f64
        };
        for round in 0..400 {
            let n = round % 41;
            // spread, offset far from the origin, on a circle (every point as far from the middle), and repeats
            let (scale, off) = ([1.0, 1e-6, 1e6][round % 3], [0.0, 1e7][round / 3 % 2]);
            let pts: Vec<Vec3> = (0..n)
                .map(|i| {
                    if round % 5 == 0 {
                        let a = i as f64 / n as f64 * std::f64::consts::TAU;
                        Vec3::new(off + scale * a.cos(), scale * a.sin(), 0.0)
                    } else if round % 7 == 0 {
                        Vec3::new(off, scale * (i % 3) as f64, 0.0)
                    } else {
                        Vec3::new(off + scale * next(), scale * next(), scale * next())
                    }
                })
                .collect();
            let mut all = 0.0f64;
            for p in &pts {
                for q in &pts {
                    all = all.max(p.dist(*q));
                }
            }
            assert_eq!(max_pair_dist(&pts).to_bits(), all.to_bits(), "round {round}");
        }
    }
}
