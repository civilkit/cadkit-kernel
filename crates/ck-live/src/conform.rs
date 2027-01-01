//! One representation for intersection curves.
//!
//! A spline edge between two faces is a fit: its knots, its size and its parameter come out of a march and jump from one
//! rebuild to the next, though the curve itself moves smoothly. So such an edge is written again in a form that depends on
//! the shape alone: stations at even fractions of its arc length, each put exactly on both surfaces, joined by cubics with the
//! exact tangent. The same step after blending ([`resolve`]) puts the blended curve on the blended surfaces, so it is exact even
//! where its points do not move along straight lines.

use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::nurbs::bspline::BSplineCurve;
use ck_geom::surface::Surface;
use ck_geom::{Vec2, Vec3};
use ck_topo::body::*;

/// An edge written by its stations.
#[derive(Clone, Debug)]
pub struct Free {
    pub e: EdgeId,
    /// Cubic pieces.
    pub n: usize,
    pub c: [CoedgeId; 2],
    /// A closed curve whose vertex belongs to no other edge: where it starts is a choice.
    pub loose: bool,
    /// Ends (first, last) at a corner that only cuts the curve between the same two faces in pieces: where it is, is a choice too (a march
    /// starts anywhere). Such pieces make a chain, and every body cuts it at the same shares of its length as the first one does.
    pub cut: [bool; 2],
    /// Where the ends are along the chain (0..1), walked so that the piece of the smallest index comes first.
    pub at: [f64; 2],
}

/// A piece of the chain an edge belongs to: the edge (index of its `Free`), whether it runs along, and what brings its (u, v) to
/// those of the first piece asked for.
#[derive(Clone, Copy)]
struct Piece {
    i: usize,
    along: bool,
    shift: [Vec2; 2],
}

/// Smallest sine of the angle between the two faces along a free edge.
const CROSSING: f64 = 0.03;
/// How far the cubics may leave the surfaces between stations (mm) before more stations are used.
const FIT: f64 = 1e-7;
/// How far a blended curve may leave its faces between stations (mm).
const ON: f64 = 1e-6;
const MOST: usize = 256;
/// A corner nearer than this to its place in the first body did not jump (mm).
const STRAY: f64 = 1e-6;

struct Foot {
    p: Vec3,
    n: Vec3,
    uv: Vec2,
}

fn foot(s: &Surface, p: Vec3, hint: Option<Vec2>) -> Foot {
    let (u, v, q) = match (s, hint) {
        (Surface::BSpline(_), Some(h)) => s.closest_point_near(p, (h.x, h.y)),
        _ => s.closest_point(p),
    };
    Foot { p: q, n: s.normal(u, v), uv: Vec2::new(u, v) }
}

/// `p` moved onto both surfaces, the direction of their intersection there and the two parameter points; None when they are
/// nearly tangent or the search does not settle.
pub fn on_both(a: &Surface, b: &Surface, mut p: Vec3, hint: &mut [Option<Vec2>; 2]) -> Option<(Vec3, Vec3)> {
    for _ in 0..8 {
        let (f, g) = (foot(a, p, hint[0]), foot(b, p, hint[1]));
        *hint = [Some(f.uv), Some(g.uv)];
        let c = f.n.dot(g.n);
        let d = 1.0 - c * c;
        if !(d > CROSSING * CROSSING) {
            return None;
        }
        let (x, y) = ((f.p - p).dot(f.n), (g.p - p).dot(g.n));
        // p + i n1 + j n2 on both tangent planes
        let (i, j) = ((x - c * y) / d, (y - c * x) / d);
        let step = f.n * i + g.n * j;
        p = p + step;
        if step.len() < 1e-11 * (1.0 + p.len()) {
            return Some((p, f.n.cross(g.n).normalize()));
        }
    }
    None
}

/// Knots and points of the cubics through `p` with the derivatives `t`, over 0..1.
pub(crate) fn hermite<P: Copy + std::ops::Add<Output = P> + std::ops::Sub<Output = P> + std::ops::Mul<f64, Output = P>>(p: &[P], t: &[P]) -> (Vec<f64>, Vec<P>) {
    let n = p.len() - 1;
    let h = 1.0 / n as f64;
    let mut knots = vec![0.0; 4];
    let mut ctrl = vec![p[0], p[0] + t[0] * (h / 3.0)];
    for i in 1..n {
        let k = i as f64 / n as f64;
        knots.extend([k, k]);
        ctrl.extend([p[i] - t[i] * (h / 3.0), p[i] + t[i] * (h / 3.0)]);
    }
    knots.extend([1.0; 4]);
    ctrl.extend([p[n] - t[n] * (h / 3.0), p[n]]);
    (knots, ctrl)
}

/// The spline edges of `b` that cross at a clear angle, with a station count that keeps the cubics on the surfaces.
pub fn find(b: &Body) -> Vec<Free> {
    let mut at: Vec<Vec<EdgeId>> = vec![vec![]; b.vertices.len()];
    for e in b.edge_ids() {
        at[b.edge(e).v0.idx()].push(e);
        at[b.edge(e).v1.idx()].push(e);
    }
    let mut out = vec![];
    for e in b.edge_ids() {
        let ed = b.edge(e);
        let cs = b.edge_coedges(e);
        if !matches!(ed.curve, Curve::BSpline(_)) || cs.len() != 2 || b.coedge_face(cs[0]) == b.coedge_face(cs[1]) {
            continue;
        }
        let f = Free { e, n: 8, c: [cs[0], cs[1]], loose: ed.v0 == ed.v1 && at[ed.v0.idx()].len() == 2, cut: [false; 2], at: [0.0, 1.0] };
        out.push(f);
        match pieces_for(b, &out, out.len() - 1) {
            Some(n) => out.last_mut().unwrap().n = n,
            None => drop(out.pop()),
        }
    }
    // the corners that only cut a curve
    let had = out.clone();
    for (v, es) in at.iter().enumerate() {
        let [d, e] = es[..] else { continue };
        let find = |e: EdgeId| out.iter().position(|f| f.e == e && !f.loose);
        let (Some(i), Some(j)) = (find(d), find(e)) else { continue };
        if i != j && only_cuts(b, &out[i], &out[j], VertexId(v as u32)) {
            for k in [i, j] {
                let ed = b.edge(out[k].e);
                let end = usize::from(ed.v1.idx() == v);
                out[k].cut[end] = true;
            }
        }
    }
    shares(b, &mut out);
    for i in 0..out.len() {
        if out[i].cut == [false; 2] {
            continue;
        }
        let all = chain(b, &out, i);
        // (a ring without a corner that stays has no place to begin)
        let ns: Option<Vec<usize>> = all.as_ref().and_then(|c| c.iter().map(|p| pieces_for(b, &out, p.i)).collect());
        match (all, ns) {
            (Some(c), Some(ns)) => c.iter().zip(ns).for_each(|(p, n)| out[p.i].n = n),
            (c, _) => {
                let whole = c.map_or_else(|| ring(b, &out, i), |c| c.iter().map(|p| p.i).collect());
                whole.into_iter().for_each(|k| out[k] = had[k].clone());
            }
        }
    }
    shares(b, &mut out);
    out
}

/// Note where the pieces of every chain begin and end.
fn shares(b: &Body, free: &mut [Free]) {
    for i in 0..free.len() {
        if free[i].cut == [false; 2] {
            continue;
        }
        let Some(mut all) = chain(b, free, i) else { continue };
        if turned(&all) {
            all.reverse();
            all.iter_mut().for_each(|p| p.along = !p.along);
        }
        if all[0].i != i {
            continue;
        }
        let ls: Vec<f64> = all.iter().map(|p| Lengths::new(b, &free[p.i]).total()).collect();
        let total: f64 = ls.iter().sum();
        let mut x = 0.0;
        let mut from = 0.0;
        for (k, (p, l)) in all.iter().zip(&ls).enumerate() {
            x += l;
            let to = if k + 1 == all.len() { 1.0 } else { x / total };
            free[p.i].at = if p.along { [from, to] } else { [to, from] };
            from = to;
        }
    }
}

/// Whether a chain is walked the other way than its shares are counted.
fn turned(all: &[Piece]) -> bool {
    all[0].i > all[all.len() - 1].i
}

/// Whether a corner that only cuts a curve is at another place in the rebuilt body `raw` than in its form `b` with `free`.
pub fn strays(raw: &Body, b: &Body, free: &[Free]) -> bool {
    free.iter().any(|f| {
        let ed = b.edge(f.e);
        [ed.v0, ed.v1].into_iter().zip(f.cut).any(|(v, cut)| cut && (raw.vertex(v).p - b.vertex(v).p).len() > STRAY)
    })
}

/// How many cubics keep piece `i` on its faces.
fn pieces_for(b: &Body, free: &[Free], i: usize) -> Option<usize> {
    let mut all = free.to_vec();
    loop {
        let n = all[i].n;
        let mut one = b.clone_edge(all[i].e);
        let d = write(b, &all, i, None, &mut one)?;
        if d <= FIT || n * 2 > MOST && d <= 10.0 * FIT {
            return Some(n);
        }
        if n * 2 > MOST {
            return None;
        }
        all[i].n = 2 * n;
    }
}

/// Whether `f` and `g`, which meet in `v` with no other edge, are one curve there: between the same faces, and not cut at a seam.
fn only_cuts(b: &Body, f: &Free, g: &Free, v: VertexId) -> bool {
    let end = |f: &Free, k: usize| {
        let ed = b.edge(f.e);
        b.coedge_uv(f.c[k], if ed.v0 == v { ed.t0 } else { ed.t1 }, None)
    };
    if b.edge(f.e).v0 == b.edge(f.e).v1 || b.edge(g.e).v0 == b.edge(g.e).v1 {
        return false;
    }
    (0..2).all(|k| {
        let face = b.coedge_face(f.c[k]);
        let Some(m) = (0..2).find(|&m| b.coedge_face(g.c[m]) == face) else { return false };
        let (p, q) = (end(f, k), end(g, m));
        let (pu, pv) = b.face(face).surface.periods();
        let seam = |x: f64, p: Option<f64>| p.map_or(false, |p| (x / p - (x / p).round()).abs() < 1e-7);
        (p.x - q.x).abs() + (p.y - q.y).abs() < 1e-5 && !seam(p.x, pu) && !seam(p.y, pv)
    })
}

/// The edge after `p` over a corner that only cuts.
fn after(b: &Body, free: &[Free], p: Piece) -> Option<Piece> {
    let f = &free[p.i];
    let ed = b.edge(f.e);
    if !f.cut[usize::from(p.along)] {
        return None;
    }
    let (v, t) = if p.along { (ed.v1, ed.t1) } else { (ed.v0, ed.t0) };
    let (i, along) = free.iter().enumerate().filter(|(i, _)| *i != p.i).find_map(|(i, g)| {
        let d = b.edge(g.e);
        if g.cut[0] && d.v0 == v { Some((i, true)) } else if g.cut[1] && d.v1 == v { Some((i, false)) } else { None }
    })?;
    let g = &free[i];
    let d = b.edge(g.e);
    let mut shift = p.shift;
    for k in 0..2 {
        let face = b.coedge_face(f.c[k]);
        let m = (0..2).find(|&m| b.coedge_face(g.c[m]) == face)?;
        let (x, y) = (b.coedge_uv(f.c[k], t, None), b.coedge_uv(g.c[m], if along { d.t0 } else { d.t1 }, None));
        let (pu, pv) = b.face(face).surface.periods();
        let whole = |x: f64, p: Option<f64>| p.map_or(0.0, |p| (x / p).round() * p);
        shift[k] = shift[k] + Vec2::new(whole(x.x - y.x, pu), whole(x.y - y.y, pv));
    }
    Some(Piece { i, along, shift })
}

/// The chain through piece `i`, in its direction; None when it is a ring.
fn chain(b: &Body, free: &[Free], i: usize) -> Option<Vec<Piece>> {
    let one = |along| Piece { i, along, shift: [Vec2::ZERO; 2] };
    let walk = |mut p: Piece| {
        let mut out = vec![];
        while let Some(q) = after(b, free, p) {
            if q.i == i || out.len() > free.len() {
                return None;
            }
            out.push(q);
            p = q;
        }
        Some(out)
    };
    let mut c: Vec<Piece> = walk(one(false))?.into_iter().rev().map(|p| Piece { along: !p.along, ..p }).collect();
    c.push(one(true));
    c.extend(walk(one(true))?);
    Some(c)
}

/// The pieces of a ring through `i`.
fn ring(b: &Body, free: &[Free], i: usize) -> Vec<usize> {
    let mut out = vec![i];
    let mut p = Piece { i, along: true, shift: [Vec2::ZERO; 2] };
    while let Some(q) = after(b, free, p).filter(|q| !out.contains(&q.i)) {
        out.push(q.i);
        p = q;
    }
    out
}

/// A rewritten edge: its curve and the pcurves of its two coedges.
pub struct New {
    pub curve: Curve,
    pub pc: [Option<Curve2>; 2],
    /// Where its ends are, for those that are a choice.
    pub ends: [Option<Vec3>; 2],
}

trait CloneEdge {
    fn clone_edge(&self, e: EdgeId) -> New;
}
impl CloneEdge for Body {
    fn clone_edge(&self, _: EdgeId) -> New {
        New { curve: Curve::Line { o: Vec3::ZERO, d: Vec3::X }, pc: [None, None], ends: [None; 2] }
    }
}

/// The length along an edge, from which places at a given length are found.
struct Lengths {
    t: (f64, f64),
    /// Speed and length at even steps of the parameter.
    v: Vec<f64>,
    l: Vec<f64>,
}

impl Lengths {
    fn new(b: &Body, f: &Free) -> Lengths {
        let ed = b.edge(f.e);
        let m = (8 * f.n).max(64);
        let mut o = Lengths { t: (ed.t0, ed.t1), v: vec![], l: vec![0.0; m + 1] };
        o.v = (0..=m).map(|i| ed.curve.deriv(o.at(i)).len()).collect();
        let (v, dt) = (&o.v, (ed.t1 - ed.t0) / m as f64);
        // cumulative length: the trapezium with the end correction of neighbouring slopes (fourth order)
        for i in 0..m {
            let a = if i > 0 { v[i - 1] } else { 3.0 * v[0] - 3.0 * v[1] + v[2] };
            let c = if i + 2 <= m { v[i + 2] } else { 3.0 * v[m] - 3.0 * v[m - 1] + v[m - 2] };
            o.l[i + 1] = o.l[i] + dt * (13.0 * (v[i] + v[i + 1]) - a - c) / 24.0;
        }
        o
    }

    fn at(&self, i: usize) -> f64 {
        self.t.0 + (self.t.1 - self.t.0) * i as f64 / (self.l.len() - 1) as f64
    }

    fn total(&self) -> f64 {
        self.l[self.l.len() - 1]
    }

    /// The parameter `x` along the edge.
    fn find(&self, x: f64) -> f64 {
        let (l, v, m) = (&self.l, &self.v, self.l.len() - 1);
        let i = l.partition_point(|&y| y <= x).clamp(1, m) - 1;
        let w = l[i + 1] - l[i];
        let g = if w > 0.0 { ((x - l[i]) / w).clamp(0.0, 1.0) } else { 0.0 };
        // (inside one step: the speed changes linearly)
        let (a, c) = (v[i], v[i + 1]);
        let h = if (c - a).abs() > 1e-9 * a { let k = (c - a) / a; ((1.0 + k * (2.0 + k) * g).max(0.0).sqrt() - 1.0) / k } else { g };
        self.at(i) + (self.t.1 - self.t.0) / m as f64 * h
    }

    /// How far along the parameter `t` is.
    fn upto(&self, t: f64) -> f64 {
        let m = self.l.len() - 1;
        let i = (((t - self.t.0) / (self.t.1 - self.t.0)) * m as f64).floor().clamp(0.0, m as f64 - 1.0) as usize;
        self.l[i] + (self.l[i + 1] - self.l[i]) * ((t - self.at(i)) / ((self.t.1 - self.t.0) / m as f64))
    }
}

/// Piece `i` of `free` on `b` in station form, into `new`: at even fractions of its length, or of its share of the chain it belongs to.
/// Returns how far the cubics leave the surfaces between stations. `anchor`: where a loose loop starts.
fn write(b: &Body, free: &[Free], i: usize, anchor: Option<Vec3>, new: &mut New) -> Option<f64> {
    let f = &free[i];
    if f.cut != [false; 2] {
        return write_share(b, free, i, new);
    }
    let ed = b.edge(f.e);
    let l = Lengths::new(b, f);
    let total = l.total();
    if !(total > 1e-9) {
        return None;
    }
    // a loose loop starts next to the template's start
    let off = match anchor {
        Some(q) if f.loose => l.upto(ed.curve.closest_param(q).clamp(ed.t0, ed.t1)),
        _ => 0.0,
    };
    let ts: Vec<f64> = (0..=f.n)
        .map(|j| match j {
            0 if off == 0.0 => ed.t0,
            j if off == 0.0 && j == f.n => ed.t1,
            _ => l.find((off + total * j as f64 / f.n as f64).rem_euclid(total)),
        })
        .collect();
    let raw: Vec<(Vec3, Vec3)> = ts.iter().map(|&t| (ed.curve.eval(t), ed.curve.deriv(t).normalize() * total)).collect();
    let free_end = f.loose && anchor.is_some();
    let ends = [ed.v0, ed.v1].map(|v| (!free_end).then(|| b.vertex(v).p));
    let uv0 = f.c.map(|c| b.coedge_uv(c, ts[0], None));
    let d = fit(b, f, raw, ends, uv0, 0.25, new)?;
    if f.loose {
        let Curve::BSpline(c) = &new.curve else { return None };
        new.ends[0] = Some(c.ctrl[0]);
    }
    Some(d)
}

/// [`write`] for a piece of a chain.
fn write_share(b: &Body, free: &[Free], i: usize, new: &mut New) -> Option<f64> {
    let f = &free[i];
    let all = chain(b, free, i)?;
    let ls: Vec<Lengths> = all.iter().map(|p| Lengths::new(b, &free[p.i])).collect();
    let total: f64 = ls.iter().map(|l| l.total()).sum();
    let back = turned(&all);
    // (from the start of the piece to its end, along the chain as it is walked here)
    let [from, to] = f.at.map(|x| total * if back { 1.0 - x } else { x });
    let share = to - from;
    if !(share > 1e-9) {
        return None;
    }
    let mine = all.iter().position(|p| p.i == i)?;
    // (the walk goes along the piece)
    debug_assert!(all[mine].along);
    // the place `x` along the chain: its point, its direction, its piece and the parameter there
    let place = |x: f64| -> (Vec3, Vec3, usize, f64) {
        let (mut k, mut had) = (0, 0.0);
        while k + 1 < all.len() && x > had + ls[k].total() {
            had += ls[k].total();
            k += 1;
        }
        let x = (x - had).clamp(0.0, ls[k].total());
        let t = ls[k].find(if all[k].along { x } else { ls[k].total() - x });
        let c = &b.edge(free[all[k].i].e).curve;
        let d = c.deriv(t).normalize() * share;
        (c.eval(t), if all[k].along { d } else { -d }, k, t)
    };
    let ed = b.edge(f.e);
    let at = |j: usize| match (j, f.cut) {
        (0, [false, _]) => (ed.curve.eval(ed.t0), ed.curve.deriv(ed.t0).normalize() * share, mine, ed.t0),
        (j, [_, false]) if j == f.n => (ed.curve.eval(ed.t1), ed.curve.deriv(ed.t1).normalize() * share, mine, ed.t1),
        _ => place(from + share * (j as f64 / f.n as f64)),
    };
    let raw: Vec<_> = (0..=f.n).map(at).collect();
    let uv_of = |k: usize, t: f64| -> Option<[Vec2; 2]> {
        let g = &free[all[k].i];
        let mut out = [Vec2::ZERO; 2];
        for s in 0..2 {
            let m = (0..2).find(|&m| b.coedge_face(g.c[m]) == b.coedge_face(f.c[s]))?;
            out[s] = b.coedge_uv(g.c[m], t, None) + all[k].shift[s];
        }
        Some(out)
    };
    let uv0 = uv_of(raw[0].2, raw[0].3)?;
    // (both pieces at a corner have to put it at the same place, to the bit: the faces are taken in the order of their ids)
    let mut ends = [Some(b.vertex(ed.v0).p), Some(b.vertex(ed.v1).p)];
    for (k, r) in [(0, &raw[0]), (1, &raw[f.n])] {
        if f.cut[k] {
            let mut c = f.c;
            let mut uv = uv_of(r.2, r.3)?;
            if b.coedge_face(c[0]).0 > b.coedge_face(c[1]).0 {
                c.swap(0, 1);
                uv.swap(0, 1);
            }
            let s = c.map(|c| &b.face(b.coedge_face(c)).surface);
            let corner = place_of_corner(b, free, &all, &ls, f.at[k])?;
            ends[k] = Some(on_both(s[0], s[1], corner, &mut uv.map(Some))?.0);
            new.ends[k] = ends[k];
        }
    }
    fit(b, f, raw.iter().map(|r| (r.0, r.1)).collect(), ends, uv0, 0.25, new)
}

/// The point of the chain at the share `at` of its length, the same whichever way the chain is walked.
fn place_of_corner(b: &Body, free: &[Free], all: &[Piece], ls: &[Lengths], at: f64) -> Option<Vec3> {
    let (n, back) = (all.len(), turned(all));
    let nth = |i: usize| if back { n - 1 - i } else { i };
    let x = at * (0..n).map(|i| ls[nth(i)].total()).sum::<f64>();
    let mut had = 0.0;
    for i in 0..n {
        let (p, l) = (all[nth(i)], &ls[nth(i)]);
        if x <= had + l.total() || i + 1 == n {
            let x = (x - had).clamp(0.0, l.total());
            return Some(b.edge(free[p.i].e).curve.eval(l.find(if p.along != back { x } else { l.total() - x })));
        }
        had += l.total();
    }
    None
}

/// Put the points `raw` (with their derivative by the fraction) on both faces of `f` and join them.
fn fit(b: &Body, f: &Free, raw: Vec<(Vec3, Vec3)>, ends: [Option<Vec3>; 2], uv0: [Vec2; 2], most: f64, new: &mut New) -> Option<f64> {
    let s = f.c.map(|c| &b.face(b.coedge_face(c)).surface);
    let n = raw.len() - 1;
    let (mut p, mut t, mut uv, mut duv) = (vec![], vec![], [vec![], vec![]], [vec![], vec![]]);
    let mut hint = uv0.map(Some);
    let mut prev = uv0;
    let mut moved = 0f64;
    for (i, &(q, d)) in raw.iter().enumerate() {
        let (mut x, dir) = on_both(s[0], s[1], q, &mut hint)?;
        moved = moved.max((x - q).len());
        // the vertices stay where they are
        if let Some(v) = ends[usize::from(i == n)].filter(|_| i == 0 || i == n) {
            if (v - x).len() > 1e-5 {
                return None;
            }
            x = v;
        }
        let dir = if dir.dot(d) < 0.0 { -dir } else { dir };
        let d = dir * d.dot(dir);
        for k in 0..2 {
            let mut w = hint[k]?;
            let (pu, pv) = s[k].periods();
            if let Some(per) = pu {
                w.x = ck_geom::pcurve::unwrap_near(w.x, prev[k].x, per);
            }
            if let Some(per) = pv {
                w.y = ck_geom::pcurve::unwrap_near(w.y, prev[k].y, per);
            }
            prev[k] = w;
            let g = s[k].derivs1(w.x, w.y);
            let (e, ff, gg) = (g.du.dot(g.du), g.du.dot(g.dv), g.dv.dot(g.dv));
            let det = e * gg - ff * ff;
            if !(det > 1e-18 * e * gg) {
                return None;
            }
            let (a, c) = (d.dot(g.du), d.dot(g.dv));
            uv[k].push(w);
            duv[k].push(Vec2::new((a * gg - c * ff) / det, (c * e - a * ff) / det));
        }
        p.push(x);
        t.push(d);
    }
    // neither the points nor their order may have moved far
    let step = (t[0].len() / n as f64).max(1e-9);
    if moved > most * step || p.windows(2).zip(&t).any(|(w, d)| (w[1] - w[0]).dot(*d) <= 0.0) {
        return None;
    }
    let (knots, ctrl) = hermite(&p, &t);
    let c = BSplineCurve { degree: 3, knots, ctrl, weights: None };
    let mut dev = 0f64;
    for i in 0..n {
        let u = (i as f64 + 0.5) / n as f64;
        let q = c.eval(u);
        for k in 0..2 {
            let g = foot(s[k], q, Some(uv[k][i]));
            dev = dev.max((g.p - q).len());
        }
    }
    for k in 0..2 {
        let had = b.coedge(f.c[k]).pcurve.is_some();
        new.pc[k] = had.then(|| {
            let (knots, ctrl) = hermite(&uv[k], &duv[k]);
            Curve2::BSpline(BSplineCurve { degree: 3, knots, ctrl, weights: None })
        });
    }
    new.curve = Curve::BSpline(c);
    Some(dev)
}

fn put(b: &mut Body, f: &Free, new: New) {
    let ed = b.edge(f.e);
    for (v, p) in [ed.v0, ed.v1].into_iter().zip(new.ends) {
        if let Some(p) = p {
            b.vertices[v.idx()].p = p;
        }
    }
    let e = &mut b.edges[f.e.idx()];
    e.curve = new.curve;
    (e.t0, e.t1) = (0.0, 1.0);
    for (c, pc) in f.c.iter().zip(new.pc) {
        b.coedges[c.idx()].pcurve = pc;
    }
}

/// Every edge of `free` in station form; `t` is the template (for where loose loops start). None when one does not take it.
pub fn canonical(b: &Body, free: &[Free], t: Option<&Body>) -> Option<Body> {
    let mut o = b.clone();
    for i in 0..free.len() {
        one(b, &mut o, free, i, t)?;
    }
    Some(o)
}

/// Curve `i` of [`canonical`]: read from `b`, written in `o`.
pub fn one(b: &Body, o: &mut Body, free: &[Free], i: usize, t: Option<&Body>) -> Option<()> {
    let f = &free[i];
    let mut new = b.clone_edge(f.e);
    write(b, free, i, t.map(|t| t.vertex(t.edge(f.e).v0).p), &mut new)?;
    put(o, f, new);
    Some(())
}

/// The station-form edges of a blended body, put back on its own surfaces.
pub fn resolve(b: &mut Body, free: &[Free]) -> bool {
    // the corners that only cut a curve first: its pieces end there
    let mut done: Vec<VertexId> = vec![];
    for f in free {
        let ed = b.edge(f.e);
        for (v, t) in [(ed.v0, ed.t0), (ed.v1, ed.t1)].into_iter().zip(f.cut).filter(|x| x.1).map(|x| x.0) {
            if done.contains(&v) {
                continue;
            }
            let s = f.c.map(|c| &b.face(b.coedge_face(c)).surface);
            let Some((p, _)) = on_both(s[0], s[1], b.vertex(v).p, &mut f.c.map(|c| Some(b.coedge_uv(c, t, None)))) else { return false };
            b.vertices[v.idx()].p = p;
            done.push(v);
        }
    }
    for f in free {
        let Curve::BSpline(c) = &b.edge(f.e).curve else { return false };
        let mut raw: Vec<(Vec3, Vec3)> = (0..=f.n).map(|j| (c.eval(j as f64 / f.n as f64), c.derivs(j as f64 / f.n as f64, 1)[1])).collect();
        let ed = b.edge(f.e);
        let ends = [ed.v0, ed.v1].map(|v| (!f.loose).then(|| b.vertex(v).p));
        if let [Some(p), Some(q)] = ends {
            // (the ends were placed on their own: the points between go along)
            let (a, z) = (p - raw[0].0, q - raw[f.n].0);
            for (j, (x, d)) in raw.iter_mut().enumerate() {
                *x = *x + a + (z - a) * (j as f64 / f.n as f64);
                *d = *d + z - a;
            }
        }
        let uv0 = f.c.map(|c| b.coedge_uv(c, 0.0, None));
        let mut new = b.clone_edge(f.e);
        // (a blended curve may lie some way off: its points bend; what counts is that it ends up on both faces)
        if !fit(b, f, raw, ends, uv0, 0.02 * f.n as f64, &mut new).map_or(false, |d| d <= ON) {
            return false;
        }
        if f.loose {
            let Curve::BSpline(c) = &new.curve else { return false };
            new.ends[0] = Some(c.ctrl[0]);
        }
        put(b, f, new);
    }
    true
}
