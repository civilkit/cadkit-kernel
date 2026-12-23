//! Self-crossing surfaces: does any part of a body's boundary pass through another part (or through itself)? The volume
//! and topology checks do not see this: a wall that passes through the opposite one leaves every edge on its surfaces,
//! the shell closed and the net volume positive.
//!
//! The test reads only the finished body. Every face is sampled into triangles, triangle pairs that cut each other give a
//! candidate, and the candidate counts only once it is confirmed on the exact surfaces: a point shared by both, inside both
//! faces (not on their boundaries), where the two surfaces are not tangent. The chordal error of the samples therefore
//! cannot produce a finding. Contact without crossing is not reported, and neither is a crossing smaller than the sampling.
//!
//! A planar face is sampled as the polygon of its boundary (with one loop), a curved face of three or four edges as the
//! patch spanned by them (the sides of a loft or a sweep). Other faces are not sampled.

use crate::{face_ent, Issue};
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::{Body, CoedgeId, FaceId};

/// Sample steps per side of a curved face, and the bound on the triangles of the whole body.
const STEPS: (usize, usize) = (20, 64);
const MIN_STEPS: usize = 10;
const MAX_TRIANGLES: usize = 60_000;
/// Surfaces whose unit normals differ by less than this (sine) touch rather than cross.
const TANGENT: f64 = 1e-2;
/// A confirmed point is this far (share of the patch parameter) inside its face.
const INSIDE: f64 = 1e-4;

/// One boundary side of a curved patch: its uv samples in travel order.
struct Side {
    uv: Vec<Vec2>,
}

enum Shape {
    /// The patch spanned by four boundary curves in the surface's uv (a three-sided face has one side of one point).
    Patch(Vec<Option<Side>>),
    Flat { frame: Frame, poly: Vec<Vec2> },
}

struct Patch {
    face: FaceId,
    shape: Shape,
}

struct Tri {
    patch: usize,
    p: [Vec3; 3],
    /// Parameters of the corners: `(s, t)` in the patch, or plane coordinates.
    q: [Vec2; 3],
    lo: Vec3,
    hi: Vec3,
}

/// Travel fraction `f` of coedge `c` as an edge parameter.
fn param(b: &Body, c: CoedgeId, f: f64) -> f64 {
    let ce = b.coedge(c);
    let e = b.edge(ce.edge);
    let f = if ce.rev { 1.0 - f } else { f };
    e.t0 + (e.t1 - e.t0) * f
}

fn samples(b: &Body, c: CoedgeId, n: usize, prev: &mut Option<Vec2>) -> Vec<Vec2> {
    (0..=n)
        .map(|k| {
            let uv = b.coedge_uv(c, param(b, c, k as f64 / n as f64), *prev);
            *prev = Some(uv);
            uv
        })
        .collect()
}

impl Patch {
    /// uv of side `k` at travel fraction `f`, straight between the samples (a confirmed point lies on the surface either
    /// way).
    fn side(sides: &[Option<Side>], k: usize, f: f64) -> Vec2 {
        match &sides[k] {
            Some(s) => {
                let x = f.clamp(0.0, 1.0) * (s.uv.len() - 1) as f64;
                let i = (x.floor() as usize).min(s.uv.len() - 2);
                s.uv[i] + (s.uv[i + 1] - s.uv[i]) * (x - i as f64)
            }
            // the missing side of a three-sided face: the point where the third side ends and the first starts
            None => sides[0].as_ref().map_or(Vec2::new(0.0, 0.0), |s| s.uv[0]),
        }
    }

    fn point(&self, b: &Body, q: Vec2) -> Vec3 {
        match &self.shape {
            Shape::Flat { frame, .. } => frame.o + frame.x * q.x + frame.y * q.y,
            Shape::Patch(sides) => {
                let (s, t) = (q.x, q.y);
                let (c0, c2) = (Self::side(sides, 0, s), Self::side(sides, 2, 1.0 - s));
                let (c1, c3) = (Self::side(sides, 1, t), Self::side(sides, 3, 1.0 - t));
                let (p00, p10) = (Self::side(sides, 0, 0.0), Self::side(sides, 0, 1.0));
                let (p11, p01) = (Self::side(sides, 2, 0.0), Self::side(sides, 2, 1.0));
                let uv = c0 * (1.0 - t) + c2 * t + c3 * (1.0 - s) + c1 * s
                    - (p00 * ((1.0 - s) * (1.0 - t)) + p10 * (s * (1.0 - t)) + p11 * (s * t) + p01 * ((1.0 - s) * t));
                b.face(self.face).surface.eval(uv.x, uv.y)
            }
        }
    }

    /// The point and the two partial derivatives at `q`.
    fn frame_at(&self, b: &Body, q: Vec2) -> (Vec3, Vec3, Vec3) {
        let p = self.point(b, q);
        if let Shape::Flat { frame, .. } = &self.shape {
            return (p, frame.x, frame.y);
        }
        let h = 1e-6;
        let d = |dir: Vec2, x: f64| {
            let k = if x + h > 1.0 { -h } else { h };
            (self.point(b, q + dir * k) - p) * (1.0 / k)
        };
        (p, d(Vec2::new(1.0, 0.0), q.x), d(Vec2::new(0.0, 1.0), q.y))
    }

    fn inside(&self, q: Vec2, tol: f64) -> bool {
        match &self.shape {
            Shape::Patch(_) => q.x > INSIDE && q.x < 1.0 - INSIDE && q.y > INSIDE && q.y < 1.0 - INSIDE,
            Shape::Flat { poly, .. } => {
                let mut odd = false;
                for i in 0..poly.len() {
                    let (a, c) = (poly[i], poly[(i + 1) % poly.len()]);
                    let d = c - a;
                    let l2 = d.dot(d);
                    let t = if l2 > 0.0 { ((q - a).dot(d) / l2).clamp(0.0, 1.0) } else { 0.0 };
                    let off = q - (a + d * t);
                    if off.dot(off) <= tol * tol {
                        return false;
                    }
                    if (a.y > q.y) != (c.y > q.y) && q.x < a.x + (q.y - a.y) / (c.y - a.y) * d.x {
                        odd = !odd;
                    }
                }
                odd
            }
        }
    }
}

/// Ear clipping of a simple polygon.
fn triangulate(p: &[Vec2]) -> Vec<[Vec2; 3]> {
    let cross = |o: Vec2, a: Vec2, c: Vec2| (a.x - o.x) * (c.y - o.y) - (a.y - o.y) * (c.x - o.x);
    let area: f64 = (0..p.len()).map(|i| cross(Vec2::new(0.0, 0.0), p[i], p[(i + 1) % p.len()])).sum();
    let sign = if area < 0.0 { -1.0 } else { 1.0 };
    let mut idx: Vec<usize> = (0..p.len()).collect();
    let mut out = vec![];
    while idx.len() > 3 {
        let n = idx.len();
        let ear = (0..n).find(|&i| {
            let (a, c, d) = (p[idx[(i + n - 1) % n]], p[idx[i]], p[idx[(i + 1) % n]]);
            sign * cross(a, c, d) > 0.0
                && !idx.iter().any(|&j| {
                    let q = p[j];
                    q != a && q != c && q != d && sign * cross(a, c, q) >= 0.0 && sign * cross(c, d, q) >= 0.0 && sign * cross(d, a, q) >= 0.0
                })
        });
        let Some(i) = ear else { break };
        out.push([p[idx[(i + n - 1) % n]], p[idx[i]], p[idx[(i + 1) % n]]]);
        idx.remove(i);
    }
    if idx.len() == 3 {
        out.push([p[idx[0]], p[idx[1]], p[idx[2]]]);
    }
    out
}

fn coedges(b: &Body, l: ck_topo::body::LoopId) -> Vec<CoedgeId> {
    b.lp(l).coedges.iter().copied().filter(|&c| b.coedge(c).alive).collect()
}

/// Adds the triangles of face `f`. Returns the point where a whole line across a curved face, away from its boundary,
/// has collapsed: the two sides of the wall touch there.
fn sample_face(b: &Body, f: FaceId, n: usize, patches: &mut Vec<Patch>, tris: &mut Vec<Tri>) -> Option<Vec3> {
    let face = b.face(f);
    if face.loops.len() != 1 {
        return None;
    }
    let cs = coedges(b, face.loops[0]);
    let k = patches.len();
    let tri = |q: [Vec2; 3], p: [Vec3; 3], tris: &mut Vec<Tri>| {
        let lo = p[0].min(p[1]).min(p[2]);
        let hi = p[0].max(p[1]).max(p[2]);
        tris.push(Tri { patch: k, p, q, lo, hi });
    };
    let mut prev = None;
    if let Surface::Plane { frame } = &face.surface {
        let mut poly = vec![];
        for &c in &cs {
            let s = samples(b, c, n, &mut prev);
            poly.extend_from_slice(&s[..n]);
        }
        // zero-length pieces (the collapsed edge of an apex)
        poly.dedup_by(|a, c| (*a - *c).len() < 1e-9);
        if poly.len() < 3 {
            return None;
        }
        let patch = Patch { face: f, shape: Shape::Flat { frame: *frame, poly: poly.clone() } };
        for q in triangulate(&poly) {
            tri(q, q.map(|q| patch.point(b, q)), tris);
        }
        patches.push(patch);
        return None;
    }
    if !(3..=4).contains(&cs.len()) {
        return None;
    }
    let mut sides: Vec<Option<Side>> = cs.iter().map(|&c| Some(Side { uv: samples(b, c, n, &mut prev) })).collect();
    sides.resize_with(4, || None);
    let patch = Patch { face: f, shape: Shape::Patch(sides) };
    let q = |i: usize, j: usize| Vec2::new(i as f64 / n as f64, j as f64 / n as f64);
    let grid: Vec<Vec3> = (0..=n).flat_map(|i| (0..=n).map(move |j| (i, j))).map(|(i, j)| patch.point(b, q(i, j))).collect();
    let at = |i: usize, j: usize| grid[i * (n + 1) + j];
    let (mut lo, mut hi) = (grid[0], grid[0]);
    for p in &grid {
        lo = lo.min(*p);
        hi = hi.max(*p);
    }
    let weld = 1e-7 * (hi - lo).len();
    for i in 1..n {
        for across in [false, true] {
            let line = |j: usize| if across { at(j, i) } else { at(i, j) };
            if (1..=n).all(|j| line(j).dist(line(0)) < weld) {
                return Some(line(0));
            }
        }
    }
    // the same pinch between two sample lines: the line comes out turned round on the other side of it
    for across in [false, true] {
        let uv = |x: f64, j: usize| {
            let y = j as f64 / n as f64;
            if across { Vec2::new(y, x) } else { Vec2::new(x, y) }
        };
        let chord = |x: f64, j: usize| patch.point(b, uv(x, j)) - patch.point(b, uv(x, 0));
        for i in 0..n {
            let line = |i: usize, j: usize| if across { at(j, i) - at(0, i) } else { at(i, j) - at(i, 0) };
            let j = (1..=n).max_by(|&x, &y| line(i, x).len().total_cmp(&line(i, y).len())).unwrap_or(n);
            let d = line(i, j);
            if !(d.len() > weld && d.dot(line(i + 1, j)) < 0.0) {
                continue;
            }
            let (mut a, mut z) = (i as f64 / n as f64, (i + 1) as f64 / n as f64);
            for _ in 0..50 {
                let m = 0.5 * (a + z);
                if chord(m, j).dot(d) > 0.0 {
                    a = m;
                } else {
                    z = m;
                }
            }
            // a line that only turns (a twisted face) keeps its length
            if (1..=n).all(|j| chord(a, j).len() < weld) {
                return Some(patch.point(b, uv(a, 0)));
            }
        }
    }
    for i in 0..n {
        for j in 0..n {
            tri([q(i, j), q(i + 1, j), q(i + 1, j + 1)], [at(i, j), at(i + 1, j), at(i + 1, j + 1)], tris);
            tri([q(i, j), q(i + 1, j + 1), q(i, j + 1)], [at(i, j), at(i + 1, j + 1), at(i, j + 1)], tris);
        }
    }
    patches.push(patch);
    None
}

/// Where the plane of `t` cuts triangle `v` (distances `d` from it): the interval along `dir`, with its end points.
fn cut(v: &[Vec3; 3], d: [f64; 3], dir: Vec3) -> Option<[(f64, Vec3); 2]> {
    let mut pts: Vec<(f64, Vec3)> = vec![];
    for i in 0..3 {
        let j = (i + 1) % 3;
        if d[i] == 0.0 {
            pts.push((v[i].dot(dir), v[i]));
        }
        if d[i] * d[j] < 0.0 {
            let p = v[i] + (v[j] - v[i]) * (d[i] / (d[i] - d[j]));
            pts.push((p.dot(dir), p));
        }
    }
    pts.sort_by(|a, b| a.0.total_cmp(&b.0));
    Some([*pts.first()?, *pts.last()?])
}

/// A point of the segment along which two triangles cut each other; `None` when they do not (touching included).
fn meet(a: &Tri, c: &Tri, eps: f64) -> Option<Vec3> {
    let normal = |t: &Tri| (t.p[1] - t.p[0]).cross(t.p[2] - t.p[0]).try_normalize();
    let (na, nc) = (normal(a)?, normal(c)?);
    let dist = |v: &[Vec3; 3], o: Vec3, n: Vec3| {
        v.map(|p| {
            let d = (p - o).dot(n);
            if d.abs() < eps {
                0.0
            } else {
                d
            }
        })
    };
    let da = dist(&a.p, c.p[0], nc);
    let dc = dist(&c.p, a.p[0], na);
    let one_side = |d: [f64; 3]| d.iter().all(|&x| x >= 0.0) || d.iter().all(|&x| x <= 0.0);
    if one_side(da) || one_side(dc) {
        return None;
    }
    let dir = na.cross(nc).try_normalize()?;
    let (ia, ic) = (cut(&a.p, da, dir)?, cut(&c.p, dc, dir)?);
    let lo = if ia[0].0 > ic[0].0 { ia[0] } else { ic[0] };
    let hi = if ia[1].0 < ic[1].0 { ia[1] } else { ic[1] };
    (hi.0 - lo.0 > eps).then(|| (lo.1 + hi.1) * 0.5)
}

/// The parameters of `x` in triangle `t`.
fn param_in(t: &Tri, x: Vec3) -> Vec2 {
    let (u, v, w) = (t.p[1] - t.p[0], t.p[2] - t.p[0], x - t.p[0]);
    let (uu, uv, vv) = (u.dot(u), u.dot(v), v.dot(v));
    let det = uu * vv - uv * uv;
    if det <= 0.0 {
        return t.q[0];
    }
    let (wu, wv) = (w.dot(u), w.dot(v));
    let (s, r) = ((vv * wu - uv * wv) / det, (uu * wv - uv * wu) / det);
    t.q[0] + (t.q[1] - t.q[0]) * s + (t.q[2] - t.q[0]) * r
}

/// Newton on `A(a) = C(c)` from the candidate; the common point when it lies inside both faces and the surfaces cross there.
fn confirm(b: &Body, patches: &[Patch], ta: &Tri, tc: &Tri, x: Vec3, size: f64, steps: usize) -> Option<Vec3> {
    let (pa, pc) = (&patches[ta.patch], &patches[tc.patch]);
    let (mut a, mut c) = (param_in(ta, x), param_in(tc, x));
    let clamp = |p: &Patch, q: Vec2| match p.shape {
        Shape::Patch(_) => Vec2::new(q.x.clamp(0.0, 1.0), q.y.clamp(0.0, 1.0)),
        Shape::Flat { .. } => q,
    };
    let mut last = f64::INFINITY;
    for it in 0..25 {
        let (p, au, av) = pa.frame_at(b, a);
        let (q, cu, cv) = pc.frame_at(b, c);
        let r = p - q;
        if r.len() < 1e-8 * size {
            let (na, nc) = (au.cross(av).try_normalize()?, cu.cross(cv).try_normalize()?);
            let same = ta.patch == tc.patch && (a - c).len() < 0.25 / steps as f64;
            let tol = 1e-6 * size;
            return (!same && na.cross(nc).len() > TANGENT && pa.inside(a, tol) && pc.inside(c, tol)).then_some(p);
        }
        if it % 4 == 3 {
            if !(r.len() < 0.5 * last) {
                return None;
            }
            last = r.len();
        }
        // the smallest step that closes the gap: d = -J^T (J J^T)^-1 r
        let j = [au, av, cu * -1.0, cv * -1.0];
        let mut m = [[0.0f64; 3]; 3];
        for col in j {
            let v = [col.x, col.y, col.z];
            for (row, mr) in m.iter_mut().enumerate() {
                for (k, e) in mr.iter_mut().enumerate() {
                    *e += v[row] * v[k];
                }
            }
        }
        let mu = 1e-12 * (m[0][0] + m[1][1] + m[2][2]);
        for (k, mr) in m.iter_mut().enumerate() {
            mr[k] += mu;
        }
        let col = |k: usize| Vec3::new(m[0][k], m[1][k], m[2][k]);
        let (c0, c1, c2) = (col(0), col(1), col(2));
        let det = c0.dot(c1.cross(c2));
        if !(det.abs() > 0.0) {
            return None;
        }
        let y = Vec3::new(r.dot(c1.cross(c2)), c0.dot(r.cross(c2)), c0.dot(c1.cross(r))) * (1.0 / det);
        a = clamp(pa, a - Vec2::new(j[0].dot(y), j[1].dot(y)));
        c = clamp(pc, c - Vec2::new(j[2].dot(y), j[3].dot(y)));
    }
    None
}

/// The first place where the boundary of `b` crosses itself.
pub fn self_crossing(b: &Body) -> Option<Issue> {
    let faces: Vec<FaceId> = b.face_ids().collect();
    let curved: Vec<&Surface> = faces.iter().map(|&f| &b.face(f).surface).filter(|s| !matches!(s, Surface::Plane { .. })).collect();
    let spans = curved
        .iter()
        .filter_map(|s| match s {
            Surface::BSpline(bs) => Some([&bs.knots_u, &bs.knots_v].map(|k| k.windows(2).filter(|w| w[1] > w[0]).count())),
            _ => None,
        })
        .flatten()
        .max()
        .unwrap_or(1);
    let steps = (4 * spans).clamp(STEPS.0, STEPS.1).min(((MAX_TRIANGLES / (2 * faces.len().max(1))) as f64).sqrt() as usize).max(MIN_STEPS)
        // even, so that the middle of a face is a sample line (a symmetric half turn pinches it there)
        & !1;
    let (mut patches, mut tris) = (vec![], vec![]);
    for &f in &faces {
        if let Some(p) = sample_face(b, f, steps, &mut patches, &mut tris) {
            return Some(Issue { code: "FACE_CROSS", entity: face_ent(b, f), detail: format!("the surface is pinched to a point near ({:.3}, {:.3}, {:.3})", p.x, p.y, p.z) });
        }
    }
    let inf = f64::INFINITY;
    let (lo, hi) = tris.iter().fold((Vec3::new(inf, inf, inf), Vec3::new(-inf, -inf, -inf)), |(l, h), t| (l.min(t.lo), h.max(t.hi)));
    let size = (hi - lo).len();
    if !(size > 0.0 && size.is_finite()) {
        return None;
    }
    let eps = 1e-9 * size;
    let weld = 1e-7 * size;
    // pairs that share a cell of a uniform grid; each pair is taken in the one cell that holds the low corner of the
    // overlap of their boxes
    let extent = |t: &Tri| (t.hi.x - t.lo.x).max(t.hi.y - t.lo.y).max(t.hi.z - t.lo.z);
    let cell = (2.0 * tris.iter().map(extent).sum::<f64>() / tris.len().max(1) as f64).max(size / 128.0);
    let key = |p: Vec3| [((p.x - lo.x) / cell) as i32, ((p.y - lo.y) / cell) as i32, ((p.z - lo.z) / cell) as i32];
    let mut cells: Vec<([i32; 3], u32)> = vec![];
    for (i, t) in tris.iter().enumerate() {
        let (a, c) = (key(t.lo), key(t.hi));
        for x in a[0]..=c[0] {
            for y in a[1]..=c[1] {
                for z in a[2]..=c[2] {
                    cells.push(([x, y, z], i as u32));
                }
            }
        }
    }
    cells.sort_unstable();
    for group in cells.chunk_by(|a, c| a.0 == c.0) {
        for (i, &(k, ia)) in group.iter().enumerate() {
            let a = &tris[ia as usize];
            for &(_, ic) in &group[i + 1..] {
                let c = &tris[ic as usize];
                if a.lo.x > c.hi.x || c.lo.x > a.hi.x || a.lo.y > c.hi.y || c.lo.y > a.hi.y || a.lo.z > c.hi.z || c.lo.z > a.hi.z || key(a.lo.max(c.lo)) != k {
                    continue;
                }
                let flat = a.patch == c.patch && matches!(patches[a.patch].shape, Shape::Flat { .. });
                if flat || a.p.iter().any(|p| c.p.iter().any(|q| p.dist2(*q) < weld * weld)) {
                    continue;
                }
                let Some(x) = meet(a, c, eps) else { continue };
                if let Some(p) = confirm(b, &patches, a, c, x, size, steps) {
                    let (fa, fc) = (face_ent(b, patches[a.patch].face), face_ent(b, patches[c.patch].face));
                    return Some(Issue {
                        code: "FACE_CROSS",
                        entity: if fa == fc { fa } else { format!("{fa}|{fc}") },
                        detail: format!("the surface crosses itself near ({:.3}, {:.3}, {:.3})", p.x, p.y, p.z),
                    });
                }
            }
        }
    }
    None
}
