//! Where the structure changes next.
//!
//! Most changes happen at a place that can be computed: an edge shrinks to nothing, a corner reaches a face, a round wall reaches a
//! flat or a round one. Corners and walls nearly always move straight, so two samples of one structure tell the place exactly, long
//! before the hand gets there. What is found is a wish for two samples, just before and just after it; nothing is proven by it.

use crate::group::Group;
use crate::interp;
use crate::skin::FaceSkin;
use ck_geom::surface::Surface;
use ck_geom::Vec3;

/// A place where the structure should change.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Change {
    pub at: f64,
    /// "edge", "corner" or "wall": what vanishes or arrives.
    pub kind: &'static str,
    /// How fast the size that vanishes goes (mm by unit of `s`).
    pub rate: f64,
}

/// Size (mm) the thing that vanishes should have in the samples next to the place.
const SIZE: f64 = 0.02;
/// Closer than this counts as being there (mm).
const THERE: f64 = 1e-6;
/// Pairs looked at for one answer.
const MOST: usize = 2_000_000;

impl Change {
    /// How far before and after the place to sample, for a stretch of the length `gap`.
    pub fn margin(&self, gap: f64) -> f64 {
        (SIZE / self.rate.abs().max(1e-9)).clamp(1e-5 * gap, 1e-2 * gap)
    }
}

impl Group {
    /// The first change past column `i` on the way to `end` (either side), from how things go between it and the column next to it.
    pub fn next_change(&self, i: usize, end: f64) -> Option<Change> {
        let from = self.cols[i].s;
        let up = end > from;
        // (what lies behind tells how it goes on)
        let j = match (i.checked_sub(1), (i + 1 < self.cols.len()).then_some(i + 1)) {
            (Some(a), Some(b)) => if up { a } else { b },
            (a, b) => a.or(b)?,
        };
        let (a, b) = (&self.cols[i], &self.cols[j]);
        let h = b.s - a.s;
        let within = |s: f64| s.is_finite() && (s - from) * (end - from) > 0.0 && (s - from).abs() < (end - from).abs();
        let vel = |k: usize| (b.laid.pts[k] - a.laid.pts[k]) / h;
        let mut found: Vec<(Change, Option<(usize, u32)>)> = vec![];
        let body = &a.body;
        // an edge without length
        for e in body.edge_ids() {
            let (p0, n) = (self.skin.edge_pt[e.idx()] as usize, self.skin.frac[e.idx()].len());
            let k = if body.edge(e).v0 == body.edge(e).v1 { n / 2 } else { n - 1 };
            if !self.pt_moving[p0] && !self.pt_moving[p0 + k] {
                continue;
            }
            let (d, v) = (a.laid.pts[p0 + k] - a.laid.pts[p0], vel(p0 + k) - vel(p0));
            let vv = v.dot(v);
            if vv < 1e-18 {
                continue;
            }
            let s = from - d.dot(v) / vv;
            // (ends that go straight at each other meet; on a round wall they come close to it)
            let miss = (d + v * (s - from)).len();
            if within(s) && miss < 0.05 * d.len() {
                let s = if miss < THERE { s } else { self.meet(p0, p0 + k, i, s) };
                if within(s) {
                    found.push((Change { at: s, kind: "edge", rate: vv.sqrt() }, None));
                }
            }
        }
        // a corner on a flat face that is not its own
        let mut left = MOST;
        let faces: Vec<(usize, &FaceSkin)> = self.skin.faces.iter().enumerate().filter_map(|(k, f)| Some((k, f.as_ref()?))).collect();
        let corners: Vec<(u32, bool)> = body.vertex_ids().map(|v| (v.0, self.pt_moving[v.idx()])).collect();
        let round: Vec<(usize, Vec3, Vec3, f64, Vec3, f64)> = faces.iter().filter_map(|&(k, f)| match (&a.body.face(f.face).surface, &b.body.face(f.face).surface) {
            // (axis point, direction, radius, how both go)
            (Surface::Cylinder { frame: p, r }, Surface::Cylinder { frame: q, r: z }) if (p.z - q.z).len() < 1e-12 => Some((k, p.o, p.z, *r, (q.o - p.o) / h, (z - r) / h)),
            _ => None,
        }).collect();
        for &(k, f) in &faces {
            let (Surface::Plane { frame: p }, Surface::Plane { frame: q }) = (&a.body.face(f.face).surface, &b.body.face(f.face).surface) else { continue };
            if (p.z - q.z).len() > 1e-12 {
                continue;
            }
            let (n, go) = (p.z, (q.o - p.o).dot(p.z) / h);
            left = left.saturating_sub(corners.len());
            if left == 0 {
                break;
            }
            for &(v, moves) in &corners {
                if !moves && !self.moving[k] {
                    continue;
                }
                let (d, r) = ((a.laid.pts[v as usize] - p.o).dot(n), if moves { vel(v as usize).dot(n) } else { 0.0 } - go);
                let s = from - d / r;
                if d.abs() > THERE && r.abs() > 1e-9 && within(s) {
                    found.push((Change { at: s, kind: "corner", rate: r }, Some((k, v))));
                }
            }
            for &(c, o, z, r, vo, vr) in &round {
                if z.dot(n).abs() > 1e-9 || !self.moving[k] && !self.moving[c] || self.adjacent(k, c) {
                    continue;
                }
                let (d, w) = ((o - p.o).dot(n), vo.dot(n) - go);
                let (g, rate) = (d.abs() - r, w * d.signum() - vr);
                let s = from - g / rate;
                if g.abs() > THERE && rate.abs() > 1e-9 && within(s) && self.touch(k, c, i, j, s) {
                    found.push((Change { at: s, kind: "wall", rate }, None));
                }
            }
        }
        // two parallel flat faces, one on its way through the other
        let flats: Vec<(usize, Vec3, Vec3, Vec3)> = faces.iter().filter_map(|&(k, f)| match (&a.body.face(f.face).surface, &b.body.face(f.face).surface) {
            (Surface::Plane { frame: p }, Surface::Plane { frame: q }) if (p.z - q.z).len() < 1e-12 => Some((k, p.o, p.z, (q.o - p.o) / h)),
            _ => None,
        }).collect();
        for (x, &(k, o, n, v)) in flats.iter().enumerate() {
            for &(l, p, m, w) in &flats[..x] {
                if !self.moving[k] && !self.moving[l] || n.cross(m).len() > 1e-9 || self.adjacent(k, l) {
                    continue;
                }
                let (d, rate) = ((o - p).dot(n), (v - w).dot(n));
                let s = from - d / rate;
                if d.abs() > THERE && rate.abs() > 1e-9 && within(s) && self.touch(k, l, i, j, s) && self.overlap(k, l, n, i, j, s) {
                    found.push((Change { at: s, kind: "wall", rate }, None));
                }
            }
        }
        for (x, &(c, o, z, r, vo, vr)) in round.iter().enumerate() {
            for &(k, p, y, q, vp, vq) in &round[..x] {
                if z.cross(y).len() > 1e-9 || !self.moving[c] && !self.moving[k] || self.adjacent(c, k) {
                    continue;
                }
                let flat = |v: Vec3| v - z * v.dot(z);
                let (d, w) = (flat(o - p), flat(vo - vp));
                for (m, l) in [(r + q, vr + vq), (r - q, vr - vq)] {
                    // |d + w t| = m + l t
                    let (aa, bb, cc) = (w.dot(w) - l * l, 2.0 * (d.dot(w) - m * l), d.dot(d) - m * m);
                    let disc = bb * bb - 4.0 * aa * cc;
                    if cc.abs() < THERE || disc < 0.0 {
                        continue;
                    }
                    let ts = if aa.abs() < 1e-18 { [-cc / bb; 2] } else { [(-bb - disc.sqrt()) / (2.0 * aa), (-bb + disc.sqrt()) / (2.0 * aa)] };
                    for t in ts {
                        if within(from + t) && self.touch(c, k, i, j, from + t) {
                            found.push((Change { at: from + t, kind: "wall", rate: (w.len() + l.abs()).max(1e-9) }, None));
                        }
                    }
                }
            }
        }
        found.sort_by(|x, y| (x.0.at - from).abs().total_cmp(&(y.0.at - from).abs()));
        // (the first that is really there: a corner meets the face, not only its plane)
        found.into_iter().take(4096).find(|(c, on)| on.map_or(true, |(k, v)| self.covers(k, v, i, j, c.at))).map(|x| x.0)
    }

    /// Where the points `p` and `q` come closest, through all the columns there are near `i`.
    fn meet(&self, p: usize, q: usize, i: usize, mut s: f64) -> f64 {
        let xs: Vec<f64> = self.cols.iter().map(|c| c.s).collect();
        let at = interp::window(&xs, 0, xs.len(), self.cols[i].s, 5);
        let gap = |s: f64| interp::weights(&xs[at.0..at.1], s).iter().zip(&self.cols[at.0..at.1]).fold(Vec3::ZERO, |a, (w, c)| a + (c.laid.pts[q] - c.laid.pts[p]) * *w);
        let d = 1e-4 * (xs[at.1 - 1] - xs[at.0]).abs();
        for _ in 0..8 {
            let (g, v) = (gap(s), (gap(s + d) - gap(s - d)) / (2.0 * d));
            let step = g.dot(v) / v.dot(v).max(1e-18);
            s -= step;
            if step.abs() < 1e-3 * d {
                break;
            }
        }
        s
    }

    fn there(&self, p: u32, i: usize, j: usize, s: f64) -> Vec3 {
        let (a, b) = (&self.cols[i], &self.cols[j]);
        let x = a.laid.pts[p as usize];
        x + (b.laid.pts[p as usize] - x) * ((s - a.s) / (b.s - a.s))
    }

    /// Whether corner `v` is on the flat face `k` at `s`, not only on its plane; the corners of the face do not count.
    fn covers(&self, k: usize, v: u32, i: usize, j: usize, s: f64) -> bool {
        let Some(f) = &self.skin.faces[k] else { return false };
        let b = &self.cols[i].body;
        if b.face_edges(f.face).iter().any(|e| b.edge(*e).v0.0 == v || b.edge(*e).v1.0 == v) {
            return false;
        }
        let p = self.there(v, i, j, s);
        f.tris.iter().any(|t| {
            let c = t.map(|x| self.there(f.pt[x as usize], i, j, s));
            let n = (c[1] - c[0]).cross(c[2] - c[0]);
            let size = n.len();
            size > 0.0 && (0..3).all(|k| (c[(k + 1) % 3] - c[k]).cross(p - c[k]).dot(n) > -1e-6 * size * size)
        })
    }

    /// Whether two faces of one plane (normal `n`) lie on one another somewhere at `s`.
    fn overlap(&self, x: usize, y: usize, n: Vec3, i: usize, j: usize, s: f64) -> bool {
        let tris = |k: usize| -> Vec<[Vec3; 3]> { self.skin.faces[k].iter().flat_map(|f| f.tris.iter().map(|t| t.map(|v| self.there(f.pt[v as usize], i, j, s)))).collect() };
        let (a, b) = (tris(x), tris(y));
        // (a side of one of them parts two triangles)
        let parted = |t: &[Vec3; 3], u: &[Vec3; 3]| (0..3).any(|k| {
            let d = n.cross(t[(k + 1) % 3] - t[k]);
            let tiny = 1e-6 * d.len();
            let h = |p: Vec3| (p - t[k]).dot(d);
            let own = h(t[(k + 2) % 3]).signum();
            u.iter().all(|p| h(*p) * own <= tiny)
        });
        a.len() * b.len() <= 100_000 && a.iter().any(|t| b.iter().any(|u| !parted(t, u) && !parted(u, t)))
    }

    /// Whether the faces `x` and `y` are near each other at `s`: their boxes meet.
    fn touch(&self, x: usize, y: usize, i: usize, j: usize, s: f64) -> bool {
        let span = |k: usize| {
            let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
            for &p in self.skin.faces[k].iter().flat_map(|f| &f.pt) {
                let p = self.there(p, i, j, s);
                for (d, v) in [p.x, p.y, p.z].into_iter().enumerate() {
                    (lo[d], hi[d]) = (lo[d].min(v), hi[d].max(v));
                }
            }
            (lo, hi)
        };
        let ((a, b), (c, d)) = (span(x), span(y));
        // (a round wall in triangles stays a little short of its true size)
        let sag = 0.01 * (0..3).map(|k| (b[k] - a[k]).min(d[k] - c[k])).fold(0.0, f64::max) + THERE;
        (0..3).all(|k| a[k] <= d[k] + sag && c[k] <= b[k] + sag)
    }
}
