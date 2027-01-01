//! What runs backwards on the way.
//!
//! A short piece of a wall between two round ones can shrink to nothing, and grow again further on: both samples have it, and so has every
//! frame between them, but where the round ones overlap it goes from its end to its start, and the outline crosses itself. Every edge still lies
//! on its faces and the volume hardly tells. What tells is the way the edge runs, the side a face looks to, and rims that cross.

use crate::group::{Column, Group};
use crate::skin::FaceSkin;
use ck_geom::{Vec2, Vec3};

/// Where things run backwards between two neighbouring samples, and how fast the edge that shrinks there does so on either side (mm by unit of `s`).
#[derive(Clone, Copy, Debug)]
pub struct Back {
    pub from: f64,
    pub to: f64,
    pub rates: (f64, f64),
}

/// The way from the first point of `p` to the next, and from the last but one to the last.
fn ways(p: &[Vec3]) -> [Vec3; 2] {
    let n = p.len();
    [p[1] - p[0], p[n - 1] - p[n - 2]]
}

/// Whether `d` runs as `a` and `b` do, or somewhere between the two.
fn along(d: Vec3, a: Vec3, b: Vec3) -> bool {
    d.dot(a.normalize() + b.normalize()) > 0.0
}

impl Group {
    /// The two columns of `at` next to `s`.
    pub(crate) fn beside_of(&self, at: (usize, usize), s: f64) -> Option<(&Column, &Column)> {
        let cols = &self.cols[at.0..at.1];
        let up = cols.partition_point(|c| c.s < s).clamp(1, cols.len().max(2) - 1);
        Some((cols.get(up - 1)?, cols.get(up)?))
    }

    /// Whether every edge, every face and every rim of the frame through `pts` runs as in the two samples next to `s` in columns `at`.
    pub fn forward(&self, at: (usize, usize), s: f64, pts: &[Vec3]) -> bool {
        let Some((x, y)) = self.beside_of(at, s) else { return false };
        let edges = self.cols[0].body.edge_ids().all(|e| {
            let r = self.points_of(e.idx());
            if r.len() < 2 || !self.pt_moving[r.clone()].iter().any(|m| *m) {
                return true;
            }
            let (d, a, b) = (ways(&pts[r.clone()]), ways(&x.laid.pts[r.clone()]), ways(&y.laid.pts[r]));
            (0..2).all(|k| along(d[k], a[k], b[k]))
        });
        edges && self.skin.faces.iter().enumerate().filter(|(i, _)| self.moving[*i]).filter_map(|(_, f)| f.as_ref()).all(|f| self.outward(f, x, y, pts))
    }

    fn points_of(&self, e: usize) -> std::ops::Range<usize> {
        let p0 = self.skin.edge_pt[e] as usize;
        p0..p0 + self.skin.frac[e].len()
    }

    /// Whether face `f` looks to the side it looks to in the samples `x` and `y`, and its rim does not cross itself.
    fn outward(&self, f: &FaceSkin, x: &Column, y: &Column, pts: &[Vec3]) -> bool {
        let n = |k: u32| x.laid.nrm[f.v0 + k as usize] + y.laid.nrm[f.v0 + k as usize];
        let (mut sum, mut bad) = (0.0, 0.0);
        for t in &f.tris {
            let [a, b, c] = t.map(|k| pts[f.pt[k as usize] as usize]);
            let d = (b - a).cross(c - a).dot(n(t[0]) + n(t[1]) + n(t[2])) / 6.0;
            sum += d;
            bad -= d.min(0.0);
        }
        if !(sum > 0.0) {
            return false;
        }
        // (triangles that turn over are laid anew, as long as there is a rim to lay them in)
        if !f.planar || bad <= 1e-9 * sum {
            return true;
        }
        let z = n(0).normalize();
        let u = ck_geom::any_perp(z);
        let rim = rim(f);
        let flat = |pts: &[Vec3]| rim.iter().map(|&(i, j)| [i, j].map(|k| { let p = pts[k as usize]; Vec2::new(p.dot(u), p.dot(z.cross(u))) })).collect::<Vec<_>>();
        // (chords of a sample may cross where its curves do not)
        !crossed(&rim, &flat(pts)) || crossed(&rim, &flat(&x.laid.pts)) || crossed(&rim, &flat(&y.laid.pts))
    }

    /// How far each edge that shrinks between columns `i` and `i + 1` reaches along the way it has there; `at`: the columns to blend.
    pub(crate) fn runs_back(&self, at: (usize, usize), i: usize, places: &[Vec<Vec3>]) -> Option<Back> {
        let (a, b) = (&self.cols[i], &self.cols[i + 1]);
        let m = places.len().checked_sub(1).filter(|m| *m > 1)?;
        let s_of = |t: f64| a.s + (b.s - a.s) * t / m as f64;
        let mut out: Option<Back> = None;
        for e in self.cols[0].body.edge_ids() {
            let r = self.points_of(e.idx());
            if r.len() < 2 || !self.pt_moving[r.clone()].iter().any(|m| *m) {
                continue;
            }
            for k in 0..2 {
                let (d0, d1) = (ways(&a.laid.pts[r.clone()])[k], ways(&b.laid.pts[r.clone()])[k]);
                let way = (d0.normalize() + d1.normalize()).normalize();
                let len = |p: &[Vec3]| ways(&p[r.clone()])[k].dot(way);
                let l: Vec<f64> = places.iter().map(|p| len(p)).collect();
                let at_s = |s: f64| len(&self.blend(at, s));
                let low = (1..m).min_by(|&i, &j| l[i].total_cmp(&l[j]))?;
                if !(l[low] < 0.5 * l[0].min(l[m])) {
                    continue;
                }
                // (the lowest place is between those looked at)
                let (p, q, w) = (l[low - 1], l[low], l[low + 1]);
                let bend = p - 2.0 * q + w;
                let t = low as f64 + if bend > 0.0 { (0.5 * (p - w) / bend).clamp(-1.0, 1.0) } else { 0.0 };
                let deep = [s_of(low as f64), s_of(t)].into_iter().min_by(|x, y| at_s(*x).total_cmp(&at_s(*y)))?;
                if !(at_s(deep) < 0.0) {
                    continue;
                }
                let edge = |mut good: f64, mut bad: f64| {
                    for _ in 0..30 {
                        let c = 0.5 * (good + bad);
                        if at_s(c) > 0.0 { good = c } else { bad = c }
                    }
                    0.5 * (good + bad)
                };
                let (from, to) = (edge(a.s, deep), edge(b.s, deep));
                let rates = (l[0] / (from - a.s).max(1e-12), l[m] / (b.s - to).max(1e-12));
                out = Some(match out {
                    Some(o) => Back {
                        from: from.min(o.from),
                        to: to.max(o.to),
                        rates: (if from < o.from { rates.0 } else { o.rates.0 }, if to > o.to { rates.1 } else { o.rates.1 }),
                    },
                    None => Back { from, to, rates },
                });
            }
        }
        out
    }
}

/// The sides of triangles that no other triangle shares, as pairs of points.
fn rim(f: &FaceSkin) -> Vec<(u32, u32)> {
    let mut all: Vec<((u32, u32), (u32, u32))> = f.tris.iter().flat_map(|t| (0..3).map(move |k| (t[k], t[(k + 1) % 3]))).map(|(a, b)| (f.pt[a as usize], f.pt[b as usize])).map(|(a, b)| ((a.min(b), a.max(b)), (a, b))).collect();
    all.sort();
    let alone = |i: usize| (i == 0 || all[i - 1].0 != all[i].0) && (i + 1 == all.len() || all[i + 1].0 != all[i].0);
    (0..all.len()).filter(|&i| alone(i)).map(|i| all[i].1).collect()
}

/// Whether two of the lines, which share no end, cross.
fn crossed(ends: &[(u32, u32)], at: &[[Vec2; 2]]) -> bool {
    let mut order: Vec<usize> = (0..at.len()).collect();
    let left = |i: usize| at[i][0].x.min(at[i][1].x);
    let right = |i: usize| at[i][0].x.max(at[i][1].x);
    order.sort_by(|&i, &j| left(i).total_cmp(&left(j)));
    let side = |[a, b]: [Vec2; 2], p: Vec2| (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
    order.iter().enumerate().any(|(n, &i)| {
        order[n + 1..].iter().take_while(|&&j| left(j) <= right(i)).any(|&j| {
            let ((a, b), (c, d)) = (ends[i], ends[j]);
            let apart = a != c && a != d && b != c && b != d;
            apart && side(at[i], at[j][0]) * side(at[i], at[j][1]) < 0.0 && side(at[j], at[i][0]) * side(at[j], at[i][1]) < 0.0
        })
    })
}
