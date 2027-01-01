//! Faces that run into each other on the way.
//!
//! Between two samples of one structure a hole may pass right over a slot, or a boss through a wall: both ends look alike and
//! every blended edge lies on its faces, but the real body in between is another one. So every pair of faces that share no edge,
//! move against each other and whose swept boxes meet is looked at on a grid of places between the two samples: where their
//! meshes cut through each other nothing is proven. Done once an interval.

use crate::group::{Column, Group, MAX_WINDOW};
use crate::interp;
use crate::skin::FaceSkin;
use crate::turned::Back;
use ck_geom::surface::Surface;
use ck_geom::Vec3;

/// The stretches between two neighbouring samples where faces cut through each other.
#[derive(Clone, Copy)]
pub struct Clear {
    pub at: (f64, f64),
    pub bad: Option<(f64, f64)>,
    /// The first pair of faces that does (skin indices), None when it was the work bound.
    pub pair: Option<(usize, usize)>,
    /// Where an edge runs backwards.
    pub back: Option<Back>,
}

#[derive(Clone, Copy)]
struct Bx([f64; 3], [f64; 3]);

impl Bx {
    const NONE: Bx = Bx([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    fn put(&mut self, p: Vec3) {
        for (k, x) in [p.x, p.y, p.z].into_iter().enumerate() {
            self.0[k] = self.0[k].min(x);
            self.1[k] = self.1[k].max(x);
        }
    }
    fn join(&mut self, b: &Bx) {
        for k in 0..3 {
            self.0[k] = self.0[k].min(b.0[k]);
            self.1[k] = self.1[k].max(b.1[k]);
        }
    }
    fn meets(&self, b: &Bx) -> bool {
        (0..3).all(|k| self.0[k] <= b.1[k] && b.0[k] <= self.1[k])
    }
    fn widest(&self) -> f64 {
        (0..3).map(|k| self.1[k] - self.0[k]).fold(0.0, f64::max)
    }
}

/// Grid places between two samples: at least, at most.
const GRID: (usize, usize) = (6, 24);
/// Pairs of boxes and triangles looked at for one interval; past it the interval counts as not clear.
const WORK: usize = 1_000_000;
/// Faces at places whose boxes are kept.
const LIE: usize = 2 * GRID.1;
/// How far inside a triangle and a segment a cut must be (fraction): faces that meet at a corner touch there.
const INSIDE: f64 = 1e-3;

/// The faces between columns `i` and `i + 1` of a group, looked at pair by pair.
pub struct Look {
    i: usize,
    m: usize,
    /// The columns the places are blended from.
    at: (usize, usize),
    shift: Vec<Option<Vec3>>,
    /// Points and face boxes at every place.
    pts: Vec<Vec<Vec3>>,
    boxes: Vec<Vec<Bx>>,
    swept: Vec<Bx>,
    left: usize,
    bad: Option<(usize, usize)>,
    pair: Option<(usize, usize)>,
    back: Option<Back>,
    /// The next pair.
    next: (usize, usize),
    trees: Vec<Option<Tree>>,
    /// The boxes of faces at places (face, place), the last used last.
    lie: Vec<((usize, usize), Vec<Bx>)>,
}

/// Look at the faces between columns `i` and `i + 1` of `g` (their run is `lo..hi`).
pub fn between(g: &Group, lo: usize, hi: usize, i: usize) -> Clear {
    let mut l = Look::new(g, lo, hi, i);
    l.go_on(g, &|| false);
    l.found(g)
}

impl Look {
    pub fn new(g: &Group, lo: usize, hi: usize, i: usize) -> Look {
        let (a, b) = (&g.cols[i], &g.cols[i + 1]);
        let n = g.skin.faces.len();
        // how each face goes: the same shift for all its points, or none
        let shift: Vec<Option<Vec3>> = g.skin.faces.iter().enumerate().map(|(k, f)| {
            let Some(f) = f else { return None };
            if !g.moving[k] {
                return Some(Vec3::ZERO);
            }
            let d = |p: u32| b.laid.pts[p as usize] - a.laid.pts[p as usize];
            let d0 = d(*f.pt.first()?);
            f.pt.iter().all(|&p| (d(p) - d0).len() < 1e-9).then_some(d0)
        }).collect();
        let mut out = Look { i, m: 0, at: (0, 0), shift, pts: vec![], boxes: vec![], swept: vec![], left: WORK, bad: None, pair: None, back: None, next: (n, 0), trees: (0..n).map(|_| None).collect(), lie: vec![] };
        if out.shift.iter().all(|s| s.map_or(false, |s| s == Vec3::ZERO)) {
            return out;
        }
        // places: as many as it takes for no small face to jump over another
        let step = g.pt_moving.iter().enumerate().filter(|(_, m)| **m).map(|(k, _)| (b.laid.pts[k] - a.laid.pts[k]).len()).fold(0.0, f64::max);
        let small = (0..n).filter(|&k| g.moving[k] && g.skin.faces[k].is_some()).map(|k| box_of(g, &a.laid.pts, k).widest()).fold(f64::INFINITY, f64::min);
        out.m = ((2.0 * step / small.max(1e-9)).ceil() as usize).clamp(GRID.0, GRID.1);
        let xs: Vec<f64> = g.cols.iter().map(|c| c.s).collect();
        out.at = interp::window(&xs, lo, hi, 0.5 * (a.s + b.s), MAX_WINDOW.min(5));
        out.swept = vec![Bx::NONE; n];
        out.next = (0, 0);
        out
    }

    fn place(&self, g: &Group, k: usize) -> f64 {
        let (a, b) = (g.cols[self.i].s, g.cols[self.i + 1].s);
        a + (b - a) * k as f64 / self.m as f64
    }

    /// What there is once [`Look::go_on`] is through.
    pub fn found(&self, g: &Group) -> Clear {
        Clear { at: (g.cols[self.i].s, g.cols[self.i + 1].s), bad: self.bad.map(|(p, q)| (self.place(g, p - 1), self.place(g, q + 1))), pair: self.pair, back: self.back }
    }

    /// Go on until all pairs are looked at (true) or it is `late`.
    pub fn go_on(&mut self, g: &Group, late: &dyn Fn() -> bool) -> bool {
        let n = g.skin.faces.len();
        while self.next.0 < n && self.pts.len() <= self.m {
            let pts = g.blend(self.at, self.place(g, self.pts.len()));
            let boxes: Vec<Bx> = (0..n).map(|k| box_of(g, &pts, k)).collect();
            self.swept.iter_mut().zip(&boxes).for_each(|(x, b)| x.join(b));
            self.pts.push(pts);
            self.boxes.push(boxes);
            if self.pts.len() > self.m {
                self.back = g.runs_back(self.at, self.i, &self.pts);
            }
            if late() {
                return false;
            }
        }
        while self.next.0 < n {
            let (x, y) = self.next;
            if y >= x {
                self.next = (x + 1, 0);
                continue;
            }
            self.next.1 += 1;
            if self.look(g, x, y) && late() {
                return false;
            }
        }
        true
    }

    fn cut_at(&mut self, g: &Group, x: usize, y: usize, k: usize) -> bool {
        for f in [x, y] {
            let fs = g.skin.faces[f].as_ref().unwrap();
            let pts = &self.pts[k];
            let tree = self.trees[f].get_or_insert_with(|| Tree::new(fs, pts));
            match self.lie.iter().position(|l| l.0 == (f, k)) {
                Some(i) => {
                    let l = self.lie.remove(i);
                    self.lie.push(l);
                }
                None => {
                    self.lie.push(((f, k), tree.boxes(fs, pts)));
                    if self.lie.len() > LIE {
                        self.lie.remove(0);
                    }
                }
            }
        }
        let face = |f: usize| Lying(g.skin.faces[f].as_ref().unwrap(), self.trees[f].as_ref().unwrap(), &self.lie.iter().rfind(|l| l.0 == (f, k)).unwrap().1);
        cut(face(x), face(y), &self.pts[k], &mut self.left)
    }

    /// One pair; false when nothing had to be done.
    fn look(&mut self, g: &Group, x: usize, y: usize) -> bool {
        let m = self.m;
        if !(g.moving[x] || g.moving[y]) || g.skin.faces[x].is_none() || g.skin.faces[y].is_none() || !self.swept[x].meets(&self.swept[y]) {
            return false;
        }
        if let (Some(p), Some(q)) = (self.shift[x], self.shift[y]) {
            if (p - q).len() < 1e-9 {
                return false;
            }
        }
        if g.adjacent(x, y) {
            return false;
        }
        let (a, b) = (&g.cols[self.i], &g.cols[self.i + 1]);
        let (pts, boxes) = (&self.pts, &self.boxes);
        let apart = |k: usize| {
            let t = k as f64 / m as f64;
            !boxes[k][x].meets(&boxes[k][y]) || aside(g, a, b, t, x, y, &pts[k]) || aside(g, a, b, t, y, x, &pts[k])
        };
        let near: Vec<usize> = (0..=m).filter(|&k| !apart(k)).collect();
        if near.iter().all(|&k| k == 0 || k == m) {
            return true;
        }
        // (a pair whose meshes cut through each other at a built sample does so by their sag)
        if near[0] == 0 && self.cut_at(g, x, y, 0) || near[near.len() - 1] == m && self.cut_at(g, x, y, m) {
            return true;
        }
        for k in near.into_iter().filter(|&k| k > 0 && k < m) {
            if self.bad.map_or(false, |(p, q)| p <= k && k <= q) {
                continue;
            }
            if self.cut_at(g, x, y, k) {
                self.pair.get_or_insert((x, y));
                self.bad = Some(self.bad.map_or((k, k), |(p, q)| (p.min(k), q.max(k))));
            }
        }
        if self.left == 0 {
            self.bad = Some((1, m - 1));
        }
        true
    }
}

fn box_of(g: &Group, pts: &[Vec3], k: usize) -> Bx {
    let mut x = Bx::NONE;
    g.skin.faces[k].iter().flat_map(|f| &f.pt).for_each(|&p| x.put(pts[p as usize]));
    x
}

/// Whether face `x` lies wholly on one side of the surface of face `y`, `t` of the way from column `a` to `b`: then they do not
/// cut through each other, whatever their triangles do.
fn aside(g: &Group, a: &Column, b: &Column, t: f64, x: usize, y: usize, pts: &[Vec3]) -> bool {
    let f = g.skin.faces[y].as_ref().unwrap().face;
    let mix = |p: Vec3, q: Vec3| p + (q - p) * t;
    let num = |p: f64, q: f64| p + (q - p) * t;
    // (touching is on either side)
    const TOUCH: f64 = 1e-7;
    let fs = g.skin.faces[x].as_ref().unwrap();
    let all = |h: &dyn Fn(Vec3) -> bool| fs.pt.iter().all(|&p| h(pts[p as usize]));
    let (o, n, r, k) = match (&a.body.face(f).surface, &b.body.face(f).surface) {
        (Surface::Plane { frame: p }, Surface::Plane { frame: q }) => {
            let (o, n) = (mix(p.o, q.o), mix(p.z, q.z));
            return all(&|v| (v - o).dot(n) < TOUCH) || all(&|v| (v - o).dot(n) > -TOUCH);
        }
        (Surface::Cylinder { frame: p, r: r0 }, Surface::Cylinder { frame: q, r: r1 }) => (mix(p.o, q.o), mix(p.z, q.z).normalize(), num(*r0, *r1), 0.0),
        (Surface::Cone { frame: p, r: r0, semi_angle: s0 }, Surface::Cone { frame: q, r: r1, semi_angle: s1 }) => (mix(p.o, q.o), mix(p.z, q.z).normalize(), num(*r0, *r1), num(s0.tan(), s1.tan())),
        _ => return false,
    };
    // Round walls: seen from the axis in units of the wall's radius at that height, which keeps lines straight. Inside is convex,
    // so corners tell; outside, the triangle itself has to clear the circle.
    let radius = |v: Vec3| r + (v - o).dot(n) * k;
    let sign = radius(pts[fs.pt[0] as usize]).signum();
    if !all(&|v| radius(v) * sign > 1e-6) {
        return false;
    }
    let flat = |v: Vec3| ((v - o) - n * (v - o).dot(n)) / radius(v).abs();
    let touch = TOUCH / r.abs().max(1e-3);
    all(&|v| flat(v).len() < 1.0 + touch) || fs.tris.iter().all(|c| from_axis(c.map(|i| flat(pts[fs.pt[i as usize] as usize])), n) > 1.0 - touch)
}

/// Distance of the triangle `c` (already flattened along `n`) from the origin.
fn from_axis(c: [Vec3; 3], n: Vec3) -> f64 {
    let turn = |k: usize| c[k].cross(c[(k + 1) % 3]).dot(n);
    if (0..3).all(|k| turn(k) >= 0.0) || (0..3).all(|k| turn(k) <= 0.0) {
        return 0.0;
    }
    let side = |k: usize| {
        let (p, d) = (c[k], c[(k + 1) % 3] - c[k]);
        let t = (-p.dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
        (p + d * t).len()
    };
    (0..3).map(side).fold(f64::INFINITY, f64::min)
}

/// The triangles of a face in a tree by place: halved along the longest side of their box until few are left. Made once a face; how
/// it lies at another place is only new boxes ([`Tree::boxes`]).
struct Tree {
    /// Triangles, as the leaves have them.
    order: Vec<u32>,
    /// First and end in `order`, and the first of the two parts (0: a leaf).
    nodes: Vec<(u32, u32, u32)>,
}

const LEAF: usize = 4;

impl Tree {
    fn new(f: &FaceSkin, pts: &[Vec3]) -> Tree {
        let mid: Vec<Vec3> = f.tris.iter().map(|t| corners(f, t, pts).iter().fold(Vec3::ZERO, |a, p| a + *p)).collect();
        let mut t = Tree { order: (0..f.tris.len() as u32).collect(), nodes: vec![(0, f.tris.len() as u32, 0)] };
        let mut i = 0;
        while i < t.nodes.len() {
            let (from, end, _) = t.nodes[i];
            let part = &mut t.order[from as usize..end as usize];
            if part.len() > LEAF {
                let mut b = Bx::NONE;
                part.iter().for_each(|&k| b.put(mid[k as usize]));
                let axis = (0..3).max_by(|&i, &j| (b.1[i] - b.0[i]).total_cmp(&(b.1[j] - b.0[j]))).unwrap();
                let m = part.len() / 2;
                let at = |k: u32| [mid[k as usize].x, mid[k as usize].y, mid[k as usize].z][axis];
                part.select_nth_unstable_by(m, |&x, &y| at(x).total_cmp(&at(y)));
                t.nodes[i].2 = t.nodes.len() as u32;
                t.nodes.push((from, from + m as u32, 0));
                t.nodes.push((from + m as u32, end, 0));
            }
            i += 1;
        }
        t
    }

    fn boxes(&self, f: &FaceSkin, pts: &[Vec3]) -> Vec<Bx> {
        let mut out = vec![Bx::NONE; self.nodes.len()];
        for (i, &(from, end, part)) in self.nodes.iter().enumerate().rev() {
            if part == 0 {
                self.order[from as usize..end as usize].iter().for_each(|&k| corners(f, &f.tris[k as usize], pts).iter().for_each(|p| out[i].put(*p)));
            } else {
                let (p, q) = (out[part as usize], out[part as usize + 1]);
                out[i] = p;
                out[i].join(&q);
            }
        }
        out
    }
}

fn corners(f: &FaceSkin, t: &[u32; 3], pts: &[Vec3]) -> [Vec3; 3] {
    t.map(|i| pts[f.pt[i as usize] as usize])
}

/// A face at a place: its triangles, their tree and its boxes there.
struct Lying<'a>(&'a FaceSkin, &'a Tree, &'a [Bx]);

/// Whether the meshes of two faces cut through each other. Every pair of boxes and of triangles looked at is taken off `left`.
fn cut(a: Lying, b: Lying, pts: &[Vec3], left: &mut usize) -> bool {
    let mut todo = vec![(0u32, 0u32)];
    while let Some((i, j)) = todo.pop() {
        *left = left.saturating_sub(1);
        if *left == 0 {
            return false;
        }
        let (p, q) = (&a.2[i as usize], &b.2[j as usize]);
        if !p.meets(q) {
            continue;
        }
        let ((f0, e0, k0), (f1, e1, k1)) = (a.1.nodes[i as usize], b.1.nodes[j as usize]);
        if k0 == 0 && k1 == 0 {
            for &x in &a.1.order[f0 as usize..e0 as usize] {
                let t = corners(a.0, &a.0.tris[x as usize], pts);
                let mut w = Bx::NONE;
                t.iter().for_each(|p| w.put(*p));
                if !w.meets(q) {
                    continue;
                }
                for &y in &b.1.order[f1 as usize..e1 as usize] {
                    let u = corners(b.0, &b.0.tris[y as usize], pts);
                    let mut z = Bx::NONE;
                    u.iter().for_each(|p| z.put(*p));
                    *left = left.saturating_sub(1);
                    if w.meets(&z) && (pierce(&t, &u) || pierce(&u, &t)) {
                        return true;
                    }
                }
            }
        } else if k1 == 0 || k0 != 0 && e0 - f0 >= e1 - f1 {
            todo.extend([(k0, j), (k0 + 1, j)]);
        } else {
            todo.extend([(i, k1), (i, k1 + 1)]);
        }
    }
    false
}

/// Whether a side of `t` goes through the inside of `u`.
fn pierce(t: &[Vec3; 3], u: &[Vec3; 3]) -> bool {
    let (e1, e2) = (u[1] - u[0], u[2] - u[0]);
    let n = e1.cross(e2);
    let nn = n.dot(n);
    if !(nn > 0.0) {
        return false;
    }
    (0..3).any(|k| {
        let (p, q) = (t[k], t[(k + 1) % 3]);
        let (dp, dq) = ((p - u[0]).dot(n), (q - u[0]).dot(n));
        if !(dp * dq < 0.0) {
            return false;
        }
        let f = dp / (dp - dq);
        if !(INSIDE..=1.0 - INSIDE).contains(&f) {
            return false;
        }
        let w = p + (q - p) * f - u[0];
        let v = w.cross(e2).dot(n) / nn;
        let z = e1.cross(w).dot(n) / nn;
        v > INSIDE && z > INSIDE && v + z < 1.0 - INSIDE
    })
}
