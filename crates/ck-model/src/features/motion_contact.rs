//! Contact test for motion studies: no booleans, only the tessellation.
//!
//! Every component's triangles are taken once at the assembled pose ([`Scene::build`]); a pose moves them rigidly. Two components are
//! *in contact* when their surfaces properly cross (an edge of one pierces a triangle of the other: touching or coplanar overlap does
//! not count) and *near* when the closest distance between the surfaces is under the clearance. The triangles are the tessellation,
//! so the answer is within the chord height of the true surfaces (the scene is built with a fine chord) and the side tests use
//! [`EPS_SIDE`] because the mesh is stored in f32.
//!
//! Pairs that already touch at the pose a sweep starts from are *mated contact*: a pair that crosses there is ignored (reported as
//! `startContacts`), a pair at distance under [`TOUCH`] there is exempt from the clearance test (it still stops the motion if it crosses).
//!
//! **Search trees.** [`Scene::build`] also builds one bounding-volume tree per component over its triangles (built once, in the
//! component's own order of triangles; a pose only refits the node boxes of a moved component, bottom up, from the posed triangles).
//! A pair then visits only the triangles near the other side, and the containment rays only the triangles near the ray. The tree
//! changes which triangles are *looked at*, never which are *tested* or in what order, so every answer is the one of the whole-list
//! scan (kept as is, [`ContactTreeMode::Off`]):
//! * the pair test runs the same triangle pairs in the same order (the first triangle of `i` ascending, then of `j` ascending,
//!   exactly those whose boxes overlap by the search margin): a node box is the exact union (min / max) of its triangles' boxes, and
//!   the margin test is monotone in a box, so a node that fails it holds no triangle that passes;
//! * the ray parity counts the same triangles: a triangle the ray test counts lies (in exact arithmetic) within a small margin of
//!   the ray's line, so a node whose box misses the line by more is skipped; the margin is derived from a floating-point error
//!   bound of the ray test for every triangle whose determinant is large next to that bound, and the few triangles of a pose
//!   whose determinant is not (near edge-on to the ray) are always tested (see [`RayPrep`]);
//! * the body centre the containment samples are nudged toward is summed once per component and pose, in the same order.
//!
//! [`ContactTreeMode::Checked`] runs both and counts every difference ([`contact_mismatches`]), answering with the scan's result.

use super::mate::{Assembly, Xf};
use super::mate_kinds::inv;
use ck_core::linalg::Vec3;
use ck_tess::curvature::Tol;
use ck_topo::body::Body;

/// A surface must be this far (mm, 5 um: the mesh is f32 and a closed loop settles to about this) beyond the other triangle's plane on both ends of an edge to count as piercing it.
pub const EPS_SIDE: f64 = 5e-3;
/// Closest distance (mm) under which two surfaces count as touching at the start pose.
pub const TOUCH: f64 = 2e-2;

/// A triangle (three corners).
pub type Tri = [Vec3; 3];

/// The triangles of every component (and, last, of everything that is no component), at the assembled pose.
pub struct Scene {
    groups: Vec<Vec<Tri>>,
    /// Placement of each component when the triangles were taken.
    base: Vec<Xf>,
    ids: Vec<String>,
    /// One search tree per group, its node boxes at the assembled pose.
    trees: Vec<Tree>,
}

/// Why two components are reported.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Kind {
    /// The surfaces cross.
    Cross,
    /// Closer than the clearance.
    Near,
}

#[derive(Debug, Clone)]
pub struct Contact {
    pub a: usize,
    pub b: usize,
    pub kind: Kind,
    /// Closest distance between the surfaces (0 for a crossing).
    pub distance: f64,
    pub at: Vec3,
}

/// Pairs to ignore, by `(i, j)` with `i < j`: `all` = crossing at the start, `near` = touching at the start.
#[derive(Default, Clone)]
pub struct Exempt {
    pub all: Vec<(usize, usize)>,
    pub near: Vec<(usize, usize)>,
}

impl Scene {
    /// Triangles of `body` by component (face ranges of `asm`), at the placements `asm` has now. `chord` is the mesh chord height (mm).
    pub fn build(body: &Body, asm: &Assembly, chord: f64) -> Scene {
        let tess = ck_tess::mesh::tessellate_with(body, &Tol::new(chord, 0.2));
        let n = asm.components.len();
        let nf = body.num_faces();
        let mut owner = vec![n; nf.max(1)];
        for (k, c) in asm.components.iter().enumerate() {
            for f in c.range.faces.0..c.range.faces.1.min(nf) {
                owner[f] = k;
            }
        }
        let m = &tess.mesh;
        let mut groups: Vec<Vec<Tri>> = vec![vec![]; n + 1];
        for (t, &f) in m.tri_face.iter().enumerate() {
            let g = owner.get(f as usize).copied().unwrap_or(n);
            let v = |i: usize| Vec3::new(m.positions[t * 9 + i * 3] as f64, m.positions[t * 9 + i * 3 + 1] as f64, m.positions[t * 9 + i * 3 + 2] as f64);
            groups[g].push([v(0), v(1), v(2)]);
        }
        Scene::from_triangles(groups, asm.components.iter().map(|c| c.place).collect(), asm.components.iter().map(|c| c.id.clone()).collect())
    }
    /// A scene of given triangles: `groups[k]` are component `k`'s triangles at placement `base[k]` (named `ids[k]`); groups past
    /// the last component are the scenery that never moves. [`Scene::build`] makes them from a body; tests use it directly.
    pub fn from_triangles(groups: Vec<Vec<Tri>>, base: Vec<Xf>, ids: Vec<String>) -> Scene {
        let trees = groups.iter().map(|g| Tree::build(g)).collect();
        Scene { groups, base, ids, trees }
    }
    pub fn components(&self) -> usize {
        self.ids.len()
    }
    pub fn id(&self, k: usize) -> &str {
        self.ids.get(k).map_or("", |s| s.as_str())
    }
    pub fn triangles(&self, k: usize) -> usize {
        self.groups.get(k).map_or(0, |g| g.len())
    }

    /// The groups at `places`: a moved component's triangles are transformed, the others borrowed.
    fn posed(&self, places: &[Xf]) -> Vec<Option<Vec<Tri>>> {
        (0..self.groups.len())
            .map(|k| {
                let (Some(p), Some(b)) = (places.get(k), self.base.get(k)) else { return None };
                let d = p.compose(&inv(b));
                if is_identity(&d) {
                    return None;
                }
                Some(self.groups[k].iter().map(|t| [d.point(t[0]), d.point(t[1]), d.point(t[2])]).collect())
            })
            .collect()
    }

    /// Every pair of components that is in contact or near at `places`, one entry per pair (the crossing, else the closest
    /// approach), skipping the exempt pairs. `stop_first` returns as soon as one is found.
    pub fn contacts(&self, places: &[Xf], clearance: f64, exempt: &Exempt, stop_first: bool) -> Vec<Contact> {
        let mode = contact_tree_mode();
        let mut cx = Posed::new(self, places);
        let n = self.groups.len();
        let mut out = vec![];
        for i in 0..n {
            for j in i + 1..n {
                // two components that did not move cannot start touching
                if cx.posed[i].is_none() && cx.posed[j].is_none() {
                    continue;
                }
                if exempt.all.contains(&(i, j)) {
                    continue;
                }
                let (Some(bi), Some(bj)) = (cx.boxes[i], cx.boxes[j]) else { continue };
                let reach = clearance.max(EPS_SIDE);
                if !overlap(bi, bj, reach) {
                    continue;
                }
                let want_near = clearance > 0.0 && !exempt.near.contains(&(i, j));
                if let Some(c) = cx.pair_or_nested(mode, i, j, if want_near { clearance } else { 0.0 }) {
                    out.push(c);
                    if stop_first {
                        return out;
                    }
                }
            }
        }
        out
    }

    /// The first entry of [`Scene::contacts`] (the same pair, kind, distance and point). With the tree on it stops at the first
    /// pair found; with the tree off or checked it runs the whole list as before (checked: so that every pair is compared).
    pub fn first_contact(&self, places: &[Xf], clearance: f64, exempt: &Exempt) -> Option<Contact> {
        let stop = contact_tree_mode() == ContactTreeMode::On;
        self.contacts(places, clearance, exempt, stop).into_iter().next()
    }

    /// The pairs that touch at `places`: those that cross, and those closer than [`TOUCH`] (used to exempt them for a sweep).
    pub fn baseline(&self, places: &[Xf]) -> Exempt {
        let mode = contact_tree_mode();
        let mut cx = Posed::new(self, places);
        let n = self.groups.len();
        let mut ex = Exempt::default();
        for i in 0..n {
            for j in i + 1..n {
                let (Some(bi), Some(bj)) = (cx.boxes[i], cx.boxes[j]) else { continue };
                if !overlap(bi, bj, TOUCH) {
                    continue;
                }
                if let Some(c) = cx.pair_or_nested(mode, i, j, TOUCH) {
                    if c.kind == Kind::Cross {
                        ex.all.push((i, j));
                    } else {
                        ex.near.push((i, j));
                    }
                }
            }
        }
        ex
    }
}

// ------------------------------------------------------------------ search trees

/// How the contact test finds the triangles it tests (this thread): through the per-component search trees (`On`, the default),
/// by the whole-list scan (`Off`, the code before the trees), or both with every answer compared (`Checked`: a difference is
/// counted in [`contact_mismatches`] and the scan's answer is used). `Off` and `Checked` are for tests and measurements.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ContactTreeMode {
    On,
    Off,
    Checked,
}

thread_local! {
    static TREE_MODE: std::cell::Cell<ContactTreeMode> = const { std::cell::Cell::new(ContactTreeMode::On) };
    static MISMATCHES: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
    static WORK: std::cell::Cell<ContactWork> = const { std::cell::Cell::new(ContactWork { tri_boxes: 0, rays: 0, always: 0 }) };
}

/// Set [`ContactTreeMode`] for this thread; returns the previous mode.
pub fn set_contact_tree_mode(m: ContactTreeMode) -> ContactTreeMode {
    TREE_MODE.with(|c| c.replace(m))
}
pub fn contact_tree_mode() -> ContactTreeMode {
    TREE_MODE.with(|c| c.get())
}
/// How many answers of the trees differed from the scan's in [`ContactTreeMode::Checked`] (this thread).
pub fn contact_mismatches() -> u64 {
    MISMATCHES.with(|c| c.get())
}
fn mismatch(what: &str) {
    MISMATCHES.with(|c| c.set(c.get() + 1));
    eprintln!("contact tree disagrees with the scan: {what}");
}

/// Work counters of the contact test (this thread), for tests and measurements: triangle boxes compared with a search box
/// (the scan's per-pair filters and the trees' leaves), ray-triangle tests of the containment check, and of those the tests of
/// triangles nearly edge-on to the ray that the trees always test ([`RayPrep`]).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ContactWork {
    pub tri_boxes: u64,
    pub rays: u64,
    pub always: u64,
}
pub fn contact_work() -> ContactWork {
    WORK.with(|c| c.get())
}
fn add_work(tri_boxes: usize, rays: usize) {
    add_work3(tri_boxes, rays, 0);
}
fn add_work3(tri_boxes: usize, rays: usize, always: usize) {
    WORK.with(|c| {
        let w = c.get();
        c.set(ContactWork { tri_boxes: w.tri_boxes + tri_boxes as u64, rays: w.rays + rays as u64, always: w.always + always as u64 })
    });
}

type Bx = (Vec3, Vec3);

/// A bounding-volume tree over one group's triangles. Nodes are in preorder (a node's first child follows it); a leaf holds
/// `order[start..start + count]`, indices into the group (the group itself is never reordered).
struct Tree {
    nodes: Vec<Node>,
    order: Vec<u32>,
    /// Node boxes of the triangles as stored (the assembled pose).
    boxes: Vec<Bx>,
}

#[derive(Clone, Copy)]
struct Node {
    start: u32,
    /// Triangles of a leaf; 0 for an inner node.
    count: u32,
    /// Second child of an inner node.
    right: u32,
}

const LEAF: usize = 8;

impl Tree {
    fn build(t: &[Tri]) -> Tree {
        let mut order: Vec<u32> = (0..t.len() as u32).collect();
        let cent: Vec<Vec3> = t.iter().map(|t| (t[0] + t[1] + t[2]).scale(1.0 / 3.0)).collect();
        let mut nodes = vec![];
        if !t.is_empty() {
            Self::split(&mut nodes, &mut order, &cent, 0, t.len());
        }
        let mut tree = Tree { nodes, order, boxes: vec![] };
        tree.boxes = tree.fit(t);
        tree
    }
    fn split(nodes: &mut Vec<Node>, order: &mut [u32], cent: &[Vec3], s: usize, e: usize) -> usize {
        let me = nodes.len();
        nodes.push(Node { start: s as u32, count: (e - s) as u32, right: 0 });
        if e - s <= LEAF {
            return me;
        }
        let (mut lo, mut hi) = (cent[order[s] as usize], cent[order[s] as usize]);
        for &k in &order[s..e] {
            lo = lo.min(cent[k as usize]);
            hi = hi.max(cent[k as usize]);
        }
        let ext = hi - lo;
        let ax = if ext.x >= ext.y && ext.x >= ext.z { 0 } else if ext.y >= ext.z { 1 } else { 2 };
        let m = (s + e) / 2;
        order[s..e].select_nth_unstable_by(m - s, |a, b| cent[*a as usize].get(ax).total_cmp(&cent[*b as usize].get(ax)).then(a.cmp(b)));
        nodes[me].count = 0;
        Self::split(nodes, order, cent, s, m);
        let r = Self::split(nodes, order, cent, m, e);
        nodes[me].right = r as u32;
        me
    }
    /// Node boxes of the triangles `t` (the group, as posed): each the exact min / max of its triangles' [`tri_box`]es.
    fn fit(&self, t: &[Tri]) -> Vec<Bx> {
        let mut b = vec![(Vec3::ZERO, Vec3::ZERO); self.nodes.len()];
        for i in (0..self.nodes.len()).rev() {
            let nd = self.nodes[i];
            b[i] = if nd.count > 0 {
                let r = &self.order[nd.start as usize..(nd.start + nd.count) as usize];
                let mut x = tri_box(&t[r[0] as usize]);
                for &k in &r[1..] {
                    let y = tri_box(&t[k as usize]);
                    x = (x.0.min(y.0), x.1.max(y.1));
                }
                x
            } else {
                let (l, r) = (b[i + 1], b[nd.right as usize]);
                (l.0.min(r.0), l.1.max(r.1))
            };
        }
        b
    }
    /// Pushes onto `out` every triangle `k` with `keep_tri(k)`, visiting only nodes with `keep_box(node box)`; `keep_box` must
    /// hold for every box that contains a box `keep_tri` holds for. Returns the triangles tested.
    fn query(&self, boxes: &[Bx], keep_box: impl Fn(Bx) -> bool, keep_tri: impl Fn(usize) -> bool, out: &mut Vec<usize>) -> usize {
        let mut tested = 0;
        if self.nodes.is_empty() {
            return 0;
        }
        let mut stack = vec![0usize];
        while let Some(i) = stack.pop() {
            if !keep_box(boxes[i]) {
                continue;
            }
            let nd = self.nodes[i];
            if nd.count > 0 {
                for &k in &self.order[nd.start as usize..(nd.start + nd.count) as usize] {
                    tested += 1;
                    if keep_tri(k as usize) {
                        out.push(k as usize);
                    }
                }
            } else {
                stack.push(nd.right as usize);
                stack.push(i + 1);
            }
        }
        tested
    }
}

/// The scene at one set of placements: posed triangles and boxes of every group, and (built when first needed) the node boxes,
/// the body centre and the ray preparation of each.
struct Posed<'a> {
    sc: &'a Scene,
    posed: Vec<Option<Vec<Tri>>>,
    boxes: Vec<Option<Bx>>,
    fits: Vec<Option<Vec<Bx>>>,
    mids: Vec<Option<Vec3>>,
    rays: Vec<Option<RayPrep>>,
}

impl<'a> Posed<'a> {
    fn new(sc: &'a Scene, places: &[Xf]) -> Posed<'a> {
        let posed = sc.posed(places);
        let n = sc.groups.len();
        let boxes = (0..n).map(|k| bbox(posed[k].as_deref().unwrap_or(&sc.groups[k]))).collect();
        Posed { sc, posed, boxes, fits: vec![None; n], mids: vec![None; n], rays: (0..n).map(|_| None).collect() }
    }
    fn tris(&self, k: usize) -> &[Tri] {
        self.posed[k].as_deref().unwrap_or(&self.sc.groups[k])
    }
    /// Node boxes of group `k` as posed (the stored ones for a group that did not move).
    fn fit(&mut self, k: usize) {
        if self.posed[k].is_some() && self.fits[k].is_none() {
            self.fits[k] = Some(self.sc.trees[k].fit(self.posed[k].as_deref().unwrap()));
        }
    }
    fn boxes_of(&self, k: usize) -> &[Bx] {
        self.fits[k].as_deref().unwrap_or(&self.sc.trees[k].boxes)
    }
    fn mid(&mut self, k: usize) -> Vec3 {
        if self.mids[k].is_none() {
            self.mids[k] = Some(centre(self.tris(k)));
        }
        self.mids[k].unwrap()
    }

    /// [`pair`] then [`nested`] of `i` and `j`, through the trees, the scan, or both (by `mode`).
    fn pair_or_nested(&mut self, mode: ContactTreeMode, i: usize, j: usize, near: f64) -> Option<Contact> {
        let (bi, bj) = (self.boxes[i].unwrap(), self.boxes[j].unwrap());
        match mode {
            ContactTreeMode::Off => pair(i, j, self.tris(i), self.tris(j), bi, bj, near).or_else(|| nested(i, j, self.tris(i), self.tris(j), bi, bj)),
            ContactTreeMode::On => self.pair_tree(i, j, near).or_else(|| self.nested_tree(i, j, false)),
            ContactTreeMode::Checked => {
                let (old_p, new_p) = (pair(i, j, self.tris(i), self.tris(j), bi, bj, near), self.pair_tree(i, j, near));
                if !same(&old_p, &new_p) {
                    mismatch(&format!("pair {i} {j} near {near}: scan {old_p:?}, tree {new_p:?}"));
                }
                // containment is compared on every pair, not only those without a crossing
                let (old_n, new_n) = (nested(i, j, self.tris(i), self.tris(j), bi, bj), self.nested_tree(i, j, true));
                if !same(&old_n, &new_n) {
                    mismatch(&format!("nested {i} {j}: scan {old_n:?}, tree {new_n:?}"));
                }
                old_p.or(old_n)
            }
        }
    }

    /// [`pair`] through the trees: the same triangle pairs in the same order.
    fn pair_tree(&mut self, i: usize, j: usize, near: f64) -> Option<Contact> {
        self.fit(i);
        self.fit(j);
        let bj = self.boxes[j].unwrap();
        let (ti, tj) = (self.tris(i), self.tris(j));
        let (fi, fj) = (self.boxes_of(i), self.boxes_of(j));
        let (tri_i, tri_j) = (&self.sc.trees[i], &self.sc.trees[j]);
        let reach = near.max(EPS_SIDE);
        let mut ci = vec![];
        let mut tested = tri_i.query(fi, |b| overlap(b, bj, reach), |k| overlap(tri_box(&ti[k]), bj, reach), &mut ci);
        ci.sort_unstable();
        let mut best: Option<Contact> = None;
        let mut cand = vec![];
        let mut found = None;
        'outer: for &a in &ci {
            let ta = &ti[a];
            let ba = tri_box(ta);
            cand.clear();
            tested += tri_j.query(fj, |b| overlap(ba, b, reach), |k| overlap(ba, tri_box(&tj[k]), reach), &mut cand);
            cand.sort_unstable();
            for &b in &cand {
                let tb = &tj[b];
                if let Some(p) = crossing(ta, tb) {
                    found = Some(Contact { a: i, b: j, kind: Kind::Cross, distance: 0.0, at: p });
                    break 'outer;
                }
                if near > 0.0 {
                    let (d, p) = distance(ta, tb);
                    if d < near && best.as_ref().map_or(true, |c| d < c.distance) {
                        best = Some(Contact { a: i, b: j, kind: Kind::Near, distance: d, at: p });
                    }
                }
            }
        }
        add_work(tested, 0);
        found.or(best)
    }

    /// [`nested`] through the trees. `check` also runs the scan's ray parity on every sample (checked mode).
    fn nested_tree(&mut self, i: usize, j: usize, check: bool) -> Option<Contact> {
        let p = self.contained_tree(i, j, check).or_else(|| self.contained_tree(j, i, check))?;
        Some(Contact { a: i, b: j, kind: Kind::Cross, distance: 0.0, at: p })
    }

    /// [`contained`] of group `ka` in group `kb`.
    fn contained_tree(&mut self, ka: usize, kb: usize, check: bool) -> Option<Vec3> {
        if self.tris(ka).is_empty() || self.tris(kb).is_empty() {
            return None;
        }
        let mid = self.mid(ka);
        let pts = samples(self.tris(ka), mid);
        let bb = self.boxes[kb].unwrap();
        for p in &pts {
            if !self.inside_tree(*p, kb, bb, check) {
                return None;
            }
        }
        Some(pts[0])
    }

    /// [`inside`] of `p` in group `kb` (box `bb`): the same parity, counting only triangles near the ray's line.
    fn inside_tree(&mut self, p: Vec3, kb: usize, bb: Bx, check: bool) -> bool {
        if p.x < bb.0.x || p.x > bb.1.x || p.y < bb.0.y || p.y > bb.1.y || p.z < bb.0.z || p.z > bb.1.z {
            return false;
        }
        self.fit(kb);
        if self.rays[kb].is_none() {
            self.rays[kb] = Some(RayPrep::new(self.tris(kb), bb));
        }
        let t = self.tris(kb);
        let prep = self.rays[kb].as_ref().unwrap();
        let tree = &self.sc.trees[kb];
        let boxes = self.boxes_of(kb);
        let m = prep.margin;
        let mut n = 0usize;
        let mut rays = 0usize;
        for &k in &prep.always {
            rays += 1;
            if ray_hit(p, &t[k as usize]) {
                n += 1;
            }
        }
        let mut hits = vec![];
        tree.query(
            boxes,
            |b| line_meets(p, (b.0 - Vec3::new(m, m, m), b.1 + Vec3::new(m, m, m))),
            |k| !prep.flag[k],
            &mut hits,
        );
        for &k in &hits {
            rays += 1;
            if ray_hit(p, &t[k]) {
                n += 1;
            }
        }
        add_work3(0, rays, prep.always.len());
        let r = n % 2 == 1;
        if check {
            let old = inside(p, t, bb);
            if old != r {
                mismatch(&format!("inside {p:?} of group {kb}: scan {old}, tree {r}"));
                return old;
            }
        }
        r
    }
}

/// The same answer, bit for bit.
fn same(a: &Option<Contact>, b: &Option<Contact>) -> bool {
    match (a, b) {
        (None, None) => true,
        (Some(a), Some(b)) => {
            a.a == b.a
                && a.b == b.b
                && a.kind == b.kind
                && a.distance.to_bits() == b.distance.to_bits()
                && a.at.x.to_bits() == b.at.x.to_bits()
                && a.at.y.to_bits() == b.at.y.to_bits()
                && a.at.z.to_bits() == b.at.z.to_bits()
        }
        _ => false,
    }
}

/// Whether the whole line `p + t RAY` (any `t`) meets the box `b`. Every direction component of [`RAY`] is positive.
fn line_meets(p: Vec3, b: Bx) -> bool {
    let (mut t0, mut t1) = (f64::NEG_INFINITY, f64::INFINITY);
    for ax in 0..3 {
        let (o, d) = (p.get(ax), RAY.get(ax));
        t0 = t0.max((b.0.get(ax) - o) / d);
        t1 = t1.min((b.1.get(ax) - o) / d);
    }
    t0 <= t1
}

/// What the ray parity of one group needs at a pose, beyond its node boxes.
///
/// The ray test ([`ray_hit`]) counts a triangle when its computed barycentric `u`, `v` lie in the triangle and the hit is ahead.
/// `u = s·h / a` and `v = d·q / a` with `a = e1·(d×e2)`; each of `s·h`, `d·q` and `a` is computed with an absolute error under
/// `E = 64 eps |S|_1 |d|_1 L` (`eps = 2^-53`; `S` the group's box diagonal, which bounds `p - T0` because `p` is inside the box;
/// `L` the longest edge `e1`, `e2` in the 1-norm; 64 is several times the textbook bound of a 3-term dot of a cross product).
/// For a triangle with `|a| >= 1024 E` the exact barycentrics of the line's crossing of the triangle's plane then differ from the
/// computed ones by under 0.3 %, so the crossing point (which lies on the line) is within `0.01 L` of the triangle and of its box.
/// So a node whose box, grown by `margin = L / 64` plus a rounding allowance, misses the line holds no counted triangle of that
/// kind; triangles with `1e-14 <= |a| < 1024 E` (the ray test skips `|a| < 1e-14`) are listed in `always` and always tested.
struct RayPrep {
    always: Vec<u32>,
    /// `flag[k]`: triangle `k` is in `always` (the tree walk skips it, so none is counted twice).
    flag: Vec<bool>,
    margin: f64,
}

impl RayPrep {
    fn new(t: &[Tri], bb: Bx) -> RayPrep {
        let n1 = |v: Vec3| v.x.abs() + v.y.abs() + v.z.abs();
        let mut l = 0.0f64;
        for tr in t {
            l = l.max(n1(tr[1] - tr[0])).max(n1(tr[2] - tr[0]));
        }
        let s = n1(bb.1 - bb.0);
        let e = 64.0 * (f64::EPSILON / 2.0) * s * n1(RAY) * l;
        let a_min = 1024.0 * e;
        let mut always = vec![];
        let mut flag = vec![false; t.len()];
        for (k, tr) in t.iter().enumerate() {
            let a = ray_det(tr).abs();
            if a >= 1e-14 && !(a >= a_min) {
                always.push(k as u32);
                flag[k] = true;
            }
        }
        let c = [bb.0.x, bb.0.y, bb.0.z, bb.1.x, bb.1.y, bb.1.z].iter().fold(0.0f64, |m, v| m.max(v.abs()));
        RayPrep { always, flag, margin: l / 64.0 + 2e-9 * (1.0 + c) }
    }
}

fn is_identity(x: &Xf) -> bool {
    let i = Xf::IDENTITY;
    x.r.iter().zip(i.r.iter()).all(|(a, b)| (a - b).abs() < 1e-12) && x.t.iter().all(|t| t.abs() < 1e-9)
}

fn bbox(t: &[Tri]) -> Option<(Vec3, Vec3)> {
    let mut it = t.iter().flat_map(|t| t.iter());
    let f = *it.next()?;
    Some(it.fold((f, f), |(lo, hi), p| (lo.min(*p), hi.max(*p))))
}

fn overlap(a: (Vec3, Vec3), b: (Vec3, Vec3), r: f64) -> bool {
    a.0.x <= b.1.x + r && b.0.x <= a.1.x + r && a.0.y <= b.1.y + r && b.0.y <= a.1.y + r && a.0.z <= b.1.z + r && b.0.z <= a.1.z + r
}

fn tri_box(t: &Tri) -> (Vec3, Vec3) {
    (t[0].min(t[1]).min(t[2]), t[0].max(t[1]).max(t[2]))
}

/// One component wholly inside the other (counts as a crossing).
fn nested(i: usize, j: usize, ti: &[Tri], tj: &[Tri], bi: (Vec3, Vec3), bj: (Vec3, Vec3)) -> Option<Contact> {
    let p = contained(ti, tj, bj).or_else(|| contained(tj, ti, bi))?;
    Some(Contact { a: i, b: j, kind: Kind::Cross, distance: 0.0, at: p })
}

/// Contact of two components: the crossing if any (distance 0), else the closest approach under `near` (0 = do not look).
fn pair(i: usize, j: usize, ti: &[Tri], tj: &[Tri], bi: (Vec3, Vec3), bj: (Vec3, Vec3), near: f64) -> Option<Contact> {
    let reach = near.max(EPS_SIDE);
    // triangles of each side that reach the other's box
    let ci: Vec<usize> = (0..ti.len()).filter(|&k| overlap(tri_box(&ti[k]), bj, reach)).collect();
    let cj: Vec<usize> = (0..tj.len()).filter(|&k| overlap(tri_box(&tj[k]), bi, reach)).collect();
    add_work(ti.len() + tj.len(), 0);
    if ci.is_empty() || cj.is_empty() {
        return None;
    }
    // grid over the candidates of j
    let lo = bi.0.max(bj.0) - Vec3::new(reach, reach, reach);
    let hi = bi.1.min(bj.1) + Vec3::new(reach, reach, reach);
    let ext = hi - lo;
    let avg = {
        let s: f64 = cj.iter().map(|&k| (tri_box(&tj[k]).1 - tri_box(&tj[k]).0).len()).sum();
        s / cj.len() as f64
    };
    let longest = ext.x.max(ext.y).max(ext.z).max(1e-9);
    let cell = avg.max(longest / 48.0).max(reach).max(1e-6);
    let dim = |e: f64| ((e / cell).ceil() as usize).clamp(1, 64);
    let (nx, ny, nz) = (dim(ext.x), dim(ext.y), dim(ext.z));
    let idx = |p: Vec3| -> (usize, usize, usize) {
        let f = |v: f64, l: f64, n: usize| (((v - l) / cell).floor().max(0.0) as usize).min(n - 1);
        (f(p.x, lo.x, nx), f(p.y, lo.y, ny), f(p.z, lo.z, nz))
    };
    let mut grid: Vec<Vec<u32>> = vec![vec![]; nx * ny * nz];
    for &k in &cj {
        let (a, b) = tri_box(&tj[k]);
        let (a, b) = (idx(a - Vec3::new(reach, reach, reach)), idx(b + Vec3::new(reach, reach, reach)));
        for x in a.0..=b.0 {
            for y in a.1..=b.1 {
                for z in a.2..=b.2 {
                    grid[(x * ny + y) * nz + z].push(k as u32);
                }
            }
        }
    }
    let mut best: Option<Contact> = None;
    let mut seen: Vec<u32> = vec![];
    for &a in &ci {
        let (lo_a, hi_a) = tri_box(&ti[a]);
        let (g0, g1) = (idx(lo_a - Vec3::new(reach, reach, reach)), idx(hi_a + Vec3::new(reach, reach, reach)));
        seen.clear();
        for x in g0.0..=g1.0 {
            for y in g0.1..=g1.1 {
                for z in g0.2..=g1.2 {
                    seen.extend_from_slice(&grid[(x * ny + y) * nz + z]);
                }
            }
        }
        seen.sort_unstable();
        seen.dedup();
        add_work(seen.len(), 0);
        for &b in &seen {
            let (tb, ta) = (&tj[b as usize], &ti[a]);
            if !overlap(tri_box(ta), tri_box(tb), reach) {
                continue;
            }
            if let Some(p) = crossing(ta, tb) {
                return Some(Contact { a: i, b: j, kind: Kind::Cross, distance: 0.0, at: p });
            }
            if near > 0.0 {
                let (d, p) = distance(ta, tb);
                if d < near && best.as_ref().map_or(true, |c| d < c.distance) {
                    best = Some(Contact { a: i, b: j, kind: Kind::Near, distance: d, at: p });
                }
            }
        }
    }
    best
}

// ------------------------------------------------------------------ containment

/// Direction of the containment ray: slightly off the axes so it avoids shared edges.
const RAY: Vec3 = Vec3 { x: 1.0, y: 3.1e-3, z: 1.7e-3 };

/// The Moller-Trumbore determinant `a` of triangle `tr` for [`RAY`] (as [`ray_hit`] computes it).
#[inline]
fn ray_det(tr: &Tri) -> f64 {
    let (e1, e2) = (tr[1] - tr[0], tr[2] - tr[0]);
    let h = RAY.cross(e2);
    e1.dot(h)
}

/// Whether the ray from `p` along [`RAY`] crosses triangle `tr` (Moller-Trumbore).
#[inline]
fn ray_hit(p: Vec3, tr: &Tri) -> bool {
    let d = RAY;
    let (e1, e2) = (tr[1] - tr[0], tr[2] - tr[0]);
    let h = d.cross(e2);
    let a = e1.dot(h);
    if a.abs() < 1e-14 {
        return false;
    }
    let f = 1.0 / a;
    let s = p - tr[0];
    let u = f * s.dot(h);
    if !(0.0..=1.0).contains(&u) {
        return false;
    }
    let q = s.cross(e1);
    let v = f * d.dot(q);
    if v < 0.0 || u + v > 1.0 {
        return false;
    }
    f * e2.dot(q) > 1e-9
}

/// Whether `p` is inside the closed surface `t` (parity of the crossings of a ray, slightly off the axes so it avoids shared edges).
fn inside(p: Vec3, t: &[Tri], bx: (Vec3, Vec3)) -> bool {
    if p.x < bx.0.x || p.x > bx.1.x || p.y < bx.0.y || p.y > bx.1.y || p.z < bx.0.z || p.z > bx.1.z {
        return false;
    }
    let mut n = 0usize;
    for tr in t {
        if ray_hit(p, tr) {
            n += 1;
        }
    }
    add_work(0, t.len());
    n % 2 == 1
}

/// A point of `a` that lies inside the closed surface `b`, when `a` is wholly inside it (three spread samples must all be inside, so
/// two bodies that merely touch do not count). A body wholly inside another has no surface crossing, so [`pair`] cannot see it.
fn contained(a: &[Tri], b: &[Tri], bb: (Vec3, Vec3)) -> Option<Vec3> {
    if a.is_empty() || b.is_empty() {
        return None;
    }
    let pts = samples(a, centre(a));
    pts.iter().all(|p| inside(*p, b, bb)).then_some(pts[0])
}

/// The mean of the triangle centroids of `a` (not empty), summed in order.
fn centre(a: &[Tri]) -> Vec3 {
    let mut s = Vec3::ZERO;
    for t in a {
        s = s + (t[0] + t[1] + t[2]).scale(1.0 / 3.0);
    }
    s.scale(1.0 / a.len() as f64)
}

/// The containment samples of `a` (not empty): centroids of three spread triangles, nudged 1 % toward `mid`, the middle of the
/// body, so that a face lying flush on the other's surface (a cap against a plate) does not sit exactly on it.
fn samples(a: &[Tri], mid: Vec3) -> [Vec3; 3] {
    [0, a.len() / 3, 2 * a.len() / 3].map(|k| {
        let c = (a[k][0] + a[k][1] + a[k][2]).scale(1.0 / 3.0);
        c + (mid - c).scale(0.01)
    })
}

// ------------------------------------------------------------------ triangle geometry

/// Where segment `p q` pierces triangle `t` (both ends beyond [`EPS_SIDE`] of its plane, on opposite sides, inside the triangle).
fn seg_tri(p: Vec3, q: Vec3, t: &Tri) -> Option<Vec3> {
    let (a, b, c) = (t[0], t[1], t[2]);
    let n = (b - a).cross(c - a);
    let nl = n.len();
    if nl < 1e-18 {
        return None;
    }
    let n = n.scale(1.0 / nl);
    let (dp, dq) = (n.dot(p - a), n.dot(q - a));
    if !((dp > EPS_SIDE && dq < -EPS_SIDE) || (dp < -EPS_SIDE && dq > EPS_SIDE)) {
        return None;
    }
    let x = p + (q - p).scale(dp / (dp - dq));
    // the piercing point must be inside by the same margin: a rim that only touches (a cylinder's end against a plate) is not a crossing
    let within = |p: Vec3, q: Vec3| {
        let e = q - p;
        let l = e.len();
        l > 0.0 && n.dot(e.cross(x - p)) / l >= EPS_SIDE
    };
    let inside = within(a, b) && within(b, c) && within(c, a);
    inside.then_some(x)
}

/// A point where the two triangles properly cross, if they do.
pub fn crossing(a: &Tri, b: &Tri) -> Option<Vec3> {
    for k in 0..3 {
        if let Some(p) = seg_tri(a[k], a[(k + 1) % 3], b) {
            return Some(p);
        }
        if let Some(p) = seg_tri(b[k], b[(k + 1) % 3], a) {
            return Some(p);
        }
    }
    None
}

fn closest_on_tri(p: Vec3, t: &Tri) -> Vec3 {
    // Ericson, Real-Time Collision Detection, 5.1.5
    let (a, b, c) = (t[0], t[1], t[2]);
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return a + ab.scale(d1 / (d1 - d3));
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return a + ac.scale(d2 / (d2 - d6));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        return b + (c - b).scale((d4 - d3) / ((d4 - d3) + (d5 - d6)));
    }
    let den = 1.0 / (va + vb + vc);
    a + ab.scale(vb * den) + ac.scale(vc * den)
}

fn closest_segs(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3) -> (Vec3, Vec3) {
    // Ericson 5.1.9
    let (d1, d2, r) = (q1 - p1, q2 - p2, p1 - p2);
    let (a, e, f) = (d1.dot(d1), d2.dot(d2), d2.dot(r));
    let eps = 1e-18;
    let (s, t);
    if a <= eps && e <= eps {
        return (p1, p2);
    }
    if a <= eps {
        s = 0.0;
        t = (f / e).clamp(0.0, 1.0);
    } else {
        let c = d1.dot(r);
        if e <= eps {
            t = 0.0;
            s = (-c / a).clamp(0.0, 1.0);
        } else {
            let b = d1.dot(d2);
            let den = a * e - b * b;
            let mut s0 = if den > eps { ((b * f - c * e) / den).clamp(0.0, 1.0) } else { 0.0 };
            let mut t0 = (b * s0 + f) / e;
            if t0 < 0.0 {
                t0 = 0.0;
                s0 = (-c / a).clamp(0.0, 1.0);
            } else if t0 > 1.0 {
                t0 = 1.0;
                s0 = ((b - c) / a).clamp(0.0, 1.0);
            }
            s = s0;
            t = t0;
        }
    }
    (p1 + d1.scale(s), p2 + d2.scale(t))
}

/// Closest distance between two triangles that do not cross, and the midpoint of the closest pair of points.
pub fn distance(a: &Tri, b: &Tri) -> (f64, Vec3) {
    let mut best = (f64::INFINITY, Vec3::ZERO);
    let mut take = |p: Vec3, q: Vec3| {
        let d = p.dist(q);
        if d < best.0 {
            best = (d, (p + q).scale(0.5));
        }
    };
    for k in 0..3 {
        take(a[k], closest_on_tri(a[k], b));
        take(closest_on_tri(b[k], a), b[k]);
        for l in 0..3 {
            let (p, q) = closest_segs(a[k], a[(k + 1) % 3], b[l], b[(l + 1) % 3]);
            take(p, q);
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }
    #[test]
    fn crossing_triangles_are_found_and_touching_ones_are_not() {
        let flat: Tri = [v(0.0, 0.0, 0.0), v(10.0, 0.0, 0.0), v(0.0, 10.0, 0.0)];
        let through: Tri = [v(2.0, 2.0, -1.0), v(2.0, 2.0, 1.0), v(4.0, 2.0, 0.0)];
        let p = crossing(&flat, &through).expect("crosses");
        assert!((p.z).abs() < 1e-9 && (p.x - 2.0).abs() < 1e-9);
        let touching: Tri = [v(2.0, 2.0, 0.0), v(2.0, 2.0, 1.0), v(4.0, 2.0, 1.0)];
        assert!(crossing(&flat, &touching).is_none(), "an edge ending on the plane only touches");
        let coplanar: Tri = [v(1.0, 1.0, 0.0), v(5.0, 1.0, 0.0), v(1.0, 5.0, 0.0)];
        assert!(crossing(&flat, &coplanar).is_none(), "coplanar overlap is not a crossing");
    }
    #[test]
    fn distances_are_exact() {
        let a: Tri = [v(0.0, 0.0, 0.0), v(10.0, 0.0, 0.0), v(0.0, 10.0, 0.0)];
        let above: Tri = [v(1.0, 1.0, 0.5), v(3.0, 1.0, 0.5), v(1.0, 3.0, 0.5)];
        let (d, at) = distance(&a, &above);
        assert!((d - 0.5).abs() < 1e-12 && (at.z - 0.25).abs() < 1e-12, "{d} {at:?}");
        // edge to edge, skew: x axis edge vs an edge along y at height 2, shifted
        let b: Tri = [v(20.0, 0.0, 0.0), v(30.0, 0.0, 0.0), v(20.0, 10.0, 0.0)];
        let c: Tri = [v(25.0, -5.0, 2.0), v(25.0, 5.0, 2.0), v(25.0, 5.0, 8.0)];
        let (d, _) = distance(&b, &c);
        assert!((d - 2.0).abs() < 1e-12, "{d}");
    }
}

#[cfg(test)]
mod nested_tests {
    use super::*;
    fn cube(lo: f64, hi: f64) -> Vec<Tri> {
        let v = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
        let c = [v(lo, lo, lo), v(hi, lo, lo), v(hi, hi, lo), v(lo, hi, lo), v(lo, lo, hi), v(hi, lo, hi), v(hi, hi, hi), v(lo, hi, hi)];
        let q = |a: usize, b: usize, cc: usize, d: usize| [[c[a], c[b], c[cc]], [c[a], c[cc], c[d]]];
        [q(0, 1, 2, 3), q(4, 5, 6, 7), q(0, 1, 5, 4), q(2, 3, 7, 6), q(1, 2, 6, 5), q(0, 3, 7, 4)].concat()
    }
    #[test]
    fn a_cube_inside_a_cube_is_nested_and_one_beside_it_is_not() {
        let big = cube(0.0, 10.0);
        let bb = (Vec3::new(0.0, 0.0, 0.0), Vec3::new(10.0, 10.0, 10.0));
        assert!(contained(&cube(3.0, 5.0), &big, bb).is_some());
        assert!(contained(&cube(11.0, 12.0), &big, bb).is_none());
        // touching faces (a cube sitting on the big one) is not nested
        assert!(contained(&cube(10.0, 12.0), &big, bb).is_none());
        assert!(contained(&big, &cube(3.0, 5.0), (Vec3::new(3.0, 3.0, 3.0), Vec3::new(5.0, 5.0, 5.0))).is_none());
    }
}
