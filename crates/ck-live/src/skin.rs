//! The display mesh of one body structure, tied to the body instead of to coordinates.
//!
//! The template body is meshed once. Every mesh vertex on a face boundary is a sample of an edge (kept as a fraction of the
//! edge's parameter range); every other vertex is a place in its face's (u, v) box. So the same triangles can be laid on any
//! body of the same structure ([`Skin::lay`]), and between two such bodies each vertex moves along a smooth path.

use ck_core::fxhash::FxHashMap as HashMap;
use ck_geom::{Vec2, Vec3};
use ck_tess::face::FaceMesh;
use ck_topo::body::{Body, CoedgeId, EdgeId, FaceId};

/// Where a mesh vertex of a face sits.
#[derive(Clone, Copy, Debug)]
pub enum At {
    /// Sample `k` of the coedge's edge.
    Rim(CoedgeId, u32),
    /// Inside the face, as fractions of the (u, v) box of its boundary.
    In(f64, f64),
}

#[derive(Clone)]
pub struct FaceSkin {
    pub face: FaceId,
    /// Range of this face's vertices in the per-sample normals (and the triangles below index into it).
    pub v0: usize,
    /// Global point of each vertex.
    pub pt: Vec<u32>,
    pub at: Vec<At>,
    /// (u, v) on the template.
    pub uv: Vec<Vec2>,
    pub tris: Vec<[u32; 3]>,
    /// Range start of this face's triangles in the per-sample `mids`.
    pub t0: usize,
    /// Silhouette candidates: (earlier triangle, later triangle, edge of the later one), and their start in `sil`.
    pub sil: Vec<(u32, u32, u8)>,
    pub sil0: usize,
    pub planar: bool,
    /// Cut windows of a spline that closes on itself: a point past the window's end is evaluated one width back.
    pub(crate) win: [Option<(f64, f64)>; 2],
}

impl FaceSkin {
    /// The place inside the surface's cut window.
    pub fn cut(&self, mut q: Vec2) -> Vec2 {
        if let Some((c, p)) = self.win[0].filter(|w| q.x >= w.0 + w.1) {
            q.x = (q.x - p).max(c);
        }
        if let Some((c, p)) = self.win[1].filter(|w| q.y >= w.0 + w.1) {
            q.y = (q.y - p).max(c);
        }
        q
    }
}

/// One edge of the reply (a chain of body edges).
pub struct WireEdge {
    pub key: String,
    pub faces: Vec<String>,
    /// Global points of the polyline.
    pub pts: Vec<u32>,
}

pub struct Skin {
    /// Fractions of each edge's samples (by edge index), and their first global point.
    pub frac: Vec<Vec<f64>>,
    pub edge_pt: Vec<u32>,
    pub faces: Vec<Option<FaceSkin>>,
    pub edges: Vec<WireEdge>,
    pub num_pts: usize,
    /// First global point inside a face.
    pub inner0: usize,
    pub num_vn: usize,
    pub num_tris: usize,
    pub num_sil: usize,
    /// How the template was sampled, to mesh a single face again the same way.
    pub(crate) how: ck_tess::mesh::EdgeSampling,
    pub(crate) tol: Option<ck_tess::curvature::Tol>,
}

/// The skin laid on one body.
#[derive(Default, Clone)]
pub struct Laid {
    /// Global points: body vertices, edge samples, points inside faces.
    pub pts: Vec<Vec3>,
    /// (u, v) of the points inside faces.
    pub uv: Vec<Vec2>,
    /// Per face vertex, outward unit normal.
    pub nrm: Vec<Vec3>,
    /// Per triangle, the three shading corrections (see `ck_tess::mesh`).
    pub mids: Vec<[f32; 9]>,
    /// Per silhouette candidate, the two facet normals.
    pub sil: Vec<[f32; 6]>,
}

impl Laid {
    pub fn bytes(&self) -> usize {
        (self.pts.len() + self.nrm.len()) * 24 + self.uv.len() * 16 + self.mids.len() * 36 + self.sil.len() * 24
    }
}

fn param(b: &Body, e: EdgeId, f: f64) -> f64 {
    let ed = b.edge(e);
    if f >= 1.0 {
        ed.t1
    } else {
        ed.t0 + (ed.t1 - ed.t0) * f
    }
}

/// Work units one face may be meshed afresh with. With 200,000 some had an eighth of the triangles a rebuild gives them, and dents.
const REMESH_WORK: u64 = 4_000_000;
/// Steps its triangulations may take, all attempts together (`ck_tess::cdt::StepScope`). The most seen in 8,000 frames is 21,000;
/// 100,000 are 10 to 20 ms.
const REMESH_STEPS: u64 = 250_000;

/// Why a face has no triangles of its own.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Bare {
    /// None that cover it.
    Open,
    /// None within the work a frame may take.
    Late,
}

impl Skin {
    pub fn new(b: &Body) -> Skin {
        let tess = ck_tess::mesh::tessellate_memo(b);
        let mut frac = vec![vec![]; b.edges.len()];
        let mut edge_pt = vec![0u32; b.edges.len()];
        let mut n = b.vertices.len();
        for e in b.edge_ids() {
            let ed = b.edge(e);
            let span = ed.t1 - ed.t0;
            let ps = &tess.edges.params[e.idx()];
            frac[e.idx()] = if ps.len() < 2 || span == 0.0 { vec![0.0, 1.0] } else { ps.iter().enumerate().map(|(i, &t)| if i == 0 { 0.0 } else if i + 1 == ps.len() { 1.0 } else { (t - ed.t0) / span }).collect() };
            edge_pt[e.idx()] = n as u32;
            n += frac[e.idx()].len();
        }
        let mut sk = Skin { frac, edge_pt, faces: vec![], edges: vec![], num_pts: n, inner0: n, num_vn: 0, num_tris: 0, num_sil: 0, how: ck_tess::mesh::EdgeSampling { params: vec![], ..tess.edges.clone() }, tol: tess.tol };
        for (i, f) in b.face_ids().enumerate() {
            let fs = tess.faces.get(i).and_then(|m| m.as_ref()).map(|m| sk.face(b, f, m, [sk.num_pts, sk.num_vn, sk.num_tris, sk.num_sil]));
            sk.faces.push(fs.map(|(fs, n)| {
                [sk.num_pts, sk.num_vn, sk.num_tris, sk.num_sil] = n;
                fs
            }));
        }
        for (seq, chain) in b.wire_numbered().0 {
            let e = chain[0];
            if b.is_split_rail(e) {
                continue;
            }
            let mut names: Vec<String> = b.edge_faces(e).iter().map(|&f| b.face_id_str(f)).collect();
            names.sort();
            names.dedup();
            let key = if names.len() >= 2 { ck_topo::body::edge_key(&names[0], &names[1], seq) } else { format!("{}#{}", names[0], seq) };
            let mut pts = vec![];
            for &c in &chain {
                let m = sk.frac[c.idx()].len() - usize::from(tess.edges.virt[c.idx()].1);
                let skip = usize::from(!pts.is_empty());
                pts.extend((skip..m).map(|k| sk.edge_pt[c.idx()] + k as u32));
            }
            sk.edges.push(WireEdge { key, faces: names, pts });
        }
        sk
    }

    /// Mesh face `f` of `b` afresh, on the same edge samples: triangles of its own, to be laid with [`Skin::lay_one`], and whether the work
    /// it is given cut it short (it is coarser then).
    pub fn remesh(&self, b: &Body, f: FaceId) -> Result<(FaceSkin, bool), Bare> {
        let mut params = vec![vec![]; self.frac.len()];
        for e in b.face_edges(f) {
            params[e.idx()] = self.frac[e.idx()].iter().map(|&k| param(b, e, k)).collect();
        }
        // (within a frame's time: past it the face stays coarser)
        let _work = ck_core::budget::WorkScope::start(REMESH_WORK);
        // (an outline that folds over itself can take minutes: then there are no triangles, and the frame is held; the steps are taken
        // off those of the frame, `path::FRAME_STEPS`)
        let _steps = ck_tess::cdt::StepScope::start(REMESH_STEPS);
        let cuts = ck_tess::cdt::StepScope::cuts();
        let m = ck_tess::face::mesh_face(b, f, &params, &self.how.virt, &self.how.ssi, self.how.cuts[f.idx()], self.tol.as_ref().ok_or(Bare::Open)?);
        let late = ck_tess::cdt::StepScope::left() == Some(0) || ck_core::budget::ran_out() && !ck_core::budget::work_ran_out();
        if late {
            return Err(Bare::Late);
        }
        let m = m.map_err(|_| Bare::Open)?;
        if m.open || m.unrecovered > 0 || m.tris.is_empty() {
            return Err(Bare::Open);
        }
        Ok((self.face(b, f, &m, [self.num_pts, 0, 0, 0]).0, ck_core::budget::work_ran_out() || cuts != ck_tess::cdt::StepScope::cuts()))
    }

    /// One face with triangles of its own on `b`, whose other points are `pts`.
    pub fn lay_one(&self, b: &Body, fs: &FaceSkin, pts: &[Vec3]) -> Laid {
        let mut l = Laid { pts: pts.to_vec(), uv: vec![], nrm: vec![Vec3::ZERO; fs.pt.len()], mids: vec![[0.0; 9]; fs.tris.len()], sil: vec![[0.0; 6]; fs.sil.len()] };
        let inner = fs.at.iter().filter(|a| matches!(a, At::In(..))).count();
        l.pts.resize(self.num_pts + inner, Vec3::ZERO);
        l.uv.resize(l.pts.len() - self.inner0, Vec2::ZERO);
        self.lay_face(b, fs, &mut l);
        l
    }

    /// `m` tied to `b`; `from` = first free (point, vertex, triangle, silhouette) number, returned moved on.
    fn face(&self, b: &Body, f: FaceId, m: &FaceMesh, from: [usize; 4]) -> (FaceSkin, [usize; 4]) {
        let [mut num_pts, v0, t0, sil0] = from;
        let bits = |p: Vec3| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
        // the boundary samples of the face, by exact position first
        let mut rim: Vec<(CoedgeId, u32, Vec3, Vec2)> = vec![];
        let mut by: HashMap<[u64; 3], Vec<u32>> = HashMap::default();
        for &l in &b.face(f).loops {
            for &c in &b.lp(l).coedges {
                if !b.coedge(c).alive {
                    continue;
                }
                let e = b.coedge(c).edge;
                for k in 0..self.frac[e.idx()].len() {
                    let p = self.edge_point(b, e, k);
                    let uv = b.coedge_uv(c, param(b, e, self.frac[e.idx()][k]), None);
                    by.entry(bits(p)).or_default().push(rim.len() as u32);
                    rim.push((c, k as u32, p, uv));
                }
            }
        }
        let (pu, pv) = b.face(f).surface.periods();
        let duv = |a: Vec2, q: Vec2| {
            let w = |d: f64, p: Option<f64>| p.map_or(d, |p| d - (d / p).round() * p).abs();
            w(a.x - q.x, pu) + w(a.y - q.y, pv)
        };
        let scale = rim.iter().map(|r| r.2.len()).fold(1.0, f64::max);
        // (by place, for those that miss a sample by a rounding)
        let tol = 1e-11 * scale;
        let mut by_x: Vec<u32> = (0..rim.len() as u32).collect();
        by_x.sort_by(|&i, &j| rim[i as usize].2.x.total_cmp(&rim[j as usize].2.x));
        let near = |p: Vec3, uv: Vec2| -> Option<u32> {
            if let Some(v) = by.get(&bits(p)) {
                return v.iter().copied().min_by(|&x, &y| duv(rim[x as usize].3, uv).total_cmp(&duv(rim[y as usize].3, uv)));
            }
            let i = by_x.partition_point(|&i| rim[i as usize].2.x < p.x - 2.0 * tol);
            let near = by_x[i..].iter().take_while(|&&i| rim[i as usize].2.x <= p.x + 2.0 * tol).map(|&i| (rim[i as usize].2.dist(p), i));
            near.filter(|x| x.0 <= tol).min_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1))).map(|x| x.1)
        };
        let (lo, hi) = uv_box(m.uv.iter().copied());
        let mut pt = vec![];
        let mut at = vec![];
        for (i, &p) in m.pts.iter().enumerate() {
            match near(p, m.uv[i]) {
                Some(r) => {
                    let (c, k, ..) = rim[r as usize];
                    pt.push(self.edge_pt[b.coedge(c).edge.idx()] + k);
                    at.push(At::Rim(c, k));
                }
                None => {
                    pt.push(num_pts as u32);
                    num_pts += 1;
                    let q = |x: f64, a: f64, b: f64| if b > a { (x - a) / (b - a) } else { 0.0 };
                    at.push(At::In(q(m.uv[i].x, lo.x, hi.x), q(m.uv[i].y, lo.y, hi.y)));
                }
            }
        }
        let planar = matches!(b.face(f).surface, ck_geom::surface::Surface::Plane { .. });
        let win = if (pu, pv) == (None, None) { m.win } else { [None, None] };
        let sil = if planar { vec![] } else { silhouette_pairs(m) };
        let fs = FaceSkin { face: f, v0, pt, at, uv: m.uv.clone(), tris: m.tris.clone(), t0, sil0, sil, planar, win };
        let next = [num_pts, v0 + fs.pt.len(), t0 + fs.tris.len(), sil0 + fs.sil.len()];
        (fs, next)
    }

    fn edge_point(&self, b: &Body, e: EdgeId, k: usize) -> Vec3 {
        let ed = b.edge(e);
        let fr = &self.frac[e.idx()];
        if k == 0 {
            b.vertex(ed.v0).p
        } else if k + 1 == fr.len() {
            b.vertex(ed.v1).p
        } else {
            ed.curve.eval(param(b, e, fr[k]))
        }
    }

    /// This skin on `b` (a body with the template's arenas).
    pub fn lay(&self, b: &Body) -> Laid {
        let mut l = self.lay_rims(b);
        for fs in self.faces.iter().flatten() {
            self.lay_face(b, fs, &mut l);
        }
        l
    }

    /// The vertices and edge samples of [`Skin::lay`]; [`Skin::lay_face`] for every face makes it whole.
    pub fn lay_rims(&self, b: &Body) -> Laid {
        let mut l = Laid { pts: vec![Vec3::ZERO; self.num_pts], uv: vec![Vec2::ZERO; self.num_pts - self.inner0], nrm: vec![Vec3::ZERO; self.num_vn], mids: vec![[0.0; 9]; self.num_tris], sil: vec![[0.0; 6]; self.num_sil] };
        for v in b.vertex_ids() {
            l.pts[v.idx()] = b.vertex(v).p;
        }
        for e in b.edge_ids() {
            for k in 0..self.frac[e.idx()].len() {
                l.pts[self.edge_pt[e.idx()] as usize + k] = self.edge_point(b, e, k);
            }
        }
        l
    }

    pub fn lay_face(&self, b: &Body, fs: &FaceSkin, l: &mut Laid) {
        let face = b.face(fs.face);
        let surf = &face.surface;
        if fs.planar {
            let n = b.planar_normal(fs.face);
            l.nrm[fs.v0..fs.v0 + fs.pt.len()].fill(n);
            // (points inside a plane only occur on a face cut by a stray line; kept exact all the same)
        }
        let (pu, pv) = surf.periods();
        let mut uv: Vec<Vec2> = fs.uv.clone();
        let cut = |q: Vec2| fs.cut(q);
        if !fs.planar || fs.at.iter().any(|a| matches!(a, At::In(..))) {
            // boundary first: their box carries the inner points
            for (i, a) in fs.at.iter().enumerate() {
                if let At::Rim(c, k) = *a {
                    let e = b.coedge(c).edge;
                    let mut q = b.coedge_uv(c, param(b, e, self.frac[e.idx()][k as usize]), None);
                    if let Some(p) = pu {
                        q.x = ck_geom::pcurve::unwrap_near(q.x, fs.uv[i].x, p);
                    }
                    if let Some(p) = pv {
                        q.y = ck_geom::pcurve::unwrap_near(q.y, fs.uv[i].y, p);
                    }
                    uv[i] = q;
                }
            }
            let rim = |i: &usize| matches!(fs.at[*i], At::Rim(..));
            let idx: Vec<usize> = (0..uv.len()).filter(rim).collect();
            if idx.len() < uv.len() {
                // the inner points keep their place between the boundary's extremes on the template
                let (a0, a1) = uv_box(idx.iter().map(|&i| fs.uv[i]));
                let (b0, b1) = uv_box(idx.iter().map(|&i| uv[i]));
                let map = |x: f64, a0: f64, a1: f64, b0: f64, b1: f64| if a1 > a0 { b0 + (x - a0) / (a1 - a0) * (b1 - b0) } else { x };
                for i in 0..uv.len() {
                    if matches!(fs.at[i], At::In(..)) {
                        uv[i] = if idx.is_empty() { fs.uv[i] } else { Vec2::new(map(fs.uv[i].x, a0.x, a1.x, b0.x, b1.x), map(fs.uv[i].y, a0.y, a1.y, b0.y, b1.y)) };
                        l.uv[fs.pt[i] as usize - self.inner0] = uv[i];
                        let q = cut(uv[i]);
                        l.pts[fs.pt[i] as usize] = surf.eval(q.x, q.y);
                    }
                }
            }
        }
        if !fs.planar {
            for (i, &q) in uv.iter().enumerate() {
                l.nrm[fs.v0 + i] = FaceMesh::outward(surf, face.sense, cut(q));
            }
            for (t, tr) in fs.tris.iter().enumerate() {
                let m = &mut l.mids[fs.t0 + t];
                for k in 0..3 {
                    let (i, j) = (tr[k] as usize, tr[(k + 1) % 3] as usize);
                    let n = FaceMesh::outward(surf, face.sense, cut((uv[i] + uv[j]) * 0.5)) - (l.nrm[fs.v0 + i] + l.nrm[fs.v0 + j]) * 0.5;
                    m[3 * k] = n.x as f32;
                    m[3 * k + 1] = n.y as f32;
                    m[3 * k + 2] = n.z as f32;
                }
            }
            let facet = |t: u32| -> Vec3 {
                let tr = fs.tris[t as usize];
                let p = |k: usize| l.pts[fs.pt[tr[k] as usize] as usize];
                (p(1) - p(0)).cross(p(2) - p(0)).normalize()
            };
            for (i, &(a, c, _)) in fs.sil.iter().enumerate() {
                let (n, m) = (facet(a), facet(c));
                l.sil[fs.sil0 + i] = [n.x as f32, n.y as f32, n.z as f32, m.x as f32, m.y as f32, m.z as f32];
            }
        }
    }
}

pub fn uv_box(it: impl Iterator<Item = Vec2>) -> (Vec2, Vec2) {
    let mut lo = Vec2::new(f64::INFINITY, f64::INFINITY);
    let mut hi = Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
    for q in it {
        lo = Vec2::new(lo.x.min(q.x), lo.y.min(q.y));
        hi = Vec2::new(hi.x.max(q.x), hi.y.max(q.y));
    }
    (lo, hi)
}

/// Mesh edges shared by two triangles of the face, welded by position, that are strictly convex (as `ck_tess::mesh` lists them).
fn silhouette_pairs(m: &FaceMesh) -> Vec<(u32, u32, u8)> {
    let key = |p: Vec3| (p.x.to_bits(), p.y.to_bits(), p.z.to_bits());
    let r = |p: Vec3| Vec3::new(p.x as f32 as f64, p.y as f32 as f64, p.z as f32 as f64);
    let nor: Vec<Vec3> = m.tris.iter().map(|t| (r(m.pts[t[1] as usize]) - r(m.pts[t[0] as usize])).cross(r(m.pts[t[2] as usize]) - r(m.pts[t[0] as usize])).normalize()).collect();
    let mut seen: HashMap<((u64, u64, u64), (u64, u64, u64)), usize> = HashMap::default();
    let mut out = vec![];
    for (ti, t) in m.tris.iter().enumerate() {
        for k in 0..3 {
            let (pa, pb) = (m.pts[t[k] as usize], m.pts[t[(k + 1) % 3] as usize]);
            let (ka, kb) = (key(pa), key(pb));
            if ka == kb {
                continue;
            }
            if let Some(&tj) = seen.get(&(kb, ka)) {
                let s = nor[tj].dot(m.pts[t[(k + 2) % 3] as usize] - m.pts[m.tris[tj][0] as usize]);
                if s < 0.0 && nor[tj] != nor[ti] {
                    out.push((tj as u32, ti as u32, k as u8));
                }
            } else {
                seen.insert((ka, kb), ti);
            }
        }
    }
    out
}
