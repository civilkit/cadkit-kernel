//! Catmull-Clark subdivision surfaces (SubD) and their conversion to bicubic patches.
//!
//! A [`Cage`] (control net: points, faces of 3+ corners, crease / semi-sharp edges, corner vertices) is the
//! editable source of truth. [`to_patches`] turns it into one non-rational bicubic Bezier patch per quad of the
//! cage after `level` Catmull-Clark steps:
//!
//! * a regular quad (four smooth corners of valence 4, no sharp edge on its 3 x 3 neighbourhood of quads) gets the
//!   uniform bicubic B-spline of its 16 one-ring points: the Catmull-Clark limit surface there, exactly;
//! * a quad regular for its tags next to creases or the open boundary (boundary points with two faces, crease points
//!   with the crease running straight through, tagged corners of the boundary with one face; full creases only) gets the same exact bicubic from reflected control points
//!   ([`Mesh::phantom_grid`]);
//! * every other quad (next to an extraordinary vertex, a semi-sharp edge or an irregular corner) gets an
//!   approximation: each edge curve is shared by the two quads that meet there (exact when a regular quad owns
//!   the edge, otherwise fitted to limit points with the exact limit end points), and the four inner control
//!   points are fitted by least squares to limit points. The patches meet with position continuity (G0) by
//!   construction; tangent continuity at such edges is approximate and is measured (`max_normal_jump_deg`).
//!
//! The approximation is measured, not assumed: the limit surface is sampled at dyadic parameters on a grid
//! twice as fine as the fit used (so half the check points were not fitted), and the largest parametric
//! distance patch-to-limit is reported. Parametric distance bounds the geometric (closest point) distance from
//! above.
//!
//! Subdivision rules: Catmull-Clark (1978) with the DeRose-Kass-Truong (1998) crease rules: an edge of
//! sharpness s >= 1 (or infinite, a crease) uses the crease edge rule, its children carry s - 1; 0 < s < 1
//! blends the smooth and sharp rules. A vertex with 2 sharp edges uses the crease vertex rule, with 3 or more
//! (or tagged corner) it stays fixed. Open boundary edges are creases.

use crate::Vec3;
use std::collections::HashMap;

/// Sharpness of a crease (stays sharp at every level).
pub const CREASE: f64 = f64::INFINITY;
const NONE: u32 = u32::MAX;

/// The control net of a SubD surface.
#[derive(Debug, Clone, Default)]
pub struct Cage {
    pub v: Vec<Vec3>,
    /// faces, corners counter-clockwise seen from outside, 3 or more corners
    pub f: Vec<Vec<u32>>,
    /// sharp edges: (a, b, sharpness), sharpness > 0, [`CREASE`] for a crease
    pub sharp: Vec<(u32, u32, f64)>,
    /// corner vertices (stay where they are)
    pub corners: Vec<u32>,
}

/// A polygon mesh with the adjacency subdivision needs.
#[derive(Debug, Clone)]
pub struct Mesh {
    pub v: Vec<Vec3>,
    /// faces as CSR: corners of face `i` are `fv[fstart[i]..fstart[i + 1]]`
    pub fstart: Vec<u32>,
    pub fv: Vec<u32>,
    /// edge of corner slot `s` (`fv[s]` -> next corner)
    pub fe: Vec<u32>,
    /// edges (lo, hi)
    pub edges: Vec<[u32; 2]>,
    /// the faces on each edge (NONE when open)
    pub ef: Vec<[u32; 2]>,
    /// sharpness of each edge (CREASE on open edges)
    pub es: Vec<f64>,
    /// vertex -> edges (CSR)
    pub vstart: Vec<u32>,
    pub ve: Vec<u32>,
    /// vertex -> corner slots (CSR): the slot in `fv` (face found by `slot_face`)
    pub vcs: Vec<u32>,
    pub vcstart: Vec<u32>,
    pub slot_face: Vec<u32>,
    pub corner: Vec<bool>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Tag {
    Smooth,
    /// two sharp edges; the average sharpness of the two
    Crease(f64),
    /// a fixed vertex (3+ sharp edges or tagged); the average sharpness of its sharp edges (CREASE if tagged)
    Corner(f64),
}

fn ek(a: u32, b: u32) -> (u32, u32) {
    if a < b {
        (a, b)
    } else {
        (b, a)
    }
}

impl Mesh {
    pub fn from_cage(c: &Cage) -> Result<Mesh, String> {
        let mut fstart = vec![0u32];
        let mut fv = Vec::new();
        for (i, f) in c.f.iter().enumerate() {
            if f.len() < 3 {
                return Err(format!("face {i} has {} corners (3 or more needed)", f.len()));
            }
            for (k, &x) in f.iter().enumerate() {
                if x as usize >= c.v.len() {
                    return Err(format!("face {i} names point {x}, the cage has {}", c.v.len()));
                }
                if f[..k].contains(&x) {
                    return Err(format!("face {i} uses point {x} twice"));
                }
            }
            fv.extend_from_slice(f);
            fstart.push(fv.len() as u32);
        }
        let mut sharp = HashMap::new();
        for &(a, b, s) in &c.sharp {
            if !(s > 0.0) {
                return Err(format!("edge {a}-{b}: sharpness {s} (above 0 needed)"));
            }
            sharp.insert(ek(a, b), s);
        }
        let mut corner = vec![false; c.v.len()];
        for &x in &c.corners {
            if let Some(slot) = corner.get_mut(x as usize) {
                *slot = true;
            } else {
                return Err(format!("corner {x} is not a point of the cage"));
            }
        }
        let m = Mesh::build(c.v.clone(), fstart, fv, &sharp, corner)?;
        for &(a, b, _) in &c.sharp {
            if m.edge_index(a, b).is_none() {
                return Err(format!("sharp edge {a}-{b} is not an edge of the cage"));
            }
        }
        Ok(m)
    }

    fn build(v: Vec<Vec3>, fstart: Vec<u32>, fv: Vec<u32>, sharp: &HashMap<(u32, u32), f64>, corner: Vec<bool>) -> Result<Mesh, String> {
        let nf = fstart.len() - 1;
        let nv = v.len();
        let mut eidx: HashMap<(u32, u32), u32> = HashMap::with_capacity(fv.len());
        let mut edges = Vec::with_capacity(fv.len() / 2 + 8);
        let mut ef: Vec<[u32; 2]> = Vec::with_capacity(fv.len() / 2 + 8);
        let mut efwd: Vec<[bool; 2]> = Vec::with_capacity(fv.len() / 2 + 8);
        let mut fe = vec![0u32; fv.len()];
        let mut slot_face = vec![0u32; fv.len()];
        for fi in 0..nf {
            let (s0, s1) = (fstart[fi] as usize, fstart[fi + 1] as usize);
            let n = s1 - s0;
            for k in 0..n {
                let (a, b) = (fv[s0 + k], fv[s0 + (k + 1) % n]);
                slot_face[s0 + k] = fi as u32;
                let key = ek(a, b);
                let fwd = a < b;
                let e = *eidx.entry(key).or_insert_with(|| {
                    edges.push([key.0, key.1]);
                    ef.push([NONE, NONE]);
                    efwd.push([false, false]);
                    edges.len() as u32 - 1
                });
                let slot = &mut ef[e as usize];
                if slot[0] == NONE {
                    slot[0] = fi as u32;
                    efwd[e as usize][0] = fwd;
                } else if slot[1] == NONE {
                    if efwd[e as usize][0] == fwd {
                        return Err(format!("faces {} and {fi} run the same way along edge {}-{} (flip one of them)", slot[0], key.0, key.1));
                    }
                    slot[1] = fi as u32;
                } else {
                    return Err(format!("edge {}-{} has more than two faces", key.0, key.1));
                }
                fe[s0 + k] = e;
            }
        }
        let es: Vec<f64> = edges
            .iter()
            .zip(&ef)
            .map(|(e, f)| if f[1] == NONE { CREASE } else { sharp.get(&(e[0], e[1])).copied().unwrap_or(0.0) })
            .collect();
        // vertex -> edges
        let mut deg = vec![0u32; nv + 1];
        for e in &edges {
            deg[e[0] as usize] += 1;
            deg[e[1] as usize] += 1;
        }
        let mut vstart = vec![0u32; nv + 1];
        for i in 0..nv {
            vstart[i + 1] = vstart[i] + deg[i];
        }
        let mut fill = vstart.clone();
        let mut ve = vec![0u32; vstart[nv] as usize];
        for (i, e) in edges.iter().enumerate() {
            for &x in e {
                ve[fill[x as usize] as usize] = i as u32;
                fill[x as usize] += 1;
            }
        }
        let mut cdeg = vec![0u32; nv + 1];
        for &x in &fv {
            cdeg[x as usize] += 1;
        }
        let mut vcstart = vec![0u32; nv + 1];
        for i in 0..nv {
            vcstart[i + 1] = vcstart[i] + cdeg[i];
        }
        let mut fill = vcstart.clone();
        let mut vcs = vec![0u32; fv.len()];
        for (s, &x) in fv.iter().enumerate() {
            vcs[fill[x as usize] as usize] = s as u32;
            fill[x as usize] += 1;
        }
        Ok(Mesh { v, fstart, fv, fe, edges, ef, es, vstart, ve, vcs, vcstart, slot_face, corner })
    }

    pub fn num_faces(&self) -> usize {
        self.fstart.len() - 1
    }
    pub fn face(&self, f: usize) -> &[u32] {
        &self.fv[self.fstart[f] as usize..self.fstart[f + 1] as usize]
    }
    fn face_edges(&self, f: usize) -> &[u32] {
        &self.fe[self.fstart[f] as usize..self.fstart[f + 1] as usize]
    }
    pub fn edge_index(&self, a: u32, b: u32) -> Option<u32> {
        let (lo, hi) = ek(a, b);
        self.ve[self.vstart[lo as usize] as usize..self.vstart[lo as usize + 1] as usize].iter().copied().find(|&e| self.edges[e as usize] == [lo, hi])
    }
    fn vedges(&self, v: u32) -> &[u32] {
        &self.ve[self.vstart[v as usize] as usize..self.vstart[v as usize + 1] as usize]
    }
    fn vslots(&self, v: u32) -> &[u32] {
        &self.vcs[self.vcstart[v as usize] as usize..self.vcstart[v as usize + 1] as usize]
    }
    fn other(&self, e: u32, v: u32) -> u32 {
        let [a, b] = self.edges[e as usize];
        if a == v {
            b
        } else {
            a
        }
    }
    pub fn is_open(&self) -> bool {
        self.ef.iter().any(|f| f[1] == NONE)
    }
    pub fn all_quads(&self) -> bool {
        self.fstart.windows(2).all(|w| w[1] - w[0] == 4)
    }

    pub fn tag(&self, v: u32) -> Tag {
        let (mut n, mut sum) = (0usize, 0.0);
        for &e in self.vedges(v) {
            let s = self.es[e as usize];
            if s > 0.0 {
                n += 1;
                sum += s;
            }
        }
        let avg = if n == 0 { 0.0 } else { sum / n as f64 };
        if self.corner[v as usize] {
            Tag::Corner(CREASE)
        } else if n < 2 {
            Tag::Smooth
        } else if n == 2 {
            Tag::Crease(avg)
        } else {
            Tag::Corner(avg)
        }
    }

    fn face_point(&self, f: usize) -> Vec3 {
        let c = self.face(f);
        c.iter().fold(Vec3::ZERO, |a, &x| a + self.v[x as usize]) / c.len() as f64
    }

    /// The two sharp neighbours of a crease vertex (or the two open-edge neighbours of an open vertex).
    fn crease_nbrs(&self, v: u32, open_only: bool) -> Option<(u32, u32)> {
        let mut it = self.vedges(v).iter().filter(|&&e| if open_only { self.ef[e as usize][1] == NONE } else { self.es[e as usize] > 0.0 }).map(|&e| self.other(e, v));
        Some((it.next()?, it.next()?))
    }

    /// One Catmull-Clark step. Child `k` of face `f` (at corner `k`) is face `fstart[f] + k` of the result.
    pub fn subdivide(&self) -> Mesh {
        let nv = self.v.len();
        let ne = self.edges.len();
        let nf = self.num_faces();
        let fp: Vec<Vec3> = (0..nf).map(|f| self.face_point(f)).collect();
        let mut out = Vec::with_capacity(nv + ne + nf);
        // vertex points
        for v in 0..nv as u32 {
            let p = self.v[v as usize];
            let tag = self.tag(v);
            let edges = self.vedges(v);
            let n = edges.len();
            if n == 0 {
                out.push(p);
                continue;
            }
            let open = edges.iter().any(|&e| self.ef[e as usize][1] == NONE);
            let sharp_rule = |me: &Mesh| -> Vec3 {
                match tag {
                    Tag::Crease(_) => {
                        let (a, b) = me.crease_nbrs(v, false).unwrap();
                        (p * 6.0 + me.v[a as usize] + me.v[b as usize]) / 8.0
                    }
                    _ => p,
                }
            };
            let smooth_rule = |me: &Mesh| -> Vec3 {
                let slots = me.vslots(v);
                let q = slots.iter().fold(Vec3::ZERO, |a, &s| a + fp[me.slot_face[s as usize] as usize]) / slots.len() as f64;
                let r = edges.iter().fold(Vec3::ZERO, |a, &e| a + (p + me.v[me.other(e, v) as usize]) * 0.5) / n as f64;
                (q + r * 2.0 + p * (n as f64 - 3.0)) / n as f64
            };
            let q = match tag {
                Tag::Smooth if open => p, // an open vertex with one open edge: cannot happen on a manifold; keep it
                Tag::Smooth => smooth_rule(self),
                Tag::Crease(s) | Tag::Corner(s) if s >= 1.0 || open => sharp_rule(self),
                Tag::Crease(s) | Tag::Corner(s) => smooth_rule(self) * (1.0 - s) + sharp_rule(self) * s,
            };
            out.push(q);
        }
        // edge points
        for (i, e) in self.edges.iter().enumerate() {
            let (a, b) = (self.v[e[0] as usize], self.v[e[1] as usize]);
            let mid = (a + b) * 0.5;
            let s = self.es[i];
            let f = self.ef[i];
            out.push(if f[1] == NONE || s >= 1.0 {
                mid
            } else {
                let sm = (a + b + fp[f[0] as usize] + fp[f[1] as usize]) * 0.25;
                if s > 0.0 {
                    sm * (1.0 - s) + mid * s
                } else {
                    sm
                }
            });
        }
        out.extend_from_slice(&fp);
        let e0 = nv as u32;
        let f0 = (nv + ne) as u32;
        let mut fstart = Vec::with_capacity(self.fv.len() + 1);
        fstart.push(0u32);
        let mut fv = Vec::with_capacity(self.fv.len() * 4);
        for f in 0..nf {
            let c = self.face(f);
            let es = self.face_edges(f);
            let n = c.len();
            for k in 0..n {
                fv.extend_from_slice(&[c[k], e0 + es[k], f0 + f as u32, e0 + es[(k + n - 1) % n]]);
                fstart.push(fv.len() as u32);
            }
        }
        let mut sharp = HashMap::new();
        for (i, e) in self.edges.iter().enumerate() {
            let s = self.es[i];
            let ns = if s == CREASE { CREASE } else { s - 1.0 };
            if ns > 0.0 && self.ef[i][1] != NONE {
                let m = e0 + i as u32;
                sharp.insert(ek(e[0], m), ns);
                sharp.insert(ek(e[1], m), ns);
            }
        }
        let mut corner = self.corner.clone();
        corner.resize(out.len(), false);
        Mesh::build(out, fstart, fv, &sharp, corner).expect("subdivision of a valid mesh is valid")
    }

    /// Limit position of every vertex (all faces quads; semi-sharp edges decayed, else approximate).
    pub fn limit_points(&self) -> Vec<Vec3> {
        (0..self.v.len() as u32).map(|v| self.limit_point(v)).collect()
    }

    /// Unit limit normal at a smooth interior vertex of an all-quad mesh (Catmull-Clark tangent masks over its
    /// ordered one ring), oriented like the faces. None for crease, corner and open vertices.
    pub fn limit_normal(&self, v: u32) -> Option<Vec3> {
        if self.tag(v) != Tag::Smooth || !self.mask_holds(v) {
            return None;
        }
        let slots = self.vslots(v);
        let n = slots.len();
        if n < 3 || n != self.vedges(v).len() {
            return None;
        }
        // walk round v: in face (.., v, e, d, p ..) the next face is the one across edge (v, p)
        let mut ring_e = Vec::with_capacity(n);
        let mut ring_f = Vec::with_capacity(n);
        let mut s = slots[0];
        for _ in 0..n {
            let f = self.slot_face[s as usize] as usize;
            let c = self.face(f);
            if c.len() != 4 {
                return None;
            }
            let k = (s - self.fstart[f]) as usize;
            ring_e.push(self.v[c[(k + 1) % 4] as usize]);
            ring_f.push(self.v[c[(k + 2) % 4] as usize]);
            let e = self.fe[self.fstart[f] as usize + (k + 3) % 4];
            let g = self.across(f, e);
            if g == NONE {
                return None;
            }
            s = *self.vslots(v).iter().find(|&&t| self.slot_face[t as usize] == g)?;
        }
        if self.slot_face[s as usize] != self.slot_face[slots[0] as usize] {
            return None;
        }
        let nf = n as f64;
        let w = std::f64::consts::TAU / nf;
        let an = 1.0 + w.cos() + (w / 2.0).cos() * (2.0 * (9.0 + w.cos())).sqrt();
        let (mut t1, mut t2) = (Vec3::ZERO, Vec3::ZERO);
        for i in 0..n {
            let (c0, c1) = ((w * i as f64).cos(), (w * (i + 1) as f64).cos());
            let (s0, s1) = ((w * i as f64).sin(), (w * (i + 1) as f64).sin());
            t1 = t1 + ring_e[i] * (an * c0) + ring_f[i] * (c0 + c1);
            t2 = t2 + ring_e[i] * (an * s0) + ring_f[i] * (s0 + s1);
        }
        // the ring runs e0, f0, e1 ... the way the faces turn about v seen from outside; t1 x t2 then points
        // outwards when that turn is counter-clockwise; check against the faces' own orientation
        let nrm = t1.cross(t2).try_normalize()?;
        let p = self.v[v as usize];
        let face_n = (ring_e[0] - p).cross(ring_e[1 % n] - p);
        Some(if nrm.dot(face_n) < 0.0 { nrm * -1.0 } else { nrm })
    }

    /// Whether the published limit mask of `v` holds: the rules round `v` stay the same at every later step, i.e. no
    /// semi-sharp (finite, still positive) edge at `v`, and a smooth point has no sharp edge at all (a single crease
    /// edge ending at a smooth point, a dart, mixes the rules).
    fn mask_holds(&self, v: u32) -> bool {
        let sharp: Vec<f64> = self.vedges(v).iter().map(|&e| self.es[e as usize]).filter(|&s| s > 0.0).collect();
        match self.tag(v) {
            Tag::Corner(_) => true,
            Tag::Crease(_) => sharp.iter().all(|&s| s == CREASE),
            Tag::Smooth => sharp.is_empty(),
        }
    }

    /// The faces round the points of the faces round `v` (enough for `v` to be subdivided correctly any number of
    /// times), as a separate mesh, and the number of `v` in it.
    fn local(&self, v: u32) -> (Mesh, u32) {
        let mut faces: Vec<u32> = Vec::new();
        for &s in self.vslots(v) {
            for &w in self.face(self.slot_face[s as usize] as usize) {
                for &t in self.vslots(w) {
                    let f = self.slot_face[t as usize];
                    if !faces.contains(&f) {
                        faces.push(f);
                    }
                }
            }
        }
        faces.sort_unstable();
        let mut map: HashMap<u32, u32> = HashMap::new();
        let (mut pts, mut corner, mut fstart, mut fv) = (Vec::new(), Vec::new(), vec![0u32], Vec::new());
        for &f in &faces {
            for &x in self.face(f as usize) {
                let n = *map.entry(x).or_insert_with(|| {
                    pts.push(self.v[x as usize]);
                    corner.push(self.corner[x as usize]);
                    pts.len() as u32 - 1
                });
                fv.push(n);
            }
            fstart.push(fv.len() as u32);
        }
        let mut sharp = HashMap::new();
        for &f in &faces {
            for &e in self.face_edges(f as usize) {
                let s = self.es[e as usize];
                let [a, b] = self.edges[e as usize];
                if s > 0.0 && self.ef[e as usize][1] != NONE {
                    sharp.insert(ek(map[&a], map[&b]), s);
                }
            }
        }
        (Mesh::build(pts, fstart, fv, &sharp, corner).expect("a part of a valid mesh is valid"), map[&v])
    }

    pub fn limit_point(&self, v: u32) -> Vec3 {
        if !self.mask_holds(v) {
            // no closed-form mask: subdivide round v until one holds (sharpness decays) or the point has converged
            let (mut m, mut w) = self.local(v);
            for _ in 0..24 {
                m = m.subdivide(); // a point keeps its number in the next level
                let (l, lw) = m.local(w);
                m = l;
                w = lw;
                if m.mask_holds(w) {
                    return m.limit_point(w);
                }
            }
            return m.v[w as usize];
        }
        let p = self.v[v as usize];
        match self.tag(v) {
            Tag::Corner(_) => p,
            Tag::Crease(_) => {
                let (a, b) = self.crease_nbrs(v, false).unwrap();
                (p * 4.0 + self.v[a as usize] + self.v[b as usize]) / 6.0
            }
            Tag::Smooth => {
                let edges = self.vedges(v);
                let n = edges.len() as f64;
                if n == 0.0 {
                    return p;
                }
                let e = edges.iter().fold(Vec3::ZERO, |a, &e| a + self.v[self.other(e, v) as usize]);
                let mut d = Vec3::ZERO;
                for &s in self.vslots(v) {
                    let f = self.slot_face[s as usize] as usize;
                    let c = self.face(f);
                    let k = (s - self.fstart[f]) as usize;
                    d = d + self.v[c[(k + 2) % c.len()] as usize];
                }
                (p * (n * n) + e * 4.0 + d) / (n * (n + 5.0))
            }
        }
    }

    /// The face across edge slot `s` of face `f` (NONE when open).
    fn across(&self, f: usize, e: u32) -> u32 {
        let [a, b] = self.ef[e as usize];
        if a as usize == f {
            b
        } else {
            a
        }
    }

    /// The 4 x 4 one-ring points `g[i][j]` (i along corner 0 -> 1, j along corner 0 -> 3; the quad is
    /// `g[1][1] g[2][1] g[2][2] g[1][2]`) of a regular quad, or None.
    pub fn regular_grid(&self, f: usize) -> Option<[[u32; 4]; 4]> {
        let c = self.face(f);
        if c.len() != 4 {
            return None;
        }
        for &v in c {
            if self.tag(v) != Tag::Smooth || self.vedges(v).len() != 4 || self.vslots(v).len() != 4 {
                return None;
            }
        }
        let mut coord: Vec<(u32, (i32, i32))> = vec![(c[0], (1, 1)), (c[1], (2, 1)), (c[2], (2, 2)), (c[3], (1, 2))];
        let get = |coord: &Vec<(u32, (i32, i32))>, x: u32| coord.iter().find(|p| p.0 == x).map(|p| p.1);
        let mut done = vec![f as u32];
        let mut frontier = vec![f as u32];
        for _ in 0..2 {
            let mut next = Vec::new();
            for &g in &frontier {
                let q = self.face(g as usize);
                let qe = self.face_edges(g as usize);
                if q.len() != 4 {
                    return None;
                }
                for k in 0..4 {
                    let (a, b) = (q[k], q[(k + 1) % 4]);
                    let h = self.across(g as usize, qe[k]);
                    // only the 8 faces round the quad (sharing a corner with it) make its 3 x 3 block; faces further out
                    // may wrap round an extraordinary point outside the block and must not be read as conflicts
                    if h == NONE || done.contains(&h) || !self.face(h as usize).iter().any(|x| c.contains(x)) {
                        continue;
                    }
                    let (Some(ca), Some(cb)) = (get(&coord, a), get(&coord, b)) else { continue };
                    let r = self.face(h as usize);
                    if r.len() != 4 {
                        return None;
                    }
                    let j = r.iter().position(|&x| x == b)?;
                    let (p, qq) = (r[(j + 2) % 4], r[(j + 3) % 4]);
                    let (cc, cd) = (get(&coord, q[(k + 2) % 4])?, get(&coord, q[(k + 3) % 4])?);
                    for (x, cx) in [(p, (2 * ca.0 - cd.0, 2 * ca.1 - cd.1)), (qq, (2 * cb.0 - cc.0, 2 * cb.1 - cc.1))] {
                        match get(&coord, x) {
                            Some(old) if old != cx => return None,
                            Some(_) => {}
                            None => coord.push((x, cx)),
                        }
                    }
                    done.push(h);
                    next.push(h);
                }
            }
            frontier = next;
        }
        let mut g = [[NONE; 4]; 4];
        for &(x, (i, j)) in &coord {
            if (0..4).contains(&i) && (0..4).contains(&j) {
                let slot = &mut g[i as usize][j as usize];
                if *slot != NONE && *slot != x {
                    return None;
                }
                *slot = x;
            }
        }
        if g.iter().flatten().any(|&x| x == NONE) {
            return None;
        }
        for i in 0..4 {
            for j in 0..4 {
                for (di, dj) in [(1, 0), (0, 1)] {
                    if i + di < 4 && j + dj < 4 {
                        let e = self.edge_index(g[i][j], g[i + di][j + dj])?;
                        if self.es[e as usize] > 0.0 {
                            return None;
                        }
                    }
                }
            }
        }
        Some(g)
    }

    /// A crease point whose two crease edges are opposite (no face round it holds both): the crease runs straight through.
    fn crease_straight(&self, v: u32) -> bool {
        self.vslots(v).iter().all(|&sl| {
            let f = self.slot_face[sl as usize] as usize;
            let k = (sl - self.fstart[f]) as usize;
            let n = self.face(f).len();
            let fe = self.face_edges(f);
            // the face's two edges at v: out of v (slot k) and into v (slot k - 1)
            !(self.es[fe[k] as usize] > 0.0 && self.es[fe[(k + n - 1) % n] as usize] > 0.0)
        })
    }

    /// The 16 control points of a quad that is regular for its tags but touches creases or the open boundary (a quad that
    /// [`Mesh::regular_grid`] refuses for that reason only, including one whose 3 x 3 block only has creases on its outer
    /// lines): its 3 x 3 block is walked without crossing sharp edges, and
    /// each row or column of the 4 x 4 grid that lies across a crease is the reflection of the row inside it,
    /// `2 P_edge - P_inner` (corners: reflected twice). With infinite creases the two sides of a crease subdivide
    /// independently, and on each side the crease is a uniform cubic B-spline boundary, so the bicubic of these 16 points is
    /// the limit surface there exactly. Allowed corners: smooth with 4 edges and 4 faces; a crease point (two crease edges)
    /// with 2 faces and 3 edges (open boundary) or 4 and 4 with the crease running straight through it (no face holds
    /// both crease edges: where a crease turns, as at the corner of an L, the crease rule rounds the turn and no
    /// reflection reproduces it); a tagged corner of the open boundary (1 face, 2 edges). A semi-sharp edge on the quad's
    /// own lines refuses it (it stays fitted).
    pub fn phantom_grid(&self, f: usize) -> Option<[[Vec3; 4]; 4]> {
        let c = self.face(f);
        if c.len() != 4 {
            return None;
        }
        for &v in c {
            let (nf, ne) = (self.vslots(v).len(), self.vedges(v).len());
            let ok = match self.tag(v) {
                Tag::Smooth => nf == 4 && ne == 4 && self.mask_holds(v),
                Tag::Crease(s) => s == CREASE && self.mask_holds(v) && ((nf == 2 && ne == 3) || (nf == 4 && ne == 4 && self.crease_straight(v))),
                Tag::Corner(_) => nf == 1 && ne == 2 && self.vedges(v).iter().all(|&e| self.es[e as usize] == CREASE),
            };
            if !ok {
                return None;
            }
        }
        let mut coord: Vec<(u32, (i32, i32))> = vec![(c[0], (1, 1)), (c[1], (2, 1)), (c[2], (2, 2)), (c[3], (1, 2))];
        let get = |coord: &Vec<(u32, (i32, i32))>, x: u32| coord.iter().find(|p| p.0 == x).map(|p| p.1);
        let mut done = vec![f as u32];
        let mut frontier = vec![f as u32];
        for _ in 0..2 {
            let mut next = Vec::new();
            for &g in &frontier {
                let q = self.face(g as usize);
                let qe = self.face_edges(g as usize);
                if q.len() != 4 {
                    return None;
                }
                for k in 0..4 {
                    let (a, b) = (q[k], q[(k + 1) % 4]);
                    // do not cross a sharp (or open) edge: the far side is reflected instead
                    if self.es[qe[k] as usize] > 0.0 {
                        continue;
                    }
                    let h = self.across(g as usize, qe[k]);
                    if h == NONE || done.contains(&h) || !self.face(h as usize).iter().any(|x| c.contains(x)) {
                        continue;
                    }
                    let (Some(ca), Some(cb)) = (get(&coord, a), get(&coord, b)) else { continue };
                    let r = self.face(h as usize);
                    if r.len() != 4 {
                        return None;
                    }
                    let j = r.iter().position(|&x| x == b)?;
                    let (p, qq) = (r[(j + 2) % 4], r[(j + 3) % 4]);
                    let (cc, cd) = (get(&coord, q[(k + 2) % 4])?, get(&coord, q[(k + 3) % 4])?);
                    for (x, cx) in [(p, (2 * ca.0 - cd.0, 2 * ca.1 - cd.1)), (qq, (2 * cb.0 - cc.0, 2 * cb.1 - cc.1))] {
                        match get(&coord, x) {
                            Some(old) if old != cx => return None,
                            Some(_) => {}
                            None => coord.push((x, cx)),
                        }
                    }
                    done.push(h);
                    next.push(h);
                }
            }
            frontier = next;
        }
        let mut g = [[NONE; 4]; 4];
        for &(x, (i, j)) in &coord {
            if (0..4).contains(&i) && (0..4).contains(&j) {
                let slot = &mut g[i as usize][j as usize];
                if *slot != NONE && *slot != x {
                    return None;
                }
                *slot = x;
            }
        }
        // which outer rows / columns are missing: all or nothing, and only across a crease line
        let row_missing = |g: &[[u32; 4]; 4], side: usize| -> Option<bool> {
            let cells: Vec<u32> = (0..4).map(|t| match side { 0 => g[t][0], 1 => g[3][t], 2 => g[t][3], _ => g[0][t] }).collect();
            let inner: Vec<u32> = (1..3).map(|t| match side { 0 => g[t][0], 1 => g[3][t], 2 => g[t][3], _ => g[0][t] }).collect();
            if inner.iter().all(|&x| x == NONE) {
                Some(true)
            } else if cells.iter().all(|&x| x != NONE) || (inner.iter().all(|&x| x != NONE)) {
                Some(false)
            } else {
                None
            }
        };
        let miss: Vec<bool> = (0..4).map(|k| row_missing(&g, k)).collect::<Option<Vec<_>>>()?;
        // every edge of the 4 x 4 grid between two present points: semi-sharp anywhere refuses; a crease on the line next
        // to a missing side (the reflection line), or on the grid's outermost lines (a crease there changes the rules of
        // points outside the quad's own one ring at every later step, not the surface over the quad)
        let line_ok = |i: usize, j: usize, dj: usize, sharp: f64| -> bool {
            if sharp == 0.0 {
                return true;
            }
            if sharp != CREASE {
                return false;
            }
            // the edge (i, j)-(i + di, j + dj) lies on line j (along i) or line i (along j)
            if dj == 0 {
                j == 0 || j == 3 || (j == 1 && miss[0]) || (j == 2 && miss[2])
            } else {
                i == 0 || i == 3 || (i == 1 && miss[3]) || (i == 2 && miss[1])
            }
        };
        for i in 0..4 {
            for j in 0..4 {
                for (di, dj) in [(1, 0), (0, 1)] {
                    if i + di < 4 && j + dj < 4 && g[i][j] != NONE && g[i + di][j + dj] != NONE {
                        let e = self.edge_index(g[i][j], g[i + di][j + dj])?;
                        if !line_ok(i, j, dj, self.es[e as usize]) {
                            return None;
                        }
                    }
                }
            }
        }
        let mut pos = [[Vec3::ZERO; 4]; 4];
        let mut have = [[false; 4]; 4];
        for i in 0..4 {
            for j in 0..4 {
                if g[i][j] != NONE {
                    pos[i][j] = self.v[g[i][j] as usize];
                    have[i][j] = true;
                }
            }
        }
        // rows first (sides 0 and 2: j = 0 and j = 3), then columns (sides 3 and 1: i = 0 and i = 3) over the filled rows
        for i in 0..4 {
            if miss[0] && !have[i][0] && have[i][1] && have[i][2] {
                pos[i][0] = pos[i][1] * 2.0 - pos[i][2];
                have[i][0] = true;
            }
            if miss[2] && !have[i][3] && have[i][2] && have[i][1] {
                pos[i][3] = pos[i][2] * 2.0 - pos[i][1];
                have[i][3] = true;
            }
        }
        for j in 0..4 {
            if miss[3] && !have[0][j] && have[1][j] && have[2][j] {
                pos[0][j] = pos[1][j] * 2.0 - pos[2][j];
                have[0][j] = true;
            }
            if miss[1] && !have[3][j] && have[2][j] && have[1][j] {
                pos[3][j] = pos[2][j] * 2.0 - pos[1][j];
                have[3][j] = true;
            }
        }
        // a corner slot still empty (both its row and column were missing): reflect along the row
        for (i, j, i1, i2) in [(0usize, 0usize, 1usize, 2usize), (3, 0, 2, 1), (0, 3, 1, 2), (3, 3, 2, 1)] {
            if !have[i][j] && have[i1][j] && have[i2][j] {
                pos[i][j] = pos[i1][j] * 2.0 - pos[i2][j];
                have[i][j] = true;
            }
        }
        if have.iter().flatten().all(|&h| h) {
            Some(pos)
        } else {
            None
        }
    }

    /// The faces of `want` plus every face sharing a vertex with one of them, as a separate mesh; returns
    /// it with, for each of its faces, the face it came from.
    fn submesh(&self, want: &[bool]) -> (Mesh, Vec<u32>) {
        let mut keep = want.to_vec();
        for f in 0..self.num_faces() {
            if want[f] {
                for &v in self.face(f) {
                    for &s in self.vslots(v) {
                        keep[self.slot_face[s as usize] as usize] = true;
                    }
                }
            }
        }
        let mut map = vec![NONE; self.v.len()];
        let mut v = Vec::new();
        let mut corner = Vec::new();
        let mut fstart = vec![0u32];
        let mut fv = Vec::new();
        let mut from = Vec::new();
        for f in 0..self.num_faces() {
            if !keep[f] {
                continue;
            }
            for &x in self.face(f) {
                if map[x as usize] == NONE {
                    map[x as usize] = v.len() as u32;
                    v.push(self.v[x as usize]);
                    corner.push(self.corner[x as usize]);
                }
                fv.push(map[x as usize]);
            }
            fstart.push(fv.len() as u32);
            from.push(f as u32);
        }
        let mut sharp = HashMap::new();
        for (i, e) in self.edges.iter().enumerate() {
            let s = self.es[i];
            if s > 0.0 && self.ef[i][1] != NONE {
                let (a, b) = (map[e[0] as usize], map[e[1] as usize]);
                if a != NONE && b != NONE {
                    sharp.insert(ek(a, b), s);
                }
            }
        }
        // an open edge of the source stays open in the submesh; edges cut by the submesh boundary become open too
        // (their faces lie outside the faces of `want`'s one ring and are never sampled)
        (Mesh::build(v, fstart, fv, &sharp, corner).expect("a submesh of a valid mesh is valid"), from)
    }
}

/// A bicubic Bezier patch, `p[i][j]` with i along u (corner 0 -> 1) and j along v (corner 0 -> 3).
pub type Bezier = [[Vec3; 4]; 4];

/// Options of [`to_patches`].
#[derive(Debug, Clone, Copy)]
pub struct Options {
    /// Catmull-Clark steps before the patches are made (1 or more: the patches are the quads of that level).
    pub level: u32,
    /// Fit samples per patch side = 2^fit_depth + 1 (2: 5 x 5). The check grid is one level finer.
    pub fit_depth: u32,
    /// Above 0 ("tangent" fit): edge curves end in the limit tangent plane at smooth points, and the inner points
    /// also fit the limit surface's cross-boundary tangent with this weight. Smaller normal jumps, slightly larger
    /// deviation. 0 ("closest" fit): positions only.
    pub tangent_weight: f64,
    /// With the tangent fit: hold the edge curves' end tangents in the limit tangent plane at smooth points.
    pub edge_planes: bool,
}

impl Default for Options {
    fn default() -> Self {
        Options { level: 1, fit_depth: 2, tangent_weight: 1.0, edge_planes: true }
    }
}

#[derive(Debug, Clone)]
pub struct Patches {
    /// the quad mesh at `level` (one patch per face)
    pub mesh: Mesh,
    pub patches: Vec<Bezier>,
    /// true where the patch is the exact limit surface
    pub exact: Vec<bool>,
    /// the shared cubic of each edge of `mesh`, oriented lo -> hi
    pub edge_curves: Vec<[Vec3; 4]>,
    /// limit position of each vertex of `mesh` (the patch corners)
    pub corners: Vec<Vec3>,
    /// largest measured |patch(u,v) - limit(u,v)| over the approximated patches (0 when all are exact)
    pub max_deviation: f64,
    /// the approximated patch with that deviation
    pub worst_patch: Option<usize>,
    /// largest angle between the normals of two patches along an edge with sharpness 0, in degrees
    pub max_normal_jump_deg: f64,
    /// any semi-sharp edge still above 0 at `level` (its patches are approximated)
    pub sharpness_left: bool,
    /// measured deviation of each patch (0 where exact)
    pub dev: Vec<f64>,
    /// the part of that deviation along the patch normal, per patch (see [`Leaves::max_normal_deviation`])
    pub dev_n: Vec<f64>,
}

const BS2BZ: [[f64; 4]; 4] = [[1.0 / 6.0, 4.0 / 6.0, 1.0 / 6.0, 0.0], [0.0, 4.0 / 6.0, 2.0 / 6.0, 0.0], [0.0, 2.0 / 6.0, 4.0 / 6.0, 0.0], [0.0, 1.0 / 6.0, 4.0 / 6.0, 1.0 / 6.0]];

pub fn bern(t: f64) -> [f64; 4] {
    let s = 1.0 - t;
    [s * s * s, 3.0 * s * s * t, 3.0 * s * t * t, t * t * t]
}
pub fn dbern(t: f64) -> [f64; 4] {
    let s = 1.0 - t;
    [-3.0 * s * s, 3.0 * s * s - 6.0 * s * t, 6.0 * s * t - 3.0 * t * t, 3.0 * t * t]
}

pub fn eval(p: &Bezier, u: f64, v: f64) -> Vec3 {
    let (bu, bv) = (bern(u), bern(v));
    let mut s = Vec3::ZERO;
    for i in 0..4 {
        for j in 0..4 {
            s = s + p[i][j] * (bu[i] * bv[j]);
        }
    }
    s
}

pub fn normal(p: &Bezier, u: f64, v: f64) -> Vec3 {
    let (bu, bv, du, dv) = (bern(u), bern(v), dbern(u), dbern(v));
    let (mut su, mut sv) = (Vec3::ZERO, Vec3::ZERO);
    for i in 0..4 {
        for j in 0..4 {
            su = su + p[i][j] * (du[i] * bv[j]);
            sv = sv + p[i][j] * (bu[i] * dv[j]);
        }
    }
    su.cross(sv)
}

/// Edge `k` of a patch as a cubic from its corner k to corner k + 1.
pub fn patch_edge(p: &Bezier, k: usize) -> [Vec3; 4] {
    match k {
        0 => [p[0][0], p[1][0], p[2][0], p[3][0]],
        1 => [p[3][0], p[3][1], p[3][2], p[3][3]],
        2 => [p[3][3], p[2][3], p[1][3], p[0][3]],
        _ => [p[0][3], p[0][2], p[0][1], p[0][0]],
    }
}
fn set_edge(p: &mut Bezier, k: usize, c: [Vec3; 4]) {
    for (t, x) in c.into_iter().enumerate() {
        match k {
            0 => p[t][0] = x,
            1 => p[3][t] = x,
            2 => p[3 - t][3] = x,
            _ => p[0][3 - t] = x,
        }
    }
}
fn rev(c: [Vec3; 4]) -> [Vec3; 4] {
    [c[3], c[2], c[1], c[0]]
}

/// Least-squares cubic through fixed ends `p0`, `p3` to samples at uniform parameters.
fn fit_curve(s: &[Vec3], p0: Vec3, p3: Vec3) -> [Vec3; 4] {
    let n = s.len() - 1;
    let (mut a11, mut a12, mut a22) = (0.0, 0.0, 0.0);
    let (mut r1, mut r2) = (Vec3::ZERO, Vec3::ZERO);
    for (i, &q) in s.iter().enumerate() {
        let b = bern(i as f64 / n as f64);
        let r = q - p0 * b[0] - p3 * b[3];
        a11 += b[1] * b[1];
        a12 += b[1] * b[2];
        a22 += b[2] * b[2];
        r1 = r1 + r * b[1];
        r2 = r2 + r * b[2];
    }
    let det = a11 * a22 - a12 * a12;
    let x1 = (r1 * a22 - r2 * a12) / det;
    let x2 = (r2 * a11 - r1 * a12) / det;
    [p0, x1, x2, p3]
}

/// [`fit_curve`] with the inner point next to an end held in the plane through that end normal to `na` / `nb`
/// (least squares under those constraints, by alternating exact minimisations of the two points).
fn fit_curve_in_planes(s: &[Vec3], p0: Vec3, p3: Vec3, na: Option<Vec3>, nb: Option<Vec3>) -> [Vec3; 4] {
    let mut c = fit_curve(s, p0, p3);
    if na.is_none() && nb.is_none() {
        return c;
    }
    let n = s.len() - 1;
    let bs: Vec<[f64; 4]> = (0..=n).map(|i| bern(i as f64 / n as f64)).collect();
    for it in 0..40 {
        let before = (c[1], c[2]);
        for k in [1usize, 2] {
            let (mut num, mut den) = (Vec3::ZERO, 0.0);
            for (i, &q) in s.iter().enumerate() {
                let b = bs[i];
                let other = 3 - k;
                let r = q - p0 * b[0] - p3 * b[3] - c[other] * b[other];
                num = num + r * b[k];
                den += b[k] * b[k];
            }
            let mut x = num / den;
            if k == 1 {
                if let Some(nn) = na {
                    x = p0 + (x - p0).reject(nn);
                }
            } else if let Some(nn) = nb {
                x = p3 + (x - p3).reject(nn);
            }
            c[k] = x;
        }
        if it > 0 && c[1].dist(before.0) + c[2].dist(before.1) < 1e-13 * (1.0 + p0.dist(p3)) {
            break;
        }
    }
    c
}

/// Solve the 4 x 4 normal equations (symmetric positive definite) for three right-hand sides.
fn solve4(a: [[f64; 4]; 4], b: [Vec3; 4]) -> [Vec3; 4] {
    let mut m = a;
    let mut r = b;
    for c in 0..4 {
        let piv = (c..4).max_by(|&x, &y| m[x][c].abs().total_cmp(&m[y][c].abs())).unwrap();
        m.swap(c, piv);
        r.swap(c, piv);
        for k in c + 1..4 {
            let f = m[k][c] / m[c][c];
            for j in c..4 {
                m[k][j] -= f * m[c][j];
            }
            r[k] = r[k] - r[c] * f;
        }
    }
    let mut x = [Vec3::ZERO; 4];
    for c in (0..4).rev() {
        let mut s = r[c];
        for j in c + 1..4 {
            s = s - x[j] * m[c][j];
        }
        x[c] = s / m[c][c];
    }
    x
}

/// Limit samples over the given faces of `base`: `(2^depth + 1)^2` points per face, `[i * (n + 1) + j]` at
/// (u, v) = (i / n, j / n). Faces are refined inside their one ring only (see [`Mesh::submesh`]).
fn sample(base: &Mesh, faces: &[usize], depth: u32) -> Vec<Vec<Vec3>> {
    let n = 1usize << depth;
    let mut grids = vec![vec![Vec3::ZERO; (n + 1) * (n + 1)]; faces.len()];
    // tracked faces: (face in current mesh, grid index, corner uv in grid units)
    let mut track: Vec<(u32, u32, [(usize, usize); 4])> = faces.iter().enumerate().map(|(g, &f)| (f as u32, g as u32, [(0, 0), (n, 0), (n, n), (0, n)])).collect();
    let mut cur = base.clone();
    for _ in 0..depth {
        let mut want = vec![false; cur.num_faces()];
        for t in &track {
            want[t.0 as usize] = true;
        }
        let (sub, from) = cur.submesh(&want);
        let mut pos = vec![NONE; cur.num_faces()];
        for (i, &f) in from.iter().enumerate() {
            pos[f as usize] = i as u32;
        }
        let fine = sub.subdivide();
        let mut next = Vec::with_capacity(track.len() * 4);
        for (f, g, uv) in track {
            let sf = pos[f as usize] as usize;
            let s0 = sub.fstart[sf];
            let ctr = ((uv[0].0 + uv[2].0) / 2, (uv[0].1 + uv[2].1) / 2);
            for k in 0..4 {
                let (c, nx, pv) = (uv[k], uv[(k + 1) % 4], uv[(k + 3) % 4]);
                let child = [c, ((c.0 + nx.0) / 2, (c.1 + nx.1) / 2), ctr, ((c.0 + pv.0) / 2, (c.1 + pv.1) / 2)];
                next.push((s0 + k as u32, g, child));
            }
        }
        track = next;
        cur = fine;
    }
    for (f, g, uv) in track {
        let c = cur.face(f as usize);
        for k in 0..4 {
            grids[g as usize][uv[k].0 * (n + 1) + uv[k].1] = cur.limit_point(c[k]);
        }
    }
    grids
}

/// Convert a cage to bicubic patches (see the module docs).
pub fn to_patches(cage: &Cage, opt: Options) -> Result<Patches, String> {
    if opt.level < 1 {
        return Err("level must be 1 or more".into());
    }
    if cage.f.is_empty() {
        return Err("the cage has no faces".into());
    }
    let mut m = Mesh::from_cage(cage)?;
    for _ in 0..opt.level {
        m = m.subdivide();
    }
    let all: Vec<usize> = (0..m.num_faces()).collect();
    let l = level_patches(&m, &all, opt);
    let max_normal_jump_deg = normal_jump(&m, &l.patches, &l.exact, &all);
    let (mut max_dev, mut worst) = (0.0f64, None);
    for (f, &d) in l.dev.iter().enumerate() {
        if d > max_dev {
            max_dev = d;
            worst = Some(f);
        }
    }
    let sharpness_left = m.es.iter().any(|&s| s > 0.0 && s != CREASE);
    let edge_curves: Vec<[Vec3; 4]> = l.ecurve.into_iter().map(|c| c.expect("every edge has a curve")).collect();
    Ok(Patches { mesh: m, patches: l.patches, exact: l.exact, edge_curves, corners: l.corners, max_deviation: max_dev, worst_patch: worst, max_normal_jump_deg, sharpness_left, dev: l.dev, dev_n: l.dev_n })
}

/// Patches of one level for the faces `want` of `m` (others are left zero): exact where regular, fitted elsewhere.
struct Level {
    patches: Vec<Bezier>,
    exact: Vec<bool>,
    /// measured deviation per face (0 for exact and unwanted faces)
    dev: Vec<f64>,
    /// its component along the patch normal
    dev_n: Vec<f64>,
    ecurve: Vec<Option<[Vec3; 4]>>,
    corners: Vec<Vec3>,
}

fn level_patches(m: &Mesh, want: &[usize], opt: Options) -> Level {
    let nq = m.num_faces();
    let corners = m.limit_points();
    let mut patches = vec![[[Vec3::ZERO; 4]; 4]; nq];
    let mut exact = vec![false; nq];
    let mut dev = vec![0.0f64; nq];
    let mut dev_n = vec![0.0f64; nq];
    let mut ecurve: Vec<Option<[Vec3; 4]>> = vec![None; m.edges.len()];
    for &f in want {
        // a regular quad, or one regular for its tags next to creases or the open boundary (reflected control points)
        let grid = m.regular_grid(f).map(|g| g.map(|r| r.map(|x| m.v[x as usize]))).or_else(|| m.phantom_grid(f));
        if let Some(g) = grid {
            let mut p = [[Vec3::ZERO; 4]; 4];
            for a in 0..4 {
                for b in 0..4 {
                    let mut s = Vec3::ZERO;
                    for i in 0..4 {
                        for j in 0..4 {
                            let w = BS2BZ[a][i] * BS2BZ[b][j];
                            if w != 0.0 {
                                s = s + g[i][j] * w;
                            }
                        }
                    }
                    p[a][b] = s;
                }
            }
            // the exact corners are the limit points: use the very same numbers so shared vertices agree
            let q = m.face(f);
            p[0][0] = corners[q[0] as usize];
            p[3][0] = corners[q[1] as usize];
            p[3][3] = corners[q[2] as usize];
            p[0][3] = corners[q[3] as usize];
            patches[f] = p;
            exact[f] = true;
            let c = m.face(f);
            for k in 0..4 {
                let e = m.fe[m.fstart[f] as usize + k] as usize;
                if ecurve[e].is_none() {
                    let cv = patch_edge(&p, k);
                    ecurve[e] = Some(if c[k] < c[(k + 1) % 4] { cv } else { rev(cv) });
                }
            }
        }
    }
    // shared edges of two exact patches: the second patch takes the first one's edge (equal up to rounding)
    for &f in want {
        if exact[f] {
            let c = m.face(f).to_vec();
            for k in 0..4 {
                let e = m.fe[m.fstart[f] as usize + k] as usize;
                let cv = ecurve[e].unwrap();
                set_edge(&mut patches[f], k, if c[k] < c[(k + 1) % 4] { cv } else { rev(cv) });
            }
        }
    }
    let approx: Vec<usize> = want.iter().copied().filter(|&f| !exact[f]).collect();
    let mut normals: Vec<Option<Vec3>> = vec![None; m.v.len()];
    for &f in &approx {
        for &v in m.face(f) {
            if normals[v as usize].is_none() {
                normals[v as usize] = m.limit_normal(v);
            }
        }
    }
    let depth = opt.fit_depth.max(1) + 1;
    let n = 1usize << depth;
    let grids = if approx.is_empty() { vec![] } else { sample(m, &approx, depth) };
    let at = |g: &Vec<Vec3>, i: usize, j: usize| g[i * (n + 1) + j];
    let stride = 2; // fit on the even samples, check on all
    let nf = n / stride;
    for (gi, &f) in approx.iter().enumerate() {
        let g = &grids[gi];
        let c = m.face(f).to_vec();
        let mut p = [[Vec3::ZERO; 4]; 4];
        for k in 0..4 {
            let e = m.fe[m.fstart[f] as usize + k] as usize;
            let (a, b) = (c[k], c[(k + 1) % 4]);
            if ecurve[e].is_none() {
                let s: Vec<Vec3> = (0..=nf)
                    .map(|t| {
                        let t = t * stride;
                        match k {
                            0 => at(g, t, 0),
                            1 => at(g, n, t),
                            2 => at(g, n - t, n),
                            _ => at(g, 0, n - t),
                        }
                    })
                    .collect();
                // with the tangent fit, end tangents lie in the limit tangent plane at smooth ends: every curve at an
                // extraordinary point then shares its tangent plane (the patches meet there with one normal)
                let (na, nb) = if opt.tangent_weight > 0.0 && opt.edge_planes { (normals[a as usize], normals[b as usize]) } else { (None, None) };
                let cv = fit_curve_in_planes(&s, corners[a as usize], corners[b as usize], na, nb);
                ecurve[e] = Some(if a < b { cv } else { rev(cv) });
            }
            let cv = ecurve[e].unwrap();
            set_edge(&mut p, k, if a < b { cv } else { rev(cv) });
        }
        // inner points: least squares on the inner fit samples, boundary fixed
        let mut ata = [[0.0; 4]; 4];
        let mut atb = [Vec3::ZERO; 4];
        let idx = [(1, 1), (1, 2), (2, 1), (2, 2)];
        for i in 1..nf {
            for j in 1..nf {
                let (bu, bv) = (bern(i as f64 / nf as f64), bern(j as f64 / nf as f64));
                let mut r = at(g, i * stride, j * stride);
                for a in 0..4 {
                    for b in 0..4 {
                        if a == 0 || a == 3 || b == 0 || b == 3 {
                            r = r - p[a][b] * (bu[a] * bv[b]);
                        }
                    }
                }
                let w: Vec<f64> = idx.iter().map(|&(a, b)| bu[a] * bv[b]).collect();
                for x in 0..4 {
                    for y in 0..4 {
                        ata[x][y] += w[x] * w[y];
                    }
                    atb[x] = atb[x] + r * w[x];
                }
            }
        }
        // cross-boundary tangents: along each smooth edge, the patch's derivative across the edge should match the limit
        // surface's (estimated from the samples by a one-sided second-order difference on the fine grid); both neighbours
        // aim at the same tangent plane, which keeps the normal jump across the edge small
        let h = 1.0 / n as f64;
        for k in 0..4 {
            let e = m.fe[m.fstart[f] as usize + k] as usize;
            if m.es[e] > 0.0 || opt.tangent_weight <= 0.0 {
                continue;
            }
            for t in 1..n {
                let s = t as f64 / n as f64;
                // (sample on the edge, one in, two in) and the derivative coefficients of the 16 points
                let (q0, q1, q2, coef): (Vec3, Vec3, Vec3, [[f64; 4]; 4]) = {
                    let (b, d0, d1) = (bern(s), dbern(0.0), dbern(1.0));
                    let mut c = [[0.0; 4]; 4];
                    for a in 0..4 {
                        for bb in 0..4 {
                            c[a][bb] = match k {
                                0 => b[a] * d0[bb],
                                1 => d1[a] * b[bb],
                                2 => b[a] * d1[bb],
                                _ => d0[a] * b[bb],
                            };
                        }
                    }
                    match k {
                        0 => (at(g, t, 0), at(g, t, 1), at(g, t, 2), c),
                        1 => (at(g, n, t), at(g, n - 1, t), at(g, n - 2, t), c),
                        2 => (at(g, t, n), at(g, t, n - 1), at(g, t, n - 2), c),
                        _ => (at(g, 0, t), at(g, 1, t), at(g, 2, t), c),
                    }
                };
                // derivative pointing into the patch (k 0, 3) or out of it (k 1, 2) in parameter units
                let inward = (q0 * -3.0 + q1 * 4.0 - q2) / (2.0 * h);
                let target = if k == 1 || k == 2 { inward * -1.0 } else { inward };
                // rows scaled by h * weight: a residual in length units like the position rows
                let wt = h * opt.tangent_weight;
                let mut r = target;
                for a in 0..4 {
                    for bb in 0..4 {
                        if a == 0 || a == 3 || bb == 0 || bb == 3 {
                            r = r - p[a][bb] * coef[a][bb];
                        }
                    }
                }
                let w: Vec<f64> = idx.iter().map(|&(a, bb)| coef[a][bb] * wt).collect();
                let r = r * wt;
                for x in 0..4 {
                    for y in 0..4 {
                        ata[x][y] += w[x] * w[y];
                    }
                    atb[x] = atb[x] + r * w[x];
                }
            }
        }
        let x = solve4(ata, atb);
        for (k, &(a, b)) in idx.iter().enumerate() {
            p[a][b] = x[k];
        }
        patches[f] = p;
    }
    // deviation on the full (finer) grid
    for (gi, &f) in approx.iter().enumerate() {
        let g = &grids[gi];
        for i in 0..=n {
            for j in 0..=n {
                let (u, v) = (i as f64 / n as f64, j as f64 / n as f64);
                let diff = eval(&patches[f], u, v) - at(g, i, j);
                let d = diff.len();
                dev[f] = dev[f].max(d);
                // along the normal; where the patch normal vanishes, the whole distance (never less)
                let dn = normal(&patches[f], u, v).try_normalize().map_or(d, |nn| diff.dot(nn).abs());
                dev_n[f] = dev_n[f].max(dn);
            }
        }
    }
    Level { patches, exact, dev, dev_n, ecurve, corners }
}

/// One face of a conversion with refinement round extraordinary points: a patch on the cell of base face `base` whose
/// corner k lies at `uv[k]` (in units of 1/`res` of the base face's own parameters).
#[derive(Debug, Clone)]
pub struct Leaf {
    pub bez: Bezier,
    pub exact: bool,
    pub base: u32,
    pub uv: [(u32, u32); 4],
    /// measured deviation (0 where exact)
    pub dev: f64,
    /// its component along the patch normal (0 where exact)
    pub dev_n: f64,
}

#[derive(Debug, Clone)]
pub struct Leaves {
    /// the quad mesh at `level` (the base faces)
    pub base: Mesh,
    /// cells per base face side (2^refine)
    pub res: u32,
    pub leaves: Vec<Leaf>,
    pub max_deviation: f64,
    /// Largest deviation along the patch normal: at each check point the component of patch(u,v) - limit(u,v) along
    /// the patch normal there. `max_deviation` also counts the sideways slide of the parametrisation, which does not
    /// change the shape; this is a first-order estimate of the closest-point (shape) error, not a proven bound.
    pub max_normal_deviation: f64,
    pub worst_leaf: Option<usize>,
    pub max_normal_jump_deg: f64,
    pub sharpness_left: bool,
}

/// An approximated face whose only irregularity is an extraordinary point: its corners are smooth points where the
/// limit masks hold, and no face round its corners has a sharp edge. Refining it leaves exact faces round a smaller
/// approximated region.
fn ev_only(m: &Mesh, f: usize) -> bool {
    for &v in m.face(f) {
        if m.tag(v) != Tag::Smooth || !m.mask_holds(v) {
            return false;
        }
        for &sl in m.vslots(v) {
            if m.face_edges(m.slot_face[sl as usize] as usize).iter().any(|&e| m.es[e as usize] > 0.0) {
                return false;
            }
        }
    }
    true
}

/// [`to_patches`], then `refine` more steps inside the approximated faces round extraordinary points (only there):
/// each step makes three of the four quads of such a face exact and halves the approximated region. The leaves
/// tile every base face; a coarse leaf meets finer ones along part of an edge (exact faces on both sides).
pub fn to_leaves(cage: &Cage, opt: Options, refine: u32) -> Result<Leaves, String> {
    let p = to_patches(cage, opt)?;
    let m = &p.mesh;
    let nq = m.num_faces();
    let res = 1u32 << refine;
    let mut r: Vec<bool> = (0..nq).map(|f| refine > 0 && !p.exact[f] && ev_only(m, f)).collect();
    // a refined face may only border exact or refined faces (a fitted coarse edge cannot be matched by finer faces)
    loop {
        let mut changed = false;
        for f in 0..nq {
            if r[f] {
                for &e in m.face_edges(f) {
                    let g = m.across(f, e);
                    if g != NONE && !p.exact[g as usize] && !r[g as usize] {
                        r[f] = false;
                        changed = true;
                        break;
                    }
                }
            }
        }
        if !changed {
            break;
        }
    }
    let full = [(0, 0), (res, 0), (res, res), (0, res)];
    let mut leaves = Vec::new();
    let keep: Vec<usize> = (0..nq).filter(|&f| !r[f]).collect();
    for &f in &keep {
        leaves.push(Leaf { bez: p.patches[f], exact: p.exact[f], base: f as u32, uv: full, dev: p.dev[f], dev_n: p.dev_n[f] });
    }
    let mut jump = normal_jump(m, &p.patches, &p.exact, &keep);
    let mut track: Vec<(u32, u32, [(u32, u32); 4])> = (0..nq).filter(|&f| r[f]).map(|f| (f as u32, f as u32, full)).collect();
    let mut cur = m.clone();
    for step in 0..refine {
        if track.is_empty() {
            break;
        }
        let mut want = vec![false; cur.num_faces()];
        for t in &track {
            want[t.0 as usize] = true;
        }
        let (sub, from) = cur.submesh(&want);
        let mut pos = vec![NONE; cur.num_faces()];
        for (i, &f) in from.iter().enumerate() {
            pos[f as usize] = i as u32;
        }
        let fine = sub.subdivide();
        let mut kids = Vec::with_capacity(track.len() * 4);
        for (f, base, uv) in track {
            let s0 = sub.fstart[pos[f as usize] as usize];
            let ctr = ((uv[0].0 + uv[2].0) / 2, (uv[0].1 + uv[2].1) / 2);
            for k in 0..4 {
                let (c, nx, pv) = (uv[k], uv[(k + 1) % 4], uv[(k + 3) % 4]);
                kids.push((s0 + k as u32, base, [c, ((c.0 + nx.0) / 2, (c.1 + nx.1) / 2), ctr, ((c.0 + pv.0) / 2, (c.1 + pv.1) / 2)]));
            }
        }
        cur = fine;
        let faces: Vec<usize> = kids.iter().map(|k| k.0 as usize).collect();
        let l = level_patches(&cur, &faces, opt);
        let last = step + 1 == refine;
        track = Vec::new();
        for (c, base, uv) in kids {
            let ci = c as usize;
            if l.exact[ci] || last {
                leaves.push(Leaf { bez: l.patches[ci], exact: l.exact[ci], base, uv, dev: l.dev[ci], dev_n: l.dev_n[ci] });
            } else {
                track.push((c, base, uv));
            }
        }
        if last {
            jump = jump.max(normal_jump(&cur, &l.patches, &l.exact, &faces));
        }
    }
    let (mut max_dev, mut worst) = (0.0f64, None);
    for (i, lf) in leaves.iter().enumerate() {
        if lf.dev > max_dev {
            max_dev = lf.dev;
            worst = Some(i);
        }
    }
    let max_dev_n = leaves.iter().map(|lf| lf.dev_n).fold(0.0f64, f64::max);
    Ok(Leaves { base: p.mesh.clone(), res, leaves, max_deviation: max_dev, max_normal_deviation: max_dev_n, worst_leaf: worst, max_normal_jump_deg: jump, sharpness_left: p.sharpness_left })
}

/// The part of a cubic between parameters `s0` < `s1`, as a cubic on [0, 1].
pub fn sub_cubic(c: [Vec3; 4], s0: f64, s1: f64) -> [Vec3; 4] {
    let split = |c: [Vec3; 4], t: f64| -> ([Vec3; 4], [Vec3; 4]) {
        let l = |a: Vec3, b: Vec3| a + (b - a) * t;
        let (a1, b1, c1) = (l(c[0], c[1]), l(c[1], c[2]), l(c[2], c[3]));
        let (a2, b2) = (l(a1, b1), l(b1, c1));
        let m = l(a2, b2);
        ([c[0], a1, a2, m], [m, b2, c1, c[3]])
    };
    if s0 <= 0.0 && s1 >= 1.0 {
        return c;
    }
    let left = if s1 < 1.0 { split(c, s1).0 } else { c };
    if s0 <= 0.0 {
        left
    } else {
        split(left, s0 / s1).1
    }
}

/// Largest normal angle (degrees) across smooth edges that touch an approximated patch (exact-exact edges are
/// C2 by construction), sampled at 5 points per edge.
fn normal_jump(m: &Mesh, p: &[Bezier], exact: &[bool], want: &[usize]) -> f64 {
    let mut have = vec![false; m.num_faces()];
    for &f in want {
        have[f] = true;
    }
    let uv = |k: usize, s: f64| match k {
        0 => (s, 0.0),
        1 => (1.0, s),
        2 => (1.0 - s, 1.0),
        _ => (0.0, 1.0 - s),
    };
    let slot_k = |f: u32, e: u32| -> usize { (0..4).find(|&k| m.fe[m.fstart[f as usize] as usize + k] == e).unwrap() };
    let mut worst = 0.0f64;
    for (e, f) in m.ef.iter().enumerate() {
        if f[1] == NONE || m.es[e] > 0.0 || (exact[f[0] as usize] && exact[f[1] as usize]) || !have[f[0] as usize] || !have[f[1] as usize] {
            continue;
        }
        let (k1, k2) = (slot_k(f[0], e as u32), slot_k(f[1], e as u32));
        for s in [0.05, 0.25, 0.5, 0.75, 0.95] {
            let (u1, v1) = uv(k1, s);
            let (u2, v2) = uv(k2, 1.0 - s);
            let (n1, n2) = (normal(&p[f[0] as usize], u1, v1), normal(&p[f[1] as usize], u2, v2));
            if let (Some(a), Some(b)) = (n1.try_normalize(), n2.try_normalize()) {
                worst = worst.max(a.dot(b).clamp(-1.0, 1.0).acos().to_degrees());
            }
        }
    }
    worst
}

/// Signed volume enclosed by closed patches (divergence theorem, 8 x 8 Gauss points per patch).
pub fn volume(p: &[Bezier]) -> f64 {
    const X: [f64; 4] = [0.1834346424956498, 0.525_532_409_916_329, 0.7966664774136267, 0.9602898564975363];
    const W: [f64; 4] = [0.362_683_783_378_362, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];
    let mut gx = [0.0; 8];
    let mut gw = [0.0; 8];
    for i in 0..4 {
        gx[2 * i] = (1.0 - X[i]) / 2.0;
        gx[2 * i + 1] = (1.0 + X[i]) / 2.0;
        gw[2 * i] = W[i] / 2.0;
        gw[2 * i + 1] = W[i] / 2.0;
    }
    let mut vol = 0.0;
    for q in p {
        for a in 0..8 {
            for b in 0..8 {
                vol += gw[a] * gw[b] * eval(q, gx[a], gx[b]).dot(normal(q, gx[a], gx[b]));
            }
        }
    }
    vol / 3.0
}

/// A triangle mesh of the limit surface for display: `display` more steps after `mesh`, limit positions,
/// and per-vertex normals from the limit surface (faces averaged). Returns (positions, normals, triangles).
pub fn limit_mesh(m: &Mesh, steps: u32) -> (Vec<Vec3>, Vec<Vec3>, Vec<[u32; 3]>) {
    let mut cur = m.clone();
    for _ in 0..steps {
        cur = cur.subdivide();
    }
    let pos = cur.limit_points();
    let mut nrm = vec![Vec3::ZERO; pos.len()];
    let mut tris = Vec::with_capacity(cur.num_faces() * 2);
    for f in 0..cur.num_faces() {
        let c = cur.face(f);
        for k in 1..c.len() - 1 {
            let t = [c[0], c[k], c[k + 1]];
            let n = (pos[t[1] as usize] - pos[t[0] as usize]).cross(pos[t[2] as usize] - pos[t[0] as usize]);
            for &x in &t {
                nrm[x as usize] = nrm[x as usize] + n;
            }
            tris.push(t);
        }
    }
    let nrm = nrm.into_iter().map(|n| n.try_normalize().unwrap_or(Vec3::Z)).collect();
    (pos, nrm, tris)
}

/// Polyhedral volume of the limit points of `steps` further levels, extrapolated (Richardson, the error falls
/// like h^2): an estimate of the volume the limit surface encloses, for checking conversions.
pub fn limit_volume_estimate(m: &Mesh, steps: u32) -> f64 {
    let poly = |mm: &Mesh| -> f64 {
        let p = mm.limit_points();
        let mut v = 0.0;
        for f in 0..mm.num_faces() {
            let c = mm.face(f);
            for k in 1..c.len() - 1 {
                v += p[c[0] as usize].dot(p[c[k] as usize].cross(p[c[k + 1] as usize])) / 6.0;
            }
        }
        v
    };
    let mut cur = m.clone();
    for _ in 0..steps.saturating_sub(1) {
        cur = cur.subdivide();
    }
    let v0 = poly(&cur);
    let v1 = poly(&cur.subdivide());
    v1 + (v1 - v0) / 3.0
}

/// A cage made whole by [`mirror_cage`].
#[derive(Debug, Clone)]
pub struct Mirrored {
    pub cage: Cage,
    /// faces `0..half_faces` are the given half; the rest are their mirror images, in the same order
    pub half_faces: usize,
    /// the points on the plane (snapped onto it, shared by both halves)
    pub seam: Vec<u32>,
}

/// Make a symmetric cage whole: `half` holds one side of the plane through `origin` with normal `normal`. Points
/// within `tol` of the plane are seam points: they are moved onto the plane and shared by both halves. Every other
/// point gets a mirror image (numbered `half.v.len()` onwards, in order, seam points skipped); every face a mirror
/// face with its corners reversed (so both halves face the same side of the surface); creases and corners are
/// mirrored too (a crease along the seam, or a corner on it, is kept once).
///
/// Refused, naming the points: a half that has points on both sides of the plane; a seam point that is not on an open
/// edge of the half (it would end up inside a closed sheet twice); a seam point whose open edges all leave the plane
/// (the half touches the plane at that point only: mirrored, the two halves would meet at one point); an edge between
/// two seam points with two faces in the half; a face lying in the plane.
pub fn mirror_cage(half: &Cage, origin: Vec3, normal: Vec3, tol: f64) -> Result<Mirrored, String> {
    let n = normal.try_normalize().ok_or("the symmetry plane has no normal")?;
    if !(tol >= 0.0 && tol.is_finite()) {
        return Err(format!("symmetry tolerance {tol} (0 or more needed)"));
    }
    let nv = half.v.len();
    let d: Vec<f64> = half.v.iter().map(|&p| (p - origin).dot(n)).collect();
    let seam: Vec<bool> = d.iter().map(|x| x.abs() <= tol).collect();
    let list = |v: &[u32]| -> String {
        let s: Vec<String> = v.iter().take(12).map(|x| x.to_string()).collect();
        if v.len() > 12 {
            format!("{} and {} more", s.join(", "), v.len() - 12)
        } else {
            s.join(", ")
        }
    };
    let pos: Vec<u32> = (0..nv as u32).filter(|&i| d[i as usize] > tol).collect();
    let neg: Vec<u32> = (0..nv as u32).filter(|&i| d[i as usize] < -tol).collect();
    if !pos.is_empty() && !neg.is_empty() {
        let few = if pos.len() <= neg.len() { &pos } else { &neg };
        return Err(format!("the half cage crosses the symmetry plane: points {} lie on the other side of it", list(few)));
    }
    // faces per edge of the half (checked as a mesh first: bad point numbers, faces running the same way)
    Mesh::from_cage(half)?;
    let mut count: HashMap<(u32, u32), u32> = HashMap::new();
    for f in &half.f {
        for k in 0..f.len() {
            *count.entry(ek(f[k], f[(k + 1) % f.len()])).or_insert(0) += 1;
        }
    }
    for (i, f) in half.f.iter().enumerate() {
        if f.iter().all(|&x| seam[x as usize]) {
            return Err(format!("face {i} lies in the symmetry plane"));
        }
    }
    let (mut used, mut on_open, mut on_open_in_plane) = (vec![false; nv], vec![false; nv], vec![false; nv]);
    for (&(a, b), &c) in &count {
        let in_plane = seam[a as usize] && seam[b as usize];
        for x in [a, b] {
            used[x as usize] = true;
            on_open[x as usize] |= c == 1;
            on_open_in_plane[x as usize] |= c == 1 && in_plane;
        }
    }
    let inner: Vec<u32> = (0..nv as u32).filter(|&i| seam[i as usize] && used[i as usize] && !on_open[i as usize]).collect();
    if !inner.is_empty() {
        return Err(format!("points {} lie on the symmetry plane but not on an open edge of the half cage (the points on the plane must be on its open edge)", list(&inner)));
    }
    let touch: Vec<u32> = (0..nv as u32).filter(|&i| seam[i as usize] && used[i as usize] && !on_open_in_plane[i as usize]).collect();
    if !touch.is_empty() {
        return Err(format!("points {} lie on the symmetry plane, but no open edge along the plane leads to them: the half touches the plane there only, and the two halves would meet at a single point", list(&touch)));
    }
    let mut doubled: Vec<(u32, u32)> = count.iter().filter(|(e, c)| **c == 2 && seam[e.0 as usize] && seam[e.1 as usize]).map(|(e, _)| *e).collect();
    if !doubled.is_empty() {
        doubled.sort_unstable();
        let s: Vec<String> = doubled.iter().take(12).map(|(a, b)| format!("{a}-{b}")).collect();
        return Err(format!("edges {} lie in the symmetry plane with a face on each side already", s.join(", ")));
    }
    let mut v = half.v.clone();
    let mut map: Vec<u32> = (0..nv as u32).collect();
    for i in 0..nv {
        if seam[i] {
            v[i] = half.v[i] - n * d[i];
        } else {
            map[i] = v.len() as u32;
            v.push(half.v[i] - n * (2.0 * d[i]));
        }
    }
    let mut f = half.f.clone();
    for face in &half.f {
        f.push(face.iter().rev().map(|&x| map[x as usize]).collect());
    }
    let mut sharp = half.sharp.clone();
    let mut seen: std::collections::HashSet<(u32, u32)> = half.sharp.iter().map(|&(a, b, _)| ek(a, b)).collect();
    for &(a, b, s) in &half.sharp {
        let (ma, mb) = (map[a as usize], map[b as usize]);
        if seen.insert(ek(ma, mb)) {
            sharp.push((ma, mb, s));
        }
    }
    let mut corners = half.corners.clone();
    for &c in &half.corners {
        let m = map[c as usize];
        if !corners.contains(&m) {
            corners.push(m);
        }
    }
    let seam_pts = (0..nv as u32).filter(|&i| seam[i as usize]).collect();
    Ok(Mirrored { cage: Cage { v, f, sharp, corners }, half_faces: half.f.len(), seam: seam_pts })
}

/// Limit points and unit normals of every point of `m` after `steps` Catmull-Clark steps (a point keeps its number
/// through subdivision, so the first `m.v.len()` are the cage points' own). Normals are averaged from the limit quads
/// round each point, oriented like the faces.
pub fn limit_frames(m: &Mesh, steps: u32) -> (Mesh, Vec<Vec3>, Vec<Vec3>) {
    let mut fine = m.clone();
    for _ in 0..steps {
        fine = fine.subdivide();
    }
    let pts = fine.limit_points();
    let mut nrm = vec![Vec3::ZERO; pts.len()];
    for f in 0..fine.num_faces() {
        let c = fine.face(f);
        let n = if c.len() == 4 {
            (pts[c[2] as usize] - pts[c[0] as usize]).cross(pts[c[3] as usize] - pts[c[1] as usize])
        } else {
            (pts[c[1] as usize] - pts[c[0] as usize]).cross(pts[c[2] as usize] - pts[c[0] as usize])
        };
        for &x in c {
            nrm[x as usize] = nrm[x as usize] + n;
        }
    }
    let nrm = nrm.into_iter().map(|n| n.try_normalize().unwrap_or(Vec3::ZERO)).collect();
    (fine, pts, nrm)
}

/// A sheet cage made into a closed cage of thickness `t` by [`thicken_cage`].
#[derive(Debug, Clone)]
pub struct Thick {
    /// faces: the given (outer) skin, then the inner skin (reversed), then the wall quads along the open boundary
    pub cage: Cage,
    pub skin_faces: usize,
    /// largest |inner limit point - target| at the cage points after the fit, mm
    pub residual: f64,
    pub iterations: u32,
    /// measured thickness range, mm (see [`thicken_cage`])
    pub min: f64,
    pub max: f64,
    pub samples: usize,
    /// the sheet's limit points where the thickness is smallest and largest
    pub thinnest: Vec3,
    pub thickest: Vec3,
}

/// Steps of subdivision for the thickness normals and measurement: (2^4 + 1)^2 samples per cage quad, fewer steps (down
/// to 2) for large cages so that one subdivided copy stays within [`THICK_MAX_QUADS`].
pub const THICK_STEPS: u32 = 4;
/// Most quads of one subdivided copy of the sheet [`thicken_cage`] builds (two copies are alive at once).
pub const THICK_MAX_QUADS: usize = 600_000;

/// Thicken an open sheet cage into a closed cage: the inner skin is a copy of the cage whose points are fitted
/// (P += target - limit(P), repeated) so that its limit points lie `t` from the sheet's limit points along the limit
/// normal, on the back of the faces (`back`) or the front; a wall of quads joins the two open boundaries, and both
/// boundary loops (and the wall edges at outline corners) are creased, so the closed cage converts with the ordinary closed-cage path. Creases and corners of
/// the sheet are copied to the inner skin.
///
/// The thickness is measured, not assumed: after [`THICK_STEPS`] steps (fewer for large cages) the inner and outer limit surfaces have points
/// at the same parameters (same numbering); the thickness at each is the inner point's distance from the outer point
/// along the outer limit normal there, which is the distance to the outer limit surface up to the square of the small
/// sideways slide. `min` and `max` are over all those points, the boundary included. Refused: a closed or empty cage,
/// `t` not above 0, a fit that does not settle, an inner skin that folds or shrinks below a fifth of the sheet's area
/// anywhere (the sheet bends tighter than `t` on the side of the thickness), and a measured thickness outside
/// 0.5 t .. 1.5 t, with the numbers; and a cage with more than about [`THICK_MAX_QUADS`] / 16 faces. Not detected: two
/// parts of the sheet closer than `t` to each other (a spiral, a clip whose arms nearly touch): the checks are local, so
/// the skins can overlap there.
pub fn thicken_cage(sheet: &Cage, t: f64, back: bool) -> Result<Thick, String> {
    if !(t > 0.0 && t.is_finite()) {
        return Err(format!("thickness {t} (above 0 needed)"));
    }
    let m = Mesh::from_cage(sheet)?;
    if !m.is_open() {
        return Err("a closed cage has no open edge to build the thickness wall on".into());
    }
    // size: quads after `k` steps; refuse before building anything large
    let quads_at = |k: u32| -> usize { sheet.f.iter().map(|f| if f.len() == 4 { 4usize.pow(k) } else { f.len() * 4usize.pow(k - 1) }).sum() };
    let Some(steps) = (2..=THICK_STEPS).rev().find(|&k| quads_at(k) <= THICK_MAX_QUADS) else {
        return Err(format!("the cage has too many faces for a thickness: {} faces, at most about {}", sheet.f.len(), THICK_MAX_QUADS / 16));
    };
    let nv = sheet.v.len();
    // the sheet's limit frames: the normals for the targets, and (same numbering) the outer side of the measurement
    let (fo, op, on) = limit_frames(&m, steps);
    let (lp, ln) = (&op, &on);
    let s = if back { -t } else { t };
    let target: Vec<Vec3> = (0..nv).map(|v| lp[v] + ln[v] * s).collect();
    if (0..nv).any(|v| ln[v] == Vec3::ZERO && !m.vedges(v as u32).is_empty()) {
        return Err("the sheet has a point with no limit normal (a degenerate face)".into());
    }
    // the inner skin: the same faces, creases and corners; its open boundary is a crease as in the closed cage, so its
    // limit points are the same as they will be there
    let mut mi = m.clone();
    for v in 0..nv {
        mi.v[v] = m.v[v] + ln[v] * s;
    }
    let (mut residual, mut iterations) = (f64::INFINITY, 0u32);
    let tol = 1e-7 * t.max(1.0);
    for it in 0..=2000u32 {
        let l = mi.limit_points();
        residual = (0..nv).filter(|&v| !m.vedges(v as u32).is_empty()).map(|v| target[v].dist(l[v])).fold(0.0, f64::max);
        iterations = it;
        if residual <= tol || !residual.is_finite() {
            break;
        }
        for v in 0..nv {
            mi.v[v] = mi.v[v] + (target[v] - l[v]);
        }
    }
    if !(residual <= 1e-4 * t.max(1.0)) {
        return Err(format!("the inner skin did not settle: {residual:.3e} mm off after {iterations} steps"));
    }
    // measure: same-numbered limit points of the two skins
    let (_, ip, _) = limit_frames(&mi, steps);
    // folding: the same-numbered points can sit t apart while the inner skin turns inside out (an offset beyond the
    // radius of curvature); the inner limit quad's area, signed by the outer normal, over the outer quad's shows it
    // (it is (1 - t k1)(1 - t k2) for an exact offset on the concave side, 1 for a flat sheet)
    let mut shrink = f64::INFINITY;
    for q in 0..fo.num_faces() {
        let c = fo.face(q);
        if c.len() != 4 {
            continue;
        }
        let cross = |p: &[Vec3]| (p[c[2] as usize] - p[c[0] as usize]).cross(p[c[3] as usize] - p[c[1] as usize]);
        let (no, ni) = (cross(&op), cross(&ip));
        let a = no.len();
        if a > 0.0 {
            shrink = shrink.min(ni.dot(no) / (a * a));
        }
    }
    if !(shrink >= 0.2) {
        return Err(format!("the sheet bends tighter than the thickness: the inner skin shrinks to {:.0} % of the sheet's area at one place (offset beyond the radius of curvature)", (shrink * 100.0).max(-999.0)));
    }
    let (mut min, mut max) = (f64::INFINITY, 0.0f64);
    let (mut thinnest, mut thickest) = (Vec3::ZERO, Vec3::ZERO);
    for k in 0..op.len() {
        if on[k] == Vec3::ZERO {
            continue;
        }
        let d = (ip[k] - op[k]).dot(on[k]) * if back { -1.0 } else { 1.0 };
        if d < min {
            min = d;
            thinnest = op[k];
        }
        if d > max {
            max = d;
            thickest = op[k];
        }
    }
    if !(min >= 0.5 * t && max <= 1.5 * t) {
        return Err(format!("measured thickness {min:.4}..{max:.4} mm for {t} mm: the sheet bends tighter than the thickness, or folds"));
    }
    // the closed cage
    let mut v = sheet.v.clone();
    v.extend_from_slice(&mi.v[..nv]);
    let off = nv as u32;
    let mut f = sheet.f.clone();
    for face in &sheet.f {
        f.push(face.iter().rev().map(|&x| x + off).collect());
    }
    let mut sharp = sheet.sharp.clone();
    sharp.extend(sheet.sharp.iter().map(|&(a, b, x)| (a + off, b + off, x)));
    for face in &sheet.f {
        for k in 0..face.len() {
            let (a, b) = (face[k], face[(k + 1) % face.len()]);
            let e = m.edge_index(a, b).expect("an edge of the cage");
            if m.ef[e as usize][1] == NONE {
                f.push(vec![b, a, a + off, b + off]);
                sharp.push((a, b, CREASE));
                sharp.push((a + off, b + off, CREASE));
            }
        }
    }
    // the wall's edge across a corner of the outline is a crease too: smooth, it rounds the wall off inside the corner
    // (a column of about 0.04 h^2 x t lost per corner, h the cage spacing: measured 0.7 % of a 6 x 4 panel's volume)
    for a in 0..nv as u32 {
        if matches!(m.tag(a), Tag::Corner(_)) && m.vedges(a).iter().any(|&e| m.ef[e as usize][1] == NONE) {
            sharp.push((a, a + off, CREASE));
        }
    }
    let mut corners = sheet.corners.clone();
    corners.extend(sheet.corners.iter().map(|&c| c + off));
    Ok(Thick { cage: Cage { v, f, sharp, corners }, skin_faces: sheet.f.len(), residual, iterations, min, max, samples: op.len(), thinnest, thickest })
}

/// Cages for tests and examples.
pub mod cages {
    use super::*;

    pub fn cube(size: f64) -> Cage {
        let h = size / 2.0;
        let mut v = Vec::new();
        for z in [-h, h] {
            for y in [-h, h] {
                for x in [-h, h] {
                    v.push(Vec3::new(x, y, z));
                }
            }
        }
        let f = vec![vec![0, 2, 3, 1], vec![4, 5, 7, 6], vec![0, 1, 5, 4], vec![2, 6, 7, 3], vec![0, 4, 6, 2], vec![1, 3, 7, 5]];
        Cage { v, f, sharp: vec![], corners: vec![] }
    }

    /// An open sheet: a grid of `nx` x `ny` quads over [x0, x0 + sx] x [y0, y0 + sy] at height `z(x, y)`, faces
    /// counter-clockwise seen from +z, the four outline corners tagged. Point `i * (ny + 1) + j` is at column i, row j.
    pub fn grid_sheet(nx: usize, ny: usize, (x0, y0): (f64, f64), (sx, sy): (f64, f64), z: impl Fn(f64, f64) -> f64) -> Cage {
        let mut v = Vec::new();
        for i in 0..=nx {
            for j in 0..=ny {
                let (x, y) = (x0 + sx * i as f64 / nx as f64, y0 + sy * j as f64 / ny as f64);
                v.push(Vec3::new(x, y, z(x, y)));
            }
        }
        let id = |i: usize, j: usize| (i * (ny + 1) + j) as u32;
        let mut f = Vec::new();
        for i in 0..nx {
            for j in 0..ny {
                f.push(vec![id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)]);
            }
        }
        Cage { v, f, sharp: vec![], corners: vec![id(0, 0), id(nx, 0), id(nx, ny), id(0, ny)] }
    }

    /// A box cage of `n` x `n` x `n` quads per side (6 n^2 faces), each point pushed by `bump`.
    pub fn grid_box(n: usize, size: f64, bump: impl Fn(Vec3) -> Vec3) -> Cage {
        let mut idx: HashMap<(usize, usize, usize), u32> = HashMap::new();
        let mut v = Vec::new();
        let mut vid = |i: usize, j: usize, k: usize, v: &mut Vec<Vec3>| -> u32 {
            *idx.entry((i, j, k)).or_insert_with(|| {
                let p = Vec3::new(i as f64 / n as f64 - 0.5, j as f64 / n as f64 - 0.5, k as f64 / n as f64 - 0.5) * size;
                v.push(bump(p));
                v.len() as u32 - 1
            })
        };
        let mut f = Vec::new();
        for a in 0..n {
            for b in 0..n {
                let quads = [
                    [(a, b, 0), (a, b + 1, 0), (a + 1, b + 1, 0), (a + 1, b, 0)],
                    [(a, b, n), (a + 1, b, n), (a + 1, b + 1, n), (a, b + 1, n)],
                    [(a, 0, b), (a + 1, 0, b), (a + 1, 0, b + 1), (a, 0, b + 1)],
                    [(a, n, b), (a, n, b + 1), (a + 1, n, b + 1), (a + 1, n, b)],
                    [(0, a, b), (0, a, b + 1), (0, a + 1, b + 1), (0, a + 1, b)],
                    [(n, a, b), (n, a + 1, b), (n, a + 1, b + 1), (n, a, b + 1)],
                ];
                for q in quads {
                    f.push(q.iter().map(|&(i, j, k)| vid(i, j, k, &mut v)).collect());
                }
            }
        }
        Cage { v, f, sharp: vec![], corners: vec![] }
    }

    pub fn torus(major: f64, minor: f64, nu: usize, nv: usize) -> Cage {
        let mut v = Vec::new();
        let mut f = Vec::new();
        for i in 0..nu {
            let a = std::f64::consts::TAU * i as f64 / nu as f64;
            for j in 0..nv {
                let b = std::f64::consts::TAU * j as f64 / nv as f64;
                v.push(Vec3::new((major + minor * b.cos()) * a.cos(), (major + minor * b.cos()) * a.sin(), minor * b.sin()));
            }
        }
        for i in 0..nu {
            for j in 0..nv {
                let id = |i: usize, j: usize| ((i % nu) * nv + j % nv) as u32;
                f.push(vec![id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)]);
            }
        }
        Cage { v, f, sharp: vec![], corners: vec![] }
    }

    /// An n-sided prism (two n-gon caps: an extraordinary face point each, valence-3 corners).
    /// An n-sided cylinder cage along z with rings at the given heights (caps at the first and last).
    pub fn banded(n: usize, r: f64, zs: &[f64]) -> Cage {
        let mut v = Vec::new();
        for &z in zs {
            for i in 0..n {
                let a = std::f64::consts::TAU * i as f64 / n as f64;
                v.push(Vec3::new(r * a.cos(), r * a.sin(), z));
            }
        }
        let (n32, nb) = (n as u32, zs.len() as u32);
        let mut f = vec![(0..n32).rev().collect::<Vec<u32>>(), ((nb - 1) * n32..nb * n32).collect()];
        for b in 0..nb - 1 {
            for i in 0..n32 {
                let j = (i + 1) % n32;
                f.push(vec![b * n32 + i, b * n32 + j, (b + 1) * n32 + j, (b + 1) * n32 + i]);
            }
        }
        Cage { v, f, sharp: vec![], corners: vec![] }
    }

    pub fn prism(n: usize, r: f64, h: f64) -> Cage {
        let mut v = Vec::new();
        for z in [-h / 2.0, h / 2.0] {
            for i in 0..n {
                let a = std::f64::consts::TAU * i as f64 / n as f64;
                v.push(Vec3::new(r * a.cos(), r * a.sin(), z));
            }
        }
        let n32 = n as u32;
        let mut f = vec![(0..n32).rev().collect::<Vec<u32>>(), (n32..2 * n32).collect()];
        for i in 0..n32 {
            let j = (i + 1) % n32;
            f.push(vec![i, j, j + n32, i + n32]);
        }
        Cage { v, f, sharp: vec![], corners: vec![] }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn all_samples_dev(c: &Cage, level: u32) -> (f64, f64) {
        // deviation of every patch, exact ones included, sampled on a 9 x 9 grid
        let p = to_patches(c, Options { level, ..Options::default() }).unwrap();
        let faces: Vec<usize> = (0..p.patches.len()).collect();
        let grids = sample(&p.mesh, &faces, 3);
        let (mut de, mut da) = (0.0f64, 0.0f64);
        for (f, g) in grids.iter().enumerate() {
            for i in 0..=8 {
                for j in 0..=8 {
                    let d = eval(&p.patches[f], i as f64 / 8.0, j as f64 / 8.0).dist(g[i * 9 + j]);
                    if p.exact[f] {
                        de = de.max(d);
                    } else {
                        da = da.max(d);
                    }
                }
            }
        }
        (de, da)
    }

    #[test]
    fn torus_is_exact() {
        let c = cages::torus(20.0, 7.0, 8, 6);
        let p = to_patches(&c, Options::default()).unwrap();
        assert!(p.exact.iter().all(|&e| e));
        let (de, _) = all_samples_dev(&c, 1);
        assert!(de < 1e-12, "{de}");
        let v = volume(&p.patches);
        let est = limit_volume_estimate(&p.mesh, 4);
        assert!((v - est).abs() / est < 1e-5, "{v} {est}");
        // the tangent masks give the exact patches' corner normals
        for f in 0..p.patches.len() {
            let c = p.mesh.face(f);
            let a = normal(&p.patches[f], 0.0, 0.0).normalize();
            let b = p.mesh.limit_normal(c[0]).unwrap();
            assert!(a.dot(b) > 1.0 - 1e-12, "{f}: {a:?} {b:?}");
        }
    }

    #[test]
    fn cube_matches_spike() {
        let c = cages::cube(20.0);
        let p = to_patches(&c, Options { level: 2, ..Options::default() }).unwrap();
        assert_eq!(p.patches.len(), 96);
        // the 8 corners have valence 3: their 3 quads each are approximated, the other 72 are exact
        assert_eq!(p.exact.iter().filter(|&&e| e).count(), 72);
        assert!(p.max_deviation > 1e-4 && p.max_deviation < 0.05, "{}", p.max_deviation);
        let (de, da) = all_samples_dev(&c, 2);
        assert!(de < 1e-12, "{de}");
        assert!((da - p.max_deviation).abs() < 1e-9);
        let v = volume(&p.patches);
        let est = limit_volume_estimate(&p.mesh, 4);
        assert!((v - est).abs() / est < 2e-4, "{v} {est}");
    }

    #[test]
    fn ngon_and_creases() {
        let mut c = cages::prism(5, 15.0, 16.0);
        let p = to_patches(&c, Options::default()).unwrap();
        assert!(p.max_deviation < 0.2, "{}", p.max_deviation);
        // crease the top rim: the top cap stays flat-ish, the rim is a G0 seam
        for i in 0..5u32 {
            c.sharp.push((5 + i, 5 + (i + 1) % 5, CREASE));
        }
        let p = to_patches(&c, Options { level: 2, ..Options::default() }).unwrap();
        assert!(p.max_deviation < 0.2, "{}", p.max_deviation);
        let v = volume(&p.patches);
        let est = limit_volume_estimate(&p.mesh, 4);
        assert!((v - est).abs() / est < 1e-3, "{v} {est}");
    }

    #[test]
    fn tangent_rows_lower_the_normal_jump() {
        for c in [cages::cube(20.0), cages::prism(5, 15.0, 16.0), cages::grid_box(3, 30.0, |p| p * (1.0 + 0.2 * (p.x * 0.3).sin()))] {
            for level in [1, 2] {
                let a = to_patches(&c, Options { level, tangent_weight: 0.0, ..Options::default() }).unwrap();
                let b = to_patches(&c, Options { level, ..Options::default() }).unwrap();
                eprintln!("level {level}: positions only {:.2e} mm {:.2} deg; with tangents {:.2e} mm {:.2} deg", a.max_deviation, a.max_normal_jump_deg, b.max_deviation, b.max_normal_jump_deg);
                assert!(b.max_normal_jump_deg <= a.max_normal_jump_deg + 1e-9);
                assert!(b.max_deviation < 2.0 * a.max_deviation + 1e-9);
            }
        }
    }

    #[test]
    fn limit_normals_at_extraordinary_points() {
        for c in [cages::prism(8, 15.0, 40.0), cages::cube(20.0), cages::prism(5, 15.0, 16.0)] {
            let mut m = Mesh::from_cage(&c).unwrap();
            m = m.subdivide();
            let mut fine = m.clone();
            for _ in 0..6 {
                fine = fine.subdivide();
            }
            let lim = fine.limit_points();
            for v in 0..m.v.len() as u32 {
                let Some(n) = m.limit_normal(v) else { continue };
                // reference: Newell normal of the ring of limit points round v at the fine level
                let ring: Vec<u32> = fine.vedges(v).iter().map(|&e| fine.other(e, v)).collect();
                let p = lim[v as usize];
                let mut r = Vec3::ZERO;
                for &s in fine.vslots(v) {
                    let f = fine.slot_face[s as usize] as usize;
                    let c = fine.face(f);
                    let k = (s - fine.fstart[f]) as usize;
                    r = r + (lim[c[(k + 1) % 4] as usize] - p).cross(lim[c[(k + 3) % 4] as usize] - p);
                }
                let r = r.normalize();
                let ang = n.dot(r).clamp(-1.0, 1.0).acos().to_degrees();
                assert!(ang < 1.0, "vertex {v} valence {}: {ang} deg ({n:?} vs {r:?})", ring.len());
            }
        }
    }

    #[test]
    fn refining_round_extraordinary_points_shrinks_the_approximation() {
        for (name, c) in [("cube", cages::cube(20.0)), ("prism8", cages::banded(8, 15.0, &[-20.0, -14.0, 14.0, 20.0]))] {
            let mut last = f64::INFINITY;
            for refine in 0..4 {
                for tw in [0.0, 1.0] {
                    let l = to_leaves(&c, Options { tangent_weight: tw, ..Options::default() }, refine).unwrap();
                    eprintln!(
                        "{name} refine {refine} fit {tw}: {} faces ({} exact), dev {:.3e} mm, jump {:.2} deg",
                        l.leaves.len(),
                        l.leaves.iter().filter(|x| x.exact).count(),
                        l.max_deviation,
                        l.max_normal_jump_deg
                    );
                    if tw == 0.0 {
                        assert!(l.max_deviation <= last * 1.0001, "{name} {refine}");
                        last = l.max_deviation;
                    }
                }
            }
        }
    }

    #[test]
    fn fit_variants_report() {
        let cs = [("cube", cages::cube(20.0)), ("banded8", cages::banded(8, 15.0, &[-20.0, -14.0, 14.0, 20.0])), ("prism8", cages::prism(8, 15.0, 40.0))];
        for (name, c) in cs {
            for (tw, ep) in [(0.0, false), (1.0, false), (0.0, true), (1.0, true)] {
                let o = Options { level: 1, tangent_weight: tw, edge_planes: ep, ..Options::default() };
                // edge planes need tangent_weight > 0 to switch on: use a tiny weight for "planes only"
                let o = if ep && tw == 0.0 { Options { tangent_weight: 1e-9, ..o } } else { o };
                let p = to_patches(&c, o).unwrap();
                eprintln!("{name} rows {tw} planes {ep}: dev {:.3e} jump {:.2}", p.max_deviation, p.max_normal_jump_deg);
            }
        }
    }

    #[test]
    fn refuses_bad_cages() {
        let mut c = cages::cube(10.0);
        c.f[0].reverse();
        assert!(to_patches(&c, Options::default()).unwrap_err().contains("same way"));
        let mut c = cages::cube(10.0);
        c.f[1][0] = 99;
        assert!(to_patches(&c, Options::default()).is_err());
    }

    // a crowned panel, symmetric in y: 1000 x 600 mm, crown 40 mm across and 25 mm along
    fn crown(x: f64, y: f64) -> f64 {
        400.0 - 40.0 * (y / 300.0).powi(2) - 25.0 * ((x - 500.0) / 500.0).powi(2)
    }

    /// The half grid (y >= 0) mirrored in y = 0 is the full grid: the same points, and after subdivision the same limit
    /// points; along the seam the patch normals lie in the plane.
    #[test]
    fn mirror_cage_makes_the_full_grid() {
        let full = cages::grid_sheet(6, 4, (0.0, -300.0), (1000.0, 600.0), crown);
        let mut half = cages::grid_sheet(6, 2, (0.0, 0.0), (1000.0, 300.0), crown);
        // the outline corners of the whole panel: the half's corners off the seam
        half.corners = vec![2, 6 * 3 + 2];
        // a seam point a little off the plane is snapped onto it
        half.v[3 * 3].y = 4e-4;
        let m = mirror_cage(&half, Vec3::ZERO, Vec3::new(0.0, -1.0, 0.0), 1e-3).unwrap();
        assert_eq!(m.seam.len(), 7);
        assert_eq!(m.half_faces, 12);
        assert_eq!(m.cage.f.len(), 24);
        assert_eq!(m.cage.v.len(), full.v.len());
        assert_eq!(m.cage.corners.len(), 4);
        assert!(m.cage.v.iter().all(|p| full.v.iter().any(|q| p.dist(*q) < 1e-12)));
        let mut ma = Mesh::from_cage(&m.cage).unwrap();
        let mut mb = Mesh::from_cage(&full).unwrap();
        assert!(ma.is_open());
        for _ in 0..2 {
            ma = ma.subdivide();
            mb = mb.subdivide();
        }
        let (a, b) = (ma.limit_points(), mb.limit_points());
        assert_eq!(a.len(), b.len());
        // every limit point of one has a twin in the other (nearest point; the numbering differs)
        let near = |p: &Vec3, set: &[Vec3]| set.iter().map(|q| p.dist(*q)).fold(f64::INFINITY, f64::min);
        let worst = a.iter().map(|p| near(p, &b)).chain(b.iter().map(|p| near(p, &a))).fold(0.0, f64::max);
        assert!(worst < 1e-9, "limit points differ by {worst}");
        // patch normals along the seam stay in the plane (the seam quads are exact, the outline ones by reflected control
        // points; before that they were fitted, and the tangent fit measured 1.2e-3 mm and a 2.3e-4 deg tilt there)
        let p = to_patches(&m.cage, Options { level: 1, tangent_weight: 0.0, ..Options::default() }).unwrap();
        let mut tilt = 0.0f64;
        let mut seen = 0;
        for (f, q) in p.patches.iter().enumerate() {
            for (u, v) in [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0), (0.5, 0.0), (0.0, 0.5), (1.0, 0.5), (0.5, 1.0)] {
                if eval(q, u, v).y.abs() < 1e-9 {
                    let nn = normal(q, u, v).normalize();
                    tilt = tilt.max(nn.y.abs().asin().to_degrees());
                    seen += 1;
                    let _ = f;
                }
            }
        }
        assert!(seen > 0);
        eprintln!("mirrored panel: seam tilt out of the plane {tilt:.2e} deg, {} of {} patches exact, dev {:.2e} normal dev {:.2e}", p.exact.iter().filter(|&&e| e).count(), p.exact.len(), p.max_deviation, p.dev_n.iter().fold(0.0f64, |a, &b| a.max(b)));
        assert!(tilt < 1e-9, "{tilt}");
    }

    #[test]
    fn mirror_cage_refusals() {
        let half = cages::grid_sheet(3, 2, (0.0, 0.0), (300.0, 200.0), |_, _| 0.0);
        let n = Vec3::new(0.0, 1.0, 0.0);
        // a plane through the middle of the half: points on both sides
        let e = mirror_cage(&half, Vec3::new(0.0, 150.0, 0.0), n, 1e-3).unwrap_err();
        assert!(e.contains("crosses"), "{e}");
        // the half touches the plane at one point only (a corner pulled onto it): the halves would meet at that point
        let mut h = half.clone();
        // the bottom row (points 0, 3, 6, 9) lifted off the plane except its first point
        for i in [3usize, 6, 9] {
            h.v[i].y = 10.0;
        }
        let e = mirror_cage(&h, Vec3::ZERO, n, 1e-3).unwrap_err();
        assert!(e.contains("points 0 lie on the symmetry plane, but no open edge"), "{e}");
        // an inner point pulled onto the plane: not on an open edge
        let mut h = half.clone();
        h.v[3 + 1].y = 0.0;
        let e = mirror_cage(&h, Vec3::ZERO, n, 1e-3).unwrap_err();
        assert!(e.contains("points 4 lie on the symmetry plane"), "{e}");
        // a face in the plane
        let e = mirror_cage(&half, Vec3::ZERO, Vec3::Z, 1e-3).unwrap_err();
        assert!(e.contains("lies in the symmetry plane"), "{e}");
        assert!(mirror_cage(&half, Vec3::ZERO, Vec3::ZERO, 1e-3).is_err());
        // a half with nothing on the plane mirrors into two separate sheets
        let m = mirror_cage(&half, Vec3::new(0.0, -50.0, 0.0), n, 1e-3).unwrap();
        assert!(m.seam.is_empty());
        assert_eq!(m.cage.v.len(), 2 * half.v.len());
    }

    /// An open all-quad grid converts: the open boundary is a crease, and with the outline corners tagged every quad is
    /// exact (the boundary quads by reflected control points).
    #[test]
    fn open_grid_converts_with_every_face_exact() {
        let c = cages::grid_sheet(6, 4, (0.0, -300.0), (1000.0, 600.0), crown);
        for level in 1..=2u32 {
            let l = to_leaves(&c, Options { level, tangent_weight: 0.0, ..Options::default() }, 2).unwrap();
            assert!(l.base.is_open());
            assert_eq!(l.leaves.len(), 24 * 4usize.pow(level));
            let exact = l.leaves.iter().filter(|x| x.exact).count();
            eprintln!("open 6 x 4 grid level {level}: {} faces, {exact} exact, dev {:.2e}, normal dev {:.2e}, jump {:.2e} deg", l.leaves.len(), l.max_deviation, l.max_normal_deviation, l.max_normal_jump_deg);
            assert!(l.max_deviation < 1e-9 && l.max_normal_deviation <= l.max_deviation + 1e-15, "{} {}", l.max_deviation, l.max_normal_deviation);
            // the boundary quads are built exactly (reflected control points), so every face is exact
            assert_eq!(exact, l.leaves.len());
        }
    }

    /// Quads next to creases and the open boundary get the exact bicubic from reflected control points when their corners
    /// are regular for their tags: checked against limit points sampled independently (9 x 9 per patch).
    #[test]
    fn exact_boundary_and_crease_quads() {
        let count = |c: &Cage, level: u32| {
            let p = to_patches(c, Options { level, ..Options::default() }).unwrap();
            let regular = (0..p.mesh.num_faces()).filter(|&f| p.mesh.regular_grid(f).is_some()).count();
            (p.exact.iter().filter(|&&e| e).count(), regular, p.exact.len())
        };
        // an open grid with tagged corners: every quad exact at levels 1..3
        let c = cages::grid_sheet(6, 4, (0.0, -300.0), (1000.0, 600.0), crown);
        for level in 1..=3u32 {
            let (exact, regular, n) = count(&c, level);
            let (de, da) = all_samples_dev(&c, level);
            eprintln!("open grid, corners tagged, level {level}: {exact} of {n} exact ({regular} by the interior rule); exact patches off the limit by {de:.1e} mm");
            assert_eq!(exact, n);
            assert!(de < 1e-9 && da == 0.0, "{de} {da}");
        }
        // untagged outline corners: the quads at the corners stay fitted (the boundary rounds there)
        let mut u = c.clone();
        u.corners.clear();
        let (exact, _, n) = count(&u, 1);
        let (de, _) = all_samples_dev(&u, 1);
        assert!(exact < n && exact >= n - 4 * 3, "{exact} {n}");
        assert!(de < 1e-9, "{de}");
        // a crease loop round the top of a prism: the quads along it become exact
        let mut pr = cages::prism(5, 15.0, 16.0);
        for i in 0..5u32 {
            pr.sharp.push((5 + i, 5 + (i + 1) % 5, CREASE));
        }
        let (exact, regular, n) = count(&pr, 2);
        let (de, da) = all_samples_dev(&pr, 2);
        eprintln!("creased prism level 2: {exact} of {n} exact ({regular} by the interior rule); exact off the limit by {de:.1e}, fitted {da:.1e}");
        assert!(exact > regular, "{exact} {regular}");
        assert!(de < 1e-9, "{de}");
        // the thickened panel (closed cage, creased loops and corner walls)
        let th = thicken_cage(&c, 2.0, true).unwrap();
        let (exact, regular, n) = count(&th.cage, 1);
        let (de, da) = all_samples_dev(&th.cage, 1);
        eprintln!("thickened panel level 1: {exact} of {n} exact ({regular} by the interior rule); exact off the limit by {de:.1e}, fitted {da:.1e}");
        assert!(de < 1e-9, "{de}");
        assert_eq!((exact, n), (248, 272));
        // creases inside a sheet that turn (an L, a U, a loop round a face): the quads at a turn must not be called
        // exact (the crease rule rounds the turn); every exact patch must lie on the limit
        let flat = |x: f64, y: f64| 0.002 * (x - 150.0) * (y - 150.0) + 0.001 * x * x;
        let g = cages::grid_sheet(3, 3, (0.0, 0.0), (300.0, 300.0), flat);
        // the centre face is (1,1)-(2,1)-(2,2)-(1,2): points 5, 9, 10, 6
        for (name, edges) in [("loop", vec![(5u32, 9u32), (9, 10), (10, 6), (6, 5)]), ("L", vec![(5, 9), (5, 6)]), ("U", vec![(6, 5), (5, 9), (9, 10)]), ("straight", vec![(4, 5), (5, 6), (6, 7)])] {
            let mut cc = g.clone();
            cc.sharp = edges.iter().map(|&(a, b)| (a, b, CREASE)).collect();
            for level in 1..=2u32 {
                let (exact, regular, n) = count(&cc, level);
                let (de, da) = all_samples_dev(&cc, level);
                eprintln!("crease {name} level {level}: {exact} of {n} exact ({regular} by the interior rule); exact off the limit by {de:.1e}, fitted {da:.1e}");
                assert!(de < 1e-9, "crease {name} level {level}: an exact patch is off the limit by {de}");
                if level == 2 {
                    // the straight stretches of the creases are exact at level 2
                    assert!(exact > regular, "crease {name}: {exact} exact, {regular} by the interior rule");
                }
            }
        }
        // a semi-sharp edge inside a sheet: at level 1 its children are still sharp (0.5), so the quads round them stay
        // fitted; at level 2 the sharpness is spent and every quad is exact again
        let mut ss = c.clone();
        ss.sharp.push((17, 22, 1.5)); // the edge (3, 2)-(4, 2) of the 6 x 4 grid
        let (e1, _, n1) = count(&ss, 1);
        let (e2, _, n2) = count(&ss, 2);
        let (de1, _) = all_samples_dev(&ss, 1);
        let (de2, _) = all_samples_dev(&ss, 2);
        eprintln!("semi-sharp 1.5 inside the grid: level 1 {e1} of {n1} exact, level 2 {e2} of {n2}");
        assert!(e1 < n1, "{e1} {n1}");
        assert_eq!(e2, n2);
        assert!(de1 < 1e-9 && de2 < 1e-9, "{de1} {de2}");
    }

    /// A crowned panel thickened in the cage: a closed cage, the inner skin fitted, the thickness measured near t.
    #[test]
    fn thicken_cage_measures_a_near_constant_thickness() {
        let c = cages::grid_sheet(6, 4, (0.0, -300.0), (1000.0, 600.0), crown);
        for (t, back) in [(1.0, true), (3.0, true), (2.0, false)] {
            let th = thicken_cage(&c, t, back).unwrap();
            let m = Mesh::from_cage(&th.cage).unwrap();
            assert!(!m.is_open());
            assert_eq!(th.cage.f.len(), 24 + 24 + 20);
            eprintln!("thicken t {t} back {back}: {} fit steps, residual {:.1e} mm, thickness {:.5}..{:.5} mm over {} samples", th.iterations, th.residual, th.min, th.max, th.samples);
            assert!(th.min > t * 0.999 && th.max < t * 1.001, "{} {}", th.min, th.max);
        }
        // refusals: a closed cage, a thickness of 0, a sheet bent tighter than t
        assert!(thicken_cage(&cages::cube(10.0), 1.0, true).unwrap_err().contains("closed"));
        assert!(thicken_cage(&c, 0.0, true).is_err());
        let tight = cages::grid_sheet(4, 4, (0.0, 0.0), (20.0, 20.0), |x, y| 0.2 * ((x - 10.0).powi(2) + (y - 10.0).powi(2)));
        let e = thicken_cage(&tight, 15.0, false).unwrap_err();
        assert!(e.contains("bends tighter"), "{e}");
        // on the other (convex) side the same bowl thickens
        assert!(thicken_cage(&tight, 1.0, true).is_ok());
    }

    /// A flat sheet thickened is a box: the limit volume is the outline area x t (the wall corners stay sharp).
    #[test]
    fn a_flat_sheet_thickens_into_a_box() {
        for (nx, ny) in [(3usize, 2usize), (6, 4)] {
            let flat = cages::grid_sheet(nx, ny, (0.0, 0.0), (1000.0, 600.0), |_, _| 0.0);
            let tf = thicken_cage(&flat, 1.0, true).unwrap();
            let est = limit_volume_estimate(&Mesh::from_cage(&tf.cage).unwrap(), 4).abs();
            eprintln!("flat {nx} x {ny} thickened 1 mm: limit volume {est:.3} vs 600000 ({:+.1e})", est / 600000.0 - 1.0);
            assert!((est / 600000.0 - 1.0).abs() < 1e-6, "{est}");
        }
    }

    /// An open box (a cube cage without its top face): its bottom corners are extraordinary points (valence 3) next to
    /// the open rim, a case the regular-grid tests do not cover. The inner skin settles and the thickness is measured.
    #[test]
    fn thicken_cage_with_extraordinary_points() {
        for n in [2usize, 4, 8] {
            let mut c = cages::grid_box(n, 100.0, |p| p);
            // drop the faces of the top (all points at z = +50)
            c.f.retain(|f| !f.iter().all(|&x| c.v[x as usize].z > 49.0));
            for (t, back) in [(1.0, true), (2.0, false)] {
                let th = thicken_cage(&c, t, back).unwrap();
                eprintln!("open box {n} x {n} per side, t {t} back {back}: {} fit steps, residual {:.1e} mm, thickness {:.5}..{:.5} mm over {} samples, thinnest at {:?}, thickest at {:?}", th.iterations, th.residual, th.min, th.max, th.samples, th.thinnest, th.thickest);
                assert!(!Mesh::from_cage(&th.cage).unwrap().is_open());
                assert!(th.residual < 1e-6);
                // measured: the skin is up to about 8 % thin next to the valence-3 corners at every cage density
                // (0.919 t at 2 x 2, 0.932 t at 8 x 8; a closest-point check agrees), since only the cage points'
                // limit points are fitted; recorded here so a change shows
                assert!(th.min > 0.9 * t && th.max < 1.05 * t, "{} {}", th.min, th.max);
                if n == 2 && back {
                    // closest-point check round the thinnest place: inner limit points (6 steps) to the nearest outer
                    // limit point (6 steps, ~0.8 mm apart here), projected on its normal
                    let nv = c.v.len();
                    let inner = Cage { v: th.cage.v[nv..2 * nv].to_vec(), f: c.f.iter().map(|f| f.iter().rev().copied().collect()).collect(), sharp: vec![], corners: c.corners.clone() };
                    let (_, ip, _) = limit_frames(&Mesh::from_cage(&inner).unwrap(), 6);
                    let (_, op, on) = limit_frames(&Mesh::from_cage(&c).unwrap(), 6);
                    let mut cp = f64::INFINITY;
                    for p in ip.iter().filter(|p| p.dist(th.thinnest) < 12.0) {
                        let (k, _) = op.iter().enumerate().map(|(k, q)| (k, p.dist(*q))).fold((0, f64::INFINITY), |a, b| if b.1 < a.1 { b } else { a });
                        cp = cp.min((*p - op[k]).dot(on[k]).abs());
                    }
                    eprintln!("  closest-point thickness near the thinnest place: {cp:.4} mm (same-parameter measure {:.4})", th.min);
                assert!((cp - th.min).abs() < 0.01, "{cp} {}", th.min);
                }
            }
        }
    }

    /// The limit of the local checks: a spiral sheet whose last turn lies 2 mm outside its first, thickened 3 mm
    /// outwards, passes although the skins overlap (two parts of the sheet closer than t are not detected). This test
    /// records that limit; if a global check is added it should start refusing this case.
    #[test]
    fn thicken_cage_does_not_see_parts_closer_than_t() {
        let n = 22usize;
        let ang = |k: usize| k as f64 * (std::f64::consts::TAU + 1.2) / (n - 1) as f64;
        let r = |a: f64| 50.0 + 2.0 * a / std::f64::consts::TAU;
        let mut v = Vec::new();
        for k in 0..n {
            for y in [0.0, 20.0, 40.0] {
                let a = ang(k);
                v.push(Vec3::new(r(a) * a.cos(), y, r(a) * a.sin()));
            }
        }
        let mut f = Vec::new();
        for k in 0..n - 1 {
            for j in 0..2u32 {
                let (a, b) = ((k * 3) as u32 + j, ((k + 1) * 3) as u32 + j);
                f.push(vec![a, a + 1, b + 1, b]);
            }
        }
        let c = Cage { v, f, sharp: vec![], corners: vec![0, 2, ((n - 1) * 3) as u32, ((n - 1) * 3 + 2) as u32] };
        // which side is outwards: the face normal at the first face against the radius
        let m = Mesh::from_cage(&c).unwrap();
        let (_, lp, ln) = limit_frames(&m, 2);
        let out = ln[4].dot(Vec3::new(lp[4].x, 0.0, lp[4].z)) > 0.0;
        let th = thicken_cage(&c, 3.0, !out);
        eprintln!("spiral, turns 2 mm apart, thickened 3 mm outwards: {:?}", th.as_ref().map(|t| (t.min, t.max)));
        assert!(th.is_ok(), "the local checks pass it (the known limit)");
    }

    #[test]
    fn thicken_cage_refuses_a_cage_too_large() {
        let c = cages::grid_sheet(200, 200, (0.0, 0.0), (1000.0, 1000.0), |_, _| 0.0);
        let e = thicken_cage(&c, 1.0, true).unwrap_err();
        assert!(e.contains("too many faces"), "{e}");
    }
}
