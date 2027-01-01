//! Which samples share a structure, whatever order their arenas are in, and how to put one body in another's arenas.
//!
//! Two rebuilds of nearly the same document can number their edges differently (a boolean walks its pieces in another order), start
//! a loop at another vertex, or leave other dead entries behind. The structure itself is the faces' names and how their loops run
//! along each other, so bodies are compared and paired by that ([`topo_hash`], [`align`]).

use ck_core::fxhash::FxHashMap as HashMap;
use ck_topo::body::*;

fn mix(h: u64, w: u64) -> u64 {
    (h.rotate_left(5) ^ w).wrapping_mul(0x517c_c1b7_2722_0a95)
}

/// (the last step of a hash that is summed: spreads the low bits)
fn done(h: u64) -> u64 {
    let h = (h ^ (h >> 31)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    h ^ (h >> 29)
}

pub fn hash(z: &[u8]) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64 ^ z.len() as u64;
    for c in z.chunks(8) {
        let mut w = [0u8; 8];
        w[..c.len()].copy_from_slice(c);
        h = mix(h, u64::from_le_bytes(w));
    }
    done(h)
}

/// What each coedge and face looks like from its names and neighbours, without geometry or ids.
struct Colours {
    coedge: Vec<u64>,
    face: Vec<u64>,
}

fn live_coedges(b: &Body, l: LoopId) -> impl Iterator<Item = CoedgeId> + '_ {
    b.lp(l).coedges.iter().copied().filter(|&c| b.coedge(c).alive)
}

fn live_loops(b: &Body, f: FaceId) -> impl Iterator<Item = LoopId> + '_ {
    b.face(f).loops.iter().copied().filter(|&l| b.lp(l).alive)
}

fn colours(b: &Body) -> Colours {
    let mut face = vec![0u64; b.faces.len()];
    for f in b.face_ids() {
        let x = b.face(f);
        let mut h = hash(b.face_id_str(f).as_bytes());
        h = mix(h, hash(x.surface.kind().as_bytes()));
        face[f.idx()] = done(mix(h, live_loops(b, f).count() as u64));
    }
    let mut coedge = vec![0u64; b.coedges.len()];
    let mut order: Vec<(CoedgeId, CoedgeId, CoedgeId)> = vec![]; // (coedge, before, after)
    for f in b.face_ids() {
        for l in live_loops(b, f) {
            let cs: Vec<CoedgeId> = live_coedges(b, l).collect();
            for (i, &c) in cs.iter().enumerate() {
                order.push((c, cs[(i + cs.len() - 1) % cs.len()], cs[(i + 1) % cs.len()]));
                let e = b.coedge(c).edge;
                let mut o = 0u64;
                for &p in &b.edge(e).coedges {
                    if b.coedge(p).alive {
                        o = o.wrapping_add(done(face[b.coedge_face(p).idx()]));
                    }
                }
                coedge[c.idx()] = done(mix(mix(mix(o, face[f.idx()]), hash(b.edge(e).curve.kind().as_bytes())), cs.len() as u64));
            }
        }
    }
    for _ in 0..3 {
        let old = coedge.clone();
        for &(c, p, n) in &order {
            let mut h = mix(mix(old[c.idx()], old[p.idx()]), old[n.idx()]);
            for &q in &b.edge(b.coedge(c).edge).coedges {
                if q != c && b.coedge(q).alive {
                    h = mix(h, old[q.idx()]);
                }
            }
            coedge[c.idx()] = done(h);
        }
    }
    for f in b.face_ids() {
        let mut h = 0u64;
        for l in live_loops(b, f) {
            h = h.wrapping_add(done(live_coedges(b, l).fold(7u64, |a, c| a.wrapping_add(done(coedge[c.idx()])))));
        }
        face[f.idx()] = done(mix(face[f.idx()], h));
    }
    Colours { coedge, face }
}

/// Hash of a body's structure: names, kinds and adjacency, whatever the arena order.
pub fn topo_hash(b: &Body) -> u64 {
    let c = colours(b);
    let sum = b.face_ids().fold(0u64, |a, f| a.wrapping_add(done(c.face[f.idx()])));
    done(mix(mix(sum, b.num_lumps() as u64), b.shell_ids().count() as u64))
}

/// `b` in the arenas of `t`: every live entity of `b` under the id of its partner in `t`, the dead entries of `t` as they are.
/// None when the two do not have the same structure.
pub fn align(t: &Body, b: &Body) -> Option<Body> {
    let (ct, cb) = (colours(t), colours(b));
    let none = u32::MAX;
    let mut cmap = vec![none; t.coedges.len()]; // t -> b
    let mut lmap = vec![none; t.loops.len()];
    let mut fmap = vec![none; t.faces.len()];
    let mut lused = vec![false; b.loops.len()];
    let mut fused = vec![false; b.faces.len()];
    // loops by the unordered colours of their coedges
    let sig = |b: &Body, c: &Colours, l: LoopId| live_coedges(b, l).fold(c.face[b.lp(l).face.idx()], |a, x| a.wrapping_add(done(c.coedge[x.idx()])));
    let mut by: HashMap<u64, Vec<LoopId>> = HashMap::default();
    for f in b.face_ids() {
        for l in live_loops(b, f) {
            by.entry(sig(b, &cb, l)).or_default().push(l);
        }
    }
    let loops: Vec<(LoopId, u64)> = t.face_ids().flat_map(|f| live_loops(t, f).map(|l| (l, sig(t, &ct, l))).collect::<Vec<_>>()).collect();
    if loops.len() != by.values().map(|v| v.len()).sum::<usize>() || t.num_faces() != b.num_faces() {
        return None;
    }
    let seq = |b: &Body, c: &Colours, l: LoopId| -> Vec<(CoedgeId, u64)> { live_coedges(b, l).map(|x| (x, c.coedge[x.idx()])).collect() };

    // lay loop `lt` on `lb` with coedge `at` of lt on `bt` of lb, and everything that follows across the edges
    let mut place = |start: (CoedgeId, CoedgeId), cmap: &mut Vec<u32>, lmap: &mut Vec<u32>, fmap: &mut Vec<u32>| -> Option<()> {
        let mut todo = vec![start];
        while let Some((x, y)) = todo.pop() {
            if cmap[x.idx()] != none {
                if cmap[x.idx()] != y.0 {
                    return None;
                }
                continue;
            }
            let (lt, lb) = (t.coedge(x).lp, b.coedge(y).lp);
            if lmap[lt.idx()] != none || lused[lb.idx()] {
                return None;
            }
            let (st, sb) = (seq(t, &ct, lt), seq(b, &cb, lb));
            if st.len() != sb.len() {
                return None;
            }
            let (i, j) = (st.iter().position(|q| q.0 == x)?, sb.iter().position(|q| q.0 == y)?);
            let n = st.len();
            if (0..n).any(|k| st[(i + k) % n].1 != sb[(j + k) % n].1) {
                return None;
            }
            let (ft, fb) = (t.lp(lt).face, b.lp(lb).face);
            if fmap[ft.idx()] == none {
                if fused[fb.idx()] || ct.face[ft.idx()] != cb.face[fb.idx()] {
                    return None;
                }
                fmap[ft.idx()] = fb.0;
                fused[fb.idx()] = true;
            } else if fmap[ft.idx()] != fb.0 {
                return None;
            }
            lmap[lt.idx()] = lb.0;
            lused[lb.idx()] = true;
            for k in 0..n {
                let (p, q) = (st[(i + k) % n].0, sb[(j + k) % n].0);
                cmap[p.idx()] = q.0;
                let other = |b: &Body, c: CoedgeId| {
                    let mut o = b.edge(b.coedge(c).edge).coedges.iter().copied().filter(|&d| d != c && b.coedge(d).alive);
                    (o.next(), o.next().is_none())
                };
                if let ((Some(p2), true), (Some(q2), true)) = (other(t, p), other(b, q)) {
                    todo.push((p2, q2));
                }
            }
        }
        Some(())
    };

    let mut open: Vec<(LoopId, u64)> = loops;
    loop {
        open.retain(|l| lmap[l.0.idx()] == none);
        if open.is_empty() {
            break;
        }
        // the places loop `l` could go
        let mut best: Option<(usize, f64, (CoedgeId, CoedgeId))> = None;
        for &(l, s) in &open {
            let st = seq(t, &ct, l);
            let want = fmap[t.lp(l).face.idx()];
            let mut n = 0;
            let mut near: Option<(f64, CoedgeId)> = None;
            for &m in by.get(&s)?.iter() {
                if b.lp(m).face.0 != want && want != none {
                    continue;
                }
                let sb = seq(b, &cb, m);
                if sb.len() != st.len() || st.is_empty() {
                    continue;
                }
                let k = st.len();
                for j in 0..k {
                    if (0..k).any(|q| st[q].1 != sb[(j + q) % k].1) {
                        continue;
                    }
                    n += 1;
                    let d: f64 = (0..k).map(|q| (mid(t, st[q].0) - mid(b, sb[(j + q) % k].0)).len() + (start(t, st[q].0) - start(b, sb[(j + q) % k].0)).len()).sum();
                    if near.map_or(true, |x| d < x.0) {
                        near = Some((d, sb[j].0));
                    }
                }
            }
            let (d, y) = near?;
            // a loop with one place first; else the one that sits closest to its place
            let key = if n == 1 { 1 } else { 2 };
            if best.map_or(true, |x| (key, d) < (x.0, x.1)) {
                best = Some((key, d, (st[0].0, y)));
            }
            if key == 1 {
                break;
            }
        }
        place(best?.2, &mut cmap, &mut lmap, &mut fmap)?;
        // the taken loops are no longer candidates
        for v in by.values_mut() {
            v.retain(|m| !lmap.contains(&m.0));
        }
    }
    // faces without loops
    for f in t.face_ids().filter(|f| t.face(*f).alive) {
        if fmap[f.idx()] == none {
            let g = b.face_ids().find(|g| cb.face[g.idx()] == ct.face[f.idx()] && !fmap.contains(&g.0))?;
            fmap[f.idx()] = g.0;
        }
    }
    build(t, b, &cmap, &fmap, none)
}

fn mid(b: &Body, c: CoedgeId) -> ck_geom::Vec3 {
    b.edge_mid(b.coedge(c).edge)
}
fn start(b: &Body, c: CoedgeId) -> ck_geom::Vec3 {
    b.vertex(b.coedge_start(c)).p
}

fn build(t: &Body, b: &Body, cmap: &[u32], fmap: &[u32], none: u32) -> Option<Body> {
    let mut o = t.clone();
    let mut vmap = vec![none; t.vertices.len()];
    let mut emap = vec![none; t.edges.len()];
    let mut link = |m: &mut Vec<u32>, a: usize, x: u32| -> Option<()> {
        if m[a] == none {
            m[a] = x;
        }
        (m[a] == x).then_some(())
    };
    for f in t.face_ids() {
        let g = FaceId(fmap[f.idx()]);
        let (x, y) = (&mut o.faces[f.idx()], b.face(g));
        if y.sense != t.face(f).sense {
            return None;
        }
        x.surface = y.surface.clone();
        for l in live_loops(t, f) {
            for c in live_coedges(t, l) {
                let d = CoedgeId(cmap[c.idx()]);
                let (ec, ed) = (t.coedge(c).edge, b.coedge(d).edge);
                link(&mut emap, ec.idx(), ed.0)?;
                link(&mut vmap, t.coedge_start(c).idx(), b.coedge_start(d).0)?;
                link(&mut vmap, t.coedge_end(c).idx(), b.coedge_end(d).0)?;
                if t.coedge(c).rev != b.coedge(d).rev {
                    return None;
                }
                o.coedges[c.idx()].pcurve = b.coedge(d).pcurve.clone();
            }
        }
    }
    for e in t.edge_ids() {
        if emap[e.idx()] == none {
            return None; // (an edge on no face)
        }
        let (x, y) = (&mut o.edges[e.idx()], &b.edges[emap[e.idx()] as usize]);
        x.curve = y.curve.clone();
        (x.t0, x.t1, x.tol) = (y.t0, y.t1, y.tol);
    }
    for v in t.vertex_ids() {
        if vmap[v.idx()] == none {
            return None;
        }
        let y = &b.vertices[vmap[v.idx()] as usize];
        (o.vertices[v.idx()].p, o.vertices[v.idx()].tol) = (y.p, y.tol);
    }
    Some(o)
}
