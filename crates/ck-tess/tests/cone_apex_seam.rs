//! A full cone face (apex, one seam edge shared by two coedges, a degenerate apex edge) whose seam is sampled with a doubling
//! run of points toward the apex (as a fitted seam of an imported cone is) must cover every seam segment once on each side, however
//! the last bits of the sample parameters fall. The CDT of the apex fan leaves a zero-area triangle out when the cocircular
//! diagonals it picks differ, and the mesh is then open along that seam segment.
use ck_geom::{Frame, Vec2, Vec3};
use ck_tess::face::mesh_face;
use ck_tess::curvature::Tol;
use ck_tess::mesh::sample_edges;
use ck_topo::body::Body;
use ck_topo::make::revolve::revolve;
use ck_topo::make::{Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::collections::HashMap;
use std::f64::consts::TAU;

fn v(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}

fn cone(r: f64, h: f64, rev: bool, axis_sign: f64) -> Body {
    let mut segs = vec![ProfileSeg::line("e1", v(r, 0.0), v(0.0, h)), ProfileSeg::line("e2", v(0.0, h), v(0.0, 0.0)), ProfileSeg::line("e3", v(0.0, 0.0), v(r, 0.0))];
    if rev {
        segs = segs.iter().rev().map(|q| q.reversed()).collect();
    }
    let lp = ProfileLoop::new(segs);
    let p = Profile::new(Frame::identity(), vec![ProfileRegion { outer: lp, holes: vec![] }]);
    revolve("F2", &p, Vec3::ZERO, Vec3::Y * axis_sign, 0.0, TAU).unwrap()
}

/// Meshes the cone face with the seam sampled `halvings` times toward the apex, every parameter nudged by `jitter` (relative,
/// a different pattern per `seed`). Returns the number of mesh edges used by one triangle only that are longer than 1e-9 and are
/// not on the base circle (y = 0), compared by the exact bits of their end points (no weld), and the longest of them.
fn open_edges(r: f64, h: f64, rev: bool, axis_sign: f64, halvings: u32, jitter: f64, seed: u64) -> (usize, f64) {
    let body = cone(r, h, rev, axis_sign);
    // the chord tolerance of a body far bigger than the cone (a part of 100 mm: 0.066 on a cone of 1.65 radius)
    let tol = Tol { chord: 0.0664, angle: 0.3 };
    let mut s = sample_edges(&body, &tol);
    let f = body.face_ids().find(|&f| matches!(body.face(f).surface, ck_geom::surface::Surface::Cone { .. })).expect("cone face");
    // the seam: the edge both of whose coedges are in the cone face's loop
    let mut count: HashMap<usize, usize> = HashMap::new();
    for &l in &body.face(f).loops {
        for &c in &body.lp(l).coedges {
            *count.entry(body.coedge(c).edge.idx()).or_default() += 1;
        }
    }
    let seam = body.edge_ids().find(|e| count.get(&e.idx()) == Some(&2)).expect("seam edge");
    let ed = body.edge(seam);
    let (a, b) = (ed.curve.eval(ed.t0), ed.curve.eval(ed.t1));
    // the end of the seam that is the apex (|y| = h; the rim is at y = 0)
    let apex_at_t1 = b.y.abs() > a.y.abs();
    let mut ts: Vec<f64> = (1..=halvings).map(|k| 0.5f64.powi(k as i32)).collect(); // fraction of the seam left to the apex
    ts.push(0.0);
    ts.reverse(); // ascending distance from the apex: 0, 2^-n, ..., 1/2
    let mut ps: Vec<f64> = ts.iter().map(|&q| if apex_at_t1 { ed.t1 - q * (ed.t1 - ed.t0) } else { ed.t0 + q * (ed.t1 - ed.t0) }).collect();
    ps.push(if apex_at_t1 { ed.t0 } else { ed.t1 });
    ps.sort_by(|x, y| x.partial_cmp(y).unwrap());
    ps.dedup();
    let mut st = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
    for p in ps.iter_mut() {
        st = st.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        let r = ((st >> 11) as f64 / (1u64 << 53) as f64) * 2.0 - 1.0;
        *p += jitter * r * (1.0 + p.abs());
    }
    // keep the end points exact: the neighbours share them
    let n = ps.len();
    ps[0] = ed.t0;
    ps[n - 1] = ed.t1;
    s.params[seam.idx()] = ps;
    // the rim's interior samples move by the same noise (the end points stay: the neighbours share them)
    for e in body.edge_ids() {
        if e == seam {
            continue;
        }
        let q = &mut s.params[e.idx()];
        let n = q.len();
        for x in q.iter_mut().take(n.saturating_sub(1)).skip(1) {
            st = st.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            *x += jitter * (((st >> 11) as f64 / (1u64 << 53) as f64) * 2.0 - 1.0) * (1.0 + x.abs());
        }
    }
    let m = mesh_face(&body, f, &s.params, &s.virt, &s.ssi, s.cuts[f.idx()], &tol).expect("cone face meshes");
    let key = |i: u32| {
        let p = m.pts[i as usize];
        [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]
    };
    let mut used: HashMap<([u64; 3], [u64; 3]), (usize, f64, f64)> = HashMap::new();
    for t in &m.tris {
        for j in 0..3 {
            let (i0, i1) = (t[j], t[(j + 1) % 3]);
            let (ka, kb) = (key(i0), key(i1));
            if ka == kb {
                continue;
            }
            let (pa, pb) = (m.pts[i0 as usize], m.pts[i1 as usize]);
            let e = if ka < kb { (ka, kb) } else { (kb, ka) };
            let en = used.entry(e).or_insert((0, pa.dist(pb), 0.0));
            en.0 += 1;
            en.2 = pa.y.abs().max(pb.y.abs());
        }
    }
    let open: Vec<f64> = used.values().filter(|&&(n, len, ymax)| n == 1 && len > 1e-9 && ymax > 1e-9).map(|&(_, len, _)| len).collect();
    (open.len(), open.iter().cloned().fold(0.0, f64::max))
}

#[test]
fn seam_sampled_toward_the_apex_has_no_open_edge() {
    let mut bad = vec![];
    for (r, h, rev, ax) in [(1.65, 1.0, false, 1.0), (1.65, 1.0, true, 1.0), (1.65, 1.0, false, -1.0), (1.65, 1.0, true, -1.0), (10.0, 10.0, false, 1.0), (0.5, 1.0, true, -1.0)] {
        for halvings in [5u32, 10, 13, 16, 18] {
            for (jitter, seeds) in [(0.0, 1u64), (1e-16, 4), (1e-14, 4), (1e-12, 4), (1e-10, 4)] {
                for seed in 0..seeds {
                    let (n, longest) = open_edges(r, h, rev, ax, halvings, jitter, seed);
                    if n > 0 {
                        bad.push(format!("cone r{r} h{h} rev {rev} axis {ax} halvings {halvings} jitter {jitter:e} seed {seed}: {n} open edges, longest {longest:.3e}"));
                    }
                }
            }
        }
    }
    assert!(bad.is_empty(), "\n{}", bad.join("\n"));
}
