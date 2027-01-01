//! Where a blended edge leaves its faces: `live_diff <file.bin> <s>` against the bodies `live_dump` wrote.
use ck_live::{check::edge_slack, Path};
use ck_topo::codec::{self, R};
use std::rc::Rc;
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let z = std::fs::read(&a[1]).unwrap();
    let mut r = R::new(&z);
    println!("{}", r.str().unwrap());
    let mut p = Path::default();
    let mut k = 0;
    while !r.at_end() {
        let (s, e) = (r.f64().unwrap(), r.str().unwrap());
        let n = r.u32().unwrap() as usize;
        let b = codec::decode(r.bytes(n).unwrap()).unwrap();
        if k < 3 || (s == 0.25 || s == 0.75) && a.len() > 3 {
            p.add(s, Rc::new(b), &e);
        }
        k += 1;
    }
    let s: f64 = a[2].parse().unwrap();
    let f = p.frame(s, true, None, false);
    println!("proven={} err={} why={:?} groups={}", f.proven, f.err, f.why, p.groups.len());
    let g = &p.groups[f.group];
    let b = f.body.unwrap();
    // the points that move least like a polynomial
    let xs: Vec<f64> = g.cols.iter().map(|c| c.s).collect();
    let cs = ck_live::interp::dd_coeffs(&xs);
    let mut v: Vec<(f64, usize)> = (0..g.skin.num_pts).filter(|&i| !g.slide[i]).map(|i| (cs.iter().zip(&g.cols).fold(ck_geom::Vec3::ZERO, |a, (c, k)| a + k.laid.pts[i] * *c).len(), i)).collect();
    v.sort_by(|a, b| b.0.total_cmp(&a.0));
    for (d, i) in v.iter().take(5) {
        let e = b.edge_ids().find(|e| { let p = g.skin.edge_pt[e.idx()] as usize; (p..p + g.skin.frac[e.idx()].len()).contains(i) });
        let around: Vec<String> = b.edge_ids().filter(|e| b.edge(*e).v0.idx() == *i || b.edge(*e).v1.idx() == *i).flat_map(|e| b.edge_faces(e)).map(|f| format!("{}:{}", b.face_id_str(f), b.face(f).surface.kind())).collect::<std::collections::BTreeSet<_>>().into_iter().collect();
        println!("dd {d:.2e} point {i} {} slack@samples {:?} around {around:?}", match e { Some(e) => format!("edge {} {} faces {:?} v {}={}", e.idx(), b.edge(e).curve.kind(), b.edge_faces(e).iter().map(|f| b.face_id_str(*f)).collect::<Vec<_>>(), b.edge(e).v0.idx(), b.edge(e).v1.idx()), None if *i < b.vertices.len() => "vertex".into(), None => "inside".into() }, e.map(|e| g.cols.iter().map(|c| format!("{:.0e}", edge_slack(&c.body, e))).collect::<Vec<_>>()));
    }
    let mut left = a.get(4).map_or(2, |x| x.parse().unwrap());
    for e in b.edge_ids() {
        let d = edge_slack(&b, e);
        let m = g.cols.iter().map(|c| edge_slack(&c.body, e)).fold(0.0, f64::max);
        if d > 2.0 * m + 1e-6 && left > 0 {
            left -= 1;
            println!("edge {} slack {d:.3e} (samples {m:.1e}) free={}", e.idx(), g.free.iter().any(|f| f.e == e));
            let show = |b: &ck_topo::body::Body| { let ed = b.edge(e); let t = |x: String| x.chars().take(330).collect::<String>(); println!("   {:.6} {:.6} {}", ed.t0, ed.t1, t(format!("{:?}", ed.curve))); for c in b.edge_coedges(e) { println!("      pc {}\n         on {}", t(format!("{:?}", b.coedge(c).pcurve)), t(format!("{:?}", b.face(b.coedge_face(c)).surface))); } };
            for c in &g.cols { println!("  s={}", c.s); show(&c.body); }
            println!("  blended"); show(&b);
        }
    }
}
