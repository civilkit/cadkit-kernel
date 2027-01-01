//! Where the time of taking a sample goes, stage by stage: `live_import <dir>...` over the bodies `live_dump` wrote.
use ck_live::{canon, conform, group, settle, skin::Skin, Path};
use ck_topo::codec::{self, R};
use std::rc::Rc;
use std::time::Instant;
fn main() {
    let mut all: std::collections::BTreeMap<&str, Vec<f64>> = Default::default();
    let mut put = |k, t: Instant| all.entry(k).or_default().push(t.elapsed().as_secs_f64() * 1e3);
    for f in std::env::args().skip(1).flat_map(|d| std::fs::read_dir(d).unwrap()).map(|f| f.unwrap().path()).filter(|f| f.extension().map_or(false, |x| x == "bin")) {
        let z = std::fs::read(&f).unwrap();
        let mut r = R::new(&z);
        if r.str().is_err() {
            continue;
        }
        let (mut p, mut k) = (Path::default(), 0);
        while !r.at_end() && k < 6 {
            let (s, e) = (r.f64().unwrap(), r.str().unwrap());
            let n = r.u32().unwrap() as usize;
            let raw = r.bytes(n).unwrap();
            let t = Instant::now();
            let b = Rc::new(codec::decode(raw).unwrap());
            put("1 decode", t);
            let t = Instant::now();
            canon::topo_hash(&b);
            put("2 topo hash", t);
            let mass = ck_topo::mass::mass_props(&b);
            if k == 0 {
                let t = Instant::now();
                let free = conform::find(&b);
                let c = conform::canonical(&b, &free, None);
                put("n1 first: curves", t);
                let c = c.unwrap_or_else(|| (*b).clone());
                let t = Instant::now();
                Skin::new(&c);
                put("n2 first: skin", t);
            } else {
                let g = &p.groups[0];
                let t = Instant::now();
                let a = canon::align(&g.cols[0].body, &b);
                put("a1 align", t);
                if let Some(a) = a {
                    let t = Instant::now();
                    let c = conform::canonical(&a, &g.free, Some(&g.cols[0].body));
                    put("a2 curves", t);
                    if let Some(mut c) = c {
                        let t = Instant::now();
                        settle::branches(&g.cols[0].body, &mut c);
                        put("a3 branches", t);
                        let t = Instant::now();
                        group::split(&c);
                        put("a4 split", t);
                        let t = Instant::now();
                        g.skin.lay(&c);
                        put("a5 lay", t);
                    }
                }
            }
            let t = Instant::now();
            p.add_measured(s, b, &e, Some((mass.volume, mass.area)));
            put(if k == 0 { "s1 add first" } else { "s2 add more" }, t);
            if k > 0 {
                let g = &p.groups[0];
                let bodies: Vec<_> = g.cols.iter().map(|c| &*c.body).collect();
                let pts: Vec<_> = g.cols.iter().map(|c| &c.laid.pts[..]).collect();
                let xs: Vec<f64> = g.cols.iter().map(|c| c.s).collect();
                let t = Instant::now();
                settle::Bent::new(&g.skin, &mut g.slide.clone(), &xs, &bodies, &pts);
                put("a6 bent", t);
                let t = Instant::now();
                p.frame(0.31, true, None, false);
                put("f1 next frame", t);
                let t = Instant::now();
                p.frame(0.312, true, None, false);
                put("f2 frame after", t);
                let t = Instant::now();
                p.frame(0.3, false, None, true);
                put("f3 with volume", t);
                let t = Instant::now();
                p.need(0.0, 1.0, 0.31);
                put("f4 need", t);
            }
            k += 1;
        }
    }
    for (k, mut v) in all {
        v.sort_by(f64::total_cmp);
        let q = |p: f64| v[((v.len() - 1) as f64 * p) as usize];
        println!("{k:18} n={:5} p50={:7.2} p90={:7.2} p99={:7.2} mean={:7.2}", v.len(), q(0.5), q(0.9), q(0.99), v.iter().sum::<f64>() / v.len() as f64);
    }
}
