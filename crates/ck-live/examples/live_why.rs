//! Why two bodies of the same names do not share a structure: `live_why <dir>` over the bodies `live_dump` wrote.
use ck_live::{canon, group};
use ck_topo::codec::{self, R};
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let mut files: Vec<_> = std::fs::read_dir(&a[1]).unwrap().map(|x| x.unwrap().path()).collect();
    files.sort();
    for f in files {
        let z = std::fs::read(&f).unwrap();
        let mut r = R::new(&z);
        let name = r.str().unwrap();
        let mut v = vec![];
        while !r.at_end() {
            let (s, e) = (r.f64().unwrap(), r.str().unwrap());
            let n = r.u32().unwrap() as usize;
            v.push((s, e, codec::decode(r.bytes(n).unwrap()).unwrap()));
        }
        if v.is_empty() { continue }
        let t0 = canon::topo_hash(&v[0].2);
        let raw = group::split(&v[0].2);
        let mut out = std::collections::BTreeMap::<String, usize>::new();
        for x in &v[1..] {
            let why = if canon::topo_hash(&x.2) != t0 { "topology".into() } else if group::split(&x.2).0 == raw.0 { "same".into() } else {
                match canon::align(&v[0].2, &x.2) {
                    None => "no align".into(),
                    Some(b) => {
                        let mut w = vec![];
                        if group::split(&b).0 != raw.0 {
                            for i in 0..b.edges.len() { let (p, q) = (&b.edges[i].curve, &v[0].2.edges[i].curve); if format!("{p:?}").len().abs_diff(format!("{q:?}").len()) > 0 && p.kind() == q.kind() { let mut z = (Vec::new(), Vec::new()); p.push_key(&mut z.0); q.push_key(&mut z.1); if z.0.len() != z.1.len() { w.push(format!("edge {}", p.kind())); } } else if p.kind() != q.kind() { w.push("edge kind".into()) } }
                            for i in 0..b.faces.len() { let mut z = (Vec::new(), Vec::new()); let (p, q) = (&b.faces[i].surface, &v[0].2.faces[i].surface); p.push_key(&mut z.0); q.push_key(&mut z.1); if z.0.len() != z.1.len() { w.push(format!("surface {}", p.kind())); } if b.faces[i].absorbed != v[0].2.faces[i].absorbed { w.push("absorbed".into()) } }
                            for i in 0..b.coedges.len() { let l = |c: &Option<ck_geom::curve2::Curve2>| c.as_ref().map(|c| (c.kind(), match c { ck_geom::curve2::Curve2::BSpline(b) => b.ctrl.len(), _ => 0 })); let (p, q) = (l(&b.coedges[i].pcurve), l(&v[0].2.coedges[i].pcurve)); if p != q { if p.map(|x| x.0) == q.map(|x| x.0) { w.push("pcurve size".into()) } else { w.push(format!("pcurve kind {:?}/{:?}", p.map(|x| x.0), q.map(|x| x.0))) } } }
                            w.sort(); w.dedup(); if w.is_empty() { w.push("other".into()) }
                            w.join(",")
                        } else { "aligned".into() }
                    }
                }
            };
            *out.entry(why).or_default() += 1;
        }
        if out.keys().any(|k| k != "same") { println!("{} {name} {out:?}", f.file_name().unwrap().to_string_lossy()); }
    }
}
