//! What two bodies of a dump differ in: `live_two <file.bin> <s> <s>` (faces by name with their areas, edges by kind, the shortest ones).
use ck_topo::body::Body;
use ck_topo::codec::{self, R};
use std::collections::BTreeMap;
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let z = std::fs::read(&a[1]).unwrap();
    let mut r = R::new(&z);
    println!("{}", r.str().unwrap());
    let mut all: Vec<(f64, Body)> = vec![];
    while !r.at_end() {
        let (s, _) = (r.f64().unwrap(), r.str().unwrap());
        let n = r.u32().unwrap() as usize;
        let b = r.bytes(n).unwrap();
        all.push((s, codec::decode(b).unwrap()));
    }
    let area = |b: &Body, f| ck_topo::mass::faces_moments(b, &[f], ck_geom::Vec3::ZERO).area;
    let tell = |k: usize| {
        let s: f64 = a[k].parse().unwrap();
        let (s, b) = all.iter().min_by(|x, y| (x.0 - s).abs().total_cmp(&(y.0 - s).abs())).unwrap();
        println!("s={s} faces {} edges {} vertices {}", b.face_ids().count(), b.edge_ids().count(), b.vertex_ids().count());
        let len = |e| { let e = b.edge(e); (0..32).map(|i| { let t = |i: usize| e.t0 + (e.t1 - e.t0) * i as f64 / 32.0; e.curve.eval(t(i)).dist(e.curve.eval(t(i + 1))) }).sum::<f64>() };
        let mut es: Vec<_> = b.edge_ids().map(|e| { let mut n: Vec<String> = b.edge_faces(e).iter().map(|f| b.face_id_str(*f)).collect(); n.sort(); (format!("{} {}", b.edge(e).curve.kind(), n.join(" | ")), len(e)) }).collect();
        es.sort_by(|x, y| x.1.total_cmp(&y.1));
        es.iter().take(4).for_each(|e| println!("   short edge {:.2e} {}", e.1, e.0));
        let mut m = BTreeMap::<String, Vec<f64>>::new();
        b.face_ids().for_each(|f| m.entry("face ".to_string() + &b.face_id_str(f)).or_default().push(area(b, f)));
        es.into_iter().for_each(|e| m.entry("edge ".to_string() + &e.0).or_default().push(e.1));
        m
    };
    let (x, y) = (tell(2), tell(3));
    let keys: std::collections::BTreeSet<_> = x.keys().chain(y.keys()).collect();
    for k in keys {
        let n = |m: &BTreeMap<String, Vec<f64>>| m.get(k).cloned().unwrap_or_default();
        if n(&x).len() != n(&y).len() { println!("  {k}: {:?} against {:?}", n(&x), n(&y)) }
    }
}
