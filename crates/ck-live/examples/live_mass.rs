//! Which faces of a dump leave a polynomial through the samples around them, and what an integral over each costs:
//! `live_mass <file.bin> [6]`. Columns: time (ms), worst distance of volume and area from the course of the so many nearest places.
use ck_topo::codec::{self, R};
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let near: usize = a.get(2).map_or(6, |x| x.parse().unwrap());
    let z = std::fs::read(&a[1]).unwrap();
    let mut r = R::new(&z);
    println!("{}", r.str().unwrap());
    let mut v = vec![];
    while !r.at_end() {
        let (s, _) = (r.f64().unwrap(), r.str().unwrap());
        let n = r.u32().unwrap() as usize;
        v.push((s, codec::decode(r.bytes(n).unwrap()).unwrap()));
    }
    v.sort_by(|x: &(f64, ck_topo::body::Body), y| x.0.total_cmp(&y.0));
    let t = ck_live::canon::topo_hash(&v[v.len() / 2].1);
    v.retain(|x| ck_live::canon::topo_hash(&x.1) == t);
    let about = ck_topo::mass::ref_point_of(&v[0].1);
    let whole = ck_topo::mass::mass_props(&v[0].1);
    println!("{} places, volume {:.6}, area {:.6}", v.len(), whole.volume, whole.area);
    let ids: Vec<String> = v[0].1.face_ids().map(|f| v[0].1.face_id_str(f).to_string()).collect();
    for id in ids {
        let t0 = std::time::Instant::now();
        let m: Vec<(f64, f64, f64)> = v.iter().filter_map(|(s, b)| { let f = b.find_face(&id)?; let m = ck_topo::mass::faces_moments(b, &[f], about); Some((*s, m.volume, m.area)) }).collect();
        let ms = t0.elapsed().as_secs_f64() * 1e3 / m.len().max(1) as f64;
        let mut off = (0f64, 0f64);
        for i in 0..m.len() {
            let mut k: Vec<usize> = (0..m.len()).filter(|&j| j != i).collect();
            k.sort_by(|&x, &y| (m[x].0 - m[i].0).abs().total_cmp(&(m[y].0 - m[i].0).abs()));
            k.truncate(near);
            // (only between samples)
            if !k.iter().any(|&j| m[j].0 < m[i].0) || !k.iter().any(|&j| m[j].0 > m[i].0) { continue }
            let w = ck_live::interp::weights(&k.iter().map(|&j| m[j].0).collect::<Vec<_>>(), m[i].0);
            let p = k.iter().zip(&w).fold((0.0, 0.0), |a, (&j, w)| (a.0 + m[j].1 * w, a.1 + m[j].2 * w));
            off = (off.0.max((p.0 - m[i].1).abs()), off.1.max((p.1 - m[i].2).abs()));
        }
        if ms > 0.3 || off.0 > 1e-7 * whole.volume || off.1 > 1e-7 * whole.area {
            println!("{ms:8.2} ms  {:8.1e} {:8.1e}  {id} {}", off.0 / whole.volume, off.1 / whole.area, v[0].1.face(v[0].1.find_face(&id).unwrap()).surface.kind());
        }
    }
}
