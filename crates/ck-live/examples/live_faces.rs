//! Faces whose area differs between two built bodies of a dump: `live_faces <file.bin> <i> <j>`.
use ck_topo::body::Body;
use ck_topo::codec::{self, R};
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let z = std::fs::read(&a[1]).unwrap();
    let mut r = R::new(&z);
    println!("{}", r.str().unwrap());
    let mut v: Vec<(f64, Body)> = vec![];
    while !r.at_end() {
        let (s, _) = (r.f64().unwrap(), r.str().unwrap());
        let n = r.u32().unwrap() as usize;
        v.push((s, codec::decode(r.bytes(n).unwrap()).unwrap()));
    }
    let (x, y) = (&v[a[2].parse::<usize>().unwrap()], &v[a[3].parse::<usize>().unwrap()]);
    println!("s={} and s={}", x.0, y.0);
    let fine = |b: &Body| {
        let t = ck_tess::mesh::tessellate_with(b, &ck_tess::mesh::export_tol(b, None, Some(1e-4)).unwrap().0);
        let v = |p: ck_geom::Vec3, q: ck_geom::Vec3, r: ck_geom::Vec3| (q - p).cross(r - p).len() * 0.5;
        t.faces.iter().map(|m| m.as_ref().map_or(0.0, |m| m.tris.iter().map(|t| v(m.pts[t[0] as usize], m.pts[t[1] as usize], m.pts[t[2] as usize])).sum::<f64>())).collect::<Vec<_>>()
    };
    println!("fine mesh areas {:?}\n                {:?}", fine(&x.1), fine(&y.1));
    println!("exact           {:?}", x.1.face_ids().map(|f| ck_topo::mass::faces_moments(&x.1, &[f], ck_geom::Vec3::ZERO).area).collect::<Vec<_>>());
    for f in x.1.face_ids() {
        let id = x.1.face_id_str(f);
        let m = ck_topo::mass::faces_moments(&x.1, &[f], ck_geom::Vec3::ZERO);
        for g in y.1.face_ids().filter(|g| y.1.face_id_str(*g) == id) {
            let n = ck_topo::mass::faces_moments(&y.1, &[g], ck_geom::Vec3::ZERO);
            println!("{id} {} edges {} {} area {:.9} {:.9} volume {:.9} {:.9}", x.1.face(f).surface.kind(), x.1.face_edges(f).len(), y.1.face_edges(g).len(), m.area, n.area, m.volume, n.volume);
        }
    }
    for (s, b) in [x, y] {
        println!("s={s}: edges off their faces");
        for e in b.edge_ids() {
            let ed = b.edge(e);
            let d = (0..=40).map(|k| ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / 40.0)).map(|p| b.edge_faces(e).iter().map(|f| b.face(*f).surface.closest_point(p).2.dist(p)).fold(0.0, f64::max)).fold(0.0, f64::max);
            for c in b.edge_coedges(e) {
                let q = |t: f64| b.coedge(c).pcurve.as_ref().map(|q| q.eval(t)).map_or(0.0, |q| b.face(b.coedge_face(c)).surface.eval(q.x, q.y).dist(ed.curve.eval(t)));
                let d = (0..=40).map(|k| q(ed.t0 + (ed.t1 - ed.t0) * k as f64 / 40.0)).fold(0.0, f64::max);
                if d > 1e-6 {
                    println!("  trim of {} on {} {d:.1e}, {} other faces {:?}", ed.curve.kind(), b.face_id_str(b.coedge_face(c)), b.edge_faces(e).len(), b.edge_faces(e).iter().map(|f| b.face_id_str(*f)).collect::<Vec<_>>());
                }
            }
            if d > 1e-6 {
                println!("  {} {:?} {d:.1e}", ed.curve.kind(), b.edge_faces(e).iter().map(|f| b.face_id_str(*f)).collect::<Vec<_>>());
            }
        }
    }
}
