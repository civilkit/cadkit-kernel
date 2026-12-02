//! Dumps the faces a `VarFillet` feature (or `KIND=<feature type>`) of a `.sldprt` file left in the stored body:
//! dimensions, faces, their neighbours, and the radius law of each strip: the strip's surface is sampled and the
//! radius of the section circle through every sample solved (centre at distance r from the two support planes, in
//! the plane normal to their line), printed against the position along the edge. `LAW_DIR=<dir>` also writes the
//! raw (t, r) samples, one file per strip. Written for NIST FTC 07 (see an internal design note):
//! the supports are the plane neighbours whose normal is not near the part's y axis (its end faces are).
//!
//!     cargo run --release -p ck-swedit --example vf_diag -- <file>
use ck_recog::model::{Kind, Model};
use ck_swedit::Tagged;

fn main() {
    let a = std::env::args().nth(1).expect("file");
    let bytes = std::fs::read(&a).expect("read");
    let imp = ck_sldprt::import_sldprt(&bytes).expect("import");
    let t = Tagged::from_import(&imp);
    let m = Model::new(&imp.body);
    let want = std::env::var("KIND").unwrap_or_else(|_| "VarFillet".into());
    for f in t.features.iter().filter(|f| f.kind == want) {
        println!("== {} id {} dims {:?}", f.name, f.id, f.dims);
        let own: Vec<_> = m.faces.iter().copied().filter(|g| t.tags[g.idx()].iter().any(|x| x.0 == f.id)).collect();
        for &g in &own {
            println!("  face {} {:?} area {:.4} tags {:?}", imp.body.face_id_str(g), m.kind(g), m.area(g), t.tags[g.idx()]);
            for e in m.edges(g) {
                let o = m.across(e, g);
                let (p0, p1) = (m.p0(e), m.p1(e));
                println!(
                    "    edge len {:.4} {:?} -> {:?} across {} {:?}",
                    imp.body.edge_length(e),
                    p0,
                    p1,
                    o.map(|x| imp.body.face_id_str(x)).unwrap_or_default(),
                    o.map(|x| m.kind(x).clone())
                );
            }
            // radius law: the two plane neighbours are the supports; sample the surface and solve the circle of the
            // section through each point (centre at distance r from both planes in the plane normal to the edge)
            let planes: Vec<(ck_geom::Vec3, f64)> = m
                .edges(g)
                .into_iter()
                .filter_map(|e| m.across(e, g))
                .filter_map(|x| match m.kind(x) {
                    Kind::Plane { n, d } if n.y.abs() < 0.5 => Some((*n, *d)),
                    _ => None,
                })
                .collect();
            if planes.len() != 2 {
                continue;
            }
            let ((na, da), (nb, db)) = (planes[0], planes[1]);
            let d = na.cross(nb);
            let o = (nb.cross(d) * da + d.cross(na) * db) / d.len2();
            let dir = d.normalize();
            let mv = -(na + nb) / (1.0 + na.dot(nb));
            let sf = &imp.body.face(g).surface;
            let ((u0, u1), (v0, v1)) = sf.domain();
            let mut rows: Vec<(f64, f64)> = vec![];
            for i in 1..10 {
                for j in 0..=400 {
                    let p = sf.eval(u0 + (u1 - u0) * i as f64 / 10.0, v0 + (v1 - v0) * j as f64 / 400.0);
                    let t = (p - o).dot(dir);
                    let q = (p - o) - dir * t;
                    // |q - r m|^2 = r^2
                    let (a2, b1, c0) = (mv.len2() - 1.0, -2.0 * q.dot(mv), q.len2());
                    let disc = b1 * b1 - 4.0 * a2 * c0;
                    if disc < 0.0 {
                        continue;
                    }
                    let rs = [(-b1 + disc.sqrt()) / (2.0 * a2), (-b1 - disc.sqrt()) / (2.0 * a2)];
                    if let Some(r) = rs.iter().copied().filter(|r| *r > 0.0 && (q - mv * *r).dot(-mv) > 0.0).next() {
                        rows.push((t, r));
                    }
                }
            }
            rows.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap());
            let (t0, t1) = (rows.first().unwrap().0, rows.last().unwrap().0);
            let mut line = String::new();
            for k in 0..=8 {
                let tk = t0 + (t1 - t0) * k as f64 / 8.0;
                let near: Vec<f64> = rows.iter().filter(|x| (x.0 - tk).abs() < 0.03 * (t1 - t0)).map(|x| x.1).collect();
                if !near.is_empty() {
                    line.push_str(&format!(" {:.3}:{:.5}", (tk - t0) / (t1 - t0), near.iter().sum::<f64>() / near.len() as f64));
                }
            }
            if let Ok(dir_out) = std::env::var("LAW_DIR") {
                let body: String = rows.iter().map(|x| format!("{} {}\n", x.0, x.1)).collect();
                let ends: Vec<f64> = m.edges(g).into_iter().flat_map(|e| [m.p0(e), m.p1(e)]).map(|p| (p - o).dot(dir)).collect();
                std::fs::write(format!("{dir_out}/{}_{}.txt", f.name, imp.body.face_id_str(g)), format!("# angle {} ends {:?}\n{body}", na.dot(nb).clamp(-1.0, 1.0).acos().to_degrees(), ends)).unwrap();
            }
            println!("    law (t along edge 0..1 : r mm; t0 {t0:.4} t1 {t1:.4}, angle {:.3} deg):{line}", na.dot(nb).clamp(-1.0, 1.0).acos().to_degrees());
        }
    }
}
