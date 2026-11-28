//! Tessellate an imported part and list the faces the mesh failed on / noted, plus the TESSELLATION_OPEN issues:
//!
//!     cargo run --profile fast -p ck-sldprt --example mesh_diag -- <file.sldprt> [...]

fn main() {
    for a in std::env::args().skip(1) {
        let Ok(bytes) = std::fs::read(&a) else { continue };
        let imp = match ck_sldprt::import_sldprt(&bytes) {
            Ok(i) => i,
            Err(e) => {
                println!("not imported: {} {}", e.code, e.message);
                continue;
            }
        };
        let b = &imp.body;
        println!("faces {} lumps {}", b.num_faces(), b.num_lumps());
        let tess = ck_tess::mesh::tessellate(b);
        let m = &tess.mesh;
        println!("failed {:?}", m.failed);
        for (i, w) in m.failed.iter().zip(&m.failed_why) {
            println!("  failed face {i}: {w}");
        }
        for (i, n) in &m.notes {
            println!("  note face {i}: {n}");
        }
        // the mesh's enclosed volume (signed, from the triangles) against the B-rep's mass integral
        {
            let mut vol = 0.0f64;
            for t in 0..m.tri_face.len() {
                let p = &m.positions[9 * t..9 * t + 9];
                let a = [p[0] as f64, p[1] as f64, p[2] as f64];
                let bb = [p[3] as f64, p[4] as f64, p[5] as f64];
                let c = [p[6] as f64, p[7] as f64, p[8] as f64];
                vol += (a[0] * (bb[1] * c[2] - bb[2] * c[1]) - a[1] * (bb[0] * c[2] - bb[2] * c[0]) + a[2] * (bb[0] * c[1] - bb[1] * c[0])) / 6.0;
            }
            let brep = ck_topo::mass::mass_props(b).volume;
            println!("volume brep {brep:.6} mesh {vol:.6} relative difference {:.3e}", (vol - brep).abs() / brep.abs().max(1e-300));
        }
        let ids: Vec<_> = b.face_ids().collect();
        // per face: the divergence-theorem volume share of the B-rep face against the one the mesh triangles of that face give
        if std::env::var("VOL_FACES").is_ok() {
            let mut share = vec![0.0f64; ids.len()];
            for (t, &fi) in m.tri_face.iter().enumerate() {
                let p = &m.positions[9 * t..9 * t + 9];
                let a = [p[0] as f64, p[1] as f64, p[2] as f64];
                let bb = [p[3] as f64, p[4] as f64, p[5] as f64];
                let c = [p[6] as f64, p[7] as f64, p[8] as f64];
                if let Some(s) = share.get_mut(fi as usize) {
                    *s += (a[0] * (bb[1] * c[2] - bb[2] * c[1]) - a[1] * (bb[0] * c[2] - bb[2] * c[0]) + a[2] * (bb[0] * c[1] - bb[1] * c[0])) / 6.0;
                }
            }
            for (i, &id) in ids.iter().enumerate() {
                let brep = ck_topo::mass::face_integral::<1>(b, id, 1, &|p, n| [p.dot(n) / 3.0])[0];
                if (brep - share[i]).abs() > 1e-3 * (1.0 + brep.abs()) {
                    println!("  VOLSHARE face {i} {}: brep {brep:.4} mesh {:.4} diff {:.4}", b.face(id).name.id(), share[i], share[i] - brep);
                }
            }
        }
        for i in ck_check::tessellation::check_mesh_why(b, &m.positions, &m.tri_face, &m.failed, &m.failed_why) {
            println!("  ISSUE {} {} {}", i.code, i.entity, i.detail);
        }
        if let Ok(list) = std::env::var("AREA_FACES") {
            for w in list.split(',') {
                let i: usize = w.parse().unwrap();
                let id = ids[i];
                let exact = ck_topo::mass::face_integral::<1>(b, id, 1, &|_, n| [n.len()])[0].abs();
                let mut ma = 0.0;
                let mut lo = [f64::MAX; 3];
                let mut hi = [f64::MIN; 3];
                for (t, &fi) in m.tri_face.iter().enumerate() {
                    if fi as usize != i { continue; }
                    let p = &m.positions[9 * t..9 * t + 9];
                    for k in 0..3 { for c in 0..3 { lo[c] = lo[c].min(p[3*k+c] as f64); hi[c] = hi[c].max(p[3*k+c] as f64); } }
                    let u = [(p[3]-p[0]) as f64, (p[4]-p[1]) as f64, (p[5]-p[2]) as f64];
                    let w = [(p[6]-p[0]) as f64, (p[7]-p[1]) as f64, (p[8]-p[2]) as f64];
                    ma += 0.5 * ((u[1]*w[2]-u[2]*w[1]).powi(2) + (u[2]*w[0]-u[0]*w[2]).powi(2) + (u[0]*w[1]-u[1]*w[0]).powi(2)).sqrt();
                }
                let mut areas: Vec<f64> = vec![];
                for (t, &fi) in m.tri_face.iter().enumerate() {
                    if fi as usize != i { continue; }
                    let p = &m.positions[9 * t..9 * t + 9];
                    let u = [(p[3]-p[0]) as f64, (p[4]-p[1]) as f64, (p[5]-p[2]) as f64];
                    let w = [(p[6]-p[0]) as f64, (p[7]-p[1]) as f64, (p[8]-p[2]) as f64];
                    areas.push(0.5 * ((u[1]*w[2]-u[2]*w[1]).powi(2) + (u[2]*w[0]-u[0]*w[2]).powi(2) + (u[0]*w[1]-u[1]*w[0]).powi(2)).sqrt());
                }
                areas.sort_by(|a, b| b.partial_cmp(a).unwrap());
                println!("  tris {} largest {:.3?}", areas.len(), &areas[..areas.len().min(6)]);
                println!("  AREA face {i}: exact {exact:.4} mesh {ma:.4} bbox {lo:.3?} {hi:.3?}");
            }
        }
        for &f in &m.failed {
            if let Some(&id) = ids.get(f) {
                let fc = b.face(id);
                println!("  face {f}: {:?} loops {} sense {}", fc.surface, fc.loops.len(), fc.sense);
                for &l in &fc.loops {
                    for &c in &b.lp(l).coedges {
                        let (t0, t1) = b.coedge_params(c);
                        let uv: Vec<String> = (0..=4).map(|k| { let t = t0 + (t1 - t0) * k as f64 / 4.0; let q = b.coedge_uv(c, t, None); format!("({:.4},{:.4})", q.x, q.y) }).collect();
                        println!("    coedge rev {} pc {} params {t0:.4}..{t1:.4} uv {}", b.coedge(c).rev, b.coedge(c).pcurve.is_some(), uv.join(" "));
                    }
                }
            }
        }
    }
}
