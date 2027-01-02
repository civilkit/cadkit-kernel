//! The faces a feature made on a part file's saved state after it (a research aid): surface kind, area and box; and the
//! faces that were there before it and lie on another surface after it (what a draft or a moved face did).
//!
//!     cargo run --profile fast -p ck-swedit --example state_faces -- <file.sldprt> <feature name> [<feature name> ...]
use ck_swedit::{oracle, Tagged};

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let imp = ck_sldprt::import_sldprt(&std::fs::read(&a[0]).unwrap()).unwrap();
    let t = Tagged::from_import(&imp);
    for name in &a[1..] {
        let f = t.features.iter().find(|f| f.name == *name).expect("feature");
        let st = oracle::after(&imp.body, f.id).expect("state");
        let b = &st.body;
        println!("state after {}: volume {:.3} faces {}", name, st.volume(), b.num_faces());
        for g in b.face_ids() {
            if !st.tags.get(g.idx()).is_some_and(|v| v.iter().any(|x| x.0 == f.id)) {
                continue;
            }
            let (lo, hi) = b.bbox_of_faces(&[g]);
            println!(
                "{} {} area {:.4} box ({:.2},{:.2},{:.2})..({:.2},{:.2},{:.2})",
                b.face_id_str(g),
                b.face(g).surface.kind(),
                ck_topo::mass::faces_moments(b, &[g], ck_geom::Vec3::ZERO).area,
                lo.x,
                lo.y,
                lo.z,
                hi.x,
                hi.y,
                hi.z
            );
        }
        let Some(was) = oracle::before(&imp.body, f.id) else { continue };
        println!("  before it: volume {:.3} faces {}; its dimensions {:?}", was.volume(), was.body.num_faces(), f.dims.iter().map(|d| (d.name.as_str(), d.value)).collect::<Vec<_>>());
        for g in b.face_ids() {
            let Some(key) = st.keys.get(g.idx()).copied().flatten() else { continue };
            let (now, old) = (st.kinds.get(&key), was.kinds.get(&key));
            if old.is_none() || format!("{now:.6?}") == format!("{old:.6?}") {
                continue;
            }
            let (lo, hi) = b.bbox_of_faces(&[g]);
            println!("  changed {key:?} {now:.5?}\n      from {old:.5?}\n      box ({:.2},{:.2},{:.2})..({:.2},{:.2},{:.2})", lo.x, lo.y, lo.z, hi.x, hi.y, hi.z);
            // (its edges in both solids: the faces across them, by the file's ids, and the ends)
            if std::env::var_os("STATE_EDGES").is_some() {
                let show = |t: &str, x: &oracle::StateBody, g: ck_topo::body::FaceId| {
                    for e in x.body.face_edges(g) {
                        let ed = x.body.edge(e);
                        let (p, q) = (ed.curve.eval(ed.t0), ed.curve.eval(ed.t1));
                        let over: Vec<String> = x.body.edge_faces(e).into_iter().filter(|&h| h != g).map(|h| format!("{:?} {}", x.keys.get(h.idx()).copied().flatten(), x.body.face(h).surface.kind())).collect();
                        println!("      {t} ({:.3},{:.3},{:.3})-({:.3},{:.3},{:.3}) len {:.4} over {}", p.x, p.y, p.z, q.x, q.y, q.z, x.body.edge_length(e), over.join(", "));
                    }
                };
                if let Some(h) = was.body.face_ids().find(|h| was.keys.get(h.idx()).copied().flatten() == Some(key)) {
                    show("was", &was, h);
                }
                show("now", &st, g);
            }
        }
    }
}
