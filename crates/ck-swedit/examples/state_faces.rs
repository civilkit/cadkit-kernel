//! The faces a feature made on a part file's saved state after it (a research aid): surface kind, area and box.
//!
//!     cargo run --profile fast -p ck-swedit --example state_faces -- <file.sldprt> <feature name>
use ck_swedit::{oracle, Tagged};

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let imp = ck_sldprt::import_sldprt(&std::fs::read(&a[0]).unwrap()).unwrap();
    let t = Tagged::from_import(&imp);
    let f = t.features.iter().find(|f| f.name == a[1]).expect("feature");
    let st = oracle::after(&imp.body, f.id).expect("state");
    let b = &st.body;
    println!("state after {}: volume {:.3} faces {}", a[1], st.volume(), b.num_faces());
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
}
