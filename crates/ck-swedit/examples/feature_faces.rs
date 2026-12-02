//! Per file: the feature list (id, kind, name, dimensions) and, per feature, the faces it left on the file's solid
//! (surface, area, every tag), then the faces with no tag (no files are part of the repository):
//!
//!     cargo run --profile fast -p ck-swedit --example feature_faces -- <file> [...]
use ck_recog::model::Model;
use ck_swedit::Tagged;

fn main() {
    for a in std::env::args().skip(1) {
        let Ok(bytes) = std::fs::read(&a) else { continue };
        let imp = match ck_sldprt::import_sldprt(&bytes) {
            Ok(i) => i,
            Err(e) => {
                println!("import {}", e.code);
                continue;
            }
        };
        let t = Tagged::from_import(&imp);
        let m = Model::new(t.body);
        println!("faces {} parts {} sheets {} face tags {} lumps {}", t.body.num_faces(), imp.parts.len(), imp.sheets, imp.face_tags.len(), t.body.lump_ids().count());
        for n in &imp.notes {
            println!("note: {n}");
        }
        for f in t.features {
            let fs: Vec<_> = m.faces.iter().copied().filter(|g| t.tags.get(g.idx()).is_some_and(|v| v.iter().any(|x| x.0 == f.id))).collect();
            println!("{} [{}] {} faces {} dims {:?}", f.id, f.kind, f.name, fs.len(), f.dims);
            for g in fs {
                println!("    {} area {:.4} tags {:?} {:?}", t.body.face_id_str(g), m.area(g), t.tags[g.idx()], m.kind(g));
            }
        }
        let listed: std::collections::HashSet<i64> = t.features.iter().map(|f| f.id).collect();
        for &g in &m.faces {
            let tg = &t.tags[g.idx()];
            if tg.is_empty() || tg.iter().any(|x| !listed.contains(&x.0)) {
                println!("  unlisted {} area {:.4} tags {:?} {:?}", t.body.face_id_str(g), m.area(g), tg, m.kind(g));
            }
        }
    }
}
