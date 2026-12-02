//! Probe (env-gated, silent without `CK_F3D_FILE`): why the design bodies of one file are not solids, finding by finding.
//! `CK_F3D_FILE=<path>`; prints each body that is not a valid solid with its reasons (codes, entities, messages).

use ck_asm::import::{ImportOptions, import_f3d};

#[test]
fn why_the_bodies_of_one_file_are_not_solids() {
    let Ok(path) = std::env::var("CK_F3D_FILE") else {
        eprintln!("skipped: CK_F3D_FILE is not set");
        return;
    };
    let bytes = std::fs::read(&path).expect("reads the file");
    let imp = import_f3d(&bytes, &ImportOptions::default()).expect("imports");
    let sorted = imp.sort();
    if std::env::var("CK_F3D_LIST").is_ok() {
        // every design body: blob, record, outcome, volume
        let r = ck_topo::mass::ref_point_of(&imp.body);
        for (ib, p) in imp.bodies.iter().zip(&sorted.parts) {
            let faces: Vec<_> = ib.lumps.iter().flat_map(|&l| ck_topo::mass::lump_faces(&imp.body, l)).collect();
            let v = ck_topo::mass::faces_moments(&imp.body, &faces, r).volume;
            eprintln!("LIST {} blob {} ({}) record {} {:?} faces {} volume {v:.3}", ib.label, ib.blob, imp.blobs[ib.blob].entry.rsplit('/').next().unwrap_or(""), ib.record, p.outcome, ib.faces_total);
        }
    }
    for (ib, p) in imp.bodies.iter().zip(&sorted.parts) {
        if p.outcome == ck_heal::honest::Outcome::Solid {
            continue;
        }
        eprintln!("BODY {} {:?} {}/{} faces, tolerances set {}, over {}, splits {}", ib.label, p.outcome, ib.faces_built, ib.faces_total, ib.tolerances_set, ib.over_tolerance, ib.splits);
        for r in p.reasons.iter().take(8) {
            eprintln!("  {} {:?}: {}", r.code, r.faces.iter().take(6).collect::<Vec<_>>(), r.message.chars().take(300).collect::<String>());
        }
        for s in ib.skipped.iter().take(6) {
            eprintln!("  skipped f{}: {} {}", s.face, s.code, s.message);
        }
        let mut kinds = std::collections::BTreeMap::new();
        for &l in &ib.lumps {
            for f in ck_topo::mass::lump_faces(&imp.body, l) {
                *kinds.entry(imp.body.face(f).surface.kind()).or_insert(0) += 1;
            }
        }
        eprintln!("  built faces by kind {kinds:?}");
        // the file's own edge and vertex tolerances of the body (mm)
        if let Ok(blobs) = ck_asm::container::read_blobs(&bytes)
            && let Some(blob) = blobs.iter().find(|b| imp.blobs[ib.blob].entry == b.entry)
            && let Ok(r) = ck_asm::read_blob(&blob.entry, &blob.data, &Default::default())
            && let Some(cb) = r.bodies.iter().find(|c| c.record == ib.record)
        {
            let et: Vec<f64> = cb.body.edges.iter().map(|e| e.tolerance).filter(|t| *t > 0.0).collect();
            let vt: Vec<f64> = cb.body.vertices.iter().map(|v| v.tolerance).filter(|t| *t > 0.0).collect();
            eprintln!("  file tolerances: {} edges (max {:.4} mm), {} vertices (max {:.4} mm)", et.len(), et.iter().fold(0.0f64, |a, b| a.max(*b)), vt.len(), vt.iter().fold(0.0f64, |a, b| a.max(*b)));
        }
        // the validator's findings in full
        let faces: Vec<_> = ib.lumps.iter().flat_map(|&l| ck_topo::mass::lump_faces(&imp.body, l)).collect();
        let sub = ck_heal::honest::extract_faces(&imp.body, &faces);
        for i in ck_check::validate_cap(&sub, 1e-6, ck_check::DEFAULT_TOL_CAP).iter().take(12) {
            eprintln!("  issue {} {} {}", i.code, i.entity.chars().take(120).collect::<String>(), i.detail.chars().take(200).collect::<String>());
        }
        // edges of more than two faces: what they are
        for e in imp.body.edge_ids() {
            let fs = imp.body.edge_faces(e);
            if fs.len() > 2 && fs.iter().all(|f| ib.lumps.iter().any(|&l| ck_topo::mass::lump_faces(&imp.body, l).contains(f))) {
                let ed = imp.body.edge(e);
                let (a, b) = (imp.body.vertices[ed.v0.idx()].p, imp.body.vertices[ed.v1.idx()].p);
                eprintln!("  edge {e:?} {} t {:.4}..{:.4} from {a:?} to {b:?}, faces {:?}", ed.curve.kind(), ed.t0, ed.t1, fs.iter().map(|f| (imp.body.face_id_str(*f), imp.body.face(*f).surface.kind())).collect::<Vec<_>>());
            }
        }
    }
}
