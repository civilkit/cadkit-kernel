//! Time the app's STEP import on files, phase by phase, natively:
//! `cargo run --profile fast -p ck-wasm --example step_import_time -- a.step [b.step ...]`.
//! Phases are the ones `importStep` (engine.rs `import_hook` / `import_imported` / `import_reply`) runs; the whole
//! message is timed too (`STEP_IMPORT_MSG=1`), and the importStep feature's read (`read_parts`, `STEP_IMPORT_FEATURE=1`).
use std::time::Instant;

fn secs(t: Instant) -> f64 {
    t.elapsed().as_secs_f64()
}

fn main() {
    for path in std::env::args().skip(1) {
        let Ok(text) = std::fs::read_to_string(&path) else {
            println!("{path}: unreadable");
            continue;
        };
        println!("{path}");
        if std::env::var("STEP_IMPORT_MSG_ONLY").is_ok() {
            // the app's request alone, in a fresh process (no memo warmed by the phases below)
            ck_wasm::engine::install();
            let msg = ck_json::to_string(&ck_json::Json::Obj(vec![
                ("type".into(), "importStep".into()),
                ("tag".into(), "t".into()),
                ("name".into(), "x".into()),
                ("data".into(), text.as_str().into()),
            ]));
            let body = format!(r#"{{"id":1,"msg":{msg}}}"#);
            let t = Instant::now();
            let out = ck_server::handle(body.as_bytes());
            println!("  importStep msg   {:8.3}s  reply {} bytes", secs(t), out.len());
            if let Ok(d) = std::env::var("STEP_IMPORT_DUMP") {
                let _ = std::fs::write(d, &out);
            }
            continue;
        }
        let t = Instant::now();
        let imp = match ck_io::step::read_step(&text) {
            Ok(i) => i,
            Err(e) => {
                println!("  read_step error {e:?}");
                continue;
            }
        };
        println!("  read_step        {:8.3}s", secs(t));
        let ho = ck_heal::HealOpts::new(1e-4);
        let t = Instant::now();
        let mut b = imp.body.clone();
        ck_topo::region::rebuild_lumps(&mut b);
        let rep = ck_heal::heal_with(&mut b, &ho);
        println!("  heal (info)      {:8.3}s  fixed {} remaining {}", secs(t), rep.fixed.len(), rep.remaining.len());
        let t = Instant::now();
        let r = ck_model::features::import_step::sort_step(imp, None, Some(&ho));
        println!("  sort_step        {:8.3}s  solid faces {} surfaces {}", secs(t), r.sorted.solid.num_faces(), r.sorted.surfaces.len());
        {
            use std::hash::{Hash, Hasher};
            let mut h = std::collections::hash_map::DefaultHasher::new();
            format!("{:?} {:?} {:?}", r.sorted.solid, r.sorted.surfaces, r.sorted.parts).hash(&mut h);
            let mut h2 = std::collections::hash_map::DefaultHasher::new();
            format!("{:?} {:?}", b, rep.remaining).hash(&mut h2);
            println!("  digest sorted {:016x} healed-info {:016x}", h.finish(), h2.finish());
        }
        let t = Instant::now();
        let tess = ck_tess::mesh::tessellate(&r.sorted.solid);
        let mut tris = tess.mesh.tri_face.len();
        for (_, sb) in &r.sorted.surfaces {
            let t = ck_tess::mesh::tessellate(sb);
            tris += t.mesh.tri_face.len();
        }
        println!("  tessellate       {:8.3}s  triangles {tris}", secs(t));
        if std::env::var("STEP_IMPORT_MSG").is_ok() {
            ck_wasm::engine::install();
            let msg = ck_json::to_string(&ck_json::Json::Obj(vec![
                ("type".into(), "importStep".into()),
                ("tag".into(), "t".into()),
                ("name".into(), "x".into()),
                ("data".into(), text.as_str().into()),
            ]));
            let body = format!(r#"{{"id":1,"msg":{msg}}}"#);
            let t = Instant::now();
            let out = ck_server::handle(body.as_bytes());
            println!("  importStep msg   {:8.3}s  reply {} bytes", secs(t), out.len());
        }
        if std::env::var("STEP_IMPORT_FEATURE").is_ok() {
            let t = Instant::now();
            let r = ck_model::features::import_step::read_parts("F1", &text, true);
            println!("  read_parts(heal) {:8.3}s  ok {}", secs(t), r.is_ok());
        }
    }
}
