//! The part document of a history, regenerated whole (with the file in its `blobs`, so every `importBody` reads it),
//! against the file's solid: bodies, faces, volume and regen errors (no files are part of the repository):
//!
//!     cargo run --profile fast -p ck-swedit --example regen_check -- <file> [...]
use ck_swedit::{prefix::regen_part, rebuild_history, Tagged};

fn main() {
    for (k, a) in std::env::args().skip(1).enumerate() {
        let Ok(bytes) = std::fs::read(&a) else { continue };
        let Ok(imp) = ck_sldprt::import_sldprt(&bytes) else { continue };
        let t = Tagged::from_import(&imp);
        let out = rebuild_history(&t);
        let part = out.part_json(Some(&bytes));
        let (fv, ff, fl) = (ck_topo::mass::mass_props(&imp.body).volume, imp.body.num_faces(), imp.body.lump_ids().count());
        match regen_part(&part) {
            Ok((Some(b), errs)) => {
                let v = ck_topo::mass::mass_props(&b).volume;
                let issues = ck_check::validate(&b, 1e-6).len();
                println!("file {}: complete {} features {}; file bodies {fl} faces {ff} volume {fv:.6}; regenerated bodies {} faces {} volume {v:.6} (rel {:.2e}) validator issues {issues} regen errors {errs:?}", k + 1, out.fallback.is_none() && (out.exact() || out.close()), out.features.len(), b.lump_ids().count(), b.num_faces(), (v - fv).abs() / fv.abs().max(1e-12));
            }
            Ok((None, errs)) => println!("file {}: no body; regen errors {errs:?}", k + 1),
            Err(e) => println!("file {}: {e}", k + 1),
        }
    }
}
