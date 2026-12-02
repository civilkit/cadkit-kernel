//! Why a part that starts with imported bodies gets no history: per file, the faces with no tag, the faces tagged by a
//! listed feature other than the imported ones, the validator's first issues and whether the start body exists.
//!
//!     cargo run --profile fast -p ck-swedit --example imported_diag -- <file> [<file> ...]
use ck_swedit::{imported, Tagged};
use std::collections::{BTreeMap, HashSet};

fn main() {
    for a in std::env::args().skip(1) {
        let Ok(bytes) = std::fs::read(&a) else { continue };
        let name = std::path::Path::new(&a).file_name().unwrap().to_string_lossy().to_string();
        let imp = match ck_sldprt::import_sldprt(&bytes) {
            Ok(i) => i,
            Err(e) => {
                println!("{name}: import {}", e.code);
                continue;
            }
        };
        let t = Tagged::from_import(&imp);
        let ids: HashSet<i64> = t.features.iter().filter(|f| imported::is_imported(&f.kind)).map(|f| f.id).collect();
        let listed: HashSet<i64> = t.features.iter().map(|f| f.id).collect();
        let untagged = t.tags.iter().take(t.body.faces.len()).filter(|v| v.is_empty()).count();
        let mut other: BTreeMap<String, usize> = BTreeMap::new();
        for v in &t.tags {
            for x in v {
                if !ids.contains(&x.0) && listed.contains(&x.0) {
                    let f = t.features.iter().find(|f| f.id == x.0).unwrap();
                    *other.entry(format!("{} ({})", f.name, f.kind)).or_default() += 1;
                }
            }
        }
        let issues = ck_check::validate(t.body, 1e-6);
        let mut codes: BTreeMap<String, usize> = BTreeMap::new();
        for i in &issues {
            *codes.entry(format!("{:?}", i.code)).or_default() += 1;
        }
        let kinds: Vec<String> = t.features.iter().map(|f| f.kind.clone()).collect();
        println!(
            "{name}: faces {} untagged {untagged} sheets {} parts {} start {} other {:?} invalid {:?}\n  kinds {:?}",
            t.body.num_faces(),
            imp.sheets,
            imp.parts.len(),
            t.start.is_some(),
            other,
            codes,
            kinds
        );
    }
}
