//! Probe (env-gated, silent without `CK_F3D_CORPUS`): how timeline items' result numbers (`_f3d.result_no`) relate to the
//! delta states of the document's ASM history blobs (`.smbh`). Aggregates only, unless `CK_F3D_NAMES=1`.
//! `CK_F3D_FILTER=<text>` runs the files whose path contains the text; `CK_F3D_ITEMS=1` lists every item.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

fn find_files(dir: &Path, out: &mut Vec<PathBuf>) {
    let Ok(rd) = std::fs::read_dir(dir) else { return };
    for e in rd.flatten() {
        let p = e.path();
        if p.is_dir() {
            find_files(&p, out);
        } else if matches!(p.extension().and_then(|x| x.to_str()), Some("f3d" | "f3z")) {
            out.push(p);
        }
    }
}

fn documents(bytes: &[u8]) -> Vec<Vec<u8>> {
    if let Ok(archive) = ck_asm::zip::Archive::new(bytes) {
        let docs: Vec<Vec<u8>> =
            archive.entries().iter().filter(|e| e.name.to_lowercase().ends_with(".f3d")).filter_map(|e| archive.read(e).ok()).collect();
        if !docs.is_empty() {
            return docs;
        }
    }
    vec![bytes.to_vec()]
}

#[test]
fn item_results_against_history_states() {
    let Ok(dir) = std::env::var("CK_F3D_CORPUS") else {
        eprintln!("skipped: CK_F3D_CORPUS is not set");
        return;
    };
    let names = std::env::var("CK_F3D_NAMES").is_ok();
    let list = std::env::var("CK_F3D_ITEMS").is_ok();
    let filter = std::env::var("CK_F3D_FILTER").ok();
    let mut files = Vec::new();
    find_files(&PathBuf::from(dir), &mut files);
    files.sort();
    if let Some(f) = &filter {
        files.retain(|p| p.to_string_lossy().contains(f.as_str()));
    }
    let (mut items_with_result, mut matched, mut docs_one_history, mut docs_many, mut docs_none) = (0, 0, 0, 0, 0);
    for (n, path) in files.iter().enumerate() {
        let label = if names { path.file_name().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default() } else { format!("#{n}") };
        let Ok(bytes) = std::fs::read(path) else { continue };
        for (di, doc) in documents(&bytes).iter().enumerate() {
            let Ok(blobs) = ck_asm::container::read_blobs(doc) else { continue };
            let mut ids: Vec<(String, Vec<i64>)> = Vec::new();
            for b in blobs.iter().filter(|b| b.history) {
                let Ok(file) = ck_asm::asm::AsmFile::parse(&b.data) else { continue };
                if let Ok(Some(h)) = ck_asm::asm::history::History::parse(&file) {
                    ids.push((b.guid.chars().take(8).collect(), h.states.iter().map(|s| s.id).collect()));
                }
            }
            match ids.len() {
                0 => docs_none += 1,
                1 => docs_one_history += 1,
                _ => docs_many += 1,
            }
            let all: BTreeSet<i64> = ids.iter().flat_map(|(_, v)| v.iter().copied()).collect();
            let Ok(designs) = ck_f3d_design::decode_bytes(doc.clone(), "doc.f3d") else { continue };
            let Some(dump) = designs.into_iter().next().and_then(|d| d.dump) else { continue };
            let (mut with, mut hit) = (0, 0);
            for (pos, it) in dump.timeline_items().iter().enumerate() {
                let r = it.f3d.as_ref().and_then(|f| f.result_no).unwrap_or(-1);
                if r > 0 {
                    with += 1;
                    hit += usize::from(all.contains(&i64::from(r)));
                }
                if list {
                    eprintln!(
                        "  item {} {} result {r} made {:?} comp {:?} in-history {}",
                        it.index.unwrap_or(pos as i64),
                        it.object_type().unwrap_or("?"),
                        it.f3d.as_ref().and_then(|f| f.made_result_no),
                        it.component.clone().flatten(),
                        all.contains(&i64::from(r))
                    );
                }
            }
            items_with_result += with;
            matched += hit;
            if names {
                let spans: Vec<String> = ids
                    .iter()
                    .map(|(g, v)| format!("{g}: {} states {}..{}", v.len(), v.last().copied().unwrap_or(0), v.first().copied().unwrap_or(0)))
                    .collect();
                eprintln!("{label}#{di}: items with a result {with}, in a history blob {hit} | {}", spans.join("; "));
            }
        }
    }
    eprintln!(
        "STATES documents with one history blob {docs_one_history}, several {docs_many}, none {docs_none}; items with a result number {items_with_result}, of them a state of a history blob {matched}"
    );
}

/// The volume of the valid solids of a document at history state `n` (`None` when there is none or it cannot be read).
fn stored_volume(doc: &[u8], n: Option<i64>) -> Option<(f64, usize)> {
    std::panic::catch_unwind(|| {
        let imp = ck_asm::import::import_f3d(doc, &ck_asm::import::ImportOptions { state: n, ..Default::default() }).ok()?;
        if imp.bodies.iter().any(|b| b.faces_built < b.faces_total || b.error.is_some()) {
            return None;
        }
        let sorted = imp.sort();
        let lumps = sorted.solid.lump_ids().count();
        (lumps > 0).then(|| (ck_topo::mass::mass_props(&sorted.solid).volume, lumps))
    })
    .ok()
    .flatten()
}

/// Every mapped item that makes or changes a body, regenerated up to it, against the file's stored body at the item's
/// history state (volume within the guard's tolerance): how often the mapping is right item by item. Designs of at most
/// `CK_F3D_MAX_ITEMS` (default 120) items, documents with one history blob only. `CK_F3D_STATES=1` turns it on.
#[test]
fn mapped_items_against_their_stored_states() {
    let (Ok(dir), Ok(_)) = (std::env::var("CK_F3D_CORPUS"), std::env::var("CK_F3D_STATES")) else {
        eprintln!("skipped: CK_F3D_CORPUS and CK_F3D_STATES are not set");
        return;
    };
    static START: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    ck_core::budget::set_clock(|| START.get_or_init(std::time::Instant::now).elapsed().as_secs_f64() * 1000.0);
    let names = std::env::var("CK_F3D_NAMES").is_ok();
    let filter = std::env::var("CK_F3D_FILTER").ok();
    let max: usize = std::env::var("CK_F3D_MAX_ITEMS").ok().and_then(|s| s.parse().ok()).unwrap_or(120);
    let mut files = Vec::new();
    find_files(&PathBuf::from(dir), &mut files);
    files.sort();
    if let Some(f) = &filter {
        files.retain(|p| p.to_string_lossy().contains(f.as_str()));
    }
    let (mut current_same, mut current_differs, mut current_none) = (0, 0, 0);
    let (mut agree, mut disagree, mut no_state) = (0, 0, 0);
    for (n, path) in files.iter().enumerate() {
        let label = if names { path.file_name().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default() } else { format!("#{n}") };
        let Ok(bytes) = std::fs::read(path) else { continue };
        for (di, doc) in documents(&bytes).iter().enumerate() {
            let Ok(blobs) = ck_asm::container::read_blobs(doc) else { continue };
            if blobs.iter().filter(|b| b.history).count() != 1 {
                continue;
            }
            let Ok(designs) = ck_f3d_design::decode_bytes(doc.clone(), "doc.f3d") else { continue };
            let Some(dump) = designs.into_iter().next().and_then(|d| d.dump) else { continue };
            let items = dump.timeline_items();
            if items.is_empty() || items.len() > max {
                continue;
            }
            // the current state (the last item's) is the default import
            let last = items.iter().filter_map(|it| it.f3d.as_ref().and_then(|f| f.result_no)).filter(|r| *r > 0).max();
            let (cur, def) = (stored_volume(doc, last.map(i64::from)), stored_volume(doc, None));
            match (cur, def) {
                (Some(a), Some(b)) if (a.0 - b.0).abs() <= 1e-6 * b.0.abs().max(1.0) && a.1 == b.1 => current_same += 1,
                (None, None) => current_none += 1,
                _ => {
                    current_differs += 1;
                    eprintln!("{label}#{di}: the last state {last:?} gives {cur:?}, the default import {def:?}");
                }
            }
            let import = ck_f3d_features::timeline_to_features(&dump);
            let (mut a, mut d, mut s) = (0, 0, 0);
            for (pos, it) in items.iter().enumerate() {
                let rep = &import.items[pos];
                let r = it.f3d.as_ref().and_then(|f| f.result_no).unwrap_or(-1);
                if rep.status != ck_f3d_features::Status::Mapped
                    || r <= 0
                    || it.file_state() != ck_f3d_dump::ItemState::Normal
                    || !matches!(rep.object_type.as_str(), "ExtrudeFeature" | "RevolveFeature" | "FilletFeature" | "ChamferFeature" | "CircularPatternFeature" | "RectangularPatternFeature" | "MirrorFeature" | "CombineFeature" | "MoveFeature" | "CopyPasteBodies")
                {
                    continue;
                }
                let Some(lastf) = rep.features.last() else { continue };
                let Some(end) = import.features.iter().position(|f| f.get("id").and_then(|v| v.as_str()) == Some(lastf.as_str())) else { continue };
                let part = serde_json::json!({"format": "ck-part", "version": 1, "features": import.features[..=end]});
                let Some(stored) = stored_volume(doc, Some(i64::from(r))) else {
                    s += 1;
                    continue;
                };
                let hist = ck_f3d_features::guard::regenerate(&part).ok().and_then(|(m, _)| m);
                let ok = hist.is_some_and(|h| ((h.volume - stored.0) / stored.0.abs().max(1e-12)).abs() <= ck_f3d_features::guard::VOLUME_TOLERANCE);
                if ok {
                    a += 1;
                } else {
                    d += 1;
                    if names {
                        eprintln!("  {label}#{di} item {} {} state {r}: stored {:.3} mm3 / {} history {:?}", rep.index, rep.object_type, stored.0, stored.1, hist.map(|h| (h.volume, h.solids)));
                    }
                }
            }
            agree += a;
            disagree += d;
            no_state += s;
            if names {
                eprintln!("{label}#{di}: mapped body items agree with their stored state {a}, differ {d}, no stored body {s}");
            }
        }
    }
    eprintln!(
        "ITEMSTATES current state = default import: {current_same} (differs {current_differs}, neither {current_none}); mapped body items: agree {agree}, differ {disagree}, no stored body {no_state}"
    );
}
