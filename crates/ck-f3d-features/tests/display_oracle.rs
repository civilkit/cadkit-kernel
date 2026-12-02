//! The imported bodies against the file's own display meshes (an oracle independent of the ASM reader): Fusion writes a
//! triangle mesh of every body it shows (`OGS.BlobFolder`, read by `ck_f3d_file::ogs`). For each document of each corpus file
//! the closed display meshes are matched by volume with the bodies `ck_asm::import::import_f3d` builds as valid solids
//! (the app's default import), one to one, within `MATCH_TOL` of the mesh's volume.
//!
//! Env-gated (`CK_F3D_CORPUS`, third-party files, never in the repository); silent and passing without it. Prints aggregate
//! numbers only, unless `CK_F3D_NAMES=1` (then one line per document, for local reading). `CK_F3D_FILTER=<text>` runs the
//! files whose path contains the text. Measures only: it asserts nothing about the corpus.

use std::path::{Path, PathBuf};

use ck_f3d_file::F3dFile;
use ck_f3d_file::ogs::display_scene;
use ck_heal::honest::Outcome;

/// A display mesh and a solid are the same body when their volumes differ by at most this fraction of the mesh's (the
/// display mesh is a tessellation, its chords cut a little off curved faces).
const MATCH_TOL: f64 = 0.01;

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

/// The documents of a file as bytes: each `.f3d` of a package, else the file itself.
fn documents(bytes: &[u8]) -> Vec<Vec<u8>> {
    if let Ok(archive) = ck_asm::zip::Archive::new(bytes) {
        let docs: Vec<Vec<u8>> = archive
            .entries()
            .iter()
            .filter(|e| e.name.to_lowercase().ends_with(".f3d"))
            .filter_map(|e| archive.read(e).ok())
            .collect();
        if !docs.is_empty() {
            return docs;
        }
    }
    vec![bytes.to_vec()]
}

#[derive(Default, Debug)]
struct Doc {
    mesh_closed: usize,
    mesh_open: usize,
    solids: usize,
    not_solid: usize,
    matched: usize,
    mesh_volume: f64,
    solid_volume: f64,
    matched_dev: Vec<f64>,
}

fn measure(doc: &[u8]) -> Result<Doc, String> {
    let file = F3dFile::from_bytes(doc.to_vec()).map_err(|e| e.to_string())?;
    let scene = display_scene(&file).map_err(|e| e.to_string())?.ok_or("no display scene")?;
    let mut d = Doc::default();
    let mut meshes: Vec<f64> = Vec::new();
    for b in &scene.bodies {
        let s = b.stats();
        if s.triangles == 0 {
            continue;
        }
        if s.closed && s.volume_mm3.abs() > 1e-9 {
            d.mesh_closed += 1;
            d.mesh_volume += s.volume_mm3.abs();
            meshes.push(s.volume_mm3.abs());
        } else {
            d.mesh_open += 1;
        }
    }
    let imp = std::panic::catch_unwind(|| {
        let imp = ck_asm::import::import_f3d(doc, &ck_asm::import::ImportOptions::default()).map_err(|e| e.to_string())?;
        let sorted = imp.sort();
        let r = ck_topo::mass::ref_point_of(&imp.body);
        let mut vols = Vec::new();
        let mut not_solid = 0;
        for (ib, p) in imp.bodies.iter().zip(&sorted.parts) {
            if p.outcome == Outcome::Solid {
                let faces: Vec<_> = ib.lumps.iter().flat_map(|&l| ck_topo::mass::lump_faces(&imp.body, l)).collect();
                vols.push(ck_topo::mass::faces_moments(&imp.body, &faces, r).volume.abs());
            } else {
                not_solid += 1;
            }
        }
        Ok::<_, String>((vols, not_solid))
    })
    .map_err(|_| "the import panicked".to_string())?;
    let (mut vols, not_solid) = match imp {
        Ok(v) => v,
        Err(e) if e.contains("f3d.empty") => (Vec::new(), 0),
        Err(e) => return Err(e),
    };
    d.solids = vols.len();
    d.not_solid = not_solid;
    d.solid_volume = vols.iter().sum();
    // one to one, the closest solid first
    meshes.sort_by(|a, b| b.total_cmp(a));
    for m in meshes {
        let best = vols
            .iter()
            .enumerate()
            .map(|(i, v)| (i, (v - m).abs() / m))
            .filter(|(_, dev)| *dev <= MATCH_TOL)
            .min_by(|a, b| a.1.total_cmp(&b.1));
        if let Some((i, dev)) = best {
            vols.swap_remove(i);
            d.matched += 1;
            d.matched_dev.push(dev);
        }
    }
    Ok(d)
}

#[test]
fn imported_solids_against_the_display_meshes() {
    let Ok(dir) = std::env::var("CK_F3D_CORPUS") else {
        eprintln!("skipped: CK_F3D_CORPUS is not set");
        return;
    };
    let names = std::env::var("CK_F3D_NAMES").is_ok();
    let filter = std::env::var("CK_F3D_FILTER").ok();
    let mut files = Vec::new();
    find_files(&PathBuf::from(dir), &mut files);
    files.sort();
    if let Some(f) = &filter {
        files.retain(|p| p.to_string_lossy().contains(f.as_str()));
    }
    let (mut docs, mut no_scene, mut errors) = (0usize, 0usize, 0usize);
    let mut t = Doc::default();
    let (mut docs_all_matched, mut docs_with_mesh) = (0usize, 0usize);
    for (n, path) in files.iter().enumerate() {
        let label = if names { path.file_name().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default() } else { format!("#{n}") };
        let Ok(bytes) = std::fs::read(path) else { continue };
        for (di, doc) in documents(&bytes).iter().enumerate() {
            docs += 1;
            match measure(doc) {
                Err(e) if e == "no display scene" => no_scene += 1,
                Err(e) => {
                    errors += 1;
                    eprintln!("{label}#{di}: {e}");
                }
                Ok(d) => {
                    if d.mesh_closed > 0 {
                        docs_with_mesh += 1;
                        docs_all_matched += usize::from(d.matched == d.mesh_closed);
                    }
                    if names {
                        eprintln!(
                            "{label}#{di}: meshes closed {} open {} | solids {} not solid {} | matched {} | volume mesh {:.1} solids {:.1}",
                            d.mesh_closed, d.mesh_open, d.solids, d.not_solid, d.matched, d.mesh_volume, d.solid_volume
                        );
                    }
                    t.mesh_closed += d.mesh_closed;
                    t.mesh_open += d.mesh_open;
                    t.solids += d.solids;
                    t.not_solid += d.not_solid;
                    t.matched += d.matched;
                    t.mesh_volume += d.mesh_volume;
                    t.solid_volume += d.solid_volume;
                    t.matched_dev.extend(d.matched_dev);
                }
            }
        }
    }
    t.matched_dev.sort_by(f64::total_cmp);
    let q = |f: f64| t.matched_dev.get(((t.matched_dev.len() as f64 - 1.0) * f).round() as usize).copied().unwrap_or(f64::NAN);
    eprintln!(
        "DISPLAY files {} documents {docs} (no display scene {no_scene}, errors {errors}); closed meshes {} open {}; valid solids {} \
         bodies not solid {}; meshes matched by a solid {} ({:.1} %); documents with every closed mesh matched {docs_all_matched} of \
         {docs_with_mesh}; matched volume deviation median {:.4} % p90 {:.4} %",
        files.len(),
        t.mesh_closed,
        t.mesh_open,
        t.solids,
        t.not_solid,
        t.matched,
        100.0 * t.matched as f64 / t.mesh_closed.max(1) as f64,
        100.0 * q(0.5),
        100.0 * q(0.9),
    );
}
