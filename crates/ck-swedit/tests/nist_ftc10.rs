//! NIST FTC 10 (public: the NIST MBE PMI validation and conformance test models) read back with its whole history. Its
//! Fillet1 (57 edges, R 1) rounds two boss rims whose arc the cylinder's seam splits in two edges, each ending in a corner
//! of two planes and the cylinder: the rim is one smooth edge and rounds into ONE torus face, as in the file (206 faces; one
//! tool per arc gave two faces of the same torus side by side, 208). The file is not in the repository: `SW_CORPUS` names the
//! corpus directory (default `corpus-local` at the workspace root); without it the test passes and does nothing.

use ck_swedit::{rebuild_history, Tagged};
use std::path::{Path, PathBuf};

fn find(dir: &Path, stem: &str) -> Option<PathBuf> {
    let rd = std::fs::read_dir(dir).ok()?;
    let mut es: Vec<PathBuf> = rd.flatten().map(|e| e.path()).collect();
    es.sort();
    for p in es {
        if p.is_dir() {
            if p.file_name().map_or(false, |n| n == stem) {
                if let Some(f) = std::fs::read_dir(&p).ok()?.flatten().map(|e| e.path()).find(|f| f.extension().map_or(false, |x| x.eq_ignore_ascii_case("sldprt"))) {
                    return Some(f);
                }
            }
            if let Some(f) = find(&p, stem) {
                return Some(f);
            }
        } else if p.file_stem().map_or(false, |n| n == stem) && p.extension().map_or(false, |x| x.eq_ignore_ascii_case("sldprt")) {
            return Some(p);
        }
    }
    None
}

#[test]
fn nist_ftc_10_history_is_exact() {
    let dir = std::env::var("SW_CORPUS").map(PathBuf::from).unwrap_or_else(|_| PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../corpus-local"));
    let Some(path) = find(&dir, "nist_ftc_10") else {
        eprintln!("nist_ftc_10: not in the corpus at {}", dir.display());
        return;
    };
    let imp = ck_sldprt::import_sldprt(&std::fs::read(path).unwrap()).unwrap();
    let t = std::time::Instant::now();
    let out = rebuild_history(&Tagged::from_import(&imp));
    let secs = t.elapsed().as_secs_f64();
    let faces = out.body.as_ref().map(|b| b.num_faces());
    eprintln!("nist_ftc_10: exact {} close {} fallback {:?} faces {faces:?} (file {}) in {secs:.1} s", out.exact(), out.close(), out.fallback, imp.body.num_faces());
    assert!(out.fallback.is_none() && out.remainder.is_none(), "{:?}", out.fallback);
    assert_eq!(faces, Some(imp.body.num_faces()));
    let v = out.verify.as_ref().map(|v| (v.vol_orig, v.vol_new, v.rel, v.sym_diff));
    assert!(out.exact(), "{v:?}");
}
