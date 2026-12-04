//! NIST CTC 05 (public: the NIST MBE PMI validation and conformance test models) read back with its whole history. Its
//! Fillet1 (29 edges, R 0.25 in) rounds two chains of edges over creases: the floor rounds round a boss whose walls meet at
//! convex corners (cylinders and a torus meeting in mitres) and the rounds where a block with a curved and a flat top runs
//! into a cylinder boss (a wall cylinder, a free-form round on the curved top, a torus on the flat). Each round is one face
//! up to its mitres, as in the file. The file is not in the repository: `SW_CORPUS` names the corpus directory (default
//! `corpus-local` at the workspace root); without it the test passes and does nothing.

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
fn nist_ctc_05_history_is_exact() {
    let dir = std::env::var("SW_CORPUS").map(PathBuf::from).unwrap_or_else(|_| PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../corpus-local"));
    let Some(path) = find(&dir, "nist_ctc_05") else {
        eprintln!("nist_ctc_05: not in the corpus at {}", dir.display());
        return;
    };
    let imp = ck_sldprt::import_sldprt(&std::fs::read(path).unwrap()).unwrap();
    let t = std::time::Instant::now();
    let out = rebuild_history(&Tagged::from_import(&imp));
    let secs = t.elapsed().as_secs_f64();
    let faces = out.body.as_ref().map(|b| b.num_faces());
    eprintln!("nist_ctc_05: exact {} close {} fallback {:?} faces {faces:?} (file {}) in {secs:.1} s", out.exact(), out.close(), out.fallback, imp.body.num_faces());
    assert!(out.fallback.is_none(), "{:?}", out.fallback);
    assert_eq!(faces, Some(imp.body.num_faces()));
    let v = out.verify.as_ref().map(|v| (v.vol_orig, v.vol_new, v.rel, v.sym_diff));
    assert!(out.exact(), "{v:?}");
}
