//! The file's own intermediate solids as an oracle (`ck_swedit::oracle`): a fixture that always runs, and one of the NIST
//! PMI test cases (CTC 05) from the local corpus (`SW_CORPUS`, default `corpus-local` at the workspace root; skipped when
//! the file is not there).

use ck_swedit::{oracle, rebuild_history, Tagged};
use std::path::{Path, PathBuf};

fn find(dir: &Path, stem: &str) -> Option<PathBuf> {
    for e in std::fs::read_dir(dir).ok()?.flatten() {
        let p = e.path();
        if p.is_dir() {
            if let Some(f) = find(&p, stem) {
                return Some(f);
            }
        } else if p.extension().map_or(false, |x| x.eq_ignore_ascii_case("sldprt")) && p.display().to_string().contains(stem) {
            return Some(p);
        }
    }
    None
}

#[test]
fn the_cube_with_a_hole_is_checked_against_its_own_states() {
    let bytes = std::fs::read(PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../ck-sldprt/tests/fixtures/sw2022_cube_hole_5mm.sldprt")).unwrap();
    let imp = ck_sldprt::import_sldprt(&bytes).unwrap();
    let out = rebuild_history(&Tagged::from_import(&imp));
    let states = oracle::steps(&imp.body, &out);
    // the file keeps the cube after the extrude and the finished part after the cut
    let of = |name: &str| {
        let i = out.steps.iter().position(|s| s.name == name).unwrap_or_else(|| panic!("no step {name}"));
        (out.steps[i].sw_id, states.iter().find(|s| s.step == i).unwrap_or_else(|| panic!("no state for {name}")).file)
    };
    let (_, boss) = of("Boss-Extrude1");
    assert_eq!(boss.0, 6);
    assert!((boss.1 - 1000.0).abs() < 1e-6, "{}", boss.1);
    let (cut_id, cut) = of("Cut-Extrude1");
    assert_eq!(cut.0, 7);
    assert!((cut.1 - ck_topo::mass::mass_props(&imp.body).volume).abs() < 1e-6);
    // the solid before the cut is the cube; the list is in the order of the rebuild
    let before = oracle::before(&imp.body, cut_id).expect("the state before the cut");
    assert_eq!((before.faces, before.faults), (6, 0));
    assert!(oracle::regen_order(&imp.body, &imp.meta.features).is_none());
    // switched off, or for a body that is not the import's, there is no oracle
    let prev = oracle::enable(false);
    assert!(oracle::before(&imp.body, cut_id).is_none());
    oracle::enable(prev);
    let other = imp.body.clone();
    assert!(oracle::before(&other, cut_id).is_none());
}

/// NIST CTC 05: the tapped hole `1/2-13 Tapped Hole1` was made after `Mirror1` and moved in front of it, so the file's
/// feature list has it after the mirror while the file rebuilds it before (the mirror copies it). Read in the order of the
/// file's states, the rebuilt body is the file's own solid after every step up to and including the mirror.
#[test]
fn ctc_05_is_read_in_the_order_the_file_rebuilt_it() {
    let dir = std::env::var("SW_CORPUS").map(PathBuf::from).unwrap_or_else(|_| PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../corpus-local"));
    let Some(path) = find(&dir, "nist_ctc_05") else { return };
    let imp = ck_sldprt::import_sldprt(&std::fs::read(path).unwrap()).unwrap();
    let out = rebuild_history(&Tagged::from_import(&imp));
    let pos = |name: &str| out.steps.iter().position(|s| s.name == name).unwrap_or_else(|| panic!("no step {name}"));
    let (hole, mirror) = (pos("1/2-13 Tapped Hole1"), pos("Mirror1"));
    assert!(hole < mirror, "the hole is read at {hole}, the mirror at {mirror}");
    assert!(out.notes.iter().any(|n| n.contains("order the file rebuilt")), "{:?}", out.notes);
    let states = oracle::steps(&imp.body, &out);
    for s in states.iter().filter(|s| s.step <= mirror) {
        assert_eq!(s.agrees(), Some(true), "step {} ({}): file {:?}, rebuilt {:?}", s.step, out.steps[s.step].name, s.file, s.rebuilt);
    }
    assert!(states.iter().filter(|s| s.step <= mirror).count() >= 10);
}
