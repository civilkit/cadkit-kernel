//! Feature states (`ck_sldprt::states`): the solid a part file keeps for each feature of its last rebuild, read by rolling
//! the partition back along its deltas to the mark the feature's record names. The fixtures always run; the files of the
//! local corpus (`SW_CORPUS`, default `corpus-local` at the workspace root) are read when present.

use ck_sldprt::states::States;
use ck_sldprt::Limits;
use std::path::{Path, PathBuf};

fn fixture(name: &str) -> Vec<u8> {
    std::fs::read(PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures").join(format!("{name}.sldprt"))).unwrap()
}

fn volume(st: &States, back: usize) -> (usize, f64) {
    let (b, faults) = st.built_at(back, &Limits::default()).unwrap();
    assert_eq!(faults.total(), 0, "{faults:?}");
    (b.body.num_faces(), ck_topo::mass::mass_props(&b.body).volume)
}

#[test]
fn the_cube_with_a_hole_keeps_the_cube_before_the_hole() {
    let lim = Limits::default();
    let st = States::open(&fixture("sw2022_cube_hole_5mm"), &lim).unwrap();
    // the main line from the current mark back to the initial one
    assert_eq!(st.line.iter().map(|m| m.id).collect::<Vec<_>>(), vec![11, 5, 3, 1]);
    assert!(st.line.last().unwrap().initial && st.line.iter().filter(|m| m.initial).count() == 1);
    // each body feature names the mark set after it
    let marks: Vec<(&str, i64, Option<usize>)> = st.marks.iter().map(|m| (m.feature.as_str(), m.mark, m.back)).collect();
    assert_eq!(marks, vec![("Boss-Extrude1", 5, Some(1)), ("Cut-Extrude1", 11, Some(0))]);
    let (boss, cut) = (st.marks[0].id, st.marks[1].id);
    assert_eq!(st.after(cut).unwrap().back, Some(0));
    assert_eq!(st.before(cut), Some(1));
    assert_eq!(st.before(boss), Some(2));
    // after the hole: the partition itself; before it: the plain cube
    let (faces, vol) = volume(&st, 0);
    assert_eq!(faces, 7);
    assert!((vol - (1000.0 - 25.0 * std::f64::consts::PI * 2.5)).abs() < 1e-3, "{vol}");
    let (faces, vol) = volume(&st, 1);
    assert_eq!(faces, 6);
    assert!((vol - 1000.0).abs() < 1e-6, "{vol}");
    // before the first feature there is no body, and nothing lies before the initial mark
    assert!(st.built_at(2, &lim).is_err());
    assert!(st.xt_at(4, &lim).is_err());
}

#[test]
fn a_file_whose_feature_stream_names_no_mark_has_a_line_and_no_feature_states() {
    let lim = Limits::default();
    for name in ["sw2022_cube_10mm", "sw2022_cone", "sw2011_cube_10mm_ole2"] {
        let st = States::open(&fixture(name), &lim).unwrap();
        assert_eq!(st.line.len(), 3, "{name}");
        // (one feature, whose record is the only one: a single record proves no class token, so it is left unread; the marks
        // before the first feature are named by no record)
        assert!(st.marks.is_empty(), "{name}: {:?}", st.marks);
        assert!(st.after(1).is_none() && st.before(1).is_none());
    }
}

fn files(dir: &Path, out: &mut Vec<PathBuf>) {
    let Ok(rd) = std::fs::read_dir(dir) else { return };
    for e in rd.flatten() {
        let p = e.path();
        if p.is_dir() {
            files(&p, out);
        } else if p.extension().map_or(false, |x| x.eq_ignore_ascii_case("sldprt")) {
            out.push(p);
        }
    }
}

/// NIST FTC 07 (one of the NIST PMI test cases): 28 body features, among them a draft and variable fillets the history
/// reader does not rebuild. The file keeps the solid after every one of them.
#[test]
fn nist_ftc_07_keeps_a_state_for_every_body_feature() {
    let root = std::env::var("SW_CORPUS").map(PathBuf::from).unwrap_or_else(|_| PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../corpus-local"));
    let mut fs = vec![];
    files(&root, &mut fs);
    let Some(p) = fs.iter().find(|p| p.display().to_string().contains("nist_ftc_07")) else { return };
    let lim = Limits::default();
    let st = States::open(&std::fs::read(p).unwrap(), &lim).unwrap();
    assert_eq!(st.line.len(), 31);
    assert!(st.marks.iter().all(|m| m.back.is_some()));
    let by_name = |n: &str| st.marks.iter().find(|m| m.feature == n).unwrap_or_else(|| panic!("no mark for {n}: {:?}", st.marks.iter().map(|m| &m.feature).collect::<Vec<_>>()));
    // the first extrude is a block of six faces; the states grow from there
    let (faces, vol) = volume(&st, by_name("Boss-Extrude1").back.unwrap());
    assert_eq!(faces, 6);
    assert!((vol - 7807981.373).abs() < 1e-2, "{vol}");
    // the draft: the state before it is the one the feature before it left, and the draft changed the solid
    let d = by_name("Draft5");
    assert_eq!(st.before(d.id), by_name("Combine2").back);
    let (_, v0) = volume(&st, st.before(d.id).unwrap());
    let (_, v1) = volume(&st, d.back.unwrap());
    assert!((v0 - v1).abs() > 1.0, "{v0} {v1}");
    // the last feature's state is the partition
    assert_eq!(st.marks.iter().filter_map(|m| m.back).min(), Some(0));
}

/// The states of a file built one after another with the reader's content memos kept between the builds (as the history
/// read builds them: `build::keeping_memos`) are the very bodies built each on its own.
#[test]
fn states_built_with_the_memos_kept_are_the_states_built_alone() {
    let lim = Limits::default();
    for name in ["sw2022_cube_hole_5mm", "sw2022_cube_10mm", "sw2022_cone", "sw2011_cube_10mm_ole2"] {
        let Ok(st) = States::open(&fixture(name), &lim) else { continue };
        let backs: Vec<usize> = st.marks.iter().filter_map(|m| m.back).chain([0]).collect();
        let alone: Vec<_> = backs.iter().map(|&k| st.tagged_at(k, &lim).ok().map(|(b, tags, _)| (b.body, tags))).collect();
        let kept: Vec<_> = ck_sldprt::build::keeping_memos(|| backs.iter().map(|&k| st.tagged_at(k, &lim).ok().map(|(b, tags, _)| (b.body, tags))).collect());
        assert!(alone.iter().any(|b| b.is_some()), "{name}: no state builds");
        assert!(alone == kept, "{name}: a state differs when built with the memos kept");
    }
}
