//! `ImportOptions::state`: the bodies of a history blob right after one of its delta states (a timeline item's result
//! number), on the synthetic cube whose history moved a corner (state 3), changed nothing (state 2) and made the body
//! (state 1).

use ck_asm::container::Blob;
use ck_asm::import::{ImportOptions, import_blobs};
use ck_asm::testdata::cube_with_history_blob;

fn at(state: Option<i64>) -> Result<Vec<[f64; 3]>, String> {
    let blob = Blob { entry: "design.smbh".into(), guid: String::new(), history: true, data: cube_with_history_blob() };
    let imp = import_blobs(&[blob], &ImportOptions { state, ..Default::default() }).map_err(|e| e.code.to_string())?;
    let mut v: Vec<[f64; 3]> = imp.body.vertices.iter().map(|v| [v.p.x, v.p.y, v.p.z]).collect();
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    Ok(v)
}

#[test]
fn the_newest_state_is_the_body_as_it_stands() {
    assert_eq!(at(Some(3)).unwrap(), at(None).unwrap());
    // the moved corner (in mm: the file is in cm)
    assert!(at(Some(3)).unwrap().iter().any(|p| (p[2] - 10.0).abs() < 1e-9 && (p[0] - 10.0).abs() < 1e-9 && (p[1] - 10.0).abs() < 1e-9));
}

#[test]
fn an_earlier_state_has_the_corner_where_it_was() {
    let two = at(Some(2)).unwrap();
    assert_ne!(two, at(Some(3)).unwrap());
    // (with the corner off their planes, the three faces at it cannot be built: their vertices are not in the body)
    assert!(!two.iter().any(|p| (p[0] - 10.0).abs() < 1e-9 && (p[1] - 10.0).abs() < 1e-9 && (p[2] - 10.0).abs() < 1e-9));
    // state 2 changed nothing: right after state 1 the body is the same
    assert_eq!(at(Some(1)).unwrap(), two);
}

#[test]
fn a_state_the_history_does_not_have_is_refused() {
    assert_eq!(at(Some(7)).unwrap_err(), "f3d.state");
}
