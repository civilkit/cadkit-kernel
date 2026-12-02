//! A body made into a component of its own stays in the history blob it came from as well as in the new component's: the
//! design's bodies read it once (synthetic: the same history blob twice in one document).

use ck_asm::container::Blob;
use ck_asm::import::{ImportOptions, import_blobs};
use ck_asm::testdata::cube_with_history_blob;

fn blob(guid: &str) -> Blob {
    Blob { entry: format!("FusionAssetName[Active]/Breps.BlobParts/BREP.{guid}.smbh"), guid: guid.into(), history: true, data: cube_with_history_blob() }
}

#[test]
fn a_body_in_two_history_blobs_of_a_document_is_read_once() {
    let imp = import_blobs(&[blob("a"), blob("b")], &ImportOptions::default()).unwrap();
    assert_eq!(imp.bodies.len(), 1);
    assert!(imp.warnings.iter().any(|w| w.contains("read once")), "{:?}", imp.warnings);
    // every body of every blob, on request
    let all = import_blobs(&[blob("a"), blob("b")], &ImportOptions { all_bodies: true, ..Default::default() }).unwrap();
    assert_eq!(all.bodies.len(), 2);
}

#[test]
fn the_same_body_in_two_documents_is_read_in_both() {
    let mut other = blob("b");
    other.entry = format!("Other.f3d/{}", other.entry);
    let imp = import_blobs(&[blob("a"), other], &ImportOptions::default()).unwrap();
    assert_eq!(imp.bodies.len(), 2);
}
