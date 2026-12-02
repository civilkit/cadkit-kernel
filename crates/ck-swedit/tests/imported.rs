//! A history that starts with the file's solid (`imported.rs`): the part document names the file once, as the blob of
//! the starting `importBody`, wherever that feature stands in the list.

use ck_swedit::{imported, Outcome};

#[test]
fn start_feature_gets_the_file_as_its_blob() {
    let o = Outcome {
        features: vec![imported::start_feature("F1", "Imported1")],
        steps: vec![],
        body: None,
        verify: None,
        errors: vec![],
        fallback: None,
        notes: vec![],
        prefix: 0,
        remainder: None,
        checks: vec![],
        ranges: vec![],
    };
    let none = o.part_json(None);
    assert_eq!(none.get("blobs").map(|b| b.to_string()), Some("{}".into()));
    let with = o.part_json(Some(b"file bytes"));
    let f = &with.get("features").unwrap().as_arr().unwrap()[0];
    let key = f.get_str("blob").unwrap().to_string();
    assert!(!key.is_empty());
    assert!(with.get("blobs").unwrap().get(&key).is_some());
    assert_eq!(f.get_str("type"), Some("importBody"));
}

#[test]
fn imported_kinds() {
    assert!(imported::is_imported("Imported") && imported::is_imported("Multi_CAD_Imported"));
    assert!(!imported::is_imported("Combine") && !imported::is_imported("Extrusion"));
}

/// `importBody` with `regions`: only the named bodies of the file join (the fixture holds one: region 1 is the whole
/// import, a region the file does not have is an error).
#[test]
fn import_body_takes_the_named_regions() {
    let file = std::fs::read(std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../ck-sldprt/tests/fixtures/sw2022_cube_hole_5mm.sldprt")).unwrap();
    let imp = ck_sldprt::import_sldprt(&file).unwrap();
    let part = |regions: &str| {
        let f = ck_json::parse(&format!(r#"{{"type":"importBody","id":"F1","format":"sldprt","blob":"","replace":false,"regions":{regions}}}"#)).unwrap();
        let o = Outcome { features: vec![f], steps: vec![], body: None, verify: None, errors: vec![], fallback: None, notes: vec![], prefix: 0, remainder: None, checks: vec![], ranges: vec![] };
        ck_swedit::prefix::regen_part(&o.part_json(Some(&file))).unwrap()
    };
    let (b, errs) = part("[1]");
    assert!(errs.is_empty(), "{errs:?}");
    assert_eq!(b.unwrap().num_faces(), imp.body.num_faces());
    for bad in ["[2]", "[]", "[0]", "\"all\""] {
        let (_, errs) = part(bad);
        assert_eq!(errs, ["F1: importBodyInvalid"], "regions {bad}");
    }
}
