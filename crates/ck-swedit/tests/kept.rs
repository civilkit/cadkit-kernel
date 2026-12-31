//! Steps kept as the file's own solids (`ck_swedit::kept`): a feature that cannot be read back no longer ends the reading.
//! The file is the small cube with a 5 mm hole of `ck-sldprt` (tests/fixtures, SOURCES.txt there), its extrude or its cut
//! passed off as a kind of feature the reader does not know.
use ck_json::Json;
use ck_swedit::{kept, prefix, rebuild_history, Outcome, Status, Tagged};
use ck_topo::mass::mass_props;

const HOLE: f64 = 62.5 * std::f64::consts::PI;

fn file() -> Vec<u8> {
    std::fs::read(std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../ck-sldprt/tests/fixtures/sw2022_cube_hole_5mm.sldprt")).unwrap()
}

/// The history with the features `unknown` of a kind the reader does not know.
fn read(unknown: &[&str]) -> Outcome {
    let mut imp = ck_sldprt::import_sldprt(&file()).unwrap();
    for f in imp.meta.features.iter_mut().filter(|f| unknown.contains(&f.name.as_str())) {
        f.kind = "SurfaceCut".into();
    }
    rebuild_history(&Tagged::from_import(&imp))
}

fn status(o: &Outcome, name: &str) -> Status {
    o.steps.iter().find(|s| s.name == name).unwrap_or_else(|| panic!("no step {name}")).status.clone()
}

fn features(doc: &mut Json) -> &mut Vec<Json> {
    let Json::Obj(kv) = doc else { panic!("no object") };
    let Json::Arr(a) = &mut kv.iter_mut().find(|k| k.0 == "features").expect("features").1 else { panic!("no list") };
    a
}

#[test]
fn a_feature_that_cannot_be_read_is_kept_and_follows_an_edit_before_it() {
    let o = read(&["Cut-Extrude1"]);
    assert!(o.exact() && o.prefix == 0 && o.fallback.is_none(), "{:?}", o.fallback);
    assert_eq!((status(&o, "Boss-Extrude1"), status(&o, "Cut-Extrude1")), (Status::Rebuilt, Status::Kept));
    assert!(o.notes.iter().any(|n| n.contains("1 of 2 steps") || n.contains("Cut-Extrude1")), "{:?}", o.notes);
    // (the app counts the steps by this word)
    assert!(ck_json::to_string(&o.json()).contains(r#""status":"kept""#));
    let step = o.features.last().unwrap();
    assert_eq!((step.get_str("type"), step.get("state").and_then(|x| x.as_f64()), step.get("base").and_then(|x| x.as_f64())), (Some("importBody"), Some(0.0), Some(1.0)));
    assert!(step.get_str("reason").is_some_and(|r| r.contains("SurfaceCut")), "{}", ck_json::to_string(step));
    // the document on its own gives the file's solid, the faces of the cube under their own names
    let mut doc = o.part_json(Some(&file()));
    let (b, e) = prefix::regen_part(&doc).unwrap();
    let b = b.unwrap();
    assert!(e.is_empty(), "{e:?}");
    assert!((mass_props(&b).volume - (1000.0 - HOLE)).abs() < 1e-6, "{}", mass_props(&b).volume);
    let own = b.face_ids().filter(|&f| b.face_id_str(f).starts_with(&format!("{}.", step.get_str("id").unwrap()))).count();
    assert_eq!((b.num_faces(), own), (7, 1), "only the wall of the hole is new");
    // the cube made 12 deep: the hole is still there, as deep as it was
    let f = features(&mut doc).iter_mut().find(|f| f.get_str("type") == Some("extrude")).unwrap();
    assert_eq!(f.get("depth").and_then(|x| x.as_f64()), Some(10.0));
    f.set("depth", 12.0);
    let (b, e) = prefix::regen_part(&doc).unwrap();
    assert!(e.is_empty(), "{e:?}");
    let v = mass_props(&b.unwrap()).volume;
    assert!((v - (1200.0 - HOLE)).abs() < 1e-6, "{v}");
}

#[test]
fn the_features_after_one_that_cannot_be_read_stay_editable() {
    let o = read(&["Boss-Extrude1"]);
    assert!(o.exact() && o.prefix == 0, "{:?}", o.fallback);
    assert_eq!((status(&o, "Boss-Extrude1"), status(&o, "Cut-Extrude1")), (Status::Kept, Status::Rebuilt));
    let first = &o.features[0];
    assert_eq!((first.get_str("type"), first.get("state").and_then(|x| x.as_f64()), first.get("replace").and_then(|x| x.as_bool())), (Some("importBody"), Some(1.0), Some(true)));
    assert!(o.features.iter().any(|f| f.get_str("type") == Some("extrude")));
    let (b, e) = prefix::regen_part(&o.part_json(Some(&file()))).unwrap();
    assert!(e.is_empty(), "{e:?}");
    assert!((mass_props(&b.unwrap()).volume - (1000.0 - HOLE)).abs() < 1e-6);
}

#[test]
fn a_history_read_whole_or_not_at_all_is_as_before() {
    let whole = read(&[]);
    assert!(whole.exact() && whole.steps.iter().all(|s| s.status != Status::Kept));
    let none = read(&["Boss-Extrude1", "Cut-Extrude1"]);
    assert!(none.steps.iter().all(|s| s.status != Status::Kept), "one kept step alone is no history: the solid is read from its shape");
    // switched off, the reading ends at the first feature it does not know
    let was = kept::enable(false);
    let o = read(&["Cut-Extrude1"]);
    kept::enable(was);
    assert!(!o.exact() && o.steps.iter().all(|s| s.status != Status::Kept));
}
