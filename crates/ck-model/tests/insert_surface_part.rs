//! A part with surface bodies inserted into an assembly: a component is solid bodies only, so the surfaces are not carried,
//! and the insert says so (`insertPartSurfaces`) naming the component instead of the part vanishing without a word.
use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, RegenResult};
use ck_model::Part;

struct Exec(Brep);
impl FeatureExec for Exec {
    fn face_count(&self) -> Option<usize> {
        self.0.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.0.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.0.exec(s, f)
    }
}

fn run(doc: &str) -> (RegenResult, Brep) {
    let part = Part::parse(doc).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    (r, ex.0)
}

fn doc(features: &[String]) -> String {
    format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","))
}

fn ins(id: &str, name: &str, part: &str) -> String {
    format!(r#"{{"type":"insertPart","id":"{id}","name":"{name}","part":{part}}}"#)
}

const BOX: [&str; 2] = [
    r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":10,"y":0},{"id":"p3","x":10,"y":10},{"id":"p4","x":0,"y":10}],"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]}"#,
    r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":5}"#,
];

fn box_features() -> Vec<String> {
    BOX.iter().map(|s| s.to_string()).collect()
}

/// An `importStep` of an open shell (a box with one face removed, written by the kernel's own writer): a surface body.
fn open_shell(id: &str) -> String {
    let (r, br) = run(&doc(&box_features()));
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    let mut b = br.body.unwrap();
    let f = b.face_ids().next().unwrap();
    ck_topo::edit::delete_face(&mut b, f);
    ck_topo::region::rebuild_lumps(&mut b);
    let step = ck_io::step::write_step(&b, "synthetic", &ck_io::step::StepOpts { unix_ms: 0.0 });
    format!(r#"{{"type":"importStep","id":"{id}","step":{}}}"#, ck_json::to_string(&Json::Str(step)))
}

fn warned(r: &RegenResult) -> Vec<(String, f64, String)> {
    r.warnings
        .iter()
        .filter(|w| w.error.code == "insertPartSurfaces")
        .map(|w| {
            let p = |k: &str| w.error.params.iter().find(|(n, _)| n == k).map(|(_, v)| v.clone()).unwrap();
            (w.feature.clone(), p("surfaces").as_f64().unwrap(), p("detail").as_str().unwrap().to_string())
        })
        .collect()
}

#[test]
fn a_surface_only_part_is_named_in_a_warning() {
    let sheet = doc(&[open_shell("F1")]);
    let (own, br) = run(&sheet);
    assert!(own.errors.is_empty(), "{:?}", own.errors);
    assert_eq!(br.surfs.len(), 1, "the part's own regen has the surface body");
    let (r, br) = run(&doc(&[ins("J1", "Guard", &sheet)]));
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    assert!(br.asm.components.is_empty());
    let w = warned(&r);
    assert_eq!(w.len(), 1, "{w:?}");
    assert_eq!((w[0].0.as_str(), w[0].1), ("J1", 1.0));
    assert!(w[0].2.contains("Guard"), "{}", w[0].2);
}

#[test]
fn a_part_with_a_solid_and_a_surface_keeps_the_solid_and_warns() {
    let mut f = box_features();
    f.push(open_shell("F3"));
    let (r, br) = run(&doc(&[ins("J1", "Mixed", &doc(&f))]));
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    assert_eq!(br.asm.components.len(), 1);
    assert_eq!(br.body.unwrap().num_faces(), 6);
    assert_eq!(warned(&r).len(), 1);
}

#[test]
fn a_surface_part_inside_a_sub_assembly_is_warned_on_the_outer_insert() {
    let sub = doc(&[ins("J1", "Guard", &doc(&[open_shell("F1")]))]);
    let (r, _) = run(&doc(&[ins("K1", "Sub", &sub), ins("K2", "Sub again", &sub)]));
    let w = warned(&r);
    assert_eq!(w.iter().map(|w| w.0.as_str()).collect::<Vec<_>>(), ["K1", "K2"], "{w:?}");
    assert!(w[0].2.contains("Sub"), "{}", w[0].2);
}

#[test]
fn a_solid_part_is_not_warned() {
    let (r, _) = run(&doc(&[ins("J1", "Box", &doc(&box_features()))]));
    assert!(warned(&r).is_empty() && r.errors.is_empty());
}
