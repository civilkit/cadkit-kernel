//! `importBody` of a SolidWorks file with `state` and `base`: one step of the file's history put on the body so far
//! (`features/import_state.rs`). The file is the small cube with a 5 mm hole of `ck-sldprt` (tests/fixtures, SOURCES.txt
//! there): it keeps the plain cube (state 1) and the cube with the hole (state 0).
use ck_core::linalg::Vec3;
use ck_json::Json;
use ck_model::features::import_body::sort_sldprt_state;
use ck_model::features::import_state::{digest, step, FOLLOWED, NOT_FOLLOWED};
use ck_model::features::import_step::blob_key;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

struct Exec(Brep);
impl FeatureExec for Exec {
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.0.exec(s, f)
    }
}

const HOLE: f64 = 62.5 * std::f64::consts::PI;

fn file() -> Vec<u8> {
    std::fs::read(std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../ck-sldprt/tests/fixtures/sw2022_cube_hole_5mm.sldprt")).unwrap()
}

/// The part `features` with the file in its blob table (`{key}` is replaced by its key): the body and the errors.
fn run(features: &str) -> (Body, Vec<String>) {
    let (b, e, _) = run_all(features);
    (b, e)
}

/// [`run`] with the warnings.
fn run_all(features: &str) -> (Body, Vec<String>, Vec<String>) {
    let text = ck_text::base64_encode(&file());
    let key = blob_key(&text);
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"blobs":{{"{key}":"{text}"}},"features":[{}]}}"#, features.replace("{key}", &key))).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let codes = |v: &[regen::RegenError]| v.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect();
    (ex.0.body.clone().unwrap_or_default(), codes(&r.errors), codes(&r.warnings))
}

fn vol(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

fn names(b: &Body) -> Vec<String> {
    let mut v: Vec<String> = b.face_ids().map(|f| b.face_id_str(f)).collect();
    v.sort();
    v
}

/// The file's cube on its own.
const CUBE: &str = r#"{"type":"importBody","id":"F3","format":"sldprt","blob":"{key}","state":1,"replace":true}"#;

/// The hole as a step read on the cube.
fn hole(names: &str) -> String {
    let cube = sort_sldprt_state(&file(), 1, "F3").unwrap().solid;
    let basis = ck_json::to_string(&Json::Arr(digest(&cube).into_iter().map(Json::Num).collect()));
    format!(r#"{{"type":"importBody","id":"F4","format":"sldprt","blob":"{{key}}","state":0,"base":1,"basis":{basis},"names":{names},"from":{{"id":9,"name":"Cut","kind":"SurfaceCut"}},"reason":"not read"}}"#)
}

/// A box that holds the file's cube with `more` to spare on four sides (the hole still comes out at both ends), moved by
/// `dx`.
fn around(more: f64, dx: f64) -> String {
    let (lo, hi) = sort_sldprt_state(&file(), 1, "F3").unwrap().solid.bbox();
    let round = sort_sldprt_state(&file(), 0, "F3").unwrap().solid;
    let axis = round.faces.iter().find_map(|f| match &f.surface { ck_geom::surface::Surface::Cylinder { frame, .. } => Some(frame.z), _ => None }).unwrap();
    let side = |a: f64| if a.abs() > 0.5 { 0.0 } else { more };
    let more = Vec3::new(side(axis.x), side(axis.y), side(axis.z));
    let (lo, hi) = (lo - more + Vec3::new(dx, 0.0, 0.0), hi + more + Vec3::new(dx, 0.0, 0.0));
    let p = |id: &str, x: f64, y: f64| format!(r#"{{"id":"{id}","x":{x},"y":{y}}}"#);
    let l = |id: &str, a: &str, b: &str| format!(r#"{{"id":"{id}","type":"line","p1":"{a}","p2":"{b}"}}"#);
    let points = [p("p1", lo.x, lo.y), p("p2", hi.x, lo.y), p("p3", hi.x, hi.y), p("p4", lo.x, hi.y)].join(",");
    let lines = [l("e1", "p1", "p2"), l("e2", "p2", "p3"), l("e3", "p3", "p4"), l("e4", "p4", "p1")].join(",");
    format!(
        r#"{{"type":"plane","id":"F9","base":{{"kind":"std","id":"front"}},"offset":{}}},{{"type":"sketch","id":"F1","plane":{{"kind":"feature","id":"F9"}},"points":[{points}],"entities":[{lines}],"constraints":[]}},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{}}}"#,
        lo.z,
        hi.z - lo.z
    )
}

#[test]
fn a_state_is_the_solid_the_file_keeps_there() {
    let (b, e) = run(CUBE);
    assert!(e.is_empty(), "{e:?}");
    assert_eq!(b.num_faces(), 6);
    assert!((vol(&b) - 1000.0).abs() < 1e-6, "{}", vol(&b));
    let (b, e) = run(&CUBE.replace("\"state\":1", "\"state\":0"));
    assert!(e.is_empty(), "{e:?}");
    assert!(b.num_faces() == 7 && (vol(&b) - (1000.0 - HOLE)).abs() < 1e-6, "{}", vol(&b));
}

#[test]
fn a_step_on_the_body_it_was_read_on_gives_the_files_solid_with_the_names_of_that_body() {
    let (b, e) = run(&format!("{CUBE},{}", hole(r#"{"I1F1":"F3.I1F6","I1F3":"F3.I1F2"}"#)));
    assert!(e.is_empty(), "{e:?}");
    assert!(b.num_faces() == 7 && (vol(&b) - (1000.0 - HOLE)).abs() < 1e-6, "{}", vol(&b));
    // the two faces that were there keep their names, the others are the step's own
    assert_eq!(names(&b), ["F3.I1F2", "F3.I1F6", "F4.I1F2", "F4.I1F4", "F4.I1F5", "F4.I1F6", "F4.I1F7"]);
}

/// The body before the step was edited (a larger box in place of the cube): the step takes away what it took from the
/// file's cube and leaves the edit.
#[test]
fn a_step_on_an_edited_body_changes_what_it_changed_in_the_file() {
    let (whole, e) = run(&around(3.0, 0.0));
    assert!(e.is_empty() && (vol(&whole) - 2560.0).abs() < 1e-6, "{e:?} {}", vol(&whole));
    let (b, e, w) = run_all(&format!("{},{}", around(3.0, 0.0), hole("{}")));
    assert!(e.is_empty(), "{e:?}");
    assert_eq!(w, [format!("F4:{FOLLOWED}")], "what it was meant to do is not known, so it says that it followed");
    assert!((vol(&b) - (2560.0 - HOLE)).abs() < 1e-6, "{}", vol(&b));
    // the faces of the box keep their names
    for n in names(&whole) {
        assert!(names(&b).contains(&n), "{n} is gone: {:?}", names(&b));
    }
}

/// Where the edited body has nothing of what the step changed, the step says so and leaves the edited body: never the
/// file's solid in its place.
#[test]
fn a_step_that_cannot_follow_an_edit_is_an_error_and_keeps_the_edit() {
    let (b, e) = run(&format!("{},{}", around(3.0, 500.0), hole("{}")));
    assert_eq!(e, [format!("F4:{NOT_FOLLOWED}")]);
    assert!((vol(&b) - 2560.0).abs() < 1e-6, "{}", vol(&b));
    // no body at all before it
    let (_, e) = run(&hole("{}"));
    assert!(e.len() == 1 && e[0].starts_with("F4:"), "{e:?}");
}

#[test]
fn a_state_the_file_does_not_have_is_refused() {
    let with = |s: &str| run(&format!("{CUBE},{}", hole("{}").replace("\"state\":0,\"base\":1", s))).1;
    for s in [r#""state":1,"base":1"#, r#""state":1,"base":0"#, r#""base":1"#, r#""state":0.5,"base":1"#, r#""state":-1,"base":1"#, r#""state":"0","base":1"#] {
        assert_eq!(with(s), ["F4:importBodyInvalid"], "{s}");
    }
    assert_eq!(run(&CUBE.replace("\"state\":1", "\"state\":7")).1, ["F3:importBodyInvalid"]);
}

/// The numbers that tell an edited body: the same for a copy, another for a hole turned about the axis of the part (which
/// leaves volume, area and centre of mass alone) and for an edge moved by a hundredth of a millimetre.
#[test]
fn an_edit_shows_in_the_digest() {
    let b = sort_sldprt_state(&file(), 0, "F3").unwrap().solid;
    let far = |x: &Body| digest(&b).iter().zip(digest(x)).map(|(p, q)| (p - q).abs()).fold(0.0, f64::max);
    assert_eq!(far(&b.clone()), 0.0);
    let mut moved = b.clone();
    moved.transform(&ck_core::xform::Xform::translation(Vec3::new(0.01, 0.0, 0.0)));
    assert!(far(&moved) > 1e-3, "{}", far(&moved));
}

/// A step the file has no solid before (`basis` without `base`) stands on the body it was read on, and says so on any other.
#[test]
fn a_step_with_no_solid_before_it_never_replaces_an_edited_body() {
    let hole = hole("{}").replace("\"base\":1,", "");
    let (b, e, w) = run_all(&format!("{CUBE},{hole}"));
    assert!(e.is_empty() && w.is_empty(), "{e:?} {w:?}");
    assert!((vol(&b) - (1000.0 - HOLE)).abs() < 1e-6, "{}", vol(&b));
    let (b, e) = run(&format!("{},{hole}", around(3.0, 0.0)));
    assert_eq!(e, [format!("F4:{NOT_FOLLOWED}")]);
    assert!((vol(&b) - 2560.0).abs() < 1e-6, "{}", vol(&b));
}

/// A block `w` x 20 x `h` from the origin, and the discs `(x, radius, z, height, op)` on or in it.
fn block(w: f64, h: f64, discs: &[(f64, f64, f64, f64, &str)]) -> Body {
    let mut v = vec![format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"a","x":0,"y":0}},{{"id":"b","x":{w},"y":0}},{{"id":"c","x":{w},"y":20}},{{"id":"d","x":0,"y":20}}],"entities":[{{"id":"e1","type":"line","p1":"a","p2":"b"}},{{"id":"e2","type":"line","p1":"b","p2":"c"}},{{"id":"e3","type":"line","p1":"c","p2":"d"}},{{"id":"e4","type":"line","p1":"d","p2":"a"}}],"constraints":[]}},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{h}}}"#
    )];
    for (i, (x, r, z, d, op)) in discs.iter().enumerate() {
        let (p, s, e) = (3 * i + 3, 3 * i + 4, 3 * i + 5);
        v.push(format!(
            r#"{{"type":"plane","id":"F{p}","base":{{"kind":"std","id":"front"}},"offset":{z}}},{{"type":"sketch","id":"F{s}","plane":{{"kind":"feature","id":"F{p}"}},"points":[{{"id":"o","x":{x},"y":10}}],"entities":[{{"id":"c1","type":"circle","c":"o","r":{r}}}],"constraints":[]}},{{"type":"extrude","id":"F{e}","op":"{op}","sketch":"F{s}","end":"blind","depth":{d}{}}}"#,
            if *op == "cut" { r#","flip":true"# } else { "" }
        ));
    }
    let (b, e) = run(&v.join(","));
    assert!(e.is_empty(), "{e:?}");
    b
}

/// What the file did from `before` to `after`, applied to `cur`: the body and whether it followed, or why not.
fn follow(before: &Body, after: &Body, cur: &Body) -> (Body, Result<bool, String>) {
    let basis = ck_json::to_string(&Json::Arr(digest(before).into_iter().map(Json::Num).collect()));
    let f = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{{"type":"importBody","id":"F9","format":"sldprt","blob":"","state":0,"base":1,"basis":{basis}}}]}}"#)).unwrap().features[0].clone();
    let mut br = Brep::new();
    br.body = Some(cur.clone());
    let r = step(&mut br, &f, after, || Ok(before.clone())).map_err(|e| {
        assert_eq!(e.code, NOT_FOLLOWED);
        e.params.iter().find(|p| p.0 == "reason").and_then(|p| p.1.as_str()).unwrap_or_default().to_string()
    });
    (br.body.unwrap(), r)
}

/// Every way a step can come out wrong on an edited body without a boolean failing is refused, and the edited body stays.
#[test]
fn a_step_that_would_come_out_wrong_on_an_edited_body_is_refused() {
    let plain = block(30.0, 10.0, &[]);
    let refused = |after: &Body, cur: &Body, why: &str| {
        let (b, r) = follow(&plain, after, cur);
        assert_eq!(r, Err(why.to_string()));
        assert!((vol(&b) - vol(cur)).abs() < 1e-9 && names(&b) == names(cur), "{why}");
    };
    // a boss on the top: it stays joined to a higher block, and floats above a lower one or beside a shorter one
    let boss = block(30.0, 10.0, &[(24.0, 3.0, 10.0, 5.0, "add")]);
    let disc = |r: f64, h: f64| std::f64::consts::PI * r * r * h;
    let (b, r) = follow(&plain, &boss, &block(30.0, 12.0, &[]));
    assert!(r == Ok(true) && (vol(&b) - (7200.0 + disc(3.0, 3.0))).abs() < 1e-6, "{r:?} {}", vol(&b));
    refused(&boss, &block(30.0, 8.0, &[]), "otherBodies");
    refused(&boss, &block(15.0, 10.0, &[]), "otherBodies");
    // a pocket from the top: in a higher block it is a cavity
    let pocket = block(30.0, 10.0, &[(24.0, 3.0, 6.0, 4.0, "cut")]);
    refused(&pocket, &block(30.0, 15.0, &[]), "otherBodies");
    // two pockets, one of them where the shorter block has nothing
    let two = block(30.0, 10.0, &[(6.0, 3.0, 6.0, 4.0, "cut"), (24.0, 3.0, 6.0, 4.0, "cut")]);
    refused(&two, &block(15.0, 10.0, &[]), "cutNoEffect");
    // the step did nothing to the solid itself
    refused(&plain, &block(15.0, 10.0, &[]), "noDifference");
}

/// The second axis of an ellipse moves neither the ends nor the middle of its edge.
#[test]
fn another_ellipse_shows_in_the_digest() {
    let rod = |b: f64| {
        let (x, e) = run(&format!(r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"o","x":0,"y":0}},{{"id":"q","x":10,"y":0}}],"entities":[{{"id":"e1","type":"ellipse","c":"o","p":"q","r":{b}}}],"constraints":[]}},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":5}}"#));
        assert!(e.is_empty(), "{e:?}");
        digest(&x)
    };
    let far = rod(6.0).iter().zip(rod(6.05)).map(|(p, q)| (p - q).abs()).fold(0.0, f64::max);
    assert!(far > 1e-3, "{far}");
}
