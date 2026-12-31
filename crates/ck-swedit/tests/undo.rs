//! Histories that start from imported bodies (`undo.rs`): the file's solid with the later steps' material undone is
//! the starting body, and the later steps are read back on it as editable features.

use ck_json::Json;
use ck_recog::rebuild;
use ck_sldprt::meta::{SwDim, SwFeature};
use ck_swedit::prefix::regen_part;
use ck_swedit::{rebuild_history, Outcome, Status, Tagged};
use ck_topo::body::{Body, FaceName};
use std::rc::Rc;

fn steps(o: &Outcome) -> Vec<String> {
    o.steps.iter().map(|s| format!("{} {:?} {}", s.name, s.status, s.note)).collect()
}

/// The body of `src` (our features), tagged as the file would tag it: every face with the number of the feature
/// that made it, `kinds` giving the SolidWorks kind of a feature (default: extrude) and the source features' faces
/// standing for an imported body. The start body is the same solid with its faces named as an `importBody` `F1`
/// names them.
fn run(src: &str, kinds: &[(i64, &str, &str)]) -> Outcome {
    run_without(src, kinds, &[])
}

/// [`run`], with the features `unlisted` left out of the file's feature list (their faces keep their tags).
fn run_without(src: &str, kinds: &[(i64, &str, &str)], unlisted: &[i64]) -> Outcome {
    let fs = match ck_json::parse(src).unwrap() {
        Json::Arr(a) => a,
        _ => panic!("array expected"),
    };
    let (body, errs) = rebuild::rebuild(&fs).unwrap();
    assert!(errs.is_empty(), "original regen errors {errs:?}");
    let body = body.expect("body");
    let mut tags = vec![vec![]; body.faces.len()];
    for fid in body.face_ids() {
        // (a copy a mirror or pattern made carries that feature's tag, as SolidWorks tags it)
        let nm = &body.face(fid).name;
        let copy = nm.suffix.rsplit('@').next().filter(|_| nm.suffix.contains('@')).and_then(|s| s.strip_prefix('F')?.split('.').next()?.parse::<i64>().ok());
        if let Some(t) = copy.or_else(|| nm.feature[1..].parse::<i64>().ok()) {
            tags[fid.idx()] = vec![(t, 0)];
        }
    }
    let sw: Vec<SwFeature> = fs
        .iter()
        .map(|f| {
            let id: i64 = f.get_str("id").unwrap()[1..].parse().unwrap();
            let cut = f.get_str("op") == Some("cut");
            let (kind, name) = match (kinds.iter().find(|k| k.0 == id), f.get_str("type").unwrap()) {
                (Some(k), _) => (k.1.to_string(), k.2.to_string()),
                (None, "sketch") => ("Sketch".into(), format!("Sketch{id}")),
                (None, "plane") => ("RefPlane".into(), format!("Plane{id}")),
                (None, "extrude") if cut => ("Extrusion".into(), format!("Cut-Extrude{id}")),
                (None, "extrude") => ("Boss-Extrude".into(), format!("Boss-Extrude{id}")),
                (None, t) => panic!("{t}"),
            };
            let dims = f.get_f64("depth").map(|d| vec![SwDim { name: "D1".into(), text: d.to_string(), value: Some(d) }]).unwrap_or_default();
            SwFeature { id, name, kind, dims }
        })
        .filter(|f| !unlisted.contains(&f.id))
        .collect();
    let mut start: Body = body.clone();
    for (n, f) in start.faces.iter_mut().enumerate() {
        f.name = FaceName::other("F1", &format!("I1F{}", n + 1));
    }
    rebuild_history(&Tagged { body: &body, tags, features: &sw, unit_mm: 1.0, start: Some(Rc::new(start)) })
}

fn rect(id: &str, plane: &str, x0: f64, y0: f64, x1: f64, y1: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{{"id":"p1","x":{x0},"y":{y0}}},{{"id":"p2","x":{x1},"y":{y0}}},{{"id":"p3","x":{x1},"y":{y1}}},{{"id":"p4","x":{x0},"y":{y1}}}],"entities":[{{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"line","p1":"p2","p2":"p3"}},{{"id":"e3","type":"line","p1":"p3","p2":"p4"}},{{"id":"e4","type":"line","p1":"p4","p2":"p1"}}],"constraints":[]}}"#
    )
}

fn circle(id: &str, plane: &str, x: f64, y: f64, r: f64) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{{"id":"p1","x":{x},"y":{y}}}],"entities":[{{"type":"circle","id":"e1","c":"p1","r":{r}}}],"constraints":[]}}"#)
}

const TOP: &str = r#"{"kind":"std","id":"top"}"#;

/// An imported block, then a boss on its top and a hole through both: the starting body is the file's solid with the
/// hole filled and the boss taken off, and both steps rebuild on it to the file's solid exactly.
#[test]
fn imported_block_then_boss_and_hole() {
    let top10 = r#"{"kind":"feature","id":"F3"}"#;
    let src = format!(
        r#"[{},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}},
{{"type":"plane","id":"F3","mode":"offset","base":{TOP},"offset":10}},
{},{{"type":"extrude","id":"F5","op":"add","sketch":"F4","end":"blind","depth":6}},
{},{{"type":"extrude","id":"F7","op":"cut","sketch":"F6","end":"through","flip":true}}]"#,
        rect("F1", TOP, -30.0, -20.0, 30.0, 20.0),
        rect("F4", top10, -10.0, -8.0, 14.0, 8.0),
        circle("F6", TOP, 4.0, 0.0, 3.0),
    );
    let o = run(&src, &[(2, "Imported", "Imported1")]);
    assert!(o.exact(), "{:?}\n{:#?}", o.fallback, steps(&o));
    let names: Vec<&str> = o.steps.iter().filter(|s| s.status == Status::Rebuilt).map(|s| s.name.as_str()).collect();
    assert_eq!(names, ["Imported1", "Boss-Extrude5", "Cut-Extrude7"], "{:#?}", steps(&o));
    // the document: the file's solid, the two undo tools (the hole's first), then the steps themselves
    assert_eq!(o.features[0].get_str("type"), Some("importBody"));
    let undo: Vec<&str> = o.features.iter().filter_map(|f| f.get_str("name")).filter(|n| n.starts_with("Undo")).collect();
    assert_eq!(undo, ["Undo Cut-Extrude7", "Undo Boss-Extrude5"]);
}

/// A block read back as usual, a body joined by `Combine` (its faces carry the Combine's tag: nothing to read them
/// from), then a cut: the block stays editable, the Combine step is the file's solid with the cut undone, and the cut
/// rebuilds on it.
#[test]
fn combine_then_cut() {
    let src = format!(
        r#"[{},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}},
{},{{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"blind","depth":25}},
{},{{"type":"extrude","id":"F6","op":"cut","sketch":"F5","end":"through","flip":true}}]"#,
        rect("F1", TOP, -30.0, -20.0, 30.0, 20.0),
        circle("F3", TOP, -15.0, 0.0, 8.0),
        circle("F5", TOP, 15.0, 0.0, 4.0),
    );
    let o = run(&src, &[(4, "Combine", "Combine1")]);
    assert!(o.exact(), "{:?}\n{:#?}", o.fallback, steps(&o));
    let names: Vec<&str> = o.steps.iter().filter(|s| s.status == Status::Rebuilt).map(|s| s.name.as_str()).collect();
    assert_eq!(names, ["Boss-Extrude2", "Combine1", "Cut-Extrude6"], "{:#?}", steps(&o));
    assert!(o.features.iter().any(|f| f.get_str("type") == Some("importBody")));
}

/// End to end on a committed fixture: a cube with a hole whose cube is taken for an imported body. The part document
/// (with the file in its `blobs`) regenerates through the real `importBody` to exactly the plain import.
#[test]
fn fixture_imported_cube_then_hole() {
    let file = std::fs::read(std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../ck-sldprt/tests/fixtures/sw2022_cube_hole_5mm.sldprt")).unwrap();
    let mut imp = ck_sldprt::import_sldprt(&file).unwrap();
    // the first feature that made faces (the cube's extrude) becomes an imported body
    let made: Vec<i64> = imp.face_tags.iter().flat_map(|t| t.sw_ids.iter().map(|i| i.feature)).collect();
    let first = imp.meta.features.iter_mut().find(|f| ck_swedit::classify(f) != ck_swedit::Class::Skip && made.contains(&f.id)).unwrap();
    first.kind = "Imported".into();
    let o = rebuild_history(&Tagged::from_import(&imp));
    assert!(o.exact(), "{:?} {:#?}", o.fallback, steps(&o));
    assert!(o.steps.iter().filter(|s| s.status == Status::Rebuilt).count() >= 2, "{:#?}", steps(&o));
    let (b, errs) = regen_part(&o.part_json(Some(&file))).unwrap();
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    let p = ck_model::features::import_body::sort_sldprt(imp.body.clone(), &imp.parts, "import", None).solid;
    let v = ck_swedit::fastverify::verify(&p, &b);
    assert!(v.exact, "rel {} area {}", v.rel, v.area_rel);
}

#[test]
fn sources_need_a_later_step() {
    let f = |id: i64, kind: &str| SwFeature { id, name: format!("{kind}{id}"), kind: kind.into(), dims: vec![] };
    let feats = [f(1, "Imported"), f(2, "Combine"), f(3, "Extrusion")];
    let tags = vec![vec![(1, 77)], vec![(2, 55)], vec![(3, 83)]];
    assert_eq!(ck_swedit::undo::sources(&feats, &tags).map(|s| s.len()), Some(2));
    assert_eq!(ck_swedit::undo::sources(&feats, &tags[..2]), None);
    // (a source run after steps read back as usual starts the body there)
    let feats = [f(1, "Extrusion"), f(2, "Combine"), f(3, "Extrusion")];
    assert_eq!(ck_swedit::undo::sources(&feats, &tags).map(|s| s.into_iter().collect::<Vec<_>>()), Some(vec![2]));
}

/// An imported block whose two long top edges a later fillet rounds, then a hole: the fillet's material is put back
/// on the file's solid (the corner wedge along each edge, added), so the fillet and the hole rebuild on the starting
/// body to the file's solid exactly.
#[test]
fn imported_block_then_fillet_and_hole() {
    let src = format!(
        r#"[{},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}},
{{"type":"fillet","id":"F3","radius":3,"edges":[{{"faces":["F2.C1","F2.S.e1"],"at":[0,-20,10]}},{{"faces":["F2.C1","F2.S.e3"],"at":[0,20,10]}}]}},
{},{{"type":"extrude","id":"F5","op":"cut","sketch":"F4","end":"through","flip":true}}]"#,
        rect("F1", TOP, -30.0, -20.0, 30.0, 20.0),
        circle("F4", TOP, 4.0, 0.0, 3.0),
    );
    let o = run(&src, &[(2, "Imported", "Imported1"), (3, "Fillet", "Fillet3")]);
    assert!(o.exact(), "{:?}\n{:#?}", o.fallback, steps(&o));
    let names: Vec<&str> = o.steps.iter().filter(|s| s.status == Status::Rebuilt).map(|s| s.name.as_str()).collect();
    assert_eq!(names, ["Imported1", "Fillet3", "Cut-Extrude5"], "{:#?}", steps(&o));
    let undo: Vec<&str> = o.features.iter().filter_map(|f| f.get_str("name")).filter(|n| n.starts_with("Undo")).collect();
    assert_eq!(undo, ["Undo Cut-Extrude5", "Undo Fillet3", "Undo Fillet3"]);
    assert!(o.features.iter().any(|f| f.get_str("type") == Some("fillet")));
}

/// An imported block with a round boss on it, then a fillet of the concave edge at the boss's foot (a torus strip)
/// and a hole: the round's material is cut away by the revolve of the corner section, and both steps rebuild on the
/// starting body to the file's solid exactly.
#[test]
fn imported_boss_then_foot_round() {
    let src = format!(
        r#"[{},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}},
{{"type":"plane","id":"F3","mode":"offset","base":{TOP},"offset":10}},
{},{{"type":"extrude","id":"F5","op":"add","sketch":"F4","end":"blind","depth":8}},
{{"type":"fillet","id":"F6","radius":2,"edges":[{{"faces":["F2.C1","F5.S.e1"],"at":[-2,0,10]}}]}},
{},{{"type":"extrude","id":"F8","op":"cut","sketch":"F7","end":"through","flip":true}}]"#,
        rect("F1", TOP, -30.0, -20.0, 30.0, 20.0),
        circle("F4", r#"{"kind":"feature","id":"F3"}"#, -10.0, 0.0, 8.0),
        circle("F7", TOP, 15.0, 0.0, 3.0),
    );
    let o = run(&src, &[(2, "Imported", "Imported1"), (5, "Combine", "Combine1"), (6, "Fillet", "Fillet6")]);
    assert!(o.exact(), "{:?}\n{:#?}", o.fallback, steps(&o));
    let names: Vec<&str> = o.steps.iter().filter(|s| s.status == Status::Rebuilt).map(|s| s.name.as_str()).collect();
    assert_eq!(names, ["Imported1", "Fillet6", "Cut-Extrude8"], "{:#?}", steps(&o));
    let tools: Vec<&str> = o.features.iter().filter(|f| f.get_str("name") == Some("Undo Fillet6")).filter_map(|f| f.get_str("type")).collect();
    assert_eq!(tools, ["revolve"]);
}

/// An imported block on one side of the right plane, a hole in it, then a mirror of the whole body in that plane:
/// the mirror's material is undone by cutting away the copy's side, so the hole and the mirror both rebuild on the
/// starting body (the hole once, its copy by the mirror) to the file's solid exactly.
#[test]
fn imported_block_then_hole_and_body_mirror() {
    let src = format!(
        r#"[{},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}},
{},{{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"through","flip":true}},
{{"type":"mirror","id":"F5","seeds":[],"plane":{{"kind":"std","id":"right"}},"body":true}}]"#,
        rect("F1", TOP, 0.0, -20.0, 30.0, 20.0),
        circle("F3", TOP, 15.0, 5.0, 3.0),
    );
    let o = run(&src, &[(2, "Imported", "Imported1"), (5, "Mirror", "Mirror5")]);
    assert!(o.exact(), "{:?}\n{:#?}", o.fallback, steps(&o));
    let names: Vec<&str> = o.steps.iter().filter(|s| s.status == Status::Rebuilt).map(|s| s.name.as_str()).collect();
    assert_eq!(names, ["Imported1", "Cut-Extrude4", "Mirror5"], "{:#?}", steps(&o));
    assert!(o.features.iter().any(|f| f.get_str("type") == Some("mirror") && f.get("body") == Some(&Json::Bool(true))));
    let undo: Vec<&str> = o.features.iter().filter_map(|f| f.get_str("name")).filter(|n| n.starts_with("Undo")).collect();
    assert_eq!(undo, ["Undo Mirror5", "Undo Cut-Extrude4"]);
}

/// An imported block with only a round boss on its top: the boss's material is cut away from the file's solid (a cut
/// whose tool is exactly the boss), and the boss rebuilds on that starting body to the file's solid.
#[test]
fn imported_block_then_round_boss() {
    let src = format!(
        r#"[{},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}},
{{"type":"plane","id":"F3","mode":"offset","base":{TOP},"offset":10}},
{},{{"type":"extrude","id":"F5","op":"add","sketch":"F4","end":"blind","depth":1}}]"#,
        rect("F1", TOP, -30.0, -20.0, 30.0, 20.0),
        circle("F4", r#"{"kind":"feature","id":"F3"}"#, 0.0, 0.0, 2.635482252),
    );
    let o = run(&src, &[(2, "Imported", "Imported1")]);
    assert!(o.exact(), "{:?}\n{:#?}", o.fallback, steps(&o));
    let names: Vec<&str> = o.steps.iter().filter(|s| s.status == Status::Rebuilt).map(|s| s.name.as_str()).collect();
    assert_eq!(names, ["Imported1", "Boss-Extrude5"], "{:#?}", steps(&o));
}

/// An imported block and a second block whose feature the file's tree does not list (its faces carry an id no listed
/// feature has): nothing reads that feature back, so the whole solid is the imported body, one exact `importBody`.
#[test]
fn imported_block_and_an_unlisted_feature() {
    let src = format!(
        r#"[{},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}},
{},{{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"blind","depth":25}}]"#,
        rect("F1", TOP, -30.0, -20.0, 30.0, 20.0),
        circle("F3", TOP, -15.0, 0.0, 8.0),
    );
    let was = ck_swedit::imported::recognise(false);
    let o = run_without(&src, &[(2, "Imported", "Imported1")], &[3, 4]);
    ck_swedit::imported::recognise(was);
    assert!(o.exact(), "{:?}\n{:#?}", o.fallback, steps(&o));
    assert_eq!(o.features.len(), 1);
    assert_eq!(o.features[0].get_str("type"), Some("importBody"));
    // (as the import does it: the solid's shape is read into features of its own, the block and the boss)
    let o = run_without(&src, &[(2, "Imported", "Imported1")], &[3, 4]);
    assert!(o.exact() && o.fallback.is_none(), "{:?}\n{:#?}", o.fallback, steps(&o));
    let types: Vec<&str> = o.features.iter().filter_map(|f| f.get_str("type")).filter(|t| *t != "plane").collect();
    assert_eq!(types, ["sketch", "extrude", "sketch", "extrude"]);
    assert_eq!(o.steps[0].status, ck_swedit::Status::Rebuilt);
    assert!(o.steps[0].note.contains("recognised from its shape"), "{}", o.steps[0].note);
    // (with the feature listed, its faces are its own: not the imported body's)
    let o = run(&src, &[(2, "Imported", "Imported1")]);
    assert!(!(o.features.len() == 1 && o.features[0].get_str("type") == Some("importBody")), "{:#?}", steps(&o));
}

/// A body that none of the listed features made (the file kept the body of another configuration): nothing of the history
/// can be read, so the features come from the solid's shape, and the notes say so. With recognition off it stays plain.
#[test]
fn a_body_of_another_configuration_is_read_from_its_shape() {
    let src = format!(
        r#"[{},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}},
{},{{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"blind","depth":25}}]"#,
        rect("F1", TOP, -30.0, -20.0, 30.0, 20.0),
        circle("F3", TOP, -15.0, 0.0, 8.0),
    );
    let was = ck_swedit::imported::recognise(false);
    let o = run_without(&src, &[], &[2, 4]);
    ck_swedit::imported::recognise(was);
    assert!(!o.editable() && o.fallback.as_ref().is_some_and(|f| f.contains("no feature rebuilt")), "{:?}", o.fallback);
    let o = run_without(&src, &[], &[2, 4]);
    assert!(o.exact(), "{:?}", o.fallback);
    let types: Vec<&str> = o.features.iter().filter_map(|f| f.get_str("type")).filter(|t| *t != "plane").collect();
    assert_eq!(types, ["sketch", "extrude", "sketch", "extrude"]);
    assert!(o.steps.iter().all(|s| s.status == Status::Skipped) && o.ranges.len() == o.steps.len());
    assert!(o.notes[0].contains("no feature rebuilt") && o.notes[0].contains("recognised from the solid's shape"), "{:?}", o.notes);
}

/// An imported plate whose bore the file keeps in two half walls: the rebuild has the bore in one face, and that is the
/// same solid. Recognised, not left as one import for the face count.
#[test]
fn imported_plate_with_a_bore_in_halves() {
    use ck_geom::{curve::Curve, surface::Surface};
    let src = format!(
        r#"[{},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}},
{},{{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"blind","depth":10,"flip":true}}]"#,
        rect("F1", TOP, -30.0, -20.0, 30.0, 20.0),
        circle("F3", TOP, -15.0, 0.0, 8.0),
    );
    let Json::Arr(fs) = ck_json::parse(&src).unwrap() else { panic!("array expected") };
    let mut body = rebuild::rebuild(&fs).unwrap().0.expect("body");
    let wall = body.face_ids().find(|&f| matches!(body.face(f).surface, Surface::Cylinder { .. })).expect("a bore");
    let rings: Vec<_> = body.face_edges(wall).into_iter().filter(|&e| matches!(body.edge(e).curve, Curve::Circle { .. })).collect();
    let mut vs = vec![];
    for e in rings {
        let t = (body.edge(e).t0 + body.edge(e).t1) / 2.0;
        vs.push(ck_topo::edit::split_edge(&mut body, e, t).0);
    }
    let (p, q) = (body.vertex(vs[0]).p, body.vertex(vs[1]).p);
    let name = body.face(wall).name.clone();
    ck_topo::edit::split_face(&mut body, wall, vs[0], vs[1], Curve::Line { o: p, d: (q - p).normalize() }, 0.0, (q - p).len(), None, name).unwrap();
    assert_eq!(body.num_faces(), 8);
    let sw = [SwFeature { id: 2, name: "Imported1".into(), kind: "Imported".into(), dims: vec![] }];
    let o = rebuild_history(&Tagged { body: &body, tags: vec![vec![(2, 0)]; body.faces.len()], features: &sw, unit_mm: 1.0, start: None });
    assert!(o.exact() && o.fallback.is_none(), "{:?}\n{:#?}", o.fallback, steps(&o));
    let types: Vec<&str> = o.features.iter().filter_map(|f| f.get_str("type")).filter(|t| *t != "plane").collect();
    assert_eq!(types, ["sketch", "extrude", "sketch", "hole"], "{:#?}", steps(&o));
}

/// Two imported blocks apart (a part of two bodies), then a boss on one of them: the boss joins that body only (its
/// extrude names the body by `target`), and its undo cuts it away from that body, so the boss rebuilds on the starting
/// body to the file's solid exactly.
#[test]
fn imported_bodies_then_boss_on_one() {
    let top10 = r#"{"kind":"feature","id":"F5"}"#;
    let src = format!(
        r#"[{},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}},
{},{{"type":"extrude","id":"F4","op":"newBody","sketch":"F3","end":"blind","depth":10}},
{{"type":"plane","id":"F5","mode":"offset","base":{TOP},"offset":10}},
{},{{"type":"extrude","id":"F7","op":"add","sketch":"F6","end":"blind","depth":6,"target":"F2.C1"}}]"#,
        rect("F1", TOP, -30.0, -20.0, -5.0, 20.0),
        rect("F3", TOP, 5.0, -20.0, 30.0, 20.0),
        circle("F6", top10, -17.0, 0.0, 5.0),
    );
    let o = run(&src, &[(2, "Imported", "Imported1"), (4, "Imported", "Imported2")]);
    assert!(o.exact(), "{:?}\n{:#?}", o.fallback, steps(&o));
    let names: Vec<&str> = o.steps.iter().filter(|s| s.status == Status::Rebuilt).map(|s| s.name.as_str()).collect();
    assert_eq!(names, ["Imported1", "Boss-Extrude7"], "{:#?}", steps(&o));
    let undo: Vec<&Json> = o.features.iter().filter(|f| f.get_str("name").is_some_and(|n| n.starts_with("Undo"))).collect();
    assert_eq!(undo.len(), 1);
    assert!(undo[0].get("target").is_some(), "{}", ck_json::to_string(undo[0]));
}

/// An imported block, then a cut that takes a slab off its whole top (its only face is the floor; its walls ran
/// through air): the file's solid has no material above the floor, so the cut runs the depth the file lists down to
/// the floor, its material is put back as a block of that depth, and the cut rebuilds on it to the file's solid.
#[test]
fn imported_block_then_slab_cut_of_listed_depth() {
    let top10 = r#"{"kind":"feature","id":"F3"}"#;
    let src = format!(
        r#"[{},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}},
{{"type":"plane","id":"F3","mode":"offset","base":{TOP},"offset":10}},
{},{{"type":"extrude","id":"F5","op":"cut","sketch":"F4","end":"blind","depth":3}}]"#,
        rect("F1", TOP, -30.0, -20.0, 30.0, 20.0),
        rect("F4", top10, -40.0, -30.0, 40.0, 30.0),
    );
    let o = run(&src, &[(2, "Imported", "Imported1")]);
    assert!(o.exact(), "{:?}\n{:#?}", o.fallback, steps(&o));
    let names: Vec<&str> = o.steps.iter().filter(|s| s.status == Status::Rebuilt).map(|s| s.name.as_str()).collect();
    assert_eq!(names, ["Imported1", "Cut-Extrude5"], "{:#?}", steps(&o));
    let cut = o.features.iter().rev().find(|f| f.get_str("type") == Some("extrude")).unwrap();
    assert_eq!(cut.get_f64("depth"), Some(3.0), "{}", ck_json::to_string(cut));
    assert!(o.steps.iter().any(|s| s.name == "Cut-Extrude5" && s.note.contains("the listed depth")), "{:#?}", steps(&o));
}

/// An imported body of two plates joined by a wall (a cavity between the plates), then a hole wizard hole through the
/// upper plate that ends where it leaves the plate: the hole is undone (its wall healed over, or where that does not
/// regenerate, by its own plug: `undo::hole_plug_solid`) and rebuilds on that starting body to the file's solid exactly.
#[test]
fn imported_plates_then_hole_into_the_cavity() {
    let (p4, p10, p14) = (r#"{"kind":"feature","id":"F3"}"#, r#"{"kind":"feature","id":"F6"}"#, r#"{"kind":"feature","id":"F9"}"#);
    let src = format!(
        r#"[{},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":4}},
{{"type":"plane","id":"F3","mode":"offset","base":{TOP},"offset":4}},
{},{{"type":"extrude","id":"F5","op":"add","sketch":"F4","end":"blind","depth":6}},
{{"type":"plane","id":"F6","mode":"offset","base":{TOP},"offset":10}},
{},{{"type":"extrude","id":"F8","op":"add","sketch":"F7","end":"blind","depth":4}},
{{"type":"plane","id":"F9","mode":"offset","base":{TOP},"offset":14}},
{{"type":"sketch","id":"F10","plane":{p14},"points":[{{"id":"p1","x":10,"y":0}}],"entities":[{{"type":"point","id":"e1","p":"p1"}}],"constraints":[]}},
{{"type":"hole","id":"F11","sketch":"F10","kind":"simple","diameter":8,"end":"blind","depth":4}}]"#,
        rect("F1", TOP, -30.0, -20.0, 30.0, 20.0),
        rect("F4", p4, -30.0, -20.0, -20.0, 20.0),
        rect("F7", p10, -30.0, -20.0, 30.0, 20.0),
    );
    let o = run(&src, &[(2, "Imported", "Imported1"), (5, "Imported", "Imported2"), (8, "Imported", "Imported3"), (11, "HoleWizard", "Hole1")]);
    assert!(o.exact(), "{:?}\n{:#?}", o.fallback, steps(&o));
    let names: Vec<&str> = o.steps.iter().filter(|s| s.status == Status::Rebuilt).map(|s| s.name.as_str()).collect();
    assert_eq!(names, ["Imported1", "Hole1"], "{:#?}", steps(&o));
    assert_eq!(o.features.iter().filter(|f| f.get_str("name") == Some("Undo Hole1")).count(), 1);
}
