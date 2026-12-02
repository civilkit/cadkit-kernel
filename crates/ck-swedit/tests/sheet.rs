//! Sheet metal round trips on bodies made in-test: a sheet metal part document is regenerated, its faces are tagged as a
//! SolidWorks file tags them (the plate by the base flange, each leg by its edge flange, each bend by an `EdgeBend`
//! feature of its own), the history is read back from the tagged body and must rebuild to the same body.

use ck_geom::Vec3;
use ck_json::Json;
use ck_recog::model::{Kind, Model};
use ck_recog::rebuild;
use ck_sldprt::meta::{SwDim, SwFeature};
use ck_swedit::{rebuild_history, Outcome, Status, Tagged};
use ck_topo::body::{Body, FaceId};

const T: f64 = 2.0;
const R: f64 = 2.0;

fn feat(id: i64, kind: &str, name: &str, dims: &[(&str, f64)]) -> SwFeature {
    SwFeature { id, name: name.into(), kind: kind.into(), dims: dims.iter().map(|(n, v)| SwDim { name: (*n).into(), text: v.to_string(), value: Some(*v) }).collect() }
}

fn rect(id: &str, w: f64, h: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"p1","x":0,"y":0}},{{"id":"p2","x":{w},"y":0}},{{"id":"p3","x":{w},"y":{h}}},{{"id":"p4","x":0,"y":{h}}}],"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#
    )
}

fn build(features: &[String]) -> Body {
    let fs: Vec<Json> = features.iter().map(|f| ck_json::parse(f).unwrap()).collect();
    let (body, errs) = rebuild::rebuild(&fs).unwrap();
    assert!(errs.is_empty(), "original regen errors {errs:?}");
    body.expect("body")
}

fn points(m: &Model, f: FaceId) -> Vec<Vec3> {
    ck_swedit::face_points(m, f)
}

/// Tags as a SolidWorks file has them, from where each face lies. `zone(p)`: `None` for a point of the plate, `Some(k)` for a
/// point of flange `k` (its bend or its leg). The plate's faces carry `base`; a cylinder and the end planes between the two
/// cylinders of flange `k` carry `bends[k]` (kinds 48 and 39), the other faces of the flange `flanges[k]` (the leg's two
/// large faces as caps, kind 40, the rest kind 44).
fn tag(body: &Body, base: i64, flanges: &[i64], bends: &[i64], zone: impl Fn(Vec3) -> Option<usize>) -> Vec<Vec<(i64, i64)>> {
    let m = Model::new(body);
    let mut tags = vec![vec![]; body.faces.len()];
    for &f in &m.faces {
        let pts = points(&m, f);
        let mid = pts.iter().fold(Vec3::new(0.0, 0.0, 0.0), |a, &p| a + p) * (1.0 / pts.len() as f64);
        let bend_cyls = m.edges(f).iter().filter(|&&e| m.across(e, f).is_some_and(|g| is_bend(&m, g))).count();
        let t = match (m.kind(f), zone(mid)) {
            (Kind::Cyl { .. }, Some(k)) if is_bend(&m, f) => (bends[k], 48),
            (Kind::Plane { .. }, Some(k)) if bend_cyls == 2 && bend_end(&m, f) => (bends[k], 39),
            (Kind::Plane { n, .. }, None) => (base, if n.z.abs() > 0.5 { 40 } else { 74 }),
            (Kind::Plane { .. }, Some(k)) => (flanges[k], if m.area(f) > 300.0 { 40 } else { 44 }),
            (_, Some(k)) => (flanges[k], 44),
            (_, None) => (base, 74),
        };
        if std::env::var("SHEET_TEST_DEBUG").is_ok() {
            eprintln!("face {} area {:.3} mid ({:.2} {:.2} {:.2}) tag {t:?} {:?}", body.face_id_str(f), m.area(f), mid.x, mid.y, mid.z, m.kind(f));
        }
        tags[f.idx()] = vec![t];
    }
    tags
}

/// A bend cylinder: its axis lies in the plate (the corner rounds and holes of a plate or a leg stand square to their plate
/// and are short: the bend cylinders here run the width of the flange).
fn is_bend(m: &Model, f: FaceId) -> bool {
    matches!(m.kind(f), Kind::Cyl { r, .. } if (*r - R).abs() < 1e-6 || (*r - R - T).abs() < 1e-6) && m.area(f) > 30.0
}

/// An end plane of a bend: both its curved edges lie on bend cylinders.
fn bend_end(m: &Model, f: FaceId) -> bool {
    m.edges(f).iter().filter(|&&e| !matches!(m.b.edge(e).curve, ck_geom::curve::Curve::Line { .. })).all(|&e| m.across(e, f).is_some_and(|g| is_bend(m, g)))
}

fn read(body: &Body, tags: Vec<Vec<(i64, i64)>>, sw: &[SwFeature]) -> Outcome {
    let t = Tagged { body, tags, features: sw, unit_mm: 1.0, start: None };
    rebuild_history(&t)
}

fn assert_whole(o: &Outcome) {
    let steps: Vec<String> = o.steps.iter().map(|s| format!("{} {:?} {}", s.name, s.status, s.note)).collect();
    assert!(o.fallback.is_none(), "fallback: {:?}\nsteps: {steps:#?}\nfeatures: {}", o.fallback, ck_json::to_string(&Json::Arr(o.features.clone())));
    assert!(o.exact() || o.close(), "not close: {:?}\nsteps: {steps:#?}", o.verify.as_ref().map(|v| (v.rel, v.area_rel)));
}

fn types(o: &Outcome) -> Vec<&str> {
    o.features.iter().map(|f| f.get_str("type").unwrap()).collect()
}

fn rules() -> String {
    format!(r#"{{"type":"sheetRules","id":"F1","name":"R","thickness":{T},"kFactor":0.5,"bendRadius":{R}}}"#)
}

/// One `Edge-Flange` feature with a flange on each of two edges of the plate (two `EdgeBend` features after it): both are read
/// back, each as an `edgeFlange` of its own.
#[test]
fn one_edge_flange_feature_with_two_flanges() {
    let body = build(&[
        rules(),
        rect("F2", 100.0, 60.0),
        r#"{"type":"baseFlange","id":"F3","sketch":"F2","rule":"R"}"#.to_string(),
        format!(r#"{{"type":"edgeFlange","id":"F4","edges":[[0,30,{T}],[100,30,{T}]],"height":15,"position":"outside"}}"#),
    ]);
    let (lo, hi) = body.bbox();
    assert!(lo.x < -1.0 && hi.x > 101.0 && hi.z > 10.0, "the flanges stand on the two ends: box {lo:?} {hi:?}");
    let zone = |p: Vec3| if p.x < -1e-9 { Some(0) } else if p.x > 100.0 + 1e-9 { Some(1) } else { None };
    let tags = tag(&body, 3, &[4, 4], &[5, 6], zone);
    let sw = vec![
        feat(1, "Sheet-Metal", "Sheet-Metal", &[("D1", R), ("D2", 0.5), ("Thickness", T)]),
        feat(2, "Sketch", "Sketch1", &[]),
        feat(3, "Base-Flange", "Base-Flange1", &[]),
        feat(4, "Edge-Flange", "Edge-Flange1", &[]),
        feat(5, "EdgeBend", "EdgeBend1", &[]),
        feat(6, "EdgeBend", "EdgeBend2", &[]),
        feat(7, "Sheet-Metal", "Sheet-Metal2", &[]),
    ];
    let o = read(&body, tags, &sw);
    assert_whole(&o);
    assert_eq!(types(&o).iter().filter(|t| **t == "edgeFlange").count(), 2, "{:?}", types(&o));
    let step = o.steps.iter().find(|s| s.name == "Edge-Flange1").unwrap();
    assert_eq!(step.status, Status::Rebuilt);
    assert!(step.note.contains("2 flanges of the one feature"), "{}", step.note);
}

/// A solid converted to sheet metal (`Convert-Solid`: every face of the plate and the walls of the leg carry its tag; the leg's
/// two faces a `Sketched Bend`, the bend a `SketchBend`): read as the base flange and edge flange that make the same body.
#[test]
fn solid_converted_to_sheet_metal_with_a_sketched_bend() {
    let body = build(&[
        rules(),
        rect("F2", 100.0, 60.0),
        r#"{"type":"baseFlange","id":"F3","sketch":"F2","rule":"R"}"#.to_string(),
        format!(r#"{{"type":"edgeFlange","id":"F4","edges":[[0,30,{T}]],"height":15,"position":"outside"}}"#),
    ]);
    let zone = |p: Vec3| if p.x < -1e-9 { Some(0) } else { None };
    let mut tags = tag(&body, 3, &[4], &[5], zone);
    for v in tags.iter_mut() {
        *v = match v[..] {
            // the plate: its two faces and its walls, with the kinds a conversion gives them
            [(3, 40)] => vec![(3, 78)],
            [(3, _)] => vec![(3, 40), (3, 40)],
            // the leg: its two faces are the sketched bend's, its walls the conversion's
            [(4, 40)] => vec![(4, 55)],
            [(4, _)] => vec![(3, 40), (3, 40)],
            _ => v.clone(),
        };
    }
    let sw = vec![
        feat(1, "Imported", "Imported1", &[]),
        feat(2, "Sheet-Metal", "Sheet-Metal", &[("D1", R), ("D2", 0.5), ("Thickness", T)]),
        feat(3, "Convert-Solid", "Convert-Solid1", &[]),
        feat(4, "Sketched Bend", "Sketched Bend1", &[("D1", R), ("D4", 90.0)]),
        feat(5, "SketchBend", "SketchBend1", &[]),
        feat(6, "Sheet-Metal", "Sheet-Metal2", &[]),
    ];
    let o = read(&body, tags, &sw);
    assert_whole(&o);
    assert_eq!(types(&o).iter().filter(|t| **t == "baseFlange" || **t == "edgeFlange").count(), 2, "{:?}", types(&o));
    let step = o.steps.iter().find(|s| s.name == "Convert-Solid1").unwrap();
    assert_eq!((step.status.clone(), step.kind.as_str()), (Status::Rebuilt, "Convert-Solid"));
    assert!(step.note.starts_with("read as a Base-Flange"), "{}", step.note);
}

/// A swept flange whose path is one arc (`Swept Flange`: the two rolled faces and the free end; `Sweptbend1_`: the rolled faces
/// and the two side faces), on the side of the leg of an edge flange: read as an `edgeFlange` with no leg after its bend.
#[test]
fn swept_flange_of_one_arc_is_a_bend_with_no_leg() {
    let (r, a) = (46.0, 55f64.to_radians());
    let h = (r + T) * (a / 2.0).tan();
    let body = build(&[
        rules(),
        rect("F2", 100.0, 60.0),
        r#"{"type":"baseFlange","id":"F3","sketch":"F2","rule":"R"}"#.to_string(),
        format!(r#"{{"type":"edgeFlange","id":"F4","edges":[[0,30,{T}]],"height":64,"position":"outside"}}"#),
        format!(r#"{{"type":"edgeFlange","id":"F5","edges":[{{"role":"P1.side.end"}}],"height":{h},"angle":55,"radius":{r},"position":"outside"}}"#),
    ]);
    let m = Model::new(&body);
    let big = |f: FaceId| matches!(m.kind(f), Kind::Cyl { r: x, .. } if (*x - r).abs() < 1e-6 || (*x - r - T).abs() < 1e-6);
    let (c, ax) = m.faces.iter().find_map(|&f| match m.kind(f) {
        Kind::Cyl { o, a, .. } if big(f) => Some((*o, *a)),
        _ => None,
    })
    .expect("the rolled wall");
    let zone = |p: Vec3| if p.x < -1e-9 { Some(0) } else { None };
    let mut tags = tag(&body, 3, &[4], &[5], zone);
    let mut wall = 0;
    for &f in &m.faces {
        let by_arc = m.edges(f).iter().any(|&e| !matches!(body.edge(e).curve, ck_geom::curve::Curve::Line { .. }) && m.across(e, f).is_some_and(|g| big(g)));
        let by_line = m.edges(f).iter().any(|&e| matches!(body.edge(e).curve, ck_geom::curve::Curve::Line { .. }) && m.across(e, f).is_some_and(|g| big(g)));
        match m.kind(f) {
            Kind::Cyl { .. } if big(f) => tags[f.idx()] = vec![(7, 44), (8, 48)],
            // the two side faces of the wall: square to its axis, between the two rolled faces
            Kind::Plane { n, .. } if by_arc && n.dot(ax).abs() > 1.0 - 1e-9 && m.edges(f).iter().all(|&e| m.across(e, f).is_some_and(|g| big(g)) || matches!(body.edge(e).curve, ck_geom::curve::Curve::Line { .. })) && m.area(f) < 200.0 => tags[f.idx()] = vec![(8, 39)],
            // (level with the tip of the leg, the side face is one face with it: the leg's)
            Kind::Plane { n, .. } if by_arc && n.dot(ax).abs() > 1.0 - 1e-9 => {
                tags[f.idx()] = vec![(4, 44)];
                continue;
            }
            // the free end: the plane through the axis
            Kind::Plane { n, d } if by_line && n.dot(ax).abs() < 1e-9 && (n.dot(c) - d).abs() < 1e-6 => tags[f.idx()] = vec![(7, 44)],
            _ => continue,
        }
        wall += 1;
    }
    // (the side face level with the tip of the leg is one face with it in our body and keeps the leg's tag: the span of the
    // wall is then read from the rolled faces)
    assert!(wall == 4 || wall == 5, "two rolled faces, the free end and one or two side faces: {wall}");
    let sw = vec![
        feat(1, "Sheet-Metal", "Sheet-Metal", &[("D1", R), ("D2", 0.5), ("Thickness", T)]),
        feat(2, "Sketch", "Sketch1", &[]),
        feat(3, "Base-Flange", "Base-Flange1", &[]),
        feat(4, "Edge-Flange", "Edge-Flange1", &[]),
        feat(5, "EdgeBend", "EdgeBend1", &[]),
        feat(6, "Sketch", "Sketch2", &[]),
        feat(7, "Swept Flange", "Swept Flange1", &[("D1", R), ("D2", 55.0)]),
        feat(8, "Sweptbend1_", "Sweptbend1_1", &[("D1", R), ("D2", 55.0)]),
        feat(9, "Sheet-Metal", "Sheet-Metal2", &[]),
    ];
    let o = read(&body, tags, &sw);
    assert_whole(&o);
    assert_eq!(types(&o).iter().filter(|t| **t == "edgeFlange").count(), 2, "{:?}", types(&o));
    let step = o.steps.iter().find(|s| s.name == "Swept Flange1").unwrap();
    assert_eq!(step.status, Status::Rebuilt);
    assert!(step.note.contains("no leg after its bend"), "{}", step.note);
    let wallf = o.features.iter().rev().find(|f| f.get_str("type") == Some("edgeFlange")).unwrap();
    assert!((wallf.get_f64("radius").unwrap() - r).abs() < 1e-6 && (wallf.get_f64("angle").unwrap() - 55.0).abs() < 1e-6 && (wallf.get_f64("height").unwrap() - h).abs() < 1e-6, "{}", ck_json::to_string(wallf));
    // the rebuilt body is the body read: the wall adds (r + t / 2) a t across the leg's width
    let v = |b: &Body| ck_topo::mass::mass_props(b).volume;
    let got = v(o.body.as_ref().expect("rebuilt body"));
    assert!((got - v(&body)).abs() < 1e-6 * got, "rebuilt {got}, read {}", v(&body));
}
