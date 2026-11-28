//! The exact-geometry invariant (`ck_topo::exactness`): an edge whose curve and face admit an exact pcurve keeps an analytic
//! `Curve2` through booleans, shells, lofts and blends; none is demoted to a sampled B-spline. A demotion makes the builders
//! that need the exact form (the spline rim builder) decline silently.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

fn run(feats: &str) -> (Option<Body>, Vec<String>) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{feats}]}}"#);
    let part = Part::parse(&src).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    (br.body, res.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.code)).collect())
}

fn spline(id: &str, plane: &str, pts: &[[f64; 2]]) -> String {
    let points: Vec<String> = pts.iter().enumerate().map(|(i, p)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, p[0], p[1])).collect();
    let ids: Vec<String> = (0..pts.len()).map(|i| format!(r#""p{i}""#)).collect();
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{plane},"constraints":[],"points":[{}],"entities":[{{"type":"spline","id":"e1","pts":[{}],"closed":true}}]}}"#,
        points.join(","),
        ids.join(",")
    )
}
fn circle(id: &str, plane: &str, x: f64, y: f64, r: f64) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"constraints":[],"points":[{{"id":"c","x":{x},"y":{y}}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}]}}"#)
}
fn rect(id: &str, plane: &str, w: f64, h: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{plane},"constraints":[],"points":[{{"id":"a","x":0,"y":0}},{{"id":"b","x":{w},"y":0}},{{"id":"c","x":{w},"y":{h}}},{{"id":"d","x":0,"y":{h}}}],"entities":[{{"type":"line","id":"l1","p1":"a","p2":"b"}},{{"type":"line","id":"l2","p1":"b","p2":"c"}},{{"type":"line","id":"l3","p1":"c","p2":"d"}},{{"type":"line","id":"l4","p1":"d","p2":"a"}}]}}"#
    )
}
fn ext(id: &str, sk: &str, d: f64, op: &str) -> String {
    format!(r#"{{"type":"extrude","id":"{id}","op":"{op}","sketch":"{sk}","end":"blind","depth":{d}}}"#)
}
fn fillet2(id: &str, a: &str, b1: &str, b2: &str, r: f64) -> String {
    format!(r#"{{"type":"fillet","id":"{id}","radius":{r},"edges":[{{"faces":["{a}","{b1}"]}},{{"faces":["{a}","{b2}"]}}]}}"#)
}

const P: [[f64; 2]; 8] = [[50.0, 0.0], [35.0, 22.0], [0.0, 30.0], [-30.0, 22.0], [-50.0, 0.0], [-30.0, -22.0], [0.0, -30.0], [35.0, -22.0]];
const P2: [[f64; 2]; 8] = [[48.0, 0.0], [35.0, 20.0], [0.0, 27.0], [-30.0, 20.0], [-47.0, 0.0], [-30.0, -20.0], [0.0, -27.0], [35.0, -20.0]];
const TOP: &str = r#"{"kind":"std","id":"top"}"#;
const FACE: &str = r#"{"kind":"face","id":"E1.C1"}"#;

/// Regens `feats` and returns the demoted pcurves of the result, as text (empty: the invariant holds). The sequence itself must
/// build.
fn demotions(what: &str, feats: &str) -> Vec<String> {
    let (b, errs) = run(feats);
    assert!(errs.is_empty(), "{what}: {errs:?}");
    let b = b.unwrap_or_else(|| panic!("{what}: no body"));
    ck_topo::exactness::demoted_pcurves(&b, 1e-7).iter().map(|d| format!("{what}: {} on {}", d.what, b.face_id_str(d.face))).collect()
}

fn spline_base() -> String {
    format!("{},{}", spline("S1", TOP, &P), ext("E1", "S1", 20.0, "add"))
}

#[test]
fn extrusions_and_booleans_keep_exact_pcurves() {
    let mut bad = vec![];
    bad.extend(demotions("spline extrude", &spline_base()));
    bad.extend(demotions("cylinder", &format!("{},{}", circle("S1", TOP, 0.0, 0.0, 20.0), ext("E1", "S1", 15.0, "add"))));
    let stack = format!("{},{},{}", spline_base(), spline("S2", FACE, &P2), ext("E3", "S2", 10.0, "add"));
    bad.extend(demotions("spline boss on spline base", &stack));
    for op in ["add", "cut"] {
        bad.extend(demotions(&format!("circle {op} on spline base"), &format!("{},{},{}", spline_base(), circle("S2", FACE, 0.0, 0.0, 5.0), ext("E3", "S2", 5.0, op))));
    }
    let boxb = format!("{},{}", rect("S1", TOP, 60.0, 40.0), ext("E1", "S1", 20.0, "add"));
    bad.extend(demotions("box", &boxb));
    bad.extend(demotions("box + hole", &format!("{boxb},{},{}", circle("S2", FACE, 30.0, 20.0, 6.0), ext("E3", "S2", 10.0, "cut"))));
    bad.extend(demotions("box + boss", &format!("{boxb},{},{}", circle("S2", FACE, 30.0, 20.0, 6.0), ext("E3", "S2", 10.0, "add"))));
    bad.extend(demotions("box + spline boss", &format!("{boxb},{},{}", spline("S2", FACE, &[[10.0, 10.0], [20.0, 12.0], [25.0, 20.0], [18.0, 30.0], [8.0, 25.0]]), ext("E3", "S2", 8.0, "add"))));
    assert!(bad.is_empty(), "{bad:#?}");
}

#[test]
fn blends_after_booleans_keep_exact_pcurves() {
    let mut bad = vec![];
    let stack = format!("{},{},{}", spline_base(), spline("S2", FACE, &P2), ext("E3", "S2", 10.0, "add"));
    bad.extend(demotions("rim fillet of the boss", &format!("{stack},{}", fillet2("F4", "E3.C1", "E3.S.e1~1", "E3.S.e1~2", 1.0))));
    bad.extend(demotions("junction fillet", &format!("{stack},{}", fillet2("F4", "E1.C1", "E3.S.e1~1", "E3.S.e1~2", 1.0))));
    bad.extend(demotions("rim fillet of the base", &format!("{},{}", spline_base(), fillet2("F2", "E1.C1", "E1.S.e1~1", "E1.S.e1~2", 1.5))));
    assert!(bad.is_empty(), "{bad:#?}");
}

#[test]
fn shells_lofts_and_drafts_keep_exact_pcurves() {
    let mut bad = vec![];
    let boxb = format!("{},{}", rect("S1", TOP, 60.0, 40.0), ext("E1", "S1", 20.0, "add"));
    bad.extend(demotions("box shell", &format!("{boxb},{{\"type\":\"shell\",\"id\":\"SH\",\"faces\":[\"E1.C1\"],\"thickness\":2}}")));
    let cyl = format!("{},{}", circle("S1", TOP, 0.0, 0.0, 20.0), ext("E1", "S1", 15.0, "add"));
    bad.extend(demotions("cylinder shell", &format!("{cyl},{{\"type\":\"shell\",\"id\":\"SH\",\"faces\":[\"E1.C1\"],\"thickness\":2}}")));
    // a loft between a square and a circle, 40 apart
    let plane = r#"{"type":"plane","id":"P1","mode":"offset","base":{"kind":"std","id":"top"},"offset":40}"#;
    let loft = format!(
        "{},{plane},{},{{\"type\":\"loft\",\"id\":\"L\",\"op\":\"add\",\"sketches\":[\"S1\",\"S2\"]}}",
        rect("S1", TOP, 40.0, 40.0),
        circle("S2", r#"{"kind":"feature","id":"P1"}"#, 20.0, 20.0, 15.0)
    );
    bad.extend(demotions("square-circle loft", &loft));
    bad.extend(demotions("loft + hole", &format!("{loft},{},{}", circle("S3", r#"{"kind":"face","id":"L.C1"}"#, 20.0, 20.0, 4.0), ext("E4", "S3", 5.0, "cut"))));
    assert!(bad.is_empty(), "{bad:#?}");
}

/// The detector itself: a straight pcurve replaced by a sampled B-spline of the same curve is reported, and only that coedge.
#[test]
fn the_detector_finds_a_demoted_pcurve() {
    use ck_geom::curve2::Curve2;
    use ck_geom::fit::{interpolate, Param};
    let (b, errs) = run(&format!("{},{}", rect("S1", TOP, 60.0, 40.0), ext("E1", "S1", 20.0, "add")));
    assert!(errs.is_empty());
    let mut b = b.unwrap();
    assert!(ck_topo::exactness::demoted_pcurves(&b, 1e-7).is_empty());
    let target = b.edge_ids().flat_map(|e| b.edge_coedges(e)).find(|&c| matches!(b.coedge(c).pcurve, Some(Curve2::Line { .. }))).expect("a coedge with a line pcurve");
    let (t0, t1) = b.coedge_params(target);
    let pc = b.coedge(target).pcurve.clone().unwrap();
    let pts: Vec<_> = (0..=8).map(|i| pc.eval(t0 + (t1 - t0) * i as f64 / 8.0)).collect();
    b.coedges[target.idx()].pcurve = Some(Curve2::BSpline(interpolate(&pts, 3, Param::Uniform).unwrap()));
    let d = ck_topo::exactness::demoted_pcurves(&b, 1e-7);
    assert_eq!(d.len(), 1, "{d:?}");
    assert_eq!(d[0].coedge, target);
    assert!(d[0].what.starts_with("line on plane"), "{}", d[0].what);
}

/// Drafts and patterns of booleans (a boss and a hole repeated): the exact pcurves of the repeated faces survive.
#[test]
fn drafts_and_patterns_keep_exact_pcurves() {
    let mut bad = vec![];
    let boxb = format!("{},{}", rect("S1", TOP, 60.0, 40.0), ext("E1", "S1", 20.0, "add"));
    let boss = format!("{boxb},{},{}", circle("S2", FACE, 10.0, 10.0, 4.0), ext("E3", "S2", 6.0, "add"));
    bad.extend(demotions(
        "pattern of a circular boss",
        &format!("{boss},{{\"type\":\"lpattern\",\"id\":\"LP\",\"seeds\":[\"E3\"],\"dir\":{{\"kind\":\"axis\",\"axis\":\"x\"}},\"spacing\":15,\"count\":3}}"),
    ));
    bad.extend(demotions("draft of a box wall", &format!("{boxb},{{\"type\":\"draft\",\"id\":\"D\",\"neutral\":{{\"kind\":\"std\",\"id\":\"top\"}},\"faces\":[\"E1.S.l1\"],\"angle\":3}}")));
    assert!(bad.is_empty(), "{bad:#?}");
}
