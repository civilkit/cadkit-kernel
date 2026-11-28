//! Which blend path takes a selection, and why the others declined (`ck_ops::blend::dispatch`). The chosen path is asserted for
//! canonical cases so that a change to a path's preconditions that moves a selection to another builder fails here, by name,
//! instead of showing up as a changed result or a refusal elsewhere.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_ops::blend::{path_log, reset_path_log, BlendPath, PathTrace};

fn regen_doc(feats: &str) -> (Option<ck_topo::body::Body>, Vec<String>) {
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
fn circle(id: &str, plane: &str, r: f64) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"constraints":[],"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}]}}"#)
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

/// Regens `feats` with the path log cleared; returns the errors and the first (the feature's own) blend call's record.
fn first_blend(feats: &str) -> (Vec<String>, PathTrace) {
    reset_path_log();
    let (_, errs) = regen_doc(feats);
    let log = path_log();
    assert!(!log.is_empty(), "no blend ran for {feats}");
    (errs, log[0].clone())
}

#[test]
fn box_edge_takes_the_analytic_path() {
    let feats = format!("{},{}", rect("S1", TOP, 40.0, 30.0), ext("E1", "S1", 10.0, "add"));
    let (b, _) = regen_doc(&feats);
    let b = b.unwrap();
    let f = b.find_face("E1.C1").unwrap();
    let e = b.edge_ids().find(|&e| b.edge_faces(e).contains(&f)).unwrap();
    let fs = b.edge_faces(e);
    let f2 = format!(r#"{feats},{{"type":"fillet","id":"F2","radius":1.5,"edges":[{{"faces":["{}","{}"]}}]}}"#, b.face_id_str(fs[0]), b.face_id_str(fs[1]));
    let (errs, t) = first_blend(&f2);
    assert!(errs.is_empty(), "{errs:?}");
    assert_eq!(t.chosen, Some(BlendPath::Analytic), "{}", t.summary());
    assert!(!t.refused);
    // the spline-rim recogniser said why it was not its pattern
    assert!(t.declines.iter().any(|d| d.path == BlendPath::SplineRim && !d.reason.is_empty()), "{}", t.summary());
}

#[test]
fn cylinder_rim_takes_the_analytic_path() {
    let feats = format!("{},{}", circle("S1", TOP, 20.0), ext("E1", "S1", 15.0, "add"));
    let (b, _) = regen_doc(&feats);
    let b = b.unwrap();
    let f = b.find_face("E1.C1").unwrap();
    let e = b.edge_ids().find(|&e| b.edge_faces(e).contains(&f)).unwrap();
    let fs = b.edge_faces(e);
    let f2 = format!(r#"{feats},{{"type":"fillet","id":"F2","radius":2,"edges":[{{"faces":["{}","{}"]}}]}}"#, b.face_id_str(fs[0]), b.face_id_str(fs[1]));
    let (errs, t) = first_blend(&f2);
    assert!(errs.is_empty(), "{errs:?}");
    assert_eq!(t.chosen, Some(BlendPath::Analytic), "{}", t.summary());
}

#[test]
fn smooth_spline_rim_takes_the_spline_rim_path() {
    let base = format!("{},{}", spline("S1", TOP, &P), ext("E1", "S1", 20.0, "add"));
    let (errs, t) = first_blend(&format!("{base},{}", fillet2("F2", "E1.C1", "E1.S.e1~1", "E1.S.e1~2", 1.0)));
    assert!(errs.is_empty(), "{errs:?}");
    assert_eq!(t.chosen, Some(BlendPath::SplineRim), "{}", t.summary());
    assert!(t.declines.is_empty(), "{}", t.summary());
}

/// The boss-fillet regression: after a boolean the wall pcurves must still be the exact ones, or the spline rim declines
/// ("wall pcurve is not exactly Line o.x=0 d=(1,0)") and the selection falls through to the general path.
#[test]
fn spline_boss_foot_after_a_boolean_takes_the_spline_rim_path() {
    let stack = format!("{},{},{},{}", spline("S1", TOP, &P), ext("E1", "S1", 20.0, "add"), spline("S2", FACE, &P2), ext("E3", "S2", 10.0, "add"));
    let (errs, t) = first_blend(&format!("{stack},{}", fillet2("F4", "E1.C1", "E3.S.e1~1", "E3.S.e1~2", 1.0)));
    assert!(errs.is_empty(), "{errs:?}");
    assert_eq!(t.chosen, Some(BlendPath::SplineRim), "{}", t.summary());
    assert!(t.declines.is_empty(), "{}", t.summary());
}

/// The rim of a boss on a spline base: the same builder, the wall below the cap.
#[test]
fn spline_boss_rim_after_a_boolean_takes_the_spline_rim_path() {
    let stack = format!("{},{},{},{}", spline("S1", TOP, &P), ext("E1", "S1", 20.0, "add"), spline("S2", FACE, &P2), ext("E3", "S2", 10.0, "add"));
    let (errs, t) = first_blend(&format!("{stack},{}", fillet2("F4", "E3.C1", "E3.S.e1~1", "E3.S.e1~2", 1.0)));
    assert!(errs.is_empty(), "{errs:?}");
    assert_eq!(t.chosen, Some(BlendPath::SplineRim), "{}", t.summary());
}

/// The summary is the debug line: declines first, then the outcome.
#[test]
fn the_summary_names_declines_then_the_chosen_path() {
    let t = PathTrace { declines: vec![ck_ops::blend::Decline { path: BlendPath::SplineRim, reason: "r" }], chosen: Some(BlendPath::Freeform), refused: true };
    assert_eq!(t.summary(), "spline_rim declined: r; => freeform (refused)");
}
