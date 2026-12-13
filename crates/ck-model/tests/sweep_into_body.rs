//! A sweep sketched on a face of a block and run back into the block (its walls lie on the block's walls where the
//! profile is the whole face). Every op is checked against the closed form and a valid body: a cut keeps what the slab
//! leaves, an intersect keeps the slab, a cut through the whole block is refused (`cutRemovedBody`). An add that lies
//! wholly inside the block changes nothing: the body stays exact and the feature warns `addNoEffect` instead of reading as
//! a success that built something. A path that runs into itself is refused (`sweepPathInvalid`).
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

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

struct Out {
    body: Option<Body>,
    errors: Vec<String>,
    warnings: Vec<String>,
}

fn run(feats: &[String]) -> Out {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, feats.join(","));
    let part = Part::parse(&src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    Out {
        body: ex.0.body.clone(),
        errors: r.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect(),
        warnings: r.warnings.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect(),
    }
}

fn valid_volume(b: &Option<Body>) -> f64 {
    let b = b.as_ref().expect("a body");
    let issues = ck_topo::check::check(b, 1e-6);
    assert!(issues.is_empty(), "{issues:?}");
    ck_topo::mass::mass_props(b).volume
}

fn rect_sketch(id: &str, plane: &str, h: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{{"id":"p1","x":{m},"y":{m}}},{{"id":"p2","x":{h},"y":{m}}},{{"id":"p3","x":{h},"y":{h}}},{{"id":"p4","x":{m},"y":{h}}}],"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#,
        m = -h
    )
}

/// A 10 mm block (z 0..10), a square of side `side` sketched on its top face, swept `depth` straight down into it.
fn sweep_into(side: f64, op: &str, depth: f64) -> Vec<String> {
    vec![
        r#"{"type":"box","id":"B","op":"add","center":[0,0,5],"size":[10,10,10]}"#.to_string(),
        rect_sketch("SQ", r#"{"kind":"face","id":"B.C1"}"#, side / 2.0),
        format!(r#"{{"type":"sketch","id":"SP","plane":{{"kind":"std","id":"xz"}},"points":[{{"id":"a","x":0,"y":10}},{{"id":"b","x":0,"y":{}}}],"entities":[{{"type":"line","id":"l","p1":"a","p2":"b"}}],"constraints":[]}}"#, 10.0 - depth),
        format!(r#"{{"type":"sweep","id":"W","op":"{op}","sketch":"SQ","path":{{"kind":"sketch","id":"SP"}}}}"#),
    ]
}

#[test]
fn a_cut_or_intersect_swept_into_the_block_gives_the_closed_form() {
    for (side, op, depth, want) in [(10.0, "cut", 5.0, 500.0), (4.0, "cut", 5.0, 920.0), (10.0, "intersect", 5.0, 500.0), (4.0, "intersect", 5.0, 80.0)] {
        let o = run(&sweep_into(side, op, depth));
        assert!(o.errors.is_empty() && o.warnings.is_empty(), "{side} {op} {depth}: {:?} {:?}", o.errors, o.warnings);
        let v = valid_volume(&o.body);
        assert!((v - want).abs() < 1e-6 * want, "{side} {op} {depth}: {v} vs {want}");
    }
}

#[test]
fn an_intersect_swept_through_the_whole_block_keeps_it_and_warns() {
    // the slab (15 deep from the top) encloses the block: the intersect keeps all of it, which is right, and says so
    let o = run(&sweep_into(10.0, "intersect", 15.0));
    assert!(o.errors.is_empty(), "{:?}", o.errors);
    assert_eq!(o.warnings, ["W:intersectNoEffect"]);
    assert!((valid_volume(&o.body) - 1000.0).abs() < 1e-6);
}

#[test]
fn a_cut_swept_through_the_whole_block_is_refused_and_the_block_kept() {
    let o = run(&sweep_into(10.0, "cut", 15.0));
    assert_eq!(o.errors, ["W:cutRemovedBody"]);
    assert!((valid_volume(&o.body) - 1000.0).abs() < 1e-6);
}

#[test]
fn an_add_swept_wholly_into_the_block_keeps_it_and_warns() {
    for side in [10.0, 4.0] {
        let o = run(&sweep_into(side, "add", 5.0));
        assert!(o.errors.is_empty(), "{side}: {:?}", o.errors);
        assert_eq!(o.warnings, ["W:addNoEffect"], "{side}");
        assert!((valid_volume(&o.body) - 1000.0).abs() < 1e-6, "{side}");
    }
    // the same add running out of the block (15 deep from the top: 5 below it) adds the 500 below and does not warn
    let o = run(&sweep_into(10.0, "add", 15.0));
    assert!(o.errors.is_empty() && o.warnings.is_empty(), "{:?} {:?}", o.errors, o.warnings);
    assert!((valid_volume(&o.body) - 1500.0).abs() < 1e-6);
}

#[test]
fn an_extrude_add_flipped_into_the_block_warns_too() {
    let f = |flip: bool| {
        vec![
            r#"{"type":"box","id":"B","op":"add","center":[0,0,5],"size":[10,10,10]}"#.to_string(),
            rect_sketch("SQ", r#"{"kind":"face","id":"B.C1"}"#, 2.0),
            format!(r#"{{"type":"extrude","id":"E","op":"add","sketch":"SQ","end":"blind","depth":3,"flip":{flip}}}"#),
        ]
    };
    let into = run(&f(true));
    assert!(into.errors.is_empty(), "{:?}", into.errors);
    assert_eq!(into.warnings, ["E:addNoEffect"]);
    assert!((valid_volume(&into.body) - 1000.0).abs() < 1e-6);
    let out = run(&f(false));
    assert!(out.errors.is_empty() && out.warnings.is_empty(), "{:?} {:?}", out.errors, out.warnings);
    assert!((valid_volume(&out.body) - 1048.0).abs() < 1e-6);
}

#[test]
fn a_sweep_whose_path_runs_into_itself_is_refused() {
    // four legs, the last crossing the first: the tube would run through itself where they cross
    let sq = rect_sketch("SQ", r#"{"kind":"std","id":"top"}"#, 1.0);
    let path = r#"{"type":"sketch","id":"SP","plane":{"kind":"std","id":"front"},"points":[{"id":"a","x":0,"y":0},{"id":"b","x":0,"y":20},{"id":"c","x":10,"y":20},{"id":"d","x":10,"y":10},{"id":"e","x":-10,"y":10}],"entities":[{"type":"line","id":"l1","p1":"a","p2":"b"},{"type":"line","id":"l2","p1":"b","p2":"c"},{"type":"line","id":"l3","p1":"c","p2":"d"},{"type":"line","id":"l4","p1":"d","p2":"e"}],"constraints":[]}"#.to_string();
    for op in ["add", "newBody"] {
        let o = run(&[sq.clone(), path.clone(), format!(r#"{{"type":"sweep","id":"W","op":"{op}","sketch":"SQ","path":{{"kind":"sketch","id":"SP"}}}}"#)]);
        assert_eq!(o.errors, ["W:sweepPathInvalid"], "{op}");
        assert!(o.body.is_none());
    }
    let big = r#"{"type":"box","id":"B","op":"add","center":[0,10,0],"size":[40,40,40]}"#.to_string();
    let o = run(&[big, sq, path, r#"{"type":"sweep","id":"W","op":"cut","sketch":"SQ","path":{"kind":"sketch","id":"SP"}}"#.into()]);
    assert_eq!(o.errors, ["W:sweepPathInvalid"]);
    assert!((valid_volume(&o.body) - 64000.0).abs() < 1e-6);
}
