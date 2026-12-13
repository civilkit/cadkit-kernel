//! An intersect never reads as a success that returned its input by mistake. Every result is checked against the closed
//! form and a valid body: a tool inside the body (no face of the two meets) gives the tool's shape, a tool sharing a face
//! or half the body gives the overlap, a tool that only touches, misses, or sits in a void is refused. A tool that encloses
//! the body (or the combine target) returns it unchanged, which is right, and warns `intersectNoEffect` so the unchanged
//! model is not taken for one the feature changed.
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

const BOX: &str = r#"{"type":"box","id":"B","op":"add","center":[0,0,0],"size":[10,10,10]}"#;
const BALL2: f64 = 4.0 / 3.0 * std::f64::consts::PI * 8.0;

fn tool(t: &str) -> Vec<String> {
    vec![BOX.to_string(), t.to_string()]
}

#[test]
fn an_intersect_that_changes_the_body_gives_the_closed_form() {
    for (t, want) in [
        (r#"{"type":"sphere","id":"T","op":"intersect","center":[0,0,0],"radius":2}"#, BALL2),
        (r#"{"type":"box","id":"T","op":"intersect","center":[1,1,1],"size":[2,2,2]}"#, 8.0),
        (r#"{"type":"box","id":"T","op":"intersect","center":[0,0,5],"size":[10,10,10]}"#, 500.0),
        (r#"{"type":"box","id":"T","op":"intersect","center":[0,0,2.5],"size":[10,5,5]}"#, 250.0),
    ] {
        let o = run(&tool(t));
        assert!(o.errors.is_empty() && o.warnings.is_empty(), "{t}: {:?} {:?}", o.errors, o.warnings);
        let v = valid_volume(&o.body);
        assert!((v - want).abs() < 1e-6 * want, "{t}: {v} vs {want}");
    }
}

#[test]
fn an_intersect_with_an_enclosing_tool_keeps_the_body_and_warns() {
    for t in [
        r#"{"type":"sphere","id":"T","op":"intersect","center":[0,0,0],"radius":100}"#,
        r#"{"type":"box","id":"T","op":"intersect","center":[0,0,0],"size":[10,10,10]}"#,
        r#"{"type":"box","id":"T","op":"intersect","center":[0,0,5],"size":[10,10,20]}"#,
    ] {
        let o = run(&tool(t));
        assert!(o.errors.is_empty(), "{t}: {:?}", o.errors);
        assert_eq!(o.warnings, ["T:intersectNoEffect"], "{t}");
        assert!((valid_volume(&o.body) - 1000.0).abs() < 1e-6, "{t}");
    }
}

#[test]
fn an_intersect_that_shares_no_volume_is_refused_and_the_body_kept() {
    for (pre, t, want) in [
        ("", r#"{"type":"box","id":"T","op":"intersect","center":[0,0,10],"size":[10,10,10]}"#, 1000.0),
        ("", r#"{"type":"box","id":"T","op":"intersect","center":[0,0,30],"size":[10,10,10]}"#, 1000.0),
        (r#"{"type":"box","id":"V","op":"cut","center":[0,0,0],"size":[6,6,6]}"#, r#"{"type":"box","id":"T","op":"intersect","center":[0,0,0],"size":[2,2,2]}"#, 784.0),
    ] {
        let mut f = vec![BOX.to_string()];
        if !pre.is_empty() {
            f.push(pre.into());
        }
        f.push(t.into());
        let o = run(&f);
        assert_eq!(o.errors, ["T:intersectNoOverlap"], "{t}");
        assert!((valid_volume(&o.body) - want).abs() < 1e-6, "{t}");
    }
}

fn nb(id: &str, c: [f64; 3], s: f64, name: &str) -> String {
    format!(r#"{{"type":"box","id":"{id}","op":"newBody","body":"{name}","center":[{},{},{}],"size":[{s},{s},{s}]}}"#, c[0], c[1], c[2])
}
const COMB: &str = r#"{"type":"combine","id":"C","op":"intersect","target":{"body":"A"},"tools":[{"body":"T"}]}"#;

#[test]
fn a_combine_intersect_gives_the_closed_form_or_warns_when_the_target_is_unchanged() {
    for (t, want, warn) in [
        (nb("T1", [1.0; 3], 2.0, "T"), 8.0, false),
        (r#"{"type":"sphere","id":"T1","op":"newBody","body":"T","center":[0,0,0],"radius":2}"#.to_string(), BALL2, false),
        (nb("T1", [0.0, 0.0, 5.0], 10.0, "T"), 500.0, false),
        (nb("T1", [0.0; 3], 30.0, "T"), 1000.0, true),
        (nb("T1", [0.0; 3], 10.0, "T"), 1000.0, true),
    ] {
        let o = run(&[nb("A1", [0.0; 3], 10.0, "A"), t.clone(), COMB.into()]);
        assert!(o.errors.is_empty(), "{t}: {:?}", o.errors);
        assert_eq!(o.warnings, if warn { vec!["C:intersectNoEffect".to_string()] } else { vec![] }, "{t}");
        let v = valid_volume(&o.body);
        assert!((v - want).abs() < 1e-6 * want, "{t}: {v} vs {want}");
    }
    let o = run(&[nb("A1", [0.0; 3], 10.0, "A"), nb("T1", [30.0; 3], 2.0, "T"), COMB.into()]);
    assert_eq!(o.errors, ["C:combineEmpty"]);
}
