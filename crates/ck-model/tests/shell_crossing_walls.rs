//! Shells whose offset walls cross (solidcore #1457, #1219, #1757): the hole wall's offset meets the outer wall's offset (or the
//! notch's) so the offset surfaces intersect themselves. The kernel refuses them; solidcore builds the 1457 block at 1.5 and 2.5,
//! the 1219 plate at 1.5 and the drilled plate of 1757 at 2.0. Each test states the volume solidcore reports and is ignored until
//! the kernel merges the crossing offset walls instead of refusing. `refusals_are_honest` runs always and pins the codes.
use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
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

fn rect(id: &str, x0: f64, y0: f64, x1: f64, y1: f64) -> String {
    let pts = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)];
    let p: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    let l: Vec<String> = (0..4).map(|i| format!(r#"{{"id":"e{i}","type":"line","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % 4)).collect();
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, p.join(","), l.join(","))
}

fn hole(id: &str, x: f64, y: f64, r: f64) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"c","x":{x},"y":{y}}}],"entities":[{{"id":"e1","type":"circle","c":"c","r":{r}}}],"constraints":[]}}"#)
}

/// (refusal code, offered size, text), volume, validity issues.
fn run(features: &str) -> (Vec<(String, Option<f64>, String)>, f64, usize) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs = r
        .errors
        .iter()
        .map(|e| {
            let m = e.error.params.iter().find_map(|(k, v)| match (k.as_str(), v) {
                ("maxSize", Json::Obj(_)) => v.get("value").and_then(|x| x.as_f64()),
                _ => None,
            });
            (e.error.code.to_string(), m, e.error.describe())
        })
        .collect();
    let b = ex.0.body.as_ref().unwrap();
    (errs, ck_topo::mass::mass_props(b).volume, ck_check::validate(b, 1e-6).len())
}

const SHELL: &str = r#"{"type":"shell","id":"F6","faces":["F2.C0"],"thickness":T}"#;

/// The 60 x 40 x 10 block of #1457 (r 3 hole at (22.5, 7), optionally the 10 x 10 notch) shelled by `t`.
fn block(notch: bool, t: f64) -> (Vec<(String, Option<f64>, String)>, f64, usize) {
    let mut f = format!(
        r#"{},{{"type":"extrude","id":"F2","op":"add","sketch":"S1","end":"blind","depth":10}},{},{{"type":"extrude","id":"F3","op":"cut","sketch":"S2","end":"through","flip":true}}"#,
        rect("S1", 0.0, 0.0, 60.0, 40.0),
        hole("S2", 22.5, 7.0, 3.0)
    );
    if notch {
        f += &format!(r#",{},{{"type":"extrude","id":"F5","op":"cut","sketch":"S3","end":"through","flip":true}}"#, rect("S3", 25.0, -5.0, 35.0, 5.0));
    }
    run(&format!("{f},{}", SHELL.replace('T', &t.to_string())))
}

/// The 40 x 40 x 10 plate of #1219 with an r 2 hole at (4.99, 20), shelled by `t` (the hole's offset crosses the wall's by 0.01).
fn plate(t: f64) -> (Vec<(String, Option<f64>, String)>, f64, usize) {
    let f = format!(
        r#"{},{{"type":"extrude","id":"F2","op":"add","sketch":"S1","end":"blind","depth":10}},{},{{"type":"extrude","id":"F3","op":"cut","sketch":"S2","end":"through","flip":true}},{}"#,
        rect("S1", 0.0, 0.0, 40.0, 40.0),
        hole("S2", 4.99, 20.0, 2.0),
        SHELL.replace('T', &t.to_string())
    );
    run(&f)
}

/// Pins what the kernel answers today (codes, not texts): a refusal, never a wrong body.
#[test]
fn refusals_are_honest() {
    for (name, (errs, vol, issues)) in [("1457 notch 1.5", block(true, 1.5)), ("1457 notch 2.5", block(true, 2.5)), ("1457 notch 2.0", block(true, 2.0)), ("1457 plain 2.5", block(false, 2.5)), ("1457 plain 2.0", block(false, 2.0)), ("1219 1.5", plate(1.5))] {
        eprintln!("{name}: {:?} volume {vol} issues {issues}", errs.iter().map(|e| (&e.0, e.1)).collect::<Vec<_>>());
        assert!(issues == 0, "{name}: invalid body left behind");
        for (code, _, text) in &errs {
            assert!(code.starts_with("shell") || code == "offsetTooLarge", "{name}: {text}");
        }
    }
}

#[test]
#[ignore = "crossing offset walls are refused (shellFailed / shellTooThick): solidcore builds this"]
fn block_with_notch_and_hole_shells_at_1_5() {
    let (errs, v, issues) = block(true, 1.5);
    assert!(errs.is_empty() && issues == 0, "{errs:?}");
    assert!((v - 6301.584938).abs() < 6301.584938 * 1e-5, "volume {v}");
}

#[test]
#[ignore = "crossing offset walls are refused (shellFailed / shellTooThick): solidcore builds this"]
fn block_with_notch_and_hole_shells_at_2_5() {
    let (errs, v, issues) = block(true, 2.5);
    assert!(errs.is_empty() && issues == 0, "{errs:?}");
    assert!((v - 9840.098443).abs() < 9840.098443 * 1e-5, "volume {v}");
}

#[test]
#[ignore = "crossing offset walls are refused (shellFailed / shellTooThick): solidcore builds this"]
fn block_with_hole_only_shells_at_2_5() {
    let (errs, _, issues) = block(false, 2.5);
    assert!(errs.is_empty() && issues == 0, "{errs:?}");
}

#[test]
#[ignore = "the hole offset crosses the wall offset by 0.01 mm: refused (shellTooThick), solidcore builds 4564.924657"]
fn plate_with_a_hole_near_the_edge_shells_at_1_5() {
    let (errs, v, issues) = plate(1.5);
    assert!(errs.is_empty() && issues == 0, "{errs:?}");
    assert!((v - 4564.924657).abs() < 4564.924657 * 1e-6, "volume {v}");
}
