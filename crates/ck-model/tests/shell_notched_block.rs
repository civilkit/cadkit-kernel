//! The block of solidcore #1457 (60 x 40 x 10, a r 3 through hole, a 10 x 10 notch half off the front edge), shelled open
//! on the bottom face. The size the refusal offers must be a thickness that builds a valid body.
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

struct R {
    errs: Vec<(String, Option<f64>, String)>,
    volume: f64,
    issues: Vec<String>,
}

fn run_with(open: &str, t: f64) -> R {
    let hole = r#"{"type":"sketch","id":"S2","plane":{"kind":"std","id":"front"},"points":[{"id":"c","x":22.5,"y":7}],"entities":[{"id":"e1","type":"circle","c":"c","r":3}],"constraints":[]}"#;
    let src = format!(
        r#"{{"format":"ck-part","version":1,"features":[{},{{"type":"extrude","id":"F2","op":"add","sketch":"S1","end":"blind","depth":10}},{hole},{{"type":"extrude","id":"F3","op":"cut","sketch":"S2","end":"through","flip":true}},{},{{"type":"extrude","id":"F5","op":"cut","sketch":"S3","end":"through","flip":true}},{{"type":"shell","id":"F6","faces":["{open}"],"thickness":{t}}}]}}"#,
        rect("S1", 0.0, 0.0, 60.0, 40.0),
        rect("S3", 25.0, -5.0, 35.0, 5.0)
    );
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs = r
        .errors
        .iter()
        .map(|e| {
            let offered = e.error.params.iter().find_map(|(k, v)| match (k.as_str(), v) {
                ("maxSize", Json::Obj(_)) => v.get("value").and_then(|x| x.as_f64()),
                _ => None,
            });
            (e.error.code.to_string(), offered, e.error.describe())
        })
        .collect();
    let b = ex.0.body.as_ref().unwrap();
    R { errs, volume: ck_topo::mass::mass_props(b).volume, issues: ck_check::validate(b, 1e-6).iter().map(|i| format!("{} {} {}", i.code, i.entity, i.detail)).collect() }
}

/// Thickness 0.04 builds and 0.3 / 1.5 are refused. What a refusal offers must agree everywhere (the sentence, `maxThickness`,
/// `maxSize`) and must be a thickness that builds a valid body; the old sentence said "use at most 0.07" at 0.3 and "0.04" at 1.5.
#[test]
fn offered_thickness_builds_and_is_the_one_in_the_sentence() {
    let ok = run_with("F2.C0", 0.04);
    assert!(ok.errs.is_empty() && ok.issues.is_empty(), "{:?} {:?}", ok.errs, ok.issues);
    let mut offered = vec![];
    for t in [0.3, 0.8, 1.5] {
        let r = run_with("F2.C0", t);
        assert_eq!(r.errs.len(), 1, "t={t}: {:?}", r.errs);
        let (code, max, text) = &r.errs[0];
        assert!(code == "shellFailed" || code == "shellTooThick", "t={t}: {text}");
        let m = max.unwrap_or_else(|| panic!("t={t}: no maxSize: {text}"));
        assert!(m < t && text.contains(&format!("use at most {m} mm")), "t={t}: {text}");
        assert!(text.contains(&format!("\"maxThickness\":{m}")), "t={t}: {text}");
        let b = run_with("F2.C0", m);
        assert!(b.errs.is_empty() && b.issues.is_empty(), "t={t}: offered {m} gives {:?} {:?}", b.errs, b.issues);
        offered.push(m);
    }
    // the true limit is about 0.085 (the 0.2 mm web between the hole and the notch corner): every offer is close to it
    assert!(offered.iter().all(|m| *m >= 0.07), "offered sizes {offered:?}");
}
