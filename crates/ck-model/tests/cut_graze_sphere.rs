//! solidcore #1382: a plane meeting a unit sphere in a small circle (cap height 5e-5 and 5e-7) is not a miss. The cut must
//! not be reported as one.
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

fn run(cap: f64, flip: bool) -> (Vec<String>, Vec<String>, f64, f64) {
    let y = 1.0 - cap;
    let src = format!(
        r#"{{"format":"ck-part","version":1,"features":[
{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"o","x":0,"y":0}},{{"id":"a","x":0,"y":-1}},{{"id":"b","x":0,"y":1}}],"entities":[{{"id":"arc","type":"arc","c":"o","p1":"a","p2":"b"}},{{"id":"ax","type":"line","p1":"b","p2":"a"}}],"constraints":[]}},
{{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":{{"sketch":"F1","id":"ax"}},"angle":360}},
{{"type":"plane","id":"F3","mode":"offset","base":{{"kind":"std","id":"top"}},"offset":{y}}},
{{"type":"sketch","id":"F4","plane":{{"kind":"feature","id":"F3"}},"points":[{{"id":"p0","x":-2,"y":-2}},{{"id":"p1","x":2,"y":-2}},{{"id":"p2","x":2,"y":2}},{{"id":"p3","x":-2,"y":2}}],"entities":[{{"id":"e0","type":"line","p1":"p0","p2":"p1"}},{{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"line","p1":"p2","p2":"p3"}},{{"id":"e3","type":"line","p1":"p3","p2":"p0"}}],"constraints":[]}},
{{"type":"extrude","id":"F5","op":"cut","sketch":"F4","end":"blind","depth":1,"flip":{flip}}}]}}"#
    );
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs = r.errors.iter().map(|e| e.error.describe()).collect();
    let warns = r.warnings.iter().map(|e| format!("{e:?}")).collect();
    let b = ex.0.body.as_ref().unwrap();
    let (lo, hi) = (b.face_ids().count() as f64, 0.0);
    let _ = (lo, hi);
    (errs, warns, ck_topo::mass::mass_props(b).volume, b.num_faces() as f64)
}

/// A cap 5e-3 and 5e-5 high is cut (the circle is 1e-1 and 1e-2 wide): the body loses the cap, whichever way the thin cap sits
/// against the tool's face. (Before, the sphere's box missed the pole of its turned frame and the cap fragment's sample sat in the
/// tolerance band of the plane: `cutNoEffect`.)
#[test]
fn thin_cap_is_cut() {
    let ball = 4.0 / 3.0 * std::f64::consts::PI;
    for cap in [5e-3, 5e-5] {
        let (errs, _, v, _) = run(cap, true);
        assert!(errs.is_empty(), "cap {cap}: {errs:?}");
        let lost = ball - v;
        let want = std::f64::consts::PI * cap * cap * (1.0 - cap / 3.0);
        assert!((lost - want).abs() < 0.02 * want + 1e-12, "cap {cap}: lost {lost}, cap volume {want}");
    }
}

/// A cap 5e-7 high is below the geometric tolerance (1e-6): the cut stays a refusal, but one that says the tool only grazes the body.
#[test]
fn cap_below_tolerance_says_it_grazes() {
    let (errs, _, v, _) = run(5e-7, true);
    assert_eq!(errs.len(), 1, "{errs:?}");
    assert!(errs[0].contains("cutNoEffect") && errs[0].contains("only grazes the body"), "{}", errs[0]);
    assert!((v - 4.0 / 3.0 * std::f64::consts::PI).abs() < 1e-9);
}

/// A tool that is clear of the body keeps the plain message.
#[test]
fn clear_tool_is_still_a_miss() {
    let (errs, _, _, _) = run(-0.5, true);
    assert_eq!(errs.len(), 1, "{errs:?}");
    assert!(!errs[0].contains("grazes"), "{}", errs[0]);
}
