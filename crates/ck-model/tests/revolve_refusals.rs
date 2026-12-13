//! A revolve that cannot make a solid is refused with the reason, never built: an angle of 0 (or so small that no point
//! of the profile moves by more than the model tolerance), a profile on both sides of the axis through part of a turn,
//! and an axis that is not a line in the profile's plane. A real angle, however small, builds the wedge of the closed
//! form volume, and the body before a refused cut stays as it was.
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

/// (body, errors as `feature:code`, the first error's `detail`)
fn run(feats: &[String]) -> (Option<Body>, Vec<String>, String) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, feats.join(","));
    let part = Part::parse(&src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs = r.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect();
    let detail = r.errors.first().and_then(|e| e.error.params.iter().find(|(k, _)| k == "detail")).and_then(|(_, v)| v.as_str().map(String::from)).unwrap_or_default();
    (ex.0.body.clone(), errs, detail)
}

fn rect_sketch(id: &str, plane: &str, r: [f64; 4], extra_pts: &str, extra_ents: &str) -> String {
    let [x0, y0, x1, y1] = r;
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{{"id":"p1","x":{x0},"y":{y0}}},{{"id":"p2","x":{x1},"y":{y0}}},{{"id":"p3","x":{x1},"y":{y1}}},{{"id":"p4","x":{x0},"y":{y1}}}{extra_pts}],"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}{extra_ents}],"constraints":[]}}"#
    )
}
const FRONT: &str = r#"{"kind":"std","id":"front"}"#;
const AXPTS: &str = r#",{"id":"a1","x":0,"y":-50},{"id":"a2","x":0,"y":50}"#;
const AXENT: &str = r#",{"type":"line","id":"ax","p1":"a1","p2":"a2","construction":true}"#;

/// A rectangle of the front plane revolved about the sketch's own Y axis line.
fn revolve(r: [f64; 4], fields: &str) -> Vec<String> {
    vec![rect_sketch("S1", FRONT, r, AXPTS, AXENT), format!(r#"{{"type":"revolve","id":"R1","op":"add","sketch":"S1","axis":"ax"{fields}}}"#)]
}

fn valid_volume(b: &Option<Body>) -> f64 {
    let b = b.as_ref().expect("a body");
    assert!(ck_topo::check::check(b, 1e-6).is_empty(), "{:?}", ck_topo::check::check(b, 1e-6));
    ck_topo::mass::mass_props(b).volume
}

#[test]
fn a_zero_or_vanishing_angle_is_refused_with_the_reason() {
    for fields in [r#","angle":0"#, r#","angle":-0.0"#, r#","angle":"=1-1""#, r#","angle":0,"end":"mid""#, r#","angle":1e-10"#, r#","angle":1e-7"#, r#","angle":0,"thin":{"thickness":0.5}"#] {
        let (b, errs, detail) = run(&revolve([2.0, 0.0, 5.0, 10.0], fields));
        assert_eq!(errs, ["R1:invalidValue"], "{fields}");
        assert!(detail.contains("revolve angle") && detail.contains("no solid"), "{fields}: {detail}");
        assert!(b.is_none(), "{fields}");
    }
}

#[test]
fn a_refused_zero_angle_cut_leaves_the_body_as_it_was() {
    let mut f = vec![r#"{"type":"box","id":"B","op":"add","center":[0,0,0],"size":[20,20,20]}"#.to_string()];
    f.extend(revolve([2.0, 0.0, 5.0, 5.0], r#","angle":0"#).into_iter().map(|s| s.replace(r#""op":"add""#, r#""op":"cut""#)));
    let (b, errs, _) = run(&f);
    assert_eq!(errs, ["R1:invalidValue"]);
    assert!((valid_volume(&b) - 8000.0).abs() < 1e-6);
}

#[test]
fn a_small_real_angle_builds_the_wedge() {
    // ring wedge: theta / 2 * (5^2 - 2^2) * 10 = 105 theta
    for deg in [90.0f64, 0.01] {
        let (b, errs, _) = run(&revolve([2.0, 0.0, 5.0, 10.0], &format!(r#","angle":{deg}"#)));
        assert!(errs.is_empty(), "{deg}: {errs:?}");
        let want = 105.0 * deg.to_radians();
        let v = valid_volume(&b);
        assert!((v - want).abs() < 1e-6 * want.max(1.0), "{deg}: {v} vs {want}");
    }
}

#[test]
fn a_profile_across_the_axis_is_refused() {
    for angle in [90, 360] {
        let (b, errs, _) = run(&revolve([-2.0, 0.0, 5.0, 10.0], &format!(r#","angle":{angle}"#)));
        assert_eq!(errs, ["R1:profileCrossesAxis"], "{angle}");
        assert!(b.is_none());
    }
}

#[test]
fn an_axis_out_of_the_profile_plane_is_refused_with_the_reason() {
    // square to the profile plane through the profile, square to it beside the profile, and parallel in an offset plane
    let square = r#"{"type":"sketch","id":"SA","plane":{"kind":"std","id":"top"},"points":[{"id":"a1","x":0,"y":-20},{"id":"a2","x":0,"y":20}],"entities":[{"type":"line","id":"ax","p1":"a1","p2":"a2"}],"constraints":[]}"#;
    let offset = r#"{"type":"plane","id":"PL","mode":"offset","base":{"kind":"std","id":"front"},"offset":5},{"type":"sketch","id":"SA","plane":{"kind":"feature","id":"PL"},"points":[{"id":"a1","x":0,"y":-20},{"id":"a2","x":0,"y":20}],"entities":[{"type":"line","id":"ax","p1":"a1","p2":"a2"}],"constraints":[]}"#;
    for (axis, rect, why) in [
        (square, [-2.0, -2.0, 5.0, 10.0], "not parallel"),
        (square, [2.0, 2.0, 5.0, 10.0], "not parallel"),
        (offset, [2.0, 0.0, 5.0, 10.0], "parallel to the profile's but apart"),
    ] {
        let f = [axis.to_string(), rect_sketch("S1", FRONT, rect, "", ""), r#"{"type":"revolve","id":"R1","op":"add","sketch":"S1","axis":{"sketch":"SA","id":"ax"},"angle":90}"#.into()];
        let (b, errs, detail) = run(&f);
        assert_eq!(errs, ["R1:revolveAxisNotInPlane"], "{rect:?}");
        assert!(detail.contains(why), "{detail}");
        assert!(b.is_none());
    }
}
