//! A revolve of an ellipse (or circle) whose centre lies on the revolve axis.
//!  - the half of it on one side of the axis (the region an axis line cuts off) revolves into a spheroid;
//!  - the whole closed curve, mirror symmetric about the axis, revolved a full turn, is read as its half: the same spheroid
//!    (each half sweeps the solid once, so the two would double-cover it);
//!  - a closed curve that crosses the axis without that symmetry (centre off the axis, or a tilted ellipse), or the whole
//!    symmetric curve through less than a full turn, is refused with `profileCrossesAxis` and a hint saying why.
//! Run with `PRINT=1 -- --nocapture` to see the numbers.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use std::f64::consts::PI;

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

struct Res {
    codes: Vec<String>,
    errors: Vec<String>,
    hint: String,
    vol: f64,
    area: f64,
    kinds: Vec<&'static str>,
    lumps: usize,
    valid: Vec<String>,
}

fn run(feats: &str) -> Res {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{feats}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errors: Vec<String> = r.errors.iter().map(|e| format!("{}:{} {:?}", e.feature, e.error.code, e.error.params)).collect();
    let codes = r.errors.iter().map(|e| e.error.code.clone()).collect();
    let hint = r
        .errors
        .iter()
        .flat_map(|e| e.error.params.iter())
        .filter(|(k, _)| k == "hint" || k == "detail")
        .filter_map(|(_, v)| v.as_str().map(str::to_string))
        .collect::<Vec<_>>()
        .join(" | ");
    let mut o = Res { codes, errors, hint, vol: 0.0, area: 0.0, kinds: vec![], lumps: 0, valid: vec![] };
    if let Some(b) = ex.0.body.as_ref() {
        let m = ck_topo::mass::mass_props(b);
        o.vol = m.volume;
        o.area = m.area;
        o.kinds = b.face_ids().map(|f| b.face(f).surface.kind()).collect();
        o.lumps = b.lump_ids().count();
        o.valid = ck_check::validate(b, 1e-6).iter().map(|i| format!("{} {}", i.code, i.detail)).collect();
    }
    if std::env::var("PRINT").is_ok() {
        eprintln!("vol {} area {} faces {:?} lumps {} valid {:?} errors {:?} hint {}", o.vol, o.area, o.kinds, o.lumps, o.valid, o.errors, o.hint);
    }
    o
}

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs().max(1e-12)
}

/// Area of a spheroid with polar semi-axis `c` (along the axis) and equatorial radius `a`.
fn spheroid_area(a: f64, c: f64) -> f64 {
    if (a - c).abs() < 1e-12 {
        return 4.0 * PI * a * a;
    }
    if c < a {
        let e = (1.0 - c * c / (a * a)).sqrt();
        2.0 * PI * a * a * (1.0 + (1.0 - e * e) / e * e.atanh())
    } else {
        let e = (1.0 - a * a / (c * c)).sqrt();
        2.0 * PI * a * a * (1.0 + c / (a * e) * e.asin())
    }
}

/// Sketch on the front plane (x right, y up): an ellipse centred at (`cx`, 0) whose first semi-axis `s1` runs at `rot`
/// degrees from +y (the axis direction), the second semi-axis `s2`; the revolve axis is the y axis, a construction line
/// (`axis_line` false) or a solid line through the ellipse that cuts it in two regions (`axis_line` true, the revolve then
/// picks the region at `pick`).
fn wire(cx: f64, s1: f64, s2: f64, rot: f64, axis_line: bool, angle: f64, pick: Option<[f64; 2]>) -> String {
    let (sn, cs) = rot.to_radians().sin_cos();
    let (px, py) = (cx - s1 * sn, s1 * cs);
    let big = 2.0 * (s1.max(s2) + cx.abs());
    let cons = if axis_line { "false" } else { "true" };
    let pick = pick.map_or(String::new(), |p| format!(r#","regionAt":[[{},{}]]"#, p[0], p[1]));
    format!(
        r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"front"}},
  "points":[{{"id":"o","x":0,"y":{nb},"fixed":true}},{{"id":"a","x":0,"y":{big},"fixed":true}},
            {{"id":"c","x":{cx},"y":0,"fixed":true}},{{"id":"p","x":{px},"y":{py},"fixed":true}}],
  "entities":[{{"type":"line","id":"ax","p1":"o","p2":"a","construction":{cons}}},{{"type":"ellipse","id":"e1","c":"c","p":"p","r":{s2}}}],
  "constraints":[]}},
 {{"type":"revolve","id":"F2","op":"add","sketch":"S1","axis":"ax","angle":{angle}{pick}}}"#,
        nb = -big
    )
}

fn assert_spheroid(o: &Res, eq: f64, polar: f64, what: &str) {
    assert!(o.errors.is_empty(), "{what}: {:?}", o.errors);
    assert!(o.valid.is_empty(), "{what}: {:?}", o.valid);
    assert_eq!(o.lumps, 1, "{what}");
    let v = 4.0 / 3.0 * PI * eq * eq * polar;
    assert!(rel(o.vol, v) < 1e-6, "{what}: volume {} vs {v}", o.vol);
    let a = spheroid_area(eq, polar);
    assert!(rel(o.area, a) < 1e-6, "{what}: area {} vs {a}", o.area);
}

#[test]
fn half_ellipse_cut_by_the_axis_revolves_to_a_spheroid() {
    // polar semi-axis 10 (prolate) and 4 (oblate), equatorial 6; either half
    for (polar, eq) in [(10.0, 6.0), (4.0, 6.0)] {
        for side in [1.0, -1.0] {
            let o = run(&wire(0.0, polar, eq, 0.0, true, 360.0, Some([side * eq * 0.5, 0.0])));
            assert_spheroid(&o, eq, polar, &format!("half ellipse polar {polar} eq {eq} side {side}"));
        }
    }
}

#[test]
fn whole_ellipse_centred_on_the_axis_revolves_as_its_half() {
    // the ellipse's first axis along the revolve axis, or across it (rot 90: the first semi-axis is then the equatorial one)
    for (s1, s2, rot) in [(10.0, 6.0, 0.0), (4.0, 6.0, 0.0), (6.0, 10.0, 90.0), (5.0, 5.0, 0.0)] {
        let (polar, eq) = if rot == 0.0 { (s1, s2) } else { (s2, s1) };
        for angle in [360.0, -360.0] {
            let o = run(&wire(0.0, s1, s2, rot, false, angle, None));
            assert_spheroid(&o, eq, polar, &format!("whole ellipse {s1} {s2} rot {rot} angle {angle}"));
        }
    }
}

#[test]
fn an_ellipse_across_the_axis_without_symmetry_is_refused_with_the_reason() {
    // centre off the axis (still crossing it), and a tilted ellipse centred on it
    for (cx, rot) in [(2.0, 0.0), (0.0, 30.0)] {
        let o = run(&wire(cx, 10.0, 6.0, rot, false, 360.0, None));
        assert_eq!(o.codes, ["profileCrossesAxis"], "cx {cx} rot {rot}: {:?}", o.errors);
        assert!(o.hint.contains("both sides of the axis"), "cx {cx} rot {rot}: {}", o.hint);
    }
    // the whole symmetric ellipse through part of a turn: each half sweeps its own wedge, refused (revolve the half)
    let o = run(&wire(0.0, 10.0, 6.0, 0.0, false, 90.0, None));
    assert_eq!(o.codes, ["profileCrossesAxis"], "{:?}", o.errors);
    assert!(o.hint.contains("full turn"), "{}", o.hint);
}

/// Front-plane sketch with the y axis as a construction line and the given extra points / entities, revolved a full turn.
fn wire_with(points: &str, ents: &str) -> String {
    format!(
        r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"front"}},
  "points":[{{"id":"o","x":0,"y":-50,"fixed":true}},{{"id":"a","x":0,"y":50,"fixed":true}}{points}],
  "entities":[{{"type":"line","id":"ax","p1":"o","p2":"a","construction":true}}{ents}],
  "constraints":[]}},
 {{"type":"revolve","id":"F2","op":"add","sketch":"S1","axis":"ax","angle":360}}"#
    )
}

#[test]
fn whole_circle_on_the_axis_is_a_ball_and_holes_become_voids() {
    // a circle centred on the axis: a true sphere
    let o = run(&wire_with(r#",{"id":"c","x":0,"y":3,"fixed":true}"#, r#",{"type":"circle","id":"e1","c":"c","r":7}"#));
    assert_spheroid(&o, 7.0, 7.0, "circle");
    assert_eq!(o.kinds, ["sphere"]);
    // an ellipse with a circle hole and a smaller ellipse hole, all centred on the axis: a spheroid with two voids
    let o = run(&wire_with(
        r#",{"id":"c","x":0,"y":0,"fixed":true},{"id":"p","x":0,"y":20,"fixed":true},{"id":"h1","x":0,"y":10,"fixed":true},
            {"id":"h2","x":0,"y":-8,"fixed":true},{"id":"q2","x":3,"y":-8,"fixed":true}"#,
        r#",{"type":"ellipse","id":"e1","c":"c","p":"p","r":12},{"type":"circle","id":"e2","c":"h1","r":4},
           {"type":"ellipse","id":"e3","c":"h2","p":"q2","r":5}"#,
    ));
    assert!(o.errors.is_empty() && o.valid.is_empty(), "{:?} {:?}", o.errors, o.valid);
    let v = 4.0 / 3.0 * PI * (12.0 * 12.0 * 20.0 - 4.0f64.powi(3) - 3.0 * 3.0 * 5.0);
    assert!(rel(o.vol, v) < 1e-6, "hollow spheroid volume {} vs {v}", o.vol);
}
