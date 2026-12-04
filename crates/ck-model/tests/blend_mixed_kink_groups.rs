//! Rounds at the reflex kink of a shelled outline (the e2/e3 kink of NIST CTC 02's housing, scaled down), and a selection of
//! groups far apart that only builds group by group.
//!
//! At the kink both kinds of mixed vertex meet in one selection: outside, the corner edge is concave between two convex foot
//! edges; inside, it is convex between two concave floor edges. The corner rounds are built first (the inside one cut by the
//! floor it stands on), then the foot and floor rounds with the arcs where the corner rounds meet the floor. Upright walls give
//! circular arcs and tori; walls drafted 2 degrees give elliptical arcs, rounded by the free-form builder into spline patches.
//! Before, the upright case was refused (an edge used by four faces) and the drafted one left planar tool faces of the straight
//! rounds (and split strips) at both corners.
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

/// Regenerate `features` (a JSON array body); the body and the errors.
fn run(features: &str) -> (ck_topo::body::Body, Vec<String>) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let errors = regen::regen(&part, &RegenOpts::default(), &mut ex).errors.iter().map(|e| e.error.describe()).collect();
    (ex.0.body.expect("a body"), errors)
}

/// The faces of feature `id` as (name, surface kind).
fn faces_of(b: &ck_topo::body::Body, id: &str) -> Vec<(String, String)> {
    let pre = format!("{id}.");
    b.face_ids().map(|f| (b.face_id_str(f), b.face(f).surface.kind().to_string())).filter(|(n, _)| n.starts_with(&pre)).collect()
}

/// An outline with a reflex kink at (-35, 66), extruded 66, its walls drafted `angle` degrees about the top, shelled 8 thick
/// (top removed), and the six edges at the kink rounded R5: outside the corner edge and the two foot edges, inside the
/// corner edge and the two floor edges.
fn kink(angle: f64) -> String {
    let pts = [(-50, 0), (-50, 40), (-35, 66), (-35, 100), (35, 100), (35, 66), (50, 40), (50, 0)];
    let points: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{}","x":{x},"y":{y}}}"#, i + 1)).collect();
    let lines: Vec<String> = (0..8).map(|i| format!(r#"{{"type":"line","id":"e{}","p1":"p{}","p2":"p{}"}}"#, i + 1, i + 1, (i + 1) % 8 + 1)).collect();
    let walls: Vec<String> = (1..=8).map(|i| format!(r#""F3.S.e{i}""#)).collect();
    let pick = |a: &str, b: &str, at: [f64; 3]| format!(r#"{{"faces":["{a}","{b}"],"at":[{},{},{}]}}"#, at[0], at[1], at[2]);
    let edges = [
        pick("F3.S.e2~1", "F3.S.e3~1", [-33.8476, 65.6914, -33.0]),
        pick("F3.C0~1", "F3.S.e2~1", [-40.1952, 52.3828, -66.0]),
        pick("F3.C0~1", "F3.S.e3~1", [-32.6952, 81.5390, -66.0]),
        pick("F3.S.e3~2", "F3.S.e2~2", [-25.9824, 63.5853, -29.0]),
        pick("F3.C0~2", "F3.S.e2~2", [-32.4697, 50.3141, -58.0]),
        pick("F3.C0~2", "F3.S.e3~2", [-24.9697, 76.6419, -58.0]),
    ];
    format!(
        r#"{{"type":"plane","id":"F1","mode":"offset","base":{{"kind":"std","id":"front"}},"offset":-66}},
        {{"type":"sketch","id":"F2","plane":{{"kind":"feature","id":"F1"}},"points":[{}],"entities":[{}],"constraints":[]}},
        {{"type":"extrude","id":"F3","op":"add","sketch":"F2","end":"blind","depth":66}},
        {}
        {{"type":"shell","id":"F5","faces":["F3.C1"],"thickness":8}},
        {{"type":"fillet","id":"F6","radius":5,"edges":[{}]}}"#,
        points.join(","),
        lines.join(","),
        // (no draft feature for upright walls: a zero angle is refused)
        if angle == 0.0 { String::new() } else { format!(r#"{{"type":"draft","id":"F4","neutral":{{"kind":"face","id":"F3.C1"}},"faces":[{}],"angle":{angle}}},"#, walls.join(",")) },
        edges.join(",")
    )
}

#[test]
fn upright_kink_rounds_meet_in_tori_round_the_corner_rounds() {
    let (b, errors) = run(&kink(0.0));
    assert!(errors.is_empty(), "{errors:?}");
    assert!(ck_check::validate(&b, 1e-6).is_empty());
    let fs = faces_of(&b, "F6");
    assert_eq!(fs.iter().filter(|(_, k)| k == "torus").count(), 2, "{fs:?}");
    assert_eq!(fs.iter().filter(|(n, k)| n.starts_with("F6.B") && k == "cylinder").count(), 6, "{fs:?}");
}

#[test]
fn drafted_kink_rounds_meet_in_spline_patches_with_no_tool_face_left() {
    let (b, errors) = run(&kink(2.0));
    assert!(errors.is_empty(), "{errors:?}");
    assert!(ck_check::validate(&b, 1e-6).is_empty());
    let fs = faces_of(&b, "F6");
    assert_eq!(fs.iter().filter(|(n, k)| n.starts_with("F6.B") && k == "spline").count(), 2, "{fs:?}");
    assert_eq!(fs.iter().filter(|(n, k)| n.starts_with("F6.B") && k == "cylinder").count(), 6, "{fs:?}");
    // no face of the straight rounds' tools is left (`S.*`). The arcs' tools here end flush in their own end sections: run on
    // and cut where the straight rounds are cut, as on the NIST part, the result had an edge 4e-3 off the corner round's
    // spring line on this small part and is not taken. A sliver of the arc tools' end caps (`TC*`, under 1 mm2 at each end)
    // stays between the two cuts.
    assert!(!fs.iter().any(|(n, _)| n.starts_with("F6.S.")), "{fs:?}");
    let caps: f64 = b.face_ids().filter(|&f| b.face_id_str(f).starts_with("F6.TC")).map(|f| ck_topo::mass::faces_moments(&b, &[f], ck_geom::Vec3::ZERO).area).sum();
    assert!(caps < 4.0, "{caps} mm2 of tool caps left");
}

/// A plate with a sharp hexagonal boss and an elliptical boss 60 mm apart, the feet of both rounded R3 in one fillet. The
/// elliptical foot needs the free-form builder, which then gets the whole selection and refuses the hexagon's ring of sharp
/// corners; the two groups are built one after the other.
#[test]
fn groups_far_apart_are_built_one_after_the_other() {
    let hex: Vec<(f64, f64)> = (0..6).map(|k| (-50.0 + 25.0 * (k as f64 * 60f64.to_radians()).cos(), 25.0 * (k as f64 * 60f64.to_radians()).sin())).collect();
    let points: Vec<String> = hex.iter().enumerate().map(|(k, (x, y))| format!(r#"{{"id":"h{k}","x":{x},"y":{y}}}"#)).collect();
    let lines: Vec<String> = (0..6).map(|k| format!(r#"{{"type":"line","id":"e{}","p1":"h{k}","p2":"h{}"}}"#, k + 1, (k + 1) % 6)).collect();
    let mut picks: Vec<String> = (0..6)
        .map(|k| {
            let ((x0, y0), (x1, y1)) = (hex[k], hex[(k + 1) % 6]);
            format!(r#"{{"faces":["F2.C1","F5.S.e{}"],"at":[{},{},20]}}"#, k + 1, 0.5 * (x0 + x1), 0.5 * (y0 + y1))
        })
        .collect();
    picks.push(r#"{"faces":["F2.C1","F7.S.el1"],"at":[80,0,20]}"#.into());
    let features = format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":-100,"y":-50}},{{"id":"p2","x":100,"y":-50}},{{"id":"p3","x":100,"y":50}},{{"id":"p4","x":-100,"y":50}}],
          "entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}},
        {{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20}},
        {{"type":"plane","id":"F3","mode":"offset","base":{{"kind":"std","id":"top"}},"offset":20}},
        {{"type":"sketch","id":"F4","plane":{{"kind":"feature","id":"F3"}},"points":[{}],"entities":[{}],"constraints":[]}},
        {{"type":"extrude","id":"F5","op":"add","sketch":"F4","end":"blind","depth":10}},
        {{"type":"sketch","id":"F6","plane":{{"kind":"feature","id":"F3"}},"points":[{{"id":"c","x":50,"y":0}},{{"id":"p","x":80,"y":0}}],"entities":[{{"type":"ellipse","id":"el1","c":"c","p":"p","r":15}}],"constraints":[]}},
        {{"type":"extrude","id":"F7","op":"add","sketch":"F6","end":"blind","depth":10}},
        {{"type":"fillet","id":"F8","radius":3,"edges":[{}]}}"#,
        points.join(","),
        lines.join(","),
        picks.join(",")
    );
    let (b, errors) = run(&features);
    assert!(errors.is_empty(), "{errors:?}");
    assert!(ck_check::validate(&b, 1e-6).is_empty());
    let fs = faces_of(&b, "F8");
    // the hexagon's six rounds keep their picks' numbers, the elliptical foot is B6
    for k in 0..6 {
        assert!(fs.iter().any(|(n, kd)| *n == format!("F8.B{k}") && kd == "cylinder"), "B{k}: {fs:?}");
    }
    assert!(fs.iter().any(|(n, kd)| n == "F8.B6" && kd == "spline"), "{fs:?}");
}
