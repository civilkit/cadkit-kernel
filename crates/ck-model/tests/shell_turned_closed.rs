//! Bench cases shell/frustum-*, box-walls-meeting, sphere-*-opening: a body shelled so thick that the cavity is empty, or closes
//! below the opening (a void inside the body, or nothing at all), or that meets the opening in a pinhole. Volume and area are the closed forms of the case documents (1e-6 relative).
//! A wall that leaves no cavity at all hollows nothing: the shell is refused (`shellTooThick`), never returned as the body
//! unchanged (the last-stand corpus classes such a request as having no solid answer, and an unchanged body as its trap).
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use std::f64::consts::PI;

struct Exec(Brep);
impl regen::FeatureExec for Exec {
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

fn check(features: &str, vol: f64, area: f64) {
    let text = format!(r#"{{"format":"ck-part","version":1,"features":{features}}}"#);
    let part = Part::parse(&text).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs: Vec<String> = res.errors.iter().map(|e| e.error.describe()).collect();
    assert!(errs.is_empty(), "{errs:?}");
    let b = ex.0.body.as_ref().unwrap();
    assert_eq!(ck_topo::check::check(b, 1e-6).len(), 0);
    assert_eq!(b.lump_ids().count(), 1);
    let m = ck_topo::mass::mass_props(b);
    assert!((m.volume - vol).abs() < 1e-6 * vol, "volume {} want {vol}", m.volume);
    assert!((m.area - area).abs() < 1e-6 * area, "area {} want {area}", m.area);
}

/// The errors of the part made of `features`, which must refuse its shell (feature F4, or F3 on the box) as too thick, saying
/// that the wall fills the whole body.
fn refused_as_too_thick(features: &str) {
    let text = format!(r#"{{"format":"ck-part","version":1,"features":{features}}}"#);
    let part = Part::parse(&text).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs: Vec<String> = res.errors.iter().map(|e| e.error.describe()).collect();
    assert!(errs.len() == 1 && errs[0].contains("shellTooThick") && errs[0].contains("fills the whole body"), "{errs:?}");
}

/// A cylinder (feature F2) of radius 20 and height 30 shelled with the face `open` removed.
fn cylinder(open: &str, t: f64) -> String {
    format!(
        r#"[{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"c0","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c0","r":20}}],"constraints":[]}},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":30}},{{"type":"shell","id":"F4","faces":["{open}"],"thickness":{t}}}]"#
    )
}

/// A wall as thick as the cylinder's radius, or thicker, opened at either end: refused, never the cylinder unchanged.
#[test]
fn cylinder_shelled_as_thick_as_its_radius_is_refused() {
    for (open, t) in [("F2.C0", 20.0), ("F2.C0", 25.0), ("F2.C1", 20.0), ("F2.C0", 29.0)] {
        refused_as_too_thick(&cylinder(open, t));
    }
    // just under the radius it builds: the cylinder less the cavity of radius 1, open at the bottom, 11 high
    let t = 19.0;
    let (ri, h) = (20.0 - t, 30.0 - t);
    check(&cylinder("F2.C0", t), PI * 400.0 * 30.0 - PI * ri * ri * h, PI * 400.0 + 2.0 * PI * 20.0 * 30.0 + PI * (400.0 - ri * ri) + 2.0 * PI * ri * h + PI * ri * ri);
}

/// The chamfer cap of a cylinder (radius 20, height 26 to the chamfer, which ends at radius 17 at the height 30) revolved, its
/// chamfer cone opened: the cavity (kept faces moved in by t) seals below the cone, so the shell is the body less a closed void
/// (exact on ci/main, refused by the first take of this branch).
#[test]
fn opened_chamfer_cone_with_the_cavity_sealed_below_it_builds() {
    let cap = r#"[{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]}, {"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "p0", "x": 0, "y": 0}, {"id": "p1", "x": 20, "y": 0}, {"id": "p2", "x": 20, "y": 26}, {"id": "p3", "x": 17, "y": 30}, {"id": "p4", "x": 0, "y": 30}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "p0", "p2": "p1"}, {"type": "line", "id": "e2", "p1": "p1", "p2": "p2"}, {"type": "line", "id": "e3", "p1": "p2", "p2": "p3"}, {"type": "line", "id": "e4", "p1": "p3", "p2": "p4"}, {"type": "line", "id": "e5", "p1": "p4", "p2": "p0"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []}, {"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 360}"#;
    // body: the cylinder of height 26 and the frustum 20 -> 17 over 4 (Pappus); cavity: radius 20 - t from t to 30 - t
    let body = PI * 400.0 * 26.0 + PI * 4.0 / 3.0 * (400.0 + 340.0 + 289.0);
    let body_area = PI * 400.0 + 2.0 * PI * 20.0 * 26.0 + PI * (20.0 + 17.0) * 5.0 + PI * 289.0;
    for t in [5.0, 10.0] {
        let (ri, h) = (20.0 - t, 30.0 - 2.0 * t);
        let feats = format!(r#"{cap}, {{"type": "shell", "id": "F4", "faces": ["F3.S.e3"], "thickness": {t}}}]"#);
        check(&feats, body - PI * ri * ri * h, body_area + 2.0 * PI * ri * ri + 2.0 * PI * ri * h);
    }
}

#[test]
fn frustum_sealed_below_its_opening() {
    check(r#"[{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]}, {"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "b", "x": 6, "y": 0}, {"id": "s", "x": 3, "y": 4}, {"id": "t", "x": 0, "y": 4}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "o", "p2": "b"}, {"type": "line", "id": "e2", "p1": "b", "p2": "s"}, {"type": "line", "id": "e3", "p1": "s", "p2": "t"}, {"type": "line", "id": "e4", "p1": "t", "p2": "o"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []}, {"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 360}, {"type": "shell", "id": "F4", "faces": ["F3.S.e3"], "thickness": 2.7}]"#, 263.592190006798, 285.7592677705276);
}

#[test]
fn tall_frustum_sealed_below_its_opening() {
    check(r#"[{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]}, {"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "b", "x": 7, "y": 0}, {"id": "s", "x": 1, "y": 8}, {"id": "t", "x": 0, "y": 8}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "o", "p2": "b"}, {"type": "line", "id": "e2", "p1": "b", "p2": "s"}, {"type": "line", "id": "e3", "p1": "s", "p2": "t"}, {"type": "line", "id": "e4", "p1": "t", "p2": "o"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []}, {"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 360}, {"type": "shell", "id": "F4", "faces": ["F3.S.e3"], "thickness": 2}]"#, 439.822971502571, 483.80526865282815);
}

/// A wall as thick as the frustum allows leaves no cavity: refused (it was the frustum unchanged).
#[test]
fn frustum_too_thick_to_hollow_is_refused() {
    refused_as_too_thick(r#"[{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]}, {"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "b", "x": 6, "y": 0}, {"id": "s", "x": 3, "y": 4}, {"id": "t", "x": 0, "y": 4}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "o", "p2": "b"}, {"type": "line", "id": "e2", "p1": "b", "p2": "s"}, {"type": "line", "id": "e3", "p1": "s", "p2": "t"}, {"type": "line", "id": "e4", "p1": "t", "p2": "o"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []}, {"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 360}, {"type": "shell", "id": "F4", "faces": ["F3.S.e3"], "thickness": 3.5}]"#);
}

/// A 10 x 8 x 6 box shelled 4 thick with its top open: the walls 8 apart meet, the cavity is flat. Refused (it was the box
/// unchanged).
#[test]
fn box_whose_walls_meet_is_refused() {
    refused_as_too_thick(r#"[{"type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "p0", "x": 0, "y": 0}, {"id": "p1", "x": 10, "y": 0}, {"id": "p2", "x": 10, "y": 8}, {"id": "p3", "x": 0, "y": 8}], "entities": [{"type": "line", "id": "e1", "p1": "p0", "p2": "p1"}, {"type": "line", "id": "e2", "p1": "p1", "p2": "p2"}, {"type": "line", "id": "e3", "p1": "p2", "p2": "p3"}, {"type": "line", "id": "e4", "p1": "p3", "p2": "p0"}], "constraints": []}, {"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 6}, {"type": "shell", "id": "F3", "faces": ["F2.C1"], "thickness": 4}]"#);
}

#[test]
fn bored_frustum_sealed_below_its_opening() {
    check(r#"[{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]}, {"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 1, "y": 0}, {"id": "b", "x": 6, "y": 0}, {"id": "s", "x": 3, "y": 4}, {"id": "t", "x": 1, "y": 4}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "o", "p2": "b"}, {"type": "line", "id": "e2", "p1": "b", "p2": "s"}, {"type": "line", "id": "e3", "p1": "s", "p2": "t"}, {"type": "line", "id": "e4", "p1": "t", "p2": "o"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []}, {"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 360}, {"type": "shell", "id": "F4", "faces": ["F3.S.e3"], "thickness": 1}]"#, 206.6469834361286, 435.63418129778466);
}

#[test]
fn sphere_pinhole_opening() {
    check(r#"[{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]}, {"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "s", "x": 0, "y": -5}, {"id": "r", "x": 3.00013332870391, "y": 3.9999}, {"id": "t", "x": 0, "y": 3.9999}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "arc", "id": "e1", "c": "o", "p1": "s", "p2": "r"}, {"type": "line", "id": "e2", "p1": "r", "p2": "t"}, {"type": "line", "id": "e3", "p1": "t", "p2": "s"}, {"id": "ax", "type": "line", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []}, {"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 360}, {"type": "shell", "id": "F4", "faces": ["F3.S.e2"], "thickness": 1}]"#, 240.8526093418292, 512.0739476683598);
}

#[test]
fn ball_tipped_cone_hollowed_past_its_tip() {
    check(r#"[{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]}, {"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "b", "x": 6, "y": 0}, {"id": "k", "x": 0.8944271909999159, "y": 10.211145618000169}, {"id": "c", "x": 0, "y": 9.76393202250021}, {"id": "t", "x": 0, "y": 10.76393202250021}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "o", "p2": "b"}, {"type": "line", "id": "e2", "p1": "b", "p2": "k"}, {"type": "arc", "id": "e3", "c": "c", "p1": "k", "p2": "t"}, {"type": "line", "id": "e4", "p1": "t", "p2": "o"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []}, {"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 360}, {"type": "shell", "id": "F4", "faces": [], "thickness": 1.5}]"#, 356.14396672658424, 493.62807104273763);
}

#[test]
fn sphere_opening_sealed() {
    check(r#"[{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]}, {"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "s", "x": 0, "y": -5}, {"id": "r", "x": 2.179449471770337, "y": 4.5}, {"id": "t", "x": 0, "y": 4.5}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "arc", "id": "e1", "c": "o", "p1": "s", "p2": "r"}, {"type": "line", "id": "e2", "p1": "r", "p2": "t"}, {"type": "line", "id": "e3", "p1": "t", "p2": "s"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []}, {"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 360}, {"type": "shell", "id": "F4", "faces": ["F3.S.e2"], "thickness": 1}]"#, 251.72011131637514, 514.435796959326);
}

