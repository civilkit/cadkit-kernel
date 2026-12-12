//! Bench cases shell/frustum-*, box-walls-meeting, sphere-*-opening: a body shelled so thick that the cavity is empty, or closes
//! below the opening (a void inside the body, or nothing at all), or that meets the opening in a pinhole. Volume and area are the closed forms of the case documents (1e-6 relative).
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;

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

#[test]
fn frustum_sealed_below_its_opening() {
    check(r#"[{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]}, {"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "b", "x": 6, "y": 0}, {"id": "s", "x": 3, "y": 4}, {"id": "t", "x": 0, "y": 4}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "o", "p2": "b"}, {"type": "line", "id": "e2", "p1": "b", "p2": "s"}, {"type": "line", "id": "e3", "p1": "s", "p2": "t"}, {"type": "line", "id": "e4", "p1": "t", "p2": "o"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []}, {"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 360}, {"type": "shell", "id": "F4", "faces": ["F3.S.e3"], "thickness": 2.7}]"#, 263.592190006798, 285.7592677705276);
}

#[test]
fn tall_frustum_sealed_below_its_opening() {
    check(r#"[{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]}, {"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "b", "x": 7, "y": 0}, {"id": "s", "x": 1, "y": 8}, {"id": "t", "x": 0, "y": 8}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "o", "p2": "b"}, {"type": "line", "id": "e2", "p1": "b", "p2": "s"}, {"type": "line", "id": "e3", "p1": "s", "p2": "t"}, {"type": "line", "id": "e4", "p1": "t", "p2": "o"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []}, {"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 360}, {"type": "shell", "id": "F4", "faces": ["F3.S.e3"], "thickness": 2}]"#, 439.822971502571, 483.80526865282815);
}

#[test]
fn frustum_too_thick_to_hollow() {
    check(r#"[{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]}, {"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "b", "x": 6, "y": 0}, {"id": "s", "x": 3, "y": 4}, {"id": "t", "x": 0, "y": 4}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "o", "p2": "b"}, {"type": "line", "id": "e2", "p1": "b", "p2": "s"}, {"type": "line", "id": "e3", "p1": "s", "p2": "t"}, {"type": "line", "id": "e4", "p1": "t", "p2": "o"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []}, {"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 360}, {"type": "shell", "id": "F4", "faces": ["F3.S.e3"], "thickness": 3.5}]"#, 263.89378290154264, 282.7433388230814);
}

#[test]
fn box_walls_meeting() {
    check(r#"[{"type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "p0", "x": 0, "y": 0}, {"id": "p1", "x": 10, "y": 0}, {"id": "p2", "x": 10, "y": 8}, {"id": "p3", "x": 0, "y": 8}], "entities": [{"type": "line", "id": "e1", "p1": "p0", "p2": "p1"}, {"type": "line", "id": "e2", "p1": "p1", "p2": "p2"}, {"type": "line", "id": "e3", "p1": "p2", "p2": "p3"}, {"type": "line", "id": "e4", "p1": "p3", "p2": "p0"}], "constraints": []}, {"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 6}, {"type": "shell", "id": "F3", "faces": ["F2.C1"], "thickness": 4}]"#, 480.0, 376.0);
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

