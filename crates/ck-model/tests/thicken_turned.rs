//! Bench cases thicken/*: a sheet of revolution thickened by the radius of its curvature or more, so the offset layer collapses
//! to a point, or passes it and drops. Volume and area are the closed forms of the case documents (1e-6 relative).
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
fn hemisphere_to_its_center() {
    check(r#"[{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]}, {"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "r", "x": 5, "y": 0}, {"id": "t", "x": 0, "y": 5}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "arc", "id": "e1", "c": "o", "p1": "r", "p2": "t"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []}, {"type": "surfaceRevolve", "id": "F3", "sketch": "F2", "axis": "ax", "angle": 360}, {"type": "thicken", "id": "F4", "surface": "F3", "thickness": 5, "side": "back"}]"#, 261.79938779914943, 235.61944901923448);
}

#[test]
fn cup_past_its_bend() {
    check(r#"[{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]}, {"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "a", "x": 4, "y": 0}, {"id": "c", "x": 4, "y": 2}, {"id": "q", "x": 6, "y": 2}, {"id": "t", "x": 6, "y": 10}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "o", "p2": "a"}, {"type": "arc", "id": "e2", "c": "c", "p1": "a", "p2": "q"}, {"type": "line", "id": "e3", "p1": "q", "p2": "t"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []}, {"type": "surfaceRevolve", "id": "F3", "sketch": "F2", "axis": "ax", "angle": 360}, {"type": "thicken", "id": "F4", "surface": "F3", "thickness": 3, "side": "front"}]"#, 903.1013080004373, 700.992_180_619_494);
}

#[test]
fn narrow_cup_thickened_twice_its_bend() {
    check(r#"[{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]}, {"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "a", "x": 3, "y": 0}, {"id": "c", "x": 3, "y": 2}, {"id": "q", "x": 5, "y": 2}, {"id": "t", "x": 5, "y": 10}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "o", "p2": "a"}, {"type": "arc", "id": "e2", "c": "c", "p1": "a", "p2": "q"}, {"type": "line", "id": "e3", "p1": "q", "p2": "t"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []}, {"type": "surfaceRevolve", "id": "F3", "sketch": "F2", "axis": "ax", "angle": 360}, {"type": "thicken", "id": "F4", "surface": "F3", "thickness": 4, "side": "front"}]"#, 741.990_429_786_717_9, 480.19104198756845);
}

#[test]
fn pan_thickened_three_times_its_bend() {
    check(r#"[{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]}, {"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "a", "x": 5, "y": 0}, {"id": "c", "x": 5, "y": 1}, {"id": "q", "x": 6, "y": 1}, {"id": "t", "x": 6, "y": 8}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "o", "p2": "a"}, {"type": "arc", "id": "e2", "c": "c", "p1": "a", "p2": "q"}, {"type": "line", "id": "e3", "p1": "q", "p2": "t"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []}, {"type": "surfaceRevolve", "id": "F3", "sketch": "F2", "axis": "ax", "angle": 360}, {"type": "thicken", "id": "F4", "surface": "F3", "thickness": 3, "side": "front"}]"#, 755.617_901_737_948_6, 605.4099216908402);
}

