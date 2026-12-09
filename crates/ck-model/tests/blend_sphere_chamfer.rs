//! Chamfers of a circular edge against a ball (a sphere on the axis of the edge): the legs are straight-line chords of the ball
//! and an angle is cast from the straight face to where it first meets the ball. Each volume is an independent closed form: the
//! part's volume less (convex) or plus (concave) 2 pi times the first moment about the axis of the chamfer's meridian section
//! (triangle plus or minus circular segment; by Green's theorem the contour integral of x^2/2 dy), checked with validity.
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

fn run(features: &str, want: f64) {
    let text = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::parse(&text).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(res.errors.is_empty(), "{:?}", res.errors.iter().map(|e| format!("{} {}", e.error.code, ck_json::to_string(&ck_json::Json::Obj(e.error.params.clone())))).collect::<Vec<_>>());
    let b = ex.0.body.as_ref().unwrap();
    let v = ck_topo::mass::mass_props(b).volume;
    assert!((v - want).abs() < 1e-6 * want, "volume {v} vs {want}");
    assert_eq!(ck_topo::check::check(b, 1e-6).len(), 0);
}

#[test]
fn concave_ball_on_plate() {
    run(
        r#"{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, -6], "xDir": [1, 0, 0], "yDir": [0, 1, 0]},
{"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "c0", "x": 0, "y": 0}], "entities": [{"type": "circle", "id": "e1", "c": "c0", "r": 8}], "constraints": []},
{"type": "extrude", "id": "F3", "op": "add", "sketch": "F2", "end": "blind", "depth": 6},
{"type": "sphere", "id": "F4", "op": "add", "center": [0, 0, 0], "radius": 5},
{"type": "chamfer", "id": "F5", "chamferType": "angle", "edges": [{"faces": ["F3.C1", "F4.S.e1"], "at": [5, 0, 0]}], "distance": 1, "angle": 50}"#,
        1490.4652682829003,
    );
}

#[test]
fn convex_hemisphere_angle() {
    run(
        r#"{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]},
{"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "r", "x": 5, "y": 0}, {"id": "t", "x": 0, "y": 5}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "o", "p2": "r"}, {"type": "arc", "id": "e2", "c": "o", "p1": "r", "p2": "t"}, {"type": "line", "id": "e3", "p1": "t", "p2": "o"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []},
{"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 360},
{"type": "chamfer", "id": "F4", "chamferType": "angle", "edges": [{"faces": ["F3.S.e1", "F3.S.e2"], "at": [5, 0, 0]}], "distance": 1, "angle": 45}"#,
        248.05368192979512,
    );
}

#[test]
fn convex_hemisphere_two_distances() {
    run(
        r#"{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]},
{"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "r", "x": 5, "y": 0}, {"id": "t", "x": 0, "y": 5}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "o", "p2": "r"}, {"type": "arc", "id": "e2", "c": "o", "p1": "r", "p2": "t"}, {"type": "line", "id": "e3", "p1": "t", "p2": "o"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []},
{"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 360},
{"type": "chamfer", "id": "F4", "chamferType": "distances", "edges": [{"faces": ["F3.S.e1", "F3.S.e2"], "at": [5, 0, 0]}], "distance": 2, "distance2": 1}"#,
        234.3961446790214,
    );
}

#[test]
fn concave_ball_on_post() {
    run(
        r#"{"type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "c0", "x": 0, "y": 0}], "entities": [{"type": "circle", "id": "e1", "c": "c0", "r": 3}], "constraints": []},
{"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 10},
{"type": "sphere", "id": "F3", "op": "add", "center": [0, 0, 10], "radius": 5},
{"type": "chamfer", "id": "F4", "chamferType": "distances", "edges": [{"faces": ["F2.S.e1", "F3.S.e1"], "at": [3, 0, 6]}], "distance": 2, "distance2": 1}"#,
        693.237118930332,
    );
}

#[test]
fn convex_lens_two_distances() {
    run(
        r#"{"type": "sphere", "id": "F1", "op": "newBody", "center": [0, 0, 3], "radius": 5, "body": "A"},
{"type": "sphere", "id": "F2", "op": "newBody", "center": [0, 0, -3], "radius": 5, "body": "B"},
{"type": "combine", "id": "F3", "op": "intersect", "target": {"body": "A"}, "tools": [{"body": "B"}]},
{"type": "chamfer", "id": "F4", "chamferType": "distances", "edges": [{"faces": ["F2.S.e1", "F1.S.e1"], "at": [4, 0, 0]}], "distance": 2, "distance2": 1}"#,
        85.16359511686179,
    );
}

#[test]
fn convex_bored_ball() {
    run(
        r#"{"type": "sphere", "id": "F1", "op": "add", "center": [0, 0, 0], "radius": 5},
{"type": "plane", "id": "F2", "mode": "frame", "origin": [0, 0, -6], "xDir": [1, 0, 0], "yDir": [0, 1, 0]},
{"type": "sketch", "id": "F3", "plane": {"kind": "feature", "id": "F2"}, "points": [{"id": "c0", "x": 0, "y": 0}], "entities": [{"type": "circle", "id": "e1", "c": "c0", "r": 2}], "constraints": []},
{"type": "extrude", "id": "F4", "op": "cut", "sketch": "F3", "end": "blind", "depth": 12, "flip": true},
{"type": "chamfer", "id": "F5", "chamferType": "distances", "edges": [{"faces": ["F4.S.e1", "F1.S.e1"], "at": [2, 0, 4.58257569495584]}], "distance": 2, "distance2": 1}"#,
        390.29889434434466,
    );
}

#[test]
fn convex_sector_angle() {
    run(
        r#"{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]},
{"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "r", "x": 4, "y": 3}, {"id": "t", "x": 0, "y": 5}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "o", "p2": "r"}, {"type": "arc", "id": "e2", "c": "o", "p1": "r", "p2": "t"}, {"type": "line", "id": "e3", "p1": "t", "p2": "o"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []},
{"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 360},
{"type": "chamfer", "id": "F4", "chamferType": "angle", "edges": [{"faces": ["F3.S.e1", "F3.S.e2"], "at": [4, 0, 3]}], "distance": 1, "angle": 45}"#,
        94.27222633261515,
    );
}

#[test]
fn concave_ball_in_cone_seat() {
    run(
        r#"{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]},
{"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": -6}, {"id": "b", "x": 8, "y": -6}, {"id": "r", "x": 8, "y": 5}, {"id": "a", "x": 0, "y": 1}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "o", "p2": "b"}, {"type": "line", "id": "e2", "p1": "b", "p2": "r"}, {"type": "line", "id": "e3", "p1": "r", "p2": "a"}, {"type": "line", "id": "e4", "p1": "a", "p2": "o"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []},
{"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 360},
{"type": "sphere", "id": "F4", "op": "add", "center": [0, 0, 0], "radius": 5},
{"type": "chamfer", "id": "F5", "chamferType": "angle", "edges": [{"faces": ["F3.S.e3", "F4.S.e1"], "at": [4, 0, 3]}], "distance": 1, "angle": 45}"#,
        2049.073935638824,
    );
}

/// A chamfer as long as the whole bore (2 sqrt 21 down the bore, 1 on the ball) takes the bore wall away: the cone runs from the
/// bore's lower rim to the ball. The ball between z = -sqrt 21 and z1, less the frustum from the lower rim (2, -sqrt 21) to the
/// circle (rho1, z1) = (49/25 + 3 sqrt 231 / 50, 49 sqrt 21 / 50 - 3 sqrt 11 / 25).
#[test]
fn chamfer_through_the_whole_bore_builds_the_cone_from_the_far_rim() {
    let features = r#"{"type": "sphere", "id": "F1", "op": "add", "center": [0, 0, 0], "radius": 5},
{"type": "plane", "id": "F2", "mode": "frame", "origin": [0, 0, -6], "xDir": [1, 0, 0], "yDir": [0, 1, 0]},
{"type": "sketch", "id": "F3", "plane": {"kind": "feature", "id": "F2"}, "points": [{"id": "c0", "x": 0, "y": 0}], "entities": [{"type": "circle", "id": "e1", "c": "c0", "r": 2}], "constraints": []},
{"type": "extrude", "id": "F4", "op": "cut", "sketch": "F3", "end": "blind", "depth": 12, "flip": true},
{"type": "chamfer", "id": "F5", "chamferType": "distances", "edges": [{"faces": ["F4.S.e1", "F1.S.e1"], "at": [2, 0, 4.58257569495584]}], "distance": 9.16515138991168, "distance2": 1}"#;
    let pi = std::f64::consts::PI;
    let (rho1, z1) = (49.0 / 25.0 + 3.0 * 231f64.sqrt() / 50.0, 49.0 * 21f64.sqrt() / 50.0 - 3.0 * 11f64.sqrt() / 25.0);
    let h = z1 + 21f64.sqrt();
    let want = pi * (25.0 * h - (z1.powi(3) + 21.0 * 21f64.sqrt()) / 3.0) - pi * h * (4.0 + 2.0 * rho1 + rho1 * rho1) / 3.0;
    run(features, want);
}

/// A distance longer than the bore runs past its far rim: still refused, never a wrong or invalid solid.
#[test]
fn chamfer_longer_than_the_bore_is_still_refused() {
    let features = r#"{"type": "sphere", "id": "F1", "op": "add", "center": [0, 0, 0], "radius": 5},
{"type": "plane", "id": "F2", "mode": "frame", "origin": [0, 0, -6], "xDir": [1, 0, 0], "yDir": [0, 1, 0]},
{"type": "sketch", "id": "F3", "plane": {"kind": "feature", "id": "F2"}, "points": [{"id": "c0", "x": 0, "y": 0}], "entities": [{"type": "circle", "id": "e1", "c": "c0", "r": 2}], "constraints": []},
{"type": "extrude", "id": "F4", "op": "cut", "sketch": "F3", "end": "blind", "depth": 12, "flip": true},
{"type": "chamfer", "id": "F5", "chamferType": "distances", "edges": [{"faces": ["F4.S.e1", "F1.S.e1"], "at": [2, 0, 4.58257569495584]}], "distance": 9.5, "distance2": 1}"#;
    let text = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::parse(&text).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert_eq!(res.errors.len(), 1);
    let msg = format!("{} {}", res.errors[0].error.code, ck_json::to_string(&ck_json::Json::Obj(res.errors[0].error.params.clone())));
    assert!(msg.starts_with("blendOverflow"), "{msg}");
}

/// The errors of a run that must refuse: (code, detail and params as text), and the volume of the body left (the part before
/// the chamfer when the chamfer is refused).
fn refused(features: &str) -> (Vec<String>, f64) {
    let text = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::parse(&text).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs = res.errors.iter().map(|e| format!("{} {}", e.error.code, ck_json::to_string(&ck_json::Json::Obj(e.error.params.clone())))).collect();
    (errs, ex.0.body.as_ref().map_or(0.0, |b| ck_topo::mass::mass_props(b).volume))
}

const HEMISPHERE: &str = r#"{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]},
{"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "r", "x": 5, "y": 0}, {"id": "t", "x": 0, "y": 5}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "o", "p2": "r"}, {"type": "arc", "id": "e2", "c": "o", "p1": "r", "p2": "t"}, {"type": "line", "id": "e3", "p1": "t", "p2": "o"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []},
{"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 360}"#;

const BORED_BALL: &str = r#"{"type": "sphere", "id": "F1", "op": "add", "center": [0, 0, 0], "radius": 5},
{"type": "plane", "id": "F2", "mode": "frame", "origin": [0, 0, -6], "xDir": [1, 0, 0], "yDir": [0, 1, 0]},
{"type": "sketch", "id": "F3", "plane": {"kind": "feature", "id": "F2"}, "points": [{"id": "c0", "x": 0, "y": 0}], "entities": [{"type": "circle", "id": "e1", "c": "c0", "r": 2}], "constraints": []},
{"type": "extrude", "id": "F4", "op": "cut", "sketch": "F3", "end": "blind", "depth": 12, "flip": true}"#;

/// Ball of radius 5 with a bore of radius 2 through it: 4/3 pi h^3 with h = sqrt(21) the bore's half length.
fn bored_ball_volume() -> f64 {
    4.0 / 3.0 * std::f64::consts::PI * 21f64.powf(1.5)
}

/// A bore-side distance of 3.5 on a bore of radius 2: the tool's outward reach from the bore (toward the axis) is longer than
/// the bore's radius. It must stop short of the axis instead of sweeping round the far side of the bore. Volume: the ball
/// with its bore (4/3 pi 21^1.5) less the Pappus volume of the section between the bore line from (2, sqrt 21 - 3.5) up to
/// the rim (2, sqrt 21), the ball's arc down to the chord-1 point (angle 2 asin(1/10) below the rim) and the chamfer chord
/// back: 2 pi times the section's first moment about the axis (Green: the contour integral of x^2/2 dy), 380.8870399354484.
#[test]
fn convex_bored_ball_reach_stops_short_of_the_axis() {
    run(
        &format!(r#"{BORED_BALL}, {{"type": "chamfer", "id": "F5", "chamferType": "distances", "edges": [{{"faces": ["F4.S.e1", "F1.S.e1"], "at": [2, 0, 4.58257569495584]}}], "distance": 3.5, "distance2": 1}}"#),
        380.8870399354484,
    );
}

/// A bore-side distance of 10 on a bore 2 sqrt(21) = 9.165 long runs past the bore's far rim, off the body: refused as too
/// wide, and the part keeps the body before the chamfer.
#[test]
fn chamfer_past_the_far_end_of_the_bore_is_refused() {
    let (errs, v) = refused(&format!(r#"{BORED_BALL}, {{"type": "chamfer", "id": "F5", "chamferType": "distances", "edges": [{{"faces": ["F4.S.e1", "F1.S.e1"], "at": [2, 0, 4.58257569495584]}}], "distance": 10, "distance2": 1}}"#));
    assert_eq!(errs.len(), 1, "{errs:?}");
    assert!(errs[0].starts_with("blendOverflow"), "{errs:?}");
    assert!(errs[0].contains("past the end of"), "{errs:?}");
    assert!((v - bored_ball_volume()).abs() < 1e-6 * v, "volume {v}");
}

/// Lens of two balls of radius 5 centred 3 above and below the rim plane: the cap's chord from the rim (4, 0) to its apex
/// (0, 2) is sqrt(20) = 4.47, so a chord of 5 on it ends past the apex, on the other side of the axis: refused.
#[test]
fn chamfer_past_the_apex_of_a_cap_is_refused() {
    let (errs, _) = refused(
        r#"{"type": "sphere", "id": "F1", "op": "newBody", "center": [0, 0, 3], "radius": 5, "body": "A"},
{"type": "sphere", "id": "F2", "op": "newBody", "center": [0, 0, -3], "radius": 5, "body": "B"},
{"type": "combine", "id": "F3", "op": "intersect", "target": {"body": "A"}, "tools": [{"body": "B"}]},
{"type": "chamfer", "id": "F4", "chamferType": "distances", "edges": [{"faces": ["F2.S.e1", "F1.S.e1"], "at": [4, 0, 0]}], "distance": 5, "distance2": 1}"#,
    );
    assert_eq!(errs.len(), 1, "{errs:?}");
    assert!(errs[0].starts_with("blendOverflow"), "{errs:?}");
    assert!(errs[0].contains("axis"), "{errs:?}");
}

/// An angle is measured from the straight face: with the ball named first (the first face of the pick), the chamfer is
/// refused as not supported, with a hint to name the flat face.
#[test]
fn angle_measured_from_the_ball_is_refused() {
    let (errs, v) = refused(&format!(r#"{HEMISPHERE}, {{"type": "chamfer", "id": "F4", "chamferType": "angle", "edges": [{{"faces": ["F3.S.e2", "F3.S.e1"], "at": [5, 0, 0]}}], "distance": 1, "angle": 45}}"#));
    assert_eq!(errs.len(), 1, "{errs:?}");
    assert!(errs[0].starts_with("blendUnsupported"), "{errs:?}");
    assert!(errs[0].contains("angle measured from a ball"), "{errs:?}");
    assert!((v - 2.0 / 3.0 * std::f64::consts::PI * 125.0).abs() < 1e-6 * v, "volume {v}");
}

/// The same pick with the flat face named by `face`: the distance and the angle go on the disc, as in
/// `convex_hemisphere_angle` (the swap of the first face reaches the ball chamfer's contacts).
#[test]
fn named_flat_face_takes_the_angle() {
    run(
        &format!(r#"{HEMISPHERE}, {{"type": "chamfer", "id": "F4", "chamferType": "angle", "face": "F3.S.e1", "edges": [{{"faces": ["F3.S.e2", "F3.S.e1"], "at": [5, 0, 0]}}], "distance": 1, "angle": 45}}"#),
        248.05368192979512,
    );
}

/// A 30 degree chamfer on the hemisphere's rim, distance 1 on the disc: the line leaves the disc at S = (4, 0) at 30 degrees
/// and meets the ball at S + t (cos 30, sin 30), t = sqrt(16 cos^2 30 + 9) - 4 cos 30. Volume: the hemisphere (250 pi / 3)
/// less 2 pi times the first moment of the section S, rim (5, 0), arc to the hit, chord back (Green). A 60 degree reading
/// would give 240.2656596023911, so this pins which side the angle is measured on.
#[test]
fn convex_hemisphere_angle_30() {
    run(
        &format!(r#"{HEMISPHERE}, {{"type": "chamfer", "id": "F4", "chamferType": "angle", "edges": [{{"faces": ["F3.S.e1", "F3.S.e2"], "at": [5, 0, 0]}}], "distance": 1, "angle": 30}}"#),
        253.5270524105477,
    );
}

/// Naming: the chamfer of the hemisphere's rim (a seam-split circle picked by one point) is one cone face named F4.B0.
#[test]
fn ball_chamfer_is_one_named_cone_face() {
    let text = format!(
        r#"{{"format":"ck-part","version":1,"features":[{HEMISPHERE}, {{"type": "chamfer", "id": "F4", "chamferType": "distances", "edges": [{{"faces": ["F3.S.e1", "F3.S.e2"], "at": [5, 0, 0]}}], "distance": 2, "distance2": 1}}]}}"#
    );
    let part = Part::parse(&text).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(res.errors.is_empty());
    let b = ex.0.body.as_ref().unwrap();
    let blend: Vec<_> = b.face_ids().filter(|&f| b.face(f).name.feature == "F4").collect();
    assert_eq!(blend.len(), 1, "{:?}", blend.iter().map(|&f| b.face_id_str(f)).collect::<Vec<_>>());
    assert_eq!(b.face_id_str(blend[0]), "F4.B0");
    assert_eq!(b.face(blend[0]).surface.kind(), "cone");
}

/// A ball of radius 5 standing in a plate only 0.05 thick (a disc of radius 8, z -0.05..0), concave chamfer 2 on the plate
/// and a chord of 2 on the ball. The fill's reach into the material behind the plate (5% of the shorter leg, 0.1) is longer
/// than the plate is thick: it must stay inside the plate instead of leaving a bump on its underside. Volume: the plate
/// (64 pi t) and the ball (500 pi / 3) less their overlap (the slab of the ball, pi (25 t - t^3 / 3)), plus 2 pi times the
/// first moment of the fill's section: the plate line from (7, 0) to the edge (5, 0), the ball's arc up to the chord-2 point
/// (angle 2 asin(1/5)) and the chamfer chord back (Green), 593.7498996941731.
#[test]
fn concave_ball_on_thin_plate_stays_inside_the_plate() {
    run(
        r#"{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, -0.05], "xDir": [1, 0, 0], "yDir": [0, 1, 0]},
{"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "c0", "x": 0, "y": 0}], "entities": [{"type": "circle", "id": "e1", "c": "c0", "r": 8}], "constraints": []},
{"type": "extrude", "id": "F3", "op": "add", "sketch": "F2", "end": "blind", "depth": 0.05},
{"type": "sphere", "id": "F4", "op": "add", "center": [0, 0, 0], "radius": 5},
{"type": "chamfer", "id": "F5", "chamferType": "distances", "edges": [{"faces": ["F3.C1", "F4.S.e1"], "at": [5, 0, 0]}], "distance": 2, "distance2": 2}"#,
        593.7498996941731,
    );
}

/// A partial revolve (270 degrees) has the same meridian section and radial planar end faces, so the part volume and the
/// chamfer's removed volume are both 270/360 of the full turn's: the exact answer is 0.75 times the full-turn value above.
#[test]
fn partial_revolve_hemisphere_chamfer_is_three_quarters_of_the_full_turn() {
    run(
        r#"{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]},
{"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "r", "x": 5, "y": 0}, {"id": "t", "x": 0, "y": 5}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "o", "p2": "r"}, {"type": "arc", "id": "e2", "c": "o", "p1": "r", "p2": "t"}, {"type": "line", "id": "e3", "p1": "t", "p2": "o"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []},
{"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 270},
{"type": "chamfer", "id": "F4", "chamferType": "angle", "edges": [{"faces": ["F3.S.e1", "F3.S.e2"], "at": [5, 0, 0]}], "distance": 1, "angle": 45}"#,
        0.75 * 248.05368192979512,
    );
}

/// The bored ball of `convex_bored_ball` made as a 270 degree revolve of its section (the bore line x = 2 and the ball's arc
/// between the bore's rims): the radial end planes cut the part and the chamfer alike, so the answer is 0.75 times the full
/// turn's (a cylinder face and a ball face, both partial).
#[test]
fn partial_revolve_bored_ball_chamfer_is_three_quarters_of_the_full_turn() {
    run(
        r#"{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]},
{"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "b", "x": 2, "y": -4.58257569495584}, {"id": "t", "x": 2, "y": 4.58257569495584}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "t", "p2": "b"}, {"type": "arc", "id": "e2", "c": "o", "p1": "b", "p2": "t"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []},
{"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 270},
{"type": "chamfer", "id": "F4", "chamferType": "distances", "edges": [{"faces": ["F3.S.e1", "F3.S.e2"], "at": [2, 0, 4.58257569495584]}], "distance": 2, "distance2": 1}"#,
        0.75 * 390.29889434434466,
    );
}

const HEMISPHERE_270: &str = r#"{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]},
{"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "r", "x": 5, "y": 0}, {"id": "t", "x": 0, "y": 5}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "o", "p2": "r"}, {"type": "arc", "id": "e2", "c": "o", "p1": "r", "p2": "t"}, {"type": "line", "id": "e3", "p1": "t", "p2": "o"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []},
{"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 270}"#;

/// The 270 degree hemisphere less the chamfer with distance `d1` on the disc and chord `d2` on the ball: 0.75 of the
/// hemisphere less 3 pi / 2 times the first moment about the axis of the section disc point A = (5 - d1, 0), rim (5, 0), arc
/// up to B at 2 asin(d2 / 10), chord back to A (Green: the contour integral of x^2/2 dy; the line A-rim adds nothing).
fn hemisphere_270_less_chamfer(d1: f64, d2: f64) -> f64 {
    let r = 5.0f64;
    let phi = 2.0 * (d2 / (2.0 * r)).asin();
    let (xa, xb, yb) = (r - d1, r * phi.cos(), r * phi.sin());
    let arc = r.powi(3) / 2.0 * (phi.sin() - phi.sin().powi(3) / 3.0);
    let chord = -yb / 6.0 * (xa * xa + xa * xb + xb * xb);
    0.75 * 2.0 / 3.0 * std::f64::consts::PI * r.powi(3) - 1.5 * std::f64::consts::PI * (arc + chord)
}

/// Two distances on the 270 degree hemisphere: 0.75 of `convex_hemisphere_two_distances`, and the same as the closed form.
#[test]
fn partial_revolve_hemisphere_two_distances() {
    let want = hemisphere_270_less_chamfer(2.0, 1.0);
    assert!((want - 0.75 * 234.3961446790214).abs() < 1e-9 * want, "closed form {want}");
    run(
        &format!(r#"{HEMISPHERE_270}, {{"type": "chamfer", "id": "F4", "chamferType": "distances", "edges": [{{"faces": ["F3.S.e1", "F3.S.e2"], "at": [5, 0, 0]}}], "distance": 2, "distance2": 1}}"#),
        want,
    );
}

/// Contacts that reach the corner where the end planes meet the axis (a disc distance of the whole radius, a ball chord to
/// the pole) or come next to it: each is either the exact closed form with a valid body, or refused as an overflow with the
/// part left as it was. Never a different body.
#[test]
fn partial_revolve_contact_at_the_end_faces_is_exact_or_refused() {
    let before = 0.75 * 2.0 / 3.0 * std::f64::consts::PI * 125.0;
    let mut refusals = 0;
    for (d1, d2) in [(5.0, 1.0), (4.999, 1.0), (1.0, 50f64.sqrt()), (1.0, 7.0), (4.9, 7.0)] {
        let text = format!(
            r#"{{"format":"ck-part","version":1,"features":[{HEMISPHERE_270}, {{"type": "chamfer", "id": "F4", "chamferType": "distances", "edges": [{{"faces": ["F3.S.e1", "F3.S.e2"], "at": [5, 0, 0]}}], "distance": {d1}, "distance2": {d2}}}]}}"#
        );
        let part = Part::parse(&text).unwrap();
        let mut ex = Exec(Brep::new());
        let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
        let b = ex.0.body.as_ref().unwrap();
        let v = ck_topo::mass::mass_props(b).volume;
        if res.errors.is_empty() {
            let want = hemisphere_270_less_chamfer(d1, d2);
            assert!((v - want).abs() < 1e-6 * want, "({d1}, {d2}): volume {v} vs {want}");
            assert_eq!(ck_topo::check::check(b, 1e-6).len(), 0, "({d1}, {d2})");
            eprintln!("({d1}, {d2}): exact, volume {v}");
        } else {
            refusals += 1;
            let msg = format!("{} {}", res.errors[0].error.code, ck_json::to_string(&ck_json::Json::Obj(res.errors[0].error.params.clone())));
            eprintln!("({d1}, {d2}): refused, {msg}");
            assert!(msg.starts_with("blendOverflow"), "({d1}, {d2}): {msg}");
            assert!((v - before).abs() < 1e-6 * before, "({d1}, {d2}): refused but the part changed, volume {v}");
        }
    }
    // a disc distance of the whole radius ends on the axis: at least that one is refused
    assert!(refusals >= 1);
}
