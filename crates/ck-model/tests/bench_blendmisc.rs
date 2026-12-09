//! benchmark corpus cases outside sweeps and offsets that the kernel builds exactly: thickened trays, flanges and plates with
//! holes, a plate rounded all over, a round that swallows a narrow flat, two crossing tubes rounded where they meet,
//! rounded pucks and frustums shelled past their rounds, and blocks drafted until their sides close (`closing: true`, which
//! the drafts here add: past closing is opt-in). Volume and area are
//! the closed forms of the case documents (1e-6 relative); every body is valid, one lump, and meshes closed.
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
    let issues = ck_check::validate(b, ck_model::features::TOL);
    assert!(issues.is_empty(), "{:?}", issues.iter().map(|i| format!("{} {}", i.code, i.entity)).collect::<Vec<_>>());
    assert_eq!(b.lump_ids().count(), 1);
    let m = ck_tess::mesh::tessellate(b).mesh;
    let open = ck_check::tessellation::check_mesh_why(b, &m.positions, &m.tri_face, &m.failed, &m.failed_why);
    assert!(open.is_empty(), "{:?}", open.iter().map(|i| i.detail.clone()).collect::<Vec<_>>());
    let mp = ck_topo::mass::mass_props(b);
    assert!((mp.volume - vol).abs() < 1e-6 * vol, "volume {} want {vol}", mp.volume);
    assert!((mp.area - area).abs() < 1e-6 * area, "area {} want {area}", mp.area);
}

/// thicken/plate-with-holes: A square sheet with two holes, thickened to both sides
#[test]
fn thicken_plate_with_holes() {
    check(r#"[{"type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "a", "x": -10, "y": -10}, {"id": "b", "x": 10, "y": -10}, {"id": "c", "x": 10, "y": 10}, {"id": "d", "x": -10, "y": 10}, {"id": "h1", "x": -5, "y": 0}, {"id": "h2", "x": 5, "y": 0}], "entities": [{"type": "line", "id": "e1", "p1": "a", "p2": "b"}, {"type": "line", "id": "e2", "p1": "b", "p2": "c"}, {"type": "line", "id": "e3", "p1": "c", "p2": "d"}, {"type": "line", "id": "e4", "p1": "d", "p2": "a"}, {"type": "circle", "id": "e5", "c": "h1", "r": 3}, {"type": "circle", "id": "e6", "c": "h2", "r": 3}], "constraints": []}, {"type": "surfacePlanar", "id": "F2", "sketch": "F1"}, {"type": "thicken", "id": "F3", "surface": "F2", "thickness": 2, "side": "both"}]"#, 686.9026644707675, 922.3008881569225);
}

/// thicken/open-box-inward: An open box's sheet thickened inward
#[test]
fn thicken_open_box_inward() {
    check(r#"[{"type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "p0", "x": 0, "y": 0}, {"id": "p1", "x": 10, "y": 0}, {"id": "p2", "x": 10, "y": 10}, {"id": "p3", "x": 0, "y": 10}], "entities": [{"type": "line", "id": "e1", "p1": "p0", "p2": "p1"}, {"type": "line", "id": "e2", "p1": "p1", "p2": "p2"}, {"type": "line", "id": "e3", "p1": "p2", "p2": "p3"}, {"type": "line", "id": "e4", "p1": "p3", "p2": "p0"}], "constraints": []}, {"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 10}, {"type": "deleteFace", "id": "F3", "faces": ["F2.C1"], "mode": "delete"}, {"type": "thicken", "id": "F4", "surface": "F3", "thickness": 1, "side": "back"}]"#, 424.0, 888.0);
}

/// thicken/open-box-outward-sharp: An open box's sheet thickened outward, its edges kept sharp
#[test]
fn thicken_open_box_outward_sharp() {
    check(r#"[{"type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "p0", "x": 0, "y": 0}, {"id": "p1", "x": 10, "y": 0}, {"id": "p2", "x": 10, "y": 10}, {"id": "p3", "x": 0, "y": 10}], "entities": [{"type": "line", "id": "e1", "p1": "p0", "p2": "p1"}, {"type": "line", "id": "e2", "p1": "p1", "p2": "p2"}, {"type": "line", "id": "e3", "p1": "p2", "p2": "p3"}, {"type": "line", "id": "e4", "p1": "p3", "p2": "p0"}], "constraints": []}, {"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 10}, {"type": "deleteFace", "id": "F3", "faces": ["F2.C1"], "mode": "delete"}, {"type": "thicken", "id": "F4", "surface": "F3", "thickness": 1, "side": "front"}]"#, 584.0, 1216.0);
}

/// fillet/plate-full-round: A plate with every edge rounded to half its thickness
#[test]
fn fillet_plate_full_round() {
    check(r#"[{"type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "p0", "x": 0, "y": 0}, {"id": "p1", "x": 40, "y": 0}, {"id": "p2", "x": 40, "y": 30}, {"id": "p3", "x": 0, "y": 30}], "entities": [{"type": "line", "id": "e1", "p1": "p0", "p2": "p1"}, {"type": "line", "id": "e2", "p1": "p1", "p2": "p2"}, {"type": "line", "id": "e3", "p1": "p2", "p2": "p3"}, {"type": "line", "id": "e4", "p1": "p3", "p2": "p0"}], "constraints": []}, {"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 6}, {"type": "fillet", "id": "F3", "radius": 3, "edges": [{"faces": ["F2.C0", "F2.S.e1"], "at": [20, 0, 0]}, {"faces": ["F2.C0", "F2.S.e2"], "at": [40, 15, 0]}, {"faces": ["F2.C0", "F2.S.e3"], "at": [20, 30, 0]}, {"faces": ["F2.C0", "F2.S.e4"], "at": [0, 15, 0]}, {"faces": ["F2.C1", "F2.S.e1"], "at": [20, 0, 6]}, {"faces": ["F2.C1", "F2.S.e2"], "at": [40, 15, 6]}, {"faces": ["F2.C1", "F2.S.e3"], "at": [20, 30, 6]}, {"faces": ["F2.C1", "F2.S.e4"], "at": [0, 15, 6]}, {"faces": ["F2.S.e1", "F2.S.e4"], "at": [0, 0, 3]}, {"faces": ["F2.S.e1", "F2.S.e2"], "at": [40, 0, 3]}, {"faces": ["F2.S.e3", "F2.S.e2"], "at": [40, 30, 3]}, {"faces": ["F2.S.e3", "F2.S.e4"], "at": [0, 30, 3]}]}]"#, 6649.008700703104, 2838.3715789784806);
}

/// fillet/round-swallowing-a-tiny-face: A broken edge rounded over
#[test]
fn fillet_round_swallowing_a_tiny_face() {
    check(r#"[{"type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "p0", "x": 0, "y": 0}, {"id": "p1", "x": 10, "y": 0}, {"id": "p2", "x": 10, "y": 9.9999}, {"id": "p3", "x": 9.9999, "y": 10}, {"id": "p4", "x": 0, "y": 10}], "entities": [{"type": "line", "id": "e1", "p1": "p0", "p2": "p1"}, {"type": "line", "id": "e2", "p1": "p1", "p2": "p2"}, {"type": "line", "id": "e3", "p1": "p2", "p2": "p3"}, {"type": "line", "id": "e4", "p1": "p3", "p2": "p4"}, {"type": "line", "id": "e5", "p1": "p4", "p2": "p0"}], "constraints": []}, {"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 5}, {"type": "fillet", "id": "F3", "radius": 1, "edges": [{"faces": ["F2.S.e2", "F2.S.e3"], "at": [10, 9.9999, 2.5]}, {"faces": ["F2.S.e3", "F2.S.e4"], "at": [9.9999, 10, 2.5]}]}]"#, 498.9269908169872, 397.42477796076935);
}

/// fillet/tee-of-two-cylinders: A tee of two cylinders with its junction rounded
#[test]
fn fillet_tee_of_two_cylinders() {
    check(r#"[{"type": "plane", "id": "F1", "mode": "frame", "origin": [-20, 0, 0], "xDir": [0, 1, 0], "yDir": [0, 0, 1]}, {"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "c0", "x": 0, "y": 0}], "entities": [{"type": "circle", "id": "e1", "c": "c0", "r": 6}], "constraints": []}, {"type": "extrude", "id": "F3", "op": "add", "sketch": "F2", "end": "blind", "depth": 40}, {"type": "sketch", "id": "F4", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "c0", "x": 0, "y": 0}], "entities": [{"type": "circle", "id": "e1", "c": "c0", "r": 3}], "constraints": []}, {"type": "extrude", "id": "F5", "op": "add", "sketch": "F4", "end": "blind", "depth": 15}, {"type": "fillet", "id": "F6", "radius": 1, "edges": [{"faces": ["F3.S.e1", "F5.S.e1"], "at": [3, 0, 6]}]}]"#, 4786.206212384999, 1906.16972839);
}

/// shell/rounded-puck-hollowed-past-its-rounds: A rounded puck hollowed with walls thicker than its rounds
#[test]
fn shell_rounded_puck_hollowed_past_its_rounds() {
    check(r#"[{"type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "c0", "x": 0, "y": 0}], "entities": [{"type": "circle", "id": "e1", "c": "c0", "r": 6}], "constraints": []}, {"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 10}, {"type": "fillet", "id": "F3", "radius": 2, "edges": [{"faces": ["F2.C0", "F2.S.e1"], "at": [6, 0, 0]}, {"faces": ["F2.C1", "F2.S.e1"], "at": [6, 0, 10]}]}, {"type": "shell", "id": "F4", "faces": [], "thickness": 3}]"#, 957.9725995316304, 666.8516802989762);
}

/// shell/puck-bottom-rounded-shelled-open-past-its-round: A puck with its bottom rim rounded, shelled open at its top past the round's radius
#[test]
fn shell_puck_bottom_rounded_shelled_open_past_its_round() {
    check(r#"[{"type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "c0", "x": 0, "y": 0}], "entities": [{"type": "circle", "id": "e1", "c": "c0", "r": 6}], "constraints": []}, {"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 10}, {"type": "fillet", "id": "F3", "radius": 2, "edges": [{"faces": ["F2.C0", "F2.S.e1"], "at": [6, 0, 0]}]}, {"type": "shell", "id": "F4", "faces": ["F2.C1"], "thickness": 3}]"#, 903.1013080004374, 700.9921806194939);
}

/// shell/rounded-frustum-hollowed-past-its-rounds: A rounded cone frustum hollowed with walls thicker than its rounds
#[test]
fn shell_rounded_frustum_hollowed_past_its_rounds() {
    check(r#"[{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]}, {"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "b", "x": 6, "y": 0}, {"id": "s", "x": 3, "y": 6}, {"id": "t", "x": 0, "y": 6}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "o", "p2": "b"}, {"type": "line", "id": "e2", "p1": "b", "p2": "s"}, {"type": "line", "id": "e3", "p1": "s", "p2": "t"}, {"type": "line", "id": "e4", "p1": "t", "p2": "o"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []}, {"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 360}, {"type": "fillet", "id": "F4", "radius": 1.5, "edges": [{"faces": ["F3.S.e1", "F3.S.e2"], "at": [6, 0, 0]}, {"faces": ["F3.S.e3", "F3.S.e2"], "at": [3, 0, 6]}]}, {"type": "shell", "id": "F5", "faces": [], "thickness": 2}]"#, 316.73927263788545, 325.36680328498096);
}

/// shell/frustum-bottom-rounded-shelled-open-past-its-round: A cone frustum with its bottom rim rounded, shelled open at its top past the round's radius
#[test]
fn shell_frustum_bottom_rounded_shelled_open_past_its_round() {
    check(r#"[{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]}, {"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "o", "x": 0, "y": 0}, {"id": "b", "x": 6, "y": 0}, {"id": "s", "x": 3, "y": 6}, {"id": "t", "x": 0, "y": 6}, {"id": "a0", "x": 0, "y": 0}, {"id": "a1", "x": 0, "y": 1}], "entities": [{"type": "line", "id": "e1", "p1": "o", "p2": "b"}, {"type": "line", "id": "e2", "p1": "b", "p2": "s"}, {"type": "line", "id": "e3", "p1": "s", "p2": "t"}, {"type": "line", "id": "e4", "p1": "t", "p2": "o"}, {"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}], "constraints": []}, {"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 360}, {"type": "fillet", "id": "F4", "radius": 1.5, "edges": [{"faces": ["F3.S.e1", "F3.S.e2"], "at": [6, 0, 0]}]}, {"type": "shell", "id": "F5", "faces": ["F3.S.e3"], "thickness": 2}]"#, 308.8134135853315, 335.5274500834852);
}

/// draft/l-block-sides-drafted-until-its-arms-close: An L-block with its sides drafted until they close over its arms
#[test]
fn draft_l_block_sides_drafted_until_its_arms_close() {
    check(r#"[{"type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "p0", "x": 0, "y": 0}, {"id": "p1", "x": 20, "y": 0}, {"id": "p2", "x": 20, "y": 5}, {"id": "p3", "x": 5, "y": 5}, {"id": "p4", "x": 5, "y": 15}, {"id": "p5", "x": 0, "y": 15}], "entities": [{"type": "line", "id": "e1", "p1": "p0", "p2": "p1"}, {"type": "line", "id": "e2", "p1": "p1", "p2": "p2"}, {"type": "line", "id": "e3", "p1": "p2", "p2": "p3"}, {"type": "line", "id": "e4", "p1": "p3", "p2": "p4"}, {"type": "line", "id": "e5", "p1": "p4", "p2": "p5"}, {"type": "line", "id": "e6", "p1": "p5", "p2": "p0"}], "constraints": []}, {"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 8}, {"type": "draft", "id": "F3", "neutral": {"kind": "std", "id": "front"}, "faces": ["F2.S.e1", "F2.S.e2", "F2.S.e3", "F2.S.e4", "F2.S.e5", "F2.S.e6"], "angle": 30, "closing": true}]"#, 306.7173305069887, 450.0);
}

/// draft/t-block-sides-drafted-until-its-bar-and-stem-close: A T-block with its sides drafted until they close over its bar and its stem
#[test]
fn draft_t_block_sides_drafted_until_its_bar_and_stem_close() {
    check(r#"[{"type": "sketch", "id": "F1", "plane": {"kind": "std", "id": "front"}, "points": [{"id": "p0", "x": 0, "y": 0}, {"id": "p1", "x": 20, "y": 0}, {"id": "p2", "x": 20, "y": 4}, {"id": "p3", "x": 13, "y": 4}, {"id": "p4", "x": 13, "y": 16}, {"id": "p5", "x": 7, "y": 16}, {"id": "p6", "x": 7, "y": 4}, {"id": "p7", "x": 0, "y": 4}], "entities": [{"type": "line", "id": "e1", "p1": "p0", "p2": "p1"}, {"type": "line", "id": "e2", "p1": "p1", "p2": "p2"}, {"type": "line", "id": "e3", "p1": "p2", "p2": "p3"}, {"type": "line", "id": "e4", "p1": "p3", "p2": "p4"}, {"type": "line", "id": "e5", "p1": "p4", "p2": "p5"}, {"type": "line", "id": "e6", "p1": "p5", "p2": "p6"}, {"type": "line", "id": "e7", "p1": "p6", "p2": "p7"}, {"type": "line", "id": "e8", "p1": "p7", "p2": "p0"}], "constraints": []}, {"type": "extrude", "id": "F2", "op": "add", "sketch": "F1", "end": "blind", "depth": 8}, {"type": "draft", "id": "F3", "neutral": {"kind": "std", "id": "front"}, "faces": ["F2.S.e1", "F2.S.e2", "F2.S.e3", "F2.S.e4", "F2.S.e5", "F2.S.e6", "F2.S.e7", "F2.S.e8"], "angle": 45, "closing": true}]"#, 182.0, 366.9604614807104);
}

/// thicken/bent-flange: a floor, a quarter-cylinder bend and a wall thickened 1 outside the bend. The floor's own normal
/// (the sweep direction crossed with the profile's) points down, out of the bend, so the outside is `front` here (the
/// bench document's part file says `back`). The bend's arc ends move out to radius R + 1 and the miters at the bend
/// follow its radius at each end.
#[test]
fn thicken_bent_flange_outside() {
    check(r#"[{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]}, {"type": "sketch", "id": "F2", "plane": {"kind": "feature", "id": "F1"}, "points": [{"id": "a", "x": -10, "y": 0}, {"id": "o", "x": 0, "y": 0}, {"id": "c", "x": 0, "y": 2}, {"id": "q", "x": 2, "y": 2}, {"id": "b", "x": 2, "y": 12}], "entities": [{"type": "line", "id": "e1", "p1": "a", "p2": "o"}, {"type": "arc", "id": "e2", "c": "c", "p1": "o", "p2": "q"}, {"type": "line", "id": "e3", "p1": "q", "p2": "b"}], "constraints": []}, {"type": "surfaceExtrude", "id": "F3", "sketch": "F2", "end": "blind", "depth": 8, "flip": true}, {"type": "thicken", "id": "F4", "surface": "F3", "thickness": 1, "side": "front"}]"#, 191.41592653589794, 446.68583470577033);
}
