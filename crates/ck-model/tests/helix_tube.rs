//! Tubes along a helix: a round wire (`coil`), a `pipe` along a helix and a `sweep` of a sketch along a helix, each
//! against its closed form. The helix carries the section by its screw motion (fixed in the helix's own frame):
//! * a section square to the helix (coil, pipe): every cut square to the wire is the circle, volume (Pappus)
//!   pi r^2 * helix length, helix length = turns * sqrt((2 pi R)^2 + pitch^2);
//! * a section drawn in an axial plane (a sweep of a sketch on a plane through the axis): every axial cut is the
//!   profile, volume (Pappus for a screw) = area * 2 pi R_centroid * turns.
//! These used to differ by about 0.8 percent at pitch 4, radius 5: the coil and pipe kept the circle in the axial plane.
mod solids_common;
use solids_common::*;
use std::f64::consts::PI;

fn helix_len(r: f64, pitch: f64, turns: f64) -> f64 {
    turns * ((2.0 * PI * r).powi(2) + pitch * pitch).sqrt()
}

fn coil(extra: &str) -> String {
    format!(r#"{{"type":"coil","id":"F1","op":"add",{extra}}}"#)
}

#[test]
fn a_coil_is_a_round_wire_of_the_helix_length() {
    let want = PI * helix_len(5.0, 4.0, 6.0);
    assert!((want - 596.96).abs() < 0.01, "{want}");
    let r = run(&coil(r#""radius":5,"wireRadius":1,"pitch":4,"revolutions":6"#));
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    assert!(r.valid.is_empty(), "{:?}", r.valid);
    assert!(near(r.vol, want, 5e-5), "{} vs {want}", r.vol);
    // left hand, an axis along x: the same volume
    let l = run(&coil(r#""center":[3,4,5],"axis":"x","radius":5,"wireRadius":1,"pitch":4,"revolutions":6,"leftHand":true"#));
    assert!(l.errors.is_empty() && l.valid.is_empty(), "{:?} {:?}", l.errors, l.valid);
    assert!(near(l.vol, want, 5e-5), "{} vs {want}", l.vol);
    // a steep coil (lead angle ~32 deg): the gap to the axial-section construction is 18 percent here
    let want = PI * 0.25 * helix_len(2.0, 8.0, 3.0);
    let s = run(&coil(r#""radius":2,"wireRadius":0.5,"pitch":8,"revolutions":3"#));
    assert!(s.errors.is_empty() && s.valid.is_empty(), "{:?} {:?}", s.errors, s.valid);
    assert!(near(s.vol, want, 5e-5), "{} vs {want}", s.vol);
}

#[test]
fn a_coil_whose_tilted_wire_is_taller_than_the_pitch_is_refused() {
    // radius 2, wire 0.9: the wire is 1.8 across, but square to a helix of pitch p it takes 1.8 / cos(lead) on the
    // axis (cos(lead) = 2 pi R / sqrt((2 pi R)^2 + p^2)): ~1.8186 at p = 1.81, so 1.81 overlaps, 1.85 does not
    let r = run(&coil(r#""radius":2,"wireRadius":0.9,"pitch":1.81,"revolutions":3"#));
    assert_eq!(r.codes, ["invalidValue"], "{:?}", r.errors);
    let r = run(&coil(r#""radius":2,"wireRadius":0.9,"pitch":1.85,"revolutions":3"#));
    assert!(r.errors.is_empty() && r.valid.is_empty(), "{:?} {:?}", r.errors, r.valid);
    let want = PI * 0.81 * helix_len(2.0, 1.85, 3.0);
    assert!(near(r.vol, want, 5e-5), "{} vs {want}", r.vol);
}

fn circle(id: &str, plane: &str, x: f64, r: f64) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{{"id":"p1","x":{x},"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"p1","r":{r}}}],"constraints":[]}}"#)
}

const TOP: &str = r#"{"kind":"std","id":"top"}"#;
const FRONT: &str = r#"{"kind":"std","id":"front"}"#;

fn helix5() -> String {
    format!(r#"{},{{"type":"helix","id":"X","sketch":"H","definedBy":"pitchRevs","pitch":4,"revolutions":6,"startAngle":0,"leftHand":false}}"#, circle("H", TOP, 0.0, 5.0))
}

#[test]
fn a_pipe_along_a_helix_is_square_to_it() {
    let len = helix_len(5.0, 4.0, 6.0);
    let r = run(&format!(r#"{},{{"type":"pipe","id":"P","op":"add","path":{{"kind":"curve","id":"X"}},"radius":1}}"#, helix5()));
    assert!(r.errors.is_empty() && r.valid.is_empty(), "{:?} {:?}", r.errors, r.valid);
    assert!(near(r.vol, PI * len, 5e-5), "{} vs {}", r.vol, PI * len);
    let r = run(&format!(r#"{},{{"type":"pipe","id":"P","op":"add","path":{{"kind":"curve","id":"X"}},"radius":1,"wall":0.3}}"#, helix5()));
    assert!(r.errors.is_empty() && r.valid.is_empty(), "{:?} {:?}", r.errors, r.valid);
    let want = PI * (1.0 - 0.49) * len;
    assert!(near(r.vol, want, 5e-5), "{} vs {want}", r.vol);
}

#[test]
fn a_sketch_in_an_axial_plane_sweeps_the_axial_section_exactly() {
    // the front plane holds the axis (z) and the helix start (5, 0, 0): area pi * 2 pi * 5 * 6 = 2 pi^2 * 30
    let want = 2.0 * PI * PI * 5.0 * 6.0;
    assert!((want - 592.18).abs() < 0.01, "{want}");
    let r = run(&format!(r#"{},{},{{"type":"sweep","id":"W","op":"add","sketch":"S","path":{{"kind":"curve","id":"X"}}}}"#, helix5(), circle("S", FRONT, 5.0, 1.0)));
    assert!(r.errors.is_empty() && r.valid.is_empty(), "{:?} {:?}", r.errors, r.valid);
    assert!(near(r.vol, want, 5e-5), "{} vs {want}", r.vol);
    // a profile taller than the pitch on the axis: refused, not built with overlapping turns
    let r = run(&format!(r#"{},{},{{"type":"sweep","id":"W","op":"add","sketch":"S","path":{{"kind":"curve","id":"X"}}}}"#, helix5(), circle("S", FRONT, 5.0, 2.05)));
    assert_eq!(r.codes, ["sweepPathInvalid"], "{:?}", r.errors);
    // a profile on the top plane (square to the axis) is neither axial nor square to the helix
    let r = run(&format!(r#"{},{},{{"type":"sweep","id":"W","op":"add","sketch":"S","path":{{"kind":"curve","id":"X"}}}}"#, helix5(), circle("S", TOP, 5.0, 1.0)));
    assert_eq!(r.codes, ["sweepProfileNotNormal"], "{:?}", r.errors);
}
