//! The benchmark corpus case sweep/coil-united-with-a-leaning-rod: a coil of wire radius 0.5 wound twice at radius 7, pitch
//! 2.5 about z, united with a rod of radius 2, length 15, leaning across it. Two readings of "coil":
//! * the `coil` feature (a round wire, its section square to the helix): coil alone = pi r^2 * helix length; the union
//!   = coil + rod - overlap, the overlap integrated independently in the wire's own tube coordinates (volume element
//!   |C'| rho (1 - kappa rho cos phi)) on a fine midpoint grid;
//! * the bench's own description (the disk kept in the axial half-plane, a sweep of a sketch on a plane through the
//!   axis): coil alone = area * 2 pi R * turns (Pappus for a screw), the union is the bench reference 255.25976710721136
//!   (OCCT and an independent kernel agree to 1.7e-10).
mod solids_common;
use solids_common::*;
use std::f64::consts::PI;

const ROD_PLANE: &str = r#""xDir":[0.9374368665610922,0.323254091917618,0.1293016367670472],"yDir":[0,0.3713906763541038,-0.9284766908852593]"#;

fn rod(z: f64) -> String {
    format!(
        r#"{{"type":"plane","id":"F2","mode":"frame","origin":[2.5,-6.5,{z}],{ROD_PLANE}}},{{"type":"sketch","id":"F3","plane":{{"kind":"feature","id":"F2"}},"points":[{{"id":"c0","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c0","r":2}}],"constraints":[]}},{{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"blind","depth":15}}"#
    )
}

const COIL: &str = r#"{"type":"coil","id":"F1","op":"add","center":[0,0,0.75],"axis":[0,0,1],"radius":7,"wireRadius":0.5,"pitch":2.5,"revolutions":2}"#;

// the round-wire overlap from the independent integration: 2.326954 at 20000 x 40 x 80 samples, 2.326896 at
// 40000 x 80 x 160; the same integration of the axial-section coil gives a union of 255.2597617 against the bench's
// 255.2597671 (2e-8), so its error is well under OVERLAP_TOL
const OVERLAP_ROUND: f64 = 2.32690;
const OVERLAP_TOL: f64 = 2e-4;

fn round_coil() -> f64 {
    PI * 0.25 * 2.0 * ((2.0 * PI * 7.0f64).powi(2) + 2.5 * 2.5).sqrt()
}

#[test]
fn the_round_wire_coil_united_with_the_leaning_rod() {
    let want_coil = round_coil();
    let c = run(COIL);
    assert!(c.errors.is_empty() && c.valid.is_empty(), "{:?} {:?}", c.errors, c.valid);
    assert!(near(c.vol, want_coil, 1e-6), "coil {} vs {want_coil}", c.vol);
    let r = run(&rod(0.5));
    assert!(r.errors.is_empty() && r.valid.is_empty(), "{:?} {:?}", r.errors, r.valid);
    assert!(near(r.vol, 60.0 * PI, 1e-6), "rod {} vs {}", r.vol, 60.0 * PI);
    // overlap of the round wire and the rod, integrated independently (see the module note): OVERLAP_ROUND
    let want = want_coil + 60.0 * PI - OVERLAP_ROUND;
    let u = run(&format!("{COIL},{}", rod(0.5)));
    assert!(u.errors.is_empty() && u.valid.is_empty(), "{:?} {:?}", u.errors, u.valid);
    assert_eq!(u.lumps, 1);
    assert!(near(u.vol, want, OVERLAP_TOL / want), "union {} vs {want}", u.vol);
}

#[test]
fn the_axial_section_coil_united_with_the_leaning_rod_matches_the_bench_reference() {
    // everything 0.75 lower so the helix starts at (7, 0, 0). The std planes are Y-up ("top" is the XZ plane, normal +Y;
    // "front" is XY), so the Z-axis helix is sketched on "front" (normal +Z, start +X, turning toward +Y) and the disk
    // on "xz" (x = X, y = Z), the half-plane through the z axis. On top / front the coil stood about Y: union 257.4365.
    let helix = r#"{"type":"sketch","id":"H","plane":{"kind":"std","id":"front"},"points":[{"id":"p1","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"p1","r":7}],"constraints":[]},{"type":"helix","id":"X","sketch":"H","definedBy":"pitchRevs","pitch":2.5,"revolutions":2,"startAngle":0,"leftHand":false}"#;
    let disk = r#"{"type":"sketch","id":"S","plane":{"kind":"std","id":"xz"},"points":[{"id":"p1","x":7,"y":0}],"entities":[{"type":"circle","id":"e1","c":"p1","r":0.5}],"constraints":[]},{"type":"sweep","id":"W","op":"add","sketch":"S","path":{"kind":"curve","id":"X"}}"#;
    let want_coil = PI * 0.25 * 2.0 * PI * 7.0 * 2.0;
    let c = run(&format!("{helix},{disk}"));
    assert!(c.errors.is_empty() && c.valid.is_empty(), "{:?} {:?}", c.errors, c.valid);
    assert!(near(c.vol, want_coil, 1e-6), "coil {} vs {want_coil}", c.vol);
    // the coil stands about +z from (7, 0, 0): x and y within 7.5, z from -0.5 to 5.5
    let (lo, hi) = c.bbox.unwrap();
    assert!(near(lo[2], -0.5, 2e-2) && near(hi[2], 5.5, 2e-2) && near(hi[0], 7.5, 2e-2), "{lo:?} {hi:?}");
    let u = run(&format!("{helix},{disk},{}", rod(-0.25)));
    assert!(u.errors.is_empty() && u.valid.is_empty(), "{:?} {:?}", u.errors, u.valid);
    assert_eq!(u.lumps, 1);
    let want = 255.25976710721136;
    assert!(near(u.vol, want, 1e-6), "union {} vs {want}", u.vol);
}
