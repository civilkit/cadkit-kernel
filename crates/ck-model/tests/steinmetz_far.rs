//! Two equal cylinders crossing at right angles (a Steinmetz pair), small and far from the origin: radius 0.5, 2e5 away.
//! The pole test of a periodic surface compared the iso-v circle's diameter with 1e-5 of the point's distance from the
//! origin, so every point of such a cylinder passed for a pole; its uv loops collapsed onto the seam and the union came
//! out as the two cylinders side by side (no error). Volumes from the closed form: the common part is 16 r³ / 3.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;

fn run(op: &str, r: f64, len: f64, at: [f64; 3]) -> (Vec<String>, f64, usize) {
    let [x, y, z] = at;
    let h = 0.5 * len;
    let src = format!(
        r#"{{"format":"ck-part","version":1,"features":[
{{"type":"plane","mode":"frame","origin":[{},{y},{z}],"xDir":[0,0,1],"yDir":[0,-1,0],"id":"F1"}},
{{"type":"sketch","plane":{{"kind":"feature","id":"F1"}},"points":[{{"id":"c1","x":0,"y":0}}],"entities":[{{"id":"e1","type":"circle","c":"c1","r":{r}}}],"constraints":[],"id":"F2"}},
{{"op":"newBody","body":"A","type":"extrude","sketch":"F2","end":"blind","depth":{len},"id":"F3"}},
{{"type":"plane","mode":"frame","origin":[{x},{},{z}],"xDir":[0,0,-1],"yDir":[-1,0,0],"id":"F4"}},
{{"type":"sketch","plane":{{"kind":"feature","id":"F4"}},"points":[{{"id":"c1","x":0,"y":0}}],"entities":[{{"id":"e1","type":"circle","c":"c1","r":{r}}}],"constraints":[],"id":"F5"}},
{{"op":"{op}","target":[{{"body":"A"}}],"type":"extrude","sketch":"F5","end":"blind","depth":{len},"id":"F6"}}]}}"#,
        x - h,
        y - h
    );
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs = res.errors.iter().map(|e| e.error.describe()).collect();
    let b = ex.body.as_ref().unwrap();
    assert!(ck_check::validate(b, 1e-6).is_empty(), "{op} r={r} at {at:?}: invalid body");
    (errs, ck_topo::mass::mass_props(b).volume, b.num_lumps())
}

#[test]
fn small_steinmetz_pair_far_away() {
    let pi = std::f64::consts::PI;
    let mut bad = vec![];
    for (r, len) in [(0.5, 400.0), (2.0, 40.0)] {
        for at in [[0.0, 0.0, 0.0], [100000.0, -200000.0, 50000.0]] {
            let common = 16.0 / 3.0 * r * r * r;
            let one = pi * r * r * len;
            let (errs, v, lumps) = run("add", r, len, at);
            let want = 2.0 * one - common;
            if !errs.is_empty() || lumps != 1 || (v - want).abs() > 1e-9 * want {
                bad.push(format!("union r={r} at {at:?}: {errs:?} lumps {lumps} {v} want {want} ({:e})", v - want));
            }
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

/// The common part of the pair (an exact node at each crossing of the two ellipses): refused or right, never wrong.
#[test]
fn small_steinmetz_common_part() {
    let mut bad = vec![];
    for (r, len) in [(0.5, 400.0), (2.0, 40.0)] {
        for at in [[0.0, 0.0, 0.0], [100000.0, -200000.0, 50000.0]] {
            let common = 16.0 / 3.0 * r * r * r;
            let (errs, v, lumps) = run("intersect", r, len, at);
            eprintln!("steinmetz intersect r={r} at {at:?}: {errs:?} lumps {lumps} {v} want {common}");
            if errs.is_empty() && (lumps != 1 || (v - common).abs() > 1e-9 * common) {
                bad.push(format!("intersect r={r} at {at:?}: lumps {lumps} {v} want {common} ({:e})", v - common));
            }
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

/// Cylinder r=2 along z minus crossing cylinder r=1.999999 along x (both length 8, centered):
/// must either build the true cut (~57.864) or refuse (overlapMissed), NEVER silently return uncut (~100.531).
#[test]
fn near_equal_crossing_cylinders_never_silent_uncut() {
    let src = r#"{"format":"ck-part","version":1,"features":[
{"type":"plane","mode":"frame","origin":[0,0,-4],"xDir":[1,0,0],"yDir":[0,1,0],"id":"F1"},
{"type":"sketch","plane":{"kind":"feature","id":"F1"},"points":[{"id":"c1","x":0,"y":0}],"entities":[{"id":"e1","type":"circle","c":"c1","r":2}],"constraints":[],"id":"F2"},
{"op":"newBody","body":"A","type":"extrude","sketch":"F2","end":"blind","depth":8,"id":"F3"},
{"type":"plane","mode":"frame","origin":[-4,0,0],"xDir":[0,1,0],"yDir":[0,0,1],"id":"F4"},
{"type":"sketch","plane":{"kind":"feature","id":"F4"},"points":[{"id":"c1","x":0,"y":0}],"entities":[{"id":"e1","type":"circle","c":"c1","r":1.999999}],"constraints":[],"id":"F5"},
{"op":"cut","target":[{"body":"A"}],"type":"extrude","sketch":"F5","end":"blind","depth":8,"id":"F6"}]}"#;
    let part = Part::from_json(&ck_json::parse(src).unwrap()).unwrap();
    let mut ex = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    if res.errors.is_empty() {
        let v = ck_topo::mass::mass_props(ex.body.as_ref().unwrap()).volume;
        assert!((v - 57.864330).abs() < 1e-2, "silent uncut body returned: vol={v}, expected ~57.864330 or refusal");
    }
}

/// Pin-in-hole clearance fit (hole r=10 in a block, cut by pin r=9.95 inside the hole):
/// no overlap exists, so it must NOT trigger a false `overlapMissed` refusal.
#[test]
fn pin_in_hole_clearance_fit_no_false_overlap_missed() {
    let src = r#"{"format":"ck-part","version":1,"features":[
{"type":"box","op":"newBody","body":"A","center":[0,0,5],"size":[40,40,10],"id":"F1"},
{"type":"plane","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,1,0],"id":"F2"},
{"type":"sketch","plane":{"kind":"feature","id":"F2"},"points":[{"id":"c1","x":0,"y":0}],"entities":[{"id":"e1","type":"circle","c":"c1","r":10}],"constraints":[],"id":"F3"},
{"op":"cut","target":[{"body":"A"}],"type":"extrude","sketch":"F3","end":"blind","depth":10,"id":"F4"},
{"type":"sketch","plane":{"kind":"feature","id":"F2"},"points":[{"id":"c1","x":0,"y":0}],"entities":[{"id":"e1","type":"circle","c":"c1","r":9.95}],"constraints":[],"id":"F5"},
{"op":"cut","target":[{"body":"A"}],"type":"extrude","sketch":"F5","end":"blind","depth":10,"id":"F6"}]}"#;
    let part = Part::from_json(&ck_json::parse(src).unwrap()).unwrap();
    let mut ex = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    for e in &res.errors {
        assert!(!e.error.describe().contains("overlapMissed"), "false overlapMissed on clearance fit: {:?}", res.errors);
    }
}
