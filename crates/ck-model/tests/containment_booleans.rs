//! Ordinary booleans whose volume barely differs from one operand's: a shallow overlap, a small boss or a speck on a large
//! plate, and true containment. The check for a dropped operand must let each through with its exact volume.
mod solids_common;
use solids_common::*;

fn bx(id: &str, op: &str, body: &str, c: [f64; 3], s: [f64; 3]) -> String {
    // (only a new body takes a name)
    let name = if op == "newBody" { format!(r#""body":"{body}","#) } else { String::new() };
    format!(r#"{{"type":"box","id":"{id}","op":"{op}",{name}"center":[{},{},{}],"size":[{},{},{}]}}"#, c[0], c[1], c[2], s[0], s[1], s[2])
}

fn combine(op: &str) -> String {
    format!(r#"{{"type":"combine","id":"C","op":"{op}","target":{{"body":"T"}},"tools":[{{"body":"K"}}]}}"#)
}

fn expect(feats: &[String], vol: f64, lumps: usize) {
    let r = run(&feats.join(","));
    assert!(r.errors.is_empty() && r.valid.is_empty(), "{:?} {:?}", r.errors, r.valid);
    assert!((r.vol - vol).abs() <= 1e-9 * vol, "{} vs {vol}", r.vol);
    assert_eq!(r.lumps, lumps);
}

/// A 100 cube and a 10 x 10 x 100 post that reaches 0.05 out of its top.
fn cube_and_post(op: &str) -> Vec<String> {
    vec![bx("F1", "newBody", "T", [0., 0., 0.], [100., 100., 100.]), bx("F2", "newBody", "K", [0., 0., 0.05], [10., 10., 100.]), combine(op)]
}

#[test]
fn a_shallow_overlap_unites_intersects_and_adds() {
    expect(&cube_and_post("union"), 1_000_005.0, 1);
    expect(&cube_and_post("intersect"), 9_995.0, 1);
    expect(&[bx("F1", "add", "T", [0., 0., 0.], [100., 100., 100.]), bx("F2", "add", "K", [0., 0., 0.05], [10., 10., 100.])], 1_000_005.0, 1);
}

#[test]
fn a_small_boss_and_a_separate_speck_on_a_large_plate() {
    let plate = bx("F1", "add", "T", [0., 0., 0.], [1000., 1000., 100.]);
    expect(&[plate.clone(), bx("F2", "add", "K", [0., 0., 52.], [5., 2.5, 4.])], 100_000_050.0, 1);
    expect(&[plate, bx("F2", "add", "K", [0., 0., 60.], [1., 1., 1.])], 100_000_001.0, 2);
}

#[test]
fn a_body_really_inside_the_other_is_still_held() {
    let t = bx("F1", "newBody", "T", [0., 0., 0.], [100., 100., 100.]);
    let k = bx("F2", "newBody", "K", [0., 0., 0.], [10., 10., 10.]);
    expect(&[t.clone(), k.clone(), combine("union")], 1_000_000.0, 1);
    expect(&[t, k, combine("intersect")], 1_000.0, 1);
}
