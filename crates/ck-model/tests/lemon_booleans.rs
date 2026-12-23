//! Booleans with a lemon (the inner sheet of a spindle torus, a shallow arc revolved about its chord) whose axis is an
//! edge of a prism. The union, the cut and the intersect each came back with no error and one operand ignored.
//! By symmetry about the axis the prism takes `span / 360` of the lemon, so each volume is known: the operation must
//! give it or refuse.
mod solids_common;
use solids_common::*;

use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec3};
use std::f64::consts::PI;

/// The lemon: an arc of radius 10 over a chord of 10 along x, turned about the chord.
const LEMON: &str = r#"
{"type":"sketch","id":"S1","plane":{"kind":"std","id":"front"},"points":[{"id":"x","x":0,"y":0},{"id":"y","x":10,"y":0},{"id":"o","x":5,"y":-8.660254037844386}],"entities":[{"type":"line","id":"e1","p1":"x","p2":"y"},{"type":"arc","id":"e2","c":"o","p1":"y","p2":"x"},{"type":"line","id":"ax","p1":"x","p2":"y","construction":true}],"constraints":[]},
{"type":"revolve","id":"R","op":"newBody","body":"L","sketch":"S1","axis":"ax","angle":360}
"#;

/// Radius 10 arc whose centre is `5 sqrt 3` across the chord: pi * integral of (sqrt(100 - x^2) - 5 sqrt 3)^2.
fn lemon_volume() -> f64 {
    let d = 75f64.sqrt();
    let arc_area = 5.0 * d + 100.0 * 0.5f64.asin();
    PI * (1000.0 - 250.0 / 3.0 + 10.0 * d * d - 2.0 * d * arc_area)
}

/// A six-sided fan of radius 14 about the x axis from angle `a0` over `span` degrees, x = -1 to 11.
fn prism(a0: f64, span: f64) -> (String, f64) {
    let at = |k: usize| {
        let a = (a0 + span * k as f64 / 6.0).to_radians();
        (14.0 * a.cos(), 14.0 * a.sin())
    };
    let mut pts = vec![(0.0, 0.0)];
    pts.extend((0..=6).map(at));
    let n = pts.len();
    let points: Vec<String> = pts.iter().enumerate().map(|(k, p)| format!(r#"{{"id":"p{k}","x":{},"y":{}}}"#, p.0, p.1)).collect();
    let lines: Vec<String> = (0..n).map(|k| format!(r#"{{"type":"line","id":"e{}","p1":"p{k}","p2":"p{}"}}"#, k + 1, (k + 1) % n)).collect();
    let feats = format!(
        r#"{{"type":"plane","id":"P","mode":"frame","origin":[-1,0,0],"xDir":[0,1,0],"yDir":[0,0,1]}},
{{"type":"sketch","id":"S2","plane":{{"kind":"feature","id":"P"}},"points":[{}],"entities":[{}],"constraints":[]}},
{{"type":"extrude","id":"E","op":"newBody","body":"K","sketch":"S2","end":"blind","depth":12}}"#,
        points.join(","),
        lines.join(",")
    );
    (feats, 12.0 * 6.0 * 0.5 * 14.0 * 14.0 * (span / 6.0).to_radians().sin())
}

fn check(op: &str) {
    for (a0, span) in [(200.0, 289.471), (135.0, 270.0), (45.0, 289.471), (20.0, 250.0)] {
        let (k, vk) = prism(a0, span);
        let inside = lemon_volume() * span / 360.0;
        let want = match op {
            "union" => vk + lemon_volume() - inside,
            "cut" => vk - inside,
            _ => inside,
        };
        let r = run(&format!(r#"{LEMON},{k},{{"type":"combine","id":"C","op":"{op}","target":{{"body":"K"}},"tools":[{{"body":"L"}}]}}"#));
        if r.errors.is_empty() {
            assert!(r.valid.is_empty(), "{op} {a0} {span}: {:?}", r.valid);
            assert!((r.vol - want).abs() < 1e-3, "{op} {a0} {span}: {} vs {want}", r.vol);
        }
    }
}

#[test]
fn a_union_with_a_lemon_keeps_the_lemon_or_refuses() {
    check("union");
}

#[test]
fn a_cut_by_a_lemon_removes_it_or_refuses() {
    check("cut");
}

#[test]
fn an_intersect_with_a_lemon_keeps_the_shared_part_or_refuses() {
    check("intersect");
}

#[test]
fn a_point_of_a_spindle_torus_projects_onto_itself_on_both_sheets() {
    let s = Surface::Torus { frame: Frame::identity(), major: 75f64.sqrt(), minor: 10.0 };
    for u in [0.3, 2.0, 4.5] {
        // outer sheet (v near 0) and inner sheet (v near pi, at a negative radius)
        for v in [0.2, 1.5, 3.0, PI, 3.4] {
            let p: Vec3 = s.eval(u, v);
            let (a, b) = s.closest_param(p);
            assert!(s.eval(a, b).dist(p) < 1e-9, "u {u} v {v}: {a} {b}");
            // the other sheet is the other candidate, for a face that does not reach this one
            let (.., q) = s.closest_point_other_sheet(p).expect("a spindle torus has two sheets");
            assert!(q.dist(p) > 1e-3, "u {u} v {v}");
        }
    }
}
