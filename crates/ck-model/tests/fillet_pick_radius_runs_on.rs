//! A pick of a fillet that carries its own radius has that radius along the whole edge it means: on the other pieces of a
//! straight edge that a sketch vertex cut in two, and on the tangent chain `propagate` adds to it. Volumes in closed form:
//! the round along an edge takes the section `A r^2`, `A = 1 - pi/4`, its centroid `(5/6 - pi/4) r / A` from the edge.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use std::f64::consts::PI;

const A: f64 = 1.0 - PI / 4.0;

/// The volume of the part, and its faults.
fn build(base: &str, fillet: &str) -> (Vec<String>, f64) {
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{base},{fillet}]}}"#)).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    let b = br.body.unwrap();
    let mut says: Vec<String> = res.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect();
    says.extend(ck_check::validate_strict(&b, 1e-6).iter().map(|i| format!("{i:?}")));
    (says, ck_topo::mass::mass_props(&b).volume)
}

/// A block 40 x 20 x 10 whose front wall a sketch vertex at x = 15 cuts in two. The back bottom edge has the fillet's radius
/// 3, the top edge of the front wall its own radius 1, picked on either piece.
#[test]
fn a_split_edge_has_one_radius() {
    let base = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"a","x":0,"y":0},{"id":"m","x":15,"y":0},{"id":"b","x":40,"y":0},{"id":"c","x":40,"y":20},{"id":"d","x":0,"y":20}],"entities":[{"type":"line","id":"e1","p1":"a","p2":"m"},{"type":"line","id":"e2","p1":"m","p2":"b"},{"type":"line","id":"e3","p1":"b","p2":"c"},{"type":"line","id":"e4","p1":"c","p2":"d"},{"type":"line","id":"e5","p1":"d","p2":"a"}],"constraints":[]},{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#;
    let want = 8000.0 - A * (9.0 * 40.0 + 40.0);
    for (wall, x) in [("F2.S.e1", 7.5), ("F2.S.e2", 27.5)] {
        let (says, v) = build(base, &format!(r#"{{"type":"fillet","id":"G1","radius":3,"edges":[{{"faces":["F2.C0","F2.S.e4"],"at":[20,0,-20]}},{{"faces":["F2.C1","{wall}"],"at":[{x},10,0],"radius":1}}]}}"#));
        assert!(says.is_empty(), "{wall}: {says:?}");
        assert!((v - want).abs() < 1e-4, "{wall}: {v:.6}, expected {want:.6}");
    }
}

/// The same block with its far right corner rounded in the sketch (radius 5): with `propagate` the right top edge runs on
/// round the arc and along the back, all with the radius of the pick.
#[test]
fn a_tangent_chain_has_the_radius_of_its_pick() {
    let base = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"a","x":0,"y":0},{"id":"b","x":40,"y":0},{"id":"c","x":40,"y":15},{"id":"o","x":35,"y":15},{"id":"c2","x":35,"y":20},{"id":"d","x":0,"y":20}],"entities":[{"type":"line","id":"e1","p1":"a","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"c"},{"type":"arc","id":"e3","c":"o","p1":"c","p2":"c2"},{"type":"line","id":"e4","p1":"c2","p2":"d"},{"type":"line","id":"e5","p1":"d","p2":"a"}],"constraints":[]},{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#;
    let arc = PI / 2.0 * (A * 5.0 - (5.0 / 6.0 - PI / 4.0));
    let want = (800.0 - A * 25.0) * 10.0 - A * (9.0 * 40.0 + 15.0 + 35.0) - arc;
    let (says, v) = build(
        base,
        r#"{"type":"fillet","id":"G1","radius":3,"propagate":true,"edges":[{"faces":["F2.C0","F2.S.e1"],"at":[20,0,0]},{"faces":["F2.C1","F2.S.e2"],"at":[40,10,-7.5],"radius":1}]}"#,
    );
    assert!(says.is_empty(), "{says:?}");
    assert!((v - want).abs() < 1e-4, "{v:.6}, expected {want:.6}");
}
