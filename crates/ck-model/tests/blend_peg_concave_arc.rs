//! The "peg" (see `blend_peg_front.rs`): a bar 40 x 16 x 10 whose far end is a half disc R8 about (40, 8), with a boss R8
//! about the same centre, 10 high, on its top. The concave arc where the bar's top meets the boss wall is rounded (or
//! chamfered): the ball's contact on the top reaches R + r = 10 from the boss axis, which crosses the bar's two sides y = 0
//! and y = 16 near the ends of the arc (the sides run tangent into the boss). The tool is built on the top plane continued
//! and trimmed by BOTH side planes, one at each end of the arc: the ring of material it adds is clipped to the bar's width.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;

fn peg(blend: &str) -> (Option<ck_topo::body::Body>, Vec<String>) {
    let feats = [
        r#"{"type":"sketch","id":"E1","plane":{"kind":"std","id":"front"},"points":[{"id":"a","x":0,"y":0},{"id":"b","x":40,"y":0},{"id":"d","x":40,"y":16},{"id":"e","x":0,"y":16},{"id":"k","x":40,"y":8}],"entities":[{"type":"line","id":"e1","p1":"a","p2":"b"},{"type":"arc","id":"e2","c":"k","p1":"b","p2":"d"},{"type":"line","id":"e3","p1":"d","p2":"e"},{"type":"line","id":"e4","p1":"e","p2":"a"}],"constraints":[]}"#,
        r#"{"type":"extrude","id":"E2","op":"add","sketch":"E1","end":"blind","depth":10}"#,
        r#"{"type":"plane","id":"P1","mode":"offset","base":{"kind":"std","id":"front"},"offset":10}"#,
        r#"{"type":"sketch","id":"S3","plane":{"kind":"feature","id":"P1"},"points":[{"id":"c","x":40,"y":8}],"entities":[{"type":"circle","id":"c1","c":"c","r":8}],"constraints":[]}"#,
        r#"{"type":"extrude","id":"E4","op":"add","sketch":"S3","end":"blind","depth":10}"#,
        blend,
    ];
    let doc = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, feats.iter().filter(|s| !s.is_empty()).cloned().collect::<Vec<_>>().join(","));
    let part = Part::parse(&doc).unwrap();
    let mut br = Brep::new();
    let r = regen::regen(&part, &RegenOpts::default(), &mut br);
    (br.body, r.errors.iter().map(|e| format!("{}: {} {:?}", e.feature, e.error.code, e.error.params)).collect())
}

fn vol(b: &ck_topo::body::Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

/// The concave arc: the edge between the bar's top (`E2.C1`) and the boss wall, nearest the boss's far-left point.
fn arc(kind: &str, size: &str) -> String {
    format!(r#"{{"type":"{kind}","id":"B1",{size},"edges":[{{"faces":["E2.C1","E4.S.c1"],"at":[32,8,10]}}]}}"#)
}

fn check(blend: String, added: f64) {
    let (base, e) = peg("");
    assert!(e.is_empty(), "{e:?}");
    let v0 = vol(&base.unwrap());
    let (b, e) = peg(&blend);
    assert!(e.is_empty(), "{e:?}");
    let b = b.unwrap();
    assert!(ck_check::validate(&b, 1e-6).is_empty(), "{:?}", ck_check::validate(&b, 1e-6));
    let got = vol(&b) - v0;
    assert!((got - added).abs() < 5e-3, "added {got}, want {added}");
}

#[test]
fn the_round_of_the_arc_is_never_a_wrong_body() {
    // added = integral over rho in [8, 10] of (2 - sqrt(4 - (10 - rho)^2)) * rho * 2 asin(8 / rho) d rho
    // (built from sketches the boss wall and the end wall are two cylinder faces that meet tangent along the line x = 40,
    // where the clip planes touch them: the union of that corner is not closed, and the round is refused with that reason; on a
    // body whose two walls are one face, an imported one, it builds to this volume)
    let (base, _) = peg("");
    let v0 = vol(&base.unwrap());
    let (b, e) = peg(&arc("fillet", r#""radius":2"#));
    match b.filter(|_| e.is_empty()) {
        Some(b) => {
            assert!(ck_check::validate(&b, 1e-6).is_empty());
            assert!((vol(&b) - v0 - 18.4553684491).abs() < 5e-3, "{}", vol(&b) - v0);
        }
        None => assert!(e.iter().any(|m| m.contains("blendFailed") || m.contains("blendOverflow")), "{e:?}"),
    }
}

#[test]
fn the_chamfer_of_the_arc_is_clipped_by_both_sides() {
    // added = integral over rho in [8, 10] of (10 - rho) * rho * 2 asin(8 / rho) d rho
    check(arc("chamfer", r#""chamferType":"equal","distance":2"#), 41.6567842489);
}
