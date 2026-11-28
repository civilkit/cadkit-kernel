//! Blend classifier on solids of our own kernel with known blends.
use ck_json::Json;
use ck_recog::{blends, rebuild};

fn body(src: &str) -> ck_topo::body::Body {
    let f = match ck_json::parse(src).unwrap() {
        Json::Arr(a) => a,
        _ => panic!("array expected"),
    };
    let (b, errs) = rebuild::rebuild(&f).unwrap();
    assert!(errs.is_empty(), "regen errors {errs:?}");
    b.expect("body")
}

const RECT: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p1","x":-30,"y":-20},{"id":"p2","x":30,"y":-20},{"id":"p3","x":30,"y":20},{"id":"p4","x":-30,"y":20}],"entities":[{"id":"e1","type":"line","p1":"p1","p2":"p2"},{"id":"e2","type":"line","p1":"p2","p2":"p3"},{"id":"e3","type":"line","p1":"p3","p2":"p4"},{"id":"e4","type":"line","p1":"p4","p2":"p1"}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#;

#[test]
fn four_rounded_corners() {
    let f = r#"{"type":"fillet","id":"F5","radius":5,"edges":[{"faces":["F2.S.e1","F2.S.e2"]},{"faces":["F2.S.e2","F2.S.e3"]},{"faces":["F2.S.e3","F2.S.e4"]},{"faces":["F2.S.e4","F2.S.e1"]}]}"#;
    let b = body(&format!("[{RECT},{f}]"));
    let c = blends::classify(&b);
    assert_eq!(c.len(), 4, "{c:?}");
    for ch in &c {
        assert!(ch.convex);
        assert!((ch.radius - 5.0).abs() < 1e-9);
        assert_eq!(ch.faces.len(), 1);
        assert_eq!(ch.supports.len(), 2);
        assert!((ch.turn_deg - 90.0).abs() < 1e-3, "{}", ch.turn_deg);
    }
}

#[test]
fn plain_box_has_no_blend() {
    let b = body(&format!("[{RECT}]"));
    assert!(blends::classify(&b).is_empty());
}

/// Disc with a quarter-round top rim (torus) and a stadium whose round ends are not blends (parallel walls).
fn rounded_disc(rad: f64) -> String {
    let (x0, h) = (20.0, 12.0);
    format!(
        r#"[{{"type":"sketch","id":"S","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"p0","x":0,"y":0}},{{"id":"p1","x":{x0},"y":0}},{{"id":"p2","x":{x0},"y":{y2}}},{{"id":"c","x":{cx},"y":{y2}}},{{"id":"p3","x":{cx},"y":{h}}},{{"id":"p4","x":0,"y":{h}}},{{"id":"a1","x":0,"y":-100}},{{"id":"a2","x":0,"y":100}}],"entities":[{{"id":"e0","type":"line","p1":"p0","p2":"p1"}},{{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"arc","c":"c","p1":"p2","p2":"p3"}},{{"id":"e3","type":"line","p1":"p3","p2":"p4"}},{{"id":"e4","type":"line","p1":"p4","p2":"p0"}},{{"id":"ax","type":"line","p1":"a1","p2":"a2","construction":true}}],"constraints":[]}},{{"type":"revolve","id":"R","op":"add","sketch":"S","axis":"ax","angle":360}}]"#,
        y2 = h - rad,
        cx = x0 - rad
    )
}

#[test]
fn torus_round_on_a_disc() {
    let b = body(&rounded_disc(6.0));
    let c = blends::classify(&b);
    assert_eq!(c.len(), 1, "{c:?}");
    assert!(c[0].convex && (c[0].radius - 6.0).abs() < 1e-9 && c[0].supports.len() == 2);
}

use ck_recog::defillet::{remove_blends, Opts};

fn vol(b: &ck_topo::body::Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

#[test]
fn defillet_rounded_box_gives_the_sharp_box() {
    let f = r#"{"type":"fillet","id":"F5","radius":5,"edges":[{"faces":["F2.S.e1","F2.S.e2"]},{"faces":["F2.S.e2","F2.S.e3"]},{"faces":["F2.S.e3","F2.S.e4"]},{"faces":["F2.S.e4","F2.S.e1"]}]}"#;
    let b = body(&format!("[{RECT},{f}]"));
    let o = remove_blends(&b, &Opts::default()).expect("outcome");
    eprintln!("removed {:?} refused {:?}", o.removed.len(), o.refused);
    assert_eq!(o.removed.len(), 4);
    assert!(o.refused.is_empty());
    let sharp = body(&format!("[{RECT}]"));
    assert!((vol(&o.body) - vol(&sharp)).abs() < 1e-6 * vol(&sharp), "{} vs {}", vol(&o.body), vol(&sharp));
    assert_eq!(o.body.num_faces(), 6, "faces {}", o.body.num_faces());
}

#[test]
fn defillet_disc_torus_round() {
    let b = body(&rounded_disc(6.0));
    let o = remove_blends(&b, &Opts::default()).expect("outcome");
    eprintln!("removed {:?} refused {:?}", o.removed.len(), o.refused);
    assert_eq!(o.removed.len(), 1);
    let want = std::f64::consts::PI * 400.0 * 12.0;
    assert!((vol(&o.body) - want).abs() < 1e-4 * want, "{} vs {want}", vol(&o.body));
}

#[test]
fn defillet_radius_window_leaves_other_blends() {
    let f = r#"{"type":"fillet","id":"F5","radius":5,"edges":[{"faces":["F2.S.e1","F2.S.e2"]}]}"#;
    let b = body(&format!("[{RECT},{f}]"));
    let o = remove_blends(&b, &Opts { min_radius: 6.0, ..Opts::default() });
    assert!(o.is_err(), "no blend in the window");
}

#[test]
fn concave_foot_fillet_is_classified_and_removed() {
    let src = r#"[{"type":"sketch","id":"S","plane":{"kind":"std","id":"front"},"points":[{"id":"p0","x":0,"y":0},{"id":"p1","x":30,"y":0},{"id":"p2","x":30,"y":5},{"id":"p3","x":24,"y":5},{"id":"c","x":24,"y":9},{"id":"p4","x":20,"y":9},{"id":"p5","x":20,"y":15},{"id":"p6","x":0,"y":15},{"id":"a1","x":0,"y":-100},{"id":"a2","x":0,"y":100}],"entities":[{"id":"e0","type":"line","p1":"p0","p2":"p1"},{"id":"e1","type":"line","p1":"p1","p2":"p2"},{"id":"e2","type":"line","p1":"p2","p2":"p3"},{"id":"e3","type":"arc","c":"c","p1":"p4","p2":"p3"},{"id":"e4","type":"line","p1":"p4","p2":"p5"},{"id":"e5","type":"line","p1":"p5","p2":"p6"},{"id":"e6","type":"line","p1":"p6","p2":"p0"},{"id":"ax","type":"line","p1":"a1","p2":"a2","construction":true}],"constraints":[]},{"type":"revolve","id":"R","op":"add","sketch":"S","axis":"ax","angle":360}]"#;
    let b = body(src);
    let c = blends::classify(&b);
    assert_eq!(c.len(), 1, "{c:?}");
    assert!(!c[0].convex && (c[0].radius - 4.0).abs() < 1e-9, "{:?}", c[0]);
    let o = remove_blends(&b, &Opts::default()).expect("outcome");
    eprintln!("removed {:?} refused {:?}", o.removed.len(), o.refused);
    assert_eq!(o.removed.len(), 1);
    let want = std::f64::consts::PI * (900.0 * 5.0 + 400.0 * 10.0);
    assert!((vol(&o.body) - want).abs() < 1e-4 * want, "{} vs {want}", vol(&o.body));
}
