//! A boss standing on a plate with its axis on the plate's front edge (half of it overhangs), the concave arc where the boss meets the
//! top face rounded with R 2. The round must leave a closed solid whose volume is block + cylinder + the half turn of the fillet
//! section (Pappus). Repro of a body that came back valid but 0.9 % light with no warning.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use std::f64::consts::PI;

fn build(with_fillet: bool) -> (Option<ck_topo::body::Body>, Vec<String>, Vec<String>) {
    let mut feats = vec![
        r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p1","x":-20,"y":0},{"id":"p2","x":20,"y":0},{"id":"p3","x":20,"y":30},{"id":"p4","x":-20,"y":30}],"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]}"#.to_string(),
        r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":5}"#.to_string(),
        r#"{"type":"plane","id":"F3","mode":"offset","base":{"kind":"std","id":"front"},"offset":5}"#.to_string(),
        r#"{"type":"sketch","id":"F4","plane":{"kind":"feature","id":"F3"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c","r":10.5}],"constraints":[]}"#.to_string(),
        r#"{"type":"extrude","id":"F5","op":"add","sketch":"F4","end":"blind","depth":10}"#.to_string(),
    ];
    if with_fillet {
        feats.push(r#"{"type":"fillet","id":"F6","radius":2,"edges":[{"faces":["F5.S.e1","F2.C1"],"at":[0,10.5,5]}]}"#.to_string());
    }
    let doc = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, feats.join(","));
    let part = Part::parse(&doc).unwrap();
    let mut br = Brep::new();
    let r = regen::regen(&part, &RegenOpts::default(), &mut br);
    (
        br.body,
        r.errors.iter().map(|e| format!("{}: {} {:?}", e.feature, e.error.code, e.error.params)).collect(),
        r.warnings.iter().map(|e| format!("{}: {}", e.feature, e.error.code)).collect(),
    )
}

#[test]
fn concave_fillet_at_a_half_overhanging_boss_keeps_the_volume() {
    let (bare, e0, _) = build(false);
    assert!(e0.is_empty(), "{e0:?}");
    let v_bare = ck_topo::mass::mass_props(&bare.unwrap()).volume;
    assert!((v_bare - (6000.0 + PI * 10.5 * 10.5 * 10.0)).abs() < 1e-6 * v_bare, "bare {v_bare}");
    let (b, errs, warns) = build(true);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    let issues = ck_check::validate(&b, 1e-6);
    assert!(issues.is_empty(), "{:?}", issues.iter().map(|i| i.code).collect::<Vec<_>>());
    let got = ck_topo::mass::mass_props(&b).volume;
    // block + cylinder + the Pappus half turn of the R2 section (the reference of the source case)
    let want = 9493.126688;
    assert!((got - want).abs() <= 1e-6 * want, "volume {got} vs {want}; warnings {warns:?}");
}
