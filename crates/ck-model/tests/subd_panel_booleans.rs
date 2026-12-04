//! Booleans on a thickened SubD panel (`subd` with `thickness`): an opening, a wheel-arch bite, a sill joined to the
//! edge, a cut across that splits the panel, and a cut that misses. Each cut is checked by volume conservation, not
//! against an assumed number: V(panel - tool) + V(panel ∩ tool) = V(panel), with the intersection made by a separate
//! `combine intersect` of the same two bodies; a union by V(panel ∪ tool) = V(panel) + V(tool) - V(panel ∩ tool).
//! Results are printed (run with --nocapture); failing cases are listed together at the end.
mod solids_common;
use ck_geom::subd::{cages, Cage};
use solids_common::Exec;

/// A crowned 1000 x 600 mm panel (x along, y across, z up), 6 x 4 quads, outline corners tagged, 2 mm thick (back).
fn panel(op_body: &str) -> String {
    let c = cages::grid_sheet(6, 4, (0.0, -300.0), (1000.0, 600.0), |x, y| 400.0 - 40.0 * (y / 300.0).powi(2) - 25.0 * ((x - 500.0) / 500.0).powi(2));
    format!(r#"{{"type":"subd","id":"F1"{op_body},"level":1,"thickness":{{"t":2}},"cage":{},"corners":[{}]}}"#, cage_json(&c), c.corners.iter().map(|x| x.to_string()).collect::<Vec<_>>().join(","))
}

fn cage_json(c: &Cage) -> String {
    let pts: Vec<String> = c.v.iter().map(|p| format!("[{},{},{}]", p.x, p.y, p.z)).collect();
    let faces: Vec<String> = c.f.iter().map(|f| format!("[{}]", f.iter().map(|x| x.to_string()).collect::<Vec<_>>().join(","))).collect();
    format!(r#"{{"points":[{}],"faces":[{}]}}"#, pts.join(","), faces.join(","))
}

struct Out {
    errors: Vec<String>,
    warnings: Vec<String>,
    vol: f64,
    lumps: usize,
    valid: Vec<String>,
}

fn run(feats: &[String]) -> Out {
    let src = format!(r#"{{"format":"ck-part","version":1,"bodyRules":2,"features":[{}]}}"#, feats.join(","));
    let part = ck_model::Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(ck_model::features::Brep::new());
    let r = ck_model::regen::regen(&part, &ck_model::regen::RegenOpts::default(), &mut ex);
    let errors = r.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect();
    let warnings = r.warnings.iter().map(|e| format!("{}: {}", e.feature, e.error.code)).collect();
    let Some(b) = ex.0.body.as_ref() else { return Out { errors, warnings, vol: 0.0, lumps: 0, valid: vec![] } };
    let valid = ck_check::validate(b, 1e-3).iter().map(|i| format!("{} {}", i.code, i.detail)).collect();
    Out { errors, warnings, vol: ck_topo::mass::mass_props(b).volume, lumps: b.lump_ids().count(), valid }
}

/// A tool feature: `kind` box `{center, size}` or a vertical cylinder (circle on the front plane, extruded both ways).
enum Tool {
    Box([f64; 3], [f64; 3]),
    Cyl(f64, f64, f64),
}

fn tool(t: &Tool, op: &str) -> Vec<String> {
    let body = if op == "newBody" { r#","body":"Tool""# } else { "" };
    match t {
        Tool::Box(c, s) => vec![format!(r#"{{"type":"box","id":"T","op":"{op}"{body},"center":[{},{},{}],"size":[{},{},{}]}}"#, c[0], c[1], c[2], s[0], s[1], s[2])],
        Tool::Cyl(x, y, r) => vec![
            format!(r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"c","x":{x},"y":{y}}}],"entities":[{{"type":"circle","id":"k","c":"c","r":{r}}}],"constraints":[]}}"#),
            format!(r#"{{"type":"extrude","id":"T","op":"{op}"{body},"sketch":"S1","end":"mid","depth":1200}}"#),
        ],
    }
}

fn tool_volume(t: &Tool) -> f64 {
    match t {
        Tool::Box(_, s) => s[0] * s[1] * s[2],
        Tool::Cyl(_, _, r) => std::f64::consts::PI * r * r * 1200.0,
    }
}

#[test]
fn cuts_and_joins_on_a_thickened_panel() {
    let base = run(&[panel("")]);
    assert!(base.errors.is_empty() && base.valid.is_empty(), "{:?} {:?}", base.errors, base.valid);
    let vp = base.vol;
    eprintln!("panel: volume {vp:.3} mm3, 1 lump");
    // (name, tool, op, lumps expected, the one error expected: a box cut that removes nothing is refused as
    // `cutNoEffect`, the body left as it was)
    let cases: Vec<(&str, Tool, &str, usize, Option<&str>)> = vec![
        ("opening 400 x 200 through the middle", Tool::Box([500.0, 0.0, 380.0], [400.0, 200.0, 200.0]), "cut", 1, None),
        ("wheel-arch bite r150 at the side edge", Tool::Cyl(500.0, -300.0, 150.0), "cut", 1, None),
        ("cut across the full width (splits)", Tool::Box([500.0, 0.0, 380.0], [20.0, 800.0, 200.0]), "cut", 2, None),
        ("sill joined along the side edge", Tool::Box([500.0, -300.0, 360.0], [1000.0, 60.0, 80.0]), "add", 1, None),
        ("cut that misses the panel", Tool::Box([500.0, 0.0, 900.0], [100.0, 100.0, 100.0]), "cut", 1, Some("T: cutNoEffect")),
    ];
    let mut failed = vec![];
    for (name, t, op, want_lumps, want_err) in &cases {
        let mut doc = vec![panel("")];
        doc.extend(tool(t, op));
        let a = run(&doc);
        // the intersection of the same two bodies, as separate lumps
        let mut doc = vec![panel(r#","op":"newBody","body":"Panel""#)];
        doc.extend(tool(t, "newBody"));
        doc.push(r#"{"type":"combine","id":"C","op":"intersect","target":{"body":"Panel"},"tools":[{"body":"Tool"}]}"#.into());
        let i = run(&doc);
        let miss = i.errors.iter().any(|e| e.contains("combineEmpty"));
        let vi = if miss { 0.0 } else { i.vol };
        let (want, check) = if *op == "add" { (vp + tool_volume(t) - vi, "V(P) + V(T) - V(P n T)") } else { (vp - vi, "V(P) - V(P n T)") };
        let rel = (a.vol - want) / vp;
        eprintln!(
            "{name}: volume {:.3}, {check} = {want:.3} (rel {rel:+.1e}); intersection {vi:.3}{}; lumps {}; errors {:?}; warnings {:?}; validate {:?}",
            a.vol, if miss { " (none: combineEmpty)" } else { "" }, a.lumps, a.errors, a.warnings, a.valid
        );
        let mut why = vec![];
        let errs: Vec<&str> = a.errors.iter().map(String::as_str).collect();
        if errs != want_err.iter().copied().collect::<Vec<_>>() {
            why.push(format!("errors {:?}, expected {want_err:?}", a.errors));
        }
        if !a.valid.is_empty() {
            why.push(format!("validate {:?}", a.valid));
        }
        if !i.errors.is_empty() && !miss {
            why.push(format!("intersect errors {:?}", i.errors));
        }
        if a.lumps != *want_lumps {
            why.push(format!("{} lumps, {want_lumps} expected", a.lumps));
        }
        if !(rel.abs() < 1e-6) {
            why.push(format!("volume off by {rel:+.2e} of the panel"));
        }
        if !why.is_empty() {
            failed.push(format!("{name}: {}", why.join("; ")));
        }
    }
    assert!(failed.is_empty(), "failing cases:\n{}", failed.join("\n"));
}
