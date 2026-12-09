//! A chordal round (`profile: "chord"`, the size is the chord width `w`) is the circular round of radius `w / (2 sin(phi / 2))` on an
//! edge whose faces turn by `phi`. On a box (every edge at 90 degrees) the chordal rounds of the rim and the vertical edges must be
//! the circular body of radius `w / sqrt 2`, corners included: before, the corner ball was built with the chord width as its radius
//! (a sphere standing out of the rounds, the rounds cut short beside it). Checked against closed-form volumes, independent of the
//! construction. Also: the `cornerStyle` entry of the `blendOptions` query, and the `cornerStyleIgnored` warning.
mod spline_corner_support;
use ck_geom::surface::Surface;
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;
use std::f64::consts::PI;

const A: f64 = 40.0;
const BOX: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p0","x":0,"y":0},{"id":"p1","x":40,"y":0},{"id":"p2","x":40,"y":40},{"id":"p3","x":0,"y":40}],
"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":40}"#;
const TOP: [&str; 4] = [
    r#"{"faces":["F2.C1","F2.S.e1"],"at":[20,0,40]}"#,
    r#"{"faces":["F2.C1","F2.S.e2"],"at":[40,20,40]}"#,
    r#"{"faces":["F2.C1","F2.S.e3"],"at":[20,40,40]}"#,
    r#"{"faces":["F2.C1","F2.S.e4"],"at":[0,20,40]}"#,
];
const BOT: [&str; 4] = [
    r#"{"faces":["F2.C0","F2.S.e1"],"at":[20,0,0]}"#,
    r#"{"faces":["F2.C0","F2.S.e2"],"at":[40,20,0]}"#,
    r#"{"faces":["F2.C0","F2.S.e3"],"at":[20,40,0]}"#,
    r#"{"faces":["F2.C0","F2.S.e4"],"at":[0,20,0]}"#,
];
const VERT: [&str; 4] = [
    r#"{"faces":["F2.S.e1","F2.S.e4"],"at":[0,0,20]}"#,
    r#"{"faces":["F2.S.e1","F2.S.e2"],"at":[40,0,20]}"#,
    r#"{"faces":["F2.S.e3","F2.S.e2"],"at":[40,40,20]}"#,
    r#"{"faces":["F2.S.e3","F2.S.e4"],"at":[0,40,20]}"#,
];

struct Out {
    body: Option<Body>,
    errs: Vec<String>,
    warns: Vec<String>,
}

fn run(edges: &[&str], extra: &str) -> Out {
    let text = format!(r#"{{"format":"ck-part","version":1,"features":[{BOX},{{"type":"fillet","id":"F3","edges":[{}]{extra}}}]}}"#, edges.join(","));
    let part = Part::parse(&text).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    Out {
        body: br.body,
        errs: res.errors.iter().map(|e| format!("{}: {} {:?}", e.feature, e.error.code, e.error.params)).collect(),
        warns: res.warnings.iter().map(|e| format!("{}: {}", e.feature, e.error.code)).collect(),
    }
}

fn vol(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

/// Box `A` cubed with the four vertical edges and the top rim rounded at radius `r`, ball corners. Exact: below `A - r` the section
/// is the square with rounded corners; above, at height `s` the inset is `r - q` with `q = sqrt(r^2 - s^2)` and the section's area
/// is `c^2 + 4 c q + pi q^2` (`c = A - 2 r`), integrated over `s` in closed form.
fn v_top_vert(r: f64) -> f64 {
    let c = A - 2.0 * r;
    (A - r) * (A * A - (4.0 - PI) * r * r) + c * c * r + PI * c * r * r + 2.0 / 3.0 * PI * r.powi(3)
}

/// Box `A` cubed with all twelve edges rounded at radius `r`.
fn v_all(r: f64) -> f64 {
    let c = A - 2.0 * r;
    c.powi(3) + 6.0 * c * c * r + 3.0 * c * PI * r * r + 4.0 / 3.0 * PI * r.powi(3)
}

/// Sorted face names with their surface kind and radius: equal for identical bodies.
fn sig(b: &Body) -> Vec<String> {
    let mut v: Vec<String> = b
        .face_ids()
        .map(|f| {
            let k = match &b.face(f).surface {
                Surface::Plane { .. } => "plane".to_string(),
                Surface::Cylinder { r, .. } => format!("cyl {r:.9}"),
                Surface::Sphere { r, .. } => format!("sphere {r:.9}"),
                s => s.kind().to_string(),
            };
            format!("{} {k}", b.face_id_str(f))
        })
        .collect();
    v.sort();
    v
}

/// The radii of the sphere and cylinder faces of the body.
fn radii(b: &Body) -> (Vec<f64>, Vec<f64>) {
    let (mut sph, mut cyl) = (vec![], vec![]);
    for f in b.face_ids() {
        match &b.face(f).surface {
            Surface::Sphere { r, .. } => sph.push(*r),
            Surface::Cylinder { r, .. } => cyl.push(*r),
            _ => {}
        }
    }
    (sph, cyl)
}

/// Chord `w` on `edges` against the circular radius `w / sqrt 2` and the closed form `exp`: the same body, the right volume, and
/// `corners` corner balls of the rounds' radius.
fn chord_equals_circular(name: &str, edges: &[&str], w: f64, exp: f64, corners: usize) {
    let rr = w / 2f64.sqrt();
    let ch = run(edges, &format!(r#","radius":{w},"profile":"chord""#));
    let ci = run(edges, &format!(r#","radius":{rr}"#));
    assert!(ch.errs.is_empty() && ci.errs.is_empty(), "{name}: chord {:?} circular {:?}", ch.errs, ci.errs);
    let (bc, bi) = (ch.body.unwrap(), ci.body.unwrap());
    assert!(ck_check::validate(&bc, 1e-6).is_empty(), "{name}: chordal body invalid");
    let (vc, vi) = (vol(&bc), vol(&bi));
    println!("{name}: chord {w} volume {vc:.9}, circular {rr:.6} volume {vi:.9}, closed form {exp:.9}, faces {} / {}", bc.num_faces(), bi.num_faces());
    assert!((vc - vi).abs() <= 1e-9 * vi, "{name}: chord {vc} vs circular {vi}");
    assert!((vc - exp).abs() <= 1e-6 * exp, "{name}: chord {vc} vs closed form {exp}");
    assert_eq!(bc.num_faces(), bi.num_faces(), "{name}: face count");
    assert_eq!(sig(&bc), sig(&bi), "{name}: faces and surfaces");
    let (sph, cyl) = radii(&bc);
    assert_eq!(sph.len(), corners, "{name}: corner balls {sph:?}");
    for r in sph.iter().chain(cyl.iter()) {
        assert!((r - rr).abs() <= 1e-9 * rr, "{name}: a corner or round of radius {r}, the rounds' radius is {rr}");
    }
}

#[test]
fn chord_on_box_top_and_vertical_edges_is_the_circular_round() {
    let e: Vec<&str> = TOP.iter().chain(VERT.iter()).copied().collect();
    chord_equals_circular("top4+vertical4 chord 10", &e, 10.0, v_top_vert(10.0 / 2f64.sqrt()), 4);
    chord_equals_circular("top4+vertical4 chord 4", &e, 4.0, v_top_vert(4.0 / 2f64.sqrt()), 4);
}

#[test]
fn chord_on_all_box_edges_is_the_circular_round() {
    let e: Vec<&str> = TOP.iter().chain(VERT.iter()).chain(BOT.iter()).copied().collect();
    chord_equals_circular("all 12 chord 10", &e, 10.0, v_all(10.0 / 2f64.sqrt()), 8);
    chord_equals_circular("all 12 chord 4", &e, 4.0, v_all(4.0 / 2f64.sqrt()), 8);
}

/// The `fillet.cornerStyle` entry of `blendOptions`.
fn corner_style_entry(b: &Body, picks: &[String]) -> (bool, Option<String>) {
    let msg = ck_json::parse(&format!(r#"{{"type":"blendOptions","tag":"t","kind":"fillet","picks":[{}]}}"#, picks.join(","))).unwrap();
    let r = ck_model::features::blend_options::reply(b, &msg).unwrap();
    let e = r.get("fillet").and_then(|g| g.get("cornerStyle")).unwrap_or_else(|| panic!("no fillet.cornerStyle in {r:?}"));
    (e.get("ok") == Some(&ck_json::Json::Bool(true)), e.get("reason").and_then(|x| x.as_str()).map(str::to_string))
}

#[test]
fn corner_style_option_and_ignored_warning() {
    // a plain box: the corner style does not apply, and asking for smooth builds the same body with a warning
    let e: Vec<&str> = TOP.iter().chain(VERT.iter()).copied().collect();
    let plain = run(&e, r#","radius":5"#);
    let b0 = {
        let text = format!(r#"{{"format":"ck-part","version":1,"features":[{BOX}]}}"#);
        let mut br = Brep::new();
        regen::regen(&Part::parse(&text).unwrap(), &RegenOpts::default(), &mut br);
        br.body
    };
    let picks: Vec<String> = e.iter().map(|s| s.to_string()).collect();
    let (ok, reason) = corner_style_entry(b0.as_ref().unwrap(), &picks);
    assert!(!ok && reason.as_deref().is_some_and(|r| r.starts_with("Corner style applies only")), "box: {ok} {reason:?}");
    let smooth = run(&e, r#","radius":5,"cornerStyle":"smooth""#);
    assert!(smooth.errs.is_empty() && plain.errs.is_empty(), "{:?} {:?}", smooth.errs, plain.errs);
    assert!(smooth.warns.iter().any(|w| w == "F3: cornerStyleIgnored"), "box smooth: {:?}", smooth.warns);
    assert!(!plain.warns.iter().any(|w| w.contains("cornerStyleIgnored")), "box mitre: {:?}", plain.warns);
    let (bs, bp) = (smooth.body.unwrap(), plain.body.unwrap());
    assert_eq!(vol(&bs).to_bits(), vol(&bp).to_bits(), "the warning changes nothing");
    assert_eq!(sig(&bs), sig(&bp));

    // the rim of a D (a spline and a line, two sharp convex corners): the smooth corner applies, no warning
    use spline_corner_support::{d_shape, doc, regen_doc, rim_picks};
    let sh = d_shape("D", 60.0, 18.0, 8);
    let (d0, _) = regen_doc(&doc(&sh, ""));
    let d0 = d0.unwrap();
    let rim = rim_picks(&d0, "F2.C1", None);
    let (ok, reason) = corner_style_entry(&d0, &rim);
    assert!(ok && reason.is_none(), "D rim: {ok} {reason:?}");
    let text = doc(&sh, &format!(r#",{{"id":"F3","type":"fillet","radius":2,"edges":[{}],"cornerStyle":"smooth"}}"#, rim.join(",")));
    let mut br = Brep::new();
    let res = regen::regen(&Part::parse(&text).unwrap(), &RegenOpts::default(), &mut br);
    assert!(res.errors.is_empty(), "{:?}", res.errors.iter().map(|e| e.error.code.clone()).collect::<Vec<_>>());
    assert!(br.body.is_some());
    assert!(!res.warnings.iter().any(|w| w.error.code == "cornerStyleIgnored"), "D rim smooth warned");
}

// ---- rounds of different radii at a corner: rim 30 and vertical edges 10 on a box 100 x 100 x h (per-pick radius)

fn tall_box(h: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"p0","x":0,"y":0}},{{"id":"p1","x":100,"y":0}},{{"id":"p2","x":100,"y":100}},{{"id":"p3","x":0,"y":100}}],"entities":[{{"type":"line","id":"e1","p1":"p0","p2":"p1"}},{{"type":"line","id":"e2","p1":"p1","p2":"p2"}},{{"type":"line","id":"e3","p1":"p2","p2":"p3"}},{{"type":"line","id":"e4","p1":"p3","p2":"p0"}}],"constraints":[]}},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{h}}}"#
    )
}

/// Rim (top four edges) at `rt`, the four vertical edges at `rv`, each pick with its own radius.
fn unequal(h: f64, rt: f64, rv: f64, extra: &str) -> Out {
    let z = h / 2.0;
    let picks = [
        format!(r#"{{"faces":["F2.C1","F2.S.e1"],"at":[50,0,{h}],"radius":{rt}}}"#),
        format!(r#"{{"faces":["F2.C1","F2.S.e2"],"at":[100,50,{h}],"radius":{rt}}}"#),
        format!(r#"{{"faces":["F2.C1","F2.S.e3"],"at":[50,100,{h}],"radius":{rt}}}"#),
        format!(r#"{{"faces":["F2.C1","F2.S.e4"],"at":[0,50,{h}],"radius":{rt}}}"#),
        format!(r#"{{"faces":["F2.S.e1","F2.S.e4"],"at":[0,0,{z}],"radius":{rv}}}"#),
        format!(r#"{{"faces":["F2.S.e1","F2.S.e2"],"at":[100,0,{z}],"radius":{rv}}}"#),
        format!(r#"{{"faces":["F2.S.e3","F2.S.e2"],"at":[100,100,{z}],"radius":{rv}}}"#),
        format!(r#"{{"faces":["F2.S.e3","F2.S.e4"],"at":[0,100,{z}],"radius":{rv}}}"#),
    ];
    let text = format!(r#"{{"format":"ck-part","version":1,"features":[{},{{"type":"fillet","id":"F3","radius":{rt},"edges":[{}]{extra}}}]}}"#, tall_box(h), picks.join(","));
    let mut br = Brep::new();
    let res = regen::regen(&Part::parse(&text).unwrap(), &RegenOpts::default(), &mut br);
    Out {
        body: br.body,
        errs: res.errors.iter().map(|e| format!("{}: {} {:?}", e.feature, e.error.code, e.error.params)).collect(),
        warns: res.warnings.iter().map(|e| format!("{}: {}", e.feature, e.error.code)).collect(),
    }
}

/// Volume of the box 100 x 100 x `h` whose rim (radius `rt`) and vertical edges (radius `rv <= rt`) are rounded and cross each
/// other in a mitre at the corners: the box less the three grooves at each corner, i.e. the intersection of the box with the
/// rim rounded and the box with the vertical edges rounded. At height `z` the rim insets the section by `d` (0 below `h - rt`),
/// and each corner of the inset square loses the part of the `rv` corner square outside the vertical round's circle. Integrated
/// over the rim's section angle (smooth pieces, Simpson), independent of the construction.
fn mitre_volume(h: f64, rt: f64, rv: f64) -> f64 {
    let a = 100.0;
    let f = |u: f64| 0.5 * (u * (rv * rv - u * u).max(0.0).sqrt() + rv * rv * (u / rv).clamp(-1.0, 1.0).asin());
    // the part of the corner square [d, rv]^2 (from the vertical round's axis) outside its circle
    let outside = |d: f64| -> f64 {
        if d >= rv {
            return 0.0;
        }
        let s = rv - d;
        let us = (rv * rv - s * s).sqrt();
        let disk = if us >= s { s * s } else { s * us + f(s) - f(us) };
        s * s - disk
    };
    let area = |d: f64| (a - 2.0 * d).powi(2) - 4.0 * outside(d);
    let simpson = |t0: f64, t1: f64| {
        let n = 20_000;
        let hh = (t1 - t0) / n as f64;
        let g = |t: f64| area(rt * (1.0 - t.cos())) * rt * t.cos();
        let mut s = g(t0) + g(t1);
        for i in 1..n {
            s += if i % 2 == 1 { 4.0 } else { 2.0 } * g(t0 + i as f64 * hh);
        }
        s * hh / 3.0
    };
    let k1 = (1.0 - (rv - rv / 2f64.sqrt()) / rt).acos();
    let k2 = (1.0 - rv / rt).max(-1.0).acos();
    (h - rt) * area(0.0) + simpson(0.0, k1) + simpson(k1, k2) + simpson(k2, PI / 2.0)
}

/// The largest angle (degrees) between the normals of the two faces across any edge between two faces of the fillet.
fn max_crease(b: &Body) -> f64 {
    let mut worst = 0.0f64;
    for e in b.edge_ids() {
        let cs = b.edge_coedges(e);
        if cs.len() != 2 || !cs.iter().all(|&c| b.face_id_str(b.coedge_face(c)).starts_with("F3.")) {
            continue;
        }
        let ed = b.edge(e);
        for i in 1..30 {
            let t = ed.t0 + (ed.t1 - ed.t0) * i as f64 / 30.0;
            let n: Vec<_> = cs
                .iter()
                .filter_map(|&c| {
                    let uv = b.coedge(c).pcurve.as_ref()?.eval(t);
                    Some(b.outward_normal(b.coedge_face(c), uv.x, uv.y).normalize())
                })
                .collect();
            if n.len() == 2 {
                worst = worst.max(n[0].dot(n[1]).clamp(-1.0, 1.0).acos().to_degrees());
            }
        }
    }
    worst
}

#[test]
fn rim_30_and_vertical_10_without_room_for_a_patch_cross_in_a_clean_mitre() {
    // the vertical edges (60) are too short for the tangent corner patch of radii 30 / 10: the rounds cross in a mitre (and
    // the feature warns cornerNotTangent). Before, the vertical rounds ended at z = 41 on a flat end and left a step at each
    // corner (+3.925 mm^3 in all)
    let o = unequal(60.0, 30.0, 10.0, "");
    assert!(o.errs.is_empty(), "{:?}", o.errs);
    assert!(o.warns.iter().any(|w| w == "F3: cornerNotTangent"), "{:?}", o.warns);
    let b = o.body.unwrap();
    assert!(ck_check::validate(&b, 1e-6).is_empty(), "invalid");
    let names: Vec<String> = b.face_ids().map(|f| b.face_id_str(f)).collect();
    assert!(!names.iter().any(|n| n.starts_with("F3.C")), "a flat end of a round is left in the body: {names:?}");
    assert_eq!(b.num_faces(), 14, "{names:?}");
    let (v, exp) = (vol(&b), mitre_volume(60.0, 30.0, 10.0));
    println!("10/30 h 60: volume {v:.6}, mitre closed form {exp:.6}");
    assert!((v - exp).abs() <= 1e-9 * exp, "volume {v} vs the mitre {exp}");
    // the corner style does not apply: the same body, with the warning
    let s = unequal(60.0, 30.0, 10.0, r#","cornerStyle":"smooth""#);
    assert!(s.errs.is_empty() && s.warns.iter().any(|w| w == "F3: cornerStyleIgnored"), "{:?} {:?}", s.errs, s.warns);
    assert_eq!(vol(&s.body.unwrap()).to_bits(), v.to_bits());
}

#[test]
fn rim_30_and_vertical_10_with_room_get_the_tangent_patch() {
    // vertical edges 120 long: the G1 setback patch fits; tangent to the rounds, removing more than the mitre
    let o = unequal(120.0, 30.0, 10.0, "");
    assert!(o.errs.is_empty(), "{:?}", o.errs);
    let b = o.body.unwrap();
    assert!(ck_check::validate(&b, 1e-6).is_empty(), "invalid");
    let patches = b.face_ids().filter(|&f| b.face_id_str(f).starts_with("F3.V")).count();
    assert_eq!(patches, 12, "three patch pieces at each of the four corners");
    let crease = max_crease(&b);
    let (v, m) = (vol(&b), mitre_volume(120.0, 30.0, 10.0));
    println!("10/30 h 120: volume {v:.6}, mitre {m:.6}, largest normal jump between fillet faces {crease:.5} deg");
    assert!(crease < 0.01, "a crease of {crease} degrees between faces of the fillet");
    assert!(v < m && v > m - 4.0 * 31.5f64.powi(3), "volume {v} against the mitre {m}");
}
