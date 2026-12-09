//! The closed-ring fillet matrix: fillets on a closed ring of edges (the rim of a boss or base, the concave junction where a boss
//! wall meets the base top) for boss outlines of several kinds, sizes, and built directly or after a boolean. Each row records the
//! outcome (built, or the refusal code), the blend path that took it (`ck_ops::blend::dispatch`), and for a build its validity
//! and volume change. A row that is refused today is pinned as a refusal with a comment saying why; it is the to-do list for the
//! general closed-ring fillet: when that lands the row flips to a build and the assertion here fails, naming the case.
//! `MATRIX_PRINT=1 cargo test ... -- --nocapture` prints the table.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_ops::blend::{path_log, reset_path_log, BlendPath};
use ck_topo::body::Body;

fn run(feats: &str) -> (Option<Body>, Vec<String>) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{feats}]}}"#);
    let part = Part::parse(&src).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    (br.body, res.errors.iter().map(|e| e.error.code.to_string()).collect())
}

const TOP: &str = r#"{"kind":"std","id":"top"}"#;
const FACE1: &str = r#"{"kind":"face","id":"E1.C1"}"#;
const FACE2: &str = r#"{"kind":"face","id":"E2.C1"}"#;

// outlines, all centred on (cx, cy)
fn spline(id: &str, plane: &str, cx: f64, cy: f64, k: f64) -> String {
    let pts = [[48.0, 0.0], [35.0, 20.0], [0.0, 27.0], [-30.0, 20.0], [-47.0, 0.0], [-30.0, -20.0], [0.0, -27.0], [35.0, -20.0]];
    let points: Vec<String> = pts.iter().enumerate().map(|(i, p)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, cx + k * p[0], cy + k * p[1])).collect();
    let ids: Vec<String> = (0..pts.len()).map(|i| format!(r#""p{i}""#)).collect();
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{plane},"constraints":[],"points":[{}],"entities":[{{"type":"spline","id":"e1","pts":[{}],"closed":true}}]}}"#,
        points.join(","),
        ids.join(",")
    )
}
fn circle(id: &str, plane: &str, cx: f64, cy: f64, r: f64) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"constraints":[],"points":[{{"id":"c","x":{cx},"y":{cy}}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}]}}"#)
}
fn ellipse(id: &str, plane: &str, cx: f64, cy: f64, a: f64, b: f64) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"constraints":[],"points":[{{"id":"O","x":{cx},"y":{cy}}},{{"id":"Q","x":{},"y":{cy}}}],"entities":[{{"id":"e1","type":"ellipse","c":"O","p":"Q","r":{b}}}]}}"#, cx + a)
}
fn rrect(id: &str, plane: &str, cx: f64, cy: f64, hw: f64, hh: f64, r: f64) -> String {
    let (x0, x1, y0, y1) = (cx - hw, cx + hw, cy - hh, cy + hh);
    let pts = [
        ("a", x0 + r, y0), ("b", x1 - r, y0), ("c", x1, y0 + r), ("d", x1, y1 - r), ("e", x1 - r, y1), ("f", x0 + r, y1), ("g", x0, y1 - r), ("h", x0, y0 + r),
        ("k1", x1 - r, y0 + r), ("k2", x1 - r, y1 - r), ("k3", x0 + r, y1 - r), ("k4", x0 + r, y0 + r),
    ];
    let p: Vec<String> = pts.iter().map(|(n, x, y)| format!(r#"{{"id":"{n}","x":{x},"y":{y}}}"#)).collect();
    let ents = [
        ("line", "l1", "a", "b", ""), ("arc", "a1", "b", "c", "k1"), ("line", "l2", "c", "d", ""), ("arc", "a2", "d", "e", "k2"),
        ("line", "l3", "e", "f", ""), ("arc", "a3", "f", "g", "k3"), ("line", "l4", "g", "h", ""), ("arc", "a4", "h", "a", "k4"),
    ];
    let e: Vec<String> = ents
        .iter()
        .map(|(t, id, p1, p2, c)| if *t == "line" { format!(r#"{{"type":"line","id":"{id}","p1":"{p1}","p2":"{p2}"}}"#) } else { format!(r#"{{"type":"arc","id":"{id}","c":"{c}","p1":"{p1}","p2":"{p2}"}}"#) })
        .collect();
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"constraints":[],"points":[{}],"entities":[{}]}}"#, p.join(","), e.join(","))
}
fn rect(id: &str, plane: &str, x0: f64, y0: f64, x1: f64, y1: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{plane},"constraints":[],"points":[{{"id":"a","x":{x0},"y":{y0}}},{{"id":"b","x":{x1},"y":{y0}}},{{"id":"c","x":{x1},"y":{y1}}},{{"id":"d","x":{x0},"y":{y1}}}],"entities":[{{"type":"line","id":"l1","p1":"a","p2":"b"}},{{"type":"line","id":"l2","p1":"b","p2":"c"}},{{"type":"line","id":"l3","p1":"c","p2":"d"}},{{"type":"line","id":"l4","p1":"d","p2":"a"}}]}}"#
    )
}
fn ext(id: &str, sk: &str, d: f64) -> String {
    ext_op(id, sk, d, "add")
}
fn ext_op(id: &str, sk: &str, d: f64, op: &str) -> String {
    format!(r#"{{"type":"extrude","id":"{id}","op":"{op}","sketch":"{sk}","end":"blind","depth":{d}}}"#)
}
/// A smooth open spline closed by a straight line: an outline with two corners.
fn spline_line(id: &str, plane: &str, cx: f64, cy: f64) -> String {
    let pts = [[-20.0, -10.0], [-10.0, 8.0], [0.0, 12.0], [12.0, 6.0], [20.0, -10.0]];
    let points: Vec<String> = pts.iter().enumerate().map(|(i, p)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, cx + p[0], cy + p[1])).collect();
    let ids: Vec<String> = (0..pts.len()).map(|i| format!(r#""p{i}""#)).collect();
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{plane},"constraints":[],"points":[{}],"entities":[{{"type":"spline","id":"e1","pts":[{}]}},{{"type":"line","id":"e2","p1":"p4","p2":"p0"}}]}}"#,
        points.join(","),
        ids.join(",")
    )
}

/// A base (20 mm) under a boss (10 mm) from the sketch `boss`, plus an optional second boss (6 mm) from `boss2` on the first.
fn stack(base: &str, boss: &str, boss2: Option<&str>) -> String {
    let mut s = format!("{base},{},{boss},{}", ext("E1", "S1", 20.0), ext("E2", "S2", 10.0));
    if let Some(b2) = boss2 {
        s += &format!(",{b2},{}", ext("E3", "S3", 6.0));
    }
    s
}

/// The edges between the face `a` and the faces whose name starts with `wall`.
fn ring(b: &Body, a: &str, wall: &str) -> Vec<String> {
    let fa = b.find_face(a).unwrap_or_else(|| panic!("no face {a}"));
    let mut out = vec![];
    for e in b.edge_ids() {
        let fs = b.edge_faces(e);
        if fs.len() != 2 || !fs.contains(&fa) {
            continue;
        }
        let other = if fs[0] == fa { fs[1] } else { fs[0] };
        if !wall.split('|').any(|w| b.face_id_str(other).starts_with(w)) {
            continue;
        }
        let p = b.vertex(b.edge(e).v0).p;
        out.push(format!(r#"{{"faces":["{}","{}"],"at":[{:.9},{:.9},{:.9}]}}"#, b.face_id_str(fs[0]), b.face_id_str(fs[1]), p.x, p.y, p.z));
    }
    out
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Expect {
    /// builds, valid, on this path
    Ok(BlendPath),
    /// refused with this code, the last path tried being this one
    Refused(&'static str, BlendPath),
}

struct Case {
    name: &'static str,
    feats: String,
    /// the face and the wall-name prefix of the ring picked
    ring: (&'static str, &'static str),
    size: f64,
    chamfer: bool,
    expect: Expect,
    /// why a refusal is expected (and what flips it)
    why: &'static str,
}

#[derive(Debug)]
struct Outcome {
    built: bool,
    code: String,
    path: Option<BlendPath>,
    valid: bool,
    dvol: f64,
}

fn vol(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

fn outcome(c: &Case) -> Outcome {
    let (b0, e0) = run(&c.feats);
    assert!(e0.is_empty(), "{}: the base does not build: {e0:?}", c.name);
    let b0 = b0.unwrap();
    let picks = ring(&b0, c.ring.0, c.ring.1);
    assert!(!picks.is_empty(), "{}: no ring edges between {} and {}*", c.name, c.ring.0, c.ring.1);
    let kind = if c.chamfer { r#""type":"chamfer","distance""# } else { r#""type":"fillet","radius""# };
    let feats = format!(r#"{},{{"id":"FX",{kind}:{},"edges":[{}]}}"#, c.feats, c.size, picks.join(","));
    reset_path_log();
    let (b, errs) = run(&feats);
    let path = path_log().first().and_then(|t| t.chosen);
    match b {
        Some(b) if errs.is_empty() => {
            let issues = ck_check::validate(&b, ck_model::features::TOL);
            Outcome { built: true, code: String::new(), path, valid: issues.is_empty(), dvol: vol(&b) - vol(&b0) }
        }
        _ => Outcome { built: false, code: errs.first().cloned().unwrap_or_else(|| "none".into()), path, valid: false, dvol: 0.0 },
    }
}

fn cases() -> Vec<Case> {
    use BlendPath::*;
    let box_base = rect("S1", TOP, 0.0, 0.0, 100.0, 80.0);
    let sp_base = {
        let pts = [[50.0, 0.0], [35.0, 22.0], [0.0, 30.0], [-30.0, 22.0], [-50.0, 0.0], [-30.0, -22.0], [0.0, -30.0], [35.0, -22.0]];
        let points: Vec<String> = pts.iter().enumerate().map(|(i, p)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, p[0], p[1])).collect();
        let ids: Vec<String> = (0..pts.len()).map(|i| format!(r#""p{i}""#)).collect();
        format!(r#"{{"type":"sketch","id":"S1","plane":{TOP},"constraints":[],"points":[{}],"entities":[{{"type":"spline","id":"e1","pts":[{}],"closed":true}}]}}"#, points.join(","), ids.join(","))
    };
    let mut v = vec![];
    let mut add = |name, feats: String, ring, size, expect, why| v.push(Case { name, feats, ring, size, chamfer: false, expect, why });
    // spline boss on a spline base (the boss-fillet owner's case), the junction (concave) and the boss's top rim
    let sps = stack(&sp_base, &spline("S2", FACE1, 0.0, 0.0, 1.0), None);
    add("spline boss/spline base: junction r0.5", sps.clone(), ("E1.C1", "E2.S"), 0.5, Expect::Ok(SplineRim), "");
    add("spline boss/spline base: junction r1.5", sps.clone(), ("E1.C1", "E2.S"), 1.5, Expect::Ok(SplineRim), "");
    add("spline boss/spline base: junction r3 (wider than the 2 mm margin)", sps.clone(), ("E1.C1", "E2.S"), 3.0, Expect::Refused("blendTooLarge", SplineRim), "the round would run off the base top: refused with the size that fits");
    add("spline boss/spline base: boss rim r1", sps.clone(), ("E2.C1", "E2.S"), 1.0, Expect::Ok(SplineRim), "");
    add("spline boss/spline base: boss rim r9 (boss 10 mm tall)", sps.clone(), ("E2.C1", "E2.S"), 9.0, Expect::Ok(SplineRim), "");
    add("spline base alone: top rim r1 (direct)", format!("{sp_base},{}", ext("E1", "S1", 20.0)), ("E1.C1", "E1.S"), 1.0, Expect::Ok(SplineRim), "");
    add("spline base alone: top rim r8 (direct, large)", format!("{sp_base},{}", ext("E1", "S1", 20.0)), ("E1.C1", "E1.S"), 8.0, Expect::Ok(SplineRim), "");
    // spline boss on a box base
    let spb = stack(&box_base, &spline("S2", FACE1, 50.0, 40.0, 1.0), None);
    add("spline boss/box base: junction r1", spb.clone(), ("E1.C1", "E2.S"), 1.0, Expect::Ok(SplineRim), "");
    add("spline boss/box base: boss rim r1", spb.clone(), ("E2.C1", "E2.S"), 1.0, Expect::Ok(SplineRim), "");
    // circle boss
    let cb = stack(&box_base, &circle("S2", FACE1, 50.0, 40.0, 15.0), None);
    add("circle boss/box base: junction r1", cb.clone(), ("E1.C1", "E2.S"), 1.0, Expect::Ok(Analytic), "");
    add("circle boss/box base: junction r3", cb.clone(), ("E1.C1", "E2.S"), 3.0, Expect::Ok(Analytic), "");
    add("circle boss/box base: boss rim r1", cb.clone(), ("E2.C1", "E2.S"), 1.0, Expect::Ok(Analytic), "");
    add("circle boss/box base: boss rim r9", cb.clone(), ("E2.C1", "E2.S"), 9.0, Expect::Ok(Analytic), "");
    // rounded-rect boss
    let rb = stack(&box_base, &rrect("S2", FACE1, 50.0, 40.0, 20.0, 12.0, 5.0), None);
    add("rounded-rect boss/box base: junction r1", rb.clone(), ("E1.C1", "E2.S"), 1.0, Expect::Ok(Analytic), "");
    add("rounded-rect boss/box base: boss rim r1", rb.clone(), ("E2.C1", "E2.S"), 1.0, Expect::Ok(Analytic), "");
    add("rounded-rect boss/box base: boss rim r4", rb.clone(), ("E2.C1", "E2.S"), 4.0, Expect::Ok(Analytic), "");
    // ellipse boss
    let eb = stack(&box_base, &ellipse("S2", FACE1, 50.0, 40.0, 25.0, 15.0), None);
    // (the rim builder takes an ellipse on an extruded ellipse wall since lift3; the volumes are checked against the tube formula
    // in `ellipse_boss_rings_by_the_tube_formula`)
    add("ellipse boss/box base: junction r1", eb.clone(), ("E1.C1", "E2.S"), 1.0, Expect::Ok(SplineRim), "");
    add("ellipse boss/box base: boss rim r1", eb.clone(), ("E2.C1", "E2.S"), 1.0, Expect::Ok(SplineRim), "");
    // boss on a boss (spline on spline on spline)
    let bb = stack(&sp_base, &spline("S2", FACE1, 0.0, 0.0, 1.0), Some(&spline("S3", FACE2, 0.0, 0.0, 0.8)));
    add("boss on a boss (spline): top boss rim r1", bb.clone(), ("E3.C1", "E3.S"), 1.0, Expect::Ok(SplineRim), "");
    add("boss on a boss (spline): upper junction r1", bb.clone(), ("E2.C1", "E3.S"), 1.0, Expect::Ok(SplineRim), "");
    add("boss on a boss (spline): lower junction r1", bb.clone(), ("E1.C1", "E2.S"), 1.0, Expect::Ok(SplineRim), "");
    // circle boss on a circle boss on a box
    let cc = stack(&box_base, &circle("S2", FACE1, 50.0, 40.0, 25.0), Some(&circle("S3", FACE2, 50.0, 40.0, 12.0)));
    add("boss on a boss (circle): upper junction r1", cc.clone(), ("E2.C1", "E3.S"), 1.0, Expect::Ok(Analytic), "");
    // a tapered boss (extrude with a draft angle): the wall is not a straight extrusion any more
    let taper = |sk: &str| format!("{box_base},{},{sk},{}", ext("E1", "S1", 20.0), ext("E2", "S2", 10.0).replace(r#""depth""#, r#""draft":3,"depth""#));
    let cone = taper(&circle("S2", FACE1, 50.0, 40.0, 15.0));
    add("tapered circle boss (cone): junction r1", cone.clone(), ("E1.C1", "E2.S"), 1.0, Expect::Ok(Analytic), "");
    add("tapered circle boss (cone): boss rim r1", cone.clone(), ("E2.C1", "E2.S"), 1.0, Expect::Ok(Analytic), "");
    // (a tapered spline boss cannot be built: extrude refuses a draft angle on a spline outline, draftUnsupported)
    // an outline with two corners (an open spline closed by a line)
    let sl = stack(&box_base, &spline_line("S2", FACE1, 50.0, 40.0), None);
    add("spline+line boss (two corners): boss rim r1", sl.clone(), ("E2.C1", "E2.S"), 1.0, Expect::Ok(SplineRim), "");
    // the junction ring of that outline: the in-place builder refuses it at once (the corner patch of a concave edge is not built);
    // before that refusal the general path spent minutes in the join of its tool with the body, at every size (see the timing test)
    add("spline+line boss (two corners): junction r1", sl.clone(), ("E1.C1", "E2.S"), 1.0, Expect::Refused("blendUnsupported", SplineRim), "a concave edge with a sharp corner in its ring has no corner patch: refused with the reason; flips when the corner is built");
    // two overlapping circle bosses: the junction ring has two sharp re-entrant corners
    let two = format!("{},{},{},{},{}", box_base, ext("E1", "S1", 20.0), circle("S2", FACE1, 40.0, 40.0, 15.0), ext("E2", "S2", 10.0), format!("{},{}", circle("S3", FACE1, 58.0, 40.0, 15.0), ext("E3", "S3", 10.0)));
    add("two overlapping circle bosses: junction r1", two.clone(), ("E1.C1", "E2.S|E3.S"), 1.0, Expect::Ok(Analytic), "");
    // a spline pocket: the rim at the top (convex) and the floor ring (concave)
    let pocket = format!("{},{},{},{}", box_base, ext("E1", "S1", 20.0), spline("S2", FACE1, 50.0, 40.0, 0.5), ext_op("E2", "S2", 8.0, "cut"));
    add("spline pocket: top rim r1", pocket.clone(), ("E1.C1", "E2.S"), 1.0, Expect::Ok(SplineRim), "");
    // a through hole in a spline boss: the rim of the hole
    let holed = format!("{spb},{},{}", circle("S3", FACE2, 50.0, 40.0, 6.0), ext_op("E3", "S3", 10.0, "cut"));
    add("spline boss with a hole: hole rim r1", holed.clone(), ("E2.C1", "E3.S"), 1.0, Expect::Ok(Analytic), "");
    // sizes: tiny, and taller than the boss
    add("circle boss/box base: junction r0.05", cb.clone(), ("E1.C1", "E2.S"), 0.05, Expect::Ok(Analytic), "");
    add("circle boss/box base: junction r12 (boss 10 mm tall)", cb.clone(), ("E1.C1", "E2.S"), 12.0, Expect::Ok(Analytic), "");
    add("spline boss/box base: junction r12 (boss 10 mm tall)", spb.clone(), ("E1.C1", "E2.S"), 12.0, Expect::Refused("blendTooLarge", SplineRim), "the spline builder refuses a size above the wall height, with the size that fits (a circle boss at r12 builds on the analytic path: the two builders differ here)");
    add("spline boss/box base: boss rim r12 (boss 10 mm tall)", spb.clone(), ("E2.C1", "E2.S"), 12.0, Expect::Refused("blendTooLarge", SplineRim), "the round would be taller than the 10 mm wall: refused with the size that fits");
    // path disagreement survey (a round the other builders take where the spline rim builder refuses, or the reverse): pinned so
    // that a change on either side shows by name. The circle boss builds at every size below, past the wall height too; the ellipse
    // boss, now on the rim builder, is refused past the wall height as the spline boss is
    add("ellipse boss/box base: junction r3", eb.clone(), ("E1.C1", "E2.S"), 3.0, Expect::Ok(SplineRim), "");
    add("ellipse boss/box base: junction r12 (boss 10 mm tall)", eb.clone(), ("E1.C1", "E2.S"), 12.0, Expect::Refused("blendTooLarge", SplineRim), "the rim builder refuses a round taller than the 10 mm wall, with the size that fits (it was built on the free-form path before lift3, unchecked)");
    add("circle boss/box base: boss rim r12 (boss 10 mm tall)", cb.clone(), ("E2.C1", "E2.S"), 12.0, Expect::Ok(Analytic), "");
    add("rounded-rect boss/box base: junction r12 (boss 10 mm tall)", rb.clone(), ("E1.C1", "E2.S"), 12.0, Expect::Ok(Analytic), "");
    add("rounded-rect boss/box base: boss rim r12 (boss 10 mm tall)", rb.clone(), ("E2.C1", "E2.S"), 12.0, Expect::Refused("blendOverflow", Analytic), "the round is taller than the wall and wider than the boss: the analytic builder refuses it");
    add("spline boss/box base: boss rim r5", spb.clone(), ("E2.C1", "E2.S"), 5.0, Expect::Ok(SplineRim), "");
    // (the spline boss on the box base sits 2 mm from the base edge: a junction round of 3 mm or more runs off the base top, so
    // the spline rim refuses it, as the matrix row at r3 on the spline base does; the circle boss has a wide margin, so no disagreement)
    add("spline boss/box base: junction r3 (wider than the 2 mm margin)", spb.clone(), ("E1.C1", "E2.S"), 3.0, Expect::Refused("blendFailed", SplineRim), "the round runs off the base top (the boss is 2 mm from the base edge); the free-form builder cannot take the ring either (its chain is open at the wall seams)");
    // a reflex corner in the outline (an L-shaped outline with a spline edge; FreeCAD issue 34509 has the same layout): the
    // spline rim builder declines ("reflex corner"), and the free-form builder's result fails the validity gate
    let l_outline = {
        let pts = [("a", 0.0, 0.0), ("b", 60.0, 0.0), ("c", 60.0, 40.0), ("d", 35.0, 40.0), ("e", 35.0, 20.0), ("f", 0.0, 20.0), ("m1", 20.0, -6.0), ("m2", 40.0, -6.0)];
        let p: Vec<String> = pts.iter().map(|(n, x, y)| format!(r#"{{"id":"{n}","x":{x},"y":{y}}}"#)).collect();
        format!(r#"{{"type":"sketch","id":"S1","plane":{TOP},"constraints":[],"points":[{}],"entities":[{{"type":"spline","id":"e1","pts":["a","m1","m2","b"]}},{{"type":"line","id":"l2","p1":"b","p2":"c"}},{{"type":"line","id":"l3","p1":"c","p2":"d"}},{{"type":"line","id":"l4","p1":"d","p2":"e"}},{{"type":"line","id":"l5","p1":"e","p2":"f"}},{{"type":"line","id":"l6","p1":"f","p2":"a"}}]}}"#, p.join(","))
    };
    let lb = format!("{l_outline},{}", ext("E1", "S1", 20.0));
    add("reflex corner (L outline with a spline edge): top rim r1", lb.clone(), ("E1.C1", "E1.S"), 1.0, Expect::Refused("blendResultInvalid", Freeform), "the reflex corner (spline_rim declines it) is not built by the general path either: the two rim strips overlap at the corner; flips when the reflex corner is built (docs/blend-reflex-spline-ring.md)");
    v.push(Case { name: "spline boss/spline base: junction chamfer 1", feats: sps.clone(), ring: ("E1.C1", "E2.S"), size: 1.0, chamfer: true, expect: Expect::Ok(SplineRim), why: "" });
    v
}

#[test]
fn closed_ring_matrix() {
    let print = std::env::var_os("MATRIX_PRINT").is_some();
    let mut bad = vec![];
    let only = std::env::var("MATRIX_ONLY").ok();
    for c in cases() {
        if only.as_deref().is_some_and(|f| !c.name.contains(f)) {
            continue;
        }
        let t0 = std::time::Instant::now();
        if print {
            eprintln!("MATRIX start {}", c.name);
        }
        let o = outcome(&c);
        if print {
            eprintln!("MATRIX time {:.1}s", t0.elapsed().as_secs_f64());
        }
        if print {
            eprintln!("MATRIX | {} | {} | {} | path={} | valid={} | dvol={:.3}", c.name, if o.built { "ok" } else { "refused" }, o.code, o.path.map_or("-", BlendPath::name), o.valid, o.dvol);
        }
        match c.expect {
            Expect::Ok(p) => {
                if !o.built || !o.valid || o.path != Some(p) {
                    bad.push(format!("{}: expected a valid build on {p:?}, got {o:?}", c.name));
                } else if c.name.contains("junction") && o.dvol <= 0.0 || !c.name.contains("junction") && o.dvol >= 0.0 {
                    bad.push(format!("{}: the volume change {:.3} has the wrong sign", c.name, o.dvol));
                }
            }
            Expect::Refused(code, p) => {
                if o.built || o.code != code || o.path != Some(p) {
                    bad.push(format!("{}: expected a refusal {code} on {p:?} ({}), got {o:?}: this is a case the general fix flips if it now builds", c.name, c.why));
                }
            }
        }
    }
    assert!(bad.is_empty(), "{:#?}", bad);
}

/// The junction ring of an outline with sharp corners (an open spline closed by a line) must answer fast: with a refusal that
/// says why, and no size search (the detail names the corner patch). Run on a thread so a hang shows as a failed wait.
#[test]
fn sharp_corner_junction_refuses_fast() {
    let box_base = rect("S1", TOP, 0.0, 0.0, 100.0, 80.0);
    let sl = stack(&box_base, &spline_line("S2", FACE1, 50.0, 40.0), None);
    let feats = sl.clone();
    let (tx, rx) = std::sync::mpsc::channel();
    let t0 = std::time::Instant::now();
    std::thread::Builder::new()
        .stack_size(64 << 20)
        .spawn(move || {
            let (b0, _) = run(&feats);
            let picks = ring(&b0.unwrap(), "E1.C1", "E2.S");
            let src = format!(r#"{feats},{{"id":"FX","type":"fillet","radius":1,"edges":[{}]}}"#, picks.join(","));
            let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{src}]}}"#)).unwrap();
            let mut br = Brep::new();
            let res = regen::regen(&part, &RegenOpts::default(), &mut br);
            let _ = tx.send(res.errors.first().map(|e| (e.error.code.to_string(), format!("{:?}", e.error))));
        })
        .unwrap();
    let got = rx.recv_timeout(std::time::Duration::from_secs(10)).expect("no answer in 10 s");
    let secs = t0.elapsed().as_secs_f64();
    let (code, text) = got.expect("the fillet was expected to be refused");
    eprintln!("SHARP {secs:.2}s {code} {text}");
    assert_eq!(code, "blendUnsupported");
    assert!(text.contains("sharp corner in the outline"), "{text}");
    assert!(!text.contains("maxSize"), "no size is offered for a corner that no size fixes: {text}");
}

/// The ellipse boss (semi-axes 25 and 15) rounded on the rim builder, against the tube formula worked out by hand: a section of area
/// `A = r^2 (1 - pi/4)` and first moment `m = r^3 (5/6 - pi/4)` about the wall swept along the ellipse (perimeter `L`, by the
/// midpoint rule, which converges geometrically on the periodic integrand) changes the volume by `A L - 2 pi m` inside the outline
/// (the boss's top rim, taken away) and by `A L + 2 pi m` outside it (the junction with the base top, added).
#[test]
fn ellipse_boss_rings_by_the_tube_formula() {
    use std::f64::consts::PI;
    let n = 200_000;
    let l = (0..n).map(|k| {
        let t = 2.0 * PI * (k as f64 + 0.5) / n as f64;
        (625.0 * t.sin().powi(2) + 225.0 * t.cos().powi(2)).sqrt()
    }).sum::<f64>() * 2.0 * PI / n as f64;
    // L = 127.634994317, so: junction r1 +27.691889751, boss rim r1 -27.089518640, junction r3 +254.648347753
    let tube = |r: f64, outside: bool| {
        let (a, m) = (r * r * (1.0 - PI / 4.0), r.powi(3) * (5.0 / 6.0 - PI / 4.0));
        if outside { a * l + 2.0 * PI * m } else { -(a * l - 2.0 * PI * m) }
    };
    let want = [("ellipse boss/box base: junction r1", tube(1.0, true)), ("ellipse boss/box base: boss rim r1", tube(1.0, false)), ("ellipse boss/box base: junction r3", tube(3.0, true))];
    let all = cases();
    for (name, w) in want {
        let c = all.iter().find(|c| c.name == name).unwrap();
        let o = outcome(c);
        assert!(o.built && o.valid, "{name}: {o:?}");
        assert!((o.dvol - w).abs() < 1e-6 * w.abs(), "{name}: volume change {} vs {w} by the tube formula (off {:.3e})", o.dvol, o.dvol - w);
    }
}
