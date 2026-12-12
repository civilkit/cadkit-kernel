//! Loft along curve features (crates/ck-model/src/features/loft.rs, ck-ops `loft::centre`): `centreLine {curve}` (a
//! compositeCurve joining curves of several sketches, a non-planar `sketch3d` chain) and `guides[] {curve}` (a
//! compositeCurve guide). Closed forms: a circle carried along a path by the moving frame is a tube (Pappus: the
//! volume is the integral of the section area along the path), a straight composite is the plain loft (frustum),
//! a planar composite is the same loft as the chain drawn in a sketch; refusals carry `detail` + `hint`.
use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, Tracer};
use ck_model::Part;
use std::f64::consts::PI;

#[derive(Default)]
struct Noop;
impl Tracer for Noop {
    fn begin(&mut self, _label: &str) -> usize {
        0
    }
    fn relabel(&mut self, _id: usize, _label: &str) {}
    fn end(&mut self, _id: usize) {}
}
struct Exec {
    brep: Brep,
    labels: Noop,
}
impl FeatureExec for Exec {
    fn tracer(&mut self) -> Option<&mut dyn Tracer> {
        Some(&mut self.labels)
    }
    fn face_count(&self) -> Option<usize> {
        self.brep.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.brep.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.brep.exec(s, f)
    }
}

struct Out {
    brep: Brep,
    errors: Vec<regen::RegenError>,
    warnings: Vec<regen::RegenError>,
}

fn run(features: &[String]) -> Out {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let opts = RegenOpts::from_json(Some(&ck_json::parse(r#"{"solveSketches":true}"#).unwrap()));
    let r = regen::regen(&part, &opts, &mut ex);
    Out { brep: ex.brep, errors: r.errors, warnings: r.warnings }
}

impl Out {
    fn ok(&self) -> &Self {
        assert!(self.errors.is_empty(), "{:?}", self.errors);
        self
    }
    fn vol(&self) -> f64 {
        ck_topo::mass::mass_props(self.brep.body.as_ref().expect("a body")).volume
    }
    fn valid(&self) -> &Self {
        let b = self.brep.body.as_ref().expect("a body");
        let v = ck_check::validate(b, 1e-6);
        assert!(v.is_empty(), "invalid: {v:?}");
        self
    }
    fn code(&self) -> String {
        assert_eq!(self.errors.len(), 1, "{:?}", self.errors);
        self.errors[0].error.code.clone()
    }
    fn param(&self, k: &str) -> Option<String> {
        self.errors[0].error.params.iter().find(|(n, _)| n == k).and_then(|(_, v)| v.as_str().map(str::to_string))
    }
    fn explained(&self) -> bool {
        self.param("detail").map_or(false, |d| !d.is_empty()) && self.param("hint").map_or(false, |h| !h.is_empty())
    }
}

fn pt(id: &str, x: f64, y: f64) -> String {
    format!(r#"{{"id":"{id}","x":{x:?},"y":{y:?}}}"#)
}
fn line(id: &str, a: &str, b: &str) -> String {
    format!(r#"{{"type":"line","id":"{id}","p1":"{a}","p2":"{b}"}}"#)
}
fn arc(id: &str, c: &str, a: &str, b: &str) -> String {
    format!(r#"{{"type":"arc","id":"{id}","c":"{c}","p1":"{a}","p2":"{b}"}}"#)
}
fn sketch(id: &str, plane: &str, points: &[String], entities: &[String]) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{}],"entities":[{}],"constraints":[]}}"#, points.join(","), entities.join(","))
}
fn circle(id: &str, plane: &str, x: f64, y: f64, r: f64) -> String {
    sketch(id, plane, &[pt("c", x, y)], &[format!(r#"{{"type":"circle","id":"e1","c":"c","r":{r:?}}}"#)])
}
fn offset_plane(id: &str, base: &str, d: f64) -> String {
    format!(r#"{{"type":"plane","id":"{id}","mode":"offset","base":{{"kind":"std","id":"{base}"}},"offset":{d:?}}}"#)
}
fn sk3(id: &str, pts: &[(&str, [f64; 3])], ents: &[String]) -> String {
    let p: Vec<String> = pts.iter().map(|(n, [x, y, z])| format!(r#"{{"id":"{n}","x":{x:?},"y":{y:?},"z":{z:?}}}"#)).collect();
    format!(r#"{{"type":"sketch3d","id":"{id}","points":[{}],"entities":[{}],"constraints":[]}}"#, p.join(","), ents.join(","))
}
fn sketch_curve(sk: &str, e: &str) -> String {
    format!(r#"{{"kind":"sketchCurve","sketch":"{sk}","entity":"{e}"}}"#)
}
fn loft(sections: &[&str], extra: &str) -> String {
    let s: Vec<String> = sections.iter().map(|s| format!("\"{s}\"")).collect();
    format!(r#"{{"type":"loft","id":"L","op":"add","sketches":[{}]{extra}}}"#, s.join(","))
}
const FRONT: &str = r#"{"kind":"std","id":"front"}"#;
const TOP: &str = r#"{"kind":"std","id":"top"}"#;

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs().max(1e-300)
}

/// Two sketches on the front plane (z = 0): SL a line (0,0) -> (0,20), SA a tangent quarter arc of radius 20 about
/// (20,20) from (0,20) to (20,40), joined by the compositeCurve C1. The path runs up +Y, then bends to +X.
/// Length 20 + 10 pi.
fn line_and_arc_rail() -> Vec<String> {
    vec![
        sketch("SL", FRONT, &[pt("a", 0.0, 0.0), pt("b", 0.0, 20.0)], &[line("e1", "a", "b")]),
        sketch("SA", FRONT, &[pt("c", 20.0, 20.0), pt("p", 20.0, 40.0), pt("q", 0.0, 20.0)], &[arc("e1", "c", "p", "q")]),
        format!(r#"{{"type":"compositeCurve","id":"C1","curves":[{},{}]}}"#, sketch_curve("SL", "e1"), sketch_curve("SA", "e1")),
    ]
}
const RAIL_L: f64 = 20.0 + 10.0 * PI;

/// The start circle (radius r0) on the top plane at the origin, the end circle (r1) on the plane x = 20 centred at
/// (20, 40, 0), square to the rail's end.
fn end_circles(r0: f64, r1: f64) -> Vec<String> {
    vec![circle("P0", TOP, 0.0, 0.0, r0), offset_plane("R20", "right", 20.0), circle("P1", r#"{"kind":"feature","id":"R20"}"#, 0.0, 40.0, r1)]
}

/// The same rail drawn as ONE sketch (line + tangent arc): the planar composite must loft exactly like it.
fn rail_sketch() -> String {
    sketch("CL", FRONT, &[pt("a", 0.0, 0.0), pt("b", 0.0, 20.0), pt("c", 20.0, 20.0), pt("p", 20.0, 40.0)], &[line("e1", "a", "b"), arc("e2", "c", "p", "b")])
}

/// A square of half size `h` on `plane` (seams aligned between the two sections of `loft_centre.rs`).
fn square(id: &str, plane: &str, h: f64) -> String {
    sketch(
        id,
        plane,
        &[pt("p1", -h, -h), pt("p2", h, -h), pt("p3", h, h), pt("p4", -h, h)],
        &[line("e1", "p1", "p2"), line("e2", "p2", "p3"), line("e3", "p3", "p4"), line("e4", "p4", "p1")],
    )
}

#[test]
fn planar_composite_rail_is_the_sketch_centre_line() {
    // the bent loft of tests/loft_centre.rs (square 20 -> square 10 over 30, arc of bow 5 on the front plane; oracle
    // 6006.01): the same arc as a compositeCurve gives the same loft (the profiles' seams already line up)
    let bow: f64 = 5.0;
    let r = (bow * bow + 225.0) / (2.0 * bow);
    let arc_sk = sketch("CL", FRONT, &[pt("g0", bow - r, 15.0), pt("g1", 0.0, 0.0), pt("g2", 0.0, 30.0)], &[arc("e1", "g0", "g1", "g2")]);
    let f = vec![
        square("S1", TOP, 10.0),
        offset_plane("P", "top", 30.0),
        square("S2", r#"{"kind":"feature","id":"P"}"#, 5.0),
        arc_sk,
        format!(r#"{{"type":"compositeCurve","id":"C1","curves":[{}]}}"#, sketch_curve("CL", "e1")),
    ];
    let mut a = f.clone();
    a.push(loft(&["S1", "S2"], r#","centreLine":{"curve":"C1"}"#));
    let mut b = f.clone();
    b.push(loft(&["S1", "S2"], r#","centreLine":{"sketch":"CL"}"#));
    let (oa, ob) = (run(&a), run(&b));
    let (va, vb) = (oa.ok().valid().vol(), ob.ok().valid().vol());
    eprintln!("planar composite {va} sketch {vb}");
    assert!(rel(va, vb) < 1e-9, "composite {va} vs sketch {vb}");
    assert!((va - 6006.0109).abs() < 6.0, "{va}");
    // `{kind: "curve", id}` is the same reference
    let mut c = f.clone();
    c.push(loft(&["S1", "S2"], r#","centreLine":{"kind":"curve","id":"C1"}"#));
    assert!(rel(run(&c).ok().vol(), va) < 1e-12);
}

#[test]
fn circle_along_line_and_arc_composite_is_a_tube() {
    // the sections are the circle carried by the frame (turned so the circles' matched points line up): a tube of
    // volume pi r^2 L (Pappus), and with r0 -> r1 the radius runs linearly in arc length
    for (r0, r1) in [(3.0, 3.0), (3.0, 5.0)] {
        let mut f = line_and_arc_rail();
        f.extend(end_circles(r0, r1));
        f.push(loft(&["P0", "P1"], r#","centreLine":{"curve":"C1"}"#));
        let v = run(&f).ok().valid().vol();
        let want = PI * RAIL_L * (r0 * r0 + r0 * r1 + r1 * r1) / 3.0;
        eprintln!("line+arc r {r0}->{r1}: composite {v} want {want} rel {}", rel(v, want));
        assert!(rel(v, want) < 1e-4, "{v} vs {want}");
    }
}

#[test]
fn sketch_centre_line_quarter_bend_lines_the_sections_up() {
    // the same rail drawn in one sketch: the circle on the top plane and the circle on the plane x = 20 have their
    // seams a quarter turn apart in the frame. Paired at their own seams the middle would shrink to r / sqrt 2
    // (pi L (r0^2 + r1^2) / 3 = 969.17 for r 3 -> 3); lined up it is the tube pi r^2 L = 1453.75 (and for r 3 -> 5
    // pi L (r0^2 + r0 r1 + r1^2) / 3), the same as the compositeCurve rail
    for (r0, r1) in [(3.0, 3.0), (3.0, 5.0)] {
        let mut f = line_and_arc_rail();
        f.extend(end_circles(r0, r1));
        f.push(rail_sketch());
        let mut a = f.clone();
        a.push(loft(&["P0", "P1"], r#","centreLine":{"sketch":"CL"}"#));
        let v = run(&a).ok().valid().vol();
        let want = PI * RAIL_L * (r0 * r0 + r0 * r1 + r1 * r1) / 3.0;
        let quarter = PI * RAIL_L * (r0 * r0 + r1 * r1) / 3.0;
        eprintln!("sketch quarter bend r {r0}->{r1}: {v} want {want} rel {} (seam-paired {quarter})", rel(v, want));
        assert!(rel(v, want) < 1e-4, "{v} vs {want}");
        let mut b = f.clone();
        b.push(loft(&["P0", "P1"], r#","centreLine":{"curve":"C1"}"#));
        assert!(rel(run(&b).ok().vol(), v) < 1e-9);
    }
    // r 3 -> 3: the closed form 9 pi (20 + 10 pi) = 1453.751
    assert!((PI * RAIL_L * 9.0 - 1453.751).abs() < 1e-3);
}

#[test]
fn straight_composite_is_the_plain_loft() {
    // a straight centre line changes nothing: circle r 4 -> r 2 over 30 is the frustum pi h (R^2 + R r + r^2) / 3
    let f = vec![
        sketch("SL", FRONT, &[pt("a", 0.0, -5.0), pt("b", 0.0, 10.0)], &[line("e1", "a", "b")]),
        sketch("SM", FRONT, &[pt("a", 0.0, 10.0), pt("b", 0.0, 35.0)], &[line("e1", "a", "b")]),
        format!(r#"{{"type":"compositeCurve","id":"C1","curves":[{},{}]}}"#, sketch_curve("SL", "e1"), sketch_curve("SM", "e1")),
        circle("P0", TOP, 0.0, 0.0, 4.0),
        offset_plane("T30", "top", 30.0),
        circle("P1", r#"{"kind":"feature","id":"T30"}"#, 0.0, 0.0, 2.0),
    ];
    let mut a = f.clone();
    a.push(loft(&["P0", "P1"], r#","centreLine":{"curve":"C1"}"#));
    let mut b = f.clone();
    b.push(loft(&["P0", "P1"], ""));
    let (va, vb) = (run(&a).ok().valid().vol(), run(&b).ok().vol());
    let want = PI * 30.0 * (16.0 + 8.0 + 4.0) / 3.0;
    eprintln!("straight composite {va} plain {vb} frustum {want}");
    assert_eq!(va.to_bits(), vb.to_bits());
    assert!(rel(va, want) < 1e-6);
}

/// A non-planar tube-bender path as a sketch3d: up +Y 20, a quarter bend (R 20) to +X in the XY plane, a quarter bend
/// (R 20) up to +Z in the plane y = 40, then +Z 20. Length 40 + 20 pi; ends at (40, 40, 40).
fn space_rail(id: &str) -> String {
    sk3(
        id,
        &[
            ("a", [0., 0., 0.]),
            ("b", [0., 20., 0.]),
            ("k1", [20., 20., 0.]),
            ("c", [20., 40., 0.]),
            ("k2", [20., 40., 20.]),
            ("d", [40., 40., 20.]),
            ("e", [40., 40., 40.]),
        ],
        &[line("l1", "a", "b"), arc("r1", "k1", "b", "c"), arc("r2", "k2", "c", "d"), line("l2", "d", "e")],
    )
}
const SPACE_L: f64 = 40.0 + 20.0 * PI;

fn space_ends(r0: f64, r1: f64) -> Vec<String> {
    vec![circle("P0", TOP, 0.0, 0.0, r0), offset_plane("F40", "front", 40.0), circle("P1", r#"{"kind":"feature","id":"F40"}"#, 40.0, 40.0, r1)]
}

#[test]
fn circle_along_a_space_path_is_a_tube() {
    for (r0, r1) in [(3.0, 3.0), (3.0, 5.0)] {
        let mut f = vec![space_rail("K")];
        f.extend(space_ends(r0, r1));
        f.push(loft(&["P0", "P1"], r#","centreLine":{"curve":"K"}"#));
        let o = run(&f);
        let v = o.ok().valid().vol();
        // the rotation-minimising frame plus the alignment turn pair the circle points: radius linear in arc length
        let want = PI * SPACE_L * (r0 * r0 + r0 * r1 + r1 * r1) / 3.0;
        // the path carries the sections out of their own box by design: no loftOvershoot warning
        assert!(o.warnings.iter().all(|w| w.error.code != "loftOvershoot"), "{:?}", o.warnings);
        eprintln!("space r {r0}->{r1}: {v} want {want} rel {}", rel(v, want));
        assert!(rel(v, want) < 2e-3, "{v} vs {want}");
    }
}

#[test]
fn space_composite_of_sketch3d_and_sketch_pieces() {
    // the compositeCurve of the space path (sketch3d) is the same rail
    let mut f = vec![space_rail("K"), r#"{"type":"compositeCurve","id":"C2","curve":"K"}"#.to_string()];
    f.extend(space_ends(3.0, 4.0));
    let mut a = f.clone();
    a.push(loft(&["P0", "P1"], r#","centreLine":{"curve":"K"}"#));
    let mut b = f.clone();
    b.push(loft(&["P0", "P1"], r#","centreLine":{"curve":"C2"}"#));
    let ob = run(&b);
    if !ob.errors.is_empty() {
        eprintln!("composite of sketch3d: {:?}", ob.errors);
    }
    let va = run(&a).ok().valid().vol();
    let vb = ob.ok().valid().vol();
    eprintln!("space sketch3d {va} composite {vb}");
    assert!(rel(va, vb) < 1e-3, "{va} vs {vb}");
}

#[test]
fn square_to_square_along_a_space_path_keeps_its_corners() {
    // a square carried along the space path without twisting off: volume = side^2 L (the sections stay squares of
    // the same size when both ends are the same square, aligned by the turn of the frame)
    let sq = |id: &str, plane: &str, cx: f64, cy: f64, h: f64| {
        sketch(
            id,
            plane,
            &[pt("p1", cx - h, cy - h), pt("p2", cx + h, cy - h), pt("p3", cx + h, cy + h), pt("p4", cx - h, cy + h)],
            &[line("e1", "p1", "p2"), line("e2", "p2", "p3"), line("e3", "p3", "p4"), line("e4", "p4", "p1")],
        )
    };
    let f = vec![
        space_rail("K"),
        sq("P0", TOP, 0.0, 0.0, 2.0),
        offset_plane("F40", "front", 40.0),
        sq("P1", r#"{"kind":"feature","id":"F40"}"#, 40.0, 40.0, 2.0),
        loft(&["P0", "P1"], r#","centreLine":{"curve":"K"}"#),
    ];
    let o = run(&f);
    let v = o.ok().valid().vol();
    let want = 16.0 * SPACE_L;
    eprintln!("square space {v} want {want}");
    assert!(rel(v, want) < 2e-3, "{v} vs {want}");
}

#[test]
fn composite_guide_is_the_sketch_guide() {
    let doc = include_str!("loft_lift/slab_pinched_on_four_guides.json");
    let j = ck_json::parse(doc).unwrap();
    let feats: Vec<String> = j.get("features").unwrap().as_arr().unwrap().iter().map(|f| f.to_string()).collect();
    let (body, lofted) = feats.split_at(feats.len() - 1);
    let base = run(&feats).ok().valid().vol();
    let mut f: Vec<String> = body.to_vec();
    for g in ["F5", "F7", "F9", "F11"] {
        f.push(format!(r#"{{"type":"compositeCurve","id":"C{g}","sketch":"{g}"}}"#));
    }
    let l = lofted[0].replace(r#"{"sketch":"F5""#, r#"{"curve":"CF5""#).replace(r#"{"sketch":"F7""#, r#"{"curve":"CF7""#).replace(r#"{"sketch":"F9""#, r#"{"curve":"CF9""#).replace(r#"{"sketch":"F11""#, r#"{"curve":"CF11""#);
    assert!(l.contains("CF11"), "{l}");
    f.push(l);
    let v = run(&f).ok().valid().vol();
    eprintln!("guides: sketch {base} composite {v} exact {}", 426312.0 / 175.0);
    assert!(rel(v, base) < 1e-6, "{v} vs {base}");
}

#[test]
fn composite_guide_of_two_sketch_lines() {
    // a square-to-square loft guided along one edge by a composite of two lines from two sketches: the
    // guide is read (the loft builds and stays valid); a guide that misses the profiles is refused as before
    let sq = |id: &str, plane: &str, h: f64| {
        sketch(
            id,
            plane,
            &[pt("p1", -h, -h), pt("p2", h, -h), pt("p3", h, h), pt("p4", -h, h)],
            &[line("e1", "p1", "p2"), line("e2", "p2", "p3"), line("e3", "p3", "p4"), line("e4", "p4", "p1")],
        )
    };
    let f = vec![
        sq("S1", FRONT, 10.0),
        offset_plane("F30", "front", 30.0),
        sq("S2", r#"{"kind":"feature","id":"F30"}"#, 10.0),
        // the guide in the plane x = 10 (right plane offset 10: sketch x = -z, y = y) from (10,10,0) to (10,10,30): a straight line
        offset_plane("R10", "right", 10.0),
        sketch("G1", r#"{"kind":"feature","id":"R10"}"#, &[pt("a", 0.0, 10.0), pt("b", -15.0, 10.0)], &[line("e1", "a", "b")]),
        sketch("G2", r#"{"kind":"feature","id":"R10"}"#, &[pt("a", -15.0, 10.0), pt("b", -30.0, 10.0)], &[line("e1", "a", "b")]),
        format!(r#"{{"type":"compositeCurve","id":"CG","curves":[{},{}]}}"#, sketch_curve("G1", "e1"), sketch_curve("G2", "e1")),
        loft(&["S1", "S2"], r#","guides":[{"curve":"CG"}]"#),
    ];
    let o = run(&f);
    let v = o.ok().valid().vol();
    eprintln!("straight composite guide {v}");
    assert!(rel(v, 12000.0) < 1e-9, "{v}");
}

#[test]
fn refusals_carry_a_detail_and_a_hint() {
    let mut base = line_and_arc_rail();
    base.extend(end_circles(3.0, 3.0));
    // no such curve feature
    let mut f = base.clone();
    f.push(loft(&["P0", "P1"], r#","centreLine":{"curve":"nope"}"#));
    let o = run(&f);
    assert_eq!(o.code(), "missingReference");
    assert!(o.explained());
    let mut f = base.clone();
    f.push(loft(&["P0", "P1"], r#","guides":[{"curve":"nope"}]"#));
    let o = run(&f);
    assert_eq!(o.code(), "missingReference");
    assert!(o.explained());
    // edges stay refused as before
    let mut f = base.clone();
    f.push(loft(&["P0", "P1"], r#","centreLine":{"edges":[]}"#));
    let o = run(&f);
    assert_eq!(o.code(), "loftCentreLineInvalid");
    assert!(o.explained());
    let mut f = base.clone();
    f.push(loft(&["P0", "P1"], r#","guides":[{"edges":[]}]"#));
    assert_eq!(run(&f).code(), "loftGuideInvalid");
    // a closed curve feature (a circle composite) is no centre line
    let mut f = base.clone();
    f.push(circle("CC", FRONT, 0.0, 20.0, 5.0));
    f.push(r#"{"type":"compositeCurve","id":"C9","sketch":"CC"}"#.to_string());
    f.push(loft(&["P0", "P1"], r#","centreLine":{"curve":"C9"}"#));
    let o = run(&f);
    assert_eq!(o.code(), "loftCentreLineInvalid");
    assert!(o.explained());
    // a corner between the composite's pieces
    let mut f = base.clone();
    f.push(sketch("K1", FRONT, &[pt("a", 0.0, 0.0), pt("b", 6.0, 20.0)], &[line("e1", "a", "b")]));
    f.push(sketch("K2", FRONT, &[pt("a", 6.0, 20.0), pt("b", 20.0, 40.0)], &[line("e1", "a", "b")]));
    f.push(format!(r#"{{"type":"compositeCurve","id":"CK","curves":[{},{}]}}"#, sketch_curve("K1", "e1"), sketch_curve("K2", "e1")));
    f.push(loft(&["P0", "P1"], r#","centreLine":{"curve":"CK"}"#));
    let o = run(&f);
    assert_eq!(o.code(), "loftCentreLineKink");
    assert!(o.explained());
    // a space path that bends tighter than the sections allow (radius 20 bends, sections of radius 25)
    let mut f = vec![space_rail("K")];
    f.extend(space_ends(25.0, 25.0));
    f.push(loft(&["P0", "P1"], r#","centreLine":{"curve":"K"}"#));
    let o = run(&f);
    assert_eq!(o.code(), "loftCentreLineTight");
    assert!(o.explained());
    // curved centre line with guides: still refused
    let mut f = base.clone();
    f.push(loft(&["P0", "P1"], r#","centreLine":{"curve":"C1"},"guides":[{"curve":"C1"}]"#));
    let o = run(&f);
    eprintln!("centre + guides: {:?}", o.errors);
    assert!(!o.errors.is_empty());
}

#[test]
fn guide_param_round_trip_keeps_the_fields() {
    // the loft's fields stay known (no unknown-field warning) with curve references
    let mut f = line_and_arc_rail();
    f.extend(end_circles(3.0, 3.0));
    f.push(loft(&["P0", "P1"], r#","centreLine":{"curve":"C1"}"#));
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, f.join(","));
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    assert!(ck_model::features::known_fields::unknown_fields(part.feature("L").unwrap()).is_empty());
    let _ = Json::Null;
}

/// Two lines from two sketches that do not touch: (0,0) -> (0,20) up +Y and (15,35) -> (35,35) along +X. Without a
/// bridge the composite is refused (`compositeCurveGap`, as before); `bridge: true` fills the gap with a blend curve
/// tangent to both, and the loft follows the bridged rail.
fn gapped_rail(bridge: bool) -> Vec<String> {
    vec![
        sketch("SL", FRONT, &[pt("a", 0.0, 0.0), pt("b", 0.0, 20.0)], &[line("e1", "a", "b")]),
        sketch("SM", FRONT, &[pt("a", 15.0, 35.0), pt("b", 35.0, 35.0)], &[line("e1", "a", "b")]),
        format!(r#"{{"type":"compositeCurve","id":"C1","curves":[{},{}]{}}}"#, sketch_curve("SL", "e1"), sketch_curve("SM", "e1"), if bridge { r#","bridge":true"# } else { "" }),
    ]
}

#[test]
fn bridge_fills_a_gap_with_a_tangent_blend_curve() {
    let o = run(&gapped_rail(false));
    assert_eq!(o.code(), "compositeCurveGap");
    // collinear lines bridged: the blend is the straight segment between them (handles a third of the gap), so the
    // loft along it is the plain loft
    let mut f = vec![
        sketch("SL", FRONT, &[pt("a", 0.0, -2.0), pt("b", 0.0, 10.0)], &[line("e1", "a", "b")]),
        sketch("SM", FRONT, &[pt("a", 0.0, 20.0), pt("b", 0.0, 32.0)], &[line("e1", "a", "b")]),
        format!(r#"{{"type":"compositeCurve","id":"C1","curves":[{},{}],"bridge":true}}"#, sketch_curve("SL", "e1"), sketch_curve("SM", "e1")),
        circle("P0", TOP, 0.0, 0.0, 4.0),
        offset_plane("T30", "top", 30.0),
        circle("P1", r#"{"kind":"feature","id":"T30"}"#, 0.0, 0.0, 2.0),
    ];
    f.push(loft(&["P0", "P1"], r#","centreLine":{"curve":"C1"}"#));
    let v = run(&f).ok().valid().vol();
    assert!(rel(v, PI * 30.0 * 28.0 / 3.0) < 1e-6, "{v}");
    // a bend: the bridged rail is smooth (no kink refusal) and the tube along it is valid
    let mut f = gapped_rail(true);
    f.push(circle("P0", TOP, 0.0, 0.0, 3.0));
    f.push(offset_plane("R35", "right", 35.0));
    f.push(circle("P1", r#"{"kind":"feature","id":"R35"}"#, 0.0, 35.0, 3.0));
    f.push(loft(&["P0", "P1"], r#","centreLine":{"curve":"C1"}"#));
    let o = run(&f);
    let v = o.ok().valid().vol();
    eprintln!("bridged bend tube {v}");
    assert!(v > 0.0);
}
