//! The twisted loft (`loft` with `twist`) and loft sections given as body faces (`{"kind":"face","id":..}`).
//!
//! Every built body is checked by the kernel's validity check and its volume against a value worked out from the sections
//! alone (independent of how the walls are built): a twisted prism of constant section has the volume area x height, a
//! section scaled linearly by s(f) has area A0 s(f)^2, and in general the volume is the integral of the section area, the
//! section at height fraction f being the polygon whose corner i sits at radius r_i(f) and angle t_i(f), both linear in f.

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
}

fn run(features: &[String]) -> Out {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let opts = RegenOpts::from_json(Some(&ck_json::parse(r#"{"solveSketches":true}"#).unwrap()));
    let r = regen::regen(&part, &opts, &mut ex);
    Out { brep: ex.brep, errors: r.errors }
}

/// A plane through `o` whose x axis is turned by `deg` about z (normal +z), or tilted about x by `tilt` degrees.
fn plane(id: &str, o: [f64; 3], deg: f64, tilt: f64) -> String {
    let (c, s) = (deg.to_radians().cos(), deg.to_radians().sin());
    let (ct, st) = (tilt.to_radians().cos(), tilt.to_radians().sin());
    // x = (c, s, 0); y = rotate (−s, c, 0) about x by tilt
    format!(r#"{{"type":"plane","id":"{id}","mode":"frame","origin":[{},{},{}],"xDir":[{c},{s},0],"yDir":[{},{},{}]}}"#, o[0], o[1], o[2], -s, c * ct, c * st)
}

fn poly(id: &str, pl: &str, pts: &[(f64, f64)]) -> String {
    let n = pts.len();
    let ps: Vec<String> = pts.iter().enumerate().map(|(i, p)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, p.0, p.1)).collect();
    let es: Vec<String> = (0..n).map(|i| format!(r#"{{"type":"line","id":"e{}","p1":"p{i}","p2":"p{}"}}"#, i + 1, (i + 1) % n)).collect();
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"feature","id":"{pl}"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, ps.join(","), es.join(","))
}

fn rect(w: f64, h: f64) -> Vec<(f64, f64)> {
    vec![(-w / 2.0, -h / 2.0), (w / 2.0, -h / 2.0), (w / 2.0, h / 2.0), (-w / 2.0, h / 2.0)]
}

fn circle(id: &str, pl: &str, r: f64) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"feature","id":"{pl}"}},"points":[{{"id":"O","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"O","r":{r}}}],"constraints":[]}}"#)
}

fn extrude(id: &str, sketch: &str, depth: f64) -> String {
    format!(r#"{{"type":"extrude","id":"{id}","op":"add","sketch":"{sketch}","end":"blind","depth":{depth}}}"#)
}

fn loft(sections: &str, extra: &str) -> String {
    format!(r#"{{"type":"loft","id":"L","op":"add","sketches":[{sections}]{extra}}}"#)
}

/// The solid's volume after the kernel's validity check, and its number of lumps.
fn solid(o: &Out) -> (f64, usize) {
    assert!(o.errors.is_empty(), "regen errors: {:?}", o.errors.iter().map(|e| (&e.feature, &e.error.code, &e.error.params)).collect::<Vec<_>>());
    let b = o.brep.body.as_ref().expect("a solid");
    let issues = ck_check::validate(b, 1e-6);
    assert!(issues.is_empty(), "invalid: {:?}", issues.iter().map(|i| (&i.code, &i.entity)).collect::<Vec<_>>());
    (ck_topo::mass::mass_props(b).volume, b.num_lumps())
}

/// The refusal of the loft `L`: code and detail.
fn refusal(o: &Out) -> (String, String) {
    let e = o.errors.iter().find(|e| e.feature == "L").unwrap_or_else(|| panic!("no refusal of L; errors {:?}", o.errors.iter().map(|e| (&e.feature, &e.error.code)).collect::<Vec<_>>()));
    let detail = e.error.params.iter().find(|(k, _)| k == "detail").and_then(|(_, v)| v.as_str()).unwrap_or("").to_string();
    (e.error.code.clone(), detail)
}

fn rel(got: f64, want: f64) -> f64 {
    (got - want).abs() / want.abs()
}

const H: f64 = 30.0;

/// Two sketch sections `a` (at z = 0) and `b` (at z = H, its frame turned by `turn` degrees and shifted by `shift`).
fn two(a: &[(f64, f64)], b: &[(f64, f64)], turn: f64, shift: (f64, f64), extra: &str) -> Out {
    run(&[
        plane("P0", [0.0, 0.0, 0.0], 0.0, 0.0),
        poly("S0", "P0", a),
        plane("P1", [shift.0, shift.1, H], turn, 0.0),
        poly("S1", "P1", b),
        loft(r#""S0","S1""#, extra),
    ])
}

// ---- built bodies

/// A square 20 to the same square, turned 90 degrees: every section is the square, V = 400 H.
#[test]
fn square_twist_90_is_area_times_height() {
    let (v, lumps) = solid(&two(&rect(20.0, 20.0), &rect(20.0, 20.0), 0.0, (0.0, 0.0), r#","twist":90"#));
    assert!(rel(v, 400.0 * H) < 1e-7, "volume {v}");
    assert_eq!(lumps, 1);
}

/// A square to the square turned 45 degrees, twist 45: the section is the square throughout (V = 400 H). With twist 135
/// the corners pair the next way round and the volume is the same.
#[test]
fn square_to_turned_square() {
    for tw in [45.0, 135.0, -45.0] {
        let (v, _) = solid(&two(&rect(20.0, 20.0), &rect(20.0, 20.0), 45.0, (0.0, 0.0), &format!(r#","twist":{tw}"#)));
        assert!(rel(v, 400.0 * H) < 1e-7, "twist {tw}: volume {v}");
    }
}

/// `"auto"`: the square turned 30 degrees turns by the smallest matching angle, 30 (V = 400 H; the triangles of the plain
/// loft are gone: the solid has four ruled walls and two caps).
#[test]
fn auto_twist_follows_the_turned_square() {
    let o = two(&rect(20.0, 20.0), &rect(20.0, 20.0), 30.0, (0.0, 0.0), r#","twist":"auto""#);
    let (v, _) = solid(&o);
    assert!(rel(v, 400.0 * H) < 1e-7, "volume {v}");
    assert_eq!(o.brep.body.as_ref().unwrap().face_ids().count(), 6);
}

/// A 40 x 20 rectangle to the 20 x 10 rectangle turned 90 degrees, twist 90: every corner turns 90 and the section is the
/// rectangle scaled by s = 1 - f/2, so V = 800 H int (1 - f/2)^2 = 800 H 7/12.
#[test]
fn rectangle_to_smaller_turned_rectangle() {
    let (v, _) = solid(&two(&rect(40.0, 20.0), &rect(20.0, 10.0), 90.0, (0.0, 0.0), r#","twist":90"#));
    assert!(rel(v, 800.0 * H * 7.0 / 12.0) < 1e-7, "volume {v}");
}

/// A 40 x 20 rectangle to a 24 x 24 square, twist 90 (corners turn by different angles): the volume is the integral of the
/// section area, worked out here from the corner spirals (midpoint rule, 20000 steps).
#[test]
fn rectangle_to_square_by_the_area_integral() {
    let (a, b) = (rect(40.0, 20.0), rect(24.0, 24.0));
    let (v, _) = solid(&two(&a, &b, 0.0, (0.0, 0.0), r#","twist":90"#));
    // corner pairing: the shift of b whose turns are nearest the twist (in (twist - pi, twist + pi])
    let tw = PI / 2.0;
    let wrap = |x: f64| PI - (PI - x).rem_euclid(2.0 * PI);
    let pol = |p: &(f64, f64)| (p.0.hypot(p.1), p.1.atan2(p.0));
    let (a0, b0): (Vec<_>, Vec<_>) = (a.iter().map(pol).collect(), b.iter().map(pol).collect());
    let cost = |s: usize| (0..4).map(|i| wrap(b0[(i + s) % 4].1 - a0[i].1 - tw).powi(2)).sum::<f64>();
    let s = (0..4).min_by(|&x, &y| cost(x).total_cmp(&cost(y))).unwrap();
    let corner = |i: usize, f: f64| {
        let (r0, t0) = a0[i];
        let (r1, t1) = b0[(i + s) % 4];
        let (r, t) = (r0 + (r1 - r0) * f, t0 + (tw + wrap(t1 - t0 - tw)) * f);
        (r * t.cos(), r * t.sin())
    };
    let n = 20000;
    let mut want = 0.0;
    for k in 0..n {
        let f = (k as f64 + 0.5) / n as f64;
        let p: Vec<(f64, f64)> = (0..4).map(|i| corner(i, f)).collect();
        let area: f64 = (0..4).map(|i| p[i].0 * p[(i + 1) % 4].1 - p[(i + 1) % 4].0 * p[i].1).sum::<f64>() / 2.0;
        want += area.abs() / n as f64;
    }
    want *= H;
    assert!(rel(v, want) < 1e-6, "volume {v} vs {want}");
    // and it lies between the two sections' prisms
    assert!(v > 576.0 * H && v < 800.0 * H);
}

/// The second section shifted sideways: the loft shears while it turns; by Cavalieri V = 400 H still.
#[test]
fn offset_sections_shear() {
    let (v, _) = solid(&two(&rect(20.0, 20.0), &rect(20.0, 20.0), 60.0, (12.0, -7.0), r#","twist":60"#));
    assert!(rel(v, 400.0 * H) < 1e-7, "volume {v}");
}

/// A concave L (area 700) to the same L turned 90 degrees, twist 90: V = 700 H.
#[test]
fn concave_l_twist() {
    let (l, lr) = l_pair();
    let (v, _) = solid(&two(&l, &lr, 0.0, (0.0, 0.0), r#","twist":90"#));
    assert!(rel(v, 700.0 * H) < 1e-7, "volume {v}");
}

/// The L of side 40 and width 10 about its area centroid, and the same L turned 90 degrees about it.
fn l_pair() -> (Vec<(f64, f64)>, Vec<(f64, f64)>) {
    let c = 9500.0 / 700.0;
    let l: Vec<(f64, f64)> = [(0.0, 0.0), (40.0, 0.0), (40.0, 10.0), (10.0, 10.0), (10.0, 40.0), (0.0, 40.0)].iter().map(|p| (p.0 - c, p.1 - c)).collect();
    let lr = l.iter().map(|p| (-p.1, p.0)).collect();
    (l, lr)
}

/// Twist 0 is no twist (the plain loft): a square to the same square is a prism.
#[test]
fn twist_zero_is_the_plain_loft() {
    let (v, _) = solid(&two(&rect(20.0, 20.0), &rect(20.0, 20.0), 0.0, (0.0, 0.0), r#","twist":0"#));
    assert!(rel(v, 400.0 * H) < 1e-9, "volume {v}");
}

// ---- face sections: a bridge between two blocks

/// Block A: 20 x 20 x 20 on z = 0; block B: 20 x 20 x 20 from z = 50, turned by `turn` degrees. The loft joins A's top
/// face (`A.C1`) to B's bottom face (`B.C0`).
fn blocks(turn: f64, extra: &str) -> Out {
    run(&[
        plane("P0", [0.0, 0.0, 0.0], 0.0, 0.0),
        poly("SA", "P0", &rect(20.0, 20.0)),
        extrude("A", "SA", 20.0),
        plane("P1", [0.0, 0.0, 50.0], turn, 0.0),
        poly("SB", "P1", &rect(20.0, 20.0)),
        extrude("B", "SB", 20.0),
        loft(r#"{"kind":"face","id":"A.C1"},{"kind":"face","id":"B.C0"}"#, extra),
    ])
}

/// The twisted bridge (twist 30 and "auto") joins the two blocks into one valid solid of volume 8000 + 8000 + 400 x 30
/// (the bridge meets the blocks only on their faces).
#[test]
fn twisted_bridge_between_two_blocks() {
    for extra in [r#","twist":30"#, r#","twist":"auto""#] {
        let o = blocks(30.0, extra);
        let (v, lumps) = solid(&o);
        assert!(rel(v, 16000.0 + 400.0 * 30.0) < 1e-7, "{extra}: volume {v}");
        assert_eq!(lumps, 1, "{extra}: one solid");
        // the bridge's end faces lie on the block faces: no face of the result sits strictly between the blocks at z = 20 / 50
        let b = o.brep.body.as_ref().unwrap();
        let caps = b.face_ids().filter(|&f| matches!(b.face(f).surface, ck_geom::surface::Surface::Plane { .. })).count();
        assert_eq!(caps, 2 + 8, "{extra}: two outer caps and the eight block walls");
    }
}

/// Without a twist, aligned blocks are bridged by a prism: 16000 + 400 x 30.
#[test]
fn straight_bridge_between_two_blocks() {
    let (v, lumps) = solid(&blocks(0.0, ""));
    assert!(rel(v, 16000.0 + 400.0 * 30.0) < 1e-7, "volume {v}");
    assert_eq!(lumps, 1);
}

/// Faces with arc edges: two cylinders r 8 bridged by a loft between their end faces: pi 64 (20 + 30 + 20).
#[test]
fn round_faces_bridge() {
    let o = run(&[
        plane("P0", [0.0, 0.0, 0.0], 0.0, 0.0),
        circle("SA", "P0", 8.0),
        extrude("A", "SA", 20.0),
        plane("P1", [0.0, 0.0, 50.0], 0.0, 0.0),
        circle("SB", "P1", 8.0),
        extrude("B", "SB", 20.0),
        loft(r#"{"kind":"face","id":"A.C1"},{"kind":"face","id":"B.C0"}"#, ""),
    ]);
    let (v, lumps) = solid(&o);
    assert!(rel(v, PI * 64.0 * 70.0) < 1e-6, "volume {v}");
    assert_eq!(lumps, 1);
}

/// A face and a sketch mixed: block A's top face to a square sketch 30 above, twist 90.
#[test]
fn face_to_sketch() {
    let o = run(&[
        plane("P0", [0.0, 0.0, 0.0], 0.0, 0.0),
        poly("SA", "P0", &rect(20.0, 20.0)),
        extrude("A", "SA", 20.0),
        plane("P1", [0.0, 0.0, 50.0], 0.0, 0.0),
        poly("S1", "P1", &rect(20.0, 20.0)),
        loft(r#"{"kind":"face","id":"A.C1"},"S1""#, r#","twist":90"#),
    ]);
    let (v, _) = solid(&o);
    assert!(rel(v, 8000.0 + 400.0 * 30.0) < 1e-7, "volume {v}");
}

// ---- refusals

#[test]
fn twist_refuses_arc_sections() {
    let o = run(&[plane("P0", [0.0, 0.0, 0.0], 0.0, 0.0), circle("S0", "P0", 8.0), plane("P1", [0.0, 0.0, H], 0.0, 0.0), circle("S1", "P1", 8.0), loft(r#""S0","S1""#, r#","twist":45"#)]);
    let (code, detail) = refusal(&o);
    assert_eq!(code, "loftFailed");
    assert!(detail.contains("arc"), "{detail}");
    assert!(o.brep.body.is_none());
}

#[test]
fn twist_refuses_planes_that_are_not_parallel() {
    let o = run(&[plane("P0", [0.0, 0.0, 0.0], 0.0, 0.0), poly("S0", "P0", &rect(20.0, 20.0)), plane("P1", [0.0, 0.0, H], 0.0, 20.0), poly("S1", "P1", &rect(20.0, 20.0)), loft(r#""S0","S1""#, r#","twist":45"#)]);
    let (code, detail) = refusal(&o);
    assert_eq!(code, "loftFailed");
    assert!(detail.contains("parallel"), "{detail}");
}

/// The L to the L turned -90 degrees with a twist of 10: the corners pair with turns of 18, -71 and 143 degrees, so that
/// the walls would pass through each other (about half way up).
#[test]
fn twist_refuses_crossing_sides() {
    let (l, _) = l_pair();
    let lr: Vec<(f64, f64)> = l.iter().map(|p| (p.1, -p.0)).collect();
    let o = two(&l, &lr, 0.0, (0.0, 0.0), r#","twist":10"#);
    let (code, detail) = refusal(&o);
    assert_eq!(code, "loftFailed");
    assert!(detail.contains("cross"), "{detail}");
    assert!(o.brep.body.is_none());
}

#[test]
fn twist_refuses_a_bad_value() {
    let (code, _) = refusal(&two(&rect(20.0, 20.0), &rect(20.0, 20.0), 0.0, (0.0, 0.0), r#","twist":"lots""#));
    assert_eq!(code, "invalidValue");
}

#[test]
fn twist_refuses_three_sections() {
    let o = run(&[
        plane("P0", [0.0, 0.0, 0.0], 0.0, 0.0),
        poly("S0", "P0", &rect(20.0, 20.0)),
        plane("P1", [0.0, 0.0, H], 0.0, 0.0),
        poly("S1", "P1", &rect(20.0, 20.0)),
        plane("P2", [0.0, 0.0, 2.0 * H], 0.0, 0.0),
        poly("S2", "P2", &rect(20.0, 20.0)),
        loft(r#""S0","S1","S2""#, r#","twist":45"#),
    ]);
    assert_eq!(refusal(&o).0, "loftFailed");
}

/// Two faces of one block that share an edge (its top and a side) touch.
#[test]
fn faces_that_touch_are_refused() {
    let o = run(&[
        plane("P0", [0.0, 0.0, 0.0], 0.0, 0.0),
        poly("SA", "P0", &rect(20.0, 20.0)),
        extrude("A", "SA", 20.0),
        loft(r#"{"kind":"face","id":"A.C1"},{"kind":"face","id":"A.S.e2"}"#, ""),
    ]);
    let (code, detail) = refusal(&o);
    assert_eq!(code, "loftProfile");
    assert!(detail.contains("touch or cross"), "{detail}");
}

/// A's bottom face looks away from B: the loft would run back through A.
#[test]
fn a_face_looking_away_is_refused() {
    let o = run(&[
        plane("P0", [0.0, 0.0, 0.0], 0.0, 0.0),
        poly("SA", "P0", &rect(20.0, 20.0)),
        extrude("A", "SA", 20.0),
        plane("P1", [0.0, 0.0, 50.0], 0.0, 0.0),
        poly("SB", "P1", &rect(20.0, 20.0)),
        extrude("B", "SB", 20.0),
        loft(r#"{"kind":"face","id":"A.C0"},{"kind":"face","id":"B.C0"}"#, ""),
    ]);
    let (code, detail) = refusal(&o);
    assert_eq!(code, "loftProfile");
    assert!(detail.contains("looks away"), "{detail}");
}

#[test]
fn the_same_face_twice_is_refused() {
    let o = run(&[plane("P0", [0.0, 0.0, 0.0], 0.0, 0.0), poly("SA", "P0", &rect(20.0, 20.0)), extrude("A", "SA", 20.0), loft(r#"{"kind":"face","id":"A.C1"},{"kind":"face","id":"A.C1"}"#, "")]);
    let (code, detail) = refusal(&o);
    assert_eq!(code, "loftProfile");
    assert!(detail.contains("twice"), "{detail}");
}

#[test]
fn a_face_with_a_hole_is_refused() {
    let o = run(&[
        plane("P0", [0.0, 0.0, 0.0], 0.0, 0.0),
        poly("SA", "P0", &rect(20.0, 20.0)),
        extrude("A", "SA", 20.0),
        // a cut runs against its sketch normal: from the top face down through the block
        plane("PH", [0.0, 0.0, 20.0], 0.0, 0.0),
        circle("SH", "PH", 3.0),
        r#"{"type":"extrude","id":"H","op":"cut","sketch":"SH","end":"blind","depth":20}"#.to_string(),
        plane("P1", [0.0, 0.0, 50.0], 0.0, 0.0),
        poly("SB", "P1", &rect(20.0, 20.0)),
        extrude("B", "SB", 20.0),
        loft(r#"{"kind":"face","id":"A.C1"},{"kind":"face","id":"B.C0"}"#, ""),
    ]);
    let (code, detail) = refusal(&o);
    assert_eq!(code, "loftProfile");
    assert!(detail.contains("hole"), "{detail}");
}

#[test]
fn a_curved_face_is_refused() {
    let o = run(&[
        plane("P0", [0.0, 0.0, 0.0], 0.0, 0.0),
        circle("SA", "P0", 8.0),
        extrude("A", "SA", 20.0),
        plane("P1", [0.0, 0.0, 50.0], 0.0, 0.0),
        circle("SB", "P1", 8.0),
        extrude("B", "SB", 20.0),
        loft(r#"{"kind":"face","id":"A.S.e1"},{"kind":"face","id":"B.C0"}"#, ""),
    ]);
    assert_eq!(refusal(&o).0, "loftProfileNotPlanar");
}

#[test]
fn a_missing_face_is_refused() {
    let o = run(&[plane("P0", [0.0, 0.0, 0.0], 0.0, 0.0), poly("SA", "P0", &rect(20.0, 20.0)), extrude("A", "SA", 20.0), loft(r#"{"kind":"face","id":"A.C1"},{"kind":"face","id":"Z.C0"}"#, "")]);
    assert_eq!(refusal(&o).0, "missingReference");
}

/// Twisted faces that are not parallel: block A's top and the top of a block tilted 20 degrees.
#[test]
fn twisted_faces_not_parallel_are_refused() {
    let o = run(&[
        plane("P0", [0.0, 0.0, 0.0], 0.0, 0.0),
        poly("SA", "P0", &rect(20.0, 20.0)),
        extrude("A", "SA", 20.0),
        plane("P1", [0.0, 0.0, 50.0], 0.0, 20.0),
        poly("SB", "P1", &rect(20.0, 20.0)),
        extrude("B", "SB", 20.0),
        loft(r#"{"kind":"face","id":"A.C1"},{"kind":"face","id":"B.C0"}"#, r#","twist":30"#),
    ]);
    let (code, detail) = refusal(&o);
    assert_eq!(code, "loftFailed");
    assert!(detail.contains("parallel"), "{detail}");
}

/// A twist the corners cannot pair at is built at the nearest turn that does pair, with `loftTwistSnapped` naming the angles
/// that do (it was silent: twist 45 between two aligned squares built the plain prism). The body is what it was before, so a
/// saved part keeps building; a twist that pairs, 0, none and "auto" say nothing.
#[test]
fn a_twist_the_corners_cannot_pair_is_reported() {
    let go = |a: &[(f64, f64)], b: &[(f64, f64)], turn: f64, extra: &str| {
        let part = [
            plane("P0", [0.0, 0.0, 0.0], 0.0, 0.0),
            poly("S0", "P0", a),
            plane("P1", [0.0, 0.0, H], turn, 0.0),
            poly("S1", "P1", b),
            loft(r#""S0","S1""#, extra),
        ];
        let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, part.join(","));
        let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
        let mut ex = Exec { brep: Brep::new(), labels: Noop };
        let opts = RegenOpts::from_json(Some(&ck_json::parse(r#"{"solveSketches":true}"#).unwrap()));
        let r = regen::regen(&part, &opts, &mut ex);
        assert!(r.errors.is_empty(), "{extra}: {:?}", r.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
        let v = ck_topo::mass::mass_props(ex.brep.body.as_ref().unwrap()).volume;
        let w = r.warnings.iter().find(|w| w.error.code == "loftTwistSnapped").map(|w| w.error.describe());
        // (the hint always names angles)
        assert!(w.as_ref().is_none_or(|w| !w.contains("pair at  degrees")), "{w:?}");
        (v, w)
    };
    let sq = rect(20.0, 20.0);
    // aligned squares: they pair at 0, 90, 180 and -90
    let (plain, w) = go(&sq, &sq, 0.0, "");
    assert!(w.is_none(), "{w:?}");
    for (tw, built) in [(45.0, "0"), (30.0, "0"), (1.0, "0"), (-30.0, "0"), (60.0, "90"), (100.0, "90")] {
        let (v, w) = go(&sq, &sq, 0.0, &format!(r#","twist":{tw}"#));
        let w = w.unwrap_or_else(|| panic!("twist {tw}: silent"));
        assert!(w.contains(&format!("turns by {built} degrees")) && w.contains("-90, 0, 90, 180"), "twist {tw}: {w}");
        if built == "0" {
            assert!(rel(v, plain) < 1e-7, "twist {tw}: {v} vs the plain loft {plain}");
        }
    }
    for extra in [r#","twist":0"#, r#","twist":90"#, r#","twist":-90"#, r#","twist":180"#, r#","twist":"auto""#] {
        let (_, w) = go(&sq, &sq, 0.0, extra);
        assert!(w.is_none(), "{extra}: {w:?}");
    }
    // other sections: the turned square pairs at the odd eighths; corners that turn by different amounts but by the twist
    // on average (a rectangle to a square) say nothing
    let (_, w) = go(&sq, &sq, 45.0, r#","twist":90"#);
    assert!(w.is_some_and(|w| w.contains("-135, -45, 45, 135")), "turned square");
    for extra in [r#","twist":90"#, r#","twist":0.2"#] {
        let (_, w) = go(&rect(40.0, 20.0), &sq, 0.0, extra);
        assert!(w.is_none(), "rectangle to square {extra}: {w:?}");
    }
    // unlike sections have no exact pairing: each corner takes its own turn, nothing was snapped, nothing is said
    let quad = [(-12.0, -9.0), (9.0, -10.0), (11.0, 12.0), (-3.0, 8.0)];
    for tw in [30.0, 45.0] {
        let (_, w) = go(&sq, &quad, 30.0, &format!(r#","twist":{tw}"#));
        assert!(w.is_none(), "square to quad, twist {tw}: {w:?}");
    }
    // a rectangle to itself pairs exactly only the half turns, not the quarter turns that take short sides onto long ones
    let long = rect(40.0, 20.0);
    let (_, w) = go(&long, &long, 0.0, r#","twist":30"#);
    assert!(w.as_ref().is_some_and(|w| w.contains("pair at 0, 180 degrees")), "rectangle: {w:?}");
    let hex: Vec<(f64, f64)> = (0..6).map(|k| { let a = std::f64::consts::TAU * k as f64 / 6.0; (10.0 * a.cos(), 10.0 * a.sin()) }).collect();
    let (_, w) = go(&hex, &hex, 0.0, r#","twist":20"#);
    assert!(w.is_some_and(|w| w.contains("-120, -60, 0, 60, 120, 180")), "hexagon");
}
