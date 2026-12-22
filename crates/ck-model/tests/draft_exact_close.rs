//! A draft (or a tapered extrude) whose walls close EXACTLY over the top: a square into an apex, a rectangle into a ridge.
//! The body is the pyramid (or wedge) under the drafted planes; a draft that goes past the closing angle is still refused.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

struct Exec(Brep);
impl FeatureExec for Exec {
    fn face_count(&self) -> Option<usize> {
        self.0.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.0.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.0.exec(s, f)
    }
}

fn run(features: &str) -> (Option<Body>, Vec<String>) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::parse(&src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    (ex.0.body.clone(), r.errors.iter().map(|e| format!("{}: {}", e.error.code, e.error.describe())).collect())
}

fn rect(x1: f64, y1: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"top"}},"constraints":[],"points":[{{"id":"p0","x":0,"y":0}},{{"id":"p1","x":{x1},"y":0}},{{"id":"p2","x":{x1},"y":{y1}}},{{"id":"p3","x":0,"y":{y1}}}],"entities":[{{"type":"line","id":"e1","p1":"p0","p2":"p1"}},{{"type":"line","id":"e2","p1":"p1","p2":"p2"}},{{"type":"line","id":"e3","p1":"p2","p2":"p3"}},{{"type":"line","id":"e4","p1":"p3","p2":"p0"}}]}}"#
    )
}

/// An `a` x `b` x `c` block with its four sides drafted about the bottom by `slope` (inward run per unit of height).
fn drafted_block(a: f64, b: f64, c: f64, slope: f64) -> (Option<Body>, Vec<String>) {
    let deg = slope.atan().to_degrees();
    run(&format!(
        r#"{},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":{c}}},{{"type":"draft","id":"D1","neutral":{{"kind":"std","id":"top"}},"faces":["E1.S.e1","E1.S.e2","E1.S.e3","E1.S.e4"],"angle":{deg}}}"#,
        rect(a, b)
    ))
}

/// An `a` x `b` rectangle extruded `c` with its walls leaning in by `slope`.
fn tapered(a: f64, b: f64, c: f64, slope: f64) -> (Option<Body>, Vec<String>) {
    let deg = slope.atan().to_degrees();
    run(&format!(r#"{},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":{c},"draft":{deg}}}"#, rect(a, b)))
}

fn check(b: &Body, want: f64, zmax: f64) {
    let issues = ck_check::validate(b, ck_model::features::TOL);
    assert!(issues.is_empty(), "{:?}", issues.iter().map(|i| format!("{} {}", i.code, i.entity)).collect::<Vec<_>>());
    let m = ck_tess::mesh::tessellate(b).mesh;
    let open = ck_check::tessellation::check_mesh_why(b, &m.positions, &m.tri_face, &m.failed, &m.failed_why);
    assert!(open.is_empty(), "{:?}", open.iter().map(|i| i.detail.clone()).collect::<Vec<_>>());
    let v = ck_topo::mass::mass_props(b).volume;
    assert!((v - want).abs() < 1e-9 * want, "volume {v} vs {want}");
    // the sketch plane `top` is the x-z plane: the height runs along y
    let (lo, hi) = b.bbox();
    assert!(lo.y.abs() < 1e-9 && (hi.y - zmax).abs() < 1e-9 * zmax.max(1.0), "{lo:?} {hi:?}");
}

#[test]
fn square_block_drafted_into_an_apex() {
    let (b, errs) = drafted_block(30.0, 30.0, 20.0, 0.75);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    check(&b, 6000.0, 20.0);
    assert_eq!(b.face_ids().count(), 5);
}

#[test]
fn oblong_block_drafted_into_a_ridge() {
    // 60 x 40 x 25, slope 0.8: the top is 20 x 0
    let (b, errs) = drafted_block(60.0, 40.0, 25.0, 0.8);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    check(&b, 70000.0 / 3.0, 25.0);
}

#[test]
fn small_square_block_drafted_into_an_apex() {
    let (b, errs) = drafted_block(0.3, 0.3, 0.2, 0.75);
    assert!(errs.is_empty(), "{errs:?}");
    check(&b.unwrap(), 0.006, 0.2);
}

#[test]
fn block_drafted_past_the_apex_is_still_refused() {
    let (_, errs) = drafted_block(30.0, 30.0, 20.0, 0.8);
    assert!(errs.iter().any(|e| e.starts_with("draftTooLarge")), "{errs:?}");
}

#[test]
fn square_tapered_into_an_apex() {
    let (b, errs) = tapered(30.0, 30.0, 20.0, 0.75);
    assert!(errs.is_empty(), "{errs:?}");
    check(&b.unwrap(), 6000.0, 20.0);
}

#[test]
fn rectangle_tapered_into_a_ridge() {
    let (b, errs) = tapered(30.0, 50.0, 20.0, 0.75);
    assert!(errs.is_empty(), "{errs:?}");
    check(&b.unwrap(), 12000.0, 20.0);
}

#[test]
fn rectangle_tapered_to_a_narrow_strip_is_not_a_fold() {
    // 30.00002 x 50.00002: the top is 0.00002 x 20.00002
    let (b, errs) = tapered(30.00002, 50.00002, 20.0, 0.75);
    assert!(errs.is_empty(), "{errs:?}");
    check(&b.unwrap(), 1500002500001.0 / 125000000.0, 20.0);
}

#[test]
fn rectangle_tapered_past_its_ridge_is_still_refused() {
    let (_, errs) = tapered(30.0, 50.0, 20.0, 0.8);
    assert!(errs.iter().any(|e| e.starts_with("draftTooLarge")), "{errs:?}");
}

fn poly(id: &str, plane: &str, pts: &[(f64, f64)]) -> String {
    let p: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    let n = pts.len();
    let e: Vec<String> = (0..n).map(|i| format!(r#"{{"type":"line","id":"e{}","p1":"p{}","p2":"p{}"}}"#, i + 1, i, (i + 1) % n)).collect();
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"constraints":[],"points":[{}],"entities":[{}]}}"#, p.join(","), e.join(","))
}

/// The review's pentagon prism: front-plane profile (0,-15) (30,-15) (30,25) (2.5,25) (0,0) extruded 10, drafted about the
/// neutral plane `top` (y = 0) by atan 0.2. The left wall `E1.S.e5` (below y = 0) hinges on its top edge, which is the lower
/// edge of the steep chamfer `E1.S.e4` (5.71 deg from the pull); turned 11.31 deg about that line it passes the chamfer, so
/// the edge between them turns reflex and the true draft is not convex. The two end caps close exactly over the top.
fn pentagon_drafted(faces: &str, extra: &str) -> (Option<Body>, Vec<String>) {
    let deg = 0.2f64.atan().to_degrees();
    run(&format!(
        r#"{},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":10}},{{"type":"draft","id":"D1","neutral":{{"kind":"std","id":"top"}},"faces":[{faces}],"angle":{deg}{extra}}}"#,
        poly("S1", r#"{"kind":"std","id":"front"}"#, &[(0.0, -15.0), (30.0, -15.0), (30.0, 25.0), (2.5, 25.0), (0.0, 0.0)])
    ))
}

#[test]
fn closing_draft_that_turns_an_edge_reflex_is_refused() {
    // review repro d1b: the polytope of the drafted planes is convex and 2.7 % too small (9549.17 against the limit of the drafts
    // that build, 9810.83): the chamfer's extended plane cuts off the wall's lower material. Refused, as on ci/main.
    let (b, errs) = pentagon_drafted(r#""E1.S.e5","E1.C0","E1.C1""#, "");
    assert!(errs.iter().any(|e| e.starts_with("draftTooLarge")), "{errs:?} {:?}", b.as_ref().map(|b| ck_topo::mass::mass_props(b).volume));
    // with the right wall drafted too (d1): 9655.83 against 9917.5
    let (b, errs) = pentagon_drafted(r#""E1.S.e5","E1.S.e2","E1.C0","E1.C1""#, "");
    assert!(errs.iter().any(|e| e.starts_with("draftTooLarge")), "{errs:?} {:?}", b.as_ref().map(|b| ck_topo::mass::mass_props(b).volume));
}

#[test]
fn opt_in_closing_draft_that_turns_an_edge_reflex_is_refused() {
    // the older `closing: true` path takes the same polytope: refused the same way
    let (b, errs) = pentagon_drafted(r#""E1.S.e5","E1.C0","E1.C1""#, r#","closing":true"#);
    assert!(errs.iter().any(|e| e.starts_with("draftTooLarge")), "{errs:?} {:?}", b.as_ref().map(|b| ck_topo::mass::mass_props(b).volume));
}

#[test]
fn draft_short_of_the_reflex_edge_still_builds() {
    // a hair short of closing the existing engine builds the non-convex draft (the limit is 9810.83)
    let deg = 0.2f64.atan().to_degrees() - 1e-3;
    let (b, errs) = run(&format!(
        r#"{},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":10}},{{"type":"draft","id":"D1","neutral":{{"kind":"std","id":"top"}},"faces":["E1.S.e5","E1.C0","E1.C1"],"angle":{deg}}}"#,
        poly("S1", r#"{"kind":"std","id":"front"}"#, &[(0.0, -15.0), (30.0, -15.0), (30.0, 25.0), (2.5, 25.0), (0.0, 0.0)])
    ));
    assert!(errs.is_empty(), "{errs:?}");
    let v = ck_topo::mass::mass_props(&b.unwrap()).volume;
    assert!((v - (9810.0 + 5.0 / 6.0)).abs() < 0.5, "{v}");
}

/// A 30 x 30 square ring round a 10 x 10 hole with a slit 1 wide (a C), extruded 20 with its walls drafted out so the slit is
/// `g` wide at the top.
fn slit_ring(g: f64) -> (Option<Body>, Vec<String>) {
    let c = [(0.0, 0.0), (30.0, 0.0), (30.0, 30.0), (15.5, 30.0), (15.5, 20.0), (20.0, 20.0), (20.0, 10.0), (10.0, 10.0), (10.0, 20.0), (14.5, 20.0), (14.5, 30.0), (0.0, 30.0)];
    let k: f64 = (1.0 - g) / 40.0;
    run(&format!(
        r#"{},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":20,"draft":{},"draftOut":true}}"#,
        poly("S1", r#"{"kind":"std","id":"top"}"#, &c),
        k.atan().to_degrees()
    ))
}

#[test]
fn slit_tapered_below_the_tolerance_is_refused() {
    // review repro d5: two walls closer than the model tolerance are one wall to every later operation (they read as touching):
    // the cap fold check keeps its line bound at the tolerance, so such a slit is still refused
    for g in [5e-7, 1e-7, 1e-8] {
        let (b, errs) = slit_ring(g);
        assert!(errs.iter().any(|e| e.starts_with("draftTooLarge")), "gap {g:e}: {errs:?} {:?}", b.as_ref().map(|b| ck_topo::mass::mass_props(b).volume));
    }
    // a slit wider than the tolerance builds (on ci/main the coarse bound of 1e-6 x the longest segment refused 2e-5)
    for g in [2e-5, 2e-6] {
        let (b, errs) = slit_ring(g);
        assert!(errs.is_empty(), "gap {g:e}: {errs:?}");
        let issues = ck_check::validate(&b.unwrap(), ck_model::features::TOL);
        assert!(issues.is_empty(), "gap {g:e}: {:?}", issues.iter().map(|i| format!("{} {}", i.code, i.entity)).collect::<Vec<_>>());
    }
}

#[test]
fn drafts_whose_edges_keep_their_turn_still_close_exactly() {
    // the cases the review found right (no edge turns over): the edge check must not refuse them
    let block = |a: f64, b: f64| format!(r#"{},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":20}}"#, rect(a, b));
    let plane = |off: f64| format!(r#"{{"type":"plane","id":"P1","mode":"offset","base":{{"kind":"std","id":"top"}},"offset":{off}}}"#);
    let draft = |neutral: &str, faces: &str, deg: f64| format!(r#"{{"type":"draft","id":"D1","neutral":{neutral},"faces":[{faces}],"angle":{deg}}}"#);
    let top = r#"{"kind":"std","id":"top"}"#;
    let p1 = r#"{"kind":"feature","id":"P1"}"#;
    let sides = r#""E1.S.e1","E1.S.e2","E1.S.e3","E1.S.e4""#;
    let cases = [
        // the two long sides of 30 x 50 x 20 into a ridge
        ("two sides", format!("{},{}", block(30.0, 50.0), draft(top, r#""E1.S.e2","E1.S.e4""#, 0.75f64.atan().to_degrees())), 15000.0),
        // one side of 30 x 40 x 20 onto the opposite edge: a wedge
        ("one side", format!("{},{}", block(30.0, 40.0), draft(top, r#""E1.S.e4""#, 1.5f64.atan().to_degrees())), 12000.0),
        // neutral plane at mid height: the apex at the top, the base grown to 60 x 60
        ("middle neutral", format!("{},{},{}", block(30.0, 30.0), plane(10.0), draft(p1, sides, 1.5f64.atan().to_degrees())), 24000.0),
        // neutral plane at the top, a negative angle: the apex at the bottom
        ("top neutral", format!("{},{},{}", block(30.0, 30.0), plane(20.0), draft(p1, sides, -(0.75f64.atan().to_degrees()))), 6000.0),
    ];
    for (name, src, want) in cases {
        let (b, errs) = run(&src);
        assert!(errs.is_empty(), "{name}: {errs:?}");
        let b = b.unwrap();
        let issues = ck_check::validate(&b, ck_model::features::TOL);
        assert!(issues.is_empty(), "{name}: {:?}", issues.iter().map(|i| format!("{} {}", i.code, i.entity)).collect::<Vec<_>>());
        let v = ck_topo::mass::mass_props(&b).volume;
        assert!((v - want).abs() < 1e-9 * want, "{name}: volume {v} vs {want}");
    }
}
