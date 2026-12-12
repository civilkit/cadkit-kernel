//! Move Face past a neighbouring side. A planar face whose neighbours cannot follow (the moved wall meets another side, or
//! passes it) is built as a step instead (the face's outline swept along its normal, joined or cut); a result that is not a
//! closed mesh is refused instead of returned.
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

fn rect(id: &str, plane: &str, x0: f64, y0: f64, x1: f64, y1: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{plane},"constraints":[],"points":[{{"id":"p0","x":{x0},"y":{y0}}},{{"id":"p1","x":{x1},"y":{y0}}},{{"id":"p2","x":{x1},"y":{y1}}},{{"id":"p3","x":{x0},"y":{y1}}}],"entities":[{{"type":"line","id":"e1","p1":"p0","p2":"p1"}},{{"type":"line","id":"e2","p1":"p1","p2":"p2"}},{{"type":"line","id":"e3","p1":"p2","p2":"p3"}},{{"type":"line","id":"e4","p1":"p3","p2":"p0"}}]}}"#
    )
}

/// A slab 40 x 30 x 10 with a block `bx0..bx1` x `by0..by1` x 10 on top.
fn slab_block(bx: (f64, f64), by: (f64, f64)) -> String {
    format!(
        r#"{},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":10}},{},{{"type":"extrude","id":"E2","op":"add","sketch":"S2","end":"blind","depth":10}}"#,
        rect("S1", r#"{"kind":"std","id":"top"}"#, 0.0, 0.0, 40.0, 30.0),
        rect("S2", r#"{"kind":"face","id":"E1.C1"}"#, bx.0, by.0, bx.1, by.1)
    )
}

fn mv(base: &str, face: &str, d: f64) -> (Option<Body>, Vec<String>) {
    run(&format!(r#"{base},{{"type":"moveFace","id":"M1","faces":["{face}"],"mode":"offset","distance":{d}}}"#))
}

fn vol(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

fn clean(b: &Body) {
    let issues = ck_check::validate(b, ck_model::features::TOL);
    assert!(issues.is_empty(), "{:?}", issues.iter().map(|i| format!("{} {}", i.code, i.entity)).collect::<Vec<_>>());
    let m = ck_tess::mesh::tessellate(b).mesh;
    let open = ck_check::tessellation::check_mesh_why(b, &m.positions, &m.tri_face, &m.failed, &m.failed_why);
    assert!(open.is_empty(), "{:?}", open.iter().map(|i| i.detail.clone()).collect::<Vec<_>>());
}

#[test]
fn a_block_end_moved_past_the_slab_side_is_built_as_a_step() {
    let base = slab_block((0.0, 20.0), (0.0, 30.0));
    for (d, want) in [(19.9, 12000.0 + 39.9 * 300.0), (25.0, 12000.0 + 45.0 * 300.0)] {
        let (b, errs) = mv(&base, "E2.S.e2", d);
        assert!(errs.is_empty(), "d {d}: {errs:?}");
        let b = b.unwrap();
        clean(&b);
        assert!((vol(&b) - want).abs() < 1e-3 * want, "d {d}: {} vs {want}", vol(&b));
    }
}

#[test]
fn a_block_end_moved_exactly_flush_with_the_slab_side_builds_or_is_refused_clearly() {
    let (b, errs) = mv(&slab_block((0.0, 20.0), (0.0, 30.0)), "E2.S.e2", 20.0);
    match b {
        Some(b) if errs.is_empty() => {
            clean(&b);
            assert!((vol(&b) - 24000.0).abs() < 1e-3 * 24000.0, "{}", vol(&b));
        }
        _ => assert!(errs.iter().all(|e| e.starts_with("moveFaceFailed")), "{errs:?}"),
    }
}

#[test]
fn a_block_side_moved_past_the_slab_edge_never_returns_an_open_result() {
    // inset block: its +x side moved by more than the slab edge is away
    let base = slab_block((10.0, 30.0), (5.0, 25.0));
    for d in [9.9, 10.0, 10.001, 12.0, -10.0, -12.0] {
        let (b, errs) = mv(&base, "E2.S.e2", d);
        match b {
            Some(b) if errs.is_empty() => clean(&b),
            _ => assert!(errs.iter().all(|e| e.starts_with("moveFaceFailed") || e.starts_with("moveFaceUnsupported")), "d {d}: {errs:?}"),
        }
    }
}

#[test]
fn a_filleted_pad_wall_pushed_past_the_slab_edge_is_refused_not_returned_open() {
    let base = format!(
        r#"{},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":5}},{},{{"type":"extrude","id":"E2","op":"add","sketch":"S2","end":"blind","depth":10}},{{"type":"fillet","id":"F1","radius":2,"edges":[{{"faces":["E2.S.e1","E2.S.e2"]}},{{"faces":["E2.S.e2","E2.S.e3"]}},{{"faces":["E2.S.e3","E2.S.e4"]}},{{"faces":["E2.S.e4","E2.S.e1"]}}]}}"#,
        rect("S1", r#"{"kind":"std","id":"top"}"#, 0.0, 0.0, 60.0, 40.0),
        rect("S2", r#"{"kind":"face","id":"E1.C1"}"#, 10.0, 10.0, 30.0, 30.0)
    );
    let (b, errs) = run(&base);
    assert!(errs.is_empty(), "{errs:?}");
    clean(&b.unwrap());
    for d in [29.0, 30.0, 31.0, 35.0] {
        let (b, errs) = mv(&base, "E2.S.e2", d);
        match b {
            Some(b) if errs.is_empty() => clean(&b),
            _ => assert!(errs.iter().all(|e| e.starts_with("moveFaceFailed") || e.starts_with("moveFaceUnsupported")), "d {d}: {errs:?}"),
        }
    }
}

#[test]
fn barrel_shrunk_restores_dense_sphere_pcurves() {
    let feats = r#"{"type":"sphere","id":"F1","op":"add","center":[0,0,0],"radius":5},{"type":"plane","id":"F2","mode":"frame","origin":[0,0,3],"xDir":[1,0,0],"yDir":[0,1,0]},{"type":"sketch","id":"F3","plane":{"kind":"feature","id":"F2"},"points":[{"id":"p0","x":-10,"y":-10},{"id":"p1","x":10,"y":-10},{"id":"p2","x":10,"y":10},{"id":"p3","x":-10,"y":10}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"}],"constraints":[]},{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"blind","depth":7,"flip":true},{"type":"plane","id":"F5","mode":"frame","origin":[0,0,-10],"xDir":[1,0,0],"yDir":[0,1,0]},{"type":"sketch","id":"F6","plane":{"kind":"feature","id":"F5"},"points":[{"id":"p0","x":-10,"y":-10},{"id":"p1","x":10,"y":-10},{"id":"p2","x":10,"y":10},{"id":"p3","x":-10,"y":10}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"}],"constraints":[]},{"type":"extrude","id":"F7","op":"cut","sketch":"F6","end":"blind","depth":7,"flip":true},{"type":"moveFace","id":"F8","faces":["F1.S.e1","F4.C0","F7.C1"],"mode":"offset","distance":-1}"#;
    let (b, errs) = run(feats);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    clean(&b);
    let m = ck_topo::mass::mass_props(&b);
    let want_v = std::f64::consts::PI * 176.0 / 3.0;
    let want_a = std::f64::consts::PI * 56.0;
    assert!((m.volume - want_v).abs() < 1e-6 * want_v, "vol {} vs {want_v}", m.volume);
    assert!((m.area - want_a).abs() < 1e-6 * want_a, "area {} vs {want_a}", m.area);
}
