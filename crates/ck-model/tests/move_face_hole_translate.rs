//! Move Face in translate mode on the wall of a round through hole: the hole moves square to its axis (closed and cut again at
//! the moved place), and may break out through a side face. A hole that would end inside material is refused.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;
use std::f64::consts::PI;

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

fn circle(id: &str, x: f64, y: f64, r: f64) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":{x},"y":{y}}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}],"constraints":[]}}"#)
}

/// A 60 x 40 x 25 block with a radius 5 through hole at (30, 20), its wall moved by `by`.
fn block_hole_moved(by: [f64; 3]) -> (Option<Body>, Vec<String>) {
    run(&format!(
        r#"{},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":25}},{},{{"type":"extrude","id":"E2","op":"cut","sketch":"S2","end":"blind","depth":25,"flip":true}},{{"type":"moveFace","id":"M1","faces":["E2.S.e1"],"mode":"translate","translate":[{},{},{}]}}"#,
        rect("S1", r#"{"kind":"std","id":"top"}"#, 0.0, 0.0, 60.0, 40.0),
        circle("S2", 30.0, 20.0, 5.0),
        by[0],
        by[1],
        by[2]
    ))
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

/// The axis (a point, the direction) of the hole wall named `E2.S.e1`.
fn hole_axis(b: &Body) -> (ck_geom::Vec3, ck_geom::Vec3) {
    let f = b.find_face("E2.S.e1").expect("the moved wall keeps its name");
    match &b.face(f).surface {
        ck_geom::surface::Surface::Cylinder { frame, r } => {
            assert!((r - 5.0).abs() < 1e-12);
            (frame.o, frame.z)
        }
        s => panic!("wall is a {}", s.kind()),
    }
}

#[test]
fn hole_wall_moves_inside_the_block() {
    let (b, errs) = block_hole_moved([-15.0, 0.0, 0.0]);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    clean(&b);
    let want = 60000.0 - 625.0 * PI;
    assert!((vol(&b) - want).abs() < 1e-7 * want, "{} vs {want}", vol(&b));
    // the axis moved by (-15, 0, 0) square to itself (the sketch plane `top` is the x-z plane)
    let (o1, a) = hole_axis(&b);
    let (o0, _) = hole_axis(&block_hole_moved([0.0, 0.0, 0.0]).0.unwrap());
    let d = o1 - o0;
    let d = d - a * d.dot(a);
    assert!((d - ck_geom::Vec3::new(-15.0, 0.0, 0.0)).len() < 1e-9, "{d:?}");
}

#[test]
fn hole_wall_moved_along_its_axis_changes_nothing_but_the_side_part_moves() {
    let (b, errs) = block_hole_moved([-15.0, 7.0, 0.0]);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    let want = 60000.0 - 625.0 * PI;
    assert!((vol(&b) - want).abs() < 1e-7 * want, "{} vs {want}", vol(&b));
}

#[test]
fn hole_wall_breaks_out_through_a_side() {
    // centre at x = 3: the segment beyond x = 0 (chord 3 from the centre) is not material
    let (b, errs) = block_hole_moved([-27.0, 0.0, 0.0]);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    clean(&b);
    let seg = 25.0 * (4.0f64 / 3.0).atan() - 12.0;
    let want = 60000.0 - 25.0 * (25.0 * PI - seg);
    assert!((vol(&b) - want).abs() < 1e-7 * want, "{} vs {want}", vol(&b));
    assert_eq!(b.lump_ids().count(), 1);
}

#[test]
fn hole_wall_breaks_out_by_a_hundredth() {
    let (b, errs) = block_hole_moved([-25.01, 0.0, 0.0]);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    clean(&b);
    let d: f64 = 4.99;
    let seg = 25.0 * (d / 5.0).acos() - d * (25.0 - d * d).sqrt();
    let want = 60000.0 - 25.0 * (25.0 * PI - seg);
    assert!((vol(&b) - want).abs() < 1e-7 * want, "{} vs {want}", vol(&b));
}

#[test]
fn hole_moved_under_a_raised_block_is_refused() {
    // a 40 x 30 x 10 slab with a 10 x 30 x 10 block on its left end; the hole through the slab at x = 30 moved to x = 5 would
    // end at z = 10 inside the block: its top plane does not reach there
    let (b0, e0) = run(&format!(
        r#"{},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":10}},{},{{"type":"extrude","id":"E2","op":"cut","sketch":"S2","end":"blind","depth":10,"flip":true}},{},{{"type":"extrude","id":"E3","op":"add","sketch":"S3","end":"blind","depth":10}}"#,
        rect("S1", r#"{"kind":"std","id":"top"}"#, 0.0, 0.0, 40.0, 30.0),
        circle("S2", 30.0, 15.0, 3.0),
        rect("S3", r#"{"kind":"face","id":"E1.C1"}"#, 0.0, 0.0, 10.0, 30.0),
    ));
    assert!(e0.is_empty(), "{e0:?}");
    let v0 = vol(&b0.unwrap());
    let (b, errs) = run(&format!(
        r#"{},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":10}},{},{{"type":"extrude","id":"E2","op":"cut","sketch":"S2","end":"blind","depth":10,"flip":true}},{},{{"type":"extrude","id":"E3","op":"add","sketch":"S3","end":"blind","depth":10}},{{"type":"moveFace","id":"M1","faces":["E2.S.e1"],"mode":"translate","translate":[-25,0,0]}}"#,
        rect("S1", r#"{"kind":"std","id":"top"}"#, 0.0, 0.0, 40.0, 30.0),
        circle("S2", 30.0, 15.0, 3.0),
        rect("S3", r#"{"kind":"face","id":"E1.C1"}"#, 0.0, 0.0, 10.0, 30.0),
    ));
    assert!(errs.iter().any(|e| e.starts_with("moveFace")), "{errs:?}");
    // the model is unchanged
    assert!((vol(&b.unwrap()) - v0).abs() < 1e-9 * v0);
}

fn classify(b: &Body, p: ck_geom::Vec3) -> ck_topo::region::Containment {
    ck_topo::region::classify(b, p, 1e-6)
}

fn is_in(b: &Body, x: f64, y: f64, z: f64) -> bool {
    matches!(classify(b, ck_geom::Vec3::new(x, y, z)), ck_topo::region::Containment::Inside)
}

fn is_out(b: &Body, x: f64, y: f64, z: f64) -> bool {
    matches!(classify(b, ck_geom::Vec3::new(x, y, z)), ck_topo::region::Containment::Outside)
}

/// Two 40 x 40 x 25 blocks in one part (X 0..40 and 50..90), a through hole of radius `r` at sketch (`x`, 20) in the left one
/// (world (x, *, -20)), its wall moved by `by` (`None`: not moved).
fn two_blocks(x: f64, r: f64, by: Option<[f64; 3]>) -> (Option<Body>, Vec<String>) {
    let mv = by.map_or(String::new(), |t| format!(r#",{{"type":"moveFace","id":"M1","faces":["E2.S.e1"],"mode":"translate","translate":[{},{},{}]}}"#, t[0], t[1], t[2]));
    run(&format!(
        r#"{},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":25}},{},{{"type":"extrude","id":"E1b","op":"add","sketch":"S1b","end":"blind","depth":25}},{},{{"type":"extrude","id":"E2","op":"cut","sketch":"S2","end":"blind","depth":25,"flip":true}}{mv}"#,
        rect("S1", r#"{"kind":"std","id":"top"}"#, 0.0, 0.0, 40.0, 40.0),
        rect("S1b", r#"{"kind":"std","id":"top"}"#, 50.0, 0.0, 90.0, 40.0),
        circle("S2", x, 20.0, r),
    ))
}

#[test]
fn hole_moved_into_another_body_is_refused() {
    // review repro: the hole of the left block moved 50 to the right lands in the right block. Closing and cutting the whole
    // part filled the left block and holed the right one (same total volume, no error). Moving a face of one body must not
    // change another: the hole is cut in its own block only, where the moved place has no material, so the move is refused.
    let (b0, e0) = two_blocks(20.0, 5.0, None);
    assert!(e0.is_empty(), "{e0:?}");
    let v0 = vol(&b0.unwrap());
    let (b, errs) = two_blocks(20.0, 5.0, Some([50.0, 0.0, 0.0]));
    assert!(errs.iter().any(|e| e.starts_with("moveFace")), "{errs:?}");
    let b = b.unwrap();
    assert!((vol(&b) - v0).abs() < 1e-9 * v0);
    // the model is unchanged: the hole is still in the left block, the right block is whole
    assert!(is_out(&b, 20.0, 12.5, -20.0) && is_in(&b, 70.0, 12.5, -20.0));
    assert_eq!(b.lump_ids().count(), 2);
}

#[test]
fn hole_moved_across_the_gap_notches_its_own_body_only() {
    // review repro (variant): a hole of radius 6 at x 33 moved by 12 reaches x 39..51, past the left block (x 0..40), across the
    // gap and into the right block (x 50..90). It breaks out through the left block's side; the right block stays whole.
    let (b, errs) = two_blocks(33.0, 6.0, Some([12.0, 0.0, 0.0]));
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    clean(&b);
    assert_eq!(b.lump_ids().count(), 2);
    assert!(is_out(&b, 39.5, 12.5, -20.0), "the left block is notched");
    assert!(is_in(&b, 50.5, 12.5, -20.0), "the right block is not");
    assert!(is_in(&b, 33.0, 12.5, -20.0), "the old hole is closed");
    // the segment of the disc (radius 6, centre 5 beyond the side) inside the left block, through its 25 height
    let seg = 36.0 * (5.0f64 / 6.0).acos() - 5.0 * 11.0f64.sqrt();
    let want = 80000.0 - 25.0 * seg;
    assert!((vol(&b) - want).abs() < 1e-7 * want, "{} vs {want}", vol(&b));
    // the right block's own faces are those it had, unmoved
    let (lo, hi) = b.bbox();
    assert!(lo.x.abs() < 1e-9 && (hi.x - 90.0).abs() < 1e-9, "{lo:?} {hi:?}");
}

#[test]
fn hole_moved_under_an_overhang_is_refused() {
    // review repro: the 60 x 40 x 25 block with a 20 x 50 x 10 block on its top (x 0..20, z 0..-50) that overhangs its back
    // (z -40..-50); the through hole at (45, 30) moved by (-35, 0, -7) to (10, 37) runs under the top block (its top end would be
    // inside it) and across the back edge, where the cutter's top cap lies in the top block's underside and merges into it under
    // that face's name. The moved hole would end inside material: refused, the model unchanged.
    let base = format!(
        r#"{},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":25}},{{"type":"plane","id":"P1","mode":"offset","base":{{"kind":"std","id":"top"}},"offset":25}},{},{{"type":"extrude","id":"E3","op":"add","sketch":"S3","end":"blind","depth":10}},{},{{"type":"extrude","id":"E2","op":"cut","sketch":"S2","end":"blind","depth":25,"flip":true}}"#,
        rect("S1", r#"{"kind":"std","id":"top"}"#, 0.0, 0.0, 60.0, 40.0),
        rect("S3", r#"{"kind":"feature","id":"P1"}"#, 0.0, 0.0, 20.0, 50.0),
        circle("S2", 45.0, 30.0, 5.0),
    );
    let (b0, e0) = run(&base);
    assert!(e0.is_empty(), "{e0:?}");
    let v0 = vol(&b0.unwrap());
    assert!((v0 - (70000.0 - 625.0 * PI)).abs() < 1e-7 * v0, "{v0}");
    let (b, errs) = run(&format!(r#"{base},{{"type":"moveFace","id":"M1","faces":["E2.S.e1"],"mode":"translate","translate":[-35,0,-7]}}"#));
    assert!(errs.iter().any(|e| e.starts_with("moveFace")), "{errs:?}");
    let b = b.unwrap();
    assert!((vol(&b) - v0).abs() < 1e-9 * v0);
    // under the top block, inside the plate: material (the hole did not move there)
    assert!(is_in(&b, 10.0, 24.0, -36.0));
}

#[test]
fn moved_wall_keeps_the_names_it_answered_to() {
    // review repro: the same round hole cut in two goes (y 0..12, then 12..25) is one wall `E2.S.e1` that also answers to
    // `E3.S.e1`. After the move a later feature naming `E3.S.e1` must still find the (moved) wall.
    let two = format!(
        r#"{},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":25}},{},{{"type":"extrude","id":"E2","op":"cut","sketch":"S2","end":"blind","depth":12,"flip":true}},{{"type":"plane","id":"P1","mode":"offset","base":{{"kind":"std","id":"top"}},"offset":12}},{{"type":"sketch","id":"S3","plane":{{"kind":"feature","id":"P1"}},"points":[{{"id":"c","x":30,"y":20}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":5}}],"constraints":[]}},{{"type":"extrude","id":"E3","op":"cut","sketch":"S3","end":"blind","depth":13,"flip":true}}"#,
        rect("S1", r#"{"kind":"std","id":"top"}"#, 0.0, 0.0, 60.0, 40.0),
        circle("S2", 30.0, 20.0, 5.0),
    );
    let (b0, e0) = run(&two);
    assert!(e0.is_empty(), "{e0:?}");
    let b0 = b0.unwrap();
    assert!((vol(&b0) - (60000.0 - 625.0 * PI)).abs() < 1e-7 * 60000.0, "{}", vol(&b0));
    let moved = format!(r#"{two},{{"type":"moveFace","id":"M1","faces":["E2.S.e1","E3.S.e1"],"mode":"translate","translate":[-10,0,0]}}"#);
    let (b1, e1) = run(&moved);
    assert!(e1.is_empty(), "{e1:?}");
    let b1 = b1.unwrap();
    clean(&b1);
    for n in ["E2.S.e1", "E3.S.e1"] {
        let f = b1.find_face(n).unwrap_or_else(|| panic!("{n} names the moved wall"));
        assert!(matches!(b1.face(f).surface, ck_geom::surface::Surface::Cylinder { .. }), "{n}");
    }
    // a later offset of the wall by the second name: the hole grows to radius 6 at the moved place
    let (b2, e2) = run(&format!(r#"{moved},{{"type":"moveFace","id":"M2","faces":["E3.S.e1"],"mode":"offset","distance":-1}}"#));
    assert!(e2.is_empty(), "{e2:?}");
    let b2 = b2.unwrap();
    clean(&b2);
    let want = 60000.0 - 900.0 * PI;
    assert!((vol(&b2) - want).abs() < 1e-7 * want, "{} vs {want}", vol(&b2));
    let f = b2.find_face("E2.S.e1").expect("the wall keeps its name");
    match &b2.face(f).surface {
        ck_geom::surface::Surface::Cylinder { frame, r } => {
            assert!((r - 6.0).abs() < 1e-9, "{r}");
            // the axis at world x 20 (the hole was at x 30, moved by -10)
            let o = frame.o;
            let a = frame.z.normalize();
            let p = o - a * (o - ck_geom::Vec3::new(20.0, 0.0, -20.0)).dot(a);
            assert!(p.dist(ck_geom::Vec3::new(20.0, 0.0, -20.0)) < 1e-9, "{o:?} {a:?}");
        }
        s => panic!("{}", s.kind()),
    }
}

#[test]
fn hole_moved_against_another_hole_builds() {
    // the hole at x 20 moved by 30 to x 50 touches the hole at x 40 along a line (x 45): two round holes, nothing ends inside
    // material (the end-plane check must not read the touching rims as material)
    let (b, errs) = run(&format!(
        r#"{},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":25}},{},{{"type":"extrude","id":"E2","op":"cut","sketch":"S2","end":"blind","depth":25,"flip":true}},{},{{"type":"extrude","id":"E3","op":"cut","sketch":"S3","end":"blind","depth":25,"flip":true}},{{"type":"moveFace","id":"M1","faces":["E2.S.e1"],"mode":"translate","translate":[30,0,0]}}"#,
        rect("S1", r#"{"kind":"std","id":"top"}"#, 0.0, 0.0, 60.0, 40.0),
        circle("S2", 20.0, 20.0, 5.0),
        circle("S3", 40.0, 20.0, 5.0),
    ));
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    clean(&b);
    let want = 60000.0 - 2.0 * 625.0 * PI;
    assert!((vol(&b) - want).abs() < 1e-7 * want, "{} vs {want}", vol(&b));
    assert!(is_in(&b, 20.0, 12.5, -20.0) && is_out(&b, 50.0, 12.5, -20.0) && is_out(&b, 40.0, 12.5, -20.0));
}

#[test]
fn hole_moved_with_a_rim_crescent_under_an_overhang_is_refused() {
    // review round 2 repro: the overhang setup above, the hole moved to (20 + d, *, -40) so its disc reaches under the top block
    // (x < 20) by only 5 - d and straddles the plate's back edge (z -40). The cutter's top cap survives as a thin crescent at
    // the rim, merged into the block's underside: thinner than any ring of sample points. Refused, the model unchanged.
    let base = format!(
        r#"{},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":25}},{{"type":"plane","id":"P1","mode":"offset","base":{{"kind":"std","id":"top"}},"offset":25}},{},{{"type":"extrude","id":"E3","op":"add","sketch":"S3","end":"blind","depth":10}},{},{{"type":"extrude","id":"E2","op":"cut","sketch":"S2","end":"blind","depth":25,"flip":true}}"#,
        rect("S1", r#"{"kind":"std","id":"top"}"#, 0.0, 0.0, 60.0, 40.0),
        rect("S3", r#"{"kind":"feature","id":"P1"}"#, 0.0, 0.0, 20.0, 50.0),
        circle("S2", 45.0, 30.0, 5.0),
    );
    let v0 = vol(&run(&base).0.unwrap());
    for d in [4.95, 4.9, 4.8] {
        let (b, errs) = run(&format!(r#"{base},{{"type":"moveFace","id":"M1","faces":["E2.S.e1"],"mode":"translate","translate":[{},0,-10]}}"#, 20.0 + d - 45.0));
        assert!(errs.iter().any(|e| e.starts_with("moveFace")), "reach {:.2}: {errs:?}", 5.0 - d);
        assert!((vol(&b.unwrap()) - v0).abs() < 1e-9 * v0, "reach {:.2}: the model changed", 5.0 - d);
    }
}
