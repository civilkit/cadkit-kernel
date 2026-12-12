//! Delete Face with `mode: "heal"`: the faces are removed and the neighbours extend to close the gap, so the body stays a closed
//! valid solid (a fillet or chamfer goes back to the sharp edge, a hole wall or a boss disappears). When the neighbours do not
//! meet (a hole wall without its floor, a boss wall without its cap) the feature is refused with `healGap`, naming the faces that
//! stop it, and the model is unchanged.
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

fn run(features: &str) -> (Option<Body>, Vec<(String, String)>) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::parse(&src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    (ex.0.body.clone(), r.errors.iter().map(|e| (e.error.code.to_string(), e.error.describe())).collect())
}

fn rect(id: &str, plane: &str, x0: f64, y0: f64, x1: f64, y1: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{plane},"constraints":[],"points":[{{"id":"p0","x":{x0}, "y":{y0}}},{{"id":"p1","x":{x1},"y":{y0}}},{{"id":"p2","x":{x1},"y":{y1}}},{{"id":"p3","x":{x0},"y":{y1}}}],"entities":[{{"type":"line","id":"e1","p1":"p0","p2":"p1"}},{{"type":"line","id":"e2","p1":"p1","p2":"p2"}},{{"type":"line","id":"e3","p1":"p2","p2":"p3"}},{{"type":"line","id":"e4","p1":"p3","p2":"p0"}}]}}"#
    )
}

fn circle(id: &str, plane: &str, x: f64, y: f64, r: f64) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"constraints":[],"points":[{{"id":"c0","x":{x},"y":{y}}}],"entities":[{{"type":"circle","id":"k0","c":"c0","r":{r}}}]}}"#)
}

const TOP: &str = r#"{"kind":"std","id":"top"}"#;
const SLAB_VOL: f64 = 40.0 * 30.0 * 10.0;

/// A slab 40 x 30 x 10 (face names `E1.C1` top, `E1.C2` bottom, `E1.S.e1..4` sides).
fn slab() -> String {
    format!(r#"{},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":10}}"#, rect("S1", TOP, 0.0, 0.0, 40.0, 30.0))
}

/// A cylinder radius 10, 20 tall.
fn cyl() -> String {
    format!(r#"{},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":20}}"#, circle("S1", TOP, 0.0, 0.0, 10.0))
}

fn del(base: &str, faces: &[&str]) -> (Option<Body>, Vec<(String, String)>) {
    let names: Vec<String> = faces.iter().map(|f| format!("\"{f}\"")).collect();
    run(&format!(r#"{base},{{"type":"deleteFace","id":"D1","faces":[{}],"mode":"heal"}}"#, names.join(",")))
}

fn vol(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

fn names(b: &Body) -> Vec<String> {
    b.face_ids().map(|f| b.face_id_str(f)).collect()
}

fn clean(b: &Body) {
    let issues = ck_check::validate(b, ck_model::features::TOL);
    assert!(issues.is_empty(), "{:?}", issues.iter().map(|i| format!("{} {}", i.code, i.entity)).collect::<Vec<_>>());
    let m = ck_tess::mesh::tessellate(b).mesh;
    let open = ck_check::tessellation::check_mesh_why(b, &m.positions, &m.tri_face, &m.failed, &m.failed_why);
    assert!(open.is_empty(), "{:?}", open.iter().map(|i| i.detail.clone()).collect::<Vec<_>>());
}

fn blend_face(base: &str) -> String {
    let (b, errs) = run(base);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    names(&b).into_iter().find(|n| n.starts_with("F2.")).unwrap_or_else(|| panic!("no blend face in {:?}", names(&b)))
}

#[test]
fn deleting_a_fillet_gives_back_the_sharp_edge() {
    let base = format!(r#"{},{{"type":"fillet","id":"F2","radius":2,"edges":[{{"faces":["E1.C1","E1.S.e1"],"at":[20,0,10]}}]}}"#, slab());
    let f = blend_face(&base);
    let (b, errs) = del(&base, &[&f]);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    clean(&b);
    assert_eq!(b.face_ids().count(), 6, "{:?}", names(&b));
    assert!((vol(&b) - SLAB_VOL).abs() < 1e-6 * SLAB_VOL, "{}", vol(&b));
}

#[test]
fn deleting_a_chamfer_gives_back_the_sharp_edge() {
    let base = format!(r#"{},{{"type":"chamfer","id":"F2","distance":2,"edges":[{{"faces":["E1.C1","E1.S.e1"],"at":[20,0,10]}}]}}"#, slab());
    let f = blend_face(&base);
    let (b, errs) = del(&base, &[&f]);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    clean(&b);
    assert_eq!(b.face_ids().count(), 6);
    assert!((vol(&b) - SLAB_VOL).abs() < 1e-6 * SLAB_VOL, "{}", vol(&b));
}

#[test]
fn deleting_a_concave_fillet_removes_the_material_it_added() {
    // a block on the slab with a fillet at its foot: removing the fillet leaves the sharp inside corner
    let base = format!(
        r#"{},{},{{"type":"extrude","id":"E2","op":"add","sketch":"S2","end":"blind","depth":10}},{{"type":"fillet","id":"F2","radius":2,"edges":[{{"faces":["E1.C1","E2.S.e1"],"at":[20,10,10]}}]}}"#,
        slab(),
        rect("S2", r#"{"kind":"face","id":"E1.C1"}"#, 10.0, 10.0, 30.0, 20.0)
    );
    let f = blend_face(&base);
    let (b, errs) = del(&base, &[&f]);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    clean(&b);
    assert!((vol(&b) - (SLAB_VOL + 20.0 * 10.0 * 10.0)).abs() < 1e-6 * SLAB_VOL, "{}", vol(&b));
}

#[test]
fn deleting_the_fillet_round_a_cylinder_rim_heals_against_a_curved_neighbour() {
    let base = format!(r#"{},{{"type":"fillet","id":"F2","radius":2,"edges":[{{"faces":["E1.C1","E1.S.k0"],"at":[10,0,20]}}]}}"#, cyl());
    let f = blend_face(&base);
    let (b, errs) = del(&base, &[&f]);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    clean(&b);
    assert_eq!(b.face_ids().count(), 3, "{:?}", names(&b));
    let want = std::f64::consts::PI * 100.0 * 20.0;
    assert!((vol(&b) - want).abs() < 1e-6 * want, "{} vs {want}", vol(&b));
}

#[test]
fn deleting_a_through_hole_wall_heals_to_the_solid_slab() {
    let base = format!(r#"{},{},{{"type":"extrude","id":"E2","op":"cut","sketch":"S2","end":"through"}}"#, slab(), circle("S2", r#"{"kind":"face","id":"E1.C1"}"#, 20.0, 15.0, 5.0));
    let (b, errs) = run(&base);
    assert!(errs.is_empty(), "{errs:?}");
    let hole = names(&b.unwrap()).into_iter().find(|n| n.starts_with("E2.")).unwrap();
    let (b, errs) = del(&base, &[&hole]);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    clean(&b);
    assert_eq!(b.face_ids().count(), 6, "{:?}", names(&b));
    assert!((vol(&b) - SLAB_VOL).abs() < 1e-6 * SLAB_VOL, "{}", vol(&b));
}

#[test]
fn deleting_a_whole_blind_hole_heals_but_its_wall_alone_is_refused() {
    let base = format!(r#"{},{},{{"type":"extrude","id":"E2","op":"cut","sketch":"S2","end":"blind","depth":4}}"#, slab(), circle("S2", r#"{"kind":"face","id":"E1.C1"}"#, 20.0, 15.0, 5.0));
    let (b, errs) = run(&base);
    assert!(errs.is_empty(), "{errs:?}");
    let hole: Vec<String> = names(&b.unwrap()).into_iter().filter(|n| n.starts_with("E2.")).collect();
    assert_eq!(hole.len(), 2, "{hole:?}");
    let refs: Vec<&str> = hole.iter().map(|s| s.as_str()).collect();
    let (b, errs) = del(&base, &refs);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    clean(&b);
    assert_eq!(b.face_ids().count(), 6);
    assert!((vol(&b) - SLAB_VOL).abs() < 1e-6 * SLAB_VOL, "{}", vol(&b));
    // the wall alone: the floor is parallel to the top, the two never meet
    let wall = hole.iter().find(|n| n.contains(".S.")).unwrap().clone();
    let (b, errs) = del(&base, &[&wall]);
    assert_eq!(errs.len(), 1, "{errs:?}");
    assert_eq!(errs[0].0, "healGap", "{errs:?}");
    // the model keeps the body it had before the refused feature
    assert!(b.is_some());
    assert!((vol(&b.unwrap()) - (SLAB_VOL - std::f64::consts::PI * 25.0 * 4.0)).abs() < 1e-3);
}

#[test]
fn deleting_a_whole_boss_heals_but_a_boss_side_wall_alone_is_refused() {
    let base = format!(r#"{},{},{{"type":"extrude","id":"E2","op":"add","sketch":"S2","end":"blind","depth":6}}"#, slab(), rect("S2", r#"{"kind":"face","id":"E1.C1"}"#, 10.0, 10.0, 30.0, 20.0));
    let (b, errs) = run(&base);
    assert!(errs.is_empty(), "{errs:?}");
    let boss: Vec<String> = names(&b.unwrap()).into_iter().filter(|n| n.starts_with("E2.")).collect();
    assert_eq!(boss.len(), 5, "{boss:?}");
    let refs: Vec<&str> = boss.iter().map(|s| s.as_str()).collect();
    let (b, errs) = del(&base, &refs);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    clean(&b);
    assert_eq!(b.face_ids().count(), 6);
    assert!((vol(&b) - SLAB_VOL).abs() < 1e-6 * SLAB_VOL, "{}", vol(&b));
    // one side wall alone: the cap and the base top never meet, so nothing can close the gap
    let (b, errs) = del(&base, &["E2.S.e1"]);
    assert_eq!(errs.len(), 1, "{errs:?}");
    assert_eq!(errs[0].0, "healGap", "{errs:?}");
    assert!(b.is_some());
}

#[test]
fn heal_of_a_surface_body_and_unknown_modes_are_refused() {
    let (_, errs) = run(&format!(r#"{},{{"type":"deleteFace","id":"D1","faces":["E1.C1"],"mode":"sideways"}}"#, slab()));
    assert_eq!(errs.len(), 1, "{errs:?}");
    // deleting a plain face of a block: the side faces never close over the gap
    let (_, errs) = del(&slab(), &["E1.C1"]);
    assert_eq!(errs.len(), 1, "{errs:?}");
    assert_eq!(errs[0].0, "healGap", "{errs:?}");
}

#[test]
fn mode_delete_still_leaves_an_open_sheet() {
    let (b, errs) = run(&format!(r#"{},{{"type":"deleteFace","id":"D1","faces":["E1.C1"],"mode":"delete"}}"#, slab()));
    assert!(errs.is_empty(), "{errs:?}");
    assert!(b.is_none());
}

// ------------------------------------------------------------------------------ refusals and odd selections

fn cut_hole(r: f64, depth: f64, id: &str, sk: &str, on: &str, x: f64, y: f64) -> String {
    format!(r#",{},{{"type":"extrude","id":"{id}","op":"cut","sketch":"{sk}","end":"blind","depth":{depth}}}"#, circle(sk, on, x, y, r))
}

#[test]
fn a_free_form_wall_with_nothing_to_meet_is_refused_with_a_gap_not_approximated() {
    // a closed spline profile extruded: its wall is a free-form face, and the top cap is deleted against it
    let n = 8;
    let pts: Vec<String> = (0..n)
        .map(|i| {
            let a = i as f64 * std::f64::consts::TAU / n as f64;
            let r = 20.0 + 3.0 * (3.0 * a).cos();
            format!(r#"{{"id":"p{i}","x":{:.9},"y":{:.9}}}"#, r * a.cos(), r * a.sin())
        })
        .collect();
    let ids: Vec<String> = (0..n).map(|i| format!(r#""p{i}""#)).collect();
    let base = format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{{"type":"spline","id":"e1","pts":[{}],"closed":true}}],"constraints":[]}},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":15}}"#,
        pts.join(","),
        ids.join(",")
    );
    let (_, errs) = run(&base);
    assert!(errs.is_empty(), "{errs:?}");
    let (b, errs) = del(&base, &["F2.C1"]);
    assert_eq!(errs.len(), 1, "{errs:?}");
    assert_eq!(errs[0].0, "healGap", "{errs:?}");
    assert!(b.is_some(), "the body before the refused feature stays");
}

#[test]
fn a_counterbore_step_heals_to_the_narrow_hole_and_its_step_alone_is_refused() {
    let base = format!(
        "{}{}{}",
        slab(),
        cut_hole(4.0, 8.0, "E2", "S2", r#"{"kind":"face","id":"E1.C1"}"#, 20.0, 15.0),
        cut_hole(8.0, 3.0, "E3", "S3", r#"{"kind":"face","id":"E1.C1"}"#, 20.0, 15.0)
    );
    let (b, errs) = run(&base);
    assert!(errs.is_empty(), "{errs:?}");
    let all = names(&b.unwrap());
    let e3: Vec<&str> = all.iter().filter(|n| n.starts_with("E3.")).map(|s| s.as_str()).collect();
    assert_eq!(e3.len(), 2, "counterbore wall and step: {all:?}");
    // the wide wall and its step together: the top face has one edge round the opening and the narrow wall two (a cylinder's seam
    // splits it); the top ring is split at the seam so the two rings pair edge to edge, and the narrow hole then opens to the top
    let (b, errs) = del(&base, &e3);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    clean(&b);
    let want = SLAB_VOL - std::f64::consts::PI * 16.0 * 8.0;
    assert!((vol(&b) - want).abs() < 1e-6 * SLAB_VOL, "{} vs {want}", vol(&b));
    // the step alone leaves the wide wall hanging: nothing closes it
    let step = e3.iter().find(|n| !n.contains(".S.")).unwrap();
    let (b, errs) = del(&base, &[step]);
    assert_eq!(errs.len(), 1, "{errs:?}");
    assert_eq!(errs[0].0, "healGap", "{errs:?}");
    assert!(b.is_some());
}

#[test]
fn a_face_named_twice_is_the_same_as_once() {
    let base = format!(r#"{},{{"type":"fillet","id":"F2","edges":[{{"faces":["E1.C1","E1.S.e1"]}}],"radius":2}}"#, slab());
    let f = blend_face(&base);
    let (once, e1) = del(&base, &[&f]);
    assert!(e1.is_empty(), "{e1:?}");
    let (twice, e2) = del(&base, &[&f, &f]);
    assert!(e2.is_empty(), "a repeated face name must not break the heal: {e2:?}");
    let (once, twice) = (once.unwrap(), twice.unwrap());
    clean(&twice);
    assert_eq!(once.face_ids().count(), twice.face_ids().count());
    assert!((vol(&once) - vol(&twice)).abs() < 1e-9);
}

/// A mode that is not one of the three words is never read as "delete" (which would turn a solid into an open sheet).
#[test]
fn a_mode_of_the_wrong_kind_is_invalid_not_a_plain_delete() {
    for mode in ["true", "1", "[\"heal\"]", "\"Heal\"", "\"\"", "{}"] {
        let (_, errs) = run(&format!(r#"{},{{"type":"deleteFace","id":"D1","faces":["E1.C1"],"mode":{mode}}}"#, slab()));
        assert_eq!(errs.len(), 1, "mode {mode}: {errs:?}");
        assert_eq!(errs[0].0, "invalidValue", "mode {mode}: {errs:?}");
    }
    // no mode at all is still a plain delete
    let (b, errs) = run(&format!(r#"{},{{"type":"deleteFace","id":"D1","faces":["E1.C1"]}}"#, slab()));
    assert!(errs.is_empty(), "{errs:?}");
    assert!(b.is_none());
}

// ------------------------------------------------------------------------------ free-form neighbours

fn spline_prism(depth: f64) -> String {
    let n = 8;
    let pts: Vec<String> = (0..n)
        .map(|i| {
            let a = i as f64 * std::f64::consts::TAU / n as f64;
            let r = 20.0 + 3.0 * (3.0 * a).cos();
            format!(r#"{{"id":"p{i}","x":{:.9},"y":{:.9}}}"#, r * a.cos(), r * a.sin())
        })
        .collect();
    let ids: Vec<String> = (0..n).map(|i| format!(r#""p{i}""#)).collect();
    format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{{"type":"spline","id":"e1","pts":[{}],"closed":true}}],"constraints":[]}},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{depth}}}"#,
        pts.join(","),
        ids.join(",")
    )
}

fn taper() -> String {
    r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"p1","r":34.695}],"constraints":[]},{"type":"plane","id":"F2","mode":"offset","base":{"kind":"std","id":"top"},"offset":38.45},{"type":"sketch","id":"F3","plane":{"kind":"feature","id":"F2"},"points":[{"id":"p1","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"p1","r":14.5}],"constraints":[]},{"type":"loft","id":"F4","op":"add","sketches":["F1","F3"]}"#.to_string()
}

fn rim_picks(base: &str, cap: &str) -> String {
    let (b, errs) = run(base);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    let f = b.find_face(cap).unwrap();
    let mut out = vec![];
    for e in b.edge_ids() {
        let fs = b.edge_faces(e);
        if fs.len() != 2 || !fs.contains(&f) { continue; }
        let ed = b.edge(e);
        let p = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
        let other = if fs[0] == f { fs[1] } else { fs[0] };
        out.push(format!(r#"{{"faces":["{}","{}"],"at":[{:.9},{:.9},{:.9}]}}"#, b.face_id_str(f), b.face_id_str(other), p.x, p.y, p.z));
    }
    out.join(",")
}

#[test]
fn deleting_a_fillet_on_a_free_form_wall_gives_back_the_sharp_edge() {
    // an extruded closed spline: a free-form wall in two pieces, filleted along its top; the two blend faces go, the wall and cap meet
    let b0 = spline_prism(15.0);
    let (orig, errs) = run(&b0);
    assert!(errs.is_empty(), "{errs:?}");
    let v0 = vol(&orig.unwrap());
    let base = format!(r#"{b0},{{"type":"fillet","id":"G1","radius":2,"edges":[{{"faces":["F2.C1","F2.S.e1~1"],"at":[20,0,15]}}]}}"#);
    let (filleted, errs) = run(&base);
    assert!(errs.is_empty(), "{errs:?}");
    let filleted = filleted.unwrap();
    assert!(vol(&filleted) < v0 - 50.0);
    let (b, errs) = del(&base, &["G1.B0", "G1.B1"]);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    clean(&b);
    assert_eq!(b.face_ids().count(), 4, "{:?}", names(&b));
    assert!((vol(&b) - v0).abs() < 1e-4 * v0, "{} vs {v0}", vol(&b));
}

#[test]
fn deleting_a_fillet_or_chamfer_round_a_lofted_rim_gives_back_the_sharp_rim() {
    // a lofted taper: its wall is a free-form surface split in two at the seam, the cap rim one closed edge
    let b0 = taper();
    let (orig, errs) = run(&b0);
    assert!(errs.is_empty(), "{errs:?}");
    let v0 = vol(&orig.unwrap());
    for kind in ["fillet", "chamfer"] {
        let attr = if kind == "fillet" { r#""radius":3"# } else { r#""distance":3"# };
        let base = format!(r#"{b0},{{"type":"{kind}","id":"G1",{attr},"edges":[{}]}}"#, rim_picks(&b0, "F4.C1"));
        let (bb, errs) = run(&base);
        assert!(errs.is_empty(), "{errs:?}");
        let bb = bb.unwrap();
        assert!(vol(&bb) < v0 - 10.0);
        let blend: Vec<String> = names(&bb).into_iter().filter(|n| n.starts_with("G1.")).collect();
        let refs: Vec<&str> = blend.iter().map(|s| s.as_str()).collect();
        let (b, errs) = del(&base, &refs);
        assert!(errs.is_empty(), "{kind}: {errs:?}");
        let b = b.unwrap();
        clean(&b);
        assert_eq!(b.face_ids().count(), 3, "{:?}", names(&b));
        assert!((vol(&b) - v0).abs() < 1e-6 * v0, "{kind}: {} vs {v0}", vol(&b));
    }
}

// ------------------------------------------------------------------------------ several through holes at once

fn four_circles(id: &str, plane: &str, r: f64) -> String {
    let c = [(8.0, 7.0), (32.0, 7.0), (32.0, 23.0), (8.0, 23.0)];
    let pts: Vec<String> = c.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"c{i}","x":{x},"y":{y}}}"#)).collect();
    let ents: Vec<String> = (0..4).map(|i| format!(r#"{{"type":"circle","id":"k{i}","c":"c{i}","r":{r}}}"#)).collect();
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"constraints":[],"points":[{}],"entities":[{}]}}"#, pts.join(","), ents.join(","))
}

fn heal_all_walls(base: &str, prefix: &str, want: f64) {
    let (b, errs) = run(base);
    assert!(errs.is_empty(), "{errs:?}");
    let walls: Vec<String> = names(&b.unwrap()).into_iter().filter(|n| n.starts_with(prefix)).collect();
    assert!(walls.len() >= 4, "{walls:?}");
    let refs: Vec<&str> = walls.iter().map(|s| s.as_str()).collect();
    let (b, errs) = del(base, &refs);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    clean(&b);
    assert!((vol(&b) - want).abs() < 1e-6 * want, "{} vs {want}", vol(&b));
}

#[test]
fn deleting_the_walls_of_four_through_holes_closes_all_four() {
    let base = format!(r#"{},{},{{"type":"extrude","id":"E2","op":"cut","sketch":"S2","end":"through"}}"#, slab(), four_circles("S2", r#"{"kind":"face","id":"E1.C1"}"#, 3.0));
    heal_all_walls(&base, "E2.", SLAB_VOL);
}

#[test]
fn deleting_four_hole_walls_on_a_filleted_plate_closes_them() {
    // the holes go through a plate with a filleted edge: the heal only has to close the holes in the caps, so the rest of the
    // part is left as it is
    let base = format!(
        r#"{},{{"type":"fillet","id":"G1","radius":2,"edges":[{{"faces":["E1.C1","E1.S.e1"],"at":[20,0,10]}}]}},{},{{"type":"extrude","id":"E2","op":"cut","sketch":"S2","end":"through"}}"#,
        slab(),
        four_circles("S2", r#"{"kind":"face","id":"E1.C1"}"#, 3.0)
    );
    let (b, errs) = run(&format!(r#"{},{{"type":"fillet","id":"G1","radius":2,"edges":[{{"faces":["E1.C1","E1.S.e1"],"at":[20,0,10]}}]}}"#, slab()));
    assert!(errs.is_empty(), "{errs:?}");
    let want = vol(&b.unwrap());
    heal_all_walls(&base, "E2.", want);
}

#[test]
fn deleting_four_hole_walls_on_a_part_with_a_spike_closes_them() {
    // a free-form spike (a closed spline lofted to a point) stands on the plate between the holes: its point is a face the
    // corner re-solve cannot take ("degenerate surface point"). The holes are closed in the caps they cross without re-solving
    // the rest of the part, so the spike does not stop the heal.
    let n = 8;
    let pts: Vec<String> = (0..n)
        .map(|i| {
            let a = i as f64 * std::f64::consts::TAU / n as f64;
            let r = 2.5 + 0.4 * (3.0 * a).cos();
            format!(r#"{{"id":"p{i}","x":{:.9},"y":{:.9}}}"#, 20.0 + r * a.cos(), 15.0 + r * a.sin())
        })
        .collect();
    let ids: Vec<String> = (0..n).map(|i| format!(r#""p{i}""#)).collect();
    let spike = format!(
        r#"{{"type":"plane","id":"P1","mode":"offset","base":{{"kind":"std","id":"top"}},"offset":10}},{{"type":"sketch","id":"S3","plane":{{"kind":"feature","id":"P1"}},"points":[{}],"entities":[{{"type":"spline","id":"e1","pts":[{}],"closed":true}}],"constraints":[]}},{{"type":"plane","id":"P2","mode":"offset","base":{{"kind":"std","id":"top"}},"offset":18}},{{"type":"sketch","id":"S4","plane":{{"kind":"feature","id":"P2"}},"points":[{{"id":"q","x":20,"y":15}}],"entities":[{{"type":"point","id":"e1","p":"q"}}],"constraints":[]}},{{"type":"loft","id":"L3","op":"add","sketches":["S3","S4"]}}"#,
        pts.join(","),
        ids.join(",")
    );
    let with_spike = format!("{},{spike}", slab());
    let (b, errs) = run(&with_spike);
    assert!(errs.is_empty(), "{errs:?}");
    let want = vol(&b.unwrap());
    assert!(want > SLAB_VOL + 10.0, "{want}");
    let base = format!(r#"{with_spike},{},{{"type":"extrude","id":"E2","op":"cut","sketch":"S2","end":"through"}}"#, four_circles("S2", r#"{"kind":"face","id":"E1.C1"}"#, 3.0));
    heal_all_walls(&base, "E2.", want);
    // the faces away from the holes are left exactly as they were (not refitted by a re-solve)
    let (src, _) = run(&base);
    let src = src.unwrap();
    let walls: Vec<String> = names(&src).into_iter().filter(|n| n.starts_with("E2.")).collect();
    let refs: Vec<&str> = walls.iter().map(|s| s.as_str()).collect();
    let (b, _) = del(&base, &refs);
    let b = b.unwrap();
    for f in b.face_ids() {
        let n = b.face_id_str(f);
        let g = src.find_face(&n).unwrap_or_else(|| panic!("{n} not in the source"));
        assert_eq!(format!("{:?}", b.face(f).surface), format!("{:?}", src.face(g).surface), "{n} changed");
    }
}

#[test]
fn open_slot_deleted_restores_block() {
    let f = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p0","x":0,"y":0},{"id":"p1","x":20,"y":0},{"id":"p2","x":20,"y":10},{"id":"p3","x":0,"y":10}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"}],"constraints":[]},{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10},{"type":"plane","id":"F3","mode":"frame","origin":[0,0,-1],"xDir":[1,0,0],"yDir":[0,1,0]},{"type":"sketch","id":"F4","plane":{"kind":"feature","id":"F3"},"points":[{"id":"a","x":8,"y":-1},{"id":"b","x":12,"y":-1},{"id":"c","x":12,"y":5},{"id":"o","x":10,"y":5},{"id":"d","x":8,"y":5}],"entities":[{"type":"line","id":"e1","p1":"a","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"c"},{"type":"arc","id":"e3","c":"o","p1":"c","p2":"d"},{"type":"line","id":"e4","p1":"d","p2":"a"}],"constraints":[]},{"type":"extrude","id":"F5","op":"cut","sketch":"F4","end":"blind","depth":12,"flip":true},{"type":"deleteFace","id":"F6","faces":["F5.S.e2","F5.S.e3","F5.S.e4"],"mode":"heal"}"#;
    let (b, errs) = run(f);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    assert!((vol(&b) - 2000.0).abs() < 1e-6, "vol {}", vol(&b));
}

#[test]
fn shaft_flat_deleted_restores_cylinder() {
    let f = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"c0","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c0","r":5}],"constraints":[]},{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20},{"type":"plane","id":"F3","mode":"frame","origin":[0,0,-1],"xDir":[1,0,0],"yDir":[0,1,0]},{"type":"sketch","id":"F4","plane":{"kind":"feature","id":"F3"},"points":[{"id":"p0","x":-10,"y":-10},{"id":"p1","x":10,"y":-10},{"id":"p2","x":10,"y":-4},{"id":"p3","x":-10,"y":-4}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"}],"constraints":[]},{"type":"extrude","id":"F5","op":"cut","sketch":"F4","end":"blind","depth":22,"flip":true},{"type":"deleteFace","id":"F6","faces":["F5.S.e3"],"mode":"heal"}"#;
    let (b, errs) = run(f);
    assert!(errs.is_empty(), "{errs:?}");
    let b = b.unwrap();
    let want = std::f64::consts::PI * 25.0 * 20.0;
    assert!((vol(&b) - want).abs() < 1e-6 * want, "vol {} vs {want}", vol(&b));
}

#[test]
fn coaxial_sphere_and_multi_patch_round_deleted_restores_sharp_rim() {
    let cases: &[(&str, &str, f64)] = &[
        (
            "domed_post",
            r#"{"type":"plane","id":"F1","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,0,1]},{"type":"sketch","id":"F2","plane":{"kind":"feature","id":"F1"},"points":[{"id":"o","x":0,"y":0},{"id":"b","x":4,"y":0},{"id":"r","x":4,"y":6},{"id":"c","x":0,"y":3},{"id":"t","x":0,"y":8},{"id":"a0","x":0,"y":0},{"id":"a1","x":0,"y":1}],"entities":[{"type":"line","id":"e1","p1":"o","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"r"},{"type":"arc","id":"e3","c":"c","p1":"r","p2":"t"},{"type":"line","id":"e4","p1":"t","p2":"o"},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},{"type":"revolve","id":"F3","op":"add","sketch":"F2","axis":"ax","angle":360},{"type":"fillet","id":"F4","radius":1,"edges":[{"faces":["F3.S.e2","F3.S.e3"],"at":[4,0,6]}]},{"type":"deleteFace","id":"F5","faces":["F4.B0"],"mode":"heal"}"#,
            356.04716740684324,
        ),
        (
            "hemisphere_rim",
            r#"{"type":"sphere","id":"F1","op":"add","center":[0,0,0],"radius":5},{"type":"plane","id":"F2","mode":"frame","origin":[0,0,-10],"xDir":[1,0,0],"yDir":[0,1,0]},{"type":"sketch","id":"F3","plane":{"kind":"feature","id":"F2"},"points":[{"id":"p0","x":-10,"y":-10},{"id":"p1","x":10,"y":-10},{"id":"p2","x":10,"y":10},{"id":"p3","x":-10,"y":10}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"}],"constraints":[]},{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"blind","depth":10,"flip":true},{"type":"fillet","id":"F5","radius":1,"edges":[{"faces":["F4.C1","F1.S.e1"],"at":[5,0,0]}]},{"type":"deleteFace","id":"F6","faces":["F5.B0"],"mode":"heal"}"#,
            261.79938779914943,
        ),
        (
            "half_torus_outer_rim",
            r#"{"type":"plane","id":"F1","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,0,1]},{"type":"sketch","id":"F2","plane":{"kind":"feature","id":"F1"},"points":[{"id":"c0","x":6,"y":0},{"id":"a0","x":0,"y":-1},{"id":"a1","x":0,"y":1}],"entities":[{"type":"circle","id":"e1","c":"c0","r":2},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},{"type":"revolve","id":"F3","op":"add","sketch":"F2","axis":"ax","angle":360},{"type":"plane","id":"F4","mode":"frame","origin":[0,0,-5],"xDir":[1,0,0],"yDir":[0,1,0]},{"type":"sketch","id":"F5","plane":{"kind":"feature","id":"F4"},"points":[{"id":"p0","x":-10,"y":-10},{"id":"p1","x":10,"y":-10},{"id":"p2","x":10,"y":10},{"id":"p3","x":-10,"y":10}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"}],"constraints":[]},{"type":"extrude","id":"F6","op":"cut","sketch":"F5","end":"blind","depth":5,"flip":true},{"type":"fillet","id":"F7","radius":0.5,"edges":[{"faces":["F6.C1","F3.S.e1"],"at":[8,0,0]}]},{"type":"deleteFace","id":"F8","faces":["F7.B0"],"mode":"heal"}"#,
            236.8705056261446,
        ),
        (
            "ball_on_plate_root_round",
            r#"{"type":"plane","id":"F1","mode":"frame","origin":[0,0,-2],"xDir":[1,0,0],"yDir":[0,1,0]},{"type":"sketch","id":"F2","plane":{"kind":"feature","id":"F1"},"points":[{"id":"c0","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c0","r":8}],"constraints":[]},{"type":"extrude","id":"F3","op":"add","sketch":"F2","end":"blind","depth":2},{"type":"sphere","id":"F4","op":"add","center":[0,0,1],"radius":3},{"type":"fillet","id":"F5","radius":1,"edges":[{"faces":["F3.C1","F4.S.e1"],"at":[2.8284271247461903,0,0]}]},{"type":"deleteFace","id":"F6","faces":["F5.B0"],"mode":"heal"}"#,
            std::f64::consts::PI * 464.0 / 3.0,
        ),
    ];
    for &(label, feats, want) in cases {
        let (b, errs) = run(feats);
        assert!(errs.is_empty(), "{label}: {errs:?}");
        let b = b.unwrap();
        clean(&b);
        let got = vol(&b);
        assert!((got - want).abs() < 1e-6 * want, "{label}: vol {got} vs {want}");
    }
}
