//! A `combine` union of a tool that does not touch the target: the result is one body of several lumps, every lump
//! under the target's name, so later features that select the body by name (cut, intersect, union, deleteBody,
//! moveBody, scale, a targeted extrude) reach every lump of it. A later selection by the consumed tool's own name
//! still finds the lump that tool became (documents written while the tool kept its own name). These are the rules of a
//! part with `bodyRules: 2` (see `body_rules.rs` for a part without it).

use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, RegenResult};
use ck_model::Part;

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

struct Run {
    result: RegenResult,
    body: Option<ck_topo::body::Body>,
}

impl Run {
    fn errors(&self) -> Vec<String> {
        self.result.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect()
    }
    fn warnings(&self) -> Vec<String> {
        self.result.warnings.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect()
    }
    fn volume(&self) -> f64 {
        self.body.as_ref().map_or(0.0, |b| ck_topo::mass::mass_props(b).volume)
    }
    fn lumps(&self) -> usize {
        self.body.as_ref().map_or(0, |b| ck_topo::region::components(b).len())
    }
    fn names(&self) -> Vec<Option<String>> {
        let b = self.body.as_ref().unwrap();
        b.lump_ids().map(|l| b.lump(l).name.clone()).collect()
    }
    /// Total volume of the lumps named `name`.
    fn volume_of(&self, name: &str) -> f64 {
        let b = self.body.as_ref().unwrap();
        let mut v = 0.0;
        for c in &ck_topo::region::components(b) {
            if b.lump(b.face_lump(c[0])).name.as_deref() == Some(name) {
                v += ck_topo::mass::mass_props(&ck_ops::boolean::assemble::rebuild_in_order(b, c)).volume;
            }
        }
        v
    }
    fn clean(&self) {
        assert!(self.errors().is_empty(), "{:?}", self.errors());
        let b = self.body.as_ref().unwrap();
        assert!(ck_check::validate(b, 1e-6).is_empty(), "invalid result");
    }
}

fn run(features: &str) -> Run {
    let src = format!(r#"{{"format":"ck-part","version":1,"bodyRules":2,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let result = regen::regen(&part, &RegenOpts::default(), &mut ex);
    Run { result, body: ex.0.body.clone() }
}

/// A 10 mm cube at x `x0`, made by `S<id>` / `F<id>` as `newBody` named `name`.
fn cube(id: u32, x0: f64, name: &str) -> String {
    let (a, b) = (x0, x0 + 10.0);
    format!(
        r#"{{"type":"sketch","id":"S{id}","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":{a},"y":0}},{{"id":"p2","x":{b},"y":0}},{{"id":"p3","x":{b},"y":10}},{{"id":"p4","x":{a},"y":10}}],
          "entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}},
         {{"type":"extrude","id":"F{id}","op":"newBody","body":"{name}","sketch":"S{id}","end":"blind","depth":10}}"#
    )
}

/// An r2 cylinder through the cube at x `x0` (axis along the extrude direction, 12 long from 1 mm before the sketch
/// plane), made by `S<id>` / `F<id>` as `newBody` named `name`.
fn rod(id: u32, x0: f64, name: &str) -> String {
    let c = x0 + 5.0;
    format!(
        r#"{{"type":"plane","id":"P{id}","mode":"offset","base":{{"kind":"std","id":"top"}},"offset":-1}},
         {{"type":"sketch","id":"S{id}","plane":{{"kind":"feature","id":"P{id}"}},"points":[{{"id":"c","x":{c},"y":5}}],"entities":[{{"id":"e1","type":"circle","c":"c","r":2}}],"constraints":[]}},
         {{"type":"extrude","id":"F{id}","op":"newBody","body":"{name}","sketch":"S{id}","end":"blind","depth":12}}"#
    )
}

fn combine(id: &str, op: &str, target: &str, tool: &str, extra: &str) -> String {
    format!(r#"{{"type":"combine","id":"{id}","op":"{op}","target":{{"body":"{target}"}},"tools":[{{"body":"{tool}"}}]{extra}}}"#)
}

/// Cube D at x 0, cube `__tool4` at x 20 joined into D (they do not touch).
fn joined() -> String {
    format!("{},{},{}", cube(2, 0.0, "D"), cube(4, 20.0, "__tool4"), combine("U", "union", "D", "__tool4", ""))
}

/// Volume an r2 rod removes from a 10 mm cube (measured on the cube alone, so the test does not depend on the rod's
/// direction).
fn rod_in_cube() -> f64 {
    let r = run(&format!("{},{},{}", cube(4, 20.0, "B"), rod(8, 20.0, "R"), combine("C", "cut", "B", "R", "")));
    r.clean();
    let hole = 1000.0 - r.volume();
    // the rod runs through the whole cube
    assert!((hole - 40.0 * std::f64::consts::PI).abs() < 1e-6, "{hole}");
    hole
}

#[test]
fn a_disjoint_union_names_every_lump_with_the_target_name() {
    let r = run(&joined());
    r.clean();
    assert_eq!(r.lumps(), 2);
    assert_eq!(r.names(), vec![Some("D".into()), Some("D".into())]);
    assert_eq!(r.warnings(), vec!["U:unionDisjoint"]);
}

/// The importer's case: a cylinder cut on D through the joined box.
#[test]
fn a_cut_by_name_reaches_the_joined_lump() {
    let hole = rod_in_cube();
    assert!(hole > 100.0, "{hole}");
    let r = run(&format!("{},{},{}", joined(), rod(8, 20.0, "__tool8"), combine("C", "cut", "D", "__tool8", "")));
    r.clean();
    assert!((r.volume() - (2000.0 - hole)).abs() < 1e-6, "{} vs {}", r.volume(), 2000.0 - hole);
    assert!(r.warnings().iter().all(|w| !w.ends_with("cutNoEffect")), "{:?}", r.warnings());
    assert_eq!(r.names(), vec![Some("D".into()), Some("D".into())]);
}

/// The original repro file, as the importer wrote it (generic names).
#[test]
fn the_imported_repro_document() {
    let src = include_str!("fixtures/disjoint_union_cut.json");
    let part = Part::parse(src).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(res.errors.is_empty(), "{:?}", res.errors.iter().map(|e| e.error.code.clone()).collect::<Vec<_>>());
    let v = ck_topo::mass::mass_props(ex.0.body.as_ref().unwrap()).volume;
    assert!((v - (2000.0 - rod_in_cube())).abs() < 1e-6, "{v}");
}

/// The same file without `bodyRules` (as it would have been written before the current body rules): it regenerates the
/// older way, the joined box keeps the tool's name and the cut on D misses it (`cutNoEffect`, volume unchanged).
#[test]
fn the_imported_repro_document_without_body_rules() {
    let src = include_str!("fixtures/disjoint_union_cut.json").replace(" \"bodyRules\": 2,\n", "");
    assert!(!src.contains("bodyRules"));
    let part = Part::parse(&src).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(res.errors.is_empty(), "{:?}", res.errors.iter().map(|e| e.error.code.clone()).collect::<Vec<_>>());
    assert!(res.warnings.iter().any(|w| w.error.code == "cutNoEffect"), "{:?}", res.warnings.iter().map(|e| e.error.code.clone()).collect::<Vec<_>>());
    let v = ck_topo::mass::mass_props(ex.0.body.as_ref().unwrap()).volume;
    assert!((v - 2000.0).abs() < 1e-6, "{v}");
}

#[test]
fn delete_and_keep_by_name_take_every_lump() {
    let d = run(&format!(r#"{},{{"type":"deleteBody","id":"K","mode":"delete","bodies":[{{"body":"D"}}]}}"#, joined()));
    assert!(d.errors().is_empty(), "{:?}", d.errors());
    assert!(d.body.is_none(), "removing D leaves nothing");
    let k = run(&format!(r#"{},{},{{"type":"deleteBody","id":"K","mode":"keep","bodies":[{{"body":"D"}}]}}"#, joined(), cube(6, 60.0, "E")));
    k.clean();
    assert_eq!(k.lumps(), 2);
    assert!((k.volume() - 2000.0).abs() < 1e-6);
}

#[test]
fn intersect_and_union_on_a_multi_lump_target() {
    // a slab across both cubes (x -5..35, 10 x 10 cross-section shifted by 5 in y): intersect keeps half of each
    let slab = r#"{"type":"sketch","id":"S9","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":-5,"y":5},{"id":"p2","x":35,"y":5},{"id":"p3","x":35,"y":15},{"id":"p4","x":-5,"y":15}],
        "entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
        {"type":"extrude","id":"F9","op":"newBody","body":"slab","sketch":"S9","end":"blind","depth":10}"#;
    let i = run(&format!("{},{slab},{}", joined(), combine("I", "intersect", "D", "slab", "")));
    i.clean();
    assert_eq!(i.lumps(), 2);
    assert!((i.volume_of("D") - 1000.0).abs() < 1e-6, "{}", i.volume_of("D"));
    // the union with the slab fuses both cubes and the slab into one lump
    let u = run(&format!("{},{slab},{}", joined(), combine("V", "union", "D", "slab", "")));
    u.clean();
    assert_eq!(u.lumps(), 1);
    assert!((u.volume() - (2000.0 + 4000.0 - 1000.0)).abs() < 1e-6, "{}", u.volume());
    assert_eq!(u.names(), vec![Some("D".into())]);
}

#[test]
fn a_targeted_extrude_cut_reaches_every_lump() {
    // a through-all rectangle across both cubes, cut on target D
    let slot = r#"{"type":"sketch","id":"S9","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":-5,"y":4},{"id":"p2","x":35,"y":4},{"id":"p3","x":35,"y":6},{"id":"p4","x":-5,"y":6}],
        "entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
        {"type":"extrude","id":"F9","op":"cut","sketch":"S9","end":"throughBoth","target":{"body":"D"}}"#;
    let r = run(&format!("{},{slot}", joined()));
    r.clean();
    // each cube loses a 10 x 2 x 10 slot and falls in two: four lumps, all D
    assert!((r.volume() - 1600.0).abs() < 1e-6, "{}", r.volume());
    assert_eq!(r.lumps(), 4);
    assert!(r.names().iter().all(|n| n.as_deref() == Some("D")), "{:?}", r.names());
}

#[test]
fn a_cut_that_splits_a_named_body_keeps_the_name_on_every_piece() {
    // a 2 mm slab through the middle of D (y 4..6) cuts it in two
    let slab = r#"{"type":"sketch","id":"S9","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":-5,"y":4},{"id":"p2","x":15,"y":4},{"id":"p3","x":15,"y":6},{"id":"p4","x":-5,"y":6}],
        "entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
        {"type":"extrude","id":"F9","op":"newBody","body":"slab","sketch":"S9","end":"blind","depth":10}"#;
    let r = run(&format!("{},{slab},{}", cube(2, 0.0, "D"), combine("C", "cut", "D", "slab", "")));
    r.clean();
    assert_eq!(r.lumps(), 2);
    assert_eq!(r.names(), vec![Some("D".into()), Some("D".into())]);
    // and a delete by the name takes both pieces
    let d = run(&format!(r#"{},{slab},{},{{"type":"deleteBody","id":"K","mode":"delete","bodies":[{{"body":"D"}}]}}"#, cube(2, 0.0, "D"), combine("C", "cut", "D", "slab", "")));
    assert!(d.errors().is_empty(), "{:?}", d.errors());
    assert!(d.body.is_none());
}

#[test]
fn move_and_scale_by_name_take_every_lump() {
    let before = ck_topo::mass::mass_props(run(&joined()).body.as_ref().unwrap()).com;
    let m = run(&format!(r#"{},{{"type":"moveBody","id":"M","bodies":[{{"body":"D"}}],"translate":[0,0,100]}}"#, joined()));
    m.clean();
    assert_eq!(m.lumps(), 2);
    let after = ck_topo::mass::mass_props(m.body.as_ref().unwrap()).com;
    assert!((after.z - before.z - 100.0).abs() < 1e-6 && (after.x - before.x).abs() < 1e-6, "{before:?} {after:?}");
    let s = run(&format!(r#"{},{{"type":"scale","id":"Z","bodies":[{{"body":"D"}}],"factor":2,"at":[0,0,0]}}"#, joined()));
    assert!(s.errors().is_empty(), "{:?}", s.errors());
    assert!((s.volume() - 16000.0).abs() < 1e-6, "{}", s.volume());
}

#[test]
fn copies_of_a_multi_lump_body_all_take_the_copy_name() {
    // moveBody copy with a name: both copied lumps are named, the originals keep D
    let m = run(&format!(r#"{},{{"type":"moveBody","id":"M","copy":true,"bodies":[{{"body":"D"}}],"body":"D2","translate":[0,50,0]}}"#, joined()));
    m.clean();
    assert_eq!(m.lumps(), 4);
    let mut n = m.names();
    n.sort();
    assert_eq!(n, vec![Some("D".into()), Some("D".into()), Some("D2".into()), Some("D2".into())]);
    // a cut by the copy's name reaches both copied lumps
    let c2 = run(&format!(
        r#"{},{{"type":"moveBody","id":"M","copy":true,"bodies":[{{"body":"D"}}],"body":"D2","translate":[0,50,0]}},{},{},{},{{"type":"combine","id":"C","op":"cut","target":{{"body":"D2"}},"tools":[{{"body":"r1"}},{{"body":"r2"}}]}}"#,
        joined(),
        rod(8, 0.0, "r1"),
        rod(10, 20.0, "r2"),
        r#"{"type":"moveBody","id":"M2","bodies":[{"body":"r1"},{"body":"r2"}],"translate":[0,50,0]}"#
    ));
    c2.clean();
    let hole = rod_in_cube();
    assert!((c2.volume_of("D2") - (2000.0 - 2.0 * hole)).abs() < 1e-6, "{}", c2.volume_of("D2"));
    assert!((c2.volume_of("D") - 2000.0).abs() < 1e-6);
}

#[test]
fn a_consumed_tool_name_still_selects_the_lump_it_became() {
    // a document written while the joined tool kept its own name: it cuts the tool by that name afterwards
    let r = run(&format!("{},{},{}", joined(), rod(8, 20.0, "__tool8"), combine("C", "cut", "__tool4", "__tool8", "")));
    r.clean();
    assert!((r.volume() - (2000.0 - rod_in_cube())).abs() < 1e-6, "{}", r.volume());
    // the name of a body that exists wins over the alias
    let r = run(&format!("{},{},{}", joined(), cube(6, 60.0, "__tool4"), r#"{"type":"deleteBody","id":"K","mode":"delete","bodies":[{"body":"__tool4"}]}"#));
    r.clean();
    assert!((r.volume() - 2000.0).abs() < 1e-6, "{}", r.volume());
}

#[test]
fn disjoint_keep_restores_the_old_behaviour() {
    let r = run(&format!("{},{},{}", cube(2, 0.0, "D"), cube(4, 20.0, "B"), combine("U", "union", "D", "B", r#","disjoint":"keep""#)));
    r.clean();
    assert_eq!(r.names(), vec![Some("D".into()), Some("B".into())]);
}

/// The naming of copies, as it stands (see the module doc of `moveBody` and `pattern`): a `moveBody` copy without `body`
/// and the copies a pattern or a `mirror {body:true}` makes are new, unnamed lumps (their faces carry the copying
/// feature's instance suffix, so their origin is that feature); a copy that fuses with a named lump is part of it.
#[test]
fn copies_without_a_name_are_unnamed() {
    let mc = run(&format!(r#"{},{{"type":"moveBody","id":"M","copy":true,"bodies":[{{"body":"D"}}],"translate":[0,50,0]}}"#, joined()));
    mc.clean();
    assert_eq!(mc.names(), vec![Some("D".into()), Some("D".into()), None, None]);
    // a pattern of a newBody seed: the seed keeps its name, the copies are unnamed bodies
    let pat = run(&format!(r#"{},{},{{"type":"lpattern","id":"L","seeds":["F4"],"dir":{{"kind":"axis","axis":"x"}},"count":3,"spacing":30}}"#, cube(2, 0.0, "D"), cube(4, 20.0, "peg")));
    pat.clean();
    assert_eq!(pat.names(), vec![Some("D".into()), Some("peg".into()), None, None]);
    // the same seed after it joined D
    let pj = run(&format!(r#"{},{{"type":"lpattern","id":"L","seeds":["F4"],"dir":{{"kind":"axis","axis":"x"}},"count":3,"spacing":30}}"#, joined()));
    pj.clean();
    assert_eq!(pj.names(), vec![Some("D".into()), Some("D".into()), None, None]);
}

/// A mirror of the whole part: the copy of D's first cube fuses with it (one lump, named D); the copy of the joined cube
/// lies apart and is unnamed; the joined cube itself keeps the name D.
#[test]
fn mirror_of_a_multi_lump_body() {
    let r = run(&format!(r#"{},{{"type":"mirror","id":"M","body":true,"plane":{{"kind":"std","id":"right"}}}}"#, joined()));
    r.clean();
    assert_eq!(r.lumps(), 3);
    assert_eq!(r.names().iter().filter(|n| n.as_deref() == Some("D")).count(), 2, "{:?}", r.names());
}

/// Before the fix (the older rule, `disjoint: "keep"`): the joined cube kept the tool's name, the cut on D missed it
/// and reported the warning `cutNoEffect`, and the volume stayed 2000.
#[test]
fn with_keep_the_cut_misses_and_warns() {
    let r = run(&format!("{},{},{},{},{}", cube(2, 0.0, "D"), cube(4, 20.0, "__tool4"), combine("U", "union", "D", "__tool4", r#","disjoint":"keep""#), rod(8, 20.0, "__tool8"), combine("C", "cut", "D", "__tool8", "")));
    r.clean();
    assert_eq!(r.warnings(), vec!["U:unionDisjoint", "C:cutNoEffect"]);
    assert!((r.volume() - 2000.0).abs() < 1e-6);
}

/// Faces the agent query `resolve {kind: face, body: name}` finds on the body after the first `n` features, and all faces.
fn faces_by_name(src: &str, n: usize, name: &str) -> (usize, usize) {
    let mut part = Part::parse(src).unwrap();
    part.features.truncate(n);
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(res.errors.is_empty(), "{:?}", res.errors.iter().map(|e| e.error.code.clone()).collect::<Vec<_>>());
    let b = ex.0.body.as_ref().unwrap();
    let msg = ck_json::parse(&format!(r#"{{"descriptions":[{{"kind":"face","body":"{name}"}}]}}"#)).unwrap();
    let r = ck_ops::agent::resolve(b, &msg);
    let hit = r.get("results").and_then(|a| a.as_arr()).and_then(|a| a.first()).and_then(|x| x.get("count")).and_then(|c| c.as_f64()).unwrap();
    (hit as usize, b.num_faces())
}

/// An imported arm: a cylinder made as a new body `arm`, a second cylinder apart from it joined into `arm`, then a leg
/// joined into `arm` that reaches the first cylinder only. Every face of the part belongs to `arm` at each step.
#[test]
fn faces_by_body_name_after_each_step() {
    let src = include_str!("fixtures/two_eyes_union.json");
    // features: plane, sketch, extrude (3) | plane, sketch, extrude, combine (7) | plane, sketch, extrude, combine (11)
    assert_eq!(faces_by_name(src, 3, "arm"), (3, 3));
    assert_eq!(faces_by_name(src, 7, "arm"), (6, 6));
    assert_eq!(faces_by_name(src, 11, "arm"), (11, 11));
}
