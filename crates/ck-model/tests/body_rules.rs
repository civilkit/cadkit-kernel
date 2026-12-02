//! `bodyRules` at the top of a part: a part written before the current body rules (no `bodyRules`) regenerates as it did
//! then: a `combine` union of a tool that touches nothing leaves the tool a body of its own (`disjoint: "keep"`), and a
//! cut names its first piece only, so a later intersect, `moveBody` or `deleteBody` by a body name reaches the same lumps
//! as before. A part with `bodyRules: 2` (every new document) joins such a tool and names every piece. A `cut` or an
//! `intersect` that leaves nothing of a lump of its target warns `combineLumpDropped` under either rule.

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
    fn names(&self) -> Vec<Option<String>> {
        let b = self.body.as_ref().unwrap();
        b.lump_ids().map(|l| b.lump(l).name.clone()).collect()
    }
    fn clean(&self) {
        assert!(self.errors().is_empty(), "{:?}", self.errors());
        let b = self.body.as_ref().unwrap();
        assert!(ck_check::validate(b, 1e-6).is_empty(), "invalid result");
    }
}

/// Regenerate `features`; `rules`: the part's `bodyRules` (None: the field is absent, an older document).
fn run(rules: Option<u32>, features: &str) -> Run {
    let head = rules.map_or(String::new(), |r| format!(r#""bodyRules":{r},"#));
    let src = format!(r#"{{"format":"ck-part","version":1,{head}"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let result = regen::regen(&part, &RegenOpts::default(), &mut ex);
    Run { result, body: ex.0.body.clone() }
}

const OLD: Option<u32> = None;
const NEW: Option<u32> = Some(ck_model::BODY_RULES);

/// A box x `x0..x1`, y `y0..y1`, z from 1 mm below the top plane, 12 deep (so it passes through a 10 mm cube), made by
/// `S<id>` / `F<id>` as `newBody` named `name`.
fn slab(id: u32, (x0, x1): (f64, f64), (y0, y1): (f64, f64), name: &str) -> String {
    format!(
        r#"{{"type":"plane","id":"P{id}","mode":"offset","base":{{"kind":"std","id":"top"}},"offset":-1}},
         {{"type":"sketch","id":"S{id}","plane":{{"kind":"feature","id":"P{id}"}},"points":[{{"id":"p1","x":{x0},"y":{y0}}},{{"id":"p2","x":{x1},"y":{y0}}},{{"id":"p3","x":{x1},"y":{y1}}},{{"id":"p4","x":{x0},"y":{y1}}}],
          "entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}},
         {{"type":"extrude","id":"F{id}","op":"newBody","body":"{name}","sketch":"S{id}","end":"blind","depth":12}}"#
    )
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

fn combine(id: &str, op: &str, target: &str, tool: &str, extra: &str) -> String {
    format!(r#"{{"type":"combine","id":"{id}","op":"{op}","target":{{"body":"{target}"}},"tools":[{{"body":"{tool}"}}]{extra}}}"#)
}

/// Cube D at x 0, cube B at x 20 united into D (they do not touch).
fn d_and_b(extra: &str) -> String {
    format!("{},{},{}", cube(2, 0.0, "D"), cube(4, 20.0, "B"), combine("U", "union", "D", "B", extra))
}

#[test]
fn the_part_reads_body_rules() {
    let p = |s: &str| Part::parse(&format!(r#"{{"format":"ck-part","version":1,{s}"features":[]}}"#)).unwrap();
    assert_eq!(p("").body_rules, 1);
    assert!(p("").legacy_bodies());
    assert_eq!(p(r#""bodyRules":2,"#).body_rules, 2);
    assert!(!p(r#""bodyRules":2,"#).legacy_bodies());
    // not a number: as if absent
    assert!(p(r#""bodyRules":"2","#).legacy_bodies());
    // a later rule set is not the older one
    assert!(!p(r#""bodyRules":3,"#).legacy_bodies());
    assert_eq!(p(r#""bodyRules":1,"#).body_rules, 1);
    assert!(p(r#""bodyRules":1,"#).legacy_bodies());
    // any value loads (the parser never refused an unknown top-level key): a string is as if absent
    assert_eq!(p(r#""bodyRules":"x","#).body_rules, 1);
    assert_eq!(p(r#""bodyRules":null,"#).body_rules, 1);
    // and the field survives a write back
    let back = p(r#""bodyRules":2,"#).to_json();
    assert_eq!(back.get("bodyRules").and_then(|v| v.as_f64()), Some(2.0));
}

/// A marked part regenerates without errors or warnings about the field (it is not a feature field, so no `unknownField`).
#[test]
fn a_marked_part_regenerates_cleanly() {
    for rules in [Some(2), Some(1)] {
        let r = run(rules, &cube(2, 0.0, "D"));
        r.clean();
        assert!(r.warnings().is_empty(), "{:?}", r.warnings());
    }
    let src = r#"{"format":"ck-part","version":1,"bodyRules":"x","features":[]}"#;
    let part = Part::parse(src).unwrap();
    let res = regen::regen(&part, &RegenOpts::default(), &mut Exec(Brep::new()));
    assert!(res.errors.is_empty() && res.warnings.is_empty());
}

#[test]
fn an_old_part_keeps_a_disjoint_tool_under_its_own_name() {
    let old = run(OLD, &d_and_b(""));
    old.clean();
    assert_eq!(old.names(), vec![Some("D".into()), Some("B".into())]);
    assert_eq!(old.warnings(), vec!["U:unionDisjoint"]);
    let new = run(NEW, &d_and_b(""));
    new.clean();
    assert_eq!(new.names(), vec![Some("D".into()), Some("D".into())]);
    assert_eq!(new.warnings(), vec!["U:unionDisjoint"]);
}

#[test]
fn the_document_s_own_disjoint_wins_over_the_default() {
    let r = run(OLD, &d_and_b(r#","disjoint":"join""#));
    r.clean();
    assert_eq!(r.names(), vec![Some("D".into()), Some("D".into())]);
    let r = run(NEW, &d_and_b(r#","disjoint":"keep""#));
    r.clean();
    assert_eq!(r.names(), vec![Some("D".into()), Some("B".into())]);
}

/// Critic case 1: after the disjoint union, an intersect of D with a box that overlaps only the first cube. In an old part
/// B is its own body and survives; under the current rules B's lump is part of D, nothing of it is left, and the
/// warning `combineLumpDropped` says so.
#[test]
fn an_intersect_after_a_disjoint_union() {
    let feats = format!("{},{},{}", d_and_b(""), slab(6, (5.0, 15.0), (-1.0, 11.0), "T"), combine("I", "intersect", "D", "T", ""));
    let old = run(OLD, &feats);
    old.clean();
    assert!((old.volume() - 1500.0).abs() < 1e-6, "{}", old.volume());
    assert!(old.names().contains(&Some("B".into())) && old.names().contains(&Some("D".into())), "{:?}", old.names());
    assert!(!old.warnings().iter().any(|w| w.ends_with("combineLumpDropped")), "{:?}", old.warnings());
    let new = run(NEW, &feats);
    new.clean();
    assert!((new.volume() - 500.0).abs() < 1e-6, "{}", new.volume());
    assert_eq!(new.names(), vec![Some("D".into())]);
    assert!(new.warnings().contains(&"I:combineLumpDropped".to_string()), "{:?}", new.warnings());
    let w = new.result.warnings.iter().find(|w| w.error.code == "combineLumpDropped").unwrap();
    let p = ck_json::Json::Obj(w.error.params.clone());
    assert_eq!(p.get_str("op"), Some("intersect"));
    assert_eq!(p.get("lumps").and_then(|l| l.as_arr()).map(|a| a.len()), Some(1));
}

/// A cut of a lump wholly inside the tool warns too (here a several-lump target under the current rules).
#[test]
fn a_cut_that_removes_a_whole_lump_warns() {
    let feats = format!("{},{},{}", d_and_b(""), slab(6, (19.0, 31.0), (-1.0, 11.0), "T"), combine("C", "cut", "D", "T", ""));
    let new = run(NEW, &feats);
    new.clean();
    assert!((new.volume() - 1000.0).abs() < 1e-6, "{}", new.volume());
    assert!(new.warnings().contains(&"C:combineLumpDropped".to_string()), "{:?}", new.warnings());
}

/// Critic case 2: a cut splits D in two, then `moveBody` and `deleteBody` by D. In an old part only the first piece kept
/// the name, so only it moves or goes; under the current rules both pieces are D.
#[test]
fn move_and_delete_by_name_after_a_cut_into_two_pieces() {
    let cut = format!("{},{},{}", cube(2, 0.0, "D"), slab(6, (4.0, 6.0), (-1.0, 11.0), "T"), combine("C", "cut", "D", "T", ""));
    let old = run(OLD, &cut);
    old.clean();
    assert_eq!(old.names().iter().filter(|n| n.as_deref() == Some("D")).count(), 1, "{:?}", old.names());
    assert_eq!(old.names().len(), 2);
    let new = run(NEW, &cut);
    new.clean();
    assert_eq!(new.names(), vec![Some("D".into()), Some("D".into())]);

    let del = format!(r#"{cut},{{"type":"deleteBody","id":"K","mode":"delete","bodies":[{{"body":"D"}}]}}"#);
    let old = run(OLD, &del);
    old.clean();
    assert!((old.volume() - 400.0).abs() < 1e-6, "{}", old.volume());
    let new = run(NEW, &del);
    assert!(new.errors().is_empty(), "{:?}", new.errors());
    assert!(new.body.is_none(), "both pieces are D");

    let mv = format!(r#"{cut},{{"type":"moveBody","id":"M","bodies":[{{"body":"D"}}],"translate":[0,0,100]}}"#);
    let high = |r: &Run| {
        let b = r.body.as_ref().unwrap();
        ck_topo::mass::lump_moments(b).iter().filter(|m| m.com().z.abs() > 50.0).count()
    };
    let old = run(OLD, &mv);
    old.clean();
    assert_eq!(high(&old), 1);
    let new = run(NEW, &mv);
    new.clean();
    assert_eq!(high(&new), 2);
}

/// A targeted extrude cut by D after the disjoint union (a band across both cubes): in an old part only D's own cube is
/// cut, B stays whole; under the current rules both lumps of D are cut.
#[test]
fn a_targeted_extrude_cut_after_a_disjoint_union() {
    let band = r#"{"type":"sketch","id":"S8","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":-5,"y":4},{"id":"p2","x":35,"y":4},{"id":"p3","x":35,"y":6},{"id":"p4","x":-5,"y":6}],
          "entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
        {"type":"extrude","id":"X","op":"cut","sketch":"S8","end":"throughBoth","target":{"body":"D"}}"#;
    let feats = format!("{},{band}", d_and_b(""));
    let old = run(OLD, &feats);
    old.clean();
    assert!((old.volume() - 1800.0).abs() < 1e-6, "{}", old.volume());
    let new = run(NEW, &feats);
    new.clean();
    assert!((new.volume() - 1600.0).abs() < 1e-6, "{}", new.volume());
}
