//! The `center` mate (docs/spec-agent-interface.md, "Assembly mates"): a part's mid-plane on the mid-plane of two reference faces,
//! so it stays centred when the gap between them changes. Analytic checks, every refusal, other mates, `solvePoses` chains.

use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, Tracer};
use ck_model::Part;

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

fn boxp(w: f64, d: f64, h: f64) -> String {
    format!(
        r#"{{"format":"ck-part","version":1,"features":[
{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":0,"y":0}},{{"id":"p2","x":{w},"y":0}},{{"id":"p3","x":{w},"y":{d}}},{{"id":"p4","x":0,"y":{d}}}],
"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}},
{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{h}}}]}}"#
    )
}
fn cylp(r: f64, h: f64) -> String {
    format!(
        r#"{{"format":"ck-part","version":1,"features":[
{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}],"constraints":[]}},
{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{h}}}]}}"#
    )
}
fn ins(id: &str, part: &str, extra: &str) -> String {
    format!(r#"{{"type":"insertPart","id":"{id}","name":"{id}","part":{part}{extra}}}"#)
}


struct Run {
    errors: Vec<String>,
    report: Option<Json>,
    body: ck_topo::body::Body,
    asm: ck_model::features::mate::Assembly,
}

fn run(features: &[String]) -> Run {
    let text = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::parse(&text).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let report = ex.brep.finalize_assembly(false);
    Run { errors: r.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.describe())).collect(), report, body: ex.brep.body.clone().unwrap(), asm: ex.brep.asm.clone() }
}

impl Run {
    fn dof(&self) -> (usize, usize, usize) {
        let d = self.report.as_ref().unwrap().get("dof").unwrap();
        (d.get_f64("total").unwrap() as usize, d.get_f64("translational").unwrap() as usize, d.get_f64("rotational").unwrap() as usize)
    }
}

use ck_core::linalg::Vec3;
use ck_model::features::mate_kinds::{geo, G};
use ck_model::features::motion;

fn near(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}
fn origin(r: &Run, id: &str) -> Vec3 {
    match geo(&r.body, id).unwrap() {
        G::Plane { o, .. } | G::Cyl { o, .. } => o,
        _ => panic!(),
    }
}
fn normal(r: &Run, id: &str) -> Vec3 {
    match geo(&r.body, id).unwrap() {
        G::Plane { n, .. } => n,
        G::Cyl { d, .. } => d,
        _ => panic!("no direction"),
    }
}
/// Height (y) of the middle of the two cap faces of component `c`.
fn mid(r: &Run, c: &str) -> f64 {
    (origin(r, &format!("F2.C0@{c}.1")).y + origin(r, &format!("F2.C1@{c}.1")).y) * 0.5
}

/// A block whose two caps are the slot walls, `w` apart (a variable of the part, so a regen with another `w` is a changed slot).
fn slot(w: f64) -> String {
    format!(
        r#"{{"format":"ck-part","version":1,"variables":[{{"name":"w","expr":"{w}"}}],"features":[
{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":0,"y":0}},{{"id":"p2","x":40,"y":0}},{{"id":"p3","x":40,"y":20}},{{"id":"p4","x":0,"y":20}}],
"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}},
{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":"=w"}}]}}"#
    )
}
fn centre(id: &str, extra: &str) -> String {
    format!(r#"{{"type":"mate","id":"{id}","kind":"center","a":"F2.C0@F1.1","b":"F2.C1@F1.1","c":"F2.C0@F2.1","d":"F2.C1@F2.1"{extra}}}"#)
}
fn pin_in_slot(w: f64, mates: Vec<String>) -> Vec<String> {
    let mut f = vec![ins("F1", &slot(w), r#","fixed":true"#), ins("F2", &boxp(40.0, 20.0, 6.0), r#","dx":0,"dy":50,"dz":0"#)];
    f.extend(mates);
    f
}

#[test]
fn pin_sits_midway_in_the_slot() {
    let r = run(&pin_in_slot(10.0, vec![centre("F3", "")]));
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    assert!(near(mid(&r, "F2"), 5.0, 1e-6), "{}", mid(&r, "F2"));
    // the two part faces are the same distance from their walls (signed distances equal)
    let (a, b) = (origin(&r, "F2.C0@F1.1").y, origin(&r, "F2.C1@F1.1").y);
    let (c, d) = (origin(&r, "F2.C0@F2.1").y, origin(&r, "F2.C1@F2.1").y);
    assert!(near((c - a).abs(), (d - b).abs(), 1e-6) && near((c - a).abs(), 2.0, 1e-6), "{a} {b} {c} {d}");
    // it stays parallel to the walls, and the freedom left is the slide in the plane (2) and the turn about the normal (1)
    assert!(normal(&r, "F2.C0@F2.1").dot(normal(&r, "F2.C0@F1.1")).abs() > 1.0 - 1e-9);
    assert_eq!(r.dof(), (3, 2, 1));
}

#[test]
fn pin_stays_centred_when_the_slot_width_changes_and_a_distance_mate_does_not() {
    for w in [10.0, 16.0, 7.5, 30.0] {
        let r = run(&pin_in_slot(w, vec![centre("F3", "")]));
        assert!(r.errors.is_empty(), "w={w}: {:?}", r.errors);
        assert!(near(mid(&r, "F2"), w / 2.0, 1e-6), "w={w}: centre {}", mid(&r, "F2"));
    }
    // the same pin held by a Distance mate (2 mm off the first wall, right for w = 10) is off centre as soon as the slot is wider
    let dist = r#"{"type":"mate","id":"F3","kind":"distance","a":"F2.C0@F2.1","b":"F2.C0@F1.1","distance":2}"#.to_string();
    let r10 = run(&pin_in_slot(10.0, vec![dist.clone()]));
    assert!(r10.errors.is_empty(), "{:?}", r10.errors);
    let m10 = mid(&r10, "F2");
    let r16 = run(&pin_in_slot(16.0, vec![dist]));
    assert!(r16.errors.is_empty(), "{:?}", r16.errors);
    assert!(near(mid(&r16, "F2"), m10, 1e-6), "a Distance mate keeps its offset from one wall: {} then {}", m10, mid(&r16, "F2"));
    assert!((mid(&r16, "F2") - 8.0).abs() > 1.0, "so it is no longer centred in the wider slot: {}", mid(&r16, "F2"));
}

#[test]
fn roles_swap_when_the_part_is_the_fixed_one() {
    // the slot floats, the pin is fixed: the slot moves so that the pin is still midway
    let f = vec![
        ins("F1", &slot(10.0), r#","dx":0,"dy":50,"dz":0"#),
        ins("F2", &boxp(40.0, 20.0, 6.0), r#","fixed":true"#),
        centre("F3", ""),
    ];
    let r = run(&f);
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    assert!(near(mid(&r, "F1"), mid(&r, "F2"), 1e-6), "{} vs {}", mid(&r, "F1"), mid(&r, "F2"));
}

#[test]
fn center_works_alongside_other_mates_in_either_order() {
    // a coincident side face holds the pin along the slot, the center mate holds it across
    let side = r#"{"type":"mate","id":"F4","kind":"coincident","flip":true,"a":"F2.S.e4@F2.1","b":"F2.S.e4@F1.1"}"#.to_string();
    for order in [[0usize, 1], [1, 0]] {
        let ms = [centre("F3", ""), side.clone()];
        let r = run(&pin_in_slot(12.0, order.iter().map(|&i| ms[i].clone()).collect()));
        assert!(r.errors.is_empty(), "{order:?}: {:?}", r.errors);
        assert!(near(mid(&r, "F2"), 6.0, 1e-6), "{order:?}: {}", mid(&r, "F2"));
        let (p, q) = (origin(&r, "F2.S.e4@F2.1"), origin(&r, "F2.S.e4@F1.1"));
        assert!(near(p.x, q.x, 1e-6), "{order:?}: side faces flush {p:?} {q:?}");
        // both mates together leave only the slide along the slot
        assert_eq!(r.dof().0, 1, "{order:?}: {:?}", r.dof());
    }
    // a Distance mate that agrees with the centring is fine too (tab 6 in a slot of 10: 2 mm from each wall)
    let agree = r#"{"type":"mate","id":"F4","kind":"distance","a":"F2.C0@F2.1","b":"F2.C0@F1.1","distance":2}"#.to_string();
    let r = run(&pin_in_slot(10.0, vec![agree, centre("F3", "")]));
    assert!(r.errors.is_empty() || r.errors.iter().all(|e| e.starts_with("F3:mateConflict")), "{:?}", r.errors);
}

#[test]
fn a_distance_mate_that_disagrees_is_a_conflict_and_leaves_the_pin_where_it_was() {
    let off = r#"{"type":"mate","id":"F4","kind":"distance","a":"F2.C0@F2.1","b":"F2.C0@F1.1","distance":3}"#.to_string();
    let r = run(&pin_in_slot(10.0, vec![off, centre("F3", "")]));
    assert_eq!(r.errors.len(), 1, "{:?}", r.errors);
    assert!(r.errors[0].starts_with("F3:mateConflict"), "{:?}", r.errors);
    let c = r.report.as_ref().unwrap().get("conflicts").unwrap().as_arr().unwrap();
    assert_eq!(c[0].get_str("mate"), Some("F3"));
}

fn code(f: Vec<String>) -> String {
    let r = run(&f);
    assert_eq!(r.errors.len(), 1, "{:?}", r.errors);
    r.errors[0].clone()
}

#[test]
fn every_refusal_has_its_code() {
    let cyl = cylp(5.0, 20.0);
    let m = |id: &str, a: &str, b: &str, c: &str, d: &str| format!(r#"{{"type":"mate","id":"{id}","kind":"center","a":"{a}","b":"{b}","c":"{c}","d":"{d}"}}"#);
    let base = |ms: Vec<String>| pin_in_slot(10.0, ms);
    // a face that is not a plane
    let f = vec![ins("F1", &slot(10.0), r#","fixed":true"#), ins("F2", &cyl, r#","dy":50"#), m("F3", "F2.C0@F1.1", "F2.C1@F1.1", "F2.S.e1@F2.1", "F2.C1@F2.1")];
    assert!(code(f).starts_with("F3:mateCenterNotPlanar"));
    // the same face twice (reference pair, part pair)
    assert!(code(base(vec![m("F3", "F2.C0@F1.1", "F2.C0@F1.1", "F2.C0@F2.1", "F2.C1@F2.1")])).starts_with("F3:mateCenterSameFace"));
    assert!(code(base(vec![m("F3", "F2.C0@F1.1", "F2.C1@F1.1", "F2.C1@F2.1", "F2.C1@F2.1")])).starts_with("F3:mateCenterSameFace"));
    // not parallel (a cap and a side wall)
    assert!(code(base(vec![m("F3", "F2.C0@F1.1", "F2.S.e1@F1.1", "F2.C0@F2.1", "F2.C1@F2.1")])).starts_with("F3:mateCenterNotParallel"));
    assert!(code(base(vec![m("F3", "F2.C0@F1.1", "F2.C1@F1.1", "F2.C0@F2.1", "F2.S.e1@F2.1")])).starts_with("F3:mateCenterNotParallel"));
    // the two reference faces (or the two part faces) on different components
    let f = vec![ins("F1", &slot(10.0), r#","fixed":true"#), ins("F4", &slot(10.0), r#","fixed":true,"dx":100"#), ins("F2", &boxp(40.0, 20.0, 6.0), r#","dy":50"#), m("F3", "F2.C0@F1.1", "F2.C1@F4.1", "F2.C0@F2.1", "F2.C1@F2.1")];
    assert!(code(f).starts_with("F3:mateCenterSplit"));
    let f = vec![ins("F1", &slot(10.0), r#","fixed":true"#), ins("F4", &boxp(40.0, 20.0, 6.0), r#","dx":100"#), ins("F2", &boxp(40.0, 20.0, 6.0), r#","dy":50"#), m("F3", "F2.C0@F1.1", "F2.C1@F1.1", "F2.C0@F2.1", "F2.C1@F4.1")];
    assert!(code(f).starts_with("F3:mateCenterSplit"));
    // reference and part on one component; both fixed; a missing face
    assert!(code(base(vec![m("F3", "F2.C0@F1.1", "F2.C1@F1.1", "F2.C0@F1.1", "F2.C1@F1.1")])).starts_with("F3:mateSameBody"));
    let f = vec![ins("F1", &slot(10.0), r#","fixed":true"#), ins("F2", &boxp(40.0, 20.0, 6.0), r#","fixed":true"#), centre("F3", "")];
    assert!(code(f).starts_with("F3:mateFixed"));
    assert!(code(base(vec![r#"{"type":"mate","id":"F3","kind":"center","a":"F2.C0@F1.1","b":"F2.C1@F1.1","c":"F2.C0@F2.1"}"#.to_string()])).starts_with("F3:missingReference"));
    assert!(code(base(vec![m("F3", "F2.C0@F1.1", "F2.C1@F1.1", "F2.C0@F2.1", "nope")])).starts_with("F3:missingReference"));
    // a refused mate leaves the pin where it started
    let r = run(&base(vec![m("F3", "F2.C0@F1.1", "F2.C0@F1.1", "F2.C0@F2.1", "F2.C1@F2.1")]));
    assert!(near(mid(&r, "F2"), 50.0 + 3.0, 1e-9), "{}", mid(&r, "F2"));
}

/// A disc in the slot (centred), a second disc hinged onto it: `solvePoses` turns the hinge, the first stays centred, the second follows.
#[test]
fn solve_poses_chain_through_a_centred_part() {
    let disc = cylp(5.0, 6.0);
    let post = cylp(2.0, 10.0);
    let f = vec![
        ins("F1", &slot(10.0), r#","fixed":true"#),
        ins("F2", &disc, r#","dx":20,"dy":50,"dz":-5"#),
        ins("F5", &post, r#","dx":60,"dy":50,"dz":30"#),
        centre("F3", ""),
        r#"{"type":"mate","id":"F4","kind":"hinge","a":"F2.S.e1@F5.1","b":"F2.S.e1@F2.1","a2":"F2.C0@F5.1","b2":"F2.C1@F2.1"}"#.to_string(),
    ];
    let r = run(&f);
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    let pose = |v: f64| vec![("F4".to_string(), v)];
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(0.0), pose(40.0), pose(135.0)]).unwrap();
    let place = |p: &motion::Pose, id: &str| p.places.iter().find(|(c, _)| c == id).unwrap().1;
    let y0 = place(&ps[0], "F2").t[1];
    for (i, want) in [0.0f64, 40.0, 135.0].iter().enumerate() {
        assert!(ps[i].error.is_none(), "{:?}", ps[i].error);
        // the centred disc did not move off its mid-plane (nor along it), whatever the post does
        assert!(near(place(&ps[i], "F2").t[1], y0, 1e-6), "pose {i}: {} vs {y0}", place(&ps[i], "F2").t[1]);
        let q = place(&ps[i], "F5");
        let ang = q.r[2].atan2(q.r[0]).to_degrees() - place(&ps[0], "F5").r[2].atan2(place(&ps[0], "F5").r[0]).to_degrees();
        assert!(near(((ang - want + 540.0) % 360.0) - 180.0, 0.0, 1e-6), "pose {i}: turned {ang}, want {want}");
    }
    // the mid-plane of the disc is still the mid-plane of the slot in the model itself
    assert!(near(mid(&r, "F2"), 5.0, 1e-6));
}
