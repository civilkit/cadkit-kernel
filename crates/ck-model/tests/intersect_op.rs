//! `op: "intersect"` (alias `common`) on the features that build a tool solid: only the volume the tool shares with the
//! body is kept. Volumes are closed forms (boxes and cylinders), every result is checked valid.
//!
//! Rules pinned here (see book/src/format/features-solids.md, "Operations and the body"):
//! * an extrude intersect runs against the sketch normal unless `flip`, as a cut does;
//! * a tool that shares no volume with the body is refused (`intersectNoOverlap`), the body stays as it was;
//! * several bodies: without `target` every body the tool meets is intersected, the others stay; with `target` only
//!   the named ones (a named body the tool misses stays as it is; `intersectNoOverlap` when it meets none);
//! * pieces keep the body's name; faces keep the persistent name of the face they came from.

#![allow(dead_code)]

use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, RegenResult, Tracer};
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

struct Run {
    result: RegenResult,
    body: Option<ck_topo::body::Body>,
}

impl Run {
    fn errors(&self) -> Vec<String> {
        self.result.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect()
    }
    fn error_params(&self, code: &str) -> ck_json::Json {
        let e = self.result.errors.iter().find(|e| e.error.code == code).unwrap_or_else(|| panic!("no {code}: {:?}", self.errors()));
        ck_json::Json::Obj(e.error.params.clone())
    }
    fn volume(&self) -> f64 {
        self.body.as_ref().map_or(0.0, |b| ck_topo::mass::mass_props(b).volume)
    }
    fn lumps(&self) -> usize {
        self.body.as_ref().map_or(0, |b| ck_topo::region::components(b).len())
    }
    fn faces(&self) -> Vec<String> {
        let b = self.body.as_ref().unwrap();
        let mut v: Vec<String> = b.face_ids().map(|f| b.face_id_str(f)).collect();
        v.sort();
        v
    }
    fn names(&self) -> Vec<Option<String>> {
        let b = self.body.as_ref().unwrap();
        b.lump_ids().map(|l| b.lump(l).name.clone()).collect()
    }
    fn mass_bodies(&self) -> Vec<ck_json::Json> {
        let j = ck_topo::mass::mass_props_json(self.body.as_ref().unwrap(), true, None);
        j.get("bodies").and_then(|b| b.as_arr()).unwrap().to_vec()
    }
    fn volume_of(&self, name: &str) -> f64 {
        self.mass_bodies().iter().filter(|b| b.get_str("name") == Some(name)).filter_map(|b| b.get("volume").and_then(|v| v.as_f64())).sum()
    }
    fn clean(&self) {
        assert!(self.errors().is_empty(), "{:?}", self.errors());
        let b = self.body.as_ref().unwrap();
        assert!(ck_check::validate(b, 1e-6).is_empty(), "invalid result: {:?}", ck_check::validate(b, 1e-6));
    }
    fn has_error(&self, code: &str) -> bool {
        self.errors().iter().any(|e| e.ends_with(&format!(":{code}")))
    }
}

fn run(features: &str) -> Run {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let result = regen::regen(&part, &RegenOpts::default(), &mut ex);
    Run { result, body: ex.brep.body.clone() }
}

/// Rectangle [x0,x1] x [y0,y1] on the top plane.
fn rect(id: &str, x0: f64, x1: f64, y0: f64, y1: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":{x0},"y":{y0}}},{{"id":"p2","x":{x1},"y":{y0}}},{{"id":"p3","x":{x1},"y":{y1}}},{{"id":"p4","x":{x0},"y":{y1}}}],
          "entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#
    )
}

/// Circle about (cx, cy) of radius r on the top plane.
fn circle(id: &str, cx: f64, cy: f64, r: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":{cx},"y":{cy}}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}],"constraints":[]}}"#
    )
}

/// The base: box [0,20] x [0,10] on the top plane, 10 high (along the plane normal), volume 2000.
fn base() -> String {
    format!(r#"{},{{"type":"extrude","id":"F2","op":"add","sketch":"S1","end":"blind","depth":10}}"#, rect("S1", 0.0, 20.0, 0.0, 10.0))
}

/// Box [x0,x1] x [0,10] x 10 as a body of its own with this name.
fn named_box(id: u32, x0: f64, x1: f64, name: &str) -> String {
    format!(
        r#"{},{{"type":"extrude","id":"F{id}","op":"newBody","sketch":"S{id}","end":"blind","depth":10,"body":"{name}"}}"#,
        rect(&format!("S{id}"), x0, x1, 0.0, 10.0)
    )
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-4 * b.abs().max(1.0)
}

fn cyl(cx: f64, extra: &str) -> String {
    format!(r#"{},{},{{"type":"extrude","id":"F4","op":"intersect","sketch":"S3","end":"blind","depth":20{extra}}}"#, base(), circle("S3", cx, 5.0, 4.0))
}

#[test]
fn box_and_cylinder_keep_the_cylinder_inside_the_box() {
    // a cylinder r 4, 20 long, from the base plane up through the box (10 high): pi r^2 10 is left
    let r = run(&cyl(10.0, r#","flip":true"#));
    r.clean();
    assert!(near(r.volume(), PI * 16.0 * 10.0), "{} vs {}", r.volume(), PI * 160.0);
    assert_eq!(r.lumps(), 1);
}

#[test]
fn common_is_read_as_intersect() {
    let r = run(&cyl(10.0, r#","flip":true"#).replace(r#""op":"intersect""#, r#""op":"common""#));
    r.clean();
    assert!(near(r.volume(), PI * 160.0), "{}", r.volume());
}

#[test]
fn a_profile_partly_outside_the_body_keeps_the_part_inside() {
    // the circle sits on the box's end x = 20: half of it is inside
    let r = run(&cyl(20.0, r#","flip":true"#));
    r.clean();
    assert!(near(r.volume(), PI * 16.0 * 10.0 / 2.0), "{} vs {}", r.volume(), PI * 80.0);
}

#[test]
fn faces_keep_the_names_of_the_faces_they_came_from() {
    // the cylinder wall is the tool's side face F4.S.e1; its ends are the box's own caps (F2.C0 at the sketch plane, F2.C1 at
    // the top): no box side face survives
    let r = run(&cyl(10.0, r#","flip":true"#));
    r.clean();
    assert_eq!(r.faces(), vec!["F2.C0", "F2.C1", "F4.S.e1"]);
    // stable: the same document gives the same names
    assert_eq!(run(&cyl(10.0, r#","flip":true"#)).faces(), r.faces());
    // partly outside: the box end x = 20 (the side face from sketch edge e2) closes the half cylinder
    let h = run(&cyl(20.0, r#","flip":true"#));
    h.clean();
    assert_eq!(h.faces(), vec!["F2.C0", "F2.C1", "F2.S.e2", "F4.S.e1"]);
}

#[test]
fn intersect_runs_into_the_body_like_a_cut() {
    // without flip the tool runs against the sketch normal, away from the box: nothing is shared
    let r = run(&cyl(10.0, ""));
    assert!(r.has_error("intersectNoOverlap"), "{:?}", r.errors());
    assert!(near(r.volume(), 2000.0), "the body stays as it was: {}", r.volume());
    // mid-plane: the half that enters the box is kept
    let m = run(&cyl(10.0, "").replace(r#""end":"blind","depth":20"#, r#""end":"mid","depth":20"#));
    m.clean();
    assert!(near(m.volume(), PI * 160.0), "{}", m.volume());
}

#[test]
fn a_tool_that_misses_the_body_is_refused() {
    let r = run(&cyl(100.0, r#","flip":true"#));
    assert!(r.has_error("intersectNoOverlap"), "{:?}", r.errors());
    let p = r.error_params("intersectNoOverlap");
    assert!(p.get_str("detail").is_some() && p.get_str("hint").is_some(), "{p:?}");
    assert!(near(r.volume(), 2000.0));
    assert_eq!(r.faces().len(), 6, "the body is untouched");
}

#[test]
fn a_tool_that_only_touches_a_face_is_refused() {
    // the box [20,30] stands against the end x = 20 of the base: they share a face, no volume
    let f = format!(r#"{},{},{{"type":"extrude","id":"F4","op":"intersect","sketch":"S3","end":"blind","depth":10,"flip":true}}"#, base(), rect("S3", 20.0, 30.0, 0.0, 10.0));
    let r = run(&f);
    assert!(r.has_error("intersectNoOverlap"), "{:?}", r.errors());
    assert!(near(r.volume(), 2000.0));
}

#[test]
fn intersect_with_no_body_is_nothing_to_cut() {
    let r = run(&format!(r#"{},{{"type":"extrude","id":"F4","op":"intersect","sketch":"S3","end":"blind","depth":20}}"#, circle("S3", 0.0, 0.0, 4.0)));
    assert!(r.has_error("nothingToCut"), "{:?}", r.errors());
}

#[test]
fn a_tool_that_holds_the_whole_body_leaves_it_as_it_was() {
    let f = format!(r#"{},{},{{"type":"extrude","id":"F4","op":"intersect","sketch":"S3","end":"mid","depth":100}}"#, base(), rect("S3", -5.0, 25.0, -5.0, 15.0));
    let r = run(&f);
    r.clean();
    assert!(near(r.volume(), 2000.0));
}

/// A revolve: a cylinder r 3 about the vertical axis x = 5 of the front plane, from y = -3 to 3 (as in cut_from_bodies.rs).
fn rev(features: &str, extra: &str) -> String {
    format!(
        r#"{features},{{"type":"sketch","id":"SR","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"a","x":5,"y":-3}},{{"id":"b","x":8,"y":-3}},{{"id":"c","x":8,"y":3}},{{"id":"d","x":5,"y":3}}],"entities":[{{"type":"line","id":"e1","p1":"a","p2":"b"}},{{"type":"line","id":"e2","p1":"b","p2":"c"}},{{"type":"line","id":"e3","p1":"c","p2":"d"}},{{"type":"line","id":"e4","p1":"d","p2":"a"}},{{"type":"line","id":"ax","p1":"a","p2":"d","construction":true}}],"constraints":[]}},{{"type":"revolve","id":"FR","op":"intersect","sketch":"SR","axis":"ax","angle":360{extra}}}"#
    )
}

#[test]
fn revolve_intersect_keeps_the_shared_volume() {
    // the cylinder (r 3, y -3..3, centred on the base plane) enters the box with its upper half, and with half of its
    // section across the box's face on the front plane: a quarter of pi 9 6 is left
    let r = run(&rev(&base(), ""));
    r.clean();
    let want = PI * 9.0 * 6.0 / 4.0;
    assert!(near(r.volume(), want), "{} vs {want}", r.volume());
    assert!(r.faces().contains(&"FR.S.e2".to_string()), "the revolved wall keeps its name: {:?}", r.faces());
}

#[test]
fn revolve_intersect_that_misses_is_refused() {
    let far = format!(r#"{},{{"type":"extrude","id":"F2","op":"add","sketch":"S1","end":"blind","depth":10}}"#, rect("S1", 50.0, 70.0, 0.0, 10.0));
    let r = run(&rev(&far, ""));
    assert!(r.has_error("intersectNoOverlap"), "{:?}", r.errors());
    assert!(near(r.volume(), 2000.0));
}

/// A: [0,10], B: [5,15], C: [20,30] (1000 each), then an intersect box [x0,x1] x [0,10] x 10 with `extra`.
fn abc(x0: f64, x1: f64, extra: &str) -> Run {
    let f = format!(
        r#"{},{},{},{},{{"type":"extrude","id":"F9","op":"intersect","sketch":"S9","end":"blind","depth":10,"flip":true{extra}}}"#,
        named_box(1, 0.0, 10.0, "A"),
        named_box(2, 5.0, 15.0, "B"),
        named_box(3, 20.0, 30.0, "C"),
        rect("S9", x0, x1, 0.0, 10.0)
    );
    run(&f)
}

#[test]
fn without_a_target_every_body_the_tool_meets_is_intersected() {
    let r = abc(8.0, 22.0, "");
    r.clean();
    assert!(near(r.volume_of("A"), 200.0) && near(r.volume_of("B"), 700.0) && near(r.volume_of("C"), 200.0), "{:?}", r.mass_bodies());
}

#[test]
fn a_body_the_tool_does_not_meet_stays_as_it_is() {
    let r = abc(8.0, 12.0, "");
    r.clean();
    assert!(near(r.volume_of("A"), 200.0) && near(r.volume_of("B"), 400.0) && near(r.volume_of("C"), 1000.0), "{:?}", r.mass_bodies());
    assert_eq!(r.names(), vec![Some("A".to_string()), Some("B".to_string()), Some("C".to_string())]);
}

#[test]
fn a_target_limits_the_intersect_to_the_named_bodies() {
    let r = abc(8.0, 22.0, r#","target":{"body":"B"}"#);
    r.clean();
    assert!(near(r.volume_of("A"), 1000.0) && near(r.volume_of("B"), 700.0) && near(r.volume_of("C"), 1000.0), "{:?}", r.mass_bodies());
    let l = abc(8.0, 12.0, r#","target":[{"body":"A"},{"body":"C"}]"#);
    l.clean();
    assert!(near(l.volume_of("A"), 200.0) && near(l.volume_of("B"), 1000.0) && near(l.volume_of("C"), 1000.0), "{:?}", l.mass_bodies());
}

#[test]
fn a_target_the_tool_misses_is_refused() {
    let r = abc(8.0, 12.0, r#","target":{"body":"C"}"#);
    assert!(r.has_error("intersectNoOverlap"), "{:?}", r.errors());
    assert!(near(r.volume_of("A"), 1000.0) && near(r.volume_of("B"), 1000.0) && near(r.volume_of("C"), 1000.0));
}

#[test]
fn pieces_of_a_split_keep_the_body_name() {
    // a U: box P [0,30] x [0,10] x 10 with a slot [10,20] x [0,5] cut through; an intersect slab [0,30] x [0,4] keeps the two
    // prong ends, two lumps of 400, both named P
    let f = format!(
        r#"{},{},{{"type":"extrude","id":"F3","op":"cut","sketch":"S3","end":"throughBoth"}},{},{{"type":"extrude","id":"F5","op":"intersect","sketch":"S5","end":"blind","depth":10,"flip":true}}"#,
        named_box(1, 0.0, 30.0, "P"),
        rect("S3", 10.0, 20.0, -1.0, 5.0),
        rect("S5", -1.0, 31.0, -1.0, 4.0)
    );
    let r = run(&f);
    r.clean();
    assert_eq!(r.lumps(), 2, "{:?}", r.mass_bodies());
    assert_eq!(r.names(), vec![Some("P".to_string()), Some("P".to_string())]);
    assert!(near(r.volume(), 800.0), "{}", r.volume());
}

#[test]
fn features_that_do_not_take_intersect_refuse_it() {
    let bs = format!(r#"{},{{"type":"boundingSolid","id":"F4","op":"intersect"}}"#, base());
    let r = run(&bs);
    assert!(r.has_error("invalidValue"), "{:?}", r.errors());
    // a body name names a new body only
    let r = run(&cyl(10.0, r#","flip":true,"body":"X""#));
    assert!(r.has_error("invalidValue"), "{:?}", r.errors());
}

#[test]
fn a_pattern_of_an_intersect_is_refused() {
    let f = format!(r#"{},{{"type":"lpattern","id":"F5","seeds":["F4"],"dir":{{"kind":"axis","axis":"x"}},"spacing":5,"count":2}}"#, cyl(10.0, r#","flip":true"#));
    let r = run(&f);
    assert!(r.has_error("invalidValue"), "{:?}", r.errors());
    assert!(near(r.volume(), PI * 160.0), "the intersect itself stands: {}", r.volume());
}

#[test]
fn sphere_intersect_keeps_the_part_inside() {
    // a ball r 5 about a corner of the box (0, 0, 0)-ish: only what lies in the box is kept, and it is less than the ball
    let f = format!(r#"{},{{"type":"sphere","id":"F4","op":"intersect","center":[10,5,0],"radius":3}}"#, base());
    let r = run(&f);
    r.clean();
    assert!(r.volume() > 0.0 && r.volume() < 4.0 / 3.0 * PI * 27.0 + 1e-6, "{}", r.volume());
}
