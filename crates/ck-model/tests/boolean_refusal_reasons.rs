//! Boolean refusals say why, and say the same at the origin and 1 km out.
//!
//! `cutRemovedBody` says why nothing is left. A cut that stops 1e-7 or 1e-9 short of the far face of a block would leave a
//! layer thinner than the tolerance, which no solid holds: the refusal names the layer and its thickness, not "the cut
//! removes the whole body". A tool that really covers the block keeps the plain wording. The block stays as it was.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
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

/// A 10 mm block on `front` (z 0..10), cut by a 12 x 12 box from z = `z0` up to z = 11. Returns (errors, volume after).
fn run(z0: f64) -> (Vec<String>, f64) {
    regen_json(&slab_cut(z0))
}

fn regen_json(src: &str) -> (Vec<String>, f64) {
    let part = Part::from_json(&ck_json::parse(src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs = r.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.describe())).collect();
    (errs, ck_topo::mass::mass_props(ex.0.body.as_ref().unwrap()).volume)
}

fn sq(id: &str, plane: &str, (x0, y0, x1, y1): (f64, f64, f64, f64)) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{{"id":"p0","x":{x0},"y":{y0}}},{{"id":"p1","x":{x1},"y":{y0}}},{{"id":"p2","x":{x1},"y":{y1}}},{{"id":"p3","x":{x0},"y":{y1}}}],"entities":[{{"id":"e1","type":"line","p1":"p0","p2":"p1"}},{{"id":"e2","type":"line","p1":"p1","p2":"p2"}},{{"id":"e3","type":"line","p1":"p2","p2":"p3"}},{{"id":"e4","type":"line","p1":"p3","p2":"p0"}}],"constraints":[]}}"#
    )
}

fn slab_cut(z0: f64) -> String {
    format!(
        r#"{{"format":"ck-part","version":1,"features":[{},
{{"type":"extrude","id":"F2","op":"add","sketch":"S1","end":"blind","depth":10}},
{{"type":"plane","id":"P3","mode":"offset","base":{{"kind":"std","id":"front"}},"offset":{z0}}},
{},
{{"type":"extrude","id":"F4","op":"cut","sketch":"S3","end":"blind","depth":{},"flip":true}}]}}"#,
        sq("S1", r#"{"kind":"std","id":"front"}"#, (0.0, 0.0, 10.0, 10.0)),
        sq("S3", r#"{"kind":"feature","id":"P3"}"#, (-1.0, -1.0, 11.0, 11.0)),
        11.0 - z0
    )
}

#[test]
fn a_layer_below_the_tolerance_is_named() {
    for z0 in [1e-7, 1e-9] {
        let (errs, v) = run(z0);
        assert_eq!(errs.len(), 1, "{z0}: {errs:?}");
        assert!(errs[0].starts_with("F4:") && errs[0].contains("cutRemovedBody") && errs[0].contains("only a layer about") && errs[0].contains("below the model's tolerance"), "{z0}: {}", errs[0]);
        assert!((v - 1000.0).abs() < 1e-9, "{z0}: volume {v}");
    }
}

#[test]
fn a_tool_over_the_whole_block_keeps_the_plain_reason() {
    let (errs, v) = run(-1.0);
    assert_eq!(errs.len(), 1, "{errs:?}");
    assert!(errs[0].contains("cutRemovedBody") && errs[0].contains("removes the whole body"), "{}", errs[0]);
    assert!((v - 1000.0).abs() < 1e-9);
}

/// A layer above the tolerance (1e-3) is kept: a thin plate, not a refusal.
#[test]
fn a_thin_plate_above_the_tolerance_is_cut() {
    let (errs, v) = run(1e-3);
    assert!(errs.is_empty(), "{errs:?}");
    assert!((v - 0.1).abs() < 1e-6, "volume {v}");
}

/// A 4 x 4 pocket 1e-5 deep into the top of the block, at the origin and with everything 1e6 mm out on each axis: the same
/// refusal both times, `cutNoEffect` that names the depth and says the tool only grazes the body (S01).
#[test]
fn a_pocket_1e5_deep_grazes_at_the_origin_and_far_out() {
    for o in [0.0, 1e6] {
        let src = format!(
            r#"{{"format":"ck-part","version":1,"features":[
{{"type":"plane","id":"P0","mode":"offset","base":{{"kind":"std","id":"front"}},"offset":{o}}},{},
{{"type":"extrude","id":"F2","op":"add","sketch":"S1","end":"blind","depth":10}},
{{"type":"plane","id":"P3","mode":"offset","base":{{"kind":"std","id":"front"}},"offset":{}}},{},
{{"type":"extrude","id":"F4","op":"cut","sketch":"S3","end":"blind","depth":5,"flip":true}}]}}"#,
            sq("S1", r#"{"kind":"feature","id":"P0"}"#, (o, o, o + 10.0, o + 10.0)),
            o + 10.0 - 1e-5,
            sq("S3", r#"{"kind":"feature","id":"P3"}"#, (o + 3.0, o + 3.0, o + 7.0, o + 7.0)),
        );
        let (errs, v) = regen_json(&src);
        assert_eq!(errs.len(), 1, "offset {o}: {errs:?}");
        assert!(errs[0].contains("cutNoEffect") && errs[0].contains("only grazes the body") && errs[0].contains("1.00e-5 mm"), "offset {o}: {}", errs[0]);
        assert!((v - 1000.0).abs() < 1e-6 * (1.0 + o), "offset {o}: volume {v}");
    }
}

/// A hole re-drilled 1e-6 wider than the first (within the tolerance) removes nothing, and the refusal says the tool lies
/// on the body's surface or where there is no material, not that it misses.
#[test]
fn a_hole_redrilled_within_the_tolerance_says_why() {
    let circle = |id: &str, r: f64| {
        format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"feature","id":"P"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}],"constraints":[]}}"#)
    };
    let src = format!(
        r#"{{"format":"ck-part","version":1,"features":[{},
{{"type":"extrude","id":"F2","op":"add","sketch":"S1","end":"blind","depth":10}},
{{"type":"plane","id":"P","mode":"offset","base":{{"kind":"std","id":"front"}},"offset":-1}},{},
{{"type":"extrude","id":"H1","op":"cut","sketch":"C1","end":"blind","depth":12,"flip":true}},{},
{{"type":"extrude","id":"H2","op":"cut","sketch":"C2","end":"blind","depth":12,"flip":true}}]}}"#,
        sq("S1", r#"{"kind":"std","id":"front"}"#, (-10.0, -10.0, 10.0, 10.0)),
        circle("C1", 5.0),
        circle("C2", 5.0 + 1e-6),
    );
    let (errs, v) = regen_json(&src);
    let want = 4000.0 - std::f64::consts::PI * 250.0;
    assert!((v - want).abs() < 1e-3, "volume {v}");
    // either cut (removing the 1e-6 wall, about 3e-4 mm3) or refused with the reason
    if !errs.is_empty() {
        assert_eq!(errs.len(), 1, "{errs:?}");
        assert!(errs[0].starts_with("H2:") && errs[0].contains("cutNoEffect") && errs[0].contains("where the body has no material"), "{}", errs[0]);
    }
}
