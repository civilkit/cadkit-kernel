//! Later features on the bodies of a part that a `split` cut into pieces: a block split into 2 and then 4 bodies, and cuts,
//! combines and fillets after it that pick a body by the name of a face the split planes crossed (the name the face had
//! before the split, which is how a reader of another CAD system's history knows it), by that name and a point, or by the
//! body's name. Also: a cut on a part whose bodies touch never welds them into one (the halves of a split, a body made
//! on the face of another, and the mirror of a cut).
//!
//! The block: 100 x 40 on the top plane (x -50..50, z -20..20), 60 up (y 0..60). `F2.S.e1` is its side at z = 20 (the top
//! plane's y runs along -z), `F2.C1` its top. The first split is at y = 30 (`Lo`, `Hi`), the next ones at x = 0 (`Lo L`, `Lo R`, `Hi L`, `Hi R`):
//! four 50 x 30 x 40 bodies.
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

fn run(features: &str) -> (Body, Vec<String>) {
    let src = format!(r#"{{"format":"ck-part","version":1,"bodyRules":2,"features":[{features}]}}"#);
    let part = Part::parse(&src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    (ex.0.body.clone().expect("a body"), r.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.describe())).collect())
}

/// A rectangle sketch `id` on `plane`, x0..x1 by y0..y1 in the sketch's own axes.
fn rect(id: &str, plane: &str, x0: f64, y0: f64, x1: f64, y1: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{plane},"constraints":[],"points":[{{"id":"a","x":{x0},"y":{y0}}},{{"id":"b","x":{x1},"y":{y0}}},{{"id":"c","x":{x1},"y":{y1}}},{{"id":"d","x":{x0},"y":{y1}}}],"entities":[{{"type":"line","id":"e1","p1":"a","p2":"b"}},{{"type":"line","id":"e2","p1":"b","p2":"c"}},{{"type":"line","id":"e3","p1":"c","p2":"d"}},{{"type":"line","id":"e4","p1":"d","p2":"a"}}]}}"#
    )
}

fn block() -> String {
    format!(r#"{},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":60}}"#, rect("F1", r#"{"kind":"std","id":"top"}"#, -50.0, -20.0, 50.0, 20.0))
}

/// The block split at y = 30 into `Lo` and `Hi`.
fn two() -> String {
    format!(
        r#"{},{{"type":"plane","id":"P1","mode":"offset","base":{{"kind":"std","id":"top"}},"offset":30}},
        {{"type":"split","id":"F3","plane":{{"kind":"feature","id":"P1"}},"names":["Lo","Hi"]}}"#,
        block()
    )
}

/// [`two`], each half split at x = 0.
fn four() -> String {
    format!(
        r#"{},{{"type":"split","id":"F4","plane":{{"kind":"std","id":"right"}},"target":{{"body":"Lo"}},"names":["Lo L","Lo R"]}},
        {{"type":"split","id":"F5","plane":{{"kind":"std","id":"right"}},"target":{{"body":"Hi"}},"names":["Hi L","Hi R"]}}"#,
        two()
    )
}

/// A cut from the top (y = 60) down `depth`, x 10..20, z -5..5, with `target` (JSON, or empty for none).
fn cut_from_top(id: &str, depth: f64, target: &str) -> String {
    let t = if target.is_empty() { String::new() } else { format!(r#","target":{target}"#) };
    format!(
        r#"{{"type":"plane","id":"{id}P","mode":"offset","base":{{"kind":"std","id":"top"}},"offset":60}},{},
        {{"type":"extrude","id":"{id}","op":"cut","sketch":"{id}S","end":"blind","depth":{depth}{t}}}"#,
        rect(&format!("{id}S"), &format!(r#"{{"kind":"feature","id":"{id}P"}}"#), 10.0, -5.0, 20.0, 5.0)
    )
}

fn vol(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

fn named_vol(b: &Body, name: &str) -> f64 {
    let ls: Vec<_> = b.lump_ids().filter(|&l| b.lump(l).name.as_deref() == Some(name)).collect();
    assert!(!ls.is_empty(), "no body {name}: {:?}", b.lump_ids().map(|l| b.lump(l).name.clone()).collect::<Vec<_>>());
    ls.into_iter().map(|l| vol(&ck_ops::interference::extract_lump(b, l))).sum()
}

fn clean(b: &Body) {
    let issues = ck_check::validate(b, ck_model::features::TOL);
    assert!(issues.is_empty(), "{:?}", issues.iter().map(|i| format!("{} {}", i.code, i.entity)).collect::<Vec<_>>());
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-7 * b.abs().max(1.0)
}

const Q: f64 = 50.0 * 30.0 * 40.0;

/// Volumes of `Lo L`, `Lo R`, `Hi L`, `Hi R`.
fn quarters(b: &Body) -> [f64; 4] {
    ["Lo L", "Lo R", "Hi L", "Hi R"].map(|n| named_vol(b, n))
}

#[test]
fn a_block_split_into_two_then_four_bodies() {
    let (b, errs) = run(&four());
    assert!(errs.is_empty(), "{errs:?}");
    clean(&b);
    assert_eq!(b.num_lumps(), 4);
    for v in quarters(&b) {
        assert!(close(v, Q), "{v}");
    }
    // the side the planes crossed is four pieces now; its old name is gone
    let pieces: Vec<String> = b.face_ids().map(|f| b.face_id_str(f)).filter(|n| n.starts_with("F2.S.e1~")).collect();
    assert_eq!(pieces.len(), 4, "{pieces:?}");
    assert!(b.find_face("F2.S.e1").is_none());
}

#[test]
fn a_cut_across_touching_bodies_cuts_each_and_welds_none() {
    // down 50 from the top through Hi R and into Lo R (across the split at y = 30): 10 x 10 x 30 from Hi R, 10 x 10 x 20 from Lo R
    let (b, errs) = run(&format!("{},{}", four(), cut_from_top("C1", 50.0, "")));
    assert!(errs.is_empty(), "{errs:?}");
    clean(&b);
    assert_eq!(b.num_lumps(), 4);
    let [ll, lr, hl, hr] = quarters(&b);
    assert!(close(ll, Q) && close(hl, Q), "{ll} {hl}");
    assert!(close(hr, Q - 3000.0), "{hr}");
    assert!(close(lr, Q - 2000.0), "{lr}");
}

#[test]
fn a_cut_targets_the_piece_of_an_old_face_name_under_its_point() {
    // the side's old name and a point on the piece of Hi R: only Hi R is cut, although the tool reaches Lo R too
    let (b, errs) = run(&format!("{},{}", four(), cut_from_top("C1", 50.0, r#"{"face":"F2.S.e1","at":[25,45,20]}"#)));
    assert!(errs.is_empty(), "{errs:?}");
    clean(&b);
    assert_eq!(b.num_lumps(), 4);
    let [ll, lr, hl, hr] = quarters(&b);
    assert!(close(ll, Q) && close(hl, Q) && close(lr, Q), "{ll} {lr} {hl}");
    assert!(close(hr, Q - 3000.0), "{hr}");
    // a point on the piece of Lo R: the cut reaches it 20 deep
    let (b, errs) = run(&format!("{},{}", four(), cut_from_top("C1", 50.0, r#"{"face":"F2.S.e1","at":[25,15,20]}"#)));
    assert!(errs.is_empty(), "{errs:?}");
    let [_, lr, _, hr] = quarters(&b);
    assert!(close(hr, Q) && close(lr, Q - 2000.0), "{lr} {hr}");
}

#[test]
fn a_cut_targeting_an_old_face_name_reaches_every_body_holding_a_piece() {
    // the old name alone stands for all four pieces: the cut acts on each body it reaches, misses the others
    let (b, errs) = run(&format!("{},{}", four(), cut_from_top("C1", 50.0, r#""F2.S.e1""#)));
    assert!(errs.is_empty(), "{errs:?}");
    assert_eq!(b.num_lumps(), 4);
    let [ll, lr, hl, hr] = quarters(&b);
    assert!(close(ll, Q) && close(hl, Q), "{ll} {hl}");
    assert!(close(hr, Q - 3000.0) && close(lr, Q - 2000.0), "{lr} {hr}");
    // a piece name that is gone (a later split cut the piece again, and the family was numbered anew) finds the pieces of
    // its face the same way; with a point, the one under it
    let (b, errs) = run(&format!("{},{}", four(), cut_from_top("C1", 10.0, r#"{"face":"F2.S.e1~9","at":[25,45,20]}"#)));
    assert!(errs.is_empty(), "{errs:?}");
    let [_, lr, hl, hr] = quarters(&b);
    assert!(close(hl, Q) && close(lr, Q) && close(hr, Q - 1000.0), "{lr} {hl} {hr}");
}

#[test]
fn a_name_that_no_face_ever_had_is_still_missing() {
    let (_, errs) = run(&format!("{},{}", four(), cut_from_top("C1", 50.0, r#""F2.S.e9""#)));
    assert!(errs.iter().any(|e| e.starts_with("C1:missingReference")), "{errs:?}");
    // a point on no piece of the face
    let (_, errs) = run(&format!("{},{}", four(), cut_from_top("C1", 50.0, r#"{"face":"F2.S.e1","at":[25,45,0]}"#)));
    assert!(errs.iter().any(|e| e.starts_with("C1:missingReference")), "{errs:?}");
}

#[test]
fn a_combine_picks_bodies_by_an_old_face_name_and_a_point_or_by_body_name() {
    // Lo L (by the old side name and a point on its piece) joined with Lo R (by body name): three bodies
    let doc = format!(r#"{},{{"type":"combine","id":"J1","op":"union","target":{{"face":"F2.S.e1","at":[-25,15,20]}},"tools":[{{"body":"Lo R"}}]}}"#, four());
    let (b, errs) = run(&doc);
    assert!(errs.is_empty(), "{errs:?}");
    clean(&b);
    assert_eq!(b.num_lumps(), 3);
    assert!(close(named_vol(&b, "Lo L"), 2.0 * Q), "{}", named_vol(&b, "Lo L"));
    assert!(close(named_vol(&b, "Hi L"), Q) && close(named_vol(&b, "Hi R"), Q));
    // and the tools by the old top name and a point: Hi R joins Hi L
    let doc = format!(r#"{doc},{{"type":"combine","id":"J2","op":"union","target":{{"body":"Hi L"}},"tools":[{{"face":"F2.C1","at":[25,60,0]}}]}}"#);
    let (b, errs) = run(&doc);
    assert!(errs.is_empty(), "{errs:?}");
    assert_eq!(b.num_lumps(), 2);
    assert!(close(named_vol(&b, "Hi L"), 2.0 * Q), "{}", named_vol(&b, "Hi L"));
    assert!(close(vol(&b), 4.0 * Q));
}

#[test]
fn a_combine_split_by_an_old_face_name_on_several_bodies_asks_for_a_point() {
    // `split` needs one target lump; the old side name has pieces on four
    let doc = format!(
        r#"{},{{"type":"plane","id":"P9","mode":"offset","base":{{"kind":"std","id":"front"}},"offset":0}},{},
        {{"type":"extrude","id":"T1","op":"newBody","sketch":"T1S","end":"blind","depth":5}},
        {{"type":"combine","id":"J1","op":"split","target":"F2.S.e1","tools":[{{"body":"T"}}]}}"#,
        four(),
        rect("T1S", r#"{"kind":"feature","id":"P9"}"#, -60.0, 10.0, 60.0, 20.0)
    );
    let (_, errs) = run(&doc);
    let e = errs.iter().find(|e| e.starts_with("J1:")).expect("J1 refused");
    assert!(e.contains("missingReference") && e.contains("F2.S.e1~"), "{e}");
}

#[test]
fn a_fillet_by_old_face_names_rounds_one_of_four_bodies() {
    // the edge between the side (z = 20) and the top (y = 60) at x = 25: on Hi R only
    let doc = format!(r#"{},{{"type":"fillet","id":"R1","radius":2,"edges":[{{"faces":["F2.S.e1","F2.C1"],"at":[25,60,20]}}]}}"#, four());
    let (b, errs) = run(&doc);
    assert!(errs.is_empty(), "{errs:?}");
    clean(&b);
    assert_eq!(b.num_lumps(), 4);
    let loss = (1.0 - std::f64::consts::PI / 4.0) * 4.0 * 50.0;
    let [ll, lr, hl, hr] = quarters(&b);
    assert!(close(ll, Q) && close(lr, Q) && close(hl, Q), "{ll} {lr} {hl}");
    assert!(close(hr, Q - loss), "{hr} vs {}", Q - loss);
}

#[test]
fn a_body_made_on_a_half_stays_apart_through_a_cut_and_its_mirror() {
    // a new body standing on the top of Hi (y 60..70, x -45..-35), then a pocket in Hi beside it (x -20..-10, 10 deep) and the
    // mirror of the pocket in the right plane (x 10..20): three bodies all along (one boolean with the whole part welded the
    // new body onto Hi)
    let doc = format!(
        r#"{},{{"type":"plane","id":"P2","mode":"offset","base":{{"kind":"std","id":"top"}},"offset":60}},{},
        {{"type":"extrude","id":"N1","op":"newBody","sketch":"N1S","end":"blind","depth":10,"body":"Lug"}},
        {},{{"type":"extrude","id":"C1","op":"cut","sketch":"C1S","end":"blind","depth":10}},
        {{"type":"mirror","id":"M1","seeds":["C1"],"plane":{{"kind":"std","id":"right"}}}}"#,
        two(),
        rect("N1S", r#"{"kind":"feature","id":"P2"}"#, -45.0, -5.0, -35.0, 5.0),
        rect("C1S", r#"{"kind":"feature","id":"P2"}"#, -20.0, -5.0, -10.0, 5.0)
    );
    let (b, errs) = run(&doc);
    assert!(errs.is_empty(), "{errs:?}");
    clean(&b);
    assert_eq!(b.num_lumps(), 3, "{:?}", b.lump_ids().map(|l| b.lump(l).name.clone()).collect::<Vec<_>>());
    assert!(close(named_vol(&b, "Lo"), 2.0 * Q));
    assert!(close(named_vol(&b, "Hi"), 2.0 * Q - 2.0 * 1000.0), "{}", named_vol(&b, "Hi"));
    assert!(close(named_vol(&b, "Lug"), 1000.0), "{}", named_vol(&b, "Lug"));
}
