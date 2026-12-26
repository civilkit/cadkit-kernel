//! A draft feature on the wall of an extruded ellipse or spline (a surface of extrusion): the wall becomes the ruled
//! surface the pull gives it (each section point moves along the pull and out or in by tan(angle) per unit of height),
//! checked against closed forms. For a closed convex section of area `A` and perimeter `P`, the section at height `h`
//! is its parallel curve at distance `h tan(a)`, of area `A + P s + pi s^2` (Steiner), so the drafted prism of height
//! `H` holds `A H -/+ P tan(a) H^2 / 2 + pi tan(a)^2 H^3 / 3` (inward / outward).
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, Tracer};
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

/// Regenerates `features` (JSON array items): (volume, area, validation issues, errors).
fn run(features: &[String]) -> (f64, f64, Vec<String>, Vec<String>) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs: Vec<String> = r.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect();
    match ex.brep.body.as_ref() {
        Some(b) => {
            let mp = ck_topo::mass::mass_props(b);
            let iss = ck_check::validate(b, 1e-6).iter().map(|i| format!("{} {}", i.code, i.detail)).collect();
            (mp.volume, mp.area, iss, errs)
        }
        None => (0.0, 0.0, vec![], errs),
    }
}

fn ellipse(a: f64, b: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":0,"y":0}},{{"id":"p","x":{a},"y":0}}],
        "entities":[{{"type":"ellipse","id":"e1","c":"c","p":"p","r":{b}}}],"constraints":[]}}"#
    )
}

fn closed_spline(pts: &[[f64; 2]]) -> String {
    let points: Vec<String> = pts.iter().enumerate().map(|(i, p)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, p[0], p[1])).collect();
    let ids: Vec<String> = (0..pts.len()).map(|i| format!(r#""p{i}""#)).collect();
    format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"constraints":[],"points":[{}],"entities":[{{"type":"spline","id":"e1","pts":[{}],"closed":true}}]}}"#,
        points.join(","),
        ids.join(",")
    )
}

fn extrude(depth: f64) -> String {
    format!(r#"{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{depth}}}"#)
}

fn draft(face: &str, deg: f64) -> String {
    format!(r#"{{"type":"draft","id":"F3","neutral":{{"kind":"std","id":"top"}},"faces":["{face}"],"angle":{deg}}}"#)
}

/// The drafted volume of a prism of height `h` over a convex section of area `a0` and perimeter `p`, by `deg` (the
/// section grows with height when `out`).
fn steiner(a0: f64, p: f64, h: f64, deg: f64, out: bool) -> f64 {
    let t = deg.to_radians().tan();
    let s = if out { 1.0 } else { -1.0 };
    a0 * h + s * p * t * h * h / 2.0 + PI * t * t * h * h * h / 3.0
}

/// Ramanujan's second approximation of the perimeter of an ellipse (relative error about 1e-10 at b/a = 0.75).
fn ellipse_perimeter(a: f64, b: f64) -> f64 {
    let h = ((a - b) / (a + b)).powi(2);
    PI * (a + b) * (1.0 + 3.0 * h / (10.0 + (4.0 - 3.0 * h).sqrt()))
}

fn assert_clean(what: &str, r: &(f64, f64, Vec<String>, Vec<String>)) {
    assert!(r.3.is_empty(), "{what}: {:?}", r.3);
    assert!(r.2.is_empty(), "{what}: {:?}", r.2);
}

#[test]
fn elliptical_wall_drafts_to_the_closed_form() {
    let (a, b, h) = (120.0, 90.0, 35.0);
    let straight = run(&[ellipse(a, b), extrude(h)]);
    assert_clean("straight", &straight);
    assert!((straight.0 - PI * a * b * h).abs() < 1e-6 * straight.0, "{}", straight.0);
    let p = ellipse_perimeter(a, b);
    let mut seen = vec![];
    for deg in [3.0, -3.0] {
        let r = run(&[ellipse(a, b), extrude(h), draft("F2.S.e1", deg)]);
        assert_clean(&format!("draft {deg}"), &r);
        let (inw, outw) = (steiner(PI * a * b, p, h, 3.0, false), steiner(PI * a * b, p, h, 3.0, true));
        let near = |x: f64| (r.0 - x).abs() < 1e-7 * x;
        assert!(near(inw) || near(outw), "draft {deg}: {} (inward {inw}, outward {outw})", r.0);
        seen.push(near(outw));
    }
    // the two signs give the two sides
    assert!(seen[0] != seen[1], "{seen:?}");
}

#[test]
fn closed_spline_wall_drafts_by_steiner() {
    // a convex closed spline: area and perimeter from the straight prism (side area = P h)
    let pts: Vec<[f64; 2]> = (0..9).map(|i| {
        let t = i as f64 * 2.0 * PI / 9.0;
        [60.0 * t.cos() + 4.0 * (2.0 * t).cos(), 40.0 * t.sin()]
    }).collect();
    let h = 20.0;
    let straight = run(&[closed_spline(&pts), extrude(h)]);
    assert_clean("straight", &straight);
    let a0 = straight.0 / h;
    let p = (straight.1 - 2.0 * a0) / h;
    let r = run(&[closed_spline(&pts), extrude(h), draft("F2.S.e1", 4.0)]);
    assert_clean("drafted", &r);
    let (inw, outw) = (steiner(a0, p, h, 4.0, false), steiner(a0, p, h, 4.0, true));
    assert!((r.0 - inw).abs() < 1e-6 * inw || (r.0 - outw).abs() < 1e-6 * outw, "{} (inward {inw}, outward {outw})", r.0);
}

#[test]
fn circle_section_agrees_with_the_cone() {
    // a near-circle ellipse against the cylinder-to-cone draft of the same circle
    let (r, h) = (50.0, 30.0);
    let circle = format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}],"constraints":[]}}"#
    );
    let cone = run(&[circle, extrude(h), draft("F2.S.e1", 5.0)]);
    assert_clean("cone", &cone);
    let el = run(&[ellipse(r, r * (1.0 - 1e-9)), extrude(h), draft("F2.S.e1", 5.0)]);
    assert_clean("ellipse", &el);
    assert!((el.0 - cone.0).abs() < 1e-6 * cone.0, "ellipse {} cone {}", el.0, cone.0);
}

#[test]
fn open_spline_side_drafts_like_the_plane_side() {
    // a 40 x 20 rectangle whose first side is a straight spline (collinear points) against the same rectangle of
    // lines: drafting that side alone gives the same solid
    let sk = |spline: bool| {
        let first = if spline {
            r#"{"type":"spline","id":"e1","pts":["a","m","b"],"closed":false}"#
        } else {
            r#"{"type":"line","id":"e1","p1":"a","p2":"b"}"#
        };
        format!(
            r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"constraints":[],
            "points":[{{"id":"a","x":0,"y":0}},{{"id":"m","x":17,"y":0}},{{"id":"b","x":40,"y":0}},{{"id":"c","x":40,"y":20}},{{"id":"d","x":0,"y":20}}],
            "entities":[{first},{{"type":"line","id":"e2","p1":"b","p2":"c"}},{{"type":"line","id":"e3","p1":"c","p2":"d"}},{{"type":"line","id":"e4","p1":"d","p2":"a"}}]}}"#
        )
    };
    for deg in [5.0, -5.0] {
        let plane = run(&[sk(false), extrude(10.0), draft("F2.S.e1", deg)]);
        assert_clean("plane side", &plane);
        let spl = run(&[sk(true), extrude(10.0), draft("F2.S.e1", deg)]);
        assert_clean("spline side", &spl);
        assert!((spl.0 - plane.0).abs() < 1e-7 * plane.0, "draft {deg}: spline {} plane {}", spl.0, plane.0);
    }
}

#[test]
fn cylinder_boss_on_a_tilted_wall_drafts_like_the_drafted_extrude() {
    // a round boss run from a plane outside the block into a wall the first draft tilted: its rim on that wall is a
    // closed curve that is not a circle. The draft feature about the boss's outer cap gives the solid a boss extruded
    // with the same draft gives
    let block = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"constraints":[],
        "points":[{"id":"a","x":-100,"y":-100},{"id":"b","x":100,"y":-100},{"id":"c","x":100,"y":100},{"id":"d","x":-100,"y":100}],
        "entities":[{"type":"line","id":"e1","p1":"a","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"c"},{"type":"line","id":"e3","p1":"c","p2":"d"},{"type":"line","id":"e4","p1":"d","p2":"a"}]},
        {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":100},
        {"type":"draft","id":"F3","neutral":{"kind":"std","id":"top"},"faces":["F2.S.e1"],"angle":2},
        {"type":"plane","id":"F4","mode":"offset","base":{"kind":"std","id":"front"},"offset":110},
        {"type":"sketch","id":"F5","plane":{"kind":"feature","id":"F4"},"points":[{"id":"c","x":0,"y":50}],"entities":[{"type":"circle","id":"e1","c":"c","r":30}],"constraints":[]}"#
        .to_string();
    let boss = |extra: &str| format!(r#"{{"type":"extrude","id":"F6","op":"add","sketch":"F5","end":"blind","depth":20,"flip":true{extra}}}"#);
    let tapered: Vec<f64> = [r#","draft":3"#, r#","draft":3,"draftOut":true"#]
        .iter()
        .map(|x| {
            let r = run(&[block.clone(), boss(x)]);
            assert_clean(x, &r);
            r.0
        })
        .collect();
    let mut seen = vec![];
    for deg in [3.0, -3.0] {
        let r = run(&[block.clone(), boss(""), format!(r#"{{"type":"draft","id":"F7","neutral":{{"kind":"face","id":"F6.C1"}},"faces":["F6.S.e1"],"angle":{deg}}}"#)]);
        assert_clean(&format!("draft {deg}"), &r);
        let k = tapered.iter().position(|&v| (r.0 - v).abs() < 1e-7 * v);
        assert!(k.is_some(), "draft {deg}: {} (drafted extrudes {tapered:?})", r.0);
        seen.push(k);
    }
    assert!(seen[0] != seen[1], "{seen:?}");
}

#[test]
fn elliptical_boss_on_a_tilted_wall_drafts_about_its_cap() {
    // an elliptical boss run from a plane outside the block into a wall the first draft tilted (its rim there is a
    // closed curve on the drafted wall), drafted about its outer cap: the boss changes by the drafted prism of its
    // section between the cap and each point of the rim, which brackets the change between the closed forms of the
    // shortest and the longest run from the cap to the wall
    let block = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"constraints":[],
        "points":[{"id":"a","x":-150,"y":-100},{"id":"b","x":150,"y":-100},{"id":"c","x":150,"y":100},{"id":"d","x":-150,"y":100}],
        "entities":[{"type":"line","id":"e1","p1":"a","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"c"},{"type":"line","id":"e3","p1":"c","p2":"d"},{"type":"line","id":"e4","p1":"d","p2":"a"}]},
        {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":200},
        {"type":"draft","id":"F3","neutral":{"kind":"std","id":"top"},"faces":["F2.S.e1"],"angle":2},
        {"type":"plane","id":"F4","mode":"offset","base":{"kind":"std","id":"front"},"offset":135},
        {"type":"sketch","id":"F5","plane":{"kind":"feature","id":"F4"},"points":[{"id":"c","x":0,"y":100},{"id":"p","x":0,"y":160}],"entities":[{"type":"ellipse","id":"e1","c":"c","p":"p","r":45}],"constraints":[]},
        {"type":"extrude","id":"F6","op":"add","sketch":"F5","end":"blind","depth":45,"flip":true}"#
        .to_string();
    let base = run(std::slice::from_ref(&block));
    assert_clean("boss", &base);
    let (a, b) = (60.0, 45.0);
    let p = ellipse_perimeter(a, b);
    for deg in [3.0, -3.0] {
        let r = run(&[block.clone(), format!(r#"{{"type":"draft","id":"F7","neutral":{{"kind":"face","id":"F6.C1"}},"faces":["F6.S.e1"],"angle":{deg}}}"#)]);
        assert_clean(&format!("draft {deg}"), &r);
        let dv = r.0 - base.0;
        // the run from the cap to the wall: 35 -+ y tan(2) for the rim's heights y = 40 to 160 above the hinge (the
        // long axis lies along the slope), bracketed by 35 -+ 160 tan(2)
        let (h0, h1) = (35.0 - 160.0 * 2f64.to_radians().tan() - 0.5, 35.0 + 160.0 * 2f64.to_radians().tan() + 0.5);
        let grow = |h: f64, out: bool| steiner(PI * a * b, p, h, 3.0, out) - PI * a * b * h;
        let (lo, hi) = if dv > 0.0 { (grow(h0, true), grow(h1, true)) } else { (grow(h1, false), grow(h0, false)) };
        assert!(dv >= lo && dv <= hi, "draft {deg}: change {dv} not in [{lo}, {hi}]");
    }
}

#[test]
fn a_boss_added_after_the_drafted_wall_adds_its_whole_volume() {
    // booleans after the draft see the ruled wall's face as it is (rays crossing it are counted inside its loop): a
    // block added away from the drafted boss adds exactly its own volume
    let base = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"constraints":[],
        "points":[{"id":"a","x":-150,"y":-100},{"id":"b","x":150,"y":-100},{"id":"c","x":150,"y":100},{"id":"d","x":-150,"y":100}],
        "entities":[{"type":"line","id":"e1","p1":"a","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"c"},{"type":"line","id":"e3","p1":"c","p2":"d"},{"type":"line","id":"e4","p1":"d","p2":"a"}]},
        {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":200},
        {"type":"plane","id":"F4","mode":"offset","base":{"kind":"std","id":"front"},"offset":135},
        {"type":"sketch","id":"F5","plane":{"kind":"feature","id":"F4"},"points":[{"id":"c","x":0,"y":100},{"id":"p","x":0,"y":160}],"entities":[{"type":"ellipse","id":"e1","c":"c","p":"p","r":45}],"constraints":[]},
        {"type":"extrude","id":"F6","op":"add","sketch":"F5","end":"blind","depth":45,"flip":true},
        {"type":"draft","id":"F7","neutral":{"kind":"face","id":"F6.C1"},"faces":["F6.S.e1"],"angle":3}"#
        .to_string();
    let block = r#"{"type":"plane","id":"F8","mode":"offset","base":{"kind":"std","id":"top"},"offset":200},
        {"type":"sketch","id":"F9","plane":{"kind":"feature","id":"F8"},"constraints":[],
        "points":[{"id":"a","x":-140,"y":-90},{"id":"b","x":-100,"y":-90},{"id":"c","x":-100,"y":-50},{"id":"d","x":-140,"y":-50}],
        "entities":[{"type":"line","id":"e1","p1":"a","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"c"},{"type":"line","id":"e3","p1":"c","p2":"d"},{"type":"line","id":"e4","p1":"d","p2":"a"}]},
        {"type":"extrude","id":"F10","op":"add","sketch":"F9","end":"blind","depth":20}"#;
    let before = run(std::slice::from_ref(&base));
    assert_clean("drafted", &before);
    let after = run(&[base, block.to_string()]);
    assert_clean("block added", &after);
    assert!((after.0 - before.0 - 32000.0).abs() < 1e-6 * after.0, "{} - {} = {}", after.0, before.0, after.0 - before.0);
}
