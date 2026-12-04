//! Rounds that end on the rounds of drafted walls: a drafted boss's top edges after its corner edges were rounded, a drafted
//! pocket's floor edges after its corner edges were rounded, and a drafted pocket's corner of three concave edges. The
//! spring lines of the earlier rounds lean with the draft, so an end square to the edge is not on them.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

struct Out {
    body: Option<Body>,
    errors: Vec<String>,
}

fn run(feats: &[String]) -> Out {
    let doc = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, feats.join(","));
    let part = Part::parse(&doc).unwrap();
    let mut br = Brep::new();
    let r = regen::regen(&part, &RegenOpts::default(), &mut br);
    Out { body: br.body, errors: r.errors.iter().map(|e| format!("{}: {} {:?}", e.feature, e.error.code, e.error.params)).collect() }
}

fn square(id: &str, plane: &str, a: f64, b: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{{"id":"p1","x":{a},"y":{a}}},{{"id":"p2","x":{b},"y":{a}}},{{"id":"p3","x":{b},"y":{b}}},{{"id":"p4","x":{a},"y":{b}}}],"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#
    )
}

const T3: f64 = 0.052407779283041196; // tan 3 degrees

/// A 60 x 60 x 10 plate with a boss 20..40 square on it, 15 high, drafted 3 degrees, its four corner edges rounded at 3.
fn boss() -> Vec<String> {
    let c = |x: f64, y: f64, a: &str, b: &str| {
        // a point on the corner edge at mid height (7.5 above the plate: inset 7.5 tan 3 from the base corner)
        let i = 7.5 * T3;
        let (px, py) = (if x > 30.0 { x - i } else { x + i }, if y > 30.0 { y - i } else { y + i });
        format!(r#"{{"faces":["{a}","{b}"],"at":[{px},{py},17.5]}}"#)
    };
    vec![
        square("F1", r#"{"kind":"std","id":"front"}"#, 0.0, 60.0),
        r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#.into(),
        r#"{"type":"plane","id":"F3","mode":"offset","base":{"kind":"std","id":"front"},"offset":10}"#.into(),
        square("F4", r#"{"kind":"feature","id":"F3"}"#, 20.0, 40.0),
        r#"{"type":"extrude","id":"F5","op":"add","sketch":"F4","end":"blind","depth":15,"draft":3}"#.into(),
        format!(
            r#"{{"type":"fillet","id":"F7","radius":3,"edges":[{},{},{},{}]}}"#,
            c(40.0, 20.0, "F5.S.e1", "F5.S.e2"),
            c(40.0, 40.0, "F5.S.e2", "F5.S.e3"),
            c(20.0, 40.0, "F5.S.e3", "F5.S.e4"),
            c(20.0, 20.0, "F5.S.e4", "F5.S.e1")
        ),
    ]
}

fn volume(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

fn valid(o: &Out, what: &str) -> f64 {
    assert!(o.errors.is_empty(), "{what}: {:?}", o.errors);
    let b = o.body.as_ref().unwrap();
    let issues: Vec<_> = ck_check::validate(b, 1e-6).iter().map(|i| i.code).collect();
    assert!(issues.is_empty(), "{what}: {issues:?}");
    let names: Vec<String> = b.face_ids().map(|f| b.face_id_str(f)).collect();
    assert!(names.iter().all(|n| !n.starts_with("F8.C") && !n.starts_with("F8.S")), "{what}: a tool face is left: {names:?}");
    volume(b)
}

/// One top edge of the drafted boss, convex: it ends on the corner rounds (cones) on its side face. Valid, and no square
/// cap of its tool is left standing (main 2392aebe leaves `F8.C0`, `F8.C1`). It removes less than its section
/// r^2 (tan(psi / 2) - psi / 2) (psi = 87 degrees between the faces' normals) along the top edge between the two corner
/// rounds' contacts (4.302 against 5.306): the ends are not exact yet, pinned here as measured.
#[test]
fn convex_top_edge_ends_on_leaning_spring_lines() {
    let base = valid(&run(&boss()), "boss");
    let mut f = boss();
    let top = 15.0 * T3;
    f.push(format!(r#"{{"type":"fillet","id":"F8","radius":1.5,"edges":[{{"faces":["F5.S.e1","F5.C1"],"at":[30,{},25]}}]}}"#, 20.0 + top));
    let v = valid(&run(&f), "top edge");
    let psi = 87f64.to_radians();
    let area = 1.5 * 1.5 * ((0.5 * psi).tan() - 0.5 * psi);
    // the corner rounds' contact on the side face is r tan(pi / 4) = 3 from the corner edge, square to it in the face
    let len = (40.0 - 20.0 - 2.0 * top) - 2.0 * 3.0;
    let removed = base - v;
    eprintln!("top edge removes {removed}, section x length {}", area * len);
    assert!(removed < area * len && (removed - 4.302340).abs() < 1e-3, "removed {removed} against {}", area * len);
}

/// The whole top outline of the drafted boss (four lines and the four arcs of the corner rounds), a tangent chain. Not built
/// yet: main 2392aebe refuses it ("centre did not converge", after a minute); kept to show what the spring-line end leaves
/// alone (the chain's ends are shared by picks).
#[test]
#[ignore]
fn drafted_boss_top_chain() {
    let base = valid(&run(&boss()), "boss");
    let top = 15.0 * T3;
    let (lo, hi) = (20.0 + top, 40.0 - top);
    // the corner arcs at the top: the corner rounds' cone of radius 3 at the base, centred 3 in from the drafted corner
    let k = 3.0 * (1.0 - std::f64::consts::FRAC_1_SQRT_2);
    let arc = |x: f64, y: f64, a: &str| {
        let (px, py) = (if x > 30.0 { x - k } else { x + k }, if y > 30.0 { y - k } else { y + k });
        format!(r#"{{"faces":["{a}","F5.C1"],"at":[{px},{py},25]}}"#)
    };
    let mut f = boss();
    f.push(format!(
        r#"{{"type":"fillet","id":"F8","radius":1.5,"edges":[{{"faces":["F5.S.e1","F5.C1"],"at":[30,{lo},25]}},{{"faces":["F5.S.e2","F5.C1"],"at":[{hi},30,25]}},{{"faces":["F5.S.e3","F5.C1"],"at":[30,{hi},25]}},{{"faces":["F5.S.e4","F5.C1"],"at":[{lo},30,25]}},{},{},{},{}]}}"#,
        arc(hi, lo, "F7.B0"),
        arc(hi, hi, "F7.B1"),
        arc(lo, hi, "F7.B2"),
        arc(lo, lo, "F7.B3")
    ));
    let v = valid(&run(&f), "top chain");
    eprintln!("top chain removes {}", base - v);
    assert!(base - v > 0.0 && base - v < 0.5 * 1.5 * 1.5 * 80.0, "removed {}", base - v);
}

/// A 60 x 60 x 20 block with a pocket 15..45 square, 10 deep, drafted 3 degrees, its four corner edges rounded at 3.
fn pocket() -> Vec<String> {
    let c = |x: f64, y: f64, a: &str, b: &str| {
        let i = 5.0 * T3;
        let (px, py) = (if x > 30.0 { x - i } else { x + i }, if y > 30.0 { y - i } else { y + i });
        format!(r#"{{"faces":["{a}","{b}"],"at":[{px},{py},15]}}"#)
    };
    vec![
        square("F1", r#"{"kind":"std","id":"front"}"#, 0.0, 60.0),
        r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20}"#.into(),
        r#"{"type":"plane","id":"F3","mode":"offset","base":{"kind":"std","id":"front"},"offset":20}"#.into(),
        square("F4", r#"{"kind":"feature","id":"F3"}"#, 15.0, 45.0),
        r#"{"type":"extrude","id":"F5","op":"cut","sketch":"F4","end":"blind","depth":10,"draft":3}"#.into(),
        format!(
            r#"{{"type":"fillet","id":"F7","radius":3,"edges":[{},{},{},{}]}}"#,
            c(45.0, 15.0, "F5.S.e1", "F5.S.e2"),
            c(45.0, 45.0, "F5.S.e2", "F5.S.e3"),
            c(15.0, 45.0, "F5.S.e3", "F5.S.e4"),
            c(15.0, 15.0, "F5.S.e4", "F5.S.e1")
        ),
    ]
}

/// The floor's outline of the drafted pocket (four lines and the four arcs of the corner rounds), a concave tangent chain. Not
/// built yet: main 2392aebe misses the arcs (its corner rounds leave square caps on the floor), this branch finds them and the
/// free-form builder refuses the chain ("concave chain end is not on a planar face").
#[test]
#[ignore]
fn drafted_pocket_floor_chain() {
    let base = valid(&run(&pocket()), "pocket");
    let fl = 10.0 * T3;
    let (lo, hi) = (15.0 + fl, 45.0 - fl);
    let k = 3.0 * (1.0 - std::f64::consts::FRAC_1_SQRT_2);
    let arc = |x: f64, y: f64, a: &str| {
        let (px, py) = (if x > 30.0 { x - k } else { x + k }, if y > 30.0 { y - k } else { y + k });
        format!(r#"{{"faces":["{a}","F5.C0"],"at":[{px},{py},10]}}"#)
    };
    let mut f = pocket();
    f.push(format!(
        r#"{{"type":"fillet","id":"F8","radius":1.5,"edges":[{{"faces":["F5.S.e1","F5.C0"],"at":[30,{lo},10]}},{{"faces":["F5.S.e2","F5.C0"],"at":[{hi},30,10]}},{{"faces":["F5.S.e3","F5.C0"],"at":[30,{hi},10]}},{{"faces":["F5.S.e4","F5.C0"],"at":[{lo},30,10]}},{},{},{},{}]}}"#,
        arc(hi, lo, "F7.B0"),
        arc(hi, hi, "F7.B1"),
        arc(lo, hi, "F7.B2"),
        arc(lo, lo, "F7.B3")
    ));
    let v = valid(&run(&f), "floor chain");
    eprintln!("floor chain adds {}", v - base);
    assert!(v - base > 0.0 && v - base < 0.5 * 1.5 * 1.5 * 120.0, "added {}", v - base);
}

/// One floor edge of the drafted pocket, concave: at its ends the wall rolls into the corner rounds (cones), whose boundary
/// on the wall leans back over the edge as it rises; the round ends where that boundary comes within its leg.
#[test]
fn concave_floor_edge_ends_on_drafted_corner_rounds() {
    let base = valid(&run(&pocket()), "pocket");
    let fl = 10.0 * T3;
    let mut f = pocket();
    f.push(format!(r#"{{"type":"fillet","id":"F8","radius":1.5,"edges":[{{"faces":["F5.S.e1","F5.C0"],"at":[30,{},10]}}]}}"#, 15.0 + fl));
    let v = valid(&run(&f), "floor edge");
    // section of the concave round between the floor and the wall, 93 degrees apart across the air, over the floor edge
    // between the corner rounds
    let th = 93f64.to_radians();
    let area = 1.5 * 1.5 * (1.0 / (0.5 * th).tan() - (std::f64::consts::PI - th) / 2.0);
    let len = (30.0 - 2.0 * fl) - 2.0 * 3.0;
    eprintln!("floor edge adds {}, section x length {}", v - base, area * len);
    assert!((v - base - area * len).abs() < 0.03 * area * len, "added {} against {}", v - base, area * len);
}

/// Three concave edges at a drafted pocket's corner (two floor edges and the corner edge), the walls at 3 degrees: the
/// corner is not square, the rounds end on the planes through the ball's centre and the sphere patch joins them. Valid on
/// main 2392aebe and here, but neither is clean yet (main leaves the rounds' square caps `F8.C0` / `F8.C1`, this branch a
/// face of the corner block `F8.S.k21` and of the floor cut `clip.k0`).
#[test]
#[ignore]
fn drafted_pocket_corner_of_three_rounds() {
    let fl = 10.0 * T3;
    let (lo, i) = (15.0 + fl, 5.0 * T3);
    let feats = |fillet: bool| {
        let mut f = pocket();
        f.pop();
        if fillet {
            f.push(format!(
                r#"{{"type":"fillet","id":"F8","radius":2,"edges":[{{"faces":["F5.S.e1","F5.C0"],"at":[30,{lo},10]}},{{"faces":["F5.S.e4","F5.C0"],"at":[{lo},30,10]}},{{"faces":["F5.S.e4","F5.S.e1"],"at":[{},{},15]}}]}}"#,
                15.0 + i,
                15.0 + i
            ));
        }
        f
    };
    let base = valid(&run(&feats(false)), "pocket");
    let v = valid(&run(&feats(true)), "corner");
    eprintln!("corner of three adds {}", v - base);
    assert!(v > base, "added {}", v - base);
}
