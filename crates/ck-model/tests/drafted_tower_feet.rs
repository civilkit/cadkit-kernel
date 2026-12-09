//! A bracket on a drafted wall, all its edges rounded in one fillet (NIST CTC 02's Fillet3 brackets, scaled down): the wall
//! 80 x 10 x 60 with its front face drafted 3 degrees about the bottom, the bracket 20 x 12 standing out of it from 20 up to the
//! wall's top. At the bracket's two feet on the wall (a convex edge and two concave ones) the convex rounds are cut by the
//! wall, and the concave chain along the wall (side, the elliptical arc round the convex round's foot, bottom, the other arc,
//! side) is built as one free-form chain: the drafted wall makes the arcs ellipses, and the staged build left planar tool
//! faces where the straight rounds met them.
//!
//! The chain's own volume and area are checked in the kernel against a swept estimate from its edges (`mixed.rs`); here the
//! part is valid, one solid, the fillet's faces are all rounds, the result is close to the same bracket on an upright wall,
//! and a disjoint pick in the same fillet adds exactly its own round (the bracket is built apart from the rest).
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

/// Regenerate `features`; the body and the errors.
fn run(features: &str) -> (ck_topo::body::Body, Vec<String>) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let errors = regen::regen(&part, &RegenOpts::default(), &mut ex).errors.iter().map(|e| e.error.describe()).collect();
    (ex.0.body.expect("a body"), errors)
}

fn rect(id: &str, plane: &str, x0: f64, y0: f64, x1: f64, y1: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{{"id":"p1","x":{x0},"y":{y0}}},{{"id":"p2","x":{x1},"y":{y0}}},{{"id":"p3","x":{x1},"y":{y1}}},{{"id":"p4","x":{x0},"y":{y1}}}],
"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#
    )
}

const R: f64 = 2.0;

/// The wall (its front face F2.S.e1 drafted `angle` degrees, none for 0), the bracket F6 (front F6.S.e1, sides F6.S.e2/e4,
/// bottom F6.C0) and, when `fillet`, the fillet F7 of the bracket's eight edges plus `extra` picks.
fn part(angle: f64, fillet: bool, extra: &[&str]) -> String {
    let mut f = vec![
        rect("F1", r#"{"kind":"std","id":"top"}"#, 0.0, 0.0, 80.0, 10.0),
        r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":60}"#.to_string(),
    ];
    if angle != 0.0 {
        f.push(format!(r#"{{"type":"draft","id":"F3","neutral":{{"kind":"std","id":"top"}},"faces":["F2.S.e1"],"angle":{angle}}}"#));
    }
    f.push(r#"{"type":"plane","id":"F4","mode":"offset","base":{"kind":"std","id":"top"},"offset":20}"#.to_string());
    // (the bracket reaches 5 into the 10 thick wall: inside it whichever way the wall leans)
    f.push(rect("F5", r#"{"kind":"feature","id":"F4"}"#, 30.0, -12.0, 50.0, 5.0));
    f.push(r#"{"type":"extrude","id":"F6","op":"add","sketch":"F5","end":"blind","depth":40}"#.to_string());
    if fillet {
        let pick = |a: &str, b: &str, at: [f64; 3]| format!(r#"{{"faces":["{a}","{b}"],"at":[{},{},{}]}}"#, at[0], at[1], at[2]);
        let mut picks = vec![
            // convex: the two front corners, the front of the bottom, the bottom's sides (the edges at the feet)
            pick("F6.S.e1", "F6.S.e4", [30.0, 40.0, 12.0]),
            pick("F6.S.e1", "F6.S.e2", [50.0, 40.0, 12.0]),
            pick("F6.C0", "F6.S.e1", [40.0, 20.0, 12.0]),
            pick("F6.C0", "F6.S.e2", [50.0, 20.0, 6.0]),
            pick("F6.C0", "F6.S.e4", [30.0, 20.0, 6.0]),
            // concave, on the wall
            pick("F2.S.e1", "F6.S.e4", [30.0, 40.0, 0.0]),
            pick("F2.S.e1", "F6.S.e2", [50.0, 40.0, 0.0]),
            pick("F2.S.e1", "F6.C0", [40.0, 20.0, 0.0]),
        ];
        picks.extend(extra.iter().map(|s| s.to_string()));
        f.push(format!(r#"{{"type":"fillet","id":"F7","radius":{R},"edges":[{}]}}"#, picks.join(",")));
    }
    f.join(",")
}

fn volume(b: &ck_topo::body::Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

/// The faces of the fillet F7 that are neither its rounds (`F7.B<k>`) nor the corner patches where three convex rounds meet
/// at the bracket's front bottom corners (`V<k>` of the first stage: `F7_a.V<k>`, or `F7_p0_a.V<k>` built apart): a tool's
/// planar face left in the result would be one.
fn not_rounds(b: &ck_topo::body::Body) -> Vec<String> {
    b.face_ids()
        .map(|f| b.face_id_str(f))
        .filter(|n| n.starts_with("F7") && !n.starts_with("F7.B") && !(n.starts_with("F7_") && n.split('.').nth(1).is_some_and(|r| r.starts_with('V'))))
        .collect()
}

/// The area of the fillet's rounds.
fn round_area(b: &ck_topo::body::Body) -> f64 {
    let fs: Vec<_> = b.face_ids().filter(|&f| b.face_id_str(f).starts_with("F7.B")).collect();
    ck_topo::mass::faces_moments(b, &fs, ck_geom::Vec3::ZERO).area
}

#[test]
fn bracket_on_a_drafted_wall_rounded_whole() {
    let (b0, e0) = run(&part(3.0, false, &[]));
    assert!(e0.is_empty(), "{e0:?}");
    let (b, errors) = run(&part(3.0, true, &[]));
    assert!(errors.is_empty(), "{errors:?}");
    let issues = ck_check::validate(&b, 1e-6);
    assert!(issues.is_empty(), "{issues:?}");
    assert_eq!(b.num_lumps(), 1);
    assert!(not_rounds(&b).is_empty(), "tool faces left: {:?}", not_rounds(&b));
    // the same bracket on an upright wall (the square tower path, its arcs circles)
    let (u0, _) = run(&part(0.0, false, &[]));
    let (u, ue) = run(&part(0.0, true, &[]));
    assert!(ue.is_empty(), "{ue:?}");
    let (dv, du) = (volume(&b) - volume(&b0), volume(&u) - volume(&u0));
    let (ab, au) = (round_area(&b), round_area(&u));
    eprintln!("drafted 3 deg: fillet changes the volume by {dv:.4} (round area {ab:.4}); upright: {du:.4} (round area {au:.4}); faces {} / {}", b.num_faces(), u.num_faces());
    // (3 degrees of draft move the rounds' feet by about r sin 3 = 0.1 mm and turn the wall's sections by 3 degrees: the
    // removed and added volumes, about 100 mm3 each, and the round area change by a few percent. Measured 8 Dec: drafted
    // -17.5908 mm3 and 664.4871 mm2, upright -18.1923 and 655.2306; the wall chain alone added 88.0128 mm3 against the
    // kernel's swept estimate 88.0640)
    assert!((dv - du).abs() <= 1.5, "drafted {dv:.4} vs upright {du:.4}");
    assert!((ab - au).abs() <= 0.03 * au, "round area: drafted {ab:.4} vs upright {au:.4}");
}

#[test]
fn bracket_built_apart_from_a_disjoint_pick() {
    // the wall's top back edge (80 long, square, far from the bracket) in the same fillet: the bracket is built on its own,
    // then that edge, whose round removes exactly r^2 (1 - pi/4) times its length
    let extra = r#"{"faces":["F2.C1","F2.S.e3"],"at":[40,60,-10]}"#;
    let (b, errors) = run(&part(3.0, true, &[]));
    assert!(errors.is_empty(), "{errors:?}");
    let (b2, errors2) = run(&part(3.0, true, &[extra]));
    assert!(errors2.is_empty(), "{errors2:?}");
    let issues = ck_check::validate(&b2, 1e-6);
    assert!(issues.is_empty(), "{issues:?}");
    assert!(not_rounds(&b2).is_empty(), "tool faces left: {:?}", not_rounds(&b2));
    let want = R * R * (1.0 - std::f64::consts::FRAC_PI_4) * 80.0;
    let got = volume(&b) - volume(&b2);
    eprintln!("disjoint edge removes {got:.6} (want {want:.6})");
    assert!((got - want).abs() <= 1e-6 * volume(&b), "the disjoint round removes {got:.6}, want {want:.6}");
}
