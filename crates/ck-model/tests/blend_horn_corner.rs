//! Every edge of an L prism rounded but its upright concave one: at each end of that edge the ball swings round its line, so
//! the two rounds are joined by a quarter horn torus, not mitred. The solid is the prism shrunk by `r` and grown again.
//! The L is 12 x 4 and 4 x 10, 6 high, `r` = 3/2.
use ck_geom::surface::Surface;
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

const PRISM: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p0","x":0,"y":0},{"id":"p1","x":12,"y":0},{"id":"p2","x":12,"y":4},{"id":"p3","x":4,"y":4},{"id":"p4","x":4,"y":10},{"id":"p5","x":0,"y":10}],
"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p4"},{"type":"line","id":"e5","p1":"p4","p2":"p5"},{"type":"line","id":"e6","p1":"p5","p2":"p0"}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":6}"#;

fn pick(a: &str, b: &str, at: [f64; 3]) -> String {
    format!(r#"{{"faces":["{a}","{b}"],"at":[{},{},{}]}}"#, at[0], at[1], at[2])
}

/// The prism with `edges` rounded at 3/2: a valid body, its volume, area, torus count and face names.
fn rounded(edges: &[String]) -> (f64, f64, usize, Vec<String>) {
    rounded_on(PRISM, 1.5, edges)
}

fn rounded_on(prism: &str, radius: f64, edges: &[String]) -> (f64, f64, usize, Vec<String>) {
    let part = Part::parse(&format!(
        r#"{{"format":"ck-part","version":1,"features":[{prism},{{"type":"fillet","id":"F3","radius":{radius},"edges":[{}]}}]}}"#,
        edges.join(",")
    ))
    .unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs: Vec<&str> = res.errors.iter().map(|e| e.error.code.as_str()).collect();
    assert!(errs.is_empty(), "{errs:?}");
    let body = ex.0.body.as_ref().expect("a body");
    let issues = ck_topo::check::check(body, 1e-6);
    assert!(issues.is_empty(), "{issues:?}");
    let mass = ck_topo::mass::mass_props(body);
    let tori = body.face_ids().filter(|&f| matches!(body.face(f).surface, Surface::Torus { .. })).count();
    (mass.volume, mass.area, tori, body.face_ids().map(|f| body.face_id_str(f)).collect())
}

#[test]
fn an_l_prism_rounded_but_for_its_concave_edge_has_horn_tori_at_that_edges_ends() {
    let mut edges = vec![];
    let pts = [(0.0, 0.0), (12.0, 0.0), (12.0, 4.0), (4.0, 4.0), (4.0, 10.0), (0.0, 10.0)];
    for i in 0..6 {
        let ((ax, ay), (bx, by)) = (pts[i], pts[(i + 1) % 6]);
        for (cap, z) in [("F2.C0", 0.0), ("F2.C1", 6.0)] {
            edges.push(pick(&format!("F2.S.e{}", i + 1), cap, [(ax + bx) / 2.0, (ay + by) / 2.0, z]));
        }
        // the upright edge at p(i), between sides e(i) and e(i + 1); p3 is the concave one
        if i != 3 {
            edges.push(pick(&format!("F2.S.e{}", (i + 5) % 6 + 1), &format!("F2.S.e{}", i + 1), [ax, ay, 3.0]));
        }
    }
    let (v, a_got, tori, names) = rounded(&edges);
    // the plan shrunk by r: the hexagon (area 15, perimeter 32) with its inside corner rounded to r
    let (r, pi) = (1.5f64, std::f64::consts::PI);
    let a = 15.0 + r * r * (1.0 - pi / 4.0);
    let p = 32.0 - 2.0 * r + pi * r / 2.0;
    let h = 6.0 - 2.0 * r;
    let want_v = h * (a + p * r + pi * r * r) + 2.0 * (a * r + pi * p * r * r / 4.0 + 2.0 * pi * r * r * r / 3.0);
    let want_a = h * (p + 2.0 * pi * r) + 2.0 * (a + pi * p * r / 2.0 + 2.0 * pi * r * r);
    assert!((v - want_v).abs() < 1e-8 * want_v, "volume {v} vs {want_v}");
    assert!((a_got - want_a).abs() < 1e-8 * want_a, "area {a_got} vs {want_a}");
    assert_eq!(tori, 2);
    // the bottom joint connects the picks 6 and 9, the top one 7 and 10
    for n in ["F3.H6_9", "F3.H7_10"] {
        assert_eq!(names.iter().filter(|x| *x == n).count(), 1, "{n}: {names:?}");
    }
}

#[test]
fn the_two_top_edges_of_the_inside_corner_alone_join_in_a_horn_torus() {
    let edges = [pick("F2.S.e3", "F2.C1", [8.0, 4.0, 6.0]), pick("F2.S.e4", "F2.C1", [4.0, 7.0, 6.0])];
    let (v, _, tori, names) = rounded(&edges);
    // the prism (432) less the corner section along both edges (8 and 6 long) and what lies inside the horn torus
    let (r, pi) = (1.5f64, std::f64::consts::PI);
    let want = 432.0 - (1.0 - pi / 4.0) * r * r * 14.0 - pi / 4.0 * (5.0 / 3.0 - pi / 2.0) * r * r * r;
    assert!((v - want).abs() < 1e-8 * want, "volume {v} vs {want}");
    assert_eq!(tori, 1);
    assert!(names.iter().any(|n| n == "F3.H0_1"), "{names:?}");
}

#[test]
fn a_small_radius_on_a_large_part_still_rolls_round_the_corner() {
    // the same L a hundred times larger in plan, 600 high (432e6 mm3), r = 1/2: the joint adds 2.6e-3 mm3 over the mitre
    let prism = PRISM
        .replace(r#""x":12"#, r#""x":1200"#)
        .replace(r#""x":4"#, r#""x":400"#)
        .replace(r#""y":4"#, r#""y":400"#)
        .replace(r#""y":10"#, r#""y":1000"#)
        .replace(r#""depth":6"#, r#""depth":600"#);
    let edges = [pick("F2.S.e3", "F2.C1", [800.0, 400.0, 600.0]), pick("F2.S.e4", "F2.C1", [400.0, 700.0, 600.0])];
    let (v, _, tori, names) = rounded_on(&prism, 0.5, &edges);
    let (r, pi) = (0.5f64, std::f64::consts::PI);
    let want = 432.0e6 - (1.0 - pi / 4.0) * r * r * 1400.0 - pi / 4.0 * (5.0 / 3.0 - pi / 2.0) * r * r * r;
    assert!((v - want).abs() < 5e-4, "volume {v} vs {want}");
    assert_eq!(tori, 1);
    assert!(names.iter().any(|n| n == "F3.H0_1"), "{names:?}");
}

#[test]
fn an_edge_in_line_with_a_horn_edge_across_a_slot_keeps_its_own_ends() {
    // the L with a slot 2 wide and 2 deep cut into the long arm: the top edge beyond the slot lies on the horn edge's line
    let pts = [(0, 0), (20, 0), (20, 4), (16, 4), (16, 2), (14, 2), (14, 4), (4, 4), (4, 10), (0, 10)];
    let points: Vec<String> = pts.iter().enumerate().map(|(i, p)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, p.0, p.1)).collect();
    let lines: Vec<String> = (0..pts.len()).map(|i| format!(r#"{{"type":"line","id":"e{}","p1":"p{i}","p2":"p{}"}}"#, i + 1, (i + 1) % pts.len())).collect();
    let prism = format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{}],"constraints":[]}},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":6}}"#,
        points.join(","),
        lines.join(",")
    );
    let edges = [
        pick("F2.S.e7", "F2.C1", [9.0, 4.0, 6.0]),
        pick("F2.S.e8", "F2.C1", [4.0, 7.0, 6.0]),
        pick("F2.S.e3", "F2.C1", [18.0, 4.0, 6.0]),
    ];
    let (v, _, tori, _) = rounded_on(&prism, 1.5, &edges);
    // 600 less the corner section along 10, 6 and 4, and what lies inside the one horn torus
    let (r, pi) = (1.5f64, std::f64::consts::PI);
    let want = 600.0 - (1.0 - pi / 4.0) * r * r * 20.0 - pi / 4.0 * (5.0 / 3.0 - pi / 2.0) * r * r * r;
    assert!((v - want).abs() < 1e-8 * want, "volume {v} vs {want}");
    assert_eq!(tori, 1);
}

thread_local! {
    /// Clock readings left before [`jumping_clock`] is past every limit.
    static READINGS: std::cell::Cell<u64> = const { std::cell::Cell::new(u64::MAX) };
}

fn jumping_clock() -> f64 {
    READINGS.with(|r| {
        r.set(r.get().saturating_sub(1));
        if r.get() == 0 {
            r.set(1);
            1e9
        } else {
            0.0
        }
    })
}

/// A feature limit that passes at any point of a horn-jointed fillet stops the feature: it never succeeds with the mitred
/// corner, which the regen cache would keep.
#[test]
fn a_time_limit_during_the_joint_is_an_error_not_a_mitred_corner() {
    let edges = [pick("F2.S.e3", "F2.C1", [8.0, 4.0, 6.0]), pick("F2.S.e4", "F2.C1", [4.0, 7.0, 6.0])];
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{PRISM},{{"type":"fillet","id":"F3","radius":1.5,"edges":[{}]}}]}}"#, edges.join(","))).unwrap();
    ck_core::budget::set_clock(jumping_clock);
    let run = |readings: u64| {
        READINGS.with(|r| r.set(readings));
        let mut ex = Exec(Brep::new());
        let res = regen::regen(&part, &RegenOpts { feature_time_ms: Some(1e6), regen_time_ms: Some(0.0), ..RegenOpts::default() }, &mut ex);
        let left = READINGS.with(|r| r.get());
        let codes: Vec<String> = res.errors.iter().map(|e| e.error.code.clone()).collect();
        (codes, ex.0.body.map(|b| ck_topo::mass::mass_props(&b).volume), left)
    };
    let (codes, full, left) = run(u64::MAX);
    assert!(codes.is_empty(), "{codes:?}");
    let (full, total) = (full.unwrap(), u64::MAX - left);
    let mut stopped = 0;
    // every reading near the end, where the second build runs, and a sample of the earlier ones
    for k in (1..=total).filter(|k| *k + 400 > total || k % 7 == 0) {
        let (codes, v, _) = run(k);
        if codes.is_empty() {
            assert!((v.unwrap() - full).abs() < 1e-9 * full, "limit passed at reading {k} of {total}: volume {v:?} vs {full}");
        } else {
            assert_eq!(codes, ["featureBudgetExceeded"], "reading {k} of {total}");
            stopped += 1;
        }
    }
    assert!(stopped > 0, "no run was stopped ({total} readings)");
}
