//! Motion studies: driving mates through poses (`motion::solve_poses`), exact numbers.

use ck_model::features::mate::Xf;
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
fn mate(id: &str, kind: &str, a: &str, b: &str, extra: &str) -> String {
    format!(r#"{{"type":"mate","id":"{id}","kind":"{kind}","a":"{a}","b":"{b}"{extra}}}"#)
}


use ck_core::linalg::Vec3;
use ck_model::features::mate_kinds::{geo, G};
use ck_model::features::motion;

struct Run {
    body: ck_topo::body::Body,
    asm: ck_model::features::mate::Assembly,
}

fn run(features: &[String]) -> Run {
    let text = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::parse(&text).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(r.errors.is_empty(), "{:?}", r.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    Run { body: ex.brep.body.clone().unwrap(), asm: ex.brep.asm.clone() }
}

fn near(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}
fn pose(d: &[(&str, f64)]) -> Vec<(String, f64)> {
    d.iter().map(|(k, v)| (k.to_string(), *v)).collect()
}
/// Rotation of a placement about +y, degrees in (-180, 180].
fn ang_y(p: &Xf) -> f64 {
    p.r[2].atan2(p.r[0]).to_degrees()
}
fn two_cyls() -> Vec<String> {
    let cyl = cylp(5.0, 20.0);
    vec![ins("F1", &cyl, r#","fixed":true"#), ins("F2", &cyl, r#","dx":100,"dy":7,"dz":3"#)]
}
fn hinge_doc() -> Vec<String> {
    let mut f = two_cyls();
    f.push(mate("F3", "hinge", "F2.S.e1@F2.1", "F2.S.e1@F1.1", r#","a2":"F2.C0@F2.1","b2":"F2.C1@F1.1""#));
    f
}
fn place_of<'a>(p: &'a motion::Pose, id: &str) -> &'a Xf {
    &p.places.iter().find(|(c, _)| c == id).unwrap().1
}

#[test]
fn hinge_driver_turns_the_door_exactly() {
    let r = run(&hinge_doc());
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F3", 0.0)]), pose(&[("F3", 30.0)]), pose(&[("F3", 110.0)]), pose(&[("F3", -45.0)])]).unwrap();
    for p in &ps {
        assert!(p.error.is_none(), "{:?}", p.error);
    }
    let want = [0.0, 30.0, 110.0, -45.0];
    for (p, w) in ps.iter().zip(want) {
        let pl = place_of(p, "F2");
        assert!(near(ang_y(pl), w, 1e-6), "angle {} want {w}", ang_y(pl));
        // the hinge stays on its axis: the cap stop (y = 20) and the axis position hold
        assert!(near(pl.t[1], 20.0, 1e-6), "{:?}", pl.t);
    }
    // the fixed component never moves
    assert!(ps.iter().all(|p| near(place_of(p, "F1").t[0], 0.0, 1e-12)));
}

#[test]
fn hinge_driver_is_continuous_past_180() {
    let r = run(&hinge_doc());
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F3", 170.0)]), pose(&[("F3", 200.0)]), pose(&[("F3", 360.0)])]).unwrap();
    assert!(ps.iter().all(|p| p.error.is_none()));
    assert!(near(ang_y(place_of(&ps[1], "F2")), -160.0, 1e-6));
    assert!(near(ang_y(place_of(&ps[2], "F2")), 0.0, 1e-6));
}

#[test]
fn unlisted_drivers_keep_their_value_and_nothing_is_written() {
    let r = run(&hinge_doc());
    let before = r.asm.components[1].place;
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F3", 80.0)]), pose(&[])]).unwrap();
    assert!(near(ang_y(place_of(&ps[0], "F2")), 80.0, 1e-6));
    assert!(near(ang_y(place_of(&ps[1], "F2")), 80.0, 1e-6), "a driver the pose does not list stays where it was");
    // a fresh request starts from the assembled pose
    let fresh = motion::solve_poses(&r.body, &r.asm, &[pose(&[])]).unwrap();
    assert!(near(ang_y(place_of(&fresh[0], "F2")), 0.0, 1e-6));
    // the inputs are untouched (display only)
    assert_eq!(before.t, r.asm.components[1].place.t);
    assert_eq!(before.r, r.asm.components[1].place.r);
}

#[test]
fn same_input_same_poses() {
    let r = run(&hinge_doc());
    let poses: Vec<_> = (0..12).map(|i| pose(&[("F3", 17.0 * i as f64)])).collect();
    let a = motion::solve_poses(&r.body, &r.asm, &poses).unwrap();
    let b = motion::solve_poses(&r.body, &r.asm, &poses).unwrap();
    for (x, y) in a.iter().zip(&b) {
        for ((_, p), (_, q)) in x.places.iter().zip(&y.places) {
            assert_eq!(p.t, q.t);
            assert_eq!(p.r, q.r);
        }
    }
}

fn slot_doc() -> Vec<String> {
    let b = boxp(40.0, 20.0, 10.0);
    let cyl = cylp(2.0, 10.0);
    vec![
        ins("F1", &b, r#","fixed":true"#),
        ins("F2", &cyl, r#","dx":5,"dy":3,"dz":4"#),
        mate("F3", "slot", "F2.S.e1@F2.1", "F2.S.e4@F1.1", r#","b2":"F2.S.e2@F1.1""#),
    ]
}
fn origin(r: &Run, id: &str) -> Vec3 {
    match geo(&r.body, id).unwrap() {
        G::Plane { o, .. } | G::Cyl { o, .. } => o,
        _ => panic!(),
    }
}

#[test]
fn slot_driver_slides_the_pin_along_the_slot() {
    let r = run(&slot_doc());
    let p0 = r.asm.components[1].place;
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F3", 0.0)]), pose(&[("F3", 7.5)]), pose(&[("F3", -3.0)])]).unwrap();
    assert!(ps.iter().all(|p| p.error.is_none()), "{:?}", ps.iter().map(|p| p.error.clone()).collect::<Vec<_>>());
    let dist = |p: &motion::Pose| {
        let q = place_of(p, "F2");
        Vec3::new(q.t[0] - p0.t[0], q.t[1] - p0.t[1], q.t[2] - p0.t[2])
    };
    // the pin stays between the walls (x) and at its height (y); it moves only along the slot (z)
    let d = dist(&ps[1]);
    assert!(near(d.x, 0.0, 1e-6) && near(d.y, 0.0, 1e-6) && near(d.z.abs(), 7.5, 1e-6), "{d:?}");
    let d2 = dist(&ps[2]);
    assert!(near(d2.z.abs(), 3.0, 1e-6) && d.z * d2.z < 0.0, "opposite sides: {d:?} {d2:?}");
    assert!(near(dist(&ps[0]).z, 0.0, 1e-9));
    for (p, v) in ps.iter().zip([0.0, 7.5, -3.0]) {
        values_are(p, &[("F3", v)]);
    }
    values_reproduce(&r, &ps);
    let _ = origin(&r, "F2.S.e1@F2.1");
}

#[test]
fn bad_drivers_are_named() {
    let r = run(&hinge_doc());
    let e = motion::solve_poses(&r.body, &r.asm, &[pose(&[("Nope", 1.0)])]).err().unwrap();
    assert_eq!(e, (motion::UNKNOWN_DRIVER.to_string(), "Nope".to_string()));
    let e = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F1", 1.0)])]).err().unwrap();
    assert_eq!(e.0, motion::UNKNOWN_DRIVER, "an insertPart is not a mate");
}

// ------------------------------------------------------------------------------ serial hinges

/// A link: two pins 50 mm apart, rigid in one part (A: F2 at x = 0, B: F4 at x = 50), both along y.
fn link() -> String {
    r#"{"format":"ck-part","version":1,"features":[
{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c","r":5}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10},
{"type":"sketch","id":"F3","plane":{"kind":"std","id":"top"},"points":[{"id":"c","x":50,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c","r":5}],"constraints":[]},
{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"blind","depth":10}]}"#
        .replace('\n', "")
}
/// Links L1 (fixed) .. L4, hinge Mi joining the A pin of link i+1 to the B pin of link i; the inserts come in `order`.
fn lamp(order: &[usize]) -> Vec<String> {
    let l = link();
    let mut f = vec![];
    for &i in order {
        let id = format!("L{i}");
        let extra = if i == 1 { r#","fixed":true"#.to_string() } else { format!(r#","dx":{},"dy":{},"dz":{}"#, 50 * (i - 1), 10 * (i - 1), 3 * (i - 1)) };
        f.push(ins(&id, &l, &extra));
    }
    for i in 2..=4 {
        let (c, p) = (format!("L{i}"), format!("L{}", i - 1));
        f.push(mate(
            &format!("M{}", i - 1),
            "hinge",
            &format!("F2.S.e1@{c}.1"),
            &format!("F4.S.e1@{p}.1"),
            &format!(r#","a2":"F2.C0@{c}.1","b2":"F4.C1@{p}.1""#),
        ));
    }
    f
}
fn about_y(o: Vec3, deg: f64) -> Xf {
    // the sign of the hinge driver: `ang_y` of the placement is the driver value
    let r = Xf::rotation(Vec3::new(0.0, 1.0, 0.0), deg.to_radians());
    Xf::translation(o).compose(&r).compose(&Xf::translation(Vec3::new(-o.x, -o.y, -o.z)))
}
fn xf_close(a: &Xf, b: &Xf, tol: f64) -> bool {
    a.r.iter().zip(&b.r).all(|(x, y)| (x - y).abs() < tol) && a.t.iter().zip(&b.t).all(|(x, y)| (x - y).abs() < tol)
}
/// Analytic placements of L1..L4 for the hinge angles (degrees) `a`: link k+1 turns about the B pin of link k, carried by the links before it.
fn lamp_expected(r: &Run, a: [f64; 3]) -> Vec<Xf> {
    let place0 = |i: usize| r.asm.components[r.asm.components.iter().position(|c| c.id == format!("L{i}")).unwrap()].place;
    let mut t = Xf::IDENTITY;
    let mut out = vec![place0(1)];
    for k in 1..=3 {
        let pv = place0(k).point(Vec3::new(50.0, 0.0, 0.0));
        t = t.compose(&about_y(pv, a[k - 1]));
        out.push(t.compose(&place0(k + 1)));
    }
    out
}
fn check_lamp(r: &Run, p: &motion::Pose, a: [f64; 3]) {
    assert!(p.error.is_none(), "{a:?}: {:?}", p.error);
    for (k, want) in lamp_expected(r, a).iter().enumerate() {
        let got = place_of(p, &format!("L{}", k + 1));
        assert!(xf_close(got, want, 1e-6), "{a:?} link {}: got {got:?} want {want:?}", k + 1);
    }
}
fn lamp_poses() -> Vec<([f64; 3], Vec<(String, f64)>)> {
    let all = |a: [f64; 3]| pose(&[("M1", a[0]), ("M2", a[1]), ("M3", a[2])]);
    vec![
        ([30.0, 0.0, 0.0], pose(&[("M1", 30.0)])),
        ([0.0, 25.0, 0.0], pose(&[("M2", 25.0)])),
        ([0.0, 0.0, -40.0], pose(&[("M3", -40.0)])),
        ([30.0, 25.0, -40.0], all([30.0, 25.0, -40.0])),
        ([-50.0, 60.0, 15.0], all([-50.0, 60.0, 15.0])),
        ([120.0, -30.0, 90.0], all([120.0, -30.0, 90.0])),
        ([0.0, 0.0, 0.0], all([0.0, 0.0, 0.0])),
    ]
}

#[test]
fn chained_hinges_follow_the_analytic_pose() {
    let r = run(&lamp(&[1, 2, 3, 4]));
    for (a, p) in lamp_poses() {
        let ps = motion::solve_poses(&r.body, &r.asm, &[p]).unwrap();
        check_lamp(&r, &ps[0], a);
    }
}

#[test]
fn chained_hinges_in_one_request_hold_what_the_pose_does_not_list() {
    let r = run(&lamp(&[1, 2, 3, 4]));
    // every pose from the one before: M1 listed alone turns the whole arm, M2 and M3 keep their relative angle
    let ps = motion::solve_poses(
        &r.body,
        &r.asm,
        &[pose(&[("M1", 10.0), ("M2", 20.0), ("M3", 30.0)]), pose(&[("M1", 45.0)]), pose(&[("M2", -15.0)]), pose(&[("M3", 0.0)])],
    )
    .unwrap();
    check_lamp(&r, &ps[0], [10.0, 20.0, 30.0]);
    check_lamp(&r, &ps[1], [45.0, 20.0, 30.0]);
    check_lamp(&r, &ps[2], [45.0, -15.0, 30.0]);
    check_lamp(&r, &ps[3], [45.0, -15.0, 0.0]);
}

#[test]
fn chained_hinges_do_not_depend_on_insertion_order() {
    for order in [[1, 4, 3, 2], [1, 3, 2, 4], [1, 4, 2, 3]] {
        let r = run(&lamp(&order));
        for (a, p) in lamp_poses() {
            let ps = motion::solve_poses(&r.body, &r.asm, &[p]).unwrap();
            check_lamp(&r, &ps[0], a);
        }
    }
}

// ------------------------------------------------------------------------------ distance driver

fn distance_doc(d: f64) -> Vec<String> {
    let mut f = two_cyls();
    f.push(mate("F3", "distance", "F2.C0@F2.1", "F2.C1@F1.1", &format!(r#","distance":{d}"#)));
    f.push(mate("F4", "concentric", "F2.S.e1@F2.1", "F2.S.e1@F1.1", ""));
    f
}

#[test]
fn a_driven_distance_mate_moves_the_part() {
    let r = run(&distance_doc(5.0));
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[]), pose(&[("F3", 20.0)]), pose(&[("F3", 2.0)]), pose(&[])]).unwrap();
    assert!(ps.iter().all(|p| p.error.is_none()), "{:?}", ps.iter().map(|p| p.error.clone()).collect::<Vec<_>>());
    let y = |i: usize| place_of(&ps[i], "F2").t[1];
    assert!(near(y(1) - y(0), 15.0, 1e-6), "driven to 20 from 5: moved {} (y {} -> {})", y(1) - y(0), y(0), y(1));
    assert!(near(y(2) - y(0), -3.0, 1e-6), "{}", y(2) - y(0));
    assert!(near(y(3), y(2), 1e-6), "an unlisted distance driver stays");
    // the doc's own value is what the model has
    assert!(near(place_of(&ps[0], "F2").t[1], r.asm.components[1].place.t[1], 1e-6));
}

// ------------------------------------------------------------------------------ couplings past half a turn

fn gear_doc(extra: &str) -> Vec<String> {
    let cyl = cylp(5.0, 20.0);
    vec![
        ins("F1", &cyl, r#","fixed":true"#),
        ins("F4", &cyl, r#","fixed":true,"dx":30"#),
        ins("F2", &cyl, r#","dx":3,"dy":5,"dz":0"#),
        ins("F3", &cyl, r#","dx":33,"dy":2,"dz":0"#),
        mate("F5", "hinge", "F2.S.e1@F2.1", "F2.S.e1@F1.1", ""),
        mate("F6", "hinge", "F2.S.e1@F3.1", "F2.S.e1@F4.1", ""),
        mate("F7", "gear", "F2.S.e1@F2.1", "F2.S.e1@F3.1", extra),
    ]
}
fn wrap180(d: f64) -> f64 {
    let m = d.rem_euclid(360.0);
    if m > 180.0 {
        m - 360.0
    } else {
        m
    }
}

#[test]
fn gear_with_a_fractional_ratio_stays_continuous_over_three_turns() {
    for flip in [false, true] {
        let r = run(&gear_doc(if flip { r#","ratio":1.5,"flip":true"# } else { r#","ratio":1.5"# }));
        let sign = if flip { 1.0 } else { -1.0 };
        let degs: Vec<f64> = (0..=36).map(|i| i as f64 * 30.0).collect();
        let poses: Vec<_> = degs.iter().map(|d| pose(&[("F5", *d)])).collect();
        let ps = motion::solve_poses(&r.body, &r.asm, &poses).unwrap();
        for (d, p) in degs.iter().zip(&ps) {
            assert!(p.error.is_none(), "{d}: {:?}", p.error);
            let (a, b) = (ang_y(place_of(p, "F2")), ang_y(place_of(p, "F3")));
            assert!(near(wrap180(a - d), 0.0, 1e-6), "driver at {d}: {a}");
            let want = wrap180(sign * d / 1.5);
            assert!(near(wrap180(b - want), 0.0, 1e-6), "flip {flip}: driver {d} follower {b} want {want}");
        }
    }
}

#[test]
fn gear_follows_the_same_when_the_poses_come_in_any_order() {
    let r = run(&gear_doc(r#","ratio":1.5"#));
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F5", 350.0)]), pose(&[("F5", 10.0)]), pose(&[("F5", 190.0)])]).unwrap();
    for (d, p) in [350.0, 10.0, 190.0].iter().zip(&ps) {
        let b = ang_y(place_of(p, "F3"));
        assert!(near(wrap180(b - wrap180(-d / 1.5)), 0.0, 1e-6), "driver {d}: follower {b}");
    }
}

/// The `drivers` entry of mate `id`.
fn driver_entry(r: &Run, id: &str) -> ck_json::Json {
    let d = motion::drivers_json(&r.body, &r.asm);
    d.as_arr().unwrap().iter().find(|e| e.get_str("mate") == Some(id)).unwrap().clone()
}
fn couples_of(e: &ck_json::Json) -> Option<Vec<String>> {
    e.get_arr("couples").map(|c| c.iter().map(|s| s.as_str().unwrap().to_string()).collect())
}
/// The value (degrees) of hinge `id` after solving `pose` on a fresh runner.
fn hinge_value_after(r: &Run, pose_: &[(&str, f64)], id: &str) -> f64 {
    let mut run = motion::Runner::new(&r.body, &r.asm);
    run.solve(&pose(pose_)).unwrap();
    let m = run.br.asm.mates.iter().find(|m| m.id == id).unwrap();
    ck_model::features::mate_kinds::drive_value(&run.br, m).unwrap().to_degrees()
}

#[test]
fn a_gear_names_the_hinges_it_couples_and_the_ratio_the_solver_uses() {
    for flip in [false, true] {
        let r = run(&gear_doc(if flip { r#","ratio":1.5,"flip":true"# } else { r#","ratio":1.5"# }));
        let e = driver_entry(&r, "F7");
        assert_eq!(couples_of(&e), Some(vec!["F5".to_string(), "F6".to_string()]), "{}", ck_json::to_string(&e));
        let ratio = e.get_f64("ratio").unwrap();
        let want = if flip { 1.0 } else { -1.0 } / 1.5;
        assert!(near(ratio, want, 1e-12), "flip {flip}: ratio {ratio} want {want}");
        // the follower's hinge moves by ratio x the leader's
        let (v0, v1) = (hinge_value_after(&r, &[("F5", 0.0)], "F6"), hinge_value_after(&r, &[("F5", 60.0)], "F6"));
        assert!(near(v1 - v0, ratio * 60.0, 1e-6), "flip {flip}: F6 moved {} for 60 of F5, ratio {ratio}", v1 - v0);
        // the hinges themselves carry no coupling
        assert!(driver_entry(&r, "F5").get("couples").is_none() && driver_entry(&r, "F5").get("ratio").is_none());
    }
    // refs the other way round: the order follows a and b
    let mut f = gear_doc(r#","ratio":2"#);
    f[6] = mate("F7", "gear", "F2.S.e1@F3.1", "F2.S.e1@F2.1", r#","ratio":2"#);
    let r = run(&f);
    let e = driver_entry(&r, "F7");
    assert_eq!(couples_of(&e), Some(vec!["F6".to_string(), "F5".to_string()]));
    let ratio = e.get_f64("ratio").unwrap();
    assert!(near(ratio, -0.5, 1e-12), "{ratio}");
    let (v0, v1) = (hinge_value_after(&r, &[("F6", 0.0)], "F5"), hinge_value_after(&r, &[("F6", 40.0)], "F5"));
    assert!(near(v1 - v0, ratio * 40.0, 1e-6), "F5 moved {}", v1 - v0);
}

#[test]
fn a_gear_on_a_part_without_a_hinge_couples_nothing() {
    // the follower is held only by the gear and a concentric: no driver turns it
    let mut f = gear_doc(r#","ratio":1.5"#);
    f[5] = mate("F6", "concentric", "F2.S.e1@F3.1", "F2.S.e1@F4.1", "");
    let r = run(&f);
    let e = driver_entry(&r, "F7");
    assert!(e.get("couples").is_none() && e.get("ratio").is_none(), "{}", ck_json::to_string(&e));
}

#[test]
fn a_screw_names_the_hinge_and_the_slide_it_couples() {
    let cyl = cylp(5.0, 20.0);
    let f = vec![
        ins("F1", &cyl, r#","fixed":true"#),
        ins("F2", &cyl, r#","dx":0,"dy":30,"dz":0"#),
        ins("F3", &cyl, r#","dx":50,"dy":0,"dz":9"#),
        // the screw turns on a hinge; the nut rides it and is held at a distance from the base
        mate("F4", "hinge", "F2.S.e1@F2.1", "F2.S.e1@F1.1", r#","a2":"F2.C0@F2.1","b2":"F2.C1@F1.1""#),
        mate("F5", "screw", "F2.S.e1@F2.1", "F2.S.e1@F3.1", r#","pitch":2"#),
        mate("F6", "distance", "F2.C0@F3.1", "F2.C1@F1.1", r#","distance":30"#),
    ];
    let r = run(&f);
    let e = driver_entry(&r, "F5");
    assert_eq!(couples_of(&e), Some(vec!["F4".to_string(), "F6".to_string()]), "{}", ck_json::to_string(&e));
    assert!(near(e.get_f64("ratio").unwrap().abs(), 2.0 / 360.0, 1e-12), "{}", ck_json::to_string(&e));
    assert_eq!(e.get_f64("pitch"), Some(2.0));
}

fn rack_doc() -> Vec<String> {
    let cyl = cylp(5.0, 20.0);
    let b = boxp(40.0, 20.0, 10.0);
    vec![
        ins("F1", &cyl, r#","fixed":true"#),
        ins("F2", &cyl, r#","dx":0,"dy":0,"dz":0"#),
        ins("F3", &b, r#","dx":-20,"dy":0,"dz":-30"#),
        mate("F4", "hinge", "F2.S.e1@F2.1", "F2.S.e1@F1.1", ""),
        mate("F5", "rackPinion", "F2.S.e1@F2.1", "F2.S.e2@F3.1", r#","radius":5,"dir":[1,0,0]"#),
    ]
}

#[test]
fn rack_moves_on_past_half_a_turn_of_its_pinion() {
    let r = run(&rack_doc());
    let degs = [90.0, 170.0, 190.0, 350.0, 450.0, 720.0, -190.0];
    let poses: Vec<_> = degs.iter().map(|d| pose(&[("F4", *d)])).collect();
    let ps = motion::solve_poses(&r.body, &r.asm, &poses).unwrap();
    for (d, p) in degs.iter().zip(&ps) {
        assert!(p.error.is_none(), "{d}: {:?}", p.error);
        let x = place_of(p, "F3").t[0] + 20.0;
        let want = 5.0 * d.to_radians();
        assert!(near(x, want, 1e-6), "pinion at {d}: rack moved {x}, want {want}");
    }
}

// ------------------------------------------------------------------------------ `couple`: one driver follows another

fn couple_doc(follower_extra: &str, couples: &[String]) -> Vec<String> {
    let cyl = cylp(5.0, 20.0);
    let mut f = vec![
        ins("F1", &cyl, r#","fixed":true"#),
        ins("F4", &cyl, r#","fixed":true,"dx":30"#),
        ins("F2", &cyl, r#","dx":3,"dy":5,"dz":0"#),
        ins("F3", &cyl, r#","dx":33,"dy":2,"dz":0"#),
        mate("F5", "hinge", "F2.S.e1@F2.1", "F2.S.e1@F1.1", ""),
        mate("F6", "hinge", "F2.S.e1@F3.1", "F2.S.e1@F4.1", follower_extra),
    ];
    f.extend(couples.iter().cloned());
    f
}
fn couple(id: &str, leader: &str, follower: &str, extra: &str) -> String {
    format!(r#"{{"type":"mate","id":"{id}","kind":"couple","leader":"{leader}","follower":"{follower}"{extra}}}"#)
}
fn regen_errors(features: &[String]) -> Vec<String> {
    let text = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::parse(&text).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    regen::regen(&part, &RegenOpts::default(), &mut ex).errors.iter().map(|e| e.error.describe()).collect()
}

#[test]
fn a_couple_moves_the_follower_with_its_leader() {
    let r = run(&couple_doc("", &[couple("F7", "F5", "F6", r#","ratio":-0.5,"offset":10"#)]));
    let degs = [0.0, 40.0, 250.0, -90.0];
    let poses: Vec<_> = degs.iter().map(|d| pose(&[("F5", *d)])).collect();
    let ps = motion::solve_poses(&r.body, &r.asm, &poses).unwrap();
    for (d, p) in degs.iter().zip(&ps) {
        assert!(p.error.is_none(), "{d}: {:?}", p.error);
        assert!(near(wrap180(ang_y(place_of(p, "F2")) - d), 0.0, 1e-6));
        let want = -0.5 * d + 10.0;
        assert!(near(wrap180(ang_y(place_of(p, "F3")) - want), 0.0, 1e-6), "leader {d}: follower {} want {want}", ang_y(place_of(p, "F3")));
    }
    // driving both is a conflict, named
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F5", 10.0), ("F6", 3.0)])]).unwrap();
    assert_eq!(ps[0].error.as_ref().map(|e| e.0.as_str()), Some("mateConflict"));
}

#[test]
fn a_couple_chains_and_refuses_cycles() {
    let f = couple_doc("", &[couple("F7", "F5", "F6", ""), couple("F8", "F6", "F5", "")]);
    let errs = regen_errors(&f);
    assert!(errs.iter().any(|e| e.contains("cycle")), "{errs:?}");
    let f = couple_doc("", &[couple("F7", "F5", "F6", ""), couple("F8", "F5", "F6", r#","ratio":2"#)]);
    assert!(regen_errors(&f).iter().any(|e| e.contains("already follows")));
    assert!(regen_errors(&couple_doc("", &[couple("F7", "F5", "F5", "")])).iter().any(|e| e.contains("itself")));
    assert!(!regen_errors(&couple_doc("", &[couple("F7", "F5", "F9", "")])).is_empty());
}

#[test]
fn the_followers_range_applies_to_a_couple() {
    let r = run(&couple_doc(r#","min":-20,"max":20"#, &[couple("F7", "F5", "F6", r#","ratio":0.5"#)]));
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F5", 30.0)]), pose(&[("F5", 60.0)])]).unwrap();
    assert!(ps[0].error.is_none(), "{:?}", ps[0].error);
    assert_eq!(ps[1].error.as_ref().map(|e| e.0.as_str()), Some("outOfRange"));
    assert_eq!(ps[1].error.as_ref().and_then(|e| e.1.as_deref()), Some("F6"));
    let s = motion::sweep(&r.body, &r.asm, "F5", 0.0, 100.0, &motion::SweepOpts { tol: 0.005, ..motion::SweepOpts::default() }).unwrap();
    assert!(matches!(&s.stop, motion::StopReason::Limit(h) if h.mate == "F6" && h.bound == "max"), "{:?}", s.stop);
    assert!(near(s.reached, 40.0, 0.01), "{}", s.reached);
}

/// A box part with connectors: `(id, origin, z, x)` in the part's frame.
fn jointed(w: f64, conns: &[(&str, [f64; 3], [f64; 3], [f64; 3])]) -> String {
    let p = boxp(w, w, w);
    let cs: Vec<String> = conns
        .iter()
        .map(|(id, o, z, x)| format!(r#"{{"type":"connector","id":"{id}","name":"{id}","anchor":{{"kind":"frame","origin":{o:?},"zDir":{z:?},"xDir":{x:?}}}}}"#))
        .collect();
    format!("{},{}]}}", &p[..p.len() - 2], cs.join(","))
}
/// A connector joint: `(component, connector)` on each side, `a` the part that moves (an empty component: a world connector).
fn joint(id: &str, kind: &str, a: (&str, &str), b: (&str, &str)) -> String {
    let end = |(c, k): (&str, &str)| {
        let on = if c.is_empty() { String::new() } else { format!(r#","component":"{c}""#) };
        format!(r#"{{"kind":"connector","id":"{k}"{on}}}"#)
    };
    format!(r#"{{"type":"mate","id":"{id}","kind":"{kind}","a":{},"b":{}}}"#, end(a), end(b))
}
const Y: [f64; 3] = [0.0, 1.0, 0.0];
const X: [f64; 3] = [1.0, 0.0, 0.0];
const Z: [f64; 3] = [0.0, 0.0, 1.0];

/// `p` turned by `deg` about the axis along `d` through `o`.
fn turned(p: Vec3, o: Vec3, d: Vec3, deg: f64) -> Vec3 {
    let (s, c) = deg.to_radians().sin_cos();
    let v = p - o;
    o + v.scale(c) + d.cross(v).scale(s) + d.scale(d.dot(v) * (1.0 - c))
}

/// A fixed base, a pan that turns on it about +y and a tilt that turns on the pan about +x through (0, 50, 0).
fn pan_tilt(tilt_kind: &str) -> Vec<String> {
    vec![
        ins("F1", &jointed(10.0, &[("B", [0.0; 3], Y, X)]), r#","fixed":true"#),
        ins("F2", &jointed(10.0, &[("P", [0.0; 3], Y, X), ("Q", [0.0, 50.0, 0.0], X, Z)]), ""),
        ins("F3", &jointed(10.0, &[("T", [0.0, 50.0, 0.0], X, Z)]), ""),
        joint("M1", "revolute", ("F2", "P"), ("F1", "B")),
        joint("M2", tilt_kind, ("F3", "T"), ("F2", "Q")),
    ]
}

#[test]
fn a_connector_revolute_on_a_driven_part_follows_it() {
    let r = run(&pan_tilt("revolute"));
    let poses = [
        pose(&[("M1", 9.0)]),
        pose(&[("M1", 9.0), ("M2", 0.0)]),
        pose(&[("M1", 0.5)]),
        pose(&[("M2", 30.0)]),
        pose(&[("M1", -90.0)]),
        pose(&[("M2", -45.0), ("M1", 170.0)]),
    ];
    // (pan, tilt) after each pose: a value not listed is held
    let want = [(9.0, 0.0), (9.0, 0.0), (0.5, 0.0), (0.5, 30.0), (-90.0, 30.0), (170.0, -45.0)];
    let out = motion::solve_poses(&r.body, &r.asm, &poses).unwrap();
    let (o, pan_o) = (Vec3::new(0.0, 50.0, 0.0), Vec3::ZERO);
    let (y, x) = (Vec3::new(0.0, 1.0, 0.0), Vec3::new(1.0, 0.0, 0.0));
    for (k, (p, (pan, tilt))) in out.iter().zip(want).enumerate() {
        assert!(p.error.is_none(), "pose {k}: {:?} {:?}", p.error, p.mates);
        for q in [Vec3::new(10.0, 60.0, 0.0), Vec3::new(3.0, 50.0, 7.0), Vec3::new(-4.0, 1.0, 2.0)] {
            let got = p.places[2].1.point(q);
            let exp = turned(turned(q, o, x, tilt), pan_o, y, pan);
            assert!(got.dist(exp) < 1e-6, "pose {k}: tilt {got:?} want {exp:?}");
            let got = p.places[1].1.point(q);
            assert!(got.dist(turned(q, pan_o, y, pan)) < 1e-6, "pose {k}: pan");
        }
    }
}

#[test]
fn a_connector_slider_on_a_driven_part_follows_it() {
    let r = run(&pan_tilt("slider"));
    let out = motion::solve_poses(&r.body, &r.asm, &[pose(&[("M2", 12.0)]), pose(&[("M1", 90.0)])]).unwrap();
    for (p, pan) in out.iter().zip([0.0, 90.0]) {
        assert!(p.error.is_none(), "{:?} {:?}", p.error, p.mates);
        let q = Vec3::new(1.0, 2.0, 3.0);
        let exp = turned(q + Vec3::new(12.0, 0.0, 0.0), Vec3::ZERO, Vec3::new(0.0, 1.0, 0.0), pan);
        let got = p.places[2].1.point(q);
        assert!(got.dist(exp) < 1e-6, "{got:?} want {exp:?}");
    }
}

/// A parallelogram of connector joints (crank and rocker on the ground, both 40 long, 100 apart): the closed loop is driven
/// from a revolute inside it, the rocker turns with the crank and the coupler only translates.
#[test]
fn a_closed_loop_of_connector_revolutes_is_driven_by_one_of_them() {
    let at = |x: f64, y: f64| [x, y, 0.0];
    let f = vec![
        ins("F1", &jointed(10.0, &[("A", at(0.0, 0.0), Z, X), ("D", at(100.0, 0.0), Z, X)]), r#","fixed":true"#),
        ins("F2", &jointed(10.0, &[("A", at(0.0, 0.0), Z, X), ("B", at(0.0, 40.0), Z, X)]), ""),
        ins("F3", &jointed(10.0, &[("D", at(100.0, 0.0), Z, X), ("C", at(100.0, 40.0), Z, X)]), ""),
        ins("F4", &jointed(10.0, &[("B", at(0.0, 40.0), Z, X), ("C", at(100.0, 40.0), Z, X)]), ""),
        joint("M1", "revolute", ("F2", "A"), ("F1", "A")),
        joint("M2", "revolute", ("F3", "D"), ("F1", "D")),
        joint("M3", "revolute", ("F4", "B"), ("F2", "B")),
        joint("M4", "revolute", ("F4", "C"), ("F3", "C")),
    ];
    let r = run(&f);
    let angles = [10.0, 35.0, -20.0];
    let poses: Vec<_> = angles.iter().map(|a| pose(&[("M1", *a)])).collect();
    let z = Vec3::new(0.0, 0.0, 1.0);
    for (p, a) in motion::solve_poses(&r.body, &r.asm, &poses).unwrap().iter().zip(angles) {
        assert!(p.error.is_none(), "{a}: {:?} {:?}", p.error, p.mates);
        let b = turned(Vec3::new(0.0, 40.0, 0.0), Vec3::ZERO, z, a);
        let got = p.places[3].1.point(Vec3::new(0.0, 40.0, 0.0));
        assert!(got.dist(b) < 1e-4, "{a}: coupler {got:?} want {b:?}");
        let got = p.places[2].1.point(Vec3::new(100.0, 40.0, 0.0));
        assert!(got.dist(b + Vec3::new(100.0, 0.0, 0.0)) < 1e-4, "{a}: rocker {got:?}");
    }
}

/// A joint to a connector of the assembly itself (on no part) is driven like one to a fixed part.
#[test]
fn a_connector_revolute_on_the_world_is_driven() {
    let f = vec![
        r#"{"type":"connector","id":"W","name":"W","anchor":{"kind":"frame","origin":[0,0,0],"zDir":[0,1,0],"xDir":[1,0,0]}}"#.to_string(),
        ins("F2", &jointed(10.0, &[("P", [0.0; 3], Y, X), ("Q", [0.0, 50.0, 0.0], X, Z)]), ""),
        ins("F3", &jointed(10.0, &[("T", [0.0, 50.0, 0.0], X, Z)]), ""),
        joint("M1", "revolute", ("F2", "P"), ("", "W")),
        joint("M2", "revolute", ("F3", "T"), ("F2", "Q")),
    ];
    let r = run(&f);
    let out = motion::solve_poses(&r.body, &r.asm, &[pose(&[("M1", 40.0)])]).unwrap();
    assert!(out[0].error.is_none(), "{:?} {:?}", out[0].error, out[0].mates);
    let q = Vec3::new(3.0, 60.0, 4.0);
    let exp = turned(q, Vec3::ZERO, Vec3::new(0.0, 1.0, 0.0), 40.0);
    assert!(out[0].places[1].1.point(q).dist(exp) < 1e-6);
}

/// Every connector revolute of a solved pose measured from the placed connectors: origins together, axes in line, and the angle
/// (degrees, `b`'s x to `a`'s x about `b`'s z) returned per joint in mate order.
fn revolutes(r: &Run, places: &[(String, Xf)]) -> Vec<f64> {
    let frame = |e: &ck_model::features::mate_kinds::ConnEndpoint| e.comp.map_or(e.local, |c| places[c].1.frame(&e.local));
    r.asm
        .mates
        .iter()
        .map(|m| {
            let e = m.ext.as_deref().unwrap();
            let (a, b) = (frame(e.conn_m.as_ref().unwrap()), frame(e.conn_t.as_ref().unwrap()));
            assert!(a.o.dist(b.o) < 1e-6 && a.z.dist(b.z) < 1e-8, "{}: open by {} mm, {} rad", m.id, a.o.dist(b.o), a.z.dist(b.z));
            b.z.dot(b.x.cross(a.x)).atan2(b.x.dot(a.x)).to_degrees()
        })
        .collect()
}

#[test]
fn a_joint_written_from_parent_to_child_lets_the_child_follow() {
    let mut f = pan_tilt("revolute");
    f[4] = joint("M2", "revolute", ("F2", "Q"), ("F3", "T"));
    let r = run(&f);
    let out = motion::solve_poses(&r.body, &r.asm, &[pose(&[("M1", 30.0)]), pose(&[("M2", 20.0)])]).unwrap();
    for (p, want) in out.iter().zip([[30.0, 0.0], [30.0, 20.0]]) {
        assert!(p.error.is_none(), "{:?} {:?}", p.error, p.mates);
        let got = revolutes(&r, &p.places);
        assert!(near(got[0], want[0], 1e-6) && near(got[1], want[1], 1e-6), "{got:?} want {want:?}");
    }
    // (driving the second joint turns the child: the pan is held by the base)
    assert!(out[1].places[1].1.point(Vec3::new(9.0, 0.0, 0.0)).dist(out[0].places[1].1.point(Vec3::new(9.0, 0.0, 0.0))) < 1e-6);
}

#[test]
fn two_hinges_between_the_same_two_parts_are_driven_by_either() {
    let conns = [("L", [0.0, 0.0, 0.0], Z, X), ("H", [0.0, 0.0, 80.0], Z, X)];
    let r = run(&[
        ins("F1", &jointed(10.0, &conns), r#","fixed":true"#),
        ins("F2", &jointed(10.0, &conns), ""),
        joint("M1", "revolute", ("F2", "L"), ("F1", "L")),
        joint("M2", "revolute", ("F2", "H"), ("F1", "H")),
    ]);
    let angles = [("M1", 40.0), ("M2", -10.0), ("M1", 135.0)];
    let poses: Vec<_> = angles.iter().map(|a| pose(&[*a])).collect();
    for (p, (_, door)) in motion::solve_poses(&r.body, &r.asm, &poses).unwrap().iter().zip(angles) {
        assert!(p.error.is_none(), "{:?} {:?}", p.error, p.mates);
        let got = revolutes(&r, &p.places);
        assert!(near(got[0], door, 1e-6) && near(got[1], door, 1e-6), "{got:?} want {door}");
        values_are(p, &[("M1", door), ("M2", door)]);
    }
}

/// The `values` of an ok pose: exactly these mates, in this order.
fn values_are(p: &motion::Pose, want: &[(&str, f64)]) {
    assert!(p.error.is_none(), "{:?} {:?}", p.error, p.mates);
    let got = &p.values;
    assert!(got.len() == want.len() && got.iter().zip(want).all(|(g, w)| g.0 == w.0 && near(g.1, w.1, 1e-6)), "{got:?} want {want:?}");
}

/// Every pose's returned values sent back as a request (in one step from the assembled parts) give the same placements.
fn values_reproduce(r: &Run, out: &[motion::Pose]) {
    for p in out {
        let back = motion::solve_poses(&r.body, &r.asm, std::slice::from_ref(&p.values)).unwrap();
        values_are(&back[0], &p.values.iter().map(|(k, v)| (k.as_str(), *v)).collect::<Vec<_>>());
        for (a, b) in back[0].places.iter().zip(&p.places) {
            for q in [Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0), Vec3::new(3.0, 8.0, 5.0)] {
                assert!(a.1.point(q).dist(b.1.point(q)) < 1e-6, "{:?}: {} moved", p.values, a.0);
            }
        }
    }
}

#[test]
fn each_pose_reports_the_value_of_every_hinge() {
    let conns = [("L", [0.0, 0.0, 0.0], Z, X), ("H", [0.0, 0.0, 80.0], Z, X)];
    // M2 as the first test writes it, then frame first
    for frame_first in [false, true] {
        let m2 = if frame_first { joint("M2", "revolute", ("F1", "H"), ("F2", "H")) } else { joint("M2", "revolute", ("F2", "H"), ("F1", "H")) };
        let r = run(&[ins("F1", &jointed(10.0, &conns), r#","fixed":true"#), ins("F2", &jointed(10.0, &conns), ""), joint("M1", "revolute", ("F2", "L"), ("F1", "L")), m2]);
        let out = motion::solve_poses(&r.body, &r.asm, &[pose(&[("M1", 90.0)])]).unwrap();
        assert!(out[0].error.is_none(), "{:?} {:?}", out[0].error, out[0].mates);
        let mut run_ = motion::Runner::new(&r.body, &r.asm);
        run_.solve(&pose(&[("M1", 90.0)])).unwrap();
        let m = run_.br.asm.mates.iter().find(|m| m.id == "M2").unwrap();
        let m2v = ck_model::features::mate_kinds::drive_value(&run_.br, m).unwrap().to_degrees();
        assert!(near(m2v.abs(), 90.0, 1e-6), "{m2v}");
        if !frame_first {
            assert!(near(m2v, 90.0, 1e-6), "{m2v}");
        }
        values_are(&out[0], &[("M1", 90.0), ("M2", m2v)]);
        values_reproduce(&r, &out);
        // past half a turn: the value asked for comes back as asked, the hinge that only follows by where it is
        let out = motion::solve_poses(&r.body, &r.asm, &[pose(&[("M1", 200.0)]), pose(&[("M1", 360.0)])]).unwrap();
        let s = m2v / 90.0;
        assert!(out.iter().all(|p| p.error.is_none()));
        assert_eq!((out[0].values[0].1, out[1].values[0].1), (200.0, 360.0));
        for (p, want) in out.iter().zip([200.0, 360.0]) {
            let off = (p.values[1].1 - s * want).rem_euclid(360.0);
            assert!(off.min(360.0 - off) < 1e-6, "{:?}", p.values);
        }
        values_reproduce(&r, &out);
    }
}

#[test]
fn a_slider_reports_its_value_and_a_refused_pose_none() {
    let conns = [("L", [0.0, 0.0, 0.0], Z, X)];
    let ranged = joint("M1", "slider", ("F2", "L"), ("F1", "L")).replacen(r#""kind":"slider""#, r#""kind":"slider","max":30"#, 1);
    let r = run(&[ins("F1", &jointed(10.0, &conns), r#","fixed":true"#), ins("F2", &jointed(10.0, &conns), ""), ranged]);
    let out = motion::solve_poses(&r.body, &r.asm, &[pose(&[("M1", 12.5)]), pose(&[]), pose(&[("M1", -4.0)]), pose(&[("M1", 45.0)])]).unwrap();
    values_are(&out[0], &[("M1", 12.5)]);
    values_are(&out[1], &[("M1", 12.5)]);
    values_are(&out[2], &[("M1", -4.0)]);
    assert!(out[3].error.is_some() && out[3].values.is_empty());
    values_reproduce(&r, &out[..3]);
    // on the wire: an object on an ok pose, no key on a refused one
    let m = ck_json::parse(r#"{"poses":[{"M1":12.5},{"M1":45}],"contact":false}"#).unwrap();
    let reply = motion::reply(&r.body, &r.asm, &m);
    let ps = reply.get_arr("poses").unwrap();
    assert!(near(ps[0].get("values").and_then(|v| v.get_f64("M1")).unwrap(), 12.5, 1e-6));
    assert!(ps[1].get("values").is_none());
}

/// A plate hinged on the frame, written as the `a` side of its hinge and of the joints to two pins it carries: the pins go with
/// it, and driving a pin's joint turns the pin, the plate being held.
#[test]
fn a_part_that_is_the_a_side_of_several_revolutes_is_driven() {
    let f = [
        ins("F1", &jointed(10.0, &[("B", [0.0; 3], Z, X)]), r#","fixed":true"#),
        ins("F2", &jointed(10.0, &[("B", [0.0; 3], Z, X), ("U", [60.0, 0.0, 0.0], Z, X), ("V", [0.0, 40.0, 0.0], Z, X)]), ""),
        ins("F3", &jointed(5.0, &[("U", [60.0, 0.0, 0.0], Z, X)]), ""),
        ins("F4", &jointed(5.0, &[("V", [0.0, 40.0, 0.0], Z, X)]), ""),
        joint("M1", "revolute", ("F2", "B"), ("F1", "B")),
        joint("M2", "revolute", ("F2", "U"), ("F3", "U")),
        joint("M3", "revolute", ("F2", "V"), ("F4", "V")),
    ];
    let r = run(&f);
    let out = motion::solve_poses(&r.body, &r.asm, &[pose(&[("M1", 25.0)]), pose(&[("M2", 15.0)])]).unwrap();
    for (p, want) in out.iter().zip([[25.0, 0.0, 0.0], [25.0, 15.0, 0.0]]) {
        assert!(p.error.is_none(), "{:?} {:?}", p.error, p.mates);
        let got = revolutes(&r, &p.places);
        assert!(got.iter().zip(want).all(|(g, w)| near(*g, w, 1e-6)), "{got:?} want {want:?}");
    }
    let q = Vec3::new(60.0, 0.0, 0.0);
    let pin = turned(q, Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0), 25.0);
    assert!(out[1].places[2].1.point(q).dist(pin) < 1e-6);
}

/// Two hinges on different axes hold a part to the frame: no angle of either exists, and nothing moves.
#[test]
fn hinges_on_different_axes_are_still_refused() {
    let conns = [("L", [0.0, 0.0, 0.0], Z, X), ("H", [70.0, 0.0, 0.0], Z, X)];
    let r = run(&[
        ins("F1", &jointed(10.0, &conns), r#","fixed":true"#),
        ins("F2", &jointed(10.0, &conns), ""),
        joint("M1", "revolute", ("F2", "L"), ("F1", "L")),
        joint("M2", "revolute", ("F2", "H"), ("F1", "H")),
    ]);
    let out = motion::solve_poses(&r.body, &r.asm, &[pose(&[("M1", 40.0)])]).unwrap();
    assert!(out[0].error.is_some());
    assert!(out[0].places.iter().zip(&r.asm.components).all(|(p, c)| p.1 == c.place));
}

/// The second hinge of a door has a range: the door is driven up to it, and past it the pose is refused with nothing moved.
#[test]
fn a_range_on_a_joint_that_follows_is_kept() {
    let conns = [("L", [0.0, 0.0, 0.0], Z, X), ("H", [0.0, 0.0, 80.0], Z, X)];
    let ranged = joint("M2", "revolute", ("F2", "H"), ("F1", "H")).replacen(r#""kind":"revolute""#, r#""kind":"revolute","max":30"#, 1);
    let r = run(&[ins("F1", &jointed(10.0, &conns), r#","fixed":true"#), ins("F2", &jointed(10.0, &conns), ""), joint("M1", "revolute", ("F2", "L"), ("F1", "L")), ranged]);
    let out = motion::solve_poses(&r.body, &r.asm, &[pose(&[("M1", 25.0)]), pose(&[("M1", 45.0)])]).unwrap();
    assert!(out[0].error.is_none(), "{:?} {:?}", out[0].error, out[0].mates);
    assert!(near(revolutes(&r, &out[0].places)[1], 25.0, 1e-6));
    assert!(out[1].error.is_some(), "{:?}", revolutes(&r, &out[1].places));
    assert!(out[1].places.iter().zip(&out[0].places).all(|(a, b)| a.1 == b.1));
}

/// Every part of a pose against the assembled one turned about +z through the origin.
fn all_turned(r: &Run, p: &[(String, Xf)], deg: f64) {
    for (k, c) in r.asm.components.iter().enumerate().skip(1) {
        for q in [Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0), Vec3::new(3.0, 8.0, 5.0)] {
            let want = turned(c.place.point(q), Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0), deg);
            let got = p[k].1.point(q);
            assert!(got.dist(want) < 1e-6, "{deg}: part {k} {got:?} want {want:?}");
        }
    }
}

/// An arm on a fixed base, its joints written either way round, carrying a cylindrical and a planar joint: driving the base
/// joint, by any amount in one step (half a turn too), moves the whole arm as one body, so every other motion keeps its value.
#[test]
fn an_arm_turns_as_one_body_and_keeps_its_free_motions() {
    let at = |x: f64, y: f64| [x, y, 0.0];
    let r = run(&[
        ins("F1", &jointed(10.0, &[("A", at(0.0, 0.0), Z, X)]), r#","fixed":true"#),
        ins("F2", &jointed(10.0, &[("A", at(0.0, 0.0), Z, X), ("B", at(40.0, 0.0), Z, X)]), ""),
        ins("F3", &jointed(10.0, &[("B", at(40.0, 0.0), Z, X), ("C", at(70.0, 30.0), X, Y), ("D", at(70.0, -30.0), Y, X)]), ""),
        ins("F4", &jointed(10.0, &[("C", at(70.0, 30.0), X, Y)]), ""),
        ins("F5", &jointed(10.0, &[("D", at(70.0, -30.0), Y, X)]), ""),
        joint("M1", "revolute", ("F2", "A"), ("F1", "A")),
        joint("M2", "revolute", ("F2", "B"), ("F3", "B")),
        joint("M3", "cylindrical", ("F3", "C"), ("F4", "C")),
        joint("M4", "planar", ("F3", "D"), ("F5", "D")),
    ]);
    let angles = [180.0, 0.0, 165.0, -15.0, 200.0];
    let poses: Vec<_> = angles.iter().map(|a| pose(&[("M1", *a)])).collect();
    for (p, a) in motion::solve_poses(&r.body, &r.asm, &poses).unwrap().iter().zip(angles) {
        assert!(p.error.is_none(), "{a}: {:?} {:?}", p.error, p.mates);
        all_turned(&r, &p.places, a);
    }
}

/// A long chain written from parent to child is driven at its base.
#[test]
fn a_long_chain_written_from_parent_to_child_is_driven() {
    let n = 60;
    let mut f = vec![];
    for i in 0..n {
        let at = |k: usize| [20.0 * k as f64, 0.0, 0.0];
        let part = jointed(10.0, &[("A", at(i), Z, X), ("B", at(i + 1), Z, X)]);
        f.push(ins(&format!("P{i}"), &part, if i == 0 { r#","fixed":true"# } else { "" }));
    }
    for i in 1..n {
        f.push(joint(&format!("M{i}"), "revolute", (&format!("P{}", i - 1), "B"), (&format!("P{i}"), "A")));
    }
    let r = run(&f);
    let out = motion::solve_poses(&r.body, &r.asm, &[pose(&[("M30", 90.0)])]).unwrap();
    assert!(out[0].error.is_none(), "{:?} {:?}", out[0].error, out[0].mates);
    let got = revolutes(&r, &out[0].places);
    for (i, v) in got.iter().enumerate() {
        assert!(near(v.abs(), if i == 29 { 90.0 } else { 0.0 }, 1e-6), "M{}: {v}", i + 1);
    }
}

/// A pin turning in a plate carries a washer: a cylindrical joint holds the washer on the pin and a planar one lays it on the
/// plate, so the joints form a loop. The washer goes round with the pin, keeping its place on it.
#[test]
fn a_washer_tied_to_the_pin_and_the_plate_goes_round_with_the_pin() {
    let at = |z: f64| [0.0, 0.0, z];
    let r = run(&[
        ins("F1", &jointed(10.0, &[("H", at(0.0), Z, X), ("S", at(10.0), Z, X)]), r#","fixed":true"#),
        ins("F2", &jointed(10.0, &[("H", at(0.0), Z, X), ("W", at(10.0), Z, X)]), ""),
        ins("F3", &jointed(5.0, &[("W", at(10.0), Z, X), ("S", at(10.0), Z, X)]), ""),
        joint("M1", "revolute", ("F1", "H"), ("F2", "H")),
        joint("M2", "cylindrical", ("F2", "W"), ("F3", "W")),
        joint("M3", "planar", ("F1", "S"), ("F3", "S")),
    ]);
    let angles = [180.0, 30.0];
    let poses: Vec<_> = angles.iter().map(|a| pose(&[("M1", *a)])).collect();
    let out = motion::solve_poses(&r.body, &r.asm, &poses).unwrap();
    for (p, a) in out.iter().zip(angles) {
        assert!(p.error.is_none(), "{a}: {:?} {:?}", p.error, p.mates);
        let (pin, washer) = (&p.places[1].1, &p.places[2].1);
        for q in [Vec3::new(10.0, 0.0, 10.0), Vec3::new(3.0, 8.0, 12.0)] {
            let (got, with) = (washer.point(q), pin.point(q));
            assert!(got.dist(with) < 1e-6, "{a}: washer {got:?} pin {with:?}");
            assert!(near(got.z, q.z, 1e-6));
        }
    }
}

/// Only the joints that tie the two sides are left out of the moving side: a part that lies on the turned one by a planar (or
/// sits on it by a coaxial cylindrical) joint still goes with it when a washer (sleeve) elsewhere ties that side to the frame.
#[test]
fn a_joint_that_does_not_tie_the_sides_stays_in_the_moving_side() {
    let at = |x: f64, y: f64, z: f64| [x, y, z];
    for (on_x, to_frame) in [("planar", "planar"), ("cylindrical", "cylindrical"), ("planar", "cylindrical"), ("cylindrical", "planar")] {
        // B's joint on X, off the axis when it is planar, on it when it is cylindrical
        let b = if on_x == "planar" { at(30.0, 0.0, 5.0) } else { at(0.0, 0.0, 20.0) };
        let w = at(0.0, 0.0, 10.0);
        let r = run(&[
            ins("F1", &jointed(10.0, &[("A", at(0.0, 0.0, 0.0), Z, X), ("W", w, Z, X)]), r#","fixed":true"#),
            ins("F2", &jointed(10.0, &[("A", at(0.0, 0.0, 0.0), Z, X), ("B", b, Z, X), ("W", w, Z, X)]), ""),
            ins("F3", &jointed(5.0, &[("B", b, Z, X)]), ""),
            ins("F4", &jointed(5.0, &[("W", w, Z, X)]), ""),
            joint("M1", "revolute", ("F2", "A"), ("F1", "A")),
            joint("MB", on_x, ("F3", "B"), ("F2", "B")),
            joint("MW", "cylindrical", ("F4", "W"), ("F2", "W")),
            joint("MF", to_frame, ("F4", "W"), ("F1", "W")),
        ]);
        let out = motion::solve_poses(&r.body, &r.asm, &[pose(&[("M1", 90.0)])]).unwrap();
        assert!(out[0].error.is_none(), "{on_x} {to_frame}: {:?} {:?}", out[0].error, out[0].mates);
        for k in [1, 2, 3] {
            let q = Vec3::new(30.0, 4.0, 5.0);
            let want = turned(r.asm.components[k].place.point(q), Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0), 90.0);
            let got = out[0].places[k].1.point(q);
            assert!(got.dist(want) < 1e-6, "{on_x} {to_frame}: part {k} {got:?} want {want:?}");
        }
    }
}

/// A driver listed at the value it has moves nothing, so it does not stand in the way of another, though it sits on a closed loop.
#[test]
fn a_driver_listed_at_its_value_does_not_stop_another() {
    let at = |x: f64, y: f64| [x, y, 0.0];
    let r = run(&[
        ins("F1", &jointed(10.0, &[("A", at(0.0, 0.0), Z, X), ("D", at(100.0, 0.0), Z, X), ("E", at(-60.0, 0.0), Z, X)]), r#","fixed":true"#),
        ins("F2", &jointed(10.0, &[("A", at(0.0, 0.0), Z, X), ("B", at(0.0, 40.0), Z, X)]), ""),
        ins("F3", &jointed(10.0, &[("D", at(100.0, 0.0), Z, X), ("C", at(100.0, 40.0), Z, X)]), ""),
        ins("F4", &jointed(10.0, &[("B", at(0.0, 40.0), Z, X), ("C", at(100.0, 40.0), Z, X)]), ""),
        ins("F5", &jointed(10.0, &[("E", at(-60.0, 0.0), Z, X), ("G", at(-60.0, 30.0), Z, X)]), ""),
        ins("F6", &jointed(10.0, &[("G", at(-60.0, 30.0), Z, X)]), ""),
        joint("M1", "revolute", ("F2", "A"), ("F1", "A")),
        joint("M2", "revolute", ("F3", "D"), ("F1", "D")),
        joint("M3", "revolute", ("F4", "B"), ("F2", "B")),
        joint("M4", "revolute", ("F4", "C"), ("F3", "C")),
        joint("M6", "revolute", ("F5", "E"), ("F1", "E")),
        // written from parent to child: only moving the child's side reaches it
        joint("M7", "revolute", ("F5", "G"), ("F6", "G")),
    ]);
    let out = motion::solve_poses(&r.body, &r.asm, &[pose(&[("M4", 0.0), ("M7", 25.0)])]).unwrap();
    assert!(out[0].error.is_none(), "{:?} {:?}", out[0].error, out[0].mates);
    let got = revolutes(&r, &out[0].places);
    assert!(near(got[5].abs(), 25.0, 1e-6) && got[..5].iter().all(|v| v.abs() < 1e-6), "{got:?}");
}

/// Both parts of a driven joint held to the frame by a joint the motion does not disturb: the `a` side turns, whichever of the
/// two holding joints is listed first.
#[test]
fn the_side_that_moves_does_not_depend_on_the_order_of_the_mates() {
    let at = |z: f64| [0.0, 0.0, z];
    for kind in ["planar", "cylindrical"] {
        for x_first in [true, false] {
            let gx = joint("GX", kind, ("F2", "G"), ("F1", "G"));
            let gy = joint("GY", kind, ("F3", "H"), ("F1", "H"));
            let (first, second) = if x_first { (gx, gy) } else { (gy, gx) };
            let r = run(&[
                ins("F1", &jointed(10.0, &[("G", at(10.0), Z, X), ("H", at(20.0), Z, X)]), r#","fixed":true"#),
                ins("F2", &jointed(10.0, &[("A", at(0.0), Z, X), ("G", at(10.0), Z, X)]), ""),
                ins("F3", &jointed(5.0, &[("A", at(0.0), Z, X), ("H", at(20.0), Z, X)]), ""),
                joint("M1", "revolute", ("F2", "A"), ("F3", "A")),
                first,
                second,
            ]);
            let out = motion::solve_poses(&r.body, &r.asm, &[pose(&[("M1", 90.0)])]).unwrap();
            assert!(out[0].error.is_none(), "{kind} {x_first}: {:?} {:?}", out[0].error, out[0].mates);
            let q = Vec3::new(30.0, 4.0, 5.0);
            for (k, deg) in [(1, 90.0), (2, 0.0)] {
                let want = turned(r.asm.components[k].place.point(q), Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0), deg);
                let got = out[0].places[k].1.point(q);
                assert!(got.dist(want) < 1e-6, "{kind} {x_first}: part {k} {got:?} want {want:?}");
            }
        }
    }
}
