//! Motion studies: a linear `couple` whose follower is listed alone (its leader free) turns the leader to (follower - offset) /
//! ratio in every assembly, with or without a table couple, so the returned pose meets the couple; chains, a ratio of 0 and a
//! leader held by another drive; replies that never drive a follower alone are unchanged (golden hashes of whole replies).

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

use ck_json::Json;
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

/// The reply text without the poses' `values` (added after the goldens were taken; `motion_drive` checks them).
fn no_values(mut s: String) -> String {
    while let Some(a) = s.find(r#","values":{"#) {
        let b = a + s[a..].find('}').unwrap();
        s.replace_range(a..=b, "");
    }
    s
}
fn fnv(s: &str) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    for b in s.bytes() {
        h ^= b as u64;
        h = h.wrapping_mul(0x100000001b3);
    }
    h
}
fn poses_msg(poses: &[Vec<(&str, f64)>], extra: &str) -> Json {
    let ps: Vec<String> = poses.iter().map(|p| format!("{{{}}}", p.iter().map(|(k, v)| format!(r#""{k}":{v}"#)).collect::<Vec<_>>().join(","))).collect();
    ck_json::parse(&format!(r#"{{"poses":[{}]{extra}}}"#, ps.join(","))).unwrap()
}
fn deg_poses(id: &'static str, degs: impl Iterator<Item = f64>) -> Vec<Vec<(&'static str, f64)>> {
    degs.map(|d| vec![(id, d)]).collect()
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
fn place_of<'a>(p: &'a motion::Pose, id: &str) -> &'a Xf {
    &p.places.iter().find(|(c, _)| c == id).unwrap().1
}
fn wrap180(d: f64) -> f64 {
    let m = d.rem_euclid(360.0);
    if m > 180.0 {
        m - 360.0
    } else {
        m
    }
}
fn one(r: &Run, p: &[(&str, f64)]) -> motion::Pose {
    motion::solve_poses(&r.body, &r.asm, &[pose(p)]).unwrap().remove(0)
}
/// Every component of `a` placed as in `b`, within `tol` (rotation entries and mm).
fn same_places(a: &motion::Pose, b: &motion::Pose, tol: f64) -> Result<(), String> {
    for ((ia, xa), (ib, xb)) in a.places.iter().zip(&b.places) {
        assert_eq!(ia, ib);
        let d = xa.r.iter().zip(&xb.r).chain(xa.t.iter().zip(&xb.t)).map(|(p, q)| (p - q).abs()).fold(0.0f64, f64::max);
        if !(d <= tol) {
            return Err(format!("{ia} differs by {d}"));
        }
    }
    Ok(())
}
fn code(p: &motion::Pose) -> Option<&str> {
    p.error.as_ref().map(|e| e.0.as_str())
}

/// Two pins hinged to two fixed posts 30 apart: F5 turns F2, F6 turns F3; a third pin F9 on post F8 turns on F10.
fn couple_doc(follower_extra: &str, couples: &[String]) -> Vec<String> {
    let cyl = cylp(5.0, 20.0);
    let mut f = vec![
        ins("F1", &cyl, r#","fixed":true"#),
        ins("F4", &cyl, r#","fixed":true,"dx":30"#),
        ins("F2", &cyl, r#","dx":3,"dy":5,"dz":0"#),
        ins("F3", &cyl, r#","dx":33,"dy":2,"dz":0"#),
        mate("F5", "hinge", "F2.S.e1@F2.1", "F2.S.e1@F1.1", ""),
        mate("F6", "hinge", "F2.S.e1@F3.1", "F2.S.e1@F4.1", follower_extra),
        ins("F8", &cyl, r#","fixed":true,"dx":60"#),
        ins("F9", &cyl, r#","dx":63,"dy":4,"dz":0"#),
        mate("F10", "hinge", "F2.S.e1@F9.1", "F2.S.e1@F8.1", ""),
    ];
    f.extend(couples.iter().cloned());
    f
}
fn couple(id: &str, leader: &str, follower: &str, extra: &str) -> String {
    format!(r#"{{"type":"mate","id":"{id}","kind":"couple","leader":"{leader}","follower":"{follower}"{extra}}}"#)
}
/// A hinge (`F5`) leading a slot (`F8`) through a linear couple: a pin in a slot of a fixed box, its travel in mm per degree.
fn hinge_slot_doc() -> Vec<String> {
    let cyl = cylp(5.0, 20.0);
    vec![
        ins("F1", &cyl, r#","fixed":true"#),
        ins("F2", &cyl, r#","dx":3,"dy":5,"dz":0"#),
        ins("F3", &boxp(40.0, 20.0, 10.0), r#","fixed":true,"dx":60"#),
        ins("F4", &cylp(2.0, 10.0), r#","dx":65,"dy":3,"dz":4"#),
        mate("F5", "hinge", "F2.S.e1@F2.1", "F2.S.e1@F1.1", ""),
        mate("F8", "slot", "F2.S.e1@F4.1", "F2.S.e4@F3.1", r#","b2":"F2.S.e2@F3.1","min":-8,"max":8"#),
        couple("F9", "F5", "F8", r#","ratio":0.05,"offset":-1"#),
    ]
}
/// [`couple_doc`] with a gear F7 between the pins F2 and F3 (ratio 1.5): F5 leads F6 through the gear.
fn gear_doc(couples: &[String]) -> Vec<String> {
    let mut f = couple_doc("", &[]);
    f.push(mate("F7", "gear", "F2.S.e1@F2.1", "F2.S.e1@F3.1", r#","ratio":1.5"#));
    f.extend(couples.iter().cloned());
    f
}

// ------------------------------------------------------------------------------ the follower alone drives the leader

#[test]
fn a_linear_follower_listed_alone_turns_its_leader_as_driving_the_leader_would() {
    for (ratio, offset) in [(-0.5, 10.0), (2.0, 0.0), (0.25, -30.0), (-3.0, 45.0), (1.0, 0.0)] {
        let r = run(&couple_doc("", &[couple("F7", "F5", "F6", &format!(r#","ratio":{ratio},"offset":{offset}"#))]));
        for v in [0.0, 10.0, -37.5, 90.0, 179.0, 200.0, -250.0, 360.0, 725.0, 12.345] {
            let lead = (v - offset) / ratio;
            let p = one(&r, &[("F6", v)]);
            assert!(p.error.is_none(), "ratio {ratio} follower {v}: {:?} {:?}", p.error, p.conflict.as_ref().map(|c| &c.detail));
            assert!(near(wrap180(ang_y(place_of(&p, "F3")) - v), 0.0, 1e-6), "ratio {ratio}: follower at {} want {v}", ang_y(place_of(&p, "F3")));
            assert!(near(wrap180(ang_y(place_of(&p, "F2")) - lead), 0.0, 1e-6), "ratio {ratio} follower {v}: leader at {} want {lead}", ang_y(place_of(&p, "F2")));
            let q = one(&r, &[("F5", lead)]);
            assert!(q.error.is_none(), "{:?}", q.error);
            same_places(&p, &q, 1e-6).unwrap_or_else(|e| panic!("ratio {ratio} follower {v}: {e}"));
        }
        // one runner, poses out of order and an empty pose in between: each still meets the couple
        let vs = [30.0, -80.0, 400.0, 5.0];
        let mut poses: Vec<_> = vs.iter().map(|v| pose(&[("F6", *v)])).collect();
        poses.insert(2, vec![]);
        let ps = motion::solve_poses(&r.body, &r.asm, &poses).unwrap();
        for (k, v) in [(0, 30.0), (1, -80.0), (3, 400.0), (4, 5.0)] {
            assert!(ps[k].error.is_none());
            assert!(near(wrap180(ang_y(place_of(&ps[k], "F2")) - (v - offset) / ratio), 0.0, 1e-6), "ratio {ratio}, pose {k}");
        }
    }
}

#[test]
fn a_slot_follower_listed_alone_turns_its_hinge_leader() {
    let r = run(&hinge_slot_doc());
    for s in [-8.0, -5.5, -1.0, 0.0, 0.3, 2.0, 4.75, 8.0] {
        let lead = (s + 1.0) / 0.05;
        let p = one(&r, &[("F8", s)]);
        assert!(p.error.is_none(), "slot {s}: {:?}", p.error);
        assert!(near(wrap180(ang_y(place_of(&p, "F2")) - lead), 0.0, 1e-6), "slot {s}: leader at {} want {lead}", ang_y(place_of(&p, "F2")));
        let q = one(&r, &[("F5", lead)]);
        assert!(q.error.is_none(), "{:?}", q.error);
        same_places(&p, &q, 1e-6).unwrap_or_else(|e| panic!("slot {s}: {e}"));
    }
    // beyond the slot's range is still the slot's own limit
    assert_eq!(code(&one(&r, &[("F8", 9.0)])), Some("outOfRange"));
}

#[test]
fn a_sweep_of_the_follower_carries_the_leader() {
    let r = run(&couple_doc("", &[couple("F7", "F5", "F6", r#","ratio":-0.5,"offset":10"#)]));
    let o = motion::SweepOpts { contact: motion::ContactOpts::off(), steps: 30, ..motion::SweepOpts::default() };
    let s = motion::sweep(&r.body, &r.asm, "F6", 0.0, 90.0, &o).unwrap();
    assert!(matches!(s.stop, motion::StopReason::Range), "{:?}", s.stop);
    assert!(near(s.reached, 90.0, 1e-12));
    // a leader range stops a sweep of its follower
    let mut f = couple_doc("", &[couple("F7", "F5", "F6", r#","ratio":2"#)]);
    f[4] = mate("F5", "hinge", "F2.S.e1@F2.1", "F2.S.e1@F1.1", r#","min":-20,"max":20"#);
    let r = run(&f);
    assert_eq!(code(&one(&r, &[("F6", 30.0)])), None);
    let p = one(&r, &[("F6", 50.0)]);
    assert_eq!(code(&p), Some("outOfRange"));
    assert_eq!(p.error.as_ref().and_then(|e| e.1.as_deref()), Some("F5"));
    let s = motion::sweep(&r.body, &r.asm, "F6", 0.0, 100.0, &motion::SweepOpts { tol: 0.005, ..o }).unwrap();
    assert!(matches!(&s.stop, motion::StopReason::Limit(h) if h.mate == "F5" && h.bound == "max"), "{:?}", s.stop);
    assert!(near(s.reached, 40.0, 0.01), "{}", s.reached);
}

#[test]
fn a_chain_of_two_couples_is_driven_from_its_last_follower() {
    // F5 -> F6 (x2 + 5), F6 -> F10 (x -0.5 + 20); the couples are listed in both orders
    let c1 = couple("F11", "F5", "F6", r#","ratio":2,"offset":5"#);
    let c2 = couple("F12", "F6", "F10", r#","ratio":-0.5,"offset":20"#);
    for couples in [vec![c1.clone(), c2.clone()], vec![c2.clone(), c1.clone()]] {
        let r = run(&couple_doc("", &couples));
        for w in [0.0, 20.0, -45.0, 133.0, 300.0, -700.0] {
            let mid = (w - 20.0) / -0.5;
            let lead = (mid - 5.0) / 2.0;
            let p = one(&r, &[("F10", w)]);
            assert!(p.error.is_none(), "{w}: {:?}", p.error);
            assert!(near(wrap180(ang_y(place_of(&p, "F9")) - w), 0.0, 1e-6));
            assert!(near(wrap180(ang_y(place_of(&p, "F3")) - mid), 0.0, 1e-6), "{w}: middle {} want {mid}", ang_y(place_of(&p, "F3")));
            assert!(near(wrap180(ang_y(place_of(&p, "F2")) - lead), 0.0, 1e-6), "{w}: leader {} want {lead}", ang_y(place_of(&p, "F2")));
            same_places(&p, &one(&r, &[("F5", lead)]), 1e-6).unwrap();
            // from the middle: up to the leader and down to the last follower
            let p = one(&r, &[("F6", mid)]);
            assert!(p.error.is_none(), "{:?}", p.error);
            same_places(&p, &one(&r, &[("F5", lead)]), 1e-6).unwrap();
        }
        // the leader and the last follower set apart: refused
        let p = one(&r, &[("F5", 10.0), ("F10", 0.0)]);
        assert_eq!(code(&p), Some("mateConflict"));
    }
}

// ------------------------------------------------------------------------------ refusals

#[test]
fn a_ratio_zero_couple_driven_from_its_follower_is_refused_with_the_reason() {
    let r = run(&couple_doc("", &[couple("F7", "F5", "F6", r#","ratio":0,"offset":7"#)]));
    for v in [20.0, 7.0] {
        let p = one(&r, &[("F6", v)]);
        assert_eq!(code(&p), Some("coupleNotInvertible"), "{v}");
        assert_eq!(p.error.as_ref().and_then(|e| e.1.as_deref()), Some("F7"));
        let c = p.conflict.as_ref().expect("coupling named");
        assert_eq!(c.coupling, "F7");
        assert_eq!(c.mates, vec!["F5".to_string(), "F6".to_string()]);
        assert!(c.detail.contains("ratio 0"), "{}", c.detail);
    }
    // in the reply too
    let m = ck_json::parse(r#"{"poses":[{"F6":20},{"F5":30}],"contact":false}"#).unwrap();
    let rep = ck_json::to_string(&motion::reply(&r.body, &r.asm, &m));
    assert!(rep.contains(r#""coupling":"F7""#) && rep.contains("ratio 0"), "{rep}");
    // forward it still works: the follower sits at the offset
    let p = one(&r, &[("F5", 30.0)]);
    assert!(p.error.is_none());
    assert!(near(wrap180(ang_y(place_of(&p, "F3")) - 7.0), 0.0, 1e-6));
    // a sweep from the follower stops at once
    let s = motion::sweep(&r.body, &r.asm, "F6", 0.0, 10.0, &motion::SweepOpts { contact: motion::ContactOpts::off(), ..motion::SweepOpts::default() }).unwrap();
    assert!(!matches!(s.stop, motion::StopReason::Range), "{:?}", s.stop);
    assert_eq!(s.reached, 0.0);
}

#[test]
fn a_leader_held_by_another_drive_is_refused_when_the_values_disagree() {
    // F10 follows F6 (ratio 2, offset 10); F6's pin is also the follower of the gear F7 that F5 turns
    let r = run(&gear_doc(&[couple("F11", "F6", "F10", r#","ratio":2,"offset":10"#)]));
    // what the gear gives F6 for F5 at 30 (read from the solve, not assumed)
    let g = one(&r, &[("F5", 30.0)]);
    assert!(g.error.is_none(), "{:?}", g.error);
    let f6 = ang_y(place_of(&g, "F3"));
    // the gear turns F6, which the pose does not drive: the couple carries F10 with it (it stayed behind before)
    assert!(near(wrap180(ang_y(place_of(&g, "F9")) - (2.0 * f6 + 10.0)), 0.0, 1e-6), "{} {f6}", ang_y(place_of(&g, "F9")));
    // F10 set so the couple wants F6 elsewhere: refused, with the gear and both drives named
    let p = one(&r, &[("F5", 30.0), ("F10", 2.0 * (f6 + 25.0) + 10.0)]);
    assert_eq!(code(&p), Some("mateConflict"), "{:?}", p.error);
    let c = p.conflict.as_ref().expect("conflict named");
    assert!(!c.detail.is_empty() && c.mates.len() == 2, "{c:?}");
    // F10 set so the couple agrees with the gear: accepted, all three hold
    let p = one(&r, &[("F5", 30.0), ("F10", 2.0 * f6 + 10.0)]);
    assert!(p.error.is_none(), "{:?} {:?}", p.error, p.conflict.as_ref().map(|c| &c.detail));
    assert!(near(wrap180(ang_y(place_of(&p, "F3")) - f6), 0.0, 1e-6));
    assert!(near(wrap180(ang_y(place_of(&p, "F9")) - (2.0 * f6 + 10.0)), 0.0, 1e-6));
    // a leader set from both sides of a chain (F6 forward from F5, and from F10 through the inverse of F12): drive one side
    // only, refused naming the listed follower, whatever the order of the couples and whether or not the values agree
    let (c1, c2) = (couple("F11", "F5", "F6", r#","ratio":1,"offset":3"#), couple("F12", "F6", "F10", r#","ratio":2"#));
    for couples in [vec![c2.clone(), c1.clone()], vec![c1.clone(), c2.clone()]] {
        let r = run(&couple_doc("", &couples));
        for w in [40.0, 6.0] {
            let p = one(&r, &[("F10", w), ("F5", 0.0)]);
            assert_eq!(code(&p), Some("mateConflict"), "{w}: {:?}", p.error);
            assert_eq!(p.error.as_ref().and_then(|e| e.1.as_deref()), Some("F10"));
        }
    }
    // two followers of one leader listed together: the second follower is a second drive of the leader
    let r = run(&couple_doc("", &[couple("F11", "F5", "F6", r#","ratio":1"#), couple("F12", "F5", "F10", r#","ratio":2"#)]));
    let p = one(&r, &[("F6", 10.0), ("F10", 50.0)]);
    assert_eq!(code(&p), Some("mateConflict"), "{:?}", p.error);
    // one of them alone: the leader and the other follower take it
    let p = one(&r, &[("F10", 50.0)]);
    assert!(p.error.is_none(), "{:?}", p.error);
    assert!(near(wrap180(ang_y(place_of(&p, "F2")) - 25.0), 0.0, 1e-6));
    assert!(near(wrap180(ang_y(place_of(&p, "F3")) - 25.0), 0.0, 1e-6));
}

// ------------------------------------------------------------------------------ followers carried by a leader that a gear turns

/// [`couple_doc`] with a gear `F7` of `ratio` from F2 (driven by its hinge F5) to F3 (hinge F6), and `couples`.
fn gear_doc_ratio(ratio: f64, couples: &[String]) -> Vec<String> {
    let mut f = couple_doc("", &[]);
    f.push(mate("F7", "gear", "F2.S.e1@F2.1", "F2.S.e1@F3.1", &format!(r#","ratio":{ratio}"#)));
    f.extend(couples.iter().cloned());
    f
}
/// The last pose of `poses` (all solved).
fn last_of(r: &Run, poses: &[Vec<(&str, f64)>]) -> motion::Pose {
    let ps: Vec<_> = poses.iter().map(|p| pose(p)).collect();
    let mut out = motion::solve_poses(&r.body, &r.asm, &ps).unwrap();
    for (k, p) in out.iter().enumerate() {
        assert!(p.error.is_none(), "pose {k} {:?}: {:?} {:?}", poses[k], p.error, p.conflict.as_ref().map(|c| &c.detail));
    }
    out.pop().unwrap()
}
/// The turn of component `id` (degrees about +y, whole turns counted) along `F5` stepped from 0 to `to` by 5 degrees (the
/// gear is followed through small steps, independently of the couple carry).
fn stepped_turn(r: &Run, id: &str, to: f64) -> f64 {
    let n = (to.abs() / 5.0).ceil() as usize;
    let ps: Vec<_> = (0..=n).map(|k| pose(&[("F5", to * k as f64 / n as f64)])).collect();
    let out = motion::solve_poses(&r.body, &r.asm, &ps).unwrap();
    let mut acc = 0.0;
    let mut prev = ang_y(place_of(&out[0], id));
    for p in &out[1..] {
        assert!(p.error.is_none(), "{:?} {:?}", p.error, p.conflict.as_ref().map(|c| &c.detail));
        let a = ang_y(place_of(p, id));
        acc += wrap180(a - prev);
        prev = a;
    }
    ang_y(place_of(&out[0], id)) + acc
}

#[test]
fn a_leader_a_gear_turns_past_half_a_turn_in_one_pose_carries_its_follower_by_the_whole_turn() {
    for gear in [1.0, 1.5] {
        for (ratio, offset) in [(0.5, 0.0), (2.0, 0.0), (-0.5, 10.0), (1.5, -20.0)] {
            let r = run(&gear_doc_ratio(gear, &[couple("F11", "F6", "F10", &format!(r#","ratio":{ratio},"offset":{offset}"#))]));
            for to in [300.0, 340.0, -300.0, 700.0] {
                // the leader's real turn, followed through 5 degree steps of the gear
                let f6 = stepped_turn(&r, "F3", to);
                assert!(f6.abs() > 180.0, "{f6}");
                let want = ratio * f6 + offset;
                let one_go = last_of(&r, &[vec![("F5", 0.0)], vec![("F5", to)]]);
                let a = ang_y(place_of(&one_go, "F9"));
                assert!(near(wrap180(a - want), 0.0, 1e-6), "gear {gear} couple {ratio} to {to}: follower at {a}, want {want} (leader turned {f6})");
                // the same as reaching it in steps
                let steps = last_of(&r, &[vec![("F5", 0.0)], vec![("F5", to / 3.0)], vec![("F5", 2.0 * to / 3.0)], vec![("F5", to)]]);
                same_places(&one_go, &steps, 1e-6).unwrap_or_else(|e| panic!("gear {gear} couple {ratio} to {to}: {e}"));
                // and the next small step goes on from the whole turn
                let next = last_of(&r, &[vec![("F5", 0.0)], vec![("F5", to)], vec![("F5", to + 10.0)]]);
                let f6n = stepped_turn(&r, "F3", to + 10.0);
                assert!(near(wrap180(ang_y(place_of(&next, "F9")) - (ratio * f6n + offset)), 0.0, 1e-6), "gear {gear} couple {ratio} after {to}");
            }
        }
    }
}

/// [`gear_doc_ratio`] (ratio 1: F5 turns F2, the gear F7 turns F3, hinge F6) with a second gear `F12` of `ratio` between F3 and
/// F9 (hinge F10), and F10 leading a fourth pin F14 (hinge F15 on post F13) at 0.5.
fn two_gears_doc(ratio: f64) -> Vec<String> {
    let cyl = cylp(5.0, 20.0);
    let mut f = gear_doc_ratio(1.0, &[]);
    f.push(mate("F12", "gear", "F2.S.e1@F3.1", "F2.S.e1@F9.1", &format!(r#","ratio":{ratio}"#)));
    f.push(ins("F13", &cyl, r#","fixed":true,"dx":90"#));
    f.push(ins("F14", &cyl, r#","dx":93,"dy":3,"dz":0"#));
    f.push(mate("F15", "hinge", "F2.S.e1@F14.1", "F2.S.e1@F13.1", ""));
    f.push(couple("F16", "F10", "F15", r#","ratio":0.5,"offset":0"#));
    f
}

#[test]
fn a_leader_at_the_end_of_two_gears_carries_its_follower_by_the_whole_turn() {
    // ratio 0.5: F9 turns twice as far as F3, which the gear places from F3 within a turn uniquely
    let r = run(&two_gears_doc(0.5));
    for to in [250.0, -340.0] {
        let f10 = stepped_turn(&r, "F9", to);
        assert!(f10.abs() > 360.0, "{f10}");
        let p = last_of(&r, &[vec![("F5", 0.0)], vec![("F5", to)]]);
        let a = ang_y(place_of(&p, "F14"));
        assert!(near(wrap180(a - 0.5 * f10), 0.0, 1e-6), "to {to}: follower at {a}, want {} (leader turned {f10})", 0.5 * f10);
    }
    // ratio 2: F9 turns half as far, and the gear places it from F3 known only within a turn, so one large step leaves F9 half a
    // turn from where steps take it; the couple's leader is then not where its whole turns say: refused naming the couple, not
    // returned with the follower off
    let r = run(&two_gears_doc(2.0));
    for to in [250.0, -340.0] {
        let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F5", 0.0)]), pose(&[("F5", to)])]).unwrap();
        assert!(ps[0].error.is_none());
        assert_eq!(ps[1].error.as_ref().map(|e| (e.0.as_str(), e.1.as_deref())), Some(("mateConflict", Some("F16"))), "to {to}");
        assert_eq!(ps[1].conflict.as_ref().map(|c| c.coupling.as_str()), Some("F16"));
    }
}

/// Each target of `drv` solved in one pose from rest against the same target reached in steps of at most `step` (all of which
/// solve): either solved and placed as the steps place it (within `tol`), or refused naming a couple; never solved and placed
/// differently. Returns how many were solved.
fn one_go_agrees_with_steps(r: &Run, drv: &str, targets: &[f64], step: f64, tol: f64) -> usize {
    let mut solved = 0;
    for &to in targets {
        let n = (to.abs() / step).ceil().max(1.0) as usize;
        let steps: Vec<_> = (0..=n).map(|k| pose(&[(drv, to * k as f64 / n as f64)])).collect();
        let st = motion::solve_poses(&r.body, &r.asm, &steps).unwrap();
        let truth = st.last().unwrap();
        let one = motion::solve_poses(&r.body, &r.asm, &[pose(&[(drv, 0.0)]), pose(&[(drv, to)])]).unwrap();
        match &one[1].error {
            None => {
                for (k, p) in st.iter().enumerate() {
                    assert!(p.error.is_none(), "{drv} {to}: solved in one pose, refused at step {k}: {:?}", p.error);
                }
                same_places(&one[1], truth, tol).unwrap_or_else(|e| panic!("{drv} {to}: one pose against steps: {e}"));
                solved += 1;
            }
            Some(e) => {
                assert_eq!(e.0, "mateConflict", "{drv} {to}: {e:?}");
                assert!(one[1].conflict.as_ref().is_some_and(|c| !c.coupling.is_empty()), "{drv} {to}: no couple named");
            }
        }
    }
    solved
}
/// Two gears below a gear's own drive: [`couple_doc`] with gear `F7` (`g1`) from F2 to F3, driven by its own drive, a second gear
/// `F12` (`g2`) between F3 and F9 (hinge F10), and F10 leading `follower`: "hinge" (F15 on a fourth pin, at 0.5), "hinge1" (at
/// 1), "slot" (a pin in a slot F32, 0.01 mm per degree), or nothing.
fn own_drive_doc(g1: f64, g2: f64, follower: &str) -> Vec<String> {
    let cyl = cylp(5.0, 20.0);
    let mut f = gear_doc_ratio(g1, &[]);
    f.push(mate("F12", "gear", "F2.S.e1@F3.1", "F2.S.e1@F9.1", &format!(r#","ratio":{g2}"#)));
    match follower {
        "hinge" | "hinge1" => {
            f.push(ins("F13", &cyl, r#","fixed":true,"dx":90"#));
            f.push(ins("F14", &cyl, r#","dx":93,"dy":3,"dz":0"#));
            f.push(mate("F15", "hinge", "F2.S.e1@F14.1", "F2.S.e1@F13.1", ""));
            let ratio = if follower == "hinge" { 0.5 } else { 1.0 };
            f.push(couple("F16", "F10", "F15", &format!(r#","ratio":{ratio},"offset":0"#)));
        }
        "slot" => {
            f.push(ins("F30", &boxp(40.0, 20.0, 10.0), r#","fixed":true,"dx":150"#));
            f.push(ins("F31", &cylp(2.0, 10.0), r#","dx":155,"dy":3,"dz":4"#));
            f.push(mate("F32", "slot", "F2.S.e1@F31.1", "F2.S.e4@F30.1", r#","b2":"F2.S.e2@F30.1","min":-8,"max":8"#));
            f.push(couple("F16", "F10", "F32", r#","ratio":0.01,"offset":0"#));
        }
        _ => {}
    }
    f
}

#[test]
fn a_leader_two_gears_below_a_gear_drive_of_its_own_carries_its_follower_by_the_whole_turn() {
    // the gear's own drive F7 turns both its wheels by a known amount, so the wheels below it are followed as from a hinge drive
    // (the second gear multiplies F3's turn by 4 or 8: F7 at 40 turns F10 320 degrees)
    let cases: [(f64, f64, &str, Vec<f64>); 6] = [
        (0.5, 0.25, "hinge", vec![20.0, 40.0, 44.0, 44.95, 45.5, -44.95]),
        (0.5, 0.25, "slot", vec![20.0, 44.95, -44.95]),
        (0.5, 0.25, "hinge1", vec![44.95]),
        (0.5, 0.125, "hinge", vec![22.0, 30.0, 44.95]),
        (1.0, 0.25, "hinge", vec![89.9, 60.0]),
        (1.5, 0.25, "hinge", vec![89.9]),
    ];
    for (g1, g2, fol, targets) in cases {
        let r = run(&own_drive_doc(g1, g2, fol));
        let n = one_go_agrees_with_steps(&r, "F7", &targets, 1.0, 1e-9);
        assert_eq!(n, targets.len(), "gear {g1} / {g2} {fol}: every target solves as the steps do");
    }
    // F7 = 40 (the reviewer's case): F10 at 320 and F15 at 160, as the closed form gives
    let r = run(&own_drive_doc(0.5, 0.25, "hinge"));
    let p = last_of(&r, &[vec![("F7", 0.0)], vec![("F7", 40.0)]]);
    let f10 = stepped_turn_of(&r, "F7", "F9", 40.0, 1.0);
    assert!(near(f10.abs(), 320.0, 1e-6), "{f10}");
    assert!(near(wrap180(ang_y(place_of(&p, "F14")) - 0.5 * f10), 0.0, 1e-6));
    // every F7 from 1 to 180 in one pose from rest, against the same pose in a 1-degree study
    let steps: Vec<_> = (0..=180).map(|k| pose(&[("F7", k as f64)])).collect();
    let st = motion::solve_poses(&r.body, &r.asm, &steps).unwrap();
    for t in 1..=180 {
        let one = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F7", 0.0)]), pose(&[("F7", t as f64)])]).unwrap();
        match &one[1].error {
            None => {
                assert!(st[t].error.is_none(), "F7 {t}: the study refused it");
                same_places(&one[1], &st[t], 1e-9).unwrap_or_else(|e| panic!("F7 {t}: {e}"));
            }
            Some(e) => assert_eq!((e.0.as_str(), one[1].conflict.as_ref().map(|c| c.coupling.as_str())), ("mateConflict", Some("F16")), "F7 {t}"),
        }
    }
    // the gear's own drive with no couple, and with a whole-number couple: never refused
    for (g1, fol) in [(0.5, ""), (1.5, ""), (0.5, "hinge1")] {
        let r = run(&own_drive_doc(g1, 0.25, fol));
        for to in [44.95, 91.0, 136.0, 300.0, 1000.0] {
            let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F7", 0.0)]), pose(&[("F7", to)])]).unwrap();
            assert!(ps.iter().all(|p| p.error.is_none()), "gear {g1} {fol} F7 {to}: {:?}", ps[1].error);
        }
    }
}
/// The turn of component `id` (degrees about +y, whole turns counted) along `drv` stepped from 0 to `to` by at most `step`.
fn stepped_turn_of(r: &Run, drv: &str, id: &str, to: f64, step: f64) -> f64 {
    let n = (to.abs() / step).ceil() as usize;
    let ps: Vec<_> = (0..=n).map(|k| pose(&[(drv, to * k as f64 / n as f64)])).collect();
    let out = motion::solve_poses(&r.body, &r.asm, &ps).unwrap();
    let mut acc = ang_y(place_of(&out[0], id));
    for w in out.windows(2) {
        assert!(w[1].error.is_none(), "{:?}", w[1].error);
        acc += wrap180(ang_y(place_of(&w[1], id)) - ang_y(place_of(&w[0], id)));
    }
    acc
}

#[test]
fn a_leader_geared_to_a_part_on_a_moving_part_is_refused_once_anything_moves() {
    // the second pin's post F4 is not fixed but turns on its own hinge F20 about the first post's axis (a part on a moving part):
    // the turn of the pin geared to it is not followed, so a couple that depends on whole turns is refused whenever the pose
    // moves anything; a pose that moves nothing solves
    let mut f = couple_doc("", &[]);
    let k = f.iter().position(|x| x.contains(r#""id":"F4""#)).unwrap();
    f[k] = ins("F4", &cylp(5.0, 20.0), r#","dx":30"#);
    f.push(ins("F19", &cylp(5.0, 20.0), r#","fixed":true,"dx":30,"dz":40"#));
    f.push(mate("F20", "hinge", "F2.S.e1@F4.1", "F2.S.e1@F19.1", ""));
    f.push(mate("F7", "gear", "F2.S.e1@F2.1", "F2.S.e1@F3.1", r#","ratio":1.5"#));
    f.push(couple("F11", "F6", "F10", r#","ratio":0.5"#));
    let r = run(&f);
    assert_eq!(one_go_agrees_with_steps(&r, "F5", &[10.0, 40.0, 100.0, 300.0], 1.0, 1e-9), 0);
    let p = one(&r, &[]);
    assert!(p.error.is_none(), "{:?} {:?}", p.error, p.conflict.as_ref().map(|c| &c.detail));
}

#[test]
fn a_chain_with_both_links_off_at_rest_is_carried_in_its_order() {
    // F5 -> F6 (x2 + 5), F6 -> F10 (x -0.5 + 20): at rest all three sit at 0, where the chain wants F6 at 5 and F10 at 17.5
    let c1 = couple("F11", "F5", "F6", r#","ratio":2,"offset":5"#);
    let c2 = couple("F12", "F6", "F10", r#","ratio":-0.5,"offset":20"#);
    for couples in [vec![c1.clone(), c2.clone()], vec![c2.clone(), c1.clone()]] {
        let r = run(&couple_doc("", &couples));
        let empty = one(&r, &[]);
        assert!(empty.error.is_none(), "{:?} {:?}", empty.error, empty.conflict.as_ref().map(|c| &c.detail));
        assert!(near(wrap180(ang_y(place_of(&empty, "F2"))), 0.0, 1e-9));
        assert!(near(wrap180(ang_y(place_of(&empty, "F3")) - 5.0), 0.0, 1e-6), "{}", ang_y(place_of(&empty, "F3")));
        assert!(near(wrap180(ang_y(place_of(&empty, "F9")) - 17.5), 0.0, 1e-6), "{}", ang_y(place_of(&empty, "F9")));
        // as driving the leader where it is
        same_places(&empty, &one(&r, &[("F5", 0.0)]), 1e-9).unwrap();
    }
    // only the second link off: F6 stays, F10 is carried
    let r = run(&couple_doc("", &[couple("F11", "F5", "F6", r#","ratio":2"#), couple("F12", "F6", "F10", r#","ratio":-0.5,"offset":20"#)]));
    let empty = one(&r, &[]);
    assert!(empty.error.is_none(), "{:?}", empty.error);
    assert!(near(wrap180(ang_y(place_of(&empty, "F3"))), 0.0, 1e-9));
    assert!(near(wrap180(ang_y(place_of(&empty, "F9")) - 20.0), 0.0, 1e-6));
    same_places(&empty, &one(&r, &[("F5", 0.0)]), 1e-9).unwrap();
}

/// A pins-on-posts scene with a gear of `gear` from F2 (driven by F5) to F3 (hinge F6), a table couple `F11` from F6 to F10 with
/// the rows 0/0, 90/45, 180/90, 270/45, 360/0 (`period` added to it) and a witness couple `F16` F6 -> F15 at 0.25 on a fourth pin.
fn table_gear_doc(gear: f64, period: &str) -> Vec<String> {
    let cyl = cylp(5.0, 20.0);
    let mut f = gear_doc_ratio(gear, &[]);
    f.push(ins("F13", &cyl, r#","fixed":true,"dx":90"#));
    f.push(ins("F14", &cyl, r#","dx":93,"dy":3,"dz":0"#));
    f.push(mate("F15", "hinge", "F2.S.e1@F14.1", "F2.S.e1@F13.1", ""));
    f.push(couple("F11", "F6", "F10", &format!(r#","table":[[0,0],[90,45],[180,90],[270,45],[360,0]]{period}"#)));
    f.push(couple("F16", "F6", "F15", r#","ratio":0.25,"offset":0"#));
    f
}
/// Each pose of `path` (F5 values) solved in one runner against driving F6 straight to its value (F5's turn through the gear,
/// whole turns counted, `per` degrees of F6 per degree of F5): the same refusal, or the same places.
fn table_path_agrees(r: &Run, per: f64, path: &[f64]) -> Vec<Option<String>> {
    let ps: Vec<_> = path.iter().map(|v| pose(&[("F5", *v)])).collect();
    let out = motion::solve_poses(&r.body, &r.asm, &ps).unwrap();
    let mut codes = vec![];
    for (v, p) in path.iter().zip(&out) {
        let f6 = per * v;
        let d = one(r, &[("F6", f6)]);
        assert_eq!(code(p), code(&d), "F5 {v} (F6 {f6}): carried {:?} {:?}, driven {:?}", p.error, p.conflict.as_ref().map(|c| &c.detail), d.error);
        if p.error.is_none() {
            // (F3, F9 and F14: F2 is placed by the gear from F6's side, which knows F6 only within a turn when F6 is driven)
            for id in ["F3", "F9", "F14"] {
                let (a, b) = (ang_y(place_of(p, id)), ang_y(place_of(&d, id)));
                assert!(near(wrap180(a - b), 0.0, 1e-6), "F5 {v} (F6 {f6}): {id} at {a}, driven {b}");
            }
        } else {
            assert_eq!(p.error.as_ref().and_then(|e| e.1.as_deref()), Some("F11"), "F5 {v}");
            assert_eq!(p.conflict.as_ref().map(|c| c.coupling.as_str()), Some("F11"));
        }
        codes.push(code(p).map(str::to_string));
    }
    codes
}
/// F6's turn per degree of F5 through the gear (read from a small pose).
fn gear_per(r: &Run) -> f64 {
    // (one of +-10 keeps F6 inside the table's rows)
    let (v, p) = [10.0, -10.0].into_iter().map(|v| (v, one(r, &[("F5", v)]))).find(|(_, p)| p.error.is_none()).expect("a small pose solves");
    ang_y(place_of(&p, "F3")) / v
}

#[test]
fn a_leader_turned_outside_the_rows_of_a_table_is_refused_as_driving_it_there_is() {
    let r = run(&table_gear_doc(1.5, ""));
    let per = gear_per(&r);
    assert!(near(per.abs(), 1.0 / 1.5, 1e-9), "{per}");
    let per = per.signum() / 1.5;
    // the F5 path for F6 values
    let path = |f6: &[f64]| f6.iter().map(|v| v / per).collect::<Vec<_>>();
    let outside = Some("outOfRange".to_string());
    // F6 at 240 then 360 (the last row, reached as a sum of turns): solved, as driving F6 there
    assert_eq!(table_path_agrees(&r, per, &path(&[0.0, 240.0, 360.0])), vec![None, None, None]);
    assert_eq!(table_path_agrees(&r, per, &path(&[0.0, 360.0])), vec![None, None]);
    // F6 below the first row: refused outOfRange naming the table couple, each pose
    let codes = table_path_agrees(&r, per, &path(&[0.0, -120.0, -240.0, -360.0]));
    assert_eq!(codes, vec![None, outside.clone(), outside.clone(), outside.clone()]);
    // past the last row by more than a hair: refused
    assert_eq!(table_path_agrees(&r, per, &path(&[0.0, 400.0])), vec![None, outside.clone()]);
    // a hair past either end row: that row's value
    for (f6, row) in [(360.0 + 1e-10, 360.0), (-1e-10, 0.0)] {
        let (a, b) = (one(&r, &[("F6", f6)]), one(&r, &[("F6", row)]));
        assert!(a.error.is_none(), "{f6}: {:?}", a.error);
        same_places(&a, &b, 1e-9).unwrap();
    }
    assert_eq!(code(&one(&r, &[("F6", 360.001)])), Some("outOfRange"));
    // a table with a period: every value has a row, as driving it there
    let r = run(&table_gear_doc(1.5, r#","period":360"#));
    for p in [vec![0.0, 180.0, 360.0, 540.0], vec![0.0, -540.0], vec![0.0, 700.0, -300.0]] {
        assert!(table_path_agrees(&r, per, &p).iter().all(Option::is_none), "{p:?}");
    }
}

#[test]
fn a_geared_leader_the_parts_put_off_its_whole_turn_is_refused_in_small_steps_too() {
    // two gears, the second of 0.75: the gear places F9 from F3 known only within a turn, so past F3's half turn F9 sits a
    // third of a turn from where F5 / 0.75 puts it, in small steps as in one; every pose is either refused naming the couple or
    // has F10 at F5 / 0.75 and F15 at half of it
    let r = run(&two_gears_doc(0.75));
    for path in [vec![0.0, 60.333, 120.667, 181.0], vec![0.0, 83.333, 166.667, 250.0], vec![0.0, 181.0], vec![0.0, 250.0]] {
        let ps: Vec<_> = path.iter().map(|v| pose(&[("F5", *v)])).collect();
        let out = motion::solve_poses(&r.body, &r.asm, &ps).unwrap();
        for (v, p) in path.iter().zip(&out) {
            match &p.error {
                None => {
                    let f10 = v / 0.75;
                    assert!(near(wrap180(ang_y(place_of(p, "F9")) - f10), 0.0, 1e-6), "{path:?} at {v}: F10 at {} want {f10}", ang_y(place_of(p, "F9")));
                    assert!(near(wrap180(ang_y(place_of(p, "F14")) - 0.5 * f10), 0.0, 1e-6), "{path:?} at {v}");
                }
                Some(e) => {
                    assert_eq!((e.0.as_str(), e.1.as_deref()), ("mateConflict", Some("F16")), "{path:?} at {v}");
                    assert!(p.conflict.as_ref().is_some_and(|c| c.coupling == "F16"));
                }
            }
        }
        // the last pose of each path is past F3's half turn, where the gear puts F9 off: refused
        assert!(out.last().unwrap().error.is_some(), "{path:?}");
    }
}

// ------------------------------------------------------------------------------ replies that never met the unmet case

/// Whole replies that do not drive a follower alone, as (name, reply text): forward chains, fan-out, ratio 0 forward, both
/// sides listed, a couple next to a gear, a slot leading a hinge.
fn golden_cases() -> Vec<(&'static str, String)> {
    let mut out = vec![];
    let rep = |r: &Run, m: Json| no_values(ck_json::to_string(&motion::reply(&r.body, &r.asm, &m)));
    let sw = |r: &Run, m: &str| ck_json::to_string(&motion::sweep_reply(&r.body, &r.asm, &ck_json::parse(m).unwrap()));
    let off = r#","contact":false"#;
    let chain = run(&couple_doc("", &[couple("F11", "F5", "F6", r#","ratio":2,"offset":5"#), couple("F12", "F6", "F10", r#","ratio":-0.5,"offset":20"#)]));
    out.push(("chain forward", rep(&chain, poses_msg(&deg_poses("F5", [0.0, 15.0, -70.0, 190.0, 400.0].into_iter()), off))));
    out.push(("chain sweep", sw(&chain, r#"{"driver":"F5","to":200,"steps":20,"contact":false}"#)));
    out.push(("chain both ends listed", rep(&chain, poses_msg(&[vec![("F5", 10.0), ("F10", 0.0)], vec![("F5", 10.0), ("F6", 25.0)], vec![]], off))));
    let fan = run(&couple_doc("", &[couple("F11", "F5", "F6", r#","ratio":-1"#), couple("F12", "F5", "F10", r#","ratio":0.5,"offset":-15"#)]));
    out.push(("fan forward", rep(&fan, poses_msg(&deg_poses("F5", [0.0, 60.0, -120.0, 359.0].into_iter()), off))));
    out.push(("fan sweep contact", sw(&fan, r#"{"driver":"F5","to":-90,"steps":9}"#)));
    let zero = run(&couple_doc("", &[couple("F11", "F5", "F6", r#","ratio":0,"offset":7"#)]));
    out.push(("ratio 0 forward", rep(&zero, poses_msg(&deg_poses("F5", [0.0, 30.0, -200.0].into_iter()), off))));
    let gear = run(&gear_doc(&[couple("F11", "F6", "F10", r#","ratio":2,"offset":10"#)]));
    out.push(("gear then couple", rep(&gear, poses_msg(&deg_poses("F5", [0.0, 30.0, 95.0, -400.0].into_iter()), off))));
    out.push(("gear then couple sweep", sw(&gear, r#"{"driver":"F5","to":120,"steps":12,"contact":false}"#)));
    let r = run(&hinge_slot_doc());
    out.push(("hinge to slot both listed", rep(&r, poses_msg(&[vec![("F5", 30.0), ("F8", 0.5)], vec![("F5", 40.0)]], off))));
    out
}

/// FNV-1a 64 of each reply (same order as [`golden_cases`]), taken on the build machine at the base b10883cd, before linear couples
/// in assemblies without a table couple were inverted and checked.
const GOLDEN: &[u64] = &[
    0x8c344ce88a9fe8fa,
    0x3f06784705024590,
    // (the empty pose: F5, F6 and F10 rest at 0, where the chain wants F6 at 5 (2 x 0 + 5) and F10 at 17.5 (-0.5 x 5 + 20); both
    // links are now carried in the chain's order and the pose solves with F6 at 5 and F10 at 17.5, as {"F5": 0} does; before
    // it was refused)
    0xf8da52377fb4b113,
    0x32109a5c0b7cf57f,
    0xcc9a9e7fe90ba25c,
    0x52b784298ee7d3ae,
    // (the gear turns F6, the leader of F11: F10 is carried with it, where it stayed behind before; at F5 = 0 too, where F10 rests
    // at 0 and the couple wants 10. F5 at -400: F6 at -93.33 and F10 at -176.67 as before; F6's value now counts the whole turns
    // the gear gave it (266.67), which changes F10's value in the last bits only, 2 x 266.67 + 10 being a whole turn away)
    0xb8cc1e08c72ab5c6,
    0xb8129803c5040bd2,
    0x94920cab2bfe6309,
];

#[test]
fn replies_that_never_drive_a_follower_alone_are_unchanged() {
    let cases = golden_cases();
    let got: Vec<u64> = cases.iter().map(|(_, s)| fnv(s)).collect();
    if std::env::var("CK_PRINT_GOLDEN").is_ok() || got.as_slice() != GOLDEN {
        for ((name, s), h) in cases.iter().zip(&got) {
            println!("GOLDEN {name}: 0x{h:016x} {}", &s[..s.len().min(600)]);
        }
    }
    assert_eq!(got.as_slice(), GOLDEN);
}

#[test]
fn a_leader_geared_through_a_wheel_on_a_moving_part_never_comes_back_off() {
    // [`two_gears_doc`] with the middle wheel's post F4 hinged (F20) to a fixed post instead of fixed: the leader F10 sits on a
    // fixed post but is turned through a wheel on a moving part, which is not followed; never solved off
    let mut f = two_gears_doc(0.5);
    let k = f.iter().position(|x| x.contains(r#""id":"F4""#)).unwrap();
    f[k] = ins("F4", &cylp(5.0, 20.0), r#","dx":30"#);
    f.push(ins("F19", &cylp(5.0, 20.0), r#","fixed":true,"dx":30,"dz":40"#));
    f.push(mate("F20", "hinge", "F2.S.e1@F4.1", "F2.S.e1@F19.1", ""));
    let r = run(&f);
    one_go_agrees_with_steps(&r, "F5", &[10.0, 40.0, 100.0, 200.0, 300.0], 1.0, 1e-9);
}
