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

// ------------------------------------------------------------------------------ replies that never met the unmet case

/// Whole replies that do not drive a follower alone, as (name, reply text): forward chains, fan-out, ratio 0 forward, both
/// sides listed, a couple next to a gear, a slot leading a hinge.
fn golden_cases() -> Vec<(&'static str, String)> {
    let mut out = vec![];
    let rep = |r: &Run, m: Json| ck_json::to_string(&motion::reply(&r.body, &r.asm, &m));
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
    0x23ca2fb3bd895884,
    0x32109a5c0b7cf57f,
    0xcc9a9e7fe90ba25c,
    0x52b784298ee7d3ae,
    0x17df523d27f15058,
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
