//! Motion studies: a gear, rackPinion or screw whose FOLLOWER side is driven (its own hinge or slot) turns the driver from the
//! follower instead of fighting the drive; both sides held at values the coupling cannot join is refused with both drives named;
//! poses that never hold the follower give the same replies as before (golden hashes of whole replies).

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

fn run_text(text: &str) -> Run {
    let part = Part::parse(text).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(r.errors.is_empty(), "{:?}", r.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    Run { body: ex.brep.body.clone().unwrap(), asm: ex.brep.asm.clone() }
}
fn run(features: &[String]) -> Run {
    run_text(&format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(",")))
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

const GEAR_TRAIN: &str = include_str!("fixtures/assembly-gear-train.ckpart");

/// Two pins hinged to two fixed posts 30 apart, a gear between the pins: F5 turns the driver F2, F6 the follower F3.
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

/// A pin in a slot (F3 slides it along z); the pin is the rack of a rackPinion with a pinion F6 on a fixed post F5, joined by
/// `pinion` ("hinge": the runner turns the pinion's hinge from the slide; "concentric": the pinion has no driver of its own).
fn slide_rack(pinion: &str) -> Vec<String> {
    let rail = r#"{"format":"ck-part","version":1,"features":[
{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":60,"y":0},{"id":"p3","x":60,"y":30},{"id":"p4","x":0,"y":30}],
"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10},
{"type":"sketch","id":"F3","plane":{"kind":"std","id":"top"},"points":[{"id":"q1","x":25,"y":5},{"id":"q2","x":35,"y":5},{"id":"q3","x":35,"y":25},{"id":"q4","x":25,"y":25}],
"entities":[{"type":"line","id":"e1","p1":"q1","p2":"q2"},{"type":"line","id":"e2","p1":"q2","p2":"q3"},{"type":"line","id":"e3","p1":"q3","p2":"q4"},{"type":"line","id":"e4","p1":"q4","p2":"q1"}],"constraints":[]},
{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"throughBoth","depth":10}]}"#;
    let pin = cylp(2.0, 10.0);
    let post = cylp(5.0, 20.0);
    vec![
        ins("F1", rail, r#","fixed":true"#),
        ins("F2", &pin, r#","dx":30,"dy":0,"dz":-15"#),
        mate("F3", "slot", "F2.S.e1@F2.1", "F4.S.e4@F1.1", r#","b2":"F4.S.e2@F1.1""#),
        ins("F5", &post, r#","fixed":true,"dx":0,"dy":0,"dz":0"#),
        ins("F6", &post, r#","dx":0,"dy":0,"dz":0"#),
        mate("F7", pinion, "F2.S.e1@F6.1", "F2.S.e1@F5.1", ""),
        mate("F8", "rackPinion", "F2.S.e1@F6.1", "F2.C0@F2.1", r#","radius":5,"dir":[0,0,1]"#),
    ]
}

/// A screw F2 on a hinge F4 and a nut F3 riding it (screw F5, pitch 2).
fn screw_doc() -> Vec<String> {
    let cyl = cylp(5.0, 20.0);
    vec![
        ins("F1", &cyl, r#","fixed":true"#),
        ins("F2", &cyl, r#","dx":0,"dy":30,"dz":0"#),
        ins("F3", &cyl, r#","dx":50,"dy":0,"dz":9"#),
        mate("F4", "hinge", "F2.S.e1@F2.1", "F2.S.e1@F1.1", r#","a2":"F2.C0@F2.1","b2":"F2.C1@F1.1""#),
        mate("F5", "screw", "F2.S.e1@F2.1", "F2.S.e1@F3.1", r#","pitch":2"#),
    ]
}

// ------------------------------------------------------------------------------ unchanged replies (golden)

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

/// Whole `solvePoses` / `sweepDriver` replies of cases that drive the leading side of a coupling (or nothing held against it),
/// as (name, reply text).
fn golden_cases() -> Vec<(&'static str, String)> {
    let mut out = vec![];
    let gt = run_text(GEAR_TRAIN);
    let rep = |r: &Run, m: Json| no_values(ck_json::to_string(&motion::reply(&r.body, &r.asm, &m)));
    let sw = |r: &Run, m: &str| ck_json::to_string(&motion::sweep_reply(&r.body, &r.asm, &ck_json::parse(m).unwrap()));
    out.push(("train gear drive", rep(&gt, poses_msg(&deg_poses("F6", [0.0, 90.0, 360.0, -45.0, 725.0].into_iter()), ""))));
    out.push(("train driver hinge", rep(&gt, poses_msg(&deg_poses("F4", [30.0, 200.0, -400.0].into_iter()), r#","contact":false"#))));
    out.push(("train sweep F4", sw(&gt, r#"{"driver":"F4","to":90,"steps":40}"#)));
    out.push(("train sweep gear", sw(&gt, r#"{"driver":"F6","to":180,"steps":20,"contact":false}"#)));
    for extra in [r#","ratio":1.5"#, r#","ratio":1.5,"flip":true"#, r#","ratio":2"#] {
        let r = run(&gear_doc(extra));
        out.push(("gear doc driver", rep(&r, poses_msg(&deg_poses("F5", (0..=36).map(|i| i as f64 * 30.0)), r#","contact":false"#))));
        out.push(("gear doc unlisted", rep(&r, poses_msg(&[vec![], vec![("F5", 50.0)], vec![]], r#","contact":false"#))));
    }
    let r = run(&rack_doc());
    out.push(("rack pinion hinge", rep(&r, poses_msg(&deg_poses("F4", [90.0, 170.0, 190.0, 350.0, 450.0, 720.0, -190.0].into_iter()), r#","contact":false"#))));
    let r = run(&slide_rack("hinge"));
    out.push(("rack from slide", rep(&r, poses_msg(&deg_poses("F3", [0.0, 4.0, 8.0, -4.0, 1.0].into_iter()), r#","contact":false"#))));
    let r = run(&screw_doc());
    out.push(("screw drive", rep(&r, poses_msg(&[vec![("F5", 90.0)], vec![("F5", 720.0)], vec![("F4", 30.0), ("F5", 90.0)], vec![("F4", 45.0)]], r#","contact":false"#))));
    out
}

/// FNV-1a 64 of each reply, from the code before the follower-drive change (same order as [`golden_cases`]), taken on the build machine
/// (glibc libm; a libm that rounds trig differently in the last bit would change the printed floats, not the poses).
const GOLDEN: &[u64] = &[
    0xb7992cd93860becf,
    0x27146962543ddc85,
    0x3dd0ad0043fae480,
    0xfc0521703402ba5a,
    0x6be3fa25c032ffdf,
    0x367c8a36aabd6f44,
    0x6cebe72ecfc3c6f7,
    0x27f28c350645b1a1,
    0xa42582ac1ea60a06,
    0x52d72d7fd2ec752f,
    0x96305913fe2abe7f,
    0x45cf81ff56543c79,
    0x14af32e3299971d8,
];

#[test]
fn replies_that_never_hold_a_follower_are_unchanged() {
    let cases = golden_cases();
    let got: Vec<u64> = cases.iter().map(|(_, s)| fnv(s)).collect();
    if std::env::var("CK_PRINT_GOLDEN").is_ok() || got.as_slice() != GOLDEN {
        for ((name, s), h) in cases.iter().zip(&got) {
            println!("GOLDEN {name}: 0x{h:016x} {}", &s[..s.len().min(400)]);
        }
    }
    assert_eq!(got.as_slice(), GOLDEN);
}

// ------------------------------------------------------------------------------ driving the follower side

/// Closed form of the gear doc: follower turn = sign x driver turn / ratio (sign -1 without flip): the driver for a follower angle.
fn driver_for(follower: f64, ratio: f64, flip: bool) -> f64 {
    follower * ratio * if flip { 1.0 } else { -1.0 }
}

#[test]
fn a_gear_driven_from_its_follower_turns_the_driver_by_the_ratio() {
    for (ratio, flip) in [(1.5, false), (1.5, true), (2.0, false), (0.75, false)] {
        let extra = format!(r#","ratio":{ratio}{}"#, if flip { r#","flip":true"# } else { "" });
        let r = run(&gear_doc(&extra));
        // past several of the driver's turns, both ways, out of order
        let degs = [0.0, 30.0, 90.0, 170.0, 200.0, 400.0, 725.0, -30.0, -250.0, 10.0];
        let ps = motion::solve_poses(&r.body, &r.asm, &degs.iter().map(|d| pose(&[("F6", *d)])).collect::<Vec<_>>()).unwrap();
        for (d, p) in degs.iter().zip(&ps) {
            assert!(p.error.is_none() && p.conflict.is_none(), "ratio {ratio} flip {flip} at {d}: {:?}", p.error);
            let (a, b) = (ang_y(place_of(p, "F2")), ang_y(place_of(p, "F3")));
            assert!(near(wrap180(b - d), 0.0, 1e-6), "follower held at {d}: {b}");
            let want = driver_for(*d, ratio, flip);
            assert!(near(wrap180(a - want), 0.0, 1e-6), "ratio {ratio} flip {flip}: follower {d} driver {a} want {}", wrap180(want));
            // independent check: drive the DRIVER (the path that always worked) to the closed-form angle on a fresh runner; the
            // two poses must agree on every component
            let q = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F5", want)])]).unwrap();
            assert!(q[0].error.is_none());
            for (id, x) in &q[0].places {
                let y = place_of(p, id);
                let gap = x.r.iter().zip(&y.r).chain(x.t.iter().zip(&y.t)).map(|(u, v)| (u - v).abs()).fold(0.0, f64::max);
                assert!(gap < 1e-6, "ratio {ratio} flip {flip} at {d}: {id} differs by {gap} from the driver-driven pose");
            }
        }
    }
}

#[test]
fn a_gear_follower_sweeps_its_whole_range() {
    let r = run(&gear_doc(r#","ratio":1.5"#));
    let t = std::time::Instant::now();
    let s = motion::sweep(&r.body, &r.asm, "F6", 0.0, -300.0, &motion::SweepOpts { steps: 60, ..motion::SweepOpts::default() }).unwrap();
    assert!(matches!(s.stop, motion::StopReason::Range) && s.reached == -300.0, "{}", ck_json::to_string(&s.to_json()));
    assert!(t.elapsed().as_secs_f64() < 20.0);
}

#[test]
fn both_sides_of_a_gear_driven_apart_is_refused_with_both_named() {
    let r = run(&gear_doc(r#","ratio":1.5"#));
    let t = std::time::Instant::now();
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F5", 30.0), ("F6", 0.0)]), pose(&[("F5", 30.0), ("F6", -20.0)]), pose(&[("F6", 45.0)])]).unwrap();
    // refused at once (no fight to the move budget)
    assert!(t.elapsed().as_secs_f64() < 5.0, "{}", t.elapsed().as_secs_f64());
    let (code, _) = ps[0].error.clone().expect("both sides driven apart must be refused");
    assert_eq!(code, "mateConflict");
    let c = ps[0].conflict.clone().expect("the refusal names the drives");
    assert_eq!(c.mates, vec!["F5".to_string(), "F6".to_string()]);
    assert_eq!(c.coupling, "F7");
    assert!(c.detail.contains("F5") && c.detail.contains("F6") && c.detail.contains("F7"), "{}", c.detail);
    // the wire reply carries them
    let j = ck_json::to_string(&ps[0].to_json());
    assert!(j.contains(r#""mates":["F5","F6"]"#) && j.contains(r#""coupling":"F7""#) && j.contains(r#""error":"mateConflict""#), "{j}");
    // values the gear joins (F6 = -F5 / 1.5) are not a conflict: both drives hold
    assert!(ps[1].error.is_none(), "{:?}", ps[1].error);
    assert!(near(ang_y(place_of(&ps[1], "F2")), 30.0, 1e-6) && near(ang_y(place_of(&ps[1], "F3")), -20.0, 1e-6));
    // a refused pose leaves the runner usable
    assert!(ps[2].error.is_none(), "{:?}", ps[2].error);
    assert!(near(wrap180(ang_y(place_of(&ps[2], "F2")) - driver_for(45.0, 1.5, false)), 0.0, 1e-6));
}

#[test]
fn a_sweep_held_against_its_own_coupling_stops_with_both_named() {
    let r = run(&gear_doc(r#","ratio":1.5"#));
    let o = motion::SweepOpts { steps: 10, hold: vec![("F5".to_string(), 0.0)], ..motion::SweepOpts::default() };
    let s = motion::sweep(&r.body, &r.asm, "F6", 0.0, 30.0, &o).unwrap();
    assert!(matches!(s.stop, motion::StopReason::Solver { .. }), "{}", ck_json::to_string(&s.to_json()));
    assert!(s.reached < 3.0 + 1e-9, "{}", s.reached);
    let j = ck_json::to_string(&s.to_json());
    assert!(j.contains(r#""mates":["F5","F6"]"#) && j.contains(r#""coupling":"F7""#), "{j}");
}

#[test]
fn a_follower_driven_against_a_fixed_driver_or_the_gears_own_drive_is_refused() {
    // the gear's driver side is the fixed post itself
    let mut f = gear_doc(r#","ratio":1.5"#);
    f[6] = mate("F7", "gear", "F2.S.e1@F1.1", "F2.S.e1@F3.1", r#","ratio":1.5"#);
    let r = run(&f);
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F6", 20.0)]), pose(&[("F6", 0.0)])]).unwrap();
    let c = ps[0].conflict.clone().expect("refused");
    assert_eq!(c.mates, vec!["F7".to_string(), "F6".to_string()]);
    assert!(c.detail.contains("fixed"), "{}", c.detail);
    assert!(ps[1].error.is_none(), "at the value the fixed side allows: {:?}", ps[1].error);
    // the gear driven itself and the follower's hinge at once
    let r = run(&gear_doc(r#","ratio":1.5"#));
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F7", 30.0), ("F6", 0.0)])]).unwrap();
    let c = ps[0].conflict.clone().expect("refused");
    assert_eq!(c.mates, vec!["F7".to_string(), "F6".to_string()]);
}

#[test]
fn a_rack_driven_by_its_slide_turns_a_pinion_that_has_no_hinge() {
    let r = run(&slide_rack("concentric"));
    let vs = [0.0, 4.0, 8.0, -4.0, 1.0];
    let ps = motion::solve_poses(&r.body, &r.asm, &vs.iter().map(|v| pose(&[("F3", *v)])).collect::<Vec<_>>()).unwrap();
    let (z0, a0) = (place_of(&ps[0], "F2").t[2], ang_y(place_of(&ps[0], "F6")));
    let mut sign = 0.0;
    for (v, p) in vs.iter().zip(&ps) {
        assert!(p.error.is_none(), "slide {v}: {:?}", p.error);
        let dz = place_of(p, "F2").t[2] - z0;
        assert!(near(dz.abs(), v.abs(), 1e-5), "slide {v}: pin moved {dz}");
        // pinion turn = rack travel / radius, the same way at every pose
        let (turn, want) = (wrap180(ang_y(place_of(p, "F6")) - a0), (dz / 5.0).to_degrees());
        if sign == 0.0 && dz.abs() > 1.0 {
            sign = (turn / want).signum();
        }
        if sign != 0.0 {
            assert!(near(turn, sign * want, 1e-4), "slide {v}: pinion turned {turn}, rack moved {dz}");
        }
    }
    assert!(sign != 0.0);
}

/// The gear-train sample: sweeping the driven gear's own hinge (F5) now reaches the end; the driver F2 turns twice as far the
/// other way.
#[test]
fn the_train_sample_sweeps_from_the_follower_hinge() {
    let gt = run_text(GEAR_TRAIN);
    let t = std::time::Instant::now();
    let s = motion::sweep(&gt.body, &gt.asm, "F5", 0.0, 90.0, &motion::SweepOpts::default()).unwrap();
    let secs = t.elapsed().as_secs_f64();
    println!("TIMING F5 sweep 0..90 after: {secs:.2} s, {}", ck_json::to_string(&s.to_json()));
    assert!(matches!(s.stop, motion::StopReason::Range) && s.reached == 90.0 && s.poses_solved == 201, "{}", ck_json::to_string(&s.to_json()));
    let ps = motion::solve_poses(&gt.body, &gt.asm, &[pose(&[("F5", 0.0)]), pose(&[("F5", 30.0)]), pose(&[("F5", 45.0)]), pose(&[("F5", 90.0)])]).unwrap();
    let (a0, b0) = (ang_y(place_of(&ps[0], "F2")), ang_y(place_of(&ps[0], "F3")));
    for (d, p) in [30.0, 45.0, 90.0].iter().zip(&ps[1..]) {
        assert!(p.error.is_none());
        let (a, b) = (wrap180(ang_y(place_of(p, "F2")) - a0), wrap180(ang_y(place_of(p, "F3")) - b0));
        assert!(near(b.abs(), *d, 1e-6), "follower {b}");
        // 20:40: the driver turns twice the follower's angle, the other way
        assert!(near(wrap180(a + 2.0 * b), 0.0, 1e-6), "driver {a} follower {b}");
        // and agrees with driving the driver's hinge (F4) by the closed-form turn, unwrapped (-2 x the follower's; at 90 the
        // driver sits at 180, where its wrapped angle cannot tell the follower's +90 from -90), with the sign F4 counts it in
        let turn = |p: &motion::Pose, id: &str, z: &motion::Pose| wrap180(ang_y(place_of(p, id)) - ang_y(place_of(z, id)));
        let probe = motion::solve_poses(&gt.body, &gt.asm, &[pose(&[("F4", 0.0)]), pose(&[("F4", 10.0)])]).unwrap();
        let s4 = turn(&probe[1], "F2", &probe[0]) / 10.0;
        assert!(near(s4.abs(), 1.0, 1e-6), "{s4}");
        let q = motion::solve_poses(&gt.body, &gt.asm, &[pose(&[("F4", 0.0)]), pose(&[("F4", s4 * -2.0 * b)])]).unwrap();
        assert!(near(wrap180(turn(&q[1], "F2", &q[0]) - a), 0.0, 1e-6));
        let qb = turn(&q[1], "F3", &q[0]);
        assert!(near(wrap180(qb - b), 0.0, 1e-6), "driver-driven follower {qb} vs {b}");
    }
}

#[test]
fn a_pinion_its_rack_turns_past_half_a_turn_in_one_pose_carries_a_couple_follower_by_the_whole_turn() {
    // the slide F3 moves the rack (the pin), the pinion's hinge F7 turns 11.46 degrees per mm; F7 leads a fourth pin (F11) at 0.5
    let cyl = cylp(5.0, 20.0);
    let mut f = slide_rack("hinge");
    f.push(ins("F9", &cyl, r#","fixed":true,"dx":-40"#));
    f.push(ins("F10", &cyl, r#","dx":-37,"dy":3,"dz":0"#));
    f.push(mate("F11", "hinge", "F2.S.e1@F10.1", "F2.S.e1@F9.1", ""));
    f.push(r#"{"type":"mate","id":"F12","kind":"couple","leader":"F7","follower":"F11","ratio":0.5,"offset":0}"#.to_string());
    let r = run(&f);
    let solve = |vs: &[f64]| {
        let ps: Vec<_> = vs.iter().map(|v| pose(&[("F3", *v)])).collect();
        let out = motion::solve_poses(&r.body, &r.asm, &ps).unwrap();
        for (k, p) in out.iter().enumerate() {
            assert!(p.error.is_none(), "{vs:?} pose {k}: {:?} {:?}", p.error, p.conflict.as_ref().map(|c| &c.detail));
        }
        out
    };
    // the pinion's real turn, followed through 0.25 mm steps
    let steps: Vec<f64> = (0..=64).map(|k| -8.0 + 0.25 * k as f64).collect();
    let out = solve(&steps);
    let mut turn = ang_y(place_of(&out[0], "F6"));
    for w in out.windows(2) {
        turn += wrap180(ang_y(place_of(&w[1], "F6")) - ang_y(place_of(&w[0], "F6")));
    }
    let start = ang_y(place_of(&out[0], "F6"));
    assert!((turn - start).abs() > 180.0, "{}", turn - start);
    // -8 to 8 in one pose, from -8: the follower takes half of the pinion's whole turn, as in the steps
    let one_go = solve(&[-8.0, 8.0]).pop().unwrap();
    let stepped = out.last().unwrap();
    let a = ang_y(place_of(&one_go, "F10"));
    assert!(near(wrap180(a - 0.5 * turn), 0.0, 1e-6), "follower at {a}, want {} (pinion at {turn})", 0.5 * turn);
    assert!(near(wrap180(a - ang_y(place_of(stepped, "F10"))), 0.0, 1e-6));
}

/// Each target of `drv` solved in one pose from `from` against the same target reached in steps of at most `step` (all of which
/// solve): solved and placed as the steps place it (within `tol`), or refused (a `mateConflict` naming a couple, or a solver
/// refusal such as running out of budget); never solved and placed differently. Returns how many were solved.
fn one_go_agrees(r: &Run, drv: &str, from: f64, targets: &[f64], step: f64, tol: f64) -> usize {
    let mut solved = 0;
    for &to in targets {
        let n = ((to - from).abs() / step).ceil().max(1.0) as usize;
        let steps: Vec<_> = (0..=n).map(|k| pose(&[(drv, from + (to - from) * k as f64 / n as f64)])).collect();
        let st = motion::solve_poses(&r.body, &r.asm, &steps).unwrap();
        let one = motion::solve_poses(&r.body, &r.asm, &[pose(&[(drv, from)]), pose(&[(drv, to)])]).unwrap();
        // (no truth to compare with when the start or a step is refused by the solver)
        if one[0].error.is_some() || st.iter().any(|p| p.error.as_ref().is_some_and(|e| e.0 != "mateConflict")) {
            continue;
        }
        match &one[1].error {
            None => {
                for (k, p) in st.iter().enumerate() {
                    assert!(p.error.is_none(), "{drv} {to}: solved in one pose, refused at step {k}: {:?}", p.error);
                }
                for ((ia, xa), (_, xb)) in one[1].places.iter().zip(&st.last().unwrap().places) {
                    let d = xa.r.iter().zip(&xb.r).chain(xa.t.iter().zip(&xb.t)).map(|(p, q)| (p - q).abs()).fold(0.0f64, f64::max);
                    assert!(d <= tol, "{drv} {to}: {ia} differs from the steps by {d}");
                }
                solved += 1;
            }
            Some(e) => {
                if e.0 == "mateConflict" {
                    assert!(one[1].conflict.as_ref().is_some_and(|c| !c.coupling.is_empty()), "{drv} {to}: no couple named");
                }
            }
        }
    }
    solved
}
/// A wheel `F21` on a fixed post `F20` (hinge `F22`) geared (`F23`, ratio 0.25, the wheel following) to `driver_part`, and a
/// fourth pin `F25` on post `F24` (hinge `F26`) that F22 leads at 0.5 (`F27`), or a slot follower at 0.01 mm per degree.
fn geared_couple_extra(driver_part: &str, dx: f64, slot: bool) -> Vec<String> {
    let cyl = cylp(5.0, 20.0);
    let mut f = vec![
        ins("F20", &cyl, &format!(r#","fixed":true,"dx":{dx}"#)),
        ins("F21", &cyl, &format!(r#","dx":{},"dy":3"#, dx + 3.0)),
        mate("F22", "hinge", "F2.S.e1@F21.1", "F2.S.e1@F20.1", ""),
        mate("F23", "gear", "F2.S.e1@F21.1", &format!("F2.S.e1@{driver_part}.1"), r#","ratio":0.25"#),
    ];
    if slot {
        f.push(ins("F30", &boxp(40.0, 20.0, 10.0), &format!(r#","fixed":true,"dx":{}"#, dx + 60.0)));
        f.push(ins("F31", &cylp(2.0, 10.0), &format!(r#","dx":{},"dy":3,"dz":4"#, dx + 65.0)));
        f.push(mate("F32", "slot", "F2.S.e1@F31.1", "F2.S.e4@F30.1", r#","b2":"F2.S.e2@F30.1","min":-8,"max":8"#));
        f.push(r#"{"type":"mate","id":"F27","kind":"couple","leader":"F22","follower":"F32","ratio":0.01,"offset":0}"#.to_string());
    } else {
        f.push(ins("F24", &cyl, &format!(r#","fixed":true,"dx":{}"#, dx + 40.0)));
        f.push(ins("F25", &cyl, &format!(r#","dx":{},"dy":3"#, dx + 43.0)));
        f.push(mate("F26", "hinge", "F2.S.e1@F25.1", "F2.S.e1@F24.1", ""));
        f.push(r#"{"type":"mate","id":"F27","kind":"couple","leader":"F22","follower":"F26","ratio":0.5,"offset":0}"#.to_string());
    }
    f
}

#[test]
fn a_leader_geared_to_a_pinion_its_rack_turns_carries_its_follower_by_the_whole_turn() {
    // the slide F3 moves the rack, the pinion's hinge F7 turns 11.46 degrees per mm, the gear F23 turns F21 four times as far:
    // followed from the slide, so one pose places everything as small steps do (with a hinge follower and a slot follower)
    for slot in [false, true] {
        let mut f = slide_rack("hinge");
        f.extend(geared_couple_extra("F6", -40.0, slot));
        let r = run(&f);
        let targets: Vec<f64> = (1..=16).map(|k| -8.0 + k as f64).collect();
        let n = one_go_agrees(&r, "F3", -8.0, &targets, 0.05, 1e-9);
        assert_eq!(n, targets.len(), "slot follower {slot}");
    }
    // a pinion with no hinge of its own (only concentric): its turn is not followed; the solver does not place this train (every
    // pose runs out of budget), and nothing comes back solved off
    let mut f = slide_rack("concentric");
    f.extend(geared_couple_extra("F6", -40.0, false));
    let r = run(&f);
    let targets: Vec<f64> = (1..=16).map(|k| -8.0 + k as f64).collect();
    one_go_agrees(&r, "F3", -8.0, &targets, 0.05, 1e-9);
}

#[test]
fn a_leader_geared_to_a_screws_nut_never_comes_back_off() {
    // a wheel geared to the nut F3 of a screw leads a couple: the nut's turn is not followed. Driven by the screw's own drive F5
    // the solver does not place this train (out of budget); driven by the screw's hinge F4 the nut stays; either way nothing
    // comes back solved off (a hinge follower and a slot follower)
    for slot in [false, true] {
        let mut f = screw_doc();
        f.extend(geared_couple_extra("F3", 120.0, slot));
        let r = run(&f);
        let targets: Vec<f64> = (1..=18).map(|k| 10.0 * k as f64).collect();
        one_go_agrees(&r, "F5", 0.0, &targets, 1.0, 1e-9);
        one_go_agrees(&r, "F4", 0.0, &targets, 1.0, 1e-9);
    }
    // the wheel geared to the screw itself (F2): turned by the screw's hinge F4 (on a fixed part) it is followed; by the screw's
    // own drive F5 it is not; never solved off either way
    let mut f = screw_doc();
    f.extend(geared_couple_extra("F2", 120.0, false));
    let r = run(&f);
    let targets: Vec<f64> = (1..=36).map(|k| 10.0 * k as f64).collect();
    one_go_agrees(&r, "F5", 0.0, &targets, 1.0, 1e-9);
    one_go_agrees(&r, "F4", 0.0, &targets, 1.0, 1e-9);
}

#[test]
fn a_leader_two_gears_below_a_rack_never_comes_back_off() {
    // the slide F3 moves the rack, the pinion's hinge F7 turns, the gear F23 turns F21 four times as far, and a second gear F43
    // turns F41 (hinge F42) twice as far again; F42 leads a fourth pin (hinge F46) at 0.5
    let cyl = cylp(5.0, 20.0);
    let mut f = slide_rack("hinge");
    f.extend([
        ins("F20", &cyl, r#","fixed":true,"dx":-40"#),
        ins("F21", &cyl, r#","dx":-37,"dy":3"#),
        mate("F22", "hinge", "F2.S.e1@F21.1", "F2.S.e1@F20.1", ""),
        mate("F23", "gear", "F2.S.e1@F21.1", "F2.S.e1@F6.1", r#","ratio":0.25"#),
        ins("F40", &cyl, r#","fixed":true,"dx":-80"#),
        ins("F41", &cyl, r#","dx":-77,"dy":3"#),
        mate("F42", "hinge", "F2.S.e1@F41.1", "F2.S.e1@F40.1", ""),
        mate("F43", "gear", "F2.S.e1@F41.1", "F2.S.e1@F21.1", r#","ratio":0.5"#),
        ins("F44", &cyl, r#","fixed":true,"dx":-120"#),
        ins("F45", &cyl, r#","dx":-117,"dy":3"#),
        mate("F46", "hinge", "F2.S.e1@F45.1", "F2.S.e1@F44.1", ""),
        r#"{"type":"mate","id":"F47","kind":"couple","leader":"F42","follower":"F46","ratio":0.5,"offset":0}"#.to_string(),
    ]);
    let r = run(&f);
    let targets: Vec<f64> = (1..=32).map(|k| -8.0 + 0.5 * k as f64).collect();
    one_go_agrees(&r, "F3", -8.0, &targets, 0.05, 1e-9);
}

#[test]
fn a_leader_on_a_pinion_hinged_to_a_moving_part_never_comes_back_off() {
    // the pinion's post F5 is not fixed but turns on a hinge F51 about a fixed post F50 on its own axis: the pinion's hinge F7
    // leads a pin (hinge F26) at 0.5; never solved off
    let cyl = cylp(5.0, 20.0);
    let mut f = slide_rack("hinge");
    let k = f.iter().position(|x| x.contains(r#""id":"F5""#)).unwrap();
    f[k] = ins("F5", &cyl, r#","dx":0,"dy":0,"dz":0"#);
    f.extend([
        ins("F50", &cyl, r#","fixed":true,"dx":0,"dy":-25,"dz":0"#),
        mate("F51", "hinge", "F2.S.e1@F5.1", "F2.S.e1@F50.1", ""),
        ins("F24", &cyl, r#","fixed":true,"dx":40"#),
        ins("F25", &cyl, r#","dx":43,"dy":3"#),
        mate("F26", "hinge", "F2.S.e1@F25.1", "F2.S.e1@F24.1", ""),
        r#"{"type":"mate","id":"F27","kind":"couple","leader":"F7","follower":"F26","ratio":0.5,"offset":0}"#.to_string(),
    ]);
    let r = run(&f);
    let targets: Vec<f64> = (1..=16).map(|k| -8.0 + k as f64).collect();
    one_go_agrees(&r, "F3", -8.0, &targets, 0.05, 1e-9);
}
