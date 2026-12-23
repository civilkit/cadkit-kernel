//! Motion studies: finding where a driver stops (`motion::sweep`): mate limit, contact, clearance; exact numbers.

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


use ck_model::features::motion::{self, StopReason, SweepOpts};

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
fn opts() -> SweepOpts {
    SweepOpts { tol: 0.005, ..SweepOpts::default() }
}

#[test]
fn hinge_door_stops_at_its_limit_with_the_mate_named() {
    let r = run_text(include_str!("fixtures/assembly-hinge-door.ckpart"));
    let s = motion::sweep(&r.body, &r.asm, "F3", 0.0, 180.0, &opts()).unwrap();
    match &s.stop {
        StopReason::Limit(h) => {
            assert_eq!(h.mate, "F4");
            assert_eq!(h.bound, "max");
            assert!(near(h.value, 110.0, 1e-9));
        }
        other => panic!("expected the swing limit, got {other:?}"),
    }
    assert!(near(s.reached, 110.0, 0.01), "reached {}", s.reached);
    // inside the limit the sweep reaches the end of its range
    let ok = motion::sweep(&r.body, &r.asm, "F3", 0.0, 100.0, &opts()).unwrap();
    assert!(matches!(ok.stop, StopReason::Range), "{:?}", ok.stop);
    assert_eq!(ok.reached, 100.0);
}

/// The angle of a `limits` mate between two hinged parts is signed about the hinge: a door limited to 0..110 does not swing to -110.
#[test]
fn hinge_door_does_not_swing_backwards_past_its_closed_limit() {
    let r = run_text(include_str!("fixtures/assembly-hinge-door.ckpart"));
    for to in [-90.0, -150.0] {
        let s = motion::sweep(&r.body, &r.asm, "F3", 0.0, to, &opts()).unwrap();
        assert!(matches!(&s.stop, StopReason::Limit(h) if h.mate == "F4" && h.bound == "min" && h.value == 0.0), "{:?}", s.stop);
        assert!(near(s.reached, 0.0, 0.01), "reached {}", s.reached);
    }
    let poses: Vec<_> = [-110.0, -1.0, 0.0, 110.0, 111.0].iter().map(|d| vec![("F3".to_string(), *d)]).collect();
    let ps = motion::solve_poses(&r.body, &r.asm, &poses).unwrap();
    let ok: Vec<bool> = ps.iter().map(|p| p.error.is_none()).collect();
    assert_eq!(ok, [false, false, true, true, false]);
}

/// The hinge door with its swing limit replaced by `range`, swept from closed to -180 and to 180: where it stops each way.
fn door_reach(range: &str) -> (f64, f64) {
    let door = include_str!("fixtures/assembly-hinge-door.ckpart");
    let limit = r#""min":0,"max":110"#;
    assert!(door.contains(limit));
    let r = run_text(&door.replace(limit, range));
    let go = |to: f64| motion::sweep(&r.body, &r.asm, "F3", 0.0, to, &opts()).unwrap().reached;
    (go(-180.0), go(180.0))
}

#[test]
fn signed_angle_ranges_bound_each_side() {
    for (range, lo, hi) in [(r#""min":-110,"max":0"#, -110.0, 0.0), (r#""min":-30,"max":90"#, -30.0, 90.0), (r#""max":110"#, 0.0, 110.0)] {
        let (a, b) = door_reach(range);
        assert!(near(a, lo, 0.01) && near(b, hi, 0.01), "{range}: {a} {b}");
    }
}

#[test]
fn an_angle_range_may_pass_the_half_turn() {
    let door = include_str!("fixtures/assembly-hinge-door.ckpart").replace(r#""min":0,"max":110"#, r#""min":0,"max":270"#);
    let r = run_text(&door);
    let poses: Vec<_> = [200.0, 270.0, 280.0, -45.0].iter().map(|d| vec![("F3".to_string(), *d)]).collect();
    let ps = motion::solve_poses(&r.body, &r.asm, &poses).unwrap();
    let ok: Vec<bool> = ps.iter().map(|p| p.error.is_none()).collect();
    assert_eq!(ok, [true, true, false, false]);
}

/// A door saved already open inside 0..110 stays where it was saved, whichever side of the frame that is: the side it is on counts
/// as positive, and the limit stops it closed and at 110 from there.
#[test]
fn a_door_saved_open_on_either_side_keeps_its_pose() {
    let door = include_str!("fixtures/assembly-hinge-door.ckpart");
    let at = r#""id":"F2","name":"Door","#;
    assert!(door.contains(at));
    for (turn, closed, open) in [(20.0, -20.0, 90.0), (-20.0, 20.0, -90.0)] {
        let r = run_text(&door.replace(at, &format!(r#"{at}"axis":{{"kind":"axis","axis":"y"}},"angle":{turn},"#)));
        let dir = |id: &str| match geo(&r.body, id) {
            Some(G::Plane { n, .. }) => n,
            other => panic!("{id}: {other:?}"),
        };
        let ang = dir("F2.S.e2@F2.1").dot(dir("F2.S.e2@F1.1")).acos().to_degrees();
        assert!(near(ang, 20.0, 1e-6), "{turn}: {ang}");
        for (to, want) in [(closed * 9.0, closed), (open * 1.5, open)] {
            let s = motion::sweep(&r.body, &r.asm, "F3", 0.0, to, &opts()).unwrap();
            assert!(matches!(s.stop, StopReason::Limit(_)) && near(s.reached, want, 0.01), "{turn} {to}: {} {:?}", s.reached, s.stop);
        }
    }
}

/// The hinge door with its limit replaced by `range` and the door inserted turned `turn` degrees about the hinge axis.
fn turned_door(range: &str, turn: f64) -> Run {
    let door = include_str!("fixtures/assembly-hinge-door.ckpart");
    let (limit, at) = (r#""min":0,"max":110"#, r#""id":"F2","name":"Door","#);
    assert!(door.contains(limit) && door.contains(at));
    run_text(&door.replace(limit, range).replace(at, &format!(r#"{at}"axis":{{"kind":"axis","axis":"y"}},"angle":{turn},"#)))
}
/// The angle between the two faces the limit is on, degrees.
fn door_angle(r: &Run) -> f64 {
    let dir = |id: &str| match geo(&r.body, id) {
        Some(G::Plane { n, .. }) => n,
        other => panic!("{id}: {other:?}"),
    };
    dir("F2.S.e2@F2.1").dot(dir("F2.S.e2@F1.1")).clamp(-1.0, 1.0).acos().to_degrees()
}
fn solves(r: &Run, drives: &[f64]) -> Vec<bool> {
    let poses: Vec<_> = drives.iter().map(|d| vec![("F3".to_string(), *d)]).collect();
    motion::solve_poses(&r.body, &r.asm, &poses).unwrap().iter().map(|p| p.error.is_none()).collect()
}

/// A limit with only a `max` still holds the pose it is made in: a missing `min` is 0, not the half turn the other way.
#[test]
fn a_max_only_limit_pulls_a_door_saved_past_it_back_on_either_side() {
    for turn in [150.0, -150.0] {
        let r = turned_door(r#""max":110"#, turn);
        assert!(near(door_angle(&r), 110.0, 1e-6), "{turn}: {}", door_angle(&r));
    }
    let r = turned_door(r#""max":110"#, -30.0);
    assert!(near(door_angle(&r), 30.0, 1e-6), "{}", door_angle(&r));
}

/// A range with a negative `min` is written for one side: the axis is not mirrored to fit a pose the unsigned reading refused.
#[test]
fn a_range_with_a_negative_min_is_not_mirrored_to_fit_a_pose() {
    let r = turned_door(r#""min":-170,"max":10"#, 100.0);
    assert!(near(door_angle(&r), 10.0, 1e-6), "{}", door_angle(&r));
    // the hinge's way stays positive
    assert_eq!(solves(&r, &[-100.0, 5.0]), [true, false]);
    // inside the signed range as made: it stays, where the unsigned reading pulled it to 10
    let r = turned_door(r#""min":-170,"max":10"#, -100.0);
    assert!(near(door_angle(&r), 100.0, 1e-6), "{}", door_angle(&r));
    // a pose the unsigned reading accepted stays where it was saved
    let r = turned_door(r#""min":-45,"max":90"#, -70.0);
    assert!(near(door_angle(&r), 70.0, 1e-6), "{}", door_angle(&r));
}

/// Past the range, the pose is clamped from its own side, also where the far bound is as near or nearer the other way round.
#[test]
fn a_door_saved_past_its_range_is_clamped_from_its_own_side() {
    for turn in [99.999, 100.0, 100.001] {
        let r = turned_door(r#""min":-170,"max":10"#, turn);
        assert!(near(door_angle(&r), 10.0, 1e-6), "{turn}: {}", door_angle(&r));
        assert_eq!(solves(&r, &[-100.0, 5.0]), [true, false], "{turn}");
    }
    let r = turned_door(r#""min":-170,"max":90"#, 150.0);
    assert!(near(door_angle(&r), 90.0, 1e-6), "{}", door_angle(&r));
    assert_eq!(solves(&r, &[-100.0, 5.0]), [true, false]);
}

/// The door's turn from closed about the hinge axis, degrees in (-180, 180].
fn door_yaw(r: &Run) -> f64 {
    let dir = |id: &str| match geo(&r.body, id) {
        Some(G::Plane { n, .. }) => n,
        other => panic!("{id}: {other:?}"),
    };
    let (a, t) = (dir("F2.S.e2@F2.1"), dir("F2.S.e2@F1.1"));
    t.cross(a).dot(Vec3::new(0.0, 1.0, 0.0)).atan2(t.dot(a)).to_degrees()
}

/// A range past the half turn: a pose outside it is past the nearer of its two ends, whichever way round that is.
#[test]
fn a_range_past_the_half_turn_clamps_and_reports_the_nearer_end() {
    for (turn, want) in [(165.0, 170.0), (175.0, 175.0), (195.0, -170.0)] {
        let r = turned_door(r#""min":170,"max":190"#, turn);
        assert!(near(door_yaw(&r), want, 1e-6), "{turn}: {}", door_yaw(&r));
    }
    let r = turned_door(r#""min":0,"max":270"#, 0.0);
    let poses: Vec<_> = [280.0, -30.0].iter().map(|d| vec![("F3".to_string(), *d)]).collect();
    let ps = motion::solve_poses(&r.body, &r.asm, &poses).unwrap();
    for (p, (bound, at)) in ps.iter().zip([("max of F4", "270"), ("min of F4", "0")]) {
        let d = p.detail.as_deref().unwrap_or("");
        assert!(d.contains(bound) && d.contains(at), "{d}");
    }
    let mut o = opts();
    o.contact.check = false;
    let s = motion::sweep(&r.body, &r.asm, "F3", 0.0, 300.0, &o).unwrap();
    assert!(matches!(&s.stop, StopReason::Limit(h) if h.bound == "max" && h.value == 270.0), "{:?}", s.stop);
    assert!(near(s.reached, 270.0, 0.01), "reached {}", s.reached);
}

/// A range with a negative `max` names its side: a door saved on the other one is brought over, not read mirrored.
#[test]
fn a_range_with_a_negative_max_is_never_mirrored() {
    for turn in [5.0, 50.0] {
        let r = turned_door(r#""min":-110,"max":-10"#, turn);
        assert!(near(door_angle(&r), 10.0, 1e-6), "{turn}: {}", door_angle(&r));
        // drives count from the pose the door was inserted in: -60 is inside, +5 is not
        assert_eq!(solves(&r, &[-60.0 - turn, 5.0 - turn]), [true, false], "{turn}");
    }
}

/// A door saved within a hair of closed has no side: it swings the hinge's way whichever side of zero the hair is on.
#[test]
fn a_door_saved_a_hair_from_closed_swings_the_hinges_way() {
    for turn in [0.0, 0.00001, -0.00001, 0.0001, -0.0001] {
        let r = turned_door(r#""min":0,"max":110"#, turn);
        assert_eq!(solves(&r, &[0.0, 20.0, -20.0]), [true, true, false], "{turn}");
    }
}

/// A rail with a slot (x 25..35, z -25..-5 in the world: a top-plane sketch's y runs along -z; 10 mm deep) and a 4 mm pin through it: the pin travels 20 - 4 = 16 mm in the slot.
fn slot_slider() -> Vec<String> {
    let rail = r#"{"format":"ck-part","version":1,"features":[
{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":60,"y":0},{"id":"p3","x":60,"y":30},{"id":"p4","x":0,"y":30}],
"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10},
{"type":"sketch","id":"F3","plane":{"kind":"std","id":"top"},"points":[{"id":"q1","x":25,"y":5},{"id":"q2","x":35,"y":5},{"id":"q3","x":35,"y":25},{"id":"q4","x":25,"y":25}],
"entities":[{"type":"line","id":"e1","p1":"q1","p2":"q2"},{"type":"line","id":"e2","p1":"q2","p2":"q3"},{"type":"line","id":"e3","p1":"q3","p2":"q4"},{"type":"line","id":"e4","p1":"q4","p2":"q1"}],"constraints":[]},
{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"throughBoth","depth":10}]}"#;
    let pin = cylp(2.0, 10.0);
    vec![
        ins("F1", rail, r#","fixed":true"#),
        ins("F2", &pin, r#","dx":30,"dy":0,"dz":-15"#),
        mate("F3", "slot", "F2.S.e1@F2.1", "F4.S.e4@F1.1", r#","b2":"F4.S.e2@F1.1""#),
    ]
}

#[test]
fn slot_slider_travels_slot_length_minus_pin_diameter() {
    let r = run(&slot_slider());
    for (to, sign) in [(30.0, 1.0), (-30.0, -1.0)] {
        let s = motion::sweep(&r.body, &r.asm, "F3", 0.0, to, &opts()).unwrap();
        match &s.stop {
            StopReason::Contact(c) => {
                let pair = [c.a.as_str(), c.b.as_str()];
                assert!(pair.contains(&"F1") && pair.contains(&"F2"), "{pair:?}");
                assert!(c.distance == 0.0);
                // the contact is at a slot end wall (z = -5 or -25), 10 mm from the slot's middle
                assert!(near((c.at[2] + 15.0).abs(), 10.0, 0.05), "contact at {:?}", c.at);
            }
            other => panic!("expected contact, got {other:?}"),
        }
        // 20 mm slot - 4 mm pin = 16 mm: 8 mm each way from the middle
        assert!(near(s.reached, sign * 8.0, 0.02), "reached {} (want {})", s.reached, sign * 8.0);
    }
}

#[test]
fn clearance_shortens_the_travel_by_the_clearance_per_end() {
    let r = run(&slot_slider());
    let mut o = opts();
    o.contact.clearance = 0.5;
    for (to, sign) in [(30.0, 1.0), (-30.0, -1.0)] {
        let s = motion::sweep(&r.body, &r.asm, "F3", 0.0, to, &o).unwrap();
        assert!(matches!(&s.stop, StopReason::Contact(c) if c.distance > 0.0 && c.distance < 0.5), "{:?}", s.stop);
        assert!(near(s.reached, sign * 7.5, 0.02), "reached {} (want {})", s.reached, sign * 7.5);
    }
}

#[test]
fn contact_can_be_turned_off_and_a_range_end_is_reported() {
    let r = run(&slot_slider());
    let mut o = opts();
    o.contact.check = false;
    let s = motion::sweep(&r.body, &r.asm, "F3", 0.0, 12.0, &o).unwrap();
    assert!(matches!(s.stop, StopReason::Range), "{:?}", s.stop);
    assert_eq!(s.reached, 12.0);
    // within the free travel the range ends first even with contact on
    let s = motion::sweep(&r.body, &r.asm, "F3", 0.0, 6.0, &opts()).unwrap();
    assert!(matches!(s.stop, StopReason::Range), "{:?}", s.stop);
}

#[test]
fn sweep_is_deterministic_and_does_not_write_the_assembly() {
    let r = run(&slot_slider());
    let before: Vec<_> = r.asm.components.iter().map(|c| (c.place.r, c.place.t)).collect();
    let a = motion::sweep(&r.body, &r.asm, "F3", 0.0, 30.0, &opts()).unwrap();
    let b = motion::sweep(&r.body, &r.asm, "F3", 0.0, 30.0, &opts()).unwrap();
    assert_eq!(a.reached, b.reached);
    assert_eq!(a.poses_solved, b.poses_solved);
    let after: Vec<_> = r.asm.components.iter().map(|c| (c.place.r, c.place.t)).collect();
    assert_eq!(before, after);
}

#[test]
fn bad_drivers_are_named() {
    let r = run(&slot_slider());
    let e = motion::sweep(&r.body, &r.asm, "Nope", 0.0, 1.0, &opts()).err().unwrap();
    assert_eq!(e, (motion::UNKNOWN_DRIVER.to_string(), "Nope".to_string()));
}

/// The 20:40 gear train sample: drive the 20-tooth gear a full turn; the 40-tooth follower turns half a turn the other way.
#[test]
fn gear_train_turns_the_follower_half_a_turn() {
    let r = run_text(include_str!("fixtures/assembly-gear-train.ckpart"));
    let ps = motion::solve_poses(&r.body, &r.asm, &[vec![("F6".to_string(), 90.0)], vec![("F6".to_string(), 360.0)]]).unwrap();
    assert!(ps.iter().all(|p| p.error.is_none()), "{:?}", ps.iter().map(|p| p.error.clone()).collect::<Vec<_>>());
    let ang = |p: &motion::Pose, id: &str| {
        let q = &p.places.iter().find(|(c, _)| c == id).unwrap().1;
        q.r[2].atan2(q.r[0]).to_degrees()
    };
    // the drive angle is the driver gear's (F2), the follower (F3) turns the opposite way at half the angle
    assert!(near(ang(&ps[0], "F2"), 90.0, 1e-6), "driver {}", ang(&ps[0], "F2"));
    assert!(near(ang(&ps[0], "F3"), -45.0, 1e-6), "follower {}", ang(&ps[0], "F3"));
    assert!(near(ang(&ps[1], "F3").abs(), 180.0, 1e-6), "follower {}", ang(&ps[1], "F3"));
    let s = motion::sweep(&r.body, &r.asm, "F6", 0.0, 360.0, &SweepOpts { steps: 36, ..opts() }).unwrap();
    assert!(matches!(s.stop, StopReason::Range), "{:?}", s.stop);
}

// ---------------------------------------------------------------- slider-crank (closed loop)

fn rect_part(x0: f64, x1: f64, z0: f64, z1: f64, depth: f64, holes: &[(f64, f64)], hole_r: f64) -> String {
    let mut f = format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":{x0},"y":{z0}}},{{"id":"p2","x":{x1},"y":{z0}}},{{"id":"p3","x":{x1},"y":{z1}}},{{"id":"p4","x":{x0},"y":{z1}}}],
"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}},
{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{depth}}}"#
    );
    for (k, (hx, hy)) in holes.iter().enumerate() {
        let (sk, ex) = (3 + 2 * k, 4 + 2 * k);
        f += &format!(
            r#",{{"type":"sketch","id":"F{sk}","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":{hx},"y":{hy}}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{hole_r}}}],"constraints":[]}},
{{"type":"extrude","id":"F{ex}","op":"cut","sketch":"F{sk}","end":"throughBoth","depth":{depth}}}"#
        );
    }
    format!(r#"{{"format":"ck-part","version":1,"features":[{f}]}}"#)
}

/// Base plate with a pivot pin at the origin and a slot along x (x 8..95, 6 wide); crank (r = 20), rod (50 between holes), slider pin.
fn slider_crank(rod: f64) -> Vec<String> {
    let base = format!(
        r#"{{"format":"ck-part","version":1,"features":[
{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":-30,"y":-20}},{{"id":"p2","x":110,"y":-20}},{{"id":"p3","x":110,"y":20}},{{"id":"p4","x":-30,"y":20}}],
"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}},
{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":5}},
{{"type":"sketch","id":"F3","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":3}}],"constraints":[]}},
{{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"blind","depth":10}},
{{"type":"sketch","id":"F5","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"q1","x":8,"y":-3}},{{"id":"q2","x":95,"y":-3}},{{"id":"q3","x":95,"y":3}},{{"id":"q4","x":8,"y":3}}],
"entities":[{{"type":"line","id":"e1","p1":"q1","p2":"q2"}},{{"type":"line","id":"e2","p1":"q2","p2":"q3"}},{{"type":"line","id":"e3","p1":"q3","p2":"q4"}},{{"type":"line","id":"e4","p1":"q4","p2":"q1"}}],"constraints":[]}},
{{"type":"extrude","id":"F6","op":"cut","sketch":"F5","end":"throughBoth","depth":5}}]}}"#
    );
    let crank = rect_part(-5.0, 25.0, -5.0, 5.0, 5.0, &[(0.0, 0.0), (20.0, 0.0)], 3.2);
    let rodp = rect_part(-5.0, rod + 5.0, -5.0, 5.0, 5.0, &[(0.0, 0.0), (rod, 0.0)], 2.2);
    let slider = cylp(2.0, 15.0);
    vec![
        ins("F1", &base, r#","fixed":true"#),
        ins("F2", &crank, r#","dy":5"#),
        ins("F3", &rodp, r#","dx":20,"dy":10"#),
        ins("F4", &slider, &format!(r#","dx":{}"#, 20.0 + rod)),
        mate("F5", "hinge", "F4.S.e1@F2.1", "F4.S.e1@F1.1", r#","a2":"F2.C0@F2.1","b2":"F2.C1@F1.1""#),
        mate("F6", "hinge", "F4.S.e1@F3.1", "F6.S.e1@F2.1", r#","a2":"F2.C0@F3.1","b2":"F2.C1@F2.1""#),
        mate("F7", "hinge", "F6.S.e1@F3.1", "F2.S.e1@F4.1", r#","a2":"F2.C1@F3.1","b2":"F2.C1@F4.1""#),
        mate("F8", "slot", "F2.S.e1@F4.1", "F6.S.e1@F1.1", r#","b2":"F6.S.e3@F1.1""#),
    ]
}

/// Slider-crank, crank radius 20, rod 50: the slider's travel is twice the crank radius (30 to 70), the sweep goes the full turn without a
/// branch jump or a contact, and the slider follows x = r cos(a) + sqrt(L^2 - (r sin a)^2).
#[test]
fn slider_crank_travels_twice_the_crank_radius_and_never_flips() {
    let r = run(&slider_crank(50.0));
    let s = motion::sweep(&r.body, &r.asm, "F5", 0.0, 360.0, &SweepOpts { steps: 72, ..opts() }).unwrap();
    assert!(matches!(s.stop, StopReason::Range), "{:?}", s.stop);
    assert_eq!(s.reached, 360.0);
    // the poses of the sweep's own 5 degree steps, each solved from the one before
    let mut all = vec![];
    for k in 1..=72 {
        all.push(vec![("F5".to_string(), 5.0 * k as f64)]);
    }
    let ps = motion::solve_poses(&r.body, &r.asm, &all).unwrap();
    assert!(ps.iter().all(|p| p.error.is_none()));
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for (k, p) in (1..=72).zip(&ps) {
        let a = (5.0 * k as f64).to_radians();
        let want = 20.0 * a.cos() + (2500.0 - (20.0 * a.sin()).powi(2)).sqrt();
        let got = p.places[3].1.t[0];
        assert!(near(got, want, 1e-5), "angle {} slider {got} want {want}", 5 * k);
        // the slider stays on the rail line, at its height
        assert!(p.places[3].1.t[2].abs() < 1e-5 && p.places[3].1.t[1].abs() < 1e-5, "{:?}", p.places[3].1.t);
        lo = lo.min(got);
        hi = hi.max(got);
    }
    assert!(near(hi, 70.0, 1e-5) && near(lo, 30.0, 1e-5), "travel {lo}..{hi}");
}

/// A rod shorter than the crank radius cannot follow the crank round: the sweep stops with the solver where the rod runs out
/// (sin a = 15/20, a = 48.59 degrees).
#[test]
fn a_rod_that_is_too_short_stops_the_solver_at_the_right_angle() {
    let r = run(&slider_crank(15.0));
    let s = motion::sweep(&r.body, &r.asm, "F5", 0.0, 180.0, &SweepOpts { steps: 30, tol: 0.02, ..opts() }).unwrap();
    assert!(matches!(&s.stop, StopReason::Solver { code } if code == "mateConflict"), "{:?}", s.stop);
    let limit = (15.0f64 / 20.0).asin().to_degrees();
    // (a loop solved by relaxation converges slowly near its singular pose and gives up a fraction of a degree early)
    assert!(near(s.reached, limit, 1.0) && s.reached <= limit, "stopped at {} want {limit}", s.reached);
}

/// A pose that carries the pin right through the slot end and into the rail's material has no surface crossing, only a part wholly
/// inside another: it is still a contact.
#[test]
fn a_part_pushed_wholly_inside_another_is_a_contact() {
    let r = run(&slot_slider());
    let ps = motion::solve_poses_with(&r.body, &r.asm, &[vec![("F3".to_string(), 5.0)], vec![("F3".to_string(), 12.0)]], &motion::ContactOpts::default()).unwrap();
    assert!(ps[0].contact.is_none());
    let c = ps[1].contact.as_ref().expect("12 mm is past the slot end (8 mm)");
    assert!(c.a == "F1" && c.b == "F2" || c.a == "F2" && c.b == "F1");
}

/// A tolerance far below float resolution used to bisect forever once lo and hi were adjacent floats. The sweep must end, in a
/// bounded number of solves, and still stop at the limit (at that resolution it may read as the limit or as the solver refusing). Run on a thread so a regression fails instead of hanging the suite.
#[test]
fn a_tiny_tolerance_ends_the_bisection() {
    for tol in [1e-20, 1e-300, 5e-324] {
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let r = run_text(include_str!("fixtures/assembly-hinge-door.ckpart"));
            let o = SweepOpts { tol, contact: motion::ContactOpts { check: false, ..Default::default() }, ..SweepOpts::default() };
            let s = motion::sweep(&r.body, &r.asm, "F3", 0.0, 180.0, &o).unwrap();
            let _ = tx.send((s.reached, s.poses_solved, format!("{:?}", s.stop)));
        });
        let (reached, solved, stop) = rx.recv_timeout(std::time::Duration::from_secs(60)).expect("sweep did not end for a tiny tolerance");
        assert!(!stop.starts_with("Range") && near(reached, 110.0, 1e-3), "tol {tol}: reached {reached}, {stop}");
        assert!(solved <= 200 + 64 + 2, "tol {tol}: {solved} solves");
    }
}

// ------------------------------------------------------------------------------ joint ranges (`min` / `max` on the driver)

fn hinge_ranged() -> Vec<String> {
    let cyl = cylp(5.0, 20.0);
    vec![
        ins("F1", &cyl, r#","fixed":true"#),
        ins("F2", &cyl, r#","dx":100,"dy":7,"dz":3"#),
        mate("F3", "hinge", "F2.S.e1@F2.1", "F2.S.e1@F1.1", r#","a2":"F2.C0@F2.1","b2":"F2.C1@F1.1","min":-30,"max":30"#),
    ]
}

#[test]
fn a_hinge_range_stops_the_sweep_and_refuses_a_pose() {
    let r = run(&hinge_ranged());
    for (to, bound, edge) in [(100.0, "max", 30.0), (-100.0, "min", -30.0)] {
        let s = motion::sweep(&r.body, &r.asm, "F3", 0.0, to, &opts()).unwrap();
        match &s.stop {
            StopReason::Limit(h) => {
                assert_eq!((h.mate.as_str(), h.bound), ("F3", bound));
                assert!(near(h.value, edge, 1e-9));
            }
            other => panic!("expected the hinge range, got {other:?}"),
        }
        assert!(near(s.reached, edge, 0.01), "reached {}", s.reached);
    }
    let ok = motion::sweep(&r.body, &r.asm, "F3", 0.0, 25.0, &opts()).unwrap();
    assert!(matches!(ok.stop, StopReason::Range), "{:?}", ok.stop);
    let ps = motion::solve_poses(&r.body, &r.asm, &[vec![("F3".to_string(), 20.0)], vec![("F3".to_string(), 100.0)]]).unwrap();
    assert!(ps[0].error.is_none());
    assert_eq!(ps[1].error.as_ref().map(|e| e.0.as_str()), Some("outOfRange"), "{:?}", ps[1].error);
}

#[test]
fn a_driven_distance_range_stops_the_sweep() {
    let cyl = cylp(5.0, 20.0);
    let f = vec![
        ins("F1", &cyl, r#","fixed":true"#),
        ins("F2", &cyl, r#","dx":100,"dy":7,"dz":3"#),
        mate("F3", "distance", "F2.C0@F2.1", "F2.C1@F1.1", r#","distance":5,"min":0,"max":12"#),
        mate("F4", "concentric", "F2.S.e1@F2.1", "F2.S.e1@F1.1", ""),
    ];
    let r = run(&f);
    let s = motion::sweep(&r.body, &r.asm, "F3", 5.0, 40.0, &opts()).unwrap();
    assert!(matches!(&s.stop, StopReason::Limit(h) if h.mate == "F3" && h.bound == "max" && near(h.value, 12.0, 1e-9)), "{:?}", s.stop);
    assert!(near(s.reached, 12.0, 0.01), "reached {}", s.reached);
}

#[test]
fn a_slot_range_narrower_than_the_slot_stops_the_sweep() {
    let mut f = slot_slider();
    f[2] = mate("F3", "slot", "F2.S.e1@F2.1", "F4.S.e4@F1.1", r#","b2":"F4.S.e2@F1.1","min":-5,"max":5"#);
    let r = run(&f);
    let s = motion::sweep(&r.body, &r.asm, "F3", 0.0, 8.0, &opts()).unwrap();
    assert!(matches!(&s.stop, StopReason::Limit(h) if h.mate == "F3" && h.bound == "max"), "{:?}", s.stop);
    assert!(near(s.reached, 5.0, 0.01), "reached {}", s.reached);
}

// ------------------------------------------------------------------------------ rack and pinion driven from the slide

/// The slot slider (the pin is the rack, travelling along z), a pinion of radius 5 hinged to a fixed post, and a rackPinion between them.
fn slide_rack() -> Vec<String> {
    let mut f = slot_slider();
    let post = cylp(5.0, 20.0);
    f.push(ins("F5", &post, r#","fixed":true,"dx":0,"dy":0,"dz":0"#));
    f.push(ins("F6", &post, r#","dx":0,"dy":0,"dz":0"#));
    f.push(mate("F7", "hinge", "F2.S.e1@F6.1", "F2.S.e1@F5.1", ""));
    f.push(mate("F8", "rackPinion", "F2.S.e1@F6.1", "F2.C0@F2.1", r#","radius":5,"dir":[0,0,1]"#));
    f
}

fn ang_y_of(p: &Xf) -> f64 {
    p.r[2].atan2(p.r[0]).to_degrees()
}
fn place(p: &motion::Pose, id: &str) -> Xf {
    p.places.iter().find(|(c, _)| c == id).unwrap().1
}

#[test]
fn a_rack_driven_from_its_slide_turns_the_pinion() {
    let r = run(&slide_rack());
    let vs = [0.0, 4.0, 8.0, -4.0, 1.0];
    let poses: Vec<_> = vs.iter().map(|v| vec![("F3".to_string(), *v)]).collect();
    let ps = motion::solve_poses(&r.body, &r.asm, &poses).unwrap();
    let z0 = place(&ps[0], "F2").t[2];
    let a0 = ang_y_of(&place(&ps[0], "F6"));
    let mut sign = 0.0;
    for (v, p) in vs.iter().zip(&ps) {
        assert!(p.error.is_none(), "slide {v}: {:?}", p.error);
        let dz = place(p, "F2").t[2] - z0;
        assert!(near(dz.abs(), v.abs(), 1e-5), "slide {v}: pin moved {dz}");
        let turn = ang_y_of(&place(p, "F6")) - a0;
        let want = (dz / 5.0).to_degrees();
        // the pinion turns with the rack by radius x angle, the same way at every pose
        if sign == 0.0 && dz.abs() > 1.0 {
            sign = (turn / want).signum();
        }
        if sign != 0.0 {
            assert!(near(turn, sign * want, 1e-4), "slide {v}: pinion turned {turn}, rack moved {dz}");
        }
    }
    assert!(sign != 0.0);
}

#[test]
fn a_rack_driven_through_a_distance_mate_turns_the_pinion() {
    let cyl = cylp(5.0, 20.0);
    let rack = boxp(40.0, 20.0, 10.0);
    let wall = boxp(10.0, 20.0, 10.0);
    let f = vec![
        ins("F1", &cyl, r#","fixed":true"#),
        ins("F2", &cyl, r#","dx":0,"dy":0,"dz":0"#),
        ins("F3", &rack, r#","dx":-20,"dy":0,"dz":-30"#),
        ins("F4", &wall, r#","fixed":true,"dx":60,"dy":0,"dz":-30"#),
        mate("F5", "hinge", "F2.S.e1@F2.1", "F2.S.e1@F1.1", ""),
        mate("F6", "distance", "F2.S.e2@F3.1", "F2.S.e4@F4.1", r#","distance":40"#),
        mate("F7", "rackPinion", "F2.S.e1@F2.1", "F2.S.e2@F3.1", r#","radius":5,"dir":[1,0,0]"#),
    ];
    let r = run(&f);
    let vs = [40.0, 30.0, 20.0, 45.0, 10.0];
    let poses: Vec<_> = vs.iter().map(|v| vec![("F6".to_string(), *v)]).collect();
    let ps = motion::solve_poses(&r.body, &r.asm, &poses).unwrap();
    let a0 = ang_y_of(&place(&ps[0], "F2"));
    let wrap = |d: f64| (d + 180.0).rem_euclid(360.0) - 180.0;
    let mut sign = 0.0;
    for (v, p) in vs.iter().zip(&ps) {
        assert!(p.error.is_none(), "distance {v}: {:?}", p.error);
        let dx = place(p, "F3").t[0] - place(&ps[0], "F3").t[0];
        assert!(near(dx, 40.0 - v, 1e-5), "distance {v}: rack moved {dx}");
        let turn = ang_y_of(&place(p, "F2")) - a0;
        let want = (dx / 5.0).to_degrees();
        if sign == 0.0 && dx.abs() > 1.0 {
            sign = if near(wrap(turn - want), 0.0, 1e-3) { 1.0 } else { -1.0 };
        }
        assert!(near(wrap(turn - sign * want), 0.0, 1e-3), "distance {v}: pinion turned {turn}, rack moved {dx}");
    }
}

// ------------------------------------------------------------------------------ the drivers a rack and pinion couples

fn driver_entry(r: &Run, id: &str) -> ck_json::Json {
    let d = motion::drivers_json(&r.body, &r.asm);
    d.as_arr().unwrap().iter().find(|e| e.get_str("mate") == Some(id)).unwrap().clone()
}
fn couples_of(e: &ck_json::Json) -> Option<Vec<String>> {
    e.get_arr("couples").map(|c| c.iter().map(|s| s.as_str().unwrap().to_string()).collect())
}

#[test]
fn a_rack_and_pinion_names_the_hinge_and_the_distance_it_couples() {
    let cyl = cylp(5.0, 20.0);
    let rack = boxp(40.0, 20.0, 10.0);
    let wall = boxp(10.0, 20.0, 10.0);
    let f = vec![
        ins("F1", &cyl, r#","fixed":true"#),
        ins("F2", &cyl, r#","dx":0,"dy":0,"dz":0"#),
        ins("F3", &rack, r#","dx":-20,"dy":0,"dz":-30"#),
        ins("F4", &wall, r#","fixed":true,"dx":60,"dy":0,"dz":-30"#),
        mate("F5", "hinge", "F2.S.e1@F2.1", "F2.S.e1@F1.1", ""),
        mate("F6", "distance", "F2.S.e2@F3.1", "F2.S.e4@F4.1", r#","distance":40"#),
        mate("F7", "rackPinion", "F2.S.e1@F2.1", "F2.S.e2@F3.1", r#","radius":5,"dir":[1,0,0]"#),
    ];
    let r = run(&f);
    let e = driver_entry(&r, "F7");
    assert_eq!(couples_of(&e), Some(vec!["F5".to_string(), "F6".to_string()]), "{}", ck_json::to_string(&e));
    let ratio = e.get_f64("ratio").unwrap();
    // mm of the distance per degree of the hinge: turning the pinion moves the rack toward the wall
    assert!(near(ratio.abs(), 5.0 * std::f64::consts::PI / 180.0, 1e-12), "{ratio}");
    // what the solver does: drive the distance, the pinion's hinge turns by the change / ratio
    let mut run = motion::Runner::new(&r.body, &r.asm);
    let h = run.br.asm.mates.iter().position(|m| m.id == "F5").unwrap();
    run.solve(&[("F6".to_string(), 40.0)]).unwrap();
    let h0 = ck_model::features::mate_kinds::drive_value(&run.br, &run.br.asm.mates[h]).unwrap().to_degrees();
    run.solve(&[("F6".to_string(), 35.0)]).unwrap();
    let h1 = ck_model::features::mate_kinds::drive_value(&run.br, &run.br.asm.mates[h]).unwrap().to_degrees();
    assert!(near(h1 - h0, -5.0 / ratio, 1e-4), "hinge turned {} for -5 mm, ratio {ratio}", h1 - h0);
}

#[test]
fn a_rack_and_pinion_names_the_hinge_and_the_slot_it_couples() {
    let r = run(&slide_rack());
    let e = driver_entry(&r, "F8");
    assert_eq!(couples_of(&e), Some(vec!["F7".to_string(), "F3".to_string()]), "{}", ck_json::to_string(&e));
    let ratio = e.get_f64("ratio").unwrap();
    assert!(near(ratio.abs(), 5.0 * std::f64::consts::PI / 180.0, 1e-12), "{ratio}");
    // drive the slot: the hinge turns by value / ratio
    let mut run = motion::Runner::new(&r.body, &r.asm);
    run.solve(&[("F3".to_string(), 0.0)]).unwrap();
    let h = run.br.asm.mates.iter().position(|m| m.id == "F7").unwrap();
    let h0 = ck_model::features::mate_kinds::drive_value(&run.br, &run.br.asm.mates[h]).unwrap().to_degrees();
    run.solve(&[("F3".to_string(), 4.0)]).unwrap();
    let h1 = ck_model::features::mate_kinds::drive_value(&run.br, &run.br.asm.mates[h]).unwrap().to_degrees();
    assert!(near(h1 - h0, 4.0 / ratio, 1e-4), "hinge turned {} for 4 mm, ratio {ratio}", h1 - h0);
}
