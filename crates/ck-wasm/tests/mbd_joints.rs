//! `mbdRun`'s sliding, universal, gear and rack joints (docs/mbd.md), against closed forms worked out here.

use ck_json::Json;

type V = [f64; 3];

fn call(msg: &str) -> Json {
    ck_wasm::engine::install();
    let body = format!(r#"{{"id":1,"msg":{msg}}}"#);
    let r = ck_server::handle(body.as_bytes());
    let jl = u32::from_le_bytes([r[0], r[1], r[2], r[3]]) as usize;
    let j = ck_json::parse(std::str::from_utf8(&r[4..4 + jl]).unwrap()).unwrap();
    assert_eq!(j.get("ok"), Some(&Json::Bool(true)), "{}", ck_json::to_string(&j));
    j.get("result").unwrap().clone()
}

/// The frames of a run that must not end in an error.
fn run(msg: &str) -> Vec<Json> {
    let r = call(msg);
    assert_eq!(r.get("error"), Some(&Json::Null), "{}", ck_json::to_string(&r));
    r.get_arr("frames").unwrap().to_vec()
}

fn close(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() < tol, "{a} != {b}");
}
fn close3(a: V, b: V, tol: f64) {
    (0..3).for_each(|k| assert!((a[k] - b[k]).abs() < tol, "{a:?} != {b:?}"));
}
fn add(a: V, b: V) -> V {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}fn scale(a: V, s: f64) -> V {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V, b: V) -> V {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}fn v(j: &Json, key: &str) -> V {
    j.get(key).and_then(Json::as_vec3).unwrap()
}
fn item<'a>(j: &'a Json, key: &str, i: usize) -> &'a Json {
    &j.get_arr(key).unwrap()[i]
}
fn num(j: &Json, key: &str) -> f64 {
    j.get_f64(key).unwrap()
}

/// Force and moment (about the world origin) on every body of a held frame add to nothing.
fn balanced(frame: &Json, tol: f64) {
    assert_eq!(frame.get_bool("held"), Some(true));
    for body in 0..frame.get_arr("bodies").unwrap().len() {
        let (mut f, mut m) = ([0.0; 3], [0.0; 3]);
        for e in frame.get_arr("forces").unwrap().iter().filter(|e| num(e, "body") == body as f64) {
            f = add(f, v(e, "force"));
            m = add(m, add(v(e, "moment"), cross(v(e, "at"), v(e, "force"))));
        }
        close3(f, [0.0; 3], tol);
        close3(m, [0.0; 3], tol * 1000.0);
    }
}

/// Crank 100 about z, rod 300, a block sliding along x. Returns the request with `drive` as joint 2.
fn slider_crank(angle: f64, drive: &str, rest: &str) -> String {
    let r = 100.0_f64;
    let pin = [r * angle.cos(), r * angle.sin(), 0.0];
    let x = block(angle);
    format!(
        r#"{{"type":"mbdRun",
        "bodies":[{{"origin":[0,0,0]}},{{"origin":[{x},0,0]}}],
        "joints":[{{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,0,1]}},
                  {{"type":"slider","a":1,"b":null,"at":[{x},0,0],"axis":[1,0,0]}},
                  {drive},
                  {{"type":"link","a":0,"pa":{pin:?},"b":1,"pb":[{x},0,0]}}]{rest}}}"#
    )
}

/// Where the block is at crank angle `t`.
fn block(t: f64) -> f64 {
    let (r, l) = (100.0_f64, 300.0_f64);
    r * t.cos() + (l * l - (r * t.sin()).powi(2)).sqrt()
}

fn block_per_radian(t: f64) -> f64 {
    let (r, l) = (100.0_f64, 300.0_f64);
    -r * t.sin() - r * r * t.sin() * t.cos() / (l * l - (r * t.sin()).powi(2)).sqrt()
}

#[test]
fn slider_crank_follows_the_closed_form() {
    let t0 = 40f64.to_radians();
    let (pin_y, x0) = (100.0 * t0.sin(), block(t0));
    let drive = format!(r#"{{"type":"drive","body":0,"at":[{},{pin_y},0],"dir":[0,1,0]}}"#, 100.0 * t0.cos());
    // 500 N back along the slide, on the block
    let rest = format!(r#","loads":[{{"body":1,"at":[{x0},0,0],"force":[-500,0,0]}}],"sweep":[{{"joint":2,"from":-90,"to":90}}],"steps":13"#);
    for (k, f) in run(&slider_crank(t0, &drive, &rest)).iter().enumerate() {
        let y = -90.0 + 15.0 * k as f64;
        let t = (y / 100.0).asin();
        // at the ends the drive is at a dead centre of its own
        let block_now = v(item(f, "bodies", 1), "pos")[0];
        close(block_now, block(t), 1e-6);
        close(num(item(f, "joints", 1), "travel"), block(t) - x0, 1e-6);
        if k == 0 || k == 12 {
            continue;
        }
        balanced(f, 1e-6);
        // virtual work: effort dy = 500 dx
        close(num(item(f, "joints", 2), "effort"), 500.0 * block_per_radian(t) / (100.0 * t.cos()), 1e-6);
    }
}

#[test]
fn a_slider_carries_force_and_moment_and_is_free_along_its_axis() {
    // held along z by a drive, with a load off to the side
    let msg = r#"{"type":"mbdRun","bodies":[{"origin":[0,0,0]}],
        "joints":[{"type":"slider","a":0,"b":null,"at":[0,0,0],"axis":[0,0,1]},
                  {"type":"drive","body":0,"at":[0,0,0],"dir":[0,0,1]}],
        "loads":[{"body":0,"at":[200,0,50],"force":[30,70,-90]}]}"#;
    let f = &run(msg)[0];
    balanced(f, 1e-8);
    close3(v(item(f, "joints", 0), "reaction"), [-30.0, -70.0, 0.0], 1e-8);
    close3(v(item(f, "joints", 0), "moment"), scale(cross([200.0, 0.0, 50.0], [30.0, 70.0, -90.0]), -1.0), 1e-6);
    close(num(item(f, "joints", 1), "effort"), 90.0, 1e-8);

    let free = msg.replace(r#",
                  {"type":"drive","body":0,"at":[0,0,0],"dir":[0,0,1]}"#, "");
    let f = &run(&free)[0];
    assert_eq!((f.get_bool("determined"), f.get_bool("balanced")), (Some(false), Some(false)));
}

/// Shafts at 30 degrees; the output carries a constant torque.
fn cardan(sweep: &str) -> String {
    let b = 30f64.to_radians();
    let s = [b.cos(), b.sin(), 0.0];
    let out = scale(s, 100.0);
    format!(
        r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0]}},{{"origin":[0,0,0]}}],
        "joints":[{{"type":"hinge","a":0,"b":null,"at":[-100,0,0],"axis":[1,0,0]}},
                  {{"type":"hinge","a":1,"b":null,"at":{out:?},"axis":{s:?}}},
                  {{"type":"universal","a":0,"b":1,"at":[0,0,0],"pinA":[0,1,0],"pinB":[0,0,1]}}{sweep}}}"#
    )
}

#[test]
fn a_cardan_joint_has_its_output_angle_ratio_and_torque() {
    let b = 30f64.to_radians();
    let s = [b.cos(), b.sin(), 0.0];
    let drive = format!(
        r#",{{"type":"drive","joint":0}}],"antiRollBars":[{{"a":1,"b":null,"axis":{s:?},"rate":0,"preload":5000}}],
        "sweep":[{{"joint":3,"from":0,"to":360}}],"steps":25"#
    );
    for (k, f) in run(&cardan(&drive)).iter().enumerate() {
        let t = (15.0 * k as f64).to_radians();
        close(num(item(f, "joints", 0), "angle"), t.to_degrees(), 1e-7);
        // tan(out) = tan(in) / cos(b), on the same turn
        let mut out = t.sin().atan2(b.cos() * t.cos());
        out += ((t - out) / std::f64::consts::TAU).round() * std::f64::consts::TAU;
        close(num(item(f, "joints", 1), "angle"), out.to_degrees(), 1e-7);
        let ratio = b.cos() / (1.0 - (b.sin() * t.cos()).powi(2));
        let effort = num(item(f, "joints", 3), "effort");
        close(effort, 5000.0 * ratio, 1e-6);
        balanced(f, 1e-6);
        // the cross passes on a couple square to both pins (two bearings and the cross share the rest, which statics
        // leaves open)
        let m = v(item(f, "joints", 2), "moment");
        close(m[0], -effort, 1e-6);
        close(dot(m, [0.0, t.cos(), t.sin()]), 0.0, 1e-6);
    }
    let f = &run(&cardan("]"))[0];
    assert_eq!(f.get_bool("determined"), Some(false));
}

#[test]
fn a_driven_hinge_angle_counts_whole_turns() {
    let msg = r#"{"type":"mbdRun","bodies":[{"origin":[0,0,0]}],
        "joints":[{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,0,1]},{"type":"drive","joint":0}],
        "loads":[{"body":0,"at":[100,0,0],"force":[0,-20,0]}],
        "sweep":[{"joint":1,"from":-720,"to":750}],"steps":2}"#;
    let frames = run(msg);
    for (f, want) in frames.iter().zip([-720.0_f64, 750.0]) {
        close(num(item(f, "joints", 0), "angle"), want, 1e-8);
        close(num(item(f, "joints", 1), "effort"), 2000.0 * want.to_radians().cos(), 1e-6);
        balanced(f, 1e-8);
    }
}

/// Sun (30) driven, planet (20) on an arm, ring (70) fixed; the arm carries a torque of 5000.
fn epicyclic(drive: &str) -> String {
    format!(
        r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0]}},{{"origin":[0,0,0]}},{{"origin":[50,0,0]}}],
        "joints":[{{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,0,1]}},
                  {{"type":"hinge","a":1,"b":0,"at":[0,0,0],"axis":[0,0,1]}},
                  {{"type":"hinge","a":2,"b":0,"at":[50,0,0],"axis":[0,0,1]}},
                  {{"type":"hinge","a":null,"b":0,"at":[0,0,0],"axis":[0,0,1]}},
                  {{"type":"gear","jointA":1,"jointB":2,"at":[30,0,0]}},
                  {{"type":"gear","jointA":3,"jointB":2,"at":[70,0,0]}},
                  {{"type":"hinge","a":1,"b":null,"at":[0,0,0],"axis":[0,0,1]}}{drive}],
        "antiRollBars":[{{"a":0,"b":null,"axis":[0,0,1],"rate":0,"preload":5000}}]{sweep}}}"#,
        sweep = if drive.is_empty() { "" } else { r#","sweep":[{"joint":7,"from":0,"to":720}],"steps":5"# }
    )
}

#[test]
fn an_epicyclic_train_has_its_ratio_and_tooth_forces() {
    for (k, f) in run(&epicyclic(r#",{"type":"drive","joint":6}"#)).iter().enumerate() {
        let sun = 180.0 * k as f64;
        let arm = 0.3 * sun;
        close(num(item(f, "joints", 6), "angle"), sun, 1e-7);
        close(num(item(f, "joints", 0), "angle"), arm, 1e-7);
        close(num(item(f, "joints", 2), "angle"), -1.5 * (sun - arm), 1e-7);
        close(num(item(f, "joints", 4), "ratio"), -1.5, 1e-9);
        close(num(item(f, "joints", 5), "ratio"), 3.5, 1e-9);
        balanced(f, 1e-6);
        close(num(item(f, "joints", 7), "effort"), 1500.0, 1e-6);
        // 1500 at the sun's radius of 30, the same at both meshes; the planet's bearing takes both
        close(num(item(f, "joints", 4), "force"), -50.0, 1e-6);
        close(num(item(f, "joints", 5), "force"), -50.0, 1e-6);
        let a = arm.to_radians();
        close3(v(item(f, "joints", 2), "reaction"), [100.0 * a.sin(), -100.0 * a.cos(), 0.0], 1e-6);
    }
    // with nothing to hold the sun the torque spins the train
    assert_eq!(call(&epicyclic("")).get("error").and_then(|e| e.get_str("code")), Some("unsolved"));
}

#[test]
fn a_belt_ties_angles_and_passes_torque() {
    let msg = r#"{"type":"mbdRun","bodies":[{"origin":[0,0,0]},{"origin":[200,0,0]}],
        "joints":[{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,1,0]},
                  {"type":"hinge","a":1,"b":null,"at":[200,0,0],"axis":[0,1,0]},
                  {"type":"gear","jointA":0,"jointB":1,"ratio":2.5},
                  {"type":"drive","joint":0}],
        "antiRollBars":[{"a":1,"b":null,"axis":[0,1,0],"rate":0,"preload":800}],
        "sweep":[{"joint":3,"from":0,"to":1000}],"steps":3}"#;
    for (k, f) in run(msg).iter().enumerate() {
        close(num(item(f, "joints", 1), "angle"), 1250.0 * k as f64, 1e-7);
        close(num(item(f, "joints", 2), "torque"), 800.0, 1e-8);
        close(num(item(f, "joints", 3), "effort"), 2000.0, 1e-8);
        balanced(f, 1e-8);
    }
}

/// A pinion of radius 20 about y over a rack sliding along x, with 100 N on the rack.
fn rack(extra: &str) -> String {
    format!(
        r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0]}},{{"origin":[0,0,-20]}}],
        "joints":[{{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,1,0]}},
                  {{"type":"slider","a":1,"b":null,"at":[0,0,-20],"axis":[1,0,0]}},
                  {{"type":"rack","pinion":0,"slider":1,"at":[0,0,-20]}}{extra},
        "loads":[{{"body":1,"at":[0,0,-30],"force":[100,0,0]}}]}}"#
    )
}

#[test]
fn a_rack_travels_with_its_pinion_and_carries_the_tooth_force() {
    let turned = rack(r#",{"type":"drive","joint":0}],"sweep":[{"joint":3,"from":0,"to":720}],"steps":5"#);
    for (k, f) in run(&turned).iter().enumerate() {
        let t = (180.0 * k as f64).to_radians();
        close(num(item(f, "joints", 1), "travel"), -20.0 * t, 1e-7);
        close(num(item(f, "joints", 2), "travel"), -20.0 * t, 1e-7);
        close(num(item(f, "joints", 2), "force"), -100.0, 1e-7);
        close(num(item(f, "joints", 3), "effort"), 2000.0, 1e-6);
        balanced(f, 1e-6);
    }
    // the rack pushed: the pinion turns back through whole turns
    let pushed = rack(r#",{"type":"drive","body":1,"at":[0,0,-20],"dir":[1,0,0]}],"sweep":[{"joint":3,"from":0,"to":500}],"steps":3"#);
    let f = run(&pushed).pop().unwrap();
    close(num(item(&f, "joints", 0), "angle"), -25f64.to_degrees(), 1e-7);
    close(num(item(&f, "joints", 3), "effort"), -100.0, 1e-7);
    balanced(&f, 1e-6);
    assert_eq!(run(&rack("]"))[0].get_bool("determined"), Some(false));
}

#[test]
fn bad_joints_are_refused() {
    let hinge = r#"{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,0,1]},{"type":"hinge","a":1,"b":null,"at":[50,0,0],"axis":[0,0,1]}"#;
    for bad in [
        r#"{"type":"slider","a":0,"b":null,"at":[0,0,0],"axis":[0,0,0]}"#,
        r#"{"type":"universal","a":0,"b":1,"at":[0,0,0],"pinA":[1,0,0],"pinB":[1,1,0]}"#,
        r#"{"type":"universal","a":0,"b":1,"at":[0,0,0],"pinA":[1,0,0]}"#,
        r#"{"type":"drive","joint":2}"#,
        r#"{"type":"drive","joint":7}"#,
        r#"{"type":"gear","jointA":0,"jointB":1}"#,
        r#"{"type":"gear","jointA":0,"jointB":1,"at":[30,0,0],"ratio":2}"#,
        r#"{"type":"gear","jointA":0,"jointB":0,"ratio":2}"#,
        r#"{"type":"gear","jointA":0,"jointB":1,"ratio":0}"#,
        r#"{"type":"gear","jointA":0,"jointB":1,"ratio":1000}"#,
        r#"{"type":"gear","jointA":0,"jointB":1,"at":[30,9,0]}"#,
        r#"{"type":"gear","jointA":0,"jointB":1,"at":[0,0,0]}"#,
        r#"{"type":"gear","jointA":0,"jointB":2,"ratio":2}"#,
        r#"{"type":"rack","pinion":0,"slider":1,"at":[0,20,0]}"#,
        r#"{"type":"sliding","a":0,"b":null,"at":[0,0,0],"axis":[0,0,1]}"#,
    ] {
        let msg = format!(r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0]}},{{"origin":[50,0,0]}}],"joints":[{hinge},{bad}]}}"#);
        assert_eq!(call(&msg).get("error").and_then(|e| e.get_str("code")), Some("badInput"), "{bad}");
    }
    // a different carrier
    let msg = r#"{"type":"mbdRun","bodies":[{"origin":[0,0,0]},{"origin":[50,0,0]}],
        "joints":[{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,0,1]},
                  {"type":"hinge","a":1,"b":0,"at":[50,0,0],"axis":[0,0,1]},
                  {"type":"gear","jointA":0,"jointB":1,"at":[30,0,0]}]}"#;
    assert_eq!(call(msg).get("error").and_then(|e| e.get_str("code")), Some("badInput"));
    let msg = r#"{"type":"mbdRun","bodies":[{"origin":[0,0,0]}],
        "joints":[{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,0,1]},{"type":"drive","joint":0}],
        "sweep":[{"joint":1,"from":0,"to":40000}],"steps":2}"#;
    assert_eq!(call(msg).get("error").and_then(|e| e.get_str("code")), Some("badInput"));
}

/// Two equal cranks and a coupler as long as the ground: flat at height 0, where two motions cross.
#[test]
fn a_singular_point_is_flagged_on_it_and_between_frames() {
    let (s, c) = 30f64.to_radians().sin_cos();
    let msg = |steps: usize| {
        format!(
            r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0]}},{{"origin":[320,0,0]}}],
            "joints":[{{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,1,0]}},
                      {{"type":"hinge","a":1,"b":null,"at":[320,0,0],"axis":[0,1,0]}},
                      {{"type":"link","a":0,"pa":[{x},0,{z}],"b":1,"pb":[{x2},0,{z}]}},
                      {{"type":"drive","body":0,"at":[{x},0,{z}],"dir":[0,0,1]}}],
            "sweep":[{{"joint":3,"from":50,"to":-50}}],"steps":{steps}}}"#,
            x = 100.0 * c,
            x2 = 320.0 + 100.0 * c,
            z = 100.0 * s,
        )
    };
    for steps in [2, 20, 21, 101] {
        let flags: Vec<bool> = run(&msg(steps)).iter().map(|f| f.get_bool("singular").unwrap()).collect();
        assert_eq!(flags.iter().filter(|&&f| f).count(), 1, "{steps}: {flags:?}");
        // on the first frame at or past the flat position
        assert!(flags[steps / 2], "{steps}: {flags:?}");
    }
}

/// A spring from a pivoted arm to a point past its pivot: pushed over, the arm snaps through.
#[test]
fn a_snap_through_is_flagged_and_a_smooth_sweep_is_not() {
    let msg = |to: f64, steps: usize| {
        format!(
            r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0]}}],
            "joints":[{{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,1,0]}}],
            "springs":[{{"a":0,"pa":[400,0,0],"b":null,"pb":[800,0,0],"rate":10,"preload":60}}],
            "antiRollBars":[{{"a":0,"b":null,"axis":[0,1,0],"rate":20}}],
            "loads":[{{"body":0,"at":[400,0,0],"force":[0,0,150]}}],
            "sweep":[{{"load":0,"from":[0,0,150],"to":[0,0,{to}]}}],"steps":{steps}}}"#
        )
    };
    let frames = run(&msg(-150.0, 31));
    let angle = |f: &Json| item(f, "antiRollBars", 0).get_f64("twist").unwrap();
    // over the top: the arm goes from one side to the other between two loads
    for pair in frames.windows(2) {
        let snap = angle(&pair[0]) * angle(&pair[1]) < 0.0;
        assert_eq!(pair[1].get_bool("jumped"), Some(snap), "{} {}", angle(&pair[0]), angle(&pair[1]));
    }
    assert_eq!(frames.iter().filter(|f| f.get_bool("jumped") == Some(true)).count(), 1);
    // the same arm with a stiff bar turns a long way without a break
    let smooth = msg(-4000.0, 3).replace("\"rate\":20}", "\"rate\":3000}");
    for f in run(&smooth) {
        assert_eq!((f.get_bool("jumped"), f.get_bool("singular")), (Some(false), Some(false)));
    }
}

/// An arm on a torsion bar, its tip driven by height to close under the dead centre at the top.
#[test]
fn a_wheel_rate_close_to_a_dead_centre_is_still_right() {
    let (r, k) = (400.0_f64, 5000.0_f64.to_degrees());
    for cos in [0.5_f64, 0.02, 3e-3, 1e-3] {
        let t = cos.acos();
        let z = r * t.sin();
        let msg = format!(
            r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0]}}],
            "joints":[{{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,1,0]}},
                      {{"type":"drive","body":0,"at":[400,0,0],"dir":[0,0,1]}}],
            "antiRollBars":[{{"a":0,"b":null,"axis":[0,1,0],"rate":5000}}],
            "probes":[{{"type":"wheel","body":0,"centre":[400,0,0],"axis":[0,1,0],"lower":[400,0,-10],"upper":[400,0,10],"drive":1}}],
            "sweep":[{{"joint":1,"from":0,"to":{z}}}],"steps":41}}"#
        );
        let f = run(&msg).pop().unwrap();
        // the force at the wheel is k t / (r cos t); its slope over the height r sin t
        let want = k * (1.0 + t * t.tan()) / (r * cos).powi(2);
        let got = num(item(&f, "probes", 0), "barRate");
        assert!((got / want - 1.0).abs() < 2e-3, "{cos}: {got} {want}");
    }
}
