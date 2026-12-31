//! `mbdRun` motion over time (docs/mbd.md, `dynamics`): units through the request (kg, kg mm^2, mm, s), the force
//! balance with inertia, road inputs, the energy account and the refusals, against closed forms worked out here.

use ck_json::Json;
use std::f64::consts::PI;

type V = [f64; 3];
const G: f64 = 9806.65;

fn call(msg: &str) -> Json {
    ck_wasm::engine::install();
    let body = format!(r#"{{"id":1,"msg":{msg}}}"#);
    let r = ck_server::handle(body.as_bytes());
    let jl = u32::from_le_bytes([r[0], r[1], r[2], r[3]]) as usize;
    let j = ck_json::parse(std::str::from_utf8(&r[4..4 + jl]).unwrap()).unwrap();
    assert_eq!(j.get("ok"), Some(&Json::Bool(true)), "{}", ck_json::to_string(&j));
    j.get("result").unwrap().clone()
}

fn run(msg: &str) -> (Vec<Json>, Json) {
    let r = call(msg);
    assert_eq!(r.get("error"), Some(&Json::Null), "{}", ck_json::to_string(&r));
    (r.get_arr("frames").unwrap().to_vec(), r.get("dynamics").unwrap().clone())
}

fn refused(msg: &str, code: &str, words: &str) {
    let r = call(msg);
    let e = r.get("error").unwrap();
    assert_eq!(e.get_str("code"), Some(code), "{}", ck_json::to_string(&r));
    assert!(e.get_str("message").unwrap().contains(words), "{}", ck_json::to_string(&r));
}

fn close(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() < tol, "{a} != {b}");
}
fn add(a: V, b: V) -> V {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn cross(a: V, b: V) -> V {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn v(j: &Json, key: &str) -> V {
    j.get(key).and_then(Json::as_vec3).unwrap()
}
fn item<'a>(j: &'a Json, key: &str, i: usize) -> &'a Json {
    &j.get_arr(key).unwrap()[i]
}
fn num(j: &Json, key: &str) -> f64 {
    j.get_f64(key).unwrap()
}

/// On every body the forces of the frame, inertia included, add to nothing (force, and moment about the origin).
fn balanced(frame: &Json, tol: f64, arm: f64) {
    for body in 0..frame.get_arr("bodies").unwrap().len() {
        let (mut f, mut m) = ([0.0; 3], [0.0; 3]);
        for e in frame.get_arr("forces").unwrap().iter().filter(|e| num(e, "body") == body as f64) {
            f = add(f, v(e, "force"));
            m = add(m, add(v(e, "moment"), cross(v(e, "at"), v(e, "force"))));
        }
        (0..3).for_each(|k| close(f[k], 0.0, tol));
        (0..3).for_each(|k| close(m[k], 0.0, tol * arm));
    }
}

fn ellip_k(k: f64) -> f64 {
    let (mut a, mut b) = (1.0, (1.0 - k * k).sqrt());
    for _ in 0..12 {
        (a, b) = (0.5 * (a + b), (a * b).sqrt());
    }
    PI / (2.0 * a)
}

/// A 2 kg bob on a light rod of 500 mm, hinged about y, let go at rest from `deg` degrees.
fn pendulum(deg: f64, dynamics: &str) -> String {
    let (s, c) = deg.to_radians().sin_cos();
    format!(
        r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0],"mass":2,"centre":[{},0,{}]}}],
        "joints":[{{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,1,0]}}],"dynamics":{dynamics}}}"#,
        500.0 * s,
        -500.0 * c
    )
}

#[test]
fn pendulum_period_and_rod_force_through_the_request() {
    let (l, deg, kg) = (500.0, 120.0_f64, 2.0);
    let period = 4.0 * (l / G).sqrt() * ellip_k((deg.to_radians() / 2.0).sin());
    let (frames, summary) = run(&pendulum(deg, &format!(r#"{{"duration":{period},"output":{},"tolerance":1e-10}}"#, period / 40.0)));
    assert_eq!(frames.len(), 41);
    assert_eq!(summary.get_str("method"), Some("dormandPrince54"));
    for (i, f) in frames.iter().enumerate() {
        close(num(f, "t"), i as f64 * period / 40.0, 1e-12);
        let c = v(item(f, "bodies", 0), "centre");
        let theta = c[0].atan2(-c[2]);
        // rod pull in N: m g (3 cos - 2 cos start), with m in kg
        let pull = kg * G * 1e-3 * (3.0 * theta.cos() - 2.0 * deg.to_radians().cos());
        let r = v(item(f, "joints", 0), "reaction");
        let inward = [-c[0] / l, 0.0, -c[2] / l];
        (0..3).for_each(|k| close(r[k], pull * inward[k], 1e-6));
        balanced(f, 1e-8, l);
        // gravity on the bob is m g, in N
        let weight = f.get_arr("forces").unwrap().iter().find(|e| e.get("from").unwrap().get("gravity").is_some()).unwrap();
        close(v(weight, "force")[2], -kg * G * 1e-3, 1e-12);
        let e = f.get("energy").unwrap();
        // potential: minus weight dot centre, from the start where the bob is l cos(start) below the hinge
        close(num(e, "kinetic") + num(e, "potential"), -kg * 1e-3 * G * l * deg.to_radians().cos(), 1e-5);
        assert!(num(f, "residual") < 1e-9);
    }
    // back where it started after one period, the swing at its far end
    let end = v(item(&frames[40], "bodies", 0), "centre");
    close(end[0], l * deg.to_radians().sin(), 1e-5);
    close(end[2], -l * deg.to_radians().cos(), 1e-5);
    assert!(num(&summary, "energyError") < 1e-9 * kg * 1e-3 * G * l && num(&summary, "drift") < 1e-6, "{}", ck_json::to_string(&summary));
}

#[test]
fn spring_and_mass_in_kg_and_newtons() {
    // 10 kg on 10 N/mm: 31.62 rad/s; set going at 100 mm/s from where the spring is free, no gravity
    let msg = r#"{"type":"mbdRun","bodies":[{"origin":[0,0,0],"mass":10,"velocity":[0,0,100]}],
      "joints":[{"type":"slider","a":0,"b":null,"at":[0,0,0],"axis":[0,0,1]}],
      "springs":[{"a":0,"pa":[0,0,0],"b":null,"pb":[0,0,-300],"rate":10}],
      "dampers":[{"a":0,"pa":[0,0,0],"b":null,"pb":[0,0,-300],"damping":0.0632455532}],
      "dynamics":{"duration":0.5,"output":0.01,"gravity":[0,0,0],"tolerance":1e-10}}"#;
    let (frames, _) = run(msg);
    let (w0, zeta): (f64, f64) = ((10.0f64 / 0.01).sqrt(), 0.1);
    let wd = w0 * (1.0 - zeta * zeta).sqrt();
    for f in &frames {
        let t = num(f, "t");
        let z = 100.0 / wd * (-zeta * w0 * t).exp() * (wd * t).sin();
        close(v(item(f, "bodies", 0), "centre")[2], z, 1e-6);
        let d = item(f, "dampers", 0);
        // closing speed and force N = N s/mm * mm/s
        close(num(d, "force"), 0.0632455532 * num(d, "speed"), 1e-9);
        close(num(d, "speed"), -v(item(f, "bodies", 0), "velocity")[2], 1e-9);
        let e = f.get("energy").unwrap();
        close(num(e, "kinetic") + num(e, "potential") + num(e, "dissipated"), 0.5 * 0.01 * 100.0 * 100.0, 1e-6);
        balanced(f, 1e-8, 300.0);
    }
}

#[test]
fn a_hinge_angle_road_input_and_the_torque_it_takes() {
    // a wheel of 2000 kg mm^2 about z turned by angle 0.5 a t^2 (degrees): the drive's effort is I a in N mm
    let a = 300.0_f64;
    let times: Vec<f64> = (0..=40).map(|i| i as f64 * 0.025).collect();
    let values: Vec<f64> = times.iter().map(|t| 0.5 * a * t * t).collect();
    let msg = format!(
        r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0],"mass":1,"inertia":[1000,1000,2000,0,0,0]}}],
        "joints":[{{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,0,1]}},{{"type":"drive","joint":0}}],
        "road":[{{"joint":1,"times":{times:?},"values":{values:?}}}],
        "dynamics":{{"duration":0.9,"output":0.1,"gravity":[0,0,0]}}}}"#
    );
    let (frames, _) = run(&msg);
    for f in &frames {
        let t = num(f, "t");
        close(num(item(f, "joints", 0), "angle"), 0.5 * a * t * t, 1e-6);
        close(num(item(f, "joints", 1), "effort"), 2000.0 * 1e-3 * a.to_radians(), 1e-7);
        close(v(item(f, "bodies", 0), "angularVelocity")[2], a * t, 1e-6);
        close(v(item(f, "bodies", 0), "angularAcceleration")[2], a, 1e-6);
        let e = f.get("energy").unwrap();
        close(num(e, "input"), num(e, "kinetic"), 1e-7);
    }
}

#[test]
fn a_quarter_car_settles_under_gravity_and_follows_a_bump() {
    // 250 kg on 20 N/mm to a road plate that rises 20 mm over 0.1 s from t = 0.2
    let msg = r#"{"type":"mbdRun",
      "bodies":[{"origin":[0,0,300],"mass":250},{"origin":[0,0,0]}],
      "joints":[{"type":"slider","a":0,"b":null,"at":[0,0,300],"axis":[0,0,1]},
                {"type":"slider","a":1,"b":null,"at":[0,0,0],"axis":[0,0,1]},
                {"type":"drive","body":1,"at":[0,0,0],"dir":[0,0,1]}],
      "springs":[{"a":0,"pa":[0,0,300],"b":1,"pb":[0,0,0],"rate":20}],
      "dampers":[{"a":0,"pa":[0,0,300],"b":1,"pb":[0,0,0],"damping":1.5}],
      "road":[{"joint":2,"times":[0,0.2,0.3,3],"values":[0,0,20,20]}],
      "dynamics":{"duration":3,"output":0.05,"start":"rest"}}"#;
    let (frames, summary) = run(msg);
    let sag = 250.0 * G * 1e-3 / 20.0;
    // at rest before the bump: sunk by m g / k
    for f in frames.iter().take(4) {
        close(v(item(f, "bodies", 0), "centre")[2], 300.0 - sag, 1e-6);
        close(num(item(f, "springs", 0), "force"), 250.0 * G * 1e-3, 1e-5);
        close(v(item(f, "bodies", 1), "centre")[2], 0.0, 1e-9);
    }
    // the road plate follows the input exactly
    close(v(item(&frames[5], "bodies", 1), "centre")[2], 10.0, 1e-9);
    // three seconds on, it rests 20 mm higher (the body mode decays as exp(-3 t))
    let last = frames.last().unwrap();
    close(v(item(last, "bodies", 0), "centre")[2], 320.0 - sag, 0.05);
    let e = |f: &Json| {
        let e = f.get("energy").unwrap();
        num(e, "kinetic") + num(e, "potential") + num(e, "dissipated") - num(e, "input")
    };
    for f in &frames {
        // at the default tolerance, 1e-6
        close(e(f), e(&frames[0]), 1e-7 * e(&frames[0]).abs());
        balanced(f, 1e-6, 300.0);
    }
    assert!(num(&summary, "steps") > 10.0);
}

#[test]
fn requests_without_dynamics_are_as_before() {
    // a quasi-static run is untouched by the new fields' defaults: t is the sweep fraction, no energy, no summary
    let r = call(
        r#"{"type":"mbdRun","bodies":[{"origin":[0,0,0],"mass":3}],
        "joints":[{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,1,0]},{"type":"drive","joint":0}],
        "sweep":[{"joint":1,"from":0,"to":90}],"steps":3}"#,
    );
    let frames = r.get_arr("frames").unwrap();
    assert_eq!(frames.len(), 3);
    close(num(&frames[1], "t"), 0.5, 1e-15);
    assert!(frames[1].get("energy").is_none() && r.get("dynamics").is_none());
    // no weight: mass is not used without dynamics
    close(num(item(&frames[1], "joints", 1), "effort"), 0.0, 1e-12);
}

#[test]
fn refusals() {
    let hinge = r#""joints":[{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,1,0]},{"type":"drive","joint":0}]"#;
    refused(&format!(r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0]}}],{hinge},"road":[{{"joint":1,"times":[0],"values":[0]}}]}}"#), "badInput", "dynamics");
    refused(&format!(r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0]}}],{hinge},"sweep":[{{"joint":1,"from":0,"to":9}}],"dynamics":{{"duration":1}}}}"#), "badInput", "no sweep");
    refused(r#"{"type":"mbdRun","bodies":[{"origin":[0,0,0],"inertia":[1,1,5,0,0,0]}],"dynamics":{"duration":1}}"#, "badInput", "inertia");
    refused(r#"{"type":"mbdRun","bodies":[{"origin":[0,0,0],"mass":1}],"dynamics":{"duration":1,"output":0.0001}}"#, "badInput", "frames");
    refused(r#"{"type":"mbdRun","bodies":[{"origin":[0,0,0],"mass":1}],"dynamics":{"duration":1,"tolerance":0.5}}"#, "badInput", "tolerance");
    refused(&format!(r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0]}}],{hinge},"road":[{{"joint":0,"times":[0],"values":[0]}}],"dynamics":{{"duration":1}}}}"#), "badInput", "drive");
    refused(&format!(r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0]}}],{hinge},"road":[{{"joint":1,"times":[0,0],"values":[0,1]}}],"dynamics":{{"duration":1}}}}"#), "badInput", "rising");
    // a body with no mass that a load pushes along a free motion: nothing is made up for it
    refused(
        r#"{"type":"mbdRun","bodies":[{"origin":[0,0,0]}],"joints":[{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,1,0]}],
        "loads":[{"body":0,"at":[100,0,0],"force":[0,0,-5]}],"dynamics":{"duration":1}}"#,
        "unsolved",
        "body 0",
    );
    // a run longer than the arithmetic allows ends in good order, with the frames it reached
    let r = call(&pendulum(90.0, r#"{"duration":100000,"output":100,"tolerance":1e-12}"#));
    let e = r.get("error").unwrap();
    assert_eq!(e.get_str("code"), Some("unsolved"));
    assert!(e.get_str("message").unwrap().contains("arithmetic"), "{}", ck_json::to_string(e));
    let reached = r.get_arr("frames").unwrap().len();
    assert!((1..1001).contains(&reached) && num(e, "frame") == reached as f64, "{reached}");
    // with no push, a body with no mass is left as it is
    let (frames, _) = run(r#"{"type":"mbdRun","bodies":[{"origin":[0,0,0]}],"joints":[{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,1,0]}],"dynamics":{"duration":1,"output":0.5}}"#);
    assert_eq!(frames.len(), 3);
}

/// A light link between two ball joints carrying a bob (a point mass), the link itself with no mass or with its mass
/// at its middle but no inertia: nothing makes the link spin about its own line or the bob turn. Both have a motion
/// with nothing behind it, so neither is `determined`; the bob swings as a spherical pendulum on a rod.
#[test]
fn a_light_link_between_ball_joints_is_not_made_to_spin() {
    let l = 400.0;
    // the link turns with the bob about the ground ball at 2 rad/s: its centre moves at 400 mm/s
    for link in [r#""mass":0"#, r#""mass":0.5,"centre":[200,0,0],"velocity":[0,400,0],"angularVelocity":[0,0,114.59155902616465]"#] {
        let msg = format!(
            r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0],{link}}},{{"origin":[{l},0,0],"mass":2,"velocity":[0,800,0]}}],
            "joints":[{{"type":"ball","a":0,"b":null,"at":[0,0,0]}},{{"type":"ball","a":1,"b":0,"at":[{l},0,0]}}],
            "dynamics":{{"duration":1,"output":0.05,"tolerance":1e-9}}}}"#
        );
        let (frames, _) = run(&msg);
        assert_eq!(frames.len(), 21);
        let total = |f: &Json| {
            let e = f.get("energy").unwrap();
            num(e, "kinetic") + num(e, "potential") + num(e, "dissipated") - num(e, "input")
        };
        for f in &frames {
            let bob = v(item(f, "bodies", 1), "centre");
            close((bob[0] * bob[0] + bob[1] * bob[1] + bob[2] * bob[2]).sqrt(), l, 1e-6);
            let u = bob.map(|x| x / l);
            let w0 = v(item(f, "bodies", 0), "angularVelocity");
            let w1 = v(item(f, "bodies", 1), "angularVelocity");
            close(w0[0] * u[0] + w0[1] * u[1] + w0[2] * u[2], 0.0, 1e-6);
            (0..3).for_each(|k| close(w1[k], 0.0, 1e-6));
            close(total(f), total(&frames[0]), 1e-7 * (2e-3 * G * l));
            assert_eq!(f.get_bool("determined"), Some(false));
            assert_eq!(item(f, "bodies", 1).get_bool("determined"), Some(false));
        }
        // the bob has swung down
        assert!(v(item(&frames[20], "bodies", 1), "centre")[2] < -100.0);
    }
}

/// A parallelogram four-bar spinning freely passes its change points (all bars in line), where it may go on as a
/// parallelogram or cross over. Each frame after a pass says `singular`, whichever way it went.
#[test]
fn a_spinning_parallelogram_flags_every_change_point_it_passes() {
    let (l, d) = (100.0, 200.0);
    let (s, c) = 30f64.to_radians().sin_cos();
    let tip = [l * c, 0.0, l * s];
    let b = [tip[0] + d, 0.0, tip[2]];
    let w = 720.0_f64;
    let wr = w.to_radians();
    // turning about +y at w: velocity w x r = (wr z, 0, -wr x)
    let vel = |p: V| [wr * p[2], 0.0, -wr * p[0]];
    let half = |p: V, q: V| [(p[0] + q[0]) / 2.0, 0.0, (p[2] + q[2]) / 2.0];
    let (c0, c1, c2) = (half([0.0; 3], tip), half(tip, b), half([d, 0.0, 0.0], b));
    let vc2 = vel([c2[0] - d, 0.0, c2[2]]);
    for tolerance in [1e-6, 1e-9] {
        let msg = format!(
            r#"{{"type":"mbdRun","bodies":[
            {{"origin":[0,0,0],"mass":1,"centre":{c0:?},"inertia":[100,900,900,0,0,0],"angularVelocity":[0,{w},0],"velocity":{v0:?}}},
            {{"origin":{tip:?},"mass":2,"centre":{c1:?},"inertia":[100,7000,7000,0,0,0],"velocity":{v1:?}}},
            {{"origin":[{d},0,0],"mass":1,"centre":{c2:?},"inertia":[100,900,900,0,0,0],"angularVelocity":[0,{w},0],"velocity":{vc2:?}}}],
            "joints":[{{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,1,0]}},
                      {{"type":"hinge","a":1,"b":0,"at":{tip:?},"axis":[0,1,0]}},
                      {{"type":"hinge","a":2,"b":null,"at":[{d},0,0],"axis":[0,1,0]}},
                      {{"type":"hinge","a":1,"b":2,"at":{b:?},"axis":[0,1,0]}}],
            "dynamics":{{"duration":2,"output":0.01,"tolerance":{tolerance}}}}}"#,
            v0 = vel(c0),
            v1 = vel(tip),
        );
        let (frames, _) = run(&msg);
        let angle = |f: &Json| num(item(f, "joints", 0), "angle");
        let mut passes = 0;
        for k in 1..frames.len() {
            // the crank, 30 degrees up at the start and turning down, lies along the ground line at 30 + 180 n
            let (a, b) = (angle(&frames[k - 1]) - 30.0, angle(&frames[k]) - 30.0);
            if (a / 180.0).floor() != (b / 180.0).floor() {
                passes += 1;
                assert_eq!(frames[k].get_bool("singular"), Some(true), "tolerance {tolerance}, frame {k}: {a} to {b}");
            }
        }
        assert!(passes >= 4, "{passes}");
        // and not where it is plainly a parallelogram away from them
        for f in &frames {
            let (a0, a2) = (angle(f), num(item(f, "joints", 2), "angle"));
            let off = (a0 - 30.0).rem_euclid(180.0);
            if (a0 - a2).abs() < 1e-3 && off > 25.0 && off < 155.0 {
                assert_eq!(f.get_bool("singular"), Some(false), "tolerance {tolerance}, at {a0}");
            }
        }
    }
}

/// An anti-roll bar between two arms on hinges that are not parallel to it (or to each other): the arms also turn
/// against each other about other axes, and the bar's couple is still exactly the fall of its stored energy, so the
/// energy account closes as the swing grows.
#[test]
fn an_anti_roll_bar_between_tilted_hinges_keeps_the_energy() {
    for tilt in [0.3_f64, 1.0] {
        // 300 degrees/s about the first hinge's axis, its centre moving with it
        let w = 300.0 / tilt.hypot(1.0);
        // the centre 300 below the hinge: it moves at omega x (0, 0, -300) = (0, 300 omega_x, 0)
        let (spin, speed) = (format!("[{w},0,{}]", w * tilt), format!("[0,{},0]", 300.0 * w.to_radians()));
        let msg = format!(
            r#"{{"type":"mbdRun","bodies":[
            {{"origin":[0,500,0],"mass":5,"centre":[0,500,-300],"inertia":[1e5,1e5,1e4,0,0,0],"angularVelocity":{spin},"velocity":{speed}}},
            {{"origin":[0,-500,0],"mass":5,"centre":[0,-500,-300],"inertia":[1e5,1e5,1e4,0,0,0]}}],
            "joints":[{{"type":"hinge","a":0,"b":null,"at":[0,500,0],"axis":[1,0,{tilt}]}},
                      {{"type":"hinge","a":1,"b":null,"at":[0,-500,0],"axis":[1,0,-{tilt}]}}],
            "antiRollBars":[{{"a":0,"b":1,"axis":[1,0,0],"rate":20}}],
            "dynamics":{{"duration":2,"output":0.02,"tolerance":1e-10,"gravity":[0,0,0]}}}}"#
        );
        let (frames, summary) = run(&msg);
        let total = |f: &Json| {
            let e = f.get("energy").unwrap();
            num(e, "kinetic") + num(e, "potential")
        };
        let start = total(&frames[0]);
        let swing = frames.iter().fold(0.0_f64, |w, f| w.max(num(item(f, "antiRollBars", 0), "twist").abs()));
        assert!(swing > 20.0, "{swing}");
        for f in &frames {
            close(total(f), start, 1e-8 * start);
        }
        assert!(num(&summary, "energyError") < 1e-8 * start);
    }
}

/// A road input with rates at its ends starts the drive moving and keeps it moving past the last sample; a whole
/// vehicle body's inertia (over 1e7 kg mm^2) is taken. With no starting velocity given at all the drive's starting
/// rate sets it (and `startChange` says by how much); a velocity given against it is refused.
#[test]
fn a_road_input_can_start_and_end_moving() {
    let msg = |velocity: &str| {
        format!(
            r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0],"mass":1200,"inertia":[5e8,2e9,2.2e9,0,0,0]{velocity}}}],
        "joints":[{{"type":"slider","a":0,"b":null,"at":[0,0,0],"axis":[1,0,0]}},{{"type":"drive","body":0,"at":[0,0,0],"dir":[1,0,0]}}],
        "road":[{{"joint":1,"times":[0,0.5,1],"values":[0,50,100],"startRate":100,"endRate":100}}],
        "dynamics":{{"duration":1.5,"output":0.25,"gravity":[0,0,0]}}}}"#
        )
    };
    for (velocity, change) in [(r#","velocity":[100,0,0]"#, 0.0), ("", 100.0)] {
        let r = call(&msg(velocity));
        assert_eq!(r.get("error"), Some(&Json::Null), "{}", ck_json::to_string(&r));
        let frames = r.get_arr("frames").unwrap();
        close(num(r.get("dynamics").unwrap(), "startChange"), change, 1e-9);
        assert_eq!(frames.len(), 7);
        for (k, f) in frames.iter().enumerate() {
            let t = 0.25 * k as f64;
            let b = item(f, "bodies", 0);
            close(v(b, "pos")[0], 100.0 * t, 1e-6);
            close(v(b, "velocity")[0], 100.0, 1e-6);
            close(num(item(f, "joints", 1), "effort"), 0.0, 1e-6);
        }
    }
    let r = call(&msg(r#","velocity":[-100,0,0]"#));
    assert_eq!(r.get("error").and_then(|e| e.get_str("code")), Some("badInput"), "{}", ck_json::to_string(&r));
}
