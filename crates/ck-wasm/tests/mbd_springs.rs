//! `mbdRun` with springs, dampers, stops and anti-roll bars, and the motion ratio, wheel rate and roll centre
//! (docs/mbd.md), through the full server path and checked against closed forms worked out here.

use ck_json::Json;

type V = [f64; 3];
type P = [f64; 2];

fn call(msg: &str) -> Json {
    ck_wasm::engine::install();
    let body = format!(r#"{{"id":1,"msg":{msg}}}"#);
    let r = ck_server::handle(body.as_bytes());
    let jl = u32::from_le_bytes([r[0], r[1], r[2], r[3]]) as usize;
    let j = ck_json::parse(std::str::from_utf8(&r[4..4 + jl]).unwrap()).unwrap();
    assert_eq!(j.get("ok"), Some(&Json::Bool(true)), "{}", ck_json::to_string(&j));
    j.get("result").unwrap().clone()
}

fn run(msg: &str) -> Vec<Json> {
    let r = call(msg);
    assert_eq!(r.get("error"), Some(&Json::Null), "{}", ck_json::to_string(r.get("error").unwrap()));
    r.get_arr("frames").unwrap().to_vec()
}

fn close(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() < tol, "{a} != {b}");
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
fn first(j: &Json, key: &str) -> f64 {
    j.get_arr(key).unwrap()[0].as_f64().unwrap()
}

/// Force and moment (about the world origin) on every body of a held frame add to nothing.
fn balanced(frame: &Json, tol: f64) {
    assert_eq!(frame.get_bool("held"), Some(true));
    for body in 0..frame.get_arr("bodies").unwrap().len() {
        let mut sum = [0.0; 6];
        for e in frame.get_arr("forces").unwrap().iter().filter(|e| num(e, "body") == body as f64) {
            let (a, f, m) = (v(e, "at"), v(e, "force"), v(e, "moment"));
            let r = [a[1] * f[2] - a[2] * f[1], a[2] * f[0] - a[0] * f[2], a[0] * f[1] - a[1] * f[0]];
            (0..3).for_each(|k| {
                sum[k] += f[k];
                sum[k + 3] += m[k] + r[k];
            });
        }
        (0..3).for_each(|k| close(sum[k], 0.0, tol));
        (3..6).for_each(|k| close(sum[k], 0.0, tol * 1000.0));
    }
}

fn bisect(mut lo: f64, mut hi: f64, f: impl Fn(f64) -> f64) -> f64 {
    let rising = f(hi) > f(lo);
    for _ in 0..80 {
        let mid = 0.5 * (lo + hi);
        if (f(mid) > 0.0) == rising {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    0.5 * (lo + hi)
}

fn diff(x: f64, f: impl Fn(f64) -> f64) -> f64 {
    let h = 1e-3;
    (f(x - 2.0 * h) - 8.0 * f(x - h) + 8.0 * f(x + h) - f(x + 2.0 * h)) / (12.0 * h)
}

fn dist(a: P, b: P) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

const K: f64 = 40.0;
const PRE: f64 = 500.0;

/// The lever's spring: from 250 along the arm down to a ground point 300 below. Compression at arm angle `t`.
fn lever_squeeze(t: f64) -> f64 {
    300.0 - dist([250.0 * t.cos(), 250.0 * t.sin()], [250.0, -300.0])
}
fn lever_force(c: f64) -> f64 {
    PRE + K * c + 200.0 * (c - 30.0).max(0.0) - 100.0 * (-c - 10.0).max(0.0)
}

const LEVER: &str = r#""bodies":[{"origin":[0,0,0]}],
  "joints":[{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[1,0,0]}__JOINTS__],
  "springs":[{"a":0,"pa":[0,250,0],"b":null,"pb":[0,250,-300],"rate":40,"preload":500,
              "bumpStop":{"gap":30,"rate":200},"droopStop":{"gap":10,"rate":100}}]"#;

#[test]
fn springs_and_stops_come_to_the_closed_form_resting_angle() {
    let msg = format!(
        r#"{{"type":"mbdRun",{},"loads":[{{"body":0,"at":[0,400,0],"force":[0,0,0]}}],
        "sweep":[{{"load":0,"from":[0,0,3000],"to":[0,0,-9000]}}],"steps":13}}"#,
        LEVER.replace("__JOINTS__", "")
    );
    let frames = run(&msg);
    assert_eq!(frames.len(), 13);
    let (mut worst, mut bump, mut droop) = (0.0_f64, false, false);
    for (i, f) in frames.iter().enumerate() {
        let load = 3000.0 - 1000.0 * i as f64;
        let t = bisect(-0.9, 0.9, |t| lever_force(lever_squeeze(t)) * diff(t, lever_squeeze) - load * 400.0 * t.cos());
        let p = v(item(f, "bodies", 0), "pos");
        (0..3).for_each(|k| close(p[k], 0.0, 1e-9));
        let r = item(f, "bodies", 0).get("rot").and_then(Json::as_f64_vec).unwrap();
        let got = 2.0 * r[1].atan2(r[0]);
        worst = worst.max((got - t).abs().to_degrees());
        let c = lever_squeeze(t);
        (bump, droop) = (bump || c > 30.0, droop || c < -10.0);
        close(num(item(f, "springs", 0), "force"), lever_force(c), 1e-4);
        close(num(item(f, "springs", 0), "length"), 300.0 - c, 1e-6);
        balanced(f, 1e-4);
    }
    println!("lever equilibrium: worst angle error {worst:.2e} deg");
    assert!(worst < 1e-6 && bump && droop, "{worst} {bump} {droop}");
}

#[test]
fn lever_motion_ratio_and_wheel_rate() {
    let msg = format!(
        r#"{{"type":"mbdRun",{},
        "dampers":[{{"a":0,"pa":[0,250,0],"b":null,"pb":[0,250,-300],"damping":3}}],
        "probes":[{{"type":"wheel","body":0,"centre":[0,400,0],"axis":[0,1,0],"lower":[0,400,-50],"upper":[0,400,50],"drive":1}}],
        "sweep":[{{"joint":1,"from":-110,"to":110}}],"steps":12}}"#,
        LEVER.replace("__JOINTS__", r#",{"type":"drive","body":0,"at":[0,400,0],"dir":[0,0,1]}"#)
    );
    let squeeze = |z: f64| lever_squeeze((z / 400.0).asin());
    let ratio = |z: f64| diff(z, squeeze);
    let mut worst = [0.0_f64; 2];
    for (i, f) in run(&msg).iter().enumerate() {
        let z = -110.0 + 20.0 * i as f64;
        let p = item(f, "probes", 0);
        let rate = diff(z, |z| lever_force(squeeze(z)) * ratio(z));
        worst[0] = worst[0].max((first(p, "motionRatio") - ratio(z)).abs());
        worst[1] = worst[1].max((num(p, "wheelRate") / rate - 1.0).abs());
        close(first(p, "damperMotionRatio"), ratio(z), 1e-8);
        close(num(p, "barRate"), 0.0, 1e-9);
        close(num(item(f, "joints", 1), "effort"), lever_force(squeeze(z)) * ratio(z), 1e-4);
    }
    println!("lever: worst motion ratio error {:.2e}, wheel rate relative error {:.2e}", worst[0], worst[1]);
    assert!(worst[0] < 1e-8 && worst[1] < 1e-5, "{worst:?}");
}

/// Wheel arm, pushrod, rocker and spring, all in the y-z plane (written here as [y, z]).
#[test]
fn pushrod_and_rocker_motion_ratio_and_wheel_rate() {
    let squeeze = |z: f64| {
        let t = (z / 400.0).asin();
        let a = [300.0 * t.cos(), 300.0 * t.sin()];
        let o = [250.0, 250.0];
        // rocker angle that keeps the pushrod 250 long
        let phi = bisect(-1.4, 1.4, |p| 250.0 - dist([o[0] + 50.0 * p.cos(), o[1] + 50.0 * p.sin()], a));
        150.0 - dist([o[0] - 50.0 * phi.sin(), o[1] + 50.0 * phi.cos()], [100.0, 300.0])
    };
    let msg = r#"{"type":"mbdRun","bodies":[{"origin":[0,0,0]},{"origin":[0,250,250]}],
        "joints":[{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[1,0,0]},
                  {"type":"hinge","a":1,"b":null,"at":[0,250,250],"axis":[1,0,0]},
                  {"type":"link","a":0,"pa":[0,300,0],"b":1,"pb":[0,300,250]},
                  {"type":"drive","body":0,"at":[0,400,0],"dir":[0,0,1]}],
        "springs":[{"a":1,"pa":[0,250,300],"b":null,"pb":[0,100,300],"rate":90,"preload":1000}],
        "probes":[{"type":"wheel","body":0,"centre":[0,400,0],"axis":[0,1,0],"lower":[0,400,-50],"upper":[0,400,50],"drive":3}],
        "sweep":[{"joint":3,"from":-40,"to":40}],"steps":9}"#;
    let ratio = |z: f64| diff(z, squeeze);
    let force = |z: f64| 1000.0 + 90.0 * squeeze(z);
    let mut worst = [0.0_f64; 2];
    for (i, f) in run(msg).iter().enumerate() {
        let z = -40.0 + 10.0 * i as f64;
        let p = item(f, "probes", 0);
        let rate = diff(z, |z| force(z) * ratio(z));
        worst[0] = worst[0].max((first(p, "motionRatio") - ratio(z)).abs());
        worst[1] = worst[1].max((num(p, "wheelRate") / rate - 1.0).abs());
        close(num(item(f, "springs", 0), "force"), force(z), 1e-5);
        balanced(f, 1e-4);
    }
    println!("pushrod: worst motion ratio error {:.2e}, wheel rate relative error {:.2e}", worst[0], worst[1]);
    assert!(worst[0] < 1e-8 && worst[1] < 1e-5, "{worst:?}");
}

/// Two 100 long arms on the bar's axis, the right one held level and the left one loaded or driven.
#[test]
fn anti_roll_bar_torsion() {
    let per_degree = 2000.0;
    let per_radian = f64::to_degrees(per_degree);
    let base = r#""bodies":[{"origin":[0,500,0]},{"origin":[0,-500,0]}],
        "joints":[{"type":"hinge","a":0,"b":null,"at":[0,500,0],"axis":[0,1,0]},
                  {"type":"hinge","a":1,"b":null,"at":[0,-500,0],"axis":[0,1,0]},
                  {"type":"drive","body":1,"at":[100,-500,0],"dir":[0,0,1]}__JOINTS__],
        "antiRollBars":[{"a":0,"b":1,"axis":[0,1,0],"rate":2000}]"#;
    let loaded = run(&format!(
        r#"{{"type":"mbdRun",{},"loads":[{{"body":0,"at":[100,500,0],"force":[0,0,0]}}],
        "sweep":[{{"load":0,"from":[0,0,0],"to":[0,0,-1500]}}],"steps":4}}"#,
        base.replace("__JOINTS__", "")
    ));
    for (i, f) in loaded.iter().enumerate() {
        let w = 500.0 * i as f64;
        let t = bisect(0.0, 1.5, |t| per_radian * t - 100.0 * w * t.cos());
        let bar = item(f, "antiRollBars", 0);
        close(num(bar, "twist"), t.to_degrees(), 1e-7);
        close(num(bar, "torque"), per_degree * t.to_degrees(), 1e-3);
        balanced(f, 1e-4);
        // the held arm's drive holds the bar's torque at 100 from the axis
        close(num(item(f, "joints", 2), "effort"), per_radian * t / 100.0, 1e-5);
    }
    let driven = run(&format!(
        r#"{{"type":"mbdRun",{},
        "probes":[{{"type":"wheel","body":0,"centre":[100,500,0],"axis":[0,1,0],"lower":[100,500,-10],"upper":[100,500,10],"drive":3}}],
        "sweep":[{{"joint":3,"from":-30,"to":30}}],"steps":7}}"#,
        base.replace("__JOINTS__", r#",{"type":"drive","body":0,"at":[100,500,0],"dir":[0,0,1]}"#)
    ));
    let mut worst = 0.0_f64;
    for (i, f) in driven.iter().enumerate() {
        let t = ((-30.0 + 10.0 * i as f64) / 100.0_f64).asin();
        let rate = per_radian * (t.cos() + t * t.sin()) / (1e4 * t.cos().powi(3));
        let p = item(f, "probes", 0);
        worst = worst.max((num(p, "barRate") / rate - 1.0).abs());
        close(num(p, "wheelRate"), 0.0, 1e-9);
    }
    println!("anti-roll bar: worst rate relative error {worst:.2e}");
    assert!(worst < 1e-5);
}

/// One side of a two-wheel axle in the y-z plane, as [distance from the centre line, height]: lower and upper arm
/// pivots and ball points. A very long link along x keeps the upright from steering.
struct Arms {
    lower: (P, P),
    upper: (P, P),
}

const HUB: P = [600.0, 300.0];

impl Arms {
    /// The line from the contact point to the instant centre, as (contact, instant centre), with the hub at `z`.
    fn line(&self, z: f64, side: f64) -> (P, P) {
        let ((p1, l0), (p2, u0)) = (self.lower, self.upper);
        let (r1, r2, h) = (dist(p1, l0), dist(p2, u0), dist(l0, u0));
        let at = |phi: f64| {
            let l = [p1[0] + r1 * phi.cos(), p1[1] + r1 * phi.sin()];
            // the upper ball point: on both circles, the outer of the two
            let d = dist(l, p2);
            let along = (r2 * r2 - h * h + d * d) / (2.0 * d);
            let up = (r2 * r2 - along * along).sqrt();
            let e = [(l[0] - p2[0]) / d, (l[1] - p2[1]) / d];
            let a = [p2[0] + along * e[0] - up * e[1], p2[1] + along * e[1] + up * e[0]];
            let b = [p2[0] + along * e[0] + up * e[1], p2[1] + along * e[1] - up * e[0]];
            let u = if a[0] > b[0] { a } else { b };
            // carry a point of the upright from the assembled position
            let turn = (u[1] - l[1]).atan2(u[0] - l[0]) - (u0[1] - l0[1]).atan2(u0[0] - l0[0]);
            let carry = move |q: P| {
                let (x, y) = (q[0] - l0[0], q[1] - l0[1]);
                [l[0] + x * turn.cos() - y * turn.sin(), l[1] + x * turn.sin() + y * turn.cos()]
            };
            (l, u, carry)
        };
        let base = (l0[1] - p1[1]).atan2(l0[0] - p1[0]);
        let phi = bisect(base - 0.4, base + 0.4, |phi| (at(phi).2)(HUB)[1] - z);
        let (l, u, carry) = at(phi);
        let contact = carry([600.0, 0.0]);
        // instant centre: where the two arms' lines meet
        let (d1, d2) = ([l[0] - p1[0], l[1] - p1[1]], [u[0] - p2[0], u[1] - p2[1]]);
        let s = ((p2[0] - p1[0]) * d2[1] - (p2[1] - p1[1]) * d2[0]) / (d1[0] * d2[1] - d1[1] * d2[0]);
        let ic = [p1[0] + s * d1[0], p1[1] + s * d1[1]];
        ([side * contact[0], contact[1]], [side * ic[0], ic[1]])
    }

    fn request(&self, left: (f64, f64), right: (f64, f64), steps: usize) -> String {
        let mut joints = Vec::new();
        let mut probes = Vec::new();
        for (body, side) in [(0, 1.0), (1, -1.0)] {
            let at = |p: P, x: f64| format!("[{x},{},{}]", side * p[0], p[1]);
            for ((pivot, ball), _) in [(self.lower, 0), (self.upper, 1)] {
                for x in [100.0, -100.0] {
                    joints.push(format!(r#"{{"type":"link","a":{body},"pa":{},"b":null,"pb":{}}}"#, at(ball, 0.0), at(pivot, x)));
                }
            }
            joints.push(format!(r#"{{"type":"link","a":{body},"pa":{},"b":null,"pb":{}}}"#, at(HUB, 0.0), at(HUB, -1e6)));
            joints.push(format!(r#"{{"type":"drive","body":{body},"at":{},"dir":[0,0,1]}}"#, at(HUB, 0.0)));
            let drive = joints.len() - 1;
            probes.push(format!(
                r#"{{"type":"wheel","body":{body},"centre":{},"axis":[0,{side},0],"lower":{},"upper":{},"contact":{},"drive":{drive}}}"#,
                at(HUB, 0.0),
                at(self.lower.1, 0.0),
                at(self.upper.1, 0.0),
                at([600.0, 0.0], 0.0)
            ));
        }
        format!(
            r#"{{"type":"mbdRun","bodies":[{{"origin":[0,600,300]}},{{"origin":[0,-600,300]}}],"joints":[{}],
            "probes":[{}],"rollCentres":[{{"left":0,"right":1}}],
            "sweep":[{{"joint":5,"from":{},"to":{}}},{{"joint":11,"from":{},"to":{}}}],"steps":{steps}}}"#,
            joints.join(","),
            probes.join(","),
            left.0,
            left.1,
            right.0,
            right.1
        )
    }
}

#[test]
fn roll_centre_matches_the_instant_centre_construction() {
    let arms = Arms { lower: ([200.0, 180.0], [550.0, 200.0]), upper: ([300.0, 420.0], [530.0, 400.0]) };
    let mut worst = 0.0_f64;
    // together (the centre stays on the centre line), then rolled
    for (left, right) in [((260.0, 340.0), (260.0, 340.0)), ((300.0, 340.0), (300.0, 260.0))] {
        for (i, f) in run(&arms.request(left, right, 5)).iter().enumerate() {
            let s = i as f64 / 4.0;
            let (p, a) = arms.line(left.0 + s * (left.1 - left.0), 1.0);
            let (q, b) = arms.line(right.0 + s * (right.1 - right.0), -1.0);
            let (d, e) = ([a[0] - p[0], a[1] - p[1]], [b[0] - q[0], b[1] - q[1]]);
            let t = ((q[0] - p[0]) * e[1] - (q[1] - p[1]) * e[0]) / (d[0] * e[1] - d[1] * e[0]);
            let want = [p[0] + t * d[0], p[1] + t * d[1]];
            let got = v(item(f, "rollCentres", 0), "at");
            worst = worst.max((got[1] - want[0]).abs()).max((got[2] - want[1]).abs());
            if left == right {
                close(want[0], 0.0, 1e-9);
            }
        }
    }
    println!("roll centre: worst error {worst:.2e} mm");
    assert!(worst < 1e-3, "{worst}");
}

/// Level parallel arms put the instant centres at infinity and the roll centre on the ground.
#[test]
fn level_parallel_arms_put_the_roll_centre_on_the_ground() {
    let arms = Arms { lower: ([200.0, 200.0], [550.0, 200.0]), upper: ([200.0, 400.0], [550.0, 400.0]) };
    let at = v(item(&run(&arms.request((300.0, 300.0), (300.0, 300.0), 1))[0], "rollCentres", 0), "at");
    (0..3).for_each(|k| close(at[k], 0.0, 1e-6));
}

#[test]
fn a_free_arm_settles_at_the_bottom_not_the_top() {
    // the spring is elsewhere: it only asks for the search
    let f = &run(
        r#"{"type":"mbdRun","bodies":[{"origin":[0,0,0]},{"origin":[0,900,0]}],
        "joints":[{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[1,0,0]},{"type":"ball","a":1,"b":null,"at":[0,900,0]}],
        "springs":[{"a":1,"pa":[0,900,0],"b":null,"pb":[0,900,100],"rate":1}],
        "loads":[{"body":0,"at":[0,100,0],"force":[0,0,-10]}]}"#,
    )[0];
    // the arm is at rest under its load; the other body spins freely about its ball joint, which nothing resists
    let flags = |i: usize| (item(f, "bodies", i).get_bool("determined"), item(f, "bodies", i).get_bool("sprung"));
    assert_eq!((flags(0), flags(1)), ((Some(true), Some(true)), (Some(false), Some(false))));
    assert_eq!((f.get_bool("balanced"), f.get_bool("held")), (Some(true), Some(false)));
    let r = item(f, "bodies", 0).get("rot").and_then(Json::as_f64_vec).unwrap();
    close(2.0 * r[1].atan2(r[0]).to_degrees(), -90.0, 1e-5);
}

#[test]
fn no_resting_position_is_unsolved_with_the_frames_before() {
    let r = call(
        r#"{"type":"mbdRun","bodies":[{"origin":[0,0,0]},{"origin":[0,900,0]}],
        "joints":[{"type":"ball","a":1,"b":null,"at":[0,900,0]}],
        "springs":[{"a":1,"pa":[0,900,0],"b":null,"pb":[0,900,100],"rate":1}],
        "loads":[{"body":0,"at":[0,0,0],"force":[0,0,0]}],
        "sweep":[{"load":0,"from":[0,0,0],"to":[0,0,-10]}],"steps":3}"#,
    );
    let e = r.get("error").unwrap();
    assert_eq!((e.get_str("code"), e.get_f64("frame")), (Some("unsolved"), Some(1.0)));
    assert_eq!(r.get_arr("frames").unwrap().len(), 1);
}

#[test]
fn bad_spring_input_is_reported_not_run() {
    let body = r#""bodies":[{"origin":[0,0,0]}],"joints":[{"type":"drive","body":0,"at":[9,0,0],"dir":[0,0,1]},{"type":"ball","a":0,"b":null,"at":[0,0,0]}],"loads":[{"body":0,"at":[0,0,0],"force":[0,0,0]}]"#;
    let spring = |s: &str| format!(r#""springs":[{s}]"#);
    let ends = r#""a":0,"pa":[0,0,0],"b":null,"pb":[0,0,9]"#;
    let probe = |p: &str| format!(r#""probes":[{{"type":"wheel","body":0,"centre":[0,0,0],"axis":[0,1,0],"lower":[0,0,0],"upper":[0,0,1]{p}}}]"#);
    let cases = [
        spring(r#"{}"#),
        spring(&format!("{{{ends}}}")),
        spring(&format!(r#"{{{ends},"rate":-1}}"#)),
        spring(&format!(r#"{{{ends},"rate":1e8}}"#)),
        spring(&format!(r#"{{{ends},"rate":1,"preload":"x"}}"#)),
        spring(&format!(r#"{{{ends},"rate":1,"bumpStop":5}}"#)),
        spring(&format!(r#"{{{ends},"rate":1,"bumpStop":{{"gap":-1,"rate":1}}}}"#)),
        spring(&format!(r#"{{{ends},"rate":1,"droopStop":{{"gap":1}}}}"#)),
        spring(r#"{"a":0,"pa":[0,0,0],"b":0,"pb":[0,0,9],"rate":1}"#),
        spring(r#"{"a":0,"pa":[0,0,9],"b":null,"pb":[0,0,9],"rate":1}"#),
        format!(r#""dampers":[{{{ends},"damping":-2}}]"#),
        r#""antiRollBars":[{"a":0,"b":null,"axis":[0,0,0],"rate":1}]"#.to_string(),
        r#""antiRollBars":[{"a":0,"b":0,"axis":[0,1,0],"rate":1}]"#.to_string(),
        r#""antiRollBars":[{"a":0,"b":null,"axis":[0,1,0]}]"#.to_string(),
        probe(r#","drive":1"#),
        probe(r#","drive":7"#),
        probe(r#","contact":[0,0]"#),
        format!(r#"{},"rollCentres":[{{"left":0,"right":0}}]"#, probe(r#","drive":0"#)),
        r#""rollCentres":[{"left":0,"right":0}]"#.to_string(),
        r#""sweep":[{"load":1,"from":[0,0,0],"to":[0,0,1]}]"#.to_string(),
        r#""sweep":[{"load":0,"from":[0,0,0]}]"#.to_string(),
        r#""sweep":[{"load":0,"joint":0,"from":[0,0,0],"to":[0,0,1]}]"#.to_string(),
        r#""sweep":[{"load":0,"from":[0,0,0],"to":[0,0,1]},{"load":0,"from":[0,0,0],"to":[0,0,1]}]"#.to_string(),
    ];
    for c in &cases {
        let r = call(&format!(r#"{{"type":"mbdRun",{body},{c}}}"#));
        let code = r.get("error").and_then(|e| e.get_str("code"));
        assert_eq!(code, Some("badInput"), "{c}: {}", ck_json::to_string(&r));
    }
}

/// A wheel free to steer about an upright axis, held only by a spring along its line of action. Wherever the model is
/// and wherever the body origin is put, the resting angle is the same, and it is flagged as the spring's doing.
#[test]
fn a_pose_only_a_spring_fixes_is_flagged_wherever_the_model_is() {
    let (k, load) = (30.0, 2000.0);
    let squeeze = |t: f64| 300.0 - dist([100.0 * t.cos(), 100.0 * t.sin()], [100.0, -300.0]);
    let t = bisect(0.0, 1.2, |t| k * squeeze(t) * diff(t, squeeze) - load * 100.0 * t.cos());
    for (x, off) in [(0.0, 0.0), (-4000.0, 500.0), (5e6, -1e5)] {
        let f = &run(&format!(
            r#"{{"type":"mbdRun","bodies":[{{"origin":[{},0,0]}}],
            "joints":[{{"type":"hinge","a":0,"b":null,"at":[{x},0,0],"axis":[0,0,1]}},{{"type":"drive","body":0,"at":[{x},0,0],"dir":[1,0,0]}}],
            "springs":[{{"a":0,"pa":[{p},0,0],"b":null,"pb":[{p},-300,0],"rate":{k}}}],
            "loads":[{{"body":0,"at":[{p},0,0],"force":[0,{load},0]}}],
            "probes":[{{"type":"wheel","body":0,"centre":[{x},0,0],"axis":[0,1,0],"lower":[{x},0,-1],"upper":[{x},0,1],"drive":1}}]}}"#,
            x + off,
            p = x + 100.0
        ))[0];
        assert_eq!((f.get_bool("held"), f.get_bool("determined")), (Some(true), Some(true)), "x {x}");
        let p = item(f, "probes", 0);
        assert_eq!((p.get_bool("determined"), p.get_bool("sprung")), (Some(true), Some(true)));
        close(num(p, "toe"), -t.to_degrees(), 1e-6);
        close(num(item(f, "springs", 0), "force"), k * squeeze(t), 1e-4);
        // rates against a drive would take no account of the spring re-settling
        assert_eq!((p.get("motionRatio"), p.get("wheelRate")), (Some(&Json::Null), Some(&Json::Null)));
    }
}

/// One hinge with a bar and a tip load: every joint point is the hinge itself.
#[test]
fn a_single_hinge_and_bar_rests_at_any_load() {
    for w in [1000.0_f64, 5000.0] {
        let msg = format!(
            r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0]}}],
            "joints":[{{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,1,0]}}],
            "antiRollBars":[{{"a":0,"b":null,"axis":[0,1,0],"rate":5000}}],
            "loads":[{{"body":0,"at":[400,0,0],"force":[0,0,-{w}]}}]}}"#
        );
        let f = &run(&msg)[0];
        let angle = item(f, "antiRollBars", 0).get_f64("twist").unwrap().to_radians();
        // the bar's torque is the load's moment
        assert!((5000.0 * angle.to_degrees() - w * 400.0 * angle.cos()).abs() < 1e-4, "{angle}");
    }
}

/// Five hinged bars in a row under a tip load that bends them most of the way down.
#[test]
fn a_hinge_chain_rests_far_from_where_it_was_assembled() {
    let list = |f: &dyn Fn(usize) -> String| (0..5).map(f).collect::<Vec<_>>().join(",");
    let under = |i: usize| if i == 0 { "null".to_string() } else { (i - 1).to_string() };
    for w in [300.0_f64, 3000.0] {
        let msg = format!(
            r#"{{"type":"mbdRun","bodies":[{}],"joints":[{}],"antiRollBars":[{}],
            "loads":[{{"body":4,"at":[500,0,0],"force":[0,0,-{w}]}}]}}"#,
            list(&|i| format!(r#"{{"origin":[{},0,0]}}"#, 100 * i)),
            list(&|i| format!(r#"{{"type":"hinge","a":{i},"b":{},"at":[{},0,0],"axis":[0,1,0]}}"#, under(i), 100 * i)),
            list(&|i| format!(r#"{{"a":{i},"b":{},"axis":[0,1,0],"rate":5000}}"#, under(i))),
        );
        let f = &run(&msg)[0];
        let twist: Vec<f64> = (0..5).map(|i| item(f, "antiRollBars", i).get_f64("twist").unwrap()).collect();
        for i in 0..5 {
            // each bar carries the load's moment about its own hinge
            let reach: f64 = (i..5).map(|j| 100.0 * twist[..=j].iter().sum::<f64>().to_radians().cos()).sum();
            assert!((5000.0 * twist[i] - w * reach).abs() < 1e-3, "{w} {i} {twist:?}");
        }
    }
}

/// A long chain of hinged links, each held by a stiff bar, is held all along, however long (its softest motion is
/// held by far less than its stiffest); one link at the end that no bar holds is free, and only that one.
#[test]
fn every_link_of_a_long_sprung_chain_is_held() {
    let under = |i: usize| if i == 0 { "null".to_string() } else { (i - 1).to_string() };
    for (n, origin, rate) in [(59, 0.0, 1000.0), (59, 1e6, 1e6), (40, -3e5, 0.01)] {
        for free_end in [false, true] {
            let list = |f: &dyn Fn(usize) -> String| (0..n).map(f).collect::<Vec<_>>().join(",");
            let bars = (0..n).filter(|&i| !free_end || i + 1 < n).map(|i| format!(r#"{{"a":{i},"b":{},"axis":[0,1,0],"rate":{rate}}}"#, under(i)));
            let msg = format!(
                r#"{{"type":"mbdRun","bodies":[{}],"joints":[{}],"antiRollBars":[{}]}}"#,
                list(&|i| format!(r#"{{"origin":[{},{origin},0]}}"#, origin + 100.0 * i as f64)),
                list(&|i| format!(r#"{{"type":"hinge","a":{i},"b":{},"at":[{},{origin},0],"axis":[0,1,0]}}"#, under(i), origin + 100.0 * i as f64)),
                bars.collect::<Vec<_>>().join(","),
            );
            let f = &run(&msg)[0];
            assert_eq!(f.get_bool("determined"), Some(!free_end), "{n} {origin} {rate} {free_end}");
            let loose: Vec<usize> = (0..n).filter(|&i| item(f, "bodies", i).get_bool("determined") == Some(false)).collect();
            assert_eq!(loose, if free_end { vec![n - 1] } else { vec![] }, "{n} {origin} {rate}");
        }
    }
}

/// Fifty-five hinged links, each loaded at its tip, bend far from where they were assembled: the rest is found
/// within the arithmetic limit (each correction from close by reuses its matrix while it converges fast).
#[test]
fn a_long_loaded_chain_comes_to_rest_within_the_limit() {
    let n = 55;
    let under = |i: usize| if i == 0 { "null".to_string() } else { (i - 1).to_string() };
    let list = |f: &dyn Fn(usize) -> String| (0..n).map(f).collect::<Vec<_>>().join(",");
    let msg = format!(
        r#"{{"type":"mbdRun","bodies":[{}],"joints":[{}],"antiRollBars":[{}],"loads":[{}]}}"#,
        list(&|i| format!(r#"{{"origin":[{},0,0]}}"#, 100 * i)),
        list(&|i| format!(r#"{{"type":"hinge","a":{i},"b":{},"at":[{},0,0],"axis":[0,1,0]}}"#, under(i), 100 * i)),
        list(&|i| format!(r#"{{"a":{i},"b":{},"axis":[0,1,0],"rate":1000}}"#, under(i))),
        list(&|i| format!(r#"{{"body":{i},"at":[{},0,0],"force":[0,0,-1]}}"#, 100 * (i + 1))),
    );
    let f = &run(&msg)[0];
    let twist: Vec<f64> = (0..n).map(|i| item(f, "antiRollBars", i).get_f64("twist").unwrap()).collect();
    // the tips, the links turned by the sum of the twists (turning about +y takes +x down)
    let mut tips = vec![[0.0, 0.0]];
    let mut angle = 0.0_f64;
    for t in &twist {
        angle += t.to_radians();
        let [x, z] = *tips.last().unwrap();
        tips.push([x + 100.0 * angle.cos(), z - 100.0 * angle.sin()]);
    }
    for i in 0..n {
        // each bar carries the moment of the loads beyond its hinge
        let moment: f64 = (i..n).map(|j| tips[j + 1][0] - tips[i][0]).sum();
        assert!((1000.0 * twist[i] - moment).abs() < 1e-6 * 1000.0 * twist[0].abs(), "{i}: {} {moment}", 1000.0 * twist[i]);
    }
    assert!(twist.iter().sum::<f64>() > 60.0, "{twist:?}");
}
