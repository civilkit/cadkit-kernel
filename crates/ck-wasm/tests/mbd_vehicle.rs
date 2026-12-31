//! `mbdRun` whole-vehicle runs (docs/mbd.md, tyres): a body on four corners (each a carrier sliding up and down
//! on a spring and damper, the front ones steering by a hinge-angle drive, a wheel on a hinge with a tyre), checked
//! against closed forms worked out here: static wheel loads, steady cornering against the bicycle model with the tyres'
//! own curves, the load moved by driving and braking torques, and the straight-line response against the linear
//! bicycle model.

use ck_json::Json;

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
    assert_eq!(r.get("error"), Some(&Json::Null), "{}", ck_json::to_string(r.get("error").unwrap()));
    (r.get_arr("frames").unwrap().to_vec(), r.get("dynamics").unwrap().clone())
}

fn v(j: &Json, key: &str) -> [f64; 3] {
    j.get(key).and_then(Json::as_vec3).unwrap()
}
fn item<'a>(j: &'a Json, key: &str, i: usize) -> &'a Json {
    &j.get_arr(key).unwrap()[i]
}
fn num(j: &Json, key: &str) -> f64 {
    j.get_f64(key).unwrap()
}

/// Lateral and longitudinal curves (B, C, E, mu).
const ACROSS: (f64, f64, f64, f64) = (10.0, 1.3, -0.6, 0.95);
const ALONG: (f64, f64, f64, f64) = (12.0, 1.65, 0.1, 1.1);

fn magic((b, c, e, mu): (f64, f64, f64, f64), load: f64, x: f64) -> f64 {
    mu * load * (c * (b * x - e * (b * x - (b * x).atan())).atan()).sin()
}

struct Car {
    wheelbase: f64,
    /// Body's centre of mass behind the front axle.
    front: f64,
    track: f64,
    radius: f64,
    body_mass: f64,
    body_height: f64,
    body_inertia: [f64; 3],
    corner_mass: f64,
    wheel_mass: f64,
    wheel_spin_inertia: f64,
    spring: f64,
    damper: f64,
    tyre_stiffness: f64,
    tyre_damping: f64,
}

const CAR: Car = Car {
    wheelbase: 2700.0,
    front: 1200.0,
    track: 1500.0,
    radius: 310.0,
    body_mass: 1300.0,
    body_height: 520.0,
    body_inertia: [4.5e8, 1.6e9, 1.8e9],
    corner_mass: 15.0,
    wheel_mass: 20.0,
    wheel_spin_inertia: 1.0e6,
    spring: 60.0,
    damper: 4.0,
    tyre_stiffness: 250.0,
    tyre_damping: 0.3,
};

/// Bodies: 0 the body, then per corner (front left, front right, rear left, rear right) a carrier, a knuckle at
/// the front, and the wheel. Returns the request's bodies, joints, springs, dampers, tyres and road (steering), the
/// wheel bodies, the wheel hinges and every body's mass and centre.
struct Built {
    json: String,
    wheels: Vec<usize>,
    hinges: Vec<usize>,
    masses: Vec<(f64, [f64; 3])>,
    spin_inertia: f64,
}

fn build(c: &Car, speed: f64, yaw_rate: f64, steer: &str, extra: &str) -> Built {
    let (l, a, half, r) = (c.wheelbase, c.front, c.track / 2.0, c.radius);
    let body_centre = [0.0, 0.0, c.body_height];
    let corners = [(a, half), (a, -half), (a - l, half), (a - l, -half)];
    let mut bodies = vec![];
    let mut masses = vec![];
    let mut joints: Vec<String> = vec![];
    let (mut springs, mut dampers, mut tyres) = (vec![], vec![], vec![]);
    let (mut wheels, mut hinges, mut steers) = (vec![], vec![], vec![]);
    let deg = |x: f64| x.to_degrees();
    // every body moves with the body at `speed` along x and turns at `yaw_rate` about the vertical through its centre
    let moving = |p: [f64; 3]| [speed - yaw_rate * (p[1] - body_centre[1]), yaw_rate * (p[0] - body_centre[0]), 0.0];
    let [ixx, iyy, izz] = c.body_inertia;
    let bv = moving(body_centre);
    bodies.push(format!(
        r#"{{"origin":[0,0,{h}],"mass":{m},"centre":[0,0,{h}],"inertia":[{ixx},{iyy},{izz},0,0,0],"velocity":[{},{},0],"angularVelocity":[0,0,{}]}}"#,
        bv[0],
        bv[1],
        deg(yaw_rate),
        h = c.body_height,
        m = c.body_mass
    ));
    masses.push((c.body_mass, body_centre));
    for (k, &(x, y)) in corners.iter().enumerate() {
        let at = [x, y, r];
        let mv = moving(at);
        let carrier = bodies.len();
        bodies.push(format!(
            r#"{{"origin":[{x},{y},{r}],"mass":{m},"inertia":[1e5,1e5,1e5,0,0,0],"velocity":[{},{},0],"angularVelocity":[0,0,{}]}}"#,
            mv[0],
            mv[1],
            deg(yaw_rate),
            m = c.corner_mass
        ));
        masses.push((c.corner_mass, at));
        joints.push(format!(r#"{{"type":"slider","a":{carrier},"b":0,"at":[{x},{y},{r}],"axis":[0,0,1]}}"#));
        springs.push(format!(r#"{{"a":0,"pa":[{x},{y},{t}],"b":{carrier},"pb":[{x},{y},{r}],"rate":{k}}}"#, t = r + 300.0, k = c.spring));
        dampers.push(format!(r#"{{"a":0,"pa":[{x},{y},{t}],"b":{carrier},"pb":[{x},{y},{r}],"damping":{d}}}"#, t = r + 300.0, d = c.damper));
        let mut holder = carrier;
        if k < 2 {
            let knuckle = bodies.len();
            bodies.push(format!(r#"{{"origin":[{x},{y},{r}],"velocity":[{},{},0],"angularVelocity":[0,0,{}]}}"#, mv[0], mv[1], deg(yaw_rate)));
            masses.push((0.0, at));
            let h = joints.len();
            joints.push(format!(r#"{{"type":"hinge","a":{knuckle},"b":{carrier},"at":[{x},{y},{r}],"axis":[0,0,1]}}"#));
            steers.push(joints.len());
            joints.push(format!(r#"{{"type":"drive","joint":{h}}}"#));
            holder = knuckle;
        }
        let wheel = bodies.len();
        let iw = c.wheel_spin_inertia;
        bodies.push(format!(
            r#"{{"origin":[{x},{y},{r}],"mass":{m},"inertia":[{side},{iw},{side},0,0,0],"velocity":[{},{},0],"angularVelocity":[0,{},{}]}}"#,
            mv[0],
            mv[1],
            deg(speed / r),
            deg(yaw_rate),
            m = c.wheel_mass,
            side = 0.6 * iw
        ));
        masses.push((c.wheel_mass, at));
        wheels.push(wheel);
        hinges.push(joints.len());
        joints.push(format!(r#"{{"type":"hinge","a":{wheel},"b":{holder},"at":[{x},{y},{r}],"axis":[0,1,0]}}"#));
        let (bx, cx, ex, mx) = ALONG;
        let (by, cy, ey, my) = ACROSS;
        tyres.push(format!(
            r#"{{"body":{wheel},"centre":[{x},{y},{r}],"axis":[0,1,0],"radius":{r},"stiffness":{k},"damping":{d},"lowSpeed":500,"lowSpeedDamping":1,"relaxation":{{"longitudinal":300,"lateral":400}},
              "longitudinal":{{"B":{bx},"C":{cx},"E":{ex},"mu":{mx}}},"lateral":{{"B":{by},"C":{cy},"E":{ey},"mu":{my}}},
              "valid":{{"load":[500,9000],"slipAngle":12,"slipRatio":0.2}}}}"#,
            k = c.tyre_stiffness,
            d = c.tyre_damping
        ));
    }
    let road = if steer.is_empty() {
        String::new()
    } else {
        format!(r#","road":[{{"joint":{},"times":[0,0.5,1],"values":[0,{steer},{steer}]}},{{"joint":{},"times":[0,0.5,1],"values":[0,{steer},{steer}]}}]"#, steers[0], steers[1])
    };
    let json = format!(
        r#"{{"type":"mbdRun","bodies":[{}],"joints":[{}],"springs":[{}],"dampers":[{}],"tyres":[{}]{road}{extra}"#,
        bodies.join(","),
        joints.join(","),
        springs.join(","),
        dampers.join(","),
        tyres.join(",")
    );
    Built { json, wheels, hinges, masses, spin_inertia: c.wheel_spin_inertia }
}

fn finish(b: &Built, dynamics: &str) -> String {
    format!(r#"{},"dynamics":{dynamics}}}"#, b.json)
}

fn total_mass(b: &Built) -> f64 {
    b.masses.iter().map(|m| m.0).sum()
}

/// The centre of mass of the whole vehicle in a frame.
fn whole_centre(b: &Built, f: &Json) -> [f64; 3] {
    let m = total_mass(b);
    let mut c = [0.0; 3];
    for (i, &(mi, _)) in b.masses.iter().enumerate() {
        let p = v(item(f, "bodies", i), "centre");
        (0..3).for_each(|k| c[k] += mi * p[k] / m);
    }
    c
}

fn loads(f: &Json) -> [f64; 4] {
    [0, 1, 2, 3].map(|k| num(item(f, "tyres", k), "load"))
}

/// The acceleration of the whole vehicle's centre of mass in a frame.
fn whole_acceleration(b: &Built, f: &Json) -> [f64; 3] {
    let m = total_mass(b);
    let mut a = [0.0; 3];
    for (i, &(mi, _)) in b.masses.iter().enumerate() {
        let p = v(item(f, "bodies", i), "acceleration");
        (0..3).for_each(|k| a[k] += mi * p[k] / m);
    }
    a
}

fn size(a: [f64; 3]) -> f64 {
    a.iter().map(|x| x * x).sum::<f64>().sqrt()
}

#[test]
fn a_vehicle_at_rest_carries_its_weight_on_the_four_tyres_by_the_lever_rule() {
    let b = build(&CAR, 0.0, 0.0, "", "");
    let (frames, _) = run(&finish(&b, r#"{"duration":0.5,"output":0.25,"start":"rest"}"#));
    let m = total_mass(&b) * 1e-3;
    for f in &frames {
        let w = loads(f);
        let c = whole_centre(&b, f);
        let contact = |k: usize| v(item(f, "tyres", k), "contact");
        // the lever rule along x about the rear contact points (the vehicle may pitch a little as it settles)
        let rear = 0.5 * (contact(2)[0] + contact(3)[0]);
        let front = 0.5 * (contact(0)[0] + contact(1)[0]);
        let want_front = m * G * (c[0] - rear) / (front - rear);
        let total: f64 = w.iter().sum();
        println!("at rest t {}: total load {:.1e} off the weight, front {:.1e} off the lever rule, sides {:.1e} apart", num(f, "t"), (total - m * G).abs() / (m * G), (w[0] + w[1] - want_front).abs() / want_front, (w[0] - w[1]).abs() / w[0]);
        // (to 1e-7 at the start; after it the few N the grips took between the axles as it settled are let go)
        assert!((total - m * G).abs() < 1e-6 * m * G, "{w:?} {}", m * G);
        assert!((w[0] + w[1] - want_front).abs() < 3e-6 * want_front, "{w:?} {want_front}");
        assert!((w[0] - w[1]).abs() < 1e-9 * w[0] && (w[2] - w[3]).abs() < 1e-9 * w[2]);
        // and nominally the static share of the wheelbase (the contacts move a couple of mm along as the vehicle
        // pitches onto its springs with its wheels held)
        let nominal = m * G * (c[0] - (CAR.front - CAR.wheelbase)) / CAR.wheelbase;
        assert!((w[0] + w[1] - nominal).abs() < 3e-3 * nominal);
        assert!(f.get_arr("tyres").unwrap().iter().all(|t| t.get_bool("inContact") == Some(true)));
    }
}

/// Steady cornering at speed with the front wheels steered: yaw rate and side slip from the two-wheel (bicycle)
/// model with each axle's force from the tyre curve at the axle's load, solved here by Newton.
#[test]
fn steady_cornering_matches_the_bicycle_model() {
    let speed = 20000.0;
    let steer: f64 = 0.6;
    let b = build(&CAR, speed, 0.0, &format!("{steer}"), &format!(r#","speeds":[{{"body":0,"dir":[1,0,0],"times":[0,1],"values":[{speed},{speed}]}}]"#));
    let (frames, summary) = run(&finish(&b, r#"{"duration":4,"output":0.5,"start":"rest","tolerance":1e-8}"#));
    let f = frames.last().unwrap();
    let w = loads(f);
    let (front_load, rear_load) = (w[0] + w[1], w[2] + w[3]);
    let c = whole_centre(&b, f);
    let body = item(f, "bodies", 0);
    // the axles' middles, the heading and the whole centre's distances to the axles along it
    let wheel = |k: usize| v(item(f, "bodies", b.wheels[k]), "centre");
    let mid = |p: [f64; 3], q: [f64; 3]| [0.5 * (p[0] + q[0]), 0.5 * (p[1] + q[1])];
    let (front, rear) = (mid(wheel(0), wheel(1)), mid(wheel(2), wheel(3)));
    let span = (front[0] - rear[0]).hypot(front[1] - rear[1]);
    let u = [(front[0] - rear[0]) / span, (front[1] - rear[1]) / span];
    let (a, bb) = ((front[0] - c[0]) * u[0] + (front[1] - c[1]) * u[1], (c[0] - rear[0]) * u[0] + (c[1] - rear[1]) * u[1]);
    let m = total_mass(&b) * 1e-3;
    let delta = steer.to_radians();
    // unknowns: side velocity at the whole centre and yaw rate
    let residual = |vy: f64, r: f64| {
        let (vx, vyf) = (speed * delta.cos() + (vy + a * r) * delta.sin(), -speed * delta.sin() + (vy + a * r) * delta.cos());
        let ff = magic(ACROSS, front_load, -vyf / vx);
        let fr = magic(ACROSS, rear_load, -(vy - bb * r) / speed);
        [m * speed * r - ff * delta.cos() - fr, a * ff * delta.cos() - bb * fr]
    };
    let (mut vy, mut r) = (0.0, speed * delta / CAR.wheelbase);
    for _ in 0..50 {
        let f0 = residual(vy, r);
        let (h1, h2) = (1e-6 * speed, 1e-6 * r.abs().max(1e-6));
        let fa = residual(vy + h1, r);
        let fb = residual(vy, r + h2);
        let j = [[(fa[0] - f0[0]) / h1, (fb[0] - f0[0]) / h2], [(fa[1] - f0[1]) / h1, (fb[1] - f0[1]) / h2]];
        let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
        vy -= (f0[0] * j[1][1] - f0[1] * j[0][1]) / det;
        r -= (j[0][0] * f0[1] - j[1][0] * f0[0]) / det;
    }
    let got_r = v(body, "angularVelocity")[2].to_radians();
    // the whole centre's velocity across the heading
    let mut vel = [0.0; 2];
    for (i, &(mi, _)) in b.masses.iter().enumerate() {
        let vi = v(item(f, "bodies", i), "velocity");
        (0..2).for_each(|k| vel[k] += mi * 1e-3 * vi[k] / m);
    }
    let vy_whole = -vel[0] * u[1] + vel[1] * u[0];
    println!(
        "cornering at {steer} deg: yaw rate {got_r:.6} against {r:.6} ({:.1e} off), side velocity {vy_whole:.3} against {vy:.3} mm/s ({:.1e} of the speed off), lateral acceleration {:.3} m/s^2",
        (got_r - r).abs() / r,
        (vy_whole - vy).abs() / speed,
        speed * r * 1e-3
    );
    assert!((got_r - r).abs() < 1e-3 * r, "{got_r} {r}");
    assert!((vy_whole - vy).abs() < 2e-5 * speed, "{vy_whole} {vy}");
    // the weight moved across (to the outside, the right in a left turn): the roll moment of the side force at the
    // whole centre's height, and the moment that turns the spinning wheels' axes with the yaw
    // (each load's lever from the whole centre across the heading, so the centre's shift as the body rolls counts)
    let across: f64 = (0..4)
        .map(|k| {
            let p = v(item(f, "tyres", k), "contact");
            -w[k] * (-(p[0] - c[0]) * u[1] + (p[1] - c[1]) * u[0])
        })
        .sum();
    let spinning: f64 = (0..4).map(|k| CAR.wheel_spin_inertia * 1e-3 * v(item(f, "bodies", b.wheels[k]), "angularVelocity")[1].to_radians()).sum();
    let want = m * speed * got_r * c[2] + spinning * got_r;
    println!("load moved across: {across:.0} N mm against {want:.0} ({:.1e} off)", (across - want).abs() / want);
    assert!((across - want).abs() < 2e-3 * want, "{across} {want}");
    assert!(summary.get_arr("tyres").unwrap().iter().all(|t| t.get_arr("outside").unwrap().iter().all(|o| o.as_str() != Some("slipAngle"))));
}

/// Driving (rear) and braking (all four) torques: the acceleration from the wheels' torques over their rolling radius
/// less the wheels' spin inertia, and the load moved from one axle to the other by the moment of the inertia forces.
#[test]
fn driving_and_braking_move_load_between_the_axles() {
    let speed = 15000.0;
    for (torque, driven) in [(4e5, [2usize, 3].to_vec()), (-3e5, [0usize, 1, 2, 3].to_vec())] {
        let probe = build(&CAR, speed, 0.0, "", "");
        let list = driven.iter().map(|&k| format!(r#"{{"joint":{},"times":[0,1],"values":[{torque},{torque}],"startRate":0}}"#, probe.hinges[k])).collect::<Vec<_>>().join(",");
        let b = build(&CAR, speed, 0.0, "", &format!(r#","torques":[{list}]"#));
        let (frames, _) = run(&finish(&b, r#"{"duration":2.5,"output":0.5,"start":"rest","tolerance":1e-9}"#));
        let f = frames.last().unwrap();
        let w = loads(f);
        let m = total_mass(&b) * 1e-3;
        let ax = v(item(f, "bodies", 0), "acceleration")[0];
        let now = v(item(f, "bodies", 0), "velocity")[0];
        // rolling radius per wheel: centre height over the road
        let rolling: Vec<f64> = (0..4).map(|k| v(item(f, "bodies", b.wheels[k]), "centre")[2]).collect();
        let iw = b.spin_inertia * 1e-3;
        let spin = |k: usize| v(item(f, "bodies", b.wheels[k]), "angularVelocity")[1].to_radians();
        // each wheel's spin grows at its slip-adjusted share of the acceleration
        let want_ax = {
            let push: f64 = driven.iter().map(|&k| torque / rolling[k]).sum();
            let spinning: f64 = (0..4).map(|k| iw * (spin(k) * rolling[k] / now) / (rolling[k] * rolling[k])).sum();
            push / (m + spinning)
        };
        // moments about the rear contact line
        let c = whole_centre(&b, f);
        let rear = 0.5 * (v(item(f, "tyres", 2), "contact")[0] + v(item(f, "tyres", 3), "contact")[0]);
        let front = 0.5 * (v(item(f, "tyres", 0), "contact")[0] + v(item(f, "tyres", 1), "contact")[0]);
        let heights: f64 = b.masses.iter().enumerate().map(|(i, &(mi, _))| mi * 1e-3 * v(item(f, "bodies", i), "centre")[2]).sum();
        // each wheel's spin grows with the speed (its slip ratio stays put)
        let spins: f64 = (0..4).map(|k| iw * ax * (spin(k) * rolling[k] / now) / rolling[k]).sum();
        let want_front = (m * G * (c[0] - rear) - ax * heights - spins) / (front - rear);
        let at_rest = m * G * (c[0] - rear) / (front - rear);
        println!(
            "torque {torque}: acceleration {ax:.3} against {want_ax:.3} ({:.1e} off), front load {:.1} against {want_front:.1} ({:.1e} off), moved {:.1} N ({:.1} by the lever rule with the centre's height)",
            (ax - want_ax).abs() / want_ax.abs(),
            w[0] + w[1],
            (w[0] + w[1] - want_front).abs() / want_front,
            w[0] + w[1] - at_rest,
            -m * ax * c[2] / (front - rear)
        );
        assert!((ax - want_ax).abs() < 2e-3 * want_ax.abs(), "{ax} {want_ax}");
        assert!((w[0] + w[1] - want_front).abs() < 1e-4 * want_front, "{w:?} {want_front}");
        // the simple rule: m a h / L, within what the wheels' spin and the pitch add
        assert!(((w[0] + w[1] - at_rest) - (-m * ax * c[2] / (front - rear))).abs() < 0.03 * (m * ax * c[2] / (front - rear)).abs());
    }
}

/// Straight running at speed after a yaw disturbance: the yaw rate against the linear bicycle model (axle cornering
/// stiffness B C mu times the axle load, the axle's force lagging by the tyres' relaxation length), integrated here, for a vehicle that settles; and one with the rear tyres'
/// grip much lower than the front's past its critical speed, where the disturbance grows as the model says.
#[test]
fn straight_line_stability_follows_the_linear_bicycle_model() {
    let speed = 25000.0;
    let r0 = 0.05;
    let b = build(&CAR, speed, r0, "", &format!(r#","speeds":[{{"body":0,"dir":[1,0,0],"times":[0,1],"values":[{speed},{speed}]}}]"#));
    let (frames, _) = run(&finish(&b, r#"{"duration":1.5,"output":0.02,"start":"rest","tolerance":1e-8}"#));
    let f0 = &frames[0];
    let w = loads(f0);
    let m = total_mass(&b) * 1e-3;
    let c = whole_centre(&b, f0);
    let (a, bb) = (CAR.front - c[0], c[0] - (CAR.front - CAR.wheelbase));
    let (by, cy, _, my) = ACROSS;
    let (cf, cr) = (by * cy * my * (w[0] + w[1]), by * cy * my * (w[2] + w[3]));
    // yaw inertia of the whole vehicle about its centre
    let iz = CAR.body_inertia[2] * 1e-3
        + b.masses.iter().enumerate().map(|(i, &(mi, _))| {
            let p = v(item(f0, "bodies", i), "centre");
            mi * 1e-3 * ((p[0] - c[0]).powi(2) + (p[1] - c[1]).powi(2))
        }).sum::<f64>()
        + 4.0 * 0.6 * CAR.wheel_spin_inertia * 1e-3
        + 4.0 * 1e5 * 1e-3;
    // the linear model from the first frame's state, by fourth-order Runge-Kutta in small steps
    let body = item(f0, "bodies", 0);
    // with each axle's contact deflection across (relaxation length 400 mm, nothing at the start): the axle pushes
    // its cornering stiffness times the deflection over the length
    let sigma = 400.0;
    let mut s = [v(body, "velocity")[1] + v(body, "angularVelocity")[2].to_radians() * (c[0] - v(body, "centre")[0]), v(body, "angularVelocity")[2].to_radians(), 0.0, 0.0];
    let rate = |s: [f64; 4]| {
        let (vy, r, df, dr) = (s[0], s[1], s[2], s[3]);
        let (ff, fr) = (cf * df / sigma, cr * dr / sigma);
        [(ff + fr) / m - speed * r, (a * ff - bb * fr) / iz, -(vy + a * r) - speed * df / sigma, -(vy - bb * r) - speed * dr / sigma]
    };
    let mut worst = 0.0_f64;
    let dt: f64 = 1e-4;
    for (k, f) in frames.iter().enumerate().skip(1) {
        let t = num(f, "t");
        let mut now = num(&frames[k - 1], "t");
        while now < t - 1e-12 {
            let h = dt.min(t - now);
            let k1 = rate(s);
            let at = |k: [f64; 4], f: f64| [0, 1, 2, 3].map(|i| s[i] + f * h * k[i]);
            let k2 = rate(at(k1, 0.5));
            let k3 = rate(at(k2, 0.5));
            let k4 = rate(at(k3, 1.0));
            for i in 0..4 {
                s[i] += h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
            }
            now += h;
        }
        let got = v(item(f, "bodies", 0), "angularVelocity")[2].to_radians();
        worst = worst.max((got - s[1]).abs());
    }
    let last = v(item(frames.last().unwrap(), "bodies", 0), "angularVelocity")[2].to_radians();
    println!("straight line after a yaw disturbance of {r0} rad/s: worst {:.1e} of it off the linear model, {:.1e} of it left after 1.5 s", worst / r0, last.abs() / r0);
    assert!(worst < 0.03 * r0, "{worst}");
    assert!(last.abs() < 0.02 * r0);
}

fn refused(msg: &str, words: &str) {
    let r = call(msg);
    let e = r.get("error").unwrap();
    assert_eq!(e.get_str("code"), Some("badInput"), "{}", ck_json::to_string(&r));
    assert!(e.get_str("message").unwrap().contains(words), "{}", ck_json::to_string(&r));
}

/// A tyre that is not a tyre is refused with the reason; one driven past the slips its curves were fitted to says so.
#[test]
fn tyres_are_checked_and_report_leaving_their_fit() {
    // a carriage running along x with the wheel on a hinge, its centre 10 mm nearer the road than the tyre's radius
    let wheel = r#""bodies":[{"origin":[0,0,290],"mass":100,"velocity":[10000,0,0]},
        {"origin":[0,0,290],"mass":20,"inertia":[6e5,1e6,6e5,0,0,0],"velocity":[10000,0,0],"angularVelocity":[0,1976,0]}],
        "joints":[{"type":"slider","a":0,"b":null,"at":[0,0,290],"axis":[1,0,0]},{"type":"hinge","a":1,"b":0,"at":[0,0,290],"axis":[0,1,0]}]"#;
    let tyre = |along: &str, valid: &str| {
        format!(
            r#""tyres":[{{"body":1,"centre":[0,0,290],"axis":[0,1,0],"radius":300,"stiffness":250,"damping":0.3,"lowSpeed":500,"lowSpeedDamping":1,"relaxation":{{"longitudinal":300,"lateral":400}},
              "longitudinal":{along},"lateral":{{"B":10,"C":1.3,"E":-0.6,"mu":0.95}},"valid":{valid}}}]"#
        )
    };
    let good = r#"{"B":12,"C":1.65,"E":0.1,"mu":1.1}"#;
    let fit = r#"{"load":[500,9000],"slipAngle":12,"slipRatio":0.2}"#;
    let dynamics = r#""dynamics":{"duration":0.5,"output":0.25}"#;
    refused(&format!(r#"{{"type":"mbdRun",{wheel},{}}}"#, tyre(good, fit)), "give dynamics");
    refused(&format!(r#"{{"type":"mbdRun",{wheel},{},{dynamics}}}"#, tyre(r#"{"B":12,"C":2.5,"E":0.1,"mu":1.1}"#, fit)), "C between 1 and 2");
    refused(&format!(r#"{{"type":"mbdRun",{wheel},{},{dynamics}}}"#, tyre(r#"{"B":12,"C":1.65,"E":1.2,"mu":1.1}"#, fit)), "E less than 1");
    refused(&format!(r#"{{"type":"mbdRun",{wheel},{},{dynamics}}}"#, tyre(good, "{}")), "valid.load");
    refused(&format!(r#"{{"type":"mbdRun",{wheel},{},{dynamics}}}"#, tyre(good, r#"{"load":[9000,500],"slipAngle":12,"slipRatio":0.2}"#)), "least below most");
    refused(&format!(r#"{{"type":"mbdRun",{wheel},{},"surface":{{"x":[0,1],"z":[0]}},{dynamics}}}"#, tyre(good, fit)), "surface");
    refused(&format!(r#"{{"type":"mbdRun",{wheel},{},"torques":[{{"joint":0,"times":[0],"values":[1]}}],{dynamics}}}"#, tyre(good, fit)), "must be a hinge");
    // rolling: inside the fit; spun twice as fast as it rolls: the slip ratio is past the fit
    let (_, summary) = run(&format!(r#"{{"type":"mbdRun",{wheel},{},{dynamics}}}"#, tyre(good, fit)));
    let range = &summary.get_arr("tyres").unwrap()[0];
    assert!(range.get_arr("outside").unwrap().is_empty(), "{}", ck_json::to_string(range));
    let loads = range.get_arr("load").unwrap();
    assert!((loads[0].as_f64().unwrap() - 2500.0).abs() < 1.0 && (loads[1].as_f64().unwrap() - 2500.0).abs() < 1.0, "{loads:?}");
    let (frames, summary) = run(&format!(r#"{{"type":"mbdRun",{},{},{dynamics}}}"#, wheel.replace("1976", "4000"), tyre(good, fit)));
    let range = &summary.get_arr("tyres").unwrap()[0];
    let outside: Vec<&str> = range.get_arr("outside").unwrap().iter().map(|o| o.as_str().unwrap()).collect();
    assert_eq!(outside, ["slipRatio"]);
    assert!(num(range, "slipRatio") > 0.2);
    let last = item(frames.last().unwrap(), "tyres", 0);
    assert_eq!(last.get_bool("inContact"), Some(true));
}

/// A tyre's axis is its wheel's hinge's: left out it is taken from it, given otherwise it is refused, as is a wheel
/// whose axis stands up from the road or whose centre is off the hinge.
#[test]
fn a_tyre_turns_about_its_wheels_hinge() {
    let tyre = |axis: &str, centre: &str| {
        format!(
            r#""tyres":[{{"body":1,"centre":{centre},{axis}"radius":300,"stiffness":250,"damping":0.3,"lowSpeed":500,"lowSpeedDamping":1,"relaxation":{{"longitudinal":300,"lateral":400}},
              "longitudinal":{{"B":12,"C":1.65,"E":0.1,"mu":1.1}},"lateral":{{"B":10,"C":1.3,"E":-0.6,"mu":0.95}},
              "valid":{{"load":[500,9000],"slipAngle":12,"slipRatio":0.2}}}}]"#
        )
    };
    let wheel = |hinge: &str| {
        format!(
            r#""bodies":[{{"origin":[0,0,290],"mass":100,"velocity":[10000,0,0]}},
               {{"origin":[0,0,290],"mass":20,"inertia":[6e5,1e6,6e5,0,0,0],"velocity":[10000,0,0],"angularVelocity":[0,1976,0]}}],
               "joints":[{{"type":"slider","a":0,"b":null,"at":[0,0,290],"axis":[1,0,0]}},{{"type":"hinge","a":1,"b":0,"at":[0,0,290],"axis":{hinge}}}]"#
        )
    };
    let dynamics = r#""dynamics":{"duration":0.2,"output":0.1}"#;
    let tilted = "[0,0.9986295347545738,0.05233595624294383]";
    refused(&format!(r#"{{"type":"mbdRun",{},{},{dynamics}}}"#, wheel(tilted), tyre(r#""axis":[0,1,0],"#, "[0,0,290]")), "not the axis of hinge joints[1]");
    refused(&format!(r#"{{"type":"mbdRun",{},{},{dynamics}}}"#, wheel("[0,1,0]"), tyre("", "[0,0,295]")), "not on the axis");
    refused(&format!(r#"{{"type":"mbdRun",{},{},{dynamics}}}"#, wheel("[0,0,1]"), tyre("", "[0,0,290]")), "45 degrees");
    // left out, the hinge's tilted axis is used: the wheel's plane meets the road 290 tan(3 deg) to the side
    let (frames, _) = run(&format!(r#"{{"type":"mbdRun",{},{},{dynamics}}}"#, wheel(tilted), tyre("", "[0,0,290]")));
    let t = item(&frames[0], "tyres", 0);
    let side = v(t, "contact")[1];
    assert!((side - 290.0 * 0.05233595624294383 / 0.9986295347545738).abs() < 1e-9, "{side}");
    assert!((num(t, "deflection") - (300.0 * 0.9986295347545738 - 290.0)).abs() < 1e-9);
}

/// Starting velocities the joints and held speeds do not allow are refused, not quietly changed; small changes are
/// reported.
#[test]
fn starting_velocities_must_meet_the_joints_and_held_speeds() {
    let speed = 20000.0;
    let hold = format!(r#","speeds":[{{"body":0,"dir":[1,0,0],"times":[0,1],"values":[{speed},{speed}]}}]"#);
    // standing, but held at speed
    let b = build(&CAR, 0.0, 0.0, "", &hold);
    let r = call(&finish(&b, r#"{"duration":0.1,"output":0.05}"#));
    let e = r.get("error").unwrap();
    assert_eq!(e.get_str("code"), Some("badInput"), "{}", ck_json::to_string(&r));
    assert!(e.get_str("message").unwrap().contains("would have to change by 2.000e4"), "{}", ck_json::to_string(e));
    // consistent: nothing changes
    let b = build(&CAR, speed, 0.0, "", &hold);
    let (_, summary) = run(&finish(&b, r#"{"duration":0.1,"output":0.05}"#));
    assert!(num(&summary, "startChange") < 1e-9 * speed, "{}", num(&summary, "startChange"));
}

/// Parked and crawling vehicles run (the tyres' grip at a standstill is a spring, not a stiff slip), a vehicle settles
/// on a slope on gripping tyres where it stands (its wheels held from turning meanwhile), in balance at the start, and
/// then rolls down it at the rate its mass and wheels' spin allow, held by brake torques it stays, on a road that
/// curves under it it rests in balance too, and on too steep a slope there is no rest.
#[test]
fn a_vehicle_parks_crawls_and_stands_on_a_slope() {
    // parked on the level for a second: it stays where it settled
    let b = build(&CAR, 0.0, 0.0, "", "");
    let (frames, summary) = run(&finish(&b, r#"{"duration":1,"output":0.5,"start":"rest"}"#));
    let moved = (0..3).map(|i| (v(item(&frames[2], "bodies", 0), "pos")[i] - v(item(&frames[0], "bodies", 0), "pos")[i]).abs()).fold(0.0, f64::max);
    // (as it settled the grips took a few N between the axles, which the wheels let go of at the start)
    println!("parked: {} steps for a second, moved {moved:.1e} mm", num(&summary, "steps"));
    assert!(moved < 1e-4, "{moved}");
    // crawling at 300 mm/s, below the tyres' low speed
    let b = build(&CAR, 300.0, 0.0, "", r#","speeds":[{"body":0,"dir":[1,0,0],"times":[0,1],"values":[300,300]}]"#);
    let (frames, summary) = run(&finish(&b, r#"{"duration":2,"output":1,"start":"rest"}"#));
    println!("crawling: {} steps for two seconds", num(&summary, "steps"));
    assert_eq!(frames.len(), 3);
    assert!((v(item(&frames[2], "bodies", 0), "velocity")[0] - 300.0).abs() < 1e-3 * 300.0);

    let slope: f64 = 0.05;
    // straight between its inner stations (a monotone cubic is level at its two ends)
    let stations: Vec<f64> = (-10..=10).map(|i| 1e4 * i as f64).collect();
    let heights: Vec<String> = stations.iter().map(|x| format!("{}", x * slope)).collect();
    let stations: Vec<String> = stations.iter().map(|x| format!("{x}")).collect();
    let surface = format!(r#","surface":{{"x":[{}],"z":[{}]}}"#, stations.join(","), heights.join(","));
    let theta = slope.atan();
    // settled on the slope, then let go: it rolls down at g sin(theta) M / (M + sum I / R^2), R the loaded radius
    let b = build(&CAR, 0.0, 0.0, "", &surface);
    let (frames, summary) = run(&finish(&b, r#"{"duration":1.5,"output":0.5,"start":"rest"}"#));
    println!("rolling down: {} steps", num(&summary, "steps"));
    let m = total_mass(&b) * 1e-3;
    // it settled where it stood (put level, it turns onto the slope, so its centre of mass, some 450 mm up, swings
    // some 20 mm along; it does not roll), and at the start the contacts hold it: nothing accelerates the vehicle as a
    // whole yet
    let assembled = b.masses.iter().map(|&(mi, c)| mi * 1e-3 * c[0]).sum::<f64>() / m;
    let shift = whole_centre(&b, &frames[0])[0] - assembled;
    let still = size(whole_acceleration(&b, &frames[0]));
    println!("settled on the slope {shift:.2} mm along from where it was put, the whole accelerating at {still:.1e} mm/s^2 at the start");
    assert!(shift.abs() < 30.0, "{shift}");
    assert!(still < 1e-6 * G, "{still}");
    let f = frames.last().unwrap();
    let down = [-theta.cos(), 0.0, -theta.sin()];
    let mut accel = 0.0;
    for (i, &(mi, _)) in b.masses.iter().enumerate() {
        let a = v(item(f, "bodies", i), "acceleration");
        accel += mi * 1e-3 * (a[0] * down[0] + a[2] * down[2]) / m;
    }
    let along = |p: [f64; 3]| -p[0] * theta.sin() + p[2] * theta.cos();
    let spinning: f64 = (0..4)
        .map(|k| {
            let c = v(item(f, "bodies", b.wheels[k]), "centre");
            let rolling = along(c) - along(v(item(f, "tyres", k), "contact"));
            CAR.wheel_spin_inertia * 1e-3 / (rolling * rolling)
        })
        .sum();
    let want = G * theta.sin() * m / (m + spinning);
    let first = loads(&frames[0]).iter().sum::<f64>();
    println!("on a slope of {slope}: rests on {first:.1} N against {:.1}, then rolls at {accel:.3} mm/s^2 against {want:.3} ({:.1e} off)", m * G * theta.cos(), (accel - want).abs() / want);
    assert!((first - m * G * theta.cos()).abs() < 1e-6 * m * G, "{first} {}", m * G * theta.cos());
    assert!((accel - want).abs() < 1e-3 * want, "{accel} {want}");
    // with brake torques that hold the weight down the slope it stays
    let probe = build(&CAR, 0.0, 0.0, "", "");
    let rolling = CAR.radius - m * G / 4.0 / CAR.tyre_stiffness;
    let brake = m * G * theta.sin() * rolling / 4.0;
    let list = (0..4).map(|k| format!(r#"{{"joint":{},"times":[0,1],"values":[{brake},{brake}]}}"#, probe.hinges[k])).collect::<Vec<_>>().join(",");
    let b = build(&CAR, 0.0, 0.0, "", &format!(r#"{surface},"torques":[{list}]"#));
    let (frames, _) = run(&finish(&b, r#"{"duration":1,"output":0.5,"start":"rest"}"#));
    let speed = v(item(frames.last().unwrap(), "bodies", 0), "velocity");
    let shift = whole_centre(&b, &frames[0])[0] - assembled;
    println!("braked on the slope: settled {shift:.2} mm along, {:.1e} mm/s after a second", speed[0].hypot(speed[2]));
    assert!(shift.abs() < 30.0, "{shift}");
    assert!(speed[0].hypot(speed[2]) < 1.0, "{speed:?}");
    // a road level under the rear wheels and climbing at 10 % under the front ones (the change between them a
    // cubic): it rests in balance there, every tyre's load the one its rim's depth gives
    let curved = r#","surface":{"x":[-100000,-3000,3000,100000],"z":[0,0,600,10300]}"#;
    let b = build(&CAR, 0.0, 0.0, "", curved);
    let (frames, _) = run(&finish(&b, r#"{"duration":0.2,"output":0.1,"start":"rest"}"#));
    let still = size(whole_acceleration(&b, &frames[0]));
    let shift = whole_centre(&b, &frames[0])[0] - assembled;
    let w = loads(&frames[0]);
    println!("on a curved road: settled {shift:.2} mm along, the whole accelerating at {still:.1e} mm/s^2, loads {w:?}");
    assert!(still < 1e-6 * G, "{still}");
    // (it turns further onto the road climbing under its front wheels)
    assert!(shift.abs() < 60.0, "{shift}");
    for k in 0..4 {
        let t = item(&frames[0], "tyres", k);
        assert!((num(t, "load") - CAR.tyre_stiffness * num(t, "deflection")).abs() < 1e-9 * num(t, "load"));
    }
    // too steep for the tyres' grip: no resting position, and why
    let steep = r#","surface":{"x":[-20000,-10000,0,10000,20000],"z":[-30000,-15000,0,15000,30000]}"#;
    let b = build(&CAR, 0.0, 0.0, "", steep);
    let r = call(&finish(&b, r#"{"duration":1,"output":0.5,"start":"rest"}"#));
    let e = r.get("error").unwrap();
    assert!(e.get_str("message").unwrap().contains("more than its grip"), "{}", ck_json::to_string(e));
}

/// Wheels with camber (their hinges leaning, the tyres taking the hinges' axes) rest with the weight shared by the
/// lever rule, left as right, as upright ones do.
#[test]
fn cambered_wheels_carry_the_weight_by_the_lever_rule() {
    for camber in [3.0_f64, -6.0] {
        let b = build(&CAR, 0.0, 0.0, "", "");
        let (s, c) = camber.to_radians().sin_cos();
        let mut json = b.json.clone();
        for &(x, y) in &[(1200.0, 750.0), (1200.0, -750.0), (-1500.0, 750.0), (-1500.0, -750.0)] {
            let lean = if y > 0.0 { -s } else { s };
            let at = format!(r#""at":[{x},{y},310],"axis":[0,1,0]}}"#);
            json = json.replacen(&at, &format!(r#""at":[{x},{y},310],"axis":[0,{c},{lean}]}}"#), 1);
            json = json.replacen(&format!(r#""centre":[{x},{y},310],"axis":[0,1,0],"#), &format!(r#""centre":[{x},{y},310],"#), 1);
        }
        let cambered = Built { json, wheels: b.wheels.clone(), hinges: b.hinges.clone(), masses: b.masses.clone(), spin_inertia: b.spin_inertia };
        let (frames, _) = run(&finish(&cambered, r#"{"duration":0.2,"output":0.1,"start":"rest"}"#));
        let m = total_mass(&cambered) * 1e-3;
        for f in &frames {
            let w = loads(f);
            let cc = whole_centre(&cambered, f);
            let x = |k: usize| v(item(f, "tyres", k), "contact")[0];
            let (front, rear) = (0.5 * (x(0) + x(1)), 0.5 * (x(2) + x(3)));
            let want = m * G * (cc[0] - rear) / (front - rear);
            let total: f64 = w.iter().sum();
            println!("camber {camber}: total {:.1e} off the weight, front {:.1e} off the lever rule, sides {:.1e} apart", (total - m * G).abs() / (m * G), (w[0] + w[1] - want).abs() / want, (w[0] - w[1]).abs() / w[0]);
            assert!((total - m * G).abs() < 5e-6 * m * G, "{w:?}");
            // (the rest takes each tyre's load at its wheel's centre; in the motion it acts where the wheel's plane
            // meets the road, which the body's pitch moves a little along: some 1e-5 of the wheelbase at 6 degrees)
            assert!((w[0] + w[1] - want).abs() < 3e-5 * want, "{w:?} {want}");
            assert!((w[0] - w[1]).abs() < 1e-7 * w[0] && (w[2] - w[3]).abs() < 1e-7 * w[2], "{w:?}");
        }
    }
}

/// A vehicle at 20 m/s runs for 20 s within the arithmetic limit of a motion over time.
#[test]
fn a_vehicle_cruises_for_twenty_seconds() {
    let b = build(&CAR, 20000.0, 0.0, "", r#","speeds":[{"body":0,"dir":[1,0,0],"times":[0,20],"values":[20000,20000]}]"#);
    let started = std::time::Instant::now();
    let (frames, summary) = run(&finish(&b, r#"{"duration":20,"output":1,"start":"rest"}"#));
    println!("cruise: {} steps for 20 s, {:.1} s here", num(&summary, "steps"), started.elapsed().as_secs_f64());
    assert_eq!(frames.len(), 21);
}

/// A wheel spun up by a drive torque well past its grip, and another locked by a brake: the frames report each wheel's
/// own slip ratio (from its spin, the speed and the loaded radius), while the curves read the contact's slip, which
/// stops at 1, and the summary keeps the largest of the wheel's own.
#[test]
fn a_spinning_or_locked_wheel_reports_its_own_slip() {
    let speed = 20000.0;
    let probe = build(&CAR, speed, 0.0, "", "");
    let h = &probe.hinges;
    let ramp = |joint: usize, torque: f64| format!(r#"{{"joint":{joint},"times":[0,0.1,0.2,2],"values":[0,0,{torque},{torque}]}}"#);
    let torques = [ramp(h[0], 2.5e6), ramp(h[1], 2.5e6), ramp(h[2], -1.2e6), ramp(h[3], -1.2e6)].join(",");
    let b = build(&CAR, speed, 0.0, "", &format!(r#","torques":[{torques}]"#));
    let (frames, summary) = run(&finish(&b, r#"{"duration":1,"output":0.25,"start":"rest","tolerance":1e-8}"#));
    let mut most: f64 = 0.0;
    for f in &frames {
        for k in 0..4 {
            let (wheel, t) = (item(f, "bodies", b.wheels[k]), item(f, "tyres", k));
            let (c, at) = (v(wheel, "centre"), v(t, "contact"));
            let loaded = (c[2] - at[2]).hypot(c[0] - at[0]);
            let spin = v(wheel, "angularVelocity")[1].to_radians();
            let vx = v(wheel, "velocity")[0];
            let own = (spin * loaded - vx) / vx.abs();
            let slip = num(t, "slipRatio");
            assert!((slip - own).abs() < 1e-6 * own.abs().max(1e-3), "{slip} {own}");
            assert!(num(t, "transientSlipRatio").abs() <= 1.0 + 1e-9);
            most = most.max(own.abs());
        }
    }
    let last = item(frames.last().unwrap(), "tyres", 0);
    println!("spinning: slip ratio {:.2} (the curves read {:.3}), locked {:.2}", num(last, "slipRatio"), num(last, "transientSlipRatio"), num(item(frames.last().unwrap(), "tyres", 2), "slipRatio"));
    assert!(num(last, "slipRatio") > 5.0 && num(last, "transientSlipRatio") > 0.99);
    let largest = summary.get_arr("tyres").unwrap().iter().map(|t| num(t, "slipRatio")).fold(0.0, f64::max);
    assert!(largest >= most * (1.0 - 1e-9), "{largest} {most}");
}

/// A parked vehicle shoved sideways rocks on its tyres' contact springs: what goes into the contacts comes back
/// (`contact` rises and falls), what the damping takes (`dissipated`) never falls, and the total stays put.
#[test]
fn what_the_contacts_hold_comes_back_and_dissipated_never_falls() {
    let b = build(&CAR, 0.0, 0.0, "", "");
    let shoved = b.json.replace(r#""velocity":[0,-0,0]"#, r#""velocity":[0,0,0]"#).replace(r#""velocity":[0,0,0]"#, r#""velocity":[0,100,0]"#);
    let b = Built { json: shoved, wheels: b.wheels.clone(), hinges: b.hinges.clone(), masses: b.masses.clone(), spin_inertia: b.spin_inertia };
    let (frames, summary) = run(&finish(&b, r#"{"duration":3,"output":0.05,"start":"rest","tolerance":1e-8}"#));
    let energy = |f: &Json, key: &str| num(f.get("energy").unwrap(), key);
    let start = energy(&frames[0], "kinetic");
    let (mut fell, mut most, mut gave_back) = (0.0_f64, 0.0_f64, false);
    for w in frames.windows(2) {
        fell = fell.max(energy(&w[0], "dissipated") - energy(&w[1], "dissipated"));
        most = most.max(energy(&w[1], "contact"));
        gave_back |= energy(&w[1], "contact") < energy(&w[0], "contact") - 1e-3 * start;
    }
    let end = frames.last().unwrap();
    println!("shoved: dissipated fell by at most {fell:.1e} N mm, contacts held up to {most:.0} of {start:.0} N mm, energy error {:.1e}", num(&summary, "energyError"));
    assert!(fell <= 1e-9 * start, "{fell}");
    assert!(gave_back && most > 0.1 * start);
    assert!(energy(end, "dissipated") > 0.9 * start, "{}", energy(end, "dissipated"));
    assert!(num(&summary, "energyError") < 1e-4 * start);
}

/// Wheels geared together can still roll: here the rear wheels turn on the body itself (a beam axle) and a gear of
/// ratio 1 makes them turn as one. While the vehicle settles one of them is held and its partner with it through the
/// gear (holding both would hold it twice), on the level and on a slope.
#[test]
fn geared_wheels_are_held_while_the_vehicle_settles() {
    let probe = build(&CAR, 0.0, 0.0, "", "");
    let (h, w) = (&probe.hinges, &probe.wheels);
    let gear = format!(r#"{{"type":"gear","jointA":{},"jointB":{},"ratio":1}}"#, h[2], h[3]);
    let slope = r#","surface":{"x":[-100000,-10000,0,10000,100000],"z":[-5000,-500,0,500,5000]}"#;
    for surface in ["", slope] {
        let b = build(&CAR, 0.0, 0.0, "", surface);
        let mut json = b.json.replacen(r#"],"springs":"#, &format!(r#",{gear}],"springs":"#), 1);
        for k in [2, 3] {
            // the rear wheels' hinges on the body, not on their carriers
            json = json.replacen(&format!(r#""a":{},"b":{},"#, w[k], w[k] - 1), &format!(r#""a":{},"b":0,"#, w[k]), 1);
        }
        let geared = Built { json, wheels: b.wheels.clone(), hinges: b.hinges.clone(), masses: b.masses.clone(), spin_inertia: b.spin_inertia };
        let (frames, _) = run(&finish(&geared, r#"{"duration":0.2,"output":0.1,"start":"rest"}"#));
        let still = size(whole_acceleration(&geared, &frames[0]));
        let loads = loads(&frames[0]);
        println!("geared wheels{}: rest with loads {loads:?}, the whole accelerating at {still:.1e} mm/s^2", if surface.is_empty() { "" } else { " on a slope" });
        assert!(still < 1e-6 * G, "{still}");
        assert!(loads.iter().all(|&l| l > 1000.0), "{loads:?}");
    }
}
