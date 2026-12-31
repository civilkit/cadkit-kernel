//! `mbdRun` through the full server path (docs/mbd.md), checked against closed forms worked out here without `ck-mbd`.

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
}
fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn scale(a: V, s: f64) -> V {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V, b: V) -> V {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn unit(a: V) -> V {
    scale(a, 1.0 / dot(a, a).sqrt())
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

/// Crank 100, coupler 300, rocker 250, ground 320, in the x-z plane. The crank is driven by the height of its tip.
#[test]
fn four_bar_follows_the_closed_form() {
    let (a, b, c, d) = (100.0_f64, 300.0_f64, 250.0_f64, 320.0_f64);
    let rocker_tip = |theta: f64| {
        let p = [a * theta.cos(), 0.0, a * theta.sin()];
        let e = sub([d, 0.0, 0.0], p);
        let l = dot(e, e).sqrt();
        let along = (b * b - c * c + l * l) / (2.0 * l);
        let up = (b * b - along * along).sqrt();
        let u = unit(e);
        add(p, add(scale(u, along), scale([-u[2], 0.0, u[0]], up)))
    };
    let t0 = 30.0_f64.to_radians();
    let (p0, q0) = ([a * t0.cos(), 0.0, a * t0.sin()], rocker_tip(t0));
    let (lo, hi) = (-60.0_f64.to_radians(), 80.0_f64.to_radians());
    let msg = format!(
        r#"{{"type":"mbdRun","bodies":[{{"origin":{p0:?}}},{{"origin":{q0:?}}}],
        "joints":[{{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,1,0]}},
                  {{"type":"hinge","a":1,"b":null,"at":[{d},0,0],"axis":[0,1,0]}},
                  {{"type":"link","a":0,"pa":{p0:?},"b":1,"pb":{q0:?}}},
                  {{"type":"drive","body":0,"at":{p0:?},"dir":[0,0,2]}}],
        "loads":[{{"body":1,"at":{q0:?},"force":[500,0,0]}}],
        "sweep":[{{"joint":3,"from":{},"to":{}}}],"steps":29}}"#,
        a * lo.sin(),
        a * hi.sin()
    );
    let frames = run(&msg);
    assert_eq!(frames.len(), 29);
    let mut worst: f64 = 0.0;
    for (i, f) in frames.iter().enumerate() {
        let s = i as f64 / 28.0;
        close(num(f, "t"), s, 1e-12);
        let height = a * lo.sin() * (1.0 - s) + a * hi.sin() * s;
        let theta = (height / a).asin();
        let (p, q) = ([a * theta.cos(), 0.0, height], rocker_tip(theta));
        close3(v(item(f, "bodies", 0), "pos"), p, 1e-7);
        let got = v(item(f, "bodies", 1), "pos");
        close3(got, q, 1e-7);
        let angle = |q: V| q[2].atan2(q[0] - d).to_degrees();
        worst = worst.max((angle(got) - angle(q)).abs());
        balanced(f, 1e-4);
        // two-force coupler and virtual work: the drive's effort times the tip's rise is the load's work, sign reversed
        let h = 1e-4;
        let (ahead, behind) = (rocker_tip(((height + h) / a).asin()), rocker_tip(((height - h) / a).asin()));
        close(num(item(f, "joints", 3), "effort"), -500.0 * (ahead[0] - behind[0]) / (2.0 * h), 1e-3);
    }
    println!("four-bar: worst rocker angle error {worst:.2e} deg");
    assert!(worst < 1e-8);
}

/// A lever hinged at the origin about y, propped by a vertical link at x = 400, loaded at x = 1000 and off its plane.
#[test]
fn lever_forces_and_the_hinge_moment() {
    let f = &run(
        r#"{"type":"mbdRun","bodies":[{"name":"lever","origin":[0,0,0],"mass":2}],
        "joints":[{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,1,0]},
                  {"type":"link","a":0,"pa":[400,0,0],"b":null,"pb":[400,0,300]}],
        "loads":[{"body":0,"at":[1000,200,0],"force":[0,50,-100]}]}"#,
    )[0];
    close(num(item(f, "joints", 1), "tension"), 250.0, 1e-8);
    close3(v(item(f, "joints", 0), "reaction"), [0.0, -50.0, -150.0], 1e-8);
    balanced(f, 1e-6);
    let forces = f.get_arr("forces").unwrap();
    assert_eq!(forces.len(), 3);
    let from = |i: usize, kind: &str| forces[i].get("from").unwrap().get_f64(kind);
    assert_eq!((from(0, "joint"), from(1, "joint"), from(2, "load")), (Some(0.0), Some(1.0), Some(0.0)));
    close3(v(&forces[0], "at"), [0.0; 3], 1e-9);
    close3(v(&forces[0], "force"), [0.0, -50.0, -150.0], 1e-8);
    close3(v(&forces[0], "moment"), [20000.0, 0.0, -50000.0], 1e-6);
    close3(v(&forces[1], "at"), [400.0, 0.0, 0.0], 1e-9);
    close3(v(&forces[1], "force"), [0.0, 0.0, 250.0], 1e-8);
    close3(v(&forces[1], "moment"), [0.0; 3], 0.0 + 1e-12);
}

#[test]
fn a_mechanism_that_is_free_under_the_loads_is_not_held() {
    let f = &run(
        r#"{"type":"mbdRun","bodies":[{"origin":[50,0,0]}],
        "joints":[{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,1,0]}],
        "loads":[{"body":0,"at":[100,0,0],"force":[0,0,-10]}]}"#,
    )[0];
    assert_eq!(f.get_bool("held"), Some(false));
    assert!(f.get_arr("forces").unwrap().is_empty());
    close3(v(item(f, "joints", 0), "reaction"), [0.0; 3], 1e-12);
}

/// One double-wishbone corner: each arm is two links to a ball point, plus a tie rod. `side` is 1 left, -1 right.
struct Corner {
    top_y: f64,
    side: f64,
}

const HUB: V = [0.0, 600.0, 300.0];
const LOWER: V = [10.0, 550.0, 200.0];
const UPPER: V = [-15.0, 540.0, 400.0];
const TIE: V = [120.0, 550.0, 310.0];
const RACK: V = [120.0, 260.0, 316.0];

impl Corner {
    fn m(&self, p: V) -> V {
        [p[0], p[1] * self.side, p[2]]
    }

    fn request(&self, sweep: &str, steps: usize) -> String {
        let (s, y) = (self.side, self.top_y);
        let link = |p: V, x: f64, gy: f64, z: f64| format!(r#"{{"type":"link","a":0,"pa":{:?},"b":null,"pb":{:?}}}"#, self.m(p), self.m([x, gy, z]));
        let joints = [
            link(LOWER, LOWER[0] + 100.0, 200.0, 200.0),
            link(LOWER, LOWER[0] - 100.0, 200.0, 200.0),
            link(UPPER, UPPER[0] + 100.0, y, 400.0),
            link(UPPER, UPPER[0] - 100.0, y, 400.0),
            link(TIE, RACK[0], RACK[1], RACK[2]),
            format!(r#"{{"type":"drive","body":0,"at":{:?},"dir":[0,0,1]}}"#, self.m(HUB)),
        ];
        format!(
            r#"{{"type":"mbdRun","bodies":[{{"origin":{:?}}}],"joints":[{}],
            "loads":[{{"body":0,"at":{:?},"force":[500,{},3000]}}],
            "probes":[{{"type":"wheel","body":0,"centre":{:?},"axis":[0,{s},0],"lower":{:?},"upper":{:?}}}],
            "sweep":[{sweep}],"steps":{steps}}}"#,
            self.m(HUB),
            joints.join(","),
            self.m([0.0, 600.0, 0.0]),
            -800.0 * s,
            self.m(HUB),
            self.m(LOWER),
            self.m(UPPER),
        )
    }

    /// Camber, toe, caster and hub of the left-hand corner with the hub at height `z`, in closed form: the ball points
    /// stay on circles about their arms' pivot lines, the tie rod end is where three spheres meet, and the lower arm's
    /// angle is found by bisection.
    fn closed_form(&self, z: f64) -> (f64, f64, f64, V) {
        let dist = |a: V, b: V| dot(sub(a, b), sub(a, b)).sqrt();
        let frame = |l: V, u: V, t: V| {
            let x = unit(sub(u, l));
            let y = unit(cross(x, sub(t, l)));
            [x, y, cross(x, y)]
        };
        let f0 = frame(LOWER, UPPER, TIE);
        let at = |phi: f64| {
            let l = [LOWER[0], 200.0 + 350.0 * phi.cos(), 200.0 + 350.0 * phi.sin()];
            // upper ball: two circles in the y-z plane, taking the outboard meeting point
            let r1 = UPPER[1] - self.top_y;
            let r2 = (dist(LOWER, UPPER).powi(2) - (UPPER[0] - LOWER[0]).powi(2)).sqrt();
            let e = [0.0, l[1] - self.top_y, l[2] - 400.0];
            let d = dot(e, e).sqrt();
            let along = (r1 * r1 - r2 * r2 + d * d) / (2.0 * d);
            let h = (r1 * r1 - along * along).sqrt();
            let n = unit(e);
            let mid = [UPPER[0], self.top_y + along * n[1], 400.0 + along * n[2]];
            let (p, q) = (add(mid, scale([0.0, -n[2], n[1]], h)), add(mid, scale([0.0, n[2], -n[1]], h)));
            let u = if p[1] > q[1] { p } else { q };
            // tie rod end: three spheres
            let (ra, rb, rc) = (dist(LOWER, TIE), dist(UPPER, TIE), dist(RACK, TIE));
            let ex = unit(sub(u, l));
            let i = dot(ex, sub(RACK, l));
            let ey = unit(sub(sub(RACK, l), scale(ex, i)));
            let ez = cross(ex, ey);
            let j = dot(ey, sub(RACK, l));
            let ab = dist(l, u);
            let x = (ra * ra - rb * rb + ab * ab) / (2.0 * ab);
            let y = (ra * ra - rc * rc + i * i + j * j) / (2.0 * j) - i / j * x;
            let w = (ra * ra - x * x - y * y).sqrt();
            let base = add(l, add(scale(ex, x), scale(ey, y)));
            let (p, q) = (add(base, scale(ez, w)), add(base, scale(ez, -w)));
            let t = if dist(p, TIE) < dist(q, TIE) { p } else { q };
            let f = frame(l, u, t);
            let turn = move |w: V| (0..3).fold([0.0; 3], |s, k| add(s, scale(f[k], dot(f0[k], w))));
            (l, u, add(l, turn(sub(HUB, LOWER))), turn([0.0, 1.0, 0.0]))
        };
        let (mut lo, mut hi) = (-0.6, 0.6);
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if at(mid).2[2] < z {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let (l, u, hub, axis) = at(0.5 * (lo + hi));
        ((-axis[2]).asin().to_degrees(), axis[0].atan2(axis[1]).to_degrees(), (l[0] - u[0]).atan2(u[2] - l[2]).to_degrees(), hub)
    }
}

#[test]
fn suspension_angles_match_the_closed_form_on_both_sides() {
    // equal and parallel arms (upper pivots at 190) and a short upper arm (at 300)
    for top_y in [190.0, 300.0] {
        for side in [1.0, -1.0] {
            let c = Corner { top_y, side };
            let frames = run(&c.request(r#"{"joint":5,"from":240,"to":360}"#, 13));
            assert_eq!(frames.len(), 13);
            let mut worst = [0.0_f64; 3];
            for (i, f) in frames.iter().enumerate() {
                let (camber, toe, caster, hub) = c.closed_form(240.0 + 10.0 * i as f64);
                let p = item(f, "probes", 0);
                for (k, (key, want)) in [("camber", camber), ("toe", toe), ("caster", caster)].into_iter().enumerate() {
                    worst[k] = worst[k].max((num(p, key) - want).abs());
                }
                close3(v(p, "centre"), c.m(hub), 1e-6);
                balanced(f, 1e-4);
            }
            println!("suspension top_y {top_y} side {side}: worst camber/toe/caster error {worst:?} deg");
            assert!(worst.iter().all(|w| *w < 1e-7), "{worst:?}");
        }
    }
    let (camber, toe, ..) = Corner { top_y: 300.0, side: 1.0 }.closed_form(360.0);
    assert!(camber < -0.3 && toe.abs() > 0.01, "the case exercises both angles: {camber} {toe}");
}

#[test]
fn steering_moves_the_rod_end_and_one_step_is_the_assembly() {
    let c = Corner { top_y: 300.0, side: 1.0 };
    let sweep = r#"{"joint":4,"groundFrom":[120,250,316],"groundTo":[120,270,316]}"#;
    let frames = run(&c.request(sweep, 3));
    let toe: Vec<f64> = frames.iter().map(|f| num(item(f, "probes", 0), "toe")).collect();
    close(toe[1], 0.0, 1e-8);
    // the arm is in front of the steering axis: a rod end further out turns the wheel out
    assert!(toe[0] > 0.5 && toe[2] < -0.5, "{toe:?}");
    // the last frame's rod keeps its length to the moved end
    let e = frames[2].get_arr("forces").unwrap().iter().find(|e| e.get("from").unwrap().get_f64("joint") == Some(4.0)).unwrap();
    close(dot(sub(v(e, "at"), [120.0, 270.0, 316.0]), sub(v(e, "at"), [120.0, 270.0, 316.0])).sqrt(), dot(sub(TIE, RACK), sub(TIE, RACK)).sqrt(), 1e-7);

    let one = run(&c.request(r#"{"joint":5,"from":240,"to":360}"#, 1));
    assert_eq!(one.len(), 1);
    close3(v(item(&one[0], "bodies", 0), "pos"), HUB, 1e-9);
}

#[test]
fn travel_out_of_reach_returns_the_frames_before_it() {
    let c = Corner { top_y: 190.0, side: 1.0 };
    let r = call(&c.request(r#"{"joint":5,"from":300,"to":900}"#, 7));
    let e = r.get("error").unwrap();
    assert_eq!(e.get_str("code"), Some("unsolved"));
    let n = num(e, "frame") as usize;
    assert!((1..6).contains(&n), "{n}");
    assert_eq!(r.get_arr("frames").unwrap().len(), n);
    assert!(!e.get_str("message").unwrap().is_empty());
}

#[test]
fn bad_input_is_reported_not_run() {
    let body = r#""bodies":[{"origin":[0,0,0]}]"#;
    let hinge = r#"{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,1,0]}"#;
    let drive = r#"{"type":"drive","body":0,"at":[9,0,0],"dir":[0,0,1]}"#;
    let probe = |p: &str| format!(r#"{body},"probes":[{p}]"#);
    let one = |j: &str| format!(r#"{body},"joints":[{j}]"#);
    let many = |item: &str, n: usize| vec![item; n].join(",");
    let cases = vec![
        r#""bodies":5"#.to_string(),
        r#""bodies":[5]"#.to_string(),
        r#""bodies":[{}]"#.to_string(),
        r#""bodies":[{"origin":[0,0]}]"#.to_string(),
        r#""bodies":[{"origin":[0,0,"NaN"]}]"#.to_string(),
        r#""bodies":[{"origin":[0,0,1e308]}]"#.to_string(),
        r#""bodies":[{"origin":[0,0,0],"mass":-1}]"#.to_string(),
        format!(r#""bodies":[{}]"#, many(r#"{"origin":[0,0,0]}"#, 65)),
        one(r#"{"type":"slider"}"#),
        one(r#"{"type":"ball","a":1,"b":null,"at":[0,0,0]}"#),
        one(r#"{"type":"ball","a":-1,"b":null,"at":[0,0,0]}"#),
        one(r#"{"type":"ball","a":0.5,"b":null,"at":[0,0,0]}"#),
        one(r#"{"type":"ball","a":0,"b":0,"at":[0,0,0]}"#),
        one(r#"{"type":"ball","a":0,"at":[0,0,0]}"#),
        one(r#"{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,0,0]}"#),
        one(r#"{"type":"link","a":0,"pa":[1,0,0],"b":null,"pb":[1,0,0]}"#),
        one(r#"{"type":"drive","body":null,"at":[0,0,0],"dir":[0,0,1]}"#),
        one(r#"{"type":"drive","body":0,"at":[0,0,0],"dir":[0,0,0]}"#),
        one(&many(hinge, 61)),
        one(&many(drive, 201)),
        format!(r#"{body},"loads":[{{"body":2,"at":[0,0,0],"force":[0,0,0]}}]"#),
        format!(r#"{body},"loads":[{{"body":0,"at":[0,0,0],"force":[0,0,null]}}]"#),
        probe(r#"{"type":"gauge"}"#),
        probe(r#"{"type":"wheel","body":3,"centre":[0,0,0],"axis":[0,1,0],"lower":[0,0,0],"upper":[0,0,1]}"#),
        probe(r#"{"type":"wheel","body":0,"centre":[0,0,0],"axis":[0,0,0],"lower":[0,0,0],"upper":[0,0,1]}"#),
        probe(r#"{"type":"wheel","body":0,"centre":[0,0,0],"axis":[0,1,0],"lower":[0,0,1],"upper":[0,0,1]}"#),
        format!(r#"{},"sweep":[{{"joint":1,"from":0,"to":1}}]"#, one(drive)),
        format!(r#"{},"sweep":[{{"joint":0,"from":0,"to":1}}]"#, one(hinge)),
        format!(r#"{},"sweep":[{{"joint":0,"from":0}}]"#, one(drive)),
        format!(r#"{},"sweep":[{{"joint":0,"from":0,"to":1}},{{"joint":0,"from":0,"to":1}}]"#, one(drive)),
        r#""steps":0"#.to_string(),
        r#""steps":2.5"#.to_string(),
        r#""steps":"3""#.to_string(),
        r#""steps":1e12"#.to_string(),
        r#""steps":2002"#.to_string(),
        format!(r#"{},"steps":2001"#, one(&many(drive, 200))),
    ];
    for c in &cases {
        let r = call(&format!(r#"{{"type":"mbdRun",{c}}}"#));
        let e = r.get("error").unwrap();
        assert_eq!(e.get_str("code"), Some("badInput"), "{c}: {}", ck_json::to_string(&r));
        assert!(r.get_arr("frames").unwrap().is_empty(), "{c}");
    }
    // nothing at all is a mechanism with nothing in it
    assert_eq!(run(r#"{"type":"mbdRun"}"#).len(), 1);
}

/// A wishbone with a hinged lower and upper arm (both bodies), a tie rod and a spring link, everything moved `x`
/// along the car and each body origin `off` from where it would sit. Returns the request and the tie rod and spring
/// tensions, from the sixteen balance equations solved here.
fn jointed_corner(x: f64, side: f64, off: V) -> (String, f64, f64) {
    let at = |p: V| [p[0] + x, p[1] * side, p[2]];
    let (li, ui, lbj, ubj) = (at([0.0, 250.0, 150.0]), at([0.0, 350.0, 400.0]), at([0.0, 700.0, 130.0]), at([-10.0, 660.0, 450.0]));
    let (tr_u, tr_g, sp_a, sp_g) = (at([-120.0, 680.0, 200.0]), at([-120.0, 250.0, 210.0]), at([0.0, 550.0, 150.0]), at([0.0, 500.0, 550.0]));
    let (cp, load) = (at([0.0, 720.0, -150.0]), [500.0, 1000.0 * side, 4000.0]);
    let origins = [add(at([0.0, 700.0, 300.0]), off), add(at([0.0, 450.0, 150.0]), off), add(at([0.0, 500.0, 400.0]), off)];
    let msg = format!(
        r#"{{"type":"mbdRun","bodies":[{{"origin":{:?}}},{{"origin":{:?}}},{{"origin":{:?}}}],
        "joints":[{{"type":"hinge","a":1,"b":null,"at":{li:?},"axis":[1,0,0]}},{{"type":"hinge","a":2,"b":null,"at":{ui:?},"axis":[1,0,0]}},
                  {{"type":"ball","a":0,"b":1,"at":{lbj:?}}},{{"type":"ball","a":0,"b":2,"at":{ubj:?}}},
                  {{"type":"link","a":0,"pa":{tr_u:?},"b":null,"pb":{tr_g:?}}},{{"type":"link","a":1,"pa":{sp_a:?},"b":null,"pb":{sp_g:?}}}],
        "loads":[{{"body":0,"at":{cp:?},"force":{load:?}}}]}}"#,
        origins[0], origins[1], origins[2]
    );
    // By hand: the two-force spring and tie rod; each arm passes on to the upright what its hinge line cannot take,
    // so the moment about that line (x) is nothing but the spring's (lower) or nothing (upper).
    let (u_tie, u_sp) = (unit(sub(tr_g, tr_u)), unit(sub(sp_g, sp_a)));
    // unknowns: lower ball force on the upright (3), upper ball force (3), tie rod, spring
    let mut a = [[0.0; 9]; 8];
    let column = |a: &mut [[f64; 9]; 8], c: usize, f: V, p: V| {
        // upright: force and moment about the lower ball
        let m = cross(sub(p, lbj), f);
        (0..3).for_each(|k| (a[k][c], a[k + 3][c]) = (f[k], m[k]));
    };
    for k in 0..3 {
        let mut e = [0.0; 3];
        e[k] = 1.0;
        column(&mut a, k, e, lbj);
        column(&mut a, 3 + k, e, ubj);
        // the arms get the opposite, taken about their hinge lines
        a[6][k] = cross(sub(lbj, li), scale(e, -1.0))[0];
        a[7][3 + k] = cross(sub(ubj, ui), scale(e, -1.0))[0];
    }
    column(&mut a, 6, u_tie, tr_u);
    a[6][7] = cross(sub(sp_a, li), u_sp)[0];
    let m = cross(sub(cp, lbj), load);
    (0..3).for_each(|k| (a[k][8], a[k + 3][8]) = (-load[k], -m[k]));
    for c in 0..8 {
        let p = (c..8).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs())).unwrap();
        a.swap(c, p);
        for r in 0..8 {
            if r != c {
                let f = a[r][c] / a[c][c];
                (c..9).for_each(|k| a[r][k] -= f * a[c][k]);
            }
        }
    }
    (msg, a[6][8] / a[6][6], a[7][8] / a[7][7])
}

#[test]
fn forces_do_not_depend_on_body_origins_or_where_the_model_is() {
    for x in [0.0, -2800.0, -4000.0, 5e6] {
        for off in [[0.0; 3], [500.0, -700.0, 300.0], [1e5, 2e4, -3e4]] {
            for side in [1.0, -1.0] {
                let (msg, tie, spring) = jointed_corner(x, side, off);
                let f = &run(&msg)[0];
                assert_eq!(f.get_bool("held"), Some(true), "x {x} off {off:?}");
                close(num(item(f, "joints", 4), "tension"), tie, 1e-6);
                close(num(item(f, "joints", 5), "tension"), spring, 1e-6);
            }
        }
    }
}

#[test]
fn a_pendulum_is_never_held_wherever_its_origin_is() {
    for (p, origin, lever) in [(0.0, 0.0, 10.0), (0.0, -4000.0, 10.0), (0.0, -1e5, 100.0), (1e6, 0.0, 100.0), (1e6, 0.0, 0.01)] {
        let f = &run(&format!(
            r#"{{"type":"mbdRun","bodies":[{{"origin":[{origin},0,0]}}],
            "joints":[{{"type":"hinge","a":0,"b":null,"at":[{p},0,0],"axis":[0,0,1]}}],
            "loads":[{{"body":0,"at":[{},0,0],"force":[0,-1000,0]}}]}}"#,
            p + lever
        ))[0];
        assert_eq!((f.get_bool("balanced"), f.get_bool("held"), f.get_bool("determined")), (Some(false), Some(false), Some(false)), "{p} {origin} {lever}");
    }
}

#[test]
fn an_upright_without_its_tie_rod_is_flagged_as_free() {
    let c = Corner { top_y: 300.0, side: 1.0 };
    let full = c.request(r#"{"joint":5,"from":240,"to":360}"#, 5);
    let tie = format!(r#",{{"type":"link","a":0,"pa":{TIE:?},"b":null,"pb":{RACK:?}}}"#);
    assert!(full.contains(&tie));
    for f in run(&full) {
        assert_eq!((f.get_bool("determined"), item(&f, "probes", 0).get_bool("determined")), (Some(true), Some(true)));
    }
    // the drive is joint 4 once the rod is gone; with and without loads
    let loose = full.replace(&tie, "").replace(r#""joint":5"#, r#""joint":4"#);
    let unloaded = loose.replace(r#""loads""#, r#""unused""#);
    for msg in [loose, unloaded] {
        for f in run(&msg) {
            assert_eq!((f.get_bool("held"), f.get_bool("determined")), (Some(false), Some(false)));
            assert_eq!(item(&f, "probes", 0).get_bool("determined"), Some(false));
            assert_eq!(item(&f, "bodies", 0).get_bool("determined"), Some(false));
        }
    }
}

#[test]
fn a_wheel_that_only_spins_keeps_its_probe() {
    let f = &run(
        r#"{"type":"mbdRun","bodies":[{"origin":[0,0,0]}],
        "joints":[{"type":"hinge","a":0,"b":null,"at":[0,0,0],"axis":[0,1,0]}],
        "probes":[{"type":"wheel","body":0,"centre":[0,0,0],"axis":[0,1,0],"lower":[0,0,0],"upper":[0,0,0.000001]},
                  {"type":"wheel","body":0,"centre":[100,0,0],"axis":[0,1,0],"lower":[0,-1,0],"upper":[0,1,100]}]}"#,
    )[0];
    assert_eq!(f.get_bool("determined"), Some(false));
    assert_eq!(item(f, "probes", 1).get_bool("determined"), Some(false));
    assert_eq!(f.get_bool("balanced"), Some(true));
}

#[test]
fn a_four_bar_far_from_the_origin_and_of_any_size_solves() {
    for (shift, size) in [(0.0, 1e-3), (1e6, 1.0), (9e6, 1.0), (0.0, 1e4)] {
        let (a, d) = (100.0 * size, 320.0 * size);
        let t0 = 20.0_f64.to_radians();
        let p = |x: f64, z: f64| [shift + x, shift, shift + z];
        let tip = p(a * t0.cos(), a * t0.sin());
        let rocker = p(d, 250.0 * size);
        let msg = format!(
            r#"{{"type":"mbdRun","bodies":[{{"origin":{tip:?}}},{{"origin":{rocker:?}}}],
            "joints":[{{"type":"hinge","a":0,"b":null,"at":{:?},"axis":[0,1,0]}},{{"type":"hinge","a":1,"b":null,"at":{:?},"axis":[0,1,0]}},
                      {{"type":"link","a":0,"pa":{tip:?},"b":1,"pb":{rocker:?}}},{{"type":"drive","body":0,"at":{tip:?},"dir":[0,0,1]}}],
            "sweep":[{{"joint":3,"from":{},"to":{}}}],"steps":5}}"#,
            p(0.0, 0.0),
            p(d, 0.0),
            shift + a * t0.sin(),
            shift - 0.9 * a
        );
        let frames = run(&msg);
        let last = v(item(&frames[4], "bodies", 0), "pos");
        close(last[2] - shift, -0.9 * a, 1e-7 * size + 1e-14 * shift);
        close(last[0] - shift, a * (1.0_f64 - 0.81).sqrt(), 1e-7 * size + 1e-14 * shift);
    }
}

#[test]
fn reaction_is_the_force_on_the_end_called_a() {
    for (a, b, z) in [("0", "null", 100.0), ("null", "0", -100.0)] {
        let f = &run(&format!(
            r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0]}}],"joints":[{{"type":"ball","a":{a},"b":{b},"at":[0,0,0]}}],
            "loads":[{{"body":0,"at":[0,0,0],"force":[0,0,-100]}}]}}"#
        ))[0];
        close3(v(item(f, "joints", 0), "reaction"), [0.0, 0.0, z], 1e-9);
    }
}

#[test]
fn an_oversized_reply_is_refused() {
    let probe = r#"{"type":"wheel","body":0,"centre":[0,0,0],"axis":[0,1,0],"lower":[0,0,0],"upper":[0,0,1]}"#;
    let r = call(&format!(r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0]}}],"probes":[{}],"steps":2001}}"#, vec![probe; 200].join(",")));
    assert_eq!(r.get("error").unwrap().get_str("code"), Some("badInput"));
}

/// A wheel steered 25 degrees about an upright axis, then leaned: camber is how far the wheel plane is from vertical,
/// not what the front view shows.
#[test]
fn camber_at_a_large_steer_angle_is_the_inclination_of_the_wheel_plane() {
    let (lean, steer) = (3.53_f64.to_radians(), 25.0_f64.to_radians());
    for side in [1.0, -1.0] {
        // outward axis: top leaning in by `lean`, front pointing in by `steer`
        let axis = [lean.cos() * steer.sin(), side * lean.cos() * steer.cos(), lean.sin()];
        let f = &run(&format!(
            r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0]}}],
            "probes":[{{"type":"wheel","body":0,"centre":[0,0,0],"axis":{axis:?},"lower":[0,0,-1],"upper":[0,0,1]}}]}}"#
        ))[0];
        close(num(item(f, "probes", 0), "camber"), -3.53, 1e-9);
        close(num(item(f, "probes", 0), "toe"), 25.0, 1e-9);
    }
}
