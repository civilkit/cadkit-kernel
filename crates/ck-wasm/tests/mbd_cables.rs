//! `mbdRun` cables through the full server path (docs/mbd.md), checked against closed forms worked out here.

use ck_json::Json;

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
    assert_eq!(r.get("error"), Some(&Json::Null), "{}", ck_json::to_string(&r));
    r.get_arr("frames").unwrap().to_vec()
}

fn close(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} != {b} (tol {tol})");
}

fn num(j: &Json, path: &[&str]) -> f64 {
    let mut v = j;
    for k in path {
        v = match k.parse::<usize>() {
            Ok(i) => v.as_arr().unwrap().get(i).unwrap(),
            Err(_) => v.get(k).unwrap_or_else(|| panic!("no {k} in {}", ck_json::to_string(v))),
        };
    }
    v.as_f64().unwrap_or_else(|| panic!("{path:?} is {}", ck_json::to_string(v)))
}

fn field<'a>(j: &'a Json, path: &[&str]) -> &'a Json {
    let mut v = j;
    for k in path {
        v = match k.parse::<usize>() {
            Ok(i) => v.as_arr().unwrap().get(i).unwrap(),
            Err(_) => v.get(k).unwrap(),
        };
    }
    v
}

/// The acceptance case: a weight on a vertical slider at (0,0,500), a ground pulley at (0,0,1000), the cable on to
/// (400,0,0) on a lever hinged about y at the origin, the hinge angle held by a drive (joint 2); the cable is joint 3.
fn lever(load: &str, extra: &str) -> String {
    format!(
        r#"{{"type":"mbdRun",
        "bodies":[{{"origin":[0,0,500],"mass":10}},{{"origin":[0,0,0]}}],
        "joints":[{{"type":"slider","a":0,"b":null,"at":[0,0,500],"axis":[0,0,1]}},
                  {{"type":"hinge","a":1,"b":null,"at":[0,0,0],"axis":[0,1,0]}},
                  {{"type":"drive","joint":1}},
                  {{"type":"cable","points":[{{"body":0,"at":[0,0,500]}},{{"body":null,"at":[0,0,1000]}},{{"body":1,"at":[400,0,0]}}]}}],
        "loads":[{{"body":0,"at":[0,0,500],"force":{load}}}]{extra}}}"#
    )
}

#[test]
fn acceptance_500_n_on_the_weight_is_500_n_in_the_cable_and_its_moment_at_the_hinge() {
    let f = run(&lever("[0,0,-500]", ""));
    let frame = &f[0];
    close(num(frame, &["joints", "3", "tension"]), 500.0, 1e-9);
    assert_eq!(field(frame, &["joints", "3", "slack"]), &Json::Bool(false));
    close(num(frame, &["joints", "3", "length"]), 500.0 + (400.0f64 * 400.0 + 1e6).sqrt(), 1e-9);
    // the drive supplies the moment about y that the cable's pull at (400,0,0) takes off the lever
    close(num(frame, &["joints", "2", "effort"]), 400.0 * 500.0 * 1000.0 / (400.0f64 * 400.0 + 1e6).sqrt(), 1e-6);
    assert_eq!(frame.get("held"), Some(&Json::Bool(true)));
    // the cable's forces: up on the weight, towards the pulley on the lever, 500 each
    let cable: Vec<&Json> = frame.get_arr("forces").unwrap().iter().filter(|e| e.get("from").and_then(|f| f.get("joint")).and_then(Json::as_f64) == Some(3.0)).collect();
    assert_eq!(cable.len(), 2);
    for e in cable {
        let v: Vec<f64> = e.get_arr("force").unwrap().iter().map(|x| x.as_f64().unwrap()).collect();
        close((v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt(), 500.0, 1e-9);
    }
}

#[test]
fn a_load_swept_from_down_to_up_slackens_the_cable_and_says_so() {
    let f = run(&lever("[0,0,-500]", r#","sweep":[{"load":0,"from":[0,0,-500],"to":[0,0,500]}],"steps":5"#));
    let tension: Vec<f64> = f.iter().map(|fr| num(fr, &["joints", "3", "tension"])).collect();
    close(tension[0], 500.0, 1e-9);
    close(tension[1], 250.0, 1e-9);
    close(tension[2], 0.0, 1e-9);
    for fr in &f[3..] {
        // it would have to push: slack, nothing in it, the weight not held and not determined
        assert_eq!(field(fr, &["joints", "3", "slack"]), &Json::Bool(true));
        assert_eq!(num(fr, &["joints", "3", "tension"]), 0.0);
        assert_eq!(fr.get("balanced"), Some(&Json::Bool(false)));
        assert_eq!(fr.get("held"), Some(&Json::Bool(false)));
        assert_eq!(field(fr, &["bodies", "0", "determined"]), &Json::Bool(false));
        assert_eq!(fr.get("singular"), Some(&Json::Bool(false)));
    }
    // and swept back it is taut again
    let f = run(&lever("[0,0,300]", r#","sweep":[{"load":0,"from":[0,0,300],"to":[0,0,-300]}],"steps":3"#));
    assert_eq!(field(&f[0], &["joints", "3", "slack"]), &Json::Bool(true));
    close(num(&f[2], &["joints", "3", "tension"]), 300.0, 1e-9);
    assert_eq!(field(&f[2], &["joints", "3", "slack"]), &Json::Bool(false));
}

#[test]
fn turning_the_lever_moves_the_weight_by_what_the_cable_pays_out() {
    let f = run(&lever("[0,0,-500]", r#","sweep":[{"joint":2,"from":0,"to":-30}],"steps":4"#));
    let d0 = (400.0f64 * 400.0 + 1e6).sqrt();
    for (k, fr) in f.iter().enumerate() {
        let a = (-10.0 * k as f64).to_radians();
        // turned about +y: (400,0,0) goes to (400 cos a, 0, -400 sin a)
        let (x, z) = (400.0 * a.cos(), -400.0 * a.sin());
        let d = (x * x + (1000.0 - z) * (1000.0 - z)).sqrt();
        close(num(fr, &["bodies", "0", "pos", "2"]), 500.0 + (d - d0), 1e-7);
        close(num(fr, &["joints", "3", "tension"]), 500.0, 1e-7);
        let arm = (x * (1000.0 - z) + z * x) / d; // |r x u| about y for r = (x,0,z), u towards the pulley
        close(num(fr, &["joints", "2", "effort"]), 500.0 * arm, 1e-5);
    }
}

#[test]
fn a_drive_pulling_the_cable_past_its_length_is_refused_naming_the_cable() {
    let r = call(
        r#"{"type":"mbdRun","bodies":[{"origin":[0,0,0]}],
        "joints":[{"type":"slider","a":0,"b":null,"at":[0,0,0],"axis":[0,0,1]},
                  {"type":"drive","body":0,"at":[0,0,0],"dir":[0,0,1]},
                  {"type":"cable","points":[{"body":0,"at":[0,0,0]},{"body":null,"at":[0,0,1000]}]}],
        "sweep":[{"joint":1,"from":100,"to":-100}],"steps":3}"#,
    );
    let e = r.get("error").unwrap();
    assert_eq!(e.get_str("code"), Some("unsolved"));
    assert!(e.get_str("message").unwrap().contains("cable joints[2] would have to stretch"), "{}", ck_json::to_string(e));
    let frames = r.get_arr("frames").unwrap();
    // up to the anchor's side it ran, the cable slack and holding nothing
    assert!(!frames.is_empty());
    assert_eq!(field(&frames[0], &["joints", "2", "slack"]), &Json::Bool(true));
}

#[test]
fn bad_cables_are_bad_input() {
    for joints in [
        r#"[{"type":"cable","points":[{"body":0,"at":[0,0,0]}]}]"#,
        r#"[{"type":"cable","points":[{"body":null,"at":[0,0,0]},{"body":null,"at":[0,0,10]}]}]"#,
        r#"[{"type":"cable","points":[{"body":0,"at":[0,0,0]},{"body":null,"at":[0,0,0]}]}]"#,
        r#"[{"type":"cable","points":[{"body":0,"at":[0,0,0]},{"body":null,"at":[0,0,10]}],"length":9}]"#,
        r#"[{"type":"cable","points":[{"body":3,"at":[0,0,0]},{"body":null,"at":[0,0,10]}]}]"#,
        r#"[{"type":"cable","points":[{"at":[0,0,0]},{"body":null,"at":[0,0,10]}]}]"#,
    ] {
        let r = call(&format!(r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0]}}],"joints":{joints}}}"#));
        assert_eq!(r.get("error").and_then(|e| e.get_str("code")), Some("badInput"), "{joints}");
    }
}

#[test]
fn a_mass_thrown_up_on_a_cable_flies_slack_and_its_snap_is_accounted() {
    let r = call(
        r#"{"type":"mbdRun","bodies":[{"origin":[0,0,0],"mass":10,"velocity":[0,0,1000]}],
        "joints":[{"type":"slider","a":0,"b":null,"at":[0,0,0],"axis":[0,0,1]},
                  {"type":"cable","points":[{"body":0,"at":[0,0,0]},{"body":null,"at":[0,0,1000]}]}],
        "dynamics":{"duration":0.4,"output":0.1,"maxStep":0.001,"tolerance":1e-9}}"#,
    );
    assert_eq!(r.get("error"), Some(&Json::Null), "{}", ck_json::to_string(&r));
    let f = r.get_arr("frames").unwrap();
    let g = 9806.65;
    // flight 2 v0 / g = 0.204 s: slack at 0, 0.1 and 0.2, taut and hanging at 0.3 and 0.4
    for (k, fr) in f.iter().enumerate() {
        let t = 0.1 * k as f64;
        // slack from the start: the starting velocity shortens it
        let slack = t < 0.2039;
        assert_eq!(field(fr, &["joints", "1", "slack"]), &Json::Bool(slack), "t {t}");
        if slack {
            close(num(fr, &["bodies", "0", "pos", "2"]), 1000.0 * t - 0.5 * g * t * t, 1e-6);
            assert_eq!(num(fr, &["joints", "1", "tension"]), 0.0);
        }
        if t > 0.25 {
            close(num(fr, &["joints", "1", "tension"]), 10.0 * g * 1e-3, 1e-9);
            close(num(fr, &["bodies", "0", "velocity", "2"]), 0.0, 1e-6);
        }
        let total = ["kinetic", "potential", "dissipated", "contact"].iter().map(|k| num(fr, &["energy", k])).sum::<f64>() - num(fr, &["energy", "input"]);
        close(total, 5000.0, 0.05);
    }
    let log = field(&r, &["dynamics", "cables", "0"]);
    assert_eq!(num(log, &["joint"]), 1.0);
    assert_eq!(num(log, &["tightened"]), 1.0);
    close(num(log, &["snapLoss"]), 5000.0, 0.05);
    close(num(&f[4], &["energy", "dissipated"]), 5000.0, 0.05);
}

#[test]
fn the_reply_budget_counts_each_cables_own_points() {
    // three two-point cables and 2001 frames fit (64 points a cable were once reserved for each)
    let mut joints = vec![r#"{"type":"slider","a":0,"b":null,"at":[0,0,0],"axis":[0,0,1]}"#.to_string()];
    for c in 0..3 {
        joints.push(format!(r#"{{"type":"cable","points":[{{"body":0,"at":[0,0,0]}},{{"body":null,"at":[{c},0,1000]}}]}}"#));
    }
    let r = call(&format!(r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0],"mass":1}}],"joints":[{}],"dynamics":{{"duration":2,"output":0.001}}}}"#, joints.join(",")));
    assert_eq!(r.get("error"), Some(&Json::Null), "{}", ck_json::to_string(r.get("error").unwrap()));
    assert_eq!(r.get_arr("frames").unwrap().len(), 2001);
}

#[test]
fn a_point_driven_through_its_pulley_ends_the_sweep_naming_the_cable() {
    let r = call(
        r#"{"type":"mbdRun","bodies":[{"origin":[0,0,0]},{"origin":[100,0,0]}],
        "joints":[{"type":"slider","a":0,"b":null,"at":[0,0,0],"axis":[0,0,1]},{"type":"slider","a":1,"b":null,"at":[100,0,0],"axis":[0,0,1]},
          {"type":"drive","body":0,"at":[0,0,0],"dir":[0,0,1]},
          {"type":"cable","points":[{"body":0,"at":[0,0,0]},{"body":null,"at":[0,0,500]},{"body":null,"at":[100,0,500]},{"body":1,"at":[100,0,0]}]}],
        "loads":[{"body":1,"at":[100,0,0],"force":[0,0,-100]}],
        "sweep":[{"joint":2,"from":0,"to":700}],"steps":8}"#,
    );
    let e = r.get("error").unwrap();
    assert_eq!(e.get_str("code"), Some("unsolved"));
    assert!(e.get_str("message").unwrap().contains("cable joints[3] reached the next point"), "{}", ck_json::to_string(e));
    // the frames before it: the weight follows the cable down, 100 N in it
    let f = r.get_arr("frames").unwrap();
    assert_eq!(f.len(), 5);
    for (k, fr) in f.iter().enumerate() {
        close(num(fr, &["bodies", "1", "pos", "2"]), -100.0 * k as f64, 1e-9);
        close(num(fr, &["joints", "3", "tension"]), 100.0, 1e-9);
    }
}

#[test]
fn a_redundant_net_of_cables_holds_with_the_pulling_set() {
    // a point held only by cables to anchors at 0, 60 and 210 degrees in the xz plane, load (-500, 0, -1000): the 60 and
    // 210 degree cables hold it, the 0 degree one is slack (the point is free in y and to turn: not determined)
    let mut joints = Vec::new();
    for d in [0.0f64, 60.0, 210.0] {
        let r = d.to_radians();
        joints.push(format!(r#"{{"type":"cable","points":[{{"body":0,"at":[0,0,0]}},{{"body":null,"at":[{},0,{}]}}]}}"#, 1000.0 * r.cos(), 1000.0 * r.sin()));
    }
    let msg = format!(r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0]}}],"joints":[{}],"loads":[{{"body":0,"at":[0,0,0],"force":[-500,0,-1000]}}]}}"#, joints.join(","));
    let fr = &run(&msg)[0];
    assert_eq!(fr.get("balanced"), Some(&Json::Bool(true)));
    assert_eq!(fr.get("determined"), Some(&Json::Bool(false)));
    let (c60, s60, c210, s210) = (60f64.to_radians().cos(), 60f64.to_radians().sin(), 210f64.to_radians().cos(), 210f64.to_radians().sin());
    let det = c60 * s210 - c210 * s60;
    assert_eq!(field(fr, &["joints", "0", "slack"]), &Json::Bool(true));
    assert_eq!(num(fr, &["joints", "0", "tension"]), 0.0);
    close(num(fr, &["joints", "1", "tension"]), (500.0 * s210 - 1000.0 * c210) / det, 1e-6);
    close(num(fr, &["joints", "2", "tension"]), (c60 * 1000.0 - s60 * 500.0) / det, 1e-6);
}

#[test]
fn a_bounce_on_a_cable_inside_the_first_step_is_followed_not_retried() {
    // 10 kg hanging on a cable at its length, thrown up: slack at once and snapped taut again within the first step
    for vz in [10.0, 40.0, 60.0] {
        let r = call(&format!(
            r#"{{"type":"mbdRun","bodies":[{{"origin":[0,0,0],"mass":10,"velocity":[0,0,{vz}]}}],
            "joints":[{{"type":"slider","a":0,"b":null,"at":[0,0,0],"axis":[0,0,1]}},
              {{"type":"cable","points":[{{"body":0,"at":[0,0,0]}},{{"body":null,"at":[0,0,1000]}}]}}],
            "dynamics":{{"duration":2,"output":1,"maxStep":1}}}}"#
        ));
        assert_eq!(r.get("error"), Some(&Json::Null), "{}", ck_json::to_string(r.get("error").unwrap()));
        let f = r.get_arr("frames").unwrap();
        assert_eq!(f.len(), 3);
        close(num(&f[2], &["joints", "1", "tension"]), 10.0 * 9806.65e-3, 1e-6);
        close(num(&f[2], &["bodies", "0", "pos", "2"]), 0.0, 1e-6);
    }
}
