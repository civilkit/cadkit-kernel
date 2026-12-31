//! `mbdFromMates` (docs/mbd-mates.md): synthetic assemblies of each mate kind exported to mbdRun's bodies and joints, and
//! mbdRun driven over the export reproducing the placements `solvePoses` gives for the same driver values.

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

fn s(j: &Json) -> String {
    ck_json::to_string(j)
}

// ------------------------------------------------------------------------------ parts

const CYL: &str = r#"{"format":"ck-part","version":1,"features":[
 {"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c","r":5}],"constraints":[]},
 {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20}]}"#;

fn boxp(w: f64, d: f64, h: f64, conns: &[(&str, V, V, V)]) -> String {
    let mut c = String::new();
    for (id, o, x, y) in conns {
        c.push_str(&format!(
            r#",{{"type":"connector","id":"{id}","name":"{id}","anchor":{{"kind":"frame","origin":[{},{},{}],"xDir":[{},{},{}],"yDir":[{},{},{}]}}}}"#,
            o[0], o[1], o[2], x[0], x[1], x[2], y[0], y[1], y[2]
        ));
    }
    format!(
        r#"{{"format":"ck-part","version":1,"features":[
{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":0,"y":0}},{{"id":"p2","x":{w},"y":0}},{{"id":"p3","x":{w},"y":{d}}},{{"id":"p4","x":0,"y":{d}}}],
"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}},
{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{h}}}{c}]}}"#
    )
}
fn ins(id: &str, part: &str, extra: &str) -> String {
    format!(r#"{{"type":"insertPart","id":"{id}","name":"{id}","part":{part}{extra}}}"#)
}
fn mate(id: &str, kind: &str, a: &str, b: &str, extra: &str) -> String {
    format!(r#"{{"type":"mate","id":"{id}","kind":"{kind}","a":"{a}","b":"{b}"{extra}}}"#)
}
fn cmate(id: &str, kind: &str, a: (&str, &str), b: (&str, &str), extra: &str) -> String {
    format!(
        r#"{{"type":"mate","id":"{id}","kind":"{kind}","a":{{"kind":"connector","id":"{}","component":"{}"}},"b":{{"kind":"connector","id":"{}","component":"{}"}}{extra}}}"#,
        a.0, a.1, b.0, b.1
    )
}
fn doc(features: &[String]) -> String {
    format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","))
}

/// Regenerate `features` under `tag` (no errors) and export it.
fn export(tag: &str, features: &[String], extra: &str) -> Json {
    let r = call(&format!(r#"{{"type":"regen","tag":"{tag}","part":{}}}"#, doc(features)));
    assert_eq!(r.get_arr("errors").map_or(0, |e| e.len()), 0, "{}", s(&r));
    call(&format!(r#"{{"type":"mbdFromMates","tag":"{tag}"{extra}}}"#))
}

// ------------------------------------------------------------------------------ comparing the two solvers

fn vec3(j: &Json) -> V {
    j.as_vec3().unwrap()
}
fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn add(a: V, b: V) -> V {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn sc(a: V, k: f64) -> V {
    [a[0] * k, a[1] * k, a[2] * k]
}
fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V, b: V) -> V {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
/// `v` turned by the unit quaternion `(w, x, y, z)`.
fn qrot(q: &[f64], v: V) -> V {
    let (w, u) = (q[0], [q[1], q[2], q[3]]);
    let t = sc(cross(u, v), 2.0);
    add(add(v, sc(t, w)), cross(u, t))
}
/// A component's place frame in a `solvePoses` pose: `(o, x, y, z)`.
fn place(pose: &Json, id: &str) -> [V; 4] {
    let c = pose.get_arr("places").unwrap().iter().find(|c| c.get_str("id") == Some(id)).unwrap();
    let p = c.get("place").unwrap();
    ["o", "x", "y", "z"].map(|k| vec3(p.get(k).unwrap()))
}
fn at(p: &[V; 4], l: V) -> V {
    add(p[0], add(sc(p[1], l[0]), add(sc(p[2], l[1]), sc(p[3], l[2]))))
}

/// The joint that driver `mate` drives, and its coordinate for the driver value `v`.
fn joint_of(ex: &Json, mate: &str, v: f64) -> (usize, f64) {
    for (k, j) in ex.get_arr("joints").unwrap().iter().enumerate() {
        for d in j.get_arr("drivers").map(|d| d.to_vec()).unwrap_or_default() {
            if d.get_str("mate") == Some(mate) {
                return (k, d.get_f64("scale").unwrap() * (v - d.get_f64("zero").unwrap()));
            }
        }
    }
    panic!("no joint is driven by {mate}: {}", s(ex))
}

/// Drive the document by `driver` through `values` with `solvePoses` and the export with `mbdRun` (a drive on the driver's
/// hinge, swept from the first to the last value in equal steps), and check that every body is where the pose solver puts its
/// components, to `tol` mm.
fn same_motion(tag: &str, ex: &Json, driver: &str, values: &[f64], tol: f64) {
    let poses: Vec<String> = std::iter::once("{}".to_string()).chain(values.iter().map(|v| format!(r#"{{"{driver}":{v}}}"#))).collect();
    let sp = call(&format!(r#"{{"type":"solvePoses","tag":"{tag}","contact":false,"poses":[{}]}}"#, poses.join(",")));
    let ps = sp.get_arr("poses").unwrap();
    assert!(ps.iter().all(|p| p.get_bool("ok") == Some(true)), "{}", s(&sp));
    let (j, from) = joint_of(ex, driver, values[0]);
    let (_, to) = joint_of(ex, driver, *values.last().unwrap());
    let mut joints = ex.get_arr("joints").unwrap().to_vec();
    assert_eq!(joints[j].get_str("type"), Some("hinge"), "the driver's joint is a hinge");
    joints.push(ck_json::parse(&format!(r#"{{"type":"drive","joint":{j}}}"#)).unwrap());
    let req = ck_json::Obj::new()
        .put("type", "mbdRun")
        .put("bodies", ex.get("bodies").unwrap().clone())
        .put("joints", Json::Arr(joints.clone()))
        .put("sweep", Json::Arr(vec![ck_json::parse(&format!(r#"{{"joint":{},"from":{from},"to":{to}}}"#, joints.len() - 1)).unwrap()]))
        .put("steps", values.len() as f64)
        .build();
    let run = call(&s(&req));
    assert_eq!(run.get("error"), Some(&Json::Null), "{}", s(&run));
    let frames = run.get_arr("frames").unwrap();
    assert_eq!(frames.len(), values.len());
    // the steps must land on the values asked
    for (k, v) in values.iter().enumerate() {
        let want = values[0] + (values[values.len() - 1] - values[0]) * k as f64 / (values.len() - 1) as f64;
        assert!((v - want).abs() < 1e-9, "values must be evenly spaced");
    }
    let assembled = &ps[0];
    for (bi, b) in ex.get_arr("bodies").unwrap().iter().enumerate() {
        let origin = vec3(b.get("origin").unwrap());
        for c in b.get_arr("components").unwrap() {
            let id = c.as_str().unwrap();
            let p0 = place(assembled, id);
            for (k, f) in frames.iter().enumerate() {
                let fb = &f.get_arr("bodies").unwrap()[bi];
                let (pos, rot) = (vec3(fb.get("pos").unwrap()), fb.get_arr("rot").unwrap().iter().map(|x| x.as_f64().unwrap()).collect::<Vec<_>>());
                let pk = place(&ps[k + 1], id);
                for l in [[0.0, 0.0, 0.0], [40.0, 0.0, 0.0], [0.0, 40.0, 0.0], [0.0, 0.0, 40.0]] {
                    let (x0, want) = (at(&p0, l), at(&pk, l));
                    let got = add(pos, qrot(&rot, sub(x0, origin)));
                    let d = sub(got, want);
                    assert!(dot(d, d).sqrt() < tol, "{tag}: {id} at {driver} = {}: mbdRun {got:?}, solvePoses {want:?}", values[k]);
                }
            }
        }
    }
}

fn joints(ex: &Json) -> Vec<Json> {
    ex.get_arr("joints").unwrap().to_vec()
}
fn unmapped(ex: &Json, mate: &str) -> Option<String> {
    ex.get_arr("unmapped").unwrap().iter().find(|u| u.get_str("mate") == Some(mate)).map(|u| u.get_str("reason").unwrap().to_string())
}

// ------------------------------------------------------------------------------ hinge

fn hinge_doc(extra: &str) -> Vec<String> {
    vec![
        ins("F1", CYL, r#","fixed":true"#),
        ins("F2", CYL, r#","dx":100,"dy":7,"dz":3"#),
        mate("F3", "hinge", "F2.S.e1@F2.1", "F2.S.e1@F1.1", &format!(r#","a2":"F2.C0@F2.1","b2":"F2.C1@F1.1"{extra}"#)),
    ]
}

#[test]
fn a_hinge_is_a_hinge_joint_on_the_ground() {
    let ex = export("h1", &hinge_doc(r#","min":-30,"max":75"#), "");
    assert_eq!(ex.get_arr("ground").unwrap().len(), 1, "{}", s(&ex));
    assert_eq!(ex.get_arr("ground").unwrap()[0].as_str(), Some("F1"));
    let bodies = ex.get_arr("bodies").unwrap();
    assert_eq!(bodies.len(), 1);
    assert_eq!(bodies[0].get_arr("components").unwrap()[0].as_str(), Some("F2"));
    assert!(bodies[0].get("mass").is_none(), "no density, no mass: {}", s(&ex));
    let js = joints(&ex);
    assert_eq!(js.len(), 1, "{}", s(&ex));
    let j = &js[0];
    assert_eq!(j.get_str("type"), Some("hinge"));
    assert_eq!(j.get_f64("a"), Some(0.0));
    assert_eq!(j.get("b"), Some(&Json::Null));
    assert_eq!(j.get_str("mate"), Some("F3"));
    // the range in the joint's coordinate (scale 1, zero 0 here)
    assert_eq!((j.get_f64("min"), j.get_f64("max")), (Some(-30.0), Some(75.0)), "{}", s(j));
    assert!(ex.get_arr("unmapped").unwrap().is_empty(), "{}", s(&ex));
    same_motion("h1", &ex, "F3", &[0.0, 25.0, 50.0, 75.0], 1e-6);
    same_motion("h1", &ex, "F3", &[0.0, -10.0, -20.0, -30.0], 1e-6);
}

#[test]
fn a_hinge_with_its_parts_the_other_way_round_turns_the_same() {
    // the fixed part named first: the hinge moves its b
    let f = vec![
        ins("F1", CYL, r#","fixed":true"#),
        ins("F2", CYL, r#","dx":100,"dy":7,"dz":3"#),
        mate("F3", "hinge", "F2.S.e1@F1.1", "F2.S.e1@F2.1", r#","a2":"F2.C1@F1.1","b2":"F2.C0@F2.1""#),
    ];
    let ex = export("h2", &f, "");
    assert_eq!(joints(&ex).len(), 1, "{}", s(&ex));
    same_motion("h2", &ex, "F3", &[0.0, 40.0, 80.0], 1e-6);
}

#[test]
fn densities_give_mass_centre_and_inertia() {
    let ex = export("h3", &hinge_doc(""), r#","densities":{"F2":7850}"#);
    let b = &ex.get_arr("bodies").unwrap()[0];
    let vol = std::f64::consts::PI * 25.0 * 20.0;
    let m = vol * 7850.0 * 1e-9;
    assert!((b.get_f64("mass").unwrap() - m).abs() < 1e-9 * m, "{}", s(b));
    // a solid cylinder r 5, length 20: about its axis m r^2 / 2, across m (3 r^2 + h^2) / 12; the products of inertia 0
    let i: Vec<f64> = b.get_arr("inertia").unwrap().iter().map(|x| x.as_f64().unwrap()).collect();
    let (axial, across) = (m * 25.0 / 2.0, m * (75.0 + 400.0) / 12.0);
    let mut d = [i[0], i[1], i[2]];
    d.sort_by(|a, b| a.partial_cmp(b).unwrap());
    assert!((d[0] - axial).abs() < 1e-6 * axial && (d[1] - across).abs() < 1e-6 * across && (d[2] - across).abs() < 1e-6 * across, "{i:?}");
    assert!(i[3..].iter().all(|x| x.abs() < 1e-9 * across), "{i:?}");
    // the centre is the cylinder's middle, as the component's own volume centroid
    let c = vec3(b.get("centre").unwrap());
    let o = vec3(b.get("origin").unwrap());
    assert!(dot(sub(c, o), sub(c, o)).sqrt() < 1e-6, "box centre {o:?} and centroid {c:?} of a cylinder agree");
    // a density for some parts of a body only: none given
    let ex = export("h3", &hinge_doc(""), r#","densities":{"F1":7850}"#);
    assert!(ex.get_arr("bodies").unwrap()[0].get("mass").is_none());
}

// ------------------------------------------------------------------------------ slider-crank (connector joints, a closed loop)

fn slider_crank() -> Vec<String> {
    let (px, py) = (15.0, 25.98076211353316);
    let xs = px + (100.0f64 * 100.0 - py * py).sqrt();
    let (x, y, z) = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
    let g = boxp(10.0, 10.0, 10.0, &[("G_O", [0.0; 3], x, y), ("G_S", [xs, 0.0, 0.0], y, z)]);
    let k = boxp(10.0, 10.0, 10.0, &[("K_O", [0.0; 3], x, y), ("K_P", [px, py, 0.0], x, y)]);
    let r = boxp(10.0, 10.0, 10.0, &[("R_P", [px, py, 0.0], x, y), ("R_Q", [xs, 0.0, 0.0], x, y)]);
    let sl = boxp(10.0, 10.0, 10.0, &[("S_Q", [xs, 0.0, 0.0], x, y), ("S_G", [xs, 0.0, 0.0], y, z)]);
    vec![
        ins("G", &g, r#","fixed":true"#),
        ins("K", &k, ""),
        ins("R", &r, ""),
        ins("S", &sl, ""),
        cmate("M1", "revolute", ("K_O", "K"), ("G_O", "G"), ""),
        cmate("M2", "revolute", ("R_P", "R"), ("K_P", "K"), ""),
        cmate("M3", "revolute", ("S_Q", "S"), ("R_Q", "R"), ""),
        cmate("M4", "slider", ("S_G", "S"), ("G_S", "G"), r#","min":-40,"max":30"#),
    ]
}

#[test]
fn a_slider_crank_moves_as_the_pose_solver_moves_it() {
    let ex = export("sc", &slider_crank(), "");
    assert!(ex.get_arr("unmapped").unwrap().is_empty(), "{}", s(&ex));
    assert_eq!(ex.get_arr("bodies").unwrap().len(), 3);
    let js = joints(&ex);
    let types: Vec<&str> = js.iter().map(|j| j.get_str("type").unwrap()).collect();
    assert_eq!(types, ["hinge", "hinge", "hinge", "slider"], "{}", s(&ex));
    // the slider's range: the slide mate's own, in the joint's coordinate
    let sl = &js[3];
    assert_eq!(sl.get_str("mate"), Some("M4"));
    let (lo, hi) = (sl.get_f64("min").unwrap(), sl.get_f64("max").unwrap());
    assert!(lo < hi && (hi - lo - 70.0).abs() < 1e-9, "{}", s(sl));
    same_motion("sc", &ex, "M1", &[0.0, 20.0, 40.0, 60.0], 1e-5);
    same_motion("sc", &ex, "M1", &[0.0, -15.0, -30.0], 1e-5);
}

// ------------------------------------------------------------------------------ gears

fn gear_doc(extra: &str) -> Vec<String> {
    vec![
        ins("F1", CYL, r#","fixed":true"#),
        ins("F4", CYL, r#","fixed":true,"dx":30"#),
        ins("F2", CYL, r#","dx":3,"dy":5,"dz":0"#),
        ins("F3", CYL, r#","dx":33,"dy":2,"dz":0"#),
        mate("F5", "hinge", "F2.S.e1@F2.1", "F2.S.e1@F1.1", ""),
        mate("F6", "hinge", "F2.S.e1@F3.1", "F2.S.e1@F4.1", ""),
        mate("F7", "gear", "F2.S.e1@F2.1", "F2.S.e1@F3.1", extra),
    ]
}

#[test]
fn a_gear_pair_turns_as_the_pose_solver_turns_it() {
    for (k, extra) in [r#","ratio":1.5"#, r#","ratio":1.5,"flip":true"#, r#","ratio":0.4"#].iter().enumerate() {
        let tag = format!("g{k}");
        let ex = export(&tag, &gear_doc(extra), "");
        let js = joints(&ex);
        let types: Vec<&str> = js.iter().map(|j| j.get_str("type").unwrap()).collect();
        assert_eq!(types, ["hinge", "hinge", "gear"], "{}", s(&ex));
        assert_eq!(js[2].get_str("mate"), Some("F7"));
        // stopless hinges on the gear's loop: held along the axis, and said so
        assert!(js[0].get_str("note").is_some_and(|n| n.contains("axial")), "{}", s(&js[0]));
        same_motion(&tag, &ex, "F5", &[0.0, 30.0, 60.0, 90.0], 1e-5);
    }
}

#[test]
fn a_couple_of_two_hinges_is_a_gear_by_ratio() {
    let mut f = gear_doc("");
    f.pop();
    f.push(r#"{"type":"mate","id":"F7","kind":"couple","leader":"F5","follower":"F6","ratio":-0.5}"#.to_string());
    let ex = export("cp", &f, "");
    let js = joints(&ex);
    assert_eq!(js.len(), 3, "{}", s(&ex));
    assert_eq!(js[2].get_str("type"), Some("gear"));
    same_motion("cp", &ex, "F5", &[0.0, 40.0, 80.0], 1e-5);
    // a couple whose assembled values do not satisfy it is not exported
    let mut f = gear_doc("");
    f.pop();
    f.push(r#"{"type":"mate","id":"F7","kind":"couple","leader":"F5","follower":"F6","ratio":-0.5,"offset":10}"#.to_string());
    let r = call(&format!(r#"{{"type":"regen","tag":"cq","part":{}}}"#, doc(&f)));
    let ex = call(r#"{"type":"mbdFromMates","tag":"cq"}"#);
    let errs = r.get_arr("errors").map_or(0, |e| e.len());
    if errs == 0 {
        assert!(unmapped(&ex, "F7").is_some_and(|u| u.contains("assembled")), "{}", s(&ex));
    }
}

// ------------------------------------------------------------------------------ rack and pinion

fn rack_doc(extra: &str) -> Vec<String> {
    let (y, z) = ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
    let g = boxp(10.0, 10.0, 10.0, &[("G_S", [0.0, 0.0, -30.0], y, z)]);
    let rack = boxp(40.0, 20.0, 10.0, &[("R_S", [0.0, 0.0, 0.0], y, z)]);
    vec![
        ins("F0", &g, r#","fixed":true"#),
        ins("F1", CYL, r#","fixed":true"#),
        ins("F2", CYL, ""),
        ins("F3", &rack, r#","dx":-20,"dy":0,"dz":-30"#),
        mate("F4", "hinge", "F2.S.e1@F2.1", "F2.S.e1@F1.1", ""),
        cmate("F6", "slider", ("R_S", "F3"), ("G_S", "F0"), ""),
        mate("F5", "rackPinion", "F2.S.e1@F2.1", "F2.S.e2@F3.1", extra),
    ]
}

#[test]
fn a_rack_moves_as_the_pose_solver_moves_it() {
    for (k, extra) in [r#","radius":5,"dir":[1,0,0]"#, r#","radius":5,"dir":[1,0,0],"flip":true"#, r#","radius":8,"dir":[-1,0,0]"#].iter().enumerate() {
        let tag = format!("r{k}");
        let ex = export(&tag, &rack_doc(extra), "");
        let js = joints(&ex);
        let types: Vec<&str> = js.iter().map(|j| j.get_str("type").unwrap()).collect();
        assert_eq!(types, ["hinge", "slider", "rack"], "{}", s(&ex));
        same_motion(&tag, &ex, "F4", &[0.0, 45.0, 90.0, 135.0], 1e-5);
    }
}

// ------------------------------------------------------------------------------ what is not exported, and why

#[test]
fn a_screw_and_a_cylindrical_pair_are_listed_with_the_reason() {
    let f = vec![
        ins("F1", CYL, r#","fixed":true"#),
        ins("F2", CYL, r#","dx":0,"dy":30,"dz":0"#),
        ins("F3", CYL, r#","dx":50,"dy":0,"dz":9"#),
        mate("F4", "hinge", "F2.S.e1@F2.1", "F2.S.e1@F1.1", r#","a2":"F2.C0@F2.1","b2":"F2.C1@F1.1""#),
        mate("F5", "screw", "F2.S.e1@F2.1", "F2.S.e1@F3.1", r#","pitch":2"#),
        mate("F6", "distance", "F2.C0@F3.1", "F2.C1@F1.1", r#","distance":30"#),
    ];
    let ex = export("u1", &f, "");
    assert!(unmapped(&ex, "F5").is_some_and(|u| u.contains("screw")), "{}", s(&ex));
    // the nut is held by the distance alone (a plane on a plane): no joint
    assert!(unmapped(&ex, "F6").is_some(), "{}", s(&ex));
    let js = joints(&ex);
    assert_eq!(js.len(), 1, "{}", s(&ex));
    assert_eq!(js[0].get_str("mate"), Some("F4"));

    // a wheel on a concentric mate only can slide along its axis: no joint, and so no gear
    let mut f = gear_doc(r#","ratio":1.5"#);
    f[5] = mate("F6", "concentric", "F2.S.e1@F3.1", "F2.S.e1@F4.1", "");
    let ex = export("u2", &f, "");
    assert!(unmapped(&ex, "F6").is_some_and(|u| u.contains("cylindrical")), "{}", s(&ex));
    assert!(unmapped(&ex, "F7").is_some(), "{}", s(&ex));
}

#[test]
fn fastened_parts_are_one_body_and_nothing_fixed_is_said() {
    let (x, y) = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
    let a = boxp(10.0, 10.0, 10.0, &[("C1", [0.0, 0.0, 0.0], x, y)]);
    let f = vec![ins("A", &a, ""), ins("B", &a, r#","dx":0"#), cmate("M1", "fastened", ("C1", "B"), ("C1", "A"), "")];
    let ex = export("fx", &f, "");
    assert_eq!(ex.get_arr("ground").unwrap().len(), 0);
    assert!(ex.get_arr("notes").unwrap().iter().any(|n| n.as_str().is_some_and(|n| n.contains("nothing is fixed"))), "{}", s(&ex));
    let b = ex.get_arr("bodies").unwrap();
    assert_eq!(b.len(), 1, "{}", s(&ex));
    assert_eq!(b[0].get_arr("components").unwrap().len(), 2);
    assert_eq!(b[0].get_arr("mates").unwrap()[0].as_str(), Some("M1"));
    assert!(joints(&ex).is_empty());
}

#[test]
fn a_concentric_and_a_coincident_make_a_hinge() {
    // concentric + coincident (a door on a pin) and an angle mate between two planes along the axis
    let f = vec![
        ins("F1", CYL, r#","fixed":true"#),
        ins("F2", CYL, r#","dx":100,"dy":7,"dz":3"#),
        mate("F3", "concentric", "F2.S.e1@F2.1", "F2.S.e1@F1.1", ""),
        mate("F4", "coincident", "F2.C0@F2.1", "F2.C1@F1.1", ""),
    ];
    let ex = export("cc", &f, "");
    let js = joints(&ex);
    assert_eq!(js.len(), 1, "{}", s(&ex));
    assert_eq!(js[0].get_str("type"), Some("hinge"));
    let mates: Vec<&str> = js[0].get_arr("mates").unwrap().iter().map(|m| m.as_str().unwrap()).collect();
    assert_eq!(mates, ["F3", "F4"]);
    assert!(js[0].get("drivers").is_none());
}

#[test]
fn an_angle_limit_is_the_hinges_range_on_the_side_the_pose_solver_reads() {
    let (x, z) = ([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
    // a door on a revolute about y, an angle limit between a side face of each
    let b = boxp(40.0, 10.0, 20.0, &[("C", [0.0; 3], z, x)]);
    let f = vec![
        ins("G", &b, r#","fixed":true"#),
        ins("D", &b, ""),
        cmate("M1", "revolute", ("C", "D"), ("C", "G"), ""),
        r#"{"type":"mate","id":"M2","kind":"limits","a":"F2.S.e1@D.1","b":"F2.S.e1@G.1","of":"angle","min":-20,"max":50}"#.to_string(),
    ];
    let ex = export("lim", &f, "");
    let js = joints(&ex);
    assert_eq!(js.len(), 1, "{}", s(&ex));
    let j = &js[0];
    let mates: Vec<&str> = j.get_arr("mates").unwrap().iter().map(|m| m.as_str().unwrap()).collect();
    assert_eq!(mates, ["M1", "M2"], "{}", s(j));
    let (lo, hi) = (j.get_f64("min").unwrap(), j.get_f64("max").unwrap());
    // -20..50 or -50..20, as the limit reads the hinge's angle
    assert!(((lo + 20.0).abs() < 1e-6 && (hi - 50.0).abs() < 1e-6) || ((lo + 50.0).abs() < 1e-6 && (hi - 20.0).abs() < 1e-6), "{}", s(j));
    // the range is where the pose solver lets the driver go (driver M1 = the joint's coordinate here: zero 0, scale 1)
    let (_, at_lo) = joint_of(&ex, "M1", lo);
    assert!((at_lo - lo).abs() < 1e-9);
    let ok = |v: f64| {
        let r = call(&format!(r#"{{"type":"solvePoses","tag":"lim","contact":false,"poses":[{{"M1":{v}}}]}}"#));
        r.get_arr("poses").unwrap()[0].get_bool("ok") == Some(true)
    };
    assert!(ok(hi - 1.0) && ok(lo + 1.0), "inside {lo}..{hi}");
    assert!(!ok(hi + 1.0) && !ok(lo - 1.0), "outside {lo}..{hi}");
}
