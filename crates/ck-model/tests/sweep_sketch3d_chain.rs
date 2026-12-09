//! A tube-bender path: `sweep` (and `pipe`) along a `sketch3d` chain of straight lines and circular arcs in space,
//! joined end to end with continuous tangents (injection lines, hoses). Each piece carries the section by its own rigid
//! motion (a translation, a rotation about the arc's axis), so a circle gives straight cylinders and torus pieces and the
//! volume is pi r^2 L exactly (Pappus, L the centre-line length). The kernel returns the body only when its volume is
//! the sum of the piece volumes; a path that runs into itself, a corner that is not tangent, a profile not square to
//! the path and a path that is not one open chain are refused with a reason.
mod solids_common;
use ck_core::linalg::Vec3;
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts, RegenResult};
use ck_model::Part;
use solids_common::*;
use std::f64::consts::PI;

/// A sketch3d `id` from points `(name, [x, y, z])` and entities (raw JSON).
fn sk3(id: &str, pts: &[(&str, [f64; 3])], ents: &[String]) -> String {
    let p: Vec<String> = pts.iter().map(|(n, [x, y, z])| format!(r#"{{"id":"{n}","x":{x:?},"y":{y:?},"z":{z:?}}}"#)).collect();
    format!(r#"{{"type":"sketch3d","id":"{id}","points":[{}],"entities":[{}],"constraints":[]}}"#, p.join(","), ents.join(","))
}
fn line(id: &str, a: &str, b: &str) -> String {
    format!(r#"{{"type":"line","id":"{id}","p1":"{a}","p2":"{b}"}}"#)
}
fn arc(id: &str, c: &str, a: &str, b: &str) -> String {
    format!(r#"{{"type":"arc","id":"{id}","c":"{c}","p1":"{a}","p2":"{b}"}}"#)
}
/// A circle of radius `r` at the origin of a sketch on `plane` (raw plane reference).
fn circle(id: &str, plane: &str, r: f64) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r:?}}}],"constraints":[]}}"#)
}
fn sweep(id: &str, op: &str, sketch: &str, path: &str) -> String {
    format!(r#"{{"type":"sweep","id":"{id}","op":"{op}","sketch":"{sketch}","path":{{"kind":"sketch","id":"{path}"}}}}"#)
}
const FRONT: &str = r#"{"kind":"std","id":"front"}"#;

/// The bent line: up 40, a 90 deg bend (R 10) over to +X in the XZ plane, along +X 30, a 90 deg bend (R 10) in the
/// plane spanned by +X and (0, 0.6, -0.8) (normal (0, 0.8, 0.6): not the first bend's plane), then 40 sideways and
/// down. Centre line L = 110 + 10 pi.
fn bent_line(id: &str) -> String {
    sk3(
        id,
        &[
            ("a", [0., 0., 0.]),
            ("b", [0., 0., 40.]),
            ("k1", [10., 0., 40.]),
            ("c", [10., 0., 50.]),
            ("d", [40., 0., 50.]),
            ("k2", [40., 6., 42.]),
            ("e", [50., 6., 42.]),
            ("f", [50., 30., 10.]),
        ],
        &[line("l1", "a", "b"), arc("r1", "k1", "b", "c"), line("l2", "c", "d"), arc("r2", "k2", "d", "e"), line("l3", "e", "f")],
    )
}
const BENT_L: f64 = 110.0 + 10.0 * PI;

fn full(feats: &str) -> (RegenResult, Option<ck_topo::body::Body>) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{feats}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    (r, ex.0.body.clone())
}

fn ok(r: &Res) {
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    assert!(r.valid.is_empty(), "{:?}", r.valid);
    assert_eq!(r.lumps, 1);
}

// ------------------------------------------------------------------ (a) planar chains written as sketch3d

#[test]
fn the_book_handle_as_a_sketch3d_chain_has_the_planar_volume() {
    // features-solids.md, sweep: line, half circle, line in the front plane, circle r 3.5 on the top plane: 2891.1061.
    // A 3D arc is the shorter arc about its centre, so the half circle is two quarter arcs here.
    let planar = run(&format!(
        r#"{{"type":"sketch","id":"F1","plane":{FRONT},"points":[{{"id":"p1","x":0,"y":0}},{{"id":"p2","x":0,"y":14}},{{"id":"p3","x":30,"y":14}},{{"id":"p4","x":30,"y":0}},{{"id":"p5","x":15,"y":14}}],
        "entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"arc","id":"e2","c":"p5","p1":"p3","p2":"p2"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}}],"constraints":[]}},
        {},{}"#,
        circle("F2", r#"{"kind":"std","id":"top"}"#, 3.5),
        sweep("F3", "add", "F2", "F1")
    ));
    ok(&planar);
    let path = sk3(
        "F1",
        &[("a", [0., 0., 0.]), ("b", [0., 14., 0.]), ("k", [15., 14., 0.]), ("m", [15., 29., 0.]), ("c", [30., 14., 0.]), ("d", [30., 0., 0.])],
        &[line("e1", "a", "b"), arc("e2", "k", "b", "m"), arc("e3", "k", "m", "c"), line("e4", "c", "d")],
    );
    let r = run(&format!("{path},{},{}", circle("F2", r#"{"kind":"std","id":"top"}"#, 3.5), sweep("F3", "add", "F2", "F1")));
    ok(&r);
    let want = PI * 3.5 * 3.5 * (28.0 + 15.0 * PI);
    assert!(near(planar.vol, want, 1e-9), "planar {} vs {want}", planar.vol);
    assert!(near(r.vol, want, 1e-9), "sketch3d {} vs {want}", r.vol);
    assert!((r.vol - 2891.1061).abs() < 1e-4, "{}", r.vol);
    let names: Vec<&str> = r.faces.iter().map(|f| f.0.as_str()).collect();
    for n in ["F3.C0", "F3.C1", "F3.S.e1~1", "F3.S.e1~2", "F3.S.e1~3", "F3.S.e1~4"] {
        assert!(names.contains(&n), "{n} missing in {names:?}");
    }
    assert_eq!(names.len(), 6, "{names:?}");
}

#[test]
fn line_arc_line_in_a_sketch_and_in_a_sketch3d_agree() {
    // up 20, a quarter bend of radius 8 to +X, along +X 15 (front plane); circle r 2 square to the start
    let planar = run(&format!(
        r#"{{"type":"sketch","id":"F1","plane":{FRONT},"points":[{{"id":"a","x":0,"y":0}},{{"id":"b","x":0,"y":20}},{{"id":"k","x":8,"y":20}},{{"id":"c","x":8,"y":28}},{{"id":"d","x":23,"y":28}}],
        "entities":[{{"type":"line","id":"l1","p1":"a","p2":"b"}},{{"type":"arc","id":"r1","c":"k","p1":"c","p2":"b"}},{{"type":"line","id":"l2","p1":"c","p2":"d"}}],"constraints":[]}},
        {},{}"#,
        circle("F2", r#"{"kind":"std","id":"top"}"#, 2.0),
        sweep("F3", "add", "F2", "F1")
    ));
    let path = sk3(
        "F1",
        &[("a", [0., 0., 0.]), ("b", [0., 20., 0.]), ("k", [8., 20., 0.]), ("c", [8., 28., 0.]), ("d", [23., 28., 0.])],
        &[line("l1", "a", "b"), arc("r1", "k", "b", "c"), line("l2", "c", "d")],
    );
    let r = run(&format!("{path},{},{}", circle("F2", r#"{"kind":"std","id":"top"}"#, 2.0), sweep("F3", "add", "F2", "F1")));
    ok(&planar);
    ok(&r);
    let want = PI * 4.0 * (35.0 + 4.0 * PI);
    assert!(near(planar.vol, want, 1e-9) && near(r.vol, want, 1e-9), "{} {} vs {want}", planar.vol, r.vol);
    let mut a: Vec<_> = planar.faces.clone();
    let mut b: Vec<_> = r.faces.clone();
    a.sort();
    b.sort();
    assert_eq!(a, b);
}

// ------------------------------------------------------------------ (b) a chain bent in space

#[test]
fn a_tube_bent_in_two_planes_has_volume_pi_r2_l() {
    let r = run(&format!("{},{},{}", bent_line("P"), circle("F2", FRONT, 3.0), sweep("F3", "add", "F2", "P")));
    ok(&r);
    let want = PI * 9.0 * BENT_L;
    assert!(near(r.vol, want, 1e-9), "{} vs {want} ({:e})", r.vol, (r.vol - want) / want);
    let names: Vec<&str> = r.faces.iter().map(|f| f.0.as_str()).collect();
    for n in ["F3.C0", "F3.C1", "F3.S.e1~1", "F3.S.e1~2", "F3.S.e1~3", "F3.S.e1~4", "F3.S.e1~5"] {
        assert!(names.contains(&n), "{n} missing in {names:?}");
    }
    assert_eq!(names.len(), 7, "{names:?}");
    // exact surfaces: cylinders on the lines, tori on the bends, planar caps
    let kind = |n: &str| r.faces.iter().find(|f| f.0 == n).unwrap().1;
    assert_eq!([kind("F3.S.e1~1"), kind("F3.S.e1~2"), kind("F3.S.e1~3"), kind("F3.S.e1~4"), kind("F3.S.e1~5")], ["cylinder", "torus", "cylinder", "torus", "cylinder"]);
    // the far end: the bend's end point (50, 30, 10) give or take the radius
    let (lo, hi) = r.bbox.unwrap();
    assert!(lo[2] < 10.0 && hi[0] > 50.0 && hi[1] > 30.0, "{lo:?} {hi:?}");
}

#[test]
fn the_same_tube_drawn_backwards_is_the_same_body() {
    // entities listed from the far end, each walked the other way; the profile sits at (0,0,0), so the sweep starts there
    let path = sk3(
        "P",
        &[("a", [0., 0., 0.]), ("b", [0., 0., 40.]), ("k1", [10., 0., 40.]), ("c", [10., 0., 50.]), ("d", [40., 0., 50.]), ("k2", [40., 6., 42.]), ("e", [50., 6., 42.]), ("f", [50., 30., 10.])],
        &[line("l3", "f", "e"), arc("r2", "k2", "e", "d"), line("l2", "d", "c"), arc("r1", "k1", "c", "b"), line("l1", "b", "a")],
    );
    let r = run(&format!("{path},{},{}", circle("F2", FRONT, 3.0), sweep("F3", "add", "F2", "P")));
    ok(&r);
    assert!(near(r.vol, PI * 9.0 * BENT_L, 1e-9), "{}", r.vol);
}

/// Rotation-minimizing frame transported along the bent line by double reflection (Wang et al. 2008) on fine samples:
/// an algorithm independent of the sweep's per-piece rigid motions.
fn rmf_end(u0: Vec3) -> Vec3 {
    let k1 = Vec3::new(10., 0., 40.);
    let k2 = Vec3::new(40., 6., 42.);
    let t2 = Vec3::new(0., 0.6, -0.8);
    let mut s: Vec<(Vec3, Vec3)> = vec![];
    let n = 4000;
    for i in 0..=n {
        let t = i as f64 / n as f64;
        s.push((Vec3::new(0., 0., 40. * t), Vec3::Z));
    }
    for i in 0..=n {
        let a = PI / 2.0 * i as f64 / n as f64;
        // from b = k1 - 10 X about the Y axis, towards c = k1 + 10 Z
        s.push((k1 + (Vec3::X * -a.cos() + Vec3::Z * a.sin()) * 10.0, Vec3::X * a.sin() + Vec3::Z * a.cos()));
    }
    for i in 0..=n {
        s.push((Vec3::new(10. + 30. * i as f64 / n as f64, 0., 50.), Vec3::X));
    }
    for i in 0..=n {
        let a = PI / 2.0 * i as f64 / n as f64;
        // from d = k2 - 10 t2, towards e = k2 + 10 X
        s.push((k2 + (t2 * -a.cos() + Vec3::X * a.sin()) * 10.0, t2 * a.sin() + Vec3::X * a.cos()));
    }
    let mut r = u0;
    for w in s.windows(2) {
        let ((x0, t0), (x1, t1)) = (w[0], w[1]);
        let v1 = x1 - x0;
        let c1 = v1.dot(v1);
        if c1 < 1e-24 {
            continue;
        }
        let rl = r - v1 * (2.0 / c1 * v1.dot(r));
        let tl = t0 - v1 * (2.0 / c1 * v1.dot(t0));
        let v2 = t1 - tl;
        let c2 = v2.dot(v2);
        r = if c2 < 1e-30 { rl } else { rl - v2 * (2.0 / c2 * v2.dot(rl)) };
    }
    r
}

#[test]
fn a_square_section_keeps_its_orientation_along_the_bends() {
    // square 2 x 2 centred on the path, edge e1 at y = -1 (its side face's normal is -Y at the start)
    let sq = format!(
        r#"{{"type":"sketch","id":"F2","plane":{FRONT},"points":[{{"id":"p1","x":-1,"y":-1}},{{"id":"p2","x":1,"y":-1}},{{"id":"p3","x":1,"y":1}},{{"id":"p4","x":-1,"y":1}}],
        "entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#
    );
    let (res, body) = full(&format!("{},{sq},{}", bent_line("P"), sweep("F3", "add", "F2", "P")));
    assert!(res.errors.is_empty(), "{:?}", res.errors);
    let b = body.unwrap();
    assert!(ck_check::validate(&b, 1e-3).is_empty());
    let v = ck_topo::mass::mass_props(&b).volume;
    assert!(near(v, 4.0 * BENT_L, 1e-9), "{v} vs {}", 4.0 * BENT_L);
    // the side face of e1 on the last piece: its normal is -Y carried by the rotation-minimizing frame
    let f = b.find_face("F3.S.e1~5").expect("F3.S.e1~5");
    let ck_geom::surface::Surface::Plane { frame } = &b.face(f).surface else { panic!("not a plane") };
    let want = rmf_end(-Vec3::Y);
    // closed form: -Y is untouched by the first bend (about Y), the second turns it about (0, 0.8, 0.6) by 90 deg
    assert!(want.dist(Vec3::new(0.6, -0.64, -0.48)) < 1e-5, "{want:?}");
    assert!(frame.z.dot(want).abs() > 1.0 - 1e-9, "face normal {:?} vs rmf {want:?}", frame.z);
}

#[test]
fn a_pipe_with_a_wall_along_the_bent_line() {
    let r = run(&format!(r#"{},{{"type":"pipe","id":"F2","op":"newBody","path":{{"kind":"sketch","id":"P"}},"radius":3,"wall":0.5}}"#, bent_line("P")));
    ok(&r);
    let want = PI * (9.0 - 6.25) * BENT_L;
    assert!(near(r.vol, want, 1e-9), "{} vs {want}", r.vol);
}

#[test]
fn a_polyline_in_space_is_mitred_at_its_corners() {
    // three lines, both corners turn 90 deg, the second out of the first corner's plane
    let path = sk3("P", &[("a", [0., 0., 0.]), ("b", [0., 0., 20.]), ("c", [20., 0., 20.]), ("d", [20., 20., 30.])], &[line("l1", "a", "b"), line("l2", "b", "c"), line("l3", "c", "d")]);
    let r = run(&format!("{path},{},{}", circle("F2", FRONT, 2.0), sweep("F3", "add", "F2", "P")));
    ok(&r);
    // a mitre leaves the centre-line volume: the inner and outer wedges of a round section cancel
    let want = PI * 4.0 * (40.0 + 500f64.sqrt());
    assert!(near(r.vol, want, 1e-9), "{} vs {want}", r.vol);
}

// ------------------------------------------------------------------ the normal plane on a sketch3d chain

#[test]
fn normal_planes_at_both_ends_of_the_bent_line() {
    let (r, _) = full(&format!(
        r#"{},{{"type":"plane","id":"N0","mode":"normal","path":"P"}},{{"type":"plane","id":"N1","mode":"normal","path":"P","atEnd":true}}"#,
        bent_line("P")
    ));
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    let pl = |id: &str| r.planes.iter().find(|p| p.0 == id).unwrap().1;
    let (n0, n1) = (pl("N0"), pl("N1"));
    assert!(n0.o.dist(Vec3::ZERO) < 1e-12 && n0.z.dist(Vec3::Z) < 1e-12, "{n0:?}");
    assert!(n1.o.dist(Vec3::new(50., 30., 10.)) < 1e-12 && n1.z.dist(Vec3::new(0., 0.6, -0.8)) < 1e-12, "{n1:?}");
}

#[test]
fn a_profile_on_the_normal_plane_sweeps_the_chain() {
    let r = run(&format!(
        r#"{},{{"type":"plane","id":"N0","mode":"normal","path":"P"}},{},{}"#,
        bent_line("P"),
        circle("F2", r#"{"kind":"feature","id":"N0"}"#, 3.0),
        sweep("F3", "add", "F2", "P")
    ));
    ok(&r);
    assert!(near(r.vol, PI * 9.0 * BENT_L, 1e-9), "{}", r.vol);
}

// ------------------------------------------------------------------ (c) cut and join

#[test]
fn the_bent_tube_cuts_through_a_block() {
    // the block (x, y in -10..10, z 10..30) holds 20 of the first straight run only
    let r = run(&format!(
        r#"{{"type":"box","id":"B","op":"add","center":[0,0,20],"size":[20,20,20]}},{},{},{}"#,
        bent_line("P"),
        circle("F2", FRONT, 3.0),
        sweep("F3", "cut", "F2", "P")
    ));
    ok(&r);
    let want = 8000.0 - PI * 9.0 * 20.0;
    assert!(near(r.vol, want, 1e-9), "{} vs {want}", r.vol);
}

#[test]
fn a_coupler_on_the_end_plane_joins_the_tube() {
    // a second, wider tube (r 5, 10 long) on the normal plane at the end of the first, carrying on along its end direction
    let r = run(&format!(
        r#"{},{},{},{{"type":"plane","id":"N1","mode":"normal","path":"P","atEnd":true}},{},{},{}"#,
        bent_line("P"),
        circle("F2", FRONT, 3.0),
        sweep("F3", "add", "F2", "P"),
        sk3("Q", &[("a", [50., 30., 10.]), ("b", [50., 36., 2.])], &[line("q1", "a", "b")]),
        circle("F5", r#"{"kind":"feature","id":"N1"}"#, 5.0),
        sweep("F6", "add", "F5", "Q")
    ));
    ok(&r);
    let want = PI * 9.0 * BENT_L + PI * 25.0 * 10.0;
    assert!(near(r.vol, want, 1e-9), "{} vs {want}", r.vol);
}

// ------------------------------------------------------------------ (d) refusals

#[test]
fn a_joint_that_is_not_tangent_is_refused() {
    // a line leaning 7 deg off +Z into a bend that starts along +Z
    let path = sk3(
        "P",
        &[("a", [-5., 0., 0.]), ("b", [0., 0., 40.]), ("k1", [10., 0., 40.]), ("c", [10., 0., 50.]), ("d", [30., 0., 50.])],
        &[line("l1", "a", "b"), arc("r1", "k1", "b", "c"), line("l2", "c", "d")],
    );
    let r = run(&format!(
        r#"{path},{{"type":"plane","id":"N0","mode":"normal","path":"P"}},{},{}"#,
        circle("F2", r#"{"kind":"feature","id":"N0"}"#, 2.0),
        sweep("F3", "add", "F2", "P")
    ));
    assert_eq!(r.codes, ["notImplemented"], "{:?}", r.errors);
    assert!(r.errors[0].contains("corner") && r.errors[0].contains("tangent"), "{:?}", r.errors);
}

#[test]
fn a_chain_that_runs_into_itself_is_refused() {
    // up, over to +X, then down and back round (two bends out of the first plane) to cross 5.6 from the first run
    let path = sk3(
        "P",
        &[
            ("a", [0., 0., 0.]),
            ("b", [0., 0., 40.]),
            ("k1", [10., 0., 40.]),
            ("c", [10., 0., 50.]),
            ("k2", [10., 2.8, 40.4]),
            ("d", [20., 2.8, 40.4]),
            ("e", [10., 5.6, 30.8]),
            ("f", [-10., 5.6, 30.8]),
        ],
        &[line("l1", "a", "b"), arc("r1", "k1", "b", "c"), arc("r2", "k2", "c", "d"), arc("r3", "k2", "d", "e"), line("l2", "e", "f")],
    );
    let r = run(&format!("{path},{},{}", circle("F2", FRONT, 3.0), sweep("F3", "add", "F2", "P")));
    assert_eq!(r.codes, ["sweepPathInvalid"], "{:?}", r.errors);
    assert!(r.errors[0].contains("run into itself") && r.errors[0].contains("piece 0"), "{:?}", r.errors);
    // a thinner tube clears it
    let r = run(&format!("{path},{},{}", circle("F2", FRONT, 2.0), sweep("F3", "add", "F2", "P")));
    ok(&r);
    let l = 40.0 + 3.0 * 5.0 * PI + 20.0;
    assert!(near(r.vol, PI * 4.0 * l, 1e-9), "{} vs {}", r.vol, PI * 4.0 * l);
}

#[test]
fn a_profile_not_square_to_the_chain_is_refused() {
    let r = run(&format!("{},{},{}", bent_line("P"), circle("F2", r#"{"kind":"std","id":"top"}"#, 3.0), sweep("F3", "add", "F2", "P")));
    assert_eq!(r.codes, ["sweepProfileNotNormal"], "{:?}", r.errors);
}

#[test]
fn a_path_that_is_not_one_open_chain_is_refused() {
    let prof = circle("F2", FRONT, 1.0);
    let go = |path: String| run(&format!("{path},{prof},{}", sweep("F3", "add", "F2", "P")));
    // a branch: two lines leave the top of the first
    let r = go(sk3("P", &[("a", [0., 0., 0.]), ("b", [0., 0., 10.]), ("c", [10., 0., 10.]), ("d", [0., 10., 10.])], &[line("l1", "a", "b"), line("l2", "b", "c"), line("l3", "b", "d")]));
    assert_eq!(r.codes, ["sweepPathInvalid"], "{:?}", r.errors);
    assert!(r.errors[0].contains("branches"), "{:?}", r.errors);
    // two pieces that do not meet
    let r = go(sk3("P", &[("a", [0., 0., 0.]), ("b", [0., 0., 10.]), ("c", [0., 0., 12.]), ("d", [0., 0., 20.])], &[line("l1", "a", "b"), line("l2", "c", "d")]));
    assert_eq!(r.codes, ["sweepPathInvalid"], "{:?}", r.errors);
    assert!(r.errors[0].contains("do not connect"), "{:?}", r.errors);
    // a closed loop
    let r = go(sk3("P", &[("a", [0., 0., 0.]), ("b", [0., 0., 10.]), ("c", [10., 0., 10.])], &[line("l1", "a", "b"), line("l2", "b", "c"), line("l3", "c", "a")]));
    assert_eq!(r.codes, ["sweepPathInvalid"], "{:?}", r.errors);
    assert!(r.errors[0].contains("closed loop"), "{:?}", r.errors);
    // a half circle has no plane of its own
    let r = go(sk3("P", &[("a", [0., 0., 0.]), ("k", [5., 0., 0.]), ("b", [10., 0., 0.])], &[arc("r1", "k", "a", "b")]));
    assert_eq!(r.codes, ["sweepPathInvalid"], "{:?}", r.errors);
    assert!(r.errors[0].contains("half circle"), "{:?}", r.errors);
}
