//! Kernel-side checks for the Python builder verbs, written in the wire (JSON feature list) form the kit sends.
//!  1. an exact torus from a revolved off-axis circle (and the spindle R < r and horn R == r cases)
//!  2. a dof-0 ellipse in a sketch (what pins centre, both radii and rotation) and an extruded ellipse plate
//!  3. lofts between mixed section types (rect, circle, ellipse) on offset planes
//!  4. spline tangents: a g1 cvspline edge between a line and a line in a closed outline, and a 3D spline sweep path
//! Run with `PRINT=1 -- --nocapture` to see the numbers.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use std::f64::consts::PI;

struct Exec(Brep);
impl FeatureExec for Exec {
    fn face_count(&self) -> Option<usize> {
        self.0.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.0.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.0.exec(s, f)
    }
}

struct Res {
    codes: Vec<String>,
    errors: Vec<String>,
    vol: f64,
    area: f64,
    kinds: Vec<&'static str>,
    lumps: usize,
    valid: Vec<String>,
    status: Vec<(String, usize, bool, bool)>, // sketch id, dof, fully defined, solved
    sketches: Vec<(String, ck_model::Sketch)>,
}

fn run(feats: &str) -> Res {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{feats}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let opts = RegenOpts::from_json(Some(&ck_json::parse(r#"{"sketchStatus":true,"solveSketches":true}"#).unwrap()));
    let r = regen::regen(&part, &opts, &mut ex);
    let errors: Vec<String> = r.errors.iter().map(|e| format!("{}:{} {:?}", e.feature, e.error.code, e.error.params)).collect();
    let codes = r.errors.iter().map(|e| e.error.code.clone()).collect();
    let status = r
        .sketches
        .iter()
        .filter_map(|s| s.status.as_ref().map(|t| (s.id.clone(), t.dof, t.fully_defined, t.solved)))
        .collect();
    let sketches = r.sketches.iter().map(|s| (s.id.clone(), s.sketch.clone())).collect();
    let mut o = Res { codes, errors, vol: 0.0, area: 0.0, kinds: vec![], lumps: 0, valid: vec![], status, sketches };
    if let Some(b) = ex.0.body.as_ref() {
        let m = ck_topo::mass::mass_props(b);
        o.vol = m.volume;
        o.area = m.area;
        o.kinds = b.face_ids().map(|f| b.face(f).surface.kind()).collect();
        o.lumps = b.lump_ids().count();
        o.valid = ck_check::validate(b, 1e-6).iter().map(|i| format!("{} {}", i.code, i.detail)).collect();
    }
    if std::env::var("PRINT").is_ok() {
        eprintln!("vol {} area {} faces {:?} lumps {} valid {:?} errors {:?} status {:?}", o.vol, o.area, o.kinds, o.lumps, o.valid, o.errors, o.status);
    }
    o
}

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs().max(1e-12)
}

// ------------------------------------------------------------------------------------------------------------
// 1. torus from a circle revolve

/// Circle centre (R, 0) radius r on the front plane (x right, y up), centre fixed, the radius given by `dim`
/// ("radius" or "diameter"); the revolve axis is a construction line on the sketch's Y axis.
fn torus_wire(big_r: f64, r: f64, dim: &str) -> String {
    let value = if dim == "diameter" { 2.0 * r } else { r };
    format!(
        r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"front"}},
  "points":[{{"id":"o","x":0,"y":0,"fixed":true}},{{"id":"a","x":0,"y":10,"fixed":true}},{{"id":"c","x":{big_r},"y":0,"fixed":true}}],
  "entities":[{{"type":"line","id":"ax","p1":"o","p2":"a","construction":true}},{{"type":"circle","id":"e1","c":"c","r":{r}}}],
  "constraints":[{{"type":"{dim}","id":"k1","refs":["e1"],"value":{value}}}]}},
 {{"type":"revolve","id":"F2","op":"add","sketch":"S1","axis":"ax","angle":360}}"#
    )
}

#[test]
fn torus_from_a_circle_revolve_is_exact() {
    for dim in ["radius", "diameter"] {
        for (big_r, r) in [(20.0, 4.0), (7.5, 2.25), (100.0, 30.0)] {
            let o = run(&torus_wire(big_r, r, dim));
            assert!(o.errors.is_empty(), "{dim} {big_r} {r}: {:?}", o.errors);
            assert!(o.valid.is_empty(), "{:?}", o.valid);
            assert_eq!(o.lumps, 1);
            assert_eq!(o.kinds, ["torus"], "{dim} {big_r} {r}");
            let (v, a) = (2.0 * PI * PI * big_r * r * r, 4.0 * PI * PI * big_r * r);
            assert!(rel(o.vol, v) < 1e-6, "{dim} {big_r} {r}: volume {} vs {v}", o.vol);
            assert!(rel(o.area, a) < 1e-6, "{dim} {big_r} {r}: area {} vs {a}", o.area);
            let s = &o.status[0];
            assert!(s.2 && s.1 == 0, "{s:?}");
        }
    }
}

#[test]
fn a_circle_that_touches_or_crosses_the_axis_is_reported() {
    // R == r: the circle touches the axis (a horn torus); R < r: it crosses it (a spindle, self-intersecting).
    let o = run(&torus_wire(4.0, 4.0, "radius"));
    assert!(o.errors.is_empty() && o.valid.is_empty(), "{:?} {:?}", o.errors, o.valid);
    assert_eq!(o.kinds, ["torus"]);
    assert!(rel(o.vol, 2.0 * PI * PI * 4.0 * 16.0) < 1e-6, "horn torus volume {}", o.vol);
    for (big_r, r) in [(3.0, 4.0), (2.0, 5.0)] {
        let o = run(&torus_wire(big_r, r, "radius"));
        assert_eq!(o.codes, ["profileCrossesAxis"], "R={big_r} r={r}: {:?}", o.errors);
    }
}

// ------------------------------------------------------------------------------------------------------------
// 2. a dof-0 ellipse

/// `ellipse(width, height)` (full diameters), axis-aligned, centre on the origin. The entity is
/// `{"type":"ellipse","c":centre,"p":end of the first axis,"r":the other semi-axis}`: `p` is a sketch point, so the
/// first semi-axis is the distance c-p and its direction is the rotation; `r` is the second semi-axis.
fn ellipse_wire(w: f64, h: f64, depth: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"top"}},
  "points":[{{"id":"c","x":0,"y":0,"fixed":true}},{{"id":"p","x":{hw},"y":0}}],
  "entities":[{{"type":"ellipse","id":"e1","c":"c","p":"p","r":{hh}}}],
  "constraints":[{{"type":"horizontal","id":"k1","refs":["c","p"]}},{{"type":"distance","id":"k2","refs":["c","p"],"value":{hw}}},
                 {{"type":"radius","id":"k3","refs":["e1"],"value":{hh}}}]}},
 {{"type":"extrude","id":"F2","op":"add","sketch":"S1","end":"blind","depth":{depth}}}"#,
        hw = w / 2.0,
        hh = h / 2.0
    )
}

#[test]
fn an_ellipse_plate_is_fully_defined() {
    for (w, h) in [(40.0, 20.0), (20.0, 40.0), (30.0, 30.0)] {
        let o = run(&ellipse_wire(w, h, 10.0));
        assert!(o.errors.is_empty() && o.valid.is_empty(), "{:?} {:?}", o.errors, o.valid);
        let s = &o.status[0];
        assert!(s.1 == 0 && s.2 && s.3, "{w}x{h}: {s:?}");
        let v = PI * (w / 2.0) * (h / 2.0) * 10.0;
        assert!(rel(o.vol, v) < 1e-6, "{w}x{h}: volume {} vs {v}", o.vol);
    }
}

#[test]
fn what_each_constraint_leaves_free() {
    // centre pinned by `fixed`; drop one pin at a time and read the dof
    let wire = |cons: &str, fixed: bool| {
        format!(
            r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"top"}},
  "points":[{{"id":"c","x":0,"y":0,"fixed":{fixed}}},{{"id":"p","x":20,"y":0}}],
  "entities":[{{"type":"ellipse","id":"e1","c":"c","p":"p","r":10}}],"constraints":[{cons}]}}"#
        )
    };
    let h = r#"{"type":"horizontal","id":"k1","refs":["c","p"]}"#;
    let d = r#"{"type":"distance","id":"k2","refs":["c","p"],"value":20}"#;
    let r = r#"{"type":"radius","id":"k3","refs":["e1"],"value":10}"#;
    let dof = |cons: &str, fixed: bool| run(&wire(cons, fixed)).status[0].1;
    assert_eq!(dof("", true), 3); // p (2) + r (1)
    assert_eq!(dof("", false), 5);
    assert_eq!(dof(&format!("{h},{d},{r}"), true), 0);
    assert_eq!(dof(&format!("{d},{r}"), true), 1); // rotation free
    assert_eq!(dof(&format!("{h},{r}"), true), 1); // first semi-axis free
    assert_eq!(dof(&format!("{h},{d}"), true), 1); // second semi-axis free
    assert_eq!(dof(&format!("{h},{d},{r}"), false), 2); // centre free
    // a rotated ellipse: angle between the construction line c-p and a fixed horizontal line
    let rot = r#"{"type":"sketch","id":"S1","plane":{"kind":"std","id":"top"},
  "points":[{"id":"c","x":0,"y":0,"fixed":true},{"id":"p","x":17,"y":10},{"id":"q","x":30,"y":0,"fixed":true}],
  "entities":[{"type":"ellipse","id":"e1","c":"c","p":"p","r":10},{"type":"line","id":"ax","p1":"c","p2":"q","construction":true},
              {"type":"line","id":"mj","p1":"c","p2":"p","construction":true}],
  "constraints":[{"type":"distance","id":"k2","refs":["c","p"],"value":20},{"type":"radius","id":"k3","refs":["e1"],"value":10},
                 {"type":"angle","id":"k4","refs":["ax","mj"],"value":30,"s1":1,"s2":1}]}"#;
    let o = run(rot);
    assert_eq!(o.status[0].1, 0, "{:?}", o.status);
    let sk = &o.sketches[0].1;
    let p = sk.point_xy("p").unwrap();
    eprintln!("rotated ellipse p = {p:?}");
    assert!((p[0].hypot(p[1]) - 20.0).abs() < 1e-6 && (p[1].atan2(p[0]).to_degrees() - 30.0).abs() < 1e-5, "{p:?}");
}

// ------------------------------------------------------------------------------------------------------------
// 3. mixed-type lofts

fn plane(i: usize, z: f64) -> String {
    format!(r#"{{"type":"plane","id":"P{i}","mode":"offset","base":{{"kind":"std","id":"front"}},"offset":{z}}}"#)
}
fn sec(i: usize, kind: &str, a: f64, b: f64) -> String {
    let pl = format!(r#""plane":{{"kind":"feature","id":"P{i}"}}"#);
    match kind {
        "rect" => format!(
            r#"{{"type":"sketch","id":"S{i}",{pl},"points":[{{"id":"a","x":{a},"y":{b}}},{{"id":"b","x":-{a},"y":{b}}},{{"id":"c","x":-{a},"y":-{b}}},{{"id":"d","x":{a},"y":-{b}}}],
  "entities":[{{"type":"line","id":"l1","p1":"a","p2":"b"}},{{"type":"line","id":"l2","p1":"b","p2":"c"}},{{"type":"line","id":"l3","p1":"c","p2":"d"}},{{"type":"line","id":"l4","p1":"d","p2":"a"}}],"constraints":[]}}"#
        ),
        "circle" => format!(
            r#"{{"type":"sketch","id":"S{i}",{pl},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{a}}}],"constraints":[]}}"#
        ),
        _ => format!(
            r#"{{"type":"sketch","id":"S{i}",{pl},"points":[{{"id":"c","x":0,"y":0}},{{"id":"p","x":{a},"y":0}}],"entities":[{{"type":"ellipse","id":"e1","c":"c","p":"p","r":{b}}}],"constraints":[]}}"#
        ),
    }
}
fn area(kind: &str, a: f64, b: f64) -> f64 {
    match kind {
        "rect" => 4.0 * a * b,
        "circle" => PI * a * a,
        _ => PI * a * b,
    }
}
/// A loft through `secs` (kind, a, b) at the heights `zs`; a rect is half sizes a x b, a circle radius a, an
/// ellipse semi-axes a (x) and b (y).
fn loft(secs: &[(&str, f64, f64)], zs: &[f64]) -> (Res, f64) {
    let mut f = vec![];
    for (i, z) in zs.iter().enumerate() {
        f.push(plane(i, *z));
    }
    for (i, (k, a, b)) in secs.iter().enumerate() {
        f.push(sec(i, k, *a, *b));
    }
    let ids: Vec<String> = (0..secs.len()).map(|i| format!(r#""S{i}""#)).collect();
    f.push(format!(r#"{{"type":"loft","id":"L","op":"add","sketches":[{}]}}"#, ids.join(",")));
    let o = run(&f.join(","));
    // trapezoid estimate of the volume from the section areas, finely interpolated (areas linear between sections)
    let est: f64 = (0..secs.len() - 1)
        .map(|i| (area(secs[i].0, secs[i].1, secs[i].2) + area(secs[i + 1].0, secs[i + 1].1, secs[i + 1].2)) / 2.0 * (zs[i + 1] - zs[i]))
        .sum();
    (o, est)
}

#[test]
fn mixed_section_lofts() {
    let cases: Vec<(&str, Vec<(&str, f64, f64)>, Vec<f64>)> = vec![
        ("rect-circle", vec![("rect", 10.0, 10.0), ("circle", 10.0, 0.0)], vec![0.0, 30.0]),
        ("circle-ellipse", vec![("circle", 10.0, 0.0), ("ellipse", 15.0, 8.0)], vec![0.0, 30.0]),
        ("rect-circle-ellipse", vec![("rect", 10.0, 10.0), ("circle", 10.0, 0.0), ("ellipse", 15.0, 8.0)], vec![0.0, 20.0, 40.0]),
        ("rect-ellipse", vec![("rect", 12.0, 8.0), ("ellipse", 15.0, 8.0)], vec![0.0, 30.0]),
    ];
    for (name, secs, zs) in cases {
        let (o, est) = loft(&secs, &zs);
        eprintln!("{name}: vol {} est {est} ({:+.1}%) faces {:?} errors {:?} valid {:?}", o.vol, (o.vol / est - 1.0) * 100.0, o.kinds, o.errors, o.valid);
        assert!(o.errors.is_empty(), "{name}: {:?}", o.errors);
        assert!(o.valid.is_empty(), "{name}: {:?}", o.valid);
        assert_eq!(o.lumps, 1);
        assert!(rel(o.vol, est) < 0.12, "{name}: volume {} vs estimate {est}", o.vol);
    }
}

// ------------------------------------------------------------------------------------------------------------
// 4. spline tangents

/// A closed outline: line O-A along x, an open control-point spline A-B-C-D, line D-E up, E-F-O closing.
/// `g1` pins the spline's end tangent at A to the line O-A and at D to the line D-E.
fn spline_outline(with_g1: bool, kind: &str) -> String {
    let g1 = if with_g1 {
        r#",{"type":"g1","id":"k1","refs":["s1","e1"],"at":"a"},{"type":"g1","id":"k2","refs":["s1","e3"],"at":"d"}"#
    } else {
        ""
    };
    let spl = match kind {
        "cvspline" => r#"{"type":"cvspline","id":"s1","pts":["a","b","c","d"],"degree":3}"#,
        _ => r#"{"type":"spline","id":"s1","pts":["a","b","c","d"]}"#,
    };
    format!(
        r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"top"}},
  "points":[{{"id":"o","x":0,"y":0,"fixed":true}},{{"id":"a","x":30,"y":0}},{{"id":"b","x":40,"y":8}},{{"id":"c","x":52,"y":12}},{{"id":"d","x":60,"y":20}},{{"id":"e","x":60,"y":40}},{{"id":"f","x":0,"y":40}}],
  "entities":[{{"type":"line","id":"e1","p1":"o","p2":"a"}},{spl},{{"type":"line","id":"e3","p1":"d","p2":"e"}},{{"type":"line","id":"e4","p1":"e","p2":"f"}},{{"type":"line","id":"e5","p1":"f","p2":"o"}}],
  "constraints":[{{"type":"horizontal","id":"h1","refs":["e1"]}},{{"type":"vertical","id":"v1","refs":["e3"]}}{g1}]}},
 {{"type":"extrude","id":"F2","op":"add","sketch":"S1","end":"blind","depth":10}}"#
    )
}

#[test]
fn a_g1_cvspline_edge_between_two_lines_extrudes() {
    let o = run(&spline_outline(true, "cvspline"));
    assert!(o.errors.is_empty() && o.valid.is_empty(), "{:?} {:?}", o.errors, o.valid);
    assert_eq!(o.lumps, 1);
    let sk = &o.sketches[0].1;
    let g = |id: &str| sk.point_xy(id).unwrap();
    let (a, b, c, d) = (g("a"), g("b"), g("c"), g("d"));
    // tangent at A along the x line: B level with A; tangent at D along the vertical line: C above D's x
    assert!((b[1] - a[1]).abs() < 1e-6, "start tangent: a {a:?} b {b:?}");
    assert!((c[0] - d[0]).abs() < 1e-6, "end tangent: c {c:?} d {d:?}");
    // area of the outline from the cubic Bezier (4 control points, clamped) sampled finely
    let bez = |t: f64| {
        let u = 1.0 - t;
        let w = [u * u * u, 3.0 * u * u * t, 3.0 * u * t * t, t * t * t];
        [w[0] * a[0] + w[1] * b[0] + w[2] * c[0] + w[3] * d[0], w[0] * a[1] + w[1] * b[1] + w[2] * c[1] + w[3] * d[1]]
    };
    let mut poly = vec![[0.0, 0.0]];
    for i in 0..=4000 {
        poly.push(bez(i as f64 / 4000.0));
    }
    poly.extend([g("e"), g("f")]);
    let mut s = 0.0;
    for i in 0..poly.len() {
        let (p, q) = (poly[i], poly[(i + 1) % poly.len()]);
        s += p[0] * q[1] - q[0] * p[1];
    }
    let want = s.abs() / 2.0 * 10.0;
    eprintln!("g1 spline outline: vol {} want {want} faces {:?} status {:?}", o.vol, o.kinds, o.status);
    assert!(rel(o.vol, want) < 1e-4, "{} vs {want}", o.vol);
}

#[test]
fn an_interpolating_spline_edge_has_no_end_tangent_constraint() {
    // the closed outline with a `spline` (through points) extrudes, but g1 / tangent need a cvspline
    let o = run(&spline_outline(false, "spline"));
    assert!(o.errors.is_empty() && o.valid.is_empty(), "{:?} {:?}", o.errors, o.valid);
    let w = spline_outline(false, "spline").replace(
        r#""constraints":[{"type":"horizontal","id":"h1","refs":["e1"]},{"type":"vertical","id":"v1","refs":["e3"]}]"#,
        r#""constraints":[{"type":"horizontal","id":"h1","refs":["e1"]},{"type":"vertical","id":"v1","refs":["e3"]},{"type":"tangent","id":"k1","refs":["s1","e1"],"at":"a"}]"#,
    );
    let o = run(&w);
    // not supported: no error, the sketch just reports `solved: false` and stays as sent
    assert!(o.errors.is_empty() && !o.status[0].3, "{:?} {:?}", o.errors, o.status);
    let w = spline_outline(false, "spline").replace(
        r#""constraints":[{"type":"horizontal","id":"h1","refs":["e1"]},{"type":"vertical","id":"v1","refs":["e3"]}]"#,
        r#""constraints":[{"type":"horizontal","id":"h1","refs":["e1"]},{"type":"vertical","id":"v1","refs":["e3"]},{"type":"g1","id":"k1","refs":["s1","e1"],"at":"a"}]"#,
    );
    let o = run(&w);
    assert!(o.errors.is_empty() && !o.status[0].3, "{:?} {:?}", o.errors, o.status);
}

fn path3(extra_cons: &str, ents: &str, pts: &str) -> String {
    format!(
        r#"{{"type":"sketch","id":"S9","plane":{{"kind":"std","id":"right"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":1.5}}],"constraints":[]}},
 {{"type":"sketch3d","id":"P","points":[{pts}],"entities":[{ents}],"constraints":[{extra_cons}]}},
 {{"type":"sweep","id":"W1","op":"add","sketch":"S9","path":{{"kind":"sketch","id":"P"}}}}"#
    )
}

const PTS3: &str = r#"{"id":"a","x":0,"y":0,"z":0},{"id":"b","x":20,"y":10,"z":5},{"id":"c","x":40,"y":0,"z":15},{"id":"d","x":60,"y":-10,"z":10}"#;

fn polyline_len() -> f64 {
    [([0.0f64, 0.0, 0.0], [20.0, 10.0, 5.0]), ([20.0, 10.0, 5.0], [40.0, 0.0, 15.0]), ([40.0, 0.0, 15.0], [60.0, -10.0, 10.0])]
        .iter()
        .map(|(p, q)| ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)).sqrt())
        .sum()
}

#[test]
fn a_3d_spline_path_needs_a_profile_normal_to_its_start() {
    // no tangent given: the start direction is whatever the interpolation makes it, so a profile on the right plane
    // (normal +x) is not normal to it and the sweep is refused with a stable code
    let ents = r#"{"type":"spline","id":"e1","pts":["a","b","c","d"]}"#;
    let o = run(&path3("", ents, PTS3));
    assert_eq!(o.codes, ["sweepProfileNotNormal"], "{:?}", o.errors);
}

#[test]
fn a_3d_spline_path_with_a_start_tangent_sweeps_a_circle() {
    // the start tangent of a sketch3d spline is given by a `tangent` constraint between the spline and a construction
    // line at the spline's end point (the line points away from the curve: tangent = contact end - far end).
    let pts = format!(r#"{PTS3},{{"id":"t","x":-10,"y":0,"z":0}}"#);
    let ents = r#"{"type":"spline","id":"e1","pts":["a","b","c","d"]},{"type":"line","id":"e2","p1":"a","p2":"t","construction":true}"#;
    let cons = r#"{"type":"tangent","id":"k1","refs":["e1","e2"]}"#;
    let o = run(&path3(cons, ents, &pts));
    assert!(o.errors.is_empty() && o.valid.is_empty(), "{:?} {:?}", o.errors, o.valid);
    assert_eq!(o.lumps, 1);
    // volume of a tube of radius 1.5 along a curve at least as long as its control polygon (and not much longer)
    let poly = polyline_len();
    assert!(o.vol > PI * 2.25 * poly * 0.98 && o.vol < PI * 2.25 * poly * 1.10, "vol {} polyline {poly}", o.vol);
}
