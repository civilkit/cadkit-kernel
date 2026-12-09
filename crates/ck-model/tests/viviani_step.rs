//! The written STEP holds the kernel's solid: benchmark corpus cases whose bodies were right (mass_props) but whose STEP
//! files measured as another solid.
//!
//! - Viviani's solid (`tangent/viviani-*`, `scale/viviani-*`): a ball of radius R at the origin and a cylinder of
//!   radius R/2 on the line x = R/2, y = 0, tangent to the sphere from inside at (R, 0, 0).
//! - `geometry/lemon`, `geometry/spindle-torus`: a self-intersecting torus (tube radius 5 > middle radius 3), its inner
//!   (lemon) or outer (apple) part.
//!
//! Each body is written as STEP, read back, and its volume compared with mass_props.

use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;

/// `extra`: more fields of the cylinder's extrude (`"retryPerturb": true`: at radius 10 the cut and the union are
/// refused by the boolean unless it may nudge the cylinder; at radius 10000 they are built as they are).
fn viviani(r: f64, op: &str, extra: &str) -> String {
    let sketch = format!(
        r#"{{"type": "plane", "id": "F2", "mode": "frame", "origin": [{h}, 0, {z}], "xDir": [1, 0, 0], "yDir": [0, 1, 0]}},
        {{"type": "sketch", "id": "F3", "plane": {{"kind": "feature", "id": "F2"}}, "points": [{{"id": "c0", "x": 0, "y": 0}}], "entities": [{{"type": "circle", "id": "e1", "c": "c0", "r": {h}}}], "constraints": []}}"#,
        h = r / 2.0,
        z = -1.2 * r
    );
    let d = 2.4 * r;
    match op {
        "common" => format!(
            r#"{{"type": "sphere", "id": "F1", "op": "newBody", "center": [0, 0, 0], "radius": {r}, "body": "A"}}, {sketch},
            {{"type": "extrude", "id": "F4", "op": "newBody", "sketch": "F3", "end": "blind", "depth": {d}, "body": "B"}},
            {{"type": "combine", "id": "F5", "op": "intersect", "target": {{"body": "A"}}, "tools": [{{"body": "B"}}]}}"#
        ),
        "cut" => format!(
            r#"{{"type": "sphere", "id": "F1", "op": "add", "center": [0, 0, 0], "radius": {r}}}, {sketch},
            {{"type": "extrude", "id": "F4", "op": "cut", "sketch": "F3", "end": "blind", "depth": {d}, "flip": true{extra}}}"#
        ),
        "union" => format!(
            r#"{{"type": "sphere", "id": "F1", "op": "add", "center": [0, 0, 0], "radius": {r}}}, {sketch},
            {{"type": "extrude", "id": "F4", "op": "add", "sketch": "F3", "end": "blind", "depth": {d}{extra}}}"#
        ),
        _ => unreachable!(),
    }
}

/// The half-section (an arc of radius 5 about (cx, 0) from (0, -4) to (0, 4), closed by the axis) revolved about z.
fn self_intersecting_torus(cx: f64) -> String {
    format!(
        r#"{{"type": "plane", "id": "F1", "mode": "frame", "origin": [0, 0, 0], "xDir": [1, 0, 0], "yDir": [0, 0, 1]}},
        {{"type": "sketch", "id": "F2", "plane": {{"kind": "feature", "id": "F1"}}, "points": [{{"id": "c", "x": {cx}, "y": 0}}, {{"id": "s", "x": 0, "y": -4}}, {{"id": "n", "x": 0, "y": 4}}, {{"id": "a0", "x": 0, "y": 0}}, {{"id": "a1", "x": 0, "y": 1}}], "entities": [{{"type": "arc", "id": "e1", "c": "c", "p1": "s", "p2": "n"}}, {{"type": "line", "id": "e2", "p1": "n", "p2": "s"}}, {{"type": "line", "id": "ax", "p1": "a0", "p2": "a1", "construction": true}}], "constraints": []}},
        {{"type": "revolve", "id": "F3", "op": "add", "sketch": "F2", "axis": "ax", "angle": 360}}"#
    )
}

const RETRY: &str = r#", "retryPerturb": true"#;

fn build(name: &str, features: &str) -> ck_topo::body::Body {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut brep = Brep::new();
    let r = regen::regen(&part, &RegenOpts::default(), &mut brep);
    assert!(r.errors.is_empty(), "{name}: errors {:?}", r.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect::<Vec<_>>());
    brep.body.expect("a solid body")
}

fn dump(name: &str, body: &ck_topo::body::Body) {
    for f in body.face_ids() {
        let face = body.face(f);
        let kind = format!("{:?}", face.surface);
        eprintln!("{name}: face {} sense {} {}", f.idx(), face.sense, &kind[..kind.len().min(160)]);
        for &l in &face.loops {
            let lp = body.lp(l);
            for &c in &lp.coedges {
                let ce = body.coedge(c);
                let e = body.edge(ce.edge);
                let k = format!("{:?}", e.curve);
                eprintln!(
                    "    loop {} coedge e{} rev {} {:?} -> {:?} [{}..{}] {}",
                    l.idx(),
                    ce.edge.idx(),
                    ce.rev,
                    body.vertex(e.v0).p,
                    body.vertex(e.v1).p,
                    e.t0,
                    e.t1,
                    &k[..k.len().min(40)]
                );
            }
        }
    }
}

/// The STEP text's entities by number.
fn entities(step: &str) -> std::collections::HashMap<u64, String> {
    let data = &step[step.find("DATA;").expect("a DATA section")..];
    data.split(";\n")
        .filter_map(|l| {
            let l = l.trim();
            let (id, body) = l.strip_prefix('#')?.split_once('=')?;
            Some((id.trim().parse().ok()?, body.trim().to_owned()))
        })
        .collect()
}

fn refs(s: &str) -> Vec<u64> {
    s.split('#').skip(1).filter_map(|t| t.split(|c: char| !c.is_ascii_digit()).next()?.parse().ok()).collect()
}

fn point(ents: &std::collections::HashMap<u64, String>, id: u64) -> [f64; 3] {
    let p = &ents[&id];
    let inner = &p[p.rfind('(').unwrap() + 1..p.find(')').unwrap()];
    let v: Vec<f64> = inner.split(',').map(|x| x.trim().parse().unwrap()).collect();
    [v[0], v[1], v[2]]
}

/// Read without our STEP reader: every EDGE_CURVE on a B-spline runs from its first control point to its last, at its
/// own two vertices. An edge written on a whole closed carrier (the defect: the carrier of Viviani's curve, closed and
/// through its crossing twice) leaves a reader to find its stretch by projecting its vertices, which is ambiguous.
fn bspline_edges_end_at_their_vertices(name: &str, step: &str, scale: f64) {
    let ents = entities(step);
    let vertex = |id: u64| point(&ents, refs(&ents[&id])[0]);
    let mut n = 0;
    for body in ents.values().filter(|b| b.starts_with("EDGE_CURVE(")) {
        let r = refs(body);
        let (a, b, c) = (vertex(r[0]), vertex(r[1]), &ents[&r[2]]);
        if !c.contains("B_SPLINE_CURVE") {
            continue;
        }
        // (a B-spline curve entity names its control points and nothing else)
        let ctrl = refs(c);
        let (p0, p1) = (point(&ents, ctrl[0]), point(&ents, *ctrl.last().unwrap()));
        let d = |p: [f64; 3], q: [f64; 3]| ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)).sqrt();
        assert!(d(p0, a) <= 1e-6 * scale && d(p1, b) <= 1e-6 * scale, "{name}: a B-spline edge from {a:?} to {b:?} is written on a curve from {p0:?} to {p1:?}");
        n += 1;
    }
    eprintln!("{name}: {n} B-spline edges end at their vertices");
}

fn check(name: &str, features: &str) {
    let body = build(name, features);
    let v = ck_topo::mass::mass_props(&body).volume;
    if std::env::var_os("VIVIANI_DUMP").is_some() {
        dump(name, &body);
    }
    let step = ck_io::step::write::try_write_step(&body, name, &ck_io::step::write::StepOpts { unix_ms: 0.0 }).expect("STEP writes");
    if let Ok(dir) = std::env::var("VIVIANI_STEP_DIR") {
        std::fs::write(format!("{dir}/{name}.step"), &step).unwrap();
    }
    let scale = ck_topo::mass::mass_props(&body).volume.abs().cbrt();
    bspline_edges_end_at_their_vertices(name, &step, scale);
    let back = ck_io::step::read::read_step(&step).expect("STEP reads back");
    let vb = ck_topo::mass::mass_props(&back.body).volume;
    eprintln!("{name}: body faces {} volume {v}; read back faces {} volume {vb}", body.num_faces(), back.body.num_faces());
    assert!((vb - v).abs() <= 1e-6 * v.abs().max(1.0), "{name}: STEP volume {vb} vs body {v}");
}

#[test]
fn viviani_common_step_round_trips() {
    check("viviani_common", &viviani(10.0, "common", ""));
}

#[test]
#[ignore = "ck-io reader: a sphere face bounded only by hole loops (no seam) is read as the inside of its loops; harness/mass and OCCT measure the written STEP right (see internal notes notes)"]
fn viviani_cut_step_round_trips() {
    check("viviani_cut", &viviani(10.0, "cut", RETRY));
}

#[test]
#[ignore = "ck-io reader: a sphere face bounded only by hole loops (no seam) is read as the inside of its loops; harness/mass and OCCT measure the written STEP right (see internal notes notes)"]
fn viviani_union_step_round_trips() {
    check("viviani_union", &viviani(10.0, "union", RETRY));
}

#[test]
fn viviani_common_thousand_times_larger_step_round_trips() {
    check("viviani_common_x1000", &viviani(10000.0, "common", ""));
}

#[test]
#[ignore = "ck-io reader: a sphere face bounded only by hole loops (no seam) is read as the inside of its loops; harness/mass and OCCT measure the written STEP right (see internal notes notes)"]
fn viviani_cut_thousand_times_larger_step_round_trips() {
    check("viviani_cut_x1000", &viviani(10000.0, "cut", ""));
}

#[test]
#[ignore = "ck-io reader: a sphere face bounded only by hole loops (no seam) is read as the inside of its loops; harness/mass and OCCT measure the written STEP right (see internal notes notes)"]
fn viviani_union_thousand_times_larger_step_round_trips() {
    check("viviani_union_x1000", &viviani(10000.0, "union", ""));
}

#[test]
fn lemon_step_round_trips() {
    check("lemon", &self_intersecting_torus(-3.0));
}

#[test]
fn spindle_torus_step_round_trips() {
    check("spindle_torus", &self_intersecting_torus(3.0));
}
