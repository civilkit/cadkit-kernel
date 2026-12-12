//! `combine` with `op: "exclude"` (symmetric difference) and `op: "divide"` (every cell of the arrangement as its
//! own lump): closed-form volumes, lump counts, names, shared walls of neighbouring pieces, and the refusals
//! (see the module doc of `crates/ck-model/src/features/combine.rs`).

use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, RegenResult, Tracer};
use ck_model::Part;
use ck_topo::body::{Body, FaceId};
use std::f64::consts::PI;

#[derive(Default)]
struct Noop;
impl Tracer for Noop {
    fn begin(&mut self, _label: &str) -> usize {
        0
    }
    fn relabel(&mut self, _id: usize, _label: &str) {}
    fn end(&mut self, _id: usize) {}
}
struct Exec {
    brep: Brep,
    labels: Noop,
}
impl FeatureExec for Exec {
    fn tracer(&mut self) -> Option<&mut dyn Tracer> {
        Some(&mut self.labels)
    }
    fn face_count(&self) -> Option<usize> {
        self.brep.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.brep.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.brep.exec(s, f)
    }
}

struct Run {
    result: RegenResult,
    body: Option<Body>,
}

impl Run {
    fn errors(&self) -> Vec<String> {
        self.result.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect()
    }
    fn warnings(&self) -> Vec<String> {
        self.result.warnings.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect()
    }
    fn body(&self) -> &Body {
        self.body.as_ref().expect("a body")
    }
    fn volume(&self) -> f64 {
        self.body.as_ref().map_or(0.0, |b| ck_topo::mass::mass_props(b).volume)
    }
    fn lumps(&self) -> usize {
        self.body.as_ref().map_or(0, |b| b.num_lumps())
    }
    /// Volume of each lump, ascending.
    fn lump_volumes(&self) -> Vec<f64> {
        let mut v: Vec<f64> = ck_topo::mass::lump_moments(self.body()).iter().map(|m| m.volume).collect();
        v.sort_by(|a, b| a.partial_cmp(b).unwrap());
        v
    }
    fn names(&self) -> Vec<Option<String>> {
        let b = self.body();
        b.lump_ids().map(|l| b.lump(l).name.clone()).collect()
    }
    fn valid(&self) {
        let b = self.body();
        let issues = ck_check::validate(b, 1e-6);
        assert!(issues.is_empty(), "{issues:?}");
    }
}

fn run(features: &[String]) -> Run {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let result = regen::regen(&part, &RegenOpts::default(), &mut ex);
    Run { result, body: ex.brep.body.clone() }
}

/// A box body of its own named `name`, centre `c`, size `s`.
fn bx(id: u32, name: &str, c: [f64; 3], s: [f64; 3]) -> String {
    format!(r#"{{"type":"box","id":"F{id}","op":"newBody","body":"{name}","center":[{},{},{}],"size":[{},{},{}]}}"#, c[0], c[1], c[2], s[0], s[1], s[2])
}

/// A z-axis cylinder body named `name`: centre (x, y), radius r, from z0 up by h.
fn cyl(id: u32, name: &str, x: f64, y: f64, r: f64, z0: f64, h: f64) -> String {
    format!(
        r#"{{"type":"plane","id":"P{id}","mode":"frame","origin":[{x},{y},{z0}],"xDir":[1,0,0],"yDir":[0,1,0],"visible":false}},
           {{"type":"sketch","id":"S{id}","plane":{{"kind":"feature","id":"P{id}"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}],"constraints":[]}},
           {{"type":"extrude","id":"F{id}","op":"newBody","sketch":"S{id}","end":"blind","depth":{h},"body":"{name}"}}"#
    )
}

/// The unit box A = [0,10]^3 (1000).
fn a() -> String {
    bx(1, "A", [5.0, 5.0, 5.0], [10.0, 10.0, 10.0])
}

/// Box B = A moved by (dx, dy, 0).
fn b_at(dx: f64, dy: f64) -> String {
    bx(2, "B", [5.0 + dx, 5.0 + dy, 5.0], [10.0, 10.0, 10.0])
}

fn comb(op: &str, tools: &[&str], extra: &str) -> String {
    let ts: Vec<String> = tools.iter().map(|t| format!(r#"{{"body":"{t}"}}"#)).collect();
    format!(r#"{{"type":"combine","id":"C","op":"{op}","target":{{"body":"A"}},"tools":[{}]{extra}}}"#, ts.join(","))
}

/// `got` equals the closed form `want` to 1e-9 relative.
fn close(got: f64, want: f64, what: &str) {
    assert!((got - want).abs() <= 1e-9 * want.abs().max(1.0), "{what}: got {got}, want {want}");
}

fn closes(got: &[f64], want: &[f64], what: &str) {
    assert_eq!(got.len(), want.len(), "{what}: lumps {got:?} against {want:?}");
    for (g, w) in got.iter().zip(want) {
        close(*g, *w, what);
    }
}

fn face_points(b: &Body, f: FaceId) -> Vec<[f64; 3]> {
    let mut v: Vec<[f64; 3]> = vec![];
    for &l in &b.face(f).loops {
        for &c in &b.lp(l).coedges {
            let p = b.vertex(b.coedge_start(c)).p;
            v.push([p.x, p.y, p.z]);
        }
    }
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    v
}

/// Pairs of faces on different lumps that coincide (the wall two neighbouring pieces share): the same area to 1e-9
/// relative, and every vertex of the face with fewer is a vertex of the other to 1e-9 (a piece cut from a tool may keep
/// the tool's seam vertex on the shared rim, which its neighbour does not have: the stub of a cylinder through a box
/// has two vertices on the disc it shares with the core, the core one).
fn shared_walls(b: &Body) -> usize {
    let lumps: Vec<_> = b.lump_ids().collect();
    let faces: Vec<(usize, FaceId, Vec<[f64; 3]>, f64)> = lumps
        .iter()
        .enumerate()
        .flat_map(|(i, &l)| ck_topo::mass::lump_faces(b, l).into_iter().map(move |f| (i, f)))
        .map(|(i, f)| (i, f, face_points(b, f), ck_topo::mass::faces_moments(b, &[f], ck_core::linalg::Vec3::new(0.0, 0.0, 0.0)).area))
        .collect();
    if std::env::var("CK_WALLS_DBG").is_ok() {
        for f in &faces {
            eprintln!("lump {} face {} area {:.12} pts {:?}", f.0, b.face_id_str(f.1), f.3, f.2);
        }
    }
    let mut n = 0;
    for x in 0..faces.len() {
        for y in x + 1..faces.len() {
            let (p, q) = (&faces[x], &faces[y]);
            if p.0 == q.0 || (p.3 - q.3).abs() > 1e-9 * p.3.max(1.0) {
                continue;
            }
            let (few, many) = if p.2.len() <= q.2.len() { (&p.2, &q.2) } else { (&q.2, &p.2) };
            if few.iter().all(|u| many.iter().any(|v| (0..3).all(|k| (u[k] - v[k]).abs() <= 1e-9))) {
                n += 1;
            }
        }
    }
    n
}

#[test]
fn exclude_of_two_boxes_overlapping_in_the_middle_is_two_lumps() {
    let r = run(&[a(), b_at(5.0, 0.0), comb("exclude", &["B"], "")]);
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    r.valid();
    // vol(A xor B) = vol(A) + vol(B) - 2 vol(A and B) = 1000 + 1000 - 1000
    close(r.volume(), 1000.0, "volume");
    closes(&r.lump_volumes(), &[500.0, 500.0], "lumps");
    // one body: every lump takes the target's name
    assert_eq!(r.names(), vec![Some("A".to_string()); 2]);
    // faces keep the names of the faces they come from: the target's (F1) and the tool's (F2), split faces with `~k`
    let b = r.body();
    let names: Vec<String> = b.face_ids().map(|f| b.face_id_str(f)).collect();
    assert!(names.iter().any(|n| n.starts_with("F1.")) && names.iter().any(|n| n.starts_with("F2.")), "{names:?}");
    // the alias
    let x = run(&[a(), b_at(5.0, 0.0), comb("xor", &["B"], "")]);
    assert!(x.errors().is_empty(), "{:?}", x.errors());
    close(x.volume(), 1000.0, "xor");
}

#[test]
fn divide_of_two_boxes_is_three_lumps_with_shared_walls() {
    let r = run(&[a(), b_at(5.0, 0.0), comb("divide", &["B"], r#","body":"P""#)]);
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    r.valid();
    // the pieces add up to vol(A or B)
    close(r.volume(), 1500.0, "volume");
    closes(&r.lump_volumes(), &[500.0, 500.0, 500.0], "lumps");
    assert_eq!(r.names(), vec![Some("P".to_string()), Some("P.2".to_string()), Some("P.3".to_string())]);
    // outside | inside at x = 5, inside | tool at x = 10
    assert_eq!(shared_walls(r.body()), 2);
}

#[test]
fn divide_pieces_option_keeps_the_kinds_asked_for() {
    for (pieces, want) in [(r#"["inside"]"#, vec![500.0]), (r#"["outside","tool"]"#, vec![500.0, 500.0]), (r#"["outside","inside"]"#, vec![500.0, 500.0])] {
        let r = run(&[a(), b_at(5.0, 0.0), comb("divide", &["B"], &format!(r#","pieces":{pieces}"#))]);
        assert!(r.errors().is_empty(), "{pieces}: {:?}", r.errors());
        r.valid();
        closes(&r.lump_volumes(), &want, pieces);
    }
    // pieces is a divide option only; unknown kinds and an empty list are refused
    for extra in [r#","pieces":["middle"]"#, r#","pieces":[]"#] {
        let r = run(&[a(), b_at(5.0, 0.0), comb("divide", &["B"], extra)]);
        assert_eq!(r.errors(), vec!["C:invalidValue"], "{extra}");
    }
    let r = run(&[a(), b_at(5.0, 0.0), comb("cut", &["B"], r#","pieces":["inside"]"#)]);
    assert_eq!(r.errors(), vec!["C:invalidValue"]);
}

#[test]
fn cylinder_through_a_box() {
    // box [0,10]^3, cylinder r 2 on (5,5) from z -5 to 15: 40 pi inside the box, two stubs of 20 pi outside
    let feats = |op: &str| vec![a(), cyl(2, "B", 5.0, 5.0, 2.0, -5.0, 20.0), comb(op, &["B"], "")];
    let x = run(&feats("exclude"));
    assert!(x.errors().is_empty(), "{:?}", x.errors());
    x.valid();
    close(x.volume(), 1000.0, "exclude volume");
    closes(&x.lump_volumes(), &[20.0 * PI, 20.0 * PI, 1000.0 - 40.0 * PI], "exclude lumps");
    let d = run(&feats("divide"));
    assert!(d.errors().is_empty(), "{:?}", d.errors());
    d.valid();
    close(d.volume(), 1000.0 + 40.0 * PI, "divide volume");
    closes(&d.lump_volumes(), &[20.0 * PI, 20.0 * PI, 40.0 * PI, 1000.0 - 40.0 * PI], "divide lumps");
    // the core shares the bore wall with the holed box and a disc with each stub
    assert_eq!(shared_walls(d.body()), 3);
}

#[test]
fn a_tool_wholly_inside_the_target() {
    let inner = bx(2, "B", [5.0, 5.0, 5.0], [4.0, 4.0, 4.0]);
    // exclude: the target with a sealed void, one lump
    let x = run(&[a(), inner.clone(), comb("exclude", &["B"], "")]);
    assert!(x.errors().is_empty(), "{:?}", x.errors());
    x.valid();
    close(x.volume(), 936.0, "exclude");
    assert_eq!(x.lumps(), 1);
    // divide: the holed target and the core, whose walls coincide face for face
    let d = run(&[a(), inner, comb("divide", &["B"], "")]);
    assert!(d.errors().is_empty(), "{:?}", d.errors());
    d.valid();
    close(d.volume(), 1000.0, "divide");
    closes(&d.lump_volumes(), &[64.0, 936.0], "divide lumps");
    assert_eq!(shared_walls(d.body()), 6);
}

#[test]
fn disjoint_and_touching_bodies() {
    for (dx, what) in [(20.0, "disjoint"), (10.0, "touching on a face"), (10.0 + 1e-12, "touching")] {
        // exclude: target and tool unchanged, two lumps, with a warning
        let x = run(&[a(), b_at(dx, 0.0), comb("exclude", &["B"], "")]);
        assert!(x.errors().is_empty(), "{what}: {:?}", x.errors());
        assert_eq!(x.warnings(), vec!["C:combineNoOverlap"], "{what}");
        x.valid();
        closes(&x.lump_volumes(), &[1000.0, 1000.0], what);
        // divide: refused (nothing to divide), the body as it was
        let d = run(&[a(), b_at(dx, 0.0), comb("divide", &["B"], "")]);
        assert_eq!(d.errors(), vec!["C:cutNoEffect"], "{what}");
        closes(&d.lump_volumes(), &[1000.0, 1000.0], what);
        assert_eq!(d.names().len(), 2);
    }
}

#[test]
fn a_tool_equal_to_the_target() {
    let x = run(&[a(), b_at(0.0, 0.0), comb("exclude", &["B"], "")]);
    assert_eq!(x.errors(), vec!["C:combineEmpty"]);
    close(x.volume(), 2000.0, "left as it was");
    // divide: the one cell (inside both) is the result; or a refusal, never a wrong body
    let d = run(&[a(), b_at(0.0, 0.0), comb("divide", &["B"], "")]);
    if d.errors().is_empty() {
        d.valid();
        closes(&d.lump_volumes(), &[1000.0], "divide of equal bodies");
    } else {
        close(d.volume(), 2000.0, "left as it was");
    }
}

#[test]
fn keep_tools_is_refused() {
    for op in ["exclude", "divide"] {
        let r = run(&[a(), b_at(5.0, 0.0), comb(op, &["B"], r#","keepTools":true"#)]);
        assert_eq!(r.errors(), vec!["C:invalidValue"], "{op}");
        close(r.volume(), 2000.0, op);
    }
}

#[test]
fn names_conflict() {
    // a third body named P.2: the divide's second piece cannot take that name
    let other = bx(3, "P.2", [50.0, 5.0, 5.0], [10.0, 10.0, 10.0]);
    let r = run(&[a(), b_at(5.0, 0.0), other.clone(), comb("divide", &["B"], r#","body":"P""#)]);
    assert_eq!(r.errors(), vec!["C:bodyNameConflict"]);
    close(r.volume(), 3000.0, "left as it was");
    // a result name another body has
    let r = run(&[a(), b_at(5.0, 0.0), other, comb("exclude", &["B"], r#","body":"P.2""#)]);
    assert_eq!(r.errors(), vec!["C:bodyNameConflict"]);
    // the unknown-op error lists the new ops
    let r = run(&[a(), b_at(5.0, 0.0), comb("explode", &["B"], "")]);
    assert_eq!(r.errors(), vec!["C:invalidValue"]);
    let detail = format!("{:?}", r.result.errors[0].error);
    assert!(detail.contains("exclude") && detail.contains("divide"), "{detail}");
}

#[test]
fn two_tools() {
    // A = [0,10]^2, B1 = [5,15] x [0,10], B2 = [0,10] x [5,15], all z in [0,10]
    // cells: A only, A B1, A B2, A B1 B2 (250 each), B1 only, B2 only (500 each)
    let feats = |op: &str| vec![a(), b_at(5.0, 0.0), bx(3, "C2", [5.0, 10.0, 5.0], [10.0, 10.0, 10.0]), format!(r#"{{"type":"combine","id":"C","op":"{op}","target":{{"body":"A"}},"tools":[{{"body":"B"}},{{"body":"C2"}}]}}"#)];
    let d = run(&feats("divide"));
    assert!(d.errors().is_empty(), "{:?}", d.errors());
    d.valid();
    close(d.volume(), 2000.0, "divide: vol of the union");
    closes(&d.lump_volumes(), &[250.0, 250.0, 250.0, 250.0, 500.0, 500.0], "divide cells");
    // exclude: the cells in an odd number of bodies: A only, A B1 B2, B1 only, B2 only
    let x = run(&feats("exclude"));
    assert!(x.errors().is_empty(), "{:?}", x.errors());
    x.valid();
    close(x.volume(), 1500.0, "exclude");
    closes(&x.lump_volumes(), &[250.0, 250.0, 500.0, 500.0], "exclude cells");
}
