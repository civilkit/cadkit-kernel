//! `boundarySurface` (features/boundary_surface.rs): one four-sided Coons patch on four boundary curves. Synthetic
//! loops only: a planar quad (the plane), a saddle (the bilinear patch), two arcs and two lines (the cylinder), bulged
//! sides, a closed loop of a solid's face edges, G1 to a neighbouring face, and the refusals (gap, open loop, bow tie,
//! collapsed corner, folded patch, continuity) with their codes.
use ck_core::linalg::Vec3;
use ck_geom::surface::Surface;
use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, Tracer};
use ck_model::Part;
use ck_topo::body::Body;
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

struct Out {
    r: regen::RegenResult,
    brep: Brep,
}

fn run(src: &str) -> Out {
    let part = Part::from_json(&ck_json::parse(src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    Out { r, brep: ex.brep }
}

impl Out {
    fn code(&self) -> String {
        assert_eq!(self.r.errors.len(), 1, "one error expected: {:?} {:?}", self.r.errors, self.r.markers);
        self.r.errors[0].error.code.clone()
    }
    fn param(&self, k: &str) -> Json {
        self.r.errors[0].error.params.iter().find(|(n, _)| n == k).map(|(_, v)| v.clone()).unwrap_or(Json::Null)
    }
    /// The refusal's code, after checking it carries a detail and a hint.
    fn refused(&self) -> String {
        let c = self.code();
        assert!(matches!(self.param("hint"), Json::Str(s) if !s.is_empty()), "{c}: no hint");
        assert!(matches!(self.param("detail"), Json::Str(s) if !s.is_empty()), "{c}: no detail");
        c
    }
    fn ok(&self) -> &Self {
        assert!(self.r.errors.is_empty(), "no error expected: {:?}", self.r.errors);
        self
    }
    fn marker(&self, id: &str) -> Json {
        self.r.markers.iter().find(|m| m.as_arr().and_then(|a| a.first()).and_then(|x| x.as_str()) == Some(id)).expect("marker").as_arr().unwrap()[1].clone()
    }
    fn num(&self, id: &str, k: &str) -> f64 {
        self.marker(id).get(k).and_then(|v| v.as_f64()).unwrap_or_else(|| panic!("marker field {k}"))
    }
    fn sheet(&self, id: &str) -> &Body {
        &self.brep.surfs.iter().find(|(i, _)| i == id).expect("sheet").1
    }
}

fn point(id: &str, x: f64, y: f64) -> String {
    format!(r#"{{"id":"{id}","x":{x},"y":{y}}}"#)
}
fn line(id: &str, a: &str, b: &str) -> String {
    format!(r#"{{"type":"line","id":"{id}","p1":"{a}","p2":"{b}"}}"#)
}
fn arc(id: &str, c: &str, a: &str, b: &str) -> String {
    format!(r#"{{"type":"arc","id":"{id}","c":"{c}","p1":"{a}","p2":"{b}"}}"#)
}
fn sketch(id: &str, plane: &str, points: &[String], entities: &[String]) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{}],"entities":[{}],"constraints":[]}}"#, points.join(","), entities.join(","))
}
/// A sketch on the plane through `o` with axes `x`, `y` (plane feature `P<id>`).
fn on_frame(id: &str, o: [f64; 3], x: [f64; 3], y: [f64; 3], points: &[String], entities: &[String]) -> String {
    format!(
        r#"{{"type":"plane","id":"P{id}","mode":"frame","origin":{o:?},"xDir":{x:?},"yDir":{y:?}}},{}"#,
        sketch(id, &format!(r#"{{"kind":"feature","id":"P{id}"}}"#), points, entities)
    )
}
const FRONT: &str = r#"{"kind":"std","id":"front"}"#;
fn doc(features: &[&str]) -> String {
    format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","))
}

/// A straight boundary from `a` to `b` as its own sketch `id` (line `e1`).
fn seg(id: &str, a: [f64; 3], b: [f64; 3]) -> String {
    let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    let x = [d[0] / l, d[1] / l, d[2] / l];
    // any direction across x
    let t = if x[2].abs() < 0.9 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] };
    let k = x[0] * t[0] + x[1] * t[1] + x[2] * t[2];
    let y = [t[0] - k * x[0], t[1] - k * x[1], t[2] - k * x[2]];
    let yl = (y[0] * y[0] + y[1] * y[1] + y[2] * y[2]).sqrt();
    let y = [y[0] / yl, y[1] / yl, y[2] / yl];
    on_frame(id, a, x, y, &[point("a", 0.0, 0.0), point("b", l, 0.0)], &[line("e1", "a", "b")])
}

/// A circular arc boundary in the plane through `o` with axes `x`, `y`: from local `(len, 0)` to `(0, 0)` bulging to
/// local height `h` at the middle.
fn bulge(id: &str, o: [f64; 3], x: [f64; 3], y: [f64; 3], len: f64, h: f64) -> String {
    // centre (len/2, c) below the chord: (len/2)^2 + c^2 = (h - c)^2
    let c = (h * h - len * len / 4.0) / (2.0 * h);
    on_frame(id, o, x, y, &[point("c", len / 2.0, c), point("a", len, 0.0), point("b", 0.0, 0.0)], &[arc("e1", "c", "a", "b")])
}

/// Entity `e` of sketch `s` as a curve reference.
fn sref(s: &str, e: &str) -> String {
    format!(r#"{{"kind":"sketchCurve","sketch":"{s}","entity":"{e}"}}"#)
}

/// A planar sketch `S1` on the front plane with the closed polygon `pts` (lines e1.. from point i to i + 1).
fn polygon(pts: &[(f64, f64)]) -> String {
    let n = pts.len();
    let p: Vec<String> = pts.iter().enumerate().map(|(i, &(x, y))| point(&format!("p{i}"), x, y)).collect();
    let e: Vec<String> = (0..n).map(|i| line(&format!("e{}", i + 1), &format!("p{i}"), &format!("p{}", (i + 1) % n))).collect();
    sketch("S1", FRONT, &p, &e)
}

fn quad_refs() -> String {
    format!("[{},{},{},{}]", sref("S1", "e1"), sref("S1", "e2"), sref("S1", "e3"), sref("S1", "e4"))
}

fn bsurf(b: &Body) -> Surface {
    let f = b.face_ids().next().unwrap();
    b.face(f).surface.clone()
}

/// Sheet validity: only the free boundary of an open sheet may be reported.
fn validate(b: &Body) {
    let issues: Vec<_> = ck_check::validate(b, 1e-6).into_iter().filter(|i| !matches!(i.code, "SHELL_OPEN" | "EULER" | "VOLUME_NONPOSITIVE")).collect();
    assert!(issues.is_empty(), "{:?}", issues.iter().map(|i| (i.code, &i.entity, &i.detail)).collect::<Vec<_>>());
    let m = ck_tess::mesh::tessellate(b).mesh;
    assert!(m.failed.is_empty(), "mesh failed: {:?}", m.failed_why);
}

/// Points of the patch on an `n x n` grid of its domain.
fn grid(s: &Surface, n: usize) -> Vec<Vec3> {
    let ((u0, u1), (v0, v1)) = s.domain();
    let mut out = vec![];
    for i in 0..=n {
        for j in 0..=n {
            out.push(s.eval(u0 + (u1 - u0) * i as f64 / n as f64, v0 + (v1 - v0) * j as f64 / n as f64));
        }
    }
    out
}

// ---- builds -------------------------------------------------------------------------------------------------

#[test]
fn planar_quad_is_the_plane() {
    let pts = [(0.0, 0.0), (10.0, 0.0), (12.0, 8.0), (-1.0, 6.0)];
    let src = doc(&[&polygon(&pts), &format!(r#"{{"type":"boundarySurface","id":"B1","boundaries":{}}}"#, quad_refs())]);
    let o = run(&src);
    o.ok();
    let b = o.sheet("B1");
    assert_eq!(b.face_ids().map(|f| b.face_id_str(f)).collect::<Vec<_>>(), ["B1.P"]);
    let s = bsurf(b);
    for p in grid(&s, 12) {
        assert!(p.z.abs() < 1e-9, "{p:?}");
    }
    // the area of the polygon (shoelace)
    let area: f64 = (0..4).map(|i| pts[i].0 * pts[(i + 1) % 4].1 - pts[(i + 1) % 4].0 * pts[i].1).sum::<f64>() * 0.5;
    assert!((o.num("B1", "area") - area.abs()).abs() < 1e-6 * area.abs(), "{} vs {area}", o.num("B1", "area"));
    let m = o.marker("B1");
    assert_eq!(m.get_str("kind"), Some("boundary"));
    assert_eq!(ck_json::to_string(m.get("continuity").unwrap()), r#"["G0","G0","G0","G0"]"#);
    assert!(o.num("B1", "boundaryDeviation") <= 1e-9);
    // counter-clockwise boundaries seen from +z: the normal is +z
    let ((u0, u1), (v0, v1)) = s.domain();
    assert!(s.normal(0.5 * (u0 + u1), 0.5 * (v0 + v1)).z > 0.99);
    validate(b);
}

#[test]
fn saddle_of_four_lines_is_the_bilinear_patch() {
    // z = x y / 10 over [0, 10]^2: the hyperbolic paraboloid through the four corners
    let c = [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 10.0, 10.0], [0.0, 10.0, 0.0]];
    let sides: Vec<String> = (0..4).map(|i| seg(&format!("S{}", i + 1), c[i], c[(i + 1) % 4])).collect();
    let bs = r#"{"type":"boundarySurface","id":"B1","boundaries":["S1","S2","S3","S4"]}"#;
    let mut f: Vec<&str> = sides.iter().map(|s| s.as_str()).collect();
    f.push(bs);
    let o = run(&doc(&f));
    o.ok();
    let s = bsurf(o.sheet("B1"));
    for p in grid(&s, 10) {
        assert!((p.z - p.x * p.y / 10.0).abs() < 1e-8, "{p:?}");
    }
    validate(o.sheet("B1"));
}

#[test]
fn two_arcs_and_two_lines_give_the_cylinder() {
    // quarter cylinder of radius 5 about the x axis, from x = 0 to x = 10
    let a0 = on_frame("S1", [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], &[point("c", 0.0, 0.0), point("a", 5.0, 0.0), point("b", 0.0, 5.0)], &[arc("e1", "c", "a", "b")]);
    let a1 = on_frame("S2", [10.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], &[point("c", 0.0, 0.0), point("a", 5.0, 0.0), point("b", 0.0, 5.0)], &[arc("e1", "c", "a", "b")]);
    let l0 = seg("S3", [0.0, 5.0, 0.0], [10.0, 5.0, 0.0]);
    let l1 = seg("S4", [10.0, 0.0, 5.0], [0.0, 0.0, 5.0]);
    let bs = r#"{"type":"boundarySurface","id":"B1","boundaries":["S3","S2","S4","S1"]}"#;
    let o = run(&doc(&[&a0, &a1, &l0, &l1, bs]));
    o.ok();
    let s = bsurf(o.sheet("B1"));
    for p in grid(&s, 16) {
        let r = (p.y * p.y + p.z * p.z).sqrt();
        assert!((r - 5.0).abs() < 1e-3, "{p:?} r {r}");
    }
    // a quarter of the lateral area
    let area = 0.5 * PI * 5.0 * 10.0;
    assert!((o.num("B1", "area") - area).abs() < 1e-2, "{} vs {area}", o.num("B1", "area"));
    validate(o.sheet("B1"));
}

/// The square [0, 10]^2 at z = 0 with four sides bulging up to `h` in their vertical planes.
fn bulged_square(h: f64) -> Vec<String> {
    vec![
        bulge("S1", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], 10.0, h),
        bulge("S2", [10.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], 10.0, h),
        bulge("S3", [0.0, 10.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], 10.0, h),
        bulge("S4", [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], 10.0, h),
    ]
}

#[test]
fn bulged_boundaries_make_a_dome_through_them() {
    let sides = bulged_square(2.0);
    let bs = r#"{"type":"boundarySurface","id":"B1","boundaries":["S1","S2","S3","S4"],"tolerance":0.0001}"#;
    let mut f: Vec<&str> = sides.iter().map(|s| s.as_str()).collect();
    f.push(bs);
    let o = run(&doc(&f));
    o.ok();
    assert!(o.num("B1", "boundaryDeviation") <= 1e-4);
    let s = bsurf(o.sheet("B1"));
    // the sides: each boundary arc lies on the patch's side (independent of the build: the circle itself)
    let c = (4.0 - 25.0) / 4.0;
    let r = 2.0 - c;
    let ((u0, u1), (v0, v1)) = s.domain();
    for i in 0..=20 {
        let t = i as f64 / 20.0;
        for (u, v) in [(u0 + (u1 - u0) * t, v0), (u0 + (u1 - u0) * t, v1), (u0, v0 + (v1 - v0) * t), (u1, v0 + (v1 - v0) * t)] {
            let p = s.eval(u, v);
            // distance from the circle of the side it lies on: centre at (5, c) in that side's vertical plane
            let d = [(p.y, p.x), (p.y - 10.0, p.x), (p.x, p.y), (p.x - 10.0, p.y)]
                .iter()
                .map(|&(off, along)| (off.powi(2) + (((along - 5.0).powi(2) + (p.z - c).powi(2)).sqrt() - r).powi(2)).sqrt())
                .fold(f64::INFINITY, f64::min);
            assert!(d < 1e-4, "{p:?}: {d}");
        }
    }
    // the centre rises above every boundary (about the linear Coons value 4)
    let m = s.eval(0.5 * (u0 + u1), 0.5 * (v0 + v1));
    assert!(m.z > 3.0 && m.z < 5.0, "{m:?}");
    validate(o.sheet("B1"));
}

/// 40 x 20 x 10 box on the front plane: top F2.C1 (z = 10), sides F2.S.e1 (y = 0), e2 (x = 40), e3 (y = 20), e4 (x = 0).
fn box_features() -> String {
    let p = [point("p1", 0.0, 0.0), point("p2", 40.0, 0.0), point("p3", 40.0, 20.0), point("p4", 0.0, 20.0)];
    let e = [line("e1", "p1", "p2"), line("e2", "p2", "p3"), line("e3", "p3", "p4"), line("e4", "p4", "p1")];
    format!(r#"{},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}}"#, sketch("F1", FRONT, &p, &e))
}

fn top_edge(side: u32) -> String {
    format!(r#"{{"kind":"edge","faces":["F2.C1","F2.S.e{side}"]}}"#)
}

#[test]
fn closed_loop_of_a_solid_face_edges_rebuilds_the_face() {
    let bs = format!(r#"{{"type":"boundarySurface","id":"B1","boundaries":[{},{},{},{}]}}"#, top_edge(1), top_edge(2), top_edge(3), top_edge(4));
    let o = run(&doc(&[&box_features(), &bs]));
    o.ok();
    let s = bsurf(o.sheet("B1"));
    for p in grid(&s, 8) {
        assert!((p.z - 10.0).abs() < 1e-9 && p.x > -1e-9 && p.x < 40.0 + 1e-9 && p.y > -1e-9 && p.y < 20.0 + 1e-9, "{p:?}");
    }
    assert!((o.num("B1", "area") - 800.0).abs() < 1e-6);
    validate(o.sheet("B1"));
    // the solid is untouched
    assert!(o.brep.body.is_some());
}

/// A patch off the top edge y = 0 of the box: the sides are quarter arcs of radius 10 in x = 0 and x = 40 leaving
/// the corners along -y (in the top's plane) and ending at z = 0; the far side bulges up by 3 in the plane y = -10.
fn g1_inputs() -> String {
    let side = |id: &str, x: f64| on_frame(id, [x, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0], &[point("c", 0.0, 0.0), point("a", 10.0, 0.0), point("b", 0.0, 10.0)], &[arc("e1", "c", "a", "b")]);
    let far = bulge("S3", [0.0, -10.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], 40.0, 3.0);
    format!("{},{},{},{far}", box_features(), side("S2", 40.0), side("S4", 0.0))
}

/// Largest angle (degrees) between the sheet and the plane z = const along its side on the box's top edge (the side
/// whose middle is nearest the middle of that edge).
fn tilt_along_edge(b: &Body) -> f64 {
    let s = bsurf(b);
    let ((u0, u1), (v0, v1)) = s.domain();
    let side = |k: usize, t: f64| match k {
        0 => (u0 + (u1 - u0) * t, v0),
        1 => (u0 + (u1 - u0) * t, v1),
        2 => (u0, v0 + (v1 - v0) * t),
        _ => (u1, v0 + (v1 - v0) * t),
    };
    let mid = Vec3::new(20.0, 0.0, 10.0);
    let k = (0..4).min_by(|&a, &b| {
        let (pa, pb) = (side(a, 0.5), side(b, 0.5));
        s.eval(pa.0, pa.1).dist(mid).total_cmp(&s.eval(pb.0, pb.1).dist(mid))
    }).unwrap();
    let (um, vm) = side(k, 0.5);
    assert!(s.eval(um, vm).dist(mid) < 1e-3);
    let mut worst = 0.0f64;
    for i in 0..=20 {
        let (u, v) = side(k, i as f64 / 20.0);
        let n = s.normal(u, v);
        worst = worst.max(n.z.abs().clamp(0.0, 1.0).acos().to_degrees());
    }
    worst
}

#[test]
fn g1_against_a_neighbour_face() {
    let g0 = format!(r#"{{"type":"boundarySurface","id":"B1","boundaries":[{},"S2","S3","S4"]}}"#, top_edge(1));
    let o0 = run(&doc(&[&g1_inputs(), &g0]));
    o0.ok();
    let t0 = tilt_along_edge(o0.sheet("B1"));
    assert!(t0 > 2.0, "G0 should not be tangent here: {t0}");
    let g1 = format!(r#"{{"type":"boundarySurface","id":"B1","boundaries":[{},"S2","S3","S4"],"continuity":["G1","G0","G0","G0"],"neighbours":["F2.C1",null,null,null]}}"#, top_edge(1));
    let o1 = run(&doc(&[&g1_inputs(), &g1]));
    o1.ok();
    let t1 = tilt_along_edge(o1.sheet("B1"));
    assert!(t1 < 0.1, "G1: {t1} degrees");
    let m = o1.marker("B1");
    let a = m.get("angles").unwrap().as_arr().unwrap()[0].as_f64().unwrap();
    assert!(a <= 0.1, "{a}");
    assert!(matches!(m.get("angles").unwrap().as_arr().unwrap()[1], Json::Null));
    // the patch continues the top away from the box (on the -y side). Tangent to the top, it leaves the edge level;
    // the far side is raised in the middle, so the blend rises a little above the top's plane before it falls
    let s = bsurf(o1.sheet("B1"));
    for p in grid(&s, 8) {
        assert!(p.y <= 1e-6 && p.z <= 10.0 + 0.1, "{p:?}");
    }
    validate(o1.sheet("B1"));
}

// ---- refusals -----------------------------------------------------------------------------------------------

#[test]
fn a_gap_at_a_corner_is_refused() {
    // the second line starts 0.01 mm off the end of the first
    let p = [point("p0", 0.0, 0.0), point("p1", 10.0, 0.0), point("q1", 10.0, 0.01), point("p2", 10.0, 10.0), point("p3", 0.0, 10.0)];
    let e = [line("e1", "p0", "p1"), line("e2", "q1", "p2"), line("e3", "p2", "p3"), line("e4", "p3", "p0")];
    let src = doc(&[&sketch("S1", FRONT, &p, &e), &format!(r#"{{"type":"boundarySurface","id":"B1","boundaries":{}}}"#, quad_refs())]);
    let o = run(&src);
    assert_eq!(o.refused(), "boundarySurfaceGap");
    assert!((o.param("gap").as_f64().unwrap() - 0.01).abs() < 1e-9);
    assert_eq!(ck_json::to_string(&o.param("boundaries")), "[0,1]");
    // a larger gapTolerance accepts it
    let src = doc(&[&sketch("S1", FRONT, &p, &e), &format!(r#"{{"type":"boundarySurface","id":"B1","boundaries":{},"gapTolerance":0.02,"tolerance":0.05}}"#, quad_refs())]);
    run(&src).ok();
}

#[test]
fn an_open_loop_is_refused() {
    let sq = polygon(&[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]);
    // three sides of the square and a fourth curve elsewhere: open
    let other = seg("S9", [20.0, 0.0, 0.0], [30.0, 0.0, 0.0]);
    let open = format!(r#"{{"type":"boundarySurface","id":"B1","boundaries":[{},{},{},"S9"]}}"#, sref("S1", "e1"), sref("S1", "e2"), sref("S1", "e3"));
    assert_eq!(run(&doc(&[&sq, &other, &open])).refused(), "boundarySurfaceNotClosed");
    // three boundaries
    let three = format!(r#"{{"type":"boundarySurface","id":"B1","boundaries":[{},{},{}]}}"#, sref("S1", "e1"), sref("S1", "e2"), sref("S1", "e3"));
    let o = run(&doc(&[&sq, &three]));
    assert_eq!(o.refused(), "boundarySurfaceSides");
    assert_eq!(o.param("count").as_f64(), Some(3.0));
}

#[test]
fn a_bow_tie_is_refused() {
    let bow = polygon(&[(0.0, 0.0), (10.0, 10.0), (10.0, 0.0), (0.0, 10.0)]);
    let o = run(&doc(&[&bow, &format!(r#"{{"type":"boundarySurface","id":"B1","boundaries":{}}}"#, quad_refs())]));
    assert_eq!(o.refused(), "boundarySurfaceCrossing");
    assert_eq!(ck_json::to_string(&o.param("boundaries")), "[0,2]");
    let at = o.param("at");
    let at = at.as_arr().unwrap();
    assert!((at[0].as_f64().unwrap() - 5.0).abs() < 1e-3 && (at[1].as_f64().unwrap() - 5.0).abs() < 1e-3);
}

#[test]
fn a_collapsed_corner_is_refused() {
    // a triangle with a straight-through corner at (10, 0): no corner there
    let tri = polygon(&[(0.0, 0.0), (10.0, 0.0), (20.0, 0.0), (10.0, 10.0)]);
    let o = run(&doc(&[&tri, &format!(r#"{{"type":"boundarySurface","id":"B1","boundaries":{}}}"#, quad_refs())]));
    assert_eq!(o.refused(), "boundarySurfaceCorner");
    assert!(o.param("angle").as_f64().unwrap() > 178.0);
    // a cusp: the last side comes back along the first
    let cusp = polygon(&[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (5.0, 0.0)]);
    let o = run(&doc(&[&cusp, &format!(r#"{{"type":"boundarySurface","id":"B1","boundaries":{}}}"#, quad_refs())]));
    // the last side ends on the first one: a crossing or a cusp, refused either way
    let c = o.refused();
    assert!(c == "boundarySurfaceCorner" || c == "boundarySurfaceCrossing", "{c}");
}

#[test]
fn a_folding_patch_is_refused() {
    // a dart (a quad with a reflex corner): the bilinear map turns over inside it
    let dart = polygon(&[(0.0, 0.0), (10.0, 0.0), (3.0, 3.0), (0.0, 10.0)]);
    let o = run(&doc(&[&dart, &format!(r#"{{"type":"boundarySurface","id":"B1","boundaries":{}}}"#, quad_refs())]));
    assert_eq!(o.refused(), "boundarySurfaceFolds");
    assert!(o.brep.surfs.iter().all(|(i, _)| i != "B1"));
}

#[test]
fn continuity_refusals() {
    let sq = polygon(&[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]);
    let g2 = format!(r#"{{"type":"boundarySurface","id":"B1","boundaries":{},"continuity":"G2"}}"#, quad_refs());
    assert_eq!(run(&doc(&[&sq, &g2])).refused(), "boundarySurfaceContinuity");
    // G1 with no face to be tangent to
    let g1 = format!(r#"{{"type":"boundarySurface","id":"B1","boundaries":{},"continuity":"G1"}}"#, quad_refs());
    let o = run(&doc(&[&sq, &g1]));
    assert_eq!(o.refused(), "boundarySurfaceContinuity");
    assert_eq!(o.param("boundary").as_f64(), Some(0.0));
    // the box top's own edges, G1 to the walls: the adjacent edges leave the corners across the walls
    let walls = format!(
        r#"{{"type":"boundarySurface","id":"B1","boundaries":[{},{},{},{}],"continuity":["G1","G0","G0","G0"],"neighbours":["F2.S.e1",null,null,null]}}"#,
        top_edge(1),
        top_edge(2),
        top_edge(3),
        top_edge(4)
    );
    let o = run(&doc(&[&box_features(), &walls]));
    assert_eq!(o.refused(), "boundarySurfaceContinuity");
    assert!(o.param("angle").as_f64().unwrap() > 89.0);
    // bad values
    let bad = format!(r#"{{"type":"boundarySurface","id":"B1","boundaries":{},"continuity":["G0","G1"]}}"#, quad_refs());
    assert_eq!(run(&doc(&[&sq, &bad])).refused(), "invalidValue");
}

#[test]
fn registered_with_its_empty_payload_error() {
    assert!(regen::KNOWN_TYPES.contains(&"boundarySurface"));
    let want = regen::EMPTY_FEATURE_ERRORS.iter().find(|(x, _)| *x == "boundarySurface").expect("listed").1;
    assert_eq!(run(&doc(&[r#"{"type":"boundarySurface","id":"F20"}"#])).code(), want);
    assert_eq!(want, "boundarySurfaceNoInput");
}

#[test]
fn misspelt_field_warns_and_regen_is_deterministic() {
    let pts = [(0.0, 0.0), (10.0, 0.0), (12.0, 8.0), (-1.0, 6.0)];
    let src = doc(&[&polygon(&pts), &format!(r#"{{"type":"boundarySurface","id":"B1","boundaries":{},"continuty":"G1"}}"#, quad_refs())]);
    let o = run(&src);
    o.ok();
    assert!(o.r.warnings.iter().any(|w| w.feature == "B1" && w.error.code == "unknownField"));
    let a = ck_topo::codec::encode(o.sheet("B1"));
    let b = ck_topo::codec::encode(run(&src).sheet("B1"));
    assert_eq!(a, b);
}

// ---- scenes of the independent review: features between samples, in-plane folds, the side of a G1 neighbour ----

/// Sketch S1: side e1 a `cvspline` through `cv` (degree, knots), then lines through `rest` back to `cv[0]`.
fn cv_quad(cv: &[(f64, f64)], degree: u32, knots: Option<Vec<f64>>, rest: &[(f64, f64)]) -> String {
    let mut pts: Vec<String> = cv.iter().enumerate().map(|(i, &(x, y))| point(&format!("c{i}"), x, y)).collect();
    pts.extend(rest.iter().enumerate().map(|(i, &(x, y))| point(&format!("r{i}"), x, y)));
    let ids: Vec<String> = (0..cv.len()).map(|i| format!("\"c{i}\"")).collect();
    let k = knots.as_ref().map(|k| format!(r#","knots":[{}]"#, k.iter().map(|x| format!("{x}")).collect::<Vec<_>>().join(","))).unwrap_or_default();
    let mut ents = vec![format!(r#"{{"type":"cvspline","id":"e1","pts":[{}],"degree":{degree}{k}}}"#, ids.join(","))];
    let mut prev = format!("c{}", cv.len() - 1);
    for i in 0..rest.len() {
        let cur = format!("r{i}");
        ents.push(line(&format!("e{}", i + 2), &prev, &cur));
        prev = cur;
    }
    ents.push(line(&format!("e{}", rest.len() + 2), &prev, "c0"));
    sketch("S1", FRONT, &pts, &ents)
}

/// A plate on the outline `pts`, 10 thick: top face F2.C1 at z = 10.
fn plate(pts: &[(f64, f64)]) -> String {
    let p: Vec<String> = pts.iter().enumerate().map(|(i, &(x, y))| point(&format!("p{i}"), x, y)).collect();
    let n = pts.len();
    let e: Vec<String> = (0..n).map(|i| line(&format!("e{}", i + 1), &format!("p{i}"), &format!("p{}", (i + 1) % n))).collect();
    format!(r#"{},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}}"#, sketch("F1", FRONT, &p, &e))
}

fn boundary(extra: &str, boundaries: &str) -> String {
    format!(r#"{{"type":"boundarySurface","id":"B1","boundaries":{boundaries}{extra}}}"#)
}

/// Neighbouring samples of an n x n grid whose area elements point opposite ways (corners left out): an independent
/// fold count, much finer than the feature's own check.
fn dense_flips(s: &Surface, n: usize) -> usize {
    let ((u0, u1), (v0, v1)) = s.domain();
    let j: Vec<Vec<Vec3>> = (0..=n)
        .map(|i| (0..=n).map(|k| {
            let (a, b) = s.partials(u0 + (u1 - u0) * i as f64 / n as f64, v0 + (v1 - v0) * k as f64 / n as f64);
            a.cross(b)
        }).collect())
        .collect();
    let corner = |i: usize, k: usize| (i == 0 || i == n) && (k == 0 || k == n);
    let mut c = 0;
    for i in 0..=n {
        for k in 0..=n {
            for (a, b) in [(i + 1, k), (i, k + 1)] {
                if a <= n && b <= n && !corner(i, k) && !corner(a, b) && j[i][k].dot(j[a][b]) < 0.0 {
                    c += 1;
                }
            }
        }
    }
    c
}

fn timed(name: &str, src: &str) -> Out {
    let t = std::time::Instant::now();
    let o = run(src);
    println!("scene {name}: {} ms", t.elapsed().as_millis());
    o
}

#[test]
fn a_spike_between_the_samples_is_refused() {
    // a flat 100 x 100 loop whose bottom carries a 1 mm spike out of the loop on 0.2 % of its parameter, at the
    // start and in the middle: between every even sample, so only sampling at the curve's own knots sees it
    for knots in [vec![0.0, 0.0, 0.001, 0.002, 0.003, 1.0, 1.0], vec![0.0, 0.0, 0.5005, 0.5015, 0.5025, 1.0, 1.0]] {
        let (a, b, c) = (knots[2] * 100.0, knots[3] * 100.0, knots[4] * 100.0);
        let src = doc(&[&cv_quad(&[(0.0, 0.0), (a, 0.0), (b, -1.0), (c, 0.0), (100.0, 0.0)], 1, Some(knots.clone()), &[(100.0, 100.0), (0.0, 100.0)]), &boundary("", &quad_refs())]);
        let o = timed(&format!("spike at {b}"), &src);
        assert_eq!(o.refused(), "boundarySurfaceDeviation", "spike at x = {b}");
        assert!(o.param("deviation").as_f64().unwrap() > 0.01, "{:?}", o.param("deviation"));
    }
}

#[test]
fn a_fold_in_the_plane_is_refused() {
    // the bottom runs to x = 50, back 2 mm, then on (1 mm apart) on 2 % of its parameter: the patch follows it within
    // the loose tolerance on its finest grid and is folded over itself in its own plane
    // the reviewer's tolerance 0.6: the sides miss the pleat's corners, or follow them and fold; 0.9: the pleat's legs are
    // closer than the tolerance (a crossing); 1.5 and 3: either the fold check, as fine as the patch, sees the fold in
    // the plane, or the patch cuts across the pleat within the tolerance and is not folded
    for (tol, want) in [("0.6", "boundarySurfaceDeviation"), ("0.9", "boundarySurfaceCrossing"), ("1.5", "boundarySurfaceFolds"), ("3", "boundarySurfaceFolds")] {
        let src = doc(&[
            &cv_quad(&[(0.0, 0.0), (50.0, 0.0), (48.0, 1.0), (100.0, 1.0)], 1, Some(vec![0.0, 0.0, 0.505, 0.525, 1.0, 1.0]), &[(100.0, 50.0), (0.0, 50.0)]),
            &boundary(&format!(r#","tolerance":{tol}"#), &quad_refs()),
        ]);
        let o = timed(&format!("pleat tolerance {tol}"), &src);
        if want == "boundarySurfaceFolds" && o.r.errors.is_empty() {
            // a tolerance this loose lets the patch cut across the pleat: then it must be within the tolerance and,
            // measured independently on a dense grid, not folded
            assert!(o.num("B1", "boundaryDeviation") <= tol.parse::<f64>().unwrap());
            assert_eq!(dense_flips(&bsurf(o.sheet("B1")), 400), 0, "tolerance {tol}");
            continue;
        }
        let got = o.refused();
        // at 0.6 the patch either misses the pleat's corners (deviation) or follows them and folds: refused either way
        assert!(got == want || (tol == "0.6" && got == "boundarySurfaceFolds"), "tolerance {tol}: {got}");
    }
}

#[test]
fn a_g1_patch_turned_back_over_its_neighbour_is_refused() {
    // tangent to the plate's top along its edge y = 20, but rising back over the top (toward -y): a 0-degree crease,
    // whatever the length of the plate
    let arcs = |id: &str, x: f64| on_frame(id, [x, 20.0, 10.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0], &[point("c", 0.0, 10.0), point("a", 0.0, 0.0), point("b", 10.0, 10.0)], &[arc("e1", "c", "a", "b")]);
    for l in [100.0, 1000.0] {
        let src = doc(&[
            &plate(&[(0.0, 0.0), (l, 0.0), (l, 20.0), (0.0, 20.0)]),
            &seg("S1", [0.0, 20.0, 10.0], [100.0, 20.0, 10.0]),
            &arcs("S2", 100.0),
            &seg("S3", [100.0, 10.0, 20.0], [0.0, 10.0, 20.0]),
            &arcs("S4", 0.0),
            &boundary(r#","continuity":["G1","G0","G0","G0"],"neighbours":["F2.C1",null,null,null]"#, r#"["S1","S2","S3","S4"]"#),
        ]);
        let o = timed(&format!("turned back, plate {l}"), &src);
        assert_eq!(o.refused(), "boundarySurfaceContinuity", "plate {l}");
        assert!(o.param("detail").as_str().unwrap().contains("turns back"), "plate {l}: {:?}", o.param("detail"));
    }
}

#[test]
fn a_g1_ramp_off_the_inner_edge_of_an_l_shaped_face() {
    // leaving the inner edge of an L plate's top level along +y (into the empty quadrant) and rising: the face lies on
    // the other side of that edge, however far its outline reaches round; the same ramp off a rectangle
    let arcs = |id: &str, x: f64| on_frame(id, [x, 10.0, 10.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], &[point("c", 0.0, 20.0), point("a", 0.0, 0.0), point("b", 20.0, 20.0)], &[arc("e1", "c", "a", "b")]);
    for (name, shape) in [
        ("L", vec![(0.0, 0.0), (100.0, 0.0), (100.0, 10.0), (10.0, 10.0), (10.0, 100.0), (0.0, 100.0)]),
        ("rectangle", vec![(0.0, 0.0), (100.0, 0.0), (100.0, 10.0), (0.0, 10.0)]),
    ] {
        let src = doc(&[
            &plate(&shape),
            &seg("S1", [10.0, 10.0, 10.0], [100.0, 10.0, 10.0]),
            &arcs("S2", 100.0),
            &seg("S3", [100.0, 30.0, 30.0], [10.0, 30.0, 30.0]),
            &arcs("S4", 10.0),
            &boundary(r#","continuity":["G1","G0","G0","G0"],"neighbours":["F2.C1",null,null,null]"#, r#"["S1","S2","S3","S4"]"#),
        ]);
        let o = timed(&format!("ramp off {name}"), &src);
        o.ok();
        let a = o.marker("B1").get("angles").unwrap().as_arr().unwrap()[0].as_f64().unwrap();
        assert!(a <= 0.1, "{name}: {a}");
        validate(o.sheet("B1"));
    }
}

#[test]
fn a_corner_gap_above_half_the_tolerance() {
    // the second side starts 0.01 off the end of the first; gapTolerance 0.02 accepts the gap
    let p = [point("p0", 0.0, 0.0), point("p1", 10.0, 0.0), point("q1", 10.0, 0.01), point("p2", 10.0, 10.0), point("p3", 0.0, 10.0)];
    let e = [line("e1", "p0", "p1"), line("e2", "q1", "p2"), line("e3", "p2", "p3"), line("e4", "p3", "p0")];
    let s1 = sketch("S1", FRONT, &p, &e);
    // a tolerance above the gap: built
    let o = run(&doc(&[&s1, &boundary(r#","gapTolerance":0.02,"tolerance":0.015"#, &quad_refs())]));
    o.ok();
    assert!(o.num("B1", "boundaryDeviation") <= 0.015);
    validate(o.sheet("B1"));
    // a tolerance below the gap: the patch cannot lie within it of both curves at that corner
    let o = run(&doc(&[&s1, &boundary(r#","gapTolerance":0.02"#, &quad_refs())]));
    assert_eq!(o.refused(), "boundarySurfaceGap");
    assert!(o.param("detail").as_str().unwrap().contains("wider than tolerance"));
    assert!((o.param("gap").as_f64().unwrap() - 0.01).abs() < 1e-9);
}

// ---- round 3: inputs the side check cannot see are refused; scale-free turn back; many control points ----

/// A ramp: side R1 from `a` to `b`, quarter arcs of radius `r` leaving along `dir` and rising (`up` = +1) or falling.
fn ramp(a: [f64; 3], b: [f64; 3], dir: [f64; 3], r: f64, up: f64) -> Vec<String> {
    let arcs = |id: &str, o: [f64; 3]| on_frame(id, o, dir, [0.0, 0.0, up], &[point("c", 0.0, r), point("a", 0.0, 0.0), point("b", r, r)], &[arc("e1", "c", "a", "b")]);
    let fa = [a[0] + dir[0] * r, a[1] + dir[1] * r, a[2] + up * r];
    let fb = [b[0] + dir[0] * r, b[1] + dir[1] * r, b[2] + up * r];
    vec![seg("R1", a, b), arcs("R2", b), seg("R3", fb, fa), arcs("R4", a)]
}

#[test]
fn a_spike_on_a_procedural_projection_is_refused() {
    // the round-1 spike drawn 10 above a plate and projected (procedural) onto its top: the projection shares the
    // sketch curve's parameter, so its knots are sampled
    let plate_top = plate(&[(0.0, 0.0), (100.0, 0.0), (100.0, 100.0), (0.0, 100.0)]);
    let sk = on_frame(
        "SP",
        [0.0, 0.0, 20.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        &[point("c0", 0.0, 0.0), point("c1", 0.1, 0.0), point("c2", 0.2, 1.0), point("c3", 0.3, 0.0), point("c4", 100.0, 0.0)],
        &[r#"{"type":"cvspline","id":"e1","pts":["c0","c1","c2","c3","c4"],"degree":1,"knots":[0,0,0.001,0.002,0.003,1,1]}"#.to_string()],
    );
    let pr = r#"{"type":"projectCurve","id":"F4","procedural":true,"sketch":"SP","faces":["F2.C1"]}"#;
    let (s2, s3, s4) = (seg("S2", [100.0, 0.0, 10.0], [100.0, 100.0, 10.0]), seg("S3", [100.0, 100.0, 10.0], [0.0, 100.0, 10.0]), seg("S4", [0.0, 100.0, 10.0], [0.0, 0.0, 10.0]));
    let o = timed("spike via projectCurve", &doc(&[&plate_top, &sk, pr, &s2, &s3, &s4, &boundary("", r#"["F4","S2","S3","S4"]"#)]));
    assert_eq!(o.refused(), "boundarySurfaceDeviation");
    assert!(o.param("deviation").as_f64().unwrap() > 0.5);
}

#[test]
fn procedural_curve_kinds() {
    let (s2, s3, s4) = (seg("S2", [10.0, 0.0, 0.0], [10.0, 10.0, 0.0]), seg("S3", [10.0, 10.0, 0.0], [0.0, 10.0, 0.0]), seg("S4", [0.0, 10.0, 0.0], [0.0, 0.0, 0.0]));
    // an offset curve in a plane (its base's parameter and structure): a line 1 below, offset up onto y = 0
    let base = sketch("SB", FRONT, &[point("a", 0.0, -1.0), point("b", 10.0, -1.0)], &[line("e1", "a", "b")]);
    let off = r#"{"type":"offsetCurve","id":"O1","sketch":"SB","distance":-1,"normal":[0,0,1]}"#;
    let o = timed("offset curve side", &doc(&[&base, off, &s2, &s3, &s4, &boundary("", r#"["O1","S2","S3","S4"]"#)]));
    o.ok();
    assert!((o.num("B1", "area") - 100.0).abs() < 1e-6);
    // a composite of two lines (its pieces' structure)
    let two = sketch("SC", FRONT, &[point("a", 0.0, 0.0), point("m", 3.0, 0.0), point("b", 10.0, 0.0)], &[line("e1", "a", "m"), line("e2", "m", "b")]);
    let comp = r#"{"type":"compositeCurve","id":"C1","sketch":"SC"}"#;
    let o = timed("composite curve side", &doc(&[&two, comp, &s2, &s3, &s4, &boundary("", r#"["C1","S2","S3","S4"]"#)]));
    o.ok();
    // a projection onto a plane: as the base sketch curve
    let plate_top = plate(&[(-5.0, -5.0), (15.0, -5.0), (15.0, 15.0), (-5.0, 15.0)]);
    let up = on_frame("SU", [0.0, 0.0, 30.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], &[point("a", 0.0, 0.0), point("b", 10.0, 0.0)], &[line("e1", "a", "b")]);
    let pr = r#"{"type":"projectCurve","id":"F4","procedural":true,"sketch":"SU","faces":["F2.C1"]}"#;
    let (t2, t3, t4) = (seg("S2", [10.0, 0.0, 10.0], [10.0, 10.0, 10.0]), seg("S3", [10.0, 10.0, 10.0], [0.0, 10.0, 10.0]), seg("S4", [0.0, 10.0, 10.0], [0.0, 0.0, 10.0]));
    let o = timed("projected curve side", &doc(&[&plate_top, &up, pr, &t2, &t3, &t4, &boundary("", r#"["F4","S2","S3","S4"]"#)]));
    o.ok();
    // an edge of a procedural face (the rail of a sweep sheet turning with its path: an iso line of the sweep): its
    // structure is not known, so it is refused rather than checked at even samples only
    let path = seg("SW", [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]);
    let prof = on_frame("PF", [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], &[point("a", 0.0, 0.0), point("b", 10.0, 0.0)], &[line("e1", "a", "b")]);
    // (`up` z keeps the sheet procedural: a profile along `up` over a straight path is built as an exact plane, whose
    // edges are lines)
    let sweep = r#"{"type":"sweepSurface","id":"W1","profile":"PF","path":"SW","up":[0,0,1]}"#;
    let edge = |x: f64, y: f64| format!(r#"{{"kind":"edge","faces":["W1.W"],"at":[{x},{y},0]}}"#);
    let b = format!("[{},{},{},{}]", edge(5.0, 0.0), edge(10.0, 5.0), edge(5.0, 10.0), edge(0.0, 5.0));
    let o = timed("sweep sheet edges", &doc(&[&path, &prof, sweep, &boundary("", &b)]));
    println!("sweep edges: {:?}", o.r.errors);
    assert_eq!(o.refused(), "boundarySurfaceCurveType");
}

#[test]
fn a_g1_side_inside_its_face_is_refused_at_any_scale() {
    // the G1 side runs across the middle of the plate's top, away from every edge: any tangent patch lies over the face
    for k in [1e-3, 1.0, 1e3] {
        let p = plate(&[(0.0, 0.0), (1000.0 * k, 0.0), (1000.0 * k, 100.0 * k), (0.0, 100.0 * k)]).replace(r#""depth":10"#, &format!(r#""depth":{}"#, 10.0 * k));
        let sides = ramp([100.0 * k, 50.0 * k, 10.0 * k], [0.0, 50.0 * k, 10.0 * k], [0.0, 1.0, 0.0], 20.0 * k, 1.0);
        let b = format!(
            r#"{{"type":"boundarySurface","id":"B1","boundaries":["R1","R2","R3","R4"],"continuity":["G1","G0","G0","G0"],"neighbours":["F2.C1",null,null,null],"tolerance":{},"gapTolerance":{}}}"#,
            1e-3 * k,
            1e-5 * k
        );
        let mut f: Vec<&str> = vec![&p];
        f.extend(sides.iter().map(|s| s.as_str()));
        f.push(&b);
        let o = timed(&format!("inside the face, scale {k}"), &doc(&f));
        assert_eq!(o.refused(), "boundarySurfaceContinuity", "scale {k}");
        assert!(o.param("detail").as_str().unwrap().contains("turns back"), "scale {k}: {:?}", o.param("detail"));
    }
}

#[test]
fn splines_with_many_control_points() {
    // a smooth gentle arc (2 mm sag over 100) as a clamped cubic on 1001 and 5001 control points: the clamped end
    // spans change its speed, which is no deviation
    for n in [1000usize, 5000] {
        let cv: Vec<(f64, f64)> = (0..=n).map(|i| {
            let x = 100.0 * i as f64 / n as f64;
            (x, -2.0 * (PI * x / 100.0).sin())
        }).collect();
        let o = timed(&format!("arc on {} control points", n + 1), &doc(&[&cv_quad(&cv, 3, None, &[(100.0, 100.0), (0.0, 100.0)]), &boundary("", &quad_refs())]));
        o.ok();
        assert!(o.num("B1", "boundaryDeviation") <= 1e-3);
        validate(o.sheet("B1"));
    }
    // a straight side whose knots crowd 1 mm into half its parameter
    let o = timed("crowded knots", &doc(&[&cv_quad(&[(0.0, 0.0), (1.0, 0.0), (100.0, 0.0)], 1, Some(vec![0.0, 0.0, 0.5, 1.0, 1.0]), &[(100.0, 50.0), (0.0, 50.0)]), &boundary("", &quad_refs())]));
    o.ok();
    assert!((o.num("B1", "area") - 5000.0).abs() < 1e-3);
    assert_eq!(dense_flips(&bsurf(o.sheet("B1")), 400), 0);
    // straight degree-1 sides at the span cap and over it
    let straight = |n: usize| -> Vec<(f64, f64)> { (0..=n).map(|i| (100.0 * i as f64 / n as f64, 0.0)).collect() };
    let o = timed("4999 spans", &doc(&[&cv_quad(&straight(4999), 1, None, &[(100.0, 100.0), (0.0, 100.0)]), &boundary("", &quad_refs())]));
    o.ok();
    let o = timed("5001 spans", &doc(&[&cv_quad(&straight(5001), 1, None, &[(100.0, 100.0), (0.0, 100.0)]), &boundary("", &quad_refs())]));
    assert_eq!(o.refused(), "boundarySurfaceTooDetailed");
}

// ---- two profiles: the sides are built by the kernel ----------------------------------------------------------

fn angle_at(o: &Out, k: usize) -> Option<f64> {
    let m = o.marker("B1");
    let a = m.get("angles").unwrap().as_arr().unwrap();
    assert_eq!(a.len(), 2, "one angle per profile");
    a[k].as_f64()
}

/// A point of the patch halfway along it, `v` of the way from the first profile to the second.
fn across_at(b: &Body, v: f64) -> Vec3 {
    let s = bsurf(b);
    let ((u0, u1), (v0, v1)) = s.domain();
    s.eval((u0 + u1) * 0.5, v0 + (v1 - v0) * v)
}

#[test]
fn two_equal_arcs_give_the_cylinder_between_them() {
    // arcs of chord 40 and height 8 in the planes y = 0 and y = 30
    let a = bulge("S1", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], 40.0, 8.0);
    let b = bulge("S2", [0.0, 30.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], 40.0, 8.0);
    let o = run(&doc(&[&a, &b, r#"{"type":"boundarySurface","id":"B1","boundaries":["S1","S2"]}"#]));
    o.ok();
    let s = bsurf(o.sheet("B1"));
    // circle through (0, 0), (20, 8), (40, 0) in x-z: centre (20, -21), radius 29
    for p in grid(&s, 8) {
        let r = ((p.x - 20.0).powi(2) + (p.z + 21.0).powi(2)).sqrt();
        assert!((r - 29.0).abs() < 2e-3, "{p:?} radius {r}");
        assert!(p.y >= -1e-6 && p.y <= 30.0 + 1e-6, "{p:?}");
    }
    validate(o.sheet("B1"));
}

/// The box of `g1_inputs` and the arc S3 (plane y = -10) as the second profile.
fn two_profile(extra: &str) -> Out {
    let far = bulge("S3", [0.0, -10.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], 40.0, 3.0);
    let b = format!(r#"{{"type":"boundarySurface","id":"B1","boundaries":[{},"S3"]{extra}}}"#, top_edge(1));
    run(&doc(&[&box_features(), &far, &b]))
}

#[test]
fn two_profiles_tangent_on_one() {
    let o0 = two_profile("");
    o0.ok();
    assert!(tilt_along_edge(o0.sheet("B1")) > 2.0);
    let o1 = two_profile(r#","continuity":["G1","G0"],"neighbours":["F2.C1",null]"#);
    o1.ok();
    let t1 = tilt_along_edge(o1.sheet("B1"));
    assert!(t1 < 0.1, "G1: {t1} degrees");
    assert!(angle_at(&o1, 0).unwrap() <= 0.1);
    assert!(angle_at(&o1, 1).is_none());
    validate(o1.sheet("B1"));
}

#[test]
fn magnitude_holds_the_tangent_further() {
    // the patch leaves the box's top (z = 10) level and falls to the arc at z = 0..3: the larger the magnitude, the
    // higher it still is a quarter of the way across
    let z = |m: f64| {
        let o = two_profile(&format!(r#","continuity":["G1","G0"],"neighbours":["F2.C1",null],"magnitude":[{m},1]"#));
        o.ok();
        assert!(tilt_along_edge(o.sheet("B1")) < 0.1, "magnitude {m}");
        let v = bsurf(o.sheet("B1"));
        // the side of the patch on the box's edge is at v = 0 in the patch (boundary 0)
        let _ = v;
        across_at(o.sheet("B1"), 0.25).z
    };
    let (low, one, high) = (z(0.4), z(1.0), z(1.8));
    assert!(low < one - 0.1 && one < high - 0.1, "{low} {one} {high}");
}

#[test]
fn two_profiles_that_are_not_parallel_tangent_to_a_sheet() {
    // a sheet extruded from an arc, and a second arc in a plane turned 90 degrees to it and lower down
    let a = bulge("S1", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], 40.0, 12.0);
    let w = r#"{"type":"surfaceExtrude","id":"W","sketch":"S1","end":"blind","depth":15,"reverse":true}"#;
    let b = bulge("S2", [50.0, 10.0, -15.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], 36.0, 9.0);
    let f = r#"{"type":"boundarySurface","id":"B1","boundaries":[{"kind":"sketchCurve","sketch":"S1","entity":"e1"},"S2"],"continuity":["G1","G0"],"neighbours":["W.S.e1",null]}"#;
    let o = run(&doc(&[&a, w, &b, f]));
    o.ok();
    assert!(angle_at(&o, 0).unwrap() <= 0.1);
    validate(o.sheet("B1"));
}

#[test]
fn a_magnitude_that_is_not_above_zero_is_refused() {
    let o = two_profile(r#","magnitude":0"#);
    assert_eq!(o.refused(), "invalidValue");
    assert_eq!(o.param("field").as_str(), Some("magnitude"));
}

// ---- any pick order -------------------------------------------------------------------------------------------

/// All 24 orders of four boundaries; `p[i]` is the side listed i-th.
fn orders() -> Vec<[usize; 4]> {
    let mut out = vec![];
    for a in 0..4 {
        for b in 0..4 {
            for c in 0..4 {
                for d in 0..4 {
                    let p = [a, b, c, d];
                    if (0..4).all(|k| p.contains(&k)) {
                        out.push(p);
                    }
                }
            }
        }
    }
    out
}

/// Four sheets whose free edges are the loop of `g1_inputs`: a level sheet on the far side of y = 0 (side 0), a
/// quarter cylinder outward from each arc (sides 1 and 3) and a sheet off the bulged arc (side 2).
fn sheet_loop() -> (String, [String; 4]) {
    let wall = |id: &str, depth: f64, flip: bool| format!(r#"{{"type":"surfaceExtrude","id":"W{id}","sketch":"{id}","end":"blind","depth":{depth},"flip":{flip}}}"#);
    let quarter = |id: &str, x: f64| on_frame(id, [x, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0], &[point("c", 0.0, 0.0), point("a", 10.0, 0.0), point("b", 0.0, 10.0)], &[arc("e1", "c", "a", "b")]);
    let features = [
        on_frame("S1", [0.0, 0.0, 10.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], &[point("a", 0.0, 0.0), point("b", 40.0, 0.0)], &[line("e1", "a", "b")]),
        wall("S1", 20.0, true),
        quarter("S2", 40.0),
        wall("S2", 5.0, true),
        bulge("S3", [0.0, -10.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], 40.0, 3.0),
        wall("S3", 5.0, false),
        quarter("S4", 0.0),
        wall("S4", 5.0, false),
    ]
    .join(",");
    let edge = |w: &str, x: f64, y: f64, z: f64| format!(r#"{{"kind":"edge","faces":["{w}.S.e1"],"at":[{x},{y},{z}]}}"#);
    let q = 10.0 * std::f64::consts::FRAC_1_SQRT_2;
    let edges = [edge("WS1", 20.0, 0.0, 10.0), edge("WS2", 40.0, -q, q), edge("WS3", 20.0, -10.0, 3.0), edge("WS4", 0.0, -q, q)];
    (features, edges)
}

/// The boundary surface on `edges` listed in the order `p`, with per side `values` listed the same way.
fn listed(features: &str, edges: &[String; 4], p: [usize; 4], values: &[(&str, [&str; 4])]) -> Out {
    let pick = |v: [&str; 4]| format!("[{}]", p.map(|k| v[k]).join(","));
    let extra: String = values.iter().map(|(name, v)| format!(r#","{name}":{}"#, pick(*v))).collect();
    let b = pick([&edges[0], &edges[1], &edges[2], &edges[3]]);
    run(&doc(&[features, &boundary(&extra, &b)]))
}

/// The two patches are the same surface: some turn or mirroring of the domain maps one grid on the other. Returns
/// whether that map keeps the normal.
fn same_surface(a: &Surface, b: &Surface) -> Option<bool> {
    let n = 8;
    let ((u0, u1), (v0, v1)) = a.domain();
    let ((s0, s1), (t0, t1)) = b.domain();
    for turn in 0..8 {
        let map = |x: f64, y: f64| {
            let (x, y) = if turn & 4 != 0 { (y, x) } else { (x, y) };
            (if turn & 1 != 0 { 1.0 - x } else { x }, if turn & 2 != 0 { 1.0 - y } else { y })
        };
        let all = (0..=n).all(|i| {
            (0..=n).all(|j| {
                let (x, y) = (i as f64 / n as f64, j as f64 / n as f64);
                let (p, q) = map(x, y);
                a.eval(u0 + (u1 - u0) * x, v0 + (v1 - v0) * y).dist(b.eval(s0 + (s1 - s0) * p, t0 + (t1 - t0) * q)) < 1e-6
            })
        });
        if all {
            // a mirroring turns the normal over, a half turn and the like do not
            let mirrored = (turn & 1 != 0) ^ (turn & 2 != 0) ^ (turn & 4 != 0);
            return Some(!mirrored);
        }
    }
    None
}

/// Whether the loop of a listing runs the way of the sides 0, 1, 2, 3: from the first listed to the earlier listed
/// of the two it meets.
fn runs_forward(p: [usize; 4]) -> bool {
    let at = |s: usize| p.iter().position(|&k| k == s).unwrap();
    at((p[0] + 1) % 4) < at((p[0] + 3) % 4)
}

#[test]
fn four_sheet_edges_in_any_order_give_the_same_surface() {
    let (features, edges) = sheet_loop();
    let base = listed(&features, &edges, [0, 1, 2, 3], &[]);
    base.ok();
    let s = bsurf(base.sheet("B1"));
    for p in orders() {
        let o = listed(&features, &edges, p, &[]);
        o.ok();
        let kept = same_surface(&s, &bsurf(o.sheet("B1"))).unwrap_or_else(|| panic!("{p:?}: another surface"));
        assert_eq!(kept, runs_forward(p), "{p:?}: the normal");
        validate(o.sheet("B1"));
    }
}

#[test]
fn continuity_and_magnitude_follow_their_boundary_through_the_reordering() {
    let (features, edges) = sheet_loop();
    // G1 (to the one face of its edge) and a magnitude of its own on side 0 only
    let values = [("continuity", [r#""G1""#, r#""G0""#, r#""G0""#, r#""G0""#]), ("magnitude", ["1.8", "1", "1", "1"])];
    let base = listed(&features, &edges, [0, 1, 2, 3], &values);
    base.ok();
    let s = bsurf(base.sheet("B1"));
    let g0 = listed(&features, &edges, [0, 1, 2, 3], &[]);
    assert!(same_surface(&s, &bsurf(g0.sheet("B1"))).is_none(), "G1 changes the patch");
    let named = [values[0], values[1], ("neighbours", [r#""WS1.S.e1""#, "null", "null", "null"])];
    for p in orders() {
        for v in [&values[..], &named[..]] {
            let o = listed(&features, &edges, p, v);
            o.ok();
            assert!(same_surface(&s, &bsurf(o.sheet("B1"))).is_some(), "{p:?}: another surface");
            assert!(tilt_along_edge(o.sheet("B1")) < 0.1, "{p:?}");
            let m = o.marker("B1");
            let (c, a) = (m.get("continuity").unwrap().as_arr().unwrap(), m.get("angles").unwrap().as_arr().unwrap());
            let (corners, base_corners) = (m.get("cornerAngles").unwrap().as_arr().unwrap(), base.marker("B1"));
            let base_corners = base_corners.get("cornerAngles").unwrap().as_arr().unwrap().to_vec();
            for i in 0..4 {
                assert_eq!(c[i].as_str(), Some(if p[i] == 0 { "G1" } else { "G0" }), "{p:?} boundary {i}");
                assert_eq!(a[i].as_f64().is_some(), p[i] == 0, "{p:?} boundary {i}");
                // the corner a boundary starts at: its start in the base loop, or its end when the loop runs back
                let k = if runs_forward(p) { p[i] } else { (p[i] + 1) % 4 };
                assert!((corners[i].as_f64().unwrap() - base_corners[k].as_f64().unwrap()).abs() < 1e-6, "{p:?} corner {i}");
            }
        }
    }
}

#[test]
fn errors_name_the_boundaries_as_listed() {
    let (features, edges) = sheet_loop();
    // G1 on the bulged side, which the sides next to it leave out of its face's tangent plane
    for p in orders() {
        let o = listed(&features, &edges, p, &[("continuity", [r#""G0""#, r#""G0""#, r#""G1""#, r#""G0""#])]);
        assert_eq!(o.refused(), "boundarySurfaceContinuity", "{p:?}");
        let k = o.param("boundary").as_f64().unwrap() as usize;
        assert_eq!(p[k], 2, "{p:?}");
    }
    // a corner gap of 0.01 between the lines e1 and e2, listed out of order: the gap, not an open loop
    let pts = [point("p0", 0.0, 0.0), point("p1", 10.0, 0.0), point("q1", 10.0, 0.01), point("p2", 10.0, 10.0), point("p3", 0.0, 10.0)];
    let e = [line("e1", "p0", "p1"), line("e2", "q1", "p2"), line("e3", "p2", "p3"), line("e4", "p3", "p0")];
    let refs = format!("[{},{},{},{}]", sref("S1", "e1"), sref("S1", "e3"), sref("S1", "e2"), sref("S1", "e4"));
    let o = run(&doc(&[&sketch("S1", FRONT, &pts, &e), &boundary("", &refs)]));
    assert_eq!(o.refused(), "boundarySurfaceGap");
    assert_eq!(ck_json::to_string(&o.param("boundaries")), "[0,2]");
    // a bow tie listed out of order: the crossing sides e1 and e3 are boundaries 0 and 1
    let bow = polygon(&[(0.0, 0.0), (10.0, 10.0), (10.0, 0.0), (0.0, 10.0)]);
    let refs = format!("[{},{},{},{}]", sref("S1", "e1"), sref("S1", "e3"), sref("S1", "e2"), sref("S1", "e4"));
    let o = run(&doc(&[&bow, &boundary("", &refs)]));
    assert_eq!(o.refused(), "boundarySurfaceCrossing");
    assert_eq!(ck_json::to_string(&o.param("boundaries")), "[0,1]");
}

#[test]
fn a_loop_pinched_to_one_point_is_refused_in_every_order() {
    // two petals at the origin: all four ends there, so more than one order closes; each touches itself
    let petals = [
        seg("S1", [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]),
        bulge("S2", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 10.0, 3.0),
        seg("S3", [0.0, 0.0, 0.0], [-10.0, 0.0, 0.0]),
        bulge("S4", [0.0, 0.0, 0.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0], 10.0, 3.0),
    ]
    .join(",");
    let ids = [r#""S1""#, r#""S2""#, r#""S3""#, r#""S4""#].map(String::from);
    for p in orders() {
        let o = listed(&petals, &ids, p, &[]);
        let c = o.refused();
        assert!(c == "boundarySurfaceCrossing" || c == "boundarySurfaceCorner", "{p:?}: {c}");
    }
}
