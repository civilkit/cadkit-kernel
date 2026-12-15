//! Control nets: the `surfaceNet` query on faces of small synthetic parts (box faces with and without a hole, a
//! fillet's cylinder, a whole cylinder, a sphere, a torus, B-spline patches whole and cut, a procedural screw, an
//! offset, an unclamped net, an unbounded plane) and the stateless `netCurvature` query on bare nets. Every net the
//! test accepts is evaluated against the face at many points by the test itself (closest points on the net, closed
//! forms), and every curvature against closed forms or the test's own finite differences.
use ck_core::linalg::Vec3;
use ck_geom::curve::Curve;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::surface::Surface;
use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, Tracer};
use ck_model::Part;
use ck_topo::body::{Body, FaceId, FaceName};
use std::f64::consts::{FRAC_1_SQRT_2, PI};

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

fn solid(features: &[&str]) -> Body {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(r.errors.is_empty(), "regen errors: {:?}", r.errors.iter().map(|e| (&e.feature, &e.error.code)).collect::<Vec<_>>());
    ex.brep.body.clone().expect("a solid")
}

fn sk(id: &str, points: &str, entities: &str) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"front"}},"points":[{points}],"entities":[{entities}],"constraints":[]}}"#)
}

const AXIS_PTS: &str = r#"{"id":"a1","x":0,"y":0},{"id":"a2","x":0,"y":10}"#;
const AXIS: &str = r#"{"type":"line","id":"ax","p1":"a1","p2":"a2","construction":true}"#;

fn revolve(angle: f64) -> String {
    format!(r#"{{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","angle":{angle}}}"#)
}

/// 40 x 20 x 10 box, optionally with a hole of radius 2 at (5, 5) and a fillet of radius 2 on one top edge.
fn box_part(hole: bool, fillet: bool) -> Body {
    let rect = sk(
        "F1",
        r#"{"id":"p1","x":0,"y":0},{"id":"p2","x":40,"y":0},{"id":"p3","x":40,"y":20},{"id":"p4","x":0,"y":20}"#,
        r#"{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}"#,
    );
    let mut f = vec![rect, r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#.to_string()];
    if hole {
        f.push(sk("F3", r#"{"id":"c","x":5,"y":5}"#, r#"{"type":"circle","id":"e1","c":"c","r":2}"#));
        f.push(r#"{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"throughBoth","depth":10}"#.to_string());
    }
    if fillet {
        f.push(r#"{"type":"fillet","id":"F5","radius":2,"edges":[{"faces":["F2.S.e1","F2.C1"],"at":[20,0,10]}]}"#.to_string());
    }
    solid(&f.iter().map(String::as_str).collect::<Vec<_>>())
}

fn query(solid: &Body, sheets: &[(String, Body)], msg: &str) -> Json {
    ck_ops::surface_net::reply(solid, sheets, &ck_json::parse(msg).unwrap())
}

fn net_of(b: &Body, f: FaceId) -> Json {
    query(b, &[], &format!(r#"{{"face":"{}"}}"#, b.face_id_str(f)))
}

fn ok(j: &Json) -> &Json {
    assert!(j.get("error").is_none(), "refused: {}", ck_json::to_string(j));
    j
}

fn refused<'a>(j: &'a Json, code: &str) -> &'a Json {
    assert_eq!(j.get_str("error"), Some(code), "{}", ck_json::to_string(j));
    assert!(j.get_str("detail").map_or(false, |d| d.len() > 20) && j.get_str("hint").map_or(false, |h| !h.is_empty()), "{}", ck_json::to_string(j));
    assert!(j.get("points").is_none());
    j
}

fn nums(j: &Json) -> Vec<f64> {
    j.as_f64_vec().unwrap_or_else(|| panic!("numbers: {}", ck_json::to_string(j)))
}

/// The reply's net as a surface (the test reads it back itself).
fn surface(j: &Json) -> BSplineSurface {
    let d = nums(j.get("degree").unwrap());
    let k = j.get_arr("knots").unwrap();
    let size = nums(j.get("size").unwrap());
    let pts: Vec<Vec3> = j.get_arr("points").unwrap().iter().map(|p| Vec3::from_array(p.as_vec3().unwrap())).collect();
    let w = match j.get("weights") {
        Some(Json::Null) | None => None,
        Some(w) => Some(nums(w)),
    };
    BSplineSurface::new(d[0] as usize, d[1] as usize, nums(&k[0]), nums(&k[1]), size[0] as usize, size[1] as usize, pts, w).unwrap()
}

fn window(j: &Json) -> ((f64, f64), (f64, f64)) {
    let w = j.get_arr("window").unwrap();
    let (a, b) = (nums(&w[0]), nums(&w[1]));
    ((a[0], a[1]), (b[0], b[1]))
}

/// The round trip: `n` x `n` face points over the window lie on the net (closest point on the net, found by the test),
/// and `n` x `n` net points lie on the face's surface (closed-form or iterative distance), within `tol`. Then the
/// window must hold the face: the query's containment check on the face's mesh finds nothing outside, and (by the
/// test's own means) every vertex of the face's mesh lies on the net.
fn round_trip(b: &Body, f: FaceId, r: &Json, n: usize, tol: f64) {
    let s = &b.face(f).surface;
    let net = surface(r);
    let ((u0, u1), (v0, v1)) = window(r);
    let ((a0, a1), (b0, b1)) = net.domain();
    for i in 0..n {
        for j in 0..n {
            let (u, v) = (u0 + (u1 - u0) * i as f64 / (n - 1) as f64, v0 + (v1 - v0) * j as f64 / (n - 1) as f64);
            let p = s.eval(u, v);
            let (a, b) = net.closest_param(p);
            assert!(net.eval(a, b).dist(p) < tol, "face point {p:?} ({u}, {v}) is {} off the net", net.eval(a, b).dist(p));
            let (a, b) = (a0 + (a1 - a0) * i as f64 / (n - 1) as f64, b0 + (b1 - b0) * j as f64 / (n - 1) as f64);
            let q = net.eval(a, b);
            assert!(s.distance(q) < tol, "net point {q:?} is {} off the face's surface", s.distance(q));
        }
    }
    if b.face(f).loops.is_empty() {
        return;
    }
    covers(b, f, r, tol.max(1e-6));
}

/// The window of the reply `r` holds the face `f`: nothing outside by the query's containment check, and every vertex
/// of the face's mesh within `tol` of the net (closest point on the net found by the test).
fn covers(b: &Body, f: FaceId, r: &Json, tol: f64) {
    let ((u0, u1), (v0, v1)) = window(r);
    let out = ck_ops::surface_net::face_outside_window(b, f, (u0, u1), (v0, v1), tol).unwrap();
    assert!(out.is_none(), "face point outside the window {:?}: {out:?}", window(r));
    let net = surface(r);
    let t = ck_tess::mesh::tessellate(b);
    let fm = t.faces.iter().flatten().find(|m| m.face == Some(f)).expect("the face's mesh");
    // the test's own closest point on the net: the nearest of a 49 x 49 grid, then a pattern search (no Newton, so a
    // pole row of the net does not throw it off)
    let ((a0, a1), (b0, b1)) = net.domain();
    let g = 49;
    let at = |i: usize, n: usize, lo: f64, hi: f64| lo + (hi - lo) * i as f64 / (n - 1) as f64;
    let grid: Vec<(f64, f64, Vec3)> = (0..g).flat_map(|i| (0..g).map(move |j| (i, j))).map(|(i, j)| (at(i, g, a0, a1), at(j, g, b0, b1), net.eval(at(i, g, a0, a1), at(j, g, b0, b1)))).collect();
    let (am, bm) = (0.5 * (a0 + a1), 0.5 * (b0 + b1));
    let halves: [&dyn Fn(f64, f64) -> bool; 5] = [&|_, _| true, &|a, _| a <= am, &|a, _| a >= am, &|_, b| b <= bm, &|_, b| b >= bm];
    // (some 200 vertices of the face, spread over it)
    for &q in fm.pts.iter().step_by((fm.pts.len() / 200).max(1)) {
        // seeds: the nearest grid point overall and in each half of the domain (a face point on a seam is near both ends)
        let mut d = f64::INFINITY;
        for half in halves {
            let Some(&(mut a, mut c, p)) = grid.iter().filter(|x| half(x.0, x.1)).min_by(|x, y| x.2.dist(q).total_cmp(&y.2.dist(q))) else { continue };
            let mut e0 = p.dist(q);
            let (mut sa, mut sc) = ((a1 - a0) / (g - 1) as f64, (b1 - b0) / (g - 1) as f64);
            while sa > 1e-13 * (a1 - a0) || sc > 1e-13 * (b1 - b0) {
                let mut moved = false;
                for (da, dc) in [(sa, 0.0), (-sa, 0.0), (0.0, sc), (0.0, -sc), (sa, sc), (-sa, -sc), (sa, -sc), (-sa, sc)] {
                    let (x, y) = ((a + da).clamp(a0, a1), (c + dc).clamp(b0, b1));
                    let e = net.eval(x, y).dist(q);
                    if e < e0 {
                        (a, c, e0, moved) = (x, y, e, true);
                    }
                }
                if !moved {
                    sa *= 0.5;
                    sc *= 0.5;
                }
            }
            d = d.min(e0);
        }
        assert!(d < 10.0 * tol, "mesh vertex {q:?} is {d} off the net over the window {:?}", window(r));
    }
}

fn find(b: &Body, pred: impl Fn(&Surface) -> bool) -> FaceId {
    b.face_ids().find(|&f| pred(&b.face(f).surface)).expect("a face of that kind")
}

// ------------------------------------------------------------------ surfaceNet

#[test]
fn box_faces_are_bilinear_and_a_hole_makes_the_face_trimmed() {
    let b = box_part(true, false);
    for f in b.face_ids().filter(|&f| matches!(b.face(f).surface, Surface::Plane { .. })) {
        let r = net_of(&b, f);
        let r = ok(&r);
        assert_eq!(nums(r.get("degree").unwrap()), vec![1.0, 1.0]);
        assert_eq!(nums(r.get("size").unwrap()), vec![2.0, 2.0]);
        assert_eq!(r.get("weights"), Some(&Json::Null));
        assert_eq!((r.get_bool("exact"), r.get_bool("reparametrised")), (Some(true), Some(false)));
        assert!(r.get_f64("maxDeviation").unwrap() < 1e-9);
        let net = surface(r);
        round_trip(&b, f, r, 7, 1e-9);
        // the four corners of the net are the corners of the face's window, which hold every vertex of the face
        let holes = b.face(f).loops.len() > 1;
        assert_eq!(r.get_bool("trimmed"), Some(holes), "{}", ck_json::to_string(r));
        assert_eq!(r.get_arr("loops").unwrap().len(), b.face(f).loops.len());
        for e in b.face_edges(f) {
            let ed = b.edge(e);
            for k in 0..=8 {
                let p = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / 8.0);
                let (a, c) = net.closest_param(p);
                assert!(net.eval(a, c).dist(p) < 1e-9, "edge point off the net");
                let ((a0, a1), (c0, c1)) = net.domain();
                assert!(a >= a0 - 1e-12 && a <= a1 + 1e-12 && c >= c0 - 1e-12 && c <= c1 + 1e-12);
            }
        }
    }
}

#[test]
fn a_fillet_quarter_cylinder_is_the_rational_quadratic() {
    let b = box_part(false, true);
    let f = find(&b, |s| matches!(s, Surface::Cylinder { .. }));
    let Surface::Cylinder { frame, r: rad } = b.face(f).surface.clone() else { unreachable!() };
    let r = net_of(&b, f);
    let r = ok(&r);
    assert_eq!((r.get_bool("exact"), r.get_bool("reparametrised")), (Some(true), Some(true)));
    assert_eq!(nums(r.get("degree").unwrap()), vec![2.0, 1.0]);
    assert_eq!(nums(r.get("size").unwrap()), vec![3.0, 2.0]);
    // weights [1, cos 45, 1] round, 1 along
    let w = nums(r.get("weights").unwrap());
    for (k, want) in [1.0, 1.0, FRAC_1_SQRT_2, FRAC_1_SQRT_2, 1.0, 1.0].iter().enumerate() {
        assert!((w[k] - want).abs() < 1e-12, "{w:?}");
    }
    let net = surface(r);
    for i in 0..=40 {
        for j in 0..=4 {
            let ((a0, a1), (b0, b1)) = net.domain();
            let p = net.eval(a0 + (a1 - a0) * i as f64 / 40.0, b0 + (b1 - b0) * j as f64 / 4.0);
            let q = p - frame.o;
            assert!(((q - frame.z * q.dot(frame.z)).len() - rad).abs() < 1e-9, "off the circle");
        }
    }
    round_trip(&b, f, r, 9, 1e-9);
    assert_eq!(r.get_bool("trimmed"), Some(false));
    assert_eq!(r.get_arr("closed").unwrap(), &[Json::Bool(false), Json::Bool(false)]);
}

#[test]
fn a_whole_cylinder_is_closed_round_with_its_seam_named() {
    let b = solid(&[
        &sk("F1", r#"{"id":"c","x":5,"y":3}"#, r#"{"type":"circle","id":"e7","c":"c","r":10}"#),
        r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#,
    ]);
    let f = find(&b, |s| matches!(s, Surface::Cylinder { .. }));
    let r = net_of(&b, f);
    let r = ok(&r);
    assert_eq!(r.get_arr("periodic").unwrap(), &[Json::Bool(true), Json::Bool(false)]);
    assert_eq!(r.get_arr("closed").unwrap(), &[Json::Bool(true), Json::Bool(false)]);
    let seam = r.get_arr("seam").unwrap();
    assert_eq!(seam.len(), 1);
    assert_eq!(seam[0].get_str("dir"), Some("u"));
    let ((u0, u1), _) = window(r);
    assert!((u1 - u0 - 2.0 * PI).abs() < 1e-9);
    // each seam pair is tied
    let net = surface(r);
    assert_eq!(r.get_arr("ties").unwrap().len(), net.nv);
    round_trip(&b, f, r, 13, 1e-9);
}

#[test]
fn a_sphere_has_its_poles_and_a_torus_closes_both_ways() {
    let pts = format!(r#"{{"id":"c","x":0,"y":0}},{{"id":"s","x":0,"y":-10}},{{"id":"n","x":0,"y":10}},{AXIS_PTS}"#);
    let ents = format!(r#"{{"type":"arc","id":"e1","c":"c","p1":"s","p2":"n"}},{{"type":"line","id":"e2","p1":"n","p2":"s"}},{AXIS}"#);
    let b = solid(&[&sk("F1", &pts, &ents), &revolve(180.0)]);
    let f = find(&b, |s| matches!(s, Surface::Sphere { .. }));
    let Surface::Sphere { frame, r: rad } = b.face(f).surface.clone() else { unreachable!() };
    let r = net_of(&b, f);
    let r = ok(&r);
    assert_eq!((r.get_bool("exact"), r.get_bool("reparametrised")), (Some(true), Some(true)));
    let poles: Vec<&str> = r.get_arr("poles").unwrap().iter().filter_map(Json::as_str).collect();
    assert_eq!(poles, vec!["v0", "v1"], "{}", ck_json::to_string(r));
    let net = surface(r);
    for i in 0..=30 {
        for j in 0..=30 {
            let ((a0, a1), (b0, b1)) = net.domain();
            let p = net.eval(a0 + (a1 - a0) * i as f64 / 30.0, b0 + (b1 - b0) * j as f64 / 30.0);
            assert!((p.dist(frame.o) - rad).abs() < 1e-9);
        }
    }
    round_trip(&b, f, r, 11, 1e-8);

    let pts = format!(r#"{{"id":"c","x":20,"y":0}},{AXIS_PTS}"#);
    let ents = format!(r#"{{"type":"circle","id":"e1","c":"c","r":5}},{AXIS}"#);
    let b = solid(&[&sk("F1", &pts, &ents), &revolve(180.0)]);
    let f = find(&b, |s| matches!(s, Surface::Torus { .. }));
    let r = net_of(&b, f);
    let r = ok(&r);
    assert_eq!(r.get_arr("periodic").unwrap(), &[Json::Bool(true), Json::Bool(true)]);
    // half way round the axis, whole round the tube: closed along the tube only
    assert_eq!(r.get_arr("closed").unwrap(), &[Json::Bool(false), Json::Bool(true)], "{}", ck_json::to_string(r));
    round_trip(&b, f, r, 11, 1e-8);
}

// ------------------------------------------------------------------ windows of faces through poles and seams

fn sk_on(id: &str, plane: &str, points: &str, entities: &str) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"{plane}"}},"points":[{points}],"entities":[{entities}],"constraints":[]}}"#)
}

/// A ball of radius `r` centred `c` up the sketch's y axis on `plane`, revolved by `angle` degrees.
fn ball(plane: &str, c: f64, r: f64, angle: f64) -> Vec<String> {
    let pts = format!(r#"{{"id":"c","x":0,"y":{c}}},{{"id":"s","x":0,"y":{}}},{{"id":"n","x":0,"y":{}}},{AXIS_PTS}"#, c - r, c + r);
    let ents = format!(r#"{{"type":"arc","id":"e1","c":"c","p1":"s","p2":"n"}},{{"type":"line","id":"e2","p1":"n","p2":"s"}},{AXIS}"#);
    vec![sk_on("F1", plane, &pts, &ents), format!(r#"{{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","angle":{angle}}}"#)]
}

/// A closed polygon in the sketch plane plus the y axis, revolved by `angle` degrees.
fn spun(pts: &[(f64, f64)], angle: f64) -> Vec<String> {
    let p: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    let e: Vec<String> = (0..pts.len()).map(|i| format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % pts.len())).collect();
    vec![sk_on("F1", "front", &format!("{},{AXIS_PTS}", p.join(",")), &format!("{},{AXIS}", e.join(","))), format!(r#"{{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","angle":{angle}}}"#)]
}

/// A cut through everything by the prism of a polygon in the sketch plane.
fn cut_poly(id: &str, plane: &str, pts: &[(f64, f64)]) -> Vec<String> {
    let p: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    let e: Vec<String> = (0..pts.len()).map(|i| format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % pts.len())).collect();
    vec![sk_on(&format!("{id}s"), plane, &p.join(","), &e.join(",")), format!(r#"{{"type":"extrude","id":"{id}","op":"cut","sketch":"{id}s","end":"throughBoth","depth":10}}"#)]
}

/// A round hole through everything.
fn cut_hole(id: &str, plane: &str, x: f64, y: f64, r: f64) -> Vec<String> {
    vec![
        sk_on(&format!("{id}s"), plane, &format!(r#"{{"id":"c","x":{x},"y":{y}}}"#), &format!(r#"{{"type":"circle","id":"e1","c":"c","r":{r}}}"#)),
        format!(r#"{{"type":"extrude","id":"{id}","op":"cut","sketch":"{id}s","end":"throughBoth","depth":10}}"#),
    ]
}

/// A rectangle turned by `deg` degrees about `(cx, cy)`: a half plane's worth of cut at that tilt.
fn slab(cx: f64, cy: f64, deg: f64) -> Vec<(f64, f64)> {
    let (sn, cs) = deg.to_radians().sin_cos();
    [(-60.0, 0.0), (60.0, 0.0), (60.0, 60.0), (-60.0, 60.0)].iter().map(|&(x, y)| (cx + x * cs - y * sn, cy + x * sn + y * cs)).collect()
}

/// Every curved face of the part answers an exact net whose window holds the face (round trip and containment).
fn every_curved_face_covered(scene: &str, features: Vec<String>) -> usize {
    let b = solid(&features.iter().map(String::as_str).collect::<Vec<_>>());
    let mut n = 0;
    for f in b.face_ids().filter(|&f| !matches!(b.face(f).surface, Surface::Plane { .. })) {
        let r = net_of(&b, f);
        assert!(r.get("error").is_none(), "{scene} {}: {}", b.face_id_str(f), ck_json::to_string(&r));
        assert_eq!(r.get_bool("exact"), Some(true), "{scene}");
        round_trip(&b, f, &r, 7, 1e-8);
        n += 1;
    }
    assert!(n > 0, "{scene}: no curved face");
    n
}

#[test]
fn a_hemisphere_window_is_its_own_half_turn() {
    // the review's scene: a half disc revolved 180 degrees; the face is u in [0, pi] and nothing else
    let b = solid(&ball("front", 0.0, 10.0, 180.0).iter().map(String::as_str).collect::<Vec<_>>());
    let f = find(&b, |s| matches!(s, Surface::Sphere { .. }));
    let r = net_of(&b, f);
    let r = ok(&r);
    let ((u0, u1), _) = window(r);
    assert!((u1 - u0 - PI).abs() < 1e-9, "window {:?}", window(r));
    round_trip(&b, f, r, 11, 1e-8);
    // turns of other sizes, on other planes, centred off the origin
    for plane in ["front", "top", "right"] {
        for (c, angle) in [(0.0, 90.0), (3.0, 180.0), (-4.0, 250.0), (2.5, 300.0), (0.0, 359.0)] {
            let b = solid(&ball(plane, c, 10.0, angle).iter().map(String::as_str).collect::<Vec<_>>());
            let f = find(&b, |s| matches!(s, Surface::Sphere { .. }));
            let r = net_of(&b, f);
            let r = ok(&r);
            let ((u0, u1), _) = window(r);
            assert!((u1 - u0 - angle.to_radians()).abs() < 1e-7, "{plane} {angle}: window {:?}", window(r));
            round_trip(&b, f, r, 9, 1e-8);
        }
    }
}

#[test]
fn spheres_cut_by_planes_and_holes_are_answered_and_covered() {
    let sphere = || ball("front", 0.0, 10.0, 360.0);
    let with = |extra: Vec<Vec<String>>| sphere().into_iter().chain(extra.into_iter().flatten()).collect::<Vec<_>>();
    // the review's scene: a through hole off the axis, cut along the sketch normal (the face goes all the way round)
    every_curved_face_covered("hole off the axis", with(vec![cut_hole("F3", "front", 2.0, 1.0, 3.0)]));
    for (x, y) in [(0.0, 0.0), (5.0, 0.0), (0.0, 6.0), (-4.0, -3.0)] {
        every_curved_face_covered(&format!("hole along the normal at ({x}, {y})"), with(vec![cut_hole("F3", "front", x, y, 2.0)]));
    }
    // holes along the axis (through both poles, and beside them), and across it
    for (x, y) in [(0.0, 0.0), (3.0, 1.0)] {
        every_curved_face_covered(&format!("hole along the axis at ({x}, {y})"), with(vec![cut_hole("F3", "top", x, y, 2.0)]));
        every_curved_face_covered(&format!("hole across the axis at ({x}, {y})"), with(vec![cut_hole("F3", "right", x, y, 2.0)]));
    }
    // caps: flat across the axis (one pole kept), tilted, and along the axis (both poles kept)
    for (cx, cy, deg) in [(0.0, 4.0, 0.0), (0.0, -3.0, 0.0), (0.0, 2.0, 25.0), (1.0, 5.0, -40.0), (3.0, 0.0, 90.0), (-2.0, 0.0, -75.0)] {
        every_curved_face_covered(&format!("cap {cx} {cy} {deg}"), with(vec![cut_poly("F3", "front", &slab(cx, cy, deg))]));
    }
    // a cap and a hole together
    every_curved_face_covered("cap and hole", with(vec![cut_poly("F3", "front", &slab(0.0, 5.0, 20.0)), cut_hole("F5", "top", 2.0, -1.0, 2.0)]));
}

#[test]
fn tori_and_cones_cut_by_planes_and_holes_are_covered() {
    let torus = |angle: f64| {
        let pts = format!(r#"{{"id":"c","x":20,"y":0}},{AXIS_PTS}"#);
        let ents = format!(r#"{{"type":"circle","id":"e1","c":"c","r":5}},{AXIS}"#);
        vec![sk_on("F1", "front", &pts, &ents), format!(r#"{{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","angle":{angle}}}"#)]
    };
    let with = |base: Vec<String>, extra: Vec<Vec<String>>| base.into_iter().chain(extra.into_iter().flatten()).collect::<Vec<_>>();
    every_curved_face_covered("torus", torus(360.0));
    every_curved_face_covered("torus 200", torus(200.0));
    every_curved_face_covered("torus cut flat", with(torus(360.0), vec![cut_poly("F3", "front", &slab(0.0, 2.0, 0.0))]));
    every_curved_face_covered("torus cut tilted", with(torus(360.0), vec![cut_poly("F3", "front", &slab(0.0, 1.0, 15.0))]));
    every_curved_face_covered("torus with a hole", with(torus(360.0), vec![cut_hole("F3", "top", 20.0, 0.0, 2.0)]));
    let cone = vec![(0.0, 0.0), (8.0, 0.0), (0.0, 12.0)];
    let frustum = vec![(0.0, 0.0), (8.0, 0.0), (3.0, 12.0), (0.0, 12.0)];
    every_curved_face_covered("cone", spun(&cone, 360.0));
    every_curved_face_covered("cone 120", spun(&cone, 120.0));
    every_curved_face_covered("frustum 250", spun(&frustum, 250.0));
    every_curved_face_covered("cone, apex cut tilted", with(spun(&cone, 360.0), vec![cut_poly("F3", "front", &slab(0.0, 8.0, 20.0))]));
    every_curved_face_covered("cone, base cut tilted", with(spun(&cone, 360.0), vec![cut_poly("F3", "front", &slab(0.0, 3.0, 160.0))]));
    every_curved_face_covered("cone, cut along the axis", with(spun(&cone, 360.0), vec![cut_poly("F3", "front", &slab(2.0, 0.0, 90.0))]));
    every_curved_face_covered("cone with a hole", with(spun(&cone, 360.0), vec![cut_hole("F3", "front", 2.0, 4.0, 1.5)]));
}

#[test]
fn a_narrowed_window_is_caught_by_the_containment_check() {
    // the check itself: the face's own window passes, and narrowed by a little in any direction it does not
    let b = solid(&ball("front", 0.0, 10.0, 180.0).iter().map(String::as_str).collect::<Vec<_>>());
    let f = find(&b, |s| matches!(s, Surface::Sphere { .. }));
    let r = net_of(&b, f);
    let ((u0, u1), (v0, v1)) = window(ok(&r));
    let out = |u: (f64, f64), v: (f64, f64)| ck_ops::surface_net::face_outside_window(&b, f, u, v, 1e-6).unwrap();
    assert!(out((u0, u1), (v0, v1)).is_none());
    for (u, v) in [((u0 + 0.05, u1), (v0, v1)), ((u0, u1 - 0.05), (v0, v1)), ((u0, u1), (v0 + 0.05, v1)), ((u0, u1), (v0, v1 - 0.05))] {
        let (d, _) = out(u, v).expect("a narrowed window leaves part of the face out");
        assert!(d > 1e-3, "{d}");
    }
    // the review's wrong window (a quarter turn late) is caught
    assert!(out((PI / 2.0, 2.0 * PI), (v0, v1)).is_some());
    // a whole cylinder's window shifted by a little is still a whole turn; one narrowed is caught
    let b = box_part(true, false);
    let f = find(&b, |s| matches!(s, Surface::Cylinder { .. }));
    let r = net_of(&b, f);
    let ((u0, u1), (v0, v1)) = window(ok(&r));
    let out = |u: (f64, f64)| ck_ops::surface_net::face_outside_window(&b, f, u, (v0, v1), 1e-6).unwrap();
    assert!(out((u0 + 1.0, u1 + 1.0)).is_none());
    // (the check sees the mesh's vertices: a window short by more than their spacing, here a quarter turn)
    assert!(out((u0 + 1.6, u1)).is_some());
    assert!(out((u0, u1 - 1.6)).is_some());
}

fn patch() -> BSplineSurface {
    let rows = [[0.0, 1.0, 2.0, 0.0], [1.0, 6.0, -3.0, 1.0], [0.0, -2.0, 5.0, 2.0], [1.0, 0.0, 1.0, 0.0], [0.5, 0.0, 1.5, -1.0]];
    let mut ctrl = vec![];
    for (i, row) in rows.iter().enumerate() {
        for (j, z) in row.iter().enumerate() {
            ctrl.push(Vec3::new(10.0 * i as f64, 10.0 * j as f64, *z));
        }
    }
    BSplineSurface::new(3, 3, vec![0.0, 0.0, 0.0, 0.0, 0.4, 1.0, 1.0, 1.0, 1.0], vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], 5, 4, ctrl, Some(vec![1.0, 1.0, 1.0, 1.0, 1.0, 2.0, 0.5, 1.0, 1.0, 0.7, 1.3, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0])).unwrap()
}

#[test]
fn a_bspline_patch_returns_its_own_net_and_a_cut_patch_a_subnet() {
    let s = patch();
    let sh = ck_ops::patch_solid::patch_sheet("P", &s, None).unwrap();
    let f = sh.face_ids().next().unwrap();
    let sheets = vec![("P".to_string(), sh.clone())];
    let r = query(&Body::new(), &sheets, &format!(r#"{{"face":"{}"}}"#, sh.face_id_str(f)));
    let r = ok(&r);
    assert_eq!(r.get_str("body"), Some("P"));
    assert_eq!((r.get_bool("exact"), r.get_bool("cut"), r.get_bool("reparametrised")), (Some(true), Some(false), Some(false)));
    // byte for byte: points, weights, knots
    let net = surface(r);
    assert_eq!(net.ctrl, s.ctrl);
    assert_eq!(net.weights, s.weights);
    assert_eq!((net.knots_u.clone(), net.knots_v.clone()), (s.knots_u.clone(), s.knots_v.clone()));
    assert_eq!(r.get_f64("maxDeviation"), Some(0.0));
    // a patch over part of its surface: the knot-inserted subnet, which evaluates as the parent
    let sh = ck_ops::patch_solid::patch_sheet("Q", &s, Some(((0.2, 0.7), (0.1, 0.8)))).unwrap();
    let f = sh.face_ids().next().unwrap();
    let r = query(&Body::new(), &[("Q".to_string(), sh.clone())], &format!(r#"{{"face":"{}"}}"#, sh.face_id_str(f)));
    let r = ok(&r);
    assert_eq!(r.get_bool("cut"), Some(true));
    let net = surface(r);
    let ((a0, a1), (b0, b1)) = net.domain();
    assert!((a0 - 0.2).abs() < 1e-9 && (a1 - 0.7).abs() < 1e-9 && (b0 - 0.1).abs() < 1e-9 && (b1 - 0.8).abs() < 1e-9, "{:?}", net.domain());
    for i in 0..=20 {
        for j in 0..=20 {
            let (u, v) = (0.2 + 0.5 * i as f64 / 20.0, 0.1 + 0.7 * j as f64 / 20.0);
            assert!(net.eval(u, v).dist(s.eval(u, v)) < 1e-9);
        }
    }
    assert_eq!(r.get_bool("trimmed"), Some(false));
}

/// A one-face body over `s` with no edges (the face is its surface's domain).
fn bare(s: Surface) -> Body {
    let mut b = Body::new();
    let lump = b.add_lump();
    let shell = b.add_shell(lump);
    b.add_face(shell, s, true, FaceName::side("T", "top"));
    b
}

#[test]
fn procedural_offset_unclamped_and_unbounded_faces() {
    // a screw: no exact net; refused without fit
    let screw = Surface::Screw {
        profile: Box::new(Curve::line_through(Vec3::new(5.0, 0.0, 0.0), Vec3::new(8.0, 0.0, 1.0))),
        axis_o: Vec3::ZERO,
        axis: Vec3::Z,
        rise: 0.5,
        urange: (0.0, 3.0),
        vrange: (0.0, 1.0),
    };
    let b = bare(screw);
    let f = b.face_ids().next().unwrap();
    let r = net_of(&b, f);
    assert_eq!(refused(&r, "surfaceNetNotExact").get_str("kind"), Some("screw"));
    // with fit: a fitted net, marked inexact with its measured deviation, or a refusal that says how far off it is
    let r = query(&b, &[], &format!(r#"{{"face":"{}","fit":true,"tol":0.01}}"#, b.face_id_str(f)));
    if r.get("error").is_some() {
        assert!(refused(&r, "surfaceNetMismatch").get_f64("maxDeviation").unwrap() > 0.01);
    } else {
        assert_eq!(r.get_bool("exact"), Some(false));
        let d = r.get_f64("maxDeviation").unwrap();
        assert!(d <= 0.01);
        round_trip(&b, f, &r, 7, 0.011);
    }
    // an offset of a spline: fitted within 1e-6 of its size, returned with fit only
    let off = Surface::Offset { base: Box::new(Surface::BSpline(Box::new(patch()))), dist: 0.05 };
    let b = bare(off);
    let f = b.face_ids().next().unwrap();
    refused(&net_of(&b, f), "surfaceNetNotExact");
    let r = query(&b, &[], &format!(r#"{{"face":"{}","fit":true,"tol":1e-4}}"#, b.face_id_str(f)));
    let r = ok(&r);
    assert_eq!((r.get_bool("exact"), r.get_str("kind")), (Some(false), Some("offset")));
    assert!(r.get_f64("maxDeviation").unwrap() <= 1e-4 && r.get_f64("tol") == Some(1e-4));
    round_trip(&b, f, r, 5, 2e-4);
    // an unclamped (periodic) net is refused with its reason
    let ctrl: Vec<Vec3> = (0..16).map(|k| Vec3::new((k / 4) as f64, (k % 4) as f64, ((k * 7) % 5) as f64 * 0.2)).collect();
    let uk = vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0];
    let s = BSplineSurface::new(3, 3, uk.clone(), uk, 4, 4, ctrl, None).unwrap();
    let b = bare(Surface::BSpline(Box::new(s)));
    let f = b.face_ids().next().unwrap();
    assert!(refused(&net_of(&b, f), "surfaceNetPeriodic").get_str("detail").unwrap().contains("unclamped"));
    // a plane with no edges has no window
    let b = bare(Surface::plane(Vec3::ZERO, Vec3::Z));
    let f = b.face_ids().next().unwrap();
    refused(&net_of(&b, f), "surfaceNetUnbounded");
    // an unknown face
    assert_eq!(query(&b, &[], r#"{"face":"nope"}"#).get_str("error"), Some("notFound"));
    // a bad tolerance
    assert_eq!(query(&b, &[], &format!(r#"{{"face":"{}","tol":-1}}"#, b.face_id_str(f))).get_str("error"), Some("invalidValue"));
}

#[test]
fn a_face_wrapping_twice_round_is_refused() {
    // a band on a cylinder whose two edges are helices of two turns: one net would cover it twice
    let mut b = Body::new();
    let lump = b.add_lump();
    let shell = b.add_shell(lump);
    let frame = ck_geom::Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
    let f = b.add_face(shell, Surface::Cylinder { frame, r: 5.0 }, true, FaceName::side("H", "band"));
    let lp = b.add_loop(f);
    // the pcurves: u from 0 to 4 pi at v = 0, up, back at v = 1, down
    let corners = [(0.0, 0.0), (4.0 * PI, 0.0), (4.0 * PI, 1.0), (0.0, 1.0)];
    let p3 = |(u, v): (f64, f64)| Vec3::new(5.0 * u.cos(), 5.0 * u.sin(), v);
    let vs: Vec<_> = corners.iter().map(|&c| b.add_vertex(p3(c))).collect();
    for k in 0..4 {
        let (a, c) = (corners[k], corners[(k + 1) % 4]);
        let pts: Vec<Vec3> = (0..=64).map(|i| p3((a.0 + (c.0 - a.0) * i as f64 / 64.0, a.1 + (c.1 - a.1) * i as f64 / 64.0))).collect();
        let curve = Curve::BSpline(ck_geom::fit::interpolate(&pts, 3, ck_geom::fit::Param::ChordLength).unwrap());
        let (t0, t1) = curve.range();
        let e = b.add_edge(curve, t0, t1, vs[k], vs[(k + 1) % 4]);
        let d = ck_geom::Vec2::new((c.0 - a.0) / (t1 - t0), (c.1 - a.1) / (t1 - t0));
        let pc = ck_geom::curve2::Curve2::Line { o: ck_geom::Vec2::new(a.0, a.1) - d * t0, d };
        b.add_coedge(lp, e, false, Some(pc));
    }
    let r = net_of(&b, f);
    assert!(refused(&r, "surfaceNetPeriodic").get_str("detail").unwrap().contains("wraps"));
}

// ------------------------------------------------------------------ netCurvature

fn curvature(msg: &str) -> Json {
    ck_ops::surface_net::net_curvature_reply(&ck_json::parse(msg).unwrap())
}

/// The `netCurvature` request of the net in a `surfaceNet` reply, on a `g` x `g` grid.
fn curvature_of(net: &Json, g: usize) -> Json {
    let mut o = vec![];
    for k in ["degree", "knots", "points", "weights", "size"] {
        o.push((k.to_string(), net.get(k).unwrap().clone()));
    }
    o.push(("grid".to_string(), Json::Arr(vec![Json::Num(g as f64), Json::Num(g as f64)])));
    ck_ops::surface_net::net_curvature_reply(&Json::Obj(o))
}

fn grid_values(r: &Json, k: &str) -> Vec<Option<f64>> {
    r.get_arr(k).unwrap().iter().map(Json::as_f64).collect()
}

#[test]
fn net_curvature_of_sphere_and_cylinder_nets_is_the_closed_form() {
    let pts = format!(r#"{{"id":"c","x":0,"y":0}},{{"id":"s","x":0,"y":-10}},{{"id":"n","x":0,"y":10}},{AXIS_PTS}"#);
    let ents = format!(r#"{{"type":"arc","id":"e1","c":"c","p1":"s","p2":"n"}},{{"type":"line","id":"e2","p1":"n","p2":"s"}},{AXIS}"#);
    let b = solid(&[&sk("F1", &pts, &ents), &revolve(180.0)]);
    let f = find(&b, |s| matches!(s, Surface::Sphere { .. }));
    let net = net_of(&b, f);
    let r = curvature_of(ok(&net), 9);
    assert!(r.get("error").is_none(), "{}", ck_json::to_string(&r));
    assert!(r.get_arr("refused").unwrap().is_empty(), "{}", ck_json::to_string(&r));
    // the two pole rows are flagged singular, with no numbers
    let singular = r.get_arr("singular").unwrap().len();
    assert_eq!(singular, 18);
    let (k1, k2) = (grid_values(&r, "k1"), grid_values(&r, "k2"));
    let mut seen = 0;
    for (a, c) in k1.iter().zip(&k2) {
        if let (Some(a), Some(c)) = (a, c) {
            assert!((a.abs() - 0.1).abs() < 1e-9 && (c.abs() - 0.1).abs() < 1e-9 && a * c > 0.0, "{a} {c}");
            seen += 1;
        }
    }
    assert_eq!(seen, 81 - 18);
    assert_eq!(r.get_f64("confirmed"), Some(63.0));

    let b = box_part(false, true);
    let f = find(&b, |s| matches!(s, Surface::Cylinder { .. }));
    let r = curvature_of(ok(&net_of(&b, f)), 7);
    assert_eq!(r.get_f64("confirmed"), Some(49.0), "{}", ck_json::to_string(&r));
    for (a, c) in grid_values(&r, "k1").iter().zip(grid_values(&r, "k2")) {
        let (a, c) = (a.unwrap(), c.unwrap());
        assert!((a.abs().max(c.abs()) - 0.5).abs() < 1e-9 && a.abs().min(c.abs()) < 1e-9);
    }
}

/// The test's own principal curvatures (k1 >= k2, normal Su x Sv) by central differences with its own step.
fn own_fd(s: &BSplineSurface, u: f64, v: f64) -> (f64, f64) {
    let h = 1e-4;
    let e = |a: f64, b: f64| s.eval(u + a * h, v + b * h);
    let su = (e(1.0, 0.0) - e(-1.0, 0.0)) * (0.5 / h);
    let sv = (e(0.0, 1.0) - e(0.0, -1.0)) * (0.5 / h);
    let suu = (e(1.0, 0.0) - e(0.0, 0.0) * 2.0 + e(-1.0, 0.0)) * (1.0 / (h * h));
    let svv = (e(0.0, 1.0) - e(0.0, 0.0) * 2.0 + e(0.0, -1.0)) * (1.0 / (h * h));
    let suv = (e(1.0, 1.0) - e(1.0, -1.0) - e(-1.0, 1.0) + e(-1.0, -1.0)) * (0.25 / (h * h));
    let n = su.cross(sv).normalize();
    let (ee, ff, gg) = (su.dot(su), su.dot(sv), sv.dot(sv));
    let (l, m, nn) = (-suu.dot(n), -suv.dot(n), -svv.dot(n));
    let det = ee * gg - ff * ff;
    let mean = (ee * nn - 2.0 * ff * m + gg * l) / (2.0 * det);
    let k = (l * nn - m * m) / det;
    let d = (mean * mean - k).max(0.0).sqrt();
    (mean + d, mean - d)
}

#[test]
fn net_curvature_of_a_general_net_matches_own_differences_and_refuses_bad_nets() {
    let s = patch();
    let json_net = |s: &BSplineSurface| {
        let pts: Vec<String> = s.ctrl.iter().map(|p| format!("[{},{},{}]", p.x, p.y, p.z)).collect();
        let f = |v: &[f64]| v.iter().map(|x| format!("{x}")).collect::<Vec<_>>().join(",");
        format!(
            r#""degree":[{},{}],"knots":[[{}],[{}]],"points":[{}],"weights":[{}]"#,
            s.deg_u,
            s.deg_v,
            f(&s.knots_u),
            f(&s.knots_v),
            pts.join(","),
            f(s.weights.as_deref().unwrap())
        )
    };
    let r = curvature(&format!(r#"{{{},"grid":[6,5]}}"#, json_net(&s)));
    assert!(r.get("error").is_none() && r.get_arr("refused").unwrap().is_empty(), "{}", ck_json::to_string(&r));
    let (us, vs) = (nums(r.get("u").unwrap()), nums(r.get("v").unwrap()));
    let (k1, k2) = (grid_values(&r, "k1"), grid_values(&r, "k2"));
    for (i, &u) in us.iter().enumerate() {
        for (j, &v) in vs.iter().enumerate() {
            // (the test's central stencil needs room: interior samples off the knot at 0.4)
            if u <= 0.0 || u >= 1.0 || v <= 0.0 || v >= 1.0 || (u - 0.4).abs() < 1e-3 {
                continue;
            }
            let (a, c) = own_fd(&s, u, v);
            let sc = a.abs().max(c.abs());
            let (x, y) = (k1[i * vs.len() + j].unwrap(), k2[i * vs.len() + j].unwrap());
            assert!((x - a).abs() < 1e-4 * (1.0 + sc) && (y - c).abs() < 1e-4 * (1.0 + sc), "({u}, {v}): {x} {y} vs {a} {c}");
        }
    }
    // malformed nets, each with its code and a hint
    let code = |m: &str| {
        let r = curvature(m);
        assert!(r.get_str("hint").map_or(false, |h| !h.is_empty()), "{}", ck_json::to_string(&r));
        r.get_str("error").unwrap().to_string()
    };
    let p9 = "[0,0,0],[0,1,0],[0,2,0],[1,0,0],[1,1,1],[1,2,0],[2,0,0],[2,1,0],[2,2,0]";
    let k = "[0,0,0,1,1,1]";
    assert!(curvature(&format!(r#"{{"degree":[2,2],"knots":[{k},{k}],"points":[{p9}]}}"#)).get("error").is_none());
    assert_eq!(code(&format!(r#"{{"degree":[2,2],"knots":[{k},[0,0,1,1,1]],"points":[{p9}]}}"#)), "netSizeMismatch");
    assert_eq!(code(&format!(r#"{{"degree":[2,2],"knots":[{k},[0,0,0,1,0.5,1]],"points":[{p9}]}}"#)), "netKnotsInvalid");
    assert_eq!(code(&format!(r#"{{"degree":[2,2],"knots":[{k},{k}],"points":[{p9}],"weights":[1,1,1,1,-2,1,1,1,1]}}"#)), "netWeightInvalid");
    assert_eq!(code(&format!(r#"{{"degree":[2,2],"knots":[{k},{k}],"points":[{p9}],"size":[3,4]}}"#)), "netSizeMismatch");
    assert_eq!(code(&format!(r#"{{"degree":[2,2],"knots":[{k},{k}],"points":[{p9},[1,1,1]]}}"#)), "netSizeMismatch");
    assert_eq!(code(&format!(r#"{{"degree":[2,2],"knots":[{k},{k}],"points":[[0,0,"x"],{}]}}"#, &p9[8..])), "netNotFinite");
    assert_eq!(code(r#"{"degree":[2,2],"points":[]}"#), "netInvalid");
    assert_eq!(code(&format!(r#"{{"degree":[2,2],"knots":[{k},{k}],"points":[{p9}],"grid":[1,300]}}"#)), "netInvalid");
    assert_eq!(code(&format!(r#"{{"degree":[2,2],"knots":[{k},{k}],"points":[{p9}],"size":[65,3]}}"#)), "netTooLarge");
}
