//! The `freeformNet` query against the Freeform feature: for a plane, a face with a hole, a trimmed (round) sheet, a
//! B-spline face, a spline extrusion and faces on a cylinder, cone and sphere, over degrees 1 to 5 and 1 to 6 spans, the
//! query's net equals bit for bit the net of the feature's marker when the feature then runs with the same settings, or
//! both refuse with the same code. Every answer is also read back by the test (the library's evaluator, a third one) and
//! must lie on the face. Where the query refuses a net the feature builds (its own check is stricter), the test proves
//! the feature's net is off the face by more than the tolerance. Refusals of bad settings, a missing face and huge sizes (no hang), the body unchanged by the
//! query, two calls equal bit for bit.

use ck_core::linalg::Vec3;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, Tracer};
use ck_model::Part;
use ck_topo::body::Body;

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

/// What a regen leaves: the solid, the surface bodies, the markers and the errors `(feature, code)`.
struct Model {
    solid: Body,
    surfs: Vec<(String, Body)>,
    markers: Vec<Json>,
    errors: Vec<(String, String)>,
}

fn regen_all(features: &[String]) -> Model {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    Model {
        solid: ex.brep.body.clone().unwrap_or_default(),
        surfs: ex.brep.surfs.clone(),
        markers: r.markers.clone(),
        errors: r.errors.iter().map(|e| (e.feature.clone(), e.error.code.clone())).collect(),
    }
}

fn sk(id: &str, points: &str, entities: &str) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"front"}},"points":[{points}],"entities":[{entities}],"constraints":[]}}"#)
}

const RECT_PTS: &str = r#"{"id":"p1","x":0,"y":0},{"id":"p2","x":40,"y":0},{"id":"p3","x":40,"y":20},{"id":"p4","x":0,"y":20}"#;
const RECT: &str = r#"{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}"#;
const AXIS_PTS: &str = r#"{"id":"a1","x":0,"y":0},{"id":"a2","x":0,"y":10}"#;
const AXIS: &str = r#"{"type":"line","id":"ax","p1":"a1","p2":"a2","construction":true}"#;

/// A 40 x 20 x 10 box, optionally with a hole of radius 2 through its top.
fn box_part(hole: bool) -> Vec<String> {
    let mut f = vec![sk("F1", RECT_PTS, RECT), r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#.to_string()];
    if hole {
        f.push(sk("F3", r#"{"id":"c","x":5,"y":5}"#, r#"{"type":"circle","id":"e1","c":"c","r":2}"#));
        f.push(r#"{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"throughBoth","depth":10}"#.to_string());
    }
    f
}

/// A round planar sheet of radius 20 (a plane trimmed by a circle).
fn disk() -> Vec<String> {
    vec![sk("F1", r#"{"id":"c","x":0,"y":0}"#, r#"{"type":"circle","id":"e1","c":"c","r":20}"#), r#"{"type":"surfacePlanar","id":"F2","sketch":"F1"}"#.to_string()]
}

/// A 40 x 40 planar sheet bowed by a Freeform point move: its face is a B-spline surface (degree 3, 2 x 2 spans).
fn bowed() -> Vec<String> {
    vec![
        sk("F1", r#"{"id":"p1","x":-20,"y":-20},{"id":"p2","x":20,"y":-20},{"id":"p3","x":20,"y":20},{"id":"p4","x":-20,"y":20}"#, RECT),
        r#"{"type":"surfacePlanar","id":"F2","sketch":"F1"}"#.to_string(),
        r#"{"type":"freeform","id":"F3","faces":["F2.P"],"edits":[{"points":[[2,2]],"of":[5,5],"frame":"world","dx":3,"dy":4,"dz":5,"proportional":1}]}"#.to_string(),
    ]
}

/// An open spline closed by a line, extruded: the spline's side is an extrusion of a spline.
fn spline_wall() -> Vec<String> {
    let pts = r#"{"id":"p0","x":0,"y":0},{"id":"p1","x":10,"y":6},{"id":"p2","x":20,"y":-3},{"id":"p3","x":30,"y":5},{"id":"p4","x":40,"y":0}"#;
    let ents = r#"{"type":"spline","id":"e1","pts":["p0","p1","p2","p3","p4"]},{"type":"line","id":"e2","p1":"p4","p2":"p0"}"#;
    vec![sk("F1", pts, ents), r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#.to_string()]
}

/// A closed polygon plus the y axis, revolved by `angle` degrees (a cone and a cylinder from a trapezoid).
fn spun(pts: &[(f64, f64)], angle: f64) -> Vec<String> {
    let p: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    let e: Vec<String> = (0..pts.len()).map(|i| format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % pts.len())).collect();
    vec![sk("F1", &format!("{},{AXIS_PTS}", p.join(",")), &format!("{},{AXIS}", e.join(","))), format!(r#"{{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","angle":{angle}}}"#)]
}

/// A half ball of radius 10 turned by 90 degrees (a piece of a sphere).
fn ball() -> Vec<String> {
    let pts = format!(r#"{{"id":"c","x":0,"y":0}},{{"id":"s","x":0,"y":-10}},{{"id":"n","x":0,"y":10}},{AXIS_PTS}"#);
    let ents = format!(r#"{{"type":"arc","id":"e1","c":"c","p1":"s","p2":"n"}},{{"type":"line","id":"e2","p1":"n","p2":"s"}},{AXIS}"#);
    vec![sk("F1", &pts, &ents), r#"{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","angle":90}"#.to_string()]
}

/// The name of the first face of the model whose surface is of one of the `kinds` (in that order of preference).
fn face_of_kind(m: &Model, kinds: &[&str]) -> String {
    for kind in kinds {
        for b in std::iter::once(&m.solid).chain(m.surfs.iter().map(|s| &s.1)) {
            if let Some(f) = b.face_ids().find(|&f| b.face(f).surface.kind() == *kind) {
                return b.face_id_str(f);
            }
        }
    }
    panic!("no {kinds:?} face")
}

fn query(m: &Model, msg: &str) -> Json {
    ck_ops::freeform_net::reply(&m.solid, &m.surfs, &ck_json::parse(msg).unwrap())
}

fn nums(j: &Json) -> Vec<f64> {
    j.as_f64_vec().unwrap_or_else(|| panic!("numbers: {}", ck_json::to_string(j)))
}

/// The face `name` of the model (its body and id).
fn face<'a>(m: &'a Model, name: &str) -> (&'a Body, ck_topo::body::FaceId) {
    m.surfs.iter().find_map(|(_, b)| b.find_face(name).map(|f| (b, f))).or_else(|| m.solid.find_face(name).map(|f| (&m.solid, f))).unwrap()
}

#[derive(Debug, PartialEq)]
enum Outcome {
    /// both answered the same net
    Same,
    /// both refused with this code
    Refused(String),
    /// the query refused where the feature built (the query's own check was stricter)
    Stricter(String),
}

/// Run the query on `base`, then the feature with the same settings, and compare.
fn compare(label: &str, base: &[String], name: &str, (du, dv, su, sv): (usize, usize, usize, usize)) -> Outcome {
    let m = regen_all(base);
    assert!(m.errors.is_empty(), "{label}: base errors {:?}", m.errors);
    let before = format!("{:?}{:?}", m.solid, m.surfs);
    let msg = format!(r#"{{"face":"{name}","degreeU":{du},"degreeV":{dv},"spansU":{su},"spansV":{sv}}}"#);
    let q = query(&m, &msg);
    // determinism: a second call is the same, bit for bit; the body is not changed
    assert_eq!(ck_json::to_string(&q), ck_json::to_string(&query(&m, &msg)), "{label}: two calls differ");
    assert!(before == format!("{:?}{:?}", m.solid, m.surfs), "{label}: the query changed the body");
    let mut feats = base.to_vec();
    feats.push(format!(r#"{{"type":"freeform","id":"FX","faces":["{name}"],"degreeU":{du},"degreeV":{dv},"spansU":{su},"spansV":{sv},"edits":[]}}"#));
    let after = regen_all(&feats);
    let ferr = after.errors.iter().find(|(f, _)| f == "FX").map(|(_, c)| c.clone());
    if let Some(code) = q.get_str("error") {
        assert!(q.get("points").is_none());
        assert!(q.get_str("detail").map_or(false, |d| !d.is_empty()) && q.get_str("hint").is_some(), "{label}: {}", ck_json::to_string(&q));
        return match ferr {
            Some(c) => {
                assert_eq!(c, code, "{label}: the feature refused {c}, the query {code}");
                Outcome::Refused(c)
            }
            None => {
                // the feature built a net the query would not vouch for: prove, by the test's own sampling with the
                // library's evaluator, that the feature's net is off the face by more than the tolerance somewhere
                assert_eq!(code, "surfaceNetMismatch", "{label}: {}", ck_json::to_string(&q));
                let tol = q.get_f64("tol").unwrap();
                assert!(q.get_f64("maxDeviation").map_or(true, |d| d > tol), "{label}");
                let off = feature_net_off_face(&m, &after, name, (du, dv, su, sv));
                assert!(off > tol, "{label}: the query refused, but the feature's net is within {off:e} of the face");
                eprintln!("{label}: stricter than the feature, whose net is {off:.3e} mm off the face");
                Outcome::Stricter(code.to_string())
            }
        };
    }
    assert!(ferr.is_none(), "{label}: the query answered, the feature refused {ferr:?}: {}", ck_json::to_string(&q));
    // the feature's marker: [id, {faces: [{face, degree, spans, size, net}]}]
    let mk = after.markers.iter().find(|j| j.as_arr().and_then(|a| a.first()).and_then(Json::as_str) == Some("FX")).expect("the feature's marker");
    let mf = &mk.as_arr().unwrap()[1].get_arr("faces").unwrap()[0];
    assert_eq!(mf.get_str("face"), Some(name));
    for k in ["degree", "spans", "size"] {
        assert_eq!(nums(mf.get(k).unwrap()), nums(q.get(k).unwrap()), "{label}: {k}");
    }
    assert_eq!(nums(q.get("degree").unwrap()), vec![du as f64, dv as f64]);
    assert_eq!(nums(q.get("size").unwrap()), vec![(du + su) as f64, (dv + sv) as f64]);
    let (qp, mp) = (q.get_arr("points").unwrap(), mf.get_arr("net").unwrap());
    assert_eq!(qp.len(), mp.len(), "{label}: point count");
    for (a, b) in qp.iter().zip(mp) {
        let (a, b) = (a.as_vec3().unwrap(), b.as_vec3().unwrap());
        for k in 0..3 {
            assert_eq!(a[k].to_bits(), b[k].to_bits(), "{label}: point {a:?} vs the feature's {b:?}");
        }
    }
    // and through the reply's JSON text too (what the app receives)
    assert_eq!(ck_json::to_string(q.get("points").unwrap()), ck_json::to_string(mf.get("net").unwrap()), "{label}: JSON text");
    let tol = q.get_f64("tol").unwrap();
    assert!(q.get_f64("maxDeviation").unwrap() <= tol, "{label}");
    // read back by the test with the library's evaluator: the net over the window is on the face's surface
    let d = nums(q.get("degree").unwrap());
    let size = nums(q.get("size").unwrap());
    let kn = q.get_arr("knots").unwrap();
    let pts: Vec<Vec3> = qp.iter().map(|p| Vec3::from_array(p.as_vec3().unwrap())).collect();
    let net = BSplineSurface::new(d[0] as usize, d[1] as usize, nums(&kn[0]), nums(&kn[1]), size[0] as usize, size[1] as usize, pts, None).unwrap();
    let w = q.get_arr("window").unwrap();
    let (wu, wv) = (nums(&w[0]), nums(&w[1]));
    let (b, f) = face(&m, name);
    let s = &b.face(f).surface;
    // (31 x 31 sites at fractions offset by 0.37 / 31: not the fit's interpolation points, not the check's sites)
    for i in 0..31 {
        for j in 0..31 {
            let (x, y) = ((i as f64 + 0.37) / 31.0, (j as f64 + 0.37) / 31.0);
            let (t, r) = (su as f64 * x, sv as f64 * y);
            let (u, v) = (wu[0] + (wu[1] - wu[0]) * x, wv[0] + (wv[1] - wv[0]) * y);
            let e = net.eval(t, r).dist(s.eval(u, v));
            assert!(e <= tol, "{label}: the net is {e:e} off the face at ({u}, {v})");
        }
    }
    Outcome::Same
}

/// The largest distance, over a 25 x 25 grid of the face's window, between the face and the net of the feature's marker
/// (read back with uniform clamped knots and the library's evaluator).
fn feature_net_off_face(m: &Model, after: &Model, name: &str, (du, dv, su, sv): (usize, usize, usize, usize)) -> f64 {
    let mk = after.markers.iter().find(|j| j.as_arr().and_then(|a| a.first()).and_then(Json::as_str) == Some("FX")).expect("the feature's marker");
    let mf = &mk.as_arr().unwrap()[1].get_arr("faces").unwrap()[0];
    let pts: Vec<Vec3> = mf.get_arr("net").unwrap().iter().map(|p| Vec3::from_array(p.as_vec3().unwrap())).collect();
    let ku = ck_ops::surfacing::rebuild::net::uniform_knots(du, su);
    let kv = ck_ops::surfacing::rebuild::net::uniform_knots(dv, sv);
    let net = BSplineSurface::new(du, dv, ku, kv, du + su, dv + sv, pts, None).unwrap();
    let (b, f) = face(m, name);
    // the window the feature used (its own refit, any deviation accepted)
    let w = ck_ops::surfacing::rebuild::face_net(b, f, du, dv, su, sv, f64::INFINITY).unwrap();
    let s = &b.face(f).surface;
    let mut off = 0.0f64;
    for i in 0..=24 {
        for j in 0..=24 {
            let (x, y) = (i as f64 / 24.0, j as f64 / 24.0);
            let p = s.eval(w.uw.0 + (w.uw.1 - w.uw.0) * x, w.vw.0 + (w.vw.1 - w.vw.0) * y);
            off = off.max(net.eval(su as f64 * x, sv as f64 * y).dist(p));
        }
    }
    off
}

const DEGREES: [(usize, usize); 6] = [(1, 1), (2, 2), (3, 3), (5, 5), (2, 4), (4, 1)];
const SPANS: [(usize, usize); 5] = [(1, 1), (2, 2), (1, 6), (3, 5), (6, 6)];

/// Every degree x spans combination on one face; the outcomes by settings.
fn sweep(label: &str, base: &[String], name: &str) -> Vec<((usize, usize, usize, usize), Outcome)> {
    let mut out = vec![];
    for &(du, dv) in &DEGREES {
        for &(su, sv) in &SPANS {
            let k = (du, dv, su, sv);
            out.push((k, compare(&format!("{label} {k:?}"), base, name, k)));
        }
    }
    eprintln!("{label}: {:?}", out.iter().map(|(k, o)| format!("{k:?}={o:?}")).collect::<Vec<_>>());
    out
}

#[test]
fn the_tolerance_is_the_features() {
    assert_eq!(ck_model::features::TOL, ck_ops::freeform_net::TOL);
}

#[test]
fn a_plane_and_a_face_with_a_hole_answer_every_setting_as_the_feature() {
    let out = sweep("box top", &box_part(false), "F2.C1");
    assert!(out.iter().all(|(_, o)| *o == Outcome::Same));
    let base = box_part(true);
    let m = regen_all(&base);
    let (b, f) = face(&m, "F2.C1");
    assert_eq!(b.face(f).loops.len(), 2, "the top has the hole");
    let out = sweep("top with a hole", &base, "F2.C1");
    assert!(out.iter().all(|(_, o)| *o == Outcome::Same));
    let r = query(&m, r#"{"face":"F2.C1"}"#);
    assert_eq!(r.get_bool("trimmed"), Some(true));
    assert_eq!(r.get_arr("loops").unwrap().len(), 2);
    assert_eq!(nums(r.get("spans").unwrap()), vec![2.0, 2.0]);
    assert_eq!(nums(r.get("degree").unwrap()), vec![3.0, 3.0]);
}

#[test]
fn a_round_sheet_answers_as_the_feature() {
    let base = disk();
    let m = regen_all(&base);
    let r = query(&m, r#"{"face":"F2.P"}"#);
    eprintln!("disk: {}", ck_json::to_string(&r));
    assert_eq!(r.get_str("body"), Some("F2"), "{}", ck_json::to_string(&r));
    let out = sweep("disk", &base, "F2.P");
    assert!(out.iter().all(|(_, o)| *o == Outcome::Same), "{out:?}");
}

#[test]
fn a_bspline_face_answers_as_the_feature() {
    let base = bowed();
    let m = regen_all(&base);
    let (b, f) = face(&m, "F2.P");
    assert_eq!(b.face(f).surface.kind(), "spline");
    let out = sweep("bowed", &base, "F2.P");
    assert!(!out.iter().any(|(_, o)| matches!(o, Outcome::Stricter(_))), "{out:?}");
    // its own degree and spans, and a refinement of the spans, reproduce it: answered (degree 5 on 2 spans does not: its
    // inner knot is smoother than the cubic's, so both refuse)
    for k in [(3, 3, 2, 2), (3, 3, 6, 6)] {
        assert_eq!(out.iter().find(|(s, _)| *s == k).map(|(_, o)| o), Some(&Outcome::Same), "{k:?}");
    }
    // a bilinear net on one span, or degree 5 on 2 spans, cannot hold the bowed face: both refuse
    // (1, 1, 6, 6): the old 7 x 7 check sampled exactly the bilinear net's nodes and built it 0.2 mm off the face
    for k in [(1, 1, 1, 1), (5, 5, 2, 2), (1, 1, 6, 6)] {
        assert_eq!(out.iter().find(|(s, _)| *s == k).map(|(_, o)| o), Some(&Outcome::Refused("rebuildFailed".into())), "{k:?}");
    }
}

#[test]
fn a_spline_extrusion_answers_as_the_feature() {
    let base = spline_wall();
    let m = regen_all(&base);
    let name = face_of_kind(&m, &["extrusion", "spline"]);
    eprintln!("spline wall face {name}: {}", face(&m, &name).0.face(face(&m, &name).1).surface.kind());
    let out = sweep("spline wall", &base, &name);
    // a uniform net cannot hold this spline (its knots are not uniform) within 1e-6 mm: no setting answers, and the
    // feature refuses them all too ((1, 1, 6, 6) and (3, 3, 6, 6) were built 0.25 / 0.018 mm off by the old check)
    assert!(out.iter().all(|(_, o)| *o == Outcome::Refused("rebuildFailed".into())), "{out:?}");
    assert_eq!(compare("spline wall (6,6,1,1)", &base, &name, (6, 6, 1, 1)), Outcome::Refused("rebuildFailed".into()));
}

#[test]
fn faces_on_a_cylinder_cone_or_sphere_are_refused_as_the_feature_refuses_them() {
    for (label, base, kind) in [
        ("hole wall", box_part(true), "cylinder"),
        ("cone", spun(&[(0.0, 0.0), (10.0, 0.0), (4.0, 10.0), (0.0, 10.0)], 90.0), "cone"),
        ("cylinder", spun(&[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)], 120.0), "cylinder"),
        ("sphere", ball(), "sphere"),
    ] {
        let m = regen_all(&base);
        let name = face_of_kind(&m, &[kind]);
        for k in [(3, 3, 2, 2), (1, 1, 1, 1), (5, 5, 6, 6)] {
            let o = compare(&format!("{label} {k:?}"), &base, &name, k);
            assert_eq!(o, Outcome::Refused("rebuildPeriodicFace".into()), "{label}");
        }
    }
}

/// Run `f` on a worker thread with a time limit (a hang fails the test instead of the run).
fn bounded<T: Send + 'static>(label: &str, secs: u64, f: impl FnOnce() -> T + Send + 'static) -> T {
    let (tx, rx) = std::sync::mpsc::channel();
    std::thread::Builder::new().stack_size(64 << 20).spawn(move || drop(tx.send(f()))).unwrap();
    rx.recv_timeout(std::time::Duration::from_secs(secs)).unwrap_or_else(|_| panic!("{label}: no result within {secs}s"))
}

#[test]
fn bad_settings_a_missing_face_and_huge_sizes_are_refused_quickly() {
    bounded("refusals", 60, || {
        let base = box_part(false);
        let m = regen_all(&base);
        let code = |msg: &str| query(&m, msg).get_str("error").map(str::to_string);
        assert_eq!(code(r#"{"face":"nope"}"#).as_deref(), Some("notFound"));
        assert_eq!(code(r#"{"degreeU":3}"#).as_deref(), Some("notFound"));
        for bad in [r#""degreeU":0"#, r#""degreeV":-2"#, r#""spansU":0"#, r#""spansV":2.5"#, r#""degreeU":"3""#, r#""spansU":[2]"#] {
            let r = query(&m, &format!(r#"{{"face":"F2.C1",{bad}}}"#));
            assert_eq!(r.get_str("error"), Some("invalidValue"), "{bad}: {}", ck_json::to_string(&r));
            assert!(r.get_str("detail").unwrap().contains("control net size"));
        }
        // huge sizes: refused before any work, the same as the feature (which ran unbounded on a huge degree before)
        for (k, what) in [((3, 3, 51, 2), "spans"), ((26, 3, 2, 2), "degree"), ((3, 1_000_000_000_000, 2, 2), "degree"), ((3, 3, 2, 1_000_000_000), "spans")] {
            let r = query(&m, &format!(r#"{{"face":"F2.C1","degreeU":{},"degreeV":{},"spansU":{},"spansV":{}}}"#, k.0, k.1, k.2, k.3));
            assert_eq!(r.get_str("error"), Some("rebuildTooFine"), "{k:?}");
            assert!(r.get_str("detail").unwrap().contains(what), "{k:?}: {}", ck_json::to_string(&r));
            assert_eq!(compare(&format!("huge {k:?}"), &base, "F2.C1", k), Outcome::Refused("rebuildTooFine".into()));
        }
        // the largest sizes taken answer, as the feature
        assert_eq!(compare("largest", &base, "F2.C1", (25, 2, 50, 3)), Outcome::Same);
    });
}

#[test]
fn the_defaults_are_the_features() {
    let base = box_part(false);
    let m = regen_all(&base);
    let a = query(&m, r#"{"face":"F2.C1"}"#);
    let b = query(&m, r#"{"face":"F2.C1","degreeU":3,"degreeV":3,"spansU":2,"spansV":2}"#);
    assert_eq!(ck_json::to_string(&a), ck_json::to_string(&b));
    let mut feats = base.clone();
    feats.push(r#"{"type":"freeform","id":"FX","faces":["F2.C1"],"edits":[]}"#.to_string());
    let after = regen_all(&feats);
    let mk = after.markers.iter().find(|j| j.as_arr().and_then(|a| a.first()).and_then(Json::as_str) == Some("FX")).unwrap();
    let mf = &mk.as_arr().unwrap()[1].get_arr("faces").unwrap()[0];
    assert_eq!(ck_json::to_string(a.get("points").unwrap()), ck_json::to_string(mf.get("net").unwrap()));
}

/// A 40 x 40 sheet bowed by a Freeform edit on a 5 x 5 span net (an 8 x 8 control net).
fn bowed5() -> Vec<String> {
    vec![
        sk("F1", r#"{"id":"p1","x":-20,"y":-20},{"id":"p2","x":20,"y":-20},{"id":"p3","x":20,"y":20},{"id":"p4","x":-20,"y":20}"#, RECT),
        r#"{"type":"surfacePlanar","id":"F2","sketch":"F1"}"#.to_string(),
        r#"{"type":"freeform","id":"F3","faces":["F2.P"],"spansU":5,"spansV":5,"edits":[{"points":[[3,4]],"of":[8,8],"frame":"world","dx":0,"dy":0,"dz":6,"proportional":1}]}"#.to_string(),
    ]
}

/// Settings whose interpolation points coincide with any equally spaced grid (degree 1 or 3 on 24 or 48 spans, an
/// equally spaced degree-24 fit that oscillates): the query and the feature both refuse; before, both checks saw ~1e-14
/// while the net was up to 35 mm off the face.
#[test]
fn nets_off_the_face_between_interpolation_points_are_refused_by_query_and_feature() {
    bounded("blind settings", 300, || {
        for (label, base) in [("bowed5", bowed5()), ("bowed", bowed())] {
            for k in [(1, 1, 24, 24), (3, 3, 24, 24), (1, 1, 48, 48), (24, 24, 1, 1), (24, 24, 3, 3), (1, 24, 24, 1), (12, 12, 1, 1), (6, 6, 1, 1)] {
                // (the 2-span cubic sheet is held exactly by a cubic on 24 spans: its knot at 1 is one of them)
                if label == "bowed" && k == (3, 3, 24, 24) {
                    assert_eq!(compare("bowed refined", &base, "F2.P", k), Outcome::Same);
                    continue;
                }
                assert_eq!(compare(&format!("{label} {k:?}"), &base, "F2.P", k), Outcome::Refused("rebuildFailed".into()), "{label} {k:?}");
            }
        }
        // the refusal carries the deviation and the registry's row for it
        let m = regen_all(&bowed5());
        let r = query(&m, r#"{"face":"F2.P","degreeU":1,"degreeV":1,"spansU":24,"spansV":24}"#);
        assert!(r.get_str("detail").unwrap().contains("strays"), "{}", ck_json::to_string(&r));
        // controls: the face's own settings and a refinement of them answer
        assert_eq!(compare("bowed5 own", &bowed5(), "F2.P", (3, 3, 5, 5)), Outcome::Same);
        assert_eq!(compare("bowed5 refined", &bowed5(), "F2.P", (3, 3, 10, 10)), Outcome::Same);
    });
}

/// A planar D (an arc of radius 20 from 0 to 135 degrees closed by a line): the arc's top lies between the five samples
/// per edge the window was read from, so the old window left it out and Freeform built the face with the arc 0.38 mm off
/// it. Now the window holds the arc: the feature's face holds every edge point (checked here by projection onto the new
/// surface), and the query answers the same net.
#[test]
fn a_curved_edge_between_samples_is_inside_the_window() {
    let (x, y) = (20.0 * (135f64).to_radians().cos(), 20.0 * (135f64).to_radians().sin());
    let base = vec![
        sk("F1", &format!(r#"{{"id":"c","x":0,"y":0}},{{"id":"s","x":20,"y":0}},{{"id":"n","x":{x},"y":{y}}}"#), r#"{"type":"arc","id":"e1","c":"c","p1":"s","p2":"n"},{"type":"line","id":"e2","p1":"n","p2":"s"}"#),
        r#"{"type":"surfacePlanar","id":"F2","sketch":"F1"}"#.to_string(),
    ];
    for k in [(3, 3, 2, 2), (1, 1, 1, 1), (2, 5, 4, 3)] {
        assert_eq!(compare(&format!("D {k:?}"), &base, "F2.P", k), Outcome::Same, "{k:?}");
        let mut feats = base.clone();
        feats.push(format!(r#"{{"type":"freeform","id":"FX","faces":["F2.P"],"degreeU":{},"degreeV":{},"spansU":{},"spansV":{},"edits":[]}}"#, k.0, k.1, k.2, k.3));
        let after = regen_all(&feats);
        assert!(after.errors.is_empty(), "{:?}", after.errors);
        let (b, f) = face(&after, "F2.P");
        let s = &b.face(f).surface;
        assert_eq!(s.kind(), "spline");
        let mut worst = 0.0f64;
        for e in b.face_edges(f) {
            let ed = b.edge(e);
            for m in 0..=200 {
                let p = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * m as f64 / 200.0);
                let (u, v) = s.closest_param(p);
                worst = worst.max(s.eval(u, v).dist(p));
            }
        }
        assert!(worst <= 1e-6, "{k:?}: an edge is {worst:e} off the rebuilt face");
    }
}

/// A 40 x 40 sheet rebuilt on 50 x 50 spans with one control point `[i, i]` raised 5 mm: a bump about 3 mm wide.
fn bump(i: usize) -> Vec<String> {
    vec![
        sk("F1", r#"{"id":"p1","x":-20,"y":-20},{"id":"p2","x":20,"y":-20},{"id":"p3","x":20,"y":20},{"id":"p4","x":-20,"y":20}"#, RECT),
        r#"{"type":"surfacePlanar","id":"F2","sketch":"F1"}"#.to_string(),
        format!(r#"{{"type":"freeform","id":"F3","faces":["F2.P"],"spansU":50,"spansV":50,"edits":[{{"points":[[{i},{i}]],"of":[53,53],"frame":"world","dx":0,"dy":0,"dz":5,"proportional":0}}]}}"#),
    ]
}

/// A local bump narrower than any sampling of the net (accepted 0.6 to 0.8 mm off by the sampled check, even at the
/// defaults): the proved bound refuses it, in the query and the feature; the face's own settings answer.
#[test]
fn a_local_bump_is_refused_by_the_proof() {
    bounded("bump", 300, || {
        let b30 = bump(30);
        for k in [(3, 3, 2, 2), (1, 1, 1, 1), (2, 2, 2, 2), (1, 1, 11, 1), (2, 3, 5, 2), (3, 1, 2, 4)] {
            assert_eq!(compare(&format!("bump 30 {k:?}"), &b30, "F2.P", k), Outcome::Refused("rebuildFailed".into()), "{k:?}");
        }
        for k in [(3, 3, 2, 2), (1, 1, 2, 2)] {
            assert_eq!(compare(&format!("bump 40 {k:?}"), &bump(40), "F2.P", k), Outcome::Refused("rebuildFailed".into()), "{k:?}");
        }
        assert_eq!(compare("bump 12", &bump(12), "F2.P", (1, 1, 1, 1)), Outcome::Refused("rebuildFailed".into()));
        let m = regen_all(&b30);
        let r = query(&m, r#"{"face":"F2.P"}"#);
        let d = r.get_str("detail").unwrap();
        assert!(d.contains("strays from the face") && d.contains("proved bound"), "{d}");
        // the face's own degree and spans hold it exactly
        assert_eq!(compare("bump own", &b30, "F2.P", (3, 3, 50, 50)), Outcome::Same);
    });
}

/// A planar face whose spline edge has a spike narrower than 64 samples of the edge: the window comes from a certified
/// bound of the edge (its control points, subdivided), so the spike is inside it and stays on the rebuilt face.
#[test]
fn a_narrow_spike_on_an_edge_is_inside_the_window() {
    // every 0.5 mm from 40 down to 0, with a spike 0.2 mm high and 0.1 mm wide at x 20
    let mut xs: Vec<f64> = (0..=80).map(|k| 40.0 - 0.5 * k as f64).filter(|&x| x != 20.0).collect();
    let at = xs.iter().position(|&x| x < 20.0).unwrap();
    xs.splice(at..at, [20.05, 20.0, 19.95]);
    let mut pts = vec![r#"{"id":"a","x":0,"y":0}"#.to_string(), r#"{"id":"b","x":40,"y":0}"#.to_string()];
    for (k, x) in xs.iter().enumerate() {
        pts.push(format!(r#"{{"id":"s{k}","x":{x},"y":{}}}"#, if *x == 20.0 { 20.2 } else { 20.0 }));
    }
    let ids: Vec<String> = (0..xs.len()).map(|k| format!(r#""s{k}""#)).collect();
    let ents = format!(
        r#"{{"type":"line","id":"e1","p1":"a","p2":"b"}},{{"type":"line","id":"e2","p1":"b","p2":"s0"}},{{"type":"spline","id":"e3","pts":[{}]}},{{"type":"line","id":"e4","p1":"s{}","p2":"a"}}"#,
        ids.join(","),
        xs.len() - 1
    );
    let base = vec![sk("F1", &pts.join(","), &ents), r#"{"type":"surfacePlanar","id":"F2","sketch":"F1"}"#.to_string()];
    let m = regen_all(&base);
    assert!(m.errors.is_empty(), "{:?}", m.errors);
    // the spike is narrower than 64 samples of its edge: their highest point is well below the edge's
    let (b, f) = face(&m, "F2.P");
    let spline = b.face_edges(f).into_iter().find(|&e| matches!(b.edge(e).curve, ck_geom::curve::Curve::BSpline(_))).expect("the spline edge");
    let ed = b.edge(spline);
    // the sketch's y direction in the world: a 20 mm side of the outline
    let side = b
        .face_edges(f)
        .into_iter()
        .map(|e| b.edge(e))
        .find(|e| matches!(e.curve, ck_geom::curve::Curve::Line { .. }) && (e.curve.eval(e.t1).dist(e.curve.eval(e.t0)) - 20.0).abs() < 1e-9)
        .expect("a 20 mm side");
    let up = (side.curve.eval(side.t1) - side.curve.eval(side.t0)).normalize();
    // 64 samples off the ends' fractions (as the sampled window of round 2 took them)
    let top = |n: usize| (0..n).map(|k| ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * (k as f64 + 0.2763932022500210) / n as f64)).map(|p| p.dot(up).abs()).fold(0.0, f64::max);
    let (coarse, fine) = (top(64), top(400000));
    eprintln!("spike: 64 samples reach {coarse}, 400000 reach {fine}");
    assert!(fine - coarse > 1e-5, "the spike is not between the samples: {coarse} vs {fine}");
    for k in [(3, 3, 2, 2), (1, 1, 1, 1)] {
        assert_eq!(compare(&format!("spike {k:?}"), &base, "F2.P", k), Outcome::Same, "{k:?}");
        let mut feats = base.clone();
        feats.push(format!(r#"{{"type":"freeform","id":"FX","faces":["F2.P"],"degreeU":{},"degreeV":{},"spansU":{},"spansV":{},"edits":[]}}"#, k.0, k.1, k.2, k.3));
        let after = regen_all(&feats);
        assert!(after.errors.is_empty(), "{:?}", after.errors);
        let (b, f) = face(&after, "F2.P");
        let s = &b.face(f).surface;
        let mut worst = 0.0f64;
        for e in b.face_edges(f) {
            let ed = b.edge(e);
            for m in 0..=20000 {
                let p = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * m as f64 / 20000.0);
                let (u, v) = s.closest_param(p);
                worst = worst.max(s.eval(u, v).dist(p));
            }
        }
        assert!(worst <= 1e-6, "{k:?}: an edge is {worst:e} off the rebuilt face");
    }
}
