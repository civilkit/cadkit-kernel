//! Tangent handles on sketch splines (`tangents: [{p, d: [dx, dy]}]`, book/src/format/sketches.md "Spline tangent
//! handles"): no handles keeps the natural spline bit for bit; a handle is met exactly (checked here by finite
//! differences of the evaluated curve and by an independent Hermite construction); closed splines honour it, the seam
//! point included; bad entries are refused with a reason; `fitTangents` reports every fit point; an extrude and a
//! revolve of a clamped spline profile have the volume Green's theorem gives on the independent Hermite curve.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, RegenResult};
use ck_model::sketch::spline::{sketch_spline, tangent_slots, InterpSpline, SplineTangent};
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

fn run(features: &str, opts: RegenOpts) -> (RegenResult, Exec) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::parse(&src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &opts, &mut ex);
    (r, ex)
}

fn status_opts() -> RegenOpts {
    RegenOpts { sketch_status: true, ..Default::default() }
}

/// A sketch on the front plane with points `(id, x, y)` and the given entities / constraints JSON.
fn sketch(id: &str, pts: &[(&str, f64, f64)], ents: &str, cons: &str) -> String {
    let p: Vec<String> = pts.iter().map(|(i, x, y)| format!(r#"{{"id":"{i}","x":{x},"y":{y}}}"#)).collect();
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{ents}],"constraints":[{cons}]}}"#,
        p.join(",")
    )
}

fn tan_json(t: &[(&str, [f64; 2])]) -> String {
    let v: Vec<String> = t.iter().map(|(p, d)| format!(r#"{{"p":"{p}","d":[{},{}]}}"#, d[0], d[1])).collect();
    format!("[{}]", v.join(","))
}

/// One-sided second-order finite-difference derivative of `f` at `s` (`side` +1 right, -1 left).
fn fd(f: &dyn Fn(f64) -> [f64; 2], s: f64, side: f64, e: f64) -> [f64; 2] {
    let (a, b, c) = (f(s), f(s + side * e), f(s + 2.0 * side * e));
    [side * (-3.0 * a[0] + 4.0 * b[0] - c[0]) / (2.0 * e), side * (-3.0 * a[1] + 4.0 * b[1] - c[1]) / (2.0 * e)]
}

fn near(a: [f64; 2], b: [f64; 2], tol: f64) -> bool {
    (a[0] - b[0]).hypot(a[1] - b[1]) <= tol
}

fn slots(n: usize, set: &[(usize, [f64; 2])]) -> Vec<Option<[f64; 2]>> {
    let mut v = vec![None; n];
    for (i, d) in set {
        v[*i] = Some(*d);
    }
    v
}

/// Every fit point on the curve, and at each handle the finite-difference derivative from both available sides is `d`.
fn check_clamped(s: &InterpSpline, pts: &[[f64; 2]], t: &[Option<[f64; 2]>]) {
    let l = s.length();
    let ev = |x: f64| s.eval(if s.closed { x.rem_euclid(l) } else { x });
    for (u, p) in pts.iter().enumerate() {
        assert!(near(s.eval(s.knots[u]), *p, 1e-9), "point {u} missed: {:?} vs {p:?}", s.eval(s.knots[u]));
    }
    for (u, d) in t.iter().enumerate() {
        let Some(d) = d else { continue };
        let k = s.knots[u];
        let e = 1e-5 * l;
        if s.closed || u + 1 < pts.len() {
            let r = fd(&ev, k, 1.0, e);
            assert!(near(r, *d, 1e-6 * (1.0 + d[0].hypot(d[1]))), "point {u} right derivative {r:?} vs {d:?}");
        }
        if s.closed || u > 0 {
            let lft = fd(&ev, if u == 0 { l } else { k }, -1.0, e);
            assert!(near(lft, *d, 1e-6 * (1.0 + d[0].hypot(d[1]))), "point {u} left derivative {lft:?} vs {d:?}");
        }
    }
}

#[test]
fn no_handles_is_the_natural_spline_bit_for_bit() {
    let pts = [[0.0, 0.0], [10.0, 5.0], [20.0, 0.0], [30.0, 4.0], [33.0, 12.0]];
    for closed in [false, true] {
        let a = InterpSpline::new(&pts, closed).unwrap();
        let b = InterpSpline::with_tangents(&pts, closed, &vec![None; pts.len()]).unwrap().unwrap();
        assert!(b.m_end.is_none() && b.tangents.is_empty());
        for k in 0..2 {
            assert_eq!(a.m[k].iter().map(|v| v.to_bits()).collect::<Vec<_>>(), b.m[k].iter().map(|v| v.to_bits()).collect::<Vec<_>>());
        }
        for i in 0..=50 {
            let t = a.length() * i as f64 / 50.0;
            assert_eq!(a.eval(t).map(f64::to_bits), b.eval(t).map(f64::to_bits));
        }
    }
    // the regen reply: no `fitTangents` without sketchStatus, and an empty `tangents` gives the same profiles
    let p = [("p0", 0.0, 0.0), ("p1", 10.0, 8.0), ("p2", 20.0, 0.0)];
    let ents = |extra: &str| format!(r#"{{"type":"spline","id":"e1","pts":["p0","p1","p2"]{extra}}},{{"type":"line","id":"e2","p1":"p2","p2":"p0"}}"#);
    let (r0, _) = run(&sketch("S1", &p, &ents(""), ""), RegenOpts::default());
    let (r1, _) = run(&sketch("S1", &p, &ents(r#","tangents":[]"#), ""), RegenOpts::default());
    let j0 = ck_json::to_string(&r0.to_json());
    assert!(!j0.contains("fitTangents"), "{j0}");
    assert_eq!(ck_json::to_string(&r0.sketches[0].profiles.to_json()), ck_json::to_string(&r1.sketches[0].profiles.to_json()));
}

#[test]
fn open_clamped_meets_the_handles() {
    let pts = [[0.0, 0.0], [10.0, 5.0], [20.0, 0.0], [30.0, 4.0]];
    // start, an interior point, the end
    for set in [vec![(0, [0.0, 1.0])], vec![(1, [1.0, -0.5])], vec![(3, [0.2, 2.0])], vec![(0, [1.0, 1.0]), (2, [0.0, -1.0]), (3, [1.0, 0.0])]] {
        let t = slots(pts.len(), &set);
        let s = InterpSpline::with_tangents(&pts, false, &t).unwrap().unwrap();
        check_clamped(&s, &pts, &t);
        // an open end without a handle keeps zero curvature
        for (end, knot) in [(0usize, 0.0), (pts.len() - 1, s.length())] {
            if t[end].is_none() {
                let c = s.at(knot, 2);
                assert!(c[0].abs() < 1e-9 && c[1].abs() < 1e-9, "end {end} curvature {c:?}");
            }
        }
    }
    // two points, both clamped: one cubic span, the Hermite curve
    let t = slots(2, &[(0, [0.0, 1.0]), (1, [1.0, 0.0])]);
    let s = InterpSpline::with_tangents(&[[0.0, 0.0], [10.0, 10.0]], false, &t).unwrap().unwrap();
    check_clamped(&s, &[[0.0, 0.0], [10.0, 10.0]], &t);
}

#[test]
fn closed_clamped_and_the_seam_point() {
    let pts = [[20.0, 0.0], [0.0, 15.0], [-20.0, 0.0], [0.0, -15.0], [12.0, -11.0]];
    // the seam point alone, an interior point alone, the seam and its neighbour
    for set in [vec![(0, [0.0, 1.5])], vec![(2, [0.0, -1.0])], vec![(0, [-0.3, 1.0]), (1, [-1.0, 0.0])]] {
        let t = slots(pts.len(), &set);
        let s = InterpSpline::with_tangents(&pts, true, &t).unwrap().unwrap();
        assert!(s.closed);
        check_clamped(&s, &pts, &t);
        // a point without a handle stays C2: the second derivative agrees from both sides
        for u in 0..pts.len() {
            if t[u].is_some() {
                continue;
            }
            let k = s.knots[u];
            let l = s.length();
            let r = s.at(k, 2);
            let lft = s.at(if u == 0 { l } else { k } - 1e-12 * l, 2);
            assert!(near(r, lft, 1e-6 * (1.0 + r[0].hypot(r[1]))), "point {u}: {r:?} vs {lft:?}");
        }
    }
    // a closed loop drawn back to its start: the repeated first point id takes the handle once
    let ids: Vec<String> = ["a", "b", "c", "a"].iter().map(|s| s.to_string()).collect();
    let xy = |id: &str| match id {
        "a" => Some([10.0, 0.0]),
        "b" => Some([0.0, 10.0]),
        "c" => Some([-10.0, 0.0]),
        _ => None,
    };
    let tg = [SplineTangent { p: "a".into(), d: Some([0.0, 1.0]) }];
    let s = sketch_spline(&ids, true, &tg, xy).unwrap().unwrap();
    assert_eq!(s.p.len(), 3);
    check_clamped(&s, &[[10.0, 0.0], [0.0, 10.0], [-10.0, 0.0]], &[Some([0.0, 1.0]), None, None]);
}

fn regen_error(features: &str) -> (String, String) {
    let (r, _) = run(features, RegenOpts::default());
    let e = r.errors.iter().find(|e| e.feature == "S1").unwrap_or_else(|| panic!("no error: {:?}", r.errors));
    let detail = e.error.params.iter().find(|(k, _)| k == "detail").and_then(|(_, v)| v.as_str()).unwrap_or("").to_string();
    (e.error.code.clone(), detail)
}

#[test]
fn bad_entries_are_refused_with_a_reason() {
    let p = [("p0", 0.0, 0.0), ("p1", 10.0, 8.0), ("p2", 20.0, 0.0), ("q", 5.0, -5.0)];
    let with = |t: &str| {
        sketch(
            "S1",
            &p,
            &format!(r#"{{"type":"spline","id":"e1","pts":["p0","p1","p2"],"tangents":{t}}},{{"type":"line","id":"e2","p1":"p2","p2":"p0"}}"#),
            "",
        )
    };
    for (t, code, words) in [
        (tan_json(&[("q", [1.0, 0.0])]), "splineTangentBad", "not a fit point"),
        (tan_json(&[("nope", [1.0, 0.0])]), "splineTangentBad", "not a fit point"),
        (tan_json(&[("p1", [1.0, 0.0]), ("p1", [1.0, 0.0])]), "splineTangentBad", "twice"),
        (tan_json(&[("p1", [0.0, 0.0])]), "splineTangentBad", "zero direction"),
        (r#"[{"p":"p1","d":["a",1]}]"#.to_string(), "splineTangentBad", "no direction"),
        (r#"[{"p":"p1"}]"#.to_string(), "splineTangentBad", "no direction"),
        (r#"[{"d":[1,0]}]"#.to_string(), "splineTangentBad", "no fit point id"),
    ] {
        let (c, d) = regen_error(&with(&t));
        assert_eq!(c, code, "{t}: {d}");
        assert!(d.contains(words), "{t}: {d}");
    }
    // non-finite (JSON has no infinity; the check is in the slot builder)
    let ids: Vec<String> = vec!["a".into(), "b".into()];
    let e = tangent_slots(&ids, &[SplineTangent { p: "a".into(), d: Some([f64::INFINITY, 0.0]) }]).unwrap_err();
    assert!(e.contains("non-finite"), "{e}");
    let e = tangent_slots(&ids, &[SplineTangent { p: "b".into(), d: Some([f64::NAN, 1.0]) }]).unwrap_err();
    assert!(e.contains("non-finite"), "{e}");
    // two coincident fit points with different handles
    let pc = [("p0", 0.0, 0.0), ("p1", 10.0, 8.0), ("p1b", 10.0, 8.0), ("p2", 20.0, 0.0)];
    let sk = sketch(
        "S1",
        &pc,
        &format!(
            r#"{{"type":"spline","id":"e1","pts":["p0","p1","p1b","p2"],"tangents":{}}},{{"type":"line","id":"e2","p1":"p2","p2":"p0"}}"#,
            tan_json(&[("p1", [1.0, 0.0]), ("p1b", [0.0, 1.0])])
        ),
        "",
    );
    let (c, d) = regen_error(&sk);
    assert_eq!(c, "splineTangentCheck", "{d}");
    assert!(d.contains("coincident fit points"), "{d}");
    // sketchAnalyze names the spline
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, with(&tan_json(&[("q", [1.0, 0.0])])))).unwrap();
    let Some(ck_model::features::FeatureKind::Sketch(s)) = part.features.first().map(|f| &f.kind) else { panic!("sketch") };
    let a = ck_model::sketch::analyze::analyze(s, ck_model::sketch::analyze::NEAR_TOL, ck_model::sketch::analyze::TINY);
    assert!(a.findings.iter().any(|f| f.kind == "splineTangent" && f.entities == vec!["e1".to_string()]), "{:?}", a.findings);
}

fn fit_tangents_of(r: &RegenResult, sk: &str, id: &str) -> Option<Vec<[f64; 2]>> {
    let s = r.sketches.iter().find(|s| s.id == sk).unwrap();
    s.fit_tangents.iter().find(|(i, _)| i == id).unwrap().1.clone()
}

#[test]
fn fit_tangents_for_natural_and_clamped_points() {
    let p = [("p0", 0.0, 0.0), ("p1", 10.0, 6.0), ("p2", 20.0, -2.0), ("p3", 30.0, 3.0)];
    let xy: Vec<[f64; 2]> = p.iter().map(|q| [q.1, q.2]).collect();
    let ents = |t: &str| format!(r#"{{"type":"spline","id":"e1","pts":["p0","p1","p2","p3"]{t}}}"#);
    // natural spline: every entry is the curve's own derivative (finite differences of the evaluated natural spline)
    let (r, _) = run(&sketch("S1", &p, &ents(""), ""), status_opts());
    let ft = fit_tangents_of(&r, "S1", "e1").unwrap();
    let nat = InterpSpline::new(&xy, false).unwrap();
    let ev = |s: f64| nat.eval(s);
    assert_eq!(ft.len(), 4);
    for (u, d) in ft.iter().enumerate() {
        let side = if u + 1 < xy.len() { 1.0 } else { -1.0 };
        let want = fd(&ev, nat.knots[u], side, 1e-5 * nat.length());
        assert!(near(*d, want, 1e-6), "natural point {u}: {d:?} vs {want:?}");
    }
    let j = ck_json::to_string(&r.to_json());
    assert!(j.contains(r#""fitTangents":{"e1":[["#), "{j}");
    // one handle on p1: p1 reports exactly d, the others the curve's derivative
    let d1 = [0.8, -0.9];
    let (r, _) = run(&sketch("S1", &p, &ents(&format!(r#","tangents":{}"#, tan_json(&[("p1", d1)]))), ""), status_opts());
    assert!(r.errors.is_empty(), "{:?}", r.errors.iter().map(|e| e.error.code.clone()).collect::<Vec<_>>());
    let ft = fit_tangents_of(&r, "S1", "e1").unwrap();
    assert_eq!(ft[1], d1);
    let cl = InterpSpline::with_tangents(&xy, false, &slots(4, &[(1, d1)])).unwrap().unwrap();
    let ev = |s: f64| cl.eval(s);
    for u in [0usize, 2, 3] {
        let side = if u + 1 < xy.len() { 1.0 } else { -1.0 };
        let want = fd(&ev, cl.knots[u], side, 1e-5 * cl.length());
        assert!(near(ft[u], want, 1e-6), "point {u}: {:?} vs {want:?}", ft[u]);
    }
    // a spline that does not build reports null
    let (r, _) = run(&sketch("S1", &[("p0", 0.0, 0.0)], r#"{"type":"spline","id":"e1","pts":["p0","p0"]}"#, ""), status_opts());
    assert!(fit_tangents_of(&r, "S1", "e1").is_none());
}

#[test]
fn a_handle_survives_a_re_solve_unchanged() {
    let p = [("p0", 0.0, 0.0), ("p1", 10.0, 6.0), ("p2", 20.0, -2.0)];
    let t = tan_json(&[("p1", [2.0, 0.5])]);
    let ents = format!(r#"{{"type":"spline","id":"e1","pts":["p0","p1","p2"],"tangents":{t}}}"#);
    let cons = r#"{"type":"fix","id":"k0","refs":["p0"],"value":[0,0]},{"type":"distance","id":"k1","refs":["p0","p2"],"value":35}"#;
    let (r, _) = run(&sketch("S1", &p, &ents, cons), RegenOpts { solve_sketches: true, sketch_status: true, ..Default::default() });
    assert!(r.errors.is_empty(), "{:?}", r.errors.iter().map(|e| e.error.code.clone()).collect::<Vec<_>>());
    let s = &r.sketches[0];
    let (a, b) = (s.sketch.point("p0").unwrap(), s.sketch.point("p2").unwrap());
    assert!(((b.x - a.x).hypot(b.y - a.y) - 35.0).abs() < 1e-6, "the solve did not move p2");
    let echo = s.sketch.to_json();
    let e = &echo.get("entities").unwrap().as_arr().unwrap()[0];
    assert_eq!(ck_json::to_string(e.get("tangents").unwrap()), t);
    assert_eq!(fit_tangents_of(&r, "S1", "e1").unwrap()[1], [2.0, 0.5]);
}

/// The cubic Hermite span from `a` to `b` with end derivatives `da`, `db` (with respect to the chord-length parameter):
/// the clamped spline's span when both its ends carry handles. Returns point and derivative w.r.t. `t` in [0, 1].
fn hermite(a: [f64; 2], b: [f64; 2], da: [f64; 2], db: [f64; 2], t: f64) -> ([f64; 2], [f64; 2]) {
    let h = (b[0] - a[0]).hypot(b[1] - a[1]);
    let (t2, t3) = (t * t, t * t * t);
    let (h00, h10, h01, h11) = (2.0 * t3 - 3.0 * t2 + 1.0, t3 - 2.0 * t2 + t, -2.0 * t3 + 3.0 * t2, t3 - t2);
    let (g00, g10, g01, g11) = (6.0 * t2 - 6.0 * t, 3.0 * t2 - 4.0 * t + 1.0, -6.0 * t2 + 6.0 * t, 3.0 * t2 - 2.0 * t);
    let p = |k: usize| h00 * a[k] + h10 * h * da[k] + h01 * b[k] + h11 * h * db[k];
    let d = |k: usize| g00 * a[k] + g10 * h * da[k] + g01 * b[k] + g11 * h * db[k];
    ([p(0), p(1)], [d(0), d(1)])
}

/// Green's theorem along Hermite spans (every point clamped): `[∮ ½(x dy − y dx), ∮ ½ x² dy]` = area and ∫x dA,
/// exact (6-point Gauss-Legendre is exact for these degree ≤ 8 integrands).
fn green_hermite(pts: &[[f64; 2]], d: &[[f64; 2]], closed: bool) -> [f64; 2] {
    const GL6: [(f64, f64); 6] = [
        (-0.932_469_514_203_152, 0.1713244923791704),
        (-0.6612093864662645, 0.3607615730481386),
        (-0.2386191860831969, 0.467_913_934_572_691),
        (0.2386191860831969, 0.467_913_934_572_691),
        (0.6612093864662645, 0.3607615730481386),
        (0.932_469_514_203_152, 0.1713244923791704),
    ];
    let n = pts.len();
    let spans = if closed { n } else { n - 1 };
    let mut acc = [0.0; 2];
    for i in 0..spans {
        let j = (i + 1) % n;
        for &(x, w) in GL6.iter() {
            let (p, dp) = hermite(pts[i], pts[j], d[i], d[j], 0.5 + 0.5 * x);
            let w = 0.5 * w;
            acc[0] += w * 0.5 * (p[0] * dp[1] - p[1] * dp[0]);
            acc[1] += w * 0.5 * p[0] * p[0] * dp[1];
        }
    }
    acc
}

#[test]
fn extrude_of_a_closed_clamped_spline_has_the_hermite_volume() {
    let p = [("p0", 20.0, 0.0), ("p1", 0.0, 15.0), ("p2", -20.0, 0.0), ("p3", 0.0, -15.0)];
    let d = [[0.0, 1.4], [-1.3, 0.2], [0.1, -1.2], [1.5, 0.0]];
    let t = tan_json(&[("p0", d[0]), ("p1", d[1]), ("p2", d[2]), ("p3", d[3])]);
    let depth = 7.0;
    let feats = format!(
        r#"{},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":{depth}}}"#,
        sketch("S1", &p, &format!(r#"{{"type":"spline","id":"e1","pts":["p0","p1","p2","p3"],"closed":true,"tangents":{t}}}"#), "")
    );
    let (r, ex) = run(&feats, RegenOpts::default());
    assert!(r.errors.is_empty(), "{:?}", r.errors.iter().map(|e| e.error.code.clone()).collect::<Vec<_>>());
    let body = ex.0.body.clone().unwrap();
    let mp = ck_topo::mass::mass_props(&body);
    let xy: Vec<[f64; 2]> = p.iter().map(|q| [q.1, q.2]).collect();
    let want = green_hermite(&xy, &d, true)[0].abs() * depth;
    let rel = (mp.volume - want).abs() / want;
    eprintln!("extrude volume {} Hermite {} rel {rel:.2e}", mp.volume, want);
    assert!(rel < 1e-6, "volume {} vs {want} ({rel:.2e})", mp.volume);
    // the natural spline through the same points encloses a different area: the handles reached the solid
    let nat = InterpSpline::new(&xy, true).unwrap();
    let mut a = 0.0;
    let n = 4000;
    for i in 0..n {
        let (s0, s1) = (nat.length() * i as f64 / n as f64, nat.length() * (i + 1) as f64 / n as f64);
        let (q0, q1) = (nat.eval(s0), nat.eval(s1));
        a += 0.5 * (q0[0] * q1[1] - q1[0] * q0[1]);
    }
    assert!((a.abs() * depth - want).abs() > 1e-3 * want, "natural {} vs clamped {want}", a.abs() * depth);
}

#[test]
fn revolve_of_an_open_clamped_spline_has_the_pappus_volume() {
    // spline from the axis out and back to it, closed by a line on the axis
    let p = [("a", 0.0, 0.0), ("b", 8.0, 5.0), ("c", 6.0, 12.0), ("d", 0.0, 16.0), ("x0", 0.0, -2.0), ("x1", 0.0, 20.0)];
    let d = [[1.0, 0.1], [0.3, 1.0], [-0.6, 0.8], [-1.0, 0.2]];
    let t = tan_json(&[("a", d[0]), ("b", d[1]), ("c", d[2]), ("d", d[3])]);
    let ents = format!(
        r#"{{"type":"spline","id":"e1","pts":["a","b","c","d"],"tangents":{t}}},{{"type":"line","id":"e2","p1":"d","p2":"a"}},{{"type":"line","id":"ax","p1":"x0","p2":"x1","construction":true}}"#
    );
    let feats = format!(r#"{},{{"type":"revolve","id":"R1","op":"add","sketch":"S1","axis":"ax","angle":360}}"#, sketch("S1", &p, &ents, ""));
    let (r, ex) = run(&feats, RegenOpts::default());
    assert!(r.errors.is_empty(), "{:?}", r.errors.iter().map(|e| e.error.code.clone()).collect::<Vec<_>>());
    let body = ex.0.body.clone().unwrap();
    let mp = ck_topo::mass::mass_props(&body);
    let xy: Vec<[f64; 2]> = p[..4].iter().map(|q| [q.1, q.2]).collect();
    // ∫x dA over the region (the closing line lies on x = 0 and adds nothing); Pappus: V = 2π ∫x dA
    let want = 2.0 * PI * green_hermite(&xy, &d, false)[1].abs();
    let rel = (mp.volume - want).abs() / want;
    eprintln!("revolve volume {} Pappus {} rel {rel:.2e}", mp.volume, want);
    assert!(rel < 1e-6, "volume {} vs {want} ({rel:.2e})", mp.volume);
}
