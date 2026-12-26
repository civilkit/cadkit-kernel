//! Variable fillets: the gaps of the inventory of 2026-12-16 and the cases that already build, on small synthetic bodies.
//!
//! * Every variable fillet is checked independently where it is built: its volume against the section integral of its
//!   law, cut down at the ends (end faces square or oblique, flush ends on a plate), at the mitre planes of a corner,
//!   and over the rounded part of a partial edge; a corner of three rounds against the material its ball patch takes
//!   off. Where that reference cannot describe the body (an edge that ends on an earlier round), the fillet is refused
//!   by name instead of coming back unchecked.
//! * The contact lines are followed along the whole edge, so a face that narrows between two radius stations refuses
//!   the round as too large, with or without an offset.
//! * A law that is one radius everywhere on a curved edge builds the constant round there; a varying one on a curved
//!   edge is refused with an action that fits (a constant radius), not "select fewer edges".
//! * `variableRadiusMismatch` carries a cause and an action on the wire.
//!
//! Closed forms: a 90 degree round's section is `k90 r^2`, `k90 = 1 - pi/4`, its centroid `c90 r` from each leg,
//! `c90 = (10 - 3 pi) / (3 (4 - pi))`. A linear law a -> b over a length L removes `k90 L (a^2 + ab + b^2) / 3`; the smooth
//! law `a + (b - a)(3s^2 - 2s^3)` removes `k90 L (a^2 + a (b - a) + (b - a)^2 13 / 35)`.
use ck_geom::Vec3;
use ck_model::features::Brep;
use ck_model::messages::Sev;
use ck_model::regen::{self, FeatureError, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

const K90: f64 = 1.0 - std::f64::consts::FRAC_PI_4;

struct Exec(Brep);
impl regen::FeatureExec for Exec {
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

struct Run {
    errs: Vec<(String, FeatureError)>,
    warns: Vec<String>,
    body: Option<Body>,
}

impl Run {
    fn vol(&self) -> f64 {
        self.body.as_ref().map_or(0.0, |b| ck_topo::mass::mass_props(b).volume)
    }

    /// Built without errors or warnings, valid: the volume.
    fn ok(&self, what: &str) -> f64 {
        assert!(self.errs.is_empty() && self.warns.is_empty(), "{what}: {:?} {:?}", self.errs.iter().map(|e| e.1.describe()).collect::<Vec<_>>(), self.warns);
        let b = self.body.as_ref().expect("body");
        let issues = ck_check::validate(b, 1e-6);
        assert!(issues.is_empty(), "{what}: {:?}", issues.iter().map(|i| i.code).collect::<Vec<_>>());
        self.vol()
    }

    /// Built without errors, valid, warnings only of the codes in `allowed` (a mitred corner of rounds that meet at an
    /// angle is reported as not tangent): the volume.
    fn ok_with(&self, what: &str, allowed: &[&str]) -> f64 {
        assert!(self.errs.is_empty(), "{what}: {:?}", self.errs.iter().map(|e| e.1.describe()).collect::<Vec<_>>());
        assert!(self.warns.iter().all(|w| allowed.iter().any(|a| w.contains(&format!(":{a}")))), "{what}: {:?}", self.warns);
        let b = self.body.as_ref().expect("body");
        let issues = ck_check::validate(b, 1e-6);
        assert!(issues.is_empty(), "{what}: {:?}", issues.iter().map(|i| i.code).collect::<Vec<_>>());
        self.vol()
    }

    /// The one error of feature `id`: its code, its text (`describe`) and the wire's cause and action.
    fn refused(&self, id: &str, what: &str) -> (String, String, String, String) {
        assert_eq!(self.errs.len(), 1, "{what}: {:?}", self.errs.iter().map(|e| e.1.describe()).collect::<Vec<_>>());
        let (f, e) = &self.errs[0];
        assert_eq!(f, id, "{what}");
        let p = e.wire_params(Sev::Error);
        let get = |k: &str| p.iter().find(|(n, _)| n == k).and_then(|(_, v)| v.as_str().map(String::from)).unwrap_or_default();
        (e.code.clone(), e.describe(), get("cause"), get("action"))
    }

    fn faces(&self) -> usize {
        self.body.as_ref().map_or(0, |b| b.num_faces())
    }
}

fn run(features: &[String]) -> Run {
    let src = format!(r#"{{"format":"ck-part","features":[{}]}}"#, features.join(","));
    let p = Part::parse(&src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&p, &RegenOpts::default(), &mut ex);
    Run {
        errs: r.errors.iter().map(|e| (e.feature.clone(), e.error.clone())).collect(),
        warns: r.warnings.iter().map(|e| format!("{}:{}", e.feature, e.error.describe())).collect(),
        body: ex.0.body.clone(),
    }
}

fn sketch(id: &str, plane: &str, pts: &[(f64, f64)]) -> String {
    let points: Vec<String> = pts.iter().enumerate().map(|(i, p)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, p.0, p.1)).collect();
    let lines: Vec<String> = (0..pts.len()).map(|i| format!(r#"{{"type":"line","p1":"p{i}","p2":"p{}","id":"e{}"}}"#, (i + 1) % pts.len(), i + 1)).collect();
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{}],"entities":[{}],"constraints":[]}}"#, points.join(","), lines.join(","))
}

const FRONT: &str = r#"{"kind":"std","id":"front"}"#;

/// The prism over `pts` (on the front plane), `h` tall: top `F2.C1`, the side over segment k `F2.S.e<k>`.
fn prism(pts: &[(f64, f64)], h: f64) -> Vec<String> {
    vec![sketch("F1", FRONT, pts), format!(r#"{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{h}}}"#)]
}

/// A box `[0, w] x [0, d] x [0, h]`: the top `F2.C1`, the front (y = 0) `F2.S.e1`, the right (x = w) `F2.S.e2`.
fn boxed(w: f64, d: f64, h: f64) -> Vec<String> {
    prism(&[(0.0, 0.0), (w, 0.0), (w, d), (0.0, d)], h)
}

fn with(mut base: Vec<String>, f: String) -> Vec<String> {
    base.push(f);
    base
}

/// The top front edge of a box of length `w`, picked near x = 0.
fn top_front(x: f64, h: f64) -> String {
    format!(r#"{{"faces":["F2.C1","F2.S.e1"],"at":[{x},0,{h}]}}"#)
}

fn var(id: &str, picks: &str, extra: &str) -> String {
    format!(r#"{{"type":"fillet","id":"{id}","filletType":"variable","edges":[{picks}],{extra}}}"#)
}

/// The removed volume of a 90 degree round whose radius runs linearly from `a` to `b` over `len`.
fn linear(len: f64, a: f64, b: f64) -> f64 {
    K90 * len * (a * a + a * b + b * b) / 3.0
}

/// The same for the smooth law.
fn smooth(len: f64, a: f64, b: f64) -> f64 {
    K90 * len * (a * a + a * (b - a) + (b - a) * (b - a) * 13.0 / 35.0)
}

/// The pick of an edge of `b` (a point at its middle): the first edge `which` accepts.
fn pick_edge(b: &Body, which: impl Fn(&Body, ck_topo::body::EdgeId) -> bool) -> String {
    let e = b.edge_ids().find(|&e| b.edge_faces(e).len() == 2 && which(b, e)).expect("edge");
    let fs = b.edge_faces(e);
    let ed = b.edge(e);
    let p = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
    format!(r#"{{"faces":["{}","{}"],"at":[{:.9},{:.9},{:.9}]}}"#, b.face_id_str(fs[0]), b.face_id_str(fs[1]), p.x, p.y, p.z)
}

/// A closed circular edge of radius `r` at height `z`.
fn circle_at(r: f64, z: f64) -> impl Fn(&Body, ck_topo::body::EdgeId) -> bool {
    move |b: &Body, e| {
        let ed = b.edge(e);
        (0..8).all(|i| {
            let p = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * i as f64 / 8.0);
            (p.z - z).abs() < 1e-6 && ((p.x * p.x + p.y * p.y).sqrt() - r).abs() < 1e-6
        })
    }
}

/// A one-radius law, written as linear, smooth and with an inner point, is the constant round: the same volume as the
/// constant fillet and the closed form `24000 - 9 * 40 * k90` = 23922.7434 (a constant law written as a curve once failed
/// elsewhere, and a graded constant law removed 5e-5 more than the constant round).
#[test]
fn constant_laws_are_the_constant_round() {
    let want = 24000.0 - 9.0 * 40.0 * K90;
    let base = boxed(40.0, 30.0, 20.0);
    let cst = run(&with(base.clone(), format!(r#"{{"type":"fillet","id":"F3","radius":3,"edges":[{}]}}"#, top_front(4.0, 20.0))));
    let vc = cst.ok("constant");
    assert!((vc - want).abs() < 1e-9 * want, "constant {vc} vs {want}");
    for (extra, band) in [
        (r#""radii":[3,3]"#, 1e-9),
        (r#""radii":[3,3],"radiusLaw":"smooth""#, 1e-7),
        (r#""radii":[3,3],"points":[{"at":0.5,"radius":3}]"#, 1e-7),
        (r#""radii":[3,3],"radiusLaw":"smooth","points":[{"at":0.5,"radius":3}]"#, 1e-7),
    ] {
        let r = run(&with(base.clone(), var("F3", &top_front(4.0, 20.0), extra)));
        let v = r.ok(extra);
        eprintln!("{extra}: {v:.9} (constant {vc:.9}, rel {:.2e})", (v - vc) / vc);
        assert!((v - vc).abs() < band * vc, "{extra}: {v} vs the constant round {vc}");
        assert_eq!(r.faces(), cst.faces(), "{extra}: face count");
    }
}

/// A linear law with a corner: 4 -> 2 -> 4 (a dip) and 2 -> 4 -> 2 (a peak) remove the same `2 k90 20 (16 + 8 + 4) / 3`
/// (V = 23919.8820); the loft's rails round the kink, so the band is 1e-3 of the removed volume. The peak given as the
/// feature's points and as the pick's points is the same body.
#[test]
fn kinked_linear_laws() {
    let want = 24000.0 - 2.0 * linear(20.0, 4.0, 2.0);
    assert!((want - 23919.8820).abs() < 1e-4);
    let base = boxed(40.0, 30.0, 20.0);
    for (extra, what) in [(r#""radii":[4,4],"points":[{"at":0.5,"radius":2}]"#, "dip"), (r#""radii":[2,2],"points":[{"at":0.5,"radius":4}]"#, "peak")] {
        let v = run(&with(base.clone(), var("F3", &top_front(4.0, 20.0), extra))).ok(what);
        eprintln!("{what}: {v:.6} vs {want:.6} (rel of the removed {:.2e})", (v - want) / (24000.0 - want));
        assert!((v - want).abs() < 1e-3 * (24000.0 - want), "{what}: {v} vs {want}");
    }
    let feature = run(&with(base.clone(), var("F3", &top_front(4.0, 20.0), r#""radii":[2,2],"points":[{"at":0.5,"radius":4}]"#)));
    let own = r#"{"faces":["F2.C1","F2.S.e1"],"at":[4,0,20],"points":[{"at":0.5,"radius":4}]}"#.to_string();
    let pick = run(&with(base, var("F3", &own, r#""radii":[2,2]"#)));
    let (a, b) = (feature.ok("feature points"), pick.ok("pick points"));
    assert!((a - b).abs() < 1e-9 * a, "feature points {a} vs pick points {b}");
    assert_eq!(feature.faces(), pick.faces());
}

/// The smooth law 6 -> 1 on a 20 mm cube's edge: 8000 - k90 20 (36 - 30 + 25 * 13 / 35) = 7934.39315, to 2e-5 of the
/// removed volume (a stepping trace that cuts straight across the law between its points was off by much more).
#[test]
fn smooth_law_on_a_cube() {
    let want = 8000.0 - smooth(20.0, 6.0, 1.0);
    assert!((want - 7934.39315).abs() < 1e-5, "{want}");
    for (picked, extra) in [(2.0, r#""radii":[6,1],"radiusLaw":"smooth""#), (18.0, r#""radii":[1,6],"radiusLaw":"smooth""#)] {
        let v = run(&with(boxed(20.0, 20.0, 20.0), var("F3", &top_front(picked, 20.0), extra))).ok(extra);
        eprintln!("{extra}: {v:.6} vs {want:.6}");
        assert!((v - want).abs() < 2e-5 * (8000.0 - want), "{extra}: {v} vs {want}");
    }
}

/// A radius that evaluates to infinity or NaN through an expression is refused with the field it is in (a failed law
/// evaluation was once ignored and an uninitialised radius used), and the box is left as it was.
#[test]
fn radii_that_do_not_evaluate_are_refused_by_field() {
    let base = boxed(40.0, 30.0, 20.0);
    let cases = [
        (r#"{"faces":["F2.C1","F2.S.e1"],"at":[4,0,20],"radii":["=1/0",3]}"#.to_string(), r#""radii":[1,3]"#, "radii"),
        (r#"{"faces":["F2.C1","F2.S.e1"],"at":[4,0,20],"radii":["=0/0",3]}"#.to_string(), r#""radii":[1,3]"#, "radii"),
        (top_front(4.0, 20.0), r#""radii":[1,3],"points":[{"at":0.5,"radius":"=0/0"}]"#, "points"),
    ];
    for (picks, extra, field) in cases {
        let r = run(&with(base.clone(), var("F3", &picks, extra)));
        let (code, text, _, _) = r.refused("F3", &picks);
        assert_eq!(code, "invalidValue", "{picks}: {text}");
        assert!(text.contains(field) && text.contains("detail"), "{picks}: {text}");
        assert!((r.vol() - 24000.0).abs() < 1e-6, "{picks}: the box is left as it was");
    }
}

/// A prism whose top narrows to 6 mm in the middle of the rounded edge (20 mm at the ends): a constant 8 fits at the
/// ends, where the law's stations are, and not in the middle. Refused as too large, naming where, with and without
/// an offset (with the offset the old volume check did not run and the body came back unchecked).
#[test]
fn a_face_that_narrows_between_stations_is_too_large() {
    let base = prism(&[(0.0, 0.0), (40.0, 0.0), (40.0, 20.0), (20.0, 6.0), (0.0, 20.0)], 15.0);
    let bare = run(&base).ok("prism");
    for extra in [r#""radii":[8,8]"#, r#""radii":[8,8],"startOffset":1"#, r#""radii":[8,8],"radiusLaw":"smooth","points":[{"at":0.9,"radius":8}]"#] {
        let r = run(&with(base.clone(), var("F3", &top_front(4.0, 15.0), extra)));
        let (code, text, cause, _) = r.refused("F3", extra);
        assert_eq!(code, "blendTooLarge", "{extra}: {text}");
        assert!(text.contains("narrower"), "{extra}: {text}");
        assert!(!cause.is_empty(), "{extra}: no cause");
        assert!((r.vol() - bare).abs() < 1e-6, "{extra}: the prism is left as it was");
    }
    // a size that fits the narrow middle builds, and is checked
    let v = run(&with(base, var("F3", &top_front(4.0, 15.0), r#""radii":[5,5]"#))).ok("5");
    assert!((bare - v - linear(40.0, 5.0, 5.0)).abs() < 1e-7 * bare, "{v}");
}

/// Partial edges (offsets): the round runs over [5, 35] of the 40 mm edge and its volume is the section integral there,
/// now checked: [3, 3] removes 30 * 9 k90, [1, 3] (the law over the whole edge) `k90 * 20 (2.75^3 - 1.25^3) / 3`.
#[test]
fn partial_edges_match_the_closed_form() {
    let base = boxed(40.0, 30.0, 20.0);
    for (extra, removed) in [
        (r#""radii":[3,3],"startOffset":5,"endOffset":5"#, 30.0 * 9.0 * K90),
        (r#""radii":[1,3],"startOffset":5,"endOffset":5"#, K90 * 20.0 * (2.75f64.powi(3) - 1.25f64.powi(3)) / 3.0),
        (r#""radii":[1,3],"startOffset":5"#, K90 * 20.0 * (3.0f64.powi(3) - 1.25f64.powi(3)) / 3.0),
    ] {
        let v = run(&with(base.clone(), var("F3", &top_front(4.0, 20.0), extra))).ok(extra);
        eprintln!("{extra}: removed {:.9} vs {removed:.9}", 24000.0 - v);
        assert!((24000.0 - v - removed).abs() < 1e-7 * 24000.0, "{extra}: removed {} vs {removed}", 24000.0 - v);
    }
}

/// Area of the 90 degree round's section of radius `r` (the corner square less the quarter disc) on the side `y <= ymax` of
/// one leg, `y` measured from the other leg (the part a mitre leaves to a round near the corner).
fn section_below(r: f64, ymax: f64) -> f64 {
    if ymax <= 0.0 {
        return 0.0;
    }
    if ymax >= r {
        return K90 * r * r;
    }
    let g = |x: f64| 0.5 * (x * (r * r - x * x).max(0.0).sqrt() + r * r * (x / r).clamp(-1.0, 1.0).asin());
    r * ymax - (g(r) - g(r - ymax))
}

/// Simpson's rule over `[a, b]` with `n` (even) panels.
fn simpson(f: &dyn Fn(f64) -> f64, a: f64, b: f64, n: usize) -> f64 {
    let h = (b - a) / n as f64;
    (0..=n).map(|i| f(a + h * i as f64) * if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 }).sum::<f64>() * h / 3.0
}

/// The material a round of the law `r(a)` (`a` the distance from the corner) on an edge of length `len` takes off when a
/// mitre at the corner leaves it the side `y <= a tan(theta / 2)` of its section (two edges `theta` apart in a face, walls
/// square to it): the integral of `section_below`, split where the clip reaches the full section.
fn mitred(len: f64, r: &dyn Fn(f64) -> f64, theta: f64) -> f64 {
    let k = (0.5 * theta).tan();
    let f = |a: f64| section_below(r(a), a * k);
    // (the clip reaches the whole section where a k = r(a): found by bisection)
    let (mut lo, mut hi) = (0.0, len);
    if hi * k < r(hi) {
        return simpson(&f, 0.0, len, 20000);
    }
    for _ in 0..200 {
        let m = 0.5 * (lo + hi);
        if m * k < r(m) {
            lo = m;
        } else {
            hi = m;
        }
    }
    simpson(&f, 0.0, lo, 20000) + simpson(&f, lo, len, 20000)
}

/// The first moment of the 90 degree round's section about one leg, `r^3 (5/6 - pi/4)` (= `k90 r^2 c90 r`).
fn moment(r: f64) -> f64 {
    r * r * r * (5.0 / 6.0 - std::f64::consts::FRAC_PI_4)
}

/// Two rounds of one radius at a corner of the top face with vertical walls (square, 120 and 60 degrees), through the
/// variable builder ([r, r (1 + 1e-9)]): the mitre plane between them is where their surfaces meet (the corner is its own
/// mirror image in it), so the removed volume is, to 1e-6 of it, `k90 r^2 (L1 + L2) - 2 M / tan(theta / 2)` with `M` the
/// section's moment about a leg, plus or less `M tan 30` where the far end of the slanted edge leans (the back wall).
/// (The acute corner: the constant fillet's builder removes 48.204 / 104.745, about 4.5% / 7% less; the closed form is
/// the variable builder's 50.397 / 112.149.)
/// Then the corpus case `var_corner2` ([3, 1] on edges 40 and 20 long, so the two laws differ off the corner): the rounds
/// end in the mitre plane with a step between their sections (the convention of a variable corner, `cornerNotTangent`;
/// OCCT blends a patch there and removes 1.775 more, 3.2% of the removed volume, within the corpus's 5e-4 band): the
/// body is the mitre's to 1e-6 of the removed volume, against the integral of the clipped sections computed here.
/// Three edges at the corner end in the ball patch: [3, 3 (1 + 1e-9)] on a 30 mm cube is `3 k90 r^2 (L - r) + r^3 (1 -
/// pi / 6)` removed (OCCT 26830.6924), to 1e-6 of it; [3, 1] on the box keeps the corpus's band.
#[test]
fn corner_rounds_are_checked() {
    let h = 17.320508075688775;
    for (name, pts, theta, lb, far) in [
        ("square", vec![(0.0, 0.0), (40.0, 0.0), (40.0, 20.0), (0.0, 20.0)], 90.0f64, 20.0, 0.0),
        ("obtuse", vec![(0.0, 0.0), (40.0, 0.0), (50.0, h), (0.0, h)], 120.0, 20.0, -1.0),
        ("acute", vec![(0.0, 0.0), (40.0, 0.0), (30.0, h), (0.0, h)], 60.0, 20.0, 1.0),
    ] {
        let base = prism(&pts, 10.0);
        let v0 = run(&base).ok(name);
        // the top's edges at (40, 0): along y = 0 and the side to the next outline point
        let d = Vec3::new(pts[2].0 - 40.0, pts[2].1, 0.0).normalize();
        let x = r#"{"faces":["F2.C1","F2.S.e1"],"at":[38,0,10]}"#.to_string();
        let y = format!(r#"{{"faces":["F2.C1","F2.S.e2"],"at":[{},{},10]}}"#, 40.0 + 2.0 * d.x, 2.0 * d.y);
        for r in [2.0, 3.0] {
            let v = run(&with(base.clone(), var("F3", &format!("{x},{y}"), &format!(r#""radii":[{r},{}]"#, r * (1.0 + 1e-9))))).ok_with(name, &["cornerNotTangent"]);
            let t = (0.5 * theta.to_radians()).tan();
            let want = K90 * r * r * (40.0 + lb) - 2.0 * moment(r) / t + far * moment(r) * 30f64.to_radians().tan();
            eprintln!("{name} r {r}: removed {:.9} vs {want:.9} (rel {:.2e})", v0 - v, (v0 - v - want) / want);
            assert!((v0 - v - want).abs() < 1e-6 * want, "{name} r {r}: removed {} vs {want}", v0 - v);
        }
    }
    let base = boxed(40.0, 20.0, 10.0);
    let x = r#"{"faces":["F2.C1","F2.S.e1"],"at":[38,0,10]}"#;
    let y = r#"{"faces":["F2.C1","F2.S.e2"],"at":[40,2,10]}"#;
    let z = r#"{"faces":["F2.S.e1","F2.S.e2"],"at":[40,0,8]}"#;
    let two = run(&with(base.clone(), var("F3", &format!("{x},{y}"), r#""radii":[3,1]"#))).ok_with("two", &["cornerNotTangent"]);
    let want = mitred(40.0, &|a| 3.0 - 2.0 * a / 40.0, std::f64::consts::FRAC_PI_2) + mitred(20.0, &|a| 3.0 - 2.0 * a / 20.0, std::f64::consts::FRAC_PI_2);
    eprintln!("var_corner2: removed {:.9} vs the mitre's {want:.9} (OCCT {:.9})", 8000.0 - two, 8000.0 - 7944.8780415);
    assert!((8000.0 - two - want).abs() < 1e-6 * want, "two: removed {} vs {want}", 8000.0 - two);
    assert!((two - 7944.8780415).abs() < 5e-4 * 7944.878, "two: {two}");
    let three = run(&with(base.clone(), var("F3", &format!("{x},{y},{z}"), r#""radii":[3,1]"#)));
    let v3 = three.ok_with("three", &["cornerNotTangent"]);
    assert!((v3 - 7934.4619).abs() < 5e-4 * 7934.4619, "three: {v3}");
    assert!(three.body.as_ref().unwrap().face_ids().any(|f| three.body.as_ref().unwrap().face_id_str(f) == "F3.V0"), "the sphere patch");
    for extra in [r#""radii":[3,1],"points":[{"at":0.5,"radius":2.5}],"radiusLaw":"smooth""#, r#""radii":[3,1],"points":[{"at":0.5,"radius":2.5}]"#] {
        let v = run(&with(base.clone(), var("F3", &format!("{x},{y}"), extra))).ok_with(extra, &["cornerNotTangent"]);
        eprintln!("{extra}: {v:.6}");
        assert!(v < 8000.0 - 2.0 * linear(37.0, 1.0, 1.0), "{extra}: {v}");
    }
    let cube = boxed(30.0, 30.0, 30.0);
    let cx = r#"{"faces":["F2.C1","F2.S.e1"],"at":[28,0,30]}"#;
    let cy = r#"{"faces":["F2.C1","F2.S.e2"],"at":[30,2,30]}"#;
    let cz = r#"{"faces":["F2.S.e1","F2.S.e2"],"at":[30,0,28]}"#;
    let ball = run(&with(cube, var("F3", &format!("{cx},{cy},{cz}"), r#""radii":[3,3.000000003]"#))).ok_with("ball corner", &["cornerNotTangent"]);
    let want = 3.0 * K90 * 9.0 * 27.0 + 27.0 * (1.0 - std::f64::consts::PI / 6.0);
    eprintln!("ball corner: removed {:.9} vs {want:.9}", 27000.0 - ball);
    assert!((27000.0 - ball - want).abs() < 1e-6 * want, "ball corner: removed {} vs {want}", 27000.0 - ball);
}

/// A pair of edges whose radii differ at the shared vertex: `variableRadiusMismatch`, now with a cause and an action.
#[test]
fn a_radius_mismatch_says_what_to_do() {
    let base = boxed(40.0, 20.0, 10.0);
    let picks = r#"{"faces":["F2.C1","F2.S.e1"],"at":[38,0,10]},{"faces":["F2.C1","F2.S.e2"],"at":[40,18,10]}"#;
    let (code, text, cause, action) = run(&with(base, var("F3", picks, r#""radii":[3,1]"#))).refused("F3", "mismatch");
    assert_eq!(code, "variableRadiusMismatch", "{text}");
    assert!(cause.contains("different radii") && action.contains("same radius"), "{cause} / {action}");
}

/// The corner edge of a 20 x 20 boss, 40 tall with 2 degree draft, on a 40 x 40 x 10 plate: [2, 0.5] linear and smooth
/// build valid, checked against the section integral cut by the plate's plane at the foot and the boss top; the
/// removed volume is within 3e-3 of the uncut integral (the ends' tilt). A 0 at the foot is refused by name.
#[test]
fn drafted_boss_corner_edge() {
    let plate = [(-20.0, -20.0), (20.0, -20.0), (20.0, 20.0), (-20.0, 20.0)];
    let boss = [(-10.0, -10.0), (10.0, -10.0), (10.0, 10.0), (-10.0, 10.0)];
    let mut base = prism(&plate, 10.0);
    base.push(sketch("F3", r#"{"kind":"face","id":"F2.C1"}"#, &boss));
    base.push(r#"{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"blind","depth":40,"draft":2}"#.to_string());
    let bare = run(&base);
    let v0 = bare.ok("boss");
    let b = bare.body.unwrap();
    let (fa, fc) = (b.find_face("F4.S.e1").unwrap(), b.find_face("F4.S.e2").unwrap());
    let e = b.edge_ids().find(|&e| b.edge_faces(e).contains(&fa) && b.edge_faces(e).contains(&fc)).expect("corner edge");
    let ed = b.edge(e);
    let (p, q) = (b.vertex(ed.v0).p, b.vertex(ed.v1).p);
    let (foot, top) = if p.z <= q.z { (p, q) } else { (q, p) };
    let at: Vec3 = foot + (top - foot) * 0.25;
    let len = foot.dist(top);
    let phi = std::f64::consts::PI - b.planar_normal(fa).normalize().dot(b.planar_normal(fc).normalize()).clamp(-1.0, 1.0).acos();
    let area = |r: f64| r * r * (1.0 / (0.5 * phi).tan() - 0.5 * (std::f64::consts::PI - phi));
    let picks = format!(r#"{{"faces":["F4.S.e1","F4.S.e2"],"at":[{},{},{}]}}"#, at.x, at.y, at.z);
    for law in ["linear", "smooth"] {
        let v = run(&with(base.clone(), format!(r#"{{"type":"fillet","id":"F5","filletType":"variable","radii":[2,0.5],"radiusLaw":"{law}","edges":[{picks}]}}"#))).ok(law);
        let n = 2000;
        let integral: f64 = (0..=n)
            .map(|i| {
                let s = i as f64 / n as f64;
                let h = if law == "smooth" { 3.0 * s * s - 2.0 * s * s * s } else { s };
                let w = if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 };
                w * area(2.0 + (0.5 - 2.0) * h)
            })
            .sum::<f64>()
            * len
            / n as f64
            / 3.0;
        let removed = v0 - v;
        eprintln!("{law}: removed {removed:.6} vs the uncut section integral {integral:.6} (rel {:.2e})", (removed - integral) / integral);
        assert!((removed - integral).abs() < 3e-3 * integral, "{law}: removed {removed} vs {integral}");
    }
    let r = run(&with(base, format!(r#"{{"type":"fillet","id":"F5","filletType":"variable","radii":[2,0],"edges":[{picks}]}}"#)));
    let (code, text, _, _) = r.refused("F5", "zero at the foot");
    assert!(code == "blendUnsupported" && text.contains("radius of 0 at an end"), "{text}");
}

/// A variable round that runs into an earlier round (the box's right vertical edge rounded 5 first, then 1 -> 5 along
/// the top front edge into it): its end is on the earlier round's curved face, which the independent check does not
/// describe, so it is refused by name instead of coming back unchecked (a law held at its end radius once removed too
/// much there, silently).
#[test]
fn a_round_into_an_earlier_round_is_refused_by_name() {
    let base = boxed(40.0, 30.0, 20.0);
    let first = r#"{"type":"fillet","id":"F3","radius":5,"edges":[{"faces":["F2.S.e1","F2.S.e2"],"at":[40,0,10]}]}"#.to_string();
    let base = with(base, first);
    let v0 = run(&base).ok("first round");
    let r = run(&with(base, var("F4", &top_front(4.0, 20.0), r#""radii":[1,5]"#)));
    let (code, text, cause, action) = r.refused("F4", "into the round");
    assert_eq!(code, "blendUnsupported", "{text}");
    assert!(text.contains("cannot be checked independently") && text.contains("curved face"), "{text}");
    assert!(cause.contains("can't be checked") && action.starts_with("Use a constant radius"), "{cause} / {action}");
    assert!((r.vol() - v0).abs() < 1e-6, "left as it was");
}

/// Curved edges. A law that is one radius everywhere builds the constant round there (the convex top rim of a cylinder;
/// the concave floor rim of a cup, 1.6, against Pappus: `2 pi k90 r^2 (36 - c90 r)` added). A varying law is refused
/// with the action of a curved edge (a constant radius), not "select fewer edges".
#[test]
fn curved_edges_take_a_constant_law_and_refuse_a_varying_one() {
    let circle = |id: &str, r: f64| format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"c1","c":"c","r":{r}}}],"constraints":[]}}"#);
    let cyl = vec![circle("F1", 10.0), r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20}"#.to_string()];
    let bare = run(&cyl);
    bare.ok("cylinder");
    let rim = pick_edge(bare.body.as_ref().unwrap(), circle_at(10.0, 20.0));
    let cst = run(&with(cyl.clone(), format!(r#"{{"type":"fillet","id":"F3","radius":2,"edges":[{rim}]}}"#)));
    let vc = cst.ok("constant 2");
    for extra in [r#""radii":[2,2]"#, r#""radii":[2,2],"radiusLaw":"smooth""#, r#""radii":[2,2],"points":[{"at":0.5,"radius":2}]"#] {
        let r = run(&with(cyl.clone(), var("F3", &rim, extra)));
        let v = r.ok(extra);
        assert!((v - vc).abs() < 1e-12 * vc, "{extra}: {v} vs the constant round {vc}");
        assert_eq!(r.faces(), cst.faces(), "{extra}");
    }
    for extra in [r#""radii":[1,3]"#, r#""radii":[2,2],"points":[{"at":0.5,"radius":3}]"#, r#""radii":[2,2],"profile":"conic","rhos":[0.4,0.6]"#] {
        let r = run(&with(cyl.clone(), var("F3", &rim, extra)));
        let (code, text, cause, action) = r.refused("F3", extra);
        assert_eq!(code, "blendUnsupported", "{extra}: {text}");
        assert!(cause.contains("straight edges") && action.starts_with("Use a constant radius"), "{extra}: {cause} / {action}");
        assert!(!action.contains("fewer edges"), "{extra}: {action}");
    }
    // the cup (upside down): a cylinder R 45, 50 tall, and a pocket R 36 cut 40 deep from its base; the floor rim is concave
    let cup = vec![circle("F1", 45.0), r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":50}"#.to_string(), circle("F3", 36.0), r#"{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"blind","depth":40,"flip":true}"#.to_string()];
    let bare = run(&cup);
    let v0 = bare.ok("cup");
    let floor = pick_edge(bare.body.as_ref().unwrap(), circle_at(36.0, 40.0));
    let c90 = (10.0 - 3.0 * std::f64::consts::PI) / (3.0 * (4.0 - std::f64::consts::PI));
    let r = 1.6;
    let added = 2.0 * std::f64::consts::PI * K90 * r * r * (36.0 - c90 * r);
    let vcst = run(&with(cup.clone(), format!(r#"{{"type":"fillet","id":"F5","radius":1.6,"edges":[{floor}]}}"#))).ok("cup constant");
    let vvar = run(&with(cup, var("F5", &floor, r#""radii":[1.6,1.6],"radiusLaw":"smooth","points":[{"at":0.5,"radius":1.6}]"#))).ok("cup variable");
    eprintln!("cup: added {:.9} (constant {:.9}), Pappus {added:.9}", vvar - v0, vcst - v0);
    assert!((vvar - vcst).abs() < 1e-12 * vcst, "cup: variable {vvar} vs constant {vcst}");
    assert!((vvar - v0 - added).abs() < 1e-5 * added, "cup: added {} vs Pappus {added}", vvar - v0);
}

/// Fade in and out on a 60 mm edge (60 x 30 x 20 box): 0.1 at both ends and 8 in the middle. Smooth: removed `2 * 30 *
/// (0.01 + 0.79 + 62.41 * 13 / 35) k90` = 308.780 (2e-5 of it). Linear: `2 k90 30 (0.01 + 0.8 + 64) / 3` (1e-3: the
/// rails round the kink).
#[test]
fn fade_in_and_out_on_a_long_edge() {
    let base = boxed(60.0, 30.0, 20.0);
    let s = 2.0 * smooth(30.0, 0.1, 8.0);
    assert!((s - 308.780).abs() < 1e-3, "{s}");
    let l = 2.0 * linear(30.0, 0.1, 8.0);
    for (extra, removed, band) in [(r#""radii":[0.1,0.1],"radiusLaw":"smooth","points":[{"at":0.5,"radius":8}]"#, s, 2e-5), (r#""radii":[0.1,0.1],"points":[{"at":0.5,"radius":8}]"#, l, 1e-3)] {
        let r = run(&with(base.clone(), var("F3", &top_front(4.0, 20.0), extra)));
        if !r.errs.is_empty() {
            // (the linear law runs on past a 0.1 end only to half its radius: that end section may be below what the
            // tool can carry, a refusal that names the smallest end size)
            let (code, text, _, _) = r.refused("F3", extra);
            eprintln!("{extra}: {text}");
            assert!(code == "blendUnsupported" && text.contains("too small next to") && text.contains("or more"), "{extra}: {text}");
            assert!((r.vol() - 36000.0).abs() < 1e-6, "{extra}: left as it was");
            continue;
        }
        let v = r.ok(extra);
        eprintln!("{extra}: removed {:.6} vs {removed:.6} (rel {:.2e})", 36000.0 - v, (36000.0 - v - removed) / removed);
        assert!((36000.0 - v - removed).abs() < band * removed, "{extra}: removed {} vs {removed}", 36000.0 - v);
    }
}

/// The removed volume of a 90 degree round along x on [0, 40] (`r(x)` the law, extrapolated past the end), when the far
/// end face is the plane `x = 40 + y tan(a)` (`y` across the top from the front wall): each section past x = 40 keeps
/// its part with `y >= (x - 40) / tan(a)`, out to where none is left.
fn leaning_end(r: &dyn Fn(f64) -> f64, a_deg: f64) -> f64 {
    let t = a_deg.to_radians().tan();
    let inside = simpson(&|x| K90 * r(x) * r(x), 0.0, 40.0, 4000);
    let past = |x: f64| {
        let rr = r(x);
        let y0 = (x - 40.0) / t;
        if y0 >= rr {
            return 0.0;
        }
        K90 * rr * rr - section_below(rr, y0)
    };
    // (out to where the section's top contact leaves the end plane: x = 40 + r tan(a), at most)
    let (mut lo, mut hi) = (0.0, 100.0 * t.max(1.0));
    for _ in 0..200 {
        let m = 0.5 * (lo + hi);
        if (m) / t < r(40.0 + m) {
            lo = m;
        } else {
            hi = m;
        }
    }
    inside + simpson(&past, 40.0, 40.0 + lo, 20000)
}

/// A prism whose far end leans `a` from square to the top front edge (outline (0, 0), (40, 0), (40 + 10 tan a, 10),
/// (0, 10), 20 tall): the round must run on past the edge until the end plane has cut all of its section, 3 tan(a) for
/// radius 3 (17 mm at 80 degrees). Its tool used to stop 4 mm past the vertex and leave a notch standing in front of the
/// slanted face (82.258 removed against 84.597 at 80 degrees, one face more), and the check, integrating over the tool's
/// own extent, agreed. Now the check's sections run out to the end plane, found from the end face and the section alone,
/// and the tool runs on at least that far: [3, 3] removes `k90 r^2 (40 + tan(a) c90 r)` (7 faces), [3, 1] the integral
/// of its clipped sections, both to 1e-6 of the removed volume. (The constant fillet had the same notch, its run-on being
/// r + 1 or 5% of the edge; it now runs on as far, see `blend_constant_corner_lean.rs`.)
#[test]
fn a_far_leaning_end_face_is_run_through() {
    let c90 = (10.0 - 3.0 * std::f64::consts::PI) / (3.0 * (4.0 - std::f64::consts::PI));
    for a in [30.0f64, 60.0, 80.0] {
        let t = a.to_radians().tan();
        let base = prism(&[(0.0, 0.0), (40.0, 0.0), (40.0 + 10.0 * t, 10.0), (0.0, 10.0)], 20.0);
        let v0 = run(&base).ok("prism");
        let flat = K90 * 9.0 * (40.0 + t * c90 * 3.0);
        assert!((leaning_end(&|_| 3.0, a) - flat).abs() < 1e-7 * flat, "the integral against the closed form at {a}");
        for (extra, want, band) in [
            (r#""radii":[3,3]"#, flat, 1e-6),
            (r#""radii":[3,3],"radiusLaw":"smooth""#, flat, 1e-5),
            (r#""radii":[3,1]"#, leaning_end(&|x| 3.0 - 2.0 * x / 40.0, a), 1e-6),
        ] {
            let r = run(&with(base.clone(), var("F3", &top_front(4.0, 20.0), extra)));
            let v = r.ok(extra);
            eprintln!("{a} {extra}: removed {:.9} vs {want:.9} (rel {:.2e}), {} faces", v0 - v, (v0 - v - want) / want, r.faces());
            assert!((v0 - v - want).abs() < band * want, "{a} {extra}: removed {} vs {want}", v0 - v);
            assert_eq!(r.faces(), 7, "{a} {extra}: no notch");
        }
    }
}

/// A wedge prism (the xz outline (0, 0), (45, 0), (40, 20), (0, 20), 30 deep): at a corner of its slanted face a 90 degree
/// edge meets a 104 degree one. Rounds of one radius there have different sections on the mitre plane; the mitre left a
/// step (one face more than the constant fillet, 31.228 removed against its 30.441 at r 2) that the check, cut at the
/// same plane, could not see. Refused by name.
#[test]
fn a_corner_of_unlike_edges_is_refused() {
    let base = vec![sketch("F1", r#"{"kind":"std","id":"xz"}"#, &[(0.0, 0.0), (45.0, 0.0), (40.0, 20.0), (0.0, 20.0)]), r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":30}"#.to_string()];
    let bare = run(&base);
    let v0 = bare.ok("wedge");
    let b = bare.body.as_ref().unwrap();
    let dihedral = |e: ck_topo::body::EdgeId| {
        let fs = b.edge_faces(e);
        180.0 - b.planar_normal(fs[0]).normalize().dot(b.planar_normal(fs[1]).normalize()).clamp(-1.0, 1.0).acos().to_degrees()
    };
    let lines: Vec<_> = b.edge_ids().filter(|&e| matches!(b.edge(e).curve, ck_geom::curve::Curve::Line { .. }) && b.edge_faces(e).len() == 2).collect();
    let pick = |e: ck_topo::body::EdgeId, v: ck_topo::body::VertexId| {
        let ed = b.edge(e);
        let (p, q) = if ed.v0 == v { (b.vertex(ed.v0).p, b.vertex(ed.v1).p) } else { (b.vertex(ed.v1).p, b.vertex(ed.v0).p) };
        let at = p + (q - p) * 0.1;
        let fs = b.edge_faces(e);
        format!(r#"{{"faces":["{}","{}"],"at":[{:.9},{:.9},{:.9}]}}"#, b.face_id_str(fs[0]), b.face_id_str(fs[1]), at.x, at.y, at.z)
    };
    let mut pair = None;
    for &e in &lines {
        for &g in &lines {
            if (dihedral(e) - 90.0).abs() > 0.5 || (dihedral(g) - 104.036).abs() > 0.5 {
                continue;
            }
            let (ee, gg) = (b.edge(e), b.edge(g));
            if let Some(v) = [ee.v0, ee.v1].into_iter().find(|v| *v == gg.v0 || *v == gg.v1) {
                if b.edge_faces(e).iter().any(|f| b.edge_faces(g).contains(f)) {
                    pair = Some((pick(e, v), pick(g, v)));
                }
            }
        }
    }
    let (pa, pb) = pair.expect("a 90 and a 104 degree edge at one corner");
    for r in [2.0, 3.0] {
        let run_ = run(&with(base.clone(), var("F3", &format!("{pa},{pb}"), &format!(r#""radii":[{r},{}]"#, r * (1.0 + 1e-9)))));
        let (code, text, cause, _) = run_.refused("F3", "wedge");
        assert_eq!(code, "blendUnsupported", "{text}");
        assert!(text.contains("cannot be checked independently") && text.contains("different angles") && text.contains("step"), "{text}");
        assert!(!cause.is_empty(), "{text}");
        assert!((run_.vol() - v0).abs() < 1e-6, "left as it was");
    }
}

/// A concave edge inside a pocket (40 x 30 x 20 box, pocket 10..30 x 10..20 cut 10 deep from below): the ceiling edge
/// along x ends at the pocket's side walls, square to it but facing back along the edge. It was refused as "not square";
/// it builds: [2, 2] adds `20 k90 4` (17.168146928) as the constant fillet does, [1, 2] the cone's `k90 20 (1 + 2 + 4) / 3`.
#[test]
fn a_concave_edge_into_pocket_walls() {
    let mut base = boxed(40.0, 30.0, 20.0);
    base.push(sketch("F3", FRONT, &[(10.0, 10.0), (30.0, 10.0), (30.0, 20.0), (10.0, 20.0)]));
    base.push(r#"{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"blind","depth":10,"flip":true}"#.to_string());
    let bare = run(&base);
    let v0 = bare.ok("pocket");
    let b = bare.body.as_ref().unwrap();
    let e = b
        .edge_ids()
        .find(|&e| {
            let ed = b.edge(e);
            let (p, q) = (b.vertex(ed.v0).p, b.vertex(ed.v1).p);
            (p.y - 10.0).abs() < 1e-9 && (q.y - 10.0).abs() < 1e-9 && (p.z - 10.0).abs() < 1e-9 && (q.z - 10.0).abs() < 1e-9 && (p.x - q.x).abs() > 19.0
        })
        .expect("the ceiling edge");
    let fs = b.edge_faces(e);
    let pk = format!(r#"{{"faces":["{}","{}"],"at":[12,10,10]}}"#, b.face_id_str(fs[0]), b.face_id_str(fs[1]));
    let cst = run(&with(base.clone(), format!(r#"{{"type":"fillet","id":"F5","radius":2,"edges":[{pk}]}}"#))).ok("constant");
    for (extra, want) in [(r#""radii":[2,2.000000002]"#, 20.0 * K90 * 4.0), (r#""radii":[1,2]"#, linear(20.0, 1.0, 2.0))] {
        let v = run(&with(base.clone(), var("F5", &pk, extra))).ok(extra);
        eprintln!("{extra}: added {:.9} vs {want:.9} (constant {:.9})", v - v0, cst - v0);
        assert!((v - v0 - want).abs() < 1e-6 * want, "{extra}: added {} vs {want}", v - v0);
    }
    assert!((cst - v0 - 20.0 * K90 * 4.0).abs() < 1e-6, "constant");
}

/// A through slot 0.3 wide in the top face that reaches to 2 mm from the front edge: a round of 3 there has its contact
/// line 3 mm in, across the slot. The same body was built (the constant law written smooth), refused with an unrelated
/// hint (linear) or either (with a point), depending on where the slot fell between sample points. The faces' edges are
/// now tested against the strip the round takes from each face: refused as too large wherever the slot is and however
/// the law is written, naming the face and the place; a round of 1.9 (clear of the slot) builds exactly.
#[test]
fn a_slot_across_the_contact_line_is_too_large() {
    for x0 in [20.1, 10.7, 25.2] {
        let x1 = x0 + 0.3;
        let base = prism(&[(0.0, 0.0), (40.0, 0.0), (40.0, 30.0), (x1, 30.0), (x1, 2.0), (x0, 2.0), (x0, 30.0), (0.0, 30.0)], 20.0);
        let v0 = run(&base).ok("slot");
        for extra in [r#""radii":[3,3],"radiusLaw":"smooth""#, r#""radii":[3,3]"#, r#""radii":[3,3],"points":[{"at":0.5,"radius":3}]"#, r#""radii":[2.9,3]"#] {
            let r = run(&with(base.clone(), var("F3", &top_front(4.0, 20.0), extra)));
            let (code, text, _, _) = r.refused("F3", extra);
            assert_eq!(code, "blendTooLarge", "{x0} {extra}: {text}");
            assert!(text.contains("narrower") && text.contains("F2.C1") && text.contains("comes within"), "{x0} {extra}: {text}");
            assert!((r.vol() - v0).abs() < 1e-6, "{x0} {extra}: left as it was");
        }
        let v = run(&with(base.clone(), var("F3", &top_front(4.0, 20.0), r#""radii":[1.9,1.9]"#))).ok("1.9");
        assert!((v0 - v - linear(40.0, 1.9, 1.9)).abs() < 1e-7 * v0, "{x0}: 1.9 removed {}", v0 - v);
    }
}

/// Radius points closer than a thousandth of the edge to each other (0.5 and 0.5000001, 6 then 1) or to an end (at 1e-9)
/// made the radius jump over a sliver the tool cannot follow: a broken boolean whose raw diagnosis reached the user, or a
/// volume the law did not give with a hint about end sizes. Refused by field, saying how close and what to do.
#[test]
fn radius_points_too_close_are_refused_by_field() {
    let base = boxed(40.0, 30.0, 20.0);
    for (extra, from) in [
        (r#""radii":[3,3],"points":[{"at":0.5,"radius":6},{"at":0.5000001,"radius":1}]"#, "previous point"),
        (r#""radii":[3,3],"points":[{"at":1e-9,"radius":6}]"#, "near end"),
        (r#""radii":[3,3],"points":[{"at":0.99995,"radius":6}]"#, "far end"),
    ] {
        let r = run(&with(base.clone(), var("F3", &top_front(4.0, 20.0), extra)));
        let (code, text, _, _) = r.refused("F3", extra);
        assert_eq!(code, "invalidValue", "{extra}: {text}");
        assert!(text.contains("points") && text.contains(from) && text.contains("at least") && !text.contains("OpenEdge"), "{extra}: {text}");
        assert!((r.vol() - 24000.0).abs() < 1e-6, "{extra}: left as it was");
    }
}

/// The removed volume of a 90 degree round along a 40 mm edge whose radius runs linearly between `stations`
/// (`(fraction, radius)`), the ends square.
fn piecewise(stations: &[(f64, f64)]) -> f64 {
    stations.windows(2).map(|w| linear(40.0 * (w[1].0 - w[0].0), w[0].1, w[1].1)).sum()
}

/// The steepest stretch of a piecewise-linear law on a 40 mm edge, mm of radius per mm.
fn slope(stations: &[(f64, f64)]) -> f64 {
    stations.windows(2).map(|w| (w[1].1 - w[0].1).abs() / (40.0 * (w[1].0 - w[0].0))).fold(0.0, f64::max)
}

/// Laws just past the radius points' 0.001 spacing that change steeply between them (a 3 mm rise over 0.044 mm of a
/// 40 mm edge) were built up to 4.1e-4 of the round off the law (0.073 mm3 too much within 0.1 mm of the near end) and
/// passed the check's old band of 5e-4. Each is refused, or built to 5e-5 of the closed form. A slope over 1 mm of radius
/// per mm of edge is refused by name before building; under it the check's band of 5e-5 still holds: 3 -> 4.9 over the
/// first 2 mm then back to 3 (slope 0.95, then a kink at 0.05 of the edge) was built 1.6e-4 of the change off and is
/// refused by the check; a gentle peak (3 -> 4 -> 3) builds to the closed form.
#[test]
fn steep_laws_are_refused_or_follow_the_law() {
    let base = boxed(40.0, 30.0, 20.0);
    let cases: [(&str, Vec<(f64, f64)>, bool); 6] = [
        (r#""radii":[3,3],"points":[{"at":0.0011,"radius":6}]"#, vec![(0.0, 3.0), (0.0011, 6.0), (1.0, 3.0)], false),
        (r#""radii":[3,3],"points":[{"at":0.5,"radius":6},{"at":0.5011,"radius":1}]"#, vec![(0.0, 3.0), (0.5, 6.0), (0.5011, 1.0), (1.0, 3.0)], false),
        (r#""radii":[3,3],"points":[{"at":0.9989,"radius":1}]"#, vec![(0.0, 3.0), (0.9989, 1.0), (1.0, 3.0)], false),
        // 2.1 mm over 2 mm (slope 1.05): refused by name; 1.9 mm over 2 mm (0.95): refused by the check
        (r#""radii":[3,3],"points":[{"at":0.05,"radius":5.1}]"#, vec![(0.0, 3.0), (0.05, 5.1), (1.0, 3.0)], false),
        (r#""radii":[3,3],"points":[{"at":0.05,"radius":4.9}]"#, vec![(0.0, 3.0), (0.05, 4.9), (1.0, 3.0)], false),
        (r#""radii":[3,3],"points":[{"at":0.5,"radius":4}]"#, vec![(0.0, 3.0), (0.5, 4.0), (1.0, 3.0)], true),
    ];
    for (extra, stations, builds) in cases {
        let want = piecewise(&stations);
        let r = run(&with(base.clone(), var("F3", &top_front(4.0, 20.0), extra)));
        if r.errs.is_empty() {
            let removed = 24000.0 - r.ok(extra);
            let rel = (removed - want) / want;
            eprintln!("{extra}: removed {removed:.6} vs closed form {want:.6} (rel {rel:.2e})");
            assert!(rel.abs() < 5e-5, "{extra}: removed {removed} vs closed form {want} (rel {rel:.2e})");
            assert!(builds, "{extra}: built, expected the slope refusal");
            continue;
        }
        let (code, text, cause, action) = r.refused("F3", extra);
        eprintln!("{extra}: {code} {text}");
        assert!(!builds, "{extra}: refused, expected to build: {text}");
        // by name before building (a slope over 1), or by the independent check (the body was not the law's)
        let by_name = code == "blendUnsupported" && text.contains("too steeply") && text.contains("mm per mm") && text.contains("radius points apart") && cause.contains("too steeply");
        let by_check = code == "blendFailed" && text.contains("the volume its radius law gives") && text.contains("radius points further apart");
        assert!(by_name || by_check, "{extra}: {code} {text}");
        assert!(slope(&stations) <= 1.0 || by_name, "{extra}: slope {} not refused by name: {text}", slope(&stations));
        assert!(!action.is_empty(), "{extra}: {cause} / {action}");
        assert!((r.vol() - 24000.0).abs() < 1e-6, "{extra}: left as it was");
    }
}
