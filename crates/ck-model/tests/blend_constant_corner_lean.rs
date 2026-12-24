//! The constant-radius fillet against closed forms computed here from the faces and the radius alone, in two places
//! where it used to return a wrong body that its own check passed:
//!
//! * Two rounds of one radius at a corner of the top face of a prism with vertical walls, the third (vertical) edge left
//!   sharp. Each round removes, near the corner, what it removes along its edge: the body is the union of the two rounds,
//!   which for equal radii and vertical walls is also their mitre on the bisector plane. Removed volume:
//!   `k90 r^2 (L1 + L2) - 2 M / tan(theta / 2) + M cot(theta)`, `M = k90 c90 r^3 = r^3 (5/6 - pi/4)` the section's moment
//!   about a leg; the last term is the far end of the second edge, which leans `90 - theta` from square. At 60 degrees the
//!   constant fillet used to keep material inside the second round near the tip (2.19 mm3 short at r 2).
//! * A round whose end face leans away from square: the round runs on past the vertex until the end plane has cut all of
//!   its section, `r tan(lean)` past it. The tool used to stop `r + 1` past it and leave a notch in front of a far-leaning
//!   face (82.258 removed against 84.597 at 80 degrees). Convex: `k90 r^2 (L + (ta + tb) c90 r)`; concave (a rib on a
//!   plate whose ends lean with height) adds the same.
//!
//! Closed forms: a 90 degree round's section is `k90 r^2`, `k90 = 1 - pi/4`, its centroid `c90 r` from each leg,
//! `c90 = (10 - 3 pi) / (3 (4 - pi))`.
use ck_geom::Vec3;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureError, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

const K90: f64 = 1.0 - std::f64::consts::FRAC_PI_4;

fn c90() -> f64 {
    (10.0 - 3.0 * std::f64::consts::PI) / (3.0 * (4.0 - std::f64::consts::PI))
}

/// The section's moment about a leg, `k90 c90 r^3`.
fn moment(r: f64) -> f64 {
    r * r * r * (5.0 / 6.0 - std::f64::consts::FRAC_PI_4)
}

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

    /// Built without errors, valid (warnings of the codes in `allowed` only): the volume, else the reason.
    fn built(&self, allowed: &[&str]) -> Result<f64, String> {
        if !self.errs.is_empty() {
            return Err(format!("refused: {:?}", self.errs.iter().map(|e| format!("{} {}", e.1.code, e.1.describe())).collect::<Vec<_>>()));
        }
        if !self.warns.iter().all(|w| allowed.iter().any(|a| w.contains(&format!(":{a}")))) {
            return Err(format!("warnings {:?}", self.warns));
        }
        let b = self.body.as_ref().ok_or("no body")?;
        let issues = ck_check::validate(b, 1e-6);
        if !issues.is_empty() {
            return Err(format!("invalid {:?}", issues.iter().map(|i| i.code).collect::<Vec<_>>()));
        }
        Ok(self.vol())
    }

    /// Refused by the feature, with a reason: its code and text.
    fn refusal(&self) -> Option<String> {
        self.errs.first().map(|e| format!("{} {}", e.1.code, e.1.describe()))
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

/// The prism over `pts` (front plane, z up), `h` tall: top `F2.C1`, the side over segment k `F2.S.e<k>`.
fn prism(pts: &[(f64, f64)], h: f64) -> Vec<String> {
    vec![sketch("F1", FRONT, pts), format!(r#"{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{h}}}"#)]
}

fn with(mut base: Vec<String>, f: String) -> Vec<String> {
    base.push(f);
    base
}

fn fillet(picks: &str, extra: &str) -> String {
    format!(r#"{{"type":"fillet","id":"F9","edges":[{picks}],{extra}}}"#)
}

fn var(picks: &str, extra: &str) -> String {
    format!(r#"{{"type":"fillet","id":"F9","filletType":"variable","edges":[{picks}],{extra}}}"#)
}

/// The corner prism: outline (0, 0), (40, 0), the point 20 along the direction `theta` from -x at (40, 0), and back to the
/// y axis, 10 tall. The top's corner at (40, 0, 10) has the interior angle `theta`; edge A runs along y = 0 (length 40,
/// square far end), edge B along the slanted wall (length 20, its far end leaning `90 - theta`).
fn corner_prism(theta: f64) -> (Vec<String>, String) {
    let t = theta.to_radians();
    let (dx, dy) = (-t.cos(), t.sin());
    let q = (40.0 + 20.0 * dx, 20.0 * dy);
    let base = prism(&[(0.0, 0.0), (40.0, 0.0), q, (0.0, q.1)], 10.0);
    let a = r#"{"faces":["F2.C1","F2.S.e1"],"at":[36,0,10]}"#;
    let b = format!(r#"{{"faces":["F2.C1","F2.S.e2"],"at":[{},{},10]}}"#, 40.0 + 2.0 * dx, 2.0 * dy);
    (base, format!("{a},{b}"))
}

/// The union of the two rounds at the corner prism, closed form (removed volume).
fn corner_union(theta: f64, r: f64) -> f64 {
    let t = theta.to_radians();
    K90 * r * r * 60.0 - 2.0 * moment(r) / (0.5 * t).tan() + moment(r) * t.cos() / t.sin()
}

/// Two rounds of one radius at a top-face corner of 45 to 135 degrees, the vertical edge sharp: the constant fillet removes
/// the union of the two rounds (closed form; OCCT's two-edge fillet gives it to 1e-6 at every angle here). On main it
/// removed 2.65e-2 to 8.17e-2 of it less at 45 degrees and 2.15e-2 to 6.6e-2 at 60 (no warning); the plain cuts also
/// removed 1.1e-4 less at 135 degrees, r 3. The variable builder's mitre ([r, r (1 + 1e-9)]) is printed beside it.
#[test]
fn two_rounds_at_a_corner_remove_their_union() {
    let mut bad = vec![];
    for theta in [45.0f64, 60.0, 75.0, 90.0, 120.0, 135.0] {
        let (base, picks) = corner_prism(theta);
        let v0 = run(&base).built(&[]).expect("prism");
        for r in [1.0f64, 2.0, 3.0] {
            let want = corner_union(theta, r);
            let c = run(&with(base.clone(), fillet(&picks, &format!(r#""radius":{r}"#))));
            let v = run(&with(base.clone(), var(&picks, &format!(r#""radii":[{r},{}]"#, r * (1.0 + 1e-9)))));
            let vv = v.built(&["cornerNotTangent"]).map(|x| v0 - x);
            match c.built(&[]) {
                Ok(x) => {
                    let got = v0 - x;
                    eprintln!("corner {theta} r {r}: constant removes {got:.9}, union {want:.9} (rel {:.2e}), variable {vv:?}, {} faces", (got - want) / want, c.faces());
                    if (got - want).abs() > 1e-6 * want {
                        bad.push(format!("{theta} r {r}: removed {got:.9} vs the union {want:.9}"));
                    }
                }
                Err(e) => {
                    eprintln!("corner {theta} r {r}: constant {e}; union {want:.9}, variable {vv:?}");
                    bad.push(format!("{theta} r {r}: {e}"));
                }
            }
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

/// The 60 degree corner at r 2, point by point near the tip: every grid point is in the body exactly when it is below
/// both rounds (the union model: removed where its depth under the top is less than `h(min(dA, dB))`, `dA`, `dB` its
/// distances from the two walls, `h(d) = r - sqrt(r^2 - (r - d)^2)`). The model is computed here, not by the builder.
#[test]
fn the_acute_corner_is_the_union_point_by_point() {
    let s3 = 3f64.sqrt();
    let (base, picks) = corner_prism(60.0);
    let r = 2.0f64;
    let c = run(&with(base, fillet(&picks, r#""radius":2"#)));
    let body = c.body.as_ref().filter(|_| c.errs.is_empty()).expect("built");
    let solid = ck_ops::boolean::classify::Solid::new(body, 1e-7);
    let h = |d: f64| if d >= r { 0.0 } else { r - (r * r - (r - d) * (r - d)).max(0.0).sqrt() };
    // wall B through (40, 0) along (-1/2, s3/2); the inward normal (-s3/2, -1/2)
    let db = |x: f64, y: f64| (x - 40.0) * (-s3 / 2.0) + y * (-0.5);
    let (mut n, mut wrong) = (0, vec![]);
    for i in 0..40 {
        for j in 0..20 {
            for k in 0..16 {
                let x = 40.0 - 0.05 - 4.0 * r * (i as f64 + 0.5) / 40.0;
                let y = 2.0 * r * (j as f64 + 0.5) / 20.0;
                let depth = r * (k as f64 + 0.5) / 16.0;
                if db(x, y) <= 1e-3 {
                    continue;
                }
                let hu = h(y.min(db(x, y)));
                if (depth - hu).abs() < 1e-3 {
                    continue;
                }
                n += 1;
                let q = Vec3::new(x, y, 10.0 - depth);
                let inside = matches!(solid.classify(q, Vec3::Z), ck_ops::boolean::classify::Class::In);
                if inside != (depth > hu) {
                    wrong.push(format!("({x:.3}, {y:.3}, {:.3}) in body {inside}, union says {}", 10.0 - depth, depth > hu));
                }
            }
        }
    }
    eprintln!("{n} points, {} disagree with the union", wrong.len());
    assert!(n > 4000 && wrong.is_empty(), "{n} points, {} disagree: {:?}", wrong.len(), &wrong[..wrong.len().min(6)]);
}

/// The prism (0, 0), (40, 0), (40 + 10 ta, 10), (-10 tb, 10), 20 tall: its top front edge (0..40 at y = 0, z = 20) ends on
/// end faces leaning `a` (far) and `b` (near) degrees from square.
fn leaning_prism(a: f64, b: f64) -> (Vec<String>, f64, f64) {
    let (ta, tb) = (a.to_radians().tan(), b.to_radians().tan());
    (prism(&[(0.0, 0.0), (40.0, 0.0), (40.0 + 10.0 * ta, 10.0), (-10.0 * tb, 10.0)], 20.0), ta, tb)
}

const TOP_FRONT: &str = r#"{"faces":["F2.C1","F2.S.e1"],"at":[4,0,20]}"#;

/// A convex constant round whose end faces lean: removed `k90 r^2 (L + (ta + tb) c90 r)` (L the rounded length), 7 faces
/// (no notch in front of the end face; 8 on a partial edge, its square end's cap). On main the round stopped `r + 1` past
/// the vertex: 82.258 removed at 80 degrees (8 faces), -6.9e-5 of the change at 60, and at 60 or 80 with r 1 the extent
/// guard refused it. OCCT (BRepFilletAPI_MakeFillet) gives the closed form to 4.5e-7 up to 80 degrees. Leans of -60 to 85 degrees at either or both ends, and partial edges (the far end
/// leaning, the rounded part starting 5 in; the near end leaning, the rounded part stopping 2 short of the far end).
#[test]
fn a_convex_round_runs_through_a_leaning_end_face() {
    let mut bad = vec![];
    let mut cases: Vec<(f64, f64, f64, &str, f64)> = vec![];
    for a in [-60.0, -30.0, 0.0, 30.0, 45.0, 60.0, 70.0, 75.0, 80.0, 85.0] {
        cases.push((a, 0.0, 3.0, "", 40.0));
    }
    for (a, b) in [(0.0, 80.0), (0.0, -60.0), (80.0, 80.0), (80.0, -60.0), (-60.0, -60.0), (60.0, 60.0), (85.0, 85.0)] {
        cases.push((a, b, 3.0, "", 40.0));
    }
    for a in [60.0, 80.0] {
        cases.push((a, 0.0, 1.0, "", 40.0));
        cases.push((a, 0.0, 2.0, "", 40.0));
    }
    // partial edges: only the leaning end is a face end
    cases.push((80.0, 0.0, 3.0, r#","startOffset":5"#, 35.0));
    cases.push((0.0, 80.0, 3.0, r#","endOffset":2"#, 38.0));
    for (a, b, r, extra, len) in cases {
        let (base, ta, tb) = leaning_prism(a, b);
        let v0 = run(&base).built(&[]).expect("prism");
        // (a partial edge's square end takes no lean)
        let (ta_, tb_) = if extra.contains("startOffset") { (ta, 0.0) } else if extra.contains("endOffset") { (0.0, tb) } else { (ta, tb) };
        let want = K90 * r * r * (len + (ta_ + tb_) * c90() * r);
        let c = run(&with(base, fillet(TOP_FRONT, &format!(r#""radius":{r}{extra}"#))));
        match c.built(&[]) {
            Ok(x) => {
                let got = v0 - x;
                eprintln!("lean {a} {b} r {r}{extra}: removed {got:.9} vs {want:.9} (rel {:.2e}), {} faces", (got - want) / want, c.faces());
                // (7 faces: the prism's 6 and the round; a partial edge's square end leaves a cap face of the round's
                // section on the top front corner as the 8th)
                let faces = if extra.is_empty() { 7 } else { 8 };
                if (got - want).abs() > 1e-6 * want || c.faces() != faces {
                    bad.push(format!("lean {a} {b} r {r}{extra}: removed {got:.9} vs {want:.9}, {} faces", c.faces()));
                }
            }
            Err(e) => {
                eprintln!("lean {a} {b} r {r}{extra}: {e}");
                bad.push(format!("lean {a} {b} r {r}{extra}: {e}"));
            }
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

/// Ends that lean almost along the edge (89 degrees: the round would run on 57 r past the vertex) are built right or
/// refused with a reason, never built wrong.
#[test]
fn a_nearly_flat_leaning_end_is_right_or_refused() {
    for (a, b) in [(89.0, 0.0), (0.0, 89.0), (88.0, 88.0)] {
        let (base, ta, tb) = leaning_prism(a, b);
        let v0 = run(&base).built(&[]).expect("prism");
        let want = K90 * 9.0 * (40.0 + (ta + tb) * c90() * 3.0);
        let c = run(&with(base, fillet(TOP_FRONT, r#""radius":3"#)));
        match c.built(&[]) {
            Ok(x) => {
                eprintln!("lean {a} {b}: removed {:.9} vs {want:.9}", v0 - x);
                assert!((v0 - x - want).abs() < 1e-6 * want, "lean {a} {b}: removed {} vs {want}", v0 - x);
            }
            Err(e) => {
                eprintln!("lean {a} {b}: {e}");
                assert!(c.refusal().is_some_and(|t| t.len() > 20), "lean {a} {b}: {e}");
            }
        }
    }
}

/// A rib (x 0..40 at its foot, 15 tall, y -10..0) on a plate, its end faces leaning with height (`x = 40 + (z - 10) ta`
/// and `x = -(z - 10) tb`): the concave round at the rib's foot on the y = 0 side adds `k90 r^2 (40 + (ta + tb) c90 r)`.
#[test]
fn a_concave_round_runs_to_a_leaning_end_face() {
    let mut bad = vec![];
    for (a, b) in [(0.0f64, 0.0f64), (30.0, 0.0), (60.0, 0.0), (75.0, 0.0), (80.0, 0.0), (-30.0, 0.0), (60.0, 60.0), (80.0, -30.0)] {
        let (ta, tb) = (a.to_radians().tan(), b.to_radians().tan());
        let plate = sketch("F1", FRONT, &[(-100.0, -40.0), (140.0, -40.0), (140.0, 40.0), (-100.0, 40.0)]);
        let rib = sketch("F4", r#"{"kind":"std","id":"xz"}"#, &[(0.0, 10.0), (40.0, 10.0), (40.0 + 15.0 * ta, 25.0), (-15.0 * tb, 25.0)]);
        let base = vec![
            plate,
            r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#.to_string(),
            rib,
            r#"{"type":"extrude","id":"F5","op":"add","sketch":"F4","end":"blind","depth":10}"#.to_string(),
        ];
        let bare = run(&base);
        let v0 = bare.built(&[]).expect("rib on plate");
        let r = 3.0;
        let want = K90 * r * r * (40.0 + (ta + tb) * c90() * r);
        // (the rib's side at y = 0 is its sketch-plane cap)
        let c = run(&with(base, fillet(r#"{"faces":["F5.C0","F2.C1"],"at":[20,0,10]}"#, r#""radius":3"#)));
        match c.built(&[]) {
            Ok(x) => {
                let got = x - v0;
                eprintln!("concave lean {a} {b}: added {got:.9} vs {want:.9} (rel {:.2e}), {} faces", (got - want) / want, c.faces());
                if (got - want).abs() > 1e-6 * want {
                    bad.push(format!("concave lean {a} {b}: added {got:.9} vs {want:.9}"));
                }
            }
            Err(e) => {
                eprintln!("concave lean {a} {b}: {e}");
                bad.push(format!("concave lean {a} {b}: {e}"));
            }
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

/// Not part of this fix (printed only): the equal-distance chamfer and the two-distance fillet in the same two places.
/// Chamfer d: section `d^2 / 2`, moment about a leg `d^3 / 6`; the two-distance fillet with both distances 3 against the
/// round's closed forms.
#[test]
fn chamfers_and_two_distance_fillets_in_the_same_places_print_only() {
    for theta in [60.0f64, 45.0] {
        let (base, picks) = corner_prism(theta);
        let v0 = run(&base).built(&[]).expect("prism");
        let t = theta.to_radians();
        let d = 2.0f64;
        let m = d * d * d / 6.0;
        let want = 0.5 * d * d * 60.0 - 2.0 * m / (0.5 * t).tan() + m * t.cos() / t.sin();
        let c = run(&with(base.clone(), format!(r#"{{"type":"chamfer","id":"F9","distance":{d},"edges":[{picks}]}}"#)));
        eprintln!("chamfer corner {theta} d {d}: {:?} vs the union {want:.9}", c.built(&[]).map(|x| v0 - x));
        let f = run(&with(base, format!(r#"{{"type":"fillet","id":"F9","filletType":"distances","distance":2,"distance2":2,"edges":[{picks}]}}"#)));
        eprintln!("two-distance corner {theta} 2/2: {:?} vs the union {:.9}", f.built(&[]).map(|x| v0 - x), corner_union(theta, 2.0));
    }
    for a in [60.0f64, 80.0] {
        let (base, ta, _) = leaning_prism(a, 0.0);
        let v0 = run(&base).built(&[]).expect("prism");
        let d = 3.0f64;
        let want = 0.5 * d * d * (40.0 + ta * d / 3.0);
        let c = run(&with(base.clone(), format!(r#"{{"type":"chamfer","id":"F9","distance":{d},"edges":[{TOP_FRONT}]}}"#)));
        eprintln!("chamfer lean {a}: {:?} vs {want:.9}, {} faces", c.built(&[]).map(|x| v0 - x), c.faces());
        let f = run(&with(base, format!(r#"{{"type":"fillet","id":"F9","filletType":"distances","distance":3,"distance2":3,"edges":[{TOP_FRONT}]}}"#)));
        eprintln!("two-distance lean {a} 3/3: {:?} vs {:.9}, {} faces", f.built(&[]).map(|x| v0 - x), K90 * 9.0 * (40.0 + ta * c90() * 3.0), f.faces());
    }
}

/// The step prism: outline (0, 0), (40, 0), (40 + 0.5 ta, 0.5), (70, 0.5), (70, 30), (0, 30), 20 tall. The top front edge
/// (0..40 at y = 0, z = 20) ends on an end face only 0.5 deep that leans `a` degrees; beyond it the body goes on as a step
/// whose front is at y = 0.5. The round ends at the plane of that end face: it takes the material behind the plane in
/// its section (the step's corner too, up to x = 70), `int h(y) min(40 + y ta, 70) dy` for the section's depth
/// `h(y) = r - sqrt(r^2 - (r - y)^2)`, and nothing beyond the plane.
fn step_prism(a: f64) -> (Vec<String>, f64) {
    let t = a.to_radians().tan();
    (prism(&[(0.0, 0.0), (40.0, 0.0), (40.0 + 0.5 * t, 0.5), (70.0, 0.5), (70.0, 30.0), (0.0, 30.0)], 20.0), t)
}

/// `int_0^r h(y) L(y) dy` (the round's section swept to the length `L(y)` at the distance `y` from the front), with
/// `y = r (1 - cos p)` so that the integrand is smooth at the contact.
fn swept_section(r: f64, len: &dyn Fn(f64) -> f64) -> f64 {
    let n = 200_000;
    let hh = std::f64::consts::FRAC_PI_2 / n as f64;
    let f = |p: f64| {
        let y = r * (1.0 - p.cos());
        (r - r * p.sin()) * len(y) * r * p.sin()
    };
    let mut s = f(0.0) + f(std::f64::consts::FRAC_PI_2);
    for i in 1..n {
        s += f(i as f64 * hh) * if i % 2 == 1 { 4.0 } else { 2.0 };
    }
    s * hh / 3.0
}

/// Points of the step prism beyond the plane of the end face (0.003 to 5 past it, over the section's height and out to
/// 1.3 r + 0.5 from the front) that are in the bare prism but not in the result.
fn carved_beyond_the_end_plane(bare: &Body, body: &Body, a: f64, r: f64) -> (usize, Vec<String>) {
    use ck_ops::boolean::classify::{Class, Solid};
    let t = a.to_radians().tan();
    let n = Vec3::new(a.to_radians().cos(), -a.to_radians().sin(), 0.0);
    let (s0, s1) = (Solid::new(bare, 1e-7), Solid::new(body, 1e-7));
    let (mut tot, mut ex) = (0, vec![]);
    for d in [0.003, 0.01, 0.02, 0.04, 0.07, 0.1, 0.14, 0.2, 0.3, 0.5, 1.0, 2.0, 3.0, 5.0] {
        for iy in 0..16 {
            let y0 = 0.5 + (iy as f64 + 0.5) * (r * 1.3 + 0.5) / 16.0;
            for iz in 0..16 {
                let z = 20.0 - (iz as f64 + 0.5) * (r * 1.3) / 16.0;
                let q = Vec3::new(40.0 + y0 * t, y0, z) + n * d;
                if q.y < 0.5 + 2e-3 || q.x > 69.9 || q.y > 29.0 || z < 0.5 || !matches!(s0.classify(q, Vec3::Z), Class::In) {
                    continue;
                }
                tot += 1;
                if !matches!(s1.classify(q, Vec3::Z), Class::In) {
                    ex.push(format!("({:.3}, {:.3}, {:.3}) {d} past", q.x, q.y, q.z));
                }
            }
        }
    }
    assert!(tot > 100, "lean {a} r {r}: only {tot} points beyond the end plane");
    (tot, ex)
}

/// A round that ends at a leaning end face only 0.5 deep, the body going on beyond it (a step): no material beyond the
/// end plane is taken, and the volume is the section swept to the plane. On main (run-on r + 1, no clip) the round carved
/// the step up to 3 mm deep at 30 degrees and 5 at -45; the first version of this fix cut its run-on 0.05 r past the plane
/// and carved that deep (0.14 at 85 degrees, r 3, built with no warning). 85 degrees at r 3 must build: a clip moved off
/// the plane (0.5 r: 13.3 mm3 more taken) fails here, refused by the check or wrong.
#[test]
fn a_round_stops_at_the_plane_of_a_short_leaning_end_face() {
    let mut bad = vec![];
    for (a, r) in [(85.0f64, 3.0f64), (85.0, 1.0), (85.0, 6.0), (80.0, 1.0), (80.0, 3.0), (80.0, 6.0), (60.0, 3.0), (30.0, 3.0), (-45.0, 3.0), (0.0, 3.0)] {
        let (base, t) = step_prism(a);
        let bare = run(&base);
        let v0 = bare.built(&[]).expect("step prism");
        let want = swept_section(r, &|y| (40.0 + y * t).min(70.0));
        let c = run(&with(base, fillet(TOP_FRONT, &format!(r#""radius":{r}"#))));
        match c.built(&[]) {
            Ok(x) => {
                let got = v0 - x;
                let (tot, carved) = carved_beyond_the_end_plane(bare.body.as_ref().unwrap(), c.body.as_ref().unwrap(), a, r);
                eprintln!("step lean {a} r {r}: removed {got:.9} vs {want:.9} (rel {:.2e}), {} faces, {} of {tot} points beyond the plane taken {:?}", (got - want) / want, c.faces(), carved.len(), &carved[..carved.len().min(3)]);
                if (got - want).abs() > 1e-6 * want || !carved.is_empty() {
                    bad.push(format!("step lean {a} r {r}: removed {got:.9} vs {want:.9}, {} points beyond the plane taken", carved.len()));
                }
            }
            Err(e) => {
                eprintln!("step lean {a} r {r}: {e}");
                if (a, r) == (85.0, 3.0) || c.refusal().is_none_or(|t| t.len() < 20) {
                    bad.push(format!("step lean {a} r {r}: {e}"));
                }
            }
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

/// Small rounds on the leaning prism (printed): the exact check's band, 1e-6 of the change and 1e-9 of the volume, is
/// wider than the whole change here (8e-6 against 0.086), so the check cannot judge these; the closed form does.
#[test]
fn small_rounds_at_a_leaning_end_print_only() {
    for a in [0.0f64, 60.0, 80.0] {
        let (base, ta, _) = leaning_prism(a, 0.0);
        let v0 = run(&base).built(&[]).expect("prism");
        let r = 0.1;
        let want = K90 * r * r * (40.0 + ta * c90() * r);
        let c = run(&with(base, fillet(TOP_FRONT, &format!(r#""radius":{r}"#))));
        eprintln!("small lean {a} r {r}: {:?} vs {want:.12}", c.built(&[]).map(|x| v0 - x));
    }
}

/// Whether the round of radius `r` on the straight edge through `p0` along `d`, between planes of outward normals `n1`,
/// `n2` (taken as running on without end), removes `q`: `q` lies in the wedge between the faces, inside the kite of the
/// edge, the two contacts and the ball's centre in the section, and outside the ball. From the faces and the radius alone.
fn removed_by(q: Vec3, p0: Vec3, d: Vec3, n1: Vec3, n2: Vec3, r: f64) -> bool {
    let w = q - p0;
    let v = w - d * w.dot(d);
    if n1.dot(v) > 0.0 || n2.dot(v) > 0.0 {
        return false;
    }
    // the ball's centre: r inside both faces, in the section plane
    let c = (n1 + n2) * (-r / (1.0 + n1.dot(n2)));
    if (v - c).len() <= r {
        return false;
    }
    let (t1, t2) = (c + n1 * r, c + n2 * r);
    let mid = (t1 + t2 + c) * (1.0 / 3.0);
    let same_side = |a: Vec3, b: Vec3, p: Vec3| (b - a).cross(p - a).dot((b - a).cross(mid - a)) >= 0.0;
    same_side(t1, c, v) && same_side(c, t2, v)
}

/// Grid points within `span` of `vtx` that are in `bare`: how many, and those where `body` disagrees with the union of the
/// rounds `edges` (`(direction, n1, n2, r)` through `vtx`): a point is in `body` exactly when no round removes it.
fn union_disagreement(bare: &Body, body: &Body, vtx: Vec3, span: f64, edges: &[(Vec3, Vec3, Vec3, f64)]) -> (usize, Vec<String>) {
    use ck_ops::boolean::classify::{Class, Solid};
    let (s0, s1) = (Solid::new(bare, 1e-7), Solid::new(body, 1e-7));
    let (mut n, mut wrong) = (0, vec![]);
    let k = 24;
    for i in 0..k {
        for j in 0..k {
            for l in 0..k {
                let g = |m: usize| span * ((m as f64 + 0.5) / k as f64 * 2.0 - 1.0);
                let q = vtx + Vec3::new(g(i), g(j), g(l));
                if !matches!(s0.classify(q, Vec3::Z), Class::In) {
                    continue;
                }
                let rem = edges.iter().any(|&(d, n1, n2, r)| removed_by(q, vtx, d, n1, n2, r));
                // (not within 0.01 of where the union or the input changes: the model is exact, the body good to its tolerance)
                let h = 0.01;
                let near = [Vec3::X, Vec3::Y, Vec3::Z].iter().any(|&x| {
                    [q + x * h, q - x * h].iter().any(|&p| edges.iter().any(|&(d, n1, n2, r)| removed_by(p, vtx, d, n1, n2, r)) != rem || !matches!(s0.classify(p, Vec3::Z), Class::In))
                });
                if near {
                    continue;
                }
                n += 1;
                let inside = matches!(s1.classify(q, Vec3::Z), Class::In);
                if inside == rem {
                    wrong.push(format!("({:.3}, {:.3}, {:.3}) in body {inside}, union removes {rem}", q.x, q.y, q.z));
                }
            }
        }
    }
    (n, wrong)
}

/// [`union_disagreement`] over each round's section along its edge instead of a cube: points `t` along the edge (out to
/// `reach` from the vertex) and across the section out to 1.2 setbacks on both faces, `d` the edge's direction away from
/// the vertex. Reaches the far part of an obtuse corner, where the second round's spring line crosses the first edge
/// `r / sin(phi)` from the vertex (11.5 mm at 170 degrees, r 2).
fn union_disagreement_along(bare: &Body, body: &Body, vtx: Vec3, reach: f64, edges: &[(Vec3, Vec3, Vec3, f64)]) -> (usize, Vec<String>) {
    use ck_ops::boolean::classify::{Class, Solid};
    let (s0, s1) = (Solid::new(bare, 1e-7), Solid::new(body, 1e-7));
    let rem = |q: Vec3| edges.iter().any(|&(d, n1, n2, r)| removed_by(q, vtx, d, n1, n2, r));
    let (mut n, mut wrong) = (0, vec![]);
    for &(d, n1, n2, r) in edges {
        let w1 = -(n2 - n1 * n2.dot(n1)).normalize();
        let w2 = -(n1 - n2 * n1.dot(n2)).normalize();
        let ext = 1.2 * r * ((1.0 - n1.dot(n2)) / (1.0 + n1.dot(n2))).sqrt();
        let (kt, ks) = (40, 12);
        for it in 0..kt {
            for ia in 0..ks {
                for ib in 0..ks {
                    let q = vtx + d * (reach * (it as f64 + 0.5) / kt as f64) + w1 * (ext * (ia as f64 + 0.5) / ks as f64) + w2 * (ext * (ib as f64 + 0.5) / ks as f64);
                    let u = rem(q);
                    let h = 0.01;
                    let near = [Vec3::X, Vec3::Y, Vec3::Z].iter().any(|&x| [q + x * h, q - x * h].iter().any(|&p| rem(p) != u || !matches!(s0.classify(p, Vec3::Z), Class::In)));
                    if near || !matches!(s0.classify(q, Vec3::Z), Class::In) {
                        continue;
                    }
                    n += 1;
                    let inside = matches!(s1.classify(q, Vec3::Z), Class::In);
                    if inside == u {
                        wrong.push(format!("({:.3}, {:.3}, {:.3}) in body {inside}, union removes {u}", q.x, q.y, q.z));
                    }
                }
            }
        }
    }
    (n, wrong)
}

/// The prism of [`corner_prism`] (60 degrees) with its walls drafted `draft` degrees (0: upright): the body, the top corner
/// near (40, 0, 10), and the outward normals of the top, wall A (y = 0) and wall B (the slanted one).
fn drafted_corner(draft: f64) -> (Vec<String>, Body, Vec3, [Vec3; 3]) {
    let s3 = 3f64.sqrt();
    let mut base = prism(&[(0.0, 0.0), (40.0, 0.0), (30.0, 10.0 * s3), (0.0, 10.0 * s3)], 10.0);
    if draft != 0.0 {
        base[1] = format!(r#"{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10,"draft":{draft}}}"#);
    }
    let b0 = run(&base).body.expect("prism");
    let vtx = b0.vertex_ids().map(|v| b0.vertex(v).p).min_by(|a, b| a.dist(Vec3::new(40.0, 0.0, 10.0)).total_cmp(&b.dist(Vec3::new(40.0, 0.0, 10.0)))).unwrap();
    let nf = |n: &str| b0.planar_normal(b0.find_face(n).unwrap()).normalize();
    let ns = [nf("F2.C1"), nf("F2.S.e1"), nf("F2.S.e2")];
    (base, b0, vtx, ns)
}

/// Two rounds at the corner of a 60 or 90 degree prism (walls upright or drafted 5 degrees either way, or 0.001), the
/// third edge sharp, of one radius or two: the body is the union of the two rounds point by point, near the corner. The
/// pairs: the two top edges (`top`), and the top edge on wall A with the edge between the walls (`wall-A`: wall A is
/// square to the top but the walls meet at 60 degrees, so the corner is not its own mirror image). With per-edge radii
/// (no mitre) at 60 degrees the plain cuts kept material of the second round near the tip on main and on the first
/// version of this fix (2.18 mm3 at radii 2 and 2.001, 4% of the change): the second tool ran on past the plane of the
/// first edge's wall, and its boolean against the first round failed there. Each tool now ends at the plane of the face
/// its edge ends on. The grid model is checked on the bare prism first, where it must find the rounds missing.
#[test]
fn two_rounds_at_a_corner_are_their_union_point_by_point() {
    let mut bad = vec![];
    let dir = |a: Vec3, b: Vec3| a.cross(b).normalize();
    for draft in [0.0f64, 5.0, -5.0, 0.001] {
        let (base, b0, vtx, [nt, na, nb]) = drafted_corner(draft);
        for (label, ra, rb) in [("top", 2.0f64, 2.0f64), ("top", 2.0, 2.001), ("top", 2.0, 2.2), ("top", 3.0, 1.5), ("wall-A", 1.0, 1.0), ("wall-A", 2.0, 2.0), ("wall-A", 1.0, 1.5)] {
            let s3 = 3f64.sqrt();
            let pa = format!(r#"{{"faces":["F2.C1","F2.S.e1"],"at":[{},{},{}],"radius":{ra}}}"#, vtx.x - 3.0, vtx.y, vtx.z);
            let (pb, eb) = if label == "top" {
                (format!(r#"{{"faces":["F2.C1","F2.S.e2"],"at":[{},{},{}],"radius":{rb}}}"#, vtx.x - 1.5, vtx.y + 1.5 * s3, vtx.z), (dir(nt, nb), nt, nb, rb))
            } else {
                (format!(r#"{{"faces":["F2.S.e1","F2.S.e2"],"at":[{},{},{}],"radius":{rb}}}"#, vtx.x, vtx.y, vtx.z - 3.0), (dir(na, nb), na, nb, rb))
            };
            let edges = [(dir(nt, na), nt, na, ra), eb];
            let c = run(&with(base.clone(), fillet(&format!("{pa},{pb}"), &format!(r#""radius":{ra}"#))));
            let case = format!("draft {draft} {label} {ra}/{rb}");
            let Ok(x) = c.built(&["cornerNotTangent"]) else {
                bad.push(format!("{case}: {:?}", c.built(&["cornerNotTangent"])));
                continue;
            };
            let span = 2.0 * ra.max(rb);
            let (n0, miss) = union_disagreement(&b0, &b0, vtx, span, &edges);
            let (n, wrong) = union_disagreement(&b0, c.body.as_ref().unwrap(), vtx, span, &edges);
            eprintln!("{case}: removed {:.9}, {n} points, {} disagree with the union (the bare prism: {} of {n0})", ck_topo::mass::mass_props(&b0).volume - x, wrong.len(), miss.len());
            if n < 1000 || miss.len() < 50 || !wrong.is_empty() {
                bad.push(format!("{case}: {n} points, {} disagree {:?}; bare {}", wrong.len(), &wrong[..wrong.len().min(4)], miss.len()));
            }
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

/// Two rounds of two radii at an obtuse corner of the top face (120 to 170 degrees, upright walls, the third edge sharp),
/// both orders: the body is the union of the two rounds point by point, and the removed volume follows the radii (2 and
/// 2.002 removes a little more than 2 and 2, never less). The second edge is shortened to the first round's spring line,
/// far from an obtuse corner (11.5 mm at 170 degrees, r 2); its tool used to run on only r + 1 from there and left part of
/// its round inside the union: 50.4177 removed against 50.6347 for 2 and 2 at 150 degrees, 44.1988 against 49.2625 at 170
/// (10% of the change), built with no warning. It now runs on to the first edge's wall, as that wall stood before the
/// feature. The check refuses a corner of two rounds that is not their union.
#[test]
fn two_rounds_of_two_radii_at_an_obtuse_corner_are_their_union() {
    let mut bad = vec![];
    for theta in [120.0f64, 135.0, 150.0, 170.0] {
        let t = theta.to_radians();
        let (dx, dy) = (-t.cos(), t.sin());
        let (base, _) = corner_prism(theta);
        let bare = run(&base);
        let b0 = bare.body.clone().expect("prism");
        let v0 = bare.vol();
        let vtx = Vec3::new(40.0, 0.0, 10.0);
        let nf = |n: &str| b0.planar_normal(b0.find_face(n).unwrap()).normalize();
        let (nt, na, nb) = (nf("F2.C1"), nf("F2.S.e1"), nf("F2.S.e2"));
        let dir = |a: Vec3, b: Vec3| a.cross(b).normalize();
        let removed = |ra: f64, rb: f64| -> Result<(f64, Run), String> {
            let picks = format!(
                r#"{{"faces":["F2.C1","F2.S.e1"],"at":[36,0,10],"radius":{ra}}},{{"faces":["F2.C1","F2.S.e2"],"at":[{},{},10],"radius":{rb}}}"#,
                40.0 + 4.0 * dx,
                4.0 * dy
            );
            let c = run(&with(base.clone(), fillet(&picks, &format!(r#""radius":{ra}"#))));
            // (at 170 degrees the top is 3.5 wide: rounds of 2 and 2 run off it, `blendRanOffFace`)
            let x = c.built(&["cornerNotTangent", "blendRanOffFace"])?;
            Ok((v0 - x, c))
        };
        let eq2 = match removed(2.0, 2.0) {
            Ok((x, _)) => x,
            Err(e) => {
                eprintln!("{theta} degrees, radii 2/2: {e}");
                bad.push(format!("{theta} degrees, radii 2/2: {e}"));
                f64::NAN
            }
        };
        for (ra, rb) in [(2.0f64, 2.002f64), (2.002, 2.0), (2.0, 3.0), (3.0, 2.0), (1.0, 2.0), (2.0, 1.0)] {
            let case = format!("{theta} degrees, radii {ra}/{rb}");
            match removed(ra, rb) {
                Ok((got, c)) => {
                    let edges = [(dir(nt, na), nt, na, ra), (dir(nt, nb), nt, nb, rb)];
                    let (n1, mut wrong) = union_disagreement(&b0, c.body.as_ref().unwrap(), vtx, 2.0 * ra.max(rb), &edges);
                    // (along each edge, away from the vertex: -x for edge A, the slanted direction for edge B, out to 2 r
                    // short of edge B's far end)
                    let along = [(-Vec3::X, nt, na, ra), (Vec3::new(dx, dy, 0.0), nt, nb, rb)];
                    let reach = (ra.max(rb) / t.sin() + 2.0 * ra.max(rb)).min(20.0 - 2.0 * ra.max(rb));
                    let (n2, w2) = union_disagreement_along(&b0, c.body.as_ref().unwrap(), vtx, reach, &along);
                    wrong.extend(w2);
                    let n = n1 + n2;
                    eprintln!("{case}: removed {got:.9} (2/2: {eq2:.9}), {n} points, {} disagree with the union {:?}", wrong.len(), &wrong[..wrong.len().min(3)]);
                    let step = (ra.max(rb) - 2.0).abs() < 0.01 && (ra.min(rb) - 2.0).abs() < 1e-12;
                    if n < 500 || !wrong.is_empty() || (step && !(got > eq2 && got - eq2 < 0.1)) {
                        bad.push(format!("{case}: removed {got:.9} (2/2: {eq2:.9}), {n} points, {} disagree", wrong.len()));
                    }
                }
                Err(e) => {
                    eprintln!("{case}: {e}");
                    bad.push(format!("{case}: {e}"));
                }
            }
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

/// The four top edges of a box (192.87 by 155.27, 39.64 tall) at r 0.68, each corner square with the vertical edge
/// sharp: `k90 r^2 P - 8 M`, two moments per corner. The corner check took one classifier ray's word for a point 0.5
/// inside the mitre of a corner, read it as outside, and refused this right body.
#[test]
fn four_rounds_around_the_top_of_a_box_build() {
    let (w, d, h, r) = (192.87, 155.27, 39.64, 0.68);
    let base = prism(&[(0.0, 0.0), (w, 0.0), (w, d), (0.0, d)], h);
    let picks = format!(
        r#"{{"faces":["F2.C1","F2.S.e1"],"at":[{},0,{h}]}},{{"faces":["F2.C1","F2.S.e2"],"at":[{w},{},{h}]}},{{"faces":["F2.C1","F2.S.e3"],"at":[{},{d},{h}]}},{{"faces":["F2.C1","F2.S.e4"],"at":[0,{},{h}]}}"#,
        w / 2.0,
        d / 2.0,
        w / 2.0,
        d / 2.0
    );
    let bare = run(&base).vol();
    let c = run(&with(base, fillet(&picks, &format!(r#""radius":{r}"#))));
    let got = bare - c.built(&[]).unwrap_or_else(|e| panic!("{e}"));
    let want = K90 * r * r * 2.0 * (w + d) - 8.0 * moment(r);
    eprintln!("box top r {r}: removed {got:.9}, closed form {want:.9}");
    assert!((got - want).abs() < 1e-6 * want + 1e-7, "removed {got}, want {want}");
}

/// A short second edge at an obtuse corner: outline (0, 0), (40, 0), the point `l` along the direction `180 - theta`
/// from +x, straight up to y 10 and back, 10 tall. Picks: the long edge A and the short edge B, radii `ra` and `rb`.
/// Before the corner refusal, 150 degrees with B 3 long and radii 2/2.002 removed 34.998 against 36.927 for 2/2 (the
/// round of B kept about 2 mm3 with no warning), and the corner check skipped the corner (the edge too short to judge it).
fn short_edge_corner(theta: f64, l: f64, ra: f64, rb: f64) -> (Run, f64) {
    let t = theta.to_radians();
    let (dx, dy) = (-t.cos(), t.sin());
    let q = (40.0 + l * dx, l * dy);
    let base = prism(&[(0.0, 0.0), (40.0, 0.0), q, (q.0, 10.0), (0.0, 10.0)], 10.0);
    let bare = run(&base).vol();
    let picks = format!(
        r#"{{"faces":["F2.C1","F2.S.e1"],"at":[37,0,10],"radius":{ra}}},{{"faces":["F2.C1","F2.S.e2"],"at":[{},{},10],"radius":{rb}}}"#,
        40.0 + 0.5 * l * dx,
        0.5 * l * dy
    );
    (run(&with(base, fillet(&picks, &format!(r#""radius":{ra}"#)))), bare)
}

/// Rounds of two radii at a corner whose second edge is too short for the corner check are refused with the reason;
/// one radius there builds (its corner is the mitre of the two rounds).
#[test]
fn two_radii_at_a_short_obtuse_edge_are_refused() {
    let mut bad = vec![];
    for (theta, l, ra, rb) in [(150.0, 3.0, 2.0, 2.002), (150.0, 3.0, 2.002, 2.0), (170.0, 3.0, 2.0, 2.002), (170.0, 3.0, 1.0, 3.0), (170.0, 6.0, 2.0, 2.002), (150.0, 6.0, 3.0, 1.0)] {
        let (c, bare) = short_edge_corner(theta, l, ra, rb);
        let case = format!("{theta} degrees, edge {l}, radii {ra}/{rb}");
        match c.refusal() {
            Some(e) if e.starts_with("blendUnsupported") || e.starts_with("blendVolumeMismatch") => eprintln!("{case}: {e}"),
            Some(e) => bad.push(format!("{case}: refused with another code: {e}")),
            None => bad.push(format!("{case}: built, removing {:.6}", bare - c.vol())),
        }
        let (e, bare) = short_edge_corner(theta, l, ra, ra);
        match e.built(&["cornerNotTangent", "blendRanOffFace"]) {
            Ok(v) => eprintln!("{theta} degrees, edge {l}, radii {ra}/{ra}: removed {:.6}", bare - v),
            Err(x) => bad.push(format!("{theta} degrees, edge {l}, radii {ra}/{ra}: {x}")),
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

/// A regular 12-gon (circumradius 20, 10 tall) with every top edge picked, radii alternating 3, 1 or 1, 3: the same
/// body turned by one edge. Built, 3/1 removed 150.299 and 1/3 150.986; the corners (edges 10.35 long) are too short
/// for the corner check, so both are refused, or else both must remove the same.
#[test]
fn a_twelve_gon_with_alternating_radii_is_the_same_both_ways() {
    let n = 12;
    let pts: Vec<(f64, f64)> = (0..n).map(|k| {
        let a = std::f64::consts::TAU * k as f64 / n as f64;
        (20.0 * a.cos(), 20.0 * a.sin())
    }).collect();
    let base = prism(&pts, 10.0);
    let bare = run(&base).vol();
    let go = |first: f64, second: f64| {
        let picks: Vec<String> = (0..n)
            .map(|k| {
                let (p, q) = (pts[k], pts[(k + 1) % n]);
                let r = if k % 2 == 0 { first } else { second };
                format!(r#"{{"faces":["F2.C1","F2.S.e{}"],"at":[{},{},10],"radius":{r}}}"#, k + 1, 0.5 * (p.0 + q.0), 0.5 * (p.1 + q.1))
            })
            .collect();
        run(&with(base.clone(), fillet(&picks.join(","), &format!(r#""radius":{first}"#))))
    };
    let (a, b) = (go(3.0, 1.0), go(1.0, 3.0));
    eprintln!("12-gon 3/1: {:?} {:.6}; 1/3: {:?} {:.6}", a.refusal(), bare - a.vol(), b.refusal(), bare - b.vol());
    match (a.refusal(), b.refusal()) {
        (Some(x), Some(y)) => assert!(x.starts_with("blendUnsupported") && y.starts_with("blendUnsupported"), "{x} / {y}"),
        (None, None) => {
            let (va, vb) = (a.built(&["cornerNotTangent"]).unwrap(), b.built(&["cornerNotTangent"]).unwrap());
            assert!((va - vb).abs() < 1e-6 * bare, "3/1 removes {}, 1/3 removes {}", bare - va, bare - vb);
        }
        (x, y) => panic!("one refused, one built: {x:?} / {y:?}"),
    }
}

/// The equal-distance chamfer at a leaning end face runs on until the plane has cut its whole section and is cut there:
/// section `d^2 / 2`, centroid `d / 3` from each leg, so `d^2 / 2 (40 + ta d / 3)`. Stopped `d + 1` past the vertex it left
/// a notch in front of the face leaning 80 degrees (194.10 removed against 205.52 at d 3).
#[test]
fn a_chamfer_runs_through_a_leaning_end_face() {
    let mut bad = vec![];
    for a in [30.0f64, 60.0, 80.0, 85.0] {
        let (base, ta, _) = leaning_prism(a, 0.0);
        let v0 = run(&base).built(&[]).expect("prism");
        for d in [1.0f64, 3.0] {
            let want = 0.5 * d * d * (40.0 + ta * d / 3.0);
            let c = run(&with(base.clone(), format!(r#"{{"type":"chamfer","id":"F9","distance":{d},"edges":[{TOP_FRONT}]}}"#)));
            match c.built(&[]).map(|x| v0 - x) {
                Ok(got) => {
                    eprintln!("chamfer lean {a} d {d}: removed {got:.9}, exact {want:.9}");
                    if (got - want).abs() > 1e-6 * want {
                        bad.push(format!("lean {a} d {d}: removed {got}, exact {want}"));
                    }
                }
                Err(e) => bad.push(format!("lean {a} d {d}: {e}")),
            }
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

/// The two-distance fillet (variable-section builder) at a leaning end face, distances unequal. Its section is the affine
/// image of the 90 degree round: the region between the legs `d1` (on the top face, toward +y) and `d2` (down the front
/// face) outside the quarter ellipse tangent to both there, area `k90 d1 d2`, centroid `c90 d1` from the front face. The
/// far end plane `x = 40 + y ta` depends on y alone, so the removed volume is `k90 d1 d2 (40 + ta c90 d1)` (Cavalieri along
/// x). Stopped `rmax + 1` past the vertex it left a notch in front of a far-leaning face (82.26 against 84.60 at 80 degrees,
/// 3/3). Either matches to 1e-6 or is refused by name; a body off the closed form fails.
#[test]
fn a_two_distance_fillet_runs_through_a_leaning_end_face() {
    let mut bad = vec![];
    for a in [30.0f64, 60.0, 80.0, 85.0] {
        let (base, ta, _) = leaning_prism(a, 0.0);
        let v0 = run(&base).built(&[]).expect("prism");
        for (d1, d2) in [(3.0f64, 1.5f64), (1.5, 3.0), (1.0, 2.5)] {
            let want = K90 * d1 * d2 * (40.0 + ta * c90() * d1);
            let c = run(&with(
                base.clone(),
                format!(r#"{{"type":"fillet","id":"F9","filletType":"distances","distance":{d1},"distance2":{d2},"edges":[{TOP_FRONT}]}}"#),
            ));
            match (c.refusal(), c.built(&[]).map(|x| v0 - x)) {
                (Some(e), _) if e.starts_with("blendUnsupported") => eprintln!("two-distance lean {a} {d1}/{d2}: refused: {e}"),
                (_, Ok(got)) => {
                    eprintln!("two-distance lean {a} {d1}/{d2}: removed {got:.9}, exact {want:.9}");
                    if (got - want).abs() > 1e-6 * want {
                        bad.push(format!("lean {a} {d1}/{d2}: removed {got}, exact {want}"));
                    }
                }
                (_, Err(e)) => bad.push(format!("lean {a} {d1}/{d2}: {e}")),
            }
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

/// The same on the step prism (the end face only 0.5 deep, the body going on beyond it): the two-distance round stops at
/// the end face's plane. Run on alone, it carved the step.
#[test]
fn a_two_distance_fillet_stops_at_the_plane_of_a_short_leaning_end_face() {
    let mut bad = vec![];
    // (a square short end face, lean 0, is not covered: there the plain run-on still carves the step, as before)
    for a in [-45.0f64, 30.0, 60.0, 80.0, 85.0] {
        for (d1, d2) in [(3.0f64, 1.5f64), (1.5, 3.0)] {
            let (base, t) = step_prism(a);
            let bare = run(&base);
            let v0 = bare.built(&[]).expect("step prism");
            // `int_0^d1 h(y) min(40 + y t, 70) dy` with `h = d2 (1 - sin p)` at `y = d1 (1 - cos p)`, by Simpson
            let n = 20_000;
            let hh = std::f64::consts::FRAC_PI_2 / n as f64;
            let f = |p: f64| d2 * (1.0 - p.sin()) * (40.0 + d1 * (1.0 - p.cos()) * t).min(70.0) * d1 * p.sin();
            let mut want = f(0.0) + f(std::f64::consts::FRAC_PI_2);
            for i in 1..n {
                want += f(i as f64 * hh) * if i % 2 == 1 { 4.0 } else { 2.0 };
            }
            want *= hh / 3.0;
            let c = run(&with(
                base,
                format!(r#"{{"type":"fillet","id":"F9","filletType":"distances","distance":{d1},"distance2":{d2},"edges":[{TOP_FRONT}]}}"#),
            ));
            match (c.refusal(), c.built(&[]).map(|x| v0 - x)) {
                (Some(e), _) if e.starts_with("blendUnsupported") => eprintln!("two-distance step {a} {d1}/{d2}: refused: {e}"),
                (_, Ok(got)) => {
                    let (tot, carved) = carved_beyond_the_end_plane(bare.body.as_ref().unwrap(), c.body.as_ref().unwrap(), a, d1.max(d2));
                    eprintln!("two-distance step {a} {d1}/{d2}: removed {got:.9} vs {want:.9}, {} of {tot} points beyond the plane taken", carved.len());
                    if (got - want).abs() > 1e-6 * want || !carved.is_empty() {
                        bad.push(format!("step {a} {d1}/{d2}: removed {got}, exact {want}, {} points beyond the plane taken", carved.len()));
                    }
                }
                (_, Err(e)) => bad.push(format!("step {a} {d1}/{d2}: {e}")),
            }
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}
