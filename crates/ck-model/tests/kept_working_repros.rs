//! Cases that were reported as likely failures and turned out to work; kept here so they stay working.
//! Every expected number comes from a closed form or from a computation done in this file, not from the kernel.
//!
//! 1. moveFace of the flat of a cut torus stays a torus (Pappus).
//! 2. surfaceOffset of a U-shaped surface inward past half its narrow width is refused, not unbounded.
//! 3. shell of a profile whose two Bezier curves meet 0.25 degrees off tangent (offset area integrated here).
//! 4. variable fillet with a middle radius slightly off the end-to-end line (section integral).
//! 5. STEP import of an inside-out void next to a face with more than 4096 control points.
//! 6. mass properties of spline faces with many knot spans, whole and holed, against their own integrals.
use ck_model::features::{import_step, Brep};
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;
use std::f64::consts::{FRAC_PI_4, PI};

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

struct Out {
    brep: Brep,
    /// "feature:code"
    errors: Vec<String>,
}

fn run(features: &[&str]) -> Out {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::parse(&src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errors = r.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect();
    Out { brep: ex.0, errors }
}

fn volume(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

fn check_valid(b: &Body, what: &str) {
    let iss = ck_check::validate(b, 1e-3);
    assert!(iss.is_empty(), "{what}: {:?}", iss.iter().take(4).map(|i| format!("{} {}", i.code, i.detail)).collect::<Vec<_>>());
}

/// Volume of a clean, valid regen.
fn built(o: &Out, what: &str) -> f64 {
    assert!(o.errors.is_empty(), "{what}: {:?}", o.errors);
    let b = o.brep.body.as_ref().unwrap();
    check_valid(b, what);
    volume(b)
}

#[track_caller]
fn close(got: f64, want: f64, tol: f64, what: &str) {
    eprintln!("{what}: {got:.9} want {want:.9} diff {:.3e}", got - want);
    assert!((got - want).abs() <= tol, "{what}: {got} want {want} (diff {:e})", got - want);
}

// ---- 1. torus flat ----

/// Tube r 4 at R 10 about Z, only the part with z >= 1: an arc and its chord in the XZ plane, revolved.
fn cut_torus() -> [String; 3] {
    let s = 15f64.sqrt();
    let (a, b) = (10.0 + s, 10.0 - s);
    [
        r#"{"type":"plane","id":"F1","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,0,1]}"#.into(),
        format!(
            r#"{{"type":"sketch","id":"F2","plane":{{"kind":"feature","id":"F1"}},
              "points":[{{"id":"c","x":10,"y":0}},{{"id":"a","x":{a},"y":1}},{{"id":"b","x":{b},"y":1}},{{"id":"a0","x":0,"y":0}},{{"id":"a1","x":0,"y":1}}],
              "entities":[{{"type":"arc","id":"e1","c":"c","p1":"a","p2":"b"}},{{"type":"line","id":"e2","p1":"b","p2":"a"}},
                          {{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}}],"constraints":[]}}"#
        ),
        r#"{"type":"revolve","id":"F3","op":"add","sketch":"F2","axis":"ax","angle":360}"#.into(),
    ]
}

/// Pappus: the circle segment above height `z` (r = 4) swept at radius 10.
fn torus_above(z: f64) -> f64 {
    2.0 * PI * 10.0 * (16.0 * (z / 4.0).acos() - z * (16.0 - z * z).sqrt())
}

#[test]
fn moving_the_flat_of_a_cut_torus_keeps_the_torus() {
    let [p, s, r] = cut_torus();
    close(built(&run(&[&p, &s, &r]), "base"), torus_above(1.0), 1e-6, "base");
    // the flat faces down, so a positive distance lowers it
    close(torus_above(-2.0), 2540.827, 1e-3, "formula at +3");
    for d in [3.0, 1.0, -1.0] {
        let m = format!(r#"{{"type":"moveFace","id":"F4","faces":["F3.S.e2"],"mode":"offset","distance":{d}}}"#);
        close(built(&run(&[&p, &s, &r, &m]), "moved"), torus_above(1.0 - d), 1e-6, &format!("flat moved {d}"));
    }
}

// ---- 2. U surface offset ----

const U_SKETCH: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},
  "points":[{"id":"a","x":0,"y":10},{"id":"b","x":0,"y":0},{"id":"c","x":2,"y":0},{"id":"d","x":2,"y":10}],
  "entities":[{"type":"line","id":"e1","p1":"a","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"c"},{"type":"line","id":"e3","p1":"c","p2":"d"}],"constraints":[]}"#;
const U_SURF: &str = r#"{"type":"surfaceExtrude","id":"F2","sketch":"F1","end":"blind","depth":10}"#;

#[test]
fn inward_offset_of_a_narrow_u_surface_is_bounded_or_refused() {
    // negative distance is inward here
    let offset = |d: f64| run(&[U_SKETCH, U_SURF, &format!(r#"{{"type":"surfaceOffset","id":"F3","surface":"F2","distance":{d}}}"#)]);
    for d in [-1.0, -1.1, -3.0] {
        let o = offset(d);
        assert_eq!(o.errors, ["F3:offsetDegenerate"], "{d}");
        assert!(o.brep.surfs.iter().all(|s| s.0 != "F3"), "{d}: a refused offset left a surface");
    }
    let d = 0.9;
    let o = offset(-d);
    assert!(o.errors.is_empty(), "{:?}", o.errors);
    let s = &o.brep.surfs.iter().find(|s| s.0 == "F3").expect("surface F3").1;
    // two walls of 10 - d and a bottom of 2 - 2d, all 10 deep
    close(ck_topo::mass::mass_props(s).area, 10.0 * (2.0 * (10.0 - d) + (2.0 - 2.0 * d)), 1e-6, "offset area");
    let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
    for v in s.vertex_ids() {
        let p = s.vertex(v).p;
        for (k, x) in [p.x, p.y, p.z].into_iter().enumerate() {
            lo[k] = lo[k].min(x);
            hi[k] = hi[k].max(x);
        }
    }
    for (k, (a, b)) in [(d, 2.0 - d), (d, 10.0), (0.0, 10.0)].into_iter().enumerate() {
        close(lo[k], a, 1e-6, "low corner");
        close(hi[k], b, 1e-6, "high corner");
    }
}

// ---- 3. shell of the two-Bezier profile ----

type P2 = [f64; 2];
/// Profile pieces as cubic Beziers, counterclockwise (the two lines are degree-elevated).
fn profile() -> [[P2; 4]; 4] {
    let line = |a: P2, b: P2| {
        let at = |t: f64| [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
        [a, at(1.0 / 3.0), at(2.0 / 3.0), b]
    };
    [
        [[0.0, 0.0], [7.0, 0.0], [13.0, 1.5], [17.0, 4.5]],
        [[17.0, 4.5], [20.9869, 7.5174], [23.0, 12.0], [24.0, 18.0]],
        line([24.0, 18.0], [0.0, 18.0]),
        line([0.0, 18.0], [0.0, 0.0]),
    ]
}

/// Point and derivative of the curve moved `t` to the left of travel (into a counterclockwise loop).
fn offset_at(c: &[P2; 4], t: f64, s: f64) -> (P2, P2) {
    let u = 1.0 - s;
    let comb = |w: [f64; 4], k: usize| (0..4).map(|i| w[i] * c[i][k]).sum::<f64>();
    let at = |w: [f64; 4]| [comb(w, 0), comb(w, 1)];
    let p = at([u * u * u, 3.0 * u * u * s, 3.0 * u * s * s, s * s * s]);
    let d = at([-3.0 * u * u, 3.0 * u * u - 6.0 * u * s, 6.0 * u * s - 3.0 * s * s, 3.0 * s * s]);
    let dd = at([6.0 * u, 6.0 * s - 12.0 * u, 6.0 * u - 12.0 * s, 6.0 * s]);
    let l = d[0].hypot(d[1]);
    let k = (d[0] * dd[1] - d[1] * dd[0]) / (l * l * l);
    ([p[0] - t * d[1] / l, p[1] + t * d[0] / l], [d[0] * (1.0 - t * k), d[1] * (1.0 - t * k)])
}

/// Area inside the profile offset inward by `t`: each offset curve is trimmed where it meets its neighbour (every
/// corner is convex, so the offsets cross), then Green's theorem over the trimmed pieces.
fn inner_area(t: f64) -> f64 {
    let c = profile();
    let mut range = [(0.0, 1.0); 4];
    for i in 0..4 {
        let j = (i + 1) % 4;
        let (mut a, mut b) = (1.0, 0.0);
        for _ in 0..50 {
            let ((p, dp), (q, dq)) = (offset_at(&c[i], t, a), offset_at(&c[j], t, b));
            let (rx, ry) = (p[0] - q[0], p[1] - q[1]);
            let det = dq[0] * dp[1] - dp[0] * dq[1];
            a -= (dq[0] * ry - dq[1] * rx) / det;
            b -= (dp[0] * ry - dp[1] * rx) / det;
        }
        let (p, q) = (offset_at(&c[i], t, a).0, offset_at(&c[j], t, b).0);
        assert!((p[0] - q[0]).hypot(p[1] - q[1]) < 1e-10, "corner {i} at t {t} did not converge");
        range[i].1 = a;
        range[j].0 = b;
    }
    let mut area = 0.0;
    for (curve, (a, b)) in c.iter().zip(range) {
        let h = (b - a) / 256.0;
        for k in 0..256 {
            for (x, w) in gauss3() {
                let (p, d) = offset_at(curve, t, a + h * (k as f64 + x));
                area += 0.5 * w * h * (p[0] * d[1] - p[1] * d[0]);
            }
        }
    }
    area
}

/// 3-point Gauss rule on 0..1 (exact to degree 5).
fn gauss3() -> [(f64, f64); 3] {
    let o = 0.5 * 0.6f64.sqrt();
    [(0.5 - o, 5.0 / 18.0), (0.5, 8.0 / 18.0), (0.5 + o, 5.0 / 18.0)]
}

#[test]
fn shell_of_a_nearly_tangent_bezier_profile_matches_the_offset_area() {
    let pts: Vec<String> = [[0.0, 0.0], [7.0, 0.0], [13.0, 1.5], [17.0, 4.5], [20.9869, 7.5174], [23.0, 12.0], [24.0, 18.0], [0.0, 18.0]]
        .iter()
        .enumerate()
        .map(|(i, p)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, p[0], p[1]))
        .collect();
    let sk = format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{}],"constraints":[],"entities":[
          {{"type":"cvspline","id":"e1","degree":3,"pts":["p0","p1","p2","p3"]}},
          {{"type":"cvspline","id":"e2","degree":3,"pts":["p3","p4","p5","p6"]}},
          {{"type":"line","id":"e3","p1":"p6","p2":"p7"}},{{"type":"line","id":"e4","p1":"p7","p2":"p0"}}]}}"#,
        pts.join(",")
    );
    let ex = r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#;
    let a0 = inner_area(0.0);
    let v0 = 10.0 * a0;
    close(built(&run(&[&sk, ex]), "base"), v0, 1e-4, "base");
    for t in [1.0, 2.0, 3.0] {
        let a = inner_area(t);
        for (faces, want) in [
            (r#""F2.C1""#, v0 - (10.0 - t) * a),
            (r#""F2.C1","F2.C0""#, v0 - 10.0 * a),
            ("", v0 - (10.0 - 2.0 * t) * a),
        ] {
            let sh = format!(r#"{{"type":"shell","id":"F3","faces":[{faces}],"thickness":{t},"outward":false}}"#);
            let what = format!("shell t {t} open [{faces}]");
            // the spline offset is fitted, not exact
            close(built(&run(&[&sk, ex, &sh]), &what), want, 1e-5 * want, &what);
        }
    }
}

// ---- 4. variable fillet ----

#[test]
fn a_middle_radius_just_off_the_line_is_not_smoothed_away() {
    let sk = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},
      "points":[{"id":"p0","x":0,"y":0},{"id":"p1","x":60,"y":0},{"id":"p2","x":60,"y":40},{"id":"p3","x":0,"y":40}],
      "entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},
                  {"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"}],"constraints":[]}"#;
    let ex = r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":25}"#;
    for (mid, stated) in [(2.19, 59956.082), (2.30, 59953.961)] {
        // each section across the 40 mm edge loses (1 - pi/4) r^2; r is linear on each half, 1.5 -> mid -> 3
        let half = |a: f64, b: f64| 20.0 * (a * a + a * b + b * b) / 3.0;
        let want = 60000.0 - (1.0 - FRAC_PI_4) * (half(1.5, mid) + half(mid, 3.0));
        close(want, stated, 1e-3, "section integral");
        let f = format!(
            r#"{{"type":"fillet","id":"F3","filletType":"variable","radii":[1.5,3],"points":[{{"at":0.5,"radius":{mid}}}],
              "edges":[{{"faces":["F2.C1","F2.S.e2"],"at":[60,0.5,25]}}]}}"#
        );
        close(built(&run(&[sk, ex, &f]), "variable fillet"), want, 1e-3, &format!("middle radius {mid}"));
    }
}

// ---- 5. STEP: inside-out void beside a face with 17 x 241 = 4097 poles ----

const NU: usize = 17;
const NV: usize = 241;
const BUMP: f64 = 0.5;
const SIZE: [f64; 3] = [10.0, 40.94, 10.5];

#[derive(Clone, Copy, PartialEq, Debug)]
enum Void {
    None,
    /// faces point into the cavity, as the format asks
    Correct,
    /// faces point out of the void cube
    InsideOut,
    /// faces point out of the cube, the oriented shell flag reverses them
    ReversedFlag,
}

#[derive(Default)]
struct Step {
    lines: Vec<String>,
}

fn real(x: f64) -> String {
    format!("{x:?}")
}

impl Step {
    fn add(&mut self, s: String) -> String {
        let id = format!("#{}", self.lines.len() + 1);
        self.lines.push(format!("{id}={s};"));
        id
    }
    fn point(&mut self, p: [f64; 3]) -> String {
        self.add(format!("CARTESIAN_POINT('',({},{},{}))", real(p[0]), real(p[1]), real(p[2])))
    }
    fn dir(&mut self, p: [f64; 3]) -> String {
        self.add(format!("DIRECTION('',({},{},{}))", real(p[0]), real(p[1]), real(p[2])))
    }

    /// The closed shell of the box lo..hi; `curved` makes its top a B-spline with raised inner poles.
    fn boxed(&mut self, lo: [f64; 3], hi: [f64; 3], curved: Option<(usize, usize)>, inward: bool) -> String {
        let at = |i: usize| [0, 1, 2].map(|k| if (i >> k) & 1 == 1 { hi[k] } else { lo[k] });
        let verts: Vec<String> = (0..8)
            .map(|i| {
                let p = self.point(at(i));
                self.add(format!("VERTEX_POINT('',{p})"))
            })
            .collect();
        let mut edges = std::collections::HashMap::new();
        // corners counterclockwise seen from outside, outward normal, x axis
        let faces: [([usize; 4], [f64; 3], [f64; 3]); 6] = [
            ([0, 2, 3, 1], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]),
            ([4, 5, 7, 6], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
            ([0, 1, 5, 4], [0.0, -1.0, 0.0], [1.0, 0.0, 0.0]),
            ([2, 6, 7, 3], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]),
            ([0, 4, 6, 2], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
            ([1, 3, 7, 5], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
        ];
        let mut ids = vec![];
        for (fi, (mut c, z, x)) in faces.into_iter().enumerate() {
            if inward {
                c.reverse();
            }
            let mut oes = vec![];
            for j in 0..4 {
                let (a, b) = (c[j], c[(j + 1) % 4]);
                let (s, t) = (a.min(b), a.max(b));
                let id = match edges.get(&(s, t)) {
                    Some(id) => String::clone(id),
                    None => {
                        let (p, q) = (at(s), at(t));
                        let d = [q[0] - p[0], q[1] - p[1], q[2] - p[2]];
                        let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                        let origin = self.point(p);
                        let dir = self.dir(d.map(|v| v / l));
                        let vec = self.add(format!("VECTOR('',{dir},1.)"));
                        let line = self.add(format!("LINE('',{origin},{vec})"));
                        let id = self.add(format!("EDGE_CURVE('',{},{},{line},.T.)", verts[s], verts[t]));
                        edges.insert((s, t), id.clone());
                        id
                    }
                };
                let sense = if a == s { ".T." } else { ".F." };
                oes.push(self.add(format!("ORIENTED_EDGE('',*,*,{id},{sense})")));
            }
            let lp = self.add(format!("EDGE_LOOP('',({}))", oes.join(",")));
            let bound = self.add(format!("FACE_OUTER_BOUND('',{lp},.T.)"));
            let spline = curved.is_some() && fi == 1;
            let surf = if spline {
                let (nu, nv) = curved.unwrap();
                let mut net = vec![];
                for i in 0..nu {
                    let mut row = vec![];
                    for j in 0..nv {
                        let inner = i > 0 && j > 0 && i < nu - 1 && j < nv - 1;
                        row.push(self.point([
                            lo[0] + (hi[0] - lo[0]) * i as f64 / (nu - 1) as f64,
                            lo[1] + (hi[1] - lo[1]) * j as f64 / (nv - 1) as f64,
                            hi[2] + if inner { BUMP } else { 0.0 },
                        ]));
                    }
                    net.push(format!("({})", row.join(",")));
                }
                let knots = |n: usize| {
                    let spans = n - 3;
                    let mult: Vec<String> = (0..=spans).map(|k| if k == 0 || k == spans { "4".into() } else { "1".into() }).collect();
                    let k: Vec<String> = (0..=spans).map(|k| real(k as f64 / spans as f64)).collect();
                    (mult.join(","), k.join(","))
                };
                let ((mu, ku), (mv, kv)) = (knots(nu), knots(nv));
                self.add(format!(
                    "B_SPLINE_SURFACE_WITH_KNOTS('',3,3,({}),.UNSPECIFIED.,.F.,.F.,.F.,({mu}),({mv}),({ku}),({kv}),.UNSPECIFIED.)",
                    net.join(",")
                ))
            } else {
                let o = self.point(at(c[0]));
                let n = self.dir(if inward { z.map(|v| 0.0 - v) } else { z });
                let x = self.dir(x);
                let ax = self.add(format!("AXIS2_PLACEMENT_3D('',{o},{n},{x})"));
                self.add(format!("PLANE('',{ax})"))
            };
            let sense = if spline && inward { ".F." } else { ".T." };
            ids.push(self.add(format!("ADVANCED_FACE('',({bound}),{surf},{sense})")));
        }
        self.add(format!("CLOSED_SHELL('',({}))", ids.join(",")))
    }
}

/// A block with a bumped B-spline top, optionally with a 4 mm cube void.
fn step_block(void: Void, nu: usize, nv: usize) -> String {
    let mut f = Step::default();
    let outer = f.boxed([0.0; 3], SIZE, Some((nu, nv)), false);
    let solid = if void == Void::None {
        f.add(format!("MANIFOLD_SOLID_BREP('b',{outer})"))
    } else {
        let inner = f.boxed([3.0, 18.0, 3.0], [7.0, 22.0, 7.0], None, void == Void::Correct);
        let flag = if void == Void::ReversedFlag { ".F." } else { ".T." };
        let o = f.add(format!("ORIENTED_CLOSED_SHELL('',*,{inner},{flag})"));
        f.add(format!("BREP_WITH_VOIDS('b',{outer},({o}))"))
    };
    let mm = f.add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))".into());
    let ctx = f.add(format!("(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT(({mm}))REPRESENTATION_CONTEXT('',''))"));
    f.add(format!("ADVANCED_BREP_SHAPE_REPRESENTATION('',({solid}),{ctx})"));
    format!(
        "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\nFILE_NAME('','',(''),(''),'','','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n{}\nENDSEC;\nEND-ISO-10303-21;\n",
        f.lines.join("\n")
    )
}

/// Integral over 0..1 of (sum of the inner basis functions) times dx/du, for a clamped uniform cubic with `n` poles
/// evenly spread over `len`. Degree 5 on each span, so the Gauss rule is exact.
fn inner_weight(n: usize, len: f64) -> f64 {
    let spans = n - 3;
    let knot: Vec<f64> = (0..n + 4).map(|i| (i.saturating_sub(3).min(spans)) as f64 / spans as f64).collect();
    // Cox-de Boor
    fn basis(k: &[f64], i: usize, p: usize, u: f64) -> f64 {
        if p == 0 {
            return if k[i] <= u && u < k[i + 1] { 1.0 } else { 0.0 };
        }
        let term = |num: f64, den: f64, b: usize| if den == 0.0 { 0.0 } else { num / den * basis(k, b, p - 1, u) };
        term(u - k[i], k[i + p] - k[i], i) + term(k[i + p + 1] - u, k[i + p + 1] - k[i + 1], i + 1)
    }
    let pole = |i: usize| len * i as f64 / (n - 1) as f64;
    let mut sum = 0.0;
    for span in 0..spans {
        for (x, w) in gauss3() {
            let u = (span as f64 + x) / spans as f64;
            // only the four functions of this span are non-zero
            let inner: f64 = (span..span + 4).filter(|&i| i > 0 && i < n - 1).map(|i| basis(&knot, i, 3, u)).sum();
            let dx: f64 = (span..span + 3).map(|i| 3.0 * (pole(i + 1) - pole(i)) / (knot[i + 4] - knot[i + 1]) * basis(&knot, i + 1, 2, u)).sum();
            sum += w / spans as f64 * inner * dx;
        }
    }
    sum
}

#[test]
fn inside_out_void_beside_a_4097_pole_face_subtracts() {
    assert_eq!(NU * NV, 4097);
    let solid = SIZE[0] * SIZE[1] * SIZE[2] + BUMP * inner_weight(NU, SIZE[0]) * inner_weight(NV, SIZE[1]);
    for heal in [true, false] {
        let mut plain = 0.0;
        for void in [Void::None, Void::Correct, Void::InsideOut, Void::ReversedFlag] {
            let what = format!("{void:?} heal {heal}");
            let (b, _) = import_step::read("F1", &step_block(void, NU, NV), heal).unwrap_or_else(|e| panic!("{what}: {}", e.code));
            assert_eq!(b.face_ids().count(), if void == Void::None { 6 } else { 12 }, "{what}");
            check_valid(&b, &what);
            if void == Void::None {
                plain = volume(&b);
                close(plain, solid, 1e-9 * solid, &what);
            } else {
                close(volume(&b), plain - 64.0, 1e-6, &what);
            }
        }
    }
}

// ---- 6. mass properties of a spline face with many knot spans, against its own integral ----

/// A clamped uniform cubic with `n` poles evenly spread over `len`: the coordinate x(u) and the sum of the inner basis
/// functions (the raised poles' share of the height), from Cox-de Boor.
struct Dir {
    n: usize,
    len: f64,
    knot: Vec<f64>,
}

impl Dir {
    fn new(n: usize, len: f64) -> Dir {
        let spans = n - 3;
        Dir { n, len, knot: (0..n + 4).map(|i| (i.saturating_sub(3).min(spans)) as f64 / spans as f64).collect() }
    }
    /// The non-zero basis functions of degree `p` at `u` in span `s`: indices s+3-p..=s+3.
    fn basis(&self, s: usize, p: usize, u: f64) -> [f64; 4] {
        let k = &self.knot;
        let mut b = [1.0, 0.0, 0.0, 0.0];
        let i = s + 3;
        for d in 1..=p {
            let mut saved = 0.0;
            for r in 0..d {
                let (lo, hi) = (k[i + r + 1 - d], k[i + r + 1]);
                let t = b[r] / (hi - lo);
                b[r] = saved + (hi - u) * t;
                saved = (u - lo) * t;
            }
            b[d] = saved;
        }
        b
    }
    fn span(&self, u: f64) -> usize {
        ((u * (self.n - 3) as f64) as usize).min(self.n - 4)
    }
    fn inner(&self, u: f64) -> f64 {
        let s = self.span(u);
        let b = self.basis(s, 3, u);
        (0..4).filter(|&j| s + j > 0 && s + j < self.n - 1).map(|j| b[j]).sum()
    }
    fn x(&self, u: f64) -> f64 {
        let s = self.span(u);
        let b = self.basis(s, 3, u);
        (0..4).map(|j| b[j] * self.len * (s + j) as f64 / (self.n - 1) as f64).sum()
    }
    fn u_of(&self, x: f64) -> f64 {
        let (mut a, mut z) = (0.0, 1.0);
        for _ in 0..60 {
            let m = 0.5 * (a + z);
            if self.x(m) < x {
                a = m;
            } else {
                z = m;
            }
        }
        0.5 * (a + z)
    }
    /// Integral of the inner-basis sum over the coordinate from `a` to `b`, span by span (degree 5 in u: exact).
    fn integral(&self, a: f64, b: f64) -> f64 {
        let (ua, ub) = (self.u_of(a), self.u_of(b));
        let spans = (self.n - 3) as f64;
        let mut sum = 0.0;
        for s in self.span(ua)..=self.span(ub) {
            let (lo, hi) = (ua.max(s as f64 / spans), ub.min((s + 1) as f64 / spans));
            for (g, w) in gauss3() {
                let u = lo + (hi - lo) * g;
                let d = self.basis(s, 2, u);
                let pole = self.len / (self.n - 1) as f64;
                let dx: f64 = (0..3).map(|j| 3.0 * pole / (self.knot[s + j + 4] - self.knot[s + j + 1]) * d[j]).sum();
                sum += w * (hi - lo) * self.inner(u) * dx;
            }
        }
        sum
    }
}

/// Integral of the top's height over the disc of radius `r` about (cx, cy): x = cx - r cos t (which removes the square
/// root at the ends), cut at the knots in x, `sub` five-fold Gauss panels per piece; the y integral is exact.
fn disc_integral(dx: &Dir, dy: &Dir, cx: f64, cy: f64, r: f64, sub: usize) -> f64 {
    let mut cuts = vec![0.0, PI];
    for k in 1..dx.n - 3 {
        let c = (cx - dx.x(k as f64 / (dx.n - 3) as f64)) / r;
        if c.abs() < 1.0 {
            cuts.push(c.acos());
        }
    }
    cuts.sort_by(f64::total_cmp);
    let mut sum = 0.0;
    for w in cuts.windows(2) {
        let h = (w[1] - w[0]) / sub as f64;
        for i in 0..sub {
            for (g, wg) in gauss3() {
                let t = w[0] + h * (i as f64 + g);
                let (x, half) = (cx - r * t.cos(), r * t.sin());
                let inner = SIZE[2] * 2.0 * half + BUMP * dx.inner(dx.u_of(x)) * dy.integral(cy - half, cy + half);
                sum += wg * h * r * t.sin() * inner;
            }
        }
    }
    sum
}

fn block(nu: usize, nv: usize) -> (Body, f64) {
    let (b, _) = import_step::read("F1", &step_block(Void::None, nu, nv), false).unwrap();
    let solid = SIZE[0] * SIZE[1] * SIZE[2] + BUMP * inner_weight(nu, SIZE[0]) * inner_weight(nv, SIZE[1]);
    (b, solid)
}

/// The mass volume within `tol` of `want`, and the coarse tier's (the boolean volume check) within 1e-8.
fn report(what: &str, b: &Body, want: f64, tol: f64) -> bool {
    let faces: Vec<_> = b.face_ids().collect();
    let (v, q) = (volume(b), ck_topo::mass::signed_volume_quick(b, &faces));
    eprintln!("{what}: mass err {:.3e} quick err {:.3e} of {want:.9}", v - want, q - want);
    (v - want).abs() <= tol * want && (q - want).abs() <= 1e-8 * want
}

#[test]
fn many_pole_spline_faces_have_their_true_volume() {
    let mut bad = vec![];
    for (nu, nv) in [(17, 17), (17, 61), (17, 121), (17, 241), (17, 601), (241, 17), (61, 61), (121, 121)] {
        let (b, want) = block(nu, nv);
        if !report(&format!("block {nu}x{nv}"), &b, want, 1e-8) {
            bad.push(format!("{nu}x{nv}"));
        }
    }
    // a hole through the raised top near the end, where the height climbs: a trim that crosses knot lines both ways
    let (cx, cy, r, floor) = (5.3, 3.0, 2.9, 5.0);
    for (nu, nv) in [(17, 61), (17, 241), (61, 241)] {
        let (b, solid) = block(nu, nv);
        let (dx, dy) = (Dir::new(nu, SIZE[0]), Dir::new(nv, SIZE[1]));
        let (i1, i2) = (disc_integral(&dx, &dy, cx, cy, r, 32), disc_integral(&dx, &dy, cx, cy, r, 64));
        assert!((i1 - i2).abs() < 1e-10 * i2, "the reference has not converged: {i1} {i2}");
        let want = solid - (i2 - floor * PI * r * r);
        let mut fr = ck_core::linalg::Frame::identity();
        fr.o.z = floor;
        let prof = ck_topo::make::Profile::new(fr, vec![ck_topo::make::ProfileRegion {
            outer: ck_topo::make::ProfileLoop::new(vec![ck_topo::make::ProfileSeg::circle("e1", ck_geom::Vec2::new(cx, cy), r)]),
            holes: vec![],
        }]);
        let tool = ck_topo::make::extrude("F9", &prof, ck_topo::make::ExtrudeOpts::blind(10.0)).unwrap();
        let out = ck_ops::boolean::boolean(&b, &tool, ck_ops::boolean::Op::Cut, 1e-6).expect("cut");
        check_valid(&out.body, "holed");
        if !report(&format!("holed {nu}x{nv}"), &out.body, want, 1e-8) {
            bad.push(format!("holed {nu}x{nv}"));
        }
    }
    assert!(bad.is_empty(), "off: {bad:?}");
}
