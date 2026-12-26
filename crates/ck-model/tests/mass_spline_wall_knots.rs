//! Mass properties of an extruded wall whose profile is an interpolating spline with very uneven spans (a gear tooth gap: the
//! points crowd at the root). The integral along the profile must be cut at the spline's knots: equal Gauss panels across them
//! lose about 5e-4 of the volume of a 40-tooth gear. Likewise the cap: its spline edges are integrated span by span and, after the
//! bore boolean refits their pcurves, through the exact projection of the edge. Checked against Green's theorem on the very
//! sketch splines (exact per cubic span) and the tip arcs: volume, first moment and polar moment, with an off-centre bore.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::sketch::spline::InterpSpline;
use ck_model::Part;
use ck_topo::body::Body;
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

fn run(features: &str) -> Body {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::parse(&src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs: Vec<String> = r.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect();
    assert!(errs.is_empty(), "{errs:?}");
    ex.0.body.clone().unwrap()
}

const TEETH: usize = 40;
const RA: f64 = 42.0; // tip
const RF: f64 = 37.5; // root
const DEPTH: f64 = 10.0;
const BORE: (f64, f64, f64) = (1.5, -0.75, 5.0); // centre x, y and radius

/// The points of tooth gap `k`: from the tip circle down a flank, round the root and up the other flank, crowded at the root
/// (parameter squared), so the spans differ in length by a factor of twenty.
fn gap(k: usize) -> Vec<[f64; 2]> {
    let pitch = 2.0 * PI / TEETH as f64;
    let (c, half) = (pitch * k as f64, 0.27 * pitch);
    let n = 23;
    (0..n)
        .map(|i| {
            let t = -1.0 + 2.0 * i as f64 / (n - 1) as f64;
            let s = t * t.abs(); // clustered near 0
            let r = RF + (RA - RF) * s * s;
            let a = c + half * s * (0.75 + 0.25 * s.abs());
            [r * a.cos(), r * a.sin()]
        })
        .collect()
}

fn gear_sketch() -> (String, Vec<Vec<[f64; 2]>>) {
    let gaps: Vec<Vec<[f64; 2]>> = (0..TEETH).map(gap).collect();
    let mut pts = vec![r#"{"id":"O","x":0,"y":0}"#.to_string()];
    let mut ents = vec![];
    for (k, g) in gaps.iter().enumerate() {
        let ids: Vec<String> = (0..g.len()).map(|i| format!("g{k}_{i}")).collect();
        for (id, p) in ids.iter().zip(g) {
            pts.push(format!(r#"{{"id":"{id}","x":{},"y":{}}}"#, p[0], p[1]));
        }
        let quoted: Vec<String> = ids.iter().map(|i| format!(r#""{i}""#)).collect();
        ents.push(format!(r#"{{"type":"spline","id":"s{k}","pts":[{}]}}"#, quoted.join(",")));
        // tip arc (counter-clockwise, about the origin) from the end of this gap to the start of the next
        let next = (k + 1) % TEETH;
        ents.push(format!(r#"{{"type":"arc","id":"a{k}","c":"O","p1":"{}","p2":"g{next}_0"}}"#, ids.last().unwrap()));
    }
    let sk = format!(
        r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"top"}},"constraints":[],"points":[{}],"entities":[{}]}}"#,
        pts.join(","),
        ents.join(",")
    );
    (sk, gaps)
}

/// Green's theorem over the closed profile: [area, ∫x dA, ∫y dA, ∫(x² + y²) dA], exact (Gauss-Legendre with enough points
/// on every cubic span; arcs in closed form).
fn exact_profile(gaps: &[Vec<[f64; 2]>]) -> [f64; 4] {
    // 6-point Gauss-Legendre: exact to degree 11 (the polar moment term x³ y' is degree 11 on a cubic span)
    const GL6: [(f64, f64); 6] = [
        (-0.932_469_514_203_152, 0.1713244923791704),
        (-0.6612093864662645, 0.3607615730481386),
        (-0.2386191860831969, 0.467_913_934_572_691),
        (0.2386191860831969, 0.467_913_934_572_691),
        (0.6612093864662645, 0.3607615730481386),
        (0.932_469_514_203_152, 0.1713244923791704),
    ];
    let mut acc = [0.0; 4];
    let mut green = |x: f64, y: f64, dx: f64, dy: f64, w: f64| {
        acc[0] += w * 0.5 * (x * dy - y * dx);
        acc[1] += w * 0.5 * x * x * dy;
        acc[2] += w * -0.5 * y * y * dx;
        acc[3] += w * (x * x * x * dy - y * y * y * dx) / 3.0;
    };
    for (k, g) in gaps.iter().enumerate() {
        let s = InterpSpline::new(g, false).unwrap();
        for i in 0..s.knots.len() - 1 {
            let (a, b) = (s.knots[i], s.knots[i + 1]);
            let (m, h) = (0.5 * (a + b), 0.5 * (b - a));
            for &(x, w) in GL6.iter() {
                let e = m + h * x;
                // (one-sided inside the span)
                let (p, d) = (s.at(e, 0), s.at(e, 1));
                green(p[0], p[1], d[0], d[1], h * w);
            }
        }
        // the tip arc from this gap's end to the next gap's start
        let (p, q) = (g.last().unwrap(), gaps[(k + 1) % gaps.len()][0]);
        let (a0, mut a1) = (p[1].atan2(p[0]), q[1].atan2(q[0]));
        while a1 < a0 {
            a1 += 2.0 * PI;
        }
        let r = p[0].hypot(p[1]);
        // (trigonometric integrands: 16 panels are exact to rounding on a short arc)
        let n = 16;
        for j in 0..n {
            let (lo, hi) = (a0 + (a1 - a0) * j as f64 / n as f64, a0 + (a1 - a0) * (j + 1) as f64 / n as f64);
            let (mm, hh) = (0.5 * (lo + hi), 0.5 * (hi - lo));
            for &(x, w) in GL6.iter() {
                let t = mm + hh * x;
                let (st, ct) = t.sin_cos();
                green(r * ct, r * st, -r * st, r * ct, hh * w);
            }
        }
    }
    acc
}

#[test]
fn spline_gear_mass_props_match_greens_theorem() {
    let (sk, gaps) = gear_sketch();
    let bore = format!(
        r#"{{"type":"sketch","id":"S2","plane":{{"kind":"std","id":"top"}},"constraints":[],"points":[{{"id":"c","x":{},"y":{}}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{}}}]}}"#,
        BORE.0, BORE.1, BORE.2
    );
    let feats = format!(
        r#"{sk},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":{DEPTH}}},{bore},{{"type":"extrude","id":"E2","op":"cut","sketch":"S2","end":"throughBoth","depth":{DEPTH}}}"#
    );
    let body = run(&feats);
    let mp = ck_topo::mass::mass_props(&body);

    let g = exact_profile(&gaps);
    let (bx, by, br) = BORE;
    let ba = PI * br * br;
    let area = g[0] - ba;
    let (mx, my) = (g[1] - ba * bx, g[2] - ba * by);
    // polar moment about the extrusion axis: the bore's own (π r⁴ / 2) plus its area times its offset squared
    let jz = g[3] - (PI * br.powi(4) / 2.0 + ba * (bx * bx + by * by));

    // (the top plane: sketch x is world x, sketch y is world -z, the extrusion runs along world +y)
    let vol = area * DEPTH;
    let rel = |a: f64, b: f64| (a - b).abs() / b.abs();
    let m = [mx * DEPTH, vol * DEPTH / 2.0, -my * DEPTH];
    let iy = mp.inertia_origin[1][1];
    eprintln!("volume {} exact {} rel {:.2e}", mp.volume, vol, rel(mp.volume, vol));
    eprintln!("first moment {:?} exact {m:?}", mp.first_moment);
    eprintln!("Iyy(origin) {} exact {} rel {:.2e}", iy, jz * DEPTH, rel(iy, jz * DEPTH));

    assert!(rel(mp.volume, vol) < 1e-9, "volume {} vs Green {} ({:.2e})", mp.volume, vol, rel(mp.volume, vol));
    // first moment: the in-plane parts are small (the bore offset only), so compare against the volume times a length
    let scale = vol * RA;
    for (i, (got, want)) in [mp.first_moment.x, mp.first_moment.y, mp.first_moment.z].into_iter().zip(m).enumerate() {
        assert!((got - want).abs() < 1e-9 * scale, "first moment [{i}] {got} vs {want}");
    }
    assert!(rel(iy, jz * DEPTH) < 1e-9, "polar moment {} vs {}", iy, jz * DEPTH);
}

