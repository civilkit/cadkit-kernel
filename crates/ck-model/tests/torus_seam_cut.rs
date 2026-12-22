//! A torus cut by a plane parallel to its axis just beside the seam meridian, and a revolved half disc whose chord lies a
//! hair off the axis. Volumes are checked against quadrature of the cross-section area (independent of the construction),
//! the B-rep against `validate`, and every edge against each face it bounds to a hundredth of that face's width: the strip
//! 1e-5 wide left beside the seam had a straight pcurve 4e-6 off its edge (a fifth of its area wrong), and a fitted section
//! 5e-6 off it.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;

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

fn run(features: &str) -> (Vec<String>, ck_topo::body::Body) {
    let text = format!(r#"{{"format":"ck-part","version":1,"features":{features}}}"#);
    let part = Part::parse(&text).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    (res.errors.iter().map(|e| format!("{} {}", e.feature, e.error.describe())).collect(), ex.0.body.expect("a body"))
}

/// Problems of `b`: validation issues, and edges farther from a face they bound than a hundredth of the face's width (twice
/// its area over its boundary length) or 1e-9 of the part's size, at nine points through each coedge's pcurve.
fn problems(b: &ck_topo::body::Body) -> Vec<String> {
    let mut out: Vec<String> = ck_check::validate(b, ck_model::features::TOL).iter().map(|i| format!("{} {} {}", i.code, i.entity, i.detail)).collect();
    let (lo, hi) = b.bbox();
    let fit = 1e-9 * (hi - lo).len();
    for f in b.face_ids() {
        let area = ck_topo::mass::face_integral::<1>(b, f, 1, &|_, n| [n.len()])[0].abs();
        let rim: f64 = b.face_edges(f).into_iter().map(|e| b.edge_length(e)).sum();
        let width = 2.0 * area / rim;
        for &l in &b.face(f).loops {
            for &c in &b.lp(l).coedges {
                if !b.coedge(c).alive {
                    continue;
                }
                let ed = b.edge(b.coedge(c).edge);
                let mut prev = None;
                let mut dev: f64 = 0.0;
                for k in 0..=8 {
                    let t = ed.t0 + (ed.t1 - ed.t0) * k as f64 / 8.0;
                    let uv = b.coedge_uv(c, t, prev);
                    prev = Some(uv);
                    dev = dev.max(b.face(f).surface.eval(uv.x, uv.y).dist(ed.curve.eval(t)));
                }
                if dev > (width / 100.0).max(fit) {
                    out.push(format!("{}: an edge {dev:.3e} off it, width {width:.3e}", b.face_id_str(f)));
                }
            }
        }
    }
    out
}

/// Area of the section of the torus (major `big`, minor `small`, axis z) by the plane y = `y`, |y| < big - small.
fn section(big: f64, small: f64, y: f64) -> f64 {
    // z = small sin(t): the integrand is smooth and periodic in t, so the midpoint rule converges fast
    let n = 4000;
    let mut s = 0.0;
    for k in 0..n {
        let t = -std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * (k as f64 + 0.5) / n as f64;
        let h = small * t.cos();
        let (lo, hi) = (big - h, big + h);
        s += 2.0 * ((hi * hi - y * y).sqrt() - (lo * lo - y * y).sqrt()) * small * t.cos();
    }
    s * std::f64::consts::PI / n as f64
}

/// Volume of the part of the torus with y < g.
fn below(big: f64, small: f64, g: f64) -> f64 {
    let half = std::f64::consts::PI * small * small * std::f64::consts::PI * big;
    let n = 64;
    let h = g / n as f64;
    let mut s = section(big, small, 0.0) + section(big, small, g);
    for k in 1..n {
        s += section(big, small, k as f64 * h) * if k % 2 == 1 { 4.0 } else { 2.0 };
    }
    half + s * h / 3.0
}

#[test]
fn torus_cut_beside_seam_meridian() {
    for g in [1e-5, -1e-5, 0.01] {
        let f = format!(
            r#"[{{"id":"F1","type":"torus","op":"newBody","center":[0,0,0],"axis":[0,0,1],"majorRadius":30,"minorRadius":8}},
 {{"id":"F2","type":"box","op":"cut","center":[0,{},0],"size":[92,{},92]}}]"#,
            g + (46.0 - g) / 2.0,
            46.0 - g
        );
        let (errs, b) = run(&f);
        assert!(errs.is_empty(), "g {g}: {errs:?}");
        let v = ck_topo::mass::mass_props(&b).volume;
        let want = below(30.0, 8.0, g);
        assert!(((v - want) / want).abs() < 1e-8, "g {g}: volume {v} want {want}");
        let p = problems(&b);
        assert!(p.is_empty(), "g {g}: {p:?}");
    }
}

#[test]
fn revolved_half_disc_off_axis_is_a_torus() {
    let d = 2e-5;
    let (errs, b) = run(
        r#"[{"id":"F1","type":"sketch","plane":{"kind":"std","id":"front"},"points":[{"id":"c","x":0.00002,"y":15},{"id":"a","x":0.00002,"y":0},{"id":"b","x":0.00002,"y":30},{"id":"q1","x":0,"y":-10},{"id":"q2","x":0,"y":40}],"entities":[{"id":"e1","type":"arc","c":"c","p1":"a","p2":"b"},{"id":"e2","type":"line","p1":"b","p2":"a"},{"id":"ax","type":"line","p1":"q1","p2":"q2","construction":true}],"constraints":[]},{"id":"F2","type":"revolve","op":"newBody","sketch":"F1","axis":"ax","end":"blind","angle":360}]"#,
    );
    assert!(errs.is_empty(), "{errs:?}");
    assert!(b.face_ids().all(|f| b.face(f).surface.kind() != "sphere"), "the arc 2e-5 off the axis was snapped onto it");
    // Pappus: half disc of radius 15 whose chord is d from the axis
    let r: f64 = 15.0;
    let pi = std::f64::consts::PI;
    let want = 0.5 * pi * r * r * 2.0 * pi * (d + 4.0 * r / (3.0 * pi));
    let v = ck_topo::mass::mass_props(&b).volume;
    assert!(((v - want) / want).abs() < 1e-9, "volume {v} want {want}");
    let p = problems(&b);
    assert!(p.is_empty(), "{p:?}");
}
