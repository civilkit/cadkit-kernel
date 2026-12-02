//! A B-spline surface closed in one direction but not periodic (a tube made as one clamped cubic patch: first and last
//! control point of every row equal) bounded by two closed edges that wind once round it, written with no seam edge
//! (two bounds), as other systems and our own export wrote it. The edges' vertices are not on the surface's seam (the
//! closed edge curves start elsewhere on the tube). Read back, the face must keep its area and the solid its volume:
//! before the fix the two bounds could not be placed on the surface (the pcurves landed a period off), the face area
//! changed and the part came in with edges off their faces.
use ck_geom::curve::Curve;
use ck_geom::nurbs::bspline::BSplineCurve;
use ck_geom::Vec3;
use ck_io::step::{read_step, write_step, StepOpts};
use std::fmt::Write as _;

const H: f64 = 30.0;

/// The tube's cross-section: a closed clamped cubic through an irregular octagon (not a circle, not symmetric), closed
/// at its first control point, in the plane z = `z`.
fn section(z: f64) -> BSplineCurve {
    let radii = [40.0, 33.0, 45.0, 29.0, 38.0, 31.0, 47.0, 35.0];
    let mut ctrl: Vec<Vec3> = (0..8)
        .map(|j| {
            let a = std::f64::consts::TAU * j as f64 / 8.0 + 0.1 * (j % 3) as f64;
            Vec3::new(radii[j] * a.cos() + 3.0, radii[j] * a.sin() - 2.0, z)
        })
        .collect();
    ctrl.push(ctrl[0]);
    let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 6.0, 6.0, 6.0];
    BSplineCurve::new(3, knots, ctrl).unwrap()
}

struct W {
    s: String,
    n: usize,
}

impl W {
    fn ent(&mut self, e: &str) -> usize {
        self.n += 1;
        writeln!(self.s, "#{}={};", self.n, e).unwrap();
        self.n
    }
    fn pt(&mut self, p: Vec3) -> usize {
        self.ent(&format!("CARTESIAN_POINT('',({:?},{:?},{:?}))", p.x, p.y, p.z))
    }
    fn refs(ids: &[usize]) -> String {
        ids.iter().map(|i| format!("#{i}")).collect::<Vec<_>>().join(",")
    }
    fn knots(k: &[f64]) -> (String, String) {
        let mut m: Vec<usize> = vec![];
        let mut v: Vec<f64> = vec![];
        for &x in k {
            if v.last() == Some(&x) {
                *m.last_mut().unwrap() += 1;
            } else {
                v.push(x);
                m.push(1);
            }
        }
        (m.iter().map(|x| x.to_string()).collect::<Vec<_>>().join(","), v.iter().map(|x| format!("{x:?}")).collect::<Vec<_>>().join(","))
    }
    fn curve(&mut self, c: &BSplineCurve) -> usize {
        let ps: Vec<usize> = c.ctrl.iter().map(|&p| self.pt(p)).collect();
        let (m, k) = Self::knots(&c.knots);
        self.ent(&format!("B_SPLINE_CURVE_WITH_KNOTS('',{},({}),.UNSPECIFIED.,.T.,.F.,({m}),({k}),.UNSPECIFIED.)", c.degree, Self::refs(&ps)))
    }
    fn plane(&mut self, z: f64, nz: f64) -> usize {
        let o = self.pt(Vec3::new(0.0, 0.0, z));
        let d = self.ent(&format!("DIRECTION('',(0.,0.,{nz:?}))"));
        let x = self.ent("DIRECTION('',(1.,0.,0.))");
        let a = self.ent(&format!("AXIS2_PLACEMENT_3D('',#{o},#{d},#{x})"));
        self.ent(&format!("PLANE('',#{a})"))
    }
}

/// The tube solid (planar caps at z = 0 and z = H) with the ring edges starting at curve parameters `ta` (bottom) and
/// `tb` (top) of the section; 0 puts a ring's vertex on the surface's seam. `reseam`: each ring's curve starts at its
/// vertex (as our export writes it); otherwise the curve keeps the section's start and the vertex sits inside it.
fn tube_step(ta: f64, tb: f64, reseam: bool) -> String {
    let mut w = W { s: String::new(), n: 0 };
    let (lo, hi) = (section(0.0), section(H));
    // the surface: u linear from the bottom section to the top one, v along the section (closed, clamped)
    let rows: Vec<String> = [&lo, &hi]
        .iter()
        .map(|c| {
            let ps: Vec<usize> = c.ctrl.iter().map(|&p| w.pt(p)).collect();
            format!("({})", W::refs(&ps))
        })
        .collect();
    let (mv, kv) = W::knots(&lo.knots);
    let surf = w.ent(&format!("B_SPLINE_SURFACE_WITH_KNOTS('',1,3,({}),.UNSPECIFIED.,.F.,.T.,.F.,(2,2),({mv}),(0.,1.),({kv}),.UNSPECIFIED.)", rows.join(",")));
    let ring = |w: &mut W, c: &BSplineCurve, t: f64| -> usize {
        let v = w.pt(c.eval(t));
        let c = if t > 0.0 && reseam { c.with_seam_at(t) } else { c.clone() };
        let vp = w.ent(&format!("VERTEX_POINT('',#{v})"));
        let cu = w.curve(&c);
        w.ent(&format!("EDGE_CURVE('',#{vp},#{vp},#{cu},.T.)"))
    };
    let ea = ring(&mut w, &lo, ta);
    let eb = ring(&mut w, &hi, tb);
    let mut bound = |w: &mut W, e: usize, fwd: bool| -> usize {
        let oe = w.ent(&format!("ORIENTED_EDGE('',*,*,#{e},{})", if fwd { ".T." } else { ".F." }));
        let l = w.ent(&format!("EDGE_LOOP('',(#{oe}))"));
        w.ent(&format!("FACE_BOUND('',#{l},.T.)"))
    };
    let (b1, b2) = (bound(&mut w, ea, true), bound(&mut w, eb, false));
    // the surface normal points into the tube: the face is reversed
    let tube = w.ent(&format!("ADVANCED_FACE('',(#{b1},#{b2}),#{surf},.F.)"));
    let pb = w.plane(0.0, -1.0);
    let bb = bound(&mut w, ea, false);
    let bottom = w.ent(&format!("ADVANCED_FACE('',(#{bb}),#{pb},.T.)"));
    let pt = w.plane(H, 1.0);
    let bt = bound(&mut w, eb, true);
    let top = w.ent(&format!("ADVANCED_FACE('',(#{bt}),#{pt},.T.)"));
    let sh = w.ent(&format!("CLOSED_SHELL('',(#{tube},#{bottom},#{top}))"));
    w.ent(&format!("MANIFOLD_SOLID_BREP('',#{sh})"));
    format!(
        "ISO-10303-21;\nHEADER;FILE_DESCRIPTION((''),'2;1');FILE_NAME('','',(''),(''),'','','');FILE_SCHEMA(('AUTOMOTIVE_DESIGN {{ 1 0 10303 214 1 1 1 1 }}'));ENDSEC;\nDATA;\n{}ENDSEC;\nEND-ISO-10303-21;\n",
        w.s
    )
}

/// The exact values: the section's enclosed area (Green, Gauss quadrature per knot span) times H, and the lateral area
/// (the patch is ruled straight up: section length times H).
fn exact() -> (f64, f64) {
    let c = section(0.0);
    let (g, gw) = ([-0.906_179_845_938_664, -0.538_469_310_105_683, 0.0, 0.538_469_310_105_683, 0.906_179_845_938_664], [0.236_926_885_056_189, 0.478_628_670_499_366, 0.568_888_888_888_889, 0.478_628_670_499_366, 0.236_926_885_056_189]);
    let (mut a, mut l) = (0.0, 0.0);
    let cu = Curve::BSpline(c.clone());
    for s in 0..6 {
        let (t0, t1) = (s as f64, s as f64 + 1.0);
        // (a cubic: x y' is degree 5, exact with 5 points; the length integrand is smooth: refine)
        for (x, wq) in g.iter().zip(gw.iter()) {
            let t = 0.5 * (t0 + t1) + 0.5 * (t1 - t0) * x;
            let p = cu.eval(t);
            let d = cu.deriv(t);
            a += 0.5 * wq * 0.5 * (p.x * d.y - p.y * d.x);
        }
        let n = 64;
        for k in 0..n {
            let (s0, s1) = (t0 + (t1 - t0) * k as f64 / n as f64, t0 + (t1 - t0) * (k + 1) as f64 / n as f64);
            for (x, wq) in g.iter().zip(gw.iter()) {
                let t = 0.5 * (s0 + s1) + 0.5 * (s1 - s0) * x;
                l += 0.5 * (s1 - s0) * wq * cu.deriv(t).len();
            }
        }
    }
    (a.abs() * H, l * H)
}

fn tube_area(b: &ck_topo::body::Body) -> f64 {
    let f = b.face_ids().find(|&f| matches!(b.face(f).surface, ck_geom::surface::Surface::BSpline(_))).expect("the tube face");
    // (the integral carries the face's orientation: a reversed face counts negative)
    ck_topo::mass::face_integral::<1>(b, f, 1, &|_, n| [n.len()])[0].abs()
}

fn check(tag: &str, text: &str, vol: f64, area: f64) -> ck_topo::body::Body {
    let r = read_step(text).unwrap_or_else(|e| panic!("{tag}: {e}"));
    let p = &r.parts[0];
    assert!(p.refused.is_empty() && p.error.is_none(), "{tag}: {:?} {:?}", p.refused, p.error);
    assert_eq!(r.body.num_faces(), 3, "{tag}");
    let issues = ck_check::validate(&r.body, 1e-6);
    assert!(issues.is_empty(), "{tag}: {issues:?}");
    let v = ck_topo::mass::mass_props(&r.body).volume;
    // (rings on the seam come to 1e-12; off it, the ring pcurves are fitted, not exact, and the volume comes to 1e-9 to
    // 5e-8: the fit's tolerance, not a misplaced face, which is off by whole percent)
    assert!((v - vol).abs() <= 1e-7 * vol, "{tag}: volume {v} against {vol} (rel {:e})", (v - vol).abs() / vol);
    let a = tube_area(&r.body);
    assert!((a - area).abs() <= 1e-7 * area, "{tag}: tube area {a} against {area} (rel {:e})", (a - area).abs() / area);
    r.body
}

#[test]
fn closed_spline_tube_with_rings_off_the_seam_reads_whole() {
    let (vol, area) = exact();
    // rings on the seam (read already), off it at different places, one on and one off
    for (ta, tb) in [(0.0, 0.0), (2.5, 4.0), (0.0, 3.3), (5.2, 1.7)] {
        for reseam in [true, false] {
            check(&format!("rings at {ta} / {tb}, curves from the vertex {reseam}"), &tube_step(ta, tb, reseam), vol, area);
        }
    }
}

#[test]
fn closed_spline_tube_survives_our_own_round_trip() {
    let (vol, area) = exact();
    for (ta, tb) in [(0.0, 0.0), (2.5, 4.0)] {
        let tag = format!("rings at {ta} / {tb}");
        let b = check(&tag, &tube_step(ta, tb, true), vol, area);
        let text = write_step(&b, "tube", &StepOpts::default());
        let b2 = check(&format!("{tag}, written and read again"), &text, vol, area);
        let text2 = write_step(&b2, "tube", &StepOpts::default());
        check(&format!("{tag}, twice"), &text2, vol, area);
    }
}
