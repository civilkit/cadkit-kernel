//! A rod (radius 5) swept round a quarter circle (radius 14), read from STEP with its side as one cubic B-spline face
//! closed in u (round the section) and a seam edge walked both ways, as other systems write it. The closed direction
//! was only recognised in v: the two traversals of the seam stayed on one end of the domain, the face's uv polygon
//! crossed itself and about four points in ten were put on the wrong side; a cut across the seam integrated to a
//! quarter of its volume. Every layout here (closed in u or v, with and without the seam edge, seams and ring vertices
//! turned round the section) is checked against the exact distance to the arc.
use ck_geom::surface::Surface;
use ck_geom::Vec3;
use ck_io::step::read_step;
use ck_ops::boolean::{boolean, Op};
use ck_ops::contain::{Containment, Loc};
use std::f64::consts::{FRAC_PI_2, TAU};
use std::fmt::Write as _;

struct W { s: String, n: usize }
impl W {
    fn ent(&mut self, e: &str) -> usize { self.n += 1; writeln!(self.s, "#{}={};", self.n, e).unwrap(); self.n }
    fn pt(&mut self, p: Vec3) -> usize { self.ent(&format!("CARTESIAN_POINT('',({:?},{:?},{:?}))", p.x, p.y, p.z)) }
    fn dir(&mut self, p: Vec3) -> usize { self.ent(&format!("DIRECTION('',({:?},{:?},{:?}))", p.x, p.y, p.z)) }
    fn ax(&mut self, o: Vec3, z: Vec3, x: Vec3) -> usize { let o = self.pt(o); let z = self.dir(z); let x = self.dir(x); self.ent(&format!("AXIS2_PLACEMENT_3D('',#{o},#{z},#{x})")) }
}
fn refs(ids: &[usize]) -> String { ids.iter().map(|i| format!("#{i}")).collect::<Vec<_>>().join(",") }
fn knots(k: &[f64]) -> (String, String) {
    let (mut m, mut v): (Vec<usize>, Vec<f64>) = (vec![], vec![]);
    for &x in k { if v.last() == Some(&x) { *m.last_mut().unwrap() += 1; } else { v.push(x); m.push(1); } }
    (m.iter().map(|x| x.to_string()).collect::<Vec<_>>().join(","), v.iter().map(|x| format!("{x:?}")).collect::<Vec<_>>().join(","))
}
fn torus(u: f64, v: f64) -> Vec3 { let rr = 14.0 + 5.0 * v.cos(); Vec3::new(14.0 - rr * u.cos(), 5.0 * v.sin(), rr * u.sin()) }

fn step(nu: usize, nv: usize, swap: bool, seam: bool, shift: f64, vert: f64) -> String {
    let us: Vec<f64> = (0..nu).map(|i| FRAC_PI_2 * i as f64 / (nu - 1) as f64).collect();
    let vs: Vec<f64> = (0..nv).map(|i| shift + TAU * i as f64 / (nv - 1) as f64).collect();
    let mut grid: Vec<Vec<Vec3>> = us.iter().map(|&u| vs.iter().map(|&v| torus(u, v)).collect()).collect();
    for r in grid.iter_mut() { r[nv - 1] = r[0]; }
    let s = ck_geom::fit::grid_surface(&grid, &us, &vs, 3, 3).unwrap();
    let mut w = W { s: String::new(), n: 0 };
    let ids: Vec<Vec<usize>> = (0..s.nu).map(|i| (0..s.nv).map(|j| w.pt(s.cp(i, j))).collect()).collect();
    let (mu, ku) = knots(&s.knots_u);
    let (mv, kv) = knots(&s.knots_v);
    let surf = if swap {
        let rows: Vec<String> = (0..s.nv).map(|j| format!("({})", refs(&(0..s.nu).map(|i| ids[i][j]).collect::<Vec<_>>()))).collect();
        w.ent(&format!("B_SPLINE_SURFACE_WITH_KNOTS('',3,3,({}),.UNSPECIFIED.,.T.,.F.,.F.,({mv}),({mu}),({kv}),({ku}),.UNSPECIFIED.)", rows.join(",")))
    } else {
        let rows: Vec<String> = ids.iter().map(|r| format!("({})", refs(r))).collect();
        w.ent(&format!("B_SPLINE_SURFACE_WITH_KNOTS('',3,3,({}),.UNSPECIFIED.,.F.,.T.,.F.,({mu}),({mv}),({ku}),({kv}),.UNSPECIFIED.)", rows.join(",")))
    };
    let (c0, n0, x0) = (Vec3::ZERO, Vec3::new(0.0, 0.0, -1.0), Vec3::new(-1.0, 0.0, 0.0));
    let (c1, n1, x1) = (Vec3::new(14.0, 0.0, 14.0), Vec3::new(-1.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0));
    let va = w.pt(torus(0.0, shift + vert)); let va = w.ent(&format!("VERTEX_POINT('',#{va})"));
    let vb = w.pt(torus(FRAC_PI_2, shift + vert)); let vb = w.ent(&format!("VERTEX_POINT('',#{vb})"));
    let ring = |w: &mut W, c, n, x, v: usize| { let a = w.ax(c, n, x); let cu = w.ent(&format!("CIRCLE('',#{a},5.)")); w.ent(&format!("EDGE_CURVE('',#{v},#{v},#{cu},.T.)")) };
    let ea = ring(&mut w, c0, n0, if seam { Vec3::new(-shift.cos(), shift.sin(), 0.0) } else { Vec3::new(-(shift + vert).cos(), (shift + vert).sin(), 0.0) }, va);
    let eb = ring(&mut w, c1, n1, if seam { Vec3::new(0.0, shift.sin(), shift.cos()) } else { Vec3::new(0.0, (shift + vert).sin(), (shift + vert).cos()) }, vb);
    let oe = |w: &mut W, e: usize, f: bool| w.ent(&format!("ORIENTED_EDGE('',*,*,#{e},{})", if f { ".T." } else { ".F." }));
    let bound = |w: &mut W, es: &[usize]| { let l = w.ent(&format!("EDGE_LOOP('',({}))", refs(es))); w.ent(&format!("FACE_BOUND('',#{l},.T.)")) };
    let bounds = if seam {
        let a = w.ax(Vec3::new(14.0, 5.0 * shift.sin(), 0.0), Vec3::Y, Vec3::new(-1.0, 0.0, 0.0));
        let cu = w.ent(&format!("CIRCLE('',#{a},{:?})", 14.0 + 5.0 * shift.cos()));
        let es = w.ent(&format!("EDGE_CURVE('',#{va},#{vb},#{cu},.T.)"));
        let l = [oe(&mut w, es, true), oe(&mut w, eb, true), oe(&mut w, es, false), oe(&mut w, ea, false)];
        vec![bound(&mut w, &l)]
    } else {
        let a = oe(&mut w, ea, false); let a = bound(&mut w, &[a]);
        let b = oe(&mut w, eb, true); let b = bound(&mut w, &[b]);
        vec![a, b]
    };
    let side = w.ent(&format!("ADVANCED_FACE('',({}),#{surf},{})", refs(&bounds), if swap { ".F." } else { ".T." }));
    let cap = |w: &mut W, c, n, x, e, f| { let a = w.ax(c, n, x); let p = w.ent(&format!("PLANE('',#{a})")); let o = oe(w, e, f); let b = bound(w, &[o]); w.ent(&format!("ADVANCED_FACE('',(#{b}),#{p},.T.)")) };
    let bot = cap(&mut w, c0, n0, x0, ea, true);
    let top = cap(&mut w, c1, Vec3::X, x1, eb, false);
    let sh = w.ent(&format!("CLOSED_SHELL('',(#{side},#{bot},#{top}))"));
    w.ent(&format!("MANIFOLD_SOLID_BREP('',#{sh})"));
    format!("ISO-10303-21;\nHEADER;FILE_DESCRIPTION((''),'2;1');FILE_NAME('','',(''),(''),'','','');FILE_SCHEMA(('AUTOMOTIVE_DESIGN {{ 1 0 10303 214 1 1 1 1 }}'));ENDSEC;\nDATA;\n{}ENDSEC;\nEND-ISO-10303-21;\n", w.s)
}

fn truth(q: Vec3) -> Option<f64> {
    let d = q - Vec3::new(14.0, 0.0, 0.0);
    let a = d.z.atan2(-d.x);
    if !(0.0..=FRAC_PI_2).contains(&a) { return None; }
    Some(((d.x * d.x + d.z * d.z).sqrt() - 14.0).hypot(d.y) - 5.0)
}


/// A pin along Y through the rod half way round the bend.
fn drill() -> ck_topo::body::Body {
    use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
    let c = std::f64::consts::FRAC_1_SQRT_2;
    let at = Vec3::new(14.0 - 14.0 * c, 0.0, 14.0 * c);
    let fr = ck_geom::Frame { o: at, x: Vec3::X, y: Vec3::new(0.0, 0.0, -1.0), z: Vec3::Y };
    let lp = ProfileLoop::new(vec![ProfileSeg::circle("e1", ck_geom::Vec2::new(0.3, 0.2), 1.5)]);
    extrude("D", &Profile::new(fr, vec![ProfileRegion { outer: lp, holes: vec![] }]), ExtrudeOpts { s0: -10.0, s1: 10.0, dir: None, draft: 0.0 }).unwrap()
}

#[test]
fn closed_spline_side_contains_and_cuts_right_whichever_way_it_closes() {
    let pin = drill();
    for shift in [0.0, FRAC_PI_2, -FRAC_PI_2, 2.5] {
        // (name, closed in u, seam edge, ring vertex turned from the surface's seam)
        for (swap, seam, vert) in [(true, true, 0.0), (true, false, 0.0), (true, false, 2.0), (false, true, 0.0), (false, false, 2.0)] {
            let tag = format!("closed in {} seam {seam} shift {shift:.2} vertex {vert}", if swap { "u" } else { "v" });
            let b = read_step(&step(13, 49, swap, seam, shift, vert)).unwrap_or_else(|e| panic!("{tag}: {e}")).body;
            assert!(b.face_ids().any(|f| matches!(b.face(f).surface, Surface::BSpline(_))), "{tag}: the side is a spline");
            let vol = ck_topo::mass::mass_props(&b).volume;
            let exact = std::f64::consts::PI * 25.0 * 14.0 * FRAC_PI_2;
            assert!((vol - exact).abs() < 1e-4 * exact, "{tag}: volume {vol}");

            let c = Containment::new(&b, 1e-6);
            // the two reported points: on the axis, and 0.191 under the side
            for (q, depth) in [(Vec3::new(4.1, 0.0, 9.9), 4.999), (Vec3::new(2.887, 0.263, 15.166), 0.191)] {
                assert_eq!(c.classify_point(q, 1e-6), Loc::In, "{tag}: {q:?}");
                let d = c.nearest(q).unwrap().0;
                assert!((d - depth).abs() < 2e-3, "{tag}: {q:?} nearest {d}");
            }
            let mut rng = 12345u64;
            let mut rnd = || {
                rng ^= rng << 13;
                rng ^= rng >> 7;
                rng ^= rng << 17;
                (rng >> 11) as f64 / (1u64 << 53) as f64
            };
            let mut n = 0;
            while n < 300 {
                let q = Vec3::new(-5.0 + 19.0 * rnd(), -5.0 + 10.0 * rnd(), 19.0 * rnd());
                let Some(d) = truth(q) else { continue };
                if d.abs() < 0.05 {
                    continue;
                }
                n += 1;
                assert_eq!(c.classify_point(q, 1e-6) == Loc::In, d < 0.0, "{tag}: {q:?} is {d} from the side");
            }

            // the cut volumes are those of the same pin through the exact torus rod
            for (op, want) in [(Op::Cut, 1657.461), (Op::Union, 1798.833), (Op::Intersect, 69.720)] {
                let o = boolean(&b, &pin, op, 1e-6).unwrap_or_else(|e| panic!("{tag}: {op:?}: {e}"));
                let v = ck_topo::mass::mass_props(&o.body).volume;
                assert!((v - want).abs() < 5e-3, "{tag}: {op:?} volume {v}, expected {want}");
            }
        }
    }
}
