//! An edge between two faces that meet at a tangent, written a little off both. The reader moves an edge that lies off
//! its faces onto their intersection; for tangent faces the intersection is ill-conditioned (a point on both surfaces to
//! rounding can lie far to the side), and the moved curve zigzagged across the tangent band: on a multi-body part such
//! edges came out 0.3 mm off their faces and a spline face's area became NaN. Such an edge must be kept as written.
//!
//! The pair: a torus (ring 20, tube 5) and a B-spline patch lying in the plane z = 5, which touches the torus along its
//! top circle. They share a quarter of that circle, written as a spline in the plane that bulges 0.03 outward in the
//! middle: on the patch, 9e-5 off the torus, and the faces' intersection (the circle) is 0.03 to the side, 300 times the
//! edge's own deviation.
use ck_geom::Vec3;
use ck_io::step::{read_step, read_step_plain};
use std::f64::consts::FRAC_PI_2;
use std::fmt::Write as _;

const BUMP: f64 = 0.03;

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
    fn dir(&mut self, d: Vec3) -> usize {
        self.ent(&format!("DIRECTION('',({:?},{:?},{:?}))", d.x, d.y, d.z))
    }
    fn ax(&mut self, o: Vec3, z: Vec3, x: Vec3) -> usize {
        let (o, z, x) = (self.pt(o), self.dir(z), self.dir(x));
        self.ent(&format!("AXIS2_PLACEMENT_3D('',#{o},#{z},#{x})"))
    }
    fn vtx(&mut self, p: Vec3) -> usize {
        let q = self.pt(p);
        self.ent(&format!("VERTEX_POINT('',#{q})"))
    }
    fn edge(&mut self, a: usize, b: usize, c: usize) -> usize {
        self.ent(&format!("EDGE_CURVE('',#{a},#{b},#{c},.T.)"))
    }
    fn circle(&mut self, o: Vec3, z: Vec3, x: Vec3, r: f64) -> usize {
        let a = self.ax(o, z, x);
        self.ent(&format!("CIRCLE('',#{a},{r:?})"))
    }
    fn line(&mut self, a: Vec3, b: Vec3) -> usize {
        let p = self.pt(a);
        let d = self.dir((b - a).normalize());
        let v = self.ent(&format!("VECTOR('',#{d},1.)"));
        self.ent(&format!("LINE('',#{p},#{v})"))
    }
    fn face(&mut self, surf: usize, oes: &[(usize, bool)]) -> usize {
        let ids: Vec<String> = oes.iter().map(|&(e, f)| format!("#{}", self.ent(&format!("ORIENTED_EDGE('',*,*,#{e},{})", if f { ".T." } else { ".F." })))).collect();
        let l = self.ent(&format!("EDGE_LOOP('',({}))", ids.join(",")));
        let b = self.ent(&format!("FACE_OUTER_BOUND('',#{l},.T.)"));
        self.ent(&format!("ADVANCED_FACE('',(#{b}),#{surf},.T.)"))
    }
}

/// The shared edge: the torus's top circle from (20,0,5) to (0,20,5), pushed out by up to `BUMP` in the middle.
fn shared_curve() -> ck_geom::nurbs::bspline::BSplineCurve {
    let pts: Vec<Vec3> = (0..=24)
        .map(|k| {
            let s = k as f64 / 24.0;
            let a = FRAC_PI_2 * s;
            {
            let r = 20.0 + BUMP * (std::f64::consts::PI * s).sin();
            Vec3::new(r * a.cos(), r * a.sin(), 5.0)
        }
        })
        .collect();
    ck_geom::fit::interpolate(&pts, 3, ck_geom::fit::Param::ChordLength).unwrap()
}

fn step() -> String {
    let mut w = W { s: String::new(), n: 0 };
    let (x, y, z) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0));
    // vertices
    let (p_e0, p_e1) = (Vec3::new(25.0, 0.0, 0.0), Vec3::new(0.0, 25.0, 0.0));
    let (p_t0, p_t1) = (Vec3::new(20.0, 0.0, 5.0), Vec3::new(0.0, 20.0, 5.0));
    let (p_i0, p_i1) = (Vec3::new(10.0, 0.0, 5.0), Vec3::new(0.0, 10.0, 5.0));
    let [ve0, ve1, vt0, vt1, vi0, vi1] = [p_e0, p_e1, p_t0, p_t1, p_i0, p_i1].map(|p| w.vtx(p));
    // the shared edge
    let c = shared_curve();
    let cp: Vec<String> = c.ctrl.iter().map(|&p| format!("#{}", w.pt(p))).collect();
    let (mut m, mut kv): (Vec<usize>, Vec<f64>) = (vec![], vec![]);
    for &k in &c.knots {
        if kv.last() == Some(&k) {
            *m.last_mut().unwrap() += 1;
        } else {
            kv.push(k);
            m.push(1);
        }
    }
    let ms: Vec<String> = m.iter().map(|x| x.to_string()).collect();
    let ks: Vec<String> = kv.iter().map(|x| format!("{x:?}")).collect();
    let cs = w.ent(&format!("B_SPLINE_CURVE_WITH_KNOTS('',3,({}),.UNSPECIFIED.,.F.,.F.,({}),({}),.UNSPECIFIED.)", cp.join(","), ms.join(","), ks.join(",")));
    let e_top = w.edge(vt0, vt1, cs);
    // torus face: u from 0 to pi/2 round the ring, v from the outer equator up to the top
    let tor_ax = w.ax(Vec3::ZERO, z, x);
    let torus = w.ent(&format!("TOROIDAL_SURFACE('',#{tor_ax},20.,5.)"));
    let c_eq = w.circle(Vec3::ZERO, z, x, 25.0);
    let e_eq = w.edge(ve0, ve1, c_eq);
    let c_m0 = w.circle(Vec3::new(20.0, 0.0, 0.0), Vec3::new(0.0, -1.0, 0.0), x, 5.0);
    let e_m0 = w.edge(ve0, vt0, c_m0);
    let c_m1 = w.circle(Vec3::new(0.0, 20.0, 0.0), x, y, 5.0);
    let e_m1 = w.edge(ve1, vt1, c_m1);
    let f_t = w.face(torus, &[(e_eq, true), (e_m1, true), (e_top, false), (e_m0, false)]);
    // the spline patch in the plane z = 5 (normal +z), bounded by the shared edge, two radial lines and an inner arc
    let q: Vec<usize> = [(-1.0, -1.0), (-1.0, 26.0), (26.0, -1.0), (26.0, 26.0)].iter().map(|&(a, b)| w.pt(Vec3::new(a, b, 5.0))).collect();
    let patch = w.ent(&format!("B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#{},#{}),(#{},#{})),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.)", q[0], q[1], q[2], q[3]));
    let l1 = w.line(p_t1, p_i1);
    let e_l1 = w.edge(vt1, vi1, l1);
    let c_in = w.circle(Vec3::new(0.0, 0.0, 5.0), z, x, 10.0);
    let e_in = w.edge(vi0, vi1, c_in);
    let l0 = w.line(p_i0, p_t0);
    let e_l0 = w.edge(vi0, vt0, l0);
    let f_s = w.face(patch, &[(e_top, true), (e_l1, true), (e_in, false), (e_l0, true)]);
    let sh = w.ent(&format!("OPEN_SHELL('',(#{f_t},#{f_s}))"));
    w.ent(&format!("SHELL_BASED_SURFACE_MODEL('',(#{sh}))"));
    format!(
        "ISO-10303-21;\nHEADER;FILE_DESCRIPTION((''),'2;1');FILE_NAME('','',(''),(''),'','','');FILE_SCHEMA(('AUTOMOTIVE_DESIGN {{ 1 0 10303 214 1 1 1 1 }}'));ENDSEC;\nDATA;\n{}ENDSEC;\nEND-ISO-10303-21;\n",
        w.s
    )
}

#[test]
fn an_edge_between_tangent_faces_is_kept_as_written() {
    let text = step();
    let c = shared_curve();
    let mid = c.eval(0.5 * (c.domain().0 + c.domain().1));
    for (tag, r) in [("plain", read_step_plain(&text).unwrap()), ("recognised", read_step(&text).unwrap())] {
        let b = &r.body;
        assert_eq!(b.num_faces(), 2, "{tag}: {:?}", r.parts.iter().map(|p| &p.refused).collect::<Vec<_>>());
        // the shared edge: the one used by both faces
        let shared: Vec<_> = b.edge_ids().filter(|&e| b.edge_faces(e).len() == 2).collect();
        assert_eq!(shared.len(), 1, "{tag}");
        let ed = b.edge(shared[0]);
        // its middle is still the written one, not moved sideways onto the circle
        let (t, _) = (ed.curve.closest_param(mid), ());
        let q = ed.curve.eval(t);
        assert!(q.dist(mid) < 1e-7, "{tag}: the shared edge moved {} at its middle", q.dist(mid));
        // and every point of the written curve is still on the edge
        for k in 0..=32 {
            let p = c.eval(c.domain().0 + (c.domain().1 - c.domain().0) * k as f64 / 32.0);
            let d = ed.curve.eval(ed.curve.closest_param(p)).dist(p);
            assert!(d < 1e-6, "{tag}: written point {k} is {d} off the read edge");
        }
        for f in b.face_ids() {
            let a = ck_topo::mass::face_integral::<1>(b, f, 1, &|_, n| [n.len()])[0];
            assert!(a.is_finite() && a.abs() > 1.0, "{tag}: face {} area {a}", b.face_id_str(f));
        }
    }
}
