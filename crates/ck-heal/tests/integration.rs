//! Damage valid part bodies (regenerated through ck-model) and heal them
//! back: validate-clean and volume within 1e-6.

use ck_heal::{damage, heal};
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;
use ck_topo::mass::mass_props;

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

const RECT: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":40,"y":0},{"id":"p3","x":40,"y":20},{"id":"p4","x":0,"y":20}],"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#;

fn parts() -> Vec<(&'static str, String)> {
    let circ = |plane: &str, x: i32, y: i32, r: i32| {
        format!(r#"{{"type":"sketch","id":"F3","plane":{plane},"points":[{{"id":"c","x":{x},"y":{y}}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}],"constraints":[]}}"#)
    };
    let ex = |op: &str, end: &str| format!(r#"{{"type":"extrude","id":"F4","op":"{op}","sketch":"F3","end":"{end}","depth":4}}"#);
    let top = r#"{"kind":"std","id":"top"}"#;
    let cap = r#"{"kind":"face","id":"F2.C1"}"#;
    let wrap = |fs: String| format!(r#"{{"format":"ck-part","version":1,"features":[{fs}]}}"#);
    vec![
        ("box", wrap(RECT.to_string())),
        ("cutHole", wrap(format!("{RECT},{},{}", circ(top, 5, 5, 2), ex("cut", "throughBoth")))),
        ("pocket", wrap(format!("{RECT},{},{}", circ(cap, 10, 10, 3), ex("cut", "blind")))),
        ("boss", wrap(format!("{RECT},{},{}", circ(cap, 10, 10, 3), ex("add", "blind")))),
        (
            "cyl",
            wrap(format!(
                r#"{{"type":"sketch","id":"F1","plane":{top},"points":[{{"id":"c","x":5,"y":3}}],"entities":[{{"type":"circle","id":"e7","c":"c","r":10}}],"constraints":[]}},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}}"#
            )),
        ),
    ]
}

fn body_of(src: &str) -> Body {
    let part = Part::parse(src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(r.errors.is_empty(), "{:?}", r.errors.iter().map(|e| e.error.code.clone()).collect::<Vec<_>>());
    ex.0.body.unwrap()
}

#[test]
fn damaged_parts_heal_back_to_valid_with_same_volume() {
    let mut cases = 0;
    for (name, src) in parts() {
        let good = body_of(&src);
        assert!(ck_check::validate(&good, 1e-6).is_empty(), "{name} is not valid to begin with");
        let v0 = mass_props(&good).volume;
        for kind in damage::KINDS {
            let mut b = good.clone();
            if !damage::apply(&mut b, kind, 2e-6) {
                continue;
            }
            let r = heal(&mut b, 1e-5);
            assert!(r.remaining.is_empty(), "{name}/{kind}: {:?} after {:?}", r.remaining, r.fixed);
            assert!(ck_check::validate(&b, 1e-6).is_empty(), "{name}/{kind}");
            let v = mass_props(&b).volume;
            assert!((v - v0).abs() <= 1e-6 * v0.abs(), "{name}/{kind}: volume {v} vs {v0}");
            assert!(!r.fixed.is_empty(), "{name}/{kind}: damage went unreported");
            cases += 1;
        }
    }
    assert!(cases >= 25, "only {cases} cases exercised");
}

/// The format's old names (`ck-part`, `ck-part`) still parse, come back as
/// `ck-part` and heal exactly like a part written with the new name.
#[test]
fn legacy_format_name_still_reads() {
    let src = parts()[0].1.clone();
    for legacy in ["ck-part", "ck-part"] {
        let old = src.replace(r#""format":"ck-part""#, &format!(r#""format":"{legacy}""#));
        let parsed = Part::parse(&old).unwrap();
        assert_eq!(parsed.format, "ck-part");
        let (a, b) = (body_of(&src), body_of(&old));
        assert!((mass_props(&a).volume - mass_props(&b).volume).abs() <= 1e-9);
    }
}

#[test]
fn a_face_on_the_wrong_side_of_its_bounds_is_not_called_a_solid() {
    let text = include_str!("../../ck-io/tests/golden/box.step");
    let mut body = ck_io::step::read::read_step(text).unwrap().body;
    assert!(ck_heal::honest::volume_unverified(&body).is_none());
    // one side of the box turned over: the area vectors no longer add up to nothing
    let f = body.face_ids().next().unwrap();
    body.faces[f.idx()].sense = !body.faces[f.idx()].sense;
    let r = ck_heal::honest::volume_unverified(&body).expect("turned face");
    assert_eq!(r.code, "volumeUnverified");
}

/// The closed-form area vector the check integrates with agrees with the general integral on every surface kind.
#[test]
fn the_closed_form_area_vector_is_the_integral() {
    let files = [
        include_str!("../../ck-io/tests/golden/box.step"),
        include_str!("../../ck-io/tests/golden/cyl.step"),
        include_str!("../../ck-io/tests/golden/cone.step"),
        include_str!("../../ck-io/tests/golden/sphere.step"),
        include_str!("../../ck-io/tests/golden/torus.step"),
        include_str!("../../ck-io/tests/golden/rev90.step"),
    ];
    for text in files {
        let body = ck_io::step::read::read_step(text).unwrap().body;
        for f in body.face_ids() {
            let a = ck_topo::mass::face_area_vector(&body, f);
            let b = ck_topo::mass::face_integral::<4>(&body, f, 1, &|_, n| [n.x, n.y, n.z, n.len()]);
            for k in 0..4 {
                assert!((a[k] - b[k]).abs() <= 1e-6 * b[3].abs().max(1.0), "{a:?} {b:?}");
            }
        }
    }
}

/// A 10 mm cylinder of two half faces.
fn two_half_cylinder() -> ck_topo::body::Body {
    use ck_geom::{Frame, Vec2};
    use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
    let (a, b) = (Vec2::new(5.0, 0.0), Vec2::new(-5.0, 0.0));
    let outer = ProfileLoop::new(vec![ProfileSeg::arc("e1", Vec2::new(0.0, 0.0), a, b), ProfileSeg::arc("e2", Vec2::new(0.0, 0.0), b, a)]);
    extrude("F1", &Profile::new(Frame::identity(), vec![ProfileRegion { outer, holes: vec![] }]), ExtrudeOpts::blind(10.0)).unwrap()
}

/// Parameter curves fitted by another system meet only to the file's tolerance. One written a whole turn away from its
/// neighbour (and a hair off) is still put beside it: the area and the closure come out as for the exact ones.
#[test]
fn a_parameter_curve_a_turn_away_and_a_hair_off_is_put_back() {
    use ck_geom::{curve2::Curve2, surface::Surface, Vec2};
    let mut b = two_half_cylinder();
    let f = b.face_ids().find(|&f| matches!(b.face(f).surface, Surface::Cylinder { .. })).unwrap();
    let area = ck_topo::mass::face_area(&b, f);
    let ring = b.lp(b.face(f).loops[0]).coedges.clone();
    let mut prev: Option<Vec2> = None;
    for &c in &ring {
        let (ta, tb) = b.coedge_params(c);
        let near = prev;
        let start = b.coedge_uv(c, ta, near);
        let end = b.coedge_uv(c, tb, Some(start));
        let d = (end - start) * (1.0 / (tb - ta));
        b.coedges[c.idx()].pcurve = Some(Curve2::Line { o: start - d * ta, d });
        prev = Some(end);
    }
    assert!((ck_topo::mass::face_area(&b, f) - area).abs() < 1e-9 * area);
    // (the last side line: its `dv` is what the boundary integral runs over)
    let last = *ring.last().unwrap();
    if let Some(Curve2::Line { o, .. }) = &mut b.coedges[last.idx()].pcurve {
        o.x += std::f64::consts::TAU + 2e-8;
    }
    assert!((ck_topo::mass::face_area(&b, f) - area).abs() < 1e-6 * area, "{} vs {area}", ck_topo::mass::face_area(&b, f));
    assert!(ck_heal::honest::volume_unverified(&b).is_none());
}

/// A 10 mm block whose first face is a flat B-spline patch.
fn block_with_a_patch() -> ck_topo::body::Body {
    use ck_geom::{nurbs::bsurf::BSplineSurface, surface::Surface};
    let mut b = ck_io::step::read::read_step(include_str!("../../ck-io/tests/golden/box.step")).unwrap().body;
    let f = b.face_ids().next().unwrap();
    let Surface::Plane { frame } = b.face(f).surface.clone() else { panic!("a box face is a plane") };
    let at = |u: f64, v: f64| frame.o + frame.x * u + frame.y * v;
    let k = vec![-100.0, -100.0, 100.0, 100.0];
    let ctrl = vec![at(-100.0, -100.0), at(-100.0, 100.0), at(100.0, -100.0), at(100.0, 100.0)];
    b.faces[f.idx()].surface = Surface::BSpline(Box::new(BSplineSurface::new(1, 1, k.clone(), k, 2, 2, ctrl, None).unwrap()));
    for l in b.face(f).loops.clone() {
        for c in b.lp(l).coedges.clone() {
            b.coedges[c.idx()].pcurve = None;
        }
    }
    b
}

fn sorted(b: &ck_topo::body::Body) -> ck_heal::honest::Sorted {
    let faces: Vec<_> = b.face_ids().collect();
    let part = ck_heal::honest::PartIn { label: "A".into(), faces_total: faces.len(), faces, reasons: vec![] };
    ck_heal::honest::sort(b, &[part], ck_check::DEFAULT_TOL_CAP)
}

/// An open patch has no other region with the same bounds, so a sense flag against them is the flag's fault: the part is a
/// solid and the flag is turned, so its triangles face outwards.
#[test]
fn a_wrong_sense_flag_on_an_open_patch_is_turned() {
    let good = block_with_a_patch();
    let f = good.face_ids().next().unwrap();
    assert!(ck_check::validate(&good, 1e-6).is_empty());
    assert!(ck_heal::honest::volume_unverified(&good).is_none());
    let mut bad = good.clone();
    bad.faces[f.idx()].sense = !bad.faces[f.idx()].sense;
    let s = sorted(&bad);
    assert_eq!(s.parts[0].outcome, ck_heal::honest::Outcome::Solid, "{:?}", s.parts[0].reasons);
    assert_eq!(s.solid.face(f).sense, good.face(f).sense);
    assert!((mass_props(&s.solid).volume - mass_props(&good).volume).abs() < 1e-6);
}

/// The same on a plane is left as it is found: surfaces, with the reason.
#[test]
fn a_wrong_sense_flag_elsewhere_is_still_surfaces() {
    let mut b = ck_io::step::read::read_step(include_str!("../../ck-io/tests/golden/box.step")).unwrap().body;
    let f = b.face_ids().next().unwrap();
    b.faces[f.idx()].sense = !b.faces[f.idx()].sense;
    assert_eq!(sorted(&b).parts[0].outcome, ck_heal::honest::Outcome::Surface);
}

/// A D-section ring about z whose outer face is a B-spline torus with a gap of `eps` at both seams (as a fitted surface
/// has), bounded by the two rings and no seam edge.
fn ring_with_a_fitted_torus(eps: f64) -> (ck_topo::body::Body, ck_topo::body::FaceId) {
    use ck_geom::{curve2::Curve2, surface::Surface, Frame, Vec2, Vec3};
    use ck_topo::make::revolve::revolve;
    use ck_topo::make::{Profile, ProfileLoop, ProfileRegion, ProfileSeg};
    use std::f64::consts::TAU;
    let p = Vec2::new;
    let outer = ProfileLoop::new(vec![
        ProfileSeg::line("a", p(5.0, -1.0), p(10.0, -1.0)),
        ProfileSeg::arc("arc", p(10.0, 0.0), p(10.0, -1.0), p(10.0, 1.0)),
        ProfileSeg::line("b", p(10.0, 1.0), p(5.0, 1.0)),
        ProfileSeg::line("c", p(5.0, 1.0), p(5.0, -1.0)),
    ]);
    let frame = Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Z, z: Vec3::new(0.0, -1.0, 0.0) };
    let mut b = revolve("F1", &Profile::new(frame, vec![ProfileRegion { outer, holes: vec![] }]), Vec3::ZERO, Vec3::Z, 0.0, TAU).unwrap();
    let f = b.face_ids().find(|&f| matches!(b.face(f).surface, Surface::Torus { .. })).unwrap();
    let Surface::Torus { frame: tf, major, minor } = b.face(f).surface.clone() else { unreachable!() };
    let circle = ck_geom::convert::conic_arc(&Frame { o: tf.o + tf.x * major, x: tf.x, y: tf.z, z: tf.x.cross(tf.z) }, minor, minor, 0.0, TAU);
    let mut s = ck_geom::convert::revolve(&circle, tf.o, tf.z, 0.0, TAU);
    for i in 0..s.nu {
        s.ctrl[i * s.nv] = s.ctrl[i * s.nv] + (s.ctrl[i * s.nv] - tf.o) * (eps / 11.0);
    }
    for j in 0..s.nv {
        s.ctrl[j] = s.ctrl[j] + tf.z * eps;
    }
    // transposed: u round the tube, v round the axis
    let (w, mut ctrl, mut weights) = (s.weights.clone().unwrap(), vec![], vec![]);
    for j in 0..s.nv {
        for i in 0..s.nu {
            ctrl.push(s.ctrl[i * s.nv + j]);
            weights.push(w[i * s.nv + j]);
        }
    }
    let t = ck_geom::nurbs::bsurf::BSplineSurface { deg_u: s.deg_v, deg_v: s.deg_u, knots_u: s.knots_v.clone(), knots_v: s.knots_u.clone(), nu: s.nv, nv: s.nu, ctrl, weights: Some(weights) };
    let (u0, u1) = (t.knots_u[0], *t.knots_u.last().unwrap());
    let l0 = b.face(f).loops[0];
    let cs = b.lp(l0).coedges.clone();
    let (rings, seam): (Vec<_>, Vec<_>) = cs.iter().copied().partition(|&c| cs.iter().filter(|&&d| b.coedge(d).edge == b.coedge(c).edge).count() == 1);
    assert_eq!(rings.len(), 2);
    let se = b.coedge(seam[0]).edge;
    b.edges[se.idx()].alive = false;
    b.edges[se.idx()].coedges.clear();
    for &c in &seam {
        b.coedges[c.idx()].alive = false;
    }
    b.loops[l0.idx()].coedges = vec![rings[0]];
    let l1 = b.add_loop(f);
    b.loops[l1.idx()].coedges = vec![rings[1]];
    b.coedges[rings[1].idx()].lp = l1;
    b.faces[f.idx()].surface = Surface::BSpline(Box::new(t));
    for &c in &rings {
        let (ta, tb) = b.coedge_params(c);
        let e = b.coedge(c).edge;
        let cv = b.edge(e).curve.clone();
        let (p0, p1) = (cv.eval(ta), cv.eval(ta + (tb - ta) * 0.01));
        let dir = (p0.x * p1.y - p0.y * p1.x).signum();
        // the top ring is the tube angle 90, the bottom one 270
        let u = u0 + (u1 - u0) * if p0.z > 0.0 { 0.25 } else { 0.75 };
        let a0 = p0.y.atan2(p0.x).rem_euclid(TAU);
        let a0 = if a0 > TAU - 1e-6 { 0.0 } else { a0 };
        let k = dir * (tb - ta).signum();
        let v0 = if dir < 0.0 && a0 == 0.0 { TAU } else { a0 };
        b.edges[e.idx()].tol = 0.01;
        b.coedges[c.idx()].pcurve = Some(Curve2::Line { o: Vec2::new(u, v0 - k * ta), d: Vec2::new(0.0, k) });
    }
    (b, f)
}

/// Two rings on a surface that closes only to a fitting gap bound either side of it: the sense flag says which. With the
/// flag for the outer side (574.12) the volume integral reads the inner one (376.73), so the part must stay surfaces: turning
/// the flag over would call that other solid the answer.
#[test]
fn a_band_on_a_nearly_closed_patch_keeps_its_flag() {
    for eps in [3e-6, 1e-4] {
        let (mut b, f) = ring_with_a_fitted_torus(eps);
        assert!(ck_check::validate(&b, 1e-6).is_empty(), "{:?}", ck_check::validate(&b, 1e-6));
        b.faces[f.idx()].sense = false;
        let s = sorted(&b);
        assert_eq!(s.parts[0].outcome, ck_heal::honest::Outcome::Surface, "eps {eps}: a solid of volume {}", mass_props(&s.solid).volume);
    }
}

/// The box with its first face replaced by a bulged bicubic x quartic patch whose parameters are sheared,
/// S(u, v) = P(u + 24 v, v): still a valid solid, but its area element is far from even in the parameters.
fn box_with_a_sheared_patch() -> (ck_topo::body::Body, ck_topo::body::FaceId) {
    use ck_geom::{nurbs::bsurf::BSplineSurface, surface::Surface, Vec3};
    let mut b = ck_io::step::read::read_step(include_str!("../../ck-io/tests/golden/box.step")).unwrap().body;
    let f = b.face_ids().next().unwrap();
    let Surface::Plane { frame } = b.face(f).surface.clone() else { panic!("a box face is a plane") };
    let (ex, ey) = (frame.x, frame.y);
    let n = ex.cross(ey).normalize();
    // the face's extent in its plane
    let (mut a, mut c) = ((f64::MAX, f64::MIN), (f64::MAX, f64::MIN));
    for &l in &b.face(f).loops {
        for &co in &b.lp(l).coedges {
            let e = b.edge(b.coedge(co).edge);
            for v in [e.v0, e.v1] {
                let p = b.vertex(v).p - frame.o;
                let (x, y) = (p.dot(ex), p.dot(ey));
                (a, c) = ((a.0.min(x), a.1.max(x)), (c.0.min(y), c.1.max(y)));
            }
        }
    }
    let (shear, bulge, ridge) = (24.0, 0.5, 0.1);
    let at = |u: f64, w: f64| {
        let ph = u + shear * w;
        let x = 0.5 + (1.0 - ridge) * 4.0 * (ph - 0.5f64).powi(3) + ridge * (ph - 0.5);
        frame.o + ex * (a.0 + (a.1 - a.0) * x) + ey * (c.0 + (c.1 - c.0) * w) + n * (bulge * 4.0 * ph * (1.0 - ph) * 4.0 * w * (1.0 - w))
    };
    // the Bezier patch that interpolates that polynomial (so it is that polynomial): Gauss-Jordan on the tensor system
    let (p, q, u0, u1) = (3usize, 4usize, -shear, 1.0);
    let bern = |n: usize, i: usize, t: f64| (0..i).fold(1.0, |c, k| c * (n - k) as f64 / (k + 1) as f64) * t.powi(i as i32) * (1.0 - t).powi((n - i) as i32);
    let size = (p + 1) * (q + 1);
    let mut m = vec![vec![0.0; size]; size];
    let mut rhs = vec![Vec3::ZERO; size];
    for i in 0..=p {
        for j in 0..=q {
            let (tu, tv) = (i as f64 / p as f64, j as f64 / q as f64);
            let r = i * (q + 1) + j;
            rhs[r] = at(u0 + (u1 - u0) * tu, tv);
            for k in 0..size {
                m[r][k] = bern(p, k / (q + 1), tu) * bern(q, k % (q + 1), tv);
            }
        }
    }
    for col in 0..size {
        let piv = (col..size).max_by(|&i, &j| m[i][col].abs().total_cmp(&m[j][col].abs())).unwrap();
        m.swap(col, piv);
        rhs.swap(col, piv);
        for r in 0..size {
            if r != col {
                let k = m[r][col] / m[col][col];
                for j in 0..size {
                    m[r][j] -= k * m[col][j];
                }
                rhs[r] = rhs[r] - rhs[col] * k;
            }
        }
    }
    let ctrl: Vec<Vec3> = (0..size).map(|i| rhs[i] * (1.0 / m[i][i])).collect();
    let knots = |lo: f64, hi: f64, deg: usize| [vec![lo; deg + 1], vec![hi; deg + 1]].concat();
    let s = BSplineSurface::new(p, q, knots(u0, u1, p), knots(0.0, 1.0, q), p + 1, q + 1, ctrl, None).unwrap();
    b.faces[f.idx()].surface = Surface::BSpline(Box::new(s));
    for l in b.face(f).loops.clone() {
        for c in b.lp(l).coedges.clone() {
            b.coedges[c.idx()].pcurve = None;
        }
    }
    (b, f)
}

/// The sign of a face's area is all that shows a wrong sense flag on a patch that bulges little, so a cheaper screening
/// integral must not get it wrong: on this patch one with fewer points read the turned face as sound.
#[test]
fn a_wrong_sense_flag_on_a_sheared_patch_is_seen() {
    let (good, f) = box_with_a_sheared_patch();
    assert!(ck_check::validate(&good, 1e-6).is_empty(), "{:?}", ck_check::validate(&good, 1e-6));
    assert!(ck_heal::honest::volume_unverified(&good).is_none());
    let mut bad = good.clone();
    bad.faces[f.idx()].sense = !bad.faces[f.idx()].sense;
    assert!(ck_heal::honest::volume_unverified(&bad).is_some());
    // (an open patch: the import turns the flag back)
    let s = sorted(&bad);
    assert_eq!(s.parts[0].outcome, ck_heal::honest::Outcome::Solid, "{:?}", s.parts[0].reasons);
    assert_eq!(s.solid.face(f).sense, good.face(f).sense);
}
