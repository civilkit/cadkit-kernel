//! The drawing covers the body: the triangles enclose the body's volume the right way out, and each face's triangles have its area.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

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

fn body(features: &str) -> Body {
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#)).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(res.errors.is_empty(), "{:?}", res.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    ex.0.body.clone().unwrap()
}

/// Every face within 2 % of its area, the whole within 2 % of the volume (signed), and no triangle against its normals.
fn check(what: &str, b: &Body) {
    let t = ck_tess::mesh::tessellate(b).mesh;
    assert!(t.failed.is_empty(), "{what}: not drawn: {:?}", t.failed_why);
    let open = ck_check::tessellation::check_mesh_why(b, &t.positions, &t.tri_face, &t.failed, &t.failed_why);
    assert!(open.is_empty(), "{what}: {}", open.iter().map(|i| format!("{}: {}", i.entity, i.detail)).collect::<Vec<_>>().join("; "));
    let p = |i: usize| ck_geom::Vec3::new(t.positions[3 * i] as f64, t.positions[3 * i + 1] as f64, t.positions[3 * i + 2] as f64);
    let (mut vol, mut against) = (0.0, 0);
    let mut area = vec![0.0; b.face_ids().count()];
    for (k, &f) in t.tri_face.iter().enumerate() {
        let (a, c) = ((p(3 * k + 1) - p(3 * k)), (p(3 * k + 2) - p(3 * k)));
        let n = a.cross(c);
        vol += p(3 * k).dot(n) / 6.0;
        area[f as usize] += 0.5 * n.len();
        let nr = ck_geom::Vec3::new(t.normals[9 * k] as f64, t.normals[9 * k + 1] as f64, t.normals[9 * k + 2] as f64);
        against += (n.dot(nr) < -1e-9) as usize;
    }
    for (i, f) in b.face_ids().enumerate() {
        let want = ck_topo::mass::face_area(b, f);
        assert!((area[i] / want - 1.0).abs() < 0.02, "{what}: face {} drawn with area {}, it has {want}", b.face_id_str(f), area[i]);
    }
    let want = ck_topo::mass::mass_props(b).volume;
    assert!((vol / want - 1.0).abs() < 0.02 && against == 0, "{what}: drawn volume {vol}, the body's {want}; {against} triangles against their normals");
}

/// A block of half sides `h` round the middle, met with a ball of radius `r`: from `r` under the half diagonal of a side on,
/// the ball's face is one face with a round hole at each side.
fn die(h: [f64; 3], r: f64, plane: &str) -> Body {
    let [x, y, z] = h;
    body(&format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"{plane}"}},"points":[{{"id":"a","x":-{x},"y":-{y}}},{{"id":"b","x":{x},"y":-{y}}},{{"id":"c","x":{x},"y":{y}}},{{"id":"d","x":-{x},"y":{y}}}],
        "entities":[{{"type":"line","id":"e1","p1":"a","p2":"b"}},{{"type":"line","id":"e2","p1":"b","p2":"c"}},{{"type":"line","id":"e3","p1":"c","p2":"d"}},{{"type":"line","id":"e4","p1":"d","p2":"a"}}],"constraints":[]}},
        {{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"mid","depth":{}}},
        {{"type":"sphere","id":"F3","op":"intersect","center":[0,0,0],"radius":{r}}}"#,
        2.0 * z
    ))
}

#[test]
fn a_ball_face_with_a_round_hole_at_every_side_is_drawn_open_at_all_of_them() {
    for plane in ["top", "front", "right"] {
        for r in [10.3, 11.7, 13.4, 14.05] {
            check(&format!("die {plane} {r}"), &die([10.0, 10.0, 10.0], r, plane));
        }
        // (only some of the sides reach into the ball)
        for h in [[10.0, 40.0, 40.0], [40.0, 10.0, 40.0], [40.0, 40.0, 10.0], [10.0, 10.0, 40.0], [40.0, 10.0, 10.0], [10.0, 11.0, 12.0]] {
            check(&format!("block {plane} {h:?}"), &die(h, 12.9, plane));
        }
    }
}

/// The part right of the axis of a circle about a point left of it (`c` < 0), turned about the axis: a lens-like rim.
fn turned(c: f64, r: f64, h: f64, angle: f64) -> Body {
    let x = c + (r * r - h * h).sqrt();
    body(&format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":{c},"y":0}},{{"id":"a","x":{x},"y":-{h}}},{{"id":"b","x":{x},"y":{h}}},{{"id":"p","x":0,"y":-{h}}},{{"id":"q","x":0,"y":{h}}}],
        "entities":[{{"type":"arc","id":"e1","c":"c","p1":"a","p2":"b"}},{{"type":"line","id":"e2","p1":"b","p2":"q"}},{{"type":"line","id":"e3","p1":"q","p2":"p"}},{{"type":"line","id":"e4","p1":"p","p2":"a"}}],"constraints":[]}},
        {{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"e3","angle":{angle}}}"#
    ))
}

/// The curvature map and the curvature asked at a point follow the drawing's normals: a bulging rim curves away from them in both
/// directions (1/r along the profile, 1/rho round the axis at its widest), wherever its arc is centred.
#[test]
fn a_bulging_rim_has_the_curvature_of_its_outside() {
    for (c, r, h) in [(-8.0, 20.0, 12.0), (-3.0, 9.0, 4.0), (5.0, 9.0, 4.0)] {
        let b = turned(c, r, h, 360.0);
        let t = ck_tess::mesh::tessellate(&b);
        let m = ck_tess::curvmap::curvature_map(&b, &t);
        let mut n = 0;
        for (k, &f) in m.tri_face.iter().enumerate() {
            if !matches!(b.face(m.faces[f as usize]).surface, ck_geom::surface::Surface::Torus { .. }) {
                continue;
            }
            for i in 3 * k..3 * k + 3 {
                let at = |a: &[f32]| ck_geom::Vec3::new(a[3 * i] as f64, a[3 * i + 1] as f64, a[3 * i + 2] as f64);
                let (p, nr) = (at(&m.positions), at(&m.normals));
                // (turned about z)
                assert!(p.x * nr.x + p.y * nr.y > 0.0, "{c}: normal {nr:?} at {p:?}");
                let k = [m.k[2 * i] as f64, m.k[2 * i + 1] as f64];
                assert!(k[0] > 0.0 && k[1] > 0.0, "{c}: {k:?} at {p:?}");
                assert!((k[0] - 1.0 / r).abs().min((k[1] - 1.0 / r).abs()) < 1e-5, "{c}: {k:?}, 1/r {}", 1.0 / r);
                n += 1;
            }
        }
        assert!(n > 100, "{c}: {n}");
        let ask = ck_json::parse(&format!(r#"{{"face":"F2.S.e1","p":[{},0,0]}}"#, c + r)).unwrap();
        let a = ck_ops::curvature_at::probe(&b, &ask);
        let (k1, k2, nx) = (a.get_f64("k1").unwrap(), a.get_f64("k2").unwrap(), a.get("n").and_then(ck_json::Json::as_vec3).unwrap()[0]);
        let want = [1.0 / r, 1.0 / (c + r)];
        assert!((k1 - want[0].max(want[1])).abs() < 1e-9 && (k2 - want[0].min(want[1])).abs() < 1e-9 && nx > 0.999, "{c}: {k1} {k2} {nx}");
    }
}

#[test]
fn an_arc_about_a_point_across_the_axis_is_drawn_the_right_way_out() {
    for angle in [360.0, 200.0, 75.0] {
        for (c, r, h) in [(-8.0, 20.0, 12.0), (-3.0, 9.0, 4.0), (-50.0, 60.0, 20.0), (5.0, 9.0, 4.0)] {
            check(&format!("turned {c} {r} {h} by {angle}"), &turned(c, r, h, angle));
        }
    }
}
