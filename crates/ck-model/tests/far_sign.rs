//! Bodies whose volume is tiny against their distance from the origin: the signed-volume check of `validate` summed the
//! quick shares of the faces' volumes about the origin, whose error there exceeds the volume, and read these sound bodies as
//! inside out (VOLUME_NONPOSITIVE). Two crossed cylinders, a cylinder cut by a slightly wider one, a ball bored by a cylinder
//! 2e-5 narrower, a coaxial cut that leaves a wall 2e-5 thick, a countersink 2e-5 wider than its hole and a dome shell, each
//! 2.3e3 or 2.3e5 from the origin: the volume against its closed form, the body against `validate` and its display mesh, and
//! the body turned inside out is still reported.
use ck_check::tessellation::check_mesh_why;
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;
use std::f64::consts::PI;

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

fn build(features: &str) -> Body {
    let text = format!(r#"{{"format":"ck-part","version":1,"features":{features}}}"#);
    let part = Part::parse(&text).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(res.errors.is_empty(), "{:?}", res.errors.iter().map(|e| format!("{} {}", e.feature, e.error.describe())).collect::<Vec<_>>());
    ex.0.body.expect("a body")
}

/// Validation issues and display-mesh issues of `b`.
fn problems(b: &Body) -> Vec<String> {
    let mut out: Vec<String> = ck_check::validate(b, ck_model::features::TOL).iter().map(|i| format!("{} {} {}", i.code, i.entity, i.detail)).collect();
    let m = ck_tess::mesh::tessellate(b).mesh;
    out.extend(check_mesh_why(b, &m.positions, &m.tri_face, &m.failed, &m.failed_why).into_iter().map(|i| format!("{} {} {}", i.code, i.entity, i.detail)));
    out
}

fn check(name: &str, b: &Body, want: f64, rel: f64, lumps: usize) {
    let v = ck_topo::mass::mass_props(b).volume;
    assert!(((v - want) / want).abs() < rel, "{name}: volume {v}, want {want} ({:.2e} off)", (v - want) / want);
    assert_eq!(b.num_lumps(), lumps, "{name}: lumps");
    let p = problems(b);
    assert!(p.is_empty(), "{name}: {p:?}");
}

/// The same body turned inside out (every face flipped) is reported as such.
fn inside_out_is_caught(name: &str, b: &Body) {
    let mut x = b.clone();
    let fs: Vec<_> = x.face_ids().collect();
    for f in fs {
        ck_topo::orient::flip_face(&mut x, f);
    }
    let codes: Vec<&str> = ck_check::validate(&x, ck_model::features::TOL).iter().map(|i| i.code).collect();
    assert!(codes.contains(&"VOLUME_NONPOSITIVE"), "{name} inside out: {codes:?}");
}

fn plane(id: &str, o: [f64; 3], x: [f64; 3], y: [f64; 3]) -> String {
    format!(r#"{{"id":"{id}","type":"plane","name":"Plane","mode":"frame","origin":[{},{},{}],"xDir":[{},{},{}],"yDir":[{},{},{}],"visible":false}}"#, o[0], o[1], o[2], x[0], x[1], x[2], y[0], y[1], y[2])
}

fn circle(id: &str, plane: &str, r: f64) -> String {
    format!(r#"{{"id":"{id}","type":"sketch","name":"S","plane":{{"kind":"feature","id":"{plane}"}},"points":[{{"id":"c1","x":0,"y":0}}],"entities":[{{"id":"e1","type":"circle","c":"c1","r":{r}}}],"constraints":[]}}"#)
}

/// Intersections 2.3e5 from the origin whose volume is tiny against that distance: the quick shares of the signed volume
/// from the origin summed to the wrong sign (two crossed cylinders of radius 0.05 whose axes miss by 1e-6, turned and moved
/// away; a cylinder of radius 0.05 cut by a crossing one of 0.050001, two pieces; a ball of radius 0.1 bored by 0.09998,
/// an equatorial ring of 3.4e-8). Each is valid, and inside out it is reported. (The two near-tangent cases are good to
/// a few 1e-6 of their volume: their boundaries lie within the 1e-6 welding tolerance of the exact ones, across a gap or a
/// wall of 1e-6 and 2e-5.)
#[test]
fn far_intersections_have_the_sign_of_their_volume() {
    let r: f64 = 0.05;
    // crossed cylinders (axes 1e-6 apart: the volume moves by (1e-6 / r)^2 of itself)
    let f = format!(
        r#"[{},{},{{"id":"F3","type":"extrude","name":"A","op":"newBody","body":"A","sketch":"F2","end":"blind","depth":0.3}},{},{},
{{"id":"F6","type":"extrude","name":"B","op":"intersect","sketch":"F5","target":[{{"body":"A"}}],"end":"blind","depth":0.3,"flip":true}},
{{"id":"F7","type":"moveBody","name":"Move","rotate":{{"angle":74.19382188087101,"axis":[0.30011578965799285,0.8253184215594804,0.47830953976742613],"origin":[0,0,0]}},"translate":[100000,-200000,50000]}}]"#,
        plane("F1", [-0.15, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]),
        circle("F2", "F1", r),
        plane("F4", [0.0, -0.15, 1e-6], [0.0, 0.0, -1.0], [-1.0, 0.0, 0.0]),
        circle("F5", "F4", r)
    );
    let b = build(&f);
    check("crossed", &b, 16.0 / 3.0 * r * r * r, 1e-8, 1);
    inside_out_is_caught("crossed", &b);
    // a cylinder cut by a slightly wider crossing one: the common part, by quadrature of its square sections
    let r2 = 0.050001f64;
    let n = 20000;
    let common: f64 = (0..n)
        .map(|k| {
            let t = -PI / 2.0 + PI * (k as f64 + 0.5) / n as f64;
            let z = r * t.sin();
            4.0 * (r * r - z * z).sqrt() * (r2 * r2 - z * z).sqrt() * r * t.cos()
        })
        .sum::<f64>()
        * PI
        / n as f64;
    let f = format!(
        r#"[{},{},{{"id":"F3","type":"extrude","name":"A","op":"newBody","body":"A","sketch":"F2","end":"blind","depth":0.3}},{},{},
{{"id":"F6","type":"extrude","name":"B","op":"cut","sketch":"F5","target":[{{"body":"A"}}],"end":"blind","depth":0.3,"flip":true}}]"#,
        plane("F1", [99999.85, -200000.0, 50000.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]),
        circle("F2", "F1", r),
        plane("F4", [100000.0, -200000.15, 50000.0], [0.0, 0.0, -1.0], [-1.0, 0.0, 0.0]),
        circle("F5", "F4", r2)
    );
    let b = build(&f);
    check("cut by a wider one", &b, PI * r * r * 0.3 - common, 1e-5, 2);
    inside_out_is_caught("cut by a wider one", &b);
    // a ball bored by a cylinder 2e-5 narrower: the ring left is pi h^3 / 6, h its height
    let f = format!(
        r#"[{{"id":"F1","type":"sphere","op":"newBody","body":"A","name":"A","center":[100000,-200000,50000],"radius":0.1}},{},{},
{{"id":"F4","type":"extrude","name":"K","op":"cut","sketch":"F3","target":[{{"body":"A"}}],"end":"blind","depth":0.3,"flip":true}}]"#,
        plane("F2", [100000.0, -200000.0, 49999.85], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]),
        circle("F3", "F2", 0.09998)
    );
    let h = 2.0 * (0.01f64 - 0.09998 * 0.09998).sqrt();
    let b = build(&f);
    check("ball bore", &b, PI * h * h * h / 6.0, 1e-5, 1);
    inside_out_is_caught("ball bore", &b);
}

/// The coaxial cut of `thin_overlaps.rs` (a wall 2e-5 thick left in a cylinder of radius 0.1), 2.3e3 and 2.3e5 from the
/// origin: volume 4.7e-3 against shares of 1e3 to 1e5.
#[test]
fn far_coaxial_cut_leaves_a_thin_wall() {
    for o in [[1000.0, -2000.0, 500.0], [100000.0, -200000.0, 50000.0]] {
        let f = format!(
            r#"[{},{},{{"id":"F3","type":"extrude","name":"A","op":"newBody","body":"A","sketch":"F2","end":"blind","depth":0.3}},{},{},
{{"id":"F6","type":"extrude","name":"K","op":"cut","sketch":"F5","target":[{{"body":"A"}}],"end":"blind","depth":0.15,"flip":true}}]"#,
            plane("F1", o, [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]),
            circle("F2", "F1", 0.1),
            plane("F4", [o[0], o[1], o[2] + 0.15], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]),
            circle("F5", "F4", 0.09998)
        );
        let want = PI * (0.01 * 0.3 - 0.09998f64 * 0.09998 * 0.15);
        let b = build(&f);
        check(&format!("coaxial at {o:?}"), &b, want, 1e-9, 1);
        inside_out_is_caught("coaxial", &b);
    }
}

/// The countersink 2e-5 wider than its hole of `thin_overlaps.rs`, 2.3e3 from the origin (where it came out valid and 1.6e-7
/// short before the cone was kept).
#[test]
fn far_countersink_2e_5_wider_than_its_hole() {
    {
        let o = [1000.0, -2000.0, 500.0];
        let f = format!(
            r#"[{{"id":"F1","type":"box","op":"newBody","body":"A","name":"A","center":[{},{},{}],"size":[0.6,0.4,0.25]}},{},
{{"id":"F3","type":"sketch","name":"Hole","plane":{{"kind":"feature","id":"F2"}},"points":[{{"id":"h1","x":0,"y":0,"fixed":true}}],"entities":[{{"id":"e1","type":"point","p":"h1"}}],"constraints":[]}},
{{"id":"F4","type":"hole","name":"Hole","sketch":"F3","kind":"csink","diameter":0.1,"cskDiameter":0.10004,"end":"through","tip":false}}]"#,
            o[0] + 0.3,
            o[1] + 0.2,
            o[2] + 0.125,
            plane("F2", [o[0] + 0.3, o[1] + 0.2, o[2] + 0.25], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0])
        );
        let (big, r, h) = (0.05002f64, 0.05f64, 2e-5f64);
        let want = 0.06 - PI * r * r * 0.25 - (PI * h / 3.0 * (big * big + big * r + r * r) - PI * r * r * h);
        let b = build(&f);
        check(&format!("countersink at {o:?}"), &b, want, 1e-9, 1);
        inside_out_is_caught("countersink", &b);
    }
}

/// The dome shell of `thin_overlaps.rs` (a dome sheet, its offset and the ring between them, knit) at a small scale 2.3e5 from
/// the origin, turned: the shell between two hemispheres, 2/3 pi ((r + d)^3 - r^3).
#[test]
fn far_offset_dome_sheet_knits_into_a_shell() {
    {
        let (r, d, o) = (0.2f64, 0.03f64, [100000.0, -200000.0, 50000.0]);
        let f = format!(
            r#"[{p1},
{{"id":"F2","type":"sketch","name":"S","plane":{{"kind":"feature","id":"F1"}},"points":[{{"id":"p1","x":{r},"y":0}},{{"id":"p2","x":0,"y":0}},{{"id":"p3","x":0,"y":{r}}},{{"id":"a1","x":0,"y":{a}}},{{"id":"a2","x":0,"y":{b}}}],"entities":[{{"id":"e1","type":"arc","c":"p2","p1":"p1","p2":"p3"}},{{"id":"ax","type":"line","p1":"a1","p2":"a2","construction":true}}],"constraints":[]}},
{{"id":"F3","type":"surfaceRevolve","name":"S","sketch":"F2","axis":"ax","end":"blind","angle":360}},
{{"id":"F4","type":"surfaceOffset","name":"O","surface":"F3","distance":{d}}},{p5},
{{"id":"F6","type":"sketch","name":"R0","plane":{{"kind":"feature","id":"F5"}},"points":[{{"id":"p1","x":{r},"y":0}},{{"id":"p2","x":{rd},"y":0}},{{"id":"a1","x":0,"y":{a}}},{{"id":"a2","x":0,"y":{b}}}],"entities":[{{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"ax","type":"line","p1":"a1","p2":"a2","construction":true}}],"constraints":[]}},
{{"id":"F7","type":"surfaceRevolve","name":"R0","sketch":"F6","axis":"ax","end":"blind","angle":360}},
{{"id":"F8","type":"knit","name":"A","surfaces":["F3","F4","F7"],"solid":true}},
{{"id":"F9","type":"moveBody","name":"Move","rotate":{{"angle":88.62476924798143,"axis":[0.7682212795973759,0.3841106397986879,0.5121475197315839],"origin":[0,0,0]}}}}]"#,
            p1 = plane("F1", o, [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
            p5 = plane("F5", o, [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
            a = -4.0 * (r + d),
            b = 4.0 * (r + d),
            rd = r + d,
        );
        let want = 2.0 / 3.0 * PI * ((r + d).powi(3) - r.powi(3));
        let b = build(&f);
        check(&format!("dome r {r} d {d}"), &b, want, 1e-9, 1);
        inside_out_is_caught("dome", &b);
    }
}
