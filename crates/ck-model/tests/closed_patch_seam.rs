//! A closed spline patch with no periodic flag, knitted with its end disks and drilled: the boolean leaves both pcurves of
//! the patch's seam on one side, and the face used to count for nothing in every volume (a 1200 pi pipe read -240 pi).
mod solids_common;
use solids_common::*;
use std::f64::consts::PI;

const PIPE: &str = r#"
{"type":"surfacePatch","id":"F1","degreeU":2,"degreeV":1,"knotsU":[0,0,0,0.25,0.25,0.5,0.5,0.75,0.75,1,1,1],"knotsV":[0,0,1,1],"points":[[[6,0,-30],[6,0,30]],[[6,6,-30],[6,6,30]],[[0,6,-30],[0,6,30]],[[-6,6,-30],[-6,6,30]],[[-6,0,-30],[-6,0,30]],[[-6,-6,-30],[-6,-6,30]],[[0,-6,-30],[0,-6,30]],[[6,-6,-30],[6,-6,30]],[[6,0,-30],[6,0,30]]],"weights":[[1,1],[0.7071067811865476,0.7071067811865476],[1,1],[0.7071067811865476,0.7071067811865476],[1,1],[0.7071067811865476,0.7071067811865476],[1,1],[0.7071067811865476,0.7071067811865476],[1,1]]},
{"type":"plane","id":"P1","mode":"frame","origin":[0,0,-30],"xDir":[1,0,0],"yDir":[0,1,0]},
{"type":"plane","id":"P2","mode":"frame","origin":[0,0,30],"xDir":[1,0,0],"yDir":[0,1,0]},
{"type":"sketch","id":"F2","plane":{"kind":"feature","id":"P1"},"points":[{"id":"c0","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c0","r":6}],"constraints":[]},
{"type":"sketch","id":"F3","plane":{"kind":"feature","id":"P2"},"points":[{"id":"c0","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c0","r":6}],"constraints":[]},
{"type":"surfacePlanar","id":"F4","sketch":"F2"},
{"type":"surfacePlanar","id":"F5","sketch":"F3"},
{"type":"knit","id":"F6","surfaces":["F1","F4","F5"],"solid":true},
{"type":"plane","id":"P4","mode":"frame","origin":[0,0,-31],"xDir":[1,0,0],"yDir":[0,1,0]},
{"type":"sketch","id":"F9","plane":{"kind":"feature","id":"P4"},"points":[{"id":"c0","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c0","r":4}],"constraints":[]},
{"type":"extrude","id":"F10","op":"cut","sketch":"F9","end":"blind","depth":62,"flip":true}"#;

const BOX: &str = r#"
{"type":"sketch","id":"R1","plane":{"kind":"feature","id":"P1"},"points":[{"id":"p0","x":0,"y":-10},{"id":"p1","x":10,"y":-10},{"id":"p2","x":10,"y":10},{"id":"p3","x":0,"y":10}],"entities":[{"type":"line","id":"l0","p1":"p0","p2":"p1"},{"type":"line","id":"l1","p1":"p1","p2":"p2"},{"type":"line","id":"l2","p1":"p2","p2":"p3"},{"type":"line","id":"l3","p1":"p3","p2":"p0"}],"constraints":[]},
{"type":"extrude","id":"R1x","op":"newBody","sketch":"R1","end":"blind","depth":70,"body":"box"}"#;

fn combined(op: &str) -> Res {
    run(&format!(r#"{PIPE},{BOX},{{"type":"combine","id":"C1","op":"{op}","target":{{"face":"F4.P"}},"tools":[{{"body":"box"}}]}}"#))
}

/// The volume with nothing kept from before the boolean: on a thread that has never measured the unbored pipe.
#[test]
fn the_drilled_patch_pipe_measures_its_volume_on_a_fresh_thread() {
    let part = ck_model::Part::from_json(&ck_json::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{PIPE}]}}"#)).unwrap()).unwrap();
    let mut ex = Exec(ck_model::features::Brep::new());
    ck_model::regen::regen(&part, &Default::default(), &mut ex);
    let body = ex.0.body.expect("a body");
    let (v, q, a) = std::thread::spawn(move || (ck_topo::mass::mass_props(&body).volume, ck_topo::mass::body_volume(&body), ck_topo::mass::surface_area(&body))).join().unwrap();
    let want = PI * (36.0 - 16.0) * 60.0;
    assert!(near(v, want, 1e-6), "mass_props {v} vs {want}");
    assert!(near(q, want, 1e-6), "body_volume {q} vs {want}");
    let area = 2.0 * PI * (6.0 + 4.0) * 60.0 + 2.0 * PI * (36.0 - 16.0);
    assert!(near(a, area, 1e-6), "surface_area {a} vs {area}");
}

#[test]
fn combining_the_drilled_patch_pipe_with_a_box_over_half_of_it() {
    let (pipe, half) = (PI * 20.0 * 60.0, PI * 10.0 * 60.0);
    let r = combined("intersect");
    assert!(r.errors.is_empty() && r.valid.is_empty(), "{:?} {:?}", r.errors, r.valid);
    assert!(near(r.vol, half, 1e-6), "intersect {} vs {half}", r.vol);
    let r = combined("split");
    assert!(r.errors.is_empty() && r.valid.is_empty(), "{:?} {:?}", r.errors, r.valid);
    assert!(near(r.vol, pipe, 1e-6), "split {} vs {pipe}", r.vol);
    let both = pipe + 10.0 * 20.0 * 70.0;
    for (op, want) in [("divide", both - half), ("exclude", both - 2.0 * half)] {
        let r = combined(op);
        assert!(r.errors.is_empty() && r.valid.is_empty(), "{op}: {:?} {:?}", r.errors, r.valid);
        assert!(near(r.vol, want, 1e-6), "{op} {} vs {want}", r.vol);
    }
}

/// Full sphere r=10 as one rational B-spline face; the only bound is the seam meridian used twice.
/// `swap`: false = u is the meridian and v the closed ring; true = u the ring.
fn sphere(swap: bool, same: bool, first_fwd: bool) -> String {
    let r = 10.0f64;
    let s2 = std::f64::consts::FRAC_1_SQRT_2;
    let mut t = String::from("ISO-10303-21;\nHEADER;FILE_DESCRIPTION((''),'2;1');FILE_NAME('','',(''),(''),'','','');FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));ENDSEC;\nDATA;\n");
    let mut n = 100;
    let prof = [(0.0, -r, 1.0), (r, -r, s2), (r, 0.0, 1.0), (r, r, s2), (0.0, r, 1.0)];
    let ring = [(1.0, 0.0, 1.0), (1.0, 1.0, s2), (0.0, 1.0, 1.0), (-1.0, 1.0, s2), (-1.0, 0.0, 1.0), (-1.0, -1.0, s2), (0.0, -1.0, 1.0), (1.0, -1.0, s2), (1.0, 0.0, 1.0)];
    let mut id = vec![vec![0; 9]; 5];
    let mut w = vec![vec![0.0; 9]; 5];
    for (i, &(rho, z, wu)) in prof.iter().enumerate() {
        for (j, &(cx, cy, wv)) in ring.iter().enumerate() {
            n += 1;
            t.push_str(&format!("#{n}=CARTESIAN_POINT('',({:?},{:?},{:?}));\n", rho * cx, rho * cy, z));
            id[i][j] = n;
            w[i][j] = wu * wv;
        }
    }
    let (rows, cols) = if swap { (9, 5) } else { (5, 9) };
    let at = |a: usize, b: usize| if swap { (b, a) } else { (a, b) };
    let net: Vec<String> = (0..rows).map(|a| format!("({})", (0..cols).map(|b| { let (i, j) = at(a, b); format!("#{}", id[i][j]) }).collect::<Vec<_>>().join(","))).collect();
    let ws: Vec<String> = (0..rows).map(|a| format!("({})", (0..cols).map(|b| { let (i, j) = at(a, b); format!("{:?}", w[i][j]) }).collect::<Vec<_>>().join(","))).collect();
    let (mu, mv, ku, kv) = if swap { ("(3,2,2,2,3)", "(3,2,3)", "(0.,0.25,0.5,0.75,1.)", "(0.,0.5,1.)") } else { ("(3,2,3)", "(3,2,2,2,3)", "(0.,0.5,1.)", "(0.,0.25,0.5,0.75,1.)") };
    t.push_str(&format!("#1=(BOUNDED_SURFACE()B_SPLINE_SURFACE(2,2,({}),.UNSPECIFIED.,.F.,.F.,.F.)B_SPLINE_SURFACE_WITH_KNOTS({mu},{mv},{ku},{kv},.UNSPECIFIED.)GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_SURFACE(({}))REPRESENTATION_ITEM('')SURFACE());\n", net.join(","), ws.join(",")));
    let col: Vec<String> = (0..5).map(|i| format!("#{}", id[i][0])).collect();
    t.push_str(&format!("#6=(BOUNDED_CURVE()B_SPLINE_CURVE(2,({}),.UNSPECIFIED.,.F.,.F.)B_SPLINE_CURVE_WITH_KNOTS((3,2,3),(0.,0.5,1.),.UNSPECIFIED.)CURVE()GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE((1.,{:?},1.,{:?},1.))REPRESENTATION_ITEM(''));\n", col.join(","), s2, s2));
    t.push_str("#2=CARTESIAN_POINT('',(0.,0.,0.));\n#3=DIRECTION('',(0.,-1.,0.));\n#4=DIRECTION('',(0.,0.,-1.));\n#5=AXIS2_PLACEMENT_3D('',#2,#3,#4);\n");
    t.push_str("#7=CARTESIAN_POINT('',(0.,0.,-10.));\n#8=VERTEX_POINT('',#7);\n#23=CARTESIAN_POINT('',(0.,0.,10.));\n#24=VERTEX_POINT('',#23);\n#9=EDGE_CURVE('',#8,#24,#6,.T.);\n");
    let (a, b) = if first_fwd { (".T.", ".F.") } else { (".F.", ".T.") };
    t.push_str(&format!("#10=ORIENTED_EDGE('',*,*,#9,{a});\n#11=ORIENTED_EDGE('',*,*,#9,{b});\n#12=EDGE_LOOP('',(#10,#11));\n#14=FACE_OUTER_BOUND('',#12,.T.);\n"));
    t.push_str(&format!("#16=ADVANCED_FACE('',(#14),#1,{});\n", if same { ".T." } else { ".F." }));
    t.push_str("#21=CLOSED_SHELL('',(#16));\n#22=MANIFOLD_SOLID_BREP('',#21);\nENDSEC;\nEND-ISO-10303-21;\n");
    t
}

/// The volume the display mesh encloses, signed by the winding of its triangles.
fn mesh_volume(b: &ck_topo::body::Body) -> f64 {
    let m = ck_tess::mesh::tessellate(b).mesh;
    m.positions
        .chunks_exact(9)
        .map(|t| {
            let p: Vec<f64> = t.iter().map(|&x| x as f64).collect();
            (p[0] * (p[4] * p[8] - p[5] * p[7]) - p[1] * (p[3] * p[8] - p[5] * p[6]) + p[2] * (p[3] * p[7] - p[4] * p[6])) / 6.0
        })
        .sum()
}

/// The other side of the seam rule: a patch closed round a ring and pinched to a pole at both ends, its one seam written
/// with both legs on one side, meets itself on the poles only. No leg may be moved over: that turned the ball inside out.
#[test]
fn a_pole_closed_spline_ball_from_step_is_not_turned_inside_out() {
    let want = 4.0 / 3.0 * PI * 1000.0;
    for swap in [false, true] {
        for same in [true, false] {
            for first_fwd in [true, false] {
                let text = sphere(swap, same, first_fwd);
                for (how, read) in [("read_step", ck_io::step::read_step(&text)), ("read_step_plain", ck_io::step::read_step_plain(&text))] {
                    let body = read.unwrap_or_else(|_| panic!("{how} reads")).body;
                    let v = mesh_volume(&body);
                    assert!((v - want).abs() < 0.01 * want, "{how} swap={swap} same={same} first_fwd={first_fwd}: mesh volume {v} vs {want}");
                }
            }
        }
    }
}
