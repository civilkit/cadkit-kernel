//! Booleans whose features are 2e-5 wide on parts a few tenths of a millimetre across: holes that overlap their neighbours by
//! 2e-5 (in a row, and six round a centre that comes free), a hole biting 2e-5 or 1e-4 into a shelled wall, a coaxial cut
//! that leaves a wall 2e-5 thick, a countersink 2e-5 wider than its hole; and the offset of a dome sheet knit into a shell.
//! Each volume is checked against its closed form and the body against `validate` and its display mesh.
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

/// Area common to two discs of radius `r` whose centres are `d` apart.
fn lens(r: f64, d: f64) -> f64 {
    2.0 * r * r * (d / (2.0 * r)).acos() - 0.5 * d * (4.0 * r * r - d * d).sqrt()
}

/// Area of the part of a disc of radius `r` beyond a chord `b` in from its rim.
fn segment(r: f64, b: f64) -> f64 {
    r * r * ((r - b) / r).acos() - (r - b) * (2.0 * r * b - b * b).sqrt()
}

fn plane(id: &str, o: [f64; 3], x: [f64; 3], y: [f64; 3]) -> String {
    format!(r#"{{"id":"{id}","type":"plane","name":"Plane","mode":"frame","origin":[{},{},{}],"xDir":[{},{},{}],"yDir":[{},{},{}],"visible":false}}"#, o[0], o[1], o[2], x[0], x[1], x[2], y[0], y[1], y[2])
}

fn circle(id: &str, plane: &str, r: f64) -> String {
    format!(r#"{{"id":"{id}","type":"sketch","name":"S","plane":{{"kind":"feature","id":"{plane}"}},"points":[{{"id":"c1","x":0,"y":0}}],"entities":[{{"id":"e1","type":"circle","c":"c1","r":{r}}}],"constraints":[]}}"#)
}

/// A row of five through holes of radius 0.04 in a 1.2 x 0.4 x 0.1 plate, 0.07998 apart: each overlaps the next by 2e-5. The
/// rims cross at a 2.6 degree angle 1.8e-3 apart; taken for one tangent touch, the lens between them was lost and the
/// boolean fell back to a welding tolerance that merged the holes' walls (EDGE_OFF_SURFACE 2e-5).
#[test]
fn holes_in_a_row_overlapping_by_2e_5() {
    let f = format!(
        r#"[{{"id":"F1","type":"box","op":"newBody","body":"A","name":"A","center":[0.6,0.2,0.05],"size":[1.2,0.4,0.1]}},{},{},
{{"id":"F4","type":"extrude","name":"H","op":"cut","sketch":"F3","target":[{{"body":"A"}}],"end":"blind","depth":0.1,"flip":true}},
{{"id":"F5","type":"lpattern","name":"Pattern","seeds":["F4"],"dir":{{"kind":"vector","dir":[1,0,0]}},"count":5,"spacing":0.07998}}]"#,
        plane("F2", [0.44004, 0.2, 0.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]),
        circle("F3", "F2", 0.04)
    );
    let r: f64 = 0.04;
    let want = 0.048 - 0.1 * (5.0 * PI * r * r - 4.0 * lens(r, 0.07998));
    check("row", &build(&f), want, 1e-9, 1);
}

/// Six through holes of radius 0.05 round a circle of radius 0.09998 in a disc of radius 0.4: neighbours overlap by 2e-5
/// and cut the middle of the disc free, so two bodies remain.
#[test]
fn six_holes_round_a_centre_cut_it_free() {
    let f = format!(
        r#"[{},{},{{"id":"F3","type":"extrude","name":"A","op":"newBody","body":"A","sketch":"F2","end":"blind","depth":0.1}},{},{},
{{"id":"F6","type":"extrude","name":"H","op":"cut","sketch":"F5","target":[{{"body":"A"}}],"end":"blind","depth":0.1,"flip":true}},
{{"id":"F7","type":"cpattern","name":"Pattern","seeds":["F6"],"axis":{{"kind":"axis","point":[0,0,0],"dir":[0,0,1]}},"count":6,"angle":360,"equal":true}}]"#,
        plane("F1", [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]),
        circle("F2", "F1", 0.4),
        plane("F4", [0.09998, 0.0, 0.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]),
        circle("F5", "F4", 0.05)
    );
    let r: f64 = 0.05;
    let want = PI * 0.16 * 0.1 - 0.1 * (6.0 * PI * r * r - 6.0 * lens(r, 0.09998));
    check("ring", &build(&f), want, 1e-9, 2);
}

/// A 0.6 x 0.4 x 0.25 block hollowed to 0.03 walls with its top open, then a through hole of radius 0.05 whose rim bites
/// `bite` into the wall at x = 0.03. The notch is 2e-5 or 1e-4 deep and 2.8e-3 or 6.3e-3 long; a point of it was read as
/// outside the hole's cap (the cap's polygon sags 1e-4 inside its rim), and a retry at 1e-4 dropped the notch.
#[test]
fn hole_biting_a_shelled_wall() {
    for bite in [2e-5, 1e-4] {
        let cx = 0.08 - bite;
        let f = format!(
            r#"[{{"id":"F1","type":"box","op":"newBody","body":"A","name":"A","center":[0.3,0.2,0.125],"size":[0.6,0.4,0.25]}},
{{"id":"F2","type":"shell","name":"Shell","faces":["F1.C1"],"thickness":0.03}},{},{},
{{"id":"F5","type":"extrude","name":"H","op":"cut","sketch":"F4","target":[{{"body":"A"}}],"end":"blind","depth":0.25,"flip":true}}]"#,
            plane("F3", [cx, 0.2, 0.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]),
            circle("F4", "F3", 0.05)
        );
        let r: f64 = 0.05;
        let shell = 0.06 - 0.54 * 0.34 * 0.22;
        let want = shell - PI * r * r * 0.03 - segment(r, bite) * 0.22;
        check(&format!("bite {bite}"), &build(&f), want, 1e-9, 1);
    }
}

/// A cylinder of radius 0.1 and height 0.3 with a coaxial cylinder of radius 0.09998 cut from its upper half: a wall 2e-5 thick
/// stays. The cut's rim on the top face lies 2e-5 inside the top face's rim and was trimmed away as outside it (the top face's
/// polygon sags 1e-4 inside its rim).
#[test]
fn coaxial_cut_leaves_a_thin_wall() {
    {
        let o = [0.0, 0.0, 0.0];
        let f = format!(
            r#"[{},{},{{"id":"F3","type":"extrude","name":"A","op":"newBody","body":"A","sketch":"F2","end":"blind","depth":0.3}},{},{},
{{"id":"F6","type":"extrude","name":"K","op":"cut","sketch":"F5","target":[{{"body":"A"}}],"end":"blind","depth":0.15,"flip":true}}]"#,
            plane("F1", o, [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]),
            circle("F2", "F1", 0.1),
            plane("F4", [o[0], o[1], o[2] + 0.15], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]),
            circle("F5", "F4", 0.09998)
        );
        let want = PI * (0.01 * 0.3 - 0.09998f64 * 0.09998 * 0.15);
        check(&format!("coaxial at {o:?}"), &build(&f), want, 1e-9, 1);
    }
}

/// A through hole of diameter 0.1 with a 90 degree countersink of diameter 0.10004 in a 0.6 x 0.4 x 0.25 block. The
/// countersink cone is 2e-5 tall; sampled 7e-6 under the top face it meets at 45 degrees, it was read as lying on that face
/// and dropped, and a retry at 1e-4 merged it into the hole's wall (2e-5 off it).
#[test]
fn countersink_2e_5_wider_than_its_hole() {
    {
        let o = [0.0, 0.0, 0.0];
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
        check(&format!("countersink at {o:?}"), &build(&f), want, 1e-9, 1);
    }
}

/// A quarter circle of radius `r` turned into a dome sheet, offset by `d` outward, and the flat ring between the two rims,
/// knit into a solid: the shell between two hemispheres, 2/3 pi ((r + d)^3 - r^3). The offset dropped the dome's pcurves and
/// projected its seam onto the moved sphere, where both sides of the seam met at the pole: the offset face had no area and
/// the knit solid was off by up to 94 percent. Turned about the origin.
#[test]
fn offset_dome_sheet_knits_into_a_shell() {
    for (r, d, o) in [(20.0f64, 3.0f64, [0.0, 0.0, 0.0]), (5.0, 20.0, [0.0, 0.0, 0.0])] {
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

/// A cone (base radius 15, height 20) joined to a 60 x 40 x 25 block whose floor its apex pierces by `p`. The union is one
/// solid of the two volumes (the tip inside the block is under 1e-12 of either) or a refusal; never the cone and the block
/// as two lumps passing into each other, each a valid shell (at 5e-5 and 1e-5 the tip's disc in the floor was classified
/// by rays a tolerance off the cone near its apex, kept, and the union came apart).
#[test]
fn cone_apex_piercing_a_floor_joins_or_is_refused() {
    let want = 60.0 * 40.0 * 25.0 + PI * 15.0 * 15.0 * 20.0 / 3.0;
    for k in [1.0, 0.01, 100.0] {
        for p in [1e-4, 5e-5, 2e-5, 1e-5] {
            let zc = (20.0 - p / k + 12.5) * k;
            let (o, r, h, sx, sy, sz) = ([30.0 * k, 20.0 * k], 15.0 * k, 20.0 * k, 60.0 * k, 40.0 * k, 25.0 * k);
            let f = format!(
                r#"[{{"id":"F1","mode":"frame","name":"Plane","origin":[{},{},0],"type":"plane","visible":false,"xDir":[0,1,0],"yDir":[0,0,1]}},{{"constraints":[],"entities":[{{"id":"e1","p1":"p1","p2":"p2","type":"line"}},{{"id":"e2","p1":"p2","p2":"p3","type":"line"}},{{"id":"e3","p1":"p3","p2":"p1","type":"line"}},{{"construction":true,"id":"ax","p1":"a1","p2":"a2","type":"line"}}],"id":"F2","name":"A","plane":{{"id":"F1","kind":"feature"}},"points":[{{"id":"p1","x":0,"y":0}},{{"id":"p2","x":{r},"y":0}},{{"id":"p3","x":0,"y":{h}}},{{"fixed":true,"id":"a1","x":0,"y":0}},{{"id":"a2","x":0,"y":{h}}}],"type":"sketch"}},{{"angle":360,"axis":"ax","body":"A","end":"blind","id":"F3","name":"A","op":"newBody","sketch":"F2","type":"revolve"}},{{"center":[{},{},{zc}],"id":"F4","name":"B","op":"add","size":[{sx},{sy},{sz}],"target":[{{"body":"A"}}],"type":"box"}}]"#,
                o[0], o[1], o[0], o[1]
            );
            let text = format!(r#"{{"format":"ck-part","version":1,"features":{f}}}"#);
            let part = Part::parse(&text).unwrap();
            let mut ex = Exec(Brep::new());
            let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
            let name = format!("apex k {k} p {p}");
            if !res.errors.is_empty() {
                continue;
            }
            check(&name, &ex.0.body.expect("a body"), want * k * k * k, 1e-9, 1);
        }
    }
}

/// Regression for the Round-2 adversarial probe (`u_block_20gon_apex`, `p = 5e-5`):
/// a piercing lump with many vertices/edges inside the partner lump's bounding box must never
/// bypass `lumps_overlap` via subsampling - it must either merge into 1 lump or refuse.
#[test]
fn many_vertex_piercing_cone_never_escapes_lumps_overlap() {
    for n in [20usize, 40usize] {
        let mut pts = String::new();
        let mut ents = String::new();
        for i in 0..n {
            let a = 2.0 * PI * (i as f64) / (n as f64);
            let (x, y) = (30.0 + 10.0 * a.cos(), 20.0 + 10.0 * a.sin());
            if i > 0 {
                pts.push(',');
                ents.push(',');
            }
            pts.push_str(&format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#));
            let j = (i + 1) % n;
            ents.push_str(&format!(r#"{{"id":"e{i}","type":"line","p1":"p{i}","p2":"p{j}"}}"#));
        }
        let f = format!(
            r#"[{{"id":"F1","type":"box","op":"newBody","body":"A","center":[30,20,22.5],"size":[60,40,45]}},
{{"id":"F2","type":"box","op":"cut","target":[{{"body":"A"}}],"center":[30,20,9.499975],"size":[40,30,20.99995]}},
{{"id":"F3","type":"plane","mode":"frame","origin":[0,0,1],"xDir":[1,0,0],"yDir":[0,1,0]}},
{{"id":"F4","type":"sketch","plane":{{"kind":"feature","id":"F3"}},"points":[{pts}],"entities":[{ents}],"constraints":[]}},
{{"id":"F5","type":"extrude","op":"newBody","body":"B","sketch":"F4","end":"blind","depth":5}},
{{"id":"F6","type":"plane","mode":"frame","origin":[30,20,6],"xDir":[0,1,0],"yDir":[0,0,1]}},
{{"id":"F7","type":"sketch","plane":{{"kind":"feature","id":"F6"}},"points":[{{"id":"p1","x":0,"y":0}},{{"id":"p2","x":6,"y":0}},{{"id":"p3","x":0,"y":14}},{{"id":"a1","x":0,"y":0,"fixed":true}},{{"id":"a2","x":0,"y":14}}],"entities":[{{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"line","p1":"p2","p2":"p3"}},{{"id":"e3","type":"line","p1":"p3","p2":"p1"}},{{"id":"ax","type":"line","p1":"a1","p2":"a2","construction":true}}],"constraints":[]}},
{{"id":"F8","type":"revolve","op":"add","target":[{{"body":"B"}}],"sketch":"F7","axis":"ax","end":"blind","angle":360}},
{{"id":"F9","type":"combine","op":"union","target":{{"body":"A"}},"tools":[{{"body":"B"}}]}}]"#
        );
        let text = format!(r#"{{"format":"ck-part","version":1,"features":{f}}}"#);
        let part = Part::parse(&text).unwrap();
        let mut ex = Exec(Brep::new());
        let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
        if res.errors.is_empty() {
            let b = ex.0.body.expect("a body");
            assert_eq!(b.num_lumps(), 1, "u_block_{n}gon_apex returned {} overlapping lumps without error", b.num_lumps());
        }
    }
}
