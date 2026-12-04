//! Sheet metal with holes and windows in its panels: `sheetConvert` of a plate with round holes and rounded corners (the hole walls
//! are not bends), an edge flange picked on the edge of a window (refused with the reason), and the arcs of non-circular holes kept
//! as true arcs once the sheet is a panel tree.
use ck_geom::surface::Surface;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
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

struct Out {
    brep: Brep,
    errors: Vec<(String, String)>,
    details: Vec<String>,
    frame: Option<ck_core::linalg::Frame>,
}

impl Out {
    fn body(&self) -> &Body {
        self.brep.body.as_ref().expect("a body")
    }
}

fn run(features: &[String]) -> Out {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    Out {
        brep: ex.0,
        errors: r.errors.iter().map(|e| (e.feature.clone(), e.error.code.clone())).collect(),
        details: r.errors.iter().map(|e| ck_json::Json::Obj(e.error.params.clone()).get_str("detail").unwrap_or("").to_string()).collect(),
        frame: r.sketches.first().map(|s| s.frame),
    }
}

fn ok(o: &Out) {
    assert!(o.errors.is_empty(), "{:?} {:?}", o.errors, o.details);
}

fn valid_one_lump(o: &Out) -> f64 {
    let b = o.body();
    let bad = ck_check::validate(b, 1e-6);
    assert!(bad.is_empty(), "{:?}", bad.iter().map(|i| i.code).collect::<Vec<_>>());
    assert_eq!(b.num_lumps(), 1, "one lump");
    ck_topo::mass::mass_props(b).volume
}

fn rel(a: f64, b: f64, tol: f64, what: &str) {
    assert!((a - b).abs() <= tol * b.abs().max(1.0), "{what}: {a} vs {b}");
}

fn cylinders(o: &Out) -> usize {
    let b = o.body();
    b.face_ids().filter(|&f| matches!(b.face(f).surface, Surface::Cylinder { .. })).count()
}

const RULE: &str = r#"{"type":"sheetRules","id":"R1","name":"R","thickness":2,"kFactor":0.44,"bendRadius":2}"#;
const BASE: &str = r#"{"type":"baseFlange","id":"B1","sketch":"S1"}"#;

/// A sketch built from points and entities.
struct Sk {
    pts: Vec<String>,
    ents: Vec<String>,
}

impl Sk {
    fn new() -> Sk {
        Sk { pts: vec![], ents: vec![] }
    }
    fn p(&mut self, x: f64, y: f64) -> String {
        let id = format!("p{}", self.pts.len() + 1);
        self.pts.push(format!(r#"{{"id":"{id}","x":{x},"y":{y}}}"#));
        id
    }
    fn e(&mut self) -> String {
        format!("e{}", self.ents.len() + 1)
    }
    /// A closed polygon.
    fn poly(&mut self, q: &[(f64, f64)]) {
        let ids: Vec<String> = q.iter().map(|v| self.p(v.0, v.1)).collect();
        for i in 0..ids.len() {
            let e = self.e();
            self.ents.push(format!(r#"{{"type":"line","id":"{e}","p1":"{}","p2":"{}"}}"#, ids[i], ids[(i + 1) % ids.len()]));
        }
    }
    fn circle(&mut self, cx: f64, cy: f64, r: f64) {
        let c = self.p(cx, cy);
        let e = self.e();
        self.ents.push(format!(r#"{{"type":"circle","id":"{e}","c":"{c}","r":{r}}}"#));
    }
    /// A slot from `(x0, y)` to `(x1, y)`, `w` wide: two lines and two half circles.
    fn slot(&mut self, x0: f64, x1: f64, y: f64, w: f64) {
        let h = w * 0.5;
        let (a, b, c, d) = (self.p(x0, y - h), self.p(x1, y - h), self.p(x1, y + h), self.p(x0, y + h));
        let (k1, k2) = (self.p(x1, y), self.p(x0, y));
        let e = self.e();
        self.ents.push(format!(r#"{{"type":"line","id":"{e}","p1":"{a}","p2":"{b}"}}"#));
        let e = self.e();
        self.ents.push(format!(r#"{{"type":"arc","id":"{e}","c":"{k1}","p1":"{b}","p2":"{c}"}}"#));
        let e = self.e();
        self.ents.push(format!(r#"{{"type":"line","id":"{e}","p1":"{c}","p2":"{d}"}}"#));
        let e = self.e();
        self.ents.push(format!(r#"{{"type":"arc","id":"{e}","c":"{k2}","p1":"{d}","p2":"{a}"}}"#));
    }
    /// A rectangle `x0..x1`, `y0..y1` with its corner at `(x1, y1)` rounded with `r`.
    fn rounded_rect(&mut self, x0: f64, y0: f64, x1: f64, y1: f64, r: f64) {
        let (a, b, c, d, e_) = (self.p(x0, y0), self.p(x1, y0), self.p(x1, y1 - r), self.p(x1 - r, y1), self.p(x0, y1));
        let k = self.p(x1 - r, y1 - r);
        for (p1, p2) in [(&a, &b), (&b, &c)] {
            let e = self.e();
            self.ents.push(format!(r#"{{"type":"line","id":"{e}","p1":"{p1}","p2":"{p2}"}}"#));
        }
        let e = self.e();
        self.ents.push(format!(r#"{{"type":"arc","id":"{e}","c":"{k}","p1":"{c}","p2":"{d}"}}"#));
        for (p1, p2) in [(&d, &e_), (&e_, &a)] {
            let e = self.e();
            self.ents.push(format!(r#"{{"type":"line","id":"{e}","p1":"{p1}","p2":"{p2}"}}"#));
        }
    }
    fn build(&self, id: &str) -> String {
        format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, self.pts.join(","), self.ents.join(","))
    }
}

/// A point on the sketch plane at `(x, y)`, `h` above it, in world coordinates.
fn at(x: f64, y: f64, h: f64) -> String {
    let mut s = Sk::new();
    s.poly(&[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)]);
    let f = run(&[s.build("S1")]).frame.expect("sketch frame");
    let p = f.o + f.x * x + f.y * y + f.z * h;
    format!("[{},{},{}]", p.x, p.y, p.z)
}

fn flange(id: &str, p: (f64, f64, f64), fields: &str) -> String {
    format!(r#"{{"type":"edgeFlange","id":"{id}","edges":[{}],{fields}}}"#, at(p.0, p.1, p.2))
}

const CONVERT: &str = r#"{"type":"sheetConvert","id":"V1"}"#;

// ---------------------------------------------------------------- sheetConvert: hole walls are not bends

/// The 100 x 60 plate with a round hole (r 5 at (20, 30)) and a slot (x 50..70 at y 30, 10 wide).
fn plate_with_holes() -> Sk {
    let mut s = Sk::new();
    s.poly(&[(0.0, 0.0), (100.0, 0.0), (100.0, 60.0), (0.0, 60.0)]);
    s.circle(20.0, 30.0, 5.0);
    s.slot(50.0, 70.0, 30.0, 10.0);
    s
}

#[test]
fn convert_a_plate_with_round_holes() {
    // a plain extrude, not a sheet: a plate with a round hole, a slot and a rounded corner
    let mut s = Sk::new();
    s.rounded_rect(0.0, 0.0, 100.0, 60.0, 10.0);
    s.circle(20.0, 30.0, 5.0);
    s.slot(50.0, 70.0, 30.0, 10.0);
    let x = r#"{"type":"extrude","id":"X1","op":"add","sketch":"S1","end":"blind","depth":2}"#.to_string();
    let a = run(&[RULE.into(), s.build("S1"), x.clone()]);
    ok(&a);
    let v = valid_one_lump(&a);
    let b = run(&[RULE.into(), s.build("S1"), x, CONVERT.into()]);
    ok(&b);
    rel(valid_one_lump(&b), v, 1e-9, "converted volume");
    // the walls stay cylinders: the hole, the two slot ends, the corner
    assert_eq!(cylinders(&b), cylinders(&a), "cylinder faces");
    assert!(b.brep.sheet.model.is_some(), "a sheet");
}

#[test]
fn convert_a_flanged_sheet_with_holes() {
    let s = plate_with_holes();
    let fl = flange("E1", (50.0, 0.0, 2.0), r#""height":20"#);
    let a = run(&[RULE.into(), s.build("S1"), BASE.into(), fl.clone()]);
    ok(&a);
    let v = valid_one_lump(&a);
    let b = run(&[RULE.into(), s.build("S1"), BASE.into(), fl, CONVERT.into()]);
    ok(&b);
    rel(valid_one_lump(&b), v, 1e-9, "converted volume");
    let m = b.brep.sheet.model.as_ref().expect("a sheet");
    assert_eq!(m.tree.as_ref().expect("a panel tree").bends.len(), 1, "one bend, the hole walls are not bends");
    // a flange on the converted sheet
    let more = flange("E2", (50.0, 60.0, 2.0), r#""height":10"#);
    let c = run(&[RULE.into(), s.build("S1"), BASE.into(), flange("E1", (50.0, 0.0, 2.0), r#""height":20"#), CONVERT.into(), more]);
    ok(&c);
    assert!(valid_one_lump(&c) > v + 100.0 * 6.0 * 2.0 * 0.9);
}

// ---------------------------------------------------------------- an edge flange picked on the edge of a window

fn plate_with_window() -> Sk {
    let mut s = Sk::new();
    s.poly(&[(0.0, 0.0), (100.0, 0.0), (100.0, 60.0), (0.0, 60.0)]);
    s.poly(&[(30.0, 20.0), (70.0, 20.0), (70.0, 40.0), (30.0, 40.0)]);
    s
}

#[test]
fn flange_on_a_window_edge_is_refused() {
    let s = plate_with_window();
    // on the plate alone, and on a sheet that already has a flange (the panel tree)
    // (a partial flange makes the sheet a panel tree)
    for before in [vec![], vec![flange("E1", (50.0, 60.0, 2.0), r#""height":20,"start":10,"length":30"#)]] {
        for p in [(50.0, 20.0, 2.0), (50.0, 40.0, 0.0), (30.0, 30.0, 1.0)] {
            let mut fs = vec![RULE.to_string(), s.build("S1"), BASE.into()];
            fs.extend(before.clone());
            fs.push(flange("E2", p, r#""height":10"#));
            let o = run(&fs);
            assert_eq!(o.errors, vec![("E2".to_string(), "sheetMetalUnsupported".to_string())], "pick {p:?}, {} flanges before", before.len());
            assert!(o.details[0].contains("window"), "{}", o.details[0]);
        }
        // an outline edge of the same plate still takes a flange
        let mut fs = vec![RULE.to_string(), s.build("S1"), BASE.into()];
        fs.extend(before.clone());
        fs.push(flange("E2", (50.0, 0.0, 2.0), r#""height":10"#));
        let o = run(&fs);
        ok(&o);
        valid_one_lump(&o);
    }
}

// ---------------------------------------------------------------- sheetConvert: a bend rooted on the edge of a window

/// A tab cut free inside the window (x 30..70, y 20..40) of the 100 x 60 x 2 plate and bent up out of it: rooted on the
/// window's edge y = 20 over x 40..60, a 90 degree bend of inner radius 2 (axis along x through y 20, z 4) and a straight
/// leg 8 high. Built as plain solids (an extrude of the plate, an extrude of the tab's section): the body to convert.
fn tab_in_window() -> Vec<String> {
    let s = plate_with_window();
    let plate = r#"{"type":"extrude","id":"X1","op":"add","sketch":"S1","end":"blind","depth":2}"#.to_string();
    let plane = r#"{"type":"plane","id":"P1","mode":"offset","base":{"kind":"std","id":"yz"},"offset":40}"#.to_string();
    // the section in the yz plane (sketch x = world y, sketch y = world z)
    let tab = r#"{"type":"sketch","id":"S2","plane":{"kind":"feature","id":"P1"},"points":[{"id":"c","x":20,"y":4},{"id":"o0","x":20,"y":0},{"id":"i0","x":20,"y":2},{"id":"i1","x":22,"y":4},{"id":"i2","x":22,"y":12},{"id":"o2","x":24,"y":12},{"id":"o1","x":24,"y":4}],"entities":[{"id":"e1","type":"line","p1":"o0","p2":"i0"},{"id":"e2","type":"arc","c":"c","p1":"i0","p2":"i1"},{"id":"e3","type":"line","p1":"i1","p2":"i2"},{"id":"e4","type":"line","p1":"i2","p2":"o2"},{"id":"e5","type":"line","p1":"o2","p2":"o1"},{"id":"e6","type":"arc","c":"c","p1":"o0","p2":"o1"}],"constraints":[]}"#.to_string();
    let leg = r#"{"type":"extrude","id":"X2","op":"add","sketch":"S2","end":"blind","depth":20}"#.to_string();
    vec![RULE.into(), s.build("S1"), plate, plane, tab, leg]
}

fn loop_area(l: &[[f64; 2]]) -> f64 {
    let n = l.len();
    (0..n).map(|i| l[i][0] * l[(i + 1) % n][1] - l[(i + 1) % n][0] * l[i][1]).sum::<f64>() * 0.5
}

#[test]
fn convert_a_tab_bent_out_of_a_window() {
    let a = run(&tab_in_window());
    ok(&a);
    let v = valid_one_lump(&a);
    // plate less window, bend quarter annulus, leg
    rel(v, 6000.0 * 2.0 - 800.0 * 2.0 + 20.0 * (PI / 4.0) * (16.0 - 4.0) + 20.0 * 2.0 * 8.0, 1e-9, "the body");
    let mut fs = tab_in_window();
    fs.push(CONVERT.into());
    let b = run(&fs);
    ok(&b);
    rel(valid_one_lump(&b), v, 1e-9, "converted volume");
    let m = b.brep.sheet.model.as_ref().expect("a sheet");
    let tree = m.tree.as_ref().expect("a panel tree");
    assert_eq!(tree.bends.len(), 1, "the tab's bend, rooted on the window");
    let bend = &tree.bends[0];
    rel(bend.angle, PI / 2.0, 1e-9, "bend angle");
    rel(bend.radius, 2.0, 1e-9, "bend radius");
    // the flat: the plate with the window less the unbent tab (a slot round it); the tab inside the slot is material
    let fp = tree.flat_pattern(&m.sheet.rule, false);
    let net: f64 = fp.outline.iter().enumerate().map(|(i, l)| if i == 0 { loop_area(l).abs() } else { -loop_area(l).abs() }).sum();
    let ba = (2.0 + 0.44 * 2.0) * PI / 2.0;
    rel(net, 6000.0 - 800.0 + 20.0 * (ba + 8.0), 1e-9, "flat area");
    assert_eq!(fp.outline.len(), 2, "the outline and the slot round the tab: {:?}", fp.outline.iter().map(|l| loop_area(l)).collect::<Vec<_>>());
    // the converted sheet takes a flange on its outline
    fs.push(flange("E2", (50.0, 0.0, 2.0), r#""height":10"#));
    let c = run(&fs);
    ok(&c);
    let vc = valid_one_lump(&c);
    assert!(vc > v + 100.0 * 6.0 * 2.0 * 0.9, "flanged {vc} vs {v}");
}

#[test]
fn convert_a_tab_in_a_window_one_thickness_wider_than_it() {
    // the window x 38..62 round the tab x 40..60: the window's side walls face the tab's side walls across a gap of exactly
    // one thickness. With outward normals those faces give d_a + d_b = -t (air between them), not +t (material): they are not
    // the two faces of a panel and the convert must not pair them
    let mut fs = tab_in_window();
    let mut s = Sk::new();
    s.poly(&[(0.0, 0.0), (100.0, 0.0), (100.0, 60.0), (0.0, 60.0)]);
    s.poly(&[(38.0, 20.0), (62.0, 20.0), (62.0, 40.0), (38.0, 40.0)]);
    fs[1] = s.build("S1");
    let a = run(&fs);
    ok(&a);
    let v = valid_one_lump(&a);
    rel(v, 6000.0 * 2.0 - 480.0 * 2.0 + 20.0 * (PI / 4.0) * (16.0 - 4.0) + 20.0 * 2.0 * 8.0, 1e-9, "the body");
    fs.push(CONVERT.into());
    let b = run(&fs);
    ok(&b);
    rel(valid_one_lump(&b), v, 1e-9, "converted volume");
    let m = b.brep.sheet.model.as_ref().expect("a sheet");
    let tree = m.tree.as_ref().expect("a panel tree");
    rel(m.sheet.rule.thickness, 2.0, 1e-12, "thickness");
    assert_eq!(tree.bends.len(), 1, "the tab's bend");
    // the bend is as wide as the tab, on both of its sides
    let bend = &tree.bends[0];
    rel(bend.v0[1] - bend.v0[0], 20.0, 1e-9, "bend width at the root");
    assert_eq!(bend.v0, bend.v1, "a straight-sided bend");
}

// ---------------------------------------------------------------- arcs of non-circular holes stay arcs on the panel tree

/// Volume of one 90 degree bend of the rule (t 2, r 2) across `width`.
fn bend_vol(width: f64) -> f64 {
    width * (PI / 4.0) * (16.0 - 4.0)
}

#[test]
fn slot_arcs_stay_cylinders_after_a_flange() {
    let s = plate_with_holes();
    let base = run(&[RULE.into(), s.build("S1"), BASE.into()]);
    ok(&base);
    let c0 = cylinders(&base);
    let plate = 100.0 * 56.0 - 25.0 * PI - (200.0 + 25.0 * PI);
    let want = plate * 2.0 + bend_vol(100.0) + 16.0 * 100.0 * 2.0;
    // a whole-edge flange (the plate form) and the same flange given as a partial one from 0 to 100 (the panel tree)
    for fields in [r#""height":20"#, r#""height":20,"start":0,"length":100"#] {
        let o = run(&[RULE.into(), s.build("S1"), BASE.into(), flange("E1", (50.0, 0.0, 2.0), fields)]);
        ok(&o);
        assert_eq!(o.brep.sheet.model.as_ref().unwrap().tree.is_some(), fields.contains("start"), "{fields}");
        // the flange adds the two cylinders of its bend; the hole and the slot ends are still cylinders
        assert_eq!(cylinders(&o), c0 + 2, "cylinder faces, {fields}");
        // exact volume: the plate stops 4 short of the flanged edge, the holes are true circles
        rel(valid_one_lump(&o), want, 1e-9, &format!("volume, {fields}"));
    }
    // a slot cut through a flanged sheet (sheetCut) is also cut with true arcs
    let mut cut = Sk::new();
    cut.slot(20.0, 40.0, 50.0, 6.0);
    let fl = flange("E1", (50.0, 0.0, 2.0), r#""height":20"#);
    let u = run(&[RULE.into(), s.build("S1"), BASE.into(), fl.clone()]);
    let o = run(&[RULE.into(), s.build("S1"), BASE.into(), fl, cut.build("S2"), r#"{"type":"sheetCut","id":"X1","sketch":"S2"}"#.into()]);
    ok(&o);
    assert_eq!(cylinders(&o), cylinders(&u) + 2, "slot ends of the cut");
    rel(valid_one_lump(&o), valid_one_lump(&u) - (20.0 * 6.0 + 9.0 * PI) * 2.0, 1e-9, "volume of the cut");
}

// ---------------------------------------------------------------- a bend-only flange of large radius on the side of a leg

#[test]
fn bend_only_flange_on_the_side_of_a_leg() {
    // a flange 64 high on the bottom edge (leg 60 from the bend end), then on the side wall of its leg a 55 degree bend of inside
    // radius 46 with no flat leg after it (the height is the minimum, (r + t) tan(a / 2) from the outer virtual sharp)
    let (r, a, t) = (46.0, 55f64.to_radians(), 2.0);
    let h = (r + t) * (a / 2.0).tan();
    let e1 = flange("E1", (50.0, 0.0, 2.0), r#""height":64"#);
    let e2 = format!(r#"{{"type":"edgeFlange","id":"E2","edges":[{{"role":"P1.side.end"}}],"height":{h},"angle":55,"radius":46,"position":"outside"}}"#);
    let a1 = run(&[RULE.into(), plate_with_holes().build("S1"), BASE.into(), e1.clone()]);
    ok(&a1);
    let o = run(&[RULE.into(), plate_with_holes().build("S1"), BASE.into(), e1, e2]);
    ok(&o);
    // the bend: (r + t / 2) a t across the leg's width (60)
    let want = valid_one_lump(&a1) + ((r + t) * (r + t) - r * r) * a / 2.0 * 60.0;
    rel(valid_one_lump(&o), want, 1e-6, "volume with the rolled wall");
}
