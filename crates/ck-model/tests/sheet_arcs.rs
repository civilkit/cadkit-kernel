//! The flat sheet keeps true circles and arcs: `sheetConvert` of a plate with a round hole, a slot and a rounded corner, then
//! `unfold`, gives a flat solid whose hole is one cylinder bounded by two circles and whose slot is two arcs and two lines (not
//! hundreds of planar facets); the same for a sketched sheet and for a `sheetCut` circle. Only edges that were exact circles
//! come back as arcs: an ellipse hole and a polygon that merely has its corners on a circle stay lines.
use ck_geom::curve::Curve;
use ck_geom::surface::Surface;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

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
    /// The `flatPattern` of the last feature that reported one.
    fp: Option<ck_json::Json>,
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
    // the flat pattern of the last feature that has one (the entries are sorted by id)
    let wire = r.to_json();
    let entries = wire.get_arr("sheetMetal").unwrap_or(&[]);
    let fp = features.iter().rev().filter_map(|f| ck_json::parse(f).ok()?.get_str("id").map(str::to_string)).find_map(|id| {
        entries.iter().find(|e| e.get_str("id") == Some(id.as_str())).and_then(|e| e.get("flatPattern").cloned())
    });
    Out {
        fp,
        brep: ex.0,
        errors: r.errors.iter().map(|e| (e.feature.clone(), e.error.code.clone())).collect(),
        details: r.errors.iter().map(|e| ck_json::Json::Obj(e.error.params.clone()).get_str("detail").unwrap_or("").to_string()).collect(),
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

/// The cylindrical faces of the body: radius, number of edges, and whether its rims are two circles (top and bottom; any other
/// edge is a straight seam or side line, none a sampled chord).
fn cylinders(b: &Body) -> Vec<(f64, usize, bool)> {
    let mut out = vec![];
    for f in b.face_ids() {
        if let Surface::Cylinder { r, .. } = &b.face(f).surface {
            let edges: Vec<_> = b.face(f).loops.iter().flat_map(|&l| b.lp(l).coedges.iter().map(|&c| b.coedge(c).edge).collect::<Vec<_>>()).collect();
            let circles = edges.iter().filter(|&&e| matches!(b.edge(e).curve, Curve::Circle { .. })).count();
            let all = circles == 2 && edges.iter().all(|&e| matches!(b.edge(e).curve, Curve::Circle { .. } | Curve::Line { .. }));
            out.push((*r, edges.len(), all));
        }
    }
    out.sort_by(|a, b| a.0.total_cmp(&b.0));
    out
}

fn with_radius(c: &[(f64, usize, bool)], r: f64) -> Vec<(f64, usize, bool)> {
    c.iter().copied().filter(|x| (x.0 - r).abs() < 1e-9).collect()
}

const RULE: &str = r#"{"type":"sheetRules","id":"R1","name":"R","thickness":2,"kFactor":0.44,"bendRadius":2}"#;
const BASE: &str = r#"{"type":"baseFlange","id":"B1","sketch":"S1"}"#;
const CONVERT: &str = r#"{"type":"sheetConvert","id":"V1"}"#;
const UNFOLD: &str = r#"{"type":"unfold","id":"U1"}"#;
const REFOLD: &str = r#"{"type":"refold","id":"U2"}"#;
const EXTRUDE: &str = r#"{"type":"extrude","id":"X1","op":"add","sketch":"S1","end":"blind","depth":2}"#;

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
    fn line(&mut self, a: &str, b: &str) {
        let e = self.e();
        self.ents.push(format!(r#"{{"type":"line","id":"{e}","p1":"{a}","p2":"{b}"}}"#));
    }
    fn poly(&mut self, q: &[(f64, f64)]) {
        let ids: Vec<String> = q.iter().map(|v| self.p(v.0, v.1)).collect();
        for i in 0..ids.len() {
            self.line(&ids[i], &ids[(i + 1) % ids.len()]);
        }
    }
    fn circle(&mut self, cx: f64, cy: f64, r: f64) {
        let c = self.p(cx, cy);
        let e = self.e();
        self.ents.push(format!(r#"{{"type":"circle","id":"{e}","c":"{c}","r":{r}}}"#));
    }
    fn ellipse(&mut self, cx: f64, cy: f64, a: f64, b: f64) {
        let (c, p) = (self.p(cx, cy), self.p(cx + a, cy));
        let e = self.e();
        self.ents.push(format!(r#"{{"type":"ellipse","id":"{e}","c":"{c}","p":"{p}","r":{b}}}"#));
    }
    /// A slot from `(x0, y)` to `(x1, y)`, `w` wide: two lines and two half circles.
    fn slot(&mut self, x0: f64, x1: f64, y: f64, w: f64) {
        let h = w * 0.5;
        let (a, b, c, d) = (self.p(x0, y - h), self.p(x1, y - h), self.p(x1, y + h), self.p(x0, y + h));
        let (k1, k2) = (self.p(x1, y), self.p(x0, y));
        self.line(&a, &b);
        let e = self.e();
        self.ents.push(format!(r#"{{"type":"arc","id":"{e}","c":"{k1}","p1":"{b}","p2":"{c}"}}"#));
        self.line(&c, &d);
        let e = self.e();
        self.ents.push(format!(r#"{{"type":"arc","id":"{e}","c":"{k2}","p1":"{d}","p2":"{a}"}}"#));
    }
    /// A rectangle `x0..x1`, `y0..y1` with its corner at `(x1, y1)` rounded with `r`.
    fn rounded_rect(&mut self, x0: f64, y0: f64, x1: f64, y1: f64, r: f64) {
        let (a, b, c, d, e_) = (self.p(x0, y0), self.p(x1, y0), self.p(x1, y1 - r), self.p(x1 - r, y1), self.p(x0, y1));
        let k = self.p(x1 - r, y1 - r);
        self.line(&a, &b);
        self.line(&b, &c);
        let e = self.e();
        self.ents.push(format!(r#"{{"type":"arc","id":"{e}","c":"{k}","p1":"{c}","p2":"{d}"}}"#));
        self.line(&d, &e_);
        self.line(&e_, &a);
    }
    fn build(&self, id: &str) -> String {
        format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, self.pts.join(","), self.ents.join(","))
    }
}

/// The 100 x 60 plate with its corner at (100, 60) rounded (r 10), a round hole (r 5 at (20, 30)) and a slot (x 50..70 at y 30,
/// 10 wide: two half circles of r 5).
fn holed_plate() -> Sk {
    let mut s = Sk::new();
    s.rounded_rect(0.0, 0.0, 100.0, 60.0, 10.0);
    s.circle(20.0, 30.0, 5.0);
    s.slot(50.0, 70.0, 30.0, 10.0);
    s
}

fn fs(list: &[&str]) -> Vec<String> {
    list.iter().map(|s| s.to_string()).collect()
}

#[test]
fn converted_plate_unfolds_with_true_circles_and_arcs() {
    let s = holed_plate().build("S1");
    let a = run(&fs(&[RULE, &s, EXTRUDE]));
    ok(&a);
    let v = valid_one_lump(&a);
    let cyl_a = cylinders(a.body());
    assert_eq!(cyl_a.len(), 4, "the hole, two slot ends, the corner: {cyl_a:?}");
    let b = run(&fs(&[RULE, &s, EXTRUDE, CONVERT, UNFOLD]));
    ok(&b);
    rel(valid_one_lump(&b), v, 1e-7, "unfolded volume");
    let cyl = cylinders(b.body());
    // the hole and the two slot ends (r 5), the rounded corner (r 10): each one cylinder bounded by circles
    let r5 = with_radius(&cyl, 5.0);
    assert_eq!(r5.len(), 3, "{cyl:?}");
    assert_eq!(with_radius(&cyl, 10.0).len(), 1, "{cyl:?}");
    assert!(cyl.iter().all(|c| c.2), "every cylinder has its two circle rims: {cyl:?}");
    // the same cylinders as the plate it came from (the hole and slot ends bounded alike)
    assert_eq!(cyl, cyl_a, "cylinders against the extruded plate");
    // as many faces as the plate it came from: no facets
    assert_eq!(b.body().num_faces(), a.body().num_faces(), "face count");
    let m = b.brep.sheet.model.as_ref().expect("a sheet");
    assert!(!m.tree.as_ref().expect("a panel tree").arcs.is_empty(), "exact arcs recorded");
}

#[test]
fn flanged_sheet_converted_unfolds_and_refolds() {
    let mut sk = Sk::new();
    sk.poly(&[(0.0, 0.0), (100.0, 0.0), (100.0, 60.0), (0.0, 60.0)]);
    sk.circle(20.0, 30.0, 5.0);
    sk.slot(50.0, 70.0, 30.0, 10.0);
    let s = sk.build("S1");
    // a flange on the edge y = 0 (edge 0 of the outline)
    let fl = r#"{"type":"edgeFlange","id":"E1","edges":[{"edge":0}],"height":20}"#;
    // the sheet unfolded directly, and converted (from its solid) then unfolded: the same flat solid
    let direct = run(&fs(&[RULE, &s, BASE, fl, UNFOLD]));
    ok(&direct);
    let vd = valid_one_lump(&direct);
    let folded = run(&fs(&[RULE, &s, BASE, fl, CONVERT]));
    ok(&folded);
    let vf = valid_one_lump(&folded);
    let un = run(&fs(&[RULE, &s, BASE, fl, CONVERT, UNFOLD]));
    ok(&un);
    let vu = valid_one_lump(&un);
    rel(vu, vd, 1e-7, "converted then unfolded against unfolded");
    // the flat differs from the folded only by the bend (the k-factor's neutral line): the 90 degree bend of inner radius 2,
    // thickness 2 and k 0.44, 100 long, is 3 pi * 100 folded and (2 + 0.44 * 2) * pi / 2 * 2 * 100 flat
    let pi = std::f64::consts::PI;
    rel(vf - vu, 3.0 * pi * 100.0 - 2.88 * pi * 100.0, 1e-7, "folded less flat");
    for (what, o) in [("direct", &direct), ("converted", &un)] {
        let cyl = cylinders(o.body());
        // flat: no bend left; the hole and the two slot ends
        assert_eq!(with_radius(&cyl, 5.0).len(), 3, "{what}: {cyl:?}");
        assert_eq!(cyl.len(), 3, "{what}: {cyl:?}");
        assert!(cyl.iter().all(|c| c.2), "{what}: {cyl:?}");
        // outline 4 walls, 2 caps, the slot's 2 flat walls, 3 cylinders
        assert_eq!(o.body().num_faces(), 11, "{what} face count");
    }
    // refold: the folded sheet again
    let re = run(&fs(&[RULE, &s, BASE, fl, CONVERT, UNFOLD, REFOLD]));
    ok(&re);
    rel(valid_one_lump(&re), vf, 1e-9, "refolded volume");
    assert_eq!(re.body().num_faces(), folded.body().num_faces(), "refolded face count");
}

#[test]
fn sheet_cut_circle_unfolds_as_a_circle() {
    let mut sk = Sk::new();
    sk.poly(&[(0.0, 0.0), (100.0, 0.0), (100.0, 60.0), (0.0, 60.0)]);
    let s = sk.build("S1");
    let fl = r#"{"type":"edgeFlange","id":"E1","edges":[{"edge":0}],"height":20}"#;
    let mut c = Sk::new();
    c.circle(80.0, 30.0, 4.0);
    let s2 = c.build("S2");
    let cut = r#"{"type":"sheetCut","id":"C1","sketch":"S2"}"#;
    let plain = run(&fs(&[RULE, &s, BASE, fl, UNFOLD]));
    ok(&plain);
    let vp = valid_one_lump(&plain);
    let un = run(&fs(&[RULE, &s, BASE, fl, &s2, cut, UNFOLD]));
    ok(&un);
    // the cut takes out exactly a circle of r 4 through the thickness 2 (its 32 chords would take 0.6 % less)
    rel(vp - valid_one_lump(&un), std::f64::consts::PI * 16.0 * 2.0, 1e-7, "material the cut takes out of the flat");
    let cyl = cylinders(un.body());
    assert_eq!(with_radius(&cyl, 4.0).len(), 1, "{cyl:?}");
    assert!(cyl.iter().all(|c| c.2), "{cyl:?}");
}

#[test]
fn ellipse_hole_and_polygon_stay_lines() {
    // an ellipse hole and a 24-sided polygon with its corners on a circle: neither is an exact circle, so neither turns into
    // one in the flat (the round hole beside them does)
    let mut sk = Sk::new();
    sk.poly(&[(0.0, 0.0), (100.0, 0.0), (100.0, 60.0), (0.0, 60.0)]);
    sk.circle(15.0, 30.0, 5.0);
    sk.ellipse(45.0, 30.0, 10.0, 5.0);
    let gon: Vec<(f64, f64)> = (0..24).map(|i| i as f64 * std::f64::consts::TAU / 24.0).map(|t| (80.0 + 6.0 * t.cos(), 30.0 + 6.0 * t.sin())).collect();
    sk.poly(&gon);
    let s = sk.build("S1");
    let a = run(&fs(&[RULE, &s, EXTRUDE]));
    ok(&a);
    let v = valid_one_lump(&a);
    let b = run(&fs(&[RULE, &s, EXTRUDE, CONVERT, UNFOLD]));
    ok(&b);
    let vb = valid_one_lump(&b);
    // the ellipse is lines (chords) in the flat as before: within the sampling of the conversion
    rel(vb, v, 1e-3, "unfolded volume");
    let cyl = cylinders(b.body());
    assert_eq!(cyl.len(), 1, "only the round hole is a cylinder: {cyl:?}");
    assert!((cyl[0].0 - 5.0).abs() < 1e-9 && cyl[0].2, "{cyl:?}");
    // the polygon keeps its 24 flat walls
    let planes = b.body().face_ids().filter(|&f| matches!(b.body().face(f).surface, Surface::Plane { .. })).count();
    assert!(planes >= 2 + 4 + 24, "{planes} planar faces");
}

/// The 24 corners of a regular polygon of circumradius `r` about `(cx, cy)`, and its area.
fn gon24(cx: f64, cy: f64, r: f64) -> (Vec<(f64, f64)>, f64) {
    let tau = std::f64::consts::TAU;
    let pts = (0..24).map(|i| i as f64 * tau / 24.0).map(|t| (cx + r * t.cos(), cy + r * t.sin())).collect();
    (pts, 0.5 * 24.0 * r * r * (tau / 24.0).sin())
}

fn planes(b: &Body) -> usize {
    b.face_ids().filter(|&f| matches!(b.face(f).surface, Surface::Plane { .. })).count()
}

#[test]
fn polygon_hole_stays_a_polygon_when_folded() {
    // A 24-sided polygon hole (r 6) beside a true circle (r 5) in the 100 x 60 x 2 plate. The folded solid is rebuilt from the
    // panel tree: the polygon (24 equally spaced points on a circle) must keep its 24 flat walls, not become a cylinder (a
    // circle would take out 1.3 mm2 more per mm of thickness); the circle stays one cylinder.
    let pi = std::f64::consts::PI;
    let (gon, gon_area) = gon24(75.0, 30.0, 6.0);
    let mut sk = Sk::new();
    sk.poly(&[(0.0, 0.0), (100.0, 0.0), (100.0, 60.0), (0.0, 60.0)]);
    sk.circle(20.0, 30.0, 5.0);
    sk.poly(&gon);
    let s = sk.build("S1");
    let check = |o: &Out, want: f64, what: &str| {
        ok(o);
        rel(valid_one_lump(o), want, 1e-9, what);
        let cyl = cylinders(o.body());
        assert!(with_radius(&cyl, 6.0).is_empty(), "{what}: the polygon became a cylinder: {cyl:?}");
        assert_eq!(with_radius(&cyl, 5.0).len(), 1, "{what}: the round hole: {cyl:?}");
        assert!(planes(o.body()) >= 2 + 4 + 24, "{what}: {} planar faces", planes(o.body()));
    };
    // a flat plate converted (its folded solid is the panel tree's)
    let flat_want = (6000.0 - 25.0 * pi - gon_area) * 2.0;
    check(&run(&fs(&[RULE, &s, EXTRUDE, CONVERT])), flat_want, "converted plate");
    // a partial flange makes the base a panel tree; the same converted from its solid
    let fl = r#"{"type":"edgeFlange","id":"E1","edges":[{"edge":0}],"height":20,"start":0,"length":100}"#;
    let bend = 100.0 * (pi / 4.0) * (16.0 - 4.0);
    let want = (100.0 * 56.0 - 25.0 * pi - gon_area) * 2.0 + bend + 16.0 * 100.0 * 2.0;
    let tree = run(&fs(&[RULE, &s, BASE, fl]));
    assert!(tree.brep.sheet.model.as_ref().unwrap().tree.is_some(), "a panel tree");
    check(&tree, want, "flanged panel tree");
    check(&run(&fs(&[RULE, &s, BASE, fl, CONVERT])), want, "flanged sheet converted");
    // a polygon cut through the flanged sheet (sheetCut) takes out the polygon
    let mut plain = Sk::new();
    plain.poly(&[(0.0, 0.0), (100.0, 0.0), (100.0, 60.0), (0.0, 60.0)]);
    plain.circle(20.0, 30.0, 5.0);
    let mut c = Sk::new();
    c.poly(&gon);
    let cut = r#"{"type":"sheetCut","id":"C1","sketch":"S2"}"#;
    check(&run(&fs(&[RULE, &plain.build("S1"), BASE, fl, &c.build("S2"), cut])), want, "polygon cut");
}

#[test]
fn polygon_hole_stays_a_polygon_in_the_dxf() {
    // The flat-pattern DXF (and the bend table's cutout shapes) of the same sheets: the 24-gon hole (r 6) is 24 LINE entities,
    // never a CIRCLE or ARC (that would cut the wrong part); the sketched circle (r 5) is one CIRCLE.
    use ck_model::features::sheet_export::{bend_table_json, flat_pattern_dxf, flat_pattern_from_json, DxfOptions};
    let (gon, _) = gon24(75.0, 30.0, 6.0);
    let mut sk = Sk::new();
    sk.poly(&[(0.0, 0.0), (100.0, 0.0), (100.0, 60.0), (0.0, 60.0)]);
    sk.circle(20.0, 30.0, 5.0);
    sk.poly(&gon);
    let s = sk.build("S1");
    let check = |o: &Out, what: &str| {
        ok(o);
        let fp = flat_pattern_from_json(o.fp.as_ref().expect("a flat pattern")).unwrap();
        let dxf = flat_pattern_dxf(&fp, &DxfOptions::default()).dxf;
        let lines: Vec<&str> = dxf.lines().collect();
        // (entity type, radius) of every CIRCLE and ARC
        let mut round = vec![];
        for (i, l) in lines.iter().enumerate() {
            if lines.get(i.wrapping_sub(1)).map(|p| p.trim()) == Some("0") && (*l == "CIRCLE" || *l == "ARC") {
                let r = (i + 1..lines.len()).step_by(2).find(|&k| lines[k].trim() == "40").map(|k| lines[k + 1].trim().parse::<f64>().unwrap()).unwrap();
                round.push((l.to_string(), r));
            }
        }
        assert_eq!(round.len(), 1, "{what}: one round entity (the r 5 hole), got {round:?}");
        assert!(round[0].0 == "CIRCLE" && (round[0].1 - 5.0).abs() < 1e-9, "{what}: {round:?}");
        let inner = flat_pattern_dxf(&fp, &DxfOptions::default()).counts.iter().find(|c| c.0 == "CUT_INNER").map_or(0, |c| c.1);
        assert_eq!(inner, 1 + 24, "{what}: CUT_INNER entities");
        let j = bend_table_json(&fp, "Body1");
        let shapes = j.get_arr("cutout_shapes").unwrap();
        assert_eq!(shapes.iter().filter(|s| s.get("circle").is_some()).count(), 1, "{what}: one circle cutout");
        let segs: Vec<&ck_json::Json> = shapes.iter().filter_map(|s| s.get_arr("segments")).flatten().collect();
        assert_eq!(segs.len(), 24, "{what}: the polygon cutout is 24 segments");
        assert!(segs.iter().all(|g| g.get("line").is_some()), "{what}: the polygon cutout is lines only");
    };
    check(&run(&fs(&[RULE, &s, BASE])), "sketched base");
    check(&run(&fs(&[RULE, &s, EXTRUDE, CONVERT])), "converted plate");
    let fl = r#"{"type":"edgeFlange","id":"E1","edges":[{"edge":0}],"height":20,"start":0,"length":100}"#;
    let tree = run(&fs(&[RULE, &s, BASE, fl]));
    assert!(tree.brep.sheet.model.as_ref().unwrap().tree.is_some(), "a panel tree");
    check(&tree, "flanged panel tree");
    check(&run(&fs(&[RULE, &s, BASE, fl, CONVERT])), "flanged sheet converted");
    let mut plain = Sk::new();
    plain.poly(&[(0.0, 0.0), (100.0, 0.0), (100.0, 60.0), (0.0, 60.0)]);
    plain.circle(20.0, 30.0, 5.0);
    let mut c = Sk::new();
    c.poly(&gon);
    let cut = r#"{"type":"sheetCut","id":"C1","sketch":"S2"}"#;
    check(&run(&fs(&[RULE, &plain.build("S1"), BASE, fl, &c.build("S2"), cut])), "polygon cut");
}
