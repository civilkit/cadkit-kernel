//! Shells whose wall consumes rounds (radius at most the wall), with walls of their own per face (`faceThickness`). The cavity
//! is built from the body with those rounds deleted (healed), which is right only when a consumed round has the same wall as
//! every face it runs tangent into and every consumed round it touches. Where the walls differ, the thinner neighbour's cavity
//! runs inside the round's circle: the healed construction left a wall thinner than any asked behind the round (a crown's lid at
//! 1.5 with its top rounds of 3 at the default 4 left 1.20 mm). Those shells are refused by name; the same wall listed per face
//! is the uniform shell; a per-face wall away from the consumed rounds builds. The independent wall check is tested on the
//! healed construction directly.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::{Body, FaceId};
use ck_topo::mass::mass_props;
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

/// (body, errors) of the part made of `features`.
fn regen_doc(features: &str) -> (Option<Body>, Vec<String>) {
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#)).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    (ex.0.body.clone(), res.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect())
}

/// The block 60 x 40 x 25 with its vertical edges rounded to `rho` in the sketch (faces F2.S.e1..e8, lines odd and arcs even)
/// and, `r2` > 0, its eight top edges filleted to `r2` (F3: straight rounds and corner tori).
fn crown(rho: f64, r2: f64) -> String {
    let (a, b, c) = (60.0, 40.0, 25.0);
    let p = |id: &str, x: f64, y: f64| format!(r#"{{"id":"{id}","x":{x},"y":{y}}}"#);
    let pts = [
        p("a", rho, 0.0),
        p("b", a - rho, 0.0),
        p("cb", a - rho, rho),
        p("c", a, rho),
        p("d", a, b - rho),
        p("cd", a - rho, b - rho),
        p("e", a - rho, b),
        p("f", rho, b),
        p("cf", rho, b - rho),
        p("g", 0.0, b - rho),
        p("h", 0.0, rho),
        p("ch", rho, rho),
    ]
    .join(",");
    let sketch = format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{pts}],"entities":[{{"type":"line","id":"e1","p1":"a","p2":"b"}},{{"type":"arc","id":"e2","c":"cb","p1":"b","p2":"c"}},{{"type":"line","id":"e3","p1":"c","p2":"d"}},{{"type":"arc","id":"e4","c":"cd","p1":"d","p2":"e"}},{{"type":"line","id":"e5","p1":"e","p2":"f"}},{{"type":"arc","id":"e6","c":"cf","p1":"f","p2":"g"}},{{"type":"line","id":"e7","p1":"g","p2":"h"}},{{"type":"arc","id":"e8","c":"ch","p1":"h","p2":"a"}}],"constraints":[]}}"#
    );
    let k = rho * (1.0 - std::f64::consts::FRAC_1_SQRT_2);
    let at = [(0.5 * a, 0.0), (a - k, k), (a, 0.5 * b), (a - k, b - k), (0.5 * a, b), (k, b - k), (0.0, 0.5 * b), (k, k)];
    let edges = at.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"faces":["F2.C1","F2.S.e{}"],"at":[{x},{y},{c}]}}"#, i + 1)).collect::<Vec<_>>().join(",");
    let fillet = if r2 > 0.0 { format!(r#",{{"type":"fillet","id":"F3","radius":{r2},"edges":[{edges}]}}"#) } else { String::new() };
    format!(r#"{sketch},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{c}}}{fillet}"#)
}

/// The block 60 x 40 x 25 with all twelve edges rounded to `r` (F3: straight rounds and ball corners).
fn rounded_box(r: f64) -> String {
    let (a, b, c) = (60.0, 40.0, 25.0);
    let p = |id: &str, x: f64, y: f64| format!(r#"{{"id":"{id}","x":{x},"y":{y}}}"#);
    let pts = [p("a", 0.0, 0.0), p("b", a, 0.0), p("c", a, b), p("d", 0.0, b)].join(",");
    let sketch = format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{pts}],"entities":[{{"type":"line","id":"e1","p1":"a","p2":"b"}},{{"type":"line","id":"e2","p1":"b","p2":"c"}},{{"type":"line","id":"e3","p1":"c","p2":"d"}},{{"type":"line","id":"e4","p1":"d","p2":"a"}}],"constraints":[]}}"#
    );
    let mids = [(0.5 * a, 0.0), (a, 0.5 * b), (0.5 * a, b), (0.0, 0.5 * b)];
    let corners = [(a, 0.0), (a, b), (0.0, b), (0.0, 0.0)];
    let mut edges = vec![];
    for k in 0..4 {
        let (x, y) = mids[k];
        edges.push(format!(r#"{{"faces":["F2.C1","F2.S.e{}"],"at":[{x},{y},{c}]}}"#, k + 1));
        edges.push(format!(r#"{{"faces":["F2.C0","F2.S.e{}"],"at":[{x},{y},0]}}"#, k + 1));
        let (x, y) = corners[k];
        edges.push(format!(r#"{{"faces":["F2.S.e{}","F2.S.e{}"],"at":[{x},{y},{}]}}"#, k + 1, (k + 1) % 4 + 1, 0.5 * c));
    }
    format!(r#"{sketch},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{c}}},{{"type":"fillet","id":"F3","radius":{r},"edges":[{}]}}"#, edges.join(","))
}

fn shell(faces: &[&str], t: f64, rows: &[(&str, f64)]) -> String {
    let f = faces.iter().map(|s| format!("\"{s}\"")).collect::<Vec<_>>().join(",");
    let rows = rows.iter().map(|(n, v)| format!(r#"{{"face":"{n}","thickness":{v}}}"#)).collect::<Vec<_>>().join(",");
    format!(r#"{{"type":"shell","id":"FS","faces":[{f}],"thickness":{t},"faceThickness":[{rows}]}}"#)
}

/// The crown's volume (vertical rounds `rho`, top rounds `r2`).
fn crown_outer(rho: f64, r2: f64) -> f64 {
    let (a, b, c) = (60.0, 40.0, 25.0);
    let area = r2 * r2 * (1.0 - PI / 4.0);
    let xb = r2 * (10.0 - 3.0 * PI) / (3.0 * (4.0 - PI));
    c * (a * b - (4.0 - PI) * rho * rho) - area * (2.0 * (a - 2.0 * rho) + 2.0 * (b - 2.0 * rho)) - area * 2.0 * PI * (rho - xb)
}

/// Walls per face that differ across a consumed round: refused by name (shellFaceUnsupported, naming the round), never built.
/// ci/main refused the crown and rounded-box cases for another reason and built the plate (straight rounds only) wrong; the
/// first take of this branch built them all, with walls down to 0.88 mm where at least 1.5 was asked.
#[test]
fn walls_that_differ_across_a_consumed_round_are_refused() {
    let sides = [("F2.S.e1", 1.5), ("F2.S.e3", 1.5), ("F2.S.e5", 1.5), ("F2.S.e7", 1.5)];
    let crown_b = [("F2.C1", 1.5), ("F2.S.e1", 1.5), ("F2.S.e2", 1.5), ("F2.S.e3", 1.5), ("F2.S.e4", 1.5), ("F2.S.e5", 1.5), ("F2.S.e6", 1.5), ("F2.S.e7", 1.5), ("F2.S.e8", 1.5)];
    let planes = |v: f64| [("F2.C0", v), ("F2.C1", v), ("F2.S.e1", v), ("F2.S.e2", v), ("F2.S.e3", v), ("F2.S.e4", v)];
    let cases: Vec<(&str, String)> = vec![
        ("crown 8/3, lid 1.5, default 4, open bottom", format!("{},{}", crown(8.0, 3.0), shell(&["F2.C0"], 4.0, &[("F2.C1", 1.5)]))),
        ("crown 8/3, lid, sides and arcs 1.5, default 4, open bottom", format!("{},{}", crown(8.0, 3.0), shell(&["F2.C0"], 4.0, &crown_b))),
        ("rounded box 3, planes 2, default 4, closed", format!("{},{}", rounded_box(3.0), shell(&[], 4.0, &planes(2.0)))),
        ("rounded box 3, planes 3, default 4, closed", format!("{},{}", rounded_box(3.0), shell(&[], 4.0, &planes(3.0)))),
        ("plate with vertical rounds 3, sides 1.5, default 4, open top", format!("{},{}", crown(3.0, 0.0), shell(&["F2.C1"], 4.0, &sides))),
    ];
    let mut bad = vec![];
    for (name, feats) in &cases {
        let (body, errs) = regen_doc(feats);
        eprintln!("DIAG {name}: {errs:?} volume {:?}", body.as_ref().map(|b| mass_props(b).volume));
        if !(errs.len() == 1 && errs[0].starts_with("FS:") && errs[0].contains("shellFaceUnsupported") && errs[0].contains("consumes the round")) {
            bad.push(format!("{name}: {errs:?}"));
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

/// Every face listed at the default wall changes nothing: the uniform shell, exactly.
#[test]
fn the_default_wall_listed_per_face_is_the_uniform_shell() {
    let rows = [("F2.C1", 4.0), ("F2.S.e1", 4.0), ("F2.S.e2", 4.0), ("F2.S.e3", 4.0), ("F2.S.e4", 4.0), ("F2.S.e5", 4.0), ("F2.S.e6", 4.0), ("F2.S.e7", 4.0), ("F2.S.e8", 4.0)];
    let (body, errs) = regen_doc(&format!("{},{}", crown(8.0, 3.0), shell(&["F2.C0"], 4.0, &rows)));
    assert!(errs.is_empty(), "{errs:?}");
    let b = body.unwrap();
    let (t, k) = (4.0, 8.0 - 4.0);
    let want = crown_outer(8.0, 3.0) - (25.0 - t) * ((60.0 - 2.0 * t) * (40.0 - 2.0 * t) - (4.0 - PI) * k * k);
    let v = mass_props(&b).volume;
    assert!((v - want).abs() <= 1e-9 * want, "volume {v} want {want}");
    assert!(ck_check::validate(&b, 1e-6).is_empty());
}

/// A wall of its own on a face no consumed round touches (the floor of a closed crown at 2, the rest at 4): built, exactly.
#[test]
fn a_wall_of_its_own_away_from_the_consumed_rounds_builds() {
    let (body, errs) = regen_doc(&format!("{},{}", crown(8.0, 3.0), shell(&[], 4.0, &[("F2.C0", 2.0)])));
    assert!(errs.is_empty(), "{errs:?}");
    let b = body.unwrap();
    let (t, k) = (4.0, 8.0 - 4.0);
    let want = crown_outer(8.0, 3.0) - (25.0 - t - 2.0) * ((60.0 - 2.0 * t) * (40.0 - 2.0 * t) - (4.0 - PI) * k * k);
    let v = mass_props(&b).volume;
    assert!((v - want).abs() <= 1e-9 * want, "volume {v} want {want}");
    assert!(ck_check::validate(&b, 1e-6).is_empty());
}

/// The independent wall check on the healed construction itself (what the first take of this branch returned for the crown
/// with its lid at 1.5): the cavity's top edges lie inside the top rounds, 1.20 mm from the outside, and the check says so;
/// with one wall of 4 for every face the same construction passes it.
#[test]
fn the_wall_check_finds_the_thin_wall_behind_a_consumed_round() {
    let (body, errs) = regen_doc(&crown(8.0, 3.0));
    assert!(errs.is_empty(), "{errs:?}");
    let target = body.unwrap();
    let rounds: Vec<FaceId> = target.face_ids().filter(|&f| target.face_id_str(f).starts_with("F3.")).collect();
    assert_eq!(rounds.len(), 8);
    let sharp = ck_model::features::delete_face_heal::heal_faces(&target, &rounds).expect("heal");
    let open_t = target.find_face("F2.C0").unwrap();
    let open_s = sharp.find_face("F2.C0").unwrap();
    for (lid, holds) in [(1.5, false), (4.0, true)] {
        let wall_s = |g: FaceId| if sharp.face_id_str(g) == "F2.C1" { lid } else { 4.0 };
        let out = ck_ops::shell::shell_with_cavity_of(&target, &sharp, &[open_s], &wall_s, 1e-6).expect("the healed construction builds");
        let wall_t = |g: FaceId| if target.face_id_str(g) == "F2.C1" { lid } else { 4.0 };
        let r = ck_ops::shell::cavity_walls_hold(&target, &out, &[open_t], &wall_t, 1e-6);
        eprintln!("DIAG lid {lid}: {r:?}");
        assert_eq!(r.is_ok(), holds, "lid {lid}: {r:?}");
    }
}

/// The rounded box (all edges 3) shelled closed with a wall of 5, built 1e5 away (the corpus pose): the consumed rounds and
/// ball corners take the healed cavity, the box 5..55 x 5..35 x 5..20, exactly. The wall check classified a point of the
/// outside as one of the cavity's walls there (curved faces' closest points lose the tolerance to rounding so far out) and
/// refused it, until it moved both bodies to the box's centre first.
#[test]
fn rounded_box_far_from_the_origin_shells_closed_exactly() {
    let (ox, oy, oz) = (100000.0, -200000.0, 50000.0);
    let (a, b, c) = (60.0, 40.0, 25.0);
    let p = |id: &str, x: f64, y: f64| format!(r#"{{"id":"{id}","x":{x},"y":{y}}}"#);
    let pts = [p("a", 0.0, 0.0), p("b", a, 0.0), p("c", a, b), p("d", 0.0, b)].join(",");
    let plane = format!(r#"{{"type":"plane","id":"P","mode":"frame","origin":[{ox},{oy},{oz}],"xDir":[1,0,0],"yDir":[0,1,0]}}"#);
    let sketch = format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"feature","id":"P"}},"points":[{pts}],"entities":[{{"type":"line","id":"e1","p1":"a","p2":"b"}},{{"type":"line","id":"e2","p1":"b","p2":"c"}},{{"type":"line","id":"e3","p1":"c","p2":"d"}},{{"type":"line","id":"e4","p1":"d","p2":"a"}}],"constraints":[]}}"#
    );
    let mids = [(0.5 * a, 0.0), (a, 0.5 * b), (0.5 * a, b), (0.0, 0.5 * b)];
    let corners = [(a, 0.0), (a, b), (0.0, b), (0.0, 0.0)];
    let mut edges = vec![];
    for k in 0..4 {
        let (x, y) = mids[k];
        edges.push(format!(r#"{{"faces":["F2.C1","F2.S.e{}"],"at":[{},{},{}]}}"#, k + 1, ox + x, oy + y, oz + c));
        edges.push(format!(r#"{{"faces":["F2.C0","F2.S.e{}"],"at":[{},{},{}]}}"#, k + 1, ox + x, oy + y, oz));
        let (x, y) = corners[k];
        edges.push(format!(r#"{{"faces":["F2.S.e{}","F2.S.e{}"],"at":[{},{},{}]}}"#, k + 1, (k + 1) % 4 + 1, ox + x, oy + y, oz + 0.5 * c));
    }
    let feats = format!(
        r#"{plane},{sketch},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{c}}},{{"type":"fillet","id":"F3","radius":3,"edges":[{}]}},{}"#,
        edges.join(","),
        shell(&[], 5.0, &[])
    );
    let (body, errs) = regen_doc(&feats);
    assert!(errs.is_empty(), "{errs:?}");
    let shelled = body.unwrap();
    let r = 3.0;
    let (ia, ib, ic) = (a - 2.0 * r, b - 2.0 * r, c - 2.0 * r);
    let outer = ia * ib * ic + 2.0 * r * (ia * ib + ib * ic + ia * ic) + PI * r * r * (ia + ib + ic) + 4.0 / 3.0 * PI * r * r * r;
    let want = outer - 50.0 * 30.0 * 15.0;
    let v = mass_props(&shelled).volume;
    assert!((v - want).abs() <= 1e-7 * want, "volume {v} want {want}");
}

/// The crown 8/3 with a through hole of radius 5 whose tube (radius 8) passes 0.5 clear of the side wall's offset, shelled 3
/// with the bottom open: the consumed rounds' cavity less the tube, exactly. The wall check's 12 x 12 samples once took a
/// point inside the hole's chord sag (4.994 from its axis) for a point of the top face and refused it.
#[test]
fn crown_with_a_hole_clear_of_the_wall_builds_exactly() {
    let hole = r#"{"type":"sketch","id":"H1","plane":{"kind":"std","id":"front"},"points":[{"id":"hc","x":11.5,"y":20}],"entities":[{"type":"circle","id":"hcirc","c":"hc","r":5}],"constraints":[]},{"type":"extrude","id":"H2","op":"cut","sketch":"H1","end":"blind","depth":25,"flip":true}"#;
    let (body, errs) = regen_doc(&format!("{},{hole},{}", crown(8.0, 3.0), shell(&["F2.C0"], 3.0, &[])));
    assert!(errs.is_empty(), "{errs:?}");
    let t = 3.0;
    let inner = (60.0 - 2.0 * t) * (40.0 - 2.0 * t) - (4.0 - PI) * (8.0 - t) * (8.0 - t) - PI * 64.0;
    let want = crown_outer(8.0, 3.0) - PI * 25.0 * 25.0 - (25.0 - t) * inner;
    let v = mass_props(&body.unwrap()).volume;
    assert!((v - want).abs() <= 1e-9 * want, "volume {v} want {want}");
}

/// An L-shaped plate (corners rounded 8 in the sketch, the concave one 6), its top edges filleted 3, shelled 5 with the bottom
/// open: built, exactly (the wall check once took a point just off the cavity's top face, past its curved edge, for one of its
/// walls and refused it).
#[test]
fn l_shaped_crown_shells_exactly() {
    use ck_geom::Vec2;
    let v = [Vec2::new(0.0, 0.0), Vec2::new(60.0, 0.0), Vec2::new(60.0, 20.0), Vec2::new(30.0, 20.0), Vec2::new(30.0, 40.0), Vec2::new(0.0, 40.0)];
    let rad = [8.0, 8.0, 8.0, 6.0, 8.0, 8.0];
    let (n, c, r2, t) = (v.len(), 25.0, 3.0, 5.0);
    let (mut pts, mut ents, mut edges) = (vec![], vec![], vec![]);
    let (mut tin, mut tout, mut cen, mut convex) = (vec![], vec![], vec![], vec![]);
    for i in 0..n {
        let (p, q, r) = (v[(i + n - 1) % n], v[i], v[(i + 1) % n]);
        let (din, dout) = ((q - p).normalize(), (r - q).normalize());
        let cvx = din.cross(dout) > 0.0;
        let ti = q - din * rad[i];
        let ln = Vec2::new(-din.y, din.x);
        tin.push(ti);
        tout.push(q + dout * rad[i]);
        cen.push(if cvx { ti + ln * rad[i] } else { ti - ln * rad[i] });
        convex.push(cvx);
    }
    for i in 0..n {
        pts.push(format!(r#"{{"id":"ti{i}","x":{},"y":{}}},{{"id":"to{i}","x":{},"y":{}}},{{"id":"c{i}","x":{},"y":{}}}"#, tin[i].x, tin[i].y, tout[i].x, tout[i].y, cen[i].x, cen[i].y));
    }
    for i in 0..n {
        let prev = (i + n - 1) % n;
        ents.push(format!(r#"{{"type":"line","id":"l{i}","p1":"to{prev}","p2":"ti{i}"}}"#));
        let (a, b) = if convex[i] { ("ti", "to") } else { ("to", "ti") };
        ents.push(format!(r#"{{"type":"arc","id":"a{i}","c":"c{i}","p1":"{a}{i}","p2":"{b}{i}"}}"#));
        let m = (tout[prev] + tin[i]) * 0.5;
        edges.push(format!(r#"{{"faces":["F2.C1","F2.S.l{i}"],"at":[{},{},{c}]}}"#, m.x, m.y));
        let am = cen[i] + (v[i] - cen[i]).normalize() * rad[i];
        edges.push(format!(r#"{{"faces":["F2.C1","F2.S.a{i}"],"at":[{},{},{c}]}}"#, am.x, am.y));
    }
    let feats = format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{}],"constraints":[]}},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{c}}},{{"type":"fillet","id":"F3","radius":{r2},"edges":[{}]}},{}"#,
        pts.join(","),
        ents.join(","),
        edges.join(","),
        shell(&["F2.C0"], t, &[])
    );
    let (body, errs) = regen_doc(&feats);
    assert!(errs.is_empty(), "{errs:?}");
    // the L's area, perimeter and the top rounds' removal (straight lengths, convex and concave corner tori by Pappus)
    let k = 1.0 - PI / 4.0;
    let a = 1800.0 - 5.0 * 64.0 * k + 36.0 * k;
    let p = 200.0 + 46.0 * (PI / 2.0 - 2.0);
    let xb = r2 * (10.0 - 3.0 * PI) / (3.0 * (4.0 - PI));
    let removal = r2 * r2 * k * ((200.0 - 92.0) + 5.0 * (PI / 2.0) * (8.0 - xb) + (PI / 2.0) * (6.0 + xb));
    let want = c * a - removal - (c - t) * (a - p * t + PI * t * t);
    let vol = mass_props(&body.unwrap()).volume;
    assert!((vol - want).abs() <= 1e-9 * want, "volume {vol} want {want}");
}

/// The wall check alone on a wrong hollowed body: a block with a dent (a ball of radius 1 pressed 2 into its floor from below,
/// between where 6 x 6 samples fall) and a "result" whose floor ignores it (flat, 3 up), so the wall over the dent is 1: the
/// check must refuse; with no dent it passes.
#[test]
fn the_wall_check_finds_a_small_dent_under_the_floor() {
    use ck_geom::{Frame, Vec2, Vec3};
    use ck_ops::boolean::{boolean, Op};
    use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
    let fr = Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
    let block = |w: f64, d: f64, z0: f64, z1: f64, x0: f64, y0: f64| {
        let p = [Vec2::new(x0, y0), Vec2::new(x0 + w, y0), Vec2::new(x0 + w, y0 + d), Vec2::new(x0, y0 + d)];
        let segs: Vec<ProfileSeg> = (0..4).map(|i| ProfileSeg::line(&format!("r{}", i + 1), p[i], p[(i + 1) % 4])).collect();
        extrude("A", &Profile::new(fr, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]), ExtrudeOpts { s0: z0, s1: z1, dir: None, draft: 0.0 }).unwrap()
    };
    for dent in [true, false] {
        let mut b = block(60.0, 40.0, 0.0, 25.0, 0.0, 0.0);
        if dent {
            let (ball, errs) = regen_doc(r#"{"type":"sphere","id":"S","op":"add","center":[11,9,1],"radius":1}"#);
            assert!(errs.is_empty(), "{errs:?}");
            b = boolean(&b, &ball.unwrap(), Op::Cut, 1e-6).unwrap().body;
        }
        let out = boolean(&b, &block(54.0, 34.0, 3.0, 30.0, 3.0, 3.0), Op::Cut, 1e-6).unwrap().body;
        let top = b
            .face_ids()
            .find(|&f| matches!(&b.face(f).surface, ck_geom::surface::Surface::Plane { frame } if (if b.face(f).sense { frame.z } else { -frame.z }).dot(Vec3::Z) > 1.0 - 1e-9 && frame.o.z > 24.0))
            .unwrap();
        let r = ck_ops::shell::cavity_walls_hold(&b, &out, &[top], &|_| 3.0, 1e-6);
        eprintln!("DIAG dent {dent}: {r:?}");
        assert_eq!(r.is_err(), dent, "dent {dent}: {r:?}");
    }
}
