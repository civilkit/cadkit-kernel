//! `offsetBody`: the grown / shrunk solid (Minkowski sum with a ball) against closed forms.

use ck_core::linalg::Vec3;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, RegenResult, Tracer};
use ck_model::Part;
use std::f64::consts::PI;

#[derive(Default)]
struct Noop;
impl Tracer for Noop {
    fn begin(&mut self, _label: &str) -> usize {
        0
    }
    fn relabel(&mut self, _id: usize, _label: &str) {}
    fn end(&mut self, _id: usize) {}
}
struct Exec {
    brep: Brep,
    labels: Noop,
}
impl FeatureExec for Exec {
    fn tracer(&mut self) -> Option<&mut dyn Tracer> {
        Some(&mut self.labels)
    }
    fn face_count(&self) -> Option<usize> {
        self.brep.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.brep.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.brep.exec(s, f)
    }
}

struct Run {
    result: RegenResult,
    body: Option<ck_topo::body::Body>,
}

impl Run {
    fn errors(&self) -> Vec<String> {
        self.result.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.describe())).collect()
    }
    fn volume(&self) -> f64 {
        ck_topo::mass::mass_props(self.body.as_ref().unwrap()).volume
    }
    fn area(&self) -> f64 {
        ck_topo::mass::mass_props(self.body.as_ref().unwrap()).area
    }
    fn valid(&self) -> bool {
        ck_check::validate(self.body.as_ref().unwrap(), 1e-6).is_empty()
    }
}

fn run(features: &str) -> Run {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let result = regen::regen(&part, &RegenOpts::default(), &mut ex);
    Run { result, body: ex.brep.body.clone() }
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-6 * b.abs().max(1.0)
}

/// 10 x 8 x 6 box from the origin.
const BOX: &str = r#"{"type":"box","id":"F1","origin":[0,0,0],"size":[10,8,6]}"#;

fn offset(base: &str, d: f64, corners: &str) -> Run {
    run(&format!(r#"{base},{{"type":"offsetBody","id":"F9","distance":{d},"corners":"{corners}"}}"#))
}

#[test]
fn box_grown_has_steiner_volume_and_area() {
    let r = offset(BOX, 1.0, "round");
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    let (a, b, c, d) = (10.0, 8.0, 6.0, 1.0);
    let v = a * b * c + 2.0 * (a * b + b * c + c * a) * d + PI * (a + b + c) * d * d + 4.0 * PI * d * d * d / 3.0;
    let s = 2.0 * (a * b + b * c + c * a) + 2.0 * PI * (a + b + c) * d + 4.0 * PI * d * d;
    assert!(r.valid());
    assert!(near(r.volume(), v), "volume {} vs {v}", r.volume());
    assert!(near(r.area(), s), "area {} vs {s}", r.area());
}

#[test]
fn box_grown_sharp_is_the_bigger_box() {
    let r = offset(BOX, 1.0, "sharp");
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    assert!(near(r.volume(), 12.0 * 10.0 * 8.0));
}

fn prism(pts: &[(f64, f64)], depth: f64) -> String {
    let n = pts.len();
    let points: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    let ents: Vec<String> = (0..n).map(|i| format!(r#"{{"type":"line","id":"e{}","p1":"p{i}","p2":"p{}"}}"#, i + 1, (i + 1) % n)).collect();
    format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{}],"constraints":[]}},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{depth}}}"#,
        points.join(","),
        ents.join(",")
    )
}

/// Volume of the prism of `pts` (CCW outline) of thickness `t` grown by `d` (Minkowski sum with a ball): the section is the
/// outline grown, A + Pd + kd^2, and the caps above and below integrate the section grown by sqrt(d^2 - u^2).
fn prism_grown_volume(pts: &[(f64, f64)], t: f64, d: f64) -> f64 {
    let n = pts.len();
    let (mut a, mut p, mut k) = (0.0, 0.0, 0.0);
    for i in 0..n {
        let (p0, p1, p2) = (pts[(i + n - 1) % n], pts[i], pts[(i + 1) % n]);
        a += 0.5 * (p1.0 * p2.1 - p2.0 * p1.1);
        p += ((p2.0 - p1.0).powi(2) + (p2.1 - p1.1).powi(2)).sqrt();
        let (u, v) = ((p1.0 - p0.0, p1.1 - p0.1), (p2.0 - p1.0, p2.1 - p1.1));
        let turn = (u.0 * v.1 - u.1 * v.0).atan2(u.0 * v.0 + u.1 * v.1);
        k += if turn > 0.0 { turn / 2.0 } else { (turn / 2.0).tan() };
    }
    t * (a + p * d + k * d * d) + 2.0 * (a * d + p * PI * d * d / 4.0 + 2.0 / 3.0 * k * d * d * d)
}

fn check_prism(name: &str, pts: &[(f64, f64)], t: f64, d: f64) {
    let r = offset(&prism(pts, t), d, "round");
    assert!(r.errors().is_empty(), "{name}: {:?}", r.errors());
    assert!(r.valid(), "{name} valid");
    let want = prism_grown_volume(pts, t, d);
    assert!(near(r.volume(), want), "{name}: volume {} vs {want}", r.volume());
}

const L: [(f64, f64); 6] = [(0., 0.), (20., 0.), (20., 5.), (5., 5.), (5., 15.), (0., 15.)];

#[test]
fn l_block_grown() {
    check_prism("L", &L, 8.0, 1.0);
}

#[test]
fn plus_and_star_grown() {
    let plus = [(3., 0.), (6., 0.), (6., 3.), (9., 3.), (9., 6.), (6., 6.), (6., 9.), (3., 9.), (3., 6.), (0., 6.), (0., 3.), (3., 3.)];
    check_prism("plus", &plus, 2.0, 1.0);
    let star: Vec<(f64, f64)> = (0..10)
        .map(|i| {
            let (r, a) = (if i % 2 == 0 { 10.0 } else { 5.0 }, (90.0 + 36.0 * i as f64).to_radians());
            (r * a.cos(), r * a.sin())
        })
        .collect();
    check_prism("star", &star, 2.0, 0.5);
}

#[test]
fn slot_wide_enough_is_exact() {
    for w in [4.0, 5.0] {
        let pts = [(0., 0.), (6. + w, 0.), (6. + w, 9.), (3. + w, 9.), (3. + w, 3.), (3., 3.), (3., 9.), (0., 9.)];
        check_prism("slot", &pts, 2.0, 1.0);
    }
}

#[test]
fn slot_narrower_than_two_radii_is_exact_or_refused() {
    let pts = [(0., 0.), (9., 0.), (9., 9.), (6., 9.), (6., 3.), (3., 3.), (3., 9.), (0., 9.)];
    let r = offset(&prism(&pts, 2.0), 1.0, "round");
    if r.errors().is_empty() {
        assert!(near(r.volume(), prism_grown_volume(&pts, 2.0, 1.0)), "returned a wrong solid: {}", r.volume());
    } else {
        assert!(r.errors()[0].contains("offsetBodyInexact") || r.errors()[0].contains("offsetBodyRoundFailed"), "{:?}", r.errors());
    }
}

#[test]
fn l_block_shrunk_rounds_the_inside_corner() {
    // section: the outline eroded by 1, the reflex corner rounded; area A - P d + k d^2 with k counted per corner
    let r = offset(&prism(&L, 8.0), -1.0, "round");
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    assert!(r.valid());
    // eroded outline (1,1)-(19,1)-(19,4)-(4,4)-(4,14)-(1,14) has area 84; the round about the reflex corner (5,5) leaves
    // the square [4,5]^2 minus the quarter disc in the set; the plate is 8 - 2 thick
    let want_area = 84.0 + (1.0 - PI / 4.0);
    assert!(near(r.volume(), 6.0 * want_area), "{} vs {}", r.volume(), 6.0 * want_area);
}

#[test]
fn cylinder_grown_has_steiner_volume() {
    let r = offset(
        r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"c1","c":"c","r":5}],"constraints":[]},{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#,
        1.0,
        "round",
    );
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    assert!(r.valid());
    let (rr, h, d) = (5.0, 10.0, 1.0);
    let v = PI * rr * rr * h + (2.0 * PI * rr * rr + 2.0 * PI * rr * h) * d + (PI * h + PI * PI * rr) * d * d + 4.0 * PI * d * d * d / 3.0;
    assert!(near(r.volume(), v), "{} vs {v}", r.volume());
}

#[test]
fn no_solid_is_refused() {
    assert!(regen::KNOWN_TYPES.contains(&"offsetBody"));
    let want = regen::EMPTY_FEATURE_ERRORS.iter().find(|(t, _)| *t == "offsetBody").expect("listed").1;
    assert_eq!(want, "nothingToCut");
    let r = run(r#"{"type":"offsetBody","id":"F9","distance":1}"#);
    assert!(r.errors().first().is_some_and(|e| e.starts_with("F9:nothingToCut")), "{:?}", r.errors());
}

/// The `invalidValue` refusal of `F9` and its `field` parameter.
fn invalid_field(r: &Run) -> Option<String> {
    let e = r.result.errors.iter().find(|e| e.feature == "F9" && e.error.code == "invalidValue")?;
    let p = |k: &str| e.error.params.iter().find(|(n, _)| n == k).and_then(|(_, v)| v.as_str().map(str::to_string));
    assert!(p("detail").is_some() && p("hint").is_some(), "{:?}", e.error.params);
    p("field")
}

#[test]
fn missing_misspelt_or_zero_distance_is_refused_not_a_no_op() {
    for (feat, field) in [
        (r#"{"type":"offsetBody","id":"F9"}"#, "distance"),
        (r#"{"type":"offsetBody","id":"F9","distanse":1}"#, "distance"),
        (r#"{"type":"offsetBody","id":"F9","distance":0}"#, "distance"),
        (r#"{"type":"offsetBody","id":"F9","distance":"1-1"}"#, "distance"),
        (r#"{"type":"offsetBody","id":"F9","distance":1,"corners":"rounded"}"#, "corners"),
    ] {
        let r = run(&format!("{BOX},{feat}"));
        assert_eq!(invalid_field(&r).as_deref(), Some(field), "{feat}: {:?}", r.errors());
    }
    // the misspelling is also named as an unknown field of the type
    let r = run(&format!(r#"{BOX},{{"type":"offsetBody","id":"F9","distanse":1}}"#));
    assert!(r.result.warnings.iter().any(|w| w.feature == "F9" && w.error.code == "unknownField"), "{:?}", r.result.warnings.iter().map(|w| w.error.describe()).collect::<Vec<_>>());
}

#[test]
fn box_shrunk_is_the_smaller_box_sharp_or_round() {
    // a box has no concave edge, so the shrunk set is the box moved in by 1 on every side either way
    for corners in ["sharp", "round"] {
        let r = offset(BOX, -1.0, corners);
        assert!(r.errors().is_empty(), "{corners}: {:?}", r.errors());
        assert!(r.valid());
        assert!(near(r.volume(), 8.0 * 6.0 * 4.0), "{corners}: {}", r.volume());
    }
}

#[test]
fn far_from_the_origin_a_small_offset_is_not_refused_for_f32_rounding() {
    // at 1000 mm the f32 mesh positions are spaced about 6e-5 apart, more than 2e-3 * d for d = 0.02
    let b = r#"{"type":"box","id":"F1","origin":[1000,1000,1000],"size":[10,8,6]}"#;
    let r = offset(b, 0.02, "round");
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    let (a, bb, c, d) = (10.0, 8.0, 6.0, 0.02);
    let v = a * bb * c + 2.0 * (a * bb + bb * c + c * a) * d + PI * (a + bb + c) * d * d + 4.0 * PI * d * d * d / 3.0;
    assert!(near(r.volume(), v), "volume {} vs {v}", r.volume());
}

#[test]
fn the_check_refuses_a_body_that_is_not_the_offset() {
    let src = run(BOX).body.unwrap();
    // the sharp offset is not the rounded one: its corners are up to (sqrt 3 - 1) d too far from the source
    let sharp = offset(BOX, 1.0, "sharp").body.unwrap();
    let e = ck_model::features::offset_body::verify_all(&src, &sharp, 1.0, "F9").expect_err("sharp box passed as the round offset");
    assert_eq!(e.code, "offsetBodyInexact");
    // the right round offset checked against a distance 5 % off: every face is 0.05 from where it must be
    let round = offset(BOX, 1.0, "round").body.unwrap();
    ck_model::features::offset_body::verify_all(&src, &round, 1.0, "F9").expect("the exact offset passes");
    let e = ck_model::features::offset_body::verify_all(&src, &round, 1.05, "F9").expect_err("an offset by 1 passed as one by 1.05");
    assert_eq!(e.code, "offsetBodyInexact");
}

/// Each round face `F9.B<k>` of `b` with the names of the two faces (not made by F9) it lies between, sorted.
fn round_pairs(b: &ck_topo::body::Body) -> Vec<(String, (String, String))> {
    let mut out = vec![];
    for f in b.face_ids() {
        let name = b.face_id_str(f);
        if !name.starts_with("F9.B") {
            continue;
        }
        let mut nb: Vec<String> = b
            .edge_ids()
            .filter(|&e| b.edge_faces(e).contains(&f))
            .flat_map(|e| b.edge_faces(e))
            .map(|g| b.face_id_str(g))
            .filter(|n| !n.starts_with("F9."))
            .collect();
        nb.sort();
        nb.dedup();
        assert_eq!(nb.len(), 2, "{name} lies between {nb:?}");
        out.push((name, (nb[0].clone(), nb[1].clone())));
    }
    out.sort_by_key(|(n, _)| n[4..].parse::<usize>().unwrap());
    out
}

#[test]
fn round_face_names_follow_the_face_names_not_the_edge_order() {
    let r = offset(&prism(&L, 8.0), 1.0, "round");
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    let pairs = round_pairs(r.body.as_ref().unwrap());
    assert!(!pairs.is_empty());
    // B<k> in the order of the face-name pairs
    let mut sorted = pairs.iter().map(|(_, p)| p.clone()).collect::<Vec<_>>();
    sorted.sort();
    assert_eq!(pairs.iter().map(|(_, p)| p.clone()).collect::<Vec<_>>(), sorted);
    // an upstream edit that changes the order the body stores its edges in (the sketch's lines listed in reverse, same ids)
    // keeps every name on the same pair of faces
    let rev: String = {
        let s = prism(&L, 8.0);
        let (head, rest) = s.split_once(r#""entities":["#).unwrap();
        let (ents, tail) = rest.split_once("],\"constraints\"").unwrap();
        let mut list: Vec<String> = ents.split("},{").map(|e| e.trim_start_matches('{').trim_end_matches('}').to_string()).collect();
        list.reverse();
        format!(r#"{head}"entities":[{{{}}}],"constraints"{tail}"#, list.join("},{"))
    };
    assert_ne!(rev, prism(&L, 8.0));
    let r2 = offset(&rev, 1.0, "round");
    assert!(r2.errors().is_empty(), "{:?}", r2.errors());
    assert_eq!(round_pairs(r2.body.as_ref().unwrap()), pairs);
}

/// A cylinder of radius 3 from z = -10 cut by the plane z = x tan 45 degrees (the elliptic rim is a canal surface once grown).
fn slant_cut() -> String {
    r#"{"type":"plane","id":"P1","mode":"frame","origin":[0,0,-10],"xDir":[1,0,0],"yDir":[0,1,0]},{"type":"sketch","id":"S1","plane":{"kind":"feature","id":"P1"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"c1","c":"c","r":3}],"constraints":[]},{"type":"extrude","id":"F1","op":"add","sketch":"S1","end":"blind","depth":20},{"type":"plane","id":"P2","mode":"frame","origin":[0,0,0],"xDir":[0.7071067811865476,0,0.7071067811865475],"yDir":[0,1,0]},{"type":"sketch","id":"S2","plane":{"kind":"feature","id":"P2"},"points":[{"id":"q0","x":-30,"y":-30},{"id":"q1","x":30,"y":-30},{"id":"q2","x":30,"y":30},{"id":"q3","x":-30,"y":30}],"entities":[{"type":"line","id":"l0","p1":"q0","p2":"q1"},{"type":"line","id":"l1","p1":"q1","p2":"q2"},{"type":"line","id":"l2","p1":"q2","p2":"q3"},{"type":"line","id":"l3","p1":"q3","p2":"q0"}],"constraints":[]},{"type":"extrude","id":"F2","op":"cut","sketch":"S2","end":"blind","depth":30}"#.to_string()
}

/// The slant-cut cylinder grown by `d`: exact (volume and area against the closed form) or refused, never a wrong solid.
fn slant_exact_or_refused(d: f64, volume: f64, area: f64, must_build: bool) {
    let t = std::time::Instant::now();
    let r = run(&format!(r#"{},{{"type":"offsetBody","id":"F9","distance":{d}}}"#, slant_cut()));
    eprintln!("slant d={d}: {:?}", t.elapsed());
    if r.errors().is_empty() {
        assert!(r.valid());
        assert!(near(r.volume(), volume), "d={d}: volume {} vs {volume}", r.volume());
        assert!(near(r.area(), area), "d={d}: area {} vs {area}", r.area());
        let b = r.body.as_ref().unwrap();
        let m = ck_tess::mesh::tessellate(b).mesh;
        assert!(ck_check::tessellation::check_mesh_why(b, &m.positions, &m.tri_face, &m.failed, &m.failed_why).is_empty(), "open mesh returned");
    } else {
        assert!(!must_build, "{:?}", r.errors());
        assert!(r.errors()[0].contains("offsetBody") || r.errors()[0].contains("moveFace"), "{:?}", r.errors());
    }
}

// The constants below are Steiner's formula for the grown convex solid, V(d) = V0 + A d + M d^2 + 4 pi d^3 / 3 and
// S(d) = A + 2 M d + 4 pi d^2, with V0, A the volume and area of the cut cylinder and M the integrated mean curvature: the
// cylinder side's pi r per unit length, the circular base rim's pi r (a right-angle dihedral) and the elliptic rim's dihedral
// angle integrated along the ellipse (computed independently, not by the kernel).
#[test]
fn slant_cut_cylinder_grown_by_one_matches_the_closed_form() {
    slant_exact_or_refused(1.0, 607.910559670425, 397.76739235835237, true);
}

#[test]
fn slant_cut_cylinder_grown_by_one_and_a_half_is_exact_or_refused() {
    slant_exact_or_refused(1.5, 826.5150950541482, 477.6979467277374, false);
}


#[test]
fn cone_grown_rounds_its_apex_and_shrunk_is_exact() {
    let cone = r#"{"type":"sketch","id":"SF1","plane":{"kind":"std","id":"front"},"points":[{"id":"p0","x":0,"y":0},{"id":"p1","x":3,"y":0},{"id":"p2","x":0,"y":4},{"id":"a0","x":0,"y":-1},{"id":"a1","x":0,"y":1}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p0"},{"type":"line","id":"ax","p1":"a0","p2":"a1","construction":true}],"constraints":[]},{"type":"revolve","id":"F1","op":"add","sketch":"SF1","axis":"ax","angle":360}"#;
    // grown by 1 (round corners, the default): the apex's offset is a spherical cap, built from the half-section (see
    // offset_body_turned.rs); the closed form of benchmark corpus offset/cone-grown
    let r = run(&format!(r#"{cone},{{"type":"offsetBody","id":"F9","distance":1}}"#));
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    assert!(r.valid());
    assert!(near(r.volume(), 150.72175801789774), "{}", r.volume());
    // shrunk by 1/2: every face moves in, the apex stays sharp: the cone with base radius 3, height 4 shrunk (inradius of its section is 1.5)
    // every support plane of the cone touches its insphere (radius 1.5), so the eroded cone is the cone scaled by
    // (1.5 - 0.5) / 1.5 = 2/3 about the insphere's centre: V = (2/3)^3 * pi * 3^2 * 4 / 3 = 32 pi / 9
    let r = run(&format!(r#"{cone},{{"type":"offsetBody","id":"F9","distance":-0.5}}"#));
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    assert!(r.valid());
    assert!(near(r.volume(), 32.0 * PI / 9.0), "{} vs {}", r.volume(), 32.0 * PI / 9.0);
}

#[test]
fn elliptic_cylinder_shrunk_and_grown_match_closed_form() {
    let cyl = r#"{"type":"sketch","id":"S1","plane":{"kind":"std","id":"front"},"points":[{"id":"c","x":0,"y":0},{"id":"p","x":5,"y":0}],"entities":[{"type":"ellipse","id":"e1","c":"c","p":"p","r":3}],"constraints":[]},{"type":"extrude","id":"F2","op":"add","sketch":"S1","end":"blind","depth":10}"#;
    let r = offset(cyl, -1.0, "round");
    assert!(r.errors().is_empty(), "shrunk: {:?}", r.errors());
    assert!(r.valid());
    assert!(near(r.volume(), 197.90786870615475), "shrunk vol {}", r.volume());
    assert!(near(r.area(), 203.42747564551596), "shrunk area {}", r.area());

    let r = offset(cyl, 1.0, "round");
    assert!(r.errors().is_empty(), "grown: {:?}", r.errors());
    assert!(r.valid());
    assert!(near(r.volume(), 896.4590990713672), "grown vol {}", r.volume());
    assert!(near(r.area(), 505.1114240147949), "grown area {}", r.area());
}
