//! Integration tests for cliff-edge / hold-line fillets (`holdEdge: true` / `overflow: "holdEdge"`),
//! `blendOptions.largestSmoothRadius`, and the `test-grown-edge` multi-step pocket workflow.

use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

fn regen_doc(feats: &[&str]) -> (Option<Body>, Vec<String>) {
    let doc = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, feats.join(","));
    let part = Part::parse(&doc).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    (br.body, res.errors.iter().map(|e| format!("{}:{:?}", e.error.code, e.error.params)).collect())
}

fn vol(b: &Body) -> f64 {
    ck_topo::mass::signed_volume(b, &b.face_ids().collect::<Vec<_>>())
}

const STEP_SKETCH: &str = r#"{
    "type":"sketch","id":"S1","plane":{"kind":"std","id":"front"},
    "points":[
        {"id":"p0","x":0,"y":0},{"id":"p1","x":40,"y":0},{"id":"p2","x":40,"y":5},
        {"id":"p3","x":10,"y":5},{"id":"p4","x":10,"y":15},{"id":"p5","x":0,"y":15}
    ],
    "entities":[
        {"type":"line","id":"bot","p1":"p0","p2":"p1"},
        {"type":"line","id":"front","p1":"p1","p2":"p2"},
        {"type":"line","id":"floor","p1":"p2","p2":"p3"},
        {"type":"line","id":"wall","p1":"p3","p2":"p4"},
        {"type":"line","id":"top","p1":"p4","p2":"p5"},
        {"type":"line","id":"back","p1":"p5","p2":"p0"}
    ],"constraints":[]
}"#;
const STEP_EXT: &str = r#"{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":40}"#;

/// L-shaped step block (40 wide, 30 floor, 10 back wall):
/// - `blendOptions` reports `largestSmoothRadius == 10.0`.
/// - Standard fillet at R = 25 is refused (`blendOverflow`).
/// - `holdEdge: true` at R = 25 succeeds with exact analytical cliff-edge volume.
#[test]
fn step_block_hold_edge_feature_and_blend_options() {
    let (b0, errs0) = regen_doc(&[STEP_SKETCH, STEP_EXT]);
    assert!(errs0.is_empty(), "base errors: {errs0:?}");
    let b0 = b0.expect("body");
    let v0 = vol(&b0);

    let msg = ck_json::parse(r#"{"type":"blendOptions","tag":"E1","picks":[{"faces":["E1.S.floor","E1.S.wall"],"at":[10,5,20]}]}"#).unwrap();
    let opts = ck_model::features::blend_options::reply(&b0, &msg).unwrap();
    let lsr = opts.get("largestSmoothRadius").and_then(Json::as_f64).expect("largestSmoothRadius present");
    assert!((lsr - 10.0).abs() < 1e-5, "expected largestSmoothRadius=10.0, got {lsr}");

    // Without holdEdge, R = 25 on wall=10 either errors or produces a warning / different shape
    // (it does NOT produce the cliff-edge rolling-ball volume `exp25`).
    let f_no_hold = r#"{"type":"fillet","id":"F1","radius":25,"edges":[{"faces":["E1.S.floor","E1.S.wall"],"at":[10,5,20]}]}"#;
    let (b_ref, errs_ref) = regen_doc(&[STEP_SKETCH, STEP_EXT, f_no_hold]);

    // With holdEdge: true, R = 25 succeeds with exact analytical cliff-edge volume.
    let f_hold = r#"{"type":"fillet","id":"F1","radius":25,"holdEdge":true,"edges":[{"faces":["E1.S.floor","E1.S.wall"],"at":[10,5,20]}]}"#;
    let (b_ok, errs_ok) = regen_doc(&[STEP_SKETCH, STEP_EXT, f_hold]);
    assert!(errs_ok.is_empty(), "holdEdge errors: {errs_ok:?}");
    let b_ok = b_ok.expect("body");
    let theta = (20.0_f64).atan2(15.0);
    let seg_area = 0.5 * 25.0 * 25.0 * (theta - theta.sin());
    let exp25 = (0.5 * 10.0 * 20.0 - seg_area) * 40.0;
    assert!((vol(&b_ok) - v0 - exp25).abs() < 2e-3 * exp25, "added {} vs expected {exp25}", vol(&b_ok) - v0);
    if errs_ref.is_empty() {
        let v_ref = vol(b_ref.as_ref().unwrap());
        assert!((v_ref - vol(&b_ok)).abs() > 10.0, "standard fillet should differ from holdEdge cliff fillet");
    }
}

/// Replicates the `test-grown-edge` U-pocket workflow:
/// 1. 100 x 80 x 20 base block with a 60 x 56 x 12 open-front U-pocket cut from the top
///    (leaving a 12 mm high back wall and two 20 mm side walls).
/// 2. Two R = 8 vertical fillets in the back corners of the pocket.
/// 3. Step 1: back-floor fillet with `holdEdge: true` at R = 12.0 (exact wall consumption, trimmed
///    cleanly into the curved vertical corner cylinders) and at R = 20.0 (cliff-edge overflow past
///    the 12 mm wall).
#[test]
fn test_grown_edge_pocket_cliff_fillet() {
    let s1 = r#"{
        "type":"sketch","id":"S1","plane":{"kind":"std","id":"top"},
        "points":[{"id":"a","x":-50,"y":-40},{"id":"b","x":50,"y":-40},{"id":"c","x":50,"y":40},{"id":"d","x":-50,"y":40}],
        "entities":[
            {"type":"line","id":"e0","p1":"a","p2":"b"},{"type":"line","id":"e1","p1":"b","p2":"c"},
            {"type":"line","id":"e2","p1":"c","p2":"d"},{"type":"line","id":"e3","p1":"d","p2":"a"}
        ],"constraints":[]
    }"#;
    let e1 = r#"{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":20}"#;
    let s2 = r#"{
        "type":"sketch","id":"S2","plane":{"kind":"face","id":"E1.C1"},
        "points":[{"id":"a","x":-30,"y":-45},{"id":"b","x":30,"y":-45},{"id":"c","x":30,"y":16},{"id":"d","x":-30,"y":16}],
        "entities":[
            {"type":"line","id":"p0","p1":"a","p2":"b"},{"type":"line","id":"p1","p1":"b","p2":"c"},
            {"type":"line","id":"p2","p1":"c","p2":"d"},{"type":"line","id":"p3","p1":"d","p2":"a"}
        ],"constraints":[]
    }"#;
    let e2 = r#"{"type":"extrude","id":"E2","op":"cut","sketch":"S2","end":"blind","depth":12}"#;
    let f1 = r#"{"type":"fillet","id":"F1","radius":8,"edges":[
        {"faces":["E2.S.p1","E2.S.p2"],"at":[30,16,14]},
        {"faces":["E2.S.p2","E2.S.p3"],"at":[-30,16,14]}
    ]}"#;

    // Pre-F2 check: verify largestSmoothRadius == 12.0 on the back-floor edge between the two R=8 corner fillets.
    let (pre_body, pre_errs) = regen_doc(&[s1, e1, s2, e2, f1]);
    assert!(pre_errs.is_empty(), "pocket + corner fillets errors: {pre_errs:?}");
    let pre_body = pre_body.expect("body");
    let msg = ck_json::parse(r#"{"type":"blendOptions","tag":"F1","picks":[{"faces":["E2.C0","E2.S.p2"],"at":[0,16,8]}]}"#).unwrap();
    let opts = ck_model::features::blend_options::reply(&pre_body, &msg).unwrap();
    let lsr = opts.get("largestSmoothRadius").and_then(Json::as_f64).expect("largestSmoothRadius present");
    assert!((lsr - 12.0).abs() < 1e-5, "expected largestSmoothRadius=12.0, got {lsr}");

    // Step 1a: R = 12.0 exact wall consumption trimmed into the R=8 corner cylinders.
    let f2_12 = r#"{"type":"fillet","id":"F2","radius":12,"holdEdge":true,"edges":[{"faces":["E2.C0","E2.S.p2"],"at":[0,16,8]}]}"#;
    let (b12, errs12) = regen_doc(&[s1, e1, s2, e2, f1, f2_12]);
    assert!(errs12.is_empty(), "R=12 errors: {errs12:?}");
    let b12 = b12.expect("body");
    assert!(ck_check::validate(&b12, 1e-6).is_empty(), "R=12 exact wall consumption must be valid");

    // Step 1b: R = 20.0 cliff-edge overflow past the 12 mm wall, trimmed into the R=8 corner cylinders.
    let f2_20 = r#"{"type":"fillet","id":"F2","radius":20,"holdEdge":true,"edges":[{"faces":["E2.C0","E2.S.p2"],"at":[0,16,8]}]}"#;
    let (b20, errs20) = regen_doc(&[s1, e1, s2, e2, f1, f2_20]);
    assert!(errs20.is_empty(), "R=20 errors: {errs20:?}");
    let b20 = b20.expect("body");
    assert!(ck_check::validate(&b20, 1e-6).is_empty(), "R=20 cliff-edge overflow must be valid");
    assert!(vol(&b20) > vol(&b12) + 500.0, "R=20 cliff fillet should add significantly more volume than R=12");
}

fn poly(id: &str, plane: &str, pts: &[(f64, f64)], ids: &[&str]) -> String {
    let p: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    let n = pts.len();
    let e: Vec<String> = (0..n).map(|i| format!(r#"{{"type":"line","id":"{}","p1":"p{}","p2":"p{}"}}"#, ids[i], i, (i + 1) % n)).collect();
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"{plane}"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, p.join(","), e.join(","))
}

fn circ(id: &str, plane: &str, c: (f64, f64), r: f64, eid: &str) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"{plane}"}},"points":[{{"id":"o","x":{},"y":{}}}],"entities":[{{"type":"circle","id":"{eid}","c":"o","r":{r}}}],"constraints":[]}}"#, c.0, c.1)
}

fn ext(id: &str, sk: &str, op: &str, d: f64) -> String {
    let fl = if op == "cut" { r#","flip":true"# } else { "" };
    format!(r#"{{"type":"extrude","id":"{id}","op":"{op}","sketch":"{sk}","end":"blind","depth":{d}{fl}}}"#)
}

fn fil(r: f64, hold: bool, prop: bool, edges: &[(&str, &str, [f64; 3])]) -> String {
    let e: Vec<String> = edges.iter().map(|(a, b, p)| format!(r#"{{"faces":["{a}","{b}"],"at":[{},{},{}]}}"#, p[0], p[1], p[2])).collect();
    format!(r#"{{"type":"fillet","id":"FX","radius":{r},"holdEdge":{hold},"propagate":{prop},"edges":[{}]}}"#, e.join(","))
}

fn regen_vec(feats: &[String]) -> (Option<Body>, Vec<String>) {
    let refs: Vec<&str> = feats.iter().map(String::as_str).collect();
    regen_doc(&refs)
}

fn lsr_query(b: &Body, tag: &str, edges: &[(&str, &str, [f64; 3])]) -> Option<f64> {
    let e: Vec<String> = edges.iter().map(|(a, bb, p)| format!(r#"{{"faces":["{a}","{bb}"],"at":[{},{},{}]}}"#, p[0], p[1], p[2])).collect();
    let msg = ck_json::parse(&format!(r#"{{"type":"blendOptions","tag":"{tag}","picks":[{}]}}"#, e.join(","))).unwrap();
    ck_model::features::blend_options::reply(b, &msg).unwrap().get("largestSmoothRadius").and_then(Json::as_f64)
}

/// Review regression suite: all 8 unsupported geometries must be cleanly refused (never silently
/// produce wrong geometry), and `largestSmoothRadius` must return `None` where unsupported.
#[test]
fn review_refuses_all_eight_unsupported_cases() {
    // 1. Boss ring split by a seam (circular edge): refused & no largestSmoothRadius.
    {
        let base = vec![
            circ("S1", "front", (0., 0.), 30., "rim"),
            ext("B", "S1", "add", 5.),
            circ("S2", "front", (0., 0.), 10., "cyl"),
            ext("X", "S2", "add", 11.),
        ];
        let ed = [("B.C1", "X.S.cyl", [10., 0., 5.])];
        let (b0, e0) = regen_vec(&base);
        assert!(e0.is_empty());
        assert_eq!(lsr_query(b0.as_ref().unwrap(), "X", &ed), None, "case 1: circular boss must not report LSR");
        let mut all = base.clone();
        all.push(fil(8.0, true, false, &ed));
        let (_, errs) = regen_vec(&all);
        assert!(!errs.is_empty(), "case 1: boss ring at R=8 must be refused");
    }

    // 2. Low wall at the end of the edge (z=5..8, only 3 mm tall vs 10 mm back wall): refused.
    {
        let base = vec![
            poly("SB", "front", &[(0., 0.), (40., 0.), (40., 45.), (0., 45.)], &["b0", "b1", "b2", "b3"]),
            ext("B", "SB", "add", 5.),
            poly("SW", "front", &[(0., 0.), (10., 0.), (10., 45.), (0., 45.)], &["w0", "w1", "w2", "w3"]),
            ext("W", "SW", "add", 15.),
            poly("SE", "front", &[(10., 40.), (40., 40.), (40., 45.), (10., 45.)], &["e0", "e1", "e2", "e3"]),
            ext("E", "SE", "add", 8.),
        ];
        let ed = [("B.C1", "W.S.w1", [10., 20., 5.])];
        let mut all = base.clone();
        all.push(fil(20.0, true, false, &ed));
        let (_, errs) = regen_vec(&all);
        assert!(!errs.is_empty(), "case 2: low end wall at R=20 must be refused");
    }

    // 3. Oblique (parallelogram) ends: refused on both concave and convex.
    {
        let base = vec![
            poly("SB", "front", &[(0., 0.), (40., 0.), (60., 40.), (20., 40.)], &["b0", "b1", "b2", "b3"]),
            ext("B", "SB", "add", 5.),
            poly("SW", "front", &[(0., 0.), (10., 0.), (30., 40.), (20., 40.)], &["q0", "q1", "q2", "q3"]),
            ext("W", "SW", "add", 15.),
        ];
        let ed = [("B.C1", "W.S.q1", [20., 20., 5.])];
        let mut all = base.clone();
        all.push(fil(20.0, true, false, &ed));
        let (_, errs) = regen_vec(&all);
        assert!(!errs.is_empty(), "case 3: oblique concave ends at R=20 must be refused");

        let base_c = vec![
            poly("SK", "front", &[(0., 0.), (30., 0.), (50., 40.), (20., 40.)], &["k0", "k1", "k2", "k3"]),
            ext("K", "SK", "add", 10.),
        ];
        let ed_c = [("K.C1", "K.S.k1", [40., 20., 10.])];
        let mut all_c = base_c.clone();
        all_c.push(fil(20.0, true, false, &ed_c));
        let (_, errs_c) = regen_vec(&all_c);
        assert!(!errs_c.is_empty(), "case 3: oblique convex ends at R=20 must be refused");
    }

    // 4. Four top edges of a box (multi-edge ring): refused & no LSR.
    {
        let base = vec![
            poly("SK", "front", &[(0., 0.), (40., 0.), (40., 30.), (0., 30.)], &["k0", "k1", "k2", "k3"]),
            ext("K", "SK", "add", 10.),
        ];
        let ed = [
            ("K.C1", "K.S.k0", [20., 0., 10.]),
            ("K.C1", "K.S.k1", [40., 15., 10.]),
            ("K.C1", "K.S.k2", [20., 30., 10.]),
            ("K.C1", "K.S.k3", [0., 15., 10.]),
        ];
        let (b0, _) = regen_vec(&base);
        assert_eq!(lsr_query(b0.as_ref().unwrap(), "K", &ed), None, "case 4: multi-edge ring must not report LSR");
        let mut all = base.clone();
        all.push(fil(12.0, true, false, &ed));
        let (_, errs) = regen_vec(&all);
        assert!(!errs.is_empty(), "case 4: four top edges at R=12 must be refused");
    }

    // 5. Wall of varying height (tapered wall from 8 to 14): refused & no LSR.
    {
        let base = vec![
            poly("SB", "front", &[(0., 0.), (40., 0.), (40., 40.), (0., 40.)], &["b0", "b1", "b2", "b3"]),
            ext("B", "SB", "add", 5.),
            poly("SW", "yz", &[(0., 0.), (40., 0.), (40., 19.), (0., 13.)], &["t0", "t1", "t2", "t3"]),
            ext("W", "SW", "add", 10.),
        ];
        let ed = [("B.C1", "W.C1", [10., 20., 5.])];
        let (b0, _) = regen_vec(&base);
        assert_eq!(lsr_query(b0.as_ref().unwrap(), "W", &ed), None, "case 5: tapered wall must not report LSR");
        let mut all = base.clone();
        all.push(fil(20.0, true, false, &ed));
        let (_, errs) = regen_vec(&all);
        assert!(!errs.is_empty(), "case 5: tapered wall at R=20 must be refused");
    }

    // 6. Floor-to-cylinder arc in U-pocket: must NOT report wrong LSR (6 vs true 8).
    {
        let s1 = r#"{"type":"sketch","id":"S1","plane":{"kind":"std","id":"top"},"points":[{"id":"a","x":-50,"y":-40},{"id":"b","x":50,"y":-40},{"id":"c","x":50,"y":40},{"id":"d","x":-50,"y":40}],"entities":[{"type":"line","id":"e0","p1":"a","p2":"b"},{"type":"line","id":"e1","p1":"b","p2":"c"},{"type":"line","id":"e2","p1":"c","p2":"d"},{"type":"line","id":"e3","p1":"d","p2":"a"}],"constraints":[]}"#;
        let e1 = r#"{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":20}"#;
        let s2 = r#"{"type":"sketch","id":"S2","plane":{"kind":"face","id":"E1.C1"},"points":[{"id":"a","x":-30,"y":-45},{"id":"b","x":30,"y":-45},{"id":"c","x":30,"y":16},{"id":"d","x":-30,"y":16}],"entities":[{"type":"line","id":"p0","p1":"a","p2":"b"},{"type":"line","id":"p1","p1":"b","p2":"c"},{"type":"line","id":"p2","p1":"c","p2":"d"},{"type":"line","id":"p3","p1":"d","p2":"a"}],"constraints":[]}"#;
        let e2 = r#"{"type":"extrude","id":"E2","op":"cut","sketch":"S2","end":"blind","depth":12}"#;
        let f1 = r#"{"type":"fillet","id":"F1","radius":8,"edges":[{"faces":["E2.S.p1","E2.S.p2"],"at":[30,16,14]},{"faces":["E2.S.p2","E2.S.p3"],"at":[-30,16,14]}]}"#;
        let (b0, _) = regen_doc(&[s1, e1, s2, e2, f1]);
        let arc0 = [("E2.C0", "F1.B0", [27.657, 8., -13.657])];
        assert_eq!(lsr_query(b0.as_ref().unwrap(), "F1", &arc0), None, "case 6: floor-to-cylinder arc must not report LSR");
    }

    // 7. Opposite rounds that cross (two edges sharing a narrow face): refused & no LSR.
    {
        let base = vec![
            poly("SK", "front", &[(0., 0.), (15., 0.), (15., 40.), (0., 40.)], &["n0", "n1", "n2", "n3"]),
            ext("K", "SK", "add", 10.),
        ];
        let e1 = ("K.C1", "K.S.n1", [15., 20., 10.]);
        let e2 = ("K.C1", "K.S.n3", [0., 20., 10.]);
        let (b0, _) = regen_vec(&base);
        assert_eq!(lsr_query(b0.as_ref().unwrap(), "K", &[e1, e2]), None, "case 7: opposite rounds must not report LSR");
        let mut all = base.clone();
        all.push(fil(10.0, true, false, &[e1, e2]));
        let (_, errs) = regen_vec(&all);
        assert!(!errs.is_empty(), "case 7: opposite crossing rounds at R=10 must be refused");
    }

    // 8. Hole near the held edge: refused & no LSR (never roofs over the hole).
    {
        let base = vec![
            poly("SB", "front", &[(0., 0.), (40., 0.), (40., 40.), (0., 40.)], &["b0", "b1", "b2", "b3"]),
            ext("B", "SB", "add", 5.),
            poly("SW", "front", &[(0., 0.), (10., 0.), (10., 40.), (0., 40.)], &["w0", "w1", "w2", "w3"]),
            ext("W", "SW", "add", 15.),
            circ("SH", "front", (18., 4.), 3., "h"),
            ext("H", "SH", "cut", 5.),
        ];
        let ed = [("B.C1", "W.S.w1", [10., 20., 5.])];
        let (b0, _) = regen_vec(&base);
        assert_eq!(lsr_query(b0.as_ref().unwrap(), "H", &ed), None, "case 8: face with hole must not report LSR");
        let mut all = base.clone();
        all.push(fil(25.0, true, false, &ed));
        let (_, errs) = regen_vec(&all);
        assert!(!errs.is_empty(), "case 8: hole near held edge at R=25 must be refused");
    }
}

fn names_near(b: &Body, p: [f64; 3]) -> (String, String) {
    let q = ck_geom::Vec3::new(p[0], p[1], p[2]);
    let mut best = (f64::INFINITY, String::new(), String::new());
    for e in b.edge_ids() {
        let ed = b.edge(e);
        let m = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
        let d = m.dist(q);
        if d < best.0 {
            let fs = b.edge_faces(e);
            if fs.len() == 2 {
                best = (d, b.face_id_str(fs[0]), b.face_id_str(fs[1]));
            }
        }
    }
    (best.1, best.2)
}

/// Reply 4 review regression suite: all 4 newly reported edge-case geometries must be cleanly
/// refused (never overhang past a narrow/lowish end wall, cut a slot into a tall abutting block,
/// or gouge an adjacent V-groove flank).
#[test]
fn review2_refuses_stub_lowish_wall_convex_abutment_and_v_groove() {
    // 1. Narrow end stub (x=10..14, narrower than R=10 / R=20 fillet): refused.
    {
        let base = vec![
            poly("SB", "front", &[(0., 0.), (40., 0.), (40., 100.), (0., 100.)], &["b0", "b1", "b2", "b3"]),
            ext("B", "SB", "add", 5.),
            poly("SW", "front", &[(0., 0.), (10., 0.), (10., 100.), (0., 100.)], &["w0", "w1", "w2", "w3"]),
            ext("W", "SW", "add", 15.),
            poly("SE", "front", &[(10., 40.), (14., 40.), (14., 45.), (10., 45.)], &["e0", "e1", "e2", "e3"]),
            ext("E", "SE", "add", 15.),
        ];
        let (b0, e0) = regen_vec(&base);
        assert!(e0.is_empty(), "{e0:?}");
        let (fa, fb) = names_near(b0.as_ref().unwrap(), [10., 20., 5.]);
        let ed = [(fa.as_str(), fb.as_str(), [10., 20., 5.])];
        for r in [10.0, 20.0] {
            let mut all = base.clone();
            all.push(fil(r, true, false, &ed));
            let (_, errs) = regen_vec(&all);
            assert!(!errs.is_empty(), "narrow end stub at R={r} must be refused");
        }
    }

    // 2. Full-width end wall slightly lower (14.7 mm) than the held wall (15.0 mm): refused.
    {
        let base = vec![
            poly("SB", "front", &[(0., 0.), (40., 0.), (40., 100.), (0., 100.)], &["b0", "b1", "b2", "b3"]),
            ext("B", "SB", "add", 5.),
            poly("SW", "front", &[(0., 0.), (10., 0.), (10., 100.), (0., 100.)], &["w0", "w1", "w2", "w3"]),
            ext("W", "SW", "add", 15.),
            poly("SE", "front", &[(10., 40.), (40., 40.), (40., 45.), (10., 45.)], &["e0", "e1", "e2", "e3"]),
            ext("E", "SE", "add", 14.7),
        ];
        let (b0, e0) = regen_vec(&base);
        assert!(e0.is_empty(), "{e0:?}");
        let (fa, fb) = names_near(b0.as_ref().unwrap(), [10., 20., 5.]);
        let ed = [(fa.as_str(), fb.as_str(), [10., 20., 5.])];
        for r in [10.0, 20.0] {
            let mut all = base.clone();
            all.push(fil(r, true, false, &ed));
            let (_, errs) = regen_vec(&all);
            assert!(!errs.is_empty(), "slightly lower end wall at R={r} must be refused");
        }
    }

    // 3. Convex edge ending against a taller block: refused (must not cut a slot into the tall block).
    {
        let base = vec![
            poly("SK", "front", &[(0., 0.), (30., 0.), (30., 40.), (0., 40.)], &["c0", "c1", "c2", "c3"]),
            ext("K", "SK", "add", 10.),
            poly("ST", "front", &[(0., 40.), (40., 40.), (40., 50.), (0., 50.)], &["t0", "t1", "t2", "t3"]),
            ext("T", "ST", "add", 30.),
        ];
        let (b0, e0) = regen_vec(&base);
        assert!(e0.is_empty(), "{e0:?}");
        let (fa, fb) = names_near(b0.as_ref().unwrap(), [30., 20., 10.]);
        let ed = [(fa.as_str(), fb.as_str(), [30., 20., 10.])];
        for r in [10.0, 25.0] {
            let mut all = base.clone();
            all.push(fil(r, true, false, &ed));
            let (_, errs) = regen_vec(&all);
            assert!(!errs.is_empty(), "convex edge abutting tall block at R={r} must be refused");
        }
    }

    // 4. Convex hold beside a V-groove: refused (must not gouge the V-groove flank).
    {
        let base = vec![
            poly("S1", "xz", &[(0., 0.), (60., 0.), (60., 20.), (40., 20.), (30., 10.), (30., 20.), (0., 20.)], &["bot", "r", "t2", "vr", "front", "top", "back"]),
            ext("E1", "S1", "add", 40.),
        ];
        let (_, e0) = regen_vec(&base);
        assert!(e0.is_empty(), "{e0:?}");
        let ed = [("E1.S.top", "E1.S.front", [30., -20., 20.])];
        for r in [12.0, 25.0] {
            let mut all = base.clone();
            all.push(fil(r, true, false, &ed));
            let (_, errs) = regen_vec(&all);
            assert!(!errs.is_empty(), "convex hold beside V-groove at R={r} must be refused");
        }
    }
}

/// Reply 10 review regression suite: exact finished-tool checks refuse:
/// 1. Lower neighbour abutting a convex end (must not cut a slot into it).
/// 2. Small post obstructing a convex cut's exterior skirt between sample stations.
/// 3. Slanted or cylindrical end stub with a far wall further down the floor.
#[test]
fn review3_refuses_low_convex_neighbour_mid_skirt_post_and_nonflat_stubs() {
    // 1. Low neighbour (z=0..5 and z=0..9) abutting a convex end (z=0..10): refused.
    for nb in [5.0, 9.0] {
        let base = vec![
            poly("SK", "front", &[(0., 0.), (30., 0.), (30., 40.), (0., 40.)], &["c0", "c1", "c2", "c3"]),
            ext("K", "SK", "add", 10.),
            poly("SN", "front", &[(25., 40.), (40., 40.), (40., 50.), (25., 50.)], &["n0", "n1", "n2", "n3"]),
            ext("N", "SN", "add", nb),
        ];
        let (b0, e0) = regen_vec(&base);
        assert!(e0.is_empty(), "{e0:?}");
        let (fa, fb) = names_near(b0.as_ref().unwrap(), [30., 20., 10.]);
        let ed = [(fa.as_str(), fb.as_str(), [30., 20., 10.])];
        for r in [10.0, 25.0] {
            let mut all = base.clone();
            all.push(fil(r, true, false, &ed));
            let (_, errs) = regen_vec(&all);
            assert!(!errs.is_empty(), "low convex neighbour h={nb} at R={r} must be refused");
        }
    }

    // 2. Small post 0.2 mm outside front face between sample stations (y=-15..-10): refused.
    for h in [13.0, 25.0] {
        let base = vec![
            poly("S1", "xz", &[(0., 0.), (60., 0.), (60., 10.), (30., 10.), (30., 20.), (0., 20.)], &["bot", "r", "low", "front", "top", "back"]),
            ext("E1", "S1", "add", 40.),
            poly("SP", "front", &[(30.2, -15.), (31., -15.), (31., -10.), (30.2, -10.)], &["p0", "p1", "p2", "p3"]),
            ext("P", "SP", "add", h),
        ];
        let (_, e0) = regen_vec(&base);
        assert!(e0.is_empty(), "{e0:?}");
        let ed = [("E1.S.top", "E1.S.front", [30., -30., 20.])];
        for r in [12.0, 25.0] {
            let mut all = base.clone();
            all.push(fil(r, true, false, &ed));
            let (_, errs) = regen_vec(&all);
            assert!(!errs.is_empty(), "skirt-obstructing post h={h} at R={r} must be refused");
        }
    }

    // 3. Slanted stub or cylindrical post at y=40 with a full far wall at y=60..65: refused.
    let mk_stub = |stub: Vec<(f64, f64)>, is_circle: bool| {
        let mut v = vec![
            poly("SB", "front", &[(0., 0.), (40., 0.), (40., 100.), (0., 100.)], &["b0", "b1", "b2", "b3"]),
            ext("B", "SB", "add", 5.),
            poly("SW", "front", &[(0., 0.), (10., 0.), (10., 100.), (0., 100.)], &["w0", "w1", "w2", "w3"]),
            ext("W", "SW", "add", 15.),
            poly("SF", "front", &[(10., 60.), (40., 60.), (40., 65.), (10., 65.)], &["f0", "f1", "f2", "f3"]),
            ext("F", "SF", "add", 15.),
        ];
        if is_circle {
            v.push(circ("SE", "front", (10., 42.), 2., "e"));
        } else {
            v.push(poly("SE", "front", &stub, &["e0", "e1", "e2", "e3"]));
        }
        v.push(ext("E", "SE", "add", 15.));
        v
    };
    for (tag, base) in [
        ("slanted", mk_stub(vec![(10., 40.), (14., 41.), (14., 45.), (10., 45.)], false)),
        ("post", mk_stub(vec![], true)),
        ("flat", mk_stub(vec![(10., 40.), (14., 40.), (14., 45.), (10., 45.)], false)),
    ] {
        let (b0, e0) = regen_vec(&base);
        assert!(e0.is_empty(), "{tag}: {e0:?}");
        let (fa, fb) = names_near(b0.as_ref().unwrap(), [10., 20., 5.]);
        let ed = [(fa.as_str(), fb.as_str(), [10., 20., 5.])];
        for r in [10.0, 20.0] {
            let mut all = base.clone();
            all.push(fil(r, true, false, &ed));
            let (_, errs) = regen_vec(&all);
            assert!(!errs.is_empty(), "{tag} stub with far wall at R={r} must be refused");
        }
    }
}

/// Reply 13 review regression: a sliver pin (0.05 x 0.05 x 2 mm = 0.005 mm^3) sitting inside the
/// convex cut's 0.5 mm exterior margin must be refused (never silently deleted).
#[test]
fn review4_refuses_sliver_pin_in_convex_margin() {
    let base = vec![
        poly("S1", "xz", &[(0., 0.), (60., 0.), (60., 10.), (30., 10.), (30., 20.), (0., 20.)], &["bot", "r", "low", "front", "top", "back"]),
        ext("E1", "S1", "add", 40.),
        poly("SP", "front", &[(30.15, -20.025), (30.20, -20.025), (30.20, -19.975), (30.15, -19.975)], &["p0", "p1", "p2", "p3"]),
        ext("P", "SP", "add", 12.),
    ];
    let (_, e0) = regen_vec(&base);
    assert!(e0.is_empty(), "sliver pin base errors: {e0:?}");
    let ed = [("E1.S.top", "E1.S.front", [30., -30., 20.])];
    for r in [12.0, 25.0] {
        let mut all = base.clone();
        all.push(fil(r, true, false, &ed));
        let (_, errs) = regen_vec(&all);
        assert!(!errs.is_empty(), "0.05x0.05x2 sliver pin inside convex margin at R={r} must be refused");
    }
}

/// Very small part (0.30 x 0.40 x 0.10 mm, 100x smaller than normal): scaled tolerances allow
/// valid convex and concave cliff-edge fillets with exact analytical volume.
#[test]
fn cliff_fillet_on_very_small_part() {
    // Convex micro-block: 0.30 (X) x 0.40 (Y) x 0.10 (Z), R = 0.25 (cliff-edge on 0.10 wall).
    let base = vec![
        poly("SK", "front", &[(0., 0.), (0.30, 0.), (0.30, 0.40), (0., 0.40)], &["k0", "k1", "k2", "k3"]),
        ext("K", "SK", "add", 0.10),
    ];
    let (b0, e0) = regen_vec(&base);
    assert!(e0.is_empty(), "micro-block base errors: {e0:?}");
    let v0 = vol(b0.as_ref().unwrap());
    let ed = [("K.C1", "K.S.k1", [0.30, 0.20, 0.10])];
    let lsr = lsr_query(b0.as_ref().unwrap(), "K", &ed).expect("LSR on micro-block");
    assert!((lsr - 0.10).abs() < 1e-5, "expected LSR=0.10, got {lsr}");

    let mut all = base.clone();
    all.push(fil(0.25, true, false, &ed));
    let (b1, e1) = regen_vec(&all);
    assert!(e1.is_empty(), "micro-block convex cliff fillet errors: {e1:?}");
    let b1 = b1.expect("body");
    assert!(ck_check::validate(&b1, 1e-6).is_empty());
    let theta = (0.20_f64).atan2(0.15);
    let seg_area = 0.5 * 0.25 * 0.25 * (theta - theta.sin());
    let exp = (0.5 * 0.10 * 0.20 - seg_area) * 0.40;
    let removed = v0 - vol(&b1);
    assert!((removed - exp).abs() < 2e-3 * exp, "micro-block removed {removed} vs expected {exp}");

    // Concave micro-step: base 0.40 x 0.40 x 0.05 + wall 0.10 x 0.40 x 0.10, R = 0.25.
    let step = vec![
        poly("SB", "front", &[(0., 0.), (0.40, 0.), (0.40, 0.40), (0., 0.40)], &["b0", "b1", "b2", "b3"]),
        ext("B", "SB", "add", 0.05),
        poly("SW", "front", &[(0., 0.), (0.10, 0.), (0.10, 0.40), (0., 0.40)], &["w0", "w1", "w2", "w3"]),
        ext("W", "SW", "add", 0.15),
    ];
    let (s0, se0) = regen_vec(&step);
    assert!(se0.is_empty(), "micro-step base errors: {se0:?}");
    let vs0 = vol(s0.as_ref().unwrap());
    let sed = [("B.C1", "W.S.w1", [0.10, 0.20, 0.05])];
    let mut sall = step.clone();
    sall.push(fil(0.25, true, false, &sed));
    let (s1, se1) = regen_vec(&sall);
    assert!(se1.is_empty(), "micro-step concave cliff fillet errors: {se1:?}");
    let s1 = s1.expect("body");
    assert!(ck_check::validate(&s1, 1e-6).is_empty());
    let added = vol(&s1) - vs0;
    assert!((added - exp).abs() < 2e-3 * exp, "micro-step added {added} vs expected {exp}");
}
