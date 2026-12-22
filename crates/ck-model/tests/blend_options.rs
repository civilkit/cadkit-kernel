//! `blendOptions`: which Fillet / Chamfer options the builders take for picked edges (ck-model `features::blend_options`).
//! (a) the table for representative picks; (b) the table cross-checked against real builds of every option on the same picks, the
//! guard against the table and the builders drifting apart. A build that works must never be called unsupported; an option the
//! table allows that the build refuses is only accepted where it is listed in `CONSERVATIVE` with the reason.
use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::{Body, EdgeId};

const RECT: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":40,"y":0},{"id":"p3","x":40,"y":20},{"id":"p4","x":0,"y":20}],"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]}"#;
const CYL: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"c1","c":"c","r":15}],"constraints":[]}"#;
const D: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":0,"y":10},{"id":"p3","x":0,"y":-10},{"id":"p4","x":25,"y":-10},{"id":"p5","x":25,"y":10}],"entities":[{"type":"arc","id":"e2","c":"p1","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p5"},{"type":"line","id":"e5","p1":"p5","p2":"p2"}],"constraints":[]}"#;

fn spline() -> String {
    let n = 14;
    let pts: Vec<(f64, f64)> = (0..n).map(|i| { let t = std::f64::consts::TAU * i as f64 / n as f64; (30.0 * t.cos(), 20.0 * t.sin()) }).collect();
    let p: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x:.6},"y":{y:.6}}}"#)).collect();
    let ids: Vec<String> = (0..n).map(|i| format!(r#""p{i}""#)).collect();
    format!(r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{{"id":"e1","type":"spline","pts":[{}],"closed":true}}],"constraints":[]}}"#, p.join(","), ids.join(","))
}

fn extrude() -> String {
    r#"{"type":"extrude","op":"add","sketch":"F1","end":"blind","depth":30,"id":"F2"}"#.into()
}

fn regen_doc(feats: &[String]) -> (Option<Body>, Vec<String>) {
    let doc = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, feats.join(","));
    let part = Part::parse(&doc).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    (br.body, res.errors.iter().map(|e| e.error.code.clone()).collect())
}

fn pick(b: &Body, e: EdgeId) -> String {
    let fs = b.edge_faces(e);
    let ed = b.edge(e);
    let p = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
    format!(r#"{{"faces":["{}","{}"],"at":[{:.9},{:.9},{:.9}]}}"#, b.face_id_str(fs[0]), b.face_id_str(fs[1]), p.x, p.y, p.z)
}

fn cap_edges(b: &Body, cap: &str) -> Vec<EdgeId> {
    let f = b.find_face(cap).unwrap();
    b.edge_ids().filter(|&e| b.edge_faces(e).len() == 2 && b.edge_faces(e).contains(&f)).collect()
}

fn share_vertex(b: &Body, e: EdgeId, g: EdgeId) -> bool {
    let (x, y) = (b.edge(e), b.edge(g));
    [x.v0, x.v1].iter().any(|v| *v == y.v0 || *v == y.v1)
}

/// The reply of the query for `picks`.
fn query(b: &Body, picks: &[String]) -> Json {
    let msg = ck_json::parse(&format!(r#"{{"type":"blendOptions","tag":"t","picks":[{}]}}"#, picks.join(","))).unwrap();
    ck_model::features::blend_options::reply(b, &msg).unwrap()
}

fn ok(r: &Json, group: &str, key: &str) -> bool {
    r.get(group).unwrap().get(key).unwrap().get("ok") == Some(&Json::Bool(true))
}

fn reason(r: &Json, group: &str, key: &str) -> String {
    r.get(group).unwrap().get(key).unwrap().get_str("reason").unwrap_or("").to_string()
}

struct Case {
    name: &'static str,
    feats: Vec<String>,
    picks: Vec<String>,
    body: Body,
}

fn cases() -> Vec<Case> {
    let mut out = vec![];
    for (name, sk) in [("box", RECT.to_string()), ("cyl", CYL.to_string()), ("spline", spline()), ("D", D.to_string())] {
        let feats = vec![sk, extrude()];
        let (b, e) = regen_doc(&feats);
        let b = b.unwrap();
        assert!(e.is_empty(), "{name}: {e:?}");
        let rim = cap_edges(&b, "F2.C1");
        let mut sets: Vec<(&'static str, Vec<String>)> = vec![];
        let all: Vec<String> = rim.iter().map(|&e| pick(&b, e)).collect();
        match name {
            "box" => {
                sets.push(("box/single", vec![pick(&b, rim[0])]));
                sets.push(("box/ring4", all));
                // two edges that share no vertex: a top edge and the opposite bottom edge
                // (one that lies on none of its faces: the bottom edge of the same wall would make a strip for a full round)
                let far = cap_edges(&b, "F2.C0").into_iter().find(|&g| b.edge_faces(g).iter().all(|f| !b.edge_faces(rim[0]).contains(f))).unwrap();
                assert!(!share_vertex(&b, far, rim[0]));
                sets.push(("box/far", vec![pick(&b, rim[0]), pick(&b, far)]));
                // the two long edges of the top face, a strip with a flat face between them
                let long: Vec<EdgeId> = rim.iter().copied().filter(|&e| b.edge_length(e) > 30.0).collect();
                sets.push(("box/strip", long.iter().map(|&e| pick(&b, e)).collect()));
            }
            "cyl" => sets.push(("cyl/rim", all)),
            "spline" => sets.push(("spline/rim", all)),
            _ => {
                sets.push(("D/rim", all));
                let arc = rim.iter().copied().find(|&e| matches!(b.edge(e).curve, ck_geom::curve::Curve::Circle { .. })).unwrap();
                sets.push(("D/arc", vec![pick(&b, arc)]));
            }
        }
        for (n, picks) in sets {
            out.push(Case { name: n, feats: feats.clone(), picks, body: b.clone() });
        }
    }
    out
}

#[test]
fn table_for_representative_picks() {
    let cs = cases();
    let get = |n: &str| cs.iter().find(|c| c.name == n).unwrap();
    let all_fillet = ["circular", "conic", "chordal", "curvature", "variableRadius"];
    let r = query(&get("box/single").body, &get("box/single").picks);
    assert_eq!(r.get("adjacent"), Some(&Json::Bool(false)));
    for k in all_fillet {
        assert!(ok(&r, "fillet", k), "box single {k}");
    }
    assert!(!ok(&r, "fillet", "fullRound"));
    for k in ["equal", "distances", "angle", "variable"] {
        assert!(ok(&r, "chamfer", k), "box single {k}");
    }

    // four adjacent edges: conic and curvature need edges that are not next to each other
    let r = query(&get("box/ring4").body, &get("box/ring4").picks);
    assert_eq!(r.get("adjacent"), Some(&Json::Bool(true)));
    assert!(ok(&r, "fillet", "circular") && ok(&r, "fillet", "chordal"));
    assert!(!ok(&r, "fillet", "conic") && !ok(&r, "fillet", "curvature"));
    assert_eq!(reason(&r, "fillet", "conic"), "Conic needs a single edge or edges that are not next to each other.");

    // an edge and a far one: no two share a vertex, everything but a full round is open
    let r = query(&get("box/far").body, &get("box/far").picks);
    assert_eq!(r.get("adjacent"), Some(&Json::Bool(false)));
    assert!(ok(&r, "fillet", "conic") && ok(&r, "fillet", "curvature") && !ok(&r, "fillet", "fullRound"));

    // the strip between two parallel edges of one flat face: a full round, with the faces to give
    let r = query(&get("box/strip").body, &get("box/strip").picks);
    assert!(ok(&r, "fillet", "fullRound"), "{}", ck_json::to_string(&r));
    assert_eq!(r.get("fillet").unwrap().get("fullRound").unwrap().get_str("center"), Some("F2.C1"));

    // a cylinder rim: a circle, one edge
    let r = query(&get("cyl/rim").body, &get("cyl/rim").picks);
    assert_eq!(r.get("edgeKinds").unwrap().get_f64("circle"), Some(1.0));
    assert!(ok(&r, "fillet", "conic") && ok(&r, "chamfer", "angle"));
    assert!(!ok(&r, "fillet", "variableRadius") && !ok(&r, "chamfer", "variable"));
    assert_eq!(reason(&r, "fillet", "variableRadius"), "Variable radius needs straight edges between two flat faces.");

    // a closed spline rim: the circular round and the chamfers with two legs
    let r = query(&get("spline/rim").body, &get("spline/rim").picks);
    assert_eq!(r.get("closedSmoothRing"), Some(&Json::Bool(true)));
    assert!(r.get("edgeKinds").unwrap().get_f64("spline").unwrap() >= 2.0);
    for k in ["conic", "chordal", "curvature", "variableRadius", "fullRound"] {
        assert!(!ok(&r, "fillet", k), "spline {k}");
    }
    assert!(ok(&r, "fillet", "circular") && ok(&r, "chamfer", "equal"));
    // the two-distance and the distance-and-angle chamfers are built on this rim (spline_rim.rs); the variable chamfer is not
    assert!(ok(&r, "chamfer", "distances") && ok(&r, "chamfer", "angle"));
    assert!(!ok(&r, "chamfer", "variable"), "spline variable");
    assert_eq!(reason(&r, "chamfer", "variable"), "Variable chamfer is not available on spline edges yet.");

    // a D rim: lines and an arc in a tangent chain
    let r = query(&get("D/rim").body, &get("D/rim").picks);
    assert_eq!(r.get("adjacent"), Some(&Json::Bool(true)));
    assert!(!ok(&r, "fillet", "conic") && ok(&r, "fillet", "chordal") && !ok(&r, "fillet", "variableRadius"));
    assert!(ok(&r, "chamfer", "distances"));
    // `kind` keeps one group
    let msg = ck_json::parse(&format!(r#"{{"kind":"chamfer","picks":[{}]}}"#, get("D/arc").picks.join(","))).unwrap();
    let r = ck_model::features::blend_options::reply(&get("D/arc").body, &msg).unwrap();
    assert!(r.get("fillet").is_none() && r.get("chamfer").is_some());
}

/// Options the table leaves open that the build refuses, each for a reason that depends on the data and not on the kind of edge:
/// the table says "no structural reason against it", not "it will build".
const CONSERVATIVE: &[(&str, &str, &str)] = &[
    // variable sizes of adjacent edges must agree at the shared vertex; the test's [1.5 .. 1] pairs do not
    ("box/ring4", "fillet.variableRadius", "radius mismatch at a shared vertex"),
    ("box/ring4", "chamfer.variable", "distance mismatch at a shared vertex"),
    // a distances / angle chamfer of picks whose faces come in different orders (top edge and the opposite bottom edge)
    ("box/far", "chamfer.distances", "mixed face order"),
    ("box/far", "chamfer.angle", "mixed face order"),
];

fn feature(opt: &str, picks: &str, full: &Option<[String; 3]>) -> String {
    match opt {
        "fillet.circular" => format!(r#"{{"type":"fillet","id":"F3","radius":1,"edges":[{picks}]}}"#),
        "fillet.conic" => format!(r#"{{"type":"fillet","id":"F3","radius":1,"profile":"conic","edges":[{picks}]}}"#),
        "fillet.chordal" => format!(r#"{{"type":"fillet","id":"F3","radius":1,"profile":"chord","edges":[{picks}]}}"#),
        "fillet.curvature" => format!(r#"{{"type":"fillet","id":"F3","radius":1,"profile":"curvature","edges":[{picks}]}}"#),
        "fillet.variableRadius" => format!(r#"{{"type":"fillet","id":"F3","filletType":"variable","radii":[1.5,1],"edges":[{picks}]}}"#),
        "fillet.fullRound" => {
            let f = full.as_ref().unwrap();
            format!(r#"{{"type":"fillet","id":"F3","filletType":"fullRound","side1":"{}","center":"{}","side2":"{}"}}"#, f[0], f[1], f[2])
        }
        "chamfer.equal" => format!(r#"{{"type":"chamfer","id":"F3","distance":1,"edges":[{picks}]}}"#),
        "chamfer.distances" => format!(r#"{{"type":"chamfer","id":"F3","chamferType":"distances","distance":1,"distance2":1.5,"edges":[{picks}]}}"#),
        "chamfer.angle" => format!(r#"{{"type":"chamfer","id":"F3","chamferType":"angle","distance":1,"angle":40,"edges":[{picks}]}}"#),
        "chamfer.variable" => format!(r#"{{"type":"chamfer","id":"F3","chamferType":"variable","startDistance":1.5,"endDistance":1,"edges":[{picks}]}}"#),
        _ => unreachable!(),
    }
}

/// The most effort (curve and surface evaluations plus polled work, `ck_core::budget`) one combination's build may take: a
/// deterministic bound in place of the 5 s it had, which measured the load of the test machine as much as the build (a box
/// round of four edges took 6.2 s on a busy box). Measured: the most is the box's four top edges, chordal 7.3e6 and circular
/// 6.9e6 (0.9 s alone), then the D's rim 4.2e6; the rest under 1e6. The limit leaves about 4x that; a pathological build (the
/// 8 to 25 s spline refusals) costs tens of times more.
const MAX_EFFORT: u64 = 30_000_000;
/// Only a hang guard: the effort above is the real bound.
const HANG_SECS: f64 = 60.0;

/// The deterministic effort of this thread so far (see [`MAX_EFFORT`]).
fn effort() -> u64 {
    ck_core::budget::work() + ck_core::budget::evals()
}

#[test]
fn table_agrees_with_real_builds() {
    let mut checked = 0;
    let mut slow: Vec<String> = vec![];
    let mut most = (0u64, String::new());
    for c in cases() {
        let r = query(&c.body, &c.picks);
        let full = r.get("fillet").and_then(|f| f.get("fullRound")).filter(|f| f.get("ok") == Some(&Json::Bool(true))).map(|f| {
            [f.get_str("side1").unwrap().to_string(), f.get_str("center").unwrap().to_string(), f.get_str("side2").unwrap().to_string()]
        });
        let picks = c.picks.join(",");
        for opt in ["fillet.circular", "fillet.conic", "fillet.chordal", "fillet.curvature", "fillet.variableRadius", "fillet.fullRound", "chamfer.equal", "chamfer.distances", "chamfer.angle", "chamfer.variable"] {
            let (g, k) = opt.split_once('.').unwrap();
            let table_ok = ok(&r, g, k);
            // a full round is asked for with faces: only where the table names them
            if opt == "fillet.fullRound" && !table_ok {
                continue;
            }
            let mut feats = c.feats.clone();
            feats.push(feature(opt, &picks, &full));
            let t = std::time::Instant::now();
            let e0 = effort();
            let (b, errs) = regen_doc(&feats);
            let spent = effort() - e0;
            let secs = t.elapsed().as_secs_f64();
            let built = errs.is_empty() && b.is_some_and(|b| ck_check::validate(&b, 1e-6).is_empty());
            let tag = format!("{} {opt}", c.name);
            eprintln!("{tag}: effort {spent}, {secs:.2}s");
            if spent > most.0 {
                most = (spent, tag.clone());
            }
            if spent > MAX_EFFORT || secs > HANG_SECS {
                slow.push(format!("{tag}: effort {spent}, {secs:.1}s"));
            }
            assert!(!built || table_ok, "{tag}: builds, but the table says unsupported ({})", reason(&r, g, k));
            if table_ok && !built {
                assert!(CONSERVATIVE.iter().any(|(n, o, _)| *n == c.name && *o == opt), "{tag}: the table allows it but the build is refused: {errs:?}");
            }
            checked += 1;
        }
    }
    assert!(checked >= 40, "{checked} combinations checked");
    eprintln!("most effort: {} ({}), limit {MAX_EFFORT}", most.0, most.1);
    assert!(slow.is_empty(), "slow combinations (effort limit {MAX_EFFORT}, hang guard {HANG_SECS} s): {slow:?}");
}

/// The coordinator's slow case: ONE closed spline through six points, extruded, ONE of its two top-rim edges picked, conic /
/// chord / curvature round. The ring's edges are B-spline edges, the table says so and refuses at once (it used to build for
/// 8 to 25 s and end in "no blend face"). The variable round says "variable radius", not "variable chamfer".
#[test]
fn single_edge_of_a_smooth_spline_ring() {
    let pts = [(30.0, 0.0), (18.0, 22.0), (-8.0, 26.0), (-30.0, 6.0), (-14.0, -22.0), (12.0, -20.0)];
    let p: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    let ids: Vec<String> = (0..pts.len()).map(|i| format!(r#""p{i}""#)).collect();
    let sk = format!(r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{{"id":"e1","type":"spline","pts":[{}],"closed":true}}],"constraints":[]}}"#, p.join(","), ids.join(","));
    let ex = r#"{"type":"extrude","op":"add","sketch":"F1","end":"blind","depth":20,"id":"F2"}"#.to_string();
    let base = vec![sk, ex];
    let (b, e) = regen_doc(&base);
    let b = b.unwrap();
    assert!(e.is_empty(), "{e:?}");
    let rim = cap_edges(&b, "F2.C1");
    let one = vec![pick(&b, rim[0])];
    let r = query(&b, &one);
    assert_eq!(r.get("edgeKinds").unwrap().get_f64("spline"), Some(1.0), "{}", ck_json::to_string(&r));
    for k in ["conic", "chordal", "curvature"] {
        assert!(!ok(&r, "fillet", k), "{k}");
    }
    assert_eq!(reason(&r, "fillet", "variableRadius"), "Variable radius is not available on spline edges yet.");
    for (name, f) in [
        ("conic", r#""profile":"conic","rho":0.5"#),
        ("chord", r#""profile":"chord""#),
        ("curvature", r#""profile":"curvature","shape":0.5"#),
        ("variable", r#""filletType":"variable","radii":[4,1]"#),
    ] {
        let mut feats = base.clone();
        feats.push(format!(r#"{{"type":"fillet","id":"F3","radius":2,{f},"edges":[{}]}}"#, one[0]));
        let t = std::time::Instant::now();
        let (_, errs) = regen_doc(&feats);
        let secs = t.elapsed().as_secs_f64();
        println!("SINGLE {name}: {secs:.2}s {errs:?}");
        assert_eq!(errs, vec!["blendUnsupported".to_string()], "{name}");
        assert!(secs < 2.0, "{name}: {secs}s");
    }
}
