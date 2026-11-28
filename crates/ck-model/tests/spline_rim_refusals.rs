//! Refusals on the rim of an extruded closed spline (six points, 20 mm blind): a size the rim cannot take is `blendTooLarge`
//! with the largest size that builds as `maxSize`; a round profile or chamfer form the spline rim does not build says what is
//! not supported yet, at once.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

const PTS: [(f64, f64); 6] = [(30.0, 0.0), (18.0, 22.0), (-8.0, 26.0), (-30.0, 6.0), (-14.0, -22.0), (12.0, -20.0)];

fn doc(extra: &str) -> String {
    let p: Vec<String> = PTS.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    let ids: Vec<String> = (0..PTS.len()).map(|i| format!(r#""p{i}""#)).collect();
    format!(
        r#"{{"format":"ck-part","version":1,"features":[{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"O","x":0,"y":0,"fixed":true}},{}],"entities":[{{"id":"e1","type":"spline","pts":[{}],"closed":true}}],"constraints":[]}},{{"type":"extrude","op":"add","sketch":"F1","end":"blind","depth":20,"id":"F2"}}{extra}]}}"#,
        p.join(","),
        ids.join(",")
    )
}

fn regen_doc(d: &str) -> (Option<Body>, Vec<regen::RegenError>) {
    let part = Part::parse(d).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    (br.body, res.errors)
}

/// The refusal of `head` (the blend feature's fields) on the rim of the cap `F2.C0`: (code, params as `key=value` strings), and the ms it took.
fn refusal(head: &str) -> (String, Vec<String>, u128) {
    let b = regen_doc(&doc("")).0.unwrap();
    let cap = b.find_face("F2.C0").unwrap();
    let mut picks = vec![];
    for e in b.edge_ids() {
        let fs = b.edge_faces(e);
        if fs.len() == 2 && fs.contains(&cap) {
            let p = b.vertex(b.edge(e).v0).p;
            picks.push(format!(r#"{{"faces":["{}","{}"],"at":[{:.9},{:.9},{:.9}]}}"#, b.face_id_str(fs[0]), b.face_id_str(fs[1]), p.x, p.y, p.z));
        }
    }
    let extra = format!(r#",{{{head},"id":"F3","edges":[{}]}}"#, picks.join(","));
    let t = std::time::Instant::now();
    let (_, errs) = regen_doc(&doc(&extra));
    let ms = t.elapsed().as_millis();
    assert_eq!(errs.len(), 1, "{head}: {errs:?}");
    let e = &errs[0].error;
    (e.code.to_string(), e.params.iter().map(|(k, v)| format!("{k}={v:?}")).collect(), ms)
}

/// The `value` of the `maxSize` param (`maxSize=Obj([("param", ..), ("value", Num(v)), ..])`) and its `param`.
fn max_size(p: &[String]) -> (String, f64) {
    let m = get(p, "maxSize");
    let after = |key: &str| m.split(key).nth(1).unwrap_or_else(|| panic!("{key} in {m}")).to_string();
    let param = after("Str(\"").split('"').next().unwrap().to_string();
    let v: f64 = after("Num(").split(')').next().unwrap().parse().unwrap();
    (param, v)
}

/// Whether the blend `head` (fields of the feature) builds on the rim of `F2.C0` without an error.
fn builds(head: &str) -> bool {
    let b = regen_doc(&doc("")).0.unwrap();
    let cap = b.find_face("F2.C0").unwrap();
    let picks: Vec<String> = b
        .edge_ids()
        .filter(|&e| b.edge_faces(e).len() == 2 && b.edge_faces(e).contains(&cap))
        .map(|e| {
            let (fs, p) = (b.edge_faces(e), b.vertex(b.edge(e).v0).p);
            format!(r#"{{"faces":["{}","{}"],"at":[{:.9},{:.9},{:.9}]}}"#, b.face_id_str(fs[0]), b.face_id_str(fs[1]), p.x, p.y, p.z)
        })
        .collect();
    regen_doc(&doc(&format!(r#",{{{head},"id":"F3","edges":[{}]}}"#, picks.join(",")))).1.is_empty()
}

fn get<'a>(p: &'a [String], k: &str) -> &'a str {
    p.iter().find(|s| s.starts_with(&format!("{k}="))).unwrap_or_else(|| panic!("no {k} in {p:?}"))
}

#[test]
fn a_round_larger_than_the_wall_is_too_large_with_the_largest_size() {
    let (code, p, _) = refusal(r#""type":"fillet","radius":30"#);
    assert_eq!(code, "blendTooLarge");
    assert!(get(&p, "detail").contains("is larger than this rim allows"), "{p:?}");
    assert!(p.iter().any(|s| s.starts_with("hint=")), "{p:?}");
    let (param, v) = max_size(&p);
    assert_eq!(param, "radius");
    assert!(v > 5.0 && v < 20.0, "{v}");
    assert!(builds(&format!(r#""type":"fillet","radius":{v}"#)), "the named size {v} does not build");
    assert!(!p.iter().any(|s| s.starts_with("rim")), "marker params leak: {p:?}");
}

#[test]
fn a_chamfer_larger_than_the_wall_is_too_large_with_the_largest_distance() {
    let (code, p, _) = refusal(r#""type":"chamfer","chamferType":"equal","distance":25"#);
    assert_eq!(code, "blendTooLarge");
    let (param, v) = max_size(&p);
    assert_eq!(param, "distance");
    assert!(v > 5.0 && v < 20.0, "{v}");
    assert!(builds(&format!(r#""type":"chamfer","chamferType":"equal","distance":{v}"#)), "the named size {v} does not build");
}

#[test]
fn two_distance_and_angle_chamfers_build_on_the_spline_rim() {
    for head in [
        r#""type":"chamfer","chamferType":"distances","distance":2,"distance2":1"#,
        r#""type":"chamfer","chamferType":"distances","distance":1,"distance2":2"#,
        r#""type":"chamfer","chamferType":"angle","distance":2,"angle":30"#,
        r#""type":"chamfer","chamferType":"angle","distance":2,"angle":60"#,
    ] {
        assert!(builds(head), "{head}");
    }
}

/// A wall leg longer than the wall is refused by name (a size refusal), at once.
#[test]
fn a_two_distance_chamfer_longer_than_the_wall_is_refused_by_name() {
    let (code, p, ms) = refusal(r#""type":"chamfer","chamferType":"distances","distance":2,"distance2":25"#);
    assert!(code == "blendTooLarge" || code == "blendUnsupported", "{code} {p:?}");
    assert!(get(&p, "detail").contains("wall") || get(&p, "detail").contains("larger"), "{p:?}");
    assert!(ms < 5000, "{ms} ms");
}

/// A conic, chordal or curvature-continuous (G2) round on the spline rim is refused by name, fast (it was seen sitting on "Checking").
#[test]
fn round_profiles_on_a_spline_rim_are_refused_by_name_and_fast() {
    for (prof, what) in [(r#""profile":"conic","rho":0.5"#, "a conic round"), (r#""profile":"chord""#, "a chordal round"), (r#""profile":"curvature","shape":0.5"#, "a curvature-continuous (G2) round")] {
        for r in [3.0, 10.0] {
            let (code, p, ms) = refusal(&format!(r#""type":"fillet","radius":{r},{prof}"#));
            assert_eq!(code, "blendUnsupported", "{prof}");
            // The wording belongs to the support table (blend_options.rs: "Not available on spline edges yet."); what this test pins
            // is the meaning: it names the spline edge, it points at the circular round, and it answers at once.
            let detail = get(&p, "detail");
            assert!(detail.contains("spline"), "{what}: {p:?}");
            assert!(get(&p, "hint").contains("circular"), "{what}: {p:?}");
            assert!(ms < 2000, "{prof} r{r}: {ms} ms");
        }
    }
}

// ---- a chamfer over a bend tighter than its distance (blend limits corpus: 4-spline/tightbend-s40/H10/ch-top-eq/0.9L)

fn tight_bend_doc(extra: &str) -> String {
    let n = 28;
    let s = 40.0f64;
    let pts: Vec<(f64, f64)> = (0..n)
        .map(|i| {
            let t = std::f64::consts::TAU * i as f64 / n as f64;
            (s * 0.5 * t.cos(), s * 0.3 * t.sin() - 1.1 * s * 0.3 * (-((t.cos() / 0.22).powi(2))).exp() * t.sin().max(0.0))
        })
        .collect();
    let p: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x:.6},"y":{y:.6}}}"#)).collect();
    let ids: Vec<String> = (0..n).map(|i| format!(r#""p{i}""#)).collect();
    format!(
        r#"{{"format":"ck-part","version":1,"features":[{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"O","x":0,"y":0,"fixed":true}},{}],"entities":[{{"id":"e1","type":"spline","pts":[{}],"closed":true}}],"constraints":[]}},{{"type":"extrude","op":"add","sketch":"F1","end":"blind","depth":10,"id":"F2"}}{extra}]}}"#,
        p.join(","),
        ids.join(",")
    )
}

/// Regen of the tight-bend part with a chamfer of `d` on the rim of `cap`: the errors, the validate issues and the display mesh issues.
fn tight_bend_chamfer(d: f64, cap: &str) -> (Vec<regen::RegenError>, usize, Vec<String>) {
    let b = regen_doc(&tight_bend_doc("")).0.unwrap();
    let f = b.find_face(cap).unwrap();
    let picks: Vec<String> = b
        .edge_ids()
        .filter(|&e| b.edge_faces(e).len() == 2 && b.edge_faces(e).contains(&f))
        .map(|e| {
            let (fs, p) = (b.edge_faces(e), b.vertex(b.edge(e).v0).p);
            format!(r#"{{"faces":["{}","{}"],"at":[{:.9},{:.9},{:.9}]}}"#, b.face_id_str(fs[0]), b.face_id_str(fs[1]), p.x, p.y, p.z)
        })
        .collect();
    let (out, errs) = regen_doc(&tight_bend_doc(&format!(r#",{{"type":"chamfer","chamferType":"equal","distance":{d},"id":"F3","edges":[{}]}}"#, picks.join(","))));
    let b = out.unwrap();
    let valid = ck_check::validate(&b, 1e-6).len();
    let m = ck_tess::mesh::tessellate(&b).mesh;
    let mesh = ck_check::tessellation::check_mesh(&b, &m.positions, &m.tri_face, &m.failed).into_iter().map(|i| i.detail).collect();
    (errs, valid, mesh)
}

/// The tightest convex bend of this rim has a radius of about 3.1. Chamfers over that bend (3.2 to 4.3, both caps) build, validate and
/// mesh closed: the trimmed swallowtail leaves slivers a few 1e-4 wide, which are no open edges (the corpus case ch-top-eq/0.9L was 3.6).
#[test]
fn a_chamfer_over_a_tight_bend_builds_and_meshes_closed() {
    for cap in ["F2.C0", "F2.C1"] {
        for d in [3.0, 3.2, 3.6, 4.0] {
            let (errs, valid, mesh) = tight_bend_chamfer(d, cap);
            assert!(errs.is_empty() && valid == 0 && mesh.is_empty(), "{cap} {d}: {errs:?} {valid} {mesh:?}");
        }
    }
}

/// A round of 9 on a teardrop whose tip bends with a radius of 0.043 is not "almost exactly the radius of the tightest bend": it is
/// larger than the rim allows, and says so with the bend's radius.
#[test]
fn a_size_far_above_the_tightest_bend_is_not_called_almost_exactly_that_radius() {
    let n = 16;
    let pts: Vec<(f64, f64)> = (0..n)
        .map(|i| {
            let t = std::f64::consts::TAU * i as f64 / n as f64;
            (60.0 * 0.5 * t.cos(), 60.0 * 0.32 * t.sin() * ((1.0 - t.cos()) / 2.0 + 0.04))
        })
        .collect();
    let p: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x:.6},"y":{y:.6}}}"#)).collect();
    let ids: Vec<String> = (0..n).map(|i| format!(r#""p{i}""#)).collect();
    let doc = |extra: &str| {
        format!(
            r#"{{"format":"ck-part","version":1,"features":[{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"O","x":0,"y":0,"fixed":true}},{}],"entities":[{{"id":"e1","type":"spline","pts":[{}],"closed":true}}],"constraints":[]}},{{"type":"extrude","op":"add","sketch":"F1","end":"blind","depth":10,"id":"F2"}}{extra}]}}"#,
            p.join(","),
            ids.join(",")
        )
    };
    let b = regen_doc(&doc("")).0.unwrap();
    let picks: Vec<String> = ["F2.C0", "F2.C1"]
        .iter()
        .flat_map(|c| {
            let f = b.find_face(c).unwrap();
            b.edge_ids()
                .filter(|&e| b.edge_faces(e).len() == 2 && b.edge_faces(e).contains(&f))
                .map(|e| {
                    let (fs, q) = (b.edge_faces(e), b.vertex(b.edge(e).v0).p);
                    format!(r#"{{"faces":["{}","{}"],"at":[{:.9},{:.9},{:.9}]}}"#, b.face_id_str(fs[0]), b.face_id_str(fs[1]), q.x, q.y, q.z)
                })
                .collect::<Vec<_>>()
        })
        .collect();
    let (_, errs) = regen_doc(&doc(&format!(r#",{{"type":"fillet","radius":9,"id":"F3","edges":[{}]}}"#, picks.join(","))));
    assert_eq!(errs.len(), 1, "{errs:?}");
    let detail = errs[0].error.params.iter().find(|(k, _)| k == "detail").map(|(_, v)| format!("{v:?}")).unwrap_or_default();
    assert!(!detail.contains("almost exactly"), "{detail}");
    assert!(detail.contains("larger than this rim allows"), "{detail}");
}
