//! Three fillets of different radii meeting at a vertex of three planes: the corner gets the G1 setback patch
//! (ck-ops `blend::corner_patch`, three B-spline pieces `V<k>`, `V<k>b`, `V<k>c`) instead of a mitre. Square, drafted and
//! sloped corners, convex and concave. Checks: no error or warning, valid solid, the patch tangent to the rounds, the faces
//! and itself, volume against a fine-mesh integral (1e-4), between the corners of the smallest and the largest radius, and,
//! for the 30 mm cube with radii 3 / 4 / 5, against OCCT's (tools/blend_reference.json `cube_unequal_corner3`).
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

struct Out {
    body: Option<Body>,
    errors: Vec<String>,
    warnings: Vec<String>,
}

fn run(feats: &[String]) -> Out {
    let doc = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, feats.join(","));
    let part = Part::parse(&doc).unwrap();
    let mut br = Brep::new();
    let r = regen::regen(&part, &RegenOpts::default(), &mut br);
    let f = |v: &Vec<regen::RegenError>| v.iter().map(|e| format!("{}: {} {:?}", e.feature, e.error.code, e.error.params)).collect();
    Out { body: br.body, errors: f(&r.errors), warnings: f(&r.warnings) }
}

fn poly(pts: &[(f64, f64)]) -> String {
    let p: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{}","x":{x},"y":{y}}}"#, i + 1)).collect();
    let n = pts.len();
    let e: Vec<String> = (0..n).map(|i| format!(r#"{{"type":"line","id":"e{}","p1":"p{}","p2":"p{}"}}"#, i + 1, i + 1, (i + 1) % n + 1)).collect();
    format!(r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, p.join(","), e.join(","))
}

fn report(name: &str, feats: Vec<String>) {
    let t = std::time::Instant::now();
    let o = run(&feats);
    let el = t.elapsed().as_secs_f64();
    let (v, iss, nf) = match &o.body {
        Some(b) => (ck_topo::mass::mass_props(b).volume, ck_check::validate(b, 1e-6).iter().map(|i| i.code.to_string()).collect::<Vec<_>>(), b.num_faces()),
        None => (f64::NAN, vec![], 0),
    };
    eprintln!("CASE {name}: {el:.2}s vol {v:.6} faces {nf} issues {iss:?}\n  errors {:?}\n  warnings {:?}", o.errors, o.warnings);
}

fn fil(edges: &[(&str, &str, [f64; 3], f64)]) -> String {
    let e: Vec<String> = edges.iter().map(|(a, b, p, r)| format!(r#"{{"faces":["{a}","{b}"],"at":[{},{},{}],"radius":{r}}}"#, p[0], p[1], p[2])).collect();
    format!(r#"{{"type":"fillet","id":"F3","radius":{},"edges":[{}]}}"#, edges[0].3, e.join(","))
}

/// `CK_PROBE_DOC=<ckpart> CK_PROBE_FEATURE=<id>`: the body before the fillet, the vertices its picked edges meet at
/// (valence, which edges are picked, the faces' kinds and normals), then the fillet alone on subsets.
#[test]
#[ignore]
fn probe_doc() {
    let Ok(path) = std::env::var("CK_PROBE_DOC") else { return };
    let fid = std::env::var("CK_PROBE_FEATURE").unwrap();
    let text = std::fs::read_to_string(path).unwrap();
    let v = ck_json::parse(&text).unwrap();
    let feats: Vec<ck_json::Json> = v.get_arr("features").unwrap().to_vec();
    let k = feats.iter().position(|f| f.get_str("id") == Some(fid.as_str())).unwrap();
    let before: Vec<String> = feats[..k].iter().map(|f| f.to_string()).collect();
    let o = run(&before);
    let b = o.body.unwrap();
    let fil = &feats[k];
    let picks: Vec<(String, String, ck_geom::Vec3)> = fil
        .get_arr("edges")
        .unwrap()
        .iter()
        .map(|e| {
            let a = e.get("at").unwrap().as_vec3().unwrap();
            let fs = e.get_arr("faces").unwrap();
            (fs[0].as_str().unwrap().to_string(), fs[1].as_str().unwrap().to_string(), ck_geom::Vec3::new(a[0], a[1], a[2]))
        })
        .collect();
    let ids: Vec<ck_topo::body::EdgeId> = picks.iter().map(|(a, c, p)| ck_ops::blend::build::find_edge(&b, a, c, *p).expect("edge")).collect();
    let mut verts = vec![];
    for &e in &ids {
        for v in [b.edge(e).v0, b.edge(e).v1] {
            if !verts.contains(&v) {
                verts.push(v);
            }
        }
    }
    for v in verts {
        let inc: Vec<_> = b.edge_ids().filter(|&e| b.edge(e).v0 == v || b.edge(e).v1 == v).collect();
        let p = b.vertex(v).p;
        eprintln!("vertex ({:.4},{:.4},{:.4}) valence {}", p.x, p.y, p.z, inc.len());
        for e in inc {
            let fs: Vec<String> = b.edge_faces(e).iter().map(|&f| format!("{}[{}]", b.face_id_str(f), format!("{:?}", b.face(f).surface).chars().take(12).collect::<String>())).collect();
            let ed = b.edge(e);
            let q = if ed.v0 == v { b.vertex(ed.v1).p } else { b.vertex(ed.v0).p };
            let d = (q - p).normalize();
            eprintln!("   {} {} dir ({:.4},{:.4},{:.4}) len {:.3} {:?}", if ids.contains(&e) { "PICK" } else { "    " }, format!("{:?}", ed.curve).chars().take(8).collect::<String>(), d.x, d.y, d.z, q.dist(p), fs);
        }
    }
    let subsets: Vec<(String, Vec<usize>)> = std::env::var("CK_PROBE_SUBSETS")
        .ok()
        .map(|s| s.split(';').map(|g| {
            let (nm, ix) = g.split_once(' ').unwrap();
            (nm.to_string(), ix.split(',').map(|x| x.parse().unwrap()).collect())
        }).collect())
        .unwrap_or_default();
    for (name, idx) in subsets {
        let mut f = fil.clone();
        let es = fil.get_arr("edges").unwrap();
        f.set("edges", ck_json::Json::Arr(idx.iter().map(|&i| es[i].clone()).collect()));
        let mut all = before.clone();
        all.push(f.to_string());
        report(&format!("subset {name}"), all);
    }
}

/// Volume of a fine mesh of `b` (divergence theorem over the triangles; chord 0.5 micrometre).
fn mesh_volume(b: &Body) -> f64 {
    let (tol, _) = ck_tess::mesh::export_tol(b, None, Some(5e-4)).unwrap();
    let t = ck_tess::mesh::tessellate_with(b, &tol);
    let p = &t.mesh.positions;
    let mut v = 0.0f64;
    for k in 0..p.len() / 9 {
        let q: Vec<[f64; 3]> = (0..3).map(|i| [p[9 * k + 3 * i] as f64, p[9 * k + 3 * i + 1] as f64, p[9 * k + 3 * i + 2] as f64]).collect();
        v += (q[0][0] * (q[1][1] * q[2][2] - q[1][2] * q[2][1]) - q[0][1] * (q[1][0] * q[2][2] - q[1][2] * q[2][0]) + q[0][2] * (q[1][0] * q[2][1] - q[1][1] * q[2][0])) / 6.0;
    }
    v
}

/// Largest normal jump (degrees) across the edges of the faces of `feature` whose role starts with `V`, and how many such faces.
fn patch_g1(b: &Body, feature: &str) -> (f64, usize) {
    let pre = format!("{feature}.V");
    let mut worst = 0.0f64;
    let n = b.face_ids().filter(|&f| b.face_id_str(f).starts_with(&pre)).count();
    for e in b.edge_ids() {
        let fs = b.edge_faces(e);
        if fs.len() != 2 || !fs.iter().any(|&f| b.face_id_str(f).starts_with(&pre)) {
            continue;
        }
        let ed = b.edge(e);
        for k in 1..20 {
            let p = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / 20.0);
            let nn: Vec<ck_geom::Vec3> = fs
                .iter()
                .map(|&f| {
                    let (u, v) = b.face(f).surface.closest_param(p);
                    b.outward_normal(f, u, v).normalize()
                })
                .collect();
            worst = worst.max(nn[0].dot(nn[1]).clamp(-1.0, 1.0).acos().to_degrees());
        }
    }
    (worst, n)
}

/// The checks of the module doc on `feats` (the last feature the fillet `F3` with radii `rs`); `equal(r)` builds the same
/// part with every radius `r`. Returns the volume.
fn check_corner(name: &str, feats: Vec<String>, equal: &dyn Fn(f64) -> Vec<String>, rs: [f64; 3]) -> f64 {
    let o = run(&feats);
    assert!(o.errors.is_empty(), "{name}: {:?}", o.errors);
    assert!(o.warnings.is_empty(), "{name}: {:?}", o.warnings);
    let b = o.body.unwrap();
    let issues: Vec<_> = ck_check::validate(&b, 1e-6).iter().map(|i| i.code).collect();
    assert!(issues.is_empty(), "{name}: {issues:?}");
    let (g1, np) = patch_g1(&b, "F3");
    assert_eq!(np, 3, "{name}: patch faces");
    assert!(g1 < 0.05, "{name}: normals jump {g1} degrees across the patch's edges");
    let v = ck_topo::mass::mass_props(&b).volume;
    let mv = mesh_volume(&b);
    assert!((mv - v).abs() <= 1e-4 * v, "{name}: volume {v} vs fine mesh {mv} ({:.2e})", (mv - v).abs() / v);
    let vol_at = |r: f64| {
        let o = run(&equal(r));
        assert!(o.errors.is_empty(), "{name} r {r}: {:?}", o.errors);
        ck_topo::mass::mass_props(o.body.as_ref().unwrap()).volume
    };
    let (rmin, rmax) = (rs[0].min(rs[1]).min(rs[2]), rs[0].max(rs[1]).max(rs[2]));
    let (lo, hi) = (vol_at(rmax), vol_at(rmin));
    let (lo, hi) = (lo.min(hi), lo.max(hi));
    assert!(v > lo && v < hi, "{name}: volume {v} outside ({lo}, {hi}), the corners of radius {rmax} and {rmin}");
    eprintln!("{name}: volume {v:.6} mesh {mv:.6} ({:.1e}) g1 {g1:.4} deg, bracket ({lo:.4}, {hi:.4})", (mv - v).abs() / v);
    v
}

const TOP: &str = r#"{"kind":"std","id":"top"}"#;

fn cube(rs: [f64; 3]) -> Vec<String> {
    vec![
        format!(r#"{{"type":"sketch","id":"F1","plane":{TOP},"points":[{{"id":"p1","x":0,"y":0}},{{"id":"p2","x":30,"y":0}},{{"id":"p3","x":30,"y":30}},{{"id":"p4","x":0,"y":30}}],"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#),
        r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":30}"#.into(),
        fil(&[("F2.C1", "F2.S.e1", [15.0, 30.0, 0.0], rs[0]), ("F2.C1", "F2.S.e2", [30.0, 30.0, -15.0], rs[1]), ("F2.S.e1", "F2.S.e2", [30.0, 15.0, 0.0], rs[2])]),
    ]
}

#[test]
fn cube_corner_of_three_radii_matches_occt() {
    let v = check_corner("cube 3/4/5", cube([3.0, 4.0, 5.0]), &|r| cube([r; 3]), [3.0, 4.0, 5.0]);
    // OCCT blends this corner with a patch of its own: the two patches differ, the volumes agree to 3e-5
    let occt = 26687.395028594998;
    assert!((v - occt).abs() <= 1e-4 * occt, "volume {v} vs OCCT {occt} ({:.2e})", (v - occt).abs() / occt);
    check_corner("cube 2/2/3", cube([2.0, 2.0, 3.0]), &|r| cube([r; 3]), [2.0, 2.0, 3.0]);
    check_corner("cube 1/3/1.5", cube([1.0, 3.0, 1.5]), &|r| cube([r; 3]), [1.0, 3.0, 1.5]);
}

fn drafted(rs: [f64; 3]) -> Vec<String> {
    let i = 20.0 * 5f64.to_radians().tan();
    vec![
        poly(&[(0.0, 0.0), (40.0, 0.0), (40.0, 30.0), (0.0, 30.0)]),
        r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20,"draft":5}"#.into(),
        fil(&[("F2.C1", "F2.S.e1", [20.0, i, 20.0], rs[0]), ("F2.C1", "F2.S.e2", [40.0 - i, 15.0, 20.0], rs[1]), ("F2.S.e1", "F2.S.e2", [40.0 - i / 2.0, i / 2.0, 10.0], rs[2])]),
    ]
}

fn sloped(rs: [f64; 3]) -> Vec<String> {
    vec![
        poly(&[(0.0, 0.0), (40.0, 0.0), (30.0, 30.0), (0.0, 30.0)]),
        r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20}"#.into(),
        fil(&[("F2.C1", "F2.S.e1", [20.0, 0.0, 20.0], rs[0]), ("F2.C1", "F2.S.e2", [35.0, 15.0, 20.0], rs[1]), ("F2.S.e1", "F2.S.e2", [40.0, 0.0, 10.0], rs[2])]),
    ]
}

#[test]
fn drafted_and_sloped_corners_of_three_radii() {
    check_corner("drafted 2/3/4", drafted([2.0, 3.0, 4.0]), &|r| drafted([r; 3]), [2.0, 3.0, 4.0]);
    check_corner("sloped 2/3/4", sloped([2.0, 3.0, 4.0]), &|r| sloped([r; 3]), [2.0, 3.0, 4.0]);
    check_corner("sloped 4/2/3", sloped([4.0, 2.0, 3.0]), &|r| sloped([r; 3]), [4.0, 2.0, 3.0]);
}

fn pocket(rs: [f64; 3]) -> Vec<String> {
    let rect = |id: &str, plane: &str, x0: f64, y0: f64, x1: f64, y1: f64| {
        format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{{"id":"p1","x":{x0},"y":{y0}}},{{"id":"p2","x":{x1},"y":{y0}}},{{"id":"p3","x":{x1},"y":{y1}}},{{"id":"p4","x":{x0},"y":{y1}}}],"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#)
    };
    vec![
        rect("F1", TOP, 0.0, 0.0, 40.0, 40.0),
        r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20}"#.into(),
        rect("F3", r#"{"kind":"face","id":"F2.C1"}"#, 10.0, 10.0, 30.0, 30.0),
        r#"{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"blind","depth":8}"#.into(),
        fil(&[("F4.C0", "F4.S.e4", [10.0, 12.0, -20.0], rs[0]), ("F4.C0", "F4.S.e1", [20.0, 12.0, -10.0], rs[1]), ("F4.S.e1", "F4.S.e4", [10.0, 16.0, -10.0], rs[2])]),
    ]
}

/// A pocket's inner corner (three concave edges): the patch adds material. OCCT: tools/blend_reference.json `pocket_unequal_concave3`.
#[test]
fn concave_pocket_corner_of_three_radii() {
    let v = check_corner("pocket 1/2/3", pocket([1.0, 2.0, 3.0]), &|r| pocket([r; 3]), [1.0, 2.0, 3.0]);
    let occt = 28835.795414590386;
    assert!((v - occt).abs() <= 1e-4 * occt, "volume {v} vs OCCT {occt} ({:.2e})", (v - occt).abs() / occt);
}
