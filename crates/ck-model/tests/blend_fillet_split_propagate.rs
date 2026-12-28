//! A step's corner (two concave inside edges and the convex rim that ends at them) rounded in separate fillet features with
//! `propagate` (follow tangent edges, the app's default) and without, against one feature of all three edges. A later
//! fillet's tangent chain runs through the end of an earlier round onto the corner's other edges; a fillet after it that
//! picks one of those edges finds it rounded already. Every split, in every order, must give the one-feature corner: the
//! same volume, area and face count, the same kinds of faces, a valid body and a clean display mesh, with no error and
//! no warning. `PROBE=1` prints the table.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

fn rect(id: &str, a: (f64, f64), b: (f64, f64)) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":{},"y":{}}},{{"id":"p2","x":{},"y":{}}},{{"id":"p3","x":{},"y":{}}},{{"id":"p4","x":{},"y":{}}}],"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#,
        a.0, a.1, b.0, a.1, b.0, b.1, a.0, b.1
    )
}

/// The step of `blend_fillet_split_table.rs`: `h` the inside edge along the lower top, `v` the inside edge down its side,
/// `c` the lower block's rim edge ending there.
fn base() -> String {
    format!(
        r#"{},{{"type":"extrude","id":"F3","op":"add","sketch":"F1","end":"blind","depth":10}},{},{{"type":"extrude","id":"F5","op":"add","sketch":"F4","end":"blind","depth":20}}"#,
        rect("F1", (0.0, 0.0), (60.0, 40.0)),
        rect("F4", (20.0, 30.0), (100.0, 80.0))
    )
}

fn pick(c: char) -> &'static str {
    match c {
        'h' => r#"{"faces":["F3.C1","F5.S.e1"],"at":[40,10,-30]}"#,
        'v' => r#"{"faces":["F3.S.e2","F5.S.e1"],"at":[60,5,-30]}"#,
        _ => r#"{"faces":["F3.C1","F3.S.e2"],"at":[60,10,-15]}"#,
    }
}

#[derive(Debug, Clone)]
pub struct Got {
    pub errs: Vec<String>,
    pub warns: Vec<String>,
    pub faces: usize,
    pub volume: f64,
    pub area: f64,
    pub kinds: Vec<String>,
    pub valid: Vec<String>,
    pub mesh: Vec<String>,
    /// The smallest face area and the shortest edge.
    pub small: (f64, f64),
    pub names: Vec<String>,
}

fn kind(b: &Body, f: ck_topo::body::FaceId) -> String {
    format!("{:?}", b.face(f).surface).split([' ', '{', '(']).next().unwrap_or("").to_string()
}

/// The display mesh's faults: triangles whose normal points against the surface's (folded), and degenerate triangles.
fn mesh_faults(b: &Body) -> Vec<String> {
    let t = ck_tess::mesh::tessellate(b);
    let m = &t.mesh;
    let mut out = vec![];
    if !m.failed.is_empty() {
        out.push(format!("failed faces {:?} {:?}", m.failed, m.failed_why));
    }
    if m.positions.len() != 9 * m.num_tris() {
        out.push("unindexed layout expected".into());
        return out;
    }
    let p = |i: usize| ck_geom::Vec3::new(m.positions[3 * i] as f64, m.positions[3 * i + 1] as f64, m.positions[3 * i + 2] as f64);
    let n = |i: usize| ck_geom::Vec3::new(m.normals[3 * i] as f64, m.normals[3 * i + 1] as f64, m.normals[3 * i + 2] as f64);
    let (mut folded, mut degenerate) = (0, 0);
    for k in 0..m.num_tris() {
        let (a, bb, c) = (p(3 * k), p(3 * k + 1), p(3 * k + 2));
        let cross = (bb - a).cross(c - a);
        if cross.len() < 1e-10 {
            degenerate += 1;
            continue;
        }
        let tn = cross.normalize();
        let vn = n(3 * k) + n(3 * k + 1) + n(3 * k + 2);
        if vn.len() > 1e-9 && tn.dot(vn.normalize()) < -0.2 {
            folded += 1;
        }
    }
    if folded > 0 {
        out.push(format!("{folded} folded triangles"));
    }
    if degenerate > 0 {
        out.push(format!("{degenerate} degenerate triangles"));
    }
    let c = ck_tess::mesh::tessellate_check(b).mesh;
    out.extend(ck_check::tessellation::check_mesh_why(b, &c.positions, &c.tri_face, &c.failed, &c.failed_why).into_iter().map(|i| format!("{} {}", i.code, i.detail)));
    out
}

fn build(steps: &[(&str, f64)], extra: &str) -> Got {
    let mut f = String::new();
    for (i, (s, r)) in steps.iter().enumerate() {
        let es: Vec<&str> = s.chars().map(pick).collect();
        f += &format!(r#",{{"type":"fillet","id":"G{}","radius":{r}{extra},"edges":[{}]}}"#, i + 1, es.join(","));
    }
    let doc = format!(r#"{{"format":"ck-part","version":1,"features":[{}{f}]}}"#, base());
    let part = Part::parse(&doc).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    let b = br.body.as_ref().unwrap();
    let mut kinds: Vec<String> = b.face_ids().map(|f| kind(b, f)).collect();
    kinds.sort();
    let mut names: Vec<String> = b.face_ids().map(|f| format!("{} {}", b.face_id_str(f), kind(b, f))).collect();
    names.sort();
    let small_face = b.face_ids().map(|f| ck_topo::mass::face_area(b, f)).fold(f64::INFINITY, f64::min);
    let short_edge = b.edge_ids().filter(|&e| !b.is_seam(e)).map(|e| b.edge_length(e)).fold(f64::INFINITY, f64::min);
    let mp = ck_topo::mass::mass_props(b);
    Got {
        errs: res.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect(),
        warns: res.warnings.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect(),
        faces: b.face_ids().count(),
        volume: mp.volume,
        area: mp.area,
        kinds,
        valid: ck_check::validate_strict(b, 1e-6).into_iter().map(|i| format!("{} {}", i.code, i.detail)).collect(),
        mesh: mesh_faults(b),
        small: (small_face, short_edge),
        names,
    }
}

/// Every ordered split of the letters of `set` into non-empty features (more than one).
fn splits(set: &str) -> Vec<Vec<String>> {
    fn rec(left: Vec<char>, cur: Vec<String>, out: &mut Vec<Vec<String>>) {
        if left.is_empty() {
            if cur.len() > 1 {
                out.push(cur);
            }
            return;
        }
        let n = left.len();
        for mask in 1..(1u32 << n) {
            let pick: String = (0..n).filter(|i| mask & (1 << i) != 0).map(|i| left[i]).collect();
            let rest: Vec<char> = (0..n).filter(|i| mask & (1 << i) == 0).map(|i| left[i]).collect();
            let mut next = cur.clone();
            next.push(pick);
            rec(rest, next, out);
        }
    }
    let mut out = vec![];
    rec(set.chars().collect(), vec![], &mut out);
    out
}

/// How `got` differs from `want` (empty: the same part, cleanly).
fn diff(got: &Got, want: &Got) -> Vec<String> {
    let mut d = vec![];
    if !got.errs.is_empty() {
        d.push(format!("errors {:?}", got.errs));
    }
    if !got.warns.is_empty() {
        d.push(format!("warnings {:?}", got.warns));
    }
    if got.faces != want.faces || got.kinds != want.kinds {
        d.push(format!("{} faces {:?}, one feature {} {:?}", got.faces, got.kinds, want.faces, want.kinds));
    }
    if (got.volume - want.volume).abs() > 1e-6 * want.volume || (got.area - want.area).abs() > 1e-6 * want.area {
        d.push(format!("volume {:.6} area {:.6}, one feature {:.6} {:.6}", got.volume, got.area, want.volume, want.area));
    }
    if got.valid.len() > want.valid.len() {
        d.push(format!("invalid {:?}", got.valid));
    }
    if got.mesh.len() > want.mesh.len() {
        d.push(format!("mesh {:?}", got.mesh));
    }
    if got.small.0 < 0.5 * want.small.0 || got.small.1 < 0.5 * want.small.1 {
        d.push(format!("small face {:.3e} / edge {:.3e}, one feature {:.3e} / {:.3e}", got.small.0, got.small.1, want.small.0, want.small.1));
    }
    d
}

/// The splits of the corner's edges (all three, and with `propagate` every pair: the later fillet's chain takes the third
/// edge) with radius `r0` for the first feature and `r` for the later ones, against one feature of the three edges (each
/// with the radius the split gives it). Returns the rows that differ.
fn table(r0: f64, r: f64, extra: &str) -> Vec<String> {
    table_with(r0, r, extra, true)
}

/// As [`table`]; not `strict` (different radii): a split may also be built otherwise when it says so (a warning or an
/// error), or when one feature of the edges does not build cleanly either (no reference), as long as it says so.
fn table_with(r0: f64, r: f64, extra: &str, strict: bool) -> Vec<String> {
    let mut bad = vec![];
    let sets: &[&str] = if extra.is_empty() { &["chv"] } else { &["chv", "ch", "cv", "hv"] };
    for set in sets {
        for split in splits(set) {
            let steps: Vec<(&str, f64)> = split.iter().enumerate().map(|(i, s)| (s.as_str(), if i == 0 { r0 } else { r })).collect();
            let got = build(&steps, extra);
            // the one feature: the first feature's edges at `r0`, the others at `r` (per-pick radii)
            let mut one = vec![(split[0].as_str(), r0)];
            let rest: String = "chv".chars().filter(|c| !split[0].contains(*c)).collect();
            one.push((rest.as_str(), r));
            let want = build_one(&one, extra);
            let clean = want.errs.is_empty() && want.warns.is_empty() && want.valid.is_empty() && want.mesh.is_empty();
            let said = !got.errs.is_empty() || !got.warns.is_empty();
            let d = if clean { diff(&got, &want) } else { vec![format!("no reference: one feature {:?} {:?}", want.errs, want.warns)] };
            let d = if !strict && said { vec![] } else { d };
            let tag = format!("r{r0}/{r}{extra} {}", split.join(" "));
            if std::env::var("PROBE").is_ok() {
                let what = if d.is_empty() && said { "WARNED".to_string() } else if d.is_empty() { "SAME".to_string() } else { d.join("; ") };
                eprintln!("{tag:40} {} faces {:.6} {:?} {:?} small {:.2e}/{:.2e} | {what}", got.faces, got.volume, got.errs, got.warns, got.small.0, got.small.1);
                if std::env::var("PROBE").as_deref() == Ok("names") {
                    eprintln!("    {:?}", got.names);
                }
            }
            if !d.is_empty() {
                bad.push(format!("{tag}: {}", d.join("; ")));
            }
        }
    }
    bad
}

/// One fillet feature of the edges of `parts`, each part's edges at its radius.
fn build_one(parts: &[(&str, f64)], extra: &str) -> Got {
    let mut es = vec![];
    for (s, r) in parts {
        for c in s.chars() {
            let p = pick(c);
            es.push(format!("{},\"radius\":{r}}}", &p[..p.len() - 1]));
        }
    }
    let f = format!(r#",{{"type":"fillet","id":"G1","radius":{}{extra},"edges":[{}]}}"#, parts[0].1, es.join(","));
    let doc = format!(r#"{{"format":"ck-part","version":1,"features":[{}{f}]}}"#, base());
    let part = Part::parse(&doc).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    let b = br.body.as_ref().unwrap();
    let mut kinds: Vec<String> = b.face_ids().map(|f| kind(b, f)).collect();
    kinds.sort();
    let mp = ck_topo::mass::mass_props(b);
    let small_face = b.face_ids().map(|f| ck_topo::mass::face_area(b, f)).fold(f64::INFINITY, f64::min);
    let short_edge = b.edge_ids().filter(|&e| !b.is_seam(e)).map(|e| b.edge_length(e)).fold(f64::INFINITY, f64::min);
    let got = Got {
        errs: res.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect(),
        warns: res.warnings.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect(),
        faces: b.face_ids().count(),
        volume: mp.volume,
        area: mp.area,
        kinds,
        valid: ck_check::validate_strict(b, 1e-6).into_iter().map(|i| format!("{} {}", i.code, i.detail)).collect(),
        mesh: mesh_faults(b),
        small: (small_face, short_edge),
        names: vec![],
    };
    got
}

#[test]
fn step_corner_splits_with_propagate_r3() {
    let bad = table(3.0, 3.0, r#","propagate":true"#);
    assert!(bad.is_empty(), "{bad:#?}");
}

#[test]
fn step_corner_splits_with_propagate_r1() {
    let bad = table(1.0, 1.0, r#","propagate":true"#);
    assert!(bad.is_empty(), "{bad:#?}");
}

#[test]
fn step_corner_splits_with_propagate_r3_then_r1() {
    let mut bad = table_with(3.0, 1.0, r#","propagate":true"#, false);
    bad.extend(table_with(3.0, 1.0, "", false));
    assert!(bad.is_empty(), "{bad:#?}");
}

#[test]
fn step_corner_splits_without_propagate() {
    let mut bad = table(3.0, 3.0, "");
    bad.extend(table(1.0, 1.0, ""));
    assert!(bad.is_empty(), "{bad:#?}");
}

fn doc(steps: &[&str], extra: &str) -> String {
    let mut f = String::new();
    for (i, s) in steps.iter().enumerate() {
        let es: Vec<&str> = s.chars().map(pick).collect();
        f += &format!(r#",{{"type":"fillet","id":"G{}","radius":3{extra},"edges":[{}]}}"#, i + 1, es.join(","));
    }
    format!(r#"{{"format":"ck-part","version":1,"features":[{}{f}]}}"#, base())
}

/// The face names (with their kinds) of the fillets `ids` after a regen of `json`, and the warnings and errors.
fn names(json: &str, ids: &[&str]) -> (Vec<String>, Vec<String>) {
    let part = Part::parse(json).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    let b = br.body.as_ref().unwrap();
    let mut n: Vec<String> = b.face_ids().map(|f| format!("{} {}", b.face_id_str(f), kind(b, f))).filter(|s| ids.iter().any(|id| s.starts_with(&format!("{id}.")))).collect();
    n.sort();
    let said = res.errors.iter().chain(&res.warnings).map(|e| format!("{}:{}", e.feature, e.error.code)).collect();
    (n, said)
}

/// A fillet whose edges an earlier fillet's tangent chain rounded changes nothing, and the earlier fillets' faces keep
/// the names they have without it (references made while it was the last feature still resolve to the same faces), with
/// another fillet after it too.
#[test]
fn a_fillet_of_edges_a_chain_took_keeps_the_names() {
    let p = r#","propagate":true"#;
    for (two, three) in [(&["v", "c"][..], &["v", "c", "h"][..]), (&["h", "v"], &["h", "v", "c"]), (&["c", "h"], &["c", "h", "v"]), (&["h", "c"], &["h", "c", "v"])] {
        let (a, said_a) = names(&doc(two, p), &["G1", "G2"]);
        let (b, said_b) = names(&doc(three, p), &["G1", "G2"]);
        assert!(said_a.is_empty() && said_b.is_empty(), "{three:?}: {said_a:?} {said_b:?}");
        assert_eq!(a, b, "{three:?}");
        // (G3 made no face)
        let (g3, _) = names(&doc(three, p), &["G3"]);
        assert!(g3.is_empty(), "{three:?}: {g3:?}");
    }
}

/// A regen continued from the cache after any feature of a split with `propagate` builds what a cold regen builds.
#[test]
fn propagate_splits_resumed_from_the_cache() {
    struct Snaps(Vec<(usize, ck_model::features::BrepSnap, regen::RegenResult, Vec<(String, (ck_core::linalg::Vec3, ck_core::linalg::Vec3))>)>);
    impl regen::Checkpoint for Snaps {
        fn after(&mut self, index: usize, _ran: bool, state: &regen::RegenState, exec: &mut dyn regen::FeatureExec) {
            if let Some(s) = exec.save(self.0.last().map(|x| &x.1)) {
                self.0.push((index, s, state.result.clone(), state.axes.clone()));
            }
        }
    }
    let summary = |res: &regen::RegenResult, br: &Brep| {
        let b = br.body.as_ref().unwrap();
        let mut faces: Vec<String> = b.face_ids().map(|f| b.face_id_str(f)).collect();
        faces.sort();
        let said: Vec<String> = res.errors.iter().chain(&res.warnings).map(|w| format!("{}:{}", w.feature, w.error.code)).collect();
        (faces, said, (ck_topo::mass::mass_props(b).volume * 1e6).round())
    };
    for split in [&["v", "c", "h"][..], &["h", "v", "c"], &["c", "v", "h"], &["v", "c"]] {
        let part = Part::parse(&doc(split, r#","propagate":true"#)).unwrap();
        let mut br = Brep::new();
        let mut snaps = Snaps(vec![]);
        let cold = regen::regen_from(&part, &RegenOpts::default(), &mut br, None, Some(&mut snaps));
        let cold = summary(&cold, &br);
        for (index, snap, result, axes) in &snaps.0 {
            let mut br = Brep::new();
            br.load(snap);
            let resume = regen::Resume { next: index + 1, result: result.clone(), axes: axes.clone() };
            let res = regen::regen_from(&part, &RegenOpts::default(), &mut br, Some(resume), None);
            assert_eq!(summary(&res, &br), cold, "{split:?} resumed after feature {index}");
        }
    }
}
