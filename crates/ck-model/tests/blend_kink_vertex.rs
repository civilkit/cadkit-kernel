//! Two rounded edges that meet at a kink at a 4-valent vertex whose two other edges are not rounded: a box's vertical
//! corner edge running into the slanted edge where two chamfer faces of its top meet (the corner of a drafted base with a
//! sloped top, NIST FTC 07 Fillet1).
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

const SQ: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":40,"y":0},{"id":"p3","x":40,"y":40},{"id":"p4","x":0,"y":40}],"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]}"#;

/// Box 40 x 40 x 20 with a frustum on top (the same square drafted `draft` degrees in, 10 high); `picks` of the corner at
/// (40, 0): the vertical box edge (0) and the frustum's slanted edge above it (1).
fn part(r: f64, draft: f64, picks: &[usize]) -> Vec<String> {
    part_with(r, draft, picks, 0.0, 10.0, true)
}

/// [`part`] with the base's own draft, the frustum's height and whether it flares out (`out`) or tapers in.
fn part_with(r: f64, draft: f64, picks: &[usize], base_draft: f64, hgt: f64, out: bool) -> Vec<String> {
    let ib = 20.0 * base_draft.to_radians().tan();
    let i = if out { ib - hgt * draft.to_radians().tan() } else { ib + hgt * draft.to_radians().tan() };
    let all = [
        format!(r#"{{"faces":["F2.S.e1","F2.S.e2"],"at":[{},{},10]}}"#, 40.0 - ib / 2.0, ib / 2.0),
        format!(r#"{{"faces":["F4.S.e1","F4.S.e2"],"at":[{},{},{}]}}"#, 40.0 - (ib + i) / 2.0, (ib + i) / 2.0, 20.0 + hgt / 2.0),
    ];
    let mut f = vec![
        SQ.to_string(),
        format!(r#"{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20,"draft":{base_draft}}}"#),
        r#"{"type":"plane","id":"F6","mode":"offset","base":{"kind":"std","id":"front"},"offset":20}"#.to_string(),
        {
            let (a, b) = (ib, 40.0 - ib);
            SQ.replace(r#""id":"F1","plane":{"kind":"std","id":"front"}"#, r#""id":"F3","plane":{"kind":"feature","id":"F6"}"#)
                .replace(r#""x":0,"y":0"#, &format!(r#""x":{a},"y":{a}"#))
                .replace(r#""x":40,"y":0"#, &format!(r#""x":{b},"y":{a}"#))
                .replace(r#""x":40,"y":40"#, &format!(r#""x":{b},"y":{b}"#))
                .replace(r#""x":0,"y":40"#, &format!(r#""x":{a},"y":{b}"#))
        },
        format!(r#"{{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"blind","depth":{hgt},"draft":{draft},"draftOut":{out}}}"#),
    ];
    if !picks.is_empty() {
        let e: Vec<String> = picks.iter().map(|&k| all[k].clone()).collect();
        f.push(format!(r#"{{"type":"fillet","id":"F5","radius":{r},"edges":[{}]}}"#, e.join(",")));
    }
    f
}

/// The round of the slanted edge alone, and with the vertical edge below it: before, the tool of the slanted edge ran on
/// past the vertex into the box under the flare (the extent check refused it); now such ends stop flush (a retry).
#[test]
fn round_into_a_flared_top_ends_flush_at_the_kink() {
    let base = run(&part(3.048, 20.0, &[]));
    let vb = ck_topo::mass::mass_props(base.body.as_ref().unwrap()).volume;
    for picks in [vec![1], vec![0, 1], vec![0]] {
        let o = run(&part(3.048, 20.0, &picks));
        assert!(o.errors.is_empty(), "{picks:?}: {:?}", o.errors);
        let b = o.body.unwrap();
        let issues: Vec<_> = ck_check::validate(&b, 1e-6).iter().map(|i| i.code).collect();
        assert!(issues.is_empty(), "{picks:?}: {issues:?}");
        let v = ck_topo::mass::mass_props(&b).volume;
        // a convex round removes material, at most its square-minus-quarter-disc section along the edges' length
        let len = if picks.len() == 2 { 20.0 + 10.0 / 20f64.to_radians().cos() * 1.1 } else { 20.0 };
        assert!(v < vb && vb - v < (1.0 - std::f64::consts::PI / 4.0) * 3.048 * 3.048 * len * 1.5, "{picks:?}: removed {}", vb - v);
    }
    // tapering in, and flaring out over a drafted base, worked before and still do
    for (d, bd, h, out) in [(20.0, 0.0, 10.0, false), (15.0, 1.0, 12.7, true)] {
        let o = run(&part_with(3.048, d, &[0, 1], bd, h, out));
        assert!(o.errors.is_empty(), "draft {d} out {out}: {:?}", o.errors);
    }
}

/// `CK_PROBE_DOC=<ckpart> CK_PROBE_UPTO=<n>`: tessellate the body after the first `n` features at the body tolerance and
/// list the faces with the most triangles, with their edges.
#[test]
#[ignore]
fn probe_mesh_size() {
    let Ok(path) = std::env::var("CK_PROBE_DOC") else { return };
    let n: u32 = std::env::var("CK_PROBE_UPTO").unwrap().parse().unwrap();
    let part = Part::parse(&std::fs::read_to_string(path).unwrap()).unwrap();
    let mut br = Brep::new();
    let mut opts = RegenOpts::default();
    opts.up_to = Some(n);
    let r = regen::regen(&part, &opts, &mut br);
    eprintln!("errors {:?}", r.errors.iter().map(|e| e.error.code.clone()).collect::<Vec<_>>());
    let b = br.body.unwrap();
    let tol = ck_tess::mesh::body_tol(&b);
    eprintln!("tol {:?}", tol);
    let t = ck_tess::mesh::tessellate_with(&b, &tol);
    let mut rows: Vec<(usize, String)> = b.face_ids().zip(t.faces.iter()).filter_map(|(f, m)| m.as_ref().map(|m| (m.tris.len(), b.face_id_str(f)))).collect();
    rows.sort();
    for (k, name) in rows.iter().rev().take(6) {
        let f = b.find_face(name).unwrap();
        let es: Vec<String> = b.face_edges(f).iter().map(|&e| format!("{:.4}/{}/{}", b.edge_length(e), t.edges.params[e.idx()].len(), format!("{:?}", b.edge(e).curve).chars().take(6).collect::<String>())).collect();
        eprintln!("{name}: {k} triangles, edges {es:?} surface {}", format!("{:?}", b.face(f).surface).chars().take(160).collect::<String>());
    }
}
