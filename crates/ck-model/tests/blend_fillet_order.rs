//! Property: a corner of a box filleted in several features is the corner one feature gives, in every order (equal and
//! unequal radii), and the faces keep the names of the feature that rounded them. Suppressing or editing a fillet and a
//! regen continued from the cache give what a cold regen of the same history gives.
//! Block: x 0..40, y 0..10, z -20..0; `a`, `b` are the top edges (y = 10) at z = 0 and x = 0, `v` the vertical edge
//! under their corner.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use std::f64::consts::PI;

const BOX: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":40,"y":0},{"id":"p3","x":40,"y":20},{"id":"p4","x":0,"y":20}],
"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#;

fn pick(c: char) -> &'static str {
    match c {
        'a' => r#""faces":["F2.C1","F2.S.e1"],"at":[20,10,0]"#,
        'b' => r#""faces":["F2.C1","F2.S.e4"],"at":[0,10,-10]"#,
        'v' => r#""faces":["F2.S.e1","F2.S.e4"],"at":[0,5,0]"#,
        // the other top edge and the vertical edge at the far end of `a`
        'c' => r#""faces":["F2.C1","F2.S.e2"],"at":[40,10,-10]"#,
        'w' => r#""faces":["F2.S.e1","F2.S.e2"],"at":[40,5,0]"#,
        // a bottom edge under `a`
        'd' => r#""faces":["F2.C0","F2.S.e1"],"at":[20,0,0]"#,
        _ => unreachable!(),
    }
}

/// The fillet features of `steps`: each a set of edges with their radii.
fn features(steps: &[&[(char, f64)]], extra: &str) -> String {
    let mut out = String::new();
    for (i, set) in steps.iter().enumerate() {
        let edges: Vec<String> = set.iter().map(|&(c, r)| format!("{{{},\"radius\":{r}}}", pick(c))).collect();
        out += &format!(r#",{{"type":"fillet","id":"F{}","radius":{},"edges":[{}]{extra}}}"#, 3 + i, set[0].1, edges.join(","));
    }
    out
}

#[derive(Debug)]
struct Out {
    errs: Vec<String>,
    warns: Vec<String>,
    faces: Vec<String>,
    volume: f64,
}

fn out_of(res: &regen::RegenResult, br: &Brep, what: &str) -> Out {
    let errs: Vec<String> = res.errors.iter().map(|e| format!("{}:{} {}", e.feature, e.error.code, ck_json::to_string(&ck_json::Json::Obj(e.error.params.clone())))).collect();
    let b = br.body.as_ref().unwrap();
    let issues = ck_check::validate(b, 1e-6);
    assert!(issues.is_empty(), "{what}: {issues:?}");
    let m = ck_tess::mesh::tessellate(b).mesh;
    let mesh = ck_check::tessellation::check_mesh_why(b, &m.positions, &m.tri_face, &m.failed, &m.failed_why);
    assert!(mesh.is_empty(), "{what}: {mesh:?}");
    let mut faces: Vec<String> = b.face_ids().map(|f| b.face_id_str(f)).collect();
    faces.sort();
    let warns = res.warnings.iter().map(|w| format!("{}:{}", w.feature, w.error.code)).collect();
    Out { errs, warns, faces, volume: ck_topo::mass::mass_props(b).volume }
}

/// Regenerate the part with these features after the box; the body must be valid with a closed mesh.
fn regen_text(text: &str) -> Out {
    let part = Part::parse(text).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    out_of(&res, &br, text)
}

fn doc(feats: &str) -> String {
    format!(r#"{{"format":"ck-part","version":1,"features":[{BOX}{feats}]}}"#)
}

fn run(steps: &[&[(char, f64)]]) -> Out {
    regen_text(&doc(&features(steps, "")))
}

fn same(got: &Out, want: &Out, tag: &str) {
    assert!(got.errs.is_empty(), "{tag}: {:?}", got.errs);
    assert_eq!(got.faces.len(), want.faces.len(), "{tag}: faces {:?} against {:?}", got.faces, want.faces);
    assert!((got.volume - want.volume).abs() < 5e-5, "{tag}: volume {} against {}", got.volume, want.volume);
}

/// Every way of splitting a, b, v into ordered features.
const ORDERS: [&[&str]; 12] = [
    &["a", "bv"], &["b", "av"], &["v", "ab"], &["ab", "v"], &["av", "b"], &["bv", "a"],
    &["a", "b", "v"], &["a", "v", "b"], &["b", "a", "v"], &["b", "v", "a"], &["v", "a", "b"], &["v", "b", "a"],
];

fn steps_of(order: &[&str], r: &impl Fn(char) -> f64) -> Vec<Vec<(char, f64)>> {
    order.iter().map(|s| s.chars().map(|c| (c, r(c))).collect()).collect()
}

fn every_order(r: impl Fn(char) -> f64, orders: &[&[&str]]) -> Out {
    let all: Vec<(char, f64)> = "abv".chars().map(|c| (c, r(c))).collect();
    let want = run(&[&all]);
    assert!(want.errs.is_empty(), "{:?}", want.errs);
    for order in orders {
        let steps = steps_of(order, &r);
        let refs: Vec<&[(char, f64)]> = steps.iter().map(|s| s.as_slice()).collect();
        let got = run(&refs);
        same(&got, &want, &format!("{order:?} {all:?}"));
        assert!(!got.warns.iter().any(|w| w.ends_with("filletCornerStep")), "{order:?}: {:?}", got.warns);
        // every feature's rounds keep their own names
        for (i, set) in order.iter().enumerate() {
            for k in 0..set.len() {
                assert!(got.faces.contains(&format!("F{}.B{k}", 3 + i)), "{order:?}: {:?}", got.faces);
            }
        }
    }
    want
}

#[test]
fn corner_in_any_order_equal_radius() {
    for r in [0.4, 3.0] {
        let want = every_order(|_| r, &ORDERS);
        // three prisms of the corner square less the quarter disc, the corner less the eighth of a ball
        let exact = 8000.0 - (1.0 - PI / 4.0) * r * r * (70.0 - 3.0 * r) - (1.0 - PI / 6.0) * r * r * r;
        assert!((want.volume - exact).abs() < 1e-6, "{} against {exact}", want.volume);
        assert_eq!(want.faces.len(), 10);
    }
}

/// Unequal radii: a smaller or a larger vertical round, and a top edge of its own radius.
#[test]
fn corner_in_any_order_unequal_radii() {
    every_order(|c| if c == 'v' { 0.2 } else { 0.4 }, &ORDERS);
    every_order(|c| if c == 'v' { 0.6 } else { 0.4 }, &ORDERS);
    every_order(|c| if c == 'a' { 0.4 } else { 0.6 }, &ORDERS);
}

/// The corner at the far end of an already rounded one, completed edge by edge or at once, and a corner completed by a
/// fillet that also rounds an edge elsewhere.
#[test]
fn next_corner_along() {
    let r = 0.4;
    let all: Vec<(char, f64)> = "abvcw".chars().map(|c| (c, r)).collect();
    let want = run(&[&all]);
    for steps in [&["abv", "cw"][..], &["abv", "c", "w"], &["abv", "w", "c"], &["a", "bvcw"], &["ac", "bv", "w"]] {
        let sets = steps_of(steps, &|_| r);
        let refs: Vec<&[(char, f64)]> = sets.iter().map(|s| s.as_slice()).collect();
        same(&run(&refs), &want, &format!("{steps:?}"));
    }
    let all: Vec<(char, f64)> = "abvd".chars().map(|c| (c, r)).collect();
    let want = run(&[&all]);
    same(&run(&[&[('a', r)], &[('b', r), ('v', r), ('d', r)]]), &want, "a, bvd");
}

/// Two edges of a corner rounded in separate features, the third edge still sharp: the mitre one feature gives, in both
/// orders (before, the later round stopped flush where the earlier one began: a lip over a ledge, or an open tangent end).
#[test]
fn two_edges_of_a_corner_in_either_order() {
    for r in [0.4, 3.0] {
        for pair in ["av", "ab", "bv"] {
            let c: Vec<char> = pair.chars().collect();
            let want = run(&[&[(c[0], r), (c[1], r)]]);
            assert!(want.errs.is_empty() && want.warns.is_empty(), "{pair}: {want:?}");
            // each edge's section along its whole length, less what the two tools share at the corner
            let section = (1.0 - PI / 4.0) * r * r;
            let len = |e: char| if e == 'v' { 10.0 } else if e == 'a' { 40.0 } else { 20.0 };
            let removed = 8000.0 - want.volume;
            assert!(removed < section * (len(c[0]) + len(c[1])) && removed > section * (len(c[0]) + len(c[1]) - r), "{pair} {r}: removed {removed}");
            for (x, y) in [(c[0], c[1]), (c[1], c[0])] {
                let got = run(&[&[(x, r)], &[(y, r)]]);
                let tag = format!("{x} then {y}, r {r}");
                same(&got, &want, &tag);
                assert!(got.warns.is_empty(), "{tag}: {:?}", got.warns);
                assert!(got.faces.contains(&"F3.B0".to_string()) && got.faces.contains(&"F4.B0".to_string()), "{tag}: {:?}", got.faces);
            }
        }
    }
}

/// Two edges of a corner of different radii in separate features: the corner one feature gives (with its
/// `cornerNotTangent`), in both orders. Where one feature refuses the pair (3 and 2 on this 10 high block), the split
/// stays as it was built, with `filletCornerStep`.
#[test]
fn two_edges_of_a_corner_with_different_radii() {
    for (ra, rv) in [(0.4, 0.6), (0.6, 0.4), (0.4, 0.2)] {
        let want = run(&[&[('a', ra), ('v', rv)]]);
        assert!(want.errs.is_empty(), "{want:?}");
        for steps in [[('a', ra), ('v', rv)], [('v', rv), ('a', ra)]] {
            let got = run(&[&steps[..1], &steps[1..]]);
            let tag = format!("{steps:?}");
            same(&got, &want, &tag);
            assert!(!got.warns.iter().any(|w| w.ends_with("filletCornerStep")), "{tag}: {:?}", got.warns);
        }
    }
    let want = run(&[&[('a', 3.0), ('v', 2.0)]]);
    assert!(want.errs.iter().any(|e| e.contains("blendUnsupported")), "{want:?}");
    for steps in [[('a', 3.0), ('v', 2.0)], [('v', 2.0), ('a', 3.0)]] {
        let got = run(&[&steps[..1], &steps[1..]]);
        assert!(got.errs.is_empty() && got.warns == ["F4:filletCornerStep"], "{steps:?}: {got:?}");
    }
}

/// A two-edge corner completed later: the top edge, then the vertical edge (the mitre), then the other top edge (the
/// rolling-ball corner of all three), and two two-edge corners at both ends of the top edge.
#[test]
fn two_edge_corners_then_more() {
    let r = 0.4;
    let want = run(&[&[('a', r), ('v', r), ('b', r)]]);
    same(&run(&[&[('a', r)], &[('v', r)], &[('b', r)]]), &want, "a, v, b");
    let want = run(&[&[('a', r), ('v', r), ('w', r)]]);
    for steps in [&["a", "v", "w"][..], &["v", "w", "a"], &["v", "a", "w"], &["av", "w"]] {
        let sets = steps_of(steps, &|_| r);
        let refs: Vec<&[(char, f64)]> = sets.iter().map(|s| s.as_slice()).collect();
        let got = run(&refs);
        same(&got, &want, &format!("{steps:?}"));
        assert!(got.warns.is_empty(), "{steps:?}: {:?}", got.warns);
    }
}

/// Two blocks, the taller one (x 20..100, z -80..-30, 20 high) standing on the back of the lower (x 0..60, z -40..0,
/// 10 high): the step's concave edges along the lower top (`h`) and down its side (`v`) rounded first, then the convex
/// rim edge of the lower block that ends at their corner (`c`), with and without tangent following (which runs on along
/// the end arc of the earlier round). The later fillet failed ("rim of a closed-spline wall") or left a step; now it is
/// the one-feature corner: the three rounds and a torus where they meet, tangent to every neighbour.
#[test]
fn rim_after_the_step_rounds_is_the_one_feature_corner() {
    let rect = |id: &str, a: (f64, f64), b: (f64, f64)| {
        format!(
            r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":{},"y":{}}},{{"id":"p2","x":{},"y":{}}},{{"id":"p3","x":{},"y":{}}},{{"id":"p4","x":{},"y":{}}}],"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#,
            a.0, a.1, b.0, a.1, b.0, b.1, a.0, b.1
        )
    };
    let base = format!(
        r#"{},{{"type":"extrude","id":"F3","op":"add","sketch":"F1","end":"blind","depth":10}},{},{{"type":"extrude","id":"F5","op":"add","sketch":"F4","end":"blind","depth":20}}"#,
        rect("F1", (0.0, 0.0), (60.0, 40.0)),
        rect("F4", (20.0, 30.0), (100.0, 80.0))
    );
    let (h, v, c) = (
        r#"{"faces":["F3.C1","F5.S.e1"],"at":[40,10,-30]}"#,
        r#"{"faces":["F3.S.e2","F5.S.e1"],"at":[60,5,-30]}"#,
        r#"{"faces":["F3.C1","F3.S.e2"],"at":[60,10,-15]}"#,
    );
    let doc = |fs: &[(&str, &[&str])], extra: &str| {
        let f: String = fs.iter().map(|(id, es)| format!(r#",{{"type":"fillet","id":"{id}","radius":3{extra},"edges":[{}]}}"#, es.join(","))).collect();
        format!(r#"{{"format":"ck-part","version":1,"features":[{base}{f}]}}"#)
    };
    for extra in ["", r#","propagate":true"#] {
        let want = regen_text(&doc(&[("F6", &[h, v, c])], extra));
        assert!(want.errs.is_empty() && want.warns.is_empty(), "{want:?}");
        let got = regen_text(&doc(&[("F6", &[h, v]), ("F7", &[c])], extra));
        same(&got, &want, &format!("walls, then rim {extra}"));
        assert!(got.warns.is_empty(), "{:?}", got.warns);
        for n in ["F6.B0", "F6.B1", "F7.B0"] {
            assert!(got.faces.contains(&n.to_string()), "{n}: {:?}", got.faces);
        }
    }
    // the corner: a torus, every seam with its neighbours tangent
    let part = Part::parse(&doc(&[("F6", &[h, v]), ("F7", &[c])], "")).unwrap();
    let mut br = Brep::new();
    regen::regen(&part, &RegenOpts::default(), &mut br);
    let b = br.body.unwrap();
    let corner = b.face_ids().find(|&f| matches!(b.face(f).surface, ck_geom::surface::Surface::Torus { .. })).expect("a torus at the corner");
    let mut seams = 0;
    for e in b.edge_ids() {
        let fs = b.edge_faces(e);
        if fs.len() != 2 || !fs.contains(&corner) {
            continue;
        }
        seams += 1;
        for p in b.sample_edge(e, 1e-3) {
            let n = |f| {
                let (u, w, q) = b.face(f).surface.closest_point(p);
                assert!(q.dist(p) < 1e-9, "{} off its surface by {}", b.face_id_str(f), q.dist(p));
                b.outward_normal(f, u, w)
            };
            let a = n(fs[0]).dot(n(fs[1])).clamp(-1.0, 1.0).acos().to_degrees();
            assert!(a < 1e-3, "{} | {}: normals {a} deg apart at {p:?}", b.face_id_str(fs[0]), b.face_id_str(fs[1]));
        }
    }
    assert_eq!(seams, 4, "the torus meets the three rounds and the step's wall");
}

/// Corners whose faces do not meet square (the hexagonal and triangular prisms, a skew block): every order again.
#[test]
fn oblique_corners_in_any_order() {
    let hex: Vec<(f64, f64)> = (0..6).map(|i| (20.0 * (i as f64 * PI / 3.0).cos(), 20.0 * (i as f64 * PI / 3.0).sin())).collect();
    for pts in [hex, vec![(0.0, 0.0), (30.0, 0.0), (8.0, 25.0)], vec![(0.0, 0.0), (40.0, 0.0), (50.0, 20.0), (10.0, 20.0)]] {
        let prism = |steps: &[&str]| {
            let n = pts.len();
            let points: Vec<String> = pts.iter().enumerate().map(|(i, p)| format!(r#"{{"id":"p{}","x":{},"y":{}}}"#, i + 1, p.0, p.1)).collect();
            let lines: Vec<String> = (0..n).map(|i| format!(r#"{{"type":"line","id":"e{}","p1":"p{}","p2":"p{}"}}"#, i + 1, i + 1, (i + 1) % n + 1)).collect();
            // the top edges of the first two sides (`a`, `b`) and the vertical edge between them (`v`)
            let mid = |i: usize| ((pts[i].0 + pts[i + 1].0) / 2.0, (pts[i].1 + pts[i + 1].1) / 2.0);
            let pick = |c: char| match c {
                'v' => format!(r#"{{"faces":["F2.S.e1","F2.S.e2"],"at":[{},5,{}]}}"#, pts[1].0, -pts[1].1),
                _ => {
                    let i = if c == 'a' { 0 } else { 1 };
                    format!(r#"{{"faces":["F2.C1","F2.S.e{}"],"at":[{},10,{}]}}"#, i + 1, mid(i).0, -mid(i).1)
                }
            };
            let mut text = format!(
                r#"{{"format":"ck-part","version":1,"features":[{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{}],"entities":[{}],"constraints":[]}},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}}"#,
                points.join(","),
                lines.join(",")
            );
            for (i, set) in steps.iter().enumerate() {
                let edges: Vec<String> = set.chars().map(pick).collect();
                text += &format!(r#",{{"type":"fillet","id":"F{}","radius":1,"edges":[{}]}}"#, 3 + i, edges.join(","));
            }
            text += "]}";
            regen_text(&text)
        };
        let want = prism(&["abv"]);
        assert!(want.errs.is_empty(), "{:?}", want.errs);
        for order in ORDERS {
            same(&prism(order), &want, &format!("{pts:?} {order:?}"));
        }
    }
}

/// `propagate: true` on every feature: the same (in the orders that build: a later pick that an earlier feature's
/// propagation already took is missing, and a vertical edge after the top edges runs round their rim, as before).
#[test]
fn with_propagate() {
    let r = 0.4;
    let want = run(&[&[('a', r), ('b', r), ('v', r)]]);
    for order in &ORDERS[..3] {
        let sets = steps_of(order, &|_| r);
        let refs: Vec<&[(char, f64)]> = sets.iter().map(|s| s.as_slice()).collect();
        same(&regen_text(&doc(&features(&refs, r#","propagate":true"#))), &want, &format!("{order:?}"));
    }
}

/// Suppressing either fillet, or editing the radius of the first, gives what a document written that way gives.
#[test]
fn suppress_and_edit_rebuild() {
    let r = 0.4;
    let two = |r3: f64, sup: [bool; 2]| {
        let s = |b: bool| if b { r#","suppressed":true"# } else { "" };
        doc(&format!(
            r#",{{"type":"fillet","id":"F3","radius":{r3},"edges":[{{{}}}]{}}},{{"type":"fillet","id":"F4","radius":{r},"edges":[{{{}}},{{{}}}]{}}}"#,
            pick('a'),
            s(sup[0]),
            pick('b'),
            pick('v'),
            s(sup[1])
        ))
    };
    same(&regen_text(&two(r, [true, false])), &run(&[&[('b', r), ('v', r)]]), "F3 suppressed");
    same(&regen_text(&two(r, [false, true])), &run(&[&[('a', r)]]), "F4 suppressed");
    same(&regen_text(&two(0.7, [false, false])), &run(&[&[('a', 0.7), ('b', r), ('v', r)]]), "F3 edited");
}

/// A feature between the fillets that changes the body (a hole elsewhere): the later fillet is built on the body as it is,
/// as before; one that does not (a plane) changes nothing.
#[test]
fn a_feature_in_between() {
    let r = 0.4;
    let hole = r#",{"type":"sketch","id":"H1","plane":{"kind":"std","id":"top"},"points":[{"id":"c","x":30,"y":10}],"entities":[{"type":"circle","id":"c1","c":"c","r":2}],"constraints":[]},{"type":"extrude","id":"H2","op":"cut","sketch":"H1","end":"blind","depth":10,"flip":true}"#;
    let plane = r#",{"type":"plane","id":"P1","mode":"offset","base":{"kind":"std","id":"front"},"offset":3}"#;
    let f3 = features(&[&[('a', r)]], "");
    let f4 = format!(r#",{{"type":"fillet","id":"F4","radius":{r},"edges":[{{{}}},{{{}}}]}}"#, pick('b'), pick('v'));
    let got = regen_text(&doc(&format!("{f3}{hole}{f4}")));
    assert!(got.errs.is_empty(), "{:?}", got.errs);
    let one = run(&[&[('a', r), ('b', r), ('v', r)]]);
    let one_holed = regen_text(&doc(&format!("{}{hole}", features(&[&[('a', r), ('b', r), ('v', r)]], ""))));
    // the hole takes the same out of both; the step of the corner built as before is a little more material than one fillet
    assert!(got.volume > one_holed.volume + 1e-3, "{} against {}", got.volume, one_holed.volume);
    let got = regen_text(&doc(&format!("{f3}{plane}{f4}")));
    same(&got, &one, "a plane between");
}

/// A regen continued from the cache at the later fillet builds what a cold regen builds.
#[test]
fn a_regen_continued_from_the_cache_is_the_same() {
    struct Snaps(Vec<(usize, ck_model::features::BrepSnap, regen::RegenResult, Vec<(String, (ck_core::linalg::Vec3, ck_core::linalg::Vec3))>)>);
    impl regen::Checkpoint for Snaps {
        fn after(&mut self, index: usize, _ran: bool, state: &regen::RegenState, exec: &mut dyn regen::FeatureExec) {
            if let Some(s) = exec.save(self.0.last().map(|x| &x.1)) {
                self.0.push((index, s, state.result.clone(), state.axes.clone()));
            }
        }
    }
    let r = 0.4;
    let text = doc(&features(&[&[('a', r)], &[('b', r)], &[('v', r)]], ""));
    let part = Part::parse(&text).unwrap();
    let mut br = Brep::new();
    let mut snaps = Snaps(vec![]);
    let cold = regen::regen_from(&part, &RegenOpts::default(), &mut br, None, Some(&mut snaps));
    let cold = out_of(&cold, &br, "cold");
    for (index, snap, result, axes) in &snaps.0 {
        let mut br = Brep::new();
        br.load(snap);
        let resume = regen::Resume { next: index + 1, result: result.clone(), axes: axes.clone() };
        let res = regen::regen_from(&part, &RegenOpts::default(), &mut br, Some(resume), None);
        let got = out_of(&res, &br, "resumed");
        same(&got, &cold, &format!("resumed after feature {index}"));
        assert_eq!(got.faces, cold.faces, "resumed after feature {index}");
    }
    same(&cold, &run(&[&[('a', r), ('b', r), ('v', r)]]), "cold");
}

/// Faces named by later features (a chamfer on the top face, a shell opening the bottom one) are still found after the corner is rounded as one.
#[test]
fn later_references_still_resolve() {
    let r = 0.5;
    let base = features(&[&[('v', r)], &[('a', r), ('b', r)]], "");
    for t in ["F2.C1", "F2.C1~1", "F2.C1~2"] {
        let got = regen_text(&doc(&format!(r#"{base},{{"type":"chamfer","id":"F5","distance":0.5,"edges":[{{"faces":["{t}","F2.S.e2"],"at":[40,10,-10]}}]}}"#)));
        assert!(got.errs.is_empty(), "{t}: {:?}", got.errs);
    }
    let got = regen_text(&doc(&format!(r#"{base},{{"type":"shell","id":"F5","thickness":0.3,"faces":["F2.C0"]}}"#)));
    assert!(got.errs.is_empty(), "{:?}", got.errs);
    // a later fillet along the bottom, from an earlier feature's round by its name
    let got = regen_text(&doc(&format!(r#"{base},{{"type":"fillet","id":"F5","radius":0.3,"propagate":true,"edges":[{{"faces":["F3.B0","F2.C0"],"at":[0,0,0]}}]}}"#)));
    assert!(got.errs.is_empty(), "{:?}", got.errs);
}

/// The work of a regen (`ck_core::budget::work`: the same on every machine and with or without a clock).
fn cost(text: &str) -> (u64, Out) {
    let part = Part::parse(text).unwrap();
    let mut br = Brep::new();
    let w = ck_core::budget::work();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    let w = ck_core::budget::work() - w;
    (w, out_of(&res, &br, text))
}

/// The edges of a prism of `n` sides, 10 high: the top edge of side `i` and the vertical edge after it.
fn prism(n: usize, r: f64) -> (String, impl Fn(usize) -> String, impl Fn(usize) -> String) {
    let pts: Vec<(f64, f64)> = (0..n).map(|i| (r * (i as f64 * 2.0 * PI / n as f64).cos(), r * (i as f64 * 2.0 * PI / n as f64).sin())).collect();
    let points: Vec<String> = pts.iter().enumerate().map(|(i, p)| format!(r#"{{"id":"p{}","x":{},"y":{}}}"#, i + 1, p.0, p.1)).collect();
    let lines: Vec<String> = (0..n).map(|i| format!(r#"{{"type":"line","id":"e{}","p1":"p{}","p2":"p{}"}}"#, i + 1, i + 1, (i + 1) % n + 1)).collect();
    let head = format!(
        r#"{{"format":"ck-part","version":1,"features":[{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{}],"entities":[{}],"constraints":[]}},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}}"#,
        points.join(","),
        lines.join(",")
    );
    let p2 = pts.clone();
    let top = move |i: usize| {
        let m = ((p2[i].0 + p2[(i + 1) % n].0) / 2.0, (p2[i].1 + p2[(i + 1) % n].1) / 2.0);
        format!(r#"{{"faces":["F2.C1","F2.S.e{}"],"at":[{},10,{}]}}"#, i + 1, m.0, -m.1)
    };
    let vert = move |i: usize| format!(r#"{{"faces":["F2.S.e{}","F2.S.e{}"],"at":[{},5,{}]}}"#, i + 1, (i + 1) % n + 1, pts[(i + 1) % n].0, -pts[(i + 1) % n].1);
    (head, top, vert)
}

/// Cost guard: the edges of a part rounded one per feature cost a small multiple of one feature with them all (the run is
/// built once, at its last fillet, not again at every corner): the twelve edges of the box with equal and with mixed radii,
/// and the top and vertical edges of a hexagonal prism taken alternately. A rebuild at every corner was 10 to 20 times.
#[test]
fn rounding_edge_by_edge_costs_a_small_multiple_of_one_feature() {
    let all = ["a", "c", "e", "f", "v", "w", "x", "y", "d", "g", "h", "i"];
    let edge = |c: &str| -> &'static str {
        match c {
            "a" => r#""faces":["F2.C1","F2.S.e1"],"at":[20,10,0]"#,
            "c" => r#""faces":["F2.C1","F2.S.e2"],"at":[40,10,-10]"#,
            "e" => r#""faces":["F2.C1","F2.S.e3"],"at":[20,10,-20]"#,
            "f" => r#""faces":["F2.C1","F2.S.e4"],"at":[0,10,-10]"#,
            "v" => r#""faces":["F2.S.e1","F2.S.e2"],"at":[40,5,0]"#,
            "w" => r#""faces":["F2.S.e2","F2.S.e3"],"at":[40,5,-20]"#,
            "x" => r#""faces":["F2.S.e3","F2.S.e4"],"at":[0,5,-20]"#,
            "y" => r#""faces":["F2.S.e4","F2.S.e1"],"at":[0,5,0]"#,
            "d" => r#""faces":["F2.C0","F2.S.e1"],"at":[20,0,0]"#,
            "g" => r#""faces":["F2.C0","F2.S.e2"],"at":[40,0,-10]"#,
            "h" => r#""faces":["F2.C0","F2.S.e3"],"at":[20,0,-20]"#,
            _ => r#""faces":["F2.C0","F2.S.e4"],"at":[0,0,-10]"#,
        }
    };
    for r in [[1.0; 3], [0.5, 0.75, 1.0]] {
        let sep: String = all.iter().enumerate().map(|(i, c)| format!(r#",{{"type":"fillet","id":"F{}","radius":{},"edges":[{{{}}}]}}"#, 3 + i, r[i % 3], edge(c))).collect();
        let one = format!(r#",{{"type":"fillet","id":"F3","radius":1,"edges":[{}]}}"#, all.iter().enumerate().map(|(i, c)| format!(r#"{{{},"radius":{}}}"#, edge(c), r[i % 3])).collect::<Vec<_>>().join(","));
        let ((ws, a), (wo, b)) = (cost(&doc(&sep)), cost(&doc(&one)));
        eprintln!("box {r:?}: one per feature {ws} units, one feature {wo}");
        same(&a, &b, &format!("box {r:?}"));
        assert!(ws < 3 * wo, "box {r:?}: one per feature {ws} units, one feature {wo}");
    }
    let (head, top, vert) = prism(6, 20.0);
    let mut alt = head.clone();
    for i in 0..6 {
        alt += &format!(r#",{{"type":"fillet","id":"F{}","radius":1,"edges":[{}]}},{{"type":"fillet","id":"F{}","radius":1.5,"edges":[{}]}}"#, 3 + 2 * i, top(i), 4 + 2 * i, vert(i));
    }
    alt += "]}";
    let edges: Vec<String> = (0..6).map(&top).map(|e| e.replace("]}", r#"],"radius":1}"#)).chain((0..6).map(&vert).map(|e| e.replace("]}", r#"],"radius":1.5}"#))).collect();
    let one = format!(r#"{head},{{"type":"fillet","id":"F3","radius":1,"edges":[{}]}}]}}"#, edges.join(","));
    let ((ws, a), (wo, b)) = (cost(&alt), cost(&one));
    eprintln!("hexagon alternating: {ws} units, one feature {wo}");
    same(&a, &b, "hexagon alternating");
    assert!(ws < 4 * wo, "hexagon alternating: {ws} units, one feature {wo}");
}
