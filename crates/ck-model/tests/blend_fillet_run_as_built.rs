//! Where a run of fillets is kept as it was built. A fillet with options (variable radius, two distances, another profile,
//! a smooth corner, offsets, a setback) on an edge an earlier fillet's tangent chain rounded keeps its error; a corner whose
//! split cannot end as one feature of its edges keeps the part and the face names it had before the run was rounded as one
//! (so references to those faces keep working); and a fillet whose picks an earlier fillet's chain already rounded, in an
//! order the run keeps as built, says so with `filletCornerStep`.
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

fn poly(id: &str, pts: &[(f64, f64)]) -> String {
    let p: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{}","x":{x},"y":{y}}}"#, i + 1)).collect();
    let n = pts.len();
    let e: Vec<String> = (0..n).map(|i| format!(r#"{{"type":"line","id":"e{}","p1":"p{}","p2":"p{}"}}"#, i + 1, i + 1, (i + 1) % n + 1)).collect();
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"top"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, p.join(","), e.join(","))
}

/// A block and a second one added on it (or cut from it, `op2`); a sketch's y is the part's -z, heights are along y.
fn two(a: (f64, f64), b: (f64, f64), h: f64, c: (f64, f64), d: (f64, f64), k: f64, op2: &str, flip: bool) -> String {
    format!(
        r#"{},{{"type":"extrude","id":"F3","op":"add","sketch":"F1","end":"blind","depth":{h}}},{},{{"type":"extrude","id":"F5","op":"{op2}","sketch":"F4","end":"blind","depth":{k}{}}}"#,
        rect("F1", a, b),
        rect("F4", c, d),
        if flip { r#","flip":true"# } else { "" }
    )
}

fn regen_doc(features: &str) -> (regen::RegenResult, Body) {
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#)).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    (res, br.body.unwrap())
}

fn pick_at(b: &Body, p: [f64; 3]) -> String {
    let q = ck_geom::Vec3::new(p[0], p[1], p[2]);
    let e = b
        .edge_ids()
        .filter(|&e| b.edge_faces(e).len() == 2)
        .min_by(|&x, &y| {
            let d = |e| {
                let ed = b.edge(e);
                ck_ops::boolean::imprint::dist_in_range(&ed.curve, (ed.t0, ed.t1), q).1
            };
            d(x).total_cmp(&d(y))
        })
        .unwrap();
    let fs = b.edge_faces(e);
    format!(r#"{{"faces":["{}","{}"],"at":[{},{},{}]}}"#, b.face_id_str(fs[0]), b.face_id_str(fs[1]), p[0], p[1], p[2])
}

fn kind(b: &Body, f: ck_topo::body::FaceId) -> String {
    format!("{:?}", b.face(f).surface).split([' ', '{', '(']).next().unwrap_or("").chars().take(3).collect()
}

/// Errors, warnings, faces, volume, and the sorted face names with their surface kinds.
fn summary(res: &regen::RegenResult, b: &Body) -> (Vec<String>, Vec<String>, usize, f64, String) {
    let errs = res.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect();
    let warns = res.warnings.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect();
    let mut names: Vec<String> = b.face_ids().map(|f| format!("{}:{}", b.face_id_str(f), kind(b, f))).collect();
    names.sort();
    assert!(ck_check::validate_strict(b, 1e-6).is_empty(), "invalid body");
    (errs, warns, b.face_ids().count(), ck_topo::mass::mass_props(b).volume, names.join(" "))
}

fn fil(id: &str, r: f64, extra: &str, picks: &[&str]) -> String {
    format!(r#",{{"type":"fillet","id":"{id}","radius":{r}{extra},"edges":[{}]}}"#, picks.join(","))
}

/// The features of a split: each word one fillet of the edges its letters name.
fn split(base: &str, picks: &dyn Fn(char) -> String, words: &str, r: f64, extra: &str) -> String {
    let mut doc = base.to_string();
    for (i, w) in words.split(' ').enumerate() {
        let p: Vec<String> = w.chars().map(picks).collect();
        let p: Vec<&str> = p.iter().map(String::as_str).collect();
        doc += &fil(&format!("G{}", i + 1), r, extra, &p);
    }
    doc
}

const P: &str = r#","propagate":true"#;

fn step_base() -> String {
    two((0.0, 0.0), (60.0, 40.0), 10.0, (20.0, 30.0), (100.0, 80.0), 20.0, "add", false)
}

fn step_pick(c: char) -> String {
    match c {
        'h' => r#"{"faces":["F3.C1","F5.S.e1"],"at":[40,10,-30]}"#.into(),
        'v' => r#"{"faces":["F3.S.e2","F5.S.e1"],"at":[60,5,-30]}"#.into(),
        'c' => r#"{"faces":["F3.C1","F3.S.e2"],"at":[60,10,-15]}"#.into(),
        _ => unreachable!(),
    }
}

/// The step's three corner edges in every order, the first two plain fillets with `propagate` (the second's chain takes
/// the third edge): a third fillet of that edge with options is no fillet the run builds as one, and keeps its error
/// rather than being left out; the plain one is left out.
#[test]
fn a_fillet_with_options_on_an_edge_a_chain_took_keeps_its_error() {
    let base = step_base();
    let options = [
        ("conic", r#","profile":"conic","rho":0.3"#),
        ("chord", r#","profile":"chord""#),
        ("curvature", r#","profile":"curvature","shape":0.5"#),
        ("setback", r#","setback":2"#),
        ("startOffset", r#","startOffset":0.3"#),
        ("smooth", r#","cornerStyle":"smooth""#),
        ("variable", r#","filletType":"variable","radii":[1,5]"#),
        ("distances", r#","filletType":"distances","distance":3,"distance2":6"#),
    ];
    let mut bad = vec![];
    for o in ["vch", "hvc", "chv", "hcv", "cvh", "vhc"] {
        let o: Vec<char> = o.chars().collect();
        let first = format!("{base}{}{}", fil("G1", 3.0, P, &[&step_pick(o[0])]), fil("G2", 3.0, P, &[&step_pick(o[1])]));
        let (res, _) = regen_doc(&format!("{first}{}", fil("G3", 3.0, P, &[&step_pick(o[2])])));
        if !res.errors.is_empty() {
            bad.push(format!("{o:?} plain: {:?}", res.errors.iter().map(|e| e.error.code.clone()).collect::<Vec<_>>()));
        }
        for (name, extra) in options {
            let (res, _) = regen_doc(&format!("{first}{}", fil("G3", 3.0, &format!("{P}{extra}"), &[&step_pick(o[2])])));
            let g3 = res.errors.iter().any(|e| e.feature == "G3");
            let others = res.errors.iter().any(|e| e.feature != "G3");
            if !g3 || others {
                bad.push(format!("{o:?} {name}: errors {:?} warnings {:?}", res.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect::<Vec<_>>(), res.warnings.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect::<Vec<_>>()));
            }
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

fn tee() -> (String, impl Fn(char) -> String) {
    let base = two((0.0, 0.0), (60.0, 40.0), 6.0, (25.0, 0.0), (35.0, 40.0), 20.0, "add", false);
    let (_, b) = regen_doc(&base);
    let picks = move |c: char| {
        let p = match c {
            'f' => [10.0, 6.0, 0.0],
            'u' => [25.0, 12.0, 0.0],
            'h' => [25.0, 6.0, -20.0],
            'k' => [35.0, 6.0, -20.0],
            _ => unreachable!(),
        };
        pick_at(&b, p)
    };
    (base, picks)
}

/// A rib standing on a plate, flush with its front: at the corner the plate's front rim `f` and the rib's front edge `u`
/// (convex) meet the rib's foot `h` (concave). Rounded in the order f, u, then h (the foot after the rim, an order the run
/// keeps as built), without `propagate`, the part and its face names are the ones each fillet built on its own gives, as
/// they were before the run rounded corners as one fillet: a chamfer on a face of the second fillet still finds its edge.
/// `f u` on its own is built as before too, with a warning, and with the same names for the second fillet's faces: a later
/// fillet of `h` does not change them.
#[test]
fn tee_splits_that_cannot_end_as_one_feature_keep_their_part_and_names() {
    let (base, picks) = tee();
    let as_built = |names: &str| -> (usize, f64, String) { (18, 20031.0856, names.to_string()) };
    let rows = [
        ("f u h k", as_built("F3.C0:Pla F3.C1~1:Pla F3.C1~2:Pla F3.S.e1:Pla F3.S.e2:Pla F3.S.e3:Pla F3.S.e4:Pla F5.C1:Pla F5.S.e2:Pla F5.S.e4:Pla G1.B0:Cyl G2.B0~1:Cyl G2.B0~2:Cyl G2.C0:Pla G2.S.l1~1:Pla G3.B0:Cyl G3.C1:Pla G4.B0:Cyl")),
        ("u f h k", as_built("F3.C0:Pla F3.C1~1:Pla F3.C1~2:Pla F3.S.e1:Pla F3.S.e2:Pla F3.S.e3:Pla F3.S.e4:Pla F5.C1:Pla F5.S.e2:Pla F5.S.e4:Pla G1.B0:Cyl G2.B0~1:Cyl G2.B0~2:Cyl G2.C0:Pla G2.S.l2~2:Pla G3.B0:Cyl G3.C1:Pla G4.B0:Cyl")),
        ("f u hk", as_built("F3.C0:Pla F3.C1~1:Pla F3.C1~2:Pla F3.S.e1:Pla F3.S.e2:Pla F3.S.e3:Pla F3.S.e4:Pla F5.C1:Pla F5.S.e2:Pla F5.S.e4:Pla G1.B0:Cyl G2.B0~1:Cyl G2.B0~2:Cyl G2.C0:Pla G2.S.l1~1:Pla G3.B0:Cyl G3.B1:Cyl G3.C1:Pla")),
        ("k f u h", as_built("F3.C0:Pla F3.C1~1:Pla F3.C1~2:Pla F3.S.e1:Pla F3.S.e2:Pla F3.S.e3:Pla F3.S.e4:Pla F5.C1:Pla F5.S.e2:Pla F5.S.e4:Pla G1.B0:Cyl G2.B0:Cyl G3.B0~1:Cyl G3.B0~2:Cyl G3.C0:Pla G3.S.l1~1:Pla G4.B0:Cyl G4.C1:Pla")),
    ];
    let mut bad = vec![];
    for (words, (n, v, names)) in &rows {
        let (res, b) = regen_doc(&split(&base, &picks, words, 2.0, ""));
        let (errs, _, faces, volume, got) = summary(&res, &b);
        if !errs.is_empty() || faces != *n || (volume - v).abs() > 1e-3 || got != *names {
            bad.push(format!("{words}: errors {errs:?} faces {faces} volume {volume:.4}\n  got  {got}\n  want {names}"));
        }
    }
    // f u alone: as built before, with a warning, the second fillet's faces named as with h after it
    let (res, b) = regen_doc(&split(&base, &picks, "f u", 2.0, ""));
    let (errs, warns, faces, volume, names) = summary(&res, &b);
    let g2 = |names: &str| names.split(' ').filter(|n| n.starts_with("G2.")).map(str::to_string).collect::<Vec<_>>();
    let want = "F3.C0:Pla F3.C1~1:Pla F3.C1~2:Pla F3.S.e1:Pla F3.S.e2:Pla F3.S.e3:Pla F3.S.e4:Pla F5.C1:Pla F5.S.e2:Pla F5.S.e4:Pla G1.B0:Cyl G2.B0~1:Cyl G2.B0~2:Cyl G2.C0:Pla G2.S.l1~1:Pla";
    if !errs.is_empty() || warns != ["G2:filletCornerStep"] || faces != 15 || (volume - 19964.1298).abs() > 1e-3 || names != want || g2(&names) != g2(rows[0].1 .2.as_str()) {
        bad.push(format!("f u: errors {errs:?} warnings {warns:?} faces {faces} volume {volume:.4}\n  got  {names}\n  want {want}"));
    }
    // a chamfer on edges of the second fillet's faces, that built before the run rounded corners as one, still builds
    let doc = split(&base, &picks, "f u h k", 2.0, "");
    for pick in [
        r#"{"faces":["G2.B0~2","F3.S.e1"],"at":[27.0000,12.0000,0.0000]}"#,
        r#"{"faces":["G2.B0~1","F3.S.e1"],"at":[27.0000,2.5000,0.0000]}"#,
        r#"{"faces":["G2.S.l1~1","F3.S.e1"],"at":[25.0000,2.5000,0.0000]}"#,
        r#"{"faces":["G2.B0~2","F5.S.e4"],"at":[25.0000,14.0000,-2.0000]}"#,
    ] {
        let (res, _) = regen_doc(&format!(r#"{doc},{{"type":"chamfer","id":"K1","distance":0.3,"edges":[{pick}]}}"#));
        if !res.errors.is_empty() {
            bad.push(format!("chamfer {pick}: {:?}", res.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect::<Vec<_>>()));
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

/// The L profile's inside corner (two convex top edges and the concave vertical edge), the concave edge rounded last and
/// without `propagate`: built as each fillet on its own gives it, with its names, as before.
#[test]
fn l_inside_corner_rounded_wall_last_keeps_its_part_and_names() {
    let base = format!(r#"{},{{"type":"extrude","id":"F3","op":"add","sketch":"F1","end":"blind","depth":10}}"#, poly("F1", &[(0.0, 0.0), (40.0, 0.0), (40.0, 15.0), (15.0, 15.0), (15.0, 40.0), (0.0, 40.0)]));
    let (_, b) = regen_doc(&base);
    let picks = |c: char| {
        pick_at(
            &b,
            match c {
                'a' => [27.0, 10.0, -15.0],
                'b' => [15.0, 10.0, -27.0],
                _ => [15.0, 5.0, -15.0],
            },
        )
    };
    let (res, out) = regen_doc(&split(&base, &picks, "b a v", 2.0, ""));
    let (errs, _, faces, volume, names) = summary(&res, &out);
    assert!(errs.is_empty(), "{errs:?}");
    assert_eq!((faces, format!("{volume:.4}")), (15, "9711.5546".to_string()));
    assert_eq!(names, "F3.C0:Pla F3.C1:Pla F3.S.e1:Pla F3.S.e2:Pla F3.S.e3:Pla F3.S.e4:Pla F3.S.e5:Pla F3.S.e6:Pla G1.B0:Cyl G2.B0~1:Cyl G2.B0~2:Cyl G2.C1:Pla G2.S.l2~1:Pla G3.B0:Cyl G3.C1:Pla");
}

/// With `propagate`, a concave edge rounded after a convex one at the corner rolls its round along the convex one's and its
/// chain takes the corner's third edge: a later fillet of that edge has nothing left to round, the part differs from one
/// feature of the three, and that fillet says so (it gave `missingEdge` before); never a part that differs with nothing
/// said. Where the earlier fillets did round the corner as one feature of them all would, it says nothing.
#[test]
fn a_fillet_whose_edges_a_rolled_chain_took_says_so() {
    let (tb, tp) = tee();
    let l = format!(r#"{},{{"type":"extrude","id":"F3","op":"add","sketch":"F1","end":"blind","depth":10}}"#, poly("F1", &[(0.0, 0.0), (40.0, 0.0), (40.0, 15.0), (15.0, 15.0), (15.0, 40.0), (0.0, 40.0)]));
    let (_, lb) = regen_doc(&l);
    let lp = |c: char| {
        pick_at(
            &lb,
            match c {
                'a' => [27.0, 10.0, -15.0],
                'b' => [15.0, 10.0, -27.0],
                _ => [15.0, 5.0, -15.0],
            },
        )
    };
    let pocket = format!(
        r#"{},{{"type":"extrude","id":"F3","op":"add","sketch":"F1","end":"blind","depth":20}},{},{{"type":"extrude","id":"F5","op":"cut","sketch":"F4","end":"blind","depth":8,"flip":true}}"#,
        rect("F1", (0.0, 0.0), (60.0, 40.0)),
        rect("F4", (10.0, 10.0), (40.0, 30.0))
    );
    let (_, pb) = regen_doc(&pocket);
    let pp = |c: char| {
        pick_at(
            &pb,
            match c {
                'r' => [25.0, 0.0, -10.0],
                'w' => [10.0, 4.0, -10.0],
                _ => [10.0, 0.0, -20.0],
            },
        )
    };
    // (the L at radius 1: near radius 2 its second fillet on its own sits at the edge of building or failing, which
    // differs by machine, with or without the run)
    let says = |doc: String, who: &str| {
        let (res, b) = regen_doc(&doc);
        let (errs, warns, ..) = summary(&res, &b);
        (errs.is_empty() && warns == [format!("{who}:filletCornerStep")], errs, warns)
    };
    let mut bad = vec![];
    for (name, doc, who) in [
        ("tee f h u k", split(&tb, &tp, "f h u k", 2.0, P), "G3"),
        ("tee f h k u", split(&tb, &tp, "f h k u", 2.0, P), "G4"),
        ("L b v a", split(&l, &lp, "b v a", 1.0, P), "G3"),
        ("pocket rim r w s", split(&pocket, &pp, "r w s", 1.5, P), "G3"),
    ] {
        let (ok, errs, warns) = says(doc, who);
        if !ok {
            bad.push(format!("{name}: errors {errs:?} warnings {warns:?}"));
        }
    }
    // L a v b: the wall's fillet on its own after the rim's fails, as it always did, and the run does not build that corner
    // as one fillet in its place (whether it fails is a numerical matter; what the run does must not be)
    let (res, b) = regen_doc(&split(&l, &lp, "a v b", 1.0, P));
    let errs: Vec<String> = res.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect();
    if errs.first().map(String::as_str) != Some("G2:blendFailed") || b.face_ids().count() != 9 {
        bad.push(format!("L a v b: errors {errs:?} faces {}", b.face_ids().count()));
    }
    // (the L's outside corner: three convex edges, the chain rolls round the earlier round of the same radius as one
    // fillet of them all does)
    let op = |c: char| {
        pick_at(
            &lb,
            match c {
                'a' => [27.0, 10.0, -15.0],
                's' => [40.0, 10.0, -7.0],
                _ => [40.0, 5.0, -15.0],
            },
        )
    };
    // the same picks where the fillets before rounded the corner as one feature of them all does: nothing to say
    for (name, doc, one) in [
        ("tee h f u k", split(&tb, &tp, "h f u k", 2.0, P), split(&tb, &tp, "hfuk", 2.0, P)),
        ("L v a b", split(&l, &lp, "v a b", 2.0, P), split(&l, &lp, "abv", 2.0, P)),
        ("L outside a s u", split(&l, &op, "a s u", 2.0, P), split(&l, &op, "asu", 2.0, P)),
        ("L outside u s a", split(&l, &op, "u s a", 2.0, P), split(&l, &op, "asu", 2.0, P)),
    ] {
        let (res, b) = regen_doc(&doc);
        let (errs, warns, faces, volume, _) = summary(&res, &b);
        let (r1, b1) = regen_doc(&one);
        let (_, _, faces1, volume1, _) = summary(&r1, &b1);
        if !errs.is_empty() || !warns.is_empty() || faces != faces1 || (volume - volume1).abs() > 1e-6 * volume1 {
            bad.push(format!("{name}: errors {errs:?} warnings {warns:?} faces {faces} (one feature {faces1}) volume {volume:.4} ({volume1:.4})"));
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

/// Every ordered split of a corner's edges into fillet features, with `propagate` and without: a later fillet never renames
/// the faces an earlier one made. With the last fillet suppressed, every name an earlier fillet's faces carry in the whole
/// part (its region suffix aside) is there too: the later fillet may trim or remove those faces, never give them new names.
#[test]
fn a_later_fillet_does_not_rename_an_earlier_ones_faces() {
    fn splits(set: &str) -> Vec<Vec<String>> {
        fn rec(left: Vec<char>, cur: Vec<String>, out: &mut Vec<Vec<String>>) {
            if left.is_empty() {
                out.push(cur);
                return;
            }
            let n = left.len();
            for mask in 1u32..(1 << n) {
                let take: String = (0..n).filter(|i| mask & (1 << i) != 0).map(|i| left[i]).collect();
                let rest: Vec<char> = (0..n).filter(|i| mask & (1 << i) == 0).map(|i| left[i]).collect();
                let mut c = cur.clone();
                c.push(take);
                rec(rest, c, out);
            }
        }
        let mut out = vec![];
        rec(set.chars().collect(), vec![], &mut out);
        out.into_iter().filter(|s| s.len() >= 2).collect()
    }
    let family = |n: &str| match n.rfind('~') {
        Some(i) => n[..i].to_string(),
        None => n.to_string(),
    };
    let earlier_names = |res: &regen::RegenResult, b: &Body, last: usize| -> Option<std::collections::BTreeSet<String>> {
        if !res.errors.is_empty() {
            return None;
        }
        Some(
            b.face_ids()
                .map(|f| b.face_id_str(f))
                .filter(|n| n.starts_with('G') && n[1..].split('.').next().and_then(|k| k.parse::<usize>().ok()).is_some_and(|k| k < last))
                .map(|n| family(&n))
                .collect(),
        )
    };
    let (tb, tp) = tee();
    let l = format!(r#"{},{{"type":"extrude","id":"F3","op":"add","sketch":"F1","end":"blind","depth":10}}"#, poly("F1", &[(0.0, 0.0), (40.0, 0.0), (40.0, 15.0), (15.0, 15.0), (15.0, 40.0), (0.0, 40.0)]));
    let (_, lb) = regen_doc(&l);
    let lp = |c: char| {
        pick_at(
            &lb,
            match c {
                'a' => [27.0, 10.0, -15.0],
                'b' => [15.0, 10.0, -27.0],
                's' => [40.0, 10.0, -7.0],
                'u' => [40.0, 5.0, -15.0],
                _ => [15.0, 5.0, -15.0],
            },
        )
    };
    let sb = step_base();
    let cases: Vec<(&str, &str, &dyn Fn(char) -> String, &str, f64)> = vec![("tee", &tb, &tp, "fuh", 2.0), ("L inside", &l, &lp, "abv", 2.0), ("L outside", &l, &lp, "asu", 2.0), ("step", &sb, &step_pick, "chv", 3.0)];
    let mut bad = vec![];
    for (name, base, picks, set, r) in cases {
        for extra in ["", P] {
            for sp in splits(set) {
                let words = sp.join(" ");
                let (res, b) = regen_doc(&split(base, picks, &words, r, extra));
                let n = sp.len();
                let (res0, b0) = regen_doc(&split(base, picks, &sp[..n - 1].join(" "), r, extra));
                let (Some(full), Some(before)) = (earlier_names(&res, &b, n), earlier_names(&res0, &b0, n)) else { continue };
                let new: Vec<&String> = full.difference(&before).collect();
                if !new.is_empty() {
                    bad.push(format!("{name}{} {words}: the last fillet gives earlier faces the names {new:?}", if extra.is_empty() { "" } else { " prop" }));
                }
            }
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}
