//! Every split of a corner's edges into fillet features, against the one feature with the same edges: a box's outside
//! corner (three convex edges) and a step's corner (two concave inside edges and the convex rim that ends at them). A split
//! either gives the one-feature part (the same volume and face count, no `filletCornerStep`) or says that it may not
//! (`filletCornerStep`); it never differs silently. `SPLITS=1` prints the table.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;

fn rect(id: &str, a: (f64, f64), b: (f64, f64)) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":{},"y":{}}},{{"id":"p2","x":{},"y":{}}},{{"id":"p3","x":{},"y":{}}},{{"id":"p4","x":{},"y":{}}}],"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#,
        a.0, a.1, b.0, a.1, b.0, b.1, a.0, b.1
    )
}

/// Block x 0..40, y 0..10, z -20..0: `a`, `b` the top edges at the corner x = 0, z = 0, `v` the vertical edge under it.
fn box_part() -> (String, fn(char) -> &'static str) {
    let base = format!(r#"{},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}}"#, rect("F1", (0.0, 0.0), (40.0, 20.0)));
    (base, |c| match c {
        'a' => r#"{"faces":["F2.C1","F2.S.e1"],"at":[20,10,0]}"#,
        'b' => r#"{"faces":["F2.C1","F2.S.e4"],"at":[0,10,-10]}"#,
        _ => r#"{"faces":["F2.S.e1","F2.S.e4"],"at":[0,5,0]}"#,
    })
}

/// The taller block (x 20..100, z -80..-30, 20 high) standing on the back of the lower one (x 0..60, z -40..0, 10 high):
/// `h` the inside edge along the lower top, `v` the inside edge down its side, `c` the lower block's rim edge ending there.
fn step_part() -> (String, fn(char) -> &'static str) {
    let base = format!(
        r#"{},{{"type":"extrude","id":"F3","op":"add","sketch":"F1","end":"blind","depth":10}},{},{{"type":"extrude","id":"F5","op":"add","sketch":"F4","end":"blind","depth":20}}"#,
        rect("F1", (0.0, 0.0), (60.0, 40.0)),
        rect("F4", (20.0, 30.0), (100.0, 80.0))
    );
    (base, |c| match c {
        'h' => r#"{"faces":["F3.C1","F5.S.e1"],"at":[40,10,-30]}"#,
        'v' => r#"{"faces":["F3.S.e2","F5.S.e1"],"at":[60,5,-30]}"#,
        _ => r#"{"faces":["F3.C1","F3.S.e2"],"at":[60,10,-15]}"#,
    })
}

#[derive(Debug)]
pub struct Got {
    pub errs: Vec<String>,
    pub warns: Vec<String>,
    pub faces: usize,
    pub volume: f64,
    pub valid: bool,
}

fn build(base: &str, pick: fn(char) -> &'static str, steps: &[&str], r: f64, extra: &str) -> Got {
    let mut f = String::new();
    for (i, s) in steps.iter().enumerate() {
        let es: Vec<&str> = s.chars().map(pick).collect();
        f += &format!(r#",{{"type":"fillet","id":"G{}","radius":{r}{extra},"edges":[{}]}}"#, i + 1, es.join(","));
    }
    let doc = format!(r#"{{"format":"ck-part","version":1,"features":[{base}{f}]}}"#);
    let part = Part::parse(&doc).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    let b = br.body.as_ref().unwrap();
    Got {
        errs: res.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect(),
        warns: res.warnings.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect(),
        faces: b.face_ids().count(),
        volume: ck_topo::mass::mass_props(b).volume,
        valid: ck_check::validate(b, 1e-6).is_empty(),
    }
}

/// Every ordered split of the letters of `set` into non-empty features.
fn splits(set: &str) -> Vec<Vec<String>> {
    fn rec(left: Vec<char>, cur: Vec<String>, out: &mut Vec<Vec<String>>) {
        if left.is_empty() {
            if cur.len() > 1 {
                out.push(cur);
            }
            return;
        }
        // every non-empty subset of `left` (kept in `set` order) as the next feature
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

pub enum Row {
    Same,
    /// with `propagate`: the tangent chain of a later fillet runs through the earlier round on to the corner's third edge,
    /// and the part is the one feature of all three edges gives
    Full,
    Warned(String),
    Differs(String),
}

/// The split table of a part: per edge set (all three and every pair), per split, how it compares with the one feature.
fn table(base: &str, pick: fn(char) -> &'static str, sets: &[&str], r: f64, extra: &str) -> Vec<(String, Row)> {
    let mut rows = vec![];
    let full = build(base, pick, &[sets[0]], r, extra);
    for set in sets {
        for split in splits(set) {
            let steps: Vec<&str> = split.iter().map(|s| s.as_str()).collect();
            // one feature with the edges in the split's order (one fillet of a rim and one inside edge, the other inside
            // edge sharp, depends on the order of its picks: see `STEP`)
            let want = build(base, pick, &[&split.concat()], r, extra);
            let got = build(base, pick, &steps, r, extra);
            let tag = split.join(" ");
            let codes = |g: &Got| g.errs.iter().map(|e| e.split(':').nth(1).unwrap_or("").to_string()).collect::<Vec<_>>();
            let same = codes(&got) == codes(&want)
                && got.faces == want.faces
                && (got.volume - want.volume).abs() < 5e-5
                && got.valid == want.valid;
            // a feature that reports an error (an edge a tangent chain took already) does not differ silently either
            let step = got.warns.iter().any(|w| w.ends_with("filletCornerStep")) || !got.errs.is_empty();
            let what = format!("{} faces {:.6} {:?} {:?} (one feature {} faces {:.6} {:?} {:?})", got.faces, got.volume, got.errs, got.warns, want.faces, want.volume, want.errs, want.warns);
            let is_full = !extra.is_empty() && got.errs.is_empty() && got.faces == full.faces && (got.volume - full.volume).abs() < 5e-5;
            rows.push((tag, if same && !step { Row::Same } else if step { Row::Warned(what) } else if is_full { Row::Full } else { Row::Differs(what) }));
        }
    }
    rows
}

fn print(name: &str, rows: &[(String, Row)]) {
    if std::env::var("SPLITS").is_err() {
        return;
    }
    for (tag, row) in rows {
        match row {
            Row::Same => eprintln!("{name} {tag:8} same"),
            Row::Full => eprintln!("{name} {tag:8} full corner"),
            Row::Warned(w) => eprintln!("{name} {tag:8} WARNED {w}"),
            Row::Differs(w) => eprintln!("{name} {tag:8} DIFFERS {w}"),
        }
    }
}

#[test]
fn box_corner_splits() {
    let (base, pick) = box_part();
    let rows = table(&base, pick, &["abv", "ab", "av", "bv"], 0.4, "");
    print("box", &rows);
    let bad: Vec<&String> = rows.iter().filter(|(_, r)| !matches!(r, Row::Same)).map(|(t, _)| t).collect();
    assert!(bad.is_empty(), "{bad:?}");
}

/// The step's table. `S` the one-feature part; `F` (with `propagate`) the one-feature part of all three edges (see
/// [`Row::Full`]); `W` built as before with `filletCornerStep` or an error. Each split is compared with one feature of its
/// edges in the split's order. The `W` rows without `propagate`: the rim and one inside edge, the other inside edge
/// sharp, in either order. The part they should give is well defined, but our one fillet of that pair is not: it depends
/// on the order of its picks (`ch` 15 faces, `hc` 14) and leaves part of a tool standing (a bug of that build), so the
/// run does not round them together and the split is no sound reference to match either. With `propagate`, a later
/// pick that an earlier fillet's tangent chain took already is found rounded and left out, so every split of the three
/// edges gives the one-feature corner (`blend_fillet_split_propagate.rs`).
const STEP: [(&str, &str); 36] = [
    ("c h v", "S"), ("c v h", "S"), ("c hv", "S"), ("h c v", "S"), ("h v c", "S"), ("h cv", "S"), ("ch v", "S"), ("v c h", "S"),
    ("v h c", "S"), ("v ch", "S"), ("cv h", "S"), ("hv c", "S"), ("c h", "W"), ("h c", "W"), ("c v", "W"), ("v c", "W"),
    ("h v", "S"), ("v h", "S"),
    ("c h v", "S"), ("c v h", "S"), ("c hv", "S"), ("h c v", "S"), ("h v c", "S"), ("h cv", "S"), ("ch v", "S"), ("v c h", "S"),
    ("v h c", "S"), ("v ch", "S"), ("cv h", "S"), ("hv c", "S"), ("c h", "F"), ("h c", "F"), ("c v", "F"), ("v c", "F"),
    ("h v", "F"), ("v h", "F"),
];

#[test]
fn step_corner_splits() {
    let (base, pick) = step_part();
    let mut rows = vec![];
    for extra in ["", r#","propagate":true"#] {
        let t = table(&base, pick, &["chv", "ch", "cv", "hv"], 3.0, extra);
        print(&format!("step{extra}"), &t);
        rows.extend(t);
    }
    assert_eq!(rows.len(), STEP.len());
    let mut bad = vec![];
    for ((tag, row), (want_tag, want)) in rows.iter().zip(STEP) {
        assert_eq!(tag, want_tag);
        let got = match row {
            Row::Same => "S",
            Row::Full => "F",
            Row::Warned(_) => "W",
            Row::Differs(w) => {
                bad.push(format!("{tag}: differs silently: {w}"));
                continue;
            }
        };
        if got != want {
            bad.push(format!("{tag}: {got}, expected {want}"));
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

/// A regen continued from the cache after any feature of a step split builds what a cold regen builds, warnings included.
#[test]
fn step_splits_resumed_from_the_cache() {
    struct Snaps(Vec<(usize, ck_model::features::BrepSnap, regen::RegenResult, Vec<(String, (ck_core::linalg::Vec3, ck_core::linalg::Vec3))>)>);
    impl regen::Checkpoint for Snaps {
        fn after(&mut self, index: usize, _ran: bool, state: &regen::RegenState, exec: &mut dyn regen::FeatureExec) {
            if let Some(s) = exec.save(self.0.last().map(|x| &x.1)) {
                self.0.push((index, s, state.result.clone(), state.axes.clone()));
            }
        }
    }
    let (base, pick) = step_part();
    let summary = |res: &regen::RegenResult, br: &Brep| {
        let b = br.body.as_ref().unwrap();
        let mut faces: Vec<String> = b.face_ids().map(|f| b.face_id_str(f)).collect();
        faces.sort();
        let warns: Vec<String> = res.warnings.iter().map(|w| format!("{}:{}", w.feature, w.error.code)).collect();
        (faces, warns, (ck_topo::mass::mass_props(b).volume * 1e6).round())
    };
    let mut parts = vec![];
    for split in [&["c", "h", "v"][..], &["c", "h"], &["v", "h"], &["h", "c"]] {
        let mut f = String::new();
        for (i, s) in split.iter().enumerate() {
            let es: Vec<&str> = s.chars().map(pick).collect();
            f += &format!(r#",{{"type":"fillet","id":"G{}","radius":3,"edges":[{}]}}"#, i + 1, es.join(","));
        }
        parts.push((format!("{split:?}"), format!(r#"{{"format":"ck-part","version":1,"features":[{base}{f}]}}"#)));
    }
    // the boss's foot after its vertical edges, then another fillet (`boss_foot_then_another_fillet`)
    for (third, extra) in [(PLATE_CORNER, ""), (ROUND_TOP_ARC, r#","propagate":true"#)] {
        let f = format!(
            r#",{{"type":"fillet","id":"G1","radius":2,"edges":[{BOSS_VERTICALS}]}},{{"type":"fillet","id":"G2","radius":2,"propagate":true,"edges":[{BOSS_BASE}]}},{{"type":"fillet","id":"G3","radius":2{extra},"edges":[{third}]}}"#
        );
        parts.push((format!("boss {third}{extra}"), format!(r#"{{"format":"ck-part","version":1,"features":[{}{f}]}}"#, boss_part())));
    }
    for (split, part) in &parts {
        let part = Part::parse(part).unwrap();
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

/// A plate 60 x 40 x 10 with a boss 20 x 20 standing 10 on it: `v` a vertical edge of the boss, `b` a base edge (concave)
/// at its foot, `B` the boss's four vertical edges.
fn boss_part() -> String {
    format!(
        r#"{},{{"type":"extrude","id":"F3","op":"add","sketch":"F1","end":"blind","depth":10}},{},{{"type":"extrude","id":"F5","op":"add","sketch":"F4","end":"blind","depth":20}}"#,
        rect("F1", (0.0, 0.0), (60.0, 40.0)),
        rect("F4", (20.0, 10.0), (40.0, 30.0))
    )
}

const BOSS_VERTICALS: &str = r#"{"faces":["F5.S.e1","F5.S.e2"],"at":[40,15,-10]},{"faces":["F5.S.e2","F5.S.e3"],"at":[40,15,-30]},{"faces":["F5.S.e3","F5.S.e4"],"at":[20,15,-30]},{"faces":["F5.S.e4","F5.S.e1"],"at":[20,15,-10]}"#;
const BOSS_BASE: &str = r#"{"faces":["F3.C1","F5.S.e1"],"at":[30,10,-10]}"#;
const BOSS_VERTICAL: &str = r#"{"faces":["F5.S.e1","F5.S.e2"],"at":[40,15,-10]}"#;

fn boss_regen(fillets: &[(&str, &str)]) -> (Vec<String>, Vec<String>, f64, Vec<String>) {
    let f: String = fillets.iter().enumerate().map(|(i, (edges, extra))| format!(r#",{{"type":"fillet","id":"G{}","radius":2{extra},"edges":[{edges}]}}"#, i + 1)).collect();
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{}{f}]}}"#, boss_part())).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    let b = br.body.as_ref().unwrap();
    let mut faces: Vec<String> = b.face_ids().map(|f| format!("{} {}", b.face_id_str(f), format!("{:?}", b.face(f).surface).split(' ').next().unwrap_or(""))).collect();
    faces.sort();
    let warns = res.warnings.iter().map(|w| format!("{}:{}", w.feature, w.error.code)).collect();
    let errs = res.errors.iter().map(|w| format!("{}:{}", w.feature, w.error.code)).collect();
    (faces, warns, ck_topo::mass::mass_props(b).volume, errs)
}

/// The boss's vertical edges rounded, then one base edge with `propagate`: its tangent chain runs round the foot of the
/// boss (base edges and the arcs at the foot of the vertical rounds) and gives the part on its own. It must not join the
/// run, which gave the same solid with other face names (`G2.B1` a cylinder, `G2.B4..B7` gone): saved references to its
/// faces would have moved. Names, kinds, volume and face count as on main.
#[test]
fn boss_foot_after_its_vertical_edges_keeps_its_names() {
    let (faces, warns, v, errs) = boss_regen(&[(BOSS_VERTICALS, ""), (BOSS_BASE, r#","propagate":true"#)]);
    assert!(errs.is_empty() && warns.is_empty(), "{errs:?} {warns:?}");
    assert!((v - 28033.798325610).abs() < 1e-6, "{v}");
    let g2: Vec<&str> = faces.iter().filter(|f| f.starts_with("G2.")).map(|f| f.as_str()).collect();
    assert_eq!(
        g2,
        ["G2.B0 Cylinder", "G2.B1 Torus", "G2.B2 Torus", "G2.B3 Cylinder", "G2.B4 Cylinder", "G2.B5 Torus", "G2.B6 Torus", "G2.B7 Cylinder"],
        "{faces:?}"
    );
    assert_eq!(faces.len(), 23, "{faces:?}");
}

/// A base edge of the boss, then the vertical edge at its end: built as before (28010.300888, 14 faces), with
/// `filletCornerStep` on the vertical edge. Part of a tool stays standing (`G2.C0`), and one fillet of the pair is no sound
/// reference either (it leaves `G1.C0`), so the split is not matched to it.
#[test]
fn boss_base_edge_then_vertical_edge() {
    let (faces, warns, v, errs) = boss_regen(&[(BOSS_BASE, ""), (BOSS_VERTICAL, "")]);
    assert!(errs.is_empty(), "{errs:?}");
    assert_eq!(warns, ["G2:filletCornerStep"]);
    assert!((v - 28010.300888156).abs() < 1e-6, "{v}");
    assert_eq!(faces.len(), 14);
}

const PLATE_CORNER: &str = r#"{"faces":["F3.S.e1","F3.S.e4"],"at":[0,5,0]}"#;
const ROUND_TOP_ARC: &str = r#"{"faces":["G1.B0","F5.C1"],"at":[39.414,20,-10.586]}"#;

/// The boss's foot after its vertical edges (above), then one more plain fillet (a corner of the plate, or the top arc of a
/// vertical round, with and without `propagate`): the part, its names and its warnings (none) are those of the fillets
/// built one by one, whatever fillet follows.
#[test]
fn boss_foot_then_another_fillet() {
    for (third, extra, volume, n) in [(PLATE_CORNER, "", 28025.214252146, 24), (ROUND_TOP_ARC, "", 28027.703930508, 28), (ROUND_TOP_ARC, r#","propagate":true"#, 27970.482675031, 31)] {
        let (faces, warns, v, errs) = boss_regen(&[(BOSS_VERTICALS, ""), (BOSS_BASE, r#","propagate":true"#), (third, extra)]);
        assert!(errs.is_empty() && warns.is_empty(), "{third}{extra}: {errs:?} {warns:?}");
        assert!((v - volume).abs() < 1e-6 && faces.len() == n, "{third}{extra}: {v} {faces:?}");
        let g2: Vec<&str> = faces.iter().filter(|f| f.starts_with("G2.")).map(|f| f.as_str()).collect();
        assert_eq!(
            g2,
            ["G2.B0 Cylinder", "G2.B1 Torus", "G2.B2 Torus", "G2.B3 Cylinder", "G2.B4 Cylinder", "G2.B5 Torus", "G2.B6 Torus", "G2.B7 Cylinder"],
            "{third}{extra}: {faces:?}"
        );
    }
}
