//! Rounds on the top rim of a profile of a spline, a line, a spline and a three-point arc (sharp joins of about 90 degrees),
//! extruded 20 mm: every subset of the four rim edges at several radii.
//! `SPLINE_ARC_RIM_PROBE=1` prints a table (subset x radius: ok / error) instead of asserting.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;

struct Exec(Brep);
impl regen::FeatureExec for Exec {
    fn face_count(&self) -> Option<usize> {
        self.0.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.0.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.0.exec(s, f)
    }
}

const SKETCH: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},
 "points":[{"id":"O","x":0,"y":0,"fixed":true},{"id":"A","x":0,"y":0},{"id":"s1","x":20,"y":18},{"id":"B","x":40,"y":10},
  {"id":"C","x":40,"y":40},{"id":"s2","x":20,"y":32},{"id":"D","x":0,"y":40},{"id":"M","x":15,"y":20}],
 "entities":[{"id":"e1","type":"spline","pts":["A","s1","B"],"closed":false},{"id":"e2","type":"line","p1":"B","p2":"C"},
  {"id":"e3","type":"spline","pts":["C","s2","D"],"closed":false},{"id":"e4","type":"arc","c":"M","p1":"D","p2":"A"}],
 "constraints":[]}"#;

/// The top rim edges: side face and a point on the edge.
const RIM: [(&str, [f64; 3]); 4] = [
    ("F2.S.e1", [17.769461487768297, 20.0, -17.53116382235347]),
    ("F2.S.e2", [40.0, 20.0, -25.0]),
    ("F2.S.e3", [20.0, 20.0, -32.0]),
    ("F2.S.e4", [-10.0, 20.0, -20.0]),
];

fn part(sel: &[usize], r: f64) -> String {
    part_of("fillet", "radius", sel, r)
}

fn part_of(kind: &str, field: &str, sel: &[usize], r: f64) -> String {
    let edges: Vec<String> = sel.iter().map(|&i| {
        let (f, p) = RIM[i];
        format!(r#"{{"faces":["F2.C1","{f}"],"at":[{},{},{}]}}"#, p[0], p[1], p[2])
    }).collect();
    format!(
        r#"{{"format":"ck-part","version":1,"bodyRules":2,"name":"Mix","features":[{SKETCH},
 {{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20}},
 {{"type":"{kind}","id":"F3","{field}":{r},"edges":[{}]}}],"seq":4,"rollback":null,"material":"steel","counters":{{}}}}"#,
        edges.join(",")
    )
}

/// A chamfer on part of the rim: built, valid, the same in both pick orders.
#[test]
fn part_of_the_rim_chamfers_in_place() {
    for sel in [&[0usize, 3][..], &[0, 1, 2]] {
        let mut vols = vec![];
        for s in [sel.to_vec(), reversed(sel)] {
            let part = Part::parse(&part_of("chamfer", "distance", &s, 2.0)).unwrap();
            let mut ex = Exec(Brep::new());
            let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
            let errs: Vec<String> = res.errors.iter().map(|e| e.error.describe()).collect();
            let b = ex.0.body.as_ref().unwrap();
            assert!(errs.is_empty(), "{s:?}: {errs:?}");
            assert!(ck_check::validate(b, 1e-6).is_empty(), "{s:?}: {:?}", ck_check::validate(b, 1e-6));
            vols.push(ck_topo::mass::mass_props(b).volume);
        }
        assert!((vols[0] - vols[1]).abs() < 1e-6, "{sel:?}: {vols:?}");
        // (a chamfer removes r^2 / 2 per unit of rim: a little less where two meet in a mitre)
        let (_, v_base, _) = run_issues_base();
        let est = 0.5 * 4.0 * sel.iter().map(|&i| rim_lengths()[i]).sum::<f64>();
        assert!((v_base - vols[0] - est).abs() < 0.03 * est, "{sel:?}: removed {}, estimate {est}", v_base - vols[0]);
    }
}

/// (errors, volume, validate issues)
fn run(sel: &[usize], r: f64) -> (Vec<String>, f64, usize) {
    let (e, v, i) = run_issues(sel, r);
    (e, v, i.len())
}

/// (errors, volume, `ck_check::validate` issues of the result)
fn run_issues(sel: &[usize], r: f64) -> (Vec<String>, f64, Vec<String>) {
    let part = Part::parse(&part(sel, r)).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs = res.errors.iter().map(|e| format!("{} {}", e.feature, e.error.describe())).collect();
    let b = ex.0.body.as_ref().unwrap();
    (errs, ck_topo::mass::mass_props(b).volume, ck_check::validate(b, 1e-6).iter().map(|i| format!("{i:?}")).collect())
}

const SETS: [(&str, &[usize]); 15] = [
    ("only0", &[0]),
    ("only1", &[1]),
    ("only2", &[2]),
    ("only3", &[3]),
    ("splines", &[0, 2]),
    ("splineLine", &[0, 1]),
    ("splineArc", &[0, 3]),
    ("lineArc", &[1, 3]),
    ("splinesLine", &[0, 1, 2]),
    ("splinesArc", &[0, 2, 3]),
    ("all", &[0, 1, 2, 3]),
    ("arcSpline", &[3, 0]),
    ("lineSplines", &[1, 0, 2]),
    ("splinesLineRev", &[2, 1, 0]),
    ("arcSplines", &[3, 0, 2]),
];

#[test]
fn probe() {
    if std::env::var_os("SPLINE_ARC_RIM_PROBE").is_none() {
        return;
    }
    let only = std::env::var("SPLINE_ARC_RIM_SET").ok();
    let radii: Vec<f64> = std::env::var("SPLINE_ARC_RIM_R").ok().map_or(vec![2.0, 5.0, 6.0, 7.0, 8.0, 9.0], |s| s.split(',').map(|x| x.parse().unwrap()).collect());
    for (name, sel) in SETS {
        if only.as_deref().is_some_and(|o| o != name) {
            continue;
        }
        for &r in &radii {
            let t = std::time::Instant::now();
            let (e, v, n) = run_issues(sel, r);
            let e: Vec<String> = e.iter().map(|s| s.chars().take(700).collect()).collect();
            let n: Vec<String> = n.iter().map(|s| s.chars().take(300).collect()).collect();
            println!("PROBE {name}-r{r}: {} vol {v:.3} issues {n:?} ({:.2}s) {e:?}", if e.is_empty() { "ok" } else { "ERR" }, t.elapsed().as_secs_f64());
        }
    }
}

/// A pick of each set, in another order (the result must not depend on it).
fn reversed(sel: &[usize]) -> Vec<usize> {
    sel.iter().rev().copied().collect()
}

/// Rounds on part of the rim, where a rounded edge meets one that is not at a sharp corner (the round ends on that edge's wall):
/// every set builds a valid solid, the same in every pick order. Volumes against the free-form (tool and boolean) build of the
/// sets it made before the rim builder took part of a rim (within 0.05 mm3), and for the mixed sets against the rounds' section
/// times the rim length (the round of a sharp-cornered rim removes `(1 - pi/4) r^2` per unit of its wall contact, plus or minus
/// a little on curved stretches and less where two rounds overlap at a mitre, a share that grows with r: within 1.5 r %).
#[test]
fn part_of_a_sharp_cornered_rim_rounds_in_place() {
    let (_, v_base, _) = run_issues_base();
    // (set, radius, the free-form build's volume)
    let refs: [(&[usize], f64, f64); 8] = [
        (&[0], 2.0, 22983.738),
        (&[0], 5.0, 22755.840),
        (&[0], 9.0, 22137.633),
        (&[2], 5.0, 22787.571),
        (&[0, 2], 2.0, 22945.969),
        (&[0, 2], 5.0, 22516.819),
        (&[0, 1], 2.0, 22959.356),
        (&[0, 1], 5.0, 22616.230),
    ];
    for (sel, r, want) in refs {
        let (e, v, n) = run(sel, r);
        assert!(e.is_empty() && n == 0, "{sel:?} r{r}: {e:?} issues {n}");
        assert!((v - want).abs() < 0.05, "{sel:?} r{r}: volume {v}, the free-form build {want}");
    }
    // rim lengths of the four edges (wall contact = the rim moved down the wall)
    let lens = rim_lengths();
    for sel in [&[0usize, 3][..], &[0, 1, 2], &[0, 2, 3], &[1, 3], &[3, 0, 1]] {
        for r in [2.0, 5.0] {
            let (e, v, n) = run(sel, r);
            assert!(e.is_empty() && n == 0, "{sel:?} r{r}: {e:?} issues {n}");
            let (e2, v2, n2) = run(&reversed(sel), r);
            assert!(e2.is_empty() && n2 == 0, "{sel:?} reversed r{r}: {e2:?} issues {n2}");
            assert!((v - v2).abs() < 1e-6, "{sel:?} r{r}: {v} in one pick order, {v2} in the other");
            let est = (1.0 - std::f64::consts::FRAC_PI_4) * r * r * sel.iter().map(|&i| lens[i]).sum::<f64>();
            let removed = v_base - v;
            assert!((removed - est).abs() < 0.015 * r * est, "{sel:?} r{r}: removed {removed}, estimate {est}");
        }
    }
}

/// The two splines are 14 mm apart at the narrowest: a set that rounds both and the arc between them cannot take a radius of 7 or
/// more (the cap between the rounds would vanish), and says so with the largest radius that builds, which does build.
#[test]
fn a_round_wider_than_the_neck_names_a_size_that_builds() {
    for r in [7.0, 9.0] {
        let part = Part::parse(&part(&[0, 2, 3], r)).unwrap();
        let mut ex = Exec(Brep::new());
        let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
        assert_eq!(res.errors.len(), 1, "r{r}: {:?}", res.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
        let d = res.errors[0].error.describe();
        assert!(d.starts_with("blendTooLarge"), "r{r}: {d}");
        let at = d.find("\"maxSize\"").unwrap_or_else(|| panic!("r{r}: no maxSize in {d}"));
        let tail = &d[at..];
        let v0 = tail.find("\"value\":").unwrap() + 8;
        let num: String = tail[v0..].chars().take_while(|c| c.is_ascii_digit() || *c == '.').collect();
        let m: f64 = num.parse().unwrap();
        assert!(m > 6.0 && m < 7.0, "r{r}: maxSize {m}");
        let (e, _, n) = run(&[0, 2, 3], m);
        assert!(e.is_empty() && n == 0, "r{r}: the offered {m} does not build: {e:?}");
    }
}

/// The volume of the extruded profile with no round (the fillet of one tiny pick would change it; regen the first two features).
fn run_issues_base() -> (Vec<String>, f64, usize) {
    let part = Part::parse(&part(&[0], 1.0)).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts { up_to: Some(2), ..RegenOpts::default() }, &mut ex);
    let errs: Vec<String> = res.errors.iter().map(|e| e.error.describe()).collect();
    let b = ex.0.body.as_ref().unwrap();
    (errs, ck_topo::mass::mass_props(b).volume, 0)
}

/// The lengths of the four top rim edges, in `RIM` order.
fn rim_lengths() -> [f64; 4] {
    let part = Part::parse(&part(&[0], 1.0)).unwrap();
    let mut ex = Exec(Brep::new());
    let _ = regen::regen(&part, &RegenOpts { up_to: Some(2), ..RegenOpts::default() }, &mut ex);
    let b = ex.0.body.as_ref().unwrap();
    let mut out = [0.0; 4];
    for (i, (side, at)) in RIM.iter().enumerate() {
        let p = ck_geom::Vec3::new(at[0], at[1], at[2]);
        let e = b
            .edge_ids()
            .filter(|&e| {
                let fs: Vec<String> = b.edge_faces(e).iter().map(|&f| b.face_id_str(f)).collect();
                fs.contains(&"F2.C1".to_string()) && fs.contains(&side.to_string())
            })
            .min_by(|&x, &y| b.edge_mid(x).dist(p).total_cmp(&b.edge_mid(y).dist(p)))
            .unwrap();
        let ed = b.edge(e);
        let n = 2000;
        out[i] = (0..n).map(|k| ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / n as f64).dist(ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * (k + 1) as f64 / n as f64))).sum();
    }
    out
}
