//! A convex straight edge that runs into a round or conical boss: its round (or chamfer) ends on the boss's wall at every
//! height of its section, and takes nothing from the boss.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

struct Exec(Brep);
impl FeatureExec for Exec {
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

fn build(features: &[String]) -> (Vec<String>, Body) {
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","))).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    (res.errors.iter().map(|e| format!("{} {}", e.feature, e.error.describe())).collect(), ex.0.body.clone().unwrap())
}

/// A plate 60 x 20 x 8 with a boss (radius 15 about (60, `cy`), a cone for `draft` degrees, 30 high) at its end: the plate's
/// top edge along the front (y = 0), 8 up, runs into the boss.
fn plate_and_boss(cy: f64, draft: f64) -> Vec<String> {
    let d = if draft != 0.0 { format!(r#","draft":{draft}"#) } else { String::new() };
    vec![
        r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"a","x":0,"y":0},{"id":"b","x":60,"y":0},{"id":"c","x":60,"y":20},{"id":"d","x":0,"y":20}],"entities":[{"type":"line","id":"e1","p1":"a","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"c"},{"type":"line","id":"e3","p1":"c","p2":"d"},{"type":"line","id":"e4","p1":"d","p2":"a"}],"constraints":[]}"#.to_string(),
        r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":8}"#.to_string(),
        format!(r#"{{"type":"sketch","id":"F3","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":60,"y":{cy}}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":15}}],"constraints":[]}}"#),
        format!(r#"{{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"blind","depth":30{d}}}"#),
    ]
}

#[test]
fn a_convex_round_or_chamfer_ends_on_the_boss_it_runs_into() {
    let mut bad = vec![];
    for (cy, draft) in [(4.0, 0.0), (4.0, 3.0), (4.0, 10.0), (-8.0, 0.0), (-8.0, 3.0), (-11.0, 0.0), (-11.0, 1.0), (10.0, 3.0), (12.0, 5.0)] {
        for (kind, r) in [("fillet", 1.0), ("fillet", 3.0), ("chamfer", 1.0), ("chamfer", 3.0)] {
            let at = format!("boss at y {cy} draft {draft}, {kind} {r}");
            let mut features = plate_and_boss(cy, draft);
            let (e0, before) = build(&features);
            assert!(e0.is_empty(), "{at}: {e0:?}");
            let e = before
                .edge_ids()
                .find(|&e| [before.vertex(before.edge(e).v0).p, before.edge_mid(e), before.vertex(before.edge(e).v1).p].iter().all(|w| (w.y - 8.0).abs() < 1e-6 && w.z.abs() < 1e-6))
                .unwrap_or_else(|| panic!("{at}: no edge"));
            let (f, m) = (before.edge_faces(e), before.edge_mid(e));
            let pick = format!(r#"{{"faces":["{}","{}"],"at":[{},{},{}]}}"#, before.face_id_str(f[0]), before.face_id_str(f[1]), m.x, m.y, m.z);
            features.push(if kind == "fillet" { format!(r#"{{"type":"fillet","id":"F9","radius":{r},"edges":[{pick}]}}"#) } else { format!(r#"{{"type":"chamfer","id":"F9","chamferType":"equal","distance":{r},"edges":[{pick}]}}"#) });
            let (errs, body) = build(&features);
            if !errs.is_empty() {
                bad.push(format!("{at}: {errs:?}"));
                continue;
            }
            // the strips of the corner cut off, each as long as the plate is there in front of the boss: `a` in from the front,
            // `h` down from the top
            let (n, t) = (2000, f64::to_radians(draft).tan());
            let mut want = 0.0;
            for i in 0..n {
                let (a, da, down) = if kind == "fillet" {
                    let (t0, t1) = (0.5 * std::f64::consts::PI * i as f64 / n as f64, 0.5 * std::f64::consts::PI * (i + 1) as f64 / n as f64);
                    let th = 0.5 * (t0 + t1);
                    (r * (1.0 - th.sin()), r * (t1.sin() - t0.sin()), r * (1.0 - th.cos()))
                } else {
                    let a = r * (i as f64 + 0.5) / n as f64;
                    (a, r / n as f64, r - a)
                };
                for j in 0..20 {
                    let h = 8.0 - down * (j as f64 + 0.5) / 20.0;
                    want += da * down / 20.0 * (60.0 - ((15.0 - h * t).powi(2) - (a - cy).powi(2)).sqrt());
                }
            }
            let vol = |b: &Body| ck_topo::mass::mass_props(b).volume;
            let got = vol(&before) - vol(&body);
            let issues = ck_check::validate(&body, 1e-6).len();
            let own = body.face_ids().filter(|&f| body.face_id_str(f).starts_with("F9.")).count();
            if (got - want).abs() > 2e-5 * want || issues != 0 || own != 1 {
                bad.push(format!("{at}: took {got:.5} not {want:.5}, {own} faces of its own, {issues} faults"));
            }
        }
    }
    assert!(bad.is_empty(), "{} of 36:\n{}", bad.len(), bad.join("\n"));
}
