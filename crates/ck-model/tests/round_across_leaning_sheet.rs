//! Upright corner edges of a thin sheet that leans: each is as long as the sheet is thick there, and the lines a round touches
//! its two walls along lie further along the edge's direction, past the edge's own ends. The rounds used to be refused as
//! running off their faces once that shift passed half the thickness.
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

/// A sheet 60 x 40 in plan and 2 thick upright, leaning `lean` degrees along x, with an upright window from (15, 10) to (45, 30).
fn sheet(lean: f64) -> Vec<String> {
    let h = 60.0 * f64::to_radians(lean).tan();
    let lines = |n: usize| (1..=n).map(|i| format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{}"}}"#, i % n + 1)).collect::<Vec<_>>().join(",");
    vec![
        format!(
            r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"p1","x":0,"y":0}},{{"id":"p2","x":60,"y":{h}}},{{"id":"p3","x":60,"y":{}}},{{"id":"p4","x":0,"y":2}}],"entities":[{}],"constraints":[]}}"#,
            h + 2.0,
            lines(4)
        ),
        r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":40}"#.to_string(),
        r#"{"type":"plane","id":"F3","mode":"frame","origin":[0,-10,0],"xDir":[1,0,0],"yDir":[0,0,1]}"#.to_string(),
        format!(
            r#"{{"type":"sketch","id":"F4","plane":{{"kind":"feature","id":"F3"}},"points":[{{"id":"p1","x":15,"y":10}},{{"id":"p2","x":45,"y":10}},{{"id":"p3","x":45,"y":30}},{{"id":"p4","x":15,"y":30}}],"entities":[{}],"constraints":[]}}"#,
            lines(4)
        ),
        r#"{"type":"extrude","id":"F5","op":"cut","sketch":"F4","end":"mid","depth":200}"#.to_string(),
    ]
}

#[test]
fn rounds_on_the_upright_corners_of_a_leaning_sheet_take_their_exact_volume() {
    let mut bad = vec![];
    let vol = |b: &Body| ck_topo::mass::mass_props(b).volume;
    for lean in [0.0, 5.0, 20.0, 40.0, 60.0] {
        let base = sheet(lean);
        let (e0, before) = build(&base);
        assert!(e0.is_empty(), "{e0:?}");
        // (the upright edges: the window's corners, concave, and the sheet's own, convex)
        let picks = |window: bool| -> Vec<String> {
            before
                .edge_ids()
                .filter(|&e| {
                    let (p, q) = (before.vertex(before.edge(e).v0).p, before.vertex(before.edge(e).v1).p);
                    (p.x - q.x).abs() < 1e-9 && (p.z - q.z).abs() < 1e-9 && (p.x > 1.0 && p.x < 59.0) == window
                })
                .map(|e| {
                    let (f, m) = (before.edge_faces(e), before.edge_mid(e));
                    format!(r#"{{"faces":["{}","{}"],"at":[{},{},{}]}}"#, before.face_id_str(f[0]), before.face_id_str(f[1]), m.x, m.y, m.z)
                })
                .collect()
        };
        for window in [true, false] {
            let all = picks(window);
            assert_eq!(all.len(), 4, "lean {lean}");
            for r in [1.0, 5.0] {
                for sel in all.iter().map(|p| vec![p.clone()]).chain([all.clone()]) {
                    let at = format!("lean {lean}, {} corner(s) of the {}, r {r}", sel.len(), if window { "window" } else { "sheet" });
                    let mut f = base.clone();
                    f.push(format!(r#"{{"type":"fillet","id":"F9","radius":{r},"edges":[{}]}}"#, sel.join(",")));
                    let (errs, body) = build(&f);
                    if !errs.is_empty() {
                        bad.push(format!("{at}: {errs:?}"));
                        continue;
                    }
                    // (every line across the sheet is 2 long)
                    let want = (1.0 - std::f64::consts::FRAC_PI_4) * r * r * 2.0 * sel.len() as f64 * if window { 1.0 } else { -1.0 };
                    let got = vol(&body) - vol(&before);
                    let issues = ck_check::validate(&body, 1e-6).len();
                    let own = body.face_ids().filter(|&f| body.face_id_str(f).starts_with("F9.")).count();
                    if (got - want).abs() > 1e-6 * vol(&before) || issues != 0 || own != sel.len() {
                        bad.push(format!("{at}: {got:.6} not {want:.6}, {own} faces of its own, {issues} faults"));
                    }
                }
            }
        }
    }
    assert!(bad.is_empty(), "{} of 100:\n{}", bad.len(), bad.join("\n"));
}

/// A tube wall (radii 38 and 40, a cone growing by `k` per unit of height, 60 high about y) with a window cut straight through it
/// along x: 15 to 45 up, from `y0` to `y0 + 14` across at the bottom, each side leaning out by `lean` degrees from there up.
fn tube(k: f64, y0: f64, lean: f64) -> Vec<String> {
    let lines = |n: usize| (1..=n).map(|i| format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{}"}}"#, i % n + 1)).collect::<Vec<_>>().join(",");
    vec![
        format!(
            r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"p1","x":38,"y":0}},{{"id":"p2","x":40,"y":0}},{{"id":"p3","x":{},"y":60}},{{"id":"p4","x":{},"y":60}},{{"id":"a","x":0,"y":0}},{{"id":"b","x":0,"y":10}}],"entities":[{},{{"type":"line","id":"ax","p1":"a","p2":"b","construction":true}}],"constraints":[]}}"#,
            40.0 + 60.0 * k,
            38.0 + 60.0 * k,
            lines(4)
        ),
        r#"{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","angle":360}"#.to_string(),
        r#"{"type":"plane","id":"F3","mode":"frame","origin":[60,0,0],"xDir":[0,0,1],"yDir":[0,1,0]}"#.to_string(),
        format!(
            r#"{{"type":"sketch","id":"F4","plane":{{"kind":"feature","id":"F3"}},"points":[{{"id":"p1","x":{y0},"y":15}},{{"id":"p2","x":{y1},"y":15}},{{"id":"p3","x":{},"y":45}},{{"id":"p4","x":{},"y":45}}],"entities":[{}],"constraints":[]}}"#,
            y0 + 14.0 + 30.0 * f64::to_radians(lean).tan(),
            y0 - 30.0 * f64::to_radians(lean).tan(),
            lines(4),
            y1 = y0 + 14.0
        ),
        r#"{"type":"extrude","id":"F5","op":"cut","sketch":"F4","end":"mid","depth":100}"#.to_string(),
    ]
}

#[test]
fn rounds_in_the_corners_of_a_window_in_a_tube_wall_take_their_exact_volume() {
    let mut bad = vec![];
    let vol = |b: &Body| ck_topo::mass::mass_props(b).volume;
    for (k, y0, lean) in [
        (0.0, -7.0, 0.0),
        (0.0, 5.0, 0.0),
        (0.0, 18.0, 0.0),
        (0.1, -7.0, 0.0),
        (0.1, 18.0, 0.0),
        (0.5, 5.0, 0.0),
        (-0.3, 5.0, 0.0),
        (0.0, 5.0, 2.0),
        (0.7, 5.0, 2.0),
        (0.5, -7.0, -2.0),
        (0.1, 12.0, 10.0),
        (-0.3, 3.0, -4.0),
    ] {
        let base = tube(k, y0, lean);
        let (e0, before) = build(&base);
        assert!(e0.is_empty(), "{e0:?}");
        // the corner edges along x, with the window's side of each
        let corners: Vec<(f64, f64, String)> = before
            .edge_ids()
            .filter_map(|e| {
                let (p, q) = (before.vertex(before.edge(e).v0).p, before.vertex(before.edge(e).v1).p);
                let (f, m) = (before.edge_faces(e), before.edge_mid(e));
                ((p.x - q.x).abs() > 1.0 && (p.y - q.y).abs() < 1e-9 && (p.z - q.z).abs() < 1e-9 && f.len() == 2)
                    .then(|| (p.z, p.y, format!(r#"{{"faces":["{}","{}"],"at":[{},{},{}]}}"#, before.face_id_str(f[0]), before.face_id_str(f[1]), m.x, m.y, m.z)))
            })
            .collect();
        assert_eq!(corners.len(), 4, "k {k} y0 {y0} lean {lean}");
        for r in [1.0, 5.0] {
            // the piece a corner gains: between its two sides and the arc, each line along x as long as the wall is there
            let want_at = |y: f64, z: f64| -> f64 {
                let (sy, sz) = (if y < y0 + 7.0 { 1.0 } else { -1.0 }, if z < 30.0 { 1.0 } else { -1.0 });
                // (the unit directions of the two sides away from the corner, and half the angle between them)
                let (t, u) = (f64::to_radians(lean).tan(), (sy, 0.0));
                let l = (1.0 + t * t).sqrt();
                let w = (-sy * t * sz / l, sz / l);
                let half = 0.5 * (u.0 * w.0 + u.1 * w.1).acos();
                let (ax, reach) = (((u.0 + w.0) / (2.0 * half.cos()), (u.1 + w.1) / (2.0 * half.cos())), r / half.sin());
                let n2 = (-ax.1, ax.0);
                let (n, mut v) = (4000, 0.0);
                // (fans from the corner to the arc: the distance to it at the angle `g` off the middle)
                for i in 0..n {
                    let g = half * (2.0 * (i as f64 + 0.5) / n as f64 - 1.0);
                    let d = reach * g.cos() - (r * r - (reach * g.sin()).powi(2)).sqrt();
                    for j in 0..50 {
                        let q = d * (j as f64 + 0.5) / 50.0;
                        let (py, pz) = (y + q * (ax.0 * g.cos() + n2.0 * g.sin()), z + q * (ax.1 * g.cos() + n2.1 * g.sin()));
                        v += q * (d / 50.0) * (2.0 * half / n as f64) * (((40.0 + k * pz).powi(2) - py * py).sqrt() - ((38.0 + k * pz).powi(2) - py * py).sqrt());
                    }
                }
                v
            };
            for sel in corners.iter().map(|c| vec![c.clone()]).chain([corners.clone()]) {
                let at = format!("cone {k}, window from {y0} lean {lean}, r {r}, {} corner(s) at ({}, {})", sel.len(), sel[0].0, sel[0].1);
                let mut f = base.clone();
                f.push(format!(r#"{{"type":"fillet","id":"F9","radius":{r},"edges":[{}]}}"#, sel.iter().map(|c| c.2.clone()).collect::<Vec<_>>().join(",")));
                let (errs, body) = build(&f);
                if !errs.is_empty() {
                    bad.push(format!("{at}: {errs:?}"));
                    continue;
                }
                let want: f64 = sel.iter().map(|c| want_at(c.0, c.1)).sum();
                let got = vol(&body) - vol(&before);
                let issues = ck_check::validate(&body, 1e-6).len();
                let own = body.face_ids().filter(|&f| body.face_id_str(f).starts_with("F9.")).count();
                if (got - want).abs() > 1e-4 * want + 1e-7 * vol(&before) || issues != 0 || own != sel.len() {
                    bad.push(format!("{at}: {got:.6} not {want:.6}, {own} faces of its own, {issues} faults"));
                }
            }
        }
    }
    assert!(bad.is_empty(), "{} of 120:\n{}", bad.len(), bad.join("\n"));
}
