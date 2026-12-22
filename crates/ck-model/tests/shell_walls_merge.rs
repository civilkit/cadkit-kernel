//! A 60 x 40 x 25 block with its vertical edges rounded to 8 (in the sketch) and the eight edges round its top face rounded
//! to r2, shelled inward open at the bottom with a wall of at least r2: the top rounds (four straight ones and the four
//! corner tori where they turn round the vertical rounds) are consumed, the cavity has sharp top edges and keeps the vertical
//! rounds less the wall (or sharp, when they are consumed too and the corners are spindle tori or balls). Volumes are closed form
//! (Pappus for the corner tori).
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use std::f64::consts::PI;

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

fn part(s: f64, rho: f64, r2: f64, t: f64) -> String {
    let (a, b, c) = (60.0 * s, 40.0 * s, 25.0 * s);
    let p = |id: &str, x: f64, y: f64| format!(r#"{{"id":"{id}","x":{x},"y":{y}}}"#);
    let pts = [
        p("a", rho, 0.0),
        p("b", a - rho, 0.0),
        p("cb", a - rho, rho),
        p("c", a, rho),
        p("d", a, b - rho),
        p("cd", a - rho, b - rho),
        p("e", a - rho, b),
        p("f", rho, b),
        p("cf", rho, b - rho),
        p("g", 0.0, b - rho),
        p("h", 0.0, rho),
        p("ch", rho, rho),
    ]
    .join(",");
    let sketch = format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{pts}],"entities":[{{"type":"line","id":"e1","p1":"a","p2":"b"}},{{"type":"arc","id":"e2","c":"cb","p1":"b","p2":"c"}},{{"type":"line","id":"e3","p1":"c","p2":"d"}},{{"type":"arc","id":"e4","c":"cd","p1":"d","p2":"e"}},{{"type":"line","id":"e5","p1":"e","p2":"f"}},{{"type":"arc","id":"e6","c":"cf","p1":"f","p2":"g"}},{{"type":"line","id":"e7","p1":"g","p2":"h"}},{{"type":"arc","id":"e8","c":"ch","p1":"h","p2":"a"}}],"constraints":[]}}"#
    );
    let k = rho * (1.0 - std::f64::consts::FRAC_1_SQRT_2);
    let at = [(0.5 * a, 0.0), (a - k, k), (a, 0.5 * b), (a - k, b - k), (0.5 * a, b), (k, b - k), (0.0, 0.5 * b), (k, k)];
    let edges = at.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"faces":["F2.C1","F2.S.e{}"],"at":[{x},{y},{c}]}}"#, i + 1)).collect::<Vec<_>>().join(",");
    format!(
        r#"{{"format":"ck-part","version":1,"features":[{sketch},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{c}}},{{"type":"fillet","id":"F3","radius":{r2},"edges":[{edges}]}},{{"type":"shell","id":"F4","faces":["F2.C0"],"thickness":{t}}}]}}"#
    )
}

fn want(s: f64, rho: f64, r2: f64, t: f64) -> f64 {
    let (a, b, c) = (60.0 * s, 40.0 * s, 25.0 * s);
    let area = r2 * r2 * (1.0 - PI / 4.0);
    let xb = r2 * (10.0 - 3.0 * PI) / (3.0 * (4.0 - PI));
    let outer = c * (a * b - (4.0 - PI) * rho * rho) - area * (2.0 * (a - 2.0 * rho) + 2.0 * (b - 2.0 * rho)) - area * 2.0 * PI * (rho - xb);
    // (vertical rounds no wider than the wall leave the cavity sharp)
    let k = (rho - t).max(0.0);
    let cavity = (c - t) * ((a - 2.0 * t) * (b - 2.0 * t) - (4.0 - PI) * k * k);
    outer - cavity
}

fn run(s: f64, rho: f64, r2: f64, t: f64) -> Result<f64, String> {
    let part = Part::parse(&part(s, rho, r2, t)).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs: Vec<String> = res.errors.iter().map(|e| e.error.describe()).collect();
    if !errs.is_empty() {
        return Err(errs.join("; "));
    }
    let b = ex.0.body.as_ref().ok_or("no body")?;
    let issues = ck_topo::check::check(b, 1e-6);
    if !issues.is_empty() || b.lump_ids().count() != 1 {
        return Err(format!("{} issues, {} lumps", issues.len(), b.lump_ids().count()));
    }
    Ok(ck_topo::mass::mass_props(b).volume)
}

#[test]
fn crown_rounds_consumed_by_the_wall_build_exactly() {
    let mut fails = vec![];
    for (s, rho, r2, t) in [(1.0, 8.0, 2.99, 3.0), (1.0, 8.0, 3.0, 3.0), (1.0, 8.0, 2.9999, 3.0), (1.0, 8.0, 3.0, 5.0), (0.01, 0.08, 0.0299, 0.03), (0.01, 0.08, 0.03, 0.05), (0.01, 0.04, 0.02, 0.06), (0.01, 0.05, 0.05, 0.05)] {
        let w = want(s, rho, r2, t);
        match run(s, rho, r2, t) {
            Ok(v) => {
                eprintln!("DIAG s={s} rho={rho} r2={r2} t={t}: {v:.12} vs {w:.12}");
                if !((v - w).abs() <= 1e-8 * w) {
                    fails.push(format!("r2={r2} t={t}: volume {v} vs {w}"));
                }
            }
            Err(e) => {
                eprintln!("DIAG s={s} rho={rho} r2={r2} t={t}: {e}");
                fails.push(format!("r2={r2} t={t}: {e}"));
            }
        }
    }
    assert!(fails.is_empty(), "{fails:#?}");
}

/// A cylinder of radius 20 s, height 30 s, its top rim chamfered 3 s on the top face and 4 s down the side, shelled open at the
/// bottom with a wall of at least 6 s: the chamfer's cone, moved in by the wall, passes outside the corner where the moved top
/// and side meet, so the cavity is the plain cylinder of radius 20 s - t up to 30 s - t (the cone face is consumed).
fn chamfer_cap(s: f64, t: f64) -> Result<f64, String> {
    let (r, h, d1, d2) = (20.0 * s, 30.0 * s, 3.0 * s, 4.0 * s);
    let text = format!(
        r#"{{"format":"ck-part","version":1,"features":[{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"c0","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c0","r":{r}}}],"constraints":[]}},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{h}}},{{"type":"chamfer","id":"F3","chamferType":"distances","distance":{d1},"distance2":{d2},"face":"F2.C1","edges":[{{"faces":["F2.C1","F2.S.e1"],"at":[{r},0,{h}]}}]}},{{"type":"shell","id":"F4","faces":["F2.C0"],"thickness":{t}}}]}}"#
    );
    let part = Part::parse(&text).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs: Vec<String> = res.errors.iter().map(|e| e.error.describe()).collect();
    if !errs.is_empty() {
        return Err(errs.join("; "));
    }
    let b = ex.0.body.as_ref().ok_or("no body")?;
    let issues = ck_topo::check::check(b, 1e-6);
    if !issues.is_empty() || b.lump_ids().count() != 1 {
        return Err(format!("{} issues, {} lumps", issues.len(), b.lump_ids().count()));
    }
    Ok(ck_topo::mass::mass_props(b).volume)
}

#[test]
fn chamfer_consumed_by_the_wall_builds_exactly() {
    let mut fails = vec![];
    for (s, t) in [(1.0, 6.5), (1.0, 6.0001), (0.01, 0.0601), (0.01, 0.06002), (0.01, 0.065)] {
        let (r, h) = (20.0 * s, 30.0 * s);
        // the chamfer ring: a right triangle 3 s x 4 s whose centroid is 1 s in from the rim (Pappus)
        let w = PI * r * r * h - 2.0 * PI * (19.0 * s) * (6.0 * s * s) - PI * (r - t) * (r - t) * (h - t);
        match chamfer_cap(s, t) {
            Ok(v) => {
                eprintln!("DIAG chamfer s={s} t={t}: {v:.12} vs {w:.12}");
                if !((v - w).abs() <= 1e-8 * w) {
                    fails.push(format!("s={s} t={t}: volume {v} vs {w}"));
                }
            }
            Err(e) => {
                eprintln!("DIAG chamfer s={s} t={t}: {e}");
                fails.push(format!("s={s} t={t}: {e}"));
            }
        }
    }
    assert!(fails.is_empty(), "{fails:#?}");
}

/// A 60 x 40 x 25 block (times `s`) with all twelve edges rounded to `r`, shelled closed with a wall of at least `r`: every round
/// and the ball corners are consumed, the cavity is the sharp box moved in by the wall. Rounded box volume in closed form.
fn rounded_box(s: f64, r: f64, t: f64) -> Result<f64, String> {
    let (a, b, c) = (60.0 * s, 40.0 * s, 25.0 * s);
    let p = |id: &str, x: f64, y: f64| format!(r#"{{"id":"{id}","x":{x},"y":{y}}}"#);
    let pts = [p("a", 0.0, 0.0), p("b", a, 0.0), p("c", a, b), p("d", 0.0, b)].join(",");
    let sketch = format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{pts}],"entities":[{{"type":"line","id":"e1","p1":"a","p2":"b"}},{{"type":"line","id":"e2","p1":"b","p2":"c"}},{{"type":"line","id":"e3","p1":"c","p2":"d"}},{{"type":"line","id":"e4","p1":"d","p2":"a"}}],"constraints":[]}}"#
    );
    let mids = [(0.5 * a, 0.0), (a, 0.5 * b), (0.5 * a, b), (0.0, 0.5 * b)];
    let corners = [(a, 0.0), (a, b), (0.0, b), (0.0, 0.0)];
    let mut edges = vec![];
    for k in 0..4 {
        let (x, y) = mids[k];
        edges.push(format!(r#"{{"faces":["F2.C1","F2.S.e{}"],"at":[{x},{y},{c}]}}"#, k + 1));
        edges.push(format!(r#"{{"faces":["F2.C0","F2.S.e{}"],"at":[{x},{y},0]}}"#, k + 1));
        let (x, y) = corners[k];
        edges.push(format!(r#"{{"faces":["F2.S.e{}","F2.S.e{}"],"at":[{x},{y},{}]}}"#, k + 1, (k + 1) % 4 + 1, 0.5 * c));
    }
    let text = format!(
        r#"{{"format":"ck-part","version":1,"features":[{sketch},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{c}}},{{"type":"fillet","id":"F3","radius":{r},"edges":[{}]}},{{"type":"shell","id":"F4","faces":[],"thickness":{t}}}]}}"#,
        edges.join(",")
    );
    let part = Part::parse(&text).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs: Vec<String> = res.errors.iter().map(|e| e.error.describe()).collect();
    if !errs.is_empty() {
        return Err(errs.join("; "));
    }
    let b = ex.0.body.as_ref().ok_or("no body")?;
    let issues = ck_topo::check::check(b, 1e-6);
    if !issues.is_empty() {
        return Err(format!("{} issues", issues.len()));
    }
    Ok(ck_topo::mass::mass_props(b).volume)
}

#[test]
fn rounded_box_consumed_by_a_closed_wall_builds_exactly() {
    let mut fails = vec![];
    for (s, r, t) in [(0.01, 0.03, 0.05), (0.01, 0.05, 0.05), (1.0, 3.0, 5.0)] {
        let (a, b, c) = (60.0 * s, 40.0 * s, 25.0 * s);
        let (aa, bb, cc) = (a - 2.0 * r, b - 2.0 * r, c - 2.0 * r);
        let outer = aa * bb * cc + 2.0 * r * (aa * bb + bb * cc + aa * cc) + PI * r * r * (aa + bb + cc) + 4.0 / 3.0 * PI * r * r * r;
        let w = outer - (a - 2.0 * t) * (b - 2.0 * t) * (c - 2.0 * t);
        match rounded_box(s, r, t) {
            Ok(v) => {
                eprintln!("DIAG rounded box s={s} r={r} t={t}: {v:.12} vs {w:.12}");
                if !((v - w).abs() <= 1e-8 * w) {
                    fails.push(format!("r={r} t={t}: volume {v} vs {w}"));
                }
            }
            Err(e) => {
                eprintln!("DIAG rounded box s={s} r={r} t={t}: {e}");
                fails.push(format!("r={r} t={t}: {e}"));
            }
        }
    }
    assert!(fails.is_empty(), "{fails:#?}");
}
