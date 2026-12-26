//! Triage 2026-11-29, rows T15 to T18: probes of awkward fillet/chamfer edges, validator and query holes, naming, and
//! small feature edge cases. A passing test asserts the correct behaviour; a known failure is `#[ignore]` with a comment
//! naming the wrong result seen.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, RegenResult};
use ck_model::Part;
use ck_topo::body::Body;
use std::f64::consts::PI;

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

struct Run {
    res: RegenResult,
    body: Option<Body>,
    secs: f64,
}

fn run(features: &str) -> Run {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let t = std::time::Instant::now();
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    Run { res, body: ex.0.body.clone(), secs: t.elapsed().as_secs_f64() }
}

impl Run {
    fn errors(&self) -> Vec<String> {
        self.res.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect()
    }
    fn warnings(&self) -> Vec<String> {
        self.res.warnings.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect()
    }
    fn vol(&self) -> f64 {
        self.body.as_ref().map_or(0.0, |b| ck_topo::mass::mass_props(b).volume)
    }
    fn issues(&self) -> usize {
        self.body.as_ref().map_or(99, |b| ck_check::validate(b, 1e-6).len())
    }
    fn faces(&self) -> Vec<String> {
        let b = self.body.as_ref().unwrap();
        b.face_ids().map(|f| b.face_id_str(f).to_string()).collect()
    }
    /// One line: the verdict of the probe.
    fn say(&self, name: &str) {
        eprintln!("PROBE {name}: errors={:?} warnings={:?} vol={:.4} issues={} faces={} {:.2}s", self.errors(), self.warnings(), self.vol(), self.issues(), self.body.as_ref().map_or(0, |b| b.num_faces()), self.secs);
    }
    /// A point on the edge shared by faces `a` and `b` (the middle of the first such edge).
    fn at(&self, a: &str, b: &str) -> String {
        let body = self.body.as_ref().expect("a body");
        let id = |s: &str| body.face_ids().find(|&f| body.face_id_str(f) == s).unwrap_or_else(|| panic!("no face {s} in {:?}", self.faces()));
        let (fa, fb) = (id(a), id(b));
        let e = body.edge_ids().find(|&e| {
            let fl = body.edge_faces(e);
            fl.contains(&fa) && fl.contains(&fb)
        }).unwrap_or_else(|| panic!("no edge between {a} and {b}"));
        let ed = body.edge(e);
        let p = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
        format!("[{},{},{}]", p.x, p.y, p.z)
    }
}

const TOP: &str = r#"{"kind":"std","id":"top"}"#;
const FRONT: &str = r#"{"kind":"std","id":"front"}"#;

fn poly(id: &str, plane: &str, pts: &[(f64, f64)]) -> String {
    let n = pts.len();
    let points: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    let lines: Vec<String> = (0..n).map(|i| format!(r#"{{"type":"line","id":"e{}","p1":"p{i}","p2":"p{}"}}"#, i + 1, (i + 1) % n)).collect();
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{}],"entities":[{}],"constraints":[]}}"#, points.join(","), lines.join(","))
}
fn extrude(id: &str, sk: &str, op: &str, end: &str, depth: f64, extra: &str) -> String {
    format!(r#"{{"type":"extrude","id":"{id}","op":"{op}","sketch":"{sk}","end":"{end}","depth":{depth}{extra}}}"#)
}
fn block(w: f64, d: f64, h: f64) -> String {
    format!("{},{}", poly("S1", TOP, &[(0.0, 0.0), (w, 0.0), (w, d), (0.0, d)]), extrude("F1", "S1", "add", "blind", h, ""))
}
fn blend(kind: &str, r: f64, picks: &[(String, String, String)]) -> String {
    let key = if kind == "fillet" { "radius" } else { "distance" };
    let e: Vec<String> = picks.iter().map(|(a, b, at)| format!(r#"{{"faces":["{a}","{b}"],"at":{at}}}"#)).collect();
    format!(r#"{{"type":"{kind}","id":"B1","{key}":{r},"edges":[{}]}}"#, e.join(","))
}


// ---- T15: fillet / chamfer on awkward edges -------------------------------------------------------------------

/// Volume a round of radius r takes from a straight 90 degree edge of length l.
fn round_vol(r: f64, l: f64) -> f64 {
    r * r * (1.0 - PI / 4.0) * l
}

/// A spline top outline: spline (0,0) (20,12) (40,0), then down and back by lines. Extruded 15.
fn spline_prism() -> String {
    r#"{"type":"sketch","id":"S1","plane":{"kind":"std","id":"top"},"points":[{"id":"a","x":0,"y":0},{"id":"b","x":20,"y":12},{"id":"c","x":40,"y":0},{"id":"d","x":40,"y":-15},{"id":"e","x":0,"y":-15}],"entities":[{"type":"spline","id":"e1","pts":["a","b","c"]},{"type":"line","id":"e2","p1":"c","p2":"d"},{"type":"line","id":"e3","p1":"d","p2":"e"},{"type":"line","id":"e4","p1":"e","p2":"a"}],"constraints":[]}"#
        .to_string()
        + ","
        + &extrude("F1", "S1", "add", "blind", 15.0, "")
}

fn edge_len(r: &Run, a: &str, b: &str) -> f64 {
    let body = r.body.as_ref().unwrap();
    let id = |s: &str| body.face_ids().find(|&f| body.face_id_str(f) == s).unwrap();
    let (fa, fb) = (id(a), id(b));
    let e = body.edge_ids().find(|&e| body.edge_faces(e).contains(&fa) && body.edge_faces(e).contains(&fb)).unwrap();
    let ed = body.edge(e);
    let n = 400;
    (0..n).map(|i| ed.curve.deriv(ed.t0 + (ed.t1 - ed.t0) * (i as f64 + 0.5) / n as f64).len() * (ed.t1 - ed.t0) / n as f64).sum()
}

fn blend_on(base: &str, kind: &str, r: f64, a: &str, b: &str) -> Run {
    let b0 = run(base);
    assert!(b0.errors().is_empty(), "{:?}", b0.errors());
    let at = b0.at(a, b);
    run(&format!("{base},{}", blend(kind, r, &[(a.into(), b.into(), at)])))
}

#[test]
fn t15_fillet_on_a_spline_top_edge() {
    let base = spline_prism();
    let b0 = run(&base);
    let l = edge_len(&b0, "F1.C1", "F1.S.e1");
    let o = blend_on(&base, "fillet", 2.0, "F1.C1", "F1.S.e1");
    o.say("t15 spline top edge fillet");
    assert!(o.errors().is_empty() && o.warnings().is_empty(), "{:?} {:?}", o.errors(), o.warnings());
    assert_eq!(o.issues(), 0);
    let (got, want) = (b0.vol() - o.vol(), round_vol(2.0, l));
    assert!((got - want).abs() < 0.06 * want, "removed {got} vs {want}");
}

// Observed: a chamfer (distance 2) on the top edge of a spline-outlined prism is refused with `blendUnsupported`; the fillet
// of the same edge builds. Expected: a chamfer of volume 0.5 d^2 L.
#[test]
#[ignore = "chamfer on a spline top edge is refused (blendUnsupported)"]
fn t15_chamfer_on_a_spline_top_edge() {
    let base = spline_prism();
    let b0 = run(&base);
    let l = edge_len(&b0, "F1.C1", "F1.S.e1");
    let o = blend_on(&base, "chamfer", 2.0, "F1.C1", "F1.S.e1");
    o.say("t15 spline top edge chamfer");
    assert!(o.errors().is_empty() && o.warnings().is_empty(), "{:?} {:?}", o.errors(), o.warnings());
    let (got, want) = (b0.vol() - o.vol(), 0.5 * 4.0 * l);
    assert!((got - want).abs() < 0.06 * want, "removed {got} vs {want}");
}

/// The pocket: a 40 x 40 x 20 block with a 20 x 20 x 8 pocket cut from the top face.
fn pocket_base() -> String {
    format!(
        "{},{},{},{}",
        poly("S1", TOP, &[(0.0, 0.0), (40.0, 0.0), (40.0, 40.0), (0.0, 40.0)]),
        extrude("F1", "S1", "add", "blind", 20.0, ""),
        poly("S2", r#"{"kind":"face","id":"F1.C1"}"#, &[(10.0, 10.0), (30.0, 10.0), (30.0, 30.0), (10.0, 30.0)]),
        extrude("F2", "S2", "cut", "blind", 8.0, "")
    )
}

#[test]
fn t15_pocket_floor_edge_fillet() {
    let r0 = run(&pocket_base());
    eprintln!("pocket faces {:?}", r0.faces());
    let o = blend_on(&pocket_base(), "fillet", 2.0, "F2.C0", "F2.S.e1");
    o.say("t15 pocket floor edge fillet r2");
    assert!(o.errors().is_empty() && o.warnings().is_empty(), "{:?} {:?}", o.errors(), o.warnings());
    // a concave round ADDS r^2 (1 - pi/4) l
    let got = o.vol() - r0.vol();
    assert!((got - round_vol(2.0, 20.0)).abs() < 0.03 * round_vol(2.0, 20.0), "added {got}");
}

#[test]
fn t15_boss_top_rim_and_base_junction() {
    let base = format!(
        "{},{},{},{}",
        block(60.0, 60.0, 10.0),
        "",
        poly("S2", r#"{"kind":"face","id":"F1.C1"}"#, &[(20.0, 20.0), (40.0, 20.0), (40.0, 40.0), (20.0, 40.0)]),
        extrude("F2", "S2", "add", "blind", 12.0, "")
    )
    .replace(",,", ",");
    let r0 = run(&base);
    eprintln!("boss faces {:?}", r0.faces());
    let top = blend_on(&base, "fillet", 2.0, "F2.C1", "F2.S.e1");
    top.say("t15 boss top rim fillet r2");
    assert!(top.errors().is_empty() && top.warnings().is_empty(), "{:?} {:?}", top.errors(), top.warnings());
    assert!((r0.vol() - top.vol() - round_vol(2.0, 20.0)).abs() < 0.03 * round_vol(2.0, 20.0));
    let junction = blend_on(&base, "fillet", 2.0, "F1.C1", "F2.S.e1");
    junction.say("t15 boss base junction fillet r2");
    assert!(junction.errors().is_empty() && junction.warnings().is_empty(), "{:?} {:?}", junction.errors(), junction.warnings());
    assert!((junction.vol() - r0.vol() - round_vol(2.0, 20.0)).abs() < 0.03 * round_vol(2.0, 20.0));
}

fn rib_base() -> String {
    format!(
        "{},{},{},{}",
        poly("F1", FRONT, &[(0.0, 0.0), (100.0, 0.0), (100.0, 10.0), (10.0, 10.0), (10.0, 60.0), (0.0, 60.0)]),
        extrude("F2", "F1", "add", "mid", 40.0, ""),
        r#"{"type":"sketch","id":"F3","plane":{"kind":"std","id":"front"},"points":[{"id":"p0","x":10,"y":40},{"id":"p1","x":60,"y":10}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"}],"constraints":[]}"#,
        r#"{"type":"rib","id":"F4","sketch":"F3","thickness":6}"#
    )
}

/// The rib's free sloped top face is F4.S.e1r; its long edges run to the two side faces F4.C0 and F4.C1.
fn rib_top_edge(kind: &str, size: f64, want: f64) {
    let base = rib_base();
    let r0 = run(&base);
    assert!(r0.errors().is_empty(), "{:?}", r0.errors());
    for side in ["F4.C0", "F4.C1"] {
        let at = r0.at(side, "F4.S.e1r");
        let o = run(&format!("{base},{}", blend(kind, size, &[(side.into(), "F4.S.e1r".into(), at)])));
        o.say(&format!("t15 rib top edge {kind} on {side}"));
        assert!(o.errors().is_empty() && o.warnings().is_empty(), "{kind} {side}: {:?} {:?}", o.errors(), o.warnings());
        assert_eq!(o.issues(), 0);
        let got = r0.vol() - o.vol();
        assert!((got - want).abs() < 0.04 * want, "{kind} {side}: removed {got} vs {want}");
    }
}

const RIB_EDGE_LEN: f64 = 58.309518948453004;

#[test]
fn t15_rib_top_edge_fillet() {
    rib_top_edge("fillet", 1.5, round_vol(1.5, RIB_EDGE_LEN));
}

// Observed: a chamfer (1.5) on a rib's top edge is refused with `blendResultInvalid` (the fillet of the same edge builds).
#[test]
#[ignore = "chamfer on a rib top edge is refused (blendResultInvalid)"]
fn t15_rib_top_edge_chamfer() {
    rib_top_edge("chamfer", 1.5, 0.5 * 1.5 * 1.5 * RIB_EDGE_LEN);
}

#[test]
fn t15_two_rounds_that_exactly_touch() {
    // a 20 wide bar, both top long edges rounded r = 10 = half the width: the rounds meet in one line (gap = 2r)
    let base = block(20.0, 40.0, 10.0);
    let r0 = run(&base);
    r0.say("t15 touch base");
    let (a, b) = (r0.at("F1.C1", "F1.S.e2"), r0.at("F1.C1", "F1.S.e4"));
    let o = run(&format!("{base},{}", blend("fillet", 10.0, &[("F1.C1".into(), "F1.S.e2".into(), a), ("F1.C1".into(), "F1.S.e4".into(), b)])));
    o.say("t15 two rounds exactly touching (r=10 on a 20 bar)");
    assert!(o.errors().is_empty(), "{:?}", o.errors());
    assert_eq!(o.issues(), 0);
    let want = r0.vol() - 2.0 * round_vol(10.0, 40.0);
    assert!((o.vol() - want).abs() < 0.01 * want, "{} vs {want}", o.vol());
}

#[test]
fn t15_chamfer_leaves_unrelated_corners_alone() {
    // a plate with a hole near one end; chamfer one far top edge only
    let base = format!(
        "{},{},{},{}",
        block(60.0, 30.0, 10.0),
        poly("S2", r#"{"kind":"face","id":"F1.C1"}"#, &[(5.0, 5.0), (12.0, 5.0), (12.0, 12.0), (5.0, 12.0)]),
        extrude("F2", "S2", "cut", "throughBoth", 0.0, ""),
        ""
    )
    .trim_end_matches(',')
    .to_string();
    let r0 = run(&base);
    r0.say("t15 chamfer base");
    eprintln!("faces {:?}", r0.faces());
    let o = blend_on(&base, "chamfer", 3.0, "F1.C1", "F1.S.e2");
    o.say("t15 chamfer one edge of a plate with a corner hole");
    assert!(o.errors().is_empty(), "{:?}", o.errors());
    let want = 0.5 * 9.0 * 30.0;
    assert!((r0.vol() - o.vol() - want).abs() < 1e-3 * want, "removed {} vs {want}", r0.vol() - o.vol());
}

// ---- T16: validator and queries -------------------------------------------------------------------------------

const RIGHT: &str = r#"{"kind":"std","id":"right"}"#;

/// A circle of radius `r` swept along a line-arc-line path whose corner arc has radius 3 (front plane).
fn corner_sweep(r: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"P","plane":{FRONT},"points":[{{"id":"a","x":0,"y":0}},{{"id":"b","x":30,"y":0}},{{"id":"m","x":30,"y":3}},{{"id":"c","x":33,"y":3}},{{"id":"d","x":33,"y":30}}],"entities":[{{"type":"line","id":"e1","p1":"a","p2":"b"}},{{"type":"arc","id":"e2","c":"m","p1":"b","p2":"c"}},{{"type":"line","id":"e3","p1":"c","p2":"d"}}],"constraints":[]}},
           {{"type":"sketch","id":"S9","plane":{RIGHT},"points":[{{"id":"c0","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c0","r":{r}}}],"constraints":[]}},
           {{"type":"sweep","id":"W1","op":"add","sketch":"S9","path":{{"kind":"sketch","id":"P"}}}}"#
    )
}

#[test]
fn t16_sweep_profile_inside_the_corner_radius_is_clean() {
    let o = run(&corner_sweep(2.0));
    o.say("t16 sweep r2 on corner radius 3 (control)");
    assert!(o.errors().is_empty() && o.warnings().is_empty(), "{:?} {:?}", o.errors(), o.warnings());
    assert_eq!(o.issues(), 0);
}

#[test]
fn t16_sweep_profile_wider_than_the_corner_radius_is_refused_with_a_reason() {
    for r in [3.5, 5.0] {
        let o = run(&corner_sweep(r));
        o.say(&format!("t16 sweep r{r} on corner radius 3"));
        assert_eq!(o.errors(), ["W1:sweepPathInvalid"], "{:?}", o.errors());
        let why = o.res.errors[0].error.describe();
        assert!(why.contains("fold through itself"), "{why}");
    }
}

/// A circle wider than the radius of the single arc it is swept along used to build a self-overlapping body (volume
/// equal to the naive Pappus value, no warning, no validator issue); the sweep now refuses it.
#[test]
fn t16_sweep_along_a_single_arc_with_a_profile_wider_than_its_radius_is_refused() {
    let arc = format!(r#"{{"type":"sketch","id":"P","plane":{FRONT},"points":[{{"id":"a","x":0,"y":0}},{{"id":"m","x":0,"y":3}},{{"id":"c","x":3,"y":3}}],"entities":[{{"type":"arc","id":"e1","c":"m","p1":"a","p2":"c"}}],"constraints":[]}}"#);
    let with = |r: f64| format!(r#"{arc},{{"type":"sketch","id":"S9","plane":{RIGHT},"points":[{{"id":"c0","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c0","r":{r}}}],"constraints":[]}},{{"type":"sweep","id":"W1","op":"add","sketch":"S9","path":{{"kind":"sketch","id":"P"}}}}"#);
    let ok = run(&with(2.0));
    assert!(ok.errors().is_empty() && ok.warnings().is_empty(), "{:?}", ok.errors());
    assert!((ok.vol() - PI * 4.0 * 1.5 * PI).abs() < 1e-3 * ok.vol(), "{}", ok.vol());
    for r in [3.5, 5.0] {
        let o = run(&with(r));
        o.say(&format!("t16 arc path r3, circle r{r}"));
        assert_eq!(o.errors(), ["W1:sweepPathInvalid"], "{:?} vol {}", o.errors(), o.vol());
    }
}

fn ray_hits(body: &Body, o: [f64; 3], d: [f64; 3], tmax: f64) -> Vec<(f64, bool)> {
    use ck_core::linalg::Vec3;
    let c = ck_ops::contain::Containment::new(body, 1e-6);
    c.ray_hits(Vec3::new(o[0], o[1], o[2]), Vec3::new(d[0], d[1], d[2]), tmax, 1e-6).iter().map(|h| (h.t, h.entering)).collect()
}

#[test]
fn t16_ray_through_sphere_seams_and_poles() {
    let o = run(r#"{"type":"sphere","id":"F1","op":"add","center":[0,0,0],"radius":10}"#);
    o.say("t16 sphere");
    let b = o.body.as_ref().unwrap();
    let s = 1.0 / 2f64.sqrt();
    let rays: [([f64; 3], [f64; 3], &str); 9] = [
        ([-20., 0., 0.], [1., 0., 0.], "-x to +x"),
        ([20., 0., 0.], [-1., 0., 0.], "+x to -x"),
        ([0., -20., 0.], [0., 1., 0.], "-y to +y"),
        ([0., 20., 0.], [0., -1., 0.], "+y to -y"),
        ([0., 0., -20.], [0., 0., 1.], "through the poles +z"),
        ([0., 0., 20.], [0., 0., -1.], "through the poles -z"),
        ([-20., -20., 0.], [s, s, 0.], "diagonal"),
        ([-20., 0., 3.], [1., 0., 0.], "off axis"),
        ([0., 0., 0.], [1., 0., 0.], "from the centre"),
    ];
    let mut bad = vec![];
    for (org, dir, name) in rays {
        let h = ray_hits(b, org, dir, 100.0);
        eprintln!("   ray {name}: {:?}", h);
        let want = if name == "from the centre" { 1 } else { 2 };
        if h.len() != want {
            bad.push(format!("{name}: {} hits {:?}", h.len(), h));
        }
    }
    assert!(bad.is_empty(), "{bad:?}");
}

#[test]
fn t16_closest_face_of_a_ball_above_a_plate() {
    let o = run(r#"{"type":"box","id":"F1","op":"add","center":[0,0,0],"size":[100,100,10]},{"type":"sphere","id":"F2","op":"add","center":[0,0,20],"radius":5}"#);
    o.say("t16 ball over plate");
    let b = o.body.as_ref().unwrap();
    let ask = |z: f64| {
        let msg = ck_json::parse(&format!(r#"{{"points":[[0,0,{z}]]}}"#)).unwrap();
        let r = ck_ops::analysis::closest_point_reply(b, &msg).unwrap();
        let first = r.get("results").and_then(|a| a.as_arr()).map(|a| a[0].clone()).unwrap();
        eprintln!("   closest at z={z}: {}", first);
        first
    };
    // between: the ball's underside (z 15) is 3 away from z = 12, the plate top (z 5) is 7 away
    let a = ask(12.0);
    let a = a.get("nearest").cloned().unwrap();
    assert!((a.get("distance").and_then(|d| d.as_f64()).unwrap() - 3.0).abs() < 1e-6, "{a}");
    let face = a.get_str("face").unwrap().to_string();
    assert!(face.starts_with("F2"), "ball face expected, got {face}");
    let c = ask(8.0);
    let c = c.get("nearest").cloned().unwrap();
    assert!((c.get("distance").and_then(|d| d.as_f64()).unwrap() - 3.0).abs() < 1e-6, "{c}");
    assert!(c.get_str("face").unwrap().starts_with("F1"), "{c}");
}

// ---- T17: naming -----------------------------------------------------------------------------------------------

fn swept_with_end_sketch(len: f64, end_face: &str) -> String {
    format!(
        r#"{{"type":"sketch","id":"P","plane":{FRONT},"points":[{{"id":"a","x":0,"y":0}},{{"id":"b","x":{len},"y":0}}],"entities":[{{"type":"line","id":"e1","p1":"a","p2":"b"}}],"constraints":[]}},
           {{"type":"sketch","id":"S9","plane":{RIGHT},"points":[{{"id":"c0","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c0","r":4}}],"constraints":[]}},
           {{"type":"sweep","id":"W1","op":"add","sketch":"S9","path":{{"kind":"sketch","id":"P"}}}},
           {{"type":"sketch","id":"S10","plane":{{"kind":"face","id":"{end_face}"}},"points":[{{"id":"d0","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"d0","r":1.5}}],"constraints":[]}},
           {{"type":"extrude","id":"E2","op":"add","sketch":"S10","end":"blind","depth":6}}"#
    )
}

#[test]
fn t17_end_face_reference_survives_resizing_the_path() {
    let mut seen = vec![];
    for face in ["W1.C0", "W1.C1"] {
        let a = run(&swept_with_end_sketch(30.0, face));
        let b = run(&swept_with_end_sketch(45.0, face));
        a.say(&format!("t17 end sketch on {face}, path 30"));
        b.say(&format!("t17 end sketch on {face}, path 45"));
        seen.push((face, a.errors(), b.errors(), a.vol(), b.vol()));
    }
    for (face, ea, eb, va, vb) in &seen {
        assert!(ea.is_empty(), "{face} path 30: {ea:?}");
        assert!(eb.is_empty(), "{face} path 45: {eb:?}");
        // the sweep grows by pi 16 * 15, the boss is the same
        assert!((vb - va - PI * 16.0 * 15.0).abs() < 1.0, "{face}: {va} -> {vb}");
    }
}

#[test]
fn t17_deleting_a_feature_keeps_the_names_of_the_others() {
    let chain = |with_boss: bool| {
        format!(
            "{},{}{}{}",
            block(60.0, 60.0, 10.0),
            if with_boss { format!("{},{},", poly("S2", r#"{"kind":"face","id":"F1.C1"}"#, &[(20.0, 20.0), (40.0, 20.0), (40.0, 40.0), (20.0, 40.0)]), extrude("F2", "S2", "add", "blind", 12.0, "")) } else { String::new() },
            poly("S3", r#"{"kind":"face","id":"F1.C1"}"#, &[(2.0, 2.0), (8.0, 2.0), (8.0, 8.0), (2.0, 8.0)]),
            format!(",{}", extrude("F3", "S3", "cut", "blind", 4.0, ""))
        )
    };
    let (a, b) = (run(&chain(true)), run(&chain(false)));
    a.say("t17 chain with boss");
    b.say("t17 chain without boss");
    assert!(a.errors().is_empty() && b.errors().is_empty(), "{:?} {:?}", a.errors(), b.errors());
    let own = |r: &Run, p: &str| {
        let mut v: Vec<String> = r.faces().into_iter().filter(|f| f.starts_with(p)).collect();
        v.sort();
        v
    };
    assert_eq!(own(&a, "F3"), own(&b, "F3"));
    assert_eq!(own(&a, "F1"), own(&b, "F1"));
}

// ---- T18 -------------------------------------------------------------------------------------------------------

/// A half disc (radius 10, flat edge on the x axis) whose arc starts `gap` away from the line's end.
fn gap_profile(gap: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"S1","plane":{TOP},"points":[{{"id":"a","x":-10,"y":0}},{{"id":"b","x":10,"y":0}},{{"id":"q","x":10,"y":{gap}}},{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"line","id":"e1","p1":"a","p2":"b"}},{{"type":"arc","id":"e2","c":"c","p1":"q","p2":"a"}}],"constraints":[]}}"#
    )
}

#[test]
fn t18_gaps_up_to_1e5_close_and_bigger_ones_say_where_the_outline_is_open() {
    let taper = |gap: f64| run(&format!("{},{}", gap_profile(gap), extrude("F1", "S1", "add", "blind", 10.0, r#","draft":5"#)));
    let straight = |gap: f64| run(&format!("{},{}", gap_profile(gap), extrude("F1", "S1", "add", "blind", 10.0, "")));
    let (t0, s0) = (taper(0.0), straight(0.0));
    for gap in [1e-9, 1e-6, 5e-6, 1e-5] {
        let (t, s) = (taper(gap), straight(gap));
        t.say(&format!("t18 taper gap {gap:e}"));
        assert!(t.errors().is_empty() && t.warnings().is_empty(), "{gap}: {:?} {:?}", t.errors(), t.warnings());
        assert!(s.errors().is_empty() && s.warnings().is_empty(), "{gap}: {:?} {:?}", s.errors(), s.warnings());
        assert_eq!((t.issues(), s.issues()), (0, 0));
        assert!((t.vol() - t0.vol()).abs() < 1e-5 * t0.vol(), "{gap}: taper {} vs {}", t.vol(), t0.vol());
        assert!((s.vol() - PI * 50.0 * 10.0).abs() < 1e-4 * s.vol(), "{gap}: straight {}", s.vol());
        assert!((s.vol() - s0.vol()).abs() < 1e-5 * s0.vol());
    }
    // 2e-5 is a real gap: refused, with where and by how much
    let o = taper(2e-5);
    o.say("t18 taper gap 2e-5");
    assert_eq!(o.errors(), ["F1:noClosedProfile"]);
    let e = &o.res.errors[0].error;
    let gap = e.params.iter().find(|(k, _)| k == "gap").and_then(|(_, v)| v.as_f64()).expect("a gap param");
    assert!((gap - 2e-5).abs() < 1e-7, "{gap}");
    assert!(e.describe().contains("open"), "{}", e.describe());
}

#[test]
fn t18_revolve_with_a_1e6_gap_in_the_profile() {
    // a rectangle x 5..10, y 0..20 revolved about its left edge's line (x = 0); the top edge ends 1e-6 short of the right edge
    let rev = |gap: f64| {
        run(&format!(
            r#"{{"type":"sketch","id":"S1","plane":{FRONT},"points":[{{"id":"a","x":5,"y":0}},{{"id":"b","x":10,"y":0}},{{"id":"c","x":10,"y":20}},{{"id":"d","x":5,"y":20}},{{"id":"c2","x":10,"y":{}}},{{"id":"o","x":0,"y":0}},{{"id":"o2","x":0,"y":20}}],"entities":[{{"type":"line","id":"e1","p1":"a","p2":"b"}},{{"type":"line","id":"e2","p1":"b","p2":"c2"}},{{"type":"line","id":"e3","p1":"c","p2":"d"}},{{"type":"line","id":"e4","p1":"d","p2":"a"}},{{"type":"line","id":"ax","p1":"o","p2":"o2","construction":true}}],"constraints":[]}},{{"type":"revolve","id":"F2","op":"add","sketch":"S1","axis":"ax","angle":360}}"#,
            20.0 - gap
        ))
    };
    let (r0, r1) = (rev(0.0), rev(1e-6));
    r1.say("t18 revolve gap 1e-6");
    assert!(r1.errors().is_empty() && r1.warnings().is_empty(), "{:?} {:?}", r1.errors(), r1.warnings());
    assert_eq!(r1.issues(), 0);
    assert!((r1.vol() - PI * (100.0 - 25.0) * 20.0).abs() < 1e-4 * r1.vol(), "{}", r1.vol());
    assert!((r1.vol() - r0.vol()).abs() < 1e-5 * r0.vol());
}

#[test]
fn t18_revolve_cut_with_a_bore_tangent_to_a_face() {
    // 40 x 40 block mid-extruded 40 (z -20..20) on the front plane; a bore of radius 5 about the axis x = 5 is tangent to the x = 0 face
    let base = format!("{},{}", poly("S1", FRONT, &[(0.0, 0.0), (40.0, 0.0), (40.0, 40.0), (0.0, 40.0)]), extrude("F1", "S1", "add", "mid", 40.0, ""));
    let bore = |x: f64| {
        format!(
            r#"{{"type":"sketch","id":"S2","plane":{FRONT},"points":[{{"id":"a","x":{x},"y":5}},{{"id":"b","x":{},"y":5}},{{"id":"c","x":{},"y":35}},{{"id":"d","x":{x},"y":35}}],"entities":[{{"type":"line","id":"e1","p1":"a","p2":"b"}},{{"type":"line","id":"e2","p1":"b","p2":"c"}},{{"type":"line","id":"e3","p1":"c","p2":"d"}},{{"type":"line","id":"e4","p1":"d","p2":"a"}},{{"type":"line","id":"ax","p1":"a","p2":"d","construction":true}}],"constraints":[]}},{{"type":"revolve","id":"F2","op":"cut","sketch":"S2","axis":"ax","angle":360}}"#,
            x + 5.0,
            x + 5.0
        )
    };
    let r0 = run(&base);
    for x in [6.0, 5.0, 4.0] {
        let o = run(&format!("{base},{}", bore(x)));
        o.say(&format!("t18 revolve cut bore r5 axis x={x}"));
        eprintln!("   removed {:.4} want {:.4}", r0.vol() - o.vol(), PI * 25.0 * 30.0);
    }
    let o = run(&format!("{base},{}", bore(5.0)));
    assert!(o.errors().is_empty(), "{:?}", o.errors());
    assert!((r0.vol() - o.vol() - PI * 25.0 * 30.0).abs() < 1e-3 * PI * 25.0 * 30.0, "removed {}", r0.vol() - o.vol());
}

#[test]
fn t18_coil_profile_on_the_axis() {
    // wireRadius == radius: the wire touches the axis; > radius: it crosses it
    for (r, w) in [(10.0, 1.0), (1.0, 1.0), (1.0, 2.0), (0.0, 1.0)] {
        let o = run(&format!(r#"{{"type":"coil","id":"F1","op":"add","radius":{r},"wireRadius":{w},"pitch":5,"revolutions":3}}"#));
        o.say(&format!("t18 coil radius {r} wire {w}"));
        eprintln!("   {:?}", o.res.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    }
    // a revolve profile that lies on its axis
    let on_axis = format!(
        r#"{{"type":"sketch","id":"S1","plane":{FRONT},"points":[{{"id":"a","x":0,"y":0}},{{"id":"b","x":0,"y":10}}],"entities":[{{"type":"line","id":"ax","p1":"a","p2":"b","construction":true}},{{"type":"line","id":"e1","p1":"a","p2":"b"}}],"constraints":[]}},{{"type":"revolve","id":"F2","op":"add","sketch":"S1","axis":"ax","angle":360}}"#
    );
    let o = run(&on_axis);
    o.say("t18 revolve of a line lying on the axis");
    eprintln!("   {:?}", o.res.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    let o = run(&r#"{"type":"coil","id":"F1","op":"add","radius":1,"wireRadius":1,"pitch":5,"revolutions":3}"#.to_string());
    assert!(!o.errors().is_empty() || o.issues() == 0);
}

