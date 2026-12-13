//! `sweepDriver`'s wall-clock cap on the bisection near a stop (`SweepOpts::bisect_ms`, `bisectTimeMs` on the wire): a capped sweep
//! ends at a pose that really solved and says so (`bisect_capped`); an uncapped or failure-free sweep is exactly as before. A
//! slider-crank whose rod (5) is shorter than its crank radius (40) cannot pass sin a = 5/40 (7.18 degrees): the solver stops it.
//! (A failing pose costs the loop solver its whole move budget, about half a second here, so the sweeps are short and coarse.)
//! The host clock is a stepping test clock (each reading 1 s later), so the cap trips after a fixed number of readings.

use ck_model::features::motion::{self, StopReason, SweepOpts};
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, Tracer};
use ck_model::Part;
use std::cell::Cell;

#[derive(Default)]
struct Noop;
impl Tracer for Noop {
    fn begin(&mut self, _label: &str) -> usize {
        0
    }
    fn relabel(&mut self, _id: usize, _label: &str) {}
    fn end(&mut self, _id: usize) {}
}
struct Exec {
    brep: Brep,
    labels: Noop,
}
impl FeatureExec for Exec {
    fn tracer(&mut self) -> Option<&mut dyn Tracer> {
        Some(&mut self.labels)
    }
    fn face_count(&self) -> Option<usize> {
        self.brep.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.brep.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.brep.exec(s, f)
    }
}

fn cylp(r: f64, h: f64) -> String {
    format!(
        r#"{{"format":"ck-part","version":1,"features":[
{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}],"constraints":[]}},
{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{h}}}]}}"#
    )
}
fn ins(id: &str, part: &str, extra: &str) -> String {
    format!(r#"{{"type":"insertPart","id":"{id}","name":"{id}","part":{part}{extra}}}"#)
}
fn mate(id: &str, kind: &str, a: &str, b: &str, extra: &str) -> String {
    format!(r#"{{"type":"mate","id":"{id}","kind":"{kind}","a":"{a}","b":"{b}"{extra}}}"#)
}

struct Run {
    body: ck_topo::body::Body,
    asm: ck_model::features::mate::Assembly,
}

fn run(features: &[String]) -> Run {
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","))).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(r.errors.is_empty(), "{:?}", r.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    Run { body: ex.brep.body.clone().unwrap(), asm: ex.brep.asm.clone() }
}

fn rect_part(x0: f64, x1: f64, z0: f64, z1: f64, depth: f64, holes: &[(f64, f64)], hole_r: f64) -> String {
    let mut f = format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":{x0},"y":{z0}}},{{"id":"p2","x":{x1},"y":{z0}}},{{"id":"p3","x":{x1},"y":{z1}}},{{"id":"p4","x":{x0},"y":{z1}}}],
"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}},
{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{depth}}}"#
    );
    for (k, (hx, hy)) in holes.iter().enumerate() {
        let (sk, ex) = (3 + 2 * k, 4 + 2 * k);
        f += &format!(
            r#",{{"type":"sketch","id":"F{sk}","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":{hx},"y":{hy}}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{hole_r}}}],"constraints":[]}},
{{"type":"extrude","id":"F{ex}","op":"cut","sketch":"F{sk}","end":"throughBoth","depth":{depth}}}"#
        );
    }
    format!(r#"{{"format":"ck-part","version":1,"features":[{f}]}}"#)
}

/// Base plate with a pivot pin at the origin and a slot along x (x 8..95, 6 wide); crank (r = 20), rod (50 between holes), slider pin.
fn slider_crank(rod: f64, cr: f64) -> Vec<String> {
    let base = format!(
        r#"{{"format":"ck-part","version":1,"features":[
{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":-30,"y":-20}},{{"id":"p2","x":110,"y":-20}},{{"id":"p3","x":110,"y":20}},{{"id":"p4","x":-30,"y":20}}],
"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}},
{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":5}},
{{"type":"sketch","id":"F3","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":3}}],"constraints":[]}},
{{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"blind","depth":10}},
{{"type":"sketch","id":"F5","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"q1","x":8,"y":-3}},{{"id":"q2","x":95,"y":-3}},{{"id":"q3","x":95,"y":3}},{{"id":"q4","x":8,"y":3}}],
"entities":[{{"type":"line","id":"e1","p1":"q1","p2":"q2"}},{{"type":"line","id":"e2","p1":"q2","p2":"q3"}},{{"type":"line","id":"e3","p1":"q3","p2":"q4"}},{{"type":"line","id":"e4","p1":"q4","p2":"q1"}}],"constraints":[]}},
{{"type":"extrude","id":"F6","op":"cut","sketch":"F5","end":"throughBoth","depth":5}}]}}"#
    );
    let crank = rect_part(-5.0, cr + 5.0, -5.0, 5.0, 5.0, &[(0.0, 0.0), (cr, 0.0)], 3.2);
    let rodp = rect_part(-5.0, rod + 5.0, -5.0, 5.0, 5.0, &[(0.0, 0.0), (rod, 0.0)], 2.2);
    let slider = cylp(2.0, 15.0);
    vec![
        ins("F1", &base, r#","fixed":true"#),
        ins("F2", &crank, r#","dy":5"#),
        ins("F3", &rodp, &format!(r#","dx":{cr},"dy":10"#)),
        ins("F4", &slider, &format!(r#","dx":{}"#, cr + rod)),
        mate("F5", "hinge", "F4.S.e1@F2.1", "F4.S.e1@F1.1", r#","a2":"F2.C0@F2.1","b2":"F2.C1@F1.1""#),
        mate("F6", "hinge", "F4.S.e1@F3.1", "F6.S.e1@F2.1", r#","a2":"F2.C0@F3.1","b2":"F2.C1@F2.1""#),
        mate("F7", "hinge", "F6.S.e1@F3.1", "F2.S.e1@F4.1", r#","a2":"F2.C1@F3.1","b2":"F2.C1@F4.1""#),
        mate("F8", "slot", "F2.S.e1@F4.1", "F6.S.e1@F1.1", r#","b2":"F6.S.e3@F1.1""#),
    ]
}


thread_local! {
    static NOW: Cell<f64> = const { Cell::new(0.0) };
}
/// Every reading is one second after the one before.
fn stepping_clock() -> f64 {
    NOW.with(|n| {
        let t = n.get() + 1000.0;
        n.set(t);
        t
    })
}

/// Build the rod-5, crank-40 slider-crank, then run `f` on it on its own thread with the stepping clock installed (installed after the regen,
/// whose own budgets read the clock; the clock is per thread, so no other test sees it).
fn with_clock<R: Send + 'static>(f: impl FnOnce(&Run) -> R + Send + 'static) -> R {
    std::thread::spawn(move || {
        let r = run(&slider_crank(5.0, 40.0));
        ck_core::budget::set_clock(stepping_clock);
        f(&r)
    })
    .join()
    .unwrap()
}

/// Sweeps run 0..12 in 2 steps of 6 degrees (6 is free, 12 is past the stop), no contact checking: the stop is the solver's.
fn crank_opts(bisect_ms: f64, tol: f64) -> SweepOpts {
    SweepOpts { steps: 2, tol, bisect_ms, contact: motion::ContactOpts::off(), ..SweepOpts::default() }
}
const TO: f64 = 12.0;

fn summary(s: &motion::SweepResult) -> String {
    format!("{} {:?} {} {}", s.reached, s.stop, s.poses_solved, s.bisect_capped)
}

/// The slider's x on a crank of 40 and a rod of 5 at crank angle `deg`.
fn slider_x(deg: f64) -> f64 {
    let a = deg.to_radians();
    40.0 * a.cos() + (25.0 - (40.0 * a.sin()).powi(2)).sqrt()
}

#[test]
fn a_capped_bisection_stops_early_at_a_pose_that_solves() {
    let (capped, full) = with_clock(|r| {
        // 2.5 s: the third clock reading after the bisection starts is past it, so at most two halvings are tried
        let capped = motion::sweep(&r.body, &r.asm, "F5", 0.0, TO, &crank_opts(2500.0, 0.1)).unwrap();
        let full = motion::sweep(&r.body, &r.asm, "F5", 0.0, TO, &crank_opts(0.0, 0.1)).unwrap();
        (capped, full)
    });
    // (a) the cap ended it: flagged, a solver stop, and far fewer solves than the bisection to tol takes
    assert!(capped.bisect_capped, "{}", summary(&capped));
    assert!(matches!(&capped.stop, StopReason::Solver { code } if code == "mateConflict"), "{}", summary(&capped));
    assert!(!full.bisect_capped && matches!(&full.stop, StopReason::Solver { .. }), "{}", summary(&full));
    let coarse = 1 + (capped.reached / 6.0).floor() as usize + 1; // the start, the free coarse steps, the blocked one
    assert!(capped.poses_solved <= coarse + 2, "{} solves, {coarse} before the bisection", capped.poses_solved);
    // (6 degrees halve to 0.1 in 6 steps)
    assert!(full.poses_solved >= coarse + 5, "uncapped: {} solves", full.poses_solved);
    // (b) `reached` is still a value that solved: the last free value, at or before the uncapped stop, and an independent
    // solve of the same crank through the same angles lands on the closed-form slider position there
    let limit = (5.0f64 / 40.0).asin().to_degrees();
    assert!(capped.reached <= full.reached && full.reached <= limit && full.reached - capped.reached <= 6.0, "{} / {}", summary(&capped), summary(&full));
    let r = run(&slider_crank(5.0, 40.0));
    let mut poses: Vec<Vec<(String, f64)>> = (1..).map(|k| 6.0 * k as f64).take_while(|v| *v < capped.reached).map(|v| vec![("F5".to_string(), v)]).collect();
    poses.push(vec![("F5".to_string(), capped.reached)]);
    let ps = motion::solve_poses(&r.body, &r.asm, &poses).unwrap();
    let last = ps.last().unwrap();
    assert!(last.error.is_none(), "{:?}", last.error);
    let x = last.places[3].1.t[0];
    assert!((x - slider_x(capped.reached)).abs() < 1e-5, "slider {x} want {}", slider_x(capped.reached));
}

#[test]
fn a_cap_that_does_not_run_out_changes_nothing() {
    let msg = |ms: &str| ck_json::parse(&format!(r#"{{"driver":"F5","to":{TO},"steps":2,"tol":1,"contact":false,"bisectTimeMs":{ms}}}"#)).unwrap();
    let huge = with_clock(move |r| ck_json::to_string(&motion::sweep_reply(&r.body, &r.asm, &msg("1e12"))));
    // (c) a cap that never runs out (the clock read all the way) gives the reply of an uncapped sweep: the default cap without a
    // host clock, the same code path as `bisectTimeMs: 0`
    let r = run(&slider_crank(5.0, 40.0));
    let no_clock = ck_json::to_string(&motion::sweep_reply(&r.body, &r.asm, &ck_json::parse(&format!(r#"{{"driver":"F5","to":{TO},"steps":2,"tol":1,"contact":false}}"#)).unwrap()));
    assert_eq!(huge, no_clock);
    assert!(no_clock.contains(r#""reason":"solver""#) && !no_clock.contains("bisectCapped"), "{no_clock}");
}

#[test]
fn a_sweep_without_a_stop_never_bisects_and_its_reply_is_unchanged() {
    let (j_cap, j_free) = with_clock(|r| {
        let msg = |ms: &str| ck_json::parse(&format!(r#"{{"driver":"F5","to":6,"steps":2,"contact":false,"bisectTimeMs":{ms}}}"#)).unwrap();
        (ck_json::to_string(&motion::sweep_reply(&r.body, &r.asm, &msg("1"))), ck_json::to_string(&motion::sweep_reply(&r.body, &r.asm, &msg("0"))))
    });
    assert_eq!(j_cap, j_free);
    assert!(j_cap.contains(r#""reason":"range""#) && !j_cap.contains("bisectCapped"), "{j_cap}");
}

#[test]
fn the_capped_reply_carries_the_flag() {
    let j = with_clock(|r| {
        let msg = ck_json::parse(r#"{"driver":"F5","to":12,"steps":2,"tol":0.1,"contact":false,"bisectTimeMs":2500}"#).unwrap();
        motion::sweep_reply(&r.body, &r.asm, &msg)
    });
    assert_eq!(j.get("bisectCapped"), Some(&ck_json::Json::Bool(true)), "{}", ck_json::to_string(&j));
    assert_eq!(j.get("stop").and_then(|s| s.get_str("reason")), Some("solver"));
    assert_eq!(j.get_f64("reached"), j.get("stop").and_then(|s| s.get_f64("value")));
}
