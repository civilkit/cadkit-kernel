//! Work bounds of a motion pose (`motion::Budgets`) and closed loops driven from a joint inside them.
//!
//! The hang: a hinge inside a closed loop driven by itself (the rod on the piston pin of a slider-crank, the crank free) froze
//! the rod where its drive put it, and the joint loop solver handed such a loop to the one-part-at-a-time pass, which on four
//! slider-cranks on one crank crept, one tiny move per pass, until the per-part move budget (1000 x parts) ran out: 52 s here,
//! half an hour on a 162-part engine. Now a part frozen by its own single drive on a loop part is solved as that part (the
//! drive fixes it to it), so such a pose closes or is refused at once; and every pose has a work budget and a time budget, the
//! request a time budget, past which the pose is refused with `motionSolveBudgetExceeded` (never returned half-solved).
//!
//! Engine: as in `motion_loop_solve` (crank on a fixed pivot, rods on the crank pins, pistons in fixed bores). Cylinder k has
//! mates F{200+10k} (rod on crank pin), F{201+10k} (rod off the crank), F{202+10k} (rod on piston pin), F{203+10k} (piston in bore).

use ck_core::linalg::Vec3;
use ck_model::features::mate::{self, rows, Row, Xf};
use ck_model::features::{mate_kinds, motion, Brep};
use ck_model::regen::{regen, RegenOpts};
use ck_model::Part;
use std::cell::Cell;
use std::sync::mpsc;
use std::time::{Duration, Instant};

fn ins(id: &str, part: &str, extra: &str) -> String {
    format!(r#"{{"type":"insertPart","id":"{id}","name":"{id}","part":{part}{extra}}}"#)
}
fn mate(id: &str, kind: &str, a: &str, b: &str, extra: &str) -> String {
    format!(r#"{{"type":"mate","id":"{id}","kind":"{kind}","a":"{a}","b":"{b}"{extra}}}"#)
}
fn part(f: &str) -> String {
    format!(r#"{{"format":"ck-part","version":1,"features":[{f}]}}"#)
}
fn rect_sk(id: &str, x0: f64, x1: f64, z0: f64, z1: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":{x0},"y":{z0}}},{{"id":"p2","x":{x1},"y":{z0}}},{{"id":"p3","x":{x1},"y":{z1}}},{{"id":"p4","x":{x0},"y":{z1}}}],
"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#
    )
}
fn circle_sk(id: &str, plane: &str, x: f64, y: f64, r: f64) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"{plane}"}},"points":[{{"id":"c","x":{x},"y":{y}}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}],"constraints":[]}}"#)
}
fn extrude(id: &str, sk: &str, op: &str, end: &str, depth: f64) -> String {
    format!(r#"{{"type":"extrude","id":"{id}","op":"{op}","sketch":"{sk}","end":"{end}","depth":{depth}}}"#)
}

/// A 5 thick plate (y 0..5) along x with round holes along y (`F4`, `F6`, `F8`, ... in hole order, hole k at `holes[k]` on x).
fn plate(x0: f64, x1: f64, holes: &[f64], hole_r: f64) -> String {
    let mut f = vec![rect_sk("F1", x0, x1, -5.0, 5.0), extrude("F2", "F1", "add", "blind", 5.0)];
    for (k, hx) in holes.iter().enumerate() {
        let (sk, ex) = (format!("F{}", 3 + 2 * k), format!("F{}", 4 + 2 * k));
        f.push(circle_sk(&sk, "top", *hx, 0.0, hole_r));
        f.push(extrude(&ex, &sk, "cut", "throughBoth", 5.0));
    }
    part(&f.join(","))
}
/// Ground: a base plate (y 0..5, top face `F2.C1`) with a pivot pin of radius 3 along y at the origin (`F4.S.e1`).
fn ground() -> String {
    part(&[rect_sk("F1", -60.0, 60.0, -20.0, 20.0), extrude("F2", "F1", "add", "blind", 5.0), circle_sk("F3", "top", 0.0, 0.0, 3.0), extrude("F4", "F3", "add", "blind", 10.0)].join(","))
}
/// A cylinder of radius 6 along x (x 0..len, side face `F2.S.e1`); with `pin`, a pin hole of radius 2.2 along y at x = pin (`F4.S.e1`).
fn cyl_x(len: f64, pin: Option<f64>) -> String {
    let mut f = vec![circle_sk("F1", "yz", 0.0, 0.0, 6.0), extrude("F2", "F1", "add", "blind", len)];
    if let Some(px) = pin {
        f.push(circle_sk("F3", "top", px, 0.0, 2.2));
        f.push(extrude("F4", "F3", "cut", "throughBoth", 20.0));
    }
    part(&f.join(","))
}

/// The crank's hinge (`F` id `drv`) is the driver. Cylinder k: rod bottom 2 + 7k above the crank's top face, pin phase 0 or 180.
struct Engine {
    body: ck_topo::body::Body,
    asm: mate::Assembly,
    r: f64,
    l: f64,
    phases: Vec<f64>,
    pistons: Vec<String>,
}

const DRV: &str = "F100";

/// A crank of radius `r` (pins at +r and -r) on a fixed pivot, and one slider-crank of rod `l` per phase (0 or 180 degrees).
fn engine(r: f64, l: f64, phases: &[f64]) -> Engine {
    engine_with(r, l, phases, &[])
}

/// [`engine`] with more features (parts and mates) after its own.
fn engine_with(r: f64, l: f64, phases: &[f64], extra: &[String]) -> Engine {
    let mut feats = vec![ins("F1", &ground(), r#","fixed":true"#)];
    // crank: y 5..10, main hole F4 at 0, pin F6 at +r, pin F8 at -r
    feats.push(ins("F2", &plate(-r - 6.0, r + 6.0, &[0.0, r, -r], 3.2), r#","dy":5"#));
    let mut mates = vec![mate(DRV, "hinge", "F4.S.e1@F2.1", "F4.S.e1@F1.1", r#","a2":"F2.C0@F2.1","b2":"F2.C1@F1.1""#)];
    let mut pistons = vec![];
    for (k, ph) in phases.iter().enumerate() {
        let (rod, pis, bore) = (format!("F{}", 10 + 3 * k), format!("F{}", 11 + 3 * k), format!("F{}", 12 + 3 * k));
        let gap = 2.0 + 7.0 * k as f64;
        let y_rod = 10.0 + gap;
        let y_pin = y_rod + 2.5;
        let pin_x = if *ph == 0.0 { r } else { -r };
        let x0 = pin_x + l;
        feats.push(ins(&rod, &plate(-5.0, l + 5.0, &[0.0, l], 2.2), &format!(r#","dx":{pin_x},"dy":{y_rod}"#)));
        feats.push(ins(&pis, &cyl_x(16.0, Some(8.0)), &format!(r#","dx":{},"dy":{y_pin}"#, x0 - 8.0)));
        feats.push(ins(&bore, &cyl_x(400.0, None), &format!(r#","dx":-150,"dy":{y_pin},"fixed":true"#)));
        let crank_pin = if *ph == 0.0 { "F6.S.e1@F2.1" } else { "F8.S.e1@F2.1" };
        let m = 200 + 10 * k;
        mates.push(mate(&format!("F{m}"), "hinge", &format!("F4.S.e1@{rod}.1"), crank_pin, ""));
        mates.push(mate(&format!("F{}", m + 1), "distance", &format!("F2.C0@{rod}.1"), "F2.C1@F2.1", &format!(r#","distance":{gap}"#)));
        mates.push(mate(&format!("F{}", m + 2), "hinge", &format!("F6.S.e1@{rod}.1"), &format!("F4.S.e1@{pis}.1"), ""));
        mates.push(mate(&format!("F{}", m + 3), "concentric", &format!("F2.S.e1@{pis}.1"), &format!("F2.S.e1@{bore}.1"), ""));
        pistons.push(pis);
    }
    feats.extend(mates);
    feats.extend(extra.iter().cloned());
    let p = Part::parse(&part(&feats.join(","))).unwrap();
    let mut ex = Brep::new();
    let res = regen(&p, &RegenOpts::default(), &mut ex);
    assert!(res.errors.is_empty(), "{:?}", res.errors.iter().map(|e| (&e.feature, e.error.describe())).collect::<Vec<_>>());
    assert!(ex.asm.conflicts.is_empty(), "{:?}", ex.asm.conflicts);
    Engine { body: ex.body.clone().unwrap(), asm: ex.asm.clone(), r, l, phases: phases.to_vec(), pistons }
}

impl Engine {
    /// Closed-form piston pin x of cylinder `k` at crank angle `deg`.
    fn want_x(&self, k: usize, deg: f64) -> f64 {
        let a = (deg + self.phases[k]).to_radians();
        self.r * a.cos() + (self.l * self.l - (self.r * a.sin()).powi(2)).sqrt()
    }
    /// Piston pin centre of cylinder `k` in a solved pose (its part-local point (8, 0, 0)).
    fn pin(&self, places: &[(String, Xf)], k: usize) -> Vec3 {
        places.iter().find(|(id, _)| *id == self.pistons[k]).unwrap().1.point(Vec3::new(8.0, 0.0, 0.0))
    }
    fn check_pose(&self, places: &[(String, Xf)], deg: f64, what: &str) {
        for k in 0..self.pistons.len() {
            let p = self.pin(places, k);
            let want = self.want_x(k, deg);
            assert!((p.x - want).abs() < 1e-6, "{what}: cylinder {k} at {deg} deg: pin x {} want {want}", p.x);
            // on the bore axis (z = 0, its own height)
            assert!(p.z.abs() < 1e-6 && (p.y - (14.5 + 7.0 * k as f64)).abs() < 1e-6, "{what}: cylinder {k} at {deg} deg: pin {p:?}");
        }
    }
}

/// Every mate's records, evaluated afresh from the runner's placed body (the test's own check, not the solver's).
fn residuals_ok(run: &motion::Runner) -> Result<(), String> {
    let b = run.br.body.as_ref().unwrap();
    for m in &run.br.asm.mates {
        let recs = if m.ext.is_some() { mate_kinds::recs_ext(&run.br.asm, b, m) } else { mate::mate_recs(b, m) }.map_err(|e| e.code)?;
        for rec in &recs {
            let mut rs: Vec<Row> = vec![];
            let (ang, pos) = rows(rec, &Xf::IDENTITY.r, Vec3::ZERO, Vec3::ZERO, &mut rs);
            if pos > 1e-6 || ang > 1e-8 {
                return Err(format!("{} misses: pos {pos:e} ang {ang:e}", m.id));
            }
        }
    }
    Ok(())
}


fn places(run: &motion::Runner) -> Vec<(String, Xf)> {
    run.br.asm.components.iter().map(|c| (c.id.clone(), c.place)).collect()
}

/// The measured value of drivable mate `id` in the runner's current placement (degrees for a hinge).
fn measured(run: &motion::Runner, id: &str) -> f64 {
    let m = run.br.asm.mates.iter().find(|m| m.id == id).unwrap();
    mate_kinds::drive_value(&run.br, m).unwrap().to_degrees()
}

/// Run `f` on its own thread; fail if it takes longer than `secs` (the hang this file guards against must fail, not stall CI).
fn within<R: Send + 'static>(secs: u64, what: &str, f: impl FnOnce() -> R + Send + 'static) -> R {
    let (tx, rx) = mpsc::channel();
    std::thread::spawn(move || {
        let _ = tx.send(f());
    });
    match rx.recv_timeout(Duration::from_secs(secs)) {
        Ok(r) => r,
        Err(mpsc::RecvTimeoutError::Timeout) => panic!("{what}: still running after {secs} s"),
        Err(mpsc::RecvTimeoutError::Disconnected) => panic!("{what}: failed (see the panic above)"),
    }
}

/// Drive the rod-on-piston-pin hinge of cylinder `cyl` to `deg` from the assembled pose. The pose either solves, and then every
/// mate holds (measured afresh), the driven hinge reads `deg`, and every piston sits where the closed form puts it for the crank
/// angle the solve reached; or it is refused with `mateConflict` / `motionSolveBudgetExceeded`. Returns (solved, seconds).
fn drive_rod_pin(e: &Engine, cyl: usize, deg: f64) -> (bool, f64) {
    let id = format!("F{}", 202 + 10 * cyl);
    let mut run = motion::Runner::new(&e.body, &e.asm);
    let t = Instant::now();
    let r = run.solve(&[(id.clone(), deg)]);
    let s = t.elapsed().as_secs_f64();
    match r {
        Ok(()) => {
            residuals_ok(&run).unwrap_or_else(|m| panic!("{id}={deg}: {m}"));
            let got = measured(&run, &id);
            assert!((got - deg).abs() < 1e-6, "{id}={deg}: the hinge reads {got}");
            let crank = measured(&run, DRV);
            e.check_pose(&places(&run), crank, &format!("{id}={deg} (crank at {crank})"));
            (true, s)
        }
        Err((code, _)) => {
            assert!(code == "mateConflict" || code == "motionSolveBudgetExceeded", "{id}={deg}: {code}");
            (false, s)
        }
    }
}

#[test]
fn a_hinge_driven_inside_four_closed_loops_settles_or_is_refused_at_once() {
    // (r 20, l 60: the rod tilts at most asin(20/60) = 19.47 degrees off the bore; 5 degrees on cylinder 1 crept for 52 s before)
    let (rows, slowest) = within(120, "rod pin drives", || {
        let e = engine(20.0, 60.0, &[0.0, 180.0, 180.0, 0.0]);
        let mut rows = vec![];
        let mut slowest = 0.0f64;
        for cyl in [0, 1, 3] {
            for deg in [0.5, 1.0, 2.0, 5.0, 10.0, -5.0, 30.0] {
                let (ok, s) = drive_rod_pin(&e, cyl, deg);
                slowest = slowest.max(s);
                rows.push((cyl, deg, ok));
            }
        }
        (rows, slowest)
    });
    for (cyl, deg, ok) in &rows {
        // within the tilt the rod can reach, the crank turns to match; past it, no pose exists
        assert_eq!(*ok, deg.abs() < 19.0, "cylinder {cyl} at {deg}: solved {ok}");
    }
    assert!(slowest < 5.0, "slowest pose {slowest} s");
}

#[test]
fn a_hinge_driven_inside_one_closed_loop_matches_the_crank_it_implies() {
    within(60, "single loop", || {
        let e = engine(40.0, 45.0, &[0.0]);
        // asin(40/45) = 62.7 degrees
        for deg in [0.5, 5.0, 30.0, 60.0, -45.0] {
            assert!(drive_rod_pin(&e, 0, deg).0, "{deg}");
        }
        assert!(!drive_rod_pin(&e, 0, 70.0).0);
    });
}

#[test]
fn a_sweep_of_a_hinge_inside_closed_loops_ends_quickly() {
    let (s, secs) = within(120, "sweep", || {
        let e = engine(20.0, 60.0, &[0.0, 180.0, 180.0, 0.0]);
        let t = Instant::now();
        let o = motion::SweepOpts { contact: motion::ContactOpts::off(), steps: 20, tol: 0.05, ..motion::SweepOpts::default() };
        let s = motion::sweep(&e.body, &e.asm, "F212", 0.0, 30.0, &o).unwrap();
        (s, t.elapsed().as_secs_f64())
    });
    // the rod stops at or before the tilt it reaches no further (19.47 degrees: the crank at 90, where the crank races ahead of the
    // rod, so the stop may come as a flip)
    assert!(matches!(s.stop, motion::StopReason::Solver { .. } | motion::StopReason::BranchJump { .. }), "{:?}", s.stop);
    assert!(s.reached > 15.0 && s.reached < 19.48, "reached {}", s.reached);
    assert!(secs < 30.0, "{secs} s");
}

fn crank_poses() -> Vec<Vec<(String, f64)>> {
    (0..=24).map(|i| vec![(DRV.to_string(), 15.0 * i as f64)]).chain([vec![("F202".to_string(), 7.0)], vec![("F202".to_string(), 40.0)]]).collect()
}

fn replies(e: &Engine, b: &motion::Budgets) -> String {
    let ps = motion::solve_poses_budget(&e.body, &e.asm, &crank_poses(), &motion::ContactOpts::off(), b).unwrap();
    ps.iter().map(|p| ck_json::to_string(&p.to_json())).collect::<Vec<_>>().join("\n")
}

#[test]
fn the_budgets_change_no_pose_that_settles() {
    within(120, "budgets", || {
        let unlimited = motion::Budgets { pose_work: 0, pose_ms: 0.0, request_ms: 0.0 };
        for (r, l, ph) in [(20.0, 60.0, vec![0.0]), (20.0, 60.0, vec![0.0, 180.0, 180.0, 0.0])] {
            let e = engine(r, l, &ph);
            let a = replies(&e, &motion::Budgets::default());
            let b = replies(&e, &unlimited);
            assert_eq!(a, b);
            assert!(a.lines().take(25).all(|p| p.starts_with(r#"{"ok":true"#)), "{a}");
        }
    });
}

#[test]
fn a_pose_out_of_work_is_refused_naming_what_was_moving() {
    within(60, "work budget", || {
        let e = engine(20.0, 60.0, &[0.0, 180.0, 180.0, 0.0]);
        let tight = motion::Budgets { pose_work: 5, ..motion::Budgets::default() };
        let ps = motion::solve_poses_budget(&e.body, &e.asm, &[vec![(DRV.to_string(), 37.0)]], &motion::ContactOpts::off(), &tight).unwrap();
        let j = ps[0].to_json();
        assert_eq!(j.get("ok"), Some(&ck_json::Json::Bool(false)));
        assert_eq!(j.get_str("error"), Some("motionSolveBudgetExceeded"));
        let d = j.get_str("detail").unwrap_or("");
        assert!(d.contains("stopped") && d.contains("budget 5") && d.contains("part F"), "{d}");
        assert!(j.get_arr("mates").is_some_and(|m| !m.is_empty()), "{}", ck_json::to_string(&j));
        // the same pose with the default budget solves
        let ps = motion::solve_poses(&e.body, &e.asm, &[vec![(DRV.to_string(), 37.0)]]).unwrap();
        assert!(ps[0].error.is_none(), "{:?}", ps[0].error);
    });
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

#[test]
fn poses_past_the_request_budget_are_refused_and_never_half_solved() {
    let (capped, free) = within(120, "request budget", || {
        let e = engine(20.0, 60.0, &[0.0]);
        let msg = |ms: &str| {
            let poses: Vec<String> = (0..=12).map(|i| format!(r#"{{"{DRV}":{}}}"#, 10.0 * i as f64)).collect();
            ck_json::parse(&format!(r#"{{"poses":[{}],"contact":false,"requestTimeMs":{ms}}}"#, poses.join(","))).unwrap()
        };
        let free = ck_json::to_string(&motion::reply(&e.body, &e.asm, &msg("0")));
        ck_core::budget::set_clock(stepping_clock);
        let capped = ck_json::to_string(&motion::reply(&e.body, &e.asm, &msg("4500")));
        (capped, free)
    });
    let pc = ck_json::parse(&capped).unwrap();
    let pf = ck_json::parse(&free).unwrap();
    let (pc, pf) = (pc.get_arr("poses").unwrap(), pf.get_arr("poses").unwrap());
    let first_refused = pc.iter().position(|p| p.get("ok") == Some(&ck_json::Json::Bool(false))).expect("a pose past the budget");
    assert!(first_refused >= 1, "{capped}");
    for (i, p) in pc.iter().enumerate() {
        if i < first_refused {
            // before the budget ran out: the reply of the unlimited request
            assert_eq!(ck_json::to_string(p), ck_json::to_string(&pf[i]));
        } else {
            assert_eq!(p.get_str("error"), Some("motionSolveBudgetExceeded"), "{}", ck_json::to_string(p));
            assert!(p.get_str("detail").is_some_and(|d| d.contains("request")), "{}", ck_json::to_string(p));
        }
    }
}

#[test]
fn a_pose_that_turns_an_undriven_couple_leader_is_refused_naming_it() {
    within(60, "couple leader", || {
        // a wheel on the ground's pivot pin follows the crank through a couple (ratio 1)
        let extra = vec![
            ins("F20", &plate(-10.0, 10.0, &[0.0], 3.2), r#","dy":40"#),
            mate("F300", "hinge", "F4.S.e1@F20.1", "F4.S.e1@F1.1", ""),
            r#"{"type":"mate","id":"F301","kind":"couple","leader":"F100","follower":"F300","ratio":1,"offset":0}"#.to_string(),
        ];
        let e = engine_with(20.0, 60.0, &[0.0], &extra);
        // driven through its leader: the wheel follows
        let mut run = motion::Runner::new(&e.body, &e.asm);
        assert!(run.solve(&[(DRV.to_string(), 30.0)]).is_ok(), "{:?}", run.conflict);
        assert!((measured(&run, "F300") - 30.0).abs() < 1e-6, "{}", measured(&run, "F300"));
        // a joint inside the loop turns the crank, which the pose does not drive: the couple cannot carry the wheel, so the pose
        // is refused at once, naming the crank to drive instead (not returned with the wheel left behind)
        let mut run = motion::Runner::new(&e.body, &e.asm);
        let t = Instant::now();
        let r = run.solve(&[("F202".to_string(), 5.0)]);
        assert!(t.elapsed().as_secs_f64() < 5.0);
        assert_eq!(r.as_ref().map_err(|e| e.0.as_str()), Err("mateConflict"));
        let c = run.conflict.clone().expect("the couple named");
        assert_eq!(c.coupling, "F301");
        assert_eq!(c.mates, vec!["F100".to_string(), "F300".to_string()]);
        assert!(c.detail.contains("drive F100 instead"), "{}", c.detail);
    });
}
