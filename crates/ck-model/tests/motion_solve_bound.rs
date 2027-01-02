//! Work bounds of a motion pose (`motion::Budgets`) and closed loops driven from a joint inside them.
//!
//! The hang: a hinge inside a closed loop driven by itself (the rod on the piston pin of a slider-crank, the crank free) froze
//! the rod where its drive put it, and the joint loop solver handed such a loop to the one-part-at-a-time pass, which on four
//! slider-cranks on one crank crept, one tiny move per pass, until the per-part move budget (1000 x parts) ran out: 52 s here,
//! half an hour on a 162-part engine. Now a part frozen by its own single drive on a loop part is solved as that part (the
//! drive fixes it to it), so such a pose closes or is refused at once; and every pose has a work budget and a time budget, the
//! request a time budget, past which the pose is refused with `motionSolveBudgetExceeded` (never returned half-solved).
//!
//! What a request may take is bounded by its effort (`effort`: counted, the same under any machine load), not by seconds.
//!
//! Engine: as in `motion_loop_solve` (crank on a fixed pivot, rods on the crank pins, pistons in fixed bores). Cylinder k has
//! mates F{200+10k} (rod on crank pin), F{201+10k} (rod off the crank), F{202+10k} (rod on piston pin), F{203+10k} (piston in bore).

mod effort;

use ck_core::linalg::Vec3;
use ck_model::features::mate::{self, rows, Row, Xf};
use ck_model::features::{mate_kinds, motion, Brep};
use ck_model::regen::{regen, RegenOpts};
use ck_model::Part;
use effort::{effort, within};
use std::cell::Cell;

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
    engine_try(r, l, phases, extra).unwrap()
}

/// [`engine_with`], or why the document does not build.
fn engine_try(r: f64, l: f64, phases: &[f64], extra: &[String]) -> Result<Engine, String> {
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
    if !res.errors.is_empty() {
        return Err(format!("{:?}", res.errors.iter().map(|e| (&e.feature, e.error.describe())).collect::<Vec<_>>()));
    }
    if !ex.asm.conflicts.is_empty() {
        return Err(format!("{:?}", ex.asm.conflicts));
    }
    Ok(Engine { body: ex.body.clone().unwrap(), asm: ex.asm.clone(), r, l, phases: phases.to_vec(), pistons })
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

/// The most [`effort`] a pose that settles, or is refused at once, may take. Measured: 4 000 to 40 000, and 190 000 for the follower
/// that cannot be carried; a pose that creeps until its work budget ends it takes 3.7 million on the four-cylinder engine (and
/// crept for 52 s before there was one).
const POSE: u64 = 1_000_000;

/// Drive the rod-on-piston-pin hinge of cylinder `cyl` to `deg` from the assembled pose. The pose either solves, and then every
/// mate holds (measured afresh), the driven hinge reads `deg`, and every piston sits where the closed form puts it for the crank
/// angle the solve reached; or it is refused with `mateConflict` / `motionSolveBudgetExceeded`. Returns (solved, effort).
fn drive_rod_pin(e: &Engine, cyl: usize, deg: f64) -> (bool, u64) {
    let id = format!("F{}", 202 + 10 * cyl);
    let mut run = motion::Runner::new(&e.body, &e.asm);
    let t = effort();
    let r = run.solve(&[(id.clone(), deg)]);
    let s = effort() - t;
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
    let (rows, most) = within(3_000_000, "rod pin drives", || {
        let e = engine(20.0, 60.0, &[0.0, 180.0, 180.0, 0.0]);
        let mut rows = vec![];
        let mut most = 0;
        for cyl in [0, 1, 3] {
            for deg in [0.5, 1.0, 2.0, 5.0, 10.0, -5.0, 30.0] {
                let (ok, s) = drive_rod_pin(&e, cyl, deg);
                most = most.max(s);
                rows.push((cyl, deg, ok));
            }
        }
        (rows, most)
    });
    for (cyl, deg, ok) in &rows {
        // within the tilt the rod can reach, the crank turns to match; past it, no pose exists
        assert_eq!(*ok, deg.abs() < 19.0, "cylinder {cyl} at {deg}: solved {ok}");
    }
    eprintln!("hardest pose: effort {most}");
    assert!(most < POSE, "effort of the hardest pose: {most}, at most {POSE} expected");
}

#[test]
fn a_hinge_driven_inside_one_closed_loop_matches_the_crank_it_implies() {
    within(1_000_000, "single loop", || {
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
    let (s, spent) = within(3_000_000, "sweep", || {
        let e = engine(20.0, 60.0, &[0.0, 180.0, 180.0, 0.0]);
        let t = effort();
        let o = motion::SweepOpts { contact: motion::ContactOpts::off(), steps: 20, tol: 0.05, ..motion::SweepOpts::default() };
        let s = motion::sweep(&e.body, &e.asm, "F212", 0.0, 30.0, &o).unwrap();
        (s, effort() - t)
    });
    // the rod stops at or before the tilt it reaches no further (19.47 degrees: the crank at 90, where the crank races ahead of the
    // rod, so the stop may come as a flip)
    assert!(matches!(s.stop, motion::StopReason::Solver { .. } | motion::StopReason::BranchJump { .. }), "{:?}", s.stop);
    assert!(s.reached > 15.0 && s.reached < 19.48, "reached {}", s.reached);
    eprintln!("sweep: effort {spent}");
    // measured 280 000; one pose creeping to its work budget would take 3.7 million
    assert!(spent < 1_500_000, "effort {spent}");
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
    within(5_000_000, "budgets", || {
        let unlimited = motion::Budgets { pose_work: Some(0), pose_ms: 0.0, request_ms: 0.0 };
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
    within(1_000_000, "work budget", || {
        let e = engine(20.0, 60.0, &[0.0, 180.0, 180.0, 0.0]);
        let tight = motion::Budgets { pose_work: Some(5), ..motion::Budgets::default() };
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
    let (capped, free) = within(1_000_000, "request budget", || {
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

/// A wheel (`F20`) on the ground's pivot pin, hinge `F300`, and a couple `F301` (ratio 1) from `leader` to it.
fn wheel(leader: &str) -> Vec<String> {
    wheel_r(leader, 1.0, 0.0)
}
/// [`wheel`] with the couple's ratio and offset.
fn wheel_r(leader: &str, ratio: f64, offset: f64) -> Vec<String> {
    vec![
        ins("F20", &plate(-10.0, 10.0, &[0.0], 3.2), r#","dy":40"#),
        mate("F300", "hinge", "F4.S.e1@F20.1", "F4.S.e1@F1.1", ""),
        format!(r#"{{"type":"mate","id":"F301","kind":"couple","leader":"{leader}","follower":"F300","ratio":{ratio},"offset":{offset}}}"#),
    ]
}
/// `x` degrees brought into (-180, 180].
fn wrap180(x: f64) -> f64 {
    let y = x.rem_euclid(360.0);
    if y > 180.0 { y - 360.0 } else { y }
}

#[test]
fn a_couple_leader_the_parts_turn_carries_its_follower() {
    within(1_000_000, "couple leader", || {
        // the crank leads the wheel
        let e = engine_with(20.0, 60.0, &[0.0], &wheel("F100"));
        // driven through its leader: the wheel follows
        let mut run = motion::Runner::new(&e.body, &e.asm);
        assert!(run.solve(&[(DRV.to_string(), 30.0)]).is_ok(), "{:?}", run.conflict);
        assert!((measured(&run, "F300") - 30.0).abs() < 1e-6, "{}", measured(&run, "F300"));
        // a joint inside the loop turns the crank, which the pose does not drive: the couple carries the wheel to the crank's new
        // angle (it was left behind, or the pose refused)
        for deg in [5.0, -12.0] {
            let mut run = motion::Runner::new(&e.body, &e.asm);
            let t = effort();
            let r = run.solve(&[("F202".to_string(), deg)]);
            let spent = effort() - t;
            assert!(spent < POSE, "{deg}: effort {spent}, at most {POSE} expected");
            assert!(r.is_ok(), "{deg}: {r:?} {:?}", run.conflict);
            residuals_ok(&run).unwrap();
            let crank = measured(&run, DRV);
            assert!(crank.abs() > 1.0, "{deg}: the crank turned ({crank})");
            assert!((measured(&run, "F300") - crank).abs() < 1e-6, "{deg}: wheel {} crank {crank}", measured(&run, "F300"));
            assert!((measured(&run, "F202") - deg).abs() < 1e-6);
        }
        // the leader on the loop (the rod's piston-pin hinge), the crank driven: the wheel turns with the rod, whatever else rides
        // the loop
        let e = engine_with(20.0, 60.0, &[0.0], &wheel("F202"));
        for deg in [30.0, 75.0, -140.0] {
            let mut run = motion::Runner::new(&e.body, &e.asm);
            assert!(run.solve(&[(DRV.to_string(), deg)]).is_ok(), "{deg}: {:?}", run.conflict);
            residuals_ok(&run).unwrap();
            let lead = measured(&run, "F202");
            assert!(lead.abs() > 1.0, "{deg}: {lead}");
            assert!((measured(&run, "F300") - lead).abs() < 1e-6, "{deg}: wheel {} leader {lead}", measured(&run, "F300"));
            e.check_pose(&places(&run), deg, "leader on the loop");
        }
        // a whole study: every pose meets the couple
        let poses: Vec<Vec<(String, f64)>> = (0..=24).map(|i| vec![(DRV.to_string(), 15.0 * i as f64)]).collect();
        for p in motion::solve_poses(&e.body, &e.asm, &poses).unwrap() {
            assert!(p.error.is_none(), "{:?}", p.error);
        }
    });
}

#[test]
fn a_follower_that_cannot_be_carried_is_refused_naming_the_leader() {
    within(1_000_000, "follower on the loop", || {
        // the crank leads the rod's own hinge on the crank pin (on the loop): driving the rod's other hinge turns the crank, and
        // the follower then cannot take the couple's value without a second drive of the rod
        let extra = vec![r#"{"type":"mate","id":"F301","kind":"couple","leader":"F100","follower":"F200","ratio":1,"offset":0}"#.to_string()];
        let e = engine_with(20.0, 60.0, &[0.0], &extra);
        let mut run = motion::Runner::new(&e.body, &e.asm);
        let t = effort();
        let r = run.solve(&[("F202".to_string(), 5.0)]);
        let spent = effort() - t;
        assert!(spent < POSE, "effort {spent}, at most {POSE} expected");
        assert_eq!(r.as_ref().map_err(|e| e.0.as_str()), Err("mateConflict"), "{r:?}");
        let c = run.conflict.clone().expect("the couple named");
        assert_eq!(c.coupling, "F301");
        assert_eq!(c.mates, vec!["F100".to_string(), "F200".to_string()]);
        assert!(c.detail.contains("drive F100 instead"), "{}", c.detail);
    });
}

fn json_of(p: &motion::Pose) -> String {
    ck_json::to_string(&p.to_json())
}

#[test]
fn a_refused_pose_changes_nothing_after_it() {
    within(2_000_000, "refused poses", || {
        let e = engine(20.0, 60.0, &[0.0, 180.0]);
        let crank = |d: f64| vec![(DRV.to_string(), d)];
        let alone = motion::solve_poses(&e.body, &e.asm, &[crank(30.0), crank(60.0)]).unwrap();
        assert!(alone.iter().all(|p| p.error.is_none()));
        // a value that is not a number, and poses past the rod's reach (solved part way, then refused), in between
        let bad: [Vec<(String, f64)>; 4] = [crank(f64::NAN), crank(f64::INFINITY), vec![("F202".to_string(), 40.0)], vec![("F212".to_string(), -35.0)]];
        for (i, b) in bad.into_iter().enumerate() {
            let with = motion::solve_poses(&e.body, &e.asm, &[crank(30.0), b.clone(), crank(60.0)]).unwrap();
            assert_eq!(json_of(&with[0]), json_of(&alone[0]));
            // refused before anything moved, or undone exactly after the solve moved parts: the pose after it is the same, bit
            // for bit
            let _ = i;
            assert_eq!(json_of(&with[2]), json_of(&alone[1]), "{b:?}");
            // the refused pose carries the placements of the last good one, never a half-solved state
            assert!(with[1].error.is_some(), "{b:?}");
            assert_eq!(with[1].places, with[0].places, "{b:?}");
        }
        // a value that is not a number is refused before anything moves, naming the driver and why
        let p = &motion::solve_poses(&e.body, &e.asm, &[crank(f64::NAN)]).unwrap()[0];
        assert_eq!(p.error, Some(("invalidValue".to_string(), Some(DRV.to_string()))));
        assert!(p.detail.as_deref().is_some_and(|d| d.contains("not a finite number")), "{:?}", p.detail);
    });
}

#[test]
fn a_study_of_a_pose_the_parts_cannot_reach_ends_in_seconds() {
    // both hinges of a rod driven (on the crank pin and on the piston pin): the part-by-part pass creeps and never settles; with
    // no host clock (native, the gate) each pose crept for 10 to 20 s before
    let (ps, one, spent) = within(60_000_000, "both hinges", || {
        let e = engine(20.0, 60.0, &[0.0, 180.0, 180.0, 0.0]);
        let poses: Vec<Vec<(String, f64)>> = (0..361).map(|i| vec![("F200".to_string(), 40.0 + i as f64), ("F202".to_string(), 5.0)]).collect();
        let t = effort();
        motion::solve_poses(&e.body, &e.asm, &poses[..1]).unwrap();
        let one = effort() - t;
        let t = effort();
        let ps = motion::solve_poses(&e.body, &e.asm, &poses).unwrap();
        (ps, one, effort() - t)
    });
    eprintln!("one pose out of reach: effort {one}; 361 of them: {spent}");
    // the pose ends at its work budget (measured 3.7 million), and the study costs the three poses that run out of theirs: the rest
    // are refused unsolved
    assert!(one < 10_000_000, "one pose: effort {one}");
    assert!(spent < 4 * one, "the study: effort {spent}, one pose {one}");
    assert!(ps.iter().all(|p| p.error.is_some()));
    // after a few poses out of budget the rest is refused unsolved, naming the first cause
    let over = ps.iter().position(|p| p.detail.as_deref().is_some_and(|d| d.starts_with("Not solved"))).expect("the rest stopped");
    assert_eq!(over, 3, "stopped at {over}");
    for p in &ps[over..] {
        assert_eq!(p.error.as_ref().map(|e| e.0.as_str()), Some("motionSolveBudgetExceeded"));
        let d = p.detail.as_deref().unwrap();
        assert!(d.contains("in a row") && d.contains("The first: The solve of this pose was stopped"), "{d}");
        assert_eq!(p.places, ps[0].places);
    }
}

#[test]
fn a_hinge_driven_past_its_limits_mate_is_a_conflict_naming_the_limit() {
    // a door on a hinge (F3) whose swing a `limits` mate (F4) stops at 110 degrees: the drive and the limit move the door in turn,
    // so a pose past it never settles; it is refused as a conflict naming the limit, never as out of budget, and it does not count
    // towards stopping the rest of the request
    let (ps, spent) = within(1_000_000, "door past its limit", || {
        let p = Part::parse(include_str!("fixtures/assembly-hinge-door.ckpart")).unwrap();
        let mut ex = Brep::new();
        let res = regen(&p, &RegenOpts::default(), &mut ex);
        assert!(res.errors.is_empty());
        let (body, asm) = (ex.body.clone().unwrap(), ex.asm.clone());
        let door = |d: f64| vec![("F3".to_string(), d)];
        let single = motion::solve_poses(&body, &asm, &[door(150.0)]).unwrap();
        let study: Vec<_> = [50.0, 150.0, 60.0, 150.0, 170.0, 130.0, 160.0, 80.0, -150.0, 100.0].into_iter().map(door).collect();
        let t = effort();
        let ps = motion::solve_poses(&body, &asm, &study).unwrap();
        (single.into_iter().chain(ps).collect::<Vec<_>>(), effort() - t)
    });
    for (i, p) in ps.iter().enumerate() {
        let past = [0, 2, 4, 5, 6, 7, 9].contains(&i);
        if past {
            assert_eq!(p.error, Some(("mateConflict".to_string(), Some("F3".to_string()))), "{i}: {:?}", p.detail);
            assert_eq!(p.mates, vec!["F4".to_string()], "{i}");
            let d = p.detail.as_deref().unwrap_or("");
            // (-150, index 9, is below the closed door; the others are past 110)
            let (bound, at) = if i == 9 { ("min of F4", "0") } else { ("max of F4", "110") };
            assert!(d.contains(bound) && d.contains(at), "{i}: {d}");
        } else {
            assert!(p.error.is_none(), "{i}: {:?} {:?}", p.error, p.detail);
        }
    }
    eprintln!("door study: effort {spent}");
    // measured 19 000 for the ten poses
    assert!(spent < 200_000, "effort {spent}");
}

#[test]
fn a_carried_couple_counts_the_whole_turns_of_its_leader() {
    // a camshaft: the crank leads a wheel; past 180 degrees the crank's measured angle wraps, and a nudge of the rod that turns
    // the crank a little must carry the wheel a little (as driving the crank there does), not half a turn. The crank turned
    // through the loop has no bound on its turn, so a ratio that is not a whole number (the whole turns matter) is refused
    // naming the couple; a whole-number ratio is carried
    within(3_000_000, "camshaft", || {
        for ratio in [0.5, 2.0, -2.0, -0.5] {
            let e = engine_with(20.0, 60.0, &[0.0], &wheel_r("F100", ratio, 0.0));
            for start in [350.0, 190.0, 170.0, 10.0, 530.0] {
                let mut run = motion::Runner::new(&e.body, &e.asm);
                assert!(run.solve(&[(DRV.to_string(), start)]).is_ok());
                let rod = measured(&run, "F202");
                let r = run.solve(&[("F202".to_string(), rod + 0.01)]);
                if ratio.fract() != 0.0 {
                    assert_eq!(r.as_ref().map_err(|e| e.0.as_str()), Err("mateConflict"), "{ratio} {start}");
                    assert_eq!(run.conflict.as_ref().map(|c| c.coupling.as_str()), Some("F301"));
                    continue;
                }
                assert!(r.is_ok(), "{ratio} {start}: {r:?} {:?}", run.conflict);
                residuals_ok(&run).unwrap();
                let crank = start + wrap180(measured(&run, DRV) - start);
                assert!((crank - start).abs() < 1.0 && (crank - start).abs() > 1e-4, "{ratio} {start}: crank {crank}");
                let carried = measured(&run, "F300");
                // the crank driven straight to where the nudge took it
                let mut run = motion::Runner::new(&e.body, &e.asm);
                assert!(run.solve(&[(DRV.to_string(), start)]).is_ok());
                assert!(run.solve(&[(DRV.to_string(), crank)]).is_ok());
                let straight = measured(&run, "F300");
                assert!(wrap180(carried - straight).abs() < 1e-6, "{ratio} {start}: carried {carried}, driven {straight}");
                assert!(wrap180(straight - ratio * crank).abs() < 1e-6, "{ratio} {start}: {straight} for crank {crank}");
            }
        }
    });
}

#[test]
fn a_couple_off_its_value_is_carried_even_when_its_leader_stays() {
    within(1_000_000, "couple off at rest", || {
        // the rod's piston-pin hinge leads a wheel at ratio 2, offset 10: in the assembled pose both read 0, off by 10
        let e = engine_with(20.0, 60.0, &[0.0], &wheel_r("F202", 2.0, 10.0));
        for crank in [0.0, 1e-9, 15.0, 0.0] {
            let mut run = motion::Runner::new(&e.body, &e.asm);
            assert!(run.solve(&[(DRV.to_string(), crank)]).is_ok(), "{crank}: {:?}", run.conflict);
            let (lead, fol) = (measured(&run, "F202"), measured(&run, "F300"));
            assert!(wrap180(fol - (2.0 * lead + 10.0)).abs() < 1e-6, "{crank}: wheel {fol} for leader {lead}");
        }
        // a chain: the rod pin leads the wheel (1), the wheel leads a second wheel (2, offset 5)
        let mut extra = wheel_r("F202", 1.0, 0.0);
        extra.push(ins("F21", &plate(-10.0, 10.0, &[0.0], 3.2), r#","dy":55"#));
        extra.push(mate("F400", "hinge", "F4.S.e1@F21.1", "F4.S.e1@F1.1", ""));
        extra.push(r#"{"type":"mate","id":"F401","kind":"couple","leader":"F300","follower":"F400","ratio":2,"offset":5}"#.to_string());
        let e = engine_with(20.0, 60.0, &[0.0], &extra);
        let poses: Vec<Vec<(String, f64)>> = [0.0, 30.0, 200.0, 0.0].iter().map(|c| vec![(DRV.to_string(), *c)]).collect();
        let mut run = motion::Runner::new(&e.body, &e.asm);
        for p in &poses {
            assert!(run.solve(p).is_ok(), "{p:?}: {:?}", run.conflict);
            let (a, b, c) = (measured(&run, "F202"), measured(&run, "F300"), measured(&run, "F400"));
            assert!(wrap180(b - a).abs() < 1e-6 && wrap180(c - (2.0 * b + 5.0)).abs() < 1e-6, "{p:?}: {a} {b} {c}");
        }
    });
}

#[test]
fn a_study_with_refused_poses_between_gives_the_plain_study_bit_for_bit() {
    // poses that run out of budget (both hinges of rod 0 driven, one past its reach) between the poses of a crank study: every crank pose is the
    // same, bit for bit, as in the study alone (a refused pose is undone exactly; before, rounding built up until valid poses were
    // refused)
    let (plain, mixed, alone, spent) = within(60_000_000, "refused poses between", || {
        let e = engine(20.0, 60.0, &[0.0, 180.0, 180.0, 0.0]);
        let crank: Vec<Vec<(String, f64)>> = (0..=360).map(|i| vec![(DRV.to_string(), i as f64)]).collect();
        let mut mix = vec![];
        for (i, p) in crank.iter().enumerate() {
            if i % 10 == 5 {
                // (the rod pin past the tilt the rod can reach: never a pose, and the part-by-part pass creeps to the budget)
                mix.push(vec![("F200".to_string(), 3.0), ("F202".to_string(), 40.0)]);
            }
            mix.push(p.clone());
        }
        // (both studies under a work budget of 1000 per pose rather than the assembly's 8400: every crank pose settles well
        // inside it, bit for bit as with the default, and each refused pose stops after 1000 units instead of 8400, which took
        // about 35 s of the test's time on the box)
        let b = motion::Budgets { pose_work: Some(1000), ..Default::default() };
        let t = effort();
        let plain = motion::solve_poses_budget(&e.body, &e.asm, &crank, &motion::ContactOpts::off(), &b).unwrap();
        let alone = effort() - t;
        let t = effort();
        let mixed = motion::solve_poses_budget(&e.body, &e.asm, &mix, &motion::ContactOpts::off(), &b).unwrap();
        (plain, mixed, alone, effort() - t)
    });
    assert!(plain.iter().all(|p| p.error.is_none()));
    let refused: Vec<_> = mixed.iter().filter(|p| p.error.is_some()).collect();
    assert_eq!(refused.len(), 36);
    let solved: Vec<String> = mixed.iter().filter(|p| p.error.is_none()).map(json_of).collect();
    assert_eq!(solved.len(), plain.len());
    for (i, (a, b)) in solved.iter().zip(plain.iter().map(json_of)).enumerate() {
        assert!(*a == b, "crank pose {i} differs");
    }
    eprintln!("crank study alone: effort {alone}; with the refused poses: {spent}");
    // each refused pose stops at the work budget of 1000 (measured 370 000 each; 3.7 million at the assembly's own 8400)
    assert!(spent < alone + 36 * 800_000, "effort {spent}, the crank study alone {alone}");
}

#[test]
fn a_pose_past_a_limit_on_a_loop_is_a_conflict_and_does_not_stop_the_study() {
    within(10_000_000, "piston limit", || {
        // a `limits` mate on the piston's travel in its bore
        let mut found = None;
        for lim in [r#","min":-230,"max":-190"#, r#","min":190,"max":230"#] {
            for (a, b) in [("F2.C0@F11.1", "F2.C0@F12.1"), ("F2.C1@F11.1", "F2.C1@F12.1")] {
                if found.is_none() {
                    found = engine_try(20.0, 60.0, &[0.0], &[mate("F260", "limits", a, b, lim)]).ok();
                }
            }
        }
        let e = found.expect("a limits mate on the piston builds");
        let crank = |c: f64| vec![(DRV.to_string(), c)];
        // the limit stops the piston somewhere between 30 and 120 degrees of crank (the sweep finds where)
        let o = motion::SweepOpts { contact: motion::ContactOpts::off(), ..motion::SweepOpts::default() };
        let s = motion::sweep(&e.body, &e.asm, DRV, 0.0, 180.0, &o).unwrap();
        let motion::StopReason::Limit(hit) = &s.stop else { panic!("{:?}", s.stop) };
        assert_eq!(hit.mate, "F260");
        let at = s.reached;
        assert!(at > 30.0 && at < 150.0, "{at}");
        let study = [150.0, 160.0, 170.0, 30.0, 175.0, 20.0];
        let ps = motion::solve_poses(&e.body, &e.asm, &study.iter().map(|c| crank(*c)).collect::<Vec<_>>()).unwrap();
        for (c, p) in study.iter().zip(&ps) {
            if *c > at {
                assert_eq!(p.error, Some(("mateConflict".to_string(), Some(DRV.to_string()))), "{c}: {:?}", p.detail);
                assert_eq!(p.mates, vec!["F260".to_string()], "{c}");
                assert!(p.detail.as_deref().is_some_and(|d| d.contains("of F260")), "{c}: {:?}", p.detail);
            } else {
                assert!(p.error.is_none(), "{c}: {:?} {:?}", p.error, p.detail);
            }
        }
    });
}

/// The turn of hinge `id` (degrees, whole turns counted) at each crank angle `0, sgn, 2 sgn, ... 360 sgn` of a 1-degree crank
/// study of the plain engine (no couple: nothing refused).
fn stepped_hinge(id: &str, sgn: f64) -> Vec<f64> {
    let e = engine(20.0, 60.0, &[0.0]);
    let mut run = motion::Runner::new(&e.body, &e.asm);
    let mut acc = measured(&run, id);
    let mut out = vec![acc];
    for k in 1..=360 {
        let before = measured(&run, id);
        assert!(run.solve(&[(DRV.to_string(), sgn * k as f64)]).is_ok(), "{k}");
        acc += wrap180(measured(&run, id) - before);
        out.push(acc);
    }
    out
}

#[test]
fn a_couple_led_by_a_hinge_on_a_moving_part_is_refused_unless_its_swing_is_bounded() {
    within(15_000_000, "crank and rod", || {
        // the rod's hinge on the crank pin (F200) turns a whole turn per crank turn: led at 0.5, a crank pose in one go is either
        // placed as the 1-degree study places it or refused naming the couple (the measured turn is right only within half a
        // turn, and nothing bounds this hinge's turn)
        let e = engine_with(20.0, 60.0, &[0.0], &wheel_r("F200", 0.5, 0.0));
        for sgn in [1.0, -1.0] {
            let truth = stepped_hinge("F200", sgn);
            assert!(truth[360].abs() > 300.0, "{}", truth[360]);
            for k in 1..=360 {
                let t = sgn * k as f64;
                let mut run = motion::Runner::new(&e.body, &e.asm);
                match run.solve(&[(DRV.to_string(), t)]) {
                    Ok(()) => {
                        let (got, want) = (measured(&run, "F300"), 0.5 * truth[k]);
                        assert!(wrap180(got - want).abs() < 1e-6, "F100 {t}: wheel {got}, the study gives {want}");
                        assert!(![190.0, 270.0, 300.0, -300.0].contains(&t), "F100 {t} came back solved");
                    }
                    Err(r) => {
                        assert_eq!(r.0, "mateConflict", "F100 {t}");
                        let c = run.conflict.as_ref().expect("the couple named");
                        assert_eq!((c.coupling.as_str(), r.1.as_deref()), ("F301", Some("F301")), "F100 {t}");
                    }
                }
            }
        }
        // led at ratio 1 the whole turns do not matter: every pose is carried
        for t in [90.0, 170.0, 190.0, 270.0, 300.0, -300.0, 720.0] {
            let e = engine_with(20.0, 60.0, &[0.0], &wheel_r("F200", 1.0, 0.0));
            let mut run = motion::Runner::new(&e.body, &e.asm);
            assert!(run.solve(&[(DRV.to_string(), t)]).is_ok(), "ratio 1, F100 {t}: {:?}", run.conflict);
            assert!(wrap180(measured(&run, "F300") - measured(&run, "F200")).abs() < 1e-6, "ratio 1, F100 {t}");
        }
        // the rod's hinge on the piston pin (F202) swings less than 20 degrees either way (the crank's reach, 20, is shorter than
        // the rod, 60): its measured turn is its turn, and a couple at 0.5 solves at every crank angle
        let e = engine_with(20.0, 60.0, &[0.0], &wheel_r("F202", 0.5, 0.0));
        let targets: Vec<f64> = (-36..=72).map(|k| 10.0 * k as f64).chain([190.0, 270.0, 300.0, -300.0, 720.0, 1000.0]).collect();
        for t in targets {
            let mut run = motion::Runner::new(&e.body, &e.asm);
            assert!(run.solve(&[(DRV.to_string(), t)]).is_ok(), "F202 leader, F100 {t}: {:?}", run.conflict);
            let lead = wrap180(measured(&run, "F202"));
            assert!(lead.abs() < 20.0, "F100 {t}: {lead}");
            assert!(wrap180(measured(&run, "F300") - 0.5 * lead).abs() < 1e-6, "F202 leader, F100 {t}");
        }
    });
}

#[test]
fn a_bounded_leader_set_by_half_a_turn_or_more_is_refused_naming_the_couple() {
    within(1_000_000, "bounded leader set by whole turns", || {
        // rod 30, crank 20: the piston-pin hinge F202 swings less than 42 degrees either way; set to 370 it would sit at 10 and
        // the couple would give the wheel 185, a turn no motion of the parts makes: refused naming the couple, nothing moved
        let e = engine_with(20.0, 30.0, &[0.0], &wheel_r("F202", 0.5, 0.0));
        let mut run = motion::Runner::new(&e.body, &e.asm);
        assert!(run.solve(&[("F202".to_string(), 10.0)]).is_ok(), "{:?}", run.conflict);
        assert!(wrap180(measured(&run, "F300") - 5.0).abs() < 1e-6);
        let before = places(&run);
        for v in [370.0, -350.0, 190.0] {
            let r = run.solve(&[("F202".to_string(), v)]);
            assert_eq!(r.as_ref().map_err(|e| (e.0.as_str(), e.1.as_deref())), Err(("mateConflict", Some("F301"))), "{v}");
            assert_eq!(run.conflict.as_ref().map(|c| c.coupling.as_str()), Some("F301"));
            assert_eq!(places(&run), before, "{v}: nothing moved");
        }
        // within half a turn of where it is, it solves
        assert!(run.solve(&[("F202".to_string(), -20.0)]).is_ok(), "{:?}", run.conflict);
        assert!(wrap180(measured(&run, "F300") + 10.0).abs() < 1e-6);
    });
}

#[test]
fn a_held_ground_hinge_leads_its_couple_with_a_symmetric_mate_on_the_ground() {
    within(1_000_000, "symmetric mate on the ground", || {
        // a wheel F300 on the ground's pin, off every loop and held while the crank turns, leads a second wheel F400 at 0.5; a
        // symmetric mate places a plate F40 against the ground elsewhere: the ground is not a part the symmetric mate can move,
        // so F300 still holds its value and every crank pose solves with the couple met
        let mut extra = vec![
            ins("F20", &plate(-10.0, 10.0, &[0.0], 3.2), r#","dy":40"#),
            mate("F300", "hinge", "F4.S.e1@F20.1", "F4.S.e1@F1.1", ""),
            ins("F21", &plate(-10.0, 10.0, &[0.0], 3.2), r#","dy":55"#),
            mate("F400", "hinge", "F4.S.e1@F21.1", "F4.S.e1@F1.1", ""),
            r#"{"type":"mate","id":"F401","kind":"couple","leader":"F300","follower":"F400","ratio":0.5,"offset":0}"#.to_string(),
        ];
        for sym in [false, true] {
            if sym {
                extra.push(ins("F40", &plate(70.0, 90.0, &[], 3.2), r#","dy":-5"#));
                extra.push(mate("F330", "symmetric", "F2.C0@F40.1", "F2.C1@F1.1", r#","c":"F2.C0@F1.1""#));
            }
            let e = engine_with(20.0, 60.0, &[0.0], &extra);
            let mut run = motion::Runner::new(&e.body, &e.asm);
            for v in [30.0, 190.0, 400.0] {
                let r = run.solve(&[(DRV.to_string(), v)]);
                assert!(r.is_ok(), "symmetric {sym}, F100 {v}: {r:?} {:?}", run.conflict);
                let (a, b) = (measured(&run, "F300"), measured(&run, "F400"));
                assert!(wrap180(b - 0.5 * a).abs() < 1e-6, "symmetric {sym}, F100 {v}: {a} {b}");
            }
        }
    });
}
