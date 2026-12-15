//! The robust retries of a failed boolean are gated by deterministic effort, not by the host clock: a boolean that needs a
//! robust retry gives the same result with a clock that races past the old 12 s gate (10 s per reading), with a stopped
//! clock and with no clock at all. (With the old wall-clock gate the racing clock made it `booleanBudgetExceeded`.)
//! The operands: a torus cut by its bitangent (Villarceau) plane, whose plain ladder fails and whose first robust retry
//! builds it.
use ck_geom::{Frame, Vec2, Vec3};
use ck_ops::boolean::{boolean, Op};
use ck_topo::body::Body;
use ck_topo::mass::mass_props;
use ck_topo::make::revolve::revolve;
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::cell::Cell;
use std::f64::consts::TAU;

const R: f64 = 10.0;
const RR: f64 = 3.0;

fn torus() -> Body {
    let fr = Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::new(0.0, 0.0, -1.0), z: Vec3::Y };
    let outer = ProfileLoop::new(vec![ProfileSeg::circle("c", Vec2::new(R, 0.0), RR)]);
    revolve("F1", &Profile::new(fr, vec![ProfileRegion { outer, holes: vec![] }]), Vec3::ZERO, Vec3::Z, 0.0, TAU).unwrap()
}

/// The half space above the bitangent plane, as a big slab.
fn slab() -> Body {
    let t = (RR / R).asin();
    let n = Vec3::new(0.0, -t.sin(), t.cos());
    let fr = Frame { o: Vec3::ZERO, x: Vec3::X, y: n.cross(Vec3::X), z: n };
    let l = 100.0;
    let p = [Vec2::new(-l, -l), Vec2::new(l, -l), Vec2::new(l, l), Vec2::new(-l, l)];
    let lp = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(&format!("e{}", i + 1), p[i], p[(i + 1) % 4])).collect());
    extrude("F2", &Profile::new(fr, vec![ProfileRegion { outer: lp, holes: vec![] }]), ExtrudeOpts { s0: 0.0, s1: 50.0, dir: None, draft: 0.0 }).unwrap()
}

thread_local! { static NOW: Cell<f64> = const { Cell::new(0.0) }; }
fn racing_clock() -> f64 {
    NOW.with(|t| {
        t.set(t.get() + 10_000.0);
        t.get()
    })
}
fn stopped_clock() -> f64 {
    5_000.0
}

/// The cut and the intersect on a thread of their own with the given clock: (op, error or (volume bits, faces, edges)).
fn run(clock: Option<fn() -> f64>) -> Vec<Result<(u64, usize, usize), String>> {
    std::thread::spawn(move || {
        if let Some(c) = clock {
            ck_core::budget::set_clock(c);
        }
        let (t, s) = (torus(), slab());
        [Op::Cut, Op::Intersect]
            .into_iter()
            .map(|op| boolean(&t, &s, op, 1e-6).map(|o| (mass_props(&o.body).volume.to_bits(), o.body.num_faces(), o.body.edge_ids().count())))
            .collect()
    })
    .join()
    .unwrap()
}

#[test]
fn a_boolean_rescued_by_a_robust_retry_does_not_depend_on_the_clock() {
    let none = run(None);
    assert!(none.iter().all(|r| r.is_ok()), "{none:?}");
    assert_eq!(run(Some(stopped_clock)), none, "stopped clock");
    assert_eq!(run(Some(racing_clock)), none, "a clock 10 s per reading");
}

/// With the work bound below what the plain ladder did, the retries are not started on any machine: the boolean reports
/// the geometry's failure, `booleanFailed` with the diagnosis of its last attempt, never a budget error, with or without
/// a clock.
#[test]
fn a_boolean_past_the_work_bound_fails_as_booleanfailed() {
    for clock in [None, Some(racing_clock as fn() -> f64)] {
        let errs = std::thread::spawn(move || {
            if let Some(c) = clock {
                ck_core::budget::set_clock(c);
            }
            ck_ops::boolean::apply::set_robust_retry_work(Some(0));
            let (t, s) = (torus(), slab());
            [Op::Cut, Op::Intersect].into_iter().map(|op| boolean(&t, &s, op, 1e-6).err()).collect::<Vec<_>>()
        })
        .join()
        .unwrap();
        // at least one of the two needed the robust retry; whatever failed failed as the geometry
        assert!(errs.iter().any(|e| e.is_some()), "clock {}: {errs:?}", clock.is_some());
        for e in errs.into_iter().flatten() {
            assert!(e.starts_with("booleanFailed"), "clock {}: {e}", clock.is_some());
        }
    }
}

/// One effort bound for a boolean and the caller's retries of it ([`ck_ops::boolean::apply::CallBudget`]): with the bound
/// set to what one rescued boolean spends, the boolean is rescued once; repeated inside the same open budget (as the
/// fuzzy and perturbed retries do) its robust retry is no longer started and it fails as the geometry, while outside a
/// budget each repetition is rescued afresh.
#[test]
fn the_retries_of_one_call_share_one_bound() {
    std::thread::spawn(|| {
        use ck_ops::boolean::apply::{set_robust_retry_work, CallBudget};
        let effort = || ck_core::budget::work() + ck_core::budget::evals();
        let (t, s) = (torus(), slab());
        // an op that needs the robust retry: it fails with the bound at 0 and builds without one
        set_robust_retry_work(Some(0));
        let op = [Op::Cut, Op::Intersect].into_iter().find(|&op| boolean(&t, &s, op, 1e-6).is_err()).expect("an op that needs the robust retry");
        set_robust_retry_work(None);
        let e0 = effort();
        assert!(boolean(&t, &s, op, 1e-6).is_ok());
        let one = effort() - e0;
        set_robust_retry_work(Some(one));
        assert!(boolean(&t, &s, op, 1e-6).is_ok() && boolean(&t, &s, op, 1e-6).is_ok(), "outside a budget each call has the whole bound");
        {
            let _b = CallBudget::open(&t, &s);
            assert!(!CallBudget::spent());
            assert!(boolean(&t, &s, op, 1e-6).is_ok());
            {
                let _inner = CallBudget::open(&t, &s); // nested: keeps the outer start
                let e = boolean(&t, &s, op, 1e-6).expect_err("the shared bound is spent");
                assert!(e.starts_with("booleanFailed"), "{e}");
            }
            assert!(CallBudget::spent());
        }
        assert!(!CallBudget::spent(), "closed");
        set_robust_retry_work(None);
    })
    .join()
    .unwrap();
}
