//! Cables through point pulleys, checked against closed forms worked out here: statics, block and tackle, slack and
//! re-tension, a cable that would have to stretch, and motions over time (an Atwood machine, a snap, a release).

use ck_mbd::{Error, Mass, Mechanism, Motion, Profile, V3};

const G: f64 = 9806.65;

fn close(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} != {b} (tol {tol})");
}

fn unit(a: V3) -> V3 {
    let n = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    [a[0] / n, a[1] / n, a[2] / n]
}

/// A body on a vertical slider on the ground at `at`.
fn hanging(m: &mut Mechanism, at: V3) -> usize {
    let b = m.body(at);
    m.slider(Some(b), None, at, [0.0, 0.0, 1.0]);
    b
}

/// The acceptance case: a weight on a vertical slider at (0,0,500), a ground pulley at (0,0,1000), and the cable on to
/// (400,0,0) on a lever hinged about y at the origin, its angle held. Returns the mechanism, weight, cable, hinge drive.
fn lever() -> (Mechanism, usize, usize, usize) {
    let mut m = Mechanism::new();
    let w = hanging(&mut m, [0.0, 0.0, 500.0]);
    let l = m.body([0.0, 0.0, 0.0]);
    let h = m.hinge(Some(l), None, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
    let turn = m.turn(h).unwrap();
    let c = m.cable(&[(Some(w), [0.0, 0.0, 500.0]), (None, [0.0, 0.0, 1000.0]), (Some(l), [400.0, 0.0, 0.0])], None).unwrap();
    (m, w, c, turn)
}

#[test]
fn a_weight_over_a_pulley_pulls_the_lever_with_its_own_weight() {
    let (mut m, w, c, turn) = lever();
    let loads = [(m.anchor(Some(w), [0.0, 0.0, 500.0]), [0.0, 0.0, -500.0])];
    m.slacken(&loads).unwrap();
    let f = m.statics(&loads).unwrap();
    close(f.tension(c), 500.0, 1e-9);
    assert_eq!(f.taut(c), Some(true));
    // the cable pulls (400,0,0) towards the pulley with 500 N; the drive holds its moment about y
    let u = unit([-400.0, 0.0, 1000.0]);
    let moment_y = 0.0 * u[0] * 500.0 - 400.0 * u[2] * 500.0;
    close(f.effort(turn), -moment_y, 1e-6);
    close(f.effort(turn), 400.0 * 500.0 * 1000.0 / (400.0f64 * 400.0 + 1e6).sqrt(), 1e-6);
    // every point of the cable takes the same tension along both its segments
    let on_lever: Vec<_> = f.wrenches().iter().filter(|x| x.joint == c && x.body == 1).collect();
    assert_eq!(on_lever.len(), 1);
    (0..3).for_each(|k| close(on_lever[0].force[k], 500.0 * u[k], 1e-9));
    let on_weight: Vec<_> = f.wrenches().iter().filter(|x| x.joint == c && x.body == w).collect();
    (0..3).for_each(|k| close(on_weight[0].force[k], [0.0, 0.0, 500.0][k], 1e-9));
}

#[test]
fn a_load_that_would_have_the_cable_push_leaves_it_slack_and_the_weight_unheld() {
    let (mut m, w, c, _) = lever();
    let loads = [(m.anchor(Some(w), [0.0, 0.0, 500.0]), [0.0, 0.0, 300.0])];
    m.slacken(&loads).unwrap();
    assert_eq!(m.cable_state(c).map(|s| s.2), Some(false));
    assert!(matches!(m.statics(&loads), Err(Error::NotHeld { .. })));
    // and back: a load down takes it taut again
    let down = [(loads[0].0, [0.0, 0.0, -200.0])];
    m.slacken(&down).unwrap();
    close(m.statics(&down).unwrap().tension(c), 200.0, 1e-9);
}

/// A block on a vertical slider hung by `falls` vertical parts of one cable (pulleys on the block and on the ground,
/// each a pair of points a wheel apart), the free end on a hand on a vertical slider held by a drive.
fn tackle(falls: usize) -> (Mechanism, usize, usize, usize, usize) {
    let mut m = Mechanism::new();
    let block = hanging(&mut m, [0.0, 0.0, 0.0]);
    let hand_x = 100.0 * falls as f64;
    let hand = hanging(&mut m, [hand_x, 0.0, 0.0]);
    let drive = m.drive(hand, [hand_x, 0.0, 0.0], [0.0, 0.0, 1.0]);
    // up and down between ground pulleys at z 1000 and block pulleys at z 0, each a pair of points 100 apart
    let mut points = vec![(None, [0.0, 0.0, 1000.0])];
    for p in 0..falls / 2 {
        let x = 200.0 * p as f64;
        points.extend([(Some(block), [x, 0.0, 0.0]), (Some(block), [x + 100.0, 0.0, 0.0]), (None, [x + 100.0, 0.0, 1000.0]), (None, [x + 200.0, 0.0, 1000.0])]);
    }
    points.push((Some(hand), [hand_x, 0.0, 0.0]));
    let c = m.cable(&points, None).unwrap();
    (m, block, hand, drive, c)
}

#[test]
fn block_and_tackle_divides_the_load_by_the_falls_and_multiplies_the_travel() {
    for falls in [2usize, 4] {
        let (mut m, block, hand, drive, c) = tackle(falls);
        let loads = [(m.anchor(Some(block), [0.0, 0.0, 0.0]), [0.0, 0.0, -1200.0])];
        m.slacken(&loads).unwrap();
        let f = m.statics(&loads).unwrap();
        close(f.tension(c), 1200.0 / falls as f64, 1e-8);
        // the hand's drive holds the free end down against the tension
        close(f.effort(drive), -1200.0 / falls as f64, 1e-8);
        // pull the hand down 200: the block rises 200 / falls
        m.set_drive(drive, -200.0);
        m.solve().unwrap();
        close(m.bodies[hand].pos[2], -200.0, 1e-9);
        close(m.bodies[block].pos[2], 200.0 / falls as f64, 1e-8);
    }
}

#[test]
fn a_spring_pushes_the_cable_slack_below_its_preload_and_the_cable_takes_the_rest_above_it() {
    // the weight on its slider, a spring below it pushing up with 300 N (2 N/mm), the cable up over the pulley to the lever
    let build = || {
        let (mut m, w, c, _) = lever();
        m.strut(Some(w), [0.0, 0.0, 500.0], None, [0.0, 0.0, 0.0], 2.0, 300.0, None, None);
        (m, w, c)
    };
    for (load, tension, rise) in [(600.0, 300.0, 0.0), (500.0, 200.0, 0.0), (100.0, 0.0, 100.0), (0.0, 0.0, 150.0)] {
        let (mut m, w, c) = build();
        let loads = [(m.anchor(Some(w), [0.0, 0.0, 500.0]), [0.0, 0.0, -load])];
        m.settle_cables(&loads).unwrap();
        let f = m.statics(&loads).unwrap();
        close(m.bodies[w].pos[2], 500.0 + rise, 1e-6);
        close(f.tension(c), tension, 1e-6);
        assert_eq!(f.taut(c), Some(tension > 0.0), "load {load}");
    }
    // from slack (no load) a load past the preload pulls it taut again
    let (mut m, w, c) = build();
    let at = m.anchor(Some(w), [0.0, 0.0, 500.0]);
    m.settle_cables(&[(at, [0.0, 0.0, 0.0])]).unwrap();
    assert_eq!(m.cable_state(c).map(|s| s.2), Some(false));
    let loads = [(at, [0.0, 0.0, -450.0])];
    m.settle_cables(&loads).unwrap();
    close(m.bodies[w].pos[2], 500.0, 1e-6);
    close(m.statics(&loads).unwrap().tension(c), 150.0, 1e-6);
}

#[test]
fn a_cable_that_would_have_to_stretch_is_refused_and_named() {
    let mut m = Mechanism::new();
    let b = hanging(&mut m, [0.0, 0.0, 0.0]);
    let d = m.drive(b, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
    let c = m.cable(&[(Some(b), [0.0, 0.0, 0.0]), (None, [0.0, 0.0, 1000.0])], None).unwrap();
    // driving towards the anchor leaves it slack
    m.set_drive(d, 100.0);
    m.solve().unwrap();
    let (now, length, _) = m.cable_state(c).unwrap();
    close(now, 900.0, 1e-9);
    close(length, 1000.0, 0.0);
    m.slacken(&[]).unwrap();
    assert_eq!(m.cable_state(c).map(|s| s.2), Some(false));
    // driving away from it cannot be met
    m.set_drive(d, -10.0);
    assert!(matches!(m.solve(), Err(Error::Unsolved { .. })));
    assert_eq!(m.stretched_cable(), Some(c));
}

#[test]
fn bad_cables_are_refused() {
    let mut m = Mechanism::new();
    let b = m.body([0.0; 3]);
    assert!(m.cable(&[(Some(b), [0.0; 3])], None).is_none());
    assert!(m.cable(&[(None, [0.0; 3]), (None, [1.0, 0.0, 0.0])], None).is_none());
    assert!(m.cable(&[(Some(b), [0.0; 3]), (None, [0.0; 3])], None).is_none());
    assert!(m.cable(&[(Some(b), [0.0; 3]), (None, [10.0, 0.0, 0.0])], Some(9.0)).is_none());
    assert!(m.cable(&[(Some(7), [0.0; 3]), (None, [10.0, 0.0, 0.0])], None).is_none());
    let c = m.cable(&[(Some(b), [0.0; 3]), (None, [10.0, 0.0, 0.0])], Some(12.0)).unwrap();
    assert_eq!(m.cable_state(c), Some((10.0, 12.0, false)));
}

fn point_mass(kg: f64, at: V3) -> Mass {
    Mass { mass: kg * 1e-3, centre: at, inertia: [0.0; 6] }
}

#[test]
fn atwood_machine_accelerates_and_pulls_as_the_closed_form_says() {
    let (m1, m2) = (10.0, 6.0);
    let mut m = Mechanism::new();
    let a = hanging(&mut m, [0.0, 0.0, 0.0]);
    let b = hanging(&mut m, [100.0, 0.0, 0.0]);
    let c = m.cable(&[(Some(a), [0.0, 0.0, 0.0]), (None, [0.0, 0.0, 1000.0]), (None, [100.0, 0.0, 1000.0]), (Some(b), [100.0, 0.0, 0.0])], None).unwrap();
    let mut motion = Motion::new(m, &[point_mass(m1, [0.0; 3]), point_mass(m2, [100.0, 0.0, 0.0])], [0.0, 0.0, -G]);
    motion.start(false, 1e-9, 1e-3, 0.3).unwrap();
    let e0 = motion.energy().total();
    let acc = G * (m1 - m2) / (m1 + m2);
    let tension = 2.0 * m1 * m2 * 1e-3 * G / (m1 + m2);
    for t in [0.1, 0.3] {
        motion.advance(t).unwrap();
        let s = motion.snapshot().unwrap();
        close(s.centres[a][2], -0.5 * acc * t * t, 1e-6);
        close(s.centres[b][2], 0.5 * acc * t * t, 1e-6);
        close(s.forces.tension(c), tension, 1e-6 * tension);
        close(s.energy.total(), e0, 1e-6 * s.energy.kinetic);
    }
    assert_eq!(motion.cable_logs()[0].slackened, 0);
}

#[test]
fn a_tackle_lifts_a_block_against_a_lighter_counterweight() {
    // 2 falls: the block rises at g (2 m - M) / (M + 4 m), the counterweight falls twice as fast
    let (big, small) = (10.0, 6.0);
    let mut m = Mechanism::new();
    let block = hanging(&mut m, [0.0, 0.0, 0.0]);
    let weight = hanging(&mut m, [300.0, 0.0, 0.0]);
    let pts = [(None, [0.0, 0.0, 1000.0]), (Some(block), [0.0, 0.0, 0.0]), (Some(block), [100.0, 0.0, 0.0]), (None, [100.0, 0.0, 1000.0]), (None, [300.0, 0.0, 1000.0]), (Some(weight), [300.0, 0.0, 0.0])];
    let c = m.cable(&pts, None).unwrap();
    let mut motion = Motion::new(m, &[point_mass(big, [50.0, 0.0, 0.0]), point_mass(small, [300.0, 0.0, 0.0])], [0.0, 0.0, -G]);
    motion.start(false, 1e-9, 1e-3, 0.2).unwrap();
    motion.advance(0.2).unwrap();
    let s = motion.snapshot().unwrap();
    let rise = G * (2.0 * small - big) / (big + 4.0 * small);
    close(s.centres[block][2], 0.5 * rise * 0.04, 1e-6);
    close(s.centres[weight][2], -rise * 0.04, 1e-6);
    close(s.forces.tension(c), small * 1e-3 * (G - 2.0 * rise), 1e-6);
}

#[test]
fn a_mass_thrown_up_flies_slack_then_snaps_taut_and_hangs() {
    let v0 = 1000.0;
    let mut m = Mechanism::new();
    let b = hanging(&mut m, [0.0, 0.0, 0.0]);
    let c = m.cable(&[(Some(b), [0.0, 0.0, 0.0]), (None, [0.0, 0.0, 1000.0])], None).unwrap();
    let mut motion = Motion::new(m, &[point_mass(10.0, [0.0; 3])], [0.0, 0.0, -G]);
    motion.set_velocity(b, [0.0, 0.0, v0], [0.0; 3]);
    motion.start(false, 1e-9, 1e-3, 0.4).unwrap();
    let e0 = motion.energy().total();
    // in flight: slack, no tension, a free fall
    motion.advance(0.1).unwrap();
    let s = motion.snapshot().unwrap();
    assert_eq!(s.forces.taut(c), Some(false));
    assert_eq!(s.forces.tension(c), 0.0);
    close(s.centres[b][2], v0 * 0.1 - 0.5 * G * 0.01, 1e-6);
    close(s.velocities[b][0][2], v0 - G * 0.1, 1e-6);
    // back at the start after 2 v0 / g with v0 down: the snap stops it, taking all of its kinetic energy
    motion.advance(0.4).unwrap();
    let s = motion.snapshot().unwrap();
    assert_eq!(s.forces.taut(c), Some(true));
    close(s.centres[b][2], 0.0, 1e-6);
    close(s.velocities[b][0][2], 0.0, 1e-6);
    close(s.forces.tension(c), 10.0 * 1e-3 * G, 1e-9);
    let log = motion.cable_logs()[0];
    assert_eq!((log.slackened, log.tightened), (0, 1));
    let kinetic = 0.5 * 10.0 * 1e-3 * v0 * v0;
    close(log.snap_loss, kinetic, 1e-5 * kinetic);
    close(s.energy.dissipated, kinetic, 1e-5 * kinetic);
    close(s.energy.total(), e0, 1e-5 * kinetic);
}

#[test]
fn a_hanger_accelerated_down_faster_than_gravity_lets_the_cable_go_slack_when_its_tension_reaches_nothing() {
    // the anchor's acceleration is -10 g t: the tension m (g + a) falls to nothing at t = 0.1 exactly
    let mut m = Mechanism::new();
    let mass = hanging(&mut m, [0.0, 0.0, 0.0]);
    let anchor = hanging(&mut m, [0.0, 0.0, 1000.0]);
    let d = m.drive(anchor, [0.0, 0.0, 1000.0], [0.0, 0.0, 1.0]);
    let c = m.cable(&[(Some(mass), [0.0, 0.0, 0.0]), (Some(anchor), [0.0, 0.0, 1000.0])], None).unwrap();
    let k = 10.0 * G;
    let profile = Profile::new(vec![0.0, 0.2], vec![1000.0, 1000.0 - k * 0.008 / 6.0]).unwrap().with_end_rates(0.0, -k * 0.04 / 2.0);
    let mut motion = Motion::new(m, &[point_mass(10.0, [0.0; 3]), point_mass(1.0, [0.0, 0.0, 1000.0])], [0.0, 0.0, -G]);
    assert!(motion.follow(d, profile, 1.0));
    motion.start(false, 1e-9, 1e-3, 0.15).unwrap();
    let e0 = motion.energy().total();
    motion.advance(0.05).unwrap();
    let s = motion.snapshot().unwrap();
    close(s.forces.tension(c), 10.0 * 1e-3 * G * (1.0 - 10.0 * 0.05), 1e-6);
    motion.advance(0.15).unwrap();
    let s = motion.snapshot().unwrap();
    assert_eq!(s.forces.taut(c), Some(false));
    assert_eq!(motion.cable_logs()[0].slackened, 1);
    // let go at 0.1 moving with the anchor (-k 0.01 / 2), then a free fall for 0.05 s
    let v = -k * 0.01 / 2.0 - G * 0.05;
    close(s.velocities[mass][0][2], v, 1e-4);
    close(s.energy.total(), e0, 1e-6 * s.energy.kinetic.max(1.0));
}

#[test]
fn a_drive_pulling_a_slack_cable_past_its_length_in_a_motion_is_refused() {
    let mut m = Mechanism::new();
    let b = hanging(&mut m, [0.0, 0.0, 0.0]);
    let d = m.drive(b, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
    let c = m.cable(&[(Some(b), [0.0, 0.0, 0.0]), (None, [0.0, 0.0, 1000.0])], Some(1010.0)).unwrap();
    let mut motion = Motion::new(m, &[point_mass(1.0, [0.0; 3])], [0.0, 0.0, -G]);
    motion.follow(d, Profile::new(vec![0.0, 1.0], vec![0.0, -100.0]).unwrap(), 1.0);
    motion.start(false, 1e-8, 1e-2, 1.0).unwrap();
    assert_eq!(motion.advance(1.0), Err(Error::Stretched { joint: c }));
    assert!(motion.time() > 0.0 && motion.time() < 1.0);
}

// Review items: a snap that jerks another cable slack, an excursion inside one step, a point through its pulley,
// a redundant net of cables, a release on a looping path.

#[test]
fn a_snap_that_jerks_another_taut_cable_lets_it_go_instead_of_having_it_push() {
    // A hangs at rest on cable 1; cable 2 runs from A over two pulleys down to B, slack by 10 mm, B falling at 1 m/s.
    // Both cables only pull: at the snap A is jerked up and cable 1 goes slack; vB' = mB vB / (mA + mB), vA' = -vB',
    // and the snap takes KE_B mA / (mA + mB).
    let (ma, mb, v0) = (10.0, 6.0, 1000.0);
    let mut m = Mechanism::new();
    let a = hanging(&mut m, [0.0, 0.0, 0.0]);
    let b = hanging(&mut m, [100.0, 0.0, 0.0]);
    let c1 = m.cable(&[(Some(a), [0.0, 0.0, 0.0]), (None, [0.0, 0.0, 1000.0])], None).unwrap();
    let pts = [(Some(a), [0.0, 0.0, 0.0]), (None, [0.0, 0.0, 1000.0]), (None, [100.0, 0.0, 1000.0]), (Some(b), [100.0, 0.0, 0.0])];
    let c2 = m.cable(&pts, Some(2110.0)).unwrap();
    let mut motion = Motion::new(m, &[point_mass(ma, [0.0; 3]), point_mass(mb, [100.0, 0.0, 0.0])], [0.0, 0.0, -G]);
    motion.set_velocity(b, [0.0, 0.0, -v0], [0.0; 3]);
    motion.start(false, 1e-9, 1e-3, 0.03).unwrap();
    let e0 = motion.energy().total();
    let ts = (-v0 + (v0 * v0 + 2.0 * G * 10.0).sqrt()) / G;
    let vb = -(v0 + G * ts);
    motion.advance(ts + 1e-6).unwrap();
    let s = motion.snapshot().unwrap();
    let after = mb * vb / (ma + mb);
    close(s.velocities[b][0][2], after, 1e-3 * after.abs());
    close(s.velocities[a][0][2], -after, 1e-3 * after.abs());
    assert_eq!((s.forces.taut(c1), s.forces.taut(c2)), (Some(false), Some(true)));
    let logs = motion.cable_logs();
    assert_eq!((logs[0].slackened, logs[1].tightened), (1, 1));
    let loss = 0.5 * mb * 1e-3 * vb * vb * ma / (ma + mb);
    close(logs[1].snap_loss, loss, 1e-4 * loss);
    close(s.energy.total(), e0, 1e-6 * loss);
}

#[test]
fn a_cable_taut_only_inside_one_step_is_seen() {
    // a cable down to a ground point 1000 below, length 1301.5: taut above z = 301.5. Thrown up to an apex of g/2
    // (0.25)^2 = 306.46 at t = 0.25, the mass is above 301.5 only from 0.218 to 0.282, inside one step of 0.1. The snap stops it there; the
    // cable cannot hold it up from below, so it is let go at once and the mass falls from rest at 301.5.
    let mut m = Mechanism::new();
    let b = hanging(&mut m, [0.0, 0.0, 0.0]);
    let c = m.cable(&[(Some(b), [0.0, 0.0, 0.0]), (None, [0.0, 0.0, -1000.0])], Some(1301.5)).unwrap();
    let mut motion = Motion::new(m, &[point_mass(10.0, [0.0; 3])], [0.0, 0.0, -G]);
    motion.set_velocity(b, [0.0, 0.0, G * 0.25], [0.0; 3]);
    motion.start(false, 1e-6, 0.1, 0.4).unwrap();
    motion.advance(0.4).unwrap();
    let s = motion.snapshot().unwrap();
    let apex = 0.5 * G * 0.25 * 0.25;
    let hit = 0.25 - (2.0 * (apex - 301.5) / G).sqrt();
    close(s.centres[b][2], 301.5 - 0.5 * G * (0.4 - hit).powi(2), 1e-6);
    let log = motion.cable_logs()[0];
    assert_eq!((log.tightened, log.slackened), (1, 1));
    let v = G * (0.25 - hit);
    close(log.snap_loss, 0.5 * 10.0 * 1e-3 * v * v, 1e-6);
    assert_eq!(s.forces.taut(c), Some(false));
}

#[test]
fn a_point_driven_into_its_pulley_is_refused_in_a_sweep_and_in_a_motion() {
    let build = || {
        let mut m = Mechanism::new();
        let a = hanging(&mut m, [0.0, 0.0, 0.0]);
        let w = hanging(&mut m, [100.0, 0.0, 0.0]);
        let d = m.drive(a, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
        let c = m.cable(&[(Some(a), [0.0, 0.0, 0.0]), (None, [0.0, 0.0, 500.0]), (None, [100.0, 0.0, 500.0]), (Some(w), [100.0, 0.0, 0.0])], None).unwrap();
        (m, a, w, d, c)
    };
    let (mut m, _, w, d, c) = build();
    for z in [100.0, 499.0] {
        m.set_drive(d, z);
        m.solve().unwrap();
        close(m.bodies[w].pos[2], -z, 1e-9);
    }
    // within a millionth of the cable of the pulley, or past it in one move
    m.set_drive(d, 499.9999);
    assert_eq!(m.solve(), Err(Error::ThroughPulley { joint: c }));
    m.set_drive(d, 520.0);
    assert_eq!(m.solve(), Err(Error::ThroughPulley { joint: c }));
    close(m.bodies[w].pos[2], -499.0, 1e-9);
    let (m, a, w, d, c) = build();
    let mut motion = Motion::new(m, &[point_mass(1.0, [0.0; 3]), point_mass(1.0, [100.0, 0.0, 0.0])], [0.0, 0.0, -G]);
    motion.follow(d, Profile::new(vec![0.0, 1.0], vec![0.0, 1000.0]).unwrap().with_end_rates(1000.0, 1000.0), 1.0);
    motion.set_velocity(a, [0.0, 0.0, 1000.0], [0.0; 3]);
    motion.set_velocity(w, [0.0, 0.0, -1000.0], [0.0; 3]);
    motion.start(false, 1e-8, 1e-2, 1.0).unwrap();
    assert_eq!(motion.advance(1.0), Err(Error::ThroughPulley { joint: c }));
    assert!(motion.time() > 0.49 && motion.time() < 0.5, "{}", motion.time());
}

#[test]
fn a_redundant_net_finds_the_pulling_set_that_holds_the_load() {
    // a point held by cables to anchors at 0, 60 and 210 degrees in the xz plane, load (-500, 0, -1000): the 60 and
    // 210 degree cables hold it with 1232.05 and 133.97 N and the 0 degree one is slack. Letting go the one the least
    // forces would have push first drops a needed cable.
    let mut m = Mechanism::new();
    let b = m.body([0.0; 3]);
    let cs: Vec<usize> = [0.0f64, 60.0, 210.0]
        .iter()
        .map(|d| {
            let r = d.to_radians();
            m.cable(&[(Some(b), [0.0; 3]), (None, [1000.0 * r.cos(), 0.0, 1000.0 * r.sin()])], None).unwrap()
        })
        .collect();
    let loads = [(m.anchor(Some(b), [0.0; 3]), [-500.0, 0.0, -1000.0])];
    m.slacken(&loads).unwrap();
    assert_eq!(m.cables_taut(), vec![false, true, true]);
    let f = m.statics(&loads).unwrap();
    let (s60, c60, s210, c210) = (60f64.to_radians().sin(), 60f64.to_radians().cos(), 210f64.to_radians().sin(), 210f64.to_radians().cos());
    // T60 (c60, s60) + T210 (c210, s210) = (500, 1000)
    let det = c60 * s210 - c210 * s60;
    close(f.tension(cs[1]), (500.0 * s210 - 1000.0 * c210) / det, 1e-6);
    close(f.tension(cs[2]), (c60 * 1000.0 - s60 * 500.0) / det, 1e-6);
    // and a load no pulling set holds: the net leaves it unheld
    let up = [(loads[0].0, [0.0, 0.0, 0.0]), (loads[0].0, [0.0, 1000.0, 0.0])];
    m.slacken(&up).unwrap();
    assert!(matches!(m.statics(&up), Err(Error::NotHeld { .. })));
}

#[test]
fn a_bob_looping_on_a_cable_lets_go_at_120_degrees_and_flies() {
    // at the bottom with v0^2 = 3.5 g L the tension reaches nothing 120 degrees up, with v^2 = g L / 2
    let l = 1000.0;
    let mut m = Mechanism::new();
    let b = m.body([0.0, 0.0, -l]);
    let c = m.cable(&[(Some(b), [0.0, 0.0, -l]), (None, [0.0, 0.0, 0.0])], None).unwrap();
    let v0 = (3.5 * G * l).sqrt();
    let mut motion = Motion::new(m, &[Mass { mass: 1e-3, centre: [0.0, 0.0, -l], inertia: [1e-3, 1e-3, 1e-3, 0.0, 0.0, 0.0] }], [0.0, 0.0, -G]);
    motion.set_velocity(b, [v0, 0.0, 0.0], [0.0; 3]);
    motion.start(false, 1e-9, 1e-3, 1.0).unwrap();
    // the time to 120 degrees, by Simpson's rule on dt = L dphi / v
    let (n, phi) = (20000, 120f64.to_radians());
    let f = |p: f64| l / (v0 * v0 - 2.0 * G * l * (1.0 - p.cos())).sqrt();
    let h = phi / n as f64;
    let t_r = (f(0.0) + f(phi) + (1..n).map(|k| if k % 2 == 1 { 4.0 } else { 2.0 } * f(k as f64 * h)).sum::<f64>()) * h / 3.0;
    let vr = (0.5 * G * l).sqrt();
    let dt = 0.05;
    motion.advance(t_r + dt).unwrap();
    let s = motion.snapshot().unwrap();
    close(s.centres[b][0], l * phi.sin() + vr * phi.cos() * dt, 1e-6);
    close(s.centres[b][2], -l * phi.cos() + vr * phi.sin() * dt - 0.5 * G * dt * dt, 1e-6);
    assert_eq!(s.forces.taut(c), Some(false));
    assert_eq!((motion.cable_logs()[0].slackened, motion.cable_logs()[0].tightened), (1, 0));
}

#[test]
fn a_cable_at_its_length_shortening_at_the_start_is_taken_up_where_it_is_past_it_again() {
    // 10 kg on a vertical slider hangs on a cable at its length, thrown up at 10 mm/s: the cable is slack at once, the
    // mass is back at the same place 2 v / g later falling at 10 mm/s, and the snap stops it (loss 1/2 m v^2), all inside
    // the first step of 1 s. Taken up at the start, the snap would let it go again and the step repeat for ever.
    let mut m = Mechanism::new();
    let b = hanging(&mut m, [0.0, 0.0, 0.0]);
    let c = m.cable(&[(Some(b), [0.0, 0.0, 0.0]), (None, [0.0, 0.0, 1000.0])], None).unwrap();
    let mut motion = Motion::new(m, &[point_mass(10.0, [0.0; 3])], [0.0, 0.0, -G]);
    motion.set_velocity(b, [0.0, 0.0, 10.0], [0.0; 3]);
    motion.start(false, 1e-6, 1.0, 2.0).unwrap();
    motion.advance(2.0).unwrap();
    let s = motion.snapshot().unwrap();
    close(s.centres[b][2], 0.0, 1e-6);
    close(s.velocities[b][0][2], 0.0, 1e-6);
    assert_eq!(s.forces.taut(c), Some(true));
    close(s.forces.tension(c), 10.0 * G * 1e-3, 1e-6);
    let log = motion.cable_logs()[0];
    assert_eq!(log.tightened, 1);
    close(log.snap_loss, 0.5 * 10.0 * 1e-3 * 100.0, 1e-6);
}

#[test]
fn a_taut_cable_whose_tension_is_nothing_at_the_start_and_rising_stays_taut() {
    // a bob at the top of its loop at the critical speed (v^2 = g L): the tension is nothing there and rises as it comes
    // down. Let go at the start, it would fly and snap back. Half a turn on it is at the bottom with v^2 = 5 g L.
    let l = 1000.0;
    let mut m = Mechanism::new();
    let b = m.body([0.0, 0.0, l]);
    let c = m.cable(&[(Some(b), [0.0, 0.0, l]), (None, [0.0, 0.0, 0.0])], None).unwrap();
    let mut motion = Motion::new(m, &[Mass { mass: 1e-3, centre: [0.0, 0.0, l], inertia: [1e-3, 1e-3, 1e-3, 0.0, 0.0, 0.0] }], [0.0, 0.0, -G]);
    let v0 = (G * l).sqrt();
    motion.set_velocity(b, [v0, 0.0, 0.0], [0.0; 3]);
    motion.start(false, 1e-9, 1e-2, 2.0).unwrap();
    // the time to the bottom, by Simpson's rule on dt = L dphi / v
    let (n, phi) = (20000, std::f64::consts::PI);
    let f = |p: f64| l / (v0 * v0 + 2.0 * G * l * (1.0 - p.cos())).sqrt();
    let h = phi / n as f64;
    let t = (f(0.0) + f(phi) + (1..n).map(|k| if k % 2 == 1 { 4.0 } else { 2.0 } * f(k as f64 * h)).sum::<f64>()) * h / 3.0;
    motion.advance(t).unwrap();
    let s = motion.snapshot().unwrap();
    close(s.centres[b][2], -l, 1e-5);
    close(s.velocities[b][0][0], -(5.0 * G * l).sqrt(), 1e-5);
    assert_eq!(s.forces.taut(c), Some(true));
    assert_eq!((motion.cable_logs()[0].slackened, motion.cable_logs()[0].tightened), (0, 0));
}

#[test]
fn over_random_rigs_no_taut_cable_pushes_no_slack_cable_is_past_its_length_and_the_energy_account_closes() {
    // weights on vertical sliders hung from the ceiling, tied to the floor, sprung and tied to each other over two
    // ceiling pulleys, some slack, some thrown: every frame, a taut cable pulls (to 1e-6 of the largest tension), a
    // slack one is not past its length (1e-6 of the longest), and kinetic + potential + dissipated - input stays put
    let mut seed = 0x9e37_79b9_7f4a_7c15u64;
    let mut rnd = move || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as f64 / (1u64 << 53) as f64
    };
    let mut followed = 0;
    for _ in 0..40 {
        let n = 2 + (rnd() * 2.0) as usize;
        let mut m = Mechanism::new();
        let xs: Vec<f64> = (0..n).map(|i| 300.0 * i as f64).collect();
        let bodies: Vec<usize> = xs.iter().map(|&x| hanging(&mut m, [x, 0.0, 0.0])).collect();
        let mut masses = Vec::new();
        let mut cables: Vec<(usize, Vec<(Option<usize>, V3)>, f64)> = Vec::new();
        let mut add = |m: &mut Mechanism, pts: Vec<(Option<usize>, V3)>, slack: f64| {
            let path: f64 = pts.windows(2).map(|w| norm(sub(w[1].1, w[0].1))).sum();
            let c = m.cable(&pts, Some(path + slack)).unwrap();
            cables.push((c, pts, path + slack));
        };
        for (i, &b) in bodies.iter().enumerate() {
            let x = xs[i];
            masses.push(point_mass(1.0 + 19.0 * rnd(), [x, 0.0, 0.0]));
            let slack = if rnd() < 0.5 { 0.0 } else { 30.0 * rnd() };
            if rnd() < 0.8 {
                add(&mut m, vec![(Some(b), [x, 0.0, 0.0]), (None, [x + 1.0, 0.0, 1000.0])], slack);
            }
            if rnd() < 0.3 {
                add(&mut m, vec![(Some(b), [x, 0.0, 0.0]), (None, [x - 1.0, 0.0, -1000.0])], 30.0 * rnd());
            }
            if rnd() < 0.4 {
                m.strut(Some(b), [x, 0.0, 0.0], None, [x, 0.0, -500.0], 0.5 + 5.0 * rnd(), 200.0 * rnd(), None, None);
            }
        }
        for i in 0..n {
            for j in i + 1..n {
                if rnd() < 0.5 {
                    let pts = vec![(Some(bodies[i]), [xs[i], 0.0, 0.0]), (None, [xs[i] + 2.0, 0.0, 1100.0]), (None, [xs[j] - 2.0, 0.0, 1100.0]), (Some(bodies[j]), [xs[j], 0.0, 0.0])];
                    add(&mut m, pts, if rnd() < 0.5 { 0.0 } else { 20.0 * rnd() });
                }
            }
        }
        let scale0: f64 = masses.iter().map(|m| m.mass).sum::<f64>() * G;
        let mut motion = Motion::new(m, &masses, [0.0, 0.0, -G]);
        for &b in &bodies {
            if rnd() < 0.5 {
                motion.set_velocity(b, [0.0, 0.0, -500.0 + 1000.0 * rnd()], [0.0; 3]);
            }
        }
        let longest = [1e-3, 0.02, 0.1, 0.5][(rnd() * 4.0) as usize];
        // a rig the springs and cables cannot hold at the start, or that pulls a weight into a pulley, is refused
        // (checked elsewhere); the rest are followed
        if motion.start(false, 1e-8, longest, 0.5).is_err() {
            continue;
        }
        let e0 = motion.energy().total();
        let mut scale = scale0;
        for k in 1..=25 {
            if motion.advance(0.02 * k as f64).is_err() {
                break;
            }
            let s = motion.snapshot().unwrap();
            scale = scale.max(s.energy.kinetic);
            let largest = cables.iter().map(|c| s.forces.tension(c.0).abs()).fold(G * 1e-3, f64::max);
            for (c, pts, length) in &cables {
                let path: f64 = pts
                    .iter()
                    .map(|(b, p)| b.map_or(*p, |b| s.centres[b]))
                    .collect::<Vec<V3>>()
                    .windows(2)
                    .map(|w| norm(sub(w[1], w[0])))
                    .sum();
                match s.forces.taut(*c) {
                    Some(true) => assert!(s.forces.tension(*c) >= -1e-6 * largest, "cable {c} pushes {}", s.forces.tension(*c)),
                    _ => assert!(path - length <= 1e-6 * 2000.0, "slack cable {c} past its length by {}", path - length),
                }
            }
            assert!((s.energy.total() - e0).abs() <= 1e-5 * scale, "energy off {:e} of the scale", (s.energy.total() - e0) / scale);
        }
        followed += 1;
    }
    assert!(followed >= 20, "{followed}");
}

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn norm(a: V3) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}
