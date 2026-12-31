use ck_mbd::{camber_toe, caster, cross, dot, sub, Error, Mechanism};

fn close(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() < tol, "{a} != {b}");
}

/// A left front double wishbone: each arm is two links to one ball joint, plus a tie rod.
/// `top_y` is how far inboard the upper pivots sit (200 makes the arms equal and parallel).
fn wishbone(top_y: f64) -> (Mechanism, usize, usize, [usize; 5]) {
    let mut m = Mechanism::new();
    let u = m.body([0.0, 600.0, 300.0]);
    let (low, up, tie) = ([0.0, 550.0, 200.0], [0.0, 550.0, 400.0], [120.0, 550.0, 300.0]);
    let links = [
        m.link(Some(u), low, None, [100.0, 200.0, 200.0]),
        m.link(Some(u), low, None, [-100.0, 200.0, 200.0]),
        m.link(Some(u), up, None, [100.0, top_y, 400.0]),
        m.link(Some(u), up, None, [-100.0, top_y, 400.0]),
        m.link(Some(u), tie, None, [120.0, 200.0, 300.0]),
    ];
    let d = m.drive(u, [0.0, 600.0, 300.0], [0.0, 0.0, 1.0]);
    (m, u, d, links)
}

#[test]
fn equal_parallel_arms_keep_the_wheel_upright() {
    let (mut m, u, d, _) = wishbone(200.0);
    for travel in [-80.0, -20.0, 35.0, 80.0] {
        m.set_drive(d, 300.0 + travel);
        m.solve().expect("reachable");
        let (camber, toe) = camber_toe(m.bodies[u].rotate([0.0, 1.0, 0.0]));
        close(camber, 0.0, 1e-7);
        close(toe, 0.0, 1e-7);
        close(m.bodies[u].pos[2], 300.0 + travel, 1e-8);
        close(m.bodies[u].pos[1], 600.0 - 350.0 + (350.0_f64 * 350.0 - travel * travel).sqrt(), 1e-7);
    }
}

#[test]
fn a_shorter_upper_arm_gains_negative_camber_in_bump() {
    let (mut m, u, d, _) = wishbone(300.0);
    m.set_drive(d, 360.0);
    m.solve().expect("reachable");
    let (camber, _) = camber_toe(m.bodies[u].rotate([0.0, 1.0, 0.0]));
    assert!(camber < -0.3 && camber > -10.0, "{camber}");
}

#[test]
fn travel_out_of_reach_is_refused_and_the_pose_kept() {
    let (mut m, u, d, _) = wishbone(200.0);
    m.set_drive(d, 900.0);
    assert!(matches!(m.solve(), Err(Error::Unsolved { .. })));
    close(m.bodies[u].pos[2], 300.0, 1e-12);
}

#[test]
fn link_forces_balance_the_wheel_load() {
    let (mut m, u, d, links) = wishbone(300.0);
    m.set_drive(d, 340.0);
    m.solve().expect("reachable");
    // the drive is the road: it pushes the hub up, the links and the drive hold a side load
    let hub = m.anchor(Some(u), m.bodies[u].pos);
    let load = [50.0, -800.0, 3000.0];
    let f = m.statics(&[(hub, load)]).expect("held");
    let ground = [[100.0, 200.0, 200.0], [-100.0, 200.0, 200.0], [100.0, 300.0, 400.0], [-100.0, 300.0, 400.0], [120.0, 200.0, 300.0]];
    let on_body = [[0.0, 550.0, 200.0], [0.0, 550.0, 200.0], [0.0, 550.0, 400.0], [0.0, 550.0, 400.0], [120.0, 550.0, 300.0]];
    let mut start = Mechanism::new();
    start.body([0.0, 600.0, 300.0]);
    let mut sum = [load[0], load[1], load[2] + f.effort(d)];
    let mut moment = [0.0; 3];
    for i in 0..5 {
        let p = m.point(start.anchor(Some(0), on_body[i]));
        let along = sub(ground[i], p);
        let force = along.map(|c| c * f.tension(links[i]) / dot(along, along).sqrt());
        let t = cross(sub(p, m.bodies[u].pos), force);
        for k in 0..3 {
            sum[k] += force[k];
            moment[k] += t[k];
        }
    }
    sum.iter().chain(&moment).for_each(|&v| close(v, 0.0, 1e-4));
}

#[test]
fn a_hanging_rod_is_in_tension_and_a_free_hinge_is_not_held() {
    let mut m = Mechanism::new();
    let b = m.body([0.0, 0.0, -100.0]);
    let rod = m.link(Some(b), [0.0, 0.0, -100.0], None, [0.0; 3]);
    let weight = m.anchor(Some(b), [0.0, 0.0, -100.0]);
    close(m.statics(&[(weight, [0.0, 0.0, -10.0])]).expect("held").tension(rod), 10.0, 1e-7);

    let mut m = Mechanism::new();
    let arm = m.body([50.0, 0.0, 0.0]);
    let pin = m.hinge(Some(arm), None, [0.0; 3], [0.0, 1.0, 0.0]);
    let tip = m.anchor(Some(arm), [100.0, 0.0, 0.0]);
    assert!(matches!(m.statics(&[(tip, [0.0, 0.0, -10.0])]), Err(Error::NotHeld { .. })));
    let prop = m.drive(arm, [100.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
    let f = m.statics(&[(tip, [0.0, 0.0, -10.0])]).expect("held");
    close(f.effort(prop), 10.0, 1e-7);
    f.reaction(pin).iter().for_each(|&v| close(v, 0.0, 1e-7));
    // the hinge turns about y only
    m.set_drive(prop, 60.0);
    m.solve().expect("reachable");
    let across = m.bodies[arm].rotate([0.0, 1.0, 0.0]);
    close(across[1], 1.0, 1e-9);
}

#[test]
fn moving_the_rack_steers_and_keeps_the_rod_length() {
    let (mut m, u, _, links) = wishbone(200.0);
    m.move_ground_end(links[4], [120.0, 210.0, 300.0]);
    m.solve().expect("reachable");
    let (camber, toe) = camber_toe(m.bodies[u].rotate([0.0, 1.0, 0.0]));
    // the arm is in front of the steering axis, so pushing the left rod outwards turns that wheel outwards (toe out)
    assert!(toe < -1.0 && toe > -10.0, "{toe}");
    close(camber, 0.0, 1e-6);
    let end = m.bodies[u].rotate([120.0, -50.0, 0.0]);
    let p = [0, 1, 2].map(|k| m.bodies[u].pos[k] + end[k]);
    let rod = sub(p, [120.0, 210.0, 300.0]);
    close(dot(rod, rod).sqrt(), 350.0, 1e-7);
}

#[test]
fn caster_is_positive_when_the_top_of_the_steering_axis_leans_back() {
    close(caster([0.0, 0.0, 0.0], [-10.0, 0.0, 100.0]), (0.1_f64).atan().to_degrees(), 1e-12);
    close(caster([0.0, 0.0, 0.0], [0.0, -30.0, 100.0]), 0.0, 1e-12);
}

#[test]
fn a_spent_work_limit_stops_the_solve() {
    let (mut m, _, d, _) = wishbone(300.0);
    m.limit_work(100.0);
    m.set_drive(d, 340.0);
    assert_eq!(m.solve(), Err(Error::TooMuchWork));
}
