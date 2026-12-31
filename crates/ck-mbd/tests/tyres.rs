//! Tyres on a road against closed forms worked out here, not from ck-mbd: the Magic Formula curves and their
//! normalised-slip combination (peaks found by a golden-section search on the force itself), a wheel dropped onto the
//! road (free fall, then a half swing on the tyre's spring, then free flight again), a wheel on a carriage held at
//! speed with a slip angle or a driven slip ratio, and a wheel running over a sine road (base excitation).
//! Units: mm, N, s and tonnes.

use ck_mbd::{patch, Curve, Mass, Mechanism, Motion, Profile, Surface, Tyre};
use std::f64::consts::PI;

const G: f64 = 9806.65;

fn magic(b: f64, c: f64, e: f64, d: f64, x: f64) -> f64 {
    d * (c * (b * x - e * (b * x - (b * x).atan())).atan()).sin()
}

/// The slip of the largest force, by golden sections of [0, 2].
fn peak_of(b: f64, c: f64, e: f64) -> f64 {
    let (mut lo, mut hi) = (0.0, 2.0);
    let r = (5f64.sqrt() - 1.0) / 2.0;
    for _ in 0..200 {
        let (x1, x2) = (hi - r * (hi - lo), lo + r * (hi - lo));
        if magic(b, c, e, 1.0, x1) < magic(b, c, e, 1.0, x2) {
            lo = x1;
        } else {
            hi = x2;
        }
    }
    0.5 * (lo + hi)
}

const ALONG: (f64, f64, f64, f64) = (12.0, 1.65, 0.1, 1.1);
const ACROSS: (f64, f64, f64, f64) = (10.0, 1.3, -0.6, 0.95);

fn tyre(damping: f64) -> Tyre {
    let curve = |(b, c, e, mu): (f64, f64, f64, f64)| Curve { b, c, e, mu };
    Tyre {
        radius: 300.0,
        stiffness: 250.0,
        damping,
        along: curve(ALONG),
        across: curve(ACROSS),
        low_speed: 500.0,
        low_speed_damping: 1.0,
        relaxation: [300.0, 400.0],
        loads: [100.0, 8000.0],
        slip_angle: 15f64.to_radians(),
        slip_ratio: 0.3,
    }
}

/// The combined forces worked out here: each slip over its peak slip, the curve at the combined part, shared.
fn combined(load: f64, kappa: f64, tan_alpha: f64) -> (f64, f64) {
    let ((bx, cx, ex, mx), (by, cy, ey, my)) = (ALONG, ACROSS);
    let (px, py) = (peak_of(bx, cx, ex), peak_of(by, cy, ey));
    let (sx, sy) = (kappa / px, tan_alpha / py);
    let s = (sx * sx + sy * sy).sqrt();
    if s == 0.0 {
        return (0.0, 0.0);
    }
    (magic(bx, cx, ex, mx * load, s * px) * sx / s, magic(by, cy, ey, my * load, s * py) * sy / s)
}

#[test]
fn tyre_forces_follow_the_formula() {
    let t = tyre(0.0);
    let ((bx, cx, ex, mx), (by, cy, ey, my)) = (ALONG, ACROSS);
    for load in [500.0, 3000.0, 7000.0] {
        // pure slip: the curve itself, odd
        for i in -40..=40 {
            let x = i as f64 * 0.02;
            let (fx, fy) = t.slip_forces(load, x, 0.0);
            assert!((fx - magic(bx, cx, ex, mx * load, x)).abs() < 1e-9 * load && fy == 0.0, "{x}");
            let (fx, fy) = t.slip_forces(load, 0.0, x);
            assert!((fy - magic(by, cy, ey, my * load, x)).abs() < 1e-9 * load && fx == 0.0, "{x}");
        }
        // the slope at nothing is B C mu Fz; the peak is mu Fz at the peak slip
        let h = 1e-7;
        assert!(((t.slip_forces(load, 0.0, h).1 - t.slip_forces(load, 0.0, -h).1) / (2.0 * h) - by * cy * my * load).abs() < 1e-5 * load);
        assert!((t.slip_forces(load, peak_of(bx, cx, ex), 0.0).0 - mx * load).abs() < 1e-9 * load);
        assert!((t.along.peak() - peak_of(bx, cx, ex)).abs() < 1e-7);
        // both slips
        for (kappa, tan_alpha) in [(0.02, 0.03), (-0.1, 0.05), (0.3, -0.2), (-0.01, -0.4)] {
            let (fx, fy) = t.slip_forces(load, kappa, tan_alpha);
            let (gx, gy) = combined(load, kappa, tan_alpha);
            assert!((fx - gx).abs() < 1e-7 * load && (fy - gy).abs() < 1e-7 * load, "{kappa} {tan_alpha}: {fx} {fy} against {gx} {gy}");
            // never more than the peak grip of either way
            assert!(fx.hypot(fy) <= mx.max(my) * load * (1.0 + 1e-12));
        }
    }
}

/// Lowest point of the wheel above the road, flight and contact worked out piecewise: free fall from `h`, a swing
/// on the spring under gravity, free flight back up.
#[test]
fn a_dropped_wheel_leaves_the_road_and_comes_back() {
    let (m, k, r, h) = (0.02, 250.0, 300.0, 10.0);
    let mut mech = Mechanism::new();
    let w = mech.body([0.0, 0.0, r + h]);
    mech.slider(Some(w), None, [0.0, 0.0, r + h], [0.0, 0.0, 1.0]);
    let mass = Mass { mass: m, centre: [0.0, 0.0, r + h], inertia: [500.0, 900.0, 500.0, 0.0, 0.0, 0.0] };
    let mut mo = Motion::new(mech, &[mass], [0.0, 0.0, -G]);
    mo.tyre(w, [0.0, 0.0, r + h], [0.0, 1.0, 0.0], tyre(0.0)).unwrap();
    mo.start(false, 1e-11, 1e-3, 0.2).unwrap();
    let omega = (k / m).sqrt();
    let (fall, v0, sag) = ((2.0 * h / G).sqrt(), (2.0 * G * h).sqrt(), G / omega / omega);
    let in_contact = |t: f64| -sag + (-v0 / omega) * (omega * t).sin() + sag * (omega * t).cos();
    // the end of contact: the first time after the bottom that the height is back to nothing
    let (mut lo, mut hi) = (PI / omega * 0.6, PI / omega * 1.4);
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if in_contact(mid) < 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let contact = 0.5 * (lo + hi);
    let height = |t: f64| {
        if t < fall {
            h - 0.5 * G * t * t
        } else if t < fall + contact {
            in_contact(t - fall)
        } else {
            let s = t - fall - contact;
            v0 * s - 0.5 * G * s * s
        }
    };
    let mut worst = 0.0_f64;
    let (mut off, mut on) = (0, 0);
    for i in 1..=150 {
        let t = i as f64 * 1e-3;
        mo.advance(t).unwrap();
        let snap = mo.snapshot().unwrap();
        let p = snap.tyres[0];
        let z = mo.centres()[0][2] - r;
        worst = worst.max((z - height(t)).abs());
        if z > 0.0 {
            assert!(!p.in_contact && p.load == 0.0, "{t}");
            off += 1;
        } else {
            assert!(p.in_contact && (p.load - k * -z).abs() < 1e-6 * k * sag.max(-z), "{t}");
            on += 1;
        }
    }
    println!("dropped wheel: worst {worst:.1e} mm off the closed form ({on} frames on the road, {off} off)");
    assert!(worst < 1e-6, "{worst}");
    assert!(on > 5 && off > 50);
    let e = mo.energy();
    assert!(mo.stats().energy_error < 1e-8 * m * G * h, "{:?} {e:?}", mo.stats());
}

/// A carriage held at speed along x carries a carrier free to move up and down on it; the wheel turns on the carrier
/// about an axis turned `alpha` from y (heading left of the motion), driven at `spin` (rad/s) or free. Returns the
/// motion and the wheel's load as it settles: the weight of carrier and wheel.
fn rig(speed: f64, alpha: f64, spin: Option<f64>, surface: Option<Surface>) -> (Motion, f64) {
    let (r, k) = (300.0, 250.0);
    let (mc, mw) = (0.01, 0.02);
    let load = (mc + mw) * G;
    let z = r - load / k;
    let mut mech = Mechanism::new();
    let cart = mech.body([0.0, 0.0, z]);
    mech.slider(Some(cart), None, [0.0, 0.0, z], [1.0, 0.0, 0.0]);
    let carrier = mech.body([0.0, 0.0, z]);
    mech.slider(Some(carrier), Some(cart), [0.0, 0.0, z], [0.0, 0.0, 1.0]);
    let wheel = mech.body([0.0, 0.0, z]);
    let axis = [-alpha.sin(), alpha.cos(), 0.0];
    let hinge = mech.hinge(Some(wheel), Some(carrier), [0.0, 0.0, z], axis);
    let drive = spin.map(|_| mech.turn(hinge).unwrap());
    let masses = [
        Mass { mass: 0.1, centre: [0.0, 0.0, z], inertia: [1e3, 1e3, 1e3, 0.0, 0.0, 0.0] },
        Mass { mass: mc, centre: [0.0, 0.0, z], inertia: [100.0, 100.0, 100.0, 0.0, 0.0, 0.0] },
        Mass { mass: mw, centre: [0.0, 0.0, z], inertia: [600.0, 1100.0, 600.0, 0.0, 0.0, 0.0] },
    ];
    let mut mo = Motion::new(mech, &masses, [0.0, 0.0, -G]);
    mo.tyre(wheel, [0.0, 0.0, z], axis, tyre(0.5)).unwrap();
    if let Some(s) = surface {
        mo.surface(s);
    }
    let constant = |v: f64| Profile::new(vec![0.0, 1.0], vec![v, v]).unwrap();
    mo.hold_speed(cart, [1.0, 0.0, 0.0], constant(speed)).unwrap();
    if let (Some(d), Some(s)) = (drive, spin) {
        mo.follow(d, Profile::new(vec![0.0, 1.0], vec![0.0, s]).unwrap().with_end_rates(s, s), 1.0);
    }
    for b in 0..3 {
        mo.set_velocity(b, [speed, 0.0, 0.0], [0.0; 3]);
    }
    let roll = speed * alpha.cos() / (z - 0.0);
    mo.set_velocity(2, [speed, 0.0, 0.0], [axis[0] * roll, axis[1] * roll, 0.0]);
    (mo, load)
}

#[test]
fn a_wheel_at_a_slip_angle_pushes_as_the_formula_says() {
    for deg in [1.0, 4.0, 12.0_f64] {
        let alpha = deg.to_radians();
        let (mut mo, load) = rig(15000.0, alpha, None, None);
        mo.start(false, 1e-9, 1e-3, 2.0).unwrap();
        mo.advance(2.0).unwrap();
        let s = mo.snapshot().unwrap();
        let p = s.tyres[0];
        let (_, want) = combined(load, 0.0, alpha.tan());
        println!("slip angle {deg}: load {:.1e} off, side force {:.1e} of it off, slip ratio {:.1e}", (p.load - load).abs() / load, (p.fy - want).abs() / want, p.slip_ratio);
        assert!((p.load - load).abs() < 1e-6 * load, "{} {load}", p.load);
        assert!((p.fy - want).abs() < 1e-5 * want, "{deg}: {} against {want}", p.fy);
        assert!(p.fx.abs() < 1e-5 * want && p.slip_ratio.abs() < 1e-7);
        assert!((p.slip_angle - alpha).abs() < 1e-9);
        // the speed is held against the side force's drag
        assert!((s.speeds[0] - want * alpha.sin()).abs() < 1e-5 * want, "{} {}", s.speeds[0], want * alpha.sin());
        assert!(mo.stats().energy_error < 1e-6 * 0.5 * 0.13 * 15000.0 * 15000.0, "{:?}", mo.stats());
        assert_eq!(p.outside.slip_angle, deg > 15.0);
    }
}

#[test]
fn a_driven_or_braked_wheel_pulls_as_the_formula_says() {
    let speed = 15000.0;
    for (kappa, deg) in [(0.05, 0.0), (-0.2, 0.0), (0.08, 3.0)] {
        let alpha = f64::to_radians(deg);
        let load = 0.03 * G;
        // rolling radius: the centre's height over the road, the tyre pressed in by the load
        let rolling = 300.0 - load / 250.0;
        let spin = (1.0 + kappa) * speed * alpha.cos() / rolling;
        let (mut mo, _) = rig(speed, alpha, Some(spin), None);
        mo.start(false, 1e-9, 1e-3, 1.0).unwrap();
        mo.advance(1.0).unwrap();
        let p = mo.snapshot().unwrap().tyres[0];
        let (gx, gy) = combined(load, kappa, alpha.tan());
        println!("slip ratio {kappa}, angle {deg}: load {:.1e} off, forces {:.1e} {:.1e} of them off", (p.load - load).abs() / load, (p.fx - gx).abs() / gx.abs(), if gy == 0.0 { p.fy.abs() } else { (p.fy - gy).abs() / gy.abs() });
        assert!((p.slip_ratio - kappa).abs() < 1e-7, "{} {kappa}", p.slip_ratio);
        assert!((p.fx - gx).abs() < 1e-5 * gx.abs(), "{} {gx}", p.fx);
        assert!((p.fy - gy).abs() < 1e-5 * gx.abs(), "{} {gy}", p.fy);
        assert_eq!(p.outside.slip_ratio, kappa.abs() > 0.3);
    }
}

/// The wheel and its carrier on the tyre's spring and damper, run over a sine road: the base-excitation response.
#[test]
fn a_wheel_follows_a_sine_road_as_a_base_excited_spring() {
    let (speed, wave, a) = (20000.0, 2000.0, 0.5);
    let stations: Vec<f64> = (0..=10000).map(|i| -1000.0 + 5.0 * i as f64).collect();
    let heights: Vec<f64> = stations.iter().map(|&x| if x < 0.0 { 0.0 } else { a * (2.0 * PI * x / wave).sin() }).collect();
    let surface = Surface::Profile(Profile::new(stations, heights).unwrap());
    let (mut mo, _) = rig(speed, 0.0, None, Some(surface));
    let duration = 1.5;
    mo.start(false, 1e-10, 2e-4, duration).unwrap();
    let (m, k, c) = (0.03, 250.0, 0.5);
    let w = 2.0 * PI * speed / wave;
    let amplitude = a * ((k * k + (c * w).powi(2)) / ((k - m * w * w).powi(2) + (c * w).powi(2))).sqrt();
    // the last ten periods, a hundred samples each: the share of the motion at the road's frequency
    let period = wave / speed;
    let from = duration - 10.0 * period;
    mo.advance(from).unwrap();
    let z0 = mo.centres()[2][2];
    let (mut sin, mut cos) = (0.0, 0.0);
    for i in 1..=1000 {
        let t = from + i as f64 * period / 100.0;
        mo.advance(t).unwrap();
        let dz = mo.centres()[2][2] - z0;
        sin += dz * (w * t).sin() / 500.0;
        cos += dz * (w * t).cos() / 500.0;
    }
    let got = sin.hypot(cos);
    println!("sine road: amplitude {got:.6} mm against {amplitude:.6} ({:.1e} off)", (got - amplitude).abs() / amplitude);
    assert!((got - amplitude).abs() < 2e-3 * amplitude, "{got} {amplitude}");
    assert!(mo.stats().energy_error < 1e-6 * 0.5 * 0.13 * speed * speed, "{:?}", mo.stats());
}

/// The point of the road nearest `c` (a level-axis wheel's plane is the x-z plane), by dense samples and golden
/// sections: the distance and the point.
fn nearest(road: &Profile, c: [f64; 3], r: f64) -> (f64, f64) {
    let d = |x: f64| (x - c[0]).hypot(road.at(x, x).0 - c[2]);
    let n = 20000;
    let k = (0..=n).map(|i| c[0] - r + 2.0 * r * i as f64 / n as f64).min_by(|a, b| d(*a).total_cmp(&d(*b))).unwrap();
    let (mut lo, mut hi) = (k - 2.0 * r / n as f64, k + 2.0 * r / n as f64);
    for _ in 0..100 {
        let (a, b) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
        if d(a) < d(b) {
            hi = b;
        } else {
            lo = a;
        }
    }
    let x = 0.5 * (lo + hi);
    (d(x), x)
}

/// A wheel running into a kerb, over a bump and over a narrow spike among dense stations: the contact is where the rim
/// meets the road (the nearest point of the road to the centre in the wheel's plane), not on the road's tangent plane
/// under the centre.
#[test]
fn a_wheel_meets_a_kerb_and_a_bump_where_its_rim_touches_them() {
    let r = 300.0;
    let kerb = (vec![-1e4, 600.0, 650.0, 1e5], vec![0.0, 0.0, 100.0, 100.0]);
    let bump_x: Vec<f64> = (0..=40).map(|i| 600.0 + 10.0 * i as f64).collect();
    let bump_z: Vec<f64> = bump_x.iter().map(|x| 25.0 * (1.0 - (2.0 * PI * (x - 600.0) / 400.0).cos())).collect();
    let bump = ([vec![-1e4], bump_x, vec![1e5]].concat(), [vec![0.0], bump_z, vec![0.0]].concat());
    // a spike 4 mm wide and 30 high among stations every half millimetre (thousands of them within the wheel's reach)
    let spike_x: Vec<f64> = (0..=8000).map(|i| -1000.0 + 0.5 * i as f64).collect();
    let spike_z: Vec<f64> = spike_x.iter().map(|&x| if (600.0..=604.0).contains(&x) { 30.0 } else { 0.0 }).collect();
    let spike = ([vec![-1e4], spike_x, vec![1e5]].concat(), [vec![0.0], spike_z, vec![0.0]].concat());
    for (name, (x, z)) in [("kerb", kerb), ("bump", bump), ("spike", spike)] {
        let road = Profile::new(x.clone(), z.clone()).unwrap();
        let (mut mo, _) = rig(3000.0, 0.0, None, Some(Surface::Profile(Profile::new(x, z).unwrap())));
        mo.start(false, 1e-9, 1e-3, 0.5).unwrap();
        let (mut worst, mut ahead, mut most) = (0.0_f64, 0.0_f64, 0.0_f64);
        for i in 1..=250 {
            if mo.advance(i as f64 * 2e-3).is_err() {
                break;
            }
            let p = mo.snapshot().unwrap().tyres[0];
            let c = mo.centres()[2];
            let (d, at) = nearest(&road, c, r);
            let want = r - d;
            if p.in_contact || want > 0.0 {
                worst = worst.max((p.depth - want).abs());
                worst = worst.max((p.at[0] - at).abs() * 1e-3);
                ahead = ahead.max(p.at[0] - c[0]);
                most = most.max(p.load);
                // the road pushes along its normal where the rim touches it (at the contact found: on the spike's
                // flank the slope changes by much over a nanometre)
                let slope = road.at(p.at[0], p.at[0]).1;
                let n = [-slope / slope.hypot(1.0), 0.0, 1.0 / slope.hypot(1.0)];
                assert!((p.normal[0] - n[0]).abs() < 1e-6 && (p.normal[2] - n[2]).abs() < 1e-6, "{name} {:?} {n:?} depth {} want {want} at {:?} brute {at} centre {c:?}", p.normal, p.depth, p.at);
            }
        }
        println!("{name}: depth worst {worst:.1e} mm off the nearest point of the road; contact up to {ahead:.1} mm ahead of the centre; most load {most:.0} N");
        assert!(worst < 1e-6, "{name}: {worst}");
        assert!(ahead > 50.0, "{name}: the rim met it ahead of the centre");
    }
}

/// Turned to a slip angle at speed from no deflection, the side force builds over the relaxation length:
/// `tan(alpha') = tan(alpha) (1 - exp(-V t / sigma))` exactly (the deflection's equation is linear), the force the
/// curve's at that slip; the wheel's own slip angle is the angle all along.
#[test]
fn the_side_force_builds_over_the_relaxation_length() {
    let (speed, alpha) = (10000.0, 2f64.to_radians());
    let (mut mo, load) = rig(speed, alpha, None, None);
    mo.start(false, 1e-10, 1e-3, 0.2).unwrap();
    let sigma = tyre(0.0).relaxation[1];
    let mut worst = 0.0_f64;
    for i in 1..=40 {
        let t = i as f64 * 0.002;
        mo.advance(t).unwrap();
        let p = mo.snapshot().unwrap().tyres[0];
        // the wheel's forward speed, along its heading
        let vx = speed * alpha.cos();
        let want = alpha.tan() * (1.0 - (-vx * t / sigma).exp());
        let (_, fy) = combined(load, 0.0, want);
        assert!((p.slip_angle - alpha).abs() < 1e-9, "{} {alpha}", p.slip_angle);
        worst = worst.max((p.transient[1].tan() - want).abs() / alpha.tan()).max((p.fy - fy).abs() / fy.abs().max(1e-9 * load));
    }
    println!("relaxation: worst {worst:.1e} of the slip or force off");
    assert!(worst < 1e-6, "{worst}");
}

/// On a measured road of 200000 stations over 6 m (a texture of 0.3 mm every 2 mm), finding the contact looks at a
/// few hundred stretches of road and stations, not the thousands within the wheel's reach, and still finds the road's
/// point nearest the centre.
#[test]
fn a_dense_road_is_searched_by_its_highest_stretches() {
    let r = 300.0;
    let x: Vec<f64> = (0..200000).map(|i| -3000.0 + 6000.0 * i as f64 / 199999.0).collect();
    let z: Vec<f64> = x.iter().map(|x| 0.3 * (PI * x).sin()).collect();
    let road = Profile::new(x.clone(), z.clone()).unwrap();
    let surface = Surface::Profile(Profile::new(x, z).unwrap());
    let mut most = 0;
    for k in 0..20 {
        let c = [-500.0 + 51.3 * k as f64, 0.0, 295.0];
        let p = patch(&tyre(0.5), &surface, c, [0.0, 1.0, 0.0], [0.0; 3], [0.0; 3], [0.0; 2]);
        let (d, _) = nearest(&road, c, r);
        assert!((p.depth - (r - d)).abs() < 1e-6, "{} {}", p.depth, r - d);
        most = most.max(p.searched);
    }
    println!("dense road: at most {most} points and tenths of stretches looked at");
    assert!(most < 2000, "{most}");
}
