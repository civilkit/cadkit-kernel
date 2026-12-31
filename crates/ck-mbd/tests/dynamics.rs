//! Motion over time against closed forms worked out here, not from ck-mbd: pendulum periods (elliptic integral),
//! damped oscillators, forced quarter cars, a torque-free body (Jacobi elliptic functions), gear-coupled inertias.
//! Units: mm, N, s and tonnes (so that a force in N is tonnes times mm/s^2).

use ck_mbd::{Mass, Mechanism, Motion, Pose, Profile, Source, V3};
use std::f64::consts::PI;

const G: f64 = 9806.65;

fn norm(a: V3) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}
fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

/// Complete elliptic integral of the first kind K(k) by the arithmetic-geometric mean.
fn ellip_k(k: f64) -> f64 {
    let (mut a, mut b) = (1.0, (1.0 - k * k).sqrt());
    // it converges quadratically: a few rounds reach the last digit
    for _ in 0..12 {
        (a, b) = (0.5 * (a + b), (a * b).sqrt());
    }
    PI / (2.0 * a)
}

/// Jacobi sn, cn, dn of `u` with parameter `m` = k^2 (descending Landen / AGM, Abramowitz and Stegun 16.4).
fn sncndn(u: f64, m: f64) -> (f64, f64, f64) {
    let (mut a, mut b, mut c) = (vec![1.0], (1.0 - m).sqrt(), vec![m.sqrt()]);
    while c.last().unwrap().abs() > 1e-16 && a.len() < 40 {
        let an = *a.last().unwrap();
        c.push(0.5 * (an - b));
        a.push(0.5 * (an + b));
        b = (an * b).sqrt();
    }
    let n = a.len() - 1;
    let mut phi = 2f64.powi(n as i32) * a[n] * u;
    let mut before = phi;
    for i in (1..=n).rev() {
        before = phi;
        phi = 0.5 * (phi + (c[i] / a[i] * phi.sin()).asin());
    }
    (phi.sin(), phi.cos(), phi.cos() / (before - phi).cos())
}

/// A pendulum: a point mass at the end of a massless rod of length `l` hinged about y at the origin, let go from
/// `start` (radians from hanging) at rest.
fn pendulum(l: f64, start: f64, tolerance: f64, longest: f64, duration: f64) -> (Motion, usize) {
    let mut m = Mechanism::new();
    let b = m.body([0.0; 3]);
    let h = m.hinge(Some(b), None, [0.0; 3], [0.0, 1.0, 0.0]);
    let mass = Mass { mass: 1e-3, centre: [l * start.sin(), 0.0, -l * start.cos()], inertia: [0.0; 6] };
    let mut mo = Motion::new(m, &[mass], [0.0, 0.0, -G]);
    mo.start(false, tolerance, longest, duration).expect("start");
    (mo, h)
}

fn swing(mo: &Motion) -> f64 {
    let c = mo.centres()[0];
    c[0].atan2(-c[2])
}

/// Times at which `f` goes from above zero to below, by straight lines between samples.
fn downward(samples: &[(f64, f64)]) -> Vec<f64> {
    samples.windows(2).filter(|w| w[0].1 > 0.0 && w[1].1 <= 0.0).map(|w| w[0].0 + (w[1].0 - w[0].0) * w[0].1 / (w[0].1 - w[1].1)).collect()
}

#[test]
fn pendulum_period_small_and_large_swings() {
    let l = 1000.0;
    for degrees in [5.0_f64, 90.0, 150.0, 175.0] {
        let start = degrees.to_radians();
        let period = 4.0 * (l / G).sqrt() * ellip_k((start / 2.0).sin());
        let dt = 1e-3;
        let (mut mo, _) = pendulum(l, start, 1e-9, 0.01, 2.2 * period);
        let mut samples = Vec::new();
        let mut t = 0.0;
        while t < 2.2 * period {
            t += dt;
            mo.advance(t).expect("advance");
            samples.push((t, swing(&mo)));
        }
        let down = downward(&samples);
        assert!(down.len() >= 2, "{degrees}: {down:?}");
        let measured = down[1] - down[0];
        println!("pendulum {degrees} deg: period off by {:.1e} of it, energy by {:.1e} of m g l", (measured - period).abs() / period, mo.stats().energy_error / (1e-3 * G * l));
        // straight lines through the crossing, where the angle is nearly straight in time
        assert!((measured - period).abs() < 2e-7 * period, "{degrees} deg: period {measured} against {period}");
        let s = mo.stats();
        assert!(s.energy_error < 1e-7 * 1e-3 * G * l, "{degrees}: energy {s:?}");
    }
}

#[test]
fn pendulum_rod_force() {
    let (l, start, m) = (800.0, 90f64.to_radians(), 1e-3);
    let (mut mo, h) = pendulum(l, start, 1e-10, 0.01, 1.0);
    let mut worst = 0.0_f64;
    for k in 1..20 {
        mo.advance(k as f64 * 0.04).unwrap();
        let theta = swing(&mo);
        let snap = mo.snapshot().unwrap();
        let tension = m * G * (3.0 * theta.cos() - 2.0 * start.cos());
        let c = snap.centres[0];
        let inward = [-c[0] / l, 0.0, -c[2] / l];
        let r = snap.forces.reaction(h);
        worst = (0..3).fold(worst, |w, i| w.max((r[i] - tension * inward[i]).abs() / (m * G)));
        for i in 0..3 {
            assert!((r[i] - tension * inward[i]).abs() < 1e-7 * m * G * 3.0, "at {theta}: {r:?} against {tension} along {inward:?}");
        }
        // with gravity and inertia, the forces on the bob add to nothing
        let mut f = [0.0; 3];
        let mut moment = [0.0; 3];
        let all: Vec<(V3, V3, V3)> = snap.forces.wrenches().iter().map(|w| (w.at, w.force, w.moment)).chain(snap.pushes.iter().map(|p| (p.at, p.force, p.moment))).collect();
        for (at, force, mm) in all {
            f = [0, 1, 2].map(|i| f[i] + force[i]);
            let t = cross(at, force);
            moment = [0, 1, 2].map(|i| moment[i] + mm[i] + t[i]);
        }
        assert!(norm(f) < 1e-9 * m * G * 5.0, "{f:?}");
        assert!(norm(moment) < 1e-9 * m * G * 5.0 * l, "{moment:?}");
        assert!(snap.pushes.iter().any(|p| p.from == Source::Inertia));
    }
    println!("pendulum rod force: worst {worst:.1e} of m g");
}

/// A mass on a vertical slider, a spring and a damper to the ground, set going at `v0` from where the spring is free.
fn oscillator(k: f64, c: f64, m: f64, v0: f64) -> Motion {
    let mut mech = Mechanism::new();
    let b = mech.body([0.0; 3]);
    mech.slider(Some(b), None, [0.0; 3], [0.0, 0.0, 1.0]);
    mech.strut(Some(b), [0.0; 3], None, [0.0, 0.0, -300.0], k, 0.0, None, None);
    let mut mo = Motion::new(mech, &[Mass { mass: m, centre: [0.0; 3], inertia: [0.0; 6] }], [0.0; 3]);
    mo.damper(Some(b), [0.0; 3], None, [0.0, 0.0, -300.0], c);
    mo.set_velocity(b, [0.0, 0.0, v0], [0.0; 3]);
    mo.start(false, 1e-9, 0.005, 2.0).unwrap();
    mo
}

#[test]
fn damped_oscillator_under_critical_and_over() {
    let (k, m, v0): (f64, f64, f64) = (10.0, 0.01, 100.0);
    let w0 = (k / m).sqrt();
    let critical = 2.0 * (k * m).sqrt();
    for zeta in [0.1, 1.0, 3.0] {
        let mut mo = oscillator(k, zeta * critical, m, v0);
        let exact = |t: f64| -> f64 {
            if zeta < 1.0 {
                let wd = w0 * (1.0 - zeta * zeta).sqrt();
                v0 / wd * (-zeta * w0 * t).exp() * (wd * t).sin()
            } else if zeta == 1.0 {
                v0 * t * (-w0 * t).exp()
            } else {
                let r = (zeta * zeta - 1.0).sqrt();
                let (s1, s2) = (-w0 * (zeta - r), -w0 * (zeta + r));
                v0 / (s1 - s2) * ((s1 * t).exp() - (s2 * t).exp())
            }
        };
        let scale = v0 / w0;
        let mut worst = 0.0_f64;
        for i in 1..=100 {
            let t = i as f64 * 0.01;
            mo.advance(t).unwrap();
            let z = mo.centres()[0][2];
            worst = worst.max((z - exact(t)).abs() / scale);
            assert!((z - exact(t)).abs() < 1e-7 * scale, "zeta {zeta} t {t}: {z} against {}", exact(t));
        }
        // what the damper took is what is missing from the spring and the mass
        let e = mo.energy();
        let start = 0.5 * m * v0 * v0;
        assert!((e.kinetic + e.potential + e.dissipated - start).abs() < 1e-7 * start, "{e:?}");
        assert!(e.dissipated > 0.0);
        println!("oscillator damping ratio {zeta}: worst {worst:.1e} of v0/w0, energy account {:.1e}", (e.kinetic + e.potential + e.dissipated - start).abs() / start);
    }
}

/// A sine road under a quarter car, sampled finely; `bodies` are the masses on vertical sliders from the top, joined
/// by `springs` (rate, damping) and the last one to the road.
fn quarter_car(masses: &[f64], links: &[(f64, f64)], amplitude: f64, hz: f64, duration: f64) -> (Motion, Vec<usize>) {
    let mut mech = Mechanism::new();
    let heights: Vec<f64> = (0..=masses.len()).map(|i| -300.0 * i as f64).collect();
    let bodies: Vec<usize> = heights.iter().map(|&z| mech.body([0.0, 0.0, z])).collect();
    for &b in &bodies {
        mech.slider(Some(b), None, mech.bodies[b].pos, [0.0, 0.0, 1.0]);
    }
    let road = *bodies.last().unwrap();
    let drive = mech.drive(road, mech.bodies[road].pos, [0.0, 0.0, 1.0]);
    for (i, &(k, _)) in links.iter().enumerate() {
        mech.strut(Some(bodies[i]), [0.0, 0.0, heights[i]], Some(bodies[i + 1]), [0.0, 0.0, heights[i + 1]], k, 0.0, None, None);
    }
    let mass: Vec<Mass> = masses.iter().zip(&heights).map(|(&m, &z)| Mass { mass: m, centre: [0.0, 0.0, z], inertia: [0.0; 6] }).collect();
    let mut mo = Motion::new(mech, &mass, [0.0; 3]);
    for (i, &(_, c)) in links.iter().enumerate() {
        if c > 0.0 {
            mo.damper(Some(bodies[i]), [0.0, 0.0, heights[i]], Some(bodies[i + 1]), [0.0, 0.0, heights[i + 1]], c);
        }
    }
    let dt = 1.0 / (hz * 100.0);
    let n = (duration / dt).ceil() as usize + 1;
    let times: Vec<f64> = (0..n).map(|i| i as f64 * dt).collect();
    let values: Vec<f64> = times.iter().map(|t| heights[masses.len()] + amplitude * (2.0 * PI * hz * t).sin()).collect();
    assert!(mo.follow(drive, Profile::new(times, values).unwrap(), 1.0));
    mo.start(false, 1e-8, 0.01, duration).unwrap();
    (mo, bodies)
}

/// The sine and cosine parts of samples (least squares with a constant), as amplitude and phase.
fn fit(samples: &[(f64, f64)], w: f64) -> (f64, f64) {
    let rows: Vec<[f64; 4]> = samples.iter().map(|&(t, x)| [(w * t).sin(), (w * t).cos(), 1.0, x]).collect();
    let mut a = [[0.0; 4]; 3];
    for r in &rows {
        for (i, row) in a.iter_mut().enumerate() {
            row.iter_mut().zip(r).for_each(|(v, rj)| *v += r[i] * rj);
        }
    }
    for i in 0..3 {
        for k in i + 1..3 {
            let (f, pivot) = (a[k][i] / a[i][i], a[i]);
            a[k].iter_mut().zip(pivot).for_each(|(v, p)| *v -= f * p);
        }
    }
    let mut x = [0.0; 3];
    for i in (0..3).rev() {
        x[i] = (a[i][3] - (i + 1..3).map(|j| a[i][j] * x[j]).sum::<f64>()) / a[i][i];
    }
    (x[0].hypot(x[1]), x[1].atan2(x[0]))
}

/// Complex numbers as pairs.
fn cmul(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    (a.0 * b.0 - a.1 * b.1, a.0 * b.1 + a.1 * b.0)
}
fn cdiv(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    let d = b.0 * b.0 + b.1 * b.1;
    ((a.0 * b.0 + a.1 * b.1) / d, (a.1 * b.0 - a.0 * b.1) / d)
}
fn csub(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    (a.0 - b.0, a.1 - b.1)
}

fn steady(mo: &mut Motion, bodies: &[usize], hz: f64, from: f64, to: f64) -> Vec<(f64, f64)> {
    let dt = 1.0 / (hz * 100.0);
    let mut samples = vec![Vec::new(); bodies.len()];
    let mut t = mo.time();
    while t < to - 1e-12 {
        t += dt;
        mo.advance(t).unwrap();
        if t > from {
            let c = mo.centres();
            for (s, &b) in samples.iter_mut().zip(bodies) {
                s.push((t, c[b][2] - (-300.0 * b as f64)));
            }
        }
    }
    samples.iter().map(|s| fit(s, 2.0 * PI * hz)).collect()
}

#[test]
fn quarter_car_forced_amplitude_and_phase() {
    let (m, k, c, a) = (0.25, 20.0, 1.5, 10.0);
    for hz in [0.8, 1.42, 4.0] {
        let w = 2.0 * PI * hz;
        let (mut mo, bodies) = quarter_car(&[m], &[(k, c)], a, hz, 9.0);
        let got = steady(&mut mo, &bodies[..1], hz, 6.0, 9.0)[0];
        // x / road = (k + i c w) / (k - m w^2 + i c w)
        let h = cdiv((k, c * w), (k - m * w * w, c * w));
        let (amp, phase) = (a * h.0.hypot(h.1), h.1.atan2(h.0));
        println!("quarter car {hz} Hz: amplitude off by {:.1e} of it, phase by {:.1e} rad", (got.0 - amp).abs() / amp, (got.1 - phase).abs());
        assert!((got.0 - amp).abs() < 2e-5 * amp, "{hz} Hz: amplitude {} against {amp}", got.0);
        assert!((got.1 - phase).abs() < 2e-5, "{hz} Hz: phase {} against {phase}", got.1);
    }
}

#[test]
fn two_mass_quarter_car() {
    let (ms, mu, ks, cs, kt, a) = (0.25, 0.035, 20.0, 1.5, 200.0, 5.0);
    for hz in [1.2, 11.0] {
        let w = 2.0 * PI * hz;
        let (mut mo, bodies) = quarter_car(&[ms, mu], &[(ks, cs), (kt, 0.0)], a, hz, 9.0);
        let got = steady(&mut mo, &bodies[..2], hz, 6.0, 9.0);
        // [ks + i cs w - ms w^2, -(ks + i cs w); -(ks + i cs w), ks + kt + i cs w - mu w^2] x = [0, kt a]
        let s = (ks, cs * w);
        let a11 = (ks - ms * w * w, cs * w);
        let a22 = (ks + kt - mu * w * w, cs * w);
        let det = csub(cmul(a11, a22), cmul(s, s));
        let xu = cdiv(cmul(a11, (kt * a, 0.0)), det);
        let xs = cdiv(cmul(s, (kt * a, 0.0)), det);
        for (g, x) in got.iter().zip([xs, xu]) {
            let (amp, phase) = (x.0.hypot(x.1), x.1.atan2(x.0));
            assert!((g.0 - amp).abs() < 5e-5 * amp.max(0.01 * a), "{hz} Hz: amplitude {} against {amp}", g.0);
            let dphase = (g.1 - phase + PI).rem_euclid(2.0 * PI) - PI;
            println!("two-mass quarter car {hz} Hz: amplitude {amp:.4} mm off by {:.1e} of it, phase by {:.1e} rad", (g.0 - amp).abs() / amp, dphase.abs());
            assert!(dphase.abs() < 5e-5 * (a / amp).max(1.0), "{hz} Hz: phase {} against {phase}", g.1);
        }
    }
}

#[test]
fn double_pendulum_keeps_its_energy_and_its_joints() {
    let mut m = Mechanism::new();
    let (a, b) = (m.body([0.0; 3]), m.body([600.0, 0.0, 0.0]));
    m.hinge(Some(a), None, [0.0; 3], [0.0, 1.0, 0.0]);
    m.hinge(Some(b), Some(a), [600.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
    // rods with their mass spread along them
    let rod = |m: f64, l: f64| [m * l * l / 12.0, m * l * l / 12.0, 1e-6, 0.0, 0.0, 0.0];
    let masses = [Mass { mass: 2e-3, centre: [300.0, 0.0, 0.0], inertia: rod(2e-3, 600.0) }, Mass { mass: 1e-3, centre: [800.0, 0.0, 0.0], inertia: rod(1e-3, 400.0) }];
    let mut mo = Motion::new(m, &masses, [0.0, 0.0, -G]);
    let duration = 20.0;
    mo.start(false, 1e-9, 0.01, duration).unwrap();
    let scale = 3e-3 * G * 1000.0;
    for i in 1..=200 {
        mo.advance(i as f64 * 0.1).unwrap();
        let snap = mo.snapshot().unwrap();
        assert!(snap.residual < 1e-9 * 1000.0, "joints missed by {}", snap.residual);
        assert!((snap.energy.total() - mo.energy().total()).abs() < 1e-12 * scale);
    }
    let s = mo.stats();
    println!("double pendulum 20 s: energy {:.1e} of m g l, drift before correction {:.1e} mm, {} steps", s.energy_error / scale, s.drift, s.steps);
    assert!(s.energy_error < 1e-6 * scale, "{s:?}");
    // the joints were never left by more than the tolerance allows a step to wander
    assert!(s.drift < 1e-4, "{s:?}");
}

#[test]
fn torque_free_body_with_unequal_inertias() {
    let (i1, i2, i3) = (1.0, 2.0, 3.0);
    let (w1, w3) = (0.6, 1.5);
    let mut mech = Mechanism::new();
    mech.body([10.0, 20.0, 30.0]);
    let mut mo = Motion::new(mech, &[Mass { mass: 0.01, centre: [10.0, 20.0, 30.0], inertia: [i1, i2, i3, 0.0, 0.0, 0.0] }], [0.0; 3]);
    mo.set_velocity(0, [5.0, 0.0, 0.0], [w1, 0.0, w3]);
    mo.start(false, 1e-10, 0.05, 30.0).unwrap();
    let e2 = i1 * w1 * w1 + i3 * w3 * w3;
    let l2 = i1 * i1 * w1 * w1 + i3 * i3 * w3 * w3;
    assert!(l2 > e2 * i2);
    let lam = ((i3 - i2) * (l2 - e2 * i1) / (i1 * i2 * i3)).sqrt();
    let k2 = (i2 - i1) * (e2 * i3 - l2) / ((i3 - i2) * (l2 - e2 * i1));
    let w2m = ((e2 * i3 - l2) / (i2 * (i3 - i2))).sqrt();
    let momentum = [i1 * w1, 0.0, i3 * w3];
    let mut worst = 0.0_f64;
    for k in 1..=60 {
        let t = k as f64 * 0.5;
        mo.advance(t).unwrap();
        let (sn, cn, dn) = sncndn(lam * t, k2);
        let want = [w1 * cn, w2m * sn, w3 * dn];
        let rot = mo.mech.bodies[0].rot;
        let back = Pose { pos: [0.0; 3], rot: [rot[0], -rot[1], -rot[2], -rot[3]] };
        let w = back.rotate(mo.velocities()[0][1]);
        for i in 0..3 {
            worst = worst.max((w[i] - want[i]).abs());
            assert!((w[i] - want[i]).abs() < 1e-6, "t {t}: {w:?} against {want:?}");
        }
        // angular momentum stays put in the world, and the centre goes straight on
        let body = [i1 * w[0], i2 * w[1], i3 * w[2]];
        let world = mo.mech.bodies[0].rotate(body);
        for i in 0..3 {
            assert!((world[i] - momentum[i]).abs() < 1e-6, "t {t}: {world:?}");
        }
        let c = mo.centres()[0];
        if k == 60 {
            println!("torque-free body over 30 s: body rates off by at most {worst:.1e} rad/s of {w3}");
        }
        assert!((c[0] - (10.0 + 5.0 * t)).abs() < 1e-8 && (c[1] - 20.0).abs() < 1e-9 && (c[2] - 30.0).abs() < 1e-9, "{c:?}");
    }
}

#[test]
fn step_size_convergence() {
    let (l, start) = (1000.0, 120f64.to_radians());
    let period = 4.0 * (l / G).sqrt() * ellip_k((start / 2.0).sin());
    let reference = {
        let (mut mo, _) = pendulum(l, start, 1e-12, 0.005, period);
        mo.advance(0.75 * period).unwrap();
        swing(&mo)
    };
    // three quarters of a period on, it hangs straight down, swinging fastest
    assert!(reference.abs() < 1e-7, "{reference}");
    // fixed steps (a loose tolerance never cuts them): fifth order
    let mut errors = Vec::new();
    for parts in [32.0, 64.0, 128.0] {
        let (mut mo, _) = pendulum(l, start, 1e3, period / parts, period);
        mo.advance(0.75 * period).unwrap();
        errors.push((swing(&mo) - reference).abs());
    }
    println!("fixed steps of a period over 32, 64, 128: errors {:?} rad", errors.iter().map(|e| format!("{e:.1e}")).collect::<Vec<_>>());
    for w in errors.windows(2) {
        let order = (w[0] / w[1]).log2();
        assert!(order > 4.0 && order < 7.0, "{errors:?}");
    }
    // and the tolerance governs the error
    let mut last = f64::INFINITY;
    for tolerance in [1e-4, 1e-6, 1e-8] {
        let (mut mo, _) = pendulum(l, start, tolerance, 0.05, period);
        mo.advance(0.75 * period).unwrap();
        let e = (swing(&mo) - reference).abs();
        println!("tolerance {tolerance:.0e}: error {e:.1e} rad");
        assert!(e < last && e < 100.0 * tolerance, "tolerance {tolerance}: {e}");
        last = e;
    }
}

#[test]
fn gear_coupled_inertias() {
    let (j1, j2, ratio, r) = (50.0, 400.0, -2.5, 100.0);
    let mut m = Mechanism::new();
    let (a, b) = (m.body([0.0; 3]), m.body([300.0, 0.0, 0.0]));
    let ha = m.hinge(Some(a), None, [0.0; 3], [0.0, 0.0, 1.0]);
    let hb = m.hinge(Some(b), None, [300.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
    let gear = m.coupled(ha, hb, ratio).unwrap();
    let wheel = |at: V3, j: f64| Mass { mass: 0.002, centre: at, inertia: [j, j, j, 0.0, 0.0, 0.0] };
    let mut mo = Motion::new(m, &[wheel([0.0; 3], j1), wheel([300.0, 0.0, 0.0], j2)], [0.0; 3]);
    // a force across the first wheel at radius r: torque r F about z
    let force = 3.0;
    mo.load(Some(a), [0.0, r, 0.0], [-force, 0.0, 0.0]);
    mo.start(false, 1e-10, 0.01, 1.0).unwrap();
    // the second wheel turns `ratio` times the first, so the first sees j1 + ratio^2 j2; the force stays along -x
    // while its point turns with the wheel, so the torque is r F cos(angle) and the work done r F sin(angle)
    let inertia = j1 + ratio * ratio * j2;
    for k in 1..=20 {
        mo.advance(0.3 * k as f64).unwrap();
        let (ta, tb) = (mo.mech.angle(ha), mo.mech.angle(hb));
        assert!((tb - ratio * ta).abs() < 1e-10, "{tb} {ta}");
        let snap = mo.snapshot().unwrap();
        let alpha = r * force * ta.cos() / inertia;
        let got = snap.accelerations[a][1][2];
        assert!((got - alpha).abs() < 1e-10 * alpha.abs().max(1e-3), "{got} against {alpha}");
        let spin = mo.velocities()[a][1][2];
        assert!((0.5 * inertia * spin * spin - r * force * ta.sin()).abs() < 1e-9 * r * force, "at {ta}: {spin}");
        // the torque on the second wheel is what spins it up
        let torque = snap.forces.coupling(gear);
        assert!((torque - j2 * ratio * alpha).abs() < 1e-9 * j2 * alpha.abs().max(1e-3), "{torque} against {}", j2 * ratio * alpha);
    }
    assert!(mo.mech.angle(ha) > 1.0);
}
