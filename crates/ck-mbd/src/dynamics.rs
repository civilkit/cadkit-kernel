//! Motion over time: bodies with mass and inertia under gravity, loads, springs, stops and dampers, with every joint
//! held exactly and drives that follow time histories.
//!
//! Each body moves by Newton's and Euler's equations about its centre of mass, in world axes. The joints are exact
//! constraints on the accelerations: the accelerations are found in the motions the joints leave free (a basis of
//! them orthonormal in the mass), the joint forces from the same factorisation as the static forces, so that on every
//! body the joint forces, the applied forces and the inertia forces (minus mass times acceleration, and minus the rate
//! of change of angular momentum about the centre) add to zero.
//!
//! Time steps: the explicit Runge-Kutta pair of Dormand and Prince (orders 5 and 4), with the local error held to the
//! tolerance by the step size. After every accepted step the positions are put back onto the joints by the Newton
//! solve of the position analysis and the velocities projected onto them with the least change of kinetic energy, so
//! the joints never drift; how far a step had moved off them is recorded. Nothing damps the motion but the dampers:
//! the energy account (kinetic plus potential plus what the dampers took minus what the drives put in) is kept and its
//! largest change reported, which is the integration's error. A step that the error control would make shorter than
//! a billionth of the longest step, a free motion with nothing to give it inertia, or the arithmetic limit ends the run
//! with an error; the state up to there stands.

use crate::linear::Factor;
use crate::{add, cross, dot, norm, scale, sub, Anchor, Error, Forces, Joint, Mechanism, Metric, Row, V3};

/// Numbers in the state per body: centre (3), rotation (4), velocity of the centre (3), angular velocity (3).
const PER_BODY: usize = 13;
/// Most step attempts in one run.
const MOST_STEPS: usize = 2_000_000;

/// Mass properties of a body in units that agree with the lengths, forces and times (with mm, N and s: tonnes and
/// t mm^2).
#[derive(Clone, Copy, Debug, Default)]
pub struct Mass {
    pub mass: f64,
    /// The centre of mass, a world point as assembled.
    pub centre: V3,
    /// The inertia tensor about the centre in world axes as assembled: xx, yy, zz, xy, xz, yz. These are the
    /// tensor's entries, so the off-diagonal ones are minus the products of inertia.
    pub inertia: [f64; 6],
}

type M3 = [V3; 3];

fn tensor(t: [f64; 6]) -> M3 {
    [[t[0], t[3], t[4]], [t[3], t[1], t[5]], [t[4], t[5], t[2]]]
}

fn times(a: &M3, v: V3) -> V3 {
    [dot(a[0], v), dot(a[1], v), dot(a[2], v)]
}

/// The principal moments of an inertia tensor (xx, yy, zz, xy, xz, yz), largest first.
pub fn principal_moments(t: [f64; 6]) -> [f64; 3] {
    let q = (t[0] + t[1] + t[2]) / 3.0;
    let off = t[3] * t[3] + t[4] * t[4] + t[5] * t[5];
    let p2 = (t[0] - q).powi(2) + (t[1] - q).powi(2) + (t[2] - q).powi(2) + 2.0 * off;
    if p2.is_nan() || p2 <= 0.0 {
        return [q; 3];
    }
    let p = (p2 / 6.0).sqrt();
    let a = tensor(t);
    let b: M3 = [0, 1, 2].map(|i| [0, 1, 2].map(|j| (a[i][j] - if i == j { q } else { 0.0 }) / p));
    let det = b[0][0] * (b[1][1] * b[2][2] - b[1][2] * b[2][1]) - b[0][1] * (b[1][0] * b[2][2] - b[1][2] * b[2][0])
        + b[0][2] * (b[1][0] * b[2][1] - b[1][1] * b[2][0]);
    let phi = (det / 2.0).clamp(-1.0, 1.0).acos() / 3.0;
    let first = q + 2.0 * p * phi.cos();
    let last = q + 2.0 * p * (phi + 2.0 * std::f64::consts::FRAC_PI_3).cos();
    [first, 3.0 * q - first - last, last]
}

/// Whether a body can have this inertia tensor: no principal moment negative, none more than the other two together.
pub fn is_physical(t: [f64; 6]) -> bool {
    let e = principal_moments(t);
    let slack = 1e-9 * e.iter().map(|x| x.abs()).sum::<f64>();
    t.iter().all(|x| x.is_finite()) && e.iter().all(|&x| x >= -slack) && (0..3).all(|i| e[i] <= e[(i + 1) % 3] + e[(i + 2) % 3] + slack)
}

/// A value through samples over time: a cubic on each interval, so the value and its rate are continuous (its rate's
/// rate is not: it is linear on each interval and jumps at the samples). The slope at a sample is from its two
/// neighbours, cut back where that would make a bump or dip that is not in the samples (monotone, after Fritsch and
/// Carlson: level at a sample next to a level interval, the cubic on an interval never turning back); at the two ends
/// the given rates (level unless given), and outside the samples the value goes on at those rates.
#[derive(Clone, Debug)]
pub struct Profile {
    times: Vec<f64>,
    values: Vec<f64>,
    slopes: Vec<f64>,
}

impl Profile {
    /// `None` unless the times rise strictly and both lists are as long and not empty.
    pub fn new(times: Vec<f64>, values: Vec<f64>) -> Option<Profile> {
        let n = times.len();
        if n == 0 || values.len() != n || times.iter().chain(&values).any(|x| !x.is_finite()) || times.windows(2).any(|w| w[1] <= w[0]) {
            return None;
        }
        let mut slopes: Vec<f64> = (0..n).map(|i| if i == 0 || i + 1 == n { 0.0 } else { (values[i + 1] - values[i - 1]) / (times[i + 1] - times[i - 1]) }).collect();
        for k in 0..n - 1 {
            let secant = (values[k + 1] - values[k]) / (times[k + 1] - times[k]);
            if secant == 0.0 {
                (slopes[k], slopes[k + 1]) = (0.0, 0.0);
                continue;
            }
            let (a, b) = ((slopes[k] / secant).max(0.0), (slopes[k + 1] / secant).max(0.0));
            let cut = if a * a + b * b > 9.0 { 3.0 / a.hypot(b) } else { 1.0 };
            (slopes[k], slopes[k + 1]) = (cut * a * secant, cut * b * secant);
        }
        Some(Profile { times, values, slopes })
    }

    /// The same with the rates at the first and last samples set (and kept up outside the samples).
    pub fn with_end_rates(mut self, start: f64, end: f64) -> Profile {
        let n = self.slopes.len();
        self.slopes[0] = start;
        self.slopes[n - 1] = end;
        self
    }

    /// Value, rate and the rate's rate at `t`, on the piece that holds the time `inside` (which side of a sample).
    pub fn at(&self, t: f64, inside: f64) -> (f64, f64, f64) {
        let n = self.times.len();
        if inside < self.times[0] || n == 1 {
            let r = self.slopes[0];
            return (self.values[0] + r * (t - self.times[0]), r, 0.0);
        }
        if inside >= self.times[n - 1] {
            let r = self.slopes[n - 1];
            return (self.values[n - 1] + r * (t - self.times[n - 1]), r, 0.0);
        }
        let k = self.times.partition_point(|&x| x <= inside).clamp(1, n - 1) - 1;
        let h = self.times[k + 1] - self.times[k];
        let s = ((t - self.times[k]) / h).clamp(0.0, 1.0);
        let (p0, p1, m0, m1) = (self.values[k], self.values[k + 1], self.slopes[k] * h, self.slopes[k + 1] * h);
        let value = (2.0 * s * s * s - 3.0 * s * s + 1.0) * p0 + (s * s * s - 2.0 * s * s + s) * m0 + (-2.0 * s * s * s + 3.0 * s * s) * p1 + (s * s * s - s * s) * m1;
        let rate = ((6.0 * s * s - 6.0 * s) * p0 + (3.0 * s * s - 4.0 * s + 1.0) * m0 + (6.0 * s - 6.0 * s * s) * p1 + (3.0 * s * s - 2.0 * s) * m1) / h;
        let accel = ((12.0 * s - 6.0) * p0 + (6.0 * s - 4.0) * m0 + (6.0 - 12.0 * s) * p1 + (6.0 * s - 2.0) * m1) / (h * h);
        (value, rate, accel)
    }

    /// The first sample time after `t`.
    fn after(&self, t: f64) -> Option<f64> {
        self.times.get(self.times.partition_point(|&x| x <= t)).copied()
    }
}

#[derive(Clone, Copy, Debug)]
struct Body {
    mass: f64,
    /// In the body's axes.
    centre: V3,
    inertia: M3,
}

/// Where a force on a body comes from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Source {
    Load(usize),
    /// A spring or torsion bar (its number among the mechanism's elements).
    Element(usize),
    Damper(usize),
    Gravity,
    /// Minus mass times the acceleration of the centre, and minus the rate of change of the angular momentum about it.
    Inertia,
}

/// A force at a world point and a couple on one body.
#[derive(Clone, Copy, Debug)]
pub struct Push {
    pub body: usize,
    pub at: V3,
    pub force: V3,
    pub moment: V3,
    pub from: Source,
}

/// The energy account; `total` stays put but for the integration's error.
#[derive(Clone, Copy, Debug, Default)]
pub struct Energy {
    pub kinetic: f64,
    /// Springs, torsion bars, gravity and the loads.
    pub potential: f64,
    /// Taken out by the dampers since the start.
    pub dissipated: f64,
    /// Put in by the drives since the start.
    pub input: f64,
}

impl Energy {
    pub fn total(&self) -> f64 {
        self.kinetic + self.potential + self.dissipated - self.input
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Stats {
    pub steps: usize,
    pub rejected: usize,
    pub evaluations: usize,
    /// The furthest any step had left the joints before it was put back (worst equation, a length).
    pub drift: f64,
    /// The largest change of the energy account's total since the start.
    pub energy_error: f64,
    pub shortest: f64,
    pub longest: f64,
}

/// The state at one time and everything acting.
pub struct Snapshot {
    /// What the joints carry.
    pub forces: Forces,
    /// Loads, springs and bars, dampers, gravity and inertia, per body.
    pub pushes: Vec<Push>,
    /// Per body: velocity of the centre and angular velocity.
    pub velocities: Vec<[V3; 2]>,
    /// Per body: acceleration of the centre and angular acceleration.
    pub accelerations: Vec<[V3; 2]>,
    pub centres: Vec<V3>,
    /// Per damper: length, how fast it shortens, its force (pushing apart positive).
    pub dampers: Vec<[f64; 3]>,
    pub energy: Energy,
    /// The worst joint equation now (a length).
    pub residual: f64,
    pub conditioning: (usize, f64),
    /// Whether since the last snapshot a step passed through a singular point or came near one (the joints'
    /// conditioning below 0.03), or the joints are near one now.
    pub passed_singular: bool,
    /// Per body: whether the joints leave it a motion with no mass or inertia behind it (it is left where it is, so
    /// that part of its pose is one of many).
    pub loose: Vec<bool>,
}

/// The joints' conditioning (smallest pivot over the largest) after every step, for singular points passed between
/// two steps: through one the ratio runs down to nothing and up again with a corner, near one without passing it
/// the ratio's dip is smooth.
#[derive(Clone, Copy, Debug, Default)]
struct Passing {
    rank: usize,
    /// The two values before this one.
    last: [f64; 2],
    passed: bool,
    /// Whether the ratio has been below `DIP` since it was last looked at.
    low: bool,
    /// The length of the step to the last value.
    step: f64,
}

/// A dip of the conditioning this low and this sharp is a singular point passed.
const DIP: f64 = 0.03;

impl Passing {
    /// Whether a singular point was passed or come near (the ratio below `DIP`) since the last call; one that starts
    /// near counts for the next call as well.
    fn take(&mut self) -> bool {
        let near = self.last[1] < DIP;
        let out = self.passed || self.low || near;
        (self.passed, self.low) = (false, near);
        out
    }

    /// The longest next step while the ratio falls low: one that takes it down by no more than a quarter (or 0.005),
    /// so that the dip is seen in its samples before it is passed.
    fn longest(&self) -> Option<f64> {
        let [before, here] = self.last;
        let fall = (before - here) / self.step;
        (here < 0.15 && fall > 0.0 && fall.is_finite()).then(|| (0.25 * here).max(0.005) / fall)
    }

    fn step(&mut self, (rank, ratio): (usize, f64), step: f64) {
        self.step = step;
        // an equation lost is a singular point reached
        let next = if rank < self.rank { 0.0 } else { ratio };
        self.rank = self.rank.max(rank);
        let [before, here] = self.last;
        self.low |= next < DIP;
        if next == 0.0 || (here < DIP && here <= before && here <= next && here < 0.75 * (before - here).max(next - here)) {
            self.passed = true;
        }
        self.last = [here, next];
    }
}

/// What one evaluation of the equations finds.
struct Solved {
    accel: Vec<f64>,
    lambda: Vec<f64>,
    first: Vec<usize>,
    metric: Metric,
    conditioning: (usize, f64),
    loose: Vec<bool>,
}

#[derive(Clone)]
pub struct Motion {
    pub mech: Mechanism,
    bodies: Vec<Body>,
    dampers: Vec<(Anchor, Anchor, f64)>,
    loads: Vec<(Anchor, V3)>,
    gravity: V3,
    /// Drive joint, its history and the factor into the mechanism's units.
    drives: Vec<(usize, Profile, f64)>,
    velocities: Vec<[V3; 2]>,
    time: f64,
    input: f64,
    dissipated: f64,
    tolerance: f64,
    longest: f64,
    step: f64,
    /// The lever arm the coordinates of motion are scaled by, fixed for the run (the joints' own one can change when
    /// coinciding joint points are pulled apart between steps), and the size errors are measured against.
    size: f64,
    speed: f64,
    start_energy: f64,
    k1: Option<Vec<f64>>,
    stats: Stats,
    passing: Passing,
}

const C: [f64; 7] = [0.0, 0.2, 0.3, 0.8, 8.0 / 9.0, 1.0, 1.0];
const A: [[f64; 6]; 7] = [
    [0.0; 6],
    [0.2, 0.0, 0.0, 0.0, 0.0, 0.0],
    [3.0 / 40.0, 9.0 / 40.0, 0.0, 0.0, 0.0, 0.0],
    [44.0 / 45.0, -56.0 / 15.0, 32.0 / 9.0, 0.0, 0.0, 0.0],
    [19372.0 / 6561.0, -25360.0 / 2187.0, 64448.0 / 6561.0, -212.0 / 729.0, 0.0, 0.0],
    [9017.0 / 3168.0, -355.0 / 33.0, 46732.0 / 5247.0, 49.0 / 176.0, -5103.0 / 18656.0, 0.0],
    [35.0 / 384.0, 0.0, 500.0 / 1113.0, 125.0 / 192.0, -2187.0 / 6784.0, 11.0 / 84.0],
];
/// Fifth order weights minus fourth.
const E: [f64; 7] = [71.0 / 57600.0, 0.0, -71.0 / 16695.0, 71.0 / 1920.0, -17253.0 / 339200.0, 22.0 / 525.0, -1.0 / 40.0];

fn dot_all(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

fn v3(s: &[f64]) -> V3 {
    [s[0], s[1], s[2]]
}

impl Motion {
    /// `masses` per body (missing ones have none), `gravity` an acceleration.
    pub fn new(mech: Mechanism, masses: &[Mass], gravity: V3) -> Motion {
        let bodies = mech
            .bodies
            .iter()
            .enumerate()
            .map(|(i, p)| {
                let m = masses.get(i).copied().unwrap_or_default();
                let world = tensor(m.inertia);
                let inertia = [0, 1, 2].map(|j| {
                    let mut e = [0.0; 3];
                    e[j] = 1.0;
                    p.unrotate(times(&world, p.rotate(e)))
                });
                Body { mass: m.mass, centre: p.unrotate(sub(m.centre, p.pos)), inertia }
            })
            .collect();
        let n = mech.bodies.len();
        Motion {
            mech,
            bodies,
            dampers: Vec::new(),
            loads: Vec::new(),
            gravity,
            drives: Vec::new(),
            velocities: vec![[[0.0; 3]; 2]; n],
            time: 0.0,
            input: 0.0,
            dissipated: 0.0,
            tolerance: 1e-6,
            longest: 1e-3,
            step: 1e-5,
            size: 1.0,
            speed: 0.0,
            start_energy: 0.0,
            k1: None,
            stats: Stats::default(),
            passing: Passing::default(),
        }
    }

    /// A damper between two points: it pushes them apart with `rate` times the speed at which they close.
    pub fn damper(&mut self, a: Option<usize>, pa: V3, b: Option<usize>, pb: V3, rate: f64) -> usize {
        let d = (self.mech.anchor(a, pa), self.mech.anchor(b, pb), rate);
        self.dampers.push(d);
        self.dampers.len() - 1
    }

    /// A constant force at a point of a body (on the ground it does nothing).
    pub fn load(&mut self, body: Option<usize>, at: V3, force: V3) {
        self.loads.push((self.mech.anchor(body, at), force));
    }

    /// Drive `joint` follows `profile` times `factor` (radians for one on a hinge angle). False if it is no drive.
    pub fn follow(&mut self, joint: usize, profile: Profile, factor: f64) -> bool {
        let ok = self.mech.drive_value(joint).is_some();
        if ok {
            self.drives.push((joint, profile, factor));
        }
        ok
    }

    /// The velocity of a body's centre and its angular velocity (world, radians per unit time) at the start.
    pub fn set_velocity(&mut self, body: usize, v: V3, w: V3) {
        if let Some(s) = self.velocities.get_mut(body) {
            *s = [v, w];
        }
    }

    pub fn time(&self) -> f64 {
        self.time
    }

    pub fn stats(&self) -> Stats {
        self.stats
    }

    /// Per body: velocity of the centre and angular velocity, world axes.
    pub fn velocities(&self) -> &[[V3; 2]] {
        &self.velocities
    }

    /// The centres of mass now.
    pub fn centres(&self) -> Vec<V3> {
        (0..self.bodies.len()).map(|i| self.centre(&self.mech, i)).collect()
    }

    fn centre(&self, mech: &Mechanism, i: usize) -> V3 {
        match (mech.bodies.get(i), self.bodies.get(i)) {
            (Some(p), Some(b)) => add(p.pos, p.rotate(b.centre)),
            _ => [0.0; 3],
        }
    }

    fn inertia_world(&self, i: usize) -> M3 {
        let (Some(p), Some(b)) = (self.mech.bodies.get(i), self.bodies.get(i)) else { return [[0.0; 3]; 3] };
        // symmetric, so the columns are the rows
        [0, 1, 2].map(|j| {
            let mut e = [0.0; 3];
            e[j] = 1.0;
            p.rotate(times(&b.inertia, p.unrotate(e)))
        })
    }

    fn state(&self) -> Vec<f64> {
        let mut y = Vec::with_capacity(self.bodies.len() * PER_BODY + 2);
        for (i, p) in self.mech.bodies.iter().enumerate() {
            y.extend(self.centre(&self.mech, i));
            y.extend(p.rot);
            let [v, w] = self.velocities[i];
            y.extend(v);
            y.extend(w);
        }
        y.extend([self.input, self.dissipated]);
        y
    }

    /// Puts state `y` into the mechanism and sets the drives for time `t` on the piece of their histories that holds
    /// `inside`.
    fn put(&mut self, y: &[f64], t: f64, inside: f64) {
        for (i, s) in y.chunks(PER_BODY).take(self.bodies.len()).enumerate() {
            let q = [s[3], s[4], s[5], s[6]];
            let n = q.iter().map(|c| c * c).sum::<f64>().sqrt();
            if let Some(p) = self.mech.bodies.get_mut(i) {
                p.rot = if n > 0.0 { q.map(|c| c / n) } else { [1.0, 0.0, 0.0, 0.0] };
                p.pos = sub(v3(s), p.rotate(self.bodies[i].centre));
            }
            self.velocities[i] = [v3(&s[7..]), v3(&s[10..])];
        }
        let k = self.bodies.len() * PER_BODY;
        if let (Some(&input), Some(&lost)) = (y.get(k), y.get(k + 1)) {
            (self.input, self.dissipated) = (input, lost);
        }
        self.mech.track();
        let values: Vec<(usize, f64)> = self.drives.iter().map(|(j, p, f)| (*j, f * p.at(t, inside).0)).collect();
        for (j, v) in values {
            self.mech.set_drive(j, v);
        }
    }

    /// The joint equations with their gradients in the coordinates of motion: per body the velocity of its centre and
    /// its angular velocity times the lever arm.
    fn rows(&self, mech: &Mechanism, m: &Metric) -> (Vec<Row>, Vec<usize>) {
        let (mut rows, first) = mech.rows(m);
        for r in &mut rows {
            for (i, g) in &mut r.grad {
                let (Some(p), Some(b), Some(&about)) = (mech.bodies.get(*i), self.bodies.get(*i), m.about.get(*i)) else { continue };
                // the reference point's velocity is the centre's plus the turn across the arm from the centre to it
                let e = p.rotate(sub(about, b.centre));
                let extra = scale(cross(e, [g[0], g[1], g[2]]), 1.0 / m.length);
                (0..3).for_each(|k| g[3 + k] += extra[k]);
            }
        }
        (rows, first)
    }

    /// The joint equations' scaling with the run's fixed lever arm.
    fn metric(&self) -> Metric {
        let mut m = self.mech.metric();
        m.length = self.size;
        m
    }

    fn coordinates(&self, length: f64) -> Vec<f64> {
        self.velocities.iter().flat_map(|&[v, w]| v.into_iter().chain(scale(w, length))).collect()
    }

    /// For each joint equation the rate its target moves at, and that rate's rate.
    fn targets(&self, m: &Metric, first: &[usize], rows: usize, t: f64, inside: f64) -> (Vec<f64>, Vec<f64>) {
        let (mut b, mut bb) = (vec![0.0; rows], vec![0.0; rows]);
        for (j, p, f) in &self.drives {
            let (_, rate, accel) = p.at(t, inside);
            let per = if matches!(self.mech.joints.get(*j), Some(Joint::Turn { .. })) { m.length } else { 1.0 };
            if let Some(&r) = first.get(*j).filter(|&&r| r < rows) {
                b[r] = per * f * rate;
                bb[r] = per * f * accel;
            }
        }
        (b, bb)
    }

    /// The rate of change of the joint matrix along the motion, times the velocities (central differences).
    fn bend(&self, m: &Metric, rows: usize, x: &[f64]) -> Result<Vec<f64>, Error> {
        let mut out = vec![0.0; rows];
        let speed = x.chunks(6).fold(0.0, |w: f64, u| w.max(norm(v3(u)) + norm(v3(&u[3..]))));
        if speed.is_nan() || speed <= 0.0 {
            return Ok(out);
        }
        self.mech.spend((2 * (200 * rows + 100 * self.bodies.len())) as f64)?;
        let d = 1e-5 * self.size / speed;
        for sign in [1.0, -1.0] {
            let mut moved = self.mech.clone();
            for (i, p) in moved.bodies.iter_mut().enumerate() {
                let at = add(p.pos, p.rotate(self.bodies[i].centre));
                let [v, w] = self.velocities[i];
                p.step(scale(v, sign * d), scale(w, sign * d), at);
            }
            let (r, _) = self.rows(&moved, m);
            for (o, r) in out.iter_mut().zip(&r) {
                *o += sign * r.grad.iter().map(|(i, g)| dot_all(g, &x[i * 6..i * 6 + 6])).sum::<f64>() / (2.0 * d);
            }
        }
        Ok(out)
    }

    fn mass_times(&self, inertias: &[M3], length: f64, v: &[f64]) -> Vec<f64> {
        let mut out = vec![0.0; v.len()];
        for (i, (b, o)) in self.bodies.iter().zip(out.chunks_mut(6)).enumerate() {
            let t = scale(v3(&v[i * 6..]), b.mass);
            let r = scale(times(&inertias[i], v3(&v[i * 6 + 3..])), 1.0 / (length * length));
            o.copy_from_slice(&[t[0], t[1], t[2], r[0], r[1], r[2]]);
        }
        out
    }

    /// The `x` with J x = `g` whose left over generalised force `f - M x` the joints carry (it lies in the range of
    /// J'), and the bodies that a free motion with no mass or inertia behind it moves. Those motions (found from the
    /// mass on the free motions, by its eigenvectors) are kept out of `x` altogether, so nothing is made up along them
    /// (a light link between two ball joints does not start to spin); nothing may push along them.
    fn constrained(&self, factor: &Factor, inertias: &[M3], length: f64, g: &[f64], f: &[f64]) -> Result<(Vec<f64>, Vec<bool>), Error> {
        let mut x = factor.solve(g);
        let free = factor.free();
        let (n, k) = (x.len(), free.len());
        let mut loose = vec![false; self.bodies.len()];
        if k == 0 {
            return Ok((x, loose));
        }
        self.mech.spend((k * n * (2 * k + 20) + 12 * 6 * k * k * k / 2) as f64)?;
        let mp = self.mass_times(inertias, length, &x);
        let r: Vec<f64> = f.iter().zip(&mp).map(|(f, m)| f - m).collect();
        let pushed = r.iter().fold(0.0, |w: f64, v| w.max(v.abs()));
        let heavy: Vec<Vec<f64>> = free.iter().map(|z| self.mass_times(inertias, length, z)).collect();
        let mut gram = vec![0.0; k * k];
        for i in 0..k {
            for j in 0..=i {
                let v = 0.5 * (dot_all(&free[i], &heavy[j]) + dot_all(&free[j], &heavy[i]));
                gram[i * k + j] = v;
                gram[j * k + i] = v;
            }
        }
        let (values, vectors) = crate::elastic::eigen(gram, k);
        let heaviest = values.iter().fold(0.0, |w: f64, v| w.max(v.abs()));
        for (c, &value) in values.iter().enumerate() {
            let mut e = vec![0.0; n];
            for (z, row) in free.iter().zip(0..k) {
                let a = vectors[row * k + c];
                e.iter_mut().zip(z).for_each(|(e, z)| *e += a * z);
            }
            if value.is_nan() || value <= 1e-12 * heaviest {
                // a unit motion with nothing to give it inertia
                if dot_all(&e, &r).abs() > 1e-8 * pushed {
                    let body = e.chunks(6).enumerate().fold((0, 0.0), |w, (i, u)| if dot_all(u, u) > w.1 { (i, dot_all(u, u)) } else { w }).0;
                    return Err(Error::NoInertia { body });
                }
                for (i, u) in e.chunks(6).enumerate() {
                    if dot_all(u, u) > 1e-12 {
                        loose[i] = true;
                    }
                }
                continue;
            }
            let along = dot_all(&e, &r) / value;
            x.iter_mut().zip(&e).for_each(|(x, e)| *x += along * e);
        }
        Ok((x, loose))
    }

    /// The velocity of the point of body `i` at the world point `p`.
    fn point_speed(&self, a: Anchor) -> V3 {
        let Some(i) = a.body else { return [0.0; 3] };
        let [v, w] = self.velocities[i];
        add(v, cross(w, sub(self.mech.point(a), self.centre(&self.mech, i))))
    }

    /// A damper's length, closing speed and force.
    fn damper_state(&self, k: usize) -> [f64; 3] {
        let (a, b, rate) = self.dampers[k];
        let d = sub(self.mech.point(a), self.mech.point(b));
        let length = norm(d);
        let speed = -dot(scale(d, 1.0 / length), sub(self.point_speed(a), self.point_speed(b)));
        [length, speed, rate * speed]
    }

    /// Everything but the joints and inertia that acts on the bodies, and the power the dampers take.
    fn pushes(&self) -> (Vec<Push>, f64) {
        let mech = &self.mech;
        let mut out = Vec::new();
        for (i, &(a, force)) in self.loads.iter().enumerate() {
            if let Some(body) = a.body {
                out.push(Push { body, at: mech.point(a), force, moment: [0.0; 3], from: Source::Load(i) });
            }
        }
        for w in mech.element_wrenches() {
            out.push(Push { body: w.body, at: w.at, force: w.force, moment: w.moment, from: Source::Element(w.joint) });
        }
        for (i, b) in self.bodies.iter().enumerate() {
            if b.mass > 0.0 {
                out.push(Push { body: i, at: self.centre(mech, i), force: scale(self.gravity, b.mass), moment: [0.0; 3], from: Source::Gravity });
            }
        }
        let mut lost = 0.0;
        for (k, &(a, b, _)) in self.dampers.iter().enumerate() {
            let [length, speed, force] = self.damper_state(k);
            lost += force * speed;
            let push = scale(sub(mech.point(a), mech.point(b)), force / length);
            for (end, sign) in [(a, 1.0), (b, -1.0)] {
                if let Some(body) = end.body {
                    out.push(Push { body, at: mech.point(end), force: scale(push, sign), moment: [0.0; 3], from: Source::Damper(k) });
                }
            }
        }
        (out, lost)
    }

    /// The rates of state `y` at time `t`.
    fn derivative(&mut self, t: f64, y: &[f64], inside: f64) -> Result<(Vec<f64>, Solved), Error> {
        self.stats.evaluations += 1;
        // what the copies, the equations and the bookkeeping of one evaluation cost beyond the factorisations
        self.mech.spend(20_000.0 + 2_000.0 * self.bodies.len() as f64)?;
        self.put(y, t, inside);
        let m = self.metric();
        let l = m.length;
        let (rows, first) = self.rows(&self.mech, &m);
        let factor = self.mech.factor(&rows)?;
        let x = self.coordinates(l);
        let (_, wanted) = self.targets(&m, &first, rows.len(), t, inside);
        let bend = self.bend(&m, rows.len(), &x)?;
        let g: Vec<f64> = wanted.iter().zip(&bend).map(|(a, b)| a - b).collect();
        let n = self.bodies.len();
        let inertias: Vec<M3> = (0..n).map(|i| self.inertia_world(i)).collect();
        let (pushes, lost) = self.pushes();
        let mut f = vec![0.0; 6 * n];
        for p in &pushes {
            let arm = sub(p.at, self.centre(&self.mech, p.body));
            let turn = add(p.moment, cross(arm, p.force));
            for k in 0..3 {
                f[p.body * 6 + k] += p.force[k];
                f[p.body * 6 + 3 + k] += turn[k] / l;
            }
        }
        for (i, inertia) in inertias.iter().enumerate() {
            let w = self.velocities[i][1];
            let gyro = cross(w, times(inertia, w));
            (0..3).for_each(|k| f[i * 6 + 3 + k] -= gyro[k] / l);
        }
        let (accel, loose) = self.constrained(&factor, &inertias, l, &g, &f)?;
        let held: Vec<f64> = f.iter().zip(self.mass_times(&inertias, l, &accel)).map(|(f, m)| f - m).collect();
        let lambda = factor.forces(&held);
        // the power the joint forces put in: only drives that move do work
        let power: f64 = rows.iter().zip(&lambda).map(|(r, l)| l * r.grad.iter().map(|(i, g)| dot_all(g, &x[i * 6..i * 6 + 6])).sum::<f64>()).sum();
        let mut rate = vec![0.0; y.len()];
        for (i, out) in rate.chunks_mut(PER_BODY).take(n).enumerate() {
            let [v, w] = self.velocities[i];
            let q = &y[i * PER_BODY + 3..i * PER_BODY + 7];
            let qv = [q[1], q[2], q[3]];
            let dq = scale(add(scale(w, q[0]), cross(w, qv)), 0.5);
            let a = v3(&accel[i * 6..]);
            let alpha = scale(v3(&accel[i * 6 + 3..]), 1.0 / l);
            out.copy_from_slice(&[v[0], v[1], v[2], -0.5 * dot(w, qv), dq[0], dq[1], dq[2], a[0], a[1], a[2], alpha[0], alpha[1], alpha[2]]);
        }
        rate[n * PER_BODY] = power;
        rate[n * PER_BODY + 1] = lost;
        let conditioning = factor.conditioning();
        Ok((rate, Solved { accel, lambda, first, metric: m, conditioning, loose }))
    }

    /// The worst joint equation now.
    fn residual(&self) -> f64 {
        let m = self.metric();
        self.mech.rows(&m).0.iter().fold(0.0, |w: f64, r| if r.value.is_finite() { w.max(r.value.abs()) } else { f64::INFINITY })
    }

    /// Velocities onto the joints and drives at time `t` with the least change of kinetic energy.
    fn project_velocities(&mut self, t: f64, inside: f64) -> Result<(usize, f64), Error> {
        let m = self.metric();
        let l = m.length;
        let (rows, first) = self.rows(&self.mech, &m);
        let factor = self.mech.factor(&rows)?;
        let x = self.coordinates(l);
        let (b, _) = self.targets(&m, &first, rows.len(), t, inside);
        let g: Vec<f64> = rows.iter().zip(&b).map(|(r, b)| b - r.grad.iter().map(|(i, g)| dot_all(g, &x[i * 6..i * 6 + 6])).sum::<f64>()).collect();
        let inertias: Vec<M3> = (0..self.bodies.len()).map(|i| self.inertia_world(i)).collect();
        let (dx, _) = self.constrained(&factor, &inertias, l, &g, &vec![0.0; x.len()])?;
        for (i, s) in self.velocities.iter_mut().enumerate() {
            let u: Vec<f64> = (0..6).map(|k| x[i * 6 + k] + dx[i * 6 + k]).collect();
            *s = [v3(&u), scale(v3(&u[3..]), 1.0 / l)];
        }
        Ok(factor.conditioning())
    }

    pub fn energy(&self) -> Energy {
        let mech = &self.mech;
        let mut kinetic = 0.0;
        let mut potential: f64 = (0..mech.elements.len()).map(|e| mech.energy(e)).sum();
        for (i, b) in self.bodies.iter().enumerate() {
            let [v, w] = self.velocities[i];
            kinetic += 0.5 * b.mass * dot(v, v) + 0.5 * dot(w, times(&self.inertia_world(i), w));
            potential -= b.mass * dot(self.gravity, self.centre(mech, i));
        }
        potential -= self.loads.iter().filter(|(a, _)| a.body.is_some()).map(|&(a, f)| dot(f, mech.point(a))).sum::<f64>();
        Energy { kinetic, potential, dissipated: self.dissipated, input: self.input }
    }

    /// Takes the drives to their values at time 0 (in small increments, as a sweep does), with `rest` lets the springs
    /// settle under gravity and the loads, and makes the velocities agree with the joints and drives. `tolerance` is
    /// the local error allowed per step (relative: of the mechanism's size for positions, radians for turns, of the
    /// fastest speed so far for velocities), `longest` the longest step, `duration` the time the run will take.
    pub fn start(&mut self, rest: bool, tolerance: f64, longest: f64, duration: f64) -> Result<(), Error> {
        (self.tolerance, self.longest) = (tolerance, longest);
        self.step = 0.01 * longest;
        self.stats = Stats { shortest: f64::INFINITY, ..Stats::default() };
        let goals: Vec<(usize, f64, f64, bool)> = self
            .drives
            .iter()
            .map(|(j, p, f)| (*j, self.mech.drive_value(*j).unwrap_or(0.0), f * p.at(0.0, 0.0).0, matches!(self.mech.joints.get(*j), Some(Joint::Turn { .. }))))
            .collect();
        let parts = goals.iter().filter(|g| g.3).fold(16.0, |w: f64, g| w.max(((g.2 - g.1).abs() / 5f64.to_radians()).ceil())) as usize;
        for k in 1..=parts {
            let s = k as f64 / parts as f64;
            for &(j, from, to, _) in &goals {
                self.mech.set_drive(j, from + (to - from) * s);
            }
            self.mech.solve()?;
        }
        if rest {
            let mut loads = self.loads.clone();
            for (i, b) in self.bodies.iter().enumerate() {
                if b.mass > 0.0 {
                    loads.push((self.mech.anchor(Some(i), self.centre(&self.mech, i)), scale(self.gravity, b.mass)));
                }
            }
            self.mech.settle(&loads)?;
        }
        self.time = 0.0;
        let m = self.mech.metric();
        let reach = self.bodies.iter().zip(&m.about).fold(0.0, |w: f64, (b, &about)| w.max(norm(sub(b.centre, about))));
        self.size = m.length.max(m.span).max(reach);
        let at_start = self.project_velocities(0.0, 0.0)?;
        self.passing = Passing { rank: at_start.0, last: [at_start.1; 2], passed: false, low: false, step: 1.0 };
        self.speed = self.size / duration.max(f64::MIN_POSITIVE);
        self.note_speed();
        self.start_energy = self.energy().total();
        Ok(())
    }

    fn note_speed(&mut self) {
        let size = self.size;
        self.speed = self.velocities.iter().fold(self.speed, |s, [v, w]| s.max(norm(*v)).max(size * norm(*w)));
    }

    /// The scaled size of the local error estimate; at most 1 is accepted.
    fn error(&self, k: &[Vec<f64>], h: f64) -> f64 {
        let (tol, size, speed) = (self.tolerance, self.size, self.speed.max(f64::MIN_POSITIVE));
        let e = |j: usize| h * k.iter().zip(E).map(|(k, e)| e * k[j]).sum::<f64>();
        let mut worst = 0.0_f64;
        for i in 0..self.bodies.len() {
            let o = i * PER_BODY;
            let part = |from: usize, to: usize| (from..to).map(|j| e(o + j).powi(2)).sum::<f64>().sqrt();
            let parts = [part(0, 3) / (tol * size), 2.0 * part(3, 7) / tol, part(7, 10) / (tol * speed), part(10, 13) * size / (tol * speed)];
            for p in parts {
                worst = if p.is_nan() { f64::INFINITY } else { worst.max(p) };
            }
        }
        worst
    }

    /// One step of length `h`; false when it was not taken (and the next one should be shorter).
    fn try_step(&mut self, h: f64) -> Result<bool, Error> {
        let t = self.time;
        let inside = t + 0.5 * h;
        let y0 = self.state();
        let k1 = match self.k1.take() {
            Some(k) => k,
            None => self.derivative(t, &y0, inside)?.0,
        };
        let mut k = vec![k1];
        let mut y = y0.clone();
        for s in 1..7 {
            y = y0.clone();
            for (j, kj) in k.iter().enumerate() {
                let a = h * A[s][j];
                if a != 0.0 {
                    y.iter_mut().zip(kj).for_each(|(y, k)| *y += a * k);
                }
            }
            let (r, _) = self.derivative(t + C[s] * h, &y, inside)?;
            k.push(r);
        }
        let err = self.error(&k, h);
        let reject = |me: &mut Motion, k: Vec<Vec<f64>>, shrink: f64| {
            me.put(&y0, t, inside);
            me.k1 = k.into_iter().next();
            me.step = h * shrink;
            me.stats.rejected += 1;
        };
        if err.is_nan() || err > 1.0 {
            let shrink = if err.is_finite() { (0.9 * err.powf(-0.2)).clamp(0.2, 0.9) } else { 0.2 };
            reject(self, k, shrink);
            return Ok(false);
        }
        // back onto the joints
        self.put(&y, t + h, inside);
        let drift = self.residual();
        match self.mech.solve_near() {
            Err(Error::TooMuchWork) => return Err(Error::TooMuchWork),
            Err(_) => {
                reject(self, k, 0.25);
                return Ok(false);
            }
            Ok(()) => {}
        }
        let conditioning = self.project_velocities(t + h, inside)?;
        self.passing.step(conditioning, h);
        self.time = t + h;
        self.k1 = None;
        let s = &mut self.stats;
        s.steps += 1;
        s.drift = s.drift.max(drift);
        s.shortest = s.shortest.min(h);
        s.longest = s.longest.max(h);
        self.step = h * if err > 0.0 { (0.9 * err.powf(-0.2)).clamp(0.2, 5.0) } else { 5.0 };
        self.note_speed();
        let total = self.energy().total();
        self.stats.energy_error = self.stats.energy_error.max((total - self.start_energy).abs());
        Ok(true)
    }

    /// Moves on to time `until`. Steps end on every sample of a drive's history.
    pub fn advance(&mut self, until: f64) -> Result<(), Error> {
        let least = 1e-9 * self.longest;
        while self.time < until {
            let next = self.drives.iter().filter_map(|(_, p, _)| p.after(self.time)).fold(until, f64::min);
            let room = next - self.time;
            if room <= 1e-12 * self.longest.max(next.abs()) {
                self.time = next;
                continue;
            }
            let wanted = self.step.min(self.longest);
            let mut h = self.passing.longest().map_or(wanted, |most| wanted.min(most.max(1e-6 * self.longest)));
            let spin = self.velocities.iter().fold(0.0, |w: f64, s| w.max(norm(s[1])));
            if spin * h > 0.5 {
                h = 0.5 / spin;
            }
            let land = h >= 0.999 * room;
            if land {
                h = room;
            } else if h > 0.5 * room {
                h = 0.5 * room;
            }
            if h.is_nan() || h < least {
                return Err(Error::StepTooSmall { time: self.time });
            }
            if self.stats.steps + self.stats.rejected >= MOST_STEPS {
                return Err(Error::TooMuchWork);
            }
            if self.try_step(h)? {
                if land {
                    self.time = next;
                }
                if h < wanted {
                    self.step = self.step.max(wanted);
                }
            }
        }
        Ok(())
    }

    /// Everything at the present time.
    pub fn snapshot(&mut self) -> Result<Snapshot, Error> {
        let (t, y) = (self.time, self.state());
        let (_, s) = self.derivative(t, &y, t)?;
        let l = s.metric.length;
        let (wrenches, on_a, numbers) = self.mech.wrenches(&s.metric, &s.lambda, &s.first);
        let forces = Forces { joints: self.mech.joints.clone(), wrenches, on_a, numbers };
        let (mut pushes, _) = self.pushes();
        let n = self.bodies.len();
        let accelerations: Vec<[V3; 2]> = (0..n).map(|i| [v3(&s.accel[i * 6..]), scale(v3(&s.accel[i * 6 + 3..]), 1.0 / l)]).collect();
        let centres: Vec<V3> = (0..n).map(|i| self.centre(&self.mech, i)).collect();
        for (i, b) in self.bodies.iter().enumerate() {
            let inertia = self.inertia_world(i);
            if b.mass == 0.0 && inertia.iter().all(|r| r.iter().all(|&x| x == 0.0)) {
                continue;
            }
            let [a, alpha] = accelerations[i];
            let w = self.velocities[i][1];
            let moment = scale(add(times(&inertia, alpha), cross(w, times(&inertia, w))), -1.0);
            pushes.push(Push { body: i, at: centres[i], force: scale(a, -b.mass), moment, from: Source::Inertia });
        }
        Ok(Snapshot {
            forces,
            pushes,
            velocities: self.velocities.clone(),
            accelerations,
            centres,
            dampers: (0..self.dampers.len()).map(|k| self.damper_state(k)).collect(),
            energy: self.energy(),
            residual: self.residual(),
            conditioning: s.conditioning,
            passed_singular: self.passing.take(),
            loose: s.loose,
        })
    }
}
