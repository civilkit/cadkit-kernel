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
//! the energy account (kinetic plus potential plus what the dampers and tyres took plus what went into the tyres' contact
//! deflections minus what the drives put in) is kept and its largest change reported, which is the integration's error. A step that the error control would make shorter than
//! a billionth of the longest step, a free motion with nothing to give it inertia, or the arithmetic limit ends the run
//! with an error; the state up to there stands.

use crate::linear::Factor;
use crate::tyre::{meeting, patch, Outside, Patch, Surface, Tyre};
use crate::{add, cross, dot, norm, scale, sub, unit, Anchor, Error, Forces, Joint, Mechanism, Metric, Row, V3};

/// Numbers in the state per body: centre (3), rotation (4), velocity of the centre (3), angular velocity (3).
const PER_BODY: usize = 13;
/// Most passes of the search for a vehicle's resting position on its tyres.
const REST_PASSES: usize = 8;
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
    /// The highest value over aligned blocks of samples: level `k` entry `m` over samples `m 2^k` to
    /// `(m + 1) 2^k - 1` (level 0 the values themselves are not kept again).
    peaks: Vec<Vec<f64>>,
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
        let mut peaks: Vec<Vec<f64>> = Vec::new();
        loop {
            let below = peaks.last().unwrap_or(&values);
            if below.len() <= 1 {
                break;
            }
            let next: Vec<f64> = below.chunks(2).map(|c| c.iter().fold(f64::NEG_INFINITY, |w, &v| w.max(v))).collect();
            peaks.push(next);
        }
        Some(Profile { times, values, slopes, peaks })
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

    /// The sample times and values.
    pub(crate) fn stations(&self) -> (&[f64], &[f64]) {
        (&self.times, &self.values)
    }

    /// The highest value of the samples `m 2^level` to `(m + 1) 2^level` (the next block's first included, so that
    /// it bounds the monotone pieces between them), and how many levels there are.
    pub(crate) fn peak(&self, level: usize, m: usize) -> f64 {
        let n = self.values.len();
        let own = if level == 0 { self.values.get(m).copied() } else { self.peaks.get(level - 1).and_then(|p| p.get(m).copied()) };
        let next = self.values.get(((m + 1) << level).min(n.saturating_sub(1))).copied();
        own.unwrap_or(f64::NEG_INFINITY).max(next.unwrap_or(f64::NEG_INFINITY))
    }

    pub(crate) fn levels(&self) -> usize {
        self.peaks.len() + 1
    }

    /// The highest value from `from` to `to` (the samples there and the two either side: the cubic between two
    /// samples is no higher than the higher of them), and how many blocks it took.
    pub(crate) fn top(&self, from: f64, to: f64) -> (f64, usize) {
        let n = self.values.len();
        let mut i = self.times.partition_point(|&x| x <= from).saturating_sub(1);
        let end = self.times.partition_point(|&x| x < to).min(n - 1);
        let (mut most, mut blocks) = (f64::NEG_INFINITY, 0);
        // aligned blocks from `i` to `end`, the largest that fit
        while i <= end {
            let mut level = 0;
            while level + 1 < self.levels() && i % (1 << (level + 1)) == 0 && i + (1 << (level + 1)) - 1 <= end {
                level += 1;
            }
            let own = if level == 0 { self.values[i] } else { self.peaks[level - 1][i >> level] };
            most = most.max(own);
            blocks += 1;
            i += 1 << level;
        }
        (most, blocks)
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
    /// A tyre, at its contact point.
    Tyre(usize),
    /// What holds a body's speed, at its centre.
    Speed(usize),
    /// A torque about a hinge's axis.
    Torque(usize),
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
    /// Taken out by the dampers and the tyres since the start (never falls but for the integration's error).
    pub dissipated: f64,
    /// Put into the tyres' contact deflections (along and across the road) since the start: it comes back as they
    /// unwind (a parked vehicle rocking on its tyres) and so may fall.
    pub contact: f64,
    /// Put in by the drives, the speeds held and the torques since the start.
    pub input: f64,
}

impl Energy {
    pub fn total(&self) -> f64 {
        self.kinetic + self.potential + self.dissipated + self.contact - self.input
    }
}

/// Everything but the joints and inertia acting at one time, and the power it moves.
struct Pushing {
    pushes: Vec<Push>,
    /// Taken out by the dampers and tyres, put into the tyres' contact deflections, put in by the torques.
    lost: f64,
    contact: f64,
    input: f64,
    /// Per tyre, the rates of its contact's deflections.
    deflecting: Vec<[f64; 2]>,
    /// Points of the road looked at to find the contacts.
    searched: usize,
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
    /// How much the starting velocities had to change to meet the joints, drives and held speeds: the most for any
    /// body with mass (its centre's speed, or its spin times the mechanism's size), and that body.
    pub start_change: (f64, usize),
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
    /// Per tyre.
    pub tyres: Vec<Patch>,
    /// Per speed held: the force along its direction that holds it.
    pub speeds: Vec<f64>,
    /// Per torque: its value now.
    pub torques: Vec<f64>,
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

/// What a cable went through over the run.
#[derive(Clone, Copy, Debug, Default)]
pub struct CableLog {
    /// The cable's joint.
    pub joint: usize,
    /// How often it went slack (its tension fell to nothing).
    pub slackened: usize,
    /// How often it was pulled taut again.
    pub tightened: usize,
    /// What those snaps took (an inelastic snap: the cable stops lengthening at once), in the energy units.
    pub snap_loss: f64,
}

/// What a tyre went through over the run, looked at after every step.
#[derive(Clone, Copy, Debug, Default)]
pub struct TyreRange {
    /// Least and most load while on the road (both 0 if it never was).
    pub loads: [f64; 2],
    pub slip_angle: f64,
    pub slip_ratio: f64,
    pub outside: Outside,
    /// Whether it ever left the road after touching it.
    pub left_road: bool,
    touched: bool,
}

#[derive(Clone)]
struct Wheel {
    body: usize,
    /// Centre and spin axis in the body's axes.
    centre: V3,
    axis: V3,
    tyre: Tyre,
    /// The contact's deflections along and across (the transient slips' state).
    deflection: [f64; 2],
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
    wheels: Vec<Wheel>,
    surface: Surface,
    /// Body, direction in its axes, and the history of its centre's speed along it.
    holds: Vec<(usize, V3, Profile)>,
    /// Hinge, history of the torque about its axis on its end `a` (and minus it on `b`), and the factor into the
    /// mechanism's units.
    torques: Vec<(usize, Profile, f64)>,
    ranges: Vec<TyreRange>,
    velocities: Vec<[V3; 2]>,
    time: f64,
    input: f64,
    dissipated: f64,
    contact: f64,
    tolerance: f64,
    longest: f64,
    step: f64,
    /// The lever arm the coordinates of motion are scaled by, fixed for the run (the joints' own one can change when
    /// coinciding joint points are pulled apart between steps), and the size errors are measured against.
    size: f64,
    speed: f64,
    start_energy: f64,
    /// The first stage's rates at the step's start, and each cable's value there (`cable_values`).
    k1: Option<(Vec<f64>, Vec<f64>)>,
    cables: Vec<CableLog>,
    /// Per cable: let go since it was last clearly slack. A release found a little early (the tension is found to
    /// within a tolerance) lets the cable creep back to its length; until it has been clearly slack it is taken up
    /// again only a hundred times further past its length, so that it is not taken up and let go at one instant
    /// over and over.
    wary: Vec<bool>,
    /// A typical size of the forces (what tensions are measured against).
    force_size: f64,
    stats: Stats,
    passing: Passing,
}

/// The energy account's entries in the state after the bodies: input, dissipated, contact.
const BOOKS: usize = 3;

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

/// Where on [0, 1] the cubic with values `g0`, `g1` and slopes (per whole interval) `m0`, `m1` at the ends first
/// rises past `level`, if it does (from below at 0).
fn hermite_past(g0: f64, m0: f64, g1: f64, m1: f64, level: f64) -> Option<f64> {
    let at = |s: f64| (2.0 * s * s * s - 3.0 * s * s + 1.0) * g0 + (s * s * s - 2.0 * s * s + s) * m0 + (-2.0 * s * s * s + 3.0 * s * s) * g1 + (s * s * s - s * s) * m1;
    if g0 > level || !(g0.is_finite() && g1.is_finite() && m0.is_finite() && m1.is_finite()) {
        return None;
    }
    // where its slope is nothing: a s^2 + b s + c
    let (a, b, c) = (6.0 * g0 + 3.0 * m0 - 6.0 * g1 + 3.0 * m1, -6.0 * g0 - 4.0 * m0 + 6.0 * g1 - 2.0 * m1, m0);
    let mut turns = Vec::new();
    if a.abs() > 1e-300 {
        let d = b * b - 4.0 * a * c;
        if d >= 0.0 {
            turns.extend([(-b - d.sqrt()) / (2.0 * a), (-b + d.sqrt()) / (2.0 * a)]);
        }
    } else if b.abs() > 1e-300 {
        turns.push(-c / b);
    }
    turns.retain(|s| *s > 0.0 && *s < 1.0);
    turns.sort_by(f64::total_cmp);
    turns.push(1.0);
    let past = turns.into_iter().find(|&s| at(s) > level)?;
    let (mut lo, mut hi) = (0.0, past);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if at(mid) > level {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    Some(hi)
}

fn dot_all(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

fn v3(s: &[f64]) -> V3 {
    [s[0], s[1], s[2]]
}

/// The contact deflections at which a tyre at load `load` pushes `fx`, `fy` (along and across), on the rising part of
/// its curves; `None` past its grip.
fn holding(tyre: &Tyre, load: f64, fx: f64, fy: f64) -> Option<[f64; 2]> {
    if fx == 0.0 && fy == 0.0 {
        return Some([0.0; 2]);
    }
    let [sx, sy] = tyre.relaxation;
    let (px, py) = (tyre.along.peak(), tyre.across.peak());
    // at the peaks of both curves, in the direction asked for: the most the tyre holds that way
    let at = |s: f64, dir: [f64; 2]| tyre.slip_forces(load, s * dir[0] * px, s * dir[1] * py);
    // the direction in normalised slips that pushes along (fx, fy): by bisection on its angle
    let want = fy.atan2(fx);
    let angle = |th: f64| {
        let (a, b) = at(0.5, [th.cos(), th.sin()]);
        b.atan2(a)
    };
    let (mut lo, mut hi) = (want - 1.5, want + 1.5);
    let turn = |x: f64| (x + std::f64::consts::PI).rem_euclid(2.0 * std::f64::consts::PI) - std::f64::consts::PI;
    for _ in 0..100 {
        let mid = 0.5 * (lo + hi);
        if turn(angle(mid) - want) < 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let th = 0.5 * (lo + hi);
    let dir = [th.cos(), th.sin()];
    let size = |s: f64| {
        let (a, b) = at(s, dir);
        a.hypot(b)
    };
    let need = fx.hypot(fy);
    if size(1.0) < need {
        return None;
    }
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..100 {
        let mid = 0.5 * (lo + hi);
        if size(mid) < need {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let s = 0.5 * (lo + hi);
    Some([s * dir[0] * px * sx, s * dir[1] * py * sy])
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
        let cables = mech.cable_joints().into_iter().map(|joint| CableLog { joint, ..CableLog::default() }).collect();
        Motion {
            cables,
            mech,
            bodies,
            dampers: Vec::new(),
            loads: Vec::new(),
            gravity,
            drives: Vec::new(),
            wheels: Vec::new(),
            surface: Surface::Level(0.0),
            holds: Vec::new(),
            torques: Vec::new(),
            ranges: Vec::new(),
            velocities: vec![[[0.0; 3]; 2]; n],
            time: 0.0,
            input: 0.0,
            dissipated: 0.0,
            contact: 0.0,
            tolerance: 1e-6,
            longest: 1e-3,
            step: 1e-5,
            size: 1.0,
            speed: 0.0,
            start_energy: 0.0,
            k1: None,
            force_size: 0.0,
            wary: Vec::new(),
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

    /// A tyre on a wheel of `body` with centre `centre` and spin axis `axis` (world, as assembled; the axis to the
    /// left of the wheel's heading). Returns its number, or `None` if there is no such body.
    pub fn tyre(&mut self, body: usize, centre: V3, axis: V3, tyre: Tyre) -> Option<usize> {
        let p = self.mech.bodies.get(body)?;
        self.wheels.push(Wheel { body, centre: p.unrotate(sub(centre, p.pos)), axis: p.unrotate(unit(axis)), tyre, deflection: [0.0; 2] });
        self.ranges.push(TyreRange::default());
        Some(self.wheels.len() - 1)
    }

    /// The road the tyres run on (level at height 0 unless set).
    pub fn surface(&mut self, surface: Surface) {
        self.surface = surface;
    }

    /// Holds the speed of `body`'s centre along `direction` (world as assembled, turning with the body) to `profile`,
    /// by a force at the centre along that direction. Returns its number, or `None` if there is no such body.
    pub fn hold_speed(&mut self, body: usize, direction: V3, profile: Profile) -> Option<usize> {
        let p = self.mech.bodies.get(body)?;
        self.holds.push((body, p.unrotate(unit(direction)), profile));
        Some(self.holds.len() - 1)
    }

    /// A torque about hinge `joint`'s axis on its end `a`, minus it on `b`, following `profile` times `factor`.
    /// False if the joint is no hinge.
    pub fn torque(&mut self, joint: usize, profile: Profile, factor: f64) -> bool {
        let ok = matches!(self.mech.joints.get(joint), Some(Joint::Hinge { .. }));
        if ok {
            self.torques.push((joint, profile, factor));
        }
        ok
    }

    /// What each tyre went through so far.
    pub fn tyre_ranges(&self) -> &[TyreRange] {
        &self.ranges
    }

    /// The tyres now.
    pub fn patches(&self) -> Vec<Patch> {
        self.wheels
            .iter()
            .map(|w| {
                let Some(p) = self.mech.bodies.get(w.body) else { return Patch::default() };
                let c = add(p.pos, p.rotate(w.centre));
                let [v, om] = self.velocities[w.body];
                let v = add(v, cross(om, sub(c, self.centre(&self.mech, w.body))));
                patch(&w.tyre, &self.surface, c, p.rotate(w.axis), v, om, w.deflection)
            })
            .collect()
    }

    /// Each torque now: its value, the body pair, and the world axis.
    fn torques_now(&self, t: f64, inside: f64) -> Vec<(f64, Option<usize>, Option<usize>, V3)> {
        self.torques
            .iter()
            .map(|(j, p, f)| match self.mech.joints.get(*j) {
                Some(&Joint::Hinge { a, b, axis, .. }) => (f * p.at(t, inside).0, a.body, b.body, self.mech.direction(b.body, axis)),
                _ => (0.0, None, None, [0.0; 3]),
            })
            .collect()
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
        let mut y = Vec::with_capacity(self.bodies.len() * PER_BODY + BOOKS + 2 * self.wheels.len());
        for (i, p) in self.mech.bodies.iter().enumerate() {
            y.extend(self.centre(&self.mech, i));
            y.extend(p.rot);
            let [v, w] = self.velocities[i];
            y.extend(v);
            y.extend(w);
        }
        y.extend([self.input, self.dissipated, self.contact]);
        for w in &self.wheels {
            y.extend(w.deflection);
        }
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
        if let (Some(&input), Some(&lost), Some(&contact)) = (y.get(k), y.get(k + 1), y.get(k + 2)) {
            (self.input, self.dissipated, self.contact) = (input, lost, contact);
        }
        for (w, d) in self.wheels.iter_mut().zip(y.get(k + BOOKS..).unwrap_or(&[]).chunks(2)) {
            if let [u, v] = *d {
                w.deflection = [u, v];
            }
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
        // a speed held: the centre's velocity along the direction, which turns with the body
        for &(i, d, _) in &self.holds {
            if let Some(p) = mech.bodies.get(i) {
                let d = p.rotate(d);
                rows.push(Row { value: 0.0, grad: vec![(i, [d[0], d[1], d[2], 0.0, 0.0, 0.0])] });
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
        // the speeds held are the last rows
        let from = rows - self.holds.len().min(rows);
        for (k, (_, _, p)) in self.holds.iter().enumerate() {
            let (speed, rate, _) = p.at(t, inside);
            b[from + k] = speed;
            bb[from + k] = rate;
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

    /// Everything but the joints and inertia that acts on the bodies, and the power it moves.
    fn pushes(&self, t: f64, inside: f64) -> Pushing {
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
        let patches = self.patches();
        let deflecting: Vec<[f64; 2]> = patches.iter().map(|p| p.rates).collect();
        let (mut contact, mut searched) = (0.0, 0);
        for (k, (w, p)) in self.wheels.iter().zip(patches).enumerate() {
            searched += p.searched;
            if p.in_contact {
                lost += p.lost - p.deflecting;
                contact += p.deflecting;
                out.push(Push { body: w.body, at: p.at, force: p.force(), moment: [0.0; 3], from: Source::Tyre(k) });
            }
        }
        let mut input = 0.0;
        for (k, (torque, a, b, axis)) in self.torques_now(t, inside).into_iter().enumerate() {
            let spin = |i: Option<usize>| i.map_or([0.0; 3], |i| self.velocities[i][1]);
            input += torque * dot(sub(spin(a), spin(b)), axis);
            for (end, sign) in [(a, 1.0), (b, -1.0)] {
                if let Some(body) = end {
                    out.push(Push { body, at: self.centre(mech, body), force: [0.0; 3], moment: scale(axis, sign * torque), from: Source::Torque(k) });
                }
            }
        }
        Pushing { pushes: out, lost, contact, input, deflecting, searched }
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
        let pushing = self.pushes(t, inside);
        // each point of the road looked at: a few solves of the road's height there, three times over (the contact and
        // the rate its depth grows)
        self.mech.spend(300.0 * pushing.searched as f64)?;
        let mut f = vec![0.0; 6 * n];
        for p in &pushing.pushes {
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
        rate[n * PER_BODY] = power + pushing.input;
        rate[n * PER_BODY + 1] = pushing.lost;
        rate[n * PER_BODY + 2] = pushing.contact;
        for (k, r) in pushing.deflecting.iter().enumerate() {
            rate[n * PER_BODY + BOOKS + 2 * k] = r[0];
            rate[n * PER_BODY + BOOKS + 1 + 2 * k] = r[1];
        }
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

    /// What each cable went through so far, in joint order.
    pub fn cable_logs(&self) -> &[CableLog] {
        &self.cables
    }

    /// How fast a cable lengthens at the present velocities.
    fn cable_rate(&self, joint: usize) -> f64 {
        let Some(&Joint::Cable { cable, .. }) = self.mech.joints.get(joint) else { return 0.0 };
        self.mech.cable_path(cable).map_or(0.0, |(_, pulls)| pulls.iter().map(|&(a, g)| dot(g, self.point_speed(a))).sum())
    }

    /// Per cable (joint order): a taut one's tension (from `s`, the equations solved at the present state), a slack
    /// one's length past its own (negative: how slack it is).
    fn cable_values(&self, s: Option<&Solved>) -> Vec<f64> {
        self.cables
            .iter()
            .map(|c| match self.mech.cable_state(c.joint) {
                Some((_, _, true)) => s.and_then(|s| s.lambda.get(*s.first.get(c.joint)?)).map_or(0.0, |l| -l),
                Some((now, length, false)) => now - length,
                None => 0.0,
            })
            .collect()
    }

    fn any_taut(&self) -> bool {
        self.mech.cables_taut().contains(&true)
    }

    /// How far from its length a slack cable may be pulled before the step is cut to where it became taut.
    fn gap_tolerance(&self) -> f64 {
        1e-8 * self.size
    }

    /// How far below nothing a taut cable's tension may fall before the step is cut to where it went slack.
    fn tension_tolerance(&self) -> f64 {
        1e-7 * self.force_size
    }

    /// Per cable (joint order): how fast it lengthens at the present velocities.
    fn cable_rates(&self) -> Vec<f64> {
        self.cables.iter().map(|c| self.cable_rate(c.joint)).collect()
    }

    /// Takes the cable joints `which` taut now: the positions onto them, then the velocities with the least change of
    /// kinetic energy (an inelastic snap: the cable stops lengthening at once). The snap's impulse may only pull, on
    /// every cable: one it would have push (a cable already taut that the snap jerks slack, or one of `which` that the
    /// others hold back) is let go and the velocities found again from those before, and one let go that would then
    /// lengthen past its length is taken back (an active set). What the snap takes goes to `dissipated`, what the
    /// drives and speeds held put in through it to `input`. `Stretched` when the joints, drives and speeds held do
    /// not let the cables stop lengthening.
    fn snap(&mut self, which: &[usize], t: f64, inside: f64) -> Result<(), Error> {
        let stretched = Error::Stretched { joint: which[0] };
        let was: Vec<bool> = self.mech.cables_taut();
        // the positions are put onto the cables' lengths: what that changes of the potential energy (the cable is
        // found up to its tolerance past its length) goes with the snap's loss, so the account still closes
        let potential = self.energy().potential;
        for &j in which {
            self.mech.set_taut(j, true);
        }
        match self.mech.solve_near() {
            Err(Error::TooMuchWork) => return Err(Error::TooMuchWork),
            Err(_) => return Err(stretched),
            Ok(()) => {}
        }
        let m = self.metric();
        let l = m.length;
        let x0 = self.coordinates(l);
        let start = self.velocities.clone();
        let before = self.energy().kinetic;
        let inertias: Vec<M3> = (0..self.bodies.len()).map(|i| self.inertia_world(i)).collect();
        let speed = self.speed.max(x0.iter().fold(0.0, |w: f64, v| w.max(v.abs())));
        let rate = |r: &Row, x: &[f64]| r.grad.iter().map(|(i, g)| dot_all(g, &x[i * 6..i * 6 + 6])).sum::<f64>();
        let joints: Vec<usize> = self.cables.iter().map(|c| c.joint).collect();
        let (gaps, mut tried) = (self.gap_tolerance(), 0);
        let (impulse, rows, first) = loop {
            tried += 1;
            self.velocities = start.clone();
            self.project_velocities(t, inside)?;
            let x1 = self.coordinates(l);
            let (rows, first) = self.rows(&self.mech, &m);
            let change: Vec<f64> = x1.iter().zip(&x0).map(|(a, b)| a - b).collect();
            let pushed: Vec<f64> = self.mass_times(&inertias, l, &change).into_iter().map(|v| -v).collect();
            let impulse = self.mech.factor(&rows)?.forces(&pushed);
            let largest = impulse.iter().fold(0.0, |w: f64, v| w.max(v.abs()));
            // a taut cable's impulse above nothing pushes
            let pushing = joints
                .iter()
                .filter(|&&j| self.mech.cable_state(j).is_some_and(|c| c.2))
                .filter_map(|&j| Some((j, impulse[*first.get(j)?])))
                .filter(|c| c.1 > 1e-9 * largest)
                .max_by(|a, b| a.1.total_cmp(&b.1));
            // a slack cable at its length that the velocities now lengthen
            let lengthening = joints.iter().copied().find(|&j| self.mech.cable_state(j).is_some_and(|c| !c.2 && c.0 - c.1 >= -gaps) && self.cable_rate(j) > 1e-9 * speed);
            if tried > 2 * joints.len() + 2 {
                return Err(stretched);
            }
            match (pushing, lengthening) {
                (Some((j, _)), _) => self.mech.set_taut(j, false),
                (None, Some(j)) => self.mech.set_taut(j, true),
                (None, None) => break (impulse, rows, first),
            }
        };
        let x1 = self.coordinates(l);
        let (b, _) = self.targets(&m, &first, rows.len(), t, inside);
        if rows.iter().zip(&b).any(|(r, b)| (rate(r, &x1) - b).abs() > 1e-6 * speed) {
            return Err(stretched);
        }
        let now = self.mech.cables_taut();
        // the rows of cables taken taut here stopped lengthening: what their impulse did is the loss; the others
        // moved at the same rate before and after (nothing, or a drive's or held speed's rate) and did work
        let new: Vec<usize> = joints.iter().zip(&was).zip(&now).filter(|((_, w), n)| !**w && **n).filter_map(|((&j, _), _)| first.get(j).copied()).collect();
        let input: f64 = rows.iter().enumerate().filter(|(k, _)| !new.contains(k)).map(|(k, r)| impulse[k] * 0.5 * (rate(r, &x0) + rate(r, &x1))).sum();
        let after = self.energy();
        let lost = before + input - after.kinetic + potential - after.potential;
        self.input += input;
        self.dissipated += lost;
        let taken = new.len().max(1) as f64;
        for (c, (w, n)) in self.cables.iter_mut().zip(was.iter().zip(&now)) {
            if !w && *n {
                c.tightened += 1;
                c.snap_loss += lost / taken;
            }
            if *w && !n {
                c.slackened += 1;
            }
        }
        for (wary, (w, n)) in self.wary.iter_mut().zip(was.iter().zip(&now)) {
            if *w && !n {
                *wary = true;
            }
        }
        Ok(())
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
        potential += self.wheels.iter().zip(self.patches()).map(|(w, p)| p.stored(&w.tyre)).sum::<f64>();
        Energy { kinetic, potential, dissipated: self.dissipated, contact: self.contact, input: self.input }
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
            // each tyre as a spring along the road's normal where its rim meets the road, as stiff as the tyre, pushing
            // with the depth there, and its contact held where it stands along and across the road by the tyre's grip
            // at a standstill (the slip stiffness over the relaxation length, at the tyre's load); the wheels are held
            // from turning on their hinges (let go at the start), the torques at the start act: the vehicle settles on
            // gripping tyres, also on a slope, where it stands
            let weight: f64 = self.bodies.iter().map(|b| b.mass).sum::<f64>() * norm(self.gravity);
            let count = self.wheels.len();
            let mut guess = vec![weight / count.max(1) as f64; count];
            let joints = self.mech.joints.len();
            let locks = self.wheel_locks()?;
            let torques = self.torques_now(0.0, 0.0);
            // each pass from where the last one rested, so the springs are the tyres' where the wheels stand then; done
            // once the loads the springs carry are those the tyres push with there
            let mut held = self.mech.clone();
            let mut grips: Vec<Option<[usize; 3]>> = Vec::new();
            // where each contact stands, the grips' stretch taken off: from the first pass on, the grips hold it there
            // (the first pass takes the vehicle onto the road from where it was put; past it the grips are not let go)
            let mut stood: Vec<Option<V3>> = vec![None; count];
            let mut off = f64::INFINITY;
            for _ in 0..REST_PASSES {
                let last = held;
                held = self.mech.clone();
                held.bodies = last.bodies;
                held.joints = last.joints[..joints].to_vec();
                held.track();
                for &h in &locks {
                    held.turn(h);
                }
                for &(torque, a, b, axis) in &torques {
                    if torque != 0.0 && (a.is_some() || b.is_some()) {
                        held.torsion(a, b, axis, 0.0, -torque);
                    }
                }
                grips.clear();
                for (k, (w, &load)) in self.wheels.iter().zip(&guess).enumerate() {
                    let Some(p) = held.bodies.get(w.body) else { continue };
                    let (c, a) = (add(p.pos, p.rotate(w.centre)), p.rotate(w.axis));
                    let Some(m) = meeting(&w.tyre, &self.surface, c, a) else {
                        grips.push(None);
                        continue;
                    };
                    let n = m.normal;
                    let q = if m.depth > 0.0 { m.at } else { m.rim };
                    let normal = held.support(w.body, q, n, dot(n, q) + m.depth, w.tyre.stiffness);
                    let forward = unit(cross(a, n));
                    let lateral = cross(n, forward);
                    let grip = |curve: &crate::tyre::Curve, sigma: f64| curve.b * curve.c * curve.mu * load.max(0.0) / sigma;
                    let at = stood[k].unwrap_or(q);
                    let along = held.support(w.body, q, forward, dot(forward, at), grip(&w.tyre.along, w.tyre.relaxation[0]));
                    let across = held.support(w.body, q, lateral, dot(lateral, at), grip(&w.tyre.across, w.tyre.relaxation[1]));
                    grips.push(Some([normal, along, across]));
                }
                held.settle_cables(&loads)?;
                if stood.iter().all(Option::is_none) {
                    for (k, (w, g)) in self.wheels.iter().zip(&grips).enumerate() {
                        let Some(g) = g else { continue };
                        let p = &held.bodies[w.body];
                        let (c, a) = (add(p.pos, p.rotate(w.centre)), p.rotate(w.axis));
                        let Some(m) = meeting(&w.tyre, &self.surface, c, a) else { continue };
                        let q = if m.depth > 0.0 { m.at } else { m.rim };
                        let forward = unit(cross(a, m.normal));
                        let lateral = cross(m.normal, forward);
                        let stretch = |e: usize| match held.elements.get(e) {
                            Some(&crate::elastic::Element::Support { rate, .. }) if rate > 0.0 => held.element_force(e) / rate,
                            _ => 0.0,
                        };
                        stood[k] = Some(add(q, add(scale(forward, stretch(g[1])), scale(lateral, stretch(g[2])))));
                    }
                }
                let carried: Vec<f64> = grips.iter().map(|g| g.map_or(0.0, |g| held.element_force(g[0]).max(0.0))).collect();
                // what the tyres push with where the wheels now stand
                let pushing: Vec<f64> = self
                    .wheels
                    .iter()
                    .map(|w| {
                        let p = &held.bodies[w.body];
                        meeting(&w.tyre, &self.surface, add(p.pos, p.rotate(w.centre)), p.rotate(w.axis)).map_or(0.0, |m| w.tyre.stiffness * m.depth.max(0.0))
                    })
                    .collect();
                off = (0..count).fold(0.0, |o: f64, k| o.max((carried[k] - guess[k]).abs()).max((carried[k] - pushing[k]).abs()));
                guess = carried;
                if off <= 1e-9 * weight.max(f64::MIN_POSITIVE) {
                    break;
                }
            }
            // the contacts' deflections that hold what the grips hold (a tyre that cannot is said first: then the
            // passes need not settle)
            for (k, g) in grips.iter().enumerate() {
                let Some(g) = g else { continue };
                let (fx, fy) = (held.element_force(g[1]), held.element_force(g[2]));
                let w = &mut self.wheels[k];
                w.deflection = holding(&w.tyre, guess[k], fx, fy).ok_or(Error::Slides { tyre: k })?;
            }
            // no resting position where the tyres meet the road as they were taken to: refused
            if off > 1e-6 * weight {
                return Err(Error::NoEquilibrium { unbalanced: off });
            }
            self.mech.bodies = held.bodies;
            self.mech.joints = held.joints[..joints].to_vec();
            self.mech.track();
        }
        self.time = 0.0;
        let m = self.mech.metric();
        let reach = self.bodies.iter().zip(&m.about).fold(0.0, |w: f64, (b, &about)| w.max(norm(sub(b.centre, about))));
        self.size = m.length.max(m.span).max(reach);
        // from here the motion takes slack cables up itself; a cable as long as its length is taut unless the starting
        // velocities shorten it
        self.mech.loose_cables = true;
        self.mech.tighten()?;
        let quick = self.velocities.iter().fold(self.size / duration.max(f64::MIN_POSITIVE), |f, [v, w]| f.max(norm(*v)).max(self.size * norm(*w)));
        for j in self.mech.cable_joints() {
            if self.mech.cable_state(j).is_some_and(|c| c.2) && self.cable_rate(j) < -1e-9 * quick {
                self.mech.set_taut(j, false);
            }
        }
        let given = self.velocities.clone();
        let at_start = self.project_velocities(0.0, 0.0)?;
        let size = self.size;
        self.stats.start_change = given.iter().zip(&self.velocities).zip(&self.bodies).enumerate().fold((0.0, 0), |worst, (i, ((g, now), b))| {
            let turns = b.inertia[0][0] + b.inertia[1][1] + b.inertia[2][2] > 0.0;
            let spin = if turns { size * norm(sub(g[1], now[1])) } else { 0.0 };
            let change = if b.mass > 0.0 { norm(sub(g[0], now[0])).max(spin) } else { spin };
            if change > worst.0 { (change, i) } else { worst }
        });
        let fastest = given.iter().fold(size / duration.max(f64::MIN_POSITIVE), |f, [v, w]| f.max(norm(*v)).max(size * norm(*w)));
        let (change, body) = self.stats.start_change;
        // with nothing moving given and no speed held at the start, the drives' starting rates alone set the
        // velocities (those of least kinetic energy): nothing given is contradicted
        let still = given.iter().all(|[v, w]| norm(*v) == 0.0 && norm(*w) == 0.0) && self.holds.iter().all(|(_, _, p)| p.at(0.0, 0.0).0 == 0.0);
        if change > 1e-3 * fastest && !still {
            return Err(Error::StartVelocity { body, change });
        }
        self.speed = self.size / duration.max(f64::MIN_POSITIVE);
        self.note_speed();
        // a taut cable that would have to push at the start is slack (the one that would push most first)
        let kinetic = self.energy().kinetic;
        self.force_size = self.pushes(0.0, 0.0).pushes.iter().map(|p| norm(p.force)).sum::<f64>() + 2.0 * kinetic / self.size;
        self.wary = vec![false; self.cables.len()];
        let mut rank = at_start.0;
        for _ in 0..self.cables.len() {
            if !self.any_taut() {
                break;
            }
            let y = self.state();
            let (_, s) = self.derivative(0.0, &y, 0.0)?;
            let values = self.cable_values(Some(&s));
            self.force_size = values.iter().zip(&self.cables).filter(|(_, c)| self.mech.cable_state(c.joint).is_some_and(|c| c.2)).fold(self.force_size, |f, (v, _)| f.max(v.abs()));
            let tol = self.tension_tolerance();
            let pushing = values.iter().zip(&self.cables).filter(|(v, c)| self.mech.cable_state(c.joint).is_some_and(|c| c.2) && **v < -tol).min_by(|a, b| a.0.total_cmp(b.0)).map(|(_, c)| c.joint);
            let Some(j) = pushing else { break };
            self.mech.set_taut(j, false);
            if let Some(i) = self.cables.iter().position(|c| c.joint == j) {
                self.wary[i] = true;
            }
            rank = 0;
        }
        self.force_size = self.force_size.max(f64::MIN_POSITIVE);
        self.passing = Passing { rank, last: [at_start.1; 2], passed: false, low: false, step: 1.0 };
        self.note_tyres();
        self.start_energy = self.energy().total();
        Ok(())
    }

    /// The hinges to hold while a vehicle settles: each wheel's hinge (about its tyre's axis) that its joints still
    /// leave free to turn once the hinges before it are held (a wheel geared to one already held is not held again, so
    /// nothing is held twice).
    fn wheel_locks(&self) -> Result<Vec<usize>, Error> {
        let mut probe = self.mech.clone();
        let mut locks = Vec::new();
        for w in &self.wheels {
            let Some(p) = self.mech.bodies.get(w.body) else { continue };
            let axis = p.rotate(w.axis);
            let Some(h) = self.mech.joints.iter().position(|j| match *j {
                Joint::Hinge { a, b, axis: on_b, .. } => (a.body == Some(w.body) || b.body == Some(w.body)) && norm(cross(self.mech.direction(b.body, on_b), axis)) < 1e-6,
                _ => false,
            }) else {
                continue;
            };
            let Some(&Joint::Hinge { a, b, .. }) = self.mech.joints.get(h) else { continue };
            let (_, free, _) = probe.analyse(&[])?;
            let spin = |v: &crate::Velocity, body: Option<usize>| body.and_then(|i| v.get(i)).map_or([0.0; 3], |u| [u[3], u[4], u[5]]);
            let turns = free.iter().any(|v| dot(sub(spin(v, a.body), spin(v, b.body)), axis).abs() > 1e-12);
            if turns {
                probe.turn(h);
                locks.push(h);
            }
        }
        Ok(locks)
    }

    /// What the tyres go through now, into their ranges.
    fn note_tyres(&mut self) {
        let patches = self.patches();
        for (r, p) in self.ranges.iter_mut().zip(patches) {
            if p.in_contact {
                r.loads = if r.touched { [r.loads[0].min(p.load), r.loads[1].max(p.load)] } else { [p.load; 2] };
                r.touched = true;
                r.slip_angle = r.slip_angle.max(p.slip_angle.abs());
                r.slip_ratio = r.slip_ratio.max(p.slip_ratio.abs());
                r.outside = r.outside.or(p.outside);
            } else if r.touched {
                r.left_road = true;
            }
        }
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
        // the contacts' deflections, of their relaxation lengths
        let o = self.bodies.len() * PER_BODY + BOOKS;
        for (k, w) in self.wheels.iter().enumerate() {
            for j in 0..2 {
                let p = e(o + 2 * k + j).abs() / (tol * w.tyre.relaxation[j]);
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
        let rates0 = if self.cables.is_empty() { Vec::new() } else { self.cable_rates() };
        let segments = self.mech.cable_segments();
        let (k1, at_start) = match self.k1.take() {
            Some(k) => k,
            None => {
                let (r, s) = self.derivative(t, &y0, inside)?;
                let v = self.cable_values(Some(&s));
                (r, v)
            }
        };
        let mut k = vec![k1];
        let mut y = y0.clone();
        // each cable's value at the stages: a cable taut or slack only between the step's ends is seen there
        let mut stages: Vec<(f64, Vec<f64>)> = Vec::new();
        for s in 1..7 {
            y = y0.clone();
            for (j, kj) in k.iter().enumerate() {
                let a = h * A[s][j];
                if a != 0.0 {
                    y.iter_mut().zip(kj).for_each(|(y, k)| *y += a * k);
                }
            }
            let (r, solved) = self.derivative(t + C[s] * h, &y, inside)?;
            if !self.cables.is_empty() {
                stages.push((C[s], self.cable_values(Some(&solved))));
            }
            k.push(r);
        }
        let err = self.error(&k, h);
        let reject = |me: &mut Motion, k: Vec<Vec<f64>>, shrink: f64| {
            me.put(&y0, t, inside);
            me.k1 = k.into_iter().next().map(|k| (k, at_start.clone()));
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
            Err(Error::ThroughPulley { joint }) => {
                self.put(&y0, t, inside);
                return Err(Error::ThroughPulley { joint });
            }
            Err(_) => {
                if let Some(joint) = self.mech.through_pulley(&segments) {
                    self.put(&y0, t, inside);
                    return Err(Error::ThroughPulley { joint });
                }
                reject(self, k, 0.25);
                return Ok(false);
            }
            Ok(()) => {}
        }
        // a point of a cable that reached the next point, or went through it: shorter steps up to it, then refused
        if let Some(joint) = self.mech.through_pulley(&segments) {
            self.put(&y0, t, inside);
            return Err(Error::ThroughPulley { joint });
        }
        let conditioning = self.project_velocities(t + h, inside)?;
        // a slack cable pulled past its length, or a taut one whose tension fell below nothing, inside the step: the
        // step is cut to where that happened (by the secant), or, where it happened at the start, the cable is taken
        // up or let go there and the step taken again
        if !self.cables.is_empty() {
            let solved = if self.any_taut() {
                let y = self.state();
                Some(self.derivative(t + h, &y, inside)?.1)
            } else {
                None
            };
            let at_end = self.cable_values(solved.as_ref());
            let rates1 = self.cable_rates();
            let (gaps, pulls) = (self.gap_tolerance(), self.tension_tolerance());
            let (mut cut, mut release, mut take) = (1.0_f64, Vec::new(), Vec::new());
            for (i, c) in self.cables.iter().enumerate() {
                let (v0, v1) = (at_start[i], at_end[i]);
                let taut = self.mech.cable_state(c.joint).is_some_and(|c| c.2);
                if taut {
                    self.force_size = self.force_size.max(v1.abs());
                }
                // the event's measure over the step, rising past `level` at the event: a slack cable's gap, a taut
                // one's tension with its sign turned
                let sign = if taut { -1.0 } else { 1.0 };
                let past = if taut {
                    pulls
                } else if self.wary.get(i).copied().unwrap_or(false) {
                    100.0 * gaps
                } else {
                    gaps
                };
                let mut series = vec![(0.0, sign * v0)];
                series.extend(stages.iter().map(|(cs, v)| (*cs, sign * v[i])));
                series.push((1.0, sign * v1));
                // the earliest part of the step at which it happened: by the secant over the first span (between the
                // start, the stages and the end) that rises past it, and for a slack cable where the cubic through its
                // gap and its rate at the two ends first passes it
                let mut at: Option<f64> = None;
                let mut sooner = |f: f64| at = Some(at.map_or(f, |a: f64| a.min(f)));
                let heading = if taut { series[1].1 >= series[0].1 } else { rates0[i] >= 0.0 };
                // already past its tolerance at the start (a taut cable pushing, a slack one stretched): now,
                // whichever way it heads
                let beyond = sign * v0 > past;
                if beyond {
                    sooner(0.0);
                }
                // seen where it rises past the tolerance; placed where it rises past nothing (its length, no
                // tension), or past where it started when it starts there heading back, so the step is cut to the
                // event itself and not a tolerance beyond it
                let aim = series[0].1.max(0.0);
                if series.iter().any(|p| p.1 > past) {
                    if let Some(k) = (1..series.len()).find(|&k| series[k - 1].1 <= aim && series[k].1 > aim) {
                        let ((c0, s0), (c1, s1)) = (series[k - 1], series[k]);
                        sooner(c0 + (c1 - c0) * (aim - s0) / (s1 - s0));
                    }
                }
                if !taut && hermite_past(v0, rates0[i] * h, v1, rates1[i] * h, past).is_some() {
                    if let Some(f) = hermite_past(v0, rates0[i] * h, v1, rates1[i] * h, aim) {
                        sooner(f);
                    }
                }
                let Some(f) = at else { continue };
                // at the start already (within its tolerance) and heading past it there: switched now. Heading back
                // at the start (a slack cable shortening, a taut one's tension rising), it goes past only later in
                // the step: the step is cut to there, else a switch now is undone by the snap or the release at once
                if beyond || (sign * v0 >= -past && heading) {
                    if taut {
                        release.push(c.joint);
                    } else {
                        take.push(c.joint);
                    }
                } else {
                    cut = cut.min(f.min(0.95));
                }
            }
            if !release.is_empty() || !take.is_empty() {
                self.put(&y0, t, inside);
                self.stats.rejected += 1;
                self.k1 = None;
                self.step = h;
                for &j in &release {
                    self.mech.set_taut(j, false);
                    if let Some(i) = self.cables.iter().position(|c| c.joint == j) {
                        self.cables[i].slackened += 1;
                        if let Some(w) = self.wary.get_mut(i) {
                            *w = true;
                        }
                    }
                }
                if !take.is_empty() {
                    self.snap(&take, t, inside)?;
                }
                // an equation gained or lost here is no singular point
                self.passing.rank = 0;
                return Ok(false);
            }
            if cut < 1.0 {
                reject(self, k, cut.clamp(1e-3, 0.95));
                return Ok(false);
            }
            for (i, &v1) in at_end.iter().enumerate() {
                let slack = self.cables.get(i).is_some_and(|c| self.mech.cable_state(c.joint).is_some_and(|c| !c.2));
                if slack && v1 < -100.0 * gaps {
                    self.wary[i] = false;
                }
            }
        }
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
        self.note_tyres();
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
        let mut pushes = self.pushes(t, t).pushes;
        let from = s.lambda.len() - self.holds.len().min(s.lambda.len());
        let speeds: Vec<f64> = (0..self.holds.len()).map(|k| s.lambda.get(from + k).copied().unwrap_or(0.0)).collect();
        for (k, (&(i, d, _), &force)) in self.holds.iter().zip(&speeds).enumerate() {
            if let Some(p) = self.mech.bodies.get(i) {
                pushes.push(Push { body: i, at: self.centre(&self.mech, i), force: scale(p.rotate(d), force), moment: [0.0; 3], from: Source::Speed(k) });
            }
        }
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
            tyres: self.patches(),
            speeds,
            torques: self.torques_now(t, t).into_iter().map(|x| x.0).collect(),
        })
    }
}

