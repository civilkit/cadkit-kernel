//! Rigid-body mechanisms with exact constraints: assemble bodies and joints at a known position, drive a
//! coordinate to a new value and solve for the poses, then read the forces the joints carry under static loads.
//! Lengths and forces are in whatever units the caller uses (CivilKit: mm and N). `Motion` moves the mechanism over
//! time under its masses (see `dynamics`). No contact yet. A cable (`cable`) runs through points on bodies or the
//! ground and only pulls: while taut it holds its length, while slack it holds nothing.

mod dynamics;
mod tyre;
mod elastic;
mod linear;
pub use dynamics::{is_physical, principal_moments, CableLog, Energy, Mass, Motion, Profile, Push, Snapshot, Source, Stats, TyreRange};
pub use tyre::{patch, Curve, Outside, Patch, Surface, Tyre};
pub use elastic::Stop;
use elastic::Element;
use linear::Factor;
use std::cell::Cell;
use std::rc::Rc;

pub type V3 = [f64; 3];

pub fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
pub fn scale(a: V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
pub fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}
fn unit(a: V3) -> V3 {
    let n = norm(a);
    if n > 0.0 {
        scale(a, 1.0 / n)
    } else {
        [0.0, 0.0, 1.0]
    }
}

/// Two unit directions square to the unit `n` and to each other.
fn square_to(n: V3) -> [V3; 2] {
    let other = if n[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    let t = unit(cross(n, other));
    [t, cross(n, t)]
}

/// Position of a body's origin and its rotation as a quaternion (w, x, y, z).
#[derive(Clone, Copy, Debug)]
pub struct Pose {
    pub pos: V3,
    pub rot: [f64; 4],
}

impl Pose {
    pub fn rotate(&self, v: V3) -> V3 {
        let [w, x, y, z] = self.rot;
        let u = [x, y, z];
        let t = scale(cross(u, v), 2.0);
        add(add(v, scale(t, w)), cross(u, t))
    }
    fn unrotate(&self, v: V3) -> V3 {
        let [w, x, y, z] = self.rot;
        Pose { pos: self.pos, rot: [w, -x, -y, -z] }.rotate(v)
    }
    /// Turns by the rotation vector `dr` (world axes) about the world point `about`, then moves by `dp`.
    fn step(&mut self, dp: V3, dr: V3, about: V3) {
        let angle = norm(dr);
        if angle == 0.0 {
            self.pos = add(self.pos, dp);
            return;
        }
        let s = (angle / 2.0).sin() / angle;
        let (aw, a) = ((angle / 2.0).cos(), scale(dr, s));
        let [w, x, y, z] = self.rot;
        let b = [x, y, z];
        let v = add(add(scale(b, aw), scale(a, w)), cross(a, b));
        let q = [aw * w - dot(a, b), v[0], v[1], v[2]];
        let n = q.iter().map(|c| c * c).sum::<f64>().sqrt();
        self.rot = q.map(|c| c / n);
        let turn = Pose { pos: [0.0; 3], rot: [aw, a[0], a[1], a[2]] };
        self.pos = add(add(about, turn.rotate(sub(self.pos, about))), dp);
    }
}

/// How two gear wheels are coupled.
#[derive(Clone, Copy, Debug)]
enum Mesh {
    /// Teeth meeting at `at` (held by the carrier) at these radii; `sense` -1 when the wheels turn opposite ways.
    Teeth { at: Anchor, radius: [f64; 2], sense: f64 },
    /// Only the angles are tied (belt, chain): the second wheel's is this times the first's.
    Ratio(f64),
}

/// A point fixed to a body, or to the ground (`body: None`).
#[derive(Clone, Copy, Debug)]
pub struct Anchor {
    pub body: Option<usize>,
    pub local: V3,
}

#[derive(Clone, Copy, Debug)]
enum Joint {
    Ball { a: Anchor, b: Anchor },
    Link { a: Anchor, b: Anchor, len: f64 },
    /// Ball joint plus two directions on `a` kept square to the axis on `b`. `zero` (on `b`) is where `square[0]`
    /// was at assembly; `turned` is the angle from it, counted through whole turns.
    Hinge { a: Anchor, b: Anchor, square: [V3; 2], axis: V3, zero: V3, turned: f64 },
    Drive { at: Anchor, dir: V3, value: f64 },
    /// `a` slides on `b`: a frame (two directions square to the axis, then the axis) fixed in each body as
    /// assembled; the two stay parallel and `a`'s point stays on `b`'s line.
    Slider { a: Anchor, b: Anchor, on_a: [V3; 3], on_b: [V3; 3] },
    /// Cardan joint: ball joint plus the cross, whose pin fixed in `a` stays square to the pin fixed in `b`.
    Universal { a: Anchor, b: Anchor, pin_a: V3, pin_b: V3 },
    /// Holds a hinge's angle at `value` radians.
    Turn { hinge: usize, value: f64 },
    /// Two hinges with the same carrier (their end `b`) whose wheels (ends `a`) turn together; `on_wheels` is where
    /// the teeth met at assembly.
    Gear { hinges: [usize; 2], mesh: Mesh, on_wheels: [Option<Anchor>; 2] },
    /// A pinion (a hinge's wheel) driving a rack (a slider's end `a`) on the same carrier; the teeth meet at `at`,
    /// held by the carrier, and `sense` is -1 when a forward turn drives the rack backwards.
    Rack { pinion: usize, slider: usize, at: Anchor, radius: f64, sense: f64, on_wheels: [Option<Anchor>; 2] },
    /// A cable through the points `cables[cable]` (point pulleys, no wheel radius). While `taut` its length along the
    /// points is held at `length` (one equation, the same tension all along); while slack it holds nothing.
    Cable { cable: usize, length: f64, taut: bool },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Error {
    /// The joints cannot all be met; `residual` is the worst miss.
    Unsolved { residual: f64 },
    /// The mechanism would move under these loads; `unbalanced` is the worst force or moment left over.
    NotHeld { unbalanced: f64 },
    /// The limit set by `limit_work` ran out.
    TooMuchWork,
    /// No resting position was found for the springs and loads; `unbalanced` as in `NotHeld`.
    NoEquilibrium { unbalanced: f64 },
    /// In a motion over time: something pushes along a motion the joints leave free that has no mass or inertia
    /// behind it (`body` moves most in it).
    NoInertia { body: usize },
    /// In a motion over time: the error control asked for a step shorter than the run allows, at `time`.
    StepTooSmall { time: f64 },
    /// In a motion over time: the starting velocities do not meet the joints, drives and held speeds; body `body`
    /// (one with mass) would have to change by `change` (its centre's speed, or its spin times the size).
    StartVelocity { body: usize, change: f64 },
    /// At rest: tyre `tyre` would have to hold more than its grip (on too steep a slope).
    Slides { tyre: usize },
    /// Cable joint `joint` would have to stretch: what pulls it longer is held by drives or other joints.
    Stretched { joint: usize },
    /// Which cables are taut at rest under springs could not be settled (they kept changing).
    CablesUndecided,
    /// A point of cable joint `joint` reached the next point along it (a weight pulled into its pulley) or passed
    /// through it: a point pulley cannot be followed there.
    ThroughPulley { joint: usize },
}

/// A segment of a cable shorter than this part of the cable's length counts as one that has closed up.
const CABLE_CLOSED: f64 = 1e-6;

/// A cable this close to its length (relative) counts as at it.
const CABLE_SLACK: f64 = 1e-9;

/// A force at a world point and a pure moment (couple) that joint `joint` puts on body `body`.
#[derive(Clone, Copy, Debug)]
pub struct Wrench {
    pub joint: usize,
    pub body: usize,
    pub at: V3,
    pub force: V3,
    pub moment: V3,
}

/// The velocity (of the body's origin, and angular) of every body.
pub type Velocity = Vec<[f64; 6]>;

/// The coordinates the equations are solved in: for each body the move of a reference point among its joints and
/// its turn times `length`, so that nothing depends on where the body origins are or on the units.
struct Metric {
    /// Reference point of each body, in the body's axes.
    about: Vec<V3>,
    /// A typical lever arm.
    length: f64,
    /// How far the joint points spread from their middle.
    span: f64,
    /// The largest coordinate of any joint point, which limits how closely it can be placed.
    far: f64,
}

/// One scalar equation: its value (a length) and its gradient for each body it touches.
#[derive(Clone)]
struct Row {
    value: f64,
    grad: Vec<(usize, [f64; 6])>,
}

#[derive(Clone, Debug, Default)]
pub struct Mechanism {
    pub bodies: Vec<Pose>,
    joints: Vec<Joint>,
    /// Arithmetic left, shared with copies; none set is no limit.
    work: Option<Rc<Cell<f64>>>,
    elements: Vec<Element>,
    /// The conditioning at the last correction the latest `solve` made, if it made one.
    seen: Option<(usize, f64)>,
    /// The points of each cable.
    cables: Vec<Vec<Anchor>>,
    /// Whether a solve leaves a slack cable alone when the bodies pull it longer than its length (a motion over time,
    /// which takes it up itself); otherwise the cable is taken taut there.
    pub(crate) loose_cables: bool,
}

impl Mechanism {
    pub fn new() -> Self {
        Self::default()
    }

    /// Stops solving with `TooMuchWork` once about this many floating point operations have been spent.
    pub fn limit_work(&mut self, operations: f64) {
        self.work = Some(Rc::new(Cell::new(operations)));
    }

    /// Spends from `other`'s limit from now on (and so do copies made after).
    pub fn charge_to(&mut self, other: &Mechanism) {
        self.work.clone_from(&other.work);
    }

    fn spend(&self, operations: f64) -> Result<(), Error> {
        let Some(left) = &self.work else { return Ok(()) };
        left.set(left.get() - operations);
        if left.get() < 0.0 {
            return Err(Error::TooMuchWork);
        }
        Ok(())
    }

    fn joint_points(&self) -> impl Iterator<Item = Anchor> + '_ {
        self.joints.iter().flat_map(|j| match *j {
            Joint::Ball { a, b } | Joint::Hinge { a, b, .. } | Joint::Link { a, b, .. } | Joint::Slider { a, b, .. } | Joint::Universal { a, b, .. } => [Some(a), Some(b)],
            Joint::Drive { at, .. } => [Some(at), None],
            Joint::Turn { .. } => [None, None],
            Joint::Gear { mesh: Mesh::Teeth { at, .. }, .. } => [Some(at), None],
            Joint::Gear { .. } => [None, None],
            Joint::Rack { at, .. } => [Some(at), None],
            Joint::Cable { .. } => [None, None],
        })
        .chain(self.joints.iter().filter_map(|j| match j {
            Joint::Gear { on_wheels, .. } | Joint::Rack { on_wheels, .. } => Some(*on_wheels),
            _ => None,
        }).flatten())
        .flatten()
        .chain(self.elements.iter().flat_map(|e| match *e {
            Element::Strut { a, b, .. } => [Some(a), Some(b)],
            Element::Torsion { .. } => [None, None],
            Element::Support { at, .. } => [Some(at), None],
        })
        .flatten())
        .chain(self.cables.iter().flatten().copied())
    }

    fn metric(&self) -> Metric {
        let mut about = vec![([0.0; 3], 0.0); self.bodies.len()];
        let (mut middle, mut count, mut far) = ([0.0; 3], 0.0, 0.0_f64);
        for a in self.joint_points() {
            if let Some((sum, n)) = a.body.and_then(|i| about.get_mut(i)) {
                *sum = add(*sum, a.local);
                *n += 1.0;
            }
            let w = self.point(a);
            far = w.iter().fold(far, |f, v| f.max(v.abs()));
            middle = add(middle, w);
            count += 1.0;
        }
        let about: Vec<V3> = about.into_iter().map(|(sum, n)| if n > 0.0 { scale(sum, 1.0 / n) } else { sum }).collect();
        let arm = self.joint_points().filter_map(|a| Some(norm(sub(a.local, *about.get(a.body?)?)))).fold(0.0, f64::max);
        // points that coincide differ by rounding once a body has turned: that is no lever arm
        let least = 1e-9 * far.max(1.0);
        let middle = scale(middle, 1.0 / f64::max(count, 1.0));
        let span = self.joint_points().map(|a| norm(sub(self.point(a), middle))).fold(0.0, f64::max);
        let length = if arm > least { arm } else { span };
        Metric { about, length: if length > least { length } else { 1.0 }, span, far }
    }

    /// The arm from body `i`'s reference point to a point fixed in it, in world axes.
    fn arm(&self, m: &Metric, i: usize, local: V3) -> Option<V3> {
        Some(self.bodies.get(i)?.rotate(sub(local, *m.about.get(i)?)))
    }

    fn factor(&self, rows: &[Row]) -> Result<Factor, Error> {
        let (n, k) = (self.bodies.len() * 6, rows.len());
        // two QRs and the pivot search come to about four multiplies per entry of J per unit of rank
        self.spend((4 * n * k * n.min(k) + 100 * (n + k)) as f64)?;
        let dense = rows
            .iter()
            .map(|r| {
                let mut v = vec![0.0; n];
                for (i, g) in &r.grad {
                    (0..6).for_each(|c| v[i * 6 + c] += g[c]);
                }
                v
            })
            .collect();
        Ok(Factor::new(dense, n))
    }

    /// A typical lever arm of the mechanism.
    pub fn length_scale(&self) -> f64 {
        self.metric().length
    }

    /// Body velocities of coordinates `u`.
    fn velocity_of(&self, m: &Metric, u: &[f64]) -> Velocity {
        u.chunks(6)
            .enumerate()
            .map(|(i, u)| {
                let w = scale([u[3], u[4], u[5]], 1.0 / m.length);
                // the origin's arm from the reference point is that of the point at the body's zero
                let arm = self.arm(m, i, [0.0; 3]).unwrap_or_default();
                let v = add([u[0], u[1], u[2]], cross(w, arm));
                [v[0], v[1], v[2], w[0], w[1], w[2]]
            })
            .collect()
    }

    /// Velocity of the point an anchor holds.
    pub fn point_velocity(&self, v: &Velocity, a: Anchor) -> V3 {
        match a.body.and_then(|i| Some((v.get(i)?, self.bodies.get(i)?))) {
            Some((v, p)) => add([v[0], v[1], v[2]], cross([v[3], v[4], v[5]], p.rotate(a.local))),
            None => [0.0; 3],
        }
    }

    /// Whether any of the `motions` moves this point.
    pub fn point_is_free(&self, motions: &[Velocity], a: Anchor) -> bool {
        motions.iter().any(|v| norm(self.point_velocity(v, a)) > 1e-6)
    }

    /// Whether any of the `motions` turns direction `d` (unit, world) of body `i`.
    pub fn direction_is_free(&self, motions: &[Velocity], i: usize, d: V3) -> bool {
        let length = self.metric().length;
        motions.iter().any(|v| v.get(i).is_some_and(|v| norm(cross([v[3], v[4], v[5]], d)) * length > 1e-6))
    }

    /// Whether any of the `motions` moves or turns body `i`.
    pub fn body_is_free(&self, motions: &[Velocity], i: usize) -> bool {
        let m = self.metric();
        let Some(&about) = m.about.get(i) else { return false };
        motions.iter().any(|v| v.get(i).is_some_and(|w| norm([w[3], w[4], w[5]]) * m.length > 1e-6 || norm(self.point_velocity(v, Anchor { body: Some(i), local: about })) > 1e-6))
    }

    /// A body whose origin starts at `origin`, not rotated.
    pub fn body(&mut self, origin: V3) -> usize {
        self.bodies.push(Pose { pos: origin, rot: [1.0, 0.0, 0.0, 0.0] });
        self.bodies.len() - 1
    }

    /// The point of `body` that is at `world` now.
    pub fn anchor(&self, body: Option<usize>, world: V3) -> Anchor {
        match body.and_then(|i| self.bodies.get(i)) {
            Some(p) => Anchor { body, local: p.unrotate(sub(world, p.pos)) },
            None => Anchor { body: None, local: world },
        }
    }

    pub fn point(&self, a: Anchor) -> V3 {
        match a.body.and_then(|i| self.bodies.get(i)) {
            Some(p) => add(p.pos, p.rotate(a.local)),
            None => a.local,
        }
    }

    /// A world direction in `body`'s axes.
    fn local(&self, body: Option<usize>, d: V3) -> V3 {
        body.and_then(|i| self.bodies.get(i)).map_or(d, |p| p.unrotate(d))
    }

    fn direction(&self, body: Option<usize>, local: V3) -> V3 {
        body.and_then(|i| self.bodies.get(i)).map_or(local, |p| p.rotate(local))
    }

    /// Each `add` method returns the joint's number, used to read its force.
    pub fn ball(&mut self, a: Option<usize>, b: Option<usize>, at: V3) -> usize {
        let j = Joint::Ball { a: self.anchor(a, at), b: self.anchor(b, at) };
        self.push(j)
    }

    /// A rod with a ball joint at each end, its length taken from the two points now.
    pub fn link(&mut self, a: Option<usize>, pa: V3, b: Option<usize>, pb: V3) -> usize {
        let j = Joint::Link { a: self.anchor(a, pa), b: self.anchor(b, pb), len: norm(sub(pa, pb)) };
        self.push(j)
    }

    pub fn hinge(&mut self, a: Option<usize>, b: Option<usize>, at: V3, axis: V3) -> usize {
        let n = unit(axis);
        let across = square_to(n);
        let zero = self.local(b, across[0]);
        let square = across.map(|d| self.local(a, d));
        let axis = self.local(b, n);
        let j = Joint::Hinge { a: self.anchor(a, at), b: self.anchor(b, at), square, axis, zero, turned: 0.0 };
        self.push(j)
    }

    /// The angle in radians that a hinge's `a` has turned against `b` about the axis since assembly, counted on
    /// through whole turns.
    pub fn angle(&self, joint: usize) -> f64 {
        match self.joints.get(joint) {
            Some(Joint::Hinge { turned, .. }) => *turned,
            _ => 0.0,
        }
    }

    /// Holds hinge `hinge` at its present angle; change it with `set_drive` (radians). `None` when that joint is
    /// not a hinge.
    pub fn turn(&mut self, hinge: usize) -> Option<usize> {
        let Some(&Joint::Hinge { turned, .. }) = self.joints.get(hinge) else { return None };
        Some(self.push(Joint::Turn { hinge, value: turned }))
    }

    /// A hinge's two ends and its axis (in `b`'s axes).
    fn axle(&self, joint: usize) -> Option<(Anchor, Anchor, V3)> {
        match self.joints.get(joint) {
            Some(&Joint::Hinge { a, b, axis, .. }) => Some((a, b, axis)),
            _ => None,
        }
    }

    /// For teeth at the world point `at` on the wheel of a hinge: its radius and the direction the wheel's point
    /// there moves in (unit) when the hinge angle grows.
    fn pitch(&self, hinge: usize, at: V3) -> Option<(f64, V3)> {
        let (_, b, axis) = self.axle(hinge)?;
        let n = self.direction(b.body, axis);
        let out = sub(at, self.point(b));
        let out = sub(out, scale(n, dot(out, n)));
        let radius = norm(out);
        (radius > 1e-6).then(|| (radius, unit(cross(n, out))))
    }

    /// Two hinges a gear can couple: different wheels on one carrier.
    fn pair_of(&self, first: usize, second: usize) -> Option<[(Anchor, Anchor); 2]> {
        let ((a, b, _), (c, d, _)) = (self.axle(first)?, self.axle(second)?);
        (first != second && b.body == d.body && a.body != c.body).then_some([(a, b), (c, d)])
    }

    /// Gears whose teeth meet at `at`, coupling the wheels of two hinges on one carrier. The ratio follows from
    /// the two radii. `None` when the hinges do not share a carrier or the teeth there do not move along one line.
    pub fn gear(&mut self, first: usize, second: usize, at: V3) -> Option<usize> {
        let [(a, b), (c, _)] = self.pair_of(first, second)?;
        let ((r, t), (q, u)) = (self.pitch(first, at)?, self.pitch(second, at)?);
        let along = dot(t, u);
        if along.abs() < 1.0 - 1e-6 {
            return None;
        }
        let mesh = Mesh::Teeth { at: self.anchor(b.body, at), radius: [r, q], sense: along.signum() };
        let on_wheels = [a, c].map(|w| Some(self.anchor(w.body, at)));
        Some(self.push(Joint::Gear { hinges: [first, second], mesh, on_wheels }))
    }

    /// Ties the angle of the second hinge to `ratio` times that of the first (hinges on one carrier).
    pub fn coupled(&mut self, first: usize, second: usize, ratio: f64) -> Option<usize> {
        self.pair_of(first, second)?;
        Some(self.push(Joint::Gear { hinges: [first, second], mesh: Mesh::Ratio(ratio), on_wheels: [None; 2] }))
    }

    /// A rack (slider) and pinion (hinge) with teeth meeting at `at`. `None` when they do not share a carrier or
    /// the pinion's teeth there do not move along the slider.
    pub fn rack(&mut self, pinion: usize, slider: usize, at: V3) -> Option<usize> {
        let (wheel, carrier, _) = self.axle(pinion)?;
        let Some(&Joint::Slider { a, b, on_b, .. }) = self.joints.get(slider) else { return None };
        let (radius, t) = self.pitch(pinion, at)?;
        let along = dot(t, self.direction(b.body, on_b[2]));
        if b.body != carrier.body || a.body == wheel.body || along.abs() < 1.0 - 1e-6 {
            return None;
        }
        let on_wheels = [a, wheel].map(|w| Some(self.anchor(w.body, at)));
        let at = self.anchor(carrier.body, at);
        Some(self.push(Joint::Rack { pinion, slider, at, radius, sense: along.signum(), on_wheels }))
    }

    /// The second wheel's angle per angle of the first, for a gear.
    pub fn gear_ratio(&self, joint: usize) -> f64 {
        match self.joints.get(joint) {
            Some(&Joint::Gear { mesh: Mesh::Teeth { radius, sense, .. }, .. }) => sense * radius[0] / radius[1],
            Some(&Joint::Gear { mesh: Mesh::Ratio(r), .. }) => r,
            _ => 0.0,
        }
    }

    /// Carries every hinge angle on from where it was; a move is always less than half a turn.
    fn track(&mut self) {
        for i in 0..self.joints.len() {
            let Some(&Joint::Hinge { a, b, square, axis, zero, turned }) = self.joints.get(i) else { continue };
            let (t, z, n) = (self.direction(a.body, square[0]), self.direction(b.body, zero), self.direction(b.body, axis));
            let change = dot(cross(z, t), n).atan2(dot(z, t)) - turned;
            let full = std::f64::consts::TAU;
            if let Some(Joint::Hinge { turned, .. }) = self.joints.get_mut(i) {
                *turned += change - full * (change / full).round();
            }
        }
    }

    /// Cardan joint at `at`; the two pins of its cross, square to each other, are each fixed in one end.
    pub fn universal(&mut self, a: Option<usize>, b: Option<usize>, at: V3, pin_a: V3, pin_b: V3) -> usize {
        let j = Joint::Universal { a: self.anchor(a, at), b: self.anchor(b, at), pin_a: self.local(a, unit(pin_a)), pin_b: self.local(b, unit(pin_b)) };
        self.push(j)
    }

    /// `a` slides along `axis` on `b` without turning against it.
    pub fn slider(&mut self, a: Option<usize>, b: Option<usize>, at: V3, axis: V3) -> usize {
        let n = unit(axis);
        let [s, t] = square_to(n);
        let frame = [s, t, n];
        let j = Joint::Slider { a: self.anchor(a, at), b: self.anchor(b, at), on_a: frame.map(|d| self.local(a, d)), on_b: frame.map(|d| self.local(b, d)) };
        self.push(j)
    }

    /// How far a slider's `a` has moved along its axis since assembly.
    pub fn travel(&self, joint: usize) -> f64 {
        match self.joints.get(joint) {
            Some(&Joint::Slider { a, b, on_b, .. }) => dot(sub(self.point(a), self.point(b)), self.direction(b.body, on_b[2])),
            _ => 0.0,
        }
    }

    /// Holds the coordinate of a body point along `dir` at its present value; change it with `set_drive`.
    pub fn drive(&mut self, body: usize, at: V3, dir: V3) -> usize {
        let dir = unit(dir);
        let j = Joint::Drive { at: self.anchor(Some(body), at), dir, value: dot(at, dir) };
        self.push(j)
    }

    /// The present target of a drive (radians for one on a hinge angle).
    pub fn drive_value(&self, joint: usize) -> Option<f64> {
        match self.joints.get(joint) {
            Some(Joint::Drive { value, .. } | Joint::Turn { value, .. }) => Some(*value),
            _ => None,
        }
    }

    pub fn set_drive(&mut self, joint: usize, to: f64) {
        if let Some(Joint::Drive { value, .. } | Joint::Turn { value, .. }) = self.joints.get_mut(joint) {
            *value = to;
        }
    }

    /// Moves a drive's target on by the length `by` (for a hinge angle, by that arc at one lever arm).
    pub fn nudge_drive(&mut self, joint: usize, by: f64) {
        let length = self.length_scale();
        match self.joints.get_mut(joint) {
            Some(Joint::Drive { value, .. }) => *value += by,
            Some(Joint::Turn { value, .. }) => *value += by / length,
            _ => {}
        }
    }

    /// Moves the ground end of a link (the inner end of a tie rod on a steering rack); the length stays.
    pub fn move_ground_end(&mut self, joint: usize, to: V3) {
        if let Some(Joint::Link { a, b, .. }) = self.joints.get_mut(joint) {
            for end in [a, b] {
                if end.body.is_none() {
                    end.local = to;
                }
            }
        }
    }

    /// A cable through `points` in order (a body, or `None` for the ground, and the world point now), each a point
    /// pulley: no wheel radius, no friction, the same tension all along. Its length is `length`, or the length along
    /// the points now; it starts taut when it is that long (to a billionth), slack when longer. `None` with fewer than
    /// two points, no point on a body, an unknown body, two points in a row at the same place, or a length shorter than
    /// the path now.
    pub fn cable(&mut self, points: &[(Option<usize>, V3)], length: Option<f64>) -> Option<usize> {
        let n = self.bodies.len();
        if points.len() < 2 || points.iter().all(|p| p.0.is_none()) || points.iter().any(|p| p.0.is_some_and(|i| i >= n)) {
            return None;
        }
        let path: f64 = points.windows(2).map(|w| norm(sub(w[1].1, w[0].1))).sum();
        if !path.is_finite() || points.windows(2).any(|w| norm(sub(w[1].1, w[0].1)) <= 1e-9 * path) {
            return None;
        }
        let length = length.unwrap_or(path);
        if !(length >= path * (1.0 - CABLE_SLACK)) || !length.is_finite() {
            return None;
        }
        let length = length.max(path);
        let anchors = points.iter().map(|&(b, w)| self.anchor(b, w)).collect();
        self.cables.push(anchors);
        let taut = length <= path * (1.0 + CABLE_SLACK);
        Some(self.push(Joint::Cable { cable: self.cables.len() - 1, length, taut }))
    }

    /// A cable's length along its points now, and per point the direction in which moving that point lengthens the
    /// cable at unit rate (the unit along the segment before it minus the unit along the one after): the cable pulls
    /// each point the opposite way with its tension. The length is not a number where two points in a row meet.
    fn cable_path(&self, cable: usize) -> Option<(f64, Vec<(Anchor, V3)>)> {
        let points = self.cables.get(cable)?;
        let at: Vec<V3> = points.iter().map(|&a| self.point(a)).collect();
        let mut total = 0.0;
        let mut units = Vec::with_capacity(at.len());
        for w in at.windows(2) {
            let d = sub(w[1], w[0]);
            let l = norm(d);
            total += if l > 0.0 { l } else { f64::NAN };
            units.push(if l > 0.0 { scale(d, 1.0 / l) } else { [0.0; 3] });
        }
        let pulls = (0..points.len())
            .map(|k| {
                let before = if k > 0 { units[k - 1] } else { [0.0; 3] };
                (points[k], sub(before, units.get(k).copied().unwrap_or([0.0; 3])))
            })
            .collect();
        Some((total, pulls))
    }

    /// A cable's length along its points now, its own length, and whether it is taut; `None` for other joints.
    pub fn cable_state(&self, joint: usize) -> Option<(f64, f64, bool)> {
        let Some(&Joint::Cable { cable, length, taut }) = self.joints.get(joint) else { return None };
        Some((self.cable_path(cable)?.0, length, taut))
    }

    /// How many points a cable joint runs through (0 for other joints).
    pub fn cable_points(&self, joint: usize) -> usize {
        match self.joints.get(joint) {
            Some(&Joint::Cable { cable, .. }) => self.cables.get(cable).map_or(0, Vec::len),
            _ => 0,
        }
    }

    /// The cable joints.
    pub fn cable_joints(&self) -> Vec<usize> {
        (0..self.joints.len()).filter(|&j| matches!(self.joints[j], Joint::Cable { .. })).collect()
    }

    pub(crate) fn set_taut(&mut self, joint: usize, to: bool) {
        if let Some(Joint::Cable { taut, .. }) = self.joints.get_mut(joint) {
            *taut = to;
        }
    }

    /// Which cables are taut, in joint order.
    pub fn cables_taut(&self) -> Vec<bool> {
        self.joints.iter().filter_map(|j| if let Joint::Cable { taut, .. } = *j { Some(taut) } else { None }).collect()
    }

    /// How far a cable may be from its length and still count as at it: a billionth of it (or of the mechanism),
    /// and what rounding leaves of the coordinates.
    fn cable_tolerance(&self, length: f64) -> f64 {
        let m = self.metric();
        CABLE_SLACK * length.max(m.length) + 64.0 * f64::EPSILON * m.far
    }

    /// Arithmetic for looking at every cable's path once.
    fn spend_on_cables(&self) -> Result<(), Error> {
        self.spend(100.0 * (self.cables.iter().map(Vec::len).sum::<usize>() + self.joints.len()) as f64)
    }

    /// Takes taut every slack cable that the bodies pull longer than its length; whether any was.
    fn take_up(&mut self) -> Result<bool, Error> {
        if self.cables.is_empty() {
            return Ok(false);
        }
        self.spend_on_cables()?;
        let mut any = false;
        for j in self.cable_joints() {
            if let Some((now, length, false)) = self.cable_state(j) {
                if now - length > self.cable_tolerance(length) {
                    self.set_taut(j, true);
                    any = true;
                }
            }
        }
        Ok(any)
    }

    /// Every cable as long as its length taut, every shorter one slack: what the geometry alone allows.
    pub fn tighten(&mut self) -> Result<(), Error> {
        if self.cables.is_empty() {
            return Ok(());
        }
        self.spend_on_cables()?;
        for j in self.cable_joints() {
            if let Some((now, length, _)) = self.cable_state(j) {
                let tol = self.cable_tolerance(length);
                self.set_taut(j, now - length >= -tol);
            }
        }
        Ok(())
    }

    /// Per cable, every segment (from a point to the next) now.
    pub(crate) fn cable_segments(&self) -> Vec<(usize, f64, Vec<V3>)> {
        self.cable_joints()
            .into_iter()
            .filter_map(|j| {
                let Some(&Joint::Cable { cable, length, .. }) = self.joints.get(j) else { return None };
                let at: Vec<V3> = self.cables.get(cable)?.iter().map(|&a| self.point(a)).collect();
                Some((j, length, at.windows(2).map(|w| sub(w[1], w[0])).collect()))
            })
            .collect()
    }

    /// A cable one of whose points has reached the next one now (a segment closed up to a millionth of the cable), or
    /// went through it since `before`: the segment turned back, and on the way straight from where it was to where
    /// it is it passes within a tenth of its length of nothing (a segment that only swung round does not).
    pub(crate) fn through_pulley(&self, before: &[(usize, f64, Vec<V3>)]) -> Option<usize> {
        if before.is_empty() {
            return None;
        }
        let now = self.cable_segments();
        now.iter()
            .zip(before)
            .find(|((_, length, n), (_, _, b))| {
                n.iter().zip(b).any(|(&d1, &d0)| {
                    if norm(d1) <= CABLE_CLOSED * length {
                        return true;
                    }
                    if dot(d1, d0) >= 0.0 {
                        return false;
                    }
                    let e = sub(d1, d0);
                    let s = (-dot(d0, e) / dot(e, e).max(f64::MIN_POSITIVE)).clamp(0.0, 1.0);
                    norm(add(d0, scale(e, s))) < 0.1 * norm(d0).max(norm(d1))
                })
            })
            .map(|((j, _, _), _)| *j)
    }

    /// Decides which cables pull under `loads` in this position. Every cable as long as its length may pull; the
    /// tensions are the least squares (Lawson and Hanson's active set for unknowns that may not go below nothing):
    /// starting from no cable, the cable that would take most off what is left over is added, and where that has a
    /// cable push, the forces are moved back towards the last ones until it carries nothing and it is let go. A cable
    /// can come back. The cables that end up carrying the loads are taut, the rest slack. Where the loads are not held
    /// by any pulling set, the taut ones are those of the set that comes nearest (the mechanism moves).
    pub fn slacken(&mut self, loads: &[(Anchor, V3)]) -> Result<(), Error> {
        self.tighten()?;
        let m = self.metric();
        let (rows, first) = self.rows(&m);
        let cables: Vec<(usize, usize)> = self.cable_joints().into_iter().filter(|&j| self.cable_state(j).is_some_and(|c| c.2)).filter_map(|j| Some((j, *first.get(j)?))).collect();
        if cables.is_empty() {
            return Ok(());
        }
        let (q, size) = self.applied(&m, loads);
        let tol = 1e-9 * size;
        let n = rows.len();
        let is_cable = |k: usize| cables.iter().any(|c| c.1 == k);
        let mut held: Vec<bool> = (0..n).map(|k| !is_cable(k)).collect();
        // the least forces on the rows held, nothing on the others
        let solve = |held: &[bool]| -> Result<Vec<f64>, Error> {
            let idx: Vec<usize> = (0..n).filter(|&k| held[k]).collect();
            let sub: Vec<Row> = idx.iter().map(|&k| rows[k].clone()).collect();
            let l = self.factor(&sub)?.forces(&q);
            let mut full = vec![0.0; n];
            idx.iter().zip(l).for_each(|(&k, v)| full[k] = v);
            Ok(full)
        };
        let left = |lambda: &[f64]| {
            let mut r = q.clone();
            for (row, &l) in rows.iter().zip(lambda) {
                for (i, g) in &row.grad {
                    (0..6).for_each(|c| r[i * 6 + c] += g[c] * l);
                }
            }
            r
        };
        let along = |k: usize, r: &[f64]| rows[k].grad.iter().map(|(i, g)| (0..6).map(|c| g[c] * r[i * 6 + c]).sum::<f64>()).sum::<f64>();
        let mut x = solve(&held)?;
        let mut refused: Vec<usize> = Vec::new();
        for _ in 0..4 * cables.len() + 4 {
            let r = left(&x);
            // a tension (minus the row's force) taking off what is left over: the row's gradient along it
            let best = cables.iter().filter(|c| !held[c.1] && !refused.contains(&c.1)).map(|c| (c.1, along(c.1, &r))).filter(|c| c.1 > tol).max_by(|a, b| a.1.total_cmp(&b.1));
            let Some((added, _)) = best else { break };
            held[added] = true;
            for _ in 0..cables.len() + 1 {
                let z = solve(&held)?;
                // a cable row's force above nothing pushes
                let pushing: Vec<usize> = cables.iter().map(|c| c.1).filter(|&k| held[k] && z[k] > tol).collect();
                if pushing.is_empty() {
                    x = z;
                    break;
                }
                let step = pushing.iter().map(|&k| (-x[k]).max(0.0) / (z[k] - x[k])).fold(1.0, f64::min);
                x.iter_mut().zip(&z).for_each(|(x, z)| *x += step * (z - *x));
                for &(_, k) in &cables {
                    if held[k] && x[k] > -tol {
                        held[k] = false;
                        x[k] = 0.0;
                    }
                }
            }
            if !held[added] {
                // rounding would only add and drop it again
                refused.push(added);
            } else {
                refused.clear();
            }
        }
        for &(j, k) in &cables {
            self.set_taut(j, held[k]);
        }
        Ok(())
    }

    /// `settle`, then `slacken`, again until the cables that pull no longer change (a spring that pushes a cable
    /// slack moves on once it is let go; one that pulls a slack cable longer is held once it is taut).
    pub fn settle_cables(&mut self, loads: &[(Anchor, V3)]) -> Result<(), Error> {
        if self.cables.is_empty() {
            return self.settle(loads);
        }
        for _ in 0..8 {
            let before = self.cables_taut();
            self.settle(loads)?;
            self.spend_on_cables()?;
            self.slacken(loads)?;
            if self.cables_taut() == before {
                return Ok(());
            }
        }
        Err(Error::CablesUndecided)
    }

    /// After a solve that failed: a cable that would have to stretch for the joints and drives to be met (the
    /// solve meets them with every cable let go, and this one is then longer than its length).
    pub fn stretched_cable(&self) -> Option<usize> {
        let cables = self.cable_joints();
        if cables.is_empty() {
            return None;
        }
        let mut free = self.clone();
        free.loose_cables = true;
        cables.iter().for_each(|&j| free.set_taut(j, false));
        free.solve().ok()?;
        cables.into_iter().find(|&j| free.cable_state(j).is_some_and(|(now, length, _)| now - length > free.cable_tolerance(length)))
    }

    fn push(&mut self, j: Joint) -> usize {
        self.joints.push(j);
        self.joints.len() - 1
    }

    /// Gradient of "how far point `a` moves along `n`".
    fn along(&self, s: &Metric, a: Anchor, n: V3) -> Option<(usize, [f64; 6])> {
        let i = a.body?;
        let r = self.arm(s, i, a.local)?;
        let m = scale(cross(r, n), 1.0 / s.length);
        Some((i, [n[0], n[1], n[2], m[0], m[1], m[2]]))
    }

    /// Gradient of how far the point of `body` that is at the world point `w` moves along `n`.
    fn along_at(&self, s: &Metric, body: Option<usize>, w: V3, n: V3) -> Option<(usize, [f64; 6])> {
        self.along(s, self.anchor(body, w), n)
    }

    /// The gradient of `value` as the turn of `a` against `b` about `m`.
    fn turning(a: Option<usize>, b: Option<usize>, m: V3) -> Vec<(usize, [f64; 6])> {
        let mut grad = Vec::new();
        if let Some(i) = a {
            grad.push((i, [0.0, 0.0, 0.0, m[0], m[1], m[2]]));
        }
        if let Some(i) = b {
            grad.push((i, [0.0, 0.0, 0.0, -m[0], -m[1], -m[2]]));
        }
        grad
    }

    /// Value and gradient of "`t` (fixed in `a`) is square to `n` (fixed in `b`)".
    fn square(&self, s: &Metric, a: Option<usize>, t: V3, b: Option<usize>, n: V3) -> Row {
        let (t, n) = (self.direction(a, t), self.direction(b, n));
        Row { value: s.length * dot(t, n), grad: Self::turning(a, b, cross(t, n)) }
    }

    fn pair(&self, s: &Metric, a: Anchor, b: Anchor, n: V3, value: f64) -> Row {
        let grad = [self.along(s, a, n), self.along(s, b, scale(n, -1.0))].into_iter().flatten().collect();
        Row { value, grad }
    }

    fn rows(&self, s: &Metric) -> (Vec<Row>, Vec<usize>) {
        let mut rows = Vec::new();
        let mut first = Vec::new();
        for j in &self.joints {
            first.push(rows.len());
            match *j {
                Joint::Ball { a, b } | Joint::Hinge { a, b, .. } | Joint::Universal { a, b, .. } => {
                    let d = sub(self.point(a), self.point(b));
                    for k in 0..3 {
                        let mut n = [0.0; 3];
                        n[k] = 1.0;
                        rows.push(self.pair(s, a, b, n, d[k]));
                    }
                }
                Joint::Link { a, b, len } => {
                    let d = sub(self.point(a), self.point(b));
                    rows.push(self.pair(s, a, b, unit(d), norm(d) - len));
                }
                Joint::Slider { a, b, on_a, on_b } => {
                    let at = self.point(a);
                    let d = sub(at, self.point(b));
                    for t in [on_b[0], on_b[1]] {
                        let t = self.direction(b.body, t);
                        // the line turns with `b`: the same as holding against the point of `b` now at `a`'s point
                        let grad = [self.along(s, a, t), self.along_at(s, b.body, at, scale(t, -1.0))].into_iter().flatten().collect();
                        rows.push(Row { value: dot(d, t), grad });
                    }
                    rows.extend([(0, 1), (1, 2), (2, 0)].map(|(i, k)| self.square(s, a.body, on_a[i], b.body, on_b[k])));
                }
                Joint::Turn { .. } | Joint::Gear { .. } | Joint::Rack { .. } => {}
                Joint::Cable { cable, length, taut } => {
                    if taut {
                        if let Some((now, pulls)) = self.cable_path(cable) {
                            let grad = pulls.into_iter().filter_map(|(a, g)| self.along(s, a, g)).collect();
                            rows.push(Row { value: now - length, grad });
                        }
                    }
                }
                Joint::Drive { at, dir, value } => {
                    let grad = self.along(s, at, dir).into_iter().collect();
                    rows.push(Row { value: dot(self.point(at), dir) - value, grad });
                }
            }
            if let Joint::Gear { hinges, mesh, .. } = *j {
                if let (Some((a, b, n)), Some((c, d, o))) = (self.axle(hinges[0]), self.axle(hinges[1])) {
                    let (first, second) = (self.angle(hinges[0]), self.angle(hinges[1]));
                    rows.push(match mesh {
                        Mesh::Teeth { at, radius, sense } => {
                            // the wheels' points at the teeth move together; the carrier's motion cancels
                            let w = self.point(at);
                            let t = self.pitch(hinges[0], w).map_or([0.0; 3], |p| p.1);
                            let grad = [self.along_at(s, c.body, w, t), self.along_at(s, a.body, w, scale(t, -1.0))];
                            Row { value: sense * radius[1] * second - radius[0] * first, grad: grad.into_iter().flatten().collect() }
                        }
                        Mesh::Ratio(ratio) => {
                            let mut grad = Self::turning(c.body, d.body, self.direction(d.body, o));
                            grad.extend(Self::turning(a.body, b.body, scale(self.direction(b.body, n), -ratio)));
                            Row { value: s.length * (second - ratio * first), grad }
                        }
                    });
                }
            }
            if let Joint::Rack { pinion, slider, at, radius, sense, .. } = *j {
                if let (Some((wheel, _, _)), Some(&Joint::Slider { a, b, on_b, .. })) = (self.axle(pinion), self.joints.get(slider)) {
                    let (w, n) = (self.point(at), self.direction(b.body, on_b[2]));
                    let grad = [self.along_at(s, a.body, w, n), self.along_at(s, wheel.body, w, scale(n, -1.0))];
                    rows.push(Row { value: self.travel(slider) - sense * radius * self.angle(pinion), grad: grad.into_iter().flatten().collect() });
                }
            }
            if let Joint::Turn { hinge, value } = *j {
                if let Some(&Joint::Hinge { a, b, axis, turned, .. }) = self.joints.get(hinge) {
                    let grad = Self::turning(a.body, b.body, self.direction(b.body, axis));
                    rows.push(Row { value: s.length * (turned - value), grad });
                }
            }
            if let Joint::Universal { a, b, pin_a, pin_b } = *j {
                rows.push(self.square(s, a.body, pin_a, b.body, pin_b));
            }
            if let Joint::Hinge { a, b, square, axis, .. } = *j {
                rows.extend(square.map(|t| self.square(s, a.body, t, b.body, axis)));
            }
        }
        (rows, first)
    }

    /// What the joints put on the bodies, on each joint's end `a` (also when that is the ground), and the one
    /// number a single-equation joint carries (tension, effort, tooth force or torque).
    #[allow(clippy::type_complexity)]
    fn wrenches(&self, m: &Metric, lambda: &[f64], first: &[usize]) -> (Vec<Wrench>, Vec<(V3, V3)>, Vec<f64>) {
        let mut out = Vec::new();
        let mut on_a = Vec::new();
        let mut numbers = Vec::new();
        for (joint, (j, &r)) in self.joints.iter().zip(first).enumerate() {
            let l = |k: usize| lambda.get(r + k).copied().unwrap_or(0.0);
            // the couple from rows that keep `t` on `a` square to `n` on `b`
            let couple = |a: Option<usize>, t: V3, b: Option<usize>, n: V3, k: usize| scale(cross(self.direction(a, t), self.direction(b, n)), m.length * l(k));
            if let Joint::Gear { hinges, mesh, .. } = *j {
                let number = match (mesh, self.axle(hinges[0]), self.axle(hinges[1])) {
                    (Mesh::Teeth { at, .. }, Some((a, _, _)), Some((c, _, _))) => {
                        let w = self.point(at);
                        let force = scale(self.pitch(hinges[0], w).map_or([0.0; 3], |p| p.1), -l(0));
                        for (wheel, sign) in [(a.body, 1.0), (c.body, -1.0)] {
                            if let Some(body) = wheel {
                                out.push(Wrench { joint, body, at: w, force: scale(force, sign), moment: [0.0; 3] });
                            }
                        }
                        -l(0)
                    }
                    (Mesh::Ratio(ratio), Some((a, b, n)), Some((c, d, o))) => {
                        let torque = m.length * l(0);
                        let on = [(c, scale(self.direction(d.body, o), torque)), (d, scale(self.direction(d.body, o), -torque)),
                            (a, scale(self.direction(b.body, n), -ratio * torque)), (b, scale(self.direction(b.body, n), ratio * torque))];
                        for (end, moment) in on {
                            if let Some(body) = end.body {
                                out.push(Wrench { joint, body, at: self.point(end), force: [0.0; 3], moment });
                            }
                        }
                        torque
                    }
                    _ => 0.0,
                };
                on_a.push(([0.0; 3], [0.0; 3]));
                numbers.push(number);
                continue;
            }
            if let Joint::Rack { pinion, slider, at, .. } = *j {
                if let (Some((wheel, _, _)), Some(&Joint::Slider { a, b, on_b, .. })) = (self.axle(pinion), self.joints.get(slider)) {
                    let force = scale(self.direction(b.body, on_b[2]), l(0));
                    for (end, sign) in [(a.body, 1.0), (wheel.body, -1.0)] {
                        if let Some(body) = end {
                            out.push(Wrench { joint, body, at: self.point(at), force: scale(force, sign), moment: [0.0; 3] });
                        }
                    }
                }
                on_a.push(([0.0; 3], [0.0; 3]));
                numbers.push(l(0));
                continue;
            }
            if let Joint::Cable { cable, taut, .. } = *j {
                if let (true, Some((_, pulls))) = (taut, self.cable_path(cable)) {
                    // the tension -l(0) pulls each point along both its segments
                    for (a, g) in pulls {
                        if let Some(body) = a.body {
                            out.push(Wrench { joint, body, at: self.point(a), force: scale(g, l(0)), moment: [0.0; 3] });
                        }
                    }
                }
                on_a.push(([0.0; 3], [0.0; 3]));
                numbers.push(if taut { -l(0) } else { 0.0 });
                continue;
            }
            // the force and moment on the first end; the second end gets the opposite, at the same point
            let (ends, force, moment) = match *j {
                Joint::Ball { a, b } => ([Some(a), Some(b)], [l(0), l(1), l(2)], [0.0; 3]),
                Joint::Hinge { a, b, square, axis, .. } => {
                    let moment = add(couple(a.body, square[0], b.body, axis, 3), couple(a.body, square[1], b.body, axis, 4));
                    ([Some(a), Some(b)], [l(0), l(1), l(2)], moment)
                }
                Joint::Universal { a, b, pin_a, pin_b } => ([Some(a), Some(b)], [l(0), l(1), l(2)], couple(a.body, pin_a, b.body, pin_b, 3)),
                Joint::Gear { .. } | Joint::Rack { .. } | Joint::Cable { .. } => ([None, None], [0.0; 3], [0.0; 3]),
                Joint::Turn { hinge, .. } => match self.joints.get(hinge) {
                    Some(&Joint::Hinge { a, b, axis, .. }) => ([Some(a), Some(b)], [0.0; 3], scale(self.direction(b.body, axis), m.length * l(0))),
                    _ => ([None, None], [0.0; 3], [0.0; 3]),
                },
                Joint::Link { a, b, .. } => ([Some(a), Some(b)], scale(unit(sub(self.point(a), self.point(b))), l(0)), [0.0; 3]),
                Joint::Drive { at, dir, .. } => ([Some(at), None], scale(dir, l(0)), [0.0; 3]),
                Joint::Slider { a, b, on_a, on_b } => {
                    let force = add(scale(self.direction(b.body, on_b[0]), l(0)), scale(self.direction(b.body, on_b[1]), l(1)));
                    let moment = [(0, 1), (1, 2), (2, 0)].into_iter().enumerate().fold([0.0; 3], |sum, (k, (i, o))| add(sum, couple(a.body, on_a[i], b.body, on_b[o], 2 + k)));
                    // both ends take it at `a`'s point, which is where the rows hold `b`
                    let at = self.point(a);
                    ([Some(a), Some(self.anchor(b.body, at))], force, moment)
                }
            };
            on_a.push((force, moment));
            numbers.push(match j {
                Joint::Link { .. } => -l(0),
                Joint::Drive { .. } => l(0),
                Joint::Turn { .. } => m.length * l(0),
                _ => 0.0,
            });
            for (end, sign) in ends.into_iter().zip([1.0, -1.0]) {
                if let Some((a, body)) = end.and_then(|a| Some((a, a.body?))) {
                    out.push(Wrench { joint, body, at: self.point(a), force: scale(force, sign), moment: scale(moment, sign) });
                }
            }
        }
        (out, on_a, numbers)
    }

    /// How far the joint equations are from losing one, as the last `solve` saw them (`None` if nothing moved): their rank, and the smallest
    /// pivot over the largest, near 0 at a dead centre or where two ways of moving cross.
    pub fn seen(&self) -> Option<(usize, f64)> {
        self.seen
    }

    /// The furthest any body is from where it is in `other` (same bodies and joints): the angle between them in
    /// radians, or the move of its joints' middle over the mechanism's size.
    pub fn distance_from(&self, other: &Mechanism) -> f64 {
        let m = self.metric();
        let size = m.span.max(m.length);
        self.bodies
            .iter()
            .zip(&other.bodies)
            .zip(&m.about)
            .map(|((p, q), &about)| {
                let along: f64 = p.rot.iter().zip(&q.rot).map(|(a, b)| a * b).sum();
                let turn = 2.0 * along.abs().min(1.0).acos();
                let moved = norm(sub(add(p.pos, p.rotate(about)), add(q.pos, q.rotate(about))));
                turn.max(moved / size)
            })
            .fold(0.0, f64::max)
    }

    /// Moves the bodies until every joint is met (Newton, smallest motion). Poses are left as they were when it
    /// fails.
    pub fn solve(&mut self) -> Result<(), Error> {
        self.newton(false)
    }

    /// `solve`, but while the miss falls fast the matrix of an earlier step serves (chord steps, no new
    /// factorisation): for corrections from close by where nothing looks at the conditioning on the way.
    pub(crate) fn solve_near(&mut self) -> Result<(), Error> {
        self.newton(true)
    }

    /// Taut cables are held at their lengths first, so a weight hanging on one follows it; where the joints and drives
    /// cannot be met that way (a drive pushes a point towards its pulley) every cable is let go and only those then
    /// pulled past their lengths are taken taut: a cable only ever holds a length from above.
    fn newton(&mut self, chord: bool) -> Result<(), Error> {
        let first = self.newton_once(chord);
        if self.loose_cables || !matches!(first, Err(Error::Unsolved { .. })) || !self.cables_taut().contains(&true) {
            return first;
        }
        let joints = self.joints.clone();
        self.cable_joints().into_iter().for_each(|j| self.set_taut(j, false));
        match self.newton_once(chord) {
            Ok(()) => Ok(()),
            Err(Error::TooMuchWork) => Err(Error::TooMuchWork),
            Err(_) => {
                self.joints = joints;
                first
            }
        }
    }

    fn newton_once(&mut self, chord: bool) -> Result<(), Error> {
        let before = (self.bodies.clone(), self.joints.clone());
        let segments = self.cable_segments();
        let mut worst = f64::INFINITY;
        let mut failed = None;
        let mut kept: Option<Factor> = None;
        self.seen = None;
        for _ in 0..60 {
            let m = self.metric();
            let (rows, _) = self.rows(&m);
            // as close as the size of the model and of its coordinates allow
            let close = 1e-12 * m.length + 32.0 * f64::EPSILON * m.far;
            let last = worst;
            // `max` skips NaN, so a value that is not finite is counted as an unbounded miss
            worst = rows.iter().fold(0.0, |w: f64, r| if r.value.is_finite() { w.max(r.value.abs()) } else { f64::INFINITY });
            if worst <= close || (worst <= 100.0 * close && worst >= 0.5 * last) {
                // a slack cable the bodies were moved to pull longer than its length is taut: held at it from here
                if !self.loose_cables && self.take_up()? {
                    (worst, kept) = (f64::INFINITY, None);
                    continue;
                }
                if let Some(joint) = self.through_pulley(&segments) {
                    (self.bodies, self.joints) = before;
                    return Err(Error::ThroughPulley { joint });
                }
                return Ok(());
            }
            if !worst.is_finite() {
                break;
            }
            if !chord || kept.is_none() || worst > 0.25 * last {
                match self.factor(&rows) {
                    Ok(f) => {
                        self.seen = Some(f.conditioning());
                        kept = Some(f);
                    }
                    Err(e) => {
                        failed = Some(e);
                        break;
                    }
                }
            }
            let Some(factor) = &kept else { break };
            let rhs: Vec<f64> = rows.iter().map(|r| -r.value).collect();
            let mut u = factor.solve(&rhs);
            // near a dead centre the correction runs away: no body goes further than half a lever arm at once
            let longest = u.iter().fold(0.0, |w: f64, v| w.max(v.abs()));
            if longest > 0.5 * m.length {
                u.iter_mut().for_each(|v| *v *= 0.5 * m.length / longest);
            }
            self.move_by(&m, &u, 1.0);
        }
        (self.bodies, self.joints) = before;
        Err(failed.unwrap_or(Error::Unsolved { residual: worst }))
    }

    fn move_by(&mut self, m: &Metric, u: &[f64], s: f64) {
        for (i, u) in u.chunks(6).enumerate() {
            let Some(arm) = m.about.get(i).copied() else { continue };
            if let Some(p) = self.bodies.get_mut(i) {
                let about = add(p.pos, p.rotate(arm));
                p.step(scale([u[0], u[1], u[2]], s), scale([u[3], u[4], u[5]], s / m.length), about);
            }
        }
        self.track();
    }

    /// The forces that hold the mechanism still under `loads` (a point and a force on it).
    pub fn statics(&self, loads: &[(Anchor, V3)]) -> Result<Forces, Error> {
        self.analyse(loads)?.0
    }

    /// `statics`, and from the same factorisation the conditioning (as `seen`) and the motions (to first order) that the joints leave free, as body
    /// velocities of unit size: none when the joints fix every body.
    #[allow(clippy::type_complexity)]
    pub fn analyse(&self, loads: &[(Anchor, V3)]) -> Result<(Result<Forces, Error>, Vec<Velocity>, (usize, f64)), Error> {
        let m = self.metric();
        let (q, size) = self.applied(&m, loads);
        let (rows, first) = self.rows(&m);
        let factor = self.factor(&rows)?;
        let lambda = factor.forces(&q);
        let mut left = q;
        for (r, &l) in rows.iter().zip(&lambda) {
            for (i, g) in &r.grad {
                (0..6).for_each(|k| left[i * 6 + k] += g[k] * l);
            }
        }
        // forces and moments (as forces at one lever arm) are both held to the size of the loads
        let unbalanced = left.iter().fold(0.0, |w: f64, v| w.max(v.abs()));
        let free = factor.free().iter().map(|u| self.velocity_of(&m, u)).collect();
        if unbalanced > 1e-7 * size {
            return Ok((Err(Error::NotHeld { unbalanced }), free, factor.conditioning()));
        }
        let (wrenches, on_a, numbers) = self.wrenches(&m, &lambda, &first);
        Ok((Ok(Forces { joints: self.joints.clone(), wrenches, on_a, numbers }), free, factor.conditioning()))
    }
}

pub struct Forces {
    wrenches: Vec<Wrench>,
    joints: Vec<Joint>,
    on_a: Vec<(V3, V3)>,
    numbers: Vec<f64>,
}

impl Forces {
    /// What every joint puts on every body it touches (the ground gets no entry). With the loads they sum to
    /// zero, force and moment, on each body.
    pub fn wrenches(&self) -> &[Wrench] {
        &self.wrenches
    }
    fn number(&self, joint: usize) -> f64 {
        self.numbers.get(joint).copied().unwrap_or(0.0)
    }
    /// Tension in a link (compression is negative) or a taut cable (the same all along it); zero for other joints
    /// and a slack cable.
    pub fn tension(&self, joint: usize) -> f64 {
        match self.joints.get(joint) {
            Some(Joint::Link { .. } | Joint::Cable { .. }) => self.number(joint),
            _ => 0.0,
        }
    }
    /// Whether a cable joint was taut when these forces were found (`None` for other joints).
    pub fn taut(&self, joint: usize) -> Option<bool> {
        match self.joints.get(joint) {
            Some(&Joint::Cable { taut, .. }) => Some(taut),
            _ => None,
        }
    }
    /// Force a ball, hinge, universal or slider puts on its first body.
    pub fn reaction(&self, joint: usize) -> V3 {
        match self.joints.get(joint) {
            Some(Joint::Ball { .. } | Joint::Hinge { .. } | Joint::Slider { .. } | Joint::Universal { .. }) => self.on_a.get(joint).map_or([0.0; 3], |w| w.0),
            _ => [0.0; 3],
        }
    }
    /// The couple a hinge, universal or slider puts on its first body.
    pub fn moment(&self, joint: usize) -> V3 {
        self.on_a.get(joint).map_or([0.0; 3], |w| w.1)
    }
    /// What a gear carries: the force along the teeth on the first wheel, along the way that wheel turns forward;
    /// for a ratio without teeth, the torque on the second wheel about its axis. For a rack and pinion, the tooth
    /// force on the rack along the slider's axis.
    pub fn coupling(&self, joint: usize) -> f64 {
        match self.joints.get(joint) {
            Some(Joint::Gear { .. } | Joint::Rack { .. }) => self.number(joint),
            _ => 0.0,
        }
    }
    /// Force along its direction that a drive has to supply; for one on a hinge angle, the torque about the axis
    /// on the hinge's end `a`.
    pub fn effort(&self, joint: usize) -> f64 {
        match self.joints.get(joint) {
            Some(Joint::Drive { .. } | Joint::Turn { .. }) => self.number(joint),
            _ => 0.0,
        }
    }
}

/// Wheel angles in degrees from the wheel's outward axis on a car with x forward, y left and z up.
/// Camber is the wheel plane's inclination from vertical (SAE J670), negative when the top leans in; toe is positive when the front points in (either side).
pub fn camber_toe(outward: V3) -> (f64, f64) {
    let a = unit(outward);
    ((-a[2]).clamp(-1.0, 1.0).asin().to_degrees(), a[0].atan2(a[1].abs()).to_degrees())
}

/// Caster in degrees of the steering axis through the lower and upper ball joints (x forward, z up):
/// positive when the top leans back.
pub fn caster(lower: V3, upper: V3) -> f64 {
    (lower[0] - upper[0]).atan2(upper[2] - lower[2]).to_degrees()
}
