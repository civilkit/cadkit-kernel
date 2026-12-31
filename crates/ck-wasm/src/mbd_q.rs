//! `mbdRun` (docs/mbd.md): a whole mechanism as JSON in, frames out. Stateless, the arithmetic is `ck-mbd`.
//! Every size is bounded before any work, so a bad request is `badInput` and never a panic or a long run.

use ck_json::{Json, Obj};
use ck_mbd::{camber_toe, caster, cross, dot, is_physical, sub, Anchor, Curve, Error, Forces, Mass, Mechanism, Motion, Outside, Profile, Snapshot, Source, Stop, Surface, Tyre, TyreRange, Velocity, V3};

const MAX_BODIES: usize = 64;
/// Most entries of `joints`, `loads`, `probes` and `sweep`.
const MAX_ITEMS: usize = 200;
const MAX_ROWS: usize = 300;
const MAX_STEPS: usize = 2001;
/// Bound on `steps * rows^3` (rows: scalar joint equations), a few seconds of solving.
const MAX_WORK: f64 = 2e9;
/// Arithmetic the solving of one request may spend, iterations and retries included, before it is given up.
const WORK_LIMIT: f64 = 2e10;
/// The same for a motion over time: a vehicle at speed takes some 160 steps a second of 7.5e6 each, so this is about a
/// minute of it (some 17 s native, a minute in wasm).
const DYNAMIC_WORK_LIMIT: f64 = 6e10;
/// Most numbers (roughly) in one reply.
const MAX_OUTPUT: usize = 3_000_000;
/// The same with springs, on `steps * (6 * bodies + rows)^3`: each frame is searched for its resting position.
const MAX_ELASTIC_WORK: f64 = 1e9;
/// Most probes with a `drive`, and most roll centres.
const MAX_RATES: usize = 8;
/// Drive increment each way for the slope that gives the wheel rate, as a part of the lever arm.
const RATE_STEP: f64 = 1e-5;
/// Bound on every coordinate, force and drive value.
const MAX_VALUE: f64 = 1e7;
/// Below this smallest-to-largest pivot the position counts as singular.
const SINGULAR: f64 = 1e-4;
/// A dip in that ratio this low and this sharp is a singular point passed between two increments.
const DIP: f64 = 0.03;
/// A spring mechanism that moves this far (radians, or parts of its size) between frames is checked for a snap.
const SNAP: f64 = 0.2;
/// How often the interval is halved to look for the snap.
const HALVINGS: usize = 6;
/// Bound on a driven hinge angle, in degrees: a hundred turns.
const MAX_ANGLE: f64 = 36000.0;
/// The most a driven hinge angle moves in one increment, in degrees; gears multiply it further on.
const ANGLE_STEP: f64 = 5.0;
/// Smallest size of a gear's `ratio`; the largest is its inverse.
const MIN_RATIO: f64 = 0.01;
/// Most samples in all road inputs together.
const MAX_SAMPLES: usize = 100_000;
/// Standard gravity, mm/s^2, down the z axis.
const GRAVITY: V3 = [0.0, 0.0, -9806.65];
/// Default and bounds of a dynamic run's tolerance.
const TOLERANCE: (f64, f64, f64) = (1e-6, 1e-12, 1e-2);
/// Bound on an entry of an inertia, kg mm^2 (a whole vehicle's body is some 1e9).
const MAX_INERTIA: f64 = 1e13;
/// Most tyres, speeds held and torques, each.
const MAX_TYRES: usize = 32;
/// Most stations of the road surface.
const MAX_STATIONS: usize = 200_000;
/// Most points of one cable.
const MAX_CABLE_POINTS: usize = 64;
/// Masses in kg and inertias in kg mm^2 into tonnes, so that with mm and s a force comes out in N.
const KG: f64 = 1e-3;

enum Kind {
    Ball,
    Hinge,
    Link,
    Drive,
    Slider,
    Universal,
    Turn,
    Gear { teeth: bool },
    Rack { slider: usize },
    Cable,
}

enum Sweep {
    /// `scale` turns the request's units into the mechanism's (degrees into radians for a hinge angle).
    Drive { joint: usize, from: f64, to: f64, scale: f64 },
    Ground { joint: usize, from: V3, to: V3 },
    Load { load: usize, from: V3, to: V3 },
}

struct Probe {
    body: usize,
    centre: Anchor,
    /// As assembled, where no body is turned, so also in the body's own axes.
    axis: V3,
    lower: Anchor,
    upper: Anchor,
    contact: Option<Anchor>,
    drive: Option<usize>,
}

struct Damper {
    a: Anchor,
    b: Anchor,
    /// N s/mm.
    rate: f64,
}

/// A motion over time (`dynamics` in the request).
struct Dynamic {
    duration: f64,
    output: f64,
    frames: usize,
    gravity: V3,
    tolerance: f64,
    longest: f64,
    rest: bool,
}

struct Model {
    mech: Mechanism,
    joints: Vec<Kind>,
    /// As requested, one per entry (a load on the ground does nothing).
    loads: Vec<(Anchor, V3)>,
    /// The mechanism's elements are these many springs, then the anti-roll bars.
    springs: usize,
    bars: usize,
    dampers: Vec<Damper>,
    roll_centres: Vec<(usize, usize)>,
    probes: Vec<Probe>,
    sweep: Vec<Sweep>,
    /// Drive values and link ground ends as assembled, one per sweep entry.
    start: Vec<V3>,
    steps: usize,
    watch: Watch,
    /// Holds the arithmetic allowed for looking for snaps, apart from that for the frames.
    spare: Mechanism,
    /// Per body, in tonnes and t mm^2.
    masses: Vec<Mass>,
    /// Per body at the start: velocity of the centre and angular velocity (radians).
    moving: Vec<[V3; 2]>,
    /// Drive, its history, and the factor into the mechanism's units.
    road: Vec<(usize, Profile, f64)>,
    dynamic: Option<Dynamic>,
    /// Body, wheel centre and spin axis (world, as assembled), the tyre.
    tyres: Vec<(usize, V3, V3, Tyre)>,
    surface: Surface,
    /// Body, direction (world, as assembled), history of the speed.
    speeds: Vec<(usize, V3, Profile)>,
    /// Hinge, history of the torque (N mm).
    torques: Vec<(usize, Profile)>,
    /// Which cables were taut when the conditioning was last looked at: one taken up or let go gains or loses an
    /// equation, which is no singular point.
    taut: Vec<bool>,
}

/// The conditioning seen along the way, for singular points passed between frames.
#[derive(Default)]
struct Watch {
    rank: usize,
    /// The two values before this one.
    last: [f64; 2],
    passed: bool,
}

impl Watch {
    /// The ratio at this position: nothing when an equation has been lost.
    fn value(&mut self, (rank, ratio): (usize, f64)) -> f64 {
        let lost = rank < self.rank;
        self.rank = self.rank.max(rank);
        if lost {
            0.0
        } else {
            ratio
        }
    }

    fn step(&mut self, conditioning: (usize, f64)) {
        let next = self.value(conditioning);
        let [before, here] = self.last;
        // a ratio that runs to nothing has a corner there: it rises again by more than what is left of it
        if here >= 0.0 && here < DIP && here <= before && here <= next && here < 0.75 * (before - here).max(next - here) {
            self.passed = true;
        }
        self.last = [here, next];
    }
}

fn number(v: Option<&Json>, what: &str) -> Result<f64, String> {
    v.and_then(Json::as_f64).filter(|x| x.abs() <= MAX_VALUE).ok_or_else(|| format!("{what} must be a number no larger than 1e7"))
}

fn point(j: &Json, key: &str, what: &str) -> Result<V3, String> {
    let bad = || format!("{what}.{key} must be [x, y, z], numbers no larger than 1e7");
    let a = j.get_arr(key).filter(|a| a.len() == 3).ok_or_else(bad)?;
    let mut out = [0.0; 3];
    for (o, v) in out.iter_mut().zip(a) {
        *o = number(Some(v), what).map_err(|_| bad())?;
    }
    Ok(out)
}

fn axis(j: &Json, key: &str, what: &str) -> Result<V3, String> {
    let v = point(j, key, what)?;
    if v.iter().map(|c| c * c).sum::<f64>() < 1e-18 {
        return Err(format!("{what}.{key} has no length"));
    }
    Ok(v)
}

fn index(v: Option<&Json>, len: usize, what: &str) -> Result<usize, String> {
    v.and_then(Json::as_f64)
        .filter(|x| *x >= 0.0 && x.fract() == 0.0 && *x < len as f64)
        .map(|x| x as usize)
        .ok_or_else(|| format!("{what} must be a whole number from 0 and below {len}"))
}

/// A body index, or `null` for the ground. The key must be present.
fn body_or_ground(j: &Json, key: &str, bodies: usize, what: &str) -> Result<Option<usize>, String> {
    match j.get(key) {
        Some(Json::Null) => Ok(None),
        v => index(v, bodies, &format!("{what}.{key} (or null)")).map(Some),
    }
}

fn optional(j: &Json, key: &str, default: f64, what: &str) -> Result<f64, String> {
    match j.get(key) {
        None | Some(Json::Null) => Ok(default),
        v => number(v, &format!("{what}.{key}")),
    }
}

fn optional_point(j: &Json, key: &str, what: &str) -> Result<Option<V3>, String> {
    match j.get(key) {
        None | Some(Json::Null) => Ok(None),
        Some(_) => point(j, key, what).map(Some),
    }
}

/// A body's inertia tensor about its centre: [xx, yy, zz, xy, xz, yz], absent is none.
fn inertia(j: &Json, what: &str) -> Result<[f64; 6], String> {
    let bad = || format!("{what}.inertia must be [xx, yy, zz, xy, xz, yz], numbers no larger than {MAX_INERTIA:e}");
    let a = match j.get("inertia") {
        None | Some(Json::Null) => return Ok([0.0; 6]),
        Some(v) => v.as_arr().filter(|a| a.len() == 6).ok_or_else(bad)?,
    };
    let mut out = [0.0; 6];
    for (o, v) in out.iter_mut().zip(a) {
        *o = v.as_f64().filter(|x| x.abs() <= MAX_INERTIA).ok_or_else(bad)?;
    }
    if !is_physical(out) {
        return Err(format!("{what}.inertia is no body's: a principal moment is negative or more than the other two together"));
    }
    Ok(out)
}

/// A history in time: `times` rising, `values`, and `startRate` and `endRate`; `samples` counts all of them.
fn history(r: &Json, what: &str, samples: &mut usize) -> Result<Profile, String> {
    let mut numbers = |key: &str| -> Result<Vec<f64>, String> {
        let a = r.get_arr(key).ok_or_else(|| format!("{what}.{key} must be a list of numbers"))?;
        *samples += a.len();
        if *samples > 2 * MAX_SAMPLES {
            return Err(format!("the time histories have more than {MAX_SAMPLES} samples"));
        }
        a.iter().map(|v| number(Some(v), &format!("{what}.{key}"))).collect()
    };
    let (times, values) = (numbers("times")?, numbers("values")?);
    let (start, end) = (optional(r, "startRate", 0.0, what)?, optional(r, "endRate", 0.0, what)?);
    Profile::new(times, values)
        .map(|p| p.with_end_rates(start, end))
        .ok_or_else(|| format!("{what}: times and values must be as long as each other, not empty, the times rising"))
}

/// A Magic Formula curve `{ "B", "C", "E", "mu" }`.
fn curve(j: &Json, key: &str, what: &str) -> Result<Curve, String> {
    let what = format!("{what}.{key}");
    let c = j.get(key).filter(|c| c.is_obj()).ok_or_else(|| format!("{what} must be an object {{ B, C, E, mu }}"))?;
    let curve = Curve { b: number(c.get("B"), &format!("{what}.B"))?, c: number(c.get("C"), &format!("{what}.C"))?, e: number(c.get("E"), &format!("{what}.E"))?, mu: number(c.get("mu"), &format!("{what}.mu"))? };
    if !curve.is_valid() {
        return Err(format!("{what}: B and mu must be more than 0, C between 1 and 2, E less than 1 (one peak)"));
    }
    Ok(curve)
}

fn positive_in(j: &Json, key: &str, what: &str) -> Result<f64, String> {
    let x = number(j.get(key), &format!("{what}.{key}"))?;
    if x > 0.0 {
        Ok(x)
    } else {
        Err(format!("{what}.{key} must be more than 0"))
    }
}

fn tyre(t: &Json, what: &str) -> Result<Tyre, String> {
    let positive = |key: &str| -> Result<f64, String> {
        let x = number(t.get(key), &format!("{what}.{key}"))?;
        if x > 0.0 {
            Ok(x)
        } else {
            Err(format!("{what}.{key} must be more than 0"))
        }
    };
    let (radius, stiffness, low_speed) = (positive("radius")?, positive("stiffness")?, positive("lowSpeed")?);
    let damping = not_negative(number(t.get("damping"), &format!("{what}.damping"))?, &format!("{what}.damping"))?;
    let low_speed_damping = not_negative(number(t.get("lowSpeedDamping"), &format!("{what}.lowSpeedDamping"))?, &format!("{what}.lowSpeedDamping"))?;
    let relax = t.get("relaxation").filter(|v| v.is_obj()).ok_or_else(|| format!("{what}.relaxation must be an object {{ longitudinal, lateral }}: the relaxation lengths, mm"))?;
    let relaxation = [positive_in(relax, "longitudinal", &format!("{what}.relaxation"))?, positive_in(relax, "lateral", &format!("{what}.relaxation"))?];
    let valid = t.get("valid").filter(|v| v.is_obj()).ok_or_else(|| format!("{what}.valid must be an object {{ load, slipAngle, slipRatio }}: where the curves were fitted"))?;
    let loads = valid.get_arr("load").filter(|a| a.len() == 2).ok_or_else(|| format!("{what}.valid.load must be [least, most]"))?;
    let loads = [number(loads.first(), &format!("{what}.valid.load"))?, number(loads.get(1), &format!("{what}.valid.load"))?];
    let tyre = Tyre {
        radius,
        stiffness,
        damping,
        along: curve(t, "longitudinal", what)?,
        across: curve(t, "lateral", what)?,
        low_speed,
        low_speed_damping,
        relaxation,
        loads,
        slip_angle: number(valid.get("slipAngle"), &format!("{what}.valid.slipAngle"))?.to_radians(),
        slip_ratio: number(valid.get("slipRatio"), &format!("{what}.valid.slipRatio"))?,
    };
    if !tyre.is_valid() {
        return Err(format!("{what}.valid: load from least to most (not negative, least below most), slipAngle more than 0 and below 90, slipRatio more than 0"));
    }
    Ok(tyre)
}

fn not_negative(x: f64, what: &str) -> Result<f64, String> {
    if x < 0.0 {
        return Err(format!("{what} must not be negative"));
    }
    Ok(x)
}

/// The two ends of a spring or damper.
fn ends(mech: &Mechanism, j: &Json, what: &str) -> Result<(Option<usize>, V3, Option<usize>, V3), String> {
    let n = mech.bodies.len();
    let (a, b) = (body_or_ground(j, "a", n, what)?, body_or_ground(j, "b", n, what)?);
    if a == b {
        return Err(format!("{what} joins a body to itself"));
    }
    let (pa, pb) = (point(j, "pa", what)?, point(j, "pb", what)?);
    if pa.iter().zip(&pb).map(|(p, q)| (p - q) * (p - q)).sum::<f64>() < 1e-12 {
        return Err(format!("{what} has no length"));
    }
    Ok((a, pa, b, pb))
}

fn stop(j: &Json, key: &str, what: &str) -> Result<Option<Stop>, String> {
    let what = format!("{what}.{key}");
    match j.get(key) {
        None | Some(Json::Null) => Ok(None),
        Some(s) if s.is_obj() => Ok(Some(Stop {
            gap: not_negative(number(s.get("gap"), &format!("{what}.gap"))?, &format!("{what}.gap"))?,
            rate: not_negative(number(s.get("rate"), &format!("{what}.rate"))?, &format!("{what}.rate"))?,
        })),
        Some(_) => Err(format!("{what} must be an object")),
    }
}

/// A list of objects; absent or `null` is empty.
fn list<'a>(msg: &'a Json, key: &str, max: usize) -> Result<&'a [Json], String> {
    let a = match msg.get(key) {
        None | Some(Json::Null) => return Ok(&[]),
        Some(v) => v.as_arr().ok_or_else(|| format!("{key} must be a list"))?,
    };
    if a.len() > max {
        return Err(format!("{key} has more than {max} entries"));
    }
    if a.iter().any(|j| !j.is_obj()) {
        return Err(format!("every entry of {key} must be an object"));
    }
    Ok(a)
}

fn parse(msg: &Json) -> Result<Model, String> {
    let mut mech = Mechanism::new();
    let (mut masses, mut moving) = (Vec::new(), Vec::new());
    for (i, b) in list(msg, "bodies", MAX_BODIES)?.iter().enumerate() {
        let what = format!("bodies[{i}]");
        let origin = point(b, "origin", &what)?;
        mech.body(origin);
        let mass = optional(b, "mass", 0.0, &what)?;
        if mass < 0.0 {
            return Err(format!("{what}.mass must not be negative"));
        }
        let centre = optional_point(b, "centre", &what)?.unwrap_or(origin);
        let tensor = inertia(b, &what)?;
        masses.push(Mass { mass: mass * KG, centre, inertia: tensor.map(|x| x * KG) });
        let velocity = optional_point(b, "velocity", &what)?.unwrap_or_default();
        let spin = optional_point(b, "angularVelocity", &what)?.unwrap_or_default();
        moving.push([velocity, spin.map(f64::to_radians)]);
    }
    let n = mech.bodies.len();

    let mut joints = Vec::new();
    let (mut drives, mut grounds, mut rows) = (Vec::new(), Vec::new(), 0);
    // joint, ends, point and axis of every hinge, as assembled
    let mut hinges: Vec<(usize, [Option<usize>; 2], V3, V3)> = Vec::new();
    for (i, j) in list(msg, "joints", MAX_ITEMS)?.iter().enumerate() {
        let what = format!("joints[{i}]");
        let ends = || -> Result<(Option<usize>, Option<usize>), String> {
            let a = body_or_ground(j, "a", n, &what)?;
            let b = body_or_ground(j, "b", n, &what)?;
            if a == b {
                return Err(format!("{what} joins a body to itself"));
            }
            Ok((a, b))
        };
        let (mut drive, mut ground) = (None, None);
        let kind = match j.get_str("type") {
            Some("ball") => {
                let (a, b) = ends()?;
                mech.ball(a, b, point(j, "at", &what)?);
                rows += 3;
                Kind::Ball
            }
            Some("hinge") => {
                let (a, b) = ends()?;
                let (at, along) = (point(j, "at", &what)?, axis(j, "axis", &what)?);
                mech.hinge(a, b, at, along);
                hinges.push((i, [a, b], at, along));
                rows += 5;
                Kind::Hinge
            }
            Some("link") => {
                let (a, b) = ends()?;
                let (pa, pb) = (point(j, "pa", &what)?, point(j, "pb", &what)?);
                if pa.iter().zip(&pb).map(|(p, q)| (p - q) * (p - q)).sum::<f64>() < 1e-12 {
                    return Err(format!("{what} has no length (use a ball joint)"));
                }
                mech.link(a, pa, b, pb);
                rows += 1;
                ground = if a.is_none() { Some(pa) } else { b.is_none().then_some(pb) };
                Kind::Link
            }
            // a drive on a hinge angle, in degrees
            Some("drive") if j.get("joint").is_some() => {
                let hinge = index(j.get("joint"), i, &format!("{what}.joint"))?;
                if mech.turn(hinge).is_none() {
                    return Err(format!("{what}.joint must be a hinge listed before it"));
                }
                rows += 1;
                drive = Some(0.0);
                Kind::Turn
            }
            Some("drive") => {
                let body = index(j.get("body"), n, &format!("{what}.body"))?;
                let (at, dir) = (point(j, "at", &what)?, axis(j, "dir", &what)?);
                mech.drive(body, at, dir);
                rows += 1;
                let len = dir.iter().map(|c| c * c).sum::<f64>().sqrt();
                drive = Some(at.iter().zip(&dir).map(|(p, d)| p * d / len).sum::<f64>());
                Kind::Drive
            }
            Some("slider") => {
                let (a, b) = ends()?;
                mech.slider(a, b, point(j, "at", &what)?, axis(j, "axis", &what)?);
                rows += 5;
                Kind::Slider
            }
            Some("universal") => {
                let (a, b) = ends()?;
                let (pa, pb) = (axis(j, "pinA", &what)?, axis(j, "pinB", &what)?);
                let dot = |p: V3, q: V3| p.iter().zip(&q).map(|(p, q)| p * q).sum::<f64>();
                if dot(pa, pb).abs() > 1e-6 * (dot(pa, pa) * dot(pb, pb)).sqrt() {
                    return Err(format!("{what}: pinA and pinB must be square to each other"));
                }
                mech.universal(a, b, point(j, "at", &what)?, pa, pb);
                rows += 4;
                Kind::Universal
            }
            Some("gear") => {
                let first = index(j.get("jointA"), i, &format!("{what}.jointA"))?;
                let second = index(j.get("jointB"), i, &format!("{what}.jointB"))?;
                let teeth = match (j.get("at"), j.get("ratio")) {
                    (Some(_), None) => {
                        mech.gear(first, second, point(j, "at", &what)?).ok_or_else(|| format!("{what}: jointA and jointB must be hinges listed before it, with the same b and different a, and the teeth at `at` must move along one line"))?;
                        true
                    }
                    (None, Some(_)) => {
                        let ratio = number(j.get("ratio"), &format!("{what}.ratio"))?;
                        if !(MIN_RATIO..=1.0 / MIN_RATIO).contains(&ratio.abs()) {
                            return Err(format!("{what}.ratio must be between {MIN_RATIO} and {} in size", 1.0 / MIN_RATIO));
                        }
                        mech.coupled(first, second, ratio).ok_or_else(|| format!("{what}: jointA and jointB must be hinges listed before it, with the same b and different a"))?;
                        false
                    }
                    _ => return Err(format!("{what} takes either at (the pitch point) or ratio")),
                };
                rows += 1;
                Kind::Gear { teeth }
            }
            Some("cable") => {
                let points = j.get_arr("points").filter(|p| (2..=MAX_CABLE_POINTS).contains(&p.len())).ok_or_else(|| format!("{what}.points must be a list of 2 to {MAX_CABLE_POINTS} objects {{ body, at }}"))?;
                let mut through = Vec::new();
                for (k, p) in points.iter().enumerate() {
                    let at = format!("{what}.points[{k}]");
                    if !p.is_obj() {
                        return Err(format!("{at} must be an object {{ body, at }}"));
                    }
                    through.push((body_or_ground(p, "body", n, &at)?, point(p, "at", &at)?));
                }
                let length = match j.get("length") {
                    None | Some(Json::Null) => None,
                    v => Some(number(v, &format!("{what}.length"))?),
                };
                mech.cable(&through, length).ok_or_else(|| format!("{what}: a cable needs a point on a body, no two points in a row at the same place, and a length no shorter than the path through its points as assembled"))?;
                rows += 1;
                Kind::Cable
            }
            Some("rack") => {
                let pinion = index(j.get("pinion"), i, &format!("{what}.pinion"))?;
                let slider = index(j.get("slider"), i, &format!("{what}.slider"))?;
                mech.rack(pinion, slider, point(j, "at", &what)?).ok_or_else(|| format!("{what}: pinion must be a hinge and slider a slider, both listed before it, with the same b and different a, and the pinion's teeth at `at` must move along the slider"))?;
                rows += 1;
                Kind::Rack { slider }
            }
            _ => return Err(format!("{what}.type must be ball, hinge, link, drive, slider, universal, gear, rack or cable")),
        };
        joints.push(kind);
        drives.push(drive);
        grounds.push(ground);
    }
    if rows > MAX_ROWS {
        return Err(format!("the joints make {rows} equations, more than {MAX_ROWS}"));
    }

    let mut loads = Vec::new();
    for (i, l) in list(msg, "loads", MAX_ITEMS)?.iter().enumerate() {
        let what = format!("loads[{i}]");
        let body = body_or_ground(l, "body", n, &what)?;
        let (at, force) = (point(l, "at", &what)?, point(l, "force", &what)?);
        loads.push((mech.anchor(body, at), force));
    }

    let springs = list(msg, "springs", MAX_ITEMS)?;
    for (i, s) in springs.iter().enumerate() {
        let what = format!("springs[{i}]");
        let (a, pa, b, pb) = ends(&mech, s, &what)?;
        let rate = not_negative(number(s.get("rate"), &format!("{what}.rate"))?, &format!("{what}.rate"))?;
        let preload = optional(s, "preload", 0.0, &what)?;
        mech.strut(a, pa, b, pb, rate, preload, stop(s, "bumpStop", &what)?, stop(s, "droopStop", &what)?);
    }
    let springs = springs.len();

    let mut dampers = Vec::new();
    for (i, d) in list(msg, "dampers", MAX_ITEMS)?.iter().enumerate() {
        let what = format!("dampers[{i}]");
        let (a, pa, b, pb) = ends(&mech, d, &what)?;
        let rate = not_negative(optional(d, "damping", 0.0, &what)?, &format!("{what}.damping"))?;
        dampers.push(Damper { a: mech.anchor(a, pa), b: mech.anchor(b, pb), rate });
    }

    let bars = list(msg, "antiRollBars", MAX_ITEMS)?;
    for (i, r) in bars.iter().enumerate() {
        let what = format!("antiRollBars[{i}]");
        let (a, b) = (body_or_ground(r, "a", n, &what)?, body_or_ground(r, "b", n, &what)?);
        if a == b {
            return Err(format!("{what} joins a body to itself"));
        }
        let rate = not_negative(number(r.get("rate"), &format!("{what}.rate"))?, &format!("{what}.rate"))?;
        let preload = optional(r, "preload", 0.0, &what)?;
        // the request is per degree
        mech.torsion(a, b, axis(r, "axis", &what)?, rate.to_degrees(), preload);
    }
    let bars = bars.len();

    let mut probes = Vec::new();
    for (i, p) in list(msg, "probes", MAX_ITEMS)?.iter().enumerate() {
        let what = format!("probes[{i}]");
        if p.get_str("type") != Some("wheel") {
            return Err(format!("{what}.type must be wheel"));
        }
        let (lower, upper) = (point(p, "lower", &what)?, point(p, "upper", &what)?);
        if lower == upper {
            return Err(format!("{what}: lower and upper are the same point"));
        }
        let body = index(p.get("body"), n, &format!("{what}.body"))?;
        let (centre, axis) = (point(p, "centre", &what)?, axis(p, "axis", &what)?);
        let on = |w| mech.anchor(Some(body), w);
        let contact = match p.get("contact") {
            None | Some(Json::Null) => None,
            Some(_) => Some(on(point(p, "contact", &what)?)),
        };
        let drive = match p.get("drive") {
            None | Some(Json::Null) => None,
            v => {
                let j = index(v, joints.len(), &format!("{what}.drive"))?;
                if drives[j].is_none() {
                    return Err(format!("{what}.drive must be a drive joint"));
                }
                Some(j)
            }
        };
        probes.push(Probe { body, centre: on(centre), axis, lower: on(lower), upper: on(upper), contact, drive });
    }
    if probes.iter().filter(|p| p.drive.is_some()).count() > MAX_RATES {
        return Err(format!("more than {MAX_RATES} probes have a drive"));
    }

    let mut roll_centres = Vec::new();
    for (i, r) in list(msg, "rollCentres", MAX_RATES)?.iter().enumerate() {
        let what = format!("rollCentres[{i}]");
        let side = |key: &str| -> Result<usize, String> {
            let p = index(r.get(key), probes.len(), &format!("{what}.{key}"))?;
            if probes[p].drive.is_none() || probes[p].contact.is_none() {
                return Err(format!("{what}.{key} must be a probe with a contact and a drive"));
            }
            Ok(p)
        };
        roll_centres.push((side("left")?, side("right")?));
    }

    let (mut sweep, mut start) = (Vec::new(), Vec::new());
    let mut swept = vec![false; joints.len()];
    let mut loaded = vec![false; loads.len()];
    for (i, s) in list(msg, "sweep", MAX_ITEMS)?.iter().enumerate() {
        let what = format!("sweep[{i}]");
        if s.get("load").is_some() {
            let load = index(s.get("load"), loads.len(), &format!("{what}.load"))?;
            if s.get("joint").is_some() || std::mem::replace(&mut loaded[load], true) {
                return Err(format!("{what}: sweep a load once, by itself"));
            }
            sweep.push(Sweep::Load { load, from: point(s, "from", &what)?, to: point(s, "to", &what)? });
            start.push(loads[load].1);
            continue;
        }
        let joint = index(s.get("joint"), joints.len(), &format!("{what}.joint"))?;
        if std::mem::replace(&mut swept[joint], true) {
            return Err(format!("{what}: joint {joint} is swept twice"));
        }
        if let Some(value) = drives[joint] {
            let from = number(s.get("from"), &format!("{what}.from"))?;
            let to = number(s.get("to"), &format!("{what}.to"))?;
            let scale = match joints[joint] {
                Kind::Turn => {
                    if from.abs().max(to.abs()) > MAX_ANGLE {
                        return Err(format!("{what}: an angle may not be more than {MAX_ANGLE} degrees"));
                    }
                    1f64.to_radians()
                }
                _ => 1.0,
            };
            sweep.push(Sweep::Drive { joint, from, to, scale });
            start.push([value, 0.0, 0.0]);
        } else if let Some(end) = grounds[joint] {
            let (from, to) = (point(s, "groundFrom", &what)?, point(s, "groundTo", &what)?);
            sweep.push(Sweep::Ground { joint, from, to });
            start.push(end);
        } else {
            return Err(format!("{what}.joint must be a drive, or a link with one end on the ground"));
        }
    }

    let mut road = Vec::new();
    let mut samples = 0;
    let mut followed = vec![false; joints.len()];
    for (i, r) in list(msg, "road", MAX_ITEMS)?.iter().enumerate() {
        let what = format!("road[{i}]");
        let joint = index(r.get("joint"), joints.len(), &format!("{what}.joint"))?;
        if drives[joint].is_none() {
            return Err(format!("{what}.joint must be a drive"));
        }
        if std::mem::replace(&mut followed[joint], true) {
            return Err(format!("{what}: joint {joint} has two road inputs"));
        }
        let mut numbers = |key: &str| -> Result<Vec<f64>, String> {
            let a = r.get_arr(key).ok_or_else(|| format!("{what}.{key} must be a list of numbers"))?;
            samples += a.len();
            if samples > 2 * MAX_SAMPLES {
                return Err(format!("the road inputs have more than {MAX_SAMPLES} samples"));
            }
            a.iter().map(|v| number(Some(v), &format!("{what}.{key}"))).collect()
        };
        let (times, values) = (numbers("times")?, numbers("values")?);
        let turn = matches!(joints[joint], Kind::Turn);
        if turn && values.iter().any(|v| v.abs() > MAX_ANGLE) {
            return Err(format!("{what}: an angle may not be more than {MAX_ANGLE} degrees"));
        }
        let rate = |key: &str| optional(r, key, 0.0, &what);
        let (start_rate, end_rate) = (rate("startRate")?, rate("endRate")?);
        let profile = Profile::new(times, values)
            .ok_or_else(|| format!("{what}: times and values must be as long as each other, not empty, the times rising"))?
            .with_end_rates(start_rate, end_rate);
        road.push((joint, profile, if turn { 1f64.to_radians() } else { 1.0 }));
    }

    let mut tyres = Vec::new();
    for (i, t) in list(msg, "tyres", MAX_TYRES)?.iter().enumerate() {
        let what = format!("tyres[{i}]");
        let body = index(t.get("body"), n, &format!("{what}.body"))?;
        let centre = point(t, "centre", &what)?;
        // the wheel turns on its hinges: the tyre's axis is theirs, and its centre on it
        let on: Vec<&(usize, [Option<usize>; 2], V3, V3)> = hinges.iter().filter(|h| h.1.contains(&Some(body))).collect();
        let spin = match t.get("axis") {
            None | Some(Json::Null) => match on.as_slice() {
                [h] => h.3,
                _ => return Err(format!("{what}.axis: give it, or turn the wheel (body {body}) on one hinge, whose axis it then is")),
            },
            Some(_) => axis(t, "axis", &what)?,
        };
        let norm = |v: V3| dot(v, v).sqrt();
        let spin = spin.map(|c| c / norm(spin));
        if let Some(h) = on.iter().find(|h| norm(cross(h.3, spin)) > 1e-6 * norm(h.3)) {
            return Err(format!("{what}.axis is not the axis of hinge joints[{}] the wheel turns on: leave it out to take the hinge's", h.0));
        }
        if let Some(h) = on.iter().find(|h| norm(cross(sub(centre, h.2), h.3)) > 1e-6 * norm(h.3) * (1.0 + norm(centre))) {
            return Err(format!("{what}.centre is not on the axis of hinge joints[{}] the wheel turns on", h.0));
        }
        if spin[2].abs() > std::f64::consts::FRAC_1_SQRT_2 {
            return Err(format!("{what}.axis leans more than 45 degrees from level: the wheel would lie on the road, not roll on it"));
        }
        tyres.push((body, centre, spin, tyre(t, &what)?));
    }
    let surface = match msg.get("surface") {
        None | Some(Json::Null) => Surface::Level(0.0),
        Some(sf) if sf.is_obj() => match sf.get("x") {
            None | Some(Json::Null) => Surface::Level(optional(sf, "height", 0.0, "surface")?),
            Some(_) => {
                let numbers = |key: &str| -> Result<Vec<f64>, String> {
                    let a = sf.get_arr(key).ok_or_else(|| format!("surface.{key} must be a list of numbers"))?;
                    if a.len() > MAX_STATIONS {
                        return Err(format!("surface has more than {MAX_STATIONS} stations"));
                    }
                    a.iter().map(|v| number(Some(v), &format!("surface.{key}"))).collect()
                };
                Surface::Profile(Profile::new(numbers("x")?, numbers("z")?).ok_or("surface: x and z must be as long as each other, not empty, x rising")?)
            }
        },
        Some(_) => return Err("surface must be an object".to_string()),
    };
    let mut speeds = Vec::new();
    for (i, h) in list(msg, "speeds", MAX_TYRES)?.iter().enumerate() {
        let what = format!("speeds[{i}]");
        let body = index(h.get("body"), n, &format!("{what}.body"))?;
        speeds.push((body, axis(h, "dir", &what)?, history(h, &what, &mut samples)?));
    }
    let mut torques = Vec::new();
    for (i, h) in list(msg, "torques", MAX_TYRES)?.iter().enumerate() {
        let what = format!("torques[{i}]");
        let joint = index(h.get("joint"), joints.len(), &format!("{what}.joint"))?;
        if !matches!(joints[joint], Kind::Hinge) {
            return Err(format!("{what}.joint must be a hinge"));
        }
        torques.push((joint, history(h, &what, &mut samples)?));
    }

    let dynamic = match msg.get("dynamics") {
        None | Some(Json::Null) => {
            if !road.is_empty() {
                return Err("road is for a motion over time: give dynamics".to_string());
            }
            if !tyres.is_empty() || !speeds.is_empty() || !torques.is_empty() || msg.get("surface").is_some_and(|s| !s.is_null()) {
                return Err("tyres, surface, speeds and torques are for a motion over time: give dynamics".to_string());
            }
            None
        }
        Some(d) if d.is_obj() => {
            if !sweep.is_empty() || msg.get("steps").is_some_and(|s| !s.is_null()) {
                return Err("a motion over time takes no sweep or steps: drives follow road inputs and dynamics.output spaces the frames".to_string());
            }
            let duration = number(d.get("duration"), "dynamics.duration")?;
            if duration <= 0.0 {
                return Err("dynamics.duration must be more than 0".to_string());
            }
            let output = optional(d, "output", duration / 100.0, "dynamics")?;
            if output <= 0.0 || duration / output > (MAX_STEPS - 1) as f64 + 1e-6 {
                return Err(format!("dynamics.output must be more than 0 and give at most {MAX_STEPS} frames"));
            }
            let frames = ((duration / output - 1e-9).ceil().max(0.0) as usize + 1).min(MAX_STEPS);
            let (default, least, most) = TOLERANCE;
            let tolerance = optional(d, "tolerance", default, "dynamics")?;
            if !(least..=most).contains(&tolerance) {
                return Err(format!("dynamics.tolerance must be from {least:e} to {most:e}"));
            }
            let longest = optional(d, "maxStep", output, "dynamics")?;
            if longest <= 0.0 || longest > output {
                return Err("dynamics.maxStep must be more than 0 and no more than dynamics.output".to_string());
            }
            let rest = match d.get("start") {
                None | Some(Json::Null) => false,
                Some(s) => match s.as_str() {
                    Some("assembled") => false,
                    Some("rest") => true,
                    _ => return Err("dynamics.start must be assembled or rest".to_string()),
                },
            };
            let gravity = optional_point(d, "gravity", "dynamics")?.unwrap_or(GRAVITY);
            Some(Dynamic { duration, output, frames, gravity, tolerance, longest, rest })
        }
        Some(_) => return Err("dynamics must be an object".to_string()),
    };

    let steps = match msg.get("steps") {
        None | Some(Json::Null) => 1,
        v => index(v, MAX_STEPS + 1, "steps").ok().filter(|s| *s >= 1).ok_or_else(|| format!("steps must be a whole number from 1 to {MAX_STEPS}"))?,
    };
    if steps as f64 * (rows as f64).powi(3) > MAX_WORK {
        return Err(format!("too much work: {steps} steps of {rows} equations; use fewer steps"));
    }
    let size = (6 * n + rows) as f64;
    if springs + bars > 0 && steps as f64 * size.powi(3) > MAX_ELASTIC_WORK {
        return Err(format!("too much work with springs: {steps} steps of {size} unknowns; use fewer steps"));
    }
    let driven = probes.iter().filter(|p| p.drive.is_some()).count();
    let per_frame = 10 * n
        + 24 * probes.len()
        + 9 * joints.len()
        + 4 * (springs + bars + dampers.len())
        + driven * (springs + dampers.len())
        + 8 * roll_centres.len()
        + 14 * (2 * joints.len() + 2 * (springs + bars) + loads.len() + mech.cable_joints().iter().map(|&j| mech.cable_points(j)).sum::<usize>());
    // a motion over time adds per body its centre, speeds and accelerations, and per frame the energy
    let (frames, per_frame) = match &dynamic {
        Some(d) => (d.frames, per_frame + 26 * n + 3 * dampers.len() + 14 * (2 * n + 2 * dampers.len()) + 6 + 34 * tyres.len() + 15 * speeds.len() + 29 * torques.len()),
        None => (steps, per_frame),
    };
    if frames * per_frame > MAX_OUTPUT {
        return Err(format!("the reply would be too large: {steps} frames of this mechanism; use fewer steps or probes"));
    }
    mech.limit_work(if dynamic.is_some() { DYNAMIC_WORK_LIMIT } else { WORK_LIMIT });
    let mut spare = Mechanism::new();
    spare.limit_work(WORK_LIMIT / 4.0);
    let mut watch = Watch::default();
    let at_start = watch.value(mech.analyse(&[]).map_err(message)?.2);
    watch.last = [at_start; 2];
    let taut = mech.cables_taut();
    Ok(Model { mech, joints, loads, springs, bars, dampers, roll_centres, probes, sweep, start, steps, watch, spare, masses, moving, road, dynamic, tyres, surface, speeds, torques, taut })
}

fn mix(a: V3, b: V3, s: f64) -> V3 {
    [0, 1, 2].map(|k| a[k] * (1.0 - s) + b[k] * s)
}

impl Model {
    /// The swept values at `s` (0 = `from`, 1 = `to`).
    fn values(&self, s: f64) -> Vec<V3> {
        self.sweep
            .iter()
            .map(|w| match *w {
                Sweep::Drive { from, to, .. } => mix([from, 0.0, 0.0], [to, 0.0, 0.0], s),
                Sweep::Ground { from, to, .. } | Sweep::Load { from, to, .. } => mix(from, to, s),
            })
            .collect()
    }

    /// Moves from the values `now` to `goal` in `parts` equal increments, so the solver follows one branch.
    fn advance(&mut self, now: &[V3], goal: &[V3], parts: usize) -> Result<(), Error> {
        let parts = self.sweep.iter().enumerate().fold(parts, |parts, (k, w)| match *w {
            Sweep::Drive { joint, .. } if matches!(self.joints.get(joint), Some(Kind::Turn)) => parts.max(((goal[k][0] - now[k][0]).abs() / ANGLE_STEP).ceil() as usize),
            _ => parts,
        });
        for i in 1..=parts {
            let s = i as f64 / parts as f64;
            for (k, w) in self.sweep.iter().enumerate() {
                let v = mix(now[k], goal[k], s);
                match *w {
                    Sweep::Drive { joint, scale, .. } => self.mech.set_drive(joint, v[0] * scale),
                    Sweep::Ground { joint, .. } => self.mech.move_ground_end(joint, v),
                    Sweep::Load { load, .. } => self.loads[load].1 = v,
                }
            }
            match self.mech.solve() {
                Err(Error::Unsolved { residual }) => return Err(self.mech.stretched_cable().map_or(Error::Unsolved { residual }, |joint| Error::Stretched { joint })),
                r => r?,
            }
            self.cables_moved();
            if let Some(seen) = self.mech.seen() {
                self.watch.step(seen);
            }
        }
        Ok(())
    }

    /// After a cable was taken up or let go the rank of the equations changes: that is not counted as a singular point.
    fn cables_moved(&mut self) {
        let now = self.mech.cables_taut();
        if now != self.taut {
            self.watch.rank = 0;
            self.taut = now;
        }
    }

    /// Whether the way from `before` (the mechanism and loads at the sweep values `from`) to here, at `to`, breaks:
    /// the interval is halved, following the half that moves more, and a smooth motion moves less each time.
    fn snapped(&mut self, mut before: (Mechanism, Vec<(Anchor, V3)>), from: &[V3], to: &[V3]) -> Option<bool> {
        let whole = self.mech.distance_from(&before.0);
        if self.springs + self.bars == 0 || whole < SNAP {
            return Some(false);
        }
        before.0.charge_to(&self.spare);
        let end = (self.mech.clone(), self.loads.clone());
        let (mut low, mut high) = (before, end.0.clone());
        let (mut from, mut to) = (from.to_vec(), to.to_vec());
        let mut broken = None;
        for _ in 0..HALVINGS {
            let middle: Vec<V3> = from.iter().zip(&to).map(|(&a, &b)| mix(a, b, 0.5)).collect();
            (self.mech, self.loads) = low.clone();
            match self.advance(&from, &middle, 1).and_then(|()| self.mech.settle_cables(&self.loads)) {
                Err(Error::TooMuchWork) => {
                    (self.mech, self.loads) = end;
                    return None;
                }
                Err(_) => {
                    broken = Some(true);
                    break;
                }
                Ok(()) => {}
            }
            if self.mech.distance_from(&low.0) >= self.mech.distance_from(&high) {
                (high, to) = (self.mech.clone(), middle);
            } else {
                (low, from) = ((self.mech.clone(), self.loads.clone()), middle);
            }
        }
        let left = high.distance_from(&low.0);
        (self.mech, self.loads) = end;
        Some(broken.unwrap_or(left > 0.5 * whole))
    }

    /// Rise of a probe's wheel (contact point, else centre) per unit of its drive, at velocities `v` in `m`.
    fn rise(&self, m: &Mechanism, p: &Probe, v: &Velocity) -> Option<f64> {
        let rise = m.point_velocity(v, p.contact.unwrap_or(p.centre))[2];
        (rise.abs() > 1e-9).then_some(rise)
    }

    /// Wheel rate from the springs and from the anti-roll bars: the slope, over the wheel's height, of the vertical
    /// force at the wheel that their stored energy asks for.
    fn wheel_rates(&self, p: &Probe, ratio: f64) -> Result<Option<(f64, f64)>, Error> {
        let Some(joint) = p.drive else { return Ok(None) };
        // near a singular point the slope is taken over a shorter step
        let near = (30.0 * ratio).powi(2).clamp(1e-3, 1.0);
        let at = p.contact.unwrap_or(p.centre);
        let step = RATE_STEP * near * self.mech.length_scale();
        let side = |step: f64| -> Result<Option<(f64, f64, f64)>, Error> {
            let mut m = self.mech.clone();
            m.nudge_drive(joint, step);
            match m.solve() {
                Err(Error::TooMuchWork) => return Err(Error::TooMuchWork),
                Err(_) => return Ok(None),
                Ok(()) => {}
            }
            let Some(v) = m.velocity(joint)? else { return Ok(None) };
            let Some(rise) = self.rise(&m, p, &v) else { return Ok(None) };
            let force = |i: usize| m.element_force(i) * m.element_rate(&v, i) / rise;
            let springs = (0..self.springs).map(force).sum::<f64>();
            let bars = (self.springs..self.springs + self.bars).map(force).sum::<f64>();
            Ok(Some((m.point(at)[2], springs, bars)))
        };
        let (Some((z0, s0, b0)), Some((z1, s1, b1))) = (side(-step)?, side(step)?) else { return Ok(None) };
        let dz = z1 - z0;
        Ok((dz.abs() > 0.0).then(|| ((s1 - s0) / dz, (b1 - b0) / dz)))
    }

    /// Whether any of the `motions` can change what a probe reads.
    fn probe_is_free(&self, p: &Probe, motions: &[Velocity]) -> bool {
        let m = &self.mech;
        let turns = m.bodies.get(p.body).is_some_and(|pose| m.direction_is_free(motions, p.body, pose.rotate(p.axis)));
        turns || [Some(p.centre), Some(p.lower), Some(p.upper), p.contact].into_iter().flatten().any(|a| m.point_is_free(motions, a))
    }

    /// Whether the joints alone fix every spring, damper and bar, so that rates against a drive mean something.
    fn ratios_are_fixed(&self, free: &[Velocity]) -> bool {
        let m = &self.mech;
        let length = m.length_scale();
        let still = |i: usize| {
            let scale = if i < self.springs { 1.0 } else { length };
            free.iter().all(|v| m.element_rate(v, i).abs() * scale < 1e-6)
        };
        (0..self.springs + self.bars).all(still) && self.dampers.iter().all(|d| !m.point_is_free(free, d.a) && !m.point_is_free(free, d.b))
    }

    fn probe(&self, p: &Probe, v: Option<&Velocity>, free: &[Velocity], loose: &[Velocity], ratio: f64) -> Result<Json, Error> {
        let m = &self.mech;
        let fixed = !self.probe_is_free(p, loose);
        let by_joints = !self.probe_is_free(p, free);
        let mut out = geometry(m, p).put("determined", fixed).put("sprung", fixed && !by_joints);
        if let Some(at) = p.contact {
            out = out.put("contact", vec(m.point(at)));
        }
        if p.drive.is_none() {
            return Ok(out.build());
        }
        let ratios = v.and_then(|v| {
            let rise = self.rise(m, p, v)?;
            let springs: Vec<f64> = (0..self.springs).map(|i| m.element_rate(v, i) / rise).collect();
            let dampers: Vec<f64> = self
                .dampers
                .iter()
                .map(|d| {
                    let (a, b) = (m.point(d.a), m.point(d.b));
                    let (va, vb) = (m.point_velocity(v, d.a), m.point_velocity(v, d.b));
                    let len = distance(a, b);
                    -[0, 1, 2].iter().map(|&k| (a[k] - b[k]) / len * (va[k] - vb[k])).sum::<f64>() / rise
                })
                .collect();
            Some((springs, dampers))
        });
        let rates = if ratios.is_some() { self.wheel_rates(p, ratio)? } else { None };
        let (springs, dampers) = ratios.map_or((Json::Null, Json::Null), |(s, d)| (Json::from(s), Json::from(d)));
        Ok(out
            .put("motionRatio", springs)
            .put("damperMotionRatio", dampers)
            .put("wheelRate", rates.map_or(Json::Null, |r| Json::from(r.0)))
            .put("barRate", rates.map_or(Json::Null, |r| Json::from(r.1)))
            .build())
    }

    /// Each joint's entry in a frame, in request order; zero forces without `forces`.
    fn joint_entries(&self, m: &Mechanism, forces: Option<&Forces>) -> Vec<Json> {
        self
            .joints
            .iter()
            .enumerate()
            .map(|(i, k)| match k {
                Kind::Link => Obj::new().put("tension", forces.map_or(0.0, |f| f.tension(i))).build(),
                Kind::Ball => Obj::new().put("reaction", vec(forces.map_or([0.0; 3], |f| f.reaction(i)))).build(),
                Kind::Hinge => Obj::new().put("reaction", vec(forces.map_or([0.0; 3], |f| f.reaction(i)))).put("angle", m.angle(i).to_degrees()).build(),
                Kind::Drive | Kind::Turn => Obj::new().put("effort", forces.map_or(0.0, |f| f.effort(i))).build(),
                Kind::Universal => Obj::new()
                    .put("reaction", vec(forces.map_or([0.0; 3], |f| f.reaction(i))))
                    .put("moment", vec(forces.map_or([0.0; 3], |f| f.moment(i))))
                    .build(),
                Kind::Gear { teeth } => Obj::new()
                    .put(if *teeth { "force" } else { "torque" }, forces.map_or(0.0, |f| f.coupling(i)))
                    .put("ratio", m.gear_ratio(i))
                    .build(),
                Kind::Rack { slider } => Obj::new().put("force", forces.map_or(0.0, |f| f.coupling(i))).put("travel", m.travel(*slider)).build(),
                Kind::Cable => {
                    let (path, length, taut) = m.cable_state(i).unwrap_or((0.0, 0.0, false));
                    // slack: not pulling (shorter than its length, or it would have to push); undecided (null) where
                    // the loads are not held with it taut
                    let slack = match (taut, forces) {
                        (false, _) => Json::Bool(true),
                        (true, Some(_)) => Json::Bool(false),
                        (true, None) => Json::Null,
                    };
                    Obj::new().put("tension", forces.map_or(0.0, |f| f.tension(i))).put("slack", slack).put("path", path).put("length", length).build()
                }
                Kind::Slider => Obj::new()
                    .put("reaction", vec(forces.map_or([0.0; 3], |f| f.reaction(i))))
                    .put("moment", vec(forces.map_or([0.0; 3], |f| f.moment(i))))
                    .put("travel", m.travel(i))
                    .build(),
            })
            .collect()
    }

    fn frame(&mut self, t: f64, jumped: Option<bool>) -> Result<Json, Error> {
        self.cables_moved();
        // `free` is what the joints leave loose; with springs or bars, `loose` is what those do not fix either
        let (forces, free, conditioning) = self.mech.analyse(&self.loads)?;
        let here = self.watch.value(conditioning);
        let singular = std::mem::take(&mut self.watch.passed) || here < SINGULAR;
        if here < SINGULAR {
            // said already: the increment after it must not say it again
            self.watch.last = [-1.0; 2];
        }
        let m = &self.mech;
        let forces = forces.ok();
        let loose = if self.springs + self.bars > 0 && !free.is_empty() { m.loose_motions(&self.loads)? } else { free.clone() };
        let free_body: Vec<bool> = (0..m.bodies.len()).map(|i| m.body_is_free(&loose, i)).collect();
        let determined = !free_body.contains(&true);
        let fixed_ratios = self.ratios_are_fixed(&free);
        let mut velocities: Vec<Option<Velocity>> = Vec::new();
        for p in &self.probes {
            velocities.push(match p.drive {
                Some(j) if fixed_ratios && here >= SINGULAR && !self.probe_is_free(p, &free) => m.velocity(j)?,
                _ => None,
            });
        }
        let bodies = m
            .bodies
            .iter()
            .zip(&free_body)
            .enumerate()
            .map(|(i, (p, &l))| {
                let sprung = !l && m.body_is_free(&free, i);
                Obj::new().put("pos", vec(p.pos)).put("rot", p.rot.to_vec()).put("determined", !l).put("sprung", sprung).build()
            })
            .collect::<Vec<_>>();
        let mut probes = Vec::new();
        for (p, v) in self.probes.iter().zip(&velocities) {
            probes.push(self.probe(p, v.as_ref(), &free, &loose, here)?);
        }
        let joints = self.joint_entries(m, forces.as_ref());
        let mut all = Vec::new();
        if let Some(f) = &forces {
            all.extend(f.wrenches().iter().map(|w| entry(w.body, w.at, w.force, w.moment, ("joint", w.joint))));
            all.extend(m.element_wrenches().iter().map(|w| {
                let from = if w.joint < self.springs { ("spring", w.joint) } else { ("antiRollBar", w.joint - self.springs) };
                entry(w.body, w.at, w.force, w.moment, from)
            }));
            all.extend(self.loads.iter().enumerate().filter_map(|(i, &(a, force))| Some(entry(a.body?, m.point(a), force, [0.0; 3], ("load", i)))));
        }
        let springs = (0..self.springs).map(|i| Obj::new().put("length", m.length(i)).put("force", m.element_force(i)).build()).collect::<Vec<_>>();
        let bars = (self.springs..self.springs + self.bars).map(|i| Obj::new().put("twist", m.twist(i).to_degrees()).put("torque", m.element_force(i)).build()).collect::<Vec<_>>();
        let dampers = self.dampers.iter().map(|d| Obj::new().put("length", distance(m.point(d.a), m.point(d.b))).build()).collect::<Vec<_>>();
        let roll_centres = self
            .roll_centres
            .iter()
            .map(|&(l, r)| {
                let side = |i: usize| -> Option<(V3, V3)> {
                    let at = self.probes.get(i)?.contact?;
                    Some((m.point(at), m.point_velocity(velocities.get(i)?.as_ref()?, at)))
                };
                let at = side(l).zip(side(r)).and_then(|(l, r)| roll_centre(l, r));
                Obj::new().put("at", at.map_or(Json::Null, vec)).build()
            })
            .collect::<Vec<_>>();
        Ok(Obj::new()
            .put("t", t)
            .put("bodies", Json::Arr(bodies))
            .put("probes", Json::Arr(probes))
            .put("joints", Json::Arr(joints))
            .put("forces", Json::Arr(all))
            .put("springs", Json::Arr(springs))
            .put("dampers", Json::Arr(dampers))
            .put("antiRollBars", Json::Arr(bars))
            .put("rollCentres", Json::Arr(roll_centres))
            .put("held", forces.is_some() && determined)
            .put("balanced", forces.is_some())
            .put("determined", determined)
            .put("singular", singular)
            .put("jumped", jumped.map_or(Json::Null, Json::Bool))
            .build())
    }
}

impl Model {
    /// A frame of a motion over time.
    fn moving_frame(&self, motion: &Motion, s: &Snapshot, t: f64) -> Json {
        let m = &motion.mech;
        let degrees = |v: V3| vec(v.map(f64::to_degrees));
        let bodies = m
            .bodies
            .iter()
            .enumerate()
            .map(|(i, p)| {
                let ([v, w], [a, alpha]) = (s.velocities[i], s.accelerations[i]);
                Obj::new()
                    .put("pos", vec(p.pos))
                    .put("rot", p.rot.to_vec())
                    .put("centre", vec(s.centres[i]))
                    .put("velocity", vec(v))
                    .put("angularVelocity", degrees(w))
                    .put("acceleration", vec(a))
                    .put("angularAcceleration", degrees(alpha))
                    .put("determined", !s.loose.get(i).copied().unwrap_or(false))
                    .build()
            })
            .collect::<Vec<_>>();
        let probes = self
            .probes
            .iter()
            .map(|p| {
                let out = geometry(m, p);
                match p.contact {
                    Some(at) => out.put("contact", vec(m.point(at))).build(),
                    None => out.build(),
                }
            })
            .collect::<Vec<_>>();
        let mut all: Vec<Json> = s.forces.wrenches().iter().map(|w| entry(w.body, w.at, w.force, w.moment, ("joint", w.joint))).collect();
        all.extend(s.pushes.iter().map(|p| {
            let from = match p.from {
                Source::Load(i) => ("load", i),
                Source::Element(e) if e < self.springs => ("spring", e),
                Source::Element(e) => ("antiRollBar", e - self.springs),
                Source::Damper(k) => ("damper", k),
                Source::Gravity => ("gravity", p.body),
                Source::Inertia => ("inertia", p.body),
                Source::Tyre(k) => ("tyre", k),
                Source::Speed(k) => ("speed", k),
                Source::Torque(k) => ("torque", k),
            };
            entry(p.body, p.at, p.force, p.moment, from)
        }));
        let springs = (0..self.springs).map(|i| Obj::new().put("length", m.length(i)).put("force", m.element_force(i)).build()).collect::<Vec<_>>();
        let bars = (self.springs..self.springs + self.bars).map(|i| Obj::new().put("twist", m.twist(i).to_degrees()).put("torque", m.element_force(i)).build()).collect::<Vec<_>>();
        let dampers = s.dampers.iter().map(|&[length, speed, force]| Obj::new().put("length", length).put("speed", speed).put("force", force).build()).collect::<Vec<_>>();
        let roll_centres = self.roll_centres.iter().map(|_| Obj::new().put("at", Json::Null).build()).collect::<Vec<_>>();
        let tyres = s
            .tyres
            .iter()
            .map(|p| {
                Obj::new()
                    .put("inContact", p.in_contact)
                    .put("contact", vec(p.at))
                    .put("normal", vec(p.normal))
                    .put("forward", vec(p.forward))
                    .put("deflection", p.depth)
                    .put("load", p.load)
                    .put("force", vec([p.fx, p.fy, p.load]))
                    .put("slipRatio", p.slip_ratio)
                    .put("slipAngle", p.slip_angle.to_degrees())
                    .put("transientSlipRatio", p.transient[0])
                    .put("transientSlipAngle", p.transient[1].to_degrees())
                    .put("outside", outside(p.outside))
                    .build()
            })
            .collect::<Vec<_>>();
        let speeds = s.speeds.iter().map(|&f| Obj::new().put("force", f).build()).collect::<Vec<_>>();
        let torques = s.torques.iter().map(|&t| Obj::new().put("torque", t).build()).collect::<Vec<_>>();
        let e = s.energy;
        Obj::new()
            .put("t", t)
            .put("bodies", Json::Arr(bodies))
            .put("probes", Json::Arr(probes))
            .put("joints", Json::Arr(self.joint_entries(m, Some(&s.forces))))
            .put("forces", Json::Arr(all))
            .put("springs", Json::Arr(springs))
            .put("dampers", Json::Arr(dampers))
            .put("antiRollBars", Json::Arr(bars))
            .put("rollCentres", Json::Arr(roll_centres))
            .put("tyres", Json::Arr(tyres))
            .put("speeds", Json::Arr(speeds))
            .put("torques", Json::Arr(torques))
            .put("energy", Obj::new().put("kinetic", e.kinetic).put("potential", e.potential).put("dissipated", e.dissipated).put("contact", e.contact).put("input", e.input).build())
            .put("residual", s.residual)
            .put("held", !s.loose.contains(&true))
            .put("balanced", true)
            .put("determined", !s.loose.contains(&true))
            .put("singular", s.conditioning.1 < SINGULAR || s.passed_singular)
            .put("jumped", Json::Null)
            .build()
    }
}

/// A motion over time: frames at every `output` seconds, then a summary of the integration.
fn run_dynamic(model: Model, d: Dynamic) -> Json {
    let mech = &model.mech;
    let mut motion = Motion::new(mech.clone(), &model.masses, d.gravity);
    for &(a, f) in &model.loads {
        motion.load(a.body, mech.point(a), f);
    }
    for dm in &model.dampers {
        motion.damper(dm.a.body, mech.point(dm.a), dm.b.body, mech.point(dm.b), dm.rate);
    }
    for (j, p, f) in &model.road {
        motion.follow(*j, p.clone(), *f);
    }
    for (i, &[v, w]) in model.moving.iter().enumerate() {
        motion.set_velocity(i, v, w);
    }
    for (body, centre, axis, tyre) in &model.tyres {
        motion.tyre(*body, *centre, *axis, tyre.clone());
    }
    motion.surface(model.surface.clone());
    for (body, dir, p) in &model.speeds {
        motion.hold_speed(*body, *dir, p.clone());
    }
    for (joint, p) in &model.torques {
        motion.torque(*joint, p.clone(), 1.0);
    }
    let mut frames = Vec::with_capacity(d.frames);
    let mut error = None;
    match motion.start(d.rest, d.tolerance, d.longest, d.duration) {
        Err(e @ Error::StartVelocity { .. }) => error = Some(("badInput", 0, message(e))),
        Err(e) => error = Some(("unsolved", 0, message(e))),
        Ok(()) => {
            for k in 0..d.frames {
                let t = (k as f64 * d.output).min(d.duration);
                match motion.advance(t).and_then(|()| motion.snapshot()) {
                    Ok(s) => frames.push(model.moving_frame(&motion, &s, t)),
                    Err(e) => {
                        error = Some(("unsolved", k, message(e)));
                        break;
                    }
                }
            }
        }
    }
    let st = motion.stats();
    let summary = Obj::new()
        .put("method", "dormandPrince54")
        .put("steps", st.steps as f64)
        .put("rejected", st.rejected as f64)
        .put("evaluations", st.evaluations as f64)
        .put("shortestStep", if st.steps > 0 { st.shortest } else { 0.0 })
        .put("longestStep", st.longest)
        .put("drift", st.drift)
        .put("energyError", st.energy_error)
        .put("startChange", st.start_change.0)
        .put("tyres", Json::Arr(motion.tyre_ranges().iter().map(range).collect()))
        .put(
            "cables",
            Json::Arr(motion.cable_logs().iter().map(|c| Obj::new().put("joint", c.joint as f64).put("slackened", c.slackened as f64).put("tightened", c.tightened as f64).put("snapLoss", c.snap_loss).build()).collect()),
        )
        .build();
    let mut out = reply(frames, error);
    if let Json::Obj(o) = &mut out {
        o.push(("dynamics".to_string(), summary));
    }
    out
}

fn outside(o: Outside) -> Json {
    let names = [(o.load, "load"), (o.slip_angle, "slipAngle"), (o.slip_ratio, "slipRatio"), (o.speed, "speed"), (o.two_points, "twoPoints")];
    Json::Arr(names.iter().filter(|(on, _)| *on).map(|(_, name)| Json::from(*name)).collect())
}

/// What a tyre went through over the whole run, looked at after every time step.
fn range(r: &TyreRange) -> Json {
    Obj::new()
        .put("load", vec![r.loads[0], r.loads[1]])
        .put("slipAngle", r.slip_angle.to_degrees())
        .put("slipRatio", r.slip_ratio)
        .put("leftRoad", r.left_road)
        .put("outside", outside(r.outside))
        .build()
}

fn vec(v: V3) -> Json {
    Json::from(v.to_vec())
}

fn entry(body: usize, at: V3, force: V3, moment: V3, from: (&str, usize)) -> Json {
    Obj::new().put("body", body as f64).put("at", vec(at)).put("force", vec(force)).put("moment", vec(moment)).put("from", Obj::new().put(from.0, from.1 as f64).build()).build()
}

/// What a wheel probe reads off the geometry alone.
fn geometry(m: &Mechanism, p: &Probe) -> Obj {
    let (camber, toe) = m.bodies.get(p.body).map_or((0.0, 0.0), |pose| camber_toe(pose.rotate(p.axis)));
    Obj::new().put("camber", camber).put("toe", toe).put("caster", caster(m.point(p.lower), m.point(p.upper))).put("centre", vec(m.point(p.centre)))
}

fn message(e: Error) -> String {
    match e {
        Error::TooMuchWork => "given up: this request asks for more arithmetic than the limit allows".to_string(),
        Error::NoEquilibrium { unbalanced } => format!("the springs and loads come to rest nowhere near here ({unbalanced:.2e} left over)"),
        Error::NoInertia { body } => format!("body {body} can move in a way that has no mass or inertia behind it, and something pushes it that way: give it mass and inertia, or hold it"),
        Error::Slides { tyre } => format!("no resting position: tyre {tyre} would have to hold more than its grip (too steep a slope for the tyres)"),
        Error::StartVelocity { body, change } => format!("the starting velocities do not meet the joints, drives and held speeds: body {body} would have to change by {change:.3e} mm/s; give each body the velocity the joints and held speeds allow (a body held at a speed starts at it)"),
        Error::Stretched { joint } => format!("cable joints[{joint}] would have to stretch: the drives or joints pull it longer than its length"),
        Error::ThroughPulley { joint } => format!("a point of cable joints[{joint}] reached the next point along it, or went through it (a weight pulled into its pulley): a point pulley cannot be followed there"),
        Error::CablesUndecided => "which cables are taut at rest under the springs could not be settled".to_string(),
        Error::StepTooSmall { time } => format!("at {time:.6} s the motion is too sudden: the time step had to be cut below a billionth of the longest (a stop or damper too stiff for the masses?)"),
        e => format!("the joints cannot all be met here ({e:?})"),
    }
}

fn distance(a: V3, b: V3) -> f64 {
    [0, 1, 2].iter().map(|&k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt()
}

/// Where the two wheels' lines from the contact point to the instant centre cross, in the transverse (y, z) plane.
/// Each line is square to its contact point's velocity. `None` when they do not meet in one point.
fn roll_centre((p, v): (V3, V3), (q, w): (V3, V3)) -> Option<V3> {
    let (speed_v, speed_w) = (v[1].hypot(v[2]), w[1].hypot(w[2]));
    if speed_v < 1e-12 || speed_w < 1e-12 {
        return None;
    }
    // a y + b z = c
    let (a1, b1) = (v[1] / speed_v, v[2] / speed_v);
    let (a2, b2) = (w[1] / speed_w, w[2] / speed_w);
    let (c1, c2) = (a1 * p[1] + b1 * p[2], a2 * q[1] + b2 * q[2]);
    let x = 0.5 * (p[0] + q[0]);
    let det = a1 * b2 - a2 * b1;
    if det.abs() > 1e-9 {
        return Some([x, (c1 * b2 - c2 * b1) / det, (a1 * c2 - a2 * c1) / det]);
    }
    // one and the same line (parallel arms, level): the centre is taken midway between the wheels
    let same = (c1 - c2 * (a1 * a2 + b1 * b2).signum()).abs() < 1e-6;
    let y = 0.5 * (p[1] + q[1]);
    (same && b1.abs() > 1e-9).then(|| [x, y, (c1 - a1 * y) / b1])
}

fn reply(frames: Vec<Json>, error: Option<(&str, usize, String)>) -> Json {
    let error = error.map_or(Json::Null, |(code, frame, message)| Obj::new().put("code", code).put("frame", frame as f64).put("message", message).build());
    Obj::new().put("frames", Json::Arr(frames)).put("error", error).build()
}

pub fn reply_to(msg: &Json) -> Json {
    let mut model = match parse(msg) {
        Ok(m) => m,
        Err(message) => return reply(Vec::new(), Some(("badInput", 0, message))),
    };
    if let Some(d) = model.dynamic.take() {
        return run_dynamic(model, d);
    }
    let mut now = model.start.clone();
    let mut frames = Vec::with_capacity(model.steps);
    for n in 0..model.steps {
        let t = if model.steps > 1 { n as f64 / (model.steps - 1) as f64 } else { 0.0 };
        let mut before = None;
        if model.steps > 1 {
            before = (n > 0).then(|| (model.mech.clone(), model.loads.clone(), now.clone()));
            let goal = model.values(t);
            // the approach to the first frame and coarse sweeps are cut into small increments
            let parts = if n == 0 { 16 } else { 64usize.div_ceil(model.steps - 1) };
            if let Err(e) = model.advance(&now, &goal, parts) {
                return reply(frames, Some(("unsolved", n, message(e))));
            }
            now = goal;
        }
        if let Err(e) = model.mech.settle_cables(&model.loads) {
            return reply(frames, Some(("unsolved", n, message(e))));
        }
        let jumped = match before {
            Some((mech, loads, from)) => {
                let passed = model.watch.passed;
                let jumped = model.snapped((mech, loads), &from, &now);
                // the search for the snap walks the same ground again
                model.watch.passed = passed;
                jumped
            }
            None => Some(false),
        };
        match model.frame(t, jumped) {
            Ok(f) => frames.push(f),
            Err(e) => return reply(frames, Some(("unsolved", n, message(e)))),
        }
    }
    reply(frames, None)
}
