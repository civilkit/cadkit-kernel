//! Motion: drive an assembly through poses (`solvePoses`) and find where a driver stops (`sweepDriver`).
//!
//! A *driver* is a mate with one value a user can change without editing the model: the angle of a hinge or `angle` mate (degrees),
//! the slide of a slot or the value of a `distance` mate (mm), the drive angle of a gear, screw or rackPinion (degrees). The value
//! replaces the mate's own for one solve and is never written back. Hinge and slot values are measured from the pose the mate was
//! created at (0 = assembled pose); the other kinds keep their meaning from the mate.
//!
//! [`Runner`] works on a copy of the regenerated body and assembly (no feature is rebuilt) and warm-starts every pose from the
//! previous one, so a sweep costs one mate solve per pose. A driver a pose does not list is not driven: in the first pose it is at its
//! assembled value, later it stays where the pose before left it (a request lists every driver it wants moved).
//!
//! Contact (the default, see [`ContactOpts`]) comes from [`super::motion_contact`]: the surfaces of two components crossing, or
//! closer than the clearance, stops the motion. [`sweep`] walks a driver from one value toward another in coarse steps and bisects
//! the first blocked step to a tolerance; the stop is a mate `limit`, a `contact`, the `solver` failing, a `branchJump` of a closed
//! loop, or the end of the `range`.

use super::mate::{comp_box, solve_all, Assembly, FaceIndexScope, Xf, MOTION_DEADLINE, MOTION_SOLVE_BUDGET_EXCEEDED};
use super::motion_loop::{ANG_TOL, POS_TOL};
use super::mate_kinds::{geo, G, coupled_drivers, coupling_gap, drive_value, driver_hold, limit_violation, pinion_drive_for_slide, range_hit, restore_places, DriverHold, LimitHit, PIN_TOL};
use super::motion_contact::{Contact, Kind, Scene};
use super::{Brep, MateKind as K};
use crate::regen::{self, FeatureError};
use ck_core::linalg::Vec3;
use ck_json::{Json, Obj};
use ck_topo::body::Body;

pub const NOT_DRIVABLE: &str = "notDrivable";
pub const UNKNOWN_DRIVER: &str = "unknownDriver";

/// A driver value beyond the `min` / `max` of its mate.
pub const OUT_OF_RANGE: &str = "outOfRange";

/// Two values of one driver that the couples set from both sides agree within this, relative (`1 + |value|`).
const COUPLE_VALUE_TOL: f64 = 1e-9;

/// What a mate can be driven by: `("angle", "deg")` or `("distance", "mm")`;
/// `None` for mates that cannot be driven (the geometric ones, `limits`).
pub fn driver_kind(kind: K) -> Option<(&'static str, &'static str)> {
    match kind {
        K::Hinge | K::Revolute | K::Angle | K::Gear | K::Screw | K::RackPinion => Some(("angle", "deg")),
        K::Slot | K::Slide | K::Distance | K::Slider => Some(("distance", "mm")),
        _ => None,
    }
}

/// The drivable mates of an assembly: `[{mate, kind, unit, value}]`, `value` the
/// assembled value (0 for the kinds measured from the creation pose).
///
/// A gear, screw or rackPinion also gets `couples: [mateA, mateB]`, the drivers that move the components of its refs `a` and `b`
/// (in that order), and `ratio`, the change of `mateB`'s value per unit change of `mateA`'s (see [`coupled_drivers`]); both are
/// left out when a side is moved by no driver. A screw also gets `pitch`, its signed lead (mm per turn, left hand negative).
pub fn drivers_json(body: &Body, asm: &Assembly) -> Json {
    let mut out = vec![];
    for (i, m) in asm.mates.iter().enumerate() {
        let Some((kind, unit)) = driver_kind(m.kind) else { continue };
        let value = match m.kind {
            K::Angle => m.ext.as_ref().and_then(|e| e.angle).unwrap_or(0.0).to_degrees(),
            K::Distance => m.distance,
            _ => 0.0,
        };
        let mut o = Obj::new().put("mate", m.id.as_str()).put("kind", kind).put("unit", unit).put("value", value);
        if let Some(c) = coupled_drivers(body, asm, i) {
            let ids = [&asm.mates[c.a].id, &asm.mates[c.b].id];
            o = o.put("couples", Json::Arr(ids.iter().map(|s| Json::Str(s.to_string())).collect())).put("ratio", c.ratio);
        }
        if let (K::Screw, Some(e)) = (m.kind, m.ext.as_deref()) {
            o = o.put("pitch", if m.flip { -e.pitch } else { e.pitch });
        }
        if let (K::Slide, Some(cr)) = (m.kind, m.ext.as_deref().and_then(|e| e.creation)) {
            // the world direction a positive value moves the mover (the guide's axis, carried with the guide)
            let dt = asm.components[m.ext.as_deref().unwrap().tc].place.compose(&super::mate_kinds::inv(&cr.pt0));
            let u = dt.vec(cr.ax_t.1).normalize();
            o = o.put("axis", Json::Arr(vec![Json::Num(u.x), Json::Num(u.y), Json::Num(u.z)]));
        }
        out.push(o.build());
    }
    Json::Arr(out)
}

/// Contact checking of a request: on by default (a contact is a stop), `clearance` mm, `chord` the mesh chord height (default
/// 1e-4 of the assembly's size, between 0.002 and 0.1 mm).
#[derive(Debug, Clone, Copy)]
pub struct ContactOpts {
    pub check: bool,
    pub clearance: f64,
    pub chord: Option<f64>,
}
impl Default for ContactOpts {
    fn default() -> Self {
        ContactOpts { check: true, clearance: 0.0, chord: None }
    }
}
impl ContactOpts {
    pub fn off() -> Self {
        ContactOpts { check: false, ..Self::default() }
    }
    fn from_json(msg: &Json) -> Self {
        let mut o = ContactOpts::default();
        if let Some(b) = msg.get_bool("contact") {
            o.check = b;
        }
        if let Some(c) = msg.get_f64("clearance").filter(|c| c.is_finite() && *c >= 0.0) {
            o.clearance = c;
        }
        o.chord = msg.get_f64("chord").filter(|c| c.is_finite() && *c > 0.0);
        o
    }
}

fn default_chord(body: &Body) -> f64 {
    let (lo, hi) = body.bbox();
    ((hi - lo).len() * 1e-4).clamp(0.002, 0.1)
}

/// One solved pose.
pub struct Pose {
    /// `None` when solved; else `(error code, mate that was driven last or failed)`.
    pub error: Option<(String, Option<String>)>,
    pub places: Vec<(String, Xf)>,
    /// Every hinge's and slider's value at this pose, `(mate id, degrees or mm)`, measured from the placed parts
    /// ([`Runner::values`]); empty on a refused pose.
    pub values: Vec<(String, f64)>,
    /// The first thing the pose touches (a crossing before a near miss), when contact checking is on.
    pub contact: Option<ContactInfo>,
    /// The pose drives both sides of a gear, rackPinion or screw (or one side of one whose other side is fixed or set by the
    /// coupling's own drive) to values the coupling cannot join.
    pub conflict: Option<CouplingConflict>,
    /// A refused pose of a closed loop: the mates that miss the most (largest first; `mates` on the wire, left out when empty).
    /// A refused stretch: the stretch mate, then the mates involved.
    pub mates: Vec<String>,
    /// The display-only stretches of this pose (`stretch` mates; `places[k].stretch` on the wire). Empty without stretch mates.
    pub stretch: Vec<super::motion_stretch::Stretched>,
    /// Why a stretch refused the pose (`detail` on the wire; only with a stretch refusal).
    pub detail: Option<String>,
}

/// A pose refused because it holds both sides of a coupling (gear, rackPinion, screw) at values the coupling cannot join: the
/// coupling turns one side from the other, so only one side may be driven. In a reply: `mates` (the two drives, the side the
/// coupling leads from first), `coupling` and `detail`, next to `error: "mateConflict"`.
#[derive(Debug, Clone, PartialEq)]
pub struct CouplingConflict {
    pub coupling: String,
    pub mates: Vec<String>,
    pub detail: String,
}

impl CouplingConflict {
    fn put(&self, o: Obj) -> Obj {
        o.put("mates", Json::Arr(self.mates.iter().map(|s| Json::Str(s.clone())).collect())).put("coupling", self.coupling.as_str()).put("detail", self.detail.as_str())
    }
}

#[derive(Debug, Clone)]
pub struct ContactInfo {
    pub a: String,
    pub b: String,
    pub kind: Kind,
    pub distance: f64,
    pub at: [f64; 3],
}

fn contact_info(scene: &Scene, c: &Contact) -> ContactInfo {
    let name = |k: usize| if k < scene.components() { scene.id(k).to_string() } else { "(fixed scenery)".to_string() };
    ContactInfo { a: name(c.a), b: name(c.b), kind: c.kind, distance: c.distance, at: [c.at.x, c.at.y, c.at.z] }
}

impl ContactInfo {
    pub fn to_json(&self) -> Json {
        Obj::new()
            .put("a", self.a.as_str())
            .put("b", self.b.as_str())
            .put("kind", if self.kind == Kind::Cross { "contact" } else { "near" })
            .put("distance", self.distance)
            .put("at", Json::Arr(self.at.iter().map(|v| Json::Num(*v)).collect()))
            .build()
    }
}

impl Pose {
    pub fn to_json(&self) -> Json {
        let places = self
            .places
            .iter()
            .enumerate()
            .map(|(k, (id, p))| {
                let o = Obj::new().put("id", id.as_str()).put("place", regen::frame_json(&p.to_xform().to_frame()));
                match self.stretch.iter().find(|s| s.part == k) {
                    Some(s) => o.put("stretch", s.to_json()).build(),
                    None => o.build(),
                }
            })
            .collect();
        let mut o = Obj::new().put("ok", self.error.is_none()).put("places", Json::Arr(places));
        if self.error.is_none() {
            let values = self.values.iter().fold(Obj::new(), |o, (id, v)| o.put(id.as_str(), *v));
            o = o.put("values", values.build());
        }
        if let Some((code, mate)) = &self.error {
            o = o.put("error", code.as_str());
            if let Some(m) = mate {
                o = o.put("mate", m.as_str());
            }
            if !self.mates.is_empty() && self.conflict.is_none() {
                o = o.put("mates", Json::Arr(self.mates.iter().map(|m| Json::Str(m.clone())).collect()));
            }
            if let (Some(d), None) = (&self.detail, &self.conflict) {
                o = o.put("detail", d.as_str());
            }
        }
        if let Some(c) = &self.contact {
            o = o.put("contact", c.to_json());
        }
        if let Some(c) = &self.conflict {
            o = c.put(o);
        }
        o.build()
    }
}

/// Which mates lie on a closed loop of components (the fixed ones count as one ground). Mates between the same two components
/// are one connection, so a hinge with its own stop or limit mate is not a loop.
pub(super) fn loop_mates(br: &Brep) -> Vec<bool> {
    let asm = &br.asm;
    // the fixed parts and the world (the target of a joint to a connector on no part) are one node, past the components
    let ground = asm.components.len();
    let node = |k: usize| if k >= ground || asm.components[k].fixed { ground } else { k };
    let ends: Vec<Option<(usize, usize)>> = asm
        .mates
        .iter()
        .map(|m| {
            let t = match m.ext.as_deref() {
                Some(e) => Some(e.tc),
                None => br.component_of(&m.target),
            }?;
            Some((node(m.mover), node(t)))
        })
        .collect();
    let norm = |(a, b): (usize, usize)| if a < b { (a, b) } else { (b, a) };
    (0..asm.mates.len())
        .map(|i| {
            let Some(pair) = ends[i].map(norm) else { return true };
            // union-find over every other connection
            let mut up: Vec<usize> = (0..=ground).collect();
            fn root(up: &mut [usize], mut x: usize) -> usize {
                while up[x] != x {
                    up[x] = up[up[x]];
                    x = up[x];
                }
                x
            }
            for (j, e) in ends.iter().enumerate() {
                let Some(e) = e else { continue };
                if j == i || norm(*e) == pair {
                    continue;
                }
                let (a, b) = (root(&mut up, e.0), root(&mut up, e.1));
                up[a] = b;
            }
            root(&mut up, pair.0) == root(&mut up, pair.1)
        })
        .collect()
}

/// A working copy of an assembly that is driven from pose to pose.
pub struct Runner {
    pub br: Brep,
    natural: Vec<Natural>,
    mates: Vec<(String, K, usize)>,
    /// Per mate: it lies on a closed loop of mates (a cycle through the mover and the target, the fixed components as one).
    on_loop: Vec<bool>,
    /// Why the last [`Runner::solve`] was refused, when it held both sides of a coupling ([`CouplingConflict`]).
    pub conflict: Option<CouplingConflict>,
    /// The mates the last refused pose misses most (a closed loop that does not close), largest first.
    pub loop_conflict: Vec<String>,
    /// The face names of `br.body`, indexed once: the poses only move components, so the names never change.
    faces: Option<std::sync::Arc<ck_topo::body::FaceIndex>>,
    /// Why the last [`Runner::solve`] ran out of its work budget ([`MOTION_SOLVE_BUDGET_EXCEEDED`]): one sentence naming what was
    /// still moving (`detail` on the wire).
    pub budget_detail: Option<String>,
    /// Host clock reading (ms) past which no further pose of this request is solved (the request's budget, [`Budgets::request_ms`]);
    /// `None`: no limit or no host clock.
    request_deadline: Option<f64>,
    request_ms: f64,
    /// Per mate: a hinge's (or revolute's) value in degrees counted in whole turns, as last set or turned (`None`: not a hinge,
    /// or not measured); its measured value only knows half a turn either way. A `couple` follower is computed from its leader's.
    turn: Vec<Option<f64>>,
    /// The values the last pose set, its couples' and carried followers' included.
    last_set: Vec<(String, f64)>,
    /// The values the last pose that solved set (to measure how far a pose moves the drives).
    prev_set: Vec<(String, f64)>,
    /// The parts that are not fixed a `symmetric` mate touches (its mover, its target, its mirror face's part): a hinge on one
    /// of them is never taken as holding its value (see [`Runner::turn_of`]; `on_loop` does not see the mirror face).
    sym_parts: Vec<usize>,
}

/// `x` (degrees) brought into (-180, 180].
fn wrap180(x: f64) -> f64 {
    let y = x.rem_euclid(360.0);
    if y > 180.0 { y - 360.0 } else { y }
}

/// Work budgets of a motion request (`solvePoses`, `sweepDriver`), so a pose the solver cannot settle is refused with
/// [`MOTION_SOLVE_BUDGET_EXCEEDED`] instead of running on. Defaults: [`pose_work_for`] the assembly's parts in units of solver work
/// and [`DEFAULT_POSE_MS`] per pose, [`DEFAULT_REQUEST_MS`] for the whole request (wire `poseTimeMs`, `requestTimeMs`; `0` =
/// unlimited). The time budgets need a host clock (the wasm worker has one; native callers that install none, and the gate's
/// clock that always reads 0, are bounded by the work count alone). After [`BUDGET_STOP_AFTER`] poses in a row out of budget, or
/// once the request's own budget has run out, the rest of a `solvePoses` request is refused without being solved.
#[derive(Debug, Clone, Copy)]
pub struct Budgets {
    /// Units of solver work per pose; `None`: [`pose_work_for`] the assembly; `Some(0)`: no cap.
    pub pose_work: Option<usize>,
    pub pose_ms: f64,
    pub request_ms: f64,
}
impl Default for Budgets {
    fn default() -> Self {
        Budgets { pose_work: None, pose_ms: DEFAULT_POSE_MS, request_ms: DEFAULT_REQUEST_MS }
    }
}
impl Budgets {
    fn from_json(msg: &Json) -> Self {
        let mut b = Budgets::default();
        if let Some(ms) = msg.get_f64("poseTimeMs").filter(|v| v.is_finite()) {
            b.pose_ms = ms.max(0.0);
        }
        if let Some(ms) = msg.get_f64("requestTimeMs").filter(|v| v.is_finite()) {
            b.request_ms = ms.max(0.0);
        }
        b
    }
}

/// Most solver work one pose may take ([`Assembly::pose_work`]: one unit per component solve plus one per least-squares iteration
/// in it, plus [`super::mate::MOVE_WORK`] per solve that moves its part): [`POSE_WORK_PER_PART`] per component, at least
/// [`POSE_WORK_MIN`]. The per-component move budget (1000 moves per component) alone allowed a pose that never settles 1000
/// passes over every part per part: half an hour natively on a 162-part engine, 10 to 20 s on a dozen parts. A pose that settles
/// needs far less: the 162-part engine's 361-pose crank study at most 12,706 units in one pose before the moves were weighted
/// (at most 95 moves, so under 13,700 now; 85 per part; the budget there is 97,200), small assemblies a few hundred. A small
/// assembly that creeps now stops within a fraction of a second, natively and in the gate.
pub fn pose_work_for(components: usize) -> usize {
    (POSE_WORK_PER_PART * components).max(POSE_WORK_MIN)
}
/// See [`pose_work_for`].
pub const POSE_WORK_PER_PART: usize = 600;
/// See [`pose_work_for`].
pub const POSE_WORK_MIN: usize = 3_000;
/// Poses in a row refused out of their work budget after which the rest of a `solvePoses` request is refused unsolved (a study of a
/// pose the parts cannot reach ends in seconds, not after every pose ran into its own budget).
pub const BUDGET_STOP_AFTER: usize = 3;
/// Default wall-clock budget of one pose's solve, ms (`poseTimeMs`).
pub const DEFAULT_POSE_MS: f64 = 10_000.0;
/// Default wall-clock budget of a whole `solvePoses` or `sweepDriver` request, ms (`requestTimeMs`): the poses after it runs out
/// are refused without being solved.
pub const DEFAULT_REQUEST_MS: f64 = 600_000.0;

/// Rounds of carrying `couple` followers whose free leader the parts turned (see [`Runner::solve_pose`]); a pose whose followers
/// have not settled by then is refused.
const CARRY_ROUNDS: usize = 3;

/// A `couple` whose free leader the solve turned while its follower stayed off the couple's value.
#[derive(Debug, Clone)]
struct Drift {
    couple: usize,
    /// The leader's value before the solve and now, in its pose unit.
    before: f64,
    after: f64,
    /// The follower's value for the leader's, and where it is.
    want: f64,
    got: f64,
}

/// Why a free `couple` leader's follower cannot be carried (see [`Runner::drifted_leaders`]).
#[derive(Debug, Clone, Copy)]
enum CarryStop {
    /// The leader's whole turns, as what turned it gives them, disagree with where the parts put it.
    Disagree,
    /// The leader was turned (or the pose moved a drive) by something whose whole turns are not known (see [`Runner::turn_of`]).
    Unknown,
    /// The leader's value (whole turns counted) is outside the rows of the couple's table, which has no period.
    Outside(f64),
}

/// A hinge's turn in one pose (see [`Runner::turn_of`]).
enum Turn {
    Known(f64),
    Disagree,
    Unknown,
}

/// Natural (undriven) values of the mates, restored when a pose does not list them.
struct Natural {
    angle: Option<f64>,
}

impl Runner {
    pub fn new(body: &Body, asm: &Assembly) -> Runner {
        let mut br = Brep::new();
        br.body = Some(body.clone());
        br.asm = asm.clone();
        // a closed loop converges over many small moves
        br.asm.move_budget = 1000;
        br.asm.soft = true;
        // closed loops are solved jointly, and every pose is checked before it is returned (see `motion_loop`)
        br.asm.joint_loops = true;
        // every pose is bounded (the default budgets; a request sets its own with `set_budgets`)
        br.asm.pose_work = pose_work_for(br.asm.components.len());
        br.asm.pose_ms = DEFAULT_POSE_MS;
        let natural = asm.mates.iter().map(|m| Natural { angle: m.ext.as_ref().and_then(|e| e.angle) }).collect();
        let mates = asm.mates.iter().map(|m| (m.id.clone(), m.kind, m.mover)).collect();
        let faces = br.body.as_ref().map(|b| std::sync::Arc::new(ck_topo::body::FaceIndex::new(b)));
        let on_loop = {
            let _ix = br.body.as_ref().map(|b| FaceIndexScope::open(b, faces.clone()));
            loop_mates(&br)
        };
        let n = br.asm.mates.len();
        let sym_parts: Vec<usize> = {
            let _ix = br.body.as_ref().map(|b| FaceIndexScope::open(b, faces.clone()));
            br.asm
                .mates
                .iter()
                .filter(|m| m.kind == K::Symmetric)
                .flat_map(|m| {
                    let e = m.ext.as_deref();
                    [Some(m.mover), e.map(|e| e.tc), br.component_of(&m.target), e.and_then(|e| e.c.as_deref()).and_then(|c| br.component_of(c))]
                })
                .flatten()
                // (a fixed part is left out: a hinge on the ground whose mover no `symmetric` mate touches still holds its value)
                .filter(|&c| !br.asm.components[c].fixed)
                .collect()
        };
        let mut run = Runner { br, natural, mates, on_loop, conflict: None, loop_conflict: vec![], faces, budget_detail: None, request_deadline: None, request_ms: 0.0, turn: vec![None; n], last_set: vec![], prev_set: vec![], sym_parts };
        run.sync_turns();
        run
    }
    /// Apply the work budgets of a request (see [`Budgets`]); the request's clock starts now.
    pub fn set_budgets(&mut self, b: &Budgets) {
        self.br.asm.pose_work = b.pose_work.unwrap_or_else(|| pose_work_for(self.br.asm.components.len()));
        self.br.asm.pose_ms = b.pose_ms;
        self.request_ms = b.request_ms;
        self.request_deadline = if b.request_ms > 0.0 { ck_core::budget::mark().map(|t| t + b.request_ms) } else { None };
    }
    /// Run `f` with the face names of the working body answered from the runner's index (see [`FaceIndexScope`]).
    fn indexed<R>(&mut self, f: impl FnOnce(&mut Runner) -> R) -> R {
        let _ix = self.br.body.as_ref().map(|b| FaceIndexScope::open(b, self.faces.clone()));
        f(self)
    }
    /// The drivable mate `id`, as an index, or `(code, id)` for an unknown or undrivable one.
    pub fn driver(&self, id: &str) -> Result<usize, (String, String)> {
        let Some(i) = self.mates.iter().position(|m| m.0 == id) else { return Err((UNKNOWN_DRIVER.into(), id.into())) };
        if driver_kind(self.mates[i].1).is_none() {
            return Err((NOT_DRIVABLE.into(), id.into()));
        }
        Ok(i)
    }
    fn set_drive(&mut self, mate: usize, value: Option<f64>) {
        let m = &mut self.br.asm.mates[mate];
        // (a plain distance mate has no extension: its value is the mate's own)
        if m.kind == K::Distance {
            // (a distance the pose does not list stays where the pose before left it, as hinges and slots do)
            if let Some(v) = value {
                m.distance = v;
            }
            return;
        }
        let Some(e) = m.ext.as_deref_mut() else { return };
        // a driver the pose does not list is not driven: a hinge or slot holds the value it has (see `solve`), the others follow their mates
        match m.kind {
            K::Hinge | K::Revolute => e.drive = value.map(f64::to_radians),
            K::Slot | K::Slide | K::Slider => e.drive = value,
            K::Gear | K::Screw | K::RackPinion => e.angle = value.map(f64::to_radians).or(self.natural[mate].angle),
            K::Angle => e.angle = value.map(f64::to_radians).or(self.natural[mate].angle),
            _ => {}
        }
    }
    /// Solve one pose from the current state. The error is `(code, driver last set)`.
    pub fn solve(&mut self, pose: &[(String, f64)]) -> Result<(), (String, Option<String>)> {
        self.budget_detail = None;
        // a value that is not a number (NaN, an infinity) is refused before anything moves
        if let Some((id, v)) = pose.iter().find(|(_, v)| !v.is_finite()) {
            self.conflict = None;
            self.loop_conflict.clear();
            self.budget_detail = Some(format!("The pose sets {id} to {v}, which is not a finite number, so it was not solved. Give {id} a number."));
            return Err((crate::regen::codes::INVALID_VALUE.to_string(), Some(id.clone())));
        }
        // the request's budget (one clock reading per pose, only when the request has a limit and the host a clock)
        if let Some(d) = self.request_deadline {
            if ck_core::budget::mark().is_some_and(|t| t > d) {
                self.conflict = None;
                self.loop_conflict.clear();
                self.budget_detail = Some(format!(
                    "This request's time budget ({} ms) ran out before this pose was solved: an earlier pose took too long. Ask for fewer poses, or drive another mate.",
                    self.request_ms
                ));
                return Err((MOTION_SOLVE_BUDGET_EXCEEDED.to_string(), None));
            }
        }
        // every component's state before its first move is kept, so a refused pose is undone exactly (geometry and placement, bit
        // for bit): the next pose starts where it would have without it
        let dist: Vec<f64> = self.br.asm.mates.iter().map(|m| m.distance).collect();
        self.br.asm.undo = Some(vec![]);
        let mut r = self.indexed(|run| run.solve_pose(pose));
        if let Err((code, mate)) = &r {
            // a pose refused by its solve in an assembly with limits: solved again with the limits off, from where it started; one
            // that then passes a limit was held back by it (the drive and the limit move the part in turn, so it runs out of
            // budget or ends in a conflict): a conflict naming the limit
            if (code == "mateConflict" || code == MOTION_SOLVE_BUDGET_EXCEEDED) && self.conflict.is_none() && has_limits(&self.br.asm) {
                if let Some(hit) = self.limit_fight(pose) {
                    let unit = if hit.of_angle { " degrees" } else { " mm" };
                    let mate = mate.clone();
                    self.loop_conflict = vec![hit.mate.clone()];
                    self.budget_detail = Some(format!(
                        "This pose pushes the parts past the {} of {} ({}{unit}): the limit holds them back, so the pose is refused. Drive to a value inside the limit.",
                        hit.bound, hit.mate, hit.value
                    ));
                    r = Err(("mateConflict".to_string(), mate));
                }
            }
            super::mate::undo(&mut self.br);
            for (m, d) in self.br.asm.mates.iter_mut().zip(dist) {
                m.distance = d;
            }
        } else {
            self.note_turns();
        }
        self.br.asm.undo = None;
        r
    }
    /// The limit a refused pose passes: the pose solved again from where it started with the limits off; `None` when it does not
    /// settle without them either, or settles inside them. The parts are put back where the pose started (the journal is open).
    fn limit_fight(&mut self, pose: &[(String, f64)]) -> Option<LimitHit> {
        let (conflict, loops, detail) = (self.conflict.take(), std::mem::take(&mut self.loop_conflict), self.budget_detail.take());
        super::mate::undo(&mut self.br);
        self.br.asm.skip_limits = true;
        let ok = self.indexed(|run| run.solve_pose(pose)).is_ok();
        let hit = if ok { self.indexed(|r| limit_violation(&r.br)) } else { None };
        self.br.asm.skip_limits = false;
        super::mate::undo(&mut self.br);
        (self.conflict, self.loop_conflict, self.budget_detail) = (conflict, loops, detail);
        hit
    }
    fn solve_pose(&mut self, pose: &[(String, f64)]) -> Result<(), (String, Option<String>)> {
        self.conflict = None;
        // `couple` relations: a follower takes ratio x leader + offset (or its table's value) from a driven leader, and the leader
        // is found from a driven follower (chains settle in a few passes)
        let full = self.couple_pose(pose, &[])?;
        // `couple` leaders the pose leaves free (a gear's follower, a hinge on a closed loop, a hinge that holds its value): their
        // value before the solve, counted in whole turns (see `turn`), to check their followers after it
        self.sync_turns();
        // a leader whose swing the mechanism bounds inside a half turn ([`Runner::swing_bounded`]) set half a turn or more from
        // where it is: no motion of the parts takes it there (its follower would take whole turns it never makes)
        for ci in 0..self.br.asm.couples.len() {
            let c = &self.br.asm.couples[ci];
            let Some(li) = self.mate_index(&c.leader).filter(|&i| self.mates[i].1 == K::Hinge) else { continue };
            let (Some(v), Some(b)) = (full.iter().find(|(id, _)| *id == c.leader).map(|p| p.1), self.turn[li]) else { continue };
            if (v - b).abs() >= 180.0 && self.turns_matter(ci) && self.swing_bounded(li) {
                let detail = format!(
                    "{} swings less than half a turn either way however the parts move, so it cannot be turned from {b:.4} to {v:.4} and {} cannot take the whole turns it gives {}: set {} within half a turn of where it is",
                    c.leader, c.id, c.follower, c.leader
                );
                let id = c.id.clone();
                self.conflict = Some(CouplingConflict { coupling: c.id.clone(), mates: vec![c.leader.clone(), c.follower.clone()], detail });
                self.loop_conflict.clear();
                self.budget_detail = None;
                return Err(("mateConflict".to_string(), Some(id)));
            }
        }
        let free_leaders: Vec<(usize, f64)> = (0..self.br.asm.couples.len())
            .filter(|&ci| !full.iter().any(|(id, _)| *id == self.br.asm.couples[ci].leader))
            .filter_map(|ci| self.leader_value(ci).map(|v| (ci, v)))
            .collect();
        self.last_set = full.clone();
        self.solve_drives(&full)?;
        // a free leader the parts turned carries its follower: the follower is set to the couple's value for where the leader now
        // is, and the pose solved again from there (the leader stays free), until every such follower sits on its couple; one
        // that does not (the follower's parts turn the leader again, or the pose cannot take the follower's value) is refused
        let mut carried: Vec<(usize, f64)> = vec![];
        for round in 0..=CARRY_ROUNDS {
            let drift = match self.drifted_leaders(&free_leaders) {
                Ok(d) => d,
                Err(why) => {
                    let (ci, code, detail) = {
                        let (ci, _) = why;
                        let c = &self.br.asm.couples[ci];
                        match why.1 {
                            CarryStop::Outside(after) => {
                                let t = c.table.as_ref().unwrap();
                                (ci, OUT_OF_RANGE, format!(
                                    "the parts turn {} to {after}, outside the rows of the table of {} ({} to {}), so {} has no value there: drive {} back inside them",
                                    c.leader, c.id, t.x[0], t.x[t.x.len() - 1], c.follower, c.leader
                                ))
                            }
                            CarryStop::Disagree => (ci, "mateConflict", format!(
                                "the parts turn {} through a gear, rack or screw to where the turn of what drives it does not put it (a gear knows the angle of a wheel it is turned from only within a turn), so how many whole turns it made cannot be told and {} cannot carry {} with it: drive {} itself",
                                c.leader, c.id, c.follower, c.leader
                            )),
                            CarryStop::Unknown => (ci, "mateConflict", format!(
                                "the parts turn {}, and how many whole turns it made is known only when the pose or a couple sets it, a rack's slide turns it (a pinion with a hinge of its own), a gear's own drive turns it, or gears turn it from one of these (wheels on fixed parts); it was turned another way (a closed loop, a hinge on a moving part, a screw), so {} cannot carry {} with it: drive {} itself",
                                c.leader, c.id, c.follower, c.leader
                            )),
                        }
                    };
                    let c = &self.br.asm.couples[ci];
                    let id = c.id.clone();
                    self.conflict = Some(CouplingConflict { coupling: c.id.clone(), mates: vec![c.leader.clone(), c.follower.clone()], detail });
                    self.loop_conflict.clear();
                    self.budget_detail = None;
                    return Err((code.to_string(), Some(id)));
                }
            };
            let Some(first) = drift.first() else { return Ok(()) };
            let refuse = |run: &mut Runner, d: &Drift| {
                let c = &run.br.asm.couples[d.couple];
                let id = c.id.clone();
                let detail = if (d.after - d.before).abs() > 1e-9 {
                    format!(
                        "the parts turn {} from {:.4} to {:.4}, but this pose does not drive it, and {} could not carry {} with it: drive {} instead",
                        c.leader, d.before, d.after, c.id, c.follower, c.leader
                    )
                } else {
                    format!(
                        "{} is at {:.4}, off the {:.4} that {} gives for {} at {:.4}, and this pose could not carry it there: drive {} instead",
                        c.follower, d.got, d.want, c.id, c.leader, d.after, c.leader
                    )
                };
                run.conflict = Some(CouplingConflict { coupling: c.id.clone(), mates: vec![c.leader.clone(), c.follower.clone()], detail });
                run.loop_conflict.clear();
                run.budget_detail = None;
                Err(("mateConflict".to_string(), Some(id)))
            };
            if round == CARRY_ROUNDS {
                return refuse(self, first);
            }
            for d in &drift {
                match carried.iter_mut().find(|(ci, _)| *ci == d.couple) {
                    Some(c) => c.1 = d.want,
                    None => carried.push((d.couple, d.want)),
                }
            }
            // a carried follower that leads a carried couple sets that couple's follower going forward (from its new value, not
            // the one the drift was measured from): a chain is carried in its order
            let couples = &self.br.asm.couples;
            let fols: Vec<String> = carried.iter().map(|(ci, _)| couples[*ci].follower.clone()).collect();
            carried.retain(|(ci, _)| !fols.contains(&couples[*ci].leader));
            let mut again: Vec<(String, f64)> = pose.to_vec();
            again.extend(carried.iter().map(|(ci, v)| (self.br.asm.couples[*ci].follower.clone(), *v)));
            let skip: Vec<usize> = carried.iter().map(|c| c.0).collect();
            let solved = match self.couple_pose(&again, &skip) {
                Ok(full) => {
                    self.last_set = full.clone();
                    self.solve_drives(&full)
                }
                Err(e) => Err(e),
            };
            if solved.is_err() {
                let first = first.clone();
                return refuse(self, &first);
            }
        }
        Ok(())
    }
    /// One solve of the pose `pose` (with its couple values filled in): the drives set, the parts solved, the couples that it sets
    /// from both sides checked.
    fn solve_drives(&mut self, pose: &[(String, f64)]) -> Result<(), (String, Option<String>)> {
        self.conflict = None;
        let mut first = None;
        let mut last = None;
        self.br.asm.frozen.clear();
        self.conflict = None;
        self.loop_conflict.clear();
        // the drive that holds each frozen component (to name it when a coupling is held from both sides)
        let mut held_by: Vec<Option<usize>> = vec![None; self.br.asm.components.len()];
        // a hinge or slot the pose does not list holds the value it has now (read before anything moves), so the component
        // still turns / slides with its parent; one on a closed loop stays free, the loop decides where it goes
        let held: Vec<Option<f64>> = (0..self.mates.len())
            .map(|i| {
                let listed = pose.iter().any(|(id, _)| *id == self.mates[i].0);
                if listed || !matches!(self.mates[i].1, K::Hinge | K::Slot | K::Slide | K::Revolute | K::Slider) || self.on_loop[i] {
                    return None;
                }
                drive_value(&self.br, &self.br.asm.mates[i])
            })
            .collect();
        // a slide that is the rack of a rack and pinion: the pinion's hinge takes the turn that agrees with it (unless the pose
        // drives that hinge or the coupling itself)
        let mut pinion: Vec<Option<f64>> = vec![None; self.mates.len()];
        for (id, v) in pose {
            let Some(i) = self.mates.iter().position(|m| m.0 == *id) else { continue };
            if !matches!(self.mates[i].1, K::Slot | K::Distance) {
                continue;
            }
            if let Some((h, deg)) = pinion_drive_for_slide(&self.br, i, *v) {
                if !pose.iter().any(|(p, _)| *p == self.mates[h].0) {
                    pinion[h] = Some(deg);
                }
            }
        }
        for i in 0..self.mates.len() {
            if driver_kind(self.mates[i].1).is_none() {
                continue;
            }
            if let Some(deg) = pinion[i] {
                self.set_drive(i, Some(deg));
                self.br.asm.frozen.push(self.mates[i].2);
                held_by[self.mates[i].2].get_or_insert(i);
                first.get_or_insert(self.mates[i].2);
                continue;
            }
            let v = pose.iter().find(|(id, _)| *id == self.mates[i].0).map(|(_, v)| *v);
            if let (None, Some(h)) = (v, held[i]) {
                let hold = if matches!(self.mates[i].1, K::Hinge | K::Revolute) { h.to_degrees() } else { h };
                self.set_drive(i, Some(hold));
                self.br.asm.frozen.push(self.mates[i].2);
                held_by[self.mates[i].2].get_or_insert(i);
                continue;
            }
            if let (Some(x), false) = (v, self.br.asm.skip_limits) {
                // a joint range refuses a value beyond it (`sweepDriver` reports it as a `limit` stop)
                if range_hit(&self.br.asm.mates[i], x).is_some() {
                    return Err((OUT_OF_RANGE.to_string(), Some(self.mates[i].0.clone())));
                }
            }
            self.set_drive(i, v);
            if v.is_some() {
                first.get_or_insert(self.mates[i].2);
                last = Some(self.mates[i].0.clone());
                // a hinge or slot is driven by placing its mover; the others then settle around it
                if matches!(self.mates[i].1, K::Hinge | K::Slot | K::Slide | K::Revolute | K::Slider) {
                    self.br.asm.frozen.push(self.mates[i].2);
                    held_by[self.mates[i].2].get_or_insert(i);
                }
            }
        }
        // a driven connector joint with a side that can move as a body needs no solve (the pass below only ever moves the `a` side of a joint, so it
        // cannot take a part that has to follow from the other side)
        let r: Result<(), FeatureError> = if self.move_driven(pose) { Ok(()) } else { solve_all(&mut self.br, first.unwrap_or(0)) };
        if let Err(e) = &r {
            if let Some((_, Json::Arr(a))) = e.params.iter().find(|(k, _)| k == "mates") {
                self.loop_conflict = a.iter().filter_map(|m| m.as_str().map(str::to_string)).collect();
            }
            if e.code == MOTION_SOLVE_BUDGET_EXCEEDED {
                self.budget_detail = e.params.iter().find(|(k, _)| k == "detail").and_then(|(_, d)| d.as_str().map(str::to_string));
            }
        }
        r.map_err(|e| (e.code.to_string(), last))?;
        if let Some(c) = self.held_coupling(&held_by) {
            let fol_mate = c.mates.last().cloned();
            self.conflict = Some(c);
            return Err(("mateConflict".to_string(), fol_mate));
        }
        if let Some(c) = self.couple_check(pose) {
            let id = c.coupling.clone();
            self.conflict = Some(c);
            return Err(("mateConflict".to_string(), Some(id)));
        }
        Ok(())
    }
    /// A pose that drives only connector revolutes and sliders of an assembly without couples, applied by moving the parts
    /// ([`super::motion_loop::move_sides`]) and checked (every mate and limit, and every driven value). `false`: not such a pose
    /// or not reached that way; the parts are where the pose started.
    fn move_driven(&mut self, pose: &[(String, f64)]) -> bool {
        if pose.is_empty() || !self.br.asm.couples.is_empty() {
            return false;
        }
        let mut driven = vec![];
        for (id, v) in pose {
            let Some(i) = self.mates.iter().position(|m| m.0 == *id) else { return false };
            match self.mates[i].1 {
                K::Revolute => driven.push((i, v.to_radians())),
                K::Slider => driven.push((i, *v)),
                _ => return false,
            }
        }
        let ok = super::motion_loop::move_sides(&mut self.br, &driven)
            && super::motion_loop::verify(&self.br).is_ok()
            && driven.iter().all(|&(i, want)| {
                let m = &self.br.asm.mates[i];
                drive_value(&self.br, m).is_some_and(|got| {
                    let off = got - want;
                    if m.kind == K::Revolute { off.sin().atan2(off.cos()).abs() <= ANG_TOL } else { off.abs() <= POS_TOL }
                })
            });
        if !ok {
            super::mate::undo(&mut self.br);
        }
        ok
    }
    /// The measured value of drivable mate `id` in its pose unit (degrees for a hinge or revolute, mm otherwise) and that unit's
    /// tolerance; `None` for a mate that is not placed by a drive of its own.
    fn measure(&self, id: &str) -> Option<(f64, f64)> {
        let i = self.mates.iter().position(|m| m.0 == id)?;
        let m = &self.br.asm.mates[i];
        let v = drive_value(&self.br, m)?;
        Some(match m.kind {
            K::Hinge | K::Revolute => (v.to_degrees(), ANG_TOL.to_degrees()),
            _ => (v, POS_TOL),
        })
    }
    /// The `couple`s whose leader the pose does not set (`free`: couple index, leader value before the solve, counted in whole
    /// turns) whose follower is off the couple's value for where the leader now is (beyond the tolerance of its unit), whether
    /// the leader moved or not: the follower must be carried there. The leader's value now counts its whole turns
    /// ([`Runner::turned`]), so a couple whose ratio is not a whole number gives the same follower as driving the leader there
    /// would (a crank past 180 degrees carrying a 2:1 camshaft, a gear turning its partner past half a turn in one pose).
    /// `Err`: a couple whose follower cannot be carried: its leader was turned through a gear, rack or screw to where the turn
    /// of what drives it does not put it ([`CarryStop::Disagree`]); on a couple that depends on whole turns, through a turn that
    /// is not followed, when the leader or any drive moved in this pose ([`CarryStop::Unknown`]); or its
    /// leader is outside the rows of its table ([`CarryStop::Outside`]).
    fn drifted_leaders(&self, free: &[(usize, f64)]) -> Result<Vec<Drift>, (usize, CarryStop)> {
        let diff = |a: f64, b: f64, hinge: bool| if hinge { let d = (a - b).rem_euclid(360.0); d.min(360.0 - d) } else { (a - b).abs() };
        let mut out = vec![];
        for &(ci, before) in free {
            let c = &self.br.asm.couples[ci];
            let Some((now, _)) = self.measure(&c.leader) else { continue };
            let after = match self.mate_index(&c.leader).filter(|&i| self.is_hinge_at(i)) {
                None => now,
                Some(li) => {
                    let dm = wrap180(now - before);
                    match self.turn_of(li, before, true) {
                        Turn::Known(a) => a,
                        // (the parts are not where the turn puts the leader: refused whatever the couple)
                        Turn::Disagree => return Err((ci, CarryStop::Disagree)),
                        // (a turn that is not followed can be any number of turns, however small it looks: refused once anything
                        // moves)
                        Turn::Unknown if self.turns_matter(ci) && (dm.abs() > 1e-6 || self.driven_jump() > 1e-9) => {
                            return Err((ci, CarryStop::Unknown))
                        }
                        _ => before + dm,
                    }
                }
            };
            let Some((got, ftol)) = self.measure(&c.follower) else { continue };
            // (a leader outside the rows of a table without a period: refused as driving it there is)
            let Some(want) = c.follow(after) else { return Err((ci, CarryStop::Outside(after))) };
            if !(diff(got, want, self.is_hinge(&c.follower)) <= ftol) {
                out.push(Drift { couple: ci, before, after, want, got });
            }
        }
        Ok(out)
    }
    fn is_hinge(&self, id: &str) -> bool {
        self.mate_index(id).is_some_and(|i| self.is_hinge_at(i))
    }
    fn is_hinge_at(&self, i: usize) -> bool {
        matches!(self.mates[i].1, K::Hinge | K::Revolute)
    }
    fn mate_index(&self, id: &str) -> Option<usize> {
        self.mates.iter().position(|m| m.0 == id)
    }
    /// Couple `ci`'s leader value before the pose: a hinge's counted in whole turns ([`Runner::turn`]), another's as measured.
    fn leader_value(&self, ci: usize) -> Option<f64> {
        let id = &self.br.asm.couples[ci].leader;
        match self.mate_index(id) {
            Some(i) if self.is_hinge_at(i) => self.turn[i],
            _ => self.measure(id).map(|m| m.0),
        }
    }
    /// The follower of couple `ci` depends on its leader's whole turns: a table, a follower that is not a hinge, or a ratio that
    /// is not a whole number.
    fn turns_matter(&self, ci: usize) -> bool {
        let c = &self.br.asm.couples[ci];
        c.table.is_some() || !self.is_hinge(&c.follower) || (c.ratio - c.ratio.round()).abs() > 1e-9
    }
    /// How far this pose moves its drives (in their units, a gear's own drive times its follower's turn per turn), from where
    /// the last pose that solved set them (a hinge counted in whole turns; a drive not set before from where it is, or 0).
    fn driven_jump(&self) -> f64 {
        self.last_set
            .iter()
            .filter_map(|(id, v)| {
                let i = self.mate_index(id)?;
                let prev = match self.turn[i] {
                    Some(t) => t,
                    None => self.prev_set.iter().find(|(p, _)| p == id).map(|p| p.1).or_else(|| self.measure(id).map(|m| m.0)).unwrap_or(0.0),
                };
                let m = &self.br.asm.mates[i];
                let gain = match (m.kind, m.ext.as_deref()) {
                    (K::Gear, Some(e)) if e.ratio.is_finite() && e.ratio != 0.0 => (1.0 / e.ratio.abs()).max(1.0),
                    _ => 1.0,
                };
                Some((v - prev).abs() * gain)
            })
            .fold(0.0, f64::max)
    }
    /// Bring every hinge's value counted in whole turns ([`Runner::turn`]) to where the parts are now (the turn since it was
    /// noted, within half a turn).
    fn sync_turns(&mut self) {
        for i in 0..self.mates.len() {
            if !self.is_hinge_at(i) {
                continue;
            }
            let now = self.measure(&self.mates[i].0).map(|m| m.0);
            self.turn[i] = match (self.turn[i], now) {
                (Some(prev), Some(now)) => Some(prev + wrap180(now - prev)),
                (_, now) => now,
            };
        }
    }
    /// After a pose that solved: each hinge's value counted in whole turns, as the pose set it (a value it lists, one its couples
    /// gave, a carried follower's) or as the parts turned it ([`Runner::turned`]).
    fn note_turns(&mut self) {
        let next: Vec<Option<f64>> = (0..self.mates.len())
            .map(|i| {
                if !self.is_hinge_at(i) {
                    return None;
                }
                let now = self.measure(&self.mates[i].0)?.0;
                let Some(before) = self.turn[i] else { return Some(now) };
                if let Some(set) = self.last_set.iter().find(|(p, _)| *p == self.mates[i].0).map(|p| p.1) {
                    // (the value set, when the parts put the hinge there: it carries the whole turns the measurement cannot see)
                    if wrap180(set - now).abs() < 1e-6 {
                        return Some(set);
                    }
                }
                Some(self.turned(i, before).unwrap_or(before + wrap180(now - before)))
            })
            .collect();
        self.turn = next;
        self.prev_set = self.last_set.clone();
    }
    /// Hinge `i`'s value now counted in whole turns, from `before` (`None` unless [`Turn::Known`], see [`Runner::turn_of`]).
    fn turned(&self, i: usize, before: f64) -> Option<f64> {
        // (an unknown turn is taken as measured here, as a bounded one is: no need to look for the bound)
        match self.turn_of(i, before, false) {
            Turn::Known(a) => Some(a),
            _ => None,
        }
    }
    /// Hinge `i`'s value now counted in whole turns, from `before`: the measured turn (within half a turn), with the whole turns
    /// the pose gave it where they are known ([`Runner::predicted_turn`]: set by the pose, or turned through gears or a rack
    /// from a hinge or slide the pose sets). [`Turn::Disagree`]: the parts are not where that turn puts them (modulo a turn,
    /// within a degree). Without such a turn, a hinge off every closed loop holds its value and one whose swing the mechanism
    /// bounds inside a half turn ([`Runner::swing_bounded`]) is known by the measured turn; every other one is [`Turn::Unknown`]
    /// (a hinge on a closed loop, on a moving part, turned by a screw: the measured turn is right only within half a turn).
    /// `bound`: look for a bound on the swing ([`Runner::swing_bounded`]; it reads the faces, so only inside a pose's solve).
    fn turn_of(&self, i: usize, before: f64, bound: bool) -> Turn {
        let Some((now, _)) = self.measure(&self.mates[i].0) else { return Turn::Unknown };
        let dm = wrap180(now - before);
        match self.predicted_turn(i, 0, usize::MAX) {
            Some(dp) if wrap180(dp - dm).abs() < 1.0 => Turn::Known(before + dm + 360.0 * ((dp - dm) / 360.0).round()),
            Some(_) => Turn::Disagree,
            // a hinge off every closed loop the pose does not set holds its value (see `solve_drives`): it did not turn
            None if !self.on_loop[i] && !self.near_symmetric(i) => Turn::Known(before + dm),
            // a hinge that cannot turn half a turn either way, whatever moves: the measured turn is its turn
            None if bound && self.swing_bounded(i) => Turn::Known(before + dm),
            None => Turn::Unknown,
        }
    }
    /// A part of hinge `i` is touched by a `symmetric` mate.
    fn near_symmetric(&self, i: usize) -> bool {
        let m = &self.br.asm.mates[i];
        self.sym_parts.contains(&m.mover) || m.ext.as_deref().is_some_and(|e| self.sym_parts.contains(&e.tc))
    }
    /// Hinge `i` provably cannot turn half a turn either way however the parts move (a bound from the mechanism, not from the
    /// pose): it joins a part `p` that can only slide along a fixed axis square to the hinge (concentric with a fixed part's
    /// cylinder) to a link whose other hinge, parallel to it, is on a part turning about a fixed axis parallel to them (a crank;
    /// or on a fixed part), and the crank's reach across the slide (its radius plus how far its axis is off the line the hinge
    /// slides on) is shorter than the link. The link then never stands square to the slide, so it stays inside a half turn,
    /// and as `p` does not turn (the link keeps the hinge parallel to the crank's axis), so does the hinge. (A piston's pin in a
    /// crank and slider.) Anything else is not bounded.
    fn swing_bounded(&self, i: usize) -> bool {
        let Some(body) = self.br.body.as_ref() else { return false };
        let asm = &self.br.asm;
        let axis = |id: &str| -> Option<(Vec3, Vec3)> {
            match geo(body, id)? {
                G::Cyl { o, d, .. } => Some((o, d)),
                _ => None,
            }
        };
        let ends = |m: &super::mate::MateRec| -> Option<(usize, usize)> { Some((m.mover, m.ext.as_deref().map(|e| e.tc).or_else(|| self.br.component_of(&m.target))?)) };
        let fixed = |c: usize| asm.components[c].fixed;
        let h = &asm.mates[i];
        if h.kind != K::Hinge {
            return false;
        }
        let (Some((q1, a)), Some((x, y))) = (axis(&h.target), ends(h)) else { return false };
        let par = |u: Vec3| u.cross(a).len() < 1e-6;
        for (link, p) in [(x, y), (y, x)] {
            if fixed(p) || fixed(link) || p == link {
                continue;
            }
            // `p` only slides along (or turns about) a fixed axis `b` square to the hinge
            let slide = asm.mates.iter().find_map(|m| {
                if m.kind != K::Concentric {
                    return None;
                }
                let (c0, c1) = ends(m)?;
                let (other, face) = if c0 == p { (c1, &m.target) } else if c1 == p { (c0, &m.moving) } else { return None };
                let (_, b) = fixed(other).then(|| axis(face)).flatten()?;
                (b.dot(a).abs() < 1e-6).then_some(b)
            });
            let Some(b) = slide else { continue };
            let n = a.cross(b).normalize();
            for (j, h2) in asm.mates.iter().enumerate() {
                if j == i || h2.kind != K::Hinge {
                    continue;
                }
                let Some((c0, c1)) = ends(h2) else { continue };
                let crank = if c0 == link { c1 } else if c1 == link { c0 } else { continue };
                if crank == p || crank == link {
                    continue;
                }
                let Some((q2, a2)) = axis(&h2.target) else { continue };
                if !par(a2) {
                    continue;
                }
                // the crank's fixed axis (a point on it)
                let o = if fixed(crank) {
                    Some(q2)
                } else {
                    asm.mates.iter().enumerate().find_map(|(k, h3)| {
                        if k == j || k == i || h3.kind != K::Hinge {
                            return None;
                        }
                        let (d0, d1) = ends(h3)?;
                        let ground = if d0 == crank { d1 } else if d1 == crank { d0 } else { return None };
                        let (o, a3) = fixed(ground).then(|| axis(&h3.target)).flatten()?;
                        par(a3).then_some(o)
                    })
                };
                let Some(o) = o else { continue };
                let r = (q2 - o).reject(a).len();
                let l = (q2 - q1).reject(a).len();
                let e = n.dot(o - q1);
                if e.abs() + r < l * (1.0 - 1e-6) - 1e-6 {
                    return true;
                }
            }
        }
        false
    }
    /// How far hinge `i` turns in this pose (degrees, whole turns counted), when the pose decides it: a value the pose sets, a
    /// pinion turned from the slide of its rack, a hinge on a fixed part on either wheel of a gear driven by its own drive (from
    /// how far that drive moved), or a hinge on a fixed part turned through a gear by a hinge on a fixed part whose turn is known
    /// (chains of gears followed, `skip`: the gear just come through).
    fn predicted_turn(&self, i: usize, depth: usize, skip: usize) -> Option<f64> {
        if depth > 8 || !self.is_hinge_at(i) {
            return None;
        }
        let before = self.turn[i]?;
        if let Some(v) = self.last_set.iter().find(|(p, _)| *p == self.mates[i].0).map(|p| p.1) {
            return Some(v - before);
        }
        if self.mates[i].1 != K::Hinge {
            return None;
        }
        for (id, v) in &self.last_set {
            let Some(si) = self.mate_index(id) else { continue };
            if matches!(self.mates[si].1, K::Slot | K::Distance) {
                if let Some((h, deg)) = pinion_drive_for_slide(&self.br, si, *v) {
                    if h == i {
                        return Some(deg - before);
                    }
                }
            }
        }
        let asm = &self.br.asm;
        let on_fixed_axis = |h: usize| -> Option<Vec3> {
            let e = asm.mates[h].ext.as_deref()?;
            let cr = e.creation?;
            asm.components[e.tc].fixed.then_some(cr.ax_t.1)
        };
        let hax = on_fixed_axis(i)?;
        let mover = self.mates[i].2;
        for (gi, g) in asm.mates.iter().enumerate() {
            if gi == skip || g.kind != K::Gear {
                continue;
            }
            let Some(ge) = g.ext.as_deref() else { continue };
            let Some(cr) = ge.creation else { continue };
            if !(ge.ratio.is_finite() && ge.ratio != 0.0) {
                continue;
            }
            // (as the gear itself turns its follower: by k times the driver's turn)
            let k = if g.flip { 1.0 } else { -1.0 } * cr.ax_t.1.dot(cr.ax_m.1).signum() / ge.ratio;
            if let Some(phi) = ge.angle {
                // the gear's own drive turns its driver to `phi` and its follower to k x `phi`: both wheels' turns are known from
                // how far the drive moved (a swapped gear, whose drive turns its mover alone, is not followed)
                if ge.swapped || !(g.mover == mover || ge.tc == mover) {
                    continue;
                }
                let Some(prev) = self.gear_drive_before(gi) else { continue };
                let d = phi.to_degrees() - prev;
                let (my_ax, f) = if ge.tc == mover { (cr.ax_t.1, 1.0) } else { (cr.ax_m.1, k) };
                let s = hax.dot(my_ax);
                if s.abs() < 0.99 {
                    continue;
                }
                return Some(s.signum() * f * d);
            }
            let (other, my_ax, other_ax, factor) = if g.mover == mover {
                (ge.tc, cr.ax_m.1, cr.ax_t.1, k)
            } else if ge.tc == mover {
                (g.mover, cr.ax_t.1, cr.ax_m.1, 1.0 / k)
            } else {
                continue;
            };
            let s = hax.dot(my_ax);
            if s.abs() < 0.99 {
                continue;
            }
            for j in 0..self.mates.len() {
                if j == i || self.mates[j].1 != K::Hinge || self.mates[j].2 != other {
                    continue;
                }
                let Some(ax2) = on_fixed_axis(j) else { continue };
                let s2 = ax2.dot(other_ax);
                if s2.abs() < 0.99 {
                    continue;
                }
                if let Some(d2) = self.predicted_turn(j, depth + 1, gi) {
                    return Some(s.signum() * factor * s2.signum() * d2);
                }
            }
        }
        None
    }
    /// Gear `gi`'s own drive (its driver's turn from where the gear was made, degrees, whole turns counted) before this pose: the
    /// value the last pose that solved set, the gear's own value when no pose set it, or else its driver's hinge on a fixed part
    /// (counted in whole turns) when the gear was not driven; `None` when none of these tells it.
    fn gear_drive_before(&self, gi: usize) -> Option<f64> {
        let g = &self.br.asm.mates[gi];
        if let Some(v) = self.prev_set.iter().find(|(p, _)| *p == g.id).map(|p| p.1) {
            return Some(v);
        }
        if let Some(a) = self.natural[gi].angle {
            return Some(a.to_degrees());
        }
        let ge = g.ext.as_deref()?;
        let cr = ge.creation?;
        let asm = &self.br.asm;
        (0..self.mates.len()).find_map(|j| {
            if self.mates[j].1 != K::Hinge || self.mates[j].2 != ge.tc {
                return None;
            }
            let he = asm.mates[j].ext.as_deref()?;
            let hc = he.creation?;
            let s = hc.ax_t.1.dot(cr.ax_t.1);
            (asm.components[he.tc].fixed && s.abs() >= 0.99).then_some(())?;
            self.turn[j].map(|t| s.signum() * t)
        })
    }
    /// The pose with the values its `couple` relations give: a follower not in the pose takes its leader's value through the
    /// couple, and a leader not in the pose is found from its follower, through the inverse of a table or as
    /// `(follower - offset) / ratio` for a linear couple. This holds in every assembly, with or without a table couple: a follower
    /// listed alone never moves alone while its leader stays (that pose would not meet the couple). Chains settle in a few passes.
    /// Refused: a follower listed while its leader is set too, by the pose or from another listed value (`mateConflict`, naming
    /// the follower: drive one side only); with `coupling`, `mates` [leader, follower] and
    /// `detail`: a leader outside the rows of a table without a period (`outOfRange`), a follower with no single leader value for it
    /// (`coupleNotInvertible`: a periodic or up-and-down table, a value outside the follower rows, a linear couple with ratio 0),
    /// a value set from two sides that disagree (`mateConflict`).
    /// `carried`: couples whose follower the pose lists only because the solve carried it (see [`Runner::solve_pose`]); their
    /// leader stays free (it is not found from the follower).
    fn couple_pose(&mut self, pose: &[(String, f64)], carried: &[usize]) -> Result<Vec<(String, f64)>, (String, Option<String>)> {
        let mut pose: Vec<(String, f64)> = pose.to_vec();
        let listed = pose.len();
        let couples = &self.br.asm.couples;
        // a listed follower whose leader the listed values set going forward (directly or down a chain) is driven from both
        // sides: refused at once, naming the follower (as it always was; checked before any leader is found from a follower, so
        // the answer does not depend on the order of the couples)
        {
            let mut fwd: Vec<(&str, f64)> = pose.iter().map(|(id, v)| (id.as_str(), *v)).collect();
            for _ in 0..=couples.len() {
                let mut grew = false;
                for c in couples {
                    let Some(lv) = fwd.iter().find(|(id, _)| *id == c.leader).map(|p| p.1) else { continue };
                    if pose.iter().any(|(id, _)| *id == c.follower) {
                        return Err(("mateConflict".to_string(), Some(c.follower.clone())));
                    }
                    if !fwd.iter().any(|(id, _)| *id == c.follower) {
                        if let Some(v) = c.follow(lv) {
                            fwd.push((c.follower.as_str(), v));
                            grew = true;
                        }
                    }
                }
                if !grew {
                    break;
                }
            }
        }
        let refuse =|code: &str, c: &super::mate::CoupleRec, detail: String| -> (String, Option<String>, CouplingConflict) {
            (code.to_string(), Some(c.id.clone()), CouplingConflict { coupling: c.id.clone(), mates: vec![c.leader.clone(), c.follower.clone()], detail })
        };
        // per entry: the couple whose inverse set it (a leader found from its follower)
        let mut by_inverse: Vec<Option<usize>> = vec![None; listed];
        let mut fail: Option<(String, Option<String>, CouplingConflict)> = None;
        'passes: for _ in 0..=2 * couples.len() {
            let mut grew = false;
            for (ci, c) in couples.iter().enumerate() {
                let li = pose.iter().position(|(id, _)| *id == c.leader);
                let fi = pose.iter().position(|(id, _)| *id == c.follower);
                match (li, fi) {
                    (Some(li), _) => {
                        if by_inverse[li] == Some(ci) {
                            continue;
                        }
                        if fi.is_some_and(|f| f < listed) {
                            return Err(("mateConflict".to_string(), Some(c.follower.clone())));
                        }
                        if fi.is_none() {
                            let lv = pose[li].1;
                            let Some(v) = c.follow(lv) else {
                                let t = c.table.as_ref().unwrap();
                                let d = format!("{} drives {} to {lv}, outside the rows of the table of {} ({} to {})", c.leader, c.leader, c.id, t.x[0], t.x[t.x.len() - 1]);
                                fail = Some(refuse(OUT_OF_RANGE, c, d));
                                break 'passes;
                            };
                            pose.push((c.follower.clone(), v));
                            by_inverse.push(None);
                            grew = true;
                        }
                    }
                    (None, Some(_)) if carried.contains(&ci) => {}
                    (None, Some(fi)) => {
                        // the follower is set and the leader is free: the leader is turned to match (through the table's inverse,
                        // or (follower - offset) / ratio)
                        let fv = pose[fi].1;
                        let lv = match &c.table {
                            Some(t) => match t.invert(fv) {
                                Ok(v) => v,
                                Err(why) => {
                                    let d = format!("the pose drives {}, the follower of {}, but {why}: drive the leader {} instead", c.follower, c.id, c.leader);
                                    fail = Some(refuse(super::mate::COUPLE_NOT_INVERTIBLE, c, d));
                                    break 'passes;
                                }
                            },
                            None => {
                                if c.ratio == 0.0 {
                                    let d = format!("the pose sets {}, which follows {} with ratio 0, so no value of {} gives it: drive {} instead", c.follower, c.id, c.leader, c.leader);
                                    fail = Some(refuse(super::mate::COUPLE_NOT_INVERTIBLE, c, d));
                                    break 'passes;
                                }
                                (fv - c.offset) / c.ratio
                            }
                        };
                        pose.push((c.leader.clone(), lv));
                        by_inverse.push(Some(ci));
                        grew = true;
                    }
                    _ => {}
                }
            }
            if !grew {
                break;
            }
        }
        if fail.is_none() {
            // a driver set from two sides (forward through its own couple and as the leader found by another's inverse) must agree
            for c in couples {
                let (Some(lv), Some(fv)) = (pose.iter().find(|(id, _)| *id == c.leader).map(|p| p.1), pose.iter().find(|(id, _)| *id == c.follower).map(|p| p.1)) else { continue };
                let want = c.follow(lv);
                if !want.is_some_and(|w| (w - fv).abs() <= COUPLE_VALUE_TOL * (1.0 + fv.abs())) {
                    let d = format!("the pose sets {} to {fv} from one side, but {} puts it at {} for {} at {lv}: drive one side only", c.follower, c.id, want.unwrap_or(f64::NAN), c.leader);
                    fail = Some(refuse("mateConflict", c, d));
                    break;
                }
            }
        }
        if let Some((code, mate, conflict)) = fail {
            self.conflict = Some(conflict);
            return Err((code, mate));
        }
        Ok(pose)
    }
    /// The check of the `couple` relations in a solved pose (every assembly with a couple): every couple whose two
    /// drivers the pose sets, measured afresh from the placed parts. The leader must sit at its value (a hinge or revolute within
    /// [`ANG_TOL`] radians, modulo a turn; a slot, slide or slider within [`POS_TOL`] mm) and the follower at the couple's value
    /// for that leader value, re-evaluated here. Drivers that are not placed by a drive of their own (a distance or angle mate, a
    /// gear's angle) are not measured here: the mate check of the pose covers them.
    fn couple_check(&self, pose: &[(String, f64)]) -> Option<CouplingConflict> {
        let at = |id: &str| pose.iter().find(|(p, _)| p == id).map(|p| p.1);
        // (measured, commanded) gap in the driver's unit, and that unit's tolerance; `None` for a driver that is not measured
        let gap = |id: &str, want: f64| -> Option<(f64, f64, f64)> {
            let i = self.mates.iter().position(|m| m.0 == id)?;
            let m = &self.br.asm.mates[i];
            let v = drive_value(&self.br, m)?;
            Some(match m.kind {
                K::Hinge | K::Revolute => {
                    let d = (v.to_degrees() - want).rem_euclid(360.0);
                    (v.to_degrees(), d.min(360.0 - d), ANG_TOL.to_degrees())
                }
                _ => (v, (v - want).abs(), POS_TOL),
            })
        };
        for c in &self.br.asm.couples {
            let (Some(lv), Some(_)) = (at(&c.leader), at(&c.follower)) else { continue };
            let Some(fw) = c.follow(lv) else { continue };
            if let Some((got, g, tol)) = gap(&c.leader, lv) {
                if !(g <= tol) {
                    return Some(CouplingConflict { coupling: c.id.clone(), mates: vec![c.leader.clone(), c.follower.clone()], detail: format!("{} should be at {lv} but the parts put it at {got}", c.leader) });
                }
            }
            if let Some((got, g, tol)) = gap(&c.follower, fw) {
                if !(g <= tol) {
                    return Some(CouplingConflict {
                        coupling: c.id.clone(),
                        mates: vec![c.leader.clone(), c.follower.clone()],
                        detail: format!("{} puts {} at {fw} for {} at {lv}, but the parts put it at {got}", c.id, c.follower, c.leader),
                    });
                }
            }
        }
        None
    }
    /// A coupling whose follower a drive holds while something else holds its driver, off by more than [`PIN_TOL`]: the
    /// coupling then moves neither side (see `couple` in mate_kinds), so the solve ends without a fight and the pose is refused here
    /// with both drives named, never one silently picked over the other.
    fn held_coupling(&self, held_by: &[Option<usize>]) -> Option<CouplingConflict> {
        let asm = &self.br.asm;
        let name = |k: usize| asm.components[k].id.clone();
        for m in &asm.mates {
            if !matches!(m.kind, K::Gear | K::RackPinion | K::Screw) || !asm.frozen.contains(&m.mover) {
                continue;
            }
            let hold = driver_hold(&self.br, m);
            if hold == DriverHold::Free || coupling_gap(&self.br, m).is_none_or(|g| g <= PIN_TOL) {
                continue;
            }
            let (fol, drv) = (m.mover, m.ext.as_deref()?.tc);
            let fol_mate = held_by[fol].map_or_else(|| m.id.clone(), |i| self.mates[i].0.clone());
            let (drv_mate, detail) = match hold {
                DriverHold::Driven => {
                    let dm = held_by[drv].map_or_else(|| m.id.clone(), |i| self.mates[i].0.clone());
                    let d = format!("{dm} drives {} and {fol_mate} drives {}, but {} ties the two: drive one side only, the other follows", name(drv), name(fol), m.id);
                    (dm, d)
                }
                DriverHold::Fixed => (m.id.clone(), format!("{fol_mate} drives {}, but {} ties it to {}, which is fixed", name(fol), m.id, name(drv))),
                _ => (m.id.clone(), format!("{fol_mate} drives {}, but {} is driven itself and sets it: drive one of the two", name(fol), m.id)),
            };
            return Some(CouplingConflict { coupling: m.id.clone(), mates: vec![drv_mate, fol_mate], detail });
        }
        None
    }
    /// The value of every drivable hinge and slider where the parts are now, in the unit and sign a pose sets it (degrees, mm). A
    /// hinge's carries the whole turns counted for it ([`Runner::turn`]: a value past half a turn that was set comes back as set;
    /// one that only followed, and whose whole turns are not known, continues from the pose before by less than half a turn).
    /// A mate with no measurable value (no creation pose or connector frame, a slot with no direction) is left out.
    pub fn values(&self) -> Vec<(String, f64)> {
        (0..self.mates.len())
            .filter(|&i| matches!(self.mates[i].1, K::Hinge | K::Revolute | K::Slot | K::Slide | K::Slider))
            .filter_map(|i| {
                let id = &self.mates[i].0;
                let (now, _) = self.measure(id)?;
                Some((id.clone(), self.turn[i].filter(|t| wrap180(t - now).abs() < 1e-6).unwrap_or(now)))
            })
            .collect()
    }
    pub fn places(&self) -> Vec<Xf> {
        self.br.asm.components.iter().map(|c| c.place).collect()
    }
    pub fn restore(&mut self, places: &[Xf]) {
        restore_places(&mut self.br, places);
    }
    /// A structural refusal of a `stretch` mate over all the mates of the document (two stretches of one part, a face on a
    /// stretched part, a driver moves a stretched part, or one of its mates lies on a closed loop); it refuses every pose.
    fn stretch_structure(&mut self) -> Option<super::motion_stretch::StretchRefusal> {
        self.indexed(|run| {
            let st = &run.br.asm.stretches;
            // (two stretches of one part, or a face on a stretched part: refused when the later one is made, checked again here)
            (0..st.len()).find_map(|j| super::motion_stretch::pairs(&run.br, &st[..j], (&st[j].id, st[j].part, st[j].ca, st[j].cb)))
                .or_else(|| st.iter().find_map(|rec| super::motion_stretch::structure(&run.br, &run.on_loop, &rec.id, rec.part)))
        })
    }
    /// The stretches of the current pose, each checked ([`super::motion_stretch::evaluate`]), or the first refusal.
    fn stretches(&mut self) -> Result<Vec<super::motion_stretch::Stretched>, super::motion_stretch::StretchRefusal> {
        self.indexed(|run| {
            let body = run.br.body.as_ref().expect("motion body");
            run.br.asm.stretches.iter().map(|rec| super::motion_stretch::evaluate(body, &run.br.asm, rec)).collect()
        })
    }
    fn named(&self) -> Vec<(String, Xf)> {
        self.br.asm.components.iter().map(|c| (c.id.clone(), c.place)).collect()
    }
}

/// Solve `poses` (each `[(mate id, value)]`) on a copy of `body` / `asm`, without contact checking.
/// An unknown or undrivable mate fails the whole request (`Err((code, mate))`);
/// a pose the mates cannot satisfy is reported in that pose, with the placements of the last good pose (the assembly's own
/// before the first; never the half-solved state), and the next pose starts from the last good pose, so a refused pose changes
/// nothing after it.
pub fn solve_poses(body: &Body, asm: &Assembly, poses: &[Vec<(String, f64)>]) -> Result<Vec<Pose>, (String, String)> {
    solve_poses_with(body, asm, poses, &ContactOpts::off())
}

/// [`solve_poses`] with the contact options: each solved pose carries the first contact (or near miss) it has.
pub fn solve_poses_with(body: &Body, asm: &Assembly, poses: &[Vec<(String, f64)>], opts: &ContactOpts) -> Result<Vec<Pose>, (String, String)> {
    solve_poses_budget(body, asm, poses, opts, &Budgets::default())
}

/// [`solve_poses_with`] with the work budgets `b` (see [`Budgets`]).
pub fn solve_poses_budget(body: &Body, asm: &Assembly, poses: &[Vec<(String, f64)>], opts: &ContactOpts, b: &Budgets) -> Result<Vec<Pose>, (String, String)> {
    let mut run = Runner::new(body, asm);
    run.set_budgets(b);
    for p in poses {
        for (id, _) in p {
            run.driver(id)?;
        }
    }
    let scene = opts.check.then(|| Scene::build(body, asm, opts.chord.unwrap_or_else(|| default_chord(body))));
    let exempt = scene.as_ref().map(|s| s.baseline(&run.places())).unwrap_or_default();
    let mut out = Vec::with_capacity(poses.len());
    let stretching = !run.br.asm.stretches.is_empty();
    // (a stretched part that a driver or a closed loop moves: every pose is refused, nothing is solved)
    let structural = if stretching { run.stretch_structure() } else { None };
    // poses in a row refused out of budget, and the first one's reason: past [`BUDGET_STOP_AFTER`] of them (or once the request's
    // own budget ran out) the rest is refused unsolved
    let (mut over, mut first_over): (usize, Option<String>) = (0, None);
    let mut stopped: Option<String> = None;
    for p in poses {
        // (a refused pose is undone exactly by `solve`: the parts are where the last good pose left them)
        if let Some(why) = &stopped {
            let places = run.named();
            out.push(Pose { error: Some((MOTION_SOLVE_BUDGET_EXCEEDED.to_string(), None)), places, values: vec![], contact: None, conflict: None, mates: vec![], stretch: vec![], detail: Some(why.clone()) });
            continue;
        }
        // `stretch` mates: a display-only scale per stretched part, computed and checked after the solve (the contact check below
        // keeps the rigid parts)
        let (mut stretch, mut detail, mut refused) = (vec![], None, None);
        let mut r = match &structural {
            Some(_) => Ok(()),
            None => run.solve(p),
        };
        if stretching && r.is_ok() {
            match structural.clone().map_or_else(|| run.stretches(), Err) {
                Ok(v) => stretch = v,
                Err(e) => {
                    r = Err((e.code.to_string(), Some(e.mate.clone())));
                    detail = Some(e.detail);
                    refused = Some(e.mates);
                }
            }
        }
        let contact = match (&scene, &r) {
            (Some(s), Ok(())) => s.first_contact(&run.places(), opts.clearance, &exempt).map(|c| contact_info(s, &c)),
            _ => None,
        };
        let mates = match refused {
            Some(m) => m,
            None if r.is_err() => std::mem::take(&mut run.loop_conflict),
            None => vec![],
        };
        if detail.is_none() && r.is_err() {
            detail = run.budget_detail.take();
        }
        let out_of_budget = r.as_ref().is_err_and(|e| e.0 == MOTION_SOLVE_BUDGET_EXCEEDED);
        if out_of_budget {
            over += 1;
            first_over.get_or_insert_with(|| detail.clone().unwrap_or_default());
            // (the request's own budget: `solve` refuses it before solving, naming the request)
            let request = run.request_deadline.is_some_and(|d| ck_core::budget::mark().is_some_and(|t| t > d));
            if over >= BUDGET_STOP_AFTER || request {
                let first = first_over.clone().unwrap_or_default();
                stopped = Some(if request {
                    format!("Not solved: this request's time budget ({} ms) ran out, so its remaining poses were not solved.", run.request_ms)
                } else {
                    format!("Not solved: {over} poses in a row ran out of their work budget, so the rest of this request was stopped. The first: {first}")
                });
            }
        } else {
            over = 0;
        }
        let values = if r.is_ok() { run.values() } else { vec![] };
        out.push(Pose { error: r.err(), places: run.named(), values, contact, conflict: run.conflict.clone(), mates, stretch, detail });
    }
    Ok(out)
}

// ------------------------------------------------------------------------------ sweepDriver

/// Options of [`sweep`].
#[derive(Debug, Clone)]
pub struct SweepOpts {
    pub contact: ContactOpts,
    /// Coarse steps from `from` to `to` (default 200).
    pub steps: usize,
    /// Bisection tolerance, in the driver's unit (default 0.01).
    pub tol: f64,
    /// Other drivers held at a value (the rest stay at their assembled values).
    pub hold: Vec<(String, f64)>,
    /// A component moving farther than this (mm) between two steps while its speed jumps is a `branchJump` (default: none under a
    /// quarter of the component's diagonal).
    pub branch_jump: Option<f64>,
    /// Wall-clock budget (ms, host clock) of the bisection near a stop (default [`DEFAULT_BISECT_MS`]; `<= 0` = unlimited). When it
    /// runs out, the sweep ends at the last value that solved and says so ([`SweepResult::bisect_capped`]). Without a host clock
    /// (native callers that install none) it never runs out.
    pub bisect_ms: f64,
    /// Work budgets of every pose the sweep solves and of the whole sweep ([`Budgets`]); a pose out of budget is a `solver` stop with
    /// [`MOTION_SOLVE_BUDGET_EXCEEDED`].
    pub budgets: Budgets,
}
impl Default for SweepOpts {
    fn default() -> Self {
        SweepOpts { contact: ContactOpts::default(), steps: 200, tol: 0.01, hold: vec![], branch_jump: None, bisect_ms: DEFAULT_BISECT_MS, budgets: Budgets::default() }
    }
}

/// Default wall-clock budget of the bisection near a stop, ms (`bisectTimeMs`).
pub const DEFAULT_BISECT_MS: f64 = 5000.0;

/// Why a sweep ended.
#[derive(Debug, Clone)]
pub enum StopReason {
    Range,
    Limit(LimitHit),
    Contact(ContactInfo),
    Solver { code: String },
    BranchJump { component: String },
}

pub struct SweepResult {
    pub driver: String,
    pub from: f64,
    pub to: f64,
    /// The farthest value reached freely (within `tol` of the stop).
    pub reached: f64,
    pub stop: StopReason,
    /// Pairs that already touched at the start (ignored by the sweep).
    pub start_contacts: Vec<(String, String)>,
    pub poses_solved: usize,
    /// The bisection was cut short by [`SweepOpts::bisect_ms`]: `reached` is still a value that solved (the last free one), but the
    /// true stop may lie farther than `tol` beyond it (at most one coarse step), and a failing solve is not classified further
    /// (no `limit` reason). `bisectCapped: true` in the reply, absent otherwise.
    pub bisect_capped: bool,
    /// A `solver` stop that is a coupling held from both sides ([`CouplingConflict`]): its `mates`, `coupling` and `detail` go
    /// into `stop`. `None` for every other stop.
    pub conflict: Option<CouplingConflict>,
    /// A `solver` stop that ran out of its work budget ([`MOTION_SOLVE_BUDGET_EXCEEDED`]): `(mates, detail)` of what was still
    /// moving, as `mates` and `detail` in `stop`. `None` for every other stop.
    pub budget: Option<(Vec<String>, String)>,
}

/// Most bisection steps one blocked interval gets (2^-64 of the interval: past float resolution). Never the binding limit: the
/// tolerance is floored at 1e-9 of the sweep (or 1e-9), so a coarse step of at most the whole sweep halves to it in 30 steps.
const MAX_HALVINGS: usize = 64;

/// Whether a failing pose can turn out to be a limit ([`classify_failure`]): a `limits` mate, or a driver with a `min` / `max`
/// range (the only things `skip_limits` and [`limit_violation`] look at).
fn has_limits(asm: &Assembly) -> bool {
    asm.mates.iter().any(|m| m.kind == K::Limits || super::mate_kinds::drive_range(m).is_some())
}

/// Walk `driver` from `from` toward `to` and find where it stops.
pub fn sweep(body: &Body, asm: &Assembly, driver: &str, from: f64, to: f64, o: &SweepOpts) -> Result<SweepResult, (String, String)> {
    let mut run = Runner::new(body, asm);
    run.set_budgets(&o.budgets);
    run.driver(driver)?;
    for (id, _) in &o.hold {
        run.driver(id)?;
    }
    let scene = o.contact.check.then(|| Scene::build(body, asm, o.contact.chord.unwrap_or_else(|| default_chord(body))));
    let pose_at = |v: f64| -> Vec<(String, f64)> {
        let mut p: Vec<(String, f64)> = o.hold.iter().filter(|(id, _)| id != driver).cloned().collect();
        p.push((driver.to_string(), v));
        p
    };
    let mut solved = 0usize;
    let diag: Vec<f64> = run.br.asm.components.iter().map(|c| comp_box(body, &c.range).map_or(0.0, |(lo, hi)| (hi - lo).len())).collect();
    let corners: Vec<Vec<Vec3>> = run
        .br
        .asm
        .components
        .iter()
        .map(|c| match comp_box(body, &c.range) {
            Some((lo, hi)) => (0..8).map(|k| Vec3::new(if k & 1 == 0 { lo.x } else { hi.x }, if k & 2 == 0 { lo.y } else { hi.y }, if k & 4 == 0 { lo.z } else { hi.z })).collect(),
            None => vec![],
        })
        .collect();
    let base_places = run.places();
    let start_blocked = |run: &mut Runner| -> Option<StopReason> {
        run.solve(&pose_at(from)).err().map(|(code, _)| StopReason::Solver { code })
    };
    solved += 1;
    if let Some(stop) = start_blocked(&mut run) {
        // classify a failing start like any other stop
        let conflict = run.conflict.clone();
        let budget = budget_of(&mut run, &stop);
        let stop = classify_failure(&mut run, &pose_at(from), stop);
        let conflict = conflict.filter(|_| matches!(stop, StopReason::Solver { .. }));
        return Ok(SweepResult { driver: driver.into(), from, to, reached: from, stop, start_contacts: vec![], poses_solved: solved, bisect_capped: false, conflict, budget });
    }
    let start_places = run.places();
    let exempt = scene.as_ref().map(|s| s.baseline(&start_places)).unwrap_or_default();
    let start_contacts = exempt
        .all
        .iter()
        .map(|&(i, j)| {
            let name = |k: usize| scene.as_ref().map_or(String::new(), |s| if k < s.components() { s.id(k).to_string() } else { "(fixed scenery)".into() });
            (name(i), name(j))
        })
        .collect();
    let contact_at = |run: &Runner| -> Option<ContactInfo> {
        let s = scene.as_ref()?;
        s.first_contact(&run.places(), o.contact.clearance, &exempt).map(|c| contact_info(s, &c))
    };
    // contact already at the start: nothing can be reached
    if let Some(c) = contact_at(&run) {
        return Ok(SweepResult { driver: driver.into(), from, to, reached: from, stop: StopReason::Contact(c), start_contacts, poses_solved: solved, bisect_capped: false, conflict: None, budget: None });
    }
    let steps = o.steps.max(1);
    let mut free = from;
    let mut free_places = start_places;
    let mut prev_disp: Option<f64> = None;
    let mut prev_places = free_places.clone();
    for k in 1..=steps {
        let v = if k == steps { to } else { from + (to - from) * k as f64 / steps as f64 };
        let blocked = probe(&mut run, &pose_at(v), &contact_at, &mut solved);
        let step_free = match &blocked {
            Some(_) => None,
            None => {
                // closed loops can flip to another valid pose between steps
                let now = run.places();
                let jump = jump_of(&base_places, &prev_places, &now, &corners, &diag, o.branch_jump, prev_disp);
                match jump {
                    Some((comp, _)) => Some(Err(comp)),
                    None => {
                        prev_disp = Some(max_disp(&base_places, &prev_places, &now, &corners));
                        Some(Ok(now))
                    }
                }
            }
        };
        match step_free {
            Some(Ok(now)) => {
                free = v;
                free_places = now.clone();
                prev_places = now;
            }
            Some(Err(comp)) => {
                // the pose before the jump is the last free one
                run.restore(&free_places);
                return Ok(SweepResult { driver: driver.into(), from, to, reached: free, stop: StopReason::BranchJump { component: scene_name(&run, comp) }, start_contacts, poses_solved: solved, bisect_capped: false, conflict: None, budget: None });
            }
            None => {
                // bisect between the last free value and this blocked one
                let (mut lo, mut hi) = (free, v);
                let mut hi_stop = blocked.unwrap();
                // a tolerance below float resolution must not loop: floor it, stop when the midpoint is an end, cap the halvings
                let tol = o.tol.max(1e-9 * (to - from).abs().max(1.0));
                // the wall-clock cap: checked before each halving and, through the runner's deadline, inside each solve (a failing
                // solve spends its whole move budget, seconds on a closed loop); a pose given up on moves neither end
                let deadline = if o.bisect_ms > 0.0 { ck_core::budget::mark().map(|t| t + o.bisect_ms) } else { None };
                let past = || deadline.is_some_and(|d| ck_core::budget::mark().is_some_and(|t| t > d));
                let mut capped = false;
                run.br.asm.deadline = deadline;
                for _ in 0..MAX_HALVINGS {
                    if (hi - lo).abs() <= tol {
                        break;
                    }
                    let mid = (lo + hi) * 0.5;
                    if mid == lo || mid == hi {
                        break;
                    }
                    if past() {
                        capped = true;
                        break;
                    }
                    run.restore(&free_places);
                    match probe(&mut run, &pose_at(mid), &contact_at, &mut solved) {
                        Some(Blocked::Solver(code, _, _)) if code == MOTION_DEADLINE => {
                            capped = true;
                            break;
                        }
                        Some(s) => {
                            hi = mid;
                            hi_stop = s;
                        }
                        None => lo = mid,
                    }
                }
                run.br.asm.deadline = None;
                run.restore(&free_places);
                let mut conflict = None;
                let mut budget = None;
                let stop = match hi_stop {
                    Blocked::Contact(c) => StopReason::Contact(c),
                    // out of time: the solver's own word, not classified further (that is one more failing solve)
                    Blocked::Solver(code, c, b) if capped => {
                        conflict = c;
                        budget = b;
                        StopReason::Solver { code }
                    }
                    Blocked::Solver(code, c, b) => {
                        // a limits mate that would be violated, or the solver failing for another reason
                        run.restore(&free_places);
                        let stop = classify_failure(&mut run, &pose_at(hi), StopReason::Solver { code });
                        conflict = c.filter(|_| matches!(stop, StopReason::Solver { .. }));
                        budget = b;
                        stop
                    }
                };
                return Ok(SweepResult { driver: driver.into(), from, to, reached: lo, stop, start_contacts, poses_solved: solved, bisect_capped: capped, conflict, budget });
            }
        }
    }
    Ok(SweepResult { driver: driver.into(), from, to, reached: to, stop: StopReason::Range, start_contacts, poses_solved: solved, bisect_capped: false, conflict: None, budget: None })
}

enum Blocked {
    Contact(ContactInfo),
    /// (code, coupling held from both sides, work budget run out: mates and detail)
    Solver(String, Option<CouplingConflict>, Option<(Vec<String>, String)>),
}

/// The mates and detail of a solve that just ran out of its work budget (`stop` is its solver stop); `None` for any other stop.
fn budget_of(run: &mut Runner, stop: &StopReason) -> Option<(Vec<String>, String)> {
    match stop {
        StopReason::Solver { code } if code == MOTION_SOLVE_BUDGET_EXCEEDED => Some((std::mem::take(&mut run.loop_conflict), run.budget_detail.take().unwrap_or_default())),
        _ => None,
    }
}

fn probe(run: &mut Runner, pose: &[(String, f64)], contact: &dyn Fn(&Runner) -> Option<ContactInfo>, solved: &mut usize) -> Option<Blocked> {
    *solved += 1;
    if let Err((code, _)) = run.solve(pose) {
        let b = budget_of(run, &StopReason::Solver { code: code.clone() });
        return Some(Blocked::Solver(code, run.conflict.clone(), b));
    }
    contact(run).map(Blocked::Contact)
}

/// A pose that failed to solve: when the same pose solves with the `limits` mates ignored and one of them is beyond its bound,
/// the stop is that limit; otherwise the solver.
fn classify_failure(run: &mut Runner, pose: &[(String, f64)], dflt: StopReason) -> StopReason {
    // with nothing that can be a limit the answer is `dflt` whatever the solve does: skip it (a failing solve is the costly kind);
    // a solve out of its budget is tried again too (a `limits` mate pushing back against the drive is such a solve; without the
    // limits it settles, and the solve again has its budget)
    if !has_limits(&run.br.asm) {
        return dflt;
    }
    let saved = run.places();
    run.br.asm.skip_limits = true;
    let ok = run.solve(pose).is_ok();
    let hit = if ok { run.indexed(|r| limit_violation(&r.br)) } else { None };
    run.br.asm.skip_limits = false;
    run.restore(&saved);
    match hit {
        Some(h) => StopReason::Limit(h),
        None => dflt,
    }
}

fn scene_name(run: &Runner, k: usize) -> String {
    run.br.asm.components.get(k).map_or(String::new(), |c| c.id.clone())
}

fn max_disp(base: &[Xf], a: &[Xf], b: &[Xf], corners: &[Vec<Vec3>]) -> f64 {
    let mut m = 0.0f64;
    for k in 0..a.len().min(b.len()) {
        m = m.max(disp_of(&base[k], &a[k], &b[k], &corners[k]));
    }
    m
}

/// Farthest a corner of the component's box (taken at the assembled pose, `base`) moves between the placements `a` and `b`.
fn disp_of(base: &Xf, a: &Xf, b: &Xf, corners: &[Vec3]) -> f64 {
    let (at_a, at_b) = (a.compose(&super::mate_kinds::inv(base)), b.compose(&super::mate_kinds::inv(base)));
    corners.iter().map(|c| at_b.point(*c).dist(at_a.point(*c))).fold(0.0, f64::max)
}

/// `(component, displacement)` of a step that looks like a flip to another solution of a closed loop: a component moved far (a
/// quarter of its size, or `limit`) and several times farther than in the step before.
fn jump_of(base: &[Xf], a: &[Xf], b: &[Xf], corners: &[Vec<Vec3>], diag: &[f64], limit: Option<f64>, prev: Option<f64>) -> Option<(usize, f64)> {
    for k in 0..a.len().min(b.len()) {
        let d = disp_of(&base[k], &a[k], &b[k], &corners[k]);
        let big = limit.unwrap_or(0.25 * diag[k]);
        if d > big && prev.map_or(limit.is_some(), |p| d > 4.0 * p.max(1e-9)) {
            return Some((k, d));
        }
    }
    None
}

impl SweepResult {
    pub fn to_json(&self) -> Json {
        let mut stop = Obj::new().put("value", self.reached);
        stop = match &self.stop {
            StopReason::Range => stop.put("reason", "range"),
            StopReason::Limit(h) => stop.put("reason", "limit").put("mate", h.mate.as_str()).put("bound", h.bound).put("bound_value", h.value),
            StopReason::Contact(c) => {
                let near = c.kind == Kind::Near;
                stop.put("reason", "contact").put("a", c.a.as_str()).put("b", c.b.as_str()).put("near", near).put("distance", c.distance).put("at", Json::Arr(c.at.iter().map(|v| Json::Num(*v)).collect()))
            }
            StopReason::Solver { code } => {
                let stop = stop.put("reason", "solver").put("error", code.as_str());
                match (&self.conflict, &self.budget) {
                    (Some(c), _) => c.put(stop),
                    // (only on a stop out of budget)
                    (None, Some((mates, detail))) => {
                        let stop = if mates.is_empty() { stop } else { stop.put("mates", Json::Arr(mates.iter().map(|m| Json::Str(m.clone())).collect())) };
                        stop.put("detail", detail.as_str())
                    }
                    (None, None) => stop,
                }
            }
            StopReason::BranchJump { component } => stop.put("reason", "branchJump").put("component", component.as_str()),
        };
        let o = Obj::new()
            .put("driver", self.driver.as_str())
            .put("from", self.from)
            .put("to", self.to)
            .put("reached", self.reached)
            .put("stop", stop.build())
            .put("startContacts", Json::Arr(self.start_contacts.iter().map(|(a, b)| Json::Arr(vec![Json::Str(a.clone()), Json::Str(b.clone())])).collect()))
            .put("posesSolved", self.poses_solved as f64);
        // (present only when the bisection ran out of time: every other reply is as before)
        if self.bisect_capped { o.put("bisectCapped", true).build() } else { o.build() }
    }
}

// ------------------------------------------------------------------------------ requests

fn parse_poses(msg: &Json) -> Vec<Vec<(String, f64)>> {
    let mut poses = vec![];
    for p in msg.get_arr("poses").unwrap_or(&[]) {
        let mut one = vec![];
        if let Json::Obj(kv) = p {
            for (k, v) in kv {
                if let Some(x) = v.as_f64() {
                    one.push((k.clone(), x));
                }
            }
        }
        poses.push(one);
    }
    poses
}

fn err_json(code: &str, mate: &str) -> Json {
    Obj::new().put("error", code).put("mate", mate).build()
}

/// The `solvePoses` reply: `{drivers, poses:[{ok, places:[{id, place, stretch?}], values?, contact?, error?, mate?, mates?, detail?}]}` (`values`:
/// `{mateId: number}` for every hinge and slider, on ok poses only), or
/// `{error, mate}` for an unknown / undrivable driver. `contact` (default true), `clearance` and `chord` in the request.
pub fn reply(body: &Body, asm: &Assembly, msg: &Json) -> Json {
    match solve_poses_budget(body, asm, &parse_poses(msg), &ContactOpts::from_json(msg), &Budgets::from_json(msg)) {
        Ok(ps) => Obj::new().put("drivers", drivers_json(body, asm)).put("poses", Json::Arr(ps.iter().map(Pose::to_json).collect())).build(),
        Err((code, mate)) => err_json(&code, &mate),
    }
}

/// The `sweepDriver` reply: `{driver, from, to, reached, stop:{reason, value, ...}, startContacts, posesSolved, bisectCapped?}`.
/// Request: `driver`, `from` (default 0), `to`, `clearance`, `contact`, `steps`, `tol`, `hold` (`{mate: value}`), `chord`,
/// `bisectTimeMs` (wall-clock budget of the bisection near the stop, default 5000, `0` = unlimited; `bisectCapped: true` in the
/// reply when it ran out).
pub fn sweep_reply(body: &Body, asm: &Assembly, msg: &Json) -> Json {
    let (Some(driver), Some(to)) = (msg.get_str("driver"), msg.get_f64("to").filter(|v| v.is_finite())) else {
        return err_json("missingDriver", "");
    };
    let from = msg.get_f64("from").filter(|v| v.is_finite()).unwrap_or(0.0);
    let mut o = SweepOpts { contact: ContactOpts::from_json(msg), budgets: Budgets::from_json(msg), ..SweepOpts::default() };
    if let Some(s) = msg.get_f64("steps").filter(|s| *s >= 1.0) {
        o.steps = (s as usize).min(5000);
    }
    if let Some(t) = msg.get_f64("tol").filter(|t| *t > 0.0) {
        o.tol = t;
    }
    o.branch_jump = msg.get_f64("branchJump").filter(|v| *v > 0.0);
    if let Some(ms) = msg.get_f64("bisectTimeMs").filter(|v| v.is_finite()) {
        o.bisect_ms = ms.max(0.0);
    }
    if let Some(Json::Obj(kv)) = msg.get("hold") {
        for (k, v) in kv {
            if let Some(x) = v.as_f64() {
                o.hold.push((k.clone(), x));
            }
        }
    }
    match sweep(body, asm, driver, from, to, &o) {
        Ok(r) => r.to_json(),
        Err((code, mate)) => err_json(&code, &mate),
    }
}
