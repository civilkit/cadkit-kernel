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

use super::mate::{comp_box, solve_all, Assembly, Xf, MOTION_DEADLINE};
use super::motion_loop::{ANG_TOL, POS_TOL};
use super::mate_kinds::{coupled_drivers, coupling_gap, drive_value, driver_hold, limit_violation, pinion_drive_for_slide, range_hit, restore_places, DriverHold, LimitHit, PIN_TOL};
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

/// Two values of one driver that a table couple sets from both sides agree within this, relative (`1 + |value|`).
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
    /// The first thing the pose touches (a crossing before a near miss), when contact checking is on.
    pub contact: Option<ContactInfo>,
    /// The pose drives both sides of a gear, rackPinion or screw (or one side of one whose other side is fixed or set by the
    /// coupling's own drive) to values the coupling cannot join.
    pub conflict: Option<CouplingConflict>,
    /// A refused pose of a closed loop: the mates that miss the most (largest first; `mates` on the wire, left out when empty).
    pub mates: Vec<String>,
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
            .map(|(id, p)| Obj::new().put("id", id.as_str()).put("place", regen::frame_json(&p.to_xform().to_frame())).build())
            .collect();
        let mut o = Obj::new().put("ok", self.error.is_none()).put("places", Json::Arr(places));
        if let Some((code, mate)) = &self.error {
            o = o.put("error", code.as_str());
            if let Some(m) = mate {
                o = o.put("mate", m.as_str());
            }
            if !self.mates.is_empty() && self.conflict.is_none() {
                o = o.put("mates", Json::Arr(self.mates.iter().map(|m| Json::Str(m.clone())).collect()));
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
fn loop_mates(br: &Brep) -> Vec<bool> {
    let asm = &br.asm;
    let ground = asm.components.iter().position(|c| c.fixed);
    let node = |k: usize| if asm.components[k].fixed { ground.unwrap() } else { k };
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
            let mut up: Vec<usize> = (0..asm.components.len()).collect();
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
        let natural = asm.mates.iter().map(|m| Natural { angle: m.ext.as_ref().and_then(|e| e.angle) }).collect();
        let mates = asm.mates.iter().map(|m| (m.id.clone(), m.kind, m.mover)).collect();
        let on_loop = loop_mates(&br);
        Runner { br, natural, mates, on_loop, conflict: None, loop_conflict: vec![] }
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
        self.conflict = None;
        // `couple` relations: a follower takes ratio x leader + offset (or its table's value) from a driven leader, and the leader
        // of a table couple is found from a driven follower (chains settle in a few passes)
        let pose = self.couple_pose(pose)?;
        let pose = &pose[..];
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
        let r: Result<(), FeatureError> = solve_all(&mut self.br, first.unwrap_or(0));
        if let Err(e) = &r {
            if let Some((_, Json::Arr(a))) = e.params.iter().find(|(k, _)| k == "mates") {
                self.loop_conflict = a.iter().filter_map(|m| m.as_str().map(str::to_string)).collect();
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
    /// The pose with the values its `couple` relations give: a follower not in the pose takes its leader's value through the
    /// couple, and, when the assembly has a table couple, a leader not in the pose is found from its follower: through the
    /// inverse of a table, or `(follower - offset) / ratio` for a linear couple. (An assembly without a table couple keeps the
    /// forward pass it always had: there a follower listed alone moves alone and its leader stays.) Refused: a
    /// follower listed with its leader in the pose (`mateConflict`), a leader outside the rows of a table without a period
    /// (`outOfRange`), a follower whose table has no single leader for it (`coupleNotInvertible`), a value set from two sides
    /// that disagree (`mateConflict`); the last three with `coupling`, `mates` [leader, follower] and `detail`.
    fn couple_pose(&mut self, pose: &[(String, f64)]) -> Result<Vec<(String, f64)>, (String, Option<String>)> {
        let mut pose: Vec<(String, f64)> = pose.to_vec();
        let listed = pose.len();
        let couples = &self.br.asm.couples;
        let tables = couples.iter().any(|c| c.table.is_some());
        if !tables {
            // (no table: exactly the forward pass this always was)
            for _ in 0..=couples.len() {
                let mut grew = false;
                for c in couples {
                    let Some(lv) = pose.iter().find(|(id, _)| *id == c.leader).map(|(_, v)| *v) else { continue };
                    if pose.iter().take(listed).any(|(id, _)| *id == c.follower) {
                        return Err(("mateConflict".to_string(), Some(c.follower.clone())));
                    }
                    if !pose.iter().any(|(id, _)| *id == c.follower) {
                        pose.push((c.follower.clone(), c.ratio * lv + c.offset));
                        grew = true;
                    }
                }
                if !grew {
                    break;
                }
            }
            return Ok(pose);
        }
        let refuse = |code: &str, c: &super::mate::CoupleRec, detail: String| -> (String, Option<String>, CouplingConflict) {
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
    /// The check of the `couple` relations in a solved pose (only in an assembly with a table couple): every couple whose two
    /// drivers the pose sets, measured afresh from the placed parts. The leader must sit at its value (a hinge or revolute within
    /// [`ANG_TOL`] radians, modulo a turn; a slot, slide or slider within [`POS_TOL`] mm) and the follower at the couple's value
    /// for that leader value, re-evaluated here. Drivers that are not placed by a drive of their own (a distance or angle mate, a
    /// gear's angle) are not measured here: the mate check of the pose covers them.
    fn couple_check(&self, pose: &[(String, f64)]) -> Option<CouplingConflict> {
        if !self.br.asm.couples.iter().any(|c| c.table.is_some()) {
            return None;
        }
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
    pub fn places(&self) -> Vec<Xf> {
        self.br.asm.components.iter().map(|c| c.place).collect()
    }
    pub fn restore(&mut self, places: &[Xf]) {
        restore_places(&mut self.br, places);
    }
    fn named(&self) -> Vec<(String, Xf)> {
        self.br.asm.components.iter().map(|c| (c.id.clone(), c.place)).collect()
    }
}

/// Solve `poses` (each `[(mate id, value)]`) on a copy of `body` / `asm`, without contact checking.
/// An unknown or undrivable mate fails the whole request (`Err((code, mate))`);
/// a pose the mates cannot satisfy is reported in that pose and the sweep goes on
/// from the last good pose.
pub fn solve_poses(body: &Body, asm: &Assembly, poses: &[Vec<(String, f64)>]) -> Result<Vec<Pose>, (String, String)> {
    solve_poses_with(body, asm, poses, &ContactOpts::off())
}

/// [`solve_poses`] with the contact options: each solved pose carries the first contact (or near miss) it has.
pub fn solve_poses_with(body: &Body, asm: &Assembly, poses: &[Vec<(String, f64)>], opts: &ContactOpts) -> Result<Vec<Pose>, (String, String)> {
    let mut run = Runner::new(body, asm);
    for p in poses {
        for (id, _) in p {
            run.driver(id)?;
        }
    }
    let scene = opts.check.then(|| Scene::build(body, asm, opts.chord.unwrap_or_else(|| default_chord(body))));
    let exempt = scene.as_ref().map(|s| s.baseline(&run.places())).unwrap_or_default();
    let mut out = Vec::with_capacity(poses.len());
    for p in poses {
        let r = run.solve(p);
        let contact = match (&scene, &r) {
            (Some(s), Ok(())) => s.contacts(&run.places(), opts.clearance, &exempt, false).first().map(|c| contact_info(s, c)),
            _ => None,
        };
        let mates = if r.is_err() { std::mem::take(&mut run.loop_conflict) } else { vec![] };
        out.push(Pose { error: r.err(), places: run.named(), contact, conflict: run.conflict.clone(), mates });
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
}
impl Default for SweepOpts {
    fn default() -> Self {
        SweepOpts { contact: ContactOpts::default(), steps: 200, tol: 0.01, hold: vec![], branch_jump: None, bisect_ms: DEFAULT_BISECT_MS }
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
        let stop = classify_failure(&mut run, &pose_at(from), stop);
        let conflict = conflict.filter(|_| matches!(stop, StopReason::Solver { .. }));
        return Ok(SweepResult { driver: driver.into(), from, to, reached: from, stop, start_contacts: vec![], poses_solved: solved, bisect_capped: false, conflict });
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
        s.contacts(&run.places(), o.contact.clearance, &exempt, false).first().map(|c| contact_info(s, c))
    };
    // contact already at the start: nothing can be reached
    if let Some(c) = contact_at(&run) {
        return Ok(SweepResult { driver: driver.into(), from, to, reached: from, stop: StopReason::Contact(c), start_contacts, poses_solved: solved, bisect_capped: false, conflict: None });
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
                return Ok(SweepResult { driver: driver.into(), from, to, reached: free, stop: StopReason::BranchJump { component: scene_name(&run, comp) }, start_contacts, poses_solved: solved, bisect_capped: false, conflict: None });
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
                        Some(Blocked::Solver(code, _)) if code == MOTION_DEADLINE => {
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
                let stop = match hi_stop {
                    Blocked::Contact(c) => StopReason::Contact(c),
                    // out of time: the solver's own word, not classified further (that is one more failing solve)
                    Blocked::Solver(code, c) if capped => {
                        conflict = c;
                        StopReason::Solver { code }
                    }
                    Blocked::Solver(code, c) => {
                        // a limits mate that would be violated, or the solver failing for another reason
                        run.restore(&free_places);
                        let stop = classify_failure(&mut run, &pose_at(hi), StopReason::Solver { code });
                        conflict = c.filter(|_| matches!(stop, StopReason::Solver { .. }));
                        stop
                    }
                };
                return Ok(SweepResult { driver: driver.into(), from, to, reached: lo, stop, start_contacts, poses_solved: solved, bisect_capped: capped, conflict });
            }
        }
    }
    Ok(SweepResult { driver: driver.into(), from, to, reached: to, stop: StopReason::Range, start_contacts, poses_solved: solved, bisect_capped: false, conflict: None })
}

enum Blocked {
    Contact(ContactInfo),
    Solver(String, Option<CouplingConflict>),
}

fn probe(run: &mut Runner, pose: &[(String, f64)], contact: &dyn Fn(&Runner) -> Option<ContactInfo>, solved: &mut usize) -> Option<Blocked> {
    *solved += 1;
    if let Err((code, _)) = run.solve(pose) {
        return Some(Blocked::Solver(code, run.conflict.clone()));
    }
    contact(run).map(Blocked::Contact)
}

/// A pose that failed to solve: when the same pose solves with the `limits` mates ignored and one of them is beyond its bound,
/// the stop is that limit; otherwise the solver.
fn classify_failure(run: &mut Runner, pose: &[(String, f64)], dflt: StopReason) -> StopReason {
    // with nothing that can be a limit the answer is `dflt` whatever the solve does: skip it (a failing solve is the costly kind)
    if !has_limits(&run.br.asm) {
        return dflt;
    }
    let saved = run.places();
    run.br.asm.skip_limits = true;
    let ok = run.solve(pose).is_ok();
    let hit = if ok { limit_violation(&run.br) } else { None };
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
                match &self.conflict {
                    Some(c) => c.put(stop),
                    None => stop,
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

/// The `solvePoses` reply: `{drivers, poses:[{ok, places, contact?, error?, mate?}]}`, or
/// `{error, mate}` for an unknown / undrivable driver. `contact` (default true), `clearance` and `chord` in the request.
pub fn reply(body: &Body, asm: &Assembly, msg: &Json) -> Json {
    match solve_poses_with(body, asm, &parse_poses(msg), &ContactOpts::from_json(msg)) {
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
    let mut o = SweepOpts { contact: ContactOpts::from_json(msg), ..SweepOpts::default() };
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
