//! The file's own intermediate solids as an oracle for the history (see `ck_sldprt::states`).
//!
//! A part file keeps, for the features of its last rebuild, the solid as it was after each of them. Where the file keeps
//! such a state, a question the final body cannot settle is asked of it instead: which faces a draft tilted and what they
//! were before, and whether the body rebuilt up to a step is the file's body after that feature.
//!
//! The states are read on demand (each is a full build of the body at that mark) and kept for the part being rebuilt.

use crate::Outcome;
use ck_geom::Vec3;
use ck_recog::model::{Kind, Model};
use ck_sldprt::meta::SwFeature;
use ck_sldprt::states::{Raw, States};
use ck_sldprt::Limits;
use ck_topo::body::{Body, FaceId};
use std::cell::{Cell, RefCell};
use std::collections::HashMap;
use std::rc::Rc;
use std::sync::Arc;

/// The file's solid at one mark.
pub struct StateBody {
    pub body: Body,
    /// The surface of each face, by the file's body and face id (the ids a face keeps through the history).
    pub kinds: HashMap<(i64, i64), Kind>,
    /// The feature tags the faces had at the mark, by face index (feature id, kind code), and the file's id of each face.
    pub tags: Vec<Vec<(i64, i64)>>,
    pub keys: Vec<Option<(i64, i64)>>,
    pub faces: usize,
    /// The state's parts as the reader gives them (the regions of the `importBody` that puts the state in place).
    pub parts: Vec<ck_sldprt::build::PartRead>,
    /// Rule breaks met while rolling back to the mark (0 for a sound state).
    pub faults: usize,
    /// The mass figures below, measured on first use: most states are asked only for their faces (a draft's planes before
    /// and after it), and an integral over the free-form faces of a large state is the larger part of its cost.
    mass: std::cell::OnceCell<StateMass>,
}

struct StateMass {
    volume: f64,
    com: Vec3,
    sound: bool,
    freeform_area: f64,
}

impl StateBody {
    fn mass(&self) -> &StateMass {
        self.mass.get_or_init(|| {
            let mp = ck_topo::mass::mass_props(&self.body);
            let (sound, freeform_area) = {
                let m = Model::new(&self.body);
                let ff = bspline_area(&self.body);
                (!m.faces.iter().any(|&f| m.area(f).abs() < 1e-8 * mp.area.abs()), ff)
            };
            StateMass { volume: mp.volume, com: mp.com, sound, freeform_area }
        })
    }
    pub fn volume(&self) -> f64 {
        self.mass().volume
    }
    /// Centre of mass.
    pub fn com(&self) -> Vec3 {
        self.mass().com
    }
    /// No face of the solid is built with next to no area (a face that is, an extruded ellipse of some files, leaves the
    /// volume of the state wrong: such a state says nothing about a rebuilt body's mass).
    pub fn sound(&self) -> bool {
        self.mass().sound
    }
    /// The area of the solid's B-spline faces (the file's own fits: see [`mass_match`]).
    pub fn freeform_area(&self) -> f64 {
        self.mass().freeform_area
    }
}

struct Oracle {
    raw: Arc<Raw>,
    /// The final body the oracle belongs to (address and face count: a `Tagged` built by hand has no oracle).
    body: usize,
    faces: usize,
    /// The file's (body, face) id of each face of the final body, by face index.
    keys: Vec<Option<(i64, i64)>>,
    /// Read on first use; `Some(None)` when the file's states cannot be read.
    states: Option<Option<States>>,
    built: HashMap<usize, Option<Rc<StateBody>>>,
}

thread_local! {
    static ORACLE: RefCell<Option<Oracle>> = const { RefCell::new(None) };
    static ON: Cell<bool> = const { Cell::new(true) };
}

/// The oracle of the part being rebuilt (set by `Tagged::from_import`).
pub fn set(imp: &ck_sldprt::SldprtImport) {
    let o = imp.states.as_ref().map(|raw| {
        let mut keys = vec![None; imp.body.faces.len()];
        for p in &imp.parts {
            for (f, xt) in p.faces.iter().zip(&p.face_xt) {
                if let Some(k) = keys.get_mut(f.idx()) {
                    *k = Some((p.body, *xt));
                }
            }
        }
        Oracle { raw: raw.clone(), body: &imp.body as *const Body as usize, faces: imp.body.num_faces(), keys, states: None, built: HashMap::new() }
    });
    ORACLE.with(|x| *x.borrow_mut() = o);
}

/// Switch the oracle (returns the previous setting): the corpus compares the history read with and without it.
pub fn enable(on: bool) -> bool {
    ON.with(|x| x.replace(on))
}

fn with<T>(body: &Body, f: impl FnOnce(&mut Oracle, &States) -> Option<T>) -> Option<T> {
    if !ON.with(|x| x.get()) {
        return None;
    }
    ORACLE.with(|x| {
        let mut g = x.borrow_mut();
        let o = g.as_mut()?;
        if o.body != body as *const Body as usize || o.faces != body.num_faces() {
            return None;
        }
        if o.states.is_none() {
            o.states = Some(States::from_raw(&o.raw, &Limits::default()).ok().filter(|s| !s.marks.is_empty()));
        }
        // (taken out while `f` runs: `f` fills the cache of built states)
        match o.states.take().flatten() {
            Some(st) => {
                let r = f(o, &st);
                o.states = Some(Some(st));
                r
            }
            None => {
                o.states = Some(None);
                None
            }
        }
    })
}

fn built(o: &mut Oracle, st: &States, back: usize) -> Option<Rc<StateBody>> {
    if let Some(b) = o.built.get(&back) {
        return b.clone();
    }
    let b = st.tagged_at(back, &Limits::default()).ok().map(|(b, tags, faults)| {
        let mut kinds = HashMap::new();
        let mut keys = vec![None; b.body.faces.len()];
        {
            let m = Model::new(&b.body);
            for p in &b.parts {
                for (f, xt) in p.faces.iter().zip(&p.face_xt) {
                    kinds.insert((p.body, *xt), m.kind(*f).clone());
                    if let Some(k) = keys.get_mut(f.idx()) {
                        *k = Some((p.body, *xt));
                    }
                }
            }
        }
        Rc::new(StateBody { faces: b.body.num_faces(), body: b.body, parts: b.parts, kinds, tags, keys, faults: faults.total(), mass: Default::default() })
    });
    o.built.insert(back, b.clone());
    b
}

/// The file's solid before feature `id` (`body`: the final body of the part being rebuilt). `None` when the file keeps no
/// such state or it does not build.
pub fn before(body: &Body, id: i64) -> Option<Rc<StateBody>> {
    let id = u16::try_from(id).ok()?;
    with(body, |o, st| built(o, st, st.before(id)?))
}

/// The file's solid after feature `id`.
pub fn after(body: &Body, id: i64) -> Option<Rc<StateBody>> {
    let id = u16::try_from(id).ok()?;
    with(body, |o, st| built(o, st, st.after(id)?.back?))
}

/// How many changes back from the file's solid the state after feature `id` lies (0: the solid itself).
pub fn back_after(body: &Body, id: i64) -> Option<usize> {
    let id = u16::try_from(id).ok()?;
    with(body, |_, st| st.after(id)?.back)
}

/// How many changes back from the file's solid the state before feature `id` lies.
pub fn back_before(body: &Body, id: i64) -> Option<usize> {
    let id = u16::try_from(id).ok()?;
    with(body, |_, st| st.before(id))
}

/// The file's solid `back` changes before the final one.
pub fn state(body: &Body, back: usize) -> Option<Rc<StateBody>> {
    with(body, |o, st| built(o, st, back))
}

/// The plane face `g` of the final body lay on before feature `id`: `None` when the file keeps no sound state before the
/// feature, `Some(None)` when the face was not there then or was not planar.
pub fn plane_before(m: &Model, id: i64, g: FaceId) -> Option<Option<(Vec3, f64)>> {
    let key = ORACLE.with(|x| x.borrow().as_ref().and_then(|o| o.keys.get(g.idx()).copied().flatten()));
    let s = before(m.b, id).filter(|s| s.faults == 0)?;
    Some(key.and_then(|k| match s.kinds.get(&k) {
        Some(Kind::Plane { n, d }) => Some((*n, *d)),
        _ => None,
    }))
}

pub fn same_plane(a: (Vec3, f64), b: (Vec3, f64)) -> bool {
    a.0.dot(b.0) > 1.0 - 1e-9 && (a.1 - b.1).abs() < 1e-6 * (1.0 + a.1.abs())
}

/// A step of a history read against the file's own solid after that feature.
#[derive(Debug, Clone)]
pub struct StepState {
    /// Index into `Outcome::steps`.
    pub step: usize,
    /// The file's solid after the feature: faces and volume.
    pub file: (usize, f64),
    /// The rebuilt body's volume after the step, where the read kept it (the local checks of a history that stops).
    pub rebuilt: Option<f64>,
}

impl StepState {
    /// The rebuilt body has the volume of the file's solid (1e-6 relative); `None` when the read kept no volume.
    pub fn agrees(&self) -> Option<bool> {
        self.rebuilt.map(|v| (v - self.file.1).abs() <= 1e-6 * self.file.1.abs().max(1e-9))
    }
}

/// The steps of `out` whose feature the file keeps a state for, with that state (`body`: the final body).
pub fn steps(body: &Body, out: &Outcome) -> Vec<StepState> {
    let mut v = vec![];
    for (i, s) in out.steps.iter().enumerate() {
        if let Some(st) = after(body, s.sw_id) {
            v.push(StepState { step: i, file: (st.faces, st.volume()), rebuilt: out.checks.get(i).and_then(|c| c.vol) });
        }
    }
    v
}

/// Whether the file's states around feature `id` show it tilting a plane face: some face is a plane before and after the
/// feature and not the same one. The states of a feature that shows no such change say nothing about a draft (the mark
/// may be another feature's), so they are not used for one.
pub fn tilts(m: &Model, id: i64) -> bool {
    let (Some(a), Some(b)) = (before(m.b, id), after(m.b, id)) else { return false };
    if a.faults > 0 || b.faults > 0 {
        return false;
    }
    a.kinds.iter().any(|(k, ka)| match (ka, b.kinds.get(k)) {
        (Kind::Plane { n, d }, Some(Kind::Plane { n: n2, d: d2 })) => !same_plane((*n, *d), (*n2, *d2)),
        _ => false,
    })
}

/// The features in the order the file rebuilt them, when its feature list is in another: the list follows the order the
/// features were made in, and one that was moved up the tree afterwards still stands where it was made. The saved states
/// are in the order of the rebuild, so a feature whose state is earlier than that of a feature listed before it is moved in
/// front of the first such feature (features with no state keep their place). `None` when the list is in the order of the
/// states, or the file keeps none.
pub fn regen_order(body: &Body, features: &[SwFeature]) -> Option<Vec<SwFeature>> {
    // (changes back from the current mark: the smaller, the later the state)
    let backs: Vec<Option<usize>> = with(body, |_, st| Some(features.iter().map(|f| u16::try_from(f.id).ok().and_then(|id| st.after(id)).and_then(|m| m.back)).collect()))?;
    let mut order: Vec<usize> = (0..features.len()).collect();
    let mut moved = false;
    for p in 0..order.len() {
        let Some(b) = backs[order[p]] else { continue };
        if let Some(q) = order[..p].iter().position(|&k| backs[k].is_some_and(|bk| bk < b)) {
            let k = order.remove(p);
            order.insert(q, k);
            moved = true;
        }
    }
    moved.then(|| order.into_iter().map(|k| features[k].clone()).collect())
}

/// Free-form faces of a saved state are the file's fits, a few micrometres off the exact surface in places: a drafted
/// extruded ellipse (NIST CTC 02 Draft7/8) is kept as a cubic ruled B-spline up to 6.3e-3 mm (2.7e-3 mm on average) inside
/// the exact constant-angle draft, always on the same side, 36 mm3 per wall (the drafted round bosses beside them, kept as
/// cones, agree exactly). A step's volume may differ by this much per unit area of the state's B-spline faces; such a step
/// is close, not exact. Only the history's step check (is the body rebuilt up to a step the file's solid after it) uses it.
pub const STATE_FIT: f64 = 3e-3;

/// How a rebuilt body compares with a saved state of the file.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MassMatch {
    /// Volume within 1e-6 relative and the centre of mass.
    Exact,
    /// The centre of mass, and the volume only within the state's own fit of its free-form faces (`STATE_FIT` times their
    /// area on top of 1e-6 relative).
    Close,
    Differs,
}

/// The verdict from the numbers: the volume difference `dv`, the state's volume, the area of its B-spline faces, and the
/// distance between the centres of mass.
pub fn mass_verdict(dv: f64, volume: f64, freeform_area: f64, com_dist: f64) -> MassMatch {
    if !(com_dist <= 1e-5 * (1.0 + volume.abs().cbrt())) {
        return MassMatch::Differs;
    }
    let tol = 1e-6 * volume.abs().max(1e-9);
    if dv.abs() <= tol {
        MassMatch::Exact
    } else if dv.abs() <= tol + STATE_FIT * freeform_area.max(0.0) {
        MassMatch::Close
    } else {
        MassMatch::Differs
    }
}

/// The area of the B-spline faces of `b` (the file's fits, see [`STATE_FIT`]).
pub fn bspline_area(b: &Body) -> f64 {
    let m = Model::new(b);
    m.faces.iter().filter(|&&f| matches!(b.face(f).surface, ck_geom::surface::Surface::BSpline(_))).map(|&f| m.area(f).abs()).sum()
}

/// The whole-body check's allowance for the file's fits, from the numbers: a rebuild that is not the file's final solid
/// by the usual check, but whose steps include one that gave the file's solid after it only within [`STATE_FIT`], is
/// close when [`mass_verdict`] (the volume difference `dv`, the file's volume, the area of the file's B-spline faces, the
/// distance between the centres of mass) allows it and the surface areas agree to 1e-6 relative (`area_rel`; a fit a few
/// micrometres off barely moves the area). Never exact: an exact mass verdict here (volume within 1e-6) with a check that
/// failed is not shown to be the same solid by the mass alone, so it stays `Differs`.
pub fn whole_fit_verdict(dv: f64, volume: f64, freeform_area: f64, com_dist: f64, area_rel: f64) -> MassMatch {
    if !(area_rel < 1e-6) {
        return MassMatch::Differs;
    }
    match mass_verdict(dv, volume, freeform_area, com_dist) {
        MassMatch::Close => MassMatch::Close,
        _ => MassMatch::Differs,
    }
}

/// A rebuilt body against the file's solid `s` as far as its mass tells: the volume and the centre of mass (a feature put on
/// the wrong side of a symmetric part keeps the volume). See [`mass_verdict`].
pub fn mass_match(b: &Body, s: &StateBody) -> MassMatch {
    let mp = ck_topo::mass::mass_props(b);
    mass_verdict(mp.volume - s.volume(), s.volume(), s.freeform_area(), mp.com.dist(s.com()))
}

/// The rebuilt body is the file's solid `s`, exactly or within the state's fit ([`mass_match`] not `Differs`).
pub fn same_mass(b: &Body, s: &StateBody) -> bool {
    mass_match(b, s) != MassMatch::Differs
}
