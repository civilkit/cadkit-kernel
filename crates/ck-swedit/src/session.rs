//! One running regeneration of the feature list the read-back builds, extended step by step.
//!
//! Reading a history back regenerates the document so far at many points: before a blend (to name its supports in
//! the rebuilt body), before an extrude (the material it joins or cuts), at the end (the whole body), and once more
//! with a body snapshot after every step (the prefix checks). Each of those used to start over from the first
//! feature, so the cost of a file with `n` blends grew with `n` squared. The features only ever grow at the end, so
//! the regeneration is resumed instead (`ck_model::regen::regen_from`, as the app's regen cache does): the executor
//! and the result so far stay, the features not yet run are run, and a feature list that no longer starts with the
//! features already run starts a new regeneration. The body after any feature is the one a fresh regeneration of
//! the list up to it makes (a feature sees the features before it only), which is what the checks read.

use ck_json::{Json, Obj};
use ck_model::features::{Brep, BrepSnap};
use ck_model::regen::{self, FeatureExec, RegenOpts, RegenResult, Tracer};
use ck_model::Part;
use ck_topo::body::Body;
use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;

#[derive(Default)]
struct Noop;
impl Tracer for Noop {
    fn begin(&mut self, _label: &str) -> usize {
        0
    }
    fn relabel(&mut self, _id: usize, _label: &str) {}
    fn end(&mut self, _id: usize) {}
}

/// `ck_recog::rebuild`'s executor, keeping the body after every feature it ran.
struct Exec {
    brep: Brep,
    labels: Noop,
    after: HashMap<String, Option<Body>>,
    /// The state after the last feature run (shared with the checkpoint recorder).
    last: Rc<RefCell<Option<BrepSnap>>>,
    /// The body an `importBody` feature puts in place (the read-back has no file data: `undo.rs`).
    start: Option<Rc<Body>>,
    /// The id of the feature `exec` ran last (taken by the checkpoint recorder: which feature of the list left a body in `after`).
    ran: Rc<RefCell<Option<String>>>,
}

impl Exec {
    /// Run a feature on the body as it is; inside [`pooled`], a blend refused there before is refused at once.
    fn build(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        if POOLING.with(std::cell::Cell::get) {
            crate::refused::exec(&mut self.brep, s, f, |br, s, f| br.exec(s, f))
        } else {
            self.brep.exec(s, f)
        }
    }
}

impl FeatureExec for Exec {
    fn tracer(&mut self) -> Option<&mut dyn Tracer> {
        Some(&mut self.labels)
    }
    fn face_count(&self) -> Option<usize> {
        self.brep.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.brep.face_frame(s, face)
    }
    fn edge_line(&mut self, s: &regen::RegenState, faces: &[String], at: Option<[f64; 3]>) -> Option<(ck_core::linalg::Vec3, ck_core::linalg::Vec3)> {
        self.brep.edge_line(s, faces, at)
    }
    fn edge_seg(&mut self, s: &regen::RegenState, faces: &[String], at: Option<ck_core::linalg::Vec3>) -> Option<ck_ops::sweep::PathSeg> {
        self.brep.edge_seg(s, faces, at)
    }
    fn vertex_point(&mut self, s: &regen::RegenState, faces: &[String], at: Option<ck_core::linalg::Vec3>) -> Option<ck_core::linalg::Vec3> {
        self.brep.vertex_point(s, faces, at)
    }
    fn face_surf(&mut self, s: &regen::RegenState, face: &str) -> Option<regen::FaceSurf> {
        self.brep.face_surf(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        let kept = f.raw.get("state").and_then(|n| n.as_f64()).filter(|_| f.type_name == "importBody");
        let r = match &self.start {
            // (a step kept as the file's solids, `kept.rs`)
            _ if kept.is_some() => crate::kept::exec(&mut self.brep, f, kept.unwrap_or(0.0) as usize),
            // (what `importBody` with `replace` does with the file's solid, which the start body already is)
            Some(b) if f.type_name == "importBody" => {
                self.brep.body = None;
                self.brep.surfs.clear();
                // (the start body's faces are named for `F1`: named for this feature, as the file's import names them)
                let mut b = (**b).clone();
                if f.id != "F1" {
                    for face in b.faces.iter_mut().filter(|x| x.name.feature == "F1") {
                        face.name.feature = f.id.clone();
                    }
                }
                self.brep.combine(&b, ck_model::features::extrude::Combine::Separate, false)
            }
            _ => {
                // (`SW_EXEC_LOG`: every feature the reads run, with its time: where a read's regenerations go)
                if std::env::var_os("SW_EXEC_LOG").is_some() {
                    // (with content keys of the feature and of the body it ran on: which runs repeat the very same work)
                    let fk = {
                        use std::hash::{Hash, Hasher};
                        let mut h = std::collections::hash_map::DefaultHasher::new();
                        ck_json::to_string(&f.raw).hash(&mut h);
                        h.finish()
                    };
                    let bk = self.brep.body.as_ref().map_or(0, |b| {
                        let fp = ck_model::features::central_validate::fingerprint(b);
                        fp.3 ^ (fp.0 as u64) << 40 ^ (fp.2 as u64) << 20
                    });
                    let (t0, w0) = (std::time::Instant::now(), ck_core::budget::work());
                    let r = self.build(s, f);
                    eprintln!("SW_EXEC {} {} {:.4}s {} work {} feature {fk:016x} body {bk:016x}", f.type_name, f.id, t0.elapsed().as_secs_f64(), if r.is_ok() { "ok" } else { "err" }, ck_core::budget::work() - w0);
                    r
                } else {
                    self.build(s, f)
                }
            }
        };
        *self.last.borrow_mut() = Some(self.brep.save(None));
        self.after.insert(f.id.clone(), self.brep.body.clone());
        *self.ran.borrow_mut() = Some(f.id.clone());
        r
    }
}

/// Records the state after every feature, to start again from the longest prefix a later list shares.
struct Rec {
    cps: Rc<RefCell<Vec<Cp>>>,
    last: Rc<RefCell<Option<BrepSnap>>>,
    ran: Rc<RefCell<Option<String>>>,
}

impl regen::Checkpoint for Rec {
    fn after(&mut self, _index: usize, _ran: bool, state: &regen::RegenState, _exec: &mut dyn FeatureExec) {
        let ran = self.ran.borrow_mut().take();
        self.cps.borrow_mut().push((state.result.clone(), self.last.borrow().clone(), ran));
    }
}

/// The state after one feature of the list run: the regen result, the executor's state, and the feature's id when the
/// executor ran it (its body is then in `Exec::after`).
type Cp = (RegenResult, Option<BrepSnap>, Option<String>);

/// A finished session's run, kept for the next sessions (`POOL`).
struct Pooled {
    start: Option<Rc<Body>>,
    done: Vec<Json>,
    cps: Vec<Cp>,
}

/// How many finished sessions are kept.
const POOL_KEEP: usize = 2;

thread_local! {
    /// The runs of the last sessions that ended. A history is read several times over (with and without the file's
    /// sketches, in the listed order and in the order of the file's states, from the final body and from the saved
    /// states), and those reads emit the same features up to the point where they part; a new session starts from the
    /// longest run of these that its list begins with instead of running those features again. The state after a feature
    /// is the one a fresh regeneration of the list up to it makes (see the module doc), so this changes no result.
    static POOL: RefCell<Vec<Pooled>> = const { RefCell::new(Vec::new()) };
    /// Whether ending sessions go to the pool (inside [`pooled`] only).
    static POOLING: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// Run `f` with the sessions it ends kept for the sessions it starts after them (`POOL`); the pool is emptied after, so
/// nothing is held on to between reads (or shared between parts).
pub fn pooled<T>(f: impl FnOnce() -> T) -> T {
    struct Guard(bool);
    impl Drop for Guard {
        fn drop(&mut self) {
            let _ = POOLING.try_with(|x| x.set(self.0));
            if !self.0 {
                let _ = POOL.try_with(|x| x.borrow_mut().clear());
                crate::refused::clear();
            }
        }
    }
    let _g = Guard(POOLING.with(|x| x.replace(true)));
    f()
}

/// Put a run in the pool: a run another one in it begins with adds nothing; past `POOL_KEEP` the shortest run goes (the
/// many short sessions the reading runs on the side would otherwise push out the long ones of whole reads).
fn keep(v: &mut Vec<Pooled>, p: Pooled) {
    if v.iter().any(|q| q.start.as_ref().map(Rc::as_ptr) == p.start.as_ref().map(Rc::as_ptr) && q.done.len() >= p.done.len() && q.done[..p.done.len()] == p.done[..]) {
        return;
    }
    v.retain(|q| !(q.start.as_ref().map(Rc::as_ptr) == p.start.as_ref().map(Rc::as_ptr) && p.done.len() >= q.done.len() && p.done[..q.done.len()] == q.done[..]));
    v.insert(0, p);
    while v.len() > POOL_KEEP {
        let i = (0..v.len()).min_by_key(|&i| (v[i].done.len(), std::cmp::Reverse(i))).expect("not empty");
        v.remove(i);
    }
}

impl Drop for Session {
    fn drop(&mut self) {
        let cps = std::mem::take(&mut *self.cps.borrow_mut());
        if self.done.is_empty() || cps.len() != self.done.len() || !POOLING.try_with(|x| x.get()).unwrap_or(false) {
            return;
        }
        let p = Pooled { start: self.ex.start.clone(), done: std::mem::take(&mut self.done), cps };
        let _ = POOL.try_with(|x| keep(&mut x.borrow_mut(), p));
    }
}

pub struct Session {
    ex: Exec,
    result: RegenResult,
    /// The features run so far.
    done: Vec<Json>,
    /// The result and executor state after each of them.
    cps: Rc<RefCell<Vec<Cp>>>,
}

impl Default for Session {
    fn default() -> Self {
        Session::new()
    }
}

impl Session {
    pub fn new() -> Session {
        Session::with_start(None)
    }

    /// A session in which an `importBody` feature puts `start` in place (the file's solid as the document's
    /// `importBody` reads it: `Tagged::start`).
    pub fn with_start(start: Option<Rc<Body>>) -> Session {
        Session { ex: Exec { brep: Brep::new(), labels: Noop, after: HashMap::new(), last: Rc::default(), start, ran: Rc::default() }, result: RegenResult::default(), done: vec![], cps: Rc::default() }
    }

    /// Run the features of `feats` not yet run (all of them when `feats` does not start with the ones run). With
    /// `exact`, the session then stands at the end of `feats`: a list that is a proper prefix of the ones run
    /// starts over.
    fn run(&mut self, feats: &[Json], exact: bool) -> Result<(), String> {
        // the features both lists start with
        let c = self.done.iter().zip(feats).take_while(|(a, b)| a == b).count();
        if c == feats.len() && c < self.done.len() && !exact {
            return Ok(());
        }
        if c < self.done.len() {
            // start again from the state after feature `c - 1` (the later features are run again)
            let cp = if c > 0 { self.cps.borrow().get(c - 1).cloned() } else { None };
            match cp {
                Some((result, snap, _)) => {
                    self.cps.borrow_mut().truncate(c);
                    self.done.truncate(c);
                    self.result = result;
                    match snap {
                        Some(sn) => self.ex.brep.load(&sn),
                        None => self.ex.brep = Brep::new(),
                    }
                    *self.ex.last.borrow_mut() = snap_of(&self.ex.brep, &self.cps);
                }
                None => *self = Session::with_start(self.ex.start.clone()),
            }
        }
        self.from_pool(feats, c.min(self.done.len()));
        if self.done.len() == feats.len() {
            return Ok(());
        }
        let part_json = Obj::new().put("format", "ck-part").put("version", 1.0).put("bodyRules", ck_model::BODY_RULES as f64).put("features", Json::Arr(feats.to_vec())).build();
        let part = Part::from_json(&part_json)?;
        let resume = (!self.done.is_empty()).then(|| regen::Resume { next: self.done.len(), result: std::mem::take(&mut self.result), axes: vec![] });
        let mut rec = Rec { cps: self.cps.clone(), last: self.ex.last.clone(), ran: self.ex.ran.clone() };
        self.result = regen::regen_from(&part, &RegenOpts::default(), &mut self.ex, resume, Some(&mut rec));
        self.done = feats.to_vec();
        Ok(())
    }

    /// Take the state after `feats[..n]` from a pooled run that begins with more of `feats` than the `c` features this
    /// session stands after (it then stands after those).
    fn from_pool(&mut self, feats: &[Json], c: usize) {
        let start = self.ex.start.as_ref().map(Rc::as_ptr);
        let Some((n, p)) = POOL.with(|x| {
            let mut v = x.borrow_mut();
            let (n, i) = v.iter().enumerate().filter(|(_, p)| p.start.as_ref().map(Rc::as_ptr) == start).map(|(i, p)| (p.done.iter().zip(feats).take_while(|(a, b)| a == b).count(), i)).filter(|x| x.0 > c).min_by_key(|x| (std::cmp::Reverse(x.0), x.1))?;
            Some((n, v.remove(i)))
        }) else {
            return;
        };
        if self.done.len() > c {
            self.cps.borrow_mut().truncate(c);
            self.done.truncate(c);
        }
        // (the body a feature left is its checkpoint's: `Exec::exec` takes both from the executor at the same point)
        for cp in &p.cps[c..n] {
            if let (Some(id), Some(sn)) = (&cp.2, &cp.1) {
                self.ex.after.insert(id.clone(), (*sn.body).clone());
            }
        }
        self.cps.borrow_mut().extend(p.cps[c..n].iter().cloned());
        self.done.extend(feats[c..n].iter().cloned());
        let (result, snap, _) = &p.cps[n - 1];
        self.result = result.clone();
        match snap {
            Some(sn) => self.ex.brep.load(sn),
            None => self.ex.brep = Brep::new(),
        }
        *self.ex.last.borrow_mut() = snap.clone();
        POOL.with(|x| keep(&mut x.borrow_mut(), p));
    }

    /// The body `feats` make, and the regen errors (`feature: code`), as `ck_recog::rebuild::rebuild(feats)`.
    pub fn rebuild(&mut self, feats: &[Json]) -> Result<(Option<Body>, Vec<String>), String> {
        self.run(feats, true)?;
        Ok((self.ex.brep.body.clone(), self.errors()))
    }

    /// The regen errors of the last run in full (`feature: description`).
    pub fn error_details(&self) -> Vec<String> {
        self.result.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect()
    }

    fn errors(&self) -> Vec<String> {
        self.result.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.code)).collect()
    }

    /// As [`crate::prefix::snapshots`]: a body snapshot after each step (`ranges[j]` = the step's features) and the
    /// regen errors per step.
    pub fn snapshots(&mut self, feats: &[Json], ranges: &[(usize, usize)]) -> Result<(Vec<Option<Body>>, Vec<Vec<String>>), String> {
        self.run(feats, false)?;
        let mut step_of = HashMap::new();
        for (j, &(a, b)) in ranges.iter().enumerate() {
            for i in a..b.min(feats.len()) {
                if let Some(id) = feats[i].get_str("id") {
                    step_of.insert(id.to_string(), j);
                }
            }
        }
        let mut snaps: Vec<Option<Body>> = vec![None; ranges.len()];
        let mut ran = vec![false; ranges.len()];
        // (the last feature of a step to run wins)
        for f in feats {
            if let (Some(id), Some(&j)) = (f.get_str("id"), f.get_str("id").and_then(|i| step_of.get(i))) {
                if let Some(b) = self.ex.after.get(id) {
                    snaps[j] = b.clone();
                    ran[j] = true;
                }
            }
        }
        let mut errs = vec![vec![]; ranges.len()];
        for e in &self.result.errors {
            if let Some(&j) = step_of.get(&e.feature) {
                errs[j].push(format!("{}: {}", e.feature, e.error.code));
            }
        }
        for j in 0..ranges.len() {
            if !ran[j] && ranges[j].0 == ranges[j].1 && j > 0 {
                snaps[j] = snaps[j - 1].clone();
            }
        }
        Ok((snaps, errs))
    }
}

/// The executor state to carry on from after a rewind: the last checkpoint's.
fn snap_of(_brep: &Brep, cps: &Rc<RefCell<Vec<Cp>>>) -> Option<BrepSnap> {
    cps.borrow().last().and_then(|c| c.1.clone())
}
