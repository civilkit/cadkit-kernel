//! Steps kept as the file's own solids.
//!
//! The reading from the file's states (`staged.rs`) stops at the first feature it cannot read back, and everything after it
//! is lost to the tree although the file still holds the solid after that feature. Here the reading goes on: the feature
//! becomes an `importBody` with `state` and `base` (`ck_model::features::import_state`), the file's solid after it put on
//! the one before it, and the next feature is read on that solid like any other. Neighbouring features that cannot be read
//! make one such step.
//!
//! Such a step hides whatever is wrong with the body under it, so that body has to be one of the file's solids
//! ([`stands`]): where the file cannot show it is, the features since the last body it did show are kept with the step.
//!
//! Tried last, for a part whose history does not come out whole in any other way, and taken only when no fewer of its
//! features come out editable than without it.

use crate::oracle::{self, StateBody};
use crate::{session::Session, staged, Outcome, Status, Tagged};
use ck_json::{Json, Obj};
use ck_model::features::import_body::sort_sldprt_named;
use ck_model::features::{extrude::Combine, import_state, Brep};
use ck_model::regen::FeatureError;
use ck_model::Feature;
use ck_ops::boolean::classify::{point_in_face, Where};
use ck_recog::emit::{n, Tree};
use ck_recog::model::Model;
use ck_topo::body::{Body, FaceId};
use std::cell::{Cell, RefCell};
use std::collections::{HashMap, HashSet};
use std::rc::Rc;

type Key = (i64, i64);

/// How `staged::read` treats the steps it cannot read.
#[derive(Clone, Copy, Default)]
pub(crate) struct Keep {
    /// They are kept (else the reading ends at the first of them).
    pub on: bool,
    /// So is a step that gives the file's solid only within the file's fit of its free-form faces.
    pub exact: bool,
    /// The steps the other readings give: a reading that is not ahead of them by [`GAIN_MS`] is given up.
    pub beat: usize,
}

/// The reading is given up (`SW_STAGED_DEBUG` says why).
pub(crate) fn give_up<T>(why: &str) -> Option<T> {
    if std::env::var("SW_STAGED_DEBUG").is_ok() {
        eprintln!("STAGED given up: {why}");
    }
    None
}

/// The steps of a reading that have features of their own.
pub(crate) fn made(steps: &[crate::Step]) -> usize {
    steps.iter().filter(|s| s.status == Status::Rebuilt).count()
}

/// The time the reading may take in all, and one step of it (ms): the steps left are kept as one.
pub(crate) const TIME_MS: f64 = 20_000.0;
pub(crate) const STEP_MS: f64 = 6_000.0;
/// The time the comparison of the whole with the file's solid may take (ms).
pub(crate) const CHECK_MS: f64 = 15_000.0;
/// The time after which it must have read at least two steps more than the other readings (ms).
pub(crate) const GAIN_MS: f64 = 8_000.0;

thread_local! {
    static ON: Cell<bool> = const { Cell::new(true) };
    /// The states put in place so far, by the number of changes back, their faces named for a feature `F1`; `None`: not solid.
    static SOLIDS: RefCell<HashMap<usize, Option<Rc<Body>>>> = RefCell::default();
}

/// Switch the reading on or off (returns the previous setting).
pub fn enable(on: bool) -> bool {
    ON.with(|x| x.replace(on))
}

/// The file's solid `back` changes before its final one as the document's `importBody` gives it, or `None` when it is not
/// one of whole solids.
fn solid(body: &Body, back: usize) -> Option<Rc<Body>> {
    if let Some(b) = SOLIDS.with(|x| x.borrow().get(&back).cloned()) {
        return b;
    }
    let b = oracle::state(body, back).filter(|s| s.faults == 0 && s.faces > 0).and_then(|s| {
        let r = sort_sldprt_named(s.body.clone(), &s.parts, &[], "F1", Some("F1"));
        (r.surfaces.is_empty() && r.solid.num_faces() == s.faces).then(|| Rc::new(r.solid))
    });
    SOLIDS.with(|x| x.borrow_mut().insert(back, b.clone()));
    b
}

/// Run a kept step in the reader's own regeneration (the file's data is not in its document yet).
pub(crate) fn exec(br: &mut Brep, f: &Feature, back: usize) -> Result<(), FeatureError> {
    let get = |back: usize| -> Result<Body, FeatureError> {
        let b = SOLIDS.with(|x| x.borrow().get(&back).cloned()).flatten().ok_or_else(|| FeatureError::new("importBodyInvalid"))?;
        let mut b = (*b).clone();
        for x in b.faces.iter_mut() {
            x.name.feature = f.id.clone();
        }
        Ok(b)
    };
    let after = get(back)?;
    match f.raw.get("basis") {
        // (the reader's own document has no edit in it to follow: a body that is not the one the step was read on is a fault)
        Some(_) => import_state::step(br, f, &after, || Err(import_state::no_base())).map(|_| ()),
        None => {
            br.body = None;
            br.surfs.clear();
            br.combine(&after, Combine::Separate, false)
        }
    }
}

/// A SolidWorks step a kept step stands for: id, name, kind.
pub(crate) type Of = (i64, String, String);

/// The last kept step, while no feature follows it: a further one joins it.
pub(crate) struct Last {
    at: usize,
    pub id: String,
    base: Option<usize>,
    cur: Option<Body>,
    of: Vec<Of>,
    why: String,
}

/// Whether `b` is the file's solid `sb` as far as volume, centre of mass and area tell (a small hole can be lost in the
/// volume of a large part, and a round with other corners leaves it as it was: both show in the area).
pub(crate) fn same_solid(b: &Body, sb: &StateBody) -> bool {
    let tol = match oracle::mass_match(b, sb) {
        oracle::MassMatch::Exact => 1e-6,
        oracle::MassMatch::Close => 1e-5,
        oracle::MassMatch::Differs => return false,
    };
    let (p, q) = (ck_topo::mass::mass_props(b).area, ck_topo::mass::mass_props(&sb.body).area);
    (p - q).abs() <= tol * q.abs()
}

/// Whether the features `feats` make the file's solid `sb` ([`same_solid`]).
pub(crate) fn stands(sess: &mut Session, feats: &[Json], sb: &StateBody) -> bool {
    sb.faults == 0 && sb.sound() && sess.rebuild(feats).is_ok_and(|(b, e)| e.is_empty() && b.is_some_and(|b| same_solid(&b, sb)))
}

/// Put the file's solid `back` changes before its final one after the features of `tree` as one step for `of`. Returns the
/// name of every face of that solid (by the file's ids), or `None` when the state is not solid or the features do not build.
#[allow(clippy::too_many_arguments)]
pub(crate) fn push(body: &Body, sb: &StateBody, back: usize, base: Option<usize>, tree: &mut Tree, sess: &mut Session, named: &HashMap<Key, String>, last: &mut Option<Last>, of: Vec<Of>, why: &str) -> Option<Vec<(Key, String)>> {
    solid(body, back)?;
    let mut l = match last.take() {
        Some(mut l) if l.at + 1 == tree.feats.len() => {
            tree.feats.pop();
            l.of.extend(of);
            l
        }
        _ => {
            let cur = if tree.feats.is_empty() { None } else { Some(sess.rebuild(&tree.feats).ok().and_then(|(b, e)| b.filter(|_| e.is_empty()))?) };
            Last { at: tree.feats.len(), id: tree.ids.next(), base, cur, of, why: why.to_string() }
        }
    };
    l.base = l.base.filter(|&m| m > back && l.cur.is_some() && solid(body, m).is_some());
    let id = l.id.as_str();
    let (first, more) = (&l.of[0], l.of.len() - 1);
    let one = |s: &Of| Obj::new().put("id", s.0 as f64).put("name", s.1.as_str()).put("kind", s.2.as_str()).build();
    let name = if more == 0 { format!("{} (kept as imported)", first.1) } else { format!("{} and {more} more (kept as imported)", first.1) };
    let mut o = Obj::new().put("type", "importBody").put("id", id).put("name", name.as_str()).put("format", "sldprt").put("blob", "").put("state", back as f64);
    // the faces that were there before keep the names they have (each once: of a face the step cut in two, the
    // piece that lies where the document has the face)
    let mut names: Vec<(Key, String)> = vec![];
    let mut kv: Vec<(String, Json)> = vec![];
    let old = l.cur.as_ref();
    let mut free: HashSet<String> = old.map(|b| b.face_ids().map(|g| b.face_id_str(g)).collect()).unwrap_or_default();
    let (mn, mo) = (Model::new(&sb.body), old.map(Model::new));
    // (the name read for a face can be that of the whole face where the document has it in pieces: then the piece it lies on)
    let on = |g: FaceId, free: &HashSet<String>| -> Option<String> {
        let (b, mo) = (old?, mo.as_ref()?);
        let pts = crate::face_points(&mn, g);
        let hits = |h: FaceId| pts.iter().filter(|&&q| point_in_face(b, h, q, 1e-6) != Where::Out).count();
        let near = mo.faces.iter().filter(|&&h| crate::fastverify::same_surface(mn.kind(g), mo.kind(h), 1e-6)).map(|&h| (hits(h), b.face_id_str(h)));
        near.filter(|(k, n)| *k > 0 && free.contains(n)).max_by_key(|x| x.0).map(|x| x.1)
    };
    let mut claims: HashMap<&str, usize> = HashMap::new();
    for n in sb.keys.iter().flatten().filter_map(|k| named.get(k)) {
        *claims.entry(n.as_str()).or_default() += 1;
    }
    let mut open: Vec<(Key, FaceId, String)> = vec![];
    for (k, p) in sb.parts.iter().enumerate() {
        for (i, g) in p.faces.iter().enumerate() {
            let Some(key) = sb.keys.get(g.idx()).copied().flatten() else { continue };
            let place = format!("I{}F{}", k + 1, i + 1);
            match named.get(&key).filter(|n| claims.get(n.as_str()) == Some(&1) && free.remove(n.as_str())) {
                Some(n) => {
                    kv.push((place, Json::Str(n.clone())));
                    names.push((key, n.clone()));
                }
                None => open.push((key, *g, place)),
            }
        }
    }
    for (key, g, place) in open {
        names.push(match on(g, &free) {
            Some(n) => {
                free.remove(&n);
                kv.push((place, Json::Str(n.clone())));
                (key, n)
            }
            None => (key, format!("{id}.{place}")),
        });
    }
    // (with no solid of the file before it the step stands on this body alone: `basis` and no `base`)
    if let Some(m) = l.base {
        o = o.put("base", m as f64);
    }
    o = match &l.cur {
        Some(cur) => o.put("basis", Json::Arr(import_state::digest(cur).into_iter().map(n).collect())).put("names", Json::Obj(kv)),
        None => o.put("replace", true),
    };
    tree.push(o.put("from", one(first)).put("reason", l.why.as_str()).put("steps", Json::Arr(l.of.iter().map(one).collect())).build());
    *last = Some(l);
    Some(names)
}

/// Whether the file's solid changed between two of its states: other faces or edges. (Not the volume: its integral over
/// the free-form faces of a large part takes seconds.)
pub(crate) fn changed(a: &StateBody, b: &StateBody) -> bool {
    apart(&a.body, &b.body, import_state::digest).is_none_or(|d| d > 1e-7)
}

/// How far apart two solids are by their numbers `of`; `None` with another number of faces.
fn apart(a: &Body, b: &Body, of: fn(&Body) -> Vec<f64>) -> Option<f64> {
    (a.num_faces() == b.num_faces()).then(|| of(a).iter().zip(of(b)).map(|(x, y)| (x - y).abs()).fold(0.0, f64::max))
}

/// The very same solid: the same edges, all of them, and the same volume and area (those need no look when the history
/// `feats` ends by putting the file's final solid in place). Only says yes when sure; the full comparison runs booleans,
/// half a minute for a threaded insert.
pub(crate) fn identical(file: &Body, new: &Body, feats: &[Json]) -> Option<ck_recog::rebuild::Verify> {
    // (the edges only: a face between them may be the same shape on another kind of surface)
    apart(file, new, import_state::edge_digest).filter(|&d| d < 1e-6)?;
    let v = |a: f64, b: f64, rel: f64, area_rel: f64| ck_recog::rebuild::Verify { vol_orig: a, vol_new: b, sym_diff: None, rel, bbox_dev: 0.0, area_rel, exact: true, close: true };
    if feats.last().is_some_and(|f| f.get("reason").is_some() && f.get("state").and_then(|x| x.as_f64()) == Some(0.0)) {
        let volume = ck_topo::mass::body_volume(file);
        return Some(v(volume, volume, 0.0, 0.0));
    }
    let p = ck_topo::mass::mass_props(file);
    let q = ck_topo::mass::mass_props(new);
    let area_rel = (p.area - q.area).abs() / p.area.abs().max(1e-12);
    let rel = ((p.volume - q.volume).abs() / p.volume.abs().max(1e-12)).max(area_rel);
    (rel < 1e-7).then(|| v(p.volume, q.volume, rel, area_rel))
}

/// The faces of `sb` by the file's ids.
pub(crate) fn faces_by_key(sb: &StateBody) -> impl Iterator<Item = (Key, FaceId)> + '_ {
    sb.body.face_ids().filter_map(|g| Some((sb.keys.get(g.idx()).copied().flatten()?, g)))
}

/// At least as many steps read back as kept.
pub(crate) fn mostly_read(o: &Outcome) -> bool {
    made(&o.steps) >= o.steps.iter().filter(|s| s.status == Status::Kept).count()
}

/// Where the outcome `o` of the other readings is not the whole history: the reading that keeps what it cannot read as the
/// file's solids, when it gives the file's solid and no fewer of the features are editable in it. (With as many, the steps
/// after them still follow an edit, where the rest of the file as one body takes the place of whatever was edited.)
pub(crate) fn with_kept_steps(t: &Tagged, o: &Outcome) -> Option<Outcome> {
    if o.exact() || o.close() || !ON.with(|x| x.get()) || !crate::staged_on() {
        return None;
    }
    struct Clear;
    impl Drop for Clear {
        fn drop(&mut self) {
            SOLIDS.with(|x| x.borrow_mut().clear());
        }
    }
    let _clear = Clear;
    let beat = made(&o.steps[..o.prefix.min(o.steps.len())]);
    // (first with the steps that give the file's solid within its own fit of free-form faces taken as read; what they are
    // off by can keep the whole from matching, then without them)
    let whole = |k: &(Outcome, bool)| k.0.exact() || k.0.close();
    let read = |exact: bool| staged::read(t, Keep { on: true, exact, beat }).filter(whole);
    let (mut k, _) = read(false).or_else(|| read(true)).filter(|(k, _)| made(&k.steps) >= beat.max(1))?;
    let left: Vec<&str> = k.steps.iter().filter(|s| s.status == Status::Kept).map(|s| s.name.as_str()).collect();
    k.notes.push(format!("{} of {} steps could not be read back and are kept as the file's own solids: {}", left.len(), k.steps.len(), left.join(", ")));
    Some(k)
}
