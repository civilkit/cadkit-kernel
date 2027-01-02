//! Blends refused while a history is read, for the length of one reading (`session::pooled`).
//!
//! A history is read several times over (`session.rs`), and the reads that part before a blend can meet again in the
//! body it runs on: a chamfer listed by other edges of the same chain leaves the very same solid. A fillet the kernel
//! refuses on that solid is refused again, after the same search; on a gear's few hundred edges that is a minute each time.
//! The refusal is kept with everything the blend was asked with, and given again only when all of it is equal.
//!
//! The same body can carry other names: a side face is named for the entity of the sketch it was swept from, and one read
//! has the file's own sketch where another has one drawn from the faces. A blend finds its edges by the names it lists,
//! and those must be the same faces; which entity made any other side face does not enter into it.

use ck_json::Json;
use ck_model::features::{central_validate, Brep};
use ck_model::regen::{FeatureError, RegenState};
use ck_model::Feature;
use ck_topo::body::{Body, Role};
use std::cell::{Cell, RefCell};
use std::collections::HashSet;
use std::hash::{Hash, Hasher};

/// What a blend's result depends on: itself, the body, the run of fillets before it, and which features stand around it
/// (a run of fillets is built again at its last one). The parts read here have no variables.
#[derive(PartialEq)]
pub struct Asked {
    feature: Json,
    around: Vec<(String, String)>,
    body: Shape,
    run: Option<Run>,
}

/// A body: its geometry, and its face names (see [`names`]).
#[derive(PartialEq)]
struct Shape {
    key: central_validate::Key,
    names: u64,
}

/// A run of fillets (`fillet_union::Chain`) by its base body and what each of them rounds there.
#[derive(PartialEq)]
struct Run {
    base: Shape,
    members: Vec<(String, u32, Vec<[f64; 4]>)>,
    unbuilt: bool,
    out: [usize; 7],
    ended: bool,
}

/// A hash of the face names of `b`, with the sketch entity of a side face only where `listed` has the face (`None`: of all).
fn names(b: &Body, listed: Option<&HashSet<&str>>) -> u64 {
    let mut h = std::collections::hash_map::DefaultHasher::new();
    for g in b.face_ids() {
        let n = &b.face(g).name;
        g.idx().hash(&mut h);
        match &n.role {
            Role::Side(_) if listed.is_some_and(|l| !l.contains(n.id().as_str())) => (&n.feature, n.region, &n.suffix).hash(&mut h),
            _ => n.hash(&mut h),
        }
    }
    h.finish()
}

/// Every string in `j`.
fn strings<'a>(j: &'a Json, out: &mut HashSet<&'a str>) {
    match j {
        Json::Str(s) => {
            out.insert(s);
        }
        Json::Arr(v) => v.iter().for_each(|x| strings(x, out)),
        Json::Obj(kv) => kv.iter().for_each(|(_, x)| strings(x, out)),
        _ => {}
    }
}

/// What a refused blend must have left alone for its refusal to be given again without running it.
#[derive(PartialEq)]
struct Left {
    tools: usize,
    warnings: usize,
    judged: Option<central_validate::Verdict>,
    owed: Option<central_validate::Key>,
}

thread_local! {
    static KEPT: RefCell<Vec<(Asked, FeatureError)>> = const { RefCell::new(Vec::new()) };
    static GIVEN: Cell<usize> = const { Cell::new(0) };
}

/// The work (`ck_core::budget::work`) one blend may do while a history is read. Of some 600 steps that build in the files this
/// was measured on the largest, 216 rounds of a gear, did 1.9 million; refusals went on to 17 million, a minute each, and
/// were most of the reading. A blend cut short is refused, and its step kept as the file's own solid.
pub const BLEND_WORK: u64 = 4_000_000;

thread_local! {
    static WORK: Cell<u64> = const { Cell::new(BLEND_WORK) };
}

/// Set the work one blend may do on this thread (returns the previous setting; for the tests).
pub fn set_blend_work(units: u64) -> u64 {
    WORK.with(|w| w.replace(units))
}

/// How many refusals were given again on this thread (for the tests).
pub fn given() -> usize {
    GIVEN.with(Cell::get)
}

/// The end of a reading: nothing is kept for the next file.
pub fn clear() {
    let _ = KEPT.try_with(|k| k.borrow_mut().clear());
}

fn asked(br: &Brep, s: &RegenState, f: &Feature) -> Option<Asked> {
    if !matches!(f.type_name.as_str(), "fillet" | "chamfer") || !br.surfs.is_empty() || !br.asm.components.is_empty() {
        return None;
    }
    let b = br.body.as_ref()?;
    // (a face it lists that the body has not is looked for by other means, on all the names)
    let mut picked = HashSet::new();
    for e in f.raw.get("edges").and_then(Json::as_arr).unwrap_or_default() {
        e.get("faces").into_iter().for_each(|x| strings(x, &mut picked));
    }
    let have: HashSet<String> = b.face_ids().map(|g| b.face_id_str(g)).collect();
    let found = !picked.is_empty() && picked.iter().all(|p| have.contains(*p));
    let mut listed = HashSet::new();
    strings(&f.raw, &mut listed);
    let shape = |b: &Body| Some(Shape { key: central_validate::key(b)?, names: names(b, found.then_some(&listed)) });
    let run = match br.fillet_chain.as_deref() {
        Some(c) => Some(Run {
            base: shape(&c.base)?,
            members: c.members.iter().map(|m| (m.id.clone(), m.group, m.picks.iter().map(|((_, _, p), r)| [p.x, p.y, p.z, *r]).collect())).collect(),
            unbuilt: c.unbuilt,
            out: c.out,
            ended: c.ended,
        }),
        None => None,
    };
    Some(Asked { feature: f.raw.clone(), around: s.part.features.iter().map(|x| (x.id.clone(), x.type_name.clone())).collect(), body: shape(b)?, run })
}

/// Run `f` on `br`, or give the refusal it met before when it is the same blend on the same body.
pub fn exec(br: &mut Brep, s: &mut RegenState, f: &Feature, run: impl FnOnce(&mut Brep, &mut RegenState, &Feature) -> Result<(), FeatureError>) -> Result<(), FeatureError> {
    // (the limit ends with the run: the refusal it gives is the same each time, and is kept as any other)
    let run = |br: &mut Brep, s: &mut RegenState, f: &Feature| {
        if !matches!(f.type_name.as_str(), "fillet" | "chamfer") {
            return run(br, s, f);
        }
        let (input, warnings) = (br.save(None), s.result.warnings.len());
        let _work = ck_core::budget::WorkScope::start(WORK.with(Cell::get));
        let r = run(br, s, f);
        // (whatever it came to: a run of fillets built again as one and cut short here hands back the fillets built one by one,
        // as where the corner does not build, and a check cut short finds a fault in a good round)
        ck_core::budget::expired();
        if ck_core::budget::work_ran_out() {
            br.load(&input);
            s.result.warnings.truncate(warnings);
            return Err(FeatureError::new("blendFailed").with("detail", Json::Str("the blend did not finish within its work limit".into())));
        }
        r
    };
    let Some(q) = asked(br, s, f) else { return run(br, s, f) };
    if let Some(e) = KEPT.with(|k| k.borrow().iter().find(|x| x.0 == q).map(|x| x.1.clone())) {
        GIVEN.with(|n| n.set(n.get() + 1));
        return Err(e);
    }
    let left = |br: &Brep, s: &RegenState| Left { tools: br.tools.len(), warnings: s.result.warnings.len(), judged: br.validated, owed: br.owed };
    let before = left(br, s);
    let r = run(br, s, f);
    if let Err(e) = &r {
        // (not one cut short by a limit on the time of the reading: with more of it it may build)
        if !ck_core::budget::ran_out() && left(br, s) == before && asked(br, s, f).is_some_and(|a| a == q) {
            KEPT.with(|k| k.borrow_mut().push((q, e.clone())));
        }
    }
    r
}
