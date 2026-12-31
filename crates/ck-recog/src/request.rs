//! The `recognize` request body: recognise, rebuild, verify.

use ck_json::{Json, Obj};
use ck_topo::body::Body;

/// A reading of the body, rebuilt and compared with it.
pub struct Found {
    pub rec: crate::Recognition,
    pub body: Option<Body>,
    pub verify: Option<crate::rebuild::Verify>,
    pub errors: Vec<String>,
}

impl Found {
    /// The rebuild is the body and every face is accounted for.
    pub fn exact(&self) -> bool {
        self.verify.as_ref().is_some_and(|v| v.exact) && self.rec.unexplained.is_empty() && self.errors.is_empty()
    }
}

/// What one trial (a rebuild and its comparison with the body) may cost: some booleans of two nearly equal bodies run for
/// minutes, and the opening of a file waits for this. A clock limit where the host has a clock, and a count of work done
/// that is the same on every machine.
const TRIAL_MS: f64 = 10_000.0;
/// The same for the difference between a base shape and the body: where it can be read it takes a second or two.
const BASE_MS: f64 = 3_500.0;
const TRIAL_WORK: u64 = 40_000_000;
/// No new trial is started after this long.
const SEARCH_MS: f64 = 15_000.0;

pub struct Limits {
    _clock: ck_core::budget::RegenScope,
    _work: ck_core::budget::WorkScope,
}

fn limits(ms: f64) -> Limits {
    Limits { _clock: ck_core::budget::RegenScope::start(Some(ms), 0.0), _work: ck_core::budget::WorkScope::start(TRIAL_WORK) }
}

/// How a rebuild is compared with the body.
pub type Compare<'c> = &'c dyn Fn(&Body, &Body) -> crate::rebuild::Verify;

/// Rebuild a reading and compare it with the body.
fn check(body: &Body, rec: crate::Recognition, compare: Compare) -> Found {
    let mut f = Found { rec, body: None, verify: None, errors: vec![] };
    if f.rec.features.is_empty() {
        return f;
    }
    let _l = limits(TRIAL_MS);
    match crate::rebuild::rebuild(&f.rec.features) {
        Ok((b, errs)) => {
            f.errors = errs;
            f.verify = b.as_ref().map(|nb| crate::rebuild::verify_bodies(body, nb, compare));
            f.body = b;
        }
        Err(e) => f.errors.push(e),
    }
    if ck_core::budget::ran_out() {
        f.errors.push("the rebuild or its comparison took too long".into());
        f.verify = None;
    }
    f
}

/// The most faces a body is read for side pockets and bosses at: each try builds a base shape and compares it.
const SIDES: usize = 250;

/// The candidates in preference order: the first exact one, else the one nearest the body.
pub fn search(body: &Body) -> Found {
    search_with(body, &crate::rebuild::verify)
}

/// [`search`], the rebuilds compared by `compare`.
pub fn search_with(body: &Body, compare: Compare) -> Found {
    let m = crate::model::Model::analytic(body);
    let t0 = ck_core::budget::mark();
    // (the readings by layers first: they group what belongs together; then the older ones, wall by wall and turned; a
    // base shape with side pockets last)
    let (layers, mut why) = if body.num_lumps() > 1 {
        match crate::layers::of_bodies(body, compare) {
            Ok(r) => (vec![r], vec![]),
            Err(e) => (vec![], vec![e]),
        }
    } else {
        crate::layers::candidates(&m)
    };
    let mut best: Option<(f64, Found)> = None;
    let mut exact = |rec: crate::Recognition| {
        if best.is_some() && ck_core::budget::since(t0) > SEARCH_MS {
            return false;
        }
        let f = check(body, rec, compare);
        let score = f.verify.as_ref().map_or(f64::INFINITY, |v| v.rel + f.rec.unexplained.len() as f64 * 1e-9);
        let done = f.exact();
        if done || best.as_ref().is_none_or(|b| score < b.0) {
            best = Some((score, f));
        }
        done
    };
    let done = layers.into_iter().take(3).any(&mut exact) || crate::candidates(body).into_iter().take(4).any(&mut exact);
    if !done && body.num_lumps() == 1 && m.faces.len() <= SIDES {
        why.extend(crate::layers::sides(&m, &|| limits(BASE_MS), &mut exact));
    }
    let mut f = best.unwrap().1;
    if !f.exact() && !why.is_empty() {
        let note = f.rec.note.take().map_or(String::new(), |n| n + "; ");
        f.rec.note = Some(format!("{note}no layers ({})", why.join("; ")));
    }
    f
}

/// `msg`: `{tag, opts?: {apply?}, apply?}`. Returns the reply `result` and, for `apply`, the rebuilt body.
pub fn run(body: &Body, msg: &Json) -> (Json, Option<Body>) {
    run_with(body, msg, &crate::rebuild::verify)
}

/// [`run`], the rebuilds compared by `compare`.
pub fn run_with(body: &Body, msg: &Json, compare: Compare) -> (Json, Option<Body>) {
    let apply = msg.get_bool("apply") == Some(true) || msg.get("opts").is_some_and(|o| o.get_bool("apply") == Some(true));
    let Found { rec, body: rebuilt, verify, errors } = search_with(body, compare);
    let errors: Vec<Json> = errors.into_iter().map(Json::Str).collect();
    let report = crate::report(body, &rec);
    let verify = verify.map_or(Json::Null, |v| v.json());
    let mut unexplained_area = 0.0;
    if let Some(arr) = report.get_arr("unexplained") {
        unexplained_area = arr.iter().filter_map(|u| u.get_f64("area")).sum();
    }
    let total = ck_topo::mass::mass_props(body).area.max(1e-12);
    let out = Obj::new()
        .put("features", Json::Arr(rec.features.clone()))
        .put("report", report)
        .put("verify", verify)
        .put("errors", Json::Arr(errors))
        .put("unexplainedArea", unexplained_area)
        .put("unexplainedAreaFraction", unexplained_area / total)
        .put("blends", crate::blends::json(body))
        .put("applied", apply && rebuilt.is_some())
        .build();
    (out, if apply { rebuilt } else { None })
}
