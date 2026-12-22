//! The central result check: after a feature that changed the body, `ck_check` judges the result and the feature is
//! blamed for the faults it ADDED (against the count after the previous feature), so an imported body with known
//! defects, or a fault an earlier feature owns, is not reported again. `opts.validate` (`off` | `warn` | `error`,
//! default `warn`) decides what a new fault does; see `docs/kernel-interface.md`.
//!
//! Tier 1 (topology: open or non-manifold shells, open loops, inside-out solids) has its own larger limit,
//! [`TIER1_LIMIT_MS`]. Tier 2 (edge and vertex deviation, loop crossings) runs only on bodies under [`DEEP_FACES`]
//! faces, and stops at [`LIMIT_MS`] (host clock) so it can only degrade, never time a regen out. When even tier 1 could
//! not finish on the clock, the body is "not judged": no count is recorded (so the next feature is not blamed for it)
//! and one `resultUnchecked` warning says so.
//! A feature that succeeded only after a time limit of the regen had passed is not judged either (the checks would read a
//! cut-short volume as an inside-out solid), and its check is not owed; a blend is still judged. Every check, an owed one
//! included, runs on a clean budget of its own.
//!
//! A blend (`fillet`, `chamfer`) is held to more, in every mode but `off`: a tier-1 fault it added, or an edge it left
//! off its faces (a vertex off its edge) by more than the blend's weld accuracy (`ck_ops::blend::guard::WELD_OFF`),
//! refuses it (`blendResultInvalid` with the failing `check`, the body as it was before); it was reported as a success
//! with an invalid body. Smaller deviations keep the `resultSuspect` warning.

use super::Brep;
use crate::regen::{FeatureError, RegenError, RegenState, ValidateMode};
use ck_json::Json;
use ck_topo::body::Body;

/// Bodies with at least this many faces get tier 1 only.
pub const DEEP_FACES: usize = 300;
/// Wall-clock limit of one central check (ms).
pub const LIMIT_MS: f64 = 300.0;
/// Wall-clock limit of the tier-1 checks alone (ms); past it the result is reported as not judged.
pub const TIER1_LIMIT_MS: f64 = 1500.0;
/// The checks whose count is the tier-1 verdict.
const TIER1_STAGES: [&str; 3] = ["shell", "loops", "solids"];

/// Names of the tier-1 checks that did not run, or stopped early, under `ctl`.
fn tier1_unfinished(ctl: &ck_check::Ctl) -> Vec<&'static str> {
    let mut v: Vec<&'static str> = ctl.not_run().into_iter().chain(ctl.partial()).filter(|n| TIER1_STAGES.contains(n)).collect();
    v.dedup();
    v
}

/// Cheap identity of a body: counts of its arenas and a sum over the vertex coordinates (used by the editing session; the
/// check itself keys its verdicts by the stronger [`Key`]).
pub type Fingerprint = (usize, usize, usize, u64);

pub fn fingerprint(b: &Body) -> Fingerprint {
    let mut h = 0u64;
    for v in &b.vertices {
        h = h.wrapping_add(v.p.x.to_bits()).wrapping_add(v.p.y.to_bits().rotate_left(21)).wrapping_add(v.p.z.to_bits().rotate_left(42));
    }
    (b.vertices.len(), b.edges.len(), b.faces.len(), h)
}

/// Identity of a body for the check: its arena lengths and [`digest`] (topology, flags, tolerances and geometry of every
/// entity). Two bodies with the same key are, short of a 64-bit hash collision, the same body for every check.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Key {
    pub lens: [usize; 7],
    pub digest: u64,
}

/// Judged result of the body after a feature.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Verdict {
    /// The body judged.
    pub key: Key,
    /// Tier-1 count.
    pub n1: usize,
    /// Tier-2 count (`None`: tier 2 not run).
    pub n2: Option<usize>,
    /// Every lump was measured from its own faces alone (`ck_check::validate_tier_local`): the findings are a sum over
    /// parts of the body that share no entity. `false`: some lump was measured about the whole body's bounding-box centre.
    pub local: bool,
}

/// A fillet or chamfer: held to a valid result (see the module notes).
fn is_blend(f: &crate::Feature) -> bool {
    matches!(f.type_name.as_str(), "fillet" | "chamfer")
}

/// What a feature left behind before the check: whether there was a body and its key, and (error mode) the body and tool
/// count to go back to. `skip`: the result is not judged ([`Brep::only_deciding_checks`]).
pub struct Before {
    had_body: bool,
    key: Option<Key>,
    keep: Option<(Option<Body>, usize)>,
    skip: bool,
}

/// The whole-body check as the central check runs it: tiers 1 and 2 under [`LIMIT_MS`] below [`DEEP_FACES`] faces (tier 1
/// alone under [`TIER1_LIMIT_MS`] above), and tier 1 alone again under its own limit when the deeper pass used up its short
/// limit first. `Ok((issues, local, deep))`, `deep`: tier 2 ran to the end; `Err`: the tier-1 checks that did not finish.
fn whole_check(b: &Body) -> Result<(Vec<ck_check::Issue>, bool, bool), Vec<&'static str>> {
    let deep = b.num_faces() < DEEP_FACES;
    let mut ctl = ck_check::Ctl::new(Some(if deep { LIMIT_MS } else { TIER1_LIMIT_MS }));
    let (mut issues, mut local) = ck_check::validate_tier_local(b, super::TOL, deep, &ctl);
    let mut deep = deep && !ctl.exceeded();
    if !tier1_unfinished(&ctl).is_empty() {
        // the deeper pass used up its short limit before tier 1 was done: run tier 1 alone under its own limit
        ctl = ck_check::Ctl::new(Some(TIER1_LIMIT_MS));
        (issues, local) = ck_check::validate_tier_local(b, super::TOL, false, &ctl);
        deep = false;
    }
    let unfinished = tier1_unfinished(&ctl);
    if !unfinished.is_empty() {
        return Err(unfinished);
    }
    Ok((issues, local, deep))
}

/// Work limit ([`ck_check::Ctl::work_limited`], loop polls) of the check of a failed part's reached body
/// ([`partial_part_fault`]): far above what a part of a few thousand faces needs.
pub const PARTIAL_CHECK_WORK: u64 = 200_000;

/// Why the body an inserted part reached before its build failed may not be placed (see `Brep::exec_insert`), as `(the
/// reason in plain words, the developer detail)`; `None`: it may be placed. It is placed only when every check of the
/// central check, tier 2 included whatever the body's size, ran to the end and found nothing. The check runs under a work
/// limit ([`PARTIAL_CHECK_WORK`]), never the clock, so the same document gives the same answer on every machine; a check
/// cut short by that limit refuses. This is stricter than the check of a part that builds (which keeps a faulty result with
/// a warning, and runs tier 2 only below [`DEEP_FACES`] faces and within [`LIMIT_MS`]). What it guarantees is what the
/// checks look for (shell and loop topology, edges and vertices on their curves and faces within the model tolerance,
/// loop crossings, closed lumps of positive volume), not that the body is what the part was meant to be.
pub(super) fn partial_part_fault(part: &Body) -> Option<(&'static str, String)> {
    if part.num_faces() == 0 {
        return Some(("what it builds is not a valid solid", "it has no faces".into()));
    }
    // the solid checks measure volumes, which a regen time limit would cut short: none applies while it runs
    let _clean = clean_budget();
    let ctl = ck_check::Ctl::work_limited(PARTIAL_CHECK_WORK);
    let (issues, _) = ck_check::validate_tier_local(part, super::TOL, true, &ctl);
    if ctl.exceeded() || !ctl.not_run().is_empty() || !ctl.partial().is_empty() {
        let missed: Vec<&str> = ctl.not_run().into_iter().chain(ctl.partial()).collect();
        return Some(("what it builds is too big to check", format!("the checks {} did not finish within their work limit ({} faces)", missed.join(", "), part.num_faces())));
    }
    issues.first().map(|i| ("what it builds is not a valid solid", format!("{}: {}", i.code.to_lowercase(), i.detail)))
}

/// Has a time limit of the regen (the feature's or the document's) passed? Reads the clock (without counting work), so a
/// limit that passed with no poll since counts. Checks run on such a budget read cut-short volumes as 0.
fn limit_passed() -> bool {
    ck_core::budget::ran_out() || ck_core::budget::remaining_ms() == Some(0.0)
}

/// A clean budget for one check: no regen or feature limit while it lives (the check's own limits, [`LIMIT_MS`] and
/// [`TIER1_LIMIT_MS`], bound it); the limits and what had run out come back when it is dropped.
fn clean_budget() -> (ck_core::budget::Scope, ck_core::budget::Scope) {
    use ck_core::budget::{Scope, Which};
    (Scope::start(Which::Feature, None), Scope::start(Which::Regen, None))
}

/// The verdict the central check leaves for a body `b` (key `k`) it judges whole: `None` when tier 1 did not finish.
fn whole_verdict(b: &Body, k: Key) -> Option<Verdict> {
    let (issues, local, deep) = whole_check(b).ok()?;
    let n1 = issues.iter().filter(|i| ck_check::is_tier1(i.code)).count();
    Some(Verdict { key: k, n1, n2: deep.then_some(issues.len() - n1), local })
}

/// Under [`Brep::only_deciding_checks`] in warn mode: a result the check does not judge. In warn mode the check can change
/// the outcome of a blend only (`blendResultInvalid`: refused, its body put back); any other feature only gets a warning
/// and leaves a verdict, the baseline of the next feature. An appending feature (`insertPart`) is still judged so that its
/// shortcut ([`appended_verdict`]) sees the same previous verdict as when every result is judged.
fn skips_check(only_deciding: bool, mode: ValidateMode, f: &crate::Feature) -> bool {
    only_deciding && mode == ValidateMode::Warn && !is_blend(f) && !appends_only(f)
}

/// A feature whose result is the body before it with new lumps appended after all its entities, nothing else touched
/// (`Brep::append_body`). Its result can be judged by its appended part alone ([`appended_verdict`]).
fn appends_only(f: &crate::Feature) -> bool {
    f.type_name == "insertPart"
}

/// One entity's hash, mixed word by word.
struct Mix(u64);
impl Mix {
    fn new(arena: usize, index: usize) -> Mix {
        let mut m = Mix(0xcbf2_9ce4_8422_2325 ^ (arena as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15));
        m.w(index as u64);
        m
    }
    fn w(&mut self, x: u64) {
        self.0 = (self.0 ^ x).wrapping_mul(0x0000_0100_0000_01b3);
        self.0 ^= self.0 >> 29;
    }
    fn f(&mut self, x: f64) {
        self.w(x.to_bits());
    }
    fn words(&mut self, ws: &[u64]) {
        ws.iter().for_each(|&x| self.w(x));
    }
    /// Final avalanche, so the per-entity hashes add without structure.
    fn done(self) -> u64 {
        let mut h = self.0;
        h ^= h >> 33;
        h = h.wrapping_mul(0xff51_afd7_ed55_8ccd);
        h ^= h >> 33;
        h = h.wrapping_mul(0xc4ce_b9fe_1a85_ec53);
        h ^ (h >> 33)
    }
}

/// The words of a surface: exact for analytic ones (`Surface::push_key`), a checksum of every control point, knot and
/// weight for a B-spline net (no allocation and no shared cache).
fn surface_words(s: &ck_geom::surface::Surface, m: &mut Mix, buf: &mut Vec<u64>) {
    use ck_geom::surface::Surface;
    match s {
        Surface::BSpline(bs) => {
            m.words(&[18, bs.deg_u as u64, bs.deg_v as u64, bs.nu as u64, bs.nv as u64]);
            bs.knots_u.iter().chain(&bs.knots_v).for_each(|&k| m.f(k));
            for p in &bs.ctrl {
                m.f(p.x);
                m.f(p.y);
                m.f(p.z);
            }
            bs.weights.iter().flatten().for_each(|&x| m.f(x));
        }
        Surface::Offset { base, dist } => {
            m.w(20);
            surface_words(base, m, buf);
            m.f(*dist);
        }
        other => {
            buf.clear();
            other.push_key(buf);
            m.words(buf);
        }
    }
}

fn pcurve_words(c: &ck_geom::curve2::Curve2, m: &mut Mix) {
    use ck_geom::curve2::Curve2;
    match c {
        Curve2::Line { o, d } => [1.0, o.x, o.y, d.x, d.y].iter().for_each(|&x| m.f(x)),
        Curve2::Circle { c, x, r, ccw } => {
            [2.0, c.x, c.y, x.x, x.y, *r].iter().for_each(|&v| m.f(v));
            m.w(*ccw as u64);
        }
        Curve2::Ellipse { c, x, a, b, ccw } => {
            [3.0, c.x, c.y, x.x, x.y, *a, *b].iter().for_each(|&v| m.f(v));
            m.w(*ccw as u64);
        }
        Curve2::BSpline(bc) => {
            m.words(&[4, bc.degree as u64, bc.knots.len() as u64, bc.ctrl.len() as u64]);
            bc.knots.iter().for_each(|&k| m.f(k));
            bc.ctrl.iter().for_each(|p| {
                m.f(p.x);
                m.f(p.y)
            });
            bc.weights.iter().flatten().for_each(|&x| m.f(x));
        }
    }
}

/// Additive digest of the entities at arena positions `from[k]..to[k]`: the wrapping sum of one hash per entity over its
/// arena, position, alive flag, every id it refers to, vertex positions and tolerances, edge curves, ranges and
/// tolerances, coedge directions and pcurves, face surfaces and senses (not names: no check reads them but for its
/// text). Being a sum by absolute position, the digest of a body is the digest of its first entities plus that of the
/// rest. `None` when an entity in the range refers to one outside it.
fn digest_range(b: &Body, from: [usize; 7], to: [usize; 7], buf: &mut Vec<u64>) -> Option<u64> {
    let lens = b.lens();
    if (0..7).any(|k| from[k] > to[k] || to[k] > lens[k]) {
        return None;
    }
    let ok = |k: usize, x: u32| (x as usize) >= from[k] && (x as usize) < to[k];
    let mut sum = 0u64;
    for i in from[0]..to[0] {
        let v = &b.vertices[i];
        let mut m = Mix::new(0, i);
        [v.p.x, v.p.y, v.p.z, v.tol].iter().for_each(|&x| m.f(x));
        m.w(v.alive as u64);
        sum = sum.wrapping_add(m.done());
    }
    for i in from[1]..to[1] {
        let e = &b.edges[i];
        if !ok(0, e.v0.0) || !ok(0, e.v1.0) || !e.coedges.iter().all(|c| ok(2, c.0)) {
            return None;
        }
        let mut m = Mix::new(1, i);
        m.words(&[e.v0.0 as u64, e.v1.0 as u64, e.alive as u64, e.coedges.len() as u64]);
        e.coedges.iter().for_each(|c| m.w(c.0 as u64));
        [e.t0, e.t1, e.tol].iter().for_each(|&x| m.f(x));
        buf.clear();
        e.curve.push_key(buf);
        m.words(buf);
        sum = sum.wrapping_add(m.done());
    }
    for i in from[2]..to[2] {
        let c = &b.coedges[i];
        if !ok(1, c.edge.0) || !ok(3, c.lp.0) {
            return None;
        }
        let mut m = Mix::new(2, i);
        m.words(&[c.edge.0 as u64, c.lp.0 as u64, c.rev as u64, c.alive as u64, c.pcurve.is_some() as u64]);
        if let Some(pc) = &c.pcurve {
            pcurve_words(pc, &mut m);
        }
        sum = sum.wrapping_add(m.done());
    }
    for i in from[3]..to[3] {
        let l = &b.loops[i];
        if !ok(4, l.face.0) || !l.coedges.iter().all(|c| ok(2, c.0)) {
            return None;
        }
        let mut m = Mix::new(3, i);
        m.words(&[l.face.0 as u64, l.alive as u64, l.coedges.len() as u64]);
        l.coedges.iter().for_each(|c| m.w(c.0 as u64));
        sum = sum.wrapping_add(m.done());
    }
    for i in from[4]..to[4] {
        let f = &b.faces[i];
        if !ok(5, f.shell.0) || !f.loops.iter().all(|l| ok(3, l.0)) {
            return None;
        }
        let mut m = Mix::new(4, i);
        m.words(&[f.shell.0 as u64, f.alive as u64, f.sense as u64, f.loops.len() as u64]);
        f.loops.iter().for_each(|l| m.w(l.0 as u64));
        surface_words(&f.surface, &mut m, buf);
        sum = sum.wrapping_add(m.done());
    }
    for i in from[5]..to[5] {
        let s = &b.shells[i];
        if !ok(6, s.lump.0) || !s.faces.iter().all(|f| ok(4, f.0)) {
            return None;
        }
        let mut m = Mix::new(5, i);
        m.words(&[s.lump.0 as u64, s.alive as u64, s.faces.len() as u64]);
        s.faces.iter().for_each(|f| m.w(f.0 as u64));
        sum = sum.wrapping_add(m.done());
    }
    for i in from[6]..to[6] {
        let l = &b.lumps[i];
        if !l.shells.iter().all(|s| ok(5, s.0)) {
            return None;
        }
        let mut m = Mix::new(6, i);
        m.words(&[l.alive as u64, l.shells.len() as u64]);
        l.shells.iter().for_each(|s| m.w(s.0 as u64));
        sum = sum.wrapping_add(m.done());
    }
    Some(sum)
}

/// The [`Key`] of a body (`None` when it refers to an entity it does not have).
pub fn key(b: &Body) -> Option<Key> {
    digest_range(b, [0; 7], b.lens(), &mut vec![]).map(|digest| Key { lens: b.lens(), digest })
}

/// The result of an appending feature split at the arena lengths of the body before it: (the digest of the first
/// entities, of the appended ones), each closed in itself; `None` when either refers outside itself.
fn split_digest(b: &Body, n: [usize; 7]) -> Option<(u64, u64)> {
    let mut buf = vec![];
    Some((digest_range(b, [0; 7], n, &mut buf)?, digest_range(b, n, b.lens(), &mut buf)?))
}

/// The verdict of a result made by appending lumps to a judged body, from the appended part alone; `None` (judge the whole
/// body) whenever that cannot be shown to equal the whole-body check.
///
/// The findings of `ck_check::validate_tier_local` with `local` set are a sum over single entities or over groups joined
/// by shared topology: edges (face uses, orientation, deviation), shells (connectivity), edge-connected face components
/// (Euler), faces (loops, crossings), lumps (volume and outer shells from the per-face shares of their own components,
/// taken from the origin and memoised by the face's content, not its position in the arenas). `local` is false when a
/// lump was measured about the bounding-box centre of the whole body (its faces are not exactly its own components, or
/// a quick sum could not be trusted): such a verdict depends on every other face, so it is never carried. So when the
/// body is `P` followed by `A`, `P`'s entities refer only to `P`'s, `A`'s only to `A`'s, and both are judged local, the
/// findings of the whole body are those of `P` plus those of `A` checked on its own (only the entity numbers in their
/// text differ). This is used only when:
/// - the previous verdict is of exactly the body before the feature (same [`Key`]), was local and found no tier-1 fault
///   (no open, inside-out or malformed lump anywhere before);
/// - the first part of the result is that body unchanged: the same digest over the same lengths (refusing a reference
///   out of it), and the appended part is closed (refusing a reference out of it);
/// - the deep checks run on the part exactly when they would on the whole body, and the previous verdict has their count;
/// - the part's checks all finished on the clock, are local and found nothing: any fault in it (or a clock that ran out)
///   goes to the whole-body check, which then names the fault in the same words as without this shortcut.
/// The result is then the previous counts, unchanged. Two parts that overlap or touch in space share no entity, and the
/// local checks compare no geometry across entities that share none, so they are judged the same both ways.
fn appended_verdict(b: &Body, before: Option<Key>, split: Option<(u64, u64)>, prev: Option<Verdict>, key: Key, deep: bool) -> Option<Verdict> {
    let (k, (p, _)) = (before?, split?);
    let v = prev?;
    if v.key != k || p != k.digest || !v.local || v.n1 != 0 || (deep && v.n2.is_none()) {
        return None;
    }
    let part = b.tail(k.lens)?;
    if part.faces.is_empty() {
        return None;
    }
    let ctl = ck_check::Ctl::new(Some(if deep { LIMIT_MS } else { TIER1_LIMIT_MS }));
    let (issues, local) = ck_check::validate_tier_local(&part, super::TOL, deep, &ctl);
    if !local || ctl.exceeded() || !tier1_unfinished(&ctl).is_empty() {
        return None;
    }
    let t1 = issues.iter().filter(|i| ck_check::is_tier1(i.code)).count();
    if t1 > 0 || (deep && issues.len() > t1) {
        return None;
    }
    Some(Verdict { key, n1: 0, n2: if deep { v.n2 } else { None }, local: true })
}

impl Brep {
    /// Called before the feature runs.
    pub(super) fn central_before(&mut self, mode: ValidateMode, f: &crate::Feature) -> Before {
        if mode == ValidateMode::Off {
            return Before { had_body: false, key: None, keep: None, skip: false };
        }
        let k = self.body.as_ref().and_then(key);
        let skip = skips_check(self.only_deciding_checks, mode, f);
        if let (false, Some(owed), Some(b)) = (skip, self.owed, self.body.as_ref()) {
            // a skipped feature left this body: the verdict judging it would have left (the same whole-body check that
            // feature's check would have run) is this feature's baseline. A body changed since (by a feature that failed) is
            // not the one owed: the owed verdict would not be linked to it, which is the same as none, so it stays owed.
            // Settled on a clean budget (a limit passing while it runs cannot cut it short), never on one that has run out
            // (a regen limit that passed): then it is not judged, so it can be no baseline.
            if k == Some(owed) {
                self.validated = if limit_passed() {
                    None
                } else {
                    let _clean = clean_budget();
                    whole_verdict(b, owed)
                };
                self.owed = None;
            }
        }
        Before {
            had_body: self.body.is_some(),
            key: k,
            keep: (mode == ValidateMode::Error || is_blend(f)).then(|| (self.body.clone(), self.tools.len())),
            skip,
        }
    }

    /// Called after a feature that succeeded. Warn mode pushes a warning; error mode returns the refusal.
    pub(super) fn central_check(&mut self, state: &mut RegenState, f: &crate::Feature, before: Before) -> Result<(), FeatureError> {
        let mode = state.validate;
        if mode == ValidateMode::Off {
            return Ok(());
        }
        let Some(b) = self.body.as_ref() else { return Ok(()) };
        let prev = self.validated;
        // the result's key; for an appending feature in two halves (the body before, the appended part)
        let split = before.key.filter(|_| appends_only(f) && !self.whole_check_for_test).and_then(|k| split_digest(b, k.lens));
        let key = match split {
            Some((p, t)) => Some(Key { lens: b.lens(), digest: p.wrapping_add(t) }),
            None => key(b),
        };
        if before.key.is_some() && before.key == key {
            return Ok(()); // the feature left the body as it was
        }
        // A time limit of the regen (the feature's, the document's) that has passed by now cuts the checks short where they
        // poll it: a volume reads 0, so an exhausted budget would report a false `VOLUME_NONPOSITIVE` and give it as a verdict
        // (a false `resultInvalid`, a refusal in error mode, and a false baseline that lets a later inside-out blend through).
        // A feature that succeeded past its limit is therefore not judged, as when tier 1 runs out of its own time: no count
        // and nothing owed (the next feature is not blamed against it, a blend after it is judged against its input), and one
        // note; the same whether or not the result would have been skipped ([`Brep::only_deciding_checks`]). A blend is held
        // to a valid result, so it is still judged, on the clean budget below.
        if limit_passed() && !is_blend(f) {
            self.validated = None;
            self.owed = None;
            let e = FeatureError::new("resultUnchecked").with("detail", Json::Str("the feature ran past its time limit, so its result was not checked".into()));
            state.result.warnings.push(RegenError { feature: f.id.clone(), error: e });
            return Ok(());
        }
        if before.skip {
            // not judged: the verdict judging it would leave is owed (judged by the next feature that is judged, if it is still
            // this body); a body with no key would leave none
            self.validated = None;
            self.owed = key;
            return Ok(());
        }
        // every path below leaves its own verdict
        self.owed = None;
        let _clean = clean_budget();
        let deep = b.num_faces() < DEEP_FACES;
        if let Some(v) = key.and_then(|k| appended_verdict(b, before.key, split, prev, k, deep)) {
            // lumps appended to a judged, valid body, and the appended part is valid: the counts stand (no new fault)
            self.validated = Some(v);
            self.appended_checks += 1;
            return Ok(());
        }
        let (issues, local, deep) = match whole_check(b) {
            Ok(x) => x,
            Err(unfinished) => {
                // not judged: no count to blame the next feature with, and one note instead of a verdict
                self.validated = None;
                let e = FeatureError::new("resultUnchecked").with("detail", Json::Str(format!("the checks {} did not finish in time", unfinished.join(", "))));
                state.result.warnings.push(RegenError { feature: f.id.clone(), error: e });
                return Ok(());
            }
        };
        let (t1, t2): (Vec<_>, Vec<_>) = issues.iter().partition(|i| ck_check::is_tier1(i.code));
        // a body that refers to an entity it does not have has no key: its verdict is not kept for the next feature
        let verdict = key.map(|key| Verdict { key, n1: t1.len(), n2: deep.then_some(t2.len()), local });
        // the baseline: what the body had before this feature (none: no body before, so nothing to blame on an earlier owner)
        let linked = prev.filter(|v| before.key == Some(v.key));
        let base: Option<(usize, Option<usize>)> = match (before.had_body, linked) {
            (false, _) => Some((0, Some(0))),
            (true, Some(v)) => Some((v.n1, v.n2)),
            // a blend's input not judged before: judged now (its body is kept), so the blend is still held to its own faults
            (true, None) if is_blend(f) => before.keep.as_ref().and_then(|(b, _)| b.as_ref()).and_then(|b0| {
                let c = ck_check::Ctl::new(Some(if deep { LIMIT_MS } else { TIER1_LIMIT_MS }));
                let is = ck_check::validate_tier(b0, super::TOL, deep, &c);
                (tier1_unfinished(&c).is_empty() && !c.exceeded()).then(|| {
                    let n1 = is.iter().filter(|i| ck_check::is_tier1(i.code)).count();
                    (n1, deep.then_some(is.len() - n1))
                })
            }),
            _ => None, // not judged before (resume, or the check was off): record only
        };
        self.validated = verdict;
        // the verdict of the body before, for a feature refused (its body goes back)
        let restored = |n1: usize, n2: Option<usize>| linked.or_else(|| before.key.map(|key| Verdict { key, n1, n2, local: false }));
        let Some((b1, b2)) = base else { return Ok(()) };
        if is_blend(f) {
            let new1 = t1.len().saturating_sub(b1);
            let new2 = match (deep, b2) {
                (true, Some(b2)) => t2.len().saturating_sub(b2),
                _ => 0,
            };
            // tier 1 always; tier 2 only past the blend's weld accuracy (`ck_ops::blend::guard::WELD_OFF`), so a round built
            // to its fit tolerance keeps the `resultSuspect` warning below
            let far = if new1 == 0 && new2 > 0 {
                let after = ck_ops::blend::guard::far_off(b, super::TOL);
                let before_n = before.keep.as_ref().and_then(|(x, _)| x.as_ref()).map_or(0, |x| ck_ops::blend::guard::far_off(x, super::TOL).0);
                (after.0 > before_n).then(|| (after.0 - before_n, after.1))
            } else {
                None
            };
            if new1 > 0 || far.is_some() {
                let (check, entity, detail, count) = match far {
                    Some((n, Some((e, dev)))) => (
                        "EDGE_OFF_SURFACE".to_string(),
                        b.edge_faces(e).first().map(|&x| b.face_id_str(x)).unwrap_or_default(),
                        format!("edge_off_surface: the edge between {} lies {dev:.2e} mm off its faces", b.edge_faces(e).iter().map(|&x| b.face_id_str(x)).collect::<Vec<_>>().join(" and ")),
                        n,
                    ),
                    _ => (t1[0].code.to_string(), t1[0].entity.clone(), format!("{}: {}", t1[0].code.to_lowercase(), t1[0].detail), new1),
                };
                if let Some((body, tools)) = before.keep {
                    self.body = body;
                    self.tools.truncate(tools);
                }
                self.validated = restored(b1, b2);
                state.result.warnings.retain(|w| w.feature != f.id);
                return Err(FeatureError::new("blendResultInvalid")
                    .with("detail", Json::Str(format!("the blend was built but its result is not a valid solid ({detail}); the result was not used")))
                    .with("check", Json::Str(check))
                    .with("entity", Json::Str(entity))
                    .with("count", Json::Num(count as f64))
                    .with("hint", Json::Str("try a smaller size, round fewer edges at a time, or round before the feature that made these faces".into())));
            }
        }
        // a feature that judges itself already said so
        if state.result.warnings.iter().any(|w| w.feature == f.id && w.error.code.ends_with("ResultInvalid")) {
            return Ok(());
        }
        let new1 = t1.len().saturating_sub(b1);
        let new2 = match (deep, b2) {
            (true, Some(b2)) => t2.len().saturating_sub(b2),
            _ => 0,
        };
        if new1 == 0 && new2 == 0 {
            return Ok(());
        }
        let (code, first, count) = if new1 > 0 { ("resultInvalid", t1[0], new1) } else { ("resultSuspect", t2[0], new2) };
        let e = FeatureError::new(code)
            .with("detail", Json::Str(format!("{}: {}", first.code.to_lowercase(), first.detail)))
            .with("check", Json::Str(first.code.to_string()))
            .with("entity", Json::Str(first.entity.clone()))
            .with("count", Json::Num(count as f64));
        if mode == ValidateMode::Error && new1 > 0 {
            if let Some((body, tools)) = before.keep {
                self.body = body;
                self.tools.truncate(tools);
            }
            self.validated = restored(b1, b2);
            return Err(e);
        }
        state.result.warnings.push(RegenError { feature: f.id.clone(), error: e });
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    //! The verdict from the appended part against the whole-body check, on synthetic assemblies: whenever the shortcut gives
    //! a verdict it is the whole-body one, it gives one for valid parts however they sit (apart, touching, overlapping), and
    //! it gives none (the whole body is checked) for a faulty part, a changed first part or a part that is not closed.
    use super::*;
    use ck_geom::{Frame, Vec2, Vec3};
    use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};

    /// A plate `w` x `w` x 10 at (x, y) with a round boss of radius 4 on top and a through hole of radius 2.
    fn plate(x: f64, y: f64, w: f64) -> Body {
        let fr = Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
        let p = [Vec2::new(x, y), Vec2::new(x + w, y), Vec2::new(x + w, y + w), Vec2::new(x, y + w)];
        let outer = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(&format!("e{i}"), p[i], p[(i + 1) % 4])).collect());
        let hole = ProfileLoop::new(vec![ProfileSeg::circle("h", Vec2::new(x + w / 2.0, y + w / 2.0), 2.0)]);
        let mut b = extrude("F1", &Profile::new(fr, vec![ProfileRegion { outer, holes: vec![hole] }]), ExtrudeOpts::blind(10.0)).unwrap();
        let fr2 = Frame { o: Vec3::new(0.0, 0.0, 10.0), ..fr };
        let boss = ProfileLoop::new(vec![ProfileSeg::circle("b", Vec2::new(x + w / 4.0, y + w / 4.0), 1.5)]);
        let c = extrude("F2", &Profile::new(fr2, vec![ProfileRegion { outer: boss, holes: vec![] }]), ExtrudeOpts::blind(5.0)).unwrap();
        b.append(&c);
        b
    }

    fn drop_a_face(b: &mut Body) {
        let f = b.face_ids().next().unwrap();
        b.faces[f.idx()].alive = false;
        for l in b.faces[f.idx()].loops.clone() {
            b.loops[l.idx()].alive = false;
            for c in b.loops[l.idx()].coedges.clone() {
                b.coedges[c.idx()].alive = false;
            }
        }
    }

    fn inside_out(b: &mut Body) {
        let all: Vec<_> = b.face_ids().collect();
        for f in all {
            ck_topo::orient::flip_face(b, f);
        }
    }

    /// The whole-body check's counts (tier 1, tier 2 when `deep`).
    fn whole(b: &Body, deep: bool) -> (usize, Option<usize>) {
        let v = verdict_of(b, deep);
        (v.n1, v.n2)
    }

    /// The whole-body check's verdict of `b`.
    fn verdict_of(b: &Body, deep: bool) -> Verdict {
        let (is, local) = ck_check::validate_tier_local(b, super::super::TOL, deep, &ck_check::Ctl::unlimited());
        let n1 = is.iter().filter(|i| ck_check::is_tier1(i.code)).count();
        Verdict { key: key(b).unwrap(), n1, n2: deep.then_some(is.len() - n1), local }
    }

    /// `p` judged as a whole, then `a` appended: (the verdict from the appended part, the whole-body verdict).
    fn judge(p: &Body, a: &Body, deep: bool) -> (Option<Verdict>, Verdict) {
        let prev = verdict_of(p, deep);
        let mut b = p.clone();
        b.append(a);
        let split = split_digest(&b, p.lens());
        let full = verdict_of(&b, deep);
        let (x, y) = split.unwrap();
        assert_eq!(x.wrapping_add(y), full.key.digest, "the digest of the halves adds up to the whole");
        (appended_verdict(&b, key(p), split, Some(prev), full.key, deep), full)
    }

    fn assembly(n: usize) -> Body {
        let mut b = Body::new();
        for i in 0..n {
            b.append(&plate(i as f64 * 30.0, 0.0, 20.0));
        }
        b
    }

    #[test]
    fn valid_parts_apart_touching_or_overlapping_get_the_whole_body_verdict() {
        let p = assembly(3);
        for deep in [true, false] {
            for (what, a) in [
                ("apart", plate(200.0, 0.0, 20.0)),
                ("touching a face", plate(80.0, 0.0, 20.0)),
                ("touching an edge", plate(80.0, 20.0, 20.0)),
                ("overlapping", plate(10.0, 5.0, 20.0)),
                ("coincident", plate(0.0, 0.0, 20.0)),
                ("inside", plate(4.0, 4.0, 12.0)),
                ("far away", plate(0.0, 0.0, 5000.0)),
            ] {
                let (inc, full) = judge(&p, &a, deep);
                assert!(full.local && full.n1 == 0, "{what}");
                assert_eq!(inc, Some(full), "{what}, deep {deep}");
            }
        }
    }

    #[test]
    fn a_faulty_appended_part_goes_to_the_whole_body_check() {
        let p = assembly(3);
        for deep in [true, false] {
            for (what, damage) in [("open", drop_a_face as fn(&mut Body)), ("inside out", inside_out)] {
                let mut a = plate(200.0, 0.0, 20.0);
                damage(&mut a);
                let (inc, full) = judge(&p, &a, deep);
                assert_eq!(inc, None, "{what}, deep {deep}");
                assert!(full.n1 > 0, "{what}: the whole-body check must see the fault");
            }
        }
    }

    #[test]
    fn a_first_part_with_a_tier1_fault_goes_to_the_whole_body_check() {
        for deep in [true, false] {
            for damage in [drop_a_face as fn(&mut Body), inside_out] {
                let mut p = assembly(3);
                damage(&mut p);
                let (inc, full) = judge(&p, &plate(10.0, 5.0, 20.0), deep);
                assert!(full.n1 > 0);
                assert_eq!(inc, None, "deep {deep}");
            }
        }
    }

    /// A valid 10 x 10 plate `t` thick at height `z`: far from the origin and thin, its per-face shares from the origin cancel
    /// below their rounding, so its volume is measured about the centre of its own box (`ck_topo::mass::signed_volume_sign`).
    fn far_thin_plate(z: f64, t: f64) -> Body {
        let fr = Frame { o: Vec3::new(0.0, 0.0, z), x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
        let p = [Vec2::new(0.0, 0.0), Vec2::new(10.0, 0.0), Vec2::new(10.0, 10.0), Vec2::new(0.0, 10.0)];
        let outer = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(&format!("e{i}"), p[i], p[(i + 1) % 4])).collect());
        extrude("F1", &Profile::new(fr, vec![ProfileRegion { outer, holes: vec![] }]), ExtrudeOpts::blind(t)).unwrap()
    }

    /// The thin far plate used to be measured about the bounding-box centre of the whole body (not local), so the shortcut
    /// had to decline. Measured about its own box it is local, and the shortcut's verdict is the whole body's, as a part
    /// appended and as part of the body before. (A lump that is still measured about the whole body's centre, a component
    /// split across lumps, keeps `local: false` and the whole-body check: the previous verdict test below.)
    #[test]
    fn a_far_thin_plate_is_measured_from_its_own_faces_and_the_shortcut_agrees_with_the_whole_body() {
        let thin = far_thin_plate(1e5, 0.01);
        let v = verdict_of(&thin, true);
        assert!(v.local, "the thin far plate is measured about its own box");
        assert_eq!(v.n1, 0, "the thin far plate is valid");
        for deep in [true, false] {
            // in the part
            let (inc, full) = judge(&assembly(2), &thin, deep);
            assert!(full.local);
            assert_eq!(inc, Some(full), "a far thin part, deep {deep}");
            // in the body before
            let mut p = assembly(2);
            p.append(&thin);
            let (inc, full) = judge(&p, &plate(200.0, 0.0, 20.0), deep);
            assert!(full.local);
            assert_eq!(inc, Some(full), "a far thin part in the body before, deep {deep}");
        }
    }

    #[test]
    fn a_changed_first_part_or_a_part_that_refers_into_it_goes_to_the_whole_body_check() {
        let p = assembly(2);
        let prev = verdict_of(&p, true);
        let before = key(&p);
        let mut b = p.clone();
        b.append(&plate(200.0, 0.0, 20.0));
        let go = |x: &Body, prev: Option<Verdict>| key(x).and_then(|k| appended_verdict(x, before, split_digest(x, p.lens()), prev, k, true));
        assert!(go(&b, Some(prev)).is_some());
        let changes: [(&str, fn(&mut Body, usize, usize)); 8] = [
            ("a face of the first part killed", |x, _, _| drop_a_face(x)),
            ("an edge of the first part given a coedge of the part", |x, _, c| x.edges[0].coedges.push(ck_topo::body::CoedgeId(c as u32))),
            ("an appended coedge on an edge of the first part", |x, _, c| x.coedges[c].edge = ck_topo::body::EdgeId(0)),
            ("a vertex of the first part moved", |x, _, _| x.vertices[0].p.x += 1e-9),
            ("a face of the first part flipped", |x, _, _| x.faces[0].sense = !x.faces[0].sense),
            ("an edge tolerance of the first part raised", |x, _, _| x.edges[0].tol = 1.0),
            ("a surface of the first part replaced, its vertices not", |x, _, _| x.faces[0].surface = ck_geom::surface::Surface::plane(Vec3::new(1.0, 2.0, 3.0), Vec3::Z)),
            ("an edge curve of the first part changed", |x, _, _| x.edges[0].curve = ck_geom::curve::Curve::Line { o: Vec3::new(1.0, 2.0, 3.0), d: Vec3::X }),
        ];
        for (what, change) in changes {
            let mut x = b.clone();
            change(&mut x, p.lens()[1], p.lens()[2]);
            assert_eq!(go(&x, Some(prev)), None, "{what}");
        }
        // a flipped face or raised tolerance leaves the old fingerprint as it was but not the key
        let mut x = p.clone();
        x.faces[0].sense = !x.faces[0].sense;
        x.edges[0].tol = 1.0;
        assert_eq!(fingerprint(&x), fingerprint(&p));
        assert_ne!(key(&x), key(&p));
        // the previous verdict is of another body, not local, faulty, has no deep count when the deep checks run, or is none
        assert_eq!(go(&b, Some(Verdict { key: key(&b).unwrap(), ..prev })), None);
        assert_eq!(go(&b, Some(Verdict { local: false, ..prev })), None);
        assert_eq!(go(&b, Some(Verdict { n1: 1, ..prev })), None);
        assert_eq!(go(&b, Some(Verdict { n2: None, ..prev })), None);
        assert_eq!(go(&b, None), None);
    }

    // ---- counterexamples: the volume of a lump is not always a function of that lump alone ----
    //
    // `solid::check` measures a lump through `signed_volume_quick` (per-face shares from the origin), but it falls back to
    // `ck_topo::mass::signed_volume`, which integrates about `ref_point(b)` = the bounding-box centre of the WHOLE body, when
    // the lump's faces are not exactly the components whose first face lies in it (a closed component split across
    // lumps). For a closed shell in one lump the integral does not depend on the reference point; for an open face set it
    // does. Appending a part moves the bounding box, so a VOLUME_NONPOSITIVE of another lump can appear or vanish with no
    // shared topology. (A component whose quick sum is not clear of its rounding is measured about the centre of its own
    // box, `ck_topo::mass::signed_volume_sign`: a function of its faces alone.)

    /// A `w` x `w` x `w` block with its corner at (x, y, z).
    fn block(x: f64, y: f64, z: f64, w: f64) -> Body {
        let fr = Frame { o: Vec3::new(0.0, 0.0, z), x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
        let p = [Vec2::new(x, y), Vec2::new(x + w, y), Vec2::new(x + w, y + w), Vec2::new(x, y + w)];
        let outer = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(&format!("e{i}"), p[i], p[(i + 1) % 4])).collect());
        extrude("F1", &Profile::new(fr, vec![ProfileRegion { outer, holes: vec![] }]), ExtrudeOpts::blind(w)).unwrap()
    }

    /// The live face whose vertices all lie at height `z`.
    fn face_at(b: &Body, z: f64) -> Option<ck_topo::body::FaceId> {
        b.face_ids().find(|&f| b.face_edges(f).into_iter().all(|e| [b.edge(e).v0, b.edge(e).v1].iter().all(|&v| (b.vertex(v).p.z - z).abs() < 1e-9)))
    }

    /// Move the top face of `b` (one closed block) into a shell and lump of its own: the closed component now spans two lumps.
    fn split_top_into_own_lump(b: &mut Body) {
        use ck_topo::body::{Lump, LumpId, Shell, ShellId};
        let zmax = b.vertex_ids().map(|v| b.vertex(v).p.z).fold(f64::MIN, f64::max);
        let top = face_at(b, zmax).unwrap();
        let old = b.faces[top.idx()].shell;
        b.shells[old.idx()].faces.retain(|&f| f != top);
        let (s, l) = (ShellId(b.shells.len() as u32), LumpId(b.lumps.len() as u32));
        b.lumps.push(Lump { shells: vec![s], alive: true, name: None });
        b.shells.push(Shell { faces: vec![top], lump: l, alive: true });
        b.faces[top.idx()].shell = s;
    }

    /// Kill every face of `b` but its bottom one (an open flat patch, here in the plane z = 0 through the origin).
    fn keep_only_bottom(b: &mut Body) {
        let zmin = b.vertex_ids().map(|v| b.vertex(v).p.z).fold(f64::MAX, f64::min);
        let keep = face_at(b, zmin).unwrap();
        let all: Vec<_> = b.face_ids().filter(|&f| f != keep).collect();
        for f in all {
            b.faces[f.idx()].alive = false;
            for l in b.faces[f.idx()].loops.clone() {
                b.loops[l.idx()].alive = false;
                for c in b.loops[l.idx()].coedges.clone() {
                    b.coedges[c.idx()].alive = false;
                }
            }
        }
    }

    /// The property the shortcut rests on: when it gives a verdict, the whole-body check gives the same one.
    fn violations(what: &str, p: &Body, a: &Body) -> Vec<String> {
        let mut bad = vec![];
        for deep in [true, false] {
            let (inc, full) = judge(p, a, deep);
            if inc.is_some() && inc != Some(full) {
                bad.push(format!("{what}, deep {deep}: shortcut {inc:?}, whole body {full:?}"));
            }
        }
        bad
    }

    #[test]
    fn counterexample_a_valid_part_far_away_flips_the_volume_sign_of_a_split_lump_before_it() {
        // the first part: a block whose top face is a lump of its own; alone (bbox centre at its middle) both lumps have a
        // positive volume, so it is judged clean
        let mut p = block(0.0, 0.0, 0.0, 10.0);
        split_top_into_own_lump(&mut p);
        assert_eq!(whole(&p, true), (0, Some(0)), "the first part alone is judged clean");
        // an ordinary valid block far above: the whole body's bbox centre moves to z ~ 505, and the top-face lump's volume
        // about it is negative
        let a = block(0.0, 0.0, 1000.0, 10.0);
        assert_eq!(whole(&a, true), (0, Some(0)));
        let bad = violations("valid block appended above a split lump", &p, &a);
        assert!(bad.is_empty(), "{}", bad.join("\n"));
        assert!(!verdict_of(&p, true).local, "a lump whose faces are not its own components is not local");
        assert!([true, false].iter().all(|&d| judge(&p, &a, d).0.is_none()), "the shortcut must decline");
    }

    #[test]
    fn counterexample_a_split_part_is_judged_clean_alone_but_not_beside_the_body_before_it() {
        let p = block(0.0, 0.0, 1000.0, 10.0);
        let mut a = block(0.0, 0.0, 0.0, 10.0);
        split_top_into_own_lump(&mut a);
        assert_eq!(whole(&a, true), (0, Some(0)), "the part alone is judged clean");
        let bad = violations("split part appended below a block", &p, &a);
        assert!(bad.is_empty(), "{}", bad.join("\n"));
        assert!([true, false].iter().all(|&d| judge(&p, &a, d).0.is_none()), "the shortcut must decline");
    }

    #[test]
    fn an_open_flat_patch_is_judged_by_its_own_faces() {
        // the first part: a valid block and an open flat patch in the plane z = 0 (its share from the origin is zero). A
        // valid block far below used to move the box centre the patch was measured about, and with it the patch's volume
        // verdict; the patch is now measured about the centre of its own box, so its verdict (no volume) is its own: local,
        // and the same beside any other part
        let mut patch = block(100.0, 0.0, 0.0, 10.0);
        keep_only_bottom(&mut patch);
        let mut p = block(0.0, 0.0, 0.0, 10.0);
        p.append(&patch);
        let a = block(0.0, 0.0, -1000.0, 10.0);
        let bad = violations("valid block appended below an open patch", &p, &a);
        assert!(bad.is_empty(), "{}", bad.join("\n"));
        assert!(verdict_of(&p, true).local, "every lump is measured from its own faces");
        let nonpositive = |b: &Body| ck_check::validate_tier(b, super::super::TOL, false, &ck_check::Ctl::unlimited()).iter().filter(|i| i.code == "VOLUME_NONPOSITIVE").count();
        let mut below = p.clone();
        below.append(&a);
        let mut above = block(0.0, 0.0, -1000.0, 10.0);
        above.append(&p);
        assert_eq!(nonpositive(&p), 1, "the patch has no volume");
        assert_eq!(nonpositive(&below), 1);
        assert_eq!(nonpositive(&above), 1);
    }
}
