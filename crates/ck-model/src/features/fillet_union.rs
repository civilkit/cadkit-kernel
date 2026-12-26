//! Fillets added one after another at one corner (docs/blend-notes.md, "Fillets added one after another").
//!
//! A tool per edge stops flush where its edge ends, so rounding the edges of a corner in separate features left a step and
//! part of the earlier round standing, where one feature with all the edges gives the rolling-ball corner. The regen still
//! has the body from before the earlier fillets: when a fillet completes a convex corner whose other edges earlier fillets
//! of the same run rounded, the fillets with an edge at that corner (and those rounded together with them) form a group.
//! At the last fillet of the run (the next feature the regen runs is not a plain fillet) the run is built again from that
//! body: each group as one fillet, each edge with its own radius, and the other fillets on their own as before, in their
//! order. The rounds keep their own feature's names. Until then the fillets are built as they always were, so a run of n
//! fillets costs them and one build of the run, not n. Whenever the build does not come out cleanly the run stays as it
//! was built, with a warning.
//!
//! [`Chain`] is what makes this possible: the body before a run of plain fillets, the edges each of them rounded on it, and
//! the groups. It is part of the executor's state (and of its regen cache snapshots), so a run continued from the cache
//! builds what a cold run builds.

use super::Brep;
use crate::regen::{FeatureError, RegenState};
use crate::Feature;
use ck_geom::Vec3;
use ck_json::Json;
use ck_topo::body::{Body, EdgeId, Role, VertexId};
use std::rc::Rc;

type Pick = (String, String, Vec3);

/// The warning given when the corner could not be rounded as one fillet and may keep a step.
pub const CORNER_STEP: &str = "filletCornerStep";

/// Building the run again costs at most this many times the work its fillets took one by one (and at least [`MIN_WORK`]):
/// past it the run stays as it was built.
const WORK_FACTOR: u64 = 20;
const MIN_WORK: u64 = 2_000_000;
/// A run is not carried past this many edges: a fillet that would take it further starts a new run.
const MAX_EDGES: usize = 48;

/// One fillet of a run: its feature id, the edges it rounds (resolved on the run's base body, with their radii), and the
/// group of fillets it is rounded together with (0: none, it is built on its own).
#[derive(Debug, Clone, PartialEq)]
pub struct Member {
    pub id: String,
    pub picks: Vec<(Pick, f64)>,
    pub group: u32,
}

/// A run of plain fillets (see the module notes).
#[derive(Debug, Clone, PartialEq)]
pub struct Chain {
    /// The body before the first fillet of the run, shared by every state of the run.
    pub base: Rc<Body>,
    /// How many faults the check finds in `base`.
    base_faults: usize,
    pub members: Vec<Member>,
    /// The body has a group that is not built yet (its fillets were built on their own so far).
    pub unbuilt: bool,
    /// The arena sizes of the body the last fillet of the run left (any other feature ends the run, see [`finish`]; this
    /// is a check that nothing else changed the body).
    pub out: [usize; 7],
    /// Work units ([`ck_core::budget::work`]) the run's fillets took, built on their own.
    pub work: u64,
}

/// The run a fillet that just ran leaves, completed with the body after its whole feature (names, checks) in [`finish`].
pub struct Pending {
    base: Rc<Body>,
    base_faults: Option<usize>,
    members: Vec<Member>,
    unbuilt: bool,
    work: u64,
}

/// Run the fillet `f` (see the module notes; `plain`: the fillet as it always was).
pub fn exec(br: &mut Brep, state: &mut RegenState, f: &Feature, plain: impl Fn(&mut Brep, &mut RegenState) -> Result<(), FeatureError>) -> Result<(), FeatureError> {
    let chain = br.fillet_chain.take();
    br.fillet_pending = None;
    let lens = br.body.as_ref().map(|b| b.lens());
    let chain = chain.filter(|c| Some(c.out) == lens);
    if chain.is_none() {
        return start(br, state, f, &plain);
    }
    let own = br.body.as_ref().filter(|b| b.lump_ids().count() == 1).and_then(|b| {
        let own = super::blends::plain_round_picks(b, state, f)?;
        let seeds = super::blends::plain_round_seeds(b, f)?;
        let n = own.len();
        let own = without_run_continuations(own, seeds, chain.as_ref().map_or(&[][..], |c| &c.members[..]));
        Some((own.len() < n, own))
    });
    let dropped = own.as_ref().is_some_and(|o| o.0);
    let mapped = chain
        .as_ref()
        .zip(own.as_ref())
        .and_then(|(c, (_, own))| map_onto(&c.base, &c.members, own))
        .filter(|m| m.len() + chain.as_ref().map_or(0, |c| c.members.iter().map(|x| x.picks.len()).sum()) <= MAX_EDGES);
    let mut unmatched = false;
    let joined = chain.as_ref().zip(mapped).and_then(|(c, mapped)| {
        let mut members = c.members.clone();
        members.push(Member { id: f.id.clone(), picks: mapped, group: 0 });
        // (without the continuation it left out, this fillet is only the same as built on its own where it completes a
        // corner with a concave edge; a rim that runs on along earlier convex rounds stays as it was built)
        match rounded_together(&c.base, &members).filter(|_| !dropped || completes_step(&c.base, &members)) {
            Some(together) => {
                // the new group: the fillets at the corner and every group one of them was in
                let group = members.iter().map(|m| m.group).max().unwrap_or(0) + 1;
                for (m, t) in members.iter_mut().zip(&together) {
                    if *t {
                        m.group = group;
                    }
                }
                Some(members)
            }
            None if dropped => {
                unmatched = meets_unmatched(&c.base, &members);
                None
            }
            None => Some(members),
        }
    });
    let (Some(c), Some(members)) = (chain.as_ref(), joined) else {
        // the run ends before this fillet: one with a group not built yet is built first, then a new run starts here
        if let Some(c) = chain.as_ref().filter(|c| c.unbuilt) {
            settle(br, state, c)?;
        }
        let r = start(br, state, f, &plain);
        if r.is_ok() && unmatched {
            unmatched_warning(state, &f.id);
        }
        return r;
    };
    let unbuilt = c.unbuilt || members.last().is_some_and(|m| m.group != 0);
    let pending = |members: Vec<Member>, unbuilt: bool, work: u64| Pending { base: c.base.clone(), base_faults: Some(c.base_faults), members, unbuilt, work };
    if unbuilt && last_of_run(state, f) {
        let (spans, warnings) = (br.spans.len(), state.result.warnings.len());
        // the fillet on its own after the others as they were built: where that is already the run's part (a tangent
        // chain round the foot of a boss whose vertical edges an earlier fillet rounded), it is kept, with the names each
        // fillet gave its faces, so references to them do not move
        let input = br.body.clone();
        let alone = match plain(br, state) {
            Ok(()) => br.body.take().map(|b| (b, br.spans[spans..].to_vec(), state.result.warnings[warnings..].to_vec())),
            Err(_) => None,
        };
        br.body = input;
        br.spans.truncate(spans);
        state.result.warnings.truncate(warnings);
        if let Some(out) = rebuild(br, state, c, &members, &f.id) {
            if let Some((a, sp, wa)) = alone.filter(|(a, _, _)| same_part(a, &out)) {
                br.body = Some(a);
                br.spans.truncate(spans);
                br.spans.extend(sp);
                state.result.warnings.truncate(warnings);
                state.result.warnings.extend(wa);
                br.fillet_pending = Some(pending(members, false, c.work));
                return Ok(());
            }
            br.body = Some(out);
            if run_unmatched(&c.base, &members) {
                unmatched_warning(state, &f.id);
            }
            br.fillet_pending = Some(pending(members, false, c.work));
            return Ok(());
        }
        br.spans.truncate(spans);
        state.result.warnings.truncate(warnings);
        if let Some(e) = timed_out() {
            return Err(e);
        }
        let w0 = ck_core::budget::work();
        let r = plain(br, state);
        if r.is_ok() {
            step_warning(state, &f.id);
            let work = c.work.saturating_add(ck_core::budget::work().saturating_sub(w0));
            br.fillet_pending = Some(pending(members.into_iter().map(|m| Member { group: 0, ..m }).collect(), false, work));
        }
        return r;
    }
    let closes = dropped && members.last().is_some_and(|m| m.group != 0);
    let input = if closes { br.body.clone() } else { None };
    let w0 = ck_core::budget::work();
    let r = plain(br, state);
    if r.is_ok() && closes {
        // a fillet whose own tangent chain ran on along earlier rounds of the run and closed a corner with them: where it
        // gives the run's part on its own (the foot of a boss whose vertical edges an earlier fillet rounded), the run ends
        // here as it was built, with the names each fillet gave its faces, whatever fillet follows; decided now, as the
        // run built again later would rename this fillet's faces
        let (spans, warnings) = (br.spans.len(), state.result.warnings.len());
        // (built again from the body before this fillet, as at the end of the run)
        let built = std::mem::replace(&mut br.body, input);
        let same = rebuild(br, state, c, &members, &f.id).zip(built.as_ref()).is_some_and(|(out, built)| same_part(built, &out));
        br.body = built;
        br.spans.truncate(spans);
        state.result.warnings.truncate(warnings);
        if same {
            return r;
        }
        if let Some(e) = timed_out() {
            return Err(e);
        }
    }
    if r.is_ok() {
        if last_of_run(state, f) && run_unmatched(&c.base, &members) {
            unmatched_warning(state, &f.id);
        }
        let work = c.work.saturating_add(ck_core::budget::work().saturating_sub(w0));
        br.fillet_pending = Some(pending(members, unbuilt, work));
        return r;
    }
    // built on its own it fails: with the run, the fillet may build (its corner as one feature gives it)
    if unbuilt {
        let warnings = state.result.warnings.len();
        if let Some(out) = rebuild(br, state, c, &members, &f.id) {
            br.body = Some(out);
            br.fillet_pending = Some(pending(members, false, c.work));
            return Ok(());
        }
        state.result.warnings.truncate(warnings);
    }
    // (the run ends with this fillet: what it has not built yet is built now)
    if c.unbuilt {
        settle(br, state, c)?;
    }
    r
}

/// A new run starting with `f`, on the body as it is.
fn start(br: &mut Brep, state: &mut RegenState, f: &Feature, plain: &impl Fn(&mut Brep, &mut RegenState) -> Result<(), FeatureError>) -> Result<(), FeatureError> {
    // (a run of one fillet is never built again: a fillet followed by no plain fillet costs nothing more than before)
    if last_of_run(state, f) {
        return plain(br, state);
    }
    let Some(input) = br.body.as_ref().filter(|b| b.lump_ids().count() == 1) else { return plain(br, state) };
    let Some(own) = super::blends::plain_round_picks(input, state, f).filter(|own| own.len() <= MAX_EDGES) else { return plain(br, state) };
    let base = Rc::new(input.clone());
    let w0 = ck_core::budget::work();
    let r = plain(br, state);
    if r.is_ok() {
        br.fillet_pending = Some(Pending { base, base_faults: None, members: vec![Member { id: f.id.clone(), picks: own, group: 0 }], unbuilt: false, work: ck_core::budget::work().saturating_sub(w0) });
    }
    r
}

/// Build the groups of the run `c` that are not built yet (the body is the one it left); with a warning on its last fillet
/// when that does not come out cleanly.
fn settle(br: &mut Brep, state: &mut RegenState, c: &Chain) -> Result<(), FeatureError> {
    let Some(last) = c.members.last() else { return Ok(()) };
    let (spans, warnings) = (br.spans.len(), state.result.warnings.len());
    match rebuild(br, state, c, &c.members, &last.id) {
        Some(out) => {
            br.body = Some(out);
            if run_unmatched(&c.base, &c.members) {
                unmatched_warning(state, &last.id);
            }
        }
        None => {
            br.spans.truncate(spans);
            state.result.warnings.truncate(warnings);
            if let Some(e) = timed_out() {
                return Err(e);
            }
            step_warning(state, &last.id);
        }
    }
    Ok(())
}

/// The time limit of the feature or of the regen ran out (while the run was built): the build is stopped, as any feature
/// is, rather than falling back to the fillets built one by one, which would make the result depend on the machine's
/// speed (and the regen cache does not store a state that a time limit cut short). The run itself is bounded by work only.
fn timed_out() -> Option<FeatureError> {
    ck_core::budget::report().map(|_| FeatureError::new(crate::regen::codes::FEATURE_BUDGET))
}

/// The same solid: the same number of faces and the same volume (to 1e-9 of it).
fn same_part(a: &Body, b: &Body) -> bool {
    let (va, vb) = (ck_topo::mass::mass_props(a).volume, ck_topo::mass::mass_props(b).volume);
    a.face_ids().count() == b.face_ids().count() && (va - vb).abs() <= 1e-9 * va.abs().max(1.0)
}

/// `filletCornerStep` where members of the run meet at a corner the run does not round as one fillet.
fn unmatched_warning(state: &mut RegenState, id: &str) {
    let e = FeatureError::new(CORNER_STEP).with(
        "detail",
        Json::Str("these edges meet the edges of an earlier fillet at a corner that is not rounded as one fillet: the corner may differ from one fillet of all of them".into()),
    );
    state.result.warnings.push(crate::regen::RegenError { feature: id.to_string(), error: e });
}

fn step_warning(state: &mut RegenState, id: &str) {
    let e = FeatureError::new(CORNER_STEP).with(
        "detail",
        Json::Str("these edges complete a corner with an earlier fillet, and rounding them as one fillet did not build cleanly: the corner may keep a small step".into()),
    );
    state.result.warnings.push(crate::regen::RegenError { feature: id.to_string(), error: e });
}

/// Is `f` the last fillet of its run: is the next feature the regen runs not a plain fillet? See [`run_ends_after`].
fn last_of_run(state: &RegenState, f: &Feature) -> bool {
    let features = &state.part.features[..state.run_len.min(state.part.features.len())];
    let Some(i) = features.iter().position(|g| std::ptr::eq(g, f) || g.id == f.id) else { return true };
    run_ends_after(features[i + 1..].iter().map(|g| &g.raw))
}

/// Does a run of plain fillets end at a fillet that `rest` follows (the features after it that the regen runs, `upTo` and
/// `rollback` applied, as their JSON)? It goes on when the next feature that changes the body is a plain fillet; sketches,
/// planes, axes, connectors and suppressed features are passed over. The state after a fillet depends on this, so the
/// regen cache puts it in the fillet's key (`ck-wasm` `regen_cache::chain_keys`): a state built as the end of a run is never
/// reused where the run goes on, nor the other way round.
pub fn run_ends_after<'a>(rest: impl IntoIterator<Item = &'a Json>) -> bool {
    for g in rest {
        let ty = g.get("type").and_then(|t| t.as_str()).unwrap_or("");
        if crate::sketch::jtruthy(g.get("suppressed")) || matches!(ty, "sketch" | "sketch3d" | "plane" | "axis" | "connector") {
            continue;
        }
        return !plain_fillet(g);
    }
    true
}

/// A fillet with none of the options a run does not take (as [`super::blends::plain_round_picks`] reads them).
fn plain_fillet(raw: &Json) -> bool {
    let set = |k: &str| raw.get(k).is_some_and(|v| !matches!(v, Json::Null) && v.as_f64() != Some(0.0));
    raw.get("type").and_then(|t| t.as_str()) == Some("fillet")
        && raw.get("filletType").is_none()
        && raw.get("profile").is_none_or(|p| p.as_str() == Some("circular"))
        && raw.get("cornerStyle").is_none_or(|p| p.as_str() == Some("mitre"))
        && !["startOffset", "start_offset", "endOffset", "end_offset", "setback"].iter().any(|k| set(k))
}

/// After every feature: the run the fillet that just ran left, with the body it left (`ok`); any other feature, or a
/// fillet that failed, ends the run.
pub fn finish(br: &mut Brep, ok: bool) {
    let pending = br.fillet_pending.take();
    br.fillet_chain = match (pending, ok, br.body.as_ref()) {
        (Some(p), true, Some(out)) => {
            let base_faults = p.base_faults.unwrap_or_else(|| ck_check::validate(&p.base, super::TOL).len());
            Some(Rc::new(Chain { base: p.base, base_faults, members: p.members, unbuilt: p.unbuilt, out: out.lens(), work: p.work }))
        }
        _ => None,
    };
}

/// `picks` (resolved on the body the run left) as edges of the run's base body: `None` when one is not an edge there (it
/// lies on a face an earlier fillet of the run made) or is an edge the run rounded already. Pieces of one edge of the base
/// body (an edge the step of an earlier round split, picked with its collinear run) are one pick.
fn map_onto(base: &Body, members: &[Member], picks: &[(Pick, f64)]) -> Option<Vec<(Pick, f64)>> {
    let mut taken: Vec<EdgeId> = vec![];
    for m in members {
        for ((a, b, at), _) in &m.picks {
            taken.push(ck_ops::blend::build::find_edge(base, a, b, *at)?);
        }
    }
    let mut out = vec![];
    let mut own: Vec<(EdgeId, f64)> = vec![];
    for ((a, b, at), r) in picks {
        let e = ck_ops::blend::build::find_edge(base, a, b, *at)?;
        if taken.contains(&e) {
            return None;
        }
        match own.iter().find(|(x, _)| *x == e) {
            Some((_, r0)) if (r0 - r).abs() <= 1e-12 * (1.0 + r.abs()) => continue,
            Some(_) => return None,
            None => {}
        }
        own.push((e, *r));
        out.push(((a.clone(), b.clone(), *at), *r));
    }
    Some(out)
}

/// With `propagate`, a pick's tangent continuation can run on along a round an earlier fillet of the run made (the end
/// arc of a concave round where the picked convex edge meets it). Such an edge is not on the base body, and one fillet of
/// the run's edges from that body builds that corner itself, so it is left out (the fillet's own picks never are).
fn without_run_continuations(own: Vec<(Pick, f64)>, seeds: usize, members: &[Member]) -> Vec<(Pick, f64)> {
    let on_run = |face: &str| members.iter().any(|m| face.strip_prefix(m.id.as_str()).is_some_and(|r| r.starts_with('.')));
    own.into_iter().enumerate().filter(|(i, ((a, b, _), _))| *i < seeds || !(on_run(a) || on_run(b))).map(|(_, p)| p).collect()
}

fn edges_at(b: &Body, v: VertexId) -> Vec<EdgeId> {
    b.edge_ids().filter(|&e| (b.edge(e).v0 == v || b.edge(e).v1 == v) && !b.is_seam(e)).collect()
}

/// Which members are rounded together now, or `None` when the last member completes no corner. A corner it completes is
/// a vertex of the base body whose every edge the run rounds, or two of its three edges (the third left sharp), some of
/// them by an earlier member, and whose edges are all convex or some convex and some concave (see [`corner_kinds`]): the
/// members with an edge there are rounded together, with every member of a group one of them is in.
fn rounded_together(base: &Body, members: &[Member]) -> Option<Vec<bool>> {
    let edges: Vec<Vec<EdgeId>> = members.iter().map(|m| m.picks.iter().filter_map(|((a, b, at), _)| ck_ops::blend::build::find_edge(base, a, b, *at)).collect()).collect();
    let last = edges.len().checked_sub(1)?;
    let owner = |e: EdgeId| edges.iter().position(|es| es.contains(&e));
    let mut together = vec![false; members.len()];
    for &e in &edges[last] {
        let ed = base.edge(e);
        for v in [ed.v0, ed.v1] {
            let here = edges_at(base, v);
            let owners: Vec<Option<usize>> = here.iter().map(|&x| owner(x)).collect();
            let rounded = owners.iter().filter(|o| o.is_some()).count();
            // every edge rounded, or two of the three edges of a vertex, the third left sharp (one fillet mitres the two)
            let all = rounded == here.len();
            let corner = all || (here.len() == 3 && rounded == 2);
            if here.len() >= 3 && corner && owners.iter().any(|o| o.is_some_and(|o| o != last)) && groupable(base, &here, &owners) {
                for o in owners.into_iter().flatten() {
                    together[o] = true;
                }
            }
        }
    }
    if !together[last] {
        return None;
    }
    loop {
        let groups: Vec<u32> = members.iter().zip(&together).filter(|(m, t)| **t && m.group != 0).map(|(m, _)| m.group).collect();
        let mut grew = false;
        for (m, t) in members.iter().zip(together.iter_mut()) {
            if !*t && m.group != 0 && groups.contains(&m.group) {
                *t = true;
                grew = true;
            }
        }
        if !grew {
            return Some(together);
        }
    }
}

/// Does the last member complete a corner with a concave edge (see [`rounded_together`])?
fn completes_step(base: &Body, members: &[Member]) -> bool {
    let edges: Vec<Vec<EdgeId>> = members.iter().map(|m| m.picks.iter().filter_map(|((a, b, at), _)| ck_ops::blend::build::find_edge(base, a, b, *at)).collect()).collect();
    let Some(last) = edges.len().checked_sub(1) else { return false };
    let owner = |e: EdgeId| edges.iter().position(|es| es.contains(&e));
    edges[last].iter().any(|&e| {
        [base.edge(e).v0, base.edge(e).v1].into_iter().any(|v| {
            let here = edges_at(base, v);
            let owners: Vec<Option<usize>> = here.iter().map(|&x| owner(x)).collect();
            let rounded = owners.iter().filter(|o| o.is_some()).count();
            let corner = rounded == here.len() || (here.len() == 3 && rounded == 2);
            here.len() >= 3 && corner && owners.iter().any(|o| o.is_some_and(|o| o != last)) && groupable(base, &here, &owners) && kinds(base, &here).is_some_and(|(_, cc)| cc > 0)
        })
    })
}

/// Is a vertex whose edges `owners` says the run rounds (all, or two of three) a corner the run rounds as one fillet? Every
/// edge rounded: all convex, or some convex and some concave: a step's two inside edges and the rim that ends at them in
/// any order and split, but one concave edge between two convex ones only when it was rounded first (rounded after the
/// rim, the wall's round rolls along the rim's round, as the reference engine builds it: `blend_table`,
/// `daisy-*-rim-then-wall`; one fillet of them all would differ from it, so that order stays as built, without a
/// warning). Two of three: both convex with the third convex, or both concave with the third convex (a step's two
/// inside edges, its rim sharp). Not a corner of concave edges only (at a drafted pocket's corner rounds a later floor
/// round as one fillet left part of a tool standing), nor a rounded convex and concave pair with the third edge sharp:
/// the part is well defined, but our one fillet of that pair is not (it depends on the order of its picks and, the
/// convex edge first, leaves a tool face standing), so the run does not round them as one until that build is fixed.
fn groupable(b: &Body, edges: &[EdgeId], owners: &[Option<usize>]) -> bool {
    let Some((cv, cc)) = kinds(b, edges) else { return false };
    if owners.iter().all(Option::is_some) {
        return cv > 0 && (cc != 1 || walls_first(b, edges, owners));
    }
    let sharp: Vec<EdgeId> = edges.iter().zip(owners).filter(|(_, o)| o.is_none()).map(|(&e, _)| e).collect();
    let rounded: Vec<EdgeId> = edges.iter().zip(owners).filter(|(_, o)| o.is_some()).map(|(&e, _)| e).collect();
    let third_convex = kinds(b, &sharp) == Some((1, 0));
    third_convex && matches!(kinds(b, &rounded), Some((2, 0)) | Some((0, 2)))
}

/// Is the corner as built the intended part, so not one that differs? A corner of one concave edge between two convex
/// ones, all rounded, the concave one after a convex one: the wall's round rolls along the rim's round, which is what
/// the reference engine gives. (A rounded concave and convex pair with the third edge sharp is not: built one after the
/// other it leaves part of a tool standing, and so does our one fillet of the pair, see [`groupable`].)
fn rolled_as_reference(b: &Body, edges: &[EdgeId], owners: &[Option<usize>]) -> bool {
    owners.iter().all(Option::is_some) && kinds(b, edges) == Some((2, 1)) && !walls_first(b, edges, owners)
}

/// Do two members of the run meet at a vertex (all its edges rounded, or two of three) that they are not rounded
/// together at? The run as built may differ there from one fillet of them all: it ends with `filletCornerStep`.
fn run_unmatched(base: &Body, members: &[Member]) -> bool {
    let edges: Vec<Vec<EdgeId>> = members.iter().map(|m| m.picks.iter().filter_map(|((a, b, at), _)| ck_ops::blend::build::find_edge(base, a, b, *at)).collect()).collect();
    let owner = |e: EdgeId| edges.iter().position(|es| es.contains(&e));
    edges.iter().flatten().any(|&e| {
        [base.edge(e).v0, base.edge(e).v1].into_iter().any(|v| {
            let here = edges_at(base, v);
            let all: Vec<Option<usize>> = here.iter().map(|&x| owner(x)).collect();
            let owners: Vec<usize> = all.iter().flatten().copied().collect();
            let corner = owners.len() == here.len() || (here.len() == 3 && owners.len() == 2);
            let apart = owners.iter().any(|&o| o != owners[0]);
            let together = owners.iter().all(|&o| members[o].group != 0 && members[o].group == members[owners[0]].group);
            here.len() >= 3 && corner && apart && !together && !rolled_as_reference(base, &here, &all)
        })
    })
}

/// Were the concave edges among `edges` all rounded no later than the convex ones (by member order)?
fn walls_first(b: &Body, edges: &[EdgeId], owners: &[Option<usize>]) -> bool {
    let (mut last_concave, mut first_convex) = (0, usize::MAX);
    for (&e, o) in edges.iter().zip(owners) {
        let Some(o) = *o else { return false };
        match kinds(b, &[e]) {
            Some((1, 0)) => first_convex = first_convex.min(o),
            Some((0, 1)) => last_concave = last_concave.max(o),
            _ => return false,
        }
    }
    last_concave <= first_convex
}

/// Does the last member meet an earlier one at a vertex (all its edges rounded, or two of three) that is not a corner the
/// run rounds as one fillet? Built on its own there, it may differ from one fillet of both: it is given `filletCornerStep`.
fn meets_unmatched(base: &Body, members: &[Member]) -> bool {
    let edges: Vec<Vec<EdgeId>> = members.iter().map(|m| m.picks.iter().filter_map(|((a, b, at), _)| ck_ops::blend::build::find_edge(base, a, b, *at)).collect()).collect();
    let Some(last) = edges.len().checked_sub(1) else { return false };
    let owner = |e: EdgeId| edges.iter().position(|es| es.contains(&e));
    edges[last].iter().any(|&e| {
        [base.edge(e).v0, base.edge(e).v1].into_iter().any(|v| {
            let here = edges_at(base, v);
            let owners: Vec<Option<usize>> = here.iter().map(|&x| owner(x)).collect();
            let rounded = owners.iter().filter(|o| o.is_some()).count();
            let corner = rounded == here.len() || (here.len() == 3 && rounded == 2);
            here.len() >= 3 && corner && owners.iter().any(|o| o.is_some_and(|o| o != last)) && !groupable(base, &here, &owners) && !rolled_as_reference(base, &here, &owners)
        })
    })
}

/// How many of `edges` are convex and how many concave (`None` when one is neither, a smooth edge).
fn kinds(b: &Body, edges: &[EdgeId]) -> Option<(usize, usize)> {
    let (mut cv, mut cc) = (0, 0);
    for &e in edges {
        let fs = b.edge_faces(e);
        let &[f0, f1] = &fs[..] else { return None };
        match ck_ops::blend::validity::convexity(b, &[(b.face_id_str(f0), b.face_id_str(f1), b.edge_mid(e))]) {
            (true, _) => cv += 1,
            (_, true) => cc += 1,
            _ => return None,
        }
    }
    Some((cv, cc))
}

/// A plain fillet `id` with these picks and radii.
fn fillet_of(id: &str, picks: &[(Pick, f64)]) -> Option<Feature> {
    let first = picks.first()?.1;
    let edges: Vec<Json> = picks
        .iter()
        .map(|((a, b, at), radius)| {
            ck_json::Obj::new()
                .put("faces", Json::Arr(vec![Json::Str(a.clone()), Json::Str(b.clone())]))
                .put("at", Json::Arr(vec![Json::Num(at.x), Json::Num(at.y), Json::Num(at.z)]))
                .put("radius", *radius)
                .build()
        })
        .collect();
    let raw = ck_json::Obj::new().put("type", "fillet").put("id", id).put("radius", first).put("edges", Json::Arr(edges)).build();
    Some(Feature::from_json(&raw))
}

/// The run built again from its base body: each group of members as one fillet (where its first member stood), each other
/// member on its own, in their order; the rounds of every member named as that member names them. The warnings of the
/// groups' fillets and of the unit with `current` are kept (the other members' were given when they ran). `None` when a
/// step fails, the body comes out less valid than the base body, or a round of the body before would lose its name.
fn rebuild(br: &mut Brep, state: &mut RegenState, c: &Chain, members: &[Member], current: &str) -> Option<Body> {
    let input = br.body.replace((*c.base).clone());
    let warnings = state.result.warnings.len();
    let (res, ran_out) = {
        // (a work limit, the same on every machine: a run cut short by it stays as it was built, with a warning)
        let _limit = ck_core::budget::WorkScope::start(c.work.saturating_mul(WORK_FACTOR).max(MIN_WORK));
        let mut res = Ok(());
        for (i, m) in members.iter().enumerate() {
            let unit: Vec<&Member> = if m.group == 0 {
                vec![m]
            } else if members[..i].iter().any(|x| x.group == m.group) {
                continue;
            } else {
                members.iter().filter(|x| x.group == m.group).collect()
            };
            // (a group is named by the member that completed it: it has the corner patches)
            let Some(id) = unit.last().map(|u| u.id.clone()) else { continue };
            let picks: Vec<(Pick, f64)> = unit.iter().flat_map(|u| u.picks.iter().cloned()).collect();
            let Some(one) = fillet_of(&id, &picks) else {
                res = Err(FeatureError::new("blendFailed"));
                break;
            };
            let before = state.result.warnings.len();
            res = super::blends::exec_fillet(br, state, &one);
            if res.is_err() {
                break;
            }
            if unit.len() == 1 && unit[0].id != current {
                state.result.warnings.truncate(before);
            }
            if let (true, Some(b)) = (unit.len() > 1, br.body.as_mut()) {
                rename(b, &id, &unit);
            }
        }
        (res, ck_core::budget::ran_out())
    };
    let out = std::mem::replace(&mut br.body, input);
    let Some(out) = out.filter(|_| res.is_ok() && !ran_out) else {
        state.result.warnings.truncate(warnings);
        return None;
    };
    if ck_check::validate(&out, super::TOL).len() > c.base_faults {
        return None;
    }
    // every member has its rounds `B0..`, one per pick, on the same kind of surface as the body before has them
    let before = br.body.as_ref()?;
    for m in members {
        for k in 0..m.picks.len() {
            let name = format!("{}.B{k}", m.id);
            let g = out.find_face(&name)?;
            if let Some(h) = before.find_face(&name) {
                if std::mem::discriminant(&out.face(g).surface) != std::mem::discriminant(&before.face(h).surface) {
                    return None;
                }
            }
        }
    }
    Some(out)
}

/// The rounds of a group's fillet `id` are numbered by pick: give each member its id and its own numbers back.
fn rename(out: &mut Body, id: &str, unit: &[&Member]) {
    let mut offsets = vec![];
    let mut n = 0u32;
    for m in unit {
        offsets.push((m.id.clone(), n, m.picks.len() as u32));
        n += m.picks.len() as u32;
    }
    for face in out.faces.iter_mut() {
        if face.name.feature != id {
            continue;
        }
        let Role::Blend(k) = face.name.role else { continue };
        if let Some((mid, start, _)) = offsets.iter().find(|(_, s, len)| k >= *s && k < s + len) {
            face.name.feature = mid.clone();
            face.name.role = Role::Blend(k - start);
        }
    }
}
