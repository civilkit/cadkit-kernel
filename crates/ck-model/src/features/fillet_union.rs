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
    /// The run ended as it was built (a fillet whose tangent chain closed a corner gave the run's part on its own): it is
    /// kept only so that a later fillet knows the edges it rounded ([`without_taken`]); any other fillet starts a new run.
    pub ended: bool,
}

/// The run a fillet that just ran leaves, completed with the body after its whole feature (names, checks) in [`finish`].
pub struct Pending {
    base: Rc<Body>,
    base_faults: Option<usize>,
    members: Vec<Member>,
    unbuilt: bool,
    work: u64,
    ended: bool,
}

/// Run the fillet `f` (see the module notes; `plain`: the fillet as it always was).
pub fn exec(br: &mut Brep, state: &mut RegenState, f: &Feature, plain: impl Fn(&mut Brep, &mut RegenState, &Feature) -> Result<(), FeatureError>) -> Result<(), FeatureError> {
    // picks an earlier fillet of the run rounded already are left out (see [`without_taken`]); where the run does not round
    // their corner as one fillet, the part may differ from one feature of them all (the earlier fillet's tangent chain
    // rolled its round along them), and the fillet says so
    let lens = br.body.as_ref().map(|b| b.lens());
    let taken = br.fillet_chain.clone().filter(|c| Some(c.out) == lens).and_then(|c| Some((without_taken(br.body.as_ref()?, state, &c, f)?.1, c)));
    let unbuilt = br.fillet_chain.clone().filter(|c| c.unbuilt && Some(c.out) == lens);
    let before = br.body.as_ref().map(|b| Before::of(b, unbuilt.as_deref(), state, f));
    let r = run(br, state, f, plain);
    if let (Ok(()), Some((gone, c))) = (&r, taken) {
        if !gone.is_empty() && !as_one(state, &c, br.fillet_pending.as_ref(), &gone) {
            unmatched_warning(state, &f.id);
        }
    }
    // (not on a body the run builds again later: a fillet whose corner is not complete yet is built on its own meanwhile)
    let later = br.fillet_pending.as_ref().is_some_and(|p| p.unbuilt);
    match (&r, before, br.body.as_ref()) {
        (Ok(()), Some(before), Some(out)) if !later => corner_check(state, f, &before, out, br.fillet_chain.as_deref()),
        // (a fillet that fails after fillets of a run that were built on their own leaves the part as they built it)
        (Err(_), Some(before), Some(out)) => {
            if let Some(last) = unbuilt.as_ref().and_then(|c| c.members.last()).filter(|m| !state.result.warnings.iter().any(|w| w.feature == m.id && w.error.code == CORNER_STEP)) {
                tools_left(state, &last.id, &before.tools, out, unbuilt.as_deref(), None);
            }
        }
        _ => {}
    }
    r
}

/// What [`corner_check`] needs from the body before a fillet: the fillet tool faces standing in it, and the faces of
/// earlier rounds its selection runs onto (an edge it rounds lies on such a round: the end arc of an earlier round that
/// its tangent chain carries on along).
struct Before {
    tools: std::collections::BTreeSet<String>,
    onto: Vec<String>,
    /// The fillet's tool faces are its own business: its selection stops part of the way along a tangent chain where it
    /// would carry on along plain edges (tangent propagation from its picks reaches edges it did not pick, and those that
    /// meet its picks are on no round of another fillet, and its picks are not plain edges and ends of earlier rounds
    /// together: its round ends there, as the user chose), or its picked edges are concave and its `propagate` chain runs on along
    /// the rounds of other fillets (the wall's round rolls along the rim's, as the reference engine builds it).
    own: bool,
}

impl Before {
    /// (`unbuilt`: the run `b` is the body of, with fillets built on their own that it builds again: the tool faces
    /// standing before are those of its base body)
    fn of(b: &Body, unbuilt: Option<&Chain>, state: &RegenState, f: &Feature) -> Before {
        let t = unbuilt.map_or(b, |c| &*c.base);
        let tools = t.face_ids().map(|g| t.face_id_str(g)).filter(|n| tool_face(state, n)).map(|n| super::lip::base_id(&n)).collect();
        let round = |n: &str| ck_topo::body::FaceName::parse(n).is_some_and(|x| x.feature != f.id && matches!(x.role, Role::Blend(_)) && is_fillet(state, &x.feature));
        let picks: Vec<Pick> = super::blends::plain_round_picks(b, state, f).unwrap_or_default().into_iter().map(|(p, _)| p).collect();
        let mut onto = vec![];
        if b.face_ids().any(|g| round(&b.face_id_str(g))) {
            for (a, c, _) in &picks {
                for n in [a, c] {
                    if round(n) && !onto.contains(&super::lip::base_id(n)) {
                        onto.push(super::lip::base_id(n));
                    }
                }
            }
        }
        let edges = |ps: &[Pick]| -> std::collections::BTreeSet<EdgeId> { ps.iter().filter_map(|(a, c, at)| ck_ops::blend::build::find_edge(b, a, c, *at)).collect() };
        let on_round = |e: EdgeId| b.edge_faces(e).into_iter().any(|g| round(&b.face_id_str(g)));
        let added: Vec<EdgeId> = if picks.is_empty() { vec![] } else { edges(&super::blends::propagate_tangent(b, picks.clone())).difference(&edges(&picks)).copied().collect() };
        // (the edges it would carry on along next: those of `added` that meet a picked edge)
        let picked = edges(&picks);
        let ends: std::collections::BTreeSet<_> = picked.iter().flat_map(|&e| [b.edge(e).v0, b.edge(e).v1]).collect();
        let next: Vec<EdgeId> = added.iter().copied().filter(|&e| ends.contains(&b.edge(e).v0) || ends.contains(&b.edge(e).v1)).collect();
        // (not a selection that runs from plain edges on to the ends of earlier rounds, as a tangent chain picked after
        // them does: where it stops is the corner it meets them at)
        let mixed = picked.iter().any(|&e| on_round(e)) && picked.iter().any(|&e| !on_round(e));
        let open_end = !mixed && !next.is_empty() && !next.iter().any(|&e| on_round(e));
        let seeds = super::blends::plain_round_seeds(b, f).unwrap_or(0).min(picks.len());
        let seed_edges: Vec<EdgeId> = edges(&picks[..seeds]).into_iter().collect();
        let rolls = seeds < picks.len()
            && !seed_edges.is_empty()
            && kinds(b, &seed_edges) == Some((0, seed_edges.len()))
            && picks[seeds..].iter().any(|(a, c, _)| round(a) || round(c));
        Before { tools, onto, own: open_end || rolls }
    }
}

fn is_fillet(state: &RegenState, id: &str) -> bool {
    state.part.features.iter().any(|g| g.id == id && g.raw.get("type").and_then(|t| t.as_str()) == Some("fillet"))
}

/// A face named as a fillet's tool: its cap (`G3.C1`) or one of the straight sides of its section (`G3.S.l1`). The tool's
/// round becomes the fillet's face (`B<k>`); the rest of the tool is meant to fill or cut away where the round ends. (The
/// caps of a fillet that starts or ends part of the way along its edge, `startOffset` / `endOffset`, are the flat ends of
/// its round: they are meant to stay.)
fn tool_face(state: &RegenState, name: &str) -> bool {
    let Some(n) = ck_topo::body::FaceName::parse(name) else { return false };
    let leg = |s: &str| s.split('~').next().and_then(|s| s.strip_prefix('l')).is_some_and(|k| !k.is_empty() && k.bytes().all(|c| c.is_ascii_digit()));
    let Some(g) = state.part.features.iter().find(|g| g.id == n.feature && g.raw.get("type").and_then(|t| t.as_str()) == Some("fillet")) else { return false };
    let set = |k: &str| g.raw.get(k).is_some_and(|v| !matches!(v, Json::Null) && v.as_f64() != Some(0.0));
    match &n.role {
        Role::Cap(_) => !["startOffset", "start_offset", "endOffset", "end_offset"].iter().any(|k| set(k)),
        Role::Side(s) => leg(s),
        _ => false,
    }
}

/// `filletCornerStep` where the fillet `f` that just ran does not finish its corner cleanly: a face of a fillet's tool is
/// left standing that was not there before it (the tool's cap or side, where the round should have ended on, or rolled
/// along, the faces there), or its round meets an earlier round its selection runs onto in a crease instead of rolling
/// along it (a later round larger than the earlier one, where the chain carries on along the earlier round's end). Said
/// once: not where the fillet already has `filletCornerStep`.
fn corner_check(state: &mut RegenState, f: &Feature, before: &Before, out: &Body, run: Option<&Chain>) {
    let families: std::collections::BTreeSet<String> = out.face_ids().map(|g| super::lip::base_id(&out.face_id_str(g))).collect();
    // an earlier fillet's warning of tool faces that are gone now (a later fillet of the run built its corner again, or
    // rounded over them) no longer holds
    state.result.warnings.retain(|w| {
        let Some((_, Json::Arr(faces))) = w.error.params.iter().find(|(k, _)| k == TOOL_FACES) else { return true };
        w.error.code != CORNER_STEP || faces.iter().any(|n| n.as_str().is_some_and(|n| families.contains(n)))
    });
    if state.result.warnings.iter().any(|w| w.feature == f.id && w.error.code == CORNER_STEP) || tools_left(state, &f.id, &before.tools, out, run, before.own.then_some(f.id.as_str())) {
        return;
    }
    if let Some(r) = crease(f, before, out) {
        let e = FeatureError::new(CORNER_STEP).with("detail", Json::Str(format!("this round meets the earlier round {r}, which its edges carry on along, in a crease instead of rolling along it: the corner is not smooth")));
        state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: e });
    }
}

/// `filletCornerStep` on `id` for the fillet tool faces standing in `out` that were not standing before (`tools`, as
/// families) and no other warning names: whether it was given. Not the faces of a fillet that meets no other fillet (one
/// fillet's own business, as before), of a fillet of the run `run` whose corners with the run's other fillets are all
/// rolled as the reference engine rolls them ([`rolled_as_reference`]: the intended part), nor those of `own`, a fillet
/// whose tool faces are its own business (see `Before::own`).
fn tools_left(state: &mut RegenState, id: &str, tools: &std::collections::BTreeSet<String>, out: &Body, run: Option<&Chain>, own: Option<&str>) -> bool {
    let named = |n: &str| {
        state.result.warnings.iter().any(|w| w.error.code == CORNER_STEP && w.error.params.iter().any(|(k, v)| k == TOOL_FACES && matches!(v, Json::Arr(a) if a.iter().any(|x| x.as_str() == Some(n)))))
    };
    // a tool face counts where its fillet meets another fillet (their faces share an edge): where separate fillets come
    // together. A fillet that meets no other is that one feature's business, as on main.
    let feat = |g| ck_topo::body::FaceName::parse(&out.face_id_str(g)).map(|x| x.feature).filter(|x| is_fillet(state, x));
    let mut meeting = std::collections::BTreeSet::new();
    for e in out.edge_ids() {
        let fs: Vec<String> = out.edge_faces(e).into_iter().filter_map(feat).collect();
        if fs.iter().any(|x| x != &fs[0]) {
            meeting.extend(fs);
        }
    }
    let mut standing: Vec<String> = out
        .face_ids()
        .filter(|&g| tool_face(state, &out.face_id_str(g)) && feat(g).is_some_and(|x| meeting.contains(&x) && own != Some(x.as_str()) && !run.is_some_and(|c| rolled_only(c, &x))))
        .map(|g| super::lip::base_id(&out.face_id_str(g))).filter(|n| !tools.contains(n) && !named(n)).collect();
    standing.sort();
    standing.dedup();
    if standing.is_empty() {
        return false;
    }
    let e = FeatureError::new(CORNER_STEP)
        .with("detail", Json::Str(format!("a face of a fillet's tool is left standing ({}): the round does not end cleanly at this corner, and the corner may differ from one fillet of all its edges", standing.join(", "))))
        .with(TOOL_FACES, Json::Arr(standing.into_iter().map(Json::Str).collect()));
    state.result.warnings.push(crate::regen::RegenError { feature: id.to_string(), error: e });
    true
}

/// The parameter of a `filletCornerStep` warning that names the tool faces left standing (families, `~k` aside).
const TOOL_FACES: &str = "toolFaces";

/// The earlier round (of `before.onto`) that a round of `f` meets in `out` along an edge where their normals jump by more
/// than half a degree.
fn crease(f: &Feature, before: &Before, out: &Body) -> Option<String> {
    if before.onto.is_empty() {
        return None;
    }
    let own = |n: &str| ck_topo::body::FaceName::parse(n).is_some_and(|x| x.feature == f.id && matches!(x.role, Role::Blend(_)));
    for e in out.edge_ids() {
        let fs = out.edge_faces(e);
        let [g, h] = fs[..] else { continue };
        let (gn, hn) = (out.face_id_str(g), out.face_id_str(h));
        let other = if own(&gn) && before.onto.contains(&super::lip::base_id(&hn)) {
            hn
        } else if own(&hn) && before.onto.contains(&super::lip::base_id(&gn)) {
            gn
        } else {
            continue;
        };
        let ed = out.edge(e);
        let worst = [0.25, 0.5, 0.75].iter().fold(0.0f64, |w, t| {
            let p = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * t);
            let n: Vec<ck_geom::Vec3> = [g, h]
                .iter()
                .map(|&x| {
                    let (u, v) = out.face(x).surface.closest_param(p);
                    out.outward_normal(x, u, v).normalize()
                })
                .collect();
            w.max(n[0].dot(n[1]).clamp(-1.0, 1.0).acos().to_degrees())
        });
        if worst > 0.5 {
            return Some(super::lip::base_id(&other));
        }
    }
    None
}

fn run(br: &mut Brep, state: &mut RegenState, f: &Feature, plain: impl Fn(&mut Brep, &mut RegenState, &Feature) -> Result<(), FeatureError>) -> Result<(), FeatureError> {
    let chain = br.fillet_chain.take();
    br.fillet_pending = None;
    let lens = br.body.as_ref().map(|b| b.lens());
    let chain = chain.filter(|c| Some(c.out) == lens);
    // picks whose edge an earlier fillet of the run rounded already (with `propagate` its tangent chain ran through the end
    // of a round onto the corner's other edges, at this radius): they are left out, as one feature of them all would round
    // them once; a fillet with nothing else to round changes nothing
    let reduced = chain.as_ref().zip(br.body.as_ref()).and_then(|(c, b)| without_taken(b, state, c, f)).map(|r| r.0);
    if let (Some(c), Some(None)) = (chain.as_ref(), reduced.as_ref()) {
        let mut members = c.members.clone();
        members.push(Member { id: f.id.clone(), picks: vec![], group: 0 });
        let mut unbuilt = c.unbuilt;
        if unbuilt && !c.ended && last_of_run(state, f) {
            settle(br, state, c)?;
            unbuilt = false;
        }
        br.fillet_pending = Some(Pending { base: c.base.clone(), base_faults: Some(c.base_faults), members, unbuilt, work: c.work, ended: c.ended });
        return Ok(());
    }
    let f: &Feature = match &reduced {
        Some(Some(g)) => g,
        _ => f,
    };
    let plain = |br: &mut Brep, state: &mut RegenState| plain(br, state, f);
    // (a run that ended as built is kept only to know what it rounded, see above, and whether this fillet meets its rounds
    // at a corner: built on them it may differ from one fillet of them all, and says so)
    if let Some(c) = chain.as_ref().filter(|c| c.ended) {
        let own = br.body.as_ref().and_then(|b| Some(without_run_continuations(super::blends::plain_round_picks(b, state, f)?, super::blends::plain_round_seeds(b, f)?, &c.members)));
        let meets = own.and_then(|own| map_onto(&c.base, &c.members, &own)).is_some_and(|mapped| {
            let mut members = c.members.clone();
            members.push(Member { id: f.id.clone(), picks: mapped, group: 0 });
            meets_corner(&c.base, &members)
        });
        let r = start(br, state, f, &plain);
        if r.is_ok() && meets {
            unmatched_warning(state, &f.id);
        }
        return r;
    }
    if chain.is_none() {
        return start(br, state, f, &plain);
    }
    // the fillet's picks on the body as it is, without the continuations `propagate` added along rounds of the run; and
    // also without the round ends the app's tangent chain stored with them (see [`without_round_ends`]), which are used
    // only where the fillet then completes a corner the run rounds as one fillet with fillets that are in no group yet
    let picks = br.body.as_ref().filter(|b| b.lump_ids().count() == 1).and_then(|b| {
        let own = super::blends::plain_round_picks(b, state, f)?;
        let seeds = super::blends::plain_round_seeds(b, f)?;
        let n = own.len();
        let members = chain.as_ref().map_or(&[][..], |c| &c.members[..]);
        let own = without_run_continuations(own, seeds, members);
        let traced = without_round_ends(b, own.clone(), members);
        Some(((own.len() < n, own), (traced.len() < n, traced)))
    });
    let join = |(dropped, own): &(bool, Vec<(Pick, f64)>), traced: bool| -> (Option<Vec<Member>>, bool) {
        let Some(c) = chain.as_ref() else { return (None, false) };
        let Some(mapped) = map_onto(&c.base, &c.members, own).filter(|m| m.len() + c.members.iter().map(|x| x.picks.len()).sum::<usize>() <= MAX_EDGES) else { return (None, false) };
        let mut members = c.members.clone();
        members.push(Member { id: f.id.clone(), picks: mapped, group: 0 });
        // (without the continuation it left out, this fillet is only the same as built on its own where it completes a
        // corner with a concave edge; a rim that runs on along earlier convex rounds stays as it was built)
        match rounded_together(&c.base, &members).filter(|_| !dropped || completes_step(&c.base, &members)) {
            // (the round ends left out: only fillets in no group yet; a round end of a corner the run rounds as one fillet
            // already is part of a group's build, and the chain stays as it rolled along it; nor where a fillet of the
            // corner rounds an edge of a round from before the run, which one fillet of them would have to round too)
            Some(together) if traced && members.iter().zip(&together).any(|(m, t)| *t && (m.group != 0 || m.picks.iter().any(|((a, b, _), _)| blend_face(a) || blend_face(b)))) => (None, false),
            Some(together) => {
                // the new group: the fillets at the corner and every group one of them was in
                let group = members.iter().map(|m| m.group).max().unwrap_or(0) + 1;
                for (m, t) in members.iter_mut().zip(&together) {
                    if *t {
                        m.group = group;
                    }
                }
                (Some(members), false)
            }
            None if traced => (None, false),
            None if *dropped => {
                let unmatched = meets_unmatched(&c.base, &members);
                (None, unmatched)
            }
            None => (Some(members), false),
        }
    };
    let (own, (joined, unmatched)) = match picks.as_ref().filter(|(own, traced)| traced.1.len() < own.1.len()).map(|(_, traced)| (traced, join(traced, true))) {
        Some((traced, (Some(members), u))) => (Some(traced), (Some(members), u)),
        _ => (picks.as_ref().map(|p| &p.0), picks.as_ref().map_or((None, false), |p| join(&p.0, false))),
    };
    let dropped = own.is_some_and(|o| o.0);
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
    let pending = |members: Vec<Member>, unbuilt: bool, work: u64| Pending { base: c.base.clone(), base_faults: Some(c.base_faults), members, unbuilt, work, ended: false };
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
    let (spans0, warnings0) = (br.spans.len(), state.result.warnings.len());
    let r = plain(br, state);
    if r.is_ok() && closes {
        // a fillet whose own tangent chain ran on along earlier rounds of the run and closed a corner with them: where it
        // gives the run's part on its own (the foot of a boss whose vertical edges an earlier fillet rounded), the run ends
        // here as it was built, with the names each fillet gave its faces, whatever fillet follows; decided now, as the
        // run built again later would rename this fillet's faces. Where it does not, the corner is built as one fillet now,
        // as it is when this fillet is the last of the run, so its names do not depend on what follows (a later fillet that
        // picks an edge its chain took finds it rounded, see [`without_taken`])
        // (built again from the body before this fillet, as at the end of the run; the spans and warnings of the fillet
        // built on its own are set aside meanwhile, as the build again drops the fillet's own warnings of some kinds)
        let own_spans = br.spans.split_off(spans0.min(br.spans.len()));
        let own_warnings = state.result.warnings.split_off(warnings0.min(state.result.warnings.len()));
        let built = std::mem::replace(&mut br.body, input);
        let keep_built = |br: &mut Brep, state: &mut RegenState| {
            br.spans.truncate(spans0);
            br.spans.extend(own_spans.iter().cloned());
            state.result.warnings.truncate(warnings0);
            state.result.warnings.extend(own_warnings.iter().cloned());
        };
        match rebuild(br, state, c, &members, &f.id) {
            Some(out) if built.as_ref().is_some_and(|b| same_part(b, &out)) => {
                br.body = built;
                keep_built(br, state);
                br.fillet_pending = Some(Pending { ended: true, ..pending(members, false, c.work) });
                return r;
            }
            Some(out) => {
                // (the run's spans and warnings are kept)
                br.body = Some(out);
                if run_unmatched(&c.base, &members) {
                    unmatched_warning(state, &f.id);
                }
                br.fillet_pending = Some(pending(members, false, c.work));
                return r;
            }
            None => {
                br.body = built;
                keep_built(br, state);
            }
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
        br.fillet_pending = Some(Pending { base, base_faults: None, members: vec![Member { id: f.id.clone(), picks: own, group: 0 }], unbuilt: false, work: ck_core::budget::work().saturating_sub(w0), ended: false });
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
            if run_unmatched(&c.base, &c.members) {
                unmatched_warning(state, &last.id);
            }
            // (the run's fillets were built on their own meanwhile, and not checked: see [`exec`])
            if !state.result.warnings.iter().any(|w| w.feature == last.id && w.error.code == CORNER_STEP) {
                let tools = c.base.face_ids().map(|g| c.base.face_id_str(g)).filter(|n| tool_face(state, n)).map(|n| super::lip::base_id(&n)).collect();
                tools_left(state, &last.id, &tools, &out, Some(c), None);
            }
            br.body = Some(out);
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
            Some(Rc::new(Chain { base: p.base, base_faults, members: p.members, unbuilt: p.unbuilt, out: out.lens(), work: p.work, ended: p.ended }))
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
    for (pick, r) in picks {
        let (e, pick) = trace(base, pick)?;
        if taken.contains(&e) {
            return None;
        }
        match own.iter().find(|(x, _)| *x == e) {
            Some((_, r0)) if (r0 - r).abs() <= 1e-12 * (1.0 + r.abs()) => continue,
            Some(_) => return None,
            None => {}
        }
        own.push((e, *r));
        out.push((pick, *r));
    }
    Some(out)
}

/// The edge of the run's base body that a pick made on a later body of the run means, with the pick as it names that
/// edge there. Found by its names as always; where those name a piece of a face that a fillet of the run split or trimmed
/// (`F3.S.e2~1`, the app picks on the body as it is), the edge of the base body between faces of the same two families
/// (the `~k` region aside) that the pick point lies on, when there is exactly one: a piece of an edge lies on the edge
/// it was cut from. `None` when there is no such edge or more than one (the pick is not traced; never another edge).
fn trace(base: &Body, (a, b, at): &Pick) -> Option<(EdgeId, Pick)> {
    if let Some(e) = ck_ops::blend::build::find_edge(base, a, b, *at) {
        return Some((e, (a.clone(), b.clone(), *at)));
    }
    let (fa, fb) = (super::lip::base_id(a), super::lip::base_id(b));
    let tol = 1e-6 * (1.0 + at.len());
    let mut on = base.edge_ids().filter(|&e| {
        let fs = base.edge_faces(e);
        let ed = base.edge(e);
        fs.len() == 2
            && {
                let (x, y) = (super::lip::base_id(&base.face_id_str(fs[0])), super::lip::base_id(&base.face_id_str(fs[1])));
                (x == fa && y == fb) || (x == fb && y == fa)
            }
            && ck_ops::boolean::imprint::dist_in_range(&ed.curve, (ed.t0, ed.t1), *at).1 <= tol
    });
    let e = on.next()?;
    if on.next().is_some() {
        return None;
    }
    let fs = base.edge_faces(e);
    let (x, y) = (base.face_id_str(fs[0]), base.face_id_str(fs[1]));
    let pick = if super::lip::base_id(&x) == fa { (x, y, *at) } else { (y, x, *at) };
    // (named so, the pick finds that edge on the base body, as the run built again finds it)
    (ck_ops::blend::build::find_edge(base, &pick.0, &pick.1, *at) == Some(e)).then_some((e, pick))
}

/// The fillet `f` without its picks whose edges the run `c` rounded already at the pick's radius, when it has such picks
/// (that do not resolve on `body`, the body the run left, and are edges of the run's base body that a member rounded):
/// `Some(None)` when every pick is such an edge. `None` when it has none, or a pick resolves neither on `body` nor as such
/// an edge (the fillet then fails as before, `missingEdge`).
fn without_taken(body: &Body, state: &RegenState, c: &Chain, f: &Feature) -> Option<(Option<Feature>, Vec<(EdgeId, f64)>)> {
    let super::FeatureKind::Fillet { edges, .. } = &f.kind else { return None };
    // (only a plain fillet: one with a variable radius, two distances, another profile, a smooth corner, offsets or a
    // setback is no fillet one feature of the run builds, and keeps `missingEdge`)
    if !plain_fillet(&f.raw) || super::blends::select_edges_in(body, edges).is_ok() {
        return None;
    }
    let raw = f.raw.get("edges").and_then(|a| a.as_arr()).filter(|a| a.len() == edges.len())?;
    let r = state.size(f, "radius", 0.0).ok()?;
    let mut taken: Vec<(EdgeId, f64)> = vec![];
    for m in &c.members {
        for ((a, b, at), r) in &m.picks {
            taken.push((ck_ops::blend::build::find_edge(&c.base, a, b, *at)?, *r));
        }
    }
    let (mut keep, mut gone) = (vec![], vec![]);
    for (e, j) in edges.iter().zip(raw) {
        if super::blends::select_edges_in(body, std::slice::from_ref(e)).is_ok() {
            keep.push(j.clone());
            continue;
        }
        let radius = j.get("radius").map_or(r, |x| crate::expr::eval_field(Some(x), &state.vars, f64::NAN).unwrap_or(f64::NAN));
        let on_base = super::blends::with_collinear_run(&c.base, super::blends::select_edges_in(&c.base, std::slice::from_ref(e)).ok()?);
        for (a, b, at) in on_base {
            let x = ck_ops::blend::build::find_edge(&c.base, &a, &b, at)?;
            if !taken.iter().any(|(t, tr)| *t == x && (tr - radius).abs() <= 1e-9 * (1.0 + radius.abs())) {
                return None;
            }
            gone.push((x, radius));
        }
    }
    if keep.len() == edges.len() {
        return None;
    }
    if keep.is_empty() {
        return Some((None, gone));
    }
    let mut raw = f.raw.clone();
    raw.set("edges", Json::Arr(keep));
    Some((Some(Feature::from_json(&raw)), gone))
}

/// Is every corner of the edges `gone` (edges of the run's base body that members of the run `c` rounded, with their radii)
/// rounded as one fillet would round it: the members with an edge there one member, or one group (with the groups
/// `pending`, the run this fillet left, has, when it goes on from the same base body); and where a round of a fillet before
/// the run ends there (the earlier fillet's round that the chain ran on along), a corner whose edges are all convex or all
/// concave, the earlier round of the same radius: the chain then rolls round it as one fillet of them all does. A convex
/// and a concave edge there (a wall's round rolled along a rim's round), or another radius, may differ from one fillet.
fn as_one(state: &RegenState, c: &Chain, pending: Option<&Pending>, gone: &[(EdgeId, f64)]) -> bool {
    let base = &c.base;
    let members = match pending.filter(|p| Rc::ptr_eq(&p.base, &c.base)) {
        Some(p) => &p.members[..],
        None => &c.members[..],
    };
    let edges: Vec<Vec<EdgeId>> = members.iter().map(|m| m.picks.iter().filter_map(|((a, b, at), _)| ck_ops::blend::build::find_edge(base, a, b, *at)).collect()).collect();
    let owner = |e: EdgeId| edges.iter().position(|es| es.contains(&e));
    let fillets: Vec<&str> = state.part.features.iter().filter(|g| g.raw.get("type").and_then(|t| t.as_str()) == Some("fillet")).map(|g| g.id.as_str()).collect();
    gone.iter().all(|&(e, r)| {
        [base.edge(e).v0, base.edge(e).v1].into_iter().all(|v| {
            let at_v: Vec<EdgeId> = base.edge_ids().filter(|&x| base.edge(x).v0 == v || base.edge(x).v1 == v).collect();
            let owners: Vec<usize> = at_v.iter().filter_map(|&x| owner(x)).collect();
            let one = owners.iter().all(|&o| o == owners[0]) || owners.iter().all(|&o| members[o].group != 0 && members[o].group == members[owners[0]].group);
            let mut faces: Vec<_> = at_v.iter().flat_map(|&x| base.edge_faces(x)).collect();
            faces.sort();
            faces.dedup();
            let earlier: Vec<_> = faces
                .into_iter()
                .filter(|&g| {
                    let id = base.face(g).name.feature.as_str();
                    fillets.contains(&id) && !members.iter().any(|m| m.id == id)
                })
                .collect();
            let kinds_one = kinds(base, &edges_at(base, v)).is_some_and(|(cv, cc)| cv == 0 || cc == 0);
            let same_radius = earlier.iter().all(|&g| match &base.face(g).surface {
                ck_geom::surface::Surface::Cylinder { r: x, .. } | ck_geom::surface::Surface::Sphere { r: x, .. } | ck_geom::surface::Surface::Torus { minor: x, .. } => (x - r).abs() <= 1e-9 * (1.0 + r.abs()),
                _ => false,
            });
            one && (earlier.is_empty() || (kinds_one && same_radius))
        })
    })
}

/// With `propagate`, a pick's tangent continuation can run on along a round an earlier fillet of the run made (the end
/// arc of a concave round where the picked convex edge meets it). Such an edge is not on the base body, and one fillet of
/// the run's edges from that body builds that corner itself, so it is left out (the fillet's own picks never are).
fn without_run_continuations(own: Vec<(Pick, f64)>, seeds: usize, members: &[Member]) -> Vec<(Pick, f64)> {
    let on_run = |face: &str| members.iter().any(|m| face.strip_prefix(m.id.as_str()).is_some_and(|r| r.starts_with('.')));
    own.into_iter().enumerate().filter(|(i, ((a, b, _), _))| *i < seeds || !(on_run(a) || on_run(b))).map(|(_, p)| p).collect()
}

/// The app stores a fillet's tangent chain with its picks: where a picked edge carries on smoothly along the end arc of
/// an earlier round of the run (the edge between that round and the face the round's edge ended on, and on round the
/// corner to the corner's other edges), that arc is one of the fillet's picks. One fillet of the run's edges from the base
/// body builds that end itself, so such a pick is left out, as [`without_run_continuations`] leaves out the same edge
/// found by `propagate`: an edge of a round of a fillet of the run that tangent propagation from the fillet's other picks
/// reaches on `body`, at the radius of one of those picks that it touches. Any other pick on a face of the run (an edge
/// of a tool face left standing, an arc picked on its own) is kept, and the fillet then does not join the run, as before.
fn without_round_ends(body: &Body, own: Vec<(Pick, f64)>, members: &[Member]) -> Vec<(Pick, f64)> {
    let round = |face: &str| ck_topo::body::FaceName::parse(face).is_some_and(|n| matches!(n.role, Role::Blend(_)) && members.iter().any(|m| m.id == n.feature));
    let on_round = |(a, b, _): &Pick| round(a) || round(b);
    let rest: Vec<(EdgeId, f64)> = own.iter().filter(|(p, _)| !on_round(p)).filter_map(|((a, b, at), r)| Some((ck_ops::blend::build::find_edge(body, a, b, *at)?, *r))).collect();
    if rest.is_empty() || !own.iter().any(|(p, _)| on_round(p)) {
        return own;
    }
    let seeds: Vec<Pick> = own.iter().filter(|(p, _)| !on_round(p)).map(|(p, _)| p.clone()).collect();
    let reach: Vec<EdgeId> = super::blends::propagate_tangent(body, seeds).iter().filter_map(|(a, b, at)| ck_ops::blend::build::find_edge(body, a, b, *at)).collect();
    own.into_iter()
        .filter(|(p, r)| {
            if !on_round(p) {
                return true;
            }
            let Some(e) = ck_ops::blend::build::find_edge(body, &p.0, &p.1, p.2) else { return true };
            let ends = [body.edge(e).v0, body.edge(e).v1];
            let carries = reach.contains(&e)
                && rest.iter().any(|&(x, rx)| (rx - r).abs() <= 1e-12 * (1.0 + r.abs()) && [body.edge(x).v0, body.edge(x).v1].iter().any(|v| ends.contains(v)));
            !carries
        })
        .collect()
}

/// A face a fillet's round made (`<id>.B<k>`).
fn blend_face(name: &str) -> bool {
    ck_topo::body::FaceName::parse(name).is_some_and(|n| matches!(n.role, Role::Blend(_)))
}

/// The edges at a vertex that are creases (convex or concave): a seam, or the edge between two faces that carry on
/// smoothly (where a second extrude stands flush with the first, their coplanar sides), is no edge of the corner.
fn edges_at(b: &Body, v: VertexId) -> Vec<EdgeId> {
    b.edge_ids().filter(|&e| (b.edge(e).v0 == v || b.edge(e).v1 == v) && !b.is_seam(e) && kinds(b, &[e]).is_some()).collect()
}

/// Which members are rounded together now, or `None` when the last member completes no corner. A corner it completes is
/// a vertex of the base body whose every edge the run rounds, or two of its three edges (the third left sharp), some of
/// them by an earlier member, and whose edges are all convex or some convex and some concave (see [`corner_kinds`]): the
/// members with an edge there are rounded together, with every member of a group one of them is in.
fn rounded_together(base: &Body, members: &[Member]) -> Option<Vec<bool>> {
    together_at(base, members, groupable)
}

/// [`rounded_together`] with `corner` saying which vertices are corners the run rounds as one fillet.
fn together_at(base: &Body, members: &[Member], corner_ok: fn(&Body, &[EdgeId], &[Option<usize>]) -> bool) -> Option<Vec<bool>> {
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
            if here.len() >= 3 && corner && owners.iter().any(|o| o.is_some_and(|o| o != last)) && corner_ok(base, &here, &owners) {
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
/// warning). Two of three: both convex with the third convex or concave, or both concave with the third convex (a step's
/// two inside edges, its rim sharp). Not a corner of concave edges only (at a drafted pocket's corner rounds a later floor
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
    // (not two convex edges with the third concave and sharp, where a second extrude stands flush with the first's side:
    // one fillet of the two would give those fillets' faces names that a later fillet of the concave edge, in the order
    // the run keeps as built, would take back, so a later feature would decide them; they stay as built, with a warning)
    matches!((kinds(b, &sharp), kinds(b, &rounded)), (Some((1, 0)), Some((2, 0)) | Some((0, 2))))
}

/// Is the corner as built the intended part, so not one that differs? A corner of one concave edge between two convex
/// ones, all rounded, the concave one after a convex one: the wall's round rolls along the rim's round, which is what
/// the reference engine gives. (A rounded concave and convex pair with the third edge sharp is not: built one after the
/// other it leaves part of a tool standing, and so does our one fillet of the pair, see [`groupable`].)
fn rolled_as_reference(b: &Body, edges: &[EdgeId], owners: &[Option<usize>]) -> bool {
    owners.iter().all(Option::is_some) && kinds(b, edges) == Some((2, 1)) && !walls_first(b, edges, owners)
}

/// Does the member `id` of the run `c` meet the run's other members only at corners rolled as the reference engine rolls
/// them ([`rolled_as_reference`]), and at one at least?
fn rolled_only(c: &Chain, id: &str) -> bool {
    let base = &c.base;
    let edges: Vec<Vec<EdgeId>> = c.members.iter().map(|m| m.picks.iter().filter_map(|((a, b, at), _)| ck_ops::blend::build::find_edge(base, a, b, *at)).collect()).collect();
    let Some(me) = c.members.iter().position(|m| m.id == id) else { return false };
    let owner = |e: EdgeId| edges.iter().position(|es| es.contains(&e));
    let mut any = false;
    for &e in &edges[me] {
        for v in [base.edge(e).v0, base.edge(e).v1] {
            let here = edges_at(base, v);
            let all: Vec<Option<usize>> = here.iter().map(|&x| owner(x)).collect();
            if here.len() < 3 || !all.iter().flatten().any(|&o| o != me) {
                continue;
            }
            if !rolled_as_reference(base, &here, &all) {
                return false;
            }
            any = true;
        }
    }
    any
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

/// Does the last member meet an earlier one at a vertex (all its edges rounded, or two of three), other than a corner whose
/// round rolls along an earlier one by intent ([`rolled_as_reference`])?
fn meets_corner(base: &Body, members: &[Member]) -> bool {
    let edges: Vec<Vec<EdgeId>> = members.iter().map(|m| m.picks.iter().filter_map(|((a, b, at), _)| ck_ops::blend::build::find_edge(base, a, b, *at)).collect()).collect();
    let Some(last) = edges.len().checked_sub(1) else { return false };
    let owner = |e: EdgeId| edges.iter().position(|es| es.contains(&e));
    edges[last].iter().any(|&e| {
        [base.edge(e).v0, base.edge(e).v1].into_iter().any(|v| {
            let here = edges_at(base, v);
            let owners: Vec<Option<usize>> = here.iter().map(|&x| owner(x)).collect();
            let rounded = owners.iter().filter(|o| o.is_some()).count();
            let corner = rounded == here.len() || (here.len() == 3 && rounded == 2);
            here.len() >= 3 && corner && owners.iter().any(|o| o.is_some_and(|o| o != last)) && !rolled_as_reference(base, &here, &owners)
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
            // (a fillet whose edges earlier ones of the run rounded has nothing to build)
            if picks.is_empty() {
                continue;
            }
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
    // the edges `current` picks on the body before it are rounded: one that only the rounds before it made (the curved end
    // of a corner's round) is on no face of the base body, so the run was built without it, and where its corner does not
    // close over it the edge is still there, sharp. (Not judged where `before` has `current` already: its edges are gone.)
    if let Some(f) = state.part.features.iter().find(|g| g.id == current) {
        let own: Vec<Pick> = super::blends::plain_round_picks(before, state, f).unwrap_or_default().into_iter().map(|(p, _)| p).collect();
        if ck_ops::blend::validity::left_sharp(before, &out, &own).is_some() {
            state.result.warnings.truncate(warnings);
            return None;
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
