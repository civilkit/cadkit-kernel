//! Body names and the `newBody` operation (docs/adr/0004-multiple-bodies-in-one-part.md, step 1).
//!
//! * `op: "newBody"` (aliases `new`, `separate`; written as `newBody`) on `extrude`, `revolve`, `loft` and `sweep`:
//!   the result is added as its own lump and is not united with lumps it touches or crosses. Every other
//!   solid-producing feature refuses it with `invalidValue {detail, hint}`.
//! * `body: "<name>"` names the lump(s) a feature creates: a `newBody` feature, a `moveBody` with `copy:true`, and a
//!   `combine` (its result; default: the target's name stays). The name is stored on the lump (`Lump::name`) and
//!   travels with it: after every feature the names of the lumps present before are put back on the lumps that
//!   have the same origin.
//! * A lump's origin is the lowest-numbered feature that owns one of its faces; a face made inside an instance
//!   (`F2.C1@F9.1`) is owned by the feature that made the instance (`F9`). A cut, a fillet or a regen after an
//!   unrelated edit does not change it.
//! * Selector `{ "body": "<name>" }` next to `{face}`, `{feature}`, `{lump}`: every lump with that name.
//!
//! Errors: `bodyNameConflict {name, features}`, `missingReference {name, nearest}`, `ambiguousBody {name,
//! candidates}`, `invalidValue {detail}`.

use crate::regen::{codes, FeatureError};
use ck_json::Json;
use ck_topo::body::{Body, LumpId};

/// Wire values of `op` that mean "its own lump".
pub fn is_new_body_op(s: &str) -> bool {
    matches!(s, "newBody" | "new" | "separate")
}

/// Wire values of `op` that mean "keep only the volume the tool shares with the body".
pub fn is_intersect_op(s: &str) -> bool {
    matches!(s, "intersect" | "common")
}

pub const BODY_NAME_CONFLICT: &str = "bodyNameConflict";
pub const AMBIGUOUS_BODY: &str = "ambiguousBody";

fn invalid(detail: &str) -> FeatureError {
    FeatureError::new(codes::INVALID_VALUE).with("detail", Json::Str(detail.into()))
}

/// The `body` name of a feature: `None` when absent, `invalidValue` when it is not a non-empty string.
pub fn body_name(raw: &Json) -> Result<Option<String>, FeatureError> {
    match raw.get("body") {
        None | Some(Json::Null) => Ok(None),
        Some(Json::Str(s)) if !s.trim().is_empty() => Ok(Some(s.clone())),
        Some(_) => Err(invalid("body is a non-empty name (string)")),
    }
}

/// Feature types that take `op: "newBody"`.
const NEW_BODY_TYPES: &[&str] = &["extrude", "revolve", "loft", "sweep", "sphere", "box", "torus", "pipe", "coil", "boundingSolid", "subd", "surfacePatch"];

/// Feature types that take `op: "intersect"` (every type that takes `newBody` and builds its tool from its own fields;
/// `boundingSolid` is always a new body).
const INTERSECT_TYPES: &[&str] = &["extrude", "revolve", "loft", "sweep", "sphere", "box", "torus", "pipe", "coil", "subd", "surfacePatch"];

/// Up-front checks of a feature's operation and `body` name, before it runs: `newBody` on a feature that does not
/// support it, and a `body` name on an extrude / revolve / loft / sweep that is not `newBody`, are `invalidValue`.
/// Features without `op: newBody` and without `body` pass untouched.
pub fn check_feature(f: &crate::Feature) -> Result<(), FeatureError> {
    let t = f.type_name.as_str();
    if t == "combine" || t == "bodyBoolean" || t == "moveBody" || t == "sweepBody" {
        return Ok(());
    }
    let new_body = f.raw.get("op").and_then(|v| v.as_str()).is_some_and(is_new_body_op);
    if new_body && !NEW_BODY_TYPES.contains(&t) {
        return Err(invalid(&format!("operation newBody is not supported by {t}"))
            .with("hint", Json::Str("newBody is accepted by extrude, revolve, loft and sweep; build the solid with one of them (op newBody), then use combine, moveBody or a pattern".into())));
    }
    let intersect = f.raw.get("op").and_then(|v| v.as_str()).is_some_and(is_intersect_op);
    if intersect && (NEW_BODY_TYPES.contains(&t) || t == "wrap") && !INTERSECT_TYPES.contains(&t) {
        return Err(invalid(&format!("operation intersect is not supported by {t}"))
            .with("hint", Json::Str("intersect is accepted by extrude, revolve, loft, sweep and the solid primitives; build the tool with one of them, or use combine with op intersect".into())));
    }
    if NEW_BODY_TYPES.contains(&t) && f.raw.get("body").is_some_and(|b| !matches!(b, Json::Null)) {
        body_name(&f.raw)?;
        if !new_body {
            return Err(invalid("body names the lump a feature creates and needs op newBody")
                .with("hint", Json::Str("set op to newBody, or remove body".into())));
        }
    }
    Ok(())
}

fn rank(id: &str) -> (u64, &str) {
    // the first digit run, read straight out of the bytes: `origin` asks for this once per face of
    // a body on every feature (`named` + `restore`), so it must not collect or validate a String
    let b = id.as_bytes();
    let Some(s) = b.iter().position(u8::is_ascii_digit) else { return (u64::MAX, id) };
    let mut n: u64 = 0;
    for &c in &b[s..] {
        if !c.is_ascii_digit() {
            break;
        }
        // saturating: a run too long for u64 is the same u64::MAX the old `parse().unwrap_or` gave
        n = n.saturating_mul(10).saturating_add(u64::from(c - b'0'));
    }
    (n, id)
}

/// Feature that owns a face for the origin rule: the feature that made the outermost instance, else the face's own.
fn face_owner(name: &ck_topo::body::FaceName) -> &str {
    match name.suffix.rsplit('@').next().filter(|s| !s.is_empty()) {
        Some(last) => last.split('.').next().unwrap_or(last),
        None => name.feature.as_str(),
    }
}

/// Origin feature of a lump (see the module doc).
pub fn origin(b: &Body, l: LumpId) -> Option<&str> {
    ck_topo::mass::lump_faces(b, l).into_iter().map(|f| face_owner(&b.face(f).name)).min_by(|x, y| rank(x).cmp(&rank(y)))
}

/// Does the body carry any lump name?
pub fn any_named(b: &Body) -> bool {
    b.lump_ids().any(|l| b.lump(l).name.is_some())
}

/// A named lump as it was before a feature: its origin, its name, and (only when another named lump shares the
/// origin, e.g. the two halves of a `split`) the names of its faces, which tell the halves apart afterwards.
pub struct Prior {
    pub origin: String,
    pub name: String,
    faces: Vec<ck_topo::body::FaceName>,
}

/// The named lumps of `b`.
pub fn named(b: &Body) -> Vec<Prior> {
    // the name is asked for first: `origin` walks the lump's faces, and a body is mostly lumps
    // nobody named
    if !any_named(b) {
        return vec![];
    }
    let mut out: Vec<Prior> = vec![];
    let mut lumps: Vec<LumpId> = vec![];
    for l in b.lump_ids() {
        let Some(name) = b.lump(l).name.clone() else { continue };
        let Some(o) = origin(b, l) else { continue };
        out.push(Prior { origin: o.to_string(), name, faces: vec![] });
        lumps.push(l);
    }
    for i in 0..out.len() {
        if out.iter().filter(|p| p.origin == out[i].origin).count() > 1 {
            out[i].faces = ck_topo::mass::lump_faces(b, lumps[i]).into_iter().map(|f| b.face(f).name.clone()).collect();
        }
    }
    out
}

/// Name every live lump of `b` whose origin is `feature` and that has no name yet.
pub fn stamp_origin(b: &mut Body, feature: &str, name: &str) {
    let ls: Vec<LumpId> = b.lump_ids().collect();
    for l in ls {
        if b.lump(l).name.is_none() && origin(b, l) == Some(feature) {
            b.lumps[l.idx()].name = Some(name.to_string());
        }
    }
}

/// Put the names of `prior` back on the lumps of `b` that have the same origin and no name; a name is given
/// to the lumps of one origin only (all the pieces of that body). Lumps that share an origin (the halves of a `split`) take the name of the prior lump whose
/// faces they have most in common; a lump that shares no face with any of them stays unnamed. `pieces_keep_name` false
/// (a part written before [`crate::BODY_RULES`]): a name goes to one lump only, the other pieces of a cut stay unnamed.
pub fn restore(b: &mut Body, prior: &[Prior], pieces_keep_name: bool) {
    if prior.is_empty() {
        return;
    }
    // owned: the names a lump already carries are borrowed from `b`, which the loop then writes to
    let mut taken: std::collections::HashSet<String> = b.lump_ids().filter_map(|l| b.lump(l).name.clone()).collect();
    let ls: Vec<LumpId> = b.lump_ids().collect();
    // (shared faces, lump, prior) for the origins with several names
    let mut ambiguous: Vec<(usize, LumpId, usize)> = vec![];
    for l in ls {
        if b.lump(l).name.is_some() {
            continue;
        }
        let Some(o) = origin(b, l) else { continue };
        let mut cands: Vec<usize> = (0..prior.len()).filter(|&i| prior[i].origin == o).collect();
        // several lumps of one origin that all had the same name (the pieces of a body an earlier cut split) are one body:
        // no halves to tell apart, the name is given as for one prior lump
        if cands.len() > 1 && cands.iter().all(|&i| prior[i].name == prior[cands[0]].name) {
            cands.truncate(1);
        }
        match cands.as_slice() {
            [] => {}
            &[i] => {
                // a name already given goes to this lump too when every lump that has it grew from an origin that had
                // the name before: the pieces a cut or a hole cut the body into, and the lumps of a several-lump body,
                // are still that body (a body is the set of lumps with its name, and a later feature by the name must
                // reach every piece); a name the feature gave another body stays that body's alone
                let name = prior[i].name.as_str();
                let had = |x: LumpId| origin(b, x).is_some_and(|ox| prior.iter().any(|p| p.name == name && p.origin == ox));
                let same_body = || b.lump_ids().filter(|&x| x != l && b.lump(x).name.as_deref() == Some(name)).all(had);
                if !taken.contains(&prior[i].name) || (pieces_keep_name && same_body()) {
                    taken.insert(prior[i].name.clone());
                    b.lumps[l.idx()].name = Some(prior[i].name.clone());
                }
            }
            _ => {
                let names: std::collections::HashSet<ck_topo::body::FaceName> = ck_topo::mass::lump_faces(b, l).into_iter().map(|f| b.face(f).name.clone()).collect();
                for i in cands {
                    let shared = prior[i].faces.iter().filter(|f| names.contains(*f)).count();
                    if shared > 0 {
                        ambiguous.push((shared, l, i));
                    }
                }
            }
        }
    }
    // best match first; a lump and a name are used once
    ambiguous.sort_by(|x, y| y.0.cmp(&x.0));
    for (_, l, i) in ambiguous {
        if b.lump(l).name.is_none() && !taken.contains(&prior[i].name) {
            taken.insert(prior[i].name.clone());
            b.lumps[l.idx()].name = Some(prior[i].name.clone());
        }
    }
}

/// `bodyNameConflict` when a live lump (not in `except`) already carries `name`. `feature` is the feature that
/// wants the name; `features` in the error lists the feature that made the existing lump, then this one.
pub fn check_free(b: Option<&Body>, name: &str, feature: &str, except: &[LumpId]) -> Result<(), FeatureError> {
    let Some(b) = b else { return Ok(()) };
    for l in b.lump_ids() {
        if except.contains(&l) || b.lump(l).name.as_deref() != Some(name) {
            continue;
        }
        let mut fs = vec![];
        if let Some(o) = origin(b, l) {
            fs.push(Json::Str(o.to_string()));
        }
        fs.push(Json::Str(feature.to_string()));
        return Err(FeatureError::new(BODY_NAME_CONFLICT).with("name", Json::Str(name.into())).with("features", Json::Arr(fs)));
    }
    Ok(())
}

fn edit_distance(a: &str, b: &str) -> usize {
    let (a, b): (Vec<char>, Vec<char>) = (a.to_lowercase().chars().collect(), b.to_lowercase().chars().collect());
    let mut prev: Vec<usize> = (0..=b.len()).collect();
    for i in 1..=a.len() {
        let mut cur = vec![i];
        for j in 1..=b.len() {
            let sub = prev[j - 1] + usize::from(a[i - 1] != b[j - 1]);
            cur.push(sub.min(prev[j] + 1).min(cur[j - 1] + 1));
        }
        prev = cur;
    }
    prev[b.len()]
}

/// Names of the live lumps, nearest to `name` first (at most three), distinct.
pub fn nearest(b: Option<&Body>, name: &str) -> Vec<String> {
    let mut v: Vec<String> = vec![];
    if let Some(b) = b {
        for l in b.lump_ids() {
            if let Some(n) = &b.lump(l).name {
                if !v.contains(n) {
                    v.push(n.clone());
                }
            }
        }
    }
    v.sort_by_key(|n| (edit_distance(n, name), n.clone()));
    v.truncate(3);
    v
}

/// Every live lump named `name`; none: `missingReference {name, nearest}`.
pub fn lumps_named(b: Option<&Body>, name: &str) -> Result<Vec<LumpId>, FeatureError> {
    let hit: Vec<LumpId> = b.map(|b| b.lump_ids().filter(|&l| b.lump(l).name.as_deref() == Some(name)).collect()).unwrap_or_default();
    if hit.is_empty() {
        return Err(FeatureError::new(codes::MISSING_REFERENCE)
            .with("name", Json::Str(name.into()))
            .with("nearest", Json::Arr(nearest(b, name).into_iter().map(Json::Str).collect())));
    }
    Ok(hit)
}

/// [`lumps_named`], and for a name no lump carries, the lumps that a body of that name became when a union consumed it
/// (`absorbed`: (name, origin feature) pairs, latest last; see `combine.rs`; the lumps holding a face that feature made):
/// a document written while such a tool kept its own name still selects it. The error is the one of [`lumps_named`] when that finds nothing either.
pub fn lumps_named_or_absorbed(b: Option<&Body>, absorbed: &[(String, String)], name: &str) -> Result<Vec<LumpId>, FeatureError> {
    let e = match lumps_named(b, name) {
        Ok(v) => return Ok(v),
        Err(e) => e,
    };
    if let Some(b) = b {
        for (n, o) in absorbed.iter().rev() {
            if n != name {
                continue;
            }
            // a lump that still holds a face the tool's feature made (its origin may have moved to an earlier feature
            // whose faces it took on since, e.g. intersected with an older body)
            let hit: Vec<LumpId> = b.lump_ids().filter(|&l| ck_topo::mass::lump_faces(b, l).into_iter().any(|f| face_owner(&b.face(f).name) == o.as_str())).collect();
            if !hit.is_empty() {
                return Ok(hit);
            }
        }
    }
    Err(e)
}

/// Under the rules before pieces ([`restore`] with `pieces_keep_name` false), a cut that split a named body gave the name to
/// one piece, whichever came first, and left the others unnamed. When an unnamed lump of the same origin as one of `named`
/// is larger than it, the name may sit on a chip of the body and not on the body: the named lumps and those larger unnamed
/// ones (the candidates of an [`ambiguous`] refusal), else `None`.
pub fn name_on_a_smaller_piece(b: &Body, named: &[LumpId]) -> Option<Vec<LumpId>> {
    let vol = |l: LumpId| ck_topo::mass::signed_volume(b, &ck_topo::mass::lump_faces(b, l)).abs();
    let mut out: Vec<LumpId> = vec![];
    for &l in named {
        let Some(o) = origin(b, l) else { continue };
        let v = vol(l);
        for x in b.lump_ids() {
            if x != l && b.lump(x).name.is_none() && origin(b, x) == Some(o) && vol(x) > v * (1.0 + 1e-9) && !out.contains(&x) {
                out.push(x);
            }
        }
    }
    if out.is_empty() {
        return None;
    }
    let mut c = named.to_vec();
    c.extend(out);
    Some(c)
}

/// `ambiguousBody {name, candidates}` for a name that must select one lump but selects several. Each candidate is
/// `{lump, face}` (wire lump index, one face id of it).
pub fn ambiguous(b: &Body, name: &str, lumps: &[LumpId]) -> FeatureError {
    let c = lumps
        .iter()
        .map(|&l| {
            let face = ck_topo::mass::lump_faces(b, l).first().map(|&f| b.face_id_str(f)).unwrap_or_default();
            Json::Obj(vec![("lump".into(), Json::Num(b.lump_index(l) as f64)), ("face".into(), Json::Str(face))])
        })
        .collect();
    FeatureError::new(AMBIGUOUS_BODY).with("name", Json::Str(name.into())).with("candidates", Json::Arr(c))
}
