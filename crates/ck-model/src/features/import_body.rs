//! `importBody`: the solid of a native part file held by the part, read again on every regeneration. It is what an
//! editable import of a SolidWorks part ends with when only the first features of the file's history can be rebuilt:
//! the rebuilt features come first, then this feature puts the file's own body in place of theirs (`replace`), so the
//! final body is exactly the plain import and the features before it stay editable.
//!
//! ```text
//! {"type":"importBody","id":"F9","name":"Imported remainder","format":"sldprt","blob":"<sha-256 hex>","replace":true,
//!  "from":{"id":7,"name":"Loft1","kind":"Loft"},"reason":"feature type Loft","steps":[{"id":7,"name":"Loft1","kind":"Loft"}]}
//! ```
//!
//! * `format`: `sldprt` (a SolidWorks part file, read with `ck-sldprt` as the `importSldprt` request reads it), `xt` (a
//!   bare Parasolid `.x_t` / `.x_b` file, read as the `importXt` request reads it) or `f3d`
//!   (the ASM history blob, `.smbh`, of a Fusion 360 design, read with `ck-asm` at the history state `state`: the design's
//!   stored bodies right after that operation, which a Fusion import puts in place of a timeline item it cannot rebuild,
//!   so the items after it build on the file's own geometry). A missing or other value is `importBodyInvalid`.
//! * `state`: `f3d` (required): the number of the history state (a timeline item's result number), a positive integer.
//!   `sldprt` (optional): one of the solids the file keeps for the features of its last rebuild, as the number of changes
//!   back from its final solid (0 = that solid, the same as without `state`).
//! * `base` (`sldprt` with `state`): the state before the step: the feature is then that one step of the history, applied
//!   to the body so far, see `import_state.rs` (`basis`, `names`; error `keptStepNotFollowed`, warning `keptStepFollowed`).
//! * `blob`: a key into the part's top-level `blobs` table, as for `importStep`. The entry is the file as base64 text and
//!   the key the SHA-256 of that text (`import_step::blob_key`); the key is checked against the text on every run, so a
//!   cached state can never belong to other data than its key says. The regen cache keys the feature by its JSON, so the
//!   file adds only its key.
//! * `replace: true`: the bodies so far (solid lumps and surface bodies) are removed first, then the file's body joins.
//!   Without it the file's solids join beside the bodies so far, as `importStep` does.
//! * `regions`: a list of region numbers (from 1, the `<solid>` of the face names): only those bodies of the file join,
//!   each of which must have come in as a solid (a foreign body brought into the part in the middle of its history: the
//!   file's other bodies are built by the features before it). Mostly without `replace`.
//! * `body`: names of the solids (`<body>`, `<body> 2`, ...), as `importStep`.
//! * `from`, `reason`, `steps`: what the remainder stands for (the first step of the file's history that was not rebuilt,
//!   why, and every step from there on). Not read by the regeneration; for the feature tree.
//! * Faces are named `<id>.I<solid>F<n>` (solid = the region's place in the file, n = the face's place in it, both from
//!   1), the same on every run, so features added after the remainder can reference them.
//! * The body is the one the `importSldprt` request gives: edges get the file's tolerance, nothing else is changed; a
//!   region whose faces do not make a valid solid becomes the surface body `<id>.P<k>` and the feature carries the
//!   warning `importBodyParts` (same params as `importStepParts`).
//! * Error: `importBodyInvalid {detail, reason?}` (no or bad data, the key does not match, the file cannot be read).

use super::{extrude::Combine, import_step, Brep};
use crate::regen::{FeatureError, RegenState};
use crate::Feature;
use ck_json::Json;
use ck_topo::body::{Body, FaceName};

pub const IMPORT_BODY_INVALID: &str = "importBodyInvalid";
/// The warning of an import with regions that are not valid solids.
pub const IMPORT_BODY_PARTS: &str = "importBodyParts";

fn invalid(detail: impl Into<String>) -> FeatureError {
    FeatureError::new(IMPORT_BODY_INVALID).with("detail", Json::Str(detail.into())).with(
        "hint",
        Json::Str("give the feature `format: \"sldprt\"` (or `\"xt\"`) and a `blob` key that names the part file, as base64 text, in the part's `blobs` table (the key is the SHA-256 of the text)".into()),
    )
}

/// The base64 text of the file the feature names, checked against its key.
fn data<'a>(state: &'a RegenState, f: &'a Feature) -> Result<&'a str, FeatureError> {
    let key = match f.raw.get("blob") {
        Some(Json::Str(k)) => k,
        Some(_) => return Err(invalid("`blob` must be a string (the key of an entry of the part's `blobs`)")),
        None => return Err(invalid("no data: the feature has no `blob`")),
    };
    let text = state
        .part
        .raw
        .get("blobs")
        .and_then(|b| b.get(key))
        .ok_or_else(|| invalid(format!("the part has no blob `{key}` in its `blobs` table")))?
        .as_str()
        .ok_or_else(|| invalid(format!("blob `{key}` is not text")))?;
    if import_step::blob_key(text) != key.to_ascii_lowercase() {
        return Err(invalid(format!("blob `{key}` does not match its key: the key must be the SHA-256 of the text")));
    }
    Ok(text)
}

/// What the reader gives for a part file, sorted as the `importSldprt` request sorts it: the solid body, the surface
/// bodies (`(<prefix>.P<k>, body)`) and what became of each region.
pub struct Sorted {
    pub solid: Body,
    pub surfaces: Vec<(String, Body)>,
    pub parts: Vec<ck_heal::honest::Part>,
    /// What the import wants kept with the body, as JSON text (`meshToSolid`: the conversion report); `None` for the
    /// others. Saved after the parts, and only when present, so saved results of the other imports read as before.
    pub note: Option<String>,
}

/// The largest tolerance (mm) a part file may declare and still have its region read as a solid at that tolerance
/// (the default cap is `ck_check::DEFAULT_TOL_CAP`, and the declining stage of `ck_heal::honest::sort` uses 0.05 mm).
/// A policy value, not derived from the geometry: the project owner may change it. A declared figure above it is
/// judged at this cap, which a part that needs more does not pass, so it stays a surface body.
pub const DECLARED_TOL_LIMIT_MM: f64 = 0.1;

/// Sort the body of a part file (`ck_sldprt::import_sldprt`): edges that follow their faces only to the file's accuracy
/// get a tolerance (as a STEP import does), nothing else changes; a region whose faces make a valid solid joins the
/// solid body, any other is a surface body `<prefix>.P<k>`. With `rename`, faces are first named `<rename>.I<k>F<n>`.
pub fn sort_sldprt(body: Body, parts: &[ck_sldprt::build::PartRead], prefix: &str, rename: Option<&str>) -> Sorted {
    sort_sldprt_named(body, parts, &[], prefix, rename)
}

/// [`sort_sldprt`] with the names the file gives its bodies (`names[k]` for `parts[k]`, see
/// `ck_sldprt::SldprtImport::part_names`): a named part is listed under its name instead of `body <k> (#<id>)`, and the
/// body it becomes in the solid carries the name (a name met twice gets a number, as the bodies of a STEP file do).
pub fn sort_sldprt_named(mut body: Body, parts: &[ck_sldprt::build::PartRead], names: &[Option<String>], prefix: &str, rename: Option<&str>) -> Sorted {
    use ck_heal::honest::{self, PartIn};
    let name_of = |k: usize| names.get(k).and_then(|n| n.as_deref()).map(str::trim).filter(|n| !n.is_empty());
    if let Some(id) = rename {
        for (k, p) in parts.iter().enumerate() {
            for (n, &fid) in p.faces.iter().enumerate() {
                if fid.idx() < body.faces.len() {
                    body.faces[fid.idx()].name = FaceName::other(id, &format!("I{}F{}", k + 1, n + 1));
                }
            }
        }
    }
    ck_topo::region::rebuild_lumps(&mut body);
    ck_heal::heal_with(&mut body, &ck_heal::tolerant_only());
    let ins: Vec<PartIn> = parts
        .iter()
        .enumerate()
        .map(|(k, p)| PartIn {
            label: name_of(k).map_or_else(|| format!("body {} (#{})", k + 1, p.body), str::to_string),
            faces: p.faces.clone(),
            faces_total: p.faces_total,
            reasons: {
                let mut r: Vec<honest::Reason> = p.refused.iter().map(|(f, e)| honest::refused_face(e.code, format!("F{f}"), &e.message)).collect();
                if p.inside_out {
                    r.push(honest::inside_out());
                }
                if p.sheet {
                    // a sheet body is a surface whatever it encloses: it has an area and no volume
                    r.push(honest::Reason { code: "sheetBody".into(), faces: vec![], message: "the file holds this as a sheet body (a surface), not a solid".into() });
                }
                r
            },
        })
        .collect();
    let mut caps = vec![ck_check::DEFAULT_TOL_CAP; ins.len()];
    let mut s = honest::sort(&body, &ins, ck_check::DEFAULT_TOL_CAP);
    // A part the file itself declares tolerant beyond the default cap is judged against the largest tolerance it declares
    // (at most `DECLARED_TOL_LIMIT_MM`). The figure is the one the reader took from the file's own edge and vertex
    // records before building (`PartRead::declared_tol`), not the tolerances on the built body, which the reader itself
    // raises while fitting curves. Only a part that is then valid, with a volume equal to its surface integral, is taken
    // as a solid on that.
    let mut raised = false;
    for (k, p) in s.parts.iter().enumerate() {
        if p.outcome != honest::Outcome::Surface || !parts[k].refused.is_empty() || parts[k].sheet {
            continue;
        }
        // the file's figures are exact to their digits only: the slack the reader allows an edge over its declared tolerance
        let declared = (parts[k].declared_tol * (1.0 + ck_sldprt::build::DECLARED_DIGITS_SLACK)).min(DECLARED_TOL_LIMIT_MM);
        if declared > ck_check::DEFAULT_TOL_CAP && declared.is_finite() && accepted_at(&body, &ins[k], declared) {
            caps[k] = declared;
            raised = true;
        }
    }
    if raised {
        s = honest::sort_caps(&body, &ins, &caps);
    }
    // the bodies of the solid take the names of the parts they came from (a face keeps its name through the sorting)
    if parts.iter().enumerate().any(|(k, _)| name_of(k).is_some()) {
        let mut part_of: std::collections::HashMap<String, usize> = Default::default();
        for (k, p) in parts.iter().enumerate() {
            for f in p.faces.iter().filter(|f| f.idx() < body.faces.len()) {
                part_of.entry(body.face(*f).name.id()).or_insert(k);
            }
        }
        let mut used: std::collections::HashSet<String> = Default::default();
        for l in s.solid.lump_ids().collect::<Vec<_>>() {
            let ks: std::collections::BTreeSet<Option<usize>> = ck_topo::mass::lump_faces(&s.solid, l).into_iter().map(|f| part_of.get(&s.solid.face(f).name.id()).copied()).collect();
            // (a body whose faces come from more than one part, or from none that is known, is left unnamed)
            let Some(base) = (ks.len() == 1).then(|| ks.into_iter().next().flatten()).flatten().and_then(name_of) else { continue };
            let (mut cand, mut n) = (base.to_string(), 2usize);
            while !used.insert(cand.clone()) {
                cand = format!("{base} {n}");
                n += 1;
            }
            s.solid.lumps[l.idx()].name = Some(cand);
        }
    }
    let surfaces = s.surfaces.into_iter().map(|(k, b)| (import_step::surface_id(prefix, k), b)).collect();
    Sorted { solid: s.solid, surfaces, parts: s.parts, note: None }
}

/// The part `p` read at cap `cap` is a valid solid whose volume agrees (1e-3) with the integral over its faces.
fn accepted_at(body: &Body, p: &ck_heal::honest::PartIn, cap: f64) -> bool {
    let s = ck_heal::honest::sort(body, std::slice::from_ref(p), cap);
    if s.parts.len() != 1 || s.parts[0].outcome != ck_heal::honest::Outcome::Solid || s.solid.num_faces() != p.faces.len() {
        return false;
    }
    let faces: Vec<_> = s.solid.face_ids().collect();
    let integral = ck_topo::mass::signed_volume(&s.solid, &faces);
    let vol = ck_topo::mass::mass_props(&s.solid).volume;
    integral.is_finite() && vol.is_finite() && vol > 0.0 && (vol - integral).abs() <= 1e-3 * vol
}

/// The bodies of a Fusion design's history blob (`.smbh`, its bytes) right after its history state `n`, sorted as the
/// `importF3d` request sorts the current ones; faces are named `<id>.I<k>F<n>` (k = the body's place, n = the face's in
/// it, both from 1).
pub fn sort_f3d_state(data: Vec<u8>, n: i64, prefix: &str) -> Result<Sorted, FeatureError> {
    let blob = ck_asm::container::Blob { entry: "design.smbh".into(), guid: String::new(), history: true, data };
    let imp = ck_asm::import::import_blobs(&[blob], &ck_asm::import::ImportOptions { state: Some(n), ..Default::default() })
        .map_err(|e| FeatureError::new(IMPORT_BODY_INVALID).with("detail", Json::Str(e.message.clone())).with("reason", Json::Str(e.code.to_string())))?;
    let mut imp = imp;
    for k in 0..imp.bodies.len() {
        let mut faces = Vec::new();
        for &l in &imp.bodies[k].lumps {
            faces.extend(ck_topo::mass::lump_faces(&imp.body, l));
        }
        for (i, fid) in faces.into_iter().enumerate() {
            imp.body.faces[fid.idx()].name = FaceName::other(prefix, &format!("I{}F{}", k + 1, i + 1));
        }
    }
    let s = imp.sort();
    let surfaces = s.surfaces.into_iter().map(|(k, b)| (import_step::surface_id(prefix, k), b)).collect();
    Ok(Sorted { solid: s.solid, surfaces, parts: s.parts, note: None })
}

/// The solids of the regions `regions` names (a list of places in the file, from 1) alone: the faces `<id>.I<k>F<n>` of
/// those `k`. A region that is not in the file, or did not come in as a solid, is `importBodyInvalid`.
fn only_regions(s: Sorted, regions: &Json, id: &str) -> Result<Sorted, FeatureError> {
    let ks: Vec<usize> = match regions.as_arr() {
        Some(a) if !a.is_empty() && a.iter().all(|v| matches!(v, Json::Num(n) if n.fract() == 0.0 && *n >= 1.0)) => a.iter().filter_map(|v| v.as_f64()).map(|n| n as usize).collect(),
        _ => return Err(invalid("`regions` must be a list of region numbers (whole numbers from 1: the places of the file's bodies)")),
    };
    let region = |n: &FaceName| n.id().strip_prefix(id).and_then(|r| r.strip_prefix(".I")).and_then(|r| r.split('F').next()).and_then(|k| k.parse::<usize>().ok());
    let all: Vec<ck_topo::body::FaceId> = s.solid.face_ids().collect();
    let left: Vec<ck_topo::body::FaceId> = all.iter().copied().filter(|&x| region(&s.solid.face(x).name).is_some_and(|k| ks.contains(&k))).collect();
    for k in &ks {
        if !left.iter().any(|&x| region(&s.solid.face(x).name) == Some(*k)) {
            return Err(invalid(format!("region {k} of `regions` is not a solid of the file ({} region(s) read)", s.parts.len())));
        }
    }
    let solid = if left.len() == all.len() {
        s.solid
    } else {
        // (`rebuild_in_order` keeps the face order: face i of the result is `left[i]`, and a lump keeps its name)
        let mut nb = ck_ops::boolean::assemble::rebuild_in_order(&s.solid, &left);
        let ls: Vec<ck_topo::body::LumpId> = nb.lump_ids().collect();
        for l in ls {
            let name = ck_topo::mass::lump_faces(&nb, l).into_iter().find_map(|x| s.solid.lump(s.solid.face_lump(left[x.idx()])).name.clone());
            nb.lumps[l.idx()].name = name;
        }
        nb
    };
    let parts = s.parts.into_iter().enumerate().filter(|(k, _)| ks.contains(&(k + 1))).map(|(_, p)| p).collect();
    Ok(Sorted { solid, surfaces: vec![], parts, note: s.note })
}

/// The solid a SolidWorks part file keeps `back` changes before its final one, sorted as the final one is; faces are named
/// `<id>.I<k>F<n>` as there.
pub fn sort_sldprt_state(bytes: &[u8], back: usize, id: &str) -> Result<Sorted, FeatureError> {
    let refused = |e: ck_sldprt::SldprtError| invalid(e.message.clone()).with("reason", Json::Str(e.code.to_string()));
    let limits = ck_sldprt::Limits::default();
    let (built, faults) = ck_sldprt::states::States::open(bytes, &limits).and_then(|s| s.built_at(back, &limits)).map_err(refused)?;
    if faults.total() > 0 {
        return Err(invalid(format!("the file's solid {back} changes before its final one cannot be read whole")));
    }
    Ok(sort_sldprt_named(built.body, &built.parts, &[], id, Some(id)))
}

/// `key` of an `importBody` of a SolidWorks file: a whole number of changes back from the file's final solid.
fn changes_back(f: &Feature, key: &str) -> Result<Option<usize>, FeatureError> {
    match f.raw.get(key) {
        None | Some(Json::Null) => Ok(None),
        Some(Json::Num(n)) if n.fract() == 0.0 && (0.0..1e9).contains(n) => Ok(Some(*n as usize)),
        Some(_) => Err(invalid(format!("`{key}` is a whole number from 0: how many changes before the file's final solid"))),
    }
}

pub fn exec_import_body(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let xt = matches!(f.raw.get("format"), Some(Json::Str(s)) if s == "xt");
    let f3d = match f.raw.get("format") {
        Some(Json::Str(s)) if s == "sldprt" || s == "xt" => false,
        Some(Json::Str(s)) if s == "f3d" => true,
        Some(Json::Str(s)) => return Err(invalid(format!("format `{s}` is not supported (`sldprt`, `xt` or `f3d`)"))),
        Some(_) => return Err(invalid("`format` must be a string")),
        None => return Err(invalid("no `format` (`sldprt`, `xt` or `f3d`)")),
    };
    let at_state = match (f3d, f.raw.get("state")) {
        (false, _) => None,
        (true, Some(Json::Num(n))) if n.fract() == 0.0 && *n > 0.0 => Some(*n as i64),
        (true, _) => return Err(invalid("an `f3d` import needs `state`, the number (a positive integer) of the design's history state to read")),
    };
    let replace = match f.raw.get("replace") {
        None => false,
        Some(Json::Bool(b)) => *b,
        Some(_) => return Err(invalid("`replace` must be true or false")),
    };
    let name = super::bodies::body_name(&f.raw)?;
    let text = data(state, f)?;
    // one of the solids a SolidWorks file keeps for its features, alone or as a step on the body so far
    let sldprt = !f3d && !xt;
    let (at, base) = if sldprt { (changes_back(f, "state")?, changes_back(f, "base")?) } else { (None, None) };
    // `data` checked that the feature's `blob` is the SHA-256 of `text`
    let blob_key = f.raw.get("blob").and_then(|k| k.as_str()).unwrap_or_default().to_ascii_lowercase();
    let cache_key = match at_state {
        Some(n) => format!("{blob_key}@{n}"),
        None => blob_key.clone(),
    };
    let of_state = |back: usize| {
        super::built_cache::through(&state.part.raw, "importBody", &format!("{blob_key}@s{back}"), &f.id, || {
            let bytes = ck_text::base64_decode(text).map_err(|e| invalid(format!("the blob is not base64 text: {e}")))?;
            sort_sldprt_state(&bytes, back, &f.id)
        })
    };
    if base.is_some() || (sldprt && f.raw.get("basis").is_some()) {
        let n = at.filter(|&n| base.is_none_or(|m| n < m)).ok_or_else(|| invalid("`base` and `basis` need a `state` after `base` (a smaller number of changes back)"))?;
        // (a state with a region that is not a solid is no step to apply)
        let solid = |s: Sorted| if s.surfaces.is_empty() && s.solid.num_faces() > 0 { Ok(s.solid) } else { Err(invalid("the file's solid at that state is not a valid solid")) };
        let before = || base.map_or_else(|| Err(super::import_state::no_base()), |m| solid(of_state(m)?));
        if super::import_state::step(br, f, &solid(of_state(n)?)?, before)? {
            state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: super::import_state::followed() });
        }
        return Ok(());
    }
    let sorted = if let Some(n) = at { of_state(n)? } else { super::built_cache::through(&state.part.raw, "importBody", &cache_key, &f.id, || {
        let bytes = ck_text::base64_decode(text).map_err(|e| invalid(format!("the blob is not base64 text: {e}")))?;
        if let Some(n) = at_state {
            return sort_f3d_state(bytes, n, &f.id);
        }
        let refused = |e: ck_sldprt::SldprtError| FeatureError::new(IMPORT_BODY_INVALID).with("detail", Json::Str(e.message.clone())).with("reason", Json::Str(e.code.to_string()));
        if xt {
            let imp = ck_sldprt::import_xt(&bytes).map_err(refused)?;
            return Ok(sort_sldprt_named(imp.body, &imp.parts, &imp.part_names, &f.id, Some(&f.id)));
        }
        let imp = ck_sldprt::import_sldprt(&bytes).map_err(refused)?;
        Ok(sort_sldprt_named(imp.body, &imp.parts, &imp.part_names, &f.id, Some(&f.id)))
    })? };
    // `regions`: only these regions of the file (their places in it, from 1), each of which must be a solid
    let sorted = match f.raw.get("regions") {
        None => sorted,
        Some(r) => only_regions(sorted, r, &f.id)?,
    };
    if sorted.solid.num_faces() == 0 && sorted.surfaces.is_empty() {
        return Err(invalid("the file holds no solid"));
    }
    if replace {
        br.body = None;
        br.surfs.clear();
    }
    if let Some(n) = &name {
        super::bodies::check_free(br.body.as_ref(), n, &f.id, &[])?;
    }
    if sorted.solid.num_faces() > 0 {
        br.combine(&sorted.solid, Combine::Separate, false)?;
    }
    if let (Some(n), Some(b)) = (name, br.body.as_mut()) {
        let mut k = 0;
        let ls: Vec<_> = b.lump_ids().collect();
        for l in ls {
            if b.lump(l).name.is_none() && super::bodies::origin(b, l) == Some(f.id.as_str()) {
                k += 1;
                b.lumps[l.idx()].name = Some(if k == 1 { n.clone() } else { format!("{n} {k}") });
            }
        }
    }
    for (id, sb) in sorted.surfaces {
        br.set_surface(&id, sb);
    }
    if sorted.parts.iter().any(|p| p.outcome != ck_heal::honest::Outcome::Solid) {
        let n = |o| sorted.parts.iter().filter(|p| p.outcome == o).count() as f64;
        let (ns, total) = (sorted.parts.iter().filter(|p| p.outcome == ck_heal::honest::Outcome::Surface).count(), sorted.parts.len());
        let w = FeatureError::new(IMPORT_BODY_PARTS)
            .with("detail", Json::Str(format!("{ns} of {total} region(s) of the file are not valid solids and came in as surface bodies of the faces that could be read")))
            .with("solids", Json::Num(n(ck_heal::honest::Outcome::Solid)))
            .with("surfaces", Json::Num(n(ck_heal::honest::Outcome::Surface)))
            .with("refused", Json::Num(n(ck_heal::honest::Outcome::Refused)))
            .with("parts", import_step::parts_json(&f.id, &sorted.parts));
        state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: w });
    }
    Ok(())
}
