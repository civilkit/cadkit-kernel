//! `importStep`: a STEP body held by the part. On regeneration the STEP data is read with the kernel's STEP reader
//! (`ck-io`) and its solids join the history as bodies, so later features can cut, join or fillet them.
//!
//! ```text
//! {"type":"importStep","id":"F1","blob":"<sha-256 hex>","body":"Case"}
//! {"type":"importStep","id":"F1","step":"ISO-10303-21; ..."}
//! {"type":"importStep","id":"F1","blob":"<sha-256 hex>","heal":true}
//! ```
//!
//! * The data is either a `blob` key into the part's top-level `blobs` table (`{"<sha-256 hex>": "<STEP text>"}`, the key being
//!   the SHA-256 of the UTF-8 text) or, for small files, inline `step` text. The table form is the one to use: the regen cache key
//!   of a feature is a hash of the feature's JSON, so a feature that only names a blob adds a few bytes to the key instead of the
//!   whole file, and the same file used twice is stored once. The key is checked against the text on every run of the feature, so a
//!   cached state can never belong to other data than its key says.
//! * `heal: true` repairs the solids after reading, as the `importStep` message does by default (`ck-heal`: faces turned the other way
//!   are made consistent, free edges sewn). Without it the reader's result is used as it is. A converter that restates the geometry of a
//!   part as STEP can write some faces with the wrong sense; read as it is, the solid is open or has a wrong volume, healed it is the
//!   solid of the source. Leave it off for the STEP of the program that made the part (nothing to repair, and the body stays what the
//!   file says). The flag is part of the feature, so it is part of the regen cache key.
//! * Units come from the file (millimetre, centimetre, metre, inch, ... and degree or radian); the body is in millimetres.
//! * Each solid of the file is checked on its own (`ck_heal::honest`). A solid whose faces make a valid solid joins the history
//!   as a body. Any other (a face the reader could not read, faces that do not close up, ...) is NOT kept as a solid: it becomes
//!   the surface body `<id>.P<k>` (k = the solid's place in the file) of exactly the faces that were read, and the feature
//!   carries the warning `importStepParts {detail, solids, surfaces, refused, parts:[{label, outcome, faces, facesTotal, surface?,
//!   reasons:[{code, faces, message}]}]}` (the "needs repair" mark; `repairPart` repairs them). A file of surface models
//!   (SHELL_BASED_SURFACE_MODEL) comes in the same way, as surface bodies.
//! * Every solid in the file becomes its own body (lump). With `body`, they are named `<body>`, `<body> 2`, `<body> 3`, ...
//!   A feature after existing bodies adds the solids beside them without uniting.
//! * Faces are named `<feature id>.I<solid>F<n>` (for example `F1.I1F7`): the solid and face numbers follow the order of the
//!   file, so the names are the same on every run and after the part is saved and opened again.
//! * Error: `importStepInvalid {detail, reason?, entity?}` (no data, the key does not match the text, the file cannot be read,
//!   the file holds no solid). The feature never panics on bad data.
//! * A time limit (`featureTimeMs`) that runs out while the file is read, healed or checked refuses the read (`importStepInvalid`
//!   with `reason: "budget"`, reported by the regen as `featureBudgetExceeded`): the checks behind the sort are not reliable once
//!   a limit has passed (a signed volume stops at 0), so a part is never kept, or demoted to a surface body, on their word.

use super::{extrude::Combine, Brep};
use crate::regen::{FeatureError, RegenState};
use crate::Feature;
use ck_json::Json;
use ck_topo::body::FaceName;

pub const IMPORT_STEP_INVALID: &str = "importStepInvalid";

fn invalid(detail: impl Into<String>) -> FeatureError {
    FeatureError::new(IMPORT_STEP_INVALID).with("detail", Json::Str(detail.into())).with(
        "hint",
        Json::Str("give the feature a `blob` key that names a STEP text in the part's `blobs` table (the key is the SHA-256 of the text), or a small `step` text".into()),
    )
}

/// Lower-case hex SHA-256 of `text`, the key of a blob.
pub fn blob_key(text: &str) -> String {
    ck_text::sha256_hex(&ck_text::sha256(&[text.as_bytes()]))
}

/// The STEP text the feature names, checked against its key.
pub(crate) fn data<'a>(state: &'a RegenState, f: &'a Feature) -> Result<&'a str, FeatureError> {
    if let Some(key) = f.raw.get("blob") {
        let key = key.as_str().ok_or_else(|| invalid("`blob` must be a string (the key of an entry of the part's `blobs`)"))?;
        let text = state
            .part
            .raw
            .get("blobs")
            .and_then(|b| b.get(key))
            .ok_or_else(|| invalid(format!("the part has no blob `{key}` in its `blobs` table")))?
            .as_str()
            .ok_or_else(|| invalid(format!("blob `{key}` is not text")))?;
        if blob_key(text) != key.to_ascii_lowercase() {
            return Err(invalid(format!("blob `{key}` does not match its key: the key must be the SHA-256 of the text")));
        }
        return Ok(text);
    }
    match f.raw.get("step") {
        Some(Json::Str(s)) => Ok(s),
        Some(_) => Err(invalid("`step` must be the STEP text")),
        None => Err(invalid("no STEP data: the feature has neither `blob` nor `step`")),
    }
}

/// What reading the STEP of an `importStep` feature gives: the parts sorted into solids and surface bodies, and for each
/// part the faces the reader left out (with their surfaces, for `repairPart`).
pub struct ReadOut {
    pub sorted: ck_heal::honest::Sorted,
    pub left_out: Vec<Vec<ck_heal::repair::LeftOut>>,
    pub solids: usize,
    /// Per-part STEP names (empty when unnamed in the file), aligned with `sorted.parts`.
    pub part_names: Vec<String>,
    /// Per-part STEP AP214/AP242 RGB colors (`0.0..=1.0`), aligned with `sorted.parts`.
    pub part_colors: Vec<Option<[f64; 3]>>,
}

/// The id of the surface body of part `k` (0-based) of import feature `id`: `<id>.P<k+1>`.
pub fn surface_id(id: &str, k: usize) -> String {
    format!("{id}.P{}", k + 1)
}

/// Read `text` into a body whose faces are named `<id>.I<solid>F<n>`; the number of solids with it. Only the parts that
/// make valid solids are in the body (see [`read_parts`]).
pub fn read(id: &str, text: &str, heal: bool) -> Result<(ck_topo::body::Body, usize), FeatureError> {
    let r = read_parts(id, text, heal)?;
    Ok((r.sorted.solid, r.solids))
}

/// Read `text` and sort its parts (`ck_heal::honest`): a part whose faces make a valid solid joins the solid body, any
/// other part with faces is a surface body of exactly those faces, and every part says what became of it and why.
pub fn read_parts(id: &str, text: &str, heal: bool) -> Result<ReadOut, FeatureError> {
    if !text.contains("ISO-10303-21") {
        return Err(invalid("the data is not a STEP file (no ISO-10303-21 header)"));
    }
    let imp = ck_io::step::read_step(text).map_err(|e| {
        // the reader's own words; the hint about where the data goes would not help here
        let mut fe = FeatureError::new(IMPORT_STEP_INVALID).with("detail", Json::Str(e.message.clone())).with("reason", Json::Str(e.code.to_string()));
        if let Some(n) = e.entity {
            fe = fe.with("entity", Json::Num(n as f64));
        }
        fe
    })?;
    // the options of the `importStep` message: every fixer, and edges that deviate from their faces get a tolerance
    let opts = heal.then(|| {
        let mut o = ck_heal::HealOpts::new(1e-4);
        o.tolerant = true;
        o
    });
    let r = sort_step(imp, Some(id), opts.as_ref());
    // A time limit that ran out while the file was read, healed or judged leaves the measures behind the sort unreliable
    // (a signed volume stops at 0, so every solid fails `VOLUME_NONPOSITIVE` and comes in as a surface body): the sort
    // cannot be trusted, so nothing is kept. Inside a regen the error is reported as the budget that ran out.
    if ck_core::budget::ran_out() {
        return Err(FeatureError::new(IMPORT_STEP_INVALID).with("reason", Json::Str("budget".into())).with(
            "detail",
            Json::Str(format!(
                "the time limit ran out while the file was read and its {} part(s) checked, so no part could be confirmed as a solid; nothing is kept",
                r.sorted.parts.len()
            )),
        ));
    }
    if r.sorted.solid.num_faces() == 0 && r.sorted.surfaces.is_empty() {
        return Err(invalid("the file holds no solid (no MANIFOLD_SOLID_BREP)"));
    }
    Ok(r)
}

/// Sort what the STEP reader gave (`ck_heal::honest`), healing first with `heal` when given. With `rename`, faces are
/// renamed `<rename>.I<solid>F<n>` (the part's naming); without, they keep the reader's `I<solid>.F<n>`.
pub fn sort_step(imp: ck_io::step::Imported, rename: Option<&str>, heal: Option<&ck_heal::HealOpts>) -> ReadOut {
    use ck_heal::honest::{self, PartIn};
    let mut body = imp.body;
    ck_topo::region::rebuild_lumps(&mut body);
    let mut cap = ck_check::DEFAULT_TOL_CAP;
    if let Some(o) = heal {
        cap = o.cap;
        ck_heal::heal_with(&mut body, o);
        ck_topo::region::rebuild_lumps(&mut body);
    }
    // the reader names a face `I<solid>.F<n>`; the part's naming puts the feature first
    for fid in body.face_ids().collect::<Vec<_>>() {
        let Some(id) = rename else { break };
        let n = &body.face(fid).name;
        let solid = n.feature.strip_prefix('I').unwrap_or("1").to_string();
        let role = match &n.role {
            ck_topo::body::Role::Other(r) => r.clone(),
            _ => continue,
        };
        body.faces[fid.idx()].name = FaceName::other(id, &format!("I{solid}{role}"));
        // the names of faces the heal pass merged into this one, the same way
        for a in &mut body.faces[fid.idx()].absorbed {
            if let Some(rest) = a.strip_prefix('I') {
                *a = format!("{id}.I{}", rest.replacen('.', "", 1));
            }
        }
    }
    let parts: Vec<PartIn> = imp
        .parts
        .iter()
        .map(|p| {
            let mut reasons: Vec<honest::Reason> = p.refused.iter().map(|e| honest::refused_face(e.code, format!("#{}", e.entity.unwrap_or(0)), &e.message)).collect();
            if p.surface_model {
                reasons.push(honest::Reason { code: ck_heal::honest::SURFACE_MODEL.into(), faces: vec![], message: "the file gives this part as surfaces (a surface model), not as a solid".into() });
            }
            if let Some(e) = &p.error {
                reasons.push(honest::Reason { code: e.code.to_string(), faces: vec![], message: format!("the solid could not be read: {}", e.message) });
            }
            let label = if p.name.trim().is_empty() { format!("solid #{}", p.entity) } else { p.name.clone() };
            PartIn { label, faces: p.faces.clone(), faces_total: p.faces_total, reasons }
        })
        .collect();
    // A part with a face on a B-spline patch that closes on itself (a stretched ball or torus, a revolved or swept closed spline)
    // is meshed before it may count as a solid: the reader places such a face's bounds on the patch itself, and a placement that
    // encloses the wrong area can still give a valid body of a wrong volume, or one with a face that gives no triangles. Its
    // mesh must close; otherwise the part comes in as a surface body with the reason. (Other parts are not meshed here.)
    let mut parts = parts;
    for p in parts.iter_mut() {
        let alive: Vec<ck_topo::body::FaceId> = p.faces.iter().copied().filter(|f| f.idx() < body.faces.len() && body.face(*f).alive).collect();
        let closed_patch = alive.iter().any(|&f| {
            let s = &body.face(f).surface;
            matches!(s, ck_geom::surface::Surface::BSpline(_)) && {
                let (cu, cv) = ck_geom::pcurve::closed_periods(s);
                cu.is_some() || cv.is_some()
            }
        });
        if !closed_patch {
            continue;
        }
        let sub = honest::extract_faces(&body, &alive);
        let m = ck_tess::mesh::tessellate_memo(&sub).mesh;
        let open = ck_check::tessellation::check_mesh_why(&sub, &m.positions, &m.tri_face, &m.failed, &m.failed_why);
        if !open.is_empty() {
            let mut faces: Vec<String> = open.iter().map(|i| i.entity.clone()).filter(|e| !e.is_empty()).collect();
            faces.sort();
            faces.dedup();
            p.reasons.push(honest::Reason {
                code: "TESSELLATION_OPEN".into(),
                faces,
                message: format!("the part's mesh does not close ({}): a face on a closed B-spline surface was read with bounds that do not enclose its own area", open[0].detail),
            });
        }
    }
    let left_out = imp
        .parts
        .iter()
        .map(|p| p.refused_surfaces.iter().map(|(f, s, sense)| ck_heal::repair::LeftOut { id: format!("#{f}"), surface: s.clone(), sense: *sense }).collect())
        .collect();
    let part_names: Vec<String> = imp.parts.iter().map(|p| p.name.clone()).collect();
    let part_colors: Vec<Option<[f64; 3]>> = imp.parts.iter().map(|p| p.color).collect();
    let mut sorted = honest::sort(&body, &parts, cap);
    // Preserve STEP solid/product/occurrence names on the resulting lumps.
    let mut used_names: std::collections::HashSet<String> = std::collections::HashSet::new();
    for l in sorted.solid.lump_ids().collect::<Vec<_>>() {
        if let Some(k) = lump_solid_any(&sorted.solid, l) {
            if let Some(raw_nm) = part_names.get(k.saturating_sub(1)).filter(|s| !s.trim().is_empty()) {
                let base = raw_nm.trim();
                let mut cand = base.to_string();
                let mut n = 2usize;
                while !used_names.insert(cand.clone()) {
                    cand = format!("{base} {n}");
                    n += 1;
                }
                sorted.solid.lumps[l.idx()].name = Some(cand);
            }
        }
    }
    ReadOut { sorted, left_out, solids: imp.solids, part_names, part_colors }
}

/// What became of each part, as warning params: `[{label, outcome, faces, facesTotal, surface?, reasons:[{code, faces,
/// message}]}]`.
pub fn parts_json(id: &str, parts: &[ck_heal::honest::Part]) -> Json {
    Json::Arr(
        parts
            .iter()
            .enumerate()
            .map(|(k, p)| {
                let reasons = p
                    .reasons
                    .iter()
                    .map(|r| {
                        Json::Obj(vec![
                            ("code".into(), Json::Str(r.code.clone())),
                            ("faces".into(), Json::Arr(r.faces.iter().map(|f| Json::Str(f.clone())).collect())),
                            ("message".into(), Json::Str(r.message.clone())),
                        ])
                    })
                    .collect();
                let mut o = vec![
                    ("label".into(), Json::Str(p.label.clone())),
                    ("outcome".into(), Json::Str(p.outcome.as_str().into())),
                    ("faces".into(), Json::Num(p.faces as f64)),
                    ("facesTotal".into(), Json::Num(p.faces_total as f64)),
                ];
                if p.outcome == ck_heal::honest::Outcome::Surface {
                    o.push(("surface".into(), Json::Str(surface_id(id, k))));
                }
                o.push(("reasons".into(), Json::Arr(reasons)));
                Json::Obj(o)
            })
            .collect(),
    )
}

/// The warning an import with parts that are not solids carries (the "needs repair" mark).
pub const IMPORT_STEP_PARTS: &str = "importStepParts";

/// The place in the file of the solid a lump was read from, from its faces' names
/// (either `<feature>.I<solid>F<n>` or the reader's `I<solid>.F<n>`).
fn lump_solid_any(b: &ck_topo::body::Body, l: ck_topo::body::LumpId) -> Option<usize> {
    let mut found = None;
    for f in ck_topo::mass::lump_faces(b, l) {
        let name = &b.face(f).name;
        let n: usize = if let Some(s) = name.feature.strip_prefix('I') {
            s.parse().ok()?
        } else if let ck_topo::body::Role::Other(r) = &name.role {
            r.strip_prefix('I')?.split('F').next()?.parse().ok()?
        } else {
            return None;
        };
        if *found.get_or_insert(n) != n {
            return None;
        }
    }
    found
}

/// The place in the file of the solid a lump was read from, from its faces' names (`<feature>.I<solid>F<n>`).
fn lump_solid(b: &ck_topo::body::Body, l: ck_topo::body::LumpId) -> Option<usize> {
    let mut found = None;
    for f in ck_topo::mass::lump_faces(b, l) {
        let ck_topo::body::Role::Other(r) = &b.face(f).name.role else { return None };
        let n: usize = r.strip_prefix('I')?.split('F').next()?.parse().ok()?;
        if *found.get_or_insert(n) != n {
            return None;
        }
    }
    found
}

pub fn exec_import_step(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let name = super::bodies::body_name(&f.raw)?;
    if let Some(n) = &name {
        super::bodies::check_free(br.body.as_ref(), n, &f.id, &[])?;
    }
    let heal = match f.raw.get("heal") {
        None => false,
        Some(Json::Bool(b)) => *b,
        Some(_) => return Err(invalid("`heal` must be true or false")),
    };
    let r = read_parts(&f.id, data(state, f)?, heal)?;
    let sorted = r.sorted;
    if sorted.solid.num_faces() > 0 {
        br.combine(&sorted.solid, Combine::Separate, false)?;
    }
    if let (Some(n), Some(b)) = (name, br.body.as_mut()) {
        let ls: Vec<_> = b.lump_ids().filter(|&l| super::bodies::origin(b, l) == Some(f.id.as_str())).collect();
        // A body takes the number of the solid it was read from, so a solid the reader leaves out keeps its name and
        // gives it to no other body (a later feature that names `<body> 3` still finds that solid). Lumps that cannot
        // be told apart this way (one solid in several lumps) are numbered in order, as before.
        let solids: Vec<Option<usize>> = ls.iter().map(|&l| lump_solid(b, l)).collect();
        let distinct = solids.iter().all(|s| s.is_some()) && solids.iter().collect::<std::collections::BTreeSet<_>>().len() == solids.len();
        for (i, &l) in ls.iter().enumerate() {
            let k = if distinct { solids[i].unwrap_or(i + 1) } else { i + 1 };
            b.lumps[l.idx()].name = Some(if k == 1 { n.clone() } else { format!("{n} {k}") });
        }
    }
    for (k, sb) in sorted.surfaces {
        br.set_surface(&surface_id(&f.id, k), sb);
    }
    if sorted.parts.iter().any(|p| p.outcome != ck_heal::honest::Outcome::Solid) {
        let n = |o| sorted.parts.iter().filter(|p| p.outcome == o).count() as f64;
        let (ns, total) = (sorted.parts.iter().filter(|p| p.outcome == ck_heal::honest::Outcome::Surface).count(), sorted.parts.len());
        let left_out: Vec<&str> = sorted.parts.iter().filter(|p| p.outcome == ck_heal::honest::Outcome::Refused).map(|p| p.label.as_str()).collect();
        let repair = "came in as surface bodies of the faces that could be read; Repair Part (repairPart) can try to make them solids";
        let detail = if left_out.is_empty() {
            format!("needs repair: {ns} of {total} part(s) of the file are not valid solids and {repair}")
        } else {
            let (nr, names) = (left_out.len(), left_out.join(", "));
            let rest = if ns > 0 { format!("; {ns} {repair}") } else { String::new() };
            format!("needs repair: {} of {total} part(s) of the file are not valid solids: {nr} had no face that could be read and did not come in ({names}){rest}", ns + nr)
        };
        let w = FeatureError::new(IMPORT_STEP_PARTS)
            .with("detail", Json::Str(detail))
            .with("solids", Json::Num(n(ck_heal::honest::Outcome::Solid)))
            .with("surfaces", Json::Num(n(ck_heal::honest::Outcome::Surface)))
            .with("refused", Json::Num(n(ck_heal::honest::Outcome::Refused)))
            .with("parts", parts_json(&f.id, &sorted.parts));
        state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: w });
    }
    Ok(())
}
