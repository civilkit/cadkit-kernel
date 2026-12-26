//! ck-sldprt: a SolidWorks part (`.SLDPRT`) reader that builds an `ck-topo` [`Body`] directly (no STEP hop).
//!
//! Pipeline: [`container`] (phase A: modern block container or OLE2/CFB -> named streams, CRC checked, size
//! limited) -> [`xt`] (phase B: Parasolid XT neutral-binary transmit with embedded schema edits) -> [`ir`]
//! (bodies / regions / shells / faces / loops / fins / edges / vertices plus carriers) -> [`build`]
//! (phase C: kernel body in millimetres, void region skipped, seams and loop order fixed up, approximated carriers
//! reported).
//!
//! The reader never panics on malformed input; failures are [`SldprtError`] values with stable codes.
//! A bare Parasolid transmit (`.x_t`, `.x_b`) is read by [`xtfile`], which shares phases B and C.
//!
//! `SolidWorks` and `Parasolid` are trademarks of their owners; they are used here only to name the file formats read.

#![forbid(unsafe_code)]

pub mod asm;
pub mod build;
pub mod classes;
pub mod container;
pub mod display;
pub mod error;
pub mod implode;
pub mod inflate;
pub mod ir;
pub mod joints;
pub mod mate_sides;
pub mod mates;
pub mod meta;
pub mod sketch;
pub mod states;
pub mod xt;
pub mod xtfile;

pub use asm::{read_asm, AsmComponent, AsmConfig, AsmTree};
pub use build::Approx;
pub use mates::{Mate, MateList, MateOperand};
pub use xtfile::{import_xt, XtImport};
pub use container::Kind;
pub use error::{Limits, SldprtError};
pub use meta::{SwMassProps, SwMeta};

use container::TransmitKind;
use ck_topo::body::Body;

#[derive(Debug, Clone)]
pub struct SldprtImport {
    /// Mass properties stored by SolidWorks in the file, if present (the same as `meta.mass`).
    pub sw_mass: Option<SwMassProps>,
    pub body: Body,
    pub solids: usize,
    /// Sheet bodies of the file built as open surfaces (only for a file that holds no solid; they have an area and no volume).
    pub sheets: usize,
    pub container: Kind,
    /// Parasolid schema name of the transmit that was read.
    pub schema: String,
    /// Stream the body came from.
    pub stream: String,
    /// Millimetres per file unit (applied).
    pub unit_scale: f64,
    pub approx: Vec<Approx>,
    pub notes: Vec<String>,
    /// XT node count of the transmit that was read.
    pub nodes: usize,
    /// What became of each solid region (faces built, faces left out with the reason).
    pub parts: Vec<build::PartRead>,
    /// The name of each entry of `parts`, where the file gives one: an imported body's own name, else (a part of several
    /// bodies) the name of the last feature that changed the body, which is the name the body shows under in SolidWorks.
    pub part_names: Vec<Option<String>>,
    /// Feature list, configurations, material, properties, units, versions and preview (see [`meta`]).
    pub meta: SwMeta,
    /// Colour and SolidWorks feature of each face built, in body order.
    pub face_tags: Vec<FaceTag>,
    /// Attributes of each solid XT body read.
    pub body_tags: Vec<BodyTag>,
    /// The sketches and feature parameters of the feature stream (`None` when the stream is missing or unreadable).
    pub sketches: Option<sketch::SketchSet>,
    /// The live partition and its deltas as stored (`None` for a body that did not come from a partition with deltas): what
    /// the feature states are read from when the history asks for them (see [`states`]).
    pub states: Option<std::sync::Arc<states::Raw>>,
}

/// What the file says about one built face. The kernel body has no per-face colour, so it is reported here.
#[derive(Debug, Clone, PartialEq)]
pub struct FaceTag {
    /// Kernel face id (`sldprt.F<xt face>`).
    pub face: String,
    pub xt_face: i64,
    /// The number in `face` (`sldprt.F<number>`): the XT face id, except in a part put together from several transmits
    /// (imported bodies), whose XT face ids repeat from body to body and are renumbered there to stay unique.
    pub number: i64,
    /// Index into [`SldprtImport::parts`] of the part the face belongs to.
    pub part: usize,
    /// RGB, 0..1.
    pub colour: Option<[f64; 3]>,
    pub sw_id: Option<ir::SwFaceId>,
    /// Name of the feature `sw_id.feature` in the feature list.
    pub feature: Option<String>,
    /// Every feature tag on the face (see [`ir::IrFace::sw_ids`]).
    pub sw_ids: Vec<ir::SwFaceId>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct BodyTag {
    pub xt_body: i64,
    /// Density stored on the body (unit not established, see [`ir::IrBody::density`]).
    pub density: Option<f64>,
    pub last_feature: Option<i64>,
    /// The body's name (see [`SldprtImport::part_names`]).
    pub name: Option<String>,
}

impl SldprtImport {
    /// Parasolid modeller version of the transmit read, from the schema name `SCH_<modeller>_<schema>_<base>`: the number
    /// (e.g. 3301247) and its `major.minor` form (`33.01`).
    pub fn parasolid_version(&self) -> Option<(u32, String)> {
        parasolid_version(&self.schema)
    }
}

/// [`SldprtImport::parasolid_version`] of a schema name.
pub fn parasolid_version(schema: &str) -> Option<(u32, String)> {
    let n: u32 = schema.strip_prefix("SCH_")?.split('_').next()?.parse().ok()?;
    Some((n, format!("{}.{:02}", n / 100_000, (n / 1000) % 100)))
}

/// Only the metadata of a part file (no geometry is read): for a file whose body cannot be imported.
pub fn read_meta(bytes: &[u8]) -> Result<SwMeta, SldprtError> {
    let limits = Limits::default();
    Ok(meta::read(&container::open(bytes, &limits)?, &limits))
}

/// One tag per built face, in the order of `built.parts` and their `faces`. XT face ids repeat across the bodies of a
/// multi-body part and across transmits (every imported body is body 1 of its own transmit), so a face is looked up by
/// the transmit of its part (`part_ir[k]`: index into `irs` of `built.parts[k]`), its body and its face id.
fn tags(irs: &[&ir::Ir], part_ir: &[usize], built: &build::Built, meta: &SwMeta, names: &[Option<String>]) -> (Vec<FaceTag>, Vec<BodyTag>) {
    let mut faces: std::collections::HashMap<(usize, i64, i64), &ir::IrFace> = Default::default();
    let mut bodies = vec![];
    for (i, ir) in irs.iter().enumerate() {
        for b in ir.bodies.iter().filter(|b| b.kind == ir::BodyKind::Solid || (ir.import_sheets && b.kind == ir::BodyKind::Sheet)) {
            let name = built.parts.iter().zip(part_ir).position(|(p, &pi)| pi == i && p.body == b.id).and_then(|k| names.get(k).cloned().flatten());
            bodies.push(BodyTag { xt_body: b.id, density: b.density, last_feature: b.last_feature, name });
            for f in b.regions.iter().flat_map(|r| &r.shells).flat_map(|s| &s.faces) {
                faces.entry((i, b.id, f.id)).or_insert(f);
            }
        }
    }
    let mut out = vec![];
    for (k, p) in built.parts.iter().enumerate() {
        for (fid, xt) in p.faces.iter().zip(&p.face_xt) {
            let Some(f) = faces.get(&(part_ir.get(k).copied().unwrap_or(0), p.body, *xt)) else { continue };
            let feature = f.sw_id.as_ref().and_then(|s| meta.feature(s.feature)).map(|x| x.name.clone());
            let name = &built.body.face(*fid).name;
            let number = match &name.role {
                ck_topo::body::Role::Other(r) => r.strip_prefix('F').and_then(|n| n.parse().ok()).unwrap_or(*xt),
                _ => *xt,
            };
            out.push(FaceTag { face: name.id(), xt_face: *xt, number, part: k, colour: f.colour, sw_id: f.sw_id.clone(), feature, sw_ids: f.sw_ids.clone() });
        }
    }
    (out, bodies)
}

/// The name of each built part: the transmit's own body name (`own[k]`, an imported body), else, in a part of several
/// bodies, the name of the last feature that changed the body. One unnamed body stays unnamed (the part's name is its name).
fn part_names(irs: &[&ir::Ir], part_ir: &[usize], own: &[&str], parts: &[build::PartRead], meta: &SwMeta) -> Vec<Option<String>> {
    let several = parts.len() > 1;
    parts
        .iter()
        .enumerate()
        .map(|(k, p)| {
            let i = part_ir.get(k).copied().unwrap_or(0);
            let given = own.get(i).map(|s| s.trim()).filter(|s| !s.is_empty()).map(str::to_string);
            given.or_else(|| {
                let b = irs.get(i)?.bodies.iter().find(|b| b.id == p.body)?;
                let f = meta.feature(b.last_feature?)?;
                (several && !f.name.trim().is_empty()).then(|| f.name.trim().to_string())
            })
        })
        .collect()
}

/// Read a part file with the default limits. The last file read is remembered (by its length and a hash of its
/// bytes): opening a part asks for the same file more than once (the plain import, the history, the regenerated
/// part document), and the parse is the expensive part.
pub fn import_sldprt(bytes: &[u8]) -> Result<SldprtImport, SldprtError> {
    thread_local! {
        static LAST: std::cell::RefCell<Option<(u64, usize, Result<SldprtImport, SldprtError>)>> = const { std::cell::RefCell::new(None) };
    }
    // FNV-1a over 8-byte words (a hash of the content, not a signature: a collision would need the same length too)
    let mut h: u64 = 0xcbf29ce484222325;
    let mut chunks = bytes.chunks_exact(8);
    for c in &mut chunks {
        h = (h ^ u64::from_le_bytes(c.try_into().unwrap())).wrapping_mul(0x100000001b3);
        h ^= h >> 29;
    }
    for &b in chunks.remainder() {
        h = (h ^ b as u64).wrapping_mul(0x100000001b3);
    }
    if let Some(r) = LAST.with(|l| l.borrow().as_ref().filter(|e| e.0 == h && e.1 == bytes.len()).map(|e| e.2.clone())) {
        return r;
    }
    let r = import_sldprt_with(bytes, &Limits::default());
    LAST.with(|l| *l.borrow_mut() = Some((h, bytes.len(), r.clone())));
    r
}

pub fn import_sldprt_with(bytes: &[u8], limits: &Limits) -> Result<SldprtImport, SldprtError> {
    let c = container::open(bytes, limits)?;
    // a damaged block: the geometry's own is an error, any other a loud warning (the model is read without what it held)
    let live_geometry = |d: &container::Damage| d.is_geometry() && !d.name.contains("Ghost");
    let sound_partition = c.streams.iter().any(|s| s.name.contains("Partition") && !s.name.contains("Ghost"));
    // (the geometry of the configuration the file was saved in; of the first when the file names none)
    let own = format!("Config-{}-", meta::active_config(&c, limits).unwrap_or(0));
    if let Some(d) = c.damaged.iter().find(|d| live_geometry(d) && (d.name.contains(&own) || !sound_partition)) {
        let more = c.damaged.len() - 1;
        return Err(SldprtError::new(
            "container.corrupt",
            format!("the file is damaged: block `{}`, which holds the model's geometry, cannot be read ({}){}", d.name, d.why, if more > 0 { format!("; {more} more block(s) are damaged or missing") } else { String::new() }),
        ));
    }
    let mut r = import_container(&c, limits)?;
    for d in &c.damaged {
        r.notes.push(format!("WARNING: the file is damaged: block `{}` ({}); the part was read without it, so its {} may be incomplete", d.name, d.why, if d.is_geometry() { "geometry" } else { "feature history, properties or preview" }));
    }
    Ok(r)
}

/// Whether a partition transmit with sheet bodies and no solid is imported as surfaces. Not a ghost partition when the
/// free-standing part transmits (ranked before it) hold a solid: a part whose geometry is an imported body has an empty live
/// partition, its solid in the part transmits of the feature bodies and a ghost partition holding only a small template
/// sheet, which would otherwise be taken as the part.
fn sheets_from_partition(stream: &str, solid_faces: usize, sheet_faces: usize, part_solid: bool) -> bool {
    solid_faces == 0 && sheet_faces > 0 && !(stream.contains("Ghost") && part_solid)
}

fn import_container(c: &container::Container, limits: &Limits) -> Result<SldprtImport, SldprtError> {
    let ts = c.transmits(limits)?;
    if ts.is_empty() {
        // (an old save whose body stream does not decompress: that is the reason)
        if let Some((name, e)) = c.body_stream_errors(limits).into_iter().next() {
            return Err(SldprtError::new("container.corrupt", format!("the body stream `{name}` of this old save cannot be read: {e}")));
        }
        return Err(SldprtError::new("container.no_parasolid", "no Parasolid transmit found in the file"));
    }
    // (the deltas are not bodies; they are kept with the import for the feature states, see `states`)
    let deltas: Vec<container::Transmit> = ts.iter().filter(|t| t.kind == TransmitKind::Deltas).cloned().collect();
    // the configuration the file was saved in: its partition is the part, and its imported bodies when that is empty
    let active = meta::active_config(c, limits);
    let cand = Candidates::of(ts, active);
    let (parts, ghosts): (Vec<_>, Vec<_>) = cand.rest.into_iter().partition(|t| t.kind == TransmitKind::Part);
    let chain = |x: &[container::Transmit], y: &[container::Transmit], z: &[container::Transmit]| -> Vec<container::Transmit> { x.iter().chain(y).chain(z).cloned().collect() };
    if cand.other.is_empty() {
        let mut r = import_from(c, limits, &chain(&cand.own, &parts, &ghosts), &deltas, cand.config)?;
        // (partitions of several configurations and none named as the saved one: the choice is a guess, and is said)
        let mut configs: Vec<Option<u32>> = cand.own.iter().map(|t| meta::config_of(&t.stream)).collect();
        configs.sort_unstable();
        configs.dedup();
        if cand.config.is_none() && configs.len() > 1 {
            r.notes.push(format!("the file holds {} configurations and does not say which one it was saved in: the body shown is the one of `{}`", configs.len(), r.stream));
        }
        return Ok(r);
    }
    // a file with partitions of other configurations: they come after the saved configuration's partition and its imported
    // bodies, and before the ghost partitions (a ghost partition's template sheet is the part only when nothing else is)
    let own = import_from(c, limits, &chain(&cand.own, &parts, &[]), &deltas, cand.config);
    if own.is_ok() {
        return own;
    }
    // nothing found for the saved configuration: the body of another configuration, said loudly, rather than no part
    if let Ok(mut r) = import_from(c, limits, &cand.other, &deltas, None) {
        r.notes.push(format!("WARNING: no body was found for the configuration the file was saved in{}; the body shown is the one of another configuration (`{}`)", active.map_or(String::new(), |a| format!(" (`Config-{a}`)")), r.stream));
        return Ok(r);
    }
    import_from(c, limits, &chain(&[], &parts, &ghosts), &deltas, cand.config).or(own)
}

/// The part from the transmits `ts`, tried in their order (see [`Candidates`]); `config` is the configuration whose imported
/// bodies are the part when no partition gives one.
fn import_from(c: &container::Container, limits: &Limits, ts: &[container::Transmit], deltas: &[container::Transmit], config: Option<u32>) -> Result<SldprtImport, SldprtError> {
    let mut first_err: Option<SldprtError> = None;
    let note_err = |e: SldprtError, first_err: &mut Option<SldprtError>| {
        if first_err.is_none() {
            *first_err = Some(e);
        }
    };
    // 1. the live partition (most faces wins; the others only if it fails)
    let mut parts: Vec<(ir::Ir, usize, String, String)> = vec![];
    let mut nonsolid = 0usize;
    for t in ts {
        let attempt = (|| {
            let x = xt::read_xt(&t.data, limits)?;
            let ir = ir::extract(&x, limits)?;
            Ok::<_, SldprtError>((ir, x.nodes.len()))
        })();
        match attempt {
            Ok((mut ir, n)) => {
                nonsolid += ir.bodies.iter().filter(|b| b.kind != ir::BodyKind::Solid).count();
                if t.kind == TransmitKind::Part {
                    parts.push((ir, n, t.stream.clone(), t.name.clone()));
                    continue;
                }
                // a file with sheet bodies and no solid: the sheets come in as surfaces
                let part_solid = parts.iter().any(|p| p.0.solid_faces() > 0);
                ir.import_sheets = sheets_from_partition(&t.stream, ir.solid_faces(), ir.sheet_faces(), part_solid);
                if ir.solid_faces() == 0 && !ir.import_sheets {
                    continue;
                }
                match build::build(&[&ir], limits) {
                    Ok(mut built) => {
                        let sheets = built.parts.iter().filter(|p| p.sheet && !p.faces.is_empty()).count();
                        if ir.import_sheets {
                            let wires = ir.bodies.iter().filter(|b| b.kind == ir::BodyKind::Wire).count();
                            built.notes.push(format!("{sheets} sheet bodies imported as surfaces: the file holds no solid, so the part has an area and no volume"));
                            if wires > 0 {
                                built.notes.push(format!("{wires} wire (curve) bodies are not imported"));
                            }
                        }
                        let meta = meta::read(c, limits);
                        let part_ir = vec![0; built.parts.len()];
                        let names = part_names(&[&ir], &part_ir, &[], &built.parts, &meta);
                        let (face_tags, body_tags) = tags(&[&ir], &part_ir, &built, &meta, &names);
                        return Ok(SldprtImport { sw_mass: meta.mass, body: built.body, solids: built.solids, sheets, container: c.kind, schema: ir.schema.clone(), stream: t.stream.clone(), unit_scale: build::SCALE, approx: built.approx, notes: built.notes, nodes: n, parts: built.parts, part_names: names, meta, face_tags, body_tags, sketches: sketch::read_config(c, limits, &t.stream).ok(), states: states::Raw::of(c, t, deltas, limits).map(std::sync::Arc::new) });
                    }
                    Err(e) => note_err(e, &mut first_err),
                }
            }
            Err(e) => note_err(e, &mut first_err),
        }
    }
    // 2. an empty partition: the imported bodies (an imported body has no state of its own, so a part that is nothing but
    // imported bodies has an empty live partition). They live in the `FeatureBodies` streams, one set per configuration: the
    // ones of the saved configuration are the part. The part transmits of other streams (the support snapshots and profile
    // sheets nested in the feature stream, the configuration objects) are not bodies of the part and are never taken
    let imported = |p: &&(ir::Ir, usize, String, String)| p.2.contains("FeatureBodies") && p.0.solid_faces() > 0;
    // (no configuration named by the file: the lowest-numbered one that has imported bodies)
    let config = config.or_else(|| parts.iter().filter(imported).filter_map(|p| meta::config_of(&p.2)).min());
    let taken: Vec<&(ir::Ir, usize, String, String)> = parts.iter().filter(imported).filter(|p| meta::config_of(&p.2).is_none_or(|n| Some(n) == config)).collect();
    let irs: Vec<&ir::Ir> = taken.iter().map(|p| &p.0).collect();
    let mut body_err: Option<SldprtError> = None;
    if !irs.is_empty() {
        match build_bodies(&irs, limits) {
            Ok((mut built, kept_at, part_ir, left_out)) => {
                let kept: Vec<&ir::Ir> = kept_at.iter().map(|&k| irs[k]).collect();
                let own: Vec<&str> = kept_at.iter().map(|&k| taken[k].3.as_str()).collect();
                let sheets = 0;
                built.notes.push(format!("live partition is empty; {} solid feature body transmit(s) taken", kept.len()));
                if let Some((k, e)) = left_out.first() {
                    let which = Some(taken[*k].3.trim()).filter(|s| !s.is_empty()).map_or(String::new(), |s| format!(" `{s}`"));
                    built.notes.push(format!("WARNING: {} of {} imported bodies could not be built and are left out, so the part is incomplete (the first{which}: {e})", left_out.len(), irs.len()));
                }
                let n = taken.iter().map(|p| p.1).sum();
                let meta = meta::read(c, limits);
                let names = part_names(&kept, &part_ir, &own, &built.parts, &meta);
                let (face_tags, body_tags) = tags(&kept, &part_ir, &built, &meta, &names);
                return Ok(SldprtImport { sw_mass: meta.mass, body: built.body, solids: built.solids, sheets, container: c.kind, schema: kept[0].schema.clone(), stream: taken[0].2.clone(), unit_scale: build::SCALE, approx: built.approx, notes: built.notes, nodes: n, parts: built.parts, part_names: names, meta, face_tags, body_tags, sketches: sketch::read_config(c, limits, &taken[0].2).ok(), states: None });
            }
            Err(e) => body_err = Some(e),
        }
    }
    if nonsolid > 0 && body_err.is_none() && first_err.as_ref().is_none_or(|e| e.code == "xt.empty" || e.code == "unsupported.body") {
        return Err(SldprtError::new("unsupported.body", format!("no solid body in the file: it holds {nonsolid} sheet / wire body(ies), which are not imported")));
    }
    Err(final_error(first_err, body_err, irs.len()).unwrap_or_else(|| SldprtError::new("container.no_parasolid", "no usable Parasolid transmit")))
}

/// The imported bodies `irs` built into one part, each on its own and then put together (the bodies share nothing; one
/// body that does not build must not take the others with it: it is left out and returned with its error and its index
/// in `irs`). Returns the build, the indexes in `irs` of the bodies kept, and for each part of the build the position
/// (in the kept list) of the body it came from.
///
/// Every transmit numbers its faces from the same start, so the face ids of the bodies would repeat: the first body keeps
/// its XT face numbers and each later body's are shifted past the highest number used before it, which keeps every face id
/// of the part unique (`PartRead::face_xt` and `FaceTag::xt_face` keep the file's number).
#[allow(clippy::type_complexity)]
fn build_bodies(irs: &[&ir::Ir], limits: &Limits) -> Result<(build::Built, Vec<usize>, Vec<usize>, Vec<(usize, SldprtError)>), SldprtError> {
    let mut out: Option<build::Built> = None;
    let mut kept: Vec<usize> = vec![];
    let mut part_ir: Vec<usize> = vec![];
    let mut left_out = vec![];
    // the highest face number given so far
    let mut top: i64 = 0;
    for (k, ir) in irs.iter().enumerate() {
        match build::build(&[*ir], limits) {
            Ok(mut b) => {
                let shift = if kept.is_empty() { 0 } else { top };
                for p in &b.parts {
                    for (fid, xt) in p.faces.iter().zip(&p.face_xt) {
                        let n = xt.saturating_add(shift);
                        top = top.max(n);
                        if shift != 0 && fid.idx() < b.body.faces.len() {
                            let f = &mut b.body.faces[fid.idx()];
                            f.name = ck_topo::body::FaceName::other(&f.name.feature.clone(), &format!("F{n}"));
                        }
                    }
                    // (a refused face has a number too: the next body starts past it)
                    top = p.refused.iter().map(|r| r.0.saturating_add(shift)).fold(top, i64::max);
                }
                part_ir.extend(std::iter::repeat_n(kept.len(), b.parts.len()));
                kept.push(k);
                match &mut out {
                    None => out = Some(b),
                    Some(o) => {
                        // (`append` offsets the ids: the faces of the part follow the ones already there)
                        let first = o.body.faces.len() as u32;
                        o.body.append(&b.body);
                        o.solids += b.solids;
                        o.approx.extend(b.approx);
                        o.notes.extend(b.notes);
                        for mut p in b.parts {
                            p.faces.iter_mut().for_each(|f| f.0 += first);
                            o.parts.push(p);
                        }
                    }
                }
            }
            Err(e) => left_out.push((k, e)),
        }
    }
    match out {
        Some(b) => Ok((b, kept, part_ir, left_out)),
        None => Err(left_out.into_iter().next().map_or_else(|| SldprtError::new("unsupported.body", "no imported body to build"), |x| x.1)),
    }
}

/// The error of a file that gave no body. An empty live partition is the reason only when the file holds no imported body
/// either: where `tried` bodies were found and did not build, their error is the one to report (the partition's own error,
/// when it is another than being empty, stays the first).
fn final_error(partition: Option<SldprtError>, bodies: Option<SldprtError>, tried: usize) -> Option<SldprtError> {
    match (partition, bodies) {
        (Some(p), _) if p.code != "xt.empty" => Some(p),
        (_, Some(mut b)) => {
            b.message = format!("{} (the live partition holds no body; the {tried} imported body transmit(s) of the file were read instead)", b.message);
            Some(b)
        }
        (p, None) => p,
    }
}

/// The transmits of a file that can hold the part, in the order they are tried.
///
/// A file keeps one live partition per configuration (`Config-N-Partition`), and the part is the one of the configuration
/// the file was saved in ([`meta::active_config`]); the partitions of the other configurations are other shapes of the part
/// (a suppressed feature, other dimensions). Never the part:
/// * `Config-N-StockBodies`: the source body of an inserted or mirrored part, under a partition header;
/// * anything under `VirtualComp/`: the parts an assembly holds inside itself (each a file of its own);
/// * the part transmits of the feature stream (`Config-N-ResolvedFeatures`): snapshots of supports and profile sheets (they
///   are left to [`import_from`], which takes imported bodies from the `FeatureBodies` streams only).
struct Candidates {
    /// The live partition(s) of the saved configuration, largest first.
    own: Vec<container::Transmit>,
    /// The live partitions of the other configurations, largest first: a last resort, reported as such.
    other: Vec<container::Transmit>,
    /// The free-standing part transmits (the imported bodies are among them) and the ghost partitions.
    rest: Vec<container::Transmit>,
    /// The configuration of `own` (`None`: the file names none and has partitions of several, see [`Candidates::of`]).
    config: Option<u32>,
}

impl Candidates {
    /// `active`: the configuration the file names as saved. Where it names none (old files), a file whose live partitions
    /// are all of one configuration has that one; with several, every partition is tried, the largest first, as before the
    /// configurations were told apart.
    fn of(ts: Vec<container::Transmit>, active: Option<u32>) -> Candidates {
        let foreign = |t: &container::Transmit| t.stream.contains("VirtualComp") || (t.kind == TransmitKind::Partition && t.stream.contains("StockBodies"));
        let live = |t: &container::Transmit| t.kind == TransmitKind::Partition && !t.stream.contains("Ghost");
        let ts: Vec<container::Transmit> = ts.into_iter().filter(|t| matches!(t.kind, TransmitKind::Partition | TransmitKind::Part) && !foreign(t)).collect();
        let mut configs: Vec<Option<u32>> = ts.iter().filter(|t| live(t)).map(|t| meta::config_of(&t.stream)).collect();
        configs.sort_unstable();
        configs.dedup();
        let config = match (active, configs.as_slice()) {
            (Some(a), _) => Some(a),
            (None, [one]) => *one,
            (None, _) => None,
        };
        let (mut lives, mut rest): (Vec<_>, Vec<_>) = ts.into_iter().partition(|t| live(t));
        lives.sort_by(|a, b| b.data.len().cmp(&a.data.len()));
        rest.sort_by(|a, b| b.data.len().cmp(&a.data.len()));
        // (a partition whose stream names no configuration belongs to the file as a whole)
        let (own, other): (Vec<_>, Vec<_>) = lives.into_iter().partition(|t| config.is_none() || meta::config_of(&t.stream).is_none_or(|n| Some(n) == config));
        Candidates { own, other, rest, config }
    }
}

#[cfg(test)]
mod tests {
    use super::{build_bodies, container, final_error, ir, sheets_from_partition, xt, Candidates, Limits, SldprtError, TransmitKind};

    /// The solid of the cube fixture as an imported body would hold it.
    fn cube() -> ir::Ir {
        let lim = Limits::default();
        let bytes = std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/fixtures/sw2022_cube_10mm.sldprt")).unwrap();
        let c = container::open(&bytes, &lim).unwrap();
        let ts = c.transmits(&lim).unwrap();
        let t = ts.iter().find(|t| t.kind == container::TransmitKind::Partition && !t.stream.contains("Ghost")).unwrap();
        ir::extract(&xt::read_xt(&t.data, &lim).unwrap(), &lim).unwrap()
    }

    #[test]
    fn many_imported_bodies_make_one_part_and_a_body_that_does_not_build_is_left_out() {
        let lim = Limits::default();
        let good = cube();
        // a part of nothing but imported bodies (an assembly saved as a part): more bodies than the build's split key holds
        // on a 32-bit target
        let irs: Vec<&ir::Ir> = (0..7).map(|_| &good).collect();
        let (built, kept, part_ir, left_out) = build_bodies(&irs, &lim).unwrap();
        assert_eq!((built.solids, kept.len(), left_out.len(), built.parts.len()), (7, 7, 0, 7));
        assert_eq!(part_ir, (0..7).collect::<Vec<_>>());
        // the seven bodies number their faces alike in the file: in the part every face id is its own, the first body's
        // are the file's and each face is still known by the file's number
        let ids: std::collections::HashSet<String> = built.body.face_ids().map(|f| built.body.face(f).name.id()).collect();
        assert_eq!(ids.len(), 42, "face ids repeat");
        for (fid, xt) in built.parts[0].faces.iter().zip(&built.parts[0].face_xt) {
            assert_eq!(built.body.face(*fid).name.id(), format!("sldprt.F{xt}"));
        }
        assert_eq!(built.parts[6].face_xt, built.parts[0].face_xt);
        // names: the transmit's own name where it has one, else the feature that last changed the body
        let meta = super::meta::read(&container::open(&std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/fixtures/sw2022_cube_10mm.sldprt")).unwrap(), &lim).unwrap(), &lim);
        let own = ["Frame", "", " Drum ", "", "", "", ""];
        let names = super::part_names(&irs, &part_ir, &own, &built.parts, &meta);
        assert_eq!(names[0].as_deref(), Some("Frame"));
        assert_eq!(names[2].as_deref(), Some("Drum"));
        let last = good.bodies.iter().find(|b| b.id == built.parts[1].body).and_then(|b| b.last_feature).and_then(|f| meta.feature(f)).map(|f| f.name.clone());
        assert_eq!(names[1], last);
        let (tags, bodies) = super::tags(&irs, &part_ir, &built, &meta, &names);
        assert_eq!(tags.len(), 42);
        assert!(tags.iter().all(|t| t.face == format!("sldprt.F{}", t.number)));
        assert_eq!(tags.iter().map(|t| t.face.clone()).collect::<std::collections::HashSet<_>>().len(), 42);
        assert_eq!(tags.iter().filter(|t| t.part == 6).count(), 6);
        assert_eq!((bodies.len(), bodies[0].name.as_deref(), bodies[2].name.as_deref()), (7, Some("Frame"), Some("Drum")));
        assert_eq!(built.body.num_faces(), 42);
        let vol = ck_topo::mass::mass_props(&built.body).volume;
        assert!((vol - 7000.0).abs() < 1e-6, "{vol}");
        // every part names its own six faces of the one body
        let mut seen = std::collections::HashSet::new();
        for p in &built.parts {
            assert_eq!(p.faces.len(), 6);
            assert!(p.faces.iter().all(|f| f.idx() < 42 && seen.insert(*f)));
        }
        // a body with no face to build among them: the others come in, and it is reported
        let bad = ir::Ir { bodies: vec![], ..good.clone() };
        let (built, kept, part_ir, left_out) = build_bodies(&[&good, &bad, &good], &lim).unwrap();
        assert_eq!((built.solids, kept.clone(), part_ir, built.body.num_faces()), (2, vec![0, 2], vec![0, 1], 12));
        assert_eq!(left_out.len(), 1);
        assert_eq!(left_out[0].0, 1);
        // nothing builds: the first body's error
        assert!(build_bodies(&[&bad], &lim).is_err());
    }

    fn transmit(stream: &str, kind: TransmitKind, len: usize) -> container::Transmit {
        container::Transmit { stream: stream.into(), kind, name: String::new(), data: vec![0; len] }
    }

    #[test]
    fn the_partition_of_the_saved_configuration_is_the_part() {
        use TransmitKind::{Deltas, Part, Partition};
        let names = |v: &[container::Transmit]| v.iter().map(|t| t.stream.clone()).collect::<Vec<_>>();
        let file = || {
            vec![
                transmit("Contents/Config-0-Partition", Partition, 900),
                transmit("Contents/Config-0-Partition", Deltas, 50),
                transmit("Contents/Config-3-Partition", Partition, 400),
                transmit("Contents/Config-3-StockBodies", Partition, 5000),
                transmit("Contents/Config-0-GhostPartition", Partition, 300),
                transmit("Contents/Config-3-ResolvedFeatures", Part, 700),
                transmit("Config-3-FeatureBodies/LocalBodies", Part, 100),
                transmit("VirtualComp/inner-sldprt/Contents/Config-3-Partition", Partition, 9000),
            ]
        };
        // the saved configuration is 3: its partition, though a smaller one than configuration 0's; the stock body and the
        // part an assembly holds inside itself are not candidates at all
        let c = Candidates::of(file(), Some(3));
        assert_eq!(names(&c.own), ["Contents/Config-3-Partition"]);
        assert_eq!(names(&c.other), ["Contents/Config-0-Partition"]);
        assert_eq!(names(&c.rest), ["Contents/Config-3-ResolvedFeatures", "Contents/Config-0-GhostPartition", "Config-3-FeatureBodies/LocalBodies"]);
        assert_eq!(c.config, Some(3));
        // a file that names no saved configuration and has partitions of several: all of them, the largest first
        let c = Candidates::of(file(), None);
        assert_eq!(names(&c.own), ["Contents/Config-0-Partition", "Contents/Config-3-Partition"]);
        assert!(c.other.is_empty() && c.config.is_none());
        // ... and with partitions of one configuration only, that one is the configuration (whatever its number)
        let one: Vec<_> = file().into_iter().filter(|t| !t.stream.contains("Config-0-Partition")).collect();
        let c = Candidates::of(one, None);
        assert_eq!((names(&c.own), c.config), (vec!["Contents/Config-3-Partition".to_string()], Some(3)));
        // the saved configuration has no partition: the others are the last resort, not the part
        let c = Candidates::of(file(), Some(7));
        assert!(c.own.is_empty());
        assert_eq!(names(&c.other), ["Contents/Config-0-Partition", "Contents/Config-3-Partition"]);
    }

    #[test]
    fn the_error_of_the_imported_bodies_is_not_hidden_by_the_empty_partition() {
        let empty = || Some(SldprtError::new("xt.empty", "no BODY node in the partition"));
        let body = || Some(SldprtError::new("geometry.unsupported", "face 7: surface not built"));
        // bodies were found and did not build: that is the reason, with the empty partition named
        let e = final_error(empty(), body(), 77).unwrap();
        assert_eq!(e.code, "geometry.unsupported");
        assert!(e.message.starts_with("face 7: surface not built") && e.message.contains("77 imported body"), "{}", e.message);
        // no partition error at all (every partition transmit held only bodies that are not solid)
        assert_eq!(final_error(None, body(), 1).unwrap().code, "geometry.unsupported");
        // no imported body: the empty partition is the reason
        assert_eq!(final_error(empty(), None, 0).unwrap().code, "xt.empty");
        // a partition that failed for a reason of its own keeps it
        let own = Some(SldprtError::new("topology.open", "the shell is open"));
        assert_eq!(final_error(own, body(), 3).unwrap().code, "topology.open");
        assert!(final_error(None, None, 0).is_none());
    }

    #[test]
    fn a_ghost_sheet_does_not_hide_an_imported_solid() {
        // empty live partition, solid in a part transmit, sheet in the ghost: the ghost's sheet is not the part
        assert!(!sheets_from_partition("Contents/Config-0-GhostPartition", 0, 1, true));
        // a ghost sheet with no solid anywhere is still read (last resort), and so is a live partition of sheets
        assert!(sheets_from_partition("Contents/Config-0-GhostPartition", 0, 1, false));
        assert!(sheets_from_partition("Contents/Config-0-Partition", 0, 11, true));
        assert!(sheets_from_partition("Contents/Config-0-Partition", 0, 11, false));
        // a partition with a solid, or with no sheet, is not a sheet import
        assert!(!sheets_from_partition("Contents/Config-0-Partition", 6, 1, false));
        assert!(!sheets_from_partition("Contents/Config-0-GhostPartition", 0, 0, false));
    }
}
