//! A Parasolid XT part file on its own: neutral binary (`.x_b`) or text (`.x_t`), without a SolidWorks container.
//!
//! Both carry the same node stream ([`crate::xt`]) behind a text preamble (`**PART1; .. **PART2; .. **PART3; ..
//! **END_OF_HEADER***`, XT Format Reference, "Common header"); the preamble is optional here. The bodies are built as for a
//! part file ([`crate::ir`], [`crate::build`]). Whatever would need a guess is refused: assemblies (their parts would have
//! to be placed by the instance transforms), partition and deltas files, typed and bare binary, and base schemas other
//! than 13006.

use crate::build::{self, Approx, PartRead};
use crate::error::{Limits, SldprtError, R};
use crate::{ir, meta::SwMeta, xt, BodyTag, FaceTag};
use ck_topo::body::{Body, FaceName};

/// How far into a file the end of the text preamble is looked for.
const MAX_PREAMBLE: usize = 64 * 1024;

#[derive(Debug, Clone)]
pub struct XtImport {
    pub body: Body,
    pub solids: usize,
    /// Sheet bodies, built as open surfaces.
    pub sheets: usize,
    /// The file was a text transmit (`.x_t`).
    pub text: bool,
    pub schema: String,
    pub nodes: usize,
    pub approx: Vec<Approx>,
    /// What was skipped, and anything else worth telling.
    pub notes: Vec<String>,
    pub parts: Vec<PartRead>,
    /// The name of each entry of `parts`, where the body has one.
    pub part_names: Vec<Option<String>>,
    pub face_tags: Vec<FaceTag>,
    pub body_tags: Vec<BodyTag>,
}

/// The node stream of the file and whether it is text.
fn stream(bytes: &[u8]) -> R<(&[u8], bool)> {
    let bad = |m: &str| Err(SldprtError::new("xt.header", m));
    let mut s = bytes;
    if s.starts_with(b"**") {
        const END: &[u8] = b"**END_OF_HEADER";
        let head = &s[..s.len().min(MAX_PREAMBLE)];
        let Some(at) = head.windows(END.len()).position(|w| w == END) else { return bad("This file is not complete: its text header never ends.") };
        let Some(nl) = s[at..].iter().position(|&c| c == b'\n') else { return bad("This file is not complete: it ends inside its header.") };
        s = &s[at + nl + 1..];
    }
    match s {
        [b'P', b'S', 0, 0, ..] => Ok((s, false)),
        [b'P', b'S', ..] => bad("This is a machine-specific form of Parasolid binary that cannot be read. Export the part again as .x_t or .x_b."),
        [b'B', ..] => bad("This is a machine-specific form of Parasolid binary that cannot be read. Export the part again as .x_t or .x_b."),
        [b'T', ..] => Ok((s, true)),
        _ => bad("This is not a Parasolid file (.x_t or .x_b)."),
    }
}

/// Read a bare `.x_t` / `.x_b` file (told apart by content) with the default limits.
pub fn import_xt(bytes: &[u8]) -> R<XtImport> {
    import_xt_with(bytes, &Limits::default())
}

pub fn import_xt_with(bytes: &[u8], limits: &Limits) -> R<XtImport> {
    read(bytes, limits).map_err(plain)
}

/// The message of a refusal as a user reads it (it is shown as is); the code is unchanged.
fn plain(mut e: SldprtError) -> SldprtError {
    e.message = match e.code {
        // (these are written for the user where they are raised)
        "xt.header" | "unsupported.partition" | "unsupported.assembly" | "limit.file" => return e,
        "xt.schema" => format!("This Parasolid file is in a format version that cannot be read. Export it again from your CAD program, or export STEP instead. (Detail: {})", e.message),
        "xt.empty" => "This file holds no solid or surface bodies.".to_string(),
        c if c.starts_with("limit.") => format!("This file is too large or too complex to read. (Detail: {})", e.message),
        c if c.starts_with("xt.") => format!("This file is damaged or incomplete and cannot be read. (Detail: {})", e.message),
        _ => format!("No body in this file could be read. Try exporting STEP instead. (Detail: {})", e.message),
    };
    e
}

fn read(bytes: &[u8], limits: &Limits) -> R<XtImport> {
    if bytes.len() > limits.max_file {
        return Err(SldprtError::new("limit.file", "This file is too large to read."));
    }
    let (s, text) = stream(bytes)?;
    let x = if text { xt::read_xt_text(s, limits)? } else { xt::read_xt(s, limits)? };
    if x.partition || x.modeller.contains("deltas") {
        return Err(SldprtError::new("unsupported.partition", "This is a Parasolid partition file, not a part. Export the part as .x_t or .x_b."));
    }
    // (10 ASSEMBLY, 11 INSTANCE: the bodies of an assembly are in their own coordinates)
    if x.nodes.values().any(|n| n.ty == 10 || n.ty == 11) {
        return Err(SldprtError::new("unsupported.assembly", "This file is an assembly, which cannot be imported yet. Export each part on its own, or all the bodies as one part."));
    }
    xt::check_read_fields(&x)?;
    let mut ir = ir::extract(&x, limits)?;
    ir.import_sheets = true;
    let mut built = build::build(&[&ir], limits)?;
    number_faces(&mut built);
    let names = ir::body_names(&x);
    let part_names: Vec<Option<String>> = built.parts.iter().map(|p| names.get(&p.body).cloned()).collect();
    let part_ir = vec![0; built.parts.len()];
    let (face_tags, body_tags) = crate::tags(&[&ir], &part_ir, &built, &SwMeta::default(), &part_names);
    let sheets = built.parts.iter().filter(|p| p.sheet && !p.faces.is_empty()).count();
    Ok(XtImport { body: built.body, solids: built.solids, sheets, text, schema: x.schema_id.clone(), nodes: x.nodes.len(), approx: built.approx, notes: built.notes, parts: built.parts, part_names, face_tags, body_tags })
}

/// Name the faces `xt.F<n>`: `n` is the face's XT node id, moved past the numbers already taken where the ids of one body
/// repeat another's (every body numbers its own).
fn number_faces(built: &mut build::Built) {
    let mut used = std::collections::HashSet::new();
    let mut top = built.parts.iter().flat_map(|p| p.face_xt.iter().copied()).max().unwrap_or(0);
    for p in &built.parts {
        // (a face split into several kernel faces keeps one number)
        let mut own = std::collections::HashMap::new();
        for (&fid, &id) in p.faces.iter().zip(&p.face_xt) {
            let n = *own.entry(id).or_insert_with(|| {
                if used.insert(id) {
                    id
                } else {
                    top = top.saturating_add(1);
                    used.insert(top);
                    top
                }
            });
            built.body.faces[fid.idx()].name = FaceName::other("xt", &format!("F{n}"));
        }
    }
}

#[cfg(test)]
#[path = "xtfile_tests.rs"]
mod tests;
