//! The safety guard: regenerate the written features with the kernel and compare the result with the body the ASM
//! reader builds from the same file. A history whose volume or box differs beyond the tolerance is marked
//! [`Verdict::Unverified`] with the delta, so the app never shows a history as the design's when it is not.
//!
//! The idea is Dutchman's `guard.rs` (Apache-2.0: a carried history that cannot be the stored solid is not trusted),
//! done here with the real kernel instead of an estimate from the sketch areas.

use ck_model::Part;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_topo::body::Body;
use serde_json::Value;

use crate::FeatureImport;

/// A body's volume (mm^3) and box (mm), the whole of its lumps together.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Measure {
    pub volume: f64,
    pub min: [f64; 3],
    pub max: [f64; 3],
    /// How many solids (lumps).
    pub solids: usize,
    /// How many of the file's bodies the ASM reader could not build whole (faces on surfaces it does not import, a body it
    /// refused): the measure is then of part of the design only. 0 for a history's body.
    pub unread: usize,
}

/// The volume may differ by this fraction of the reference (tessellation-free integrals of both bodies).
pub const VOLUME_TOLERANCE: f64 = 2e-3;
/// Each side of the box may differ by this many mm plus [`BOX_TOLERANCE_REL`] of the box diagonal.
pub const BOX_TOLERANCE_MM: f64 = 0.01;
pub const BOX_TOLERANCE_REL: f64 = 1e-4;

/// The result of the guard.
#[derive(Clone, Debug, PartialEq)]
pub enum Verdict {
    /// The regenerated history has the volume and box of the imported body.
    Verified,
    /// It does not (or could not be compared): the history is shown for reference only. The reason is in the check.
    Unverified,
}

/// What the guard found.
#[derive(Clone, Debug)]
pub struct Check {
    pub verdict: Verdict,
    /// The imported body (the reference), when it could be built.
    pub reference: Option<Measure>,
    /// The regenerated history's body, when it built one.
    pub history: Option<Measure>,
    /// `(history - reference) / reference` of the volume.
    pub volume_delta: Option<f64>,
    /// The largest difference of a box side (mm).
    pub box_delta: Option<f64>,
    /// Why it is unverified, in one line.
    pub reason: Option<String>,
    /// The regeneration errors (`feature id: code`).
    pub errors: Vec<String>,
}

impl Check {
    fn unverified(reason: impl Into<String>) -> Check {
        Check {
            verdict: Verdict::Unverified,
            reference: None,
            history: None,
            volume_delta: None,
            box_delta: None,
            reason: Some(reason.into()),
            errors: Vec::new(),
        }
    }
}

/// The volume and box of the design bodies the ASM reader builds from the file (the app's default import).
pub fn measure_import(bytes: &[u8]) -> Result<Measure, String> {
    let imp = std::panic::catch_unwind(|| {
        let imp = ck_asm::import::import_f3d(bytes, &ck_asm::import::ImportOptions::default()).map_err(|e| e.to_string())?;
        let sorted = imp.sort();
        let mut m = measure(&sorted.solid);
        if m.solids == 0 {
            return Err("the file's design has no closed solid to compare with".to_string());
        }
        m.unread = imp.bodies.iter().filter(|b| b.faces_built < b.faces_total || b.error.is_some()).count();
        Ok::<Measure, String>(m)
    })
    .map_err(|_| "reading the body panicked".to_string())??;
    Ok(imp)
}

/// The reference of each design of a file, in the order `ck_f3d_design::decode_bytes` gives the designs: the documents of an
/// `.f3z` package are each read on their own (a package's designs are separate documents with body blobs of their own), so a
/// package design is compared with its own body; any other file is one document.
pub fn measure_documents(bytes: &[u8]) -> Vec<Result<Measure, String>> {
    match documents(bytes) {
        Ok(docs) => docs.iter().map(|d| measure_import(d)).collect(),
        Err(e) => vec![Err(e)],
    }
}

/// The documents of a file in the order `ck_f3d_design::decode_bytes` gives the designs: each `.f3d` of an `.f3z` package,
/// else the file itself.
pub fn documents(bytes: &[u8]) -> Result<Vec<Vec<u8>>, String> {
    if bytes.starts_with(b"PK")
        && let Ok(archive) = ck_asm::zip::Archive::new(bytes)
    {
        let docs: Vec<&ck_asm::zip::Entry> = archive.entries().iter().filter(|e| e.name.to_lowercase().ends_with(".f3d")).collect();
        if !docs.is_empty() {
            return docs.into_iter().map(|e| archive.read(e).map_err(|err| err.to_string())).collect();
        }
    }
    Ok(vec![bytes.to_vec()])
}

/// The volume and box of the valid solids of a design's history blob (`.smbh` bytes) right after its history state `n`;
/// `None` when the state has no closed solid or a body that does not build whole.
pub fn measure_state(smbh: &[u8], n: i64) -> Option<Measure> {
    std::panic::catch_unwind(|| {
        let blob = ck_asm::container::Blob { entry: "design.smbh".into(), guid: String::new(), history: true, data: smbh.to_vec() };
        let imp = ck_asm::import::import_blobs(&[blob], &ck_asm::import::ImportOptions { state: Some(n), ..Default::default() }).ok()?;
        if imp.bodies.iter().any(|b| b.faces_built < b.faces_total || b.error.is_some()) {
            return None;
        }
        let m = measure(&imp.sort().solid);
        (m.solids > 0).then_some(m)
    })
    .ok()
    .flatten()
}

/// How many valid solids a history blob (`.smbh` bytes) has right after its state `n` (as `importBody` of format `f3d`
/// brings in and names them); `None` when the state cannot be read.
pub fn state_solids(smbh: &[u8], n: i64) -> Option<usize> {
    std::panic::catch_unwind(|| {
        let blob = ck_asm::container::Blob { entry: "design.smbh".into(), guid: String::new(), history: true, data: smbh.to_vec() };
        let imp = ck_asm::import::import_blobs(&[blob], &ck_asm::import::ImportOptions { state: Some(n), ..Default::default() }).ok()?;
        Some(imp.sort().solid.lump_ids().count())
    })
    .ok()
    .flatten()
}

/// Whether a history blob (`.smbh` bytes) has any face built right after its state `n` (solid or surface: what `importBody`
/// of format `f3d` needs to bring something in).
pub fn state_has_faces(smbh: &[u8], n: i64) -> bool {
    std::panic::catch_unwind(|| {
        let blob = ck_asm::container::Blob { entry: "design.smbh".into(), guid: String::new(), history: true, data: smbh.to_vec() };
        ck_asm::import::import_blobs(&[blob], &ck_asm::import::ImportOptions { state: Some(n), ..Default::default() })
            .is_ok_and(|imp| imp.bodies.iter().any(|b| b.faces_built > 0))
    })
    .unwrap_or(false)
}

fn measure(body: &Body) -> Measure {
    let volume = ck_topo::mass::mass_props(body).volume;
    let (lo, hi) = body.bbox();
    Measure { volume, min: [lo.x, lo.y, lo.z], max: [hi.x, hi.y, hi.z], solids: body.lump_ids().count(), unread: 0 }
}

struct Exec(Brep);

impl FeatureExec for Exec {
    fn face_count(&self) -> Option<usize> {
        self.0.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.0.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.0.exec(s, f)
    }
    fn save(&self, prev: Option<&ck_model::features::BrepSnap>) -> Option<ck_model::features::BrepSnap> {
        Some(self.0.save(prev))
    }
    fn load(&mut self, snap: &ck_model::features::BrepSnap) {
        self.0.load(snap)
    }
}

/// Kernel states of the last regeneration, so the next one of the same part with features added at the end (what the mapping
/// does item after item), or with the same first features (the next round of the checked mapping), runs only the features
/// after the longest saved prefix: the part without its features, each feature's JSON, and the kernel's state after some of
/// them (every `n / 16`-th and the last).
struct Cached {
    head: String,
    keys: Vec<String>,
    /// (feature index, Brep snapshot, regen result, axes) after that feature
    at: Vec<(usize, ck_model::features::BrepSnap, regen::RegenResult, Vec<(String, (ck_core::linalg::Vec3, ck_core::linalg::Vec3))>)>,
}

thread_local! {
    static LAST: std::cell::RefCell<Option<Cached>> = const { std::cell::RefCell::new(None) };
}

struct Capture {
    from: usize,
    every: usize,
    last: usize,
    at: Vec<(usize, ck_model::features::BrepSnap, regen::RegenResult, Vec<(String, (ck_core::linalg::Vec3, ck_core::linalg::Vec3))>)>,
}

impl regen::Checkpoint for Capture {
    fn after(&mut self, index: usize, _ran: bool, state: &regen::RegenState, exec: &mut dyn FeatureExec) {
        if index == self.last || (index >= self.from && (index + 1) % self.every == 0) {
            if let Some(s) = exec.save(None) {
                self.at.push((index, s, state.result.clone(), state.axes.clone()));
            }
        }
    }
}

/// Regenerates a part document (JSON) with the kernel, resuming from the longest saved state of the last regeneration whose
/// features begin this one's (same part otherwise): the result and the body it ends with.
fn regen_cached(part: &Value) -> Result<(regen::RegenResult, Brep), String> {
    let features = part.get("features").and_then(Value::as_array).cloned().unwrap_or_default();
    let keys: Vec<String> = features.iter().map(|f| serde_json::to_string(f).unwrap_or_default()).collect();
    let mut rest = part.clone();
    if let Some(o) = rest.as_object_mut() {
        o.remove("features");
    }
    let head = serde_json::to_string(&rest).map_err(|e| e.to_string())?;
    let text = serde_json::to_string(part).map_err(|e| e.to_string())?;
    let parsed = Part::parse(&text).map_err(|e| format!("the part does not parse: {e:?}"))?;
    let mut ex = Exec(Brep::new());
    let n = keys.len();
    // the saved states that still hold: those within the common prefix
    let mut kept = Vec::new();
    let resume = LAST.with(|c| {
        let mut c = c.borrow_mut();
        let c = c.as_mut()?;
        if c.head != head {
            return None;
        }
        let common = c.keys.iter().zip(&keys).take_while(|(a, b)| a == b).count();
        c.at.retain(|(i, ..)| *i < common);
        kept = std::mem::take(&mut c.at);
        let (i, snap, result, axes) = kept.last()?;
        ex.0.load(snap);
        Some(regen::Resume { next: i + 1, result: result.clone(), axes: axes.clone() })
    });
    let start = resume.as_ref().map_or(0, |r| r.next);
    let mut cap = Capture { from: start, every: (n / 16).max(1), last: n.saturating_sub(1), at: Vec::new() };
    let result = if start == n && n > 0 {
        resume.map(|r| r.result).unwrap_or_default()
    } else {
        regen::regen_from(&parsed, &RegenOpts::default(), &mut ex, resume, Some(&mut cap))
    };
    kept.extend(cap.at);
    if !kept.is_empty() {
        LAST.with(|c| *c.borrow_mut() = Some(Cached { head, keys, at: kept }));
    }
    Ok((result, ex.0))
}

/// Regenerates a part document and returns the body it ends with (the solid slot), for a mapping step that has to find
/// an edge of the history built so far.
pub fn regenerate_body(part: &Value) -> Option<Body> {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let (_, mut brep) = regen_cached(part).ok()?;
        brep.body.take().filter(|b| b.lump_ids().count() > 0)
    }))
    .map_err(|_| LAST.with(|c| *c.borrow_mut() = None))
    .ok()
    .flatten()
}

/// Regenerates a part document: the volume and box of its body (`None` when it built none), and the errors.
pub fn regenerate(part: &Value) -> Result<(Option<Measure>, Vec<String>), String> {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let (r, brep) = regen_cached(part)?;
        let ex = Exec(brep);
        let errors = r
            .errors
            .iter()
            .map(|e| {
                let detail = e.error.params.iter().find(|(k, _)| k == "detail").and_then(|(_, v)| v.as_str().map(str::to_owned));
                match detail {
                    Some(d) => format!("{}: {} ({d})", e.feature, e.error.code),
                    None => format!("{}: {}", e.feature, e.error.code),
                }
            })
            .collect();
        Ok::<_, String>((ex.0.body.as_ref().filter(|b| b.lump_ids().count() > 0).map(measure), errors))
    }))
    .map_err(|_| {
        LAST.with(|c| *c.borrow_mut() = None);
        "regenerating the history panicked".to_string()
    })?
}

/// Whether two measures agree within the tolerances; the deltas are returned either way.
pub fn compare(reference: &Measure, history: &Measure) -> (bool, f64, f64) {
    let volume_delta = (history.volume - reference.volume) / reference.volume.abs().max(1e-12);
    let diagonal = reference.min.iter().zip(&reference.max).map(|(l, h)| (h - l).powi(2)).sum::<f64>().sqrt();
    let box_delta = (0..3)
        .flat_map(|i| [(history.min[i] - reference.min[i]).abs(), (history.max[i] - reference.max[i]).abs()])
        .fold(0.0, f64::max);
    let ok = volume_delta.abs() <= VOLUME_TOLERANCE && box_delta <= BOX_TOLERANCE_MM + BOX_TOLERANCE_REL * diagonal;
    (ok, volume_delta, box_delta)
}

/// Regenerates the import's features and compares them with the reference body.
pub fn verify(import: &FeatureImport, reference: Option<&Measure>) -> Check {
    if import.features.is_empty() {
        return Check::unverified("the history has no features");
    }
    let regenerated = match regenerate(&import.part()) {
        Ok(r) => r,
        Err(e) => return Check::unverified(e),
    };
    let (history, errors) = regenerated;
    let mut check = Check {
        verdict: Verdict::Unverified,
        reference: reference.copied(),
        history,
        volume_delta: None,
        box_delta: None,
        reason: None,
        errors,
    };
    let Some(reference) = reference else {
        check.reason = Some("the imported body could not be built to compare with".into());
        return check;
    };
    let Some(history) = check.history else {
        check.reason = Some("the history builds no body".into());
        return check;
    };
    let (ok, dv, db) = compare(reference, &history);
    check.volume_delta = Some(dv);
    check.box_delta = Some(db);
    if !check.errors.is_empty() {
        check.reason = Some(format!("the history does not regenerate cleanly: {}", check.errors[0]));
    } else if reference.unread > 0 {
        // the imported body lacks parts of the design (faces on surfaces the reader does not import): equal or not, it is not
        // the whole design's body, so the comparison says nothing
        check.reason = Some(format!(
            "the imported body is not the whole design (the reader could not build {} of its bodies), so it cannot be compared with",
            reference.unread
        ));
    } else if !ok {
        check.reason = Some(format!(
            "the history's body differs from the imported one: volume {:+.3} %, box {:.3} mm",
            dv * 100.0,
            db
        ));
    } else {
        check.verdict = Verdict::Verified;
    }
    check
}
