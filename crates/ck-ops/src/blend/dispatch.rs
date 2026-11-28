//! Which blend path took a selection, and why the others declined.
//!
//! `rounds::blend_edges` tries several builders in a fixed order, each with its own preconditions; a builder that does not
//! recognise the selection hands it on silently. This module records that: every builder that declines names the failed
//! precondition (a short stable string), and the path that produced the final result (or the final refusal) is recorded as
//! chosen. Nothing here changes a result. The record is a thread-local log read with [`path_log`] (tests, tooling);
//! `CK_BLEND_DEBUG=1` prints one line per blend. It is deliberately NOT part of the error's wire fields.

use std::cell::RefCell;

/// A builder of the blend module a selection can be handed to, in the order `blend_edges` tries them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BlendPath {
    /// `inplace.rs` (prototype, `CK_BLEND_INPLACE=1`): a concave edge ending against a rim fillet.
    Inplace,
    /// `spline_rim.rs` (and `spline_vertical.rs`): the rim of an extruded free-form profile, built in place.
    SplineRim,
    /// `freeform::procedural_to_bspline`: a procedural face re-expressed as a B-spline, then the whole dispatch again.
    ProceduralRetry,
    /// `concave_vertex.rs`: three equal fillets at a concave vertex with a free-form edge.
    ConcaveVertex,
    /// `freeform.rs`: the general rolling-ball path (a boolean with a tool).
    Freeform,
    /// `analytic.rs` rounds (with `overhang.rs`, `corner.rs`, `ends.rs`): straight and circular edges between analytic faces.
    Analytic,
    /// `torus_corner::free_walls`: the analytic selection retried with free-form wall strips.
    FreeWalls,
    /// `cross.rs`: two strip rounds that cross.
    CrossPair,
    /// `cross_multi.rs`: crossing rounds over several walls.
    CrossMulti,
}

impl BlendPath {
    pub fn name(self) -> &'static str {
        match self {
            BlendPath::Inplace => "inplace",
            BlendPath::SplineRim => "spline_rim",
            BlendPath::ProceduralRetry => "procedural_retry",
            BlendPath::ConcaveVertex => "concave_vertex",
            BlendPath::Freeform => "freeform",
            BlendPath::Analytic => "analytic",
            BlendPath::FreeWalls => "free_walls",
            BlendPath::CrossPair => "cross_pair",
            BlendPath::CrossMulti => "cross_multi",
        }
    }
}

/// A path that did not take the selection and the precondition it failed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Decline {
    pub path: BlendPath,
    pub reason: &'static str,
}

/// The record of one `blend_edges` call.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PathTrace {
    /// Paths that declined, in the order tried.
    pub declines: Vec<Decline>,
    /// The path whose result (build or refusal) was returned.
    pub chosen: Option<BlendPath>,
    /// The chosen path's result was a refusal.
    pub refused: bool,
}

impl PathTrace {
    /// `spline_rim: reason; ... => analytic` (or `=> analytic (refused)`).
    pub fn summary(&self) -> String {
        let mut s: Vec<String> = self.declines.iter().map(|d| format!("{} declined: {}", d.path.name(), d.reason)).collect();
        s.push(format!("=> {}{}", self.chosen.map_or("none", BlendPath::name), if self.refused { " (refused)" } else { "" }));
        s.join("; ")
    }
}

thread_local! {
    static DEPTH: RefCell<u32> = const { RefCell::new(0) };
    static CUR: RefCell<PathTrace> = RefCell::new(PathTrace::default());
    static LOG: RefCell<Vec<PathTrace>> = const { RefCell::new(Vec::new()) };
}

const LOG_CAP: usize = 64;

/// Brackets one `blend_edges` call; nested calls (the procedural retry) extend the outer call's record.
pub(super) struct Scope;

pub(super) fn begin() -> Scope {
    DEPTH.with(|d| {
        let mut d = d.borrow_mut();
        if *d == 0 {
            CUR.with(|c| *c.borrow_mut() = PathTrace::default());
        }
        *d += 1;
    });
    Scope
}

impl Drop for Scope {
    fn drop(&mut self) {
        let outer = DEPTH.with(|d| {
            let mut d = d.borrow_mut();
            *d -= 1;
            *d == 0
        });
        if outer {
            let t = CUR.with(|c| std::mem::take(&mut *c.borrow_mut()));
            if super::diag::on() {
                eprintln!("blend path: {}", t.summary());
            }
            LOG.with(|l| {
                let mut l = l.borrow_mut();
                if l.len() >= LOG_CAP {
                    l.remove(0);
                }
                l.push(t);
            });
        }
    }
}

/// `path` declined the selection because `reason` did not hold.
/// (A path is recorded once per reason: the driver's retries run the same recognisers again.)
pub(super) fn decline(path: BlendPath, reason: &'static str) {
    CUR.with(|c| {
        let mut c = c.borrow_mut();
        let d = Decline { path, reason };
        if !c.declines.contains(&d) {
            c.declines.push(d);
        }
    });
}

/// `path` produced (or, if the call is refused, last attempted) the result being returned.
pub(super) fn chosen(path: BlendPath) {
    CUR.with(|c| c.borrow_mut().chosen = Some(path));
}

/// The outcome of the call: refused or built.
pub(super) fn finish(ok: bool) {
    CUR.with(|c| c.borrow_mut().refused = !ok);
}

/// Forget the log (call before the operation whose paths are of interest).
pub fn reset_path_log() {
    LOG.with(|l| l.borrow_mut().clear());
}

/// Every top-level `blend_edges` call since [`reset_path_log`] (the last 64), oldest first.
pub fn path_log() -> Vec<PathTrace> {
    LOG.with(|l| l.borrow().clone())
}

thread_local! {
    static RIM_REASON: RefCell<Option<&'static str>> = const { RefCell::new(None) };
}

/// The spline rim recogniser's reason for not taking a selection (set by `spline_rim::nm`).
pub(super) fn note_rim_reason(r: &'static str) {
    RIM_REASON.with(|c| *c.borrow_mut() = Some(r));
}

/// The reason `path` declined in the call being recorded, if it did.
pub(super) fn declined_reason(path: BlendPath) -> Option<&'static str> {
    CUR.with(|c| c.borrow().declines.iter().find(|d| d.path == path).map(|d| d.reason))
}

pub(super) fn take_rim_reason() -> Option<&'static str> {
    RIM_REASON.with(|c| c.borrow_mut().take())
}
