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

/// Cheap identity of a body: counts of its arenas and a sum over the vertex coordinates.
pub type Fingerprint = (usize, usize, usize, u64);

/// Judged result of the body after a feature: fingerprint, tier-1 count, tier-2 count (`None`: tier 2 not run).
pub type Verdict = (Fingerprint, usize, Option<usize>);

/// A fillet or chamfer: held to a valid result (see the module notes).
fn is_blend(f: &crate::Feature) -> bool {
    matches!(f.type_name.as_str(), "fillet" | "chamfer")
}

pub fn fingerprint(b: &Body) -> Fingerprint {
    let mut h = 0u64;
    for v in &b.vertices {
        h = h.wrapping_add(v.p.x.to_bits()).wrapping_add(v.p.y.to_bits().rotate_left(21)).wrapping_add(v.p.z.to_bits().rotate_left(42));
    }
    (b.vertices.len(), b.edges.len(), b.faces.len(), h)
}

/// What a feature left behind before the check: the body fingerprint, and (error mode) the body and tool count to go back to.
pub struct Before {
    fp: Option<Fingerprint>,
    keep: Option<(Option<Body>, usize)>,
}

impl Brep {
    /// Called before the feature runs.
    pub(super) fn central_before(&self, mode: ValidateMode, f: &crate::Feature) -> Before {
        if mode == ValidateMode::Off {
            return Before { fp: None, keep: None };
        }
        Before {
            fp: self.body.as_ref().map(fingerprint),
            keep: (mode == ValidateMode::Error || is_blend(f)).then(|| (self.body.clone(), self.tools.len())),
        }
    }

    /// Called after a feature that succeeded. Warn mode pushes a warning; error mode returns the refusal.
    pub(super) fn central_check(&mut self, state: &mut RegenState, f: &crate::Feature, before: Before) -> Result<(), FeatureError> {
        let mode = state.validate;
        if mode == ValidateMode::Off {
            return Ok(());
        }
        let Some(b) = self.body.as_ref() else { return Ok(()) };
        let fp = fingerprint(b);
        if before.fp == Some(fp) {
            return Ok(()); // the feature left the body as it was
        }
        let deep = b.num_faces() < DEEP_FACES;
        let mut ctl = ck_check::Ctl::new(Some(if deep { LIMIT_MS } else { TIER1_LIMIT_MS }));
        let mut issues = ck_check::validate_tier(b, super::TOL, deep, &ctl);
        let mut deep = deep && !ctl.exceeded();
        if !tier1_unfinished(&ctl).is_empty() {
            // the deeper pass used up its short limit before tier 1 was done: run tier 1 alone under its own limit
            ctl = ck_check::Ctl::new(Some(TIER1_LIMIT_MS));
            issues = ck_check::validate_tier(b, super::TOL, false, &ctl);
            deep = false;
        }
        let unfinished = tier1_unfinished(&ctl);
        if !unfinished.is_empty() {
            // not judged: no count to blame the next feature with, and one note instead of a verdict
            self.validated = None;
            let e = FeatureError::new("resultUnchecked").with("detail", Json::Str(format!("the checks {} did not finish in time", unfinished.join(", "))));
            state.result.warnings.push(RegenError { feature: f.id.clone(), error: e });
            return Ok(());
        }
        let (t1, t2): (Vec<_>, Vec<_>) = issues.iter().partition(|i| ck_check::is_tier1(i.code));
        let verdict: Verdict = (fp, t1.len(), deep.then_some(t2.len()));
        // the baseline: what the body had before this feature (none: no body before, so nothing to blame on an earlier owner)
        let base: Option<(usize, Option<usize>)> = match (before.fp, self.validated) {
            (None, _) => Some((0, Some(0))),
            (Some(bf), Some((vf, n1, n2))) if vf == bf => Some((n1, n2)),
            // a blend's input not judged before: judged now (its body is kept), so the blend is still held to its own faults
            (Some(_), _) if is_blend(f) => before.keep.as_ref().and_then(|(b, _)| b.as_ref()).and_then(|b0| {
                let c = ck_check::Ctl::new(Some(if deep { LIMIT_MS } else { TIER1_LIMIT_MS }));
                let is = ck_check::validate_tier(b0, super::TOL, deep, &c);
                (tier1_unfinished(&c).is_empty() && !c.exceeded()).then(|| {
                    let n1 = is.iter().filter(|i| ck_check::is_tier1(i.code)).count();
                    (n1, deep.then_some(is.len() - n1))
                })
            }),
            _ => None, // not judged before (resume, or the check was off): record only
        };
        self.validated = Some(verdict);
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
                self.validated = Some((before.fp.unwrap_or(fp), b1, b2));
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
            self.validated = base.map(|(n1, n2)| (before.fp.unwrap_or(fp), n1, n2));
            return Err(e);
        }
        state.result.warnings.push(RegenError { feature: f.id.clone(), error: e });
        Ok(())
    }
}
