//! The central result check: after a feature that changed the body, `ck_check` judges the result and the feature is
//! blamed for the faults it ADDED (against the count after the previous feature), so an imported body with known
//! defects, or a fault an earlier feature owns, is not reported again. `opts.validate` (`off` | `warn` | `error`,
//! default `warn`) decides what a new fault does; see `docs/kernel-interface.md`.
//!
//! Tier 1 (topology: open or non-manifold shells, open loops, inside-out solids) always runs. Tier 2 (edge and vertex
//! deviation, loop crossings) runs only on bodies under [`DEEP_FACES`] faces, and the whole check stops at
//! [`LIMIT_MS`] (host clock) so it can only degrade, never time a regen out.

use super::Brep;
use crate::regen::{FeatureError, RegenError, RegenState, ValidateMode};
use ck_json::Json;
use ck_topo::body::Body;

/// Bodies with at least this many faces get tier 1 only.
pub const DEEP_FACES: usize = 300;
/// Wall-clock limit of one central check (ms).
pub const LIMIT_MS: f64 = 300.0;

/// Cheap identity of a body: counts of its arenas and a sum over the vertex coordinates.
pub type Fingerprint = (usize, usize, usize, u64);

/// Judged result of the body after a feature: fingerprint, tier-1 count, tier-2 count (`None`: tier 2 not run).
pub type Verdict = (Fingerprint, usize, Option<usize>);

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
    pub(super) fn central_before(&self, mode: ValidateMode) -> Before {
        if mode == ValidateMode::Off {
            return Before { fp: None, keep: None };
        }
        Before {
            fp: self.body.as_ref().map(fingerprint),
            keep: (mode == ValidateMode::Error).then(|| (self.body.clone(), self.tools.len())),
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
        let ctl = ck_check::Ctl::new(Some(LIMIT_MS));
        let issues = ck_check::validate_tier(b, super::TOL, deep, &ctl);
        let deep = deep && !ctl.exceeded();
        let (t1, t2): (Vec<_>, Vec<_>) = issues.iter().partition(|i| ck_check::is_tier1(i.code));
        let verdict: Verdict = (fp, t1.len(), deep.then_some(t2.len()));
        // the baseline: what the body had before this feature (none: no body before, so nothing to blame on an earlier owner)
        let base: Option<(usize, Option<usize>)> = match (before.fp, self.validated) {
            (None, _) => Some((0, Some(0))),
            (Some(bf), Some((vf, n1, n2))) if vf == bf => Some((n1, n2)),
            _ => None, // not judged before (resume, or the check was off): record only
        };
        self.validated = Some(verdict);
        let Some((b1, b2)) = base else { return Ok(()) };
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
