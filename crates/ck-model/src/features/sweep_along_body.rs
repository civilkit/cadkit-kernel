//! `sweepBody` `along: {path, carry}`: the path and how the body is carried along it (see `sweep_body` and
//! `ck_ops::sweep_along`).

use super::Brep;
use crate::regen::{codes, FeatureError, RegenState};
use crate::Feature;
use ck_json::Json;
use ck_geom::Vec3;
use ck_ops::sweep::PathSeg;
use ck_ops::sweep_along::Carry;
use ck_ops::sweep_solid::{SweepSolidError, SweptSolid};
use ck_topo::body::Body;

/// How a body is carried, other than by one slide, turn or screw.
pub enum Along {
    /// Along a path's pieces, with the carry and the join tolerance of the pieces.
    Path(Vec<PathSeg>, Carry, f64),
    /// A turn (with its rise) and a slide at once, both at a steady rate (`translate` with `rotate`): a ball only.
    Rolled { o: Vec3, a: Vec3, angle: f64, rise: f64, v: Vec3 },
}

impl Along {
    pub fn sweep(&self, feature: &str, body: &Body, tol: f64) -> Result<SweptSolid, SweepSolidError> {
        match self {
            Along::Path(segs, carry, join) => ck_ops::sweep_along::sweep_along(feature, body, segs, *carry, *join, tol),
            Along::Rolled { o, a, angle, rise, v } => ck_ops::sweep_along::rolled_ball(feature, body, *o, *a, *angle, *rise, *v, tol),
        }
    }
}

fn invalid(detail: &str) -> FeatureError {
    FeatureError::new(codes::INVALID_VALUE).with("detail", Json::Str(detail.into()))
}

fn num(state: &RegenState, j: Option<&Json>) -> Result<f64, FeatureError> {
    crate::expr::eval_field(j, &state.vars, 0.0).map_err(FeatureError::new)
}

/// `None` when the feature has neither `along` nor `translate` with `rotate` (one motion: `sweep_body` takes it).
pub fn along(br: &Brep, state: &RegenState, f: &Feature) -> Result<Option<Along>, FeatureError> {
    if f.raw.get("along").is_none() {
        let tr = super::move_body::vec3(state, f.raw.get("translate"))?;
        let Some(r) = f.raw.get("rotate").filter(|r| r.as_obj().is_some()) else { return Ok(None) };
        let Some(v) = tr else { return Ok(None) };
        let angle = num(state, r.get("angle"))?;
        let rise = num(state, r.get("rise"))?;
        if !(angle.is_finite() && rise.is_finite() && v.x.is_finite() && v.y.is_finite() && v.z.is_finite()) || angle == 0.0 {
            return Err(invalid("the turn needs a finite angle other than 0"));
        }
        let a = match r.get("axis") {
            Some(a) => super::move_body::axis_vec(state, a)?.ok_or_else(|| invalid("unknown rotation axis"))?,
            None => return Err(invalid("the turn needs an axis")),
        };
        if !(a.len() > 1e-12) {
            return Err(invalid("zero rotation axis"));
        }
        let o = super::move_body::vec3(state, r.get("origin"))?.unwrap_or(Vec3::ZERO);
        return Ok(Some(Along::Rolled { o, a: a.normalize(), angle: angle.to_radians(), rise, v }));
    }
    let a = f.raw.get("along").unwrap();
    if a.as_obj().is_none() {
        return Err(invalid("along is an object {path, carry}"));
    }
    if f.raw.get("translate").is_some() || f.raw.get("rotate").is_some() {
        return Err(invalid("give along, translate or rotate, not two of them"));
    }
    let carry = match a.get("carry").and_then(|c| c.as_str()) {
        None | Some("translate") => Carry::Translate,
        Some("frame") => Carry::Frame,
        Some(other) => return Err(invalid(&format!("unknown carry `{other}` (translate or frame)"))),
    };
    let path = a.get("path").and_then(crate::GeomRef::from_json);
    let segs = super::sweep::path_segs(br, state, path.as_ref())?;
    let join = super::sweep::path_join_tol(&segs);
    Ok(Some(Along::Path(segs, carry, join)))
}
