//! `sweepBody`: replace bodies by the solid they fill while they move (a slide, a turn or a screw): the swept volume.
//!
//! ```json
//! {"type":"sweepBody","id":"F9","bodies":[{"body":"Box"}],"translate":[8,5,0]}
//! {"type":"sweepBody","id":"F9","bodies":[{"body":"Bar"}],"rotate":{"axis":[0,0,1],"origin":[0,0,0],"angle":90}}
//! {"type":"sweepBody","id":"F9","bodies":[{"body":"Bar"}],"rotate":{"axis":"z","origin":[0,0,0],"angle":360,"rise":10}}
//! ```
//!
//! * `bodies` (also `target`, and `body` as for `moveBody`): the lumps that move; none given: every lump. Each lump is
//!   swept on its own and takes the place of its original (name kept); the lumps that are not selected stay.
//! * Motion, exactly one of: `translate: [x, y, z]` (the body slides along the vector), or `rotate: {axis, origin,
//!   angle, rise}` (a turn by `angle` degrees about the axis through `origin`, the sign giving the sense, 1440 at most for a screw;
//!   `rise` (default 0) is the travel along the axis over the whole turn, which makes it a screw).
//!   A plain turn (no rise) of 360 degrees or more fills what one revolution fills. `rise` is the travel over the whole
//!   turn, not a pitch per revolution. The fields are those of `moveBody` but not its legacy `dx/dy/dz` or `axis`/`angle`; a
//!   zero motion is `invalidValue` (not a no-op) and `translate` with `rotate` is refused (they are not composed). `tolerance` and
//!   `autoFuzzy` are not read: the unions use the kernel tolerance, and a union that fails or comes out wrong is refused.
//! * Or `along: {path, carry}`: the body is carried along a path (`path` as for `sweep`: `{kind:"sketch", id}` or
//!   `{kind:"curve", id}`), by translation (`carry: "translate"`, the default) or by the frame riding the path (`"frame"`); a ball
//!   whose centre is the path's start, or a solid of revolution whose axis passes through the start square to the plane of a plane
//!   path (see `ck_ops::sweep_along`).
//! * `translate` with `rotate`: the turn and the slide at once, both at a steady rate (a rolling motion); a ball only (its
//!   centre's path is fitted within 1e-9 and checked, see `ck_ops::sweep_along::rolled_ball`).
//! * Faces of the original keep their names. Every face of the sweep of face `X` is `<id>.S.<X>_<tag>` (`.` and `~` of `X`
//!   written `_` and `p`; the tag is the neighbour face across the edge the wall grows from, or `C0` / `C1` for the start and
//!   end copies of `X`); see `ck_ops::sweep_solid` for the rest. No two faces of the result share an id.
//! * The swept body is the body united with the sweep of each of its faces that the motion carries outward (see
//!   `ck_ops::sweep_solid` for what is built: flat faces (a flat face a turn or screw carries outward over part of it only is
//!   cut along the line where it turns), cylinders slid along their axis, plain drums slid square to their axis or turned
//!   about a parallel axis, balls slid; and in `ck_ops::sweep_along` solids of revolution with a bore or rings slid square to
//!   their axis or turned about a parallel axis, and balls and solids of revolution turned about an axis through them). The union is checked (each boolean's own volume check, validity, the volume
//!   bounds of its pieces, the body's corners at the start, middle and end of the motion) and tried in other orders when a
//!   check fails.
//! * Errors: `nothingToCut` (no body), `missingReference`, `invalidValue {detail}` (no or two motions, zero, non-finite),
//!   `sweepBodyUnsupported {detail, hint}` (a curved face other than those above, a face that moves partly outward and partly
//!   inward in a turn, including a face crossing the axis, a screw of more than four revolutions), `sweepBodyFailed {detail}`
//!   (the union did not assemble or failed its checks in every order, or the result is not a closed valid solid larger than the
//!   body). The model is unchanged on error.

use super::move_body::{axis_vec, select, vec3};
use super::{Brep, TOL};
use crate::regen::{codes, FeatureError, RegenState};
use crate::Feature;
use ck_json::Json;
use ck_ops::sweep::Motion;
use ck_ops::sweep_solid::{sweep_solid, SweepSolidError, SweptSolid};
use ck_topo::body::{Body, FaceId, LumpId};

pub const UNSUPPORTED: &str = "sweepBodyUnsupported";
pub const FAILED: &str = "sweepBodyFailed";

fn invalid(detail: &str) -> FeatureError {
    FeatureError::new(codes::INVALID_VALUE).with("detail", Json::Str(detail.into()))
}

fn num(state: &RegenState, j: Option<&Json>) -> Result<f64, FeatureError> {
    crate::expr::eval_field(j, &state.vars, 0.0).map_err(FeatureError::new)
}

fn motion(state: &RegenState, f: &Feature) -> Result<Motion, FeatureError> {
    let raw = &f.raw;
    let tr = vec3(state, raw.get("translate"))?;
    let rot = raw.get("rotate").filter(|r| r.as_obj().is_some());
    match (tr, rot) {
        (Some(_), Some(_)) => Err(invalid("give either translate or rotate, not both")),
        (None, None) => Err(invalid("sweepBody needs a motion: translate [x, y, z] or rotate {axis, origin, angle}")),
        (Some(v), None) => {
            if v.len() < 1e-9 {
                return Err(invalid("the translation has no length"));
            }
            Ok(Motion::Translate(v))
        }
        (None, Some(r)) => {
            let angle = num(state, r.get("angle"))?;
            let rise = num(state, r.get("rise"))?;
            if !(angle.is_finite() && rise.is_finite()) || angle == 0.0 {
                return Err(invalid("the turn needs a finite angle other than 0"));
            }
            let a = match r.get("axis") {
                Some(a) => axis_vec(state, a)?.ok_or_else(|| invalid("unknown rotation axis"))?,
                None => return Err(invalid("the turn needs an axis")),
            };
            if !(a.len() > 1e-12) {
                return Err(invalid("zero rotation axis"));
            }
            let o = vec3(state, r.get("origin"))?.unwrap_or(ck_geom::Vec3::ZERO);
            Ok(Motion::Screw { o, a: a.normalize(), angle: angle.to_radians(), rise })
        }
    }
}

fn failed(detail: String) -> FeatureError {
    FeatureError::new(FAILED).with("detail", Json::Str(detail))
}

fn to_error(e: SweepSolidError) -> FeatureError {
    match e {
        SweepSolidError::Unsupported { detail, hint } => FeatureError::new(UNSUPPORTED).with("detail", Json::Str(detail)).with("hint", Json::Str(hint)),
        SweepSolidError::Failed(d) => failed(d),
    }
}

pub fn exec_sweep_body(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let Some(b) = br.body.clone() else { return Err(crate::messages::no_body()) };
    // `along: {path, carry}` or a turn with a slide: carried along a path (ck_ops::sweep_along), else one motion
    let along = super::sweep_along_body::along(br, state, f)?;
    let m = if along.is_some() { Motion::Translate(ck_geom::Vec3::X) } else { motion(state, f)? };
    let (solid_faces, _surf) = select(br, f)?;
    if solid_faces.is_empty() {
        return Err(crate::messages::no_body());
    }
    if let Some(super::sweep_along_body::Along::Rolled { .. }) = &along {
        if !solid_faces.iter().all(|&g| matches!(b.face(g).surface, ck_geom::surface::Surface::Sphere { .. })) {
            return Err(invalid("give either translate or rotate, not both (a turn and a slide at once are taken for a ball only)"));
        }
    }
    // the selected lumps, each swept on its own
    let lumps: Vec<LumpId> = b.lump_ids().filter(|&l| ck_topo::mass::lump_faces(&b, l).iter().any(|g| solid_faces.contains(g))).collect();
    let mut swept: Vec<(Body, Option<String>)> = vec![];
    for &l in &lumps {
        let faces = ck_topo::mass::lump_faces(&b, l);
        let mut one = ck_ops::boolean::assemble::rebuild_in_order(&b, &faces);
        ck_topo::region::rebuild_lumps(&mut one);
        let v0 = ck_topo::mass::signed_volume(&one, &one.face_ids().collect::<Vec<FaceId>>());
        let SweptSolid { body: out, pieces } = match &along {
            Some(a) => a.sweep(&f.id, &one, TOL),
            None => sweep_solid(&f.id, &one, m, TOL),
        }
        .map_err(to_error)?;
        let all: Vec<FaceId> = out.face_ids().collect();
        let v1 = ck_topo::mass::signed_volume(&out, &all);
        let issues = ck_topo::check::check(&out, TOL);
        if !issues.is_empty() {
            return Err(failed(format!("the swept body is not a valid closed solid ({} problems)", issues.len())));
        }
        if !(v1 > v0 * (1.0 + 1e-9)) {
            return Err(failed(format!("the swept volume {v1:.6} is not larger than the body's {v0:.6}")));
        }
        // the result is the body united with its pieces: no less than the largest of them, no more than their sum
        let lo = pieces.iter().copied().fold(v0, f64::max);
        let hi = v0 + pieces.iter().sum::<f64>();
        let eps = 1e-6 * hi.abs().max(1.0);
        if v1 < lo - eps || v1 > hi + eps {
            return Err(failed(format!("the swept volume {v1:.6} is outside the bounds {lo:.6} to {hi:.6} of the body and its face sweeps")));
        }
        swept.push((out, b.lump(l).name.clone()));
    }
    // the unselected lumps stay; the swept ones follow
    let left: Vec<FaceId> = b.face_ids().filter(|g| !lumps.contains(&b.face_lump(*g))).collect();
    if left.is_empty() {
        br.body = None;
    } else {
        let mut nb = ck_ops::boolean::assemble::rebuild_in_order(&b, &left);
        let ls: Vec<LumpId> = nb.lump_ids().collect();
        for l in ls {
            let name = ck_topo::mass::lump_faces(&nb, l).into_iter().find_map(|g| b.lump(b.face_lump(left[g.idx()])).name.clone());
            nb.lumps[l.idx()].name = name;
        }
        br.body = Some(nb);
    }
    for (out, name) in swept {
        let first = br.body.as_ref().map_or(0, |x| x.lumps.len());
        br.append_body(&out);
        if let (Some(n), Some(body)) = (name, br.body.as_mut()) {
            for l in first..body.lumps.len() {
                body.lumps[l].name = Some(n.clone());
            }
        }
    }
    Ok(())
}
