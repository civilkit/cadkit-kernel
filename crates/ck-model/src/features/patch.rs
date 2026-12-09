//! `surfacePatch`: a B-spline or Bezier surface patch from a control net (degree, knots, weights, rows of points),
//! as a sheet or closed into a solid (ck-ops `patch_solid`).
//!
//! ```json
//! {"type":"surfacePatch","id":"F1","op":"newBody","degree":3,
//!  "points":[[[0,0,4],[0,6.7,6],...],...],
//!  "closeTo":{"origin":[0,0,0],"normal":[0,0,1]}}
//! ```
//!
//! * `points`: rows `i` (along `u`) of columns `j` (along `v`) of `[x, y, z]` (numbers or expressions); every row the
//!   same length, at least 2 by 2.
//! * `weights` (optional): the same shape of numbers above 0 (a rational patch); `degree` (one number) or
//!   `degreeU` / `degreeV` (default 3, at most the rows or columns less one); `knotsU` / `knotsV` (a clamped,
//!   non-decreasing vector of rows + degreeU + 1 values; default clamped uniform). At most 64 by 64 points.
//! * without `closeTo` the feature is a surface body (a sheet with one face `<id>.S.top`), as `surfacePlanar` makes
//!   one. With `closeTo: {origin, normal}` (a floor plane) and optional `direction` (default: from the patch toward the
//!   plane along its normal) it is a solid: four walls dropped from the patch's boundary curves to the plane, and the
//!   floor `<id>.C0`; `op` as for `box` (add, cut, newBody, intersect); walls `<id>.S.u0 / u1 / v0 / v1`.
//! * `uRange` / `vRange` (`[from, to]`): the face uses only that part of the patch's parameter domain.
//! * errors: `invalidValue {detail}` for a bad net; `patchPlaneParallel`, `patchCrossesPlane`, `patchCornerOnPlane`,
//!   `patchWallDegenerate`, `patchWallCurved`, `patchDegenerate` (each with `detail`) when the patch cannot be
//!   closed that way (see ck-ops `patch_solid`).

use super::extrude::{Combine, Tool};
use super::Brep;
use crate::regen::{codes, FeatureError, RegenState};
use crate::Feature;
use ck_geom::nurbs::basis::clamped_uniform;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::Vec3;
use ck_json::Json;
use ck_ops::patch_solid::{patch_sheet, patch_solid, PatchClose};

const MAX_NET: usize = 64;

fn bad(detail: &str) -> FeatureError {
    FeatureError::new(codes::INVALID_VALUE).with("detail", Json::Str(detail.into()))
}

fn num(state: &RegenState, j: &Json) -> Result<f64, FeatureError> {
    let v = crate::expr::eval_field(Some(j), &state.vars, f64::NAN).map_err(FeatureError::new)?;
    if v.is_finite() {
        Ok(v)
    } else {
        Err(bad("a control point or weight is not a finite number"))
    }
}

fn knots(state: &RegenState, f: &Feature, key: &str, n: usize, p: usize) -> Result<Vec<f64>, FeatureError> {
    let Some(j) = f.raw.get(key).filter(|j| !matches!(j, Json::Null)) else { return Ok(clamped_uniform(n, p)) };
    let a = j.as_arr().ok_or_else(|| bad(&format!("{key} is a list of numbers")))?;
    a.iter().map(|k| num(state, k)).collect()
}

fn degree(state: &RegenState, f: &Feature, key: &str, n: usize) -> Result<usize, FeatureError> {
    let j = f.raw.get(key).or_else(|| f.raw.get("degree")).filter(|j| !matches!(j, Json::Null));
    let p = match j {
        None => 3usize.min(n - 1),
        Some(Json::Arr(_)) => return Err(bad("degree is one number; use degreeU and degreeV for two")),
        Some(j) => {
            let d = num(state, j)?;
            if d.fract() != 0.0 || d < 1.0 {
                return Err(bad("a degree is a whole number from 1"));
            }
            d as usize
        }
    };
    if p >= n {
        return Err(bad(&format!("the degree {p} needs at least {} control points along that direction, there are {n}", p + 1)));
    }
    Ok(p)
}

/// The patch the feature describes.
pub fn read_surface(state: &RegenState, f: &Feature) -> Result<BSplineSurface, FeatureError> {
    let rows = f.raw.get("points").and_then(|p| p.as_arr()).ok_or_else(|| bad("points is the control net: a list of rows, each a list of [x, y, z]"))?;
    let nu = rows.len();
    let nv = rows.first().and_then(|r| r.as_arr()).map_or(0, |r| r.len());
    if nu < 2 || nv < 2 {
        return Err(bad("the control net needs at least 2 rows of 2 points"));
    }
    if nu > MAX_NET || nv > MAX_NET {
        return Err(bad(&format!("the control net is at most {MAX_NET} by {MAX_NET} points")));
    }
    let mut ctrl = Vec::with_capacity(nu * nv);
    for r in rows {
        let r = r.as_arr().filter(|r| r.len() == nv).ok_or_else(|| bad("every row of the control net has the same number of points"))?;
        for p in r {
            let a = p.as_arr().filter(|a| a.len() == 3).ok_or_else(|| bad("a control point is [x, y, z]"))?;
            ctrl.push(Vec3::new(num(state, &a[0])?, num(state, &a[1])?, num(state, &a[2])?));
        }
    }
    let weights = match f.raw.get("weights").filter(|j| !matches!(j, Json::Null)) {
        None => None,
        Some(w) => {
            let wr = w.as_arr().filter(|r| r.len() == nu).ok_or_else(|| bad("weights has one row per row of points"))?;
            let mut out = Vec::with_capacity(nu * nv);
            for r in wr {
                let r = r.as_arr().filter(|r| r.len() == nv).ok_or_else(|| bad("a row of weights has one weight per point"))?;
                for x in r {
                    let v = num(state, x)?;
                    if v <= 0.0 {
                        return Err(bad("a weight is above 0"));
                    }
                    out.push(v);
                }
            }
            Some(out)
        }
    };
    let (du, dv) = (degree(state, f, "degreeU", nu)?, degree(state, f, "degreeV", nv)?);
    let (ku, kv) = (knots(state, f, "knotsU", nu, du)?, knots(state, f, "knotsV", nv, dv)?);
    BSplineSurface::new(du, dv, ku, kv, nu, nv, ctrl, weights).map_err(|e| bad(&format!("the surface is not valid: {e}")))
}

/// `uRange` / `vRange` ([from, to]): the part of the patch's domain the face uses (default the whole domain).
fn read_range(state: &RegenState, f: &Feature, s: &BSplineSurface) -> Result<ck_ops::patch_solid::PatchRange, FeatureError> {
    let one = |key: &str, d: (f64, f64)| -> Result<(f64, f64), FeatureError> {
        let Some(a) = f.raw.get(key).and_then(|j| j.as_arr()) else { return Ok(d) };
        if a.len() != 2 {
            return Err(bad(&format!("{key} is [from, to]")));
        }
        Ok((num(state, &a[0])?, num(state, &a[1])?))
    };
    if f.raw.get("uRange").is_none() && f.raw.get("vRange").is_none() {
        return Ok(None);
    }
    let (du, dv) = s.domain();
    Ok(Some((one("uRange", du)?, one("vRange", dv)?)))
}

fn patch_err(e: String) -> FeatureError {
    match e.split_once(";detail=") {
        Some((c, d)) => FeatureError::new(c).with("detail", Json::Str(d.into())),
        None => FeatureError::new(&e),
    }
}

/// A solid `Tool` when the patch is closed (`closeTo`), `None` when it was added as a surface body.
pub fn exec_patch(br: &mut Brep, state: &RegenState, f: &Feature) -> Result<Option<Tool>, FeatureError> {
    let s = read_surface(state, f)?;
    let Some(c) = f.raw.get("closeTo").filter(|j| !matches!(j, Json::Null)) else {
        let range = read_range(state, f, &s)?;
        let sheet = patch_sheet(&f.id, &s, range).map_err(patch_err)?;
        br.set_surface(&f.id, sheet);
        return Ok(None);
    };
    let o = super::move_body::vec3(state, c.get("origin"))?.ok_or_else(|| bad("closeTo is {origin: [x, y, z], normal: [x, y, z]}"))?;
    let n = super::move_body::vec3(state, c.get("normal"))?
        .and_then(|n| n.try_normalize())
        .ok_or_else(|| bad("closeTo needs a normal that is not zero"))?;
    let dir = match super::move_body::vec3(state, f.raw.get("direction"))? {
        Some(d) => d.try_normalize().ok_or_else(|| bad("the direction is not zero"))?,
        None => {
            let mid = s.ctrl.iter().fold(Vec3::ZERO, |a, p| a + *p) / s.ctrl.len() as f64;
            if (o - mid).dot(n) >= 0.0 {
                n
            } else {
                -n
            }
        }
    };
    let range = read_range(state, f, &s)?;
    let body = patch_solid(&f.id, &s, range, &PatchClose { dir, plane_o: o, plane_n: n }).map_err(patch_err)?;
    let combine = Combine::of(super::op(&f.raw));
    if combine.needs_body() && br.body.is_none() {
        return Err(crate::messages::no_body());
    }
    Ok(Some(Tool { body, combine, recipe: None }))
}
