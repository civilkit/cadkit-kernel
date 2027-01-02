//! Extrude and revolve of sketch profiles (`extrude` / `revolve` features).
//!
//! Sketch `profiles` (sketch::profile, the oracle's region/loop travel order)
//! become a ck-topo [`Profile`]; ck-topo builds the swept lump(s).
//!
//! Pinned by oracle probes (one sketch + one feature on an empty body):
//! * extrude check order: `depth`/`draft` expressions (`badExpression`) ->
//!   non-finite sketch point (`invalidValue {point, detail, hint}`, see
//!   [`finite_points`]) -> closed profile (`noClosedProfile`) -> `end` (`unknownEnd {end}`) ->
//!   references / body (`missingReference` for upToFace / offsetFromFace /
//!   upToPoint, `nothingToCut` for upToNext and for `op:"cut"` / `op:"intersect"`);
//! * `depth <= 0` is clamped to `1e-6` (box max `1e-06`); `flip` extrudes
//!   along -normal; `mid` is symmetric (`flip` ignored);
//! * `through` on an empty body = blind 1000 (flip honoured), `throughBoth`
//!   = ±1000; GUESS: with a body the length comes from its extent (needs
//!   booleans anyway);
//! * `op`: `"cut"`, `"newBody"`, `"intersect"` (`"common"`; runs against the normal like a cut, keeps the volume
//!   shared with the body, see `Brep::intersect_lumps`); anything else behaves as `"add"`;
//! * `draft` (degrees) tapers inward, `draftOut` outward; a mid-plane
//!   drafted extrude is two halves UNITED by a boolean in the oracle
//!   (`boolean Unite (6 × 6 faces)` trace) -> needs ck-ops;
//! * `endScale` (number, 1 = none; REBUILD-ONLY, not an oracle option) scales the profile linearly over the depth to this
//!   factor at the far end, about the point `twistCentre` (sketch xy, default the sketch origin): a 40 mm square extruded
//!   20 mm with `endScale` 0.5 is a frustum. Names as the plain extrude (`F.S.<tag>`, `F.C0`, `F.C1`). Mid-plane: scale 1 at
//!   the sketch plane and `endScale` at both ends (the side faces split in two, `~1` / `~2`); flip scales towards -normal;
//!   a cut subtracts the same tool. Refused: a factor `<= 0`, not finite or below 1e-6 (`invalidValue`, field `endScale`);
//!   with `draft` / `draftOut` or `twist` (`draftUnsupported {detail, hint}`); with through / throughBoth / upToNext or
//!   an end on a slanted plane or a body (`invalidValue`). `endScale` 1 is the plain extrude.
//! * revolve check order: `angle` expression -> `axis` (a LINE entity of the
//!   sketch named by the bare string, construction or not; anything else
//!   incl. `{kind:"axis"}` -> `missingAxis`) -> profile -> `|angle| ~ 0`
//!   (`invalidValue`) -> `nothingToCut`; angle in degrees, `>= 360` (also
//!   400) is a full revolve, negative angles revolve the other way; `end`
//!   is ignored except `mid` (symmetric); `flip` reverses the direction.

use super::{End, FeatureKind, Op};
use crate::regen::{codes, FeatureError, RegenState, SketchResult};
use crate::sketch::profile::{Geom, Seg};
use crate::sketch::SketchEntity;
use crate::Feature;
use ck_geom::curve2::Curve2;
use ck_geom::nurbs::bspline::BSplineCurve;
use ck_geom::{Vec2, Vec3};
use ck_json::Json;
use ck_topo::body::Body;
use ck_topo::make::revolve::revolve;
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::f64::consts::TAU;

/// `through` / `throughBoth` length on an empty body (oracle box).
pub const THROUGH_EMPTY: f64 = 1000.0;
/// Smallest blind depth (oracle: `depth <= 0` -> box height `1e-06`).
pub const MIN_DEPTH: f64 = 1e-6;

/// What a body-making feature asks of the body it is applied to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Combine {
    Add,
    Cut,
    /// `newBody`: the tool becomes its own lump, not united with what it touches or crosses.
    Separate,
    /// `intersect`: only the volume the tool shares with the body is kept.
    Intersect,
}

impl Combine {
    /// A cut or an intersect: there must be a body to act on (`nothingToCut` otherwise).
    pub fn needs_body(self) -> bool {
        matches!(self, Combine::Cut | Combine::Intersect)
    }

    /// How a feature with this operation combines with the body.
    pub fn of(op: super::Op) -> Combine {
        match op {
            super::Op::Add => Combine::Add,
            super::Op::Cut => Combine::Cut,
            super::Op::NewBody => Combine::Separate,
            super::Op::Intersect => Combine::Intersect,
        }
    }
}

fn v2(p: [f64; 2]) -> Vec2 {
    Vec2::new(p[0], p[1])
}

/// Interpolating spline -> piecewise cubic B-spline over `[0, reps·L]`
/// (closed splines are unrolled `reps` times so trimmed pieces may wrap).
fn interp_to_bspline(s: &crate::sketch::spline::InterpSpline) -> Option<Curve2> {
    let reps = if s.closed { 2 } else { 1 };
    let l = s.length();
    let mut knots = vec![0.0; 4];
    let mut ctrl = vec![v2(s.at(0.0, 0))];
    for r in 0..reps {
        for i in 0..s.h.len() {
            let (ta, tb) = (s.knots[i], s.knots[i + 1]);
            let b = tb + r as f64 * l;
            let h = tb - ta;
            let (p0, p3) = (v2(s.at(ta, 0)), v2(s.at(tb, 0)));
            // one-sided derivatives inside the span
            let (d0, d1) = (v2(s.at(ta + h * 1e-12, 1)), v2(s.at(tb - h * 1e-12, 1)));
            ctrl.push(p0 + d0 * (h / 3.0));
            ctrl.push(p3 - d1 * (h / 3.0));
            ctrl.push(p3);
            knots.extend([b, b, b]);
        }
    }
    *knots.last_mut()? = reps as f64 * l;
    knots.push(reps as f64 * l);
    BSplineCurve::new(3, knots, ctrl).ok().map(Curve2::BSpline)
}

/// One profile segment (a possibly split sketch-entity piece).
pub fn profile_seg(s: &Seg) -> Result<ProfileSeg, FeatureError> {
    let (ta, tb) = (s.curve.ta, s.curve.tb);
    let (lo, hi, rev) = if tb < ta { (tb, ta, true) } else { (ta, tb, false) };
    let (curve, t0, t1) = match &s.curve.geom {
        Geom::Line { p, d } => {
            let len = d[0].hypot(d[1]);
            (Curve2::line_through(v2(*p), v2([p[0] + d[0], p[1] + d[1]])), lo * len, hi * len)
        }
        // GUESS: circles/arcs keep the sketch angle parameter (x̂ = +X), so
        // full circles start at c + r·X̂ like the oracle's cap edges.
        Geom::Circle { c, r } => (Curve2::Circle { c: v2(*c), x: Vec2::X, r: *r, ccw: true }, lo, hi),
        Geom::Ellipse { c, u, v } => {
            let (a, b) = (u[0].hypot(u[1]), v[0].hypot(v[1]));
            (Curve2::Ellipse { c: v2(*c), x: v2(*u).normalize(), a, b, ccw: true }, lo, hi)
        }
        Geom::Spline(sp) => {
            let c = interp_to_bspline(sp).ok_or_else(|| FeatureError::new(codes::NO_CLOSED_PROFILE))?;
            let (lo, hi) = if sp.closed && lo < 0.0 { (lo + sp.length(), hi + sp.length()) } else { (lo, hi) };
            (c, lo, hi)
        }
        Geom::BSpline { cv, degree, knots, w } => {
            let ctrl: Vec<_> = cv.iter().map(|p| v2(*p)).collect();
            let c = match w {
                Some(w) => BSplineCurve::new_rational(*degree, knots.clone(), ctrl, w.clone()),
                None => BSplineCurve::new(*degree, knots.clone(), ctrl),
            }
            .map_err(|_| FeatureError::new(codes::NO_CLOSED_PROFILE))?;
            (Curve2::BSpline(c), lo, hi)
        }
    };
    Ok(ProfileSeg { tag: s.tag.clone(), curve, t0, t1, rev })
}

/// `invalidValue {point, detail, hint}`: a sketch point holds a non-finite
/// coordinate (NaN / infinity, e.g. a kit script computing a fractional power
/// of a negative number). A loop of such points finds no region, which would
/// otherwise surface as a misleading `noClosedProfile` (loft: `loftProfile`).
pub fn finite_points(sk: &SketchResult) -> Result<(), FeatureError> {
    let Some(p) = sk.sketch.points.iter().find(|p| !p.x.is_finite() || !p.y.is_finite()) else { return Ok(()) };
    let (axis, v) = if !p.x.is_finite() { ("x", p.x) } else { ("y", p.y) };
    let shown = if v.is_nan() { "NaN".to_string() } else { v.to_string() };
    Err(FeatureError::new(codes::INVALID_VALUE)
        .with("point", Json::Str(p.id.clone()))
        .with("detail", Json::Str(format!("sketch point {} has a non-finite {} ({})", p.id, axis, shown)))
        .with("hint", Json::Str(
            "a sketch coordinate must be finite; check the script or expression that places this point (for example a fractional power of a negative number yields NaN)".into(),
        )))
}

/// `noClosedProfile`, with the nearest open end named when the outline stops a hair short of closing (`detail`: where, and
/// by how much, so a gap of 1e-6 mm is told apart from a missing line).
fn no_closed_profile(sk: &SketchResult) -> FeatureError {
    let e = FeatureError::new(codes::NO_CLOSED_PROFILE);
    let a = crate::sketch::analyze::analyze(&sk.sketch, crate::sketch::analyze::NEAR_TOL, crate::sketch::analyze::TINY);
    let best = a.findings.iter().filter(|f| f.kind == "openEnd" && f.gap.is_some() && f.at.is_some()).min_by(|x, y| x.gap.partial_cmp(&y.gap).unwrap());
    let Some(f) = best else { return e };
    let (gap, at) = (f.gap.unwrap(), f.at.unwrap());
    let ents = f.entities.iter().chain(f.nearest.iter()).cloned().collect::<Vec<_>>().join(" and ");
    e.with("detail", Json::Str(format!("the outline is open: the end of {ents} is {gap:e} mm from the next open end, near ({:.6}, {:.6})", at[0], at[1])))
        .with("gap", Json::Num(gap))
        .with("hint", Json::Str("join the two ends (a coincident constraint on their points), or draw the missing piece".into()))
}

/// The ck-topo profile of a regenerated sketch (`noClosedProfile` when the
/// sketch has no region).
pub fn sketch_profile(sk: &SketchResult) -> Result<Profile, FeatureError> {
    all_regions(sk).and_then(uncrossed)
}

/// Every region of the sketch, not yet checked for crossing splines.
fn all_regions(sk: &SketchResult) -> Result<Profile, FeatureError> {
    finite_points(sk)?;
    if sk.profiles.regions.is_empty() {
        return Err(no_closed_profile(sk));
    }
    let lp = |l: &Vec<Seg>| -> Result<ProfileLoop, FeatureError> {
        Ok(ProfileLoop::new(l.iter().map(profile_seg).collect::<Result<_, _>>()?))
    };
    let mut regions = vec![];
    for r in &sk.profiles.regions {
        regions.push(ProfileRegion { outer: lp(&r.outer)?, holes: r.holes.iter().map(lp).collect::<Result<_, _>>()? });
    }
    Ok(Profile::new(sk.frame, regions))
}

/// `profileSelfIntersect {entity, at}`: a spline of the outline crosses itself.
pub const PROFILE_CROSSES: &str = "profileSelfIntersect";

/// Refuses a profile with a spline that crosses itself (see [`crossed_spline`]).
fn uncrossed(p: Profile) -> Result<Profile, FeatureError> {
    let loops = p.regions.iter().flat_map(|r| std::iter::once(&r.outer).chain(&r.holes));
    match loops.into_iter().find_map(|l| crossed_spline(&l.segs)) {
        Some(e) => Err(e),
        None => Ok(p),
    }
}

/// `profileSelfIntersect` when a spline of the chain crosses itself (in one piece, or between the pieces it was split
/// into). The region finder splits outlines where different entities cross, not where one spline does, so such an
/// outline reaches the sweep as it is and makes faces that run through each other. Lines, arcs and ellipses cannot cross
/// themselves.
pub(super) fn crossed_spline(segs: &[ProfileSeg]) -> Option<FeatureError> {
    let mut tags: Vec<&str> = segs.iter().filter(|s| matches!(s.curve, Curve2::BSpline(_))).map(|s| s.tag.as_str()).collect();
    tags.sort_unstable();
    tags.dedup();
    for tag in tags {
        // chords of the spline's pieces, 32 to a knot span
        let mut chords: Vec<(Vec2, Vec2)> = vec![];
        for s in segs.iter().filter(|s| s.tag == tag) {
            let Curve2::BSpline(c) = &s.curve else { continue };
            let mut ts: Vec<f64> = vec![s.t0, s.t1];
            ts.extend(c.knots.iter().copied().filter(|&k| k > s.t0 && k < s.t1));
            ts.sort_by(f64::total_cmp);
            ts.dedup();
            for w in ts.windows(2) {
                let at = |i: usize| s.curve.eval(w[0] + (w[1] - w[0]) * i as f64 / 32.0);
                chords.extend((0..32).map(|i| (at(i), at(i + 1))));
            }
        }
        if let Some(q) = crossing(chords) {
            return Some(
                FeatureError::new(PROFILE_CROSSES)
                    .with("entity", Json::Str(tag.to_string()))
                    .with("at", Json::Arr(vec![Json::Num(q.x), Json::Num(q.y)]))
                    .with("detail", Json::Str(format!("the spline {tag} crosses itself near ({:.4}, {:.4}), so the outline does not bound a region", q.x, q.y)))
                    .with("hint", Json::Str("move the spline points so the curve does not loop or double back".into())),
            );
        }
    }
    None
}

/// A point where two of the chords cross properly (each strictly separates the other's ends; chords that only share or
/// touch an end do not count).
fn crossing(mut chords: Vec<(Vec2, Vec2)>) -> Option<Vec2> {
    let left = |s: &(Vec2, Vec2)| s.0.x.min(s.1.x);
    chords.sort_by(|a, b| left(a).total_cmp(&left(b)));
    // signed distance of p from the line of s
    let side = |s: &(Vec2, Vec2), p: Vec2| {
        let d = s.1 - s.0;
        (d.x * (p.y - s.0.y) - d.y * (p.x - s.0.x)) / d.x.hypot(d.y).max(1e-300)
    };
    let apart = |a: f64, b: f64| a.min(b) < -1e-7 && a.max(b) > 1e-7;
    for (i, a) in chords.iter().enumerate() {
        let right = a.0.x.max(a.1.x);
        for b in chords[i + 1..].iter().take_while(|b| left(b) <= right) {
            let (p, q) = (side(a, b.0), side(a, b.1));
            if apart(p, q) && apart(side(b, a.0), side(b, a.1)) {
                return Some(b.0 + (b.1 - b.0) * (p / (p - q)));
            }
        }
    }
    None
}

/// `extrudeRegionNone {regions}`: the `regions` selection of an extrude /
/// revolve matched no closed region (empty list, or ids that are no region's
/// outer boundary). Never falls back to "all regions".
pub const REGION_NONE: &str = "extrudeRegionNone";
/// `extrudeRegionUnknown {ids}`: `regions` names ids that are no entity of the sketch.
pub const REGION_UNKNOWN: &str = "extrudeRegionUnknown";

/// Length of an outer-loop segment.
fn seg_len(s: &Seg) -> f64 {
    s.sample(32).windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum()
}

/// Which regions (`.0`, by index into `sk.profiles.regions`) and fills (`.1`, `sk.profiles.fills`) the entity
/// ids select: those whose OUTER loop carries one of the ids.
///
/// Regions: every one the id touches (a shared edge or a split entity selects all of them).
/// Fills (the faces of a ring cut by petal outlines ending on it): an id touching a face and a pocket of it
/// (a face whose entities shared with other faces are a strict subset of the other's: a petal outline, and
/// the ring minus the petals) goes to one of the two so each can be picked alone: to the face the id is
/// mostly drawn on (longest length of the entity on its outer loop), on a tie to the pocket.
fn faces_for_ids(sk: &SketchResult, ids: &[String]) -> (Vec<bool>, Vec<bool>) {
    use std::collections::BTreeSet;
    let (rs, fs) = (&sk.profiles.regions, &sk.profiles.fills);
    let mut reg = vec![false; rs.len()];
    let mut fill = vec![false; fs.len()];
    let near = |p: [f64; 2], q: [f64; 2]| (p[0] - q[0]).hypot(p[1] - q[1]) <= 1e-6;
    // entities of a fill's outer loop that border another fill
    let shared: Vec<BTreeSet<&str>> = fs
        .iter()
        .enumerate()
        .map(|(i, f)| {
            f.outer
                .iter()
                .filter(|s| fs.iter().enumerate().any(|(j, g)| j != i && g.outer.iter().any(|t| t.tag == s.tag && near(s.a, t.b) && near(s.b, t.a))))
                .map(|s| s.tag.as_str())
                .collect()
        })
        .collect();
    for id in ids {
        for (i, r) in rs.iter().enumerate() {
            reg[i] |= r.outer.iter().any(|s| &s.tag == id);
        }
        let hits: Vec<usize> = (0..fs.len()).filter(|&i| fs[i].outer.iter().any(|s| &s.tag == id)).collect();
        let cover = |i: usize| fs[i].outer.iter().filter(|s| &s.tag == id).map(seg_len).sum::<f64>();
        let mut drop = vec![false; fs.len()];
        for &host in &hits {
            for &pocket in &hits {
                if shared[pocket].len() < shared[host].len() && shared[pocket].is_subset(&shared[host]) {
                    if cover(host) > cover(pocket) * (1.0 + 1e-6) + 1e-9 {
                        drop[pocket] = true;
                    } else {
                        drop[host] = true;
                    }
                }
            }
        }
        for &i in &hits {
            fill[i] |= !drop[i];
        }
    }
    (reg, fill)
}

/// The profile of the sketch restricted to the feature's optional `regions`
/// selection (docs/spec-agent-interface.md, "Region selection").
///
/// `regions` is a list of sketch entity ids. A region is selected when any
/// segment of its OUTER loop carries one of the ids (so a GUI can pass
/// whatever the user clicked; a split entity piece or a shared entity can
/// select several regions). A selected region keeps all its hole loops.
/// Regions nested inside a selected one (an island in its hole) are separate
/// regions and stay out unless named themselves. Absent `regions` = every
/// region (unchanged behaviour). The kept regions keep sketch order, so one
/// selected region is named exactly as if it were alone in the sketch (no
/// `~k`); several get `~1..~n` over the selection.
pub fn selected_profile(sk: &SketchResult, f: &Feature) -> Result<Profile, FeatureError> {
    selected_profile_by(sk, f, "regions")
}

/// [`selected_profile`] reading the selection from another field (`wrap` calls it `profiles`).
pub fn selected_profile_by(sk: &SketchResult, f: &Feature, field: &str) -> Result<Profile, FeatureError> {
    // `regionAt` (with the `regions` field only): points in the sketch's plane, each picking the region (or fill)
    // that has the point inside it, for a region that none of the entity ids can pick alone
    let at: Vec<[f64; 2]> = match f.raw.get("regionAt").filter(|_| field == "regions") {
        None => Vec::new(),
        Some(v) => v
            .as_arr()
            .and_then(|a| {
                a.iter()
                    .map(|p| {
                        let p = p.as_arr()?;
                        Some([p.first()?.as_f64().filter(|v| v.is_finite())?, p.get(1)?.as_f64().filter(|v| v.is_finite())?])
                    })
                    .collect::<Option<Vec<_>>>()
            })
            .ok_or_else(|| FeatureError::new(codes::INVALID_VALUE).with("field", Json::Str("regionAt".into())))?,
    };
    let sel = match f.raw.get(field) {
        Some(sel) => Some(sel),
        None if at.is_empty() => return sketch_profile(sk),
        None => None,
    };
    let ids: Vec<String> = match sel {
        None => Vec::new(),
        Some(sel) => sel
            .as_arr()
            .and_then(|a| a.iter().map(|v| v.as_str().map(str::to_string)).collect::<Option<_>>())
            .ok_or_else(|| FeatureError::new(codes::INVALID_VALUE).with("field", Json::Str(field.into())))?,
    };
    let unknown: Vec<Json> = ids.iter().filter(|i| sk.sketch.entity(i).is_none()).map(|i| Json::Str(i.clone())).collect();
    if !unknown.is_empty() {
        return Err(FeatureError::new(REGION_UNKNOWN).with("ids", Json::Arr(unknown)));
    }
    let full = all_regions(sk)?;
    // the regions the ids touch, then the fills of subdivided components (a ring cut by petal outlines)
    let (mut preg, mut pfill) = faces_for_ids(sk, &ids);
    for p in &at {
        let mut hit = false;
        for (i, r) in sk.profiles.regions.iter().enumerate() {
            if r.contains(*p) {
                preg[i] = true;
                hit = true;
            }
        }
        for (i, r) in sk.profiles.fills.iter().enumerate() {
            if r.contains(*p) {
                pfill[i] = true;
                hit = true;
            }
        }
        if !hit {
            return Err(FeatureError::new(REGION_NONE).with("regionAt", Json::Arr(vec![Json::Num(p[0]), Json::Num(p[1])])));
        }
    }
    let lp = |l: &Vec<Seg>| -> Result<ProfileLoop, FeatureError> {
        Ok(ProfileLoop::new(l.iter().map(profile_seg).collect::<Result<_, _>>()?))
    };
    let mut regions: Vec<ProfileRegion> = vec![];
    let cands: Vec<&crate::sketch::profile::Region> = sk.profiles.regions.iter().chain(sk.profiles.fills.iter()).collect();
    let picked: Vec<bool> = preg.iter().chain(pfill.iter()).copied().collect();
    for (r, _) in cands.iter().zip(&picked).filter(|(_, p)| **p) {
        regions.push(ProfileRegion { outer: lp(&r.outer)?, holes: r.holes.iter().map(lp).collect::<Result<_, _>>()? });
    }
    // ids that bound no region's outer loop but a hole loop select that hole's filled disc (no holes)
    let matched: Vec<&String> = cands.iter().zip(&picked).filter(|(_, p)| **p).flat_map(|(r, _)| r.outer.iter().map(|s| &s.tag)).collect();
    let fill_tags: Vec<&String> = sk.profiles.fills.iter().flat_map(|r| r.outer.iter().map(|s| &s.tag)).collect();
    let unmatched: Vec<&String> = ids.iter().filter(|i| !matched.contains(i) && !fill_tags.contains(i)).collect();
    for (p, r) in full.regions.iter().zip(&sk.profiles.regions) {
        for (hp, h) in p.holes.iter().zip(&r.holes) {
            if h.iter().any(|s| unmatched.contains(&&s.tag)) {
                let outer = if hp.signed_area() < 0.0 { hp.reversed() } else { hp.clone() };
                let reg = ProfileRegion { outer, holes: vec![] };
                if !regions.contains(&reg) {
                    regions.push(reg);
                }
            }
        }
    }
    if regions.is_empty() {
        return Err(FeatureError::new(REGION_NONE).with("regions", Json::Arr(ids.into_iter().map(Json::Str).collect())));
    }
    uncrossed(Profile::new(sk.frame, regions))
}

/// Splits a profile into (regions that are not islands, islands): an island is a region whose outer
/// boundary is made of the same sketch entities as a hole of another region of the profile. `None`
/// when there is no such pair.
pub fn split_islands(p: &Profile) -> Option<(Profile, Profile)> {
    let key = |l: &ProfileLoop| -> Vec<String> {
        let mut k: Vec<String> = l.segs.iter().map(|s| s.tag.clone()).collect();
        k.sort_unstable();
        k
    };
    let holes: Vec<Vec<String>> = p.regions.iter().flat_map(|r| r.holes.iter().map(key)).collect();
    let (isl, base): (Vec<_>, Vec<_>) = p.regions.iter().cloned().partition(|r| holes.contains(&key(&r.outer)));
    if isl.is_empty() || base.is_empty() {
        return None;
    }
    Some((Profile::new(p.frame, base), Profile::new(p.frame, isl)))
}

/// How a feature's tool body was swept (kept so mirror / patterns can
/// rebuild it in place of reflecting a finished body).
#[derive(Debug, Clone)]
pub enum Recipe {
    Extrude { profile: Profile, opts: ExtrudeOpts },
    Revolve { profile: Profile, o: Vec3, d: Vec3, a0: f64, a1: f64 },
}

/// A swept tool body plus how it combines with the current body.
pub struct Tool {
    pub body: Body,
    pub combine: Combine,
    pub recipe: Option<Recipe>,
}

/// `through` length with a body (oracle probe: a flipped add `through`
/// from a plane 2000 below a 40×10×20 box gave a 2060.95 tool).
/// GUESS: distance from the sketch origin to the body box centre + box
/// diagonal + 10 (matches that probe to 3e-6).
pub fn through_len(frame_o: Vec3, body: &Body) -> f64 {
    let (lo, hi) = crate::features::body_box(body);
    let c = (lo + hi) * 0.5;
    frame_o.dist(c) + lo.dist(hi) + 10.0
}

fn sketch_of<'a>(state: &'a RegenState, f: &Feature) -> Result<&'a SketchResult, FeatureError> {
    f.raw
        .get("sketch")
        .and_then(|s| s.as_str())
        .and_then(|s| state.sketch(s))
        .ok_or_else(|| FeatureError::new(codes::MISSING_SKETCH))
}

fn topo_err(e: String) -> FeatureError {
    // ck-topo error strings are the oracle codes where pinned
    // (draftTooLarge, draftUnsupported, draftFailed); others are GUESSes.
    FeatureError::new(&e)
}

/// `twistCentre` (sketch xy, default the sketch origin): the axis a twist turns about and the point an `endScale` scales about.
fn twist_centre(f: &Feature) -> Vec2 {
    let c = f.raw.get("twistCentre").and_then(|c| c.as_arr()).filter(|a| a.len() == 2);
    c.map_or(Vec2::ZERO, |a| Vec2::new(a[0].as_f64().unwrap_or(0.0), a[1].as_f64().unwrap_or(0.0)))
}

/// Refusals of an extrude with an `endScale` other than 1 (a hint each): a factor that is not a positive finite number
/// (or so small the far section is a point), a draft angle or a twist as well, an end that is not a plane parallel to the sketch.
fn check_end_scale(state: &RegenState, f: &Feature, k: f64, draft: f64, end: End, extras: &EndExtras) -> Result<(), FeatureError> {
    let bad = |detail: String, hint: &str| {
        FeatureError::new(codes::INVALID_VALUE)
            .with("field", Json::Str("endScale".into()))
            .with("detail", Json::Str(detail))
            .with("hint", Json::Str(hint.into()))
    };
    if !k.is_finite() || k <= 0.0 {
        return Err(bad(format!("endScale {k} is not a positive number"), "use an endScale above 0 (1 = no scaling, 0.5 = half size at the far end)"));
    }
    if k < ck_ops::scaled_extrude::MIN_SCALE {
        return Err(bad(
            format!("endScale {k:e} makes the far section a point"),
            "use an endScale of at least 1e-6; a pointed end (a cone or pyramid) is a loft to a point",
        ));
    }
    let unsupported = |detail: &str, hint: &str| {
        FeatureError::new("draftUnsupported").with("detail", Json::Str(detail.into())).with("hint", Json::Str(hint.into()))
    };
    if draft != 0.0 {
        return Err(unsupported("a draft angle and an end scale both taper the sides", "use either a draft angle or an end scale"));
    }
    if state.num(f, "twist", 0.0)? != 0.0 {
        return Err(unsupported("an end scale together with a twist is not supported", "use either a twist or an end scale"));
    }
    if matches!(end, End::UpToNext | End::Through | End::ThroughBoth) || extras.clip.is_some() || extras.start_clip.is_some() || extras.to_body.is_some() {
        return Err(bad(
            "an end scale needs an end at a set distance (the scale is reached at the far end)".into(),
            "use a blind or mid-plane end (or an end on a plane parallel to the sketch), or drop the endScale",
        ));
    }
    Ok(())
}

fn scale_err(e: String) -> FeatureError {
    match e.as_str() {
        "scaleDegenerate" => FeatureError::new("invalidValue")
            .with("field", Json::Str("endScale".into()))
            .with("detail", Json::Str("a section edge collapses to a point at this scale".into()))
            .with("hint", Json::Str("use a larger endScale".into())),
        _ => topo_err(e),
    }
}

/// How far a free-form profile curve may lie from a face boundary and still be that boundary (mm).
const RIM_SNAP: f64 = 2e-2;
/// ... or this fraction of the profile's size, whichever is larger (a spline through 32 points per edge of a 150 mm outline
/// ends up to 2.3e-2 mm off the rim, 1.5e-4 of its size).
const RIM_SNAP_REL: f64 = 5e-4;

/// Distance from `q` to the segment `a`-`b`.
fn seg_dist(a: Vec3, b: Vec3, q: Vec3) -> f64 {
    let d = b - a;
    let l2 = d.dot(d);
    let t = if l2 > 0.0 { ((q - a).dot(d) / l2).clamp(0.0, 1.0) } else { 0.0 };
    (a + d * t).dist(q)
}

/// A profile loop made of free-form sketch curves (splines through points) that follows the boundary loop of a planar
/// face of `body` lying in the sketch plane (a boss or pocket sketched from "converted edges" of the face) is replaced
/// by that boundary's own edge curves. The sketch spline only passes THROUGH points sampled on the rim, so it is
/// 1e-4 .. 1e-3 mm off it: the tool's wall would run beside the body's rim instead of along it, and the boolean could
/// neither merge the two edges nor close the sliver between them (`booleanFailed`, `openEdge`). Segments keep the tag
/// of the sketch segment nearest to each edge, so the faces are named as before.
fn snap_to_face_rim(profile: &mut Profile, body: &Body) {
    use ck_geom::surface::Surface;
    let fr = profile.frame;
    let to3 = |p: Vec2| fr.o + fr.x * p.x + fr.y * p.y;
    let to2 = |q: Vec3| Vec2::new((q - fr.o).dot(fr.x), (q - fr.o).dot(fr.y));
    // the planar faces in the sketch plane
    let faces: Vec<_> = body
        .face_ids()
        .filter(|&f| matches!(&body.face(f).surface, Surface::Plane { frame } if frame.z.dot(fr.z).abs() > 1.0 - 1e-9 && (frame.o - fr.o).dot(fr.z).abs() < 1e-6))
        .collect();
    if faces.is_empty() {
        return;
    }
    let dist_edge = |e: ck_topo::body::EdgeId, q: Vec3| -> f64 {
        let ed = body.edge(e);
        let t = ed.curve.closest_param(q);
        let t = if ed.curve.period().is_some() { t } else { t.clamp(ed.t0, ed.t1) };
        ed.curve.eval(t).dist(q)
    };
    let loop_pts = |l: &ProfileLoop, n: usize| -> Vec<Vec3> {
        let mut v = vec![];
        for s in &l.segs {
            let (a, b) = (s.t_start(), s.t_end());
            v.extend((0..n).map(|k| to3(s.curve.eval(a + (b - a) * k as f64 / n as f64))));
        }
        v
    };
    for r in profile.regions.iter_mut() {
        let loops: Vec<&mut ProfileLoop> = std::iter::once(&mut r.outer).chain(r.holes.iter_mut()).collect();
        for lp in loops {
            if !lp.segs.iter().any(|s| matches!(s.curve, Curve2::BSpline(_))) {
                continue;
            }
            let pts = loop_pts(lp, 24);
            let snap = {
                let (mut lo, mut hi) = (pts[0], pts[0]);
                for q in &pts {
                    lo = Vec3::new(lo.x.min(q.x), lo.y.min(q.y), lo.z.min(q.z));
                    hi = Vec3::new(hi.x.max(q.x), hi.y.max(q.y), hi.z.max(q.z));
                }
                RIM_SNAP.max(RIM_SNAP_REL * (hi - lo).len())
            };
            let dense = loop_pts(lp, 240);
            'faces: for &fc in &faces {
                for &l in &body.face(fc).loops {
                    let cos: Vec<_> = body.lp(l).coedges.iter().copied().filter(|&c| body.coedge(c).alive).collect();
                    let edges: Vec<_> = cos.iter().map(|&c| body.coedge(c).edge).collect();
                    if edges.is_empty() {
                        continue;
                    }
                    // profile -> boundary
                    if pts.iter().any(|&q| edges.iter().map(|&e| dist_edge(e, q)).fold(f64::INFINITY, f64::min) > snap) {
                        continue;
                    }
                    // boundary -> profile (the whole boundary is covered, not a part of it)
                    let covered = edges.iter().all(|&e| {
                        let ed = body.edge(e);
                        (0..=8).all(|k| {
                            let q = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / 8.0);
                            dense.windows(2).map(|w| seg_dist(w[0], w[1], q)).fold(f64::INFINITY, f64::min) <= snap
                        })
                    });
                    if !covered {
                        continue;
                    }
                    let mut segs = vec![];
                    for &c in &cos {
                        let (rev, ed) = (body.coedge(c).rev, body.edge(body.coedge(c).edge));
                        let mid = to2(ed.curve.eval(0.5 * (ed.t0 + ed.t1)));
                        let tag = lp
                            .segs
                            .iter()
                            .min_by(|a, b| {
                                let d = |s: &ProfileSeg| (0..=8).map(|k| s.curve.eval(s.t0 + (s.t1 - s.t0) * k as f64 / 8.0).dist(mid)).fold(f64::INFINITY, f64::min);
                                d(a).total_cmp(&d(b))
                            })
                            .map_or_else(|| "e1".to_string(), |s| s.tag.clone());
                        let seg = match &ed.curve {
                            ck_geom::curve::Curve::Line { .. } => ProfileSeg::line(&tag, to2(ed.curve.eval(ed.t0)), to2(ed.curve.eval(ed.t1))),
                            ck_geom::curve::Curve::BSpline(b) => ProfileSeg { tag, curve: Curve2::BSpline(b.map(to2)), t0: ed.t0, t1: ed.t1, rev: false },
                            other => match other.to_nurbs_within(ed.t0, ed.t1, 1e-9) {
                                Ok((b, _)) => {
                                    let (t0, t1) = b.domain();
                                    ProfileSeg { tag, curve: Curve2::BSpline(b.map(to2)), t0, t1, rev: false }
                                }
                                Err(_) => return,
                            },
                        };
                        // (a face's loop runs along its coedges; `rev` says the edge is walked backwards)
                        segs.push(if rev { seg.reversed() } else { seg });
                    }
                    let mut new = ProfileLoop::new(segs);
                    if new.max_gap() > 1e-6 {
                        continue;
                    }
                    if new.signed_area() * lp.signed_area() < 0.0 {
                        new = new.reversed();
                    }
                    *lp = new;
                    break 'faces;
                }
            }
        }
    }
}

/// `extrude`. `has_body`: whether a body exists (cut / upToNext targets).
pub fn exec_extrude(state: &RegenState, f: &Feature, body: Option<&Body>) -> Result<Tool, FeatureError> {
    exec_extrude_ex(state, f, body, &mut EndExtras::default())
}

/// `extrude` with the reference end conditions' side channel (see [`EndExtras`]).
pub fn exec_extrude_ex(state: &RegenState, f: &Feature, body: Option<&Body>, extras: &mut EndExtras) -> Result<Tool, FeatureError> {
    let has_body = body.is_some();
    let FeatureKind::Extrude { op, end, flip, draft_out, .. } = &f.kind else { unreachable!() };
    // Oracle: a cut goes AGAINST the sketch normal unless `flip`.
    let flip = &(*flip ^ matches!(op, Op::Cut | Op::Intersect));
    let sk = sketch_of(state, f)?;
    let depth = state.size(f, "depth", 0.0)?;
    let draft = state.num(f, "draft", 0.0)?;
    let (mut profile, thin_on) = super::thin::feature_profile(state, sk, f)?;
    if let (false, Some(b)) = (thin_on, body) {
        snap_to_face_rim(&mut profile, b);
    }
    if depth < MIN_DEPTH && matches!(end, End::Blind | End::Mid) {
        // The reference clamps (see the module doc) and builds the 1e-6 sliver, so this stays a warning, not a refusal.
        extras.warnings.push(zero_depth_warning(depth));
    }
    let depth = depth.max(MIN_DEPTH);
    let combine = Combine::of(*op);
    let object = super::extrude_object::wanted(f, *end)?;
    let mut o = if object {
        // To object / From object: the profile is carried to where the sweep starts; the trims are the caller's
        let p = super::extrude_object::plan(state, f, &sk.frame, &profile, *flip, *end, depth, body, extras)?;
        let d = if *flip { -sk.frame.z } else { sk.frame.z };
        profile.frame.o = profile.frame.o + d * p.s0;
        extras.clip = p.end_clip;
        extras.start_clip = p.start_clip;
        extras.to_body = p.to_body;
        let l = p.len.max(MIN_DEPTH);
        if *flip {
            ExtrudeOpts::flipped(l)
        } else {
            ExtrudeOpts::blind(l)
        }
    } else {
        match end {
            End::Blind if *flip => ExtrudeOpts::flipped(depth),
            End::Blind => ExtrudeOpts::blind(depth),
            End::Mid => ExtrudeOpts::mid(depth),
            // upToNext with a body: a `through` tool, trimmed by the caller
            // (`Brep::up_to_next`); without one: nothingToCut (oracle).
            End::UpToNext if !has_body => return Err(crate::messages::no_body()),
            End::Through | End::ThroughBoth | End::UpToNext => {
                let l = body.map_or(THROUGH_EMPTY, |b| through_len(sk.frame.o, b));
                match end {
                    End::ThroughBoth => ExtrudeOpts::mid(2.0 * l),
                    _ if *flip => ExtrudeOpts::flipped(l),
                    _ => ExtrudeOpts::blind(l),
                }
            }
            End::UpToFace | End::OffsetFromFace | End::UpToPoint => {
                // The reference is resolved against the body (persistent face names); with no body every face
                // reference is missing (oracle). A reference that cannot be reached falls back to a blind
                // extrude of `depth` plus an `endConditionFallback` warning (unless `strictEnd`).
                let planned = match extras.force_fallback.take() {
                    Some(e) => Err(e),
                    None => plan_end(state, f, &sk.frame, &profile, *flip, *end, body, extras),
                };
                match planned {
                    Ok(p) => {
                        extras.clip = p.clip;
                        let l = p.depth.max(MIN_DEPTH);
                        if *flip {
                            ExtrudeOpts::flipped(l)
                        } else {
                            ExtrudeOpts::blind(l)
                        }
                    }
                    Err(e) if !strict_end(f) && is_unreachable(&e.code) => {
                        extras.warnings.push(fallback_warning(*end, &e, depth));
                        if *flip {
                            ExtrudeOpts::flipped(depth)
                        } else {
                            ExtrudeOpts::blind(depth)
                        }
                    }
                    Err(e) => return Err(e),
                }
            }
            End::ToObject => unreachable!("toObject takes the object path"),
            End::Unknown => {
                let e = f.raw.get("end").cloned().unwrap_or(Json::Null);
                return Err(FeatureError::new(UNKNOWN_END).with("end", e));
            }
        }
    };
    if combine.needs_body() && !has_body {
        return Err(crate::messages::no_body());
    }
    // `endScale`: the profile scales linearly to this factor at the far end (see `ck_ops::scaled_extrude`)
    let end_scale = state.num(f, "endScale", 1.0)?;
    let scaled = end_scale != 1.0;
    if scaled {
        check_end_scale(state, f, end_scale, draft, *end, extras)?;
    }
    if draft != 0.0 && !scaled {
        o.draft = draft.abs().to_radians() * if *draft_out { -1.0 } else { 1.0 };
        if *end == End::Mid || *end == End::ThroughBoth {
            // oracle: two drafted halves united (boolean Unite) - needs ck-ops
            return Err(FeatureError::new(&todo("mid-plane drafted extrude (boolean unite)")));
        }
    }
    // GUESS (not an oracle option): `twist` degrees over the full depth about
    // the axis through `twistCentre` (sketch xy, default the sketch origin).
    let twist = state.num(f, "twist", 0.0)?;
    if twist != 0.0 {
        if o.draft != 0.0 || matches!(end, End::UpToNext) {
            return Err(FeatureError::new("draftUnsupported"));
        }
        if extras.clip.is_some() || extras.start_clip.is_some() || extras.to_body.is_some() {
            return Err(FeatureError::new(codes::INVALID_VALUE)
                .with("detail", Json::Str("a twist cannot end on a slanted plane or a body".into()))
                .with("hint", Json::Str("drop the twist, or end on a plane parallel to the sketch".into())));
        }
        let centre = twist_centre(f);
        let body = ck_ops::sweep::twist_extrude(&f.id, &profile, o, twist.to_radians(), centre).map_err(topo_err)?;
        return Ok(Tool { body, combine, recipe: None });
    }
    let centre = twist_centre(f);
    let to_body = extras.to_body.is_some();
    let build = |p: &Profile| -> Result<Body, FeatureError> {
        if scaled {
            ck_ops::scaled_extrude::scaled_extrude(&f.id, p, o, end_scale, centre).map_err(scale_err)
        } else if o.draft != 0.0 {
            match super::draft::drafted_extrude(&f.id, p, o) {
                // a tool that ends on a body only has to reach it (see `drafted_extrude_short`)
                Err(e) if to_body && e.code == "draftTooLarge" => super::draft::drafted_extrude_short(&f.id, p, o).ok_or(e),
                r => r,
            }
        } else {
            extrude(&f.id, p, o).map_err(topo_err)
        }
    };
    let body = match f.raw.get("regions").or_else(|| f.raw.get("regionAt")).filter(|_| !thin_on).and_then(|_| split_islands(&profile)) {
        // a selected region that fills a hole of another selected one: sweep the two apart and unite
        // them, so the shared wall disappears and the caps merge (one lump, not two touching ones)
        Some((base, islands)) => {
            let a = build(&base)?;
            let b = build(&islands)?;
            let out = ck_ops::boolean::boolean(&a, &b, ck_ops::boolean::Op::Union, 1e-6).map_err(|e| FeatureError::new(&e))?;
            out.body
        }
        None => build(&profile)?,
    };
    let recipe = if scaled || extras.clip.is_some() || extras.start_clip.is_some() || extras.to_body.is_some() { None } else { Some(Recipe::Extrude { profile, opts: o }) };
    Ok(Tool { body, combine, recipe })
}

pub const UNKNOWN_END: &str = "unknownEnd";
/// `upToFaceBehind` / `upToFaceOutside` / `upToFaceUnsupported` / `upToPointBehind`: oracle codes
/// (kernel.strings) for an end reference the extrusion cannot reach.
pub const UP_TO_FACE_BEHIND: &str = "upToFaceBehind";
pub const UP_TO_FACE_OUTSIDE: &str = "upToFaceOutside";
pub const UP_TO_FACE_UNSUPPORTED: &str = "upToFaceUnsupported";
pub const UP_TO_POINT_BEHIND: &str = "upToPointBehind";
/// Boolean that trims a slanted end failed (REBUILD-ONLY code, always downgraded).
pub const END_CLIP_FAILED: &str = "endClipFailed";
/// Warning (REBUILD-ONLY): the end reference was unreachable, the feature ran as a blind extrude of
/// `depth`. Params: `end`, `reason` (the error code that was downgraded), its own params, `depth`.
pub const END_FALLBACK: &str = "endConditionFallback";
/// Warning (REBUILD-ONLY): the face id of `endRef` no longer exists, the face was re-found by its
/// `~k` family or its `at` anchor. Params `from`, `to`.
pub const END_REF_RELINKED: &str = "endRefRelinked";

/// Codes of an end reference that can be downgraded to a fallback (never `missingReference`).
pub fn is_unreachable(code: &str) -> bool {
    matches!(code, UP_TO_FACE_BEHIND | UP_TO_FACE_OUTSIDE | UP_TO_FACE_UNSUPPORTED | UP_TO_POINT_BEHIND | END_CLIP_FAILED)
}

fn strict_end(f: &Feature) -> bool {
    matches!(f.raw.get("strictEnd"), Some(Json::Bool(true)))
}

/// Warning: a blind or mid-plane extrude has depth 0 (or less, or none given); it was built as a sliver of
/// [`MIN_DEPTH`], which is not a usable solid and can make later booleans fail. Params: `depth`, `built`, `hint`.
pub const EXTRUDE_ZERO_DEPTH: &str = "extrudeZeroDepth";

pub fn zero_depth_warning(depth: f64) -> FeatureError {
    FeatureError::new(EXTRUDE_ZERO_DEPTH)
        .with("depth", Json::Num(depth))
        .with("built", Json::Num(MIN_DEPTH))
        .with("hint", Json::Str("depth is 0; give a non-zero depth, or drop the feature (a zero-thickness extrude leaves a sliver that later booleans can fail on)".into()))
}

pub fn fallback_warning(end: End, e: &FeatureError, depth: f64) -> FeatureError {
    let name = match end {
        End::UpToFace => "upToFace",
        End::OffsetFromFace => "offsetFromFace",
        End::UpToPoint => "upToPoint",
        _ => "",
    };
    let mut w = FeatureError::new(END_FALLBACK)
        .with("end", Json::Str(name.into()))
        .with("reason", Json::Str(e.code.clone()))
        .with("fallback", Json::Str("blind".into()))
        .with("depth", Json::Num(depth));
    for (k, v) in &e.params {
        w = w.with(k, v.clone());
    }
    w
}

/// Side channel of [`exec_extrude_ex`]: warnings to report, the trim a slanted end needs, and a
/// forced fallback (set by the caller when the trim itself failed).
#[derive(Default)]
pub struct EndExtras {
    pub warnings: Vec<FeatureError>,
    pub clip: Option<EndClip>,
    pub force_fallback: Option<FeatureError>,
    /// From object on a slanted plane: the trim before the start (the cap most towards `w` takes the new face).
    pub start_clip: Option<EndClip>,
    /// To object on a body: the long tool is cut back to where it meets the body.
    pub to_body: Option<super::extrude_object::ToBody>,
}

/// A slanted end plane: the tool is cut by the half-space beyond `p0` (towards `w`).
#[derive(Debug, Clone, Copy)]
pub struct EndClip {
    pub p0: Vec3,
    /// Unit normal pointing to the side that is removed.
    pub w: Vec3,
}

struct EndPlan {
    depth: f64,
    clip: Option<EndClip>,
}

fn bad_ref(field: &str) -> FeatureError {
    FeatureError::new(codes::MISSING_REFERENCE).with("field", Json::Str(field.into()))
}

pub(crate) fn json_pt(j: &Json) -> Option<Vec3> {
    let a = j.as_arr()?;
    if a.len() != 3 {
        return None;
    }
    Some(Vec3::new(a[0].as_f64()?, a[1].as_f64()?, a[2].as_f64()?))
}

pub(crate) fn strip_region(n: &ck_topo::body::FaceName) -> String {
    let mut m = n.clone();
    m.region = None;
    m.id()
}

/// Persistent-name lookup of a face: the exact id; else the unique face of the same `~k` family
/// (`F4.S.e1` finds `F4.S.e1~2` when a profile gained regions, and vice versa); else, with an `at`
/// anchor, the planar face through that point. `Some((face, relinked))`.
pub fn resolve_face(body: &Body, id: &str, at: Option<Vec3>) -> Option<(ck_topo::body::FaceId, bool)> {
    if let Some(f) = body.find_face(id) {
        return Some((f, false));
    }
    let base = id.split('~').next().unwrap_or(id);
    let fam: Vec<_> = body.face_ids().filter(|&f| strip_region(&body.face(f).name) == base).collect();
    if fam.len() == 1 {
        return Some((fam[0], true));
    }
    let at = at?;
    let pool: Vec<_> = if fam.is_empty() { body.face_ids().collect() } else { fam };
    // the anchor must pick exactly one planar face (a corner or an edge point is ambiguous)
    let hits: Vec<_> = pool
        .into_iter()
        .filter(|&f| {
            let face = body.face(f);
            matches!(face.surface, ck_geom::surface::Surface::Plane { .. })
                && face.surface.distance(at) <= 1e-4
                && ck_ops::boolean::classify::point_in_face(body, f, at, 1e-5) != ck_ops::boolean::classify::Where::Out
        })
        .collect();
    (hits.len() == 1).then(|| (hits[0], true))
}

/// World points along the profile boundaries (end points and interior samples).
pub(super) fn profile_samples(p: &Profile) -> Vec<Vec3> {
    let mut out = vec![];
    for r in &p.regions {
        for l in std::iter::once(&r.outer).chain(r.holes.iter()) {
            for s in &l.segs {
                for k in 0..=8 {
                    let t = s.t0 + (s.t1 - s.t0) * k as f64 / 8.0;
                    let q = s.curve.eval(t);
                    out.push(p.frame.o + p.frame.x * q.x + p.frame.y * q.y);
                }
            }
        }
    }
    out
}

/// [`vertex_of`] without the relink warnings (a pattern's To Object vertex).
pub(crate) fn vertex_near(body: &Body, faces: &[String], at: Vec3) -> Option<Vec3> {
    if faces.is_empty() {
        return None;
    }
    vertex_of(body, faces, at, &mut EndExtras::default())
}

/// A vertex shared by the named faces, nearest `at` (persistent: faces by name, the vertex by position).
fn vertex_of(body: &Body, faces: &[String], at: Vec3, extras: &mut EndExtras) -> Option<Vec3> {
    let mut cands: Vec<ck_topo::body::VertexId> = vec![];
    for (i, name) in faces.iter().enumerate() {
        let (f, re) = resolve_face(body, name, Some(at))?;
        if re {
            extras.warnings.push(FeatureError::new(END_REF_RELINKED).with("from", Json::Str(name.clone())).with("to", Json::Str(body.face_id_str(f))));
        }
        let mut vs = vec![];
        for e in body.face_edges(f) {
            vs.push(body.edge(e).v0);
            vs.push(body.edge(e).v1);
        }
        if i == 0 {
            cands = vs;
        } else {
            cands.retain(|v| vs.contains(v));
        }
    }
    cands.into_iter().map(|v| body.vertex(v).p).min_by(|a, b| a.dist(at).total_cmp(&b.dist(at)))
}

/// Where a reference end condition stops: the end plane's distance along the extrusion and, when the
/// plane is slanted against the sketch, the trim it needs.
///
/// * `upToFace`: `endRef` = `{"kind":"face","id":"F2.C1","at":[x,y,z]}` (or the bare id). Planar faces only
///   (`upToFaceUnsupported` otherwise); the face must lie ahead of the whole profile
///   (`upToFaceBehind`) and cover it along the extrusion (`upToFaceOutside`).
/// * `offsetFromFace`: the same face, its plane moved by `offset` along the face's outward normal
///   (negative = into the material); no coverage test.
/// * `upToPoint`: `endRef` = `[x,y,z]`, `{"kind":"point","at":[x,y,z]}` or `{"kind":"vertex","faces":[..],"at":[..]}`;
///   the end plane is parallel to the sketch through the point (`upToPointBehind`).
#[allow(clippy::too_many_arguments)]
fn plan_end(
    state: &RegenState,
    f: &Feature,
    fr: &ck_core::linalg::Frame,
    profile: &Profile,
    flip: bool,
    end: End,
    body: Option<&Body>,
    extras: &mut EndExtras,
) -> Result<EndPlan, FeatureError> {
    let r = f.raw.get("endRef").filter(|v| !matches!(v, Json::Null)).ok_or_else(|| bad_ref("endRef"))?;
    let d = if flip { -fr.z } else { fr.z };
    let pts = profile_samples(profile);
    let mut face = None;
    // (a point on the end plane, its normal)
    let (p0, mm): (Vec3, Vec3) = if end == End::UpToPoint {
        let kind = r.get("kind").and_then(|k| k.as_str());
        let pt = if let Some(p) = json_pt(r) {
            p
        } else if let (Some("point"), Some(p)) = (kind, r.get("at").and_then(json_pt)) {
            p
        } else if kind == Some("vertex") {
            let faces: Vec<String> =
                r.get("faces").and_then(|a| a.as_arr()).map(|a| a.iter().filter_map(|v| v.as_str().map(str::to_string)).collect()).unwrap_or_default();
            let at = r.get("at").and_then(json_pt).unwrap_or(Vec3::ZERO);
            if faces.is_empty() {
                return Err(bad_ref("endRef"));
            }
            vertex_of(body.ok_or_else(|| bad_ref("endRef"))?, &faces, at, extras).ok_or_else(|| bad_ref("endRef"))?
        } else {
            return Err(bad_ref("endRef"));
        };
        (pt, fr.z)
    } else {
        let body = body.ok_or_else(|| bad_ref("endRef"))?;
        let (id, at) = match r {
            Json::Str(s) => (s.clone(), None),
            _ => (r.get("id").and_then(|v| v.as_str()).ok_or_else(|| bad_ref("endRef"))?.to_string(), r.get("at").and_then(json_pt)),
        };
        let (fid, relinked) = resolve_face(body, &id, at).ok_or_else(|| bad_ref("endRef").with("face", Json::Str(id.clone())))?;
        if relinked {
            extras.warnings.push(FeatureError::new(END_REF_RELINKED).with("from", Json::Str(id.clone())).with("to", Json::Str(body.face_id_str(fid))));
        }
        let fc = body.face(fid);
        let ck_geom::surface::Surface::Plane { frame } = &fc.surface else {
            return Err(FeatureError::new(UP_TO_FACE_UNSUPPORTED).with("face", Json::Str(id)));
        };
        let out = if fc.sense { frame.z } else { -frame.z };
        let mut p0 = frame.o;
        if end == End::OffsetFromFace {
            p0 = p0 + out * state.num(f, "offset", 0.0)?;
        }
        face = Some(fid);
        (p0, out)
    };
    let behind = || FeatureError::new(if end == End::UpToPoint { UP_TO_POINT_BEHIND } else { UP_TO_FACE_BEHIND });
    let c = d.dot(mm);
    if c.abs() < 1e-9 {
        return Err(behind());
    }
    let ts: Vec<f64> = pts.iter().map(|q| (p0 - *q).dot(mm) / c).collect();
    let (tmin, tmax) = ts.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, &t| (a.0.min(t), a.1.max(t)));
    if tmin <= 1e-9 {
        return Err(behind());
    }
    if let (End::UpToFace, Some(fid), Some(body)) = (end, face, body) {
        for (q, t) in pts.iter().zip(&ts) {
            if ck_ops::boolean::classify::point_in_face(body, fid, *q + d * *t, 1e-5) == ck_ops::boolean::classify::Where::Out {
                return Err(FeatureError::new(UP_TO_FACE_OUTSIDE).with("face", Json::Str(body.face_id_str(fid))));
            }
        }
    }
    let slanted = tmax - tmin > 1e-7;
    let clip = slanted.then(|| EndClip { p0, w: if c > 0.0 { mm } else { -mm } });
    Ok(EndPlan { depth: tmax, clip })
}

/// upToNext found no face to stop at (oracle code).
pub const UP_TO_NEXT_NONE: &str = "upToNextNone";
/// upToNext add whose tool never meets the body (oracle code).
pub const UP_TO_NEXT_OPEN: &str = "upToNextOpen";
pub const MISSING_AXIS: &str = "missingAxis";
/// The revolve axis is not a line in the profile's plane.
pub const REVOLVE_AXIS_NOT_IN_PLANE: &str = "revolveAxisNotInPlane";

/// Error for a feature or option that is not built yet: the stable code `notImplemented` with the
/// name of the feature or option in `what` (see `FeatureError::new`).
pub fn todo(what: &str) -> String {
    format!("notImplemented;what={what}")
}

/// Revolve axis, in world coordinates: a line entity id of the profile's own sketch, or
/// `{"sketch": <sketch id>, "id": <line id>}` for a line of another sketch (entity ids restart in
/// each sketch, so the owner is named).
pub(super) fn sketch_axis(state: &RegenState, sk: &SketchResult, axis: &Json) -> Option<(Vec3, Vec3)> {
    let (owner, id) = match axis {
        Json::Str(id) => (sk, id.as_str()),
        _ => (state.sketch(axis.get("sketch")?.as_str()?)?, axis.get("id")?.as_str()?),
    };
    let SketchEntity::Line { p1, p2, .. } = owner.sketch.entity(id)? else { return None };
    let (a, b) = (owner.sketch.point_xy(p1)?, owner.sketch.point_xy(p2)?);
    let fr = &owner.frame;
    let w = |p: [f64; 2]| fr.o + fr.x * p[0] + fr.y * p[1];
    let (a, b) = (w(a), w(b));
    let d = (b - a).try_normalize()?;
    Some((a, d))
}

/// The largest distance of the profile's boundary (sampled) from the axis line through `o` along unit `d`.
fn profile_reach(profile: &Profile, o: Vec3, d: Vec3) -> f64 {
    let fr = &profile.frame;
    let mut reach = 0.0f64;
    for reg in &profile.regions {
        for l in reg.loops() {
            for s in &l.segs {
                for k in 0..=8 {
                    let q = s.curve.eval(s.t0 + (s.t1 - s.t0) * k as f64 / 8.0);
                    let r = (fr.o + fr.x * q.x + fr.y * q.y) - o;
                    reach = reach.max((r - d * r.dot(d)).len());
                }
            }
        }
    }
    reach
}

/// `revolve`.
pub fn exec_revolve(state: &RegenState, f: &Feature, has_body: bool) -> Result<Tool, FeatureError> {
    let FeatureKind::Revolve { op, end, flip, .. } = &f.kind else { unreachable!() };
    let sk = sketch_of(state, f)?;
    let angle = state.num(f, "angle", 360.0)?;
    let (o, d) = f
        .raw
        .get("axis")
        .and_then(|a| sketch_axis(state, sk, a))
        .ok_or_else(|| FeatureError::new(MISSING_AXIS))?;
    let (profile, _) = super::thin::feature_profile(state, sk, f)?;
    // An axis out of the profile's plane (square to it, tilted, or in a parallel plane) would turn the profile through
    // itself or off its own plane: refused with the reason (the builder refuses it too, with the bare code).
    let fz = profile.frame.z;
    if fz.dot(d).abs() > 1e-9 || fz.dot(o - profile.frame.o).abs() > 1e-6 {
        let why = if fz.dot(d).abs() > 1e-9 { "the axis is not parallel to the profile's sketch plane" } else { "the axis lies in a plane parallel to the profile's but apart from it" };
        return Err(FeatureError::new(REVOLVE_AXIS_NOT_IN_PLANE)
            .with("detail", Json::Str(format!("{why}: a revolve turns the profile about a line in its own plane")))
            .with("hint", Json::Str("pick an axis line drawn in the profile's sketch, or in a sketch on the same plane".into())));
    }
    // A turn of 0 (or one so small that no point of the profile moves by more than the model tolerance) sweeps no solid:
    // its start and end faces lie on each other. Refused with the reason before anything is built.
    let reach = profile_reach(&profile, o, d);
    let travel = reach * angle.abs().min(360.0).to_radians();
    if !angle.is_finite() || angle.abs() < 1e-9 || travel <= 10.0 * super::TOL {
        let detail = if angle.is_finite() && angle.abs() >= 1e-9 {
            format!("the revolve angle of {angle:e} deg moves the profile by {travel:.1e} mm at most, less than the model tolerance, so it makes no solid")
        } else {
            "the revolve angle is 0 deg, so the profile is not turned and makes no solid".into()
        };
        return Err(FeatureError::new(codes::INVALID_VALUE)
            .with("detail", Json::Str(detail))
            .with("hint", Json::Str("enter an angle above 0 deg (360 for a full turn)".into())));
    }
    // pinned: a region on both sides of the axis -> profileCrossesAxis. A whole circle or ellipse centred on the axis (and
    // symmetric about it) revolved a full turn is read as its half (a sphere or spheroid); other crossings say why.
    let profile = if super::surface_extrude::crosses_axis(&profile, o, d) {
        let refuse = |detail: String, hint: &str| {
            FeatureError::new(super::surface_extrude::PROFILE_CROSSES_AXIS).with("detail", Json::Str(detail)).with("hint", Json::Str(hint.into()))
        };
        let half = super::surface_extrude::axis_symmetric_half(&profile, o, d).map_err(|why| {
            refuse(why, "draw only the half of the profile on one side of the axis (close it with a line along the axis), or move it off the axis")
        })?;
        if angle.abs() < 360.0 - 1e-9 {
            return Err(refuse(
                "the profile is symmetric about the axis but lies on both sides of it: through less than a full turn its two halves sweep two separate wedges".into(),
                "revolve it a full turn (360 deg), or draw only the half on one side of the axis",
            ));
        }
        half
    } else {
        profile
    };
    let combine = Combine::of(*op);
    if combine.needs_body() && !has_body {
        return Err(crate::messages::no_body());
    }
    let mut a = angle.to_radians();
    if a.abs() >= TAU {
        a = TAU * a.signum();
    }
    if *flip {
        a = -a;
    }
    let (a0, a1) = if *end == End::Mid { (-a / 2.0, a / 2.0) } else { (0.0, a) };
    // GUESS: a negative sweep revolves about the reversed axis (keeps C0 in
    // the sketch plane).
    let (d, a0, a1) = if a1 < a0 { (-d, -a0, -a1) } else { (d, a0, a1) };
    let (a0, a1) = (a0.min(a1), a0.max(a1));
    if let Some((seg, err)) = ck_topo::make::revolve::nearly_flat_cone(&profile, o, d) {
        return Err(FeatureError::new("revolveDegenerate")
            .with("segment", Json::Str(seg.clone()))
            .with(
                "detail",
                Json::Str(format!(
                    "sketch line {seg} is so close to perpendicular to the axis, over so long a radius, that its cone cannot be held within the model tolerance (about {err:.1e} mm off)"
                )),
            )
            .with("hint", Json::Str(format!("make {seg} exactly perpendicular to the axis (a flat face), give it a steeper slope, or make the part smaller"))));
    }
    // A profile with regions on both sides of the axis (each wholly on one: `crosses_axis` refuses a region that straddles it):
    // the regions on the far side revolve about the reversed axis through the reversed angles (the same sweep, and a solid
    // that is not inside out). A profile on one side is revolved as it always was.
    let (near, far) = super::surface_extrude::split_by_axis_side(&profile, o, d);
    if !far.regions.is_empty() && !near.regions.is_empty() {
        // Both sets sweep the same ring about the axis, so a near and a far region whose radial and axial ranges overlap would
        // be counted twice in the appended body: refuse that instead of returning a wrong volume.
        if let Some((a, b)) = super::surface_extrude::overlapping_sides(&near, &far, o, d) {
            return Err(FeatureError::new("revolveSidesOverlap")
                .with("regions", Json::Str(format!("{a} and {b}")))
                .with("hint", Json::Str("move the regions on the two sides of the axis so that they do not share a radius and a height along the axis, or revolve them in two features".into())));
        }
        let mut body = revolve(&f.id, &near, o, d, a0, a1).map_err(topo_err)?;
        body.append(&revolve(&f.id, &far, o, -d, -a1, -a0).map_err(topo_err)?);
        return Ok(Tool { body, combine, recipe: None });
    }
    let body = revolve(&f.id, &profile, o, d, a0, a1).map_err(topo_err)?;
    Ok(Tool { body, combine, recipe: Some(Recipe::Revolve { profile, o, d, a0, a1 }) })
}

/// A rectangular block: `size` `[x, y, z]` (or `width` / `depth` / `height`) about `center` (default the origin), edges along the
/// world axes, with no sketch. Its faces are `<id>.S.e1` .. `<id>.S.e4` (the sides, -Y, +X, +Y, -X) and the caps `<id>.C0` (-Z) and
/// `<id>.C1` (+Z), as an extruded rectangle names them.
pub fn exec_box(state: &RegenState, f: &Feature, has_body: bool) -> Result<Tool, FeatureError> {
    let FeatureKind::Box { op } = &f.kind else { unreachable!() };
    let bad = |detail: &str| FeatureError::new(codes::INVALID_VALUE).with("detail", Json::Str(detail.into()));
    let c = super::move_body::vec3(state, f.raw.get("center"))?.unwrap_or(Vec3::ZERO);
    let size = match super::move_body::vec3(state, f.raw.get("size"))? {
        Some(v) => v,
        None => Vec3::new(state.num(f, "width", 0.0)?, state.num(f, "depth", 0.0)?, state.num(f, "height", 0.0)?),
    };
    if !(size.x.is_finite() && size.y.is_finite() && size.z.is_finite() && size.x > 0.0 && size.y > 0.0 && size.z > 0.0) {
        return Err(bad("each side of a box is above 0 (size [x, y, z], or width, depth and height)"));
    }
    let combine = Combine::of(*op);
    if combine.needs_body() && !has_body {
        return Err(crate::messages::no_body());
    }
    let frame = ck_core::linalg::Frame { o: Vec3::new(c.x, c.y, c.z - size.z / 2.0), x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
    let (hx, hy) = (size.x / 2.0, size.y / 2.0);
    let p = [Vec2::new(-hx, -hy), Vec2::new(hx, -hy), Vec2::new(hx, hy), Vec2::new(-hx, hy)];
    let outer = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(&format!("e{}", i + 1), p[i], p[(i + 1) % 4])).collect());
    let profile = Profile::new(frame, vec![ProfileRegion { outer, holes: vec![] }]);
    let opts = ExtrudeOpts { s0: 0.0, s1: size.z, dir: None, draft: 0.0 };
    let body = extrude(&f.id, &profile, opts).map_err(topo_err)?;
    Ok(Tool { body, combine, recipe: Some(Recipe::Extrude { profile, opts }) })
}

/// A ball of `radius` about `center` (poles along +Y): the revolve of a half disc, built directly so it needs no sketch.
/// The one face is `<id>.S.e1`, a true sphere surface.
pub fn exec_sphere(state: &RegenState, f: &Feature, has_body: bool) -> Result<Tool, FeatureError> {
    let FeatureKind::Sphere { op } = &f.kind else { unreachable!() };
    let bad = |detail: &str| FeatureError::new(codes::INVALID_VALUE).with("detail", Json::Str(detail.into()));
    let c = super::move_body::vec3(state, f.raw.get("center"))?.unwrap_or(Vec3::ZERO);
    let r = state.num(f, "radius", 0.0)?;
    if !(r.is_finite() && r > 0.0) {
        return Err(bad("the radius of a sphere is above 0"));
    }
    let combine = Combine::of(*op);
    if combine.needs_body() && !has_body {
        return Err(crate::messages::no_body());
    }
    let frame = ck_core::linalg::Frame { o: c, x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
    let half = ProfileLoop::new(vec![
        ProfileSeg::arc("e1", Vec2::ZERO, Vec2::new(0.0, -r), Vec2::new(0.0, r)),
        ProfileSeg::line("e2", Vec2::new(0.0, r), Vec2::new(0.0, -r)),
    ]);
    let profile = Profile::new(frame, vec![ProfileRegion { outer: half, holes: vec![] }]);
    let body = revolve(&f.id, &profile, c, Vec3::Y, 0.0, TAU).map_err(topo_err)?;
    Ok(Tool { body, combine, recipe: Some(Recipe::Revolve { profile, o: c, d: Vec3::Y, a0: 0.0, a1: TAU }) })
}
