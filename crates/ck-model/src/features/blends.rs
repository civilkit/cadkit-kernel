//! Fillet (and later chamfer) features -> ck-ops blends.
//!
//! Pinned by oracle probes (bracket F11/F12):
//! * trace child span `"F11: Fillet(5.0, Circular) of 4 edges"` (`1 edge`
//!   singular; radius printed with Rust `{:?}` float formatting);
//! * edge selections `{faces:[a,b], at:[x,y,z]}` resolve to the edge between
//!   the two named faces nearest `at` (ck-ops `blend::build::find_edge`);
//! * errors `invalidValue` (radius <= 0), `missingEdge`, `blendOverflow`
//!   (`params.detail`), body unchanged.

use super::{Brep, ChamferType, FeatureKind, Span};
use crate::regen::{FeatureError, RegenState};
use crate::Feature;
use ck_geom::Vec3;
use ck_json::Json;

/// `Fillet(<r>, Circular) of <n> edge(s)`.
pub fn fillet_label(id: &str, r: f64, n: usize) -> String {
    format!("{id}: Fillet({r:?}, Circular) of {n} edge{}", if n == 1 { "" } else { "s" })
}

/// A blend refusal; when it is a size one (`blendFailed` / `blendOverflow` / `blendUnsupported`) and the asked radius
/// is positive, search the same builder for the largest radius that builds and name it in `maxSize` (see max_size.rs).
/// A smaller radius that does not build leaves the refusal as it was: no size is offered. Skipped for a body of more
/// than [`super::max_size::BLEND_SEARCH_MAX_FACES`] faces, or when [`super::max_size::set_blend_search`] turned it off.
fn size_refusal(
    e: ck_ops::blend::BlendError,
    asked: f64,
    before: usize,
    faces: usize,
    scale: f64,
    param: &str,
    mut build: impl FnMut(f64) -> Result<ck_topo::body::Body, ck_ops::blend::BlendError>,
) -> FeatureError {
    // a spline rim that names its own limit (the wall's height, the tightest bend): one build just under it answers where the
    // search below would spend up to a few seconds; when that size does not build, the search runs as usual
    // (a smooth (curvature) fillet's refusal names the largest radius whose contacts stay on their faces, `max`: tried the same way)
    let bound = e
        .params
        .iter()
        .find(|(k, _)| k == ck_ops::blend::spline_rim::RIM_BOUND || (e.code == "blendG2TooLargeMax" && k == "max"))
        .and_then(|(_, v)| v.parse::<f64>().ok());
    let rim_refusal = e.params.iter().any(|(k, _)| k == ck_ops::blend::spline_rim::RIM_REFUSAL);
    // a refusal that names the exact geometric limit of the size (the full round of a box at half its width): that size,
    // when it builds, is the largest one, with no search
    let exact = e.params.iter().find(|(k, _)| k == super::box_full_round::EXACT_BOUND).and_then(|(_, v)| v.parse::<f64>().ok()).filter(|b| *b > 0.0 && b.is_finite() && *b < asked);
    let mut e = e;
    e.params.retain(|(k, _)| k != ck_ops::blend::spline_rim::RIM_BOUND && k != ck_ops::blend::spline_rim::RIM_REFUSAL && k != super::box_full_round::EXACT_BOUND);
    if let Some(b) = exact {
        let clock = super::max_size::SearchClock::new();
        if builds_clean(&mut build, b, before, &clock) {
            return super::max_size::with_max_size(blend_error(e), param, b, "mm");
        }
    }
    let near = bound.filter(|b| *b > 0.0 && b.is_finite() && *b < asked).map(|b| super::max_size::floor_nice(0.998 * b)).filter(|c| *c > 0.0);
    let big = faces > super::max_size::big_body_faces();
    // a refusal that took seconds to reach is not searched at other sizes: every probe would take as long (a rim round that
    // ran 9 s to a refusal spent four times that, 37 s, looking for a size to name)
    // (judged by the deterministic work of that build too, so the search is skipped alike on every machine and with no host
    // clock: a native read of a part file has none, and a refused round there spent minutes on its search)
    let search_on = super::max_size::blend_search_enabled()
        && ck_ops::blend::dispatch::last_blend_ms() <= super::max_size::SLOW_REFUSAL_MS
        && ck_ops::blend::dispatch::last_blend_work() <= super::max_size::slow_refusal_work();
    let mut budget = super::max_size::BigBudget::new();
    let clock = super::max_size::SearchClock::new();
    let near_ok = near.is_some_and(|c| search_on && (!big || budget.allow()) && builds_clean(&mut build, c, before, &clock));
    // (a refusal that names a corner the builder does not take is not about the size: no size is offered)
    let size = matches!(e.code.as_str(), "blendFailed" | "blendOverflow" | "blendUnsupported" | "blendResultInvalid" | "blendTooLarge" | "blendG2TooLargeMax" | "blendThroughWall" | "blendRadiusMismatch") && (e.code != "blendTooLarge" || rim_refusal) && !e.detail.as_deref().is_some_and(|d| d.contains("corner patch") || d.contains("does not depend on the radius") || d.contains("does not depend on the size"));
    // a round the kernel's tolerance cannot tell from the sharp edge: its result holds no blend face. The size is too SMALL,
    // so "the largest radius that builds" would send the user the wrong way: name a size that builds above the asked one.
    // Only for a size under 1 % of the body (`scale` = its bounding box diagonal): the same symptom of a normal-sized round
    // is a failed blend, not a small one.
    let too_small = e.code == "blendFailed" && e.detail.as_deref() == Some("no blend face in result") && asked < 0.01 * scale;
    // a round that leaves no face on the body and is not a tiny one: say what it usually means and what to change
    let mut e = e;
    if e.code == "blendFailed" && e.detail.as_deref() == Some("no blend face in result") && !too_small {
        e.detail = Some("no blend face in result: the round's tool did not cut a face into the body, because the edges end on faces that an earlier blend made (the ball cannot roll across its torus or cylinder) or the ball does not fit the faces here".into());
        e.params.push((
            "hint".into(),
            "if an earlier round runs into these edges, do this round first or leave the edges where the two rounds meet out of one of them (a corner of two rounds is not built); otherwise use a smaller radius or pick fewer edges".into(),
        ));
    }
    let mut fe = blend_error(e);
    if near_ok {
        return super::max_size::with_max_size(fe, param, near.unwrap(), "mm");
    }
    if too_small {
        if search_on && asked > 0.0 && asked.is_finite() {
            let ok = |v: f64| (!big || budget.allow()) && builds_clean(&mut build, v, before, &clock);
            if let Some(m) = super::max_size::smallest_that_builds(asked, ok) {
                fe = super::max_size::with_min_size(fe, "radius", m, "mm");
            }
        }
        return fe;
    }
    if size && search_on && asked > 0.0 && asked.is_finite() {
        let mut ok = |v: f64| (!big || budget.allow()) && builds_clean(&mut build, v, before, &clock);
        if let Some(m) = super::max_size::largest_that_builds(asked, None, &mut ok) {
            // (passing is not monotonic in the radius: a bounded sweep around the answer checks it, see max_size.rs)
            // (a spline rim's refusal skips the verification sweep: its builds are slow near the limit and the sweep spent as many
            // builds again as the search)
            let sweep = if rim_refusal || big { super::max_size::Sweep::default() } else { super::max_size::sweep_around(asked, m, &mut ok) };
            fe = super::max_size::with_blend_sizes(fe, param, m, &sweep);
        }
    }
    fe
}

/// [`size_refusal`] for a builder whose `blendTooLarge` is a quick closed-form check (a variable or two-distance fillet's contact
/// leaving its face, a vertex chamfer's distance longer than its edge): searched like the other size refusals, without the
/// verification sweep (the general `blendTooLarge` is left to the builders that name their own bound, see `spline_rim`).
fn quick_size_refusal(
    mut e: ck_ops::blend::BlendError,
    asked: f64,
    body: &ck_topo::body::Body,
    param: &str,
    build: impl FnMut(f64) -> Result<ck_topo::body::Body, ck_ops::blend::BlendError>,
) -> FeatureError {
    if e.code == "blendTooLarge" {
        e.params.push((ck_ops::blend::spline_rim::RIM_REFUSAL.into(), "1".into()));
    }
    size_refusal(e, asked, ck_check::validate(body, super::TOL).len(), body.num_faces(), body_scale(body), param, build)
}

/// Whether `build(size)` gives a body no less valid than the input (`before` issues) WITHOUT a blend running off a face
/// that is narrower than it (the warning `blendRanOffFace`): a size that only builds by running off a face is not the
/// "largest size that builds" to offer, because taking it leaves a wedge and a warning.
fn builds_clean(build: &mut impl FnMut(f64) -> Result<ck_topo::body::Body, ck_ops::blend::BlendError>, size: f64, before: usize, clock: &super::max_size::SearchClock) -> bool {
    // (a size whose free-form round the radius check cannot judge is not offered)
    ck_ops::blend::forget_unchecked();
    // (each trial runs under its own short limit and the search under a small share of the feature's: see SearchClock)
    let Some(_trial) = clock.trial() else { return false };
    ck_ops::blend::build::take_ran_off();
    let ok = build(size).is_ok_and(|b| ck_check::validate(&b, super::TOL).len() <= before);
    let ran_off = !ck_ops::blend::build::take_ran_off().is_empty();
    ok && !ran_off && !ck_ops::blend::take_unchecked()
}

/// The bounding box diagonal of `b`.
fn body_scale(b: &ck_topo::body::Body) -> f64 {
    let (lo, hi) = b.bbox();
    (hi - lo).len()
}

pub fn blend_error(e: ck_ops::blend::BlendError) -> FeatureError {
    let mut fe = FeatureError::new(&e.code);
    if let Some(d) = e.detail {
        fe = fe.with("detail", Json::Str(d));
    }
    for (k, v) in e.params {
        // (the spline rim's markers for the size search are not part of the wire error)
        if k == ck_ops::blend::spline_rim::RIM_BOUND || k == ck_ops::blend::spline_rim::RIM_REFUSAL || k == super::box_full_round::EXACT_BOUND {
            continue;
        }
        fe = fe.with(&k, Json::Str(v));
    }
    fe
}

/// `filletType: "fullRound"` (`side1`, `center`, `side2` faces): the ball tangent to all three planar
/// faces rolls between the sides and the center face vanishes. Built as the two circular fillets of the
/// edges `side1 | center` and `side2 | center` whose radius is the ball's. Oracle (box probes):
/// 5 faces / 9 edges, volume 6283.18531 for sides 20 apart on a 10 high box (= two r = 10 fillets,
/// ours merges the two cylinder halves into one face: 4 / 8); a missing face is `missingReference`; the
/// same face twice, or a center face not adjacent to both sides: `fullRoundUnsupported`; a ball that does
/// not fit: `blendFailed {detail: "<id>.B0: spring ends out of order"}`.
fn exec_full_round(br: &mut Brep, f: &Feature) -> Result<(), FeatureError> {
    use ck_geom::surface::Surface;
    let miss = || FeatureError::new("missingReference");
    let unsup = || FeatureError::new("fullRoundUnsupported");
    let name = |k: &str| f.raw.get(k).and_then(|v| v.as_str()).map(str::to_string).ok_or_else(miss);
    let (s1, c, s2) = (name("side1")?, name("center")?, name("side2")?);
    let body = br.body.as_ref().ok_or_else(miss)?;
    let fid = |n: &str| body.find_face(n).ok_or_else(|| crate::refs::missing_face([body], n));
    let (f1, fc, f2) = (fid(&s1)?, fid(&c)?, fid(&s2)?);
    if f1 == f2 || f1 == fc || f2 == fc {
        return Err(unsup());
    }
    for x in [f1, fc, f2] {
        if !matches!(body.face(x).surface, Surface::Plane { .. }) {
            return Err(unsup());
        }
    }
    // the two edges the ball rolls over
    let shared = |a: ck_topo::body::FaceId| -> Result<ck_topo::body::EdgeId, FeatureError> {
        body.edge_ids().find(|&e| matches!(body.edge(e).curve, ck_geom::curve::Curve::Line { .. }) && {
            let fs = body.edge_faces(e);
            fs.len() == 2 && fs.contains(&a) && fs.contains(&fc)
        }).ok_or_else(unsup)
    };
    let (e1, e2) = (shared(f1)?, shared(f2)?);
    // radius: the ball centre c has distance R inside all three planes: (c - o_i) . n_i = -R
    let dir = {
        let ed = body.edge(e1);
        (body.vertex(ed.v1).p - body.vertex(ed.v0).p).normalize()
    };
    let plane_of = |x: ck_topo::body::FaceId| -> (Vec3, Vec3) {
        let Surface::Plane { frame } = &body.face(x).surface else { unreachable!() };
        (frame.o, body.planar_normal(x))
    };
    let rows: Vec<[f64; 4]> = [f1, fc, f2]
        .iter()
        .map(|&x| {
            let (o, n) = plane_of(x);
            [n.x, n.y, n.z, n.dot(o)]
        })
        .collect();
    // unknowns: centre c (3, the component along the edge is free: fix it at 0) and R:
    //   n_i . c + R = n_i . o_i   (i = 1..3); the edge direction gets a fourth equation d . c = 0
    let mut a = [[0.0f64; 5]; 4];
    for (i, r) in rows.iter().enumerate() {
        a[i] = [r[0], r[1], r[2], 1.0, r[3]];
    }
    a[3] = [dir.x, dir.y, dir.z, 0.0, 0.0];
    for col in 0..4 {
        let piv = (col..4).max_by(|&x, &y| a[x][col].abs().total_cmp(&a[y][col].abs())).unwrap();
        if a[piv][col].abs() < 1e-12 {
            return Err(unsup());
        }
        a.swap(col, piv);
        for r in col + 1..4 {
            let k = a[r][col] / a[col][col];
            for cc in col..5 {
                a[r][cc] -= k * a[col][cc];
            }
        }
    }
    let mut x = [0.0f64; 4];
    for r in (0..4).rev() {
        let mut v = a[r][4];
        for cc in r + 1..4 {
            v -= a[r][cc] * x[cc];
        }
        x[r] = v / a[r][r];
    }
    let rad = x[3];
    if !(rad > 1e-9) || !rad.is_finite() {
        return Err(unsup());
    }
    let mid = |e: ck_topo::body::EdgeId| (body.vertex(body.edge(e).v0).p + body.vertex(body.edge(e).v1).p) * 0.5;
    let sel = vec![(s1.clone(), c.clone(), mid(e1)), (s2.clone(), c.clone(), mid(e2))];
    br.spans.push(Span::leaf(fillet_label(&f.id, rad, 2)));
    let out = ck_ops::blend::build::fillet(body, &sel, rad, &f.id, super::TOL).map_err(|e| {
        if e.code == "blendOverflow" {
            FeatureError::new("blendFailed").with("detail", Json::Str(format!("{}.B0: spring ends out of order", f.id)))
        } else {
            blend_error(e)
        }
    })?;
    br.body = Some(out);
    Ok(())
}

/// `filletType: "variable"`: `radii: [near, far]` (the first at the end of each picked edge nearer its
/// pick point; for `chord` the widths), `profile` as for constant fillets, `rhos: [a, b]` for conic.
/// Oracle: radii missing / not two positive numbers -> `invalidValue`; `blendTooLarge` when a contact
/// line leaves its face.
/// (ours) `radiusLaw: "linear"` (default) or `"smooth"` (cubic, zero slope at both ends of the edge: SolidWorks'
/// smooth transition) and `points: [{at, radius}]`, radii at fractions `0 < at < 1` of each edge from its near end
/// (a pick may carry its own `points`); see `ck_ops::blend::interp::SizeLaw`.
fn exec_variable_fillet(br: &mut Brep, state: &mut RegenState, f: &Feature, edges: &[crate::EdgeRef]) -> Result<(), FeatureError> {
    use ck_ops::blend::build::FilletProfile as P;
    let radii: Vec<f64> = match f.raw.get("radii").and_then(|a| a.as_arr()) {
        Some(a) if a.len() == 2 => a.iter().map(|x| crate::expr::eval_field(Some(x), &state.vars, f64::NAN).unwrap_or(f64::NAN)).collect(),
        _ => return Err(FeatureError::new("invalidValue")),
    };
    // (ours, not in the oracle) one end may be 0 here so that it is refused below with its own reason.
    if radii.iter().any(|r| !(*r >= 0.0) || !r.is_finite()) || (radii[0] == 0.0 && radii[1] == 0.0) {
        return Err(FeatureError::new("invalidValue")
            .with("field", Json::Str("radii".into()))
            .with("detail", Json::Str("a variable fillet needs radii [near, far], two finite numbers >= 0 that are not both 0".into()))
            .with("hint", Json::Str("give a positive radius at least at one end, e.g. radii [4, 1]".into())));
    }
    let profile = fillet_profile(state, f)?;
    let rhos = match f.raw.get("rhos").and_then(|a| a.as_arr()) {
        Some(a) if a.len() == 2 => {
            let v: Vec<f64> = a.iter().map(|x| crate::expr::eval_field(Some(x), &state.vars, 0.5).unwrap_or(0.5)).collect();
            [v[0], v[1]]
        }
        _ => {
            let r = state.num(f, "rho", 0.5)?;
            [r, r]
        }
    };
    if matches!(profile, P::Conic(_)) && rhos.iter().any(|r| !(*r > 0.0 && *r < 1.0)) {
        return Err(FeatureError::new("filletRho"));
    }
    let sel = select_edges(br, edges)?;
    let body = br.body.as_ref().ok_or_else(|| FeatureError::new("missingEdge"))?;
    br.spans.push(Span::leaf(fillet_label(&f.id, radii[0], sel.len())));
    let spec = ck_ops::blend::interp::VarSpec { radii: [radii[0], radii[1]], profile, rhos };
    let law = radius_law(f)?;
    // a pick may carry its own `radii: [near, far]`; the feature's pair is the default
    let picks = f.raw.get("edges").and_then(|a| a.as_arr());
    // inner radius points: the pick's own `points`, else the feature's
    let feature_points = radius_points(state, f.raw.get("points"))?;
    let mut pick_points: Vec<Vec<(f64, f64)>> = vec![];
    for i in 0..sel.len() {
        let own = picks.and_then(|a| a.get(i)).and_then(|p| p.get("points"));
        pick_points.push(if own.is_some() { radius_points(state, own)? } else { feature_points.clone() });
    }
    let laws_for = |pp: &[[f64; 2]]| -> Vec<ck_ops::blend::interp::SizeLaw> {
        pp.iter()
            .zip(&pick_points)
            .map(|(p, pts)| {
                let mut st = vec![(0.0, p[0])];
                st.extend(pts.iter().copied());
                st.push((1.0, p[1]));
                ck_ops::blend::interp::SizeLaw { law, stations: st }
            })
            .collect()
    };
    let has_points = pick_points.iter().any(|p| !p.is_empty());
    let per_pick: Vec<[f64; 2]> = (0..sel.len())
        .map(|i| {
            let own = picks.and_then(|a| a.get(i)).and_then(|p| p.get("radii")).and_then(|r| r.as_arr()).filter(|r| r.len() == 2);
            match own {
                Some(r) => {
                    let g = |x: &Json| crate::expr::eval_field(Some(x), &state.vars, f64::NAN).unwrap_or(f64::NAN);
                    [g(&r[0]), g(&r[1])]
                }
                None => [radii[0], radii[1]],
            }
        })
        .collect();
    // (ours) a pick's own `radii` is held to the feature's rule: two finite numbers >= 0, not both 0 (an expression that
    // evaluates to NaN or infinity is refused here by name, not deep in the builder without a reason)
    for (i, p) in per_pick.iter().enumerate() {
        if p.iter().any(|r| !(*r >= 0.0) || !r.is_finite()) || (p[0] == 0.0 && p[1] == 0.0) {
            return Err(FeatureError::new("invalidValue")
                .with("field", Json::Str("radii".into()))
                .with("detail", Json::Str(format!("edge {i}: a variable fillet needs radii [near, far], two finite numbers >= 0 that are not both 0, not [{}, {}]", p[0], p[1])))
                .with("hint", Json::Str("give a positive radius at least at one end, e.g. radii [4, 1]".into())));
        }
    }
    // several edges with one constant radius: the constant-radius builder (sphere patches at corners)
    if sel.len() > 1 && profile == P::Circular && !has_points && per_pick.iter().all(|p| (p[0] - p[1]).abs() < 1e-12 && (p[0] - per_pick[0][0]).abs() < 1e-12) {
        let out = ck_ops::blend::build::blend_edges(body, &sel, ck_ops::blend::build::Spec::Fillet(per_pick[0][0], profile), &f.id, super::TOL).map_err(blend_error)?;
        br.body = Some(out);
        return Ok(());
    }
    // (ours) a radius of 0 at one end, where the round closes to a sharp corner, is refused: the builder needs a
    // positive radius along the whole edge (the round would end in a point, not an arc), and a stand-in end radius
    // would change the volume without the user asking for it.
    if per_pick.iter().any(|p| p[0] == 0.0 || p[1] == 0.0) {
        return Err(blend_error(ck_ops::blend::BlendError {
            detail: Some("a variable fillet radius of 0 at an end (a round that closes to a sharp corner) is unsupported".into()),
            params: vec![("hint".into(), "give the end a small positive radius instead, e.g. radii [4, 0.5]".into())],
            ..ck_ops::blend::BlendError::code("blendUnsupported")
        }));
    }
    // (the builder takes straight edges between flat faces only: say so for a round, not in the words of a chamfer)
    {
        use super::blend_options::{facts, unsupported, BlendOpt};
        if let Some(reason) = unsupported(&facts(body, &sel), BlendOpt::FilletVariable) {
            // a law that is one radius everywhere (both ends of every pick and every inner point; one conic ratio) is the
            // constant round, which the constant builders take on these edges: built and checked as the constant fillet
            let r0 = per_pick[0][0];
            let same = |x: f64| (x - r0).abs() <= 1e-12 * r0;
            let constant = per_pick.iter().all(|p| same(p[0]) && same(p[1])) && pick_points.iter().flatten().all(|&(_, r)| same(r));
            let one_rho = !matches!(profile, P::Conic(_)) || (rhos[0] - rhos[1]).abs() <= 1e-12;
            if constant && one_rho {
                let mut g = f.clone();
                if let Json::Obj(m) = &mut g.raw {
                    m.retain(|(k, _)| !matches!(k.as_str(), "filletType" | "radii" | "radiusLaw" | "points" | "rhos"));
                }
                g.raw.set("radius", Json::Num(r0));
                if let P::Conic(_) = profile {
                    g.raw.set("rho", Json::Num(rhos[0]));
                }
                // (the constant fillet records its own span)
                br.spans.pop();
                return exec_fillet_inner(br, state, &g);
            }
            return Err(blend_error(ck_ops::blend::BlendError {
                detail: Some(reason.to_string()),
                params: vec![("hint".into(), "use a constant radius, or pick straight edges between two flat faces".into())],
                ..ck_ops::blend::BlendError::code("blendUnsupported")
            }));
        }
    }
    let out = ck_ops::blend::interp::variable_fillet_laws(body, &sel, &laws_for(&per_pick), spec, &f.id, super::TOL).map_err(blend_error)?;
    corner_warnings(state, &f.id, &out);
    br.body = Some(out);
    Ok(())
}

/// `radiusLaw` of a variable fillet: `linear` (default) or `smooth`.
fn radius_law(f: &Feature) -> Result<ck_ops::blend::interp::RadiusLaw, FeatureError> {
    use ck_ops::blend::interp::RadiusLaw as L;
    match f.raw.get("radiusLaw") {
        None | Some(Json::Null) => Ok(L::Linear),
        Some(Json::Str(s)) if s == "linear" => Ok(L::Linear),
        Some(Json::Str(s)) if s == "smooth" => Ok(L::Smooth),
        Some(other) => Err(FeatureError::new("invalidValue")
            .with("field", Json::Str("radiusLaw".into()))
            .with("detail", Json::Str(format!("unknown radius law {}: a variable fillet takes \"linear\" or \"smooth\"", other)))
            .with("hint", Json::Str("set radiusLaw to \"linear\" (straight between the radii) or \"smooth\" (no slope at the edge ends)".into()))),
    }
}

/// `points: [{at, radius}]` of a variable fillet (or of one pick): inner radius points, `at` a fraction of the edge
/// from its end nearer the pick, strictly between 0 and 1 and increasing; `radius` > 0. Absent: none.
/// The least distance (a fraction of the edge) between two radius points of a variable fillet, and from a point to an end.
const MIN_POINT_GAP: f64 = 1e-3;

fn radius_points(state: &RegenState, j: Option<&Json>) -> Result<Vec<(f64, f64)>, FeatureError> {
    let bad = |detail: String| {
        FeatureError::new("invalidValue")
            .with("field", Json::Str("points".into()))
            .with("detail", Json::Str(detail))
            .with("hint", Json::Str("give each radius point an at between 0 and 1 (in increasing order) and a positive radius, e.g. points [{at: 0.5, radius: 3}]".into()))
    };
    let Some(j) = j else { return Ok(vec![]) };
    if matches!(j, Json::Null) {
        return Ok(vec![]);
    }
    let Some(arr) = j.as_arr() else { return Err(bad("radius points must be a list of {at, radius}".into())) };
    let mut out: Vec<(f64, f64)> = vec![];
    for (k, p) in arr.iter().enumerate() {
        let g = |key: &str| p.get(key).map(|x| crate::expr::eval_field(Some(x), &state.vars, f64::NAN).unwrap_or(f64::NAN)).unwrap_or(f64::NAN);
        let (at, r) = (g("at"), g("radius"));
        if !(at > 0.0 && at < 1.0) {
            return Err(bad(format!("radius point {k}: at must lie strictly between 0 and 1 (the edge ends take radii), not {at}")));
        }
        if !(r > 0.0 && r.is_finite()) {
            return Err(bad(format!("radius point {k}: the radius must be a positive number, not {r}")));
        }
        if let Some(&(prev, _)) = out.last() {
            if at <= prev {
                return Err(bad(format!("radius point {k}: at {at} does not come after the previous point's {prev}")));
            }
        }
        // (ours) radius points closer than a thousandth of the edge to each other or to an end make the radius jump over
        // a sliver of the edge, which the round's tool cannot follow (it came back as a broken boolean, or as a volume
        // the law did not give, with an unrelated hint): refused here by name
        let (gap, from) = match out.last() {
            Some(&(prev, _)) => (at - prev, format!("the previous point (at {prev})")),
            None => (at, "the near end of the edge".to_string()),
        };
        if gap < MIN_POINT_GAP || 1.0 - at < MIN_POINT_GAP {
            let (gap, from) = if gap < MIN_POINT_GAP { (gap, from) } else { (1.0 - at, "the far end of the edge".to_string()) };
            return Err(FeatureError::new("invalidValue")
                .with("field", Json::Str("points".into()))
                .with("detail", Json::Str(format!("radius point {k} at {at} is {gap:.3e} of the edge from {from}: radius points must be at least {MIN_POINT_GAP} of the edge apart and from its ends")))
                .with("hint", Json::Str("spread the radius points out along the edge, or leave out a point that nearly repeats another".into())));
        }
        out.push((at, r));
    }
    Ok(out)
}

/// `filletType: "distances"` (ours): a round that touches the first face of each pick `distance` from the edge and the second
/// `distance2` from it (default `distance`), its section the ellipse arc tangent to both faces there (equal distances on a
/// right-angled edge: the circular round of that radius). Straight edges between two planar faces (the variable-section
/// builder); `invalidValue {field}` for a distance that is not positive, `blendUnsupported` with the reason elsewhere.
fn exec_two_distance_fillet(br: &mut Brep, state: &mut RegenState, f: &Feature, edges: &[crate::EdgeRef]) -> Result<(), FeatureError> {
    use ck_ops::blend::build::FilletProfile as P;
    let d1 = state.size(f, "distance", f64::NAN)?;
    let d2 = if f.raw.get("distance2").is_some() { state.size(f, "distance2", f64::NAN)? } else { d1 };
    for (field, d) in [("distance", d1), ("distance2", d2)] {
        if !(d > 0.0) || !d.is_finite() {
            return Err(blend_opt_error(field, format!("a two-distance fillet needs {field} > 0, not {d}"), "give the distance from the edge to where the round meets that face, in mm"));
        }
    }
    let mut sel = select_edges(br, edges)?;
    // the selection lists each edge's faces in its own (forward first) order: `distance` belongs to the face the pick names first
    for (s, e) in sel.iter_mut().zip(edges) {
        let base = |n: &str| super::lip::base_id(n).to_string();
        if e.faces.len() == 2 && base(&s.0) == base(&e.faces[1]) && base(&s.1) == base(&e.faces[0]) {
            std::mem::swap(&mut s.0, &mut s.1);
        }
    }
    let body = br.body.as_ref().ok_or_else(|| FeatureError::new("missingEdge"))?;
    {
        use super::blend_options::{facts, unsupported, BlendOpt};
        if let Some(reason) = unsupported(&facts(body, &sel), BlendOpt::FilletVariable) {
            // the whole rim of a smooth closed edge on a cylinder or extruded wall (a circle or ellipse): the rim builder's elliptic round
            if let Some(res) = ck_ops::blend::spline_rim::try_rim_distances(body, &sel, d1, d2, &f.id, super::TOL) {
                let out = res.map_err(blend_error)?;
                corner_warnings(state, &f.id, &out);
                br.body = Some(out);
                return Ok(());
            }
            return Err(blend_error(ck_ops::blend::BlendError {
                detail: Some(reason.to_string()),
                params: vec![("hint".into(), "a two-distance fillet takes straight edges between two flat faces; use a constant radius or a conic fillet here".into())],
                ..ck_ops::blend::BlendError::code("blendUnsupported")
            }));
        }
    }
    br.spans.push(Span::leaf(format!("{}: Fillet({d1:?}, {d2:?}) of {} edge{}", f.id, sel.len(), if sel.len() == 1 { "" } else { "s" })));
    // `distance` at `d` (and `distance2` with it when it is not given)
    let own2 = f.raw.get("distance2").is_some();
    let build = |d: f64| {
        let d2 = if own2 { d2 } else { d };
        let spec = ck_ops::blend::interp::VarSpec { radii: [d, d], profile: P::Distances(d2 / d), rhos: [0.5, 0.5] };
        let laws: Vec<ck_ops::blend::interp::SizeLaw> =
            sel.iter().map(|_| ck_ops::blend::interp::SizeLaw { law: ck_ops::blend::interp::RadiusLaw::Linear, stations: vec![(0.0, d), (1.0, d)] }).collect();
        ck_ops::blend::interp::variable_fillet_laws(body, &sel, &laws, spec, &f.id, super::TOL)
    };
    ck_ops::blend::dispatch::reset_last_blend_ms();
    let out = build(d1).map_err(|e| quick_size_refusal(e, d1, body, "distance", build))?;
    corner_warnings(state, &f.id, &out);
    br.body = Some(out);
    Ok(())
}

/// `fillet.profile`: `circular` (default), `conic` (`rho` in (0, 1), default 0.5: `filletRho`),
/// `chord` (the radius is the chord width) or `curvature` (`shape` in [0.1, 1], default 0.5:
/// `filletShape`; `g3` is accepted). Anything else answers `unsupported`.
fn fillet_profile(state: &RegenState, f: &Feature) -> Result<ck_ops::blend::build::FilletProfile, FeatureError> {
    use ck_ops::blend::build::FilletProfile as P;
    match f.raw.get("profile").and_then(|p| p.as_str()) {
        None | Some("circular") => Ok(P::Circular),
        Some("chord") => Ok(P::Chord),
        Some("conic") => {
            let rho = state.num(f, "rho", 0.5)?;
            if !(rho > 0.0 && rho < 1.0) {
                return Err(FeatureError::new("filletRho"));
            }
            Ok(P::Conic(rho))
        }
        Some("curvature") => {
            let shape = state.num(f, "shape", 0.5)?;
            if !(ck_ops::blend::g2::SHAPE_MIN - 1e-12..=ck_ops::blend::g2::SHAPE_MAX).contains(&shape) {
                return Err(FeatureError::new("filletShape"));
            }
            Ok(P::Curvature(shape))
        }
        Some(other) => Err(FeatureError::new("unsupported").with("what", Json::Str(format!("fillet profile {other}")))),
    }
}

/// `Chamfer(<d>, <d>) of <n> edge(s)` (equal-distance chamfer).
pub fn chamfer_label(id: &str, d: f64, n: usize) -> String {
    format!("{id}: Chamfer({d:?}, {d:?}) of {n} edge{}", if n == 1 { "" } else { "s" })
}

/// A refusal of a blend option: `invalidValue {field, detail, hint}`.
fn blend_opt_error(field: &str, detail: String, hint: &str) -> FeatureError {
    FeatureError::new("invalidValue").with("field", Json::Str(field.into())).with("detail", Json::Str(detail)).with("hint", Json::Str(hint.into()))
}

/// Evaluate the optional partial-edge `startOffset`, `endOffset` (fillet and chamfer) and corner `setback` (fillet) of
/// feature `f`, in mm. `startOffset` counts from the end of each picked edge nearer its pick point, `endOffset` from the
/// other end; `setback` is the distance along each edge from a three-edge vertex to the corner patch (0 or absent:
/// automatic). Each must be a finite number >= 0, else `invalidValue {field, detail, hint}`. With `propagate: true`
/// the offsets are refused (they would stop the blend short at every joint of the tangent chain).
fn parse_blend_opts(state: &RegenState, f: &Feature, allow_setback: bool) -> Result<ck_ops::blend::build::BlendOpts, FeatureError> {
    let eval_opt = |camel: &str, snake: &str, typed: Option<f64>| -> Result<Option<f64>, FeatureError> {
        let val = if f.raw.get(camel).is_some() {
            Some(state.num(f, camel, 0.0)?)
        } else if f.raw.get(snake).is_some() {
            Some(state.num(f, snake, 0.0)?)
        } else {
            typed
        };
        if let Some(v) = val {
            if !v.is_finite() || v < 0.0 {
                return Err(blend_opt_error(camel, format!("{camel} is {v}: it must be a distance of 0 or more"), "give 0 (or leave it out) or a positive distance in mm"));
            }
        }
        Ok(val)
    };
    let (typed_start, typed_end, typed_setback) = match &f.kind {
        FeatureKind::Fillet { start_offset, end_offset, setback, .. } => (*start_offset, *end_offset, *setback),
        FeatureKind::Chamfer { start_offset, end_offset, .. } => (*start_offset, *end_offset, None),
        _ => (None, None, None),
    };
    let start_offset = eval_opt("startOffset", "start_offset", typed_start)?;
    let end_offset = eval_opt("endOffset", "end_offset", typed_end)?;
    let setback = if allow_setback { eval_opt("setback", "setback", typed_setback)? } else { None };
    if (start_offset.is_some_and(|v| v > 0.0) || end_offset.is_some_and(|v| v > 0.0)) && propagates(f) {
        let field = if start_offset.is_some_and(|v| v > 0.0) { "startOffset" } else { "endOffset" };
        return Err(blend_opt_error(
            field,
            format!("{field} cannot be combined with propagate: the blend would stop short at every joint of the tangent chain"),
            "select the edges explicitly instead of propagate, or drop the offsets",
        ));
    }
    Ok(ck_ops::blend::build::BlendOpts { start_offset, end_offset, setback })
}

/// After a fillet with a `setback` built: the warning `blendSetbackAdjusted {requested, applied, min, max, detail}` for a
/// corner whose setback was outside the range its radii and edges allow (moved to the nearest end of it), and
/// `blendSetbackUnused {detail}` when no corner of the selection took a setback patch (a setback applies to a vertex
/// where exactly three selected edges meet between planes).
fn setback_warnings(state: &mut RegenState, id: &str, opts: &ck_ops::blend::build::BlendOpts) {
    let rep = ck_ops::blend::build::take_setback_report();
    state.result.warnings.retain(|w| !(w.feature == id && (w.error.code == "blendSetbackAdjusted" || w.error.code == "blendSetbackUnused")));
    let Some(req) = opts.setback.filter(|&s| s > 0.0) else { return };
    let round = |x: f64| (x * 1e6).round() / 1e6;
    if rep.used == 0 {
        let e = FeatureError::new("blendSetbackUnused")
            .with("requested", Json::Num(round(req)))
            .with("detail", Json::Str("no corner of the selection took the setback: it applies where exactly three selected edges meet at a vertex between planes".into()));
        state.result.warnings.push(crate::regen::RegenError { feature: id.to_string(), error: e });
        return;
    }
    if let Some(a) = rep.adjusted.last() {
        let e = FeatureError::new("blendSetbackAdjusted")
            .with("requested", Json::Num(round(a[0])))
            .with("applied", Json::Num(round(a[1])))
            .with("min", Json::Num(round(a[2])))
            .with("max", Json::Num(round(a[3])))
            .with("detail", Json::Str("the setback is outside the range these radii and edge lengths allow at the corner; the nearest value in the range was used".into()));
        state.result.warnings.push(crate::regen::RegenError { feature: id.to_string(), error: e });
    }
}

/// The optional `cornerStyle` of a fillet: `"mitre"` (default, the two rim rounds cross in a crease at a sharp corner of an extruded
/// free-form profile) or `"smooth"` (a corner patch tangent to both). Anything else is `invalidValue`.
fn corner_style_smooth(f: &Feature) -> Result<bool, FeatureError> {
    match f.raw.get("cornerStyle").map(|v| v.as_str()) {
        None => Ok(false),
        Some(Some("mitre")) => Ok(false),
        Some(Some("smooth")) => Ok(true),
        _ => Err(FeatureError::new("invalidValue").with("field", Json::Str("cornerStyle".into())).with("detail", Json::Str("cornerStyle is \"mitre\" or \"smooth\"".into()))),
    }
}

/// `chamfer`. Oracle (box probes): `equal` (also the default) is the only
/// supported edge chamfer; `distanceDistance` / `angleDistance` / unknown
/// types fail `unsupported {what:"chamfer <type>"}` before anything else.
fn json_has_numeric_or_expr(v: &Json, vars: &crate::expr::Vars) -> bool {
    match v {
        Json::Null | Json::Bool(_) => false,
        Json::Num(_) => true,
        Json::Str(s) => {
            s.trim_start().starts_with('=')
                || s.trim().parse::<f64>().is_ok()
                || crate::expr::eval_field(Some(v), vars, f64::NAN).is_ok_and(|x| x.is_finite())
        }
        Json::Arr(a) => a.iter().any(|x| json_has_numeric_or_expr(x, vars)),
        Json::Obj(m) => m.iter().any(|(_, x)| json_has_numeric_or_expr(x, vars)),
    }
}

fn scale_len_json(val: &Json, k: f64, vars: &crate::expr::Vars) -> Option<Json> {
    if matches!(val, Json::Null) {
        return Some(Json::Null);
    }
    if k == 1.0 {
        return Some(val.clone());
    }
    let v = crate::expr::eval_field(Some(val), vars, f64::NAN).ok()?;
    v.is_finite().then_some(Json::Num(v * k))
}

fn map_point_json(val: &Json, shift: Vec3, k: f64) -> Option<Json> {
    if matches!(val, Json::Null) {
        return Some(Json::Null);
    }
    let arr = val.as_arr()?;
    if arr.len() != 3 {
        return None;
    }
    let (x, y, z) = (arr[0].as_f64()?, arr[1].as_f64()?, arr[2].as_f64()?);
    if !(x.is_finite() && y.is_finite() && z.is_finite()) {
        return None;
    }
    let p = (Vec3::new(x, y, z) - shift) * k;
    Some(Json::Arr(vec![Json::Num(p.x), Json::Num(p.y), Json::Num(p.z)]))
}

fn map_len_array_json(val: &Json, k: f64, vars: &crate::expr::Vars) -> Option<Json> {
    if matches!(val, Json::Null) {
        return Some(Json::Null);
    }
    let arr = val.as_arr()?;
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        match item {
            Json::Num(_) | Json::Str(_) => out.push(scale_len_json(item, k, vars)?),
            Json::Obj(m) => {
                let mut om = Vec::with_capacity(m.len());
                for (key, v) in m {
                    let nv = match key.as_str() {
                        "radius" => scale_len_json(v, k, vars)?,
                        _ if !json_has_numeric_or_expr(v, vars) => v.clone(),
                        _ => return None,
                    };
                    om.push((key.clone(), nv));
                }
                out.push(Json::Obj(om));
            }
            _ => return None,
        }
    }
    Some(Json::Arr(out))
}

/// Map `points: [{at: fraction, radius: length}]` (unitless `at`, length `radius`).
/// Fail-closed on any unknown numeric/expression field.
fn map_radius_points_json(val: &Json, k: f64, vars: &crate::expr::Vars) -> Option<Json> {
    if matches!(val, Json::Null) {
        return Some(Json::Null);
    }
    let arr = val.as_arr()?;
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        let Json::Obj(m) = item else { return None };
        let mut om = Vec::with_capacity(m.len());
        for (key, v) in m {
            let nv = match key.as_str() {
                "at" => v.clone(), // unitless edge fraction in (0, 1)
                "radius" => scale_len_json(v, k, vars)?,
                _ if !json_has_numeric_or_expr(v, vars) => v.clone(),
                _ => return None,
            };
            om.push((key.clone(), nv));
        }
        out.push(Json::Obj(om));
    }
    Some(Json::Arr(out))
}

fn map_edge_pick_json(val: &Json, shift: Vec3, k: f64, vars: &crate::expr::Vars) -> Option<Json> {
    let Json::Obj(m) = val else { return None };
    let mut om = Vec::with_capacity(m.len());
    for (key, v) in m {
        let nv = match key.as_str() {
            "at" => map_point_json(v, shift, k)?,
            "radius" | "startDistance" | "endDistance" | "startDistance2" | "endDistance2" | "startRadius" | "endRadius" => {
                scale_len_json(v, k, vars)?
            }
            "radii" => map_len_array_json(v, k, vars)?,
            "points" => map_radius_points_json(v, k, vars)?,
            "faces" | "id" | "edge" | "key" | "body" | "flip" => v.clone(),
            _ if !json_has_numeric_or_expr(v, vars) => v.clone(),
            _ => return None,
        };
        om.push((key.clone(), nv));
    }
    Some(Json::Obj(om))
}

/// Fail-closed mapping of a blend (`fillet` or `chamfer`) feature JSON into the normalized frame.
/// Every known field is classified by kind (length / point / unitless / reference); any unknown
/// numeric or expression field returns `None` so the caller runs un-normalized in world coordinates.
/// Rebuilds the typed `Feature` via `Feature::from_json` so typed and raw views cannot disagree.
fn normalize_blend_feature(f: &Feature, vars: &crate::expr::Vars, shift: Vec3, k: f64) -> Option<Feature> {
    let Json::Obj(m) = &f.raw else { return None };
    let mut out = Vec::with_capacity(m.len());
    for (key, v) in m {
        let nv = match key.as_str() {
            // Length fields
            "radius"
            | "distance"
            | "distance1"
            | "distance2"
            | "distance3"
            | "startDistance"
            | "endDistance"
            | "startDistance2"
            | "endDistance2"
            | "startOffset"
            | "start_offset"
            | "endOffset"
            | "end_offset"
            | "setback" => scale_len_json(v, k, vars)?,
            // Feature-level 3D point (vertex chamfer)
            "at" => map_point_json(v, shift, k)?,
            // Variable fillet radii array
            "radii" => map_len_array_json(v, k, vars)?,
            // Variable fillet inner radius points [{at: frac, radius: len}]
            "points" => map_radius_points_json(v, k, vars)?,
            // Edge picks array
            "edges" => match v {
                Json::Null => Json::Null,
                Json::Arr(arr) => {
                    let mut ea = Vec::with_capacity(arr.len());
                    for item in arr {
                        ea.push(map_edge_pick_json(item, shift, k, vars)?);
                    }
                    Json::Arr(ea)
                }
                _ => return None,
            },
            // Known envelope / metadata / unitless / reference fields
            "id"
            | "num"
            | "name"
            | "type"
            | "suppressed"
            | "visible"
            | "frozen"
            | "filletType"
            | "chamferType"
            | "profile"
            | "cornerStyle"
            | "radiusLaw"
            | "propagate"
            | "flip"
            | "angle"
            | "rho"
            | "rhos"
            | "shape"
            | "side1"
            | "center"
            | "side2"
            | "face"
            | "target"
            | "body"
            | "autoFuzzy"
            | "retryPerturb"
            | "color"
            | "appearance" => v.clone(),
            // Fail closed on any unknown numeric or expression field (e.g. `tolerance` or future length fields)
            _ if !json_has_numeric_or_expr(v, vars) => v.clone(),
            _ => return None,
        };
        out.push((key.clone(), nv));
    }
    Some(Feature::from_json(&Json::Obj(out)))
}

/// Map length-valued warning parameters emitted in the normalized frame back to world units (`1/k`).
/// Fails closed (`false`) if an unknown warning carries numeric parameters when `k != 1.0`.
fn unscale_blend_warnings(warnings: &mut [crate::regen::RegenError], k: f64) -> bool {
    if k == 1.0 {
        return true;
    }
    let inv = 1.0 / k;
    let round6 = |x: f64| (x * 1e6).round() / 1e6;
    let unscale_num = |v: &mut Json| -> bool {
        if let Json::Num(x) = v {
            *x = round6(*x * inv);
            true
        } else {
            false
        }
    };
    let unscale_arr = |v: &mut Json| -> bool {
        if let Json::Arr(a) = v {
            for item in a.iter_mut() {
                if !unscale_num(item) {
                    return false;
                }
            }
            true
        } else {
            false
        }
    };
    for w in warnings.iter_mut() {
        match w.error.code.as_str() {
            "cornerNotTangent" | "blendRanOffFace" => {}
            "blendSetbackUnused" => {
                for (pk, pv) in &mut w.error.params {
                    if pk == "requested" && !unscale_num(pv) {
                        return false;
                    }
                }
            }
            "blendSetbackAdjusted" => {
                for (pk, pv) in &mut w.error.params {
                    if matches!(pk.as_str(), "requested" | "applied" | "min" | "max") && !unscale_num(pv) {
                        return false;
                    }
                }
            }
            "blendRoundsCross" => {
                for (pk, pv) in &mut w.error.params {
                    match pk.as_str() {
                        "width" | "meetRadius" => {
                            if !unscale_num(pv) {
                                return false;
                            }
                        }
                        "radii" | "meetRadii"
                            if !unscale_arr(pv) => {
                                return false;
                            }
                        _ => {}
                    }
                }
            }
            _ => {
                if w.error.params.iter().any(|(_, pv)| matches!(pv, Json::Num(_) | Json::Arr(_))) {
                    return false;
                }
            }
        }
    }
    true
}

/// Rescale numeric arguments inside `Fillet(...)` / `Chamfer(...)` trace labels back to world units.
fn unscale_blend_spans(spans: &mut [Span], k: f64) {
    if k == 1.0 {
        return;
    }
    let inv = 1.0 / k;
    for sp in spans.iter_mut() {
        if let (Some(open), Some(close)) = (sp.label.find('('), sp.label.find(')')) {
            if open < close {
                let prefix = &sp.label[..=open];
                let inner = &sp.label[open + 1..close];
                let suffix = &sp.label[close..];
                let mut rebuilt = String::with_capacity(inner.len() + 8);
                let mut i = 0;
                let bytes = inner.as_bytes();
                while i < bytes.len() {
                    if bytes[i].is_ascii_digit() {
                        let start = i;
                        while i < bytes.len() && (bytes[i].is_ascii_digit() || bytes[i] == b'.' || bytes[i] == b'e' || bytes[i] == b'E' || ((bytes[i] == b'+' || bytes[i] == b'-') && i > start && (bytes[i - 1] == b'e' || bytes[i - 1] == b'E'))) {
                            // Stop before `..` range separator in variable chamfers (`1.0..2.0`)
                            if bytes[i] == b'.' && i + 1 < bytes.len() && bytes[i + 1] == b'.' {
                                break;
                            }
                            i += 1;
                        }
                        let tok = &inner[start..i];
                        if let Ok(v) = tok.parse::<f64>() {
                            rebuilt.push_str(&format!("{:?}", v * inv));
                        } else {
                            rebuilt.push_str(tok);
                        }
                    } else {
                        let ch = inner[i..].chars().next().unwrap();
                        rebuilt.push(ch);
                        i += ch.len_utf8();
                    }
                }
                sp.label = format!("{prefix}{rebuilt}{suffix}");
            }
        }
    }
}

/// Full world-frame validity check matching the `validate` request (B-rep `validate_ctl` + display mesh witness).
fn world_validation_issues(b: &ck_topo::body::Body) -> Vec<(String, String)> {
    let ctl = ck_check::Ctl::unlimited();
    let mut iss = ck_check::validate_ctl(b, super::TOL, ck_check::DEFAULT_TOL_CAP, false, &ctl);
    let m = ck_tess::mesh::tessellate_memo(b).mesh;
    iss.extend(ck_check::tessellation::check_mesh_why(b, &m.positions, &m.tri_face, &m.failed, &m.failed_why));
    iss.into_iter().map(|i| (i.code.to_string(), i.entity)).collect()
}

/// Normalize a far-pose or small-scale (`diag < 5`) body ONCE at feature entry so every blend
/// sub-builder (`fillet_mixed`, `polytope`, `spline_rim`, `full_round`, `blend_edges`, `chamfer_mixed`,
/// guards, and thread-locals) runs in one consistent nominal frame.
/// Large parts (`diag >= 5`) are shift-only (`k = 1.0`) so small world features never shrink near
/// kernel tolerance. Feature JSON is mapped fail-closed via `normalize_blend_feature`; after mapping
/// back to world coordinates, compares full B-rep + mesh validation issue sets before/after and maps
/// warning/span lengths back to world units. On any unmapped field, refusal, or new issue, falls back
/// to the un-normalized world-frame run.
fn with_normalized_blend_feature<F>(br: &mut Brep, state: &mut RegenState, f: &Feature, run: F) -> Result<(), FeatureError>
where
    F: Fn(&mut Brep, &mut RegenState, &Feature) -> Result<(), FeatureError>,
{
    let Some(orig_body) = br.body.as_ref() else {
        return run(br, state, f);
    };
    let (lo, hi) = orig_body.bbox();
    let diag = (hi - lo).len();
    let center = (lo + hi) * 0.5;
    if !diag.is_finite() || diag <= 0.0 || !center.x.is_finite() || !center.y.is_finite() || !center.z.is_finite() {
        return run(br, state, f);
    }
    // Scale UP only for tiny parts (`diag < 5`). Never scale DOWN large parts (`diag >= 5`),
    // because shrinking a large body can push small world features (e.g. a 0.01 mm ring) near TOL.
    let need_scale = diag < 5.0;
    let need_shift = need_scale || (center.len() > 1000.0 && center.len() > 2.0 * diag);
    if !need_shift && !need_scale {
        return run(br, state, f);
    }
    let shift = if need_shift { center } else { Vec3::ZERO };
    let mut b_norm = orig_body.clone();
    if need_shift {
        b_norm.transform(&ck_core::xform::Xform::translation(-shift));
    }
    let k = if need_scale {
        let target = 100.0 / diag;
        if b_norm.scale_uniform(target) { target } else { 1.0 }
    } else {
        1.0
    };
    let Some(f_norm) = normalize_blend_feature(f, &state.vars, shift, k) else {
        return run(br, state, f);
    };
    let orig_body = orig_body.clone();
    let orig_spans = br.spans.len();
    let orig_warnings = state.result.warnings.len();
    br.body = Some(b_norm);
    let res = run(br, state, &f_norm);
    if res.is_ok() {
        if let Some(mut out) = br.body.take() {
            let unscaled_ok = k == 1.0 || out.scale_uniform(1.0 / k);
            if unscaled_ok {
                if need_shift {
                    out.transform(&ck_core::xform::Xform::translation(shift));
                }
                let out_iss = world_validation_issues(&out);
                let world_ok = if out_iss.is_empty() {
                    true
                } else {
                    let orig_iss = world_validation_issues(&orig_body);
                    out_iss.len() <= orig_iss.len() && out_iss.iter().all(|x| orig_iss.contains(x))
                };
                if world_ok && unscale_blend_warnings(&mut state.result.warnings[orig_warnings..], k) {
                    unscale_blend_spans(&mut br.spans[orig_spans..], k);
                    br.body = Some(out);
                    return Ok(());
                }
            }
        }
    }
    // Fall back to the un-normalized feature run in world coordinates (preserves main's valid
    // small-scale results and world-unit refusal messages).
    br.body = Some(orig_body);
    br.spans.truncate(orig_spans);
    state.result.warnings.truncate(orig_warnings);
    run(br, state, f)
}

pub fn exec_chamfer(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    with_normalized_blend_feature(br, state, f, exec_chamfer_inner)
}

fn exec_chamfer_inner(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let FeatureKind::Chamfer { chamfer_type, edges, .. } = &f.kind else { unreachable!() };
    let flat_corners = f.raw.get("cornerStyle").and_then(|v| v.as_str()) == Some("flat");
    if !flat_corners && corner_style_smooth(f)? {
        return Err(FeatureError::new("unsupported").with("what", Json::Str("cornerStyle smooth on a chamfer (its faces are not tangent to the walls); use mitre".into())));
    }
    let opts = parse_blend_opts(state, f, false)?;
    let _opts_guard = ck_ops::blend::build::BlendOptsGuard::new(opts);
    let ty = f.raw.get("chamferType").and_then(|v| v.as_str()).unwrap_or("equal").to_string();
    // `distanceDistance` / `angleDistance` are the long names of `distances` / `angle`
    let ty = match ty.as_str() {
        "distanceDistance" => "distances".to_string(),
        "angleDistance" => "angle".to_string(),
        _ => ty,
    };
    if ty == "variable" {
        return exec_chamfer_variable(br, state, f, edges);
    }
    if matches!(ty.as_str(), "distances" | "angle") {
        return exec_chamfer_legs(br, state, f, edges, &ty);
    }
    match chamfer_type {
        ChamferType::Equal => {}
        ChamferType::Vertex => return exec_vertex_chamfer(br, state, f, edges),
        _ => return Err(FeatureError::new("unsupported").with("what", Json::Str(format!("chamfer {ty}")))),
    }
    let d = state.size(f, "distance", 0.0)?;
    if !(d > 0.0) || !d.is_finite() {
        return Err(FeatureError::new("invalidValue"));
    }
    let sel = select_edges(br, edges)?;
    let sel = with_collinear_run(br.body.as_ref().ok_or_else(|| FeatureError::new("missingEdge"))?, sel);
    let sel = if propagates(f) { propagate_tangent(br.body.as_ref().ok_or_else(|| FeatureError::new("missingEdge"))?, sel) } else { sel };
    let _chain = ck_ops::blend::build::TangentChainGuard::new(propagates(f));
    br.spans.push(Span::leaf(chamfer_label(&f.id, d, sel.len())));
    let body = br.body.as_ref().ok_or_else(|| FeatureError::new("missingEdge"))?;
    ck_ops::blend::build::take_ran_off();
    ck_ops::blend::dispatch::reset_last_blend_ms();
    if flat_corners {
        // `cornerStyle: "flat"`: the corners where every edge is picked get one flat face (a convex polytope of planes only)
        let out = match ck_ops::blend::polytope::chamfer_flat(body, &sel, d, &f.id, super::TOL) {
            Some(res) => res.map_err(blend_error)?,
            None => {
                return Err(FeatureError::new("unsupported").with("what", Json::Str("cornerStyle flat is built for a convex solid of planar faces only; use mitre".into())));
            }
        };
        br.body = Some(out);
        return Ok(());
    }
    let build = |dist: f64| ck_ops::blend::build::chamfer(body, &sel, dist, &f.id, super::TOL);
    let out = build(d).map_err(|e| {
        // a size refusal searches for the largest distance that builds and names it in `maxSize`, as a fillet's does (a refusal
        // that is not about the size, or has no distance that builds, stays as it was)
        size_refusal(e, d, ck_check::validate(body, super::TOL).len(), body.num_faces(), body_scale(body), "distance", build)
    })?;
    ran_off_warning(state, &f.id);
    br.body = Some(out);
    Ok(())
}

/// `chamferType: "variable"`: the equal-distance chamfer whose distance runs linearly along each picked edge from
/// `startDistance` at the end of the edge nearer its pick point to `endDistance` at the other end (the same
/// near / far convention as `startOffset` and a variable fillet's `radii`). A pick may carry its own `startDistance` /
/// `endDistance`; the feature's pair is the default. Straight edges between two planar faces only; the chamfer face is
/// planar. Edges that meet at a vertex must agree on the distance there (`variableRadiusMismatch`). `startOffset` /
/// `endOffset` apply as for the other chamfers; `propagate` is refused. Errors name the field (`invalidValue {field, detail, hint}`).
fn exec_chamfer_variable(br: &mut Brep, state: &mut RegenState, f: &Feature, edges: &[crate::EdgeRef]) -> Result<(), FeatureError> {
    let bad = |field: &str, detail: String, hint: &str| {
        FeatureError::new("invalidValue").with("field", Json::Str(field.into())).with("detail", Json::Str(detail)).with("hint", Json::Str(hint.into()))
    };
    if propagates(f) {
        return Err(bad("propagate", "a variable chamfer does not follow a tangent chain".into(), "turn propagate off and pick each edge"));
    }
    let eval = |state: &RegenState, j: &Json, field: &str| -> Result<f64, FeatureError> {
        let v = crate::expr::eval_field(Some(j), &state.vars, f64::NAN).unwrap_or(f64::NAN);
        if v.is_finite() && v > 0.0 {
            Ok(v)
        } else {
            Err(bad(field, format!("{field} is {v}: a variable chamfer needs a finite distance above 0 at both ends"), "give startDistance and endDistance in mm, e.g. 4 and 1"))
        }
    };
    let feat_pair = {
        let mut out = [0.0; 2];
        for (i, field) in ["startDistance", "endDistance"].into_iter().enumerate() {
            match f.raw.get(field) {
                Some(j) => out[i] = eval(state, j, field)?,
                None => return Err(bad(field, format!("{field} is missing: a variable chamfer needs startDistance and endDistance"), "give both, e.g. startDistance 4, endDistance 1")),
            }
        }
        out
    };
    let sel = select_edges(br, edges)?;
    // `startDistance2` / `endDistance2`: the second face has its own distances (face 1 keeps `startDistance` / `endDistance`)
    if f.raw.get("startDistance2").is_some() || f.raw.get("endDistance2").is_some() {
        let mut second = [0.0; 2];
        for (i, field) in ["startDistance2", "endDistance2"].into_iter().enumerate() {
            match f.raw.get(field) {
                Some(j) => second[i] = eval(state, j, field)?,
                None => return Err(bad(field, format!("{field} is missing: give both startDistance2 and endDistance2 for a second distance that varies"), "give both, e.g. startDistance2 2, endDistance2 2")),
            }
        }
        if sel.len() != 1 {
            return Err(bad("edges", "different distances on the two faces are built for one edge at a time".into(), "pick one edge, or use equal distances on both faces"));
        }
        br.spans.push(Span::leaf(format!("{}: Chamfer({:?}..{:?} | {:?}..{:?}) of 1 edge", f.id, feat_pair[0], feat_pair[1], second[0], second[1])));
        let body = br.body.as_ref().ok_or_else(|| FeatureError::new("missingEdge"))?;
        let out = ck_ops::blend::chamfer_var::chamfer_two_laws(body, &sel[0], feat_pair, second, &f.id, super::TOL).map_err(blend_error)?;
        br.body = Some(out);
        return Ok(());
    }
    let picks = f.raw.get("edges").and_then(|a| a.as_arr());
    let mut per_pick: Vec<[f64; 2]> = vec![];
    for i in 0..sel.len() {
        let mut pair = feat_pair;
        for (k, field) in ["startDistance", "endDistance"].into_iter().enumerate() {
            if let Some(j) = picks.and_then(|a| a.get(i)).and_then(|p| p.get(field)) {
                pair[k] = eval(state, j, field)?;
            }
        }
        per_pick.push(pair);
    }
    br.spans.push(Span::leaf(format!("{}: Chamfer({:?}..{:?}) of {} edge{}", f.id, feat_pair[0], feat_pair[1], sel.len(), if sel.len() == 1 { "" } else { "s" })));
    let body = br.body.as_ref().ok_or_else(|| FeatureError::new("missingEdge"))?;
    let out = ck_ops::blend::interp::variable_chamfer_picks(body, &sel, &per_pick, &f.id, super::TOL).map_err(blend_error)?;
    br.body = Some(out);
    Ok(())
}

/// `chamferType: "distances"` (`distance` on the first face of each pick, `distance2` on the second)
/// or `"angle"` (`distance` on the first face, `angle` degrees between the chamfer and that face).
/// Oracle (box probes): `distance` 2 / `distance2` 3 cuts 2 on the first face and 3 on the second
/// (volume 7880); `distance` 2, `angle` 30 cuts 2 and 2 tan 30 (7953.81). The first face is the first
/// of the pick's `faces`, unless the feature names a `face` (a face id, or `{kind:"face", id}`):
/// then `distance` is measured on that face for every pick (each pick must border it, else
/// `missingEdge`), whatever order the pick lists its faces in. `flip: true` swaps the two legs
/// (distance on the other face; for `angle` the angle is then taken to the other face). The long
/// names `distanceDistance` / `angleDistance` are accepted for `distances` / `angle`. The picks of
/// one feature must agree on which of their faces is the first (mixed orders are `unsupported`;
/// `face` makes a ring of edges around one face agree).
fn exec_chamfer_legs(br: &mut Brep, state: &mut RegenState, f: &Feature, edges: &[crate::EdgeRef], ty: &str) -> Result<(), FeatureError> {
    use ck_ops::blend::build::ChamferLeg;
    let d1 = state.size(f, "distance", 0.0)?;
    if !(d1 > 0.0) || !d1.is_finite() {
        return Err(FeatureError::new("invalidValue"));
    }
    // (`distance2` not given follows `distance`: a size search on `distance` moves both, see `leg_at`)
    let own2 = f.raw.get("distance2").is_some();
    let leg = if ty == "distances" {
        let d2 = if own2 { state.num(f, "distance2", d1)? } else { d1 };
        if !(d2 > 0.0) || !d2.is_finite() {
            return Err(FeatureError::new("invalidValue"));
        }
        ChamferLeg::Dist(d2)
    } else {
        let a = state.num(f, "angle", 45.0)?.to_radians();
        if !(a > 0.0 && a < std::f64::consts::PI) {
            return Err(FeatureError::new("invalidValue"));
        }
        ChamferLeg::Angle(a)
    };
    // the other leg when `distance` is `d`: a `distance2` that is not given is `d` too
    let leg_at = |leg: ChamferLeg, d: f64| match leg {
        ChamferLeg::Dist(_) if !own2 => ChamferLeg::Dist(d),
        other => other,
    };
    let sel = select_edges(br, edges)?;
    let sel = with_collinear_run(br.body.as_ref().ok_or_else(|| FeatureError::new("missingEdge"))?, sel);
    let mut first_face: Option<String> = f.raw.get("face").and_then(|v| v.as_str().map(str::to_string).or_else(|| v.get("id").and_then(|i| i.as_str()).map(str::to_string)));
    let sel = if propagates(f) {
        // the chain shares one face: without `face`, the first face of the first pick is the first face of all
        if first_face.is_none() {
            first_face = edges.first().and_then(|e| e.faces.first().cloned());
        }
        propagate_tangent(br.body.as_ref().ok_or_else(|| FeatureError::new("missingEdge"))?, sel)
    } else {
        sel
    };
    let _chain = ck_ops::blend::build::TangentChainGuard::new(propagates(f));
    if let Some(ff) = &first_face {
        // every pick must border the named face (by the family name, `~k` pieces ignored)
        let base = super::lip::base_id(ff);
        if !sel.iter().all(|s| super::lip::base_id(&s.0) == base || super::lip::base_id(&s.1) == base) {
            if propagates(f) {
                // the tangent chain brought in an edge that does not border the face the first distance is measured on
                return Err(FeatureError::new("unsupported")
                    .with("what", Json::Str(format!("chamfer {ty} along a tangent chain whose edges do not share the first face")))
                    .with("hint", Json::Str("use an equal-distance chamfer, or turn the tangent chain off and chamfer the edges of each face in separate features".into())));
            }
            return Err(FeatureError::new("missingEdge"));
        }
    }
    let flip = f.raw.get("flip").and_then(|v| v.as_bool()).unwrap_or(false);
    if let Some(ff) = &first_face {
        // a named face: each edge decides on its own which of its sides is the first
        let body = br.body.as_ref().ok_or_else(|| FeatureError::new("missingEdge"))?;
        br.spans.push(Span::leaf(chamfer_label(&f.id, d1, sel.len())));
        ck_ops::blend::build::take_ran_off();
        ck_ops::blend::dispatch::reset_last_blend_ms();
        let build = |d: f64| ck_ops::blend::build::chamfer_legs_on_face(body, &sel, d, leg_at(leg, d), ff, flip, &f.id, super::TOL);
        let out = build(d1).map_err(|e| quick_size_refusal(e, d1, body, "distance", build))?;
        ran_off_warning(state, &f.id);
        br.body = Some(out);
        return Ok(());
    }
    let swapped: Vec<bool> = sel
        .iter()
        .enumerate()
        .map(|(i, s)| {
            let first = match &first_face {
                Some(ff) => Some(ff.as_str()),
                None => edges.get(i).and_then(|e| e.faces.first()).map(|a| a.as_str()),
            };
            first.is_some_and(|a| super::lip::base_id(a) != super::lip::base_id(&s.0)) ^ flip
        })
        .collect();
    // the builder's first distance and other leg for the user's `distance` at `d`
    let legs_at = |d: f64| -> (f64, ChamferLeg) {
        let leg = leg_at(leg, d);
        if swapped.iter().all(|x| !x) {
            (d, leg)
        } else {
            match leg {
                ChamferLeg::Dist(d2) => (d2, ChamferLeg::Dist(d)),
                ChamferLeg::Angle(a) | ChamferLeg::AngleRev(a) => (d, ChamferLeg::AngleRev(a)),
            }
        }
    };
    if !swapped.iter().all(|x| !x) && !swapped.iter().all(|x| *x) {
        return Err(FeatureError::new("unsupported")
            .with("what", Json::Str(format!(
                "chamfer {ty} with mixed face order: the first distance is measured on the first face of each pick, and for {} of the {} picks that is the other face than for the rest, so the two distances would swap sides from edge to edge (as at a corner where a convex and a concave edge pair all four meet, a corner only an equal-distance chamfer can patch)",
                swapped.iter().filter(|x| **x).count().min(swapped.iter().filter(|x| !**x).count()),
                swapped.len()
            )))
            .with("hint", Json::Str("name the face the first distance is measured on (`face`; every edge must border it), use an equal-distance chamfer, chamfer the edges of each face in separate features, or leave the four edges at that corner out of the selection".into())));
    }
    let body = br.body.as_ref().ok_or_else(|| FeatureError::new("missingEdge"))?;
    br.spans.push(Span::leaf(chamfer_label(&f.id, legs_at(d1).0, sel.len())));
    ck_ops::blend::build::take_ran_off();
    ck_ops::blend::dispatch::reset_last_blend_ms();
    let build = |d: f64| {
        let (first, leg) = legs_at(d);
        ck_ops::blend::build::chamfer_legs(body, &sel, first, leg, &f.id, super::TOL)
    };
    let out = build(d1).map_err(|e| quick_size_refusal(e, d1, body, "distance", build))?;
    ran_off_warning(state, &f.id);
    br.body = Some(out);
    Ok(())
}

fn select_edges(br: &Brep, edges: &[crate::EdgeRef]) -> Result<Vec<(String, String, Vec3)>, FeatureError> {
    // GUESS: no body -> missingEdge (nothing can be selected).
    let Some(body) = br.body.as_ref() else { return Err(FeatureError::new("missingEdge")) };
    select_edges_in(body, edges)
}

pub(crate) fn select_edges_in(body: &ck_topo::body::Body, edges: &[crate::EdgeRef]) -> Result<Vec<(String, String, Vec3)>, FeatureError> {
    use ck_topo::body::EdgeId;
    let missing = || FeatureError::new("missingEdge");
    // pass 1: the recorded name pair, else the candidates between the same face FAMILIES
    // (`~k` suffixes ignored). The `~k` numbers of split faces (inner / outer of a shell, pieces
    // of a blend) come from the order the boolean walks them, which can change when the
    // geometry is edited: the recorded pair may then name two faces that no longer meet.
    enum Pick {
        Exact(String, String, Vec3),
        Family(Vec3, Vec<(EdgeId, f64)>),
    }
    let mut picks = vec![];
    for e in edges {
        let (Some(a), Some(b)) = (e.faces.first(), e.faces.get(1)) else { return Err(missing()) };
        let at = match e.at {
            Some(p) => Vec3::new(p[0], p[1], p[2]),
            // GUESS: without a pick point the first edge between the faces
            None => first_edge_mid(body, a, b).ok_or_else(missing)?,
        };
        if ck_ops::blend::build::find_edge(body, a, b, at).is_some() {
            picks.push(Pick::Exact(a.clone(), b.clone(), at));
        } else {
            let (ba, bb) = (super::lip::base_id(a), super::lip::base_id(b));
            let cands: Vec<(EdgeId, f64)> = body
                .edge_ids()
                .filter(|&e| {
                    let fs = body.edge_faces(e);
                    fs.len() == 2 && {
                        let (x, y) = (super::lip::base_id(&body.face_id_str(fs[0])), super::lip::base_id(&body.face_id_str(fs[1])));
                        (x == ba && y == bb) || (x == bb && y == ba)
                    }
                })
                .map(|e| {
                    let ed = body.edge(e);
                    (e, ck_ops::boolean::imprint::dist_in_range(&ed.curve, (ed.t0, ed.t1), at).1)
                })
                .collect();
            if cands.is_empty() {
                // no edge between the two families: the pick point may still sit on an edge of the same two
                // features (a wall number that shifted when a boolean merged the halves of a cone)
                let Some(e) = ck_ops::blend::build::find_edge_by_position(body, a, b, at) else { return Err(crate::refs::missing_edge(body, a, b)) };
                let fs = body.edge_faces(e);
                picks.push(Pick::Exact(body.face_id_str(fs[0]), body.face_id_str(fs[1]), at));
                continue;
            }
            picks.push(Pick::Family(at, cands));
        }
    }
    // pass 2: the stale pick point alone cannot tell the outer rim of a shell from the inner one
    // once the part is edited (the rim moved further than the wall is thick). The picks of one
    // feature lie on one chain of edges, so take the connected set of candidate edges that the
    // picks are closest to as a whole and choose within it.
    let mut comp: std::collections::HashMap<EdgeId, EdgeId> = Default::default();
    fn root(c: &mut std::collections::HashMap<EdgeId, EdgeId>, e: EdgeId) -> EdgeId {
        let p = *c.entry(e).or_insert(e);
        if p == e {
            e
        } else {
            let r = root(c, p);
            c.insert(e, r);
            r
        }
    }
    let mut all: Vec<EdgeId> = vec![];
    for p in &picks {
        match p {
            Pick::Exact(a, b, at) => all.extend(ck_ops::blend::build::find_edge(body, a, b, *at)),
            Pick::Family(_, c) => all.extend(c.iter().map(|x| x.0)),
        }
    }
    for (i, &e) in all.iter().enumerate() {
        for &g in &all[i + 1..] {
            let (x, y) = (body.edge(e), body.edge(g));
            if [x.v0, x.v1].iter().any(|v| *v == y.v0 || *v == y.v1) {
                let (r1, r2) = (root(&mut comp, e), root(&mut comp, g));
                comp.insert(r1, r2);
            }
        }
    }
    let mut score: std::collections::BTreeMap<usize, f64> = Default::default();
    for p in &picks {
        if let Pick::Family(_, c) = p {
            let mut best: std::collections::BTreeMap<usize, f64> = Default::default();
            for &(e, d) in c {
                let r = root(&mut comp, e).idx();
                let v = best.entry(r).or_insert(f64::INFINITY);
                *v = v.min(d);
            }
            // components this pick has no candidate in cost it the worst distance
            let worst = best.values().cloned().fold(0.0f64, f64::max);
            for &r in &score.keys().cloned().collect::<Vec<_>>() {
                best.entry(r).or_insert(worst * 2.0 + 1.0);
            }
            for (r, d) in best {
                *score.entry(r).or_insert(0.0) += d;
            }
        }
    }
    let chosen_comp = score.iter().min_by(|a, b| a.1.total_cmp(b.1)).map(|(r, _)| *r);
    let mut sel = vec![];
    for p in picks {
        let (a, b, at) = match p {
            Pick::Exact(a, b, at) => (a, b, at),
            Pick::Family(at, c) => {
                let roots: Vec<usize> = c.iter().map(|x| root(&mut comp, x.0).idx()).collect();
                let best = |only: bool| {
                    c.iter()
                        .zip(&roots)
                        .filter(|(_, r)| !only || chosen_comp.is_none_or(|k| **r == k))
                        .min_by(|x, y| x.0 .1.total_cmp(&y.0 .1))
                        .map(|x| x.0 .0)
                };
                let e = best(true).or_else(|| best(false)).ok_or_else(missing)?;
                let fs = body.edge_faces(e);
                (body.face_id_str(fs[0]), body.face_id_str(fs[1]), at)
            }
        };
        sel.push(forward_first(body, &a, &b, at));
    }
    if sel.is_empty() {
        return Err(missing());
    }
    Ok(sel)
}

/// With several lumps (bodies), a blend acts on the lump that holds the faces its picks name; another lump, a coincident copy
/// for one, takes no part in it (a fillet beside an overlapping lump fails with `blendFailed`). The other lumps are put back
/// unchanged after the blended lump. With one lump, or picks spread over several, `run` sees the whole body.
pub fn on_lump_of_picks(br: &mut Brep, edges: &[crate::EdgeRef], run: impl FnOnce(&mut Brep) -> Result<(), FeatureError>) -> Result<(), FeatureError> {
    // the picks as the blend resolves them: a name that a later split made stale (`F2.C1` now `F2.C1~1` on one body and
    // `F2.C1~2` on the other, as a `split` leaves the faces the plane crosses) is found by its pick point, so the blend still
    // works on the one body it touches (otherwise the whole part was blended and the touching halves of a split became one)
    let resolved: Option<Vec<String>> = br
        .body
        .as_ref()
        .filter(|b| b.lump_ids().count() > 1 && !edges.is_empty())
        .and_then(|b| {
            let sel = select_edges_in(b, edges).ok()?;
            let mut v = vec![];
            for (fa, fb, at) in sel {
                let e = ck_ops::blend::build::find_edge(b, &fa, &fb, at)?;
                v.extend(b.edge_faces(e).into_iter().map(|x| b.face_id_str(x)));
            }
            Some(v)
        });
    let names: Vec<&String> = match &resolved {
        Some(v) => v.iter().collect(),
        None => edges.iter().flat_map(|e| e.faces.iter()).collect(),
    };
    match lump_split(br, edges.is_empty(), &names) {
        Some(split) => run_on_split(br, split, run),
        None => run(br),
    }
}

/// The lump holding all of `names` (faces) split from the other lumps, as (that lump, the rest); `None` when the body has one lump,
/// the names are empty or spread over several lumps, an assembly indexes the body, or a name is not a face of it.
fn lump_split(br: &Brep, none: bool, names: &[&String]) -> Option<Split> {
    let body = br.body.as_ref()?;
    // component spans of an assembly index the body; they stay valid only when the body is not rebuilt
    if body.lump_ids().count() < 2 || none || !br.asm.components.is_empty() {
        return None;
    }
    let mut lumps = vec![];
    for n in names {
        lumps.push(body.face_lump(body.find_face(n)?));
    }
    lumps.sort_unstable();
    lumps.dedup();
    if lumps.len() != 1 {
        return None;
    }
    lumps_split(br, &lumps)
}

/// The lumps `lumps` split from the other lumps, as (those lumps, the rest, their body name when they all carry the same one);
/// `None` when they are every lump of the body (or none), the body has one lump, or an assembly indexes the body.
fn lumps_split(br: &Brep, lumps: &[ck_topo::body::LumpId]) -> Option<Split> {
    let body = br.body.as_ref()?;
    let all = body.lump_ids().count();
    if all < 2 || !br.asm.components.is_empty() || lumps.is_empty() || lumps.len() >= all || lumps.iter().any(|&l| !body.lump_ids().any(|x| x == l)) {
        return None;
    }
    let mine: Vec<_> = lumps.iter().flat_map(|&l| ck_topo::mass::lump_faces(body, l)).collect();
    let rest: Vec<_> = body.face_ids().filter(|g| !mine.contains(g)).collect();
    let mut sub = ck_ops::boolean::assemble::rebuild_in_order(body, &mine);
    ck_topo::region::rebuild_lumps(&mut sub);
    let mut others = ck_ops::boolean::assemble::rebuild_in_order(body, &rest);
    ck_topo::region::rebuild_lumps(&mut others);
    // the copy has lumps without names: each takes the name of the lump its faces came from (left to the names' restore
    // after the feature, a lump an earlier pass of the same feature had changed lost its name)
    let by_face: std::collections::HashMap<String, String> = rest.iter().filter_map(|&f| Some((body.face_id_str(f), body.lump(body.face_lump(f)).name.clone()?))).collect();
    for l in others.lump_ids().collect::<Vec<_>>() {
        let n = ck_topo::mass::lump_faces(&others, l).into_iter().find_map(|f| by_face.get(&others.face_id_str(f)).cloned());
        if others.lump(l).name.is_none() {
            others.lumps[l.idx()].name = n;
        }
    }
    let name = body.lump(lumps[0]).name.clone().filter(|n| lumps.iter().all(|&l| body.lump(l).name.as_deref() == Some(n.as_str())));
    let sources = lumps.iter().map(|&l| (super::bodies::origin(body, l).unwrap_or_default().to_string(), body.lump(l).name.clone())).collect();
    Some((sub, others, name, sources))
}

/// The lumps that were split off, the other lumps, the body name of the lumps that were split off (when they all carry the
/// same one), and the origin (`bodies::origin`) and name of each of them.
type Split = (ck_topo::body::Body, ck_topo::body::Body, Option<String>, Vec<(String, Option<String>)>);

fn run_on_split(br: &mut Brep, split: Split, run: impl FnOnce(&mut Brep) -> Result<(), FeatureError>) -> Result<(), FeatureError> {
    let (sub, others, name, sources) = split;
    let k = sources.len();
    let whole = br.body.replace(sub);
    match run(br) {
        Ok(()) => {
            let done = br.body.take();
            br.body = Some(others);
            if let Some(mut d) = done {
                // the body keeps its name through the edit. One lump out: it has it. Several: each lump left of the lumps that
                // went in takes the name they had (by origin, when every lump that went in with that origin had the same
                // name): the names' restore after the feature cannot tell several lumps of one origin and one name apart. A
                // lump only the edit made (an added tool that met none of them) has another origin and is not named here. A
                // part written before the rules for pieces leaves the pieces of one lump to the restore, which names one.
                let n_out = d.lump_ids().count();
                if let (Some(n), 1) = (name.as_ref(), n_out) {
                    let l = d.lump_ids().next().unwrap();
                    if d.lump(l).name.is_none() {
                        d.lumps[l.idx()].name = Some(n.clone());
                    }
                } else if n_out > 1 && (k > 1 || !br.legacy_bodies) {
                    for l in d.lump_ids().collect::<Vec<_>>() {
                        if d.lump(l).name.is_some() {
                            continue;
                        }
                        let Some(o) = super::bodies::origin(&d, l) else { continue };
                        let mut of: Vec<&Option<String>> = sources.iter().filter(|(so, _)| so == o).map(|(_, n)| n).collect();
                        of.dedup();
                        if let [Some(n)] = of.as_slice() {
                            let n = n.clone();
                            d.lumps[l.idx()].name = Some(n);
                        }
                    }
                }
                br.append_body(&d);
            }
            Ok(())
        }
        Err(e) => {
            br.body = whole;
            Err(e)
        }
    }
}

/// Run `run` on the lumps `lumps` (all at once, as one body) while the other lumps stay as they are. `None` when that does not
/// apply (see [`lumps_split`]): `run` has not been called then.
pub fn on_lumps(br: &mut Brep, lumps: &[ck_topo::body::LumpId], run: impl FnOnce(&mut Brep) -> Result<(), FeatureError>) -> Option<Result<(), FeatureError>> {
    let split = lumps_split(br, lumps)?;
    Some(run_on_split(br, split, run))
}

/// Run `run` on the one lump that holds `face` while the other lumps stay as they are. `None` when that does not apply (see
/// [`lump_split`]): `run` has not been called then.
pub fn on_lump_of_face(br: &mut Brep, face: &str, run: impl FnOnce(&mut Brep) -> Result<(), FeatureError>) -> Option<Result<(), FeatureError>> {
    let name = face.to_string();
    let split = lump_split(br, false, &[&name])?;
    Some(run_on_split(br, split, run))
}

/// `fillet`. Oracle (box probes): any `filletType` string (even
/// `"circular"`) fails `unsupported {what:"fillet <type>"}` first; then
/// `radius <= 0` -> `invalidValue`; then unresolved / no edges ->
/// `missingEdge`; none of these open the `Fillet(..)` span.
pub fn exec_fillet(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let smooth = corner_style_smooth(f)?;
    ck_ops::blend::forget_unchecked();
    let res = with_normalized_blend_feature(br, state, f, exec_fillet_inner);
    state.result.warnings.retain(|w| !(w.feature == f.id && w.error.code == "blendRadiusUnchecked"));
    if res.is_ok() && ck_ops::blend::take_unchecked() {
        state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: FeatureError::new("blendRadiusUnchecked") });
    }
    if res.is_ok() && smooth {
        corner_style_ignored_warning(state, &f.id, br.body.as_ref());
    }
    if res.is_ok() {
        profile_ignored_warning(state, f);
    }
    res
}

/// A two-distance fillet and a full round have one section of their own and read no `profile`. A feature that asks for one
/// (the app's editor offers the choice beside two distances) builds as it always did, with the warning
/// `filletProfileIgnored {detail}`: refusing it would break documents that were saved with the field.
fn profile_ignored_warning(state: &mut RegenState, f: &Feature) {
    let fixed = matches!(f.raw.get("filletType").and_then(|v| v.as_str()), Some("distances" | "fullRound"));
    let asked = f.raw.get("profile").and_then(|p| p.as_str()).filter(|p| *p != "circular");
    let (true, Some(profile)) = (fixed, asked) else { return };
    state.result.warnings.retain(|w| !(w.feature == f.id && w.error.code == "filletProfileIgnored"));
    let e = FeatureError::new("filletProfileIgnored").with(
        "detail",
        Json::Str(format!("the {profile} profile was not used: a two-distance fillet is always the ellipse arc tangent to both faces and a full round is always the rolling ball, and the result is the same without it")),
    );
    state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: e });
}

/// After a fillet with `cornerStyle: "smooth"` built: the warning `cornerStyleIgnored {detail}` when the result has no smooth
/// corner patch of the feature (the style applies only at the sharp corners of the rim of an extruded free-form profile, see
/// `blend_options::corner_style_unsupported`; elsewhere the rounds meet as they would with `"mitre"`). The geometry is not changed.
fn corner_style_ignored_warning(state: &mut RegenState, id: &str, body: Option<&ck_topo::body::Body>) {
    state.result.warnings.retain(|w| !(w.feature == id && w.error.code == "cornerStyleIgnored"));
    if body.is_some_and(|b| ck_ops::blend::build::smooth_corner_patches(b, id) > 0) {
        return;
    }
    let e = FeatureError::new("cornerStyleIgnored").with(
        "detail",
        Json::Str("cornerStyle smooth applies only at the sharp corners of the rim of an extruded profile with curved and straight sides; here the rounds meet in a rolling-ball corner or a crease as with mitre, and the result is the same".into()),
    );
    state.result.warnings.push(crate::regen::RegenError { feature: id.to_string(), error: e });
}

/// The edges a constant-radius circular fillet with no offsets, setback or smooth corners rounds on `body`, each with its
/// radius, resolved as [`exec_fillet_inner`] resolves them; `None` for any other fillet, or one whose picks or radii do not
/// resolve (fillet_union.rs).
pub(crate) fn plain_round_picks(body: &ck_topo::body::Body, state: &RegenState, f: &Feature) -> Option<Vec<((String, String, Vec3), f64)>> {
    let FeatureKind::Fillet { edges, .. } = &f.kind else { return None };
    if f.raw.get("filletType").is_some() || fillet_profile(state, f).ok()? != ck_ops::blend::build::FilletProfile::Circular || corner_style_smooth(f).ok()? {
        return None;
    }
    let opts = parse_blend_opts(state, f, true).ok()?;
    if opts.start_offset.is_some_and(|v| v > 0.0) || opts.end_offset.is_some_and(|v| v > 0.0) || opts.setback.is_some_and(|v| v > 0.0) {
        return None;
    }
    let r = state.size(f, "radius", 0.0).ok().filter(|r| *r > 0.0 && r.is_finite())?;
    let (sel, own) = with_continuations(body, state, f, select_edges_in(body, edges).ok()?);
    let mut out = Vec::with_capacity(sel.len());
    for (pick, own) in sel.into_iter().zip(own) {
        let radius = own.unwrap_or(r);
        if !(radius > 0.0 && radius.is_finite()) {
            return None;
        }
        out.push((pick, radius));
    }
    (!out.is_empty()).then_some(out)
}

/// The picks `sel` of the fillet `f` with what they continue in (the rest of a straight edge cut in collinear pieces, and with
/// `propagate` the tangent chain), and the radius each pick carries of its own (`edges[i].radius`): a continuation has the
/// radius of the pick it continues.
fn with_continuations(body: &ck_topo::body::Body, state: &RegenState, f: &Feature, sel: Vec<(String, String, Vec3)>) -> (Vec<(String, String, Vec3)>, Vec<Option<f64>>) {
    let (sel, run) = collinear_run_from(body, sel);
    let (sel, chain) = if propagates(f) {
        propagate_tangent_from(body, sel)
    } else {
        let all = (0..sel.len()).collect();
        (sel, all)
    };
    let picks = f.raw.get("edges").and_then(|a| a.as_arr()).unwrap_or_default();
    let own = |i: usize| picks.get(i)?.get("radius").map(|x| crate::expr::eval_field(Some(x), &state.vars, f64::NAN).unwrap_or(f64::NAN));
    let radii = chain.iter().map(|&i| own(run[i])).collect();
    (sel, radii)
}

/// How many of [`plain_round_picks`]'s picks are the fillet's own (with their collinear runs): the rest are the ones
/// `propagate` added.
pub(crate) fn plain_round_seeds(body: &ck_topo::body::Body, f: &Feature) -> Option<usize> {
    let FeatureKind::Fillet { edges, .. } = &f.kind else { return None };
    Some(with_collinear_run(body, select_edges_in(body, edges).ok()?).len())
}

fn exec_fillet_inner(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let FeatureKind::Fillet { edges, .. } = &f.kind else { unreachable!() };
    let opts = parse_blend_opts(state, f, true)?;
    let _opts_guard = ck_ops::blend::build::BlendOptsGuard::new(opts);
    let _corner_guard = ck_ops::blend::build::CornerStyleGuard::new(corner_style_smooth(f)?);
    if let Some(t) = f.raw.get("filletType").and_then(|v| v.as_str()) {
        if t == "variable" {
            return exec_variable_fillet(br, state, f, edges);
        }
        if t == "fullRound" {
            return exec_full_round(br, f);
        }
        if t == "distances" {
            return exec_two_distance_fillet(br, state, f, edges);
        }
        return Err(FeatureError::new("unsupported").with("what", Json::Str(format!("fillet {t}"))));
    }
    let r = state.size(f, "radius", 0.0)?;
    if !(r > 0.0) || !r.is_finite() {
        return Err(FeatureError::new("invalidValue"));
    }
    let profile = fillet_profile(state, f)?;
    let sel = select_edges(br, edges)?;
    // a pick may carry its own `radius`; the feature's radius is the default
    let (sel, own) = with_continuations(br.body.as_ref().ok_or_else(|| FeatureError::new("missingEdge"))?, state, f, sel);
    // a profile the builders do not take for these edges is refused at once, from the table the `blendOptions` query reads
    if let Some(e) = br.body.as_ref().and_then(|b| profile_refusal(b, &sel, profile)) {
        return Err(e);
    }
    let radii: Vec<f64> = own.iter().map(|o| o.unwrap_or(r)).collect();
    if own.iter().any(Option::is_some) {
        if radii.iter().any(|x| !(*x > 0.0) || !x.is_finite()) {
            return Err(FeatureError::new("invalidValue"));
        }
        if radii.iter().any(|x| (x - radii[0]).abs() > 1e-12 * (1.0 + x.abs())) {
            if profile != ck_ops::blend::build::FilletProfile::Circular {
                return Err(FeatureError::new("unsupported").with("what", Json::Str("unequal radii with a fillet profile".into())));
            }
            let body = br.body.as_ref().ok_or_else(|| FeatureError::new("missingEdge"))?;
            br.spans.push(Span::leaf(fillet_label(&f.id, radii.iter().cloned().fold(0.0, f64::max), sel.len())));
            // mixed vertices first (a wall radius and a rim radius), else the per-edge builder
            let partial = opts.start_offset.is_some_and(|v| v > 0.0) || opts.end_offset.is_some_and(|v| v > 0.0);
            if profile == ck_ops::blend::build::FilletProfile::Circular && !partial {
                if let Some(res) = ck_ops::blend::spline_rim::try_mixed(body, &sel, &radii, false, &f.id, super::TOL) {
                    br.body = Some(res.map_err(blend_error)?);
                    return Ok(());
                }
            }
            let mixed = if profile == ck_ops::blend::build::FilletProfile::Circular && !partial { ck_ops::blend::mixed::fillet_mixed(body, &sel, &radii, &f.id, super::TOL) } else { None };
            ck_ops::blend::build::take_rounds_cross();
            let out = match mixed {
                Some(res) => res.map_err(blend_error)?,
                None => ck_ops::blend::build::fillet_unequal(body, &sel, &radii, &f.id, super::TOL).map_err(blend_error)?,
            };
            if !rounds_cross_warning(state, &f.id) {
                corner_warnings(state, &f.id, &out);
            }
            setback_warnings(state, &f.id, &opts);
            br.body = Some(out);
            return Ok(());
        }
    }
    let r = radii.first().copied().unwrap_or(r);
    let body = br.body.as_ref().ok_or_else(|| FeatureError::new("missingEdge"))?;
    br.spans.push(Span::leaf(fillet_label(&f.id, r, sel.len())));
    // two convex edges and a concave one at a vertex: the concave corner is filled first, the rim rolls round it
    if profile == ck_ops::blend::build::FilletProfile::Circular && opts.start_offset.is_none_or(|v| v <= 0.0) && opts.end_offset.is_none_or(|v| v <= 0.0) {
        if let Some(res) = ck_ops::blend::mixed::fillet_mixed(body, &sel, &vec![r; sel.len()], &f.id, super::TOL)
            .map(|res| res.and_then(|out| ck_ops::blend::validity::guard(body, &out, &sel, r, super::TOL).map(|_| out)))
        {
            match res {
                Ok(out) => {
                    setback_warnings(state, &f.id, &opts);
                    br.body = Some(out);
                    return Ok(());
                }
                Err(e) => {
                    let build = |radius: f64| {
                        ck_ops::blend::mixed::fillet_mixed(body, &sel, &vec![radius; sel.len()], &f.id, super::TOL)
                            .unwrap_or_else(|| Err(ck_ops::blend::BlendError::code("blendUnsupported")))
                    };
                    return Err(size_refusal(e, r, ck_check::validate(body, super::TOL).len(), body.num_faces(), body_scale(body), "radius", build));
                }
            }
        }
    }
    // every edge of a convex polytope rounded where no three-ball corner rule covers it (an octahedron, a pyramid's apex)
    if profile == ck_ops::blend::build::FilletProfile::Circular && !propagates(f) && opts.start_offset.is_none_or(|v| v <= 0.0) && opts.end_offset.is_none_or(|v| v <= 0.0) && opts.setback.is_none() {
        if let Some(res) = ck_ops::blend::polytope::round_all_edges(body, &sel, r, &f.id, super::TOL) {
            br.body = Some(res.map_err(blend_error)?);
            return Ok(());
        }
    }
    // (the eight edges of a box rounded at half its width: the full round with spherical ends, built on its own when the
    // ordinary builders refuse it as overlapping rounds; see box_full_round.rs)
    let circular = profile == ck_ops::blend::build::FilletProfile::Circular && opts.start_offset.is_none_or(|v| v <= 0.0) && opts.end_offset.is_none_or(|v| v <= 0.0) && opts.setback.is_none();
    let hold_edge = f.raw.get_bool("holdEdge") == Some(true) || f.raw.get_str("overflow") == Some("holdEdge");
    let build = |radius: f64| {
        if hold_edge && circular {
            if propagates(f) {
                return Err(ck_ops::blend::BlendError::detail(
                    "blendUnsupported",
                    "cliff-edge fillet does not support tangent propagation (propagate: true); pick a single straight edge",
                ));
            }
            if let Some(lim) = ck_ops::blend::cliff::largest_smooth_radius(body, &sel) {
                if radius >= lim * (1.0 - 1e-4) {
                    return ck_ops::blend::cliff::cliff_fillet(body, &sel, radius, &f.id, super::TOL);
                }
            } else {
                // `holdEdge: true` was explicitly requested on unsupported geometry (circular edge,
                // multi-edge selection, tapered wall, face with hole, etc.): refuse cleanly instead
                // of falling through to standard blend_edges which may produce wrong geometry.
                return ck_ops::blend::cliff::cliff_fillet(body, &sel, radius, &f.id, super::TOL);
            }
        }
        let spec = ck_ops::blend::build::Spec::Fillet(radius, profile);
        let plain = if propagates(f) {
            ck_ops::blend::build::blend_edges_tangent_chain(body, &sel, spec, &f.id, super::TOL)
        } else {
            ck_ops::blend::build::blend_edges(body, &sel, spec, &f.id, super::TOL)
        };
        match plain {
            Err(e) if circular && e.code == "blendOverflow" => {
                if hold_edge {
                    if propagates(f) {
                        return Err(ck_ops::blend::BlendError::detail(
                            "blendUnsupported",
                            "cliff-edge fillet does not support tangent propagation (propagate: true); pick a single straight edge",
                        ));
                    }
                    return ck_ops::blend::cliff::cliff_fillet(body, &sel, radius, &f.id, super::TOL);
                }
                match super::box_full_round::try_build(body, &sel, radius, &f.id, super::TOL) {
                    Some(super::box_full_round::Outcome::Built(out)) => Ok(out),
                    Some(super::box_full_round::Outcome::Refused(e2)) => Err(e2),
                    None => Err(e),
                }
            }
            x => x,
        }
    };
    ck_ops::blend::build::take_rounds_cross();
    ck_ops::blend::build::take_ran_off();
    ck_ops::blend::dispatch::reset_last_blend_ms();
    let mut out = match build(r) {
        Ok(out) => out,
        Err(e) if hold_edge && e.code == "blendUnsupported" => return Err(blend_error(e)),
        Err(e) => {
            // the picked edge is one piece of an edge the two faces share in several pieces (a junction curve split where
            // a surface's seam crosses it): its ends meet only the other pieces, so the round runs on along them
            let whole = if propagates(f) { None } else { whole_split_edges(body, &sel) };
            // (the completed selection is the one the user meant: when it too fails, its refusal is the one that names the
            // real limit, not the first try's, which stopped at the open end of the incomplete chain)
            let mut completed_err: Option<(ck_ops::blend::BlendError, Vec<(String, String, Vec3)>)> = None;
            let mut retry = None;
            if let Some(s2) = whole {
                match ck_ops::blend::build::blend_edges(body, &s2, ck_ops::blend::build::Spec::Fillet(r, profile), &f.id, super::TOL) {
                    Ok(out) => retry = Some(out),
                    Err(e2) => completed_err = Some((e2, s2)),
                }
            }
            let retry = retry.or_else(|| if propagates(f) || e.code != "blendOverflow" { None } else { swallowed_face_round(body, &sel, r, profile, &f.id) });
            match retry {
                Some(out) => out,
                None => {
                    // (a first try that built a round off its radius keeps that reason over a completed selection that only
                    // came apart)
                    if let Some((e2, s2)) = completed_err.filter(|(e2, _)| !(e.code == "blendRadiusMismatch" && e2.is_generic_failure())) {
                        let build2 = |radius: f64| ck_ops::blend::build::blend_edges(body, &s2, ck_ops::blend::build::Spec::Fillet(radius, profile), &f.id, super::TOL);
                        return Err(size_refusal(e2, r, ck_check::validate(body, super::TOL).len(), body.num_faces(), body_scale(body), "radius", build2));
                    }
                    return Err(size_refusal(e, r, ck_check::validate(body, super::TOL).len(), body.num_faces(), body_scale(body), "radius", build));
                }
            }
        }
    };
    // every edge of a convex polytope has one answer, the union of the balls: the rounds' body is held to it (under the
    // same exclusions as the polytope builder above)
    if circular && !propagates(f) {
        if let Some(exact) = ck_ops::blend::polytope::exact_if_wrong(body, &sel, r, &out, &f.id, super::TOL) {
            out = exact;
            // (built from the shrunk polytope: no round of it runs off a face)
            ck_ops::blend::build::take_ran_off();
        }
    }
    ran_off_warning(state, &f.id);
    rounds_cross_warning(state, &f.id);
    setback_warnings(state, &f.id, &opts);
    // two rounds meeting at the end of a concave edge left sharp: the ball swings round it (a horn torus), no mitre.
    // (With `propagate` too: a chain stops at a sharp corner, so it must not change what the corner is)
    if circular {
        let joined = ck_ops::blend::horn_corner::horn_fillet(body, &sel, r, propagates(f), &out, &f.id, super::TOL);
        if let Some(joined) = joined.map_err(|_| FeatureError::new(crate::regen::codes::FEATURE_BUDGET))? {
            out = joined;
            // (the second build's own notes are the first one's again)
            ck_ops::blend::build::take_ran_off();
            ck_ops::blend::build::take_rounds_cross();
            ck_ops::blend::build::take_setback_report();
        }
    }
    br.body = Some(out);
    Ok(())
}

/// `blendUnsupported` (with the plain reason of the table as its detail) when the conic, chordal or curvature `profile` is
/// not available for the picked edges (see `blend_options`); `None` for the circular profile and for what the builders take.
fn profile_refusal(body: &ck_topo::body::Body, sel: &[(String, String, Vec3)], profile: ck_ops::blend::build::FilletProfile) -> Option<FeatureError> {
    use super::blend_options::{facts, unsupported, BlendOpt};
    use ck_ops::blend::build::FilletProfile as P;
    let opt = match profile {
        P::Conic(_) => BlendOpt::FilletConic,
        P::Chord => BlendOpt::FilletChordal,
        P::Curvature(_) => BlendOpt::FilletCurvature,
        _ => return None,
    };
    let reason = unsupported(&facts(body, sel), opt)?;
    Some(blend_error(ck_ops::blend::BlendError {
        detail: Some(reason.to_string()),
        params: vec![("hint".into(), "use the circular profile, or pick the edges so that the option is available (the blendOptions query lists what is)".into())],
        ..ck_ops::blend::BlendError::code("blendUnsupported")
    }))
}

/// After a blend built: the warning `blendRanOffFace` with the `faces` a round or chamfer larger than the face it rolls onto
/// ran off (the blend was built on the faces continued, and what it took beyond them is cut from the body).
fn ran_off_warning(state: &mut RegenState, id: &str) {
    let faces = ck_ops::blend::build::take_ran_off();
    state.result.warnings.retain(|w| !(w.feature == id && w.error.code == "blendRanOffFace"));
    if faces.is_empty() {
        return;
    }
    let e = FeatureError::new("blendRanOffFace")
        .with("detail", Json::Str("the blend is larger than the face beside its edge, so it runs off that face; it is built as if the face went on, and the face is used up or cut back".into()))
        .with("faces", Json::Arr(faces.into_iter().map(Json::Str).collect()));
    state.result.warnings.push(crate::regen::RegenError { feature: id.to_string(), error: e });
}

/// After a fillet built: when its two rounds crossed (the two edges of one strip face, radii summing to more than the
/// strip's width, see ck-ops `blend::cross`), the warning `blendRoundsCross` with the strip's `width`, the `radii` and
/// `meetRadius` / `meetRadii`, the sizes at which the rounds would just meet tangentially. True when it warned.
fn rounds_cross_warning(state: &mut RegenState, id: &str) -> bool {
    let Some(c) = ck_ops::blend::build::take_rounds_cross() else { return false };
    let round = |x: f64| (x * 1e6).round() / 1e6;
    let [r1, r2] = c.radii;
    let mut e = FeatureError::new("blendRoundsCross")
        .with("detail", Json::Str("the two roundings are wider than the face between them, so they cross in a sharp edge".into()))
        .with("width", Json::Num(round(c.width)))
        .with("radii", Json::Arr(vec![Json::Num(round(r1)), Json::Num(round(r2))]));
    if (r1 - r2).abs() <= 1e-12 * (1.0 + r1) {
        e = e.with("meetRadius", Json::Num(round(c.width / 2.0)));
    } else {
        let k = c.width / (r1 + r2);
        e = e.with("meetRadii", Json::Arr(vec![Json::Num(round(r1 * k)), Json::Num(round(r2 * k))]));
    }
    state.result.warnings.retain(|w| !(w.feature == id && w.error.code == "blendRoundsCross"));
    state.result.warnings.push(crate::regen::RegenError { feature: id.to_string(), error: e });
    true
}

/// A circular fillet of radius `r` on edges given as (face, face, point) picks (the rib's free edge uses this: its edges
/// are found by their face names, not picked by a reference). Same builders and size refusals as `fillet`.
pub fn fillet_picks(br: &mut Brep, id: &str, sel: &[(String, String, Vec3)], r: f64) -> Result<(), FeatureError> {
    let body = br.body.as_ref().ok_or_else(|| FeatureError::new("missingEdge"))?;
    br.spans.push(Span::leaf(fillet_label(id, r, sel.len())));
    if let Some(res) = ck_ops::blend::mixed::fillet_mixed(body, sel, &vec![r; sel.len()], id, super::TOL) {
        return match res {
            Ok(out) => {
                br.body = Some(out);
                Ok(())
            }
            Err(e) => {
                let build = |radius: f64| {
                    ck_ops::blend::mixed::fillet_mixed(body, sel, &vec![radius; sel.len()], id, super::TOL)
                        .unwrap_or_else(|| Err(ck_ops::blend::BlendError::code("blendUnsupported")))
                };
                Err(size_refusal(e, r, ck_check::validate(body, super::TOL).len(), body.num_faces(), body_scale(body), "radius", build))
            }
        };
    }
    let build = |radius: f64| ck_ops::blend::build::blend_edges(body, sel, ck_ops::blend::build::Spec::Fillet(radius, ck_ops::blend::build::FilletProfile::Circular), id, super::TOL);
    ck_ops::blend::dispatch::reset_last_blend_ms();
    let out = build(r).map_err(|e| size_refusal(e, r, ck_check::validate(body, super::TOL).len(), body.num_faces(), body_scale(body), "radius", build))?;
    br.body = Some(out);
    Ok(())
}

/// `cornerNotTangent` warning: two blend faces of feature `id` that meet along an edge (the mitre of
/// blends that end at a shared vertex with different radii) with a normal jump of more than half a
/// degree; `deviation` is the largest jump in degrees.
fn corner_warnings(state: &mut RegenState, id: &str, out: &ck_topo::body::Body) {
    let prefix = format!("{id}.B");
    let mut worst = 0.0f64;
    for e in out.edge_ids() {
        let fs = out.edge_faces(e);
        if fs.len() != 2 || !fs.iter().all(|&x| out.face_id_str(x).starts_with(&prefix)) {
            continue;
        }
        let ed = out.edge(e);
        for t in [0.25, 0.5, 0.75] {
            let p = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * t);
            let n: Vec<Vec3> = fs
                .iter()
                .map(|&x| {
                    let (u, v) = out.face(x).surface.closest_param(p);
                    out.outward_normal(x, u, v).normalize()
                })
                .collect();
            worst = worst.max(n[0].dot(n[1]).clamp(-1.0, 1.0).acos().to_degrees());
        }
    }
    state.result.warnings.retain(|w| !(w.feature == id && w.error.code == "cornerNotTangent"));
    if worst > 0.5 {
        let e = FeatureError::new("cornerNotTangent").with("deviation", Json::Num((worst * 100.0).round() / 100.0));
        state.result.warnings.push(crate::regen::RegenError { feature: id.to_string(), error: e });
    }
}

/// Oracle (box probes, bracket F12): the blend's touched faces list the
/// edge's two faces with the one whose loop runs the edge FORWARD first,
/// whatever the selection order (`["F2.S.e8","F2.S.e9"]` -> e9, e8).
/// ck-ops keeps the selection order, so normalise it here.
pub(crate) fn forward_first(b: &ck_topo::body::Body, fa: &str, fb: &str, at: Vec3) -> (String, String, Vec3) {
    let keep = (fa.to_string(), fb.to_string(), at);
    let Some(e) = ck_ops::blend::build::find_edge(b, fa, fb, at) else { return keep };
    let fwd = b.edge_coedges(e).into_iter().find(|&c| !b.coedge(c).rev).map(|c| b.coedge_face(c));
    match (fwd, b.find_face(fb)) {
        (Some(f), Some(g)) if f == g => (fb.to_string(), fa.to_string(), at),
        _ => keep,
    }
}

fn first_edge_mid(b: &ck_topo::body::Body, fa: &str, fb: &str) -> Option<Vec3> {
    let (f, g) = (b.find_face(fa)?, b.find_face(fb)?);
    b.edge_ids()
        .find(|&e| {
            let fs = b.edge_faces(e);
            fs.len() == 2 && fs.contains(&f) && fs.contains(&g)
        })
        .map(|e| b.edge_mid(e))
}

/// `chamferType: "vertex"`: the corner nearest `at` (feature `at`, else the
/// first edge's pick point) is cut by the plane through the points at
/// `distance` / `distance2` / `distance3` (defaults: `distance`) along the
/// vertex's edges in arena order. No `Chamfer(..)` span (oracle trace).
fn exec_vertex_chamfer(br: &mut Brep, state: &mut RegenState, f: &Feature, edges: &[crate::EdgeRef]) -> Result<(), FeatureError> {
    let d1 = state.size(f, "distance", 0.0)?;
    let d2 = if f.raw.get("distance2").is_some() { state.num(f, "distance2", d1)? } else { d1 };
    let d3 = if f.raw.get("distance3").is_some() { state.num(f, "distance3", d1)? } else { d1 };
    let at = f
        .raw
        .get("at")
        .and_then(|a| a.as_arr())
        .and_then(|a| (a.len() == 3).then(|| Vec3::new(a[0].as_f64().unwrap_or(0.0), a[1].as_f64().unwrap_or(0.0), a[2].as_f64().unwrap_or(0.0))))
        .or_else(|| edges.first().and_then(|e| e.at).map(|p| Vec3::new(p[0], p[1], p[2])));
    let Some(at) = at else { return Err(FeatureError::new("missingReference")) };
    if [d1, d2, d3].iter().any(|d| !(*d > 0.0) || !d.is_finite()) {
        return Err(FeatureError::new("invalidValue"));
    }
    let Some(body) = br.body.as_ref() else { return Err(FeatureError::new("missingReference")) };
    // `distance` at `d` (and `distance2` / `distance3` with it where they are not given)
    let (own2, own3) = (f.raw.get("distance2").is_some(), f.raw.get("distance3").is_some());
    let build = |d: f64| ck_ops::blend::vertex::chamfer_vertex(body, at, [d, if own2 { d2 } else { d }, if own3 { d3 } else { d }], &f.id, super::TOL);
    let out = build(d1).map_err(|e| quick_size_refusal(e, d1, body, "distance", build))?;
    br.body = Some(out);
    Ok(())
}

/// Close `sel` under straight collinear continuation: a straight edge picked for a fillet or chamfer whose line goes on
/// in another straight edge between the same two planes (the planes may be two coplanar faces: a mirrored sketch, a split
/// line or a sketch vertex on the line cut the wall, or the cap beside it, in two) is one edge to the user, so the whole
/// run is rounded, whichever piece was picked and with or without `propagate`. New picks are `(face a, face b,
/// midpoint)` in the order the edge lists its faces.
pub(crate) fn with_collinear_run(body: &ck_topo::body::Body, sel: Vec<(String, String, Vec3)>) -> Vec<(String, String, Vec3)> {
    collinear_run_from(body, sel).0
}

/// [`with_collinear_run`], and for each pick of the result the index in `sel` of the pick it continues (or is).
fn collinear_run_from(body: &ck_topo::body::Body, sel: Vec<(String, String, Vec3)>) -> (Vec<(String, String, Vec3)>, Vec<usize>) {
    use ck_geom::curve::Curve;
    use ck_topo::body::EdgeId;
    let mut from: Vec<usize> = (0..sel.len()).collect();
    let (mut run, mut whose): (Vec<EdgeId>, Vec<usize>) = sel.iter().enumerate().filter_map(|(i, (a, b, at))| Some((ck_ops::blend::build::find_edge(body, a, b, *at)?, i))).unzip();
    let mut out = sel;
    let line_dir = |e: EdgeId| -> Option<Vec3> {
        let ed = body.edge(e);
        if !matches!(ed.curve, Curve::Line { .. }) || ed.v0 == ed.v1 {
            return None;
        }
        let d = body.vertex(ed.v1).p - body.vertex(ed.v0).p;
        (d.len() > 1e-12).then(|| d.normalize())
    };
    // the same plane (a face against itself, or two planar faces that touch in a common vertex with parallel normals)
    let same_plane = |f: ck_topo::body::FaceId, g: ck_topo::body::FaceId| {
        f == g
            || (matches!(body.face(f).surface, ck_geom::surface::Surface::Plane { .. })
                && matches!(body.face(g).surface, ck_geom::surface::Surface::Plane { .. })
                && body.planar_normal(f).normalize().dot(body.planar_normal(g).normalize()) > 1.0 - 1e-9)
    };
    let mut i = 0;
    while i < run.len() {
        let (e, pick) = (run[i], whose[i]);
        i += 1;
        let Some(d) = line_dir(e) else { continue };
        let fe = body.edge_faces(e);
        if fe.len() != 2 {
            continue;
        }
        let ed = body.edge(e);
        for v in [ed.v0, ed.v1] {
            let cands: Vec<EdgeId> = body.edge_ids().filter(|&x| x != e && !run.contains(&x) && (body.edge(x).v0 == v || body.edge(x).v1 == v)).collect();
            for x in cands {
                let Some(dx) = line_dir(x) else { continue };
                let fx = body.edge_faces(x);
                if fx.len() != 2 || d.cross(dx).len() > 1e-9 {
                    continue;
                }
                // the faces must pair up, one for one, in the same planes (and the edge must touch the vertex of both)
                let pairs = (same_plane(fe[0], fx[0]) && same_plane(fe[1], fx[1])) || (same_plane(fe[0], fx[1]) && same_plane(fe[1], fx[0]));
                // (coplanar walls only count when the planes pass through the shared vertex: the vertex lies on both edges)
                if !pairs {
                    continue;
                }
                let edx = body.edge(x);
                let mid = edx.curve.eval(0.5 * (edx.t0 + edx.t1));
                out.push((body.face_id_str(fx[0]), body.face_id_str(fx[1]), mid));
                run.push(x);
                from.push(pick);
                whose.push(pick);
            }
        }
    }
    (out, from)
}

/// Two picked edges on either side of one narrow face whose rounds overlap across it (a corner broken by a flat too narrow
/// for the ball to touch): the ball rolls past the flat, so the result is the corner without the flat (the flat deleted, its
/// two neighbours run on to meet) rounded along the edge they then share. Accepted only when the flat lies wholly outside
/// that result, i.e. the round takes the whole flat away. `None` otherwise.
fn swallowed_face_round(
    body: &ck_topo::body::Body,
    sel: &[(String, String, Vec3)],
    r: f64,
    profile: ck_ops::blend::build::FilletProfile,
    id: &str,
) -> Option<ck_topo::body::Body> {
    if sel.len() != 2 {
        return None;
    }
    let ((a0, a1, pa), (b0, b1, pb)) = (&sel[0], &sel[1]);
    // the face both picks share is the narrow one; the other two are its neighbours
    let (flat, na, nb) = if a0 == b0 {
        (a0, a1, b1)
    } else if a0 == b1 {
        (a0, a1, b0)
    } else if a1 == b0 {
        (a1, a0, b1)
    } else if a1 == b1 {
        (a1, a0, b0)
    } else {
        return None;
    };
    if na == nb {
        return None;
    }
    let fid = body.find_face(flat)?;
    let healed = super::delete_face_heal::heal_faces(body, &[fid]).ok()?;
    let at = (*pa + *pb).scale(0.5);
    let out = ck_ops::blend::build::blend_edges(&healed, &[(na.clone(), nb.clone(), at)], ck_ops::blend::build::Spec::Fillet(r, profile), id, super::TOL).ok()?;
    // every corner of the flat and its middle lie outside the rounded corner
    if !matches!(body.face(fid).surface, ck_geom::surface::Surface::Plane { .. }) {
        return None;
    }
    let mut pts: Vec<Vec3> = body.face(fid).loops.iter().flat_map(|&l| body.lp(l).coedges.iter().map(|&c| body.vertex(body.coedge_start(c)).p).collect::<Vec<_>>()).collect();
    if pts.is_empty() {
        return None;
    }
    let c = pts.iter().fold(Vec3::ZERO, |s, p| s + *p).scale(1.0 / pts.len() as f64);
    pts.push(c);
    let n = body.planar_normal(fid);
    let solid = ck_ops::boolean::classify::Solid::new(&out, super::TOL);
    pts.iter().all(|&p| matches!(solid.classify(p, n), ck_ops::boolean::classify::Class::Out)).then_some(out)
}

/// `sel` with the rest of every picked edge that the same two faces share in several pieces: at an end of a picked edge
/// where nothing meets but one more edge between the same two faces, that edge joins (and so on round). `None` when no
/// edge joins.
pub fn whole_split_edges(body: &ck_topo::body::Body, sel: &[(String, String, Vec3)]) -> Option<Vec<(String, String, Vec3)>> {
    use ck_topo::body::EdgeId;
    let mut out = sel.to_vec();
    let mut chain: Vec<EdgeId> = sel.iter().filter_map(|(a, b, at)| ck_ops::blend::build::find_edge(body, a, b, *at)).collect();
    let picked = chain.len();
    let mut i = 0;
    while i < chain.len() {
        let e = chain[i];
        i += 1;
        let mut fe = body.edge_faces(e);
        fe.sort();
        if fe.len() != 2 || fe[0] == fe[1] {
            continue;
        }
        let ed = body.edge(e);
        for v in [ed.v0, ed.v1] {
            // (the seam of a cylinder or cone that ends at the vertex is no continuation of the edge: a junction curve split
            // where the seam crosses it has the seam edge at the split vertex too)
            let at: Vec<EdgeId> = body.edge_ids().filter(|&x| x != e && !body.is_seam(x) && (body.edge(x).v0 == v || body.edge(x).v1 == v)).collect();
            let same = |x: EdgeId| {
                let mut f2 = body.edge_faces(x);
                f2.sort();
                f2 == fe
            };
            if at.len() != 1 || !same(at[0]) || chain.contains(&at[0]) {
                continue;
            }
            let ed2 = body.edge(at[0]);
            let mid = ed2.curve.eval(0.5 * (ed2.t0 + ed2.t1));
            out.push((body.face_id_str(fe[0]), body.face_id_str(fe[1]), mid));
            chain.push(at[0]);
        }
    }
    (chain.len() > picked).then_some(out)
}

/// `propagate: true` on a fillet or chamfer: the selection grows along edges that continue the picked
/// ones tangentially (OCCT does this for every selected edge).
pub(crate) fn propagates(f: &Feature) -> bool {
    f.raw.get("propagate").and_then(|v| v.as_bool()).unwrap_or(false)
}

/// Close `sel` under tangent continuation: at a vertex of a selected edge, an unselected edge that
/// shares a face with it (both, for the other half of a seam-split ring) and leaves in the same direction (parallel tangents) joins the
/// selection. New picks are `(face a, face b, midpoint)` in the order the edge lists its faces.
pub(crate) fn propagate_tangent(body: &ck_topo::body::Body, sel: Vec<(String, String, Vec3)>) -> Vec<(String, String, Vec3)> {
    propagate_tangent_from(body, sel).0
}

/// [`propagate_tangent`], and for each pick of the result the index in `sel` of the pick it continues (or is).
fn propagate_tangent_from(body: &ck_topo::body::Body, sel: Vec<(String, String, Vec3)>) -> (Vec<(String, String, Vec3)>, Vec<usize>) {
    use ck_topo::body::EdgeId;
    let mut from: Vec<usize> = (0..sel.len()).collect();
    let (mut chain, mut whose): (Vec<EdgeId>, Vec<usize>) = sel.iter().enumerate().filter_map(|(i, (a, b, at))| Some((ck_ops::blend::build::find_edge(body, a, b, *at)?, i))).unzip();
    let mut out = sel;
    let tangent_at = |e: EdgeId, v: ck_topo::body::VertexId| -> Option<Vec3> {
        let ed = body.edge(e);
        if ed.v0 == ed.v1 {
            return None;
        }
        let t = if ed.v0 == v { ed.t0 } else { ed.t1 };
        let d = ed.curve.tangent(t);
        (d.len() > 1e-12).then(|| d.normalize())
    };
    let mut i = 0;
    while i < chain.len() {
        let (e, pick) = (chain[i], whose[i]);
        i += 1;
        let ed = body.edge(e);
        let fe = body.edge_faces(e);
        for v in [ed.v0, ed.v1] {
            let Some(t0) = tangent_at(e, v) else { continue };
            let cands: Vec<EdgeId> = body.edge_ids().filter(|&x| x != e && !chain.contains(&x) && (body.edge(x).v0 == v || body.edge(x).v1 == v)).collect();
            for e2 in cands {
                let f2 = body.edge_faces(e2);
                let shared = f2.iter().filter(|f| fe.contains(f)).count();
                let both_arcs = matches!(ed.curve, ck_geom::curve::Curve::Circle { .. }) && matches!(body.edge(e2).curve, ck_geom::curve::Curve::Circle { .. });
                // (no face in common is the next half of a wall split in two at its seam: both faces carry on smoothly)
                let split_skin = shared == 0 && f2.len() == 2 && fe.len() == 2 && ck_ops::blend::freeform::continues_smoothly(body, [fe[0], fe[1]], [f2[0], f2[1]]).is_some();
                // (the other piece of an edge the same two faces share in several pieces, a junction curve split where a seam crosses
                // it: its tangent at the shared vertex is that of the pick)
                let other_piece = shared == 2 && f2.len() == 2 && fe.len() == 2 && !both_arcs && !body.is_seam(e2) && {
                    let (mut a, mut b) = (f2.clone(), fe.clone());
                    a.sort();
                    b.sort();
                    a == b && a[0] != a[1]
                };
                if f2.len() != 2 || (shared == 0 && !split_skin) || (shared == 2 && !both_arcs && !other_piece) {
                    continue;
                }
                let Some(t1) = tangent_at(e2, v) else { continue };
                // (the two halves of a split skin meet where a closed spline closes: its end tangents agree only to about 1e-4)
                if t0.cross(t1).len() > (if split_skin { 1e-3 } else { 1e-6 }) {
                    continue;
                }
                let ed2 = body.edge(e2);
                let mid = ed2.curve.eval(0.5 * (ed2.t0 + ed2.t1));
                out.push((body.face_id_str(f2[0]), body.face_id_str(f2[1]), mid));
                chain.push(e2);
                from.push(pick);
                whose.push(pick);
            }
        }
    }
    (out, from)
}
