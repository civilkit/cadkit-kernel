//! `loft` (ck-model/src/features/loft.rs): sketches -> ck-ops loft.
//!
//! Check order (oracle probes):
//! 1. every `sketches` entry names a regenerated sketch (`missingSketch`);
//! 2. fewer than two sketches -> `loftProfiles`;
//! 3. per sketch, in order: a solid loft needs a region (a non-finite point
//!    is `invalidValue {point, detail, hint}` first, see
//!    [`crate::features::extrude::finite_points`]; none ->
//!    `noClosedProfile`, several -> `loftProfile`; islands are ignored);
//!    a surface loft takes one region (closed profile) or, with no region,
//!    the sketch's curves as ONE open chain (anything else ->
//!    `loftProfile`; an empty sketch too);
//! 4. a solid loft whose sections carry inner loops is hollow: the tool is
//!    the loft of the outer loops minus the loft of the matching inner
//!    loops (`region.holes`, matched to the previous section by centroid;
//!    a point section contributes its apex to every hole loft). Sections
//!    with a region must all carry the same number of inner loops, else
//!    `loftProfile {detail, hint}` (a solid built from the outer loops
//!    alone drops the holes: issue #1184);
//! 5. ck-ops: mixed open / closed (`loftProfileOpen`), all profiles in one
//!    plane (`loftProfiles`), `loftProfileNotPlanar`, `loftFailed`;
//!    the `nothingToCut` of a solid `cut` without a body comes after the
//!    profile checks (and before the geometry).
//!
//! `op` is ignored for `surface: true`. A solid loft joins the body like an
//! extrude (`op: "cut"` subtracts).
//!
//! A sketch holding exactly ONE point entity (no other non-construction
//! entity) is a point (apex) section: only the first and/or last sketch may
//! be one; the loft converges to that point (no cap there; guides, surface
//! lofts and a point in the middle are `loftFailed`).
//!
//! `centreLine {sketch}`: the loft follows a planar open chain (hulls, bottles, ducts, handles); see
//! [`check_centre_line`] and ck-ops `loft::centre` (a moving frame carries the sections; a straight chain is a
//! no-op; the frame turns at each profile so the matched sections line up). Refusals: `loftCentreLineInvalid`, `Kink`, `Reach`, `Tight`, `Apex`, `Guides`, each with `detail` + `hint`.
//! `centreLine {curve}` (or `{kind:"curve", id}`): a curve feature as the spine (compositeCurve joining curves of
//! several sketches, sketch3d, helix, editCurve, projectCurve, offsetCurve), also non-planar: a planar one uses the
//! planar frame of a sketch chain, a space curve carries the sections on a rotation-minimising frame
//! ([`curve_centre_line`]); both turn the frame at each profile so the matched sections line up. An id that is no curve feature is `missingReference {field, name, detail, hint}`; a closed
//! curve `loftCentreLineInvalid`; a corner between its pieces `loftCentreLineKink`.
//!
//! `guides[]`: items `{sketch}` (an open chain of one sketch) or `{curve}` / `{kind:"curve", id}` (a curve feature,
//! [`curve_guide`]); `edges` guides stay `loftGuideInvalid`.
//!
//! A `sketches` entry may also be a flat body face, `{"kind":"face","id":"F2.C1"}`: its outline is the section (see
//! [`face_section`], [`check_face_pair`]). `twist` (degrees or `"auto"`, see [`twist_of`]) builds the spiral loft of ck-ops
//! `loft::spiral`, which returns a body only when its measured volume matches the integral of the section area.
//!
//! Wire: `markers[] = [id, {loops, starts, guided, tension}]` with `loops`
//! = per sketch, 16 samples per profile piece in sketch order
//! (`{p: [x,y,z], f: arc fraction}`), `starts` = the matched start point of
//! every profile, `guided: false`, `tension: []`. A surface loft registers
//! as a sheet (`surfaces[]`), not in `body`.

use super::{Brep, FeatureKind, Op};
use crate::regen::{codes, FeatureError, RegenState, SketchResult};
use crate::sketch::profile::{open_chain, Seg};
use crate::Feature;
use ck_geom::{Frame, Vec3};
use ck_json::Json;
use ck_ops::loft::{loft, LoftError, LoftOpts, ProfileIn, SegIn};

use ck_topo::make::curve2_to_3d;

pub const LOFT_PROFILE: &str = "loftProfile";

fn v3(p: Vec3) -> Json {
    Json::Arr(vec![Json::Num(p.x), Json::Num(p.y), Json::Num(p.z)])
}

fn err(e: LoftError) -> FeatureError {
    let mut fe = FeatureError::new(&e.code);
    // `loftFailed` never leaves with empty params: a missing detail / hint gets a generic one
    let failed = e.code == ck_ops::loft::FAILED;
    let detail = e.detail.or_else(|| failed.then(|| "the loft could not be built from these sections".to_string()));
    let hint = e.hint.or_else(|| failed.then(|| "simplify the sections (the same number of points in every section, no nearly-coincident points) or add intermediate sections".to_string()));
    if let Some(d) = detail {
        fe = fe.with("detail", Json::Str(d));
    }
    if let Some(h) = hint {
        fe = fe.with("hint", Json::Str(h));
    }
    fe
}

/// World-space pieces of a sketch loop / chain.
fn segs_in(sk: &SketchResult, segs: &[Seg]) -> Result<Vec<SegIn>, FeatureError> {
    let mut out = vec![];
    for s in segs {
        let ps = super::extrude::profile_seg(s)?;
        let curve = curve2_to_3d(&sk.frame, &ps.curve, Vec3::new(0.0, 0.0, 0.0));
        out.push(SegIn { tag: ps.tag, curve, t0: ps.t0, t1: ps.t1, rev: ps.rev });
    }
    Ok(out)
}

/// A sketch that holds exactly one point entity (and no other real curve) is a
/// point (apex) section: its world position.
fn point_of(sk: &SketchResult) -> Option<Vec3> {
    use crate::sketch::SketchEntity;
    let mut pts = sk.sketch.entities.iter().filter_map(|e| match e {
        SketchEntity::Point { p, .. } => Some(Some(p)),
        e if e.construction() => None,
        _ => Some(None),
    });
    let first = pts.next()??;
    if pts.next().is_some() {
        return None;
    }
    let [x, y] = sk.sketch.point_xy(first)?;
    Some(sk.frame.o + sk.frame.x * x + sk.frame.y * y)
}

/// Why a sketch with points finds no outline when its points all lie closer together than the sketch tells points apart
/// where they are: the regions merge points within 1e-8 of their distance from the sketch origin (at least
/// `CLOSE_GAP`), so a 2e-5 mm square 15000 mm from the origin is one point. None otherwise.
fn below_resolution(sk: &SketchResult) -> Option<String> {
    let pts = &sk.sketch.points;
    if pts.len() < 2 {
        return None;
    }
    let (mut lo, mut hi, mut far) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2], 0.0f64);
    for p in pts {
        lo = [lo[0].min(p.x), lo[1].min(p.y)];
        hi = [hi[0].max(p.x), hi[1].max(p.y)];
        far = far.max(p.x.abs()).max(p.y.abs());
    }
    let span = (hi[0] - lo[0]).hypot(hi[1] - lo[1]);
    let res = (1e-8 * far).max(crate::sketch::profile::CLOSE_GAP);
    (span > 0.0 && span <= 2.0 * res).then(|| {
        format!("the outline spans {span:.1e} mm, which is below what the sketch tells apart {far:.0} mm from its origin ({res:.1e} mm), so its corners merge into one point; draw it on a plane whose origin is near it, or larger")
    })
}

/// The profile of one sketch (see the module header for the rules).
fn profile_of(sk: &SketchResult, surface: bool) -> Result<(ProfileIn, Vec<Seg>), FeatureError> {
    super::extrude::finite_points(sk)?;
    let regions = &sk.profiles.regions;
    if regions.len() > 1 {
        return Err(FeatureError::new(LOFT_PROFILE));
    }
    if regions.is_empty() {
        if let Some(apex) = point_of(sk) {
            // a point section: no pieces, the apex is the frame origin (see ck_ops::loft)
            return Ok((ProfileIn { frame: Frame { o: apex, ..sk.frame }, closed: true, segs: vec![] }, vec![]));
        }
    }
    if let Some(r) = regions.first() {
        let segs = &r.outer;
        return Ok((ProfileIn { frame: sk.frame, closed: true, segs: segs_in(sk, segs)? }, segs.clone()));
    }
    if !surface {
        let e = FeatureError::new(codes::NO_CLOSED_PROFILE);
        return Err(match below_resolution(sk) {
            Some(d) => e.with("detail", Json::Str(d)),
            None => e,
        });
    }
    let chain = open_chain(&sk.sketch).ok_or_else(|| FeatureError::new(LOFT_PROFILE))?;
    Ok((ProfileIn { frame: sk.frame, closed: false, segs: segs_in(sk, &chain)? }, chain))
}

/// One `sketches` entry: a sketch id (string), or a planar body face `{"kind":"face","id":"F2.C1"}` (an `at` point picks the
/// piece of a face a later feature cut in two, as elsewhere).
enum Section {
    Sketch(SketchResult),
    Face { id: String, profile: ProfileIn },
}

fn bad_face(id: &str, detail: String, hint: &str) -> FeatureError {
    FeatureError::new(LOFT_PROFILE).with("face", Json::Str(id.into())).with("detail", Json::Str(detail)).with("hint", Json::Str(hint.into()))
}

/// The outline of a planar body face as a loft section: its outer loop in loop order (counter-clockwise about the face's
/// outward normal, which is the section frame's `z`). Refused: a face that does not exist (`missingReference`), that is not
/// a plane (`loftProfileNotPlanar`), that has holes or an edge curve the loft cannot take (`loftProfile`).
fn face_section(br: &Brep, entry: &Json) -> Result<(String, ProfileIn), FeatureError> {
    let id = entry.get_str("id").unwrap_or("").to_string();
    let missing = || FeatureError::new(codes::MISSING_REFERENCE).with("field", Json::Str("sketches".into())).with("name", Json::Str(id.clone()));
    let at = entry.get("at").and_then(|a| a.as_arr()).filter(|a| a.len() == 3).and_then(|a| Some(Vec3::new(a[0].as_f64()?, a[1].as_f64()?, a[2].as_f64()?)));
    let body = br.body.as_ref().ok_or_else(missing)?;
    let (fid, _) = super::extrude::resolve_face(body, &id, at).ok_or_else(missing)?;
    let face = body.face(fid);
    let ck_geom::surface::Surface::Plane { frame } = &face.surface else {
        return Err(FeatureError::new(ck_ops::loft::PROFILE_NOT_PLANAR)
            .with("face", Json::Str(id.clone()))
            .with("detail", Json::Str(format!("the face {id} is not flat")))
            .with("hint", Json::Str("pick a flat face, or sketch the section on a plane".into())));
    };
    let loops: Vec<_> = face.loops.iter().copied().filter(|&l| body.lp(l).alive).collect();
    if loops.len() != 1 {
        return Err(bad_face(&id, format!("the face {id} has {} hole(s); a face section takes its outline only", loops.len().saturating_sub(1)), "pick a face without holes, or sketch the outline on the face and loft the sketch"));
    }
    let mut segs = vec![];
    for (i, &c) in body.lp(loops[0]).coedges.iter().enumerate() {
        let ce = body.coedge(c);
        let e = body.edge(ce.edge);
        if ck_ops::loft::stations::geom_of(&e.curve, e.t0, e.t1, ce.rev).is_none() {
            return Err(bad_face(&id, format!("an edge of the face {id} is a kind of curve a loft section cannot take"), "pick a face bounded by lines, arcs, circles, ellipses or splines, or sketch the outline on the face"));
        }
        segs.push(SegIn { tag: format!("e{}", i + 1), curve: e.curve.clone(), t0: e.t0, t1: e.t1, rev: ce.rev });
    }
    if segs.is_empty() {
        return Err(bad_face(&id, format!("the face {id} has no edges"), "pick a face with an outline"));
    }
    let z = body.planar_normal(fid);
    let x = (frame.x - z * frame.x.dot(z)).normalize();
    Ok((id, ProfileIn { frame: Frame { o: frame.o, x, y: z.cross(x), z }, closed: true, segs }))
}

/// Face sections next to each other must stand apart: neither may touch or cross the other (one of them lies wholly on one
/// side of the other's plane), they must not be the same face, and for a loft that adds material each face must look toward
/// the other (its outward normal points at the other section), else the loft would run back through its own solid.
fn check_face_pair(a: (&ProfileIn, Option<&str>), b: (&ProfileIn, Option<&str>), adds: bool) -> Result<(), FeatureError> {
    let (sa, sb) = (ck_ops::loft::marker_samples(a.0), ck_ops::loft::marker_samples(b.0));
    let name = |s: Option<&str>, p: &ProfileIn| s.map(|s| format!("the face {s}")).unwrap_or_else(|| format!("the section at {:.3?}", [p.frame.o.x, p.frame.o.y, p.frame.o.z]));
    let (na, nb) = (name(a.1, a.0), name(b.1, b.0));
    let face = a.1.or(b.1).unwrap_or("");
    if a.1.is_some() && a.1 == b.1 {
        return Err(bad_face(face, format!("{na} is picked twice in a row"), "pick two different faces"));
    }
    let size = sa.iter().chain(sb.iter()).fold(0.0f64, |m, (p, _)| m.max(p.dist(sa[0].0)));
    let tol = 1e-6 * size.max(1.0);
    let apart = |pts: &[(Vec3, f64)], pl: &ProfileIn| {
        let ds: Vec<f64> = pts.iter().map(|(p, _)| (*p - pl.frame.o).dot(pl.frame.z)).collect();
        ds.iter().all(|&d| d > tol) || ds.iter().all(|&d| d < -tol)
    };
    if !apart(&sa, b.0) && !apart(&sb, a.0) {
        return Err(bad_face(face, format!("{na} and {nb} touch or cross each other; a loft needs a gap between its sections"), "pick faces that stand apart, with space between them for the loft"));
    }
    if adds {
        let mean = |pts: &[(Vec3, f64)]| pts.iter().fold(Vec3::new(0.0, 0.0, 0.0), |m, (p, _)| m + *p) / pts.len().max(1) as f64;
        let (ca, cb) = (mean(&sa), mean(&sb));
        for (s, p, me, other) in [(a.1, a.0, ca, cb), (b.1, b.0, cb, ca)] {
            if let Some(s) = s {
                if (other - me).dot(p.frame.z) <= tol {
                    return Err(bad_face(s, format!("the face {s} looks away from the other section, so the loft would run back through its own solid"), "pick the face on the side that looks toward the other section"));
                }
            }
        }
    }
    Ok(())
}

/// The inner loops of the section's region (the `region.holes` of
/// [`profile_of`]'s region, world space): one closed `ProfileIn` per hole,
/// in region order. A sketch without a region (an apex section) has none.
fn hole_profiles_of(sk: &SketchResult) -> Result<Vec<ProfileIn>, FeatureError> {
    let Some(r) = sk.profiles.regions.first() else { return Ok(vec![]) };
    let mut out = vec![];
    for h in &r.holes {
        out.push(ProfileIn { frame: sk.frame, closed: true, segs: segs_in(sk, h)? });
    }
    Ok(out)
}

/// Mean of the loop's segment start points (world): which hole of the
/// previous section a loop follows.
fn loop_centroid(p: &ProfileIn) -> Vec3 {
    if p.segs.is_empty() {
        return p.frame.o;
    }
    let mut c = Vec3::new(0.0, 0.0, 0.0);
    let mut n = 0;
    for s in &p.segs {
        if let Some(g) = ck_ops::loft::stations::geom_of(&s.curve, s.t0, s.t1, s.rev) {
            c = c + g.start();
            n += 1;
        }
    }
    if n == 0 { p.frame.o } else { c / n as f64 }
}

/// Put this section's holes in the previous section's hole order (greedy
/// nearest centroid, unique): the classifier lists a region's inner loops
/// in geometric order, which need not follow the same hole across sections.
fn order_holes(prev: &[Vec3], cur: &mut [ProfileIn]) {
    let n = cur.len();
    if n < 2 || prev.len() != n {
        return;
    }
    let cents: Vec<Vec3> = cur.iter().map(loop_centroid).collect();
    let mut pairs: Vec<(f64, usize, usize)> = vec![];
    for i in 0..n {
        for j in 0..n {
            pairs.push((prev[i].dist2(cents[j]), i, j));
        }
    }
    pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut taken = vec![false; n];
    let mut order = vec![0usize; n];
    let mut got = vec![false; n];
    for (_, i, j) in pairs {
        if !got[i] && !taken[j] {
            order[i] = j;
            got[i] = true;
            taken[j] = true;
        }
    }
    if got.iter().all(|&g| g) {
        let old: Vec<ProfileIn> = cur.to_vec();
        for (i, &j) in order.iter().enumerate() {
            cur[i] = old[j].clone();
        }
    }
}

/// `{p, f}` samples of one profile (see [`ck_ops::loft::marker_samples`]).
fn loop_samples(p: &ProfileIn) -> Json {
    if ck_ops::loft::is_point_profile(p) {
        return Json::Arr(vec![Json::Obj(vec![("p".into(), v3(p.frame.o)), ("f".into(), Json::Num(0.0))])]);
    }
    Json::Arr(
        ck_ops::loft::marker_samples(p)
            .into_iter()
            .map(|(pt, f)| Json::Obj(vec![("p".into(), v3(pt)), ("f".into(), Json::Num(f))]))
            .collect(),
    )
}

/// The id of a curve-feature reference: `{curve: id}` or `{kind: "curve", id}` (`None`: another kind of reference).
fn curve_ref_id(j: &Json) -> Option<&str> {
    j.get_str("curve").or_else(|| if j.get_str("kind") == Some("curve") { j.get_str("id") } else { None })
}

/// One piece of a curve feature: a point at every fraction `u` in `[0, 1]`, and its length when known.
type CurvePiece<'a> = Box<dyn Fn(f64) -> Vec3 + 'a>;

/// A curve feature (`compositeCurve`, `offsetCurve`, `projectCurve`, `editCurve`, `helix`, a `sketch3d` chain) as its
/// pieces in order, each a parametric point function over `[0, 1]`: a procedural curve by the pieces of its exact
/// definition, a helix exactly, a `sketch3d` by its path pieces (lines, arcs, splines), any other curve feature as the
/// natural cubic spline through its points (like a sweep path). `None`: no curve feature of that id.
fn curve_feature_pieces<'a>(br: &'a Brep, state: &'a RegenState, id: &str) -> Result<Option<Vec<CurvePiece<'a>>>, FeatureError> {
    if let Some((_, pc)) = br.proc_curves.iter().rev().find(|(i, _)| i == id) {
        let parts: Vec<(ck_geom::curve::Curve, f64, f64)> = match &pc.curve {
            ck_geom::curve::Curve::Composite(cc) => cc.segs.iter().map(|g| (g.curve.clone(), g.t0, g.t1)).collect(),
            c => vec![(c.clone(), pc.t0, pc.t1)],
        };
        return Ok(Some(parts.into_iter().map(|(c, a, b)| Box::new(move |u: f64| c.eval(a + (b - a) * u)) as CurvePiece<'a>).collect()));
    }
    if let Some(h) = br.helices.iter().rev().find(|(i, _)| i == id).map(|(_, h)| *h) {
        return Ok(Some(vec![Box::new(move |u: f64| h.eval(h.angle * u))]));
    }
    let segs = if let Some(j) = state.result.sketches3.iter().find(|s| s.0 == id).map(|s| &s.1) {
        super::sweep::sketch3_path(j)?
    } else {
        match super::curve_ref::curve_path(state, id) {
            Some(p) => vec![p],
            None => return Ok(None),
        }
    };
    Ok(Some(segs.into_iter().map(|g| Box::new(move |u: f64| super::sweep::path_point(&g, u)) as CurvePiece<'a>).collect()))
}

/// Approximate length of a piece (64 chords).
fn piece_length(p: &CurvePiece) -> f64 {
    (0..64).map(|k| p(k as f64 / 64.0).dist(p((k + 1) as f64 / 64.0))).sum()
}

/// A curve-feature reference that does not name a curve feature.
fn missing_curve(field: &str, id: &str) -> FeatureError {
    FeatureError::new(codes::MISSING_REFERENCE)
        .with("field", Json::Str(field.into()))
        .with("name", Json::Str(id.into()))
        .with("detail", Json::Str(format!("{id} is not a curve feature (compositeCurve, helix, editCurve, projectCurve, offsetCurve or sketch3d) before this loft")))
        .with("hint", Json::Str("pick a curve feature that comes before the loft in the history".into()))
}

/// The guide curves of `guides[]` as polylines. Items: `{sketch}` (an open
/// chain of sketch curves; a bare id string is the same) or `{curve}` / `{kind:"curve", id}`
/// (a curve feature, see [`curve_guide`]), with `influence`
/// (`next` default; `sharp` / `global` are refused: `loftFailed`) and
/// `tangency` (edge guides only). Edge guides are refused
/// (`loftGuideInvalid`); an unusable sketch is `loftGuideInvalid`.
fn guides_of(br: &Brep, state: &RegenState, f: &Feature) -> Result<Vec<ck_ops::loft::guides::GuideIn>, FeatureError> {
    let Some(arr) = f.raw.get("guides").and_then(|g| g.as_arr()) else { return Ok(vec![]) };
    let bad = |detail: &str| FeatureError::new("loftGuideInvalid").with("detail", Json::Str(detail.into()));
    let mut out = vec![];
    for g in arr {
        let id = match g {
            Json::Str(s) => Some(s.as_str()),
            _ => g.get_str("sketch"),
        };
        if let Some(inf) = g.get_str("influence") {
            if inf != "next" {
                return Err(FeatureError::new(ck_ops::loft::FAILED).with("detail", Json::Str(format!("guide influence '{inf}' is not supported"))).with("hint", Json::Str("use influence 'next' (the default)".into())));
            }
        }
        if let (None, Some(cid)) = (id, curve_ref_id(g)) {
            out.push(curve_guide(br, state, cid)?);
            continue;
        }
        let Some(id) = id else { return Err(bad("only sketch guides are supported")) };
        let sk = state.sketch(id).ok_or_else(|| FeatureError::new(codes::MISSING_SKETCH))?;
        let chain = open_chain(&sk.sketch).ok_or_else(|| bad("the guide sketch is not one open chain of curves"))?;
        let mut pts: Vec<Vec3> = vec![];
        let all = segs_in(sk, &chain)?;
        // one spline: its exact curve goes along with the polyline (a two-section loft builds its rails from it)
        let exact = match all.as_slice() {
            [one] => match &one.curve {
                ck_geom::curve::Curve::BSpline(b) if !b.is_rational() => Some(b.segment(one.t0, one.t1)),
                _ => None,
            },
            _ => None,
        };
        for s in all {
            let Some(g) = ck_ops::loft::stations::geom_of(&s.curve, s.t0, s.t1, s.rev) else { return Err(bad("unsupported guide curve")) };
            // a polyline fine enough that the fit points of a long spline lie on it to far less than the miss tolerance
            // (1e-4 of the longest profile piece): 32 samples of a 240 mm spline sag 0.07 mm at a bend, the chord now stays below 0.5 mm
            let n = ((g.length() / 0.5).ceil() as usize).clamp(32, 4096);
            for k in 0..=n {
                if k == 0 && !pts.is_empty() {
                    continue;
                }
                pts.push(g.at(k as f64 / n as f64));
            }
        }
        out.push(ck_ops::loft::guides::GuideIn { pts, exact });
    }
    Ok(out)
}

/// A `{curve: id}` guide: the curve feature as a polyline (every 0.5 mm, 32..4096 points per piece, like a sketch
/// guide), with its exact curve when it is one non-rational B-spline. A closed curve or one without length is
/// `loftGuideInvalid {detail, hint}`.
fn curve_guide(br: &Brep, state: &RegenState, id: &str) -> Result<ck_ops::loft::guides::GuideIn, FeatureError> {
    let bad = |detail: String, hint: &str| FeatureError::new("loftGuideInvalid").with("detail", Json::Str(detail)).with("hint", Json::Str(hint.into()));
    let pieces = curve_feature_pieces(br, state, id)?.ok_or_else(|| missing_curve("guides", id))?;
    let mut pts: Vec<Vec3> = vec![];
    for p in &pieces {
        let n = ((piece_length(p) / 0.5).ceil() as usize).clamp(32, 4096);
        for k in 0..=n {
            if k == 0 && !pts.is_empty() {
                continue;
            }
            pts.push(p(k as f64 / n as f64));
        }
    }
    let len: f64 = pts.windows(2).map(|w| w[0].dist(w[1])).sum();
    if !(len > 1e-9) {
        return Err(bad(format!("the guide curve {id} has no length"), "pick a curve feature with length"));
    }
    if pts[0].dist(pts[pts.len() - 1]) < 1e-9 * (1.0 + len) {
        return Err(bad(format!("the guide curve {id} is closed; a guide runs from the first profile to the last"), "use an open curve that touches every profile"));
    }
    // one non-rational B-spline (alone, or the only piece of a composite): its exact curve goes along
    let exact = br.proc_curves.iter().rev().find(|(i, _)| i == id).and_then(|(_, pc)| {
        let (c, a, b) = match &pc.curve {
            ck_geom::curve::Curve::Composite(cc) if cc.segs.len() == 1 => (&cc.segs[0].curve, cc.segs[0].t0, cc.segs[0].t1),
            c => (c, pc.t0, pc.t1),
        };
        match c {
            ck_geom::curve::Curve::BSpline(bs) if !bs.is_rational() => Some(bs.segment(a, b)),
            _ => None,
        }
    });
    Ok(ck_ops::loft::guides::GuideIn { pts, exact })
}

/// `startNormal` / `endNormal`: the tension (a number), `true` = 1.
fn tension(f: &Feature, key: &str) -> Option<f64> {
    match f.raw.get(key)? {
        Json::Num(t) if *t > 0.0 => Some(*t),
        Json::Bool(true) => Some(1.0),
        _ => None,
    }
}

/// WARNING `loftRailSmoothingIgnored {detail, hint}`: `railSmoothing: "local"` on a loft that cannot have the local rails.
pub const RAILS_IGNORED: &str = "loftRailSmoothingIgnored";

/// `railSmoothing` (unset and `null`: the default). A value that is none of the three is refused, not built as `natural`.
fn rails_of(f: &Feature) -> Result<ck_ops::loft::RailSmoothing, FeatureError> {
    match f.raw.get("railSmoothing") {
        None | Some(Json::Null) => Ok(Default::default()),
        Some(v) => v.as_str().and_then(ck_ops::loft::RailSmoothing::parse).ok_or_else(|| {
            FeatureError::new(codes::INVALID_VALUE)
                .with("field", Json::Str("railSmoothing".into()))
                .with("detail", Json::Str(format!("railSmoothing {v} is not one the loft builds")))
                .with("hint", Json::Str("use one of natural, local, auto".into()))
        }),
    }
}

/// One resolved end condition: the tension (`weight`) and the angle (degrees) of a directional end.
#[derive(Clone, Copy)]
struct EndCond {
    weight: f64,
    angle: f64,
}

/// `conditions`: one entry per profile, `null` / missing / `{"type":"free"}` = free. `directional` takes `angle` (degrees, `0 < angle < 180`,
/// default 90 = along the profile normal; below 90 the loft flares outward from the profile, above 90 it leans inward) and `weight` (> 0,
/// default 1, the tension). `tangent` / `curvature` parse (with an optional `face`) and are refused as `loftTangentEdges`. Only the first
/// and last entry may be non-free (`loftConditionInterior`); a shape error is `loftConditionInvalid {detail, hint}`. Returns the
/// start and end condition; a directional entry wins over the legacy `startNormal` / `endNormal` of the same end.
fn conditions_of(f: &Feature, nprof: usize) -> Result<[Option<EndCond>; 2], FeatureError> {
    let bad = |detail: String, hint: &str| FeatureError::new("loftConditionInvalid").with("detail", Json::Str(detail)).with("hint", Json::Str(hint.into()));
    let Some(c) = f.raw.get("conditions").filter(|c| !matches!(c, Json::Null)) else { return Ok([None, None]) };
    let Some(arr) = c.as_arr() else {
        return Err(bad("conditions is not an array".into(), "give one entry per profile: {\"type\":\"directional\",\"angle\":90,\"weight\":1}, or null for a free end"));
    };
    if arr.is_empty() {
        return Ok([None, None]);
    }
    if arr.len() != nprof {
        return Err(bad(format!("conditions has {} entries for {nprof} profiles", arr.len()), "give exactly one entry per profile, null for a free one"));
    }
    let mut out = [None, None];
    for (i, e) in arr.iter().enumerate() {
        if matches!(e, Json::Null) {
            continue;
        }
        let ty = e.get_str("type").ok_or_else(|| bad(format!("condition {} has no type", i + 1), "type is one of free, directional, tangent, curvature"))?;
        match ty {
            "free" => continue,
            "directional" | "tangent" | "curvature" => {}
            _ => return Err(bad(format!("condition {} has the unknown type {ty:?}", i + 1), "type is one of free, directional, tangent, curvature")),
        }
        let weight = match e.get("weight") {
            None | Some(Json::Null) => 1.0,
            Some(w) => match w.as_f64() {
                Some(w) if w.is_finite() && w > 0.0 => w,
                _ => return Err(bad(format!("condition {} has a weight that is not a positive number", i + 1), "weight is a number above 0 (the tension, default 1)")),
            },
        };
        let angle = match e.get("angle") {
            None | Some(Json::Null) => 90.0,
            Some(a) => match a.as_f64() {
                Some(a) if a.is_finite() && a > 0.0 && a < 180.0 => a,
                _ => return Err(bad(format!("condition {} has an angle outside 0 to 180 degrees", i + 1), "angle is measured from the profile plane in degrees, above 0 and below 180; 90 is perpendicular")),
            },
        };
        if i != 0 && i != nprof - 1 {
            return Err(FeatureError::new("loftConditionInterior")
                .with("detail", Json::Str(format!("profile {} is not the first or last, and only the end profiles take an end condition", i + 1)))
                .with("hint", Json::Str("set the condition of the inner profiles to null (free), or split the loft at that profile".into())));
        }
        if ty != "directional" {
            continue; // refused below, once every entry has been checked
        }
        out[if i == 0 { 0 } else { 1 }] = Some(EndCond { weight, angle });
    }
    if arr.iter().any(|e| matches!(e.get_str("type"), Some("tangent" | "curvature"))) {
        return Err(FeatureError::new("loftTangentEdges"));
    }
    Ok(out)
}

/// `centreLine`: a planar sketch chain (the spine) the loft follows (ck-ops `loft::centre`: a moving frame along the
/// spine carries the sections; a STRAIGHT centre line, slanted or not, leaves the loft unchanged). Here: the sketch
/// must be one open chain of supported curves (`loftCentreLineInvalid`) without a corner between its entities
/// (`loftCentreLineKink`). ck-ops adds `loftCentreLineReach` (the chain does not reach a profile),
/// `loftCentreLineTight {detail}` (bends tighter than the sections allow), `loftCentreLineApex` and
/// `loftCentreLineGuides` (a curved centre line with a point end section / with guides).
fn check_centre_line(br: &Brep, state: &RegenState, f: &Feature) -> Result<Option<ck_ops::loft::centre::Spine>, FeatureError> {
    let Some(c) = f.raw.get("centreLine").filter(|c| !matches!(c, Json::Null)) else { return Ok(None) };
    let bad = |code: &str, detail: &str, hint: &str| FeatureError::new(code).with("detail", Json::Str(detail.into())).with("hint", Json::Str(hint.into()));
    if let (None, Some(cid)) = (c.get_str("sketch"), curve_ref_id(c)) {
        return curve_centre_line(br, state, cid).map(Some);
    }
    let Some(id) = c.get_str("sketch") else {
        return Err(bad("loftCentreLineInvalid", "only sketch centre lines are supported", "draw the centre line as an open chain in a sketch and select that sketch"));
    };
    let sk = state.sketch(id).ok_or_else(|| FeatureError::new(codes::MISSING_SKETCH))?;
    let chain = open_chain(&sk.sketch).ok_or_else(|| bad("loftCentreLineInvalid", "the centre line is not one open chain of curves", "use a sketch with one open chain of lines, arcs or splines"))?;
    let mut pts: Vec<Vec3> = vec![];
    let mut joints: Vec<usize> = vec![];
    for s in segs_in(sk, &chain)? {
        let Some(g) = ck_ops::loft::stations::geom_of(&s.curve, s.t0, s.t1, s.rev) else {
            return Err(bad("loftCentreLineInvalid", "unsupported centre line curve", "use lines, arcs or splines in the centre line sketch"));
        };
        if !pts.is_empty() {
            joints.push(pts.len().saturating_sub(1));
        }
        for k in 0..=CENTRE_SAMPLES {
            if k == 0 && !pts.is_empty() {
                continue;
            }
            pts.push(g.at(k as f64 / CENTRE_SAMPLES as f64));
        }
    }
    let Some(sp) = ck_ops::loft::centre::Spine::new(&ck_ops::loft::centre::CentreIn { pts, joints, normal: sk.frame.z }).map(|sp| sp.aligned(true)) else {
        return Err(bad("loftCentreLineInvalid", "the centre line has no length", "draw a centre line with at least one curve of non-zero length"));
    };
    if !sp.kinks.is_empty() {
        return Err(bad("loftCentreLineKink", "the centre line has a corner: its pieces must run on tangentially", "round the corner (fillet the sketch) or split the loft at the corner"));
    }
    Ok(Some(sp))
}

/// Samples per sketch entity of the centre line.
const CENTRE_SAMPLES: usize = 128;

/// `centreLine: {curve: id}`: a curve feature (also non-planar) as the spine, sampled like a sketch chain (128 points
/// per piece, joints between pieces for the kink test). A planar curve gives the planar spine of a sketch chain (the
/// same loft as the chain in a sketch: both turn the sections to line them up); a space curve carries the sections on a rotation-minimising frame (ck-ops `loft::centre`). Refused: an id
/// that is no curve feature (`missingReference`), a closed curve or one without length (`loftCentreLineInvalid`), a
/// corner between its pieces (`loftCentreLineKink`), each with `detail` + `hint`.
fn curve_centre_line(br: &Brep, state: &RegenState, id: &str) -> Result<ck_ops::loft::centre::Spine, FeatureError> {
    let bad = |code: &str, detail: String, hint: &str| FeatureError::new(code).with("detail", Json::Str(detail)).with("hint", Json::Str(hint.into()));
    let pieces = curve_feature_pieces(br, state, id)?.ok_or_else(|| missing_curve("centreLine", id))?;
    let mut pts: Vec<Vec3> = vec![];
    let mut joints: Vec<usize> = vec![];
    for p in &pieces {
        if !pts.is_empty() {
            joints.push(pts.len().saturating_sub(1));
        }
        for k in 0..=CENTRE_SAMPLES {
            if k == 0 && !pts.is_empty() {
                continue;
            }
            pts.push(p(k as f64 / CENTRE_SAMPLES as f64));
        }
    }
    let len: f64 = pts.windows(2).map(|w| w[0].dist(w[1])).sum();
    if pts.len() >= 2 && pts[0].dist(pts[pts.len() - 1]) < 1e-9 * (1.0 + len) {
        return Err(bad("loftCentreLineInvalid", format!("the centre line {id} is a closed curve"), "use an open curve that runs from the first profile to the last"));
    }
    let Some(sp) = ck_ops::loft::centre::Spine::new_space(pts, joints) else {
        return Err(bad("loftCentreLineInvalid", format!("the centre line {id} has no length"), "pick a curve feature with length"));
    };
    if !sp.kinks.is_empty() {
        return Err(bad("loftCentreLineKink", format!("the centre line {id} has a corner where two of its pieces meet"), "join the pieces tangentially (a tangent arc or a blend between them) or split the loft at the corner"));
    }
    Ok(sp)
}

/// `tension[]` of the marker: one entry per end constraint (`p` the station centroid,
/// `d` the unit direction into the loft, `reach` a quarter of the loft length: RECONSTRUCTED
/// from the oracle's `{end,p,d,reach,tension}`; its `p` / `reach` differ in the low digits).
fn tension_markers(tens: [Option<f64>; 2], out: &ck_ops::loft::LoftOut) -> Vec<Json> {
    let mut v = vec![];
    let len = out.end_centroids[0].dist(out.end_centroids[1]);
    for (i, (name, d)) in [("start", out.ends.d0), ("end", out.ends.d1)].into_iter().enumerate() {
        let Some(d) = d else { continue };
        let t = d.len();
        let u = if i == 0 { d / t } else { -(d / t) };
        v.push(Json::Obj(vec![
            ("end".into(), Json::Str(name.into())),
            ("p".into(), v3(out.end_centroids[i])),
            ("d".into(), v3(u)),
            ("reach".into(), Json::Num(len / 4.0)),
            ("tension".into(), Json::Num(tens[i].unwrap_or(1.0))),
        ]));
    }
    v
}

/// Record the loft's marker (`markers[] = [id, {loops, starts, guided, tension}]`), replacing the
/// feature's previous one (a regen reruns the feature).
fn put_marker(state: &mut RegenState, id: &str, marker: Json) {
    state.result.markers.retain(|m| m.as_arr().and_then(|a| a.first()).and_then(|j| j.as_str()) != Some(id));
    state.result.markers.push(Json::Arr(vec![Json::Str(id.to_string()), marker]));
}

/// `twist`: degrees (0 or missing = no twist), or `"auto"`: the twisted (spiral) loft with the turn that pairs each corner of
/// the first section with the nearest corner of the second (the smallest turn), for two straight-sided sections that are
/// turned against each other. Anything else is `invalidValue {field: "twist"}`.
fn twist_of(f: &Feature) -> Result<Option<f64>, FeatureError> {
    match f.raw.get("twist") {
        None | Some(Json::Null) => Ok(None),
        Some(Json::Str(s)) if s == "auto" => Ok(Some(0.0)),
        Some(Json::Num(t)) if t.is_finite() => Ok((*t != 0.0).then(|| t.to_radians())),
        Some(_) => Err(FeatureError::new(codes::INVALID_VALUE)
            .with("field", Json::Str("twist".into()))
            .with("detail", Json::Str("the twist is not a number of degrees or \"auto\"".into()))
            .with("hint", Json::Str("give the twist in degrees (for example 90), or \"auto\" for the smallest turn that matches the corners".into()))),
    }
}

/// The solid was built but its surface passes through itself: never silent.
fn warn_crossing(state: &mut RegenState, id: &str, detail: &str) {
    let w = FeatureError::new("loftSelfCross")
        .with("detail", Json::Str(detail.to_string()))
        .with("hint", Json::Str("set the start points of the sections (connectors), lower the end condition weights, or add a section where the walls cross".into()));
    state.result.warnings.push(crate::regen::RegenError { feature: id.to_string(), error: w });
}

/// `loft`.
pub fn exec_loft(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let FeatureKind::Loft { op, surface, .. } = &f.kind else { unreachable!() };
    let entries: Vec<Json> = f.raw.get("sketches").and_then(|v| v.as_arr()).map(|a| a.to_vec()).unwrap_or_default();
    let mut secs = vec![];
    let mut sketches: Vec<String> = vec![];
    for e in &entries {
        match e {
            Json::Str(id) => {
                secs.push(Section::Sketch(state.sketch(id).ok_or_else(|| FeatureError::new(codes::MISSING_SKETCH))?.clone()));
                sketches.push(id.clone());
            }
            e if e.get_str("kind") == Some("face") => {
                if *surface {
                    return Err(bad_face(e.get_str("id").unwrap_or(""), "a surface loft takes sketch sections only".into(), "loft solid sections between faces, or sketch the outlines"));
                }
                let (id, profile) = face_section(br, e)?;
                sketches.push(id.clone());
                secs.push(Section::Face { id, profile });
            }
            _ => {}
        }
    }
    if secs.len() < 2 {
        return Err(FeatureError::new(ck_ops::loft::PROFILES));
    }
    let mut profiles = vec![];
    let mut loops = vec![];
    for sec in &secs {
        let p = match sec {
            Section::Sketch(sk) => profile_of(sk, *surface)?.0,
            Section::Face { profile, .. } => profile.clone(),
        };
        loops.push(loop_samples(&p));
        profiles.push(p);
    }
    let face_of = |i: usize| match &secs[i] {
        Section::Face { id, .. } => Some(id.as_str()),
        Section::Sketch(_) => None,
    };
    for i in 1..secs.len() {
        if (face_of(i - 1).is_some() || face_of(i).is_some()) && !profiles[i - 1].segs.is_empty() && !profiles[i].segs.is_empty() {
            check_face_pair((&profiles[i - 1], face_of(i - 1)), (&profiles[i], face_of(i)), matches!(op, Op::Add | Op::NewBody))?;
        }
    }
    // inner loops (solid only): every section with a region carries the same ones, else the
    // loft of the outer loops alone would silently fill the holes (#1184)
    let mut holes: Vec<Vec<ProfileIn>> = vec![];
    if !*surface {
        for sec in &secs {
            holes.push(match sec {
                Section::Sketch(sk) => hole_profiles_of(sk)?,
                Section::Face { .. } => vec![],
            });
        }
        let k = holes.iter().map(Vec::len).max().unwrap_or(0);
        if k > 0 {
            for (i, h) in holes.iter().enumerate() {
                if h.len() != k && !profiles[i].segs.is_empty() {
                    return Err(FeatureError::new(LOFT_PROFILE)
                        .with("detail", Json::Str(format!("section {} has {} inner loop(s), another section has {k}", sketches[i], h.len())))
                        .with("hint", Json::Str("draw the same inner loops (holes) in every section, or remove them".into())));
                }
            }
            let mut prev: Vec<Vec3> = vec![];
            for h in holes.iter_mut() {
                if h.is_empty() {
                    continue;
                }
                if !prev.is_empty() {
                    order_holes(&prev, h);
                }
                prev = h.iter().map(loop_centroid).collect();
            }
        }
    }
    if !*surface && matches!(op, Op::Cut | Op::Intersect) && br.body.is_none() {
        return Err(crate::messages::no_body());
    }
    let guides = guides_of(br, state, f)?;
    let guided = !guides.is_empty();
    let centre = check_centre_line(br, state, f)?;
    // tangency to the adjacent faces needs profiles made of body edges
    for k in ["startTangent", "endTangent", "startContinuity", "endContinuity"] {
        if f.raw.get(k).is_some_and(|v| !matches!(v, Json::Null | Json::Bool(false))) {
            return Err(FeatureError::new("loftTangentEdges"));
        }
    }
    let connectors: Vec<Option<f64>> = f
        .raw
        .get("connectors")
        .and_then(|c| c.as_arr())
        .map(|a| a.iter().map(|x| x.as_f64()).collect())
        .unwrap_or_default();
    let conds = conditions_of(f, profiles.len())?;
    if conds.iter().any(|c| c.is_some()) && (guided || centre.is_some() || profiles.iter().any(|p| p.segs.is_empty())) {
        return Err(FeatureError::new("loftConditionCombo")
            .with("detail", Json::Str("end conditions cannot be combined with guides, a centre line or a point (apex) end".into()))
            .with("hint", Json::Str("remove the conditions (leave the ends free), or remove the guides / centre line / point end".into())));
    }
    let start_normal = conds[0].map(|c| c.weight).or_else(|| tension(f, "startNormal"));
    let end_normal = conds[1].map(|c| c.weight).or_else(|| tension(f, "endNormal"));
    let opts = LoftOpts { surface: *surface, guides, start_normal, end_normal, start_angle: conds[0].map(|c| c.angle), end_angle: conds[1].map(|c| c.angle), connectors, apex_tangent: f.raw.get("apexTangent").and_then(|v| v.as_f64()).filter(|t| t.is_finite()), centre, rails: rails_of(f)?, developable: matches!(f.raw.get("developable"), Some(Json::Bool(true))), twist: twist_of(f)? };
    let out = loft(&f.id, &profiles, &opts).map_err(err)?;
    // never silent: a solid that leaves the sections' boxes (a smooth loft through uneven sections bulges past the widest
    // middle one) is reported, with how far and what to change
    if out.overshoot > out.overshoot_tol {
        let w = FeatureError::new("loftOvershoot")
            .with("overshoot", Json::Num((out.overshoot * 1e3).round() / 1e3))
            .with("detail", Json::Str(format!("the lofted solid leaves the box of the sections by {:.1} mm", out.overshoot)))
            .with("hint", Json::Str("set railSmoothing to \"auto\" or \"local\" (rails that stay between their sections), add an intermediate section where the shape should turn, or loft the stretches between the widest sections separately".into()));
        state.result.warnings.retain(|x| !(x.feature == f.id && x.error.code == "loftOvershoot"));
        state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: w });
    }
    // never silent: a twist the corners cannot pair at is built at the nearest turn that does (a plain loft when that is 0);
    // "auto" asks for no particular angle
    state.result.warnings.retain(|x| !(x.feature == f.id && x.error.code == "loftTwistSnapped"));
    if let (Some(off), Some(Json::Num(asked))) = (&out.twist_off, f.raw.get("twist")) {
        let at = off.pairs.iter().map(|d| format!("{d}")).collect::<Vec<_>>().join(", ");
        let w = FeatureError::new("loftTwistSnapped")
            .with("detail", Json::Str(format!("the corners cannot pair at a twist of {asked} degrees: the loft turns by {} degrees (on average) instead", off.built)))
            .with("hint", Json::Str(format!("the corners pair at {at} degrees (and whole turns more); use one of these, or \"auto\"")));
        state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: w });
    }
    // never silent: the local rails are built for plain lofts only, and an end condition (or guides, a centre line, a point
    // end) leaves the natural ones in place
    state.result.warnings.retain(|x| !(x.feature == f.id && x.error.code == RAILS_IGNORED));
    if opts.rails == ck_ops::loft::RailSmoothing::Local && profiles.len() > 2 && !out.local_rails {
        let why = if start_normal.or(end_normal).is_some() {
            "an end condition"
        } else if guided {
            "guide curves"
        } else if opts.centre.is_some() {
            "a centre line"
        } else {
            "a point end"
        };
        let w = FeatureError::new(RAILS_IGNORED)
            .with("detail", Json::Str(format!("railSmoothing \"local\" has no effect together with {why}: the loft runs on the natural rails")))
            .with("hint", Json::Str(format!("remove {why} to get the local rails, or set railSmoothing to \"natural\"")));
        state.result.warnings.push(crate::regen::RegenError { feature: f.id.clone(), error: w });
    }
    state.result.warnings.retain(|x| !(x.feature == f.id && x.error.code == "loftSelfCross"));
    if let Some(d) = &out.crossing {
        warn_crossing(state, &f.id, d);
    }
    let marker = Json::Obj(vec![
        ("loops".into(), Json::Arr(loops)),
        ("starts".into(), Json::Arr(out.starts.iter().map(|p| v3(*p)).collect())),
        ("guided".into(), Json::Bool(guided)),
        ("tension".into(), Json::Arr(tension_markers([start_normal, end_normal], &out))),
    ]);
    if *surface {
        put_marker(state, &f.id, marker);
        br.surfs.retain(|(id, _)| id != &f.id);
        br.surfs.push((f.id.clone(), out.body));
        return Ok(());
    }
    let combine = super::extrude::Combine::of(*op);
    // hollow: subtract the loft of the inner loops from the loft of the outlines
    let mut tool = out.body;
    let k = holes.iter().map(Vec::len).max().unwrap_or(0);
    if k > 0 && (opts.developable || opts.twist.is_some()) {
        return Err(FeatureError::new(ck_ops::loft::FAILED)
            .with("detail", Json::Str(if opts.twist.is_some() { "a twisted loft takes sections without holes" } else { "a developable loft takes sections without holes" }.into()))
            .with("hint", Json::Str(if opts.twist.is_some() { "remove the inner loops, or clear the twist" } else { "remove the inner loops, or turn the developable mode off" }.into())));
    }
    if k > 0 {
        let hole_opts = LoftOpts {
            surface: false,
            guides: vec![],
            start_normal: opts.start_normal,
            end_normal: opts.end_normal,
            start_angle: opts.start_angle,
            end_angle: opts.end_angle,
            connectors: vec![],
            apex_tangent: opts.apex_tangent,
            centre: opts.centre.clone(),
            rails: opts.rails,
            developable: false,
            twist: None,
        };
        for j in 0..k {
            let mut hp: Vec<ProfileIn> = vec![];
            for i in 0..profiles.len() {
                if !holes[i].is_empty() {
                    hp.push(holes[i][j].clone());
                } else {
                    hp.push(profiles[i].clone()); // an apex section: its point for every hole loft
                }
            }
            let hout = loft(&f.id, &hp, &hole_opts).map_err(err)?;
            if let Some(d) = &hout.crossing {
                warn_crossing(state, &f.id, d);
            }
            let (r, used, perturbed) = super::fuzzy_boolean(&tool, &hout.body, ck_ops::boolean::Op::Cut, super::TOL, br.fuzz, br.auto_fuzz, br.retry_perturb);
            if used.is_some() {
                br.fuzz_used = used;
            }
            if perturbed.is_some() {
                br.perturb_used = perturbed;
            }
            match r {
                Ok(bout) => {
                    br.spans.push(super::boolean_span(
                        ck_ops::boolean::Op::Cut,
                        tool.num_faces(),
                        hout.body.num_faces(),
                        bout.body.num_faces(),
                    ));
                    if let Some(m) = &bout.mismatch {
                        return Err(super::volume_mismatch(m));
                    }
                    if bout.no_effect {
                        return Err(err(LoftError::with(
                            ck_ops::loft::FAILED,
                            "an inner loop removed no material (it does not lie inside the loft of the outlines)",
                            "make every inner loop smaller than its section outline",
                        )));
                    }
                    tool = bout.body;
                }
                Err(e) => {
                    return Err(err(LoftError::with(
                        ck_ops::loft::FAILED,
                        &format!("the inner loops could not be subtracted from the lofted solid ({e})"),
                        "draw the inner loops of every section closed and inside their outline",
                    )));
                }
            }
        }
    }
    // the marker only lands once the whole tool is built: a failure below replies as a plain
    // error, without the marker of a loft that did not build
    put_marker(state, &f.id, marker);
    br.apply_feature(f, super::extrude::Tool { body: tool, combine, recipe: None }, None)
}
