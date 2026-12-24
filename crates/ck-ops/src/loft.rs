//! Lofts between profiles (stations, guides, centre line, smoothing).
//!
//! Entry point [`loft`]: profiles (closed chains of sketch pieces, or open
//! chains for a surface loft) -> a solid (caps `C0` at the first profile,
//! `C1` at the last) or a sheet (`surface`). Reconstruction from oracle
//! probes (original: f2831 at ck-ops/src/loft.rs:298 and the stations /
//! smooth / guides / centre helpers):
//!
//! * face `S.<entity>` per piece of the FIRST profile (pieces cut by the
//!   station matching share the name and get `~k`), then `C0`, `C1`;
//! * edges: the rails first (one per piece start vertex, faces
//!   `piece j | piece j-1`; an open chain has one more at its far end), then
//!   all `C0` edges, then all `C1` edges, each in piece order; rails run
//!   `C0 -> C1`, cap edges follow the travel direction of the pieces;
//! * rails are straight for two profiles (side faces of straight pieces are
//!   planes when flat) and natural cubic splines through the matching points
//!   for more ([`smooth`]);
//! * profile pieces become rational B-splines (arcs as quarter-turn
//!   rational quadratics); the side faces interpolate the homogeneous
//!   control points of the stations, so the profile curves are exact
//!   iso-curves of the faces.
//!
//! * a centre line ([`centre`]) makes the sections between the profiles follow a curved spine: dense
//!   intermediate stations (a moving frame carrying the profiles' local coordinates) feed the same
//!   rails / side face construction;
//!
//! Errors (codes): `loftProfiles`, `loftProfileOpen`, `loftProfileNotPlanar`,
//! `loftFailed`, and with a centre line `loftCentreLineReach` / `Tight` / `Apex` / `Guides`.

pub mod centre;
pub mod developable;
pub mod guides;
pub mod smooth;
pub mod spiral;
pub mod stations;

use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::nurbs::bspline::BSplineCurve;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::{Body, EdgeId, FaceId, FaceName, VertexId};
use ck_topo::make::plane_line_pc;
use stations::{geom_of, Chain, Geom3, Piece, Stations, Strategy};

/// One piece of an input profile: the sketch entity curve trimmed to
/// `[t0, t1]`, travelled backwards when `rev`.
#[derive(Debug, Clone)]
pub struct SegIn {
    pub tag: String,
    pub curve: Curve,
    pub t0: f64,
    pub t1: f64,
    pub rev: bool,
}

/// A profile: chain of pieces in travel order on the sketch `frame`.
#[derive(Debug, Clone)]
pub struct ProfileIn {
    pub frame: Frame,
    pub closed: bool,
    pub segs: Vec<SegIn>,
}

#[derive(Debug, Clone, Default)]
pub struct LoftOpts {
    pub surface: bool,
    /// Guide curves (dense polylines): see [`guides`].
    pub guides: Vec<guides::GuideIn>,
    /// `startNormal` / `endNormal`: the loft leaves the first / last profile
    /// along its normal with this tension (unit speed times the tension).
    pub start_normal: Option<f64>,
    pub end_normal: Option<f64>,
    /// Angle (degrees, 0 < a < 180, default 90) of the rails at the first / last profile, measured from the profile
    /// plane's outward direction to its normal: 90 leaves along the normal (the legacy `startNormal`), below 90 leans
    /// outward (the solid flares), above 90 inward. Used only where `start_normal` / `end_normal` (the tension) is
    /// set; a non-90 angle needs smooth closed planar outlines and a plain loft (see [`CONDITION_CORNER`]).
    pub start_angle: Option<f64>,
    pub end_angle: Option<f64>,
    /// `connectors[i]`: arc-length fraction at which profile `i` starts.
    pub connectors: Vec<Option<f64>>,
    /// `apexTangent` (0..2, default 1): speed of the rails arriving at a point (apex) end, as a multiple of
    /// the chord speed from the neighbouring station (1 = the straight cone taper, below 1 sharper, above 1 blunter).
    pub apex_tangent: Option<f64>,
    /// The centre line (spine) the loft follows, see [`centre`]; `None` = no centre line. A straight spine
    /// changes nothing.
    pub centre: Option<centre::Spine>,
    /// How the rails run between three or more sections, see [`RailSmoothing`].
    pub rails: RailSmoothing,
    /// The developable loft between two convex sections on parallel planes (the hull of the two): see [`developable`].
    pub developable: bool,
    /// Radians: two polygon sections one above the other joined on spiral rails that turn the second by this angle about the
    /// axis through their centres: see [`spiral`].
    pub twist: Option<f64>,
}

/// The rails of a loft through three or more sections (`railSmoothing` on the feature).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RailSmoothing {
    /// The natural cubic spline through the sections (the pinned oracle rule, C2): the default. When a middle
    /// section is the widest the spline bulges past it (see [`OVERSHOOT_REL`]); the loft reports `overshoot`.
    #[default]
    Natural,
    /// Shape-preserving local rails ([`smooth::through_local`], C1): a rail never leaves the range of its sections and
    /// a section only shapes the stretches next to it. Plain lofts only (no guides, centre line, end tension, point end).
    Local,
    /// Natural, unless the solid overshoots the sections by more than [`OVERSHOOT_REL`]: then local.
    Auto,
}

impl RailSmoothing {
    pub fn parse(s: &str) -> Option<RailSmoothing> {
        match s {
            "natural" => Some(RailSmoothing::Natural),
            "local" => Some(RailSmoothing::Local),
            "auto" => Some(RailSmoothing::Auto),
            _ => None,
        }
    }
}

/// End tangents of the rails (derivative with respect to the loft parameter).
#[derive(Debug, Clone, Copy, Default)]
pub struct Ends {
    pub d0: Option<Vec3>,
    pub d1: Option<Vec3>,
    /// The in-plane (outward) part of the end tangents of a leaning end condition, see [`Lean`]. `d0` / `d1` then hold the
    /// part along the profile normal only.
    pub lean: [Option<Lean>; 2],
    /// Apex rail speed factor (see `LoftOpts::apex_tangent`) for a point first / last station; the rails of a
    /// point end are clamped to the chord direction from the neighbouring station instead of the natural
    /// (zero second derivative) end, which lets the surface overshoot into a dent near the apex.
    pub apex: [Option<f64>; 2],
    /// `apexTangent` was not given: the natural rails are kept unless they dent or fold (see `apex_natural_is_bad`).
    pub auto: bool,
}

/// The outward part of a directional end condition whose angle is not 90: the rails at an outline point `P` leave with
/// `coef * outward(P)` added to the normal part, `outward` the unit in-plane normal of the outline pointing away from its
/// inside (`sign * unit(T x axis)`, `sign` = +1 for an outline running counter-clockwise about `axis`).
#[derive(Debug, Clone, Copy)]
pub struct Lean {
    pub coef: f64,
    pub axis: Vec3,
    pub sign: f64,
}

impl Lean {
    /// The in-plane outward vector (times `coef`) for the outline tangent `t`.
    fn at(&self, t: Vec3) -> Vec3 {
        match t.cross(self.axis).try_normalize() {
            Some(o) => o * (self.coef * self.sign),
            None => Vec3::new(0.0, 0.0, 0.0),
        }
    }
}

impl Ends {
    fn arr(d: Option<Vec3>) -> Option<[f64; 3]> {
        d.map(|v| [v.x, v.y, v.z])
    }
    fn any(&self) -> bool {
        self.d0.is_some() || self.d1.is_some()
    }
    fn leaning(&self) -> bool {
        self.lean.iter().any(|l| l.is_some())
    }
}

#[derive(Debug, Clone)]
pub struct LoftOut {
    pub body: Body,
    /// Start point of every matched profile (the `starts` marker).
    pub starts: Vec<Vec3>,
    /// The end tangents used (`d0`, `d1`) and the first / last station centroid.
    pub ends: Ends,
    pub end_centroids: [Vec3; 2],
    /// With a curved centre line: the largest distance of a profile point from it (mm).
    pub centre_radial: Option<f64>,
    /// How far (mm) the solid's box leaves the union of the sections' boxes; 0 = inside.
    pub overshoot: f64,
    /// The overshoot above which it is worth a warning ([`OVERSHOOT_REL`] of the largest section).
    pub overshoot_tol: f64,
    /// The natural rails overshot the sections, so the shape-preserving local rails were used instead.
    pub local_rails: bool,
    /// Where the surface of the returned solid crosses itself (only without start points or a twist, which refuse it).
    pub crossing: Option<String>,
    /// A twisted loft whose corners could not turn by the twist asked for.
    pub twist_off: Option<spiral::TwistOff>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct LoftError {
    pub code: String,
    pub detail: Option<String>,
    /// What to change in the input (reported as `hint`).
    pub hint: Option<String>,
}

impl LoftError {
    pub fn new(code: &str) -> LoftError {
        LoftError { code: code.into(), detail: None, hint: None }
    }
    pub fn with(code: &str, detail: &str, hint: &str) -> LoftError {
        LoftError { code: code.into(), detail: Some(detail.into()), hint: Some(hint.into()) }
    }
    /// `loftFailed` with a detail and a hint.
    pub fn failed(detail: &str, hint: &str) -> LoftError {
        LoftError::with(FAILED, detail, hint)
    }
}

/// `loftFailed` for an internal step that gave up: detail names the step, hint says what to change.
fn failed_at(step: &str, n: usize) -> LoftError {
    LoftError::failed(
        &format!("the loft could not be built (internal step {step}#{n} failed)"),
        "simplify the sections (fewer points, the same number of points in every section, no nearly-coincident points) or add intermediate sections",
    )
}

pub const PROFILES: &str = "loftProfiles";
pub const PROFILE_OPEN: &str = "loftProfileOpen";
pub const PROFILE_NOT_PLANAR: &str = "loftProfileNotPlanar";
pub const FAILED: &str = "loftFailed";
/// The solid built from the sections failed the kernel's validity check under every matching strategy.
pub const INVALID_RESULT: &str = "loftInvalidResult";
/// A section whose polygon crosses itself and is small against the loft length.
pub const SECTION_TOO_SMALL: &str = "loftSectionTooSmall";
/// A directional end condition (angle other than 90) on a loft that cannot take it (guides, centre line, point end,
/// open outline).
pub const CONDITION_COMBO: &str = "loftConditionCombo";
/// A directional end condition with an angle other than 90 on an outline with a corner: the outward direction is not
/// defined there.
pub const CONDITION_CORNER: &str = "loftConditionCorner";
pub const PROFILE_SELF_INTERSECT: &str = "loftProfileSelfIntersect";
/// An end section whose size is below this fraction of the loft length becomes a point section.
pub const SNAP_REL: f64 = 1e-3;

const TOL: f64 = 1e-9;

fn chain_of(p: &ProfileIn) -> Result<Chain, LoftError> {
    let mut pieces = vec![];
    for s in &p.segs {
        let g = geom_of(&s.curve, s.t0, s.t1, s.rev).ok_or_else(|| failed_at("chain_of",1))?;
        pieces.push(Piece { tag: s.tag.clone(), g });
    }
    if pieces.is_empty() {
        return Err(failed_at("chain_of",2));
    }
    Ok(Chain { closed: p.closed, pieces })
}

/// Is the closed sample polygon of `c` flat (within `tol`)?
fn chain_planar(c: &Chain, tol: f64) -> bool {
    let n = c.normal();
    let Some(n) = n.try_normalize() else { return true };
    let o = c.pieces[0].g.start();
    c.pieces.iter().all(|p| (0..=4).all(|k| (p.g.at(k as f64 / 4.0) - o).dot(n).abs() <= tol))
}

/// Display samples of a profile (the `loops` marker): per piece 16 uniform
/// parameter steps on its rational B-spline (so a circle shows the
/// quarter-turn rational parameterisation: 21.6 degrees at 1/16), and `f`,
/// the arc-length fraction of the piece start plus `k/16` of its length.
pub fn marker_samples(p: &ProfileIn) -> Vec<(Vec3, f64)> {
    let pieces: Vec<Geom3> = p.segs.iter().filter_map(|s| geom_of(&s.curve, s.t0, s.t1, s.rev)).collect();
    let nurbs: Vec<BSplineCurve> = pieces.iter().map(|g| g.to_nurbs()).collect();
    let lens: Vec<f64> = nurbs.iter().map(stations::nurbs_length).collect();
    let total: f64 = lens.iter().sum();
    let mut out = vec![];
    let mut before = 0.0;
    for (i, g) in pieces.iter().enumerate() {
        let c = &nurbs[i];
        let (a, b) = c.domain();
        for k in 0..=16 {
            if i > 0 && k == 0 {
                continue;
            }
            let pt = if k == 16 { g.end() } else if k == 0 { g.start() } else { c.eval(a + (b - a) * k as f64 / 16.0) };
            let f = if total > 0.0 { (before + lens[i] * k as f64 / 16.0) / total } else { 0.0 };
            out.push((pt, f));
        }
        before += lens[i];
    }
    out
}

/// A profile without pieces is a point (apex) end: the point is `frame.o`.
pub fn is_point_profile(p: &ProfileIn) -> bool {
    p.segs.is_empty()
}

/// The station chains; a point profile becomes the chain of its neighbour
/// shrunk to the apex (same pieces, degree, knots and weights).
fn chains_of(profiles: &[ProfileIn], opts: &LoftOpts) -> Result<Vec<Chain>, LoftError> {
    let k = profiles.len();
    let mut apex: Vec<Option<Vec3>> = profiles.iter().map(|p| is_point_profile(p).then_some(p.frame.o)).collect();
    let fail = |d: &str| LoftError::failed(d, "check the section list: only the first and last section can be a point, and a point section needs a solid loft without guide curves");
    let any_point = apex.iter().any(|a| a.is_some());
    if any_point {
        if apex.iter().enumerate().any(|(i, a)| a.is_some() && i != 0 && i != k - 1) {
            return Err(fail("only the first and the last section can be a point"));
        }
        if apex.iter().all(|a| a.is_some()) {
            return Err(LoftError::new(PROFILES));
        }
        if opts.surface {
            return Err(fail("a point section needs a solid loft"));
        }
        // exact guide curves can close at the apex (a two-section loft only): see `guides::guided_stations`
        if !opts.guides.is_empty() && !(k == 2 && opts.guides.iter().all(|g| g.exact.as_ref().is_some_and(|c| !c.is_rational()))) {
            return Err(fail("guide curves are not supported with a point section unless they are single splines in a two-section loft"));
        }
    }
    let mut chains: Vec<Option<Chain>> = vec![];
    for (p, a) in profiles.iter().zip(&apex) {
        chains.push(if a.is_some() { None } else { Some(chain_of(p)?) });
    }
    // a tiny end section (below SNAP_REL of the loft length) is a point in
    // practice: its cap loop would be degenerate. Snap it to its centroid.
    if !opts.surface && opts.guides.is_empty() && k >= 2 {
        let cen = |i: usize| chains[i].as_ref().map(|c| c.centroid());
        let (c0, c1) = (cen(0).or(apex[0]), cen(k - 1).or(apex[k - 1]));
        if let (Some(c0), Some(c1)) = (c0, c1) {
            let length = c0.dist(c1);
            for i in [0, k - 1] {
                let Some(c) = &chains[i] else { continue };
                let pts: Vec<Vec3> = marker_samples_of(c);
                let (mut lo, mut hi) = (pts[0], pts[0]);
                for q in &pts {
                    lo = Vec3::new(lo.x.min(q.x), lo.y.min(q.y), lo.z.min(q.z));
                    hi = Vec3::new(hi.x.max(q.x), hi.y.max(q.y), hi.z.max(q.z));
                }
                if lo.dist(hi) < SNAP_REL * length {
                    let others = (0..k).filter(|&j| j != i).all(|j| apex[j].is_some());
                    if !others {
                        apex[i] = Some(c.centroid());
                    }
                }
            }
        }
    }
    for i in 0..k {
        if apex[i].is_some() {
            chains[i] = None;
        }
    }
    let n = chains.iter().flatten().map(|c| c.pieces.len()).max().unwrap_or(1).max(2);
    let mut out = vec![];
    for i in 0..k {
        out.push(match (&chains[i], apex[i]) {
            (Some(c), _) => c.clone(),
            (None, a) => {
                let nb = if i == 0 { 1 } else { k - 2 };
                let mut c = match &chains[nb] {
                    Some(c) => c.clone(),
                    None => chain_of(&profiles[nb])?,
                };
                c.split_to(n);
                c.collapsed(a.unwrap_or(profiles[i].frame.o))
            }
        });
    }
    if !opts.surface {
        let len = out[0].centroid().dist(out[k - 1].centroid());
        for c in out.iter().filter(|c| !c.is_point()) {
            if let Some(size) = self_intersection(c) {
                let code = if size < 1e-2 * len { SECTION_TOO_SMALL } else { PROFILE_SELF_INTERSECT };
                return Err(LoftError::with(code, "a section crosses itself", "make it a simple closed curve (a section much smaller than the loft can be a point section: use a sketch with one point)"));
            }
        }
    }
    Ok(out)
}

fn marker_samples_of(c: &Chain) -> Vec<Vec3> {
    let mut v = vec![];
    for p in &c.pieces {
        for k in 0..=8 {
            v.push(p.g.at(k as f64 / 8.0));
        }
    }
    v
}

/// Does the closed sample polygon of `c` cross itself? Returns the section size
/// (bounding-box diagonal) when it does.
fn self_intersection(c: &Chain) -> Option<f64> {
    let pts = marker_samples_of(c);
    let n = c.normal().try_normalize()?;
    let (ax, ay) = {
        let a = if n.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
        let x = n.cross(a).try_normalize()?;
        (x, n.cross(x))
    };
    // drop the duplicated piece joins
    let mut p2: Vec<(f64, f64)> = vec![];
    for (i, q) in pts.iter().enumerate() {
        if i % 9 == 8 && i + 1 < pts.len() {
            continue;
        }
        p2.push((q.dot(ax), q.dot(ay)));
    }
    p2.pop();
    let m = p2.len();
    let (mut lo, mut hi) = ((f64::INFINITY, f64::INFINITY), (f64::NEG_INFINITY, f64::NEG_INFINITY));
    for q in &p2 {
        lo = (lo.0.min(q.0), lo.1.min(q.1));
        hi = (hi.0.max(q.0), hi.1.max(q.1));
    }
    let size = ((hi.0 - lo.0).powi(2) + (hi.1 - lo.1).powi(2)).sqrt();
    let cross = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0);
    let eps = 1e-9 * size * size;
    for i in 0..m {
        let (a, b) = (p2[i], p2[(i + 1) % m]);
        for j in i + 2..m {
            if i == 0 && j == m - 1 {
                continue;
            }
            let (c0, d) = (p2[j], p2[(j + 1) % m]);
            let (d1, d2, d3, d4) = (cross(a, b, c0), cross(a, b, d), cross(c0, d, a), cross(c0, d, b));
            if ((d1 > eps && d2 < -eps) || (d1 < -eps && d2 > eps)) && ((d3 > eps && d4 < -eps) || (d3 < -eps && d4 > eps)) {
                return Some(size);
            }
        }
    }
    None
}

/// Loft through `profiles` (see the module header). A profile with no
/// `segs` is a point: the loft converges to `frame.o` (a pole; no cap).
///
/// Validation gate: a solid loft never returns a solid that fails the kernel's own validity check
/// (`ck_check::validate`, the check behind the `validate` query). The default matching comes first
/// (the pinned oracle rule, so every case that was valid keeps its exact result); when it is invalid the
/// alternative matchings of [`RETRIES`] are tried in order, and when none is valid the result is the
/// structured error `loftInvalidResult {detail, hint}`.
pub fn loft(feature: &str, profiles: &[ProfileIn], opts: &LoftOpts) -> Result<LoftOut, LoftError> {
    let want_local = opts.rails == RailSmoothing::Local && local_applies(profiles, opts);
    let mut out = smooth::with_local(want_local, || loft_gated(feature, profiles, opts))?;
    out.local_rails = want_local;
    // The natural rails (the pinned oracle rule) overshoot the sections when a middle section is the widest: the
    // natural spline through widths 38, 47.5, 20 bulges 12 mm past the 47.5 section. The solid's excess over the union of
    // the section boxes is reported in `overshoot` either way; with `Auto` the local rails are tried above
    // [`OVERSHOOT_REL`] and the better of the two kept.
    // a space (non-planar) centre line carries the sections out of their own box by design: no overshoot measure
    let space = opts.centre.as_ref().map_or(false, |c| c.is_space() && !c.straight);
    if let Some((lo, hi, size)) = section_box(profiles, opts).filter(|_| !space) {
        out.overshoot = overshoot_of(&out.body, lo, hi);
        if opts.rails == RailSmoothing::Auto && out.overshoot > OVERSHOOT_REL * size && local_applies(profiles, opts) {
            if let Ok(mut alt) = smooth::with_local(true, || loft_gated(feature, profiles, opts)) {
                alt.overshoot = overshoot_of(&alt.body, lo, hi);
                if alt.overshoot < out.overshoot {
                    alt.local_rails = true;
                    out = alt;
                }
            }
        }
        out.overshoot_tol = OVERSHOOT_REL * size;
    }
    Ok(out)
}

/// The solid may leave the box of the sections by this fraction of the largest section's diagonal before it is
/// reported (and, with [`RailSmoothing::Auto`], the local rails tried). The natural rails of the oracle probes (random
/// hull lofts that match the reference exactly) overshoot by up to 9 % on this measure, so natural stays the default; the
/// bottle that prompted this overshoots by 10 to 12 %.
pub const OVERSHOOT_REL: f64 = 0.06;

/// The largest relative difference between a twisted loft's measured volume and the integral of its section area
/// ([`spiral::Spiral::volume`]) for which the body is returned.
pub const SPIRAL_VOLUME_REL: f64 = 1e-6;

/// The local rails stand in only for plain lofts: natural rails with end tangents, a point (apex) end, guides and a
/// centre line keep their own constructions.
fn local_applies(profiles: &[ProfileIn], opts: &LoftOpts) -> bool {
    profiles.len() >= 3
        && opts.guides.is_empty()
        && opts.centre.is_none()
        && opts.start_normal.is_none()
        && opts.end_normal.is_none()
        && profiles.iter().all(|p| !is_point_profile(p))
}

/// The lean of an end condition on `chain`: refused at a corner of the outline; its orientation about `axis` from the
/// sampled polygon.
fn lean_of(chain: &Chain, axis: Vec3, coef: f64) -> Result<Option<Lean>, LoftError> {
    let n = chain.pieces.len();
    for j in 0..n {
        let (a, b) = (piece_tangent(&chain.pieces[j].g, 1.0), piece_tangent(&chain.pieces[(j + 1) % n].g, 0.0));
        if let (Some(a), Some(b)) = (a, b) {
            if a.dot(b) < 1.0 - 1e-6 {
                return Err(LoftError::with(
                    CONDITION_CORNER,
                    "an end condition with an angle other than 90 degrees needs a smooth outline, and the section has a corner",
                    "round the corners of the section (fillet the sketch), or set the angle to 90 degrees",
                ));
            }
        }
    }
    let mut area = 0.0;
    for p in &chain.pieces {
        let mut prev = p.g.at(0.0);
        for i in 1..=16 {
            let q = p.g.at(i as f64 / 16.0);
            area += prev.cross(q).dot(axis);
            prev = q;
        }
    }
    if area.abs() < 1e-12 {
        return Err(LoftError::failed("the section has no area for an end condition", "use a section that encloses an area"));
    }
    Ok(Some(Lean { coef, axis, sign: if area > 0.0 { 1.0 } else { -1.0 } }))
}

/// Unit tangent of a piece at its start (`s` = 0) or end (1), in travel direction.
fn piece_tangent(g: &Geom3, s: f64) -> Option<Vec3> {
    g.to_nurbs().derivs(s, 1).get(1).and_then(|d| d.try_normalize())
}

/// Box (`lo`, `hi`) of all sections and the largest section's box diagonal. None when a section cannot be chained.
fn section_box(profiles: &[ProfileIn], opts: &LoftOpts) -> Option<(Vec3, Vec3, f64)> {
    let chains = chains_of(profiles, opts).ok()?;
    let inf = f64::INFINITY;
    let (mut lo, mut hi) = (Vec3::new(inf, inf, inf), Vec3::new(-inf, -inf, -inf));
    let mut size = 0.0f64;
    for c in &chains {
        let (mut l, mut h) = (Vec3::new(inf, inf, inf), Vec3::new(-inf, -inf, -inf));
        for p in &c.pieces {
            for i in 0..=32 {
                let q = p.g.at(i as f64 / 32.0);
                l = l.min(q);
                h = h.max(q);
            }
        }
        if l.x.is_finite() {
            size = size.max((h - l).len());
            lo = lo.min(l);
            hi = hi.max(h);
        }
    }
    (size > 0.0).then_some((lo, hi, size))
}

/// How far the body's box leaves the box (`lo`, `hi`) in any direction.
fn overshoot_of(body: &Body, lo: Vec3, hi: Vec3) -> f64 {
    let (a, b) = body.bbox();
    [lo.x - a.x, lo.y - a.y, lo.z - a.z, b.x - hi.x, b.y - hi.y, b.z - hi.z].into_iter().fold(0.0, f64::max)
}

/// A section that is one full circle.
fn is_full_circle(p: &ProfileIn) -> bool {
    matches!(p.segs.as_slice(), [s] if matches!(s.curve, Curve::Circle { .. }) && ((s.t1 - s.t0).abs() - std::f64::consts::TAU).abs() < 1e-9)
}

fn loft_gated(feature: &str, profiles: &[ProfileIn], opts: &LoftOpts) -> Result<LoftOut, LoftError> {
    // Start points and a twist choose how the sections are paired: a surface that then passes through itself is refused.
    // Without them the pairing and the rails are the kernel's own, and such a solid is returned with `crossing` set.
    let pinned = opts.connectors.iter().any(Option::is_some) || opts.twist.is_some();
    let noted = |mut o: LoftOut| {
        if !pinned {
            o.crossing = ck_check::cross::self_crossing(&o.body).map(|i| format!("{} ({})", i.detail, i.entity));
        }
        o
    };
    let out = loft_once(feature, profiles, opts, Strategy::default())?;
    if opts.surface {
        return Ok(out);
    }
    // FACE_FOLD is read only for sections that are full circles: that is where the pairing twists and folds the
    // blend between sections over itself. A free-form blade (spline sections) may turn its normal sharply and is
    // judged by `validate` alone.
    let circles = profiles.iter().any(is_full_circle);
    let issues = |b: &Body| {
        let mut v = ck_check::validate(b, GATE_TOL);
        if circles {
            ck_check::fold::check(b, &ck_check::Ctl::unlimited(), &mut v);
        }
        // a surface that passes through itself keeps a closed shell and a positive volume, so `validate` accepts it
        if v.is_empty() && pinned {
            v.extend(ck_check::cross::self_crossing(b));
        }
        // a half turn pairs the sections so that the two halves of the solid cancel: nothing is enclosed
        if v.is_empty() {
            // (volume over area is the mean thickness: a slender body with a tiny volume still has one)
            let m = ck_topo::mass::mass_props(b);
            if !(m.volume > GATE_TOL * m.area) {
                v.push(ck_check::Issue { code: "FACE_CROSS", entity: "solid".into(), detail: "the walls pass through each other and enclose no volume".into() });
            }
        }
        v
    };
    let first = issues(&out.body);
    if first.is_empty() {
        return Ok(noted(out));
    }
    // a curved centre line: the sections folded over each other. Another matching of the profiles would build a
    // different shape, so there is no retry.
    if let Some(r) = out.centre_radial {
        return Err(centre::tight_error(r));
    }
    // a bad end section (its cap loop crosses itself) is not a matching problem: report it as such
    let cap_only = first.iter().all(|i| i.entity.contains(".C0") || i.entity.contains(".C1")) && first.iter().all(|i| i.code == "LOOP_SELF_INTERSECT");
    let crossed = first.iter().any(|i| i.code == "FACE_CROSS");
    // start points the user set are part of the request: a crossing they cause is refused, not re-matched away
    if !cap_only && !crossed {
        for strat in RETRIES {
            if let Ok(o) = loft_once(feature, profiles, opts, strat) {
                if issues(&o.body).is_empty() {
                    return Ok(noted(o));
                }
            }
        }
    }
    let ents: Vec<String> = first.iter().take(3).map(|i| format!("{} at {}", i.code, i.entity)).collect();
    let folded = first.iter().any(|i| i.code == "FACE_FOLD");
    // name the crossing when it is the reason no matching was sound, whatever check reported the first one
    // (a side face whose own outline crosses is the surface crossing itself)
    let outlines = first.iter().any(|i| matches!(i.code, "LOOP_SELF_INTERSECT" | "LOOP_CROSS") && !i.entity.contains(".C0") && !i.entity.contains(".C1"));
    let crossed = crossed || (!folded && !cap_only && (outlines || ck_check::cross::self_crossing(&out.body).is_some()));
    let (detail, hint) = if crossed {
        (
            format!("the lofted surface crosses itself, so the solid would pass through its own walls ({})", ents.join(", ")),
            "the sections are matched with a twist: clear the connectors or set them so that every section starts at the matching place, reduce the twist, or add intermediate sections",
        )
    } else if folded {
        (
            format!("the lofted surface folds over itself, so part of it would face into the solid ({})", ents.join(", ")),
            "the sections are paired with a twist: clear the connectors or set them so that every section starts at the matching place (the seams then run straight), or add intermediate sections",
        )
    } else if cap_only {
        (
            format!("an end section is not a simple closed curve ({}): its outline folds back on itself", ents.join(", ")),
            "redraw the first or last section without nearly-coincident points (no double clicks or tiny kinks), or use fewer spline points",
        )
    } else {
        (
            format!("the lofted solid is not valid under any section matching ({})", ents.join(", ")),
            "use sections with the same number of points drawn in the same direction, add intermediate sections, or set the start points of the sections (connectors)",
        )
    };
    Err(LoftError::with(INVALID_RESULT, &detail, hint))
}

/// Model tolerance of the validity gate (the `validate` query default).
const GATE_TOL: f64 = 1e-6;

/// Alternative matchings tried, in order, when the default matching gives an invalid solid.
const RETRIES: [Strategy; 6] = [
    Strategy { shift: 0, flip: false, even: false, keep_starts: true },
    Strategy { shift: 0, flip: false, even: true, keep_starts: false },
    Strategy { shift: 1, flip: false, even: false, keep_starts: false },
    Strategy { shift: 0, flip: true, even: false, keep_starts: false },
    Strategy { shift: 0, flip: true, even: true, keep_starts: false },
    Strategy { shift: 2, flip: false, even: true, keep_starts: false },
];

fn loft_once(feature: &str, profiles: &[ProfileIn], opts: &LoftOpts, strat: Strategy) -> Result<LoftOut, LoftError> {
    if profiles.len() < 2 {
        return Err(LoftError::new(PROFILES));
    }
    let chains = chains_of(profiles, opts)?;
    // different planes: the profile frames must not all coincide
    let f0 = &profiles[0].frame;
    let same_plane = profiles.iter().all(|p| {
        p.frame.z.cross(f0.z).len() < 1e-9 && (p.frame.o - f0.o).dot(f0.z).abs() < 1e-9
    });
    if same_plane {
        return Err(LoftError::new(PROFILES));
    }
    let closed = chains[0].closed;
    if chains.iter().any(|c| c.closed != closed) || (!opts.surface && !closed) {
        return Err(LoftError::new(PROFILE_OPEN));
    }
    if !opts.surface {
        let size = chains.iter().map(|c| c.pieces.iter().map(|p| p.g.length()).sum::<f64>()).fold(0.0, f64::max);
        if chains.iter().any(|c| !chain_planar(c, 1e-6 * size.max(1.0))) {
            return Err(LoftError::new(PROFILE_NOT_PLANAR));
        }
    }
    if opts.twist.is_some() && (opts.developable || profiles.len() != 2 || !opts.guides.is_empty() || opts.centre.is_some() || opts.surface || opts.start_normal.is_some() || opts.end_normal.is_some()) {
        return Err(LoftError::failed(
            "a twisted loft joins exactly two sections and takes no guides, centre line, end tension or developable mode",
            "remove the guides, centre line and end conditions, or clear the twist",
        ));
    }
    if opts.developable && (profiles.len() != 2 || !opts.guides.is_empty() || opts.centre.is_some() || opts.surface || opts.start_normal.is_some() || opts.end_normal.is_some()) {
        return Err(LoftError::failed(
            "a developable loft joins exactly two sections and takes no guides, centre line or end tension",
            "remove the guides, centre line and end conditions, or turn the developable mode off",
        ));
    }
    let mut spiral_volume = None;
    let mut twist_off = None;
    let (mut st, grails) = if let Some(tw) = opts.twist {
        let sp = spiral::stations(chains, tw)?;
        spiral_volume = Some(sp.volume);
        twist_off = sp.off;
        (sp.st, sp.rails)
    } else if opts.developable {
        (developable::stations(chains)?, vec![])
    } else if opts.guides.is_empty() {
        (stations::match_chains_strategy(chains, &opts.connectors, strat), vec![])
    } else {
        let g = guides::guided_stations(chains, &opts.guides)?;
        (g.st, g.rails)
    };
    if !st.is_consistent() {
        return Err(LoftError::failed("the sections could not be brought to a common structure", "redraw the sections as simple closed curves with the same number of points"));
    }
    // the profile stations (before a centre line adds intermediate ones)
    let starts: Vec<Vec3> = st.chains.iter().filter_map(|c| c.pieces.first().map(|p| p.g.start())).collect();
    // end constraints: the profile normal pointing into the loft
    let mut ends = Ends::default();
    let cen: Vec<Vec3> = st.chains.iter().map(|c| c.centroid()).collect();
    let k = cen.len();
    if k < 2 || profiles.len() < 2 {
        return Err(LoftError::failed("a loft needs at least two sections", "select two or more sections"));
    }
    let leaning = |a: Option<f64>| a.map_or(false, |a| (a - 90.0).abs() > 1e-9);
    if (opts.start_normal.is_some() && leaning(opts.start_angle)) || (opts.end_normal.is_some() && leaning(opts.end_angle)) {
        if !opts.guides.is_empty() || opts.centre.is_some() || !st.closed || st.chains.iter().any(|c| c.is_point()) {
            return Err(LoftError::with(
                CONDITION_COMBO,
                "an end condition with an angle other than 90 degrees needs a plain loft between closed sections",
                "set the angle to 90, or remove the guides / centre line / point end, or use closed sections",
            ));
        }
    }
    if let Some(t) = opts.start_normal {
        let mut n = profiles[0].frame.z;
        if n.dot(cen[1] - cen[0]) < 0.0 {
            n = -n;
        }
        let a = opts.start_angle.unwrap_or(90.0);
        if leaning(Some(a)) {
            let r = a.to_radians();
            ends.d0 = Some(n * (t * r.sin()));
            ends.lean[0] = lean_of(&st.chains[0], profiles[0].frame.z, t * r.cos())?;
        } else {
            ends.d0 = Some(n * t);
        }
    }
    if let Some(t) = opts.end_normal {
        let mut n = profiles[profiles.len() - 1].frame.z;
        if n.dot(cen[k - 1] - cen[k - 2]) < 0.0 {
            n = -n;
        }
        let a = opts.end_angle.unwrap_or(90.0);
        if leaning(Some(a)) {
            let r = a.to_radians();
            ends.d1 = Some(n * (t * r.sin()));
            // the condition is symmetric: leaning outward at the last profile means the rail arrives from the outside
            ends.lean[1] = lean_of(&st.chains[k - 1], profiles[profiles.len() - 1].frame.z, -t * r.cos())?;
        } else {
            ends.d1 = Some(n * t);
        }
    }
    // centre line: the sections between the profiles follow the spine (ck-ops/src/loft/centre.rs)
    let mut centre_radial = None;
    if let Some(sp) = opts.centre.as_ref() {
        let curved = !sp.straight;
        if curved && !opts.guides.is_empty() {
            return Err(LoftError::with(
                centre::GUIDES,
                "a curved centre line cannot be combined with guides",
                "remove the guides, or use a straight centre line",
            ));
        }
        if curved && st.chains.iter().any(|c| c.is_point()) {
            return Err(LoftError::with(
                centre::APEX,
                "a curved centre line cannot be combined with a point (apex) end section",
                "remove the centre line, or end the loft with a closed profile",
            ));
        }
        let planes: Vec<(Vec3, Vec3, f64)> = profiles.iter().zip(st.chains.iter()).map(|(p, c)| (p.frame.o, p.frame.z, centre::circumradius(c))).collect();
        let mut sp = sp.clone();
        let s = sp.locate(&planes).map_err(|i| {
            LoftError::with(
                centre::REACH,
                &format!("the centre line does not reach profile {}", i + 1),
                "extend the centre line so that it crosses the plane of every profile (or stops within the profile's size of it)",
            )
        })?;
        if curved {
            let (dense, radial) = centre::expand(&st, &sp, &s, ends.d0, ends.d1)?;
            st = dense;
            centre_radial = Some(radial);
        }
    }
    let cen: Vec<Vec3> = st.chains.iter().map(|c| c.centroid()).collect();
    let k = cen.len();
    if st.chains[0].is_point() {
        ends.d0 = None;
        ends.apex[0] = Some(opts.apex_tangent.unwrap_or(1.0).clamp(0.0, 2.0));
        ends.auto = opts.apex_tangent.is_none();
    }
    if st.chains[k - 1].is_point() {
        ends.d1 = None;
        ends.apex[1] = Some(opts.apex_tangent.unwrap_or(1.0).clamp(0.0, 2.0));
        ends.auto = opts.apex_tangent.is_none();
    }
    // with a centre line the end tangents are already part of the dense stations (centre::expand): the rails
    // through them take no end derivative of their own
    let build_ends = if centre_radial.is_some() { Ends { d0: None, d1: None, ..ends } } else { ends };
    let body = build(feature, &st, profiles, opts.surface, &grails, build_ends)?;
    // a twisted loft returns a body only when its measured volume is the integral of its section area
    if let Some(want) = spiral_volume {
        let got = ck_topo::mass::mass_props(&body).volume;
        if !((got - want).abs() <= SPIRAL_VOLUME_REL * want) {
            return Err(LoftError::failed(
                &format!("the twisted solid came out with the volume {got:.3} mm3 where its sections give {want:.3} mm3, so it is not built"),
                "reduce the twist, or loft in two steps with a middle section",
            ));
        }
    }
    Ok(LoftOut { body, starts, ends, end_centroids: [cen[0], cen[k - 1]], centre_radial, overshoot: 0.0, overshoot_tol: f64::INFINITY, local_rails: false, crossing: None, twist_off })
}

// ------------------------------------------------------------------ faces

/// Remove a zero-length end span: interior knots (multiplicity up to the degree) that sit within rounding
/// (1e-12 of the domain length) of an end knot make a sliver span whose control points coincide with the end
/// (a closed spline whose chord-length parameter sum rounds differently from its last knot, or an extra
/// clamped end knot). The curve is
/// unchanged to rounding; the sliver knots and the control points they carry are dropped.
fn drop_slivers(c: &mut BSplineCurve) {
    let p = c.degree;
    let n = c.ctrl.len();
    if c.knots.len() != n + p + 1 || n < p + 2 {
        return;
    }
    let (a, b) = (c.knots[0], c.knots[c.knots.len() - 1]);
    let eps = 1e-12 * (b - a).abs();
    // end: interior knots just below `b`
    let m = c.knots[p + 1..n].iter().filter(|&&k| b - k <= eps).count();
    if m > 0 && m <= p && c.knots[n..].iter().all(|&k| k == b) {
        let first = n - m;
        c.knots.drain(first..n);
        c.ctrl.truncate(n - m);
        if let Some(w) = c.weights.as_mut() {
            w.truncate(n - m);
        }
    }
    let n = c.ctrl.len();
    let m = c.knots[p + 1..n].iter().filter(|&&k| k - a <= eps).count();
    if m > 0 && m <= p && c.knots[..=p].iter().all(|&k| k == a) {
        c.knots.drain(p + 1..p + 1 + m);
        c.ctrl.drain(..m);
        if let Some(w) = c.weights.as_mut() {
            w.drain(..m);
        }
    }
}

/// Compatible rational B-splines of one piece over all stations: same
/// degree and knot vector, weights present on all or none.
/// Err (never a panic downstream) when the curves still do not agree on the control point count.
fn compat(mut cs: Vec<BSplineCurve>) -> Result<Vec<BSplineCurve>, LoftError> {
    let mismatch = || LoftError::failed("loft sections cannot be matched: their spline pieces have incompatible knots", "redraw the sections with the same number of points, or simplify them");
    if cs.is_empty() || cs.iter().any(|c| c.ctrl.is_empty() || c.knots.is_empty()) {
        return Err(mismatch());
    }
    let p = cs.iter().map(|c| c.degree).max().unwrap();
    for c in cs.iter_mut() {
        drop_slivers(c);
    }
    for c in cs.iter_mut() {
        if c.degree < p {
            *c = c.elevate(p - c.degree);
        }
    }
    // knots that agree to rounding (1e-12) are made bit-equal where no curve holds two distinct values
    // inside the group, so rounding noise does not become near-zero spans
    {
        let mut vals: Vec<f64> = cs.iter().flat_map(|c| c.knots.iter().copied()).collect();
        vals.sort_by(|a, b| a.total_cmp(b));
        let mut groups: Vec<(f64, f64)> = vec![];
        for v in vals {
            match groups.last_mut() {
                Some(g) if v - g.1 <= 1e-12 => g.1 = v,
                _ => groups.push((v, v)),
            }
        }
        for (lo, hi) in groups.into_iter().filter(|g| g.0 != g.1) {
            for c in cs.iter_mut() {
                let inside: Vec<f64> = ck_geom::nurbs::basis::distinct_knots(&c.knots).into_iter().filter(|&k| k >= lo && k <= hi).collect();
                if inside.len() == 1 {
                    for k in c.knots.iter_mut().filter(|k| **k >= lo && **k <= hi) {
                        *k = lo;
                    }
                }
            }
        }
    }
    // union of knots, by exact value: a tolerance would merge near-equal knots of one curve into a
    // multiplicity above the degree (knot insertion is capped there), so the curves could not agree
    let mut all: Vec<(f64, usize)> = vec![];
    for c in &cs {
        for k in ck_geom::nurbs::basis::distinct_knots(&c.knots) {
            let m = ck_geom::nurbs::basis::multiplicity(&c.knots, k, 0.0);
            match all.iter_mut().find(|(x, _)| *x == k) {
                Some(e) => e.1 = e.1.max(m),
                None => all.push((k, m)),
            }
        }
    }
    for c in cs.iter_mut() {
        for &(k, m) in &all {
            let have = ck_geom::nurbs::basis::multiplicity(&c.knots, k, 0.0);
            if have < m {
                *c = c.insert_knot(k, m - have);
            }
        }
    }
    if cs.iter().any(|c| c.weights.is_some()) {
        for c in cs.iter_mut() {
            if c.weights.is_none() {
                c.weights = Some(vec![1.0; c.ctrl.len()]);
            }
        }
    }
    let n = cs[0].ctrl.len();
    if cs.iter().any(|c| c.ctrl.len() != n || c.degree != p || c.knots.len() != cs[0].knots.len() || c.weights.as_ref().is_some_and(|w| w.len() != n)) {
        return Err(mismatch());
    }
    Ok(cs)
}

struct Side {
    surface: Surface,
    /// Station curves (compatible NURBS), index = station.
    cs: Vec<BSplineCurve>,
    /// Plane frame when the face is a flat quad of straight pieces.
    plane: Option<Frame>,
}

fn side(st: &Stations, j: usize, ends: Ends) -> Result<Side, LoftError> {
    let k = st.chains.len();
    let pieces: Vec<&Geom3> = st.chains.iter().filter_map(|c| c.pieces.get(j).map(|p| &p.g)).collect();
    if k < 2 || pieces.len() != k {
        return Err(LoftError::failed("a section has no piece to match", "redraw the sections with the same number of points"));
    }
    let cs = compat(pieces.iter().map(|g| g.to_nurbs()).collect())?;
    // a leaning end condition: the sampled blend carries the outward part of the end tangent along the outline
    if ends.leaning() {
        return Ok(Side { surface: blend_surface(&cs, &st.ts, ends)?, cs, plane: None });
    }
    // flat quad of straight pieces (every station's piece in one plane)
    if !ends.any() && pieces.iter().all(|g| g.is_line()) {
        let (a0, b0, a1, b1) = (pieces[0].start(), pieces[0].end(), pieces[k - 1].start(), pieces[k - 1].end());
        let x = (b0 - a0).try_normalize();
        let z = (b0 - a0).cross(a1 - a0).try_normalize();
        if let (Some(x), Some(z)) = (x, z) {
            let size = a0.dist(b0).max(a0.dist(a1)).max(1.0);
            let flat = pieces.iter().all(|g| (g.start() - a0).dot(z).abs() <= 1e-9 * size && (g.end() - a0).dot(z).abs() <= 1e-9 * size);
            // more than two stations: the rails through the piece's two vertices must be straight too (a middle
            // station shifted sideways in the plane gives curved rails and a free-form face)
            let starts: Vec<Vec3> = pieces.iter().map(|g| g.start()).collect();
            let ends_v: Vec<Vec3> = pieces.iter().map(|g| g.end()).collect();
            let straight = k == 2 || (rail_is_straight(&st.ts, &starts) && rail_is_straight(&st.ts, &ends_v));
            if flat && straight {
                let frame = Frame { o: a0, x, y: z.cross(x), z };
                return Ok(Side { surface: Surface::Plane { frame }, cs, plane: Some(frame) });
            }
        }
    }
    let same_weights = (1..k).all(|q| {
        (0..cs[0].ctrl.len()).all(|i| (cs[q].weight(i) - cs[0].weight(i)).abs() <= 1e-13)
    });
    if k > 2 && !same_weights {
        return Ok(Side { surface: blend_surface(&cs, &st.ts, ends)?, cs, plane: None });
    }
    let nu = cs[0].ctrl.len();
    if nu == 0 {
        return Err(LoftError::failed("a section piece has no control points", "redraw the section"));
    }
    // control points interpolated by the natural spline per control index
    // (weights agree, or there are only two stations: then the homogeneous
    // blend and this coincide)
    let mut cols: Vec<Vec<[f64; 4]>> = vec![];
    let mut vdeg = 1;
    let mut vknots = vec![];
    for i in 0..nu {
        let hp: Vec<[f64; 4]> = cs
            .iter()
            .map(|c| {
                let w = c.weight(i);
                let p = c.ctrl[i];
                [p.x * w, p.y * w, p.z * w, w]
            })
            .collect();
        let hd = |d: Option<Vec3>, c: &BSplineCurve| d.map(|v| [v.x * c.weight(i), v.y * c.weight(i), v.z * c.weight(i), 0.0]);
        let (mut d0, mut d1) = (hd(ends.d0, &cs[0]), hd(ends.d1, &cs[k - 1]));
        if k > 2 {
            if let Some(f) = ends.apex[0] {
                d0 = Some(apex_rail(&hp[0], &hp[1], st.ts[1] - st.ts[0], f));
            }
            if let Some(f) = ends.apex[1] {
                d1 = Some(apex_rail(&hp[k - 2], &hp[k - 1], st.ts[k - 1] - st.ts[k - 2], f));
            }
        }
        let (d, kn, q) = smooth::through_ends(&st.ts, &hp, d0, d1).map_err(|_| failed_at("side",1))?;
        vdeg = d;
        vknots = kn;
        cols.push(q);
    }
    let nv = cols.first().map_or(0, |c| c.len());
    if nv == 0 || cols.iter().any(|c| c.len() != nv) {
        return Err(LoftError::failed("the loft surface could not be interpolated", "use fewer or evenly spaced sections"));
    }
    let mut ctrl = Vec::with_capacity(nu * nv);
    let mut wts = Vec::with_capacity(nu * nv);
    for col in &cols {
        for q in col {
            ctrl.push(Vec3::new(q[0] / q[3], q[1] / q[3], q[2] / q[3]));
            wts.push(q[3]);
        }
    }
    let rational = cs.iter().any(|c| c.weights.is_some()) && wts.iter().any(|w| (w - 1.0).abs() > 1e-14);
    let surf = BSplineSurface::new(
        cs[0].degree,
        vdeg,
        cs[0].knots.clone(),
        vknots,
        nu,
        nv,
        ctrl,
        if rational { Some(wts) } else { None },
    )
    .map_err(|e| LoftError::failed(&format!("the loft side surface is inconsistent ({e}))"), "simplify the sections (fewer points, the same number of points in every section) or add intermediate sections"))?;
    Ok(Side { surface: Surface::BSpline(Box::new(surf)), cs, plane: None })
}

/// Do the natural rails (zero second derivative at the apex, the original kernel's behaviour) of a point-ended loft dent
/// or fold? Every rail's distance from the loft axis (last real section centroid to the apex) must fall monotonically
/// along the apex span and stay above the straight line to the apex (within 3 percent of its start): a rail below that
/// line is an indented tip, one that grows again is a fold. Only then are the rails clamped to the chord.
fn apex_natural_is_bad(st: &Stations, nv: usize) -> bool {
    let k = st.chains.len();
    let vp = |s: usize, i: usize| -> Vec3 {
        let c = &st.chains[s];
        let n = c.pieces.len();
        if i < n { c.pieces[i].g.start() } else { c.pieces[n - 1].g.end() }
    };
    for (a, nb) in [(0usize, 1usize), (k - 1, k.wrapping_sub(2))] {
        if k < 3 || !st.chains[a].is_point() || nb >= k {
            continue;
        }
        let apex = st.chains[a].centroid();
        let cen = st.chains[nb].centroid();
        let Some(u) = (apex - cen).try_normalize() else { continue };
        let len = apex.dist(cen);
        let lat = |p: Vec3| {
            let d = p - cen;
            (d - u * d.dot(u)).len()
        };
        // tolerances scale with the section, not with the rail (a rail near the axis has a tiny lateral distance)
        let size = (0..nv).map(|i| lat(vp(nb, i))).fold(0.0, f64::max);
        if size < 1e-9 * len.max(1.0) {
            continue;
        }
        for i in 0..nv {
            let pts: Vec<Vec3> = (0..k).map(|s| vp(s, i)).collect();
            let lat0 = lat(pts[nb]);
            let q: Vec<[f64; 3]> = pts.iter().map(|p| [p.x, p.y, p.z]).collect();
            let Ok((deg, kn, c)) = smooth::through(&st.ts, &q) else { continue };
            let Ok(cur) = BSplineCurve::new(deg, kn, c.iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect()) else { continue };
            let (t0, t1) = (st.ts[nb], st.ts[a]);
            let mut prev = lat0;
            for m in 1..32 {
                let p = cur.eval(t0 + (t1 - t0) * m as f64 / 32.0);
                let s = ((p - cen).dot(u) / len).clamp(0.0, 1.0);
                let l = lat(p);
                if l > prev + 0.01 * size || l < lat0 * (1.0 - s) - 0.02 * size {
                    return true;
                }
                prev = l;
            }
        }
    }
    false
}

/// The rail derivative at a point (apex) end: the chord from the end to its neighbour station over the parameter
/// span, times the factor `f` (`apexTangent`). Same sign convention as the end normals (derivative in increasing
/// loft parameter), so for a point at the start pass `(apex, neighbour)` and for one at the end `(neighbour, apex)`.
fn apex_rail<const N: usize>(a: &[f64; N], b: &[f64; N], dt: f64, f: f64) -> [f64; N] {
    let mut d = [0.0; N];
    if dt > 0.0 {
        for c in 0..N {
            d[c] = f * (b[c] - a[c]) / dt;
        }
    }
    d
}

/// Side face of three or more stations whose profile pieces carry different
/// rational weights (arcs of different sweep, arcs with lines).
///
/// Oracle (random 3-station arc lofts, mesh vertices of the face): the
/// surface is the point blend `S(u, v) = sum_k b_k(v) C_k(u)` of the exact
/// station curves `C_k` (matched at the same NURBS parameter `u`) with the
/// natural-spline cardinal functions `b_k` of the rails, NOT a NURBS in the
/// homogeneous control points (mass off by ~1e-3) nor in separate point /
/// weight nets. The blend is not a rational spline, so it is represented
/// by a bicubic interpolant: exact (cubic) in `v`, interpolated at `U`
/// parameter samples in `u` (error ~1e-8 for arcs).
fn blend_surface(cs: &[BSplineCurve], ts: &[f64], ends: Ends) -> Result<Surface, LoftError> {
    let Some(c0) = cs.first() else { return Err(failed_at("blend_surface",1)) };
    let spans = ck_geom::nurbs::basis::distinct_knots(&c0.knots).len().saturating_sub(1).max(1);
    let n = 24 * spans + 1;
    let us: Vec<f64> = (0..n).map(|a| a as f64 / (n - 1) as f64).collect();
    // v-direction: control points of the natural spline through C_k(u_a)
    let mut vdeg = 3;
    let mut vknots = vec![];
    let mut q: Vec<Vec<Vec3>> = vec![]; // [a][j]
    for &u in &us {
        let pts: Vec<[f64; 3]> = cs.iter().map(|c| { let p = c.eval(u); [p.x, p.y, p.z] }).collect();
        let kk = pts.len();
        let (mut d0, mut d1) = (Ends::arr(ends.d0), Ends::arr(ends.d1));
        for (d, l, c) in [(&mut d0, ends.lean[0], &cs[0]), (&mut d1, ends.lean[1], &cs[kk - 1])] {
            if let (Some(l), Some(dv)) = (l, d.as_mut()) {
                if let Some(t) = c.derivs(u, 1).get(1) {
                    let o = l.at(*t);
                    *dv = [dv[0] + o.x, dv[1] + o.y, dv[2] + o.z];
                }
            }
        }
        if kk > 2 {
            if let Some(f) = ends.apex[0] {
                d0 = Some(apex_rail(&pts[0], &pts[1], ts[1] - ts[0], f));
            }
            if let Some(f) = ends.apex[1] {
                d1 = Some(apex_rail(&pts[kk - 2], &pts[kk - 1], ts[kk - 1] - ts[kk - 2], f));
            }
        }
        let (d, kn, c) = smooth::through_ends(ts, &pts, d0, d1).map_err(|_| failed_at("blend_surface",2))?;
        vdeg = d;
        vknots = kn;
        q.push(c.iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect());
    }
    let nv = q.first().map_or(0, |r| r.len());
    if nv == 0 || q.iter().any(|r| r.len() != nv) {
        return Err(failed_at("blend_surface",3));
    }
    // u-direction: cubic interpolation through the samples of every row j
    let ku = ck_geom::fit::averaged_knots(&us, 3);
    let mut ctrl = vec![Vec3::new(0.0, 0.0, 0.0); n * nv];
    for j in 0..nv {
        let col: Vec<Vec3> = (0..n).map(|a| q[a][j]).collect();
        let c = ck_geom::fit::interpolate_with(&col, 3, &us, ku.clone()).map_err(|_| failed_at("blend_surface",4))?;
        for a in 0..n {
            ctrl[a * nv + j] = c.ctrl[a];
        }
    }
    let surf = BSplineSurface::new(3, vdeg, ku, vknots, n, nv, ctrl, None).map_err(|_| failed_at("blend_surface",5))?;
    Ok(Surface::BSpline(Box::new(surf)))
}

/// Side face with a guide as (one of) its rails: the Gordon surface
/// `S = ruled(L, R) + blend(stations) - blend(ruled stations)` sampled and
/// interpolated by a bicubic B-spline (the same representation as
/// [`blend_surface`]); `lf` / `rf` give the left / right rail at the loft
/// parameter `v`.
/// The two rails of a side as exact B-splines over the loft parameter, when the side is ruled between them exactly: two
/// sections, a straight piece in each, both rails guide curves (or a straight rail beside a guide curve), non-rational.
fn exact_rails(st: &Stations, j: usize, jn: usize, total: f64, rails: &[(Curve, f64, f64)], guided: &dyn Fn(usize) -> bool) -> Option<(BSplineCurve, BSplineCurve)> {
    if st.chains.len() != 2 || st.is_dense(0) || st.is_dense(1) || !(0..2).all(|q| st.chains[q].pieces.get(j).is_some_and(|p| p.g.is_line())) {
        return None;
    }
    let one = |i: usize| -> Option<BSplineCurve> {
        let (c, t0, t1) = rails.get(i)?;
        match c {
            Curve::BSpline(b) if guided(i) && !b.is_rational() => Some(b.clone()),
            Curve::Line { .. } => BSplineCurve::new(1, vec![0.0, 0.0, total, total], vec![c.eval(*t0), c.eval(*t1)]).ok(),
            _ => None,
        }
    };
    Some((one(j)?, one(jn)?))
}

fn gordon_side(st: &Stations, j: usize, lf: &dyn Fn(f64) -> Vec3, rf: &dyn Fn(f64) -> Vec3, ends: Ends, exact: Option<(BSplineCurve, BSplineCurve)>) -> Result<Side, LoftError> {
    let k = st.chains.len();
    let pieces: Vec<&Geom3> = st.chains.iter().filter_map(|c| c.pieces.get(j).map(|p| &p.g)).collect();
    if k < 2 || pieces.len() != k || st.ts.len() != k {
        return Err(LoftError::failed("a section has no piece to match", "redraw the sections with the same number of points"));
    }
    let cs = compat(pieces.iter().map(|g| g.to_nurbs()).collect())?;
    if let Some((l, r)) = exact {
        // straight station pieces whose ends lie on the rails: the Gordon sum is the ruled surface between the rails
        let rs = compat(vec![l, r])?;
        let nv = rs[0].ctrl.len();
        let mut ctrl = Vec::with_capacity(2 * nv);
        for c in &rs {
            ctrl.extend(c.ctrl.iter().copied());
        }
        let surf = BSplineSurface::new(1, rs[0].degree, vec![0.0, 0.0, 1.0, 1.0], rs[0].knots.clone(), 2, nv, ctrl, None).map_err(|_| failed_at("gordon_side", 7))?;
        return Ok(Side { surface: Surface::BSpline(Box::new(surf)), cs, plane: None });
    }
    let ts = &st.ts;
    let spans = ck_geom::nurbs::basis::distinct_knots(&cs[0].knots).len().saturating_sub(1).max(1);
    let n = 24 * spans + 1;
    let us: Vec<f64> = (0..n).map(|a| a as f64 / (n - 1) as f64).collect();
    let per = guides::RAIL_SAMPLES;
    let mut vs: Vec<f64> = vec![];
    for s in 0..k - 1 {
        for i in 0..per {
            vs.push(ts[s] + (ts[s + 1] - ts[s]) * (i as f64 / per as f64));
        }
    }
    vs.push(ts[k - 1]);
    let spline = |xs: &[f64], pts: &[Vec3]| -> Result<BSplineCurve, LoftError> {
        let q: Vec<[f64; 3]> = pts.iter().map(|p| [p.x, p.y, p.z]).collect();
        let (d, kn, c) = smooth::through_ends(xs, &q, Ends::arr(ends.d0), Ends::arr(ends.d1)).map_err(|_| failed_at("gordon_side",1))?;
        BSplineCurve::new(d, kn, c.iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect()).map_err(|_| failed_at("gordon_side",2))
    };
    let mut vdeg = 3;
    let mut vknots = vec![];
    let mut q: Vec<Vec<Vec3>> = vec![]; // [a][i]
    for &u in &us {
        let cp: Vec<Vec3> = cs.iter().map(|c| c.eval(u)).collect();
        let tp: Vec<Vec3> = ts.iter().map(|&t| lf(t) * (1.0 - u) + rf(t) * u).collect();
        let (cc, tc) = (spline(ts, &cp)?, spline(ts, &tp)?);
        let row: Vec<Vec3> = vs.iter().map(|&v| lf(v) * (1.0 - u) + rf(v) * u + cc.eval(v) - tc.eval(v)).collect();
        let r3: Vec<[f64; 3]> = row.iter().map(|p| [p.x, p.y, p.z]).collect();
        let (d, kn, c) = smooth::through_ends(&vs, &r3, Ends::arr(ends.d0), Ends::arr(ends.d1)).map_err(|_| failed_at("gordon_side",3))?;
        vdeg = d;
        vknots = kn;
        q.push(c.iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect());
    }
    let nv = q.first().map_or(0, |r| r.len());
    if nv == 0 || q.iter().any(|r| r.len() != nv) {
        return Err(failed_at("gordon_side",4));
    }
    let ku = ck_geom::fit::averaged_knots(&us, 3);
    let mut ctrl = vec![Vec3::new(0.0, 0.0, 0.0); n * nv];
    for jj in 0..nv {
        let col: Vec<Vec3> = (0..n).map(|a| q[a][jj]).collect();
        let c = ck_geom::fit::interpolate_with(&col, 3, &us, ku.clone()).map_err(|_| failed_at("gordon_side",5))?;
        for a in 0..n {
            ctrl[a * nv + jj] = c.ctrl[a];
        }
    }
    let surf = BSplineSurface::new(3, vdeg, ku, vknots, n, nv, ctrl, None).map_err(|_| failed_at("gordon_side",6))?;
    Ok(Side { surface: Surface::BSpline(Box::new(surf)), cs, plane: None })
}

/// The matching vertices `pts` of the stations lie on a line, at positions proportional to the station parameters
/// `ts`: the natural rail through them is that straight line.
fn rail_is_straight(ts: &[f64], pts: &[Vec3]) -> bool {
    let total = pts[0].dist(pts[pts.len() - 1]);
    let d = (pts[pts.len() - 1] - pts[0]).try_normalize();
    let span = ts[ts.len() - 1] - ts[0];
    let (Some(d), true) = (d, total > 0.0 && span > 0.0) else { return false };
    pts.iter().zip(ts).all(|(p, t)| {
        let along = (*p - pts[0]).dot(d);
        (*p - pts[0] - d * along).len() <= 1e-9 * total && (along - total * (t - ts[0]) / span).abs() <= 1e-9 * total
    })
}

/// Rail through the matching vertices `pts` of the stations.
fn rail(ts: &[f64], pts: &[Vec3], ends: Ends) -> Result<(Curve, f64, f64), LoftError> {
    if pts.len() < 2 || pts.len() != ts.len() {
        return Err(LoftError::failed("a loft rail needs one point per section", "redraw the sections with the same number of points"));
    }
    if ts.len() == 2 && !ends.any() {
        let d = pts[0].dist(pts[1]);
        return Ok((Curve::line_through(pts[0], pts[1]), 0.0, d));
    }
    if !ends.any() && ts.len() > 2 && rail_is_straight(ts, pts) {
        return Ok((Curve::line_through(pts[0], pts[pts.len() - 1]), 0.0, pts[0].dist(pts[pts.len() - 1])));
    }
    let q: Vec<[f64; 3]> = pts.iter().map(|p| [p.x, p.y, p.z]).collect();
    let (mut d0, mut d1) = (Ends::arr(ends.d0), Ends::arr(ends.d1));
    let kk = q.len();
    if kk > 2 {
        if let Some(f) = ends.apex[0] {
            d0 = Some(apex_rail(&q[0], &q[1], ts[1] - ts[0], f));
        }
        if let Some(f) = ends.apex[1] {
            d1 = Some(apex_rail(&q[kk - 2], &q[kk - 1], ts[kk - 1] - ts[kk - 2], f));
        }
    }
    let (deg, kn, c) = smooth::through_ends(ts, &q, d0, d1).map_err(|_| failed_at("rail",1))?;
    let cur = BSplineCurve::new(deg, kn, c.iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect())
        .map_err(|_| failed_at("rail",2))?;
    let (a, b) = cur.domain();
    Ok((Curve::BSpline(cur), a, b))
}

/// An exact cone (or cylinder) lateral surface of a straight two-station loft between full coaxial circles.
struct ConeLoft {
    surface: Surface,
    /// Cone `u` runs the same way as the pieces (+1) or against them (-1).
    u_dir: f64,
    /// Start angle (cone `u`) of every piece at the first station, and its unsigned sweep.
    th: Vec<f64>,
    sw: Vec<f64>,
    /// Axial coordinate (cone `v`) of the last station; the first is 0.
    v1: f64,
    /// Station circles per piece: `circles[station][piece]`, parameter 0..sweep along the piece.
    circles: [Vec<Curve>; 2],
    /// The cone's `(u, v)` frame has the same handedness as the loft's `(piece, loft)` frame.
    sense: bool,
}

/// `coaxial_circle_cone`: a two-station loft (no guides, end tangents, centre line, twist or point end) whose
/// sections are full circles about one axis, in parallel planes normal to it, with every piece starting at the same
/// angle on both: the lateral faces are pieces of one exact cone (a cylinder for equal radii). Tolerance 1e-9
/// relative; anything else stays free-form.
fn coaxial_circle_cone(st: &Stations, ends: &Ends) -> Option<ConeLoft> {
    use std::f64::consts::TAU;
    if st.chains.len() != 2 || !st.closed || ends.any() || ends.apex.iter().any(|a| a.is_some()) || st.dense.iter().any(|d| *d) {
        return None;
    }
    let n = st.tags.len();
    if n == 0 || st.chains.iter().any(|c| !c.closed || c.pieces.len() != n) {
        return None;
    }
    // station circles
    struct Arc {
        c: Vec3,
        u: Vec3,
        v: Vec3,
        t0: f64,
        t1: f64,
    }
    let mut arcs: Vec<Vec<Arc>> = vec![];
    for ch in &st.chains {
        let mut row = vec![];
        for p in &ch.pieces {
            let Geom3::Conic { c, u, v, t0, t1 } = &p.g else { return None };
            row.push(Arc { c: *c, u: *u, v: *v, t0: *t0, t1: *t1 });
        }
        arcs.push(row);
    }
    let (c0, c1) = (arcs[0][0].c, arcs[1][0].c);
    let h = c0.dist(c1);
    let r0 = arcs[0][0].u.len();
    let r1 = arcs[1][0].u.len();
    let size = r0.max(r1).max(h);
    if !(h > 1e-9 * size.max(1e-300)) || !(r0 > 0.0) || !(r1 > 0.0) {
        return None;
    }
    let tol = 1e-9 * size;
    let a = (c1 - c0) * (1.0 / h);
    for (s, row) in arcs.iter().enumerate() {
        let r = if s == 0 { r0 } else { r1 };
        let cs = if s == 0 { c0 } else { c1 };
        let mut total = 0.0;
        for q in row {
            if q.c.dist(cs) > tol || (q.u.len() - r).abs() > tol || (q.v.len() - r).abs() > tol || q.u.dot(q.v).abs() > 1e-9 * r * r {
                return None;
            }
            // plane normal to the axis
            if q.u.dot(a).abs() > 1e-9 * r || q.v.dot(a).abs() > 1e-9 * r {
                return None;
            }
            total += (q.t1 - q.t0).abs();
        }
        if (total - TAU).abs() > 1e-9 {
            return None;
        }
    }
    // cone frame: z toward the larger radius (a cylinder: along the loft)
    let dr = r1 - r0;
    let cyl = dr.abs() <= 1e-9 * size;
    let fz = if !cyl && dr < 0.0 { -a } else { a };
    let v1 = fz.dot(c1 - c0);
    let ex = {
        let p = arcs[0][0].c + arcs[0][0].u * arcs[0][0].t0.cos() + arcs[0][0].v * arcs[0][0].t0.sin();
        (p - c0).try_normalize()?
    };
    let ey = fz.cross(ex);
    let frame = Frame { o: c0, x: ex, y: ey, z: fz };
    let theta = |p: Vec3, c: Vec3| (p - c).dot(ey).atan2((p - c).dot(ex));
    let wrap = |d: f64| d - TAU * (d / TAU).round();
    let pt = |q: &Arc, t: f64| q.c + q.u * t.cos() + q.v * t.sin();
    let mut u_dir = 0.0;
    let (mut th, mut sw) = (vec![], vec![]);
    let mut circles = [vec![], vec![]];
    for j in 0..n {
        let (q0, q1) = (&arcs[0][j], &arcs[1][j]);
        // direction of the piece about fz; both stations must agree
        let dir = |q: &Arc| {
            let d = q.u.cross(q.v).dot(fz) * (q.t1 - q.t0);
            if d > 0.0 { 1.0 } else { -1.0 }
        };
        let (d0, d1) = (dir(q0), dir(q1));
        if d0 != d1 || (u_dir != 0.0 && d0 != u_dir) {
            return None;
        }
        u_dir = d0;
        let (s0, s1) = ((q0.t1 - q0.t0).abs(), (q1.t1 - q1.t0).abs());
        if (s0 - s1).abs() > 1e-9 {
            return None;
        }
        let (ps0, ps1) = (pt(q0, q0.t0), pt(q1, q1.t0));
        let (pe0, pe1) = (pt(q0, q0.t1), pt(q1, q1.t1));
        let (ta, tb) = (theta(ps0, c0), theta(ps1, c1));
        let (te0, te1) = (theta(pe0, c0), theta(pe1, c1));
        if wrap(ta - tb).abs() > 1e-9 || wrap(te0 - te1).abs() > 1e-9 {
            return None;
        }
        // the end of the piece lies at start + dir * sweep
        if wrap(te0 - (ta + u_dir * s0)).abs() > 1e-9 {
            return None;
        }
        th.push(ta);
        sw.push(s0);
        for (s, (q, rr, c)) in [(q0, r0, c0), (q1, r1, c1)].into_iter().enumerate() {
            let p = pt(q, q.t0);
            let x = (p - c).try_normalize()?;
            let z = fz * u_dir;
            let y = z.cross(x);
            circles[s].push(Curve::Circle { frame: Frame { o: c, x, y, z }, r: rr });
        }
    }
    // pieces chain end to start
    for j in 0..n {
        let jn = (j + 1) % n;
        if wrap(th[j] + u_dir * sw[j] - th[jn]).abs() > 1e-9 {
            return None;
        }
    }
    let surface = if cyl {
        Surface::Cylinder { frame, r: r0 }
    } else {
        Surface::Cone { frame, r: r0, semi_angle: (dr / v1).atan() }
    };
    let v_dir = if fz.dot(a) > 0.0 { 1.0 } else { -1.0 };
    Some(ConeLoft { surface, u_dir, th, sw, v1, circles, sense: u_dir * v_dir > 0.0 })
}

fn build(feature: &str, st: &Stations, profiles: &[ProfileIn], surface: bool, grails: &[Option<guides::GuideRail>], ends: Ends) -> Result<Body, LoftError> {
    let cone = if grails.is_empty() { coaxial_circle_cone(st, &ends) } else { None };
    let k = st.chains.len();
    let n = st.tags.len();
    let closed = st.closed;
    let nv = if closed { n } else { n + 1 };
    let mut ends = ends;
    if ends.auto && (ends.apex[0].is_some() || ends.apex[1].is_some()) && !apex_natural_is_bad(st, nv) {
        ends.apex = [None, None];
    }
    let Some(&total) = st.ts.last() else {
        return Err(LoftError::failed("the sections have no loft length", "move the sections apart"));
    };
    if k < 2 || n == 0 || st.chains.iter().any(|c| c.pieces.len() < n) || !total.is_finite() {
        return Err(LoftError::failed("the sections could not be matched piece by piece", "redraw the sections as simple closed curves with the same number of points"));
    }
    let mut b = Body::new();
    let lump = b.add_lump();
    let shell = b.add_shell(lump);
    // vertices: [station][piece start (+ far end of an open chain)]
    let vp = |s: usize, i: usize| -> Vec3 {
        let c = &st.chains[s];
        if i < n {
            c.pieces[i].g.start()
        } else {
            c.pieces[n - 1].g.end()
        }
    };
    // rails: the natural spline through the stations, or the guide
    let mut rail_curves: Vec<(Curve, f64, f64)> = vec![];
    for i in 0..nv {
        match grails.get(i).and_then(|g| g.as_ref()) {
            Some(g) => {
                let (a, bb) = g.curve.domain();
                rail_curves.push((Curve::BSpline(g.curve.clone()), a, bb));
            }
            None => {
                let pts: Vec<Vec3> = (0..k).map(|s| vp(s, i)).collect();
                let mut e = ends;
                if ends.leaning() {
                    // the rail leaves a vertex with the outward part of the outline at that vertex
                    for (slot, l, c) in [(0usize, ends.lean[0], 0usize), (1, ends.lean[1], k - 1)] {
                        if let Some(l) = l {
                            let g = &st.chains[c].pieces[i % n].g;
                            if let Some(t) = piece_tangent(g, if i < n { 0.0 } else { 1.0 }) {
                                let d = if slot == 0 { &mut e.d0 } else { &mut e.d1 };
                                *d = d.map(|v| v + l.at(t));
                            }
                        }
                    }
                }
                rail_curves.push(rail(&st.ts, &pts, e)?);
            }
        }
    }
    let guided_rail = |i: usize| grails.get(i).map_or(false, |g| g.is_some());
    // position on rail `i` at the loft parameter `v`
    let rail_at = |i: usize, v: f64| -> Vec3 {
        let (c, t0, t1) = &rail_curves[i];
        match c {
            Curve::Line { .. } => c.eval(t0 + (t1 - t0) * (v / total)),
            _ => c.eval(v),
        }
    };
    // sides
    let sides: Vec<Side> = (0..n)
        .map(|j| {
            let jn = if closed { (j + 1) % n } else { j + 1 };
            if guided_rail(j) || guided_rail(jn) {
                let exact = exact_rails(st, j, jn, total, &rail_curves, &guided_rail);
                gordon_side(st, j, &|v| rail_at(j, v), &|v| rail_at(jn, v), ends, exact)
            } else {
                side(st, j, ends)
            }
        })
        .collect::<Result<_, _>>()?;
    let faces: Vec<FaceId> = (0..n)
        .map(|j| {
            let f = b.add_face(shell, cone.as_ref().map_or_else(|| sides[j].surface.clone(), |c| c.surface.clone()), true, FaceName::side(feature, &st.tags[j]));
            if let Some(c) = &cone {
                b.faces[f.idx()].sense = c.sense;
            }
            f
        })
        .collect();
    // a point end (apex) has no cap, no end edges, and one shared vertex
    let (pt0, pt1) = (st.chains[0].is_point(), st.chains[k - 1].is_point());
    let caps = if surface {
        None
    } else {
        let fr0 = profiles[0].frame;
        let fr1 = profiles[profiles.len() - 1].frame;
        let f0 = (!pt0).then(|| b.add_face(shell, Surface::Plane { frame: fr0 }, true, FaceName::cap(feature, 0, None)));
        let f1 = (!pt1).then(|| b.add_face(shell, Surface::Plane { frame: fr1 }, true, FaceName::cap(feature, 1, None)));
        Some((f0, f1, fr0, fr1))
    };
    // a piece collapsed to a point (a corner of a developable loft) has no edge: its two end vertices are one
    let degenerate = |s: usize, j: usize| -> bool {
        let g = &st.chains[s].pieces[j].g;
        let p = g.start();
        g.end().dist(p) <= 1e-12 * (1.0 + p.len()) && g.at(0.5).dist(p) <= 1e-12 * (1.0 + p.len()) && g.at(0.25).dist(p) <= 1e-12 * (1.0 + p.len())
    };
    let ends_of = |b: &mut Body, s: usize, pt: bool| -> Vec<VertexId> {
        if pt {
            let v = b.add_vertex(vp(s, 0));
            vec![v; nv]
        } else {
            let mut v: Vec<VertexId> = (0..nv).map(|i| b.add_vertex(vp(s, i))).collect();
            for j in 0..n {
                if degenerate(s, j) {
                    let jn = if closed { (j + 1) % n } else { j + 1 };
                    let keep = v[j.min(jn)];
                    // every vertex of the run takes the first one's id
                    let old = v[j.max(jn)];
                    for x in v.iter_mut() {
                        if *x == old {
                            *x = keep;
                        }
                    }
                }
            }
            v
        }
    };
    let v0: Vec<VertexId> = ends_of(&mut b, 0, pt0);
    let v1: Vec<VertexId> = ends_of(&mut b, k - 1, pt1);
    // rails
    let mut rails: Vec<(EdgeId, bool)> = vec![];
    for i in 0..nv {
        let (c, t0, t1) = rail_curves[i].clone();
        rails.push((b.add_edge(c.clone(), t0, t1, v0[i], v1[i]), matches!(c, Curve::Line { .. })));
    }
    // cap edges
    let cap_edge = |b: &mut Body, s: usize, j: usize, va: VertexId, vb: VertexId| -> (EdgeId, Curve, f64, f64) {
        if let Some(cn) = &cone {
            let c = cn.circles[if s == 0 { 0 } else { 1 }][j].clone();
            return (b.add_edge(c.clone(), 0.0, cn.sw[j], va, vb), c, 0.0, cn.sw[j]);
        }
        let c = &sides[j].cs[s];
        let g = &st.chains[s].pieces[j].g;
        // a face with any curved station piece keeps ALL its station edges as
        // (elevated) B-splines, lines included (oracle: `pts 4`, no `line`)
        let all_lines = (0..k).all(|q| st.is_dense(q) || st.chains[q].pieces[j].g.is_line());
        let (curve, t0, t1) = if all_lines {
            let d = g.start().dist(g.end());
            (Curve::line_through(g.start(), g.end()), 0.0, d)
        } else {
            (Curve::BSpline(c.clone()), 0.0, 1.0)
        };
        (b.add_edge(curve.clone(), t0, t1, va, vb), curve, t0, t1)
    };
    let mut e0 = vec![];
    for j in 0..n {
        e0.push((!pt0 && !degenerate(0, j)).then(|| cap_edge(&mut b, 0, j, v0[j], v0[(j + 1) % nv.max(1)])));
    }
    let mut e1 = vec![];
    for j in 0..n {
        e1.push((!pt1 && !degenerate(k - 1, j)).then(|| cap_edge(&mut b, k - 1, j, v1[j], v1[(j + 1) % nv.max(1)])));
    }
    // side loops
    for j in 0..n {
        let sd = &sides[j];
        let f = faces[j];
        let jn = if closed { (j + 1) % n } else { j + 1 };
        let lp = b.add_loop(f);
        let len0 = e0[j].as_ref().map_or(1.0, |e| e.3 - e.2);
        let len1 = e1[j].as_ref().map_or(1.0, |e| e.3 - e.2);
        let (pc_c0, pc_c1, pc_r0, pc_r1): (Option<Curve2>, Option<Curve2>, Curve2, Curve2);
        if let Some(fr) = sd.plane {
            let line_pc = |c: &Curve| match c {
                Curve::Line { o, d } => plane_line_pc(&fr, *o, *d),
                _ => unreachable!(),
            };
            pc_c0 = e0[j].as_ref().map(|e| line_pc(&e.1));
            pc_c1 = e1[j].as_ref().map(|e| line_pc(&e.1));
            let rc = |i: usize| -> Curve2 {
                let (e, _) = rails[i];
                match &b.edge(e).curve {
                    Curve::Line { o, d } => plane_line_pc(&fr, *o, *d),
                    _ => unreachable!(),
                }
            };
            pc_r0 = rc(j);
            pc_r1 = rc(jn);
        } else if let Some(cn) = &cone {
            let dir = Curve2::Line { o: Vec2::new(cn.th[j], 0.0), d: Vec2::new(cn.u_dir, 0.0) };
            pc_c0 = Some(dir);
            pc_c1 = Some(Curve2::Line { o: Vec2::new(cn.th[j], cn.v1), d: Vec2::new(cn.u_dir, 0.0) });
            let rpc = |u: f64, i: usize, b: &Body| -> Curve2 {
                let (e, _) = rails[i];
                let ed = b.edge(e);
                Curve2::Line { o: Vec2::new(u, 0.0), d: Vec2::new(0.0, cn.v1 / (ed.t1 - ed.t0)) }
            };
            pc_r0 = rpc(cn.th[j], j, &b);
            pc_r1 = rpc(cn.th[j] + cn.u_dir * cn.sw[j], jn, &b);
        } else {
            let (vlo, vhi) = (0.0, total);
            let du0 = if e0[j].as_ref().map_or(false, |e| matches!(e.1, Curve::Line { .. })) { 1.0 / len0 } else { 1.0 };
            let du1 = if e1[j].as_ref().map_or(false, |e| matches!(e.1, Curve::Line { .. })) { 1.0 / len1 } else { 1.0 };
            pc_c0 = Some(Curve2::Line { o: Vec2::new(0.0, vlo), d: Vec2::new(du0, 0.0) });
            pc_c1 = Some(Curve2::Line { o: Vec2::new(0.0, vhi), d: Vec2::new(du1, 0.0) });
            let rpc = |u: f64, i: usize, b: &Body| -> Curve2 {
                let (e, is_line) = rails[i];
                let ed = b.edge(e);
                let dv = if is_line { total / (ed.t1 - ed.t0) } else { 1.0 };
                Curve2::Line { o: Vec2::new(u, vlo), d: Vec2::new(0.0, dv) }
            };
            pc_r0 = rpc(0.0, j, &b);
            pc_r1 = rpc(1.0, jn, &b);
        }
        if let Some(e) = &e0[j] {
            b.add_coedge(lp, e.0, false, pc_c0);
        }
        b.add_coedge(lp, rails[jn].0, false, Some(pc_r1));
        if let Some(e) = &e1[j] {
            b.add_coedge(lp, e.0, true, pc_c1);
        }
        b.add_coedge(lp, rails[j].0, true, Some(pc_r0));
    }
    // caps
    if let Some((f0, f1, fr0, fr1)) = caps {
        let pc = |fr: &Frame, c: &Curve| match c {
            // arcs are rational B-splines: the plane projection is affine, so the pcurve is exact
            Curve::BSpline(bs) => Some(Curve2::BSpline(bs.map(|p| Vec2::new((p - fr.o).dot(fr.x), (p - fr.o).dot(fr.y))))),
            _ => ck_topo::make::plane_pcurve(fr, c),
        };
        if let Some(f0) = f0 {
            let l0 = b.add_loop(f0);
            for j in (0..n).rev() {
                let Some(e) = e0[j].as_ref() else { continue };
                b.add_coedge(l0, e.0, true, pc(&fr0, &e.1));
            }
            let a = ck_topo::orient::loop_uv_area(&b, l0);
            b.faces[f0.idx()].sense = a >= 0.0;
        }
        if let Some(f1) = f1 {
            let l1 = b.add_loop(f1);
            for j in 0..n {
                let Some(e) = e1[j].as_ref() else { continue };
                b.add_coedge(l1, e.0, false, pc(&fr1, &e.1));
            }
            let a = ck_topo::orient::loop_uv_area(&b, l1);
            b.faces[f1.idx()].sense = a >= 0.0;
        }
    }
    // sheets keep one name for all pieces of an entity (oracle: four
    // `F4.S.e1` faces, no `~k`); solids number them
    if !surface {
        b.number_split_faces();
        ck_topo::orient::orient_body(&mut b);
    }
    let _ = TOL;
    Ok(b)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    fn cubic(knots: Vec<f64>) -> BSplineCurve {
        let n = knots.len() - 4;
        BSplineCurve::new(3, knots, (0..n).map(|i| Vec3::new(i as f64, (i * i % 5) as f64, 0.0)).collect()).unwrap()
    }

    /// Regression: sections drawn off-grid gave pieces with knots equal to rounding (or two knots 1e-13 apart
    /// in one piece); the curves ended with different control point counts and the rail loop indexed past
    /// the shorter one (kernel panic). `compat` now agrees on the counts or reports a structured error.
    #[test]
    fn compat_near_equal_knots_agree() {
        let a = cubic(vec![0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.5, 1.0, 1.0, 1.0, 1.0]);
        let b = cubic(vec![0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.5, 0.5 + 5e-13, 0.5 + 5e-13, 0.5 + 5e-13, 1.0, 1.0, 1.0, 1.0]);
        let c = cubic(vec![0.0, 0.0, 0.0, 0.0, 0.5 + 3e-14, 0.5 + 3e-14, 0.5 + 3e-14, 1.0, 1.0, 1.0, 1.0]);
        for order in [[0, 1, 2], [2, 1, 0], [1, 0, 2]] {
            let all = [a.clone(), b.clone(), c.clone()];
            let cs = compat(order.iter().map(|&i| all[i].clone()).collect()).expect("compatible");
            assert!(cs.iter().all(|c| c.ctrl.len() == cs[0].ctrl.len() && c.knots.len() == cs[0].knots.len()));
        }
    }

    fn frame_at(y: f64) -> Frame {
        Frame { o: Vec3::new(0.0, y, 0.0), x: Vec3::new(1.0, 0.0, 0.0), y: Vec3::new(0.0, 0.0, -1.0), z: Vec3::new(0.0, 1.0, 0.0) }
    }
    fn circle_profile(y: f64, cx: f64, r: f64) -> ProfileIn {
        let mut fr = frame_at(y);
        fr.o = fr.o + fr.x * cx;
        ProfileIn {
            frame: fr,
            closed: true,
            segs: vec![SegIn { tag: "e1".into(), curve: Curve::Circle { frame: fr, r }, t0: 0.0, t1: TAU, rev: false }],
        }
    }

    fn square_profile(y: f64, h: f64) -> ProfileIn {
        let fr = frame_at(y);
        let p = |x: f64, z: f64| Vec2::new(x, -z); // frame y = -z world
        let c = [p(-h, h), p(h, h), p(h, -h), p(-h, -h)];
        let segs = (0..4)
            .map(|i| {
                let (a, b) = (c[i], c[(i + 1) % 4]);
                let (wa, wb) = (fr.o + fr.x * a.x + fr.y * a.y, fr.o + fr.x * b.x + fr.y * b.y);
                SegIn { tag: format!("e{}", i + 1), curve: Curve::line_through(wa, wb), t0: 0.0, t1: wa.dist(wb), rev: false }
            })
            .collect();
        ProfileIn { frame: fr, closed: true, segs }
    }

    fn point_profile(y: f64) -> ProfileIn {
        let mut fr = frame_at(y);
        fr.o = Vec3::new(0.0, y, 0.0);
        ProfileIn { frame: fr, closed: true, segs: vec![] }
    }

    fn check_closed(b: &Body) {
        assert!(ck_topo::check::check(b, 1e-6).is_empty(), "{:?}", ck_topo::check::check(b, 1e-6));
    }

    /// Circle -> point is a cone: V = pi r^2 h / 3; two faces (lateral halves) + base cap.
    #[test]
    fn circle_to_point_is_a_cone() {
        for flip in [false, true] {
            let ps = if flip { [point_profile(0.0), circle_profile(30.0, 0.0, 8.0)] } else { [circle_profile(0.0, 0.0, 8.0), point_profile(30.0)] };
            let out = loft("F4", &ps, &LoftOpts::default()).unwrap();
            check_closed(&out.body);
            let m = ck_topo::mass::mass_props(&out.body);
            let want = std::f64::consts::PI * 64.0 * 30.0 / 3.0;
            assert!((m.volume - want).abs() < 1e-6 * want, "{} vs {}", m.volume, want);
            assert_eq!(out.body.num_faces(), 3);
        }
    }

    /// Two coaxial circles loft to exact cone / cylinder faces (names and topology as before), either order.
    #[test]
    fn coaxial_circles_loft_to_a_cone() {
        use ck_geom::surface::Surface as S;
        for (ra, rb) in [(8.0, 5.0), (5.0, 8.0), (6.0, 6.0)] {
            for surface in [false, true] {
                let ps = [circle_profile(0.0, 0.0, ra), circle_profile(30.0, 0.0, rb)];
                let out = loft("F4", &ps, &LoftOpts { surface, ..Default::default() }).unwrap();
                let b = &out.body;
                let mut sides = 0;
                for f in b.face_ids() {
                    match &b.face(f).surface {
                        S::Cone { .. } if ra != rb => sides += 1,
                        S::Cylinder { .. } if ra == rb => sides += 1,
                        S::Plane { .. } => {}
                        other => panic!("unexpected surface {other:?}"),
                    }
                }
                assert_eq!(sides, 2);
                assert_eq!(b.num_faces(), if surface { 2 } else { 4 });
                if !surface {
                    check_closed(b);
                    let m = ck_topo::mass::mass_props(b);
                    let want = std::f64::consts::PI * 30.0 / 3.0 * (ra * ra + ra * rb + rb * rb);
                    assert!((m.volume - want).abs() < 1e-6 * want, "{} vs {}", m.volume, want);
                }
            }
        }
        // different axes (a sheared frustum) stay free-form
        let out = loft("F4", &[circle_profile(0.0, 0.0, 8.0), circle_profile(30.0, 4.0, 5.0)], &LoftOpts::default()).unwrap();
        assert!(out.body.face_ids().any(|f| matches!(out.body.face(f).surface, S::BSpline(_))));
    }

    /// Square -> point is a pyramid: V = a^2 h / 3, 4 planar triangles + base.
    #[test]
    fn square_to_point_is_a_pyramid() {
        let out = loft("F4", &[square_profile(0.0, 5.0), point_profile(12.0)], &LoftOpts::default()).unwrap();
        check_closed(&out.body);
        let m = ck_topo::mass::mass_props(&out.body);
        let want = 100.0 * 12.0 / 3.0;
        assert!((m.volume - want).abs() < 1e-6 * want, "{} vs {}", m.volume, want);
        assert_eq!(out.body.num_faces(), 5);
        assert_eq!(out.body.edge_ids().count(), 8);
    }

    /// Point -> circle -> point (a spindle through three stations) stays closed.
    #[test]
    fn point_both_ends() {
        let ps = [point_profile(0.0), circle_profile(10.0, 0.0, 6.0), point_profile(20.0)];
        let out = loft("F4", &ps, &LoftOpts::default()).unwrap();
        check_closed(&out.body);
        let m = ck_topo::mass::mass_props(&out.body);
        assert!(m.volume > 0.0 && m.volume < std::f64::consts::PI * 36.0 * 20.0, "{}", m.volume);
        let e = loft("F4", &[point_profile(0.0), circle_profile(10.0, 0.0, 6.0), point_profile(20.0), circle_profile(30.0, 0.0, 6.0)], &LoftOpts::default());
        assert!(e.is_err());
    }

    /// Guided loft (oracle `loftGuideLine`: 7 faces / 15 edges, volume 7000 for a straight
    /// guide through two edge mid-points); a bulging guide is followed exactly and the
    /// result is a valid closed solid (oracle `loftGuideSpline`: 8029.2, ours is smaller:
    /// the oracle spreads the pull wider over the profile).
    #[test]
    fn guided_loft_follows_the_guide() {
        use crate::loft::guides::GuideIn;
        let profiles = [square_profile(0.0, 10.0), square_profile(30.0, 5.0)];
        let line = GuideIn::polyline((0..=8).map(|i| Vec3::new(10.0 - 5.0 * i as f64 / 8.0, 30.0 * i as f64 / 8.0, 0.0)).collect());
        let out = loft("F5", &profiles, &LoftOpts { surface: false, guides: vec![line], ..Default::default() }).unwrap();
        assert_eq!(out.body.num_faces(), 7);
        assert_eq!(out.body.edge_ids().count(), 15);
        let m = ck_topo::mass::mass_props(&out.body);
        assert!((m.volume - 7000.0).abs() < 1e-6, "{}", m.volume);
        // bulging guide: x(y) = 10 - 5y/30 + 4 sin(pi y/30)
        let bulge = GuideIn {
            pts: (0..=60)
                .map(|i| {
                    let y = 30.0 * i as f64 / 60.0;
                    Vec3::new(10.0 - 5.0 * y / 30.0 + 4.0 * (std::f64::consts::PI * y / 30.0).sin(), y, 0.0)
                })
                .collect(),
            exact: None,
        };
        let out = loft("F5", &profiles, &LoftOpts { surface: false, guides: vec![bulge.clone()], ..Default::default() }).unwrap();
        assert!(ck_topo::check::check(&out.body, 1e-6).is_empty(), "closed manifold");
        let m = ck_topo::mass::mass_props(&out.body);
        assert!(m.volume > 7000.0 + 300.0 && m.volume < 9500.0, "{}", m.volume);
        // the guide rail (the edge between the two halves of S.e2) lies on the guide
        let rail = out.body.edge_ids().find(|&e| {
            let f: Vec<String> = out.body.edge_faces(e).iter().map(|&f| out.body.face_id_str(f)).collect();
            f.iter().any(|n| n.starts_with("F5.S.e2~1")) && f.iter().any(|n| n.starts_with("F5.S.e2~2"))
        });
        let ed = out.body.edge(rail.expect("guide rail"));
        for k in 0..=10 {
            let p = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / 10.0);
            let x = 10.0 - 5.0 * p.y / 30.0 + 4.0 * (std::f64::consts::PI * p.y / 30.0).sin();
            assert!((p.x - x).abs() < 2e-3 && p.z.abs() < 1e-9, "{p:?} vs x {x}");
        }
    }

    /// Oracle (circle r 8 -> circle r 4 shifted by 2, h 30): oblique cone
    /// frustum, volume pi h/3 (R^2 + R r + r^2) = 3518.583772020568.
    #[test]
    fn oblique_frustum_volume() {
        let out = loft("F4", &[circle_profile(0.0, 0.0, 8.0), circle_profile(30.0, 2.0, 4.0)], &LoftOpts::default()).unwrap();
        let m = ck_topo::mass::mass_props(&out.body);
        let want = std::f64::consts::PI * 10.0 * 112.0;
        assert!((m.volume - want).abs() < 1e-6 * want, "{} vs {}", m.volume, want);
    }

    /// A cross-hole through a lofted (free-form) frustum: the boolean starts its welding ladder at 10x
    /// the base tolerance for free-form operands; the result must stay a valid solid whose volume is
    /// the frustum's minus the hole (grid-integrated here).
    #[test]
    fn cross_hole_through_lofted_frustum() {
        use crate::boolean::{boolean, Op};
        use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
        let frustum = loft("F4", &[circle_profile(0.0, 0.0, 8.0), circle_profile(30.0, 2.0, 4.0)], &LoftOpts::default()).unwrap().body;
        assert!(frustum.face_ids().any(|f| matches!(frustum.face(f).surface, ck_geom::surface::Surface::BSpline(_))), "a free-form lateral face");
        let fr = Frame { o: Vec3::new(-20.0, 15.0, 0.0), x: Vec3::new(0.0, 1.0, 0.0), y: Vec3::new(0.0, 0.0, 1.0), z: Vec3::new(1.0, 0.0, 0.0) };
        let lp = ProfileLoop::new(vec![ProfileSeg::circle("e1", Vec2::new(0.0, 0.0), 2.0)]);
        let tool = extrude("T", &Profile::new(fr, vec![ProfileRegion { outer: lp, holes: vec![] }]), ExtrudeOpts { s0: 0.0, s1: 40.0, dir: None, draft: 0.0 }).unwrap();
        let out = boolean(&frustum, &tool, Op::Cut, 1e-6).expect("cut");
        assert!(out.mismatch.is_none(), "{:?}", out.mismatch);
        assert!(ck_topo::check::check(&out.body, 1e-6).is_empty());
        // hole volume: midpoint grid over the tool cylinder (axis along x at y = 15, z = 0, radius 2)
        let (nx, nr, nt) = (400usize, 40usize, 64usize);
        let mut removed = 0.0;
        for i in 0..nx {
            let x = -20.0 + 40.0 * (i as f64 + 0.5) / nx as f64;
            for j in 0..nr {
                let rr = 2.0 * (j as f64 + 0.5) / nr as f64;
                for k in 0..nt {
                    let a = TAU * (k as f64 + 0.5) / nt as f64;
                    let (y, z) = (15.0 + rr * a.cos(), rr * a.sin());
                    let (cx, rad) = (2.0 * y / 30.0, 8.0 - 4.0 * y / 30.0);
                    if (x - cx) * (x - cx) + z * z <= rad * rad {
                        removed += (40.0 / nx as f64) * (2.0 / nr as f64) * rr * (TAU / nt as f64);
                    }
                }
            }
        }
        let full = std::f64::consts::PI * 10.0 * 112.0;
        let got = ck_topo::mass::mass_props(&out.body).volume;
        assert!((got - (full - removed)).abs() < 3e-3 * full, "{got} vs {}", full - removed);
    }

    // ------------------------------------------------------------------ centre line (loft/centre.rs)

    use centre::{CentreIn, Spine};

    /// Circular arc of the x-y plane (sketch plane normal z) from `a` through `m` to `b`.
    fn arc_spine(a: [f64; 2], m: [f64; 2], b: [f64; 2]) -> Spine {
        let (ax, ay, bx, by, cx, cy) = (a[0], a[1], m[0], m[1], b[0], b[1]);
        let d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
        let ux = ((ax * ax + ay * ay) * (by - cy) + (bx * bx + by * by) * (cy - ay) + (cx * cx + cy * cy) * (ay - by)) / d;
        let uy = ((ax * ax + ay * ay) * (cx - bx) + (bx * bx + by * by) * (ax - cx) + (cx * cx + cy * cy) * (bx - ax)) / d;
        let r = ((ax - ux).powi(2) + (ay - uy).powi(2)).sqrt();
        let ang = |p: [f64; 2]| (p[1] - uy).atan2(p[0] - ux);
        let (a0, am, a1) = (ang(a), ang(m), ang(b));
        let ccw = (am - a0).rem_euclid(TAU) < (a1 - a0).rem_euclid(TAU);
        let sweep = if ccw { (a1 - a0).rem_euclid(TAU) } else { -(a0 - a1).rem_euclid(TAU) };
        let pts = (0..=256).map(|i| {
            let t = a0 + sweep * i as f64 / 256.0;
            Vec3::new(ux + r * t.cos(), uy + r * t.sin(), 0.0)
        });
        Spine::new(&CentreIn { pts: pts.collect(), joints: vec![], normal: Vec3::new(0.0, 0.0, 1.0) }).unwrap()
    }

    fn line_spine(a: [f64; 2], b: [f64; 2]) -> Spine {
        let pts = (0..=32).map(|i| Vec3::new(a[0] + (b[0] - a[0]) * i as f64 / 32.0, a[1] + (b[1] - a[1]) * i as f64 / 32.0, 0.0)).collect();
        Spine::new(&CentreIn { pts, joints: vec![], normal: Vec3::new(0.0, 0.0, 1.0) }).unwrap()
    }

    /// Square of half size `h` centred at x = `cx` on the plane y.
    fn square_at(y: f64, h: f64, cx: f64) -> ProfileIn {
        let mut p = square_profile(y, h);
        let d = Vec3::new(cx, 0.0, 0.0);
        p.frame.o = p.frame.o + d;
        for sg in p.segs.iter_mut() {
            if let Curve::Line { o, .. } = &mut sg.curve {
                *o = *o + d;
            }
        }
        p
    }

    fn with_centre(sp: Spine) -> LoftOpts {
        LoftOpts { centre: Some(sp), ..Default::default() }
    }

    fn vol(out: &LoftOut) -> f64 {
        ck_topo::mass::mass_props(&out.body).volume
    }

    fn xmax(out: &LoftOut) -> f64 {
        let t = ck_tess::mesh::tessellate(&out.body);
        t.mesh.positions.chunks(3).map(|p| p[0] as f64).fold(f64::NEG_INFINITY, f64::max)
    }

    fn mesh_area(out: &LoftOut) -> f64 {
        let t = ck_tess::mesh::tessellate(&out.body);
        let p = &t.mesh.positions;
        let v = |i: usize| Vec3::new(p[i] as f64, p[i + 1] as f64, p[i + 2] as f64);
        (0..p.len() / 9).map(|k| 0.5 * (v(9 * k + 3) - v(9 * k)).cross(v(9 * k + 6) - v(9 * k)).len()).sum()
    }

    /// Oracle volumes (tools/loft_centre_check.mjs, 1e-3 relative): the loft follows a curved centre line.
    /// Cases: arc bow 5 over a 30 span (`bow2_s5`), the arc leaving the profile centres
    /// (`shiftArc`, `offsetArc`), a spine longer than the span (`longArc`) and one that stops 5 short of the
    /// first plane (`startsAt5`), and three profiles (`bow3_s10`, `asym3`).
    #[test]
    fn centre_line_volumes_match_the_oracle() {
        let sq = |y, h| square_at(y, h, 0.0);
        let cases: Vec<(&str, Vec<ProfileIn>, Spine, f64)> = vec![
            ("bow2_s5", vec![sq(0.0, 10.0), sq(30.0, 5.0)], arc_spine([0.0, 0.0], [5.0, 15.0], [0.0, 30.0]), 6006.0109),
            ("bow2_neg5", vec![sq(0.0, 10.0), sq(30.0, 5.0)], arc_spine([0.0, 0.0], [-5.0, 15.0], [0.0, 30.0]), 6006.0109),
            ("reversed spine", vec![sq(0.0, 10.0), sq(30.0, 5.0)], arc_spine([0.0, 30.0], [5.0, 15.0], [0.0, 0.0]), 6006.0109),
            ("shiftArc", vec![sq(0.0, 10.0), sq(30.0, 5.0)], arc_spine([3.0, 0.0], [8.0, 15.0], [3.0, 30.0]), 5985.6037),
            ("offsetArc", vec![sq(0.0, 10.0), square_at(30.0, 5.0, 8.0)], arc_spine([0.0, 0.0], [5.0, 15.0], [8.0, 30.0]), 6864.3967),
            ("longArc", vec![sq(0.0, 10.0), sq(30.0, 5.0)], arc_spine([0.0, -10.0], [5.0, 15.0], [0.0, 40.0]), 6872.471),
            ("startsAt5", vec![sq(0.0, 10.0), sq(30.0, 5.0)], arc_spine([0.0, 5.0], [4.0, 17.0], [0.0, 30.0]), 6153.4935),
            ("bow3_s10", vec![sq(0.0, 10.0), sq(30.0, 8.0), sq(60.0, 5.0)], arc_spine([0.0, 0.0], [10.0, 30.0], [0.0, 60.0]), 14929.5907),
            ("asym3", vec![sq(0.0, 10.0), sq(20.0, 8.0), sq(60.0, 5.0)], arc_spine([0.0, 0.0], [8.0, 30.0], [0.0, 60.0]), 13091.0353),
        ];
        for (name, profiles, sp, want) in cases {
            let out = loft("F4", &profiles, &with_centre(sp)).unwrap_or_else(|e| panic!("{name}: {e:?}"));
            check_closed(&out.body);
            assert!((vol(&out) - want).abs() < 1e-3 * want, "{name}: {} vs {want}", vol(&out));
        }
        // circle sections follow the spine too (oracle bow2_circ: 5175.3435, 4 faces)
        let out = loft("F4", &[circle_profile(0.0, 0.0, 8.0), circle_profile(30.0, 0.0, 8.0)], &with_centre(arc_spine([0.0, 0.0], [5.0, 15.0], [0.0, 30.0]))).unwrap();
        check_closed(&out.body);
        assert!((vol(&out) - 5175.3435).abs() < 1e-3 * 5175.3435, "{}", vol(&out));
    }

    /// The bounding box and the pinned ends: the end profiles stay exactly where they are (flat caps) and the
    /// body bulges toward the bow (oracle `bow2_s5`: x max 11.592); the topology is that of the plain loft.
    #[test]
    fn centre_line_pins_the_ends_and_bows_the_body() {
        let sq = |y, h| square_at(y, h, 0.0);
        let out = loft("F4", &[sq(0.0, 10.0), sq(30.0, 5.0)], &with_centre(arc_spine([0.0, 0.0], [5.0, 15.0], [0.0, 30.0]))).unwrap();
        assert!((xmax(&out) - 11.592).abs() < 0.02, "{}", xmax(&out));
        let c0 = out.body.face_ids().find(|&f| out.body.face_id_str(f) == "F4.C0").expect("cap C0");
        assert!(matches!(out.body.face(c0).surface, ck_geom::surface::Surface::Plane { .. }));
        assert_eq!(out.starts.len(), 2, "one start per profile, not per intermediate station");
        assert_eq!(out.body.num_faces(), 6);
        assert_eq!(out.body.edge_ids().count(), 12);
    }

    /// A straight centre line (also a slanted or a longer one) is a strict no-op: the same solid as without one.
    #[test]
    fn straight_centre_line_is_a_no_op() {
        let sq = |y, h| square_at(y, h, 0.0);
        let profiles = [sq(0.0, 10.0), sq(30.0, 5.0)];
        let plain = loft("F4", &profiles, &LoftOpts::default()).unwrap();
        for sp in [line_spine([0.0, 0.0], [0.0, 30.0]), line_spine([0.0, 0.0], [8.0, 30.0]), line_spine([0.0, -10.0], [0.0, 40.0])] {
            let out = loft("F4", &profiles, &with_centre(sp)).unwrap();
            assert_eq!(out.body.num_faces(), plain.body.num_faces());
            assert_eq!(out.body.edge_ids().count(), plain.body.edge_ids().count());
            assert!((vol(&out) - vol(&plain)).abs() < 1e-12, "{}", vol(&out));
        }
        let p3 = [sq(0.0, 10.0), sq(30.0, 8.0), sq(60.0, 5.0)];
        let plain3 = loft("F4", &p3, &LoftOpts::default()).unwrap();
        let out3 = loft("F4", &p3, &with_centre(line_spine([0.0, 0.0], [0.0, 60.0]))).unwrap();
        assert!((vol(&out3) - vol(&plain3)).abs() < 1e-12);
    }

    /// Error paths: out of reach, too tight, a point end, guides (each with a code, a detail and a hint).
    #[test]
    fn centre_line_errors() {
        let sq = |y, h| square_at(y, h, 0.0);
        let profiles = [sq(0.0, 10.0), sq(30.0, 5.0)];
        // stops 15 short of the last plane (circumradius 7.07); a straight one too
        let e = loft("F4", &profiles, &with_centre(arc_spine([0.0, 0.0], [2.0, 7.5], [0.0, 15.0]))).unwrap_err();
        assert_eq!(e.code, centre::REACH);
        assert!(e.detail.is_some() && e.hint.is_some());
        assert_eq!(loft("F4", &profiles, &with_centre(line_spine([0.0, 0.0], [0.0, 15.0]))).unwrap_err().code, centre::REACH);
        // 5 short of the last plane is fine
        assert!(loft("F4", &profiles, &with_centre(arc_spine([0.0, 0.0], [3.0, 12.5], [0.0, 25.0]))).is_ok());
        // a 40 wide section on a bend of radius 5: the neighbouring sections would cross
        let wide = [sq(0.0, 20.0), sq(4.0, 20.0)];
        let e = loft("F4", &wide, &with_centre(arc_spine([0.0, -2.0], [5.0, 2.0], [0.0, 6.0]))).unwrap_err();
        assert_eq!(e.code, centre::TIGHT, "{e:?}");
        assert!(e.detail.is_some() && e.hint.is_some());
        // a point end section
        let e = loft("F4", &[sq(0.0, 10.0), point_profile(30.0)], &with_centre(arc_spine([0.0, 0.0], [5.0, 15.0], [0.0, 30.0]))).unwrap_err();
        assert_eq!(e.code, centre::APEX);
        // guides
        let line = guides::GuideIn::polyline((0..=8).map(|i| Vec3::new(10.0 - 5.0 * i as f64 / 8.0, 30.0 * i as f64 / 8.0, 0.0)).collect());
        let e = loft("F4", &profiles, &LoftOpts { guides: vec![line.clone()], ..with_centre(arc_spine([0.0, 0.0], [5.0, 15.0], [0.0, 30.0])) }).unwrap_err();
        assert_eq!(e.code, centre::GUIDES);
        // a straight centre line with guides is the guided loft
        let ok = loft("F4", &profiles, &LoftOpts { guides: vec![line], ..with_centre(line_spine([0.0, 0.0], [0.0, 30.0])) }).unwrap();
        assert!((vol(&ok) - 7000.0).abs() < 1e-6);
    }

    /// Surface lofts follow the centre line as well (open profiles): same faces, a bent (longer) sheet.
    #[test]
    fn centre_line_surface_loft() {
        let open = |y: f64, h: f64| {
            let mut p = square_profile(y, h);
            p.closed = false;
            p.segs.truncate(2);
            p
        };
        let plain = loft("F4", &[open(0.0, 10.0), open(30.0, 5.0)], &LoftOpts { surface: true, ..Default::default() }).unwrap();
        let bent = loft("F4", &[open(0.0, 10.0), open(30.0, 5.0)], &LoftOpts { surface: true, centre: Some(arc_spine([0.0, 0.0], [5.0, 15.0], [0.0, 30.0])), ..Default::default() }).unwrap();
        assert_eq!(bent.body.num_faces(), plain.body.num_faces());
        assert!((mesh_area(&bent) - mesh_area(&plain)).abs() > 0.02 * mesh_area(&plain), "{} vs {}", mesh_area(&bent), mesh_area(&plain));
        // the right corner rail is that of the closed solid (oracle bow2_s5: x max 11.592)
        assert!((xmax(&bent) - 11.592).abs() < 0.02, "{}", xmax(&bent));
    }

    /// `startNormal` together with a centre line: the end tangent constrains the local coordinates (oracle
    /// `bowStartNormal`: 7041.7017, x max 12.692).
    #[test]
    fn centre_line_with_a_start_normal() {
        let sq = |y, h| square_at(y, h, 0.0);
        let profiles = [sq(0.0, 10.0), sq(30.0, 5.0)];
        let opts = LoftOpts { start_normal: Some(1.0), ..with_centre(arc_spine([0.0, 0.0], [5.0, 15.0], [0.0, 30.0])) };
        let out = loft("F4", &profiles, &opts).unwrap();
        check_closed(&out.body);
        assert!((vol(&out) - 7041.7017).abs() < 2e-3 * 7041.7017, "{}", vol(&out));
        assert!((xmax(&out) - 12.692).abs() < 0.05, "{}", xmax(&out));
        assert!(out.ends.d0.is_some(), "the marker keeps the end tangent");
    }

    /// A plain three-profile loft whose middle section is shifted sideways: the side faces that contain all
    /// three edges are flat but their rails are curved (the plane path used to hit `unreachable!`).
    /// Oracle: 15360, x from -8 to 14.
    #[test]
    fn shifted_middle_section_keeps_flat_faces_with_curved_rails() {
        let p = [square_at(0.0, 8.0, 0.0), square_at(30.0, 8.0, 6.0), square_at(60.0, 8.0, 0.0)];
        let out = loft("F4", &p, &LoftOpts::default()).unwrap();
        check_closed(&out.body);
        assert!((vol(&out) - 15360.0).abs() < 1e-6 * 15360.0, "{}", vol(&out));
        assert!((xmax(&out) - 14.0).abs() < 0.05, "{}", xmax(&out));
    }
}
