//! `boundarySurface` (ck-model/src/features/boundary_surface.rs): one four-sided Coons patch on four boundary curves.
//!
//! Input: `boundaries`, four curve inputs in any order, or two profiles (opposite sides; the other two are
//! built between their ends: square to a G1 profile in its face's tangent plane, straight where neither is G1), each as `sweepSurface` reads its profile and path (a
//! string: an earlier curve feature, else a sketch whose curves form one chain; an object: one curve reference
//! `{kind: sketchCurve | edge | curve}`; an array: curve references in chain order). Four boundaries are put in loop
//! order ([`loop_of`]) and each is turned to run from the end of the one before it; `continuity`, `magnitude`,
//! `neighbours`, the marker's lists and the boundary numbers of the errors stay with the boundaries as listed. `continuity`: `"G0"` (default) or `"G1"`, one value for every boundary or an
//! array of one per boundary; `magnitude` (1, above 0 up to 10, or one per boundary): how strongly a G1 boundary's
//! tangent is held; a G1 boundary is made tangent to its neighbouring face, `neighbours[k]` (a face name), else the one
//! face of an edge reference `{kind: "edge", faces: [face]}` (a sheet's free edge). `tolerance` (0.001 mm): the largest
//! distance of the patch's sides from the boundary curves; `gapTolerance` (1e-5 mm): how far apart the ends of two
//! boundaries may be at a corner; `angleTolerance` (0.1 degrees): the largest angle between the patch and a G1
//! neighbour along their boundary.
//!
//! The patch is `ck_geom::nsided::coons_patch` (the bicubically blended Coons patch of the n-sided fill, on the four
//! curves; the cross derivative of a G1 side from the neighbour's normals, `cross_from_normals`). The result is one
//! sheet `<id>.P` (a surface body under the feature id) on the B-spline patch, its sides the iso lines of the patch.
//! The face normal follows, by the right-hand rule, the loop run from the first boundary listed to the earlier listed
//! of the two it meets (for boundaries listed round the loop: the order given).
//!
//! Nothing is returned unless checks independent of the construction pass on the built patch: every side, sampled
//! both ways, within `tolerance` of its boundary curve (not only at the corners); the patch corners on the corners of
//! the loop; no fold (the area element never collapses and the normal never turns over between neighbouring samples
//! of a 33 x 33 grid); no self-intersection (a 24 x 24 mesh of the patch does not cross itself); every G1 side within
//! `angleTolerance` of its neighbour and leaving it on the far side; the sheet's edges and loop valid. Before the
//! build the loop itself is checked: four boundaries, closed, no gap above `gapTolerance`, no boundary crossing
//! itself or another, no corner where the boundaries are tangent (a cusp or a smooth run-on), and for G1 the boundary
//! on its neighbour and the adjacent boundaries leaving each corner in the neighbour's tangent plane.
//!
//! Errors: boundarySurfaceNoInput, boundarySurfaceSides, boundarySurfaceGap, boundarySurfaceNotClosed,
//! boundarySurfaceCrossing, boundarySurfaceCorner, boundarySurfaceContinuity, boundarySurfaceDeviation,
//! boundarySurfaceFolds, boundarySurfaceFailed (and a boundary chain's boundarySurfaceGap / boundarySurfaceNotChain,
//! missingReference, missingSketch, invalidValue), each with `detail` and `hint`.

use super::proc_curve::{field_curve, num_field};
use super::proc_surface::{patch, publish, Offers};
use super::Brep;
use crate::regen::{codes, FeatureError, RegenState};
use crate::Feature;
use ck_core::linalg::Vec3;
use ck_geom::convert::curve_to_nurbs;
use ck_geom::curve::Curve;
use ck_geom::nsided::{coons_patch_from, cross_from_normals, NSidedError, NSidedSide};
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::surface::Surface;
use ck_json::Json;
use ck_ops::boolean::classify::{point_in_face, Where};
use ck_ops::boolean::imprint::dist_in_range;

const P: &str = "boundarySurface";
const DEFAULT_GAP: f64 = 1e-5;
const DEFAULT_TOL: f64 = 1e-3;
const DEFAULT_ANGLE: f64 = 0.1;
/// Corners closer than this (degrees) to 0 (a cusp) or 180 (a smooth run-on) are refused.
const CORNER_MIN_DEG: f64 = 2.0;
const DEG: f64 = 180.0 / std::f64::consts::PI;

fn v3(p: Vec3) -> Json {
    Json::Arr(vec![Json::Num(p.x), Json::Num(p.y), Json::Num(p.z)])
}

fn hint(e: FeatureError, h: &str) -> FeatureError {
    e.with("hint", Json::Str(h.into()))
}

fn coded(code: &str, detail: String, h: &str) -> FeatureError {
    hint(FeatureError::new(&format!("{P}{code}")).with("detail", Json::Str(detail)), h)
}

fn invalid(field: &str, detail: &str, h: &str) -> FeatureError {
    hint(FeatureError::new(codes::INVALID_VALUE).with("field", Json::Str(field.into())).with("detail", Json::Str(detail.into())), h)
}

fn pair(a: usize, b: usize) -> Json {
    Json::Arr(vec![Json::Num(a as f64), Json::Num(b as f64)])
}

/// One boundary as the loop runs it: `curve` over `[t0, t1]`, traversed backwards when `rev`.
struct Side {
    curve: Curve,
    t0: f64,
    t1: f64,
    rev: bool,
}

impl Side {
    /// The parameter at the fraction `f` of the way along the loop's direction.
    fn t(&self, f: f64) -> f64 {
        if self.rev {
            self.t1 + (self.t0 - self.t1) * f
        } else {
            self.t0 + (self.t1 - self.t0) * f
        }
    }
    fn at(&self, f: f64) -> Vec3 {
        self.curve.eval(self.t(f))
    }
    fn start(&self) -> Vec3 {
        self.at(0.0)
    }
    fn end(&self) -> Vec3 {
        self.at(1.0)
    }
    /// Unit tangent in the loop's direction (None where the curve has no direction).
    fn dir(&self, f: f64) -> Option<Vec3> {
        let d = self.curve.deriv(self.t(f));
        let d = if self.rev { -d } else { d };
        d.try_normalize()
    }
    fn length(&self) -> f64 {
        self.curve.length_between(self.t0, self.t1)
    }
    /// The boundary as a B-spline in the loop's direction.
    fn nurbs(&self) -> ck_geom::nurbs::bspline::BSplineCurve {
        let c = curve_to_nurbs(&self.curve, self.t0, self.t1);
        if self.rev {
            c.reversed()
        } else {
            c
        }
    }
    fn range(&self) -> (f64, f64) {
        (self.t0, self.t1)
    }
}

/// A neighbouring face of a G1 boundary.
struct Neighbour {
    name: String,
    surf: Surface,
    /// the body holding the face, and the face: its edges give the side of the boundary the face lies on
    body: ck_topo::body::Body,
    fid: ck_topo::body::FaceId,
    /// the diagonal of the box round the face's vertices (or of the face's surface near the boundary when it has none)
    size: f64,
}

fn neighbour(br: &Brep, name: &str) -> Result<Neighbour, FeatureError> {
    let slot = br.slot_of_face(name).ok_or_else(|| br.missing_face(name))?;
    let body = br.slot_body(slot).ok_or_else(|| FeatureError::new(codes::MISSING_REFERENCE))?;
    let fid = body.find_face(name).ok_or_else(|| crate::refs::missing_face([body], name))?;
    let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = -lo;
    for &l in &body.face(fid).loops {
        for &c in &body.lp(l).coedges {
            let q = body.vertex(body.coedge_start(c)).p;
            lo = Vec3::new(lo.x.min(q.x), lo.y.min(q.y), lo.z.min(q.z));
            hi = Vec3::new(hi.x.max(q.x), hi.y.max(q.y), hi.z.max(q.z));
        }
    }
    let size = if hi.x >= lo.x { hi.dist(lo) } else { 0.0 };
    Ok(Neighbour { name: name.into(), surf: body.face(fid).surface.clone(), body: body.clone(), fid, size })
}

/// The direction into the neighbour face across its boundary near `p` (unit, in its tangent plane): the face's outward
/// normal crossed with the direction its loop runs there (loops run counter-clockwise about the outward normal, so
/// the face lies on their left). None when no edge of the face passes within `reach` of `p`.
fn into_face(n: &Neighbour, p: Vec3, reach: f64) -> Option<Vec3> {
    let b = &n.body;
    let mut best: Option<(f64, Vec3)> = None;
    for &l in &b.face(n.fid).loops {
        for &c in &b.lp(l).coedges {
            let co = b.coedge(c);
            let e = b.edge(co.edge);
            let (t, d) = dist_in_range(&e.curve, (e.t0, e.t1), p);
            if d <= reach && best.map_or(true, |x| d < x.0) {
                let tan = e.curve.deriv(t);
                best = Some((d, if co.rev { -tan } else { tan }));
            }
        }
    }
    let (_, tan) = best?;
    let (u, v) = n.surf.closest_param(p);
    let out = b.outward_normal(n.fid, u, v);
    out.cross(tan).try_normalize()
}

/// Unit normal of the neighbour's surface at the foot of `p`, and the foot.
fn normal_at(n: &Neighbour, p: Vec3) -> (Vec3, Vec3) {
    let (u, v) = n.surf.closest_param(p);
    (n.surf.normal(u, v), n.surf.eval(u, v))
}

/// An angle in degrees with enough digits to compare with a small tolerance.
fn deg_text(x: f64) -> String {
    if x >= 0.01 {
        format!("{x:.3}")
    } else {
        format!("{x:.3e}")
    }
}

fn angle_deg(a: Vec3, b: Vec3) -> f64 {
    let (la, lb) = (a.len(), b.len());
    if !(la > 0.0 && lb > 0.0) {
        return 180.0;
    }
    (a.dot(b) / (la * lb)).clamp(-1.0, 1.0).acos() * DEG
}

/// `continuity`: one level for every boundary given, or one each.
fn continuity(f: &Feature, count: usize) -> Result<Vec<bool>, FeatureError> {
    let one = |j: &Json| -> Result<bool, FeatureError> {
        match j.as_str() {
            Some("G0") => Ok(false),
            Some("G1") => Ok(true),
            Some("G2") | Some("G3") => Err(coded(
                "Continuity",
                format!("{} was asked: a boundary surface is G0 or G1 to its neighbours", j.as_str().unwrap()),
                "use \"G1\" for a patch tangent to its neighbours; curvature continuity is not offered here",
            )
            .with("field", Json::Str("continuity".into()))),
            _ => Err(invalid("continuity", "continuity is \"G0\" or \"G1\", or an array of four of them (one per boundary)", "leave it out for G0")),
        }
    };
    match f.raw.get("continuity") {
        None | Some(Json::Null) => Ok(vec![false; count]),
        Some(Json::Arr(a)) if a.len() == count => a.iter().map(one).collect(),
        Some(Json::Arr(_)) => Err(invalid("continuity", "continuity as an array has one value per boundary", "give one value for all boundaries, or one each")),
        Some(j) => Ok(vec![one(j)?; count]),
    }
}

/// `neighbours`: a face name or null per boundary given.
fn neighbours(f: &Feature, count: usize) -> Result<Vec<Option<String>>, FeatureError> {
    let bad = || invalid("neighbours", "neighbours is an array with one entry per boundary, each a face name or null", "name the face each G1 boundary is tangent to, null for the others");
    match f.raw.get("neighbours") {
        None | Some(Json::Null) => Ok(vec![None; count]),
        Some(Json::Arr(a)) if a.len() == count => a
            .iter()
            .map(|j| match j {
                Json::Null => Ok(None),
                Json::Str(s) if !s.is_empty() => Ok(Some(s.clone())),
                _ => Err(bad()),
            })
            .collect(),
        Some(_) => Err(bad()),
    }
}

/// Distance between the segments `a0-a1` and `b0-b1`.
fn seg_seg(a0: Vec3, a1: Vec3, b0: Vec3, b1: Vec3) -> f64 {
    let (d1, d2, r) = (a1 - a0, b1 - b0, a0 - b0);
    let (a, e, f) = (d1.dot(d1), d2.dot(d2), d2.dot(r));
    let s;
    let t;
    if a <= 1e-300 && e <= 1e-300 {
        return a0.dist(b0);
    }
    if a <= 1e-300 {
        s = 0.0;
        t = (f / e).clamp(0.0, 1.0);
    } else {
        let c = d1.dot(r);
        if e <= 1e-300 {
            t = 0.0;
            s = (-c / a).clamp(0.0, 1.0);
        } else {
            let b = d1.dot(d2);
            let den = a * e - b * b;
            let mut ss = if den > 1e-300 { ((b * f - c * e) / den).clamp(0.0, 1.0) } else { 0.0 };
            let mut tt = (b * ss + f) / e;
            if tt < 0.0 {
                tt = 0.0;
                ss = (-c / a).clamp(0.0, 1.0);
            } else if tt > 1.0 {
                tt = 1.0;
                ss = ((b - c) / a).clamp(0.0, 1.0);
            }
            s = ss;
            t = tt;
        }
    }
    (a0 + d1 * s).dist(b0 + d2 * t)
}

/// Segment `p`-`q` crosses triangle `t` (touching within `eps` does not count). A segment in the triangle's plane
/// never counts: an overlap of the patch with itself in one plane is a fold, which [`check_fold`] catches.
fn seg_tri(p: Vec3, q: Vec3, t: [Vec3; 3], eps: f64) -> bool {
    let n = (t[1] - t[0]).cross(t[2] - t[0]);
    let nl = n.len();
    if nl <= 1e-300 {
        return false;
    }
    let nn = n * (1.0 / nl);
    let (dp, dq) = ((p - t[0]).dot(nn), (q - t[0]).dot(nn));
    if dp * dq >= 0.0 || dp.abs() <= eps || dq.abs() <= eps {
        return false;
    }
    let h = p + (q - p) * (dp / (dp - dq));
    (0..3).all(|k| {
        let (u, v) = (t[k], t[(k + 1) % 3]);
        (v - u).cross(h - u).dot(nn) > eps * (v - u).len()
    })
}

/// The ways round a loop of four: every other listing is one of these rotated or run backwards.
const ORDERS: [[usize; 4]; 3] = [[0, 1, 2, 3], [0, 1, 3, 2], [0, 2, 1, 3]];

/// The boundaries `raw` taken in `order`, each turned to run from the end of the one before it (the first whichever
/// way leaves the smaller total gap).
fn turned(raw: &[(Curve, f64, f64)], order: [usize; 4]) -> Vec<Side> {
    let mk = |k: usize, rev: bool| {
        let r = &raw[order[k]];
        Side { curve: r.0.clone(), t0: r.1, t1: r.2, rev }
    };
    let mut best: Option<(f64, Vec<Side>)> = None;
    for rev0 in [false, true] {
        let mut sides = vec![mk(0, rev0)];
        for k in 1..4 {
            let tail = sides[k - 1].end();
            let fwd = mk(k, false);
            let rev = fwd.end().dist(tail) < fwd.start().dist(tail);
            sides.push(mk(k, rev));
        }
        let total: f64 = (0..4).map(|k| sides[k].end().dist(sides[(k + 1) % 4].start())).sum();
        if best.as_ref().map_or(true, |b| total < b.0) {
            best = Some((total, sides));
        }
    }
    best.unwrap().1
}

fn worst_gap(sides: &[Side]) -> f64 {
    (0..4).map(|k| sides[k].end().dist(sides[(k + 1) % 4].start())).fold(0.0, f64::max)
}

/// The order round the loop and the sides in it. The order as listed stands when it closes within `close`; otherwise
/// the one of [`ORDERS`] with the smallest largest corner gap (the listed one on a tie), so that a loop that does not
/// close is refused at its nearest miss. With four separate corners only one order closes. Two can only when four
/// boundary ends meet in one point: then the loop touches itself, which the crossing or corner check refuses.
fn loop_of(raw: &[(Curve, f64, f64)], close: f64) -> ([usize; 4], Vec<Side>) {
    let mut best = (ORDERS[0], turned(raw, ORDERS[0]));
    let mut gap = worst_gap(&best.1);
    if gap <= close {
        return best;
    }
    for order in &ORDERS[1..] {
        let sides = turned(raw, *order);
        let g = worst_gap(&sides);
        if g < gap {
            (best, gap) = ((*order, sides), g);
        }
    }
    best
}

const NS: usize = 200;

/// Where two boundaries (or one boundary with itself) come within `tol` of each other away from the corner they
/// share: `(i, j, point, distance)`.
fn crossing(sides: &[Side], tol: f64) -> Option<(usize, usize, Vec3, f64)> {
    let poly: Vec<Vec<Vec3>> = sides.iter().map(|s| (0..=NS).map(|i| s.at(i as f64 / NS as f64)).collect()).collect();
    // chord sag of each segment (the curve's distance from the chord at the middle)
    let sag: Vec<f64> = sides.iter().zip(&poly).map(|(s, p)| (0..NS).map(|i| s.at((i as f64 + 0.5) / NS as f64).dist((p[i] + p[i + 1]) * 0.5)).fold(0.0, f64::max)).collect();
    let lens: Vec<f64> = sides.iter().map(|s| s.length()).collect();
    // chord length along each polyline up to vertex k
    let run: Vec<Vec<f64>> = poly.iter().map(|p| std::iter::once(0.0).chain(p.windows(2).scan(0.0, |a, w| { *a += w[0].dist(w[1]); Some(*a) })).collect()).collect();
    for i in 0..4 {
        for j in i..4 {
            let thr = tol + 2.0 * (sag[i] + sag[j]);
            // the corner i and j share, if adjacent: (corner point, window radius)
            let shared: Vec<Vec3> = if j == i + 1 {
                vec![sides[i].end()]
            } else if i == 0 && j == 3 {
                vec![sides[0].start()]
            } else {
                vec![]
            };
            let window = 0.02 * lens[i].min(lens[j]);
            let near_corner = |p: Vec3| shared.iter().any(|c| c.dist(p) <= window);
            for a in 0..NS {
                for b in 0..NS {
                    if i == j && b <= a + 1 {
                        continue;
                    }
                    let (a0, a1, b0, b1) = (poly[i][a], poly[i][a + 1], poly[j][b], poly[j][b + 1]);
                    if near_corner(a0) && near_corner(a1) || near_corner(b0) && near_corner(b1) {
                        continue;
                    }
                    let d = seg_seg(a0, a1, b0, b1);
                    if d > thr {
                        continue;
                    }
                    if i == j {
                        // a boundary that comes back near itself: the way round between the two segments is much
                        // longer than their distance (neighbouring pieces of a smooth curve are not a crossing)
                        let between = run[i][b] - run[i][a + 1];
                        if between > 4.0 * thr.max(d) {
                            return Some((i, j, (a0 + a1) * 0.5, d));
                        }
                        continue;
                    }
                    // refine on the curves: alternate the closest points
                    let mut p = (a0 + a1) * 0.5;
                    let mut q = (b0 + b1) * 0.5;
                    for _ in 0..60 {
                        let (tq, _) = dist_in_range(&sides[j].curve, sides[j].range(), p);
                        q = sides[j].curve.eval(tq);
                        let (tp, _) = dist_in_range(&sides[i].curve, sides[i].range(), q);
                        p = sides[i].curve.eval(tp);
                    }
                    let dd = p.dist(q);
                    if dd <= tol && !(near_corner(p) && near_corner(q)) {
                        return Some((i, j, (p + q) * 0.5, dd));
                    }
                }
            }
        }
    }
    None
}

/// `magnitude`: how strongly the patch holds each boundary's tangent, one number for every boundary given or one each.
fn magnitudes(state: &mut RegenState, f: &Feature, count: usize) -> Result<Vec<f64>, FeatureError> {
    let bad = || invalid("magnitude", "magnitude is a number above 0 (at most 10), or one per boundary", "leave it out for 1");
    let out = match f.raw.get("magnitude") {
        None | Some(Json::Null) => vec![1.0; count],
        Some(Json::Arr(a)) if a.len() == count => a.iter().map(|j| j.as_f64().ok_or_else(bad)).collect::<Result<_, _>>()?,
        Some(Json::Arr(_)) => return Err(bad()),
        Some(_) => vec![num_field(state, f, "magnitude", 1.0)?; count],
    };
    if out.iter().all(|m| *m > 0.0 && *m <= 10.0) {
        Ok(out)
    } else {
        Err(bad())
    }
}

/// The face a G1 boundary is tangent to: `neighbours[k]`, else the one face of an edge reference.
fn neighbour_name(named: &Option<String>, input: &Json) -> Option<String> {
    named.clone().or_else(|| {
        let faces = input.get("faces").and_then(|a| a.as_arr())?;
        (input.get_str("kind") == Some("edge") && faces.len() == 1).then(|| faces[0].as_str().map(str::to_string)).flatten()
    })
}

/// One of the two sides built between two profiles: a cubic from corner `from` to corner `to`. At a G1 profile (`at`:
/// its face) the side leaves the corner square to the profile in the face's tangent plane, away from the face, over a
/// handle of a third of the chord times the profile's magnitude; a free end has no curvature; two free ends give the
/// straight line.
fn built_side(from: (&Side, f64, Option<&Neighbour>, f64), to: (&Side, f64, Option<&Neighbour>, f64), reach: f64) -> Curve {
    let (p, q) = (from.0.at(from.1), to.0.at(to.1));
    let chord = q - p;
    // the control point next to a tangent corner
    let held = |(side, f, nb, mag): (&Side, f64, Option<&Neighbour>, f64), at: Vec3, other: Vec3| -> Option<Vec3> {
        let n = nb?;
        let (nn, _) = normal_at(n, at);
        let mut d = nn.cross(side.dir(f)?).try_normalize()?;
        let inward = into_face(n, side.at(0.5), reach).map(|i| d.dot(i)).unwrap_or(0.0);
        if inward > 0.0 || (inward == 0.0 && d.dot(other - at) < 0.0) {
            d = -d;
        }
        Some(at + d * (mag * chord.len() / 3.0))
    };
    let (a, b) = (held(from, p, q), held(to, q, p));
    let (b1, b2) = match (a, b) {
        (Some(a), Some(b)) => (a, b),
        (Some(a), None) => (a, (a + q) * 0.5),
        (None, Some(b)) => ((p + b) * 0.5, b),
        (None, None) => (p + chord * (1.0 / 3.0), p + chord * (2.0 / 3.0)),
    };
    Curve::BSpline(ck_geom::nurbs::bspline::BSplineCurve { degree: 3, ctrl: vec![p, b1, b2, q], knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], weights: None })
}

/// `boundarySurface`: one Coons patch on four boundary curves, or on two profiles with the sides between them built
/// (module docs).
pub fn exec_boundary_surface(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let no_input = || {
        hint(
            FeatureError::new("boundarySurfaceNoInput").with("field", Json::Str("boundaries".into())),
            "give `boundaries`: four curve inputs that close a loop, each a sketch or curve feature id, a curve reference ({kind: sketchCurve | edge | curve}) or a list of them in chain order",
        )
    };
    let arr = match f.raw.get("boundaries") {
        None | Some(Json::Null) => return Err(no_input()),
        Some(Json::Arr(a)) if a.is_empty() => return Err(no_input()),
        Some(Json::Arr(a)) => a.clone(),
        Some(_) => return Err(invalid("boundaries", "boundaries is an array of four curve inputs", "list the four boundary curves")),
    };
    if arr.len() != 4 && arr.len() != 2 {
        return Err(hint(
            FeatureError::new("boundarySurfaceSides")
                .with("count", Json::Num(arr.len() as f64))
                .with("detail", Json::Str(format!("{} boundaries were given; a boundary surface takes four sides, or two profiles", arr.len()))),
            "give four boundaries or two profiles; join curves that make one side into one boundary (an array of curve references), or use fill with patch nSided for another number of sides",
        ));
    }
    let gap = num_field(state, f, "gapTolerance", DEFAULT_GAP)?;
    if !(gap.is_finite() && gap >= 0.0) {
        return Err(invalid("gapTolerance", "gapTolerance is a distance (mm), 0 or more", "leave it out for 1e-5 mm"));
    }
    let tol = num_field(state, f, "tolerance", DEFAULT_TOL)?;
    if !(tol.is_finite() && tol > 0.0) {
        return Err(invalid("tolerance", "tolerance is the largest distance (mm) of the patch's sides from the boundary curves, above 0", "leave it out for 0.001 mm"));
    }
    let angle_tol = num_field(state, f, "angleTolerance", DEFAULT_ANGLE)?;
    if !(angle_tol.is_finite() && angle_tol > 0.0 && angle_tol < 90.0) {
        return Err(invalid("angleTolerance", "angleTolerance is the largest angle (degrees) between the patch and a G1 neighbour, above 0 and below 90", "leave it out for 0.1 degrees"));
    }
    let count = arr.len();
    let g1 = continuity(f, count)?;
    let named = neighbours(f, count)?;
    let mags = magnitudes(state, f, count)?;

    // ---- the curves, turned into one loop
    let mut raw: Vec<(Curve, f64, f64)> = Vec::with_capacity(4);
    for (k, j) in arr.iter().enumerate() {
        let Some((c, t0, t1, _)) = field_curve(br, state, Some(j), gap, P)? else {
            return Err(hint(
                FeatureError::new("boundarySurfaceNoInput").with("field", Json::Str("boundaries".into())).with("index", Json::Num(k as f64)),
                "every boundary needs a curve: a sketch or curve feature id, a curve reference or a list of them",
            ));
        };
        raw.push((c, t0, t1));
    }
    // two profiles: run the second back toward where the first started, and build the two sides between their ends
    let (mut arr, mut g1, mut named, mut mags) = (arr, g1, named, mags);
    if count == 2 {
        let a = Side { curve: raw[0].0.clone(), t0: raw[0].1, t1: raw[0].2, rev: false };
        let way = |rev: bool| Side { curve: raw[1].0.clone(), t0: raw[1].1, t1: raw[1].2, rev };
        let total = |b: &Side| a.end().dist(b.start()) + b.end().dist(a.start());
        let b = if total(&way(true)) < total(&way(false)) { way(true) } else { way(false) };
        let mut face: [Option<Neighbour>; 2] = [None, None];
        for (i, slot) in face.iter_mut().enumerate() {
            if g1[i] {
                if let Some(name) = neighbour_name(&named[i], &arr[i]) {
                    *slot = Some(neighbour(br, &name)?);
                }
            }
        }
        let reach = 10.0 * tol + 1e-9;
        let out = built_side((&a, 1.0, face[0].as_ref(), mags[0]), (&b, 0.0, face[1].as_ref(), mags[1]), reach);
        let back = built_side((&b, 1.0, face[1].as_ref(), mags[1]), (&a, 0.0, face[0].as_ref(), mags[0]), reach);
        raw = vec![raw[0].clone(), (out, 0.0, 1.0), raw[1].clone(), (back, 0.0, 1.0)];
        arr = vec![arr[0].clone(), Json::Null, arr[1].clone(), Json::Null];
        g1 = vec![g1[0], false, g1[1], false];
        named = vec![named[0].clone(), None, named[1].clone(), None];
        mags = vec![mags[0], 1.0, mags[1], 1.0];
    }
    // `at_no[k]`: the number, as listed, of the boundary that runs k-th round the loop (two profiles: the built order)
    let (at_no, sides) = if count == 4 { loop_of(&raw, gap.min(tol)) } else { (ORDERS[0], turned(&raw, ORDERS[0])) };
    let arr = at_no.map(|k| arr[k].clone());
    let g1 = at_no.map(|k| g1[k]);
    let named = at_no.map(|k| named[k].clone());
    let mags = at_no.map(|k| mags[k]);
    let lens: Vec<f64> = sides.iter().map(|s| s.length()).collect();
    let scale = 1.0 + sides.iter().flat_map(|s| (0..=8).map(move |i| s.at(i as f64 / 8.0).len())).fold(0.0, f64::max);
    let gaps: Vec<f64> = (0..4).map(|k| sides[k].end().dist(sides[(k + 1) % 4].start())).collect();
    let (kw, gw) = gaps.iter().copied().enumerate().fold((0, -1.0), |a, (k, g)| if g > a.1 { (k, g) } else { a });
    if gw > gap {
        let next = (kw + 1) % 4;
        let (pa, pb) = (sides[kw].end(), sides[next].start());
        let reach = 0.05 * lens[kw].min(lens[next]);
        if gw <= reach {
            return Err(hint(
                FeatureError::new("boundarySurfaceGap")
                    .with("gap", Json::Num(gw))
                    .with("gapTolerance", Json::Num(gap))
                    .with("boundaries", pair(at_no[kw], at_no[next]))
                    .with("at", v3((pa + pb) * 0.5))
                    .with("detail", Json::Str(format!("boundary {} ends {gw:.3e} mm from the start of boundary {}, more than gapTolerance {gap:.1e} mm", at_no[kw], at_no[next]))),
                "make the boundaries meet at the corner (coincident sketch points, or edges of one body), or raise gapTolerance",
            ));
        }
        return Err(hint(
            FeatureError::new("boundarySurfaceNotClosed")
                .with("gap", Json::Num(gw))
                .with("boundaries", pair(at_no[kw], at_no[next]))
                .with("at", Json::Arr(vec![v3(pa), v3(pb)]))
                .with("detail", Json::Str(format!("the boundaries do not close a loop in any order: boundary {} ends {gw:.4} mm from either end of boundary {}", at_no[kw], at_no[next]))),
            "give four boundaries that meet end to end round one loop",
        ));
    }

    if gw > tol {
        let next = (kw + 1) % 4;
        return Err(hint(
            FeatureError::new("boundarySurfaceGap")
                .with("gap", Json::Num(gw))
                .with("tolerance", Json::Num(tol))
                .with("boundaries", pair(at_no[kw], at_no[next]))
                .with("at", v3((sides[kw].end() + sides[next].start()) * 0.5))
                .with("detail", Json::Str(format!("the corner of boundaries {} and {} is open by {gw:.3e} mm, wider than tolerance {tol:.1e} mm: the patch's side cannot lie within tolerance of both curves there", at_no[kw], at_no[next]))),
            "close the gap at the corner, or raise tolerance to at least the gap",
        ));
    }

    // ---- degenerate sides and corners
    for k in 0..4 {
        if !(lens[k] > gap.max(1e-9 * scale)) {
            return Err(hint(
                FeatureError::new("boundarySurfaceCorner")
                    .with("boundary", Json::Num(at_no[k] as f64))
                    .with("at", v3(sides[k].start()))
                    .with("detail", Json::Str(format!("boundary {} has no length: the loop has a collapsed side", at_no[k]))),
                "give four boundaries of real length; for a three-sided opening use fill with patch nSided",
            ));
        }
    }
    let mut corner_deg = [0.0f64; 4];
    for k in 0..4 {
        let next = (k + 1) % 4;
        let at = sides[next].start();
        let (Some(ta), Some(tb)) = (sides[k].dir(1.0), sides[next].dir(0.0)) else {
            return Err(hint(
                FeatureError::new("boundarySurfaceCorner").with("boundaries", pair(at_no[k], at_no[next])).with("at", v3(at)).with("detail", Json::Str(format!("boundary {} or {} has no direction at their corner", at_no[k], at_no[next]))),
                "remove the zero-length piece or cusp at the end of the boundary",
            ));
        };
        let deg = angle_deg(-ta, tb);
        corner_deg[next] = deg;
        if deg < CORNER_MIN_DEG || deg > 180.0 - CORNER_MIN_DEG {
            let what = if deg < CORNER_MIN_DEG { "leave the corner in the same direction (a cusp)" } else { "run on smoothly through the corner, so there is no corner there" };
            return Err(hint(
                FeatureError::new("boundarySurfaceCorner")
                    .with("boundaries", pair(at_no[k], at_no[next]))
                    .with("angle", Json::Num(deg))
                    .with("at", v3(at))
                    .with("detail", Json::Str(format!("boundaries {} and {} {what}: the angle between them is {deg:.3} degrees and the patch would have no normal there", at_no[k], at_no[next]))),
                "make the boundaries meet at a real corner (an angle well away from 0 and 180 degrees), split the loop elsewhere, or fill a smooth outline with fill and patch nSided",
            ));
        }
    }
    if let Some((i, j, at, d)) = crossing(&sides, tol) {
        let (i, j) = (at_no[i].min(at_no[j]), at_no[i].max(at_no[j]));
        let mut detail = if i == j { format!("boundary {i} crosses or touches itself") } else { format!("boundaries {i} and {j} cross or touch (they come {d:.2e} mm apart) away from a shared corner") };
        let size = lens.iter().copied().fold(0.0, f64::max);
        if tol >= 1e-2 * size {
            detail.push_str(&format!("; tolerance {tol:.1e} mm is not small against the loop ({size:.3e} mm long sides), so lower it"));
        }
        return Err(hint(
            FeatureError::new("boundarySurfaceCrossing").with("boundaries", pair(i, j)).with("at", v3(at)).with("detail", Json::Str(detail)),
            "the four boundaries must form a simple loop: move them so that they meet only at the four corners",
        ));
    }

    // ---- G1 neighbours, checked before the build
    let mut nb: Vec<Option<Neighbour>> = vec![None, None, None, None];
    for k in 0..4 {
        if !g1[k] {
            continue;
        }
        let name = neighbour_name(&named[k], &arr[k]);
        let Some(name) = name else {
            return Err(coded("Continuity", format!("boundary {} is G1 but has no neighbouring face to be tangent to", at_no[k]), "name the face in neighbours (one entry per boundary), or pick a free edge of a sheet as the boundary")
                .with("boundary", Json::Num(at_no[k] as f64)));
        };
        let n = neighbour(br, &name)?;
        // the boundary must lie on the neighbour
        let off = (0..=16).map(|i| sides[k].at(i as f64 / 16.0)).map(|p| (p, normal_at(&n, p).1.dist(p))).fold((Vec3::ZERO, 0.0), |a, x| if x.1 > a.1 { x } else { a });
        if off.1 > tol {
            return Err(coded("Continuity", format!("boundary {} lies {:.3e} mm off face {name}, so the patch cannot be tangent to it", at_no[k], off.1), "pick a boundary on the face's edge, or use G0 on that boundary")
                .with("boundary", Json::Num(at_no[k] as f64))
                .with("face", Json::Str(name))
                .with("at", v3(off.0)));
        }
        // at both corners of the side the adjacent boundaries must leave in the neighbour's tangent plane
        for (corner, adj, dir) in [(sides[k].start(), (k + 3) % 4, sides[(k + 3) % 4].dir(1.0).map(|d| -d)), (sides[k].end(), (k + 1) % 4, sides[(k + 1) % 4].dir(0.0))] {
            let (nn, _) = normal_at(&n, corner);
            let Some(d) = dir else { continue };
            let out = (d.dot(nn).abs() / nn.len().max(1e-300)).clamp(0.0, 1.0).asin() * DEG;
            if out > angle_tol {
                return Err(coded(
                    "Continuity",
                    format!("boundary {} leaves the corner {out:.3} degrees out of the tangent plane of face {name}, so the patch cannot be tangent to {name} at that corner", at_no[adj]),
                    "make the adjacent boundary leave the corner tangent to the face, or use G0 on this boundary",
                )
                .with("boundary", Json::Num(at_no[k] as f64))
                .with("boundaries", pair(at_no[k], at_no[adj]))
                .with("face", Json::Str(name.clone()))
                .with("angle", Json::Num(out))
                .with("at", v3(corner)));
            }
        }
        nb[k] = Some(n);
    }

    // ---- where each boundary is compared with the patch (refused here if the check cannot see all of it)
    let fracs: Vec<Vec<f64>> = sides.iter().enumerate().map(|(k, sd)| side_samples(at_no[k], sd)).collect::<Result<_, _>>()?;

    // ---- the build
    let mids: Vec<Vec3> = sides.iter().map(|s| s.at(0.5)).collect();
    let centroid = (mids[0] + mids[1] + mids[2] + mids[3]) * 0.25;
    let mut ns_sides: Vec<NSidedSide> = Vec::with_capacity(4);
    for k in 0..4 {
        let c = sides[k].nurbs();
        let side = match &nb[k] {
            None => NSidedSide::new(c),
            Some(n) => {
                let across = mids[k].dist(mids[(k + 2) % 4]);
                let cross = cross_from_normals(&c, &|t: f64| normal_at(n, c.eval(t)).0, (across * mags[k]).max(1e-9), Some(centroid))
                    .map_err(|e| coded("Continuity", format!("no tangent direction across boundary {} on face {}: {e}", at_no[k], n.name), "check that the boundary lies on the face and crosses no point where the face has no normal"))?;
                NSidedSide::with_cross(c, cross)
            }
        };
        ns_sides.push(side);
    }
    let four: [NSidedSide; 4] = [ns_sides[0].clone(), ns_sides[1].clone(), ns_sides[2].clone(), ns_sides[3].clone()];
    // the construction is held to half the tolerance (or the accepted corner gap, which its sides cannot beat); the checks below measure against the curves themselves. The
    // sampled cross derivatives are interpolated, not matched, so a G1 side that misses angleTolerance is built again
    // on a finer grid (up to 129 samples) before it is refused.
    let mut min_samples = 17;
    let (cp, s, dev, angles) = loop {
        let cp = coons_patch_from(&four, (0.5 * tol).max(gw), gw.max(0.0), min_samples).map_err(|e| match e {
            NSidedError::Tolerance { deviation, .. } => hint(
                FeatureError::new("boundarySurfaceDeviation")
                    .with("deviation", Json::Num(deviation))
                    .with("tolerance", Json::Num(tol))
                    .with("detail", Json::Str(format!("the patch's sides stay {deviation:.3e} mm from the boundary curves at the finest sampling"))),
                "raise tolerance, or smooth the boundary curves (fewer sharp bends)",
            ),
            other => coded("Failed", other.to_string(), "check that the four boundaries form a simple loop with real corners"),
        })?;
        let bs = cp.surface.clone();
        let s = Surface::BSpline(Box::new(bs.clone()));

        // ---- the independent checks
        let dev = match check_sides(&sides, &at_no, &fracs, &bs, cp.samples, gap, tol) {
            Ok(d) => d,
            // a feature of a boundary between the build's own samples: try a finer grid before refusing
            Err(e) if e.code == "boundarySurfaceDeviation" && cp.samples < 129 => {
                min_samples = 2 * cp.samples - 1;
                continue;
            }
            Err(e) => return Err(e),
        };
        check_fold(&s, cp.samples)?;
        check_self_intersection(&bs, scale)?;
        let mut angles: Vec<Json> = vec![Json::Null; 4];
        let mut missed = None;
        for k in 0..4 {
            if let Some(n) = &nb[k] {
                match check_g1(&bs, k, at_no[k], n, angle_tol, 10.0 * tol + 1e-9) {
                    Ok(a) => angles[k] = Json::Num(a),
                    Err(e) => {
                        missed = Some(e);
                        break;
                    }
                }
            }
        }
        match missed {
            None => break (cp, s, dev, angles),
            Some(_) if cp.samples < 129 => min_samples = 2 * cp.samples - 1,
            Some(e) => return Err(e),
        }
    };
    let p = patch(&f.id, "P", &s, Offers::default());
    let issues: Vec<_> = ck_check::validate_edges(&p.body, super::TOL, ck_check::DEFAULT_TOL_CAP).into_iter().chain(ck_check::loop_issues(&p.body, super::TOL)).collect();
    if let Some(i) = issues.first() {
        return Err(coded("Failed", format!("the sheet is not valid ({} at {}: {})", i.code, i.entity, i.detail), "check that the four boundaries form a simple loop with real corners"));
    }
    // the marker speaks of the boundaries given, as listed (`slot`: where each runs round the loop)
    let slot = |k: usize| at_no.iter().position(|&n| n == k).unwrap_or(k);
    let given: Vec<usize> = if count == 2 { vec![0, 2] } else { (0..4).map(slot).collect() };
    let extra = vec![
        ("continuity".to_string(), Json::Arr(given.iter().map(|&k| Json::Str(if g1[k] { "G1" } else { "G0" }.into())).collect())),
        ("boundaryDeviation".into(), Json::Num(dev)),
        ("angles".into(), Json::Arr(given.iter().map(|&k| angles[k].clone()).collect())),
        // the corner each boundary starts at, running round the loop
        ("cornerAngles".into(), Json::Arr((0..4).map(|k| Json::Num(corner_deg[slot(k)])).collect())),
        ("samples".into(), Json::Num(cp.samples as f64)),
    ];
    let main = p.face;
    publish(br, state, f, p.body, main, P, tol, extra)
}

/// The patch side standing for boundary `k` (in the patch's own direction) and the fraction along the loop's
/// direction -> patch (u, v).
fn uv_of(k: usize, f: f64) -> (f64, f64) {
    match k {
        0 => (f, 0.0),
        1 => (1.0, f),
        2 => (1.0 - f, 1.0),
        _ => (0.0, 1.0 - f),
    }
}

fn iso_side(bs: &BSplineSurface, k: usize) -> Curve {
    Curve::BSpline(match k {
        0 => bs.iso_v(0.0),
        1 => bs.iso_u(1.0),
        2 => bs.iso_v(1.0),
        _ => bs.iso_u(0.0),
    })
}

/// Distance from `p` to `c` over `r`, searched near the parameter `guess` (Newton on the foot condition), with the
/// whole range searched only when that local distance is above `tol`. The local distance is a real distance to a
/// point of the curve, so a result within `tol` is never an underestimate.
fn dist_near(c: &Curve, r: (f64, f64), guess: f64, p: Vec3, tol: f64) -> f64 {
    let t0 = guess.clamp(r.0, r.1);
    let mut t = t0;
    for _ in 0..16 {
        let d = c.derivs(t, 2);
        let f = (d[0] - p).dot(d[1]);
        let fp = d[1].dot(d[1]) + (d[0] - p).dot(d[2]);
        if !(fp > 0.0) {
            break;
        }
        let nt = (t - f / fp).clamp(r.0, r.1);
        let done = (nt - t).abs() <= 1e-15 * (1.0 + t.abs());
        t = nt;
        if done {
            break;
        }
    }
    let local = c.eval(t).dist(p).min(c.eval(t0).dist(p));
    if local <= tol {
        local
    } else {
        local.min(dist_in_range(c, r, p).1)
    }
}

/// Every side of the patch within `tol` of its boundary curve, sampled both ways (curve to patch at the curve's own
/// structure, patch to curve at the patch's), and the patch corners on the loop's corners. Returns the largest
/// deviation.
fn check_sides(sides: &[Side], at_no: &[usize; 4], fracs: &[Vec<f64>], bs: &BSplineSurface, samples: usize, gap: f64, tol: f64) -> Result<f64, FeatureError> {
    let mut worst = (0.0f64, Vec3::ZERO, 0usize);
    // the patch side's own structure: 4 points per span of its grid, and 65 even ones
    let mut pf: Vec<f64> = (0..=4 * (samples - 1)).map(|i| i as f64 / (4 * (samples - 1)) as f64).collect();
    pf.extend((0..=64).map(|i| i as f64 / 64.0));
    for (k, side) in sides.iter().enumerate() {
        let iso = iso_side(bs, k);
        let ir = iso.range();
        let iso_param = |fr: f64| {
            let (u, v) = uv_of(k, fr);
            if k % 2 == 0 {
                u
            } else {
                v
            }
        };
        let mut note = |d: f64, at: Vec3| {
            if !(d <= worst.0) {
                worst = (if d.is_finite() { d } else { f64::INFINITY }, at, k);
            }
        };
        for &fr in &fracs[k] {
            let q = side.at(fr);
            note(dist_near(&iso, ir, iso_param(fr), q, tol), q);
        }
        for &fr in &pf {
            let (u, v) = uv_of(k, fr);
            let p = bs.eval(u, v);
            note(dist_near(&side.curve, side.range(), side.t(fr), p, tol), p);
        }
    }
    if !(worst.0 <= tol) {
        return Err(hint(
            FeatureError::new("boundarySurfaceDeviation")
                .with("deviation", Json::Num(worst.0))
                .with("tolerance", Json::Num(tol))
                .with("boundary", Json::Num(at_no[worst.2] as f64))
                .with("at", v3(worst.1))
                .with("detail", Json::Str(format!("the patch's side lies {:.3e} mm from boundary {} (tolerance {tol:.1e} mm)", worst.0, at_no[worst.2]))),
            "raise tolerance, or smooth the boundary curves (fewer sharp bends)",
        ));
    }
    for k in 0..4 {
        let next = (k + 1) % 4;
        let (u, v) = uv_of(next, 0.0);
        let pc = bs.eval(u, v);
        let d = pc.dist(sides[k].end()).max(pc.dist(sides[next].start()));
        if !(d <= tol + gap) {
            return Err(hint(
                FeatureError::new("boundarySurfaceDeviation")
                    .with("deviation", Json::Num(d))
                    .with("tolerance", Json::Num(tol))
                    .with("boundaries", pair(at_no[k], at_no[next]))
                    .with("at", v3(pc))
                    .with("detail", Json::Str(format!("the patch's corner lies {d:.3e} mm from the corner of boundaries {} and {}", at_no[k], at_no[next]))),
                "raise tolerance, or check that the boundaries meet exactly at their corners",
            ));
        }
    }
    Ok(worst.0)
}

/// Most spans (between knots or pieces) of one boundary the side check samples; a finer curve is refused.
const MAX_SPANS: usize = 5_000;

/// A surface whose shape has no structure between its own closed-form features (a curve on it or projected onto it
/// changes its law only where its base curve does).
fn plain_surface(s: &Surface) -> bool {
    matches!(s, Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } | Surface::Torus { .. })
}

/// Parameters in `(t0, t1)` where `c` may change its law: the knots of a B-spline, the piece ends of a composite (and
/// the breaks inside its pieces), the base curve's breaks for an offset or a projection whose direction or support has
/// no structure of its own, the knots of an iso line of a B-spline surface, the quarter periods of a sinusoid. Lines,
/// circles, ellipses and conics have none. Any other curve: `Err(what it is)`; its structure is not known, so the
/// side check cannot vouch for it.
fn breaks(c: &Curve, t0: f64, t1: f64, out: &mut Vec<f64>) -> Result<(), &'static str> {
    match c {
        Curve::Line { .. } | Curve::Circle { .. } | Curve::Ellipse { .. } | Curve::Conic { .. } => Ok(()),
        Curve::Sinusoid { freq, .. } => {
            let q = std::f64::consts::FRAC_PI_2 / freq.abs();
            if !(q.is_finite() && q > 0.0) {
                return Ok(());
            }
            let n = ((t1 - t0) / q).ceil();
            if n > (4 * MAX_SPANS) as f64 {
                return Err("sinusoid with too many waves");
            }
            let mut t = (t0 / q).floor() * q;
            while t < t1 {
                if t > t0 {
                    out.push(t);
                }
                t += q;
            }
            Ok(())
        }
        Curve::BSpline(b) => {
            out.extend(b.knots.iter().copied().filter(|&t| t > t0 && t < t1));
            Ok(())
        }
        Curve::Composite(cc) => {
            for (i, seg) in cc.segs.iter().enumerate() {
                let start = cc.starts[i];
                if start > t0 && start < t1 {
                    out.push(start);
                }
                // composite parameter start + (t - seg.t0) on the piece
                let lo = seg.t0 + (t0 - start).max(0.0);
                let hi = seg.t1.min(seg.t0 + (t1 - start));
                if hi > lo {
                    let mut inner = vec![];
                    breaks(&seg.curve, lo, hi, &mut inner)?;
                    out.extend(inner.into_iter().map(|t| start + (t - seg.t0)));
                }
            }
            Ok(())
        }
        // these share their base curve's parameter
        Curve::Offset { base, dir, .. } => match dir {
            ck_geom::procedural::OffsetRef::Normal(_) => breaks(base, t0, t1, out),
            ck_geom::procedural::OffsetRef::Surface(s) if plain_surface(s) => breaks(base, t0, t1, out),
            _ => Err("offset curve along a free-form face"),
        },
        Curve::Projected { base, surf, .. } if plain_surface(surf) => breaks(base, t0, t1, out),
        Curve::Projected { .. } => Err("curve projected onto a free-form face"),
        Curve::Iso { surf, fixed_u, rev, .. } => match surf.as_ref() {
            s if plain_surface(s) => Ok(()),
            Surface::BSpline(b) => {
                let ks = if *fixed_u { &b.knots_v } else { &b.knots_u };
                out.extend(ks.iter().map(|&k| if *rev { -k } else { k }).filter(|&t| t > t0 && t < t1));
                Ok(())
            }
            _ => Err("edge of a procedural face"),
        },
        _ => Err("procedural curve"),
    }
}

/// Fractions (along the loop's direction) at which boundary `k` is compared with the patch: 65 even ones, and
/// every break of the curve's own structure (knot, piece end) with three points inside each span between them, so
/// a feature carried by a short span of the curve is seen however narrow it is. A curve whose structure is not
/// known, or that has more than [`MAX_SPANS`] spans, is refused.
fn side_samples(k: usize, side: &Side) -> Result<Vec<f64>, FeatureError> {
    let (t0, t1) = side.range();
    let mut b = vec![];
    if let Err(what) = breaks(&side.curve, t0, t1, &mut b) {
        return Err(hint(
            FeatureError::new("boundarySurfaceCurveType")
                .with("boundary", Json::Num(k as f64))
                .with("detail", Json::Str(format!("boundary {k} is a {what}: where it may change shape is not known, so the patch's side cannot be checked against all of it"))),
            "convert the curve to a spline first (editCurve, or a curve feature with procedural off), or pick a sketch curve or an edge of a plain face",
        ));
    }
    let mut fr: Vec<f64> = b.iter().map(|&t| (t - t0) / (t1 - t0)).map(|f| if side.rev { 1.0 - f } else { f }).filter(|f| f.is_finite()).collect();
    fr.push(0.0);
    fr.push(1.0);
    fr.sort_by(f64::total_cmp);
    fr.dedup_by(|a, b| (*a - *b).abs() <= 1e-15);
    if fr.len() - 1 > MAX_SPANS {
        return Err(hint(
            FeatureError::new("boundarySurfaceTooDetailed")
                .with("boundary", Json::Num(k as f64))
                .with("spans", Json::Num((fr.len() - 1) as f64))
                .with("detail", Json::Str(format!("boundary {k} has {} spans between its control points or pieces, more than the {MAX_SPANS} the check of the patch's sides samples", fr.len() - 1))),
            "split the boundary into fewer, simpler curves, or refit it with fewer control points",
        ));
    }
    let mut out: Vec<f64> = (0..=64).map(|i| i as f64 / 64.0).collect();
    for w in fr.windows(2) {
        out.push(w[0]);
        for q in [0.25, 0.5, 0.75] {
            out.push(w[0] + (w[1] - w[0]) * q);
        }
    }
    Ok(out)
}

/// No fold: on a grid at least as fine as the patch itself (4 samples per span of its `samples`-point grid, at
/// least 33 x 33) the area element never collapses (but at a corner) and the normal never turns over between
/// neighbouring samples. This is the only guard against a fold that stays in one plane (the self-intersection
/// test does not compare coplanar triangles), so it must not be coarser than the detail the patch can carry.
fn check_fold(s: &Surface, samples: usize) -> Result<(), FeatureError> {
    let n = 32usize.max(4 * samples.saturating_sub(1));
    let mut jac = vec![vec![Vec3::ZERO; n + 1]; n + 1];
    let mut jmax = 0.0f64;
    for i in 0..=n {
        for j in 0..=n {
            let (su, sv) = s.partials(i as f64 / n as f64, j as f64 / n as f64);
            let c = su.cross(sv);
            jmax = jmax.max(if c.len().is_finite() { c.len() } else { f64::INFINITY });
            jac[i][j] = c;
        }
    }
    let fold = |i: usize, j: usize, what: &str| {
        let p = s.eval(i as f64 / n as f64, j as f64 / n as f64);
        hint(
            FeatureError::new("boundarySurfaceFolds").with("at", v3(p)).with("detail", Json::Str(format!("the patch {what} near ({:.3}, {:.3}, {:.3})", p.x, p.y, p.z))),
            "move the boundaries so that opposite sides do not bend toward or past each other, or split the region into two patches",
        )
    };
    if !(jmax.is_finite() && jmax > 0.0) {
        return Err(fold(n / 2, n / 2, "has no area"));
    }
    let corner = |i: usize, j: usize| (i == 0 || i == n) && (j == 0 || j == n);
    for i in 0..=n {
        for j in 0..=n {
            if !(jac[i][j].len() > 1e-6 * jmax) && !corner(i, j) {
                return Err(fold(i, j, "collapses (its area element vanishes)"));
            }
        }
    }
    for i in 0..=n {
        for j in 0..=n {
            for (a, b) in [(i + 1, j), (i, j + 1)] {
                if a > n || b > n {
                    continue;
                }
                if !(jac[i][j].dot(jac[a][b]) > 0.0) && !corner(i, j) && !corner(a, b) {
                    return Err(fold(i, j, "folds over itself (its normal turns over)"));
                }
            }
        }
    }
    Ok(())
}

/// No self-intersection: a 24 x 24 mesh of the patch does not cross itself (triangles of cells that touch are not
/// compared; a fold within a cell is the fold check's).
fn check_self_intersection(bs: &BSplineSurface, scale: f64) -> Result<(), FeatureError> {
    let m = 24;
    let pts: Vec<Vec<Vec3>> = (0..=m).map(|i| (0..=m).map(|j| bs.eval(i as f64 / m as f64, j as f64 / m as f64)).collect()).collect();
    let mut tris: Vec<((usize, usize), [Vec3; 3], Vec3, Vec3)> = Vec::with_capacity(2 * m * m);
    for i in 0..m {
        for j in 0..m {
            let (a, b, c, d) = (pts[i][j], pts[i + 1][j], pts[i + 1][j + 1], pts[i][j + 1]);
            for t in [[a, b, c], [a, c, d]] {
                let lo = Vec3::new(t[0].x.min(t[1].x).min(t[2].x), t[0].y.min(t[1].y).min(t[2].y), t[0].z.min(t[1].z).min(t[2].z));
                let hi = Vec3::new(t[0].x.max(t[1].x).max(t[2].x), t[0].y.max(t[1].y).max(t[2].y), t[0].z.max(t[1].z).max(t[2].z));
                tris.push(((i, j), t, lo, hi));
            }
        }
    }
    let eps = 1e-9 * scale;
    for x in 0..tris.len() {
        for y in x + 1..tris.len() {
            let ((ci, cj), ta, la, ha) = tris[x];
            let ((di, dj), tb, lb, hb) = tris[y];
            if ci.abs_diff(di) <= 1 && cj.abs_diff(dj) <= 1 {
                continue;
            }
            if la.x > hb.x + eps || lb.x > ha.x + eps || la.y > hb.y + eps || lb.y > ha.y + eps || la.z > hb.z + eps || lb.z > ha.z + eps {
                continue;
            }
            let hit = (0..3).any(|e| seg_tri(ta[e], ta[(e + 1) % 3], tb, eps) || seg_tri(tb[e], tb[(e + 1) % 3], ta, eps));
            if hit {
                let p = (ta[0] + ta[1] + ta[2]) * (1.0 / 3.0);
                return Err(hint(
                    FeatureError::new("boundarySurfaceFolds")
                        .with("at", v3(p))
                        .with("detail", Json::Str(format!("the patch passes through itself near ({:.3}, {:.3}, {:.3})", p.x, p.y, p.z))),
                    "move the boundaries so that opposite sides do not bend toward or past each other, or split the region into two patches",
                ));
            }
        }
    }
    Ok(())
}

/// The largest angle (degrees) between the patch and its G1 neighbour along side `k`; refused above `angle_tol`, or
/// when the patch turns back over the neighbour instead of continuing it.
fn check_g1(bs: &BSplineSurface, k: usize, no: usize, n: &Neighbour, angle_tol: f64, reach: f64) -> Result<f64, FeatureError> {
    let m = 40;
    let mut worst = (0.0f64, Vec3::ZERO);
    for i in 0..=m {
        let (u, v) = uv_of(k, i as f64 / m as f64);
        let p = bs.eval(u, v);
        let np = bs.normal(u, v);
        let (nf, _) = normal_at(n, p);
        let a = angle_deg(np, nf);
        let a = a.min(180.0 - a);
        if !(a <= worst.0) {
            worst = (if a.is_finite() { a } else { 180.0 }, p);
        }
    }
    let refuse = |angle: f64, at: Vec3, detail: String| {
        hint(
            FeatureError::new("boundarySurfaceContinuity")
                .with("boundary", Json::Num(no as f64))
                .with("face", Json::Str(n.name.clone()))
                .with("angle", Json::Num(angle))
                .with("angleTolerance", Json::Num(angle_tol))
                .with("at", v3(at))
                .with("detail", Json::Str(detail)),
            "make the adjacent boundaries leave the corners tangent to the face, raise angleTolerance, or use G0 on this boundary",
        )
    };
    if !(worst.0 <= angle_tol) {
        return Err(refuse(worst.0, worst.1, format!("the patch meets face {} at up to {} degrees along boundary {no} (angleTolerance {angle_tol} degrees)", n.name, deg_text(worst.0))));
    }
    // the patch must continue the face, not turn back over it: at every sample (but the corners) it leaves the
    // boundary away from the face, judged by the face's own side of its edge there, or, where the boundary runs
    // along no edge of the face, by whether the patch just inside the boundary lies on the face
    let at = |i: usize| {
        let (u, v) = uv_of(k, i as f64 / m as f64);
        bs.eval(u, v)
    };
    let side_len: f64 = (0..m).map(|i| at(i).dist(at(i + 1))).sum();
    let step = 1e-3 * n.size.max(side_len);
    for i in 1..m {
        let (u, v) = uv_of(k, i as f64 / m as f64);
        let d = bs.derivs2(u, v);
        let into = match k {
            0 => d.dv,
            1 => -d.du,
            2 => -d.dv,
            _ => d.du,
        };
        let Some(into_u) = into.try_normalize() else { continue };
        let p = bs.eval(u, v);
        let back = match into_face(n, p, reach) {
            Some(inward) => into_u.dot(inward) > 0.05,
            None => {
                // no edge of the face near: the boundary runs inside the face (every tangent continuation lies over
                // it) or off it; then a step along the patch's way out, 1e-3 of the face's size, must not land
                // on the face
                let (_, foot) = normal_at(n, p);
                let inside = point_in_face(&n.body, n.fid, foot, reach) == Where::In;
                let q = p + into_u * step;
                let (_, fq) = normal_at(n, q);
                inside || point_in_face(&n.body, n.fid, fq, reach) == Where::In
            }
        };
        if back {
            return Err(refuse(180.0, p, format!("the patch turns back over face {} along boundary {no} instead of continuing it", n.name)));
        }
    }
    Ok(worst.0)
}
