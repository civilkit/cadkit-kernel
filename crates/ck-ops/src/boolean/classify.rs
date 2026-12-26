//! Classification (ck-ops/src/boolean/classify.rs): point-in-face (uv
//! polygon test, periodic-aware), fragment sample points, and fragment
//! vs. solid classification (In / Out / On-same / On-opposite).
//!
//! Solid containment uses ck-topo's generalised winding number
//! (`region::winding_number`); "on" is decided first by an explicit
//! point-on-face test so coplanar overlaps are resolved by normals.

use ck_geom::curve::Curve;
use ck_geom::pcurve::unwrap_near;
use ck_geom::surface::Surface;
use ck_geom::{Vec2, Vec3};
use ck_topo::body::{Body, FaceId};
use ck_topo::region::winding_number;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Where {
    In,
    On,
    Out,
}

/// Fragment (or face) relative to the other solid.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Class {
    In,
    Out,
    /// On the other solid's boundary, outward normals agree.
    OnSame,
    /// On the other solid's boundary, outward normals opposite.
    OnOpp,
}

/// Samples per curve piece for uv polygons.
pub fn samples_for(c: &Curve) -> usize {
    match c {
        Curve::Line { .. } => 1,
        Curve::Circle { .. } | Curve::Ellipse { .. } => 24,
        // (at least 4 per knot span of a spline of over LONG_SPLINE control points: a narrow dip of a profile of
        // thousands of spans lies between 128 even samples, and the uv polygon cut it off the face; shorter splines
        // keep 128, as before)
        Curve::BSpline(b) if b.ctrl.len() > crate::intersect::cc::LONG_SPLINE => (b.ctrl.len() * 4).min(16384),
        Curve::BSpline(b) => (b.ctrl.len() * 4).clamp(8, 128),
        _ => 32,
    }
}

/// Content hash of a B-spline surface for [`uv_near_fp`] (`None` for any other surface): one pass over
/// the control net, so a caller that projects a polygon of points takes it once, not once per point.
pub fn spline_fp(s: &Surface) -> Option<u64> {
    match s {
        Surface::BSpline(bs) => Some(bs.fingerprint()),
        _ => None,
    }
}

/// uv of a 3D point, unwrapped near `prev`.
pub fn uv_near(s: &Surface, p: Vec3, prev: Option<Vec2>) -> Vec2 {
    uv_near_fp(s, None, p, prev)
}

/// [`uv_near`] with the surface's [`spline_fp`] taken by the caller (`None` = not yet known: the
/// per-point hash of `closest_param`). Same answers, bit for bit.
pub fn uv_near_fp(s: &Surface, fp: Option<u64>, p: Vec3, prev: Option<Vec2>) -> Vec2 {
    // long B-spline faces (screw sweeps): the global closest-point search is
    // O(spans); a point on the surface next to the previous sample is found
    // by a local Gauss-Newton projection from it
    let closed_v = closed_v_span(s);
    if let (Surface::BSpline(bs), Some(q), None) = (s, prev, closed_v) {
        // (a spline closed in u is searched from the previous sample's place in the domain, and the foot is put on the
        // copy next to that sample)
        let lap = closed_u_span(s).map(|(a, b)| (a, b - a));
        let from = match lap {
            Some((a, per)) if q.x < a || q.x > a + per => Vec2::new(a + (q.x - a).rem_euclid(per), q.y),
            _ => q,
        };
        if let Some(mut uv) = local_project(bs, p, from) {
            if let Some((_, per)) = lap {
                uv.x = unwrap_near(uv.x, q.x, per);
            }
            return uv;
        }
    }
    if let (Surface::Screw { .. }, Some(q)) = (s, prev) {
        let (u, v, foot) = s.closest_point_near(p, (q.x, q.y));
        if foot.dist(p) < LOCAL_TOL {
            return Vec2::new(u, v);
        }
    }
    let (mut u, mut v) = s.closest_param_keyed(p, fp);
    if let Some(q) = prev {
        let (pu, pv) = s.periods();
        if let Some(per) = pu {
            u = unwrap_near(u, q.x, per);
        } else if let Some((a, b)) = closed_u_span(s) {
            u = unwrap_near(u, q.x, b - a);
        }
        if let Some(per) = pv {
            v = unwrap_near(v, q.y, per);
        } else if let Some((a, b)) = closed_v {
            // a spline closed in v has no declared period: its samples are unwrapped like a periodic one's, so a loop
            // that runs round the closed direction (a rim, a seam walked up and back) is continuous in the polygon
            v = unwrap_near(v, q.y, b - a);
        }
    }
    Vec2::new(u, v)
}

const LOCAL_TOL: f64 = 2e-4;

/// Gauss-Newton projection of `p` onto `bs` from the parameter `q`; Some
/// only when it lands on the surface (distance < 1e-7).
fn local_project(bs: &ck_geom::nurbs::bsurf::BSplineSurface, p: Vec3, q: Vec2) -> Option<Vec2> {
    let ((u0, u1), (v0, v1)) = bs.domain();
    let (mut u, mut v) = (q.x.clamp(u0, u1), q.y.clamp(v0, v1));
    let mut converged = false;
    for _ in 0..12 {
        let d = match bs.derivs1_nr(u, v) {
            Some((p, du, dv)) => ck_geom::surface::SurfDerivs { p, du, dv, ..Default::default() },
            None => bs.derivs2(u, v),
        };
        let r = d.p - p;
        if r.len() < 1e-9 {
            return Some(Vec2::new(u, v));
        }
        let (su, sv) = (d.du, d.dv);
        let (a, b, c) = (su.dot(su), su.dot(sv), sv.dot(sv));
        let (e, f) = (su.dot(r), sv.dot(r));
        let det = a * c - b * b;
        if det.abs() < 1e-300 {
            return None;
        }
        let du = -(c * e - b * f) / det;
        let dv = -(a * f - b * e) / det;
        u = (u + du).clamp(u0, u1);
        v = (v + dv).clamp(v0, v1);
        if du.abs() < 1e-13 && dv.abs() < 1e-13 {
            converged = true;
            break;
        }
        converged = du.abs() < 1e-9 * (u1 - u0) && dv.abs() < 1e-9 * (v1 - v0);
    }
    // interpolated screw sweeps deviate ~1e-5 from the exact surface, so the
    // arc / rail edges of their faces are that far off it: a converged
    // projection that close is the right foot point, no need for the O(spans)
    // global search
    // (a converged projection is the continuous foot point even when the edge
    // sample is off the face by its fit error -- shelled / offset-fitted
    // surfaces carry ~1e-3 -- and the global search would cost a full scan)
    let dist = bs.eval(u, v).dist(p);
    (dist < LOCAL_TOL || (converged && dist < 2e-4 * (1.0 + p.len()))).then(|| Vec2::new(u, v))
}

/// Samples per curve piece for the polygons of [`Solid`] (point
/// classification): circles / ellipses get enough chords for a sag of
/// ~1e-4 (24 chords sag 0.9% of the radius: a ray hit 0.4 inside the
/// r = 49 hole of an annulus read as inside the face), capped at 720.
fn samples_fine(c: &Curve, ta: f64, tb: f64) -> usize {
    let Some((_, full)) = fine_turn(c) else { return samples_for(c) };
    // pieces shorter than a full turn need proportionally fewer
    let frac = ((tb - ta).abs() / std::f64::consts::TAU).min(1.0);
    ((full as f64 * frac).ceil() as usize).max(8)
}

/// The (largest) radius of a circle or ellipse and the chords [`samples_fine`] gives a full turn of it (`None` for any
/// other curve): a sag of about 1e-4, 24 chords at the least and 720 at the most.
fn fine_turn(c: &Curve) -> Option<(f64, usize)> {
    let r = match c {
        Curve::Circle { r, .. } => *r,
        Curve::Ellipse { a, b, .. } => a.max(*b),
        _ => return None,
    };
    let alpha = (2.0e-4 / r.max(1e-6)).sqrt().max(1e-6);
    Some((r, ((std::f64::consts::PI / alpha).ceil() as usize).clamp(samples_for(c), 720)))
}

/// Twice the largest sag of the fine polygon of a circle or ellipse rim ([`samples_fine`]): a point nearer the rim than
/// this may lie on the wrong side of the polygon. `None` for any other curve.
fn rim_band(c: &Curve) -> Option<f64> {
    let (r, full) = fine_turn(c)?;
    Some(2.0 * r * (1.0 - (std::f64::consts::PI / full as f64).cos()) + 1e-9)
}

/// uv polygon of a loop given as directed curve pieces `(curve, ta, tb)`.
/// `sense` is the face's sense: the loop bounds the face region on its left in
/// uv when `sense` (right-handed parameterization), on its right otherwise.
pub fn loop_polygon(s: &Surface, pieces: &[(&Curve, f64, f64)], sense: bool) -> Vec<Vec2> {
    // fine circle sampling: a chord sag of 0.9% of the radius (24 chords)
    // misclassifies points near a large rim (flange annulus holes)
    loop_polygon_fine(s, pieces, sense).0
}

/// [`loop_polygon_adv`] with the fine sampling, memoised by the exact bits of its inputs (the surface, the sense, every
/// piece's curve and range). One boolean asks for the polygon of every fragment loop several times (grouping the cycles,
/// then a sample point inside each fragment), and each attempt of the tolerance ladder asks again for the loops it imprints
/// alike; the polygon was the larger part of the classification. A repeat returns the very polygon (a pure function of
/// those inputs) and counts the same work ([`ck_core::budget::tick`]: the closest-point searches inside are the only
/// work it counts, a fixed amount per search, and nothing in it polls a limit), so nothing downstream can tell.
fn loop_polygon_fine(s: &Surface, pieces: &[(&Curve, f64, f64)], sense: bool) -> (Vec<Vec2>, Option<f64>) {
    // Fast direct path for planar Line/Circle loops: cheaper than building & hashing the MEMO key,
    // and avoids thrashing the 2M-word MEMO table on 10k-hole plates.
    if matches!(s, Surface::Plane { .. }) && pieces.iter().all(|(c, _, _)| matches!(c, Curve::Line { .. } | Curve::Circle { .. })) {
        return loop_polygon_adv(s, pieces, sense, samples_fine);
    }
    type Entry = std::rc::Rc<(Vec<Vec2>, Option<f64>, u64, u8)>;
    thread_local! {
        static MEMO: std::cell::RefCell<(ck_core::fxhash::FxHashMap<Box<[u64]>, Entry>, usize)> = std::cell::RefCell::new(Default::default());
    }
    /// words of keys and polygons kept before the table is emptied (a bound on memory, never on correctness)
    const CAP_WORDS: usize = 1 << 21;
    let mut key: Vec<u64> = Vec::with_capacity(32 + 24 * pieces.len());
    ck_topo::facekey::key_surface(&mut key, s);
    key.extend([sense as u64, pieces.len() as u64]);
    for &(c, ta, tb) in pieces {
        // (each curve's words prefixed with their count, so two different piece lists never give the same words)
        let at = key.len();
        key.push(0);
        c.push_key(&mut key);
        key[at] = (key.len() - at - 1) as u64;
        key.extend([ta.to_bits(), tb.to_bits()]);
    }
    if let Some(e) = MEMO.with(|m| m.borrow().0.get(&key[..]).cloned()) {
        ck_core::budget::tick(e.2);
        pole_trace(e.3);
        return (e.0.clone(), e.1);
    }
    let work0 = ck_core::budget::work();
    let trace0 = take_pole_trace();
    let (poly, end_u) = loop_polygon_adv(s, pieces, sense, samples_fine);
    let trace = take_pole_trace();
    pole_trace(trace0 | trace);
    let e = std::rc::Rc::new((poly.clone(), end_u, ck_core::budget::work() - work0, trace));
    MEMO.with(|m| {
        let mut m = m.borrow_mut();
        let words = key.len() + 2 * poly.len() + 8;
        if m.1 + words > CAP_WORDS {
            m.0.clear();
            m.1 = 0;
        }
        m.1 += words;
        m.0.insert(key.into_boxed_slice(), e);
    });
    (poly, end_u)
}

/// `c` is a circle on the axis of the revolution surface `s` (cylinder, cone, torus): its uv image is a
/// line of constant v.
fn coaxial_circle(s: &Surface, c: &Curve) -> bool {
    let Curve::Circle { frame: cf, .. } = c else { return false };
    let sf = match s {
        Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } | Surface::Torus { frame, .. } => frame,
        _ => return false,
    };
    let d = cf.o - sf.o;
    cf.z.cross(sf.z).len() < 1e-12 && d.cross(sf.z).len() < 1e-9 * (1.0 + d.len())
}

/// The loop's start has no u of its own, so the copy its chain was placed on was taken by chance: the loop opens on a pole
/// (a disc or cone face whose loop runs from the apex out along the seam, round the rim and back: the first sample's u is
/// whatever the projection gave at the apex, half a period from the seam, and the rim after it may land a period off the
/// spike's copy), or its first piece runs along the u seam (every sample off a pole has u = 0 mod the period) and is no
/// part of a seam spike (`forced`, from [`seam_spike_u`], leaves it free). Only then may the pieces before a later spike be
/// moved onto the spike's copy. A loop that opens on another piece off the poles (a pointed cone's whole-domain loop: base
/// circle, then the seam to the apex and back) is anchored by that piece's own u and is left as the chain placed it.
pub(crate) fn opens_unanchored(s: &Surface, pieces: &[(&Curve, f64, f64)], forced: &[Option<f64>]) -> bool {
    let (Some(per), Some(&(c, ta, tb))) = (s.periods().0, pieces.first()) else { return false };
    let (u0, v0) = s.closest_param(c.eval(ta));
    if s.is_pole(u0, v0) {
        return true;
    }
    if forced.first().copied().flatten().is_some() {
        return false;
    }
    for t in [ta, 0.5 * (ta + tb), tb] {
        let (u, v) = s.closest_param(c.eval(t));
        if s.is_pole(u, v) {
            continue;
        }
        let m = u.rem_euclid(per);
        if m.min(per - m) > 1e-6 * per {
            return false;
        }
    }
    true
}

/// For each piece of a loop that is a seam edge walked both ways ("a seam
/// spike"), the u its samples must be pinned to: one period for the traversal
/// whose region side is the far copy, zero for the other. `None` for every
/// other piece.
///
/// A seam edge is an iso-u line of a periodic surface (`u = 0 mod period`). A
/// spike on it means the loop bounds a region that wraps the seam, and its two
/// traversals must be one period apart or the uv polygon is a zero-width spike
/// (see [`loop_polygon_with`]).
/// [`Surface::is_pole`] at the pole itself: the two points half a period apart on the iso-v circle coincide to rounding
/// (`is_pole` reaches 1e-5 of the distance from the origin, 4e-4 on a cone 40 from it, where a circle cut 1e-4 below the
/// apex still has a u of its own at every point).
fn strict_pole(s: &Surface, u: f64, v: f64) -> bool {
    if !s.is_pole(u, v) {
        return false;
    }
    let per = s.periods().0.unwrap_or(std::f64::consts::TAU);
    let (a, b) = (s.eval(u, v), s.eval(u + 0.5 * per, v));
    a.dist(b) <= 1e-12 * (1.0 + a.len())
}

pub(crate) fn seam_spike_u(s: &Surface, pieces: &[(&Curve, f64, f64)], sense: bool) -> Vec<Option<f64>> {
    let mut forced = vec![None; pieces.len()];
    // a surface periodic in both directions (a torus) may wrap either seam, and the
    // copy choice differs per direction: leave those to the existing trim handling
    if s.periods().1.is_some() {
        return forced;
    }
    let (u0, per) = match s.periods().0 {
        Some(per) => (0.0, per),
        None => match closed_u_span(s) {
            Some((a, b)) => (a, b - a),
            None => return forced,
        },
    };
    // v delta of the traversal when the whole piece is on the seam line
    let seam_dv = |c: &Curve, ta: f64, tb: f64| -> Option<f64> {
        let mut checked = false;
        for t in [ta, 0.5 * (ta + tb), tb] {
            let (u, v) = s.closest_param(c.eval(t));
            // u is arbitrary at a pole: there the seam test says nothing (the pole itself: a seam piece 1.25e-4 long up to
            // a cone's apex, all of it inside `is_pole`'s reach, is still a seam spike)
            if strict_pole(s, u, v) {
                continue;
            }
            checked = true;
            let m = (u - u0).rem_euclid(per);
            if m.min(per - m) > 1e-6 * per {
                return None;
            }
        }
        if !checked {
            return None;
        }
        Some(s.closest_param(c.eval(ta)).1 - s.closest_param(c.eval(tb)).1)
    };
    for (i, &(c, ta, tb)) in pieces.iter().enumerate() {
        let Some(dv) = seam_dv(c, ta, tb) else { continue };
        if dv.abs() < 1e-12 {
            continue;
        }
        // the edge walked out and straight back: only a consecutive pair of half-edges is a
        // spike (a seam whose two traversals are apart in the loop bounds the whole parameter
        // strip and the continuity chain already places them one period apart)
        let n = pieces.len();
        let twin = [((i + 1) % n), ((i + n - 1) % n)].iter().any(|&j| {
            j != i && {
                let (d, a, b) = pieces[j];
                std::ptr::eq(c as *const Curve, d as *const Curve) && (ta - b).abs() < 1e-9 && (tb - a).abs() < 1e-9
            }
        });
        if twin {
            // up the seam with the region on its left puts the region at -u, so
            // the piece belongs on the far copy; a CW loop (sense false) swaps
            forced[i] = Some(if (dv < 0.0) == sense { u0 + per } else { u0 });
        }
    }
    forced
}

/// A surface closed in u without a declared period: an extrusion of a closed B-spline profile (such as an offset
/// elliptic wall), or a B-spline surface whose first and last rows of control points coincide (a swept or revolved face
/// as other systems write it). Its seam is the iso-u line at either end of the domain, and the two sides of a seam edge
/// sit one `u` span apart. A spline closed in both directions is read through [`closed_v_span`] alone.
pub(crate) fn closed_u_span(s: &Surface) -> Option<(f64, f64)> {
    if s.periods().0.is_some() {
        return None;
    }
    match s {
        Surface::Extrusion { profile, .. } => match profile.as_ref() {
            Curve::BSpline(c) => {
                let (u0, u1) = c.domain();
                // single-lap closed spline only (a two-lap extruded sketch spline repeats at the midpoint and needs no wrap)
                (u1 > u0 && c.eval(u0).dist(c.eval(u1)) <= 1e-6 && c.eval(0.5 * (u0 + u1)).dist(c.eval(u0)) > 1e-6).then_some((u0, u1))
            }
            _ => None,
        },
        Surface::BSpline(bs) => {
            let (nu, nv) = (bs.nu, bs.nv);
            let same = |i: usize, k: usize| (0..nv).all(|j| bs.ctrl[i * nv + j].dist(bs.ctrl[k * nv + j]) <= 1e-6);
            // (rows in the middle that all sit on the first one close nothing: the net is flat there)
            if nu < 3 || !same(0, nu - 1) || same(0, nu / 2) || closed_v_span(s).is_some() {
                return None;
            }
            let ((u0, u1), _) = bs.domain();
            (u1 > u0).then_some((u0, u1))
        }
        _ => None,
    }
}

/// A B-spline surface that closes on itself in v without a declared period (the converted sweep of a closed profile): its
/// seam is the iso-v line at either end of the domain, and the two sides of a seam edge sit one `v` span apart.
pub(crate) fn closed_v_span(s: &Surface) -> Option<(f64, f64)> {
    let Surface::BSpline(bs) = s else { return None };
    let (nv, nu) = (bs.nv, bs.nu);
    let gap = (0..nu).map(|i| bs.ctrl[i * nv].dist(bs.ctrl[i * nv + nv - 1])).fold(0.0f64, f64::max);
    let closed = gap <= 1e-6;
    let (_, (v0, v1)) = bs.domain();
    (closed && v1 > v0 && s.periods().1.is_none()).then_some((v0, v1))
}

/// Like [`seam_spike_u`] for a surface closed in v: for each piece that is a seam edge walked out and straight back, the v its
/// samples must be pinned to (the low end for the traversal whose region side is the near copy, the high end for the other).
pub(crate) fn seam_spike_v(s: &Surface, pieces: &[(&Curve, f64, f64)], sense: bool) -> Vec<Option<f64>> {
    let mut forced = vec![None; pieces.len()];
    let Some((v0, v1)) = closed_v_span(s) else { return forced };
    let per = v1 - v0;
    let seam_du = |c: &Curve, ta: f64, tb: f64| -> Option<f64> {
        for t in [ta, 0.5 * (ta + tb), tb] {
            let (_, v) = s.closest_param(c.eval(t));
            if (v - v0).min(v1 - v) > 1e-6 * per && !((v - v0).abs() <= 1e-6 * per || (v1 - v).abs() <= 1e-6 * per) {
                return None;
            }
        }
        Some(s.closest_param(c.eval(ta)).0 - s.closest_param(c.eval(tb)).0)
    };
    let n = pieces.len();
    for (i, &(c, ta, tb)) in pieces.iter().enumerate() {
        let Some(du) = seam_du(c, ta, tb) else { continue };
        if du.abs() < 1e-12 {
            continue;
        }
        let twin = [((i + 1) % n), ((i + n - 1) % n)].iter().any(|&j| {
            j != i && {
                let (d, a, b) = pieces[j];
                std::ptr::eq(c as *const Curve, d as *const Curve) && (ta - b).abs() < 1e-9 && (tb - a).abs() < 1e-9
            }
        });
        if twin {
            // along +u with the region on its left puts the region at +v, so the traversal belongs on the low copy; a CW loop
            // (sense false) swaps
            forced[i] = Some(if (du < 0.0) == sense { v0 } else { v1 });
        }
    }
    forced
}

fn loop_polygon_with(s: &Surface, pieces: &[(&Curve, f64, f64)], sense: bool, nfun: impl Fn(&Curve, f64, f64) -> usize) -> Vec<Vec2> {
    loop_polygon_adv(s, pieces, sense, nfun).0
}

/// How far a loop advances in u around a periodic surface: the u of the loop's true end point minus the u of its first
/// sample. A loop that closes in the parameter plane (or through a seam spike) advances 0; one that goes once round the
/// axis without crossing a seam edge advances plus or minus a period.
pub fn loop_u_advance(s: &Surface, pieces: &[(&Curve, f64, f64)], sense: bool) -> f64 {
    let (poly, end_u) = loop_polygon_fine(s, pieces, sense);
    match (poly.first(), end_u) {
        (Some(p), Some(e)) => e - p.x,
        _ => 0.0,
    }
}

fn loop_polygon_adv(s: &Surface, pieces: &[(&Curve, f64, f64)], sense: bool, nfun: impl Fn(&Curve, f64, f64) -> usize) -> (Vec<Vec2>, Option<f64>) {
    if let Surface::Plane { frame } = s {
        let mut total_n = 0usize;
        for &(c, ta, tb) in pieces {
            total_n += nfun(c, ta, tb);
        }
        let mut out = Vec::with_capacity(total_n);
        for &(c, ta, tb) in pieces {
            let n = nfun(c, ta, tb);
            match c {
                Curve::Line { o, d } if n == 1 => {
                    let w = *o + *d * ta - frame.o;
                    out.push(Vec2::new(w.dot(frame.x), w.dot(frame.y)));
                }
                Curve::Circle { frame: cf, r } => {
                    let d0 = cf.o - frame.o;
                    let ox = d0.dot(frame.x);
                    let oy = d0.dot(frame.y);
                    let xx = cf.x.dot(frame.x) * *r;
                    let xy = cf.x.dot(frame.y) * *r;
                    let yx = cf.y.dot(frame.x) * *r;
                    let yy = cf.y.dot(frame.y) * *r;
                    let step = (tb - ta) / n as f64;
                    for k in 0..n {
                        let (sn, cs) = (ta + step * k as f64).sin_cos();
                        out.push(Vec2::new(ox + xx * cs + yx * sn, oy + xy * cs + yy * sn));
                    }
                }
                _ => {
                    let step = (tb - ta) / n as f64;
                    for k in 0..n {
                        let w = c.eval(ta + step * k as f64) - frame.o;
                        out.push(Vec2::new(w.dot(frame.x), w.dot(frame.y)));
                    }
                }
            }
        }
        let end_u = match (pieces.last(), out.first()) {
            (Some(&(c, _, tb)), Some(_)) => Some((c.eval(tb) - frame.o).dot(frame.x)),
            _ => None,
        };
        ck_core::budget::tick(out.len() as u64 + usize::from(end_u.is_some()) as u64);
        return (out, end_u);
    }
    let mut out = vec![];
    let mut prev: Option<Vec2> = None;
    let fp = s.foot_key();
    let has_poles = !matches!(s, Surface::Cylinder { r, .. } if *r > 1e-3 && !s.is_pole(0.0, 0.0));
    // A seam edge walked both ways in this loop (a seam spike) bounds a region
    // that wraps the periodic seam: sampled naively both traversals sit on
    // u = 0, the polygon is a zero-width spike, and its shoelace area is the
    // complement of the region, negated. `group` then reads the whole
    // complement as a hole of one small fragment and `sample_point` finds no
    // interior point. Place the two traversals one period apart instead, each
    // on the copy that keeps the face's region on its left (see
    // `seam_spike_u`).
    let forced = seam_spike_u(s, pieces, sense);
    let forced_v = seam_spike_v(s, pieces, sense);
    for (i, &(c, ta, tb)) in pieces.iter().enumerate() {
        let mut n = nfun(c, ta, tb);
        // A coaxial circle's points each have their own u (the circle's angle), however near the pole: the pole test's
        // threshold is 1e-5 of the distance from the origin, and a cone's tip poking 1e-4 into a plate is cut off on a
        // circle 7.5e-5 in radius, all of whose samples passed for the apex. Carried through them, the u stayed at the
        // seam, the tip's loop had no area, and the tip was dropped: the union came out as two bodies.
        let own_u = coaxial_circle(s, c) && matches!(c, Curve::Circle { r, frame } if *r > 1e-9 * (1.0 + frame.o.len()));
        if coaxial_circle(s, c) {
            // a circle coaxial with a cylinder / cone / torus is a straight iso-line in uv: the fine
            // chords are collinear, a quarter-turn step keeps the u unwrapping unambiguous
            let frac = ((tb - ta).abs() / std::f64::consts::TAU).min(1.0);
            n = n.min(((16.0 * frac).ceil() as usize).max(2));
        }
        let start = out.len();
        if let Surface::Cylinder { frame, .. } = s {
            if !has_poles {
                let per = std::f64::consts::TAU;
                let step = (tb - ta) / n as f64;
                for k in 0..n {
                    let l = frame.to_local(c.eval(ta + step * k as f64));
                    // the angle exactly as the cylinder's closest_param gives it: wrap_angle sends a rem_euclid that rounds
                    // up to 2 pi (a seam sample a hair below the x axis) back to 0. Left at 2 pi, the loop started a period
                    // off its forced seam pieces and the polygon jumped a period (a flush re-bore lost both bores).
                    let mut u = if l.x == 0.0 && l.y == 0.0 { 0.0 } else { ck_geom::curve::wrap_angle(l.y.atan2(l.x)) };
                    if let Some(q) = prev {
                        u = unwrap_near(u, q.x, per);
                    }
                    let uv = Vec2::new(u, l.z);
                    prev = Some(uv);
                    out.push(uv);
                }
                ck_core::budget::tick(n as u64);
            } else {
                for k in 0..n {
                    let mut uv = uv_near_fp(s, fp, c.eval(ta + (tb - ta) * k as f64 / n as f64), prev);
                    if let Some(q) = prev {
                        if !own_u && s.is_pole(uv.x, uv.y) {
                            uv.x = q.x;
                        }
                    }
                    prev = Some(uv);
                    out.push(uv);
                }
            }
        } else {
            for k in 0..n {
                let mut uv = uv_near_fp(s, fp, c.eval(ta + (tb - ta) * k as f64 / n as f64), prev);
                // u is arbitrary at a pole: carry the previous u through it so the
                // samples after the pole are not unwrapped against junk
                if let Some(q) = prev {
                    if !own_u && s.is_pole(uv.x, uv.y) {
                        uv.x = q.x;
                    }
                }
                prev = Some(uv);
                out.push(uv);
            }
        }
        if let Some(target) = forced_v[i] {
            // the seam of a surface closed in v: snap the piece to the chosen end (its v is the seam's own)
            let dv = target - out[start].y;
            for p in &mut out[start..] {
                p.y += dv;
            }
            prev = out.last().copied();
        }
        if let Some(target) = forced[i] {
            // snap the piece to the chosen copy by whole periods (the seam's own
            // u is 0 mod period; poles have no u of their own)
            let q = out[start..]
                .iter()
                .find(|q| !s.is_pole(q.x, q.y))
                .or_else(|| out[start..].iter().find(|q| !strict_pole(s, q.x, q.y)))
                .copied()
                // a straight seam piece is sampled once, at its start: when that is a pole
                // (a cone face's whole-domain loop: apex, base circle, apex) take the piece's
                // midpoint as the reference instead, or the twin traversals stay on one copy
                .or_else(|| {
                    let (u, v) = s.closest_param(c.eval(0.5 * (ta + tb)));
                    (!s.is_pole(u, v)).then_some(Vec2::new(u, v))
                });
            if let Some(q) = q {
                let d = target - q.x;
                // A spike met after pieces placed by continuity alone (the loop began on a seam traversal that is not
                // part of a spike, as a face cut by a circle that crosses its seam once: seam up, the hole's arcs,
                // the pole spike, seam down, circle): the copy the spike is pinned to may be a period off the copy
                // the chain reached it on. The chain before it is then moved by whole periods onto the spike's copy,
                // or the polygon jumps a period at the spike and closes on the wrong side of the seam.
                // Only such a loop, or one that opens on a pole (a hole's floor disc: apex, seam out, rim, seam back; the apex
                // sample's u is arbitrary and the rim may follow it a period off). One that opens on another piece (a pointed
                // cone's whole-domain loop, base circle then the seam spike to the apex) was placed by continuity from a point of
                // its own and is left as it was (lifted, the drill tip of a hole a later cut swallows lost its region and the cut
                // removed nothing: NIST CTC 02). See `opens_unanchored`.
                let per = s.periods().0.unwrap_or(0.0);
                let before = if start > 0 && forced[i - 1].is_none() && opens_unanchored(s, pieces, &forced) { out.get(start - 1).copied() } else { None };
                let lift = match before {
                    Some(a) if per > 0.0 && forced[(i + 1) % pieces.len()].is_some() => {
                        let first = out[start].x + d;
                        ((first - a.x) / per).round() * per
                    }
                    _ => 0.0,
                };
                if lift != 0.0 {
                    for p in &mut out[..start] {
                        p.x += lift;
                    }
                }
                for p in &mut out[start..] {
                    p.x += d;
                }
                prev = out.last().copied();
            }
        }
        // A piece that starts on a pole, moved to another u than the piece before it reached the pole with (the seam
        // down of a pointed cone's side, walked seam up, seam down, base circle: the twin traversals sit a period
        // apart): the pole is a line in uv, so run along it from the u the loop came in with. Without it the polygon
        // closed diagonally from the seam up's start to the seam down's apex and left out half the face (a point
        // inside the cone, its ray crossing the side there, read as outside).
        if start > 0 && start < out.len() {
            let (a, p) = (out[start - 1], out[start]);
            if s.is_pole(p.x, p.y) && (a.x - p.x).abs() > 1e-9 && !(s.is_pole(a.x, a.y) && (a.y - p.y).abs() <= 1e-9) {
                out.insert(start, Vec2::new(a.x, p.y));
            }
        }
    }
    // the loop's true end point (the samples stop one chord short of it): the
    // winding in u is read from it, so a loop that ends on a circle piece
    // (seam up, seam down, circle) is recognised like one that ends on a seam
    let end_u = match (pieces.last(), out.first()) {
        (Some(&(c, _, tb)), Some(_)) => Some(uv_near_fp(s, fp, c.eval(tb), prev).x),
        _ => None,
    };
    if !has_poles {
        return (out, end_u);
    }
    let end_u = reseat_after_pole(s, &mut out, end_u, sense);
    close_pole_spikes(s, &mut out, end_u, sense);
    (out, end_u)
}

/// A loop that passes through a pole of a periodic surface and leaves it along a different meridian than it came in on
/// (a great circle through both poles, the cap or lune of a partial revolve, a circle that cuts the cap through its pole):
/// the u after the pole is a free choice (the pole is a whole line in uv) and the unwrapping took the nearer copy, which
/// may be a period off (the descent of a 270 degree cap at 2 pi instead of 0: the polygon bounds the missing wedge). At
/// each such pole the part after it is moved by whole periods onto the copy that runs the pole line the way that keeps the
/// face on the loop's region side (left when `sense`): -u with the face below the pole, +u with it above, by less than a
/// period; the pole line is then walked across to it (without it the polygon cuts the corner between the two meridians).
/// Each pole is placed on its own, so a loop through both poles (the lune of a partial revolve of a half disc) is placed
/// right at both. A loop that starts on the pole takes the u it leaves the pole along (its first sample's u is whatever
/// the projection gave there). A spike (out along the meridian it came in on) is left to `close_pole_spikes`.
fn reseat_after_pole(s: &Surface, out: &mut Vec<Vec2>, end_u: Option<f64>, sense: bool) -> Option<f64> {
    let Some(per) = s.periods().0 else { return end_u };
    let pole = |q: &Vec2| s.is_pole(q.x, q.y);
    if out.first().is_some_and(pole) {
        if let Some(d) = out.iter().find(|q| !pole(q)).copied() {
            out[0].x = d.x;
        }
    }
    let mut moved = 0.0;
    let mut i = 1;
    while i < out.len() {
        if !pole(&out[i]) || pole(&out[i - 1]) {
            i += 1;
            continue;
        }
        let Some(j) = (i..out.len()).find(|&j| !pole(&out[j])) else { break };
        let (a, p, d) = (out[i - 1], out[i], out[j]);
        let line = d.x - a.x;
        let below = a.y < p.y && d.y < p.y;
        let above = a.y > p.y && d.y > p.y;
        if line.abs() < 1e-6 * per || !(below || above) {
            i = j;
            continue;
        }
        // the copy of the departure whose pole line runs the wanted way, by at most a period
        let eps = 1e-6 * per;
        let k = if below == sense {
            let k = -(line / per).ceil();
            if line + k * per > -eps { k - 1.0 } else { k }
        } else {
            let k = -(line / per).floor();
            if line + k * per < eps { k + 1.0 } else { k }
        };
        let shift = k * per;
        if shift != 0.0 {
            pole_trace(1);
            for q in &mut out[j..] {
                q.x += shift;
            }
            moved += shift;
        }
        out.insert(j, Vec2::new(d.x + shift, p.y));
        i = j + 1;
    }
    end_u.map(|e| e + moved)
}

/// A loop that reaches a pole of a periodic surface along a seam and comes
/// back along the same seam (a hemisphere cap bounded by one circle:
/// circle, seam up, seam down) encloses nothing in uv as sampled: the up
/// and down seams coincide (a spike). The loop did advance one full period
/// in u (first and last sample differ by it), so the pole is really a
/// line: insert the pole line (u runs one period back to the loop's start)
/// and carry the descent along the start seam. The polygon becomes the
/// strip `[u0, u0 + period] x [circle, pole]`.
///
/// The same holds for a loop that reaches the pole up one meridian and leaves it down another (the cap of a partial
/// revolve: arc, meridian up at the end angle, meridian down at the start angle). The u after the pole is arbitrary
/// and is unwrapped against the u carried through it, which can put the descent a period off (at 2 pi instead of 0):
/// the polygon then bounds the missing wedge instead of the face. When the loop so advances a period, the descent is
/// moved back a period if that runs the pole line the way that keeps the face on the loop's region side (`sense`).
/// (`reseat_after_pole` runs first and places such a descent by the same rule, pole line included, so the loop no longer
/// advances a period and this branch is only a fallback.)
fn close_pole_spikes(s: &Surface, poly: &mut Vec<Vec2>, end_u: Option<f64>, sense: bool) {
    let Some(per) = s.periods().0 else { return };
    let n = poly.len();
    if n < 4 {
        return;
    }
    // a loop that starts on a pole and returns to it a full period around
    // (seam down, circle, seam up): the samples stop one chord short of the
    // pole, so without the pole line the closing edge cuts a diagonal across
    // the strip and hides its corner - points near the pole then classify
    // by the sampling (In / Out flips with the circle's chord count)
    if s.is_pole(poly[0].x, poly[0].y) {
        pole_trace(2);
        poly.push(Vec2::new(poly[n - 1].x, poly[0].y));
        return;
    }
    // the pole is the loop's last sample (circle, seam up to the apex, seam down: a pointed cone's side; or the cap of a
    // partial revolve of a triangle, arc, line up to the apex, line down): the samples of the line down stop at the
    // pole, so the closing edge would run from the pole across the strip to the loop's start. Run the pole line back to
    // the start's u instead; the closing edge is then the line down.
    if s.is_pole(poly[n - 1].x, poly[n - 1].y) {
        if (poly[n - 1].x - poly[0].x).abs() > 1e-9 {
            pole_trace(4);
            poly.push(Vec2::new(poly[0].x, poly[n - 1].y));
        }
        return;
    }
    let adv = end_u.unwrap_or(poly[n - 1].x) - poly[0].x;
    if (adv.abs() - per).abs() > 1e-6 * per {
        return;
    }
    for i in 1..n - 1 {
        let (prev, p, next) = (poly[i - 1], poly[i], poly[i + 1]);
        if !s.is_pole(p.x, p.y) {
            continue;
        }
        let shift = -adv.signum() * per;
        let spike = (prev.x - next.x).abs() <= 1e-6 * per;
        if !spike {
            // two different meridians: the pole line after the shift must run the way that keeps the face on the
            // loop's region side (left when `sense`): -u with the face below the pole, +u with it above
            let line = next.x + shift - p.x;
            let below = prev.y < p.y && next.y < p.y;
            let above = prev.y > p.y && next.y > p.y;
            let want_neg = if below { sense } else if above { !sense } else { continue };
            if line.abs() <= 1e-6 * per || line.abs() > per * (1.0 + 1e-9) || (line < 0.0) != want_neg {
                continue;
            }
        }
        pole_trace(if spike { 8 } else { 16 });
        for q in poly[i + 1..].iter_mut() {
            q.x += shift;
        }
        let line_u = if spike { p.x + shift } else { poly[i + 1].x };
        poly.insert(i + 1, Vec2::new(line_u, p.y));
        return;
    }
}

// Which pole repairs a polygon went through (tests only): 1 `reseat_after_pole` moved the part after the pole; in
// `close_pole_spikes` 2 the loop starts on the pole, 4 it ends on it, 8 a spike, 16 two meridians.
#[cfg(test)]
thread_local! { static POLE_TRACE: std::cell::Cell<u8> = const { std::cell::Cell::new(0) }; }
#[inline]
fn pole_trace(_bit: u8) {
    #[cfg(test)]
    POLE_TRACE.with(|t| t.set(t.get() | _bit));
}

/// The pole repairs recorded so far, cleared (0 outside tests).
#[inline]
fn take_pole_trace() -> u8 {
    #[cfg(test)]
    return POLE_TRACE.with(|t| t.replace(0));
    #[cfg(not(test))]
    0
}

/// Shoelace area (positive = counter-clockwise in uv).
pub fn poly_area(p: &[Vec2]) -> f64 {
    let n = p.len();
    let mut a = 0.0;
    for i in 0..n {
        let (x, y) = (p[i], p[(i + 1) % n]);
        a += x.x * y.y - y.x * x.y;
    }
    0.5 * a
}

fn crossings(p: Vec2, poly: &[Vec2]) -> bool {
    let mut inside = false;
    let n = poly.len();
    for i in 0..n {
        let (a, c) = (poly[i], poly[(i + 1) % n]);
        if (a.y > p.y) != (c.y > p.y) && p.x < a.x + (p.y - a.y) * (c.x - a.x) / (c.y - a.y) {
            inside = !inside;
        }
    }
    inside
}

/// Point-in-polygon with periodic shifts (true if inside for some shift).
pub fn in_polygon(s: &Surface, uv: Vec2, poly: &[Vec2]) -> bool {
    if poly.len() < 3 {
        return false;
    }
    let (mut pu, mut pv) = s.periods();
    if pu.is_none() {
        pu = closed_u_span(s).map(|(a, b)| b - a);
    }
    if pv.is_none() {
        pv = closed_v_span(s).map(|(a, b)| b - a);
    }
    if pu.is_none() && pv.is_none() {
        return crossings(uv, poly);
    }
    // Single pass for polygon 2D AABB; only shifts that land inside [lo, hi] can ever cross.
    let (mut lo_x, mut hi_x, mut lo_y, mut hi_y) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
    for q in poly {
        lo_x = lo_x.min(q.x);
        hi_x = hi_x.max(q.x);
        lo_y = lo_y.min(q.y);
        hi_y = hi_y.max(q.y);
    }
    if !lo_x.is_finite() || !lo_y.is_finite() {
        return false;
    }
    let eps = 1e-12;
    if pu.is_none() && (uv.x < lo_x - eps || uv.x > hi_x + eps) {
        return false;
    }
    if pv.is_none() && (uv.y < lo_y - eps || uv.y > hi_y + eps) {
        return false;
    }
    let (p_u, ku0, ku1) = match pu {
        Some(p) => (
            p,
            ((lo_x - eps - uv.x) / p).floor().max(-1e6) as i64,
            ((hi_x + eps - uv.x) / p).ceil().min(1e6) as i64,
        ),
        None => (0.0, 0, 0),
    };
    let (p_v, kv0, kv1) = match pv {
        Some(p) => (
            p,
            ((lo_y - eps - uv.y) / p).floor().max(-1e6) as i64,
            ((hi_y + eps - uv.y) / p).ceil().min(1e6) as i64,
        ),
        None => (0.0, 0, 0),
    };
    for ku in ku0..=ku1 {
        let u_val = uv.x + (ku as f64) * p_u;
        if u_val < lo_x - eps || u_val > hi_x + eps {
            continue;
        }
        for kv in kv0..=kv1 {
            let v_val = uv.y + (kv as f64) * p_v;
            if v_val < lo_y - eps || v_val > hi_y + eps {
                continue;
            }
            if crossings(Vec2::new(u_val, v_val), poly) {
                return true;
            }
        }
    }
    false
}

/// Even-odd over loops (each loop tested with periodic shifts).
pub fn in_loops(s: &Surface, uv: Vec2, loops: &[Vec<Vec2>]) -> bool {
    loops.iter().filter(|l| in_polygon(s, uv, l)).count() % 2 == 1
}

/// Directed pieces of the loops of a body face.
pub fn face_loops_uv(b: &Body, f: FaceId) -> Vec<Vec<Vec2>> {
    face_loops_uv_with(b, f, |c, _, _| samples_for(c))
}

/// As [`face_loops_uv`] with the finer circle sampling of [`Solid`], memoised by the exact content of the face
/// (surface, sense, per loop the coedges' curves, ranges and directions; repeated edges by first position): the
/// faces a boolean leaves alone are probed again by the next one.
pub(crate) fn face_loops_uv_fine(b: &Body, f: FaceId) -> Vec<Vec<Vec2>> {
    thread_local! {
        static MEMO: std::cell::RefCell<ck_core::memo::Memo<std::rc::Rc<Vec<Vec<Vec2>>>>> = std::cell::RefCell::new(ck_core::memo::Memo::new(1 << 20));
    }
    let face = b.face(f);
    let mut key = Vec::with_capacity(64);
    face.surface.push_key(&mut key);
    key.extend([face.sense as u64, face.loops.len() as u64]);
    let mut seen: Vec<ck_topo::body::EdgeId> = vec![];
    for &l in &face.loops {
        let cs = &b.lp(l).coedges;
        key.push(cs.len() as u64);
        for &c in cs {
            let ce = b.coedge(c);
            match seen.iter().position(|&x| x == ce.edge) {
                Some(i) => key.push((i as u64) << 2 | 2 | ce.rev as u64),
                None => {
                    key.push((seen.len() as u64) << 2 | ce.rev as u64);
                    seen.push(ce.edge);
                    let ed = b.edge(ce.edge);
                    ed.curve.push_key(&mut key);
                    key.extend([ed.t0.to_bits(), ed.t1.to_bits()]);
                }
            }
        }
    }
    let v = ck_core::memo::cached_sized(&MEMO, key, || std::rc::Rc::new(face_loops_uv_with(b, f, samples_fine)), |v| 2 * v.iter().map(|l| l.len()).sum::<usize>());
    (*v).clone()
}

/// A B-spline strip that closes on itself in u without a seam edge (the free-form fillet tool of a closed rim: its fitted strips
/// join the first station to the last, so no edge marks the wrap) is bounded by two closed rails, each a curve at a constant
/// v: their uv polygons are line segments that enclose nothing, so no point of the strip lies "inside" the face. The face
/// is the band between the rails: the two polygons joined into the one rectangle they bound (the first rail forward, the
/// second back; each carried on to the domain's end in u, as a closed loop's last sample stops one step short of it).
/// Any other set of polygons is returned as it was.
pub(crate) fn merge_strip_loops(s: &Surface, polys: Vec<Vec<Vec2>>) -> Vec<Vec<Vec2>> {
    if polys.len() != 2 || !(matches!(s, Surface::BSpline(_)) || closed_u_span(s).is_some()) {
        return polys;
    }
    let ((u0, u1), _) = s.domain();
    if !(u0.is_finite() && u1.is_finite()) {
        return polys;
    }
    let flat = |p: &Vec<Vec2>| {
        if p.len() < 3 {
            return false;
        }
        let (mut lo, mut hi) = (Vec2::new(f64::INFINITY, f64::INFINITY), Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY));
        for q in p {
            lo = Vec2::new(lo.x.min(q.x), lo.y.min(q.y));
            hi = Vec2::new(hi.x.max(q.x), hi.y.max(q.y));
        }
        let area = (0..p.len()).map(|i| p[i].x * p[(i + 1) % p.len()].y - p[(i + 1) % p.len()].x * p[i].y).sum::<f64>().abs() * 0.5;
        // a rail runs the whole of u at (nearly) one v
        (hi.x - lo.x) > 0.9 * (u1 - u0) && (hi.y - lo.y) < 1e-3 * (u1 - u0) && area < 1e-6 * (u1 - u0) * (u1 - u0)
    };
    if !(flat(&polys[0]) && flat(&polys[1])) {
        return polys;
    }
    let mut a = polys[0].clone();
    let mut b = polys[1].clone();
    // both rails run the same way along u or opposite ways: orient each from low u to high u
    for p in [&mut a, &mut b] {
        if p[0].x > p[p.len() - 1].x {
            p.reverse();
        }
        let last = p[p.len() - 1];
        if last.x < u1 - 1e-9 {
            p.push(Vec2::new(u1, last.y));
        }
        let first = p[0];
        if first.x > u0 + 1e-9 {
            p.insert(0, Vec2::new(u0, first.y));
        }
    }
    b.reverse();
    a.extend(b);
    vec![a]
}

fn face_loops_uv_with(b: &Body, f: FaceId, nfun: impl Fn(&Curve, f64, f64) -> usize + Copy) -> Vec<Vec<Vec2>> {
    let face = b.face(f);
    merge_strip_loops(&face.surface, face.loops
        .iter()
        // a loop that only walks seams (every edge both ways: a revolved
        // sphere's meridian) bounds nothing: the face spans its period
        .filter(|&&l| {
            let cs = &b.lp(l).coedges;
            !cs.iter().all(|&c| cs.iter().any(|&d| b.coedge(d).edge == b.coedge(c).edge && b.coedge(d).rev != b.coedge(c).rev))
        })
        .map(|&l| {
            let pieces: Vec<(&Curve, f64, f64)> = b
                .lp(l)
                .coedges
                .iter()
                .map(|&c| {
                    let (ta, tb) = b.coedge_params(c);
                    (&b.edge(b.coedge(c).edge).curve, ta, tb)
                })
                .collect();
            loop_polygon_with(&face.surface, &pieces, face.sense, nfun)
        })
        .collect())
}

/// False only when `p` is surely farther than `tol` from the spline or ellipse `c` over `r` (outside the
/// control-point hull box of the spans in range, or the ellipse arc's exact box): the closest-point search of
/// [`super::imprint::near_in_range`] (iterative for both) can be skipped. Other curves (closed-form closest points)
/// always answer true.
fn near_hull(c: &Curve, r: (f64, f64), p: Vec3, tol: f64) -> bool {
    !matches!(c, Curve::BSpline(_) | Curve::Ellipse { .. }) || crate::bvh::curve_hull_box(c, r.0, r.1).is_none_or(|bb| bb.padded(tol + 1e-9).contains(p))
}

/// Is `p` (assumed near the face's surface) inside / on the boundary of /
/// outside face `f`?
pub fn point_in_face(b: &Body, f: FaceId, p: Vec3, tol: f64) -> Where {
    point_in_face_cached(b, f, p, tol, &mut std::collections::HashMap::new())
}

/// Which side of its nearest boundary `p` (a point on face `f`'s surface, at parameters `(u, v)`) lies, decided from
/// the exact edges when `p` is within the sampling error of the face's uv polygons from a circle or ellipse rim:
/// `Some(true)` for inside the face. A polygon test is off by the chord sag of the rim (about 1e-4 at any radius, see
/// [`samples_fine`]), so a point nearer to a rim than that, such as the 2e-4 stretch of a tool's edge left between its
/// corner and the rim it crosses, or the floor of a hole that bites 1e-4 into a wall, is placed on the wrong side.
/// Then the nearest point of the face's boundary decides (the closest-feature rule: the segment from `p` to it meets
/// no other boundary point, so `p` lies on the side of that edge where its inward normal points). `None` when no rim
/// is that near, when the nearest boundary point is at or near an end of its edge (a corner: the polygon test
/// decides), when it lies on a seam, or when two edges are equally near.
pub(crate) fn rim_side(b: &Body, f: FaceId, p: Vec3, u: f64, v: f64) -> Option<bool> {
    let face = b.face(f);
    // how near the rims must be looked at: the band of every circle or ellipse rim that `p` lies within
    let mut reach = 0.0f64;
    for &l in &face.loops {
        for &c in &b.lp(l).coedges {
            let ed = b.edge(b.coedge(c).edge);
            let Some(band) = rim_band(&ed.curve) else { continue };
            if !ed.curve.may_be_within(p, band) {
                continue;
            }
            let (ta, tb) = b.coedge_params(c);
            if super::imprint::dist_in_range(&ed.curve, (ta.min(tb), ta.max(tb)), p).1 <= band {
                reach = reach.max(band);
            }
        }
    }
    if !(reach > 0.0) {
        return None;
    }
    // the nearest boundary point within that reach, over every edge of the face (a line wall next to a hole's rim
    // takes part): (distance, foot, travel direction, edge, whether the foot is at a corner)
    let mut near: Vec<(f64, Vec3, Vec3, ck_topo::body::EdgeId, bool)> = vec![];
    for &l in &face.loops {
        for &c in &b.lp(l).coedges {
            let e = b.coedge(c).edge;
            let ed = b.edge(e);
            if near.iter().any(|x| x.3 == e) || !ed.curve.may_be_within(p, reach) {
                continue;
            }
            let (ta, tb) = b.coedge_params(c);
            let (t, d) = super::imprint::dist_in_range(&ed.curve, (ta.min(tb), ta.max(tb)), p);
            if d > reach {
                continue;
            }
            let foot = ed.curve.eval(t);
            // a corner: the foot at (or within twice the reach of) an end of the piece, where the neighbour takes part
            let corner = foot.dist(ed.curve.eval(ta)) <= 2.0 * reach || foot.dist(ed.curve.eval(tb)) <= 2.0 * reach;
            near.push((d, foot, ed.curve.tangent(t) * (tb - ta).signum(), e, corner));
        }
    }
    near.sort_by(|x, y| x.0.total_cmp(&y.0));
    let &(d, foot, dir, e, corner) = near.first()?;
    // a corner, a seam (no boundary) or two edges equally near leave the side to the polygon
    if corner || b.is_seam(e) || near.get(1).is_some_and(|x| x.0 - d <= 1e-12 * (1.0 + p.len())) {
        return None;
    }
    let inward = b.outward_normal(f, u, v).cross(dir);
    let side = inward.dot(p - foot);
    (side.abs() > 1e-12).then_some(side > 0.0)
}

/// The smallest radius of curvature of an exact surface at its point `p`, or a lower bound of it: infinite for a plane,
/// the radius of a cylinder or sphere, the distance from the axis for a cone (its circumferential radius is that over the
/// cosine of its half angle), the smaller of the tube radius and the distance from the axis for a torus. Zero for any
/// other surface.
fn min_curvature_radius(s: &Surface, p: Vec3) -> f64 {
    let from_axis = |o: Vec3, z: Vec3| {
        let w = p - o;
        let z = z.normalize();
        (w - z * w.dot(z)).len()
    };
    match s {
        Surface::Plane { .. } => f64::INFINITY,
        Surface::Cylinder { r, .. } | Surface::Sphere { r, .. } => *r,
        Surface::Cone { frame, .. } => from_axis(frame.o, frame.z),
        Surface::Torus { frame, minor, .. } => minor.min(from_axis(frame.o, frame.z)),
        _ => 0.0,
    }
}

/// A plane, cylinder, cone, sphere or torus: a surface given exactly, not fitted.
pub(crate) fn exact_surface(s: &Surface) -> bool {
    matches!(s, Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } | Surface::Torus { .. })
}

/// uv-loop cache of [`point_in_face_cached`], keyed by (body address, face).
pub type LoopCache = std::collections::HashMap<(usize, u32), Vec<Vec<Vec2>>>;

/// As [`point_in_face`], reusing the face's uv polygons across calls (they
/// cost thousands of closest-point searches on a long helical face).
pub fn point_in_face_cached(b: &Body, f: FaceId, p: Vec3, tol: f64, cache: &mut LoopCache) -> Where {
    for e in b.face_edges(f) {
        let ed = b.edge(e);
        if !near_hull(&ed.curve, (ed.t0, ed.t1), p, tol) {
            continue;
        }
        if super::imprint::near_in_range(&ed.curve, (ed.t0, ed.t1), p, tol) {
            return Where::On;
        }
    }
    let face = b.face(f);
    // (one closest-point search with the surface hash taken once: the distance and the parameters are those of
    // the same foot point)
    let (u, v, foot) = face.surface.closest_point_fp(p, spline_fp(&face.surface));
    if foot.dist(p) > tol * 10.0 {
        return Where::Out;
    }
    let loops = cache.entry((b as *const Body as usize, f.idx() as u32)).or_insert_with(|| face_loops_uv_fine(b, f));
    if loops.iter().all(|l| l.len() < 3) {
        return Where::In; // closed surface without boundary (full sphere/torus)
    }
    let inside = rim_side(b, f, p, u, v).unwrap_or_else(|| in_face_loops(b, f, Vec2::new(u, v), loops));
    if inside {
        Where::In
    } else {
        Where::Out
    }
}

/// Is the parameter point `uv` inside face `f`, given the face's uv polygons `loops` ([`face_loops_uv`])? Even-odd over the
/// loops; except that a closed surface (a ball, a torus) whose seam loop was dropped as bounding nothing had that loop standing for
/// the whole parameter domain, so the loops left are holes and a point is in the face when it is in none of them (a small hole
/// off the seam and the poles; a hole on the seam or a pole is one outer loop with it and needs no flip).
pub fn in_face_loops(b: &Body, f: FaceId, uv: Vec2, loops: &[Vec<Vec2>]) -> bool {
    in_face_loops_seam(b, f, uv, loops, b.face(f).loops.iter().any(|&l| seam_only(b, l)))
}

/// [`in_face_loops`] with the face's `seam_dropped` flag (whether any loop only walks seams) already known: a caller that
/// asks about many points of one face computes it once.
pub fn in_face_loops_seam(b: &Body, f: FaceId, uv: Vec2, loops: &[Vec<Vec2>], seam_dropped: bool) -> bool {
    in_loops(&b.face(f).surface, uv, loops) != seam_dropped
}

thread_local! {
    static SEAM_CHECKS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// How many times [`seam_only`] ran on this thread (a probe for tests of the cost of the exact box).
#[doc(hidden)]
pub fn seam_checks() -> usize {
    SEAM_CHECKS.with(|c| c.get())
}

/// A loop that only walks seams (every edge both ways).
pub(crate) fn seam_only(b: &Body, l: ck_topo::body::LoopId) -> bool {
    SEAM_CHECKS.with(|c| c.set(c.get() + 1));
    let cs = &b.lp(l).coedges;
    cs.iter().all(|&c| cs.iter().any(|&d| b.coedge(d).edge == b.coedge(c).edge && b.coedge(d).rev != b.coedge(c).rev))
}

/// Classify point `q` (on a fragment with outward normal `n`) against
/// solid `other` (one-shot; prefer [`Solid`] for repeated queries).
pub fn classify_point(other: &Body, q: Vec3, n: Vec3, tol: f64) -> Class {
    Solid::new(other, tol).classify(q, n)
}

/// Cached uv loop polygons + per-loop 2D AABBs and seam/periodicity flags for a face in [`Solid`].
struct FaceLoops {
    polys: Vec<Vec<Vec2>>,
    boxes: Vec<(f64, f64, f64, f64)>,
    seam_dropped: bool,
    all_open: bool,
    non_periodic: bool,
}

impl FaceLoops {
    fn build(b: &Body, f: FaceId) -> Self {
        let polys = face_loops_uv_fine(b, f);
        let boxes = polys
            .iter()
            .map(|l| {
                let (mut x0, mut y0, mut x1, mut y1) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
                for q in l {
                    x0 = x0.min(q.x);
                    y0 = y0.min(q.y);
                    x1 = x1.max(q.x);
                    y1 = y1.max(q.y);
                }
                (x0, y0, x1, y1)
            })
            .collect();
        let face = b.face(f);
        let seam_dropped = face.loops.iter().any(|&l| seam_only(b, l));
        let all_open = polys.iter().all(|l| l.len() < 3);
        let (pu, pv) = face.surface.periods();
        let non_periodic = pu.is_none() && pv.is_none() && closed_u_span(&face.surface).is_none() && closed_v_span(&face.surface).is_none();
        FaceLoops { polys, boxes, seam_dropped, all_open, non_periodic }
    }

    fn contains(&self, s: &Surface, uv: Vec2) -> bool {
        let mut count = 0usize;
        if self.non_periodic {
            for (l, &(x0, y0, x1, y1)) in self.polys.iter().zip(&self.boxes) {
                if uv.x >= x0 && uv.x <= x1 && uv.y >= y0 && uv.y <= y1 && crossings(uv, l) {
                    count += 1;
                }
            }
        } else {
            for l in &self.polys {
                if in_polygon(s, uv, l) {
                    count += 1;
                }
            }
        }
        (count % 2 == 1) != self.seam_dropped
    }
}

/// A body prepared for repeated point classification: face uv polygons,
/// face boxes and a BVH, so each query is an "on" test against the few
/// faces near the point plus ray parity against the faces the ray's box
/// path meets.
pub struct Solid<'a> {
    pub body: &'a Body,
    tol: f64,
    faces: Vec<FaceId>,
    /// uv polygons + AABBs per face, built on first use (most faces are never near a probe)
    loops: Vec<std::cell::OnceCell<FaceLoops>>,
    edges: Vec<Vec<ck_topo::body::EdgeId>>,
    bvh: crate::bvh::Bvh,
    /// A ray whose crossing with a face lies within this distance of the face's edge, or meets the face at a steeper
    /// grazing angle than 0.05 (the cosine of the angle to the face normal), counts as ambiguous (the next ray is tried).
    /// 0 keeps the exact test (within the solid's own tolerance). Set for a free-form blend tool, whose faces are fits
    /// good to a few thousandths: a ray through the corner of its section crosses one face or two there depending on
    /// rounding.
    pub ray_band: f64,
    /// Optional pair of orthogonal low-occlusion ray directions (minimum expected face-box hits),
    /// tried before `RAYS` on non-robust parity queries. The two tilts are perpendicular in the
    /// transverse plane so no wall parallel to the primary axis can graze both.
    best_rays: Option<[Vec3; 2]>,
}

/// Ray directions tried in turn (irrational-ish, away from the axes so a
/// ray seldom grazes an axis-aligned edge or face).
const RAYS: [[f64; 3]; 6] = [
    [0.5773502691896258, 0.6123724356957945, 0.5400617248673217],
    [-0.3511234415883917, 0.816_496_580_927_726, 0.458_039_207_083_34],
    [0.7071067811865475, -0.223_606_797_749_979, 0.6708203932499369],
    [-0.6, -0.48, 0.64],
    [0.1414213562373095, 0.4242640687119285, -0.8944271909999159],
    [-0.8017837257372732, 0.2672612419124244, -0.5345224838248488],
];

impl<'a> Solid<'a> {
    pub fn new(body: &'a Body, tol: f64) -> Solid<'a> {
        let faces: Vec<FaceId> = body.face_ids().collect();
        Self::from_faces(body, faces, tol)
    }

    pub(crate) fn from_faces(body: &'a Body, faces: Vec<FaceId>, tol: f64) -> Solid<'a> {
        let loops = faces.iter().map(|_| std::cell::OnceCell::new()).collect();
        let edges = faces.iter().map(|&f| body.face_edges(f)).collect();
        let boxes: Vec<crate::bvh::Aabb> = faces
            .iter()
            .map(|&f| {
                let bb = crate::bvh::face_box(body, f);
                // sampled boxes under-cover curved faces by < 0.5% of their size
                bb.padded(tol * 10.0 + 0.02 * bb.diagonal())
            })
            .collect();
        let bvh = crate::bvh::Bvh::build(&boxes);
        let best_rays = if boxes.len() >= 64 {
            let bb = bvh.bbox();
            let be = bb.max - bb.min;
            let (mut ax, mut ay, mut az) = (0.0f64, 0.0f64, 0.0f64);
            for bx in &boxes {
                let e = bx.max - bx.min;
                ax += e.y * e.z;
                ay += e.x * e.z;
                az += e.x * e.y;
            }
            // Expected number of face AABBs hit by a random axis-aligned ray through the body's bbox:
            // E[hits along u] = sum(area_perp_u(face_box)) / area_perp_u(body_bbox).
            let dx = if be.y * be.z > 1e-18 { ax / (be.y * be.z) } else { f64::INFINITY };
            let dy = if be.x * be.z > 1e-18 { ay / (be.x * be.z) } else { f64::INFINITY };
            let dz = if be.x * be.y > 1e-18 { az / (be.x * be.y) } else { f64::INFINITY };
            let min_d = dx.min(dy).min(dz);
            let max_d = dx.max(dy).max(dz);
            if min_d.is_finite() && max_d.is_finite() && min_d * 2.0 < max_d {
                let (d0, d1) = if dz <= dx && dz <= dy {
                    (Vec3::new(0.0037, 0.0053, 1.0), Vec3::new(-0.0053, 0.0037, 1.0))
                } else if dy <= dx {
                    (Vec3::new(0.0037, 1.0, 0.0053), Vec3::new(-0.0053, 1.0, 0.0037))
                } else {
                    (Vec3::new(1.0, 0.0037, 0.0053), Vec3::new(1.0, -0.0053, 0.0037))
                };
                Some([d0.normalize(), d1.normalize()])
            } else {
                None
            }
        } else {
            None
        };
        Solid { body, tol, faces, loops, edges, bvh, ray_band: 0.0, best_rays }
    }

    /// Point `p` (already known to lie within tolerance of face `i`'s surface at `(u, v)`) inside / on / outside face `i`.
    fn in_face_uv(&self, i: usize, p: Vec3, u: f64, v: f64) -> Where {
        let b = self.body;
        for &e in &self.edges[i] {
            let ed = b.edge(e);
            if !ed.curve.may_be_within(p, self.tol) || !near_hull(&ed.curve, (ed.t0, ed.t1), p, self.tol) {
                continue;
            }
            if super::imprint::near_in_range(&ed.curve, (ed.t0, ed.t1), p, self.tol) {
                return Where::On;
            }
        }
        let fl = self.loops[i].get_or_init(|| FaceLoops::build(b, self.faces[i]));
        if fl.all_open {
            return Where::In;
        }
        let s = &b.face(self.faces[i]).surface;
        if rim_side(b, self.faces[i], p, u, v).unwrap_or_else(|| fl.contains(s, Vec2::new(u, v))) {
            Where::In
        } else {
            Where::Out
        }
    }

    /// Point `p` (near face `i`'s surface) inside / on / outside face `i`, returning `(where, u, v)`.
    fn in_face_with_uv(&self, i: usize, p: Vec3) -> (Where, f64, f64) {
        if self.on_boundary(i, p) {
            return (Where::On, 0.0, 0.0);
        }
        let s = &self.body.face(self.faces[i]).surface;
        let (u, v, cp) = s.closest_point(p);
        if cp.dist(p) > self.tol * 10.0 {
            return (Where::Out, u, v);
        }
        (self.in_loops_of(i, p, u, v), u, v)
    }

    /// Is `p` on the boundary of face `i`?
    fn on_boundary(&self, i: usize, p: Vec3) -> bool {
        let b = self.body;
        self.edges[i].iter().any(|&e| {
            let ed = b.edge(e);
            ed.curve.may_be_within(p, self.tol) && near_hull(&ed.curve, (ed.t0, ed.t1), p, self.tol) && super::imprint::near_in_range(&ed.curve, (ed.t0, ed.t1), p, self.tol)
        })
    }

    /// [`Self::in_face_with_uv`] for a point of face `i`'s surface whose parameters are known.
    fn in_face_at(&self, i: usize, p: Vec3, u: f64, v: f64) -> Where {
        if self.on_boundary(i, p) {
            Where::On
        } else {
            self.in_loops_of(i, p, u, v)
        }
    }

    /// Inside or outside the loops of face `i` at its surface point `p` = (`u`, `v`).
    fn in_loops_of(&self, i: usize, p: Vec3, u: f64, v: f64) -> Where {
        let b = self.body;
        let s = &b.face(self.faces[i]).surface;
        let fl = self.loops[i].get_or_init(|| FaceLoops::build(b, self.faces[i]));
        if fl.all_open {
            return Where::In;
        }
        let inside = rim_side(b, self.faces[i], p, u, v).unwrap_or_else(|| fl.contains(s, Vec2::new(u, v)));
        if inside {
            Where::In
        } else {
            Where::Out
        }
    }

    /// Classify point `q` (with outward normal `n` of the fragment it
    /// samples).
    pub fn classify(&self, q: Vec3, n: Vec3) -> Class {
        self.classify_on(q, n, true)
    }

    /// [`Self::classify`] for a sample of a fragment whose surface is exact (`frag_exact`: a plane, cylinder, cone, sphere
    /// or torus) or a fit.
    pub fn classify_on(&self, q: Vec3, n: Vec3, frag_exact: bool) -> Class {
        let (b, tol) = (self.body, self.tol);
        if self.faces.is_empty() {
            return Class::Out;
        }
        let near = crate::bvh::Aabb::new(q, q).padded(tol * 10.0);
        // outside the box of all (padded) face boxes by more than the on-surface band: no face is near and
        // the point is outside the solid (its rays would cross the solid an even number of times, each
        // crossing a closest-point search on a free-form face)
        if !near.overlaps(&self.bvh.bbox()) {
            return Class::Out;
        }
        let robust = super::robust();
        // The first face the point lies on decides, except that two faces of the solid lying on the point
        // with opposite outward normals (two lumps that touch along a face, or a zero-width slit) have
        // material on both sides: the point is inside the solid, whichever face the search meets first.
        let mut on: Option<Vec3> = None;
        // (the faces a point crossing them at a clear angle lies measurably off, with the side of each it lies on: true =
        // inside the solid; and whether any other face lies within the band)
        let mut crossed: Vec<bool> = vec![];
        let mut other_near = false;
        for i in self.bvh.query_box(&near) {
            let g = self.faces[i];
            let (u, v, cp) = b.face(g).surface.closest_point(q);
            let d = cp.dist(q);
            if d > tol * 10.0 {
                continue;
            }
            if self.in_face_uv(i, q, u, v) == Where::Out {
                other_near = true;
                continue;
            }
            let ng = b.outward_normal(g, u, v);
            // The band of ten tolerances finds a fragment lying on a face of the solid. A fragment that crosses the face at
            // a clear angle cannot lie on it: a point of it measurably off the face (more than the tolerance) is only near
            // it, as the sample of a fragment as thin as the band is (the 2e-5 cone of a countersink 2e-5 wider than its
            // hole, sampled 7e-6 below the top face it meets at 45 degrees, read as on that face and dropped). Rays decide.
            // "Measurably" needs both surfaces exact: a fit (a B-spline, sweep, rolling-ball or offset face) stands only
            // within its fit of the shape it models, so a point a few tolerances from it is not shown to be off it (a blend
            // tool built at a loose tolerance meets the body's faces along its contact curves within that fit).
            if d > tol && n.dot(ng).abs() < 0.99 && frag_exact && exact_surface(&b.face(g).surface) {
                // (the side test needs the face flat over the distance judged: its smallest radius of curvature at the
                // foot at least ten times that distance and the band; a cone near its apex or a small sphere is not)
                if min_curvature_radius(&b.face(g).surface, cp) >= 10.0 * d.max(tol * 10.0) {
                    // (the exact side test, tried here once, changed the verdict of far-pose contact cases: the established
                    // foot-normal test stands)
                    crossed.push((q - cp).dot(ng) < 0.0);
                } else {
                    other_near = true;
                }
                continue;
            }
            other_near = true;
            match on {
                None => on = Some(ng),
                Some(n0) => {
                    if n0.dot(ng) < -0.999 {
                        return Class::In;
                    }
                }
            }
        }
        if let Some(ng) = on {
            return if ng.dot(n) > 0.0 { Class::OnSame } else { Class::OnOpp };
        }
        // Measurably off one face of the solid, within the band of no other, its foot inside that face, the face flat over
        // ten times the distance judged and the band: the solid there is that face's side the point is on. Rays from a
        // point a tolerance or two off a face can miss that face's crossing, and the side is exact where the face is
        // flat over that reach. Several such faces that agree decide too; otherwise (another face near, a face curved
        // tighter than that, as a cone near its apex) the rays decide.
        if !crossed.is_empty() && !other_near && crossed.iter().all(|&x| x == crossed[0]) {
            return if crossed[0] { Class::In } else { Class::Out };
        }
        // Not on any face: In/Out by ray parity. In a robust retry take the majority of all rays and the
        // winding number on a tie, rather than trusting the first decisive ray: a single ray can miss a
        // crossing on a spline face (iterative `line_bspline`), which flips the parity of a point far from
        // the body - the thickened wide cone onto a plate drops the plate caps because the inner cone
        // wall's second crossing is missed and a cap far outside the tool is read as In. Sliver fragments
        // (a thin lens between near-tangent surfaces) hit the same vote because their single rays disagree.
        if robust {
            let (mut ins, mut outs) = (0usize, 0usize);
            for d in RAYS {
                match self.ray_parity(q, Vec3::new(d[0], d[1], d[2])) {
                    Some(true) => ins += 1,
                    Some(false) => outs += 1,
                    None => {}
                }
            }
            if ins != outs && (ins == 0 || outs == 0 || ins.abs_diff(outs) >= 2) {
                return if ins > outs { Class::In } else { Class::Out };
            }
            return if winding_number(b, &self.faces, q) > 0.5 { Class::In } else { Class::Out };
        }
        if let Some(ds) = self.best_rays {
            for d in ds {
                if let Some(inside) = self.ray_parity(q, d) {
                    return if inside { Class::In } else { Class::Out };
                }
            }
        }
        for d in RAYS {
            if let Some(inside) = self.ray_parity(q, Vec3::new(d[0], d[1], d[2])) {
                return if inside { Class::In } else { Class::Out };
            }
        }
        // every ray ambiguous (or a face without a closed-form line
        // intersection): generalised winding number
        if winding_number(b, &self.faces, q) > 0.5 {
            Class::In
        } else {
            Class::Out
        }
    }

    /// Is `p` within `band` of an edge of face `i`?
    fn near_edge(&self, i: usize, p: Vec3, band: f64) -> bool {
        let b = self.body;
        self.edges[i].iter().any(|&e| {
            let ed = b.edge(e);
            near_hull(&ed.curve, (ed.t0, ed.t1), p, band) && super::imprint::near_in_range(&ed.curve, (ed.t0, ed.t1), p, band)
        })
    }

    /// Each face and its box (the one the ray tree holds: padded to cover the face's bulge).
    pub(crate) fn face_boxes(&self) -> impl Iterator<Item = (FaceId, crate::bvh::Aabb)> + '_ {
        self.faces.iter().enumerate().map(|(i, &f)| (f, self.bvh.item_box(i)))
    }

    /// Ray parity of `q` along each of the fixed ray directions: (rays that say inside, rays that say outside); an
    /// ambiguous ray (grazing, through an edge, a surface without a closed-form line intersection) counts for neither.
    pub(crate) fn ray_votes(&self, q: Vec3) -> (usize, usize) {
        let (mut ins, mut outs) = (0, 0);
        for d in RAYS {
            match self.ray_parity(q, Vec3::new(d[0], d[1], d[2])) {
                Some(true) => ins += 1,
                Some(false) => outs += 1,
                None => {}
            }
        }
        (ins, outs)
    }

    /// The first of the [`Solid::ray_votes`] rays alone: `Some(false)` when it says outside (then `ray_votes` has an
    /// outside vote), a cheap way to drop points that can never be confirmed inside.
    pub(crate) fn first_ray_vote(&self, q: Vec3) -> Option<bool> {
        let d = RAYS[0];
        self.ray_parity(q, Vec3::new(d[0], d[1], d[2]))
    }

    /// Parity of the crossings of the ray `q + t d` (t > 0); None when the
    /// ray grazes a face, passes through an edge, or meets a surface
    /// without a closed-form line intersection.
    fn ray_parity(&self, q: Vec3, d: Vec3) -> Option<bool> {
        let b = self.body;
        let mut count = 0usize;
        let mut ok = true;
        self.bvh.visit_ray(q, d, 0.0, f64::INFINITY, |i| {
            let s = &b.face(self.faces[i]).surface;
            let Some(mut ts) = crate::intersect::cs::ray_params(q, d, s, self.tol) else {
                ok = false;
                return false;
            };
            ts.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut prev: Option<f64> = None;
            // an offset surface's closest point can be on another sheet of its base: the face test takes the root's own
            // parameters, and without them it must land back on the hit
            let offset = matches!(s, Surface::Offset { .. });
            let at = |p: Vec3, uv: Option<(f64, f64)>| match uv {
                Some((u, v)) => Some((self.in_face_at(i, p, u, v), u, v)),
                None => (!offset || s.closest_point(p).2.dist(p) <= self.tol * 10.0).then(|| self.in_face_with_uv(i, p)),
            };
            for (t, uv) in ts {
                if t.abs() <= self.tol * 10.0 {
                    // q on this surface: outside the face there is no crossing
                    // at the start of the ray (the fallback to the winding
                    // number costs seconds); on its boundary / inside: ambiguous
                    // (the root's parameters are those of the hit, which is `q` to within this band)
                    if at(q, uv).is_some_and(|h| h.0 == Where::Out) {
                        continue;
                    }
                    ok = false;
                    return false;
                }
                if t < 0.0 {
                    continue;
                }
                if prev.is_some_and(|p| (t - p).abs() <= self.tol * 10.0) {
                    ok = false;
                    return false; // double root: tangent
                }
                prev = Some(t);
                let p = q + d * t;
                let Some(hit) = at(p, uv) else {
                    ok = false;
                    return false;
                };
                match hit {
                    (Where::On, _, _) => {
                        ok = false;
                        return false;
                    }
                    (Where::Out, _, _) => {}
                    (Where::In, u, v) => {
                        let nn = s.normal(u, v).normalize();
                        if nn.dot(d).abs() < 1e-3 {
                            ok = false;
                            return false; // grazing
                        }
                        if self.ray_band > 0.0 && (nn.dot(d).abs() < 0.05 || self.near_edge(i, p, self.ray_band)) {
                            ok = false;
                            return false; // too close to an edge or to grazing for a fitted face
                        }
                        count += 1;
                    }
                }
            }
            true
        });
        ok.then_some(count % 2 == 1)
    }
}

/// Outward normal of a (surface, sense) pair at the closest point to `p`.
pub fn outward(s: &Surface, sense: bool, p: Vec3) -> Vec3 {
    let (u, v) = s.closest_param(p);
    let n = s.normal(u, v);
    if sense {
        n
    } else {
        -n
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::tests::{box_body, cyl_body};

    fn meridian(u: f64, r: f64) -> Curve {
        let x = Vec3::new(u.cos(), u.sin(), 0.0);
        Curve::Circle { frame: ck_geom::Frame { o: Vec3::ZERO, x, y: Vec3::Z, z: x.cross(Vec3::Z) }, r }
    }

    /// (name, surface, [(theta, loop pieces CCW in uv)], uv area per radian of theta)
    #[allow(clippy::type_complexity)]
    fn pole_cases() -> Vec<(&'static str, Surface, Vec<(f64, Vec<(Curve, f64, f64)>)>, f64)> {
        use std::f64::consts::FRAC_PI_2 as H;
        let r = 5.0;
        let sph = Surface::Sphere { frame: ck_geom::Frame::identity(), r };
        let eq = || Curve::Circle { frame: ck_geom::Frame::identity(), r };
        let thetas = [H, 2.0 * H, 3.0 * H];
        let north = thetas.iter().map(|&t| (t, vec![(eq(), 0.0, t), (meridian(t, r), 0.0, H), (meridian(0.0, r), H, 0.0)])).collect();
        let south = thetas.iter().map(|&t| (t, vec![(eq(), t, 0.0), (meridian(0.0, r), 0.0, -H), (meridian(t, r), -H, 0.0)])).collect();
        let lune = thetas.iter().map(|&t| (t, vec![(meridian(t, r), -H, H), (meridian(0.0, r), H, -H)])).collect();
        let lune_split = thetas.iter().map(|&t| (t, vec![(meridian(0.0, r), 0.0, -H), (meridian(t, r), -H, H), (meridian(0.0, r), H, 0.0)])).collect();
        // cone: radius 5 at v = 0 (z = 0), 45 degrees, apex at v = -5 (z = -5)
        let cone = Surface::Cone { frame: ck_geom::Frame::identity(), r, semi_angle: std::f64::consts::FRAC_PI_4 };
        let apex = Vec3::new(0.0, 0.0, -5.0);
        let base = |u: f64| Vec3::new(r * u.cos(), r * u.sin(), 0.0);
        let cone_cases = thetas
            .iter()
            .map(|&t| {
                (t, vec![(Curve::Line { o: apex, d: base(t) - apex }, 0.0, 1.0), (eq(), t, 0.0), (Curve::Line { o: apex, d: base(0.0) - apex }, 1.0, 0.0)])
            })
            .collect();
        vec![("north", sph.clone(), north, H), ("south", sph.clone(), south, H), ("lune", sph.clone(), lune, 2.0 * H), ("lune_split", sph, lune_split, 2.0 * H), ("cone", cone, cone_cases, 5.0)]
    }

    #[test]
    fn faces_and_solids() {
        let a = box_body("F2", 0.0, 0.0, 40.0, 20.0, 0.0, 10.0);
        let c0 = a.find_face("F2.C0").unwrap();
        assert_eq!(point_in_face(&a, c0, Vec3::new(5., 0., -5.), 1e-6), Where::In);
        assert_eq!(point_in_face(&a, c0, Vec3::new(0., 0., -5.), 1e-6), Where::On);
        assert_eq!(point_in_face(&a, c0, Vec3::new(45., 0., -5.), 1e-6), Where::Out);
        assert_eq!(classify_point(&a, Vec3::new(5., 5., -5.), Vec3::X, 1e-6), Class::In);
        assert_eq!(classify_point(&a, Vec3::new(50., 5., -5.), Vec3::X, 1e-6), Class::Out);
        assert_eq!(classify_point(&a, Vec3::new(5., 0., -5.), -Vec3::Y, 1e-6), Class::OnSame);
        assert_eq!(classify_point(&a, Vec3::new(5., 0., -5.), Vec3::Y, 1e-6), Class::OnOpp);
        // periodic face
        let c = cyl_body("F4", 20.0, 10.0, 5.0, -1.0, 11.0);
        let s = c.find_face("F4.S.e1").unwrap();
        for ang in [0.1f64, 1.0, 3.0, 6.2] {
            let p = Vec3::new(20.0 + 5.0 * ang.cos(), 4.0, -10.0 - 5.0 * ang.sin());
            assert_eq!(point_in_face(&c, s, p, 1e-6), Where::In, "{ang}");
        }
        assert_eq!(point_in_face(&c, s, Vec3::new(25.0, 12.0, -10.0), 1e-6), Where::Out);
    }

    /// The cap of a 270 degree revolve of a quarter disc: arc along the equator, meridian up at 270 degrees, meridian down at 0.
    /// The descent's u after the pole is unwrapped against the u carried through it (2 pi, not 0): the polygon must still be
    /// the face (u in [0, 3 pi / 2]), not the missing quarter, either way round the loop.
    #[test]
    fn partial_sphere_cap_through_the_pole_is_the_face() {
        use std::f64::consts::{FRAC_PI_2, PI};
        let s = Surface::Sphere { frame: ck_geom::Frame::identity(), r: 5.0 };
        let eq = Curve::Circle { frame: ck_geom::Frame::identity(), r: 5.0 };
        let up = Curve::Circle { frame: ck_geom::Frame { o: Vec3::ZERO, x: -Vec3::Y, y: Vec3::Z, z: -Vec3::X }, r: 5.0 };
        let down = Curve::Circle { frame: ck_geom::Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Z, z: -Vec3::Y }, r: 5.0 };
        let want = 1.5 * PI * FRAC_PI_2;
        for sense in [true, false] {
            let mut pieces = vec![(&eq, 0.0, 1.5 * PI), (&up, 0.0, FRAC_PI_2), (&down, FRAC_PI_2, 0.0)];
            if !sense {
                pieces = pieces.into_iter().rev().map(|(c, a, b)| (c, b, a)).collect();
            }
            let poly = loop_polygon(&s, &pieces, sense);
            let area = poly_area(&poly);
            assert!((area.abs() - want).abs() < 1e-2 * want && (area > 0.0) == sense, "sense {sense}: area {area} vs {want}");
            for (u, v) in [(0.47, 0.1), (0.47, 1.4), (2.36, 0.3), (4.24, 1.0), (4.6, 0.05)] {
                assert!(in_polygon(&s, Vec2::new(u, v), &poly), "sense {sense}: ({u}, {v}) on the face");
            }
            for (u, v) in [(5.0, 0.3), (6.0, 1.2), (5.5, 0.01)] {
                assert!(!in_polygon(&s, Vec2::new(u, v), &poly), "sense {sense}: ({u}, {v}) in the missing quarter");
            }
        }
    }

    /// Loops through a pole of every kind a partial revolve (90, 180, 270 degrees) gives: the north and south caps of a
    /// quarter disc (arc, meridian to the pole, meridian back), the lune of a half disc (both poles; whole meridians, and
    /// the start meridian split at the equator), a pointed cone (lines to the apex), each both ways round (`sense`) and
    /// started at every piece. Expected values are closed forms: the uv face is the rectangle u in [0, theta] by the
    /// latitude span (pi / 2, pi; the cone's 5), so the polygon's area is theta times that, positive when `sense`; points at
    /// longitudes inside the turn are on it, points in the missing wedge are not, near the pole included.
    #[test]
    fn partial_revolve_loops_through_a_pole_bound_the_face() {
        use std::f64::consts::{FRAC_PI_2, TAU};
        let mut both = vec![];
        for (name, s, cases, span) in pole_cases() {
            // v of the rim and of the pole
            let (rim, pole) = match name {
                "north" => (0.0, FRAC_PI_2),
                "south" => (0.0, -FRAC_PI_2),
                "cone" => (0.0, -5.0),
                _ => (-FRAC_PI_2, FRAC_PI_2),
            };
            for (theta, pieces) in cases {
                for sense in [true, false] {
                    let mut ps: Vec<(&Curve, f64, f64)> = pieces.iter().map(|(c, a, b)| (c, *a, *b)).collect();
                    if !sense {
                        ps = ps.into_iter().rev().map(|(c, a, b)| (c, b, a)).collect();
                    }
                    for rot in 0..ps.len() {
                        let mut r = ps.clone();
                        r.rotate_left(rot);
                        let at = format!("{name} {:.0} sense {sense} start {rot}", theta.to_degrees());
                        POLE_TRACE.with(|t| t.set(0));
                        let poly = loop_polygon(&s, &r, sense);
                        let tr = POLE_TRACE.with(|t| t.get());
                        if tr & 1 != 0 && tr & !1 != 0 {
                            both.push(at.clone());
                        }
                        let (area, want) = (poly_area(&poly), theta * span);
                        assert!((area.abs() - want).abs() < 1e-6 * want && (area > 0.0) == sense, "{at}: area {area} vs {want}");
                        for f in [0.02, 0.5, 0.98, 0.999] {
                            let v = rim + f * (pole - rim);
                            for g in [0.02, 0.5, 0.98] {
                                let u = g * theta;
                                assert!(in_polygon(&s, Vec2::new(u, v), &poly), "{at}: ({u}, {v}) on the face");
                                let u = theta + g * (TAU - theta);
                                assert!(!in_polygon(&s, Vec2::new(u, v), &poly), "{at}: ({u}, {v}) in the missing wedge");
                            }
                        }
                    }
                }
            }
        }
        // the lune of a 180 or 270 degree turn runs through both poles: the one it starts on is closed by
        // `close_pole_spikes`, the other moved by `reseat_after_pole`
        for at in ["lune 180 sense true start 0", "lune 270 sense false start 1"] {
            assert!(both.iter().any(|b| b == at), "{at}: both pole repairs, got {both:?}");
        }
    }

    /// The memoised polygon of a loop is the very polygon [`loop_polygon_adv`] makes, with the same end, the same work
    /// counted and the same pole repairs recorded, on the first call (computed) and on a repeat (from the memo).
    #[test]
    fn loop_polygon_memo_repeats_the_computation() {
        let mut hits = 0;
        for (name, s, cases, _) in pole_cases() {
            for (_, pieces) in cases {
                for sense in [true, false] {
                    let mut ps: Vec<(&Curve, f64, f64)> = pieces.iter().map(|(c, a, b)| (c, *a, *b)).collect();
                    if !sense {
                        ps = ps.into_iter().rev().map(|(c, a, b)| (c, b, a)).collect();
                    }
                    let run = |memo: bool| {
                        POLE_TRACE.with(|t| t.set(0));
                        let w0 = ck_core::budget::work();
                        let (p, e) = if memo { loop_polygon_fine(&s, &ps, sense) } else { loop_polygon_adv(&s, &ps, sense, samples_fine) };
                        let bits: Vec<u64> = p.iter().flat_map(|q| [q.x.to_bits(), q.y.to_bits()]).collect();
                        (bits, e.map(f64::to_bits), ck_core::budget::work() - w0, POLE_TRACE.with(|t| t.get()))
                    };
                    let plain = run(false);
                    for _ in 0..2 {
                        assert_eq!(run(true), plain, "{name} sense {sense}");
                        hits += 1;
                    }
                }
            }
        }
        assert!(hits > 20);
    }

    /// `near_hull` only rejects points that the closest-point test rejects too (an ellipse arc).
    #[test]
    fn near_hull_is_lossless_on_an_ellipse() {
        let e = Curve::Ellipse { frame: ck_geom::Frame { o: Vec3::new(1.0, 2.0, 3.0), x: Vec3::X, y: Vec3::new(0.0, 0.6, 0.8), z: Vec3::new(0.0, -0.8, 0.6) }, a: 5.0, b: 2.0 };
        let r = (0.3, 2.4);
        let tol = 1e-3;
        let mut rejected = 0;
        for i in 0..400 {
            let t = i as f64 * 0.37;
            let p = Vec3::new(1.0 + 7.0 * t.sin(), 2.0 + 4.0 * (1.3 * t).cos(), 3.0 + 4.0 * (0.7 * t).sin());
            for q in [p, e.eval(r.0 + (r.1 - r.0) * (i as f64 / 400.0)) + Vec3::new(0.0, 0.0, 1e-4)] {
                if !near_hull(&e, r, q, tol) {
                    rejected += 1;
                    assert!(!super::super::imprint::near_in_range(&e, r, q, tol), "{q:?}");
                }
            }
        }
        assert!(rejected > 100);
    }

    /// Points outside the solid's box answer Out by the box alone, the same as the rays answer them; points
    /// just inside the box (within the faces' padding) still go through the rays.
    #[test]
    fn outside_the_box_is_out() {
        let c = cyl_body("F4", 20.0, 10.0, 5.0, -1.0, 11.0);
        let solid = Solid::new(&c, 1e-6);
        let bb = solid.bvh.bbox();
        for p in [Vec3::new(bb.max.x + 1.0, 5.0, -10.0), Vec3::new(20.0, bb.min.y - 1e-3, -10.0), Vec3::new(-100.0, 50.0, 70.0)] {
            assert!(!bb.contains(p));
            assert_eq!(solid.classify(p, Vec3::X), Class::Out, "{p:?}");
        }
        // the box's corner region: outside the cylinder but inside the padded box
        assert!(bb.contains(Vec3::new(15.5, 5.0, -5.5)));
        assert_eq!(solid.classify(Vec3::new(15.5, 5.0, -5.5), Vec3::X), Class::Out);
        assert_eq!(solid.classify(Vec3::new(20.0, 5.0, -10.0), Vec3::X), Class::In);
    }

    /// `uv_near_fp` with the surface hash taken once answers exactly what `uv_near` does per point.
    #[test]
    fn uv_near_fp_is_bit_identical() {
        use ck_geom::nurbs::bsurf::BSplineSurface;
        let n = 6;
        let knots = vec![0.0, 0.0, 0.0, 0.0, 0.3, 0.7, 1.0, 1.0, 1.0, 1.0];
        let ctrl: Vec<Vec3> = (0..n * n).map(|k| Vec3::new((k / n) as f64 * 3.0, (k % n) as f64 * 3.0, ((k * 7919 % 13) as f64 - 6.0) * 0.4)).collect();
        let s = Surface::BSpline(Box::new(BSplineSurface::new(3, 3, knots.clone(), knots, n, n, ctrl, None).unwrap()));
        let fp = spline_fp(&s);
        assert!(fp.is_some());
        let mut prev = None;
        for k in 0..60 {
            let t = k as f64 / 59.0;
            let p = Vec3::new(2.0 + 11.0 * t, 1.5 + 9.0 * (6.0 * t).sin().abs(), 3.0 * (t * 9.0).cos());
            let a = uv_near(&s, p, prev);
            let b = uv_near_fp(&s, fp, p, prev);
            assert_eq!((a.x.to_bits(), a.y.to_bits()), (b.x.to_bits(), b.y.to_bits()), "{k}");
            prev = Some(a);
        }
    }

    /// A face on an offset spline surface takes part in ray parity: rays that reach it are decided, not all left
    /// ambiguous (which sent every such sample to a winding number over the whole body).
    #[test]
    fn rays_through_an_offset_face_are_decided() {
        use ck_geom::nurbs::bsurf::BSplineSurface;
        let plain = box_body("F2", 0.0, 0.0, 40.0, 20.0, 0.0, 10.0);
        let mut b = plain.clone();
        let cap = b.find_face("F2.C1").unwrap();
        let Surface::Plane { frame } = b.face(cap).surface.clone() else { panic!("planar cap") };
        // the same plane as the offset, by 2, of a flat patch 2 below it
        let ctrl = [(-100.0, -100.0), (-100.0, 100.0), (100.0, -100.0), (100.0, 100.0)]
            .iter()
            .map(|&(x, y)| frame.o + frame.x * x + frame.y * y - frame.z * 2.0)
            .collect();
        let base = BSplineSurface::new(1, 1, vec![0.0, 0.0, 1.0, 1.0], vec![0.0, 0.0, 1.0, 1.0], 2, 2, ctrl, None).unwrap();
        b.faces[cap.idx()].surface = Surface::Offset { base: Box::new(Surface::BSpline(Box::new(base))), dist: 2.0 };
        let (with_offset, with_plane) = (Solid::new(&b, 1e-6), Solid::new(&plain, 1e-6));
        let (lo, hi) = plain.bbox();
        for (i, j, k) in [(1, 1, 1), (3, 2, 1), (1, 3, 3), (2, 2, 2), (5, 1, 2)] {
            let at = |lo: f64, hi: f64, n: i32| lo + (hi - lo) * n as f64 / 6.0;
            let q = Vec3::new(at(lo.x, hi.x, i), at(lo.y, hi.y, j), at(lo.z, hi.z, k));
            let want = with_plane.ray_votes(q);
            assert!(want.0 >= 4 && want.1 == 0, "{want:?}");
            assert_eq!(with_offset.ray_votes(q), want, "{q:?}");
        }
    }

    /// An offset face whose base comes back near itself behind the middle of the face: the closest point of a hit there
    /// is on the other sheet, so the root's own parameters place it, and every point of the box stays inside.
    #[test]
    fn a_hit_is_placed_by_its_own_parameters_not_the_closest_sheet() {
        let plain = box_body("F2", 0.0, 0.0, 40.0, 20.0, 0.0, 10.0);
        let mut b = plain.clone();
        let cap = b.find_face("F2.C1").unwrap();
        let Surface::Plane { frame } = b.face(cap).surface.clone() else { panic!() };
        let (lo, hi) = plain.bbox();
        let c = frame.to_local((lo + hi) * 0.5);
        let line = |a: (f64, f64), b: (f64, f64)| [(a.0 + (b.0 - a.0) / 3.0, a.1 + (b.1 - a.1) / 3.0), (a.0 + (b.0 - a.0) * 2.0 / 3.0, a.1 + (b.1 - a.1) * 2.0 / 3.0), b];
        // (x from the box centre, height above the cap): straight under the face, far round, and back close behind it
        let mut prof = vec![(-100.0, 0.0)];
        prof.extend(line((-100.0, 0.0), (100.0, 0.0)));
        prof.extend([(130.0, 0.0), (130.0, 30.0), (100.0, 30.0)]);
        prof.extend([(9.0, 30.0), (9.0, 3.0), (3.0, 3.0)]);
        prof.extend(line((3.0, 3.0), (-3.0, 3.0)));
        prof.extend([(-9.0, 3.0), (-9.0, 30.0), (-100.0, 30.0)]);
        let segs = (prof.len() - 1) / 3;
        let mut ku = vec![0.0; 4];
        for k in 1..segs {
            ku.extend([k as f64; 3]);
        }
        ku.extend([segs as f64; 4]);
        let mut ctrl = vec![];
        for &(x, h) in &prof {
            // the other arm comes near only in the middle of the width: the face's edges see none of it
            for (y, near) in [(-100.0, false), (-8.0, false), (-6.0, true), (6.0, true), (8.0, false), (100.0, false)] {
                let h = if h == 3.0 && !near { 30.0 } else { h };
                ctrl.push(frame.o + frame.x * (c.x + x) + frame.y * (c.y + y) + frame.z * (h - 2.0));
            }
        }
        let base = ck_geom::nurbs::bsurf::BSplineSurface::new(3, 1, ku, vec![0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 5.0], prof.len(), 6, ctrl, None).unwrap();
        b.faces[cap.idx()].surface = Surface::Offset { base: Box::new(Surface::BSpline(Box::new(base))), dist: 2.0 };
        let solid = Solid::new(&b, 1e-6);
        let mut decided = 0;
        for i in 1..12 {
            for j in 1..4 {
                for k in 1..6 {
                    let at = |lo: f64, hi: f64, n: i32, m: i32| lo + (hi - lo) * n as f64 / m as f64;
                    let q = Vec3::new(at(lo.x, hi.x, i, 12), at(lo.y, hi.y, j, 4), at(lo.z, hi.z, k, 6));
                    let (ins, outs) = solid.ray_votes(q);
                    assert!(ins > outs || ins + outs == 0, "{q:?}: {ins} in, {outs} out");
                    decided += (ins > 0) as usize;
                }
            }
        }
        assert!(decided > 150, "{decided}");
    }
}
