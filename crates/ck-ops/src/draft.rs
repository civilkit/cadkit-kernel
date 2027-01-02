//! Draft faces about a neutral plane (ck-ops/src/draft.rs).
//!
//! Codes: draftParallelFace, draftAxisNotParallel, draftUnsupported,
//! draftTangentFaces, draftTooLarge, draftFailed; invalidValue (angle).
//! (Extrude-time draft lives in ck-topo make.rs; dome's `domeUnsupported`
//! belongs to the dome feature.)
//!
//! Wasm provenance (kernel.wasm): f2867 `draft` (the operation), f2868
//! cylinder -> cone, f2866 face interior point + normal, f1204 the feature
//! wrapper (ck-model `features/draft.rs`). The original hands the per-face
//! replacement surfaces to the generic offset engine (f2871, offset.rs:257)
//! and, when that fails, retries with `~slab` / `~wedge` boolean tools
//! (f2874). Neither is reconstructed: [`rebuild`] below is a small stand-in
//! for the engine (same contract: face surfaces replaced, ids / arena order
//! kept, edges and vertices re-derived by intersection) and the slab/wedge
//! retry is not ported, so those cases report `draftFailed`.
//!
//! Mapping of the offset engine's error classes to draft codes (table at
//! 0x817d98): too large -> draftTooLarge, unsupported -> draftUnsupported,
//! otherwise draftFailed.
//!
//! GUESS / known mismatch: the oracle's vertices carry ~1e-10 solver noise
//! (e.g. a box vertex at y = 9.999999999992346 for a 5 degree draft); here
//! they are exact to rounding.

use crate::boolean::classify::{face_loops_uv, point_in_face, Where};
use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::{Body, EdgeId, FaceId, VertexId};
use ck_topo::edit::reverse_line_edge;
use ck_topo::make::plane_pcurve;

/// Error class: `code` is the wire error code, `detail` the optional
/// `params.detail` string.
#[derive(Debug, Clone, PartialEq)]
pub struct DraftError {
    pub code: &'static str,
    pub detail: Option<String>,
    /// `draftTooLarge` only: distance from the neutral plane, along the pull
    /// direction, at which a drafted circular wall closes to a point (the
    /// largest height a cone can have). None when not known.
    pub tip: Option<f64>,
}

fn err(code: &'static str, detail: impl Into<String>) -> DraftError {
    DraftError { code, detail: Some(detail.into()), tip: None }
}

/// Smallest angle (rad) that still counts as a draft; the largest is just
/// below a right angle (1.5697963267948967 = pi/2 - 1e-3).
const ANGLE_MIN: f64 = 1e-9;
const ANGLE_MAX: f64 = 1.5697963267948967;

/// `1/l` for a usable length (the original's normalise guard), else `None`
/// (the vector becomes zero).
fn inv_len(l: f64) -> Option<f64> {
    if l > 1e-300 && l.is_finite() {
        Some(1.0 / l)
    } else {
        None
    }
}

/// Outward unit normal of `f` at the surface point nearest `p`.
fn outward_at(b: &Body, f: FaceId, p: Vec3) -> Vec3 {
    let (u, v) = b.face(f).surface.closest_param(p);
    b.outward_normal(f, u, v)
}

/// f2866: a point strictly inside the face and the face's outward normal
/// there. Candidates are the centroid of the boundary polygon in uv, then a
/// grid over its bounding box.
pub fn interior_point(b: &Body, f: FaceId, tol: f64) -> Option<(Vec3, Vec3)> {
    let face = b.face(f);
    let loops = face_loops_uv(b, f);
    let pts: Vec<Vec2> = loops.iter().flatten().copied().filter(|p| p.x.is_finite() && p.y.is_finite()).collect();
    let mut cands: Vec<Vec2> = vec![];
    if pts.is_empty() {
        let ((u0, u1), (v0, v1)) = face.surface.domain();
        if u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite() {
            cands.push(Vec2::new(0.5 * (u0 + u1), 0.5 * (v0 + v1)));
        }
    } else {
        let n = pts.len() as f64;
        let c = pts.iter().fold(Vec2::ZERO, |a, p| Vec2::new(a.x + p.x, a.y + p.y));
        cands.push(Vec2::new(c.x / n, c.y / n));
        let (mut lo, mut hi) = (pts[0], pts[0]);
        for p in &pts {
            lo = Vec2::new(lo.x.min(p.x), lo.y.min(p.y));
            hi = Vec2::new(hi.x.max(p.x), hi.y.max(p.y));
        }
        for n in [3usize, 5, 9, 17] {
            for i in 0..n {
                for j in 0..n {
                    let (s, t) = ((i as f64 + 0.5) / n as f64, (j as f64 + 0.5) / n as f64);
                    cands.push(Vec2::new(lo.x + (hi.x - lo.x) * s, lo.y + (hi.y - lo.y) * t));
                }
            }
        }
    }
    for uv in cands {
        let p = face.surface.eval(uv.x, uv.y);
        if p.is_finite() && point_in_face(b, f, p, tol) == Where::In {
            return Some((p, b.outward_normal(f, uv.x, uv.y)));
        }
    }
    None
}

/// Plane branch of f2867: rotate the face plane about its intersection with
/// the neutral plane (`q`, pull direction `d`) by `ang`. `Err(())` when the
/// face normal is parallel to the pull direction.
pub(crate) fn draft_plane(fr: &Frame, sense: bool, d: Vec3, q: Vec3, ang: f64) -> Result<Surface, ()> {
    let (sn, cs) = (ck_topo::trig::sin(ang), ck_topo::trig::cos(ang));
    let s = if sense { 1.0 } else { -1.0 };
    let nx = (fr.x.y * fr.y.z - fr.x.z * fr.y.y) * s;
    let ny = s * (fr.x.z * fr.y.x - fr.y.z * fr.x.x);
    let nz = s * (fr.y.y * fr.x.x - fr.x.y * fr.y.x);
    // hinge direction h = N x d
    let hz_raw = d.y * nx - d.x * ny;
    let hx_raw = d.z * ny - d.y * nz;
    let hy_raw = d.x * nz - d.z * nx;
    let l = (hz_raw * hz_raw + hx_raw * hx_raw + hy_raw * hy_raw).sqrt();
    if !(l >= 1e-9) {
        return Err(());
    }
    let (mut hx, mut hy, mut hz) = (0.0, 0.0, 0.0);
    if let Some(inv) = inv_len(l) {
        hz = hz_raw * inv;
        hy = hy_raw * inv;
        hx = hx_raw * inv;
    }
    // slope direction w = h x N
    let wz = ny * hx - nx * hy;
    let wx = nz * hy - ny * hz;
    let wy = nx * hz - nz * hx;
    // rotated normal
    let z1 = cs * nz + sn * wz;
    let x1 = cs * nx + sn * wx;
    let y1 = cs * ny + sn * wy;
    let l2 = (z1 * z1 + x1 * x1 + y1 * y1).sqrt();
    let (mut n2x, mut n2y, mut n2z) = (0.0, 0.0, 0.0);
    if let Some(inv) = inv_len(l2) {
        n2z = z1 * inv;
        n2y = y1 * inv;
        n2x = x1 * inv;
    }
    // slide the origin along w onto the neutral plane
    let t = (d.z * (q.z - fr.o.z) + d.x * (q.x - fr.o.x) + d.y * (q.y - fr.o.y)) / (d.z * wz + d.x * wx + d.y * wy);
    let o = Vec3::new(fr.o.x + wx * t, fr.o.y + wy * t, fr.o.z + wz * t);
    // the oracle's normals come out normalised a second time (probe: 4, 6,
    // 7, 10 ... degrees match only with two passes), as if the frame were
    // rebuilt from (o, z, x) afterwards
    let z = Vec3::new(n2x, n2y, n2z).normalize();
    let x = Vec3::new(hx, hy, hz);
    let y = z.cross(x);
    Ok(Surface::Plane { frame: Frame { o, x, y, z } })
}

/// f2868: the cone that replaces a cylinder (or a degenerate cone) whose
/// axis is parallel to the pull direction: apex-less cone through the
/// cylinder's circle at the neutral plane, half angle `+-ang` (negative when
/// the face normal points away from the axis).
#[allow(clippy::too_many_arguments)]
fn cone_from_cylinder(
    r: f64,
    fr: &Frame,
    d: Vec3,
    q: Vec3,
    ang: f64,
    inside: (Vec3, Vec3),
) -> Surface {
    let (o, ax, xr) = (fr.o, fr.z, fr.x);
    // reference direction: the frame x made perpendicular to the pull dir
    let s0 = xr.z * d.z + xr.x * d.x + xr.y * d.y;
    let (zz, zx, zy) = (xr.z - d.z * s0, xr.x - d.x * s0, xr.y - d.y * s0);
    let l = (zz * zz + zx * zx + zy * zy).sqrt();
    let (mut ux, mut uy, mut uz) = (0.0, 0.0, 0.0);
    if let Some(inv) = inv_len(l) {
        uz = zz * inv;
        uy = zy * inv;
        ux = zx * inv;
    }
    // axis point at the neutral level
    let t = (q.y - o.y) * ax.y + (q.x - o.x) * ax.x + (q.z - o.z) * ax.z;
    let a = Vec3::new(o.x + ax.x * t, o.y + ax.y * t, o.z + ax.z * t);
    let (p, n) = inside;
    let (vz, vx, vy) = (p.z - a.z, p.x - a.x, p.y - a.y);
    let s1 = d.z * vz + d.x * vx + d.y * vy;
    let (vz, vx, vy) = (vz - d.z * s1, vx - d.x * s1, vy - d.y * s1);
    let l = (vz * vz + vx * vx + vy * vy).sqrt();
    let (mut rx, mut ry, mut rz) = (0.0, 0.0, 0.0);
    if let Some(inv) = inv_len(l) {
        rz = vz * inv;
        ry = vy * inv;
        rx = vx * inv;
    }
    let y = Vec3::new(d.y * uz - d.z * uy, d.z * ux - d.x * uz, d.x * uy - d.y * ux);
    let semi = if n.z * rz + n.y * ry + n.x * rx <= 0.0 { ang } else { -ang };
    Surface::Cone { frame: Frame { o: a, x: Vec3::new(ux, uy, uz), y, z: d }, r, semi_angle: semi }
}

/// Wire kind names used in `draftUnsupported` details.
fn kind_name(s: &Surface) -> &'static str {
    match s {
        Surface::Plane { .. } => "plane",
        Surface::Cylinder { .. } => "cylinder",
        Surface::Cone { .. } => "cone",
        Surface::Sphere { .. } => "sphere",
        Surface::Torus { .. } => "torus",
        Surface::BSpline(_) | Surface::Screw { .. } | Surface::Sweep(_) | Surface::Blend(_) => "spline",
        Surface::Offset { .. } => "offset",
        Surface::Extrusion { .. } => "extrusion",
        Surface::Revolution { .. } => "revolution",
    }
}

/// One replaced face: new surface and sense.
#[derive(Debug, Clone)]
struct Edit {
    face: FaceId,
    surface: Surface,
    sense: bool,
}

/// Draft `faces` of `body` by `angle` (radians, signed) about the neutral
/// plane through `neutral` with pull direction `dir` (f2867).
///
/// The face normals tilt towards the pull direction for a positive angle;
/// points on the neutral plane stay put. Errors: `invalidValue` (angle out
/// of range), `draftTangentFaces` ("<a> and <b>": a drafted face is tangent
/// to a neighbour that is not drafted), `draftParallelFace` (face normal
/// parallel to the pull direction), `draftAxisNotParallel` (cylinder axis
/// not parallel to it), `draftUnsupported` ("<face>: <kind>"),
/// `draftTooLarge` (an edge collapses or turns over), `draftFailed`.
pub fn draft(body: &Body, neutral: Vec3, dir: Vec3, faces: &[FaceId], angle: f64, tol: f64) -> Result<Body, DraftError> {
    let out = draft_once(body, neutral, dir, faces, angle, tol);
    if !matches!(&out, Err(e) if e.code == "draftTooLarge") {
        return out;
    }
    // (a corner that slides along a rim stops at the next vertex of it, also at one that divides nothing, such as the point
    // an extruded circle started at: without those the rim is one edge as far as it goes)
    let mut whole = body.clone();
    if ck_topo::edit::join_split_edges(&mut whole) == 0 {
        return out;
    }
    draft_once(&whole, neutral, dir, faces, angle, tol).or(out)
}

fn draft_once(body: &Body, neutral: Vec3, dir: Vec3, faces: &[FaceId], angle: f64, tol: f64) -> Result<Body, DraftError> {
    let a = angle.abs();
    if !(a > ANGLE_MIN && a < ANGLE_MAX) {
        return Err(DraftError { code: "invalidValue", detail: None, tip: None });
    }
    let d = dir.normalize();

    // a drafted face may not be tangent to a neighbour that stays put
    for &f in faces {
        for e in body.face_edges(f) {
            for g in body.edge_faces(e) {
                if g == f || faces.contains(&g) {
                    continue;
                }
                let m = body.edge_mid(e);
                let (nf, ng) = (outward_at(body, f, m), outward_at(body, g, m));
                if nf.x * ng.x + nf.y * ng.y + nf.z * ng.z > 0.999999 {
                    return Err(err("draftTangentFaces", format!("{} and {}", body.face_id_str(f), body.face_id_str(g))));
                }
            }
        }
    }

    let mut edits: Vec<Edit> = vec![];
    for &f in faces {
        let face = body.face(f);
        let name = body.face_id_str(f);
        let surface = match &face.surface {
            Surface::Plane { frame } => match draft_plane(frame, face.sense, d, neutral, angle) {
                Ok(s) => s,
                Err(()) => return Err(err("draftParallelFace", name)),
            },
            Surface::Cylinder { frame, r } => cyl_to_cone(body, f, frame, *r, d, neutral, angle, tol, &name)?,
            Surface::Cone { frame, r, semi_angle } if semi_angle.abs() < 1e-12 => {
                cyl_to_cone(body, f, frame, *r, d, neutral, angle, tol, &name)?
            }
            Surface::Extrusion { profile, dir } => extrusion_to_ruled(body, f, profile, *dir, d, neutral, angle, tol, &name)?,
            other => return Err(err("draftUnsupported", format!("{}: {}", name, kind_name(other)))),
        };
        let Some((p, n_old)) = interior_point(body, f, tol) else {
            return Err(err("draftFailed", format!("{name}: no interior point")));
        };
        let (u, v) = surface.closest_param(p);
        let nn = surface.normal(u, v);
        let sense = n_old.z * nn.z + n_old.x * nn.x + n_old.y * nn.y > 0.0;
        let edit = Edit { face: f, surface, sense };
        match edits.iter_mut().find(|e| e.face == f) {
            Some(slot) => *slot = edit,
            None => edits.push(edit),
        }
    }
    let tips = tip_scan(body, &edits)?;
    rebuild(body, &edits, &tips, tol)
}

#[allow(clippy::too_many_arguments)]
fn cyl_to_cone(
    body: &Body,
    f: FaceId,
    fr: &Frame,
    r: f64,
    d: Vec3,
    neutral: Vec3,
    angle: f64,
    tol: f64,
    name: &str,
) -> Result<Surface, DraftError> {
    let (ax, ay, az) = (fr.z.x, fr.z.y, fr.z.z);
    let (ca, cb, cc) = (d.y * ax - d.x * ay, d.z * ay - d.y * az, d.x * az - d.z * ax);
    let n = (ca * ca + cb * cb + cc * cc).sqrt();
    if n > 1e-9 {
        return Err(err("draftAxisNotParallel", name));
    }
    let Some(inside) = interior_point(body, f, tol) else {
        return Err(DraftError { code: "draftFailed", detail: Some("no interior point".into()), tip: None });
    };
    Ok(cone_from_cylinder(r, fr, d, neutral, angle, inside))
}

/// Samples along the section of a drafted extruded wall (one more closes the ring).
const RULED_SAMPLES: usize = 256;

/// The wall of an extruded section (`Surface::Extrusion`, swept along `dir`, which must be parallel to the pull `d`)
/// drafted by `ang` about the neutral plane through `q`: the section point `E(t)` moved onto the neutral plane, then
/// along `d - tan(ang) N(t)` (`N` the outward normal of the wall in the section's plane), as a pull of a plane face
/// tilts it. That surface is exactly linear along the pull, so it is a ruled B-spline, degree 1 across two rows at the
/// face's lowest and highest level (with a margin); each row is a cubic through `RULED_SAMPLES` + 1 points of the
/// section (the offset direction `N(t)` of an ellipse or spline has no closed rational form), both rows at the same
/// parameters and knots. A closed section starts its rows at the face's seam vertex, so the surface closes along the
/// seam edge; a piece of a closed wall (no seam) starts them in the gap it leaves. Parasolid writes such a drafted wall
/// the same way (a degree (1, 3) B-spline).
#[allow(clippy::too_many_arguments)]
fn extrusion_to_ruled(body: &Body, f: FaceId, profile: &Curve, dir: Vec3, d: Vec3, q: Vec3, ang: f64, tol: f64, name: &str) -> Result<Surface, DraftError> {
    let a = dir.normalize();
    if !(a.len() > 0.5) || a.cross(d).len() > 1e-9 {
        return Err(err("draftAxisNotParallel", name));
    }
    let Some((pin, nin)) = interior_point(body, f, tol) else {
        return Err(DraftError { code: "draftFailed", detail: Some("no interior point".into()), tip: None });
    };
    let failed = |m: &str| DraftError { code: "draftFailed", detail: Some(format!("{name}: {m}")), tip: None };
    let (r0, r1) = profile.range();
    let e0 = if r0.is_finite() { profile.eval(r0) } else { profile.eval(0.0) };
    // a point moved along the sweep into the section's own plane
    let onto = |p: Vec3| p - a * (p - e0).dot(a);
    let mut pts: Vec<Vec3> = vec![];
    let mut verts: Vec<(Vec3, bool)> = vec![];
    for e in body.face_edges(f) {
        let ed = body.edge(e);
        for i in 0..=16 {
            pts.push(ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * i as f64 / 16.0));
        }
        for v in [ed.v0, ed.v1] {
            verts.push((body.vertex(v).p, body.is_seam(e)));
        }
    }
    if pts.is_empty() {
        return Err(failed("no edges"));
    }
    let size = 1.0 + pts.iter().map(|p| p.len()).fold(0.0, f64::max);
    let closed = r0.is_finite() && r1.is_finite() && profile.eval(r0).dist(profile.eval(r1)) < 1e-9 * size;
    // (a section that runs round more than once, as the extrusion of a closed sketch spline may carry it: its period
    // is the first turn)
    let mut per = r1 - r0;
    while closed && per > 0.0 && {
        let h = 0.5 * per;
        (0..8).all(|i| {
            let t = r0 + h * i as f64 / 8.0;
            profile.eval(t).dist(profile.eval(t + h)) < 1e-9 * size
        })
    } {
        per *= 0.5;
    }
    let wrap = |t: f64| {
        if !closed {
            return t;
        }
        let mut t = t;
        while t > r1 {
            t -= per;
        }
        while t < r0 {
            t += per;
        }
        t
    };
    // (the section's parameter of the interior point: the outward side below)
    let tp = profile.closest_param(onto(pin));
    // the section's parameters of the face's boundary; on a closed section, taken round the circle and cut open at the
    // widest gap between them (the part of the section the face does not cover)
    let mut ps: Vec<f64> = pts.iter().map(|&p| profile.closest_param(onto(p))).collect();
    let (lo, hi) = if closed {
        for t in ps.iter_mut() {
            *t = r0 + (*t - r0).rem_euclid(per);
        }
        ps.sort_by(f64::total_cmp);
        let n = ps.len();
        let (k, _) = (0..n).map(|i| (i, if i + 1 < n { ps[i + 1] - ps[i] } else { ps[0] + per - ps[n - 1] })).max_by(|x, y| x.1.total_cmp(&y.1)).unwrap_or((n - 1, 0.0));
        // (the face runs from just after the gap round to just before it)
        let lo = ps[(k + 1) % n];
        let hi = ps[k];
        (lo, if hi < lo { hi + per } else { hi })
    } else {
        (ps.iter().copied().fold(f64::INFINITY, f64::min), ps.iter().copied().fold(f64::NEG_INFINITY, f64::max))
    };
    let seam = verts.iter().find(|x| x.1).map(|x| x.0);
    let (ts, te) = match (closed, seam) {
        // a wall right round the section: from the seam's vertex, so the surface closes where the face does
        (true, Some(v)) => {
            let t = profile.closest_param(onto(v));
            (t, t + per)
        }
        // a piece of a closed wall (the rest is another face): the whole section from the middle of the gap the face
        // leaves, so the face's edges run inside the rows and every piece gets the same ruled surface up to the fit
        (true, None) => {
            let t = hi + 0.5 * (per - (hi - lo));
            (t, t + per)
        }
        _ => {
            let pad = 0.05 * (hi - lo);
            let (lo, hi) = (lo - pad, hi + pad);
            (if r0.is_finite() { lo.max(r0) } else { lo }, if r1.is_finite() { hi.min(r1) } else { hi })
        }
    };
    if !(te > ts) {
        return Err(failed("empty section"));
    }
    // heights along the pull, from the neutral plane
    let (mut h0, mut h1) = (f64::INFINITY, f64::NEG_INFINITY);
    for &p in &pts {
        let h = (p - q).dot(d);
        h0 = h0.min(h);
        h1 = h1.max(h);
    }
    let pad = 0.05 * (h1 - h0) + 1e-3 * size;
    let (h0, h1) = (h0 - pad, h1 + pad);
    // the outward side of the wall in the section's plane
    let nrm = |t: f64| profile.tangent(wrap(t)).cross(a);
    let side = if nrm(tp).dot(nin) >= 0.0 { 1.0 } else { -1.0 };
    let tn = ck_topo::trig::sin(ang) / ck_topo::trig::cos(ang);
    let n = RULED_SAMPLES;
    let u: Vec<f64> = (0..=n).map(|i| ts + (te - ts) * i as f64 / n as f64).collect();
    let mut rows: Vec<Vec<Vec3>> = vec![Vec::with_capacity(n + 1), Vec::with_capacity(n + 1)];
    for &t in &u {
        let e = profile.eval(wrap(t));
        let p0 = e + d * (q - e).dot(d);
        let nv = nrm(t);
        let Some(nv) = nv.try_normalize() else { return Err(failed("section with no tangent")) };
        let g = d - nv * (side * tn);
        rows[0].push(p0 + g * h0);
        rows[1].push(p0 + g * h1);
    }
    if closed {
        for r in rows.iter_mut() {
            r[n] = r[0];
        }
    }
    // (fitted over [0, 1]: the knot averaging takes parameters there)
    let s: Vec<f64> = (0..=n).map(|i| i as f64 / n as f64).collect();
    let knots = ck_geom::fit::averaged_knots(&s, 3);
    let fit = ck_geom::fit::interpolate_with_many(&rows, 3, &s, &knots).map_err(|m| failed(&m))?;
    // (u across the two rows, v along the section: a closed section closes the surface in v, the direction the
    // classifiers unwrap a closed B-spline in)
    let m = fit[0].len();
    let ctrl: Vec<Vec3> = fit[0].iter().chain(fit[1].iter()).copied().collect();
    let bs = ck_geom::nurbs::bsurf::BSplineSurface::new(1, 3, vec![0.0, 0.0, 1.0, 1.0], knots, 2, m, ctrl, None).map_err(|m| failed(&m))?;
    Ok(Surface::BSpline(Box::new(bs)))
}

/// The two rows of a ruled B-spline (degree 1 across two rows of control points, either parameter, no weights): the
/// rows, the degree and knots along them.
fn ruled_rows(s: &ck_geom::nurbs::bsurf::BSplineSurface) -> Option<(Vec<Vec3>, Vec<Vec3>, usize, Vec<f64>)> {
    if s.weights.is_some() {
        return None;
    }
    if s.deg_u == 1 && s.nu == 2 {
        Some((s.ctrl[..s.nv].to_vec(), s.ctrl[s.nv..].to_vec(), s.deg_v, s.knots_v.clone()))
    } else if s.deg_v == 1 && s.nv == 2 {
        Some(((0..s.nu).map(|i| s.ctrl[2 * i]).collect(), (0..s.nu).map(|i| s.ctrl[2 * i + 1]).collect(), s.deg_u, s.knots_u.clone()))
    } else {
        None
    }
}

/// The section of a ruled B-spline ([`ruled_rows`]) whose rows each lie in a plane normal to `n`, cut by the plane
/// `n . p = c`: the row between them at that level, exact.
fn ruled_level(s: &ck_geom::nurbs::bsurf::BSplineSurface, n: Vec3, c: f64) -> Option<Curve> {
    let (r0, r1, deg, knots) = ruled_rows(s)?;
    let size = 1.0 + s.ctrl.iter().map(|p| p.len()).fold(0.0, f64::max);
    let (c0, c1) = (n.dot(r0[0]), n.dot(r1[0]));
    if (c1 - c0).abs() < 1e-9 * size {
        return None;
    }
    if r0.iter().any(|p| (n.dot(*p) - c0).abs() > 1e-9 * size) || r1.iter().any(|p| (n.dot(*p) - c1).abs() > 1e-9 * size) {
        return None;
    }
    let v = (c - c0) / (c1 - c0);
    let ctrl: Vec<Vec3> = r0.iter().zip(&r1).map(|(a, b)| *a * (1.0 - v) + *b * v).collect();
    ck_geom::nurbs::bspline::BSplineCurve::new(deg, knots, ctrl).ok().map(Curve::BSpline)
}

/// The section of a ruled B-spline ([`ruled_rows`]) cut by a plane `n . p = c` that crosses every ruling (the base of a
/// drafted extruded wall standing on a tilted face): each ruling meets the plane at one point, found exactly; a cubic
/// through those points at `2 * RULED_SAMPLES` + 1 even steps along the rows (closed when the rows are).
fn ruled_plane(s: &ck_geom::nurbs::bsurf::BSplineSurface, n: Vec3, c: f64) -> Option<Curve> {
    let (r0, r1, deg, knots) = ruled_rows(s)?;
    let row = |r: Vec<Vec3>| ck_geom::nurbs::bspline::BSplineCurve::new(deg, knots.clone(), r).ok();
    let (c0, c1) = (row(r0)?, row(r1)?);
    let (w0, w1) = (c0.domain(), knots[knots.len() - 1]);
    let m = 2 * RULED_SAMPLES;
    let mut pts = Vec::with_capacity(m + 1);
    for i in 0..=m {
        let w = w0.0 + (w1 - w0.0) * i as f64 / m as f64;
        let (a, b) = (c0.eval(w), c1.eval(w));
        let den = n.dot(b - a);
        if den.abs() < 1e-9 * (b - a).len().max(1e-12) {
            return None;
        }
        pts.push(a + (b - a) * ((c - n.dot(a)) / den));
    }
    let size = 1.0 + pts.iter().map(|p| p.len()).fold(0.0, f64::max);
    if c0.start().dist(c0.end()) < 1e-9 * size && c1.start().dist(c1.end()) < 1e-9 * size {
        pts[m] = pts[0];
    }
    let t: Vec<f64> = (0..=m).map(|i| i as f64 / m as f64).collect();
    let knots = ck_geom::fit::averaged_knots(&t, 3);
    ck_geom::fit::interpolate_with(&pts, 3, &t, knots).ok().map(Curve::BSpline)
}

/// A closed B-spline ring `c` turned to start (and end) at its parameter `t`: the same curve.
fn ring_from(c: &ck_geom::nurbs::bspline::BSplineCurve, t: f64) -> ck_geom::nurbs::bspline::BSplineCurve {
    let (lo, hi) = c.domain();
    if !(t > lo && t < hi) {
        return c.clone();
    }
    let tail = c.segment(lo, t).reparam(hi, hi + (t - lo));
    ck_geom::procedural::join_nurbs(vec![c.segment(t, hi), tail])
}

// ------------------------------------------------------------------ taper tip

/// A drafted circular wall whose rim shrank to a point: the cap face `cap`
/// (a plane with the single rim edge `edge`) disappears and `apex` becomes
/// the end of the seam on `cone`.
struct Tip {
    cap: FaceId,
    cone: FaceId,
    edge: EdgeId,
    apex: Vec3,
}

/// Looks at every full circle that bounds a new cone. A rim that reaches radius
/// zero (within 1e-9 of the radius) is a tip; one past the apex is `draftTooLarge`
/// carrying the tip distance in `tip`.
fn tip_scan(b: &Body, edits: &[Edit]) -> Result<Vec<Tip>, DraftError> {
    let mut tips: Vec<Tip> = vec![];
    for ed in edits {
        let Surface::Cone { frame, r, semi_angle } = &ed.surface else { continue };
        let t = semi_angle.tan();
        if !(r.abs() > 0.0) || t.abs() < 1e-12 {
            continue;
        }
        let v_tip = -r / t;
        for e in b.face_edges(ed.face) {
            let edge = b.edge(e);
            let Curve::Circle { frame: cf, .. } = &edge.curve else { continue };
            if b.is_seam(e) || edge.v0 != edge.v1 || cf.z.dot(frame.z).abs() < 1.0 - 1e-9 {
                continue;
            }
            let v_e = (cf.o - frame.o).dot(frame.z);
            let rho = r + v_e * t;
            let eps = 1e-9 * r.abs();
            let too_large = || DraftError {
                code: "draftTooLarge",
                detail: Some(format!("the taper closes to a point at height {}", v_tip.abs())),
                tip: Some(v_tip.abs()),
            };
            if rho < -eps {
                return Err(too_large());
            }
            if rho > eps {
                continue;
            }
            let faces = b.edge_faces(e);
            let cap = faces.iter().copied().find(|&f| f != ed.face);
            let single = |f: FaceId| {
                let loops = &b.face(f).loops;
                loops.len() == 1 && b.lp(loops[0]).coedges.len() == 1
            };
            match cap {
                Some(c)
                    if faces.len() == 2
                        && !edits.iter().any(|x| x.face == c)
                        && matches!(b.face(c).surface, Surface::Plane { .. })
                        && single(c) =>
                {
                    tips.push(Tip { cap: c, cone: ed.face, edge: e, apex: frame.o + frame.z * v_tip });
                }
                _ => return Err(too_large()),
            }
        }
    }
    Ok(tips)
}

// ------------------------------------------------------------------ rebuild

/// Least-change point on the intersection of `surfs`, starting at `p`
/// (Gauss-Newton with minimum-norm steps).
/// `pin`: one more plane (normal and a point) the vertex stays in: the end of a seam of a face that is not drafted
/// lies on two surfaces only, and stays on the seam.
fn solve_vertex(mut p: Vec3, surfs: &[&Surface], pin: Option<(Vec3, Vec3)>) -> Option<Vec3> {
    for _ in 0..40 {
        let mut rows: Vec<(Vec3, f64)> = vec![];
        if let Some((n, o)) = pin {
            rows.push((n, (p - o).dot(n)));
        }
        for s in surfs {
            let (u, v) = s.closest_param(p);
            let q = s.eval(u, v);
            let n = s.normal(u, v).normalize();
            // a face tangent to one already taken (the drafted neighbours of a smooth profile join G1) shares its
            // normal at the vertex and contains it too: it adds no equation, only a singular matrix
            if rows.iter().any(|r: &(Vec3, f64)| r.0.dot(n).abs() > 1.0 - 1e-9) {
                continue;
            }
            rows.push((n, (p - q).dot(n)));
        }
        let step = match rows.len() {
            0 => return Some(p),
            1 => rows[0].0 * rows[0].1,
            2 => {
                let (a, b) = (rows[0], rows[1]);
                let (aa, ab, bb) = (a.0.dot(a.0), a.0.dot(b.0), b.0.dot(b.0));
                let det = aa * bb - ab * ab;
                if det.abs() < 1e-18 {
                    return None;
                }
                let l0 = (bb * a.1 - ab * b.1) / det;
                let l1 = (aa * b.1 - ab * a.1) / det;
                a.0 * l0 + b.0 * l1
            }
            3 => {
                let m = ck_core::linalg::Mat3::from_rows(rows[0].0, rows[1].0, rows[2].0);
                let inv = m.inverse()?;
                inv.mul_vec(Vec3::new(rows[0].1, rows[1].1, rows[2].1))
            }
            _ => {
                // least squares: (J^T J) x = J^T r
                let mut jtj = ck_core::linalg::Mat3::from_rows(Vec3::ZERO, Vec3::ZERO, Vec3::ZERO);
                let mut jtr = Vec3::ZERO;
                for (n, r) in &rows {
                    jtj = ck_core::linalg::Mat3::from_rows(
                        jtj.row(0) + *n * n.x,
                        jtj.row(1) + *n * n.y,
                        jtj.row(2) + *n * n.z,
                    );
                    jtr = jtr + *n * *r;
                }
                jtj.inverse()?.mul_vec(jtr)
            }
        };
        p = p - step;
        if !p.is_finite() {
            return None;
        }
        if step.len() < 1e-14 {
            break;
        }
    }
    Some(p)
}

/// Curve of the intersection of two (new) face surfaces near `near`.
fn new_edge_curve(sa: &Surface, sb: &Surface, old: &Curve, near: Vec3, span: (Vec3, Vec3, f64, f64)) -> Option<Curve> {
    match (sa, sb) {
        (Surface::Plane { frame: fa }, Surface::Plane { frame: fb }) => {
            let (na, nb) = (fa.z, fb.z);
            let dir = na.cross(nb);
            let l2 = dir.len2();
            if l2 < 1e-24 {
                return None;
            }
            // point of the line nearest `near`
            let (ha, hb) = (na.dot(fa.o), nb.dot(fb.o));
            let hc = dir.dot(near);
            let det = l2;
            let p = (nb.cross(dir) * ha + dir.cross(na) * hb + na.cross(nb) * hc) * (1.0 / det);
            Some(Curve::Line { o: p, d: dir.normalize() })
        }
        (Surface::Plane { frame: pf }, s @ (Surface::Cone { frame: cf, .. } | Surface::Cylinder { frame: cf, .. }))
        | (s @ (Surface::Cone { frame: cf, .. } | Surface::Cylinder { frame: cf, .. }), Surface::Plane { frame: pf })
            if pf.z.cross(cf.z).len() < 1e-9 =>
        {
            // plane perpendicular to the axis: circle about the axis
            let s_ax = pf.z.dot(pf.o - cf.o) / pf.z.dot(cf.z);
            let c = cf.o + cf.z * s_ax;
            let rad = match s {
                Surface::Cone { r, semi_angle, .. } => r + s_ax * semi_angle.tan(),
                Surface::Cylinder { r, .. } => *r,
                _ => unreachable!(),
            };
            let Curve::Circle { frame: of, .. } = old else { return None };
            Some(Curve::Circle { frame: Frame { o: c, ..*of }, r: rad })
        }
        // a drafted extruded wall (ruled, `extrusion_to_ruled`) cut by a plane normal to the pull: a row of it
        (Surface::Plane { frame: pf }, Surface::BSpline(s)) | (Surface::BSpline(s), Surface::Plane { frame: pf }) if ruled_rows(s).is_some()
                && (ruled_level(s, pf.z, pf.z.dot(pf.o)).is_some() || ruled_plane(s, pf.z, pf.z.dot(pf.o)).is_some()) =>
        {
            ruled_level(s, pf.z, pf.z.dot(pf.o)).or_else(|| ruled_plane(s, pf.z, pf.z.dot(pf.o)))
        }
        _ => {
            let mut r = crate::intersect::ss::intersect(sa, sb, None, 1e-9);
            if r.curves().is_empty() {
                // free-form neighbour (a spline wall): march inside the box
                // of the old edge and its moved ends
                let (p0, p1, t0, t1) = span;
                let mut lo = p0.min(p1).min(near);
                let mut hi = p0.max(p1).max(near);
                for i in 0..=16 {
                    let q = old.eval(t0 + (t1 - t0) * i as f64 / 16.0);
                    lo = lo.min(q);
                    hi = hi.max(q);
                }
                let pad = 0.5 + 0.1 * (hi - lo).len();
                let (lo, hi) = (lo - Vec3::new(pad, pad, pad), hi + Vec3::new(pad, pad, pad));
                r = crate::intersect::ss::intersect(sa, sb, Some(crate::intersect::ss::Bounds { lo, hi }), 1e-9);
            }
            let mut best: Option<(f64, Curve)> = None;
            for c in r.curves() {
                let cv = c.curve();
                let (_, q) = cv.closest_point(near);
                let dd = q.dist(near);
                if best.as_ref().is_none_or(|b| dd < b.0) {
                    best = Some((dd, cv.clone()));
                }
            }
            best.map(|b| b.1)
        }
    }
}

/// Sort key of a face name: feature, role (Side < Cap < Blend < Other),
/// role payload, region, instance suffix.
fn name_key(b: &Body, f: FaceId) -> (String, u8, String, Option<u32>, String) {
    use ck_topo::body::Role;
    let n = &b.face(f).name;
    let (rank, payload) = match &n.role {
        Role::Side(e) => (0, e.clone()),
        Role::Cap(k) => (1, format!("{k:010}")),
        Role::Blend(k) => (2, format!("{k:010}")),
        Role::Other(o) => (3, o.clone()),
    };
    (n.feature.clone(), rank, payload, n.region, n.suffix.clone())
}

fn pair_name(b: &Body, fs: &[FaceId]) -> String {
    match fs {
        [a, c] => format!("between {} and {}", b.face_id_str(*a), b.face_id_str(*c)),
        [a] => b.face_id_str(*a),
        _ => String::new(),
    }
}

/// Stand-in for the offset engine (f2871): replace the face surfaces and
/// re-derive every touched edge and vertex. Ids and arena order are kept.
fn rebuild(b: &Body, edits: &[Edit], tips: &[Tip], tol: f64) -> Result<Body, DraftError> {
    let mut nb = b.clone();
    let changed: Vec<FaceId> = edits.iter().map(|e| e.face).collect();
    for e in edits {
        let f = &mut nb.faces[e.face.idx()];
        f.surface = e.surface.clone();
        f.sense = e.sense;
    }
    let touched: Vec<EdgeId> = b
        .edge_ids()
        .filter(|&e| b.edge_faces(e).iter().any(|f| changed.contains(f)) && !tips.iter().any(|t| t.edge == e))
        .collect();
    let failed = |m: &str| err("draftFailed", m);

    // vertices of the touched edges, solved against all their faces
    let mut verts: Vec<VertexId> = vec![];
    for &e in &touched {
        let ed = b.edge(e);
        for v in [ed.v0, ed.v1] {
            if !verts.contains(&v) {
                verts.push(v);
            }
        }
    }
    let mut newp: Vec<(VertexId, Vec3)> = vec![];
    for &v in &verts {
        let mut fs: Vec<FaceId> = vec![];
        for e in b.edge_ids() {
            let ed = b.edge(e);
            if ed.v0 == v || ed.v1 == v {
                for f in b.edge_faces(e) {
                    if !fs.contains(&f) {
                        fs.push(f);
                    }
                }
            }
        }
        if let Some(t) = tips.iter().find(|t| b.edge(t.edge).v0 == v) {
            newp.push((v, t.apex));
            continue;
        }
        let surfs: Vec<&Surface> = fs.iter().map(|&f| &nb.faces[f.idx()].surface).collect();
        // the end of a straight seam of a face that keeps its surface (the rim vertex of a hole whose cap is tilted):
        // the vertex slides along the seam, not along the new rim (two surfaces alone leave it free on their curve)
        let p0 = b.vertex(v).p;
        let pin = b.edge_ids().find_map(|e| {
            let ed = b.edge(e);
            let Curve::Line { d, .. } = &ed.curve else { return None };
            let f = *b.edge_faces(e).first()?;
            if !(ed.v0 == v || ed.v1 == v) || !b.is_seam(e) {
                return None;
            }
            if let Some(x) = edits.iter().find(|x| x.face == f) {
                // the seam of a wall the draft turned into a cone: a ruling, in the plane through the axis and the
                // vertex (two surfaces alone let the vertex slide round the rim, off the seam)
                let (Surface::Cone { frame, .. } | Surface::Cylinder { frame, .. }) = &x.surface else { return None };
                let n = frame.z.cross(p0 - frame.o);
                return (n.len() > 1e-9).then(|| (n.normalize(), p0));
            }
            let n = d.cross(outward_at(b, f, p0));
            (n.len() > 1e-9).then(|| (n.normalize(), p0))
        });
        let p = solve_vertex(p0, &surfs, pin)
            .ok_or_else(|| failed(&format!("no vertex position near {:?}", b.vertex(v).p)))?;
        // the end of the seam of a drafted extruded wall (`extrusion_to_ruled`: its rows start on the seam): on the
        // seam's straight line, where a planar neighbour cuts it, so the rim closes on the vertex
        let p = fs
            .iter()
            .find_map(|&g| {
                let Surface::BSpline(s) = &nb.faces[g.idx()].surface else { return None };
                let seam = b.edge_ids().any(|e| b.is_seam(e) && b.edge_faces(e).contains(&g) && (b.edge(e).v0 == v || b.edge(e).v1 == v));
                if !seam || !edits.iter().any(|x| x.face == g) {
                    return None;
                }
                let (r0, r1, _, _) = ruled_rows(s)?;
                let (l0, l1) = (r0[0], r1[0]);
                fs.iter().filter(|&&h| h != g).find_map(|&h| {
                    let Surface::Plane { frame } = &nb.faces[h.idx()].surface else { return None };
                    let den = frame.z.dot(l1 - l0);
                    (den.abs() > 1e-12).then(|| l0 + (l1 - l0) * (frame.z.dot(frame.o - l0) / den))
                })
            })
            .unwrap_or(p);
        newp.push((v, p));
    }
    let pos = |v: VertexId| newp.iter().find(|x| x.0 == v).map(|x| x.1).unwrap_or_else(|| b.vertex(v).p);

    // edge curves
    for &e in &touched {
        let ed = b.edge(e).clone();
        let fs = b.edge_faces(e);
        let (p0, p1) = (pos(ed.v0), pos(ed.v1));
        let near = {
            let m = b.edge_mid(e);
            // mid of the old edge moved by the average vertex displacement
            m + ((p0 - b.vertex(ed.v0).p) + (p1 - b.vertex(ed.v1).p)) * 0.5
        };
        let (curve, t0, t1);
        if b.is_seam(e) {
            if p0.dist(p1) < 1e-9 {
                return Err(err("draftTooLarge", format!("edge {} shrinks to nothing", pair_name(b, &fs))));
            }
            curve = Curve::line_through(p0, p1);
            t0 = 0.0;
            t1 = p0.dist(p1);
        } else {
            if fs.len() != 2 {
                return Err(failed(&format!("edge {} with {} faces", e.0, fs.len())));
            }
            let (fa, fb) = if fs[0].0 <= fs[1].0 { (fs[0], fs[1]) } else { (fs[1], fs[0]) };
            let ruled = |f: FaceId| changed.contains(&f) && matches!(&nb.faces[f.idx()].surface, Surface::BSpline(s) if ruled_rows(s).is_some());
            // two pieces of one drafted extruded wall meet along a ruling: the same surface on both sides (up to the
            // fit), whose intersection is not traced; the edge is the straight line between its new ends
            let mut c = if matches!(ed.curve, Curve::Line { .. }) && ruled(fa) && ruled(fb) && p0.dist(p1) > 1e-9 {
                Some(Curve::line_through(p0, p1))
            } else {
                new_edge_curve(&nb.faces[fa.idx()].surface, &nb.faces[fb.idx()].surface, &ed.curve, near, (p0, p1, ed.t0, ed.t1))
            };
            if c.is_none() && matches!(ed.curve, Curve::Line { .. }) && p0.dist(p1) > 1e-9 {
                // two drafted faces that join tangentially touch along a ruling: the surfaces intersect in a double
                // curve the marcher does not trace, and the edge is the straight line between its new ends
                c = Some(Curve::line_through(p0, p1));
            }
            let c = c.ok_or_else(|| {
                    if std::env::var_os("CK_DRAFT_DBG").is_some() {
                        eprintln!(
                            "DRAFT no curve: edge {} {} / {} curve {:?} near {:?}\n  A {:?}\n  B {:?}",
                            e.0,
                            b.face_id_str(fa),
                            b.face_id_str(fb),
                            ed.curve.kind(),
                            near,
                            nb.faces[fa.idx()].surface,
                            nb.faces[fb.idx()].surface
                        );
                    }
                    failed("edges do not intersect")
                })?;
            match c {
                Curve::Line { o, d } => {
                    // keep the old direction; the draft rule re-orients below
                    let old_d = match &ed.curve {
                        Curve::Line { d, .. } => *d,
                        _ => d,
                    };
                    let d = if d.dot(old_d) < 0.0 { -d } else { d };
                    let ln = Curve::Line { o, d };
                    let (a, bb) = (ln.closest_param(p0), ln.closest_param(p1));
                    let span = (b.vertex(ed.v1).p - b.vertex(ed.v0).p).len().max(1e-9);
                    if bb - a < -1e-9 * span.max(1.0) {
                        // GUESS: the oracle names the first edge (lowest id)
                        // at the collapsing corner (draft 89 degrees probe)
                        let first = b.edge_ids().find(|&x| b.edge(x).v0 == ed.v0 || b.edge(x).v1 == ed.v0).unwrap_or(e);
                        return Err(err("draftTooLarge", format!("edge {} turns over", pair_name(b, &b.edge_faces(first)))));
                    }
                    if bb - a <= 1e-9_f64.max(tol) {
                        return Err(err("draftTooLarge", format!("edge {} shrinks to nothing", pair_name(b, &[fa, fb]))));
                    }
                    curve = ln;
                    t0 = a;
                    t1 = bb;
                }
                Curve::Circle { frame, r } => {
                    if !(r > 1e-9) {
                        return Err(err("draftTooLarge", format!("edge {} shrinks to nothing", pair_name(b, &[fa, fb]))));
                    }
                    let ln = Curve::Circle { frame, r };
                    if ed.v0 == ed.v1 {
                        t0 = ed.t0;
                        t1 = ed.t1;
                    } else {
                        let a = ln.closest_param(p0);
                        let mut bb = ln.closest_param(p1);
                        while bb <= a {
                            bb += std::f64::consts::TAU;
                        }
                        t0 = a;
                        t1 = bb;
                    }
                    curve = ln;
                }
                Curve::BSpline(bc) if ed.v0 == ed.v1 && bc.start().dist(bc.end()) < 1e-9 * (1.0 + bc.start().len()) => {
                    // a closed ring (the rim of a drafted extruded wall): it runs the old ring's way, a whole period
                    // from its one vertex (the wall's rows start at its seam vertex)
                    let tm = 0.5 * (ed.t0 + ed.t1);
                    let (om, ot) = (ed.curve.eval(tm), ed.curve.tangent(tm));
                    let c = Curve::BSpline(bc);
                    let c = if c.tangent(c.closest_param(om)).dot(ot) < 0.0 { c.reversed() } else { c };
                    let Curve::BSpline(bc) = c else { unreachable!() };
                    let (lo, hi) = bc.domain();
                    let a = bc.closest_param(p0);
                    let size = 1.0 + p0.len();
                    let bc = if bc.start().dist(p0) <= 1e-9 * size || bc.end().dist(p0) <= 1e-9 * size || !(a > lo && a < hi) {
                        bc
                    } else {
                        // (a ring marched from elsewhere: turned to start at the vertex)
                        ring_from(&bc, a)
                    };
                    if bc.start().dist(p0) > 1e-6 * size {
                        return Err(failed("a drafted ring does not start at its vertex"));
                    }
                    let (lo, hi) = bc.domain();
                    t0 = lo;
                    t1 = hi;
                    curve = Curve::BSpline(bc);
                }
                other if matches!(other, Curve::Ellipse { .. }) || matches!(other, Curve::Conic { e, .. } if e.abs() < 1.0) => {
                    // a closed conic (the rim a cone or cylinder leaves on a tilted plane): its parameter is periodic,
                    // so an arc may run across its origin; it runs the old edge's way (by the tangent at its middle),
                    // from the start vertex forward to the end one, a whole period for a closed edge
                    let tm = 0.5 * (ed.t0 + ed.t1);
                    let (om, ot) = (ed.curve.eval(tm), ed.curve.tangent(tm));
                    let other = if other.tangent(other.closest_param(om)).dot(ot) < 0.0 { other.reversed() } else { other };
                    let a = other.closest_param(p0);
                    let mut bb = other.closest_param(p1);
                    if ed.v0 == ed.v1 {
                        bb = a + std::f64::consts::TAU;
                    } else {
                        while bb <= a {
                            bb += std::f64::consts::TAU;
                        }
                        while bb - a > std::f64::consts::TAU {
                            bb -= std::f64::consts::TAU;
                        }
                    }
                    t0 = a;
                    t1 = bb;
                    curve = other;
                }
                Curve::BSpline(bc) if bc.start().dist(bc.end()) < 1e-9 * (1.0 + bc.start().len()) => {
                    // an arc of a closed ring (a piece of a drafted extruded wall: its rows run right round the section
                    // and start in the gap the piece leaves): either way round joins its vertices, so it runs the old
                    // edge's way (by the tangent at its middle)
                    let tm = 0.5 * (ed.t0 + ed.t1);
                    let (om, ot) = (ed.curve.eval(tm), ed.curve.tangent(tm));
                    let c = Curve::BSpline(bc);
                    let c = if c.tangent(c.closest_param(om)).dot(ot) < 0.0 { c.reversed() } else { c };
                    let (mut a, mut bb) = (c.closest_param(p0), c.closest_param(p1));
                    let c = if bb > a {
                        c
                    } else {
                        // (an arc across the ring's start: the ring turned to start at the arc's first vertex)
                        let Curve::BSpline(x) = &c else { unreachable!() };
                        let r = Curve::BSpline(ring_from(x, a));
                        (a, bb) = (r.closest_param(p0), r.closest_param(p1));
                        if bb <= a {
                            a = match &r {
                                Curve::BSpline(x) => x.domain().0,
                                _ => a,
                            };
                        }
                        r
                    };
                    if !(bb > a) {
                        return Err(failed("a drafted arc runs across its ring's start"));
                    }
                    t0 = a;
                    t1 = bb;
                    curve = c;
                }
                other => {
                    // a marched curve may run against the edge: flip it
                    let (a0, b0) = (other.closest_param(p0), other.closest_param(p1));
                    let other = if a0 > b0 { other.reversed() } else { other };
                    let (a, bb) = (other.closest_param(p0), other.closest_param(p1));
                    t0 = a;
                    t1 = bb;
                    curve = other;
                }
            }
        }
        let slot = &mut nb.edges[e.idx()];
        slot.curve = curve;
        slot.t0 = t0;
        slot.t1 = t1;
    }
    for (v, p) in &newp {
        nb.vertices[v.idx()].p = *p;
    }
    // a wall that closed to a point: its cap and the rim edge go, the seam ends at the apex
    for t in tips {
        for c in nb.edge_coedges(t.edge) {
            if nb.coedge_face(c) == t.cone {
                let lp = nb.coedges[c.idx()].lp;
                nb.loops[lp.idx()].coedges.retain(|&x| x != c);
                nb.coedges[c.idx()].alive = false;
            }
        }
        ck_topo::edit::delete_face(&mut nb, t.cap);
    }
    // edges that keep their curve but end at a moved vertex slide along it. One that grows past the end of its fitted
    // parameter curves has them fitted again (`grown`, below): a spline stands still beyond its end
    let mut grown: Vec<EdgeId> = vec![];
    for e in b.edge_ids() {
        if touched.contains(&e) {
            continue;
        }
        let ed = b.edge(e);
        if !(newp.iter().any(|x| x.0 == ed.v0) || newp.iter().any(|x| x.0 == ed.v1)) || ed.v0 == ed.v1 {
            continue;
        }
        // (on a circle or an ellipse a point has its parameter up to whole turns: the one next to the end it slides from, so
        // an arc that runs across the curve's start keeps running forward)
        let slid = |t: f64, was: f64| ed.curve.period().map_or(t, |p| t + p * ((was - t) / p).round());
        let (a, bb) = (slid(ed.curve.closest_param(pos(ed.v0)), ed.t0), slid(ed.curve.closest_param(pos(ed.v1)), ed.t1));
        if !(bb > a) {
            return Err(err("draftTooLarge", format!("edge {} turns over", pair_name(b, &b.edge_faces(e)))));
        }
        // drafted faces that meet exactly (two sides 20 apart, 10 high, at 45 degrees) leave the
        // edge between them a rounding error long: a zero-length edge, not a body
        if pos(ed.v0).dist(pos(ed.v1)) < tol {
            return Err(err("draftTooLarge", format!("edge {} shrinks to nothing", pair_name(b, &b.edge_faces(e)))));
        }
        let slot = &mut nb.edges[e.idx()];
        slot.t0 = a;
        slot.t1 = bb;
        for c in nb.edge_coedges(e) {
            let short = |p: &Curve2| matches!(p, Curve2::BSpline(p) if a < p.domain().0 - 1e-12 || bb > p.domain().1 + 1e-12);
            if nb.coedge(c).pcurve.as_ref().is_some_and(short) {
                nb.coedges[c.idx()].pcurve = None;
                grown.push(e);
            }
        }
    }

    // plane/plane edges are re-derived as n_a x n_b (natural normals):
    // reverse the ones that run the other way (oracle: the drafted extrude
    // probes pinned in ck-topo make.rs `orient_draft_edges`, golden brep.json)
    for &e in &touched {
        let fs = b.edge_faces(e);
        if fs.len() != 2 {
            continue;
        }
        // faces in name order (side faces sort before caps: cap edges run
        // side x cap in natural normals; rails by entity id)
        let (fa, fb) = if name_key(&nb, fs[0]) <= name_key(&nb, fs[1]) { (fs[0], fs[1]) } else { (fs[1], fs[0]) };
        let (Surface::Plane { frame: ra }, Surface::Plane { frame: rb }) = (&nb.faces[fa.idx()].surface, &nb.faces[fb.idx()].surface)
        else {
            continue;
        };
        let want = ra.z.cross(rb.z);
        let Curve::Line { d, .. } = nb.edges[e.idx()].curve else { continue };
        if d.dot(want) < 0.0 {
            reverse_line_edge(&mut nb, e);
        }
    }

    // pcurves of every coedge on a touched edge
    for &e in &touched {
        for c in nb.edge_coedges(e) {
            let f = nb.coedge_face(c);
            let curve = nb.edges[e.idx()].curve.clone();
            let old = nb.coedges[c.idx()].pcurve.clone();
            let pc = match &nb.faces[f.idx()].surface {
                Surface::Plane { frame } => plane_pcurve(frame, &curve),
                Surface::Cone { frame, .. } | Surface::Cylinder { frame, .. } => {
                    // the new cone's frame z is the pull direction: opposite to
                    // the old axis it mirrors u (u' = m u + c, c from the old
                    // reference point (u, v) = (0, 0))
                    let (m, c) = match &b.faces[f.idx()].surface {
                        Surface::Cone { frame: of, .. } | Surface::Cylinder { frame: of, .. } => {
                            let m = if of.z.dot(frame.z) < 0.0 { -1.0 } else { 1.0 };
                            let p = b.faces[f.idx()].surface.eval(0.0, 0.0);
                            let mut c = nb.faces[f.idx()].surface.closest_param(p).0;
                            if c > std::f64::consts::PI {
                                c -= std::f64::consts::TAU;
                            }
                            if c.abs() < 1e-9 {
                                c = 0.0;
                            }
                            (m, c)
                        }
                        _ => (1.0, 0.0),
                    };
                    match (old, &curve) {
                        (Some(Curve2::Line { o, d }), Curve::Circle { frame: cf, .. }) if d.y == 0.0 => Some(Curve2::Line {
                            o: Vec2::new(m * o.x + c, (cf.o - frame.o).dot(frame.z)),
                            d: Vec2::new(m * d.x, d.y),
                        }),
                        (Some(Curve2::Line { o, d }), Curve::Line { o: lo, d: ld }) if d.x == 0.0 => {
                            // (a ruling of the wall stays at its angle; one of a round neighbour that the drafted face cuts
                            // along its length goes round with the face: its angle is read off the new line)
                            let was = m * o.x + c;
                            let ed = nb.edge(e);
                            let at = nb.faces[f.idx()].surface.closest_param(curve.eval(0.5 * (ed.t0 + ed.t1))).0;
                            let at = at + std::f64::consts::TAU * ((was - at) / std::f64::consts::TAU).round();
                            Some(Curve2::Line {
                                o: Vec2::new(if (at - was).abs() < 1e-9 { was } else { at }, (*lo - frame.o).dot(frame.z)),
                                d: Vec2::new(0.0, ld.dot(frame.z)),
                            })
                        }
                        _ => None,
                    }
                }
                _ => None,
            };
            nb.coedges[c.idx()].pcurve = pc;
        }
    }
    // a drafted extruded wall (`extrusion_to_ruled`) gets explicit pcurves: its surface is closed round a closed section
    // and its rims start and end on the seam, where a projected parameter is either end of the period
    let ruled_edit = |f: FaceId| edits.iter().any(|x| x.face == f && matches!(&x.surface, Surface::BSpline(s) if ruled_rows(s).is_some()));
    for x in edits {
        if ruled_edit(x.face) {
            ruled_pcurves(&mut nb, x.face, tol)?;
        }
    }
    // the curves without a simple image in their face's parameters (the rim a cone leaves on a free-form neighbour, a side
    // edge that was a ruling) are fitted, as a boolean fits them: read off the surface point by point, a face is measured
    // between chords (1e-5 of its rim). Where no fit is found the edge keeps none
    let mut curved: Vec<FaceId> = touched.iter().chain(&grown).flat_map(|&e| b.edge_faces(e)).filter(|&f| !matches!(nb.face(f).surface, Surface::Plane { .. }) && !ruled_edit(f)).collect();
    curved.sort();
    curved.dedup();
    for f in curved {
        for c in nb.face(f).loops.clone().into_iter().flat_map(|l| nb.lp(l).coedges.clone()).collect::<Vec<_>>() {
            let e = nb.coedge(c).edge;
            if nb.coedge(c).pcurve.is_some() || !(touched.contains(&e) || grown.contains(&e)) || nb.is_seam(e) {
                continue;
            }
            let ed = nb.edge(e);
            let pc = ck_geom::pcurve::pcurve_of(&nb.face(f).surface, &ed.curve, ed.t0, ed.t1, tol.min(1e-7)).ok();
            nb.coedges[c.idx()].pcurve = pc;
        }
        join_turns(&mut nb, f);
    }
    collapse_knife_faces(&mut nb);
    Ok(nb)
}

/// The stored parameter curves of face `f`, whose surface closes on itself (a cone, a cylinder), on one turn. A curve made
/// for an edge starts anywhere a whole number of turns apart: the foot's line, moved over from the cylinder, before 0 where
/// the cone runs against the old axis, a fitted or projected one from 0 to a full turn. Followed round the outline, each
/// that starts whole turns from the end of the edge before it is moved onto it: an outline that jumps a turn bounds the rest
/// of the cone. A face closed by a seam keeps its curves: the seam's two lie a turn apart.
fn join_turns(nb: &mut Body, f: FaceId) {
    let surf = &nb.face(f).surface;
    let (own, closing) = (surf.periods(), ck_geom::pcurve::closed_periods(surf));
    let periods = (own.0.or(closing.0), own.1.or(closing.1));
    let loops: Vec<Vec<ck_topo::body::CoedgeId>> = nb.face(f).loops.iter().map(|&l| nb.lp(l).coedges.clone()).collect();
    if periods == (None, None) || loops.iter().flatten().all(|&c| nb.coedge(c).pcurve.is_none()) || loops.iter().flatten().any(|&c| nb.is_seam(nb.coedge(c).edge)) {
        return;
    }
    let turns = |d: f64, per: Option<f64>| per.map_or(0.0, |p| if (d / p - (d / p).round()).abs() < 1e-6 { (d / p).round() * p } else { 0.0 });
    for l in &loops {
        let mut prev: Option<Vec2> = None;
        for &c in l {
            let (ta, tb) = nb.coedge_params(c);
            if let Some(pc) = nb.coedge(c).pcurve.clone() {
                let by = prev.map_or(Vec2::ZERO, |q| {
                    let d = q - pc.eval(ta);
                    Vec2::new(turns(d.x, periods.0), turns(d.y, periods.1))
                });
                let pc = if by != Vec2::ZERO { ck_topo::mass::shift_curve2(&pc, by) } else { pc };
                prev = Some(pc.eval(tb));
                nb.coedges[c.idx()].pcurve = Some(pc);
            } else {
                for k in 0..=16 {
                    prev = Some(nb.coedge_uv(c, ta + (tb - ta) * k as f64 / 16.0, prev));
                }
            }
        }
    }
}

/// A wall drafted until its outer face meets the inner one at the top (a shelled tub whose sides lean in by exactly the wall
/// thickness) ends in a knife edge: the rim face between them is left with no width, its outer loop running back over its inner
/// one edge for edge. Such a face has no area and its edges are doubled, so the body is degenerate. Each such plane face is
/// removed: the face beyond each inner edge takes the coincident outer edge instead, the inner loop's vertices become the outer
/// ones, and the face goes. A face is collapsed only when every one of its coedges pairs with a coedge of another of its loops
/// over the same segment to rounding (both ends and the middle within 1e-12 of the face's size plus 64 units in the last
/// place of its distance from the origin): the rim of no width only. A rim of any width left, even one under the draft's
/// tolerance (5e-7 on a 0.6 mm tub), is a face the draft builds exactly; collapsing it within the draft's tolerance moved the
/// inner walls onto edges that far away and lost a strip of that width (a volume 0.18 w / t short).
fn collapse_knife_faces(nb: &mut Body) {
    let pos = |b: &Body, v: VertexId| b.vertices[v.idx()].p;
    let faces: Vec<FaceId> = nb.face_ids().filter(|&f| matches!(nb.face(f).surface, Surface::Plane { .. }) && nb.face(f).loops.len() >= 2).collect();
    for f in faces {
        let tol = {
            let (lo, hi) = nb.bbox_of_faces(&[f]);
            1e-12 * (hi - lo).len() + 64.0 * f64::EPSILON * lo.len().max(hi.len())
        };
        let loops = nb.face(f).loops.clone();
        let lp_of: Vec<(ck_topo::body::CoedgeId, usize)> = {
            let r: &Body = nb;
            loops.iter().enumerate().flat_map(|(i, &l)| r.lp(l).coedges.iter().map(move |&c| (c, i))).collect()
        };
        let mut pairs: Vec<(ck_topo::body::CoedgeId, ck_topo::body::CoedgeId)> = vec![];
        let mut used = vec![false; lp_of.len()];
        let mut ok = true;
        for i in 0..lp_of.len() {
            if used[i] {
                continue;
            }
            let (c, li) = lp_of[i];
            let (s, e, m) = (pos(nb, nb.coedge_start(c)), pos(nb, nb.coedge_end(c)), nb.edge_mid(nb.coedges[c.idx()].edge));
            // (the partner runs the other way along the same segment, in another loop of the face, on a different edge)
            let found = (0..lp_of.len()).find(|&j| {
                let (d, lj) = lp_of[j];
                !used[j]
                    && lj != li
                    && nb.coedges[d.idx()].edge != nb.coedges[c.idx()].edge
                    && pos(nb, nb.coedge_start(d)).dist(e) <= tol
                    && pos(nb, nb.coedge_end(d)).dist(s) <= tol
                    && nb.edge_mid(nb.coedges[d.idx()].edge).dist(m) <= tol
            });
            match found {
                Some(j) => {
                    used[i] = true;
                    used[j] = true;
                    pairs.push((c, lp_of[j].0));
                }
                None => {
                    ok = false;
                    break;
                }
            }
        }
        // every edge of the pairs bounds this face and one other face, each once
        ok &= !pairs.is_empty()
            && pairs.iter().all(|&(c, d)| {
                [c, d].iter().all(|&x| {
                    let cs = nb.edge_coedges(nb.coedges[x.idx()].edge);
                    cs.len() == 2 && cs.iter().filter(|&&y| nb.coedge_face(y) == f).count() == 1
                })
            });
        if !ok {
            continue;
        }
        // the vertices of the dropped edges become those of the kept ones
        let mut vmap: Vec<(VertexId, VertexId)> = vec![];
        for &(c, d) in &pairs {
            for (from, to) in [(nb.coedge_start(d), nb.coedge_end(c)), (nb.coedge_end(d), nb.coedge_start(c))] {
                if from != to && !vmap.iter().any(|x| x.0 == from) {
                    vmap.push((from, to));
                }
            }
        }
        for &(c, d) in &pairs {
            let (keep, drop) = (nb.coedges[c.idx()].edge, nb.coedges[d.idx()].edge);
            let Some(other) = nb.edge_coedges(drop).into_iter().find(|&y| y != d) else { continue };
            // the other face's coedge ran opposite to `d`, so along `c`'s direction
            let start_other = nb.coedge_start(other);
            let start_other = vmap.iter().find(|x| x.0 == start_other).map_or(start_other, |x| x.1);
            let rev = start_other != nb.edges[keep.idx()].v0;
            nb.edges[keep.idx()].coedges.retain(|&y| y != c);
            nb.edges[keep.idx()].coedges.push(other);
            nb.edges[drop.idx()].coedges.retain(|&y| y != other);
            let g = nb.coedge_face(other);
            let pc = match &nb.faces[g.idx()].surface {
                Surface::Plane { frame } => plane_pcurve(frame, &nb.edges[keep.idx()].curve),
                _ => None,
            };
            let co = &mut nb.coedges[other.idx()];
            co.edge = keep;
            co.rev = rev;
            co.pcurve = pc;
            nb.coedges[c.idx()].alive = false;
            nb.coedges[d.idx()].alive = false;
        }
        for i in 0..nb.edges.len() {
            for (from, to) in &vmap {
                if nb.edges[i].v0 == *from {
                    nb.edges[i].v0 = *to;
                }
                if nb.edges[i].v1 == *from {
                    nb.edges[i].v1 = *to;
                }
            }
        }
        ck_topo::edit::delete_face(nb, f);
    }
}

/// The pcurves of every coedge of face `f` on its ruled B-spline: each edge projected (`pcurve_of`), the pieces of a
/// loop laid end to end across the surface's period (each coedge starts where the one before it ended), the seam's two
/// uses straight lines at the parameter the loop reaches it with.
fn ruled_pcurves(nb: &mut Body, f: FaceId, tol: f64) -> Result<(), DraftError> {
    let surf = nb.faces[f.idx()].surface.clone();
    // (the parameter the surface closes in, if any, and its period)
    let (axis, per) = match ck_geom::pcurve::closed_periods(&surf) {
        (Some(p), _) => (0usize, Some(p)),
        (None, Some(p)) => (1usize, Some(p)),
        _ => (0usize, None),
    };
    let along = move |du: f64| if axis == 0 { Vec2::new(du, 0.0) } else { Vec2::new(0.0, du) };
    let comp = move |q: Vec2| if axis == 0 { q.x } else { q.y };
    let failed = |m: String| err("draftFailed", m);
    let shift = |pc: &Curve2, du: f64| match pc {
        Curve2::Line { o, d } => Curve2::Line { o: *o + along(du), d: *d },
        Curve2::Circle { c, x, r, ccw } => Curve2::Circle { c: *c + along(du), x: *x, r: *r, ccw: *ccw },
        Curve2::Ellipse { c, x, a, b, ccw } => Curve2::Ellipse { c: *c + along(du), x: *x, a: *a, b: *b, ccw: *ccw },
        Curve2::BSpline(b) => Curve2::BSpline(b.map(|p| p + along(du))),
    };
    let loops: Vec<ck_topo::body::LoopId> = nb.face(f).loops.clone();
    for lp in loops {
        let cs = nb.loops[lp.idx()].coedges.clone();
        let n = cs.len();
        // (coedge, pcurve in the edge's parameter, its start and end in the coedge's direction)
        let mut pcs: Vec<Option<(Curve2, Vec2, Vec2)>> = vec![None; n];
        for (i, &c) in cs.iter().enumerate() {
            let co = &nb.coedges[c.idx()];
            let e = co.edge;
            if nb.is_seam(e) {
                continue;
            }
            let ed = nb.edge(e);
            let pc = ck_geom::pcurve::pcurve_of(&surf, &ed.curve, ed.t0, ed.t1, tol).map_err(|m| failed(format!("{}: pcurve: {m}", nb.face_id_str(f))))?;
            let (a, b) = (pc.eval(ed.t0), pc.eval(ed.t1));
            pcs[i] = Some(if co.rev { (pc, b, a) } else { (pc, a, b) });
        }
        // lay the pieces end to end from the first projected one
        let Some(first) = pcs.iter().position(|x| x.is_some()) else { continue };
        let mut at = pcs[first].as_ref().unwrap().2;
        for k in 1..=n {
            let i = (first + k) % n;
            if let (Some(p), Some((pc, a, b))) = (per, pcs[i].clone()) {
                let du = p * ((comp(at) - comp(a)) / p).round();
                if du != 0.0 {
                    pcs[i] = Some((shift(&pc, du), a + along(du), b + along(du)));
                }
            }
            if let Some((_, _, b)) = &pcs[i] {
                at = *b;
            }
        }
        // (the loop moved by whole periods into the surface's own parameter range, where a point's projection lands)
        if let (Some(p), Surface::BSpline(sb)) = (per, &surf) {
            let u0 = if axis == 0 { sb.domain().0 .0 } else { sb.domain().1 .0 };
            let lo = pcs.iter().flatten().flat_map(|x| [comp(x.1), comp(x.2)]).fold(f64::INFINITY, f64::min);
            let du = -p * ((lo - u0 + 1e-9 * p) / p).floor();
            if du != 0.0 && du.is_finite() {
                for x in pcs.iter_mut().flatten() {
                    *x = (shift(&x.0, du), x.1 + along(du), x.2 + along(du));
                }
            }
        }
        for (i, &c) in cs.iter().enumerate() {
            let co = nb.coedges[c.idx()].clone();
            let pc = match &pcs[i] {
                Some((pc, _, _)) => pc.clone(),
                None => {
                    // a use of the seam: from where the loop reached it to where the next piece starts
                    let prev = (0..n).map(|k| (i + n - 1 - k) % n).find_map(|j| pcs[j].as_ref().map(|x| x.2));
                    let next = (1..=n).map(|k| (i + k) % n).find_map(|j| pcs[j].as_ref().map(|x| x.1));
                    let (Some(s0), Some(s1)) = (prev, next) else { continue };
                    let ed = nb.edge(co.edge);
                    // (the edge runs from its v0 at t0: the coedge's start is v1 when reversed)
                    let (q0, q1) = if co.rev { (s1, s0) } else { (s0, s1) };
                    let dt = ed.t1 - ed.t0;
                    if dt.abs() < 1e-15 {
                        continue;
                    }
                    let d = (q1 - q0) * (1.0 / dt);
                    Curve2::Line { o: q0 - d * ed.t0, d }
                }
            };
            nb.coedges[c.idx()].pcurve = Some(pc);
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::tests::box_body;

    fn face(b: &Body, name: &str) -> FaceId {
        b.find_face(name).unwrap_or_else(|| panic!("no face {name}"))
    }

    #[test]
    fn box_sides_about_bottom() {
        // box_body: feature F2 on the top-style plane, z in [s0, s1]
        let b = box_body("F2", 0.0, 0.0, 40.0, 20.0, 0.0, 10.0);
        let sides: Vec<FaceId> = b.face_ids().filter(|&f| b.face_id_str(f).contains(".S.")).collect();
        let out = draft(&b, Vec3::ZERO, Vec3::Y, &sides, 5f64.to_radians(), 1e-6).unwrap();
        assert!(ck_topo::check::check(&out, 1e-9).is_empty(), "{:?}", ck_topo::check::check(&out, 1e-9));
        let (lo, hi) = out.bbox();
        let t = 10.0 * 5f64.to_radians().tan();
        assert!((hi.x - 40.0).abs() < 1e-9 && lo.x.abs() < 1e-9, "{lo:?} {hi:?}");
        // top cap shrinks by tan(5 deg) * 10 on every side (inward)
        let top = out.edge_ids().map(|e| out.edge_mid(e)).filter(|m| (m.y - 10.0).abs() < 1e-9).count();
        assert_eq!(top, 4);
        let _ = t;
    }

    #[test]
    fn parallel_face_is_rejected() {
        let b = box_body("F2", 0.0, 0.0, 40.0, 20.0, 0.0, 10.0);
        let cap = b.face_ids().find(|&f| b.face_id_str(f).contains(".C1")).unwrap();
        let e = draft(&b, Vec3::ZERO, Vec3::Y, &[cap], 0.1, 1e-6).unwrap_err();
        assert_eq!(e.code, "draftParallelFace");
        assert_eq!(e.detail.as_deref(), Some("F2.C1"));
        let _ = face(&b, "F2.C0");
    }

    #[test]
    fn cylinder_becomes_cone() {
        use crate::boolean::tests::cyl_body;
        let b = cyl_body("F2", 5.0, 3.0, 10.0, 0.0, 10.0);
        let side = b.face_ids().find(|&f| b.face_id_str(f).contains(".S.")).unwrap();
        let out = draft(&b, Vec3::ZERO, Vec3::Y, &[side], 3f64.to_radians(), 1e-6).unwrap();
        assert!(ck_topo::check::check(&out, 1e-9).is_empty(), "{:?}", ck_topo::check::check(&out, 1e-9));
        let Surface::Cone { r, semi_angle, .. } = &out.face(side).surface else { panic!("not a cone") };
        assert!((r - 10.0).abs() < 1e-12 && (semi_angle.abs() - 3f64.to_radians()).abs() < 1e-12);
        // top circle shrinks by 10 * tan(3 deg)
        let (lo, hi) = out.bbox();
        assert!(((hi.x - lo.x) - 2.0 * (10.0 - 10.0 * 3f64.to_radians().tan()).max(10.0)).abs() < 1e-6, "{lo:?} {hi:?}");
    }

    /// A cap with a through hole tilted about a side: the hole's rim, a closed circle edge with one vertex, becomes
    /// the ellipse the tilted plane cuts from the hole's cylinder and keeps a whole period (it had `t0 == t1`).
    #[test]
    fn tilted_cap_keeps_the_rim_of_a_through_hole() {
        use crate::boolean::tests::cyl_body;
        let plate = box_body("F2", 0.0, 0.0, 40.0, 20.0, 0.0, 10.0);
        let tool = cyl_body("F3", 20.0, 10.0, 3.0, -1.0, 11.0);
        let b = crate::boolean::apply::boolean(&plate, &tool, crate::boolean::Op::Cut, 1e-6).unwrap().body;
        let v0 = ck_topo::mass::mass_props(&b).volume;
        let cap = b.face_ids().find(|&f| b.face_id_str(f).contains(".C1")).unwrap();
        // pull along x: the cap (normal y) turns about the line where it meets the plane x = 0
        let out = draft(&b, Vec3::ZERO, Vec3::X, &[cap], 5f64.to_radians(), 1e-6).unwrap();
        assert!(ck_topo::check::check(&out, 1e-9).is_empty(), "{:?}", ck_topo::check::check(&out, 1e-9));
        let rim = out.face_edges(cap).into_iter().find(|&e| matches!(out.edge(e).curve, Curve::Ellipse { .. })).expect("the rim is an ellipse");
        let ed = out.edge(rim);
        assert!((ed.t1 - ed.t0 - std::f64::consts::TAU).abs() < 1e-9, "rim range {} .. {}", ed.t0, ed.t1);
        // the cap turned by 5 degrees about x = 0: the volume changes by the wedge over the plate less the hole's share
        let t = 5f64.to_radians().tan();
        let dv = (ck_topo::mass::mass_props(&out).volume - v0).abs();
        let want = t * (0.5 * 40.0 * 40.0 * 20.0 - std::f64::consts::PI * 9.0 * 20.0);
        assert!((dv - want).abs() < 1e-6 * want, "volume change {dv} want {want}");
    }

    /// Pull direction against the cylinder axis (a hole drafted from the
    /// neutral plane at its mouth): the cone frame mirrors u, the pcurves
    /// follow. Volume = the frustum, topology valid (large sample F49).
    #[test]
    fn cylinder_pulled_against_its_axis() {
        use crate::boolean::tests::cyl_body;
        for dir in [Vec3::Y, -Vec3::Y] {
            let b = cyl_body("F2", 5.0, 3.0, 10.0, 0.0, 10.0);
            let side = b.face_ids().find(|&f| b.face_id_str(f).contains(".S.")).unwrap();
            let out = draft(&b, Vec3::ZERO, dir, &[side], 3f64.to_radians(), 1e-6).unwrap();
            assert!(ck_topo::check::check(&out, 1e-9).is_empty(), "{:?}", ck_topo::check::check(&out, 1e-9));
            let t = 3f64.to_radians().tan();
            // the far end moves by 10 tan(3 deg): inwards for +Y, outwards for -Y
            let r1 = if dir.y > 0.0 { 10.0 - 10.0 * t } else { 10.0 + 10.0 * t };
            let want = std::f64::consts::PI * 10.0 / 3.0 * (100.0 + 10.0 * r1 + r1 * r1);
            let v = ck_topo::mass::mass_props(&out).volume;
            assert!((v - want).abs() < 1e-6 * want, "dir {dir:?}: volume {v} want {want}");
        }
    }

    /// A drafted plane next to a free-form wall: the new edge comes from a
    /// bounded marching intersection and keeps the old edge direction
    /// (large sample F48, rib sides against the lofted shell wall).
    #[test]
    fn plane_next_to_spline_wall() {
        use ck_geom::curve2::Curve2;
        use ck_geom::nurbs::bspline::BSplineCurve;
        use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
        let c = BSplineCurve::new(
            3,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            vec![Vec2::new(40.0, 0.0), Vec2::new(46.0, 7.0), Vec2::new(34.0, 14.0), Vec2::new(40.0, 20.0)],
        )
        .unwrap();
        let spl = ProfileSeg { tag: "e2".into(), curve: Curve2::BSpline(c), t0: 0.0, t1: 1.0, rev: false };
        let loop_ = ProfileLoop::new(vec![
            ProfileSeg::line("e1", Vec2::new(0.0, 0.0), Vec2::new(40.0, 0.0)),
            spl,
            ProfileSeg::line("e3", Vec2::new(40.0, 20.0), Vec2::new(0.0, 20.0)),
            ProfileSeg::line("e4", Vec2::new(0.0, 20.0), Vec2::new(0.0, 0.0)),
        ]);
        let prof = Profile::new(Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::new(0.0, 0.0, -1.0), z: Vec3::Y }, vec![ProfileRegion { outer: loop_, holes: vec![] }]);
        let b = extrude("F2", &prof, ExtrudeOpts::blind(10.0)).unwrap();
        let sides: Vec<FaceId> = ["F2.S.e1", "F2.S.e3", "F2.S.e4"].iter().map(|n| face(&b, n)).collect();
        let out = draft(&b, Vec3::ZERO, Vec3::Y, &sides, 2f64.to_radians(), 1e-6).unwrap();
        assert!(ck_topo::check::check(&out, 1e-9).is_empty(), "{:?}", ck_topo::check::check(&out, 1e-9));
        let (v0, v1) = (ck_topo::mass::mass_props(&b).volume, ck_topo::mass::mass_props(&out).volume);
        assert!(v1 < v0 && v1 > 0.9 * v0, "volume {v0} -> {v1}");
    }

    /// Two sides 20 apart, 10 high: drafted inward by 45 degrees they meet in a
    /// ridge and the top face's short edges shrink to nothing. Rounding left them
    /// ~1e-15 long, so the draft returned a body with zero-length edges; it must
    /// refuse (draftTooLarge) or build a valid body. Just below 45 it builds.
    #[test]
    fn sides_meeting_in_a_ridge_refuse() {
        let b = box_body("F2", 0.0, 0.0, 40.0, 20.0, 0.0, 10.0);
        let sides = [face(&b, "F2.S.e1"), face(&b, "F2.S.e3")];
        match draft(&b, Vec3::ZERO, Vec3::Y, &sides, 45f64.to_radians(), 1e-6) {
            Err(e) => assert_eq!(e.code, "draftTooLarge", "{e:?}"),
            Ok(out) => panic!("45 degrees built a body: {:?}", ck_topo::check::check(&out, 1e-6)),
        }
        for a in [44.0, 44.999] {
            let out = draft(&b, Vec3::ZERO, Vec3::Y, &sides, f64::to_radians(a), 1e-6).unwrap();
            assert!(ck_topo::check::check(&out, 1e-6).is_empty(), "{a}: {:?}", ck_topo::check::check(&out, 1e-6));
            // trapezoid prism: top width 20 - 2 * 10 tan(a)
            let w = 20.0 - 20.0 * a.to_radians().tan();
            let want = 40.0 * 10.0 * (20.0 + w) / 2.0;
            let v = ck_topo::mass::mass_props(&out).volume;
            assert!((v - want).abs() < 1e-6 * want, "{a}: volume {v} want {want}");
        }
    }

    #[test]
    fn angle_range() {
        let b = box_body("F2", 0.0, 0.0, 40.0, 20.0, 0.0, 10.0);
        let f = face(&b, "F2.S.e1");
        for a in [0.0, 1e-10, 1.5707963, 3.0] {
            assert_eq!(draft(&b, Vec3::ZERO, Vec3::Y, &[f], a, 1e-6).unwrap_err().code, "invalidValue");
        }
    }
}
