//! Point-in-solid classification and lump separation.
//!
//! Classification uses the generalised winding number
//! w(q) = 1/(4π) ∮∮ (p-q)·N / |p-q|³ dA over all faces, evaluated with the
//! exact face integrator of mass.rs (refined until stable). Robust to
//! seams / poles and needs no ray-surface intersection.

use crate::body::{Body, EdgeId, FaceId, LumpId, ShellId, VertexId};
use ck_geom::curve::Curve;
use ck_geom::pcurve::unwrap_near;
use ck_geom::Vec2;
use crate::mass::{face_integral, signed_volume};
use ck_geom::Vec3;
use std::f64::consts::PI;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Containment {
    Inside,
    Outside,
    On,
}

/// Winding number of `faces` about `q` (≈1 inside, 0 outside, ½ on).
pub fn winding_number(b: &Body, faces: &[FaceId], q: Vec3) -> f64 {
    winding_number_res(b, faces, q).0
}

/// [`winding_number`] and the quadrature resolution it stopped at (1 to 16).
pub fn winding_number_res(b: &Body, faces: &[FaceId], q: Vec3) -> (f64, usize) {
    winding_number_upto(b, faces, q, 16)
}

/// [`winding_number_res`] refining no further than resolution `max_res`.
fn winding_number_upto(b: &Body, faces: &[FaceId], q: Vec3, max_res: usize) -> (f64, usize) {
    let at = |res: usize| -> f64 {
        faces
            .iter()
            .map(|&f| {
                face_integral::<1>(b, f, res, &|p, n| {
                    let d = p - q;
                    let r2 = d.len2();
                    if r2 < 1e-30 {
                        [0.0]
                    } else {
                        [d.dot(n) / (r2 * r2.sqrt())]
                    }
                })[0]
            })
            .sum::<f64>()
            / (4.0 * PI)
    };
    let mut prev = at(1);
    let mut used = 1;
    let mut res = 2;
    // each doubling costs four times the last (0.3 s at 16 on a 16 m tube in wasm): stop when the work budget runs out.
    // The estimate is then unreliable; callers that act on it check `ck_core::budget::expired()` afterwards.
    while res <= max_res && !ck_core::budget::expired() {
        let w = at(res);
        if (w - prev).abs() < 1e-3 {
            return (w, res);
        }
        prev = w;
        used = res;
        res *= 2;
    }
    (prev, used)
}

/// Distance from `q` to the nearest face surface point that is (roughly)
/// on the face: sampled projection check via the winding of neighbours is
/// avoided — this uses surface closest points and accepts them when the
/// projected point is close to the face's own vertices/edges bbox.
fn near_boundary(b: &Body, q: Vec3, tol: f64) -> bool {
    let (lo, hi) = b.bbox();
    let pad = tol.max(1e-9);
    for f in b.face_ids() {
        let s = &b.face(f).surface;
        let (_, _, p) = s.closest_point(q);
        if p.dist(q) <= tol
            && p.x >= lo.x - pad
            && p.y >= lo.y - pad
            && p.z >= lo.z - pad
            && p.x <= hi.x + pad
            && p.y <= hi.y + pad
            && p.z <= hi.z + pad
        {
            return true;
        }
    }
    false
}

/// Box certain to hold edge `e`: a line by its ends, any other curve by 65 samples padded by the longest step between
/// two of them (a smooth curve strays from its chord by less than the chord's length); none for a sinusoid, whose
/// samples can miss its wiggles. Memoised by the exact curve and range.
fn edge_sure_box(b: &Body, e: EdgeId) -> Option<(Vec3, Vec3)> {
    let ed = b.edge(e);
    let (pa, pb) = (b.vertex(ed.v0).p, b.vertex(ed.v1).p);
    match &ed.curve {
        Curve::Line { .. } => return Some((pa.min(pb), pa.max(pb))),
        Curve::Sinusoid { .. } => return None,
        _ => {}
    }
    thread_local! {
        static MEMO: std::cell::RefCell<ck_core::memo::Memo<Option<(Vec3, Vec3)>>> = std::cell::RefCell::new(ck_core::memo::Memo::new(1 << 16));
    }
    let mut key = Vec::with_capacity(32);
    ed.curve.push_key(&mut key);
    key.extend([ed.t0.to_bits(), ed.t1.to_bits(), pa.x.to_bits(), pa.y.to_bits(), pa.z.to_bits(), pb.x.to_bits(), pb.y.to_bits(), pb.z.to_bits()]);
    ck_core::memo::cached(&MEMO, key, || {
        let pts = ed.curve.sample(ed.t0, ed.t1, 64);
        let (mut lo, mut hi) = (pa.min(pb), pa.max(pb));
        let mut step: f64 = 0.0;
        for (i, &p) in pts.iter().enumerate() {
            lo = lo.min(p);
            hi = hi.max(p);
            if i > 0 {
                step = step.max(p.dist(pts[i - 1]));
            }
        }
        let pad = Vec3::new(step, step, step);
        (lo.x.is_finite() && lo.y.is_finite() && lo.z.is_finite() && hi.x.is_finite() && hi.y.is_finite() && hi.z.is_finite() && step.is_finite())
            .then(|| (lo - pad, hi + pad))
    })
}

/// Box certain to hold face `f`, or none. A plane, cylinder or extrusion face lies in the hull of its boundary (every
/// point is on a ruling segment between two boundary points), a cone face too once its apex is added; a sphere or torus
/// face lies in its whole surface's box; a B-spline face in its control net's (weights positive). Other surfaces, and a
/// face without edges where its boundary would bound it: none.
fn face_sure_box(b: &Body, f: FaceId) -> Option<(Vec3, Vec3)> {
    use ck_geom::surface::Surface;
    let edges_box = || -> Option<(Vec3, Vec3)> {
        let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut hi = -lo;
        let es = b.face_edges(f);
        if es.is_empty() {
            return None;
        }
        for e in es {
            let (a, c) = edge_sure_box(b, e)?;
            lo = lo.min(a);
            hi = hi.max(c);
        }
        Some((lo, hi))
    };
    let cube = |o: Vec3, r: f64| (r.is_finite() && o.x.is_finite() && o.y.is_finite() && o.z.is_finite()).then(|| (o - Vec3::new(r, r, r), o + Vec3::new(r, r, r)));
    match &b.face(f).surface {
        Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Extrusion { .. } => edges_box(),
        Surface::Cone { frame, r, semi_angle } => {
            let (lo, hi) = edges_box()?;
            let t = semi_angle.tan();
            if t.abs() < 1e-12 {
                return Some((lo, hi));
            }
            let apex = frame.o - frame.z * (r / t);
            (apex.x.is_finite() && apex.y.is_finite() && apex.z.is_finite()).then(|| (lo.min(apex), hi.max(apex)))
        }
        Surface::Sphere { frame, r } => cube(frame.o, r.abs()),
        Surface::Torus { frame, major, minor } => cube(frame.o, major.abs() + minor.abs()),
        Surface::BSpline(bs) => {
            if bs.weights.as_ref().is_some_and(|w| w.iter().any(|&w| !(w > 0.0))) || bs.ctrl.is_empty() {
                return None;
            }
            let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
            let mut hi = -lo;
            for &p in &bs.ctrl {
                lo = lo.min(p);
                hi = hi.max(p);
            }
            (lo.x.is_finite() && lo.y.is_finite() && lo.z.is_finite() && hi.x.is_finite() && hi.y.is_finite() && hi.z.is_finite()).then_some((lo, hi))
        }
        _ => None,
    }
}

/// Distance from `q` to the box `(lo, hi)` (0 inside).
fn box_dist((lo, hi): (Vec3, Vec3), q: Vec3) -> f64 {
    Vec3::new((lo.x - q.x).max(q.x - hi.x).max(0.0), (lo.y - q.y).max(q.y - hi.y).max(0.0), (lo.z - q.z).max(q.z - hi.z).max(0.0)).len()
}

/// A lower bound of the distance from `q` to the whole untrimmed surface `s`, so to any face on it: exact for a plane,
/// sphere, cylinder and torus (the distance to the core circle less the minor radius), the nearer of the two lines of a
/// double cone's meridian section, the nearest knot-span control box of a B-spline (positive weights), the base's bound
/// less the distance of an offset; 0 (no bound) otherwise.
fn surface_lower_bound(s: &ck_geom::surface::Surface, q: Vec3) -> f64 {
    use ck_geom::surface::Surface;
    let axial = |frame: &ck_geom::Frame| {
        let w = q - frame.o;
        let h = w.dot(frame.z);
        ((w - frame.z * h).len(), h)
    };
    let lb = match s {
        Surface::Plane { frame } => (q - frame.o).dot(frame.z).abs(),
        Surface::Sphere { frame, r } => ((q - frame.o).len() - r.abs()).abs(),
        Surface::Cylinder { frame, r } => {
            let (rho, _) = axial(frame);
            (rho - r.abs()).abs()
        }
        Surface::Torus { frame, major, minor } => {
            let (rho, h) = axial(frame);
            ((rho - major).hypot(h) - minor.abs()).abs()
        }
        Surface::Cone { frame, r, semi_angle } => {
            // the double cone rho = |r + t h|: in the meridian plane (signed rho) the lines rho = r + t h and rho = -(r + t h)
            let (rho, h) = axial(frame);
            let t = semi_angle.tan();
            let n = (1.0 + t * t).sqrt();
            ((rho - r - t * h).abs() / n).min((rho + r + t * h).abs() / n)
        }
        Surface::BSpline(bs) => spline_lower_bound(bs, q),
        Surface::Offset { base, dist } => (surface_lower_bound(base, q) - dist.abs()).max(0.0),
        _ => 0.0,
    };
    if lb.is_finite() {
        lb.max(0.0)
    } else {
        0.0
    }
}

/// [`surface_lower_bound`] of a B-spline surface: the distance to the nearest box of the control points of one knot span
/// (each span lies in the hull of its (p+1) x (q+1) control points when the weights are positive); 0 for a net that does
/// not match its knots or has a weight that is not positive.
fn spline_lower_bound(bs: &ck_geom::nurbs::bsurf::BSplineSurface, q: Vec3) -> f64 {
    let (pu, pv, nu, nv) = (bs.deg_u, bs.deg_v, bs.nu, bs.nv);
    if bs.ctrl.len() != nu * nv || bs.knots_u.len() != nu + pu + 1 || bs.knots_v.len() != nv + pv + 1 || nu <= pu || nv <= pv {
        return 0.0;
    }
    if bs.weights.as_ref().is_some_and(|w| w.len() != bs.ctrl.len() || w.iter().any(|&w| !(w > 0.0))) {
        return 0.0;
    }
    let mut best = f64::INFINITY;
    for i in pu..nu {
        if !(bs.knots_u[i + 1] > bs.knots_u[i]) {
            continue;
        }
        for j in pv..nv {
            if !(bs.knots_v[j + 1] > bs.knots_v[j]) {
                continue;
            }
            let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
            let mut hi = -lo;
            for a in i - pu..=i {
                for c in j - pv..=j {
                    let p = bs.ctrl[a * nv + c];
                    lo = lo.min(p);
                    hi = hi.max(p);
                }
            }
            best = best.min(box_dist((lo, hi), q));
        }
    }
    if best.is_finite() {
        best
    } else {
        0.0
    }
}

/// Parameters `t` in [0, 1] where the segment `q + t (p - q)` meets the untrimmed surface `s` (a tangent touch counts as a
/// meeting): a plane, sphere, cylinder or double cone, whose implicit equations are linear or quadratic along a line;
/// `None` for any other surface, or a segment lying in the surface.
fn segment_roots(s: &ck_geom::surface::Surface, q: Vec3, p: Vec3) -> Option<Vec<f64>> {
    use ck_geom::surface::Surface;
    let dv = p - q;
    // the quadratic A t^2 + B t + C of an implicit quadric along the segment
    let quad = |a: f64, bq: f64, c: f64| -> Option<Vec<f64>> {
        let scale = a.abs() + bq.abs() + c.abs();
        if !(scale > 0.0) || !scale.is_finite() {
            return None;
        }
        if a.abs() <= 1e-14 * scale {
            if bq.abs() <= 1e-14 * scale {
                return None;
            }
            return Some(vec![-c / bq]);
        }
        let disc = bq * bq - 4.0 * a * c;
        if disc < -1e-12 * (bq * bq + (4.0 * a * c).abs()) {
            return Some(vec![]);
        }
        let sq = disc.max(0.0).sqrt();
        Some(vec![(-bq - sq) / (2.0 * a), (-bq + sq) / (2.0 * a)])
    };
    // the perpendicular part (to unit axis z) of the segment start and direction
    let perp = |o: Vec3, z: Vec3| {
        let w = q - o;
        (w - z * w.dot(z), dv - z * dv.dot(z), w.dot(z), dv.dot(z))
    };
    let roots = match s {
        Surface::Plane { frame } => {
            let (a, c) = ((q - frame.o).dot(frame.z), dv.dot(frame.z));
            if c.abs() <= 1e-14 * (a.abs() + dv.len()) {
                return if a.abs() <= 1e-14 * (q - frame.o).len().max(1.0) { None } else { Some(vec![]) };
            }
            vec![-a / c]
        }
        Surface::Sphere { frame, r } => {
            let w = q - frame.o;
            quad(dv.len2(), 2.0 * w.dot(dv), w.len2() - r * r)?
        }
        Surface::Cylinder { frame, r } => {
            let (w, e, _, _) = perp(frame.o, frame.z);
            quad(e.len2(), 2.0 * w.dot(e), w.len2() - r * r)?
        }
        Surface::Cone { frame, r, semi_angle } => {
            // rho^2 = (r + t h)^2 along the segment: |w + s e|^2 - (r + t (h0 + s h1))^2
            let (w, e, h0, h1) = perp(frame.o, frame.z);
            let t = semi_angle.tan();
            let (k0, k1) = (r + t * h0, t * h1);
            quad(e.len2() - k1 * k1, 2.0 * (w.dot(e) - k0 * k1), w.len2() - k0 * k0)?
        }
        _ => return None,
    };
    Some(roots.into_iter().filter(|t| t.is_finite() && *t >= -1e-9 && *t <= 1.0 + 1e-9).collect())
}

/// The live faces of `b` by closed shell, each with a box certain to hold the shell (none: the shell is open, or one of
/// its faces has no sure box). One group without a box when the shell lists do not partition the live faces.
fn shell_groups(b: &Body, all: &[FaceId]) -> Vec<(Vec<FaceId>, Option<(Vec3, Vec3)>)> {
    let mut seen = vec![false; b.faces.len()];
    for &f in all {
        seen[f.idx()] = true;
    }
    let mut out = vec![];
    let mut count = 0usize;
    for s in b.shell_ids() {
        let faces = &b.shell(s).faces;
        for &f in faces {
            if f.idx() >= seen.len() || !seen[f.idx()] || b.face(f).shell != s {
                return vec![(all.to_vec(), None)];
            }
            seen[f.idx()] = false;
        }
        count += faces.len();
        if faces.is_empty() {
            continue;
        }
        let closed = faces.iter().all(|&f| b.face_edges(f).into_iter().all(|e| b.edge_coedges(e).len() == 2));
        let mut bx: Option<(Vec3, Vec3)> = None;
        if closed {
            let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
            let mut hi = -lo;
            let mut ok = true;
            for &f in faces {
                match face_sure_box(b, f) {
                    Some((a, c)) => {
                        lo = lo.min(a);
                        hi = hi.max(c);
                    }
                    None => {
                        ok = false;
                        break;
                    }
                }
            }
            if ok {
                bx = Some((lo, hi));
            }
        }
        out.push((faces.clone(), bx));
    }
    if count != all.len() {
        return vec![(all.to_vec(), None)];
    }
    out
}

/// Is `q` within `pad` of the box?
fn in_box_padded(q: Vec3, (lo, hi): (Vec3, Vec3), pad: f64) -> bool {
    q.x >= lo.x - pad && q.y >= lo.y - pad && q.z >= lo.z - pad && q.x <= hi.x + pad && q.y <= hi.y + pad && q.z <= hi.z + pad
}

/// Classify `q` against the whole body.
///
/// A point outside the sure box of every closed shell is outside (exact). Near the boundary (closer than 1% of the bbox
/// diagonal) the winding number's quadrature is unreliable (it misclassified points 1e-3 from an edge), so the side is
/// read off the NEAREST boundary feature instead: a face interior point by its outward normal, an edge point by the sum
/// of its faces' normals, a vertex by the angle-weighted normal sum of its face corners (the pseudo-normal test of
/// Bærentzen & Aanæs, exact for polyhedra and locally for smooth faces). Farther away the nearest feature's side is
/// taken only when [`far_side_certain`] proves it (no face crosses the segment to the feature, and every face at the
/// feature puts the point on the same side); otherwise the winding number decides, integrated over the shells whose
/// sure box holds the point (a closed shell winds 0 about any point outside it). `CK_FAR_NEAREST=0` turns both
/// shortcuts off (every far point integrates the winding number over every face).
pub fn classify(b: &Body, q: Vec3, tol: f64) -> Containment {
    classify_with(b, q, tol, far_shortcuts())
}

/// [`classify`] with the far-point shortcuts on or off (`fast`).
fn classify_with(b: &Body, q: Vec3, tol: f64, fast: bool) -> Containment {
    let faces: Vec<FaceId> = b.face_ids().collect();
    if faces.is_empty() {
        return Containment::Outside;
    }
    let pad = tol.max(0.0) + 1e-12 * (1.0 + q.len());
    let groups = if fast { shell_groups(b, &faces) } else { vec![] };
    if fast && groups.iter().all(|(_, bx)| bx.is_some_and(|bx| !in_box_padded(q, bx, pad))) {
        return Containment::Outside;
    }
    let (lo, hi) = b.bbox();
    let diag = (hi - lo).len();
    if let Some(n) = nearest_in(b, &faces, q) {
        if n.d <= tol {
            return Containment::On;
        }
        // (a body with a long multi-span spline face -- a screw sweep -- trusts
        // the nearest feature at any distance: its winding number costs
        // seconds per face and the closest-point search is global)
        let long_spline = || b.face_ids().any(|f| b.face(f).surface.is_long_sweep());
        if n.d < 0.01 * diag || !diag.is_finite() || long_spline() {
            return if n.side < 0.0 { Containment::Inside } else { Containment::Outside };
        }
        if fast && far_side_certain(b, &faces, q, &n, tol) {
            return if n.side < 0.0 { Containment::Inside } else { Containment::Outside };
        }
    }
    let near: Vec<FaceId> = if fast {
        groups.into_iter().filter(|(_, bx)| bx.is_none_or(|bx| in_box_padded(q, bx, pad))).flat_map(|(fs, _)| fs).collect()
    } else {
        faces
    };
    let w = winding_number(b, &near, q);
    if (w - 0.5).abs() < 0.3 && near_boundary(b, q, tol) {
        return Containment::On;
    }
    if w > 0.5 {
        Containment::Inside
    } else {
        Containment::Outside
    }
}

/// The far-point shortcuts of [`classify`] (the sure-box exterior test, the proven nearest-feature side, the shell
/// filter of the winding number) are on unless `CK_FAR_NEAREST=0`.
fn far_shortcuts() -> bool {
    use std::sync::OnceLock;
    static ON: OnceLock<bool> = OnceLock::new();
    *ON.get_or_init(|| std::env::var("CK_FAR_NEAREST").map_or(true, |v| v != "0"))
}

/// Is the side of `q` that its nearest feature `n` gives certain, without the winding number? It is when (1) the open
/// segment from `q` to the feature point `p` meets no face, so `q` lies on the side the segment leaves `p` by, and (2)
/// every face at the feature (the face, the edge's faces, the vertex's faces) has its outward normal at `p` on the same
/// side of the segment's direction by a clear margin, which fixes that side whatever the shape of the corner (a direction
/// outside every face's tangent half-space is outside the local cone, inside every one is inside). The segment check
/// uses only bounds that do not come from the nearest-feature search: a face is clear of the segment when a lower bound
/// of its distance (its surface's, exact for planes and quadrics, from knot-span control boxes for B-splines; its sure
/// box's) reaches the segment's length, or when the segment does not meet its untrimmed surface (planes, spheres,
/// cylinders, cones; at `p` itself only for a face at the feature). Anything else (a face that may come closer on a
/// surface without a bound, a grazing direction) leaves the decision to the winding number. A wrong nearest feature (a
/// face point the search missed) shows as a face crossing the segment and is caught here.
fn far_side_certain(b: &Body, faces: &[FaceId], q: Vec3, n: &Nearest, tol: f64) -> bool {
    let (d, p) = (n.d, n.p);
    if !(d > 0.0 && d.is_finite()) || !(d > 1e3 * tol.max(0.0)) {
        return false;
    }
    let w = q - p;
    let mut at: Vec<FaceId> = match n.feat {
        Feat::Face(f) => vec![f],
        Feat::Edge(e) => b.edge_faces(e),
        Feat::Vertex(v) => b.edge_ids().filter(|&e| b.edge(e).v0 == v || b.edge(e).v1 == v).flat_map(|e| b.edge_faces(e)).collect(),
    };
    at.sort();
    at.dedup();
    if at.is_empty() {
        return false;
    }
    let outside = n.side > 0.0;
    for &f in &at {
        let s = w.dot(normal_at(b, f, p));
        if !(s.abs() >= 1e-6 * d) || (s > 0.0) != outside {
            return false;
        }
    }
    // (a root of the segment at `p` itself, within the kernel tolerance)
    let at_p = 1e-9 + 10.0 * tol.max(0.0) / d;
    for &f in faces {
        let mine = at.binary_search(&f).is_ok();
        let s = &b.face(f).surface;
        let need = if mine { d * (1.0 - 1e-9) } else { d * (1.0 + 1e-9) + tol.max(0.0) };
        let mut lb = surface_lower_bound(s, q);
        if lb < need {
            if let Some(bx) = face_sure_box(b, f) {
                lb = lb.max(box_dist(bx, q));
            }
        }
        if lb >= need {
            continue;
        }
        match segment_roots(s, q, p) {
            Some(roots) if roots.iter().all(|&t| mine && t >= 1.0 - at_p) => {}
            _ => return false,
        }
    }
    true
}

/// uv polygons of a face's loops from the coedge pcurves, each kept
/// continuous across periodic wraps. A seam traversed twice in a row (the
/// two sides of a sphere's or a pointed cone's seam, joined at a pole where
/// no coedge moves the parameter) would unwrap onto itself and close the
/// polygon to nothing: its second traversal goes to the next period copy.
fn face_uv_loops(b: &Body, f: FaceId) -> Vec<Vec<Vec2>> {
    let face = b.face(f);
    let (pu, pv) = face.surface.periods();
    let mut out = vec![];
    for &l in &face.loops {
        let mut poly: Vec<Vec2> = vec![];
        // the first traversal of each edge of this loop: its uv at both ends (coedge start, end)
        let mut first: Vec<(EdgeId, Vec2, Vec2)> = vec![];
        for &c in &b.lp(l).coedges {
            let (ta, tb) = b.coedge_params(c);
            let e = b.coedge(c).edge;
            let n = match b.edge(e).curve {
                Curve::Line { .. } => 2,
                _ => 32,
            };
            let start = poly.len();
            for k in 0..n {
                let mut uv = b.coedge_uv(c, ta + (tb - ta) * k as f64 / n as f64, poly.last().copied());
                if let Some(prev) = poly.last() {
                    if let Some(p) = pu {
                        uv.x = unwrap_near(uv.x, prev.x, p);
                    }
                    if let Some(p) = pv {
                        uv.y = unwrap_near(uv.y, prev.y, p);
                    }
                }
                if k == 0 {
                    // the second side of a seam starts where the first ended: if it landed on the same copy, move it
                    if let Some(&(_, a0, a1)) = first.iter().find(|(fe, _, _)| *fe == e) {
                        let same = |a: Vec2| (a.x - uv.x).abs() <= 1e-9 * (1.0 + a.x.abs()) && (a.y - uv.y).abs() <= 1e-9 * (1.0 + a.y.abs());
                        if same(a1) || same(a0) {
                            // (the unshifted point stays as a corner: the polygon then runs along the pole line to the
                            // copy, not on a chord that cuts off the cap next to the pole)
                            let here = uv;
                            if let (Some(p), true) = (pu, (a0.x - a1.x).abs() <= 1e-9 * (1.0 + a0.x.abs())) {
                                uv.x += p;
                                poly.push(here);
                            } else if let (Some(p), true) = (pv, (a0.y - a1.y).abs() <= 1e-9 * (1.0 + a0.y.abs())) {
                                uv.y += p;
                                poly.push(here);
                            }
                        }
                    }
                }
                poly.push(uv);
            }
            if !first.iter().any(|(fe, _, _)| *fe == e) {
                let end = b.coedge_uv(c, tb, poly.last().copied());
                let mut end = end;
                if let Some(prev) = poly.last() {
                    if let Some(p) = pu {
                        end.x = unwrap_near(end.x, prev.x, p);
                    }
                    if let Some(p) = pv {
                        end.y = unwrap_near(end.y, prev.y, p);
                    }
                }
                first.push((e, poly[start], end));
            }
        }
        out.push(poly);
    }
    out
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

/// Is surface point `uv` inside face `f` (even-odd over its loops, each
/// tested at periodic shifts)? Faces without loops (full sphere / torus)
/// cover their whole surface.
fn in_face(b: &Body, f: FaceId, uv: Vec2) -> bool {
    let loops = face_uv_loops(b, f);
    if loops.iter().all(|l| l.len() < 3) {
        return true;
    }
    let (pu, pv) = b.face(f).surface.periods();
    let shifts = |p: Option<f64>| p.map_or(vec![0.0], |p| vec![0.0, -p, p, -2.0 * p, 2.0 * p]);
    let (su, sv) = (shifts(pu), shifts(pv));
    let hit = |l: &Vec<Vec2>| su.iter().any(|&a| sv.iter().any(|&c| crossings(Vec2::new(uv.x + a, uv.y + c), l)));
    loops.iter().filter(|l| hit(l)).count() % 2 == 1
}

/// Outward normal of face `f` at the surface point closest to `p`.
fn normal_at(b: &Body, f: FaceId, p: Vec3) -> Vec3 {
    let (u, v) = b.face(f).surface.closest_param(p);
    b.outward_normal(f, u, v).normalize()
}

/// Closest point of `q` on edge `e` within its range: (distance, point,
/// end vertex if the range end is closest).
fn edge_closest(b: &Body, e: EdgeId, q: Vec3) -> (f64, Vec3, Option<VertexId>) {
    let ed = b.edge(e);
    let (t0, t1) = (ed.t0.min(ed.t1), ed.t0.max(ed.t1));
    let mut t = ed.curve.closest_param(q);
    if let Some(p) = ed.curve.period() {
        t = t0 + (t - t0).rem_euclid(p);
    }
    if t >= t0 && t <= t1 {
        let p = ed.curve.eval(t);
        let (pa, pb) = (b.vertex(ed.v0).p, b.vertex(ed.v1).p);
        let d = p.dist(q);
        // an interior point that coincides with an end counts as the vertex
        let at_end = (p.dist(pa) < 1e-12 * (1.0 + pa.len())).then_some(ed.v0)
            .or((p.dist(pb) < 1e-12 * (1.0 + pb.len())).then_some(ed.v1));
        return (d, p, at_end);
    }
    let (da, db) = (b.vertex(ed.v0).p.dist(q), b.vertex(ed.v1).p.dist(q));
    let v = if da <= db { ed.v0 } else { ed.v1 };
    (da.min(db), b.vertex(v).p, Some(v))
}

/// Angle-weighted pseudo-normal of vertex `v`: Σ over face corners at `v`
/// of (corner angle) × (face outward normal at v).
fn vertex_pseudo_normal(b: &Body, v: VertexId) -> Vec3 {
    let p = b.vertex(v).p;
    let mut n = Vec3::ZERO;
    // degenerate corners (a pole between two seam coedges has angle 0):
    // plain sum of the incident faces' normals
    let mut plain = Vec3::ZERO;
    for f in b.face_ids() {
        let face = b.face(f);
        for &l in &face.loops {
            let cs = &b.lp(l).coedges;
            for (i, &c) in cs.iter().enumerate() {
                if b.coedge_end(c) != v {
                    continue;
                }
                let c2 = cs[(i + 1) % cs.len()];
                let tan = |c: crate::body::CoedgeId, at_start: bool| {
                    let ce = b.coedge(c);
                    let ed = b.edge(ce.edge);
                    let (ta, tb) = b.coedge_params(c);
                    let t = if at_start { ta } else { tb };
                    let d = ed.curve.deriv(t).normalize();
                    if ce.rev {
                        -d
                    } else {
                        d
                    }
                };
                let (din, dout) = (-tan(c, false), tan(c2, true));
                let ang = din.dot(dout).clamp(-1.0, 1.0).acos();
                let nf = normal_at(b, f, p);
                n = n + nf * ang;
                plain = plain + nf;
            }
        }
    }
    if n.len() < 1e-9 {
        plain
    } else {
        n
    }
}

/// [`classify`] by the nearest boundary feature alone (its pseudo-normal side): fast, and right for a point that lies near the
/// boundary (within a few mm of a face, as the corners of a blend tool do); no winding number is evaluated, which is what makes
/// [`classify`] slow on bodies with spline faces. A point far from every face may be misjudged.
pub fn classify_near(b: &Body, q: Vec3, tol: f64) -> Containment {
    match nearest_feature(b, q) {
        None => Containment::Outside,
        Some((d, _)) if d <= tol => Containment::On,
        Some((_, side)) if side < 0.0 => Containment::Inside,
        Some(_) => Containment::Outside,
    }
}

/// Distance from `q` to the nearest boundary feature (`None` for a body without faces): the cheap first step of [`classify`],
/// for a caller that only needs to know whether a face lies within a given distance.
pub fn nearest_boundary_distance(b: &Body, q: Vec3) -> Option<f64> {
    nearest_feature(b, q).map(|(d, _)| d)
}

/// The nearest boundary feature of `q` among `faces` (and their edges and vertices): (distance, side), side < 0 inside.
/// The caller picks the faces (those whose boxes come nearest `q`), so the answer is that of the whole body only when the
/// nearest feature is among them.
pub fn nearest_boundary_in(b: &Body, faces: &[FaceId], q: Vec3) -> Option<(f64, f64)> {
    nearest_feature_in(b, faces, q)
}

/// Nearest boundary feature of `q`: (distance, side) with side < 0 inside,
/// > 0 outside (dot of q − p with the feature's (pseudo-)normal).
fn nearest_feature(b: &Body, q: Vec3) -> Option<(f64, f64)> {
    let faces: Vec<FaceId> = b.face_ids().collect();
    nearest_feature_in(b, &faces, q)
}

/// [`nearest_feature`] over a subset of the faces (one shell of a multi-shell body).
fn nearest_feature_in(b: &Body, faces: &[FaceId], q: Vec3) -> Option<(f64, f64)> {
    nearest_in(b, faces, q).map(|n| (n.d, n.side))
}

/// A boundary feature: a face (interior point), an edge (interior point) or a vertex.
#[derive(Clone, Copy, Debug)]
enum Feat {
    Face(FaceId),
    Edge(EdgeId),
    Vertex(VertexId),
}

/// The nearest boundary feature of a point `q`: its distance `d`, the point `p` on it, and `side`, the dot of `q - p`
/// with the feature's (pseudo-)normal (< 0 inside).
struct Nearest {
    d: f64,
    side: f64,
    p: Vec3,
    feat: Feat,
}

/// Nearest boundary feature of `q` among `faces` and their edges and vertices.
fn nearest_in(b: &Body, faces: &[FaceId], q: Vec3) -> Option<Nearest> {
    let mut best: Option<(f64, Vec3, Feat)> = None;
    let mut take = |d: f64, p: Vec3, f: Feat| {
        if best.map_or(true, |(bd, _, _)| d < bd) {
            best = Some((d, p, f));
        }
    };
    for &f in faces {
        let s = &b.face(f).surface;
        let (u, v, p) = s.closest_point(q);
        if in_face(b, f, Vec2::new(u, v)) {
            take(p.dist(q), p, Feat::Face(f));
        } else if let Some((u, v, p)) = s.closest_point_other_sheet(q) {
            if in_face(b, f, Vec2::new(u, v)) {
                take(p.dist(q), p, Feat::Face(f));
            }
        }
    }
    let mut edges: Vec<EdgeId> = faces.iter().flat_map(|&f| b.face_edges(f)).collect();
    edges.sort();
    edges.dedup();
    for e in edges {
        if b.edge_faces(e).is_empty() {
            continue;
        }
        let (d, p, end) = edge_closest(b, e, q);
        // prefer the edge (or vertex) on exact ties with a face point
        let d = d * (1.0 - 1e-12);
        take(d, p, end.map_or(Feat::Edge(e), Feat::Vertex));
    }
    let (d, p, feat) = best?;
    let n = match feat {
        Feat::Face(f) => normal_at(b, f, p),
        Feat::Edge(e) => b.edge_faces(e).iter().fold(Vec3::ZERO, |a, &f| a + normal_at(b, f, p)),
        Feat::Vertex(v) => vertex_pseudo_normal(b, v),
    };
    Some(Nearest { d, side: (q - p).dot(n), p, feat })
}

/// Connected face components (faces linked through shared edges).
pub fn components(b: &Body) -> Vec<Vec<FaceId>> {
    let mut seen = vec![false; b.faces.len()];
    let mut out = vec![];
    for f in b.face_ids() {
        if seen[f.idx()] {
            continue;
        }
        seen[f.idx()] = true;
        let mut comp = vec![];
        let mut stack = vec![f];
        while let Some(g) = stack.pop() {
            comp.push(g);
            // the faces across the edges of `g`, in the order of its loops; `seen` drops repeats, so no list of them is
            // made first (searching one is quadratic in a face with hundreds of neighbours)
            for &l in &b.faces[g.idx()].loops {
                for &c in &b.lp(l).coedges {
                    for &x in &b.edge(b.coedge(c).edge).coedges {
                        if !b.coedge(x).alive {
                            continue;
                        }
                        let h = b.coedge_face(x);
                        if !seen[h.idx()] {
                            seen[h.idx()] = true;
                            stack.push(h);
                        }
                    }
                }
            }
        }
        comp.sort();
        out.push(comp);
    }
    out
}

/// Rebuild shells/lumps from connectivity: each connected component is a
/// shell; components with negative signed volume are voids and join the
/// smallest positive shell that contains them. Lump order follows the
/// lowest face id of each outer shell (keeps wire `lump` numbering stable).
/// Signed volume of a component: sum of memoised per-face integrals (coarse tier, exact to rounding for
/// polynomial faces) when the component is closed, the plain integral otherwise.
fn shell_volume(b: &Body, faces: &[FaceId]) -> f64 {
    let closed = faces.iter().all(|&f| b.face(f).loops.iter().all(|&l| b.lp(l).coedges.iter().all(|&c| b.edge_coedges(b.coedge(c).edge).len() == 2)));
    if !closed {
        return signed_volume(b, faces);
    }
    let v: f64 = faces.iter().map(|&f| crate::mass::face_volume_memo(b, f, true).0).sum();
    if v.is_finite() {
        v
    } else {
        signed_volume(b, faces)
    }
}

pub fn rebuild_lumps(b: &mut Body) {
    rebuild_lumps_impl(b, Membership::None)
}

/// [`rebuild_lumps`] for a body whose lumps are already right (a session's bodies, written out whole): a void shell stays
/// with the outer shell of its own lump when that shell contains it, and only a void with no such host (or one in no
/// lump) goes to the smallest positive shell that contains it. Several bodies side by side can overlap, and a damaged
/// one (a positive volume that does not match its faces) can contain another body's void by its winding number: the
/// plain rule then hands the void to the wrong body, and both bodies' volumes change.
pub fn rebuild_lumps_keeping_voids(b: &mut Body) {
    rebuild_lumps_impl(b, Membership::Own)
}

/// [`rebuild_lumps`] for a body copied face by face from lumps that were already right: `lump_key[f]` names the lump
/// face `f` came from. A void shell whose source lump has exactly one outer shell here goes back to it without a
/// containment test (the copy did not change either shell); any other void is placed as [`rebuild_lumps`] places it.
pub fn rebuild_lumps_with_membership(b: &mut Body, lump_key: &[Option<usize>]) {
    rebuild_lumps_impl(b, Membership::Given(lump_key))
}

enum Membership<'a> {
    /// search every void's host
    None,
    /// prefer the outer shell of the void's own lump in `b`, when it contains the void
    Own,
    /// the source lump of each face; trusted when it names a single outer shell
    Given(&'a [Option<usize>]),
}

/// Distance beyond which the nearest-feature side of a point is trusted outright.
const SIDE_CUTOFF: f64 = 1e-4;

/// Points of a closed shell to judge its side of another shell by, after its first vertex: a point inside each face,
/// the edge midpoints, then the other vertices (at most 16 of each). Two disjoint shells do not cross, so every one of
/// them lies on the same side; the farther a point is from the other shell, the safer its side.
fn shell_probes(b: &Body, faces: &[FaceId]) -> Vec<Vec3> {
    const N: usize = 16;
    let mut out = vec![];
    for &f in faces.iter().take(N) {
        let Some(poly) = face_uv_loops(b, f).into_iter().next().filter(|l| l.len() >= 3) else { continue };
        let m = poly.iter().fold(Vec2::new(0.0, 0.0), |a, &p| Vec2::new(a.x + p.x, a.y + p.y));
        let uv = Vec2::new(m.x / poly.len() as f64, m.y / poly.len() as f64);
        if in_face(b, f, uv) {
            out.push(b.face(f).surface.eval(uv.x, uv.y));
        }
    }
    let mut edges: Vec<EdgeId> = faces.iter().flat_map(|&f| b.face_edges(f)).collect();
    edges.sort();
    edges.dedup();
    let mut verts = vec![];
    for &e in &edges {
        let ed = b.edge(e);
        if out.len() < 2 * N {
            out.push(ed.curve.eval(0.5 * (ed.t0 + ed.t1)));
        }
        verts.extend([ed.v0, ed.v1]);
    }
    verts.sort();
    verts.dedup();
    out.extend(verts.into_iter().take(N).map(|v| b.vertex(v).p));
    out
}

/// Box of a closed shell that certainly holds it: its boundary box (padded for the sampled edges) when every face is
/// ruled (a plane, cylinder, cone or extrusion, which lies inside the hull of its boundary, a cone's apex counted in),
/// else none.
fn sure_box(b: &Body, faces: &[FaceId]) -> Option<(Vec3, Vec3)> {
    use ck_geom::surface::Surface;
    let ruled = faces
        .iter()
        .all(|&f| matches!(b.face(f).surface, Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Extrusion { .. }));
    if !ruled {
        return None;
    }
    let (mut lo, mut hi) = b.bbox_of_faces(faces);
    // a cone face that closes at its apex need not carry a vertex there (an imported pointed cone): the apex, which the
    // face may reach, joins the box
    for &f in faces {
        if let Surface::Cone { frame, r, semi_angle } = &b.face(f).surface {
            let t = semi_angle.tan();
            if t.abs() < 1e-9 {
                continue;
            }
            let apex = frame.o - frame.z * (r / t);
            if !apex.x.is_finite() {
                return None;
            }
            lo = Vec3::new(lo.x.min(apex.x), lo.y.min(apex.y), lo.z.min(apex.z));
            hi = Vec3::new(hi.x.max(apex.x), hi.y.max(apex.y), hi.z.max(apex.z));
        }
    }
    let pad = 1e-3 * (hi - lo).len() + 1e-6;
    (lo.x.is_finite() && hi.x.is_finite()).then(|| (lo - Vec3::new(pad, pad, pad), hi + Vec3::new(pad, pad, pad)))
}

fn in_box(p: Vec3, (lo, hi): (Vec3, Vec3)) -> bool {
    p.x >= lo.x && p.y >= lo.y && p.z >= lo.z && p.x <= hi.x && p.y <= hi.y && p.z <= hi.z
}

/// Is the void shell `void` (first vertex `first`) inside the closed shell `host`? A point outside the host's sure box is
/// outside. Otherwise the void's points are tried in turn (`first`, then [`shell_probes`], built once per void in
/// `probes`) until one lies clearly (beyond [`SIDE_CUTOFF`]) off the host, whose nearest-feature side then decides; a
/// void whose points all lie within the cutoff (a cavity a hair under the skin) is judged by its farthest point's side,
/// and the winding number (at a capped resolution: on the surface it never converges) only when that point touches.
fn void_inside(b: &Body, host: &[FaceId], host_box: Option<(Vec3, Vec3)>, void: &[FaceId], first: Vec3, probes: &mut Option<Vec<Vec3>>) -> bool {
    if host_box.is_some_and(|bx| !in_box(first, bx)) {
        return false;
    }
    let mut best: Option<(f64, f64, Vec3)> = None;
    let mut judge = |q: Vec3| -> Option<bool> {
        let (d, side) = nearest_feature_in(b, host, q)?;
        if d > SIDE_CUTOFF {
            return Some(side < 0.0);
        }
        if best.is_none_or(|(bd, _, _)| d > bd) {
            best = Some((d, side, q));
        }
        None
    };
    if let Some(r) = judge(first) {
        return r;
    }
    for &q in probes.get_or_insert_with(|| shell_probes(b, void)).iter() {
        if let Some(r) = judge(q) {
            return r;
        }
    }
    match best {
        Some((d, side, _)) if d > 1e-7 => side < 0.0,
        Some((_, _, q)) => winding_number_upto(b, host, q, 4).0 > 0.5,
        None => winding_number_upto(b, host, first, 4).0 > 0.5,
    }
}

fn rebuild_lumps_impl(b: &mut Body, keep: Membership) {
    let comps = components(b);
    // each component's lump before the rebuild: the lump of its first face's shell, when that is alive (`Own`), or the
    // source lump the caller gives (`Given`)
    let old_lump: Vec<Option<usize>> = comps
        .iter()
        .map(|c| match keep {
            Membership::None => None,
            Membership::Own => {
                let s = b.face(c[0]).shell;
                (s.idx() < b.shells.len() && b.shell(s).alive).then(|| b.shell(s).lump).filter(|l| l.idx() < b.lumps.len() && b.lump(*l).alive).map(|l| l.idx())
            }
            Membership::Given(k) => k.get(c[0].idx()).copied().flatten(),
        })
        .collect();
    let trust = matches!(keep, Membership::Given(_));
    for s in &mut b.shells {
        s.alive = false;
        s.faces.clear();
    }
    for l in &mut b.lumps {
        l.alive = false;
        l.shells.clear();
    }
    // a lone component gets its own lump whatever its orientation (a void
    // shell with no host also opens a fresh lump): skip the volume integral
    let vols: Vec<f64> = if comps.len() == 1 { vec![0.0] } else { comps.iter().map(|c| shell_volume(b, c)).collect() };
    let mut shell_of: Vec<Option<ShellId>> = vec![None; comps.len()];
    let mut lump_of_shell: Vec<(ShellId, LumpId, f64, usize)> = vec![];
    for (i, c) in comps.iter().enumerate() {
        if vols[i] >= 0.0 {
            let l = b.add_lump();
            let s = b.add_shell(l);
            for &f in c {
                b.faces[f.idx()].shell = s;
            }
            b.shells[s.idx()].faces = c.clone();
            shell_of[i] = Some(s);
            lump_of_shell.push((s, l, vols[i], i));
        }
    }
    let mut boxes: Vec<Option<Option<(Vec3, Vec3)>>> = vec![None; comps.len()];
    for (i, c) in comps.iter().enumerate() {
        if vols[i] >= 0.0 {
            continue;
        }
        let first = b.vertex(b.coedge_start(b.lp(b.face(c[0]).loops[0]).coedges[0])).p;
        let mut probes = None;
        let mut inside = |b: &Body, j: usize| {
            let bx = *boxes[j].get_or_insert_with(|| sure_box(b, &comps[j]));
            void_inside(b, &comps[j], bx, c, first, &mut probes)
        };
        let own = old_lump[i].and_then(|ol| {
            let same: Vec<&(ShellId, LumpId, f64, usize)> = lump_of_shell.iter().filter(|(_, _, _, j)| old_lump[*j] == Some(ol)).collect();
            if trust && same.len() == 1 {
                return Some(same[0].1);
            }
            same.into_iter().filter(|(_, _, _, j)| inside(b, *j)).min_by(|a, b2| a.2.total_cmp(&b2.2)).map(|x| x.1)
        });
        let host = own.or_else(|| lump_of_shell.iter().filter(|(_, _, _, j)| inside(b, *j)).min_by(|a, b2| a.2.total_cmp(&b2.2)).map(|x| x.1));
        let l = host.unwrap_or_else(|| b.add_lump());
        let s = b.add_shell(l);
        for &f in c {
            b.faces[f.idx()].shell = s;
        }
        b.shells[s.idx()].faces = c.clone();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::make::tests::{box_body, rect};
    use crate::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
    use ck_geom::{Frame, Vec2};

    /// A point on the axis of a big thin tube (radius 8190, wall 12, 2083 long: the crash fuzz's `case_175`) needs the finest
    /// quadrature; once the work budget has run out the winding number stops at the coarsest (its callers then report the
    /// budget instead of using it).
    #[test]
    fn winding_number_stops_refining_when_the_budget_runs_out() {
        let v = Vec2::new;
        let (r0, r1, h) = (8190.0, 8202.0, 2083.0);
        let pts = [v(r0, 0.0), v(r1, 0.0), v(r1, h), v(r0, h)];
        let outer = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(["e1", "e2", "e3", "e4"][i], pts[i], pts[(i + 1) % 4])).collect());
        let p = Profile::new(Frame::identity(), vec![ProfileRegion { outer, holes: vec![] }]);
        let b = crate::make::revolve::revolve("F2", &p, Vec3::ZERO, Vec3::Y, 0.0, std::f64::consts::TAU).unwrap();
        let faces: Vec<FaceId> = b.face_ids().collect();
        let q = Vec3::new(0.0, 15.0, 0.0);
        let (w, res) = winding_number_res(&b, &faces, q);
        assert!(w.abs() < 0.1 && res > 1, "{w} at {res}");
        fn fast_clock() -> f64 {
            thread_local! { static T: std::cell::Cell<f64> = const { std::cell::Cell::new(0.0) }; }
            T.with(|t| {
                t.set(t.get() + 1000.0);
                t.get()
            })
        }
        std::thread::spawn(move || {
            ck_core::budget::set_clock(fast_clock);
            let _s = ck_core::budget::Scope::start(ck_core::budget::Which::Feature, Some(1.0));
            assert_eq!(winding_number_res(&b, &faces, q).1, 1);
        })
        .join()
        .unwrap();
    }

    #[test]
    fn classify_box() {
        let b = box_body(); // x 0..40, y 0..10, z -20..0
        assert_eq!(classify(&b, Vec3::new(20.0, 5.0, -10.0), 1e-6), Containment::Inside);
        assert_eq!(classify(&b, Vec3::new(39.9, 9.9, -0.1), 1e-6), Containment::Inside);
        assert_eq!(classify(&b, Vec3::new(41.0, 5.0, -10.0), 1e-6), Containment::Outside);
        assert_eq!(classify(&b, Vec3::new(20.0, 10.0, -10.0), 1e-6), Containment::On);
    }

    #[test]
    fn classify_holed_cylinder_part() {
        let fr = Frame::identity();
        let circ = ProfileLoop::new(vec![ProfileSeg::circle("c", Vec2::new(20.0, 10.0), 5.0).reversed()]);
        let p = Profile::new(fr, vec![ProfileRegion { outer: rect(["a", "b", "c", "d"], 0.0, 0.0, 40.0, 20.0), holes: vec![circ] }]);
        let b = extrude("F2", &p, ExtrudeOpts::blind(10.0)).unwrap();
        assert_eq!(classify(&b, Vec3::new(20.0, 10.0, 5.0), 1e-6), Containment::Outside);
        assert_eq!(classify(&b, Vec3::new(20.0, 16.0, 5.0), 1e-6), Containment::Inside);
    }

    #[test]
    fn classify_near_boundary() {
        use Containment::*;
        let b = box_body(); // x 0..40, y 0..10, z -20..0
        let fr = Frame::identity();
        let circ = ProfileLoop::new(vec![ProfileSeg::circle("c", Vec2::new(20.0, 10.0), 5.0).reversed()]);
        let p = Profile::new(fr, vec![ProfileRegion { outer: rect(["a", "b", "c", "d"], 0.0, 0.0, 40.0, 20.0), holes: vec![circ] }]);
        let h = extrude("F2", &p, ExtrudeOpts::blind(10.0)).unwrap(); // hole r5 at (20,10), z 0..10
        for d in [1e-2, 1e-3, 1e-4, 1e-5, 1e-6 * 5.0] {
            // box: near faces, an edge, a corner
            assert_eq!(classify(&b, Vec3::new(20.0, 10.0 - d, -10.0), 1e-6), Inside, "face in {d}");
            assert_eq!(classify(&b, Vec3::new(20.0, 10.0 + d, -10.0), 1e-6), Outside, "face out {d}");
            assert_eq!(classify(&b, Vec3::new(40.0 - d, 10.0 - d, -10.0), 1e-6), Inside, "edge in {d}");
            assert_eq!(classify(&b, Vec3::new(40.0 + d, 10.0 + d, -10.0), 1e-6), Outside, "edge out {d}");
            assert_eq!(classify(&b, Vec3::new(40.0 + d, 10.0 - d, -10.0), 1e-6), Outside, "edge side {d}");
            assert_eq!(classify(&b, Vec3::new(40.0 - d, 10.0 - d, -d), 1e-6), Inside, "corner in {d}");
            assert_eq!(classify(&b, Vec3::new(40.0 + d, 10.0 + d, d), 1e-6), Outside, "corner out {d}");
            // holed block: near the cylinder wall and its rim
            assert_eq!(classify(&h, Vec3::new(25.0 + d, 10.0, 5.0), 1e-6), Inside, "wall in {d}");
            assert_eq!(classify(&h, Vec3::new(25.0 - d, 10.0, 5.0), 1e-6), Outside, "wall out {d}");
            assert_eq!(classify(&h, Vec3::new(20.0, 15.0 + d, 10.0 - d), 1e-6), Inside, "rim in {d}");
            assert_eq!(classify(&h, Vec3::new(20.0, 15.0 - d, 10.0 - d), 1e-6), Outside, "rim out {d}");
        }
        // sphere r10 (one face, seam + poles)
        let semi = ProfileLoop::new(vec![
            ProfileSeg::arc("e1", Vec2::ZERO, Vec2::new(0.0, -10.0), Vec2::new(0.0, 10.0)),
            ProfileSeg::line("e2", Vec2::new(0.0, 10.0), Vec2::new(0.0, -10.0)),
        ]);
        let sp = crate::make::revolve::revolve(
            "F2",
            &Profile::new(fr, vec![ProfileRegion { outer: semi, holes: vec![] }]),
            Vec3::ZERO,
            Vec3::Y,
            0.0,
            std::f64::consts::TAU,
        )
        .unwrap();
        for (d, dir) in [(1e-3, Vec3::new(1.0, 2.0, 3.0)), (1e-5, Vec3::new(-1.0, 0.0, 0.0)), (1e-4, Vec3::new(0.0, 1.0, 1e-9))] {
            let u = dir.normalize();
            assert_eq!(classify(&sp, u * (10.0 - d), 1e-6), Inside, "sphere in {d}");
            assert_eq!(classify(&sp, u * (10.0 + d), 1e-6), Outside, "sphere out {d}");
        }
        assert_eq!(classify(&b, Vec3::new(40.0, 10.0, -10.0), 1e-6), On);
        assert_eq!(classify(&b, Vec3::new(40.0, 10.0, 0.0), 1e-6), On);
        assert_eq!(classify(&h, Vec3::new(25.0, 10.0, 5.0), 1e-6), On);
        assert_eq!(classify(&b, Vec3::new(20.0, 10.0 + 5e-7, -10.0), 1e-6), On);
    }

    #[test]
    fn lumps_from_components() {
        let fr = Frame::identity();
        let p = Profile::new(
            fr,
            vec![
                ProfileRegion { outer: rect(["a0", "a1", "a2", "a3"], 0.0, 0.0, 10.0, 10.0), holes: vec![] },
                ProfileRegion { outer: rect(["b0", "b1", "b2", "b3"], 20.0, 0.0, 30.0, 10.0), holes: vec![] },
            ],
        );
        let mut b = extrude("F2", &p, ExtrudeOpts::blind(5.0)).unwrap();
        assert_eq!(components(&b).len(), 2);
        rebuild_lumps(&mut b);
        assert_eq!(b.num_lumps(), 2);
        assert_eq!(b.lump_index(b.face_lump(FaceId(7))), 1);
    }

    /// Two bodies written out together: a block with a cubic void, and a small block overlapping the void. The plain
    /// rule gives the void to the smallest positive shell around it (the small block); the session's own lumps keep it in
    /// the big block, so neither body's volume changes.
    #[test]
    fn a_void_stays_in_its_own_body_when_another_body_overlaps_it() {
        let cube = |a: f64, s: f64| {
            let fr = Frame { o: Vec3::new(0.0, 0.0, a), x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
            let p = Profile::new(fr, vec![ProfileRegion { outer: rect(["e0", "e1", "e2", "e3"], a, a, a + s, a + s), holes: vec![] }]);
            extrude("F1", &p, ExtrudeOpts::blind(s)).unwrap()
        };
        let mut block = cube(0.0, 10.0);
        let mut void = cube(4.0, 2.0);
        for f in void.face_ids().collect::<Vec<_>>() {
            crate::orient::flip_face(&mut void, f);
        }
        block.append(&void);
        rebuild_lumps(&mut block);
        assert_eq!(block.num_lumps(), 1);
        let lump_volumes = |b: &Body| -> Vec<f64> { b.lump_ids().map(|l| signed_volume(b, &crate::mass::lump_faces(b, l)).abs()).collect() };
        let v_block = lump_volumes(&block)[0];
        assert!((v_block - 992.0).abs() < 1e-6, "{v_block}");
        let mut two = block.clone();
        two.append(&cube(3.5, 3.0));
        let mut plain = two.clone();
        rebuild_lumps(&mut plain);
        let mut kept = two.clone();
        rebuild_lumps_keeping_voids(&mut kept);
        let (vp, vk) = (lump_volumes(&plain), lump_volumes(&kept));
        // the plain rule moves the void into the small block (so the test exercises the case)
        assert!(vp.iter().any(|v| (v - 1000.0).abs() < 1e-6), "{vp:?}");
        assert_eq!(vk.len(), 2);
        assert!(vk.iter().any(|v| (v - 992.0).abs() < 1e-6) && vk.iter().any(|v| (v - 27.0).abs() < 1e-6), "{vk:?}");
    }

    /// A block (x 0..40, y 0..20, z 0..10) with a sealed cavity of `size` at `at`, built as the two bodies' faces (the
    /// cavity's faces flipped) in one shell; the lumps are not built yet.
    fn block_with_cavity(at: Vec3, size: Vec3) -> Body {
        let cuboid = |o: Vec3, s: Vec3| {
            let fr = Frame { o: Vec3::new(0.0, 0.0, o.z), x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
            let p = Profile::new(fr, vec![ProfileRegion { outer: rect(["e0", "e1", "e2", "e3"], o.x, o.y, o.x + s.x, o.y + s.y), holes: vec![] }]);
            extrude("F1", &p, ExtrudeOpts::blind(s.z)).unwrap()
        };
        let mut block = cuboid(Vec3::ZERO, Vec3::new(40.0, 20.0, 10.0));
        let mut void = cuboid(at, size);
        for f in void.face_ids().collect::<Vec<_>>() {
            crate::orient::flip_face(&mut void, f);
        }
        block.append(&void);
        block
    }

    fn lump_volumes(b: &Body) -> Vec<f64> {
        b.lump_ids().map(|l| signed_volume(b, &crate::mass::lump_faces(b, l))).collect()
    }

    /// A cavity sealed by walls 2e-5 thick (every vertex of it a hair under the skin, closer than the cut-off of the
    /// nearest-feature test) stays in its block: a point inside one of its faces is far enough off the skin to decide,
    /// without the winding number, which never converges on the surface.
    #[test]
    fn a_cavity_a_hair_under_the_skin_stays_in_its_block_and_is_placed_fast() {
        let t = 2e-5;
        for (at, size, inner) in [
            // thin top and bottom walls: the side faces' interior points decide
            (Vec3::new(10.0, 5.0, t), Vec3::new(20.0, 10.0, 10.0 - 2.0 * t), 20.0 * 10.0 * (10.0 - 2.0 * t)),
            // thin walls on every side: no point of the cavity is beyond the cut-off from the skin
            (Vec3::new(t, t, t), Vec3::new(40.0 - 2.0 * t, 20.0 - 2.0 * t, 10.0 - 2.0 * t), (40.0 - 2.0 * t) * (20.0 - 2.0 * t) * (10.0 - 2.0 * t)),
            // an ordinary cavity
            (Vec3::new(10.0, 5.0, 2.0), Vec3::new(20.0, 10.0, 6.0), 1200.0),
        ] {
            let mut b = block_with_cavity(at, size);
            let clock = std::time::Instant::now();
            rebuild_lumps(&mut b);
            let dt = clock.elapsed().as_secs_f64();
            assert_eq!(b.num_lumps(), 1, "{size:?}");
            let v = lump_volumes(&b)[0];
            assert!((v - (8000.0 - inner)).abs() < 1e-6 * 8000.0, "{size:?}: {v}");
            assert!(dt < 0.5, "{size:?}: {dt} s");
            let mut kept = b.clone();
            rebuild_lumps_keeping_voids(&mut kept);
            assert_eq!(lump_volumes(&kept), lump_volumes(&b));
        }
    }

    /// A body copied from lumps that were right keeps its void with its own block even where the plain rule would hand
    /// it to a smaller body that overlaps it, and a void whose source lump has no outer shell is still placed.
    #[test]
    fn given_membership_keeps_a_void_with_its_own_lump() {
        let mut two = block_with_cavity(Vec3::new(10.0, 5.0, 2.0), Vec3::new(20.0, 10.0, 6.0));
        let n_block = two.num_faces();
        let fr = Frame { o: Vec3::new(0.0, 0.0, 1.0), x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
        let p = Profile::new(fr, vec![ProfileRegion { outer: rect(["e0", "e1", "e2", "e3"], 8.0, 3.0, 32.0, 17.0), holes: vec![] }]);
        two.append(&extrude("F2", &p, ExtrudeOpts::blind(8.0)).unwrap());
        let mut plain = two.clone();
        rebuild_lumps(&mut plain);
        assert!(lump_volumes(&plain).iter().any(|v| (v - (24.0 * 14.0 * 8.0 - 1200.0)).abs() < 1e-6), "{:?}", lump_volumes(&plain));
        let key: Vec<Option<usize>> = (0..two.faces.len()).map(|i| Some(usize::from(i >= n_block))).collect();
        let mut given = two.clone();
        rebuild_lumps_with_membership(&mut given, &key);
        let v = lump_volumes(&given);
        assert!(v.len() == 2 && (v[0] - 6800.0).abs() < 1e-6 && (v[1] - 2688.0).abs() < 1e-6, "{v:?}");
        // the void's source lump has no outer shell here: it goes to the smallest shell around it, as before
        let key: Vec<Option<usize>> = (0..two.faces.len()).map(|i| Some(if i < 6 { 0 } else if i < n_block { 2 } else { 1 })).collect();
        let mut odd = two.clone();
        rebuild_lumps_with_membership(&mut odd, &key);
        assert_eq!(lump_volumes(&odd), lump_volumes(&plain));
    }

    /// An imported pointed cone whose side face closes at the apex without a vertex there (its one loop is the base
    /// circle): the face's boundary box is the base disc's, flat, yet the face reaches the apex. The sure box must hold
    /// the apex, or a void up in the cone (whose first point lies above the base) is rejected from its host unseen.
    #[test]
    fn sure_box_of_a_cone_face_without_an_apex_vertex_holds_the_apex() {
        use ck_geom::surface::Surface;
        use crate::body::FaceName;
        // base circle radius 10 in the plane y = 0, apex at y = 30 (the frame's z points down the axis, as a revolve
        // about +y makes it)
        let fr = Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Z, z: -Vec3::Y };
        let mut b = Body::new();
        let l = b.add_lump();
        let sh = b.add_shell(l);
        let v = b.add_vertex(Vec3::new(10.0, 0.0, 0.0));
        let circle = b.add_edge(Curve::Circle { frame: fr, r: 10.0 }, 0.0, std::f64::consts::TAU, v, v);
        let base = b.add_face(sh, Surface::Plane { frame: fr }, true, FaceName::cap("F", 0, None));
        let lb = b.add_loop(base);
        b.add_coedge(lb, circle, false, None);
        let side = b.add_face(sh, Surface::Cone { frame: fr, r: 10.0, semi_angle: (10.0f64 / 30.0).atan() }, true, FaceName::side("F", "s"));
        let ls = b.add_loop(side);
        b.add_coedge(ls, circle, true, None);
        let faces = vec![base, side];
        let bx = sure_box(&b, &faces).expect("a ruled shell has a sure box");
        for p in [Vec3::new(0.0, 29.0, 0.0), Vec3::new(0.0, 30.0, 0.0), Vec3::new(1.0, 20.0, -1.0)] {
            assert!(in_box(p, bx), "{p:?} outside the sure box {bx:?}");
        }
        // a cylinder face keeps its plain boundary box
        let mut c = Body::new();
        let l = c.add_lump();
        let sh = c.add_shell(l);
        let v = c.add_vertex(Vec3::new(10.0, 0.0, 0.0));
        let e = c.add_edge(Curve::Circle { frame: fr, r: 10.0 }, 0.0, std::f64::consts::TAU, v, v);
        let f = c.add_face(sh, Surface::Cylinder { frame: fr, r: 10.0 }, true, FaceName::side("F", "c"));
        let lp = c.add_loop(f);
        c.add_coedge(lp, e, false, None);
        let (lo, hi) = sure_box(&c, &[f]).unwrap();
        assert!(hi.y - lo.y < 1.0, "{lo:?} {hi:?}");
    }

    /// Sphere of radius 10 about the origin (one face with a seam and two poles), revolved about +y.
    fn sphere10() -> Body {
        let semi = ProfileLoop::new(vec![
            ProfileSeg::arc("e1", Vec2::ZERO, Vec2::new(0.0, -10.0), Vec2::new(0.0, 10.0)),
            ProfileSeg::line("e2", Vec2::new(0.0, 10.0), Vec2::new(0.0, -10.0)),
        ]);
        let p = Profile::new(Frame::identity(), vec![ProfileRegion { outer: semi, holes: vec![] }]);
        crate::make::revolve::revolve("F2", &p, Vec3::ZERO, Vec3::Y, 0.0, std::f64::consts::TAU).unwrap()
    }

    /// Both classify paths (the far-point shortcuts on and off) give `want`.
    #[track_caller]
    fn both(b: &Body, q: Vec3, tol: f64, want: Containment, what: &str) {
        assert_eq!(classify_with(b, q, tol, true), want, "fast: {what} {q:?}");
        assert_eq!(classify_with(b, q, tol, false), want, "exact: {what} {q:?}");
    }

    /// Points 1e-3, 1e-6 and 1e-9 off a sphere, inside and out, in directions across the face, by the seam and by the
    /// poles: the nearest feature is the face point (not the seam, whose side is wrong across the sphere), and far
    /// points are certified only when no face crosses the way to the feature.
    #[test]
    fn classify_a_sphere_at_tiny_offsets() {
        use Containment::*;
        let sp = sphere10();
        let dirs = [
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(-1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 1e-9),
            Vec3::new(0.0, -1.0, 0.0),
            Vec3::new(0.3, -0.2, -0.9),
            Vec3::new(1.0, 0.0, 1e-7),
            Vec3::new(1.0, 0.0, -1e-7),
            Vec3::new(-0.5, 0.5, 0.0),
        ];
        for dir in dirs {
            let u = dir.normalize();
            for d in [1e-3, 1e-6, 1e-9] {
                let tol = d * 1e-2;
                both(&sp, u * (10.0 - d), tol, Inside, &format!("in {d}"));
                both(&sp, u * (10.0 + d), tol, Outside, &format!("out {d}"));
                let n = nearest_in(&sp, &sp.face_ids().collect::<Vec<_>>(), u * (10.0 + d)).unwrap();
                assert!((n.d - d).abs() < 1e-9 + 1e-6 * d, "{dir:?} {d}: nearest at {} ({:?})", n.d, n.feat);
            }
            // far points: inside near the centre, outside well away
            both(&sp, u * 3.0, 1e-6, Inside, "centre");
            both(&sp, u * 25.0, 1e-6, Outside, "far out");
        }
    }

    /// A box x 0..40, y 0..10, z -20..0: far points by a face, an edge and a corner are certified from the nearest
    /// feature (no winding number); a point in the plane of a face beyond its edge (a grazing direction) is not, and
    /// both paths agree everywhere.
    #[test]
    fn far_points_by_a_face_edge_and_corner_of_a_box() {
        use Containment::*;
        let b = box_body();
        let faces: Vec<FaceId> = b.face_ids().collect();
        let certain = |q: Vec3| far_side_certain(&b, &faces, q, &nearest_in(&b, &faces, q).unwrap(), 1e-6);
        for (q, want) in [
            (Vec3::new(20.0, 15.0, -10.0), Outside),
            (Vec3::new(45.0, 15.0, -10.0), Outside),
            (Vec3::new(45.0, 15.0, 5.0), Outside),
            (Vec3::new(-3.0, -4.0, 6.0), Outside),
            (Vec3::new(20.0, 5.0, -10.0), Inside),
            (Vec3::new(36.0, 6.0, -10.0), Inside),
            (Vec3::new(36.0, 6.0, -4.0), Inside),
        ] {
            both(&b, q, 1e-6, want, "box");
            assert!(certain(q), "{q:?} not certified");
        }
        // in the plane of the top face (y = 10), beyond the x = 40 edge: the top face's normal is square to the way to
        // the edge, so the side is left to the winding number
        let q = Vec3::new(45.0, 10.0, -10.0);
        both(&b, q, 1e-6, Outside, "grazing");
        assert!(!certain(q));
    }

    /// A thin plate (0.01 thick): a point above it whose nearest feature were taken on the far (bottom) side of the
    /// wall is refused, because the top face crosses the way to it; the real nearest feature is certified. Points in and
    /// by the wall classify alike on both paths.
    #[test]
    fn a_feature_on_the_far_side_of_a_thin_wall_is_refused() {
        use Containment::*;
        let fr = Frame::identity();
        let p = Profile::new(fr, vec![ProfileRegion { outer: rect(["a", "b", "c", "d"], 0.0, 0.0, 40.0, 20.0), holes: vec![] }]);
        let plate = extrude("F2", &p, ExtrudeOpts::blind(0.01)).unwrap(); // z 0..0.01
        let faces: Vec<FaceId> = plate.face_ids().collect();
        let q = Vec3::new(20.0, 10.0, 3.0);
        let real = nearest_in(&plate, &faces, q).unwrap();
        assert!((real.d - 2.99).abs() < 1e-9 && far_side_certain(&plate, &faces, q, &real, 1e-6));
        let bottom = faces.iter().copied().find(|&f| plate.face(f).surface.closest_point(Vec3::new(20.0, 10.0, -1.0)).2.z.abs() < 1e-12).unwrap();
        let pb = Vec3::new(20.0, 10.0, 0.0);
        let wrong = Nearest { d: q.dist(pb), side: (q - pb).dot(normal_at(&plate, bottom, pb)), p: pb, feat: Feat::Face(bottom) };
        assert!(wrong.side < 0.0, "the far side reads inside");
        assert!(!far_side_certain(&plate, &faces, q, &wrong, 1e-6));
        for (q, want) in [
            (Vec3::new(20.0, 10.0, 0.005), Inside),
            (Vec3::new(20.0, 10.0, 0.0101), Outside),
            (Vec3::new(20.0, 10.0, -0.0001), Outside),
            (Vec3::new(20.0, 10.0, 3.0), Outside),
            (Vec3::new(20.0, 10.0, -3.0), Outside),
            (Vec3::new(39.99, 19.99, 0.005), Inside),
            (Vec3::new(40.5, 10.0, 0.005), Outside),
        ] {
            both(&plate, q, 1e-6, want, "plate");
        }
    }

    /// A U-shaped block (x 0..30, y 0..20, notch x 10..20 above y 5), z 0..10: far points in the notch, beside the
    /// arms, in the arms and at the reflex edges of the notch's floor, inside and out.
    #[test]
    fn far_points_about_a_non_convex_block() {
        use Containment::*;
        let v = Vec2::new;
        let pts = [v(0.0, 0.0), v(30.0, 0.0), v(30.0, 20.0), v(20.0, 20.0), v(20.0, 5.0), v(10.0, 5.0), v(10.0, 20.0), v(0.0, 20.0)];
        let tags = ["e0", "e1", "e2", "e3", "e4", "e5", "e6", "e7"];
        let outer = ProfileLoop::new((0..8).map(|i| ProfileSeg::line(tags[i], pts[i], pts[(i + 1) % 8])).collect());
        let u = extrude("F2", &Profile::new(Frame::identity(), vec![ProfileRegion { outer, holes: vec![] }]), ExtrudeOpts::blind(10.0)).unwrap();
        let faces: Vec<FaceId> = u.face_ids().collect();
        for (q, want) in [
            (Vec3::new(15.0, 15.0, 5.0), Outside),
            (Vec3::new(15.0, 7.0, 5.0), Outside),
            // by the reflex edge of the notch floor, outside (nearest: a face) and inside (nearest: the edge)
            (Vec3::new(12.0, 7.0, 5.0), Outside),
            (Vec3::new(15.0, 25.0, 5.0), Outside),
            (Vec3::new(35.0, 15.0, 5.0), Outside),
            (Vec3::new(5.0, 15.0, 5.0), Inside),
            (Vec3::new(25.0, 10.0, 5.0), Inside),
            (Vec3::new(15.0, 2.5, 5.0), Inside),
            (Vec3::new(8.0, 3.0, 5.0), Inside),
        ] {
            both(&u, q, 1e-6, want, "U");
            let n = nearest_in(&u, &faces, q).unwrap();
            if far_side_certain(&u, &faces, q, &n, 1e-6) {
                assert_eq!(n.side < 0.0, want == Inside, "{q:?}");
            }
        }
    }

    /// A body of three shells (two boxes and a sphere): the sure box of the sphere's shell is the sphere's, not its seam
    /// curve's (the edge box is a flat half disc), so a point inside the sphere off the seam's plane is still inside;
    /// points outside every shell's box are outside, points between the parts are outside.
    #[test]
    fn classify_a_body_of_several_shells() {
        use Containment::*;
        let cuboid = |o: Vec3, sz: Vec3| {
            let fr = Frame { o: Vec3::new(0.0, 0.0, o.z), x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
            let p = Profile::new(fr, vec![ProfileRegion { outer: rect(["e0", "e1", "e2", "e3"], o.x, o.y, o.x + sz.x, o.y + sz.y), holes: vec![] }]);
            extrude("F1", &p, ExtrudeOpts::blind(sz.z)).unwrap()
        };
        let mut b = cuboid(Vec3::new(30.0, 0.0, 0.0), Vec3::new(10.0, 10.0, 10.0));
        b.append(&cuboid(Vec3::new(-40.0, -5.0, -5.0), Vec3::new(10.0, 10.0, 10.0)));
        b.append(&sphere10());
        rebuild_lumps(&mut b);
        assert_eq!(b.num_lumps(), 3);
        let groups = shell_groups(&b, &b.face_ids().collect::<Vec<_>>());
        assert_eq!(groups.len(), 3);
        assert!(groups.iter().all(|(_, bx)| bx.is_some()));
        for (q, want) in [
            (Vec3::new(0.0, 0.0, 5.0), Inside),
            (Vec3::new(3.0, -4.0, -6.0), Inside),
            (Vec3::new(35.0, 5.0, 5.0), Inside),
            (Vec3::new(-35.0, 0.0, 0.0), Inside),
            (Vec3::new(20.0, 0.0, 0.0), Outside),
            (Vec3::new(0.0, 0.0, 30.0), Outside),
            (Vec3::new(9.0, 9.0, 9.0), Outside),
            (Vec3::new(100.0, 0.0, 0.0), Outside),
        ] {
            both(&b, q, 1e-6, want, "shells");
        }
    }

    /// A lattice of points around and through several bodies (a holed plate, a U-shaped block, a sphere, three shells),
    /// near and far, on and off the planes of faces: the far-point shortcuts give exactly the answer of the full winding
    /// integral over every face at every point, and the lattice reaches both the certified and the exterior paths.
    #[test]
    fn far_shortcuts_agree_with_the_full_winding_integral_on_a_lattice() {
        let v = Vec2::new;
        let holed = {
            let circ = ProfileLoop::new(vec![ProfileSeg::circle("c", Vec2::new(20.0, 10.0), 5.0).reversed()]);
            let p = Profile::new(Frame::identity(), vec![ProfileRegion { outer: rect(["a", "b", "c", "d"], 0.0, 0.0, 40.0, 20.0), holes: vec![circ] }]);
            extrude("F2", &p, ExtrudeOpts::blind(10.0)).unwrap()
        };
        let u = {
            let pts = [v(0.0, 0.0), v(30.0, 0.0), v(30.0, 20.0), v(20.0, 20.0), v(20.0, 5.0), v(10.0, 5.0), v(10.0, 20.0), v(0.0, 20.0)];
            let tags = ["e0", "e1", "e2", "e3", "e4", "e5", "e6", "e7"];
            let outer = ProfileLoop::new((0..8).map(|i| ProfileSeg::line(tags[i], pts[i], pts[(i + 1) % 8])).collect());
            extrude("F2", &Profile::new(Frame::identity(), vec![ProfileRegion { outer, holes: vec![] }]), ExtrudeOpts::blind(10.0)).unwrap()
        };
        let shells = {
            let fr = Frame { o: Vec3::new(0.0, 0.0, 0.0), x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
            let p = Profile::new(fr, vec![ProfileRegion { outer: rect(["e0", "e1", "e2", "e3"], 30.0, 0.0, 40.0, 10.0), holes: vec![] }]);
            let mut b = extrude("F1", &p, ExtrudeOpts::blind(10.0)).unwrap();
            b.append(&sphere10());
            rebuild_lumps(&mut b);
            b
        };
        let (mut certified, mut exterior, mut total) = (0usize, 0usize, 0usize);
        for (name, b) in [("holed plate", &holed), ("U block", &u), ("sphere", &sphere10()), ("shells", &shells)] {
            let faces: Vec<FaceId> = b.face_ids().collect();
            let (lo, hi) = b.bbox();
            let (lo, hi) = (lo - (hi - lo) * 0.6, hi + (hi - lo) * 0.6);
            let groups = shell_groups(b, &faces);
            let n = 7;
            for i in 0..n {
                for j in 0..n {
                    for k in 0..n {
                        // (an irrational-ish jitter keeps lattice points off the faces' planes and edges)
                        let t = |a: usize, s: f64| (a as f64 + 0.5 + 0.037 * s) / n as f64;
                        let q = Vec3::new(
                            lo.x + (hi.x - lo.x) * t(i, 1.0),
                            lo.y + (hi.y - lo.y) * t(j, 2.0),
                            lo.z + (hi.z - lo.z) * t(k, 3.0),
                        );
                        let fast = classify_with(b, q, 1e-6, true);
                        let exact = classify_with(b, q, 1e-6, false);
                        assert_eq!(fast, exact, "{name} {q:?}");
                        total += 1;
                        if groups.iter().all(|(_, bx)| bx.is_some_and(|bx| !in_box_padded(q, bx, 1e-6))) {
                            exterior += 1;
                        } else if let Some(nr) = nearest_in(b, &faces, q) {
                            let (blo, bhi) = b.bbox();
                            if nr.d >= 0.01 * (bhi - blo).len() && far_side_certain(b, &faces, q, &nr, 1e-6) {
                                certified += 1;
                            }
                        }
                    }
                }
            }
        }
        eprintln!("lattice: {total} points, {exterior} exterior, {certified} certified far");
        assert!(certified > 0 && exterior > 0, "{certified} certified, {exterior} exterior of {total}");
    }

    /// Box of edge and face: a sure box holds every sample of its face (a sphere face holds its whole sphere; a cone
    /// face its apex), and the surface lower bound never exceeds the true distance.
    #[test]
    fn sure_boxes_and_lower_bounds_hold_their_faces() {
        let sp = sphere10();
        for f in sp.face_ids() {
            let bx = face_sure_box(&sp, f).unwrap();
            for p in [Vec3::new(0.0, 0.0, 10.0), Vec3::new(0.0, 0.0, -10.0), Vec3::new(-10.0, 0.0, 0.0), Vec3::new(0.0, 10.0, 0.0)] {
                assert!(in_box_padded(p, bx, 1e-9), "{p:?} {bx:?}");
            }
        }
        use ck_geom::surface::Surface;
        let fr = Frame { o: Vec3::new(1.0, 2.0, 3.0), x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
        let surfs = [
            Surface::Plane { frame: fr },
            Surface::Sphere { frame: fr, r: 4.0 },
            Surface::Cylinder { frame: fr, r: 4.0 },
            Surface::Cone { frame: fr, r: 4.0, semi_angle: 0.4 },
            Surface::Cone { frame: fr, r: 4.0, semi_angle: -0.7 },
            Surface::Torus { frame: fr, major: 5.0, minor: 1.5 },
        ];
        let qs = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(9.0, -3.0, 2.0), Vec3::new(1.0, 2.0, 30.0), Vec3::new(1.0, 2.0, -30.0), Vec3::new(4.0, 6.0, -1.0)];
        for s in &surfs {
            for &q in &qs {
                let lb = surface_lower_bound(s, q);
                // the true distance is at most that to any sampled surface point
                let mut dmin = f64::INFINITY;
                for i in 0..=96 {
                    for j in 0..=96 {
                        let (u, v) = (std::f64::consts::TAU * i as f64 / 96.0, -40.0 + 80.0 * j as f64 / 96.0);
                        let v = match s {
                            Surface::Sphere { .. } => -std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * j as f64 / 96.0,
                            Surface::Torus { .. } => std::f64::consts::TAU * j as f64 / 96.0,
                            Surface::Plane { .. } => -40.0 + 80.0 * i as f64 / 96.0 + 0.0 * u,
                            _ => v,
                        };
                        let uu = if matches!(s, Surface::Plane { .. }) { -40.0 + 80.0 * j as f64 / 96.0 } else { u };
                        dmin = dmin.min(s.eval(uu, v).dist(q));
                    }
                }
                assert!(lb <= dmin + 1e-9, "{} {q:?}: bound {lb} > {dmin}", s.kind());
            }
        }
        // a segment through a sphere meets it twice, one beside it never
        let s = Surface::Sphere { frame: fr, r: 4.0 };
        assert_eq!(segment_roots(&s, Vec3::new(-10.0, 2.0, 3.0), Vec3::new(10.0, 2.0, 3.0)).unwrap().len(), 2);
        assert!(segment_roots(&s, Vec3::new(-10.0, 9.0, 3.0), Vec3::new(10.0, 9.0, 3.0)).unwrap().is_empty());
        // both nappes of a cone count
        let c = Surface::Cone { frame: fr, r: 0.0 + 1e-9, semi_angle: 0.5 };
        let r = segment_roots(&c, Vec3::new(1.0, 2.0 - 5.0, 3.0 - 5.0), Vec3::new(1.0, 2.0 + 5.0, 3.0 - 5.0)).unwrap();
        assert_eq!(r.len(), 2, "{r:?}");
    }

    /// `CK_FAR_NEAREST=0` turns the far-point shortcuts off.
    #[test]
    fn the_far_switch_follows_its_environment_variable() {
        assert_eq!(far_shortcuts(), std::env::var("CK_FAR_NEAREST").map_or(true, |v| v != "0"));
    }

    /// A plate of n x n through holes (a stand-in for a big casting: many faces, two caps with many loops) and query
    /// points far from every face (on hole axes, between holes): the far-point shortcuts must answer as the exact path
    /// does, and much faster. Timing is printed, not asserted.
    #[test]
    fn far_points_of_a_many_holed_plate_are_classified_fast() {
        use Containment::*;
        let n = 8usize;
        let pitch = 100.0;
        let w = pitch * n as f64;
        let mut holes = vec![];
        for i in 0..n {
            for j in 0..n {
                let c = Vec2::new(pitch * (i as f64 + 0.5), pitch * (j as f64 + 0.5));
                holes.push(ProfileLoop::new(vec![ProfileSeg::circle(&format!("h{i}_{j}"), c, 30.0).reversed()]));
            }
        }
        let p = Profile::new(Frame::identity(), vec![ProfileRegion { outer: rect(["a", "b", "c", "d"], 0.0, 0.0, w, w), holes }]);
        let plate = extrude("F2", &p, ExtrudeOpts::blind(100.0)).unwrap(); // z 0..100
        let mut pts = vec![];
        for k in 0..8 {
            let (i, j) = (k % n, (k * 5 + 1) % n);
            let z = 20.0 + 7.0 * k as f64;
            pts.push((Vec3::new(pitch * (i as f64 + 0.5), pitch * (j as f64 + 0.5), z), Outside));
            if i + 1 < n && j + 1 < n {
                pts.push((Vec3::new(pitch * (i as f64 + 1.0), pitch * (j as f64 + 1.0), z), Inside));
            }
        }
        let faces: Vec<FaceId> = plate.face_ids().collect();
        let mut certified = 0;
        for &(q, _) in &pts {
            if far_side_certain(&plate, &faces, q, &nearest_in(&plate, &faces, q).unwrap(), 1e-6) {
                certified += 1;
            }
        }
        let t = std::time::Instant::now();
        for &(q, want) in &pts {
            assert_eq!(classify_with(&plate, q, 1e-6, true), want, "fast {q:?}");
        }
        let fast = t.elapsed().as_secs_f64();
        let t = std::time::Instant::now();
        for &(q, want) in &pts {
            assert_eq!(classify_with(&plate, q, 1e-6, false), want, "exact {q:?}");
        }
        let exact = t.elapsed().as_secs_f64();
        let line = format!("many-holed plate: {} faces, {} points ({certified} certified): fast {fast:.4} s, exact {exact:.4} s, ratio {:.1}\n", faces.len(), pts.len(), exact / fast.max(1e-9));
        eprint!("{line}");
        // (CK_TIMING_OUT: a file to append the timing to, for a run whose output is not shown)
        if let Ok(path) = std::env::var("CK_TIMING_OUT") {
            use std::io::Write;
            if let Some(dir) = std::path::Path::new(&path).parent() {
                let _ = std::fs::create_dir_all(dir);
            }
            if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(&path) {
                let _ = f.write_all(line.as_bytes());
            }
        }
        assert_eq!(certified, pts.len());
    }
}
