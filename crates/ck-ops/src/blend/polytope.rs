//! Blends of a whole convex polytope built from its half-spaces: a flat-cornered chamfer of equal distances and the
//! all-edges round whose corners no three-valent sphere rule covers (four rounds meeting at an octahedron's corner, a
//! pyramid's apex that no ball fits). Both are exact closed constructions:
//!
//! * [`chamfer_flat`]: the solid is the intersection of the face planes, one chamfer plane per picked edge and, at every
//!   vertex all of whose edges are picked, one flat corner plane through the points where each face's two contact lines
//!   cross (three points always span it; more must be coplanar, else the corner is refused).
//! * [`round_all_edges`]: rounding every edge of a convex polytope `K` with radius `r` is the morphological opening, the
//!   union of every ball of radius `r` inside `K`, `(K - B) + B`. With `K' = K - B` (the half-spaces moved in by `r`) the
//!   boundary is the faces of `K'` moved out again (the original faces), a cylinder of radius `r` about each edge of `K'`
//!   and a sphere patch about each vertex of `K'`. An edge of `K'` that `K` does not have (the ridge a pyramid's apex
//!   splits into) is a round too. Volume and area are the Steiner polynomial of `K'`.
//!
//! Half-space polytope enumeration (every three planes' intersection inside all half-spaces, faces ordered about their
//! centre) follows the approach of cadrs `native/convex_chamfer.rs`, written here against `ck-core` types.
//!
//! Adapted from cadrs 0.2.10 (a257230), crates/cadrs_kernel/src/native/convex_chamfer.rs.
//! Copyright (c) 2026 Rouan van der Ende. MIT OR Apache-2.0 (used here under MIT).
//! Changes: nalgebra replaced by ck-core/ck-geom types, bodies built with `blend::vertex::polyhedron`, errors mapped to
//! `BlendError`; the round builder (cylinders and sphere patches) is new.

use super::vertex::polyhedron;
use super::BlendError;
use ck_geom::curve::Curve;
use ck_geom::pcurve::pcurve_of;
use ck_geom::surface::Surface;
use ck_geom::{frame_from, Frame, Vec3};
use ck_topo::body::{Body, EdgeId, FaceId, FaceName, VertexId};

/// A bounding half-space `n . x <= d` (`n` unit) and the name its face carries.
#[derive(Clone)]
struct Half {
    n: Vec3,
    d: f64,
    name: FaceName,
}

/// A convex polytope: vertices, and for every half-space the ids of its vertices counter-clockwise about its normal
/// (empty when the half-space has no face).
struct Poly {
    verts: Vec<Vec3>,
    faces: Vec<Vec<usize>>,
}

/// The polytope `{ x : n_i . x <= d_i }`, or `None` when it is empty or flat. `scale` is the size of the part.
fn polytope(halves: &[(Vec3, f64)], scale: f64) -> Option<Poly> {
    let inside = 1e-9 * scale;
    let merge = 1e-8 * scale;
    let mut verts: Vec<Vec3> = vec![];
    let m = halves.len();
    for i in 0..m {
        for j in i + 1..m {
            for k in j + 1..m {
                let Some(p) = crate::intersect::solve3([halves[i].0, halves[j].0, halves[k].0], [halves[i].1, halves[j].1, halves[k].1]) else {
                    continue;
                };
                if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
                    continue;
                }
                if halves.iter().any(|(n, d)| n.dot(p) > d + inside) {
                    continue;
                }
                if verts.iter().any(|q| q.dist(p) < merge) {
                    continue;
                }
                verts.push(p);
            }
        }
    }
    if verts.len() < 4 {
        return None;
    }
    let mut faces = vec![];
    for (n, d) in halves {
        let mut ids: Vec<usize> = (0..verts.len()).filter(|&v| (n.dot(verts[v]) - d).abs() <= merge).collect();
        if ids.len() < 3 {
            faces.push(vec![]);
            continue;
        }
        let c = ids.iter().fold(Vec3::ZERO, |a, &v| a + verts[v]) / ids.len() as f64;
        let fr = frame_from(c, *n, verts[ids[0]] - c);
        ids.sort_by(|&a, &b| {
            let (pa, pb) = (verts[a] - c, verts[b] - c);
            let ang = |p: Vec3| p.dot(fr.y).atan2(p.dot(fr.x));
            ang(pa).total_cmp(&ang(pb))
        });
        faces.push(ids);
    }
    Some(Poly { verts, faces })
}

/// Area of a polygon's vertices (counter-clockwise about `n`).
fn poly_area(p: &Poly, face: &[usize], n: Vec3) -> f64 {
    let mut s = Vec3::ZERO;
    for i in 0..face.len() {
        s = s + p.verts[face[i]].cross(p.verts[face[(i + 1) % face.len()]]);
    }
    0.5 * s.dot(n)
}

/// The convex polytope a body is: its planes (outward normal, offset, name, face), or `None` when the body is not one
/// closed convex solid of planar faces with straight edges.
fn read_convex(b: &Body) -> Option<Vec<(FaceId, Half)>> {
    if b.num_lumps() != 1 {
        return None;
    }
    let mut out = vec![];
    for f in b.face_ids() {
        let face = b.face(f);
        if !matches!(face.surface, Surface::Plane { .. }) || face.loops.len() != 1 {
            return None;
        }
        let n = b.planar_normal(f);
        let lp = b.lp(face.loops[0]);
        let c0 = *lp.coedges.first()?;
        let p = b.vertex(b.coedge_start(c0)).p;
        out.push((f, Half { n, d: n.dot(p), name: face.name.clone() }));
    }
    for e in b.edge_ids() {
        if !matches!(b.edge(e).curve, Curve::Line { .. }) {
            return None;
        }
    }
    let scale = b.bbox_size();
    for v in b.vertex_ids() {
        let p = b.vertex(v).p;
        if out.iter().any(|(_, h)| h.n.dot(p) > h.d + 1e-7 * scale) {
            return None;
        }
    }
    (out.len() >= 4).then_some(out)
}

trait BboxSize {
    fn bbox_size(&self) -> f64;
}
impl BboxSize for Body {
    fn bbox_size(&self) -> f64 {
        let (lo, hi) = self.bbox();
        (hi - lo).len().max(1e-9)
    }
}

fn refuse(detail: &str) -> BlendError {
    BlendError::detail("blendUnsupported", detail)
}

// ------------------------------------------------------------------------------------------------ flat chamfer

/// Equal-distance chamfer of the picked `edges` of a convex polytope of planar faces, flat corner faces where every
/// edge at a vertex is picked (`cornerStyle: "flat"`). `None` when the body is not such a polytope (the general path
/// takes it); a refusal when it is one but the flat corner cannot be built.
pub fn chamfer_flat(b: &Body, edges: &[(String, String, Vec3)], d: f64, feature: &str, tol: f64) -> Option<Result<Body, BlendError>> {
    let faces = read_convex(b)?;
    if !(d > 0.0) || !d.is_finite() {
        return Some(Err(BlendError::code("invalidValue")));
    }
    let mut picked: Vec<EdgeId> = vec![];
    for (fa, fb, at) in edges {
        match super::find::find_edge(b, fa, fb, *at) {
            Some(e) if !picked.contains(&e) => picked.push(e),
            Some(_) => {}
            None => return Some(Err(BlendError::code("missingEdge"))),
        }
    }
    if picked.is_empty() {
        return None;
    }
    Some(chamfer_flat_inner(b, &faces, &picked, d, feature, tol))
}

fn chamfer_flat_inner(b: &Body, faces: &[(FaceId, Half)], picked: &[EdgeId], d: f64, feature: &str, tol: f64) -> Result<Body, BlendError> {
    let scale = b.bbox_size();
    let half_of = |f: FaceId| faces.iter().find(|(g, _)| *g == f).map(|(_, h)| h);
    let mut halves: Vec<Half> = faces.iter().map(|(_, h)| h.clone()).collect();
    let n_orig = halves.len();
    // one chamfer plane per picked edge
    for (k, &e) in picked.iter().enumerate() {
        let fs = b.edge_faces(e);
        if fs.len() != 2 {
            return Err(refuse("a picked edge does not lie between two faces"));
        }
        let (h1, h2) = (half_of(fs[0]).ok_or_else(|| refuse("face"))?, half_of(fs[1]).ok_or_else(|| refuse("face"))?);
        let ed = b.edge(e);
        let (p0, p1) = (b.vertex(ed.v0).p, b.vertex(ed.v1).p);
        let u = (p1 - p0).normalize();
        // the direction inside face 1, square to the edge, pointing into the face (under face 2's plane)
        let mut t = u.cross(h1.n);
        if t.dot(h2.n) > 0.0 {
            t = -t;
        }
        let t = t.normalize();
        let nn = (h1.n + h2.n).try_normalize().ok_or_else(|| refuse("a picked edge between two faces folded back on each other"))?;
        // convex only: the faces' outward normals turn away from each other
        if h1.n.dot(h2.n) > 1.0 - 1e-9 || t.dot(h2.n) > -1e-9 {
            return Err(refuse("a picked edge is not a convex edge between two planes"));
        }
        halves.push(Half { n: nn, d: nn.dot(p0 + t * d), name: FaceName::blend(feature, k as u32) });
    }
    // flat corner planes
    let mut corner_names = 0u32;
    for v in b.vertex_ids() {
        let inc: Vec<EdgeId> = b.edge_ids().filter(|&e| b.edge(e).v0 == v || b.edge(e).v1 == v).collect();
        if inc.len() < 3 || !inc.iter().all(|e| picked.contains(e)) {
            continue;
        }
        let vp = b.vertex(v).p;
        let dir = |e: EdgeId| {
            let ed = b.edge(e);
            let o = if ed.v0 == v { b.vertex(ed.v1).p } else { b.vertex(ed.v0).p };
            (o - vp).normalize()
        };
        let mut pts: Vec<Vec3> = vec![];
        let mut fset: Vec<FaceId> = vec![];
        for &e in &inc {
            for f in b.edge_faces(e) {
                if !fset.contains(&f) {
                    fset.push(f);
                }
            }
        }
        for &f in &fset {
            let es: Vec<EdgeId> = inc.iter().copied().filter(|&e| b.edge_faces(e).contains(&f)).collect();
            if es.len() != 2 {
                return Err(refuse("a corner whose faces do not meet two edges each"));
            }
            let (w1, w2) = (dir(es[0]), dir(es[1]));
            let bis = (w1 + w2).try_normalize().ok_or_else(|| refuse("a corner with a straight angle"))?;
            let sin_half = (0.5 * w1.dot(w2).clamp(-1.0, 1.0).acos()).sin();
            if sin_half < 1e-9 {
                return Err(refuse("a corner with a zero angle"));
            }
            pts.push(vp + bis * (d / sin_half));
        }
        let mut nrm = (pts[1] - pts[0]).cross(pts[2] - pts[0]).try_normalize().ok_or_else(|| refuse("the corner's contact points are collinear"))?;
        if nrm.dot(vp - pts[0]) < 0.0 {
            nrm = -nrm;
        }
        let off = nrm.dot(pts[0]);
        if pts.iter().any(|p| (nrm.dot(*p) - off).abs() > 1e-7 * scale) {
            return Err(BlendError::detail(
                "blendCorner",
                &format!("the contact points of the {} chamfers meeting at {:?} do not lie in one plane, so no flat corner face exists there; use the mitred corner", inc.len(), vp),
            ));
        }
        if nrm.dot(vp) - off <= 1e-9 * scale {
            return Err(refuse("the corner plane does not cut the corner"));
        }
        halves.push(Half { n: nrm, d: off, name: FaceName::other(feature, &format!("V{corner_names}")) });
        corner_names += 1;
    }
    let planes: Vec<(Vec3, f64)> = halves.iter().map(|h| (h.n, h.d)).collect();
    let poly = polytope(&planes, scale).ok_or_else(|| BlendError::code("blendTooLarge"))?;
    // every face, chamfer and corner must keep a face
    let mut polys: Vec<(Vec<Vec3>, FaceName)> = vec![];
    for (i, f) in poly.faces.iter().enumerate() {
        if f.len() < 3 || poly_area(&poly, f, halves[i].n) < 1e-9 * scale * scale {
            let what = if i < n_orig { "a face of the part" } else { "a chamfer or corner face" };
            return Err(BlendError::detail("blendTooLarge", &format!("the distance {d} is too large: {what} disappears")));
        }
        polys.push((f.iter().map(|&v| poly.verts[v]).collect(), halves[i].name.clone()));
    }
    let out = polyhedron(&polys);
    if !ck_topo::check::check(&out, tol).is_empty() {
        return Err(BlendError::detail("blendResultInvalid", "the flat-cornered chamfer is not a valid solid"));
    }
    Ok(out)
}

// ------------------------------------------------------------------------------------------------ rounds

/// The exact round of every edge of a convex polytope where the ordinary rounds built `got` and its volume or area is not
/// that solid's Steiner polynomial (a box corner cut off aslant: at two of the cut's corners the rounds ran past the
/// vertex and met in a mitre, leaving material no ball reaches). A face the radius has shrunk to an edge or a point of
/// `K - B` leaves the solid. The faces that `got` has too keep its names ([`keep_names`]). `None` when `got` measures
/// right, when this is not every edge of a convex polytope, or when the exact body does not build: `got` then stands.
///
/// A body that is not a polytope of planes returns before anything is measured, so it costs no work budget.
pub fn exact_if_wrong(b: &Body, edges: &[(String, String, Vec3)], r: f64, got: &Body, feature: &str, tol: f64) -> Option<Body> {
    if !(r > 0.0) || !r.is_finite() {
        return None;
    }
    let mut faces = read_convex(b)?;
    let mut picked: Vec<EdgeId> = vec![];
    for (fa, fb, at) in edges {
        let e = super::find::find_edge(b, fa, fb, *at)?;
        if !picked.contains(&e) {
            picked.push(e);
        }
    }
    if picked.len() != b.edge_ids().count() {
        return None;
    }
    let scale = b.bbox_size();
    let shrunk = |faces: &[(FaceId, Half)]| -> Vec<(Vec3, f64)> { faces.iter().map(|(_, h)| (h.n, h.d - r)).collect() };
    let first = polytope(&shrunk(&faces), scale)?;
    // a half-space with no face of its own bounds nothing the others do not
    let mut i = 0;
    faces.retain(|_| {
        i += 1;
        first.faces[i - 1].len() >= 3
    });
    let halves = shrunk(&faces);
    let poly = polytope(&halves, scale)?;
    if faces.len() < 4 || poly.faces.iter().any(|f| f.len() < 3) {
        return None;
    }
    let pedges = poly_edges(&poly)?;
    let (mut v, mut a) = (0.0, 0.0);
    for (f, (n, d)) in poly.faces.iter().zip(&halves) {
        let s = poly_area(&poly, f, *n);
        v += s * d / 3.0;
        a += s;
    }
    let m: f64 = pedges.iter().map(|&(p, q, i, j)| poly.verts[p].dist(poly.verts[q]) * halves[i].0.dot(halves[j].0).clamp(-1.0, 1.0).acos()).sum();
    let pi = std::f64::consts::PI;
    let want_v = v + a * r + 0.5 * m * r * r + (4.0 / 3.0) * pi * r * r * r;
    let want_a = a + m * r + 4.0 * pi * r * r;
    // the mitre's excess goes as r^3 in volume and r^2 in area (2e-8 of the body at a small radius), far above the
    // integrals' own error on planes, cylinders and spheres
    let off = |body: &Body| {
        let vol = ck_topo::mass::body_volume(body);
        if (vol - want_v).abs() > 1e-6 * r * r * r + 1e-10 * want_v {
            return true;
        }
        let area = ck_topo::mass::surface_area(body);
        (area - want_a).abs() > 1e-6 * r * r + 1e-10 * want_a
    };
    if !off(got) {
        return None;
    }
    let mut out = build_rounded(b, &faces, &picked, &poly, &pedges, r, feature, tol).ok()?;
    if off(&out) {
        return None;
    }
    keep_names(&mut out, got, r, feature);
    Some(out)
}

/// Give each face of `out` the name `got` has on the same surface, so references saved against `got` still find it: a
/// plane, a cylinder about the same axis, a sphere about the same centre. A corner patch `got` lacks takes a `V<k>` that
/// `got` does not use.
fn keep_names(out: &mut Body, got: &Body, r: f64, feature: &str) {
    let close = 1e-7 * (1.0 + r);
    let same = |a: (&Surface, Vec3), b: (&Surface, Vec3)| match (a.0, b.0) {
        (Surface::Plane { frame: p }, Surface::Plane { frame: q }) => a.1.dot(b.1) > 1.0 - 1e-9 && (q.o - p.o).dot(a.1).abs() <= close,
        (Surface::Cylinder { frame: p, r: s }, Surface::Cylinder { frame: q, r: t }) => {
            (s - t).abs() <= close && p.z.cross(q.z).len() <= 1e-9 && (q.o - p.o).cross(p.z).len() <= close
        }
        (Surface::Sphere { frame: p, r: s }, Surface::Sphere { frame: q, r: t }) => (s - t).abs() <= close && p.o.dist(q.o) <= close,
        _ => false,
    };
    let outward = |b: &Body, f: FaceId| if matches!(b.face(f).surface, Surface::Plane { .. }) { b.planar_normal(f) } else { Vec3::ZERO };
    let mut free: Vec<FaceId> = got.face_ids().collect();
    let mut unmatched = vec![];
    for f in out.face_ids().collect::<Vec<_>>() {
        let found = free.iter().position(|&g| same((&out.face(f).surface, outward(&*out, f)), (&got.face(g).surface, outward(got, g))));
        match found {
            Some(i) => {
                let g = free.remove(i);
                out.faces[f.idx()].name = got.face(g).name.clone();
                out.faces[f.idx()].absorbed = got.face(g).absorbed.clone();
            }
            None if matches!(out.face(f).surface, Surface::Sphere { .. }) => unmatched.push(f),
            None => {}
        }
    }
    let mut k = 0;
    for f in unmatched {
        let name = loop {
            let name = FaceName::other(feature, &format!("V{k}"));
            k += 1;
            let id = name.id();
            if got.face_ids().all(|g| got.face_id_str(g) != id) && out.face_ids().all(|g| out.face_id_str(g) != id) {
                break name;
            }
        };
        out.faces[f.idx()].name = name;
    }
}

/// The edges of a polytope, `(vertex a, vertex b, face i, face j)` with `a < b`; `None` when a side has only one face.
fn poly_edges(poly: &Poly) -> Option<Vec<(usize, usize, usize, usize)>> {
    let mut pedges: Vec<(usize, usize, usize, usize)> = vec![];
    for (i, f) in poly.faces.iter().enumerate() {
        for k in 0..f.len() {
            let (a, c) = (f[k], f[(k + 1) % f.len()]);
            let (lo, hi) = (a.min(c), a.max(c));
            match pedges.iter_mut().find(|e| e.0 == lo && e.1 == hi) {
                Some(e) => e.3 = i,
                None => pedges.push((lo, hi, i, usize::MAX)),
            }
        }
    }
    pedges.iter().all(|e| e.3 != usize::MAX).then_some(pedges)
}

/// Round every edge of a convex polytope with one radius where the three-ball corner rule does not apply: a vertex of the
/// rounded polytope `K - B` with four or more faces, or an edge or vertex count that differs from the part's. `None` for
/// every other selection (box, prism: the ordinary rounds take them).
pub fn round_all_edges(b: &Body, edges: &[(String, String, Vec3)], r: f64, feature: &str, tol: f64) -> Option<Result<Body, BlendError>> {
    if !(r > 0.0) || !r.is_finite() {
        return None;
    }
    let faces = read_convex(b).or_else(|| dbg_none("not a convex polytope of planes"))?;
    let mut picked: Vec<EdgeId> = vec![];
    for (fa, fb, at) in edges {
        let e = super::find::find_edge(b, fa, fb, *at).or_else(|| dbg_none("pick not found"))?;
        if !picked.contains(&e) {
            picked.push(e);
        }
    }
    let all: Vec<EdgeId> = b.edge_ids().collect();
    if picked.len() != all.len() {
        return dbg_none("not all edges picked");
    }
    let scale = b.bbox_size();
    let shrunk: Vec<(Vec3, f64)> = faces.iter().map(|(_, h)| (h.n, h.d - r)).collect();
    // the radius is half the part's thickness between two parallel faces: K - B is a flat polygon
    if let Some((top, bot, ring)) = flat_core(&shrunk, scale) {
        return Some(build_flat_rounded(b, &faces, &picked, top, bot, &ring, r, feature, tol));
    }
    let poly = polytope(&shrunk, scale).or_else(|| dbg_none("shrunk polytope empty"))?;
    if poly.faces.iter().any(|f| f.len() < 3) {
        return None;
    }
    let pedges = poly_edges(&poly)?;
    let valence = |v: usize| pedges.iter().filter(|e| e.0 == v || e.1 == v).count();
    let special = (0..poly.verts.len()).any(|v| valence(v) >= 4) || poly.verts.len() != b.vertex_ids().count() || pedges.len() != all.len();
    if !special {
        return dbg_none("ordinary corners");
    }
    Some(build_rounded(b, &faces, &picked, &poly, &pedges, r, feature, tol))
}

/// Exact Minkowski sum `b + Ball(r)` of a convex polyhedron `b` with a ball of radius `r > 0`:
/// each face shifted outward by `r`, a cylinder of radius `r` along every edge, and a spherical polygon
/// at every vertex (of any valence). Checked against Steiner's volume and area formulas.
pub fn grow_polytope(b: &Body, r: f64, feature: &str, tol: f64) -> Option<Result<Body, BlendError>> {
    if !(r > 0.0) || !r.is_finite() {
        return None;
    }
    let faces = read_convex(b)?;
    let mut all: Vec<EdgeId> = b.edge_ids().collect();
    all.sort_by_key(|&e| {
        let mut ns: Vec<String> = b.edge_faces(e).into_iter().map(|f| b.face_id_str(f)).collect();
        ns.sort();
        ns
    });
    let scale = b.bbox_size();
    let halves: Vec<(Vec3, f64)> = faces.iter().map(|(_, h)| (h.n, h.d)).collect();
    let poly = polytope(&halves, scale)?;
    if poly.faces.iter().any(|f| f.len() < 3) {
        return None;
    }
    let pedges = poly_edges(&poly)?;
    let out = match build_rounded(b, &faces, &all, &poly, &pedges, r, feature, tol) {
        Ok(o) => o,
        Err(e) => return Some(Err(e)),
    };
    let (v0, a0) = (ck_topo::mass::body_volume(b), ck_topo::mass::surface_area(b));
    let m_edge: f64 = pedges
        .iter()
        .map(|&(a, c, fi, fj)| {
            let len = poly.verts[a].dist(poly.verts[c]);
            let th = faces[fi].1.n.dot(faces[fj].1.n).clamp(-1.0, 1.0).acos();
            len * th
        })
        .sum();
    let pi = std::f64::consts::PI;
    let want_v = v0 + a0 * r + 0.5 * m_edge * r * r + (4.0 / 3.0) * pi * r * r * r;
    let want_a = a0 + m_edge * r + 4.0 * pi * r * r;
    let (v1, a1) = (ck_topo::mass::body_volume(&out), ck_topo::mass::surface_area(&out));
    if (v1 - want_v).abs() > 1e-6 * want_v || (a1 - want_a).abs() > 1e-6 * want_a {
        return Some(Err(BlendError::detail(
            "blendVolumeMismatch",
            &format!("grown polytope vol {:.6} vs {:.6}, area {:.6} vs {:.6}", v1, want_v, a1, want_a),
        )));
    }
    Some(Ok(out))
}

#[allow(clippy::too_many_arguments)]
fn build_rounded(b: &Body, faces: &[(FaceId, Half)], picked: &[EdgeId], poly: &Poly, pedges: &[(usize, usize, usize, usize)], r: f64, feature: &str, tol: f64) -> Result<Body, BlendError> {
    let nfaces = faces.len();
    let nv = poly.verts.len();
    let normal = |i: usize| faces[i].1.n;
    let mut body = Body::new();
    let lump = body.add_lump();
    let shell = body.add_shell(lump);
    // contact points q(p, f) = p + r n_f for every face f of vertex p
    let mut q: Vec<Vec<Option<VertexId>>> = vec![vec![None; nfaces]; nv];
    let mut qp: Vec<Vec<Vec3>> = vec![vec![Vec3::ZERO; nfaces]; nv];
    for (i, f) in poly.faces.iter().enumerate() {
        for &v in f {
            let p = poly.verts[v] + normal(i) * r;
            q[v][i] = Some(body.add_vertex(p));
            qp[v][i] = p;
        }
    }
    let qv = |v: usize, f: usize| q[v][f].unwrap();
    // line edges: for every polytope edge and each of its two faces, q(a,f) -> q(b,f)
    let mut line_e: Vec<[EdgeId; 2]> = vec![];
    // arc edges: for every polytope edge and each end, q(end,fx) -> q(end,fy)
    let mut arc_e: Vec<[EdgeId; 2]> = vec![];
    // per polytope edge: (fx, fy, theta, circle frame at a)
    let mut cyl: Vec<(usize, usize, f64, Frame)> = vec![];
    for &(a, c, fi, fj) in pedges {
        let (pa, pc) = (poly.verts[a], poly.verts[c]);
        let len = pa.dist(pc);
        let u = (pc - pa) / len;
        let (fx, fy) = if normal(fj).dot(u.cross(normal(fi))) > 0.0 { (fi, fj) } else { (fj, fi) };
        let fr = frame_from(pa, u, normal(fx));
        let th = normal(fy).dot(fr.y).atan2(normal(fy).dot(fr.x));
        if !(th > 1e-9 && th < std::f64::consts::PI - 1e-9) {
            return Err(refuse("two faces of the rounded polytope meet at a straight or folded angle"));
        }
        let mk_line = |body: &mut Body, f: usize| {
            let s = qp[a][f];
            body.add_edge(Curve::Line { o: s, d: u }, 0.0, len, qv(a, f), qv(c, f))
        };
        line_e.push([mk_line(&mut body, fi), mk_line(&mut body, fj)]);
        let mut arcs = vec![];
        for v in [a, c] {
            let mut f2 = fr;
            f2.o = poly.verts[v];
            arcs.push(body.add_edge(Curve::Circle { frame: f2, r }, 0.0, th, qv(v, fx), qv(v, fy)));
        }
        arc_e.push([arcs[0], arcs[1]]);
        cyl.push((fx, fy, th, fr));
    }
    let pc_of = |surf: &Surface, body: &Body, e: EdgeId| -> Result<ck_geom::curve2::Curve2, BlendError> {
        let ed = body.edge(e);
        let pc = ck_geom::pcurve::pcurve_of_dense(surf, &ed.curve, ed.t0, ed.t1, tol, 1e-9).map_err(|m| refuse(&format!("a face boundary has no parametrisation ({m})")))?;
        Ok(if matches!(surf, Surface::Sphere { .. }) { unwrap_u(pc, ed.t0, ed.t1) } else { pc })
    };
    // plane faces: the shrunk polytope's faces, ccw about the outward normal
    for (i, f) in poly.faces.iter().enumerate() {
        let pts: Vec<Vec3> = f.iter().map(|&v| qp[v][i]).collect();
        let frame = frame_from(pts[0], normal(i), pts[1] - pts[0]);
        let surf = Surface::Plane { frame };
        let face = body.add_face(shell, surf.clone(), true, faces[i].1.name.clone());
        let lp = body.add_loop(face);
        for k in 0..f.len() {
            let (a, c) = (f[k], f[(k + 1) % f.len()]);
            let ei = pedges.iter().position(|e| e.0 == a.min(c) && e.1 == a.max(c)).unwrap();
            let slot = if pedges[ei].2 == i { 0 } else { 1 };
            let e = line_e[ei][slot];
            let rev = a > c;
            let pc = pc_of(&surf, &body, e)?;
            body.add_coedge(lp, e, rev, Some(pc));
        }
    }
    // names: a polytope edge that is an edge of the part takes that edge's pick index, the others follow
    let mut next_b = picked.len() as u32;
    let mut cyl_name: Vec<FaceName> = vec![];
    for &(_, _, fi, fj) in pedges {
        let orig = picked.iter().position(|&e| {
            let fs = b.edge_faces(e);
            fs.len() == 2 && ((fs.contains(&faces[fi].0)) && fs.contains(&faces[fj].0))
        });
        cyl_name.push(match orig {
            Some(k) => FaceName::blend(feature, k as u32),
            None => {
                next_b += 1;
                FaceName::blend(feature, next_b - 1)
            }
        });
    }
    // cylinders
    for (ei, &(a, c, _, _)) in pedges.iter().enumerate() {
        let (fx, fy, th, fr) = cyl[ei];
                let surf = Surface::Cylinder { frame: fr, r };
        let face = body.add_face(shell, surf.clone(), true, cyl_name[ei].clone());
        let lp = body.add_loop(face);
        // (u,v): A0 (0,0) -> B0 (th,0) -> B1 (th,L) -> A1 (0,L) -> A0
        let steps = [(arc_e[ei][0], false), (line_e[ei][if pedges[ei].2 == fy { 0 } else { 1 }], false), (arc_e[ei][1], true), (line_e[ei][if pedges[ei].2 == fx { 0 } else { 1 }], true)];
        let _ = (a, c);
        for (e, rev) in steps {
            let pc = pc_of(&surf, &body, e)?;
            body.add_coedge(lp, e, rev, Some(pc));
        }
    }
    // spheres
    for v in 0..nv {
        let fs: Vec<usize> = (0..nfaces).filter(|&i| q[v][i].is_some()).collect();
        let m = fs.iter().fold(Vec3::ZERO, |a, &i| a + normal(i)).try_normalize().ok_or_else(|| refuse("a vertex whose faces cancel"))?;
        let basis = frame_from(poly.verts[v], m, normal(fs[0]));
        let mut order = fs.clone();
        order.sort_by(|&x, &y| {
            let ang = |i: usize| normal(i).dot(basis.y).atan2(normal(i).dot(basis.x));
            ang(x).total_cmp(&ang(y))
        });
        // the pole at 90 degrees from the patch's middle, turned to where the patch is thinnest (a patch that reaches
        // 70 degrees from its middle must keep clear of the pole, or the arcs bend in the parameter plane)
        let mut samples: Vec<Vec3> = vec![];
        for k in 0..order.len() {
            let (a, c) = (normal(order[k]), normal(order[(k + 1) % order.len()]));
            let om = a.dot(c).clamp(-1.0, 1.0).acos();
            for j in 0..=12 {
                let t = om * j as f64 / 12.0;
                samples.push((a * ((om - t).sin() / om.sin()) + c * (t.sin() / om.sin())).normalize());
            }
        }
        let mut best = (f64::INFINITY, basis.x);
        for k in 0..72 {
            let ang = std::f64::consts::TAU * k as f64 / 72.0;
            let z = basis.x * ang.cos() + basis.y * ang.sin();
            let reach = samples.iter().map(|s| s.dot(z).abs()).fold(0.0, f64::max);
            if reach < best.0 {
                best = (reach, z);
            }
        }
        let sf = frame_from(poly.verts[v], best.1, m);
        let surf = Surface::Sphere { frame: sf, r };
        let name = FaceName::other(feature, &format!("V{v}"));
        let face = body.add_face(shell, surf.clone(), true, name);
        let lp = body.add_loop(face);
        for k in 0..order.len() {
            let (f0, f1) = (order[k], order[(k + 1) % order.len()]);
            let ei = pedges
                .iter()
                .position(|e| (e.0 == v || e.1 == v) && ((e.2 == f0 && e.3 == f1) || (e.2 == f1 && e.3 == f0)))
                .ok_or_else(|| refuse("the faces around a vertex of the rounded polytope are not adjacent in turn"))?;
            let end = if pedges[ei].0 == v { 0 } else { 1 };
            let e = arc_e[ei][end];
            let rev = cyl[ei].0 != f0;
            let pc = pc_of(&surf, &body, e)?;
            body.add_coedge(lp, e, rev, Some(pc));
        }
    }
    ck_topo::region::rebuild_lumps(&mut body);
    let issues = ck_topo::check::check(&body, tol);
    if !issues.is_empty() {
        return Err(BlendError::detail("blendResultInvalid", &format!("the rounded polytope is not a valid solid ({} issues, first {:?})", issues.len(), issues[0])));
    }
    Ok(body)
}

/// When the half-spaces moved in by the radius leave no solid but a flat convex polygon (a plate rounded on every edge
/// with half its thickness: the two big faces' planes meet), that polygon: `(top, bottom, ring)` with `top` and `bottom`
/// the indices of the two opposite half-spaces whose planes now coincide, and `ring` the polygon's corners
/// counter-clockwise about `top`'s normal, each with the index of the half-space whose plane holds the side from it to
/// the next corner. `None` for anything else.
fn flat_core(halves: &[(Vec3, f64)], scale: f64) -> Option<(usize, usize, Vec<(Vec3, usize)>)> {
    let close = 1e-9 * scale;
    let m = halves.len();
    let (top, bot) = (0..m).flat_map(|i| (0..m).map(move |j| (i, j))).find(|&(i, j)| {
        i != j && halves[i].0.dot(halves[j].0) < -1.0 + 1e-12 && (halves[i].1 + halves[j].1).abs() <= close
    })?;
    let n = halves[top].0;
    let o = n * halves[top].1;
    let fr = frame_from(o, n, if n.x.abs() < 0.9 { Vec3::X } else { Vec3::Y });
    // the other half-spaces cut the plane in lines: the polygon is their 2-D intersection
    let sides: Vec<usize> = (0..m).filter(|&i| i != top && i != bot).collect();
    let mut lines: Vec<(f64, f64, f64, usize)> = vec![];
    for &i in &sides {
        let (ni, di) = halves[i];
        let (a, c) = (ni.dot(fr.x), ni.dot(fr.y));
        let l = (a * a + c * c).sqrt();
        if l < 1e-9 {
            // parallel to the plate: it must hold the whole plane
            if ni.dot(o) > di + close {
                return None;
            }
            continue;
        }
        lines.push((a / l, c / l, (di - ni.dot(o)) / l, i));
    }
    let mut pts: Vec<(f64, f64)> = vec![];
    for i in 0..lines.len() {
        for j in i + 1..lines.len() {
            let (a1, b1, c1, _) = lines[i];
            let (a2, b2, c2, _) = lines[j];
            let det = a1 * b2 - a2 * b1;
            if det.abs() < 1e-12 {
                continue;
            }
            let p = ((c1 * b2 - c2 * b1) / det, (a1 * c2 - a2 * c1) / det);
            if lines.iter().any(|&(a, b, c, _)| a * p.0 + b * p.1 > c + close) || pts.iter().any(|q| (q.0 - p.0).hypot(q.1 - p.1) < 1e-8 * scale) {
                continue;
            }
            pts.push(p);
        }
    }
    if pts.len() < 3 {
        return None;
    }
    let c = pts.iter().fold((0.0, 0.0), |s, p| (s.0 + p.0, s.1 + p.1));
    let c = (c.0 / pts.len() as f64, c.1 / pts.len() as f64);
    pts.sort_by(|p, q| (p.1 - c.1).atan2(p.0 - c.0).total_cmp(&(q.1 - c.1).atan2(q.0 - c.0)));
    let mut ring = vec![];
    for k in 0..pts.len() {
        let (p, q) = (pts[k], pts[(k + 1) % pts.len()]);
        let on = |l: &(f64, f64, f64, usize), s: (f64, f64)| (l.0 * s.0 + l.1 * s.1 - l.2).abs() <= 1e-8 * scale;
        let side = lines.iter().find(|l| on(l, p) && on(l, q))?.3;
        ring.push((fr.o + fr.x * p.0 + fr.y * p.1, side));
    }
    Some((top, bot, ring))
}

/// Every edge of a convex plate rounded with half its thickness (`fillet/plate-full-round`): the union of the balls of
/// radius `r` inside it is the flat polygon `ring` swelled by `r`. Its faces: the polygon moved out by `r` on each side
/// (the plate's two big faces), a half cylinder about each side of the polygon (the top and the bottom round of that
/// side, which meet tangentially along its middle), and at each corner the lune of the ball between the two sides'
/// half cylinders. The plate's side faces and its edges across the thickness leave nothing.
#[allow(clippy::too_many_arguments)]
fn build_flat_rounded(b: &Body, faces: &[(FaceId, Half)], picked: &[EdgeId], top: usize, bot: usize, ring: &[(Vec3, usize)], r: f64, feature: &str, tol: f64) -> Result<Body, BlendError> {
    let k = ring.len();
    let n = faces[top].1.n;
    let mut body = Body::new();
    let lump = body.add_lump();
    let shell = body.add_shell(lump);
    let tv: Vec<VertexId> = ring.iter().map(|(p, _)| body.add_vertex(*p + n * r)).collect();
    let bv: Vec<VertexId> = ring.iter().map(|(p, _)| body.add_vertex(*p - n * r)).collect();
    let mut te = vec![];
    let mut be = vec![];
    let mut arc_s = vec![];
    let mut arc_e = vec![];
    let mut dirs = vec![];
    for j in 0..k {
        let (p, q) = (ring[j].0, ring[(j + 1) % k].0);
        let len = p.dist(q);
        let u = (q - p) / len;
        let m = u.cross(n);
        dirs.push((u, m, len));
        te.push(body.add_edge(Curve::Line { o: p + n * r, d: u }, 0.0, len, tv[j], tv[(j + 1) % k]));
        be.push(body.add_edge(Curve::Line { o: p - n * r, d: u }, 0.0, len, bv[j], bv[(j + 1) % k]));
        let arc = |body: &mut Body, c: Vec3, a: VertexId, z: VertexId| {
            let frame = Frame { o: c, x: n, y: m, z: n.cross(m) };
            body.add_edge(Curve::Circle { frame, r }, 0.0, std::f64::consts::PI, a, z)
        };
        arc_s.push(arc(&mut body, p, tv[j], bv[j]));
        arc_e.push(arc(&mut body, q, tv[(j + 1) % k], bv[(j + 1) % k]));
    }
    let pc_of = |surf: &Surface, body: &Body, e: EdgeId| -> Result<ck_geom::curve2::Curve2, BlendError> {
        let ed = body.edge(e);
        let pc = ck_geom::pcurve::pcurve_of_dense(surf, &ed.curve, ed.t0, ed.t1, tol, 1e-9).map_err(|m| refuse(&format!("a face boundary has no parametrisation ({m})")))?;
        Ok(if matches!(surf, Surface::Sphere { .. }) { unwrap_u(pc, ed.t0, ed.t1) } else { pc })
    };
    let add_loop = |body: &mut Body, face: FaceId, surf: &Surface, steps: &[(EdgeId, bool)]| -> Result<(), BlendError> {
        let lp = body.add_loop(face);
        for &(e, rev) in steps {
            let pc = pc_of(surf, body, e)?;
            body.add_coedge(lp, e, rev, Some(pc));
        }
        Ok(())
    };
    // the two big faces, counter-clockwise about their outward normals
    let ts = Surface::Plane { frame: frame_from(ring[0].0 + n * r, n, dirs[0].0) };
    let f = body.add_face(shell, ts.clone(), true, faces[top].1.name.clone());
    add_loop(&mut body, f, &ts, &(0..k).map(|j| (te[j], false)).collect::<Vec<_>>())?;
    let bs = Surface::Plane { frame: frame_from(ring[0].0 - n * r, -n, dirs[0].0) };
    let f = body.add_face(shell, bs.clone(), true, faces[bot].1.name.clone());
    add_loop(&mut body, f, &bs, &(0..k).rev().map(|j| (be[j], true)).collect::<Vec<_>>())?;
    // half cylinders: u from the top (0) through the side (pi/2) to the bottom (pi), v along the side
    for j in 0..k {
        let (u, m, _) = dirs[j];
        let side = ring[j].1;
        let pick = picked.iter().position(|&e| {
            let fs = b.edge_faces(e);
            fs.contains(&faces[side].0) && fs.contains(&faces[top].0)
        });
        let name = FaceName::blend(feature, pick.unwrap_or(j) as u32);
        let cs = Surface::Cylinder { frame: Frame { o: ring[j].0, x: n, y: m, z: u }, r };
        let f = body.add_face(shell, cs.clone(), true, name);
        add_loop(&mut body, f, &cs, &[(arc_s[j], false), (be[j], false), (arc_e[j], true), (te[j], true)])?;
    }
    // corner lunes, the pole of each sphere square to the lune's middle so that it lies off the patch
    for j in 0..k {
        let prev = (j + k - 1) % k;
        let mid = (dirs[prev].1 + dirs[j].1).try_normalize().ok_or_else(|| refuse("a corner of the rounded plate folds back"))?;
        let sf = Frame { o: ring[j].0, x: mid, y: n, z: mid.cross(n) };
        let ss = Surface::Sphere { frame: sf, r };
        let f = body.add_face(shell, ss.clone(), true, FaceName::other(feature, &format!("V{j}")));
        add_loop(&mut body, f, &ss, &[(arc_e[prev], false), (arc_s[j], true)])?;
    }
    ck_topo::region::rebuild_lumps(&mut body);
    let issues = ck_topo::check::check(&body, tol);
    if !issues.is_empty() {
        return Err(BlendError::detail("blendResultInvalid", &format!("the rounded plate is not a valid solid ({} issues, first {:?})", issues.len(), issues[0])));
    }
    Ok(body)
}

fn dbg_none<T>(why: &str) -> Option<T> {
    if std::env::var("CK_POLY_DBG").is_ok() {
        eprintln!("polytope round declined: {why}");
    }
    None
}

/// A sphere patch is centred on `u = 0` and spans less than a half turn, so its parameters are kept in (-pi, pi]: the
/// projection returns the part left of the seam as `u` near 2 pi, which would break the loop in the parameter plane.
fn unwrap_u(pc: ck_geom::curve2::Curve2, t0: f64, t1: f64) -> ck_geom::curve2::Curve2 {
    use ck_geom::curve2::Curve2;
    let tau = std::f64::consts::TAU;
    let um = pc.eval(0.5 * (t0 + t1)).x;
    if um <= std::f64::consts::PI {
        return pc;
    }
    match pc {
        Curve2::Line { o, d } => Curve2::Line { o: ck_geom::Vec2::new(o.x - tau, o.y), d },
        Curve2::BSpline(mut c) => {
            for p in c.ctrl.iter_mut() {
                p.x -= tau;
            }
            Curve2::BSpline(c)
        }
        other => other,
    }
}
