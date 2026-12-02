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

/// Classify `q` against the whole body.
///
/// Near the boundary (closer than 1% of the bbox diagonal) the winding
/// number's quadrature is unreliable (it misclassified points 1e-3 from an
/// edge), so the side is read off the NEAREST boundary feature instead:
/// a face interior point by its outward normal, an edge point by the sum
/// of its faces' normals, a vertex by the angle-weighted normal sum of its
/// face corners (the pseudo-normal test of Bærentzen & Aanæs, exact for
/// polyhedra and locally for smooth faces). Far from it the winding number
/// is accurate and decides.
pub fn classify(b: &Body, q: Vec3, tol: f64) -> Containment {
    let faces: Vec<FaceId> = b.face_ids().collect();
    if faces.is_empty() {
        return Containment::Outside;
    }
    let (lo, hi) = b.bbox();
    let diag = (hi - lo).len();
    if let Some((d, side)) = nearest_feature(b, q) {
        if d <= tol {
            return Containment::On;
        }
        // (a body with a long multi-span spline face -- a screw sweep -- trusts
        // the nearest feature at any distance: its winding number costs
        // seconds per face and the closest-point search is global)
        let long_spline = || b.face_ids().any(|f| b.face(f).surface.is_long_sweep());
        if d < 0.01 * diag || !diag.is_finite() || long_spline() {
            return if side < 0.0 { Containment::Inside } else { Containment::Outside };
        }
    }
    let w = winding_number(b, &faces, q);
    if (w - 0.5).abs() < 0.3 && near_boundary(b, q, tol) {
        return Containment::On;
    }
    if w > 0.5 {
        Containment::Inside
    } else {
        Containment::Outside
    }
}

/// uv polygons of a face's loops from the coedge pcurves, each kept
/// continuous across periodic wraps.
fn face_uv_loops(b: &Body, f: FaceId) -> Vec<Vec<Vec2>> {
    let face = b.face(f);
    let (pu, pv) = face.surface.periods();
    let mut out = vec![];
    for &l in &face.loops {
        let mut poly: Vec<Vec2> = vec![];
        for &c in &b.lp(l).coedges {
            let (ta, tb) = b.coedge_params(c);
            let n = match b.edge(b.coedge(c).edge).curve {
                Curve::Line { .. } => 2,
                _ => 32,
            };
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
                poly.push(uv);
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

/// Nearest boundary feature of `q`: (distance, side) with side < 0 inside,
/// > 0 outside (dot of q − p with the feature's (pseudo-)normal).
fn nearest_feature(b: &Body, q: Vec3) -> Option<(f64, f64)> {
    let faces: Vec<FaceId> = b.face_ids().collect();
    nearest_feature_in(b, &faces, q)
}

/// [`nearest_feature`] over a subset of the faces (one shell of a multi-shell body).
fn nearest_feature_in(b: &Body, faces: &[FaceId], q: Vec3) -> Option<(f64, f64)> {
    #[derive(Clone, Copy)]
    enum Feat {
        Face(FaceId),
        Edge(EdgeId),
        Vertex(VertexId),
    }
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
    Some((d, (q - p).dot(n)))
}

/// Connected face components (faces linked through shared edges).
pub fn components(b: &Body) -> Vec<Vec<FaceId>> {
    let mut seen = vec![false; b.faces.len()];
    let mut out = vec![];
    let mut neigh: Vec<FaceId> = vec![];
    let mut scratch: Vec<crate::body::CoedgeId> = vec![];
    for f in b.face_ids() {
        if seen[f.idx()] {
            continue;
        }
        seen[f.idx()] = true;
        let mut comp = vec![];
        let mut stack = vec![f];
        while let Some(g) = stack.pop() {
            comp.push(g);
            b.face_neighbors_in(g, &mut neigh, &mut scratch);
            for &h in &neigh {
                if !seen[h.idx()] {
                    seen[h.idx()] = true;
                    stack.push(h);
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
}
