//! A concave round along one face (the hub: a boss) that crosses the faces of a body standing against it (a rib whose side
//! walls, curved top and flat top all run into the boss), the edges between those faces left sharp and convex.
//!
//! The picked edges form a chain on the hub: hub / wall, hub / top, hub / wall ... Two neighbours meet at a vertex of three
//! edges, the third being the crease between their two faces (wall / top), which is not picked and is convex. The selection
//! "branches" there for the chain walker of `freeform.rs`, and neither neighbour's round can stop at the vertex: the ball
//! that rolls up the wall reaches the crease, PIVOTS on it (touching the hub and the crease line) until it lies on the next
//! face, and rolls on. The round is therefore one tangent-continuous band:
//!
//! ```text
//!   run on face G0 | pivot on crease 0 | run on face G1 | pivot on crease 1 | ...
//! ```
//!
//! Every piece is a canal surface about the ball centre's curve, which is found by marching along it (not on planes normal
//! to the picked edge, whose parameterisation says nothing about the centre): the centre of a run lies `r` from the hub and
//! `r` from its face, the centre of a pivot `r` from the hub and `r` from the crease line. The pieces join where the ball's
//! foot on the face reaches the crease (three equations, see [`crease_station`]).
//!
//! The band is one boolean tool, built like the free-form strip of `freeform.rs` (section polygon contact, arc, contact,
//! and three legs in the material), with a set of five faces per piece that share the section between two pieces; its
//! contact curves are told to the imprint. Along a pivot the tool touches the body along the crease itself.
//!
//! Chain ends: flush on a plane both faces stand square on (a plate the edges of which are not picked), or at a concave
//! vertex of three picked edges (the plate's edges are picked too), where the corner block of `concave_vertex.rs` is added
//! first and the band ends on its plane, tangent to its sphere. The rest of the selection is built afterwards by the
//! ordinary path. Any failure returns `None` and the selection goes on to the paths that took it before.

use super::build::find_edge;
use super::concave_vertex::{triple_at, Triple};
use super::corner::sphere_block_minus_ball;
use super::diag::dbg;
use super::freeform::{blend_patch, fit_cols, ruled, section, Fit, FF_TOL, FIT_TOL, TRACKS};
use super::model::{FilletProfile, Sec, Spec, Station, NV};
use super::rounds::{blend_edges_inner, EDGE_RADII};
use super::torus_corner::edge_concave;
use super::BlendError;
use crate::boolean::Op;
use crate::surfacing::knit::BodyExt;
use ck_geom::curve::Curve;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::surface::Surface;
use ck_geom::Vec3;
use ck_topo::body::{Body, EdgeId, FaceId, FaceName, Role, VertexId};

/// What the ball leans on: a face (as a signed distance, positive on the void side) or a crease line it pivots on.
#[derive(Clone)]
enum Sup {
    Plane { o: Vec3, n: Vec3 },
    Cyl { o: Vec3, a: Vec3, r: f64, s: f64 },
    Face(FaceId),
    Line { o: Vec3, d: Vec3 },
    Edge(EdgeId),
}

impl Sup {
    fn of_face(b: &Body, f: FaceId, at: Vec3) -> Sup {
        match &b.face(f).surface {
            Surface::Plane { frame } => Sup::Plane { o: frame.o, n: b.planar_normal(f) },
            Surface::Cylinder { frame, r } => {
                let (u, v, _) = b.face(f).surface.closest_point(at);
                let nrm = b.outward_normal(f, u, v);
                let a = frame.z.normalize();
                let d = at - frame.o;
                let perp = d - a * d.dot(a);
                Sup::Cyl { o: frame.o, a, r: *r, s: if perp.dot(nrm) >= 0.0 { 1.0 } else { -1.0 } }
            }
            _ => Sup::Face(f),
        }
    }

    fn of_edge(b: &Body, e: EdgeId) -> Sup {
        match &b.edge(e).curve {
            Curve::Line { o, d } => Sup::Line { o: *o, d: d.normalize() },
            _ => Sup::Edge(e),
        }
    }

    /// Distance of `p` from the support (signed for a face: positive on the void side), its unit gradient and the foot.
    fn sd(&self, b: &Body, p: Vec3) -> Option<(f64, Vec3, Vec3)> {
        match self {
            Sup::Plane { o, n } => {
                let d = (p - *o).dot(*n);
                Some((d, *n, p - *n * d))
            }
            Sup::Cyl { o, a, r, s } => {
                let d = p - *o;
                let perp = d - *a * d.dot(*a);
                let l = perp.len();
                if l < 1e-12 {
                    return None;
                }
                let g = perp / l * *s;
                let dist = *s * (l - *r);
                Some((dist, g, p - g * dist))
            }
            Sup::Face(f) => {
                let (u, v, pt) = b.face(*f).surface.closest_point(p);
                let n = b.outward_normal(*f, u, v).try_normalize()?;
                Some(((p - pt).dot(n), n, pt))
            }
            Sup::Line { .. } | Sup::Edge(_) => {
                let (q, _) = self.crease_foot(b, p)?;
                let w = p - q;
                let l = w.len();
                let g = if l > 1e-13 { w / l } else { Vec3::ZERO };
                Some((l, g, q))
            }
        }
    }

    /// The gradient of an analytic face's distance at `p` (no body needed).
    fn sd_grad(&self, p: Vec3) -> Option<Vec3> {
        match self {
            Sup::Plane { n, .. } => Some(*n),
            Sup::Cyl { o, a, s, .. } => {
                let d = p - *o;
                (d - *a * d.dot(*a)).try_normalize().map(|g| g * *s)
            }
            _ => None,
        }
    }

    /// The point of a crease closest to `p` and the crease's unit direction there.
    fn crease_foot(&self, b: &Body, p: Vec3) -> Option<(Vec3, Vec3)> {
        match self {
            Sup::Line { o, d } => Some((*o + *d * (p - *o).dot(*d), *d)),
            Sup::Edge(e) => {
                let ed = b.edge(*e);
                let (t, _) = crate::boolean::imprint::dist_in_range(&ed.curve, (ed.t0.min(ed.t1), ed.t0.max(ed.t1)), p);
                Some((ed.curve.eval(t), ed.curve.tangent(t).try_normalize()?))
            }
            _ => None,
        }
    }
}

/// How a chain ends at a vertex.
enum End {
    /// On a plane the hub and the face are square to: the band stops flush on it.
    Flush(Vec3, Vec3),
    /// A concave vertex of three picked edges: the corner block comes first.
    Corner(Triple),
    /// A face at the vertex has the body behind it along the edge (the edge runs into a wall): the band runs on past the
    /// vertex into the material, along this direction.
    RunOn(Vec3),
}

/// One face the ball rolls over next to the hub, with the picked edges between the two.
struct Run {
    g: FaceId,
    edges: Vec<EdgeId>,
}

struct Chain {
    hub: FaceId,
    runs: Vec<Run>,
    /// The crease between run `i` and run `i + 1` and the vertex the three edges meet at.
    creases: Vec<(EdgeId, VertexId)>,
    /// The vertices the chain starts and ends at.
    ends: [VertexId; 2],
}

impl Chain {
    fn edges(&self) -> Vec<EdgeId> {
        self.runs.iter().flat_map(|r| r.edges.iter().copied()).collect()
    }
}

fn incident(b: &Body, v: VertexId) -> Vec<EdgeId> {
    b.edge_ids().filter(|&e| (b.edge(e).v0 == v || b.edge(e).v1 == v) && b.edge(e).v0 != b.edge(e).v1).collect()
}

fn pair(b: &Body, e: EdgeId) -> Option<[FaceId; 2]> {
    let fs = b.edge_faces(e);
    (fs.len() == 2 && fs[0] != fs[1]).then(|| [fs[0], fs[1]])
}

fn other_vertex(b: &Body, e: EdgeId, v: VertexId) -> VertexId {
    let ed = b.edge(e);
    if ed.v0 == v { ed.v1 } else { ed.v0 }
}

/// The vertex `v` as a crease joint of the selection: two picked concave edges `(e1, e2)` on one face (the hub) and the
/// convex edge between their other faces, not picked. Returns `(e1, e2, crease, hub)`.
fn crease_joint(b: &Body, sel: &[EdgeId], v: VertexId) -> Option<(EdgeId, EdgeId, EdgeId, FaceId)> {
    let inc = incident(b, v);
    if inc.len() != 3 {
        return None;
    }
    let picked: Vec<EdgeId> = inc.iter().copied().filter(|e| sel.contains(e)).collect();
    if picked.len() != 2 {
        return None;
    }
    let e3 = *inc.iter().find(|e| !sel.contains(e))?;
    let (e1, e2) = (picked[0], picked[1]);
    if edge_concave(b, e1) != Some(true) || edge_concave(b, e2) != Some(true) || edge_concave(b, e3) != Some(false) {
        return None;
    }
    let (p1, p2, p3) = (pair(b, e1)?, pair(b, e2)?, pair(b, e3)?);
    let hub = *p1.iter().find(|f| p2.contains(f))?;
    let ga = *p1.iter().find(|&&f| f != hub)?;
    let gb = *p2.iter().find(|&&f| f != hub)?;
    (ga != gb && p3.contains(&ga) && p3.contains(&gb)).then_some((e1, e2, e3, hub))
}

/// The chains of the selection that cross at least one crease. Edges that carry a picked edge on between the same two faces
/// (the other arc of a circle split at the hub's seam) join its run whether picked or not.
fn find_chains(b: &Body, sel: &[EdgeId]) -> Option<Vec<Chain>> {
    // (a picked edge brings the edges that carry it on between the same two faces: an arc of a circle split at a seam)
    let mut all: Vec<EdgeId> = vec![];
    for &e in sel {
        if !all.contains(&e) {
            all.push(e);
        }
    }
    let mut i = 0;
    while i < all.len() {
        let e = all[i];
        i += 1;
        let Some(fe) = pair(b, e) else { continue };
        for v in [b.edge(e).v0, b.edge(e).v1] {
            for x in incident(b, v) {
                if x != e && !all.contains(&x) && pair(b, x).is_some_and(|fx| fx.contains(&fe[0]) && fx.contains(&fe[1])) && super::freeform::continues_at(b, e, x, v) {
                    all.push(x);
                }
            }
        }
    }
    let sel = &all[..];
    let joints: Vec<(VertexId, EdgeId, EdgeId, EdgeId, FaceId)> = b.vertex_ids().filter_map(|v| crease_joint(b, sel, v).map(|(a, c, e, h)| (v, a, c, e, h))).collect();
    let mut used: Vec<EdgeId> = vec![];
    let mut chains = vec![];
    for &(v0, e1, e2, _, hub) in &joints {
        if used.contains(&e1) || used.contains(&e2) {
            continue;
        }
        // one step of the walk: from edge `e`, arriving at its vertex `v`
        let step = |e: EdgeId, v: VertexId, seen: &[EdgeId]| -> Option<(EdgeId, Option<EdgeId>)> {
            if let Some(&(_, a, c, cr, h)) = joints.iter().find(|j| j.0 == v && (j.1 == e || j.2 == e)) {
                if h != hub {
                    return None;
                }
                let nx = if a == e { c } else { a };
                return (!seen.contains(&nx)).then_some((nx, Some(cr)));
            }
            let fe = pair(b, e)?;
            incident(b, v)
                .into_iter()
                .find(|&x| x != e && !seen.contains(&x) && pair(b, x).is_some_and(|fx| fx.contains(&fe[0]) && fx.contains(&fe[1])) && super::freeform::continues_at(b, e, x, v))
                .map(|x| (x, None))
        };
        // forward from e2, then backward from e1; `links` holds (edge, crease before it)
        let mut fwd: Vec<(EdgeId, Option<EdgeId>, VertexId)> = vec![];
        let mut seen = vec![e1, e2];
        let (mut e, mut v) = (e2, other_vertex(b, e2, v0));
        while let Some((nx, cr)) = step(e, v, &seen) {
            fwd.push((nx, cr, v));
            seen.push(nx);
            e = nx;
            v = other_vertex(b, nx, v);
        }
        let end1 = v;
        let mut back: Vec<(EdgeId, Option<EdgeId>, VertexId)> = vec![];
        let (mut e, mut v) = (e1, other_vertex(b, e1, v0));
        while let Some((nx, cr)) = step(e, v, &seen) {
            back.push((nx, cr, v));
            seen.push(nx);
            e = nx;
            v = other_vertex(b, nx, v);
        }
        let end0 = v;
        if end0 == end1 {
            return None; // a closed ring: not built here
        }
        // in order: back reversed (each entry's crease lies between it and the one walked before it), e1, e2, fwd
        let mut seq: Vec<(EdgeId, Option<(EdgeId, VertexId)>)> = vec![]; // (edge, crease between it and the previous edge)
        for i in (0..back.len()).rev() {
            let before = if i + 1 < back.len() { back[i + 1].1.map(|c| (c, back[i + 1].2)) } else { None };
            seq.push((back[i].0, before));
        }
        seq.push((e1, back.first().and_then(|x| x.1.map(|c| (c, x.2)))));
        let joint_crease = joints.iter().find(|j| j.0 == v0).map(|j| (j.3, v0));
        seq.push((e2, joint_crease));
        for x in &fwd {
            seq.push((x.0, x.1.map(|c| (c, x.2))));
        }
        let mut runs: Vec<Run> = vec![];
        let mut creases = vec![];
        for (e, cr) in seq {
            let fe = pair(b, e)?;
            let g = if fe[0] == hub { fe[1] } else { fe[0] };
            match (cr, runs.last_mut()) {
                (None, Some(run)) if run.g == g => run.edges.push(e),
                (Some(c), Some(_)) => {
                    creases.push(c);
                    runs.push(Run { g, edges: vec![e] });
                }
                (_, None) => runs.push(Run { g, edges: vec![e] }),
                _ => return None,
            }
            used.push(e);
        }
        if creases.len() + 1 != runs.len() {
            return None;
        }
        chains.push(Chain { hub, runs, creases, ends: [end0, end1] });
    }
    (!chains.is_empty()).then_some(chains)
}

fn normal_at(b: &Body, f: FaceId, p: Vec3) -> Option<Vec3> {
    let (u, v, _) = b.face(f).surface.closest_point(p);
    b.outward_normal(f, u, v).try_normalize()
}

/// How the chain ends at `v` (its last edge there is `e`, between the hub and `g`).
fn end_at(b: &Body, sel: &[EdgeId], hub: FaceId, g: FaceId, e: EdgeId, v: VertexId, r: f64) -> Option<End> {
    let inc = incident(b, v);
    if inc.iter().all(|x| sel.contains(x)) {
        return triple_at(b, sel, v, r, false).map(End::Corner);
    }
    let others_picked = inc.iter().any(|&x| x != e && sel.contains(&x));
    let p = b.vertex(v).p;
    let (nh, ng) = (normal_at(b, hub, p)?, normal_at(b, g, p)?);
    let out = (p - b.vertex(other_vertex(b, e, v)).p).try_normalize()?;
    let mut flush = None;
    let mut run_on = false;
    for f in b.face_ids() {
        if f == hub || f == g || !b.face_edges(f).iter().any(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v) {
            continue;
        }
        let Some(n) = normal_at(b, f, p) else { continue };
        if let Surface::Plane { frame } = &b.face(f).surface {
            if !others_picked && n.dot(nh).abs() < 1e-9 && n.dot(ng).abs() < 1e-9 {
                flush = Some(End::Flush(frame.o, b.planar_normal(f)));
            }
        }
        if n.dot(out) < -0.1 {
            run_on = true;
        }
    }
    flush.or(run_on.then_some(End::RunOn(out)))
}

/// Newton for the ball centre `r` from `s1` and `s2`, on the plane `(o, n)`.
fn station(b: &Body, r: f64, s1: &Sup, s2: &Sup, o: Vec3, n: Vec3, guess: Vec3) -> Option<Station> {
    let mut c = guess;
    for _ in 0..60 {
        let (d1, g1, q1) = s1.sd(b, c)?;
        let (d2, g2, q2) = s2.sd(b, c)?;
        let f = [r - d1, r - d2, (o - c).dot(n)];
        if f.iter().all(|x| x.abs() < 1e-11 * (1.0 + r)) {
            let t = g1.cross(g2).try_normalize()?;
            return Some(Station { p: c, a: q1, b: q2, c, t: if t.dot(n) < 0.0 { -t } else { t } });
        }
        let mut dc = crate::intersect::solve3([g1, g2, n], f)?;
        let l = dc.len();
        if l > 2.0 * r {
            dc = dc * (2.0 * r / l);
        }
        c = c + dc;
        if !c.is_finite() || c.dist(guess) > 20.0 * r {
            return None;
        }
    }
    None
}

/// The ball `r` from the hub and from the face `sg` with its foot on that face ON the crease `sl`: where a run ends and the
/// pivot on the crease begins (or the other way round). The distance to the crease is `r` there too, but as an equation it
/// is useless: the cylinder of radius `r` about the crease touches the face's offset along a line, so the system with it
/// is singular at the root. The third equation used instead says the centre lies over the crease along the face's normal:
/// its offset from the crease's nearest point has no part along the face (`w`, in the face and square to the crease).
fn crease_station(b: &Body, r: f64, sh: &Sup, sg: &Sup, sl: &Sup, guess: Vec3) -> Option<Station> {
    let mut c = guess;
    for _ in 0..80 {
        let (d1, g1, q1) = sh.sd(b, c)?;
        let (d2, g2, q2) = sg.sd(b, c)?;
        let (ql, dl) = sl.crease_foot(b, c)?;
        let w = dl.cross(g2).try_normalize()?;
        let f = [r - d1, r - d2, -(c - ql).dot(w)];
        if f.iter().all(|x| x.abs() < 1e-11 * (1.0 + r)) {
            if q2.dist(ql) > 1e-6 * (1.0 + r) {
                return None;
            }
            let t = g1.cross(g2).try_normalize()?;
            return Some(Station { p: c, a: q1, b: ql, c, t });
        }
        let mut dc = crate::intersect::solve3([g1, g2, w], f)?;
        let l = dc.len();
        if l > 2.0 * r {
            dc = dc * (2.0 * r / l);
        }
        c = c + dc;
        if !c.is_finite() || c.dist(guess) > 20.0 * r {
            return None;
        }
    }
    None
}

/// The centre curve's unit tangent at a station (square to both contact directions), pointing like `like`.
fn tangent(st: &Station, like: Vec3) -> Option<Vec3> {
    let t = (st.c - st.a).cross(st.c - st.b).try_normalize()?;
    Some(if t.dot(like) < 0.0 { -t } else { t })
}

/// Stations from `start` to `end` along the centre curve `r` from `s1` and `s2`, marched by its own tangent: each one is
/// solved on the plane through the last centre advanced by a step, square to the tangent there. `dir` points along the
/// chain at `start`. Returns the stations and the tangent at `end`.
fn march(b: &Body, r: f64, s1: &Sup, s2: &Sup, start: &Station, end: &Station, dir: Vec3) -> Option<(Vec<Station>, Vec3)> {
    let chord = end.c.dist(start.c);
    if chord < 1e-7 * (1.0 + r) {
        return None;
    }
    let h0 = (0.5 * r).min(chord / 4.0);
    let mut t = tangent(start, dir)?;
    let mut first = start.clone();
    first.t = t;
    let mut out = vec![first];
    let mut cur = start.clone();
    let mut h = h0;
    let mut travelled = 0.0;
    for _ in 0..20000 {
        let to_end = end.c - cur.c;
        if to_end.len() <= 1.5 * h && to_end.dot(t) > 0.0 {
            break;
        }
        if travelled > 50.0 * chord + 100.0 * r {
            return None;
        }
        let pred = cur.c + t * h;
        let Some(mut st) = station(b, r, s1, s2, pred, t, pred) else {
            h *= 0.5;
            if h < 1e-6 * r {
                return None;
            }
            continue;
        };
        let tn = tangent(&st, t)?;
        if tn.dot(t) < 0.94 && h > 1e-3 * r {
            h *= 0.5;
            continue;
        }
        if (end.c - st.c).dot(tn) <= 0.0 {
            break;
        }
        travelled += st.c.dist(cur.c);
        st.t = tn;
        cur = st.clone();
        out.push(st);
        t = tn;
        h = (h * 1.5).min(h0);
    }
    // (no sliver interval before the end)
    if out.len() >= 3 {
        let (l, k) = (out[out.len() - 1].c, out[out.len() - 2].c);
        if end.c.dist(l) < 0.3 * l.dist(k) {
            out.pop();
        }
    }
    let te = tangent(end, t)?;
    let mut last = end.clone();
    last.t = te;
    out.push(last);
    // (a cubic fit needs four stations: a march that got nowhere, started the wrong way, is no piece)
    if out.len() < 4 {
        return None;
    }
    Some((out, te))
}

/// One piece of the band: a run on a face or a pivot on a crease.
struct Piece {
    s2: Sup,
    /// A run: its face and the pick number its blend face takes. A pivot: `None`.
    run: Option<(FaceId, u32)>,
    /// A pivot: the faces on both sides of its crease.
    beside: [Option<FaceId>; 2],
    sts: Vec<Station>,
    /// The direction of the leg at the second contact (into the material) at the first and the last station where the
    /// piece ends at a crease (a pivot: turning from the one to the other): between the normals of the two faces there.
    /// With it the section's inner corner (`Q`), which is put behind the hub and BOTH faces at the crease's vertex: a
    /// section at a crease can stand past the vertex, in front of the other face, and its own corner under the hub is then
    /// reached from the leg's foot only through the void before that face.
    /// Square to its own face (the default) the leg could lie IN the other face there (a wall beside a floor that runs
    /// along the wall's normal), and the boolean cannot tell which side of that face it is on.
    legs: [Option<Leg>; 2],
}

/// The leg of a section at a crease: its direction (unit, out of the material), the crease's vertex and the sum of normals
/// the inner corner is pushed back along from that vertex.
#[derive(Clone, Copy)]
struct Leg {
    dir: Vec3,
    vertex: Vec3,
    back: Vec3,
}

/// Stations added until each piece's fitted contact curves stay on their supports and its mid arc on the ball.
fn refine(b: &Body, r: f64, sh: &Sup, p: &mut Piece, kk: f64) -> Result<(Fit, Vec<Sec>), BlendError> {
    for round in 0..14 {
        let mut secs: Vec<Sec> = p.sts.iter().map(|s| section(s, 1.0, r, kk)).collect::<Result<_, _>>()?;
        let last = secs.len() - 1;
        for (k, sec) in secs.iter_mut().enumerate() {
            let d = match (p.run.is_some(), k) {
                (true, 0) => p.legs[0],
                (true, k) if k == last => p.legs[1],
                (true, _) => None,
                // (a pivot: from the leg of the run before it to that of the run after)
                (false, k) => match (p.legs[0], p.legs[1]) {
                    (Some(a), Some(c)) => {
                        let f = k as f64 / last.max(1) as f64;
                        (a.dir + (c.dir - a.dir) * f).try_normalize().map(|dir| Leg { dir, vertex: a.vertex, back: a.back + (c.back - a.back) * f })
                    }
                    _ => None,
                },
            };
            if let Some(l) = d {
                sec.pts[NV] = p.sts[k].b - l.dir * kk;
                sec.pts[NV + 1] = l.vertex - l.back * kk;
            }
        }
        let ps: Vec<Vec3> = p.sts.iter().map(|s| s.c).collect();
        let fit = fit_cols(&secs, &ps)?;
        let mut insert: Vec<usize> = vec![];
        let mut worst = 0.0f64;
        for i in 0..p.sts.len() - 1 {
            let mut dev = 0.0f64;
            for f in [0.25, 0.5, 0.75] {
                let u = fit.u[i] + (fit.u[i + 1] - fit.u[i]) * f;
                if let Some((d, _, _)) = sh.sd(b, fit.cols[0].eval(u)) {
                    dev = dev.max(d.abs());
                }
                if let Some((d, _, _)) = p.s2.sd(b, fit.cols[NV - 1].eval(u)) {
                    dev = dev.max(d.abs());
                }
                // the middle of the arc against the ball whose centre lies in its plane
                let qm = fit.cols[NV / 2].eval(u);
                let (a, c) = (&p.sts[i], &p.sts[i + 1]);
                let nrm = (c.c - a.c).try_normalize().unwrap_or(a.t);
                let g = a.c + (c.c - a.c) * f;
                if let Some(st) = station(b, r, sh, &p.s2, qm, nrm, g) {
                    dev = dev.max((qm.dist(st.c) - r).abs());
                }
            }
            worst = worst.max(dev);
            if dev > FIT_TOL {
                insert.push(i);
            }
        }
        dbg(&format!("junction: fit round {round}: {} stations, worst deviation {worst:.2e}", p.sts.len()));
        if insert.is_empty() || p.sts.len() > 1500 || round == 13 {
            return Ok((fit, secs));
        }
        for &i in insert.iter().rev() {
            let (a, c) = (p.sts[i].clone(), p.sts[i + 1].clone());
            let g = (a.c + c.c) * 0.5;
            let nrm = (c.c - a.c).try_normalize().unwrap_or(a.t);
            let Some(mut st) = station(b, r, sh, &p.s2, g, nrm, g) else {
                return Err(super::diag::failed("junction: a station between two others could not be placed"));
            };
            st.t = tangent(&st, nrm).unwrap_or(nrm);
            p.sts.insert(i + 1, st);
        }
    }
    unreachable!()
}

// ---- the mitre at a crease

/// The point at fraction `v` (0 at the hub's contact, 1 at the other) of a station's section arc.
fn arc_point(st: &Station, v: f64) -> Vec3 {
    let (a, c) = (st.a - st.c, st.b - st.c);
    let th = (a.dot(c) / (a.len() * c.len())).clamp(-1.0, 1.0).acos();
    let s = th.sin();
    if s < 1e-9 {
        return st.a + (st.b - st.a) * v;
    }
    st.c + (a * ((1.0 - v) * th).sin() + c * (v * th).sin()) / s
}

/// d/dv of [`arc_point`].
fn arc_deriv(st: &Station, v: f64) -> Vec3 {
    let (a, c) = (st.a - st.c, st.b - st.c);
    let th = (a.dot(c) / (a.len() * c.len())).clamp(-1.0, 1.0).acos();
    let s = th.sin();
    if s < 1e-9 {
        return st.b - st.a;
    }
    (c * (v * th).cos() - a * ((1.0 - v) * th).cos()) * (th / s)
}

/// The fraction of a station's section arc at which `p` (on the arc) lies.
fn arc_fraction(st: &Station, p: Vec3) -> f64 {
    let (a, c, w) = (st.a - st.c, st.b - st.c, p - st.c);
    let th = (a.dot(c) / (a.len() * c.len())).clamp(-1.0, 1.0).acos();
    let ang = (a.dot(w) / (a.len() * w.len().max(1e-300))).clamp(-1.0, 1.0).acos();
    if th < 1e-12 { 0.0 } else { (ang / th).clamp(0.0, 1.0) }
}

/// Marched stations of one family (the ball on the hub and one face) with the length of their polygon as a parameter.
struct Path {
    sts: Vec<Station>,
    len: Vec<f64>,
}

impl Path {
    fn new(sts: Vec<Station>) -> Path {
        let mut len = vec![0.0; sts.len()];
        for i in 1..sts.len() {
            len[i] = len[i - 1] + sts[i].c.dist(sts[i - 1].c);
        }
        Path { sts, len }
    }
    fn total(&self) -> f64 {
        *self.len.last().unwrap_or(&0.0)
    }
    /// The station at parameter `tau`: solved on the plane through that point of the polygon, square to its side.
    fn at(&self, b: &Body, r: f64, s1: &Sup, s2: &Sup, tau: f64) -> Option<Station> {
        let n = self.sts.len();
        if tau <= 0.0 || n < 2 {
            return self.sts.first().cloned();
        }
        if tau >= self.total() {
            return self.sts.last().cloned();
        }
        let k = self.len.partition_point(|&l| l <= tau).clamp(1, n - 1) - 1;
        let (p, q) = (self.sts[k].c, self.sts[k + 1].c);
        let f = (tau - self.len[k]) / (self.len[k + 1] - self.len[k]).max(1e-300);
        let o = p + (q - p) * f;
        station(b, r, s1, s2, o, (q - p).try_normalize()?, o)
    }
    /// The parameter of the polygon's point nearest to `p`.
    fn nearest_tau(&self, p: Vec3) -> f64 {
        let mut best = (f64::INFINITY, 0.0);
        for k in 0..self.sts.len().saturating_sub(1) {
            let (a, c) = (self.sts[k].c, self.sts[k + 1].c);
            let d = c - a;
            let f = ((p - a).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
            let dist = p.dist(a + d * f);
            if dist < best.0 {
                best = (dist, self.len[k] + (self.len[k + 1] - self.len[k]) * f);
            }
        }
        best.1
    }
    /// The ball of the family nearest to `p`: its centre lies in the plane through `p` square to the centre curve.
    fn nearest_ball(&self, b: &Body, r: f64, s1: &Sup, s2: &Sup, p: Vec3) -> Option<Station> {
        let k = (0..self.sts.len()).min_by(|&i, &j| self.sts[i].c.dist(p).total_cmp(&self.sts[j].c.dist(p)))?;
        let (mut n, mut c) = (self.sts[k].t, self.sts[k].c);
        let mut st = None;
        for _ in 0..12 {
            let s = station(b, r, s1, s2, p, n, c)?;
            let t = tangent(&s, n)?;
            let done = (t - n).len() < 1e-13;
            n = t;
            c = s.c;
            st = Some(s);
            if done {
                break;
            }
        }
        st
    }
}

/// Samples along a mitre (the dense set; every fourth is a column of the fitted patches).
const ND: usize = 4 * (NV - 1) + 1;

/// The mitre of two rounds at a crease. Each round is continued on its own face EXTENDED past the crease (a legal place
/// for the ball: it touches the hub only) up to the ball that touches the hub and both faces; the two canal surfaces cross
/// from that ball's contact on the hub (`a_m`) to the contact line of the round whose contact reached the crease nearer the
/// vertex (`m`). That nearer face grows a facet between its round's contact line, the crease and the farther round's cut
/// with the face's extension. (When both contacts reach the crease in one point there is no facet.)
struct Mitre {
    near: usize,
    degenerate: bool,
    /// The mitre's far end lies on the farther round's section at the crease.
    on_section: bool,
    /// Per round: its stations from where its contact reaches the crease to the ball on both faces.
    paths: [Path; 2],
    /// The samples' parameters on the nearer round (fraction `i / (ND - 1)`) and on the farther one (parameter, fraction).
    tau_near: Vec<f64>,
    on_far: Vec<(f64, f64)>,
    pts: Vec<Vec3>,
}

#[allow(clippy::too_many_arguments)]
fn find_mitre(b: &Body, r: f64, sh: &Sup, sgs: [&Sup; 2], vp: Vec3, keys: [&Station; 2], dir: Vec3) -> Option<Mitre> {
    let degenerate = keys[0].b.dist(keys[1].b) < 1e-6 * (1.0 + r);
    // the ball on the hub and both faces
    let mut c = (keys[0].c + keys[1].c) * 0.5;
    let mut ok = false;
    for _ in 0..60 {
        let (d0, g0, _) = sh.sd(b, c)?;
        let (d1, g1, _) = sgs[0].sd(b, c)?;
        let (d2, g2, _) = sgs[1].sd(b, c)?;
        let f = [r - d0, r - d1, r - d2];
        if f.iter().all(|x| x.abs() < 1e-11 * (1.0 + r)) {
            ok = true;
            break;
        }
        let mut dc = crate::intersect::solve3([g0, g1, g2], f)?;
        let l = dc.len();
        if l > 2.0 * r {
            dc = dc * (2.0 * r / l);
        }
        c = c + dc;
        if !c.is_finite() || c.dist(vp) > 20.0 * r {
            return None;
        }
    }
    if !ok || (c - keys[0].c).dot(dir) <= 1e-9 * r {
        return None;
    }
    let star = |sg: &Sup| -> Option<Station> { Some(Station { p: c, a: sh.sd(b, c)?.2, b: sg.sd(b, c)?.2, c, t: dir }) };
    let (sa, sb) = (star(sgs[0])?, star(sgs[1])?);
    let (pa, _) = march(b, r, sh, sgs[0], keys[0], &sa, dir)?;
    let (mut pb, _) = march(b, r, sh, sgs[1], &sb, keys[1], (keys[1].c - c).try_normalize()?)?;
    pb.reverse();
    let paths = [Path::new(pa), Path::new(pb)];
    let near = if degenerate || keys[0].b.dist(vp) <= keys[1].b.dist(vp) { 0 } else { 1 };
    let far = 1 - near;
    let (pn, pf) = (&paths[near], &paths[far]);
    // on the nearer round: for each fraction of the section, where it enters the farther round's tube
    let gap = |tau: f64, v: f64| -> Option<(Vec3, f64)> {
        let p = arc_point(&pn.at(b, r, sh, sgs[near], tau)?, v);
        let ball = pf.nearest_ball(b, r, sh, sgs[far], p)?;
        Some((p, p.dist(ball.c) - r))
    };
    let mut tau_near = vec![0.0; ND];
    let mut pts = vec![Vec3::ZERO; ND];
    for i in 0..ND {
        let v = i as f64 / (ND - 1) as f64;
        let tau = if i == 0 {
            pn.total()
        } else if degenerate && i == ND - 1 {
            0.0
        } else if gap(0.0, v)?.1 <= 0.0 {
            0.0
        } else {
            let (mut lo, mut hi) = (0.0, pn.total());
            for _ in 0..50 {
                let mid = 0.5 * (lo + hi);
                if gap(mid, v)?.1 > 0.0 {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            0.5 * (lo + hi)
        };
        tau_near[i] = tau;
        pts[i] = arc_point(&pn.at(b, r, sh, sgs[near], tau)?, v);
    }
    // the same points on the farther round
    let mut on_far = vec![(0.0, 0.0); ND];
    for i in 0..ND {
        on_far[i] = if i == 0 {
            (pf.total(), 0.0)
        } else if degenerate && i == ND - 1 {
            (0.0, 1.0)
        } else {
            let p = pts[i];
            let ball = pf.nearest_ball(b, r, sh, sgs[far], p)?;
            let g = |t: f64| -> Option<f64> {
                let st = pf.at(b, r, sh, sgs[far], t)?;
                Some((p - st.c).dot(tangent(&st, st.t)?))
            };
            let mut t0 = pf.nearest_tau(ball.c);
            let mut t1 = (t0 + 1e-3 * pf.total()).min(pf.total());
            if t1 == t0 {
                t1 = t0 - 1e-3 * pf.total();
            }
            let (mut g0, mut g1) = (g(t0)?, g(t1)?);
            for _ in 0..40 {
                if g1.abs() < 1e-12 * (1.0 + r) || (g1 - g0).abs() < 1e-300 {
                    break;
                }
                let t2 = (t1 - g1 * (t1 - t0) / (g1 - g0)).clamp(0.0, pf.total());
                t0 = t1;
                g0 = g1;
                t1 = t2;
                g1 = g(t1)?;
            }
            let st = pf.at(b, r, sh, sgs[far], t1)?;
            let v = arc_fraction(&st, p);
            if arc_point(&st, v).dist(p) > 1e-6 * (1.0 + r) {
                return None;
            }
            (t1, v)
        };
    }
    let on_section = !degenerate && on_far[ND - 1].0 <= 1e-6 * (paths[far].total() + r);
    Some(Mitre { near, degenerate, on_section, paths, tau_near, on_far, pts })
}

/// A patch of one round between the section where its contact reaches the crease (row 0) and the mitre (the last row,
/// `last`): `coord(row fraction, column)` gives the point's (parameter, section fraction) on the round. The columns `A2`
/// run straight from `a2.0` to `a2.1` (the foot of the leg under the hub's contact curve).
#[allow(clippy::too_many_arguments)]
fn wedge_fit(b: &Body, r: f64, sh: &Sup, sg: &Sup, path: &Path, coord: &dyn Fn(f64, usize) -> (f64, f64), last: &[Vec3], a2: (Vec3, Vec3)) -> Result<(Fit, Vec<Sec>), BlendError> {
    use super::diag::failed;
    use super::model::NT;
    let at = |tau: f64| path.at(b, r, sh, sg, tau).ok_or_else(|| failed("junction: a station of a mitre patch could not be placed"));
    let dmu = 1.0 / (NV - 1) as f64;
    let mut rows = 12usize;
    loop {
        let mut secs: Vec<Sec> = vec![];
        let mut ps: Vec<Vec3> = vec![];
        for k in 0..=rows {
            let lam = k as f64 / rows as f64;
            let cs: Vec<(f64, f64)> = (0..NV).map(|j| coord(lam, j)).collect();
            let mut pts = [Vec3::ZERO; NT];
            let mut ends: Vec<(Station, Vec3)> = vec![];
            for j in 0..NV {
                let st = at(cs[j].0)?;
                pts[j] = if k == rows { last[j] } else { arc_point(&st, cs[j].1) };
                if j == 0 || j == NV - 1 {
                    // the patch's derivative across the row, kept in the round's tangent plane
                    let dc = if j == 0 {
                        ((-3.0 * cs[0].0 + 4.0 * cs[1].0 - cs[2].0) / (2.0 * dmu), (-3.0 * cs[0].1 + 4.0 * cs[1].1 - cs[2].1) / (2.0 * dmu))
                    } else {
                        let n = NV - 1;
                        ((3.0 * cs[n].0 - 4.0 * cs[n - 1].0 + cs[n - 2].0) / (2.0 * dmu), (3.0 * cs[n].1 - 4.0 * cs[n - 1].1 + cs[n - 2].1) / (2.0 * dmu))
                    };
                    let h = 1e-4 * path.total();
                    let (t0, t1) = ((cs[j].0 - h).max(0.0), (cs[j].0 + h).min(path.total()));
                    let along = if t1 > t0 { (arc_point(&at(t1)?, cs[j].1) - arc_point(&at(t0)?, cs[j].1)) / (t1 - t0) } else { Vec3::ZERO };
                    let mut d = along * dc.0 + arc_deriv(&st, cs[j].1) * dc.1;
                    if let Some(n) = (arc_point(&st, cs[j].1) - st.c).try_normalize() {
                        d = d - n * n.dot(d);
                    }
                    ends.push((st, d));
                }
            }
            let foot = a2.0 + (a2.1 - a2.0) * lam;
            pts[NV] = foot;
            pts[NV + 1] = foot;
            pts[NV + 2] = foot;
            // (the rows are spaced evenly in the fit's parameter: a column may stand still, at the mitre's end on the crease)
            ps.push(Vec3::new(lam, 0.0, 0.0));
            secs.push(Sec { pts, d0: ends[0].1, d1: ends[1].1 });
        }
        let fit = fit_cols(&secs, &ps)?;
        let mut worst = 0.0f64;
        for k in 0..rows {
            let u = 0.5 * (fit.u[k] + fit.u[k + 1]);
            for j in [0, NV / 2, NV - 1] {
                let q = fit.cols[j].eval(u);
                if let Some(ball) = path.nearest_ball(b, r, sh, sg, q) {
                    worst = worst.max((q.dist(ball.c) - r).abs());
                }
            }
        }
        dbg(&format!("junction: mitre patch, {rows} rows, worst deviation {worst:.2e}"));
        if worst <= FIT_TOL || rows >= 96 {
            return Ok((fit, secs));
        }
        rows *= 2;
    }
}

/// The exact surface of a round between the hub and a face, where it is a cylinder or a torus.
fn analytic_round(sh: &Sup, sg: &Sup, c: Vec3, r: f64) -> Option<Surface> {
    use ck_core::linalg::Frame;
    // (the surface's seam is put on the side away from the round: `x` points from the ball centre `c` to the axis, or
    // for a tube about `c` itself, away from the hub)
    let frame = |o: Vec3, z: Vec3| -> Option<Frame> {
        let z = z.try_normalize()?;
        let w = if o.dist(c) > 1e-9 { o - c } else { sh.sd_grad(c)? };
        let x = (w - z * w.dot(z)).try_normalize()?;
        Some(Frame { o, x, y: z.cross(x), z })
    };
    match (sh, sg) {
        (Sup::Plane { n: n1, .. }, Sup::Plane { n: n2, .. }) => Some(Surface::Cylinder { frame: frame(c, n1.cross(*n2))?, r }),
        (Sup::Plane { n, .. }, Sup::Cyl { o, a, r: rc, s }) | (Sup::Cyl { o, a, r: rc, s }, Sup::Plane { n, .. }) if a.cross(*n).len() < 1e-9 => {
            let major = rc + s * r;
            (major > r).then_some(())?;
            Some(Surface::Torus { frame: frame(*o + *a * (c - *o).dot(*a), *a)?, major, minor: r })
        }
        (Sup::Plane { n, .. }, Sup::Cyl { a, .. }) | (Sup::Cyl { a, .. }, Sup::Plane { n, .. }) if a.dot(*n).abs() < 1e-9 => Some(Surface::Cylinder { frame: frame(c, *a)?, r }),
        _ => None,
    }
}

/// A straight piece as a (cubic) spline curve with ends.
fn segment_curve(a: Vec3, c: Vec3) -> Option<Curve> {
    let u = [0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0];
    let pts: Vec<Vec3> = u.iter().map(|&t| a + (c - a) * t).collect();
    ck_geom::fit::interpolate_with(&pts, 3, &u, ck_geom::fit::averaged_knots(&u, 3)).ok().map(Curve::BSpline)
}

/// A piece of the tool.
enum Part {
    /// A run or a pivot: five strips swept between two sections. `exact`: a run's round where it is a cylinder or a torus
    /// (`analytic_round`), its blend face's surface instead of the fit (the fit lies on it to 1e-13 and still gives the
    /// edges).
    Std { fit: Fit, secs: Vec<Sec>, name: FaceName, exact: Option<Surface> },
    /// A mitre between two runs.
    Wedge(Box<WedgePart>),
}

struct WedgePart {
    /// The patches of the round before and after the crease, each from its section at the crease to the mitre.
    fits: [Fit; 2],
    /// Per patch, the surface it lies on instead of its fit's own (`None`): its run's face surface (an exact cylinder or
    /// torus, or the run's round fitted on through the mitre), or for a three-sided patch both exact surfaces. The fits
    /// then only give the edges.
    surfs: [Option<Surface>; 2],
    /// The surface the facet lies on (`None`: no facet, both contacts reach the crease in one point).
    facet: Option<(Surface, bool)>,
    dense: Vec<Vec3>,
    names: [FaceName; 3],
    a2c: Vec3,
    /// The mitre ends ON the section of the round before (0) or after (1) the crease (that round's section there lies in
    /// the other face's plane): that section's arc is split at the mitre's end, the round's patch is three-sided and the
    /// facet takes the rest of the arc as its side.
    split: Option<usize>,
}

/// The lowest facet a mitre is built with (mm); under it the crease gets the pivot's patch.
const MIN_FACET: f64 = 0.15;

/// The lowest facet a mitre is first tried with (mm): a shallow crease (9 degrees, NIST CTC 05 where a block's curved top
/// meets its flat top) leaves a facet of 0.02 mm, and other modellers keep the mitre there (the two rounds meet in their
/// intersection, no patch between them). The chain is built so first; where the result is not a valid solid (such low facets
/// could not always be told inside from outside), it is built again with [`MIN_FACET`] (pivots at those creases).
const LOW_FACET: f64 = 0.01;

/// The faces of a wedge in the tool: `[round before, round after, leg at the hub before, after, leg at the crease, back,
/// back, facet]`.
const W_FACET: usize = 7;

/// The tool: per run or pivot five strips (the blend patch and the faces of the three legs), per mitre the two patches,
/// the facet and the faces that close it inside the material; neighbours share the section between them; a planar cap at
/// both ends. Returns the tool and each piece's faces.
fn build_tool(parts: &[Part], feature: &str) -> Result<(Body, Vec<Vec<FaceId>>), BlendError> {
    use super::diag::failed;
    let m = parts.len();
    let mut tool = Body::new();
    let lump = tool.add_lump();
    let shell = tool.add_shell(lump);
    let std_of = |j: usize| match parts.get(j) {
        Some(Part::Std { fit, secs, .. }) => Some((fit, secs)),
        _ => None,
    };
    // the section at joint `j` and the piece (with which end) it is taken from
    let from = |j: usize| -> Result<(usize, bool), BlendError> {
        if j < m && std_of(j).is_some() {
            Ok((j, true))
        } else if j > 0 && std_of(j - 1).is_some() {
            Ok((j - 1, false))
        } else {
            Err(failed("junction: two mitres with no run between them"))
        }
    };
    let sec_at = |j: usize| -> Result<Sec, BlendError> {
        let (p, first) = from(j)?;
        let secs = std_of(p).unwrap().1;
        Ok(if first { secs[0].clone() } else { secs[secs.len() - 1].clone() })
    };
    let ends_of = |f: &Fit| (f.ku[0], f.ku[f.ku.len() - 1]);
    let mut blends: Vec<Option<BSplineSurface>> = vec![];
    for p in parts {
        blends.push(match p {
            Part::Std { fit, .. } => Some(blend_patch(fit)?),
            Part::Wedge(_) => None,
        });
    }
    let mut jv: Vec<[VertexId; 5]> = vec![];
    for j in 0..=m {
        let sec = sec_at(j)?;
        // (a mitre without a facet: the sections before and after it meet in the contact point on the crease)
        let shared = match j.checked_sub(1).map(|x| &parts[x]) {
            Some(Part::Wedge(w)) if w.facet.is_none() => Some(jv[j - 1][1]),
            _ => None,
        };
        let mut vs = [VertexId(0); 5];
        for (t, &c) in TRACKS.iter().enumerate() {
            vs[t] = match (t, shared) {
                (1, Some(v)) => v,
                _ => tool.add_vertex(sec.pts[c]),
            };
        }
        jv.push(vs);
    }
    let mut cross: Vec<Vec<EdgeId>> = vec![];
    // (the rest of a section's arc, from the end of a mitre that lies on it to the second contact, with that vertex)
    let mut tails: Vec<Option<(EdgeId, VertexId)>> = vec![];
    for j in 0..=m {
        let (p, first) = from(j)?;
        let (u0, u1) = ends_of(std_of(p).unwrap().0);
        let arc = blends[p].as_ref().unwrap().iso_u(if first { u0 } else { u1 });
        let split_at = match (parts.get(j), j.checked_sub(1).map(|x| &parts[x])) {
            (Some(Part::Wedge(w)), _) if w.split == Some(0) => Some(w.dense[ND - 1]),
            (_, Some(Part::Wedge(w))) if w.split == Some(1) => Some(w.dense[ND - 1]),
            _ => None,
        };
        let mut tail = None;
        let mut es = vec![];
        for s in 0..5 {
            let (va, vb) = (jv[j][s], jv[j][(s + 1) % 5]);
            let (pa, pb) = (tool.vertex(va).p, tool.vertex(vb).p);
            es.push(if s == 0 {
                let (t0, t1) = arc.domain();
                let c = Curve::BSpline(arc.clone());
                match split_at {
                    Some(q) => {
                        let tm = c.closest_param(q).clamp(t0, t1);
                        let vm = tool.add_vertex(q);
                        tail = Some((tool.add_edge(c.clone(), tm, t1, vm, vb), vm));
                        tool.add_edge(c, t0, tm, va, vm)
                    }
                    None => tool.add_edge(c, t0, t1, va, vb),
                }
            } else {
                let d = pb - pa;
                let len = d.len();
                if len < 1e-9 {
                    return Err(failed("junction: degenerate section"));
                }
                tool.add_edge(Curve::Line { o: pa, d: d / len }, 0.0, len, va, vb)
            });
        }
        cross.push(es);
        tails.push(tail);
    }
    let mut faces: Vec<Vec<FaceId>> = vec![];
    for p in 0..m {
        match &parts[p] {
            Part::Std { fit, name, exact, .. } => {
                let (u0, u1) = ends_of(fit);
                let rails: Vec<EdgeId> = (0..5).map(|t| tool.add_edge(Curve::BSpline(fit.cols[TRACKS[t]].clone()), u0, u1, jv[p][t], jv[p + 1][t])).collect();
                let strips = [
                    exact.clone().unwrap_or_else(|| Surface::BSpline(Box::new(blends[p].clone().unwrap()))),
                    Surface::BSpline(Box::new(ruled(fit, TRACKS[1], TRACKS[2])?)),
                    Surface::BSpline(Box::new(ruled(fit, TRACKS[2], TRACKS[3])?)),
                    Surface::BSpline(Box::new(ruled(fit, TRACKS[3], TRACKS[4])?)),
                    Surface::BSpline(Box::new(ruled(fit, TRACKS[4], TRACKS[0])?)),
                ];
                // (the exact surface takes the fit's side: its own normal may point the other way)
                let exact_sense = match exact {
                    Some(sx) => {
                        let bp = blends[p].as_ref().unwrap();
                        let (um, vm) = (0.5 * (bp.knots_u[0] + bp.knots_u[bp.knots_u.len() - 1]), 0.5 * (bp.knots_v[0] + bp.knots_v[bp.knots_v.len() - 1]));
                        let q = bp.eval(um, vm);
                        let (u, v, _) = sx.closest_point(q);
                        sx.normal(u, v).dot(bp.normal(um, vm)) > 0.0
                    }
                    None => true,
                };
                let mut fs = vec![];
                for s in 0..5 {
                    let nm = if s == 0 { name.clone() } else { FaceName::other(feature, &format!("TA{s}")) };
                    let f = tool.add_face(shell, strips[s].clone(), s != 0 || exact_sense, nm);
                    let lp = tool.add_loop(f);
                    tool.add_coedge(lp, rails[s], false, None);
                    tool.add_coedge(lp, cross[p + 1][s], false, None);
                    if let (0, Some((e, _))) = (s, tails[p + 1]) {
                        tool.add_coedge(lp, e, false, None);
                    }
                    tool.add_coedge(lp, rails[(s + 1) % 5], true, None);
                    if let (0, Some((e, _))) = (s, tails[p]) {
                        tool.add_coedge(lp, e, true, None);
                    }
                    tool.add_coedge(lp, cross[p][s], true, None);
                    fs.push(f);
                }
                faces.push(fs);
            }
            Part::Wedge(w) => {
                let (ja, jb) = (jv[p], jv[p + 1]);
                let flat = w.facet.is_none();
                let (fa, fb) = (&w.fits[0], &w.fits[1]);
                let pos = |tool: &Body, v: VertexId| tool.vertex(v).p;
                let v_am = tool.add_vertex(w.dense[0]);
                let v_m = match (w.split, flat) {
                    (Some(0), _) => tails[p].map(|x| x.1).ok_or_else(|| failed("junction: mitre end on a section"))?,
                    (Some(_), _) => tails[p + 1].map(|x| x.1).ok_or_else(|| failed("junction: mitre end on a section"))?,
                    (None, true) => ja[1],
                    (None, false) => tool.add_vertex(w.dense[ND - 1]),
                };
                let v_a2 = tool.add_vertex(w.a2c);
                let rail = |tool: &mut Body, f: &Fit, t: usize, va: VertexId, vb: VertexId| {
                    let (u0, u1) = ends_of(f);
                    tool.add_edge(Curve::BSpline(f.cols[TRACKS[t]].clone()), u0, u1, va, vb)
                };
                let line = |tool: &mut Body, va: VertexId, vb: VertexId| -> Result<EdgeId, BlendError> {
                    let (pa, pb) = (tool.vertex(va).p, tool.vertex(vb).p);
                    let d = pb - pa;
                    let len = d.len();
                    if len < 1e-9 {
                        return Err(failed("junction: degenerate mitre closure"));
                    }
                    Ok(tool.add_edge(Curve::Line { o: pa, d: d / len }, 0.0, len, va, vb))
                };
                let e_aa = rail(&mut tool, fa, 0, ja[0], v_am);
                let e_ab = rail(&mut tool, fb, 0, jb[0], v_am);
                let e_ba = if flat || w.split == Some(0) { None } else { Some(rail(&mut tool, fa, 1, ja[1], v_m)) };
                let e_bb = if flat || w.split == Some(1) { None } else { Some(rail(&mut tool, fb, 1, jb[1], v_m)) };
                let (sa, sb, mitre) = match &w.surfs {
                    [None, None] => {
                        let (pa, pb) = (blend_patch(fa)?, blend_patch(fb)?);
                        let c = pa.iso_u(ends_of(fa).1);
                        (Surface::BSpline(Box::new(pa)), Surface::BSpline(Box::new(pb)), c)
                    }
                    [x, y] => {
                        // (on an exact surface the patch's side at the mitre is the mitre's samples, which lie on both rounds)
                        let mut u = vec![0.0; ND];
                        for i in 1..ND {
                            u[i] = u[i - 1] + w.dense[i].dist(w.dense[i - 1]).max(1e-12);
                        }
                        let tot = u[ND - 1];
                        for x in &mut u {
                            *x /= tot;
                        }
                        u[ND - 1] = 1.0;
                        let c = ck_geom::fit::interpolate_with(&w.dense, 3, &u, ck_geom::fit::averaged_knots(&u, 3)).map_err(|e| failed(&format!("junction: mitre curve: {e}")))?;
                        let sa = match x {
                            Some(s) => s.clone(),
                            None => Surface::BSpline(Box::new(blend_patch(fa)?)),
                        };
                        let sb = match y {
                            Some(s) => s.clone(),
                            None => Surface::BSpline(Box::new(blend_patch(fb)?)),
                        };
                        (sa, sb, c)
                    }
                };
                let (t0, t1) = mitre.domain();
                let e_mit = tool.add_edge(Curve::BSpline(mitre), t0, t1, v_am, v_m);
                let e_b2 = line(&mut tool, ja[2], jb[2])?;
                let e_q = line(&mut tool, ja[3], jb[3])?;
                let e_a2a = rail(&mut tool, fa, 4, ja[4], v_a2);
                let e_a2b = rail(&mut tool, fb, 4, jb[4], v_a2);
                let e_am = line(&mut tool, v_am, v_a2)?;
                // (the piece of the crease: the very curve the imprint is told for the faces beside it, so that the cut and
                // this edge are one)
                let e_l = if flat {
                    None
                } else {
                    let c = segment_curve(pos(&tool, ja[1]), pos(&tool, jb[1])).ok_or_else(|| failed("junction: crease piece"))?;
                    Some(tool.add_edge(c, 0.0, 1.0, ja[1], jb[1]))
                };
                let bil = |tool: &Body, a: VertexId, c: VertexId, d: VertexId, e: VertexId| Surface::BSpline(Box::new(BSplineSurface::bilinear(pos(tool, a), pos(tool, c), pos(tool, d), pos(tool, e))));
                // (a face's loop runs anticlockwise about its outward normal: the sense is set to make it so, whichever way
                // the surface's own normal points; `at` are the loop's corners in order)
                let add = |tool: &mut Body, surf: Surface, name: FaceName, lp: Vec<(Option<EdgeId>, bool)>, at: &[VertexId], want: Option<bool>| -> FaceId {
                    let ps: Vec<Vec3> = at.iter().map(|&v| tool.vertex(v).p).collect();
                    let mut area = Vec3::ZERO;
                    let mut mid = Vec3::ZERO;
                    for i in 0..ps.len() {
                        area = area + (ps[i] - ps[0]).cross(ps[(i + 1) % ps.len()] - ps[0]);
                        mid = mid + ps[i] / ps.len() as f64;
                    }
                    let (u, v, _) = surf.closest_point(mid);
                    let mut sense = area.dot(surf.normal(u, v)) >= 0.0;
                    let mut lp = lp;
                    // (a given sense is met by running the loop the other way round)
                    if want.is_some_and(|w| w != sense) {
                        lp.reverse();
                        for x in &mut lp {
                            x.1 = !x.1;
                        }
                        sense = !sense;
                    }
                    let f = tool.add_face(shell, surf, sense, name);
                    let l = tool.add_loop(f);
                    for (e, rev) in lp {
                        if let Some(e) = e {
                            tool.add_coedge(l, e, rev, None);
                        }
                    }
                    f
                };
                let leg = |s: usize| FaceName::other(feature, &format!("TA{s}"));
                let mut fs = vec![];
                fs.push(add(&mut tool, sa, w.names[0].clone(), vec![(Some(e_aa), false), (Some(e_mit), false), (e_ba, true), (Some(cross[p][0]), true)], &[ja[0], v_am, v_m, ja[1]], None));
                fs.push(add(&mut tool, sb, w.names[1].clone(), vec![(Some(e_ab), false), (Some(e_mit), false), (e_bb, true), (Some(cross[p + 1][0]), true)], &[jb[0], v_am, v_m, jb[1]], None));
                fs.push(add(&mut tool, Surface::BSpline(Box::new(ruled(fa, TRACKS[4], TRACKS[0])?)), leg(4), vec![(Some(e_a2a), false), (Some(e_am), true), (Some(e_aa), true), (Some(cross[p][4]), true)], &[ja[4], v_a2, v_am, ja[0]], None));
                fs.push(add(&mut tool, Surface::BSpline(Box::new(ruled(fb, TRACKS[4], TRACKS[0])?)), leg(4), vec![(Some(e_a2b), false), (Some(e_am), true), (Some(e_ab), true), (Some(cross[p + 1][4]), true)], &[jb[4], v_a2, v_am, jb[0]], None));
                let lleg = if flat {
                    let (o, x, y) = (pos(&tool, ja[1]), pos(&tool, ja[2]), pos(&tool, jb[2]));
                    let n = (x - o).cross(y - o).try_normalize().ok_or_else(|| failed("junction: degenerate mitre closure"))?;
                    Surface::plane(o, n)
                } else {
                    bil(&tool, ja[1], jb[1], ja[2], jb[2])
                };
                let corners: Vec<VertexId> = if flat { vec![ja[1], jb[2], ja[2]] } else { vec![ja[1], jb[1], jb[2], ja[2]] };
                fs.push(add(&mut tool, lleg, leg(1), vec![(e_l, false), (Some(cross[p + 1][1]), false), (Some(e_b2), true), (Some(cross[p][1]), true)], &corners, None));
                let s = bil(&tool, ja[2], jb[2], ja[3], jb[3]);
                fs.push(add(&mut tool, s, leg(2), vec![(Some(e_b2), false), (Some(cross[p + 1][2]), false), (Some(e_q), true), (Some(cross[p][2]), true)], &[ja[2], jb[2], jb[3], ja[3]], None));
                let s = bil(&tool, ja[3], jb[3], ja[4], jb[4]);
                fs.push(add(&mut tool, s, leg(3), vec![(Some(e_q), false), (Some(cross[p + 1][3]), false), (Some(e_a2b), false), (Some(e_a2a), true), (Some(cross[p][3]), true)], &[ja[3], jb[3], jb[4], v_a2, ja[4]], None));
                if let Some((surf, sense)) = &w.facet {
                    fs.push(add(&mut tool, surf.clone(), w.names[2].clone(), match w.split {
                        Some(0) => vec![(tails[p].map(|x| x.0), true), (e_bb, true), (e_l, true)],
                        Some(_) => vec![(e_ba, false), (tails[p + 1].map(|x| x.0), false), (e_l, true)],
                        None => vec![(e_ba, false), (e_bb, true), (e_l, true)],
                    }, &[ja[1], v_m, jb[1]], Some(*sense)));
                }
                faces.push(fs);
            }
        }
    }
    for (end, j) in [0usize, m].into_iter().enumerate() {
        let sec = sec_at(j)?;
        let pts: Vec<Vec3> = TRACKS.iter().map(|&c| sec.pts[c]).collect();
        let mut area = Vec3::ZERO;
        for q in 0..5 {
            area = area + pts[q].cross(pts[(q + 1) % 5]);
        }
        let n = area.try_normalize().ok_or_else(|| failed("junction: degenerate cap"))?;
        let f = tool.add_face(shell, Surface::plane(pts[0], n), true, FaceName::other(feature, &format!("TC{end}")));
        let lp = tool.add_loop(f);
        for s in 0..5 {
            tool.add_coedge(lp, cross[j][s], false, None);
            if let (0, Some((e, _))) = (s, tails[j]) {
                tool.add_coedge(lp, e, false, None);
            }
        }
    }
    let (_, vol) = ck_topo::orient::orient_body_volume_quick(&mut tool);
    if !(vol > 0.0) {
        return Err(failed(&format!("junction: tool volume {vol}")));
    }
    if super::diag::on() {
        dbg(&format!("junction: tool built: {m} pieces, volume {vol:.4}, issues {:?}", ck_topo::check::check(&tool, 1e-5)));
    }
    Ok((tool, faces))
}

/// What a piece of the tool rests on, for the imprint.
enum Rest {
    Run(FaceId),
    Pivot([FaceId; 2]),
    Wedge { beside: [FaceId; 2], facet: bool, seg: (Vec3, Vec3) },
}

/// The band of one chain, joined to `b`. `picks[i]` is the edge of pick `i` on `b`. Blend faces are named `B<pick>` of
/// `feature`, the patches at the creases `Vj<n>` counting on from `*npiv`.
#[allow(clippy::too_many_arguments)]
fn build_chain(b: &Body, ch: &Chain, picks: &[Option<EdgeId>], sel: &[EdgeId], runons: &[(usize, Vec3, Vec3)], r: f64, feature: &str, tol: f64, npiv: &mut usize, min_facet: f64, low: &std::cell::Cell<bool>) -> Result<Body, BlendError> {
    use super::diag::{failed, unsupported};
    let nr = ch.runs.len();
    let mid_of = |run: &Run| b.edge_mid(run.edges[run.edges.len() / 2]);
    let sh = Sup::of_face(b, ch.hub, mid_of(&ch.runs[0]));
    let sgs: Vec<Sup> = ch.runs.iter().map(|run| Sup::of_face(b, run.g, mid_of(run))).collect();
    let sls: Vec<Sup> = ch.creases.iter().map(|&(e, _)| Sup::of_edge(b, e)).collect();
    // ---- the key stations: both ends, and where each run meets a crease
    let two_plane = |v: Vec3, sg: &Sup| -> Option<Vec3> {
        let (_, n1, _) = sh.sd(b, v + (sh.sd(b, v)?.1) * (1e-3 * r))?;
        let (_, n2, _) = sg.sd(b, v + (sg.sd(b, v)?.1) * (1e-3 * r))?;
        let den = 1.0 + n1.dot(n2);
        (den > 0.05).then(|| v + (n1 + n2) * (r / den))
    };
    let end_station = |which: usize| -> Result<(Station, Vec3), BlendError> {
        let (run, sg) = if which == 0 { (&ch.runs[0], &sgs[0]) } else { (&ch.runs[nr - 1], &sgs[nr - 1]) };
        let v = ch.ends[which];
        let e = if which == 0 { run.edges[0] } else { run.edges[run.edges.len() - 1] };
        let vp = b.vertex(v).p;
        let guess = two_plane(vp, sg).ok_or_else(|| failed("junction: end guess"))?;
        // (an end that ran into a wall of the input body still does, whatever an earlier band has put there since)
        let known = picks.iter().position(|p| *p == Some(e)).and_then(|i| runons.iter().find(|x| x.0 == i));
        let end = match known {
            Some(&(_, at, out)) => Some(End::RunOn(out)).filter(|_| at.dist(vp) < 4.0 * r),
            None => None,
        };
        let (vp, guess) = match known {
            Some(&(_, at, _)) if end.is_some() => (at, guess + (at - vp)),
            _ => (vp, guess),
        };
        let (o, n, guess) = match end.or_else(|| end_at(b, sel, ch.hub, run.g, e, v, r)) {
            Some(End::Flush(o, n)) => (o, n, guess),
            // into the material behind the end: far enough for the whole section to lie in it
            Some(End::RunOn(out)) => (vp + out * (1.5 * r), out, guess + out * (1.5 * r)),
            _ => return Err(unsupported("junction: the chain ends neither flush on a plane nor in the material")),
        };
        let st = station(b, r, &sh, sg, o, n, guess).ok_or_else(|| failed("junction: the ball does not fit at the chain end"))?;
        // the direction along the edge away from this end
        let away = (b.vertex(other_vertex(b, e, v)).p - b.vertex(v).p).try_normalize().ok_or_else(|| failed("junction: end edge"))?;
        Ok((st, away))
    };
    let (st0, away0) = end_station(0)?;
    let (st1, _) = end_station(1)?;
    let mut keys: Vec<(Station, Station)> = vec![]; // per crease: (the run before ends, the run after starts)
    for (i, &(_, v)) in ch.creases.iter().enumerate() {
        let vp = b.vertex(v).p;
        let mut pair = vec![];
        for sg in [&sgs[i], &sgs[i + 1]] {
            let guess = two_plane(vp, sg).ok_or_else(|| failed("junction: crease guess"))?;
            pair.push(crease_station(b, r, &sh, sg, &sls[i], guess).ok_or_else(|| failed("junction: the ball does not reach the crease"))?);
        }
        let after = pair.pop().unwrap();
        keys.push((pair.pop().unwrap(), after));
    }
    // ---- the pieces, marched in order; at each crease a mitre where it is worth one, else a pivot
    enum Pre {
        Std(Piece),
        Mitre(Mitre, usize),
    }
    let mut pre: Vec<Pre> = vec![];
    let mut dir = away0;
    for i in 0..nr {
        let start = if i == 0 { &st0 } else { &keys[i - 1].1 };
        let end = if i + 1 == nr { &st1 } else { &keys[i].0 };
        let (sts, te) = march(b, r, &sh, &sgs[i], start, end, dir).ok_or_else(|| failed("junction: the ball could not be rolled along a face"))?;
        let k = ch.runs[i].edges.iter().filter_map(|e| picks.iter().position(|p| p.as_ref() == Some(e))).min().ok_or_else(|| failed("junction: a run without a pick"))? as u32;
        // (at crease `j`, for the run before it (`side` 0) or after it: its own face's normal leaning half way to the
        // other's, so that the two runs' legs differ even where their contacts meet in one point)
        let into = |j: usize, side: usize| -> Option<Leg> {
            let (a, c) = (&keys[j].0, &keys[j].1);
            let (na, nc) = ((a.c - a.b) / r, (c.c - c.b) / r);
            let (own, other, st) = if side == 0 { (na, nc, a) } else { (nc, na, c) };
            let lean = own + other * 0.5;
            Some(Leg { dir: lean.try_normalize()?, vertex: b.vertex(ch.creases[j].1).p, back: (st.c - st.a) / r + lean })
        };
        let legs = [if i > 0 { into(i - 1, 1) } else { None }, if i + 1 < nr { into(i, 0) } else { None }];
        pre.push(Pre::Std(Piece { s2: sgs[i].clone(), run: Some((ch.runs[i].g, k)), beside: [None, None], sts, legs }));
        dir = te;
        if i + 1 < nr {
            let (a, c) = (&keys[i].0, &keys[i].1);
            let vp = b.vertex(ch.creases[i].1).p;
            let mitre = find_mitre(b, r, &sh, [&sgs[i], &sgs[i + 1]], vp, [a, c], dir).filter(|mt| {
                let exact = analytic_round(&sh, &sgs[i], a.c, r).is_some() && analytic_round(&sh, &sgs[i + 1], c.c, r).is_some();
                if super::diag::on() {
                    dbg(&format!(
                        "junction: crease {i}: mitre degenerate {} on_section {} exact {exact} facet height {:?}",
                        mt.degenerate,
                        mt.on_section,
                        sls[i].sd(b, mt.pts[ND - 1]).map(|x| x.0)
                    ));
                }
                if mt.degenerate {
                    // (no facet: the patches are three-sided, which only an exact surface carries)
                    exact
                } else if mt.on_section && !exact {
                    false
                } else {
                    // (a low facet does not survive the boolean: at 0.06 mm its fragments could not be told inside from
                    // outside, at 0.1 mm they could; the pivot's patch differs from such a mitre by next to nothing)
                    let h = sls[i].sd(b, mt.pts[ND - 1]).map(|x| x.0);
                    let take = matches!(sls[i], Sup::Line { .. }) && h.is_some_and(|x| x >= min_facet);
                    if take && h.is_some_and(|x| x < MIN_FACET) {
                        low.set(true);
                    }
                    take
                }
            });
            if let Some(mt) = mitre {
                // (the chain's direction where the next run starts: from the ball on both faces towards that station; at a
                // right-angled corner the run's tangent is square to the direction before the crease, which says nothing)
                let star = mt.paths[0].sts.last().map_or(a.c, |s| s.c);
                dir = tangent(c, c.c - star).unwrap_or(dir);
                pre.push(Pre::Mitre(mt, i));
                continue;
            }
            if a.c.dist(c.c) < 1e-6 * (1.0 + r) {
                // (the two faces are tangent across the "crease": no pivot)
                continue;
            }
            let (sts, te) = march(b, r, &sh, &sls[i], a, c, dir).ok_or_else(|| failed("junction: the ball could not be turned over a crease"))?;
            pre.push(Pre::Std(Piece { s2: sls[i].clone(), run: None, beside: [Some(ch.runs[i].g), Some(ch.runs[i + 1].g)], sts, legs: [into(i, 0), into(i, 1)] }));
            dir = te;
        }
    }
    if super::diag::on() {
        for (i, p) in pre.iter().enumerate() {
            match p {
                Pre::Std(p) => {
                    let (a, c) = (&p.sts[0], &p.sts[p.sts.len() - 1]);
                    dbg(&format!(
                        "junction: piece {i} {} {} stations, centre ({:.4},{:.4},{:.4}) -> ({:.4},{:.4},{:.4})",
                        if p.run.is_some() { "run" } else { "pivot" }, p.sts.len(), a.c.x, a.c.y, a.c.z, c.c.x, c.c.y, c.c.z
                    ));
                }
                Pre::Mitre(mt, _) => {
                    let (a, m) = (mt.pts[0], mt.pts[ND - 1]);
                    dbg(&format!("junction: piece {i} mitre from ({:.4},{:.4},{:.4}) on the hub to ({:.4},{:.4},{:.4}), facet {}", a.x, a.y, a.z, m.x, m.y, m.z, !mt.degenerate));
                }
            }
        }
    }
    // ---- how far the legs reach into the material
    let mut kk = 0.5 * r;
    for f in [1.0, 0.6, 0.35, 0.2, 0.1] {
        kk = 0.5 * r * f;
        let inside = pre.iter().all(|p| {
            let Pre::Std(p) = p else { return true };
            let step = (p.sts.len() / 6).max(1);
            p.sts.iter().step_by(step).chain(p.sts.last()).all(|st| match section(st, 1.0, r, kk) {
                Ok(sc) => [NV, NV + 1, NV + 2].iter().all(|&j| ck_topo::region::classify_near(b, sc.pts[j], 1e-3) != ck_topo::region::Containment::Outside),
                Err(_) => true,
            })
        });
        if inside {
            break;
        }
    }
    // ---- fit: the runs and pivots first, then the mitres between them
    let mut parts: Vec<Option<Part>> = vec![];
    let mut rests: Vec<Rest> = vec![];
    // per piece: the stations of its round continued past its ends into the mitres beside it (the mitre's path of this
    // round, from the crease's key station to the ball on both faces): before its first station and after its last
    let exts: Vec<(Vec<Station>, Vec<Station>)> = (0..pre.len())
        .map(|q| {
            let before = match q.checked_sub(1).map(|x| &pre[x]) {
                Some(Pre::Mitre(mt, _)) => mt.paths[1].sts.iter().skip(1).rev().cloned().collect(),
                _ => vec![],
            };
            let after = match pre.get(q + 1) {
                Some(Pre::Mitre(mt, _)) => mt.paths[0].sts.iter().skip(1).cloned().collect(),
                _ => vec![],
            };
            (before, after)
        })
        .collect();
    for (q, p) in pre.iter_mut().enumerate() {
        match p {
            Pre::Std(p) => {
                let (fit, secs) = refine(b, r, &sh, p, kk)?;
                let (name, rest) = match p.run {
                    Some((g, k)) => (FaceName::blend(feature, k), Rest::Run(g)),
                    None => {
                        *npiv += 1;
                        (FaceName::other(feature, &format!("Vj{}", *npiv - 1)), Rest::Pivot([p.beside[0].unwrap(), p.beside[1].unwrap()]))
                    }
                };
                // a run whose round is a cylinder or a torus: that surface, where every station's contacts lie on it
                let exact = p.run.and_then(|_| analytic_round(&sh, &p.s2, p.sts[p.sts.len() / 2].c, r)).filter(|sx| {
                    p.sts.iter().all(|st| [st.a, st.b].iter().all(|&q| sx.closest_point(q).2.dist(q) <= 1e-7 * (1.0 + r)))
                });
                // a free-form run with a mitre beside it: its round fitted on through the mitres, one surface for the run
                // and the mitre patches on its side, so that they are one face (as the cylinders and tori above)
                let exact = match (&exact, p.run, &exts[q]) {
                    (None, Some(_), (bx, ax)) if !bx.is_empty() || !ax.is_empty() => {
                        let mut sts: Vec<Station> = bx.clone();
                        sts.extend(p.sts.iter().cloned());
                        sts.extend(ax.iter().cloned());
                        sts.dedup_by(|x, y| x.c.dist(y.c) < 1e-9 * (1.0 + r));
                        let mut whole = Piece { s2: p.s2.clone(), run: p.run, beside: [None, None], sts, legs: [None, None] };
                        refine(b, r, &sh, &mut whole, kk).ok().and_then(|(f, _)| blend_patch(&f).ok()).map(|s| Surface::BSpline(Box::new(s)))
                    }
                    _ => exact,
                };
                parts.push(Some(Part::Std { fit, secs, name, exact }));
                rests.push(rest);
            }
            Pre::Mitre(mt, i) => {
                parts.push(None);
                rests.push(Rest::Wedge { beside: [ch.runs[*i].g, ch.runs[*i + 1].g], facet: !mt.degenerate, seg: (keys[*i].0.b, keys[*i].1.b) });
            }
        }
    }
    for q in 0..pre.len() {
        let Pre::Mitre(mt, i) = &pre[q] else { continue };
        let i = *i;
        let foot = |p: Option<&Option<Part>>, first: bool| match p {
            Some(Some(Part::Std { secs, .. })) => Ok(if first { secs[0].pts[NV + 2] } else { secs[secs.len() - 1].pts[NV + 2] }),
            _ => Err(failed("junction: a mitre without a run beside it")),
        };
        let (a2s, a2e) = (foot(q.checked_sub(1).and_then(|x| parts.get(x)), false)?, foot(parts.get(q + 1), true)?);
        let a2c = (a2s + a2e) * 0.5;
        let (near, far) = (mt.near, 1 - mt.near);
        let dmu = 1.0 / (NV - 1) as f64;
        let col = |j: usize| 4 * j;
        // the nearer round: straight to its mitre points; the farther one: its side at the crease follows the cut with the
        // nearer face's extension
        let near_coord = |lam: f64, j: usize| (lam * mt.tau_near[col(j)], j as f64 * dmu);
        let (tau_m, v_m) = mt.on_far[ND - 1];
        let facet_v = |tau: f64| -> f64 {
            if mt.degenerate || tau <= 0.0 {
                return 1.0;
            }
            let Some(st) = mt.paths[far].at(b, r, &sh, &sgs[i + far], tau) else { return 1.0 };
            let g = |v: f64| sgs[i + near].sd(b, arc_point(&st, v)).map_or(0.0, |x| x.0);
            if g(1.0) <= 0.0 {
                return 1.0;
            }
            // (the section may dip through the face's extension twice: the facet's side is the crossing next to the
            // section's far end, where it comes out to the void side for good)
            let Some(k) = (1..=64).find(|&k| g(1.0 - k as f64 / 64.0) < 0.0) else { return 1.0 };
            let (mut lo, mut hi) = (1.0 - k as f64 / 64.0, 1.0 - (k - 1) as f64 / 64.0);
            for _ in 0..50 {
                let mid = 0.5 * (lo + hi);
                if g(mid) < 0.0 {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            0.5 * (lo + hi)
        };
        let far_coord = |lam: f64, j: usize| {
            let (t, v) = mt.on_far[col(j)];
            let side = if lam >= 1.0 { v_m } else { facet_v(lam * tau_m) };
            (lam * t, (lam * v + j as f64 * dmu * (side - lam * v_m)).clamp(0.0, 1.0))
        };
        let last: Vec<Vec3> = (0..NV).map(|j| mt.pts[col(j)]).collect();
        let fit_near = wedge_fit(b, r, &sh, &sgs[i + near], &mt.paths[near], &near_coord, &last, (if near == 0 { a2s } else { a2e }, a2c))?.0;
        let fit_far = wedge_fit(b, r, &sh, &sgs[i + far], &mt.paths[far], &far_coord, &last, (if far == 0 { a2s } else { a2e }, a2c))?.0;
        let fits = if near == 0 { [fit_near, fit_far] } else { [fit_far, fit_near] };
        // (each patch takes its run's face surface where the run has one, four-sided or not: after the boolean it is merged
        // into the run's face, `merge_round_patches`, so that the round is one face up to the mitre, as the rolling ball leaves
        // it; otherwise exact surfaces only for three-sided patches: a four-sided one on an exact cylinder ON ITS OWN took the
        // display mesher 10 s for 30 triangles in the blend's guard, as a fitted patch it meshes at once)
        let run_exact = |x: Option<&Option<Part>>| match x {
            Some(Some(Part::Std { exact, .. })) => exact.clone(),
            _ => None,
        };
        let run_name = |x: Option<&Option<Part>>| match x {
            Some(Some(Part::Std { name, .. })) => Some(name.clone()),
            _ => None,
        };
        // (`onto`: the names of the two runs, which the patches take: the boolean may fuse a patch with its run, and the face
        // then keeps the run's name whichever it came from)
        let (before, after) = (q.checked_sub(1).and_then(|x| parts.get(x)), parts.get(q + 1));
        let (surfs, onto) = match (run_exact(before), run_exact(after)) {
            (None, None) => match (analytic_round(&sh, &sgs[i], keys[i].0.c, r), analytic_round(&sh, &sgs[i + 1], keys[i].1.c, r)) {
                (Some(x), Some(y)) if mt.degenerate || mt.on_section => ([Some(x), Some(y)], [None, None]),
                _ => ([None, None], [None, None]),
            },
            // (one side on its run's exact surface, the other a fit where its run is free-form)
            (x, y) => {
                let na = x.is_some().then(|| run_name(before)).flatten();
                let nb = y.is_some().then(|| run_name(after)).flatten();
                ([x, y], [na, nb])
            }
        };
        // (the facet lies on the nearer face's surface and takes its sense: the boolean fuses the two into one face)
        let facet = (!mt.degenerate).then(|| (b.face(ch.runs[i + near].g).surface.clone(), b.face(ch.runs[i + near].g).sense));
        let mut names = [0, 1, 2].map(|k| FaceName::other(feature, &format!("Vj{}", *npiv + k)));
        *npiv += 3;
        for (k, nm) in onto.into_iter().enumerate() {
            if let Some(nm) = nm {
                names[k] = nm;
            }
        }
        if super::diag::on_level(2) {
            eprintln!("junction mitre {q}: near {near} tau_near {:?}", mt.tau_near.iter().step_by(4).collect::<Vec<_>>());
            eprintln!("junction mitre {q}: on_far {:?} totals {:.5} {:.5}", mt.on_far.iter().step_by(4).collect::<Vec<_>>(), mt.paths[0].total(), mt.paths[1].total());
            for (w, f) in fits.iter().enumerate() {
                let (u0, u1) = (f.ku[0], f.ku[f.ku.len() - 1]);
                for t in [0usize, 1] {
                    let row: Vec<String> = (0..=8).map(|k| { let q = f.cols[TRACKS[t]].eval(u0 + (u1 - u0) * k as f64 / 8.0); format!("({:.4},{:.4},{:.4})", q.x, q.y, q.z) }).collect();
                    eprintln!("junction mitre {q}: patch {w} track {t}: {}", row.join(" "));
                }
            }
        }
        let split = mt.on_section.then_some(far);
        parts[q] = Some(Part::Wedge(Box::new(WedgePart { fits, surfs, facet, dense: mt.pts.clone(), names, a2c, split })));
    }
    let parts: Vec<Part> = parts.into_iter().flatten().collect();
    let (tool, tfaces) = build_tool(&parts, feature)?;
    // ---- the contacts, told to the imprint
    let rail = |f: &Fit, t: usize| Curve::BSpline(f.cols[TRACKS[t]].clone());
    let run_faces: Vec<FaceId> = ch.runs.iter().map(|x| x.g).collect();
    let corner_spheres: Vec<FaceId> = b
        .face_ids()
        .filter(|&f| matches!(b.face(f).surface, Surface::Sphere { .. }) && matches!(&b.face(f).name.role, Role::Other(o) if o.starts_with("Vc")))
        .collect();
    let flush_faces: Vec<FaceId> = b
        .face_ids()
        .filter(|&f| {
            let Surface::Plane { frame } = &b.face(f).surface else { return false };
            [&st0, &st1].iter().any(|st| match (st.a - st.c).cross(st.b - st.c).try_normalize() {
                Some(n) => n.cross(frame.z).len() < 1e-9 && (frame.o - st.c).dot(n).abs() < 1e-7 * (1.0 + r),
                None => false,
            })
        })
        .collect();
    // (the planes of the corner blocks, each with an arc on its sphere: the band touches the one it ends on along the cap and
    // the other two in points; left to the generic intersection, a spline strip grazing such a plane took 6 s to march)
    let block_planes: Vec<FaceId> = b
        .face_ids()
        .filter(|&f| matches!(b.face(f).surface, Surface::Plane { .. }) && b.face_edges(f).iter().any(|&e| b.edge_faces(e).iter().any(|g| corner_spheres.contains(g))))
        .collect();
    let hook_inner = |f: FaceId, g: FaceId| -> Option<Vec<Curve>> {
        let (p, s) = tfaces.iter().enumerate().find_map(|(p, fs)| fs.iter().position(|&x| x == g).map(|s| (p, s)))?;
        // the sphere of a corner block: the band ends on the block's plane, tangent to the sphere along the cap's arc; and the
        // plane an end lies flush on: the strips only reach it with their end edges, which the cap brings
        if corner_spheres.contains(&f) || flush_faces.contains(&f) || block_planes.contains(&f) {
            return Some(vec![]);
        }
        match (&parts[p], &rests[p]) {
            (Part::Std { fit, .. }, rest) => {
                if f == ch.hub {
                    return match s {
                        0 => Some(vec![]),
                        4 => Some(vec![rail(fit, 0)]),
                        _ => None,
                    };
                }
                if !run_faces.contains(&f) || (s != 0 && s != 1) {
                    return None;
                }
                match rest {
                    // its own face: tangent along the contact curve, which the leg crosses it on
                    Rest::Run(own) if *own == f => Some(if s == 0 { vec![] } else { vec![rail(fit, 1)] }),
                    // a pivot: both faces beside the crease meet the patch and its leg along the crease
                    Rest::Pivot(beside) if beside.contains(&f) => Some(vec![rail(fit, 1)]),
                    // another face of the chain: at most a touch in a point
                    _ => Some(vec![]),
                }
            }
            (Part::Wedge(w), Rest::Wedge { beside, facet, seg }) => {
                if f == ch.hub {
                    return match s {
                        0 | 1 => Some(vec![]),
                        2 => Some(vec![rail(&w.fits[0], 0)]),
                        3 => Some(vec![rail(&w.fits[1], 0)]),
                        _ => None,
                    };
                }
                if !run_faces.contains(&f) {
                    return None;
                }
                match s {
                    // the patches touch the chain's faces in points or along contact lines beyond the faces' ends
                    0 | 1 => Some(vec![]),
                    // the leg at the crease and the facet meet the two faces beside it along the crease
                    4 | W_FACET if *facet && beside.contains(&f) => Some(segment_curve(seg.0, seg.1).into_iter().collect()),
                    4 | W_FACET => Some(vec![]),
                    _ => None,
                }
            }
            _ => None,
        }
    };
    let hook = |f: FaceId, g: FaceId| -> Option<Vec<Curve>> {
        let res = hook_inner(f, g);
        if super::diag::on_level(2) {
            let at = tfaces.iter().enumerate().find_map(|(p, fs)| fs.iter().position(|&x| x == g).map(|s| (p, s)));
            eprintln!("junction hook: {} x tool {:?} ({}) -> {:?}", b.face_id_str(f), at, tool.face_id_str(g), res.as_ref().map(|v| v.len()));
        }
        res
    };
    let first_run = parts.iter().find_map(|p| match p {
        Part::Std { name, .. } if matches!(name.role, Role::Blend(_)) => Some(name.clone()),
        _ => None,
    });
    let first_run = first_run.ok_or_else(|| failed("junction: no run"))?;
    let mut hint: Vec<String> = vec![b.face_id_str(ch.hub)];
    for run in &ch.runs {
        let id = b.face_id_str(run.g);
        if !hint.contains(&id) {
            hint.push(id);
        }
    }
    let (mut out, _) = super::apply::apply_tool_hooked(b, &tool, Op::Union, &first_run, hint, tol.max(FF_TOL), Some(&hook))?;
    // the imprint welded at FF_TOL: vertices back onto the tool's own, edges re-fitted to their faces (as `freeform.rs`)
    for v in out.vertex_ids().collect::<Vec<_>>() {
        let p = out.vertex(v).p;
        let near = tool.vertex_ids().map(|w| tool.vertex(w).p).filter(|q| q.dist(p) <= 2.0 * FF_TOL).min_by(|a, c| a.dist(p).total_cmp(&c.dist(p)));
        if let Some(q) = near {
            out.vertex_mut(v).p = q;
        }
    }
    let input_verts: Vec<Vec3> = b.vertex_ids().map(|v| b.vertex(v).p).collect();
    super::freeform::collapse_short_edges_keeping(&mut out, 6.0 * FF_TOL, &input_verts);
    crate::surfacing::trim::settle_vertices(&mut out, tol);
    super::freeform::refit_edges_on_faces(&mut out);
    crate::surfacing::trim::snap_edge_ends(&mut out, tol);
    merge_round_patches(&mut out, feature);
    Ok(out)
}

/// The patches of a mitre that lie on their run's exact surface (`WedgePart::surfs`), merged into the run's face: the round
/// of one run is one face from mitre to mitre (a cylinder or a torus), as the rolling ball leaves it and as other modellers
/// keep it (NIST CTC 05 Fillet1: the floor rounds round a boss are 8 faces, not 8 runs and 12 patches).
fn merge_round_patches(out: &mut Body, feature: &str) {
    loop {
        let mut done = false;
        let runs: Vec<FaceId> = out.face_ids().filter(|&f| out.face(f).name.feature == feature && matches!(out.face(f).name.role, Role::Blend(_))).collect();
        'runs: for f in runs {
            for e in out.face_edges(f) {
                let fs = out.edge_faces(e);
                let Some(&g) = fs.iter().find(|&&g| g != f) else { continue };
                let nm = &out.face(g).name;
                // (a patch of the mitre on the run's surface carries the run's name, see `build_chain`)
                let patch = nm.feature == feature && (matches!(&nm.role, Role::Other(o) if o.starts_with("Vj")) || nm.role == out.face(f).name.role);
                if fs.len() == 2 && patch && out.face(g).surface == out.face(f).surface && out.face(g).sense == out.face(f).sense && out.face(g).shell == out.face(f).shell {
                    if let Some(m) = merge_on_surface(out, f, g) {
                        *out = m;
                        done = true;
                        break 'runs;
                    }
                }
            }
        }
        if !done {
            return;
        }
    }
}

/// `g` merged into `f` (the same surface and sense): the edges they share dropped, the loops of both traced again end to
/// start, every other coedge with its pcurve as it was (the surface is the same). `None` when a loop does not close.
fn merge_on_surface(b: &Body, f: FaceId, g: FaceId) -> Option<Body> {
    use ck_topo::body::CoedgeId;
    let mut b = b.clone();
    let shared: Vec<EdgeId> = b.face_edges(g).into_iter().filter(|&e| {
        let fs = b.edge_faces(e);
        fs.len() == 2 && fs.contains(&f) && fs.contains(&g)
    }).collect();
    if shared.is_empty() {
        return None;
    }
    for &e in &shared {
        for c in b.edge_coedges(e) {
            b.coedges[c.idx()].alive = false;
        }
        b.edges[e.idx()].alive = false;
    }
    let mut pool: Vec<CoedgeId> = vec![];
    for face in [f, g] {
        for l in b.face(face).loops.clone() {
            b.loops[l.idx()].alive = false;
            pool.extend(b.lp(l).coedges.iter().copied().filter(|&c| b.coedges[c.idx()].alive));
        }
    }
    b.faces[f.idx()].loops.clear();
    let mut used = vec![false; pool.len()];
    for s in 0..pool.len() {
        if used[s] {
            continue;
        }
        let nl = b.add_loop(f);
        let mut k = s;
        loop {
            used[k] = true;
            let c = pool[k];
            b.coedges[c.idx()].lp = nl;
            b.loops[nl.idx()].coedges.push(c);
            let end = b.coedge_end(c);
            // (the next coedge from this one's end; where two leave that vertex, the one of the same face first)
            let cands: Vec<usize> = (0..pool.len()).filter(|&m| !used[m] && b.coedge_start(pool[m]) == end).collect();
            match cands.len() {
                0 => break,
                1 => k = cands[0],
                _ => return None,
            }
        }
        let cs = &b.loops[nl.idx()].coedges;
        if b.coedge_end(cs[cs.len() - 1]) != b.coedge_start(cs[0]) {
            return None;
        }
    }
    b.faces[g.idx()].alive = false;
    let sh = b.face(g).shell;
    b.shells[sh.idx()].faces.retain(|&x| x != g);
    ck_topo::edit::gc(&mut b);
    // (a vertex left between two edges that continue each other on the same two faces stays: the face is one)
    Some(b)
}

/// `Some(result)` when the selection holds a chain of this kind and it was built.
pub fn try_fillet(b: &Body, edges: &[(String, String, Vec3)], r: f64, feature: &str, tol: f64) -> Option<Result<Body, BlendError>> {
    use super::dispatch::{decline, BlendPath::Junction};
    if edges.len() < 2 || EDGE_RADII.with(|c| c.borrow().is_some()) {
        decline(Junction, "fewer than two picks, or a radius per edge");
        return None;
    }
    let Some(eids) = edges.iter().map(|(fa, fb, at)| find_edge(b, fa, fb, *at)).collect::<Option<Vec<EdgeId>>>() else {
        decline(Junction, "a pick edge was not found");
        return None;
    };
    let Some(chains) = find_chains(b, &eids) else {
        decline(Junction, "no two picked concave edges on one face meet at a convex edge left sharp");
        return None;
    };
    match staged(b, edges, &eids, &chains, r, feature, tol) {
        Ok(x) => {
            if super::diag::on() {
                let gate = super::validity::check(b, x.clone(), edges, Spec::Fillet(r, FilletProfile::Circular), tol);
                dbg(&format!(
                    "junction: built, volume +{:.4}, issues {:?}, gate {:?}",
                    super::validity::volume(&x) - super::validity::volume(b),
                    ck_check::validate(&x, tol).iter().map(|i| format!("{} {}", i.code, i.entity)).collect::<Vec<_>>(),
                    gate.err().map(|e| e.detail)
                ));
            }
            if super::diag::on() {
                for i in ck_check::validate(&x, tol) {
                    if let Some(k) = i.entity.strip_prefix("edge#").and_then(|t| t.split('[').next()).and_then(|t| t.parse::<u32>().ok()) {
                        let ed = x.edge(EdgeId(k));
                        let (p, q) = (x.vertex(ed.v0).p, x.vertex(ed.v1).p);
                        dbg(&format!("junction: {} {} {} ({:.3},{:.3},{:.3}) -> ({:.3},{:.3},{:.3})", i.code, i.entity, ed.curve.kind(), p.x, p.y, p.z, q.x, q.y, q.z));
                    }
                }
            }
            Some(Ok(x))
        }
        Err(e) => {
            dbg(&format!("junction build failed: {} {:?}", e.code, e.detail));
            decline(Junction, "the build (corner blocks, the band over the creases, the rest) failed");
            None
        }
    }
}

fn staged(b: &Body, edges: &[(String, String, Vec3)], eids: &[EdgeId], chains: &[Chain], r: f64, feature: &str, tol: f64) -> Result<Body, BlendError> {
    use super::diag::unsupported;
    let n = edges.len();
    // (the chains may hold edges that were not picked: the other arc of a split circle)
    let mut sel: Vec<EdgeId> = eids.to_vec();
    let mut in_chain: Vec<EdgeId> = vec![];
    for ch in chains {
        for e in ch.edges() {
            if !sel.contains(&e) {
                sel.push(e);
            }
            in_chain.push(e);
        }
    }
    let chain_picks: Vec<usize> = (0..n).filter(|&i| in_chain.contains(&eids[i])).collect();
    let rest: Vec<usize> = (0..n).filter(|i| !chain_picks.contains(i)).collect();
    // ---- stage 0: the corner blocks at chain ends where three picked edges meet
    let mut cur = b.clone();
    let mut nblocks = 0usize;
    let mut runons: Vec<(usize, Vec3, Vec3)> = vec![];
    for ch in chains {
        for which in 0..2 {
            let run = if which == 0 { &ch.runs[0] } else { &ch.runs[ch.runs.len() - 1] };
            let e = if which == 0 { run.edges[0] } else { run.edges[run.edges.len() - 1] };
            match end_at(b, &sel, ch.hub, run.g, e, ch.ends[which], r) {
                Some(End::Flush(..)) => {}
                Some(End::RunOn(out)) => {
                    if let Some(i) = eids.iter().position(|x| *x == e) {
                        runons.push((i, b.vertex(ch.ends[which]).p, out));
                    }
                }
                Some(End::Corner(t)) => {
                    let name = FaceName::other(feature, &format!("Vc{nblocks}"));
                    let tool = sphere_block_minus_ball(t.c, t.u, t.outer, r, feature, &name)?;
                    let (next, _) = super::apply::apply_tool(&cur, &tool, Op::Union, &name, vec![], tol)?;
                    cur = next;
                    nblocks += 1;
                }
                None => return Err(unsupported("junction: a chain end is neither flush on a plane nor a concave vertex of three picked edges")),
            }
        }
    }
    dbg(&format!("junction: {} chain(s), {nblocks} corner block(s), chain picks {chain_picks:?}", chains.len()));
    if super::diag::on() {
        dbg(&format!("junction: corner blocks volume +{:.4}", super::validity::volume(&cur) - super::validity::volume(b)));
    }
    // ---- stage 1: the bands, on the body with the blocks (its edges found again by the picks)
    let pre = format!("{feature}_j");
    let mut npiv = 0usize;
    let mut pending = chain_picks.clone();
    let mut ci = 0usize;
    while !pending.is_empty() {
        let picks: Vec<Option<EdgeId>> = (0..n).map(|i| if pending.contains(&i) { find_edge(&cur, &edges[i].0, &edges[i].1, edges[i].2) } else { None }).collect();
        if pending.iter().any(|&i| picks[i].is_none()) {
            return Err(BlendError::code("missingEdge"));
        }
        let sel_now: Vec<EdgeId> = picks.iter().flatten().copied().collect();
        let now = find_chains(&cur, &sel_now).ok_or_else(|| unsupported("junction: a chain is gone after the corner blocks"))?;
        let ch = &now[0];
        let ch_edges = ch.edges();
        let mut sel_all = sel_now.clone();
        for &e in &ch_edges {
            if !sel_all.contains(&e) {
                sel_all.push(e);
            }
        }
        let before = pending.len();
        pending.retain(|&i| !picks[i].is_some_and(|e| ch_edges.contains(&e)));
        if pending.len() == before {
            return Err(unsupported("junction: a chain without picks"));
        }
        // (first with the low facets; again with pivots at those creases where that result is not a valid solid)
        let low = std::cell::Cell::new(false);
        let mut np = npiv;
        let first = build_chain(&cur, ch, &picks, &sel_all, &runons, r, &pre, tol, &mut np, LOW_FACET, &low);
        let first = match first {
            Ok(x) if low.get() => {
                let sound = super::validity::check_solid(&cur, &x, tol).is_ok() && ck_check::validate(&x, tol).len() <= ck_check::validate(&cur, tol).len();
                dbg(&format!("junction: chain {ci} with low facets: {}", if sound { "valid" } else { "not valid, built again with pivots" }));
                sound.then_some(x)
            }
            Ok(x) => Some(x),
            Err(e) if !low.get() => return Err(e),
            Err(e) => {
                dbg(&format!("junction: chain {ci} with low facets failed ({} {:?}), built again with pivots", e.code, e.detail));
                None
            }
        };
        cur = match first {
            Some(x) => {
                npiv = np;
                x
            }
            None => build_chain(&cur, ch, &picks, &sel_all, &runons, r, &pre, tol, &mut npiv, MIN_FACET, &low)?,
        };
        if super::diag::on() {
            dbg(&format!("junction: chain {ci} volume +{:.4}", super::validity::volume(&cur) - super::validity::volume(b)));
        }
        ci += 1;
    }
    // ---- stage 2: everything else
    if !rest.is_empty() {
        let sel2: Vec<(String, String, Vec3)> = rest.iter().map(|&i| edges[i].clone()).collect();
        let radii = vec![r; sel2.len()];
        cur = match super::mixed::fillet_mixed(&cur, &sel2, &radii, feature, tol) {
            Some(Ok(x)) => x,
            _ => blend_edges_inner(&cur, &sel2, Spec::Fillet(r, FilletProfile::Circular), feature, tol)?,
        };
    }
    // ---- names: the bands' faces carry their pick numbers already, stage 2's `B<j>` is pick `rest[j]`; the sphere and
    // pivot patches continue the numbering of the vertex blends the ordinary path made
    let mut renames: Vec<(usize, u32)> = vec![];
    let mut spare = n as u32;
    let mut next_v = 0usize;
    for f in cur.face_ids() {
        let nm = &cur.face(f).name;
        if nm.feature != feature {
            continue;
        }
        if let Role::Other(o) = &nm.role {
            if let Some(k) = o.strip_prefix('V').and_then(|x| x.parse::<usize>().ok()) {
                next_v = next_v.max(k + 1);
            }
        }
        if let Role::Blend(k) = nm.role {
            renames.push((f.idx(), rest.get(k as usize).map_or_else(|| { spare += 1; spare - 1 }, |&i| i as u32)));
        }
    }
    for (fi, k) in renames {
        cur.faces[fi].name.role = Role::Blend(k);
    }
    for f in cur.face_ids().collect::<Vec<_>>() {
        let nm = cur.face(f).name.clone();
        if nm.feature == pre {
            cur.faces[f.idx()].name.feature = feature.to_string();
            if let Role::Other(o) = &nm.role {
                if let Some(k) = o.strip_prefix("Vj").and_then(|x| x.parse::<usize>().ok()) {
                    cur.faces[f.idx()].name.role = Role::Other(format!("V{}", next_v + nblocks + k));
                }
            }
        } else if nm.feature == feature {
            if let Role::Other(o) = &nm.role {
                if let Some(k) = o.strip_prefix("Vc").and_then(|x| x.parse::<usize>().ok()) {
                    cur.faces[f.idx()].name.role = Role::Other(format!("V{}", next_v + k));
                }
            }
        }
    }
    // the fitted pcurves on the spline patches are dropped (the contact curves lie on them exactly; see the end of
    // `freeform::fillet_freeform_chains`), the edges carrying the measured deviation as their tolerance
    for e in cur.edge_ids().collect::<Vec<_>>() {
        let mut touched = false;
        for c in cur.edge(e).coedges.clone() {
            let f = cur.coedge_face(c);
            let nm = &cur.face(f).name;
            if nm.feature == feature && matches!(nm.role, Role::Blend(_) | Role::Other(_)) {
                if matches!(cur.face(f).surface, Surface::BSpline(_)) {
                    cur.coedge_mut(c).pcurve = None;
                }
                touched = true;
            }
        }
        if touched {
            let want = ck_check::face_deviation(&cur, e, 8) * 1.05;
            if want > cur.edge(e).tol && want <= 0.04 {
                cur.edge_mut(e).tol = want;
            }
        }
    }
    Ok(cur)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::{boolean, Op as BOp};
    use ck_core::linalg::Frame;
    use ck_geom::Vec2;
    use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
    use ck_topo::mass::mass_props;

    const RB: f64 = 50.0; // boss radius
    const W: f64 = 20.0; // rib half width
    const ZP: f64 = 20.0; // plate top
    const ZW: f64 = 30.0; // top of the rib's walls
    const ZC: f64 = -10.0; // axis height of the rib's curved top
    const WF: f64 = 8.0; // half width of the flat top (when there is one)

    fn rt() -> f64 {
        (W * W + (ZW - ZC) * (ZW - ZC)).sqrt()
    }
    fn zf() -> f64 {
        ZC + (rt() * rt() - WF * WF).sqrt()
    }

    /// A plate (z 0 to 20), a boss of radius 50 on it (to z 60) and a rib 40 wide from the boss axis out along +x: side
    /// walls to z 30, the top a cylinder about the line y = 0, z = -10 (with `flat`, cut off flat for |y| < 8).
    fn rib_boss(flat: bool) -> Body {
        let xy = Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
        let v = Vec2::new;
        let sq = [v(-100.0, -100.0), v(100.0, -100.0), v(100.0, 100.0), v(-100.0, 100.0)];
        let lp = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(&format!("e{}", i + 1), sq[i], sq[(i + 1) % 4])).collect());
        let plate = extrude("F2", &Profile::new(xy, vec![ProfileRegion { outer: lp, holes: vec![] }]), ExtrudeOpts { s0: 0.0, s1: ZP, dir: None, draft: 0.0 }).unwrap();
        let lp = ProfileLoop::new(vec![ProfileSeg::circle("e1", v(0.0, 0.0), RB)]);
        let boss = extrude("F5", &Profile::new(xy, vec![ProfileRegion { outer: lp, holes: vec![] }]), ExtrudeOpts { s0: ZP, s1: 60.0, dir: None, draft: 0.0 }).unwrap();
        // the rib's outline in (y, z), extruded along x
        let yz = Frame { o: Vec3::ZERO, x: Vec3::Y, y: Vec3::Z, z: Vec3::X };
        let c = v(0.0, ZC);
        let mut segs = vec![ProfileSeg::line("e1", v(-W, ZP), v(W, ZP)), ProfileSeg::line("e2", v(W, ZP), v(W, ZW))];
        if flat {
            segs.push(ProfileSeg::arc("e3", c, v(W, ZW), v(WF, zf())));
            segs.push(ProfileSeg::line("e4", v(WF, zf()), v(-WF, zf())));
            segs.push(ProfileSeg::arc("e5", c, v(-WF, zf()), v(-W, ZW)));
        } else {
            segs.push(ProfileSeg::arc("e3", c, v(W, ZW), v(-W, ZW)));
        }
        segs.push(ProfileSeg::line("e6", v(-W, ZW), v(-W, ZP)));
        let rib = extrude("F8", &Profile::new(yz, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]), ExtrudeOpts { s0: 0.0, s1: 90.0, dir: None, draft: 0.0 }).unwrap();
        let u = boolean(&plate, &boss, BOp::Union, 1e-6).unwrap().body;
        boolean(&u, &rib, BOp::Union, 1e-6).unwrap().body
    }

    /// The picks of the edges between faces of the features `fa` and `fb`.
    fn picks_between(b: &Body, fa: &str, fb: &str) -> Vec<(String, String, Vec3)> {
        let mut out = vec![];
        for e in b.edge_ids() {
            let fs = b.edge_faces(e);
            if fs.len() != 2 {
                continue;
            }
            let (n0, n1) = (b.face_id_str(fs[0]), b.face_id_str(fs[1]));
            if (n0.starts_with(fa) && n1.starts_with(fb)) || (n0.starts_with(fb) && n1.starts_with(fa)) {
                out.push((n0, n1, b.edge_mid(e)));
            }
        }
        out
    }

    /// The rib's outline with its offset: an independent description of where the ball can be.
    struct Outline {
        flat: bool,
    }

    impl Outline {
        fn inside(&self, y: f64, z: f64) -> bool {
            y.abs() <= W && (y * y + (z - ZC) * (z - ZC) <= rt() * rt()) && (!self.flat || z <= zf())
        }
        /// Distance from a point outside to the outline (the walls run down without end).
        fn dist(&self, y: f64, z: f64) -> f64 {
            if self.inside(y, z) {
                return 0.0;
            }
            let seg = |a: (f64, f64), c: (f64, f64)| {
                let (dx, dy) = (c.0 - a.0, c.1 - a.1);
                let t = (((y - a.0) * dx + (z - a.1) * dy) / (dx * dx + dy * dy)).clamp(0.0, 1.0);
                (y - a.0 - t * dx).hypot(z - a.1 - t * dy)
            };
            let arc = |a0: f64, a1: f64| {
                let ang = (z - ZC).atan2(y);
                if ang >= a0 && ang <= a1 {
                    (y.hypot(z - ZC) - rt()).abs()
                } else {
                    let e = |a: f64| (y - rt() * a.cos()).hypot(z - ZC - rt() * a.sin());
                    e(a0).min(e(a1))
                }
            };
            let (aw, af) = ((ZW - ZC).atan2(W), (zf() - ZC).atan2(WF));
            let pi = std::f64::consts::PI;
            let mut d = seg((-W, ZW), (-W, -1e4)).min(seg((W, ZW), (W, -1e4)));
            if self.flat {
                d = d.min(arc(aw, af)).min(arc(pi - af, pi - aw)).min(seg((-WF, zf()), (WF, zf())));
            } else {
                d = d.min(arc(aw, pi - aw));
            }
            d
        }
        /// Is the ball centre `(y, z)` too close to the rib for the round's family of balls: nearer than `r` to the outline,
        /// or (where the rounds meet in a mitre at the walls' tops) nearer than `r` to both the wall's line and the top's
        /// curve, each continued past the corner.
        fn blocked(&self, y: f64, z: f64, r: f64, mitre: bool) -> bool {
            if !mitre {
                return self.dist(y, z) < r;
            }
            let pi = std::f64::consts::PI;
            let af = (zf() - ZC).atan2(WF);
            let rho = y.hypot(z - ZC);
            let under_flat = !self.flat || z <= zf();
            let top = if rho <= rt() && under_flat {
                0.0
            } else {
                let ang = (z - ZC).atan2(y);
                let on_arc = !self.flat || !(ang > af && ang < pi - af);
                let e = |a: f64| (y - rt() * a.cos()).hypot(z - ZC - rt() * a.sin());
                let arc = if on_arc { (rho - rt()).abs() } else { e(af).min(e(pi - af)) };
                if self.flat && y.abs() <= WF { arc.min((z - zf()).abs()) } else { arc }
            };
            y.abs() < W + r && top < r
        }
        /// Samples `(y, z)` of the outline's offset by `r`, spaced `ds` or closer, from the wall y = -W at height `z0` over
        /// the top to the other wall; with `mitre` the wall's line and the top's arc are continued to where they cross.
        fn offset(&self, r: f64, ds: f64, z0: f64, mitre: bool) -> Vec<(f64, f64)> {
            let pi = std::f64::consts::PI;
            let mut out: Vec<(f64, f64)> = vec![];
            let line = |a: (f64, f64), c: (f64, f64), out: &mut Vec<(f64, f64)>| {
                let n = ((c.0 - a.0).hypot(c.1 - a.1) / ds).ceil().max(1.0) as usize;
                for i in 0..=n {
                    let t = i as f64 / n as f64;
                    out.push((a.0 + (c.0 - a.0) * t, a.1 + (c.1 - a.1) * t));
                }
            };
            let arc = |c: (f64, f64), rad: f64, a0: f64, a1: f64, out: &mut Vec<(f64, f64)>| {
                let n = ((a1 - a0).abs() * rad / ds).ceil().max(1.0) as usize;
                for i in 0..=n {
                    let a = a0 + (a1 - a0) * i as f64 / n as f64;
                    out.push((c.0 + rad * a.cos(), c.1 + rad * a.sin()));
                }
            };
            let (aw, af) = ((ZW - ZC).atan2(W), (zf() - ZC).atan2(WF));
            // (mitred: the wall's offset line meets the top's offset arc at height `zs`, angle `am`)
            let zs = ZC + ((rt() + r) * (rt() + r) - (W + r) * (W + r)).sqrt();
            let am = (zs - ZC).atan2(W + r);
            let aw = if mitre { am } else { aw };
            if mitre {
                line((-W - r, z0), (-W - r, zs), &mut out);
            } else {
                line((-W - r, z0), (-W - r, ZW), &mut out);
                arc((-W, ZW), r, pi, pi - aw, &mut out);
            }
            if self.flat {
                arc((0.0, ZC), rt() + r, pi - aw, pi - af, &mut out);
                arc((-WF, zf()), r, pi - af, pi / 2.0, &mut out);
                line((-WF, zf() + r), (WF, zf() + r), &mut out);
                arc((WF, zf()), r, pi / 2.0, af, &mut out);
                arc((0.0, ZC), rt() + r, af, aw, &mut out);
            } else {
                arc((0.0, ZC), rt() + r, pi - aw, aw, &mut out);
            }
            if mitre {
                line((W + r, zs), (W + r, z0), &mut out);
            } else {
                arc((W, ZW), r, aw, 0.0, &mut out);
                line((W + r, ZW), (W + r, z0), &mut out);
            }
            out
        }
    }

    /// The material a rolling ball of radius `r` leaves between the boss and the rib above the plate, by quadrature and
    /// independent of the B-rep: the ball's centre runs along the curve that is `r` from the rib's outline (its offset, in
    /// closed form) and `r` from the boss. Along a line parallel to x at `(y, z)` the round reaches from the boss to the
    /// first of those balls; it is there at all only where the ball that touches the boss at that point would cut the rib.
    fn ring_volume(flat: bool, r: f64, mitre: bool) -> f64 {
        let k = Outline { flat };
        let gamma: Vec<(f64, f64, f64)> = k.offset(r, 0.004 * r, ZP - 1.5 * r, mitre).into_iter().map(|(y, z)| (y, z, ((RB + r) * (RB + r) - y * y).sqrt())).collect();
        let nb = ((2.0 * (W + 2.0 * r)) / r).ceil() as usize + 2;
        let y_lo = -(W + 2.0 * r) - r;
        let bin = |y: f64| (((y - y_lo) / r).floor().max(0.0) as usize).min(nb - 1);
        let mut bins: Vec<Vec<usize>> = vec![vec![]; nb];
        for (i, g) in gamma.iter().enumerate() {
            bins[bin(g.0)].push(i);
        }
        // The round is tangent to the rib along its contact curve, so its reach along x falls off like a square root of the
        // distance from the rib's surface: the grid is squared toward the rib (heights above the top `t^2`, distances beside
        // a wall `e^2`), which makes the integrand smooth, and its lines fall on the walls, on the ends of the flat and on
        // the walls' top.
        let reach = |y: f64, z: f64| -> f64 {
            let xb = (RB * RB - y * y).sqrt();
            if !k.blocked(y * (RB + r) / RB, z, r, mitre) {
                return 0.0;
            }
            let bi = bin(y);
            let mut xmin = f64::INFINITY;
            for bj in bi.saturating_sub(1)..=(bi + 1).min(nb - 1) {
                for &i in &bins[bj] {
                    let g = gamma[i];
                    let rho2 = (y - g.0) * (y - g.0) + (z - g.1) * (z - g.1);
                    if rho2 < r * r {
                        xmin = xmin.min(g.2 - (r * r - rho2).sqrt());
                    }
                }
            }
            if xmin.is_finite() && xmin > xb { xmin - xb } else { 0.0 }
        };
        let n = 240usize;
        let tmax = (2.0 * r).sqrt();
        let ht = tmax / n as f64;
        let mut vol = 0.0;
        // above the rib: y across it, heights t^2 above its top
        let ny = (2.0 * W / (r / 80.0)).round() as usize;
        let hy = 2.0 * W / ny as f64;
        for iy in 0..ny {
            let y = -W + (iy as f64 + 0.5) * hy;
            let arc = ZC + (rt() * rt() - y * y).sqrt();
            let top = if flat { arc.min(zf()) } else { arc };
            for it in 0..n {
                let t = (it as f64 + 0.5) * ht;
                vol += reach(y, top + t * t) * 2.0 * t * ht * hy;
            }
        }
        // beside each wall: distances e^2 from it, heights in two blocks (below and above the wall's top)
        let ztop = if flat { zf() } else { ZC + rt() };
        for side in [-1.0, 1.0] {
            for it in 0..n {
                let t = (it as f64 + 0.5) * ht;
                let y = side * (W + t * t);
                for (za, zb) in [(ZP, ZW), (ZW, ztop + 2.0 * r)] {
                    let nz = ((zb - za) / (r / 80.0)).ceil() as usize;
                    let hz = (zb - za) / nz as f64;
                    for iz in 0..nz {
                        vol += reach(y, za + (iz as f64 + 0.5) * hz) * 2.0 * t * ht * hz;
                    }
                }
            }
        }
        vol
    }

    /// `mitre`: the rounds meet in a mitre at the walls' tops (the facet there is 0.032 r high: mitred from 0.01 mm on,
    /// `LOW_FACET`; it was from 0.15 mm, r = 5, with pivots below).
    fn check_ring(flat: bool, r: f64, mitre: bool) {
        let b = rib_boss(flat);
        assert!(ck_topo::check::check(&b, 1e-6).is_empty());
        let sel = picks_between(&b, "F5.S", "F8.S");
        // (the boss cylinder's seam splits the edge over the top in two)
        assert!(sel.len() >= if flat { 5 } else { 3 }, "{sel:?}");
        let v0 = mass_props(&b).volume;
        let t = std::time::Instant::now();
        let out = super::super::build::fillet(&b, &sel, r, "F9", 1e-6).unwrap();
        let secs = t.elapsed().as_secs_f64();
        let issues = ck_topo::check::check(&out, 1e-6);
        assert!(issues.is_empty(), "{issues:?}");
        let deep: Vec<String> = ck_check::validate(&out, 1e-6).iter().map(|i| format!("{} {}", i.code, i.entity)).collect();
        assert!(deep.is_empty(), "{deep:?}");
        let dv = mass_props(&out).volume - v0;
        // (over the shallow crease at the flat the ball always pivots)
        let want = ring_volume(flat, r, mitre);
        let pivoted = ring_volume(flat, r, false);
        eprintln!("flat {flat} r {r}: added {dv:.6}, quadrature {want:.6} (rel {:.2e}; all pivots {pivoted:.6}), faces {}, {secs:.2} s", (dv - want).abs() / want, out.num_faces());
        // (with mitres the quadrature has a step across the facet and a crease along the mitre: it is the coarser of the two)
        assert!((dv - want).abs() < if mitre { 2e-4 } else { 5e-5 } * want, "added {dv} vs quadrature {want}");
        // per wall top: the pivot's patch, or a mitre, whose two patches are part of the rounds beside it (its facet is fused
        // into the wall's face): the wall's round is one cylinder face, the top's one free-form face, each up to the mitre;
        // per end of the flat: a mitre too where its facet is 0.01 mm high or more (r 2 and 4), else the pivot's patch (r 6)
        let patches: Vec<String> = out.face_ids().filter(|&f| out.face_id_str(f).starts_with("F9.V")).map(|f| out.face_id_str(f)).collect();
        let at_walls = if mitre { 0 } else { 2 };
        assert!(patches.len() == at_walls || (flat && patches.len() == at_walls + 2), "{patches:?}");
        if mitre {
            let walls = out.face_ids().filter(|&f| out.face_id_str(f).starts_with("F9.B") && matches!(out.face(f).surface, Surface::Cylinder { .. })).count();
            assert_eq!(walls, 2);
        }
    }

    #[test]
    fn ring_over_a_curved_rib_top() {
        check_ring(false, 2.0, true);
        check_ring(false, 6.0, true);
    }

    #[test]
    fn ring_over_a_curved_and_flat_rib_top() {
        check_ring(true, 2.0, true);
        check_ring(true, 4.0, true);
        check_ring(true, 6.0, true);
    }

    /// A boss on a plate whose outline is two straight walls (x = +-20) joined by an arc (centre (0, -10), through their
    /// ends at y = 10): the rounds of the three base edges meet in mitres at the two convex corners, a torus against a
    /// cylinder. The volume against a quadrature in plan: over a point outside the boss the round is as high as the
    /// lowest of the rounds of the walls it lies in front of (each wall continued), `h(d)` at distance `d`.
    #[test]
    fn base_rounds_of_an_arc_wall_and_straight_walls_meet_in_mitres() {
        let xy = Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
        let v = Vec2::new;
        let sq = [v(-60.0, -60.0), v(60.0, -60.0), v(60.0, 60.0), v(-60.0, 60.0)];
        let lp = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(&format!("e{}", i + 1), sq[i], sq[(i + 1) % 4])).collect());
        let plate = extrude("F2", &Profile::new(xy, vec![ProfileRegion { outer: lp, holes: vec![] }]), ExtrudeOpts { s0: 0.0, s1: 10.0, dir: None, draft: 0.0 }).unwrap();
        let segs = vec![
            ProfileSeg::line("e1", v(-20.0, -20.0), v(20.0, -20.0)),
            ProfileSeg::line("e2", v(20.0, -20.0), v(20.0, 10.0)),
            ProfileSeg::arc("e3", v(0.0, -10.0), v(20.0, 10.0), v(-20.0, 10.0)),
            ProfileSeg::line("e4", v(-20.0, 10.0), v(-20.0, -20.0)),
        ];
        let boss = extrude("F5", &Profile::new(xy, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]), ExtrudeOpts { s0: 10.0, s1: 40.0, dir: None, draft: 0.0 }).unwrap();
        let b = boolean(&plate, &boss, BOp::Union, 1e-6).unwrap().body;
        let mut sel = picks_between(&b, "F2.C1", "F5.S.e2");
        sel.extend(picks_between(&b, "F2.C1", "F5.S.e3"));
        sel.extend(picks_between(&b, "F2.C1", "F5.S.e4"));
        assert_eq!(sel.len(), 3, "{sel:?}");
        let r = 3.0;
        let v0 = mass_props(&b).volume;
        let out = super::super::build::fillet(&b, &sel, r, "F9", 1e-6).unwrap();
        let issues = ck_topo::check::check(&out, 1e-6);
        assert!(issues.is_empty(), "{issues:?}");
        let deep: Vec<String> = ck_check::validate(&out, 1e-6).iter().map(|i| format!("{} {}", i.code, i.entity)).collect();
        assert!(deep.is_empty(), "{deep:?}");
        let dv = mass_props(&out).volume - v0;
        // quadrature: beside each straight wall (distance e^2 from it) and outside the arc (radius R + e^2)
        let big = 800f64.sqrt();
        let h = |d: f64| if d < r { r - (r * r - (r - d) * (r - d)).sqrt() } else { 0.0 };
        let fill = |x: f64, y: f64| -> f64 {
            if y < -20.0 {
                return 0.0;
            }
            let ds = [x - 20.0, -x - 20.0, x.hypot(y + 10.0) - big];
            let d = ds.iter().copied().filter(|d| *d >= 0.0).fold(f64::NEG_INFINITY, f64::max);
            if d.is_finite() { h(d) } else { 0.0 }
        };
        let n = 500usize;
        let he = r.sqrt() / n as f64;
        let mut want = 0.0;
        for ie in 0..n {
            let e = (ie as f64 + 0.5) * he;
            // the straight walls, y from their lower end to past the corner
            let ny = 4000usize;
            let hy = (10.0 + r + 20.0) / ny as f64;
            for iy in 0..ny {
                let y = -20.0 + (iy as f64 + 0.5) * hy;
                let x = 20.0 + e * e;
                if x - 20.0 >= x.hypot(y + 10.0) - big {
                    want += 2.0 * fill(x, y) * 2.0 * e * he * hy;
                }
            }
            // the arc, over its angle and past both ends
            let (a0, a1) = (0.2f64, std::f64::consts::PI - 0.2);
            let na = 6000usize;
            let ha = (a1 - a0) / na as f64;
            for ia in 0..na {
                let a = a0 + (ia as f64 + 0.5) * ha;
                let rho = big + e * e;
                let (x, y) = (rho * a.cos(), -10.0 + rho * a.sin());
                if rho - big > (x.abs() - 20.0) {
                    want += fill(x, y) * rho * 2.0 * e * he * ha;
                }
            }
        }
        eprintln!("base rounds r {r}: added {dv:.6}, quadrature {want:.6} (rel {:.2e}), faces {}", (dv - want).abs() / want, out.num_faces());
        assert!((dv - want).abs() < 2e-4 * want, "added {dv} vs quadrature {want}");
        // each round is one face on its exact surface up to the mitres (two cylinders and a torus), with no patch beside it
        // (as the rolling ball leaves it, and as other modellers keep it: NIST CTC 05 Fillet1's floor rounds)
        let rounds: Vec<String> = out.face_ids().filter(|&f| out.face_id_str(f).starts_with("F9.")).map(|f| format!("{} {}", out.face_id_str(f), out.face(f).surface.kind())).collect();
        let kinds = |k: &str| out.face_ids().filter(|&f| out.face_id_str(f).starts_with("F9.B") && out.face(f).surface.kind() == k).count();
        assert_eq!(rounds.len(), 3, "{rounds:?}");
        assert_eq!((kinds("cylinder"), kinds("torus")), (2, 1), "{rounds:?}");
    }

    /// A block standing against a wall (the blend corpus's `tower`): its two side edges and its top edge on the wall, r 2.
    /// The band turns two right-angled corners square to the wall (mitres without facet, exact cylinders). The ordinary
    /// builder makes this selection, so the band is called directly; the volume is the reference kernel's for the case.
    /// (After a mitre the next run was marched with the direction it had BEFORE the corner, square to its own: two stations,
    /// and the cubic fit indexed past its two parameters.)
    #[test]
    fn band_round_a_block_against_a_wall() {
        let xy = Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
        let v = Vec2::new;
        let rect = |x0: f64, y0: f64, x1: f64, y1: f64| {
            let q = [v(x0, y0), v(x1, y0), v(x1, y1), v(x0, y1)];
            Profile::new(xy, vec![ProfileRegion { outer: ProfileLoop::new((0..4).map(|i| ProfileSeg::line(&format!("e{}", i + 1), q[i], q[(i + 1) % 4])).collect()), holes: vec![] }])
        };
        let wall = extrude("F2", &rect(0.0, 0.0, 80.0, 60.0), ExtrudeOpts { s0: -4.0, s1: 0.0, dir: None, draft: 0.0 }).unwrap();
        let block = extrude("F4", &rect(30.0, 0.0, 50.0, 40.0), ExtrudeOpts { s0: 0.0, s1: 12.0, dir: None, draft: 0.0 }).unwrap();
        let b = boolean(&wall, &block, BOp::Union, 1e-6).unwrap().body;
        let sel = picks_between(&b, "F2.C1", "F4.S");
        assert_eq!(sel.len(), 3, "{sel:?}");
        let out = try_fillet(&b, &sel, 2.0, "F9", 1e-6).expect("the band takes the selection").unwrap();
        let issues = ck_topo::check::check(&out, 1e-6);
        assert!(issues.is_empty(), "{issues:?}");
        let deep: Vec<String> = ck_check::validate(&out, 1e-6).iter().map(|i| format!("{} {}", i.code, i.entity)).collect();
        assert!(deep.is_empty(), "{deep:?}");
        let vol = mass_props(&out).volume;
        eprintln!("block against a wall r 2: volume {vol:.6}, reference 28887.374660");
        assert!((vol - 28887.374660182824).abs() < 1e-5 * vol, "{vol}");
    }

    #[test]
    fn ring_with_the_plate_edges_ends_in_sphere_corners() {
        let b = rib_boss(true);
        let mut sel = picks_between(&b, "F5.S", "F8.S");
        // the plate / wall lines and the plate / boss arc
        sel.extend(picks_between(&b, "F2.C1", "F8.S.e2"));
        sel.extend(picks_between(&b, "F2.C1", "F8.S.e6"));
        sel.extend(picks_between(&b, "F2.C1", "F5.S"));
        assert!(sel.len() >= 8, "{sel:?}");
        let r = 3.0;
        let v0 = mass_props(&b).volume;
        let out = super::super::build::fillet(&b, &sel, r, "F9", 1e-6).unwrap();
        let issues = ck_topo::check::check(&out, 1e-6);
        assert!(issues.is_empty(), "{issues:?}");
        let deep: Vec<String> = ck_check::validate(&out, 1e-6).iter().map(|i| format!("{} {}", i.code, i.entity)).collect();
        assert!(deep.is_empty(), "{deep:?}");
        let spheres = out.face_ids().filter(|&f| matches!(out.face(f).surface, Surface::Sphere { .. })).count();
        assert_eq!(spheres, 2);
        let dv = mass_props(&out).volume - v0;
        // more than the ring alone (the plate's rounds come on top), less than the ring and the plate's rounds laid end to
        // end without their overlap at the corners
        let ring = ring_volume(true, r, false);
        let sec = (1.0 - std::f64::consts::PI / 4.0) * r * r;
        let plate = sec * (2.0 * (90.0 - (RB * RB - W * W).sqrt()) + 2.0 * std::f64::consts::PI * (RB + r));
        eprintln!("corners r {r}: added {dv:.6}, ring {ring:.6}, plate rounds at most {plate:.6}");
        assert!(dv > ring && dv < ring + plate, "{dv} vs ring {ring} + plate {plate}");
    }
}
