//! End conditions of a selection (what a tool does at the end of a blended edge): flush, run-on, mitre and
//! overhang-corner vertices, and the clipping solids they need.

use super::BlendError;
use crate::boolean::Op;
use ck_geom::curve::Curve;
use ck_geom::surface::Surface;
use ck_geom::{Vec2, Vec3};
use ck_topo::body::{Body, EdgeId, FaceId, FaceName, Role};
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use super::{model::*, rounds::*};

/// Reflex-corner pairs of the selection, see [`EndConditions::mitre`]: two selected straight convex edges of
/// planar faces that share a vertex and exactly one face, each of whose end face at the vertex leans
/// toward the material (the other edge's wall).
///
/// With `fillet` (the radius of each edge of `sel`), also two convex edges of one radius at an acute or obtuse (not square) corner of the face they share, the third edge there convex and not
/// selected, the corner its own mirror image in the bisector plane (the two other faces make one angle with the shared
/// face): the two rounds of one radius meet in that plane, and each tool keeps its own side of it. Cut one after the other
/// without the mitre, the second tool's boolean against the first round (two cylinders whose axes cross, meeting in a
/// planar ellipse) kept material of the second round near the tip (2.19 mm3 at 60 degrees, r 2: neither the union nor the
/// intersection of the two rounds; at 135 degrees, r 3, 0.013 mm3 short). Square corners keep the plain cuts, whose union
/// is exact there.
pub(super) fn mitre_pairs(b: &Body, sel: &[EdgeId], equal_chamfer: bool, fillet: Option<&[f64]>) -> Vec<(Vec3, Vec3, Vec3)> {
    let convex_line = |e: EdgeId| -> bool {
        super::mixed::line_edge_concave(b, e) == Some(false)
    };
    let away = |e: EdgeId, v: ck_topo::body::VertexId| -> Vec3 {
        let ed = b.edge(e);
        let other = if ed.v0 == v { ed.v1 } else { ed.v0 };
        (b.vertex(other).p - b.vertex(v).p).normalize()
    };
    // the end face of `e` at `v`: the one face at the vertex not on the edge; it must lean toward the material
    let leans = |e: EdgeId, v: ck_topo::body::VertexId| -> bool {
        let efs = b.edge_faces(e);
        let mut ends: Vec<FaceId> = vec![];
        for x in b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v) {
            for f in b.edge_faces(x) {
                if !efs.contains(&f) && !ends.contains(&f) {
                    ends.push(f);
                }
            }
        }
        ends.len() == 1 && matches!(b.face(ends[0]).surface, Surface::Plane { .. }) && b.planar_normal(ends[0]).dot(-away(e, v)) < -1e-9
    };
    let concave_line = |e: EdgeId| -> bool { super::mixed::line_edge_concave(b, e) == Some(true) };
    let mut out = vec![];
    for (i, &a) in sel.iter().enumerate() {
        for (j, &c) in sel.iter().enumerate().skip(i + 1) {
            // (the mitre of two rounds is their meeting only when they have one radius: `fillet` holds the radius of each
            // edge of `sel`)
            let one_radius = fillet.is_some_and(|rs| rs.len() == sel.len() && (rs[i] - rs[j]).abs() <= 1e-12 * rs[i].abs().max(1.0));
            let both_convex = convex_line(a) && convex_line(c);
            let both_concave = concave_line(a) && concave_line(c);
            if a == c || !(both_convex || both_concave) {
                continue;
            }
            let (ea, ec) = (b.edge(a), b.edge(c));
            for v in [ea.v0, ea.v1] {
                if ea.v0 == ea.v1 || !(ec.v0 == v || ec.v1 == v) {
                    continue;
                }
                let (fa, fc) = (b.edge_faces(a), b.edge_faces(c));
                if fa.iter().filter(|f| fc.contains(f)).count() != 1 {
                    continue;
                }
                if both_convex {
                    if !leans(a, v) || !leans(c, v) {
                        // an equal-distance chamfer chain that turns by a slight angle at a convex corner of its common
                        // face (a rounded outline's straight run into a skewed one): the tools reach past the vertex
                        // into the material of the other edge's wall and over-cut it; each keeps its own side of the
                        // mitre plane instead, which is the exact meeting of the two chamfer planes when both walls
                        // stand at one angle to the common face
                        if !(equal_chamfer && skew_convex_pair(b, a, c, v)) && !(one_radius && acute_mirror_pair(b, a, c, v, sel)) {
                            continue;
                        }
                    }
                } else {
                    // two concave edges (a cove round the foot of a post) that meet at an OUTSIDE corner: the
                    // third edge of the vertex, between the two walls, is convex and not filleted
                    let others: Vec<EdgeId> = b.edge_ids().filter(|&x| x != a && x != c && (b.edge(x).v0 == v || b.edge(x).v1 == v)).collect();
                    if others.len() != 1 || sel.contains(&others[0]) || !convex_line(others[0]) {
                        continue;
                    }
                }
                let (da, dc) = (away(a, v), away(c, v));
                let p = b.vertex(v).p;
                out.push((p, da, dc));
                out.push((p, dc, da));
            }
        }
    }
    out
}

/// Two straight convex edges `a`, `c` of planar faces at `v` (sharing one face) that leave `v` at an angle other than 90 degrees, with a third
/// edge at `v`, convex and not in `sel`, and whose other faces make the same angle with the shared face (the corner is its
/// own mirror image in the bisector plane of the two edges), see [`mitre_pairs`].
fn acute_mirror_pair(b: &Body, a: EdgeId, c: EdgeId, v: ck_topo::body::VertexId, sel: &[EdgeId]) -> bool {
    let inc: Vec<EdgeId> = b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v).collect();
    if inc.len() != 3 {
        return false;
    }
    let Some(&third) = inc.iter().find(|&&x| x != a && x != c) else { return false };
    if sel.contains(&third) || super::mixed::line_edge_concave(b, third) != Some(false) {
        return false;
    }
    let away = |e: EdgeId| -> Vec3 {
        let ed = b.edge(e);
        let other = if ed.v0 == v { ed.v1 } else { ed.v0 };
        (b.vertex(other).p - b.vertex(v).p).normalize()
    };
    // (not at a square corner, whose plain cuts are the exact union and whose result the corpus pins)
    if away(a).dot(away(c)).abs() <= 1e-9 {
        return false;
    }
    let (fa, fc) = (b.edge_faces(a), b.edge_faces(c));
    let Some(&shared) = fa.iter().find(|f| fc.contains(f)) else { return false };
    let (Some(&wa), Some(&wc)) = (fa.iter().find(|&&f| f != shared), fc.iter().find(|&&f| f != shared)) else { return false };
    if [shared, wa, wc].iter().any(|&f| !matches!(b.face(f).surface, Surface::Plane { .. })) {
        return false;
    }
    let ns = b.planar_normal(shared).normalize();
    (b.planar_normal(wa).normalize().dot(ns) - b.planar_normal(wc).normalize().dot(ns)).abs() < 1e-9
}

/// Two straight convex edges of planar faces at `v` that share one face, leave `v` at an angle other than a straight
/// continuation or a right angle, and whose other faces make the same angle with the shared face (so the mitre
/// of two equal-distance chamfers is the bisector plane); the vertex has just these two edges and a third, unselected.
fn skew_convex_pair(b: &Body, a: EdgeId, c: EdgeId, v: ck_topo::body::VertexId) -> bool {
    let away = |e: EdgeId| -> Vec3 {
        let ed = b.edge(e);
        let other = if ed.v0 == v { ed.v1 } else { ed.v0 };
        (b.vertex(other).p - b.vertex(v).p).normalize()
    };
    let (da, dc) = (away(a), away(c));
    let cs = da.dot(dc);
    if cs < -1.0 + 1e-6 || cs.abs() < 1e-6 || cs > 1.0 - 1e-6 {
        return false;
    }
    let valence = b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v).count();
    if valence != 3 {
        return false;
    }
    let (fa, fc) = (b.edge_faces(a), b.edge_faces(c));
    let Some(&shared) = fa.iter().find(|f| fc.contains(f)) else { return false };
    let (Some(&oa), Some(&oc)) = (fa.iter().find(|&&f| f != shared), fc.iter().find(|&&f| f != shared)) else { return false };
    if [shared, oa, oc].iter().any(|&f| !matches!(b.face(f).surface, Surface::Plane { .. })) {
        return false;
    }
    let ns = b.planar_normal(shared);
    (ns.dot(b.planar_normal(oa)) - ns.dot(b.planar_normal(oc))).abs() < 1e-6
}

/// How a concave blend's tool is trimmed where its contact line would leave a face that is narrower than the blend
/// (see [`overflow_clip`]).
pub(super) enum OverflowClip {
    /// keep the half-space `(p - o) . n >= 0`
    Half(Vec3, Vec3),
    /// cut away this solid (the air inside a concave cylinder)
    Cut(Body),
    /// keep only this solid (the material inside a convex cylinder)
    Keep(Body),
}

impl OverflowClip {
    pub(super) fn apply(&self, tool: &Body, tol: f64) -> Result<Body, BlendError> {
        let op = match self {
            OverflowClip::Half(o, n) => return clip_halfspace(tool, *o, *n, tol),
            OverflowClip::Cut(c) => (c, Op::Cut),
            OverflowClip::Keep(c) => (c, Op::Intersect),
        };
        crate::boolean::boolean(tool, op.0, op.1, tol).map(|r| r.body).map_err(|_| BlendError::code("blendFailed"))
    }
}

/// A concave blend whose contact point `t` (reached from the edge point `a` across face `f`) lies past the far edge of
/// `f`: the face `g` beyond that edge, when the edge is convex and `g` is a plane perpendicular to `f` or a cylinder
/// whose axis is normal to `f`, so that `g` continued past its edge is the same surface. The blend then rolls off `f`
/// and is trimmed by `g` continued (the material is added only on the material side of `g`'s surface; `g` grows down to
/// the blend face), which is what a large fillet in a narrow ledge or over a low step does. `None` otherwise.
///
/// The contact may leave a planar `f` over two opposite planes along the blended edge: the round of the arc where a bar's
/// top meets a boss whose wall runs tangent into the bar's two sides leaves the top across one side near one end of the arc
/// and across the other side near the other end. The tool is then clipped by both planes (their half-spaces intersect).
/// A selection in which the edge between `f` and a side is itself blended gets no clip (the two blends share a corner patch).
/// `sides_only`: the form with one face (the round's own) is not offered (a chamfer's).
pub(super) fn overflow_clip(b: &Body, f: FaceId, e: EdgeId, a: Vec3, t: Vec3, bb: (Vec3, Vec3), selected: &[Vec3], sides_only: bool, tol: f64) -> Option<Vec<OverflowClip>> {
    use crate::boolean::classify::{point_in_face, Where};
    let on_f = |q: Vec3| match &b.face(f).surface {
        Surface::Plane { .. } => q,
        sf => sf.closest_point(q).2,
    };
    let inside = |s: f64| point_in_face(b, f, on_f(a + (t - a) * s), tol) != Where::Out;
    const N: usize = 64;
    let Some(k) = (1..=N).find(|&k| !inside(k as f64 / N as f64)) else { dbg_clip("never leaves"); return None };
    let (mut lo, mut hi) = ((k - 1) as f64 / N as f64, k as f64 / N as f64);
    if !inside(lo) {
        return None;
    }
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if inside(mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let q = on_f(a + (t - a) * lo);
    let size = (bb.1 - bb.0).len();
    let (e2, d) = b
        .face_edges(f)
        .into_iter()
        // (not a seam of `f`, and not an edge of the blended pair itself: where the contact leaves `f` at the chain's end
        // vertex, the neighbouring arc of the same chain, between `f` and the other face of the blend, is as near as the
        // edge `f` really ends at, and its other face is the wall the blend leans on, not a face to trim by)
        .filter(|&x| x != e && b.edge_faces(x).iter().any(|&h| h != f) && !b.edge_faces(x).iter().any(|h| *h != f && b.edge_faces(e).contains(h)))
        .map(|x| {
            let ed = b.edge(x);
            (x, crate::boolean::imprint::dist_in_range(&ed.curve, (ed.t0.min(ed.t1), ed.t0.max(ed.t1)), q).1)
        })
        .min_by(|x, y| x.1.total_cmp(&y.1))?;
    if d > 1e-6 * (1.0 + size) {
        dbg_clip(&format!("far edge not at the exit point (d {d:e})"));
        return None;
    }
    let fs = b.edge_faces(e2);
    let g = *fs.iter().find(|&&x| x != f)?;
    if fs.len() != 2 {
        return None;
    }
    let nrm = |h: FaceId| {
        let (u, v) = b.face(h).surface.closest_param(q);
        b.outward_normal(h, u, v).normalize()
    };
    let (nf, ng) = (nrm(f), nrm(g));
    let leg = t - a;
    let leg = (leg - nf * leg.dot(nf)).normalize();
    // convex edge: g faces the side the contact runs off to
    if !(ng.dot(leg) > 1e-6) {
        dbg_clip("far face does not face the leg");
        return None;
    }
    // wherever along the blended edge the contact leaves `f`, it leaves across `g`: the in-face line from the edge
    // point to the contact meets `g`'s surface inside `g` (else `g` continued would trim the blend where some other
    // face bounds `f`, or where `f` is wide enough)
    let reach = (t - a).len();
    let near_g = |g: FaceId, p: Vec3| {
        point_in_face(b, g, p, tol) != Where::Out
            || b.face_edges(g).into_iter().any(|x| {
                let ed = b.edge(x);
                crate::boolean::imprint::near_in_range(&ed.curve, (ed.t0.min(ed.t1), ed.t0.max(ed.t1)), p, 1e-6 * (1.0 + size))
            })
    };
    let first_hit = |g: FaceId, ng: Vec3, p: Vec3, d: Vec3| -> Option<f64> {
        match &b.face(g).surface {
            Surface::Plane { frame } => {
                let den = d.dot(ng);
                (den.abs() > 1e-12).then(|| (frame.o - p).dot(ng) / den)
            }
            Surface::Cylinder { frame, r } => {
                let ax = frame.z.normalize();
                let perp = |v: Vec3| v - ax * v.dot(ax);
                let (w, dd) = (perp(p - frame.o), perp(d));
                let (qa, qb, qc) = (dd.dot(dd), 2.0 * w.dot(dd), w.dot(w) - r * r);
                let disc = qb * qb - 4.0 * qa * qc;
                if qa < 1e-24 || disc < -1e-9 * (1.0 + r * r) {
                    return None;
                }
                let sq = disc.max(0.0).sqrt();
                let (s0, s1) = ((-qb - sq) / (2.0 * qa), (-qb + sq) / (2.0 * qa));
                Some(if s0 >= -1e-9 { s0 } else { s1 })
            }
            _ => None,
        }
    };
    // the faces the contact leaves across: `g` alone as ever, or (second attempt) `g` and the plane opposite it that the
    // contact leaves across on the other side of the face (see the doc)
    let ed = b.edge(e);
    let (t0, t1) = (ed.t0.min(ed.t1), ed.t0.max(ed.t1));
    // (the side of the edge the contact lies on: read half way along the edge, where the in-face direction across it is
    // comparable with the leg; where that is perpendicular to the leg (a half circle whose leg is read at its end, as for the arc
    // where a bar meets a boss) at the section the leg belongs to, `a`)
    let at = |s: f64| nrm_at(b, f, ed.curve.eval(s)).cross(ed.curve.tangent(s)).dot(leg);
    let dm = at(0.5 * (t0 + t1));
    let sgn_old = if dm >= 0.0 { 1.0 } else { -1.0 };
    let sgn_new = if dm.abs() > 1e-6 { dm.signum() } else { at(crate::boolean::imprint::dist_in_range(&ed.curve, (t0, t1), a).0).signum() };
    // the leaving samples as (point, direction across the edge)
    let leaving = |sgn: f64| -> Vec<(Vec3, Vec3)> {
        (0..9)
            .filter_map(|i| {
                let s = t0 + (t1 - t0) * (i as f64 + 0.5) / 9.0;
                let p = ed.curve.eval(s);
                let d = nrm_at(b, f, p).cross(ed.curve.tangent(s)).normalize() * sgn;
                (point_in_face(b, f, on_f(p + d * reach), tol) == Where::Out).then_some((p, d))
            })
            .collect()
    };
    let across = |gx: FaceId, nx: Vec3, p: Vec3, d: Vec3| first_hit(gx, nx, p, d).is_some_and(|h| h > -1e-9 && h < reach && near_g(gx, p + d * h));
    let mut gs: Vec<(FaceId, Vec3)> = vec![(g, ng)];
    // (`sides_only`, for a chamfer: only this second form is taken, the single face of the round's builder is not extended to it)
    if sides_only || !leaving(sgn_old).iter().all(|&(p, d)| across(g, ng, p, d)) {
        // not across `g` alone. A planar face whose two sides are planes perpendicular to it (the bar's top, between its sides)
        // is left across the one near one end of the arc and across the other near the other end
        let sides = matches!(ed.curve, Curve::Circle { .. }) && matches!(b.face(f).surface, Surface::Plane { .. }) && matches!(b.face(g).surface, Surface::Plane { .. }) && ng.dot(nf).abs() < 1e-9;
        let other = sides
            .then(|| {
                b.face_edges(f).into_iter().filter(|&x| x != e && x != e2).find_map(|x| {
                    let h = b.edge_faces(x).into_iter().find(|&h| h != f && h != g)?;
                    if b.edge_faces(x).len() != 2 || !matches!(b.face(h).surface, Surface::Plane { .. }) {
                        return None;
                    }
                    let nx = b.planar_normal(h).normalize();
                    ((nx + ng).len() < 1e-9).then_some((h, nx))
                })
            })
            .flatten();
        let Some(o) = other else {
            dbg_clip("a leaving sample crosses no known plane");
            return None;
        };
        gs.push(o);
        // the arc runs from one of the two sides to the other: its end vertices lie on them
        let on_plane = |gx: FaceId, p: Vec3| match &b.face(gx).surface {
            Surface::Plane { frame } => (p - frame.o).dot(b.planar_normal(gx).normalize()).abs() <= 1e-6 * (1.0 + size),
            _ => false,
        };
        let (pa, pb) = (b.vertex(ed.v0).p, b.vertex(ed.v1).p);
        if !((on_plane(gs[0].0, pa) && on_plane(gs[1].0, pb)) || (on_plane(gs[1].0, pa) && on_plane(gs[0].0, pb))) {
            dbg_clip("the arc does not run from one side to the other");
            return None;
        }
        // (not over a face whose edge with `f` is itself blended in this selection: the two blends share a corner patch, and a clip by
        // that face's plane would leave a lip standing out of the edge's round)
        for &(g, _) in &gs {
            let blended = b.face_edges(f).into_iter().filter(|&x| b.edge_faces(x).contains(&g)).any(|x| {
                let xe = b.edge(x);
                selected.iter().any(|&q| crate::boolean::imprint::dist_in_range(&xe.curve, (xe.t0.min(xe.t1), xe.t0.max(xe.t1)), q).1 < 1e-6 * (1.0 + size))
            });
            if blended {
                dbg_clip("the edge to the face it leaves across is blended too");
                return None;
            }
        }

        if !leaving(sgn_new).iter().all(|&(p, d)| gs.iter().any(|&(gx, nx)| across(gx, nx, p, d))) {
            dbg_clip("a leaving sample crosses neither of the two sides");
            return None;
        }
    }
    let mut out = vec![];
    for (g, ng) in gs {
        out.push(match &b.face(g).surface {
            // (the plane's own point: `q` is found only to the face test's tolerance)
            Surface::Plane { frame } if ng.dot(nf).abs() < 1e-9 => OverflowClip::Half(frame.o, -ng),
            Surface::Cylinder { frame, r } if frame.z.normalize().cross(nf).len() < 1e-9 => {
                let rel = q - frame.o;
                let rad = rel - frame.z * rel.dot(frame.z) / frame.z.dot(frame.z);
                let big = 4.0 * size + 4.0 * r + 10.0;
                let h = rel.dot(frame.z.normalize());
                let lp = ProfileLoop::new(vec![ProfileSeg::circle("e1", Vec2::new(0.0, 0.0), *r)]);
                // seam away from the contact
                let prof = Profile::new(ck_geom::frame_from(frame.o, frame.z, -rad), vec![ProfileRegion { outer: lp, holes: vec![] }]);
                let cyl = extrude("clip", &prof, ExtrudeOpts { s0: h - big, s1: h + big, dir: None, draft: 0.0 }).ok()?;
                if ng.dot(rad) < 0.0 { OverflowClip::Cut(cyl) } else { OverflowClip::Keep(cyl) }
            }
            _ => {
                dbg_clip("far face is not a plane or cylinder");
                return None;
            }
        });
    }
    Some(out)
}

fn dbg_clip(why: &str) {
    if super::diag::on() {
        eprintln!("overflow clip: {why}");
    }
}

/// A CONVEX blend whose contact `t` on face `f` (reached from the edge point `a`) lies past a far edge of `f` that is itself
/// convex: the contact runs off the face over a cliff (a round bigger than the 10 mm face it rolls onto, a rim round bigger than
/// the wall's height). The blend wedge on the continued supports is then still the right tool: cut from the body it takes the
/// part of the wedge that lies in the body, which is what the removed region is. True when the contact leaves `f` over an edge
/// whose far face turns away from the leg (a cliff), or a plane the leg runs into (the floor under a pocket wall: the wall is
/// continued below it). A curved wall that rises there (a boss) is not this: the tool ends on it. `Some((true, far edge))` for
/// the cliff, `Some((false, far edge))` for the floor plane, `None` when neither.
pub(super) fn leaves_over_convex_edge(b: &Body, f: FaceId, e: EdgeId, a: Vec3, t: Vec3, bb: (Vec3, Vec3), tol: f64) -> Option<(bool, EdgeId)> {
    use crate::boolean::classify::{point_in_face, Where};
    let on_f = |q: Vec3| match &b.face(f).surface {
        Surface::Plane { .. } => q,
        sf => sf.closest_point(q).2,
    };
    let inside = |s: f64| point_in_face(b, f, on_f(a + (t - a) * s), tol) != Where::Out;
    const N: usize = 64;
    let Some(k) = (1..=N).find(|&k| !inside(k as f64 / N as f64)) else { if super::diag::on() { eprintln!("cliff: no (1)"); } return None };
    let (mut lo, mut hi) = ((k - 1) as f64 / N as f64, k as f64 / N as f64);
    if !inside(lo) {
        if super::diag::on() { eprintln!("cliff: no (lo)"); }
        return None;
    }
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if inside(mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let q = on_f(a + (t - a) * lo);
    let size = (bb.1 - bb.0).len();
    let far = b
        .face_edges(f)
        .into_iter()
        .filter(|&x| x != e && b.edge_faces(x).len() == 2 && b.edge_faces(x).iter().any(|&h| h != f) && !b.edge_faces(x).iter().any(|h| *h != f && b.edge_faces(e).contains(h)))
        .map(|x| {
            let ed = b.edge(x);
            (x, crate::boolean::imprint::dist_in_range(&ed.curve, (ed.t0.min(ed.t1), ed.t0.max(ed.t1)), q).1)
        })
        .min_by(|x, y| x.1.total_cmp(&y.1));
    let Some((e2, d)) = far else { if super::diag::on() { eprintln!("cliff: no (2)"); } return None };
    if d > 1e-4 * (1.0 + size) {
        if super::diag::on() { eprintln!("cliff: no (dist {d:e})"); }
        return None;
    }
    let Some(g) = b.edge_faces(e2).into_iter().find(|&x| x != f) else { if super::diag::on() { eprintln!("cliff: no (3)"); } return None };
    let (nf, ng) = (nrm_at(b, f, q), nrm_at(b, g, q));
    let leg = t - a;
    let leg = (leg - nf * leg.dot(nf)).normalize();
    if super::diag::on() { eprintln!("cliff: ng.leg {}", ng.dot(leg)); }
    // a concave far edge (the floor of a pocket the chamfer runs down the wall of, past it) only over a PLANE: where a boss
    // rises over the strip (a cylinder) the tool ends on its wall instead (`end_wall_overhangs`), and the refusal stays for
    // the fallbacks that handle it
    // (nor over a blend face: rounds that cross, or a round on an earlier round, have their own builders and refusals)
    if matches!(b.face(g).name.role, Role::Blend(_)) {
        return None;
    }
    let d = ng.dot(leg);
    if d > 1e-6 {
        Some((true, e2))
    } else if d < -1e-6 && matches!(b.face(g).surface, Surface::Plane { .. }) {
        Some((false, e2))
    } else {
        None
    }
}

/// The outward normal of face `f` at its point nearest `p`.
fn nrm_at(b: &Body, f: FaceId, p: Vec3) -> Vec3 {
    let (u, v) = b.face(f).surface.closest_param(p);
    b.outward_normal(f, u, v).normalize()
}

/// `tool` cut down to the half-space `(p - o) . n >= 0`.
pub(super) fn clip_halfspace(tool: &Body, o: Vec3, n: Vec3, tol: f64) -> Result<Body, BlendError> {
    let (lo, hi) = tool.bbox();
    let big = 4.0 * (hi - lo).len() + 10.0;
    let u = if n.x.abs() < 0.9 { Vec3::X.cross(n) } else { Vec3::Y.cross(n) }.normalize();
    let w = n.cross(u);
    let pt = |a: f64, b: f64, c: f64| o + n * (a * big) + u * (b * big) + w * (c * big);
    // (corner loop, outward normal)
    let quads: [([Vec3; 4], Vec3); 6] = [
        ([pt(0., -1., -1.), pt(0., 1., -1.), pt(0., 1., 1.), pt(0., -1., 1.)], -n),
        ([pt(1., -1., -1.), pt(1., 1., -1.), pt(1., 1., 1.), pt(1., -1., 1.)], n),
        ([pt(0., -1., -1.), pt(1., -1., -1.), pt(1., -1., 1.), pt(0., -1., 1.)], -u),
        ([pt(0., 1., -1.), pt(1., 1., -1.), pt(1., 1., 1.), pt(0., 1., 1.)], u),
        ([pt(0., -1., -1.), pt(1., -1., -1.), pt(1., 1., -1.), pt(0., 1., -1.)], -w),
        ([pt(0., -1., 1.), pt(1., -1., 1.), pt(1., 1., 1.), pt(0., 1., 1.)], w),
    ];
    let polys: Vec<(Vec<Vec3>, FaceName)> = quads
        .iter()
        .enumerate()
        .map(|(i, (q, out))| {
            let nw = (q[1] - q[0]).cross(q[2] - q[0]);
            let mut v = q.to_vec();
            if nw.dot(*out) < 0.0 {
                v.reverse();
            }
            (v, FaceName::other("clip", &format!("k{i}")))
        })
        .collect();
    let block = super::vertex::polyhedron(&polys);
    crate::boolean::boolean(tool, &block, Op::Intersect, tol).map(|r| r.body).map_err(|_| BlendError::code("blendFailed"))
}

/// The planar face that ends an edge at vertex `v` (the edge runs on in direction `out` past it), when it is the only
/// other face there, the body ends at it (its outward normal points along `out`) and its plane is not
/// perpendicular to the edge: (a point on the plane, outward normal).
pub(super) fn oblique_end_plane(b: &Body, v: ck_topo::body::VertexId, faces: &[FaceId], out: Vec3) -> Option<(Vec3, Vec3)> {
    let mut ends: Vec<FaceId> = vec![];
    for x in b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v) {
        for f in b.edge_faces(x) {
            if !faces.contains(&f) && !ends.contains(&f) {
                ends.push(f);
            }
        }
    }
    if ends.len() != 1 || !matches!(b.face(ends[0]).surface, Surface::Plane { .. }) {
        return None;
    }
    let n = b.planar_normal(ends[0]).normalize();
    (n.dot(out) > 1e-6 && n.cross(out).len() > 1e-6).then(|| (b.vertex(v).p, n))
}

/// The planar face an edge stands on at vertex `v` (the edge runs on in direction `out` past it, into the material behind
/// that face), when it is the only other face there and its plane is not perpendicular to the edge: (a point on the plane,
/// outward normal).
pub(super) fn oblique_floor_plane(b: &Body, v: ck_topo::body::VertexId, faces: &[FaceId], out: Vec3) -> Option<(Vec3, Vec3)> {
    let mut ends: Vec<FaceId> = vec![];
    for x in b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v) {
        for f in b.edge_faces(x) {
            if !faces.contains(&f) && !ends.contains(&f) {
                ends.push(f);
            }
        }
    }
    if ends.len() != 1 || !matches!(b.face(ends[0]).surface, Surface::Plane { .. }) {
        return None;
    }
    let n = b.planar_normal(ends[0]).normalize();
    (n.dot(out) < -0.5 && n.cross(out).len() > 1e-6).then(|| (b.vertex(v).p, n))
}

/// As [`oblique_end_plane`] for an end face on a cylinder or cone (a round pocket breaking out through the outer wall
/// of a disc): the only other face at `v`, the body ends at it (its outward normal at `v` points along `out`). The tool
/// is run on past the end and trimmed to the material side of that surface: the solid of revolution inside the surface
/// (kept when the material is inside it, cut away when the material is outside), big enough to hold the tool's box.
pub(super) fn oblique_end_surface(b: &Body, v: ck_topo::body::VertexId, faces: &[FaceId], out: Vec3, bb: (Vec3, Vec3)) -> Option<(FaceId, OverflowClip)> {
    end_surface(b, v, faces, out, bb, false)
}

/// As [`oblique_end_surface`] for an edge that runs into a round or conical wall standing there (a rib's foot against a round
/// boss, a step's corner against the inside of a ring): the tool is trimmed to the open side of the wall.
pub(super) fn standing_end_surface(b: &Body, v: ck_topo::body::VertexId, faces: &[FaceId], out: Vec3, bb: (Vec3, Vec3)) -> Option<(FaceId, OverflowClip)> {
    end_surface(b, v, faces, out, bb, true)
}

/// [`oblique_end_surface`], or [`standing_end_surface`] with `into`.
fn end_surface(b: &Body, v: ck_topo::body::VertexId, faces: &[FaceId], out: Vec3, bb: (Vec3, Vec3), into: bool) -> Option<(FaceId, OverflowClip)> {
    let mut ends: Vec<FaceId> = vec![];
    for x in b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v) {
        for f in b.edge_faces(x) {
            if !faces.contains(&f) && !ends.contains(&f) {
                ends.push(f);
            }
        }
    }
    if ends.len() != 1 {
        return None;
    }
    let g = ends[0];
    let (frame, r, slope) = match &b.face(g).surface {
        Surface::Cylinder { frame, r } => (*frame, *r, 0.0),
        Surface::Cone { frame, r, semi_angle } => (*frame, *r, semi_angle.tan()),
        _ => return None,
    };
    let pv = b.vertex(v).p;
    let n = nrm_at(b, g, pv);
    if !((if into { -n.dot(out) } else { n.dot(out) }) > 1e-6) {
        return None;
    }
    let ax = frame.z.normalize();
    let rel = pv - frame.o;
    let rad = rel - ax * rel.dot(ax);
    if rad.len() < 1e-9 {
        return None;
    }
    // material inside the surface: the outward normal points away from the axis
    let inside = n.dot(rad) > 0.0;
    // the solid: radius r + slope z (z along the axis from the frame origin) over a span of the axis that covers the
    // tool and the vertex, cut short at a cone's apex
    let size = (bb.1 - bb.0).len() + rad.len() + r.abs() + 10.0;
    let h = rel.dot(ax);
    let (mut z0, mut z1) = (h - 2.0 * size, h + 2.0 * size);
    if slope.abs() > 1e-12 {
        let apex = -r / slope;
        if apex > z0 && apex < z1 {
            if apex < h { z0 = apex } else { z1 = apex }
        }
    }
    let rho = |z: f64| (r + slope * z).max(0.0);
    let (q0, q1) = (Vec2::new(rho(z0), z0), Vec2::new(rho(z1), z1));
    let (a0, a1) = (Vec2::new(0.0, z0), Vec2::new(0.0, z1));
    let mut segs = vec![];
    let pts: Vec<Vec2> = [a0, q0, q1, a1].into_iter().fold(vec![], |mut acc: Vec<Vec2>, p| {
        if acc.last().is_none_or(|l: &Vec2| (*l - p).len() > 1e-9) {
            acc.push(p);
        }
        acc
    });
    let tags = ["k0", "k1", "k2", "k3"];
    for i in 0..pts.len() {
        segs.push(ProfileSeg::line(tags[i], pts[i], pts[(i + 1) % pts.len()]));
    }
    // meridian frame: u radial, v along the axis. The seam is the end face's own (a clip face that coincides with the
    // end face then meets the same seam: one with its seam elsewhere split the face's region in the notch differently
    // and the coincident pieces did not fuse), unless the vertex lies on that seam: then it goes opposite the vertex
    let own = frame.x - ax * frame.x.dot(ax);
    let off_seam = own.len() > 1e-12 && (own.normalize().cross(rad.normalize()).len() > 1e-3 || own.normalize().dot(rad.normalize()) < 0.0);
    let x = if off_seam { own.normalize() } else { -rad.normalize() };
    let fr = ck_geom::frame_from(frame.o, x.cross(ax), x);
    let prof = Profile::new(fr, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized();
    let solid = ck_topo::make::revolve::revolve("clip", &prof, frame.o, ax, 0.0, std::f64::consts::TAU).ok()?;
    Some((g, if inside != into { OverflowClip::Keep(solid) } else { OverflowClip::Cut(solid) }))
}

/// How far past `v` (direction `out`, unit) a straight tool has to run for the cylinder or cone `g` that ends the edge to cut
/// all of its section: the largest distance from the section's points `section` (offsets from the edge) along `out` to the
/// surface, zero at least. `None` when one of those lines misses the surface, or meets it further off than `limit` or from
/// the other side: the wall does not close the round there. The edge leaves the material through the wall at `v`, or runs into
/// a wall standing there.
pub(super) fn run_on_to_surface(b: &Body, v: ck_topo::body::VertexId, g: FaceId, out: Vec3, section: &[Vec3], limit: f64) -> Option<f64> {
    let mut far = 0.0f64;
    for w in section {
        far = far.max(line_to_surface(b, v, g, out, *w).filter(|t| t.abs() <= limit)?);
    }
    Some(far)
}

/// Where the line through `v + w` along `out` passes the cylinder or cone `g` that ends an edge at `v`, the same way through
/// it as the edge does, as a distance from there along `out` (negative: before it).
pub(super) fn line_to_surface(b: &Body, v: ck_topo::body::VertexId, g: FaceId, out: Vec3, w: Vec3) -> Option<f64> {
    let (frame, r, slope) = match &b.face(g).surface {
        Surface::Cylinder { frame, r } => (*frame, *r, 0.0),
        Surface::Cone { frame, r, semi_angle } => (*frame, *r, semi_angle.tan()),
        _ => return None,
    };
    let (ax, pv) = (frame.z.normalize(), b.vertex(v).p);
    let side = nrm_at(b, g, pv).dot(out).signum();
    // |q + t d|^2 = (rho + slope (dz) t)^2 with q, d square to the axis and rho the surface's radius at the point's height
    let rel = pv + w - frame.o;
    let (h, dz) = (rel.dot(ax), out.dot(ax));
    let (q, d, rho) = (rel - ax * h, out - ax * dz, r + slope * h);
    let (qa, qb, qc) = (d.dot(d) - (slope * dz).powi(2), q.dot(d) - rho * slope * dz, q.dot(q) - rho * rho);
    let roots = if qa.abs() < 1e-12 {
        if qb.abs() < 1e-12 { return None }
        [-qc / (2.0 * qb); 2]
    } else {
        let disc = qb * qb - qa * qc;
        if disc < 0.0 { return None }
        [(-qb - disc.sqrt()) / qa, (-qb + disc.sqrt()) / qa]
    };
    // (on this nappe, and through the wall the same way as the edge at `v`)
    roots
        .into_iter()
        .filter(|t| rho + slope * dz * t > 0.0 && nrm_at(b, g, pv + w + out * *t).dot(out) * side > 1e-6)
        .min_by(|x, y| x.abs().total_cmp(&y.abs()))
}

/// The only other face at vertex `v` (any surface) leans over the edge's continuation past `v` (direction `out`): its
/// outward normal there points back against `out`, so the edge runs on into the material behind it (the sharp tip of a
/// lens-shaped pocket: one arc's rim runs into the other arc's wall).
pub(super) fn concave_reflex_end(b: &Body, v: ck_topo::body::VertexId, faces: &[FaceId], out: Vec3) -> bool {
    let mut ends: Vec<FaceId> = vec![];
    for x in b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v) {
        for f in b.edge_faces(x) {
            if !faces.contains(&f) && !ends.contains(&f) {
                ends.push(f);
            }
        }
    }
    ends.len() == 1 && nrm_at(b, ends[0], b.vertex(v).p).dot(out) < -1e-6
}

/// The planar faces that end an edge at vertex `v` (the edge runs on in direction `out` past it), when at least one of
/// them is oblique to the edge: one face as [`oblique_end_plane`], or two that meet at `v` along a convex edge (a rib's
/// slanted free face drawn to the corner of a step: the slanted face and the step's face end the edge together). The
/// body ends at each of them (outward normal along `out`): (a point on the planes, outward normals).
pub(super) fn oblique_end_planes(b: &Body, v: ck_topo::body::VertexId, faces: &[FaceId], out: Vec3) -> Option<(Vec3, Vec<Vec3>)> {
    if let Some((p, n)) = oblique_end_plane(b, v, faces, out) {
        return Some((p, vec![n]));
    }
    let at: Vec<EdgeId> = b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v).collect();
    let mut ends: Vec<FaceId> = vec![];
    for &x in &at {
        for f in b.edge_faces(x) {
            if !faces.contains(&f) && !ends.contains(&f) {
                ends.push(f);
            }
        }
    }
    if ends.len() != 2 || ends.iter().any(|&f| !matches!(b.face(f).surface, Surface::Plane { .. })) {
        return None;
    }
    let between = at.iter().copied().find(|&x| {
        let fs = b.edge_faces(x);
        fs.len() == 2 && fs.contains(&ends[0]) && fs.contains(&ends[1])
    })?;
    if super::mixed::line_edge_concave(b, between) != Some(false) {
        return None;
    }
    let ns: Vec<Vec3> = ends.iter().map(|&f| b.planar_normal(f).normalize()).collect();
    if ns.iter().any(|n| n.dot(out) <= 1e-6) || ns.iter().all(|n| n.cross(out).len() <= 1e-6) {
        return None;
    }
    Some((b.vertex(v).p, ns))
}

/// The outward normal of the planar face that ends an edge at a reflex corner at vertex `v` (the edge runs on in
/// direction `out` past it): it is the only other face there and it leans toward the material ahead (its outward
/// normal points back against `out`), like the wall of a petal that a hub arc's rim runs into.
pub(super) fn reflex_end_plane(b: &Body, v: ck_topo::body::VertexId, faces: &[FaceId], out: Vec3) -> Option<Vec3> {
    let mut ends: Vec<FaceId> = vec![];
    for x in b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v) {
        for f in b.edge_faces(x) {
            if !faces.contains(&f) && !ends.contains(&f) {
                ends.push(f);
            }
        }
    }
    if ends.len() != 1 || !matches!(b.face(ends[0]).surface, Surface::Plane { .. }) {
        return None;
    }
    let n = b.planar_normal(ends[0]).normalize();
    (n.dot(out) < -1e-6).then_some(n)
}

/// The only other face at vertex `v` is the wall of a round hole (a cylinder or cone whose material lies outside it) that
/// leans over the edge's continuation past `v` (direction `out`): the edge runs into a reflex corner of the hole's outline
/// (the chord of a D-shaped hole meeting its arc), and past `v` lies the material behind that wall. A convex tool that
/// ran on there would carve a groove into it (a thin sheet of the tool's leg left standing past the rim): it stops flush
/// at `v`, as at a planar wall that leans toward the material.
pub(super) fn hole_wall_reflex_end(b: &Body, v: ck_topo::body::VertexId, faces: &[FaceId], out: Vec3) -> bool {
    let mut ends: Vec<FaceId> = vec![];
    for x in b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v) {
        for f in b.edge_faces(x) {
            if !faces.contains(&f) && !ends.contains(&f) {
                ends.push(f);
            }
        }
    }
    if ends.len() != 1 {
        return false;
    }
    let frame = match &b.face(ends[0]).surface {
        Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => *frame,
        _ => return false,
    };
    let pv = b.vertex(v).p;
    let n = nrm_at(b, ends[0], pv);
    let ax = frame.z.normalize();
    let rel = pv - frame.o;
    let rad = rel - ax * rel.dot(ax);
    // leans toward the material ahead, and the material is outside the surface (the normal points to the axis)
    rad.len() > 1e-9 && n.dot(out) < -1e-6 && n.dot(rad) < 0.0
}

/// The solid of the cylinder that bounds an edge at its end vertex `v` (the edge runs
/// on in direction `od` past `v`), when that end meets exactly one more face, a
/// cylinder whose material lies inside it and ahead of the edge (a boss the edge runs
/// into): the tool must not cut into it, so it is cut by this solid.
pub(super) fn end_cylinder_solid(b: &Body, v: ck_topo::body::VertexId, od: Vec3, faces: &[FaceId], bb: (Vec3, Vec3)) -> Option<Body> {
    end_cylinder(b, v, od, faces, bb, 0)
}

/// [`end_cylinder_solid`] for an end where the cylinder's wall is tangent to the edge's direction (the face the edge borders runs
/// tangent into the cylinder: the boss's wall touches the front face along a line), see [`end_wall_overhangs`].
pub(super) fn end_cylinder_tangent(b: &Body, v: ck_topo::body::VertexId, od: Vec3, faces: &[FaceId], bb: (Vec3, Vec3)) -> Option<Body> {
    end_cylinder(b, v, od, faces, bb, 2)
}

/// [`end_cylinder_solid`] for an edge that ends ON a convex cylinder it does not run into (the material lies behind the end, the
/// cylinder's outward normal points along `od`): the solid of that cylinder, which a filling (concave) tool is intersected with so that
/// its flat end does not stand out past the round wall.
pub(super) fn end_cylinder_keep(b: &Body, v: ck_topo::body::VertexId, od: Vec3, faces: &[FaceId], bb: (Vec3, Vec3)) -> Option<Body> {
    end_cylinder(b, v, od, faces, bb, 1)
}

fn end_cylinder(b: &Body, v: ck_topo::body::VertexId, od: Vec3, faces: &[FaceId], bb: (Vec3, Vec3), mode: u8) -> Option<Body> {
    let mut ends: Vec<FaceId> = vec![];
    for x in b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v) {
        for f in b.edge_faces(x) {
            if !faces.contains(&f) && !ends.contains(&f) {
                ends.push(f);
            }
        }
    }
    // (a tangent end: the other region of the edge's own planar face, a face a boss that touches the edge's line pinched in two)
    if mode == 2 {
        let own = |g: FaceId| match &b.face(g).surface {
            Surface::Plane { frame: fg } => faces.iter().any(|&f| matches!(&b.face(f).surface, Surface::Plane { frame: ff } if ff.z.normalize().cross(fg.z.normalize()).len() < 1e-9 && (fg.o - ff.o).dot(ff.z.normalize()).abs() < 1e-9)),
            _ => false,
        };
        ends.retain(|&g| !own(g));
    }
    // (the faces of one cylinder surface that a join split in two, a boss standing on a half-round end of the same radius:
    // the lower and the upper face meet along a smooth rim edge and are one wall)
    if ends.len() > 1 {
        let same = |f: FaceId, g: FaceId| match (&b.face(f).surface, &b.face(g).surface) {
            (Surface::Cylinder { frame: a, r: ra }, Surface::Cylinder { frame: c, r: rc }) => {
                (ra - rc).abs() < 1e-9 * (1.0 + ra.abs()) && a.z.normalize().cross(c.z.normalize()).len() < 1e-9 && (c.o - a.o).cross(a.z.normalize()).len() < 1e-9 * (1.0 + ra.abs())
            }
            _ => false,
        };
        if !ends.iter().all(|&g| same(ends[0], g)) {
            return None;
        }
        ends.truncate(1);
    }
    if ends.len() != 1 {
        return None;
    }
    let Surface::Cylinder { frame, r } = &b.face(ends[0]).surface else { return None };
    let pv = b.vertex(v).p;
    let (u, w) = b.face(ends[0]).surface.closest_param(pv);
    let n = b.outward_normal(ends[0], u, w).normalize();
    let rel = pv - frame.o;
    let rad = rel - frame.z * rel.dot(frame.z);
    // material is ahead of the edge (the face leans toward it) and inside the cylinder (normal points away from the axis)
    let ahead = match mode {
        1 => n.dot(od) < 1e-9,
        2 => n.dot(od) > 1e-3,
        _ => n.dot(od) > -1e-9,
    };
    if ahead || n.dot(rad) <= 0.0 {
        return None;
    }
    let big = 4.0 * (bb.1 - bb.0).len() + 4.0 * rad.len() + 10.0;
    let t = rel.dot(frame.z);
    let lp = ProfileLoop::new(vec![ProfileSeg::circle("e1", Vec2::new(0.0, 0.0), *r)]);
    // the clip's seam on the side away from the vertex: the face's own frame may put it right at the vertex (an arc
    // that starts there), where the tool's end meets the cylinder, and the cut then loses the cylinder face
    let prof = Profile::new(ck_geom::frame_from(frame.o, frame.z, -rad), vec![ProfileRegion { outer: lp, holes: vec![] }]);
    extrude("clip", &prof, ExtrudeOpts { s0: t - big, s1: t + big, dir: None, draft: 0.0 }).ok()
}

/// Two edges whose directions at their shared vertex differ by less than this (radians) continue each other: an outline from
/// another system, or from a sketch solved to a tolerance, has its arcs start a little off its lines.
const SMOOTH_JOINT: f64 = 3e-3;

/// Vertices where two of the selected edges continue each other tangentially (see [`TANGENT_FLUSH`]).
pub(super) fn tangent_flush_vertices(b: &Body, sel: &[EdgeId]) -> Vec<Vec3> {
    let mut flush: Vec<Vec3> = vec![];
    {
        for &e in sel {
            let ed = b.edge(e);
            if ed.v0 == ed.v1 {
                continue;
            }
            for v in [ed.v0, ed.v1] {
                let d = ed.curve.tangent(if ed.v0 == v { ed.t0 } else { ed.t1 });
                if d.len() < 1e-12 {
                    continue;
                }
                let tangent_mate = sel.iter().copied().filter(|&x| x != e).any(|x| {
                    let ex = b.edge(x);
                    if ex.v0 != v && ex.v1 != v {
                        return false;
                    }
                    let dx = ex.curve.tangent(if ex.v0 == v { ex.t0 } else { ex.t1 });
                    dx.len() > 1e-12 && d.normalize().cross(dx.normalize()).len() < SMOOTH_JOINT
                });
                let p = b.vertex(v).p;
                if tangent_mate && !flush.iter().any(|q| q.dist(p) < 1e-9) {
                    flush.push(p);
                }
            }
        }
    }
    flush
}

/// End vertices of the selected edges where the outline goes on tangentially into an edge that is not selected (a
/// flank picked without the round petal end it runs into: the continuing edge shares one face with it and leaves the
/// vertex in the same direction). A convex fillet tool stops flush there: run on, it would cut into the rim of the
/// unselected edge and leave an overlapping end on the junction.
pub(super) fn open_tangent_ends(b: &Body, sel: &[EdgeId]) -> Vec<Vec3> {
    let mut out: Vec<Vec3> = vec![];
    for &e in sel {
        let ed = b.edge(e);
        if ed.v0 == ed.v1 {
            continue;
        }
        let fe = b.edge_faces(e);
        // the end arc of a wall fillet (super::torus_corner) whose other rim is not selected runs on past it by design
        if fe.iter().any(|&f| matches!(b.face(f).name.role, Role::Blend(_))) {
            continue;
        }
        for v in [ed.v0, ed.v1] {
            let d = ed.curve.tangent(if ed.v0 == v { ed.t0 } else { ed.t1 });
            if d.len() < 1e-12 {
                continue;
            }
            let open = b.edge_ids().filter(|&x| x != e && !sel.contains(&x) && (b.edge(x).v0 == v || b.edge(x).v1 == v)).any(|x| {
                let ex = b.edge(x);
                let fx = b.edge_faces(x);
                if fx.len() != 2 || fx.iter().filter(|f| fe.contains(f)).count() != 1 {
                    return false;
                }
                let dx = ex.curve.tangent(if ex.v0 == v { ex.t0 } else { ex.t1 });
                dx.len() > 1e-12 && d.normalize().cross(dx.normalize()).len() < SMOOTH_JOINT
            });
            let p = b.vertex(v).p;
            if open && !out.iter().any(|q| q.dist(p) < 1e-9) {
                out.push(p);
            }
        }
    }
    out
}

/// The original vertices (with `true` when material lies behind the end face, so
/// a tool may run on past it) where two or more of the `sel` edges meet and not
/// all of them are concave straight edges of planar faces (three of those get the
/// sphere patch). An earlier tool of the feature shortens the later edge there; a
/// concave tool runs on to the original vertex.
pub(super) fn junction_vertices(b: &Body, sel: &[EdgeId], tol: f64) -> EndConditions {
    let concave = |e: EdgeId| -> bool {
        let ed = b.edge(e);
        if !matches!(ed.curve, Curve::Line { .. }) {
            return false;
        }
        let fs = b.edge_faces(e);
        if fs.len() != 2 || fs.iter().any(|&f| !matches!(b.face(f).surface, Surface::Plane { .. })) {
            return false;
        }
        let d = (b.vertex(ed.v1).p - b.vertex(ed.v0).p).normalize();
        let Some(co) = b.edge_coedges(e).into_iter().find(|&c| b.coedge_face(c) == fs[0]) else { return false };
        let tdir = if b.coedge(co).rev { -d } else { d };
        b.planar_normal(fs[0]).cross(tdir).dot(b.planar_normal(fs[1])) > 1e-9
    };
    let mut out: Vec<(Vec3, bool)> = vec![];
    let mut flush: Vec<Vec3> = vec![];
    if TANGENT_FLUSH.with(|c| c.get()) {
        flush = tangent_flush_vertices(b, sel);
    }
    if super::rounds::KINK_FLUSH.with(|c| c.get()) {
        flush.extend(super::rounds::kink_ends(b, sel));
    }
    for &e in sel {
        let ed = b.edge(e);
        if matches!(ed.curve, Curve::Line { .. }) {
            let efs = b.edge_faces(e);
            for (v, other) in [(ed.v0, ed.v1), (ed.v1, ed.v0)] {
                let outd = (b.vertex(v).p - b.vertex(other).p).normalize();
                let mut ends: Vec<FaceId> = vec![];
                for x in b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v) {
                    for f in b.edge_faces(x) {
                        if !efs.contains(&f) && !ends.contains(&f) {
                            ends.push(f);
                        }
                    }
                }
                if ends.len() == 1 && matches!(b.face(ends[0]).surface, Surface::Plane { .. }) && b.planar_normal(ends[0]).dot(outd) < -1e-9 {
                    flush.push(b.vertex(v).p);
                }
            }
        }
        for v in [ed.v0, ed.v1] {
            let at: Vec<EdgeId> = sel.iter().copied().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v).collect();
            let p = b.vertex(v).p;
            if at.len() < 2 || (at.len() == 3 && at.iter().all(|&x| concave(x))) || out.iter().any(|(q, _)| q.dist(p) <= tol) {
                continue;
            }
            // the end face of the concave edge here: the face at the vertex not on the edge
            let Some(&ce) = at.iter().find(|&&x| concave(x)) else { continue };
            let cd = b.edge(ce);
            let other = if cd.v0 == v { b.vertex(cd.v1).p } else { b.vertex(cd.v0).p };
            let out_dir = (p - other).normalize();
            let on_edge = b.edge_faces(ce);
            let mut ends: Vec<FaceId> = vec![];
            for x in b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v) {
                for f in b.edge_faces(x) {
                    if !on_edge.contains(&f) && !ends.contains(&f) {
                        ends.push(f);
                    }
                }
            }
            // the faces other than the concave edge's own: the plane perpendicular to it decides
            let behind = ends.iter().filter(|&&f| matches!(b.face(f).surface, Surface::Plane { .. })).any(|&f| {
                let n = b.planar_normal(f);
                n.cross(out_dir).len() < 1e-6 && n.dot(out_dir) < 0.0
            });
            out.push((p, behind));
        }
    }
    EndConditions { ext: out, flush, mitre: vec![], patch: vec![], shared: shared_ends(b, sel), sel_pts: selection_points(b, sel) }
}

/// Both faces border a blend face of `feature` in `b` (their shared edge was
/// consumed by a tool of this feature).
pub(super) fn blended_by_earlier_tool(b: &Body, fa: &str, fb: &str, feature: &str) -> bool {
    // (a face an earlier tool split in regions, `E2.C1~1` and `E2.C1~2`, is still named by its own name)
    let named = |id: &str| -> Vec<FaceId> {
        match b.find_face(id) {
            Some(f) => vec![f],
            None => b
                .face_ids()
                .filter(|&f| {
                    let mut n = b.face(f).name.clone();
                    n.region = None;
                    n.id() == id
                })
                .collect(),
        }
    };
    let (f1, f2) = (named(fa), named(fb));
    if f1.is_empty() || f2.is_empty() {
        return false;
    }
    b.face_ids().any(|g| {
        let n = &b.face(g).name;
        n.feature == feature && matches!(n.role, Role::Blend(_)) && {
            let nb = b.face_neighbors(g);
            nb.iter().any(|f| f1.contains(f)) && nb.iter().any(|f| f2.contains(f))
        }
    })
}

/// Some blend face of `feature` has an edge within `reach` of the point `at`.
pub(super) fn blend_runs_anywhere(b: &Body, feature: &str, at: Vec3, reach: f64) -> bool {
    let reach = reach + 1e-6 * (1.0 + at.len());
    b.face_ids().any(|g| {
        let n = &b.face(g).name;
        n.feature == feature && matches!(n.role, Role::Blend(_)) && b.face_edges(g).iter().any(|&e| {
            let ed = b.edge(e);
            crate::boolean::imprint::dist_in_range(&ed.curve, (ed.t0, ed.t1), at).1 <= reach
        })
    })
}

/// The vertices where two or more of the `sel` edges meet.
pub(super) fn shared_ends(b: &Body, sel: &[EdgeId]) -> Vec<Vec3> {
    shared_ends_by(b, sel)
}

/// A point on every edge of `sel` (its middle).
pub(super) fn selection_points(b: &Body, sel: &[EdgeId]) -> Vec<Vec3> {
    sel.iter().map(|&e| { let ed = b.edge(e); ed.curve.eval(0.5 * (ed.t0 + ed.t1)) }).collect()
}

fn shared_ends_by(b: &Body, sel: &[EdgeId]) -> Vec<Vec3> {
    let mut out: Vec<Vec3> = vec![];
    for (i, &e) in sel.iter().enumerate() {
        let ed = b.edge(e);
        for v in [ed.v0, ed.v1] {
            let p = b.vertex(v).p;
            // (a straight edge that goes on in the same line as another straight selected edge is one run split at the vertex:
            // each tool may run on past it)
            let dir_at = |x: EdgeId| {
                let ex = b.edge(x);
                if !matches!(ex.curve, Curve::Line { .. }) {
                    return None;
                }
                let (a, c) = (b.vertex(ex.v0).p, b.vertex(ex.v1).p);
                Some(if ex.v0 == v { c - a } else { a - c }.normalize())
            };
            let other = sel.iter().enumerate().any(|(j, &x)| {
                j != i
                    && (b.edge(x).v0 == v || b.edge(x).v1 == v)
                    && !matches!((dir_at(e), dir_at(x)), (Some(d1), Some(d2)) if (d1 + d2).len() < 1e-9)
            });
            if other && !out.iter().any(|q| q.dist(p) < 1e-9) {
                out.push(p);
            }
        }
    }
    out
}

/// A convex tool's end at `v` (the edge runs on in direction `od` past it) where the only other face is a convex cylinder
/// wall (see [`end_cylinder_solid`]) that RISES over the strip the tool takes: material lies on the outer side of one of the
/// edge's planar faces, inside the column of the cylinder (a boss standing on the plate the edge rounds, its wall tangent to
/// the edge's other face). The round then ends on the wall: the tool runs on and is cut by the column, instead of stopping
/// flush at the tangent point, which would cut the plate away under the boss and leave it overhanging. False for a wall that
/// ends at the face the edge borders (a stadium's round end under a flat top: the rim goes on as a tangent edge).
pub(super) fn end_wall_overhangs(b: &Body, v: ck_topo::body::VertexId, od: Vec3, faces: &[FaceId], tol: f64) -> bool {
    if end_cylinder(b, v, od, faces, b.bbox(), 2).is_none() {
        return false;
    }
    let mut ends: Vec<FaceId> = vec![];
    for x in b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v) {
        for f in b.edge_faces(x) {
            if !faces.contains(&f) && !ends.contains(&f) {
                ends.push(f);
            }
        }
    }
    let Some(Surface::Cylinder { frame, .. }) = ends.iter().map(|&g| &b.face(g).surface).find(|s| matches!(s, Surface::Cylinder { .. })) else { return false };
    let pv = b.vertex(v).p;
    let rel = pv - frame.o;
    let rad = rel - frame.z * rel.dot(frame.z) / frame.z.dot(frame.z);
    if rad.len() < 1e-9 {
        return false;
    }
    let inward = -rad.normalize();
    let s = 1e-3 * (b.bbox().1 - b.bbox().0).len().max(1.0);
    let cont = crate::contain::Containment::new(b, tol);
    faces.iter().any(|&g| {
        if !matches!(b.face(g).surface, Surface::Plane { .. }) {
            return false;
        }
        let n = b.planar_normal(g).normalize();
        n.dot(inward).abs() < 0.3 && cont.classify_point(pv + inward * s + n * s, tol) == crate::contain::Loc::In
    })
}

/// How far the straight run of edge `e` goes on past its vertex `v` (direction `od`) as further straight edges of the same line
/// that border the same two faces (one run a vertex splits, such as the front edge of a plate a boss touches): their summed length.
pub(super) fn collinear_run_beyond(b: &Body, e: EdgeId, v: ck_topo::body::VertexId, od: Vec3) -> f64 {
    let fe = b.edge_faces(e);
    let (mut at, mut last, mut total) = (v, e, 0.0);
    loop {
        let next = b.edge_ids().filter(|&x| x != last && (b.edge(x).v0 == at || b.edge(x).v1 == at)).find(|&x| {
            let ex = b.edge(x);
            if !matches!(ex.curve, Curve::Line { .. }) {
                return false;
            }
            let (a, c) = (b.vertex(ex.v0).p, b.vertex(ex.v1).p);
            let d = if ex.v0 == at { c - a } else { a - c };
            let fx = b.edge_faces(x);
            d.len() > 1e-12 && (d.normalize() - od).len() < 1e-9 && fx.len() == 2 && fx.iter().all(|f| fe.iter().any(|g| g == f || same_plane(b, *f, *g)))
        });
        let Some(x) = next else { return total };
        let ex = b.edge(x);
        total += b.vertex(ex.v0).p.dist(b.vertex(ex.v1).p);
        at = if ex.v0 == at { ex.v1 } else { ex.v0 };
        last = x;
        if total > 1e6 {
            return total;
        }
    }
}

fn same_plane(b: &Body, f: FaceId, g: FaceId) -> bool {
    match (&b.face(f).surface, &b.face(g).surface) {
        (Surface::Plane { frame: a }, Surface::Plane { frame: c }) => a.z.normalize().cross(c.z.normalize()).len() < 1e-9 && (c.o - a.o).dot(a.z.normalize()).abs() < 1e-9,
        _ => false,
    }
}

/// The end `v` (the edge leaving it along `-od`) of a straight edge between the planes `faces`, when one of the two
/// planes goes on tangentially into a cylinder across a straight edge through `v` (the spring line of an earlier round) that
/// is not square to the edge. Returns the normal of the plane through that spring line
/// square to the plane it leaves, pointing back along the edge (the side the round keeps).
pub(super) fn spring_line_end(b: &Body, v: ck_topo::body::VertexId, faces: &[FaceId], od: Vec3) -> Option<Vec3> {
    let at: Vec<EdgeId> = b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v).collect();
    let mut ends: Vec<FaceId> = vec![];
    for &x in &at {
        for f in b.edge_faces(x) {
            if !faces.contains(&f) && !ends.contains(&f) {
                ends.push(f);
            }
        }
    }
    if !faces.iter().all(|&f| matches!(b.face(f).surface, Surface::Plane { .. })) {
        return None;
    }
    let pv = b.vertex(v).p;
    let od = od.normalize();
    for &x in &at {
        let fs = b.edge_faces(x);
        let Some(&ft) = fs.iter().find(|f| faces.contains(f)) else { continue };
        let Some(&t) = fs.iter().find(|f| ends.contains(f)) else { continue };
        if fs.len() != 2 || !matches!(b.face(t).surface, Surface::Cylinder { .. }) || !matches!(b.edge(x).curve, Curve::Line { .. }) {
            continue;
        }
        let nt = b.planar_normal(ft).normalize();
        if nrm_at(b, t, pv).dot(nt) < 1.0 - 1e-9 {
            continue;
        }
        let ex = b.edge(x);
        let s = (b.vertex(ex.v1).p - b.vertex(ex.v0).p).normalize();
        let n = s.cross(nt);
        if n.len() < 1e-9 {
            continue;
        }
        let n = n.normalize();
        // (nearly along the edge: not an end of this kind; square to it is left to the caller, over the section's reach)
        if n.dot(od).abs() < 0.5 {
            return None;
        }
        return Some(if n.dot(od) < 0.0 { n } else { -n });
    }
    None
}

/// The exact joint of a straight round (radius `r`, between the planes `faces`, `convex` or not) with the round that goes on from
/// it along the tangent chain past its end `v`, where one of the planes goes on tangentially into an earlier round's cylinder
/// across a spring line through `v` that is not square to the edge ([`spring_line_end`]'s case, when the chain is picked on: the
/// foot of a drafted tower on a drafted wall, the tower's bottom round meeting the wall in an elliptical arc). The ball that
/// rolls along the edge touches the spring line where its centre is `r` from both planes and its foot on that plane lies on the
/// spring line; there it touches the cylinder too, and the round of the arc goes on from that section. The two rounds meet in
/// that circular section, square to the edge. Returns (a point of the joint's plane: the ball centre there, the plane's normal
/// pointing back along the edge, the side the straight round keeps).
pub(super) fn spring_line_junction(b: &Body, v: ck_topo::body::VertexId, faces: &[FaceId], od: Vec3, r: f64, convex: bool) -> Option<(Vec3, Vec3)> {
    spring_line_end(b, v, faces, od)?;
    if faces.len() != 2 {
        return None;
    }
    let pv = b.vertex(v).p;
    let od = od.normalize();
    let normal = |f: FaceId| {
        let (u, w) = b.face(f).surface.closest_param(pv);
        b.outward_normal(f, u, w).try_normalize()
    };
    let (n0, n1) = (normal(faces[0])?, normal(faces[1])?);
    let at: Vec<EdgeId> = b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v).collect();
    // the spring line: the straight edge at `v` between one of the planes and a cylinder the plane goes on into
    let (s, nt) = at.iter().find_map(|&x| {
        let fs = b.edge_faces(x);
        if fs.len() != 2 || !matches!(b.edge(x).curve, Curve::Line { .. }) {
            return None;
        }
        let (i, t) = if faces.contains(&fs[0]) { (fs[0], fs[1]) } else { (fs[1], fs[0]) };
        if !faces.contains(&i) || faces.contains(&t) || !matches!(b.face(t).surface, Surface::Cylinder { .. }) {
            return None;
        }
        let ex = b.edge(x);
        Some(((b.vertex(ex.v1).p - b.vertex(ex.v0).p).normalize(), if i == faces[0] { n0 } else { n1 }))
    })?;
    let m = s.cross(nt).try_normalize()?;
    let k = if convex { -r } else { r };
    // centre: k off both planes, in the plane through the spring line square to the plane it leaves
    let rows = [n0, n1, m];
    let rhs = [n0.dot(pv) + k, n1.dot(pv) + k, m.dot(pv)];
    let det = rows[0].dot(rows[1].cross(rows[2]));
    if det.abs() < 1e-9 {
        return None;
    }
    let c = (rows[1].cross(rows[2]) * rhs[0] + rows[2].cross(rows[0]) * rhs[1] + rows[0].cross(rows[1]) * rhs[2]) / det;
    // (within a radius of the vertex along the edge: further off, the spring line is not this edge's end)
    if (c - pv).dot(od).abs() > r {
        return None;
    }
    Some((c, -od))
}

/// The end of a concave straight blend at vertex `v` (the edge runs on in direction `od` past it) where the face that ends the
/// edge goes on tangentially into a cylinder over the round's footprint: a plate's top, square to the edge, that rolls up into
/// a bend (a sheet's leg beside a rolled wall). The two end faces are a plane `P` square to the edge and a cylinder `C` whose
/// axis runs along their common straight edge through `v`; `section` holds the round's section points as offsets from the
/// edge (contacts and corner). Where the section reaches over the cylinder's side of that edge, the round's material is bounded
/// by the cylinder carried on along its axis, not by `P`'s plane: the tool runs on past `v` and the air beyond the chain `P`,
/// `C` is cut from it. Returns (run-on past `v`, the solid to cut), or `None` when the end is not such a chain or the section
/// stays over `P` (the flush end is then exact) or reaches past the part of `C` that exists.
///
/// The joint may also be set back from `v` inside the round's section (a leg's cap that runs on as a short flat strip past the
/// edge before it rolls into the bend, the support face going on coplanar beside it): `P` is then the only end face at `v`, and
/// the joint is an edge of `P` with `C`, parallel to the axis at a distance `w_j` from `v` square to it, with `v` at or inside the
/// joint's extent along the axis. Between the edge and the joint the round is bounded by `P`'s plane, beyond it by `C`.
pub(super) fn tangent_chain_end(b: &Body, v: ck_topo::body::VertexId, faces: &[FaceId], od: Vec3, section: &[Vec3], tol: f64) -> Option<(f64, Body)> {
    let at: Vec<EdgeId> = b.edge_ids().filter(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v).collect();
    let mut ends: Vec<FaceId> = vec![];
    for &x in &at {
        for f in b.edge_faces(x) {
            if !faces.contains(&f) && !ends.contains(&f) {
                ends.push(f);
            }
        }
    }
    let od = od.normalize();
    let pv = b.vertex(v).p;
    // (P, C, the joint's offset from v square to the axis: zero when the joint runs through v)
    let (_p, c, wj_vec) = match through_v_joint(b, &at, &ends, od, pv) {
        Some((p, c)) => (p, c, Vec3::ZERO),
        None => set_back_joint(b, &ends, od, pv, section, tol)?,
    };
    let Surface::Cylinder { frame, r: rho } = b.face(c).surface.clone() else { return None };
    let ax = frame.z.normalize();
    // `o3`: the point of the joint's line in the section plane through v
    let o3 = pv + wj_vec;
    let wj = wj_vec.len();
    // section coordinates: w in P square to the joint, toward the cylinder's side; s along od (the air side of P)
    let rel = o3 - frame.o;
    let s_c = -(rel - ax * rel.dot(ax)).dot(od);
    if ((s_c.abs() - rho).abs()) > 1e-7 * (1.0 + rho) || (rel - ax * rel.dot(ax) + od * s_c).len() > 1e-7 * (1.0 + rho) {
        return None;
    }
    let pts: Vec<Vec3> = b.face_edges(c).into_iter().flat_map(|x| b.sample_edge(x, 0.05)).collect();
    let w = if wj > 0.0 {
        wj_vec / wj
    } else {
        let w0 = od.cross(ax).normalize();
        let side = pts.iter().map(|q| (*q - pv).dot(w0)).fold(0.0f64, |m, d| if d.abs() > m.abs() { d } else { m });
        if side.abs() < 1e-9 {
            return None;
        }
        if side > 0.0 { w0 } else { -w0 }
    };
    // (the section's reach past the joint)
    let maxw = section.iter().map(|q| q.dot(w)).fold(0.0f64, f64::max) - wj;
    if maxw <= 10.0 * tol || maxw >= rho * (1.0 - 1e-6) {
        return None;
    }
    // the chain point under the section's far reach must be on C (a shift along the axis into the face, which lies on one
    // side of v along it)
    let along = pts.iter().map(|q| (*q - pv).dot(ax)).fold(0.0f64, |m, d| if d.abs() > m.abs() { d } else { m });
    let s_far = s_c - s_c.signum() * (rho * rho - maxw * maxw).sqrt();
    let probe = o3 + w * maxw + od * s_far + ax * (along.signum() * 1e-3 * rho.min(along.abs()));
    if crate::boolean::classify::point_in_face(b, c, probe, tol) == crate::boolean::classify::Where::Out {
        return None;
    }
    // the air beyond the chain, as a section (w, s) extruded along the axis (over P's side of the joint: the air beyond P's
    // plane, so a set-back joint keeps the round flush with P between the edge and the joint)
    let (lo, hi) = b.bbox();
    let big = 4.0 * (hi - lo).len() + 4.0 * rho + 10.0;
    let fr = ck_geom::Frame { o: o3, x: w, y: od, z: w.cross(od) };
    let (o, cen) = (Vec2::new(0.0, 0.0), Vec2::new(0.0, s_c));
    let (run_on, segs) = if s_c > 0.0 {
        // a concave cylinder (the inside of the bend): the air is inside the circle on its side
        let top = Vec2::new(0.0, 2.0 * rho);
        (
            rho,
            vec![
                ProfileSeg::arc("c0", cen, o, top),
                ProfileSeg::line("c1", top, Vec2::new(-big, 2.0 * rho)),
                ProfileSeg::line("c2", Vec2::new(-big, 2.0 * rho), Vec2::new(-big, 0.0)),
                ProfileSeg::line("c3", Vec2::new(-big, 0.0), o),
            ],
        )
    } else {
        // a convex cylinder (the outside of the bend): the air is outside the circle, which falls away into the material
        let m = 0.5 * rho;
        let side_pt = Vec2::new(rho, s_c);
        let s_top = m + rho;
        (
            m,
            vec![
                ProfileSeg::arc("c0", cen, side_pt, o).reversed(),
                ProfileSeg::line("c1", side_pt, Vec2::new(rho, s_top)),
                ProfileSeg::line("c2", Vec2::new(rho, s_top), Vec2::new(-big, s_top)),
                ProfileSeg::line("c3", Vec2::new(-big, s_top), Vec2::new(-big, 0.0)),
                ProfileSeg::line("c4", Vec2::new(-big, 0.0), o),
            ],
        )
    };
    let prof = Profile::new(fr, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized();
    let solid = extrude("clip", &prof, ExtrudeOpts { s0: -big, s1: big, dir: None, draft: 0.0 }).ok()?;
    Some((run_on, solid))
}

/// [`tangent_chain_end`] with the joint through `v`: the end faces are exactly a plane `P` square to the edge and a cylinder
/// `C`, whose common straight edge runs through `v` along the cylinder's axis, smooth (G1). Returns (P, C).
fn through_v_joint(b: &Body, at: &[EdgeId], ends: &[FaceId], od: Vec3, pv: Vec3) -> Option<(FaceId, FaceId)> {
    if ends.len() != 2 {
        return None;
    }
    let pi = ends.iter().position(|&f| matches!(b.face(f).surface, Surface::Plane { .. }))?;
    let (p, c) = (ends[pi], ends[1 - pi]);
    let Surface::Cylinder { frame, r: rho } = &b.face(c).surface else { return None };
    // P is square to the edge and the body ends at it
    if b.planar_normal(p).normalize().dot(od) < 1.0 - 1e-9 || !(*rho > 0.0) {
        return None;
    }
    let ax = frame.z.normalize();
    let joint = at.iter().copied().find(|&x| {
        let fs = b.edge_faces(x);
        fs.len() == 2 && fs.contains(&p) && fs.contains(&c) && matches!(b.edge(x).curve, Curve::Line { .. })
    })?;
    let je = b.edge(joint);
    let jd = (b.vertex(je.v1).p - b.vertex(je.v0).p).normalize();
    if jd.cross(ax).len() > 1e-9 || ax.dot(od).abs() > 1e-9 || nrm_at(b, c, pv).dot(od) < 1.0 - 1e-9 {
        return None;
    }
    Some((p, c))
}

/// [`tangent_chain_end`] with the joint set back from `v`: the end face `P` at `v` is a plane square to the edge, and one of
/// its straight edges is a smooth joint with a cylinder `C` along `C`'s axis, square to the edge, at a distance `w_j` from `v`
/// inside the round's section (the section reaches past it), with `v` at or inside the joint's extent along the axis. The
/// nearest such joint. Returns (P, C, the offset from `v` to the joint's line square to the axis).
fn set_back_joint(b: &Body, ends: &[FaceId], od: Vec3, pv: Vec3, section: &[Vec3], tol: f64) -> Option<(FaceId, FaceId, Vec3)> {
    let p = ends.iter().copied().find(|&f| matches!(b.face(f).surface, Surface::Plane { .. }) && b.planar_normal(f).normalize().dot(od) >= 1.0 - 1e-9)?;
    let reach = |w: Vec3| section.iter().map(|q| q.dot(w)).fold(0.0f64, f64::max);
    let mut best: Option<(FaceId, FaceId, Vec3)> = None;
    for x in b.face_edges(p) {
        let ed = b.edge(x);
        if !matches!(ed.curve, Curve::Line { .. }) {
            continue;
        }
        let fs = b.edge_faces(x);
        if fs.len() != 2 {
            continue;
        }
        let Some(c) = fs.iter().copied().find(|&g| g != p) else { continue };
        let Surface::Cylinder { frame, r: rho } = &b.face(c).surface else { continue };
        if !(*rho > 0.0) {
            continue;
        }
        let ax = frame.z.normalize();
        let (j0, j1) = (b.vertex(ed.v0).p, b.vertex(ed.v1).p);
        let len = j0.dist(j1);
        if len <= 10.0 * tol {
            continue;
        }
        let jd = (j1 - j0) / len;
        if jd.cross(ax).len() > 1e-9 || ax.dot(od).abs() > 1e-9 {
            continue;
        }
        let t = (pv - j0).dot(jd);
        let eps = 1e-6 * (1.0 + len);
        if t < -eps || t > len + eps {
            continue;
        }
        let wv = j0 + jd * t - pv;
        let wj = wv.len();
        if wj <= 10.0 * tol || wv.dot(od).abs() > 1e-7 * (1.0 + wj) || reach(wv / wj) <= wj + 10.0 * tol {
            continue;
        }
        if nrm_at(b, c, j0 + jd * t.clamp(0.0, len)).dot(od) < 1.0 - 1e-9 {
            continue;
        }
        if best.as_ref().is_none_or(|x| wj < x.2.len()) {
            best = Some((p, c, wv));
        }
    }
    best
}
