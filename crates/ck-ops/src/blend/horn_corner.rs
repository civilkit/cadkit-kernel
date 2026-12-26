//! Two equal convex rounds meeting at the end of a concave edge left sharp (the top edges of an L at its inside corner,
//! every edge rounded but the upright one). The ordinary rounds run on past the vertex and meet in a mitre. A rolling ball
//! does not: it swings round the concave edge's line from one face to the next, touching it at the vertex, so the two
//! rounds are joined by a part of a horn torus (major and minor radius `r`, about that line). With the concave edge square
//! to the face the two picked edges share, the joint is exact: both rounds stop on the planes through the vertex square to
//! their edges, and a solid of revolution takes away what lies between the torus and the edge.
//!
//! The mitred body is built first and stands whenever the joint cannot be shown to be right: the joint is a second blend
//! of the whole selection, held to what is left of the feature's budget, and its result is taken only when it keeps every
//! face of the mitred body by name and holds more than it by the mitres' slivers.

use super::apply::apply_tool;
use super::build::blend_edges_tangent_chain;
use super::model::{FilletProfile, Spec};
use super::rounds::blend_edges;
use super::torus_corner::edge_concave;
use crate::boolean::Op;
use ck_core::budget::{self, WorkScope};
use ck_geom::curve::Curve;
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::{Body, EdgeId, FaceName, VertexId};
use ck_topo::make::{Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::cell::RefCell;
use std::collections::HashMap;

/// A first build of more work than this ([`budget::work`]) is not repeated.
const REPEAT_WORK: u64 = 3_000_000;

thread_local! {
    /// While the joint's blend runs: each horn vertex with the direction of a picked edge away from it, where that edge's
    /// round stops flush (and nowhere else).
    static FLUSH: RefCell<Vec<(Vec3, Vec3)>> = const { RefCell::new(Vec::new()) };
}

/// The ends the joint being built stops flush, as `(vertex, direction of the edge away from it)` (none otherwise).
pub(super) fn flush_ends() -> Vec<(Vec3, Vec3)> {
    FLUSH.with(|f| f.borrow().clone())
}

/// A vertex for the horn joint: its point, the outward normal `n` of the face the two picked edges share (the concave edge
/// runs away from it, into the material side) and the outward normals of the concave edge's two faces.
struct Horn {
    v: Vec3,
    n: Vec3,
    walls: [Vec3; 2],
    /// The pick numbers of the two rounds the joint connects (the `k` of their faces `B<k>`), the lower first.
    rounds: [usize; 2],
    /// The directions of the two picked edges away from the vertex.
    away: [Vec3; 2],
}

impl Horn {
    /// The angle the ball swings through, from one wall's normal to the other's.
    fn swing(&self) -> f64 {
        self.walls[0].dot(self.walls[1]).clamp(-1.0, 1.0).acos()
    }
}

/// The vertices a horn can stand at: three straight edges between planes, one of them concave. Read off the topology (one
/// pass over the edges), so a body with none costs nothing more.
fn candidates(b: &Body) -> Vec<(VertexId, Vec<EdgeId>)> {
    let mut at: HashMap<VertexId, Vec<EdgeId>> = HashMap::new();
    for e in b.edge_ids() {
        let ed = b.edge(e);
        at.entry(ed.v0).or_default().push(e);
        if ed.v1 != ed.v0 {
            at.entry(ed.v1).or_default().push(e);
        }
    }
    let plane_line = |e: EdgeId| {
        matches!(b.edge(e).curve, Curve::Line { .. }) && b.edge_faces(e).iter().all(|&f| matches!(b.face(f).surface, Surface::Plane { .. }))
    };
    b.vertex_ids()
        .filter_map(|v| at.remove(&v).map(|inc| (v, inc)))
        .filter(|(_, inc)| inc.len() == 3 && inc.iter().all(|&e| plane_line(e)))
        .filter(|(_, inc)| inc.iter().filter(|&&e| edge_concave(b, e) == Some(true)).count() == 1)
        .collect()
}

fn horns(b: &Body, edges: &[(String, String, Vec3)]) -> Vec<Horn> {
    // before any pick is looked up
    let candidates = candidates(b);
    if candidates.is_empty() {
        return vec![];
    }
    // (one entry per pick, so a position in it is the pick's number)
    let sel: Vec<Option<EdgeId>> = edges.iter().map(|(fa, fb, at)| super::find::find_edge(b, fa, fb, *at)).collect();
    let mut out = vec![];
    for (v, inc) in candidates {
        let (picked, sharp): (Vec<EdgeId>, Vec<EdgeId>) = inc.iter().partition(|&&e| sel.contains(&Some(e)));
        if picked.len() != 2 || !picked.iter().all(|&e| edge_concave(b, e) == Some(false)) || edge_concave(b, sharp[0]) != Some(true) {
            continue;
        }
        let walls = b.edge_faces(sharp[0]);
        if walls.len() != 2 {
            continue;
        }
        let Some(&top) = b.edge_faces(picked[0]).iter().find(|f| b.edge_faces(picked[1]).contains(f) && !walls.contains(f)) else { continue };
        let ed = b.edge(sharp[0]);
        let p = b.vertex(v).p;
        let other = b.vertex(if ed.v0 == v { ed.v1 } else { ed.v0 }).p;
        let n = b.planar_normal(top);
        // the concave edge square to the shared face
        if (p - other).normalize().dot(n) < 1.0 - 1e-9 {
            continue;
        }
        let number = |e: EdgeId| sel.iter().position(|&x| x == Some(e));
        let (Some(i), Some(j)) = (number(picked[0]), number(picked[1])) else { continue };
        let away = [picked[0], picked[1]].map(|e| {
            let ed = b.edge(e);
            (b.vertex(if ed.v0 == v { ed.v1 } else { ed.v0 }).p - p).normalize()
        });
        out.push(Horn { v: p, n, walls: [b.planar_normal(walls[0]), b.planar_normal(walls[1])], rounds: [i.min(j), i.max(j)], away });
    }
    out
}

/// What lies between the horn torus and the concave edge at one vertex: in the half-plane through the edge, the square
/// `r x r` under the shared face less the ball's quarter disc, turned from one wall to the other.
fn spike(h: &Horn, r: f64, feature: &str) -> Result<Body, String> {
    let x = -h.walls[0];
    let to = -h.walls[1];
    let angle = x.cross(to).dot(h.n).atan2(x.dot(to));
    let o = h.v - h.n * r;
    // (distance from the edge's line, height above the ball's centre)
    let (axis, side, top) = (Vec2::new(0.0, 0.0), Vec2::new(r, r), Vec2::new(0.0, r));
    let segs = vec![
        ProfileSeg::line("top", top, side),
        ProfileSeg::arc("torus", Vec2::new(r, 0.0), side, axis),
        ProfileSeg::line("ax", axis, top),
    ];
    let frame = Frame { o, x, y: h.n, z: x.cross(h.n) };
    let profile = Profile::new(frame, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized();
    ck_topo::make::revolve::revolve(feature, &profile, o, h.n, 0.0, angle)
}

/// The joint's tools stop flush in the plane of a wall, so the second may leave that wall one piece of the two the first
/// cut it into, numbered `~k` where the mitred body has the whole face. A face that is the only one of its name in both
/// bodies takes the mitred body's.
fn keep_region_names(out: &mut Body, got: &Body) {
    let base = |name: &FaceName| {
        let mut n = name.clone();
        n.region = None;
        n
    };
    let only = |body: &Body, n: &FaceName| {
        let mut of_it = body.face_ids().filter(|&f| base(&body.face(f).name) == *n);
        of_it.next().filter(|_| of_it.next().is_none())
    };
    for f in got.face_ids() {
        let name = &got.face(f).name;
        let n = base(name);
        if only(got, &n).is_none() {
            continue;
        }
        if let Some(g) = only(out, &n) {
            out.faces[g.idx()].name = name.clone();
        }
    }
}

/// A feature or regen time limit passed while the horn joint was being built: the mitred rounds are not the answer then.
#[derive(Debug)]
pub struct OutOfTime;

/// `got` (the ordinary, mitred rounds of `edges` at radius `r`, built as a tangent chain when `chain`) with the horn joint at every such vertex of the selection,
/// or `None` to keep `got`: when there is no such vertex, when the budget does not allow the second blend, when the
/// mitres' slivers are too small to tell the two bodies apart, or when the joint does not build to its closed form. The
/// body then holds `(tan(a / 2) - a / 2) (5 / 3 - pi / 2) r^3` more than `got` for each swing of `a`.
pub fn horn_fillet(b: &Body, edges: &[(String, String, Vec3)], r: f64, chain: bool, got: &Body, feature: &str, tol: f64) -> Result<Option<Body>, OutOfTime> {
    let horns = horns(b, edges);
    if horns.is_empty() {
        return Ok(None);
    }
    let out = join_horns(b, edges, &horns, r, chain, got, feature, tol);
    // (every step that a passed limit cuts short declines the joint, and a success would be kept in the regen cache)
    if out.is_none() {
        budget::expired();
        if budget::report().is_some() {
            return Err(OutOfTime);
        }
    }
    Ok(out)
}

/// The joint itself ([`horn_fillet`]): `None` to keep `got`.
#[allow(clippy::too_many_arguments)]
fn join_horns(b: &Body, edges: &[(String, String, Vec3)], horns: &[Horn], r: f64, chain: bool, got: &Body, feature: &str, tol: f64) -> Option<Body> {
    let slivers: Vec<f64> = horns
        .iter()
        .map(|h| {
            let a = h.swing();
            ((0.5 * a).tan() - 0.5 * a) * (5.0 / 3.0 - std::f64::consts::FRAC_PI_2) * r * r * r
        })
        .collect();
    // the first build's cost, read before the second one overwrites it
    let (first_ms, first_work) = (super::dispatch::last_blend_ms(), super::dispatch::last_blend_work());
    if first_work > REPEAT_WORK {
        return None;
    }
    // (not started when little time is left, which depends on the clock; once started it has no time limit of its own, only
    // a work limit and those of the feature, the regen and the blend, and [`horn_fillet`] reports a feature or regen one)
    let left = budget::remaining_ms();
    if left.is_some_and(|l| l < 4.0 * first_ms + 2000.0) {
        return None;
    }
    let _work = WorkScope::start(4 * first_work + 1_000_000);
    // a volume difference this far below the slivers cannot pass for them; it must still be above the integrals' noise
    let close = 0.05 * slivers.iter().cloned().fold(f64::INFINITY, f64::min);
    let v0 = ck_topo::mass::mass_props(got).volume;
    // (the integrals of planes, cylinders and tori err by about 1e-15 of the volume: 6e-8 mm3 on an 800 mm part)
    if !(close > 1e-13 * v0) {
        return None;
    }
    FLUSH.with(|f| *f.borrow_mut() = horns.iter().flat_map(|h| h.away.map(|d| (h.v, d))).collect());
    let spec = Spec::Fillet(r, FilletProfile::Circular);
    // (built as the first one was: a tangent chain stops flush at its joints)
    let flush = if chain { blend_edges_tangent_chain(b, edges, spec, feature, tol) } else { blend_edges(b, edges, spec, feature, tol) };
    FLUSH.with(|f| f.borrow_mut().clear());
    let mut out = flush.ok()?;
    let mut names = vec![];
    for h in horns {
        let mut tool = spike(h, r, feature).ok()?;
        // named by the two rounds it joins, so saved references stay with their corner whatever other corners there are
        let name = FaceName::other(feature, &format!("H{}_{}", h.rounds[0], h.rounds[1]));
        for f in tool.face_ids().collect::<Vec<_>>() {
            tool.faces[f.idx()].name = name.clone();
        }
        out = apply_tool(&out, &tool, Op::Cut, &name, vec![], tol).ok()?.0;
        names.push(name.id());
    }
    let has = |body: &Body, id: &str| body.face_ids().any(|f| body.face_id_str(f) == id);
    keep_region_names(&mut out, got);
    // every face saved references know, and a joint at every vertex
    if !got.face_ids().all(|f| has(&out, &got.face_id_str(f))) || !names.iter().all(|n| has(&out, n)) {
        return None;
    }
    if !ck_topo::check::check(&out, tol).is_empty() {
        return None;
    }
    let more = ck_topo::mass::mass_props(&out).volume - v0;
    ((more - slivers.iter().sum::<f64>()).abs() <= close).then_some(out)
}
