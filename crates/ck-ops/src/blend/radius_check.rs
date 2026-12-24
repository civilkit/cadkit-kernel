//! Radius check of a built free-form round, independent of how it was built.
//!
//! A rolling-ball round of radius `r` is the envelope of a ball touching both supports: at every point `p` of the round, with
//! `n` the surface normal there, the ball centre `p +/- r n` is at distance `r` from each support. The check samples the
//! round's faces in the result, takes `n` from the result and measures the distances on the INPUT body's trimmed faces. A
//! support is the whole smooth skin around the faces of the chain's links (all faces reached across tangent edges), not
//! only the faces the builder solved the ball against. It catches a ball solved against too few patches, which still gives
//! a closed valid body with a plausible volume. A wrong radius and a surface not tangent to its support both show up as a
//! wrong distance.
//!
//! A skin reaches faces the ball does not rest on: the far side of a thin wall and the other arm of a U, round a rounded
//! end. The ball may run through those. A point of a skin is one the ball can be resting on only when its normal is within
//! 80 degrees of the link face's normal at a station of the picked edges near the ball ([`stations`]), which leaves out the
//! far side of a wall.
//!
//! Seen from a station, one side of the ball is
//! - wrong, cutting in: a face it can be resting on is nearer than `r`, and the straight line from the ball centre to that
//!   point stays inside the material (convex round) or outside it (concave), which leaves out whatever lies across a slot
//!   or a gap ([`Judge::cut_depth`]);
//! - wrong, floating: nothing of the whole skin is nearer than `r` or at `r` (faces, their edges and, past the end of an
//!   analytic face, that surface carried on: a wall lower than the radius);
//! - right: a face it can be resting on is at `r`, or, with nothing nearer than `r`, anything of the skin is;
//! - not judged otherwise: something is nearer than `r` but the ball can neither be cutting into it nor be found resting
//!   on a face, or the ball has run past the end of a free-form face. So a ball whose centre crossed to the wrong side of
//!   the boundary (one wider than the wall), where nothing counts as cut into, is judged only if it touches.
//!
//! Where picks give several stations near a ball, the nearest one that judges a side of it decides. A farther one overturns
//! a fault only when it judges BOTH sides and finds none: a station across the wall or on the other arm that sees only the
//! cap explains nothing. So a ball that is right only from a farther station, which there cannot judge both sides, is
//! refused; and with picks on both sides of a wall a fault on one side can be explained away by the other. Only the point
//! of a face nearest the centre is looked at, so a face that wraps round both sides of a wall is judged on one of them.
//!
//! The run-out of a round past the end of its picked edges IS judged wherever the supports go on: it is part of the body,
//! and a round off its radius there is as wrong as anywhere else.
//!
//! A build the check cannot judge is not refused, but it is noted ([`take_unchecked`]) and the feature warns. A round
//! judged only in part does NOT warn: the samples listed below as not checked are passed over silently as long as any
//! sample of the round is judged (nearly every single-edge round has a run-out past a blunt end).
//!
//! NOT checked: the run-out of a round past an open end of its chain where some face is not tangent there ([`open_ends`]:
//! an end face, or a neighbouring wall at a kink of a quarter of a degree or more), chamfers, variable-radius, conic, chordal and curvature rounds (other builders, or no constant `r`), the
//! analytic, spline-rim, mixed and full-round builders, corner patches (`V<k>` faces), a chain whose two supports are one
//! smooth skin, the part of a round near an end of its chain whose ball reaches an earlier round (a torus) that end runs
//! onto (the builder carries the round over it on purpose), a chain whose picks do not form the same chain on the input body, faces of the body other than the two
//! supports, and a round face merged into an earlier one.

use super::model::Link;
use super::BlendError;
use crate::boolean::classify::{point_in_face_cached, LoopCache, Where};
use crate::contain::{Containment, Loc};
use ck_geom::surface::Surface;
use ck_geom::Vec3;
use ck_topo::body::{Body, EdgeId, FaceId};

/// Allowed `|distance - r|`, as a fraction of `r`. Measured against an independent rolling ball on parts of this kind,
/// correct rounds are within 0.005 r and wrong ones are off by 0.012 r and more.
const TOL_REL: f64 = 0.01;
/// And never tighter than this (mm): a free-form tool is only that accurate against its surfaces (`FF_TOL`).
const TOL_ABS: f64 = super::freeform::FF_TOL;
/// Two faces are tangent where their normals agree this well (about a quarter of a degree).
const TANGENT: f64 = 1.0 - 1e-5;
/// A face is cut into only where its normal is within 80 degrees of the link face's: at a quarter turn rounding would decide.
const FACING: f64 = 0.17;

thread_local! {
    /// A round was built that the check could not judge (or only too loosely) since [`forget_unchecked`].
    static UNCHECKED: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// Note that a round went unjudged.
pub(super) fn note_unchecked(why: &str) {
    super::diag::dbg(&format!("radius check: not checked, {why}"));
    UNCHECKED.with(|c| c.set(true));
}

/// Forget the note of [`note_unchecked`] (before the build whose note [`take_unchecked`] should report).
pub fn forget_unchecked() {
    UNCHECKED.with(|c| c.set(false));
}

/// Whether a free-form round since [`forget_unchecked`] went unjudged, forgetting it.
pub fn take_unchecked() -> bool {
    UNCHECKED.with(|c| c.replace(false))
}
/// Samples per parameter direction of a face, and the most of them measured per face.
const GRID: usize = 20;
const PER_FACE: usize = 80;
/// And along each of its edges.
const PER_EDGE: usize = 24;
/// Points of each picked edge at which the link faces' normals are read ([`stations`]).
const STATIONS: usize = 48;

/// A point of a picked edge and the outward normals of its link's two faces there.
struct Station {
    p: Vec3,
    n: [Option<Vec3>; 2],
}

fn stations(b: &Body, links: &[Link]) -> Vec<Vec<Station>> {
    links
        .iter()
        .map(|l| {
            let ed = b.edge(l.e);
            (0..=STATIONS)
                .map(|k| {
                    let p = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / STATIONS as f64);
                    Station { p, n: [normal(b, l.f1, p), normal(b, l.f2, p)] }
                })
                .collect()
        })
        .collect()
}

/// The stations near the ball centre `c`, nearest first: where the distance along a picked edge has a local minimum, within
/// `reach` of the nearest one. More than one where the edges run along both sides of a thin wall.
fn near_stations(st: &[Vec<Station>], c: Vec3, reach: f64) -> Vec<(f64, &Station)> {
    let mut out: Vec<(f64, &Station)> = vec![];
    for edge in st {
        let d: Vec<f64> = edge.iter().map(|s| s.p.dist(c)).collect();
        for i in 0..d.len() {
            if (i == 0 || d[i] <= d[i - 1]) && (i + 1 == d.len() || d[i] < d[i + 1]) {
                out.push((d[i], &edge[i]));
            }
        }
    }
    out.sort_by(|x, y| x.0.total_cmp(&y.0));
    if let Some(&(first, _)) = out.first() {
        out.retain(|x| x.0 <= first + reach);
    }
    out
}

/// A stride through `len` items that spreads any number of picks over all of them.
fn stride(len: usize) -> usize {
    let gcd = |mut a: usize, mut b: usize| {
        while b != 0 {
            (a, b) = (b, a % b);
        }
        a
    };
    let mut s = (len * 618 / 1000).max(1);
    while gcd(s, len) != 1 {
        s += 1;
    }
    s
}

fn normal(b: &Body, f: FaceId, p: Vec3) -> Option<Vec3> {
    let sf = &b.face(f).surface;
    let (u, v, _) = sf.closest_point(p);
    b.outward_normal(f, u, v).try_normalize()
}

/// The feature a face or blend name belongs to, without the suffixes the staged builders give their part-selections
/// (`F12_g`, `F12_g0`, `F12_w` are all `F12`).
fn root(feature: &str) -> &str {
    let mut f = feature;
    while let Some((head, tail)) = f.rsplit_once('_') {
        let mut c = tail.chars();
        if !c.next().is_some_and(|x| "abcgprtw".contains(x)) || !c.all(|x| x.is_ascii_digit()) {
            break;
        }
        f = head;
    }
    f
}

/// The faces reached from `seed` across tangent edges that are not in `stop`. Faces this feature made are not walked onto:
/// a builder that works in stages hands the next stage a body with its earlier rounds, tangent to the walls and no support
/// of the round being judged.
fn skin(b: &Body, seed: &[FaceId], stop: &[EdgeId], own: &str) -> Vec<FaceId> {
    let mut out: Vec<FaceId> = seed.to_vec();
    out.dedup();
    let mut i = 0;
    while i < out.len() {
        let f = out[i];
        i += 1;
        for e in b.face_edges(f) {
            if stop.contains(&e) {
                continue;
            }
            for g in b.edge_faces(e) {
                if out.contains(&g) || root(&b.face(g).name.feature) == own {
                    continue;
                }
                let m = b.edge_mid(e);
                if let (Some(n1), Some(n2)) = (normal(b, f, m), normal(b, g, m)) {
                    if n1.dot(n2) > TANGENT {
                        out.push(g);
                    }
                }
            }
        }
    }
    out
}

/// An open end of the chain: its vertex, the direction out of the chain there, and whether it is blunt: some face there is
/// tangent to neither face of the end edge (an end face, or a neighbouring wall at a kink). Nothing continues the supports
/// past a blunt end, and where the builder carries the round on is its way of ending it, so it is not judged there.
struct End {
    p: Vec3,
    out: Vec3,
    blunt: bool,
}

fn open_ends(b: &Body, picked: &[EdgeId], own: &str) -> Vec<End> {
    let mut ends = vec![];
    for &e in picked {
        let ed = b.edge(e);
        for (v, t, sign) in [(ed.v0, ed.t0, -1.0), (ed.v1, ed.t1, 1.0)] {
            if picked.iter().flat_map(|&x| [b.edge(x).v0, b.edge(x).v1]).filter(|&w| w == v).count() != 1 {
                continue;
            }
            let p = b.vertex(v).p;
            let own_normals: Vec<Vec3> = b.edge_faces(e).iter().filter_map(|&f| normal(b, f, p)).collect();
            let blunt = b.face_ids().any(|f| {
                root(&b.face(f).name.feature) != own
                    && b.face_edges(f).iter().any(|&x| b.edge(x).v0 == v || b.edge(x).v1 == v)
                    && normal(b, f, p).is_some_and(|n| own_normals.iter().all(|m| m.dot(n) <= TANGENT))
            });
            if let Some(out) = ed.curve.tangent(t).try_normalize() {
                ends.push(End { p, out: out * sign, blunt });
            }
        }
    }
    ends
}

/// The point of the picked edges nearest `c`.
fn nearest_on(b: &Body, picked: &[EdgeId], c: Vec3) -> Option<Vec3> {
    picked
        .iter()
        .map(|&e| {
            let ed = b.edge(e);
            let (t, d) = crate::boolean::imprint::dist_in_range(&ed.curve, (ed.t0, ed.t1), c);
            (d, ed.curve.eval(t))
        })
        .min_by(|x, y| x.0.total_cmp(&y.0))
        .map(|x| x.1)
}

/// Whether the point of the picked edges nearest the ball centre `c` is a blunt end and `c` lies beyond it.
fn past_an_end(b: &Body, picked: &[EdgeId], ends: &[End], c: Vec3) -> bool {
    let Some(q) = nearest_on(b, picked, c) else { return false };
    ends.iter().any(|e| e.blunt && q.dist(e.p) <= 1e-6 * (1.0 + e.p.len()) && (c - e.p).dot(e.out) > 1e-6 * (1.0 + e.p.len()))
}

/// The nearest point of the trimmed faces `fs` (only those whose box is within `reach`) to `c`.
struct Near {
    d: f64,
    /// whether it is the foot of a normal inside the face
    square: bool,
    face: FaceId,
    p: Vec3,
}

fn skin_distance(b: &Body, fs: &[(FaceId, crate::bvh::Aabb)], c: Vec3, reach: f64, loops: &mut LoopCache) -> Option<Near> {
    let mut best: Option<Near> = None;
    for (f, bx) in fs {
        if !bx.padded(reach).contains(c) {
            continue;
        }
        let sf = &b.face(*f).surface;
        let (u, v, pt) = sf.closest_point(c);
        let d = pt.dist(c);
        if best.as_ref().is_some_and(|x| d >= x.d) {
            continue;
        }
        if point_in_face_cached(b, *f, pt, 1e-6 * (1.0 + pt.len()), loops) != Where::Out {
            let square = match ((c - pt).try_normalize(), b.outward_normal(*f, u, v).try_normalize()) {
                (Some(x), Some(n)) => x.cross(n).len() < 1e-2,
                _ => false,
            };
            best = Some(Near { d, square, face: *f, p: pt });
        } else {
            for e in b.face_edges(*f) {
                let ed = b.edge(e);
                let (t, d) = crate::boolean::imprint::dist_in_range(&ed.curve, (ed.t0, ed.t1), c);
                if best.as_ref().is_none_or(|x| d < x.d) {
                    best = Some(Near { d, square: false, face: *f, p: ed.curve.eval(t) });
                }
            }
        }
    }
    best
}

/// The input body as the ball sees it.
struct Judge<'a> {
    body: &'a Body,
    solid: std::cell::OnceCell<Containment<'a>>,
    r: f64,
    tol: f64,
    /// a convex round rolls inside the material, a concave one outside
    convex: bool,
    loops: LoopCache,
}

impl Judge<'_> {
    /// Whether the straight line from the ball centre `c` to the boundary point `x` stays on the ball's side of the boundary.
    fn sees(&self, c: Vec3, x: Vec3) -> bool {
        let solid = self.solid.get_or_init(|| Containment::new(self.body, 1e-6));
        let side = if self.convex { Loc::In } else { Loc::Out };
        let len = x.dist(c);
        let Some(d) = (x - c).try_normalize() else { return false };
        solid.classify_point(c, 1e-6) == side && solid.ray_hits(c, d, len, 1e-6).iter().all(|h| h.t >= len - (1e-4 * self.r).max(1e-5))
    }

    /// How deep the ball at `c` cuts into the faces `fs` it can be resting on (`facing`: the link face's normal there):
    /// `None` when it cuts into none of them.
    fn cut_depth(&mut self, fs: &[(FaceId, crate::bvh::Aabb)], c: Vec3, facing: Vec3) -> Option<f64> {
        let mut worst: Option<f64> = None;
        for x in fs {
            let Some(n) = skin_distance(self.body, std::slice::from_ref(x), c, 1.5 * self.r, &mut self.loops) else { continue };
            let depth = self.r - n.d;
            if depth > self.tol
                && worst.is_none_or(|w| depth > w)
                && normal(self.body, n.face, n.p).is_some_and(|m| m.dot(facing) > FACING)
                && self.sees(c, n.p)
            {
                worst = Some(depth);
            }
        }
        worst
    }

    /// How far off radius `r` the ball centre `c` is from the side `fs`; `None`: not judged, or this station does not explain
    /// the ball. The ball must not cut into a face it can be resting on, and must touch the support: a face, an edge of it (a
    /// ball rolling over a cliff), or, where it is past the end of the analytic face nearest there (a wall lower than the
    /// radius), that surface carried on. A free-form face that ends cannot be carried on, so a ball past the end of one is not
    /// judged.
    fn side_error(&mut self, fs: &[(FaceId, crate::bvh::Aabb)], c: Vec3, facing: Option<Vec3>) -> Option<f64> {
        let (r, tol) = (self.r, self.tol);
        let near = skin_distance(self.body, fs, c, 1.5 * r, &mut self.loops)?;
        let e = (near.d - r).abs();
        if near.d < r - tol {
            // something is nearer than the radius: a fault if the ball can be resting on it, else the touch is looked for
            // among the faces that can
            if let Some(depth) = facing.and_then(|m| self.cut_depth(fs, c, m)) {
                return Some(depth);
            }
            let touches = fs.iter().any(|x| {
                skin_distance(self.body, std::slice::from_ref(x), c, 1.5 * r, &mut self.loops)
                    .is_some_and(|n| (n.d - r).abs() <= tol && facing.is_some_and(|m| normal(self.body, n.face, n.p).is_some_and(|k| k.dot(m) > FACING)))
            });
            return touches.then_some(0.0);
        }
        if e <= tol || near.square {
            return Some(e);
        }
        let b = self.body;
        let analytic = |f: FaceId| matches!(b.face(f).surface, Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } | Surface::Torus { .. });
        if !analytic(near.face) {
            return None;
        }
        // only the face that is nearest there (and any that share that nearest point) carries on: a flat side's plane also
        // passes a ball that has run on beyond the wall's rounded end, where the wall is the cylinder
        let mut best: Option<f64> = None;
        for x in fs {
            if analytic(x.0) && skin_distance(b, std::slice::from_ref(x), c, 1.5 * r, &mut self.loops).is_some_and(|n| n.d <= near.d + 1e-7 * r) {
                let (_, _, pt) = b.face(x.0).surface.closest_point(c);
                let e = (pt.dist(c) - r).abs();
                best = Some(best.map_or(e, |b| b.min(e)));
            }
        }
        best
    }
}

/// Refuse (`blendRadiusMismatch`) when the faces `name` / `name~..` of `out` are not at distance `r` from both supports of
/// the chain `links` of `input`. See the module notes.
pub(super) fn check(input: &Body, out: &Body, links: &[Link], r: f64, name: &str) -> Result<(), BlendError> {
    if super::validity::free_form_bypassed() {
        return Ok(());
    }
    // (outside the time and work budgets: a round that built in time must not be refused for the time it took to look at it)
    ck_core::budget::unbilled(|| judge(input, out, links, r, name))
}

fn judge(input: &Body, out: &Body, links: &[Link], r: f64, name: &str) -> Result<(), BlendError> {
    #[cfg(not(target_arch = "wasm32"))]
    let started = std::time::Instant::now();
    let picked: Vec<EdgeId> = links.iter().map(|l| l.e).collect();
    let own = root(name.split('.').next().unwrap_or(name));
    // (one cache for both bodies: it is keyed by body)
    let mut loops = LoopCache::default();
    let s1 = skin(input, &links.iter().map(|l| l.f1).collect::<Vec<_>>(), &picked, own);
    let s2 = skin(input, &links.iter().map(|l| l.f2).collect::<Vec<_>>(), &picked, own);
    // (two supports that are one smooth skin, as after earlier rounds: each side is then the links' own faces, which can
    // still show the ball cutting into them or missing them)
    let (s1, s2) = if s1.iter().any(|f| s2.contains(f)) {
        let (a, b): (Vec<FaceId>, Vec<FaceId>) = (links.iter().map(|l| l.f1).collect(), links.iter().map(|l| l.f2).collect());
        if a.iter().any(|f| b.contains(f)) {
            note_unchecked("one face on both sides");
            return Ok(());
        }
        (a, b)
    } else {
        (s1, s2)
    };
    // earlier rounds (tori) that an open end of the chain runs onto: there the builder carries the round on past its supports
    // and cuts it off by the earlier round, on purpose, so the ball overlaps that round
    let mut at_end: Vec<(FaceId, Vec3)> = vec![];
    for &e in &picked {
        for v in [input.edge(e).v0, input.edge(e).v1] {
            if picked.iter().flat_map(|&x| [input.edge(x).v0, input.edge(x).v1]).filter(|&w| w == v).count() != 1 {
                continue;
            }
            for f in input.face_ids() {
                if matches!(input.face(f).surface, Surface::Torus { .. })
                    && !at_end.iter().any(|x| x.0 == f && x.1 == input.vertex(v).p)
                    && links.iter().all(|l| l.f1 != f && l.f2 != f)
                    && input.face_edges(f).iter().any(|&x| input.edge(x).v0 == v || input.edge(x).v1 == v)
                {
                    at_end.push((f, input.vertex(v).p));
                }
            }
        }
    }
    let boxed = |s: Vec<FaceId>| s.into_iter().map(|f| (f, crate::bvh::face_box(input, f))).collect::<Vec<_>>();
    let skins = [boxed(s1), boxed(s2)];
    let at_end: Vec<((FaceId, crate::bvh::Aabb), Vec3)> = at_end.into_iter().map(|(f, v)| ((f, crate::bvh::face_box(input, f)), v)).collect();
    let tol = (TOL_REL * r).max(TOL_ABS);
    if TOL_ABS > TOL_REL * r {
        note_unchecked("the radius is too small to hold the round to 1 % of it");
    }
    let ends = open_ends(input, &picked, own);
    let st = stations(input, links);
    let Some(convex) = links.first().and_then(|l| super::validity::edge_info(input, l.e)).map(|x| x.convex) else {
        note_unchecked("no convexity for the edge");
        return Ok(());
    };
    let mut at = Judge { body: input, solid: Default::default(), r, tol, convex, loops: LoopCache::default() };
    let prefix = format!("{name}~");
    let (mut samples, mut judged, mut seen) = (0usize, 0usize, 0.0f64);
    let mut wrong: Option<(f64, Vec3, bool)> = None;
    'faces: for f in out.face_ids() {
        let id = out.face(f).name.id();
        if id != name && !id.starts_with(&prefix) {
            continue;
        }
        let sf = &out.face(f).surface;
        let ((u0, u1), (v0, v1)) = sf.domain();
        if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite()) {
            continue;
        }
        let mut pts: Vec<(f64, f64, Vec3)> = vec![];
        for i in 0..GRID {
            for j in 0..GRID {
                let u = u0 + (u1 - u0) * (i as f64 + 0.5) / GRID as f64;
                let v = v0 + (v1 - v0) * (j as f64 + 0.5) / GRID as f64;
                let p = sf.eval(u, v);
                if point_in_face_cached(out, f, p, 1e-6 * (1.0 + p.len()), &mut loops) == Where::In {
                    pts.push((u, v, p));
                }
            }
        }
        // (spread over both directions: an even step through the rows would keep a few columns only)
        let (len, s) = (pts.len(), stride(pts.len()));
        let mut pts: Vec<(f64, f64, Vec3)> = (0..len.min(PER_FACE)).map(|k| pts[k * s % len]).collect();
        // the face's edges too: a run-out is worst at its tip, a small part of the face
        for e in out.face_edges(f) {
            let ed = out.edge(e);
            for k in 0..=PER_EDGE {
                let p = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / PER_EDGE as f64);
                let (u, v, q) = sf.closest_point(p);
                pts.push((u, v, q));
            }
        }
        for &(u, v, p) in &pts {
            let Some(n) = out.outward_normal(f, u, v).try_normalize() else { continue };
            samples += 1;
            // the ball is outside the material of a concave round, inside that of a convex one
            let c = if convex { p - n * r } else { p + n * r };
            if past_an_end(input, &picked, &ends, c) {
                continue;
            }
            // the nearest station that judges a side decides, unless a farther one judges both and finds no fault:
            // (sides judged, fault, largest error)
            let mut best: Option<(usize, f64, f64)> = None;
            // (4 r: at a sharp edge the centre is several radii from it)
            for (_, station) in near_stations(&st, c, 4.0 * r) {
                let (mut n, mut bad, mut top) = (0, 0.0f64, 0.0f64);
                for (side, facing) in skins.iter().zip(station.n) {
                    if let Some(e) = at.side_error(side, c, facing) {
                        n += 1;
                        top = top.max(e);
                        if e > tol {
                            bad = bad.max(e);
                        }
                    }
                }
                if n > 0 && (best.is_none() || (n == 2 && bad == 0.0)) {
                    best = Some((n, bad, top));
                }
                if best.is_some_and(|x| x.1 == 0.0) {
                    break;
                }
            }
            let Some((n, bad, top)) = best else { continue };
            judged += n;
            if bad == 0.0 {
                seen = seen.max(top);
                continue;
            }
            let q = nearest_on(input, &picked, c);
            let near_end = |v: Vec3, within: f64| q.is_some_and(|q| q.dist(v) <= within);
            if at_end.iter().any(|(face, v)| near_end(*v, 2.0 * r) && skin_distance(input, std::slice::from_ref(face), c, 1.5 * r, &mut loops).is_some_and(|n| n.d < r + tol)) {
                continue;
            }
            // the first wrong sample settles it
            seen = seen.max(top);
            wrong = Some((bad, p, ends.iter().any(|e| !e.blunt && near_end(e.p, r))));
            break 'faces;
        }
    }
    #[cfg(not(target_arch = "wasm32"))]
    super::diag::dbg(&format!("radius check {name}: r={r} samples={samples} wrong={} worst={seen:.5} in {:.3}s", u8::from(wrong.is_some()), started.elapsed().as_secs_f64()));
    #[cfg(target_arch = "wasm32")]
    let _ = (samples, seen);
    let Some((worst, worst_at, at_open_end)) = wrong else {
        // (no blend face of the chain in the result, as where it merged into an earlier one, or nothing on it to judge)
        if judged == 0 {
            note_unchecked("no sample of the round was judged");
        }
        return Ok(());
    };
    // where the edges go on smoothly past an end of the picks, a smaller radius may never do: the whole run is the remedy
    let (place, hint) = if at_open_end {
        (" at the end of the picked edges", "the round runs on past the end of the picked edges: try selecting the whole tangent chain, or another radius")
    } else {
        ("", "the ball reaches faces the round could not be built against: try a smaller radius")
    };
    Err(BlendError {
        code: "blendRadiusMismatch".into(),
        detail: Some(format!(
            "{name}: the built round is not the round of radius {r} on its faces{place}: it is {worst:.4} off at ({:.3}, {:.3}, {:.3})",
            worst_at.x, worst_at.y, worst_at.z
        )),
        params: vec![("hint".into(), hint.into())],
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::tests::box_body;

    #[test]
    fn staged_part_selections_are_the_same_feature() {
        for f in ["F12", "F12_g", "F12_g0", "F12_w", "F12_t1", "F12_g_c"] {
            assert_eq!(root(f), "F12", "{f}");
        }
        assert_eq!(root("F12_x"), "F12_x");
    }

    #[test]
    fn only_a_build_that_came_apart_without_a_reason_gives_way_to_a_radius_refusal() {
        for d in ["check: [OpenEdge]", "select: Ambiguous", "no blend face in result", "sanity at tol 1e-6: volume"] {
            assert!(BlendError::detail("blendFailed", d).is_generic_failure(), "{d}");
        }
        assert!(!BlendError::detail("blendFailed", "the blend did not finish within 40 s").is_generic_failure());
        assert!(!BlendError::detail("blendOverflow", "check: x").is_generic_failure());
        let hinted = BlendError { params: vec![("hint".into(), "h".into())], ..BlendError::detail("blendFailed", "check: x") };
        assert!(!hinted.is_generic_failure());
    }

    #[test]
    fn a_neighbour_at_a_kink_is_not_tangent() {
        // a quarter of a degree is the line
        assert!(1.0f64.to_radians().cos() < TANGENT && 0.1f64.to_radians().cos() > TANGENT);
    }

    #[test]
    fn the_picks_of_a_face_grid_reach_every_column() {
        for len in [400, 397, 240, 81] {
            let s = stride(len);
            let cols: std::collections::BTreeSet<usize> = (0..PER_FACE).map(|k| k * s % len % GRID).collect();
            assert_eq!(cols.len(), GRID, "len {len}");
        }
    }

    #[test]
    fn a_tiny_radius_is_noted_as_unchecked() {
        forget_unchecked();
        let b = box_body("F2", 0.0, 0.0, 40.0, 20.0, 0.0, 10.0);
        let at = Vec3::new(20., 10., 0.);
        let out = super::super::freeform::fillet_freeform(&b, &[("F2.C1".into(), "F2.S.e1".into(), at)], 0.05, "F3", 1e-6).unwrap();
        assert!(take_unchecked(), "0.05 mm: the floor of {TOL_ABS} is more than 1 %");
        drop(out);
    }

    /// A true round passes at its own radius and is refused at another: the check reads only the two bodies and the radius.
    #[test]
    fn a_round_checked_against_another_radius_is_refused() {
        let b = box_body("F2", 0.0, 0.0, 40.0, 20.0, 0.0, 10.0);
        let at = Vec3::new(20., 10., 0.);
        let out = super::super::freeform::fillet_freeform(&b, &[("F2.C1".into(), "F2.S.e1".into(), at)], 2.0, "F3", 1e-6).unwrap();
        let e = super::super::build::find_edge(&b, "F2.C1", "F2.S.e1", at).unwrap();
        let fs = b.edge_faces(e);
        let links = [Link { e, fwd: true, f1: fs[0], f2: fs[1] }];
        assert_eq!(check(&b, &out, &links, 2.0, "F3.B0"), Ok(()));
        for r in [1.8, 2.2] {
            assert_eq!(check(&b, &out, &links, r, "F3.B0").map_err(|e| e.code), Err("blendRadiusMismatch".to_string()), "r {r}");
        }
    }
}
