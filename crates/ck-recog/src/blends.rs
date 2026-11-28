//! Blend classifier: which faces of a B-rep are fillets / rounds, with radius, the support faces and whether the blend is
//! convex (material rounded off an outside edge) or concave (material added in an inside corner).
//!
//! A cylinder or torus face is a blend when at least two of its neighbours (across edges that are not seams) join it
//! tangentially along the whole shared edge (the facing normals agree at several points of the edge), those two neighbours
//! are analytic supports (plane, cylinder, cone) that are not blends themselves, and the two tangent normals along the
//! edges turn by an angle between 2 and 175 degrees (a rounded slot end between parallel walls turns 180: not a fillet; it
//! has no sharp edge to restore). A sphere is a vertex blend when it is tangent to at least two faces and every one of
//! them is a plane or a blend of the same radius. Blend faces of one radius and convexity that touch tangentially form one
//! chain. Classical rolling-ball blend recognition (Vida, Martin, Varady 1994; Venkataraman et al. 2001): nothing here is
//! taken from any particular implementation.

use crate::model::*;
use ck_json::{Json, Obj};
use ck_topo::body::{Body, FaceId};
use std::collections::{HashMap, HashSet};

#[derive(Debug, Clone)]
pub struct Chain {
    /// Cylinder / torus faces (the blend proper) and the sphere corner patches.
    pub faces: Vec<FaceId>,
    pub radius: f64,
    pub convex: bool,
    /// The support faces on both sides.
    pub supports: Vec<FaceId>,
    /// Angle (degrees) between the two support normals along the blend: how far the blend turns.
    pub turn_deg: f64,
}

const TAN: f64 = 1e-5;

fn normal_at(m: &Model, f: FaceId, p: ck_geom::Vec3) -> ck_geom::Vec3 {
    let (u, v) = m.b.face(f).surface.closest_param(p);
    m.b.outward_normal(f, u, v)
}

fn radius(k: &Kind) -> Option<(f64, bool)> {
    match *k {
        Kind::Cyl { r, convex, .. } => Some((r, convex)),
        Kind::Torus { minor, convex, .. } => Some((minor, convex)),
        Kind::Sphere { r, convex, .. } => Some((r, convex)),
        _ => None,
    }
}

fn is_support_kind(k: &Kind) -> bool {
    matches!(k, Kind::Plane { .. } | Kind::Cyl { .. } | Kind::Cone { .. })
}

/// Neighbours of `f` joined tangentially along a whole edge: (neighbour, mean normal along the edge).
fn tangent_neighbours(m: &Model, f: FaceId) -> Vec<(FaceId, ck_geom::Vec3)> {
    let mut out: Vec<(FaceId, ck_geom::Vec3)> = vec![];
    for e in m.edges(f) {
        let Some(g) = m.across(e, f) else { continue };
        if g == f {
            continue;
        }
        let ed = m.b.edge(e);
        let mut ok = true;
        let mut nsum = ck_geom::Vec3::ZERO;
        for k in 1..=3 {
            let p = m.curve(e).eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / 4.0);
            let (a, b) = (normal_at(m, f, p), normal_at(m, g, p));
            if a.cross(b).len() > TAN || a.dot(b) < 0.0 {
                ok = false;
                break;
            }
            nsum = nsum + a;
        }
        if ok {
            out.push((g, nsum.try_normalize().unwrap_or(ck_geom::Vec3::Z)));
        }
    }
    out
}

pub fn classify(body: &Body) -> Vec<Chain> {
    let m = Model::new(body);
    let mut tn: HashMap<FaceId, Vec<(FaceId, ck_geom::Vec3)>> = HashMap::new();
    for &f in &m.faces {
        if matches!(m.kind(f), Kind::Cyl { .. } | Kind::Torus { .. } | Kind::Sphere { .. }) {
            tn.insert(f, tangent_neighbours(&m, f));
        }
    }
    // cylinder / torus blends: two tangent neighbours that are supports and are not themselves candidates
    let mut blend: HashMap<FaceId, f64> = HashMap::new();
    let mut turn: HashMap<FaceId, f64> = HashMap::new();
    for &f in &m.faces {
        if !matches!(m.kind(f), Kind::Cyl { .. } | Kind::Torus { .. }) {
            continue;
        }
        let Some((r, _)) = radius(m.kind(f)) else { continue };
        let ts = &tn[&f];
        // the supports: distinct tangent neighbours that are support kinds; a neighbour cylinder of the same radius that is
        // itself tangent to two supports is a chain member, not a support
        let sup: Vec<&(FaceId, ck_geom::Vec3)> = ts.iter().filter(|(g, _)| is_support_kind(m.kind(*g))).collect();
        if sup.len() < 2 {
            continue;
        }
        // the support normals at the two tangent edges: the blend turns by their angle
        let (n1, n2) = (sup[0].1, sup[sup.len() - 1].1);
        let ang = n1.dot(n2).clamp(-1.0, 1.0).acos().to_degrees();
        if !(2.0..=175.0).contains(&ang) || sup[0].0 == sup[sup.len() - 1].0 {
            continue;
        }
        blend.insert(f, r);
        turn.insert(f, ang);
    }
    // a face that is a support of a "blend" while being a blend of the same radius itself (chains of round faces): drop
    // the ones whose "supports" are all blends
    // sphere vertex blends
    let mut vblend: HashMap<FaceId, f64> = HashMap::new();
    for &f in &m.faces {
        let Kind::Sphere { r, .. } = m.kind(f) else { continue };
        let ts = &tn[&f];
        if ts.len() < 2 {
            continue;
        }
        let ok = ts.iter().all(|(g, _)| match m.kind(*g) {
            Kind::Plane { .. } => true,
            _ => blend.get(g).is_some_and(|rb| (rb - r).abs() < 1e-6 * (1.0 + r)),
        });
        if ok {
            vblend.insert(f, *r);
        }
    }
    // chains: blends of one radius and convexity connected tangentially
    let all: Vec<FaceId> = m.faces.iter().copied().filter(|f| blend.contains_key(f) || vblend.contains_key(f)).collect();
    let mut seen: HashSet<FaceId> = HashSet::new();
    let mut chains = vec![];
    for &s in &all {
        if seen.contains(&s) {
            continue;
        }
        let (r, cv) = radius(m.kind(s)).unwrap();
        let mut comp = vec![s];
        seen.insert(s);
        let mut i = 0;
        while i < comp.len() {
            let f = comp[i];
            for (g, _) in &tn[&f] {
                if seen.contains(g) || !(blend.contains_key(g) || vblend.contains_key(g)) {
                    continue;
                }
                let (rg, cg) = radius(m.kind(*g)).unwrap();
                if cg == cv && (rg - r).abs() < 1e-6 * (1.0 + r) {
                    seen.insert(*g);
                    comp.push(*g);
                }
            }
            i += 1;
        }
        let mut supports: Vec<FaceId> = vec![];
        let mut tmax: f64 = 0.0;
        for &f in &comp {
            for (g, _) in &tn[&f] {
                if !comp.contains(g) && is_support_kind(m.kind(*g)) && !blend.contains_key(g) && !supports.contains(g) {
                    supports.push(*g);
                }
            }
            tmax = tmax.max(turn.get(&f).copied().unwrap_or(0.0));
        }
        // a chain of corner spheres alone (no cylinder / torus) is not a blend of its own
        if !comp.iter().any(|f| blend.contains_key(f)) {
            continue;
        }
        chains.push(Chain { faces: comp, radius: r, convex: cv, supports, turn_deg: tmax });
    }
    chains
}

pub fn json(body: &Body) -> Json {
    let chains = classify(body);
    let names = |v: &[FaceId]| Json::Arr(v.iter().map(|&f| Json::Str(body.face_id_str(f))).collect());
    Json::Arr(
        chains
            .iter()
            .map(|c| {
                Obj::new()
                    .put("type", "fillet")
                    .put("convex", c.convex)
                    .put("radius", c.radius)
                    .put("turnDeg", c.turn_deg)
                    .put("faces", names(&c.faces))
                    .put("supports", names(&c.supports))
                    .build()
            })
            .collect(),
    )
}
