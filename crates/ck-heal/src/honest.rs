//! Import honesty: what became of each part of an imported file. A part whose faces do not make a valid solid is not
//! kept as one: it becomes a surface body of the faces that were read, and the reasons say why (validator findings
//! in plain words, faces the reader left out). A part with no face at all is refused. Never a mesh, never a silently
//! half-built solid.

use ck_check::Issue;
use ck_geom::surface::Surface;
use ck_topo::body::{Body, EdgeId, FaceId, LumpId, VertexId};
use std::collections::HashMap;
use std::f64::consts::PI;

/// What became of a part.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// A valid closed solid: it joins the solid body.
    Solid,
    /// Faces came in but do not make a valid solid: a surface body of those faces.
    Surface,
    /// Nothing came in.
    Refused,
}

impl Outcome {
    pub fn as_str(self) -> &'static str {
        match self {
            Outcome::Solid => "solid",
            Outcome::Surface => "surface",
            Outcome::Refused => "refused",
        }
    }
}

/// Why a part is not a solid: a stable code, the faces (or edges) concerned and a plain-words message.
#[derive(Debug, Clone, PartialEq)]
pub struct Reason {
    pub code: String,
    pub faces: Vec<String>,
    pub message: String,
}

/// A part as the reader gives it: its faces in the imported body, how many the file gives it and the faces the reader
/// left out (as reasons).
#[derive(Debug, Clone)]
pub struct PartIn {
    pub label: String,
    pub faces: Vec<FaceId>,
    pub faces_total: usize,
    pub reasons: Vec<Reason>,
}

#[derive(Debug, Clone)]
pub struct Part {
    pub label: String,
    pub outcome: Outcome,
    /// Faces that came in.
    pub faces: usize,
    /// Faces the file gives the part.
    pub faces_total: usize,
    pub reasons: Vec<Reason>,
}

#[derive(Debug, Clone)]
pub struct Sorted {
    /// The valid solids (the input body unchanged when every part is a solid).
    pub solid: Body,
    /// One surface body per part that is not a solid: (index into `parts`, body).
    pub surfaces: Vec<(usize, Body)>,
    pub parts: Vec<Part>,
}

/// The reason code of a part the file gives as surfaces: informative only (see [`sort`]).
pub const SURFACE_MODEL: &str = "surfaceModel";

/// At most this many entities are named per reason (the count is in the message).
const MAX_NAMED: usize = 20;

/// Plain words for a validator finding seen `n` times.
pub fn plain(code: &str, n: usize) -> String {
    let s = |one: &str, many: &str| if n == 1 { one.to_string() } else { many.replace("{n}", &n.to_string()) };
    match code {
        "SHELL_OPEN" => s("the faces do not close up: an edge belongs to one face only", "the faces do not close up: {n} edges belong to one face only"),
        "SHELL_NONMANIFOLD" => s("an edge is shared by more than two faces", "{n} edges are shared by more than two faces"),
        "SHELL_ORIENTATION" => s("two neighbouring faces face opposite ways", "{n} pairs of neighbouring faces face opposite ways"),
        "SHELL_DISCONNECTED" => "the faces fall apart into pieces that do not touch".into(),
        "SHELL_EMPTY" => "a shell has no faces".into(),
        "VOLUME_NONPOSITIVE" => "the faces enclose no volume (open, or turned inside out)".into(),
        "EULER" => "the faces, edges and vertices do not count up to a closed solid".into(),
        "SOLID_MULTIPLE_OUTERS" => "the solid has more than one outer shell".into(),
        "EDGE_OFF_SURFACE" => s("an edge lies off its faces by more than the tolerance", "{n} edges lie off their faces by more than the tolerance"),
        "VERTEX_OFF_CURVE" => s("a vertex lies off its edge by more than the tolerance", "{n} vertices lie off their edges by more than the tolerance"),
        "EDGE_TOLERANCE_EXCEEDED" | "VERTEX_TOLERANCE_EXCEEDED" => s("an edge or vertex needs a tolerance above the limit", "{n} edges or vertices need a tolerance above the limit"),
        "EDGE_DEGENERATE" => s("an edge has no length", "{n} edges have no length"),
        "EDGE_RANGE" => s("an edge's range does not match its curve", "{n} edges' ranges do not match their curves"),
        "EDGE_UNUSED" => s("an edge belongs to no face", "{n} edges belong to no face"),
        "LOOP_OPEN" => s("a face boundary does not close", "{n} face boundaries do not close"),
        "LOOP_EMPTY" | "FACE_NO_LOOP" => s("a face has no boundary", "{n} faces have no boundary"),
        "LOOP_CROSS" | "LOOP_SELF_INTERSECT" => s("a face boundary crosses itself or another", "{n} face boundaries cross"),
        _ => format!("the validator found {n} problem(s) ({code})"),
    }
}

/// Validator findings as reasons: one per code, in plain words, naming the entities.
pub fn reasons_of(issues: &[Issue]) -> Vec<Reason> {
    let mut by: Vec<(&'static str, Vec<String>)> = vec![];
    for i in issues {
        match by.iter_mut().find(|(c, _)| *c == i.code) {
            Some((_, v)) => v.push(i.entity.clone()),
            None => by.push((i.code, vec![i.entity.clone()])),
        }
    }
    by.into_iter()
        .map(|(code, mut ents)| {
            let n = ents.len();
            ents.sort();
            ents.dedup();
            ents.truncate(MAX_NAMED);
            Reason { code: code.to_string(), faces: ents, message: plain(code, n) }
        })
        .collect()
}

/// How far (of the total area) a face's own signed area may run against its sense before its volume is not to be trusted.
/// The quadrature of a sound body is far inside this.
const AGAINST_TOL: f64 = 2e-3;
/// How far (of the total area) the outward area vectors may be from adding up to nothing. Wider than [`AGAINST_TOL`]: a
/// fitted boundary next to a degenerate side of a surface misses by some thousandths while the volume is good to the same.
const GAP_TOL: f64 = 5e-3;

/// A whole sphere or torus on its own: nothing is trimmed, so there is no region to have taken wrongly. A file that gives
/// its sense the other way round (inward normals) still gives the right volume.
fn whole_surface(s: &Surface, area: f64) -> bool {
    let full = match s {
        Surface::Sphere { r, .. } => 4.0 * PI * r * r,
        Surface::Torus { major, minor, .. } if major > minor => 4.0 * PI * PI * major * minor,
        _ => return false,
    };
    (area.abs() - full).abs() <= 1e-6 * full
}

/// A check of a closed set of faces that does not go through the validator: what the volume integral reads of the faces
/// must itself be closed. Every face's region, taken from its bounds in the parameter plane, has to lie on the side its
/// sense gives (a face that took the complement of its region, the rest of a ball, has a signed area of the wrong sign),
/// and the area vectors of all faces have to add up to nothing (or the volume depends on where it is measured from).
/// `Some` is the reason, naming the faces whose region runs against their sense.
///
/// The tolerances are fractions of the part's area, so an error smaller than that is not seen: a few per cent of the
/// volume of a part of 0.1 mm3 can pass.
pub fn volume_unverified(b: &Body) -> Option<Reason> {
    unverified(b, &area_vectors(b, ck_topo::mass::face_area_vector_coarse))
}

/// The area vector and signed area of one face, `[x, y, z, area]`.
type FaceVector = (FaceId, [f64; 4]);

fn area_vectors(b: &Body, area_vector: fn(&Body, FaceId) -> [f64; 4]) -> Vec<FaceVector> {
    b.face_ids().map(|f| (f, area_vector(b, f))).collect()
}

/// [`volume_unverified`] with the coarse integrals of `b`'s faces already taken (the integral does not read a face's
/// sense, and it is the dear part of the check on a large spline part: taken once).
fn unverified(b: &Body, coarse: &[FaceVector]) -> Option<Reason> {
    // The coarse integral costs a part of the full one on spline faces. It may only accept, and only with half the
    // margin to spare; whatever it does not accept is judged by the full integral.
    closure_fault(b, coarse, 0.5)?;
    closure_fault(b, &area_vectors(b, ck_topo::mass::face_area_vector), 1.0)
}

fn closure_fault(b: &Body, vectors: &[FaceVector], margin: f64) -> Option<Reason> {
    let mut sum = [0.0; 3];
    let mut total = 0.0;
    let mut areas = vec![];
    for &(f, v) in vectors {
        for k in 0..3 {
            sum[k] += v[k];
        }
        total += v[3].abs();
        areas.push((f, if b.face(f).sense { v[3] } else { -v[3] }));
    }
    if matches!(areas[..], [(f, a)] if whole_surface(&b.face(f).surface, a)) {
        return None;
    }
    let against: Vec<String> = areas.iter().filter(|a| a.1 < -margin * AGAINST_TOL * total).map(|a| b.face(a.0).name.id()).take(MAX_NAMED).collect();
    let gap = (sum[0] * sum[0] + sum[1] * sum[1] + sum[2] * sum[2]).sqrt();
    if against.is_empty() && gap <= margin * GAP_TOL * total && total.is_finite() {
        return None;
    }
    Some(Reason { code: "volumeUnverified".into(), faces: against, message: "the volume of this part cannot be trusted (its faces do not enclose it consistently), so it came in as surfaces".into() })
}

/// Whether a B-spline surface's two ends meet within `cap` in either direction: then the face's bounds have a complement
/// on it, seam edge or not. (`ck_geom::pcurve::closed_periods` asks for 1e-7, which a fitted surface can miss.)
fn closes_within(s: &ck_geom::nurbs::bsurf::BSplineSurface, cap: f64) -> bool {
    let ((u0, u1), (v0, v1)) = s.domain();
    let at = |a: f64, z: f64, k: usize| a + (z - a) * k as f64 / 8.0;
    (0..=8).all(|k| s.eval(u0, at(v0, v1, k)).dist(s.eval(u1, at(v0, v1, k))) <= cap) || (0..=8).all(|k| s.eval(at(u0, u1, k), v0).dist(s.eval(at(u0, u1, k), v1)) <= cap)
}

/// Whether every loop of `f` comes back to where it started in the surface's parameters (a loop that runs once round a
/// closed direction does not).
fn loops_close_in_uv(b: &Body, f: FaceId, s: &ck_geom::nurbs::bsurf::BSplineSurface) -> bool {
    let ((u0, u1), (v0, v1)) = s.domain();
    b.face(f).loops.iter().all(|&l| {
        let mut ends = vec![];
        for &c in &b.lp(l).coedges {
            let (ta, tb) = b.coedge_params(c);
            let start = b.coedge_uv(c, ta, None);
            ends.push((start, b.coedge_uv(c, tb, Some(start))));
        }
        (0..ends.len()).all(|i| {
            let d = ends[(i + 1) % ends.len()].0 - ends[i].1;
            d.x.abs() <= 0.01 * (u1 - u0) && d.y.abs() <= 0.01 * (v1 - v0)
        })
    })
}

/// Faces of a closed, valid body whose sense flag contradicts their own bounds where that can only be a wrong flag: the
/// surface is a B-spline patch whose ends do not meet within `cap` and every loop closes in its parameters, so no other
/// region has the same bounds (on a sphere or torus, or a surface that closes on itself, the complement does, and the
/// face stays in doubt). The bounds agree with the neighbours' (the validator's orientation check) and give the volume;
/// the flag alone turns the face's triangles and normals inwards. `Some` only when turning those flags over leaves
/// nothing for the closure check to find, by the coarse integral with half its margin to spare and by the full one.
fn turned_flags(b: &Body, coarse: &[FaceVector], cap: f64) -> Option<Vec<FaceId>> {
    let total: f64 = coarse.iter().map(|a| a.1[3].abs()).sum();
    let wrong: Vec<FaceId> = coarse.iter().filter(|&&(f, v)| (if b.face(f).sense { v[3] } else { -v[3] }) < -AGAINST_TOL * total).map(|a| a.0).collect();
    let open_patch = |f: &FaceId| match &b.face(*f).surface {
        surf @ Surface::BSpline(s) => surf.periods() == (None, None) && !closes_within(s, cap) && loops_close_in_uv(b, *f, s),
        _ => false,
    };
    if wrong.is_empty() || !wrong.iter().all(open_patch) {
        return None;
    }
    let mut t = b.clone();
    for f in &wrong {
        t.faces[f.idx()].sense = !t.faces[f.idx()].sense;
    }
    let sound = closure_fault(&t, coarse, 0.5).is_none() && closure_fault(&t, &area_vectors(&t, ck_topo::mass::face_area_vector), 1.0).is_none();
    sound.then_some(wrong)
}

/// A new body made of `faces` of `body` (only the entities they use are copied; lumps rebuilt from connectivity).
pub fn extract_faces(body: &Body, faces: &[FaceId]) -> Body {
    let mut b = Body::new();
    let l = b.add_lump();
    let sh = b.add_shell(l);
    let mut vmap: HashMap<VertexId, VertexId> = HashMap::new();
    let mut emap: HashMap<EdgeId, EdgeId> = HashMap::new();
    for &f in faces {
        let fc = body.face(f);
        if !fc.alive {
            continue;
        }
        let nf = b.add_face(sh, fc.surface.clone(), fc.sense, fc.name.clone());
        b.faces[nf.idx()].absorbed = fc.absorbed.clone();
        for &lp in &fc.loops {
            let nl = b.add_loop(nf);
            for &c in &body.lp(lp).coedges {
                let co = body.coedge(c);
                let ne = match emap.get(&co.edge) {
                    Some(&e) => e,
                    None => {
                        let e = body.edge(co.edge);
                        let mut v = |x: VertexId, b: &mut Body| {
                            *vmap.entry(x).or_insert_with(|| {
                                let nv = b.add_vertex(body.vertex(x).p);
                                b.vertices[nv.idx()].tol = body.vertex(x).tol;
                                nv
                            })
                        };
                        let (v0, v1) = (v(e.v0, &mut b), v(e.v1, &mut b));
                        let ne = b.add_edge(e.curve.clone(), e.t0, e.t1, v0, v1);
                        b.edges[ne.idx()].tol = e.tol;
                        emap.insert(co.edge, ne);
                        ne
                    }
                };
                b.add_coedge(nl, ne, co.rev, co.pcurve.clone());
            }
        }
    }
    if b.num_faces() > 0 {
        ck_topo::region::rebuild_lumps(&mut b);
    }
    b
}

/// A copy of `body` holding only lump `keep`.
pub fn extract_lump(body: &Body, keep: LumpId) -> Body {
    extract_faces(body, &ck_topo::mass::lump_faces(body, keep))
}

/// Sort the parts of an imported `body`: each part's faces are checked on their own (strict tolerance 1e-6, edge /
/// vertex tolerance cap `cap`, as the heal pass judges); a part with no finding and no face left out is a solid, any
/// other part with faces a surface body, a part with no face refused.
pub fn sort(body: &Body, parts: &[PartIn], cap: f64) -> Sorted {
    sort_caps(body, parts, &vec![cap; parts.len()])
}

/// [`sort`] with a cap of its own for each part (`caps[k]` for `parts[k]`).
pub fn sort_caps(body: &Body, parts: &[PartIn], caps: &[f64]) -> Sorted {
    let mut out = Sorted { solid: Body::new(), surfaces: vec![], parts: vec![] };
    let mut solids: Vec<Body> = vec![];
    // faces of `body` whose sense flag was turned over (see `turned_flags`)
    let mut turned: Vec<FaceId> = vec![];
    for (k, p) in parts.iter().enumerate() {
        let alive: Vec<FaceId> = p.faces.iter().copied().filter(|f| f.idx() < body.faces.len() && body.face(*f).alive).collect();
        let mut reasons = p.reasons.clone();
        if alive.is_empty() {
            if reasons.is_empty() {
                reasons.push(Reason { code: "noFaces".into(), faces: vec![], message: "no face of the part could be read".into() });
            }
            out.parts.push(Part { label: p.label.clone(), outcome: Outcome::Refused, faces: 0, faces_total: p.faces_total, reasons });
            continue;
        }
        let mut sub = extract_faces(body, &alive);
        let issues = ck_check::validate_cap(&sub, 1e-6, caps[k]);
        // (only a part that would otherwise count as a solid: a volume that does not add up is not one)
        let mut fault = None;
        if issues.is_empty() && reasons.iter().all(|r| r.code == SURFACE_MODEL) {
            // (asked first: it needs only the coarse integral, where refusing a part takes the full one)
            let coarse = area_vectors(&sub, ck_topo::mass::face_area_vector_coarse);
            if let Some(wrong) = turned_flags(&sub, &coarse, caps[k]) {
                // (`sub` holds the faces in the order of `alive`)
                for f in wrong {
                    sub.faces[f.idx()].sense = !sub.faces[f.idx()].sense;
                    turned.push(alive[f.idx()]);
                }
            } else {
                fault = unverified(&sub, &coarse);
            }
        }
        // `surfaceModel` (the file gives the part as surfaces) only explains: a closed, valid surface model is a solid
        let blocking = reasons.iter().any(|r| r.code != SURFACE_MODEL);
        let outcome = if issues.is_empty() && !blocking && fault.is_none() { Outcome::Solid } else { Outcome::Surface };
        if outcome == Outcome::Solid {
            reasons.clear();
        }
        reasons.extend(fault);
        reasons.extend(reasons_of(&issues));
        out.parts.push(Part { label: p.label.clone(), outcome, faces: alive.len(), faces_total: p.faces_total, reasons });
        match outcome {
            Outcome::Solid => solids.push(sub),
            _ => out.surfaces.push((k, sub)),
        }
    }
    // (faces the heal pass removed or merged away are not counted)
    let covered: usize = parts.iter().flat_map(|p| &p.faces).filter(|f| f.idx() < body.faces.len() && body.face(**f).alive).count();
    if out.surfaces.is_empty() && covered == body.num_faces() {
        // every part is a solid: the body as it came in (face ids unchanged)
        out.solid = body.clone();
        for f in turned {
            out.solid.faces[f.idx()].sense = !out.solid.faces[f.idx()].sense;
        }
    } else {
        for s in &solids {
            out.solid.append(s);
        }
    }
    out
}

/// The reason of a part whose file gives faces the wrong way about.
pub fn inside_out() -> Reason {
    Reason { code: "volumeUnverified".into(), faces: vec![], message: "faces of this part point the wrong way in the file, so its volume cannot be trusted and it came in as surfaces".into() }
}

/// A reader's left-out face as a reason.
pub fn refused_face(code: &str, face: impl Into<String>, message: &str) -> Reason {
    let face = face.into();
    Reason { code: code.to_string(), message: format!("face {face} could not be read: {message}"), faces: vec![face] }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ck_geom::{Frame, Vec2, Vec3};
    use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};

    fn block(x0: f64) -> Body {
        let p = [Vec2::new(x0, 0.0), Vec2::new(x0 + 10.0, 0.0), Vec2::new(x0 + 10.0, 10.0), Vec2::new(x0, 10.0)];
        let tags = ["e1", "e2", "e3", "e4"];
        let outer = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(tags[i], p[i], p[(i + 1) % 4])).collect());
        extrude("F1", &Profile::new(Frame::identity(), vec![ProfileRegion { outer, holes: vec![] }]), ExtrudeOpts::blind(10.0)).unwrap()
    }

    fn part(_b: &Body, faces: Vec<FaceId>, label: &str) -> PartIn {
        PartIn { label: label.into(), faces_total: faces.len(), faces, reasons: vec![] }
    }

    #[test]
    fn a_valid_solid_stays_a_solid_unchanged() {
        let b = block(0.0);
        let s = sort(&b, &[part(&b, b.face_ids().collect(), "A")], ck_check::DEFAULT_TOL_CAP);
        assert_eq!(s.parts[0].outcome, Outcome::Solid);
        assert!(s.surfaces.is_empty());
        assert_eq!(s.solid.num_faces(), 6);
        assert!(s.parts[0].reasons.is_empty());
    }

    #[test]
    fn a_part_with_a_face_left_out_is_a_surface_body_with_reasons() {
        let mut b = block(0.0);
        b.append(&block(20.0));
        let all: Vec<FaceId> = b.face_ids().collect();
        let (a, mut c) = (all[..6].to_vec(), all[6..].to_vec());
        c.remove(0); // the reader could not read this face
        let mut pc = part(&b, c, "B");
        pc.faces_total = 6;
        pc.reasons.push(refused_face("unsupported", "#106", "DEGENERATE_TOROIDAL_SURFACE is not supported"));
        let s = sort(&b, &[part(&b, a, "A"), pc], ck_check::DEFAULT_TOL_CAP);
        assert_eq!(s.parts[0].outcome, Outcome::Solid);
        assert_eq!(s.parts[1].outcome, Outcome::Surface);
        assert_eq!((s.parts[1].faces, s.parts[1].faces_total), (5, 6));
        let codes: Vec<&str> = s.parts[1].reasons.iter().map(|r| r.code.as_str()).collect();
        assert_eq!(codes[0], "unsupported");
        assert!(codes.contains(&"SHELL_OPEN"), "{codes:?}");
        let open = s.parts[1].reasons.iter().find(|r| r.code == "SHELL_OPEN").unwrap();
        assert!(open.message.contains("4 edges belong to one face only"), "{}", open.message);
        assert!(!open.faces.is_empty());
        // the solid body holds the valid part only, the surface body the five faces
        assert_eq!(s.solid.num_faces(), 6);
        assert_eq!(s.surfaces.len(), 1);
        assert_eq!((s.surfaces[0].0, s.surfaces[0].1.num_faces()), (1, 5));
        assert!((ck_topo::mass::mass_props(&s.solid).volume - 1000.0).abs() < 1e-6);
    }

    #[test]
    fn a_part_with_no_face_is_refused() {
        let b = block(0.0);
        let mut p = part(&b, vec![], "C");
        p.faces_total = 3;
        p.reasons.push(refused_face("topology", "#5", "degenerate seam"));
        let s = sort(&b, &[part(&b, b.face_ids().collect(), "A"), p], ck_check::DEFAULT_TOL_CAP);
        assert_eq!(s.parts[1].outcome, Outcome::Refused);
        assert_eq!(s.parts[1].reasons[0].code, "topology");
        assert!(s.surfaces.is_empty());
    }

    #[test]
    fn extract_keeps_geometry_and_names() {
        let b = block(0.0);
        let fs: Vec<FaceId> = b.face_ids().collect();
        let e = extract_faces(&b, &fs);
        assert_eq!(e.num_faces(), 6);
        assert!(ck_check::validate(&e, 1e-6).is_empty());
        assert_eq!(b.face(fs[2]).name, e.face(e.face_ids().nth(2).unwrap()).name);
        let _ = Vec3::ZERO;
    }
}
