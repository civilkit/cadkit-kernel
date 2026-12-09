//! Thicken of a sheet of revolution made of several faces (a cup: a floor, a bend and a wall), a whole turn.
//!
//! The sheet's half-section is a chain of lines and arcs, each face tangent to the next. The wall is the region between
//! that chain and its offset, closed by the normals at the two ends, turned about the axis. Where a bend's arc is
//! thickened by more than its radius the offset arc turns inside out and drops (the offset of the faces beside it run on
//! until they meet in a sharp edge); a chain that does not offset cleanly (a face used up, an offset across the axis, a
//! corner between faces) is left to the general path, which refuses it with its own reason.
//!
//! Not a lift: the closed form of the semantics the bench cases state (springrep's `thicken` reaches it through its sheet
//! offset, src/edit.rs); the result is checked against the closed forms in tests/thicken_turned.rs.

use super::{face_normal, layer_suffix, Side, ThickenError};
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::{Body, EdgeId, FaceId, FaceName, Role};
use ck_topo::make::{Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::f64::consts::TAU;

/// One face of the chain in the half-section: its end points, and the centre of its arc (a bend) if it is one.
struct Seg {
    face: FaceId,
    a: Vec2,
    b: Vec2,
    centre: Option<Vec2>,
}

/// The offset of one chain segment.
enum Off {
    /// Dropped: the offset arc turned inside out.
    Gone,
    Line,
    Arc(f64),
}

fn rot90(v: Vec2) -> Vec2 {
    Vec2::new(-v.y, v.x)
}

/// A circle edge's place in the half-section: (radial distance, height) about the axis `o`, `z`.
fn ring(body: &Body, e: EdgeId, o: Vec3, z: Vec3) -> Option<Vec2> {
    let ed = body.edge(e);
    if !matches!(ed.curve, ck_geom::curve::Curve::Circle { .. }) {
        return None;
    }
    let p = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
    let rel = p - o;
    let h = rel.dot(z);
    let rho = (rel - z.scale(h)).len();
    Some(Vec2::new(rho, h))
}

/// `None` when the sheet is not a chain of faces of revolution about one axis that offsets cleanly.
pub(super) fn thicken_turned(sheet: &Body, feature: &str, thickness: f64, side: Side) -> Option<Result<Body, ThickenError>> {
    let faces: Vec<FaceId> = sheet.face_ids().collect();
    if faces.len() < 2 || matches!(side, Side::Both) {
        return None;
    }
    // the axis, from the first face that is not a plane
    let (o, z) = faces.iter().find_map(|&f| match &sheet.face(f).surface {
        Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } | Surface::Torus { frame, .. } | Surface::Sphere { frame, .. } => Some((frame.o, frame.z)),
        _ => None,
    })?;
    let on_axis = |p: Vec3| (p - o).cross(z).len() < 1e-9 * (1.0 + (p - o).len());
    for &f in &faces {
        match &sheet.face(f).surface {
            Surface::Plane { frame } if frame.z.cross(z).len() < 1e-9 => {}
            Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } | Surface::Torus { frame, .. } | Surface::Sphere { frame, .. } if frame.z.cross(z).len() < 1e-9 && on_axis(frame.o) => {}
            _ => return None,
        }
    }
    // rings per face (seam lines are the whole turn: every face has one, a partial turn has none)
    let mut seams = 0;
    let mut rings: Vec<Vec<(EdgeId, Vec2, usize)>> = vec![vec![]; faces.len()];
    for (i, &f) in faces.iter().enumerate() {
        for e in sheet.face_edges(f) {
            if sheet.is_seam(e) {
                seams += 1;
                continue;
            }
            let p = ring(sheet, e, o, z)?;
            rings[i].push((e, p, sheet.edge_faces(e).len()));
        }
    }
    if seams == 0 {
        return None;
    }
    // walk the chain from a face with one shared ring: a disc (a plane whose ring is shared) or a face with a free ring
    let shared = |r: &(EdgeId, Vec2, usize)| r.2 == 2;
    let start = (0..faces.len()).find(|&i| rings[i].iter().filter(|r| shared(r)).count() == 1 && (rings[i].len() == 2 || matches!(sheet.face(faces[i]).surface, Surface::Plane { .. })))?;
    let mut order: Vec<usize> = vec![start];
    let mut joint_edges: Vec<EdgeId> = vec![];
    loop {
        let cur = *order.last()?;
        let next = rings[cur].iter().filter(|r| shared(r) && !joint_edges.contains(&r.0)).find_map(|r| {
            let other = sheet.edge_faces(r.0).into_iter().find(|&g| g != faces[cur])?;
            Some((r.0, faces.iter().position(|&g| g == other)?))
        });
        match next {
            Some((e, j)) if !order.contains(&j) => {
                joint_edges.push(e);
                order.push(j);
            }
            _ => break,
        }
    }
    if order.len() != faces.len() || joint_edges.len() + 1 != faces.len() {
        return None;
    }
    // joints of the chain in the half-section: J0 .. Jn
    let mut joints: Vec<Vec2> = vec![];
    let first = &rings[order[0]];
    let j0 = match first.iter().find(|r| !shared(r)) {
        Some(r) => r.1,
        None => {
            // a disc: the chain starts on the axis at the plane's height
            let Surface::Plane { frame } = &sheet.face(faces[order[0]]).surface else { return None };
            Vec2::new(0.0, (frame.o - o).dot(z))
        }
    };
    joints.push(j0);
    for &e in &joint_edges {
        joints.push(ring(sheet, e, o, z)?);
    }
    let last = &rings[*order.last()?];
    joints.push(last.iter().find(|r| !shared(r))?.1);
    // the segments
    let mut segs: Vec<Seg> = vec![];
    for (k, &i) in order.iter().enumerate() {
        let f = faces[i];
        let (a, b) = (joints[k], joints[k + 1]);
        let centre = match &sheet.face(f).surface {
            Surface::Torus { frame, major, .. } => Some(Vec2::new(*major, (frame.o - o).dot(z))),
            Surface::Sphere { frame, .. } => Some(Vec2::new(0.0, (frame.o - o).dot(z))),
            _ => None,
        };
        segs.push(Seg { face: f, a, b, centre });
    }
    // the side to thicken on: the first plane's oriented normal (it runs on, continuous, round every bend)
    let (pi, _) = segs.iter().enumerate().find(|(_, s)| matches!(sheet.face(s.face).surface, Surface::Plane { .. }))?;
    let pn = face_normal(sheet, segs[pi].face);
    let mut nref = Vec2::new(0.0, pn.dot(z));
    if nref.y.abs() < 1e-9 {
        return None;
    }
    nref.y = nref.y.signum();
    let sgn = if matches!(side, Side::Front) { 1.0 } else { -1.0 };
    // unit normals at the segments' ends, continuous from the reference plane outward along the chain both ways: a
    // segment's normal is its base direction (radial about an arc's centre, the line's perpendicular) times one sign
    let base = |s: &Seg, p: Vec2| -> Vec2 {
        match s.centre {
            Some(c) => (p - c).normalize(),
            None => rot90((s.b - s.a).normalize()),
        }
    };
    let k = segs.len();
    let mut sg = vec![1.0f64; k];
    sg[pi] = if base(&segs[pi], segs[pi].a).dot(nref) < 0.0 { -1.0 } else { 1.0 };
    for i in pi + 1..k {
        let prev = base(&segs[i - 1], segs[i - 1].b) * sg[i - 1];
        sg[i] = if base(&segs[i], segs[i].a).dot(prev) < 0.0 { -1.0 } else { 1.0 };
        // tangent faces share their normal at the joint
        if (base(&segs[i], segs[i].a) * sg[i]).dot(prev) < 1.0 - 1e-6 {
            return None;
        }
    }
    for i in (0..pi).rev() {
        let next = base(&segs[i + 1], segs[i + 1].a) * sg[i + 1];
        sg[i] = if base(&segs[i], segs[i].b).dot(next) < 0.0 { -1.0 } else { 1.0 };
        if (base(&segs[i], segs[i].b) * sg[i]).dot(next) < 1.0 - 1e-6 {
            return None;
        }
    }
    let n_start: Vec<Vec2> = (0..k).map(|i| base(&segs[i], segs[i].a) * sg[i]).collect();
    let n_end: Vec<Vec2> = (0..k).map(|i| base(&segs[i], segs[i].b) * sg[i]).collect();
    let d = sgn * thickness;
    // the offsets: lines shift along the normal, arcs change radius, an arc whose radius runs out is dropped
    let mut offs: Vec<Off> = vec![];
    let mut shifted: Vec<(Vec2, Vec2)> = vec![]; // offset end points where the segment survives
    for (i, s) in segs.iter().enumerate() {
        let pa = s.a + n_start[i] * d;
        let pb = s.b + n_end[i] * d;
        match s.centre {
            Some(c) => {
                let r = s.a.dist(c);
                let away = n_start[i].dot(s.a - c) > 0.0;
                let r2 = if away { r + d } else { r - d };
                if r2 < 1e-9 {
                    offs.push(Off::Gone);
                } else {
                    offs.push(Off::Arc(r2));
                }
            }
            None => offs.push(Off::Line),
        }
        shifted.push((pa, pb));
    }
    // where an arc is gone its neighbours (lines) meet in a sharp edge
    let mut ends: Vec<(Vec2, Vec2)> = shifted.clone();
    for i in 0..k {
        if !matches!(offs[i], Off::Gone) {
            continue;
        }
        if i == 0 || i + 1 >= k || !matches!(offs[i - 1], Off::Line) || !matches!(offs[i + 1], Off::Line) {
            return None;
        }
        let (p0, p1) = shifted[i - 1];
        let (q0, q1) = shifted[i + 1];
        let (u, v) = ((p1 - p0).normalize(), (q1 - q0).normalize());
        let det = u.x * v.y - u.y * v.x;
        if det.abs() < 1e-9 {
            return None;
        }
        let w = q0 - p0;
        let s = (w.x * v.y - w.y * v.x) / det;
        let x = p0 + u * s;
        ends[i - 1].1 = x;
        ends[i + 1].0 = x;
    }
    // every surviving segment must still run the way it did (a face used up is not handled)
    for i in 0..k {
        if matches!(offs[i], Off::Gone) {
            continue;
        }
        let (a, b) = ends[i];
        match offs[i] {
            Off::Line => {
                if (b - a).dot(segs[i].b - segs[i].a) <= 1e-9 {
                    return None;
                }
            }
            Off::Arc(r2) => {
                // the arc about the same centre, still the short way round
                let c = segs[i].centre?;
                if (a.dist(c) - r2).abs() > 1e-6 * (1.0 + r2) || (b.dist(c) - r2).abs() > 1e-6 * (1.0 + r2) {
                    return None;
                }
            }
            Off::Gone => {}
        }
    }
    // nothing across the axis
    let live_pts = (0..k).filter(|&i| !matches!(offs[i], Off::Gone)).flat_map(|i| [ends[i].0, ends[i].1]);
    if live_pts.chain(segs.iter().flat_map(|s| [s.a, s.b])).any(|p| p.x < -1e-9) {
        return None;
    }
    // the profile: the sheet's chain, the end connector, the offset chain backwards, the start connector
    let arc_seg = |tag: &str, c: Vec2, p: Vec2, q: Vec2| -> ProfileSeg {
        // the short way round from p to q
        let m = (((p - c).normalize() + (q - c).normalize()).normalize()) * p.dist(c);
        let ang = |x: Vec2| (x.y - c.y).atan2(x.x - c.x);
        let (ta, tm, tb) = (ang(p), ang(c + m), ang(q));
        if (tm - ta).rem_euclid(TAU) < (tb - ta).rem_euclid(TAU) {
            ProfileSeg::arc(tag, c, p, q)
        } else {
            ProfileSeg::arc(tag, c, q, p).reversed()
        }
    };
    let mut prof: Vec<ProfileSeg> = vec![];
    for (i, s) in segs.iter().enumerate() {
        let tag = format!("A{i}");
        prof.push(match s.centre {
            Some(c) => arc_seg(&tag, c, s.a, s.b),
            None => ProfileSeg::line(&tag, s.a, s.b),
        });
    }
    let first_live = (0..k).find(|&i| !matches!(offs[i], Off::Gone))?;
    let last_live = (0..k).rev().find(|&i| !matches!(offs[i], Off::Gone))?;
    prof.push(ProfileSeg::line("wE", segs[k - 1].b, ends[last_live].1));
    for i in (0..k).rev() {
        if matches!(offs[i], Off::Gone) {
            continue;
        }
        let tag = format!("B{i}");
        let (a, b) = ends[i];
        let sg = match (&offs[i], segs[i].centre) {
            (Off::Arc(_), Some(c)) => arc_seg(&tag, c, a, b),
            _ => ProfileSeg::line(&tag, a, b),
        };
        prof.push(sg.reversed());
    }
    prof.push(ProfileSeg::line("wS", ends[first_live].0, segs[0].a));
    prof.retain(|s| {
        let (p, q) = (s.curve.eval(s.t0), s.curve.eval(s.t1));
        p.dist(q) > 1e-12 || s.t1 - s.t0 > 1e-9
    });
    // the revolve: the profile's plane holds the axis, its x the radial direction through the first ring
    let xr = {
        let r = if z.cross(Vec3::new(1.0, 0.0, 0.0)).len() > 0.1 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
        (r - z.scale(r.dot(z))).normalize()
    };
    let pf = Frame { o, x: xr, y: z, z: xr.cross(z) };
    let profile = Profile::new(pf, vec![ProfileRegion { outer: ProfileLoop::new(prof), holes: vec![] }]).normalized();
    let mut out = match ck_topo::make::revolve::revolve(feature, &profile, o, z, 0.0, TAU) {
        Ok(b) => b,
        Err(_) => return None,
    };
    // names as the general path gives them: the layers keep the sheet face's name (`~k` by layer), the rest are walls
    let layers: Vec<(f64, bool)> = match side {
        Side::Front => vec![(0.0, true), (thickness, false)],
        _ => vec![(0.0, true), (-thickness, false)],
    };
    let mut w = 0u32;
    for g in out.face_ids().collect::<Vec<_>>() {
        let name = match &out.face(g).name.role {
            Role::Side(t) if t.starts_with('A') || t.starts_with('B') => {
                let i: usize = t[1..].parse().ok()?;
                let f = segs.get(i)?.face;
                let li = usize::from(t.starts_with('B'));
                let mut nm = sheet.face(f).name.clone();
                nm.region = Some(layer_suffix(&layers, li, face_normal(sheet, f)));
                nm
            }
            _ => {
                let nm = FaceName { feature: feature.into(), role: Role::Other(format!("W{w}")), region: None, suffix: String::new() };
                w += 1;
                nm
            }
        };
        out.faces[g.idx()].name = name;
    }
    if !ck_check::validate(&out, 1e-6).is_empty() {
        return None;
    }
    Some(Ok(out))
}
