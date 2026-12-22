//! Inward shell of a convex body of revolution whose cavity is empty or closes below its opening.
//!
//! The body is a turned solid whose half-section (radial distance, height) is a convex polygon of lines: planes square to
//! the axis, cylinders and cones about it. The cavity of an inward shell is every point at least the wall inside each kept
//! face's surface, run on past the face (the case documents' "moved faces extended or trimmed where they meet"): in the
//! half-section, the polygon cut by one half-plane per kept face. That polygon is
//! - empty or a sliver: nothing is hollowed (the walls meet, or the wall is as thick as the part), the body is the shell;
//! - otherwise the cavity is the polygon turned about the axis (the opened faces' half-planes moved out a little, so it runs
//!   out through them), closed below the openings (a cone that runs out to its apex below the opening) or open; the shell
//!   is the body less it.
//! The general shell is tried first and this only where it refuses.
//!
//! Not a lift: springrep's shell reaches the same results by moving the faces of a revolved body and following the walls
//! (src/edit.rs `shell`, "walls moved through each other leave no cavity" and the openings rule); this is a closed form of
//! the same semantics on the one family where the general offset-and-cut builder fails ("an edge reverses"). Every result
//! is the body less a cavity the polygon puts strictly inside it, and the half-section volume (Pappus) must equal the body's
//! before the body is taken for a turned convex one.

use crate::boolean::{boolean, Op};
use crate::shell::ShellError;
use ck_geom::surface::Surface;
use ck_geom::{Vec2, Vec3};
use ck_topo::body::{Body, FaceId, Role};
use ck_topo::make::{Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::f64::consts::TAU;

/// Edge tag of the frame the polygon starts from (the axis side, or a far edge: a polygon that keeps one is unbounded).
const FREE: usize = usize::MAX;
type Poly = Vec<(Vec2, usize)>;

/// Cut the convex polygon by the half-plane `n . x <= c`; the new edge takes `tag`.
fn clip(poly: &Poly, n: Vec2, c: f64, tag: usize) -> Poly {
    let d = |p: Vec2| n.x * p.x + n.y * p.y - c;
    let mut out: Poly = vec![];
    let m = poly.len();
    for i in 0..m {
        let (p, tg) = poly[i];
        let (q, _) = poly[(i + 1) % m];
        let (dp, dq) = (d(p), d(q));
        let cross = || {
            let s = dp / (dp - dq);
            Vec2::new(p.x + (q.x - p.x) * s, p.y + (q.y - p.y) * s)
        };
        if dp <= 0.0 {
            out.push((p, tg));
            if dq > 0.0 {
                out.push((cross(), tag));
            }
        } else if dq <= 0.0 {
            out.push((cross(), tg));
        }
    }
    // coincident points (a corner on the line) carry a zero-length edge: drop it
    let mut k = 0;
    while k < out.len() && out.len() > 2 {
        let (a, b) = (out[k].0, out[(k + 1) % out.len()].0);
        if a.dist(b) < 1e-12 {
            out.remove(k);
        } else {
            k += 1;
        }
    }
    out
}

fn area_and_moment(poly: &Poly) -> (f64, f64) {
    // signed area and the first moment about the axis (integral of the radial distance dA), Green's theorem
    let (mut a, mut mx) = (0.0, 0.0);
    let m = poly.len();
    for i in 0..m {
        let (p, q) = (poly[i].0, poly[(i + 1) % m].0);
        let w = p.x * q.y - q.x * p.y;
        a += 0.5 * w;
        mx += w * (p.x + q.x) / 6.0;
    }
    (a, mx)
}

/// One face of the body as a half-plane of the half-section: outward normal `n` (radial, axial) and `n . x = c`.
fn face_line(body: &Body, f: FaceId, o: Vec3, z: Vec3) -> Option<(Vec2, f64)> {
    let face = body.face(f);
    let coaxial = |fo: Vec3, fz: Vec3| fz.cross(z).len() < 1e-9 && (fo - o).cross(z).len() < 1e-9 * (1.0 + (fo - o).len());
    match &face.surface {
        Surface::Plane { frame } if frame.z.cross(z).len() < 1e-9 => {}
        Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } if coaxial(frame.o, frame.z) => {}
        _ => return None,
    }
    // a point on the face's boundary, away from the axis, and the outward normal there
    let p = body.face_edges(f).into_iter().find_map(|e| {
        let ed = body.edge(e);
        let p = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
        let rel = p - o;
        ((rel - z.scale(rel.dot(z))).len() > 1e-9).then_some(p)
    })?;
    let (u, v, _) = face.surface.closest_point(p);
    let nat = face.surface.normal(u, v);
    let n = if face.sense { nat } else { -nat };
    let rel = p - o;
    let h = rel.dot(z);
    let rad = rel - z.scale(h);
    let rho = rad.len();
    let rhat = rad.scale(1.0 / rho);
    if n.dot(z.cross(rhat)).abs() > 1e-6 {
        return None;
    }
    let n2 = Vec2::new(n.dot(rhat), n.dot(z));
    Some((n2, n2.x * rho + n2.y * h))
}

/// What the turned closed form decides.
pub(crate) enum Decision {
    /// Nothing is hollowed: the body is the shell.
    Whole,
    /// The cavity, closed below the openings or running out through them; the shell is the body less it.
    /// With the volume of the part of the cavity inside the body (the polygon ended on the opened faces' planes, Pappus), the
    /// closed form the result is checked against.
    Cavity(Body, f64),
}

/// The cavity of an inward shell of a convex polyhedron (every face a plane, no vertex beyond a face's plane) with wall `wall(f)`
/// on each kept face: every point at least the wall inside each kept face's plane (an opened face's plane stays where it is, so
/// the cavity lies inside the body). `None` when the body is not such a polyhedron (or has no opening, or many faces);
/// `Some(None)` when no point is that far inside: walls on opposite sides have passed through each other, there is no cavity;
/// `Some(Some(v))` the cavity's volume (0 when it is flat: the box shelled to exactly half its width, the walls meet in one
/// plane). The closed form the shell of such a body is checked against: the hollowed body's volume is the body's less `v`.
pub(crate) fn convex_polyhedral_cavity(body: &Body, open: &[FaceId], wall: &dyn Fn(FaceId) -> f64) -> Option<Option<f64>> {
    let faces: Vec<FaceId> = body.face_ids().collect();
    if faces.len() > 32 || open.is_empty() || body.lump_ids().count() != 1 {
        return None;
    }
    // (outward normal, plane constant of the cavity's side)
    let mut planes: Vec<(Vec3, f64)> = vec![];
    let mut body_planes: Vec<(Vec3, f64)> = vec![];
    for &f in &faces {
        let Surface::Plane { frame } = &body.face(f).surface else { return None };
        let n = if body.face(f).sense { frame.z } else { -frame.z };
        let c = n.dot(frame.o);
        body_planes.push((n, c));
        planes.push((n, if open.contains(&f) { c } else { c - wall(f) }));
    }
    let (lo, hi) = body.bbox();
    let ext = (hi - lo).len().max(1.0);
    // convex: no vertex beyond a face's plane
    for v in body.vertex_ids() {
        let p = body.vertex(v).p;
        if body_planes.iter().any(|&(n, c)| n.dot(p) > c + 1e-9 * ext) {
            return None;
        }
    }
    let le = |p: Vec3| planes.iter().all(|&(n, c)| n.dot(p) <= c + 1e-9 * ext);
    // the cavity's corners: the triple intersections of the planes that lie inside all of them
    let mut pts: Vec<Vec3> = vec![];
    let k = planes.len();
    for i in 0..k {
        for j in i + 1..k {
            for l in j + 1..k {
                let rows = [planes[i], planes[j], planes[l]];
                if let Some(x) = crate::intersect::solve3([rows[0].0, rows[1].0, rows[2].0], [rows[0].1, rows[1].1, rows[2].1]) {
                    if le(x) && !pts.iter().any(|q| q.dist(x) < 1e-9 * ext) {
                        pts.push(x);
                    }
                }
            }
        }
    }
    if pts.is_empty() {
        return Some(None);
    }
    // volume: a cone from a point inside to each face of the cavity (each distinct plane carrying three corners or more)
    let x0 = pts.iter().fold(Vec3::new(0.0, 0.0, 0.0), |a, &p| a + p).scale(1.0 / pts.len() as f64);
    let mut vol = 0.0;
    for i in 0..k {
        let (n, c) = planes[i];
        if (0..i).any(|j| planes[j].0.dot(n) > 1.0 - 1e-12 && (planes[j].1 - c).abs() < 1e-9 * ext) {
            continue;
        }
        let on: Vec<Vec3> = pts.iter().copied().filter(|p| (n.dot(*p) - c).abs() < 1e-7 * ext).collect();
        if on.len() < 3 {
            continue;
        }
        let m = on.iter().fold(Vec3::new(0.0, 0.0, 0.0), |a, &p| a + p).scale(1.0 / on.len() as f64);
        let u = {
            let r = if n.cross(Vec3::new(1.0, 0.0, 0.0)).len() > 0.1 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
            (r - n.scale(r.dot(n))).normalize()
        };
        let w = n.cross(u);
        let mut ring: Vec<(f64, Vec3)> = on.iter().map(|&p| ((p - m).dot(w).atan2((p - m).dot(u)), p)).collect();
        ring.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut area = 0.0;
        for q in 0..ring.len() {
            let (a, b) = (ring[q].1 - m, ring[(q + 1) % ring.len()].1 - m);
            area += 0.5 * a.cross(b).dot(n);
        }
        vol += area.abs() * (c - n.dot(x0)).max(0.0) / 3.0;
    }
    Some(Some(vol))
}

/// A convex polyhedron shelled so thick that its cavity is flat (the box shelled to half its width: the walls meet in one plane).
fn flat_polyhedral_cavity(body: &Body, open: &[FaceId], t: f64) -> bool {
    let (lo, hi) = body.bbox();
    let ext = (hi - lo).len().max(1.0);
    matches!(convex_polyhedral_cavity(body, open, &|_| t), Some(Some(v)) if v <= 1e-9 * ext * ext * ext)
}

/// The decision for an inward shell of `body` open at `open` with wall `t`; `None` when the body is not a convex turned one,
/// or there is no opening.
pub(crate) fn decide(body: &Body, open: &[FaceId], t: f64) -> Option<Decision> {
    if open.is_empty() || body.num_faces() > 16 {
        return turned_none("no opening or too many faces");
    }
    if flat_polyhedral_cavity(body, open, t) {
        return Some(Decision::Whole);
    }
    // the axis: the first cone or cylinder (a body of planes only is not turned)
    let (o, z) = body.face_ids().find_map(|f| match &body.face(f).surface {
        Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => Some((frame.o, frame.z)),
        _ => None,
    })?;
    let faces: Vec<FaceId> = body.face_ids().collect();
    let lines: Vec<(Vec2, f64)> = faces.iter().map(|&f| face_line(body, f, o, z)).collect::<Option<_>>().or_else(|| turned_none("face_line"))?;
    let (lo, hi) = body.bbox();
    let ext = (hi - lo).len().max(1.0);
    let (r_big, h_big) = (4.0 * ext, 4.0 * ext);
    // the frame: the radial half-plane (the axis side is its edge x = 0) over a generous axial range about the body
    let mid = {
        let c = (lo + hi).scale(0.5);
        (c - o).dot(z)
    };
    let frame: Poly = vec![
        (Vec2::new(0.0, mid - h_big), FREE),
        (Vec2::new(r_big, mid - h_big), FREE),
        (Vec2::new(r_big, mid + h_big), FREE),
        (Vec2::new(0.0, mid + h_big), FREE),
    ];
    // the body's own half-section must be that polygon
    let mut p_body = frame.clone();
    for (i, (n, c)) in lines.iter().enumerate() {
        p_body = clip(&p_body, *n, *c, i);
    }
    if p_body.len() < 3 || p_body.iter().any(|&(p, tg)| tg == FREE && p.x > 1e-9) {
        return turned_none("body section");
    }
    let (a, m) = area_and_moment(&p_body);
    let vol = ck_topo::mass::mass_props(body).volume;
    if !(a > 0.0) || (TAU * m - vol).abs() > 1e-6 * vol {
        return turned_none("pappus volume");
    }
    // the cavity polygon: the kept faces' half-planes moved in by the wall
    let mut cav = frame;
    for (i, &f) in faces.iter().enumerate() {
        if !open.contains(&f) {
            cav = clip(&cav, lines[i].0, lines[i].1 - t, i);
        }
        if cav.len() < 3 {
            break;
        }
    }
    let scale = ext * ext;
    let (ca, _) = if cav.len() >= 3 { area_and_moment(&cav) } else { (0.0, 0.0) };
    if cav.len() < 3 || ca < 1e-9 * scale || cav.iter().all(|&(p, _)| p.x < 1e-9) {
        return Some(Decision::Whole);
    }
    // an opened face is pushed out by `ov`, so the cavity runs out through it (as the general shell's cavity does)
    let ov = 0.25 * t;
    let mut flush = cav.clone();
    for (i, &f) in faces.iter().enumerate() {
        if open.contains(&f) {
            flush = clip(&flush, lines[i].0, lines[i].1, i);
        }
    }
    let inside = if flush.len() >= 3 { TAU * area_and_moment(&flush).1 } else { 0.0 };
    for (i, &f) in faces.iter().enumerate() {
        if open.contains(&f) {
            cav = clip(&cav, lines[i].0, lines[i].1 + ov, i);
        }
    }
    if cav.len() < 3 {
        return turned_none("open clip");
    }
    // closed: the polygon turned about the axis, its faces named as the faces they move
    let m = cav.len();
    if (0..m).any(|i| cav[i].1 == FREE && (cav[i].0.x > 1e-9 || cav[(i + 1) % m].0.x > 1e-9)) {
        return turned_none("free edge");
    }
    let mut segs: Vec<ProfileSeg> = vec![];
    for i in 0..m {
        let (p, tg) = cav[i];
        let q = cav[(i + 1) % m].0;
        if p.dist(q) < 1e-9 {
            continue;
        }
        let tag = if tg == FREE { "ax".to_string() } else { format!("S{tg}") };
        segs.push(ProfileSeg::line(&tag, p, q));
    }
    let x = {
        let r = if z.cross(Vec3::new(1.0, 0.0, 0.0)).len() > 0.1 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
        (r - z.scale(r.dot(z))).normalize()
    };
    let pf = ck_geom::Frame { o, x, y: z, z: x.cross(z) };
    let profile = Profile::new(pf, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized();
    let mut out = ck_topo::make::revolve::revolve("shell", &profile, o, z, 0.0, TAU).ok().or_else(|| turned_none("revolve"))?;
    for g in out.face_ids().collect::<Vec<_>>() {
        let Role::Side(tag) = &out.face(g).name.role else { return None };
        let idx: usize = tag.strip_prefix('S')?.parse().ok()?;
        let name = body.face(*faces.get(idx)?).name.clone();
        out.faces[g.idx()].name = name;
    }
    Some(Decision::Cavity(out, inside))
}

/// The shell by the closed form, a refusal when the wall leaves no cavity, or `None` to leave it to the general builder.
pub(crate) fn shell_turned(body: &Body, open: &[FaceId], t: f64, tol: f64) -> Option<Result<Body, ShellError>> {
    match decide(body, open, t)? {
        // a wall that fills the whole body hollows nothing: returning the body unchanged would report a shell that was not
        // made (a wall as thick as a cylinder's radius, a box shelled to half its width), so it is refused; `shell` adds the
        // largest wall that builds
        Decision::Whole => Some(Err(ShellError {
            code: "shellTooThick".into(),
            detail: Some(format!(
                "{} (a wall of {t} mm fills the whole body: the walls from opposite sides meet or pass through each other, so nothing would be hollowed)",
                crate::shell::WALLS_MEET
            )),
            limit: None,
        })),
        Decision::Cavity(cavity, inside) => {
            let out = match boolean(body, &cavity, Op::Cut, tol) {
                Ok(o) => o,
                Err(_) => return turned_none("cut failed"),
            };
            if out.no_effect || out.body.num_faces() == 0 {
                return turned_none("cut no effect");
            }
            let mut b = out.body;
            b.number_split_faces();
            // (the cavity runs out through the openings: only its part inside the body is taken from it)
            let want = ck_topo::mass::mass_props(body).volume - inside;
            let got = ck_topo::mass::mass_props(&b).volume;
            let issues = ck_check::validate(&b, 1e-6);
            if b.lump_ids().count() != 1 || (got - want).abs() > 1e-6 * want.abs() || (!issues.is_empty() && issues.len() > ck_check::validate(body, 1e-6).len()) {
                if std::env::var_os("CK_OFFSET_DEBUG").is_some() {
                    eprintln!("shell (turned closed form): volume {got} want {want}, {} issues {:?}", issues.len(), issues.first().map(|i| (i.code, i.detail.clone())));
                }
                return turned_none("check failed");
            }
            Some(Ok(b))
        }
    }
}

/// `None`, saying why under `CK_OFFSET_DEBUG`.
fn turned_none<T>(why: &str) -> Option<T> {
    if std::env::var_os("CK_OFFSET_DEBUG").is_some() {
        eprintln!("shell (turned closed form): not used: {why}");
    }
    None
}
