//! The exact sheet of a straight profile swept along a plane path of lines and circular arcs, the profile along the
//! path plane's normal `up`, with the tangent frame whose up direction is that normal (`sweepSurface`, frame
//! `tangent`).
//!
//! The tangent frame of a plane path turns about `up` only, so a profile point at offset `a` across the path (along
//! `up x tangent`) and height `b` along `up` keeps that offset and height all the way: the sweep of a segment along
//! `up` is the path's offset curve at `a`, extruded along `up` between the segment's two heights. A line of the path
//! gives a plane face, an arc of radius `R` a cylinder face of radius `R - a` (`R + a` for an arc that turns the other
//! way about `up`). Only paths of arcs that all turn one way about `up`, at most a whole turn in all, are taken: a line
//! or an S-bend mixes faces whose natural normals lie on opposite sides of the sheet (which thicken, offsetting a
//! cylinder along its radius, does not take), and more than a turn overlaps itself. An arc whose offset reaches its
//! centre folds; that case, a profile off the path's normal plane, a corner in the path and any other curve are left to
//! the general sweep.
//!
//! The faces follow the path, one per piece (`<id>.W`, numbered `~k` when there are several), joined along the
//! straight edges at the joints; a closed path closes the band (a single closed piece by a seam). Each face carries the
//! procedural sweep's orientation (normal = path tangent x profile direction) and exact pcurves. The sheet is checked
//! against the definition, independently of how it was built: points of the procedural sweep surface over its whole
//! parameter rectangle must lie on the faces built for them with the same normal, every face's area must be its closed
//! form, and the faces must validate clean. Any failure returns `None` (the general sweep then runs as before).

use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::procsurf::{SweepLaw, SweepSurface};
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::{Body, EdgeId, FaceId, FaceName, VertexId};
use std::f64::consts::TAU;

/// One path piece, offset by `a` across the path, at height 0: its curve and parameter range, and the face's surface
/// with the map from the piece's parameter to the surface's `u` (`u = k t + c`).
struct Piece {
    base: Curve,
    t0: f64,
    t1: f64,
    surface: Surface,
    /// u of the surface at piece parameter t: `k t + c`
    k: f64,
    c: f64,
    /// the procedural sweep's orientation agrees with the surface's natural normal
    sense: bool,
    /// closed-form area of the face per unit of height
    width: f64,
}

fn lift(c: &Curve, h: Vec3) -> Curve {
    match c {
        Curve::Line { o, d } => Curve::Line { o: *o + h, d: *d },
        Curve::Circle { frame, r } => Curve::Circle { frame: Frame { o: frame.o + h, ..*frame }, r: *r },
        _ => unreachable!("only lines and circles are built"),
    }
}

/// The sweep's sheet, or `None` when the case is not this one or the result does not check out.
pub fn build(feature: &str, path: &Curve, u: (f64, f64), profile: &Curve, v: (f64, f64), up: Vec3, tol: f64) -> Option<Body> {
    let up = up.try_normalize()?;
    let raw: Vec<(Curve, f64, f64)> = match path {
        Curve::Composite(cc) => {
            let (a, b) = cc.range();
            let eps = 1e-12 * (1.0 + b.abs());
            if (a - u.0).abs() > eps || (b - u.1).abs() > eps {
                return None;
            }
            cc.segs.iter().map(|g| (g.curve.clone(), g.t0, g.t1)).collect()
        }
        Curve::Line { .. } | Curve::Circle { .. } => vec![(path.clone(), u.0, u.1)],
        _ => return None,
    };
    if raw.is_empty() || !(u.1 > u.0) || !(v.1 > v.0) {
        return None;
    }
    let o0 = path.eval(u.0);
    let flat = |p: Vec3| ((p - o0).dot(up)).abs() <= tol;
    // every piece in the plane through the start square to `up`, tangent to the next
    for (c, t0, t1) in &raw {
        match c {
            Curve::Line { .. } => {
                let (p, q) = (c.eval(*t0), c.eval(*t1));
                if !(p.dist(q) > tol && flat(p) && flat(q)) {
                    return None;
                }
            }
            Curve::Circle { frame, .. } => {
                if (frame.z.dot(up).abs() - 1.0).abs() > 1e-9 || !flat(frame.o) || !(t1 - t0 > 0.0 && t1 - t0 <= TAU + 1e-12) {
                    return None;
                }
            }
            _ => return None,
        }
    }
    // Arcs only, all turning one way about `up`, at most one turn in all. A line, or arcs turning both ways, mix faces
    // whose natural normals lie on opposite sides of the sheet, which a later thicken (cylinders offset along their
    // radius) does not take; the procedural sheet stays for those. More than a turn would lay the sheet over itself.
    let mut sense = 0.0;
    let mut turn = 0.0;
    for (c, t0, t1) in &raw {
        let Curve::Circle { frame, .. } = c else { return None };
        let sk = if frame.z.dot(up) > 0.0 { 1.0 } else { -1.0 };
        if sense != 0.0 && sk != sense {
            return None;
        }
        sense = sk;
        turn += t1 - t0;
    }
    if !(turn <= TAU + 1e-9) {
        return None;
    }
    let n = raw.len();
    for k in 1..n {
        let (a, b) = (&raw[k - 1], &raw[k]);
        if a.0.eval(a.2).dist(b.0.eval(b.1)) > tol || (a.0.tangent(a.2) - b.0.tangent(b.1)).len() > 1e-7 {
            return None;
        }
    }
    let (first, last) = (&raw[0], &raw[n - 1]);
    let closed = last.0.eval(last.2).dist(first.0.eval(first.1)) <= tol;
    if closed && (last.0.tangent(last.2) - first.0.tangent(first.1)).len() > 1e-7 {
        return None;
    }
    // the profile: a segment along `up` in the path's normal plane at the start
    let Curve::Line { d: pd, .. } = profile else { return None };
    if !(pd.len() > 0.0) || pd.normalize().cross(up).len() > 1e-9 {
        return None;
    }
    let t_start = first.0.tangent(first.1);
    if t_start.dot(up).abs() > 1e-9 {
        return None;
    }
    let y_start = up.cross(t_start).normalize();
    let (q0, q1) = (profile.eval(v.0), profile.eval(v.1));
    if ((q0 - o0).dot(t_start)).abs() > tol || ((q1 - o0).dot(t_start)).abs() > tol {
        return None;
    }
    let a = (q0 - o0).dot(y_start);
    let (b0, b1) = ((q0 - o0).dot(up), (q1 - o0).dot(up));
    let hgt = (b1 - b0).abs();
    if !(hgt > tol) {
        return None;
    }
    let sgn = if b1 > b0 { 1.0 } else { -1.0 };
    // the pieces offset by `a` at height 0, with their faces' surfaces
    let mut pieces: Vec<Piece> = vec![];
    for (c, t0, t1) in &raw {
        match c {
            Curve::Line { .. } => {
                let (p, q) = (c.eval(*t0), c.eval(*t1));
                let t = (q - p).normalize();
                let y = up.cross(t);
                let (pa, qa) = (p + y * a, q + y * a);
                let l = pa.dist(qa);
                let frame = Frame { o: pa, x: t, y: up, z: t.cross(up) };
                pieces.push(Piece { base: Curve::line_through(pa, qa), t0: 0.0, t1: l, surface: Surface::Plane { frame }, k: 1.0, c: 0.0, sense: sgn > 0.0, width: l });
            }
            Curve::Circle { frame: cf, r } => {
                let s = if cf.z.dot(up) > 0.0 { 1.0 } else { -1.0 };
                let ro = r - s * a;
                if !(ro > tol && ro > 1e-9 * r.abs()) {
                    return None;
                }
                let frame = Frame { o: cf.o, x: cf.x, y: up.cross(cf.x), z: up };
                pieces.push(Piece {
                    base: Curve::Circle { frame: *cf, r: ro },
                    t0: *t0,
                    t1: *t1,
                    surface: Surface::Cylinder { frame, r: ro },
                    k: s,
                    c: 0.0,
                    sense: sgn * s > 0.0,
                    width: ro * (t1 - t0),
                });
            }
            _ => unreachable!(),
        }
    }
    let body = assemble(feature, &pieces, closed, up, b0, b1, sgn, hgt)?;
    check(&body, &pieces, path, u, profile, v, up, &raw, o0, hgt, tol).then_some(body)
}

#[allow(clippy::too_many_arguments)]
fn assemble(feature: &str, pieces: &[Piece], closed: bool, up: Vec3, b0: f64, b1: f64, sgn: f64, hgt: f64) -> Option<Body> {
    let n = pieces.len();
    let nj = if closed { n } else { n + 1 };
    let mut b = Body::new();
    let lump = b.add_lump();
    let shell = b.add_shell(lump);
    let joint = |j: usize| -> Vec3 {
        if j < n {
            pieces[j].base.eval(pieces[j].t0)
        } else {
            pieces[n - 1].base.eval(pieces[n - 1].t1)
        }
    };
    let (mut vb, mut vt, mut rails): (Vec<VertexId>, Vec<VertexId>, Vec<EdgeId>) = (vec![], vec![], vec![]);
    for j in 0..nj {
        let p = joint(j);
        let (pb, pt) = (p + up * b0, p + up * b1);
        let (x, y) = (b.add_vertex(pb), b.add_vertex(pt));
        rails.push(b.add_edge(Curve::line_through(pb, pt), 0.0, hgt, x, y));
        vb.push(x);
        vt.push(y);
    }
    for (k, pc) in pieces.iter().enumerate() {
        let next = (k + 1) % nj;
        let bottom = b.add_edge(lift(&pc.base, up * b0), pc.t0, pc.t1, vb[k], vb[next]);
        let top = b.add_edge(lift(&pc.base, up * b1), pc.t0, pc.t1, vt[k], vt[next]);
        let f = b.add_face(shell, pc.surface.clone(), pc.sense, FaceName::other(feature, "W"));
        let lp = b.add_loop(f);
        let (u_start, u_end) = (pc.k * pc.t0 + pc.c, pc.k * pc.t1 + pc.c);
        b.add_coedge(lp, bottom, false, Some(Curve2::Line { o: Vec2::new(pc.c, b0), d: Vec2::new(pc.k, 0.0) }));
        b.add_coedge(lp, rails[next], false, Some(Curve2::Line { o: Vec2::new(u_end, b0), d: Vec2::new(0.0, sgn) }));
        b.add_coedge(lp, top, true, Some(Curve2::Line { o: Vec2::new(pc.c, b1), d: Vec2::new(pc.k, 0.0) }));
        b.add_coedge(lp, rails[k], true, Some(Curve2::Line { o: Vec2::new(u_start, b0), d: Vec2::new(0.0, sgn) }));
    }
    if n > 1 {
        b.number_split_faces();
    }
    Some(b)
}

/// The independent checks (see the module notes).
#[allow(clippy::too_many_arguments)]
fn check(body: &Body, pieces: &[Piece], path: &Curve, u: (f64, f64), profile: &Curve, v: (f64, f64), up: Vec3, raw: &[(Curve, f64, f64)], o0: Vec3, hgt: f64, tol: f64) -> bool {
    let faces: Vec<FaceId> = body.face_ids().collect();
    if faces.len() != pieces.len() {
        return false;
    }
    // areas against the closed forms
    for (&f, pc) in faces.iter().zip(pieces) {
        let area = ck_topo::mass::face_integral::<1>(body, f, 2, &|_, nn| [nn.len()])[0].abs();
        let want = pc.width * hgt;
        if !((area - want).abs() <= 1e-7 * want + 1e-12) {
            return false;
        }
    }
    // clean faces (less what every open sheet has)
    let issues: Vec<_> = ck_check::validate(body, tol)
        .into_iter()
        .filter(|i| !matches!(i.code, "SHELL_OPEN" | "EULER" | "VOLUME_NONPOSITIVE" | "SOLID_MULTIPLE_OUTERS"))
        .collect();
    if !issues.is_empty() {
        return false;
    }
    // the definition's points on the faces built for them, with the same normal
    let Ok(sw) = SweepSurface::new(profile.clone(), path.clone(), SweepLaw::Up(up), u, v) else { return false };
    let proc_s = Surface::Sweep(Box::new(sw));
    let locate = |uu: f64| -> (usize, f64) {
        match path {
            Curve::Composite(cc) => cc.locate(uu),
            _ => (0, uu),
        }
    };
    let scale = 1.0 + o0.len();
    let (ni, nj) = (8 * raw.len(), 4);
    for i in 0..=ni {
        let uu = u.0 + (u.1 - u.0) * i as f64 / ni as f64;
        let (k, t) = locate(uu);
        let Some(pc) = pieces.get(k) else { return false };
        // the piece's own parameter on its base curve: lines are rebuilt from 0 along their length
        let tb = match &raw[k].0 {
            Curve::Line { .. } => raw[k].0.eval(raw[k].1).dist(raw[k].0.eval(t)),
            _ => t,
        };
        for j in 0..=nj {
            let vv = v.0 + (v.1 - v.0) * j as f64 / nj as f64;
            let h = (profile.eval(vv) - o0).dot(up);
            let p = proc_s.eval(uu, vv);
            let (fu, fv) = (pc.k * tb + pc.c, h);
            let q = pc.surface.eval(fu, fv);
            if !(p.dist(q) <= 10.0 * tol + 1e-12 * scale) {
                return false;
            }
            let (du, dv) = proc_s.partials(uu, vv);
            let np = du.cross(dv);
            let nf = pc.surface.normal(fu, fv) * if pc.sense { 1.0 } else { -1.0 };
            if !(np.dot(nf) > 0.0) {
                return false;
            }
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn rot() -> (Vec3, Vec3, Vec3) {
        let x = Vec3::new(0.6, 0.8, 0.0);
        let y = Vec3::new(-0.224, 0.168, 0.96);
        (x, y, x.cross(y))
    }

    /// The corpus cases: a segment of height `h` centred on a plane path, (a) round a whole circle of radius `r` as two
    /// half arcs, (b) along a line of `l` then a quarter turn of radius `r` to the left; at a pose and a scale.
    #[test]
    fn band_is_exact_and_other_paths_are_left_alone() {
        for (s, o) in [(1.0, Vec3::ZERO), (1.0, Vec3::new(1e5, -2e5, 5e4)), (0.01, Vec3::ZERO), (1000.0, Vec3::ZERO), (0.01, Vec3::new(1e5, -2e5, 5e4))] {
            for (ex, ey, ez) in [(Vec3::X, Vec3::Y, Vec3::Z), rot()] {
                let at = |x: f64, y: f64| o + ex * (x * s) + ey * (y * s);
                let arc = |c: (f64, f64), r: f64, a0: f64, a1: f64| {
                    let cf = Frame { o: at(c.0, c.1), x: ex, y: ey, z: ez };
                    (Curve::Circle { frame: cf, r: r * s }, a0, a1)
                };
                // (a) band: radius 20, height 10
                let path = Curve::composite(vec![arc((0.0, 0.0), 20.0, 0.0, PI), arc((0.0, 0.0), 20.0, PI, 2.0 * PI)], 1e-9).unwrap();
                let (u0, u1) = match &path {
                    Curve::Composite(cc) => cc.range(),
                    _ => unreachable!(),
                };
                let p0 = at(20.0, 0.0);
                let prof = Curve::line_through(p0 - ez * (5.0 * s), p0 + ez * (5.0 * s));
                let b = build("F5", &path, (u0, u1), &prof, (0.0, 10.0 * s), ez, 1e-6).expect("band");
                assert_eq!(b.num_faces(), 2);
                let area: f64 = b.face_ids().map(|f| ck_topo::mass::face_integral::<1>(&b, f, 2, &|_, n| [n.len()])[0].abs()).sum();
                let want = 2.0 * PI * 20.0 * 10.0 * s * s;
                assert!((area - want).abs() <= 1e-8 * want, "band scale {s}: {area} vs {want}");
                // (b) a line then a quarter turn, (c) an S-bend, (d) three half turns: left to the procedural sweep
                let path = Curve::composite(
                    vec![(Curve::line_through(at(0.0, 0.0), at(30.0, 0.0)), 0.0, 30.0 * s), arc((30.0, 15.0), 15.0, -PI / 2.0, 0.0)],
                    1e-9,
                )
                .unwrap();
                let (u0, u1) = match &path {
                    Curve::Composite(cc) => cc.range(),
                    _ => unreachable!(),
                };
                let p0 = at(0.0, 0.0);
                let prof = Curve::line_through(p0 - ez * (10.0 * s), p0 + ez * (10.0 * s));
                assert!(build("F5", &path, (u0, u1), &prof, (0.0, 20.0 * s), ez, 1e-6).is_none());
                let right = |c: (f64, f64), r: f64, a0: f64, a1: f64| {
                    let cf = Frame { o: at(c.0, c.1), x: ex, y: -ey, z: -ez };
                    (Curve::Circle { frame: cf, r: r * s }, a0, a1)
                };
                // left about (0, 15) from (0, 0) to (15, 15), then right about (30, 15) from (15, 15) to (30, 30)
                let path = Curve::composite(vec![arc((0.0, 15.0), 15.0, -PI / 2.0, 0.0), right((30.0, 15.0), 15.0, PI, 3.0 * PI / 2.0)], 1e-6).unwrap();
                let (u0, u1) = match &path {
                    Curve::Composite(cc) => cc.range(),
                    _ => unreachable!(),
                };
                let prof = Curve::line_through(p0 - ez * (5.0 * s), p0 + ez * (5.0 * s));
                assert!(build("F5", &path, (u0, u1), &prof, (0.0, 10.0 * s), ez, 1e-6).is_none());
                if let Ok(path) = Curve::composite(vec![arc((0.0, 0.0), 20.0, 0.0, PI), arc((0.0, 0.0), 20.0, PI, 2.0 * PI), arc((0.0, 0.0), 20.0, 0.0, PI)], 1e-6) {
                    let (u0, u1) = match &path {
                        Curve::Composite(cc) => cc.range(),
                        _ => unreachable!(),
                    };
                    let q0 = at(20.0, 0.0);
                    let prof = Curve::line_through(q0 - ez * (5.0 * s), q0 + ez * (5.0 * s));
                    assert!(build("F5", &path, (u0, u1), &prof, (0.0, 10.0 * s), ez, 1e-6).is_none());
                }
            }
        }
    }
}
