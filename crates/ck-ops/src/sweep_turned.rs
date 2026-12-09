//! `sweep_turned`: the exact sweep of a round body turned (no rise) about an axis parallel to its own.
//!
//! Family built: a solid of revolution about an axis `B` parallel to the turn axis `A` and clear of it (distance `d` larger than
//! the body's largest radius), whose every slice square to `B` is one disc (its faces: cylinders, cones, spheres and tori about
//! `B` that each go all the way round, and flat ends and steps square to `B`): drums, cones, balls, drills, ball- or dome-ended
//! mills, rounded drums. Also half of such a body, cut by the plane through `A` and `B`.
//!
//! Why it is exact: in cylindrical coordinates `(r, phi, t)` about `A`, a circle about `A` meets a disc centred off `A` in one arc
//! `[-b, b]` about the half-plane `H` through `B` (or a half disc cut by `H` in `[-b, 0]` or `[0, b]`), so the turn by `theta`
//! carries it over `[-b, b + theta]` = the arc itself, the half-plane sweep `[0, theta]` and the arc turned by `theta`. Hence
//!
//! ```text
//!     swept(S) = (half of S behind H)  union  revolve(S cap H, 0..theta)  union  (half of S ahead of H, turned by theta)
//! ```
//!
//! and the pieces meet only along their flat faces in `H` and in `H` turned. A whole turn is the revolve alone. Its volume is
//! `vol S + theta 2 d int R dt` (the section `S cap H` has first moment `2 d int R dt` about `A`) and its area is
//! `area S + 2 theta d L`, `L` the length of the half profile of `S` about `B` (its meridian, its steps and its end radii);
//! a whole turn is `4 pi d int R dt` and `4 pi d L` (Pappus).
//!
//! Checked rather than trusted: the profile `R(t)` is read from the faces (each face's band matched to its own area), and
//! taken only when `vol S = pi int R^2 dt` (half of it for a half body, whose first moment across the cut must also be
//! `-(2/3) int R^3 dt`, which only the half on that side has). The swept solid is returned only when it is a valid closed
//! solid whose volume and area are the closed forms above and that holds the body's corners (and axis) at the start, the middle
//! and the end of the turn. Anything else is refused with the reason (`refusal`).

use crate::boolean::{boolean, Op};
use crate::sweep::Motion;
use crate::sweep_solid::{SweepSolidError, SweptSolid};
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::{Body, FaceId, FaceName, Role};
use ck_topo::make::{Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::f64::consts::{PI, TAU};

const HINT: &str = "sweepBody turns exactly a solid of revolution whose axis is parallel to the turn axis and clear of it, each slice across its axis one disc (a drum, a cone, a ball, a drill, a ball- or dome-ended mill), or half of one cut through both axes; build another turned sweep from a sketch with revolve, or split the body into such pieces and combine their sweeps";
const HINT_SCREW: &str = "a round body is swept exactly only by a plain turn about a parallel axis; for a screw build the groove from a sketch swept along a helix";
const NOT_DISC: &str = "a slice of the body square to its axis is not one disc (the body is a ring, hollow or recessed), so a circle about the turn axis can meet it in two arcs whose sweeps run into one another; that is not built";
const HINT_OVERLAP: &str = "turn by less, so the end of the turn stays clear of its start, or by a whole revolution";

/// How the profile radius `R(t)` runs over one band of heights.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Kind {
    /// A line from radius `ra` at `ta` to `rb` at `tb` (cylinder, cone).
    Line { ra: f64, rb: f64 },
    /// `R(t) = big + s sqrt(m^2 - (t - c)^2)` (sphere: `big = 0`, `s = 1`; torus about `B`).
    Circ { big: f64, s: f64, c: f64, m: f64 },
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Piece {
    ta: f64,
    tb: f64,
    kind: Kind,
}

impl Piece {
    fn r(&self, t: f64) -> f64 {
        match self.kind {
            Kind::Line { ra, rb } => {
                let h = self.tb - self.ta;
                if h.abs() < 1e-300 {
                    ra
                } else {
                    ra + (rb - ra) * (t - self.ta) / h
                }
            }
            Kind::Circ { big, s, c, m } => big + s * (m * m - (t - c) * (t - c)).max(0.0).sqrt(),
        }
    }
    /// `(int R, int R^2, int R^3, meridian length, area of the full band of revolution)` over the band.
    fn integrals(&self) -> (f64, f64, f64, f64, f64) {
        let h = self.tb - self.ta;
        match self.kind {
            Kind::Line { ra, rb } => {
                let len = (h * h + (rb - ra) * (rb - ra)).sqrt();
                (h * (ra + rb) / 2.0, h * (ra * ra + ra * rb + rb * rb) / 3.0, h * (ra + rb) * (ra * ra + rb * rb) / 4.0, len, PI * (ra + rb) * len)
            }
            Kind::Circ { big, s, c, m } => {
                let cl = |u: f64| (u / m).clamp(-1.0, 1.0);
                let sq = |u: f64| (m * m - u * u).max(0.0).sqrt();
                let g = |u: f64| (u * sq(u) + m * m * cl(u).asin()) / 2.0;
                let hh = |u: f64| u * (5.0 * m * m - 2.0 * u * u) * sq(u) / 8.0 + 3.0 * m.powi(4) / 8.0 * cl(u).asin();
                let (ua, ub) = (self.ta - c, self.tb - c);
                let s1 = g(ub) - g(ua);
                let s2 = m * m * (ub - ua) - (ub.powi(3) - ua.powi(3)) / 3.0;
                let s3 = hh(ub) - hh(ua);
                let ang = cl(ub).asin() - cl(ua).asin();
                let i1 = big * h + s * s1;
                let i2 = big * big * h + 2.0 * big * s * s1 + s2;
                let i3 = big.powi(3) * h + 3.0 * big * big * s * s1 + 3.0 * big * s2 + s * s3;
                (i1, i2, i3, m * ang.abs(), TAU * m * (big * ang + s * (ub - ua)).abs())
            }
        }
    }
    /// The largest radius over the band, and the smallest.
    fn extremes(&self) -> (f64, f64) {
        let mut v = vec![self.r(self.ta), self.r(self.tb)];
        if let Kind::Circ { c, .. } = self.kind {
            if c > self.ta && c < self.tb {
                v.push(self.r(c));
            }
        }
        (v.iter().copied().fold(f64::NEG_INFINITY, f64::max), v.iter().copied().fold(f64::INFINITY, f64::min))
    }
}

/// A body of the family, read off its faces (see the module doc).
#[derive(Debug, Clone)]
struct Model {
    /// A point of the turn axis (heights `t` are measured from it along `a`), the unit axis, the unit direction from the turn axis to
    /// the body's axis, and their distance.
    o: Vec3,
    a: Vec3,
    ex: Vec3,
    d: f64,
    pieces: Vec<Piece>,
    /// `None` for a whole body; for a half body, whether it lies behind the plane through both axes (the turn carries it into it).
    half_behind: Option<bool>,
    rmax: f64,
    int_r: f64,
    /// The half profile's length about `B`: the meridian, its steps and its end radii.
    plen: f64,
    plain_drum: bool,
}

fn fmt_unsupported(detail: String, hint: &str) -> SweepSolidError {
    SweepSolidError::Unsupported { detail, hint: hint.to_string() }
}

/// The heights (along `a` from `o`) of the sample points of the edges bounding face `f`, as (lowest, highest).
fn edge_heights(b: &Body, f: FaceId, o: Vec3, a: Vec3) -> Option<(f64, f64)> {
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for &l in &b.face(f).loops {
        for &c in &b.lp(l).coedges {
            let ed = b.edge(b.coedge(c).edge);
            for p in ed.curve.sample(ed.t0, ed.t1, 8) {
                let t = (p - o).dot(a);
                lo = lo.min(t);
                hi = hi.max(t);
            }
        }
    }
    (lo <= hi).then_some((lo, hi))
}

/// The body's round faces as profile pieces about one axis parallel to `a`, or why the body is not of the family.
fn read_model(body: &Body, o: Vec3, a: Vec3) -> Result<Model, String> {
    let faces: Vec<FaceId> = body.face_ids().collect();
    // (face, kind template: the radius law with the heights to be fixed, the candidate bands)
    struct Round {
        name: String,
        law: Law,
        lohi: Option<(f64, f64)>,
        area: f64,
    }
    #[derive(Clone, Copy)]
    enum Law {
        Line { t0: f64, r0: f64, slope: f64 },
        Circ { big: f64, c: f64, m: f64, sphere: bool },
    }
    let mut rounds: Vec<Round> = vec![];
    let mut cuts: Vec<(String, Vec3, Vec3)> = vec![];
    let mut axis_pt: Option<Vec3> = None;
    let mut size: f64 = 1.0;
    let on_axis = |name: &str, p: Vec3, axis_pt: &mut Option<Vec3>, size: f64| -> Result<(), String> {
        let q = p - a * (p - o).dot(a);
        match axis_pt {
            None => {
                *axis_pt = Some(q);
                Ok(())
            }
            Some(w) if (q - *w).len() <= 1e-7 * size.max((q - o).len()) => Ok(()),
            Some(_) => Err(format!("the body's round faces are not about one axis parallel to the turn axis (face {name} is about another)")),
        }
    };
    for &f in &faces {
        let name = body.face_id_str(f);
        let face = body.face(f);
        let kind = face.surface.kind();
        let tilted = || format!("face {name} is a {kind} whose axis is tilted or skew to the turn axis: the envelope it sweeps has a section that is no line or circle, which is not built exactly");
        match &face.surface {
            Surface::Plane { frame } => {
                let n = frame.z.normalize();
                if n.cross(a).len() < 1e-9 {
                    continue;
                }
                if n.dot(a).abs() < 1e-9 {
                    let n_out = if face.sense { n } else { -n };
                    cuts.push((name, frame.o, n_out));
                    continue;
                }
                return Err(format!("face {name} is a plane tilted to the turn axis, so the body is no solid of revolution about an axis parallel to it"));
            }
            Surface::Cylinder { frame, r } => {
                if frame.z.normalize().cross(a).len() > 1e-9 {
                    return Err(tilted());
                }
                size = size.max(*r);
                on_axis(&name, frame.o, &mut axis_pt, size)?;
                rounds.push(Round { name, law: Law::Line { t0: 0.0, r0: *r, slope: 0.0 }, lohi: edge_heights(body, f, o, a), area: 0.0 });
            }
            Surface::Cone { frame, r, semi_angle } => {
                let z = frame.z.normalize();
                if z.cross(a).len() > 1e-9 {
                    return Err(tilted());
                }
                size = size.max(r.abs());
                on_axis(&name, frame.o, &mut axis_pt, size)?;
                let sg = z.dot(a).signum();
                rounds.push(Round {
                    name,
                    law: Law::Line { t0: (frame.o - o).dot(a), r0: *r, slope: sg * semi_angle.tan() },
                    lohi: edge_heights(body, f, o, a),
                    area: 0.0,
                });
            }
            Surface::Sphere { frame, r } => {
                size = size.max(*r);
                on_axis(&name, frame.o, &mut axis_pt, size)?;
                rounds.push(Round { name, law: Law::Circ { big: 0.0, c: (frame.o - o).dot(a), m: *r, sphere: true }, lohi: edge_heights(body, f, o, a), area: 0.0 });
            }
            Surface::Torus { frame, major, minor } => {
                if frame.z.normalize().cross(a).len() > 1e-9 {
                    return Err(tilted());
                }
                size = size.max(major + minor);
                on_axis(&name, frame.o, &mut axis_pt, size)?;
                rounds.push(Round {
                    name,
                    law: Law::Circ { big: *major, c: (frame.o - o).dot(a), m: *minor, sphere: false },
                    lohi: edge_heights(body, f, o, a),
                    area: 0.0,
                });
            }
            _ => return Err(format!("face {name} is a {kind}: only planes, cylinders, cones, spheres and tori are turned exactly")),
        }
    }
    let Some(q) = axis_pt else { return Err("the body has no round face".into()) };
    let w = q - o;
    let d = w.len();
    if d <= 1e-9 * size {
        return Err("the body is a solid of revolution about the turn axis itself, so turning it sweeps nothing beyond the body".into());
    }
    let ex = w * (1.0 / d);
    let fwd = a.cross(ex);
    // a cut plane must hold both axes, all on one plane facing one way
    let mut half_behind = None;
    if let Some((_, p0, n0)) = cuts.first() {
        for (name, p, n) in &cuts {
            if n.dot(ex).abs() > 1e-9 || (*p - o).dot(*n).abs() > 1e-7 * size.max(d) || (*n - *n0).len() > 1e-9 || (*p - *p0).dot(*n0).abs() > 1e-7 * size.max(d) {
                return Err(format!("face {name} is a flat face along the body's axis that is not the plane through the body's axis and the turn axis"));
            }
        }
        // the body lies on the side the cut faces face away from; ahead of the plane is +fwd
        half_behind = Some(n0.dot(fwd) > 0.0);
    }
    let frac = if half_behind.is_some() { 0.5 } else { 1.0 };
    let pb = o + ex * d;
    let all_m = ck_topo::mass::faces_moments(body, &faces, pb);
    for (k, &f) in faces.iter().filter(|&&f| !matches!(body.face(f).surface, Surface::Plane { .. })).enumerate() {
        rounds[k].area = ck_topo::mass::faces_moments(body, &[f], pb).area;
    }
    // candidate bands of each round face, matched to the face's own area
    let mut cands: Vec<Vec<Piece>> = vec![];
    for rd in &rounds {
        let mut bands: Vec<(f64, f64)> = vec![];
        let mut kinds: Vec<Box<dyn Fn(f64, f64) -> Option<Piece>>> = vec![];
        match rd.law {
            Law::Line { t0, r0, slope } => {
                let Some((lo, hi)) = rd.lohi else { return Err(format!("face {} has no edges", rd.name)) };
                bands.push((lo, hi));
                if slope.abs() > 1e-12 {
                    let apex = t0 - r0 / slope;
                    bands.push((lo.min(apex), hi.max(apex)));
                }
                let rr = move |t: f64| r0 + slope * (t - t0);
                kinds.push(Box::new(move |ta, tb| Some(Piece { ta, tb, kind: Kind::Line { ra: rr(ta), rb: rr(tb) } })));
            }
            Law::Circ { big, c, m, sphere } => {
                let (top, bot) = (c + m, c - m);
                match rd.lohi {
                    Some((lo, hi)) => {
                        bands.extend([(lo, hi), (lo, top), (bot, hi), (bot, top)]);
                    }
                    None if sphere => bands.push((bot, top)),
                    // a whole ring: its slices are annuli or pairs of discs
                    None => return Err(NOT_DISC.into()),
                }
                for s in if sphere { vec![1.0] } else { vec![1.0, -1.0] } {
                    kinds.push(Box::new(move |ta, tb| Some(Piece { ta, tb, kind: Kind::Circ { big, s, c, m } })));
                }
            }
        }
        let mut ok = vec![];
        for &(ta, tb) in &bands {
            if !(tb - ta > 1e-9 * size) {
                continue;
            }
            for mk in &kinds {
                let Some(p) = mk(ta, tb) else { continue };
                let (_, rmin) = p.extremes();
                if rmin < -1e-9 * size {
                    continue;
                }
                let want = frac * p.integrals().4;
                if (rd.area - want).abs() <= 1e-6 * want.max(1e-12) && !ok.contains(&p) {
                    ok.push(p);
                }
            }
        }
        if ok.is_empty() {
            return Err(format!(
                "face {} does not go all the way round its axis between its rims (or only half way, cut through both axes), so the body is not a solid of revolution this turn builds",
                rd.name
            ));
        }
        cands.push(ok);
    }
    // the bands must tile the body's height, and the slices they bound must be discs: vol S = pi int R^2 (half of it for a half body)
    let total: usize = cands.iter().map(|c| c.len()).product();
    if total > 4096 {
        return Err("the body has too many round faces to read its profile".into());
    }
    let mut found: Vec<Vec<Piece>> = vec![];
    for mut code in 0..total {
        let mut ps: Vec<Piece> = cands.iter().map(|c| {
            let p = c[code % c.len()];
            code /= c.len();
            p
        }).collect();
        ps.sort_by(|x, y| x.ta.total_cmp(&y.ta));
        if ps.windows(2).any(|w| (w[0].tb - w[1].ta).abs() > 1e-7 * size) {
            continue;
        }
        let i2: f64 = ps.iter().map(|p| p.integrals().1).sum();
        if (all_m.volume - frac * PI * i2).abs() <= 1e-7 * all_m.volume.abs() {
            found.push(ps);
        }
    }
    let ps = match found.len() {
        0 => return Err(NOT_DISC.into()),
        1 => found.remove(0),
        _ => return Err("the body's profile cannot be read from its faces unambiguously".into()),
    };
    let (mut rmax, mut int_r, mut i3, mut plen) = (0.0f64, 0.0, 0.0, 0.0);
    for (k, p) in ps.iter().enumerate() {
        let (i1, _, j3, len, _) = p.integrals();
        int_r += i1;
        i3 += j3;
        plen += len;
        rmax = rmax.max(p.extremes().0);
        // a step between bands is a flat ring of the profile
        if k + 1 < ps.len() {
            plen += (p.r(p.tb) - ps[k + 1].r(ps[k + 1].ta)).abs();
        }
    }
    plen += ps[0].r(ps[0].ta).abs() + ps.last().map_or(0.0, |p| p.r(p.tb).abs());
    let scale = all_m.volume.abs() * rmax.max(1e-9);
    match half_behind {
        None => {
            // the centroid is on the body's axis
            let across = all_m.first - a * all_m.first.dot(a);
            if across.len() > 1e-7 * scale {
                return Err("the body's centre of mass is off its axis, so it is no solid of revolution".into());
            }
        }
        Some(_) => {
            // only the half on the far side of the cut from its faces' normal has first moment -(2/3) int R^3 across the cut
            let n = cuts[0].2;
            let got = all_m.first.dot(n);
            if (got + 2.0 / 3.0 * i3).abs() > 1e-7 * scale {
                return Err("the body is not half a solid of revolution cut through its axis".into());
            }
        }
    }
    if d <= rmax * (1.0 + 1e-9) + 1e-9 * size {
        return Err("the turn axis passes through the body (or touches it): near the axis the turn carries some points round past their own start, which is not built".into());
    }
    let plain_drum = half_behind.is_none() && ps.len() == 1 && matches!(ps[0].kind, Kind::Line { ra, rb } if (ra - rb).abs() < 1e-12);
    Ok(Model { o, a, ex, d, pieces: ps, half_behind, rmax, int_r, plen, plain_drum })
}

/// The right-hand side of the profile, upward, at `x = x0 + R(t)`; with `left`, the left side `x = x0 - R(t)`, downward.
fn side(m: &Model, x0: f64, left: bool, tag: &str, segs: &mut Vec<ProfileSeg>) {
    let sg = if left { -1.0 } else { 1.0 };
    let pt = |r: f64, t: f64| Vec2::new(x0 + sg * r, t);
    let push = |s: ProfileSeg, segs: &mut Vec<ProfileSeg>| {
        if s.start().dist(s.end()) > 1e-12 {
            segs.push(s);
        }
    };
    let n = m.pieces.len();
    let order: Vec<usize> = if left { (0..n).rev().collect() } else { (0..n).collect() };
    for (j, &k) in order.iter().enumerate() {
        let p = m.pieces[k];
        let tg = format!("{tag}{k}");
        let (lo, hi) = (pt(p.r(p.ta), p.ta), pt(p.r(p.tb), p.tb));
        let (from, to) = if left { (hi, lo) } else { (lo, hi) };
        let seg = match p.kind {
            Kind::Line { .. } => ProfileSeg::line(&tg, from, to),
            Kind::Circ { big, s, c, .. } => {
                let ctr = Vec2::new(x0 + sg * big, c);
                // a convex band (s > 0) runs counter-clockwise up the right side and down the left
                if s > 0.0 {
                    ProfileSeg::arc(&tg, ctr, from, to)
                } else {
                    ProfileSeg::arc(&tg, ctr, to, from).reversed()
                }
            }
        };
        push(seg, segs);
        // the step to the next band
        if j + 1 < n {
            let q = m.pieces[order[j + 1]];
            let (t, ra, rb) = if left { (p.ta, p.r(p.ta), q.r(q.tb)) } else { (p.tb, p.r(p.tb), q.r(q.ta)) };
            if (ra - rb).abs() > 1e-12 {
                push(ProfileSeg::line(&format!("{tag}s{k}"), pt(ra, t), pt(rb, t)), segs);
            }
        }
    }
}

/// The profile about the body's axis (`x = R(t)` and the axis), on a frame at the body's axis.
fn half_profile(m: &Model, frame: Frame) -> Profile {
    half_at(m, frame, 0.0, false)
}

/// The part of the profile on one side of the body's axis, at `x = x0` on `frame`: `x0 + R(t)` (or `x0 - R(t)` with `left`) and the
/// axis.
fn half_at(m: &Model, frame: Frame, x0: f64, left: bool) -> Profile {
    let mut segs = vec![];
    let (p0, p1) = (m.pieces[0], *m.pieces.last().unwrap());
    let (tlo, thi) = (p0.ta, p1.tb);
    let (r0, r1) = (p0.r(tlo), p1.r(thi));
    let sg = if left { -1.0 } else { 1.0 };
    if !left {
        if r0 > 1e-12 {
            segs.push(ProfileSeg::line("lo", Vec2::new(x0, tlo), Vec2::new(x0 + r0, tlo)));
        }
        side(m, x0, false, "m", &mut segs);
        if r1 > 1e-12 {
            segs.push(ProfileSeg::line("hi", Vec2::new(x0 + r1, thi), Vec2::new(x0, thi)));
        }
        segs.push(ProfileSeg::line("ax", Vec2::new(x0, thi), Vec2::new(x0, tlo)));
    } else {
        if r1 > 1e-12 {
            segs.push(ProfileSeg::line("hi", Vec2::new(x0, thi), Vec2::new(x0 + sg * r1, thi)));
        }
        side(m, x0, true, "n", &mut segs);
        if r0 > 1e-12 {
            segs.push(ProfileSeg::line("lo", Vec2::new(x0 + sg * r0, tlo), Vec2::new(x0, tlo)));
        }
        segs.push(ProfileSeg::line("ax", Vec2::new(x0, tlo), Vec2::new(x0, thi)));
    }
    Profile::new(frame, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized()
}

/// The section of the body by the half-plane through both axes, on a frame at the turn axis (`x` = distance from it).
fn section(m: &Model, frame: Frame) -> Profile {
    let mut segs = vec![];
    let (p0, p1) = (m.pieces[0], *m.pieces.last().unwrap());
    let (tlo, thi) = (p0.ta, p1.tb);
    let (r0, r1) = (p0.r(tlo), p1.r(thi));
    let d = m.d;
    if r0 > 1e-12 {
        segs.push(ProfileSeg::line("lo", Vec2::new(d - r0, tlo), Vec2::new(d + r0, tlo)));
    }
    side(m, d, false, "o", &mut segs);
    if r1 > 1e-12 {
        segs.push(ProfileSeg::line("hi", Vec2::new(d + r1, thi), Vec2::new(d - r1, thi)));
    }
    side(m, d, true, "i", &mut segs);
    Profile::new(frame, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized()
}

/// Every face of `b` renamed `<feature>.S.<prefix>_<old tag>`.
fn rename(b: &mut Body, feature: &str, prefix: &str) {
    for f in b.faces.iter_mut() {
        let n = &f.name;
        let own = match &n.role {
            Role::Side(e) => e.clone(),
            Role::Cap(k) => format!("C{k}"),
            _ => n.id().replace(['.', '~'], "_"),
        };
        f.name = FaceName::side(feature, &format!("{prefix}_{own}"));
    }
}

/// Faces whose id repeats an earlier one get `_2`, `_3`, ...
fn dedupe(b: &mut Body, feature: &str) {
    let mut seen: std::collections::HashMap<String, u32> = std::collections::HashMap::new();
    let ids: Vec<FaceId> = b.face_ids().collect();
    for f in ids {
        let id = b.face_id_str(f);
        let k = seen.entry(id.clone()).or_insert(0);
        *k += 1;
        if *k > 1 {
            b.faces[f.idx()].name = FaceName::side(feature, &format!("{}_{k}", id.replace(['.', '~'], "_")));
        }
    }
}

fn volume(b: &Body) -> f64 {
    ck_topo::mass::signed_volume(b, &b.face_ids().collect::<Vec<FaceId>>())
}

/// The candidate is a valid closed solid of the closed-form volume and area that holds the body's corners and axis points at the
/// start, the middle and the end of the turn.
fn verify(out: &Body, body: &Body, m: &Model, angle: f64, want_v: f64, want_a: f64, tol: f64) -> Result<(), String> {
    let issues = ck_topo::check::check(out, tol);
    if !issues.is_empty() {
        return Err(format!("the result is not a valid closed solid ({} problems)", issues.len()));
    }
    let all: Vec<FaceId> = out.face_ids().collect();
    let mp = ck_topo::mass::faces_moments(out, &all, m.o);
    if (mp.volume - want_v).abs() > 1e-7 * want_v.abs() {
        return Err(format!("the result's volume {:.9} is not the closed form {want_v:.9}", mp.volume));
    }
    if (mp.area - want_a).abs() > 1e-6 * want_a.abs() {
        return Err(format!("the result's area {:.9} is not the closed form {want_a:.9}", mp.area));
    }
    let (bl, bh) = out.bbox();
    let near = 1e-3 * (bh - bl).len();
    let mut pts: Vec<Vec3> = body.vertex_ids().map(|v| body.vertex(v).p).collect();
    let (tlo, thi) = (m.pieces[0].ta, m.pieces.last().unwrap().tb);
    for k in 1..4 {
        let t = tlo + (thi - tlo) * k as f64 / 4.0;
        let r = m.pieces.iter().find(|p| t >= p.ta && t <= p.tb).map_or(0.0, |p| p.r(t));
        let back = match m.half_behind {
            Some(true) => -0.5,
            Some(false) => 0.5,
            None => 0.0,
        };
        pts.push(m.o + m.ex * m.d + m.a * t + m.a.cross(m.ex) * (back * r));
    }
    for s in [0.0, 0.5, 1.0] {
        let x = ck_topo::make::revolve::rotation(m.o, m.a, angle * s);
        for &p in &pts {
            let q = x.apply_point(p);
            if matches!(ck_topo::region::classify(out, q, near), ck_topo::region::Containment::Outside) {
                return Err(format!("a point of the body at {:.0}% of the turn, ({:.4}, {:.4}, {:.4}), is outside the result", s * 100.0, q.x, q.y, q.z));
            }
        }
    }
    Ok(())
}

fn unite(a: &Body, b: &Body, tol: f64) -> Result<Body, String> {
    let o = boolean(a, b, Op::Union, tol)?;
    if let Some(m) = o.mismatch {
        return Err(format!("the union's {} {:.6} is outside {:.6} to {:.6}", m.what, m.got, m.expected_min, m.expected_max));
    }
    Ok(o.body)
}

fn build(feature: &str, body: &Body, m: &Model, angle: f64, tol: f64) -> Result<SweptSolid, SweepSolidError> {
    let failed = |e: String| SweepSolidError::Failed(e);
    let (o, a, ex) = (m.o, m.a, m.ex);
    let at_a = Frame { o, x: ex, y: a, z: ex.cross(a) };
    let sec = section(m, at_a);
    let whole_turn = angle >= TAU - 1e-9;
    if whole_turn {
        let want_v = 2.0 * TAU * m.d * m.int_r;
        let want_a = 2.0 * TAU * m.d * m.plen;
        let mut out = ck_topo::make::revolve::revolve(feature, &sec, o, a, 0.0, TAU).map_err(|e| failed(format!("the turned section could not be built: {e}")))?;
        rename(&mut out, feature, "T");
        dedupe(&mut out, feature);
        verify(&out, body, m, angle, want_v, want_a, tol).map_err(failed)?;
        let v = volume(&out);
        return Ok(SweptSolid { body: out, pieces: vec![v] });
    }
    // the end of the turn must stay clear of its start
    let width = (m.rmax / m.d).clamp(-1.0, 1.0).asin() * if m.half_behind.is_some() { 1.0 } else { 2.0 };
    if angle + width > TAU - 1e-9 {
        return Err(fmt_unsupported(
            format!("the turn of {:.1} degrees carries the body round into its own start (it spans {:.1} degrees about the turn axis), which is not built", angle.to_degrees(), width.to_degrees()),
            HINT_OVERLAP,
        ));
    }
    let all: Vec<FaceId> = body.face_ids().collect();
    let mp = ck_topo::mass::faces_moments(body, &all, o);
    let want_v = mp.volume + angle * 2.0 * m.d * m.int_r;
    let want_a = mp.area + 2.0 * angle * m.d * m.plen;
    let revolve = |prof: &Profile, ax_o: Vec3, a0: f64, a1: f64, what: &str, prefix: &str| -> Result<Body, SweepSolidError> {
        let mut b = ck_topo::make::revolve::revolve(feature, prof, ax_o, a, a0, a1).map_err(|e| failed(format!("{what} could not be built: {e}")))?;
        rename(&mut b, feature, prefix);
        Ok(b)
    };
    let pb = o + ex * m.d;
    let hp = half_profile(m, Frame { o: pb, ..at_a });
    let end = ck_topo::make::revolve::rotation(o, a, angle);
    let mut ends: Vec<Body> = vec![];
    if m.half_behind != Some(false) {
        ends.push(revolve(&hp, pb, PI, TAU, "the body's trailing half", "B")?);
    }
    if m.half_behind != Some(true) {
        let mut front = revolve(&hp, pb, 0.0, PI, "the body's leading half", "E")?;
        front.transform(&end);
        ends.push(front);
    }
    // three ways to join: (1) the halves and the turned section, glued along the section's planes; (2) the same with the
    // section split along the body's axis, so every glued face meets one face of the same outline; (3) the body, the turned
    // section and the body at the end of the turn, which touch along the meridians where the turn holds the body's side still
    let mut ways: Vec<Vec<Body>> = vec![];
    let whole_sec = revolve(&sec, o, 0.0, angle, "the turned section", "T")?;
    ways.push(std::iter::once(whole_sec.clone()).chain(ends.iter().cloned()).collect());
    let outer = revolve(&half_at(m, at_a, m.d, false), o, 0.0, angle, "the outer half of the turned section", "T")?;
    let inner = revolve(&half_at(m, at_a, m.d, true), o, 0.0, angle, "the inner half of the turned section", "U")?;
    ways.push([outer, inner].into_iter().chain(ends.iter().cloned()).collect());
    let mut moved = body.clone();
    moved.transform(&end);
    for f in moved.faces.iter_mut() {
        f.name = FaceName::side(feature, &format!("E_{}", f.name.id().replace(['.', '~'], "_")));
    }
    ways.push(vec![body.clone(), whole_sec, moved]);
    let mut why = String::new();
    for parts in &ways {
        let n = parts.len();
        let orders: Vec<Vec<usize>> = match n {
            2 => vec![vec![0, 1], vec![1, 0]],
            3 => vec![vec![0, 1, 2], vec![1, 0, 2], vec![2, 0, 1], vec![1, 2, 0]],
            _ => vec![(0..n).collect(), vec![2, 0, 1, 3], vec![0, 2, 1, 3]],
        };
        for ord in orders {
            if ord.iter().any(|&k| k >= n) {
                continue;
            }
            let r = (|| -> Result<Body, String> {
                let mut out = parts[ord[0]].clone();
                for &k in &ord[1..] {
                    out = unite(&out, &parts[k], tol)?;
                }
                dedupe(&mut out, feature);
                verify(&out, body, m, angle, want_v, want_a, tol)?;
                Ok(out)
            })();
            match r {
                Ok(out) => {
                    let v = volume(&out);
                    return Ok(SweptSolid { body: out, pieces: vec![v] });
                }
                Err(e) if why.is_empty() => why = e,
                Err(_) => {}
            }
        }
    }
    Err(failed(format!("the turned body's pieces did not join into a solid that passes the checks: {why}")))
}

/// The exact sweep of a body of the family (module doc) turned without rise; `None` when the body is not of the family (or is a
/// plain drum turned at most half a turn, which `sweep_solid` builds as one extrusion), so the caller goes on as before.
pub fn turned_round(feature: &str, body: &Body, motion: Motion, tol: f64) -> Option<Result<SweptSolid, SweepSolidError>> {
    let Motion::Screw { o, a, angle, rise } = motion else { return None };
    if rise.abs() >= 1e-12 || angle <= 0.0 {
        return None;
    }
    let a = a.normalize();
    let m = read_model(body, o, a).ok()?;
    if m.plain_drum && angle <= PI + 1e-9 {
        return None;
    }
    let angle = angle.min(TAU);
    match build(feature, body, &m, angle, tol) {
        Err(SweepSolidError::Failed(_)) if m.plain_drum => None,
        r => Some(r),
    }
}

/// Why the round face `name` of `body` is not swept by this turn or screw: the specific reason.
pub fn refusal(body: &Body, name: &str, motion: Motion) -> SweepSolidError {
    let kind = body.face_ids().find(|&f| body.face_id_str(f) == name).map_or("curved face", |f| body.face(f).surface.kind());
    let Motion::Screw { o, a, rise, .. } = motion else {
        return fmt_unsupported(format!("face {name} is a {kind}, and a {kind} slid like this is not built"), HINT);
    };
    if rise.abs() >= 1e-12 {
        return fmt_unsupported(
            format!("face {name} is a {kind} carried along a screw: a round face under a screw sweeps a helical envelope, which is not built exactly"),
            HINT_SCREW,
        );
    }
    match read_model(body, o, a.normalize()) {
        Err(why) => fmt_unsupported(why, HINT),
        Ok(_) => fmt_unsupported(format!("face {name} is a {kind}, and a {kind} turned like this is not built"), HINT),
    }
}
