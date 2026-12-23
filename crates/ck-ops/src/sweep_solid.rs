//! `sweep_solid`: the solid a body fills while it moves rigidly (a slide, a turn or a screw).
//!
//! Construction: let `S` be the body and `F` its faces. A point `p = M(s) x` of the swept volume (`x` in `S`, `M(s)` the
//! motion up to parameter `s`) either lies in `S`, or the orbit of `x` leaves `S` at some boundary point `y` through a
//! face whose outward normal `n` has `n . velocity(y) > 0` (the orbit is carried rigidly, so `n . velocity` is the same
//! along the orbit), and then `p` lies on the orbit of `y`, hence in the sweep of that face. So
//!
//! ```text
//!     swept(S) = S  union  (the sweep of every face with n . velocity > 0 somewhere)
//! ```
//!
//! exactly, and every face sweep is a solid the planar-profile sweep already builds (`sweep_motion`: an oblique extrude
//! for a slide, a revolve or a screw for a turn). The union is the boolean of the kernel. (Adding the sweep of any part of
//! `S` keeps the set the same, since every point a part of the body passes through is in the swept volume.)
//!
//! Supported:
//! * slides of bodies whose faces are all planes (polyhedra, prisms, boxes, slabs with holes); a cylinder side that slides along
//!   its own axis (a tube pushed along its axis); a plain drum slid square to its axis; a ball slid (a capsule);
//! * turns and screws of bodies whose faces are all planes, each face moving only outward or only inward over the whole face
//!   (`n . velocity` keeps its sign across it); a rectangular face parallel to a plain turn (no rise) may straddle the foot of
//!   the axis, since it is swept exactly by splitting it there; a plain drum turned about an axis parallel to its own;
//! * a turn without rise of a full revolution or more is the full revolution.
//!
//! * a flat face whose `n . velocity` changes sign across it in a turn or a screw: `n . velocity` is affine over a flat face, so
//!   the body's face is first split along the line where it is zero (`split_straddling_faces`) and only the outward part is
//!   swept (`clip_positive`); the swept volume needs only the outward part of the boundary, and that part's sweep does not
//!   fold. The sweep then meets the body tangentially along that line, and the union there does not always close: it is then
//!   refused as `Failed`;
//! * the solids of revolution, balls and rings of `sweep_along` and `sweep_turned` (see those modules).
//!
//! Refused rather than guessed (`SweepSolidError::Unsupported`): any other curved face, a flat face across which the sign
//! change cannot be cut along one line, and a screw of more than four revolutions. A face the motion carries only along itself (a slide in its own plane, a turn within its own plane)
//! sweeps no volume and is skipped. A turn of more than half a turn is built as two halves united.
//!
//! Checked rather than trusted: the union of the body and the face sweeps is tried in several orders, and an order is taken
//! only when every boolean step passes its own volume check, the result is a valid closed solid, its volume lies within
//! `max(vol S, vol P_i) <= v <= vol S + sum vol P_i` of its pieces `P_i`, and the corners of the body at the start, the middle and
//! the end of the motion are in it or on it. Otherwise `SweepSolidError::Failed`.
//!
//! Names: the faces of the body keep theirs. Every face of the sweep of face `X` is `<feature>.S.<X>_<tag>` (`.` and `~` of `X`
//! written `_` and `p`), the tag naming the wall (`<neighbour face>` for a wall grown from an edge, `C0` / `C1` for the start and
//! end copies of `X`); the second half of a long turn prefixes `h2_` to the names it carries over. Names that would still repeat
//! (a face split by the union) get `_2`, `_3`, ... in face order.

use crate::boolean::{boolean, Op};
use crate::sweep::{sweep_motion, Motion};
use ck_geom::surface::Surface;
use ck_geom::Vec3;
use ck_topo::body::{Body, FaceId, FaceName, Role, VertexId};
use ck_geom::curve::Curve;
use ck_topo::make::{plane_pcurve, Profile, ProfileLoop, ProfileRegion, ProfileSeg};

/// Why the sweep of a body was not built.
#[derive(Debug, Clone, PartialEq)]
pub enum SweepSolidError {
    /// A body or motion this construction does not handle (by design, not a failure): what, and what to do instead.
    Unsupported { detail: String, hint: String },
    /// The construction should have worked but did not assemble, or its result failed a check.
    Failed(String),
}

impl SweepSolidError {
    pub fn detail(&self) -> &str {
        match self {
            SweepSolidError::Unsupported { detail, .. } => detail,
            SweepSolidError::Failed(d) => d,
        }
    }
}

impl std::fmt::Display for SweepSolidError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.detail())
    }
}

fn unsupported(detail: String, hint: &str) -> SweepSolidError {
    SweepSolidError::Unsupported { detail, hint: hint.to_string() }
}

const HINT_CURVED: &str = "sweepBody sweeps bodies of flat faces, a cylinder slid along its own axis, a plain drum slid square to its axis or turned about a parallel axis, and a ball slid; build the sweep of another round body from a sketch with extrude, revolve or sweep";
const HINT_DRUM: &str = "a round body can be slid along its axis or square to it; for another direction build the sweep from a sketch with sweep, or split the slide into its part along the axis and its part square to it (two sweepBody features)";
const HINT_STRADDLE: &str = "in a turn or a screw each flat face must move only outward or only inward over its whole area; split the body with a plane through the turn axis (and, for a tilted face, along the line where the face moves square to itself), sweep the pieces and join them with combine";
const HINT_TURNS: &str = "sweep the body again with a second sweepBody of the remaining turn (same axis, its share of the rise): the sweep of a sweep about one axis is the sweep of the whole turn";

/// The solid a body fills while it moves, with the volumes of the pieces it is the union of (with the body itself).
#[derive(Debug, Clone)]
pub struct SweptSolid {
    pub body: Body,
    /// The volumes of the solids `P_i` the result is `body union P_i` of (the face sweeps, or the two half sweeps of a long
    /// turn); for a body built in one piece (a capsule, a drum sweep) its own volume. Bounds the result's volume:
    /// `max(vol body, vol P_i) <= vol result <= vol body + sum vol P_i`.
    pub pieces: Vec<f64>,
}

/// The outline of the plane face `f` as a closed profile on the face's plane (outer CCW, holes CW), with the face's
/// outward normal. `None` when the face is not a plane or its loops do not close.
pub fn face_outline(b: &Body, f: FaceId, tol: f64) -> Option<(Profile, Vec3)> {
    let Surface::Plane { frame } = &b.face(f).surface else { return None };
    let n_out = if b.face(f).sense { frame.z } else { -frame.z };
    let mut loops: Vec<ProfileLoop> = vec![];
    for &l in &b.face(f).loops {
        let mut segs = vec![];
        for &c in &b.lp(l).coedges {
            let co = b.coedge(c);
            let ed = b.edge(co.edge);
            let across = b.edge_faces(co.edge).into_iter().find(|&g| g != f)?;
            let tag: String = b.face_id_str(across).chars().map(|ch| if ch == '.' { '_' } else if ch == '~' { 'p' } else { ch }).collect();
            let curve = plane_pcurve(frame, &ed.curve).or_else(|| ck_geom::pcurve::pcurve_of(&b.face(f).surface, &ed.curve, ed.t0, ed.t1, tol).ok())?;
            segs.push(ProfileSeg { tag, curve, t0: ed.t0, t1: ed.t1, rev: co.rev });
        }
        loops.push(ProfileLoop::new(segs));
    }
    if loops.is_empty() {
        return None;
    }
    let outer_at = (0..loops.len()).max_by(|&a, &c| loops[a].signed_area().abs().total_cmp(&loops[c].signed_area().abs()))?;
    let outer = loops.remove(outer_at);
    Some((Profile::new(*frame, vec![ProfileRegion { outer, holes: loops }]).normalized(), n_out))
}

/// The largest and the smallest `n . velocity` of the motion over the face outline, and the largest distance of the outline
/// from the face frame's origin (a length scale). The velocity is per unit of travel (a slide: the direction times its length; a
/// screw: per radian, the rise per radian added). Over a flat face `n . velocity` is affine, so its extremes are on the outer loop.
fn outward_speed(profile: &Profile, n_out: Vec3, motion: Motion) -> (f64, f64, f64) {
    let fr = profile.frame;
    let (mut hi, mut lo) = (f64::NEG_INFINITY, f64::INFINITY);
    let mut size: f64 = 0.0;
    for r in &profile.regions {
        for l in r.outer.segs.iter() {
            for p in l.curve.sample(l.t0.min(l.t1), l.t0.max(l.t1), 24) {
                let w = fr.o + fr.x * p.x + fr.y * p.y;
                size = size.max((w - fr.o).len());
                let v = match motion {
                    Motion::Translate(v) => v,
                    Motion::Screw { o, a, angle, rise } => a.cross(w - o) + a * (rise / angle),
                };
                hi = hi.max(n_out.dot(v));
                lo = lo.min(n_out.dot(v));
            }
        }
    }
    (hi, lo, size)
}

/// The part of a plane profile where the affine function `g(p) = k.x p.x + k.y p.y + c` (in the profile's own coordinates) is
/// positive: each loop is cut where it crosses the line `g = 0` and closed along that line (segment tag `cut`). Built only for
/// regions whose outer loop crosses the line at most twice (one way out and one way back in, as any convex face does) and
/// whose holes lie wholly on one side; `None` otherwise, or when nothing is left.
pub fn clip_positive(profile: &Profile, k: ck_geom::Vec2, c: f64) -> Option<Profile> {
    use ck_geom::Vec2;
    let g = |p: Vec2| k.x * p.x + k.y * p.y + c;
    // the pieces of a loop in travel order, each with its side: (segment with trimmed parameters, positive)
    let pieces = |l: &ProfileLoop| -> Vec<(ProfileSeg, bool)> {
        let mut out = vec![];
        for s in &l.segs {
            let (ta, tb) = (s.t_start(), s.t_end());
            const N: usize = 96;
            let at = |u: f64| ta + (tb - ta) * u;
            let mut cuts = vec![0.0];
            let mut prev = g(s.curve.eval(at(0.0)));
            for i in 1..=N {
                let u1 = i as f64 / N as f64;
                let cur = g(s.curve.eval(at(u1)));
                if prev * cur < 0.0 {
                    let (mut lo, mut hi, mut glo) = ((i - 1) as f64 / N as f64, u1, prev);
                    for _ in 0..80 {
                        let m = 0.5 * (lo + hi);
                        let gm = g(s.curve.eval(at(m)));
                        if (gm < 0.0) == (glo < 0.0) {
                            lo = m;
                            glo = gm;
                        } else {
                            hi = m;
                        }
                    }
                    cuts.push(0.5 * (lo + hi));
                }
                if cur != 0.0 {
                    prev = cur;
                }
            }
            cuts.push(1.0);
            for w in cuts.windows(2) {
                if w[1] - w[0] < 1e-12 {
                    continue;
                }
                let (p, q) = (at(w[0]), at(w[1]));
                let side = g(s.curve.eval(at(0.5 * (w[0] + w[1])))) > 0.0;
                let piece = if s.rev { ProfileSeg { t0: q, t1: p, ..s.clone() } } else { ProfileSeg { t0: p, t1: q, ..s.clone() } };
                out.push((piece, side));
            }
        }
        out
    };
    let mut regions = vec![];
    for r in &profile.regions {
        let ps = pieces(&r.outer);
        let n = ps.len();
        let changes = (0..n).filter(|&i| ps[i].1 != ps[(i + 1) % n].1).count();
        let outer = match changes {
            0 if ps.first().is_some_and(|p| p.1) => r.outer.clone(),
            0 => continue,
            2 => {
                // start the walk at the first positive piece after a negative one; close from the exit to the entry along the line
                let s0 = (0..n).find(|&i| ps[i].1 && !ps[(i + n - 1) % n].1)?;
                let mut segs = vec![];
                for j in 0..n {
                    let (seg, pos) = &ps[(s0 + j) % n];
                    if !pos {
                        break;
                    }
                    segs.push(seg.clone());
                }
                let (exit, entry) = (segs.last()?.end(), segs[0].start());
                if exit.dist(entry) > 1e-12 {
                    segs.push(ProfileSeg::line("cut", exit, entry));
                }
                ProfileLoop::new(segs)
            }
            _ => return None,
        };
        let mut holes = vec![];
        for h in &r.holes {
            let hp = pieces(h);
            if hp.iter().all(|p| p.1) {
                holes.push(h.clone());
            } else if hp.iter().any(|p| p.1) {
                return None;
            }
        }
        regions.push(ProfileRegion { outer, holes });
    }
    if regions.is_empty() {
        return None;
    }
    Some(Profile::new(profile.frame, regions).normalized())
}

/// The body with each flat face that a screw (`o`, `a`, `angle`, `rise`) carries outward over part of it and inward over the rest
/// split along the line where it turns (`n . velocity = 0`, a line since the velocity is affine in the point): the outward part
/// keeps the face's name, the inward part is named `<feature>.S.<face>_in`. Only faces with one loop that the line crosses
/// exactly twice are split (a convex outline); the others are left whole. The line becomes an edge of the body, so the sweep of
/// the outward part, which meets the inward part tangentially along it, joins the body along an edge both share.
fn split_straddling_faces(feature: &str, body: &Body, o: Vec3, a: Vec3, angle: f64, rise: f64, tol: f64) -> Body {
    let mut b = body.clone();
    let faces: Vec<FaceId> = b.face_ids().collect();
    for f in faces {
        let Surface::Plane { frame } = b.face(f).surface.clone() else { continue };
        if b.face(f).loops.len() != 1 {
            continue;
        }
        let n_out = if b.face(f).sense { frame.z } else { -frame.z };
        let m = n_out.cross(a);
        let c = (rise / angle) * n_out.dot(a);
        let g = |w: Vec3| (w - o).dot(m) + c;
        let l = b.face(f).loops[0];
        let cos: Vec<_> = b.lp(l).coedges.clone();
        // the scale of the face, for the tolerances
        let pts: Vec<Vec3> = cos.iter().map(|&k| b.vertex(b.coedge_start(k)).p).collect();
        let size = pts.iter().map(|p| (*p - pts[0]).len()).fold(0.0, f64::max).max(1.0);
        let gscale = m.len() * size + c.abs();
        let eps = 1e-9 * gscale.max(1e-300);
        // samples of g along the loop: does it change sign strictly?
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for &k in &cos {
            let ed = b.edge(b.coedge(k).edge);
            for s in ed.curve.sample(ed.t0, ed.t1, 24) {
                lo = lo.min(g(s));
                hi = hi.max(g(s));
            }
        }
        if !(lo < -1e-7 * gscale && hi > 1e-7 * gscale) {
            continue;
        }
        // split each edge of the loop where g crosses zero inside it (one crossing per edge: a convex outline of lines and arcs
        // under an affine g has at most two in all, checked below)
        let mut on_line: Vec<VertexId> = vec![];
        let mut work = b.clone();
        let mut ok = true;
        for &k in &cos {
            let e = work.coedge(k).edge;
            let (t0, t1) = (work.edge(e).t0, work.edge(e).t1);
            let curve = work.edge(e).curve.clone();
            let n = 64;
            let mut cuts = vec![];
            let mut prev = g(curve.eval(t0));
            for i in 1..=n {
                let t = t0 + (t1 - t0) * i as f64 / n as f64;
                let cur = g(curve.eval(t));
                if (prev < -eps && cur > eps) || (prev > eps && cur < -eps) {
                    let (mut x0, mut x1, mut g0) = (t0 + (t1 - t0) * (i - 1) as f64 / n as f64, t, prev);
                    for _ in 0..100 {
                        let xm = 0.5 * (x0 + x1);
                        let gm = g(curve.eval(xm));
                        if (gm < 0.0) == (g0 < 0.0) {
                            x0 = xm;
                            g0 = gm;
                        } else {
                            x1 = xm;
                        }
                    }
                    cuts.push(0.5 * (x0 + x1));
                }
                if cur.abs() > eps {
                    prev = cur;
                }
            }
            // split at the larger parameters first: the edge keeps [t0, t] each time
            cuts.sort_by(|x, y| y.total_cmp(x));
            for &t in &cuts {
                let (v, _) = ck_topo::edit::split_edge(&mut work, e, t);
                on_line.push(v);
            }
            if on_line.len() > 2 {
                ok = false;
                break;
            }
        }
        if !ok {
            continue;
        }
        // vertices of the loop already on the line
        let lcos: Vec<_> = work.lp(l).coedges.clone();
        for &k in &lcos {
            let v = work.coedge_start(k);
            if g(work.vertex(v).p).abs() <= 1e-7 * gscale && !on_line.contains(&v) {
                on_line.push(v);
            }
        }
        if on_line.len() != 2 {
            continue;
        }
        let (pa, pb) = (work.vertex(on_line[0]).p, work.vertex(on_line[1]).p);
        if (pb - pa).len() < tol {
            continue;
        }
        let line = Curve::line_through(pa, pb);
        let len = (pb - pa).len();
        let name = FaceName::side(feature, &format!("{}_in", tag_of(&work.face_id_str(f))));
        let Ok((_, nf)) = ck_topo::edit::split_face(&mut work, f, on_line[0], on_line[1], line, 0.0, len, None, name.clone()) else {
            continue;
        };
        // the original face keeps the outward part, the new face takes the inward part
        let outward_of = |bb: &Body, face: FaceId| -> f64 {
            let l = bb.face(face).loops[0];
            let mut ps: Vec<Vec3> = vec![];
            for &k in &bb.lp(l).coedges {
                let ed = bb.edge(bb.coedge(k).edge);
                ps.extend(ed.curve.sample(ed.t0, ed.t1, 8));
            }
            let mid = ps.iter().fold(Vec3::ZERO, |s, p| s + *p) * (1.0 / ps.len() as f64);
            g(mid)
        };
        if outward_of(&work, f) < 0.0 {
            let fname = work.face(f).name.clone();
            work.faces[f.idx()].name = name;
            work.faces[nf.idx()].name = fname;
        }
        if outward_of(&work, f) * outward_of(&work, nf) >= 0.0 {
            continue;
        }
        b = work;
    }
    b
}

/// The exact sweep of a rectangular face that is parallel to the turn axis (its sides along and across the axis), turned by
/// `angle` (at most a half turn) about the axis through `o`: the extrusion along the axis of the plane region the face's
/// cross-section line sweeps. A line at distance `D` from the axis is split at the foot of the perpendicular, and each
/// half (its distance from the axis rises along it) sweeps the region bounded by the line where it starts, the arcs its two
/// ends trace and the line where it stops: planes and cylinders. `None` when the face is not of that kind (the general
/// sweep takes it), `Some(Err)` when it is but cannot be built.
fn axial_face_sweep(feature: &str, profile: &Profile, n_out: Vec3, o: Vec3, a: Vec3, angle: f64, name: &str) -> Option<Result<Vec<Body>, SweepSolidError>> {
    use ck_geom::Vec2;
    if n_out.dot(a).abs() > 1e-9 || angle > std::f64::consts::PI + 1e-9 {
        return None;
    }
    let ex = n_out;
    let ey = a.cross(ex);
    let d = (profile.frame.o - o).dot(ex);
    if d.abs() < 1e-9 {
        return None;
    }
    // the face's corners in (s along ey, z along a); a rectangle with sides along those axes, or None
    let fr = profile.frame;
    if profile.regions.len() != 1 || !profile.regions[0].holes.is_empty() {
        return None;
    }
    let mut pts: Vec<(f64, f64)> = vec![];
    for l in &profile.regions[0].outer.segs {
        if l.curve.kind() != "line" {
            return None;
        }
        let p = l.start();
        let w = fr.o + fr.x * p.x + fr.y * p.y - o;
        pts.push((w.dot(ey), w.dot(a)));
    }
    if pts.len() != 4 {
        return None;
    }
    let (s0, s1) = (pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min), pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max));
    let (z0, z1) = (pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min), pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max));
    let tol = 1e-9 * (s1 - s0).abs().max(z1 - z0).max(1.0);
    if !pts.iter().all(|p| ((p.0 - s0).abs() < tol || (p.0 - s1).abs() < tol) && ((p.1 - z0).abs() < tol || (p.1 - z1).abs() < tol)) {
        return None;
    }
    let mut ranges = vec![(s0, s1)];
    if s0 < -tol && s1 > tol {
        ranges = vec![(s0, 0.0), (0.0, s1)];
    }
    let (c, sn) = (angle.cos(), angle.sin());
    let rot = |p: Vec2| Vec2::new(p.x * c - p.y * sn, p.x * sn + p.y * c);
    let frame = ck_geom::Frame { o: o + a * z0, x: ex, y: ey, z: a };
    let mut out = vec![];
    for (k, &(sa, sb)) in ranges.iter().enumerate() {
        let (pa, pb) = (Vec2::new(d, sa), Vec2::new(d, sb));
        let (qa, qb) = (rot(pa), rot(pb));
        let origin = Vec2::new(0.0, 0.0);
        let t = |s: &str| format!("{s}{k}");
        let segs = vec![
            ProfileSeg::line(&t("a"), pa, pb),
            ProfileSeg::arc(&t("b"), origin, pb, qb),
            ProfileSeg::line(&t("c"), qb, qa),
            ProfileSeg::arc(&t("d"), origin, pa, qa).reversed(),
        ];
        let region = ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] };
        let prof = Profile::new(frame, vec![region]).normalized();
        let r = ck_topo::make::extrude(feature, &prof, ck_topo::make::ExtrudeOpts { s0: 0.0, s1: z1 - z0, dir: None, draft: 0.0 });
        match r {
            Ok(b) => out.push(b),
            Err(e) => return Some(Err(SweepSolidError::Failed(format!("the sweep of face {name} could not be built: {e}")))),
        }
    }
    Some(Ok(out))
}

/// The capsule a ball of radius `r` about `c` fills while it slides by `v`: the half stadium of its axial section, turned once about the
/// line of the slide (a sphere, a cylinder and a sphere).
fn capsule(feature: &str, c: Vec3, r: f64, v: Vec3) -> Result<Body, String> {
    use ck_geom::Vec2;
    let l = v.len();
    let a = v * (1.0 / l);
    let x = if a.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let x = (x - a * x.dot(a)).normalize();
    let frame = ck_geom::Frame { o: c, x, y: a, z: x.cross(a) };
    let p = |u: f64, w: f64| Vec2::new(u, w);
    let segs = vec![
        ProfileSeg::arc("sa", p(0.0, 0.0), p(0.0, -r), p(r, 0.0)),
        ProfileSeg::line("sb", p(r, 0.0), p(r, l)),
        ProfileSeg::arc("sc", p(0.0, l), p(r, l), p(0.0, l + r)),
        ProfileSeg::line("sd", p(0.0, l + r), p(0.0, -r)),
    ];
    let prof = Profile::new(frame, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized();
    ck_topo::make::revolve::revolve(feature, &prof, c, a, 0.0, std::f64::consts::TAU).map_err(|e| format!("the capsule of the ball cannot be built: {e}"))
}

/// A plain drum (a full cylinder between two flat ends square to its axis): a point of the axis, the unit axis, the radius, the heights
/// of the two ends along the axis from that point.
fn plain_drum(body: &Body, faces: &[FaceId]) -> Option<(Vec3, Vec3, f64, f64, f64)> {
    if faces.len() != 3 {
        return None;
    }
    let (mut o, mut a, mut r) = (None, None, 0.0);
    for &g in faces {
        if let Surface::Cylinder { frame, r: rr } = &body.face(g).surface {
            o = Some(frame.o);
            a = Some(frame.z.normalize());
            r = *rr;
        }
    }
    let (o, a) = (o?, a?);
    let mut zs = vec![];
    for &g in faces {
        match &body.face(g).surface {
            Surface::Cylinder { .. } => {}
            Surface::Plane { frame } if frame.z.cross(a).len() < 1e-9 => zs.push((frame.o - o).dot(a)),
            _ => return None,
        }
    }
    if zs.len() != 2 {
        return None;
    }
    let (z0, z1) = (zs[0].min(zs[1]), zs[0].max(zs[1]));
    let all: Vec<FaceId> = body.face_ids().collect();
    let vol = ck_topo::mass::signed_volume(body, &all);
    ((vol - std::f64::consts::PI * r * r * (z1 - z0)).abs() <= 1e-6 * vol.abs()).then_some((o, a, r, z0, z1))
}

/// A plain drum turned (at most a half turn) about an axis parallel to its own and clear of it: the extrusion of the region its section
/// sweeps (an annular sector capped by two half discs).
fn drum_turned(feature: &str, body: &Body, faces: &[FaceId], ot: Vec3, at: Vec3, angle: f64) -> Option<Result<Body, String>> {
    use ck_geom::Vec2;
    let (o, a, r, z0, z1) = plain_drum(body, faces)?;
    if a.cross(at).len() > 1e-9 || angle > std::f64::consts::PI + 1e-9 {
        return None;
    }
    let d = o - ot;
    let w = d - at * d.dot(at);
    let big = w.len();
    if big < r * (1.0 + 1e-9) + 1e-9 {
        return None;
    }
    let ex = w * (1.0 / big);
    let sgn = a.dot(at).signum();
    let (t0, t1) = (d.dot(at) + z0 * sgn, d.dot(at) + z1 * sgn);
    let lo = t0.min(t1);
    let frame = ck_geom::Frame { o: ot + at * lo, x: ex, y: at.cross(ex), z: at };
    let (c, sn) = (angle.cos(), angle.sin());
    let dir = Vec2::new(c, sn);
    let p = Vec2::new;
    let o2 = p(0.0, 0.0);
    let (p1, p2, q1, q2) = (p(big + r, 0.0), dir * (big + r), p(big - r, 0.0), dir * (big - r));
    let (c1, c2) = (p(big, 0.0), dir * big);
    let segs = vec![
        ProfileSeg::arc("ta", o2, p1, p2),
        ProfileSeg::arc("tb", c2, p2, q2),
        ProfileSeg::arc("tc", o2, q1, q2).reversed(),
        ProfileSeg::arc("td", c1, q1, p1),
    ];
    let prof = Profile::new(frame, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized();
    Some(ck_topo::make::extrude(feature, &prof, ck_topo::make::ExtrudeOpts { s0: 0.0, s1: (t1 - t0).abs(), dir: None, draft: 0.0 }))
}

/// A plain drum (a full cylinder between two flat ends square to its axis) slid square to its axis: the extrusion along the axis of
/// the stadium its section sweeps. `None` when the body is not a plain drum or the slide is not square to the axis.
fn drum_lateral(feature: &str, body: &Body, faces: &[FaceId], o: Vec3, a: Vec3, r: f64, v: Vec3) -> Option<Result<Body, String>> {
    if faces.len() != 3 || v.dot(a).abs() > 1e-9 * v.len() {
        return None;
    }
    let mut zs = vec![];
    for &g in faces {
        match &body.face(g).surface {
            Surface::Cylinder { .. } => {}
            Surface::Plane { frame } if frame.z.cross(a).len() < 1e-9 => zs.push((frame.o - o).dot(a)),
            _ => return None,
        }
    }
    if zs.len() != 2 {
        return None;
    }
    let (z0, z1) = (zs[0].min(zs[1]), zs[0].max(zs[1]));
    let all: Vec<FaceId> = body.face_ids().collect();
    let vol = ck_topo::mass::signed_volume(body, &all);
    if (vol - std::f64::consts::PI * r * r * (z1 - z0)).abs() > 1e-6 * vol.abs() {
        return None;
    }
    let l = v.len();
    let u = v * (1.0 / l);
    let frame = ck_geom::Frame { o: o + a * z0, x: u, y: a.cross(u), z: a };
    let p = ck_geom::Vec2::new;
    let segs = vec![
        ProfileSeg::line("sa", p(0.0, -r), p(l, -r)),
        ProfileSeg::arc("sb", p(l, 0.0), p(l, -r), p(l, r)),
        ProfileSeg::line("sc", p(l, r), p(0.0, r)),
        ProfileSeg::arc("sd", p(0.0, 0.0), p(0.0, r), p(0.0, -r)),
    ];
    let prof = Profile::new(frame, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]).normalized();
    Some(ck_topo::make::extrude(feature, &prof, ck_topo::make::ExtrudeOpts { s0: 0.0, s1: z1 - z0, dir: None, draft: 0.0 }))
}

/// A plain drum (a full cylinder between two flat ends square to its axis) slid at an oblique angle to its axis:
/// exact 8-face B-rep (two end discs, two half-cylinders, two oblique half-cylinder extrusions along the slide,
/// and two flat parallelogram side walls). Volume = `pi r^2 h + 2 r h |v_perp| + pi r^2 |v_par|`.
fn drum_oblique(feature: &str, body: &Body, faces: &[FaceId], o: Vec3, a: Vec3, r: f64, v: Vec3, tol: f64) -> Option<Result<Body, String>> {
    use ck_geom::curve2::Curve2;
    use ck_geom::{Frame, Vec2};
    use std::f64::consts::{FRAC_PI_2, PI};
    if faces.len() != 3 {
        return None;
    }
    let mut zs = vec![];
    for &g in faces {
        match &body.face(g).surface {
            Surface::Cylinder { .. } => {}
            Surface::Plane { frame } if frame.z.cross(a).len() < 1e-9 => zs.push((frame.o - o).dot(a)),
            _ => return None,
        }
    }
    if zs.len() != 2 {
        return None;
    }
    let (mut z0, mut z1) = (zs[0].min(zs[1]), zs[0].max(zs[1]));
    let h = z1 - z0;
    let all: Vec<FaceId> = body.face_ids().collect();
    let vol = ck_topo::mass::signed_volume(body, &all);
    if (vol - PI * r * r * h).abs() > 1e-6 * vol.abs() {
        return None;
    }
    // Orient `a` so `vz = v · a > 0`.
    let mut a = a.normalize();
    let mut vz = v.dot(a);
    if vz < 0.0 {
        a = -a;
        let (nz0, nz1) = (-z1, -z0);
        z0 = nz0;
        z1 = nz1;
        vz = -vz;
    }
    let v_perp = v - a * vz;
    let vx = v_perp.len();
    if vz <= 1e-9 * v.len() || vx <= 1e-9 * v.len() {
        return None;
    }
    let ex = v_perp * (1.0 / vx);
    let ey = a.cross(ex);
    let vd = v.normalize();
    let vl = v.len();
    let o0 = o + a * z0;
    let pt = |x: f64, y: f64, z: f64| o0 + ex * x + ey * y + a * z;

    let mut out = Body::new();
    let lump = out.add_lump();
    let sh = out.add_shell(lump);

    let v_b_m = out.add_vertex(pt(0.0, -r, 0.0));
    let v_b_p = out.add_vertex(pt(0.0, r, 0.0));
    let v_t_m = out.add_vertex(pt(0.0, -r, h));
    let v_t_p = out.add_vertex(pt(0.0, r, h));
    let w_b_m = out.add_vertex(pt(vx, -r, vz));
    let w_b_p = out.add_vertex(pt(vx, r, vz));
    let w_t_m = out.add_vertex(pt(vx, -r, h + vz));
    let w_t_p = out.add_vertex(pt(vx, r, h + vz));

    let circ = |c: Vec3| Curve::Circle { frame: Frame { o: c, x: ex, y: ey, z: a }, r };
    let e_bot_back = out.add_edge(circ(pt(0.0, 0.0, 0.0)), FRAC_PI_2, 3.0 * FRAC_PI_2, v_b_p, v_b_m);
    let e_bot_front = out.add_edge(circ(pt(0.0, 0.0, 0.0)), -FRAC_PI_2, FRAC_PI_2, v_b_m, v_b_p);
    let e_top_back = out.add_edge(circ(pt(0.0, 0.0, h)), FRAC_PI_2, 3.0 * FRAC_PI_2, v_t_p, v_t_m);
    let e_end_bot_front = out.add_edge(circ(pt(vx, 0.0, vz)), -FRAC_PI_2, FRAC_PI_2, w_b_m, w_b_p);
    let e_end_top_back = out.add_edge(circ(pt(vx, 0.0, h + vz)), FRAC_PI_2, 3.0 * FRAC_PI_2, w_t_p, w_t_m);
    let e_end_top_front = out.add_edge(circ(pt(vx, 0.0, h + vz)), -FRAC_PI_2, FRAC_PI_2, w_t_m, w_t_p);

    let e_cyl_m = out.add_edge(Curve::Line { o: pt(0.0, -r, 0.0), d: a }, 0.0, h, v_b_m, v_t_m);
    let e_cyl_p = out.add_edge(Curve::Line { o: pt(0.0, r, 0.0), d: a }, 0.0, h, v_b_p, v_t_p);
    let e_end_cyl_m = out.add_edge(Curve::Line { o: pt(vx, -r, vz), d: a }, 0.0, h, w_b_m, w_t_m);
    let e_end_cyl_p = out.add_edge(Curve::Line { o: pt(vx, r, vz), d: a }, 0.0, h, w_b_p, w_t_p);

    let e_sl_bm = out.add_edge(Curve::Line { o: pt(0.0, -r, 0.0), d: vd }, 0.0, vl, v_b_m, w_b_m);
    let e_sl_bp = out.add_edge(Curve::Line { o: pt(0.0, r, 0.0), d: vd }, 0.0, vl, v_b_p, w_b_p);
    let e_sl_tm = out.add_edge(Curve::Line { o: pt(0.0, -r, h), d: vd }, 0.0, vl, v_t_m, w_t_m);
    let e_sl_tp = out.add_edge(Curve::Line { o: pt(0.0, r, h), d: vd }, 0.0, vl, v_t_p, w_t_p);

    let add_f = |out: &mut Body, surf: Surface, tag: &str, ces: &[(ck_topo::body::EdgeId, bool, Option<Curve2>)]| {
        let f = out.add_face(sh, surf, true, FaceName::side(feature, tag));
        let lp = out.add_loop(f);
        for &(e, rev, ref pc) in ces {
            out.add_coedge(lp, e, rev, pc.clone());
        }
    };

    // F0: bottom disc z = 0 (outward -a)
    add_f(&mut out, Surface::Plane { frame: Frame { o: pt(0.0, 0.0, 0.0), x: ex, y: -ey, z: -a } }, "bot", &[
        (e_bot_back, true, None),
        (e_bot_front, true, None),
    ]);
    // F1: top disc z = h + vz (outward +a)
    add_f(&mut out, Surface::Plane { frame: Frame { o: pt(vx, 0.0, h + vz), x: ex, y: ey, z: a } }, "top", &[
        (e_end_top_front, false, None),
        (e_end_top_back, false, None),
    ]);
    // F2: back half-cylinder at start
    add_f(&mut out, Surface::Cylinder { frame: Frame { o: pt(0.0, 0.0, 0.0), x: ex, y: ey, z: a }, r }, "cyl0", &[
        (e_bot_back, false, None),
        (e_cyl_m, false, None),
        (e_top_back, true, None),
        (e_cyl_p, true, None),
    ]);
    // F3: front half-cylinder at end
    add_f(&mut out, Surface::Cylinder { frame: Frame { o: pt(vx, 0.0, vz), x: ex, y: ey, z: a }, r }, "cyl1", &[
        (e_end_bot_front, false, None),
        (e_end_cyl_p, false, None),
        (e_end_top_front, true, None),
        (e_end_cyl_m, true, None),
    ]);
    // F4: oblique top-back half-cylinder (extrusion of e_top_back along vd)
    add_f(&mut out, Surface::Extrusion { profile: Box::new(circ(pt(0.0, 0.0, h))), dir: vd }, "ext_top", &[
        (e_top_back, false, Some(Curve2::Line { o: Vec2::new(0.0, 0.0), d: Vec2::new(1.0, 0.0) })),
        (e_sl_tm, false, Some(Curve2::Line { o: Vec2::new(3.0 * FRAC_PI_2, 0.0), d: Vec2::new(0.0, 1.0) })),
        (e_end_top_back, true, Some(Curve2::Line { o: Vec2::new(0.0, vl), d: Vec2::new(1.0, 0.0) })),
        (e_sl_tp, true, Some(Curve2::Line { o: Vec2::new(FRAC_PI_2, 0.0), d: Vec2::new(0.0, 1.0) })),
    ]);
    // F5: oblique bottom-front half-cylinder (extrusion of e_bot_front along vd)
    add_f(&mut out, Surface::Extrusion { profile: Box::new(circ(pt(0.0, 0.0, 0.0))), dir: vd }, "ext_bot", &[
        (e_bot_front, false, Some(Curve2::Line { o: Vec2::new(0.0, 0.0), d: Vec2::new(1.0, 0.0) })),
        (e_sl_bp, false, Some(Curve2::Line { o: Vec2::new(FRAC_PI_2, 0.0), d: Vec2::new(0.0, 1.0) })),
        (e_end_bot_front, true, Some(Curve2::Line { o: Vec2::new(0.0, vl), d: Vec2::new(1.0, 0.0) })),
        (e_sl_bm, true, Some(Curve2::Line { o: Vec2::new(-FRAC_PI_2, 0.0), d: Vec2::new(0.0, 1.0) })),
    ]);
    // F6: flat side wall y = -r (outward -ey)
    add_f(&mut out, Surface::Plane { frame: Frame { o: pt(0.0, -r, 0.0), x: ex, y: a, z: -ey } }, "side_m", &[
        (e_sl_bm, false, None),
        (e_end_cyl_m, false, None),
        (e_sl_tm, true, None),
        (e_cyl_m, true, None),
    ]);
    // F7: flat side wall y = +r (outward +ey)
    add_f(&mut out, Surface::Plane { frame: Frame { o: pt(0.0, r, 0.0), x: a, y: ex, z: ey } }, "side_p", &[
        (e_cyl_p, false, None),
        (e_sl_tp, false, None),
        (e_end_cyl_p, true, None),
        (e_sl_bp, true, None),
    ]);

    let issues = ck_topo::check::check(&out, tol);
    if !issues.is_empty() {
        return Some(Err(format!("oblique drum sweep failed check ({} issues)", issues.len())));
    }
    let want = PI * r * r * h + 2.0 * r * h * vx + PI * r * r * vz;
    let got = volume(&out);
    if (got - want).abs() > 1e-6 * want {
        return Some(Err(format!("oblique drum sweep volume {got:.6} vs {want:.6}")));
    }
    Some(Ok(out))
}

/// `.` and `~` of a face id written `_` and `p`, so the id can stand in a wall tag.
fn tag_of(id: &str) -> String {
    id.chars().map(|ch| if ch == '.' { '_' } else if ch == '~' { 'p' } else { ch }).collect()
}

/// Every face of `b` renamed `<feature>.S.<prefix>_<old tag>`: the old tag is the side's entity, `C<k>` for a cap, the old id
/// (without its feature) for anything else.
fn prefix_names(b: &mut Body, feature: &str, prefix: &str) {
    for f in b.faces.iter_mut() {
        let n = &f.name;
        let own = match &n.role {
            Role::Side(e) => e.clone(),
            Role::Cap(k) => format!("C{k}"),
            _ => tag_of(n.id().strip_prefix(&format!("{}.", n.feature)).unwrap_or(&n.id())),
        };
        let reg = n.region.map(|r| format!("p{r}")).unwrap_or_default();
        f.name = FaceName::side(feature, &format!("{prefix}_{own}{reg}{}", tag_of(&n.suffix)));
    }
}

/// The second half of a long turn: every face renamed `<feature>.S.h2_<old id>` so it repeats no name of the first half.
fn second_half_names(b: &mut Body, feature: &str) {
    for f in b.faces.iter_mut() {
        f.name = FaceName::side(feature, &format!("h2_{}", tag_of(&f.name.id())));
    }
}

/// Faces of `feature` whose id repeats an earlier one get `_2`, `_3`, ... (in face order).
pub(crate) fn dedupe_names(b: &mut Body, feature: &str) {
    let mut seen: std::collections::HashMap<String, u32> = std::collections::HashMap::new();
    let ids: Vec<FaceId> = b.face_ids().collect();
    for f in ids {
        let id = b.face_id_str(f);
        let k = seen.entry(id.clone()).or_insert(0);
        *k += 1;
        if *k > 1 && b.faces[f.idx()].name.feature == feature {
            let n = &mut b.faces[f.idx()].name;
            if let Role::Side(e) = &n.role {
                n.role = Role::Side(format!("{e}_{k}"));
            } else {
                *n = FaceName::side(feature, &format!("{}_{k}", tag_of(&id)));
            }
        }
    }
}

fn volume(b: &Body) -> f64 {
    ck_topo::mass::signed_volume(b, &b.face_ids().collect::<Vec<FaceId>>())
}

/// The rigid map of the motion at the fraction `s` of it.
fn motion_at(motion: Motion, s: f64) -> ck_core::xform::Xform {
    match motion {
        Motion::Translate(v) => ck_core::xform::Xform::translation(v * s),
        Motion::Screw { o, a, angle, rise } => {
            let r = ck_topo::make::revolve::rotation(o, a, angle * s);
            ck_core::xform::Xform::new(r.r, r.t + a * (rise * s))
        }
    }
}

/// The checks a candidate sweep must pass (see the module doc): a valid closed solid, its volume within the bounds of its
/// pieces, and the corners of the body at the start, the middle and the end of the motion in it or on it.
fn accept(out: &Body, body: &Body, motion: Motion, v0: f64, pieces: &[f64], tol: f64) -> Result<(), String> {
    let issues = ck_topo::check::check(out, tol);
    if !issues.is_empty() {
        return Err(format!("the result is not a valid closed solid ({} problems)", issues.len()));
    }
    let v1 = volume(out);
    let lo = pieces.iter().copied().fold(v0, f64::max);
    let hi = v0 + pieces.iter().sum::<f64>();
    let eps = 1e-6 * hi.abs().max(1.0);
    if !(v1 >= lo - eps && v1 <= hi + eps) {
        return Err(format!("the result's volume {v1:.6} is outside the bounds {lo:.6} to {hi:.6} its pieces allow"));
    }
    let (bl, bh) = out.bbox();
    let near = 1e-3 * (bh - bl).len();
    let cont = crate::contain::Containment::new(out, near);
    for s in [0.0, 0.5, 1.0] {
        let m = motion_at(motion, s);
        for v in body.vertex_ids() {
            let p = m.apply_point(body.vertex(v).p);
            // a corner whose path runs along the result's boundary (the helix a corner of a screwed body traces is an edge of
            // the swept solid) lies on it: the ray parity cannot tell a ray leaving from an edge of B-spline faces from one
            // leaving the inside, so a point the rays call outside is outside only when it is farther than `near` from
            // every face and edge of the result
            if matches!(cont.classify_point(p, near), crate::contain::Loc::Out) && cont.nearest(p).is_none_or(|(dist, _, _)| dist > near) {
                return Err(format!("a corner of the body at {:.0}% of the motion, ({:.4}, {:.4}, {:.4}), is outside the result", s * 100.0, p.x, p.y, p.z));
            }
        }
    }
    Ok(())
}

/// `a union b`, an error when the boolean fails or its own volume check finds the result impossible for the operands.
fn unite(a: &Body, b: &Body, tol: f64) -> Result<Body, String> {
    let o = boolean(a, b, Op::Union, tol).map_err(|e| e.to_string())?;
    if let Some(m) = o.mismatch {
        return Err(format!("the union's {} {:.6} is outside {:.6} to {:.6}", m.what, m.got, m.expected_min, m.expected_max));
    }
    Ok(o.body)
}

/// The solid `body` fills while it moves by `motion`. `feature` names the new faces (see the module doc).
pub fn sweep_solid(feature: &str, body: &Body, motion: Motion, tol: f64) -> Result<SweptSolid, SweepSolidError> {
    use std::f64::consts::{PI, TAU};
    // a ball under a screw: the tube about its centre's helix (crate::sweep_along)
    if let Some(r) = crate::sweep_along::screwed_ball(feature, body, motion, tol) {
        return r;
    }
    // a ball turned about an axis through it: the turned half section between half balls (crate::sweep_along)
    if let Some(r) = crate::sweep_along::turned_ball(feature, body, motion, tol) {
        return r;
    }
    if let Some(r) = crate::sweep_along::turned_across(feature, body, motion, tol) {
        return r;
    }
    if let Some(r) = crate::sweep_along::turned_bored_tool(feature, body, motion, tol) {
        return r;
    }
    // a solid of revolution with a cone, sphere or torus face slid square to its axis: its section carried along the slide
    if let Motion::Translate(v) = motion {
        if let Some(r) = crate::sweep_along::slid_turned(feature, body, v, tol) {
            return r;
        }
    }
    // a turn is taken in the positive sense about its axis
    let motion = match motion {
        Motion::Screw { o, a, angle, rise } if angle < 0.0 => Motion::Screw { o, a: -a, angle: -angle, rise: -rise },
        m => m,
    };
    let motion = match motion {
        Motion::Translate(v) if v.len() < 1e-9 => return Err(SweepSolidError::Failed("the slide has no length".into())),
        Motion::Screw { angle, .. } if angle < 1e-9 => return Err(SweepSolidError::Failed("the turn has no angle".into())),
        // a plain turn of a revolution or more fills what one revolution does
        Motion::Screw { o, a, angle, rise } if rise.abs() < 1e-12 && angle > TAU => Motion::Screw { o, a, angle: TAU, rise },
        Motion::Screw { angle, .. } if angle > 4.0 * TAU + 1e-9 => {
            return Err(unsupported(format!("a screw of {:.1} revolutions is more than the four this sweep builds", angle / TAU), HINT_TURNS))
        }
        m => m,
    };
    let faces: Vec<FaceId> = body.face_ids().collect();
    if faces.is_empty() {
        return Err(SweepSolidError::Failed("there is no body to sweep".into()));
    }
    let v0 = volume(body);
    // a round body turned about a parallel axis: built exactly in `sweep_turned` (None: not of that family)
    if let Some(r) = crate::sweep_turned::turned_round(feature, body, motion, tol) {
        return r;
    }
    // a long turn is the sweep of its first half united with that sweep carried on by the half: the face sweeps
    // stay at most half a turn each (a whole-turn sweep would close on its own start)
    if let Motion::Screw { o, a, angle, rise } = motion {
        if angle > PI + 1e-9 {
            let half = Motion::Screw { o, a, angle: angle / 2.0, rise: rise / 2.0 };
            let first = sweep_solid(feature, body, half, tol)?.body;
            let mut second = first.clone();
            second.transform(&motion_at(half, 1.0));
            second_half_names(&mut second, feature);
            let vh = volume(&first);
            let pieces = [vh, vh];
            let mut why = String::new();
            for (x, y) in [(&first, &second), (&second, &first)] {
                match unite(x, y, tol).and_then(|mut u| {
                    dedupe_names(&mut u, feature);
                    accept(&u, body, motion, v0, &pieces, tol).map(|_| u)
                }) {
                    Ok(u) => return Ok(SweptSolid { body: u, pieces: pieces.to_vec() }),
                    Err(e) if why.is_empty() => why = e,
                    Err(_) => {}
                }
            }
            return Err(SweepSolidError::Failed(format!("joining the two halves of the turn failed: {why}")));
        }
    }
    let whole = |b: Body| {
        let v = volume(&b);
        SweptSolid { body: b, pieces: vec![v] }
    };
    // a ball slid along a line fills a capsule: the stadium of its section about the line, turned about it
    if let (Motion::Translate(v), [f]) = (motion, &faces[..]) {
        if let Surface::Sphere { frame, r } = &body.face(*f).surface {
            return capsule(feature, frame.o, *r, v).map(whole).map_err(SweepSolidError::Failed);
        }
    }
    if let Motion::Screw { o, a, angle, rise } = motion {
        if rise.abs() < 1e-12 {
            if let Some(r) = drum_turned(feature, body, &faces, o, a, angle) {
                return r.map(whole).map_err(|e| SweepSolidError::Failed(format!("the sweep of the drum could not be built: {e}")));
            }
        }
    }
    // a flat face that a turn or a screw carries outward over part of it only is split where it turns (`split_straddling_faces`)
    let split;
    let mut cut_faces = false;
    let (body, faces) = match motion {
        Motion::Screw { o, a, angle, rise } => {
            split = split_straddling_faces(feature, body, o, a, angle, rise, tol);
            let fs: Vec<FaceId> = split.face_ids().collect();
            cut_faces = fs.len() > faces.len();
            (&split, fs)
        }
        Motion::Translate(_) => (body, faces),
    };
    let mut prisms: Vec<(Body, String)> = vec![];
    for &f in &faces {
        let name = body.face_id_str(f);
        if let (Surface::Cylinder { frame, r }, Motion::Translate(v)) = (&body.face(f).surface, motion) {
            let a = frame.z.normalize();
            // a side that slides along its own axis moves within itself and adds nothing
            if a.cross(v).len() < 1e-9 * v.len() {
                continue;
            }
            if let Some(q) = drum_lateral(feature, body, &faces, frame.o, a, *r, v) {
                // a drum slid across its axis is the extrusion of a stadium: the whole answer
                return q.map(whole).map_err(|e| SweepSolidError::Failed(format!("the sweep of face {name} could not be built: {e}")));
            }
            if let Some(q) = drum_oblique(feature, body, &faces, frame.o, a, *r, v, tol) {
                return q.map(whole).map_err(|e| SweepSolidError::Failed(format!("the sweep of face {name} could not be built: {e}")));
            }
            return Err(unsupported(
                format!("face {name} is a cylinder slid at an angle to its axis (or the body is not a plain drum): the walls of that sweep meet the drum tangentially, which is not built"),
                HINT_DRUM,
            ));
        }
        if !matches!(body.face(f).surface, Surface::Plane { .. }) {
            if let Motion::Screw { .. } = motion {
                return Err(crate::sweep_turned::refusal(body, &name, motion));
            }
            let kind = body.face(f).surface.kind();
            let what = match motion {
                Motion::Translate(_) => "slid",
                Motion::Screw { .. } => "turned",
            };
            return Err(unsupported(format!("face {name} is a {kind}, and a {kind} {what} like this is not built"), HINT_CURVED));
        }
        let (profile, n_out) =
            face_outline(body, f, tol).ok_or_else(|| SweepSolidError::Failed(format!("the outline of face {name} does not close on its plane")))?;
        let (speed, slowest, size) = outward_speed(&profile, n_out, motion);
        // a face the motion never carries outward (it moves into the body, or along itself) adds nothing
        let scale = match motion {
            Motion::Translate(v) => v.len(),
            Motion::Screw { .. } => 1.0,
        } * size.max(1.0);
        if speed <= 1e-9 * scale {
            continue;
        }
        let src = tag_of(&name);
        if let Motion::Screw { o, a, angle, rise } = motion {
            if rise.abs() < 1e-12 {
                if let Some(pieces) = axial_face_sweep(feature, &profile, n_out, o, a, angle, &name) {
                    let pieces = pieces?;
                    let many = pieces.len() > 1;
                    for (j, mut p) in pieces.into_iter().enumerate() {
                        prefix_names(&mut p, feature, &if many { format!("{src}_{j}") } else { src.clone() });
                        prisms.push((p, name.clone()));
                    }
                    continue;
                }
            }
            // part of the face moves outward and part inward: the sweep of the whole face folds through itself (its start and end
            // copies and the walls of its edges no longer bound it). `n . velocity` is affine over the flat face (the velocity of a
            // screw is affine in the point), so the face is cut along the line where it is zero and only the outward part is swept:
            // the swept volume only needs the sweep of the outward part of the boundary (module doc), and that part moves outward
            // everywhere, so its sweep does not fold. Refused when the cut is not one a convex outline gives (`clip_positive`).
            if slowest < -1e-9 * scale {
                let straddle = || {
                    unsupported(
                        format!("face {name} moves outward over part of it and inward over the rest in this turn, and its outline is not one that can be cut where it turns (a convex outline with its holes on one side)"),
                        HINT_STRADDLE,
                    )
                };
                let fr = profile.frame;
                let m = n_out.cross(a);
                let k = ck_geom::Vec2::new(fr.x.dot(m), fr.y.dot(m));
                let c = (fr.o - o).dot(m) + (rise / angle) * n_out.dot(a);
                let part = clip_positive(&profile, k, c).ok_or_else(straddle)?;
                let mut prism = sweep_motion(feature, &part, motion).map_err(|e| {
                    SweepSolidError::Failed(format!("the sweep of the outward part of face {name} could not be built: {}", e.split(';').next().unwrap_or(&e)))
                })?;
                prefix_names(&mut prism, feature, &src);
                prisms.push((prism, name));
                continue;
            }
        }
        let mut prism = sweep_motion(feature, &profile, motion)
            .map_err(|e| SweepSolidError::Failed(format!("the sweep of face {name} could not be built: {}", e.split(';').next().unwrap_or(&e))))?;
        prefix_names(&mut prism, feature, &src);
        prisms.push((prism, name));
    }
    let mut pieces = vec![];
    for (p, name) in &prisms {
        let v = volume(p);
        if !(v > 0.0) {
            return Err(SweepSolidError::Failed(format!("the sweep of face {name} came out with no volume or inside out ({v:.6})")));
        }
        pieces.push(v);
    }
    if prisms.is_empty() {
        return Err(SweepSolidError::Failed("no face of the body moves outward, so the motion sweeps nothing".into()));
    }
    // the union is tried in four orders: where a sweep wall touches the body or another wall tangentially the boolean can fail,
    // or close into a wrong body that its own volume check or `accept` rejects, in one order and succeed in another
    let fwd: Vec<usize> = (0..prisms.len()).collect();
    let rev: Vec<usize> = fwd.iter().rev().copied().collect();
    let join = |order: &[usize], body_first: bool| -> Result<Body, String> {
        let mut it = order.iter();
        let mut out = if body_first { body.clone() } else { prisms[*it.next().unwrap()].0.clone() };
        for &k in it {
            out = unite(&out, &prisms[k].0, tol).map_err(|e| format!("joining the sweep of face {}: {e}", prisms[k].1))?;
        }
        if !body_first {
            out = unite(&out, body, tol).map_err(|e| format!("joining the body to the sweeps of its faces: {e}"))?;
        }
        dedupe_names(&mut out, feature);
        accept(&out, body, motion, v0, &pieces, tol)?;
        Ok(out)
    };
    let mut why = String::new();
    for (order, body_first) in [(&fwd, true), (&rev, true), (&fwd, false), (&rev, false)] {
        match join(order, body_first) {
            Ok(b) => return Ok(SweptSolid { body: b, pieces }),
            Err(e) if why.is_empty() => why = e,
            Err(_) => {}
        }
    }
    // (the way out depends on what was built: a face cut where the screw turns it is where these unions are fragile)
    let advice = if cut_faces {
        ". A face of the body moves outward over part of it and inward over the rest (it reaches across the foot of the axis), where this union often cannot be built: try another angle or rise, or split the body with a plane through the turn axis and sweep the pieces as separate bodies (joining them may be refused too)"
    } else {
        ""
    };
    Err(SweepSolidError::Failed(format!("the body and the sweeps of its faces did not unite into a solid that passes the checks in any order: {why}{advice}")))
}

#[cfg(test)]
mod tests {
    use super::*;
    use ck_geom::{Frame, Vec2};
    use ck_topo::make::{extrude, ExtrudeOpts};

    /// The box [0, 10] x [0, 6] x [0, 4].
    fn unit_box() -> Body {
        let p = [Vec2::new(0.0, 0.0), Vec2::new(10.0, 0.0), Vec2::new(10.0, 6.0), Vec2::new(0.0, 6.0)];
        let outer = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(&format!("e{}", i + 1), p[i], p[(i + 1) % 4])).collect());
        let frame = Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
        extrude("F2", &Profile::new(frame, vec![ProfileRegion { outer, holes: vec![] }]), ExtrudeOpts::blind(4.0)).unwrap()
    }

    #[test]
    fn the_checks_reject_a_result_that_drops_the_end_of_the_motion() {
        // the body itself offered as the sweep of a slide by 8 along x: its volume is within the bounds of a piece of the same
        // volume, but the body's corners at the end of the slide are outside it
        let b = unit_box();
        let v0 = volume(&b);
        let e = accept(&b, &b, Motion::Translate(Vec3::new(8.0, 0.0, 0.0)), v0, &[v0], 1e-9).unwrap_err();
        assert!(e.contains("outside the result"), "{e}");
        // and a volume below the largest piece is out of bounds
        let e = accept(&b, &b, Motion::Translate(Vec3::new(8.0, 0.0, 0.0)), v0, &[2.0 * v0], 1e-9).unwrap_err();
        assert!(e.contains("outside the bounds"), "{e}");
    }

    #[test]
    fn the_true_sweep_passes_the_checks_and_has_unique_names() {
        let b = unit_box();
        let s = sweep_solid("F9", &b, Motion::Translate(Vec3::new(8.0, 5.0, 3.0)), 1e-9).unwrap();
        // the zonotope: abc + |dx| bc + |dy| ca + |dz| ab
        let want = 240.0 + 8.0 * 24.0 + 5.0 * 40.0 + 3.0 * 60.0;
        assert!((volume(&s.body) - want).abs() < 1e-9 * want, "{}", volume(&s.body));
        let mut ids: Vec<String> = s.body.face_ids().map(|f| s.body.face_id_str(f)).collect();
        let n = ids.len();
        ids.sort();
        ids.dedup();
        assert_eq!(ids.len(), n, "{ids:?}");
    }

    #[test]
    fn errors_are_typed() {
        let b = unit_box();
        // 30 radians: more than four revolutions of a screw
        let e = sweep_solid("F9", &b, Motion::Screw { o: Vec3::ZERO, a: Vec3::Z, angle: 30.0, rise: 1.0 }, 1e-9).unwrap_err();
        assert!(matches!(e, SweepSolidError::Unsupported { .. }), "{e:?}");
        let e = sweep_solid("F9", &b, Motion::Translate(Vec3::ZERO), 1e-9).unwrap_err();
        assert!(matches!(e, SweepSolidError::Failed(_)), "{e:?}");
    }
}
