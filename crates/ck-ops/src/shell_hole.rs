//! Inward shell of a body with through holes, where the offset of a hole's wall meets another wall's offset.
//!
//! The cavity of a shell is every point of the body at least the wall away from its kept faces. Around a through hole of
//! radius `r` that is the body less the tube of radius `r + t` about the hole's axis. The general shell offsets the hole's
//! wall with the other faces; when that tube runs into the offset of a side wall (a hole near the side), or passes it by a
//! hair, the offset cavity crosses itself and the shell is refused, or comes out leaving the overlap out. Here the cavity is
//! built in two steps instead: the body offset with the hole walls left where they are (the cavity still has the hole of
//! radius `r` through it), less the tube of radius `r + t` about each hole's axis. Where the tube runs into a side wall's
//! offset the tube wall and the side wall merge, as they do in the solid the definition gives.
//!
//! Built and returned only for a body that is a convex polyhedron with through holes (every other face a plane, no vertex
//! outside a face's plane), where that cavity has a closed form. The result is kept only when two checks that do not use the
//! construction agree with it: the volume it removed equals the flush offset cavity's volume less its overlap with each tube
//! (an intersection, a different boolean from the cuts), and points on a grid through the body are inside the result exactly
//! when the closed form puts them there (the body: inside every plane, outside every hole; the cavity: at least the wall inside
//! every kept plane, outside every tube).
//!
//! On any other body the tube crossing a flat wall's offset inside that wall's face is refused, and where a tube only comes
//! near another wall the general shell's result must remove the volume this construction removes ([`tube_construction_disagrees`]).

use crate::boolean::{boolean, Op};
use crate::contain::{Containment, Loc};
use crate::offset::offset_body;
use crate::shell::is_through_hole_wall;
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::{Body, FaceId};
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use ck_topo::mass::mass_props;

/// A hole's axis (frame, z along the axis) and the tube radius `r + t`.
struct Tube {
    frame: Frame,
    rr: f64,
}

/// Grid points per side of the check of [`grid_agrees`] (`GRID`^3 points, each classified once against the result).
const GRID: usize = 14;

/// Points of [`grid_agrees`] where the ray classifier disagrees with the closed form that get a second opinion; past them the
/// check fails.
const SECOND_OPINIONS: usize = 16;

/// Curve and surface evaluations the second opinions of one [`grid_agrees`] may spend (about a second); past them the check
/// fails. The nearest-feature classifier falls back to a winding-number integral for points well inside a small body, so one
/// opinion can cost a million evaluations: this bounds the check's work whatever the body.
pub(crate) const SECOND_OPINION_EVALS: u64 = 8_000_000;

thread_local! {
    /// Points the hole-tube checks have classified against a body on this thread, and of them those that took a second opinion
    /// ([`check_classifications`], [`check_second_opinions`]).
    static CLASSIFIED: std::cell::Cell<(u64, u64)> = const { std::cell::Cell::new((0, 0)) };
}

/// The number of points the hole-tube construction's check has classified against a body on this thread: deterministic (the
/// same shell classifies the same points on every machine), so a test bounds the check's work by it instead of by seconds.
pub fn check_classifications() -> u64 {
    CLASSIFIED.with(|c| c.get().0)
}

/// Of [`check_classifications`], the points where the ray classifier disagreed with the closed form and the nearest-feature
/// classifier was asked as well.
pub fn check_second_opinions() -> u64 {
    CLASSIFIED.with(|c| c.get().1)
}

fn dbg() -> bool {
    std::env::var_os("CK_OFFSET_DEBUG").is_some()
}

/// The whole-turn through hole walls of `body` that are not opened.
fn through_holes(body: &Body, open: &[FaceId]) -> Vec<FaceId> {
    body.face_ids()
        .filter(|&f| !open.contains(&f) && is_through_hole_wall(body, f) && body.face_edges(f).into_iter().any(|e| body.is_seam(e)))
        .collect()
}

/// The closed form of a body that is a convex polyhedron with through holes: every plane of it (outward normal, constant,
/// opened) and every hole (axis frame, radius). The body is the points inside every plane and outside every hole; the cavity
/// of a shell with wall `t` the points at least `t` inside every kept plane and outside every tube of radius `r + t`.
struct Convex {
    planes: Vec<(Vec3, f64, bool)>,
    holes: Vec<(Frame, f64)>,
}

/// [`Convex`] when every face but the hole walls is a plane and the body with its holes filled is a convex polyhedron (no
/// vertex outside a face's plane); `None` otherwise.
fn convex_with_holes(body: &Body, open: &[FaceId], holes: &[FaceId], tol: f64) -> Option<Convex> {
    let mut planes: Vec<(Vec3, f64, bool)> = vec![];
    let mut cyls: Vec<(Frame, f64)> = vec![];
    let (lo, hi) = body.bbox();
    let scale = 1.0 + lo.len().max(hi.len());
    for f in body.face_ids() {
        let face = body.face(f);
        if holes.contains(&f) {
            let Surface::Cylinder { frame, r } = &face.surface else { return None };
            cyls.push((*frame, *r));
            continue;
        }
        let Surface::Plane { frame } = &face.surface else { return None };
        let n = if face.sense { frame.z } else { -frame.z };
        let c = frame.o.dot(n);
        if body.vertex_ids().any(|v| body.vertex(v).p.dot(n) > c + 1e-9 * scale + tol) {
            return None;
        }
        planes.push((n, c, open.contains(&f)));
    }
    Some(Convex { planes, holes: cyls })
}

/// Where a hole's tube (radius `r` + the hole's wall) comes near the offset of a kept flat wall parallel to its axis.
pub(crate) struct TubeNear {
    /// The tube crosses the wall's offset (it does not only come near it).
    pub crossing: bool,
    /// The body is a convex polyhedron with through holes: [`shell_through_holes`] builds and checks the merged wall.
    pub checked: bool,
    /// The hole's wall and the wall its tube runs into.
    pub hole: FaceId,
    pub wall: FaceId,
}

/// The range along the axis `frame.z` (from `frame.o`) that the hole wall `h` spans.
fn axial_span(body: &Body, h: FaceId, frame: &Frame) -> (f64, f64) {
    let (mut s0, mut s1) = (f64::INFINITY, f64::NEG_INFINITY);
    for e in body.face_edges(h) {
        let ed = body.edge(e);
        for k in 0..=8 {
            let s = (ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / 8.0) - frame.o).dot(frame.z);
            s0 = s0.min(s);
            s1 = s1.max(s);
        }
    }
    (s0, s1)
}

/// Does the strip where a tube of radius `rr` about `frame`'s axis crosses the offset (by `w`) of the flat face `g` (outward
/// normal `n`, `d` from the axis) lie partly inside the face? Sampled across the strip and along the axis over `span`.
#[allow(clippy::too_many_arguments)]
fn strip_in_face(body: &Body, g: FaceId, frame: &Frame, n: Vec3, d: f64, w: f64, rr: f64, span: (f64, f64), tol: f64) -> bool {
    let half = (rr * rr - (d - w) * (d - w)).max(0.0).sqrt();
    let u = n.cross(frame.z);
    for i in 0..=8 {
        let s = span.0 + (span.1 - span.0) * (0.02 + 0.96 * i as f64 / 8.0);
        for k in [-1.0, -0.5, 0.0, 0.5, 1.0] {
            let q = frame.o + frame.z * s + n * d + u * (k * half);
            if crate::boolean::classify::point_in_face(body, g, q, tol) != crate::boolean::classify::Where::Out {
                return true;
            }
        }
    }
    false
}

/// Whether a through hole's tube (radius `r + wall(hole)`) comes within a thousandth of its radius (at least 4e-4) of the
/// offset of a kept plane parallel to its axis, and whether it crosses it. On a convex polyhedron with through holes the
/// general shell's offset cavity then crosses itself or is pinched there, so [`shell_through_holes`] is tried first, and where
/// the tube crosses, the general cavity (which leaves out the overlap) is not used at all. On any other body only a crossing
/// inside the flat wall's face is reported: no construction here is checked on such a body, so the shell refuses it.
/// A crossing is reported before a near miss.
pub(crate) fn tube_near_wall(body: &Body, open: &[FaceId], wall: &dyn Fn(FaceId) -> f64, tol: f64) -> Option<TubeNear> {
    let holes = through_holes(body, open);
    if holes.is_empty() {
        return None;
    }
    let checked = convex_with_holes(body, open, &holes, 1e-6).is_some();
    let mut best: Option<TubeNear> = None;
    for &h in &holes {
        let Surface::Cylinder { frame, r } = &body.face(h).surface else { continue };
        let rr = r + wall(h);
        let span = axial_span(body, h, frame);
        for g in body.face_ids() {
            if g == h || open.contains(&g) {
                continue;
            }
            let face = body.face(g);
            let Surface::Plane { frame: pf } = &face.surface else { continue };
            if pf.z.dot(frame.z).abs() > 1e-9 {
                continue;
            }
            let n = if face.sense { pf.z } else { -pf.z };
            let d = (pf.o - frame.o).dot(n);
            let gap = (d - wall(g)) - rr;
            // (the general shell refuses offsets closer than 2e-4 as pinched: those come here too)
            if !(d > *r) || gap >= (1e-3 * rr).max(4e-4) {
                continue;
            }
            let crossing = gap < 0.0;
            if !checked && (!crossing || !strip_in_face(body, g, frame, n, d, wall(g), rr, span, tol)) {
                continue;
            }
            if best.as_ref().map_or(true, |b| crossing && !b.crossing) {
                best = Some(TubeNear { crossing, checked, hole: h, wall: g });
            }
        }
    }
    best
}

/// The hollowed body by the hole-tube construction, with the tubes: `body` offset by `-wall(f)` on its kept faces (the opened
/// ones pushed out, the hole walls `holes` left where they are), less the tube of radius `r + wall(hole)` about each hole's
/// axis, cut from `body`. `None` when a step fails.
fn tube_construction(body: &Body, open: &[FaceId], holes: &[FaceId], wall: &dyn Fn(FaceId) -> f64, tol: f64) -> Option<(Body, Vec<(Tube, Body)>)> {
    let (lo, hi) = body.bbox();
    let tmax = body.face_ids().filter(|f| !open.contains(f)).map(|f| wall(f)).fold(0.0f64, f64::max);
    if !(tmax > 0.0) || !tmax.is_finite() {
        return None;
    }
    let ov = (0.25 * tmax).max(tmax.min(10.0 * tol));
    let cav_a = match offset_body(body, &|f| if open.contains(&f) { ov } else if holes.contains(&f) { 0.0 } else { -wall(f) }) {
        Ok(c) => c,
        Err(e) => {
            if dbg() {
                eprintln!("shell (through holes): offset failed: {:?}", e.detail);
            }
            return None;
        }
    };
    let diag = (hi - lo).len();
    let corners: Vec<Vec3> = (0..8).map(|i| Vec3::new(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z })).collect();
    let mut tubes: Vec<(Tube, Body)> = vec![];
    for &h in holes {
        let Surface::Cylinder { frame, r } = &body.face(h).surface else { return None };
        let rr = r + wall(h);
        let along: Vec<f64> = corners.iter().map(|c| (*c - frame.o).dot(frame.z)).collect();
        let pad = 0.1 * diag + ov + tmax;
        let (s0, s1) = (along.iter().cloned().fold(f64::INFINITY, f64::min) - pad, along.iter().cloned().fold(f64::NEG_INFINITY, f64::max) + pad);
        let prof = Profile::new(*frame, vec![ProfileRegion { outer: ProfileLoop::new(vec![ProfileSeg::circle("tube", Vec2::new(0.0, 0.0), rr)]), holes: vec![] }]);
        let mut tube = extrude("ShellTube", &prof, ExtrudeOpts { s0, s1, dir: None, draft: 0.0 }).ok()?;
        // the tube's wall is the offset of the hole's wall: it takes its name (and pairs with it in the cut below)
        for f in tube.face_ids().collect::<Vec<_>>() {
            if matches!(tube.face(f).surface, Surface::Cylinder { .. }) {
                tube.faces[f.idx()].name = body.face(h).name.clone();
            }
        }
        tubes.push((Tube { frame: *frame, rr }, tube));
    }
    let mut cav = cav_a;
    for (_, tube) in &tubes {
        match boolean(&cav, tube, Op::Cut, tol) {
            Ok(o) if !o.no_effect && o.body.num_faces() > 0 && o.mismatch.is_none() => cav = o.body,
            Ok(_) => return None,
            Err(e) => {
                if dbg() {
                    eprintln!("shell (through holes): tube cut failed: {e}");
                }
                return None;
            }
        }
    }
    // a face of the body and the cavity face with its name are parallel (an offset, or the hole and its tube): never cut
    let pairs: Vec<(FaceId, FaceId)> = body
        .face_ids()
        .filter_map(|a| {
            let m: Vec<FaceId> = cav.face_ids().filter(|&b| cav.face(b).name == body.face(a).name).collect();
            (m.len() == 1).then(|| (a, m[0]))
        })
        .collect();
    let out = {
        let _skip = crate::boolean::imprint::skip_pairs(pairs);
        boolean(body, &cav, Op::Cut, tol)
    };
    let out = match out {
        Ok(o) if !o.no_effect && o.body.num_faces() > 0 => o,
        Ok(_) => return None,
        Err(e) => {
            if dbg() {
                eprintln!("shell (through holes): cavity cut failed: {e}");
            }
            return None;
        }
    };
    let mut b = out.body;
    b.number_split_faces();
    Some((b, tubes))
}

/// The hollowed body, or `None` when the body is not a convex polyhedron with whole-turn through hole walls, any step fails,
/// or a check disagrees (the caller then keeps its own refusal).
pub(crate) fn shell_through_holes(body: &Body, open: &[FaceId], t: f64, tol: f64) -> Option<Body> {
    if !(t > 0.0) || !t.is_finite() || open.is_empty() || body.lump_ids().count() != 1 {
        return None;
    }
    let holes = through_holes(body, open);
    if holes.is_empty() {
        return None;
    }
    let cf = convex_with_holes(body, open, &holes, tol)?;
    let (b, tubes) = tube_construction(body, open, &holes, &|_| t, tol)?;
    // a tube that only touches another wall (tangent, or within a few tolerances) pinches the cavity or the wall to nothing
    let crossing = ck_check::loop_issues(&b, 1e-6).into_iter().find(|i| matches!(i.code, "LOOP_CROSS" | "LOOP_SELF_INTERSECT"));
    let pinch = if crossing.is_none() { crate::shell_check::pinched_wall(&b, 10.0 * tol) } else { None };
    if crossing.is_some() || pinch.is_some() {
        if dbg() {
            eprintln!("shell (through holes): walls cross or touch in the result: {:?} {:?}", crossing.map(|i| (i.code, i.entity, i.detail)), pinch);
        }
        return None;
    }
    let issues = ck_check::validate(&b, 1e-6);
    if !issues.is_empty() && issues.len() > ck_check::validate(body, 1e-6).len() {
        if dbg() {
            eprintln!("shell (through holes): invalid result: {} {}", issues[0].code, issues[0].detail);
        }
        return None;
    }
    // (the check's cavity ends flush on the opened faces, so all of it lies in the body)
    let Ok(cav_flush) = offset_body(body, &|f| if open.contains(&f) || holes.contains(&f) { 0.0 } else { -t }) else { return None };
    if !volume_agrees(body, &b, &cav_flush, &tubes, tol) || !grid_agrees(body, &b, &cf, t, &tubes, tol) {
        return None;
    }
    Some(b)
}

/// The volume the shell removed equals the (flush) offset cavity's volume less its overlap with each tube, the overlap found by an
/// intersection (overlapping tubes count twice and fail the check: refused rather than unchecked).
fn volume_agrees(body: &Body, got: &Body, cav_a: &Body, tubes: &[(Tube, Body)], tol: f64) -> bool {
    let (v0, v1, va) = (mass_props(body).volume, mass_props(got).volume, mass_props(cav_a).volume);
    let mut inside_tubes = 0.0;
    for (_, tube) in tubes {
        match boolean(cav_a, tube, Op::Intersect, tol) {
            Ok(o) => inside_tubes += if o.body.num_faces() == 0 { 0.0 } else { mass_props(&o.body).volume },
            Err(_) => return false,
        }
    }
    let want = va - inside_tubes;
    let ok = want > 0.0 && ((v0 - v1) - want).abs() <= 1e-7 * v0;
    if dbg() {
        eprintln!("shell (through holes): removed {:.12} want {:.12} ({})", v0 - v1, want, if ok { "agrees" } else { "DISAGREES" });
    }
    ok
}

/// Points on a grid through the body's box, and fine patches where a tube comes near a kept plane's offset (across the
/// merged strip, or the narrow channel left beside it) and round each cavity corner a tube passes near (the pockets): inside
/// the result exactly when the closed form puts them in the body and not in the cavity. Both are closed forms (`cf`): the body
/// is the points inside every plane and outside every hole, the cavity the points at least `t` inside every kept plane and
/// outside every tube; nothing of the construction is used. Points within a margin of any of those surfaces, and points the
/// classifier calls `On`, are skipped. The result is classified by ray parity (`Containment`, at the modelling tolerance, so a
/// ray that passes within it of an edge is not counted and another ray is cast): its work per point is the same at any scale
/// and pose. (The nearest-feature classifier used before falls back to its winding-number integral for points whose nearest
/// feature lies over a hundredth of the body's diagonal away, unless a far-point test settles them; that test needs a point a
/// thousand absolute tolerances off the boundary, so at a scale of 0.001 it settled few: 87 s for the grid, 1 to 2.5 s at
/// scale 1, 50 s with a leaning hole.)
fn grid_agrees(body: &Body, got: &Body, cf: &Convex, t: f64, tubes: &[(Tube, Body)], tol: f64) -> bool {
    let (lo, hi) = body.bbox();
    let d = hi - lo;
    let pos = lo.len().max(hi.len());
    let margin = 1e-9 * (1.0 + pos) + 10.0 * tol;
    // the result moved to the body's box centre, where it is classified: far from the origin a ray's hits and the face
    // tests lose the modelling tolerance to rounding (at 1e5 it is a few ulps), and the classifiers disagree with the body
    let c0 = (lo + hi) * 0.5;
    let mut local = got.clone();
    local.transform(&ck_core::xform::Xform::translation(-c0));
    let cont = Containment::new(&local, tol);
    let rho = |fr: &Frame, p: Vec3| {
        let q = p - fr.o;
        (q - fr.z * q.dot(fr.z)).len()
    };
    // whether the result and the closed form agree at `p`; `None` when the point is not judged
    let classified = std::cell::Cell::new(0u64);
    let second_evals = std::cell::Cell::new(0u64);
    let second = std::cell::Cell::new(0usize);
    let first_bad: std::cell::Cell<Option<Vec3>> = std::cell::Cell::new(None);
    let check = |p: Vec3| -> Option<bool> {
        let (mut near, mut in_body, mut deep) = (false, true, true);
        for &(n, c, open) in &cf.planes {
            let depth = c - p.dot(n);
            near |= depth.abs() <= margin;
            in_body &= depth > 0.0;
            if !open {
                near |= (depth - t).abs() <= margin;
                deep &= depth > t;
            }
        }
        for (fr, r) in &cf.holes {
            let q = rho(fr, p);
            near |= (q - r).abs() <= margin;
            in_body &= q > *r;
        }
        for (tb, _) in tubes {
            let q = rho(&tb.frame, p);
            near |= (q - tb.rr).abs() <= margin;
            deep &= q > tb.rr;
        }
        if near {
            return None;
        }
        let want = in_body && !deep;
        classified.set(classified.get() + 1);
        match cont.classify_point(p - c0, tol) {
            Loc::On => None,
            l if (l == Loc::In) == want => Some(true),
            // a disagreement is confirmed by the nearest-feature classifier (the one the check used before) before it counts:
            // a ray that slipped through a crack the modelling tolerance leaves is not a wrong body. Where the two classifiers
            // disagree with each other the point is not judged; past a few such points, or past SECOND_OPINION_EVALS of
            // work on them, nothing is taken on trust.
            _ => {
                second.set(second.get() + 1);
                if second.get() > SECOND_OPINIONS || second_evals.get() > SECOND_OPINION_EVALS {
                    return Some(false);
                }
                let e0 = ck_core::budget::evals();
                let opinion = ck_topo::region::classify(&local, p - c0, tol);
                second_evals.set(second_evals.get() + (ck_core::budget::evals() - e0));
                match opinion {
                    ck_topo::region::Containment::On => None,
                    // (it agrees with the closed form: the two classifiers disagree with each other, the point is not judged)
                    c if (c == ck_topo::region::Containment::Inside) == want => None,
                    _ => {
                        if first_bad.get().is_none() {
                            first_bad.set(Some(p));
                        }
                        Some(false)
                    }
                }
            }
        }
    };
    let (mut seen, mut bad) = (0usize, 0usize);
    for i in 0..GRID {
        for j in 0..GRID {
            for k in 0..GRID {
                // (offsets that keep the grid off the symmetry planes of a box)
                if let Some(ok) = check(lo + Vec3::new(d.x * ((i as f64 + 0.371) / GRID as f64), d.y * ((j as f64 + 0.613) / GRID as f64), d.z * ((k as f64 + 0.237) / GRID as f64))) {
                    seen += 1;
                    bad += usize::from(!ok);
                }
            }
        }
    }
    let grid_seen = seen;
    // the patches, at three heights along each tube's axis inside the body
    let corners: Vec<Vec3> = (0..8).map(|i| Vec3::new(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z })).collect();
    const PATCH: usize = 8;
    for (tb, _) in tubes {
        let (fr, rr) = (&tb.frame, tb.rr);
        let along: Vec<f64> = corners.iter().map(|c| (*c - fr.o).dot(fr.z)).collect();
        let (s0, s1) = (along.iter().cloned().fold(f64::INFINITY, f64::min), along.iter().cloned().fold(f64::NEG_INFINITY, f64::max));
        let kept: Vec<(Vec3, f64)> = cf.planes.iter().filter(|p| !p.2 && p.0.dot(fr.z).abs() <= 1e-9).map(|p| (p.0, p.1)).collect();
        for h in [0.3, 0.5, 0.7] {
            let a = fr.o + fr.z * (s0 + (s1 - s0) * h);
            // across the strip where the tube meets a kept plane's offset (or the channel between them)
            for &(n, c) in &kept {
                let dist = c - a.dot(n) - t;
                let gap = dist - rr;
                if gap.abs() > t {
                    continue;
                }
                let u = n.cross(fr.z);
                let half = (rr * rr - dist.min(rr) * dist.min(rr)).max(0.0).sqrt() + 2.0 * gap.abs() + 8.0 * margin;
                let band = 3.0 * gap.abs() + 8.0 * margin;
                let foot = a + n * dist;
                for i in 0..PATCH {
                    for j in 0..PATCH {
                        let x = -half + 2.0 * half * ((i as f64 + 0.43) / PATCH as f64);
                        let y = -band + 2.0 * band * ((j as f64 + 0.57) / PATCH as f64);
                        if let Some(ok) = check(foot + u * x + n * y) {
                            seen += 1;
                            bad += usize::from(!ok);
                        }
                    }
                }
            }
            // round each cavity corner (two kept planes' offsets meeting) the tube passes near: the pocket between them
            for (k, &(n1, c1)) in kept.iter().enumerate() {
                for &(n2, c2) in &kept[k + 1..] {
                    let w = n1.cross(n2);
                    if w.len() < 1e-6 {
                        continue;
                    }
                    // the corner line's point in the plane through `a` square to the axis
                    let (m1, m2) = (c1 - t - a.dot(n1), c2 - t - a.dot(n2));
                    let g = n1.dot(n2);
                    let det = 1.0 - g * g;
                    let q = a + n1 * ((m1 - g * m2) / det) + n2 * ((m2 - g * m1) / det);
                    let off = (q - a).len() - rr;
                    if off.abs() > t {
                        continue;
                    }
                    let half = 2.0 * off.abs() + 8.0 * margin;
                    let (e1, e2) = (n1.cross(fr.z), n2.cross(fr.z));
                    for i in 0..PATCH {
                        for j in 0..PATCH {
                            let x = -half + 2.0 * half * ((i as f64 + 0.43) / PATCH as f64);
                            let y = -half + 2.0 * half * ((j as f64 + 0.57) / PATCH as f64);
                            if let Some(ok) = check(q + e1 * x + e2 * y) {
                                seen += 1;
                                bad += usize::from(!ok);
                            }
                        }
                    }
                }
            }
        }
    }
    let classified = classified.get();
    CLASSIFIED.with(|c| {
        let (n, m) = c.get();
        c.set((n + classified, m + second.get() as u64));
    });
    let ok = bad == 0 && grid_seen > GRID * GRID * GRID / 2;
    if dbg() {
        eprintln!(
            "shell (through holes): grid and patches {seen} points ({classified} classified, {} second opinions), {bad} disagree{}",
            second.get(),
            first_bad.get().map_or(String::new(), |p| format!(", first at ({:.9}, {:.9}, {:.9})", p.x, p.y, p.z))
        );
    }
    ok
}

/// Does the segment `p0`-`p1` meet the box `bx` grown by `pad` on every side (slabs)?
fn segment_meets_box(p0: Vec3, p1: Vec3, bx: &crate::bvh::Aabb, pad: f64) -> bool {
    let (a, b) = ([p0.x, p0.y, p0.z], [p1.x, p1.y, p1.z]);
    let (lo, hi) = ([bx.min.x - pad, bx.min.y - pad, bx.min.z - pad], [bx.max.x + pad, bx.max.y + pad, bx.max.z + pad]);
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    for k in 0..3 {
        let dk = b[k] - a[k];
        if dk.abs() < 1e-300 {
            if a[k] < lo[k] || a[k] > hi[k] {
                return false;
            }
            continue;
        }
        let (u, v) = ((lo[k] - a[k]) / dk, (hi[k] - a[k]) / dk);
        t0 = t0.max(u.min(v));
        t1 = t1.min(u.max(v));
        if t0 > t1 {
            return false;
        }
    }
    true
}

/// A hollowed body `got` built the general way on a body of analytic faces with through holes (one the closed form does not
/// cover, or where the checked construction was not confirmed), checked where a hole's tube comes near another kept wall
/// (that face's box within the tube's radius plus its wall of the hole's axis): the hole-tube construction must remove the
/// same volume. Where it does not, the tube runs into the other wall and the general cavity has left the overlap out:
/// `Some(why)`. `None` when nothing is near, the two agree, or the construction does not build (no evidence either way).
pub(crate) fn tube_construction_disagrees(body: &Body, open: &[FaceId], wall: &dyn Fn(FaceId) -> f64, tol: f64, got: &Body) -> Option<String> {
    // (on analytic faces only: both cavities are then exact offsets and agree to rounding where both are right; fitted
    // free-form offsets differ from each other by their fit)
    let analytic = |f: FaceId| matches!(body.face(f).surface, Surface::Plane { .. } | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } | Surface::Torus { .. });
    if !body.face_ids().all(analytic) {
        return None;
    }
    let holes = through_holes(body, open);
    if holes.is_empty() {
        return None;
    }
    let (lo, hi) = body.bbox();
    let margin = 1e-6 * (hi - lo).len() + 10.0 * tol;
    let near = holes.iter().any(|&h| {
        let Surface::Cylinder { frame, r } = &body.face(h).surface else { return false };
        let rr = r + wall(h);
        let (s0, s1) = axial_span(body, h, frame);
        let (p0, p1) = (frame.o + frame.z * s0, frame.o + frame.z * s1);
        let mine = body.face_edges(h);
        body.face_ids().any(|g| {
            g != h && !open.contains(&g) && !body.face_edges(g).iter().any(|e| mine.contains(e)) && segment_meets_box(p0, p1, &crate::bvh::face_box(body, g), rr + wall(g) + margin)
        })
    });
    if !near {
        return None;
    }
    let (out, _) = tube_construction(body, open, &holes, wall, tol)?;
    let (v0, va, vb) = (mass_props(body).volume, mass_props(got).volume, mass_props(&out).volume);
    if dbg() {
        eprintln!("shell (through holes): general result {va:.12}, hole-tube construction {vb:.12}");
    }
    if (va - vb).abs() <= 1e-9 * v0.abs() {
        return None;
    }
    Some(format!("the hollowed body holds {va:.6} mm3 where the walls merged round the hole leave {vb:.6} mm3"))
}
