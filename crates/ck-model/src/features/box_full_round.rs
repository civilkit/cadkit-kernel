//! The full round with spherical ends: a box whose four edges along one direction and the four edges round the face at
//! one end of them are filleted with a radius of exactly half the box's narrower width. The rounds of the two edges along
//! each narrow side then meet (the narrow side faces vanish: the ends are half cylinders), the rounds of the two long edges
//! of the end face meet (the end face vanishes: a half cylinder along the box), and the round of each short edge of the end
//! face, a circle of radius `r` rounded with `r`, is a quarter sphere. The ordinary builders refuse this as overlapping
//! rounds (every face the rounds run onto is consumed); it is built here directly as the union of two exact solids that
//! share one planar face: the stadium prism below the end face's rounds (an extrusion) and the half capsule over it (a
//! revolve of half its profile through 180 degrees about the long axis).
//!
//! The result is judged on its own: a valid closed solid of the analytic volume
//! `(H - r) (2 r (A - 2 r) + pi r^2) + pi r^2 (A - 2 r) / 2 + 2 pi r^3 / 3`, inside the box. A radius over half the
//! width is refused here with the reason and that limit.

use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_ops::blend::BlendError;
use ck_topo::body::{Body, EdgeId, FaceId, FaceName};
use ck_topo::make::{ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::f64::consts::{FRAC_PI_2, PI};

/// The size refusal parameter that names the exact geometric limit of the radius (see `blends::size_refusal`).
pub use ck_ops::blend::validity::EXACT_BOUND;

/// A box seen in its own frame: origin at a corner of the bottom face, `ea` along the long side `a`, `eb` along the
/// narrow side `b`, `ed` up to the face whose edges are rounded.
struct BoxFrame {
    o: Vec3,
    ea: Vec3,
    eb: Vec3,
    ed: Vec3,
    a: f64,
    b: f64,
    h: f64,
}

/// What [`try_build`] made of a selection.
pub enum Outcome {
    Built(Body),
    /// The selection is this configuration but the radius is over half the width (or the result failed its checks).
    Refused(BlendError),
}

fn plane_normal(b: &Body, f: FaceId) -> Option<Vec3> {
    matches!(b.face(f).surface, Surface::Plane { .. }).then(|| b.planar_normal(f).normalize())
}

/// The box and the role of every pick, or `None` when the body is not a lone rectangular box or the picks are not the
/// eight edges (four along one direction, four round the face at one end of them).
fn detect(body: &Body, sel: &[(String, String, Vec3)], tol: f64) -> Option<(BoxFrame, Vec<EdgeId>)> {
    if body.num_faces() != 6 || body.lump_ids().count() != 1 || sel.len() != 8 {
        return None;
    }
    let faces: Vec<FaceId> = body.face_ids().collect();
    let normals: Vec<Vec3> = faces.iter().map(|&f| plane_normal(body, f)).collect::<Option<_>>()?;
    let edges: Vec<EdgeId> = body.edge_ids().filter(|&e| !body.edge_coedges(e).is_empty()).collect();
    if edges.len() != 12 || !edges.iter().all(|&e| matches!(body.edge(e).curve, ck_geom::curve::Curve::Line { .. })) {
        return None;
    }
    let mut picked: Vec<EdgeId> = vec![];
    for (fa, fb, at) in sel {
        let e = ck_ops::blend::build::find_edge(body, fa, fb, *at)?;
        if picked.contains(&e) {
            return None;
        }
        picked.push(e);
    }
    // the end face: the one face whose four edges are all picked
    let ends: Vec<usize> = (0..6).filter(|&i| body.face_edges(faces[i]).iter().all(|e| picked.contains(e)) && body.face_edges(faces[i]).len() == 4).collect();
    if ends.len() != 1 {
        return None;
    }
    let top = faces[ends[0]];
    let ed = normals[ends[0]];
    let dir = |e: EdgeId| {
        let ed_ = body.edge(e);
        (body.vertex(ed_.v1).p - body.vertex(ed_.v0).p).normalize()
    };
    // the other four picks run along the end face's normal
    let others: Vec<EdgeId> = picked.iter().copied().filter(|e| !body.face_edges(top).contains(e)).collect();
    if others.len() != 4 || !others.iter().all(|&e| dir(e).cross(ed).len() < 1e-9) {
        return None;
    }
    // every face normal is along one of three perpendicular axes
    let top_edges = body.face_edges(top);
    let (d0, d1) = (dir(top_edges[0]), top_edges.iter().map(|&e| dir(e)).find(|d| d.dot(dir(top_edges[0])).abs() < 1e-9)?);
    if !normals.iter().all(|n| [d0, d1, ed].iter().any(|a| n.cross(*a).len() < 1e-9)) {
        return None;
    }
    let pts: Vec<Vec3> = body.vertex_ids().map(|v| body.vertex(v).p).collect();
    if pts.len() != 8 {
        return None;
    }
    let span = |a: Vec3| {
        let (lo, hi) = pts.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), p| (l.min(p.dot(a)), h.max(p.dot(a))));
        (lo, hi - lo)
    };
    let ((l0, s0), (l1, s1), (ld, h)) = (span(d0), span(d1), span(ed));
    // long side `a`, narrow side `b`; right-handed (ea, eb, ed)
    let (mut ea, mut la, a, eb, lb, b) = if s0 >= s1 { (d0, l0, s0, d1, l1, s1) } else { (d1, l1, s1, d0, l0, s0) };
    if ea.cross(eb).dot(ed) < 0.0 {
        ea = -ea;
        la = -(la + a);
    }
    let o = ea * la + eb * lb + ed * ld;
    // all eight corners are the box's (a cuboid, not a frustum)
    let snap = 10.0 * tol + 1e-9 * (a + b + h);
    for p in &pts {
        let q = *p - o;
        let on = |x: f64, len: f64| x.abs() <= snap || (x - len).abs() <= snap;
        if !(on(q.dot(ea), a) && on(q.dot(eb), b) && on(q.dot(ed), h)) {
            return None;
        }
    }
    // the end face is the one at `ed * h`
    if (body.vertex(body.edge(top_edges[0]).v0).p - o).dot(ed) < h - snap {
        return None;
    }
    Some((BoxFrame { o, ea, eb, ed, a, b, h }, picked))
}

/// The analytic volume of the box `a x b x h` with the eight edges rounded by `r = b / 2`.
pub fn volume(a: f64, h: f64, r: f64) -> f64 {
    (h - r) * (2.0 * r * (a - 2.0 * r) + PI * r * r) + PI * r * r * (a - 2.0 * r) / 2.0 + 2.0 * PI * r * r * r / 3.0
}

/// The full round with spherical ends of `sel` on `body` at radius `r` (see the module doc). `None` when the selection is
/// not that configuration or the radius is under half the width (the ordinary builders take it).
pub fn try_build(body: &Body, sel: &[(String, String, Vec3)], r: f64, feature: &str, tol: f64) -> Option<Outcome> {
    let (bf, picked) = detect(body, sel, tol)?;
    let BoxFrame { o, ea, eb, ed, a, b, h } = bf;
    let snap = 10.0 * tol + 1e-9 * (a + b + h);
    let half = 0.5 * b;
    let limit = |detail: String| {
        let mut e = BlendError::detail("blendOverflow", &detail);
        e.params.push(("hint".into(), format!("use a radius of {} or less: at half the width the rounds meet in a full round with spherical ends", fmt(half))));
        e.params.push((EXACT_BOUND.into(), format!("{half}")));
        Outcome::Refused(e)
    };
    if r > half + snap {
        return Some(limit(format!(
            "{feature}: the radius {} is more than half the {} mm width of the box: the rounds of its two long edges already meet across it at {}",
            fmt(r),
            fmt(b),
            fmt(half)
        )));
    }
    if r < half - snap || h - half <= snap {
        return None;
    }
    let r = half;
    let fail = |why: &str| {
        let mut e = BlendError::detail("blendFailed", &format!("{feature}: the full round with spherical ends of radius {} could not be built: {why}", fmt(r)));
        e.params.push(("hint".into(), format!("use a radius under {}", fmt(half))));
        Some(Outcome::Refused(e))
    };
    // the stadium prism, from the bottom to the end face's rounds
    let straight = a - 2.0 * r > snap;
    let mut st = vec![];
    if straight {
        st.push(ProfileSeg::line("s0", Vec2::new(r, 0.0), Vec2::new(a - r, 0.0)));
    }
    st.push(ProfileSeg::arc("s1", Vec2::new(a - r, r), Vec2::new(a - r, 0.0), Vec2::new(a - r, 2.0 * r)));
    if straight {
        st.push(ProfileSeg::line("s2", Vec2::new(a - r, 2.0 * r), Vec2::new(r, 2.0 * r)));
    }
    st.push(ProfileSeg::arc("s3", Vec2::new(r, r), Vec2::new(r, 2.0 * r), Vec2::new(r, 0.0)));
    let pr1 = Profile::new(Frame { o, x: ea, y: eb, z: ed }, vec![ProfileRegion { outer: ProfileLoop::new(st), holes: vec![] }]);
    let Ok(prism) = ck_topo::make::extrude("fr", &pr1, ExtrudeOpts::blind(h - r)) else { return fail("the stadium prism") };
    // the half capsule: half its profile (above the long axis) revolved through 180 degrees about that axis
    let mut cp = vec![ProfileSeg::line("c0", Vec2::new(0.0, 0.0), Vec2::new(a, 0.0))];
    cp.push(ProfileSeg::arc("c1", Vec2::new(a - r, 0.0), Vec2::new(a, 0.0), Vec2::new(a - r, r)));
    if straight {
        cp.push(ProfileSeg::line("c2", Vec2::new(a - r, r), Vec2::new(r, r)));
    }
    cp.push(ProfileSeg::arc("c3", Vec2::new(r, 0.0), Vec2::new(r, r), Vec2::new(0.0, 0.0)));
    let ax_o = o + eb * r + ed * (h - r);
    let pr2 = Profile::new(Frame { o: ax_o, x: ea, y: ed, z: ea.cross(ed) }, vec![ProfileRegion { outer: ProfileLoop::new(cp), holes: vec![] }]);
    let Ok(cap) = ck_topo::make::revolve::revolve("fr", &pr2, ax_o, ea, -FRAC_PI_2, FRAC_PI_2) else { return fail("the half capsule") };
    let Ok(u) = ck_ops::boolean::apply::boolean(&prism, &cap, ck_ops::boolean::Op::Union, tol) else { return fail("the union of the prism and the half capsule") };
    let mut out = u.body;
    // names: the bottom and the two long sides keep the box's, the round faces are the picks' blend faces
    let face_with = |n: Vec3| body.face_ids().find(|&f| plane_normal(body, f).is_some_and(|m| m.dot(n) > 1.0 - 1e-9));
    let pick_k = |pred: &dyn Fn(EdgeId) -> bool| picked.iter().position(|&e| pred(e)).map(|k| k as u32);
    let mid = |e: EdgeId| (body.edge_mid(e) - o).dot(ea);
    let along = |e: EdgeId, d: Vec3| {
        let x = body.edge(e);
        (body.vertex(x.v1).p - body.vertex(x.v0).p).normalize().cross(d).len() < 1e-9
    };
    let k_vert = |lo: bool| pick_k(&|e| along(e, ed) && (mid(e) < 0.5 * a) == lo);
    let k_long = pick_k(&|e| along(e, ea) && !along(e, ed));
    let k_short = |lo: bool| pick_k(&|e| along(e, eb) && (mid(e) < 0.5 * a) == lo);
    let mut names: Vec<(FaceId, FaceName)> = vec![];
    for f in out.face_ids() {
        let name = match &out.face(f).surface {
            Surface::Plane { .. } => {
                let n = out.planar_normal(f).normalize();
                face_with(n).map(|g| body.face(g).name.clone())
            }
            Surface::Cylinder { frame, .. } if frame.z.cross(ed).len() < 1e-9 => k_vert((frame.o - o).dot(ea) < 0.5 * a).map(|k| FaceName::blend(feature, k)),
            Surface::Cylinder { .. } => k_long.map(|k| FaceName::blend(feature, k)),
            Surface::Sphere { frame, .. } => k_short((frame.o - o).dot(ea) < 0.5 * a).map(|k| FaceName::blend(feature, k)),
            _ => None,
        };
        let Some(name) = name else { return fail("a face of the result is not one of the round's") };
        names.push((f, name));
    }
    for (f, n) in names {
        out.faces[f.idx()].name = n;
    }
    // judged on its own: a valid solid of the analytic volume, inside the box
    if ck_check::validate(&out, tol).len() > ck_check::validate(body, tol).len() {
        return fail("the result is not a valid solid");
    }
    let v: f64 = out.lump_ids().map(|l| ck_topo::mass::signed_volume(&out, &ck_topo::mass::lump_faces(&out, l))).sum();
    let want = volume(a, h, r);
    if (v - want).abs() > 1e-6 * want + snap * (a * b + b * h + h * a) {
        return fail(&format!("its volume {v:.6} is not the analytic {want:.6}"));
    }
    let ((li, hi), (lo, ho)) = (body.bbox(), out.bbox());
    if [li.x - lo.x, li.y - lo.y, li.z - lo.z, ho.x - hi.x, ho.y - hi.y, ho.z - hi.z].iter().any(|d| *d > snap) {
        return fail("it reaches past the box");
    }
    Some(Outcome::Built(out))
}

fn fmt(x: f64) -> String {
    let s = format!("{:.4}", x);
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}
