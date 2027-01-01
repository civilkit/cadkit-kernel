//! Verification that avoids the boolean difference where the answer is already known.
//!
//! `ck_recog::rebuild::verify` measures the symmetric difference with our booleans. Two bodies whose surfaces agree to
//! 1e-8 but not bit for bit (an imported torus whose centre carries a few 1e-6 of noise, rebuilt from a sketch) can
//! send that boolean into near-coincident-surface work that does not finish. Two cheap cases are decided without it:
//!
//! * volume or area differ by more than 1e-3: the rebuild is wrong, and the difference volume would only say by how
//!   much;
//! * every face of the import has a face of the rebuild with the same surface (kind, parameters) and area, and
//!   volume and area agree to 1e-6: the same body (reported with no symmetric difference volume).
//!
//! Anything else goes to the boolean verification.

use ck_geom::Vec3;
use std::collections::HashMap;
use ck_recog::model::{Kind, Model};
use ck_recog::rebuild::Verify;
use ck_topo::body::{Body, FaceId};

/// The body's faces by surface, with a circle swept along its own normal taken as the cylinder it is (a round section
/// swept along the straight piece of a path is built as a surface of extrusion: the same surface as the file's cylinder).
fn model(b: &Body) -> Model<'_> {
    use ck_geom::curve::Curve;
    use ck_geom::surface::Surface;
    let m = Model::new(b);
    let mut over = vec![];
    for &f in &m.faces {
        let face = b.face(f);
        let Surface::Extrusion { profile, dir } = &face.surface else { continue };
        let Curve::Circle { frame, r } = profile.as_ref() else { continue };
        let Some(a) = dir.try_normalize() else { continue };
        if a.cross(frame.z).len() > 1e-9 {
            continue;
        }
        let (p, n) = (face.surface.eval(0.0, 0.0), face.surface.normal(0.0, 0.0));
        let radial = (p - frame.o) - a * (p - frame.o).dot(a);
        over.push((f, Kind::Cyl { o: frame.o, a, r: *r, convex: (n.dot(radial) > 0.0) == face.sense }));
    }
    if over.is_empty() {
        m
    } else {
        m.with_kinds(&over)
    }
}

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * (1.0 + a.abs().max(b.abs()))
}

fn same_axis(o1: Vec3, a1: Vec3, o2: Vec3, a2: Vec3, tol: f64) -> bool {
    a1.cross(a2).len() < 1e-7 && (o2 - o1).cross(a1).len() < tol
}

pub fn same_surface(x: &Kind, y: &Kind, tol: f64) -> bool {
    match (x, y) {
        (Kind::Plane { n: n1, d: d1 }, Kind::Plane { n: n2, d: d2 }) => (*n1 - *n2).len() < 1e-7 && close(*d1, *d2, tol),
        (Kind::Cyl { o: o1, a: a1, r: r1, .. }, Kind::Cyl { o: o2, a: a2, r: r2, .. }) => same_axis(*o1, *a1, *o2, *a2, tol * 10.0) && close(*r1, *r2, tol),
        (Kind::Cone { o: o1, a: a1, r0: r1, half: h1, .. }, Kind::Cone { o: o2, a: a2, r0: r2, half: h2, .. }) => {
            // the frame origin may sit anywhere on the axis: compare the apex instead
            let apex = |o: Vec3, a: Vec3, r: f64, h: f64| o + a * (-r / h.tan());
            same_axis(*o1, *a1, *o2, *a2, tol * 10.0) && close(h1.abs(), h2.abs(), 1e-7) && (apex(*o1, *a1, *r1, *h1) - apex(*o2, *a2, *r2, *h2)).len() < tol * 10.0 * (1.0 + r1.abs())
        }
        (Kind::Sphere { c: c1, r: r1, .. }, Kind::Sphere { c: c2, r: r2, .. }) => (*c1 - *c2).len() < tol * 10.0 && close(*r1, *r2, tol),
        (Kind::Torus { c: c1, a: a1, major: m1, minor: n1, .. }, Kind::Torus { c: c2, a: a2, major: m2, minor: n2, .. }) => {
            (*c1 - *c2).len() < tol * 10.0 && a1.cross(*a2).len() < 1e-7 && close(*m1, *m2, tol) && close(*n1, *n2, tol)
        }
        _ => false,
    }
}

/// Hash of a face's surface and trimming (not of its place in a body).
pub(crate) fn face_hash(b: &Body, f: FaceId) -> u64 {
    let face = b.face(f);
    let mut h = 0xcbf29ce484222325u64;
    let mut mix = |x: u64| {
        h = (h ^ x).wrapping_mul(0x100000001b3);
        h ^= h >> 29;
    };
    mix(face.surface.fingerprint());
    mix(face.sense as u64);
    for &lp in &face.loops {
        mix(0xa5a5);
        for &c in &b.lp(lp).coedges {
            let ed = b.edge(b.coedge(c).edge);
            mix(b.coedge(c).rev as u64);
            for t in [ed.t0, 0.5 * (ed.t0 + ed.t1), ed.t1] {
                let p = ed.curve.eval(t);
                mix(p.x.to_bits());
                mix(p.y.to_bits());
                mix(p.z.to_bits());
            }
        }
    }
    h
}

/// Volume and area of a body (as `ck_topo::mass::mass_props`, to the bit: the same integrals added in the same
/// order) and the area of every face, each face's integral remembered by the kernel: the same file body is measured by every
/// verification (the history is verified again for each reading order tried), and the integral over a free-form
/// face (a blend, a modelled thread) is the cost of a measurement.
pub struct Measure {
    pub volume: f64,
    pub area: f64,
    pub areas: HashMap<FaceId, f64>,
}

pub fn measure(b: &Body) -> Measure {
    let r = ck_topo::mass::ref_point_of(b);
    let (mut volume, mut area, mut first) = (0.0, 0.0, true);
    let mut areas = HashMap::new();
    for l in b.lump_ids() {
        let (mut lv, mut la) = (0.0, 0.0);
        for f in ck_topo::mass::lump_faces(b, l) {
            // (the integral is remembered by the kernel: see `ck_topo::mass::faces_moments`)
            let m = ck_topo::mass::faces_moments(b, &[f], r);
            let (v, a) = (m.volume, m.area);
            lv += v;
            la += a;
            areas.insert(f, a);
        }
        if first {
            (volume, area, first) = (lv, la, false);
        } else {
            volume += lv;
            area += la;
        }
    }
    Measure { volume, area, areas }
}

/// Faces `f` of the import and `g` of the rebuild are walls swept straight along one direction, and the edges of either lie
/// on the other's surface to 1e-6 (the two profiles need not start and end alike).
fn same_extrusion(orig: &Body, f: FaceId, new: &Body, g: FaceId) -> bool {
    use ck_geom::surface::Surface;
    let (s, t) = (&orig.face(f).surface, &new.face(g).surface);
    let (Surface::Extrusion { dir: d, .. }, Surface::Extrusion { dir: e, .. }) = (s, t) else { return false };
    let far = |b: &Body, f: FaceId, t: &Surface| {
        let edges = b.face_edges(f);
        let pts = edges.iter().map(|&e| b.edge(e)).flat_map(|ed| (0..=8).map(|i| ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * i as f64 / 8.0)));
        pts.map(|p| t.distance(p) / (1.0 + p.len())).fold(0.0, f64::max)
    };
    d.normalize().cross(e.normalize()).len() < 1e-7 && far(orig, f, t) < 1e-6 && far(new, g, s) < 1e-6
}

/// The two faces lie on one free-form surface: the very same data, as where the rebuild starts from the file's own solid.
fn same_free_form(orig: &Body, f: FaceId, new: &Body, g: FaceId) -> bool {
    use ck_geom::surface::Surface;
    let (s, t) = (&orig.face(f).surface, &new.face(g).surface);
    matches!(s, Surface::BSpline(_) | Surface::Offset { .. }) && s.kind() == t.kind() && s.fingerprint() == t.fingerprint()
}

/// The two bodies have the same faces: a bijection by surface and area.
fn same_faces(orig: &Body, new: &Body, ao: &HashMap<FaceId, f64>, an: &HashMap<FaceId, f64>) -> bool {
    if orig.num_faces() != new.num_faces() {
        return false;
    }
    let (mo, mn) = (model(orig), model(new));
    let mut free: Vec<(ck_topo::body::FaceId, f64)> = mn.faces.iter().map(|&f| (f, an.get(&f).copied().unwrap_or_else(|| mn.area(f)))).collect();
    for &f in &mo.faces {
        let a = ao.get(&f).copied().unwrap_or_else(|| mo.area(f));
        let Some(i) = free.iter().position(|&(g, ga)| {
            close(a, ga, 1e-6) && (same_surface(mo.kind(f), mn.kind(g), 1e-6) || spun_on_quadric(orig, f, new, g) || same_revolution(orig, f, new, g) || same_extrusion(orig, f, new, g) || same_free_form(orig, f, new, g))
        }) else {
            return false;
        };
        free.swap_remove(i);
    }
    true
}

/// The faces pair one to one: an analytic face with one of the same surface, a free-form face with a free-form face whose box
/// is the same (to 1e-6 of the body's size), the areas within `tol` (relative).
fn paired_faces(orig: &Body, new: &Body, ao: &HashMap<FaceId, f64>, an: &HashMap<FaceId, f64>, tol: f64) -> bool {
    if orig.num_faces() != new.num_faces() {
        return false;
    }
    let (mo, mn) = (model(orig), model(new));
    let (b0, b1) = orig.bbox();
    let size = 1.0 + (b1 - b0).len();
    let boxed = |b: &Body, f: FaceId| b.bbox_of_faces(&[f]);
    let mut free: Vec<(FaceId, f64)> = mn.faces.iter().map(|&f| (f, an.get(&f).copied().unwrap_or_else(|| mn.area(f)))).collect();
    for &f in &mo.faces {
        let a = ao.get(&f).copied().unwrap_or_else(|| mo.area(f));
        let other = matches!(mo.kind(f), Kind::Other(_));
        let Some(i) = free.iter().position(|&(g, ga)| {
            close(a, ga, tol)
                && if other {
                    matches!(mn.kind(g), Kind::Other(_)) && {
                        let (p, q) = (boxed(orig, f), boxed(new, g));
                        (p.0 - q.0).len().max((p.1 - q.1).len()) < 1e-6 * size
                    }
                } else {
                    same_surface(mo.kind(f), mn.kind(g), 1e-6) || spun_on_quadric(orig, f, new, g) || same_revolution(orig, f, new, g)
                }
        }) else {
            return false;
        };
        free.swap_remove(i);
    }
    true
}

/// Faces `f` of the import and `g` of the rebuild both lie on surfaces of revolution (a spun ellipse, a spline profile:
/// no surface parameters to compare) and they are the same surface: the axes agree, and points of either profile,
/// turned about the axis, lie on the other surface to 1e-6.
fn same_revolution(orig: &Body, f: FaceId, new: &Body, g: FaceId) -> bool {
    use ck_geom::surface::Surface;
    let (Surface::Revolution { axis_o: o1, axis: a1, .. }, Surface::Revolution { axis_o: o2, axis: a2, .. }) = (&orig.face(f).surface, &new.face(g).surface) else { return false };
    let (a1, a2) = (a1.normalize(), a2.normalize());
    if a1.cross(a2).len() > 1e-7 || (*o2 - *o1).cross(a1).len() > 1e-6 * (1.0 + (*o2 - *o1).len()) {
        return false;
    }
    let on = |s: &Surface, t: &Surface| -> bool {
        let Surface::Revolution { profile, axis_o, axis } = s else { return false };
        let a = axis.normalize();
        let (t0, t1) = profile.range();
        (0..=8).all(|i| {
            let p = profile.eval(t0 + (t1 - t0) * i as f64 / 8.0);
            [0.0f64, 2.1, 4.2].iter().all(|&phi| {
                let v = p - *axis_o;
                let q = *axis_o + v * phi.cos() + a.cross(v) * phi.sin() + a * (a.dot(v) * (1.0 - phi.cos()));
                (t.closest_point(q).2 - q).len() <= 1e-6 * (1.0 + v.len())
            })
        })
    };
    let (s, t) = (&orig.face(f).surface, &new.face(g).surface);
    on(s, t) && on(t, s)
}

/// Face `f` of the import lies on a stored surface of revolution (a profile curve spun about an axis: how a file keeps
/// a torus whose tube is wider than its ring) and face `g` of the rebuild on a cylinder, sphere or torus that this
/// surface is: points of the profile, turned about the axis, lie on it to 1e-6.
fn spun_on_quadric(orig: &Body, f: FaceId, new: &Body, g: FaceId) -> bool {
    use ck_geom::surface::Surface;
    let Surface::Revolution { profile, axis_o, axis } = &orig.face(f).surface else { return false };
    let sg = &new.face(g).surface;
    if matches!(sg, Surface::Plane { .. }) {
        return false;
    }
    let (t0, t1) = profile.range();
    let a = axis.normalize();
    (0..=8).all(|i| {
        let p = profile.eval(t0 + (t1 - t0) * i as f64 / 8.0);
        [0.0f64, 2.1, 4.2].iter().all(|&phi| {
            // (Rodrigues' rotation of `p` about the axis)
            let v = p - *axis_o;
            let q = *axis_o + v * phi.cos() + a.cross(v) * phi.sin() + a * (a.dot(v) * (1.0 - phi.cos()));
            quadric_dist(sg, q).is_some_and(|d| d <= 1e-6 * (1.0 + v.len()))
        })
    })
}

/// The longest the boolean difference of a rebuild and the file's solid may take, in ms.
const COMPARE_MS: f64 = 20_000.0;

pub fn verify(orig: &Body, new: &Body) -> Verify {
    let (mo, mn) = (measure(orig), measure(new));
    let (vo, vn, ao, an) = (mo.volume, mn.volume, mo.area, mn.area);
    let dv = (vo - vn).abs() / vo.abs().max(1e-12);
    let area_rel = (ao - an).abs() / ao.abs().max(1e-12);
    // (the boxes with the exact extremes of circular arcs: a box from 64 samples of each curve misses a full circle's
    // extreme by up to 0.1% of its radius, and by more where the seam of an arc lies)
    let fbox = |b: &Body| {
        let x = ck_ops::agent::exact_bbox(b, false);
        (x.0, x.1)
    };
    let (b0, b1) = (fbox(orig), fbox(new));
    let bbox_dev = (b0.0 - b1.0).len().max((b0.1 - b1.1).len());
    let rel = dv.max(area_rel);
    let v = |exact: bool, close: bool| Verify { vol_orig: vo, vol_new: vn, sym_diff: None, rel, bbox_dev, area_rel, exact, close };
    if dv > 1e-3 || area_rel > 1e-3 {
        return v(false, false);
    }
    // (the bounding boxes are not compared here: they come from vertices, and a face with no edges, such as a whole
    // sphere, has none; the faces' positions are compared instead)
    let sf = dv < 1e-6 && area_rel < 1e-6 && same_faces(orig, new, &mo.areas, &mn.areas);
    if sf {
        return v(true, true);
    }
    // The same face count, volume and area to 1e-6: first the deviation on the trimmed faces only, bounded in work. The plain
    // measure below also takes quadrature points that lie off a non-convex trimmed face, on neither boundary, fails its
    // limit and leaves the verdict to the boolean difference at the end: minutes on NIST CTC 05's 156 faces, whose rounds
    // pair with the file's to 2.5e-6 in area.
    if dv < 1e-6 && area_rel < 1e-6 && orig.num_faces() == new.num_faces() {
        let lim = 0.05 * vo.abs() / (ao + an).max(1e-12);
        if let Some((_, gap)) = deviation(orig, new, lim, true) {
            if gap.abs() / vo.abs().max(1e-12) < 1e-6 && bbox_dev < 1e-3 * (1.0 + (b0.1 - b0.0).len()) {
                return v(true, true);
            }
        }
    }
    // the same face count, volume and area to 1e-6, yet a face or two do not pair up by area to 1e-6 (a blend's
    // contact line a few micrometres along its support): the boolean difference of two bodies that coincide on every
    // face does not finish (minutes on a part of 150 faces). The volume between the two boundaries decides instead,
    // as it does for `close` below
    // (a quadrature point of a non-convex trimmed face can fall off the face, on neither boundary, and count past `lim`
    // in `shell_deviation`. Where the faces pair one to one, surface for surface with areas within 1e-5, only the samples
    // on their own faces count, as for `close` below: NIST FTC 10, whose four floor planes and one spline face are 2.5e-6
    // off in area against the file's approximated spline edges, 6e-8 of the volume between the boundaries)
    if dv < 1e-6 && area_rel < 1e-6 && orig.num_faces() == new.num_faces() {
        let lim = 0.05 * vo.abs() / (ao + an).max(1e-12);
        let gap = shell_deviation(orig, new, lim).map(|x| x.1).or_else(|| paired_faces(orig, new, &mo.areas, &mn.areas, 1e-5).then(|| deviation(orig, new, lim, true)).flatten().map(|x| x.1));
        if let Some(gap) = gap {
            if gap.abs() / vo.abs().max(1e-12) < 1e-6 && bbox_dev < 1e-3 * (1.0 + (b0.1 - b0.0).len()) {
                return v(true, true);
            }
        }
    }
    // Volume and area to 1e-6 with ANOTHER face count: the same solid with its faces cut otherwise (a fillet built as
    // fitted patches and pieces where the file has one cylinder or torus per round: NIST CTC 05 Fillet1, 3.4e-8 off in
    // volume, 180 faces against 156). It cannot be exact, and the boolean difference below refuses any face count
    // mismatch, while a body a thousand times farther off is accepted as close by the test after this one. The same
    // measure decides here, with hard limits held tighter since the faces do not pair: every sample of either boundary
    // within `lim` of the other, the volume between the two boundaries (`gap`, reported as the symmetric difference it
    // stands for) under 1e-6 of the volume, the boxes together. The largest distance is taken over samples on the
    // trimmed faces only (the quadrature of a non-convex trimmed face also places points off the face, on neither
    // boundary: up to 2.9 mm off on CTC 05's rib rounds). At most `close`, never `exact`.
    if dv < 1e-6 && area_rel < 1e-6 && orig.num_faces() != new.num_faces() {
        let lim = 0.05 * vo.abs() / (ao + an).max(1e-12);
        if let Some((_, gap)) = deviation(orig, new, lim, true) {
            if gap.abs() / vo.abs().max(1e-12) < 1e-6 && bbox_dev < 1e-3 * (1.0 + (b0.1 - b0.0).len()) {
                return Verify { sym_diff: Some(gap), ..v(false, true) };
            }
        }
    }
    // Free-form faces (a loft's lateral surface) never match by surface parameters, and the symmetric difference of
    // two such bodies sends our booleans into near-coincident B-spline work that takes a minute and then fails
    // (leaving `rel` to the volume and area). A body that cannot be exact (volume or area differ by 1e-6 or more)
    // and whose boundary is shown to lie within 1e-3 of the volume of the other's is `close` without them. The
    // boolean still decides the rest: bodies that may be exact, and bodies that are not shown to be close.
    if dv >= 1e-6 || area_rel >= 1e-6 {
        let lim = 0.05 * vo.abs() / (ao + an).max(1e-12);
        let sd = shell_deviation(orig, new, lim);
        if let Some((_, gap)) = sd {
            if gap / vo.abs().max(1e-12) < 1e-3 {
                let ok = rel < 1e-3 && dv < 1e-3 && bbox_dev < 1e-3 * (1.0 + (b0.1 - b0.0).len());
                return v(false, ok);
            }
        }
    }
    // Free-form faces split differently (a modelled thread's helical faces: one patch per profile side in the file,
    // pieces here where other faces cross them): the face counts differ, and the boolean difference of two bodies
    // that coincide on long free-form faces does not finish in a reasonable time. Volume and area agree to 1e-5 and
    // the faces pair up (below): close, not exact.
    // (also with equal face counts when the bodies cannot be exact anyway, volume or area differing by 1e-6 or more: the boolean difference of such bodies runs a minute or more and then fails, and a
    // failed boolean leaves exactly this verdict; the free-form faces are shown to match in area and, from the faces
    // above, the analytic faces in surface)
    if dv < 1e-5 && area_rel < 1e-5 && (orig.num_faces() != new.num_faces() || dv >= 1e-6 || area_rel >= 1e-6) && same_analytic_faces(orig, new, &mo.areas, &mn.areas) {
        let ok = bbox_dev < 1e-3 * (1.0 + (b0.1 - b0.0).len());
        return v(false, ok);
    }
    // Analytic faces only, split differently (a torus face the rebuild cuts in two at its seam) or with a face or two a
    // few 1e-6 off in area (the edges of a torus that touches a plane tangentially, of a cone a plane cuts, made by the
    // booleans to their own tolerance), so that the faces do not pair above: every surface of either body is a surface
    // of the other and carries the same area to 5e-4, with volume and area inside 1e-5. The same solid, close. (The
    // boolean difference of two such bodies, all faces coincident, runs for minutes.)
    if dv < 1e-5 && area_rel < 1e-5 && same_surface_areas(orig, new) {
        let ok = bbox_dev < 1e-3 * (1.0 + (b0.1 - b0.0).len());
        return v(false, ok);
    }
    // Bodies whose face counts differ and that no shortcut above could place within tolerance: the boolean
    // difference of two nearly coincident free-form boundaries (blend patches) does not finish, and a body missing
    // faces of the import is not the import. Not close (`rel` carries the volume and area error).
    if orig.num_faces() != new.num_faces() {
        return v(false, false);
    }
    // Several bodies: the boolean difference is taken body by body. Bodies of one part may overlap (a ball kept apart
    // from the wheel it sits in), and the boolean of two such multi-body solids does not finish.
    if orig.num_lumps() > 1 || new.num_lumps() > 1 {
        return match by_lump(orig, new) {
            Some((exact, close)) => v(exact, close && bbox_dev < 1e-3 * (1.0 + (b0.1 - b0.0).len())),
            None => v(false, false),
        };
    }
    // (the boolean of two free-form bodies that nearly coincide can run for many minutes and then fail. A comparison cut
    // short has shown nothing: it is no match, whatever volume and area say)
    let limit = ck_core::budget::RegenScope::start(Some(COMPARE_MS), 0.0);
    let r = ck_recog::rebuild::verify(orig, new);
    let late = ck_core::budget::ran_out();
    drop(limit);
    if late {
        return v(false, false);
    }
    r
}

/// [`verify`] lump by lump: the lumps of the two bodies paired by volume (to 1e-3) and centre of mass (to 1e-3 of the
/// body's size), each pair verified on its own. None when they do not pair up.
fn by_lump(orig: &Body, new: &Body) -> Option<(bool, bool)> {
    if orig.num_lumps() != new.num_lumps() {
        return None;
    }
    let props = |b: &Body| -> Vec<(ck_topo::body::LumpId, f64, Vec3)> {
        let ms = ck_topo::mass::lump_moments(b);
        b.lump_ids().zip(ms).map(|(l, m)| (l, m.volume, m.r + m.first * (1.0 / m.volume.abs().max(1e-300)))).collect()
    };
    let (po, mut pn) = (props(orig), props(new));
    let (b0, b1) = orig.bbox();
    let size = 1.0 + (b1 - b0).len();
    let (mut exact, mut close_all) = (true, true);
    for (lo, vo, co) in po {
        let i = pn.iter().position(|&(_, vn, cn)| close(vo, vn, 1e-3) && (cn - co).len() < 1e-3 * size)?;
        let (ln, _, _) = pn.swap_remove(i);
        let (a, b) = (ck_ops::interference::extract_lump(orig, lo), ck_ops::interference::extract_lump(new, ln));
        let r = verify(&a, &b);
        exact &= r.exact;
        close_all &= r.close;
    }
    Some((exact, close_all))
}

/// As [`verify`] for an import with `split` faces more than the rebuild can have: pieces a split line cut out of a
/// face (the split line is not rebuilt, so the rebuild has the one face where the import has the pieces; `split` is
/// the number of pieces less the number of faces they make up). The faces must otherwise pair up: a face of the
/// rebuild pairs with one face of the import of the same surface and area, or with all the import's unpaired faces on
/// its surface when their areas add up to its own. With volume and area to 1e-6 that is exact; else the boundaries
/// must lie within 1e-3 of the volume of each other (close), as for bodies with free-form faces in [`verify`].
pub fn verify_split(orig: &Body, new: &Body, split: usize) -> Verify {
    if split == 0 {
        return verify(orig, new);
    }
    let (po, pn) = (ck_topo::mass::mass_props(orig), ck_topo::mass::mass_props(new));
    let (vo, vn, ao, an) = (po.volume, pn.volume, po.area, pn.area);
    let dv = (vo - vn).abs() / vo.abs().max(1e-12);
    let area_rel = (ao - an).abs() / ao.abs().max(1e-12);
    let (b0, b1) = (orig.bbox(), new.bbox());
    let bbox_dev = (b0.0 - b1.0).len().max((b0.1 - b1.1).len());
    let rel = dv.max(area_rel);
    let v = |exact: bool, close: bool| Verify { vol_orig: vo, vol_new: vn, sym_diff: None, rel, bbox_dev, area_rel, exact, close };
    if dv > 1e-3 || area_rel > 1e-3 || orig.num_faces() != new.num_faces() + split {
        return v(false, false);
    }
    if dv < 1e-6 && area_rel < 1e-6 && same_faces_split(orig, new) {
        return v(true, true);
    }
    if let Some((_, gap)) = shell_deviation_any(orig, new, 0.05 * vo.abs() / (ao + an).max(1e-12)) {
        if gap / vo.abs().max(1e-12) < 1e-3 {
            let ok = rel < 1e-3 && dv < 1e-3 && bbox_dev < 1e-3 * (1.0 + (b0.1 - b0.0).len());
            return v(false, ok);
        }
    }
    v(false, false)
}

/// The pairing of [`verify_split`].
fn same_faces_split(orig: &Body, new: &Body) -> bool {
    let (mo, mn) = (model(orig), model(new));
    let mut free: Vec<(FaceId, f64)> = mo.faces.iter().map(|&f| (f, mo.area(f))).collect();
    let mut left = vec![];
    // (two free-form faces have no surface parameters to compare: they pair by area and by their box, to 1e-6 of
    // its size)
    let free_form = |b: &Body, m: &Model, f: FaceId| matches!(m.kind(f), Kind::Other(_)).then(|| b.bbox_of_faces(&[f]));
    let boxes: HashMap<FaceId, (Vec3, Vec3)> = mo.faces.iter().filter_map(|&f| free_form(orig, &mo, f).map(|bb| (f, bb))).collect();
    for &g in &mn.faces {
        let a = mn.area(g);
        let gb = free_form(new, &mn, g);
        let same_box = |f: FaceId| match (gb, boxes.get(&f)) {
            (Some((l1, h1)), Some(&(l0, h0))) => {
                let tol = 1e-6 * (1.0 + (h0 - l0).len());
                (l1 - l0).len() < tol && (h1 - h0).len() < tol
            }
            _ => false,
        };
        match free.iter().position(|&(f, fa)| close(a, fa, 1e-6) && (same_surface(mo.kind(f), mn.kind(g), 1e-6) || same_box(f))) {
            Some(i) => {
                free.swap_remove(i);
            }
            None => left.push((g, a)),
        }
    }
    // (the faces of the rebuild left on one surface, together, against the import's pieces on it: several faces of
    // the rebuild can lie on one surface, each the union of some of the pieces)
    let mut left = left;
    while let Some((g, _)) = left.first().copied() {
        let mine: Vec<usize> = (0..left.len()).filter(|&j| same_surface(mn.kind(g), mn.kind(left[j].0), 1e-6)).collect();
        let a: f64 = mine.iter().map(|&j| left[j].1).sum();
        let pieces: Vec<usize> = (0..free.len()).filter(|&i| same_surface(mo.kind(free[i].0), mn.kind(g), 1e-6)).collect();
        let sum: f64 = pieces.iter().map(|&i| free[i].1).sum();
        if pieces.len() < mine.len() + 1 || !close(a, sum, 1e-6) {
            return false;
        }
        for &i in pieces.iter().rev() {
            free.swap_remove(i);
        }
        for &j in mine.iter().rev() {
            left.swap_remove(j);
        }
    }
    free.is_empty()
}

/// Every analytic face of the import pairs with one of the rebuild with the same surface and an area within 5e-4
/// (a rebuilt helix is exact where the file's is a spline fit, so the planes it trims differ a little), and the rest
/// of the rebuild's surface (free-form faces, analytic faces nothing pairs with: a crest that is a true cylinder
/// where the file has a patch, slivers at a thread's ends) has the area of the import's free-form faces to 1e-4 of
/// the whole. The import has free-form faces.
fn same_analytic_faces(orig: &Body, new: &Body, ao: &HashMap<FaceId, f64>, an: &HashMap<FaceId, f64>) -> bool {
    let (mo, mn) = (model(orig), model(new));
    let free_o: f64 = mo.faces.iter().filter(|&&f| matches!(mo.kind(f), Kind::Other(_))).map(|&f| ao.get(&f).copied().unwrap_or_else(|| mo.area(f))).sum();
    if free_o <= 0.0 {
        return false;
    }
    let mut left: Vec<(FaceId, f64)> = mn.faces.iter().map(|&f| (f, an.get(&f).copied().unwrap_or_else(|| mn.area(f)))).collect();
    let mut total = free_o;
    // (a face the rebuild splits along a seam, a torus blend in two halves, pairs with the pieces left over once
    // every face with a whole partner has taken it: same surface, areas adding up to the import's face)
    let mut split: Vec<(&FaceId, f64)> = vec![];
    for f in mo.faces.iter().filter(|&&f| !matches!(mo.kind(f), Kind::Other(_))) {
        let a = ao.get(f).copied().unwrap_or_else(|| mo.area(*f));
        total += a;
        match left.iter().position(|&(g, ga)| !matches!(mn.kind(g), Kind::Other(_)) && (a - ga).abs() <= 5e-4 * a.abs() + 1e-9 && same_surface(mo.kind(*f), mn.kind(g), 1e-6)) {
            Some(i) => {
                left.swap_remove(i);
            }
            None => split.push((f, a)),
        }
    }
    for (f, a) in split {
        let pieces: Vec<usize> = (0..left.len()).filter(|&i| !matches!(mn.kind(left[i].0), Kind::Other(_)) && same_surface(mo.kind(*f), mn.kind(left[i].0), 1e-6)).collect();
        let sum: f64 = pieces.iter().map(|&i| left[i].1).sum();
        if pieces.len() < 2 || (a - sum).abs() > 5e-4 * a.abs() + 1e-9 {
            return false;
        }
        for &i in pieces.iter().rev() {
            left.swap_remove(i);
        }
    }
    let rest: f64 = left.iter().map(|l| l.1).sum();
    (rest - free_o).abs() <= 1e-4 * total
}

/// Both bodies have analytic faces only, on the same surfaces, each surface carrying the same area in both to 5e-4 (a
/// face of the import on a stored surface of revolution counts as the cylinder, sphere or torus it is: [`spun_on_quadric`]).
fn same_surface_areas(orig: &Body, new: &Body) -> bool {
    let (go, gn) = (surface_groups(orig), surface_groups(new));
    let (mo, mn) = (model(orig), model(new));
    if go.len() != gn.len() || mn.faces.iter().any(|&f| matches!(mn.kind(f), Kind::Other(_))) {
        return false;
    }
    let mut left = gn;
    for (f, a) in go {
        match left.iter().position(|&(g, ga)| (a - ga).abs() <= 5e-4 * a.abs() + 1e-9 && (same_surface(mo.kind(f), mn.kind(g), 1e-6) || spun_on_quadric(orig, f, new, g) || same_revolution(orig, f, new, g))) {
            Some(i) => {
                left.swap_remove(i);
            }
            None => return false,
        }
    }
    true
}

/// One in this many quadrature points of a face is measured by [`shell_deviation`].
const STRIDE: usize = 16;

/// How far apart the boundaries of two bodies with the same number of faces are: `(largest distance, integral of the
/// distance)` over sample points of every face of both (the trimmed face by quadrature, and points along its edges)
/// to the nearest surface of the other body. `None` when the face counts differ or a point is farther than `lim`.
///
/// The integral is the volume between the two boundaries to first order (the gap between two surfaces that close
/// is the distance along their normals), so it stands for the symmetric difference without computing it: the
/// booleans of two bodies that nearly coincide on free-form faces are slow and may fail. The distances are those to
/// the whole (untrimmed) surfaces, found by Newton from the previous point's foot, so they are upper bounds.
fn shell_deviation(a: &Body, b: &Body, lim: f64) -> Option<(f64, f64)> {
    if a.num_faces() != b.num_faces() {
        return None;
    }
    shell_deviation_any(a, b, lim)
}

/// Distance from `p` to a whole cylinder, sphere or torus (or plane); `None` for other surfaces.
fn quadric_dist(sf: &ck_geom::surface::Surface, p: Vec3) -> Option<f64> {
    use ck_geom::surface::Surface;
    match sf {
        Surface::Plane { frame } => Some((p - frame.o).dot(frame.z.normalize()).abs()),
        Surface::Cylinder { frame, r } => {
            let d = p - frame.o;
            let a = frame.z.normalize();
            Some(((d - a * d.dot(a)).len() - r).abs())
        }
        Surface::Sphere { frame, r } => Some(((p - frame.o).len() - r).abs()),
        Surface::Torus { frame, major, minor } => {
            let d = p - frame.o;
            let a = frame.z.normalize();
            let h = d.dot(a);
            let q = (d - a * h).len() - major;
            Some(((q * q + h * h).sqrt() - minor).abs())
        }
        _ => None,
    }
}

/// [`shell_deviation`] whatever the face counts.
fn shell_deviation_any(a: &Body, b: &Body, lim: f64) -> Option<(f64, f64)> {
    deviation(a, b, lim, false)
}

/// The most work one [`deviation`] with `on_face` may do, per face of the two bodies (work: closest-point searches on
/// faces that are not quadrics, plus point-in-face tests), before it gives up and leaves the verdict to the tests after
/// it (a `None`, as for bodies too far apart). A count, not a time: the same bodies always give the same answer. A
/// modelled thread (pend_bolt: 14 faces against 19, long helical faces) did not finish this measure in tens of
/// minutes, a few microseconds per search; NIST CTC 05 (156 faces against 180, fitted blend patches) needs 2.13
/// million in all, 6.3 thousand per face, and stays `close`.
pub const DEVIATION_WORK_PER_FACE: usize = 15_000;

/// [`DEVIATION_WORK_PER_FACE`] for bodies `a` and `b`.
pub fn deviation_work_limit(a: &Body, b: &Body) -> usize {
    DEVIATION_WORK_PER_FACE * (a.num_faces() + b.num_faces())
}

thread_local! {
    static LAST_WORK: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// The work done by the last [`deviation`] with `on_face` on this thread (stopped within a sample past [`deviation_work_limit`]):
/// for tests.
pub fn last_deviation_work() -> usize {
    LAST_WORK.with(|w| w.get())
}

/// [`shell_deviation_any`]; with `on_face`, a quadrature point that is not on its own trimmed face does not count
/// towards the largest distance, and the work is bounded by [`deviation_work_limit`] (`None` past it).
fn deviation(a: &Body, b: &Body, lim: f64, on_face: bool) -> Option<(f64, f64)> {
    use std::cell::Cell;
    if !(lim > 0.0) {
        return None;
    }
    let work = Cell::new(0usize);
    let limit = deviation_work_limit(a, b);
    let over = || on_face && work.get() > limit;
    let r = deviation_in(a, b, lim, on_face, &work, &over);
    if on_face {
        LAST_WORK.with(|w| w.set(work.get()));
    }
    if over() {
        return None;
    }
    r
}

fn deviation_in(a: &Body, b: &Body, lim: f64, on_face: bool, work: &std::cell::Cell<usize>, over: &dyn Fn() -> bool) -> Option<(f64, f64)> {
    use std::cell::{Cell, RefCell};
    // (the uv polygons of a face for the point-in-face tests, made once per face: on a long helical face they cost
    // thousands of closest-point searches each)
    let loops: RefCell<ck_ops::boolean::classify::LoopCache> = RefCell::new(Default::default());
    let (mut worst, mut gap) = (0.0f64, 0.0f64);
    for (x, y) in [(a, b), (b, a)] {
        let ys: Vec<(FaceId, (Vec3, Vec3))> = y.face_ids().map(|g| (g, y.bbox_of_faces(&[g]))).collect();
        let hints: RefCell<Vec<Option<(f64, f64)>>> = RefCell::new(vec![None; ys.len()]);
        let dist = |p: Vec3| -> f64 {
            // Newton from the previous foot on each face; a point that is not close to the other boundary this way
            // (a stale foot may have run to a far local minimum) gets the exact closest point on every face
            if over() {
                return 0.0; // (given up: the caller returns None)
            }
            for exact in [false, true] {
                let mut best = f64::INFINITY;
                for (i, (g, (lo, hi))) in ys.iter().enumerate() {
                    // (the curved quadrics in closed form, whole surfaces as the Newton below measures, and not pruned by
                    // the face's box: the quadrature of a sphere patch can sample its surface outside the patch)
                    let sf = &y.face(*g).surface;
                    if !matches!(sf, ck_geom::surface::Surface::Plane { .. }) {
                        if let Some(d) = quadric_dist(sf, p) {
                            best = best.min(d);
                            continue;
                        }
                    }
                    let out = Vec3::new((lo.x - p.x).max(p.x - hi.x).max(0.0), (lo.y - p.y).max(p.y - hi.y).max(0.0), (lo.z - p.z).max(p.z - hi.z).max(0.0));
                    if out.len() - lim >= best {
                        continue;
                    }
                    let h = if exact { None } else { hints.borrow()[i] };
                    work.set(work.get() + 1);
                    let (d, uv) = y.face(*g).surface.dist_hinted_fp(p, h, None, f64::INFINITY);
                    hints.borrow_mut()[i] = Some(uv);
                    best = best.min(d);
                }
                if best <= 0.1 * lim || exact {
                    return best;
                }
            }
            unreachable!()
        };
        let (far, w) = (Cell::new(0.0f64), Cell::new(0.0f64));
        let (np, last) = (Cell::new(0usize), Cell::new(0.0f64));
        for f in x.face_ids() {
            np.set(0);
            gap += ck_topo::mass::face_integral::<1>(x, f, 1, &|p, n| {
                // (the quadrature walks the face in order: the distance is smooth, so one in STRIDE points is measured)
                np.set(np.get() + 1);
                // (once a sample is past the limit the answer is None: the rest of the face is not measured)
                if np.get() % STRIDE == 1 && far.get() <= lim {
                    // (a point off its own face still enters the integral, where its weight cancels against the
                    // quadrature's other passes over that spot, but not the largest distance)
                    let d = dist(p);
                    last.set(d);
                    // (only a point past the limit is tested: the largest distance counts only against `lim`, and the
                    // test is a closest-point search on the face; the largest distance reported may then take in a
                    // point off its face within the limit)
                    if d > far.get() && !(on_face && d > lim && !over() && {
                        work.set(work.get() + 1);
                        ck_ops::boolean::classify::point_in_face_cached(x, f, p, 1e-6, &mut loops.borrow_mut()) == ck_ops::boolean::classify::Where::Out
                    }) {
                        far.set(d);
                    }
                }
                let d = last.get();
                [d * n.len()]
            })[0];
            if far.get() > lim || over() {
                return None;
            }
        }
        for e in x.edge_ids() {
            let ed = x.edge(e);
            for k in 0..=8 {
                w.set(w.get().max(dist(ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / 8.0))));
            }
        }
        worst = worst.max(far.get()).max(w.get());
        if worst > lim {
            return None;
        }
    }
    Some((worst, gap))
}

/// The faces of a body grouped by surface: `(a face of the group, the group's total area)`.
fn surface_groups(b: &Body) -> Vec<(FaceId, f64)> {
    let m = model(b);
    let mut groups: Vec<(FaceId, f64)> = vec![];
    for &f in &m.faces {
        let a = m.area(f);
        match groups.iter_mut().find(|(g, _)| same_surface(m.kind(*g), m.kind(f), 1e-6)) {
            Some(gr) => gr.1 += a,
            None => groups.push((f, a)),
        }
    }
    groups
}

/// The rebuild of a sheet metal part against the import: panels, bends and legs are united, so coplanar faces that SolidWorks keeps
/// apart per feature (a bend's end face beside the leg's side face) are one face here and the faces do not pair one to one. Volume
/// and area agree to 1e-6 and the faces pair up by surface: every surface of the import carries the same total area in the rebuild
/// and the other way round. The same solid, `close` (not `exact`: the face partition differs).
///
/// A rebuild whose volume or area is off by 1e-6 to 1e-5 cannot pair that way. Where the import has free-form faces (the end
/// faces of a bend whose line is not square to the edge it starts from: spline patches in the file, planes here, so the bend's
/// cylinders are a few 1e-4 longer), the rule of [`same_analytic_faces`] decides, by surface instead of by face: every analytic
/// surface of the import carries the same area in the rebuild to 5e-4, and what the rebuild has on other surfaces has the area
/// of the import's free-form faces to 1e-4 of the whole. Also `close`.
pub fn close_by_shell(orig: &Body, new: &Body, v: &Verify) -> Option<Verify> {
    let b0 = orig.bbox();
    let near = v.bbox_dev < 1e-3 * (1.0 + (b0.1 - b0.0).len());
    let shut = || Verify { vol_orig: v.vol_orig, vol_new: v.vol_new, sym_diff: None, rel: v.rel, bbox_dev: v.bbox_dev, area_rel: v.area_rel, exact: false, close: true };
    let (go, gn) = (surface_groups(orig), surface_groups(new));
    let (mo, mn) = (model(orig), model(new));
    if !(v.rel < 1e-6) {
        if !(v.rel < 1e-5) || !near {
            return None;
        }
        let free_form = |m: &Model, f: FaceId| matches!(m.kind(f), Kind::Other(_));
        let free_o: f64 = go.iter().filter(|g| free_form(&mo, g.0)).map(|g| g.1).sum();
        if free_o <= 0.0 {
            return None;
        }
        let total: f64 = go.iter().map(|g| g.1).sum();
        let mut left: Vec<(FaceId, f64)> = gn;
        for &(f, a) in go.iter().filter(|g| !free_form(&mo, g.0)) {
            let i = left.iter().position(|&(g, ga)| !free_form(&mn, g) && (a - ga).abs() <= 5e-4 * a.abs() + 1e-9 && same_surface(mo.kind(f), mn.kind(g), 1e-6))?;
            left.swap_remove(i);
        }
        let rest: f64 = left.iter().map(|l| l.1).sum();
        return ((rest - free_o).abs() <= 1e-4 * total).then(shut);
    }
    if go.len() != gn.len() {
        return None;
    }
    let mut free: Vec<(FaceId, f64)> = gn;
    for (f, a) in go {
        let i = free.iter().position(|&(g, ga)| close(a, ga, 1e-6) && same_surface(mo.kind(f), mn.kind(g), 1e-6))?;
        free.swap_remove(i);
    }
    near.then(shut)
}

/// The surfaces on which two bodies carry different areas, one line each (a diagnostic: which faces of a rebuilt body
/// miss the file's).
pub fn surface_diff(orig: &Body, new: &Body) -> Vec<String> {
    let (go, gn) = (surface_groups(orig), surface_groups(new));
    let (mo, mn) = (model(orig), model(new));
    let mut out = vec![format!("faces {} / {}, surfaces {} / {}", orig.num_faces(), new.num_faces(), go.len(), gn.len())];
    let mut free = gn;
    for (f, a) in go {
        match free.iter().position(|&(g, ga)| close(a, ga, 1e-6) && same_surface(mo.kind(f), mn.kind(g), 1e-6)) {
            Some(i) => {
                free.swap_remove(i);
            }
            None => {
                let near: Vec<String> = free.iter().filter(|&&(g, _)| same_surface(mo.kind(f), mn.kind(g), 1e-6)).map(|&(_, ga)| format!("{ga:.6}")).collect();
                out.push(format!("file: area {a:.6} on {:?}; the rebuild has {near:?} there", mo.kind(f)));
            }
        }
    }
    for (g, ga) in free {
        if !mo.faces.iter().any(|&f| same_surface(mo.kind(f), mn.kind(g), 1e-6)) {
            out.push(format!("rebuild only: area {ga:.6} on {:?}", mn.kind(g)));
        }
    }
    out
}
