//! Making a blended body agree with its own points.
//!
//! Points move along straight lines far more often than directions do: a wall that tilts because one corner slides has a unit
//! normal that is no polynomial of the slide, while its corners are. So a plane whose normal turns is laid through three of its
//! rim points again, and a line whose direction turns goes from vertex to vertex; their trim curves follow. The other way round, a
//! corner on a round wall slides by a square root while the faces that make it move straight: it is placed on those faces.

use crate::roll::Roll;
use crate::skin::{At, Laid, Skin};
use crate::turn::{self, Turn};
use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::nurbs::bspline::BSplineCurve;
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::*;

/// Parameter branches: shift `b`'s circle ranges and trim curves by whole periods to lie next to the template's.
pub fn branches(t: &Body, b: &mut Body) {
    for e in t.edge_ids() {
        let (x, y) = (t.edge(e), b.edge(e));
        let Some(p) = y.curve.period() else { continue };
        if std::mem::discriminant(&x.curve) != std::mem::discriminant(&y.curve) {
            continue;
        }
        let k = ((0.5 * (x.t0 + x.t1 - y.t0 - y.t1)) / p).round() * p;
        if k == 0.0 || b.edge_coedges(e).iter().any(|&c| matches!(b.coedge(c).pcurve, Some(Curve2::BSpline(_)))) {
            continue;
        }
        for c in b.edge_coedges(e) {
            if let Some(Curve2::Line { o, d }) = &mut b.coedges[c.idx()].pcurve {
                *o = *o - *d * k;
            }
        }
        let y = &mut b.edges[e.idx()];
        y.t0 += k;
        y.t1 += k;
    }
    for f in t.face_ids() {
        let (pu, pv) = b.face(f).surface.periods();
        if (pu, pv) == (None, None) {
            continue;
        }
        for &l in &t.face(f).loops {
            for &c in &t.lp(l).coedges {
                let (Some(x), Some(y)) = (&t.coedge(c).pcurve, &b.coedge(c).pcurve) else { continue };
                let (ex, ey) = (t.edge(t.coedge(c).edge), b.edge(b.coedge(c).edge));
                let (p, q) = (x.eval(0.5 * (ex.t0 + ex.t1)), y.eval(0.5 * (ey.t0 + ey.t1)));
                let w = |a: f64, b: f64, p: Option<f64>| p.map_or(0.0, |p| ((a - b) / p).round() * p);
                let d = Vec2::new(w(p.x, q.x, pu), w(p.y, q.y, pv));
                if d.x == 0.0 && d.y == 0.0 {
                    continue;
                }
                match b.coedges[c.idx()].pcurve.as_mut().unwrap() {
                    Curve2::Line { o, .. } => *o = *o + d,
                    Curve2::Circle { c, .. } | Curve2::Ellipse { c, .. } => *c = *c + d,
                    Curve2::BSpline(s) => s.ctrl.iter_mut().for_each(|p| *p = *p + d),
                }
            }
        }
    }
}

/// Second differences below this over the whole path count as none (mm).
const STRAIGHT: f64 = 1e-8;
/// Smallest determinant of three face normals (sine, for two) that still places a point.
const FIRM: f64 = 0.05;
/// A corner whose place its faces do not tell may wander this far from sample to sample (mm) ...
const WANDER: f64 = 5e-4;
/// ... if every face around it holds it on the way there (mm).
const HELD: f64 = 1e-7;
/// Lever a unit vector is weighed with (mm).
const ARM: f64 = 100.0;

/// Whether any of the values (one row a sample) leaves a straight line through its neighbours.
pub fn curved<'a>(xs: &[f64], row: impl Fn(usize) -> &'a [f64]) -> bool {
    let n = xs.len();
    if n < 3 {
        return false;
    }
    let span = xs[n - 1] - xs[0];
    (0..n - 2).any(|i| {
        let (a, b, c) = (row(i), row(i + 1), row(i + 2));
        let (h, k) = (xs[i + 1] - xs[i], xs[i + 2] - xs[i + 1]);
        a.len() != b.len() || b.len() != c.len() || (0..a.len()).any(|j| ((c[j] - b[j]) / k - (b[j] - a[j]) / h).abs() / (h + k) * span * span * 0.25 > STRAIGHT)
    })
}

/// [`numbers`] without where along its own axis a cylinder begins, which is the same surface anywhere: the tool of a cut through
/// everything is as long as the part is large.
fn round_numbers(s: &Surface) -> Option<Vec<f64>> {
    let Surface::Cylinder { frame, r } = s else { return None };
    let o = frame.o - frame.z * frame.o.dot(frame.z);
    Some(vec![o.x, o.y, o.z, frame.z.x * ARM, frame.z.y * ARM, frame.z.z * ARM, *r])
}

/// The normal of the plane in which a bending course of points runs, told by its first and last point and the one farthest off their line.
fn bow_of(p: impl Iterator<Item = Vec3>) -> Option<Vec3> {
    let p: Vec<Vec3> = p.collect();
    let (a, z) = (p[0], p[p.len() - 1]);
    let n = p.iter().map(|&q| (q - a).cross(z - a)).max_by(|x, y| x.len().total_cmp(&y.len()))?;
    // (as a height over the line: too flat a bow has no plane worth its name)
    (n.len() > 1e-4 * (z - a).len()).then(|| n.normalize())
}

/// The numbers of a surface that move along straight lines when the surface does; None for kinds not looked into.
pub fn numbers(s: &Surface) -> Option<Vec<f64>> {
    let v = |f: &Frame| vec![f.o.x, f.o.y, f.o.z, f.z.x * ARM, f.z.y * ARM, f.z.z * ARM];
    Some(match s {
        Surface::Plane { frame } => vec![frame.z.x * ARM, frame.z.y * ARM, frame.z.z * ARM, frame.z.dot(frame.o)],
        Surface::Cylinder { frame, r } | Surface::Sphere { frame, r } => [v(frame), vec![*r]].concat(),
        Surface::Cone { frame, r, semi_angle } => [v(frame), vec![*r, semi_angle.tan() * ARM]].concat(),
        Surface::Torus { frame, major, minor } => [v(frame), vec![*major, *minor]].concat(),
        Surface::BSpline(b) => [b.knots_u.clone(), b.knots_v.clone(), b.ctrl.iter().flat_map(|p| [p.x, p.y, p.z]).collect()].concat(),
        _ => return None,
    })
}

/// What does not move along straight lines between the samples of a group, and how to place it all the same.
#[derive(Default)]
pub struct Bent {
    /// What turns about an axis (see `turn`).
    pub turns: Vec<Turn>,
    /// Trim curves of turning edges on faces that turn with them: as they are on the first sample.
    kept: Vec<(CoedgeId, Curve2)>,
    /// Planes whose normal turns, with three rim points (global) that move straight.
    planes: Vec<(FaceId, [u32; 3])>,
    /// Planes that turn and have no such three points: laid through three corners once these are in place.
    late: Vec<(FaceId, [u32; 3])>,
    /// Cones whose angle changes.
    cones: Vec<FaceId>,
    /// Cones that do not go straight, with two rim points (global) at different heights; the flag: laid once the corners are in place.
    rims: Vec<(FaceId, [u32; 2], bool)>,
    /// Round faces whose zero angle turns: a blend of such directions is too short.
    spun: Vec<FaceId>,
    /// Fillets that touch two faces, and the corners on their lines of contact: vertex, fillet, the face touched, the face that ends the line.
    rolls: Vec<Roll>,
    contacts: Vec<(VertexId, usize, FaceId, FaceId)>,
    /// Vertices placed on three faces.
    vertices: Vec<(VertexId, [FaceId; 3])>,
    /// Vertices placed on two faces and a fixed direction along which they move straight.
    guided: Vec<(VertexId, [FaceId; 2], Vec3)>,
    /// On which side the faces of `vertices`, then of `guided`, meet at each sample: +1 or -1 ([`side`]). Two flats and a round wall meet twice.
    sides: Vec<Vec<f64>>,
    /// The places of the samples.
    xs: Vec<f64>,
    /// Vertices where faces only touch, with these faces: the built bodies have them anywhere within the noise. They are placed between the
    /// two samples next to them, and have to lie on every one of the faces.
    pub idle: Vec<(VertexId, Vec<FaceId>)>,
    /// Points inside a face (index of its skin, point), put back on it.
    inner: Vec<(usize, u32)>,
    /// Edges whose points are placed on their two faces.
    edges: Vec<(EdgeId, [FaceId; 2])>,
    /// Lines from vertex to vertex, circles through three of their points.
    lines: Vec<EdgeId>,
    circles: Vec<EdgeId>,
    /// Short arcs without a point between their ends, and the two faces that say where the middle is.
    short: Vec<(EdgeId, [FaceId; 2])>,
    /// Circles and ellipses that move straight, but not the ends of what is left of them.
    arcs: Vec<EdgeId>,
    /// Ellipses that do not: a plane and a cylinder make them.
    ovals: Vec<(EdgeId, [FaceId; 2])>,
    /// Coedges whose trim curve has to be written again.
    trims: Vec<CoedgeId>,
}

impl Bent {
    /// A number that changes when something else is placed another way.
    pub fn sum(&self) -> u64 {
        let ids = |v: &[EdgeId]| v.iter().map(|e| e.0).collect::<Vec<_>>();
        let turns: Vec<_> = self.turns.iter().map(|t| (t.faces.len(), t.edges.len(), t.pts.len())).collect();
        let all = format!("{:?}{:?}{:?}{:?}{:?}{:?}{:?}{:?}{:?}{:?}{:?}{:?}{:?}{:?}{:?}", turns, self.idle, (&self.planes, &self.spun, &self.rolls, &self.contacts), self.late, self.rims, (&self.ovals, &self.short), self.cones, self.vertices, self.guided, self.inner, self.edges, ids(&self.lines), ids(&self.circles), ids(&self.arcs), self.trims);
        crate::canon::hash(all.as_bytes())
    }

    /// `slide`: points already placed another way. The ones placed here are added.
    pub fn new(skin: &Skin, slide: &mut [bool], xs: &[f64], bodies: &[&Body], pts: &[&[Vec3]]) -> Bent {
        let t = bodies[0];
        let mut o = Bent::default();
        let flat = |p: Vec3| [p.x, p.y, p.z];
        o.turns = turn::find(skin, xs, bodies, pts);
        let (mut round, mut wound) = (vec![false; t.faces.len()], vec![false; t.edges.len()]);
        for u in &o.turns {
            u.pts.iter().for_each(|p| slide[p.0 as usize] = true);
            u.faces.iter().for_each(|f| round[f.0.idx()] = true);
            u.edges.iter().for_each(|e| wound[e.0.idx()] = true);
        }
        let bend: Vec<bool> = (0..slide.len())
            .map(|i| {
                let v: Vec<[f64; 3]> = pts.iter().map(|p| flat(p[i])).collect();
                curved(xs, |k| &v[k][..])
            })
            .collect();
        let mut touched = vec![false; t.faces.len()];
        let mut firm = vec![false; t.faces.len()];
        let at = |i: u32| pts[0][i as usize];
        for fs in skin.faces.iter().flatten() {
            let f = fs.face;
            if round[f.idx()] {
                firm[f.idx()] = true;
                touched[f.idx()] = true;
                continue;
            }
            let same = bodies[1..].iter().all(|b| b.face(f).surface == t.face(f).surface);
            let rows: Option<Vec<Vec<f64>>> = bodies.iter().map(|b| numbers(&b.face(f).surface)).collect();
            firm[f.idx()] = same || rows.as_ref().map_or(false, |r| !curved(xs, |k| &r[k][..]));
            if same {
                continue;
            }
            if let Surface::Cylinder { frame: a, .. } | Surface::Cone { frame: a, .. } | Surface::Sphere { frame: a, .. } | Surface::Torus { frame: a, .. } = &t.face(f).surface {
                if bodies[1..].iter().any(|b| frame_of(&b.face(f).surface).map_or(false, |b| (b.x - a.x).len() > 1e-13)) {
                    o.spun.push(f);
                    touched[f.idx()] = true;
                }
            }
            if !firm[f.idx()] {
                let rows: Option<Vec<Vec<f64>>> = bodies.iter().map(|b| round_numbers(&b.face(f).surface)).collect();
                firm[f.idx()] = rows.map_or(false, |r| !curved(xs, |k| &r[k][..]));
                touched[f.idx()] |= firm[f.idx()];
            }
            match &t.face(f).surface {
                Surface::Cone { .. } if !firm[f.idx()] => {
                    // (its slope is a quotient of what its rims do)
                    let ax: Vec<[f64; 6]> = bodies.iter().map(|b| frame_of(&b.face(f).surface).map_or([f64::NAN; 6], |g| { let o = g.o - g.z * g.o.dot(g.z); [o.x, o.y, o.z, g.z.x * ARM, g.z.y * ARM, g.z.z * ARM] })).collect();
                    let (g, mut found) = (frame_of(&t.face(f).surface).unwrap(), None);
                    if !ax.iter().flatten().any(|x| x.is_nan()) && !curved(xs, |k| &ax[k][..]) {
                        for late in [false, true] {
                            let rim = || fs.pt.iter().copied().zip(&fs.at).filter(|(p, a)| !matches!(a, At::In(..)) && !slide[*p as usize] && (late || !bend[*p as usize])).map(|x| x.0);
                            let h = |p: u32| (at(p) - g.o).dot(g.z);
                            let (Some(a), Some(b)) = (rim().min_by(|&x, &y| h(x).total_cmp(&h(y))), rim().max_by(|&x, &y| h(x).total_cmp(&h(y)))) else { continue };
                            if h(b) - h(a) > 1e-3 {
                                found = Some(([a, b], late));
                                break;
                            }
                        }
                    }
                    if let Some((k, late)) = found {
                        o.rims.push((f, k, late));
                        touched[f.idx()] = true;
                        firm[f.idx()] = !late;
                    }
                }
                Surface::Cone { semi_angle, .. } => {
                    if bodies[1..].iter().any(|b| matches!(&b.face(f).surface, Surface::Cone { semi_angle: a, .. } if a != semi_angle)) {
                        o.cones.push(f);
                        touched[f.idx()] = true;
                    }
                }
                Surface::Plane { frame } => {
                    let n0 = frame.z;
                    if bodies[1..].iter().all(|b| matches!(&b.face(f).surface, Surface::Plane { frame } if (frame.z - n0).len() < 1e-13)) {
                        continue;
                    }
                    firm[f.idx()] = false;
                    touched[f.idx()] = true;
                    // a wide triangle of rim points that move straight
                    let wide = |rim: Vec<u32>| {
                        let far = |g: &dyn Fn(Vec3) -> f64| rim.iter().copied().max_by(|&x, &y| g(at(x)).total_cmp(&g(at(y)))).unwrap();
                        let &a = rim.first()?;
                        let a = far(&|p| (p - at(a)).len());
                        let b = far(&|p| (p - at(a)).len());
                        let c = far(&|p| (p - at(a)).cross(at(b) - at(a)).len());
                        let (u, v) = (at(b) - at(a), at(c) - at(a));
                        (u.cross(v).len() > 1e-2 * u.len() * u.len()).then_some(if u.cross(v).dot(n0) > 0.0 { [a, b, c] } else { [a, c, b] })
                    };
                    if let Some(k) = wide(fs.pt.iter().copied().filter(|&p| !slide[p as usize] && !bend[p as usize]).collect()) {
                        o.planes.push((f, k));
                        firm[f.idx()] = true;
                    } else if let Some(k) = wide(t.face_edges(f).iter().flat_map(|e| [t.edge(*e).v0.0, t.edge(*e).v1.0]).collect()) {
                        o.late.push((f, k));
                    }
                }
                _ => {}
            }
        }
        // fillets between faces that are firm themselves
        for f in t.face_ids() {
            if firm[f.idx()] || !matches!(t.face(f).surface, Surface::Cylinder { .. }) {
                continue;
            }
            // (their direction and their radius go straight)
            let rows: Vec<Vec<f64>> = bodies.iter().filter_map(|b| round_numbers(&b.face(f).surface)).collect();
            if rows.len() < bodies.len() || curved(xs, |k| &rows[k][3..]) || rows.iter().any(|r| (0..3).any(|i| (r[3 + i] - rows[0][3 + i]).abs() > 1e-10 * ARM)) {
                continue;
            }
            if let Some(r) = crate::roll::find(bodies, f, &firm) {
                o.rolls.push(r);
                touched[f.idx()] = true;
            }
        }
        o.rolls.iter().for_each(|r| firm[r.face.idx()] = true);
        // the vertices that bend, by the firm faces around them
        let mut around: Vec<Vec<FaceId>> = vec![vec![]; t.vertices.len()];
        for c in (0..t.coedges.len()).map(|i| CoedgeId(i as u32)).filter(|&c| t.coedge(c).alive) {
            let f = t.coedge_face(c);
            let v = &mut around[t.coedge_start(c).idx()];
            if !v.contains(&f) {
                v.push(f);
            }
        }
        let normal = |f: FaceId, p: Vec3| {
            let s = &t.face(f).surface;
            let (u, v) = s.closest_param(p);
            s.normal(u, v)
        };
        for v in t.vertex_ids() {
            if !bend[v.idx()] || slide[v.idx()] {
                continue;
            }
            let p = t.vertex(v).p;
            let fs: Vec<(FaceId, Vec3)> = around[v.idx()].iter().filter(|f| firm[f.idx()]).map(|&f| (f, normal(f, p))).collect();
            let mut best = (FIRM, None);
            for i in 0..fs.len() {
                for j in 0..i {
                    for k in 0..j {
                        let d = fs[i].1.cross(fs[j].1).dot(fs[k].1).abs();
                        if d > best.0 {
                            best = (d, Some([fs[i].0, fs[j].0, fs[k].0]));
                        }
                    }
                }
            }
            if let Some(k) = best.1 {
                o.vertices.push((v, k));
                slide[v.idx()] = true;
                continue;
            }
            // where a fillet runs out into its neighbour
            let line = o.rolls.iter().enumerate().find_map(|(i, r)| {
                let has = |f: FaceId| fs.iter().any(|x| x.0 == f);
                let g = r.by.iter().map(|x| x.0).find(|&g| has(g)).filter(|_| has(r.face))?;
                let z = frame_of(&t.face(r.face).surface)?.z;
                let cap = fs.iter().filter(|x| x.0 != g && x.0 != r.face).max_by(|x, y| x.1.dot(z).abs().total_cmp(&y.1.dot(z).abs())).filter(|x| x.1.dot(z).abs() > FIRM)?;
                Some((v, i, g, cap.0))
            });
            if let Some(c) = line {
                o.contacts.push(c);
                slide[v.idx()] = true;
                continue;
            }
            // a seam or a split keeps to a plane of its own: any of the axes around along which the vertex moves straight
            let axes = around[v.idx()].iter().filter_map(|&f| frame_of(&t.face(f).surface)).flat_map(|f| [f.x, f.y, f.z]);
            let dirs: Vec<Vec3> = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0)].into_iter().chain(axes).collect();
            // (or the plane of the bend itself: a cut that keeps to a half plane through an axis)
            let bow = bow_of(pts.iter().map(|p| p[v.idx()]));
            let along: Vec<Vec3> = dirs.into_iter().chain(bow).filter(|d| { let h: Vec<f64> = pts.iter().map(|p| p[v.idx()].dot(*d)).collect(); !curved(xs, |k| &h[k..k + 1]) }).collect();
            let mut best = (FIRM, None);
            for i in 0..fs.len() {
                for j in 0..i {
                    for d in &along {
                        let w = fs[i].1.cross(fs[j].1).dot(*d).abs();
                        if w > best.0 {
                            best = (w, Some(([fs[i].0, fs[j].0], *d)));
                        }
                    }
                }
            }
            if let Some((k, d)) = best.1 {
                o.guided.push((v, k, d));
                slide[v.idx()] = true;
                continue;
            }
            // nothing says where it is: if the samples scatter (each is off the course of its neighbours), but no further than all its
            // faces allow, none of them is any better than the others
            let off = |i: usize, p: Vec3| around[v.idx()].iter().map(|&f| off_face(&bodies[i].face(f).surface, p)).fold(0.0, f64::max);
            let astray = |i: usize| {
                let k: Vec<usize> = (i.saturating_sub(3)..xs.len().min(i + 4)).filter(|&k| k != i).collect();
                let w = crate::interp::weights(&k.iter().map(|&k| xs[k]).collect::<Vec<_>>(), xs[i]);
                (k.iter().zip(&w).fold(Vec3::ZERO, |a, (&k, w)| a + pts[k][v.idx()] * *w) - pts[i][v.idx()]).len()
            };
            let held = |i: usize| {
                let [p, q, r] = [i - 1, i, i + 1].map(|k| pts[k][v.idx()]);
                let d = p + (r - p) * ((xs[i] - xs[i - 1]) / (xs[i + 1] - xs[i - 1])) - q;
                d.len() < WANDER && off(i, q + d) < HELD && off(i, q - d) < HELD
            };
            let inner = 1..xs.len() - 1;
            if inner.clone().any(|i| astray(i) > crate::path::PROVEN) && inner.clone().all(held) {
                o.idle.push((v, around[v.idx()].clone()));
                slide[v.idx()] = true;
            }
        }
        for e in t.edge_ids().filter(|e| !wound[e.idx()]) {
            let ed = t.edge(e);
            let (p0, n) = (skin.edge_pt[e.idx()] as usize, skin.frac[e.idx()].len());
            let kind = |b: &Body| match &b.edge(e).curve {
                Curve::Line { o, d } => (1, [flat(*o), flat(*d * ARM)].concat()),
                Curve::Circle { frame, r } => (2, [flat(frame.o), flat(frame.z * ARM), [*r, 0.0, 0.0]].concat()),
                Curve::Ellipse { frame, a, b } => (3, [flat(frame.o), flat(frame.z * ARM), flat(frame.x * ARM), [*a, *b, 0.0]].concat()),
                _ => (0, vec![]),
            };
            let rows: Vec<_> = bodies.iter().map(|b| kind(b)).collect();
            let turns = curved(xs, |k| &rows[k].1[..]);
            let mut placed = false;
            // (an end that goes straight does not go round at an even rate)
            let spans: Vec<[f64; 2]> = bodies.iter().map(|b| { let ed = b.edge(e); [ed.t0 * ARM, ed.t1 * ARM] }).collect();
            let fs = t.edge_faces(e);
            if rows[0].0 == 3 && turns && fs.len() == 2 && fs.iter().all(|f| firm[f.idx()]) {
                let k = |f: FaceId| match &t.face(f).surface { Surface::Plane { .. } => 1, Surface::Cylinder { .. } => 2, _ => 0 };
                if let Some(k) = match (k(fs[0]), k(fs[1])) { (1, 2) => Some([fs[0], fs[1]]), (2, 1) => Some([fs[1], fs[0]]), _ => None } {
                    slide[p0..p0 + n].fill(true);
                    o.ovals.push((e, k));
                    o.arcs.push(e);
                    continue;
                }
            }
            if rows[0].0 >= 2 && !turns && (curved(xs, |k| &spans[k][..]) || slide[ed.v0.idx()] || slide[ed.v1.idx()] || (0..n).any(|k| bend[p0 + k] && !slide[p0 + k])) {
                // the circle goes straight, only what is cut out of it does not
                slide[p0..p0 + n].fill(true);
                o.arcs.push(e);
                continue;
            }
            if (0..n).any(|k| bend[p0 + k] && !slide[p0 + k]) {
                for (k, v) in [(0, ed.v0), (n - 1, ed.v1)] {
                    slide[p0 + k] |= slide[v.idx()];
                }
                let inner = p0 + 1..p0 + n - 1;
                if n > 2 && fs.len() == 2 && fs[0] != fs[1] && fs.iter().all(|f| firm[f.idx()]) && inner.clone().all(|i| normal(fs[0], pts[0][i]).cross(normal(fs[1], pts[0][i])).len() > FIRM) {
                    o.edges.push((e, [fs[0], fs[1]]));
                    slide[inner].fill(true);
                    placed = true;
                }
            }
            match rows[0].0 {
                1 if turns || slide[ed.v0.idx()] || slide[ed.v1.idx()] => o.lines.push(e),
                2 if turns && placed && (n >= 4 || n == 3 && ed.v0 != ed.v1) => o.circles.push(e),
                2 if turns && n == 2 && ed.v0 != ed.v1 && fs.len() == 2 && fs[0] != fs[1] && fs.iter().all(|f| firm[f.idx()]) => {
                    let m = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
                    if normal(fs[0], m).cross(normal(fs[1], m)).len() > FIRM {
                        o.short.push((e, [fs[0], fs[1]]));
                    }
                }
                _ => {}
            }
        }
        for (i, fs) in skin.faces.iter().enumerate().filter_map(|(i, f)| Some((i, f.as_ref()?))) {
            if !firm[fs.face.idx()] {
                continue;
            }
            for (a, &p) in fs.at.iter().zip(&fs.pt) {
                if matches!(a, At::In(..)) && bend[p as usize] && !slide[p as usize] {
                    slide[p as usize] = true;
                    o.inner.push((i, p));
                }
            }
        }
        // whatever lies on a turned face or is a new curve gets new trims
        let mut hit = vec![false; t.coedges.len()];
        for e in o.lines.iter().chain(&o.circles).copied().chain(o.ovals.iter().chain(&o.short).map(|x| x.0)).chain(o.turns.iter().flat_map(|u| u.edges.iter().map(|e| e.0))) {
            for c in t.edge_coedges(e) {
                hit[c.idx()] = true;
            }
        }
        for (i, c) in t.coedges.iter().enumerate() {
            hit[i] |= c.alive && touched[t.coedge_face(CoedgeId(i as u32)).idx()];
            // (a fitted trim goes by the angle: another piece of the arc needs another fit)
            hit[i] |= c.alive && matches!(c.pcurve, Some(Curve2::BSpline(_))) && o.arcs.contains(&c.edge);
        }
        for (i, c) in t.coedges.iter().enumerate() {
            let id = CoedgeId(i as u32);
            if let (true, Some(p)) = (hit[i] && c.alive && wound[c.edge.idx()] && round[t.coedge_face(id).idx()], &c.pcurve) {
                o.kept.push((id, p.clone()));
                hit[i] = false;
            }
        }
        let side_of = |v: VertexId, k: [FaceId; 3], d: Option<Vec3>| bodies.iter().zip(pts).map(|(b, p)| side(k.map(|f| &b.face(f).surface), d, p[v.idx()])).collect::<Vec<f64>>();
        o.sides = o.vertices.iter().map(|(v, k)| side_of(*v, *k, None)).chain(o.guided.iter().map(|(v, k, d)| side_of(*v, [k[0], k[1], k[1]], Some(*d)))).collect();
        o.xs = xs.to_vec();
        o.trims = (0..hit.len()).filter(|&i| hit[i] && t.coedges[i].alive && t.coedges[i].pcurve.is_some()).map(|i| CoedgeId(i as u32)).collect();
        o
    }

    /// Put the blended body `b` and its points on one another. `cols` with their weights are what it was blended from, `near` the
    /// samples right below and above `s`. False when a point finds no place.
    pub fn settle(&self, b: &mut Body, skin: &Skin, cols: &[(&Body, &Laid, f64)], near: Option<[(&Body, &Laid); 2]>, s: f64, pts: &mut [Vec3]) -> bool {
        for u in &self.turns {
            for (i, p) in &u.pts {
                let p = u.point(*p, s);
                pts[*i as usize] = p;
                if let Some(v) = b.vertices.get_mut(*i as usize) {
                    v.p = p;
                }
            }
            for (f, x) in &u.faces {
                if let Some(x) = u.surface(x, s) {
                    b.faces[f.idx()].surface = x;
                }
            }
            for (e, x) in &u.edges {
                if let Some(c) = u.curve(&x.curve, s) {
                    let ed = &mut b.edges[e.idx()];
                    (ed.curve, ed.t0, ed.t1) = (c, x.t0, x.t1);
                }
            }
        }
        for (c, p) in &self.kept {
            b.coedges[c.idx()].pcurve = Some(p.clone());
        }
        for f in &self.spun {
            if let Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } | Surface::Sphere { frame, .. } | Surface::Torus { frame, .. } = &mut b.faces[f.idx()].surface {
                let z = frame.z.normalize();
                let x = (frame.x - z * frame.x.dot(z)).normalize();
                let y = z.cross(x);
                *frame = Frame { o: frame.o, x, y: if y.dot(frame.y) < 0.0 { -y } else { y }, z };
            }
        }
        for (f, k) in &self.planes {
            through(&mut b.faces[f.idx()].surface, k.map(|i| pts[i as usize]));
        }
        for (f, k, _) in self.rims.iter().filter(|x| !x.2) {
            slope(&mut b.faces[f.idx()].surface, k.map(|i| pts[i as usize]));
        }
        for f in &self.cones {
            let t: f64 = cols.iter().map(|(c, _, w)| if let Surface::Cone { semi_angle, .. } = &c.face(*f).surface { semi_angle.tan() * w } else { 0.0 }).sum();
            if let Surface::Cone { semi_angle, .. } = &mut b.faces[f.idx()].surface {
                *semi_angle = t.atan();
            }
        }
        if !self.rolls.iter().all(|r| r.settle(b)) {
            return false;
        }
        for (v, i, g, cap) in &self.contacts {
            let Some(p) = self.rolls[*i].contact(b, *g, *cap, pts[v.idx()]) else { return false };
            pts[v.idx()] = p;
            b.vertices[v.idx()].p = p;
        }
        // (between these two samples)
        let at = self.xs.partition_point(|x| *x < s).clamp(1, self.xs.len().max(2) - 1);
        let between = if self.xs.len() < 2 { 0.0 } else { (s - self.xs[at - 1]) / (self.xs[at] - self.xs[at - 1]) };
        // Angles go like a root there too, and a polynomial may be whole turns off: on which turn an arc and a trim curve are, the two
        // samples next to them say.
        if let Some([(x, _), (y, _)]) = near {
            let mix = |p: f64, q: f64| p + (q - p) * between;
            for e in self.circles.iter().chain(self.short.iter().map(|x| &x.0)).chain(self.ovals.iter().map(|x| &x.0)).chain(&self.arcs) {
                let (p, q) = (x.edge(*e), y.edge(*e));
                let ed = &mut b.edges[e.idx()];
                if ed.v0 != ed.v1 {
                    (ed.t0, ed.t1) = (mix(p.t0, q.t0), mix(p.t1, q.t1));
                }
            }
            for c in &self.trims {
                if let Some(k) = x.coedge(*c).pcurve.as_ref().zip(y.coedge(*c).pcurve.as_ref()).and_then(|(p, q)| half_way(p, q, between)) {
                    b.coedges[c.idx()].pcurve = Some(k);
                }
            }
        }
        // A corner from where the blend has it, else from half way between: next to a place where a round wall only touches, it goes like a
        // root, and a polynomial shoots past the other place where the same faces meet. The side tells the two apart.
        let meet = |i: usize, k: [&Surface; 3], d: Option<Vec3>, v: VertexId, p: Vec3| -> Option<Vec3> {
            let want = self.sides.get(i)?;
            let (x, y) = (*want.get(at - 1)?, *want.get(at).or(want.last())?);
            if x != y || x == 0.0 {
                return None;
            }
            let try_from = |q: Vec3| on_three(k, d.map(|d| (d, p.dot(d))), q).filter(|q| side(k, d, *q) == x);
            try_from(p).or_else(|| {
                // (the samples next to it, as far as they are among the columns)
                let [a, z] = near?.map(|x| x.1.pts[v.idx()]);
                try_from(a + (z - a) * between)
            })
        };
        for (i, (v, k)) in self.vertices.iter().enumerate() {
            let p = pts[v.idx()];
            let Some(p) = meet(i, k.map(|f| &b.face(f).surface), None, *v, p) else { return false };
            pts[v.idx()] = p;
            b.vertices[v.idx()].p = p;
        }
        for (i, (v, k, d)) in self.guided.iter().enumerate() {
            let p = pts[v.idx()];
            let [f, g] = k.map(|f| &b.face(f).surface);
            let Some(p) = meet(self.vertices.len() + i, [f, g, g], Some(*d), *v, p) else { return false };
            pts[v.idx()] = p;
            b.vertices[v.idx()].p = p;
        }
        for (f, k) in &self.late {
            through(&mut b.faces[f.idx()].surface, k.map(|i| pts[i as usize]));
        }
        for (f, k, _) in self.rims.iter().filter(|x| x.2) {
            slope(&mut b.faces[f.idx()].surface, k.map(|i| pts[i as usize]));
        }
        for &(f, i) in &self.inner {
            let Some(fs) = &skin.faces[f] else { continue };
            let q = fs.cut(cols.iter().fold(Vec2::ZERO, |a, (_, l, w)| a + l.uv[i as usize - skin.inner0] * *w));
            pts[i as usize] = b.face(fs.face).surface.eval(q.x, q.y);
        }
        for (v, _) in &self.idle {
            b.vertices[v.idx()].p = pts[v.idx()];
        }
        if !self.idle.is_empty() || !self.contacts.is_empty() || !self.vertices.is_empty() || !self.guided.is_empty() || !self.turns.is_empty() {
            // edge ends are their vertices
            for e in b.edge_ids() {
                let (p0, n) = (skin.edge_pt[e.idx()] as usize, skin.frac[e.idx()].len());
                pts[p0] = pts[b.edge(e).v0.idx()];
                pts[p0 + n - 1] = pts[b.edge(e).v1.idx()];
            }
        }
        for (e, k) in &self.edges {
            let (p0, n) = (skin.edge_pt[e.idx()] as usize, skin.frac[e.idx()].len());
            let s = k.map(|f| &b.face(f).surface);
            let mut hint = [None, None];
            for i in p0 + 1..p0 + n - 1 {
                let Some((q, _)) = crate::conform::on_both(s[0], s[1], pts[i], &mut hint) else { return false };
                pts[i] = q;
            }
        }
        for e in &self.lines {
            let ed = &mut b.edges[e.idx()];
            let (p, q) = (pts[ed.v0.idx()], pts[ed.v1.idx()]);
            let l = (q - p).len();
            ed.curve = Curve::Line { o: p, d: (q - p) / l.max(1e-300) };
            (ed.t0, ed.t1) = (0.0, l);
        }
        for (e, k) in self.circles.iter().map(|e| (e, None)).chain(self.short.iter().map(|x| (&x.0, Some(x.1)))) {
            let (p0, n) = (skin.edge_pt[e.idx()] as usize, skin.frac[e.idx()].len());
            let ed = b.edge(*e);
            let closed = ed.v0 == ed.v1;
            let i = if closed { [0, n / 3, 2 * n / 3] } else { [0, n / 2, n - 1] };
            let mut q = i.map(|i| pts[p0 + i]);
            if let Some(k) = k {
                let s = k.map(|f| &b.face(f).surface);
                let Some((m, _)) = crate::conform::on_both(s[0], s[1], ed.curve.eval(0.5 * (ed.t0 + ed.t1)), &mut [None, None]) else { return false };
                q[1] = m;
            }
            let Some(Curve::Circle { frame: g, r }) = Curve::circle_3pt(q[0], q[1], q[2]) else { return false };
            let ed = &mut b.edges[e.idx()];
            let Curve::Circle { frame, .. } = &ed.curve else { return false };
            let z = if g.z.dot(frame.z) < 0.0 { -g.z } else { g.z };
            let x = (frame.x - z * frame.x.dot(z)).normalize();
            let y = z.cross(x);
            let angle = |p: Vec3, near: f64| {
                let w = p - g.o;
                ck_geom::pcurve::unwrap_near(w.dot(y).atan2(w.dot(x)), near, std::f64::consts::TAU)
            };
            let (t0, t1) = (angle(pts[p0], ed.t0), angle(pts[p0 + n - 1], ed.t1));
            if !closed && !((t1 - t0) * (ed.t1 - ed.t0) > 0.0) {
                return false;
            }
            ed.curve = Curve::Circle { frame: Frame { o: g.o, x, y, z }, r };
            (ed.t0, ed.t1) = if closed { (t0, t0 + (ed.t1 - ed.t0)) } else { (t0, t1) };
        }
        for (e, k) in &self.ovals {
            let [Surface::Plane { frame: p }, Surface::Cylinder { frame: c, r }] = k.map(|f| &b.face(f).surface) else { return false };
            let Curve::Ellipse { frame: old, .. } = &b.edge(*e).curve else { return false };
            let (d, side) = (c.z.dot(p.z), c.z.cross(p.z));
            if !(d.abs() > 1e-3 && side.len() > 1e-6) {
                return false;
            }
            // (the short axis square to the cylinder's, the long one down the slope)
            let z = if old.z.dot(p.z) < 0.0 { -p.z } else { p.z };
            let y = side.normalize();
            let y = if y.dot(old.y) < 0.0 { -y } else { y };
            let o = c.o + c.z * ((p.o - c.o).dot(p.z) / d);
            if y.dot(old.y) < 0.9 {
                return false;
            }
            let curve = Curve::Ellipse { frame: Frame { o, x: y.cross(z), y, z }, a: r / d.abs(), b: *r };
            b.edges[e.idx()].curve = curve;
        }
        for e in &self.arcs {
            let ed = &b.edges[e.idx()];
            let (frame, ra, rb) = match &ed.curve {
                Curve::Circle { frame, .. } => (frame, 1.0, 1.0),
                Curve::Ellipse { frame, a, b } => (frame, *a, *b),
                _ => return false,
            };
            let angle = |v: VertexId, near: f64| {
                let w = pts[v.idx()] - frame.o;
                ck_geom::pcurve::unwrap_near((w.dot(frame.y) / rb).atan2(w.dot(frame.x) / ra), near, std::f64::consts::TAU)
            };
            let r = if ed.v0 == ed.v1 { (ed.t0, ed.t1) } else { (angle(ed.v0, ed.t0), angle(ed.v1, ed.t1)) };
            // (its ends have passed each other: no arc is left)
            if !((r.1 - r.0) * (ed.t1 - ed.t0) > 0.0) {
                return false;
            }
            let ed = &mut b.edges[e.idx()];
            (ed.t0, ed.t1) = r;
            let (p0, fr) = (skin.edge_pt[e.idx()] as usize, &skin.frac[e.idx()]);
            for k in 1..fr.len() - 1 {
                pts[p0 + k] = ed.curve.eval(r.0 + (r.1 - r.0) * fr[k]);
            }
        }
        // (a wandering corner has no other proof than this)
        if self.idle.iter().any(|(v, fs)| fs.iter().any(|&f| off_face(&b.face(f).surface, pts[v.idx()]) > crate::check::SLACK)) {
            return false;
        }
        for &c in &self.trims {
            if let Some(n) = trim(b, c) {
                b.coedges[c.idx()].pcurve = Some(n);
            }
        }
        true
    }
}

/// The curve `t` of the way from `p` to `q`; None for two that do not have the same numbers.
fn half_way(p: &Curve2, q: &Curve2, t: f64) -> Option<Curve2> {
    let m = |a: Vec2, b: Vec2| a + (b - a) * t;
    Some(match (p, q) {
        (Curve2::Line { o, d }, Curve2::Line { o: u, d: v }) => Curve2::Line { o: m(*o, *u), d: m(*d, *v) },
        (Curve2::BSpline(a), Curve2::BSpline(b)) if a.ctrl.len() == b.ctrl.len() && a.knots.len() == b.knots.len() => {
            let mut c = a.clone();
            c.ctrl.iter_mut().zip(&b.ctrl).for_each(|(p, q)| *p = m(*p, *q));
            c.knots.iter_mut().zip(&b.knots).for_each(|(p, q)| *p += (q - *p) * t);
            Curve2::BSpline(c)
        }
        _ => return None,
    })
}

/// Lay a plane through three points, turned as little as can be.
fn through(s: &mut Surface, [p, q, r]: [Vec3; 3]) {
    if let Surface::Plane { frame } = s {
        let z = (q - p).cross(r - p).normalize();
        let x = (frame.x - z * frame.x.dot(z)).normalize();
        *frame = Frame { o: frame.o - z * (frame.o - p).dot(z), x, y: z.cross(x), z };
    }
}

/// Give a cone the slope and the size with which it goes through two points.
fn slope(s: &mut Surface, k: [Vec3; 2]) {
    if let Surface::Cone { frame, r, semi_angle } = s {
        let [(h, x), (i, y)] = k.map(|p| { let w = p - frame.o; let h = w.dot(frame.z); (h, (w - frame.z * h).len()) });
        let t = (y - x) / (i - h);
        (*r, *semi_angle) = (x - h * t, t.atan());
    }
}

/// The trim curve of coedge `c` for the curve and surface it has now, on the branch of the old one.
fn trim(b: &Body, c: CoedgeId) -> Option<Curve2> {
    let ed = b.edge(b.coedge(c).edge);
    let s = &b.face(b.coedge_face(c)).surface;
    let old = b.coedge(c).pcurve.as_ref()?;
    if let (Surface::Plane { frame }, Curve::Line { o, d }) = (s, &ed.curve) {
        let w = *o - frame.o;
        return Some(Curve2::Line { o: Vec2::new(w.dot(frame.x), w.dot(frame.y)), d: Vec2::new(d.dot(frame.x), d.dot(frame.y)) });
    }
    let (pu, pv) = s.periods();
    if matches!(ed.curve, Curve::Line { .. }) && matches!(old, Curve2::Line { .. }) && ed.t1 > ed.t0 {
        // straight on the face too: through its two ends (the check of the blended body sees when it is not)
        let (o0, o1) = match old {
            Curve2::Line { o, d } => (*o, *o + *d * (ed.t1 - ed.t0)),
            _ => return None,
        };
        let at = |t: f64, near: Vec2| {
            let (u, v, _) = s.closest_point_near(ed.curve.eval(t), (near.x, near.y));
            Vec2::new(pu.map_or(u, |p| ck_geom::pcurve::unwrap_near(u, near.x, p)), pv.map_or(v, |p| ck_geom::pcurve::unwrap_near(v, near.y, p)))
        };
        let a = at(ed.t0, o0);
        let z = at(ed.t1, o1);
        let d = (z - a) / (ed.t1 - ed.t0);
        return Some(Curve2::Line { o: a - d * ed.t0, d });
    }
    let Some(mut n) = ck_geom::pcurve::exact_pcurve(s, &ed.curve, 1e-5) else {
        return if matches!(ed.curve, Curve::Ellipse { .. } | Curve::Circle { .. }) { fitted(s, &ed.curve, (ed.t0, ed.t1), old.eval(ed.t0)) } else { None };
    };
    let m = 0.5 * (ed.t0 + ed.t1);
    let (p, q) = (old.eval(m), n.eval(m));
    let w = |a: f64, b: f64, p: Option<f64>| p.map_or(0.0, |p| ((a - b) / p).round() * p);
    if let Curve2::Line { o, .. } = &mut n {
        *o = *o + Vec2::new(w(p.x, q.x, pu), w(p.y, q.y, pv));
    }
    Some(n)
}

/// The curve `c` over `t` on the surface `s`, by cubics with its exact direction; it starts next to `near`.
fn fitted(s: &Surface, c: &Curve, t: (f64, f64), near: Vec2) -> Option<Curve2> {
    if !(t.0 < t.1) {
        return None;
    }
    let (pu, pv) = s.periods();
    let mut n = 8;
    while n <= 256 {
        let h = (t.1 - t.0) / n as f64;
        let (mut p, mut d, mut last) = (vec![], vec![], near);
        for i in 0..=n {
            let x = t.0 + h * i as f64;
            let (u, v, _) = s.closest_point_near(c.eval(x), (last.x, last.y));
            last = Vec2::new(pu.map_or(u, |k| ck_geom::pcurve::unwrap_near(u, last.x, k)), pv.map_or(v, |k| ck_geom::pcurve::unwrap_near(v, last.y, k)));
            let (g, w) = (s.derivs1(last.x, last.y), c.deriv(x));
            let (e, f, k) = (g.du.dot(g.du), g.du.dot(g.dv), g.dv.dot(g.dv));
            let det = e * k - f * f;
            if !(det > 1e-18 * e * k) {
                return None;
            }
            let (a, b) = (w.dot(g.du), w.dot(g.dv));
            p.push(last);
            d.push(Vec2::new((a * k - b * f) / det, (b * e - a * f) / det) * (t.1 - t.0));
        }
        let (knots, ctrl) = crate::conform::hermite(&p, &d);
        let q = Curve2::BSpline(BSplineCurve { degree: 3, knots: knots.iter().map(|k| t.0 + (t.1 - t.0) * k).collect(), ctrl, weights: None });
        let off = (0..n).map(|i| t.0 + h * (i as f64 + 0.5)).map(|x| { let w = q.eval(x); s.eval(w.x, w.y).dist(c.eval(x)) }).fold(0.0, f64::max);
        if off < 1e-8 {
            return Some(q);
        }
        n *= 2;
    }
    None
}

fn off_face(s: &Surface, p: Vec3) -> f64 {
    let (u, v) = s.closest_param(p);
    (s.eval(u, v) - p).len()
}

fn frame_of(s: &Surface) -> Option<&Frame> {
    match s {
        Surface::Plane { frame } | Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } | Surface::Sphere { frame, .. } | Surface::Torus { frame, .. } => Some(frame),
        _ => None,
    }
}

/// On which side three surfaces meet at `p`: the sign of the volume their normals span; `plane` stands in for the third. A round wall and two
/// flats meet in two places, with opposite signs. 0 when they hardly meet at all.
fn side(s: [&Surface; 3], plane: Option<Vec3>, p: Vec3) -> f64 {
    let n = |s: &Surface| {
        let (u, v) = s.closest_param(p);
        s.normal(u, v)
    };
    let c = plane.unwrap_or_else(|| n(s[2]));
    let d = n(s[0]).cross(n(s[1])).dot(c);
    if d.abs() < 1e-7 { 0.0 } else { d.signum() }
}

/// `p` moved onto three surfaces at once; `plane` (normal, height) stands in for the third.
fn on_three(s: [&Surface; 3], plane: Option<(Vec3, f64)>, mut p: Vec3) -> Option<Vec3> {
    for _ in 0..8 {
        let mut k = 0;
        let g = s.map(|s| {
            k += 1;
            if let (3, Some((n, h))) = (k, plane) {
                return (n, h - p.dot(n));
            }
            let (u, v, q) = s.closest_point(p);
            let n = s.normal(u, v);
            (n, (q - p).dot(n))
        });
        let [(a, x), (b, y), (c, z)] = g;
        let det = a.cross(b).dot(c);
        if !(det.abs() > 0.2 * FIRM) {
            return None;
        }
        let step = (b.cross(c) * x + c.cross(a) * y + a.cross(b) * z) / det;
        p = p + step;
        if step.len() < 1e-11 * (1.0 + p.len()) {
            return Some(p);
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_bend_tells_its_plane() {
        // a corner that keeps to a half plane through the axis of a ball while a flat cap comes down
        let out = Vec3::new(-0.7, -0.5, 0.0).normalize();
        let at = |h: f64| out * (50.0f64 - h * h).sqrt() + Vec3::new(0.0, 0.0, h);
        let n = bow_of([1.0, 2.0, 3.5, 5.0].into_iter().map(at)).unwrap();
        assert!(n.dot(out).abs() < 1e-12 && n.z.abs() < 1e-12);
        // a straight course has none
        assert!(bow_of([0.0, 1.0, 2.0].into_iter().map(|x| out * x)).is_none());
    }
}
