//! Face classification of the imported body: exact surface kind, outward sense, adjacency helpers.

use ck_geom::curve::Curve;
use ck_geom::surface::Surface;
use ck_geom::Vec3;
use ck_topo::body::{Body, EdgeId, FaceId};

/// Coincidence tolerance (model units).
pub const TOL: f64 = 1e-5;

#[derive(Debug, Clone)]
pub enum Kind {
    /// Outward unit normal `n` and offset `d` (`n . p = d`).
    Plane { n: Vec3, d: f64 },
    /// Axis point, unit axis, radius; `convex` = the outward normal points away from the axis.
    Cyl { o: Vec3, a: Vec3, r: f64, convex: bool },
    /// Frame origin (radius `r0` there), unit axis, half angle, convex flag.
    Cone { o: Vec3, a: Vec3, r0: f64, half: f64, convex: bool },
    Sphere { c: Vec3, r: f64, convex: bool },
    Torus { c: Vec3, a: Vec3, major: f64, minor: f64, convex: bool },
    Other(&'static str),
}

impl Kind {
    pub fn name(&self) -> &'static str {
        match self {
            Kind::Plane { .. } => "plane",
            Kind::Cyl { .. } => "cylinder",
            Kind::Cone { .. } => "cone",
            Kind::Sphere { .. } => "sphere",
            Kind::Torus { .. } => "torus",
            Kind::Other(s) => s,
        }
    }
}

pub struct Model<'a> {
    pub b: &'a Body,
    pub faces: Vec<FaceId>,
    kinds: Vec<Option<Kind>>,
}

impl<'a> Model<'a> {
    /// A copy of the model in which the surface of the given faces is another (a face as it was before a later
    /// feature moved it); the body, and so the edges, stay the same.
    pub fn with_kinds(&self, over: &[(FaceId, Kind)]) -> Model<'a> {
        let mut kinds = self.kinds.clone();
        for (f, k) in over {
            kinds[f.idx()] = Some(k.clone());
        }
        Model { b: self.b, faces: self.faces.clone(), kinds }
    }

    pub fn new(b: &'a Body) -> Model<'a> {
        let faces: Vec<FaceId> = b.face_ids().collect();
        let mut kinds: Vec<Option<Kind>> = vec![None; b.faces.len()];
        for &f in &faces {
            let face = b.face(f);
            let k = match &face.surface {
                Surface::Plane { frame } => {
                    let n = b.planar_normal(f).normalize();
                    Kind::Plane { n, d: n.dot(frame.o) }
                }
                Surface::Cylinder { frame, r } => Kind::Cyl { o: frame.o, a: frame.z.normalize(), r: *r, convex: face.sense },
                Surface::Cone { frame, r, semi_angle } => {
                    Kind::Cone { o: frame.o, a: frame.z.normalize(), r0: *r, half: *semi_angle, convex: face.sense }
                }
                Surface::Sphere { frame, r } => Kind::Sphere { c: frame.o, r: *r, convex: face.sense },
                Surface::Torus { frame, major, minor } => {
                    Kind::Torus { c: frame.o, a: frame.z.normalize(), major: *major, minor: *minor, convex: face.sense }
                }
                s => {
                    if s.is_planar(1e-7) {
                        let n = b.planar_normal(f).normalize();
                        let p = b.vertex(b.edge(b.face_edges(f)[0]).v0).p;
                        Kind::Plane { n, d: n.dot(p) }
                    } else {
                        Kind::Other(match s {
                            Surface::BSpline(_) => "spline",
                            Surface::Extrusion { .. } => "extrusion",
                            Surface::Revolution { .. } => "revolution",
                            Surface::Offset { .. } => "offset",
                            _ => "other",
                        })
                    }
                }
            };
            kinds[f.idx()] = Some(k);
        }
        Model { b, faces, kinds }
    }

    /// [`Model::new`], with the faces whose surface is written as a revolved curve classed as the cylinder, cone, sphere or
    /// torus it is.
    pub fn analytic(b: &'a Body) -> Model<'a> {
        let m = Model::new(b);
        let over: Vec<(FaceId, Kind)> = m.faces.iter().filter(|&&f| matches!(m.kind(f), Kind::Other("revolution"))).filter_map(|&f| revolved(b, f).map(|k| (f, k))).collect();
        if over.is_empty() {
            m
        } else {
            m.with_kinds(&over)
        }
    }

    pub fn kind(&self, f: FaceId) -> &Kind {
        self.kinds[f.idx()].as_ref().expect("live face")
    }

    /// Non-seam edges of a face.
    pub fn edges(&self, f: FaceId) -> Vec<EdgeId> {
        self.b.face_edges(f).into_iter().filter(|&e| !self.b.is_seam(e)).collect()
    }

    /// The other face across `e` (None for seams, open or non-manifold edges).
    pub fn across(&self, e: EdgeId, f: FaceId) -> Option<FaceId> {
        let fs = self.b.edge_faces(e);
        if fs.len() == 2 {
            Some(if fs[0] == f { fs[1] } else { fs[0] })
        } else {
            None
        }
    }

    pub fn area(&self, f: FaceId) -> f64 {
        ck_topo::mass::faces_moments(self.b, &[f], ck_topo::mass::one_point().unwrap_or(Vec3::ZERO)).area.abs()
    }

    pub fn p0(&self, e: EdgeId) -> Vec3 {
        self.b.vertex(self.b.edge(e).v0).p
    }
    pub fn p1(&self, e: EdgeId) -> Vec3 {
        self.b.vertex(self.b.edge(e).v1).p
    }
    pub fn mid(&self, e: EdgeId) -> Vec3 {
        self.b.edge_mid(e)
    }
    pub fn curve(&self, e: EdgeId) -> &Curve {
        &self.b.edge(e).curve
    }
}

/// `Some((index, sign))` when `v` is a unit principal axis (+-X, +-Y, +-Z).
pub fn principal(v: Vec3) -> Option<(usize, f64)> {
    let a = [v.x, v.y, v.z];
    for i in 0..3 {
        if a[i].abs() > 1.0 - 1e-7 {
            return Some((i, a[i].signum()));
        }
    }
    None
}

pub fn par(a: Vec3, b: Vec3) -> bool {
    a.cross(b).len() < 1e-6
}

pub fn dist_to_line(p: Vec3, o: Vec3, a: Vec3) -> f64 {
    (p - o).cross(a).len()
}

pub fn axis_vec(i: usize) -> Vec3 {
    match i {
        0 => Vec3::X,
        1 => Vec3::Y,
        _ => Vec3::Z,
    }
}

pub fn comp(v: Vec3, i: usize) -> f64 {
    match i {
        0 => v.x,
        1 => v.y,
        _ => v.z,
    }
}

/// Sketch plane description for a principal normal axis: `std` plane name and the world directions of the
/// sketch x, y and normal.
#[derive(Debug, Clone, Copy)]
pub struct PlaneSpec {
    pub std: &'static str,
    pub xs: Vec3,
    pub ys: Vec3,
    pub zs: Vec3,
}

impl PlaneSpec {
    /// The std plane whose normal is the positive world axis `i`.
    pub fn for_axis(i: usize) -> PlaneSpec {
        match i {
            0 => PlaneSpec { std: "right", xs: Vec3::new(0.0, 0.0, -1.0), ys: Vec3::Y, zs: Vec3::X },
            1 => PlaneSpec { std: "top", xs: Vec3::X, ys: Vec3::new(0.0, 0.0, -1.0), zs: Vec3::Y },
            _ => PlaneSpec { std: "front", xs: Vec3::X, ys: Vec3::Y, zs: Vec3::Z },
        }
    }
    pub fn xy(&self, p: Vec3) -> (f64, f64) {
        (p.dot(self.xs), p.dot(self.ys))
    }
    pub fn level(&self, p: Vec3) -> f64 {
        p.dot(self.zs)
    }
}

/// The plain surface a revolved line or arc is (whatever curve type writes the profile), by its points as (height along the
/// axis, distance from it).
fn revolved(b: &Body, f: FaceId) -> Option<Kind> {
    let Surface::Revolution { profile, axis_o, axis } = &b.face(f).surface else { return None };
    let (o, a) = (*axis_o, axis.normalize());
    let (t0, t1) = match &**profile {
        Curve::Line { .. } => (0.0, 1.0),
        Curve::Circle { .. } => (0.0, 1.5),
        c => c.range(),
    };
    let ps: Vec<Vec3> = (0..=12).map(|i| profile.eval(t0 + (t1 - t0) * i as f64 / 12.0)).collect();
    // (signed distance from the axis when the profile lies in a plane with it: an arc may cross the axis)
    let perp = |p: Vec3| (p - o) - a * (p - o).dot(a);
    let far = ps.iter().map(|&p| perp(p)).max_by(|x, y| x.len().total_cmp(&y.len()))?;
    let u = far.normalize();
    let flat = ps.iter().all(|&p| (perp(p) - u * perp(p).dot(u)).len() < 1e-7 * (1.0 + far.len()));
    let q: Vec<(f64, f64)> = ps.iter().map(|&p| ((p - o).dot(a), if flat { perp(p).dot(u) } else { perp(p).len() })).collect();
    let tol = 1e-6 * (1.0 + far.len());
    let (p, _) = ck_ops::draft::interior_point(b, f, 1e-6)?;
    let (su, sv) = b.face(f).surface.closest_param(p);
    let out = b.outward_normal(f, su, sv);
    // a line
    let (s, e) = (q[0], q[12]);
    let d = (e.0 - s.0, e.1 - s.1);
    let l = d.0.hypot(d.1);
    if l > tol && q.iter().all(|x| ((x.0 - s.0) * d.1 - (x.1 - s.1) * d.0).abs() / l < tol) {
        let convex = out.dot(perp(p)) > 0.0;
        if d.1.abs() < 1e-9 * l {
            return Some(Kind::Cyl { o, a, r: s.1.abs(), convex });
        }
        if d.0.abs() < 1e-9 * l {
            return Some(Kind::Plane { n: a * out.dot(a).signum(), d: out.dot(a).signum() * a.dot(o + a * s.0) });
        }
        // (the axis turned so that the radius grows along it, as a cone's own frame has it)
        let k = d.1 / d.0 * s.1.signum();
        let (a, h) = if k > 0.0 { (a, s.0) } else { (-a, -s.0) };
        return Some(Kind::Cone { o: o + a * h, a, r0: s.1.abs(), half: k.abs().atan(), convex });
    }
    // an arc: the circle through three of its points
    let (x, y, z) = (q[0], q[5], q[10]);
    let det = 2.0 * ((y.0 - x.0) * (z.1 - x.1) - (y.1 - x.1) * (z.0 - x.0));
    if det.abs() < 1e-12 {
        return None;
    }
    let (b2, c2) = ((y.0 - x.0).powi(2) + (y.1 - x.1).powi(2), (z.0 - x.0).powi(2) + (z.1 - x.1).powi(2));
    let c = (x.0 + (b2 * (z.1 - x.1) - c2 * (y.1 - x.1)) / det, x.1 + (c2 * (y.0 - x.0) - b2 * (z.0 - x.0)) / det);
    let r = (x.0 - c.0).hypot(x.1 - c.1);
    if r > 1e4 * (1.0 + far.len()) || q.iter().any(|p| ((p.0 - c.0).hypot(p.1 - c.1) - r).abs() > tol) {
        return None;
    }
    if c.1.abs() < tol {
        let centre = o + a * c.0;
        return Some(Kind::Sphere { c: centre, r, convex: out.dot(p - centre) > 0.0 });
    }
    // (the tube's centre on the side of the axis the profile is on)
    let v = perp(p).normalize() * c.1.abs();
    let tube = o + a * c.0 + v;
    Some(Kind::Torus { c: o + a * c.0, a, major: c.1.abs(), minor: r, convex: out.dot(p - tube) > 0.0 })
}
