//! Parts of a body that turn about an axis: the end of a revolve whose angle changes, a flange that folds.
//!
//! Nothing of such a part moves along a straight line, but its angle does. A plane whose normal keeps to a circle at an even
//! rate tells the axis; every face, edge and point that goes round with it is then the first sample's, turned.

use crate::settle::{curved, numbers};
use crate::skin::Skin;
use ck_geom::curve::Curve;
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec3};
use ck_topo::body::*;

/// How far a turned point may be from the built one (mm).
const NEAR: f64 = 1e-8;

pub struct Turn {
    /// A point of the axis and its direction.
    c: Vec3,
    a: Vec3,
    s0: f64,
    /// Radians by unit of `s`.
    rate: f64,
    pub faces: Vec<(FaceId, Surface)>,
    pub edges: Vec<(EdgeId, Edge)>,
    /// Global points as they are at `s0`.
    pub pts: Vec<(u32, Vec3)>,
}

impl Turn {
    fn dir(&self, v: Vec3, s: f64) -> Vec3 {
        let (sn, cs) = (self.rate * (s - self.s0)).sin_cos();
        v * cs + self.a.cross(v) * sn + self.a * (self.a.dot(v) * (1.0 - cs))
    }
    pub fn point(&self, p: Vec3, s: f64) -> Vec3 {
        self.c + self.dir(p - self.c, s)
    }
    fn frame(&self, f: &Frame, s: f64) -> Frame {
        Frame { o: self.point(f.o, s), x: self.dir(f.x, s), y: self.dir(f.y, s), z: self.dir(f.z, s) }
    }
    pub fn surface(&self, f: &Surface, s: f64) -> Option<Surface> {
        let mut g = f.clone();
        match &mut g {
            Surface::Plane { frame } | Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } | Surface::Sphere { frame, .. } | Surface::Torus { frame, .. } => *frame = self.frame(frame, s),
            Surface::BSpline(b) => b.ctrl.iter_mut().for_each(|p| *p = self.point(*p, s)),
            _ => return None,
        }
        Some(g)
    }
    pub fn curve(&self, c: &Curve, s: f64) -> Option<Curve> {
        let mut g = c.clone();
        match &mut g {
            Curve::Line { o, d } => (*o, *d) = (self.point(*o, s), self.dir(*d, s)),
            Curve::Circle { frame, .. } => *frame = self.frame(frame, s),
            Curve::BSpline(b) => b.ctrl.iter_mut().for_each(|p| *p = self.point(*p, s)),
            _ => return None,
        }
        Some(g)
    }
}

/// The axis the planes `ps` (one a sample) turn about at an even rate.
fn axis(xs: &[f64], ps: &[Frame]) -> Option<(Vec3, Vec3, f64)> {
    let z0 = ps[0].z;
    let a = ps.iter().map(|p| z0.cross(p.z)).max_by(|p, q| p.len().total_cmp(&q.len()))?;
    if !(a.len() > 1e-6) {
        return None;
    }
    let a = a.normalize();
    if ps.iter().any(|p| p.z.dot(a).abs() > 1e-10) {
        return None;
    }
    let mut last = 0.0;
    let angle: Vec<f64> = ps.iter().map(|p| {
        last = ck_geom::pcurve::unwrap_near(z0.cross(p.z).dot(a).atan2(z0.dot(p.z)), last, std::f64::consts::TAU);
        last
    }).collect();
    if curved(xs, |k| &angle[k..k + 1]) {
        return None;
    }
    let n = xs.len() - 1;
    let rate = angle[n] / (xs[n] - xs[0]);
    // the point of the axis: z . c = z . o in every sample
    let (e1, e2) = (z0, a.cross(z0));
    let far = (1..=n).max_by(|&i, &j| z0.cross(ps[i].z).len().total_cmp(&z0.cross(ps[j].z).len()))?;
    let h: Vec<f64> = ps.iter().map(|p| p.z.dot(p.o)).collect();
    let (x, y) = (ps[far].z.dot(e1), ps[far].z.dot(e2));
    let c = e1 * h[0] + e2 * ((h[far] - x * h[0]) / y);
    let size = 1.0 + h.iter().fold(0.0, |m, x| x.abs().max(m));
    ps.iter().zip(&h).all(|(p, h)| (p.z.dot(c) - h).abs() < NEAR * size).then_some((c, a, rate))
}

/// Every turn among the bodies, with what goes round with it. (`xs` ascending, three or more.)
pub fn find(skin: &Skin, xs: &[f64], bodies: &[&Body], pts: &[&[Vec3]]) -> Vec<Turn> {
    let t = bodies[0];
    let mut out: Vec<Turn> = vec![];
    if xs.len() < 3 {
        return out;
    }
    for f in t.face_ids() {
        let ps: Vec<Frame> = bodies.iter().filter_map(|b| if let Surface::Plane { frame } = &b.face(f).surface { Some(*frame) } else { None }).collect();
        if ps.len() < bodies.len() || ps.iter().all(|p| (p.z - ps[0].z).len() < 1e-9) {
            continue;
        }
        let Some((c, a, rate)) = axis(xs, &ps) else { continue };
        let known = |t: &Turn| (t.c - c).cross(a).len() < 1e-6 && (t.a * t.rate - a * rate).len() < 1e-9 * (1.0 + rate.abs());
        if out.len() < 8 && !out.iter().any(known) {
            out.push(Turn { c, a, s0: xs[0], rate, faces: vec![], edges: vec![], pts: vec![] });
        }
    }
    let mut taken = vec![false; skin.num_pts];
    for u in &mut out {
        let mut with = vec![false; skin.num_pts];
        for i in 0..skin.num_pts {
            let p = pts[0][i];
            let off = (p - u.c).cross(u.a).len();
            if !taken[i] && off > 1e-6 && xs.iter().zip(pts).all(|(s, q)| (u.point(p, *s) - q[i]).len() < NEAR * (1.0 + p.len())) {
                with[i] = true;
                taken[i] = true;
                u.pts.push((i as u32, p));
            }
            // (a point of the axis goes with anything)
            with[i] |= off <= 1e-6;
        }
        if u.pts.is_empty() {
            continue;
        }
        for f in t.face_ids() {
            let s0 = &t.face(f).surface;
            let goes = |b: &Body, s: f64| -> Option<bool> {
                let (x, y) = (numbers(&u.surface(s0, s)?)?, numbers(&b.face(f).surface)?);
                Some(x.len() == y.len() && x.iter().zip(&y).all(|(x, y)| (x - y).abs() < NEAR * (1.0 + x.abs())))
            };
            let moves = bodies[1..].iter().any(|b| b.face(f).surface != *s0);
            if moves && xs.iter().zip(bodies).all(|(s, b)| goes(b, *s) == Some(true)) {
                u.faces.push((f, s0.clone()));
            }
        }
        for e in t.edge_ids() {
            let p0 = skin.edge_pt[e.idx()] as usize;
            let r = p0..p0 + skin.frac[e.idx()].len();
            let ed = t.edge(e);
            if r.clone().all(|i| with[i]) && u.curve(&ed.curve, xs[0]).is_some() && bodies.iter().all(|b| std::mem::discriminant(&b.edge(e).curve) == std::mem::discriminant(&ed.curve)) {
                u.edges.push((e, ed.clone()));
            }
        }
    }
    out.retain(|u| !u.pts.is_empty());
    out
}
