//! Fillets of one radius along a straight way: a cylinder that touches two faces.
//!
//! Between a plane and a cylinder, or two cylinders, the axis of such a fillet follows no straight line when one of them moves, but it is
//! always one radius from both. So it is computed from them, and with it the corners where the fillet runs out into a neighbour.

use ck_geom::surface::Surface;
use ck_geom::Vec3;
use ck_topo::body::*;

/// How exactly every sample has to touch both faces (mm).
const TOUCH: f64 = 1e-8;

/// A fillet and the faces it touches, with the side of each that its axis is on.
#[derive(Debug, Clone)]
pub struct Roll {
    pub face: FaceId,
    pub by: [(FaceId, f64); 2],
}

/// How far a line through `o` along `z` is from `s`, on the side it is on, and the way out; None when it does not run along it.
fn height(s: &Surface, o: Vec3, z: Vec3) -> Option<(f64, Vec3)> {
    match s {
        Surface::Plane { frame } if frame.z.dot(z).abs() < 1e-10 => Some(((o - frame.o).dot(frame.z), frame.z)),
        Surface::Cylinder { frame, r } if frame.z.cross(z).len() < 1e-10 => {
            let w = o - frame.o;
            let w = w - z * w.dot(z);
            (w.len() > 1e-6).then(|| (w.len() - r, w / w.len()))
        }
        _ => None,
    }
}

/// The two firm neighbours that the cylinder `f` touches in every one of `bodies`.
pub fn find(bodies: &[&Body], f: FaceId, firm: &[bool]) -> Option<Roll> {
    let t = bodies[0];
    let side = |b: &Body, g: FaceId| -> Option<f64> {
        let Surface::Cylinder { frame, r } = &b.face(f).surface else { return None };
        let h = height(&b.face(g).surface, frame.o, frame.z)?.0;
        ((h.abs() - r).abs() < TOUCH).then(|| h.signum())
    };
    let mut by: Vec<(FaceId, f64)> = vec![];
    for g in t.face_edges(f).iter().flat_map(|&e| t.edge_faces(e)) {
        if g == f || !firm[g.idx()] || by.iter().any(|x| x.0 == g) {
            continue;
        }
        if let Some(k) = side(t, g).filter(|k| bodies[1..].iter().all(|b| side(b, g) == Some(*k))) {
            by.push((g, k));
        }
    }
    // (two pieces of one face say the same: the pair that crosses most clearly)
    let Surface::Cylinder { frame, .. } = &t.face(f).surface else { return None };
    let out = |g: FaceId| height(&t.face(g).surface, frame.o, frame.z).map_or(Vec3::ZERO, |x| x.1);
    let mut best = (0.05, None);
    for i in 0..by.len() {
        for j in 0..i {
            let c = out(by[i].0).cross(out(by[j].0)).len();
            if c > best.0 {
                best = (c, Some(Roll { face: f, by: [by[j], by[i]] }));
            }
        }
    }
    best.1
}

impl Roll {
    /// Put the axis one radius from both faces of the blended body. False when there is no such place near it.
    pub fn settle(&self, b: &mut Body) -> bool {
        let Surface::Cylinder { frame, r } = b.face(self.face).surface.clone() else { return false };
        let mut o = frame.o;
        for _ in 0..12 {
            let [Some(x), Some(y)] = self.by.map(|(g, k)| height(&b.face(g).surface, o, frame.z).map(|(h, n)| (h - k * r, n))) else { return false };
            // o + i n1 + j n2 with both heights as they should be
            let c = x.1.dot(y.1);
            let d = 1.0 - c * c;
            if !(d > 1e-4) {
                return false;
            }
            let step = x.1 * ((c * y.0 - x.0) / d) + y.1 * ((c * x.0 - y.0) / d);
            o = o + step;
            if step.len() < 1e-12 * (1.0 + o.len()) {
                if let Surface::Cylinder { frame, .. } = &mut b.faces[self.face.idx()].surface {
                    frame.o = o;
                }
                return (o - frame.o).len() < r;
            }
        }
        false
    }

    /// Where on `g`, which the fillet touches, the line of contact meets the face `cap`; `near`: about there.
    pub fn contact(&self, b: &Body, g: FaceId, cap: FaceId, near: Vec3) -> Option<Vec3> {
        let Surface::Cylinder { frame, r } = &b.face(self.face).surface else { return None };
        let k = self.by.iter().find(|x| x.0 == g)?.1;
        let (_, n) = height(&b.face(g).surface, frame.o, frame.z)?;
        let mut p = frame.o - n * (k * r);
        p = p + frame.z * (near - p).dot(frame.z);
        let s = &b.face(cap).surface;
        for _ in 0..12 {
            let (u, v, q) = s.closest_point(p);
            let m = s.normal(u, v);
            let c = m.dot(frame.z);
            if c.abs() < 0.05 {
                return None;
            }
            let t = (q - p).dot(m) / c;
            p = p + frame.z * t;
            if t.abs() < 1e-12 * (1.0 + p.len()) {
                return Some(p);
            }
        }
        None
    }
}
