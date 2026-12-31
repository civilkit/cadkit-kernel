//! Extended mate kinds (perpendicular, tangent, lock, symmetric, width,
//! hinge, slot, screw, gear, rackPinion, limits, and a working `angle`)
//! plus the degrees-of-freedom report.
//!
//! Nothing here is pinned by the oracle (it knows five kinds); the kinds are
//! built on the same one-mover Gauss-Seidel solver as the oracle kinds
//! ([`super::mate`]): every geometric mate lowers to constraint records
//! ([`Rec`]) of its mover. Kinds that couple two motions (gear, rackPinion,
//! screw, limits) cannot be written as records of one body; they run as a
//! "post" step after the mover's records: a direct rigid correction of the
//! follower (and of the driver when a drive `angle` is given), measured
//! against the placements both components had when the mate was created.
//!
//! The DOF report differentiates every mate's residual numerically (central
//! differences over a 6-vector twist of each floating component) and reads
//! the rank and null space off the eigen decomposition of `JᵀJ`.

use super::mate::{comp_box, find_ref, knorm, plane_normal, rows, MateRec, Rec, Row, Xf, MATE_CENTER_NOT_PARALLEL, MATE_CENTER_NOT_PLANAR, MATE_CENTER_SAME_FACE, MATE_CENTER_SPLIT, MATE_CONFLICT, MATE_FIXED, MATE_GEOMETRY, MATE_SAME_BODY};
use super::{Brep, FeatureKind, MateKind as K};
use crate::regen::{self, FeatureError, RegenState};
use crate::Feature;
use ck_core::linalg::{wrap_pi, Frame, Mat3, Vec3};
use ck_json::{Json, Obj};
use ck_topo::body::Body;

/// One connector endpoint of a connector-based mate.
#[derive(Debug, Clone)]
pub struct ConnEndpoint {
    /// Component index (`None` = top-level assembly connector, world-fixed).
    pub comp: Option<usize>,
    /// Connector feature id (`"C1"`).
    pub id: String,
    /// Local frame of the connector on its component (or world frame if `comp` is `None`).
    pub local: Frame,
}

/// Extra data of an extended mate.
#[derive(Debug, Clone, Default)]
pub struct Ext {
    /// Second face on the mover side (`a2`; width, hinge stop, ...).
    pub m2: Option<String>,
    /// Second face on the target side (`b2`).
    pub t2: Option<String>,
    /// Mirror / helper face (`c`).
    pub c: Option<String>,
    /// Target component (the driver for gear / rackPinion / screw).
    pub tc: usize,
    /// `angle` in radians: the target angle of an `angle` mate; the drive
    /// rotation of gear / rackPinion / screw.
    pub angle: Option<f64>,
    pub ratio: f64,
    pub pitch: f64,
    pub radius: f64,
    pub min: Option<f64>,
    pub max: Option<f64>,
    /// `limits` measure the angle instead of the distance.
    pub of_angle: bool,
    /// Rack travel direction when the rack is a plane (`dir`).
    pub dir: Option<Vec3>,
    /// Roles were swapped because the natural follower is fixed.
    pub swapped: bool,
    /// Side of the plane the contact is on (`±1`, fixed at creation; `flip`
    /// already applied) for tangent / one-wall slot.
    pub side: f64,
    pub creation: Option<Creation>,
    /// Motion drive (see [`super::motion`]), never written by a feature:
    /// hinge = rotation in radians about the axis, slot = slide in mm along the
    /// slot, both from the pose the mate was created at.
    pub drive: Option<f64>,
    /// Connector endpoints for connector-based mates (`fastened`, `revolute`, `slider`, `cylindrical`, `planar`).
    pub conn_m: Option<ConnEndpoint>,
    pub conn_t: Option<ConnEndpoint>,
    /// Mate-level local offset `[dx, dy, dz]` in target connector frame.
    pub offset: Option<Vec3>,
    /// Mate-level rotation about target connector Z (radians).
    pub rotate_z: f64,
}

/// Placements and axes at the moment the mate was created.
#[derive(Debug, Clone, Copy)]
pub struct Creation {
    pub pm0: Xf,
    pub pt0: Xf,
    /// Axis (point, unit direction) of the moving / target face.
    pub ax_m: (Vec3, Vec3),
    pub ax_t: (Vec3, Vec3),
}

// ------------------------------------------------------------ geometry

#[derive(Debug, Clone, Copy)]
pub enum G {
    Plane { o: Vec3, n: Vec3 },
    Cyl { o: Vec3, d: Vec3, r: f64 },
    Cone { o: Vec3, d: Vec3 },
    Sphere { c: Vec3, r: f64 },
}

impl G {
    fn dir(&self) -> Option<Vec3> {
        match *self {
            G::Plane { n, .. } => Some(n),
            G::Cyl { d, .. } | G::Cone { d, .. } => Some(d),
            G::Sphere { .. } => None,
        }
    }
    fn pt(&self) -> Vec3 {
        match *self {
            G::Plane { o, .. } | G::Cyl { o, .. } | G::Cone { o, .. } => o,
            G::Sphere { c, .. } => c,
        }
    }
    fn is_axis(&self) -> bool {
        matches!(self, G::Cyl { .. } | G::Cone { .. })
    }
}

pub fn geo(b: &Body, id: &str) -> Option<G> {
    use ck_geom::surface::Surface;
    let f = find_ref(b, id)?;
    match &b.face(f).surface {
        Surface::Plane { frame } => Some(G::Plane { o: frame.o, n: plane_normal(frame, b.face(f).sense) }),
        Surface::Cylinder { frame, r } => Some(G::Cyl { o: frame.o, d: knorm(frame.z), r: *r }),
        Surface::Cone { frame, .. } => Some(G::Cone { o: frame.o, d: knorm(frame.z) }),
        Surface::Sphere { frame, r } => Some(G::Sphere { c: frame.o, r: *r }),
        _ => None,
    }
}

fn gerr(detail: &str) -> FeatureError {
    FeatureError::new(MATE_GEOMETRY).with("detail", Json::Str(detail.to_string()))
}

fn sgn(x: f64) -> f64 {
    if x < 0.0 {
        -1.0
    } else {
        1.0
    }
}

pub fn inv(x: &Xf) -> Xf {
    let r = x.r;
    let rt = [r[0], r[3], r[6], r[1], r[4], r[7], r[2], r[5], r[8]];
    let it = Xf { r: rt, t: [0.0; 3] };
    let t = it.vec(Vec3::new(x.t[0], x.t[1], x.t[2]));
    Xf { r: rt, t: [-t.x, -t.y, -t.z] }
}

pub(super) fn axis_rot(o: Vec3, d: Vec3, ang: f64) -> Xf {
    let mut x = Xf::rotation(d, ang);
    let ro = x.vec(o);
    x.t = [o.x - ro.x, o.y - ro.y, o.z - ro.z];
    x
}

/// Rotation of `p` relative to `p0` about the world direction `d`
/// (wrapped to `(-π, π]`).
fn dtheta(p: &Xf, p0: &Xf, d: Vec3) -> f64 {
    let dd = p.compose(&inv(p0));
    let e = d.any_perp().normalize();
    let re = dd.vec(e);
    d.dot(e.cross(re)).atan2(e.dot(re))
}

/// Angle of the driving component `drv` about its coupling axis, continuous over turns: [`dtheta`] is wrapped to `(-π, π]`, so
/// the turn count comes from the hinge that drives `drv` (its drive value is not wrapped; the target of that hinge is taken to
/// hold still about the axis). Without such a hinge the wrapped angle stands.
fn driver_angle(mates: &[MateRec], drv: usize, pd: &Xf, cr: &Creation) -> f64 {
    turn_angle(mates, drv, pd, &cr.pt0, cr.ax_t.1)
}

/// [`driver_angle`] for any component `c` at `p`, measured from `p0` about the direction `ax` (the follower side of a coupling
/// uses its own creation pose and axis).
fn turn_angle(mates: &[MateRec], c: usize, p: &Xf, p0: &Xf, ax: Vec3) -> f64 {
    let w = dtheta(p, p0, ax);
    for h in mates {
        if h.kind != K::Hinge || h.mover != c {
            continue;
        }
        let Some(he) = h.ext.as_deref() else { continue };
        let (Some(d), Some(hc)) = (he.drive, he.creation) else { continue };
        let s = hc.ax_t.1.dot(ax);
        if s.abs() < 0.99 {
            continue;
        }
        let hint = sgn(s) * d;
        return w + std::f64::consts::TAU * ((hint - w) / std::f64::consts::TAU).round();
    }
    w
}

/// Displacement of the point `o` along `d` caused by `p ∘ p0⁻¹`.
fn dz(p: &Xf, p0: &Xf, o: Vec3, d: Vec3) -> f64 {
    let dd = p.compose(&inv(p0));
    d.dot(dd.point(o) - o)
}

/// Current axis of a face axis recorded at creation.
pub(super) fn cur_axis(p: &Xf, p0: &Xf, ax: (Vec3, Vec3)) -> (Vec3, Vec3) {
    let dd = p.compose(&inv(p0));
    (dd.point(ax.0), dd.vec(ax.1).normalize())
}

fn reflect_xf(o: Vec3, n: Vec3) -> Xf {
    // p ↦ p − 2((p − o)·n) n
    let r = [
        1.0 - 2.0 * n.x * n.x,
        -2.0 * n.x * n.y,
        -2.0 * n.x * n.z,
        -2.0 * n.y * n.x,
        1.0 - 2.0 * n.y * n.y,
        -2.0 * n.y * n.z,
        -2.0 * n.z * n.x,
        -2.0 * n.z * n.y,
        1.0 - 2.0 * n.z * n.z,
    ];
    let m = Xf { r, t: [0.0; 3] };
    let mo = m.vec(o);
    Xf { r, t: [o.x - mo.x, o.y - mo.y, o.z - mo.z] }
}

// ------------------------------------------------------------- records

fn two_axes_concentric(gm: G, gt: G) -> Result<Vec<Rec>, FeatureError> {
    match (gm, gt) {
        (a, b) if a.is_axis() && b.is_axis() => {
            let (p, d) = (a.pt(), a.dir().unwrap());
            let (q, u) = (b.pt(), b.dir().unwrap());
            Ok(vec![Rec::Dir { a: d, b: u, s: sgn(d.dot(u)) }, Rec::PtLine { p, q, u }])
        }
        _ => Err(gerr("concentric faces must be cylindrical or conical")),
    }
}

/// Current world-space frame of a connector endpoint.
fn conn_world_frame(asm: &super::mate::Assembly, ep: &ConnEndpoint) -> Frame {
    match ep.comp {
        Some(c) => asm.components[c].place.frame(&ep.local),
        None => ep.local,
    }
}

/// Target connector world frame with mate-level `offset`, `flip`, and `rotateZ` applied.
fn target_conn_frame(asm: &super::mate::Assembly, m: &MateRec, e: &Ext) -> Option<Frame> {
    let ep = e.conn_t.as_ref()?;
    let mut fr = conn_world_frame(asm, ep);
    if let Some(off) = e.offset {
        fr.o = fr.o + fr.x.scale(off.x) + fr.y.scale(off.y) + fr.z.scale(off.z);
    } else if m.distance != 0.0 {
        fr.o = fr.o + fr.z.scale(m.distance);
    }
    if m.flip {
        fr.x = -fr.x;
        fr.z = -fr.z;
    }
    if e.rotate_z.abs() > 0.0 {
        let rot = Mat3::rotation(fr.z, e.rotate_z);
        fr.x = rot.mul_vec(fr.x).normalize();
        fr.y = rot.mul_vec(fr.y).normalize();
    }
    Some(fr)
}

/// The world frames a connector joint is measured between: the mover's connector, and the target's with the mate's offset, flip
/// and turn applied.
pub(super) fn joint_frames(asm: &super::mate::Assembly, m: &MateRec) -> Option<(Frame, Frame)> {
    let e = m.ext.as_deref()?;
    Some((conn_world_frame(asm, e.conn_m.as_ref()?), target_conn_frame(asm, m, e)?))
}

/// Constraint records for connector-based joint mates (`fastened`, `revolute`,
/// `slider`, `cylindrical`, `planar`).
fn recs_connector(asm: &super::mate::Assembly, m: &MateRec, e: &Ext) -> Result<Vec<Rec>, FeatureError> {
    let ep_m = e.conn_m.as_ref().ok_or_else(|| FeatureError::new(regen::codes::MISSING_REFERENCE))?;
    let fm = conn_world_frame(asm, ep_m);
    let ft = target_conn_frame(asm, m, e).ok_or_else(|| FeatureError::new(regen::codes::MISSING_REFERENCE))?;
    connector_recs(m.kind, fm, ft).ok_or_else(|| FeatureError::new(MATE_GEOMETRY))
}

/// The constraint records of a connector joint of `kind` between the mover's world frame `fm` and the target's `ft`
/// (`None` for a kind that is not a connector joint).
fn connector_recs(kind: K, fm: Frame, ft: Frame) -> Option<Vec<Rec>> {
    Some(match kind {
        K::Fastened => vec![
            Rec::Dir { a: fm.z, b: ft.z, s: 1.0 },
            Rec::Dir { a: fm.x, b: ft.x, s: 1.0 },
            Rec::PtPlane { p: fm.o, q: ft.o, n: ft.x, d: 0.0 },
            Rec::PtPlane { p: fm.o, q: ft.o, n: ft.y, d: 0.0 },
            Rec::PtPlane { p: fm.o, q: ft.o, n: ft.z, d: 0.0 },
        ],
        K::Revolute => vec![
            Rec::Dir { a: fm.z, b: ft.z, s: 1.0 },
            Rec::PtPlane { p: fm.o, q: ft.o, n: ft.x, d: 0.0 },
            Rec::PtPlane { p: fm.o, q: ft.o, n: ft.y, d: 0.0 },
            Rec::PtPlane { p: fm.o, q: ft.o, n: ft.z, d: 0.0 },
        ],
        K::Slider => vec![
            Rec::Dir { a: fm.z, b: ft.z, s: 1.0 },
            Rec::Dir { a: fm.x, b: ft.x, s: 1.0 },
            Rec::PtPlane { p: fm.o, q: ft.o, n: ft.x, d: 0.0 },
            Rec::PtPlane { p: fm.o, q: ft.o, n: ft.y, d: 0.0 },
        ],
        K::Cylindrical => vec![
            Rec::Dir { a: fm.z, b: ft.z, s: 1.0 },
            Rec::PtPlane { p: fm.o, q: ft.o, n: ft.x, d: 0.0 },
            Rec::PtPlane { p: fm.o, q: ft.o, n: ft.y, d: 0.0 },
        ],
        K::Planar => vec![
            Rec::Dir { a: fm.z, b: ft.z, s: 1.0 },
            Rec::PtPlane { p: fm.o, q: ft.o, n: ft.z, d: 0.0 },
        ],
        _ => return None,
    })
}

/// The residual of a connector joint (`fastened`, `revolute`, `slider`, `cylindrical`, `planar`) with its two connectors at
/// the world frames `fm` (mover) and `ft` (target), from the same records the solver uses: the largest positional row (mm)
/// and the largest angular row (radians). `None` for another kind. An importer checks a joint it writes against the
/// placements it writes with this, before the solver ever sees it (ck-wasm `sldasmTree`).
pub fn connector_joint_residual(kind: K, fm: Frame, ft: Frame) -> Option<(f64, f64)> {
    let recs = connector_recs(kind, fm, ft)?;
    let (mut pos, mut ang) = (0.0f64, 0.0f64);
    for r in &recs {
        let v = eval_recs(std::slice::from_ref(r), 1.0);
        let m = v.iter().fold(0.0f64, |a, x| a.max(x.abs()));
        if matches!(r, Rec::Dir { .. } | Rec::DirDot { .. }) {
            ang = ang.max(m);
        } else {
            pos = pos.max(m);
        }
    }
    Some((pos, ang))
}

/// `center`: the part's two faces (`moving`, `m2`) centred between the reference's two faces (`target`, `t2`).
fn recs_center(b: &Body, m: &MateRec, e: &Ext) -> Result<Vec<Rec>, FeatureError> {
    let (m2, t2) = (e.m2.as_deref(), e.t2.as_deref());
    let (Some(m2), Some(t2)) = (m2, t2) else { return Err(FeatureError::new(regen::codes::MISSING_REFERENCE)) };
    let plane = |id: &str| match geo(b, id) {
        Some(G::Plane { o, n }) => Ok((o, n)),
        _ => Err(FeatureError::new(MATE_CENTER_NOT_PLANAR)),
    };
    let (p1, n1) = plane(&m.moving)?;
    let (p2, n2) = plane(m2)?;
    let (q1, t1) = plane(&m.target)?;
    let (q2, t2n) = plane(t2)?;
    for ((id1, id2), (o1, o2, na, nb)) in [((m.moving.as_str(), m2), (p1, p2, n1, n2)), ((m.target.as_str(), t2), (q1, q2, t1, t2n))] {
        let same_id = matches!((find_ref(b, id1), find_ref(b, id2)), (Some(x), Some(y)) if x == y);
        if same_id || (na.dot(nb).abs() > 1.0 - 1e-9 && na.dot(o2 - o1).abs() < 1e-9) {
            return Err(FeatureError::new(MATE_CENTER_SAME_FACE));
        }
        if na.dot(nb).abs() < 1.0 - 1e-6 {
            return Err(FeatureError::new(MATE_CENTER_NOT_PARALLEL));
        }
    }
    // the mid-plane of the part's two faces on the mid-plane of the reference's two faces: the signed distances of the part's faces
    // to their walls are equal whatever the gap (a Distance mate keeps one of them fixed instead)
    let (mid_m, mid_t) = ((p1 + p2).scale(0.5), (q1 + q2).scale(0.5));
    Ok(vec![Rec::Dir { a: n1, b: t1, s: sgn(n1.dot(t1)) }, Rec::PtPlane { p: mid_m, q: mid_t, n: t1, d: 0.0 }])
}

/// Records of an extended mate for its mover (the body is at the current
/// pose).
pub fn recs_ext(asm: &super::mate::Assembly, b: &Body, m: &MateRec) -> Result<Vec<Rec>, FeatureError> {
    let e = m.ext.as_deref().ok_or_else(|| gerr("no extension"))?;
    if m.kind.is_connector_joint() {
        return recs_connector(asm, m, e);
    }
    if m.kind == K::Center {
        return recs_center(b, m, e);
    }
    let g = |id: &str| geo(b, id).ok_or_else(|| FeatureError::new(MATE_GEOMETRY));
    let gm = g(&m.moving)?;
    let gt = g(&m.target)?;
    let flip = m.flip;
    Ok(match m.kind {
        K::Perpendicular => match (gm, gt) {
            (a, t) if a.dir().is_some() && t.dir().is_some() => {
                let (da, dt) = (a.dir().unwrap(), t.dir().unwrap());
                if matches!(a, G::Plane { .. }) == matches!(t, G::Plane { .. }) {
                    vec![Rec::DirDot { a: da, b: dt, c: 0.0 }]
                } else {
                    // an axis perpendicular to a plane lies along its normal
                    vec![Rec::Dir { a: da, b: dt, s: sgn(da.dot(dt)) }]
                }
            }
            _ => return Err(gerr("perpendicular needs planes or axes")),
        },
        K::Angle => match (gm.dir(), gt.dir()) {
            (Some(a), Some(t)) => {
                let th = e.angle.unwrap_or(0.0);
                let th = if flip { std::f64::consts::PI - th } else { th };
                vec![Rec::DirDot { a, b: t, c: th.cos() }]
            }
            _ => return Err(gerr("angle needs planes or axes")),
        },
        K::Tangent => tangent(gm, gt, flip, if e.side == 0.0 { 1.0 } else { e.side })?,
        K::Lock => {
            let cr = e.creation.as_ref().ok_or_else(|| gerr("lock without a creation pose"))?;
            let rel = inv(&cr.pt0).compose(&cr.pm0);
            let want = asm.components[e.tc].place.compose(&rel);
            let cur = asm.components[m.mover].place;
            let (ex, ey) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0));
            let o = Vec3::new(cur.t[0], cur.t[1], cur.t[2]);
            let w = Vec3::new(want.t[0], want.t[1], want.t[2]);
            vec![
                Rec::Dir { a: cur.vec(ex), b: want.vec(ex), s: 1.0 },
                Rec::Dir { a: cur.vec(ey), b: want.vec(ey), s: 1.0 },
                Rec::PtPlane { p: o, q: w, n: ex, d: 0.0 },
                Rec::PtPlane { p: o, q: w, n: ey, d: 0.0 },
                Rec::PtPlane { p: o, q: w, n: Vec3::new(0.0, 0.0, 1.0), d: 0.0 },
            ]
        }
        K::Symmetric => {
            let cid = e.c.as_deref().ok_or_else(|| FeatureError::new(regen::codes::MISSING_REFERENCE))?;
            let G::Plane { o: oc, n: nc } = g(cid)? else { return Err(gerr("symmetric: c must be a planar face")) };
            let mir = reflect_xf(oc, nc);
            match (gm, gt) {
                (G::Plane { o: p, n: a }, G::Plane { o: q, n: t }) => {
                    let (mq, mt) = (mir.point(q), mir.vec(t));
                    vec![Rec::Dir { a, b: mt, s: 1.0 }, Rec::PtPlane { p, q: mq, n: mt, d: 0.0 }]
                }
                (G::Cyl { o: p, d: a, .. }, G::Cyl { o: q, d: t, .. }) => {
                    let (mq, mt) = (mir.point(q), mir.vec(t));
                    vec![Rec::Dir { a, b: mt, s: sgn(a.dot(mt)) }, Rec::PtLine { p, q: mq, u: mt }]
                }
                (G::Sphere { c: p, .. }, G::Sphere { c: q, .. }) => {
                    let mq = mir.point(q);
                    (0..3)
                        .map(|i| {
                            let mut n = [0.0; 3];
                            n[i] = 1.0;
                            Rec::PtPlane { p, q: mq, n: Vec3::from_array(n), d: 0.0 }
                        })
                        .collect()
                }
                _ => return Err(gerr("symmetric needs two planes, two cylinders or two spheres")),
            }
        }
        K::Width => {
            let (m2, t2) = (e.m2.as_deref(), e.t2.as_deref());
            let (Some(m2), Some(t2)) = (m2, t2) else { return Err(FeatureError::new(regen::codes::MISSING_REFERENCE)) };
            let (G::Plane { o: p1, n: n1 }, G::Plane { o: p2, n: n2 }) = (gm, g(m2)?) else { return Err(gerr("width: a and a2 must be planar")) };
            let (G::Plane { o: q1, n: t1 }, G::Plane { o: q2, n: t2n }) = (gt, g(t2)?) else { return Err(gerr("width: b and b2 must be planar")) };
            if n1.dot(n2).abs() < 1.0 - 1e-6 || t1.dot(t2n).abs() < 1.0 - 1e-6 {
                return Err(gerr("width: the two faces of a side must be parallel"));
            }
            let (mid_m, mid_t) = ((p1 + p2).scale(0.5), (q1 + q2).scale(0.5));
            vec![Rec::Dir { a: n1, b: t1, s: sgn(n1.dot(t1)) }, Rec::PtPlane { p: mid_m, q: mid_t, n: t1, d: 0.0 }]
        }
        K::Hinge => {
            let mut v = two_axes_concentric(gm, gt)?;
            if let (Some(m2), Some(t2)) = (e.m2.as_deref(), e.t2.as_deref()) {
                let (G::Plane { o: p, .. }, G::Plane { o: q, n }) = (g(m2)?, g(t2)?) else { return Err(gerr("hinge: a2 and b2 (axial stop) must be planar")) };
                v.push(Rec::PtPlane { p, q, n, d: m.distance });
            }
            v
        }
        K::Slide => match two_axes_concentric(gm, gt) {
            Ok(v) => v,
            Err(_) => return Err(gerr("slide: a and b must be cylindrical or conical faces (the stem and its guide)")),
        },
        K::Slot => {
            let G::Cyl { o: p, d, r } = gm else { return Err(gerr("slot: a must be the pin (cylindrical face)")) };
            let G::Plane { o: q, n } = gt else { return Err(gerr("slot: b must be a planar slot wall")) };
            let mut v = vec![Rec::DirDot { a: d, b: n, c: 0.0 }];
            match e.t2.as_deref() {
                Some(t2) => {
                    let G::Plane { o: q2, .. } = g(t2)? else { return Err(gerr("slot: b2 must be a planar slot wall")) };
                    v.push(Rec::PtPlane { p, q: (q + q2).scale(0.5), n, d: 0.0 });
                }
                None => {
                    let side = if e.side == 0.0 { 1.0 } else { e.side };
                    v.push(Rec::PtPlane { p, q, n, d: side * r });
                }
            }
            v
        }
        K::Screw => two_axes_concentric(gm, gt)?,
        K::Gear => {
            if !gm.is_axis() || !gt.is_axis() {
                return Err(gerr("gear: a and b must be cylindrical faces (the gear axes)"));
            }
            vec![]
        }
        K::RackPinion => {
            // mover = the rack (a or b follows the driver), target = the pinion
            if !matches!(gt, G::Cyl { .. }) {
                return Err(gerr("rackPinion: a must be the pinion (cylindrical face)"));
            }
            if !(gm.is_axis() || (matches!(gm, G::Plane { .. }) && e.dir.is_some())) {
                return Err(gerr("rackPinion: b must be a cylindrical rack or a planar face with `dir`"));
            }
            vec![]
        }
        K::Limits => {
            if e.of_angle {
                if gm.dir().is_none() || gt.dir().is_none() {
                    return Err(gerr("limits (angle) needs planes or axes"));
                }
            } else if !matches!((gm, gt), (G::Plane { .. }, G::Plane { .. })) {
                return Err(gerr("limits (distance) needs two planar faces"));
            }
            vec![]
        }
        _ => return Err(FeatureError::new(MATE_GEOMETRY)),
    })
}

/// Side of the plane (`+1` along its normal) the other face starts on.
pub fn side_of(gm: G, gt: G) -> f64 {
    match (gm, gt) {
        (G::Cyl { o: p, .. }, G::Plane { o: q, n }) | (G::Sphere { c: p, .. }, G::Plane { o: q, n }) => sgn(n.dot(p - q)),
        (G::Plane { o: p, n }, G::Cyl { o: q, .. }) | (G::Plane { o: p, n }, G::Sphere { c: q, .. }) => sgn(n.dot(q - p)),
        _ => 1.0,
    }
}

fn tangent(gm: G, gt: G, flip: bool, side: f64) -> Result<Vec<Rec>, FeatureError> {
    // flip: internal contact (radius difference) instead of external (sum)
    let dist = |r1: f64, r2: f64| if flip { (r1 - r2).abs() } else { r1 + r2 };
    Ok(match (gm, gt) {
        (G::Cyl { o: p, d, r }, G::Plane { o: q, n }) => vec![Rec::DirDot { a: d, b: n, c: 0.0 }, Rec::PtPlane { p, q, n, d: side * r }],
        (G::Plane { o: p, n }, G::Cyl { o: q, d, r }) => vec![Rec::DirDot { a: n, b: d, c: 0.0 }, Rec::PlanePt { p, n, q, d: side * r }],
        (G::Sphere { c: p, r }, G::Plane { o: q, n }) => vec![Rec::PtPlane { p, q, n, d: side * r }],
        (G::Plane { o: p, n }, G::Sphere { c: q, r }) => vec![Rec::PlanePt { p, n, q, d: side * r }],
        (G::Cyl { o: p, d, r: r1 }, G::Cyl { o: q, d: u, r: r2 }) => {
            let want = dist(r1, r2);
            let contact = if want < 1e-9 { Rec::PtLine { p, q, u } } else { Rec::LineDist { p, q, u, d: want } };
            vec![Rec::Dir { a: d, b: u, s: sgn(d.dot(u)) }, contact]
        }
        (G::Sphere { c: p, r: r1 }, G::Sphere { c: q, r: r2 }) => {
            let want = dist(r1, r2);
            if want < 1e-9 {
                (0..3)
                    .map(|i| {
                        let mut n = [0.0; 3];
                        n[i] = 1.0;
                        Rec::PtPlane { p, q, n: Vec3::from_array(n), d: 0.0 }
                    })
                    .collect()
            } else {
                vec![Rec::PtDist { p, q, d: want }]
            }
        }
        (G::Sphere { c: p, r: r1 }, G::Cyl { o: q, d: u, r: r2 }) => {
            let want = dist(r1, r2);
            vec![if want < 1e-9 { Rec::PtLine { p, q, u } } else { Rec::LineDist { p, q, u, d: want } }]
        }
        (G::Cyl { .. }, G::Sphere { .. }) => return Err(gerr("tangent: put the sphere in a and the cylinder in b")),
        _ => return Err(gerr("tangent supports plane, cylinder and sphere faces")),
    })
}

// ------------------------------------------------------------ execution

fn comp_scale(asm: &super::mate::Assembly, b: &Body, k: usize) -> (Vec3, f64) {
    match comp_box(b, &asm.components[k].range) {
        Some((lo, hi)) => ((lo + hi).scale(0.5), lo.dist(hi) * 0.5),
        None => (Vec3::ZERO, 0.0),
    }
}

/// Resolve `{ kind: "connector", id: "C1", component?: "F5" }` to a [`ConnEndpoint`].
fn resolve_conn_endpoint(br: &Brep, state: &RegenState, j: Option<&Json>) -> Option<ConnEndpoint> {
    let obj = j?;
    if obj.get("kind").and_then(|v| v.as_str()) != Some("connector") {
        return None;
    }
    let id = obj.get("id").and_then(|v| v.as_str())?;
    if let Some(comp_id) = obj.get("component").and_then(|v| v.as_str()) {
        let ci = br.component_by_id(comp_id)?;
        let (_, _, local) = br.asm.components[ci].connectors.iter().find(|c| c.0 == id)?;
        return Some(ConnEndpoint { comp: Some(ci), id: id.to_string(), local: *local });
    }
    // No component specified: match a unique component connector, else a top-level assembly connector.
    let mut found: Option<(usize, Frame)> = None;
    for (ci, comp) in br.asm.components.iter().enumerate() {
        if let Some((_, _, local)) = comp.connectors.iter().find(|c| c.0 == id) {
            if found.is_some() {
                return None; // ambiguous across multiple components
            }
            found = Some((ci, *local));
        }
    }
    if let Some((ci, local)) = found {
        return Some(ConnEndpoint { comp: Some(ci), id: id.to_string(), local });
    }
    state.connector(id).map(|local| ConnEndpoint { comp: None, id: id.to_string(), local })
}

fn eval_mate_offset(f: &Feature, state: &RegenState) -> Result<Option<Vec3>, FeatureError> {
    let Some(v) = f.raw.get("offset") else { return Ok(None) };
    if let Some(arr) = v.as_arr() {
        if arr.len() != 3 {
            return Err(FeatureError::new(regen::codes::INVALID_VALUE));
        }
        let x = crate::expr::eval_field(Some(&arr[0]), &state.vars, 0.0).map_err(FeatureError::new)?;
        let y = crate::expr::eval_field(Some(&arr[1]), &state.vars, 0.0).map_err(FeatureError::new)?;
        let z = crate::expr::eval_field(Some(&arr[2]), &state.vars, 0.0).map_err(FeatureError::new)?;
        if !(x.is_finite() && y.is_finite() && z.is_finite()) {
            return Err(FeatureError::new(regen::codes::INVALID_VALUE));
        }
        return Ok(Some(Vec3::new(x, y, z)));
    }
    let z = crate::expr::eval_field(Some(v), &state.vars, 0.0).map_err(FeatureError::new)?;
    if !z.is_finite() {
        return Err(FeatureError::new(regen::codes::INVALID_VALUE));
    }
    Ok(Some(Vec3::new(0.0, 0.0, z)))
}

/// `mate` of a connector-based joint kind (`fastened`, `revolute`, `slider`, `cylindrical`, `planar`).
fn exec_connector_mate(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let FeatureKind::Mate { kind, flip, .. } = &f.kind else { unreachable!() };
    let ep_a = resolve_conn_endpoint(br, state, f.raw.get("a")).ok_or_else(|| FeatureError::new(regen::codes::MISSING_REFERENCE))?;
    let ep_b = resolve_conn_endpoint(br, state, f.raw.get("b")).ok_or_else(|| FeatureError::new(regen::codes::MISSING_REFERENCE))?;
    if ep_a.comp.is_some() && ep_a.comp == ep_b.comp {
        return Err(FeatureError::new(MATE_SAME_BODY));
    }
    let fa = ep_a.comp.is_none_or(|c| br.asm.components[c].fixed);
    let fb = ep_b.comp.is_none_or(|c| br.asm.components[c].fixed);
    if fa && fb {
        return Err(FeatureError::new(MATE_FIXED));
    }
    let opt = |k: &str, state: &RegenState| -> Result<Option<f64>, FeatureError> {
        if f.raw.get(k).is_some() {
            let v = state.num(f, k, 0.0)?;
            if !v.is_finite() {
                return Err(FeatureError::new(regen::codes::BAD_EXPRESSION));
            }
            Ok(Some(v))
        } else {
            Ok(None)
        }
    };
    let distance = state.num(f, "distance", 0.0)?;
    let offset = eval_mate_offset(f, state)?;
    let rotate_z = if f.raw.get("rotateZ").is_some() {
        let rz = state.num(f, "rotateZ", 0.0)?;
        if !rz.is_finite() {
            return Err(FeatureError::new(regen::codes::INVALID_VALUE));
        }
        rz.to_radians()
    } else {
        0.0
    };
    let min = opt("min", state)?;
    let max = opt("max", state)?;
    if let (Some(lo), Some(hi)) = (min, max) {
        if lo > hi {
            return Err(gerr("limits: min is above max"));
        }
    }
    let (mover, conn_m, conn_t, tc) = if fa {
        (ep_b.comp.unwrap(), ep_b, ep_a.clone(), ep_a.comp.unwrap_or(usize::MAX))
    } else {
        (ep_a.comp.unwrap(), ep_a, ep_b.clone(), ep_b.comp.unwrap_or(usize::MAX))
    };
    let ext = Ext {
        tc,
        min,
        max,
        conn_m: Some(conn_m.clone()),
        conn_t: Some(conn_t.clone()),
        offset,
        rotate_z,
        ..Ext::default()
    };
    let m = MateRec {
        id: f.id.clone(),
        kind: *kind,
        mover,
        moving: conn_m.id.clone(),
        target: conn_t.id.clone(),
        distance,
        flip: *flip,
        range: (None, None),
        ext: Some(Box::new(ext)),
    };
    // validate records
    recs_connector(&br.asm, &m, m.ext.as_deref().unwrap())?;
    let saved_body = br.body.clone();
    let saved_places: Vec<Xf> = br.asm.components.iter().map(|c| c.place).collect();
    br.asm.mates.push(m);
    let mut r = super::mate::solve_all(br, mover);
    if r.is_err() && matches!(kind, K::Fastened | K::Slider) {
        // Escape pure 180-degree antiparallel X singularity about Z (e.g. rotateZ: 180)
        br.body = saved_body.clone();
        for (c, p) in br.asm.components.iter_mut().zip(saved_places.iter().copied()) {
            c.place = p;
        }
        let m_ref = br.asm.mates.last().unwrap();
        let e_ref = m_ref.ext.as_deref().unwrap();
        if let Some(ft) = target_conn_frame(&br.asm, m_ref, e_ref) {
            let fm = conn_world_frame(&br.asm, e_ref.conn_m.as_ref().unwrap());
            move_comp(br, mover, &axis_rot(fm.o, ft.z, 0.05));
            r = super::mate::solve_all(br, mover);
        }
    }
    if let Err(mut err) = r {
        let new = br.asm.mates.pop().unwrap();
        br.body = saved_body;
        for (c, p) in br.asm.components.iter_mut().zip(saved_places) {
            c.place = p;
        }
        let with = record_conflict(br, &new, tc);
        if err.code == MATE_CONFLICT {
            err = err.with("mates", Json::Arr(std::iter::once(new.id.clone()).chain(with.iter().cloned()).map(Json::Str).collect()));
        }
        return Err(err);
    }
    super::mate::update_dof(br);
    Ok(())
}

/// `mate` of an extended kind.
pub fn exec_ext(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let FeatureKind::Mate { kind, a, b, flip, a2, b2, c, .. } = &f.kind else { unreachable!() };
    if kind.is_connector_joint() {
        return exec_connector_mate(br, state, f);
    }
    let s = |r: &Option<super::Ref>| r.as_ref().map(|r| r.as_str().to_string());
    let (mut ra, mut rb, mut ra2, mut rb2, mut rc) = (s(a), s(b), s(a2), s(b2), s(c));
    if *kind == K::Center {
        // wire: `a`, `b` the reference faces, `c`, `d` the part's faces. Inside, the part is the first side (`a`, `a2`), so it
        // moves unless it is fixed.
        let rd = f.raw.get("d").and_then(Json::as_str).map(str::to_string);
        let (ref_a, ref_b, part_c, part_d) = (ra.take(), rb.take(), rc.take(), rd);
        for r in [&ref_a, &ref_b, &part_c, &part_d] {
            if !r.as_deref().is_some_and(|r| br.component_of(r).is_some()) {
                return Err(FeatureError::new(regen::codes::MISSING_REFERENCE));
            }
        }
        let comp = |r: &Option<String>| r.as_deref().and_then(|r| br.component_of(r));
        if comp(&ref_a) != comp(&ref_b) || comp(&part_c) != comp(&part_d) {
            return Err(FeatureError::new(MATE_CENTER_SPLIT));
        }
        (ra, rb, ra2, rb2) = (part_c, ref_a, part_d, ref_b);
    }
    let ca = ra.as_deref().and_then(|r| br.component_of(r));
    let cb = rb.as_deref().and_then(|r| br.component_of(r));
    let (Some(ca), Some(cb)) = (ca, cb) else { return Err(FeatureError::new(regen::codes::MISSING_REFERENCE)) };
    if ca == cb {
        return Err(FeatureError::new(MATE_SAME_BODY));
    }
    let (ra, rb) = (ra.unwrap(), rb.unwrap());
    for r in [&ra2, &rb2, &rc].into_iter().flatten() {
        if br.component_of(r).is_none() {
            return Err(FeatureError::new(regen::codes::MISSING_REFERENCE));
        }
    }
    let (fa, fb) = (br.asm.components[ca].fixed, br.asm.components[cb].fixed);
    if fa && fb {
        return Err(FeatureError::new(MATE_FIXED));
    }
    let present = |k: &str| f.raw.get(k).is_some();
    let opt = |k: &str, state: &RegenState| -> Result<Option<f64>, FeatureError> {
        if present(k) {
            Ok(Some(state.num(f, k, 0.0)?)).and_then(|v: Option<f64>| match v {
                Some(x) if !x.is_finite() => Err(FeatureError::new(regen::codes::BAD_EXPRESSION)),
                v => Ok(v),
            })
        } else {
            Ok(None)
        }
    };
    let distance = state.num(f, "distance", 0.0)?;
    let angle = opt("angle", state)?.map(f64::to_radians);
    let ratio = state.num(f, "ratio", 1.0)?;
    let pitch = state.num(f, "pitch", 1.0)?;
    let radius = state.num(f, "radius", 1.0)?;
    let min = opt("min", state)?;
    let max = opt("max", state)?;
    let of_angle = f.raw.get("of").and_then(|v| v.as_str()) == Some("angle");
    let dir = f.raw.get("dir").and_then(Json::as_vec3).map(Vec3::from_array).and_then(|v| v.try_normalize());
    if matches!(kind, K::Gear) && !(ratio.is_finite() && ratio > 0.0) {
        return Err(gerr("gear: ratio must be positive"));
    }
    if matches!(kind, K::RackPinion) && !(radius.is_finite() && radius > 0.0) {
        return Err(gerr("rackPinion: radius must be positive"));
    }
    if matches!(kind, K::Screw) && !pitch.is_finite() {
        return Err(gerr("screw: bad pitch"));
    }
    if matches!(kind, K::Limits) {
        if min.is_none() && max.is_none() {
            return Err(gerr("limits: give min and/or max"));
        }
        if let (Some(lo), Some(hi)) = (min, max) {
            if lo > hi {
                return Err(gerr("limits: min is above max"));
            }
        }
    }
    let coupling = matches!(kind, K::Gear | K::RackPinion | K::Screw);
    // roles
    let (mover, moving, target, tc, m2, t2, swapped) = if coupling {
        // driver = a, follower = b; the follower must float
        if fb {
            if matches!(kind, K::RackPinion) {
                return Err(FeatureError::new(MATE_FIXED).with("detail", Json::Str("rackPinion: the rack (b) must float".into())));
            }
            (ca, ra, rb, cb, ra2, rb2, true)
        } else {
            (cb, rb, ra, ca, rb2, ra2, false)
        }
    } else if fa {
        (cb, rb, ra, ca, rb2, ra2, false)
    } else {
        (ca, ra, rb, cb, ra2, rb2, false)
    };
    let mut ext = Ext {
        m2,
        t2,
        c: rc,
        tc,
        angle,
        ratio: if swapped && matches!(kind, K::Gear) { 1.0 / ratio } else { ratio },
        pitch,
        radius,
        min,
        max,
        of_angle,
        dir,
        swapped,
        side: 0.0,
        creation: None,
        drive: None,
        ..Ext::default()
    };
    let body = br.body.as_ref().unwrap();
    if *kind != K::Center {
        let gm = geo(body, &moving).ok_or_else(|| gerr("unsupported face geometry"))?;
        let gt = geo(body, &target).ok_or_else(|| gerr("unsupported face geometry"))?;
        let axis = |g: G| g.dir().map(|d| (g.pt(), d)).unwrap_or((g.pt(), Vec3::new(0.0, 0.0, 1.0)));
        ext.side = side_of(gm, gt) * if *flip { -1.0 } else { 1.0 };
        if !coupling {
            ext.creation = Some(Creation { pm0: br.asm.components[mover].place, pt0: br.asm.components[tc].place, ax_m: axis(gm), ax_t: axis(gt) });
        }
    }
    let m = MateRec { id: f.id.clone(), kind: *kind, mover, moving, target, distance, flip: *flip, range: (None, None), ext: Some(Box::new(ext)) };
    // validate the geometry before keeping it
    recs_ext(&br.asm, body, &m)?;
    // snapshot for a clean rollback on conflict
    let saved_body = br.body.clone();
    let saved_places: Vec<Xf> = br.asm.components.iter().map(|c| c.place).collect();
    br.asm.mates.push(m);
    let mut r = super::mate::solve_all(br, mover);
    if r.is_ok() && coupling {
        // couplings are measured from the pose the other mates of this one
        // (hinge-like records) left behind: capture it, then solve again
        let (mi, ai) = (br.asm.mates.len() - 1, br.asm.mates[br.asm.mates.len() - 1].clone());
        let b = br.body.as_ref().unwrap();
        let (gm, gt) = (geo(b, &ai.moving), geo(b, &ai.target));
        if let (Some(gm), Some(gt)) = (gm, gt) {
            let axis = |g: G| g.dir().map(|d| (g.pt(), d)).unwrap_or((g.pt(), Vec3::new(0.0, 0.0, 1.0)));
            let cr = Creation { pm0: br.asm.components[mover].place, pt0: br.asm.components[tc].place, ax_m: axis(gm), ax_t: axis(gt) };
            br.asm.mates[mi].ext.as_mut().unwrap().creation = Some(cr);
            r = super::mate::solve_all(br, mover);
        } else {
            r = Err(FeatureError::new(MATE_GEOMETRY));
        }
    }
    if *kind == K::Slide {
        // the slide's zero is the pose the solve leaves: its two axes must lie on one line there, checked afresh from the faces
        // (a solve that failed, or one that ended with the axes apart, is refused with the gap)
        let gap = slide_axis_gap(br.body.as_ref().unwrap(), &br.asm.mates[br.asm.mates.len() - 1]);
        if !gap.is_some_and(|(pos, ang)| pos <= SLIDE_POS_TOL && ang <= SLIDE_ANG_TOL) {
            let detail = match gap {
                Some((pos, ang)) => format!("slide {}: the two axes stay {pos:.3e} mm apart and {:.3e} degrees out of line where the other mates hold the parts", f.id, ang.to_degrees()),
                None => format!("slide {}: a and b must be cylindrical or conical faces", f.id),
            };
            let code = if r.is_ok() || gap.is_some() { super::mate::MATE_SLIDE_NOT_COAXIAL } else { MATE_GEOMETRY };
            let others = r.as_ref().err().and_then(|e| e.params.iter().find(|(k, _)| k == "mates").map(|(_, v)| v.clone()));
            let mut err = FeatureError::new(code).with("detail", Json::Str(detail));
            if let Some(m) = others {
                err = err.with("mates", m);
            }
            r = Err(err);
        }
    }
    if let Err(mut err) = r {
        let new = br.asm.mates.pop().unwrap();
        br.body = saved_body;
        for (c, p) in br.asm.components.iter_mut().zip(saved_places) {
            c.place = p;
        }
        let with = record_conflict(br, &new, tc);
        if err.code == MATE_CONFLICT || (err.code == super::mate::MATE_SLIDE_NOT_COAXIAL && !err.params.iter().any(|(k, _)| k == "mates")) {
            err = err.with("mates", Json::Arr(std::iter::once(new.id.clone()).chain(with.iter().cloned()).map(Json::Str).collect()));
        }
        return Err(err);
    }
    if matches!(kind, K::Hinge | K::Slot | K::Slide) {
        // a drive value is measured from the pose the mate left the parts in (0 = assembled), so the creation pose is the solved one
        let (mi, b) = (br.asm.mates.len() - 1, br.body.as_ref().unwrap());
        let am = br.asm.mates[mi].clone();
        if let (Some(gm), Some(gt)) = (geo(b, &am.moving), geo(b, &am.target)) {
            let axis = |g: G| g.dir().map(|d| (g.pt(), d)).unwrap_or((g.pt(), Vec3::new(0.0, 0.0, 1.0)));
            let cr = Creation { pm0: br.asm.components[mover].place, pt0: br.asm.components[tc].place, ax_m: axis(gm), ax_t: axis(gt) };
            br.asm.mates[mi].ext.as_mut().unwrap().creation = Some(cr);
        }
    }
    super::mate::update_dof(br);
    Ok(())
}

/// Largest distance (mm) between the two axes of a `slide` at its zero pose.
const SLIDE_POS_TOL: f64 = 1e-6;
/// Largest angle (radians) between the two axes of a `slide` at its zero pose.
const SLIDE_ANG_TOL: f64 = 1e-8;

/// How far apart the two axes of slide `m` are now, measured from the faces themselves: (the larger distance from the target's
/// axis line of the mover axis's point and of the point 1 mm along it (mm), the angle between the two lines (radians)). `None`
/// when a face is not cylindrical or conical.
fn slide_axis_gap(b: &Body, m: &MateRec) -> Option<(f64, f64)> {
    let (gm, gt) = (geo(b, &m.moving)?, geo(b, &m.target)?);
    if !gm.is_axis() || !gt.is_axis() {
        return None;
    }
    let (p, d, q, u) = (gm.pt(), gm.dir()?, gt.pt(), gt.dir()?);
    let ang = d.cross(u).len().min(1.0).asin();
    // distance of a point from the line (q, u)
    let off = |x: Vec3| {
        let w = x - q;
        (w - u.scale(w.dot(u))).len()
    };
    Some((off(p).max(off(p + d)), ang))
}

/// Remember a rejected mate and the earlier mates on its components.
pub fn record_conflict(br: &mut Brep, new: &MateRec, tc: usize) -> Vec<String> {
    let touch = [new.mover, tc];
    let with: Vec<String> = br
        .asm
        .mates
        .iter()
        .filter(|o| touch.contains(&o.mover) || o.ext.as_ref().is_some_and(|x| touch.contains(&x.tc)) || br.component_of(&o.target).is_some_and(|c| touch.contains(&c)))
        .map(|o| o.id.clone())
        .collect();
    br.asm.conflicts.push((new.id.clone(), with.clone(), new.ext.is_some()));
    with
}

fn move_comp(br: &mut Brep, k: usize, x: &Xf) {
    super::mate::journal(br, k);
    let range = br.asm.components[k].range.clone();
    x.range(br.body.as_mut().unwrap(), &range);
    let c = &mut br.asm.components[k];
    c.place = x.compose(&c.place);
}

fn is_identity(x: &Xf) -> bool {
    let i = Xf::IDENTITY;
    x.r.iter().zip(i.r.iter()).all(|(a, b)| (a - b).abs() < 1e-11) && x.t.iter().all(|t| t.abs() < 1e-9)
}

/// Post steps of the mates whose mover is `k`; `true` when anything moved.
pub fn apply_posts(br: &mut Brep, k: usize) -> Result<bool, FeatureError> {
    let mut moved = false;
    for mi in 0..br.asm.mates.len() {
        let m = br.asm.mates[mi].clone();
        if m.mover != k || m.ext.is_none() {
            continue;
        }
        moved |= match m.kind {
            K::Gear | K::RackPinion | K::Screw => couple(br, &m)?,
            K::Limits => limit(br, &m)?,
            K::Hinge | K::Slot | K::Slide => drive_post(br, &m)?,
            K::Revolute | K::Slider => {
                let moved = connector_drive(br, &m)?;
                connector_limit(br, &m)? || moved
            }
            _ => false,
        };
    }
    Ok(moved)
}

/// Current drive value of a hinge (rotation in radians) or slot (slide in mm), measured from the creation pose relative to the
/// target component; `None` for other mates (or one without a creation pose).
pub fn drive_value(br: &Brep, m: &MateRec) -> Option<f64> {
    if matches!(m.kind, K::Revolute | K::Slider) {
        return conn_value(&br.asm, m);
    }
    let e = m.ext.as_deref()?;
    let cr = e.creation?;
    let (pm, pt) = (br.asm.components[m.mover].place, br.asm.components[e.tc].place);
    let (dm, dt) = (pm.compose(&inv(&cr.pm0)), pt.compose(&inv(&cr.pt0)));
    match m.kind {
        K::Hinge => Some(dtheta(&inv(&dt).compose(&dm), &Xf::IDENTITY, cr.ax_t.1)),
        // along the guide's axis (as it was at creation, carried with the guide)
        K::Slide => {
            let u = dt.vec(cr.ax_t.1).try_normalize()?;
            Some(u.dot(dm.point(cr.ax_m.0) - dt.point(cr.ax_m.0)))
        }
        K::Slot => {
            let u = dt.vec(cr.ax_m.1.cross(cr.ax_t.1)).try_normalize()?;
            Some(u.dot(dm.point(cr.ax_m.0) - dt.point(cr.ax_m.0)))
        }
        _ => None,
    }
}

/// Current value of a connector `revolute` (radians, signed, target frame x to mover frame x about the target z) or `slider` (mm
/// along the target z), measured from the connector frames themselves.
fn conn_value(asm: &super::mate::Assembly, m: &MateRec) -> Option<f64> {
    let e = m.ext.as_deref()?;
    let ft = target_conn_frame(asm, m, e)?;
    let fm = conn_world_frame(asm, e.conn_m.as_ref()?);
    match m.kind {
        K::Revolute => Some(ft.z.dot(ft.x.cross(fm.x)).atan2(ft.x.dot(fm.x))),
        K::Slider => Some(ft.z.dot(fm.o - ft.o)),
        _ => None,
    }
}

/// Motion drive of a connector `revolute` / `slider`: the mover is placed completely against the target connector wherever that
/// has gone, turned about its z by the drive value (`slider`: slid along it; the zero is the connector frames aligned). So, as
/// with a hinge ([`drive_post`]), a driven or held mover follows a target that is itself driven, at any depth of a chain.
fn connector_drive(br: &mut Brep, m: &MateRec) -> Result<bool, FeatureError> {
    let e = m.ext.as_deref().unwrap();
    let Some(want) = e.drive else { return Ok(false) };
    let (Some(ep_m), Some(mut to)) = (e.conn_m.as_ref(), target_conn_frame(&br.asm, m, e)) else { return Ok(false) };
    let fm = conn_world_frame(&br.asm, ep_m);
    match m.kind {
        K::Revolute => {
            let turn = Mat3::rotation(to.z, want);
            to.x = turn.mul_vec(to.x).normalize();
            to.y = turn.mul_vec(to.y).normalize();
        }
        _ => to.o = to.o + to.z.scale(want),
    }
    // (both made square first: the inverse below is the transpose, which doubles a frame's slight skew at every step)
    let square = |f: &Frame| {
        let z = f.z.normalize();
        let x = (f.x - z.scale(f.x.dot(z))).normalize();
        Xf::from_frame(&Frame { o: f.o, x, y: z.cross(x), z })
    };
    let step = square(&to).compose(&inv(&square(&fm)));
    if is_identity(&step) {
        return Ok(false);
    }
    move_comp(br, m.mover, &step);
    Ok(true)
}

/// Motion drive of a hinge (turn about its axis) or a slot (slide along it): the mover is placed completely, riding on its target
/// wherever the target has gone (the target's displacement since creation) and then turned / slid by the drive value measured from
/// the creation pose. So a driven mover follows its target at any depth of a chain, and its own value is exactly the drive.
fn drive_post(br: &mut Brep, m: &MateRec) -> Result<bool, FeatureError> {
    let e = m.ext.as_deref().unwrap();
    let (Some(want), Some(cr)) = (e.drive, e.creation) else { return Ok(false) };
    let dt = br.asm.components[e.tc].place.compose(&inv(&cr.pt0));
    let local = match m.kind {
        // turn about the target's creation axis
        K::Hinge => axis_rot(cr.ax_t.0, cr.ax_t.1, want),
        // slide along the target's creation axis
        K::Slide => Xf::translation(cr.ax_t.1.scale(want)),
        _ => {
            // slide direction (creation frame): pin axis x wall normal
            let Some(u) = cr.ax_m.1.cross(cr.ax_t.1).try_normalize() else { return Err(gerr("slot: the pin is parallel to the wall")) };
            Xf::translation(u.scale(want))
        }
    };
    let wanted = dt.compose(&local).compose(&cr.pm0);
    let here = br.asm.components[m.mover].place;
    // (placements carry solver noise of about 1e-10, so compare the placements, not a step that is never exactly the identity)
    if wanted.r.iter().zip(&here.r).all(|(a, b)| (a - b).abs() < 1e-8) && wanted.t.iter().zip(&here.t).all(|(a, b)| (a - b).abs() < 1e-7) {
        return Ok(false);
    }
    let step = wanted.compose(&inv(&here));
    move_comp(br, m.mover, &step);
    // take the exact placement: composing `step` onto a placement that carries noise would grow the noise pose after pose
    br.asm.components[m.mover].place = wanted;
    Ok(true)
}

/// Gap (radians for a gear, mm for a rack, the larger of the two for a screw) a coupling may be off by when its follower is held by a
/// drive before it counts as broken. Well above what a drive's own placement tolerates (1e-8 / 1e-7), so a coupling that agrees with
/// a drive up to rounding keeps the path it always had.
pub const PIN_TOL: f64 = 1e-6;

/// Which side holds a coupling's driver still in a motion pose: none (it may turn), or what holds it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum DriverHold {
    Free,
    /// The component is held by a drive of its own (frozen by the motion runner).
    Driven,
    Fixed,
    /// The coupling's own drive angle sets it.
    Coupling,
}

/// What holds the driver side of coupling `m` (gear, rackPinion, screw) in the current motion pose.
pub fn driver_hold(br: &Brep, m: &MateRec) -> DriverHold {
    let Some(e) = m.ext.as_deref() else { return DriverHold::Free };
    if br.asm.components[e.tc].fixed {
        return DriverHold::Fixed;
    }
    if br.asm.frozen.contains(&e.tc) {
        return DriverHold::Driven;
    }
    // a gear or rack's own drive turns the driver to it (a swapped gear's drive turns its mover directly); a screw's drive is a
    // relative turn and leaves the driver free
    if e.angle.is_some() && matches!(m.kind, K::Gear | K::RackPinion) {
        return DriverHold::Coupling;
    }
    DriverHold::Free
}

/// How far coupling `m` is from holding in the current placements: the follower's gap (radians, mm, or for a screw the larger of
/// the rotation-entry and translation gaps) from where the coupling would put it. `None` without a creation pose.
pub fn coupling_gap(br: &Brep, m: &MateRec) -> Option<f64> {
    let e = m.ext.as_deref()?;
    let cr = e.creation?;
    let (drv, fol) = (e.tc, m.mover);
    let (pd, pf) = (br.asm.components[drv].place, br.asm.components[fol].place);
    match m.kind {
        K::Gear => {
            let ds = sgn(cr.ax_t.1.dot(cr.ax_m.1));
            let k = if m.flip { 1.0 } else { -1.0 } * ds / e.ratio;
            let target_f = match (e.angle, e.swapped) {
                (Some(phi), false) => k * phi,
                (Some(phi), true) => phi,
                (None, _) => k * driver_angle(&br.asm.mates, drv, &pd, &cr),
            };
            let mut g = wrap_pi(target_f - dtheta(&pf, &cr.pm0, cr.ax_m.1)).abs();
            if let (Some(phi), false) = (e.angle, e.swapped) {
                g = g.max(wrap_pi(phi - dtheta(&pd, &cr.pt0, cr.ax_t.1)).abs());
            }
            Some(g)
        }
        K::RackPinion => {
            let u = geo_dir(br, &m.moving, e)?;
            let k = if m.flip { -1.0 } else { 1.0 } * e.radius;
            let theta = e.angle.unwrap_or_else(|| driver_angle(&br.asm.mates, drv, &pd, &cr));
            let mut g = (k * theta - dz(&pf, &cr.pm0, cr.ax_m.0, u)).abs();
            if let Some(phi) = e.angle {
                g = g.max(wrap_pi(phi - dtheta(&pd, &cr.pt0, cr.ax_t.1)).abs() * e.radius);
            }
            Some(g)
        }
        K::Screw => {
            let Some(phi) = e.angle else { return Some(0.0) };
            let want = screw_follower(m, e, &cr, &pd, phi);
            Some(xf_gap(&want.compose(&inv(&pf))))
        }
        _ => None,
    }
}

/// Where a driven screw puts its follower, given the driver at `pd`.
fn screw_follower(m: &MateRec, e: &Ext, cr: &Creation, pd: &Xf, phi: f64) -> Xf {
    let sg = if e.swapped { -1.0 } else { 1.0 };
    let lh = if m.flip { -1.0 } else { 1.0 };
    let (o, d) = cr.ax_t;
    let mut s = axis_rot(o, d, sg * phi);
    let z = sg * lh * e.pitch * phi / std::f64::consts::TAU;
    s.t = [s.t[0] + d.x * z, s.t[1] + d.y * z, s.t[2] + d.z * z];
    let dref = pd.compose(&inv(&cr.pt0));
    dref.compose(&s).compose(&cr.pm0)
}

/// Size of a rigid step: the larger of its rotation entries' distance from the identity and its translation.
fn xf_gap(x: &Xf) -> f64 {
    let i = Xf::IDENTITY;
    let r = x.r.iter().zip(i.r.iter()).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
    r.max(x.t.iter().map(|t| t.abs()).fold(0.0, f64::max))
}

/// A gear, rackPinion or screw: the follower (`mover`) is set from the driver (`tc`). In a motion pose whose drive holds the
/// follower (its own hinge or slot is driven, so the runner froze it) and the coupling is off by more than [`PIN_TOL`], the
/// direction turns round: the driver is set from the follower (gear: turned by follower / ratio, rack: turned by travel / radius,
/// screw: placed so the screw motion leads to the follower), when nothing else holds the driver. When something does (its own
/// drive, a fixed component, the coupling's own drive), nothing is moved: the runner refuses the pose naming both drives
/// ([`coupling_gap`]). Outside motion poses nothing is frozen and the coupling always leads from the driver.
fn couple(br: &mut Brep, m: &MateRec) -> Result<bool, FeatureError> {
    let e = m.ext.as_deref().unwrap();
    // (the first solve of a new coupling runs before its creation pose exists)
    let Some(cr) = e.creation else { return Ok(false) };
    let (drv, fol) = (e.tc, m.mover);
    let pd = br.asm.components[drv].place;
    let mut changed = false;
    let fol_held = br.asm.frozen.contains(&fol);
    let drv_free = fol_held && driver_hold(br, m) == DriverHold::Free;
    match m.kind {
        K::Gear => {
            let (ad, af) = (cur_axis(&pd, &cr.pt0, cr.ax_t), cur_axis(&br.asm.components[fol].place, &cr.pm0, cr.ax_m));
            let ds = sgn(cr.ax_t.1.dot(cr.ax_m.1));
            let k = if m.flip { 1.0 } else { -1.0 } * ds / e.ratio;
            let target_f;
            if let Some(phi) = e.angle {
                if !e.swapped {
                    if br.asm.components[drv].fixed {
                        return Err(FeatureError::new(MATE_FIXED));
                    }
                    let cur = dtheta(&pd, &cr.pt0, cr.ax_t.1);
                    let diff = wrap_pi(phi - cur);
                    if diff.abs() > 1e-10 {
                        move_comp(br, drv, &axis_rot(ad.0, ad.1, diff));
                        changed = true;
                    }
                    target_f = k * phi;
                } else {
                    // the natural follower is fixed: the drive turns `a` itself
                    target_f = phi;
                }
            } else {
                target_f = k * driver_angle(&br.asm.mates, drv, &pd, &cr);
            }
            let cur = dtheta(&br.asm.components[fol].place, &cr.pm0, cr.ax_m.1);
            let diff = wrap_pi(target_f - cur);
            if fol_held && diff.abs() > PIN_TOL {
                if drv_free {
                    // turn the driver to the follower's turn / k (the follower's turn counted over whole turns by its hinge)
                    let af = turn_angle(&br.asm.mates, fol, &br.asm.components[fol].place, &cr.pm0, cr.ax_m.1);
                    let dd = wrap_pi(af / k - dtheta(&pd, &cr.pt0, cr.ax_t.1));
                    if dd.abs() > 1e-10 {
                        move_comp(br, drv, &axis_rot(ad.0, ad.1, dd));
                        changed = true;
                    }
                }
                return Ok(changed);
            }
            if diff.abs() > 1e-10 {
                move_comp(br, fol, &axis_rot(af.0, af.1, diff));
                changed = true;
            }
        }
        K::RackPinion => {
            let u = match geo_dir(br, &m.moving, e) {
                Some(u) => u,
                None => return Err(gerr("rackPinion: rack direction")),
            };
            let k = if m.flip { -1.0 } else { 1.0 } * e.radius;
            let ad = cur_axis(&pd, &cr.pt0, cr.ax_t);
            let theta = if let Some(phi) = e.angle {
                if br.asm.components[drv].fixed {
                    return Err(FeatureError::new(MATE_FIXED));
                }
                let cur = dtheta(&pd, &cr.pt0, cr.ax_t.1);
                let diff = wrap_pi(phi - cur);
                if diff.abs() > 1e-10 {
                    move_comp(br, drv, &axis_rot(ad.0, ad.1, diff));
                    changed = true;
                }
                phi
            } else {
                driver_angle(&br.asm.mates, drv, &pd, &cr)
            };
            let want = k * theta;
            let cur = dz(&br.asm.components[fol].place, &cr.pm0, cr.ax_m.0, u);
            let diff = want - cur;
            if fol_held && diff.abs() > PIN_TOL {
                if drv_free {
                    // turn the pinion by the rack's travel / radius
                    let dd = wrap_pi(cur / k - dtheta(&pd, &cr.pt0, cr.ax_t.1));
                    if dd.abs() > 1e-10 {
                        move_comp(br, drv, &axis_rot(ad.0, ad.1, dd));
                        changed = true;
                    }
                }
                return Ok(changed);
            }
            if diff.abs() > 1e-9 {
                move_comp(br, fol, &Xf::translation(u.scale(diff)));
                changed = true;
            }
        }
        K::Screw => {
            if let Some(phi) = e.angle {
                let sg = if e.swapped { -1.0 } else { 1.0 };
                let lh = if m.flip { -1.0 } else { 1.0 };
                let (o, d) = cr.ax_t;
                let mut s = axis_rot(o, d, sg * phi);
                let z = sg * lh * e.pitch * phi / std::f64::consts::TAU;
                s.t = [s.t[0] + d.x * z, s.t[1] + d.y * z, s.t[2] + d.z * z];
                let dref = pd.compose(&inv(&cr.pt0));
                let want = dref.compose(&s).compose(&cr.pm0);
                let delta = want.compose(&inv(&br.asm.components[fol].place));
                if fol_held && xf_gap(&delta) > PIN_TOL {
                    if drv_free {
                        // place the driver so that the screw motion leads to the follower where it is held:
                        // pf = dref s pm0, so dref = pf pm0^-1 s^-1 and the driver goes to dref pt0
                        let new_dref = br.asm.components[fol].place.compose(&inv(&cr.pm0)).compose(&inv(&s));
                        let step = new_dref.compose(&cr.pt0).compose(&inv(&pd));
                        if !is_identity(&step) {
                            move_comp(br, drv, &step);
                            changed = true;
                        }
                    }
                    return Ok(changed);
                }
                if !is_identity(&delta) {
                    move_comp(br, fol, &delta);
                    changed = true;
                }
            }
        }
        _ => {}
    }
    Ok(changed)
}

/// Travel direction of a rack (unit): the cylinder axis, or `dir`.
fn geo_dir(br: &Brep, moving: &str, e: &Ext) -> Option<Vec3> {
    if let Some(d) = e.dir {
        return Some(d);
    }
    // the rack is the follower: its face is `moving`
    let g = geo(br.body.as_ref()?, moving)?;
    g.dir().filter(|_| g.is_axis())
}

pub(super) fn measure(b: &Body, m: &MateRec, e: &Ext) -> Option<(f64, Vec3, Vec3, Vec3)> {
    let gm = geo(b, &m.moving)?;
    let gt = geo(b, &m.target)?;
    if e.of_angle {
        let (a, t) = (gm.dir()?, gt.dir()?);
        let ang = a.dot(t).clamp(-1.0, 1.0).acos();
        Some((ang, a, t, gm.pt()))
    } else {
        let (G::Plane { o: p, .. }, G::Plane { o: q, n }) = (gm, gt) else { return None };
        Some((n.dot(p - q), n, n, p))
    }
}

/// A face of an angle limit counts as measuring the swing about a joint only when its direction is this close to perpendicular to
/// the joint axis (dot product).
const SWING_PERP_TOL: f64 = 1e-4;
/// Faces within this angle (radians) of parallel or opposed have no side: a signed limit reads them as exactly 0 or 180, and the
/// pose a limit was made in chooses no side. Far above the noise of a solved pose.
const SWING_DEAD: f64 = 1e-5;

/// The axis an angle `limits` mate is signed about: that of the first hinge or revolute joining its two components, oriented so
/// that the signed angle from the target face's direction to the moving face's is positive. `None` (the angle is unsigned, 0 to
/// 180) without such a joint, or when a face direction is not across its axis.
///
/// The rule for the positive side: it is the way the joint's value grows (it comes out the same whichever of the two parts the
/// limit's `a` is on). A hinge moves the part of its `a` (of its `b` when that one is fixed) and grows right-handed about the axis
/// direction of its other face; a revolute grows about its target connector's z. So which part is fixed and which way those
/// directions run decide the side, and the faces picked decide the number read; a range meant for the other side is written with
/// negative bounds (`-110..0`).
///
/// One exception keeps older documents, whose angle was unsigned, where they were: when the pose the limit was made in, brought
/// into the range as an unsigned angle, lies outside the signed range but its mirror image lies inside, the other side counts as
/// positive. A range with a negative `max` is never mirrored: it names its side.
pub(super) fn swing_axis(asm: &super::mate::Assembly, b: &Body, m: &MateRec, e: &Ext) -> Option<Vec3> {
    let (j, way) = asm.mates.iter().find_map(|j| {
        if !matches!(j.kind, K::Hinge | K::Revolute) {
            return None;
        }
        let jt = j.ext.as_deref()?.tc;
        match (j.mover, jt) {
            (mv, t) if mv == m.mover && t == e.tc => Some((j, 1.0)),
            (mv, t) if mv == e.tc && t == m.mover => Some((j, -1.0)),
            _ => None,
        }
    })?;
    let je = j.ext.as_deref()?;
    let u = match j.kind {
        K::Hinge => {
            let cr = je.creation?;
            cur_axis(&asm.components[je.tc].place, &cr.pt0, cr.ax_t).1
        }
        _ => target_conn_frame(asm, j, je)?.z,
    }
    .scale(way);
    let (a, t) = (geo(b, &m.moving)?.dir()?, geo(b, &m.target)?.dir()?);
    if a.dot(u).abs() > SWING_PERP_TOL || t.dot(u).abs() > SWING_PERP_TOL {
        return None;
    }
    let Some(cr) = e.creation else { return Some(u) };
    // the angle the faces were at when the limit was made, about this axis
    let then = cr.pt0.vec(inv(&asm.components[e.tc].place).vec(u));
    let side = then.dot(cr.ax_t.1.cross(cr.ax_m.1));
    if side.abs() < SWING_DEAD {
        return Some(u);
    }
    let at = side.atan2(cr.ax_t.1.dot(cr.ax_m.1));
    // where the unsigned reading put that pose
    let size = match (e.min.map(f64::to_radians), e.max.map(f64::to_radians)) {
        (Some(l), _) if at.abs() < l => l,
        (_, Some(h)) if at.abs() > h => h,
        _ => at.abs(),
    };
    let old = size.copysign(at);
    let (lo, hi) = angle_window(e);
    let within = |x: f64| {
        let x = in_window(x, lo, hi);
        x >= lo - 1e-6 && x <= hi + 1e-6
    };
    let mirror = !e.max.is_some_and(|h| h < 0.0) && !within(old) && within(-old);
    Some(if mirror { u.scale(-1.0) } else { u })
}

/// The bounds (radians) of a signed angle limit. A missing `min` is 0 (with a negative `max`, the half turn); a missing `max` is
/// the half turn.
pub(super) fn angle_window(e: &Ext) -> (f64, f64) {
    use std::f64::consts::PI;
    let (lo, hi) = (e.min.map(f64::to_radians), e.max.map(f64::to_radians));
    let l = lo.unwrap_or_else(|| if hi.is_some_and(|h| h < 0.0) { -PI } else { 0.0 });
    let h = hi.unwrap_or_else(|| l.max(PI));
    (l, h)
}

/// `v` (radians, in (-180, 180] degrees) as `lo..hi` reads it: turned by a whole turn when that puts it inside the range (a range
/// may pass the half turn). Outside either way it stays as it is, so that it is clamped from its own side; only for a range that
/// reaches past +-180 is it read as whichever turn is nearer a bound (0..270 at 280 is past the 270, not below the 0).
pub(super) fn in_window(v: f64, lo: f64, hi: f64) -> f64 {
    use std::f64::consts::{PI, TAU};
    let inside = |x: f64| x >= lo - 1e-6 && x <= hi + 1e-6;
    if inside(v) {
        return v;
    }
    let turned = v + TAU * ((lo - 1e-6 - v) / TAU).ceil();
    if inside(turned) {
        return turned;
    }
    if lo >= -PI - 1e-9 && hi <= PI + 1e-9 {
        return v;
    }
    // how far past a bound a reading is; a tie keeps `v`
    let past = |x: f64| (lo - x).max(x - hi);
    [v + TAU, v - TAU].into_iter().fold(v, |best, x| if past(x) < past(best) - 1e-6 { x } else { best })
}

/// The signed angle, in (-180, 180] degrees as radians, for the unsigned angle `ang` between the directions `a` and `t` about
/// `axis`; exactly 0 or 180 within [`SWING_DEAD`] of them.
pub(super) fn swing_signed(axis: Vec3, a: Vec3, t: Vec3, ang: f64) -> f64 {
    let side = axis.dot(t.cross(a));
    if side.abs() < SWING_DEAD {
        if ang < std::f64::consts::FRAC_PI_2 {
            0.0
        } else {
            std::f64::consts::PI
        }
    } else {
        ang.copysign(side)
    }
}

fn limit(br: &mut Brep, m: &MateRec) -> Result<bool, FeatureError> {
    if br.asm.skip_limits {
        return Ok(false);
    }
    let e = m.ext.as_deref().unwrap();
    let b = br.body.as_ref().unwrap();
    let Some((v, a, t, pivot)) = measure(b, m, e) else { return Err(FeatureError::new(MATE_GEOMETRY)) };
    if let Some(u) = e.of_angle.then(|| swing_axis(&br.asm, b, m, e)).flatten() {
        let (lo, hi) = angle_window(e);
        let v = in_window(swing_signed(u, a, t, v), lo, hi);
        let want = if v < lo - 1e-9 {
            lo
        } else if v > hi + 1e-9 {
            hi
        } else {
            return Ok(false);
        };
        move_comp(br, m.mover, &axis_rot(pivot, u, want - v));
        return Ok(true);
    }
    let (lo, hi) = if e.of_angle { (e.min.map(f64::to_radians), e.max.map(f64::to_radians)) } else { (e.min, e.max) };
    let want = match (lo, hi) {
        (Some(l), _) if v < l - 1e-9 => l,
        (_, Some(h)) if v > h + 1e-9 => h,
        _ => return Ok(false),
    };
    let x = if e.of_angle {
        // rotating `a` about a × t by α closes the angle by α
        let mut k = a.cross(t);
        if k.len() < 1e-9 {
            k = a.any_perp();
        }
        axis_rot(pivot, k.normalize(), v - want)
    } else {
        Xf::translation(t.scale(want - v))
    };
    move_comp(br, m.mover, &x);
    Ok(true)
}

/// Optional `min`/`max` limit clamping for `revolute` (degrees about Z) and `slider` (mm along Z).
fn connector_limit(br: &mut Brep, m: &MateRec) -> Result<bool, FeatureError> {
    if br.asm.skip_limits {
        return Ok(false);
    }
    let e = m.ext.as_deref().unwrap();
    if e.min.is_none() && e.max.is_none() {
        return Ok(false);
    }
    let Some(ep_m) = e.conn_m.as_ref() else { return Ok(false) };
    let Some(ft) = target_conn_frame(&br.asm, m, e) else { return Ok(false) };
    let fm = conn_world_frame(&br.asm, ep_m);
    match m.kind {
        K::Revolute => {
            let theta = ft.z.dot(ft.x.cross(fm.x)).atan2(ft.x.dot(fm.x));
            let lo = e.min.map(f64::to_radians);
            let hi = e.max.map(f64::to_radians);
            let want = match (lo, hi) {
                (Some(l), _) if theta < l - 1e-9 => l,
                (_, Some(h)) if theta > h + 1e-9 => h,
                _ => return Ok(false),
            };
            move_comp(br, m.mover, &axis_rot(ft.o, ft.z, want - theta));
            Ok(true)
        }
        K::Slider => {
            let z = ft.z.dot(fm.o - ft.o);
            let want = match (e.min, e.max) {
                (Some(l), _) if z < l - 1e-9 => l,
                (_, Some(h)) if z > h + 1e-9 => h,
                _ => return Ok(false),
            };
            move_comp(br, m.mover, &Xf::translation(ft.z.scale(want - z)));
            Ok(true)
        }
        _ => Ok(false),
    }
}

// -------------------------------------------------------------- report

/// Per-mate residual template at the current pose.
enum Tm {
    Recs(Vec<Rec>, bool),
    Mirror(Vec<Rec>, Xf),
    Couple,
    /// Records plus a coupling (screw).
    Both(Vec<Rec>),
    Limit(Option<f64>, Option<f64>),
}

fn twist(c: Vec3, col: usize, h: f64, l: f64) -> Xf {
    if col < 3 {
        let mut ax = [0.0; 3];
        ax[col] = 1.0;
        axis_rot(c, Vec3::from_array(ax), h / l)
    } else {
        let mut t = [0.0; 3];
        t[col - 3] = h;
        Xf { t, ..Xf::IDENTITY }
    }
}

fn map_rec(r: &Rec, fm: &Xf, ft: &Xf, mirror: Option<&Xf>, keep_n: bool) -> Rec {
    // the mirror conjugates the target motion: M ∘ ft ∘ M
    let ftt = match mirror {
        Some(mi) => mi.compose(ft).compose(mi),
        None => *ft,
    };
    let (mp, mv) = (|p: Vec3| fm.point(p), |v: Vec3| fm.vec(v));
    let (tp, tv) = (|p: Vec3| ftt.point(p), |v: Vec3| ftt.vec(v));
    match *r {
        Rec::Dir { a, b, s } => Rec::Dir { a: mv(a), b: tv(b), s },
        Rec::PtPlane { p, q, n, d } => Rec::PtPlane { p: mp(p), q: tp(q), n: if keep_n { n } else { tv(n) }, d },
        Rec::PtLine { p, q, u } => Rec::PtLine { p: mp(p), q: tp(q), u: tv(u) },
        Rec::DirDot { a, b, c } => Rec::DirDot { a: mv(a), b: tv(b), c },
        Rec::PtDist { p, q, d } => Rec::PtDist { p: mp(p), q: tp(q), d },
        Rec::LineDist { p, q, u, d } => Rec::LineDist { p: mp(p), q: tp(q), u: tv(u), d },
        Rec::PlanePt { p, n, q, d } => Rec::PlanePt { p: mp(p), n: mv(n), q: tp(q), d },
    }
}

fn eval_recs(recs: &[Rec], l: f64) -> Vec<f64> {
    let mut out = vec![];
    for r in recs {
        let mut rs: Vec<Row> = vec![];
        rows(r, &Xf::IDENTITY.r, Vec3::ZERO, Vec3::ZERO, &mut rs);
        let ang = matches!(r, Rec::Dir { .. } | Rec::DirDot { .. });
        out.extend(rs.iter().map(|x| if ang { x.r * l } else { x.r }));
    }
    out
}

fn residual(asm: &super::mate::Assembly, b: &Body, m: &MateRec, tm: &Tm, dm: &Xf, dt: &Xf, l: f64) -> Vec<f64> {
    match tm {
        Tm::Recs(recs, keep_n) => eval_recs(&recs.iter().map(|r| map_rec(r, dm, dt, None, *keep_n)).collect::<Vec<_>>(), l),
        Tm::Mirror(recs, mi) => eval_recs(&recs.iter().map(|r| map_rec(r, dm, dt, Some(mi), false)).collect::<Vec<_>>(), l),
        Tm::Both(recs) => {
            let mut v = eval_recs(&recs.iter().map(|r| map_rec(r, dm, dt, None, false)).collect::<Vec<_>>(), l);
            v.extend(residual(asm, b, m, &Tm::Couple, dm, dt, l));
            v
        }
        Tm::Couple => {
            let e = m.ext.as_deref().unwrap();
            let cr = e.creation.unwrap();
            let (drv, fol) = (e.tc, m.mover);
            let pd = dt.compose(&asm.components[drv].place);
            let pf = dm.compose(&asm.components[fol].place);
            let mut out = vec![];
            match m.kind {
                K::Gear => {
                    let ds = sgn(cr.ax_t.1.dot(cr.ax_m.1));
                    let k = if m.flip { 1.0 } else { -1.0 } * ds / e.ratio;
                    out.push(wrap_pi(dtheta(&pf, &cr.pm0, cr.ax_m.1) - k * driver_angle(&asm.mates, drv, &pd, &cr)) * l);
                    if let (Some(phi), false) = (e.angle, e.swapped) {
                        out.push(wrap_pi(dtheta(&pd, &cr.pt0, cr.ax_t.1) - phi) * l);
                    }
                }
                K::RackPinion => {
                    let u = geo_dir_body(b, &m.moving, e).unwrap_or(Vec3::new(1.0, 0.0, 0.0));
                    let k = if m.flip { -1.0 } else { 1.0 } * e.radius;
                    out.push(dz(&pf, &cr.pm0, cr.ax_m.0, u) - k * driver_angle(&asm.mates, drv, &pd, &cr));
                    if let Some(phi) = e.angle {
                        out.push(wrap_pi(dtheta(&pd, &cr.pt0, cr.ax_t.1) - phi) * l);
                    }
                }
                K::Screw => {
                    let lh = if m.flip { -1.0 } else { 1.0 };
                    let d = cr.ax_t.1;
                    let rel_z = dz(&pf, &cr.pm0, cr.ax_m.0, d) - dz(&pd, &cr.pt0, cr.ax_t.0, d);
                    let rel_t = wrap_pi(dtheta(&pf, &cr.pm0, d) - dtheta(&pd, &cr.pt0, d));
                    out.push(rel_z - lh * e.pitch * rel_t / std::f64::consts::TAU);
                    if let Some(phi) = e.angle {
                        let sg = if e.swapped { -1.0 } else { 1.0 };
                        out.push(wrap_pi(rel_t - sg * phi) * l);
                    }
                }
                _ => {}
            }
            out
        }
        Tm::Limit(lo, hi) => {
            let e = m.ext.as_deref().unwrap();
            // the measured value under the motion: transform the face data
            let (Some(gm), Some(gt)) = (geo(b, &m.moving), geo(b, &m.target)) else { return vec![] };
            let v = if e.of_angle {
                let (a0, t0) = (gm.dir().unwrap(), gt.dir().unwrap());
                let (a, t) = (dm.vec(a0), dt.vec(t0));
                let ang = a.dot(t).clamp(-1.0, 1.0).acos();
                match swing_axis(asm, b, m, e) {
                    // the side and the turn are those of the pose itself; the trial motion only changes the angle
                    Some(u) => {
                        let here = a0.dot(t0).clamp(-1.0, 1.0).acos();
                        let signed = swing_signed(u, a0, t0, here);
                        let (l, h) = angle_window(e);
                        let sign = if signed < 0.0 { -1.0 } else { 1.0 };
                        in_window(signed, l, h) + sign * (ang - here)
                    }
                    None => ang,
                }
            } else {
                let (G::Plane { o: p, .. }, G::Plane { o: q, n }) = (gm, gt) else { return vec![] };
                dt.vec(n).dot(dm.point(p) - dt.point(q))
            };
            let mut out = vec![];
            if let Some(l0) = lo {
                if v <= l0 + 1e-7 {
                    out.push((v - l0) * if e.of_angle { l } else { 1.0 });
                }
            }
            if let Some(h0) = hi {
                if v >= h0 - 1e-7 {
                    out.push((v - h0) * if e.of_angle { l } else { 1.0 });
                }
            }
            out
        }
    }
}

pub(super) fn geo_dir_body(b: &Body, moving: &str, e: &Ext) -> Option<Vec3> {
    if let Some(d) = e.dir {
        return Some(d);
    }
    let g = geo(b, moving)?;
    g.dir().filter(|_| g.is_axis())
}

/// Symmetric eigen decomposition (cyclic Jacobi): eigenvalues and the
/// eigenvectors as columns of the returned matrix.
pub(super) fn jacobi(a: &mut Vec<Vec<f64>>) -> (Vec<f64>, Vec<Vec<f64>>) {
    let n = a.len();
    let mut v = vec![vec![0.0; n]; n];
    for i in 0..n {
        v[i][i] = 1.0;
    }
    for _ in 0..60 {
        let mut off = 0.0;
        for i in 0..n {
            for j in i + 1..n {
                off += a[i][j] * a[i][j];
            }
        }
        if off < 1e-26 {
            break;
        }
        for p in 0..n {
            for q in p + 1..n {
                if a[p][q].abs() < 1e-300 {
                    continue;
                }
                let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
                let t = sgn(theta) / (theta.abs() + (theta * theta + 1.0).sqrt());
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for k in 0..n {
                    let (akp, akq) = (a[k][p], a[k][q]);
                    a[k][p] = c * akp - s * akq;
                    a[k][q] = s * akp + c * akq;
                }
                for k in 0..n {
                    let (apk, aqk) = (a[p][k], a[q][k]);
                    a[p][k] = c * apk - s * aqk;
                    a[q][k] = s * apk + c * aqk;
                }
                for k in 0..n {
                    let (vkp, vkq) = (v[k][p], v[k][q]);
                    v[k][p] = c * vkp - s * vkq;
                    v[k][q] = s * vkp + c * vkq;
                }
            }
        }
    }
    ((0..n).map(|i| a[i][i]).collect(), v)
}

fn gram(j: &[Vec<f64>], n: usize) -> Vec<Vec<f64>> {
    let mut a = vec![vec![0.0; n]; n];
    for r in j {
        for i in 0..n {
            if r[i] == 0.0 {
                continue;
            }
            for k in 0..n {
                a[i][k] += r[i] * r[k];
            }
        }
    }
    a
}

fn rank_of(a: &[Vec<f64>]) -> usize {
    let mut m = a.to_vec();
    let (ev, _) = jacobi(&mut m);
    let mx = ev.iter().cloned().fold(0.0f64, f64::max);
    ev.iter().filter(|&&x| x > 1e-12 * mx.max(1e-6)).count()
}

/// The `assembly` report, plus the joint DOF written into `components[]`
/// when the assembly has extended mates. `force`: report even without them.
pub fn finalize(br: &mut Brep, force: bool) -> Option<Json> {
    let has_ext = br.asm.mates.iter().any(|m| m.ext.is_some()) || br.asm.conflicts.iter().any(|c| c.2);
    if !has_ext && !force {
        return None;
    }
    let body = br.body.as_ref()?;
    let asm = &br.asm;
    let n = asm.components.len();
    if n == 0 {
        return None;
    }
    // scene length for the rotation columns
    let mut lscale = 1.0f64;
    let mut centre = vec![Vec3::ZERO; n];
    for k in 0..n {
        let (c, s) = comp_scale(asm, body, k);
        centre[k] = c;
        lscale = lscale.max(s);
    }
    let col_of: Vec<Option<usize>> = {
        let mut next = 0;
        asm.components
            .iter()
            .map(|c| {
                if c.fixed {
                    None
                } else {
                    next += 1;
                    Some(next - 1)
                }
            })
            .collect()
    };
    let free = col_of.iter().flatten().count();
    let ncols = free * 6;
    // templates
    let mut tms: Vec<Option<Tm>> = vec![];
    for m in &asm.mates {
        let recs = if m.ext.is_some() { recs_ext(asm, body, m) } else { super::mate::mate_recs(body, m) };
        let tm = match (m.kind, recs) {
            (K::Gear | K::RackPinion | K::Screw, Ok(r)) => {
                // screw keeps its concentric records
                Some(if r.is_empty() { Tm::Couple } else { Tm::Both(r) })
            }
            (K::Limits, Ok(_)) => {
                let e = m.ext.as_deref().unwrap();
                Some(Tm::Limit(e.min.map(|v| if e.of_angle { v.to_radians() } else { v }), e.max.map(|v| if e.of_angle { v.to_radians() } else { v })))
            }
            (K::Symmetric, Ok(r)) => {
                let e = m.ext.as_deref().unwrap();
                match e.c.as_deref().and_then(|c| geo(body, c)) {
                    Some(G::Plane { o, n }) => Some(Tm::Mirror(r, reflect_xf(o, n))),
                    _ => None,
                }
            }
            (K::Lock, Ok(r)) => Some(Tm::Recs(r, true)),
            (_, Ok(r)) => Some(Tm::Recs(r, false)),
            _ => None,
        };
        tms.push(tm);
    }
    // numeric Jacobian, row blocks in mate order
    let mut jrows: Vec<Vec<f64>> = vec![];
    let mut blocks: Vec<(usize, usize)> = vec![];
    let h = 1e-6;
    for (mi, m) in asm.mates.iter().enumerate() {
        let start = jrows.len();
        let Some(tm) = &tms[mi] else {
            blocks.push((start, start));
            continue;
        };
        let tc = match &m.ext {
            Some(e) => e.tc,
            None => target_comp(br, m).unwrap_or(usize::MAX),
        };
        let id = Xf::IDENTITY;
        let base = residual(asm, body, m, tm, &id, &id, lscale);
        let mut cols: Vec<Vec<f64>> = vec![vec![0.0; base.len()]; ncols];
        for (who, is_m) in [(m.mover, true), (tc, false)] {
            let Some(Some(ci)) = col_of.get(who).copied() else { continue };
            for k in 0..6 {
                let (xp, xm) = (twist(centre[who], k, h, lscale), twist(centre[who], k, -h, lscale));
                let (rp, rm) = if is_m {
                    (residual(asm, body, m, tm, &xp, &id, lscale), residual(asm, body, m, tm, &xm, &id, lscale))
                } else {
                    (residual(asm, body, m, tm, &id, &xp, lscale), residual(asm, body, m, tm, &id, &xm, lscale))
                };
                if rp.len() != base.len() || rm.len() != base.len() {
                    continue;
                }
                for r in 0..base.len() {
                    cols[ci * 6 + k][r] += (rp[r] - rm[r]) / (2.0 * h);
                }
            }
        }
        for r in 0..base.len() {
            jrows.push((0..ncols).map(|c| cols[c][r]).collect());
        }
        blocks.push((start, jrows.len()));
    }
    let truncated = ncols > 180;
    let mut comp_rep: Vec<(usize, usize, usize)> = vec![(0, 0, 0); n]; // dof, trans, rot
    let (mut tot_t, mut tot_r, mut tot_d) = (0usize, 0usize, 0usize);
    let mut redundant: Vec<String> = vec![];
    if !truncated {
        let a = gram(&jrows, ncols);
        let mut am = a.clone();
        let (ev, vec_) = jacobi(&mut am);
        let mx = ev.iter().cloned().fold(0.0f64, f64::max);
        let null: Vec<usize> = (0..ncols).filter(|&i| ev[i] <= 1e-12 * mx.max(1e-6)).collect();
        // rotation part of each null vector, per component
        let sub_rank = |cols: &[usize], vs: &[usize]| -> usize {
            // rank of the (cols × vs) block of the null basis
            if vs.is_empty() || cols.is_empty() {
                return 0;
            }
            let mut g = vec![vec![0.0; vs.len()]; vs.len()];
            for &c in cols {
                for (i, &vi) in vs.iter().enumerate() {
                    for (j, &vj) in vs.iter().enumerate() {
                        g[i][j] += vec_[c][vi] * vec_[c][vj];
                    }
                }
            }
            rank_of(&g)
        };
        for k in 0..n {
            if let Some(ci) = col_of[k] {
                let all: Vec<usize> = (ci * 6..ci * 6 + 6).collect();
                let rotc: Vec<usize> = (ci * 6..ci * 6 + 3).collect();
                let d = sub_rank(&all, &null);
                let r = sub_rank(&rotc, &null).min(d);
                comp_rep[k] = (d, d - r, r);
            }
        }
        tot_d = null.len();
        let allrot: Vec<usize> = (0..free).flat_map(|c| c * 6..c * 6 + 3).collect();
        tot_r = sub_rank(&allrot, &null).min(tot_d);
        tot_t = tot_d - tot_r;
        // redundancy: rank gained by each mate vs its own rank
        if ncols <= 72 {
            let mut acc = vec![vec![0.0; ncols]; ncols];
            let mut prev = 0usize;
            for (mi, m) in asm.mates.iter().enumerate() {
                let (s, e) = blocks[mi];
                if s == e {
                    continue;
                }
                let g = gram(&jrows[s..e], ncols);
                let alone = rank_of(&g);
                for i in 0..ncols {
                    for k in 0..ncols {
                        acc[i][k] += g[i][k];
                    }
                }
                let now = rank_of(&acc);
                if now - prev < alone {
                    redundant.push(m.id.clone());
                }
                prev = now;
            }
        }
    }
    // joint DOF into components[] (extended assemblies only)
    if has_ext && !truncated {
        for (k, c) in br.asm.components.iter_mut().enumerate() {
            c.dof = if c.fixed { 0 } else { comp_rep[k].0 as u32 };
        }
    }
    let asm = &br.asm;
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| asm.components[a].id.cmp(&asm.components[b].id));
    let comps: Vec<Json> = order
        .into_iter()
        .map(|k| {
            let c = &asm.components[k];
            let (d, t, r) = comp_rep[k];
            Obj::new()
                .put("id", c.id.as_str())
                .put("fixed", Json::Bool(c.fixed))
                .put("dof", if truncated { c.dof as f64 } else { d as f64 })
                .put("translational", t as f64)
                .put("rotational", r as f64)
                .build()
        })
        .collect();
    let conflicts: Vec<Json> = asm
        .conflicts
        .iter()
        .map(|(id, with, _)| Obj::new().put("mate", id.as_str()).put("with", Json::Arr(with.iter().map(|s| Json::Str(s.clone())).collect())).build())
        .collect();
    let over = !redundant.is_empty() || !asm.conflicts.is_empty();
    let mut o = Obj::new()
        .put("dof", Obj::new().put("total", tot_d as f64).put("translational", tot_t as f64).put("rotational", tot_r as f64).build())
        .put("components", Json::Arr(comps))
        .put("overConstrained", Json::Bool(over))
        .put("redundant", Json::Arr(redundant.into_iter().map(Json::Str).collect()))
        .put("conflicts", Json::Arr(conflicts));
    if truncated {
        o = o.put("truncated", Json::Bool(true));
    }
    Some(o.build())
}

/// Component of the target face of an oracle-kind mate.
fn target_comp(br: &Brep, m: &MateRec) -> Option<usize> {
    br.component_of(&m.target)
}

// ------------------------------------------------------------ motion helpers

/// Put every component back at `places` (rigid moves of their entities).
pub fn restore_places(br: &mut Brep, places: &[Xf]) {
    for (k, p) in places.iter().enumerate().take(br.asm.components.len()) {
        let d = p.compose(&inv(&br.asm.components[k].place));
        if !is_identity(&d) {
            move_comp(br, k, &d);
        }
    }
}

/// A `limits` mate whose bound the current pose is beyond.
#[derive(Debug, Clone)]
pub struct LimitHit {
    pub mate: String,
    /// `"min"` or `"max"`.
    pub bound: &'static str,
    /// The bound, in degrees for an angle limit, else mm.
    pub value: f64,
    pub of_angle: bool,
}

fn table_err(id: &str, why: &str) -> FeatureError {
    FeatureError::new(super::mate::COUPLE_TABLE_INVALID).with("detail", Json::Str(format!("couple {id}: {why}")))
}

/// `couple`: a relation between two existing drivers, `{leader, follower, ratio, offset}` or `{leader, follower, table, period?}`.
/// It places nothing itself; motion studies (`solvePoses`, `sweepDriver`) set the follower to `ratio` x leader + `offset` (or the
/// table's curve at the leader, [`super::couple_table`]) whenever the leader is driven. A couple also works the other way: a
/// driven follower sets the leader, `(follower - offset) / ratio` or through the inverse of the curve where it has one (see
/// `motion::Runner::solve`).
pub fn exec_couple(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let name = |key: &str| f.raw.get(key).and_then(Json::as_str).map(str::to_string);
    let (Some(leader), Some(follower)) = (name("leader"), name("follower")) else {
        return Err(FeatureError::new(regen::codes::MISSING_REFERENCE).with("detail", Json::Str("couple: give leader and follower (mate ids)".into())));
    };
    for id in [&leader, &follower] {
        let Some(m) = br.asm.mates.iter().find(|m| m.id == *id) else {
            return Err(FeatureError::new(regen::codes::MISSING_REFERENCE).with("detail", Json::Str(format!("couple: no mate {id}"))));
        };
        if super::motion::driver_kind(m.kind).is_none() {
            return Err(gerr(&format!("couple: mate {id} is not a driver")));
        }
    }
    if leader == follower {
        return Err(gerr("couple: a mate cannot follow itself"));
    }
    let table = match f.raw.get("table") {
        None => {
            if f.raw.get("period").is_some() {
                return Err(table_err(&f.id, "a period needs a table"));
            }
            None
        }
        Some(t) => {
            if f.raw.get("ratio").is_some() || f.raw.get("offset").is_some() {
                return Err(table_err(&f.id, "give either a table or ratio and offset, not both"));
            }
            let Some(rows) = t.as_arr() else { return Err(table_err(&f.id, "the table must be a list of [leader, follower] rows")) };
            let mut v = Vec::with_capacity(rows.len());
            for (i, r) in rows.iter().enumerate() {
                let pair = r.as_arr().filter(|p| p.len() == 2).and_then(|p| Some((p[0].as_f64()?, p[1].as_f64()?)));
                let Some(pair) = pair else { return Err(table_err(&f.id, &format!("row {i} is not two finite numbers"))) };
                v.push(pair);
            }
            let period = if f.raw.get("period").is_some() { Some(state.num(f, "period", 0.0)?) } else { None };
            Some(super::couple_table::CoupleTable::new(&v, period).map_err(|why| table_err(&f.id, &why))?)
        }
    };
    let ratio = state.num(f, "ratio", 1.0)?;
    let offset = state.num(f, "offset", 0.0)?;
    if !ratio.is_finite() || !offset.is_finite() {
        return Err(FeatureError::new(regen::codes::INVALID_VALUE));
    }
    if br.asm.couples.iter().any(|c| c.follower == follower) {
        return Err(gerr(&format!("couple: {follower} already follows another mate")));
    }
    // a cycle: walking from the leader up through the mates it follows reaches the follower
    let mut at = leader.clone();
    for _ in 0..=br.asm.couples.len() {
        if at == follower {
            return Err(gerr("couple: leader and follower form a cycle"));
        }
        match br.asm.couples.iter().find(|c| c.follower == at) {
            Some(c) => at = c.leader.clone(),
            None => break,
        }
    }
    br.asm.couples.push(super::mate::CoupleRec { id: f.id.clone(), leader, follower, ratio, offset, table });
    Ok(())
}

/// Range of a driver's value, in the driver's own unit (degrees for a hinge, mm for a slot or a driven distance); `None` when the
/// mate has no range.
pub fn drive_range(m: &MateRec) -> Option<(Option<f64>, Option<f64>)> {
    let r = match m.kind {
        K::Hinge | K::Slot | K::Slide | K::Revolute | K::Slider => m.ext.as_deref().map(|e| (e.min, e.max))?,
        K::Distance => m.range,
        _ => return None,
    };
    (r.0.is_some() || r.1.is_some()).then_some(r)
}

/// The bound a drive value is beyond, as a [`LimitHit`] (tolerance 1e-6 in the driver's unit).
pub fn range_hit(m: &MateRec, v: f64) -> Option<LimitHit> {
    let (lo, hi) = drive_range(m)?;
    let of_angle = matches!(m.kind, K::Hinge | K::Revolute);
    match (lo, hi) {
        (Some(l), _) if v < l - 1e-6 => Some(LimitHit { mate: m.id.clone(), bound: "min", value: l, of_angle }),
        (_, Some(h)) if v > h + 1e-6 => Some(LimitHit { mate: m.id.clone(), bound: "max", value: h, of_angle }),
        _ => None,
    }
}

/// A rack and pinion driven from the slide side: `slide` is a slot or distance mate whose mover is the rack of a `rackPinion`,
/// asked to take the value `v` (mm). Returns the hinge that drives the pinion and the angle (degrees) it must take so that the
/// pinion, the rack and the slide agree (the rack then moves by what the slide asks, from where it is now). `None` when `slide`
/// is not a slide of a rack, or the pinion has no hinge of its own.
pub fn pinion_drive_for_slide(br: &Brep, slide: usize, v: f64) -> Option<(usize, f64)> {
    let sm = br.asm.mates.get(slide)?;
    let b = br.body.as_ref()?;
    let rp = br.asm.mates.iter().find(|m| m.kind == K::RackPinion && m.mover == sm.mover && m.ext.as_deref().is_some_and(|e| !e.swapped && e.angle.is_none()))?;
    let e = rp.ext.as_deref()?;
    let cr = e.creation?;
    let u = geo_dir(br, &rp.moving, e)?;
    let delta = match sm.kind {
        K::Slot => {
            let se = sm.ext.as_deref()?;
            let sc = se.creation?;
            let (pt, pt0) = (br.asm.components[se.tc].place, sc.pt0);
            let us = pt.compose(&inv(&pt0)).vec(sc.ax_m.1.cross(sc.ax_t.1)).try_normalize()?;
            let s = us.dot(u);
            if s.abs() < 1e-9 {
                return None;
            }
            (v - drive_value(br, sm)?) / s
        }
        K::Distance => {
            let (_, n, _, _) = measure(b, sm, &Ext { of_angle: false, ..Ext::default() })?;
            let (G::Plane { o: p, .. }, G::Plane { o: q, .. }) = (geo(b, &sm.moving)?, geo(b, &sm.target)?) else { return None };
            let c = n.dot(u);
            if c.abs() < 1e-9 {
                return None;
            }
            (v - n.dot(p - q)) / c
        }
        _ => return None,
    };
    let k = if rp.flip { -1.0 } else { 1.0 } * e.radius;
    let dz_now = dz(&br.asm.components[rp.mover].place, &cr.pm0, cr.ax_m.0, u);
    let theta = (dz_now + delta) / k;
    let h = br.asm.mates.iter().position(|h| {
        h.kind == K::Hinge && h.mover == rp.ext.as_deref().map_or(usize::MAX, |e| e.tc) && h.ext.as_deref().is_some_and(|he| he.creation.is_some_and(|hc| hc.ax_t.1.dot(cr.ax_t.1).abs() > 0.99))
    })?;
    let hc = br.asm.mates[h].ext.as_deref()?.creation?;
    // the hinge turns its component by `drive`; the coupling reads the turn `theta` (relative to the rackPinion's creation pose),
    // which differs from the hinge's by what the pinion had turned when the two were created, so measure that now
    let now = driver_angle(&br.asm.mates, rp.ext.as_deref()?.tc, &br.asm.components[rp.ext.as_deref()?.tc].place, &cr);
    let hnow = match br.asm.mates[h].ext.as_deref()?.drive {
        Some(d) => d,
        None => drive_value(br, &br.asm.mates[h])?,
    };
    let s = sgn(hc.ax_t.1.dot(cr.ax_t.1));
    let off = now - s * hnow;
    Some((h, (s * (theta - off)).to_degrees()))
}

/// The first `limits` mate the current pose violates (by more than 1e-6).
pub fn limit_violation(br: &Brep) -> Option<LimitHit> {
    let b = br.body.as_ref()?;
    for m in &br.asm.mates {
        if let Some(v) = drive_value(br, m).map(|v| if matches!(m.kind, K::Hinge | K::Revolute) { v.to_degrees() } else { v }).or((m.kind == K::Distance).then_some(m.distance)) {
            if let Some(h) = range_hit(m, v) {
                return Some(h);
            }
        }
        let (K::Limits, Some(e)) = (m.kind, m.ext.as_deref()) else { continue };
        let Some((v, a, t, _)) = measure(b, m, e) else { continue };
        if let Some(u) = e.of_angle.then(|| swing_axis(&br.asm, b, m, e)).flatten() {
            let (lo, hi) = angle_window(e);
            let v = in_window(swing_signed(u, a, t, v), lo, hi);
            let (below, above) = (v < lo - 1e-6, v > hi + 1e-6);
            if below || above {
                // below a range with no `min` is below its 0
                let (bound, value) = match (e.min, e.max) {
                    _ if below => ("min", e.min.unwrap_or(lo.to_degrees())),
                    (_, Some(h)) => ("max", h),
                    (l, _) => ("min", l.unwrap_or_default()),
                };
                return Some(LimitHit { mate: m.id.clone(), bound, value, of_angle: true });
            }
            continue;
        }
        let (lo, hi) = if e.of_angle { (e.min.map(f64::to_radians), e.max.map(f64::to_radians)) } else { (e.min, e.max) };
        let out = |x: f64| if e.of_angle { x.to_degrees() } else { x };
        match (lo, hi) {
            (Some(l), _) if v < l - 1e-6 => return Some(LimitHit { mate: m.id.clone(), bound: "min", value: out(l), of_angle: e.of_angle }),
            (_, Some(h)) if v > h + 1e-6 => return Some(LimitHit { mate: m.id.clone(), bound: "max", value: out(h), of_angle: e.of_angle }),
            _ => {}
        }
    }
    None
}

/// What a gear, screw or rackPinion mate couples, in the terms of the drivers that move its two sides.
#[derive(Debug, Clone, PartialEq)]
pub struct Coupled {
    /// The drivable mate that moves the component of ref `a`, then the one of ref `b` (indices into the mates).
    pub a: usize,
    pub b: usize,
    /// `value_b = ratio x value_a` (changes of the two drivers' values, each in its own unit: degrees or mm).
    pub ratio: f64,
}

/// The drivable mate (other than `skip`) that turns component `c` about `axis` (`turn`) or slides it along `axis.1`, with the
/// sign of its value against that motion: `(mate, ±1)`, the value growing as `c` turns positively about / moves along the axis
/// (the other side of the mate held). A mate whose own axis or direction is not parallel to `axis` does not count; of several
/// turning mates, one on the axis itself wins.
fn axis_owner(body: &Body, asm: &super::mate::Assembly, c: usize, axis: (Vec3, Vec3), turn: bool, skip: usize) -> Option<(usize, f64)> {
    let mut best: Option<(usize, f64)> = None;
    for (i, m) in asm.mates.iter().enumerate() {
        if i == skip {
            continue;
        }
        let other = match m.ext.as_deref() {
            Some(e) => Some(e.tc),
            None => find_ref(body, &m.target).and_then(|f| asm.components.iter().position(|k| k.owns_face(f))),
        };
        let side = if m.mover == c {
            1.0
        } else if other == Some(c) {
            -1.0
        } else {
            continue;
        };
        let e = m.ext.as_deref();
        // (a point on the mate's axis, its direction): the value turns the mover about it / moves the mover along it
        let line: Option<(Vec3, Vec3)> = match (m.kind, turn) {
            (K::Hinge, true) => e.and_then(|e| e.creation.map(|cr| cur_axis(&asm.components[e.tc].place, &cr.pt0, cr.ax_t))),
            (K::Slot, false) => e.and_then(|e| {
                let cr = e.creation?;
                let dt = asm.components[e.tc].place.compose(&inv(&cr.pt0));
                Some((Vec3::ZERO, dt.vec(cr.ax_m.1.cross(cr.ax_t.1)).try_normalize()?))
            }),
            (K::Slide, false) => e.and_then(|e| {
                let cr = e.creation?;
                let dt = asm.components[e.tc].place.compose(&inv(&cr.pt0));
                Some((Vec3::ZERO, dt.vec(cr.ax_t.1).try_normalize()?))
            }),
            (K::Revolute, true) | (K::Slider, false) => e.and_then(|e| target_conn_frame(asm, m, e)).map(|f| (f.o, f.z)),
            (K::Distance, false) => match (geo(body, &m.moving), geo(body, &m.target)) {
                (Some(G::Plane { .. }), Some(G::Plane { n, .. })) => Some((Vec3::ZERO, n)),
                _ => None,
            },
            _ => None,
        };
        let Some((p, d)) = line else { continue };
        let dot = d.dot(axis.1);
        if dot.abs() < 0.99 {
            continue;
        }
        let found = (i, side * sgn(dot));
        if !turn {
            return Some(found);
        }
        // the turn is the same about any parallel axis; prefer the mate that sits on this one
        let off = axis.0 - p;
        if (off - d.scale(off.dot(d))).len() < 1e-3 {
            return Some(found);
        }
        best.get_or_insert(found);
    }
    best
}

/// The drivers a gear, screw or rackPinion mate `mi` couples and the ratio between them, or `None` when the axis of `a` or `b`
/// is moved by no drivable mate (or, for a screw, the two sides do not turn on one side and slide on the other).
///
/// The solver reads the coupling as `a` leading and `b` following (gear: `b` turns `∓1/ratio` of `a`, the sign from `flip` and the
/// two axis directions; rackPinion: the rack `b` moves `±radius` x the turn of `a`; screw: `b` advances `±pitch` per turn
/// relative to `a`), whichever component it moves; `ratio` turns that into the change of `b`'s driver per unit change of `a`'s.
pub fn coupled_drivers(body: &Body, asm: &super::mate::Assembly, mi: usize) -> Option<Coupled> {
    let m = asm.mates.get(mi)?;
    if !matches!(m.kind, K::Gear | K::Screw | K::RackPinion) {
        return None;
    }
    let e = m.ext.as_deref()?;
    let cr = e.creation?;
    // the components of `a` and `b` and their axes now (the solver swaps the roles when `b` is fixed)
    let (pa, pb) = (asm.components[e.tc].place, asm.components[m.mover].place);
    let (ax_tc, ax_mv) = (cur_axis(&pa, &cr.pt0, cr.ax_t), cur_axis(&pb, &cr.pm0, cr.ax_m));
    let ((ca, ax_a), (cb, ax_b)) = if e.swapped { ((m.mover, ax_mv), (e.tc, ax_tc)) } else { ((e.tc, ax_tc), (m.mover, ax_mv)) };
    let owner = |c: usize, axis: (Vec3, Vec3), turn: bool| axis_owner(body, asm, c, axis, turn, mi);
    match m.kind {
        K::Gear => {
            let user_ratio = if e.swapped { 1.0 / e.ratio } else { e.ratio };
            // turn of b about its axis per turn of a about its own
            let g = if m.flip { 1.0 } else { -1.0 } * sgn(ax_a.1.dot(ax_b.1)) / user_ratio;
            let ((a, sa), (b, sb)) = (owner(ca, ax_a, true)?, owner(cb, ax_b, true)?);
            Some(Coupled { a, b, ratio: sa * sb * g })
        }
        K::RackPinion => {
            if e.swapped {
                return None;
            }
            let u = geo_dir_body(body, &m.moving, e)?;
            // rack travel (mm) per degree of the pinion
            let k = if m.flip { -1.0 } else { 1.0 } * e.radius * std::f64::consts::PI / 180.0;
            let ((a, sa), (b, tb)) = (owner(ca, ax_a, true)?, owner(cb, (Vec3::ZERO, u), false)?);
            Some(Coupled { a, b, ratio: sa * tb * k })
        }
        _ => {
            // advance of b relative to a along the screw axis (mm) per degree of b's turn relative to a, about that axis
            let lead = if m.flip { -1.0 } else { 1.0 } * e.pitch / 360.0;
            let d = ax_tc;
            if let (Some((a, sa)), Some((b, tb))) = (owner(ca, d, true), owner(cb, d, false)) {
                // a turns, b slides: z_b = -lead x turn_a
                return Some(Coupled { a, b, ratio: -lead * sa * tb });
            }
            if let (Some((a, ta)), Some((b, sb)), true) = (owner(ca, d, false), owner(cb, d, true), lead != 0.0) {
                // a slides, b turns: turn_b = -z_a / lead
                return Some(Coupled { a, b, ratio: -sb * ta / lead });
            }
            None
        }
    }
}
