//! Sketch-driven surface features: `surfacePlanar`, `surfaceRevolve`,
//! `surfaceExtrude` (RECONSTRUCTION from oracle probes).
//!
//! Pinned behaviour (probe parts in `tools/brep_cases.mjs`, `surf*`):
//! * the sheet is the solid sweep of the same profile with the cap faces
//!   removed: edge list = rails, then per segment its C0 / C1 edge, in the
//!   solid's order (open edges stay in place); faces `F.S.<entity>`;
//! * an OPEN chain is swept as the closed loop `chain + closing chord`;
//!   the chord's faces and edges are not part of the sheet;
//! * `surfacePlanar` is one face `F.P` (plane normal = sketch normal) with
//!   the profile's edges in entity order.

use super::extrude::{profile_seg, sketch_axis, sketch_profile, MISSING_AXIS, MIN_DEPTH};
use super::{Brep, End, FeatureKind};
use crate::regen::{codes, FeatureError, RegenState, SketchResult};
use crate::sketch::profile::open_chains;
use crate::Feature;
use ck_geom::Vec3;
use ck_topo::body::{Body, FaceId, FaceName, Role};
use ck_topo::make::revolve::revolve;
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::f64::consts::TAU;

const CHORD: &str = "~chord";

fn sketch_of<'a>(state: &'a RegenState, f: &Feature) -> Result<&'a SketchResult, FeatureError> {
    f.raw
        .get("sketch")
        .and_then(|s| s.as_str())
        .and_then(|s| state.sketch(s))
        .ok_or_else(|| FeatureError::new(codes::MISSING_SKETCH))
}

/// Profile of the sketch: its regions, or the open chains closed by a chord.
fn sheet_profile(sk: &SketchResult, ccw: bool) -> Result<Profile, FeatureError> {
    if !sk.profiles.regions.is_empty() {
        return sketch_profile(sk);
    }
    let chains = open_chains(&sk.sketch);
    if chains.is_empty() {
        return Err(FeatureError::new(codes::NO_CLOSED_PROFILE));
    }
    let mut regions = vec![];
    for ch in chains {
        let mut segs: Vec<ProfileSeg> = ch.iter().map(profile_seg).collect::<Result<_, _>>()?;
        let (a, b) = (segs[segs.len() - 1].end(), segs[0].start());
        if a.dist(b) > 1e-9 {
            segs.push(ProfileSeg::line(CHORD, a, b));
        }
        let mut outer = ProfileLoop::new(segs);
        // pinned: a clockwise chain + chord loop is reversed to CCW as a
        // plain reverse (`[chord', last', .., first']`, no rotation)
        if ccw && outer.signed_area() < 0.0 {
            outer = ProfileLoop::new(outer.segs.iter().rev().map(|s| s.reversed()).collect());
        }
        regions.push(ProfileRegion { outer, holes: vec![] });
    }
    Ok(Profile::new(sk.frame, regions))
}

/// The side faces of a swept solid (all but the caps and the chord).
fn side_faces(b: &Body) -> Vec<FaceId> {
    b.face_ids()
        .filter(|&f| matches!(&b.face(f).name.role, Role::Side(t) if t != CHORD))
        .collect()
}

fn topo_err(e: String) -> FeatureError {
    FeatureError::new(&e)
}

pub fn exec_surface_extrude(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let sk = sketch_of(state, f).map_err(|_| FeatureError::new(codes::NO_CLOSED_PROFILE))?;
    if state.num(f, "endScale", 1.0)? != 1.0 {
        return Err(FeatureError::new(codes::INVALID_VALUE)
            .with("field", ck_json::Json::Str("endScale".into()))
            .with("detail", ck_json::Json::Str("a surface extrude does not scale its profile".into()))
            .with("hint", ck_json::Json::Str("extrude a solid with endScale, or drop the endScale".into())));
    }
    let depth = state.num(f, "depth", 10.0)?.max(MIN_DEPTH);
    let flip = crate::sketch::jtruthy(f.raw.get("flip"));
    let end = f.raw.get("end").and_then(|e| e.as_str()).unwrap_or("blind");
    let profile = sheet_profile(sk, false)?;
    let o = match end {
        "mid" => ExtrudeOpts::mid(depth),
        _ if flip => ExtrudeOpts::flipped(depth),
        _ => ExtrudeOpts::blind(depth),
    };
    let solid = extrude(&f.id, &profile, o).map_err(topo_err)?;
    let sheet = ck_ops::surfacing::sheet::sheet(&solid, &side_faces(&solid));
    br.set_surface(&f.id, sheet);
    Ok(())
}

/// Error code of a profile that straddles the revolve axis.
pub const PROFILE_CROSSES_AXIS: &str = "profileCrossesAxis";

/// The regions of a profile on the positive side of the revolve axis (or touching it), and those on the negative side
/// (`profile.frame.z` crossed with the axis direction): the sides `crosses_axis` tells apart.
pub fn split_by_axis_side(profile: &Profile, o: Vec3, d: Vec3) -> (Profile, Profile) {
    let fr = &profile.frame;
    let (mut near, mut far) = (Vec::new(), Vec::new());
    for reg in &profile.regions {
        let mut neg = false;
        for l in reg.loops() {
            for s in &l.segs {
                for k in 0..=8 {
                    let t = s.t0 + (s.t1 - s.t0) * k as f64 / 8.0;
                    let q = s.curve.eval(t);
                    let p = fr.o + fr.x * q.x + fr.y * q.y;
                    neg |= (p - o).cross(d).dot(fr.z) < -1e-9;
                }
            }
        }
        if neg { far.push(reg.clone()) } else { near.push(reg.clone()) }
    }
    (Profile::new(profile.frame.clone(), near), Profile::new(profile.frame.clone(), far))
}

/// The (radius, height along the axis) box of a region about the axis `(o, d)`.
fn radial_box(profile: &Profile, reg: &ProfileRegion, o: Vec3, d: Vec3) -> [f64; 4] {
    let fr = &profile.frame;
    let dn = d.normalize();
    let mut b = [f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY];
    for l in reg.loops() {
        for s in &l.segs {
            for k in 0..=16 {
                let t = s.t0 + (s.t1 - s.t0) * k as f64 / 16.0;
                let q = s.curve.eval(t);
                let p = fr.o + fr.x * q.x + fr.y * q.y - o;
                let h = p.dot(dn);
                let r = (p - dn * h).len();
                b = [b[0].min(r), b[1].max(r), b[2].min(h), b[3].max(h)];
            }
        }
    }
    b
}

/// The closed polylines of a region in the (radius, height along the axis) plane the revolve sweeps.
fn radial_loops(profile: &Profile, reg: &ProfileRegion, o: Vec3, d: Vec3) -> Vec<Vec<[f64; 2]>> {
    let fr = &profile.frame;
    let dn = d.normalize();
    reg.loops()
        .map(|l| {
            let mut pts = vec![];
            for s in &l.segs {
                for k in 0..16 {
                    let t = s.t0 + (s.t1 - s.t0) * k as f64 / 16.0;
                    let q = s.curve.eval(t);
                    let p = fr.o + fr.x * q.x + fr.y * q.y - o;
                    let h = p.dot(dn);
                    pts.push([(p - dn * h).len(), h]);
                }
            }
            pts
        })
        .collect()
}

/// Even-odd point in region test over all loops (outer and holes).
fn inside(loops: &[Vec<[f64; 2]>], p: [f64; 2]) -> bool {
    let mut c = false;
    for l in loops {
        let n = l.len();
        for i in 0..n {
            let (a, b) = (l[i], l[(i + 1) % n]);
            if (a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]) {
                c = !c;
            }
        }
    }
    c
}

/// Whether two segments cross in their interiors (touching ends and shared boundary do not count).
fn cross(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let o = |p: [f64; 2], q: [f64; 2], r: [f64; 2]| (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
    let eps = 1e-9 * (1.0 + (b[0] - a[0]).abs() + (b[1] - a[1]).abs() + (d[0] - c[0]).abs() + (d[1] - c[1]).abs());
    let (d1, d2, d3, d4) = (o(a, b, c), o(a, b, d), o(c, d, a), o(c, d, b));
    ((d1 > eps && d2 < -eps) || (d1 < -eps && d2 > eps)) && ((d3 > eps && d4 < -eps) || (d3 < -eps && d4 > eps))
}

/// Whether two regions' (radius, height) shapes share area: some boundary segments cross, or a point of the box they share lies
/// inside both (a grid of cell centres, which also finds one region lying wholly inside the other or both coinciding).
fn shapes_overlap(a: &[Vec<[f64; 2]>], b: &[Vec<[f64; 2]>], bx: [f64; 4]) -> bool {
    for la in a {
        for lb in b {
            for i in 0..la.len() {
                for j in 0..lb.len() {
                    if cross(la[i], la[(i + 1) % la.len()], lb[j], lb[(j + 1) % lb.len()]) {
                        return true;
                    }
                }
            }
        }
    }
    const N: usize = 24;
    (0..N).any(|i| {
        (0..N).any(|j| {
            let p = [bx[0] + (bx[1] - bx[0]) * (i as f64 + 0.5) / N as f64, bx[2] + (bx[3] - bx[2]) * (j as f64 + 0.5) / N as f64];
            inside(a, p) && inside(b, p)
        })
    })
}

/// A near and a far region (as `split_by_axis_side` gives them) whose swept rings share material: their (radius, height along the
/// axis) shapes share area (the boxes only reject the regions that cannot, so an L whose notch holds the far region revolves).
/// Returns their 1-based positions among the near and the far regions.
pub fn overlapping_sides(near: &Profile, far: &Profile, o: Vec3, d: Vec3) -> Option<(usize, usize)> {
    let tol = 1e-9;
    let fb: Vec<[f64; 4]> = far.regions.iter().map(|r| radial_box(far, r, o, d)).collect();
    for (i, r) in near.regions.iter().enumerate() {
        let a = radial_box(near, r, o, d);
        let al = radial_loops(near, r, o, d);
        for (j, b) in fb.iter().enumerate() {
            if a[0] < b[1] - tol && b[0] < a[1] - tol && a[2] < b[3] - tol && b[2] < a[3] - tol {
                let bx = [a[0].max(b[0]), a[1].min(b[1]), a[2].max(b[2]), a[3].min(b[3])];
                if shapes_overlap(&al, &radial_loops(far, &far.regions[j], o, d), bx) {
                    return Some((i + 1, j + 1));
                }
            }
        }
    }
    None
}

/// Does any profile region lie on both sides of the revolve axis?
/// (oracle: a region or chain with points on both sides of the axis line.)
pub fn crosses_axis(profile: &Profile, o: Vec3, d: Vec3) -> bool {
    let fr = &profile.frame;
    // a region that has points on both sides of the axis; several regions, each on one side (two rectangles either side of
    // the axis), revolve as they are
    profile.regions.iter().any(|reg| {
        let (mut pos, mut neg) = (false, false);
        for l in reg.loops() {
            for s in &l.segs {
                for k in 0..=8 {
                    let t = s.t0 + (s.t1 - s.t0) * k as f64 / 8.0;
                    let q = s.curve.eval(t);
                    let p = fr.o + fr.x * q.x + fr.y * q.y;
                    let side = (p - o).cross(d).dot(fr.z);
                    pos |= side > 1e-9;
                    neg |= side < -1e-9;
                }
            }
        }
        pos && neg
    })
}

/// A closed profile that crosses the revolve axis only as a whole circle or ellipse centred on the axis (an ellipse with one
/// of its axes along the revolve axis: mirror symmetric about it), with holes of the same kind, revolved a full turn: each
/// half sweeps the same solid, so the solid is the revolve of the half on the positive side of the axis (a sphere, a
/// spheroid, or one with spheroidal voids). Returns that profile: the regions clear of the axis as they are, each crossing
/// region replaced by its half (the outer curve's half from its lower to its upper axis point, then down the axis past
/// each hole's half, highest first). `Err` names why it cannot be read so: the text for the refusal's `detail`.
pub fn axis_symmetric_half(profile: &Profile, o: Vec3, d: Vec3) -> Result<Profile, String> {
    use ck_geom::curve2::Curve2;
    use ck_geom::Vec2;
    let fr = &profile.frame;
    let o2 = Vec2::new((o - fr.o).dot(fr.x), (o - fr.o).dot(fr.y));
    let d2 = Vec2::new(d.dot(fr.x), d.dot(fr.y));
    if d2.len() < 1e-9 {
        return Err("the axis is not in the sketch's plane".into());
    }
    let d2 = d2.normalize();
    let along = |p: Vec2| (p - o2).dot(d2);
    let off = |p: Vec2| (p - o2).x * d2.y - (p - o2).y * d2.x;
    let crossing = |reg: &ProfileRegion| {
        let (mut pos, mut neg) = (false, false);
        for l in reg.loops() {
            for s in &l.segs {
                for k in 0..=8 {
                    let side = off(s.curve.eval(s.t0 + (s.t1 - s.t0) * k as f64 / 8.0));
                    pos |= side > 1e-9;
                    neg |= side < -1e-9;
                }
            }
        }
        pos && neg
    };
    const WHY: &str = "the profile lies on both sides of the axis; only a whole circle, or an ellipse with an axis along the revolve axis, centred on the axis is read as its half";
    // (the curve rebuilt about the foot of its centre with its first axis along the revolve axis, its half on the positive
    // side running from t = pi (lower axis point) to t = 2 pi, the axis points, and the tag)
    let half = |l: &ProfileLoop| -> Result<(Curve2, Vec2, Vec2, String), String> {
        let [s] = l.segs.as_slice() else { return Err(WHY.into()) };
        if s.t1 - s.t0 < TAU - 1e-9 {
            return Err(WHY.into());
        }
        let (c, ext, curve) = match s.curve {
            Curve2::Circle { c, r, .. } => (c, r, None),
            Curve2::Ellipse { c, x, a, b, .. } => {
                let x = x.normalize();
                let cross = (x.x * d2.y - x.y * d2.x).abs();
                let (ax, rad) = if cross < 1e-7 {
                    (a, b)
                } else if (1.0 - cross).abs() < 1e-7 {
                    (b, a)
                } else {
                    return Err("the ellipse lies on both sides of the axis, centred on it but tilted to it: it is not symmetric about the axis and its two halves sweep different solids".into());
                };
                (c, ax, Some((ax, rad)))
            }
            _ => return Err(WHY.into()),
        };
        if off(c).abs() > 1e-7 * ext.max(1.0) {
            return Err(WHY.into());
        }
        let c = o2 + d2 * along(c);
        let curve = match curve {
            None => Curve2::Circle { c, x: d2, r: ext, ccw: true },
            Some((ax, rad)) => Curve2::Ellipse { c, x: d2, a: ax, b: rad, ccw: true },
        };
        Ok((curve, c - d2 * ext, c + d2 * ext, s.tag.clone()))
    };
    let mut regions = vec![];
    for reg in &profile.regions {
        if !crossing(reg) {
            regions.push(reg.clone());
            continue;
        }
        let (oc, lo, hi, tag) = half(&reg.outer)?;
        let mut holes = reg.holes.iter().map(&half).collect::<Result<Vec<_>, _>>()?;
        holes.sort_by(|a, b| along(b.1).total_cmp(&along(a.1)));
        let arc = |c: Curve2, tag: &str, rev: bool| ProfileSeg { tag: tag.into(), curve: c, t0: std::f64::consts::PI, t1: TAU, rev };
        let mut segs = vec![arc(oc, &tag, false)];
        let mut at = hi;
        for (k, (hc, hlo, hhi, htag)) in holes.into_iter().enumerate() {
            if along(hhi) > along(at) - 1e-9 {
                return Err("holes of the profile overlap along the axis or touch the outline there".into());
            }
            segs.push(ProfileSeg::line(&format!("{tag}~axis{k}"), at, hhi));
            segs.push(arc(hc, &htag, true));
            at = hlo;
        }
        if along(at) < along(lo) + 1e-9 {
            return Err("holes of the profile overlap along the axis or touch the outline there".into());
        }
        segs.push(ProfileSeg::line(&format!("{tag}~axis"), at, lo));
        regions.push(ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] });
    }
    Ok(Profile::new(profile.frame.clone(), regions))
}

pub fn exec_surface_revolve(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let FeatureKind::SurfaceRevolve { end, flip, .. } = &f.kind else { unreachable!() };
    let sk = sketch_of(state, f)?;
    let angle = state.num(f, "angle", 360.0)?;
    let (o, d) = f
        .raw
        .get("axis")
        .and_then(|a| sketch_axis(state, sk, a))
        .ok_or_else(|| FeatureError::new(MISSING_AXIS))?;
    let profile = sheet_profile(sk, true)?;
    if crosses_axis(&profile, o, d) {
        // pinned: closed region -> empty detail, open chain -> the projection text
        let detail = if sk.profiles.regions.is_empty() { "the profile and its projection onto the axis cross" } else { "" };
        return Err(FeatureError::new(PROFILE_CROSSES_AXIS).with("detail", ck_json::Json::Str(detail.into())));
    }
    if angle.abs() < 1e-9 {
        return Err(FeatureError::new(codes::INVALID_VALUE));
    }
    let mut a = angle.to_radians();
    if a.abs() >= TAU {
        a = TAU * a.signum();
    }
    if *flip {
        a = -a;
    }
    let (a0, a1) = if *end == End::Mid { (-a / 2.0, a / 2.0) } else { (0.0, a) };
    let (d, a0, a1) = if a1 < a0 { (-d, -a0, -a1) } else { (d, a0, a1) };
    let (a0, a1) = (a0.min(a1), a0.max(a1));
    let solid = revolve(&f.id, &profile, o, d, a0, a1).map_err(topo_err)?;
    let sheet = ck_ops::surfacing::sheet::sheet(&solid, &side_faces(&solid));
    br.set_surface(&f.id, sheet);
    Ok(())
}

pub fn exec_surface_planar(br: &mut Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let sk = sketch_of(state, f)?;
    if sk.profiles.regions.is_empty() {
        return Err(FeatureError::new(codes::NO_CLOSED_PROFILE));
    }
    let profile = sketch_profile(sk)?;
    let solid = extrude(&f.id, &profile, ExtrudeOpts::blind(1.0)).map_err(topo_err)?;
    let caps: Vec<FaceId> = solid.face_ids().filter(|&x| matches!(solid.face(x).name.role, Role::Cap(0))).collect();
    let mut sheet = ck_ops::surfacing::sheet::sheet(&solid, &caps);
    let multi = caps.len() > 1;
    let fids: Vec<FaceId> = sheet.face_ids().collect();
    for (k, fid) in fids.into_iter().enumerate() {
        let mut name = FaceName::other(&f.id, "P");
        if multi {
            name.region = Some(k as u32 + 1);
        }
        sheet.faces[fid.idx()].name = name;
        flip_face(&mut sheet, fid);
    }
    br.set_surface(&f.id, sheet);
    Ok(())
}

/// Reverse a face's orientation (sense and every loop's travel).
pub fn flip_face(b: &mut Body, f: FaceId) {
    ck_topo::orient::flip_face(b, f);
}
