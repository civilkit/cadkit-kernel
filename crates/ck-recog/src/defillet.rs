//! Classical blend removal on an exact B-rep: each classified blend (see [`crate::blends`]) is replaced by the sharp
//! corner its two supports make when extended until they meet. The region between the blend and the sharp edge is the
//! triangle (sharp corner, tangent point on support A, tangent point on support B) swept along the blend: extruded for a
//! cylinder between two planes, revolved for a torus between a plane and a coaxial cylinder. A convex blend gets that
//! solid united to the body, a concave one has it cut away; coplanar faces left split are merged. The change of volume is
//! checked against the exact value for the cylinder case (r^2 (tan(t/2) - t/2) L); a result that disagrees is refused.
//! Supports that are not planes (or a coaxial cylinder for a torus), chains of several faces and vertex blends are refused
//! with the reason. Method: extend the neighbours and intersect (Venkataraman et al. 2001; Zhu and Menq 2002).

use crate::blends::{classify, Chain};
use crate::model::*;
use ck_geom::{Frame, Vec2, Vec3};
use ck_json::{Json, Obj};
use ck_ops::boolean::{boolean, Op};
use ck_topo::body::{Body, FaceId};
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use std::f64::consts::TAU;

#[derive(Debug, Clone)]
pub struct Opts {
    /// Only blends with a radius in this window are removed.
    pub min_radius: f64,
    pub max_radius: f64,
    pub tol: f64,
}

impl Default for Opts {
    fn default() -> Self {
        Opts { min_radius: 0.0, max_radius: f64::INFINITY, tol: 1e-6 }
    }
}

pub struct Outcome {
    pub body: Body,
    pub removed: Vec<Json>,
    pub refused: Vec<Json>,
}

struct Filler {
    body: Body,
    convex: bool,
    /// Expected volume change (positive for convex), when known exactly.
    expect: Option<f64>,
    info: Json,
}

fn tri_profile(frame: Frame, a: Vec2, b: Vec2, c: Vec2) -> Profile {
    let l = ProfileLoop::new(vec![ProfileSeg::line("a", a, b), ProfileSeg::line("b", b, c), ProfileSeg::line("c", c, a)]);
    Profile::new(frame, vec![ProfileRegion { outer: l, holes: vec![] }]).normalized()
}

fn names(body: &Body, v: &[FaceId]) -> Json {
    Json::Arr(v.iter().map(|&f| Json::Str(body.face_id_str(f))).collect())
}

fn filler_for(m: &Model, body: &Body, ch: &Chain) -> Result<Filler, String> {
    if ch.faces.len() != 1 {
        return Err("the blend runs through several faces (a chain with corner patches); only single-face blends are removed so far".into());
    }
    let f = ch.faces[0];
    if ch.supports.len() != 2 {
        return Err(format!("the blend has {} support faces, two are needed", ch.supports.len()));
    }
    let (sa, sb) = (ch.supports[0], ch.supports[1]);
    let mut pts: Vec<Vec3> = vec![];
    for e in m.edges(f) {
        pts.push(m.p0(e));
        pts.push(m.p1(e));
    }
    let info = |kind: &str| Obj::new().put("radius", ch.radius).put("convex", ch.convex).put("kind", kind).put("faces", names(body, &ch.faces)).put("supports", names(body, &ch.supports)).build();
    match (m.kind(f), m.kind(sa), m.kind(sb)) {
        (Kind::Cyl { o, a, r, .. }, Kind::Plane { n: na, d: da }, Kind::Plane { n: nb, d: db }) => {
            let (s0, s1) = pts.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| (lo.min((*p - *o).dot(*a)), hi.max((*p - *o).dot(*a))));
            let len = s1 - s0;
            if !(len > 1e-9) {
                return Err("the blend face has no length".into());
            }
            let c0 = *o + *a * s0;
            // the sharp corner: both support planes and the plane of the profile
            let corner = solve3([*na, *nb, *a], [*da, *db, a.dot(c0)]).ok_or("the support planes are parallel")?;
            let ta = c0 - *na * (na.dot(c0) - da);
            let tb = c0 - *nb * (nb.dot(c0) - db);
            let x = a.any_perp().normalize();
            let fr = Frame { o: c0, x, y: a.cross(x), z: *a };
            let p2 = |p: Vec3| Vec2::new((p - c0).dot(fr.x), (p - c0).dot(fr.y));
            let prof = tri_profile(fr, p2(corner), p2(ta), p2(tb));
            let solid = extrude("defillet", &prof, ExtrudeOpts { s0: 0.0, s1: len, dir: None, draft: 0.0 })?;
            let t = ch.turn_deg.to_radians();
            let area = r * r * ((t / 2.0).tan() - t / 2.0);
            let expect = area * len;
            Ok(Filler { body: solid, convex: ch.convex, expect: Some(if ch.convex { expect } else { -expect }), info: info("cylinder") })
        }
        (Kind::Torus { c, a, major, .. }, s1, s2) => {
            let (plane, cyl) = match (s1, s2) {
                (Kind::Plane { n, d }, Kind::Cyl { o, a: ca, r, .. }) | (Kind::Cyl { o, a: ca, r, .. }, Kind::Plane { n, d }) => ((n, d), (o, ca, r)),
                _ => return Err("a torus blend is removed only between a plane and a coaxial cylinder".into()),
            };
            if !par(*plane.0, *a) || !par(*cyl.1, *a) || (*cyl.0 - *c).cross(*a).len() > 1e-6 {
                return Err("the supports of the torus blend are not coaxial with it".into());
            }
            // height of the support plane along the axis from the torus centre
            let hp = if plane.0.dot(*a) > 0.0 { plane.1 - c.dot(*a) } else { -plane.1 - c.dot(*a) };
            let u0 = a.any_perp().normalize();
            let fr = Frame { o: *c, x: u0, y: *a, z: u0.cross(*a) };
            // tube centre (major, 0); plane at height hp (the tangent point (major, hp)); cylinder at radius R
            let tube_h = 0.0;
            let big_r = *cyl.2;
            let corner = Vec2::new(big_r, hp);
            let t_plane = Vec2::new(*major, hp);
            let t_cyl = Vec2::new(big_r, tube_h);
            let prof = tri_profile(fr, corner, t_plane, t_cyl);
            let solid = ck_topo::make::revolve::revolve("defillet", &prof, *c, *a, 0.0, TAU)?;
            Ok(Filler { body: solid, convex: ch.convex, expect: None, info: info("torus") })
        }
        _ => Err("only a cylinder between two planes, or a torus between a plane and a coaxial cylinder, is removed so far".into()),
    }
}

fn solve3(n: [Vec3; 3], d: [f64; 3]) -> Option<Vec3> {
    let det = n[0].dot(n[1].cross(n[2]));
    if det.abs() < 1e-9 {
        return None;
    }
    Some((n[1].cross(n[2]) * d[0] + n[2].cross(n[0]) * d[1] + n[0].cross(n[1]) * d[2]) / det)
}

/// Remove the blends of `body` (see the module doc). `Err` when nothing could be removed and nothing was refused for a reason.
pub fn remove_blends(body: &Body, opts: &Opts) -> Result<Outcome, String> {
    let m = Model::new(body);
    let chains = classify(body);
    let mut out = body.clone();
    let mut removed = vec![];
    let mut refused = vec![];
    for ch in chains.iter().filter(|c| c.radius >= opts.min_radius && c.radius <= opts.max_radius) {
        let why = |s: String| Obj::new().put("faces", names(body, &ch.faces)).put("radius", ch.radius).put("reason", s.as_str()).build();
        let fill = match filler_for(&m, body, ch) {
            Ok(f) => f,
            Err(e) => {
                refused.push(why(e));
                continue;
            }
        };
        let v0 = ck_topo::mass::mass_props(&out).volume;
        let res = boolean(&out, &fill.body, if fill.convex { Op::Union } else { Op::Cut }, opts.tol);
        let mut nb = match res {
            Ok(r) => r.body,
            Err(e) => {
                refused.push(why(format!("the kernel could not combine the sharp corner with the part ({e})")));
                continue;
            }
        };
        ck_topo::edit::merge_coplanar(&mut nb, 1e-7);
        let v1 = ck_topo::mass::mass_props(&nb).volume;
        let dv = v1 - v0;
        let ok = match fill.expect {
            Some(e) => (dv - e).abs() <= 2e-3 * e.abs() + 1e-9,
            None => if fill.convex { dv > 0.0 } else { dv < 0.0 },
        };
        if !ok {
            refused.push(why(format!("the volume change {dv:.6} does not match the expected {:?}; the part is left as it was", fill.expect)));
            continue;
        }
        out = nb;
        removed.push(Obj::new().put("blend", fill.info.clone()).put("volumeChange", dv).build());
    }
    if removed.is_empty() && refused.is_empty() {
        return Err("no fillets or rounds were found on this part".into());
    }
    Ok(Outcome { body: out, removed, refused })
}

pub fn run(body: &Body, msg: &Json) -> (Json, Option<Body>) {
    let o = msg.get("opts");
    let g = |k: &str| o.and_then(|o| o.get_f64(k)).or_else(|| msg.get_f64(k));
    let opts = Opts { min_radius: g("minRadius").unwrap_or(0.0), max_radius: g("maxRadius").unwrap_or(f64::INFINITY), tol: 1e-6 };
    match remove_blends(body, &opts) {
        Ok(r) => {
            let n = r.removed.len();
            (Obj::new().put("removed", Json::Arr(r.removed)).put("refused", Json::Arr(r.refused)).put("applied", n > 0).build(), if n > 0 { Some(r.body) } else { None })
        }
        Err(e) => (Obj::new().put("removed", Json::Arr(vec![])).put("refused", Json::Arr(vec![])).put("applied", false).put("reason", e.as_str()).build(), None),
    }
}
