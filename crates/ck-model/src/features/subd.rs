//! `subd`: a Catmull-Clark subdivision solid from an editable cage, converted to B-spline faces.
//!
//! ```json
//! {"type":"subd","id":"F2","op":"add",
//!  "cage":{"points":[[x,y,z],...],"faces":[[0,1,2,3],...]},
//!  "creases":[[0,1],[1,2,2.5]], "corners":[0], "level":1}
//! ```
//!
//! * `cage.points` / `cage.faces`: the control net (the source of truth; the B-rep is derived from it). Faces have
//!   3 or more corners, counter-clockwise seen from outside, and must close into one or more closed manifold
//!   shells (every edge on two faces that run opposite ways along it).
//! * `creases`: `[a, b]` (a crease, stays sharp) or `[a, b, sharpness]` (semi-sharp, above 0: sharp for that many
//!   subdivision steps, then smooth; fractions blend). `corners`: points that stay where they are.
//! * `level` (1..4, default 1): Catmull-Clark steps before conversion; one B-spline face per quad of that level
//!   (a quad face of the cage gives 4^level faces, an n-gon n 4^(level-1)). Higher levels shrink the
//!   approximated regions round extraordinary points and creases.
//! * `fit`: how the approximated faces are fitted. `tangent`: edge curves end in the limit tangent plane at smooth
//!   points and the inner points also follow the limit surface's tangent across edges (usually smaller normal jumps).
//!   `closest`: positions only (smaller deviation). `auto` (default): both, keeping tangent when its normal jump is
//!   smaller and its deviation at most twice closest's. The fit used is reported; both are measured.
//! * `op`: `add` (default), `cut`, `newBody` (`body` names the lump) as for the other solid features.
//!
//! Conversion (`ck_geom::subd::to_patches`): a quad whose four corners are regular smooth points gets the
//! exact limit surface (a bicubic B-spline patch); the quads next to an extraordinary point, a crease, a
//! semi-sharp edge or a corner are approximated (least squares to limit points, G0 to their neighbours). The
//! result reports the measured deviation; it is never called exact unless every patch is.
//!
//! The payload is plain data (no references to other features), so a script or another front end can emit it as is: the
//! cage helpers in packages/part-model/src/subd.ts make and edit cages of this shape.
//!
//! Faces are named `<id>.S<n>` (`n` = quad of the converted level, in cage face order). The regen result
//! carries `subd: [{id, faces, exactFaces, maxDeviation, normalJumpDeg, level, cage}]`.
//! Errors: `subdInvalid {detail, hint}`.

use super::extrude::{Combine, Tool};
use crate::regen::{FeatureError, RegenState};
use crate::Feature;
use ck_core::linalg::Vec3;
use ck_geom::curve::Curve;
use ck_geom::curve2::Curve2;
use ck_geom::nurbs::bspline::BSplineCurve;
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::subd::{self, Cage, Options, CREASE};
use ck_geom::surface::Surface;
use ck_geom::Vec2;
use ck_json::Json;
use ck_topo::body::{Body, FaceName};

pub const SUBD_INVALID: &str = "subdInvalid";
/// Most B-spline faces one feature may make.
pub const MAX_FACES: usize = 400_000;

fn invalid(detail: impl Into<String>, hint: &str) -> FeatureError {
    FeatureError::new(SUBD_INVALID).with("detail", Json::Str(detail.into())).with("hint", Json::Str(hint.into()))
}

/// Read the cage of a `subd` payload.
pub fn parse_cage(j: &Json) -> Result<Cage, FeatureError> {
    let hint = "cage: {points: [[x,y,z],...], faces: [[i,j,k,...],...]}";
    let Some(c) = j.get("cage") else { return Err(invalid("no cage", hint)) };
    let pts = c.get_arr("points").ok_or_else(|| invalid("cage.points is missing", hint))?;
    let mut v = Vec::with_capacity(pts.len());
    for (i, p) in pts.iter().enumerate() {
        let a = p.as_vec3().filter(|a| a.iter().all(|x| x.is_finite())).ok_or_else(|| invalid(format!("cage.points[{i}] is not [x,y,z]"), hint))?;
        v.push(Vec3::from_array(a));
    }
    let faces = c.get_arr("faces").ok_or_else(|| invalid("cage.faces is missing", hint))?;
    let mut f = Vec::with_capacity(faces.len());
    for (i, q) in faces.iter().enumerate() {
        let idx = q.as_arr().ok_or_else(|| invalid(format!("cage.faces[{i}] is not a list of point numbers"), hint))?;
        let mut face = Vec::with_capacity(idx.len());
        for x in idx {
            let n = x.as_usize().ok_or_else(|| invalid(format!("cage.faces[{i}] holds {}, not a point number", ck_json::to_string(x)), hint))?;
            face.push(n as u32);
        }
        f.push(face);
    }
    let mut sharp = Vec::new();
    for (i, e) in j.get_arr("creases").unwrap_or(&[]).iter().enumerate() {
        let a = e.as_arr().unwrap_or(&[]);
        let pt = |k: usize| a.get(k).and_then(|x| x.as_usize()).map(|x| x as u32);
        let (Some(p), Some(q)) = (pt(0), pt(1)) else { return Err(invalid(format!("creases[{i}] is not [a, b] or [a, b, sharpness]"), "two point numbers, then an optional sharpness above 0")) };
        let s = match a.get(2) {
            None | Some(Json::Null) => CREASE,
            Some(x) => x.as_f64().filter(|s| *s > 0.0).ok_or_else(|| invalid(format!("creases[{i}]: the sharpness is not a number above 0"), "leave it out for a crease"))?,
        };
        sharp.push((p, q, s));
    }
    let mut corners = Vec::new();
    for x in j.get_arr("corners").unwrap_or(&[]) {
        corners.push(x.as_usize().ok_or_else(|| invalid("corners holds a non point number", "a list of point numbers"))? as u32);
    }
    Ok(Cage { v, f, sharp, corners })
}

fn cage_json(c: &Cage) -> Json {
    let num = Json::Num;
    Json::Obj(vec![
        ("points".into(), Json::Arr(c.v.iter().map(|p| Json::Arr(vec![num(p.x), num(p.y), num(p.z)])).collect())),
        ("faces".into(), Json::Arr(c.f.iter().map(|f| Json::Arr(f.iter().map(|&x| num(x as f64)).collect())).collect())),
    ])
}

/// Refinement steps round extraordinary points by default (see `evRefine`).
pub const DEFAULT_REFINE: u32 = 2;

/// Build the closed B-rep of a cage with `fit: auto` and the default refinement. Returns the body and the leaves.
pub fn build_body(id: &str, cage: &Cage, level: u32) -> Result<(Body, subd::Leaves), FeatureError> {
    let (l, _) = leaves_auto(cage, level, DEFAULT_REFINE)?;
    Ok((body_from(id, &l)?, l))
}

/// The leaves of a cage (checked size; a cage whose faces all point inwards is converted reversed).
pub fn leaves_for(cage: &Cage, opt: Options, refine: u32) -> Result<subd::Leaves, FeatureError> {
    let level = opt.level;
    let mut quads = 0usize;
    for f in &cage.f {
        quads += if f.len() == 4 { 4usize.pow(level) } else { f.len() * 4usize.pow(level - 1) };
    }
    if quads > MAX_FACES {
        return Err(invalid(format!("{quads} faces at level {level}, at most {MAX_FACES}"), "use a lower level or a smaller cage"));
    }
    let hint = "every edge of the cage needs two faces running opposite ways along it";
    let mut l = subd::to_leaves(cage, opt, refine).map_err(|e| invalid(e, hint))?;
    // faces that all point inwards (consistently): convert the reversed cage (the same surface, turned outwards)
    if leaves_volume(&l) < 0.0 {
        let mut c = cage.clone();
        for f in &mut c.f {
            f.reverse();
        }
        l = subd::to_leaves(&c, opt, refine).map_err(|e| invalid(e, hint))?;
    }
    Ok(l)
}

fn leaves_volume(l: &subd::Leaves) -> f64 {
    subd::volume(&l.leaves.iter().map(|x| x.bez).collect::<Vec<_>>())
}

/// `fit: auto`: both fits, keeping the tangent fit when its normal jump is smaller and its deviation at most twice the
/// closest fit's. Returns the leaves and the fit used.
pub fn leaves_auto(cage: &Cage, level: u32, refine: u32) -> Result<(subd::Leaves, &'static str), FeatureError> {
    let closest = leaves_for(cage, Options { level, tangent_weight: 0.0, ..Options::default() }, refine)?;
    if closest.leaves.iter().all(|x| x.exact) {
        return Ok((closest, "closest"));
    }
    let tangent = leaves_for(cage, Options { level, ..Options::default() }, refine)?;
    if tangent.max_normal_jump_deg < closest.max_normal_jump_deg && tangent.max_deviation <= 2.0 * closest.max_deviation {
        Ok((tangent, "tangent"))
    } else {
        Ok((closest, "closest"))
    }
}

/// A point of the leaves' common parameter grid, named so that the leaves on both sides of a base edge agree:
/// a base vertex, a point on a base edge (`t` from its lower-numbered end), or a point inside a base face.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
enum Key {
    V(u32),
    E(u32, u32),
    F(u32, u32, u32),
}

fn key_of(m: &subd::Mesh, res: u32, f: u32, (u, v): (u32, u32)) -> Key {
    let c = m.face(f as usize);
    let n = res;
    if (u == 0 || u == n) && (v == 0 || v == n) {
        return Key::V(match (u, v) {
            (0, 0) => c[0],
            (_, 0) => c[1],
            (0, _) => c[3],
            _ => c[2],
        });
    }
    let side = if v == 0 {
        Some((0, u))
    } else if u == n {
        Some((1, v))
    } else if v == n {
        Some((2, n - u))
    } else if u == 0 {
        Some((3, n - v))
    } else {
        None
    };
    match side {
        Some((k, t)) => {
            let (a, b) = (c[k], c[(k + 1) % 4]);
            let e = m.edge_index(a, b).expect("quad edge");
            Key::E(e, if a < b { t } else { n - t })
        }
        None => Key::F(f, u, v),
    }
}

/// The closed B-rep of the leaves: one B-spline face per leaf. Where a coarse leaf meets two finer ones, its side is
/// split into two edges (the halves of the same exact cubic).
pub fn body_from(id: &str, l: &subd::Leaves) -> Result<Body, FeatureError> {
    let m = &l.base;
    if m.is_open() {
        return Err(invalid("the cage is open (an edge has one face)", "close the cage; open SubD surfaces are not supported yet"));
    }
    let mut body = Body::new();
    let lump = body.add_lump();
    let shell = body.add_shell(lump);
    let corner_pos = |b: &subd::Bezier, k: usize| [b[0][0], b[3][0], b[3][3], b[0][3]][k];
    let mut verts: std::collections::HashMap<Key, ck_topo::body::VertexId> = std::collections::HashMap::new();
    for lf in &l.leaves {
        for k in 0..4 {
            let key = key_of(m, l.res, lf.base, lf.uv[k]);
            if !verts.contains_key(&key) {
                let v = body.add_vertex(corner_pos(&lf.bez, k));
                verts.insert(key, v);
            }
        }
    }
    let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    let mut edges: std::collections::HashMap<(Key, Key), ck_topo::body::EdgeId> = std::collections::HashMap::new();
    let unit = [Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), Vec2::new(1.0, 1.0), Vec2::new(0.0, 1.0)];
    for (i, lf) in l.leaves.iter().enumerate() {
        let mut ctrl = Vec::with_capacity(16);
        for row in &lf.bez {
            ctrl.extend_from_slice(row);
        }
        let s = BSplineSurface::new(3, 3, knots.clone(), knots.clone(), 4, 4, ctrl, None).map_err(|e| invalid(e, ""))?;
        let face = body.add_face(shell, Surface::BSpline(Box::new(s)), true, FaceName::other(id, &format!("S{i}")));
        let lp = body.add_loop(face);
        for k in 0..4 {
            let (a, b) = (lf.uv[k], lf.uv[(k + 1) % 4]);
            let len = (a.0 as i64 - b.0 as i64).abs().max((a.1 as i64 - b.1 as i64).abs()) as u32;
            let at = |j: u32| -> (u32, u32) {
                let f = |x: u32, y: u32| (x as i64 + (y as i64 - x as i64) * j as i64 / len as i64) as u32;
                (f(a.0, b.0), f(a.1, b.1))
            };
            let splits: Vec<u32> = (0..=len).filter(|&j| j == 0 || j == len || verts.contains_key(&key_of(m, l.res, lf.base, at(j)))).collect();
            let side = subd::patch_edge(&lf.bez, k);
            for w in splits.windows(2) {
                let (s0, s1) = (w[0] as f64 / len as f64, w[1] as f64 / len as f64);
                let (k0, k1) = (key_of(m, l.res, lf.base, at(w[0])), key_of(m, l.res, lf.base, at(w[1])));
                let rev = k0 > k1;
                let ek = if rev { (k1, k0) } else { (k0, k1) };
                let e = match edges.get(&ek) {
                    Some(&e) => e,
                    None => {
                        let piece = subd::sub_cubic(side, s0, s1);
                        let piece = if rev { [piece[3], piece[2], piece[1], piece[0]] } else { piece };
                        let c = BSplineCurve::new(3, knots.clone(), piece.to_vec()).map_err(|e| invalid(e, ""))?;
                        let e = body.add_edge(Curve::BSpline(c), 0.0, 1.0, verts[&ek.0], verts[&ek.1]);
                        edges.insert(ek, e);
                        e
                    }
                };
                // the pcurve follows the edge parameter (lower key -> higher key)
                let (p0, p1) = (unit[k] + (unit[(k + 1) % 4] - unit[k]) * s0, unit[k] + (unit[(k + 1) % 4] - unit[k]) * s1);
                let (from, to) = if rev { (p1, p0) } else { (p0, p1) };
                body.add_coedge(lp, e, rev, Some(Curve2::Line { o: from, d: to - from }));
            }
        }
    }
    // the faces follow the cage's orientation, which is consistent (checked) and outwards (above)
    let vol = leaves_volume(l);
    if !(vol > 0.0) {
        return Err(invalid(format!("the converted solid has volume {vol}"), "check that the cage faces point outwards and do not cross"));
    }
    Ok(body)
}

pub fn exec_subd(state: &mut RegenState, f: &Feature, has_body: bool) -> Result<Tool, FeatureError> {
    let cage = parse_cage(&f.raw)?;
    let level = f.raw.get("level").map(|l| l.as_f64().unwrap_or(f64::NAN)).unwrap_or(1.0);
    if !(level.fract() == 0.0 && (1.0..=4.0).contains(&level)) {
        return Err(invalid("level is a whole number from 1 to 4", "1 is usually enough; 2 halves the approximated regions"));
    }
    let combine = Combine::of(super::op(&f.raw));
    if combine == Combine::Cut && !has_body {
        return Err(crate::messages::no_body());
    }
    let refine = f.raw.get("evRefine").map(|l| l.as_f64().unwrap_or(f64::NAN)).unwrap_or(DEFAULT_REFINE as f64);
    if !(refine.fract() == 0.0 && (0.0..=4.0).contains(&refine)) {
        return Err(invalid("evRefine is a whole number from 0 to 4", "each step halves the approximated region round extraordinary points"));
    }
    let refine = refine as u32;
    let asked = f.raw.get_str("fit").unwrap_or("auto");
    let (p, fit) = match asked {
        "auto" => leaves_auto(&cage, level as u32, refine)?,
        "tangent" => (leaves_for(&cage, Options { level: level as u32, ..Options::default() }, refine)?, "tangent"),
        "closest" => (leaves_for(&cage, Options { level: level as u32, tangent_weight: 0.0, ..Options::default() }, refine)?, "closest"),
        _ => return Err(invalid(format!("fit {asked:?}"), "fit is auto (default), tangent (smaller normal jumps) or closest (positions only: smaller deviation)")),
    };
    let body = body_from(&f.id, &p)?;
    let n = p.leaves.len();
    let exact = p.leaves.iter().filter(|x| x.exact).count();
    let mut rep = vec![
        ("id".into(), Json::Str(f.id.clone())),
        ("level".into(), Json::Num(level)),
        ("fit".into(), Json::Str(fit.into())),
        ("evRefine".into(), Json::Num(refine as f64)),
        ("faces".into(), Json::Num(n as f64)),
        ("exactFaces".into(), Json::Num(exact as f64)),
        ("maxDeviation".into(), Json::Num(p.max_deviation)),
        ("normalJumpDeg".into(), Json::Num(p.max_normal_jump_deg)),
    ];
    if let Some(w) = p.worst_leaf {
        rep.push(("worstFace".into(), Json::Str(format!("{}.S{w}", f.id))));
    }
    if p.sharpness_left {
        rep.push(("note".into(), Json::Str("semi-sharp edges are still sharp at this level; their faces are approximated (raise the level)".into())));
    }
    rep.push(("cage".into(), cage_json(&cage)));
    state.result.put_subd(&f.id, Json::Obj(rep));
    Ok(Tool { body, combine, recipe: None })
}

/// Most triangles a `subdMesh` reply may hold.
pub const MAX_MESH_TRIANGLES: usize = 4_000_000;

/// `{type:"subdMesh", cage, creases?, corners?, steps?}` (stateless): the limit surface of a cage as a plain triangle
/// mesh, straight from subdivision, with no B-rep: `steps` (default 3, 1..6) Catmull-Clark steps, every point moved to
/// its limit position, normals averaged from the triangles round each point. For drawing a cage while it is edited; the
/// `subd` feature makes the B-rep. Reply `{positions:[x,y,z,..], normals:[..], indices:[a,b,c,..], triangles, points}`.
pub fn mesh_reply(msg: &Json) -> Result<Json, String> {
    let cage = parse_cage(msg).map_err(|e| e.describe())?;
    let steps = msg.get_f64("steps").unwrap_or(3.0);
    if !(steps.fract() == 0.0 && (1.0..=6.0).contains(&steps)) {
        return Err("subdMesh: steps is a whole number from 1 to 6".into());
    }
    let corners: usize = cage.f.iter().map(|f| f.len()).sum();
    let tris = corners * 2 * 4usize.pow(steps as u32 - 1);
    if tris > MAX_MESH_TRIANGLES {
        return Err(format!("subdMesh: {tris} triangles at {steps} steps, at most {MAX_MESH_TRIANGLES}: use fewer steps"));
    }
    let m = subd::Mesh::from_cage(&cage).map_err(|e| format!("subdMesh: {e}"))?;
    let (pos, nrm, tri) = subd::limit_mesh(&m, steps as u32);
    let flat = |v: &[Vec3]| Json::Arr(v.iter().flat_map(|p| [p.x, p.y, p.z]).map(|x| Json::Num((x as f32) as f64)).collect());
    Ok(Json::Obj(vec![
        ("positions".into(), flat(&pos)),
        ("normals".into(), flat(&nrm)),
        ("indices".into(), Json::Arr(tri.iter().flat_map(|t| t.iter().map(|&i| Json::Num(i as f64))).collect())),
        ("triangles".into(), Json::Num(tri.len() as f64)),
        ("points".into(), Json::Num(pos.len() as f64)),
    ]))
}
