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
//! * `op`: `add` (default), `cut`, `newBody` (`body` names the lump), `intersect` as for the other solid features, or `surface`:
//!   the result is a sheet (in `surfaces`, named by the feature id), not a solid. An open cage (edges with one face:
//!   a panel) makes a sheet only; its open boundary is a crease. A solid op with an open cage is `subdInvalid`.
//! * `symmetry` (optional): `{plane, tolerance}` or `{origin: [x,y,z], normal: [x,y,z], tolerance}`. The cage holds
//!   one half; the kernel mirrors it (`ck_geom::subd::mirror_cage`) before converting. `plane` is any plane reference
//!   (`std`, a plane feature, a planar face), default the Y = 0 plane (`{"kind":"std","id":"xz"}`: car axes, X along
//!   the length, Z up). Points within `tolerance` (default 0.001 mm) of the plane are the seam: moved onto it and
//!   shared by both halves; they must be on open edges of the half. Creases and corners are mirrored.
//! * `thickness` (optional): `{t, side}` makes a solid panel from an open cage (the sheet): an inner skin fitted
//!   `t` from the sheet's limit surface along its normal, on the back of the faces (`side: "back"`, default) or the
//!   front, joined by a creased wall (`ck_geom::subd::thicken_cage`). `op` is then `add`, `cut` or `newBody`. The
//!   report gives the measured thickness range (`thicknessMin`, `thicknessMax`), not just `t`.
//! * `source` (optional, not read): where the cage came from, for the app's "Rebuild from sections"
//!   (`{kind: "sections", sections: [{sketch}], pointsPerSection, interpolate, spacing}`).
//!
//! Conversion (`ck_geom::subd::to_patches`): a quad whose four corners are regular smooth points gets the
//! exact limit surface (a bicubic B-spline patch), and so does one next to full creases or the open boundary whose
//! corners are regular for their tags (reflected control points); the quads next to an extraordinary point, a
//! semi-sharp edge or an irregular corner are approximated (least squares to limit points, G0 to their neighbours). The
//! result reports the measured deviation; it is never called exact unless every patch is.
//!
//! The payload is plain data (no references to other features), so a script or another front end can emit it as is: the
//! cage helpers in packages/part-model/src/subd.ts make and edit cages of this shape.
//!
//! * `cage.faceIds` (optional): a stable id per cage face (whole numbers, all different), carried through cage edits by
//!   the part-model helpers; `cage.nextFaceId` (optional) is the next id to give out and `cage.splitFrom` (optional,
//!   `[[child, parent], ...]`) records which face a split made each new face from (read by `refDiff`, not by the
//!   conversion).
//!
//! Faces are named `<id>.S<n>` without `faceIds` (`n` = quad of the converted level, in cage face order; with `symmetry`
//! the mirrored half's faces come after the given half's): an edit that adds or removes cage faces renumbers them.
//! With `faceIds` they are `<id>.S<key>.<sub>` ([`leaf_names`], [`face_keys`]): `key` is the cage face's id (`m<id>`
//! for its mirror image, `i<key>` for the inner skin of a `thickness`, `w<key>e<k>` for the wall quad along its corner
//! `k`'s open edge) and `sub` numbers the faces made from that cage face. Inserting a loop, deleting or extruding other
//! cage faces, or adding `symmetry` then leaves the names of the untouched faces as they were; changing `level` changes
//! `sub`. The regen result carries `subd: [{id, faces, exactFaces, maxDeviation,
//! normalDeviation, normalJumpDeg, level, cage}]` (`cage` is the whole cage, mirrored half included; with symmetry
//! also `halfFaces` and `seamPoints`; with `faceIds` also `faceKeys`, the key of each face of `cage`). `maxDeviation` is the parametric distance patch(u,v) to limit(u,v), which also
//! counts a sideways slide of the parametrisation; `normalDeviation` is its component along the patch normal, a
//! first-order estimate of the shape error.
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
use crate::GeomRef;
use ck_core::linalg::Frame;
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

/// The stable ids of a payload's cage faces, `cage.faceIds` (one whole number per face, all different), None when the
/// cage has none (the faces are then named by position, `<id>.S<n>`). `cage.nextFaceId`, when present, must be above
/// every id (the cage helpers keep it so that an id is never given out twice). `cage.splitFrom` is not read here.
pub fn face_ids_of(j: &Json, nfaces: usize) -> Result<Option<Vec<u32>>, FeatureError> {
    let hint = "cage.faceIds: one whole number per cage face, all different (the cage helpers in part-model keep them); leave it out to name faces by position";
    let Some(c) = j.get("cage") else { return Ok(None) };
    let ids = match c.get("faceIds") {
        None | Some(Json::Null) => return Ok(None),
        Some(Json::Arr(a)) => a,
        Some(_) => return Err(invalid("cage.faceIds is not a list", hint)),
    };
    if ids.len() != nfaces {
        return Err(invalid(format!("cage.faceIds has {} ids for {nfaces} faces", ids.len()), hint));
    }
    let mut out = Vec::with_capacity(ids.len());
    let mut seen = std::collections::HashSet::with_capacity(ids.len());
    for (i, x) in ids.iter().enumerate() {
        let n = x.as_usize().filter(|&n| n <= u32::MAX as usize).ok_or_else(|| invalid(format!("cage.faceIds[{i}] is {}, not a whole number", ck_json::to_string(x)), hint))? as u32;
        if !seen.insert(n) {
            return Err(invalid(format!("cage.faceIds gives id {n} to two faces"), hint));
        }
        out.push(n);
    }
    match c.get("nextFaceId") {
        None | Some(Json::Null) => {}
        Some(x) => {
            let n = x.as_usize().ok_or_else(|| invalid(format!("cage.nextFaceId is {}, not a whole number", ck_json::to_string(x)), hint))?;
            if let Some(&m) = out.iter().max() {
                if n <= m as usize {
                    return Err(invalid(format!("cage.nextFaceId {n} is not above the largest face id {m}"), "nextFaceId is the next id to give out: above every id in faceIds"));
                }
            }
        }
    }
    Ok(Some(out))
}

/// The key of every face of the converted cage, from the ids of the given cage's faces: the id itself (`7`); `m7` for
/// the mirror image of face 7 (`symmetry`); with `thickness`, `i7` / `im7` for the inner skin's copy and `w7e2` for the
/// wall quad along corner 2's (open) edge of face 7. `sheet` is the whole sheet: the given faces, then their mirror
/// images when `mirrored` (`ck_geom::subd::mirror_cage` keeps that order); `thick`: the cage was thickened.
pub fn face_keys(ids: &[u32], mirrored: bool, sheet: &Cage, thick: bool) -> Vec<String> {
    let mut keys: Vec<String> = ids.iter().map(|x| x.to_string()).collect();
    if mirrored {
        keys.extend(ids.iter().map(|x| format!("m{x}")));
    }
    if thick {
        let n = keys.len();
        for k in 0..n {
            keys.push(format!("i{}", keys[k]));
        }
        // the wall quads, in the order thicken_cage adds them: per sheet face, per corner whose edge is open
        if let Ok(m) = subd::Mesh::from_cage(sheet) {
            for (j, face) in sheet.f.iter().enumerate() {
                for c in 0..face.len() {
                    let (a, b) = (face[c], face[(c + 1) % face.len()]);
                    if m.edge_index(a, b).is_some_and(|e| m.ef[e as usize][1] == u32::MAX) {
                        keys.push(format!("w{}e{c}", keys[j]));
                    }
                }
            }
        }
    }
    keys
}

/// The name of every converted face (the leaves of `cage` at `level`), in leaf order. Without keys: `S<n>`, `n` the
/// leaf's position (the names of a cage without `faceIds`). With keys (one per face of `cage`): `S<key>.<sub>`, where
/// `sub` numbers the faces made from that cage face, in the order of their quads at the converted level (child `k`
/// of a quad at corner `k`, level by level; an n-gon's corner quads first), the refined faces round an extraordinary
/// point after the quad they refine. A face keeps its name as long as its cage face keeps its id, the level is the same
/// and the faces round it keep their corner counts and creases.
pub fn leaf_names(cage: &Cage, level: u32, l: &subd::Leaves, keys: Option<&[String]>) -> Vec<String> {
    let Some(keys) = keys.filter(|k| k.len() == cage.f.len()) else { return (0..l.leaves.len()).map(|i| format!("S{i}")).collect() };
    // first level-1 quad of each cage face: child k of face f is face fstart[f] + k of the next level
    let mut start = Vec::with_capacity(cage.f.len() + 1);
    start.push(0usize);
    for f in &cage.f {
        start.push(start.last().unwrap() + f.len());
    }
    let per = 4usize.pow(level.saturating_sub(1));
    let mut order: Vec<(usize, usize, usize)> = l
        .leaves
        .iter()
        .enumerate()
        .map(|(i, lf)| {
            let b = lf.base as usize;
            let ci = start.partition_point(|&s| s <= b / per) - 1;
            (ci, b - start[ci] * per, i)
        })
        .collect();
    order.sort_unstable();
    let mut names = vec![String::new(); l.leaves.len()];
    let mut sub = 0usize;
    for (k, &(ci, _, i)) in order.iter().enumerate() {
        if k > 0 && order[k - 1].0 != ci {
            sub = 0;
        }
        names[i] = format!("S{}.{sub}", keys[ci]);
        sub += 1;
    }
    names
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
    // faces that all point inwards (consistently): convert the reversed cage (the same surface, turned outwards).
    // An open cage (a sheet) keeps the side its faces give: it has no inside.
    if !l.base.is_open() && leaves_volume(&l) < 0.0 {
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

/// The B-rep of the leaves: one B-spline face per leaf. Where a coarse leaf meets two finer ones, its side is split
/// into two edges (the halves of the same exact cubic). A closed cage gives a closed shell (checked: positive volume);
/// an open cage a sheet whose boundary edges have one coedge each, oriented as the cage faces.
pub fn body_from(id: &str, l: &subd::Leaves) -> Result<Body, FeatureError> {
    body_named(id, l, None)
}

/// [`body_from`] with the faces named `names` (one per leaf, from [`leaf_names`]); None: `S<n>`.
pub fn body_named(id: &str, l: &subd::Leaves, names: Option<&[String]>) -> Result<Body, FeatureError> {
    let m = &l.base;
    let open = m.is_open();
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
        let face = body.add_face(shell, Surface::BSpline(Box::new(s)), true, FaceName::other(id, &names.and_then(|n| n.get(i)).cloned().unwrap_or_else(|| format!("S{i}"))));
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
    if open {
        return Ok(body);
    }
    // the faces follow the cage's orientation, which is consistent (checked) and outwards (above)
    let vol = leaves_volume(l);
    if !(vol > 0.0) {
        return Err(invalid(format!("the converted solid has volume {vol}"), "check that the cage faces point outwards and do not cross"));
    }
    Ok(body)
}

/// Whether a `subd` payload asks for a sheet (`op: "surface"`).
pub fn is_surface(f: &Feature) -> bool {
    f.raw.get_str("op") == Some("surface")
}

/// Default tolerance of the symmetry seam, mm.
pub const SEAM_TOL: f64 = 1e-3;

/// The symmetry plane of a payload, `(origin, normal, tolerance)`; None without `symmetry`. `plane` references are
/// turned into frames by `frame_of` (the regen state's planes and faces; None in stateless requests, where only `std`
/// planes and `origin` / `normal` are read).
pub fn symmetry_of(j: &Json, frame_of: &dyn Fn(&GeomRef) -> Option<Frame>) -> Result<Option<(Vec3, Vec3, f64)>, FeatureError> {
    let hint = "symmetry: {plane: {kind: std, id: xz}, tolerance: 0.001} or {origin: [x,y,z], normal: [x,y,z]}";
    let s = match j.get("symmetry") {
        None | Some(Json::Null) | Some(Json::Bool(false)) => return Ok(None),
        Some(s) => s,
    };
    let tol = match s.get("tolerance") {
        None | Some(Json::Null) => SEAM_TOL,
        Some(t) => t.as_f64().filter(|t| t.is_finite() && *t >= 0.0).ok_or_else(|| invalid("symmetry.tolerance is not a number of 0 or more", hint))?,
    };
    let v3 = |k: &str| s.get(k).and_then(|x| x.as_vec3()).filter(|a| a.iter().all(|x| x.is_finite())).map(Vec3::from_array);
    let (o, n) = if s.get("origin").is_some() || s.get("normal").is_some() {
        let (Some(o), Some(n)) = (v3("origin"), v3("normal")) else { return Err(invalid("symmetry.origin and symmetry.normal must both be [x,y,z]", hint)) };
        (o, n)
    } else {
        let fr = match s.get("plane") {
            None | Some(Json::Null) => crate::StdPlane::Xz.frame(),
            Some(p) => {
                let r = GeomRef::from_json(p).ok_or_else(|| invalid("symmetry.plane is not a plane reference", hint))?;
                match &r {
                    GeomRef::Std(sp) => sp.frame(),
                    _ => frame_of(&r).ok_or_else(|| invalid(format!("symmetry.plane {} was not found (a std plane, a plane feature or a planar face)", ck_json::to_string(p)), hint))?,
                }
            }
        };
        (fr.o, fr.z)
    };
    let n = n.try_normalize().ok_or_else(|| invalid("the symmetry normal is zero", hint))?;
    Ok(Some((o, n, tol)))
}

/// `thickness: {t, side}` (`side` `back`, the default, or `front`): `(t, back)`; None without it.
pub fn thickness_of(j: &Json) -> Result<Option<(f64, bool)>, FeatureError> {
    let hint = "thickness: {t: 1.5, side: back | front}";
    let th = match j.get("thickness") {
        None | Some(Json::Null) => return Ok(None),
        Some(x) => x,
    };
    let t = th.get_f64("t").filter(|t| t.is_finite() && *t > 0.0).ok_or_else(|| invalid("thickness.t is not a number above 0", hint))?;
    let back = match th.get_str("side").unwrap_or("back") {
        "back" => true,
        "front" => false,
        s => return Err(invalid(format!("thickness.side {s:?}"), hint)),
    };
    Ok(Some((t, back)))
}

/// The whole cage: the payload's cage, mirrored when it has `symmetry`. Returns it with the mirror data.
pub fn whole_cage(j: &Json, frame_of: &dyn Fn(&GeomRef) -> Option<Frame>) -> Result<(Cage, Option<subd::Mirrored>), FeatureError> {
    let cage = parse_cage(j)?;
    match symmetry_of(j, frame_of)? {
        None => Ok((cage, None)),
        Some((o, n, tol)) => {
            let m = subd::mirror_cage(&cage, o, n, tol).map_err(|e| invalid(e, "the cage holds one half: every point on one side of the plane or on it, the points on the plane along its open edge"))?;
            Ok((m.cage.clone(), Some(m)))
        }
    }
}

/// Convert the payload's (whole) cage; returns the leaves and the report for the regen result (put there by the caller
/// once the feature has succeeded). `solid`: an open cage without `thickness` is refused before any conversion.
fn convert(br: &super::Brep, state: &RegenState, f: &Feature, solid: bool) -> Result<(subd::Leaves, Json, Vec<String>), FeatureError> {
    let (sheet, mirrored) = whole_cage(&f.raw, &|r| super::pattern::plane_frame(br, state, r))?;
    let ids = face_ids_of(&f.raw, mirrored.as_ref().map_or(sheet.f.len(), |m| m.half_faces))?;
    let thick = thickness_of(&f.raw)?;
    if thick.is_some() && is_surface(f) {
        return Err(invalid("thickness makes a solid, and op surface makes a sheet", "use op add, cut or newBody with thickness, or leave thickness out for a sheet"));
    }
    if solid && thick.is_none() && subd::Mesh::from_cage(&sheet).map_err(|e| invalid(e, "every edge of the cage needs one or two faces running opposite ways along it"))?.is_open() {
        return Err(invalid(
            "the cage is open (an edge has one face): for a solid, check that the cage is closed and every edge has two faces running opposite ways",
            "an open cage makes a sheet: op surface, or set thickness (a solid needs a closed cage)",
        ));
    }
    let thick = match thick {
        None => None,
        Some((t, back)) => Some(subd::thicken_cage(&sheet, t, back).map_err(|e| invalid(e, "thickness needs an open cage (a sheet) that bends more gently than the thickness"))?),
    };
    let cage = thick.as_ref().map_or_else(|| sheet.clone(), |th| th.cage.clone());
    let level = f.raw.get("level").map(|l| l.as_f64().unwrap_or(f64::NAN)).unwrap_or(1.0);
    if !(level.fract() == 0.0 && (1.0..=4.0).contains(&level)) {
        return Err(invalid("level is a whole number from 1 to 4", "1 is usually enough; 2 halves the approximated regions"));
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
    let keys = ids.as_ref().map(|ids| face_keys(ids, mirrored.is_some(), &sheet, thick.is_some()));
    let names = leaf_names(&cage, level as u32, &p, keys.as_deref());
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
        ("normalDeviation".into(), Json::Num(p.max_normal_deviation)),
        ("normalJumpDeg".into(), Json::Num(p.max_normal_jump_deg)),
    ];
    if p.base.is_open() {
        rep.push(("open".into(), Json::Bool(true)));
    }
    if let Some(m) = &mirrored {
        rep.push(("halfFaces".into(), Json::Num(m.half_faces as f64)));
        rep.push(("seamPoints".into(), Json::Arr(m.seam.iter().map(|&x| Json::Num(x as f64)).collect())));
    }
    if let Some(w) = p.worst_leaf {
        rep.push(("worstFace".into(), Json::Str(format!("{}.{}", f.id, names[w]))));
    }
    if p.sharpness_left {
        rep.push(("note".into(), Json::Str("semi-sharp edges are still sharp at this level; their faces are approximated (raise the level)".into())));
    }
    if let Some(th) = &thick {
        rep.push(("thickness".into(), Json::Num(thickness_of(&f.raw)?.map_or(0.0, |x| x.0))));
        rep.push(("thicknessMin".into(), Json::Num(th.min)));
        rep.push(("thicknessMax".into(), Json::Num(th.max)));
        rep.push(("thicknessSamples".into(), Json::Num(th.samples as f64)));
        rep.push(("innerFitResidual".into(), Json::Num(th.residual)));
        rep.push(("skinFaces".into(), Json::Num(th.skin_faces as f64)));
    }
    // the sheet's cage (mirrored when symmetric): what is edited; the thickened closed cage is derived from it
    rep.push(("cage".into(), cage_json(&sheet)));
    // with faceIds: the key of each face of that cage (`7`, `m7`), the `<key>` of its faces' names `<id>.S<key>.<sub>`
    if let Some(k) = &keys {
        rep.push(("faceKeys".into(), Json::Arr(k[..sheet.f.len()].iter().map(|x| Json::Str(x.clone())).collect())));
    }
    Ok((p, Json::Obj(rep), names))
}

pub fn exec_subd(br: &super::Brep, state: &mut RegenState, f: &Feature) -> Result<Tool, FeatureError> {
    let combine = Combine::of(super::op(&f.raw));
    if combine.needs_body() && br.body.is_none() {
        return Err(crate::messages::no_body());
    }
    let (p, rep, names) = convert(br, state, f, true)?;
    let body = body_named(&f.id, &p, Some(&names))?;
    state.result.put_subd(&f.id, rep);
    Ok(Tool { body, combine, recipe: None })
}

/// `op: "surface"`: the converted cage as a sheet in `surfaces` (open or closed), not combined with the body.
pub fn exec_subd_surface(br: &mut super::Brep, state: &mut RegenState, f: &Feature) -> Result<(), FeatureError> {
    let (p, rep, names) = convert(br, state, f, false)?;
    let body = body_named(&f.id, &p, Some(&names))?;
    state.result.put_subd(&f.id, rep);
    br.surfs.retain(|(id, _)| id != &f.id);
    br.surfs.push((f.id.clone(), body));
    Ok(())
}

/// Most triangles a `subdMesh` reply may hold.
pub const MAX_MESH_TRIANGLES: usize = 4_000_000;

/// `{type:"subdMesh", cage, creases?, corners?, symmetry?, steps?}` (stateless; `symmetry` as in the feature, with a
/// `std` plane or `origin` / `normal`): the limit surface of a cage as a plain triangle
/// mesh, straight from subdivision, with no B-rep: `steps` (default 3, 1..6) Catmull-Clark steps, every point moved to
/// its limit position, normals averaged from the triangles round each point. For drawing a cage while it is edited; the
/// `subd` feature makes the B-rep. Reply `{positions:[x,y,z,..], normals:[..], indices:[a,b,c,..], triangles, points}`.
pub fn mesh_reply(msg: &Json) -> Result<Json, String> {
    let (cage, _) = whole_cage(msg, &|_| None).map_err(|e| e.describe())?;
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
