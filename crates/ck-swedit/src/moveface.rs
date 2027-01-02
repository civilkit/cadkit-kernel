//! Move Face (a SolidWorks feature that pushes faces out or in along their normals, the neighbours following).
//!
//! The file records the feature's distance (`D1`) but we do not read the faces it names. The moved faces are found from
//! the body: they are planar faces of the cut before it whose edge with a face of an earlier feature lies inside the
//! material of the body before that cut (the neighbour was extended up to the moved face; where the face had stayed, its
//! edge would lie on the neighbour's own boundary). The cut is then read back with those faces at the place they had
//! before the move (`Cx::shift`), and a `moveFace` feature (offset mode: positive adds material) pushes them out by the
//! listed distance. Whether the move is right is decided by the checks on the whole history, as for every other step.

use crate::{classify, dim, draft, Class, Cx, Status, Step};
use ck_json::Obj;
use ck_ops::contain::{Containment, Loc};
use ck_recog::model::Kind;
use ck_sldprt::meta::SwFeature;
use ck_topo::body::FaceId;
use std::collections::HashMap;

/// How far surface `now` lies out of `was`, along the face's outward normal, when it is that surface offset: a plane along
/// its normal, a round wall by its radius (a hole that shrank moved out of its material).
fn offset(was: &Kind, now: &Kind) -> Option<f64> {
    let one_axis = |o: ck_geom::Vec3, a: ck_geom::Vec3, o2: ck_geom::Vec3, a2: ck_geom::Vec3| a.cross(a2).len() < 1e-7 && (o2 - o).cross(a).len() < 1e-6 * (1.0 + o.len());
    match (was, now) {
        (Kind::Plane { n, d }, Kind::Plane { n: n2, d: d2 }) => (n.dot(*n2) > 1.0 - 1e-9).then_some(d2 - d),
        (Kind::Cyl { o, a, r, convex }, Kind::Cyl { o: o2, a: a2, r: r2, convex: c2 }) if convex == c2 && one_axis(*o, *a, *o2, *a2) => Some(if *convex { r2 - r } else { r - r2 }),
        (Kind::Cone { o, a, r0, half, convex }, Kind::Cone { o: o2, a: a2, r0: r2, half: h2, convex: c2 }) if convex == c2 && one_axis(*o, *a, *o2, *a2) => {
            // (the same opening, the axis either way round; the radii at the first cone's origin)
            let (t, t2) = (half.tan(), h2.tan() * a.dot(*a2));
            let wider = r2 + (*o - *o2).dot(*a) * t2 - r0;
            ((t - t2).abs() < 1e-7).then(|| if *convex { wider } else { -wider } * half.cos())
        }
        _ => None,
    }
}

/// The step read from the file's own solids before and after it: the faces that lie on another surface after it, when each
/// is the surface it had moved out (or in) by the feature's distance. `None` where the file's solids show something else.
pub fn from_states(cx: &mut Cx, f: &SwFeature, keys: &[Option<(i64, i64)>], before: &HashMap<(i64, i64), Kind>) -> Option<String> {
    let d = dim(cx, f, "D1").filter(|d| d.abs() > 1e-9)?;
    let m = cx.m;
    let mut moved: Vec<(FaceId, Kind, f64)> = vec![];
    for &g in &m.faces {
        let Some(was) = keys.get(g.idx()).copied().flatten().and_then(|k| before.get(&k)) else { continue };
        if matches!(was, Kind::Other(_)) || crate::fastverify::same_surface(was, m.kind(g), 1e-6) {
            continue;
        }
        moved.push((g, was.clone(), offset(was, m.kind(g))?));
    }
    let by = moved.first()?.2;
    if (by.abs() - d.abs()).abs() > 1e-6 * (1.0 + d.abs()) || moved.iter().any(|x| (x.2 - by).abs() > 1e-6 * (1.0 + by.abs())) {
        return None;
    }
    let body = cx.sess.borrow_mut().rebuild(&cx.tree.feats).ok().and_then(|(b, _)| b)?;
    let mut names: Vec<String> = vec![];
    for (g, was, _) in &moved {
        let found = crate::later_draft::faces_before(m, *g, was, &body);
        if found.is_empty() {
            return None;
        }
        names.extend(found.into_iter().filter(|n| !names.contains(n)).collect::<Vec<_>>());
    }
    let id = cx.tree.ids.next();
    let arr = names.iter().map(|n| ck_json::Json::Str(n.clone())).collect::<Vec<_>>();
    cx.tree.push(Obj::new().put("type", "moveFace").put("id", id.as_str()).put("faces", ck_json::Json::Arr(arr)).put("mode", "offset").put("distance", crate::jn(d.abs() * by.signum())).build());
    Some(format!("{} face(s) moved {} by {:.4}", names.len(), if by > 0.0 { "out" } else { "in" }, d.abs()))
}

pub fn rebuild(cx: &mut Cx, f: &SwFeature, features: &[SwFeature], steps: &[Step], ranges: &mut [(usize, usize)], made: &mut HashMap<i64, (usize, usize)>, groups: &HashMap<i64, Vec<FaceId>>) -> Option<String> {
    let d = dim(cx, f, "D1")?;
    if !(d.abs() > 1e-9) {
        return None;
    }
    // the cut the move follows: the last step that emitted features
    let pi = (0..steps.len()).rev().find(|&i| steps[i].status == Status::Rebuilt && ranges[i].1 > ranges[i].0)?;
    let fp = features.iter().find(|x| x.id == steps[pi].sw_id)?;
    let Class::Extrude { cut: true } = classify(fp) else { return None };
    let faces = groups.get(&fp.id)?.clone();
    let (a, b) = ranges[pi];
    if b != cx.tree.feats.len() {
        return None;
    }
    let m = cx.m;
    // the body before the cut
    let before = cx.sess.borrow_mut().rebuild(&cx.tree.feats[..a]).ok().and_then(|(b, _)| b)?;
    let bc = Containment::new(&before, crate::TOL);
    let mut moved: Vec<FaceId> = vec![];
    for &g in &faces {
        if !matches!(m.kind(g), Kind::Plane { .. }) || cx.tags.get(g.idx()).is_none_or(|v| v.len() != 1) {
            continue;
        }
        let inside = m.edges(g).into_iter().any(|e| {
            let Some(h) = m.across(e, g) else { return false };
            matches!(m.kind(h), Kind::Plane { .. }) && cx.tags.get(h.idx()).is_some_and(|v| !v.is_empty() && v.iter().all(|t| t.0 < fp.id)) && bc.classify_point(m.mid(e), crate::TOL) == Loc::In
        });
        if inside {
            moved.push(g);
        }
    }
    if moved.is_empty() {
        return None;
    }
    // the cut again, with those faces where they were before the move
    let gone: Vec<String> = cx.tree.feats[a..b].iter().filter_map(|j| j.get_str("id").map(|s| format!("{s}."))).collect();
    let saved_feats: Vec<_> = cx.tree.feats.drain(a..).collect();
    let saved_names = cx.names.clone();
    cx.names.retain(|_, n| !gone.iter().any(|p| n.starts_with(p.as_str())));
    for &g in &moved {
        cx.shift.insert(g, d);
    }
    let r = draft::plain_or_drafted(cx, fp, &faces, true);
    cx.shift.clear();
    let restore = |cx: &mut Cx, feats: Vec<ck_json::Json>, names| {
        cx.tree.feats.truncate(a);
        cx.tree.feats.extend(feats);
        cx.names = names;
    };
    if r.is_err() {
        restore(cx, saved_feats, saved_names);
        return None;
    }
    let mut names: Vec<String> = vec![];
    for &g in &moved {
        match cx.lookup(g) {
            Some(n) if !names.contains(&n) => names.push(n),
            Some(_) => {}
            None => {
                restore(cx, saved_feats, saved_names);
                return None;
            }
        }
    }
    let end = cx.tree.feats.len();
    ranges[pi] = (a, end);
    made.insert(fp.id, (a, end));
    let id = cx.tree.ids.next();
    let arr = names.iter().map(|n| ck_json::Json::Str(n.clone())).collect::<Vec<_>>();
    cx.tree.feats.push(Obj::new().put("type", "moveFace").put("id", id.as_str()).put("faces", ck_json::Json::Arr(arr)).put("mode", "offset").put("distance", crate::jn(d)).build());
    Some(format!("{} face(s) of {} read back {:.4} short, pushed out by {:.4} (found from the body: the neighbours were extended)", moved.len(), fp.name, d, d))
}
