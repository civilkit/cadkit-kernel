//! Drafts made after the fact: a `Draft` feature that tilts planar faces of earlier features about a neutral plane.
//!
//! The faces carry the tag of the feature that made them, not the draft's, and stand tilted on the final body. They are
//! found as planar faces of earlier features whose normal makes the draft's angle with a principal axis (the pull
//! direction) and that meet a plane normal to that axis along an edge (the neutral plane: the face turns about that
//! edge). Read back, the earlier feature sees the face as it was (straight, through the same edge); the draft step
//! then tilts it again.

use crate::{Cx, Status};
use ck_geom::Vec3;
use ck_recog::model::{comp, Kind, Model};
use ck_sldprt::meta::SwFeature;
use ck_topo::body::FaceId;
use std::collections::HashMap;

/// The plane the faces of a draft turn about: a flat face of the solid, or, where no flat face lies at that height (the
/// file's draft names a plane of its own, or the face was cut away since), a plane by itself (normal, distance).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Neutral {
    Face(FaceId),
    Level(Vec3, f64),
}

impl Neutral {
    /// The surface of the neutral plane on the solid `m`.
    fn kind(&self, m: &Model) -> Kind {
        match *self {
            Neutral::Face(f) => m.kind(f).clone(),
            Neutral::Level(n, d) => Kind::Plane { n, d },
        }
    }

    fn same(&self, o: &Neutral) -> bool {
        match (self, o) {
            (Neutral::Level(n, d), Neutral::Level(n2, d2)) => n.cross(*n2).len() < 1e-7 && (d - d2 * n.dot(*n2)).abs() < 1e-6 * (1.0 + d.abs()),
            _ => self == o,
        }
    }
}

/// One face a later draft tilted.
#[derive(Debug, Clone)]
pub struct Later {
    pub face: FaceId,
    /// Position and id of the draft feature in the file's list, its angle in degrees (as the file lists it).
    pub pos: usize,
    pub feat: i64,
    pub angle: f64,
    /// The neutral plane the draft face meets (a cap normal to the pull direction).
    pub neutral: Neutral,
    /// The face as it was before the draft.
    pub before: Kind,
}

pub fn is_draft(f: &SwFeature) -> bool {
    f.kind == "Draft" || f.kind == "DraftXpert" || f.name.starts_with("Draft")
}

/// The draft angle of a feature, degrees.
pub fn angle(f: &SwFeature) -> Option<f64> {
    f.dims.iter().find(|d| d.name == "D1").and_then(|d| d.value).filter(|a| a.abs() > 1e-6 && a.abs() < 89.0)
}

/// Faces tilted by later drafts, with the neutral plane of choice number `variant` for each (they are tried in order of
/// their level along the pull axis; the first has the draft face turn about the lowest one).
pub fn find(m: &Model, tags: &[Vec<(i64, i64)>], features: &[SwFeature], variant: usize) -> Vec<Later> {
    candidates(m, tags, features).into_iter().filter_map(|(l, cands)| cands.get(variant.min(cands.len().saturating_sub(1))).cloned().map(|(h, before)| Later { neutral: Neutral::Face(h), before, ..l })).collect()
}

/// The largest number of neutral planes any face of any draft can turn about.
pub fn variants(m: &Model, tags: &[Vec<(i64, i64)>], features: &[SwFeature]) -> usize {
    candidates(m, tags, features).iter().map(|c| c.1.len()).max().unwrap_or(0)
}

fn candidates(m: &Model, tags: &[Vec<(i64, i64)>], features: &[SwFeature]) -> Vec<(Later, Vec<(FaceId, Kind)>)> {
    let pos: HashMap<i64, usize> = features.iter().enumerate().map(|(i, f)| (f.id, i)).collect();
    let mut out: Vec<Vec<(Later, Vec<(FaceId, Kind)>)>> = vec![];
    // The faces a later draft tilted, as they were before it: a draft made earlier turned about a neutral plane that the later
    // draft may have tilted in its turn, so drafts are read latest first and an earlier one sees those faces straightened.
    let mut undone: HashMap<FaceId, Kind> = HashMap::new();
    // faces whose plane before the draft the file's own solid of that time gave (see `oracle`)
    let mut settled: std::collections::HashSet<FaceId> = Default::default();
    let drafts: Vec<(usize, &SwFeature)> = features.iter().enumerate().filter(|(_, f)| is_draft(f)).collect();
    for &(pd, d) in drafts.iter().rev() {
        let mut found = vec![];
        let Some(a) = angle(d) else { continue };
        let sin = a.abs().to_radians().sin();
        // the file's solids before and after the draft, where the file keeps them and they show the draft at work (asked
        // for the first face that may be the draft's: each is a full build of the part at that state, and a draft none of
        // whose faces is of an earlier feature needs neither)
        let mut known: Option<bool> = None;
        let later_only = |g: FaceId| tags.get(g.idx()).is_some_and(|v| !v.is_empty() && v.iter().all(|t| pos.get(&t.0).is_none_or(|&p| p > pd)));
        for &g in &m.faces {
            // (a face a later draft tilted is that draft's: an earlier draft of the same angle does not tilt it again)
            if undone.contains_key(&g) {
                continue;
            }
            let Kind::Plane { n, d: dn } = m.kind(g).clone() else { continue };
            let Some(ts) = tags.get(g.idx()).filter(|v| !v.is_empty()) else { continue };
            // a face of the draft's own would have been tilted by it; this is for faces of earlier features alone
            if !ts.iter().all(|t| pos.get(&t.0).is_some_and(|&p| p < pd)) {
                continue;
            }
            for i in 0..3 {
                let sg = comp(n, i);
                if (sg.abs() - sin).abs() > 1e-6 {
                    continue;
                }
                let mut e = Vec3::ZERO;
                match i {
                    0 => e.x = 1.0,
                    1 => e.y = 1.0,
                    _ => e.z = 1.0,
                }
                // the neutral plane: a cap normal to the pull axis that this face meets, directly or through a face a
                // later feature made (a blend at the foot of the wall)
                let mut caps: Vec<(FaceId, f64)> = vec![];
                let is_cap = |h: FaceId| match undone.get(&h).unwrap_or_else(|| m.kind(h)) {
                    Kind::Plane { n: nh, d } if nh.dot(e).abs() > 1.0 - 1e-9 => Some(d * nh.dot(e)),
                    _ => None,
                };
                for ed in m.edges(g) {
                    let Some(h) = m.across(ed, g) else { continue };
                    if let Some(l) = is_cap(h) {
                        caps.push((h, l));
                    } else if later_only(h) {
                        for ed2 in m.edges(h) {
                            if let Some(h2) = m.across(ed2, h) {
                                if let Some(l) = is_cap(h2) {
                                    caps.push((h2, l));
                                }
                            }
                        }
                    }
                }
                caps.sort_by(|x, y| x.1.total_cmp(&y.1));
                caps.dedup_by(|x, y| (x.1 - y.1).abs() < 1e-6);
                if caps.is_empty() {
                    continue;
                }
                let c = (1.0 - sg * sg).sqrt();
                let list: Vec<(FaceId, Kind)> = caps
                    .iter()
                    .map(|&(h, l)| {
                        // the face's plane through the line it makes with the neutral plane, straightened
                        let nperp = (n - e * sg).normalize();
                        (h, Kind::Plane { n: nperp, d: (dn - sg * l) / c })
                    })
                    .collect();
                // the file's own solid before the draft: a face that lay on the same plane then was not tilted by this draft
                // (an earlier feature made it at that angle), and of the planes the face can have turned from, the one it
                // lay on then is the one
                let mut list = list;
                if let Some(Some(was)) = if *known.get_or_insert_with(|| crate::oracle::tilts(m, d.id)) { crate::oracle::plane_before(m, d.id, g) } else { None } {
                    if crate::oracle::same_plane(was, (n, dn)) {
                        break;
                    }
                    match list.iter().position(|(_, k)| matches!(k, Kind::Plane { n: nk, d: dk } if crate::oracle::same_plane(was, (*nk, *dk)))) {
                        Some(k) => {
                            let item = list.remove(k);
                            list.insert(0, item);
                        }
                        // (no cap of the final body is the plane it turned about: the earlier features still see the face
                        // as the file had it; the draft step then has no neutral face that gives it and stops the read)
                        None => list.insert(0, (list[0].0, Kind::Plane { n: was.0, d: was.1 })),
                    }
                    settled.insert(g);
                }
                let l0 = Later { face: g, pos: pd, feat: d.id, angle: a, neutral: Neutral::Face(list[0].0), before: list[0].1.clone() };
                found.push((l0, list));
                break;
            }
        }
        // one SolidWorks draft has one neutral plane: the level most of its faces can turn about comes first in every
        // face's list (a face's own first candidate, a floor of a later hole it happens to meet, is not that plane)
        if found.len() > 1 {
            let mut levels: Vec<(f64, usize)> = vec![];
            for (_, list) in &found {
                for &(h, _) in list {
                    let lv = match m.kind(h) {
                        Kind::Plane { n, d } => d * n.dot(Vec3::new(n.x.signum(), n.y.signum(), n.z.signum())),
                        _ => continue,
                    };
                    match levels.iter_mut().find(|x| (x.0 - lv).abs() < 1e-6) {
                        Some(x) => x.1 += 1,
                        None => levels.push((lv, 1)),
                    }
                }
            }
            if let Some(&(best, count)) = levels.iter().max_by_key(|x| x.1) {
                if count > 1 {
                    for (l, list) in found.iter_mut() {
                        if settled.contains(&l.face) {
                            continue;
                        }
                        let at = |h: FaceId| match m.kind(h) {
                            Kind::Plane { n, d } => ((d * n.dot(Vec3::new(n.x.signum(), n.y.signum(), n.z.signum()))) - best).abs() < 1e-6,
                            _ => false,
                        };
                        if let Some(k) = list.iter().position(|&(h, _)| at(h)) {
                            if k > 0 {
                                let item = list.remove(k);
                                list.insert(0, item);
                                l.neutral = Neutral::Face(list[0].0);
                                l.before = list[0].1.clone();
                            }
                        }
                    }
                }
            }
        }
        for (l, list) in &found {
            undone.entry(l.face).or_insert_with(|| list[0].1.clone());
        }
        out.push(found);
    }
    // in the order of the file's list, as before
    out.into_iter().rev().flatten().collect()
}

/// The draft step: the faces the file's draft feature tilted, tilted again about the cap they turn about.
pub fn rebuild(cx: &mut Cx, f: &SwFeature) -> Result<(String, Status), String> {
    let mine: Vec<Later> = cx.later.iter().filter(|l| l.feat == f.id).cloned().collect();
    if mine.is_empty() {
        return Ok(("no face of earlier features is tilted by its angle".into(), Status::Skipped));
    }
    // a face that stands tilted already in the document rebuilt so far (its feature was read back on the tilted face:
    // the floor of a slab cut, a drafted extrude) is left out, face by face: the draft adds nothing for it
    let total = mine.len();
    let mine: Vec<Later> = match cx.sess.borrow_mut().rebuild(&cx.tree.feats).ok().and_then(|(b, _)| b) {
        Some(b) => {
            let mb = Model::new(&b);
            mine.into_iter().filter(|l| !mb.faces.iter().any(|&h| same_face(cx.m, l.face, &mb, h))).collect()
        }
        None => mine,
    };
    if mine.is_empty() {
        return Ok((format!("{total} face(s) stand tilted already (the draft is part of their features)"), Status::Rebuilt));
    }
    let name_of = |cx: &Cx, g: FaceId| cx.lookup(g).ok_or_else(|| format!("face {} has no name in the rebuilt document", cx.m.b.face_id_str(g)));
    // faces sharing a neutral cap and an angle go in one draft
    let mut groups: Vec<(Neutral, f64, Vec<FaceId>)> = vec![];
    for l in &mine {
        match groups.iter_mut().find(|g| g.0.same(&l.neutral) && (g.1 - l.angle).abs() < 1e-6) {
            Some(g) => g.2.push(l.face),
            None => groups.push((l.neutral, l.angle, vec![l.face])),
        }
    }
    let mut note = String::new();
    for (neutral, a, faces) in groups {
        // the names the rebuilt document gives the faces may not single them out: a cap the body holds only as pieces
        // `<name>~k` (a profile with several outer loops, a cap its own sketch's holes split), sides the profile did not
        // touch (all `<id>.S.e1`), a pattern copy's name the kernel does not keep. The face the draft tilts is found by
        // its geometry on the body before the draft: the rebuilt faces on the plane the file's face had before the
        // draft that contain its points, named exactly; a face no rebuilt face matches keeps its name. The neutral is
        // a plane: any named rebuilt face on it serves.
        let body = cx.sess.borrow_mut().rebuild(&cx.tree.feats).ok().and_then(|(b, _)| b);
        // the faces stand tilted already (the extrude that made them was read back with this draft built in): nothing
        // to add for them
        if let Some(b) = &body {
            let mb = Model::new(b);
            if faces.iter().all(|&g| mb.faces.iter().any(|&h| same_face(cx.m, g, &mb, h))) {
                if note.is_empty() {
                    note = format!("{} face(s) stand tilted already (the draft is part of their extrude)", faces.len());
                }
                continue;
            }
        }
        let on_plane = |b: &ck_topo::body::Body| -> Option<String> {
            let mb = Model::new(b);
            let want = neutral.kind(cx.m);
            mb.faces.iter().find(|&&h| crate::fastverify::same_surface(&want, mb.kind(h), 1e-6)).map(|&h| b.face_id_str(h))
        };
        let nn = match neutral {
            Neutral::Level(..) => None,
            Neutral::Face(h) => Some(match (name_of(cx, h), &body) {
                // (a named neutral the body holds only as pieces `<name>~k`: any face on its plane)
                (Ok(n), Some(b)) if b.find_face(&n).is_none() => on_plane(b).unwrap_or(n),
                (Ok(n), _) => n,
                (Err(e), Some(b)) => on_plane(b).ok_or(e)?,
                (Err(e), None) => return Err(e),
            }),
        };
        let mut names: Vec<ck_json::Json> = vec![];
        for &g in &faces {
            let found: Vec<ck_json::Json> = match (&body, mine.iter().find(|l| l.face == g)) {
                (Some(b), Some(l)) => faces_before(cx.m, g, &l.before, b).into_iter().map(ck_json::Json::Str).collect(),
                _ => vec![],
            };
            if found.is_empty() {
                // (a name the rebuilt body does not hold and no face where the file's face stood: the face is not in
                // the rebuilt document, an earlier step did not make it; said as such)
                let nm = name_of(cx, g)?;
                if body.as_ref().is_some_and(|b| b.find_face(&nm).is_none() && !b.face_ids().any(|h| b.face_id_str(h).split('~').next() == Some(nm.as_str()))) {
                    return Err(format!("face {} ({nm}) is not in the rebuilt document: no face on the plane it had before the draft, and no face of that name", cx.m.b.face_id_str(g)));
                }
                names.push(ck_json::Json::Str(nm));
            } else {
                names.extend(found);
            }
        }
        names.dedup();
        let first = cx.tree.feats.len();
        let ids0 = cx.tree.ids.0;
        let mut done = false;
        // (what the kernel said of each sign, for the step's note)
        let mut why: Vec<String> = vec![];
        for sign in [1.0, -1.0] {
            cx.tree.feats.truncate(first);
            cx.tree.ids.0 = ids0;
            let at = match (&nn, neutral) {
                (None, Neutral::Level(n, d)) => cx.frame(n, n * d).plane,
                (n, _) => ck_json::Obj::new().put("kind", "face").put("id", n.as_deref().unwrap_or_default()).build(),
            };
            let id = cx.tree.ids.next();
            let o = ck_json::Obj::new()
                .put("type", "draft")
                .put("id", id.as_str())
                .put("neutral", at)
                .put("faces", ck_json::Json::Arr(names.clone()))
                .put("angle", ck_recog::emit::n(sign * a))
                .build();
            cx.tree.push(o);
            let built = cx.sess.borrow_mut().rebuild(&cx.tree.feats);
            let ok = match built {
                Ok((Some(b), errs)) if errs.is_empty() => {
                    let mb = Model::new(&b);
                    let off = faces.iter().filter(|&&g| !mb.faces.iter().any(|&h| same_face(cx.m, g, &mb, h))).count();
                    if off > 0 {
                        why.push(format!("{off} of {} face(s) elsewhere", faces.len()));
                    }
                    off == 0
                }
                Ok(_) => {
                    why.push(cx.sess.borrow().error_details().join(", "));
                    false
                }
                Err(e) => {
                    why.push(e);
                    false
                }
            };
            if ok {
                done = true;
                let about = match (&nn, neutral) {
                    (None, Neutral::Level(n, d)) => format!("the plane at {d:.4} along ({:.4}, {:.4}, {:.4}), no flat face lies there", n.x, n.y, n.z),
                    (n, _) => format!("the cap {}", n.as_deref().unwrap_or_default()),
                };
                if !note.is_empty() {
                    note.push_str("; ");
                }
                note.push_str(&format!("{} face(s) tilted {:.4} deg about {about}", faces.len(), sign * a));
                break;
            }
        }
        if !done {
            cx.tree.feats.truncate(first);
            why.dedup();
            return Err(format!("the draft does not give the file's faces (either sign): {}", why.join("; ")));
        }
    }
    Ok((note, Status::Rebuilt))
}

/// The faces of the rebuilt body `b` that are face `g` of the file's solid `m` as it was before the feature being read moved
/// it: those on the surface it had (`before`) that hold the most of its points, carried back onto that surface (a piece that
/// meets the face only along a cut, the other side of a split, holds just the points on the cut).
pub fn faces_before(m: &Model, g: FaceId, before: &Kind, b: &ck_topo::body::Body) -> Vec<String> {
    let mb = Model::new(b);
    let pts = crate::face_points(m, g);
    let round = |p: Vec3, o: Vec3, a: Vec3, r: f64| {
        let q = o + a * (p - o).dot(a);
        let v = p - q;
        if v.len() > 1e-12 {
            q + v * (r / v.len())
        } else {
            p
        }
    };
    let on = |p: Vec3| match before {
        Kind::Plane { n, d } => p - *n * (n.dot(p) - *d),
        // (radially back)
        Kind::Cyl { o, a, r, .. } => round(p, *o, *a, *r),
        Kind::Cone { o, a, r0, half, .. } => round(p, *o, *a, r0 + (p - *o).dot(*a) * half.tan()),
        _ => p,
    };
    let hits: Vec<(FaceId, usize)> = mb
        .faces
        .iter()
        .filter(|&&h| crate::fastverify::same_surface(before, mb.kind(h), 1e-6))
        .map(|&h| (h, pts.iter().filter(|&&p| !matches!(ck_ops::boolean::classify::point_in_face(b, h, on(p), 1e-6), ck_ops::boolean::classify::Where::Out)).count()))
        .filter(|x| x.1 > 0)
        .collect();
    let most = hits.iter().map(|x| x.1).max().unwrap_or(0);
    hits.into_iter().filter(|x| x.1 == most).map(|x| b.face_id_str(x.0)).collect()
}

/// Face `g` of the file's body lies on rebuilt face `h`'s surface: the same analytic surface, or for free-form faces (a
/// drafted extruded ellipse or spline, which both sides only approximate) every point of `g` within 1e-5 of the size of
/// the part from `h`'s surface.
fn same_face(m: &Model, g: FaceId, mb: &Model, h: FaceId) -> bool {
    match (m.kind(g), mb.kind(h)) {
        (Kind::Other(_), Kind::Other(_)) => {
            let pts = crate::face_points(m, g);
            let size = 1.0 + pts.iter().map(|p| p.len()).fold(0.0, f64::max);
            let s = &mb.b.face(h).surface;
            !pts.is_empty() && pts.iter().all(|&p| s.distance(p) < 1e-5 * size)
        }
        (a, b) => crate::fastverify::same_surface(a, b, 1e-6),
    }
}

/// The plane `k` carried by `x` (a plane kind; other kinds as they are).
fn plane_img(k: &Kind, x: &ck_core::xform::Xform) -> Kind {
    match k {
        Kind::Plane { n, d } => {
            let n2 = x.apply_vec(*n).normalize();
            Kind::Plane { n: n2, d: n2.dot(x.apply_point(*n * *d)) }
        }
        k => k.clone(),
    }
}

/// A pattern or mirror made after a draft copies the faces the draft tilted, tilted: the copies carry the pattern's
/// tag only, so no later draft step accounts for them, and our pattern repeats the seed features' tools (a draft has
/// none), giving the copies straight. Right after the pattern, the copies are tilted again by a draft of their own
/// about the image of the seed's neutral plane (faces found on the rebuilt body by geometry, as in [`rebuild`]). A
/// copy the rebuilt body has already, or a draft that does not give the copies, adds nothing.
pub fn after_pattern(cx: &mut Cx, pat_pos: usize, fp: &[FaceId], xs: &[ck_core::xform::Xform]) -> Option<String> {
    use crate::fastverify::same_surface;
    // (copy, draft feature, angle, image of the neutral plane, image of the plane the seed had before the draft)
    let mut want: Vec<(FaceId, i64, f64, Kind, Kind)> = vec![];
    for &p in fp {
        let kp = cx.m.kind(p).clone();
        if !matches!(kp, Kind::Plane { .. }) || cx.later.iter().any(|l| l.face == p) {
            continue;
        }
        'seeds: for l in cx.later.iter().filter(|l| l.pos < pat_pos) {
            let kl = cx.m.kind(l.face);
            // the neutral as it stood when the draft ran (a later draft may tilt it in its turn)
            let kn = cx.later.iter().find(|l2| Neutral::Face(l2.face) == l.neutral && l2.pos > l.pos).map_or_else(|| l.neutral.kind(cx.m), |l2| l2.before.clone());
            for x in xs {
                if same_surface(&plane_img(kl, x), &kp, 1e-6) {
                    want.push((p, l.feat, l.angle, plane_img(&kn, x), plane_img(&l.before, x)));
                    break 'seeds;
                }
            }
        }
    }
    if want.is_empty() {
        return None;
    }
    let body = cx.sess.borrow_mut().rebuild(&cx.tree.feats).ok().and_then(|(b, _)| b)?;
    let mb = Model::new(&body);
    want.retain(|w| !mb.faces.iter().any(|&h| same_surface(cx.m.kind(w.0), mb.kind(h), 1e-6)));
    // faces sharing a draft and a neutral plane go in one draft
    let mut groups: Vec<(i64, f64, Kind, Vec<(FaceId, Kind)>)> = vec![];
    for (p, feat, a, kn, kb) in want {
        match groups.iter_mut().find(|g| g.0 == feat && same_surface(&g.2, &kn, 1e-6)) {
            Some(g) => g.3.push((p, kb)),
            None => groups.push((feat, a, kn, vec![(p, kb)])),
        }
    }
    let mut done = 0;
    for (_, a, kn, faces) in groups {
        let body = cx.sess.borrow_mut().rebuild(&cx.tree.feats).ok().and_then(|(b, _)| b)?;
        let mb = Model::new(&body);
        let Some(&nh) = mb.faces.iter().find(|&&h| same_surface(&kn, mb.kind(h), 1e-6)) else { continue };
        let nn = body.face_id_str(nh);
        let mut names: Vec<ck_json::Json> = vec![];
        let mut all = true;
        for (p, before) in &faces {
            let on = |q: Vec3| match before {
                Kind::Plane { n, d } => q - *n * (n.dot(q) - *d),
                _ => q,
            };
            let pts = crate::face_points(cx.m, *p);
            let found: Vec<String> = mb
                .faces
                .iter()
                .filter(|&&h| same_surface(before, mb.kind(h), 1e-6) && pts.iter().any(|&q| !matches!(ck_ops::boolean::classify::point_in_face(&body, h, on(q), 1e-6), ck_ops::boolean::classify::Where::Out)))
                .map(|&h| body.face_id_str(h))
                .collect();
            if found.is_empty() {
                all = false;
                break;
            }
            names.extend(found.into_iter().map(ck_json::Json::Str));
        }
        if !all {
            continue;
        }
        names.dedup();
        let first = cx.tree.feats.len();
        let ids = cx.tree.ids.0;
        let mut ok = false;
        for sign in [1.0, -1.0] {
            cx.tree.feats.truncate(first);
            cx.tree.ids.0 = ids;
            let id = cx.tree.ids.next();
            let o = ck_json::Obj::new()
                .put("type", "draft")
                .put("id", id.as_str())
                .put("neutral", ck_json::Obj::new().put("kind", "face").put("id", nn.as_str()).build())
                .put("faces", ck_json::Json::Arr(names.clone()))
                .put("angle", ck_recog::emit::n(sign * a))
                .build();
            cx.tree.push(o);
            ok = match cx.sess.borrow_mut().rebuild(&cx.tree.feats) {
                Ok((Some(b), errs)) if errs.is_empty() => {
                    let mb = Model::new(&b);
                    faces.iter().all(|(g, _)| mb.faces.iter().any(|&h| same_surface(cx.m.kind(*g), mb.kind(h), 1e-6)))
                }
                _ => false,
            };
            if ok {
                break;
            }
        }
        if ok {
            done += faces.len();
        } else {
            cx.tree.feats.truncate(first);
            cx.tree.ids.0 = ids;
        }
    }
    (done > 0).then(|| format!("{done} copied face(s) tilted as the draft before the pattern tilted their seeds"))
}
