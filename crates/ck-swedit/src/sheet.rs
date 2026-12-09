//! Sheet metal parts: the `Sheet-Metal` rules feature and the `Base-Flange` of a SolidWorks sheet metal part.
//!
//! * `Sheet-Metal` (the feature that makes the part a sheet metal part) lists the bend radius (`D1`), the k-factor
//!   (`D2`, a plain number) and the `Thickness`, and made no faces: it becomes our `sheetRules` feature. The later
//!   `Sheet-MetalN` entries (one after every sheet metal operation, no dimensions), `Flat-Pattern` and `Cut list`
//!   hold no geometry and are skipped.
//! * `Base-Flange` is an extrusion of a closed sketch by the sheet thickness: its faces are read back like a plain
//!   boss extrude (`profile::extrude`: caps and sides, the outline from the cap, with the corner rounds later features
//!   made), and the extrude is then written as our `baseFlange` on the rules (the thickness must equal the extrude's
//!   depth, else the step is unsupported).
//!
//! * `Edge-Flange` (with the `EdgeBend` features after it, which hold the bend faces of each of its flanges) is read back as
//!   our `edgeFlange`, one per bend: the bend cylinders give the radius, the angle, the side it turns to and the bend line (the
//!   span along the parent edge), the flange's inner cap face gives the leg's outline (lines and arcs, `profile`); see
//!   [`edge_flange`].
//!
//! Everything else of a sheet metal tree (`Hem`, `Jog`, `Sketched-Bend`, `Miter-Flange`, ...) is not read back: the step stays
//! unsupported and the file keeps the editable steps before it and the imported remainder (`prefix.rs`), or its plain solid.

use crate::{profile, Cx};
use ck_json::{Json, Obj};
use ck_recog::emit::n;
use ck_sldprt::meta::SwFeature;
use ck_recog::model::Kind;
use ck_topo::body::FaceId;
use std::collections::HashSet;

/// The plate of the base flange just read.
#[derive(Clone)]
struct Plate {
    normal: ck_geom::Vec3,
    caps: HashSet<FaceId>,
    /// Edges of the caps' outer loops (the outline the base flange sketch has) and of their inner loops (holes).
    outer: HashSet<ck_topo::body::EdgeId>,
    inner: HashSet<ck_topo::body::EdgeId>,
}

thread_local! {
    /// The base flange just read: the normal of its plate and its two cap faces (for the corner rounds that follow).
    static PLATE: std::cell::RefCell<Option<Plate>> = const { std::cell::RefCell::new(None) };
}

/// The leg of an edge flange just read: its normal and the edges of its inner cap face, whose outline and holes are the
/// flange's `profile` and `holes`.
#[derive(Clone)]
struct Leg {
    normal: ck_geom::Vec3,
    cap: FaceId,
    edges: HashSet<ck_topo::body::EdgeId>,
    /// The flange's `edgeFlange` in the tree, the arcs of its `profile` (the face across the arc, the segment's index) and the
    /// profile's coordinates: `v` along `a` from `lo`, `h` along `u` from `o` plus `reach`.
    feat: usize,
    arcs: Vec<(FaceId, usize)>,
    a: ck_geom::Vec3,
    u: ck_geom::Vec3,
    o: ck_geom::Vec3,
    lo: f64,
    reach: f64,
}

thread_local! {
    /// The legs of the edge flanges read so far (for the cuts and holes that follow: they are already in the outlines).
    static LEGS: std::cell::RefCell<Vec<Leg>> = const { std::cell::RefCell::new(Vec::new()) };
    /// Holes listed after a mirror of the whole sheet that were cut before it (the mirror copies them): read there.
    static EARLY: std::cell::RefCell<HashSet<i64>> = std::cell::RefCell::new(HashSet::new());
}

/// Was the feature `id` already read before a mirror that copies it ([`read_early`])?
pub fn read_early_done(id: i64) -> bool {
    EARLY.with(|e| e.borrow().contains(&id))
}

/// Mark the feature `id` as read before the mirror that copies it.
pub fn read_early(id: i64) {
    EARLY.with(|e| e.borrow_mut().insert(id));
}

/// A new read starts: no plate yet.
pub fn reset() {
    PLATE.with(|p| *p.borrow_mut() = None);
    LEGS.with(|l| l.borrow_mut().clear());
    EARLY.with(|e| e.borrow_mut().clear());
}

/// Is `f` the sheet metal rules feature (the one with a `Thickness` dimension)?
pub fn is_rules(f: &SwFeature) -> bool {
    f.kind == "Sheet-Metal" && f.dims.iter().any(|d| d.name == "Thickness" && d.value.is_some())
}

/// The features that carry no geometry of a sheet metal part: the state entry after each operation, the flat pattern,
/// the cut list and the bend lines.
pub fn is_inert(f: &SwFeature) -> bool {
    matches!(f.kind.as_str(), "Flat-Pattern" | "Cut list" | "Cut-List-Folder") || (f.kind == "Sheet-Metal" && !is_rules(f))
}

pub fn is_base_flange(f: &SwFeature) -> bool {
    f.kind == "Base-Flange"
}

/// A raw (unscaled) dimension by name.
fn raw(f: &SwFeature, name: &str) -> Option<f64> {
    f.dims.iter().find(|d| d.name == name).and_then(|d| d.value)
}

/// The rule's name in our document.
fn rule_name(f: &SwFeature) -> String {
    let s: String = f.name.chars().map(|c| if c.is_alphanumeric() || c == '_' || c == '-' { c } else { '_' }).collect();
    if s.is_empty() {
        "Sheet".to_string()
    } else {
        s
    }
}

/// `Sheet-Metal` -> `sheetRules` (thickness and bend radius in the document's length unit, the k-factor as stored).
pub fn rules(cx: &mut Cx, f: &SwFeature) -> Result<String, String> {
    let t = raw(f, "Thickness").ok_or("no Thickness dimension")? * cx.unit_mm;
    if !(t > 1e-9) {
        return Err(format!("thickness {t}"));
    }
    let r = raw(f, "D1").map(|v| v * cx.unit_mm);
    let k = raw(f, "D2").filter(|k| (0.0..=1.0).contains(k));
    let id = cx.tree.ids.next();
    let mut o = Obj::new().put("type", "sheetRules").put("id", id.as_str()).put("name", rule_name(f).as_str()).put("thickness", n(t));
    if let Some(r) = r {
        o = o.put("bendRadius", n(r));
    }
    if let Some(k) = k {
        o = o.put("kFactor", n(k));
    }
    cx.tree.push(o.build());
    Ok(format!(
        "sheetRules: thickness {t}{}{}",
        r.map_or(String::new(), |r| format!(", bend radius {r}")),
        k.map_or(", k-factor not stored (default)".to_string(), |k| format!(", k-factor {k}"))
    ))
}

/// The last `sheetRules` feature emitted: (name, thickness).
fn last_rule(cx: &Cx) -> Option<(String, f64)> {
    cx.tree.feats.iter().rev().find(|j| j.get_str("type") == Some("sheetRules")).map(|j| (j.get_str("name").unwrap_or("").to_string(), j.get("thickness").and_then(|v| v.as_f64()).unwrap_or(0.0)))
}

/// `Base-Flange` -> `baseFlange` on the last rules.
pub fn base_flange(cx: &mut Cx, f: &SwFeature, faces: &[FaceId]) -> Result<String, String> {
    let (rule, t) = last_rule(cx).ok_or("no Sheet-Metal rules before the base flange")?;
    let first = cx.tree.feats.len();
    // (the outline as the later corner rounds and rim cuts left it first, else the plain reading)
    profile::OUTER_ONLY.with(|x| x.set(true));
    let (ids, notes, names) = (cx.tree.ids.0, cx.notes.len(), cx.names.clone());
    profile::CAP_FIRST.with(|x| x.set(true));
    let mut note = profile::extrude(cx, f, faces, false);
    profile::CAP_FIRST.with(|x| x.set(false));
    if note.is_err() {
        cx.tree.feats.truncate(first);
        cx.tree.ids.0 = ids;
        cx.notes.truncate(notes);
        cx.names = names;
        note = profile::extrude(cx, f, faces, false);
    }
    profile::OUTER_ONLY.with(|x| x.set(false));
    let note = note?;
    // the extrude it emitted is the last feature; a base flange is a plain blind boss of the sheet thickness
    let Some(last) = cx.tree.feats.last().cloned() else { return Err("no feature emitted".into()) };
    let bad = |cx: &mut Cx, why: String| -> Result<String, String> {
        cx.tree.feats.truncate(first);
        Err(why)
    };
    if last.get_str("type") != Some("extrude") || last.get_str("op") != Some("add") || last.get_str("end") != Some("blind") {
        return bad(cx, "the base flange did not read back as a plain boss".into());
    }
    let depth = last.get("depth").and_then(|v| v.as_f64()).unwrap_or(0.0);
    if (depth - t).abs() > 1e-6 * (1.0 + t) {
        return bad(cx, format!("the plate is {depth} thick, the rule's thickness is {t}"));
    }
    let id = last.get_str("id").unwrap_or("").to_string();
    let sketch = last.get_str("sketch").unwrap_or("").to_string();
    let mut o = Obj::new().put("type", "baseFlange").put("id", id.as_str()).put("sketch", sketch.as_str()).put("rule", rule.as_str());
    if last.get("flip").and_then(|v| v.as_bool()) == Some(true) {
        o = o.put("flip", true);
    }
    let k = cx.tree.feats.len() - 1;
    cx.tree.feats[k] = o.build();
    let caps: HashSet<FaceId> = faces.iter().copied().filter(|&g| cx.is_cap(g, f.id)).collect();
    let normal = caps.iter().find_map(|&g| match cx.m.kind(g) {
        Kind::Plane { n, .. } => Some(*n),
        _ => None,
    });
    let (mut outer, mut inner) = (HashSet::new(), HashSet::new());
    for &g in &caps {
        let b = cx.m.b;
        let fc = b.face(g);
        let area = |l: ck_topo::body::LoopId| -> f64 {
            let pts: Vec<ck_geom::Vec3> = b.lp(l).coedges.iter().map(|&c| b.vertex(b.coedge_start(c)).p).collect();
            let c0 = pts.first().copied().unwrap_or_default();
            let mut a = ck_geom::Vec3::default();
            for i in 1..pts.len().saturating_sub(1) {
                a = a + (pts[i] - c0).cross(pts[i + 1] - c0);
            }
            a.len()
        };
        let big = fc.loops.iter().copied().max_by(|&x, &y| area(x).total_cmp(&area(y)));
        for &l in &fc.loops {
            let set = if Some(l) == big { &mut outer } else { &mut inner };
            set.extend(b.lp(l).coedges.iter().map(|&c| b.coedge(c).edge));
        }
    }
    PLATE.with(|p| *p.borrow_mut() = normal.map(|normal| Plate { normal, caps, outer, inner }));
    Ok(format!("baseFlange of the sheet thickness {t}; {note}"))
}

/// A `Fillet` whose faces are all round corners of the plate (cylinders about the plate's normal, each meeting a cap of
/// the base flange): the base flange's outline was read from the caps as the file has them, corner rounds included, so
/// the round is already part of the sketch and the step adds no feature of its own.
pub fn fold_round(cx: &Cx, faces: &[FaceId], features: &[SwFeature]) -> Option<String> {
    PLATE.with(|p| p.borrow().clone())?;
    if faces.is_empty() {
        return None;
    }
    // a cap of the base flange or of an edge flange (by the file's tags, so it does not matter which of the two steps comes first
    // in the list: a corner round of a leg may carry a lower id than the flange it rounds)
    let is_plate_cap = |h: FaceId| cx.tags.get(h.idx()).is_some_and(|v| v.iter().any(|&(id, kind)| kind == crate::KIND_CAP && features.iter().any(|g| g.id == id && (is_base_flange(g) || is_edge_flange(g)))));
    for &g in faces {
        let Kind::Cyl { a, .. } = cx.m.kind(g) else { return None };
        // a cylinder about the normal of a plate (the base or the leg of a flange) that meets a cap of it
        let on_plate = cx.m.edges(g).iter().any(|&e| {
            cx.m.across(e, g).is_some_and(|h| match cx.m.kind(h) {
                Kind::Plane { n, .. } => a.dot(*n).abs() >= 1.0 - 1e-9 && is_plate_cap(h),
                _ => false,
            })
        });
        if !on_plate {
            return None;
        }
    }
    Some(format!("corner round of the plate ({} face(s)): part of the outline of the base flange or of an edge flange leg", faces.len()))
}

/// A `Fillet` with rounds that run from the leg of an edge flange onto a bend (a concave round between the side of a leg and the
/// side face of a rolled wall that starts on the leg: it ends on the wall, past the leg's edge). Such a round is not part of
/// the leg's outline: the leg's cap face holds only the piece of its arc up to the edge the wall hangs on. The leg's `profile`
/// in the tree gets the corner back (the arc is replaced by the two lines of the round's supports) and the round is left to be
/// read as a fillet of that corner. Returns the feature's faces that are such rounds; `None` when it has none (see
/// [`fold_round`]), an error when a leg cannot be given its corner back. `undo` restores the profiles (a failed step).
#[allow(clippy::type_complexity)]
pub fn rounds_onto_bends(cx: &mut Cx, faces: &[FaceId], features: &[SwFeature]) -> Option<Result<(Vec<(FaceId, V3, f64)>, Vec<(usize, Json)>), String>> {
    let t = last_rule(cx).map_or(0.0, |r| r.1);
    let legs = LEGS.with(|l| l.borrow().clone());
    if legs.is_empty() {
        return None;
    }
    let b = cx.m.b;
    let bend_face = |h: FaceId| cx.tags.get(h.idx()).is_some_and(|v| v.iter().any(|&(id, _)| features.iter().any(|g| g.id == id && (is_edge_bend(g) || is_swept_bend(g)))));
    let onto: Vec<FaceId> = faces
        .iter()
        .copied()
        .filter(|&g| {
            let Kind::Cyl { a, .. } = cx.m.kind(g) else { return false };
            // (on the outline of a leg, and running on to a bend's cylinder that is not about its own axis)
            legs.iter().any(|l| l.arcs.iter().any(|x| x.0 == g)) && cx.m.edges(g).iter().any(|&e| cx.m.across(e, g).is_some_and(|h| matches!(cx.m.kind(h), Kind::Cyl { a: ha, .. } if ha.cross(*a).len() > 1e-6) && bend_face(h)))
        })
        .collect();
    if onto.is_empty() {
        return None;
    }
    let mut saved: Vec<(usize, Json)> = vec![];
    let mut rounds: Vec<(FaceId, V3, f64)> = vec![];
    let res = (|| -> Result<(), String> {
        for &g in &onto {
            let Kind::Cyl { r: gr, .. } = cx.m.kind(g) else { continue };
            let gr = *gr;
            let leg = legs.iter().find(|l| l.arcs.iter().any(|x| x.0 == g)).ok_or("a round that runs onto a bend is not on the outline of the leg of an edge flange")?;
            let i = leg.arcs.iter().find(|x| x.0 == g).map(|x| x.1).unwrap_or(0);
            let loc = |p: V3| -> [f64; 2] { [p.dot(leg.a) - leg.lo, (p - leg.o).dot(leg.u) + leg.reach] };
            // the lines of the round's two supports in the leg's plane: planes across its straight edges
            let mut lines: Vec<([f64; 2], [f64; 2])> = vec![];
            for e in cx.m.edges(g) {
                if !matches!(b.edge(e).curve, ck_geom::curve::Curve::Line { .. }) {
                    continue;
                }
                let Some(h) = cx.m.across(e, g) else { continue };
                let Kind::Plane { n: hn, .. } = cx.m.kind(h) else { continue };
                if hn.dot(leg.normal).abs() > 1e-9 {
                    continue;
                }
                let d = hn.cross(leg.normal).normalize();
                lines.push((loc(cx.m.mid(e)), [d.dot(leg.a), d.dot(leg.u)]));
            }
            let feat = cx.tree.feats.get(leg.feat).cloned().ok_or("the leg's flange is not in the tree")?;
            let Some(Json::Arr(segs)) = feat.get("profile").cloned() else { return Err("the leg's flange has no profile".into()) };
            // (an earlier round of this step took a segment out of the same profile: the arc is found again by its ends)
            let p2 = |j: &Json| -> Option<[f64; 2]> { Some([j.as_arr()?.first()?.as_f64()?, j.as_arr()?.get(1)?.as_f64()?]) };
            let line_of = |sg: &Json| -> Option<([f64; 2], [f64; 2])> {
                let l = sg.get("line")?.as_arr()?;
                Some((p2(l.first()?)?, p2(l.get(1)?)?))
            };
            let removed = saved.iter().filter(|x| x.0 == leg.feat).count();
            let i = (0..segs.len()).find(|&k| k + removed >= i && k <= i && segs[k].get("arc").is_some()).ok_or("the round's arc is not in the leg's outline")?;
            let k = segs.len();
            let (ip, inx) = ((i + k - 1) % k, (i + 1) % k);
            let (Some((p0, p1)), Some((q0, q1))) = (line_of(&segs[ip]), line_of(&segs[inx])) else { return Err("a round that runs onto a bend does not lie between two straight edges of the leg's outline".into()) };
            let cross = |a: [f64; 2], b: [f64; 2]| a[0] * b[1] - a[1] * b[0];
            let meet = |(o1, d1): ([f64; 2], [f64; 2]), (o2, d2): ([f64; 2], [f64; 2])| -> Option<[f64; 2]> {
                let den = cross(d1, d2);
                (den.abs() > 1e-9).then(|| {
                    let s = cross([o2[0] - o1[0], o2[1] - o1[1]], d2) / den;
                    [o1[0] + d1[0] * s, o1[1] + d1[1] * s]
                })
            };
            let on = |(o, d): ([f64; 2], [f64; 2]), p: [f64; 2]| cross([p[0] - o[0], p[1] - o[1]], d).abs() < 1e-6 * (1.0 + p[0].abs() + p[1].abs());
            let (lp, ln) = ((p0, [p1[0] - p0[0], p1[1] - p0[1]]), (q0, [q1[0] - q0[0], q1[1] - q0[1]]));
            // the corner points: where the outline's line before the arc meets the other support, and that one the line after
            let mut mid: Vec<[f64; 2]> = vec![];
            let others: Vec<&([f64; 2], [f64; 2])> = lines.iter().filter(|l| !(on(lp, l.0) && cross(lp.1, l.1).abs() < 1e-9) && !(on(ln, l.0) && cross(ln.1, l.1).abs() < 1e-9)).collect();
            match others[..] {
                [] => mid.push(meet(lp, ln).ok_or("the round's two edges of the outline do not meet")?),
                [l] => {
                    mid.push(meet(lp, *l).ok_or("the round's support does not meet the outline")?);
                    mid.push(meet(*l, ln).ok_or("the round's support does not meet the outline")?);
                }
                _ => return Err("a round that runs onto a bend has more than two supports".into()),
            }
            let pt = |q: [f64; 2]| Json::Arr(vec![n(q[0]), n(q[1])]);
            let line = |a: [f64; 2], b: [f64; 2]| Obj::new().put("line", Json::Arr(vec![pt(a), pt(b)])).build();
            let mut out: Vec<Json> = vec![];
            for (j, sg) in segs.iter().enumerate() {
                if j == ip {
                    out.push(line(p0, mid[0]));
                } else if j == i {
                    if mid.len() == 2 && (mid[0][0] - mid[1][0]).hypot(mid[0][1] - mid[1][1]) > 1e-9 {
                        out.push(line(mid[0], mid[1]));
                    }
                } else if j == inx {
                    out.push(line(*mid.last().expect("one or two"), q1));
                } else {
                    out.push(sg.clone());
                }
            }
            if std::env::var("SW_SHEET_DEBUG").is_ok() {
                eprintln!("SHEET round onto bend: arc {i} of {k}, before {:?} after {:?}, supports {lines:?}, corner(s) {mid:?}", (p0, p1), (q0, q1));
            }
            // the corner the round takes: where its two supports meet, half way through the leg's thickness
            let [la, lb] = lines[..] else { return Err("a round that runs onto a bend does not have two flat supports".into()) };
            let c2 = meet(la, lb).ok_or("the supports of a round that runs onto a bend do not meet")?;
            let corner = leg.a * (c2[0] + leg.lo) + leg.u * (c2[1] - leg.reach + leg.o.dot(leg.u)) + leg.normal * (leg.o.dot(leg.normal) - t * 0.5);
            rounds.push((g, corner, gr));
            saved.push((leg.feat, feat.clone()));
            let mut o = Obj::new();
            if let Json::Obj(kv) = &feat {
                for (key, v) in kv {
                    o = if key == "profile" { o.put("profile", Json::Arr(out.clone())) } else { o.put(key.as_str(), v.clone()) };
                }
            }
            cx.tree.feats[leg.feat] = o.build();
        }
        Ok(())
    })();
    match res {
        Ok(()) => Some(Ok((rounds, saved))),
        Err(e) => {
            undo_profiles(cx, saved);
            Some(Err(e))
        }
    }
}

/// The fillet of the corners [`rounds_onto_bends`] gave back to the legs: one `fillet` per radius, each edge named by the two
/// faces the document rebuilt so far has at the corner (the side of the leg and the face the round ends on).
pub fn fillet_corners(cx: &mut Cx, rounds: &[(FaceId, V3, f64)]) -> Result<String, String> {
    let body = cx.sess.borrow_mut().rebuild(&cx.tree.feats).ok().and_then(|(b, _)| b).ok_or("the features so far do not rebuild")?;
    let mut groups: Vec<(f64, Vec<Json>)> = vec![];
    for &(_, at, r) in rounds {
        let tol = 1e-6 * (1.0 + at.len());
        let names = body.edge_ids().find_map(|e| {
            let fs = body.edge_faces(e);
            let ed = body.edge(e);
            (fs.len() == 2 && matches!(ed.curve, ck_geom::curve::Curve::Line { .. }) && ck_ops::boolean::imprint::dist_in_range(&ed.curve, (ed.t0, ed.t1), at).1 <= tol).then(|| (body.face_id_str(fs[0]), body.face_id_str(fs[1])))
        });
        let (na, nb) = names.ok_or_else(|| format!("the rebuilt leg has no straight edge at the corner ({:.4}, {:.4}, {:.4}) of the round", at.x, at.y, at.z))?;
        let edge = Obj::new().put("faces", Json::Arr(vec![Json::Str(na), Json::Str(nb)])).put("at", ck_recog::emit::vec3(at)).build();
        match groups.iter_mut().find(|x| (x.0 - r).abs() < 1e-6 * (1.0 + r)) {
            Some(x) => x.1.push(edge),
            None => groups.push((r, vec![edge])),
        }
    }
    let mut notes = vec![];
    for (r, edges) in groups {
        let id = cx.tree.ids.next();
        notes.push(format!("radius {r:.4}, {} edge(s)", edges.len()));
        cx.tree.push(Obj::new().put("type", "fillet").put("id", id.as_str()).put("radius", n(r)).put("edges", Json::Arr(edges)).build());
    }
    // the round as the file has it must be the round the fillet makes: every vertex and edge mid point of the file's face on a
    // face of the rebuilt body that lies on its cylinder. (The file's round follows the bend it runs onto: its ends are cut by
    // the bend's cylinders. A fillet that stops at the faces of the leg instead is not that round.)
    let (after, errs) = cx.sess.borrow_mut().rebuild(&cx.tree.feats).map_err(|e| format!("the fillet of the corner does not rebuild: {e}"))?;
    if !errs.is_empty() {
        return Err(format!("the fillet of the corner does not rebuild: {}", errs.join(", ")));
    }
    let after = after.ok_or("the fillet of the corner leaves no body")?;
    let am = ck_recog::model::Model::new(&after);
    for &(g, _, _) in rounds {
        let on: Vec<FaceId> = am.faces.iter().copied().filter(|&h| crate::blend::same_surface(cx.m.kind(g), am.kind(h))).collect();
        let pts = face_pts(cx, g);
        let off = pts.iter().filter(|&&q| !on.iter().any(|&h| ck_ops::boolean::classify::point_in_face(&after, h, q, 1e-6) != ck_ops::boolean::classify::Where::Out)).count();
        if off > 0 {
            return Err(format!(
                "the fillet of the corner the round takes is not the file's round: {off} of the {} points of the file's face are not on the rebuilt one (in the file the round follows the bend it runs onto, its ends cut by the bend's cylinders; the fillet built here ends at the faces of the leg)",
                pts.len()
            ));
        }
    }
    Ok(notes.join("; "))
}

/// Put back the flange profiles [`rounds_onto_bends`] changed (first change first: the oldest copy of each wins).
pub fn undo_profiles(cx: &mut Cx, saved: Vec<(usize, Json)>) {
    for (k, f) in saved.into_iter().rev() {
        if k < cx.tree.feats.len() {
            cx.tree.feats[k] = f;
        }
    }
}

/// Is the face a wall square to the plate (a plane containing the plate's normal, a cylinder about it)?
fn square_wall(cx: &Cx, g: FaceId, nrm: ck_geom::Vec3) -> bool {
    match cx.m.kind(g) {
        Kind::Plane { n, .. } => n.dot(nrm).abs() < 1e-9,
        Kind::Cyl { a, .. } => a.dot(nrm).abs() > 1.0 - 1e-9,
        _ => false,
    }
}

/// A cut square to the plate (`Cut-Extrude` of a sheet metal part, before any flange).
///
/// * a cut into the rim of the plate: its walls are on the outline the base flange sketch has (read from the caps as the
///   file has them), so the cut is already part of that sketch and adds no feature;
/// * a cut inside the plate (a hole, a slot): the cut's sketch, as `sheetCut`.
///
/// `None` when the part has no plate yet or the cut's faces are not square to it.
pub fn cut(cx: &mut Cx, f: &SwFeature, faces: &[FaceId]) -> Option<Result<String, String>> {
    if let Some(note) = rim_cut(cx, faces) {
        return Some(Ok(note));
    }
    let plate = PLATE.with(|p| p.borrow().clone())?;
    if faces.is_empty() || !faces.iter().all(|&g| square_wall(cx, g, plate.normal) || plate.caps.contains(&g)) {
        return None;
    }
    let first = cx.tree.feats.len();
    let ids = cx.tree.ids.0;
    let r = profile::extrude(cx, f, faces, true);
    let fail = |cx: &mut Cx, why: String| -> Option<Result<String, String>> {
        cx.tree.feats.truncate(first);
        cx.tree.ids.0 = ids;
        Some(Err(why))
    };
    let note = match r {
        Ok(n) => n,
        Err(e) => return fail(cx, e),
    };
    let Some(last) = cx.tree.feats.last().cloned() else { return fail(cx, "no feature emitted".into()) };
    // a feature that is no sheet feature (a fillet on the corners of a rolled wall, say) came after the last sheet feature: the
    // body is no longer the sheet the kernel can cut through its flat pattern, and the cut stays the plain cut it was read as
    if let Some(other) = not_live(&cx.tree.feats[..first]) {
        return Some(Ok(format!("a plain cut (the {other} before it is no sheet feature, so the part is no longer a sheet that unfolds); {note}")));
    }
    let t = last_rule(cx).map_or(0.0, |r| r.1);
    let through = last.get_str("end") == Some("through") || last.get("depth").and_then(|v| v.as_f64()).is_some_and(|d| d >= t - 1e-6);
    if last.get_str("type") != Some("extrude") || last.get_str("op") != Some("cut") || !through {
        return fail(cx, "the cut does not read back as a cut through the sheet".into());
    }
    let o = Obj::new().put("type", "sheetCut").put("id", last.get_str("id").unwrap_or("")).put("sketch", last.get_str("sketch").unwrap_or(""));
    let k = cx.tree.feats.len() - 1;
    cx.tree.feats[k] = o.build();
    Some(Ok(format!("sheetCut through the sheet; {note}")))
}

/// The type of the last feature of `feats` that changes the body, when it is no sheet feature (the sheet is then no longer
/// live: the kernel refuses sheet features on a body another feature changed). `None` while the sheet is live.
fn not_live(feats: &[Json]) -> Option<String> {
    let last = feats.iter().rev().find(|f| !matches!(f.get_str("type"), Some("sketch" | "plane" | "sheetRules")))?;
    let ty = last.get_str("type")?;
    (!matches!(ty, "baseFlange" | "edgeFlange" | "sheetCut" | "sheetCorner" | "hem" | "fold" | "contourFlange" | "sheetConvert") && !(ty == "mirror" && matches!(last.get("body"), Some(Json::Bool(true))))).then(|| ty.to_string())
}

/// A cut square to the plate whose walls are all on the rim of the plate (the outline the base flange has already holds it):
/// no feature of its own. `None` for any other cut.
pub fn rim_cut(cx: &Cx, faces: &[FaceId]) -> Option<String> {
    if let Some(note) = leg_cut(cx, faces) {
        return Some(note);
    }
    let plate = PLATE.with(|p| p.borrow().clone())?;
    if faces.is_empty() || !faces.iter().all(|&g| square_wall(cx, g, plate.normal) || plate.caps.contains(&g)) {
        return None;
    }
    let walls: Vec<FaceId> = faces.iter().copied().filter(|g| !plate.caps.contains(g)).collect();
    let mut on_outer = false;
    let mut on_inner = false;
    for &g in &walls {
        for e in cx.m.edges(g) {
            on_outer |= plate.outer.contains(&e);
            on_inner |= plate.inner.contains(&e);
        }
    }
    (on_outer && !on_inner).then(|| format!("cut into the plate's rim ({} wall(s)): part of the base flange outline", walls.len()))
}

/// A cut or hole square to the leg of an edge flange already read, every wall of it on the outline or on a hole of that leg's
/// cap face: the flange's `profile` and `holes` were read from that face as the file has it, so the cut is already part of
/// the flange and adds no feature. The walls may lie on the legs of several flanges (the holes of one hole feature in two feet).
fn leg_cut(cx: &Cx, faces: &[FaceId]) -> Option<String> {
    let legs = LEGS.with(|l| l.borrow().clone());
    if legs.is_empty() || faces.is_empty() {
        return None;
    }
    let mut used: HashSet<FaceId> = HashSet::new();
    for &g in faces {
        let edges = cx.m.edges(g);
        let leg = legs.iter().find(|l| square_wall(cx, g, l.normal) && edges.iter().any(|e| l.edges.contains(e)))?;
        used.insert(leg.cap);
    }
    Some(format!("cut into the leg of an edge flange ({} wall(s) on {} leg(s)): part of the flange's outline and holes", faces.len(), used.len()))
}

/// A round hole (or several) through the plate square to it: `sheetCut` of its sketch. `None` unless every wall is a cylinder about
/// the plate's normal.
pub fn round_hole_cut(cx: &mut Cx, f: &SwFeature, faces: &[FaceId]) -> Option<Result<String, String>> {
    let plate = PLATE.with(|p| p.borrow().clone())?;
    let walls: Vec<FaceId> = faces.iter().copied().filter(|g| !plate.caps.contains(g)).collect();
    if walls.is_empty() || !walls.iter().all(|&g| matches!(cx.m.kind(g), Kind::Cyl { a, .. } if a.dot(plate.normal).abs() > 1.0 - 1e-9)) {
        return None;
    }
    cut(cx, f, faces)
}

/// Why a sheet metal feature is not read back (the step stays unsupported: the editable steps before it and the file's
/// own body as the remainder, `prefix.rs`).
pub fn unsupported_note(kind: &str) -> Option<String> {
    let why = match kind {
        "Edge-Flange" | "EdgeFlange" => "sheet metal edge flange: not read back",
        "Miter-Flange" | "MiterFlange" | "Hem" | "Jog" | "Sketched-Bend" | "SketchedBend" | "Lofted-Bend" | "Closed-Corner" | "Break-Corner" | "Bend" | "Forming-Tool" | "Unfold" | "Fold" | "Flatten-Bends" | "No-Bends" => {
            return Some(format!("sheet metal feature {kind}: not read back"));
        }
        _ => return None,
    };
    Some(why.to_string())
}

/// Is `f` the edge flange of a sheet metal part?
pub fn is_edge_flange(f: &SwFeature) -> bool {
    f.kind == "Edge-Flange"
}

/// The `EdgeBend` feature after an edge flange holds its bend faces (two cylinders and the two end planes): no step of its own.
pub fn is_edge_bend(f: &SwFeature) -> bool {
    f.kind == "EdgeBend"
}

/// Is `f` a swept flange of a sheet metal part?
pub fn is_swept_flange(f: &SwFeature) -> bool {
    f.kind == "Swept Flange"
}

/// The `Sweptbend1_` feature after a swept flange holds its bend faces (like the `EdgeBend` of an edge flange): no step of its own.
pub fn is_swept_bend(f: &SwFeature) -> bool {
    f.kind.starts_with("Sweptbend")
}

type V3 = ck_geom::Vec3;

/// A plane (unit normal `n`, offset `d`: `n . p = d`) of the cap faces tagged `feat`, as (face, n, d).
fn cap_planes(cx: &Cx, faces: &[FaceId], feat: i64) -> Vec<(FaceId, V3, f64)> {
    faces
        .iter()
        .filter(|&&g| cx.is_cap(g, feat))
        .filter_map(|&g| match cx.m.kind(g) {
            Kind::Plane { n, d } => Some((g, *n, *d)),
            _ => None,
        })
        .collect()
}

/// The tangent lines of an inner bend cylinder (its straight boundary edges): the one on the leg (the neighbour across it is a
/// face of the flange, `is_leg`) and the one on the parent, each as (point, direction from the cylinder's axis, perpendicular to it).
fn bend_lines(cx: &Cx, cyl: FaceId, is_leg: &dyn Fn(FaceId) -> bool, c: V3, a: V3) -> Result<((V3, V3), (V3, V3)), String> {
    let b = cx.m.b;
    let mut leg = None;
    let mut parent = None;
    for e in cx.m.edges(cyl) {
        if !matches!(b.edge(e).curve, ck_geom::curve::Curve::Line { .. }) {
            continue;
        }
        let p = cx.m.mid(e);
        let rad = (p - c) - a * (p - c).dot(a);
        if rad.len() < 1e-9 {
            continue;
        }
        let entry = (p, rad.normalize());
        let on_leg = cx.m.across(e, cyl).is_some_and(is_leg);
        if on_leg {
            if leg.is_some() {
                return Err("the bend meets the leg along more than one edge".into());
            }
            leg = Some(entry);
        } else {
            if parent.is_some() {
                return Err("the bend meets its parent along more than one edge".into());
            }
            parent = Some(entry);
        }
    }
    match (parent, leg) {
        (Some(p), Some(l)) => Ok((p, l)),
        _ => Err("the bend cylinder has no tangent line on the parent and on the leg".into()),
    }
}

/// `Edge-Flange` (+ its `EdgeBend`) -> `edgeFlange`: a flange of any width and outline on an edge of the sheet.
///
/// From the bend (the `EdgeBend` feature's two cylinders about one axis `a` through `c`, radii `r` < `r + t`):
/// * the angle the leg turns through is the angle between the radius vectors of the inner cylinder's two tangent lines;
/// * the flange turns towards the cylinder's axis (`s`, from the parent plate to the axis), which tells which side of the
///   parent it bends to;
/// * the bend starts on the parent's mid-plane at `c - d_p (r + t/2)`; its extent along the axis is the span the flange covers
///   along the parent edge (`from` / `to`, the position of the pick on the parent).
/// The leg is the outline of the flange's inner cap face (the face tangent to the inner cylinder), as the `profile`: `v` along
/// the axis from the start of the span, `h` along the leg from the outer virtual sharp. Everything is read from the final
/// body, so later round corners and cuts into the rim of the leg are part of the outline (`fold_round`).
pub fn edge_flange(cx: &mut Cx, f: &SwFeature, faces: &[FaceId], features: &[SwFeature]) -> Result<String, String> {
    let (rule, t) = last_rule(cx).ok_or("no Sheet-Metal rules before the flange")?;
    if PLATE.with(|p| p.borrow().is_none()) {
        return Err("no base flange before the edge flange".into());
    }
    let pos = features.iter().position(|g| g.id == f.id).ok_or("feature not in the list")?;
    // the feature's bends: the `EdgeBend` features after it, up to the next flange. One edge flange feature can bend a flange
    // on several edges (of one plate or of several: the feet of two legs); each bend with its leg is an `edgeFlange` of ours.
    // (a bend is the flange's by its faces: its cylinders meet the flange's leg. The list may hold the `EdgeBend` features of
    // several flanges after the last of them; where the faces do not tell, the bends listed before the next flange are taken)
    let mut own_bends: Vec<&SwFeature> = features.iter().filter(|g| is_edge_bend(g) && bend_owner(cx, features, g.id) == Some(f.id)).collect();
    if own_bends.is_empty() {
        own_bends = features[pos + 1..].iter().take_while(|g| !is_edge_flange(g) && !is_base_flange(g)).filter(|g| is_edge_bend(g)).collect();
    }
    if own_bends.is_empty() {
        return Err("the edge flange has no EdgeBend feature after it".into());
    }
    let first = cx.tree.feats.len();
    let ids = cx.tree.ids.0;
    let mut notes = vec![];
    for bend_f in &own_bends {
        match one_flange(cx, f, faces, bend_f, &rule, t) {
            Ok(note) => notes.push(note),
            Err(e) => {
                cx.tree.feats.truncate(first);
                cx.tree.ids.0 = ids;
                return Err(if own_bends.len() > 1 { format!("{}: {e}", bend_f.name) } else { e });
            }
        }
    }
    Ok(if notes.len() > 1 { format!("{} flanges of the one feature, each an edgeFlange: {}", notes.len(), notes.join("; ")) } else { notes.remove(0) })
}

/// The edge flange whose leg hangs on the bend of the `EdgeBend` feature `bend`: of the edge flanges whose faces meet the
/// bend's cylinders along a straight edge, the one made last (the other is the leg of an earlier flange the bend starts from).
fn bend_owner(cx: &Cx, features: &[SwFeature], bend: i64) -> Option<i64> {
    let b = cx.m.b;
    let tagged = |g: FaceId, id: i64| cx.tags.get(g.idx()).is_some_and(|v| v.iter().any(|x| x.0 == id));
    let mut owner: Option<i64> = None;
    for &g in cx.m.faces.iter().filter(|&&g| tagged(g, bend) && matches!(cx.m.kind(g), Kind::Cyl { .. })) {
        for e in cx.m.edges(g) {
            if !matches!(b.edge(e).curve, ck_geom::curve::Curve::Line { .. }) {
                continue;
            }
            let Some(h) = cx.m.across(e, g) else { continue };
            for &(id, _) in cx.tags.get(h.idx()).map(|v| v.as_slice()).unwrap_or(&[]) {
                if features.iter().any(|x| x.id == id && is_edge_flange(x)) && owner.is_none_or(|o| id > o) {
                    owner = Some(id);
                }
            }
        }
    }
    owner
}

/// One flange of an `Edge-Flange` feature `f`: the leg that hangs on the bend `bend_f` (see [`edge_flange`]).
fn one_flange(cx: &mut Cx, f: &SwFeature, faces: &[FaceId], bend_f: &SwFeature, rule: &str, t: f64) -> Result<String, String> {
    let id = f.id;
    let caps = cap_planes(cx, faces, id);
    let tags = cx.tags;
    flange_on(cx, bend_f, &caps, &|h| tags.get(h.idx()).is_some_and(|v| v.iter().any(|t| t.0 == id)), rule, t).map(|x| x.0)
}

/// The flange on the bend `bend_f` as an `edgeFlange`: its leg is the face across the bend's inner cylinder that `is_leg`
/// takes, one of the planes `caps` (face, normal, offset). With the note, the leg's inner cap face.
fn flange_on(cx: &mut Cx, bend_f: &SwFeature, caps: &[(FaceId, V3, f64)], is_leg: &dyn Fn(FaceId) -> bool, rule: &str, t: f64) -> Result<(String, FaceId), String> {
    let bend: Vec<FaceId> = cx.m.faces.iter().copied().filter(|g| cx.tags.get(g.idx()).is_some_and(|v| v.iter().any(|x| x.0 == bend_f.id))).collect();
    let cyls: Vec<(FaceId, V3, V3, f64)> = bend
        .iter()
        .filter_map(|&g| match cx.m.kind(g) {
            Kind::Cyl { o, a, r, .. } => Some((g, *o, *a, *r)),
            _ => None,
        })
        .collect();
    if cyls.len() != 2 {
        return Err(format!("the bend has {} cylinder face(s), a flange bend has two", cyls.len()));
    }
    let (inner, outer) = if cyls[0].3 < cyls[1].3 { (cyls[0], cyls[1]) } else { (cyls[1], cyls[0]) };
    let (_, c, a, r) = inner;
    let a = a.normalize();
    if (outer.2.normalize().cross(a)).len() > 1e-9 || ((outer.1 - c) - a * (outer.1 - c).dot(a)).len() > 1e-6 {
        return Err("the two bend cylinders are not about one axis".into());
    }
    if (outer.3 - r - t).abs() > 1e-4 * (1.0 + t) {
        return Err(format!("the bend's radii {r} and {} are not a thickness {t} apart", outer.3));
    }
    let ((_, d_p), (p_l, d_l)) = bend_lines(cx, inner.0, is_leg, c, a)?;
    let cosang = d_p.dot(d_l).clamp(-1.0, 1.0);
    let theta = cosang.acos();
    if !(theta > 1e-3 && theta < std::f64::consts::PI - 1e-2) {
        return Err(format!("bend angle {:.3} deg out of range", theta.to_degrees()));
    }
    // the inner cap face of the leg: the plane tangent to the inner cylinder along the leg's tangent line
    let mut inner_leg: Vec<&(FaceId, V3, f64)> = caps.iter().filter(|(_, n, d)| ((n.dot(c) - d).abs() - r).abs() < 1e-4 * (1.0 + r) && n.cross(d_l).len() < 1e-6).collect();
    if inner_leg.len() > 1 {
        // (the legs of several flanges of the feature can lie in one plane: this bend's leg is the one that meets its cylinder)
        let b = cx.m.b;
        inner_leg.retain(|(g, _, _)| cx.m.edges(*g).iter().any(|&e| matches!(b.edge(e).curve, ck_geom::curve::Curve::Line { .. }) && cx.m.across(e, *g) == Some(inner.0) && cx.m.mid(e).dist(p_l) < 1e-6));
    }
    if inner_leg.len() != 1 {
        return Err(format!("{} inner cap face(s) of the leg (expected one)", inner_leg.len()));
    }
    let (leg_face, leg_n, _) = *inner_leg[0];
    // the leg runs away from the bend along `u_l`: in the plane of the leg, perpendicular to the axis
    let mut u_l = a.cross(leg_n).normalize();
    let t_l = c + d_l * r;
    let pts = face_pts(cx, leg_face);
    let cen = pts.iter().fold(V3::ZERO, |acc, &p| acc + p) * (1.0 / pts.len().max(1) as f64);
    if (cen - t_l).dot(u_l) < 0.0 {
        u_l = -u_l;
    }
    // the extent of the bend along the axis
    let mut lo = f64::MAX;
    let mut hi = f64::MIN;
    for &g in &bend {
        for p in face_pts(cx, g) {
            lo = lo.min(p.dot(a));
            hi = hi.max(p.dot(a));
        }
    }
    if !(hi - lo > 1e-6) {
        return Err("the bend has no width".into());
    }
    let ca = c.dot(a);
    let mid_line = |s: f64| c + d_p * (r + t * 0.5) + a * (s - ca);
    let s_dir = -d_p;
    let (from, to) = (mid_line(lo), mid_line(hi));
    let pick = (from + to) * 0.5 + s_dir * (t * 0.25);
    // the profile
    let reach = (r + t) * (theta / 2.0).tan();
    let ez = a.cross(u_l);
    let loc = |p: V3| -> [f64; 2] { [p.dot(a) - lo, (p - t_l).dot(u_l) + reach] };
    let b = cx.m.b;
    let area = |l: ck_topo::body::LoopId| -> f64 {
        let q: Vec<[f64; 2]> = b.lp(l).coedges.iter().map(|&c| loc(b.vertex(b.coedge_start(c)).p)).collect();
        (0..q.len()).map(|i| q[i][0] * q[(i + 1) % q.len()][1] - q[(i + 1) % q.len()][0] * q[i][1]).sum::<f64>().abs()
    };
    let outer_loop = b.face(leg_face).loops.iter().copied().max_by(|&x, &y| area(x).total_cmp(&area(y))).ok_or("the leg face has no loop")?;
    let mut segs: Vec<Json> = vec![];
    let mut arcs: Vec<(FaceId, usize)> = vec![];
    let pt = |q: [f64; 2]| Json::Arr(vec![n(q[0]), n(q[1])]);
    for &co in &b.lp(outer_loop).coedges {
        let ce = b.coedge(co);
        let (va, vb) = (b.coedge_start(co), b.coedge_end(co));
        let (pa, pb) = (loc(b.vertex(va).p), loc(b.vertex(vb).p));
        match &b.edge(ce.edge).curve {
            ck_geom::curve::Curve::Line { .. } => {
                if (pa[0] - pb[0]).hypot(pa[1] - pb[1]) > 1e-9 {
                    segs.push(Obj::new().put("line", Json::Arr(vec![pt(pa), pt(pb)])).build());
                }
            }
            ck_geom::curve::Curve::Circle { frame, r: cr } => {
                if va == vb || b.vertex(va).p.dist(b.vertex(vb).p) < 1e-9 {
                    return Err("the leg outline has a full circle".into());
                }
                if frame.z.cross(leg_n).len() > 1e-6 || *cr < 1e-6 {
                    return Err("an arc of the leg outline is off the plane of the leg".into());
                }
                let ccw = !ce.rev == (frame.z.dot(ez) > 0.0);
                let arc = Obj::new().put("center", pt(loc(frame.o))).put("from", pt(pa)).put("to", pt(pb)).put("ccw", ccw).build();
                if let Some(h) = cx.m.across(ce.edge, leg_face) {
                    arcs.push((h, segs.len()));
                }
                segs.push(Obj::new().put("arc", arc).build());
            }
            _ => return Err("the leg outline has a free curve".into()),
        }
    }
    if segs.len() < 3 {
        return Err("the leg outline has fewer than three edges".into());
    }
    // holes of the flange's own sketch (the other loops of the cap): circles, or polygons of lines
    let mut holes: Vec<Json> = vec![];
    for &l in b.face(leg_face).loops.iter().filter(|&&l| l != outer_loop) {
        let cos = &b.lp(l).coedges;
        if cos.len() == 1 {
            if let ck_geom::curve::Curve::Circle { frame, r: cr } = &b.edge(b.coedge(cos[0]).edge).curve {
                if frame.z.cross(leg_n).len() < 1e-6 {
                    let circle = Obj::new().put("center", pt(loc(frame.o))).put("radius", n(*cr)).build();
                    holes.push(Obj::new().put("circle", circle).build());
                    continue;
                }
            }
            return Err("a hole of the leg is not a plain circle".into());
        }
        let mut hs: Vec<Json> = vec![];
        for &co in cos {
            if !matches!(b.edge(b.coedge(co).edge).curve, ck_geom::curve::Curve::Line { .. }) {
                return Err("a hole of the leg has curved sides other than a circle (not read back exactly)".into());
            }
            let (pa, pb) = (loc(b.vertex(b.coedge_start(co)).p), loc(b.vertex(b.coedge_end(co)).p));
            hs.push(Obj::new().put("line", Json::Arr(vec![pt(pa), pt(pb)])).build());
        }
        holes.push(Json::Arr(hs));
    }
    let leg_edges: HashSet<ck_topo::body::EdgeId> = b.face(leg_face).loops.iter().flat_map(|&l| b.lp(l).coedges.iter().map(|&c| b.coedge(c).edge)).collect();
    LEGS.with(|l| l.borrow_mut().push(Leg { normal: leg_n, cap: leg_face, edges: leg_edges, feat: cx.tree.feats.len(), arcs, a, u: u_l, o: t_l, lo, reach }));
    let id = cx.tree.ids.next();
    let world = |p: V3| ck_recog::emit::vec3(p);
    let edge = Obj::new().put("at", world(pick)).put("from", world(from)).put("to", world(to)).build();
    let o = Obj::new()
        .put("type", "edgeFlange")
        .put("id", id.as_str())
        .put("edges", Json::Arr(vec![edge]))
        .put("angle", n(theta.to_degrees()))
        .put("radius", n(r))
        .put("position", "outside")
        .put("profile", Json::Arr(segs.clone()));
    let o = if holes.is_empty() { o } else { o.put("holes", Json::Arr(holes.clone())) };
    cx.tree.push(o.build());
    Ok((format!("edgeFlange: {:.3} deg bend of radius {r} (rule {rule}), flange width {:.3}, outline of {} edge(s) and {} hole(s) from the inner cap face", theta.to_degrees(), hi - lo, segs.len(), holes.len()), leg_face))
}

/// SolidWorks' `MirrorBend` after a mirror of the whole sheet holds the bends of the image: no step of its own.
pub fn is_mirror_bend(f: &SwFeature) -> bool {
    f.kind == "MirrorBend"
}

/// Before a mirror of the whole sheet in the plane `n . p = c`: an edge flange whose leg the final body shows merged with
/// its image (one face across the plane) has its outline cut back to the plane, on the side `keep` (sign of `n . p - c`)
/// of the original. Returns how many legs were cut; an error when a leg crossing the plane has arcs or holes there.
pub fn clip_legs(cx: &mut Cx, n: V3, c: f64, keep: f64) -> Result<usize, String> {
    let legs = LEGS.with(|l| l.borrow().clone());
    let mut cut = 0;
    for leg in &legs {
        let Some(feat) = cx.tree.feats.get(leg.feat).cloned() else { continue };
        let Some(segs) = feat.get_arr("profile") else { continue };
        let world = |q: [f64; 2]| leg.a * (q[0] + leg.lo) + leg.u * (q[1] - leg.reach + leg.o.dot(leg.u)) + leg.normal * leg.o.dot(leg.normal);
        let side = |q: [f64; 2]| (n.dot(world(q)) - c) * keep;
        let mut poly: Vec<[f64; 2]> = vec![];
        let mut lines_only = true;
        for sg in segs {
            match sg.get_arr("line").and_then(|l| l.first()).and_then(|p| p.as_f64_vec()) {
                Some(v) if v.len() == 2 => poly.push([v[0], v[1]]),
                _ => lines_only = false,
            }
        }
        let tol = 1e-7 * (1.0 + c.abs());
        if poly.iter().all(|&q| side(q) >= -tol) {
            continue;
        }
        if !lines_only {
            return Err("a flange leg that crosses the mirror plane has arcs".into());
        }
        if feat.get("holes").is_some() {
            return Err("a flange leg that crosses the mirror plane has holes".into());
        }
        // the outline on the kept side (Sutherland-Hodgman with one half plane)
        let mut out: Vec<[f64; 2]> = vec![];
        for k in 0..poly.len() {
            let (p, q) = (poly[k], poly[(k + 1) % poly.len()]);
            let (sp, sq) = (side(p), side(q));
            if sp >= -tol {
                out.push(p);
            }
            if (sp > tol && sq < -tol) || (sp < -tol && sq > tol) {
                let t = sp / (sp - sq);
                out.push([p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t]);
            }
        }
        out.dedup_by(|a, b| (a[0] - b[0]).hypot(a[1] - b[1]) < 1e-9);
        if out.len() >= 2 && (out[0][0] - out[out.len() - 1][0]).hypot(out[0][1] - out[out.len() - 1][1]) < 1e-9 {
            out.pop();
        }
        if out.len() < 3 {
            return Err("a flange leg lies across the mirror plane with nothing kept".into());
        }
        let pt = |q: [f64; 2]| Json::Arr(vec![ck_recog::emit::n(q[0]), ck_recog::emit::n(q[1])]);
        let lines: Vec<Json> = (0..out.len()).map(|k| Obj::new().put("line", Json::Arr(vec![pt(out[k]), pt(out[(k + 1) % out.len()])])).build()).collect();
        let mut o = Obj::new();
        if let Json::Obj(kv) = &feat {
            for (key, v) in kv {
                o = if key == "profile" { o.put("profile", Json::Arr(lines.clone())) } else { o.put(key.as_str(), v.clone()) };
            }
        }
        cx.tree.feats[leg.feat] = o.build();
        cut += 1;
    }
    Ok(cut)
}

/// `Swept Flange` (+ its `Sweptbend1_`) whose path is one arc and whose profile is a line across the thickness: a rolled wall,
/// which is a bend with no flat leg after it. It is read as our `edgeFlange` of the bend's radius and angle whose height is the
/// minimum, `(r + t) tan(a / 2)` from the outer virtual sharp (the bend ends where the flange ends), on the edge of the sheet
/// the wall starts from (the side of a leg, say), over the span the wall covers along it.
///
/// From the faces: the feature's two cylinders about one axis (radii `r` and `r + t`), which also carry the bend's tag, and one
/// plane, the free end of the wall, which holds the axis. The wall starts where the inner cylinder is tangent to a planar face
/// of the sheet made before it. Any other swept flange (a flat leg after the bend, a path of several edges, a profile that is
/// not straight) is not read back.
pub fn swept_flange(cx: &mut Cx, f: &SwFeature, faces: &[FaceId], features: &[SwFeature]) -> Result<String, String> {
    let (rule, t) = last_rule(cx).ok_or("no Sheet-Metal rules before the flange")?;
    if PLATE.with(|p| p.borrow().is_none()) {
        return Err("no base flange before the swept flange".into());
    }
    let cyls: Vec<(FaceId, V3, V3, f64)> = faces
        .iter()
        .filter_map(|&g| match cx.m.kind(g) {
            Kind::Cyl { o, a, r, .. } => Some((g, *o, *a, *r)),
            _ => None,
        })
        .collect();
    if cyls.len() != 2 || faces.iter().any(|&g| !matches!(cx.m.kind(g), Kind::Cyl { .. } | Kind::Plane { .. })) {
        return Err(format!("swept flange: {} cylinder face(s) among its {} faces; only a rolled wall (one arc as the path: two cylinders and the free end) is read back", cyls.len(), faces.len()));
    }
    let (inner, outer) = if cyls[0].3 < cyls[1].3 { (cyls[0], cyls[1]) } else { (cyls[1], cyls[0]) };
    let (_, c, a, r) = inner;
    let a = a.normalize();
    if (outer.2.normalize().cross(a)).len() > 1e-9 || ((outer.1 - c) - a * (outer.1 - c).dot(a)).len() > 1e-6 {
        return Err("swept flange: its two cylinders are not about one axis".into());
    }
    if (outer.3 - r - t).abs() > 1e-4 * (1.0 + t) {
        return Err(format!("swept flange: the radii {r} and {} are not a thickness {t} apart", outer.3));
    }
    // the free end: the feature's planes, all in one plane that holds the axis (no flat leg after the bend)
    let ends: Vec<(V3, f64)> = faces
        .iter()
        .filter_map(|&g| match cx.m.kind(g) {
            Kind::Plane { n, d } => Some((*n, *d)),
            _ => None,
        })
        .collect();
    let Some(&(en, ed)) = ends.first() else { return Err("swept flange: no free end face".into()) };
    if ends.iter().any(|(n, d)| n.dot(en) < 1.0 - 1e-9 || (d - ed).abs() > 1e-6) || en.dot(a).abs() > 1e-9 || (en.dot(c) - ed).abs() > 1e-6 * (1.0 + r) {
        return Err("swept flange: a flat leg after the bend, or an end that is not square to the path (only a rolled wall that ends with its bend is read back)".into());
    }
    // the tangent lines of the inner cylinder: on the free end, and on the face of the sheet the wall starts from (a plane
    // tangent to the cylinder, made by an earlier feature). Other straight edges (walls of later cuts) are not looked at.
    let b = cx.m.b;
    let radial = |p: V3| {
        let q = (p - c) - a * (p - c).dot(a);
        q.normalize()
    };
    let (mut d_p, mut d_l): (Option<V3>, Option<V3>) = (None, None);
    for e in cx.m.edges(inner.0) {
        if !matches!(b.edge(e).curve, ck_geom::curve::Curve::Line { .. }) {
            continue;
        }
        let Some(h) = cx.m.across(e, inner.0) else { continue };
        let Kind::Plane { n, d } = cx.m.kind(h) else { continue };
        let rad = radial(cx.m.mid(e));
        if faces.contains(&h) {
            d_l = Some(rad);
        } else if n.cross(rad).len() < 1e-6 && ((n.dot(c) - d).abs() - r).abs() < 1e-4 * (1.0 + r) {
            if d_p.is_some_and(|x: V3| x.dot(rad) < 1.0 - 1e-9) {
                return Err("swept flange: the wall is tangent to the sheet along more than one line".into());
            }
            d_p = Some(rad);
        }
    }
    let (Some(d_p), Some(d_l)) = (d_p, d_l) else { return Err("swept flange: the inner cylinder has no tangent line on the sheet and on its free end".into()) };
    let theta = d_p.dot(d_l).clamp(-1.0, 1.0).acos();
    if !(theta > 1e-3 && theta < std::f64::consts::PI - 1e-2) {
        return Err(format!("swept flange: bend angle {:.3} deg out of range", theta.to_degrees()));
    }
    // the span along the axis: the bend's own faces (its `Sweptbend1_` feature: the cylinders and the two side faces)
    let pos = features.iter().position(|g| g.id == f.id).ok_or("feature not in the list")?;
    let bend_f = features[pos + 1..].iter().take_while(|g| !is_swept_flange(g) && !is_edge_flange(g) && !is_base_flange(g)).find(|g| is_swept_bend(g));
    // (its two side faces, the planes square to the axis, where the file still has them: the cylinders themselves may run on
    // into the rounds later features put on the wall's corners)
    let sides: Vec<f64> = bend_f
        .map(|bf| {
            cx.m.faces
                .iter()
                .filter(|g| cx.tags.get(g.idx()).is_some_and(|v| v.iter().any(|x| x.0 == bf.id)))
                .filter_map(|&g| match cx.m.kind(g) {
                    Kind::Plane { n, d } if n.dot(a).abs() > 1.0 - 1e-9 => Some(d * n.dot(a)),
                    _ => None,
                })
                .collect()
        })
        .unwrap_or_default();
    let (mut lo, mut hi) = (f64::MAX, f64::MIN);
    if sides.len() >= 2 {
        lo = sides.iter().copied().fold(f64::MAX, f64::min);
        hi = sides.iter().copied().fold(f64::MIN, f64::max);
    } else {
        for &g in &[inner.0, outer.0] {
            for p in face_pts(cx, g) {
                lo = lo.min(p.dot(a));
                hi = hi.max(p.dot(a));
            }
        }
    }
    if !(hi - lo > 1e-6) {
        return Err("swept flange: the wall has no width".into());
    }
    let ca = c.dot(a);
    let mid_line = |s: f64| c + d_p * (r + t * 0.5) + a * (s - ca);
    let (from, to) = (mid_line(lo), mid_line(hi));
    let pick = (from + to) * 0.5 - d_p * (t * 0.25);
    let height = (r + t) * (theta / 2.0).tan();
    let id = cx.tree.ids.next();
    let world = |p: V3| ck_recog::emit::vec3(p);
    let edge = Obj::new().put("at", world(pick)).put("from", world(from)).put("to", world(to)).build();
    let o = Obj::new()
        .put("type", "edgeFlange")
        .put("id", id.as_str())
        .put("edges", Json::Arr(vec![edge]))
        .put("angle", n(theta.to_degrees()))
        .put("radius", n(r))
        .put("height", n(height))
        .put("position", "outside");
    cx.tree.push(o.build());
    Ok(format!(
        "edgeFlange with no leg after its bend (a rolled wall): {:.3} deg of inside radius {r} (rule {rule}), {:.3} wide, height {height:.6} = (r + t) tan(a / 2); the path arc and the profile of the swept flange are not kept as sketches",
        theta.to_degrees(),
        hi - lo
    ))
}

/// A solid converted to sheet metal (`Convert-Solid`, with a `Sketched Bend` / `SketchBend` pair for each bend it was given)
/// seen as the sheet metal features that make the same body: the feature list and the face tags of [`crate::Tagged`], rewritten.
///
/// The conversion made no geometry of its own: it declares the solid a sheet, and every face of the solid carries its tag. The
/// solid as it was imported is not in the file. The plate of the solid (its two largest parallel faces a thickness apart, and
/// the walls between them) is what a base flange makes, so the feature is read as one (`Base-Flange`); a `Sketched Bend` holds
/// the two faces of a leg and its `SketchBend` the bend, which is what an edge flange and its `EdgeBend` hold, so they are read
/// as those. The side walls of a leg carry the conversion's tag and are given to the leg they stand on.
///
/// `None` when the part has no such feature, or its faces show no plate of the rule's thickness.
pub fn convert_view(features: &[SwFeature], tags: &[Vec<(i64, i64)>], body: &ck_topo::body::Body, unit_mm: f64) -> Option<(Vec<SwFeature>, Vec<Vec<(i64, i64)>>)> {
    let conv = features.iter().find(|f| f.kind == "Convert-Solid")?;
    let t = features.iter().find(|f| is_rules(f)).and_then(|f| raw(f, "Thickness"))? * unit_mm;
    let m = ck_recog::model::Model::new(body);
    let tagged = |g: FaceId, id: i64| tags.get(g.idx()).is_some_and(|v| v.iter().any(|x| x.0 == id));
    let planes: Vec<(FaceId, V3, f64, f64)> = m
        .faces
        .iter()
        .filter(|&&g| tagged(g, conv.id))
        .filter_map(|&g| match m.kind(g) {
            Kind::Plane { n, d } => Some((g, *n, *d, m.area(g))),
            _ => None,
        })
        .collect();
    // the plate: the pair of facing planes a thickness apart with the largest area
    let mut caps: Option<(FaceId, FaceId, f64)> = None;
    for (i, a) in planes.iter().enumerate() {
        for b in &planes[i + 1..] {
            if a.1.dot(b.1) < -1.0 + 1e-9 && ((a.2 + b.2).abs() - t).abs() < 1e-6 * (1.0 + t) && caps.is_none_or(|c| a.3 + b.3 > c.2) {
                caps = Some((a.0, b.0, a.3 + b.3));
            }
        }
    }
    let (ca, cb, _) = caps?;
    let bend_ids: Vec<i64> = features.iter().filter(|f| f.kind == "Sketched Bend").map(|f| f.id).collect();
    let mut out = tags.to_vec();
    let set = |v: &mut Vec<(i64, i64)>, id: i64, kind: i64| {
        v.retain(|x| x.0 != conv.id && x.0 != id);
        v.push((id, kind));
    };
    for &g in &m.faces {
        if g == ca || g == cb {
            set(&mut out[g.idx()], conv.id, crate::KIND_CAP);
        } else if tagged(g, conv.id) {
            let near: Vec<FaceId> = m.edges(g).iter().filter_map(|&e| m.across(e, g)).collect();
            if near.iter().any(|&h| h == ca || h == cb) {
                set(&mut out[g.idx()], conv.id, 74);
            } else if let Some(id) = bend_ids.iter().copied().find(|&id| near.iter().any(|&h| tagged(h, id))) {
                // a wall of a leg: it meets the leg's faces, not the plate's
                set(&mut out[g.idx()], id, 44);
            } else {
                set(&mut out[g.idx()], conv.id, 74);
            }
        } else if let Some(id) = bend_ids.iter().copied().find(|&id| tagged(g, id)) {
            if matches!(m.kind(g), Kind::Plane { .. }) {
                set(&mut out[g.idx()], id, crate::KIND_CAP);
            }
        }
    }
    let feats = features
        .iter()
        .map(|f| {
            let kind = match f.kind.as_str() {
                "Convert-Solid" if f.id == conv.id => "Base-Flange",
                "Sketched Bend" => "Edge-Flange",
                "SketchBend" => "EdgeBend",
                k => k,
            };
            SwFeature { kind: kind.to_string(), ..f.clone() }
        })
        .collect();
    Some((feats, out))
}

/// Vertices and edge mid points of a face.
fn face_pts(cx: &Cx, g: FaceId) -> Vec<V3> {
    crate::face_points(cx.m, g)
}

/// The order in which the steps are read: the file's, except that a `Fillet` that only rounds corners of the leg of an edge flange
/// whose id is higher than the fillet's comes after that flange (and its `EdgeBend`): the fillet cannot have been made before the
/// leg it rounds, so the ids are not the history's order there. Indices into `features`.
pub fn leg_round_order(m: &ck_recog::model::Model, tags: &[Vec<(i64, i64)>], features: &[SwFeature]) -> Vec<usize> {
    let n = features.len();
    let tagged = |g: FaceId, id: i64| tags.get(g.idx()).is_some_and(|v| v.iter().any(|t| t.0 == id));
    // fillet index -> the position after which it goes
    let mut moved: Vec<(usize, usize)> = vec![];
    for (i, f) in features.iter().enumerate() {
        if f.kind != "Fillet" {
            continue;
        }
        let faces: Vec<FaceId> = m.faces.iter().copied().filter(|&g| tagged(g, f.id)).collect();
        if faces.is_empty() {
            continue;
        }
        let mut flanges: Vec<i64> = vec![];
        let mut all = true;
        for &g in &faces {
            let Kind::Cyl { a, .. } = m.kind(g) else {
                all = false;
                break;
            };
            let owner = m.edges(g).iter().find_map(|&e| {
                let h = m.across(e, g)?;
                let Kind::Plane { n, .. } = m.kind(h) else { return None };
                if a.dot(*n).abs() < 1.0 - 1e-9 {
                    return None;
                }
                tags.get(h.idx())?.iter().find(|&&(id, kind)| kind == crate::KIND_CAP && features.iter().any(|g| g.id == id && is_edge_flange(g))).map(|t| t.0)
            });
            match owner {
                Some(id) => flanges.push(id),
                None => {
                    all = false;
                    break;
                }
            }
        }
        if !all {
            continue;
        }
        let mut after: Option<usize> = None;
        for id in flanges {
            if id <= f.id {
                continue;
            }
            let Some(fi) = features.iter().position(|g| g.id == id) else { continue };
            let end = features[fi + 1..].iter().take_while(|g| !is_edge_flange(g) && !is_base_flange(g)).enumerate().filter(|(_, g)| is_edge_bend(g)).last().map_or(fi, |(k, _)| fi + 1 + k);
            after = Some(after.map_or(end, |a| a.max(end)));
        }
        if let Some(a) = after {
            if a > i {
                moved.push((i, a));
            }
        }
    }
    let mut order: Vec<usize> = (0..n).filter(|i| !moved.iter().any(|m| m.0 == *i)).collect();
    for (i, a) in moved {
        let at = order.iter().position(|&x| x == a).map_or(order.len(), |p| p + 1);
        // after the other fillets already put behind the same step
        let mut at = at;
        while at < order.len() && moved_after(&order, at, features) {
            at += 1;
        }
        order.insert(at, i);
    }
    order
}

/// Is the feature at `order[at]` a fillet that was moved (a later insertion keeps their relative order)?
fn moved_after(order: &[usize], at: usize, features: &[SwFeature]) -> bool {
    at > 0 && at < order.len() && order[at] < order[at - 1] && features[order[at]].kind == "Fillet"
}
