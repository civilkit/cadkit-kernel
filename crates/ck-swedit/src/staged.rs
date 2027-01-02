//! The history read a feature at a time, each from the file's own solid after that feature (see `oracle`).
//!
//! The final body shows a feature only as far as the later features left it: a boss a later draft tilted, a chamfer a later
//! cut took a part of, a wall a mirror or a fillet replaced. The file keeps its solid after every feature of the last
//! rebuild, with the feature tags the faces had then, so each feature is read from the solid in which it is the last one:
//! all of its faces are there, as it made them. A face keeps its id in the file from state to state, which carries the names
//! the rebuilt document gives the faces from one state to the next; a draft is read as the planes that differ between the
//! solid before it and the one after.

use crate::later_draft::{Later, Neutral};
use crate::{classify, full_regen_in, hoist, keep_prefix_by, kept, later_draft, moveface, oracle, read_class, session, Class, Cx, Outcome, Status, Step, Tagged};
use ck_geom::Vec3;
use ck_json::{Json, Obj};
use ck_recog::emit::Tree;
use ck_recog::model::{Kind, Model};
use ck_sldprt::meta::SwFeature;
use ck_topo::body::FaceId;
use std::collections::HashMap;

type Key = (i64, i64);

/// A face the rebuilt document names: the name, and the surface and feature tags it had in the last state read.
#[derive(Clone)]
struct Named {
    name: String,
    kind: Kind,
    tags: Vec<i64>,
}

/// The plane a draft turned its faces about, by the file's face id where it is a face.
#[derive(Clone, Copy)]
enum NeutralKey {
    Face(Key),
    Level(Vec3, f64),
}

impl NeutralKey {
    fn of(n: &Neutral, keys: &[Option<Key>]) -> Option<NeutralKey> {
        Some(match *n {
            Neutral::Face(h) => NeutralKey::Face(keys.get(h.idx()).copied().flatten()?),
            Neutral::Level(n, d) => NeutralKey::Level(n, d),
        })
    }

    fn on(&self, by_key: &HashMap<Key, FaceId>) -> Option<Neutral> {
        Some(match self {
            NeutralKey::Face(k) => Neutral::Face(*by_key.get(k)?),
            NeutralKey::Level(n, d) => Neutral::Level(*n, *d),
        })
    }
}

/// A face an earlier draft step tilted (the patterns after it tilt their copies again, `later_draft::after_pattern`).
struct Drafted {
    face: Key,
    neutral: NeutralKey,
    pos: usize,
    feat: i64,
    angle: f64,
    before: Kind,
}

/// The reading as it was when its features were last shown to make a solid of the file (`kept::stands`), and how many
/// changes back that solid lies.
#[derive(Default)]
struct Stand {
    feats: Vec<Json>,
    ids: usize,
    steps: usize,
    notes: usize,
    fits: usize,
    drafted: usize,
    named: HashMap<Key, Named>,
    made: HashMap<i64, (usize, usize)>,
    ranges: Vec<(usize, usize)>,
    back: Option<usize>,
}

/// Whether [`read`] is for `t`: the file keeps solids after its features, and it is no sheet metal part and does not start
/// with imported bodies.
pub(crate) fn covers(t: &Tagged) -> bool {
    let sheet = |f: &SwFeature| matches!(classify(f), Class::SheetRules | Class::BaseFlange | Class::EdgeFlange | Class::SweptFlange);
    t.start.is_none() && !t.features.iter().any(sheet) && t.features.iter().filter(|f| oracle::back_after(t.body, f.id).is_some()).count() >= 2
}

/// The history of `t` read from the file's states; `None` when the file keeps none (or the part is one this reading does
/// not cover: imported starting bodies, sheet metal). With the outcome: whether every step that emitted features was
/// compared with a sound state of the file.
///
/// With `keep`, a step that cannot be read does not end the reading: it is kept as the file's own solids (`kept.rs`).
pub(crate) fn read(t: &Tagged, how: kept::Keep) -> Option<(Outcome, bool)> {
    let keep = how.on;
    if !covers(t) {
        return None;
    }
    let feats: Vec<SwFeature> = oracle::regen_order(t.body, t.features).unwrap_or_else(|| t.features.to_vec());
    let classes: Vec<Class> = feats.iter().map(classify).collect();
    let backs: Vec<Option<usize>> = feats.iter().map(|f| oracle::back_after(t.body, f.id)).collect();
    let mut tree = Tree::default();
    let mut sess: std::cell::RefCell<session::Session> = Default::default();
    let mut notes: Vec<String> = vec![];
    let mut named: HashMap<Key, Named> = HashMap::new();
    let mut drafted: Vec<Drafted> = vec![];
    let mut made: HashMap<i64, (usize, usize)> = HashMap::new();
    let mut steps: Vec<Step> = vec![];
    let mut ranges: Vec<(usize, usize)> = vec![];
    let mut fallback = None;
    // per step: the state of its own the file keeps
    let mut step_backs: Vec<Option<usize>> = vec![];
    let mut unchecked = false;
    // the steps whose body is the file's solid after them only within the file's fit of its free-form faces (close)
    let mut fit_only: Vec<String> = vec![];
    // (`keep`: the steps not read since the last state put in place, the last kept step)
    let began = ck_core::budget::mark();
    let mut held: Vec<usize> = vec![];
    let mut stand = Stand::default();
    let mut last_kept: Option<kept::Last> = None;
    for (k, f) in feats.iter().enumerate() {
        let class = &classes[k];
        if *class == Class::Skip {
            continue;
        }
        // (a feature the file keeps no state for is read from the next state it keeps)
        let back = backs[k].or_else(|| backs[k + 1..].iter().flatten().next().copied()).unwrap_or(0);
        if keep && ck_core::budget::since(began) > kept::GAIN_MS && kept::made(&steps) < how.beat + 2 {
            return kept::give_up("too slow for what it reads");
        }
        // (past the time limit the file's solids are not built either: a large part has seconds of them)
        let late = keep && ck_core::budget::since(began) > kept::TIME_MS;
        let sb = if late { None } else { oracle::state(t.body, back).filter(|s| s.faults == 0) };
        if keep {
            // a step after one that is not in place yet is held with it, up to the next state of the file; past the time
            // limit all of them are, up to the final solid
            if late || sb.is_none() || !held.is_empty() {
                held.push(steps.len());
                let note = if late { "not read: the time limit of the reading" } else if sb.is_none() { "the file keeps no sound solid after it" } else { "the file keeps no solid before it" };
                steps.push(Step { sw_id: f.id, name: f.name.clone(), kind: f.kind.clone(), faces: 0, status: Status::Kept, note: note.into() });
                ranges.push((tree.feats.len(), tree.feats.len()));
                step_backs.push(backs[k]);
                if let Some(sb) = sb.as_ref().filter(|_| backs[k].is_some()) {
                    put(t, sb, back, &mut stand, &mut tree, &sess, &mut named, &mut drafted, &mut made, &mut notes, &mut fit_only, &mut last_kept, &mut held, &mut steps, &mut ranges);
                }
                continue;
            }
        }
        let sb = sb?;
        step_backs.push(backs[k]);
        // (the file's solids the step is read from are built first: built past the limit they would be taken for missing)
        if keep {
            let _ = oracle::before(t.body, f.id);
        }
        // (a move-face step can rewrite the features before it)
        let was = keep.then(|| (tree.feats.clone(), ranges.clone(), made.clone()));
        let limit = keep.then(|| ck_core::budget::RegenScope::start(Some(kept::STEP_MS), 0.0));
        let m = Model::new(&sb.body);
        let ids = |g: FaceId| -> Vec<i64> {
            let mut v: Vec<i64> = sb.tags.get(g.idx()).map(|v| v.iter().map(|t| t.0).collect()).unwrap_or_default();
            v.sort();
            v.dedup();
            v
        };
        let mut groups: HashMap<i64, Vec<FaceId>> = HashMap::new();
        let mut by_key: HashMap<Key, FaceId> = HashMap::new();
        for &g in &m.faces {
            for id in ids(g) {
                groups.entry(id).or_default().push(g);
            }
            if let Some(key) = sb.keys.get(g.idx()).copied().flatten() {
                by_key.insert(key, g);
            }
        }
        let faces = groups.get(&f.id).cloned().unwrap_or_default();
        // the names so far: a face by its id; a piece this feature cut off an earlier face (a new id) is named like the face
        // of its surface and feature
        let mut names: HashMap<FaceId, String> = HashMap::new();
        for (key, &g) in &by_key {
            if let Some(n) = named.get(key) {
                names.insert(g, n.name.clone());
            }
        }
        let piece_of = |g: FaceId, named: &HashMap<Key, Named>| -> Option<String> {
            let tg = ids(g);
            let mut c: Vec<(&Key, &Named)> = named.iter().filter(|(_, n)| n.tags.iter().any(|x| tg.contains(x)) && crate::fastverify::same_surface(&n.kind, m.kind(g), 1e-6)).collect();
            c.sort_by_key(|x| *x.0);
            c.first().map(|x| x.1.name.clone())
        };
        for &g in &m.faces {
            if !names.contains_key(&g) && !ids(g).contains(&f.id) {
                if let Some(n) = piece_of(g, &named) {
                    names.insert(g, n);
                }
            }
        }
        let mut later: Vec<Later> = drafted.iter().filter_map(|d| Some(Later { face: *by_key.get(&d.face)?, pos: d.pos, feat: d.feat, angle: d.angle, neutral: d.neutral.on(&by_key)?, before: d.before.clone() })).collect();
        let mine = if *class == Class::Draft {
            oracle::before(t.body, f.id)
                .filter(|b| b.faults == 0)
                .map(|b| {
                    let mut v = tilted(&m, &sb.keys, &b.kinds, f, k);
                    v.extend(tilted_swept(&m, &sb.keys, &b, f, k));
                    v
                })
                .unwrap_or_default()
        } else {
            vec![]
        };
        later.extend(mine.iter().cloned());
        // a combine: the file's solid has several bodies before it and fewer after
        let joined: Option<usize> = if f.kind == "Combine" && faces.is_empty() { oracle::before(t.body, f.id).filter(|b| b.faults == 0).map(|b| b.body.lump_ids().count()).filter(|&n| n > 1 && sb.body.lump_ids().count() < n) } else { None };
        // a mirror whose faces are whole bodies of the file's solid: the mirror plane and the bodies it copied
        let mirrored: Option<BodyMirror> = if f.kind.starts_with("Mirror") && sb.body.lump_ids().count() > 1 { body_mirror(&sb.body, &faces) } else { None };
        // a circular pattern whose faces are whole bodies: the axis, the turns and the body it copied
        let turned: Option<BodyTurn> = if f.kind.starts_with("CirPattern") && mirrored.is_none() && sb.body.lump_ids().count() > 1 { body_turn(&sb.body, &faces) } else { None };
        // a body move: the rigid motion that carries the planes of the solid before it onto those after it
        // (the body and its faces have new ids after it: the names go over by the faces the motion pairs)
        let moved: Option<Motion> = if f.kind.starts_with("Body-Move") && faces.is_empty() {
            oracle::before(t.body, f.id).filter(|b| b.faults == 0).and_then(|b| {
                let mv = motion(&b, &sb)?;
                for &(g, h) in &mv.faces {
                    if let Some(n) = b.keys.get(h.idx()).copied().flatten().and_then(|k| named.get(&k)) {
                        names.insert(g, n.name.clone());
                    }
                }
                Some(mv)
            })
        } else {
            None
        };
        // the step, read; where the body rebuilt with it has not the volume of the file's solid after the feature, an extrude
        // is read once more with its ends from its faces alone (not from the depth the file lists), and that reading is
        // kept when it gives the file's solid
        let first = tree.feats.len();
        let ids0 = tree.ids.0;
        let own_state = backs[k].is_some();
        struct Try {
            feats: Vec<ck_json::Json>,
            ids: usize,
            names: HashMap<FaceId, String>,
            step: Step,
            r: Result<(), String>,
            notes: Vec<String>,
            good: bool,
            fit: bool,
        }
        let mut tries: Vec<Try> = vec![];
        for variant in 0..3 {
            // last, an extrude the file ends on other faces: the same one up to the next faces it meets (a boss that stops on
            // a drafted or curved wall has no one depth)
            let next = if variant == 2 && ends_on_faces(f.id) { tries.iter().position(|x| x.r.is_ok()).and_then(|i| Some((i, up_to_next(&tries[i].feats)?))) } else { None };
            if variant == 2 && next.is_none() {
                break;
            }
            tree.feats.truncate(first);
            tree.ids.0 = ids0;
            let prev = crate::profile::listed_depth(variant == 0);
            let prev_all = crate::blend::all_edges(true);
            let prev_state = crate::blend::from_state(true);
            let mut cx = Cx { m: &m, tags: &sb.tags, unit_mm: t.unit_mm, tree: std::mem::take(&mut tree), names: names.clone(), notes: vec![], later: later.clone(), undrafted: None, sess: std::mem::take(&mut sess), shift: HashMap::new(), regen_failed: false, start_names: HashMap::new() };
            let mut step = Step { sw_id: f.id, name: f.name.clone(), kind: f.kind.clone(), faces: faces.len(), status: Status::Rebuilt, note: String::new() };
            let r: Result<(), String> = if let Some((i, fs)) = next {
                let t = &tries[i];
                cx.tree.feats.extend(fs);
                cx.tree.ids.0 = t.ids;
                cx.names = t.names.clone();
                cx.notes = t.notes.clone();
                step = t.step.clone();
                step.note.push_str("; ends on the next faces it meets (at the depth of its far end it does not give the file's solid)");
                Ok(())
            } else if *class == Class::Draft {
                later_draft::rebuild(&mut cx, f).map(|(note, status)| {
                    step.note = note;
                    step.status = status;
                })
            } else if faces.is_empty() && f.kind == "Move Face" && oracle::before(t.body, f.id).filter(|b| b.faults == 0).and_then(|b| moveface::from_states(&mut cx, f, &sb.keys, &b.kinds)).map(|note| step.note = note).is_some() {
                Ok(())
            } else if faces.is_empty() && f.kind == "Move Face" && moveface::rebuild(&mut cx, f, &feats, &steps, &mut ranges, &mut made, &groups).map(|note| step.note = note).is_some() {
                Ok(())
            } else if let Some(bt) = &turned {
                let rebuilt = cx.sess.borrow_mut().rebuild(&cx.tree.feats).ok().and_then(|(b, _)| b);
                let ours = rebuilt.as_ref().map(lumps_of).unwrap_or_default();
                let seeds: Option<Vec<(String, f64)>> = bt.copies.iter().map(|(s, t)| ours.iter().find(|o| same_lump(o, s)).map(|o| (o.name.clone(), *t))).collect();
                match seeds {
                    Some(seeds) => {
                        for (seed, ang) in &seeds {
                            let id = cx.tree.ids.next();
                            let bodies = ck_json::Json::Arr(vec![Obj::new().put("face", seed.as_str()).build()]);
                            let rot = Obj::new().put("axis", ck_recog::emit::vec3(bt.a)).put("origin", ck_recog::emit::vec3(bt.o)).put("angle", ck_recog::emit::n(ang.to_degrees())).build();
                            cx.tree.push(Obj::new().put("type", "moveBody").put("id", id.as_str()).put("bodies", bodies).put("copy", true).put("rotate", rot).build());
                        }
                        // the copies' faces by the names the rebuilt document gives them
                        if let Ok((Some(b), _)) = cx.sess.borrow_mut().rebuild(&cx.tree.feats) {
                            let mb = Model::new(&b);
                            for &g in &faces {
                                let pts = crate::face_points(&m, g);
                                let hit: Vec<FaceId> = mb.faces.iter().copied().filter(|&h| crate::fastverify::same_surface(m.kind(g), mb.kind(h), 1e-6) && pts.iter().any(|&q| !matches!(ck_ops::boolean::classify::point_in_face(&b, h, q, 1e-6), ck_ops::boolean::classify::Where::Out))).collect();
                                if let [h] = hit[..] {
                                    cx.names.insert(g, b.face_id_str(h));
                                }
                            }
                        }
                        step.note = format!("{} copies of whole bodies turned about the axis ({:.4}, {:.4}, {:.4}) through ({:.4}, {:.4}, {:.4})", seeds.len(), bt.a.x, bt.a.y, bt.a.z, bt.o.x, bt.o.y, bt.o.z);
                        Ok(())
                    }
                    None => Err("a body the pattern copies is not in the rebuilt document".to_string()),
                }
            } else if let Some(bm) = &mirrored {
                let rebuilt = cx.sess.borrow_mut().rebuild(&cx.tree.feats).ok().and_then(|(b, _)| b);
                let ours = rebuilt.as_ref().map(lumps_of).unwrap_or_default();
                let seeds: Option<Vec<String>> = bm.sources.iter().map(|s| ours.iter().find(|o| same_lump(o, s)).map(|o| o.name.clone())).collect();
                match seeds {
                    Some(seeds) => {
                        let plane = cx.frame(bm.n, bm.n * bm.c).plane;
                        let id = cx.tree.ids.next();
                        let bodies = ck_json::Json::Arr(seeds.iter().map(|n| Obj::new().put("face", n.as_str()).build()).collect());
                        cx.tree.push(Obj::new().put("type", "moveBody").put("id", id.as_str()).put("bodies", bodies).put("copy", true).put("mirror", plane).build());
                        // the copies' faces by the names the rebuilt document gives them
                        if let Ok((Some(b), _)) = cx.sess.borrow_mut().rebuild(&cx.tree.feats) {
                            let mb = Model::new(&b);
                            for &g in &faces {
                                let pts = crate::face_points(&m, g);
                                let hit: Vec<FaceId> = mb.faces.iter().copied().filter(|&h| crate::fastverify::same_surface(m.kind(g), mb.kind(h), 1e-6) && pts.iter().any(|&q| !matches!(ck_ops::boolean::classify::point_in_face(&b, h, q, 1e-6), ck_ops::boolean::classify::Where::Out))).collect();
                                if let [h] = hit[..] {
                                    cx.names.insert(g, b.face_id_str(h));
                                }
                            }
                        }
                        step.note = format!("mirror in the plane n=({:.4}, {:.4}, {:.4}) at {:.4} of {} whole bodies", bm.n.x, bm.n.y, bm.n.z, bm.c, bm.sources.len());
                        Ok(())
                    }
                    None => Err("a body the mirror copies is not in the rebuilt document".to_string()),
                }
            } else if let Some(mv) = moved.as_ref().filter(|mv| !mv.still(1.0 + sb.volume().abs().cbrt())) {
                let id = cx.tree.ids.next();
                let mut o = Obj::new().put("type", "moveBody").put("id", id.as_str());
                if mv.angle.abs() > 1e-12 {
                    o = o.put("rotate", Obj::new().put("axis", ck_recog::emit::vec3(mv.axis)).put("origin", ck_recog::emit::vec3(Vec3::new(0.0, 0.0, 0.0))).put("angle", ck_recog::emit::n(mv.angle.to_degrees())).build());
                }
                o = o.put("translate", ck_recog::emit::vec3(mv.t));
                cx.tree.push(o.build());
                step.note = format!("the body turned {:.4} deg about ({:.4}, {:.4}, {:.4}) through the origin, then moved by ({:.4}, {:.4}, {:.4})", mv.angle.to_degrees(), mv.axis.x, mv.axis.y, mv.axis.z, mv.t.x, mv.t.y, mv.t.z);
                Ok(())
            } else if let Some(n) = joined {
                // the bodies of the document rebuilt so far, each by the name of a face of it: the one with the most faces
                // is the body the others join
                let rebuilt = cx.sess.borrow_mut().rebuild(&cx.tree.feats).ok().and_then(|(b, _)| b);
                // (a combine that leaves several bodies joins only those not left as they were: the bodies of the rebuilt
                // document equal in volume and centre of mass to a body of the file's solid after it stay out)
                let some = rebuilt.as_ref().filter(|b| b.lump_ids().count() == n && sb.body.lump_ids().count() > 1).and_then(|b| {
                    let mut after = lumps_of(&sb.body);
                    let mut joined: Vec<LumpOf> = vec![];
                    for l in lumps_of(b) {
                        match after.iter().position(|a| same_lump(&l, a)) {
                            Some(k) => {
                                after.remove(k);
                            }
                            None => joined.push(l),
                        }
                    }
                    (after.len() == 1 && joined.len() >= 2).then(|| {
                        joined.sort_by(|x, y| y.volume.total_cmp(&x.volume));
                        let target = joined.remove(0).name;
                        (target, joined.into_iter().map(|l| l.name).collect::<Vec<_>>())
                    })
                });
                let all = || rebuilt.as_ref().and_then(bodies_by_name).filter(|x| x.1.len() + 1 == n);
                match some.clone().or_else(all) {
                    Some((target, tools)) => {
                        let id = cx.tree.ids.next();
                        let face = |n: &String| Obj::new().put("face", n.as_str()).build();
                        cx.tree.push(Obj::new().put("type", "combine").put("id", id.as_str()).put("op", "union").put("target", face(&target)).put("tools", ck_json::Json::Arr(tools.iter().map(face).collect())).build());
                        step.note = if some.is_some() { format!("{} of the {n} bodies of the file's solid before the feature joined into one", tools.len() + 1) } else { format!("the {n} bodies of the file's solid before the feature joined into one") };
                        Ok(())
                    }
                    None => Err(format!("the file's solid has {n} bodies before the feature, the rebuilt document {}", rebuilt.map_or(0, |b| b.lump_ids().count()))),
                }
            } else if faces.is_empty() {
                step.status = Status::Skipped;
                step.note = "no faces on the file's solid after the feature".into();
                Ok(())
            } else {
                let mut holes = None;
                read_class(&mut cx, &feats, f, class, &faces, &groups, &made, &mut holes, None).map(|note| {
                    step.note = note;
                    if matches!(class, Class::Cosmetic | Class::Fillet | Class::Extrude { .. }) && cx.tree.feats.len() == first {
                        step.status = Status::Skipped;
                    }
                    // a boss the file keeps as bodies of its own (merge result off) where it only touches the body: the
                    // file's solid after it has more bodies than the rebuilt document, which joined them; made a new body
                    let want = sb.body.lump_ids().count();
                    if want > 1 && cx.tree.feats.len() > first {
                        let count = |c: &Cx| c.sess.borrow_mut().rebuild(&c.tree.feats).ok().and_then(|(b, e)| b.filter(|_| e.is_empty())).map(|b| b.lump_ids().count());
                        let last = cx.tree.feats.len() - 1;
                        if cx.tree.feats[last].get_str("op") == Some("add") && count(&cx).is_some_and(|k| k < want) {
                            cx.tree.feats[last].set("op", "newBody");
                            if count(&cx) == Some(want) {
                                step.note.push_str("; a body of its own (the file keeps it apart from the body it touches)");
                            } else {
                                cx.tree.feats[last].set("op", "add");
                            }
                        }
                    }
                })
            };
            crate::profile::listed_depth(prev);
            crate::blend::all_edges(prev_all);
            crate::blend::from_state(prev_state);
            let Cx { tree: tr, notes: ns, sess: ss, names: nm, .. } = cx;
            tree = tr;
            sess = ss;
            let emitted = tree.feats.len() > first;
            if emitted && !(own_state && sb.sound()) {
                unchecked = true;
            }
            let mut fit = false;
            let good = r.is_ok()
                && (!own_state || !emitted || !sb.sound() || {
                    let redone = sess.borrow_mut().rebuild(&tree.feats);
                    let (vol, same) = match redone {
                        Ok((Some(b), errs)) if errs.is_empty() => {
                            let mp = ck_topo::mass::mass_props(&b);
                            let v = oracle::mass_match(&b, &sb);
                            fit = v == oracle::MassMatch::Close;
                            if std::env::var("SW_STEP_DIFF").is_ok_and(|d| d == f.name) {
                                for l in crate::fastverify::surface_diff(&sb.body, &b) {
                                    eprintln!("SW_STEP_DIFF   {l}");
                                }
                            }
                            (Some((mp.volume, mp.area, mp.com)), if keep { kept::same_solid(&b, &sb) } else { v != oracle::MassMatch::Differs })
                        }
                        other => {
                            if std::env::var("SW_STAGED_DEBUG").is_ok() {
                                eprintln!("STAGED step {} variant {variant}: the document does not rebuild: {}", f.name, match &other { Ok(_) => sess.borrow().error_details().join("; "), Err(e) => e.clone() });
                            }
                            (None, false)
                        }
                    };
                    if std::env::var("SW_STAGED_DEBUG").is_ok() && (!same || std::env::var("SW_STAGED_DUMP").is_ok_and(|d| f.name.contains(&d))) {
                        eprintln!("STAGED step {} variant {variant}: rebuilt (volume, area, com) {vol:?}, the file's solid {:.3}, {:.3} com {:?}", f.name, sb.volume(), ck_topo::mass::mass_props(&sb.body).area, sb.com());
                        for j in &tree.feats[first..] {
                            eprintln!("    {}", j.to_string().chars().take(1500).collect::<String>());
                        }
                        for &g in &faces {
                            let pts = crate::face_points(&m, g);
                            let (mut lo, mut hi) = (Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY), Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY));
                            for q in pts {
                                lo = Vec3::new(lo.x.min(q.x), lo.y.min(q.y), lo.z.min(q.z));
                                hi = Vec3::new(hi.x.max(q.x), hi.y.max(q.y), hi.z.max(q.z));
                            }
                            eprintln!("    own face {} area {:.4} box ({:.3} {:.3} {:.3})..({:.3} {:.3} {:.3}) tags {:?} {:?}", sb.body.face_id_str(g), m.area(g), lo.x, lo.y, lo.z, hi.x, hi.y, hi.z, sb.tags[g.idx()], m.kind(g));
                        }
                    }
                    same
                });
            tries.push(Try { feats: tree.feats[first..].to_vec(), ids: tree.ids.0, names: nm, step, r, notes: ns, good, fit: good && fit });
            if good || !matches!(class, Class::Extrude { .. }) {
                break;
            }
        }
        drop(limit);
        let pick = tries.iter().position(|x| x.good).or_else(|| tries.iter().position(|x| x.r.is_ok())).unwrap_or(0);
        let Try { feats: tf, ids: ti, names: read_names, step, r, notes: ns, fit, good } = tries.swap_remove(pick);
        if fit {
            fit_only.push(f.name.clone());
        }
        let mut step = step;
        // (`keep`: a step that does not give the file's solid after it, or changes it with nothing to show for it, is not read)
        // `shown`: the body is now the file's solid after the step
        let mut shown = false;
        let r = if keep && r.is_ok() && own_state {
            let untouched = tf.is_empty() && was.as_ref().is_some_and(|w| tree.feats[..first.min(tree.feats.len())] == w.0[..]);
            let before = if untouched { oracle::before(t.body, f.id).filter(|b| b.faults == 0) } else { None };
            if !tf.is_empty() {
                shown = sb.sound();
                if good && !(fit && how.exact) { r } else { Err("read back, but it does not give the file's solid after it".to_string()) }
            } else if before.as_ref().is_some_and(|b| kept::changed(b, &sb)) {
                Err(format!("it changes the solid, and what it did was not read ({})", step.note))
            } else {
                shown = (before.is_some() && stand.steps == steps.len()) || kept::stands(&mut sess.borrow_mut(), &tree.feats[..first.min(tree.feats.len())], &sb);
                if shown || before.is_some() { r } else { Err(format!("what it did was not read ({})", step.note)) }
            }
        } else {
            r
        };
        if pick == 1 {
            step.note.push_str("; ends from the faces of the file's solid after the feature (the listed depth does not give that solid)");
        }
        tree.feats.truncate(first);
        tree.feats.extend(tf);
        tree.ids.0 = ti;
        let noted = notes.len();
        notes.extend(ns);
        if let (true, Err(why)) = (keep, &r) {
            if let Some(w) = was {
                (tree.feats, ranges, made) = w;
            }
            tree.ids.0 = ids0;
            notes.truncate(noted);
            if fit {
                fit_only.pop();
            }
            ranges.push((first, first));
            step.status = Status::Kept;
            step.note = why.clone();
            held.push(steps.len());
            steps.push(step);
            if own_state {
                put(t, &sb, back, &mut stand, &mut tree, &sess, &mut named, &mut drafted, &mut made, &mut notes, &mut fit_only, &mut last_kept, &mut held, &mut steps, &mut ranges);
            }
            continue;
        }
        // the names the step gave, by the faces' ids
        for &g in &m.faces {
            let name = read_names.get(&g).cloned().or_else(|| piece_of(g, &named));
            if let (Some(name), Some(key)) = (name, sb.keys.get(g.idx()).copied().flatten()) {
                named.insert(key, Named { name, kind: m.kind(g).clone(), tags: ids(g) });
            }
        }
        if std::env::var("SW_STAGED_DEBUG").is_ok() {
            let un: Vec<String> = m.faces.iter().filter(|&&g| sb.keys.get(g.idx()).copied().flatten().is_none_or(|k| !named.contains_key(&k))).map(|&g| format!("{} {:?} tags {:?}", sb.body.face_id_str(g), sb.keys.get(g.idx()).copied().flatten(), sb.tags.get(g.idx()))).collect();
            if !un.is_empty() {
                eprintln!("STAGED after {}: {} face(s) of the file's solid have no name: {}", f.name, un.len(), un.iter().take(12).cloned().collect::<Vec<_>>().join("; "));
            }
        }
        match r {
            Ok(()) => {
                let (a, b) = if step.note.is_empty() && step.status == Status::Skipped { (first, first) } else { (first.min(tree.feats.len()), tree.feats.len()) };
                // (a move-face step rewrites the ranges itself and takes the last feature)
                let (a, b) = if f.kind == "Move Face" && step.status == Status::Rebuilt && faces.is_empty() { (b.saturating_sub(1), b) } else { (a, b) };
                made.insert(f.id, (a, b));
                ranges.push((a, b));
                if *class == Class::Draft && step.status == Status::Rebuilt {
                    for l in &mine {
                        if let (Some(face), Some(neutral)) = (sb.keys.get(l.face.idx()).copied().flatten(), NeutralKey::of(&l.neutral, &sb.keys)) {
                            drafted.push(Drafted { face, neutral, pos: k, feat: f.id, angle: l.angle, before: l.before.clone() });
                        }
                    }
                }
                steps.push(step);
                if shown {
                    stand = Stand { feats: tree.feats.clone(), ids: tree.ids.0, steps: steps.len(), notes: notes.len(), fits: fit_only.len(), drafted: drafted.len(), named: named.clone(), made: made.clone(), ranges: ranges.clone(), back: Some(back) };
                }
            }
            Err(why) => {
                tree.feats.truncate(first);
                ranges.push((first, first));
                step.status = Status::Unsupported;
                step.note = why.clone();
                fallback = Some(format!("{} ({}): {}", f.name, f.kind, why));
                steps.push(step);
                break;
            }
        }
    }
    if !held.is_empty() {
        let sb = oracle::state(t.body, 0).filter(|s| s.faults == 0)?;
        if !put(t, &sb, 0, &mut stand, &mut tree, &sess, &mut named, &mut drafted, &mut made, &mut notes, &mut fit_only, &mut last_kept, &mut held, &mut steps, &mut ranges) {
            return kept::give_up("the steps left cannot be kept");
        }
    }
    // (`SW_STAGED_WRITE=<file>`: every feature read, also those of the steps after the first that misses, as a part document)
    if let Ok(path) = std::env::var("SW_STAGED_WRITE") {
        let doc = Obj::new().put("format", "ck-part").put("version", 1.0).put("bodyRules", ck_model::BODY_RULES as f64).put("name", "staged read").put("features", ck_json::Json::Arr(tree.feats.clone())).build();
        let _ = std::fs::write(path, doc.to_string());
    }
    let mut hfeats = tree.feats.clone();
    hoist::apply(&mut hfeats, &mut ranges, &steps);
    notes.push("each feature read from the file's own solid after that feature (its saved states), in the order the file rebuilt them".to_string());
    let mut out = Outcome { features: hfeats, steps, body: None, verify: None, errors: vec![], fallback, notes, prefix: 0, remainder: None, checks: vec![], ranges };
    let t2 = Tagged { body: t.body, tags: t.tags.clone(), features: &feats, unit_mm: t.unit_mm, start: None };
    if keep && out.fallback.is_some() {
        return kept::give_up(out.fallback.as_deref().unwrap_or_default());
    }
    if out.fallback.is_some() {
        keep_prefix_by(&t2, &mut out, &sess, Some(&step_backs));
        return Some((out, !unchecked));
    }
    if out.features.is_empty() {
        return None;
    }
    let own = if keep { sess.borrow_mut().rebuild(&out.features).ok().and_then(|(b, e)| b.filter(|_| e.is_empty())) } else { None };
    if let Some((v, b)) = own.and_then(|b| Some((kept::identical(t.body, &b, &out.features)?, b))) {
        (out.verify, out.body) = (Some(v), Some(b));
    } else {
        let _limit = keep.then(|| ck_core::budget::RegenScope::start(Some(kept::CHECK_MS), 0.0));
        full_regen_in(&t2, &mut out, &sess);
        // (a comparison cut short leaves volume and area alone to say it is the same solid)
        if keep && ck_core::budget::ran_out() {
            return kept::give_up("no time to compare the whole with the file's solid");
        }
    }
    // the whole likewise: where a step was close only within the file's fit, the final solid keeps those fitted faces, and
    // the whole may differ from it by as much (`oracle::whole_fit_verdict`; the usual check failed on the volume alone)
    let mut whole_fit = None;
    if !fit_only.is_empty() && out.errors.is_empty() && out.fallback.as_deref().is_some_and(|w| w.starts_with("rebuilt body differs")) {
        if let (Some(v), Some(b)) = (out.verify.as_mut(), out.body.as_ref()) {
            let (mo, mn) = (ck_topo::mass::mass_props(t.body), ck_topo::mass::mass_props(b));
            let ff = oracle::bspline_area(t.body);
            let verdict = oracle::whole_fit_verdict(mn.volume - mo.volume, mo.volume, ff, mn.com.dist(mo.com), v.area_rel);
            if std::env::var("SW_STAGED_DEBUG").is_ok() {
                eprintln!("STAGED whole: volume {:.3} vs the file's {:.3} ({:+.3}), B-spline faces {:.3} mm2 (allows {:.3} mm3 on top of {:.3}), com {:.2e} apart, area {:.2e}: {verdict:?}", mn.volume, mo.volume, mn.volume - mo.volume, ff, oracle::STATE_FIT * ff, 1e-6 * mo.volume.abs(), mn.com.dist(mo.com), v.area_rel);
            }
            if verdict == oracle::MassMatch::Close {
                v.exact = false;
                v.close = true;
                out.fallback = None;
                whole_fit = Some((mn.volume - mo.volume, ff));
            }
        }
    }
    if let Some((dv, ff)) = whole_fit {
        out.notes.push(format!("close, not exact: the whole rebuild differs from the file's solid by {dv:.3} mm3 in volume, within the file's fit of its {ff:.1} mm2 of B-spline faces ({} mm times their area on top of 1e-6 of the volume)", oracle::STATE_FIT));
    }
    // a step that gives the file's solid after it only within the file's fit of its free-form faces makes the whole close
    if !fit_only.is_empty() {
        if let Some(v) = out.verify.as_mut().filter(|v| v.exact) {
            v.exact = false;
            v.close = true;
        }
        out.notes.push(format!("close, not exact: {} give(s) the file's solid after the feature only within the file's fit of its free-form faces (B-spline faces up to {} mm off the exact surface)", fit_only.join(", "), oracle::STATE_FIT));
    }
    if keep && out.fallback.is_some() {
        return kept::give_up(out.fallback.as_deref().unwrap_or_default());
    }
    if out.fallback.is_some() {
        keep_prefix_by(&t2, &mut out, &sess, Some(&step_backs));
    }
    Some((out, !unchecked))
}

/// Put the file's solid `back` changes before its final one in place for the steps `held` (`kept::push`); false when that
/// state is not solid (they stay held). The body it goes on has to be a solid of the file: where neither the last
/// comparison nor the file's solid before those steps shows that, the steps read since `stand` are kept with them.
#[allow(clippy::too_many_arguments)]
fn put(t: &Tagged, sb: &oracle::StateBody, back: usize, stand: &mut Stand, tree: &mut Tree, sess: &std::cell::RefCell<session::Session>, named: &mut HashMap<Key, Named>, drafted: &mut Vec<Drafted>, made: &mut HashMap<i64, (usize, usize)>, notes: &mut Vec<String>, fit_only: &mut Vec<String>, last: &mut Option<kept::Last>, held: &mut Vec<usize>, steps: &mut [Step], ranges: &mut Vec<(usize, usize)>) -> bool {
    let mut base = stand.back;
    // (steps that made no feature leave the body that was compared)
    if tree.feats != stand.feats {
        base = oracle::back_before(t.body, steps[held[0]].sw_id).filter(|&m| m > back);
        if !base.and_then(|m| oracle::state(t.body, m)).is_some_and(|s| kept::stands(&mut sess.borrow_mut(), &tree.feats, &s)) {
            for s in steps[stand.steps..held[0]].iter_mut() {
                s.status = Status::Kept;
                s.note = "read back, but the file keeps no solid that shows it was read right".into();
            }
            *held = (stand.steps..steps.len()).collect();
            (tree.feats, tree.ids.0, *named, *made) = (stand.feats.clone(), stand.ids, stand.named.clone(), stand.made.clone());
            ranges[..stand.steps].copy_from_slice(&stand.ranges);
            drafted.truncate(stand.drafted);
            notes.truncate(stand.notes);
            fit_only.truncate(stand.fits);
            base = stand.back;
        }
    }
    let of: Vec<kept::Of> = held.iter().map(|&i| (steps[i].sw_id, steps[i].name.clone(), steps[i].kind.clone())).collect();
    let known: HashMap<Key, String> = named.iter().map(|(k, n)| (*k, n.name.clone())).collect();
    let before = tree.feats.len();
    let Some(names) = kept::push(t.body, sb, back, base, tree, &mut sess.borrow_mut(), &known, last, of, &steps[held[0]].note) else { return false };
    // (a step that joins the last kept one takes its id, and its faces lie elsewhere now)
    if let Some(own) = last.as_ref().map(|l| format!("{}.", l.id)) {
        named.retain(|_, n| !n.name.starts_with(&own));
    }
    let m = Model::new(&sb.body);
    let at: HashMap<Key, FaceId> = kept::faces_by_key(sb).collect();
    for (key, name) in names {
        let Some(&g) = at.get(&key) else { continue };
        let tags = sb.tags.get(g.idx()).map(|v| v.iter().map(|t| t.0).collect::<std::collections::BTreeSet<_>>().into_iter().collect()).unwrap_or_default();
        named.insert(key, Named { name, kind: m.kind(g).clone(), tags });
    }
    // the feature belongs to the first step it stands for
    let n = tree.feats.len();
    for (j, &i) in held.iter().enumerate() {
        ranges[i] = if n > before && j == 0 { (n - 1, n) } else { (n, n) };
    }
    held.clear();
    *stand = Stand { feats: tree.feats.clone(), ids: tree.ids.0, steps: steps.len(), notes: notes.len(), fits: fit_only.len(), drafted: drafted.len(), named: named.clone(), made: made.clone(), ranges: ranges.clone(), back: Some(back) };
    true
}

/// The faces draft `f` tilted: the planar faces of the solid after it (`m`) that lay on another plane in the solid before
/// it (`before`, by the file's face ids), each with the plane it turned about. A face turns about the line its two planes
/// share; the neutral plane holds that line of every face, so it is a planar face of the solid that holds the lines of the
/// most faces (and stands across the faces, not along them). Where the solid has no flat face there (the draft names a
/// plane of the file's own, or a later cut took the face away), the plane is the one normal to a pull direction that holds
/// the lines of the most faces and that they make the draft's angle with. The angle is the one the face turned by: the
/// file's draft sets a face to its angle, and a face that leaned the other way turns further.
fn tilted(m: &Model, keys: &[Option<Key>], before: &HashMap<Key, Kind>, f: &SwFeature, pos: usize) -> Vec<Later> {
    // (face, plane before, hinge point and direction, angle)
    let mut found: Vec<(FaceId, Kind, Vec3, Vec3, f64)> = vec![];
    for &g in &m.faces {
        let Some(key) = keys.get(g.idx()).copied().flatten() else { continue };
        let (Kind::Plane { n, d }, Some(Kind::Plane { n: nb, d: db })) = (m.kind(g).clone(), before.get(&key).cloned()) else { continue };
        if oracle::same_plane((nb, db), (n, d)) {
            continue;
        }
        let u = nb.cross(n);
        let uu = u.dot(u);
        if uu < 1e-18 {
            continue;
        }
        let p = (n.cross(u) * db + u.cross(nb) * d) * (1.0 / uu);
        found.push((g, Kind::Plane { n: nb, d: db }, p, u.normalize(), uu.sqrt().asin().to_degrees()));
    }
    let holds = |h: FaceId, x: &(FaceId, Kind, Vec3, Vec3, f64)| -> bool {
        let (Kind::Plane { n: nh, d: dh }, Kind::Plane { n: nb, .. }) = (m.kind(h), &x.1) else { return false };
        nh.dot(x.3).abs() < 1e-7 && (nh.dot(x.2) - dh).abs() < 1e-6 * (1.0 + dh.abs()) && nh.dot(*nb).abs() < 0.5
    };
    let cands: Vec<FaceId> = m.faces.iter().copied().filter(|h| !found.iter().any(|x| x.0 == *h)).collect();
    let best = cands.iter().copied().map(|h| (found.iter().filter(|x| holds(h, x)).count(), h)).filter(|x| x.0 > 0).max_by(|a, b| a.0.cmp(&b.0).then(b.1.idx().cmp(&a.1.idx()))).map(|x| x.1);
    let listed = later_draft::angle(f);
    let turned = |by: f64| listed.filter(|a| (a.abs() - by.abs()).abs() < 1e-6).unwrap_or(by.abs());
    let mut levels: Vec<(Vec3, f64)> = vec![];
    let mut out = vec![];
    // a round wall the draft turned into a cone (same axis, the cone's radius at its origin the cylinder's): it turns about
    // the circle at that origin, so the neutral is a planar face normal to the axis through it
    for &g in &m.faces {
        let Some(key) = keys.get(g.idx()).copied().flatten() else { continue };
        let Some(was) = before.get(&key).cloned() else { continue };
        let (Kind::Cone { o, a, r0, half, .. }, Kind::Cyl { o: oc, a: ac, r, .. }) = (m.kind(g).clone(), was.clone()) else { continue };
        let size = 1.0 + o.len();
        if a.cross(ac).len() > 1e-7 || (o - oc).cross(ac).len() > 1e-6 * size || (r0 - r).abs() > 1e-6 * (1.0 + r) || half.abs() < 1e-9 {
            continue;
        }
        let on_neutral = |h: FaceId| matches!(m.kind(h), Kind::Plane { n, d } if n.dot(a).abs() > 1.0 - 1e-9 && (n.dot(o) - d).abs() < 1e-6 * size);
        levels.push((a, a.dot(o)));
        let neutral = m.faces.iter().copied().find(|&h| h != g && on_neutral(h)).map_or(Neutral::Level(a, a.dot(o)), Neutral::Face);
        out.push(Later { face: g, pos, feat: f.id, angle: turned(half.to_degrees()), neutral, before: was });
    }
    // the planes without a face the flat walls may have turned about: those of the round walls, and one normal to each
    // principal axis or to the lines of two of the walls, at the height of a wall's line
    let mut pulls = vec![Vec3::X, Vec3::Y, Vec3::Z];
    if let Some(u) = found.first().map(|x| x.3) {
        pulls.extend(found.iter().map(|x| u.cross(x.3)).find(|c| c.len() > 1e-3).map(|c| c.normalize()));
    }
    levels.extend(found.iter().flat_map(|x| pulls.iter().map(|&e| (e, e.dot(x.2)))));
    let lies = |l: &(Vec3, f64), x: &(FaceId, Kind, Vec3, Vec3, f64)| -> bool {
        let Kind::Plane { n, .. } = m.kind(x.0) else { return false };
        l.0.dot(x.3).abs() < 1e-7 && (l.0.dot(x.2) - l.1).abs() < 1e-6 * (1.0 + l.1.abs()) && (n.dot(l.0).abs().min(1.0).asin().to_degrees() - listed.unwrap_or(x.4).abs()).abs() < 1e-5
    };
    let level = levels.iter().map(|l| (found.iter().filter(|x| lies(l, x)).count(), *l)).rev().max_by_key(|x| x.0).map(|x| x.1);
    for x in &found {
        let neutral = match best.filter(|&h| holds(h, x)) {
            Some(h) => Some(h),
            None => cands.iter().copied().find(|&h| holds(h, x)),
        };
        let neutral = neutral.map(Neutral::Face).or_else(|| level.filter(|l| lies(l, x)).map(|l| Neutral::Level(l.0, l.1)));
        if let Some(neutral) = neutral {
            out.push(Later { face: x.0, pos, feat: f.id, angle: turned(x.4), neutral, before: x.1.clone() });
        }
    }
    out
}

/// The walls of extruded ellipses or splines draft `f` tilted (free-form faces, the draft's own tag absent): a face of
/// the solid after the draft (`m`) whose face before it (`b`, by the file's face ids) was swept straight along a
/// direction, now lies off that surface, and meets a planar face normal to the sweep along an edge that stayed on it
/// (the neutral: the wall turns about that rim).
fn tilted_swept(m: &Model, keys: &[Option<Key>], b: &oracle::StateBody, f: &SwFeature, pos: usize) -> Vec<Later> {
    let mb = Model::new(&b.body);
    let by_key: HashMap<Key, FaceId> = mb.faces.iter().filter_map(|&h| Some((b.keys.get(h.idx()).copied().flatten()?, h))).collect();
    let Some(angle) = later_draft::angle(f) else { return vec![] };
    let mut out = vec![];
    for &g in &m.faces {
        if !matches!(m.kind(g), Kind::Other(_)) {
            continue;
        }
        let Some(&h) = keys.get(g.idx()).copied().flatten().and_then(|k| by_key.get(&k)) else { continue };
        let Some(a) = crate::profile::swept_dir(&mb, h) else { continue };
        let was = &b.body.face(h).surface;
        let size = 1.0 + crate::face_points(m, g).iter().map(|p| p.len()).fold(0.0, f64::max);
        let off = |p: Vec3| was.distance(p) > 1e-6 * size;
        if !crate::face_points(m, g).into_iter().any(off) {
            continue;
        }
        let neutral = m.edges(g).into_iter().find_map(|e| {
            let n = m.across(e, g)?;
            let Kind::Plane { n: nn, .. } = m.kind(n) else { return None };
            let on = [m.p0(e), m.mid(e), m.p1(e)].iter().all(|&p| was.distance(p) < 1e-4 * size);
            (nn.dot(a).abs() > 1.0 - 1e-9 && on).then_some(n)
        });
        if let Some(neutral) = neutral {
            out.push(Later { face: g, pos, feat: f.id, angle, neutral: Neutral::Face(neutral), before: mb.kind(h).clone() });
        }
    }
    out
}

/// The bodies of `b`, each by the name of one of its faces: the body with the most faces, then the others. `None` when
/// it is one body.
fn bodies_by_name(b: &ck_topo::body::Body) -> Option<(String, Vec<String>)> {
    let mut lumps: Vec<(ck_topo::body::LumpId, usize, String)> = vec![];
    for g in b.face_ids() {
        let l = b.face_lump(g);
        match lumps.iter_mut().find(|x| x.0 == l) {
            Some(x) => x.1 += 1,
            None => lumps.push((l, 1, b.face_id_str(g))),
        }
    }
    if lumps.len() < 2 {
        return None;
    }
    lumps.sort_by(|x, y| y.1.cmp(&x.1));
    let mut names: Vec<String> = lumps.into_iter().map(|x| x.2).collect();
    let target = names.remove(0);
    Some((target, names))
}

/// One body of a solid: its volume and centre of mass, and the name of one of its faces.
struct LumpOf {
    lump: ck_topo::body::LumpId,
    volume: f64,
    com: Vec3,
    name: String,
}

/// Whether the file ends the extrude `id` on something other than a length: up to next, a vertex, a surface, a distance from
/// one, a body.
fn ends_on_faces(id: i64) -> bool {
    crate::sketch_profile::end_info(id).is_some_and(|x| matches!(x.0, 2..=5 | 7))
}

/// The features read for an extrude with its end on the next faces it meets in place of the depth read for it, where it is
/// one blind extrude.
fn up_to_next(feats: &[ck_json::Json]) -> Option<Vec<ck_json::Json>> {
    let (last, rest) = feats.split_last()?;
    if last.get_str("type") != Some("extrude") || last.get_str("end") != Some("blind") || rest.iter().any(|f| f.get_str("type") != Some("sketch")) {
        return None;
    }
    let ck_json::Json::Obj(kv) = last else { return None };
    let mut next = ck_json::Json::Obj(kv.iter().filter(|(k, _)| k != "depth").cloned().collect());
    next.set("end", "upToNext");
    Some(rest.iter().cloned().chain([next]).collect())
}

fn lumps_of(b: &ck_topo::body::Body) -> Vec<LumpOf> {
    let mut out: Vec<LumpOf> = vec![];
    for g in b.face_ids() {
        let l = b.face_lump(g);
        if !out.iter().any(|x| x.lump == l) {
            let mp = ck_topo::mass::mass_props(&ck_ops::interference::extract_lump(b, l));
            out.push(LumpOf { lump: l, volume: mp.volume, com: mp.com, name: b.face_id_str(g) });
        }
    }
    out
}

fn same_lump(a: &LumpOf, b: &LumpOf) -> bool {
    (a.volume - b.volume).abs() <= 1e-6 * b.volume.abs().max(1e-9) && a.com.dist(b.com) <= 1e-5 * (1.0 + b.volume.abs().cbrt())
}

/// A mirror that copied whole bodies: the plane (`n . p = c`) and the bodies it copied.
struct BodyMirror {
    n: Vec3,
    c: f64,
    sources: Vec<LumpOf>,
}

/// The mirror whose faces `own` are whole bodies of `b`: every such body is the image of another body of `b` in one plane
/// (equal volumes, the centres of mass mirror images). `None` when the faces are not whole bodies or no one plane serves.
fn body_mirror(b: &ck_topo::body::Body, own: &[FaceId]) -> Option<BodyMirror> {
    let all = lumps_of(b);
    let is_copy = |l: &LumpOf| b.face_ids().filter(|&g| b.face_lump(g) == l.lump).all(|g| own.contains(&g));
    let (copies, rest): (Vec<&LumpOf>, Vec<&LumpOf>) = all.iter().partition(|l| is_copy(l));
    if copies.is_empty() || own.iter().any(|&g| !copies.iter().any(|l| l.lump == b.face_lump(g))) {
        return None;
    }
    let size = 1.0 + all.iter().map(|l| l.volume.abs().cbrt()).fold(0.0, f64::max);
    for first in &rest {
        if (first.volume - copies[0].volume).abs() > 1e-6 * first.volume.abs() {
            continue;
        }
        let d = copies[0].com - first.com;
        if d.len() < 1e-6 * size {
            continue;
        }
        let mut n = d.normalize();
        let mut c = (copies[0].com + first.com).dot(n) / 2.0;
        if [n.x, n.y, n.z].into_iter().find(|v| v.abs() > 1e-9).unwrap_or(1.0) < 0.0 {
            n = n * -1.0;
            c = -c;
        }
        let image = |p: Vec3| p - n * (2.0 * (n.dot(p) - c));
        let sources: Option<Vec<&LumpOf>> = copies.iter().map(|k| rest.iter().copied().find(|s| (s.volume - k.volume).abs() <= 1e-6 * k.volume.abs() && image(s.com).dist(k.com) <= 1e-5 * size)).collect();
        if let Some(sources) = sources {
            return Some(BodyMirror { n, c, sources: sources.into_iter().map(|s| LumpOf { lump: s.lump, volume: s.volume, com: s.com, name: s.name.clone() }).collect() });
        }
    }
    None
}

/// A circular pattern that copied whole bodies: the axis (through `o` along `a`) and each copy as the body it turns and
/// the turn (radians).
struct BodyTurn {
    o: Vec3,
    a: Vec3,
    copies: Vec<(LumpOf, f64)>,
}

/// The circular pattern whose faces `own` are whole bodies of `b`, each the turn of another body of `b` about one axis
/// (equal volumes, the centres of mass at the same height on the axis and the same distance from it, and the body's
/// boundary points turned onto the copy's boundary: a seed and its mirror image share the circle of their centres of
/// mass): a world axis through the origin, else the axis of the circle through three centres of mass. `None` when no
/// such axis serves.
fn body_turn(b: &ck_topo::body::Body, own: &[FaceId]) -> Option<BodyTurn> {
    let all = lumps_of(b);
    let is_copy = |l: &LumpOf| b.face_ids().filter(|&g| b.face_lump(g) == l.lump).all(|g| own.contains(&g));
    let (copies, rest): (Vec<&LumpOf>, Vec<&LumpOf>) = all.iter().partition(|l| is_copy(l));
    if copies.is_empty() || own.iter().any(|&g| !copies.iter().any(|l| l.lump == b.face_lump(g))) {
        return None;
    }
    let size = 1.0 + all.iter().map(|l| l.volume.abs().cbrt()).fold(0.0, f64::max);
    let tol = 1e-5 * size;
    let m = Model::new(b);
    let points = |l: &LumpOf| -> Vec<Vec3> { ck_topo::mass::lump_faces(b, l.lump).into_iter().flat_map(|g| crate::face_points(&m, g)).step_by(3).take(40).collect() };
    let solids: Vec<(ck_topo::body::LumpId, ck_topo::body::Body)> = copies.iter().map(|k| (k.lump, ck_ops::interference::extract_lump(b, k.lump))).collect();
    let mut axes: Vec<(Vec3, Vec3)> = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0)].into_iter().map(|a| (Vec3::ZERO, a)).collect();
    if let (Some(p), [k0, k1, ..]) = (rest.iter().find(|s| (s.volume - copies[0].volume).abs() <= 1e-6 * s.volume.abs()), copies.as_slice()) {
        let (u, v) = (k0.com - p.com, k1.com - p.com);
        let w = u.cross(v);
        if w.len() > 1e-9 * size * size {
            let c = p.com + (w.cross(u) * v.dot(v) + v.cross(w) * u.dot(u)) * (1.0 / (2.0 * w.dot(w)));
            axes.push((c, w.normalize()));
        }
    }
    for (o, a) in axes {
        let rad = |p: Vec3| {
            let q = p - o;
            q - a * q.dot(a)
        };
        let turn = |p: Vec3, t: f64| {
            let v = p - o;
            o + v * t.cos() + a.cross(v) * t.sin() + a * (a.dot(v) * (1.0 - t.cos()))
        };
        let mut found: Vec<(LumpOf, f64)> = vec![];
        for (k, (_, solid)) in copies.iter().zip(&solids) {
            let rk = rad(k.com);
            let inside = ck_ops::contain::Containment::new(solid, 1e-6);
            let hit = rest.iter().filter(|s| (s.volume - k.volume).abs() <= 1e-6 * k.volume.abs()).find_map(|s| {
                let r0 = rad(s.com);
                if r0.len() < tol || ((k.com - o).dot(a) - (s.com - o).dot(a)).abs() > tol || (rk.len() - r0.len()).abs() > tol {
                    return None;
                }
                let t = a.dot(r0.cross(rk)).atan2(r0.dot(rk));
                points(s).into_iter().all(|q| inside.classify_point(turn(q, t), tol) == ck_ops::contain::Loc::On).then(|| (LumpOf { lump: s.lump, volume: s.volume, com: s.com, name: s.name.clone() }, t))
            });
            match hit {
                Some(h) => found.push(h),
                None => break,
            }
        }
        if found.len() == copies.len() {
            return Some(BodyTurn { o, a, copies: found });
        }
    }
    None
}

/// A rigid motion: a turn by `angle` (radians) about `axis` through the origin, then the move `t`.
struct Motion {
    axis: Vec3,
    angle: f64,
    t: Vec3,
    /// The turn as a pair of frames: the first carried onto the second.
    from: [Vec3; 3],
    to: [Vec3; 3],
    /// Each face of the solid after the motion with the face of the solid before it that it is.
    faces: Vec<(FaceId, FaceId)>,
}

impl Motion {
    fn turn(&self, v: Vec3) -> Vec3 {
        self.to[0] * self.from[0].dot(v) + self.to[1] * self.from[1].dot(v) + self.to[2] * self.from[2].dot(v)
    }
    fn still(&self, size: f64) -> bool {
        self.angle == 0.0 && self.t.len() < 1e-7 * size
    }
}

/// The rigid motion that carries the file's solid `a` onto `b`, a solid of the same faces under other ids (a body move
/// gives the body and its faces new ids): the turn from two planar faces that are not parallel and the faces of `b` of
/// their areas, the move from the centres of mass, taken when it carries every face of `a` onto a face of `b` (the same
/// area, the middle of its edges in the same place). `None` when no such motion is found.
fn motion(a: &oracle::StateBody, b: &oracle::StateBody) -> Option<Motion> {
    struct Fact {
        f: FaceId,
        area: f64,
        mid: Vec3,
        n: Option<Vec3>,
    }
    let facts = |s: &oracle::StateBody| -> Vec<Fact> {
        let m = Model::new(&s.body);
        m.faces
            .iter()
            .map(|&f| {
                let pts = crate::face_points(&m, f);
                let mid = pts.iter().fold(Vec3::new(0.0, 0.0, 0.0), |x, &p| x + p) * (1.0 / pts.len().max(1) as f64);
                Fact { f, area: m.area(f), mid, n: if let Kind::Plane { n, .. } = m.kind(f) { Some(*n) } else { None } }
            })
            .collect()
    };
    let (fa, fb) = (facts(a), facts(b));
    if fa.len() != fb.len() {
        return None;
    }
    let size = 1.0 + a.volume().abs().cbrt();
    let same_area = |x: f64, y: f64| (x - y).abs() <= 1e-6 * x.abs().max(y.abs()).max(1e-9);
    let by_area = |v: &[Fact], k: Option<Vec3>| -> Option<usize> { (0..v.len()).filter(|&i| v[i].n.is_some_and(|n| k.is_none_or(|k| n.dot(k).abs() < 0.9))).max_by(|&i, &j| v[i].area.total_cmp(&v[j].area)) };
    let i1 = by_area(&fa, None)?;
    let n1 = fa[i1].n?;
    let i2 = by_area(&fa, Some(n1))?;
    let n2 = fa[i2].n?;
    let frame = |u: Vec3, v: Vec3| {
        let w = u.cross(v).normalize();
        [u, w, u.cross(w)]
    };
    for c1 in fb.iter().filter(|x| x.n.is_some() && same_area(x.area, fa[i1].area)) {
        for c2 in fb.iter().filter(|x| x.n.is_some() && same_area(x.area, fa[i2].area)) {
            let (m1, m2) = (c1.n?, c2.n?);
            if (m1.dot(m2) - n1.dot(n2)).abs() > 1e-7 {
                continue;
            }
            let mut mv = Motion { axis: Vec3::new(0.0, 0.0, 1.0), angle: 0.0, t: Vec3::new(0.0, 0.0, 0.0), from: frame(n1, n2), to: frame(m1, m2), faces: vec![] };
            mv.t = b.com() - mv.turn(a.com());
            let mut free: Vec<&Fact> = fb.iter().collect();
            let mut pairs = vec![];
            for x in &fa {
                let at = mv.turn(x.mid) + mv.t;
                match free.iter().position(|y| same_area(x.area, y.area) && y.mid.dist(at) <= 1e-5 * size) {
                    Some(k) => pairs.push((free.swap_remove(k).f, x.f)),
                    None => break,
                }
            }
            if pairs.len() != fa.len() {
                continue;
            }
            mv.faces = pairs;
            let (rx, ry, rz) = (mv.turn(Vec3::new(1.0, 0.0, 0.0)), mv.turn(Vec3::new(0.0, 1.0, 0.0)), mv.turn(Vec3::new(0.0, 0.0, 1.0)));
            let angle = ((rx.x + ry.y + rz.z - 1.0) / 2.0).clamp(-1.0, 1.0).acos();
            let raw = Vec3::new(ry.z - rz.y, rz.x - rx.z, rx.y - ry.x);
            if angle >= 1e-9 {
                mv.angle = angle;
                mv.axis = if raw.len() > 1e-6 {
                    raw.normalize()
                } else {
                    // (a half turn: the axis is the direction the turn leaves in place)
                    let c = [rx + Vec3::new(1.0, 0.0, 0.0), ry + Vec3::new(0.0, 1.0, 0.0), rz + Vec3::new(0.0, 0.0, 1.0)];
                    c.into_iter().max_by(|p, q| p.len().total_cmp(&q.len()))?.normalize()
                };
            }
            return Some(mv);
        }
    }
    None
}

/// One feature read on its own from the file's states: the file's solid before it is the start body (`importBody`), the
/// feature is read from the solid after it, and the two are run (see [`one_step`]).
#[derive(Debug, Clone)]
pub struct OneStep {
    pub note: String,
    /// The features read for the step (after the start body `F1`).
    pub feats: Vec<ck_json::Json>,
    /// Volume and centre of mass: the file's solid before the feature, after it, and the start body with the step run.
    pub before: (f64, Vec3),
    pub file: (f64, Vec3),
    pub ours: Option<(f64, Vec3)>,
    /// Regen errors of the run.
    pub errors: Vec<String>,
    /// The run gives the file's solid after the feature (volume 1e-6 relative and centre of mass, `oracle::same_mass`).
    pub same: bool,
}

/// Read the feature named `name` alone: from the file's solid after it, on the file's solid before it, whatever the
/// steps before it give. For checking one reader on a part whose history stops earlier (a research tool: the result is
/// no history of the part).
pub fn one_step(t: &Tagged, name: &str) -> Result<OneStep, String> {
    let f = t.features.iter().find(|f| f.name == name).ok_or_else(|| format!("no feature named {name}"))?;
    let class = classify(f);
    if matches!(class, Class::Skip | Class::Draft | Class::SheetRules) {
        return Err(format!("{} ({}) is not read on its own", f.name, f.kind));
    }
    let b0 = oracle::before(t.body, f.id).filter(|s| s.faults == 0).ok_or("the file keeps no sound state before the feature")?;
    let b1 = oracle::after(t.body, f.id).filter(|s| s.faults == 0).ok_or("the file keeps no sound state after the feature")?;
    let start = std::rc::Rc::new(b0.body.clone());
    let sess: std::cell::RefCell<session::Session> = std::cell::RefCell::new(session::Session::with_start(Some(start.clone())));
    let mut tree = Tree::default();
    let sid = tree.ids.next();
    tree.push(crate::imported::start_feature(&sid, "start"));
    // the start body's faces by their names in the rebuilt document (the body is put in place face for face)
    let (rb, _) = sess.borrow_mut().rebuild(&tree.feats)?;
    let rb = rb.ok_or("the start body does not build")?;
    if rb.faces.len() != start.faces.len() {
        return Err("the start body changed its faces when put in place".into());
    }
    let m0 = Model::new(&start);
    let mut by_key: HashMap<Key, String> = HashMap::new();
    for &g in &m0.faces {
        if let Some(k) = b0.keys.get(g.idx()).copied().flatten() {
            by_key.insert(k, rb.face_id_str(g));
        }
    }
    let m = Model::new(&b1.body);
    let mut names: HashMap<FaceId, String> = HashMap::new();
    let mut groups: HashMap<i64, Vec<FaceId>> = HashMap::new();
    for &g in &m.faces {
        let tg: Vec<i64> = b1.tags.get(g.idx()).map(|v| v.iter().map(|x| x.0).collect()).unwrap_or_default();
        for id in tg.iter().copied().collect::<std::collections::BTreeSet<_>>() {
            groups.entry(id).or_default().push(g);
        }
        if tg.contains(&f.id) {
            continue;
        }
        if let Some(n) = b1.keys.get(g.idx()).copied().flatten().and_then(|k| by_key.get(&k)) {
            names.insert(g, n.clone());
        }
    }
    let faces = groups.get(&f.id).cloned().unwrap_or_default();
    if faces.is_empty() {
        return Err("the feature has no faces on the file's solid after it".into());
    }
    let prev_all = crate::blend::all_edges(true);
    let mut cx = Cx { m: &m, tags: &b1.tags, unit_mm: t.unit_mm, tree, names, notes: vec![], later: vec![], undrafted: None, sess, shift: HashMap::new(), regen_failed: false, start_names: HashMap::new() };
    let mut holes = None;
    let r = read_class(&mut cx, t.features, f, &class, &faces, &groups, &HashMap::new(), &mut holes, None);
    crate::blend::all_edges(prev_all);
    let note = r?;
    let feats = cx.tree.feats.clone();
    let (body, errors) = cx.sess.borrow_mut().rebuild(&feats)?;
    let ours = body.as_ref().map(|b| {
        let mp = ck_topo::mass::mass_props(b);
        (mp.volume, mp.com)
    });
    let same = errors.is_empty() && body.as_ref().is_some_and(|b| oracle::same_mass(b, &b1));
    let errors = if errors.is_empty() { errors } else { cx.sess.borrow().error_details() };
    // (`SW_ONE_DEBUG`: the start body's edge at every pick point of the features read: length and the faces' angle)
    if std::env::var("SW_ONE_DEBUG").is_ok() {
        for j in &feats[1..] {
            for e in j.get("edges").and_then(|a| a.as_arr()).map(|a| a.to_vec()).unwrap_or_default() {
                let Some(at) = e.get("at").and_then(|a| a.as_arr()).map(|a| a.iter().filter_map(|x| x.as_f64()).collect::<Vec<f64>>()) else { continue };
                let p = Vec3::new(at[0], at[1], at[2]);
                for ed in rb.edge_ids() {
                    let x = rb.edge(ed);
                    let d = ck_ops::boolean::imprint::dist_in_range(&x.curve, (x.t0, x.t1), p).1;
                    if d < 1e-4 {
                        let fs = rb.edge_faces(ed);
                        eprintln!("  pick {:?}: start edge len {:.4} d {:.1e} faces {:?} curve {:?}", at, rb.edge_length(ed), d, fs.iter().map(|&g| rb.face_id_str(g)).collect::<Vec<_>>(), std::mem::discriminant(&x.curve));
                    }
                }
            }
        }
    }
    Ok(OneStep { note, feats: feats[1..].to_vec(), before: (b0.volume(), b0.com()), file: (b1.volume(), b1.com()), ours, errors, same })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The features `feats`, then those of one step of the file, `step` (a draft or a move-face of size `size`), built; the
    /// step read back from the two solids, put on `feats`, and built again: what the reader says of it, with the solid it
    /// gives and the one it should.
    fn read_back(feats: &str, step: &str, kind: &str, size: f64) -> (Result<(String, Status), String>, [(f64, f64, Vec3); 2], Vec<Json>) {
        let list = |s: &str| match ck_json::parse(s) {
            Ok(Json::Arr(v)) => v,
            x => panic!("{x:?}"),
        };
        let build = |fs: &[Json]| {
            let (b, errs) = ck_recog::rebuild::rebuild(fs).unwrap();
            assert!(errs.is_empty(), "{errs:?}");
            b.unwrap()
        };
        let feats = list(feats);
        let mut all = feats.clone();
        all.extend(list(step));
        let (was, now) = (build(&feats), build(&all));
        // (a face keeps its name through the draft, as it keeps its id in the file)
        let mut ids: Vec<String> = was.face_ids().map(|f| was.face_id_str(f)).collect();
        ids.sort();
        let keys = |b: &ck_topo::body::Body| -> Vec<Option<Key>> { (0..b.faces.len()).map(|i| ids.iter().position(|x| *x == b.face_id_str(FaceId(i as u32))).map(|k| (1, k as i64))).collect() };
        let (kw, kn) = (keys(&was), keys(&now));
        let (mw, m) = (Model::new(&was), Model::new(&now));
        let before: HashMap<Key, Kind> = mw.faces.iter().filter_map(|&f| Some((kw[f.idx()]?, mw.kind(f).clone()))).collect();
        let f = SwFeature { id: 50, name: format!("{kind}1"), kind: kind.into(), dims: vec![ck_sldprt::meta::SwDim { name: "D1".into(), text: size.to_string(), value: Some(size) }] };
        let later = if kind == "Draft" { tilted(&m, &kn, &before, &f, 9) } else { vec![] };
        let tags = vec![vec![]; now.faces.len()];
        let names = m.faces.iter().map(|&g| (g, now.face_id_str(g))).collect();
        let mut tree = Tree { feats, ..Default::default() };
        tree.ids.0 = 50;
        let mut cx = Cx { m: &m, tags: &tags, unit_mm: 1.0, tree, names, notes: vec![], later, undrafted: None, sess: Default::default(), shift: HashMap::new(), regen_failed: false, start_names: HashMap::new() };
        let r = if kind == "Draft" { later_draft::rebuild(&mut cx, &f) } else { moveface::from_states(&mut cx, &f, &kn, &before).map(|n| (n, Status::Rebuilt)).ok_or("not read".into()) };
        let mp = |b: &ck_topo::body::Body| {
            let p = ck_topo::mass::mass_props(b);
            (p.volume, p.area, p.com)
        };
        let feats = cx.tree.feats;
        let got = mp(&build(&feats));
        (r, [got, mp(&now)], feats)
    }

    fn same(x: [(f64, f64, Vec3); 2]) -> bool {
        (x[0].0 - x[1].0).abs() < 1e-7 * x[1].0 && (x[0].1 - x[1].1).abs() < 1e-7 * x[1].1 && x[0].2.dist(x[1].2) < 1e-6
    }

    /// A post 30 high on a plate, drafted about a plane 12 up the post, where no flat face lies.
    #[test]
    fn a_draft_about_a_plane_without_a_face_is_read() {
        let post = r#"[{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"c","x":4,"y":-3}],"entities":[{"type":"circle","id":"w","c":"c","r":9}],"constraints":[]},
            {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":30},
            {"type":"plane","id":"F3","mode":"offset","base":{"kind":"std","id":"top"},"offset":12}]"#;
        let box_ = r#"[{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"a","x":-10,"y":-6},{"id":"b","x":14,"y":-6},{"id":"c","x":14,"y":8},{"id":"d","x":-10,"y":8}],"entities":[{"type":"line","id":"e1","p1":"a","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"c"},{"type":"line","id":"e3","p1":"c","p2":"d"},{"type":"line","id":"e4","p1":"d","p2":"a"}],"constraints":[]},
            {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":30},
            {"type":"plane","id":"F3","mode":"offset","base":{"kind":"std","id":"top"},"offset":12}]"#;
        for (feats, faces) in [(post, r#""F2.S.w""#), (box_, r#""F2.S.e1""#), (box_, r#""F2.S.e1","F2.S.e2","F2.S.e4""#)] {
            for a in [2.0, -2.0] {
                let draft = format!(r#"[{{"type":"draft","id":"F4","neutral":{{"kind":"feature","id":"F3"}},"faces":[{faces}],"angle":{a}}}]"#);
                let (r, x, feats) = read_back(feats, &draft, "Draft", 2.0);
                let (note, status) = r.unwrap();
                assert!(status == Status::Rebuilt && note.contains("the plane at 12.0000"), "{faces} {a}: {status:?} {note}");
                assert!(same(x), "{faces} {a}: {x:?}");
                assert_eq!(feats.iter().filter(|f| f.get_str("type") == Some("draft")).count(), 1);
            }
        }
    }

    /// The file's draft sets a wall to its angle: one that leaned out by 1 degree and leans in by 1 after it turned by 2.
    #[test]
    fn a_wall_that_leaned_the_other_way_turns_further() {
        let feats = r#"[{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"a","x":-10,"y":-6},{"id":"b","x":14,"y":-6},{"id":"c","x":14,"y":8},{"id":"d","x":-10,"y":8}],"entities":[{"type":"line","id":"e1","p1":"a","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"c"},{"type":"line","id":"e3","p1":"c","p2":"d"},{"type":"line","id":"e4","p1":"d","p2":"a"}],"constraints":[]},
            {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":30},
            {"type":"draft","id":"F3","neutral":{"kind":"std","id":"top"},"faces":["F2.S.e1","F2.S.e2"],"angle":1}]"#;
        // (e1 leans the other way after it, e3 stood straight)
        let draft = r#"[{"type":"draft","id":"F4","neutral":{"kind":"std","id":"top"},"faces":["F2.S.e1"],"angle":-2},{"type":"draft","id":"F5","neutral":{"kind":"std","id":"top"},"faces":["F2.S.e3"],"angle":-1}]"#;
        let (r, x, feats) = read_back(feats, draft, "Draft", 1.0);
        let (note, status) = r.unwrap();
        assert!(status == Status::Rebuilt && same(x), "{status:?} {note} {x:?}");
        let mut turned: Vec<f64> = feats[3..].iter().filter_map(|f| f.get("angle").and_then(|a| a.as_f64())).map(f64::abs).collect();
        turned.sort_by(f64::total_cmp);
        assert_eq!(turned, [1.0, 2.0], "{note}");
    }

    /// Faces moved out or in by one distance: a flat one, a round wall, a cone, the wall of a hole, and two at once. What the
    /// solids do not show as such a move (a wall moved by another distance than the file lists, a tilt) is not read as one.
    #[test]
    fn a_moved_face_is_read_from_the_solids_around_it() {
        let feats = r#"[{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"c","x":4,"y":-3}],"entities":[{"type":"circle","id":"w","c":"c","r":20}],"constraints":[]},
            {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":30},
            {"type":"sketch","id":"F3","plane":{"kind":"std","id":"top"},"points":[{"id":"c","x":4,"y":-3}],"entities":[{"type":"circle","id":"h","c":"c","r":7}],"constraints":[]},
            {"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"throughBoth"},
            {"type":"draft","id":"F5","neutral":{"kind":"std","id":"top"},"faces":["F2.S.w"],"angle":3}]"#;
        let plain = &feats[..feats.find(",\n            {\"type\":\"draft\"").unwrap()];
        let plain = format!("{plain}]");
        for (feats, faces) in [(plain.as_str(), r#""F2.C1""#), (&plain, r#""F2.S.w""#), (&plain, r#""F4.S.h""#), (feats, r#""F2.S.w""#), (&plain, r#""F2.S.w","F2.C1""#)] {
            for d in [1.5, -1.5] {
                let step = format!(r#"[{{"type":"moveFace","id":"F6","faces":[{faces}],"mode":"offset","distance":{d}}}]"#);
                let (r, x, feats) = read_back(feats, &step, "Move Face", 1.5);
                let (note, _) = r.unwrap_or_else(|e| panic!("{faces} {d}: {e}"));
                assert!(same(x), "{faces} {d}: {note} {x:?}");
                assert_eq!(feats.last().and_then(|f| f.get("distance")).and_then(|x| x.as_f64()), Some(d));
                assert!(read_back(&plain, &step, "Move Face", 2.0).0.is_err(), "{faces} {d}: another distance");
            }
        }
        let tilt = r#"[{"type":"draft","id":"F6","neutral":{"kind":"std","id":"top"},"faces":["F2.S.w"],"angle":1.5}]"#;
        assert!(read_back(&plain, tilt, "Move Face", 1.5).0.is_err());
    }

    /// A round post under a sloping roof, read with one depth, and the same one up to the next face: it ends on the slope.
    #[test]
    fn a_post_read_with_a_depth_goes_up_to_the_next_face() {
        // (a bracket open to the right, its roof rising from 25 to 35 over x = 5 .. 40)
        let bracket = r#"[{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"a","x":0,"y":0},{"id":"b","x":40,"y":0},{"id":"c","x":40,"y":5},{"id":"d","x":5,"y":5},{"id":"e","x":5,"y":25},{"id":"f","x":40,"y":35},{"id":"g","x":40,"y":45},{"id":"h","x":0,"y":45}],"entities":[{"id":"e1","type":"line","p1":"a","p2":"b"},{"id":"e2","type":"line","p1":"b","p2":"c"},{"id":"e3","type":"line","p1":"c","p2":"d"},{"id":"e4","type":"line","p1":"d","p2":"e"},{"id":"e5","type":"line","p1":"e","p2":"f"},{"id":"e6","type":"line","p1":"f","p2":"g"},{"id":"e7","type":"line","p1":"g","p2":"h"},{"id":"e8","type":"line","p1":"h","p2":"a"}],"constraints":[]},
            {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"mid","depth":20},
            {"type":"plane","id":"F3","mode":"offset","base":{"kind":"std","id":"top"},"offset":5}]"#;
        let post = r#"[{"type":"sketch","id":"F4","plane":{"kind":"feature","id":"F3"},"points":[{"id":"c","x":15,"y":0}],"entities":[{"type":"circle","id":"w","c":"c","r":4}],"constraints":[]},
            {"type":"extrude","id":"F5","op":"add","sketch":"F4","end":"blind","depth":20}]"#;
        let list = |s: &str| ck_json::parse(s).unwrap().as_arr().unwrap().to_vec();
        let volume = |step: &[Json]| {
            let all: Vec<Json> = list(bracket).into_iter().chain(step.iter().cloned()).collect();
            let (b, errs) = ck_recog::rebuild::rebuild(&all).unwrap();
            assert!(errs.is_empty(), "{errs:?}");
            ck_topo::mass::mass_props(&b.unwrap()).volume
        };
        let (none, read, next) = (volume(&[]), list(post), up_to_next(&list(post)).unwrap());
        let disc = std::f64::consts::PI * 16.0;
        assert!((volume(&read) - none - disc * 20.0).abs() < 1e-6);
        // (the slope over the middle of the post, 20 + 10 / 3.5 above its foot)
        let end = volume(&next) - none;
        assert!((end - disc * (20.0 + 10.0 / 3.5)).abs() < 1e-6, "{end}");
        assert!(next[1].get("depth").is_none() && next[1].get_str("id") == Some("F5"));
        // a middle-plane extrude, or one with another feature beside it, has no next face to go to
        let of = |from: &str, to: &str| up_to_next(&list(&post.replace(from, to)));
        assert!(of("\"blind\"", "\"mid\"").is_none() && of("\"type\":\"sketch\"", "\"type\":\"plane\"").is_none());
    }

    /// The small cube with a hole (`ck-sldprt` tests/fixtures), its cube read `h` high (10 is right) by a feature the file
    /// is taken to keep no solid after, and its hole not read.
    fn kept_after_a_cube(h: f64) -> (Vec<Json>, Vec<Step>, Vec<(usize, usize)>) {
        let data = std::fs::read(std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../ck-sldprt/tests/fixtures/sw2022_cube_hole_5mm.sldprt")).unwrap();
        let imp = ck_sldprt::import_sldprt(&data).unwrap();
        let t = Tagged::from_import(&imp);
        let (lo, hi) = oracle::state(t.body, 1).unwrap().body.bbox();
        let p = |id: &str, x: f64, y: f64| Obj::new().put("id", id).put("x", x).put("y", y).build();
        let l = |id: &str, a: &str, b: &str| Obj::new().put("id", id).put("type", "line").put("p1", a).put("p2", b).build();
        let std = |kind: &str, id: &str| Obj::new().put("kind", kind).put("id", id).build();
        let mut tree = Tree::default();
        tree.ids.0 = 3;
        tree.push(Obj::new().put("type", "plane").put("id", "F1").put("base", std("std", "front")).put("offset", lo.z).build());
        let sketch = Obj::new().put("type", "sketch").put("id", "F2").put("plane", std("feature", "F1")).put("points", Json::Arr(vec![p("a", lo.x, lo.y), p("b", hi.x, lo.y), p("c", hi.x, hi.y), p("d", lo.x, hi.y)]));
        tree.push(sketch.put("entities", Json::Arr(vec![l("e1", "a", "b"), l("e2", "b", "c"), l("e3", "c", "d"), l("e4", "d", "a")])).put("constraints", Json::Arr(vec![])).build());
        tree.push(Obj::new().put("type", "extrude").put("id", "F3").put("op", "add").put("sketch", "F2").put("end", "blind").put("depth", h).build());
        let cut = t.features.iter().find(|f| f.name == "Cut-Extrude1").unwrap();
        let step = |id: i64, name: &str, status: Status| Step { sw_id: id, name: name.into(), kind: String::new(), faces: 0, status, note: String::new() };
        let mut steps = vec![step(999, "Cube", Status::Rebuilt), step(cut.id, "Hole", Status::Kept)];
        let mut ranges = vec![(0, 3), (3, 3)];
        let sb = oracle::state(t.body, 0).unwrap();
        let done = put(&t, &sb, 0, &mut Stand::default(), &mut tree, &Default::default(), &mut HashMap::new(), &mut vec![], &mut HashMap::new(), &mut vec![], &mut vec![], &mut None, &mut vec![1], &mut steps, &mut ranges);
        assert!(done);
        (tree.feats, steps, ranges)
    }

    #[test]
    fn a_kept_step_goes_on_features_that_make_the_files_solid_before_it() {
        let (feats, steps, ranges) = kept_after_a_cube(10.0);
        assert_eq!((feats.len(), ranges), (4, vec![(0, 3), (3, 4)]));
        assert_eq!(feats[3].get("base").and_then(|x| x.as_f64()), Some(1.0));
        assert_eq!((steps[0].status.clone(), steps[1].status.clone()), (Status::Rebuilt, Status::Kept));
    }

    /// A feature read wrong that the file keeps no solid after is not hidden under the next kept step.
    #[test]
    fn features_that_do_not_make_it_are_kept_with_the_step() {
        let (feats, steps, ranges) = kept_after_a_cube(9.0);
        assert_eq!((feats.len(), ranges), (1, vec![(0, 1), (1, 1)]));
        assert_eq!((feats[0].get("replace").and_then(|x| x.as_bool()), feats[0].get("steps").and_then(|x| x.as_arr()).map(|x| x.len())), (Some(true), Some(2)));
        assert!(steps.iter().all(|s| s.status == Status::Kept));
    }
}
