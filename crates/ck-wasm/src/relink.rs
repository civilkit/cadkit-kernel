//! A sketch redrawn with new curve ids: which new curve stands where an old one stood, and the rewrite of the references
//! that named the old ones (`F2.S.<line>` face ids, revolve axes, `{sketch, entity}` references).
//!
//! The correspondence is by the drawing alone and never a guess. Each curve is described by its type and by where its
//! points sit *in order* among all the x and y values of the sketch (radii: in order among the radii), so a resize,
//! a move or a stretch of the same drawing gives the same description. Nothing is matched unless the two sketches have
//! exactly the same set of descriptions and every id they share still describes the same curve; a description held by
//! two removed or two added curves is a tie and is left alone.
//!
//! The same order is not enough to follow a reference on its own (a deleted hole and another one drawn elsewhere read
//! the same). The match is followed only when the whole drawing moved by one `x' = a x + b`, `y' = c y + d` (a and c
//! positive) and the radii by one factor; otherwise it is offered as `tied`, for the app to ask. A map with two unknowns
//! fits any two values, so where an axis has fewer than three (and no closed outline spans it) a free-standing curve (a
//! circle, a lone line) is followed only to the very same place. Width and height that swapped read as a quarter turn,
//! and nothing is followed. Nor is a curve followed that may as well have stayed: its successor lands exactly where
//! another old curve was, or a new curve sits exactly where it was (a row shifted by one pitch). Limits of matching by
//! position: a turn that also changes the proportions reads as a resize, and a lone outline deleted with a different one
//! drawn elsewhere reads as a move and resize.
//! The coordinates are the stored ones, not what a parameter may solve them to.

use ck_json::Json;
use std::collections::{BTreeMap, HashMap, HashSet};

/// What became of the curves of one redrawn sketch.
#[derive(Default, Debug)]
pub struct SketchMap {
    pub sketch: String,
    /// old curve id -> (new curve id, drawn the other way round)
    pub to: HashMap<String, (String, bool)>,
    /// old curve id -> the new ids it may mean, not certain enough to follow (at most [`MAX_TIED`])
    pub tied: HashMap<String, Vec<String>>,
    /// every matched curve runs the way it did and in the order it did (what a rib's `l` and `r` sides depend on)
    pub oriented: bool,
    /// every curve id of the old sketch that the new one no longer has
    pub removed: HashSet<String>,
    /// the ids both have
    pub kept: HashSet<String>,
    /// features whose side faces are named after this sketch's curves
    pub users: HashSet<String>,
    /// inserted parts: a face of one of their instances is named by the inserted document's own ids
    pub inserted: HashSet<String>,
}

fn features(doc: &Json) -> &[Json] {
    doc.get_arr("features").unwrap_or(&[])
}

/// How many curves a tie lists: a sketch of n curves on one place would otherwise hold n lists of n.
const MAX_TIED: usize = 8;

/// The curves of a sketch and the distinct x, y and radius values they use, in order.
struct Drawing {
    curves: Vec<Curve>,
    xs: Vec<f64>,
    ys: Vec<f64>,
    rs: Vec<f64>,
    /// both axes have enough values, or a closed outline that spans them, for the one move to mean something
    checked: bool,
}

struct Curve {
    id: String,
    key: String,
    reversed: bool,
    /// not part of a closed outline
    free: bool,
    /// its points and radius as stored
    place: Vec<f64>,
}

/// The distinct values in order (values closer than `tol` are one) and the position of a value among them.
fn ranks(values: &[f64]) -> (Vec<f64>, impl Fn(f64) -> usize) {
    let mut v = values.to_vec();
    v.sort_by(f64::total_cmp);
    let tol = v.first().zip(v.last()).map_or(0.0, |(a, b)| (b - a).abs().max(1.0) * 1e-6);
    let mut steps: Vec<f64> = vec![];
    let mut last = f64::NEG_INFINITY;
    for x in v {
        if x - last > tol {
            steps.push(x);
        }
        last = x;
    }
    let kept = steps.clone();
    (kept, move |x| steps.partition_point(|&s| s <= x + tol * 0.5).saturating_sub(1))
}

/// The factor `a` of `new = a * old + b` over the distinct values of one axis. `Err`: they do not move that way;
/// `Ok(None)`: one value, which any factor fits.
fn axis_factor(old: &[f64], new: &[f64]) -> Result<Option<f64>, ()> {
    if old.len() != new.len() {
        return Err(());
    }
    let (Some((o0, o1)), Some((n0, n1))) = (old.first().zip(old.last()), new.first().zip(new.last())) else { return Ok(None) };
    if old.len() < 2 {
        return Ok(None);
    }
    let a = (n1 - n0) / (o1 - o0);
    let tol = (n1 - n0).abs().max(1.0) * 1e-6;
    (a > 0.0 && old.iter().zip(new).all(|(o, n)| (n0 + a * (o - o0) - n).abs() <= tol)).then_some(Some(a)).ok_or(())
}

fn same_place(a: &Curve, b: &Curve) -> bool {
    a.place.len() == b.place.len() && a.place.iter().zip(&b.place).all(|(p, q)| (p - q).abs() <= 1e-6 * q.abs().max(1.0))
}

/// Width and height changed places (to 1%): a quarter turn reads the same as this resize.
fn swapped(a: &Drawing, b: &Drawing) -> bool {
    let size = |v: &[f64]| v.first().zip(v.last()).map_or(0.0, |(lo, hi)| hi - lo);
    let (w, h, w2, h2) = (size(&a.xs), size(&a.ys), size(&b.xs), size(&b.ys));
    w > 0.0 && h > 0.0 && (w - h).abs() > 0.01 * w.max(h) && (w2 * w - h2 * h).abs() <= 0.01 * (w2 * w).max(h2 * h)
}

/// Whether one move and resize takes drawing `a` to drawing `b`: affine along x and along y, and every radius by one
/// factor, which is 1 (holes kept their size) or lies between those of the axes.
fn same_move(a: &Drawing, b: &Drawing) -> bool {
    let (Ok(x), Ok(y)) = (axis_factor(&a.xs, &b.xs), axis_factor(&a.ys, &b.ys)) else { return false };
    if a.rs.len() != b.rs.len() {
        return false;
    }
    let Some(k) = a.rs.first().zip(b.rs.first()).map(|(o, n)| n / o) else { return true };
    let near = |p: f64, q: f64| (p - q).abs() <= 1e-6 * q.abs().max(1.0);
    if !a.rs.iter().zip(&b.rs).all(|(o, n)| near(*n, o * k)) {
        return false;
    }
    let axes: Vec<f64> = [x, y].into_iter().flatten().collect();
    let (lo, hi) = (axes.iter().copied().fold(f64::INFINITY, f64::min), axes.iter().copied().fold(0.0, f64::max));
    axes.is_empty() || near(k, 1.0) || (k >= lo * (1.0 - 1e-6) && k <= hi * (1.0 + 1e-6))
}

/// The curves of a sketch with their descriptions; `None` when one of them cannot be described (a point it names is
/// missing), so the sketch is not matched at all.
fn curves(sketch: &Json) -> Option<Drawing> {
    let points: HashMap<&str, (f64, f64)> = sketch.get_arr("points")?.iter().filter_map(|p| Some((p.get_str("id")?, (p.get("x")?.as_f64()?, p.get("y")?.as_f64()?)))).collect();
    let entities = sketch.get_arr("entities")?;
    // only the points that curves use: a loose origin point does not take part
    let mut used: Vec<(f64, f64)> = vec![];
    let mut radii = vec![];
    for e in entities {
        let Json::Obj(m) = e else { return None };
        for (k, v) in m {
            match v {
                Json::Str(s) if k != "id" && k != "type" => used.extend(points.get(s.as_str())),
                Json::Arr(a) => used.extend(a.iter().filter_map(|x| points.get(x.as_str()?))),
                Json::Num(n) if k == "r" => radii.push(*n),
                _ => {}
            }
        }
    }
    let ((xs, rx), (ys, ry), (rs, rr)) = (ranks(&used.iter().map(|p| p.0).collect::<Vec<_>>()), ranks(&used.iter().map(|p| p.1).collect::<Vec<_>>()), ranks(&radii));
    let at = |s: &str| points.get(s).map(|&(x, y)| format!("({},{})", rx(x), ry(y)));
    let mut out = vec![];
    // the two ends of a curve that has them, and the ranks its points use: what closed outlines are made of
    let mut ends: Vec<Option<[String; 2]>> = vec![];
    let mut spans: Vec<Vec<(usize, usize)>> = vec![];
    for e in entities {
        let Json::Obj(m) = e else { return None };
        let kind = e.get_str("type")?;
        let closed = e.get_bool("closed") == Some(true);
        // the points the curve runs through, in the order it was drawn
        let run: Vec<&str> = match e.get_arr("pts") {
            Some(a) => a.iter().map(|x| x.as_str()).collect::<Option<_>>()?,
            None => [e.get_str("p1"), e.get_str("p2")].into_iter().flatten().collect(),
        };
        let seq: Vec<String> = run.iter().map(|p| at(p)).collect::<Option<_>>()?;
        // a curve reads the same from either end: take the lesser reading of its points, weights and knots together
        let numbers = |k: &str| -> Vec<f64> { e.get_arr(k).unwrap_or(&[]).iter().filter_map(Json::as_f64).collect() };
        let (mut weights, mut knots) = (numbers("weights"), numbers("knots"));
        let text = |v: &[f64]| v.iter().map(|x| format!("{x:.9} ")).collect::<String>();
        let back = {
            let seq: Vec<String> = seq.iter().rev().cloned().collect();
            let weights: Vec<f64> = weights.iter().rev().copied().collect();
            let sum = knots.first().zip(knots.last()).map_or(0.0, |(a, b)| a + b);
            let knots: Vec<f64> = knots.iter().rev().map(|k| sum - k).collect();
            (seq, weights, knots)
        };
        // (an arc's ends are not interchangeable: it runs from the first to the second)
        let reversed = kind != "arc" && !closed && seq.len() > 1 && (back.0.join(""), text(&back.1), text(&back.2)) < (seq.join(""), text(&weights), text(&knots));
        let (mut seq, mut run) = (seq, run);
        if reversed {
            (seq, weights, knots) = back;
            run.reverse();
        }
        let mut place: Vec<f64> = vec![];
        let mut span: Vec<(usize, usize)> = vec![];
        let mut put = |p: &str| {
            let (x, y) = *points.get(p)?;
            place.extend([x, y]);
            span.push((rx(x), ry(y)));
            Some(format!("({},{})", rx(x), ry(y)))
        };
        let mut parts: Vec<String> = vec![];
        let mut radius = None;
        let mut keys: Vec<&(String, Json)> = m.iter().filter(|(k, _)| k != "id" && k != "type").collect();
        keys.sort_by(|a, b| a.0.cmp(&b.0));
        for (k, v) in keys {
            let part = match (k.as_str(), v) {
                ("p1" | "p2" | "pts", _) => continue,
                ("p" | "c" | "anchor", Json::Str(s)) => put(s)?,
                ("weights", _) => text(&weights),
                ("knots", _) => text(&knots),
                // a handle belongs to a place, not to a point id, and turns round with the curve
                ("tangents", Json::Arr(a)) => {
                    let sign = if reversed { -1.0 } else { 1.0 };
                    let mut handles: Vec<String> = a.iter().map(|t| Some(format!("{}{}", at(t.get_str("p")?)?, text(&t.get_arr("d")?.iter().filter_map(Json::as_f64).map(|d| d * sign).collect::<Vec<_>>())))).collect::<Option<_>>()?;
                    handles.sort();
                    handles.join("")
                }
                ("r", Json::Num(n)) => {
                    radius = Some(*n);
                    rr(*n).to_string()
                }
                // `construction: false` is the same as leaving it out
                (_, Json::Bool(false)) => continue,
                _ => ck_json::to_string(v),
            };
            parts.push(format!("{k}={part}"));
        }
        for p in &run {
            put(p)?;
        }
        place.extend(radius);
        parts.push(seq.join(""));
        // (an arc from a point back to itself is a full circle)
        ends.push((!closed && seq.len() > 1 && seq.first() != seq.last()).then(|| [seq[0].clone(), seq[seq.len() - 1].clone()]));
        spans.push(span);
        out.push(Curve { id: e.get_str("id")?.to_string(), key: format!("{kind} {}", parts.join(" ")), reversed, free: false, place });
    }
    // closed outlines: what is left once every curve with a loose end has been taken away, again and again
    let mut outline: Vec<bool> = ends.iter().map(Option::is_some).collect();
    loop {
        let mut degree: HashMap<&str, usize> = HashMap::new();
        for (e, _) in ends.iter().zip(&outline).filter(|(_, on)| **on) {
            e.iter().flatten().for_each(|p| *degree.entry(p).or_default() += 1);
        }
        let loose: Vec<usize> = (0..ends.len()).filter(|&i| outline[i] && ends[i].iter().flatten().any(|p| degree[p.as_str()] < 2)).collect();
        if loose.is_empty() {
            break;
        }
        loose.into_iter().for_each(|i| outline[i] = false);
    }
    out.iter_mut().zip(&outline).for_each(|(c, on)| c.free = !*on);
    let spanned = |pick: fn(&(usize, usize)) -> usize| spans.iter().zip(&outline).filter(|(_, on)| **on).flat_map(|(s, _)| s.iter().map(pick)).collect::<HashSet<_>>().len() >= 2;
    let checked = (xs.len() >= 3 || spanned(|p| p.0)) && (ys.len() >= 3 || spanned(|p| p.1));
    Some(Drawing { curves: out, xs, ys, rs, checked })
}

fn match_sketch(old: &Json, new: &Json, map: &mut SketchMap) {
    let (Some(before), Some(after)) = (curves(old), curves(new)) else { return };
    let (a, b) = (&before.curves, &after.curves);
    let new_ids: HashMap<&str, (usize, &Curve)> = b.iter().enumerate().map(|(i, c)| (c.id.as_str(), (i, c))).collect();
    let old_ids: HashSet<&str> = a.iter().map(|c| c.id.as_str()).collect();
    // the same drawing: the same descriptions the same number of times, and no id that now means another curve
    let sorted = |v: &[Curve]| {
        let mut k: Vec<String> = v.iter().map(|c| c.key.clone()).collect();
        k.sort();
        k
    };
    if sorted(a) != sorted(b) || a.iter().any(|c| new_ids.get(c.id.as_str()).is_some_and(|(_, n)| n.key != c.key)) {
        return;
    }
    let certain = same_move(&before, &after) && !swapped(&before, &after);
    let mut groups: BTreeMap<&str, (Vec<&Curve>, Vec<&Curve>)> = BTreeMap::new();
    for c in a.iter().filter(|c| !new_ids.contains_key(c.id.as_str())) {
        groups.entry(&c.key).or_default().0.push(c);
    }
    for c in b.iter().filter(|c| !old_ids.contains(c.id.as_str())) {
        groups.entry(&c.key).or_default().1.push(c);
    }
    let kind = |c: &Curve| c.key.split(' ').next().map(String::from);
    let at_place = |x: &Curve, y: &Curve| kind(x) == kind(y) && same_place(x, y);
    // a new curve that sits where `g` was, when its successor `c` does not: `g` may not have moved at all
    let stayed = |g: &Curve, c: &Curve| b.iter().find(|n| !at_place(c, g) && at_place(n, g));
    let taken = |g: &Curve, c: &Curve| !at_place(c, g) && (a.iter().any(|o| o.id != g.id && at_place(c, o)) || stayed(g, c).is_some());
    for (gone, came) in groups.into_values() {
        match (gone.as_slice(), came.as_slice()) {
            ([g], [c]) if certain && (before.checked || !g.free || same_place(g, c)) && !taken(g, c) => {
                map.to.insert(g.id.clone(), (c.id.clone(), g.reversed != c.reversed));
            }
            _ => {
                for g in gone {
                    let mut ids: Vec<String> = came.iter().take(MAX_TIED).map(|c| c.id.clone()).collect();
                    // the curve that sits where this one was is a choice too
                    if let Some(n) = came.first().and_then(|c| stayed(g, c)).filter(|n| !ids.contains(&n.id) && ids.len() < MAX_TIED) {
                        ids.push(n.id.clone());
                    }
                    map.tied.insert(g.id.clone(), ids);
                }
            }
        }
    }
    let mut last = None;
    map.oriented = map.to.values().all(|(_, reversed)| !reversed)
        && a.iter().all(|c| {
            let id = map.to.get(&c.id).map_or(c.id.as_str(), |(to, _)| to.as_str());
            let at = new_ids.get(id).map(|(i, _)| *i);
            let ordered = at.is_none() || at > last;
            last = at.or(last);
            ordered
        });
}

/// The sketches of both documents (by feature id) that have lost curve ids.
pub fn redrawn(base: &Json, part: &Json) -> Vec<SketchMap> {
    let mut out = vec![];
    for new in features(part).iter().filter(|f| f.get_str("type") == Some("sketch")) {
        let Some(id) = new.get_str("id") else { continue };
        let Some(old) = features(base).iter().find(|f| f.get_str("id") == Some(id) && f.get_str("type") == Some("sketch")) else { continue };
        let ids = |s: &Json| -> HashSet<String> { s.get_arr("entities").unwrap_or(&[]).iter().filter_map(|e| e.get_str("id").map(String::from)).collect() };
        let now = ids(new);
        let (kept, removed): (HashSet<String>, HashSet<String>) = ids(old).into_iter().partition(|i| now.contains(i));
        if removed.is_empty() {
            continue;
        }
        let users = features(part)
            .iter()
            .filter(|f| f.get_str("sketch") == Some(id) || f.get_arr("sketches").and_then(|a| a.first()).and_then(Json::as_str) == Some(id))
            .filter_map(|f| f.get_str("id").map(String::from))
            .collect();
        let inserted = features(part).iter().filter(|f| f.get_str("type") == Some("insertPart")).filter_map(|f| f.get_str("id").map(String::from)).collect();
        let mut map = SketchMap { sketch: id.to_string(), removed, kept, users, inserted, ..Default::default() };
        match_sketch(old, new, &mut map);
        out.push(map);
    }
    out
}

/// The parts of a side face id `<feature>.S.<curve><rest>` (rest: `~2`, `@F6.1`, ...).
fn side_face(name: &str) -> Option<(&str, &str, &str)> {
    let (feature, tail) = name.split_once(".S.")?;
    if !feature.starts_with('F') || !feature[1..].bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    let end = tail.find(['~', '@', '.', '#', '|']).unwrap_or(tail.len());
    Some((feature, &tail[..end], &tail[end..]))
}

/// The redrawn sketch a face id is named after, the feature, the curve it names when that curve is gone, and what
/// follows the curve id.
fn lost_side<'a, 'b>(name: &'b str, maps: &'a [SketchMap]) -> Option<(&'a SketchMap, &'b str, &'b str, &'b str)> {
    let (feature, curve, rest) = side_face(name)?;
    let instance = rest.split('@').skip(1).filter_map(|i| i.split('.').next());
    maps.iter().filter(|m| m.users.contains(feature) && !instance.clone().any(|i| m.inserted.contains(i))).find_map(|m| {
        if m.removed.contains(curve) {
            return Some((m, feature, curve, rest));
        }
        // a rib names the two sides of a curve `<curve>l` and `<curve>r` (a drafted one by the way the curve is drawn)
        let bare = curve.strip_suffix(['l', 'r']).filter(|bare| !m.kept.contains(curve) && m.removed.contains(*bare))?;
        Some((m, feature, bare, &name[feature.len() + ".S.".len() + bare.len()..]))
    })
}

/// The redrawn sketch a face id is named after, and the curve it names, when that curve is gone.
pub fn lost_curve<'a, 'b>(name: &'b str, maps: &'a [SketchMap]) -> Option<(&'a SketchMap, &'b str)> {
    lost_side(name, maps).map(|(m, _, curve, _)| (m, curve))
}

/// Whether a face id is named after a curve that is gone, in any of the forms that carry a curve id: the side faces
/// above, the pieces and repeats of sweeps and turns (`<prefix>_<curve>`, `<curve>_2`) and the faces of blends built
/// in groups (`F3.G1S.<curve>`).
pub fn gone(name: &str, maps: &[SketchMap]) -> bool {
    if lost_curve(name, maps).is_some() {
        return true;
    }
    let Some((feature, rest)) = name.split_once('.') else { return false };
    let grouped = rest.strip_prefix('G').map(|r| r.trim_start_matches(|c: char| c.is_ascii_digit())).and_then(|r| r.strip_prefix("S."));
    let Some(tail) = grouped.or_else(|| rest.strip_prefix("S.")) else { return false };
    let tail = tail.split(['~', '@']).next().unwrap_or(tail);
    maps.iter().filter(|m| grouped.is_some() || m.users.contains(feature)).any(|m| {
        let lost = |t: &str| m.removed.contains(t) && !m.kept.contains(t);
        tail.split(['_', '.']).any(|t| !m.kept.contains(t) && (lost(t) || t.strip_suffix(['l', 'r']).is_some_and(lost)))
    })
}

/// The new name of a face id: `Ok(None)` when it names no redrawn curve, `Err` when its curve has no certain successor.
pub fn rename(name: &str, maps: &[SketchMap]) -> Result<Option<String>, ()> {
    let Some((m, feature, curve, rest)) = lost_side(name, maps) else { return Ok(None) };
    let (to, _) = m.to.get(curve).filter(|_| m.oriented || !rib_side(rest)).ok_or(())?;
    Ok(Some(format!("{feature}.S.{to}{rest}")))
}

fn rib_side(rest: &str) -> bool {
    rest.starts_with(['l', 'r'])
}

/// The face ids that could be what `name` meant when its curve has no certain successor.
pub fn tied_names(name: &str, maps: &[SketchMap]) -> Vec<String> {
    let Some((m, feature, curve, rest)) = lost_side(name, maps) else { return vec![] };
    // a rib's side of a curve drawn another way: either side of the new one
    if let (Some((to, _)), true) = (m.to.get(curve), !m.oriented && rib_side(rest)) {
        return ["l", "r"].iter().map(|side| format!("{feature}.S.{to}{side}{}", &rest[1..])).collect();
    }
    m.tied.get(curve).into_iter().flatten().map(|to| format!("{feature}.S.{to}{rest}")).collect()
}

/// One reference rewritten (or, with `to` empty or longer than one, found to be tied) in a feature.
pub struct Rewrite {
    pub feature: String,
    pub from: Vec<String>,
    pub to: Vec<String>,
}

/// Where the feature stands: whether a line may be named the other way round (a full turn about it is the same solid).
struct Cx<'a> {
    maps: &'a [SketchMap],
    /// false for a face rewrite the caller found not to hold
    keep: &'a dyn Fn(&str, &[String]) -> bool,
    own: Option<&'a SketchMap>,
    either_way: bool,
    faces: Vec<Rewrite>,
    entities: Vec<Rewrite>,
    tied: Vec<Rewrite>,
}

impl Cx<'_> {
    /// Rewrite a curve id held in `s`, of the sketch `m`; `directed`: the way the curve is drawn matters.
    fn entity(&mut self, s: &mut String, m: &SketchMap, directed: bool, feature: &str) {
        if let Some((to, reversed)) = m.to.get(s.as_str()) {
            if !*reversed || !directed {
                self.entities.push(Rewrite { feature: feature.into(), from: vec![s.clone()], to: vec![to.clone()] });
                *s = to.clone();
                return;
            }
            self.tied.push(Rewrite { feature: feature.into(), from: vec![s.clone()], to: vec![to.clone()] });
        } else if let Some(t) = m.tied.get(s.as_str()) {
            self.tied.push(Rewrite { feature: feature.into(), from: vec![s.clone()], to: t.clone() });
        }
    }

    fn face(&mut self, s: &mut String, feature: &str) {
        if let Some(to) = rename(s, self.maps).ok().flatten().filter(|_| (self.keep)(feature, std::slice::from_ref(s))) {
            self.faces.push(Rewrite { feature: feature.into(), from: vec![s.clone()], to: vec![to.clone()] });
            *s = to;
        }
    }

    fn walk(&mut self, j: &mut Json, feature: &str) {
        match j {
            Json::Str(s) => self.face(s, feature),
            Json::Arr(a) => a.iter_mut().for_each(|x| self.walk(x, feature)),
            Json::Obj(_) => {
                // an edge or vertex pick: all its faces are renamed or none of them
                if let Some(faces) = j.get_arr("faces").filter(|_| j.get("at").is_some()) {
                    let names: Vec<String> = faces.iter().filter_map(|x| x.as_str().map(String::from)).collect();
                    let new: Result<Vec<String>, ()> = names.iter().map(|n| Ok(rename(n, self.maps)?.unwrap_or_else(|| n.clone()))).collect();
                    if let Some(new) = new.ok().filter(|new| *new != names && (self.keep)(feature, &names)) {
                        if let Some(v) = j.get_mut("faces") {
                            *v = Json::Arr(new.iter().map(|f| Json::from(f.as_str())).collect());
                        }
                        self.faces.push(Rewrite { feature: feature.into(), from: names, to: new });
                    }
                    return;
                }
                // `{sketch, entity | id | curve}`: a curve of a named sketch
                let maps = self.maps;
                let named = j.get_str("sketch").and_then(|s| maps.iter().find(|m| m.sketch == s));
                let Json::Obj(members) = j else { return };
                for (k, v) in members.iter_mut() {
                    match (named, v) {
                        (Some(m), Json::Str(s)) if matches!(k.as_str(), "entity" | "id" | "curve") => self.entity(s, m, true, feature),
                        (_, v) => self.walk(v, feature),
                    }
                }
            }
            _ => {}
        }
    }

    /// The members of a feature that hold bare curve ids of the feature's own sketch.
    fn own_members(&mut self, f: &mut Json, feature: &str) {
        let Some(m) = self.own else { return };
        let either_way = self.either_way;
        let Json::Obj(members) = f else { return };
        for (k, v) in members.iter_mut() {
            match (k.as_str(), v) {
                ("axis", Json::Str(s)) => self.entity(s, m, !either_way, feature),
                // (a frame member runs from its line's first end: `lines` keep the way they were drawn)
                (k @ ("profiles" | "entities" | "lines"), Json::Arr(a)) => {
                    for x in a.iter_mut() {
                        if let Json::Str(s) = x {
                            self.entity(s, m, k == "lines", feature)
                        }
                    }
                }
                _ => {}
            }
        }
    }
}

pub struct Rewritten {
    pub doc: Json,
    /// face ids and `{faces, at}` picks
    pub faces: Vec<Rewrite>,
    /// bare curve ids (axes, profile subsets, `{sketch, entity}`)
    pub entities: Vec<Rewrite>,
    /// bare curve ids left alone because more than one new curve fits, or the only one runs the other way
    pub tied: Vec<Rewrite>,
}

/// `part` with every reference to a redrawn curve that has a certain successor re-pointed.
pub fn rewrite(part: &Json, maps: &[SketchMap], keep: &dyn Fn(&str, &[String]) -> bool) -> Rewritten {
    let mut doc = part.clone();
    let mut cx = Cx { maps, keep, own: None, either_way: false, faces: vec![], entities: vec![], tied: vec![] };
    if let Some(feats) = doc.get_mut("features").and_then(Json::as_arr_mut) {
        for f in feats.iter_mut() {
            let Some(id) = f.get_str("id").map(String::from) else { continue };
            cx.own = f.get_str("sketch").and_then(|s| maps.iter().find(|m| m.sketch == s));
            cx.either_way = f.get_str("type") == Some("revolve") && f.get("angle").is_none_or(|a| a.as_f64() == Some(360.0)) && f.get_str("end").is_none_or(|e| e == "blind");
            cx.own_members(f, &id);
            if let Json::Obj(members) = f {
                for (k, v) in members.iter_mut() {
                    // `part`: an inserted part has ids of its own
                    if !matches!(k.as_str(), "id" | "type" | "name" | "sketch" | "part") {
                        cx.walk(v, &id);
                    }
                }
            }
        }
    }
    Rewritten { doc, faces: cx.faces, entities: cx.entities, tied: cx.tied }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One sketch `F1` of the curve `entity` over the points (0,0), (10,5), (30,0).
    fn doc(entity: &str) -> Json {
        ck_json::parse(&format!(r#"{{"features":[{{"type":"sketch","id":"F1","points":[{{"id":"a","x":0,"y":0}},{{"id":"b","x":10,"y":5}},{{"id":"c","x":30,"y":0}}],"entities":[{entity}]}}]}}"#)).unwrap()
    }

    fn follows(old: &str, new: &str) -> Option<bool> {
        redrawn(&doc(old), &doc(new))[0].to.get("s1").map(|(_, reversed)| *reversed)
    }

    #[test]
    fn a_control_spline_drawn_backwards_turns_its_weights_and_knots_round() {
        let curve = |id: &str, pts: &str, weights: &str, knots: &str| format!(r#"{{"type":"cvspline","id":"{id}","pts":[{pts}],"degree":2,"weights":[{weights}],"knots":[{knots}]}}"#);
        let old = curve("s1", r#""a","b","c""#, "1,2,3", "0,0,0,1,1,1");
        assert_eq!(follows(&old, &curve("s2", r#""c","b","a""#, "3,2,1", "0,0,0,1,1,1")), Some(true));
        // the same weights along the other way are another curve
        assert_eq!(follows(&old, &curve("s2", r#""c","b","a""#, "1,2,3", "0,0,0,1,1,1")), None);
    }

    #[test]
    fn a_tangent_handle_is_compared_by_where_it_stands() {
        let curve = |id: &str, pts: &str, at: &str, d: &str| format!(r#"{{"type":"spline","id":"{id}","pts":[{pts}],"tangents":[{{"p":"{at}","d":[{d}]}}]}}"#);
        let old = curve("s1", r#""a","b","c""#, "a", "1,1");
        assert_eq!(follows(&old, &curve("s2", r#""c","b","a""#, "a", "-1,-1")), Some(true));
        assert_eq!(follows(&old, &curve("s2", r#""a","b","c""#, "c", "1,1")), None);
    }
}
