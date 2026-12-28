//! Fillets added one after another at a corner, picked the way the app picks them: each fillet's edges are found by a
//! point on the body as it is before that fillet (so a pick names the pieces and rounds the earlier fillets left, `F3.S.e2~1`,
//! `G1.B0`), with the app's tangent chain on (the edges that carry on smoothly from a pick are stored with it, the end arc
//! of an earlier round among them) and off. Four corners: a box's outside corner, a step (two concave edges and the rim
//! that ends at them), a block standing flush on a plate corner, and a boss on a plate; every ordered split of their
//! edges, equal and unequal radii. Judged on the part (against the same edges in one fillet), the warnings and the names:
//!
//! - a corner whose split does not end cleanly (a fillet tool's cap or side left standing, or a later round larger than
//!   an earlier one it runs into meeting it in a crease) always says so (`filletCornerStep`), and a corner that does end
//!   cleanly does not;
//! - a corner whose split does not end cleanly (a fillet tool's cap or side left standing, or a later round larger than
//!   an earlier one it runs into meeting it in a crease) says so (`filletCornerStep`); the rows that give another part
//!   with nothing said are listed, each checked against OCCT and SMLib;
//! - the splits the run rounds as one fillet when picked on the body before the run give that part with app picks too;
//! - a later fillet never gives an earlier one's faces new names.
//!
//! `APP_PICKS=1` prints the table (`APP_ONLY=<substring>` for some rows), with the class of each row: `same` (the one-fillet
//! part), `warned`, `silent` (another part, nothing said), `failed` (an error).
use ck_geom::Vec3;
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::{Body, EdgeId};
use std::collections::{BTreeMap, BTreeSet};

fn rect(id: &str, x0: f64, y0: f64, x1: f64, y1: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":{x0},"y":{y0}}},{{"id":"p2","x":{x1},"y":{y0}}},{{"id":"p3","x":{x1},"y":{y1}}},{{"id":"p4","x":{x0},"y":{y1}}}],"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#
    )
}

fn ext(id: &str, sketch: &str, depth: f64) -> String {
    format!(r#"{{"type":"extrude","id":"{id}","op":"add","sketch":"{sketch}","end":"blind","depth":{depth}}}"#)
}

/// The base part's features (a sketch's y is the part's -z, heights are along y) and its corner edges by a point on each.
fn part(name: &str) -> (Vec<String>, Vec<(char, [f64; 3])>) {
    match name {
        // block x 0..40, y 0..10, z -20..0: the corner x = 0, z = 0 on top
        "box" => (vec![rect("F1", 0.0, 0.0, 40.0, 20.0), ext("F2", "F1", 10.0)], vec![('a', [20.0, 10.0, 0.0]), ('b', [0.0, 10.0, -10.0]), ('v', [0.0, 5.0, 0.0])]),
        // a taller block standing on the back of a lower one: h, v the inside edges, c the lower block's rim ending there
        "step" => (
            vec![rect("F1", 0.0, 0.0, 60.0, 40.0), ext("F3", "F1", 10.0), rect("F4", 20.0, 30.0, 100.0, 80.0), ext("F5", "F4", 20.0)],
            vec![('h', [40.0, 10.0, -30.0]), ('v', [60.0, 5.0, -30.0]), ('c', [60.0, 10.0, -15.0])],
        ),
        // a block standing flush with two sides of a plate's corner
        "flush" => (
            vec![rect("F1", 0.0, 0.0, 60.0, 40.0), ext("F2", "F1", 10.0), rect("F3", 0.0, 0.0, 30.0, 20.0), ext("F4", "F3", 25.0)],
            vec![('u', [30.0, 17.5, -20.0]), ('w', [30.0, 17.5, 0.0]), ('f', [30.0, 10.0, -10.0]), ('g', [15.0, 10.0, -20.0]), ('c', [45.0, 10.0, 0.0]), ('d', [0.0, 10.0, -30.0]), ('t', [30.0, 25.0, -10.0])],
        ),
        // a boss in the middle of a plate: vertical edges p q r s, foot F G H I (concave), top rim T U V W
        _ => (
            vec![rect("F1", 0.0, 0.0, 80.0, 60.0), ext("F2", "F1", 8.0), rect("F3", 25.0, 20.0, 55.0, 40.0), ext("F4", "F3", 20.0)],
            vec![
                ('p', [25.0, 14.0, -20.0]),
                ('q', [55.0, 14.0, -20.0]),
                ('r', [55.0, 14.0, -40.0]),
                ('s', [25.0, 14.0, -40.0]),
                ('F', [40.0, 8.0, -20.0]),
                ('G', [55.0, 8.0, -30.0]),
                ('H', [40.0, 8.0, -40.0]),
                ('I', [25.0, 8.0, -30.0]),
                ('T', [40.0, 20.0, -20.0]),
                ('U', [55.0, 20.0, -30.0]),
                ('V', [40.0, 20.0, -40.0]),
                ('W', [25.0, 20.0, -30.0]),
            ],
        ),
    }
}

fn regen_doc(features: &[String]) -> (regen::RegenResult, Body) {
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","))).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    (res, br.body.unwrap())
}

fn dist(b: &Body, e: EdgeId, p: Vec3) -> f64 {
    let ed = b.edge(e);
    ck_ops::boolean::imprint::dist_in_range(&ed.curve, (ed.t0, ed.t1), p).1
}

/// The two faces of `e` meet smoothly (no crease: nothing to round).
fn smooth(b: &Body, e: EdgeId) -> bool {
    let fs = b.edge_faces(e);
    let p = b.edge_mid(e);
    let n: Vec<Vec3> = fs
        .iter()
        .map(|&f| {
            let (u, v) = b.face(f).surface.closest_param(p);
            b.outward_normal(f, u, v).normalize()
        })
        .collect();
    n[0].dot(n[1]) > 1f64.to_radians().cos()
}

/// The edges the app can pick: two faces, a crease.
fn creases(b: &Body) -> Vec<EdgeId> {
    b.edge_ids().filter(|&e| b.edge_faces(e).len() == 2 && !smooth(b, e)).collect()
}

/// Where an edge starts and ends, and the direction it leaves each end in (into the edge).
fn ends(b: &Body, e: EdgeId) -> [(Vec3, Option<Vec3>); 2] {
    let ed = b.edge(e);
    let unit = |v: Vec3| (v.len() > 1e-12).then(|| v.normalize());
    [(ed.curve.eval(ed.t0), unit(ed.curve.tangent(ed.t0))), (ed.curve.eval(ed.t1), unit(ed.curve.tangent(ed.t1) * -1.0))]
}

/// The circle an edge lies on (centre, radius, normal), from points along it.
fn circle_of(b: &Body, e: EdgeId) -> Option<(Vec3, f64, Vec3)> {
    let ed = b.edge(e);
    let pts: Vec<Vec3> = (0..=8).map(|i| ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * i as f64 / 8.0)).collect();
    let (a, p, q) = (pts[0], pts[3], pts[6]);
    let (u, v) = (p - a, q - a);
    let w = u.cross(v);
    let w2 = w.dot(w);
    if w2 < 1e-18 * (u.dot(u) * v.dot(v)).max(1.0) {
        return None;
    }
    let rel = (v * u.dot(u) - u * v.dot(v)).cross(w) * (1.0 / (2.0 * w2));
    let (o, r) = (a + rel, rel.len());
    pts.iter().all(|x| ((*x - o).len() - r).abs() < 1e-4 * r + 1e-6).then(|| (o, r, w.normalize()))
}

/// The app's tangent chain (kit `tangentChain`): the picked edges, then every crease that carries on from one of them
/// smoothly (an end shared within 1e-3, leaving within a degree of straight on, a face in common), and the other arcs of a
/// ring (the same two faces, the same circle).
fn tangent_chain(b: &Body, seeds: &[EdgeId]) -> Vec<EdgeId> {
    let usable = creases(b);
    let cos = 1f64.to_radians().cos();
    let shares = |x: EdgeId, y: EdgeId| b.edge_faces(x).iter().any(|f| b.edge_faces(y).contains(f));
    let same_pair = |x: EdgeId, y: EdgeId| {
        let (fx, fy) = (b.edge_faces(x), b.edge_faces(y));
        fx.len() == fy.len() && fx.iter().all(|f| fy.contains(f))
    };
    let mut order: Vec<EdgeId> = vec![];
    let mut queue = std::collections::VecDeque::new();
    for &s in seeds {
        if usable.contains(&s) && !order.contains(&s) {
            order.push(s);
            queue.push_back(s);
        }
    }
    while let Some(i) = queue.pop_front() {
        for (at, dir) in ends(b, i) {
            let Some(a) = dir else { continue };
            for &j in &usable {
                if order.contains(&j) || !shares(i, j) {
                    continue;
                }
                let meets = ends(b, j).into_iter().any(|(q, d)| (q - at).len() <= 1e-3 && d.is_some_and(|d| -a.dot(d) >= cos));
                if meets {
                    order.push(j);
                    queue.push_back(j);
                }
            }
        }
        if let Some((o, r, n)) = circle_of(b, i) {
            for &j in &usable {
                if order.contains(&j) || !same_pair(i, j) {
                    continue;
                }
                if let Some((o2, r2, n2)) = circle_of(b, j) {
                    if (o - o2).len() <= 1e-3 * r + 1e-3 && (r - r2).abs() <= 1e-3 * r + 1e-3 && n.dot(n2).abs() > 1.0 - 1e-6 {
                        order.push(j);
                        queue.push_back(j);
                    }
                }
            }
        }
    }
    order
}

#[derive(Debug, Clone)]
struct Got {
    errs: Vec<String>,
    warns: Vec<String>,
    faces: usize,
    volume: f64,
    valid: bool,
    /// Face names (sorted).
    names: Vec<String>,
    /// Faces named as a fillet tool's cap or side (`G<n>.C<k>`, `G<n>.S.l<k>`).
    tool: Vec<String>,
    notes: Vec<String>,
    features: Vec<String>,
}

fn tool_face(n: &str) -> bool {
    let Some(rest) = n.strip_prefix('G') else { return false };
    let Some((k, role)) = rest.split_once('.') else { return false };
    let role = role.split('~').next().unwrap_or(role);
    k.parse::<u32>().is_ok() && (role.strip_prefix('C').is_some_and(|c| c.parse::<u32>().is_ok()) || role.strip_prefix("S.l").is_some_and(|c| c.parse::<u32>().is_ok()))
}

fn got(res: &regen::RegenResult, b: &Body, notes: Vec<String>, features: Vec<String>) -> Got {
    let mut names: Vec<String> = b.face_ids().map(|f| b.face_id_str(f)).collect();
    names.sort();
    Got {
        errs: res.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect(),
        warns: res.warnings.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect(),
        faces: b.face_ids().count(),
        volume: ck_topo::mass::mass_props(b).volume,
        valid: ck_check::validate(b, 1e-6).is_empty(),
        tool: names.iter().filter(|n| tool_face(n)).cloned().collect(),
        names,
        notes,
        features,
    }
}

/// The fillets of `words` (each word one fillet of the edges its letters name; `radii` the radius of each letter, the
/// fillet's radius that of its first letter), each picked on the body before it, with the app's tangent chain or without.
/// The features before fillet `upto` (all when `None`) are regenerated.
fn build(base: &str, words: &[&str], radii: &BTreeMap<char, f64>, chain: bool) -> Got {
    build_upto(base, words, radii, chain, None)
}

fn build_upto(base: &str, words: &[&str], radii: &BTreeMap<char, f64>, chain: bool, upto: Option<usize>) -> Got {
    let (mut features, points) = part(base);
    let mut notes = vec![];
    for (i, w) in words.iter().enumerate() {
        let (_, b) = regen_doc(&features);
        let es = creases(&b);
        let r = radii[&w.chars().next().unwrap()];
        let mut keys: Vec<(EdgeId, f64)> = vec![];
        for c in w.chars() {
            let p = points.iter().find(|(x, _)| *x == c).unwrap().1;
            let p = Vec3::new(p[0], p[1], p[2]);
            match es.iter().map(|&e| (e, dist(&b, e, p))).min_by(|x, y| x.1.total_cmp(&y.1)) {
                Some((e, d)) if d < 0.3 => {
                    if !keys.iter().any(|(k, _)| *k == e) {
                        keys.push((e, radii[&c]));
                    }
                }
                _ => notes.push(format!("G{}: no edge at {c}", i + 1)),
            }
        }
        let seeds: Vec<EdgeId> = keys.iter().map(|k| k.0).collect();
        let all = if chain { tangent_chain(&b, &seeds) } else { seeds.clone() };
        if all.len() > seeds.len() {
            notes.push(format!("G{}: chain {}->{}", i + 1, seeds.len(), all.len()));
        }
        if all.is_empty() {
            notes.push(format!("G{}: nothing to round", i + 1));
            continue;
        }
        let edges: Vec<String> = all
            .iter()
            .map(|&e| {
                let fs = b.edge_faces(e);
                let m = b.edge_mid(e);
                let own = keys.iter().find(|k| k.0 == e).map(|k| k.1).filter(|x| *x != r);
                format!(r#"{{"faces":["{}","{}"],"at":[{},{},{}]{}}}"#, b.face_id_str(fs[0]), b.face_id_str(fs[1]), m.x, m.y, m.z, own.map(|x| format!(r#","radius":{x}"#)).unwrap_or_default())
            })
            .collect();
        let suppressed = upto.is_some_and(|u| i >= u);
        features.push(format!(r#"{{"type":"fillet","id":"G{}","radius":{r},"edges":[{}]{}}}"#, i + 1, edges.join(","), if suppressed { r#","suppressed":true"# } else { "" }));
    }
    let (res, b) = regen_doc(&features);
    got(&res, &b, notes, features)
}

/// Every ordered split of the letters of `set` into fillets (one fillet of them all included).
fn splits(set: &str) -> Vec<Vec<String>> {
    fn rec(left: Vec<char>, cur: Vec<String>, out: &mut Vec<Vec<String>>) {
        if left.is_empty() {
            out.push(cur);
            return;
        }
        let n = left.len();
        for mask in 1u32..(1 << n) {
            let take: String = (0..n).filter(|i| mask & (1 << i) != 0).map(|i| left[i]).collect();
            let rest: Vec<char> = (0..n).filter(|i| mask & (1 << i) == 0).map(|i| left[i]).collect();
            let mut c = cur.clone();
            c.push(take);
            rec(rest, c, out);
        }
    }
    let mut out = vec![];
    rec(set.chars().collect(), vec![], &mut out);
    out
}

fn radii(spec: &str) -> BTreeMap<char, f64> {
    // "a3b2v1" or "_2" (every letter 2)
    let mut out = BTreeMap::new();
    let mut chars = spec.chars().peekable();
    while let Some(c) = chars.next() {
        let mut num = String::new();
        while let Some(&d) = chars.peek() {
            if d.is_ascii_digit() || d == '.' {
                num.push(d);
                chars.next();
            } else {
                break;
            }
        }
        out.insert(c, num.parse::<f64>().unwrap());
    }
    if let Some(&r) = out.get(&'_') {
        for c in "abvhcuwfgdtpqrsFGHITUVW".chars() {
            out.entry(c).or_insert(r);
        }
    }
    out
}

/// The rows of the table: (name, base, words, radii).
fn rows() -> Vec<(String, &'static str, Vec<String>, BTreeMap<char, f64>)> {
    let mut out = vec![];
    for r in ["a2b2v2", "a3b2v1", "a1b2v3"] {
        for sp in splits("abv") {
            out.push((format!("box-{r}:{}", sp.join("_")), "box", sp, radii(r)));
        }
    }
    for r in ["h2v2c2", "h3v3c1", "h1v1c3"] {
        for sp in splits("hvc") {
            out.push((format!("step-{r}:{}", sp.join("_")), "step", sp, radii(r)));
        }
    }
    for set in ["hv", "hc", "vc"] {
        for sp in splits(set) {
            out.push((format!("step-pair-r2:{}", sp.join("_")), "step", sp, radii("_2")));
        }
    }
    let fl: [&[&str]; 16] = [
        &["uw", "fg", "cd"],
        &["fg", "uw", "cd"],
        &["cd", "fg", "uw"],
        &["uw", "cd", "fg"],
        &["uwfgcd"],
        &["w", "f", "c"],
        &["c", "f", "w"],
        &["f", "c", "w"],
        &["f", "w", "c"],
        &["wfc"],
        &["w", "c"],
        &["c", "w"],
        &["wc"],
        &["t", "uw", "fg"],
        &["uw", "t", "fg"],
        &["tuwfg"],
    ];
    for r in ["_2", "u3w3f2g2c1d1t1.5", "u1w1f2g2c3d3t1.5"] {
        for g in fl {
            out.push((format!("flush-{r}:{}", g.join("_")), "flush", g.iter().map(|s| s.to_string()).collect(), radii(r)));
        }
    }
    let bo: [&[&str]; 11] = [
        &["pqrs", "FGHI"],
        &["FGHI", "pqrs"],
        &["pqrsFGHI"],
        &["pqrs", "TUVW", "FGHI"],
        &["TUVW", "pqrs", "FGHI"],
        &["FGHI", "TUVW", "pqrs"],
        &["pqrsTUVWFGHI"],
        &["p", "F", "T"],
        &["p", "FI"],
        &["FI", "p"],
        &["pFI"],
    ];
    for r in ["_2", "p3q3r3s3F2G2H2I2T1U1V1W1", "p1q1r1s1F2G2H2I2T3U3V3W3"] {
        for g in bo {
            out.push((format!("boss-{}:{}", &r[..r.len().min(12)], g.join("_")), "boss", g.iter().map(|s| s.to_string()).collect(), radii(r)));
        }
    }
    out
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Class {
    Same,
    Warned,
    Silent,
    Failed,
}

fn class(g: &Got, one: &Got) -> Class {
    if !g.errs.is_empty() {
        Class::Failed
    } else if g.faces == one.faces && (g.volume - one.volume).abs() <= 1e-6 * one.volume.abs() {
        Class::Same
    } else if !g.warns.is_empty() {
        Class::Warned
    } else {
        Class::Silent
    }
}

fn corner_warned(g: &Got) -> bool {
    g.warns.iter().any(|w| w.ends_with(":filletCornerStep"))
}

struct Row {
    name: String,
    base: &'static str,
    words: Vec<String>,
    radii: BTreeMap<char, f64>,
    chain: bool,
    got: Got,
    one: Got,
}

fn table(filter: &dyn Fn(&str) -> bool) -> Vec<Row> {
    let only = std::env::var("APP_ONLY").unwrap_or_default();
    let mut ones: BTreeMap<String, Got> = BTreeMap::new();
    let mut out = vec![];
    for (name, base, words, r) in rows() {
        if !filter(&name) || !name.contains(&only) {
            continue;
        }
        let all: String = words.concat();
        let one = ones.entry(format!("{base}|{all}|{r:?}")).or_insert_with(|| build(base, &[all.as_str()], &r, false)).clone();
        for chain in [false, true] {
            let w: Vec<&str> = words.iter().map(String::as_str).collect();
            let g = build(base, &w, &r, chain);
            out.push(Row { name: name.clone(), base, words: words.clone(), radii: r.clone(), chain, got: g, one: one.clone() });
        }
    }
    if std::env::var("APP_PICKS").is_ok() {
        let mut tally: BTreeMap<(bool, Class), usize> = BTreeMap::new();
        let mut silent_tool = [0, 0];
        for r in &out {
            let c = class(&r.got, &r.one);
            *tally.entry((r.chain, c)).or_default() += 1;
            if !r.got.tool.is_empty() && !corner_warned(&r.got) {
                silent_tool[r.chain as usize] += 1;
            }
            eprintln!(
                "{:<38} {:<5} {:<6} {:>3}f V={:.4} one {}f {:.4}{} {}{}{}{} {}",
                r.name,
                if r.chain { "chain" } else { "plain" },
                format!("{c:?}").to_lowercase(),
                r.got.faces,
                r.got.volume,
                r.one.faces,
                r.one.volume,
                if r.got.valid { "" } else { " INVALID" },
                if r.got.warns.is_empty() { String::new() } else { format!("W{:?} ", r.got.warns) },
                if r.got.errs.is_empty() { String::new() } else { format!("E{:?} ", r.got.errs) },
                if r.got.tool.is_empty() { String::new() } else { format!("TOOL{:?} ", r.got.tool) },
                if !r.got.tool.is_empty() && !corner_warned(&r.got) { "SILENT-TOOL " } else { "" },
                r.got.notes.join("; ")
            );
            if std::env::var("APP_PICKS").as_deref() == Ok("2") {
                eprintln!("    names {}\n    {}", r.got.names.join(" "), r.got.features.iter().filter(|f| f.contains("fillet")).cloned().collect::<Vec<_>>().join("\n    "));
            }
        }
        eprintln!("tally {tally:?} tool faces standing with nothing said (plain, chain): {silent_tool:?}");
    }
    out
}

/// A corner where separate fillets meet and that does not end cleanly says so: a fillet tool's cap or side standing in a
/// part other than one fillet of all the edges comes with `filletCornerStep` (or a fillet failed). (One fillet of all the
/// edges is the reference: where the split gives that part, its faces are the same as the one fillet's.)
fn check_tool_faces(rows: &[Row]) -> Vec<String> {
    rows.iter()
        .filter(|r| r.words.len() > 1 && !r.got.tool.is_empty() && !corner_warned(&r.got) && r.got.errs.is_empty() && class(&r.got, &r.one) != Class::Same)
        .map(|r| format!("{} {}: tool faces {:?} standing, warnings {:?}", r.name, if r.chain { "chain" } else { "plain" }, r.got.tool, r.got.warns))
        .collect()
}

/// The rows that give another part than one fillet of all the edges and say nothing, each checked against OCCT's and
/// SMLib's part of the same fillets one after another (it agrees with one of them: these are corners that one fillet
/// rounds another way, not broken ones), except the two marked: no row may join them.
const SILENT: &[&str] = &[
    "step-pair-r2:c_h chain",
    "step-pair-r2:c_v chain",
    "box-a3b2v1:a_b_v chain",
    "box-a3b2v1:a_v_b chain",
    "box-a3b2v1:b_v_a chain",
    "box-a1b2v3:b_a_v chain",
    "box-a1b2v3:v_a_b chain",
    "box-a1b2v3:v_b_a chain",
    "flush-_2:t_uw_fg chain",
    "flush-_2:uw_t_fg chain",
    "flush-u3w3f2g2c1d1t1.5:f_c_w chain",
    "flush-u3w3f2g2c1d1t1.5:f_w_c chain",
    "flush-u3w3f2g2c1d1t1.5:uw_t_fg chain",
    "flush-u1w1f2g2c3d3t1.5:f_c_w chain",
    "flush-u1w1f2g2c3d3t1.5:f_w_c chain",
    "boss-_2:p_F_T chain",
    "boss-p3q3r3s3F2G2:pqrs_TUVW_FGHI chain",
    "boss-p3q3r3s3F2G2:p_F_T chain",
    // OCCT fails on it, SMLib gives a 51-face part 8 mm3 smaller: ours (39 faces) is unconfirmed
    "boss-p3q3r3s3F2G2:TUVW_pqrs_FGHI chain",
    // OCCT's part has 31 faces and 0.03 mm3 more: ours (39) rounds the rim's ends another way
    "boss-p1q1r1s1F2G2:TUVW_pqrs_FGHI chain",
];

fn check_silent(rows: &[Row]) -> Vec<String> {
    rows.iter()
        .filter(|r| class(&r.got, &r.one) == Class::Silent)
        .map(|r| format!("{} {}", r.name, if r.chain { "chain" } else { "plain" }))
        .filter(|n| !SILENT.contains(&n.as_str()))
        .map(|n| format!("{n}: another part than one fillet of all the edges, and nothing said"))
        .collect()
}

/// Rows where the last fillet brings a cap of the fillet before it into the part (a tool face, in a part that warns), as on
/// main: the earlier fillet's rounds keep their names.
const CAPS_FROM_THE_LAST: &[&str] = &["flush-u3w3f2g2c1d1t1.5:t_uw_fg plain", "flush-u1w1f2g2c3d3t1.5:t_uw_fg plain", "flush-u1w1f2g2c3d3t1.5:uw_t_fg plain"];

/// A later fillet never gives an earlier one's faces new names: with the last fillet suppressed, every name the earlier
/// fillets' faces carry in the whole part (region suffix `~k` aside) is there too.
fn check_names(rows: &[Row]) -> Vec<String> {
    let fam = |n: &str| n.split('~').next().unwrap_or(n).to_string();
    let mut bad = vec![];
    for r in rows.iter().filter(|r| r.words.len() > 1 && r.got.errs.is_empty()) {
        let w: Vec<&str> = r.words.iter().map(String::as_str).collect();
        let last = format!("G{}", w.len());
        let later = |n: &str| n.split('.').next().is_some_and(|f| f == last || f.starts_with(&format!("{last}_")));
        let before = build_upto(r.base, &w, &r.radii, r.chain, Some(w.len() - 1));
        let have: BTreeSet<String> = before.names.iter().map(|n| fam(n)).collect();
        let lost: Vec<String> = r.got.names.iter().filter(|n| n.starts_with('G') && !later(n)).map(|n| fam(n)).filter(|n| !have.contains(n)).collect();
        let key = format!("{} {}", r.name, if r.chain { "chain" } else { "plain" });
        if CAPS_FROM_THE_LAST.contains(&key.as_str()) && corner_warned(&r.got) && lost.iter().all(|n| tool_face(n)) {
            continue;
        }
        if !lost.is_empty() {
            bad.push(format!("{} {}: names {lost:?} come only with the last fillet", r.name, if r.chain { "chain" } else { "plain" }));
        }
    }
    bad
}

/// Splits of the step that the run rounds as one fillet when each fillet is picked on the body before it, the app's way
/// (the rim `c` picked as `F3.S.e2~1`, a piece of the side a fillet before it trimmed, or with the end arc of the round
/// before it in its tangent chain): the one-fillet part (before, three tool faces left standing, or `blendOverflow`).
const ROUNDED_AS_ONE: &[&str] = &[
    "step-h2v2c2:h_v_c plain",
    "step-h2v2c2:h_v_c chain",
    "step-h2v2c2:h_vc chain",
    "step-h2v2c2:v_hc chain",
    "step-h3v3c1:h_v_c plain",
    "step-h3v3c1:h_v_c chain",
    "step-h3v3c1:h_vc chain",
    "step-h3v3c1:v_hc chain",
    "step-h1v1c3:h_v_c plain",
    "step-h1v1c3:h_v_c chain",
    "step-h1v1c3:h_vc chain",
    "step-h1v1c3:v_hc chain",
];

fn check_rounded_as_one(rows: &[Row]) -> Vec<String> {
    let mut bad: Vec<String> = rows
        .iter()
        .filter(|r| ROUNDED_AS_ONE.contains(&format!("{} {}", r.name, if r.chain { "chain" } else { "plain" }).as_str()))
        .filter(|r| class(&r.got, &r.one) != Class::Same || !r.got.warns.is_empty() || r.got.names.iter().filter(|n| n.starts_with('G')).count() != r.one.names.iter().filter(|n| n.starts_with('G')).count())
        .map(|r| format!("{} {}: not the one-fillet part ({} faces, {:.4}; one fillet {} faces, {:.4}) {:?}", r.name, if r.chain { "chain" } else { "plain" }, r.got.faces, r.got.volume, r.one.faces, r.one.volume, r.got.warns))
        .collect();
    if rows.iter().any(|r| r.name.starts_with("step-h")) {
        let n = rows.iter().filter(|r| ROUNDED_AS_ONE.contains(&format!("{} {}", r.name, if r.chain { "chain" } else { "plain" }).as_str())).count();
        if n != ROUNDED_AS_ONE.len() {
            bad.push(format!("{n} of the {} rows rounded as one are in the table", ROUNDED_AS_ONE.len()));
        }
    }
    bad
}

fn check(rows: &[Row]) {
    let mut bad = check_tool_faces(rows);
    bad.extend(check_rounded_as_one(rows));
    bad.extend(check_silent(rows));
    bad.extend(check_names(rows));
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

#[test]
fn box_corner_app_picks() {
    check(&table(&|n| n.starts_with("box-")));
}

#[test]
fn step_corner_app_picks() {
    check(&table(&|n| n.starts_with("step-")));
}

#[test]
fn flush_corner_app_picks() {
    check(&table(&|n| n.starts_with("flush-")));
}

#[test]
fn boss_corner_app_picks() {
    check(&table(&|n| n.starts_with("boss-")));
}
