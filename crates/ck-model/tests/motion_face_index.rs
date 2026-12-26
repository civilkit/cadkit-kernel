//! Mate face references looked up through an index of the body's face names (`ck_topo::body::FaceIndex`, opened by the
//! motion runner and the mate solve as `mate::FaceIndexScope`) give exactly the faces the linear scan gives, so motion replies
//! are unchanged byte for byte:
//! * whole `solvePoses` / `sweepDriver` reply texts (FNV-1a 64) of a slider-crank engine (closed loops, a refused pose, a
//!   contact check) and of an assembly whose mates name faces through the split (`~k`) and absorbed fallbacks, taken on the
//!   code before the index;
//! * the same replies with the index off, on, and checked against the scan on every lookup;
//! * a differential test of the index against the scan for every name, absorbed name, split base name and root-panel alias
//!   of bodies edited to hold duplicates, dead faces and names that collide across the fallbacks;
//! * the runner answers every lookup of a pose from the index (no scans), and a body that gained a face is scanned again.
//!
//! Parts are plates, boxes and cylinders. Timings print with `--nocapture` (no assertion on them).

use ck_json::Json;
use ck_model::features::{mate, motion, Brep};
use ck_model::regen::{regen, RegenOpts};
use ck_model::Part;
use std::time::Instant;

fn ins(id: &str, part: &str, extra: &str) -> String {
    format!(r#"{{"type":"insertPart","id":"{id}","name":"{id}","part":{part}{extra}}}"#)
}
fn mate(id: &str, kind: &str, a: &str, b: &str, extra: &str) -> String {
    format!(r#"{{"type":"mate","id":"{id}","kind":"{kind}","a":"{a}","b":"{b}"{extra}}}"#)
}
fn part(f: &str) -> String {
    format!(r#"{{"format":"ck-part","version":1,"features":[{f}]}}"#)
}
fn rect_ents(x0: f64, x1: f64, y0: f64, y1: f64, k: usize) -> (String, String) {
    let p = |i: usize| format!("p{}", 4 * k + i);
    let pts = format!(
        r#"{{"id":"{}","x":{x0},"y":{y0}}},{{"id":"{}","x":{x1},"y":{y0}}},{{"id":"{}","x":{x1},"y":{y1}}},{{"id":"{}","x":{x0},"y":{y1}}}"#,
        p(1),
        p(2),
        p(3),
        p(4)
    );
    let e = |i: usize| format!("e{}", 4 * k + i);
    let ents = format!(
        r#"{{"type":"line","id":"{}","p1":"{}","p2":"{}"}},{{"type":"line","id":"{}","p1":"{}","p2":"{}"}},{{"type":"line","id":"{}","p1":"{}","p2":"{}"}},{{"type":"line","id":"{}","p1":"{}","p2":"{}"}}"#,
        e(1),
        p(1),
        p(2),
        e(2),
        p(2),
        p(3),
        e(3),
        p(3),
        p(4),
        e(4),
        p(4),
        p(1)
    );
    (pts, ents)
}
fn rect_sk(id: &str, x0: f64, x1: f64, z0: f64, z1: f64) -> String {
    let (pts, ents) = rect_ents(x0, x1, z0, z1, 0);
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"top"}},"points":[{pts}],"entities":[{ents}],"constraints":[]}}"#)
}
/// Two disjoint rectangles in one sketch: a two-region profile (caps `C0~1`, `C0~2`, ...).
fn twin_sk(id: &str) -> String {
    let (p1, e1) = rect_ents(0.0, 8.0, 0.0, 8.0, 0);
    let (p2, e2) = rect_ents(12.0, 20.0, 0.0, 8.0, 1);
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"top"}},"points":[{p1},{p2}],"entities":[{e1},{e2}],"constraints":[]}}"#)
}
fn circle_sk(id: &str, plane: &str, x: f64, y: f64, r: f64) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"{plane}"}},"points":[{{"id":"c","x":{x},"y":{y}}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}],"constraints":[]}}"#)
}
fn extrude(id: &str, sk: &str, op: &str, end: &str, depth: f64) -> String {
    format!(r#"{{"type":"extrude","id":"{id}","op":"{op}","sketch":"{sk}","end":"{end}","depth":{depth}}}"#)
}

// ------------------------------------------------------------------ the slider-crank engine (as motion_loop_solve)

fn plate(x0: f64, x1: f64, holes: &[f64], hole_r: f64) -> String {
    let mut f = vec![rect_sk("F1", x0, x1, -5.0, 5.0), extrude("F2", "F1", "add", "blind", 5.0)];
    for (k, hx) in holes.iter().enumerate() {
        let (sk, ex) = (format!("F{}", 3 + 2 * k), format!("F{}", 4 + 2 * k));
        f.push(circle_sk(&sk, "top", *hx, 0.0, hole_r));
        f.push(extrude(&ex, &sk, "cut", "throughBoth", 5.0));
    }
    part(&f.join(","))
}
fn ground() -> String {
    part(&[rect_sk("F1", -60.0, 60.0, -20.0, 20.0), extrude("F2", "F1", "add", "blind", 5.0), circle_sk("F3", "top", 0.0, 0.0, 3.0), extrude("F4", "F3", "add", "blind", 10.0)].join(","))
}
fn cyl_x(len: f64, pin: Option<f64>) -> String {
    let mut f = vec![circle_sk("F1", "yz", 0.0, 0.0, 6.0), extrude("F2", "F1", "add", "blind", len)];
    if let Some(px) = pin {
        f.push(circle_sk("F3", "top", px, 0.0, 2.2));
        f.push(extrude("F4", "F3", "cut", "throughBoth", 20.0));
    }
    part(&f.join(","))
}
fn boxp(w: f64, d: f64, h: f64) -> String {
    part(&[rect_sk("F1", 0.0, w, 0.0, d), extrude("F2", "F1", "add", "blind", h)].join(","))
}

const DRV: &str = "F100";

struct Asm {
    body: ck_topo::body::Body,
    asm: mate::Assembly,
}

fn build(feats: &[String]) -> Asm {
    let p = Part::parse(&part(&feats.join(","))).unwrap();
    let mut ex = Brep::new();
    let res = regen(&p, &RegenOpts::default(), &mut ex);
    assert!(res.errors.is_empty(), "{:?}", res.errors.iter().map(|e| (&e.feature, e.error.describe())).collect::<Vec<_>>());
    assert!(ex.asm.conflicts.is_empty(), "{:?}", ex.asm.conflicts);
    Asm { body: ex.body.clone().unwrap(), asm: ex.asm.clone() }
}

/// A crank of radius `r` on a fixed pivot with one slider-crank of rod `l` per phase, and `fillers` fixed boxes far below
/// (faces every lookup used to scan).
fn engine(r: f64, l: f64, phases: &[f64], fillers: usize) -> Asm {
    let mut feats = vec![ins("F1", &ground(), r#","fixed":true"#)];
    feats.push(ins("F2", &plate(-r - 6.0, r + 6.0, &[0.0, r, -r], 3.2), r#","dy":5"#));
    let mut mates = vec![mate(DRV, "hinge", "F4.S.e1@F2.1", "F4.S.e1@F1.1", r#","a2":"F2.C0@F2.1","b2":"F2.C1@F1.1""#)];
    for (k, ph) in phases.iter().enumerate() {
        let (rod, pis, bore) = (format!("F{}", 10 + 3 * k), format!("F{}", 11 + 3 * k), format!("F{}", 12 + 3 * k));
        let gap = 2.0 + 7.0 * k as f64;
        let y_rod = 10.0 + gap;
        let y_pin = y_rod + 2.5;
        let pin_x = if *ph == 0.0 { r } else { -r };
        let x0 = pin_x + l;
        feats.push(ins(&rod, &plate(-5.0, l + 5.0, &[0.0, l], 2.2), &format!(r#","dx":{pin_x},"dy":{y_rod}"#)));
        feats.push(ins(&pis, &cyl_x(16.0, Some(8.0)), &format!(r#","dx":{},"dy":{y_pin}"#, x0 - 8.0)));
        feats.push(ins(&bore, &cyl_x(400.0, None), &format!(r#","dx":-150,"dy":{y_pin},"fixed":true"#)));
        let crank_pin = if *ph == 0.0 { "F6.S.e1@F2.1" } else { "F8.S.e1@F2.1" };
        let m = 200 + 10 * k;
        mates.push(mate(&format!("F{m}"), "hinge", &format!("F4.S.e1@{rod}.1"), crank_pin, ""));
        mates.push(mate(&format!("F{}", m + 1), "distance", &format!("F2.C0@{rod}.1"), "F2.C1@F2.1", &format!(r#","distance":{gap}"#)));
        mates.push(mate(&format!("F{}", m + 2), "hinge", &format!("F6.S.e1@{rod}.1"), &format!("F4.S.e1@{pis}.1"), ""));
        mates.push(mate(&format!("F{}", m + 3), "concentric", &format!("F2.S.e1@{pis}.1"), &format!("F2.S.e1@{bore}.1"), ""));
    }
    for i in 0..fillers {
        let (x, z) = ((i % 10) as f64 * 15.0, (i / 10) as f64 * 15.0);
        feats.push(ins(&format!("F{}", 1000 + i), &boxp(10.0, 10.0, 10.0), &format!(r#","fixed":true,"dx":{x},"dy":-300,"dz":{z}"#)));
    }
    feats.extend(mates);
    build(&feats)
}

// ------------------------------------------------------------------ mates through the split and absorbed fallbacks

/// An arm: two boxes side by side whose top and bottom caps merge (`F4.C0` / `F4.C1` live on as names absorbed by `F2.C0` /
/// `F2.C1`), with a hole `F6.S.e1` at (5, 5).
fn arm() -> String {
    part(&[
        rect_sk("F1", 0.0, 20.0, 0.0, 10.0),
        extrude("F2", "F1", "add", "blind", 4.0),
        rect_sk("F3", 20.0, 60.0, 0.0, 10.0),
        extrude("F4", "F3", "add", "blind", 4.0),
        circle_sk("F5", "top", 5.0, 5.0, 3.1),
        extrude("F6", "F5", "cut", "throughBoth", 4.0),
    ]
    .join(","))
}
/// Two blocks from one two-region sketch: caps `F2.C0~1`, `F2.C0~2`, `F2.C1~1`, `F2.C1~2`.
fn twin() -> String {
    part(&[twin_sk("F1"), extrude("F2", "F1", "add", "blind", 3.0)].join(","))
}
fn post() -> String {
    part(&[circle_sk("F1", "top", 0.0, 0.0, 3.0), extrude("F2", "F1", "add", "blind", 10.0)].join(","))
}

/// An arm hinged on a fixed post, seated by a name the arm's bottom cap absorbed; a twin block locked onto the arm's top through
/// the split name of its bottom cap and the absorbed name of the arm's top.
fn names_doc() -> Asm {
    build(&[
        ins("F1", &post(), r#","fixed":true"#),
        ins("F2", &arm(), r#","dx":-5,"dy":12,"dz":-5"#),
        ins("F3", &twin(), r#","dx":30,"dy":20,"dz":0"#),
        ins("F4", &boxp(10.0, 10.0, 10.0), r#","fixed":true,"dx":80,"dy":0,"dz":-30"#),
        mate("F10", "hinge", "F6.S.e1@F2.1", "F2.S.e1@F1.1", r#","a2":"F4.C0@F2.1","b2":"F2.C1@F1.1""#),
        mate("F11", "lock", "F2.C0@F3.1", "F4.C1@F2.1", ""),
    ])
}

// ------------------------------------------------------------------ replies

fn fnv(s: &str) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    for b in s.bytes() {
        h ^= b as u64;
        h = h.wrapping_mul(0x100000001b3);
    }
    h
}
fn deg_msg(id: &str, degs: impl Iterator<Item = f64>, extra: &str) -> Json {
    let ps: Vec<String> = degs.map(|d| format!(r#"{{"{id}":{d}}}"#)).collect();
    ck_json::parse(&format!(r#"{{"poses":[{}]{extra}}}"#, ps.join(","))).unwrap()
}
/// The reply text without the poses' `values` (added after the goldens were taken; `motion_drive` checks them).
fn no_values(mut s: String) -> String {
    while let Some(a) = s.find(r#","values":{"#) {
        let b = a + s[a..].find('}').unwrap();
        s.replace_range(a..=b, "");
    }
    s
}
fn rep(a: &Asm, m: &Json) -> String {
    no_values(ck_json::to_string(&motion::reply(&a.body, &a.asm, m)))
}
fn sw(a: &Asm, m: &str) -> String {
    ck_json::to_string(&motion::sweep_reply(&a.body, &a.asm, &ck_json::parse(m).unwrap()))
}

/// The documents of the golden cases (built once).
struct Docs {
    one: Asm,
    four: Asm,
    short: Asm,
    names: Asm,
}
fn docs() -> Docs {
    Docs { one: engine(25.0, 90.0, &[0.0], 0), four: engine(25.0, 90.0, &[0.0, 180.0, 180.0, 0.0], 6), short: engine(40.0, 12.0, &[0.0], 0), names: names_doc() }
}

/// Whole replies, as (name, reply text).
fn golden_cases(d: &Docs) -> Vec<(&'static str, String)> {
    let off = r#","contact":false"#;
    vec![
        ("engine one poses", rep(&d.one, &deg_msg(DRV, (0..=36).map(|i| 10.0 * i as f64), off))),
        ("engine one sweep", sw(&d.one, r#"{"driver":"F100","to":360,"steps":36,"contact":false}"#)),
        ("engine four poses", rep(&d.four, &deg_msg(DRV, (0..=24).map(|i| 15.0 * i as f64), off))),
        ("engine four contact", rep(&d.four, &deg_msg(DRV, [0.0, 45.0, 90.0, 200.0].into_iter(), ""))),
        ("engine four sweep", sw(&d.four, r#"{"driver":"F100","from":10,"to":-200,"steps":20,"contact":false}"#)),
        ("short rod refused", rep(&d.short, &deg_msg(DRV, [0.0, 5.0, 10.0, 15.0, 25.0, 10.0].into_iter(), off))),
        ("short rod sweep", sw(&d.short, r#"{"driver":"F100","to":40,"steps":8,"contact":false}"#)),
        ("names poses", rep(&d.names, &deg_msg("F10", [0.0, 30.0, 90.0, 180.0, -75.0, 400.0].into_iter(), off))),
        ("names contact", rep(&d.names, &deg_msg("F10", [0.0, 60.0, 120.0].into_iter(), ""))),
        ("names sweep", sw(&d.names, r#"{"driver":"F10","to":360,"steps":24,"contact":false}"#)),
    ]
}

/// FNV-1a 64 of each reply, from the code before the face index (same order as [`golden_cases`]), taken on the build machine.
const GOLDEN: &[u64] = &[
    0x394c009ecc674071,
    0x23aab9bf28c7ca0a,
    0xbd30b95a7a0f0f8a,
    0xc64e8e53f803d470,
    0x7805b68bc468eba4,
    // (the refused pose at 25 now carries the placements of the pose before it, and the pose after starts from exactly there, not
    // from the half-solved state)
    0x6dd8da0d5c6dfc70,
    0x69d9f19fb5217c85,
    0xe9c0ef49101342db,
    0xa8b7af2bb4b0d27c,
    0xb59d66fb4560f351,
];

#[test]
fn motion_replies_are_unchanged() {
    let d = docs();
    let cases = golden_cases(&d);
    let got: Vec<u64> = cases.iter().map(|(_, s)| fnv(s)).collect();
    if std::env::var("CK_PRINT_GOLDEN").is_ok() || got.as_slice() != GOLDEN {
        for ((name, s), h) in cases.iter().zip(&got) {
            println!("GOLDEN {name}: 0x{h:016x} {}", &s[..s.len().min(400)]);
        }
    }
    assert_eq!(got.as_slice(), GOLDEN);
}

/// The timing assembly: 12 slider-cranks on one crank and `fillers` fixed boxes (40: a few hundred faces), 120 poses.
fn timing_doc(fillers: usize) -> (Asm, Json) {
    let phases: Vec<f64> = (0..12).map(|k| if k % 2 == 0 { 0.0 } else { 180.0 }).collect();
    (engine(25.0, 90.0, &phases, fillers), deg_msg(DRV, (0..120).map(|i| 3.0 * i as f64), r#","contact":false"#))
}

#[test]
fn time_poses_as_is() {
    let (a, msg) = timing_doc(40);
    let n = msg.get_arr("poses").unwrap().len();
    let t = Instant::now();
    let r = rep(&a, &msg);
    let s = t.elapsed().as_secs_f64();
    assert!(!r.contains(r#""ok":false"#), "{}", &r[..r.len().min(600)]);
    println!("TIMING as-is: {} faces, {} mates, {n} poses, {:.3} s, {:.3} ms per pose, reply 0x{:016x}", a.body.face_ids().count(), a.asm.mates.len(), s, s * 1e3 / n as f64, fnv(&r));
}

// ------------------------------------------------------------------ the index itself

use ck_model::features::mate::{find_ref, find_ref_scan, find_ref_scans, set_face_index_mode, FaceIndexMode, FaceIndexScope};
use ck_topo::body::{Body, FaceIndex, FaceName};

/// Every name a lookup could be asked for on `b`: each face's id, absorbed names, id without its split index, root-panel
/// aliases of those (both ways), the split names with another index, and names nothing has.
fn queries(b: &Body) -> Vec<String> {
    let mut q: Vec<String> = vec![];
    for i in 0..b.faces.len() {
        let f = &b.faces[i];
        let id = f.name.id();
        q.push(id.clone());
        q.extend(f.absorbed.iter().cloned());
        let mut n = f.name.clone();
        n.region = None;
        q.push(n.id());
        n.region = Some(f.name.region.unwrap_or(0) + 7);
        q.push(n.id());
        q.push(format!("{id}x"));
        q.push(id[..id.len() - 1].to_string());
    }
    let alias: Vec<String> = q
        .iter()
        .flat_map(|s| {
            let (head, rest) = s.split_once('.').unwrap_or((s, ""));
            let mut a = vec![format!("{head}.p0.{rest}")];
            if let Some(r) = rest.strip_prefix("p0.") {
                a.push(format!("{head}.{r}"));
            }
            a
        })
        .collect();
    q.extend(alias);
    q.extend(["", ".", "~", "F2", "F2.C", "F2.p0.", "F9.C0~1", "nothing"].map(String::from));
    q.sort();
    q.dedup();
    q
}

/// The index against the scan on `b` for every query: [`Body::find_face`], and [`find_ref`] inside a scope against
/// [`find_ref_scan`]. Returns (queries, hits by the exact or absorbed or alias path, hits only through the split fallback).
fn diff(b: &Body) -> (usize, usize, usize) {
    let ix = FaceIndex::new(b);
    let q = queries(b);
    let (mut direct, mut split) = (0, 0);
    let _s = FaceIndexScope::open(b, None);
    let before = find_ref_scans();
    for id in &q {
        let want = b.find_face(id);
        assert_eq!(ix.find_face(id), want, "find_face {id:?}");
        let want_ref = find_ref_scan(b, id);
        assert_eq!(find_ref(b, id), want_ref, "find_ref {id:?}");
        assert_eq!(ix.find_face(id).or_else(|| ix.find_split(id)), want_ref, "index find_ref {id:?}");
        if want.is_some() {
            direct += 1;
        } else if want_ref.is_some() {
            split += 1;
        }
    }
    // every find_ref above came from the index (the scans counted are the oracle's own)
    assert_eq!(find_ref_scans() - before, q.len() as u64, "find_ref answered from the index");
    (q.len(), direct, split)
}

fn names_of(b: &Body) -> Vec<FaceName> {
    b.faces.iter().map(|f| f.name.clone()).collect()
}

#[test]
fn the_index_finds_what_the_scan_finds() {
    let a = names_doc();
    let b = &a.body;
    // the document exercises both fallbacks: absorbed names and split names
    assert!(b.faces.iter().any(|f| f.alive && f.absorbed.iter().any(|n| n.starts_with("F4.C1@F2"))), "the arm's caps merged");
    assert!(b.find_face("F2.C0@F3.1").is_none() && find_ref_scan(b, "F2.C0@F3.1").is_some(), "the twin's caps are split");
    let (n, direct, split) = diff(b);
    assert!(n > 100 && direct > 20 && split >= 2, "{n} {direct} {split}");

    // the same body edited to hold what the order of the fallbacks decides
    let mut e = b.clone();
    let names = names_of(&e);
    let live: Vec<usize> = (0..e.faces.len()).filter(|&i| e.faces[i].alive).collect();
    let (f0, f1, f2, f3, f4, f5) = (live[0], live[1], live[2], live[3], live[4], live[5]);
    let last = *live.last().unwrap();
    // a duplicate exact name later in the arena: the first face keeps it
    e.faces[last].name = names[f1].clone();
    // a dead face first in the arena with a live namesake later: the live one
    e.faces[f2].alive = false;
    let n2 = names[f2].clone();
    e.faces[live[live.len() - 2]].name = n2;
    // an absorbed name that is also a later face's exact name: the exact face wins; the same absorbed name on two faces: the first
    e.faces[f0].absorbed.push(names[f3].id());
    e.faces[f0].absorbed.push("Z9.C4@F7.1".into());
    e.faces[f4].absorbed.push("Z9.C4@F7.1".into());
    // a split name whose base is a live exact name: the exact face; two split faces of one base: the first
    let mut sp = names[f5].clone();
    sp.region = Some(3);
    e.faces[live[live.len() - 3]].name = sp.clone();
    let mut sp2 = names[f4].clone();
    sp2.region = Some(1);
    e.faces[live[live.len() - 4]].name = sp2.clone();
    sp2.region = Some(2);
    e.faces[live[live.len() - 5]].name = sp2;
    // root-panel aliases: `F2.p0.C1` stands for `F2.C1` and back
    e.faces[live[live.len() - 6]].name = FaceName::parse("Q2.p0.C1").unwrap();
    e.faces[live[live.len() - 7]].name = FaceName::parse("Q3.C5").unwrap();
    e.faces[live[live.len() - 8]].absorbed.push("Q4.p0.C2".into());
    let (_, direct2, split2) = diff(&e);
    assert!(direct2 > 20 && split2 >= 2, "{direct2} {split2}");
    assert_eq!(e.find_face("Q2.C1"), Some(ck_topo::body::FaceId(live[live.len() - 6] as u32)));
    assert_eq!(e.find_face("Q3.p0.C5"), Some(ck_topo::body::FaceId(live[live.len() - 7] as u32)));

    // the engine's names (instance suffixes on every face)
    let eng = engine(25.0, 90.0, &[0.0, 180.0], 3);
    diff(&eng.body);
}

#[test]
fn replies_are_the_same_with_the_index_off_on_and_checked() {
    let d = docs();
    let prev = set_face_index_mode(FaceIndexMode::Off);
    let off = golden_cases(&d);
    set_face_index_mode(FaceIndexMode::Checked);
    let checked = golden_cases(&d);
    set_face_index_mode(FaceIndexMode::On);
    let on = golden_cases(&d);
    set_face_index_mode(prev);
    for ((a, b), c) in off.iter().zip(&on).zip(&checked) {
        assert!(a.1 == b.1 && a.1 == c.1, "{}: index off / on / checked replies differ", a.0);
    }
}

#[test]
fn a_pose_looks_up_every_face_in_the_index() {
    let d = docs();
    let poses: Vec<Vec<(String, f64)>> = (0..10).map(|i| vec![(DRV.to_string(), 20.0 * i as f64)]).collect();
    let mut run = motion::Runner::new(&d.four.body, &d.four.asm);
    run.solve(&poses[0]).unwrap();
    let before = find_ref_scans();
    for p in &poses[1..] {
        run.solve(p).unwrap();
    }
    assert_eq!(find_ref_scans(), before, "no scan while posing");
    // with the index off every lookup scans
    let prev = set_face_index_mode(FaceIndexMode::Off);
    run.solve(&poses[0]).unwrap();
    set_face_index_mode(prev);
    assert!(find_ref_scans() > before + 50, "{}", find_ref_scans() - before);
}

#[test]
fn a_body_that_gained_a_face_is_scanned_again() {
    let a = names_doc();
    let mut b = a.body.clone();
    let id = "F2.C0@F3.1";
    let want = find_ref_scan(&b, id);
    let _s = FaceIndexScope::open(&b, None);
    let n0 = find_ref_scans();
    assert_eq!(find_ref(&b, id), want);
    assert_eq!(find_ref_scans(), n0, "from the index");
    // a new face named like the reference, ahead of the split faces in the scan's eyes (an exact name): the index no longer
    // matches the body's arena, so the lookup scans and finds the new face
    let f = b.face_ids().next().unwrap();
    let mut g = b.faces[f.idx()].clone();
    g.name = FaceName::parse(id).unwrap();
    g.absorbed.clear();
    g.loops = vec![];
    b.faces.push(g);
    let got = find_ref(&b, id);
    assert_eq!(got, Some(ck_topo::body::FaceId(b.faces.len() as u32 - 1)));
    assert!(find_ref_scans() > n0, "scanned");
}

#[test]
fn time_poses_index_off_and_on() {
    for fillers in [40, 200] {
        let (a, msg) = timing_doc(fillers);
        let n = msg.get_arr("poses").unwrap().len();
        let mut out = vec![];
        for mode in [FaceIndexMode::Off, FaceIndexMode::On, FaceIndexMode::Off, FaceIndexMode::On] {
            let prev = set_face_index_mode(mode);
            let s0 = find_ref_scans();
            let t = Instant::now();
            let r = rep(&a, &msg);
            let s = t.elapsed().as_secs_f64();
            set_face_index_mode(prev);
            println!("TIMING {mode:?}: {} faces, {} mates, {n} poses, {:.3} s, {:.3} ms per pose, {} scans, reply 0x{:016x}", a.body.face_ids().count(), a.asm.mates.len(), s, s * 1e3 / n as f64, find_ref_scans() - s0, fnv(&r));
            out.push(r);
        }
        assert!(out.iter().all(|r| *r == out[0]), "the replies differ between index off and on");
    }
}
