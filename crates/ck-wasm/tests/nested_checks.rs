//! Nested part regens judge only the results whose check can change the outcome (`Brep::only_deciding_checks`): a blend's
//! (refused when invalid) and an appending feature's. The other results' warnings and verdicts were thrown away
//! (`regen_nested` keeps the body, the errors and the connectors), so skipping their checks must leave every nested result and
//! every whole regen reply exactly as when every result is judged.
//!
//! Each case is regenerated through the server path (`ck_server::handle`) in a thread of its own (every cache is per
//! thread), once judging every nested result and once judging only the deciding ones. Both replies must hash to the saved
//! value, taken from the code before this change on the build machine (glibc libm). The nested results (`regen_nested` of every
//! inserted part: errors, body key, connectors, trace labels) must be the same both ways. The cases include nested parts
//! whose intermediate result is invalid (a fillet left open or with a vertex off its edge, a cut left open, a block left inside out
//! before a fillet): the refusals and the insert's own check come out the same.
//!
//! Timing (runs only with `CK_NESTED_DOC` set to a document path): regenerates that document both ways, alternately, and
//! prints the wall times; the replies must be the same.
use ck_json::Json;
use ck_model::features::mate;
use ck_topo::body::Body;

const TOP: &str = r#"{"kind":"std","id":"top"}"#;

fn rect(sk: &str, ext: &str, x: f64, y: f64, w: f64, h: f64, op: &str, end: &str) -> String {
    let p = [(x, y), (x + w, y), (x + w, y + h), (x, y + h)];
    let pts: Vec<String> = p.iter().enumerate().map(|(i, (a, b))| format!(r#"{{"id":"p{i}","x":{a},"y":{b}}}"#)).collect();
    let es: Vec<String> = (0..4).map(|i| format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % 4)).collect();
    format!(
        r#"{{"type":"sketch","id":"{sk}","plane":{TOP},"points":[{}],"entities":[{}],"constraints":[]}},{{"type":"extrude","id":"{ext}","op":"{op}","sketch":"{sk}",{end}}}"#,
        pts.join(","),
        es.join(",")
    )
}

fn circle(sk: &str, ext: &str, x: f64, y: f64, r: f64, op: &str, end: &str) -> String {
    format!(
        r#"{{"type":"sketch","id":"{sk}","plane":{TOP},"points":[{{"id":"o","x":{x},"y":{y}}}],"entities":[{{"type":"circle","id":"e1","c":"o","r":{r}}}],"constraints":[]}},{{"type":"extrude","id":"{ext}","op":"{op}","sketch":"{sk}",{end}}}"#
    )
}

const BLIND10: &str = r#""end":"blind","depth":10"#;
const THROUGH: &str = r#""end":"throughBoth""#;

fn part(features: &[String]) -> String {
    format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","))
}

/// Plate, boss and through hole: 6, 8, 9 faces (never 7).
fn plain() -> String {
    part(&[rect("F1", "F2", 0.0, 0.0, 20.0, 20.0, "add", BLIND10), circle("F3", "F4", 10.0, 10.0, 5.0, "add", r#""end":"blind","depth":16"#), circle("F5", "F6", 10.0, 10.0, 2.0, "cut", THROUGH)])
}

/// Plate (6 faces), a fillet of a vertical edge (7), a chamfer of a top edge (8), a through hole (9).
fn blended() -> String {
    part(&[
        rect("F1", "F2", 0.0, 0.0, 40.0, 30.0, "add", BLIND10),
        r#"{"type":"fillet","id":"F3","radius":3,"edges":[{"faces":["F2.S.e0","F2.S.e1"]}]}"#.into(),
        r#"{"type":"chamfer","id":"F4","distance":1,"edges":[{"faces":["F2.C1","F2.S.e2"],"at":[20,30,10]}]}"#.into(),
        circle("F5", "F6", 10.0, 10.0, 2.0, "cut", THROUGH),
    ])
}

/// Plate (6 faces) and a through hole (7).
fn holed() -> String {
    part(&[rect("F1", "F2", 0.0, 0.0, 20.0, 20.0, "add", BLIND10), circle("F3", "F4", 10.0, 10.0, 3.0, "cut", THROUGH)])
}

/// Plate (6 faces), a separate block as a new body (12), then a fillet of the plate (13): when the block is left inside out,
/// the fillet's result has the same fault, which the fillet did not add (its baseline is the block's verdict).
fn block_then_fillet() -> String {
    part(&[
        rect("F1", "F2", 0.0, 0.0, 40.0, 30.0, "add", BLIND10),
        rect("F3", "F4", 60.0, 0.0, 10.0, 10.0, "newBody", BLIND10),
        r#"{"type":"fillet","id":"F5","radius":2,"edges":[{"faces":["F2.S.e0","F2.S.e1"]}]}"#.into(),
    ])
}

/// A feature that fails (its sketch is missing), then a fillet.
fn failing_then_fillet() -> String {
    part(&[
        rect("F1", "F2", 0.0, 0.0, 40.0, 30.0, "add", BLIND10),
        r#"{"type":"extrude","id":"F3","op":"add","sketch":"S9","end":"blind","depth":5}"#.into(),
        r#"{"type":"fillet","id":"F4","radius":2,"edges":[{"faces":["F2.S.e0","F2.S.e1"]}]}"#.into(),
    ])
}

/// A part that is itself an assembly (two inserts), then a cut through both.
fn sub_assembly() -> String {
    part(&[ins("F1", &plain(), r#","fixed":true"#), ins("F2", &holed(), r#","dx":30"#), rect("F3", "F4", -5.0, 8.0, 60.0, 4.0, "cut", THROUGH)])
}

fn ins(id: &str, p: &str, extra: &str) -> String {
    format!(r#"{{"type":"insertPart","id":"{id}","name":"{id}","part":{p}{extra}}}"#)
}

fn assembly(parts: &[String]) -> String {
    let fs: Vec<String> = parts.iter().enumerate().map(|(i, p)| ins(&format!("F{}", i + 1), p, &format!(r#","dx":{}{}"#, i as f64 * 60.0, if i == 0 { r#","fixed":true"# } else { "" }))).collect();
    format!(r#"{{"format":"ck-part","version":1,"kind":"assembly","features":[{}]}}"#, fs.join(","))
}

fn drop_last_face(b: &mut Body) {
    let f = b.face_ids().last().unwrap();
    b.faces[f.idx()].alive = false;
    for l in b.faces[f.idx()].loops.clone() {
        b.loops[l.idx()].alive = false;
        for c in b.loops[l.idx()].coedges.clone() {
            b.coedges[c.idx()].alive = false;
        }
    }
}
fn open_at_7(b: &mut Body) {
    if b.num_faces() == 7 {
        drop_last_face(b)
    }
}
fn last_lump_inside_out_at_12(b: &mut Body) {
    if b.num_faces() == 12 {
        let l = b.lump_ids().last().unwrap();
        for f in ck_topo::mass::lump_faces(b, l) {
            ck_topo::orient::flip_face(b, f);
        }
    }
}
fn vertex_off_at_7(b: &mut Body) {
    if b.num_faces() == 7 {
        let v = b.edges.iter().find(|e| e.t1 > e.t0).map(|e| e.v0).unwrap();
        b.vertices[v.idx()].p.z += 0.05;
    }
}
fn vertex_slightly_off_at_7(b: &mut Body) {
    if b.num_faces() == 7 {
        let v = b.edges.iter().find(|e| e.t1 > e.t0).map(|e| e.v0).unwrap();
        b.vertices[v.idx()].p.z += 0.002;
    }
}

type Hook = Option<fn(&mut Body)>;

/// (name, document, nested corruption hook, text the reply must contain)
fn cases() -> Vec<(&'static str, String, Hook, &'static str)> {
    vec![
        ("hinge door fixture", include_str!("../../ck-model/tests/fixtures/assembly-hinge-door.ckpart").to_string(), None, r#""ok":true"#),
        ("gear train fixture", include_str!("../../ck-model/tests/fixtures/assembly-gear-train.ckpart").to_string(), None, r#""ok":true"#),
        ("valid blends, a failing feature, a sub-assembly", assembly(&[plain(), blended(), failing_then_fillet(), sub_assembly(), block_then_fillet()]), None, "F3: missingSketch"),
        ("fillet left open: refused", assembly(&[plain(), blended()]), Some(open_at_7), "F3: blendResultInvalid"),
        ("fillet with a vertex 0.05 off: refused", assembly(&[plain(), blended()]), Some(vertex_off_at_7), "F3: blendResultInvalid"),
        ("fillet with a vertex 2e-3 off: kept", assembly(&[plain(), blended()]), Some(vertex_slightly_off_at_7), r#""ok":true"#),
        ("cut left open, no blend: the insert's check reports it", assembly(&[plain(), holed()]), Some(open_at_7), "resultInvalid"),
        ("a block left inside out, then a fillet: kept", assembly(&[plain(), block_then_fillet()]), Some(last_lump_inside_out_at_12), r#""errors":[]"#),
    ]
}

fn fnv(h: &mut u64, bytes: &[u8]) {
    for b in bytes {
        *h ^= *b as u64;
        *h = h.wrapping_mul(0x100000001b3);
    }
}

/// The reply to a regen of `doc` with the time fields (`ms`, `trace`) dropped: (its JSON text, hash of the text and the
/// binary buffers).
fn reply(doc: &str) -> (String, u64) {
    ck_wasm::engine::install();
    let r = ck_server::handle(format!(r#"{{"id":1,"msg":{{"type":"regen","tag":"n","part":{doc}}}}}"#).as_bytes());
    let jl = u32::from_le_bytes([r[0], r[1], r[2], r[3]]) as usize;
    let mut j = ck_json::parse(std::str::from_utf8(&r[4..4 + jl]).unwrap()).unwrap();
    if let Json::Obj(kv) = &mut j {
        kv.retain(|(k, _)| k != "ms" && k != "trace");
    }
    let text = ck_json::to_string(&j);
    let mut h = 0xcbf29ce484222325u64;
    fnv(&mut h, text.as_bytes());
    fnv(&mut h, &r[4 + jl..]);
    (text, h)
}

fn labels(s: &ck_model::features::Span, out: &mut String) {
    out.push_str(&s.label);
    out.push('[');
    for c in &s.children {
        labels(c, out);
    }
    out.push(']');
}

/// Every inserted part of `doc` (and of its nested assemblies) regenerated alone: errors, body key, connectors, trace labels.
fn nested(doc: &str) -> String {
    let part = ck_model::Part::parse(doc).unwrap();
    let mut out = String::new();
    let mut todo = vec![part];
    while let Some(p) = todo.pop() {
        for f in &p.features {
            if let ck_model::features::FeatureKind::InsertPart { part: Some(q), .. } = &f.kind {
                let (span, n) = mate::regen_nested(q);
                let key = n.body.as_deref().map(ck_model::features::central_validate::key);
                out += &format!("{}: errors {:?} key {key:?} faces {:?} connectors {:?} trace ", f.id, n.errors, n.body.as_ref().map(|b| b.num_faces()), n.connectors);
                labels(&span, &mut out);
                out.push('\n');
                todo.push((**q).clone());
            }
        }
    }
    out
}

/// `(reply text, reply hash, nested results)` in a fresh thread.
fn run(doc: &str, every: bool, hook: Hook) -> (String, u64, String) {
    let doc = doc.to_string();
    std::thread::Builder::new()
        .stack_size(64 << 20)
        .spawn(move || {
            mate::set_nested_test_hooks(every, hook);
            let (t, h) = reply(&doc);
            (t, h, nested(&doc))
        })
        .unwrap()
        .join()
        .unwrap()
}

/// FNV-1a 64 of each case's reply (same order as [`cases`]), from the code before this change (every nested result judged),
/// taken on the build machine. Cases 3 to 5 were taken again when an inserted part that fails to build kept its place: the third
/// places the body its failing part reached (`shownFaces`, the component `partial`), the fourth and fifth refuse to place it (`notPlaced`: the
/// corruption left the reached body open, or with a vertex off its curve); the other replies are unchanged.
const GOLDEN: &[u64] = &[
    0x25f4a567f4d87bc9,
    0x31dfebc65a50ab20,
    0x68d6fef3ed948e08,
    0x10bb369838a8e2ad,
    0x708e59906435e499,
    0x86800ee4fd5b766d,
    0xf2a6cf6f50ee8e97,
    0x12c294cca09e38b3,
];

#[test]
fn nested_results_and_replies_are_the_same_with_only_the_deciding_checks() {
    let mut got = vec![];
    let mut bad: Vec<String> = vec![];
    for (i, (name, doc, hook, want)) in cases().into_iter().enumerate() {
        let (ta, ha, na) = run(&doc, true, hook);
        let (tb, hb, nb) = run(&doc, false, hook);
        println!("CASE {name}: every 0x{ha:016x} deciding 0x{hb:016x} reply {}", &tb[..tb.len().min(1500)]);
        println!("NESTED {name}:\n{nb}");
        if na != nb {
            bad.push(format!("{name}: nested results differ:\n{na}\n{nb}"));
        }
        if ta != tb || ha != hb {
            bad.push(format!("{name}: replies differ"));
        }
        if !tb.contains(want) {
            bad.push(format!("{name}: the reply does not contain {want}"));
        }
        if GOLDEN.get(i) != Some(&hb) {
            bad.push(format!("{name}: reply changed against the saved hash"));
        }
        got.push(hb);
    }
    println!("GOLDEN {}", got.iter().map(|h| format!("0x{h:016x}")).collect::<Vec<_>>().join(", "));
    assert!(bad.is_empty(), "{bad:#?}");
}

#[test]
fn timing_of_a_document() {
    let Ok(path) = std::env::var("CK_NESTED_DOC") else { return };
    let doc = std::fs::read_to_string(&path).unwrap();
    let mut hashes = vec![];
    for every in [true, false, true, false] {
        let d = doc.clone();
        let (secs, h) = std::thread::Builder::new()
            .stack_size(64 << 20)
            .spawn(move || {
                mate::set_nested_test_hooks(every, None);
                let t = std::time::Instant::now();
                let (_, h) = reply(&d);
                (t.elapsed().as_secs_f64(), h)
            })
            .unwrap()
            .join()
            .unwrap();
        println!("TIMING every_check={every} wall_s={secs:.2} reply=0x{h:016x}");
        hashes.push(h);
    }
    assert!(hashes.iter().all(|h| *h == hashes[0]), "replies differ: {hashes:x?}");
}
