//! `fill` strictness: a fill never comes back at a lower continuity than asked without saying so.
//!
//! Before this change a single-face fill asked for G1 to G3 on a boundary whose neighbours are not coplanar returned
//! the plane or ruled patch, which only touches them (G0), with no error; the bodies were byte-identical to the G0
//! request. Now every fill result is measured on its joins (the continuity analysis) and such a request is refused with
//! `fillContinuityNotReached`; an n-sided G1 patch says what it reached in the `fill` marker.
//!
//! The pinned hashes were taken on the base commit (before the change) with the same helpers: FNV-1a of the whole regen
//! reply (numbers rounded to 10 significant digits) and of the encoded bodies. Every fill that met its request replies
//! byte for byte as before.
use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts, RegenResult};
use ck_model::Part;
use ck_topo::body::{Body, FaceId};

struct Exec(Brep);
impl regen::FeatureExec for Exec {
    fn face_count(&self) -> Option<usize> {
        self.0.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.0.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.0.exec(s, f)
    }
}

fn run(src: &str) -> (RegenResult, Exec) {
    let part = Part::parse(src).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    (res, ex)
}

fn round(j: &Json) -> Json {
    match j {
        Json::Num(n) => Json::Num(if *n == 0.0 || !n.is_finite() { *n } else { format!("{n:.9e}").parse().unwrap_or(*n) }),
        Json::Arr(a) => Json::Arr(a.iter().map(round).collect()),
        Json::Obj(o) => Json::Obj(o.iter().map(|(k, v)| (k.clone(), round(v))).collect()),
        other => other.clone(),
    }
}

fn fnv(bytes: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    for b in bytes {
        h ^= *b as u64;
        h = h.wrapping_mul(0x100000001b3);
    }
    h
}

fn hashes(res: &RegenResult, ex: &Exec) -> (u64, u64) {
    let reply = fnv(round(&res.to_json()).to_string().as_bytes());
    let mut bytes = vec![];
    if let Some(b) = ex.0.body.as_ref() {
        bytes.extend(ck_topo::codec::encode(b));
    }
    for (id, s) in &ex.0.surfs {
        bytes.extend(id.as_bytes());
        bytes.extend(ck_topo::codec::encode(s));
    }
    (reply, fnv(&bytes))
}

const R: f64 = 10.0;
const H: f64 = 5.0;

fn corner(n: usize, i: usize) -> (f64, f64) {
    let a = std::f64::consts::TAU * i as f64 / n as f64;
    (R * a.cos(), R * a.sin())
}

/// fill_n_sided.rs's dish
fn prism_part(n: usize, edges: usize, fill_extra: &str) -> String {
    let mut pts = String::new();
    let mut ents = String::new();
    for i in 0..n {
        let (x, y) = corner(n, i);
        pts += &format!(r#"{}{{"id":"p{i}","x":{x},"y":{y}}}"#, if i > 0 { "," } else { "" });
        ents += &format!(r#"{}{{"type":"line","id":"e{}","p1":"p{i}","p2":"p{}"}}"#, if i > 0 { "," } else { "" }, i + 1, (i + 1) % n);
    }
    let picks: Vec<String> = (0..edges)
        .map(|i| {
            let (a, b) = (corner(n, i), corner(n, (i + 1) % n));
            format!(r#"{{"faces":["F2.S.e{}"],"at":[{},{},{H}]}}"#, i + 1, (a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0)
        })
        .collect();
    format!(
        r#"{{"format":"ck-part","version":1,"name":"t","features":[
  {{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"front"}},"points":[{pts}],"entities":[{ents}],"constraints":[]}},
  {{"type":"surfaceExtrude","id":"F2","sketch":"S1","end":"blind","depth":{H}}},
  {{"type":"surfacePlanar","id":"F3","sketch":"S1"}},
  {{"type":"knit","id":"F4","surfaces":["F2","F3"]}},
  {{"type":"fill","id":"F5","edges":[{}],{fill_extra}}}
 ]}}"#,
        picks.join(",")
    )
}

/// fill_n_sided_curved.rs's outline
fn outline(n: usize, bulge: bool) -> String {
    let mut pts = String::new();
    let mut ents = String::new();
    for i in 0..n {
        let (x, y) = corner(n, i);
        pts += &format!(r#"{}{{"id":"p{i}","x":{x},"y":{y}}}"#, if i > 0 { "," } else { "" });
    }
    for i in 0..n {
        let j = (i + 1) % n;
        let sep = if i > 0 { "," } else { "" };
        if bulge {
            let (a, b) = (corner(n, i), corner(n, j));
            let (mx, my) = ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0);
            let m = (mx * mx + my * my).sqrt();
            let (ux, uy) = (mx / m, my / m);
            let c = m - 14.0;
            pts += &format!(r#",{{"id":"c{i}","x":{},"y":{}}}"#, ux * c, uy * c);
            ents += &format!(r#"{sep}{{"type":"arc","id":"e{}","c":"c{i}","p1":"p{i}","p2":"p{j}"}}"#, i + 1);
        } else {
            ents += &format!(r#"{sep}{{"type":"line","id":"e{}","p1":"p{i}","p2":"p{j}"}}"#, i + 1);
        }
    }
    format!(r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"front"}},"points":[{pts}],"entities":[{ents}],"constraints":[]}}"#)
}

fn dish_features(outline: &str, draft: f64, saddle: bool) -> (String, Vec<String>) {
    let mut f = vec![outline.to_string(), format!(r#"{{"type":"extrude","id":"F2","op":"add","sketch":"S1","end":"blind","depth":10,"draft":{draft}}}"#)];
    let top = if saddle {
        f.push(r#"{"type":"sketch","id":"S3","plane":{"kind":"std","id":"top"},"points":[{"id":"c","x":0,"y":-40}],"entities":[{"type":"circle","id":"c1","c":"c","r":34}],"constraints":[]}"#.into());
        f.push(r#"{"type":"extrude","id":"F4","op":"cut","sketch":"S3","end":"throughBoth","depth":0}"#.into());
        "F4.S.c1"
    } else {
        "F2.C1"
    };
    f.push(format!(r#"{{"type":"deleteFace","id":"F5","faces":["{top}"]}}"#));
    let feats = f.join(",");
    let src = format!(r#"{{"format":"ck-part","version":1,"name":"t","features":[{feats}]}}"#);
    let (res, ex) = run(&src);
    assert!(res.errors.is_empty());
    let (_, sheet) = ex.0.surfs.iter().find(|(id, _)| id == "F5").expect("the open dish");
    let mut picks = vec![];
    for e in sheet.edge_ids() {
        let cs: Vec<_> = sheet.edge_coedges(e).into_iter().filter(|&c| sheet.coedge(c).alive).collect();
        if cs.len() != 1 {
            continue;
        }
        let ed = sheet.edge(e);
        let m = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
        let face = sheet.face_id_str(sheet.coedge_face(cs[0]));
        picks.push(format!(r#"{{"faces":["{face}"],"at":[{},{},{}]}}"#, m.x, m.y, m.z));
    }
    (feats, picks)
}

fn dish(outline: &str, draft: f64, saddle: bool, drop: usize, fill_extra: &str) -> String {
    let (feats, picks) = dish_features(outline, draft, saddle);
    let picks = picks[..picks.len() - drop].join(",");
    format!(r#"{{"format":"ck-part","version":1,"name":"t","features":[{feats},{{"type":"fill","id":"F6","edges":[{picks}],{fill_extra}}}]}}"#)
}

/// A flat square plate with a square hole (one sheet face); the fill closes the hole.
fn holed_plate(extra: &str) -> String {
    let sk = r#"{"type":"sketch","id":"S1","plane":{"kind":"std","id":"front"},"points":[{"id":"a","x":-10,"y":-10},{"id":"b","x":10,"y":-10},{"id":"c","x":10,"y":10},{"id":"d","x":-10,"y":10},{"id":"e","x":-4,"y":-4},{"id":"f","x":4,"y":-4},{"id":"g","x":4,"y":4},{"id":"h","x":-4,"y":4}],"entities":[{"type":"line","id":"e1","p1":"a","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"c"},{"type":"line","id":"e3","p1":"c","p2":"d"},{"type":"line","id":"e4","p1":"d","p2":"a"},{"type":"line","id":"e5","p1":"e","p2":"f"},{"type":"line","id":"e6","p1":"f","p2":"g"},{"type":"line","id":"e7","p1":"g","p2":"h"},{"type":"line","id":"e8","p1":"h","p2":"e"}],"constraints":[]}"#;
    let base = format!(r#"{{"format":"ck-part","version":1,"name":"t","features":[{sk},{{"type":"surfacePlanar","id":"F2","sketch":"S1"}}]}}"#);
    let (res, ex) = run(&base);
    assert!(res.errors.is_empty(), "{:?}", res.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    let (_, sheet) = ex.0.surfs.iter().find(|(id, _)| id == "F2").expect("plate");
    let mut picks = vec![];
    for e in sheet.edge_ids() {
        let ed = sheet.edge(e);
        let m = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
        if m.x.abs() > 5.0 || m.y.abs() > 5.0 {
            continue;
        }
        let cs = sheet.edge_coedges(e);
        let face = sheet.face_id_str(sheet.coedge_face(cs[0]));
        picks.push(format!(r#"{{"faces":["{face}"],"at":[{},{},{}]}}"#, m.x, m.y, m.z));
    }
    assert_eq!(picks.len(), 4);
    format!(r#"{},{{"type":"fill","id":"F3","edges":[{}],{extra}}}]}}"#, &base[..base.len() - 2], picks.join(","))
}


/// The pinned base results: (case, reply hash, bodies hash). Cases named as in `all_cases`. (The bodies of the drafted arc walls
/// were pinned again when a draft began to store the outlines of its cones: same curves, corners and surfaces, same replies.)
const PINS: &[(&str, u64, u64)] = &[
    ("prism4 single G0", 0xccb88f0bf270c4ef, 0x0811c61748ed87b1),
    ("prism4 3of4 single G0", 0xccb88f0bf270c4ef, 0xa962a9492b166faa),
    ("arc walls single G0", 0x241b07b30c42a54e, 0x3896a4646b1e064a),
    ("holed plate single G0", 0x4fb248580a30f364, 0xf1e343a4c988058a),
    ("holed plate loose G0", 0x4fb248580a30f364, 0xb30047a5735bcd86),
    ("holed plate nSided G0", 0x4fb248580a30f364, 0xc452d02050e87ddc),
    ("holed plate single G1", 0x4fb248580a30f364, 0xf1e343a4c988058a),
    ("holed plate loose G1", 0x4fb248580a30f364, 0xb30047a5735bcd86),
    ("holed plate nSided G1", 0x4fb248580a30f364, 0x6d61dc4afd58a8fc),
    ("holed plate single G2", 0x4fb248580a30f364, 0xf1e343a4c988058a),
    ("holed plate loose G2", 0x4fb248580a30f364, 0xb30047a5735bcd86),
    ("holed plate single G3", 0x4fb248580a30f364, 0xf1e343a4c988058a),
    ("holed plate loose G3", 0x4fb248580a30f364, 0xb30047a5735bcd86),
    ("prism3 nSided G0", 0xd82267fa7c9b822a, 0xeb84cdbb2ca63f34),
    ("drafted prism n=3 nSided G0", 0xd82267fa7c9b822a, 0x841071050ba7b1db),
    ("arc walls n=3 nSided G0", 0x800df5a7e63de5d7, 0x829c5910946aa5d9),
    ("drafted arc walls n=3 nSided G0", 0x800df5a7e63de5d7, 0x1aa563002b308898),
    ("saddle on prism n=3 nSided G0", 0x19364406bb8a02f0, 0x85b7056d6ff8c79e),
    ("saddle on drafted prism n=3 nSided G0", 0x19364406bb8a02f0, 0x79d90722eb70bc22),
    ("saddle on arc walls n=3 nSided G0", 0x6e98db0b08238ad7, 0x27563e01cefd4a5f),
    ("saddle on drafted arc walls n=3 nSided G0", 0x6e98db0b08238ad7, 0xb956bf76129e1f3d),
    ("prism3 nSided G1", 0xd82267fa7c9b822a, 0x0e533e790a151b74),
    ("drafted prism n=3 nSided G1", 0xd82267fa7c9b822a, 0x8543ea8f134b6094),
    ("arc walls n=3 nSided G1", 0x800df5a7e63de5d7, 0x9ef5904927ffb1f8),
    ("drafted arc walls n=3 nSided G1", 0x800df5a7e63de5d7, 0xbaf1ceedaee5e45f),
    ("saddle on prism n=3 nSided G1", 0x19364406bb8a02f0, 0xfdd68bedc21b944b),
    ("saddle on drafted prism n=3 nSided G1", 0x19364406bb8a02f0, 0x4728e57bfedc1dc3),
    ("saddle on arc walls n=3 nSided G1", 0x6e98db0b08238ad7, 0x8bac460a74ad2395),
    ("saddle on drafted arc walls n=3 nSided G1", 0x6e98db0b08238ad7, 0x9fcdb4b9bce825b6),
    ("prism4 nSided G0", 0xccb88f0bf270c4ef, 0x51cd5296c16f4cb0),
    ("drafted prism n=4 nSided G0", 0xccb88f0bf270c4ef, 0x9396a9fdf6d6d697),
    ("arc walls n=4 nSided G0", 0x241b07b30c42a54e, 0x564af1709a8cc6b5),
    ("drafted arc walls n=4 nSided G0", 0x241b07b30c42a54e, 0x13e3d5847d3c4384),
    ("saddle on prism n=4 nSided G0", 0xea7e95ba9bdd0dff, 0x7ec6b05959cac82f),
    ("saddle on drafted prism n=4 nSided G0", 0xea7e95ba9bdd0dff, 0xc9142fc513dedd80),
    ("saddle on arc walls n=4 nSided G0", 0xa7cdeb6eedf4c7dc, 0x300b54724b5fe729),
    ("saddle on drafted arc walls n=4 nSided G0", 0xa7cdeb6eedf4c7dc, 0x46b8545d88af6c10),
    ("prism4 nSided G1", 0xccb88f0bf270c4ef, 0x2615b80bd2c010ca),
    ("drafted prism n=4 nSided G1", 0xccb88f0bf270c4ef, 0x912208940b3283a6),
    ("arc walls n=4 nSided G1", 0x241b07b30c42a54e, 0x9fcdec30e1e4c3d5),
    ("drafted arc walls n=4 nSided G1", 0x241b07b30c42a54e, 0x9ef47a98b0e98b8c),
    ("saddle on prism n=4 nSided G1", 0xea7e95ba9bdd0dff, 0x9f318edddac3ea18),
    ("saddle on drafted prism n=4 nSided G1", 0xea7e95ba9bdd0dff, 0x90ec6e267602b442),
    ("saddle on arc walls n=4 nSided G1", 0xa7cdeb6eedf4c7dc, 0xcdda2f79588aa8de),
    ("saddle on drafted arc walls n=4 nSided G1", 0xa7cdeb6eedf4c7dc, 0x420121631390a516),
    ("prism5 nSided G0", 0x349958df826fe064, 0x7aba76739de5be82),
    ("drafted prism n=5 nSided G0", 0x349958df826fe064, 0x50c36a1ce6a3d09e),
    ("arc walls n=5 nSided G0", 0x754f71af714ccfec, 0xe3f4077ceea0070b),
    ("drafted arc walls n=5 nSided G0", 0x754f71af714ccfec, 0xf4419a58b9051b2d),
    ("saddle on prism n=5 nSided G0", 0x3d1ca226617143fe, 0x17128c27e78fa11f),
    ("saddle on drafted prism n=5 nSided G0", 0x3d1ca226617143fe, 0xe3a0cbbb98fc59bb),
    ("saddle on arc walls n=5 nSided G0", 0x81169d8a91973816, 0x09c18749329e8598),
    ("saddle on drafted arc walls n=5 nSided G0", 0x81169d8a91973816, 0x3266ef4abfeccaed),
    ("prism5 nSided G1", 0x349958df826fe064, 0xfbb008a123d264dc),
    ("drafted prism n=5 nSided G1", 0x349958df826fe064, 0x988e50ab2a82afe5),
    ("arc walls n=5 nSided G1", 0x754f71af714ccfec, 0xd18742f74a2dc958),
    ("drafted arc walls n=5 nSided G1", 0x754f71af714ccfec, 0x46dafa943cf0d036),
    ("saddle on prism n=5 nSided G1", 0x3d1ca226617143fe, 0x3916d0a925a09f3e),
    ("saddle on drafted prism n=5 nSided G1", 0x3d1ca226617143fe, 0x6c6927b033bcb330),
    ("saddle on arc walls n=5 nSided G1", 0x81169d8a91973816, 0x322b7fe1986ce060),
    ("saddle on drafted arc walls n=5 nSided G1", 0x81169d8a91973816, 0x2041180fc9aa9fa4),
    ("prism6 nSided G0", 0x3470343de02e5983, 0x87a361799179b2e5),
    ("drafted prism n=6 nSided G0", 0x3470343de02e5983, 0x16d8ebcf341d9304),
    ("arc walls n=6 nSided G0", 0x977a995b4c0bb091, 0x0ba3c3d41374b6ea),
    ("drafted arc walls n=6 nSided G0", 0x977a995b4c0bb091, 0x16a72aa32cae1859),
    ("saddle on prism n=6 nSided G0", 0x91f67b5ab22e8c7b, 0xd5a13801ce2190ea),
    ("saddle on drafted prism n=6 nSided G0", 0x91f67b5ab22e8c7b, 0x1aec4c610dc9a0ef),
    ("saddle on arc walls n=6 nSided G0", 0x825f0db5de524935, 0x66df7bd214425cdd),
    ("saddle on drafted arc walls n=6 nSided G0", 0x825f0db5de524935, 0x8fe9ccd4c1d0319e),
    ("prism6 nSided G1", 0x3470343de02e5983, 0xd541d534dece1137),
    ("drafted prism n=6 nSided G1", 0x3470343de02e5983, 0x756d4d4131801cef),
    ("arc walls n=6 nSided G1", 0x977a995b4c0bb091, 0xa50417fa02280d6e),
    ("drafted arc walls n=6 nSided G1", 0x977a995b4c0bb091, 0x01587e62143fdd8c),
    ("saddle on prism n=6 nSided G1", 0x91f67b5ab22e8c7b, 0x101b3dd1dbe401b5),
    ("saddle on drafted prism n=6 nSided G1", 0x91f67b5ab22e8c7b, 0xa11a112553de70f5),
    ("saddle on arc walls n=6 nSided G1", 0x825f0db5de524935, 0xf8e9d53da81d5efc),
    ("saddle on drafted arc walls n=6 nSided G1", 0x825f0db5de524935, 0xd26d7538c90cb23e),
    ("prism5 nSided loose", 0x349958df826fe064, 0x939d100be18b7613),
    ("prism4 default", 0xccb88f0bf270c4ef, 0x0811c61748ed87b1),
];

fn level(c: &str) -> u8 {
    c.as_bytes()[1] - b'0'
}

/// Every case of the probe, by name: (name, source, fill feature id).
fn all_cases() -> Vec<(String, String, &'static str)> {
    let mut v = vec![];
    for c in ["G0", "G1", "G2", "G3"] {
        let m = |x: &str| format!(r#""merge":true,"continuity":"{x}""#);
        v.push((format!("prism4 single {c}"), prism_part(4, 4, &m(c)), "F5"));
        v.push((format!("prism4 3of4 single {c}"), prism_part(4, 3, &m(c)), "F5"));
        v.push((format!("saddle single {c}"), dish(&outline(4, false), 0.0, true, 0, &m(c)), "F6"));
        v.push((format!("saddle open single {c}"), dish(&outline(4, false), 0.0, true, 1, &m(c)), "F6"));
        v.push((format!("saddle open single loose {c}"), dish(&outline(4, false), 0.0, true, 1, &format!(r#""merge":false,"continuity":"{c}""#)), "F6"));
        v.push((format!("arc walls single {c}"), dish(&outline(4, true), 0.0, false, 0, &m(c)), "F6"));
        v.push((format!("holed plate single {c}"), holed_plate(&m(c)), "F3"));
        v.push((format!("holed plate loose {c}"), holed_plate(&format!(r#""merge":false,"continuity":"{c}""#)), "F3"));
    }
    for n in [3usize, 4, 5, 6] {
        for c in ["G0", "G1"] {
            let x = format!(r#""merge":true,"patch":"nSided","continuity":"{c}""#);
            v.push((format!("prism{n} nSided {c}"), prism_part(n, n, &x), "F5"));
            for (label, bulge, draft, saddle) in DISHES {
                v.push((format!("{label} n={n} nSided {c}"), dish(&outline(n, *bulge), *draft, *saddle, 0, &x), "F6"));
            }
        }
    }
    v.push(("holed plate nSided G0".into(), holed_plate(r#""merge":true,"patch":"nSided","continuity":"G0""#), "F3"));
    v.push(("holed plate nSided G1".into(), holed_plate(r#""merge":true,"patch":"nSided","continuity":"G1""#), "F3"));
    v.push(("prism5 nSided loose".into(), prism_part(5, 5, r#""merge":false,"patch":"nSided""#), "F5"));
    v.push(("prism4 default".into(), prism_part(4, 4, r#""merge":true"#), "F5"));
    v
}

const DISHES: &[(&str, bool, f64, bool)] = &[
    ("drafted prism", false, 15.0, false),
    ("arc walls", true, 0.0, false),
    ("drafted arc walls", true, 10.0, false),
    ("saddle on prism", false, 0.0, true),
    ("saddle on drafted prism", false, 12.0, true),
    ("saddle on arc walls", true, 0.0, true),
    ("saddle on drafted arc walls", true, 10.0, true),
];

/// The body holding the fill's faces (the solid, or the surface body that has them).
fn fill_body<'a>(ex: &'a Exec, feat: &str) -> Option<&'a Body> {
    let has = |b: &Body| b.face_ids().any(|f| b.face(f).name.feature == feat);
    ex.0.body.as_ref().filter(|b| has(b)).or_else(|| ex.0.surfs.iter().map(|(_, b)| b).find(|b| has(b)))
}

/// An independent re-measure of a returned fill's joins, at twice the analysis' sample count and with the plain
/// tolerances: (lowest level as -1..=3, largest angle in degrees, smallest angle per joined edge).
fn remeasure(b: &Body, feat: &str, gap_tol: f64) -> (i32, f64, Vec<f64>) {
    let set = ck_ops::continuity::Settings { required: 3, n: 96, ..Default::default() };
    let tol = set.tol;
    let is_patch = |f: FaceId| b.face(f).name.feature == feat;
    let (mut lowest, mut amax, mut mins) = (3i32, 0.0f64, vec![]);
    for e in b.edge_ids() {
        let fs = b.edge_faces(e);
        if !(fs.iter().any(|&f| is_patch(f)) && fs.iter().any(|&f| !is_patch(f))) {
            continue;
        }
        let r = ck_ops::continuity::judge_edge(b, e, &set);
        assert!(!r.samples.is_empty(), "a joined edge has two faces");
        let mut emin = f64::INFINITY;
        for s in &r.samples {
            let l = if s.gap > gap_tol {
                -1
            } else if s.angle > tol[1] {
                0
            } else if s.g2 > tol[2] {
                1
            } else if !s.rate_ok || s.g3 > tol[3] {
                2
            } else {
                3
            };
            lowest = lowest.min(l);
            amax = amax.max(s.angle);
            emin = emin.min(s.angle);
        }
        mins.push(emin);
    }
    (lowest, amax, mins)
}

fn errors(res: &RegenResult) -> Vec<(String, String)> {
    res.errors.iter().map(|e| (e.feature.clone(), e.error.code.clone())).collect()
}

/// A field of the first wire error.
fn param(res: &RegenResult, key: &str) -> Option<Json> {
    res.errors.first().and_then(|e| e.error.params.iter().find(|(k, _)| k == key)).map(|(_, v)| v.clone())
}

fn fill_marker(res: &RegenResult, feat: &str) -> Option<Json> {
    res.to_json()
        .get_arr("markers")
        .and_then(|a| a.iter().find(|m| m.as_arr().and_then(|x| x.first()).and_then(|x| x.as_str()) == Some(feat)).cloned())
        .and_then(|m| m.as_arr().and_then(|x| x.get(1)).and_then(|x| x.get("fill")).cloned())
}

/// The reply with the `fill` marker of `feat` taken out: with the emptied `markers` list kept, and without the key.
fn without_fill_marker(reply: &Json, feat: &str) -> Vec<Json> {
    let Some(o) = reply.as_obj() else { return vec![] };
    let is_fill = |m: &Json| m.as_arr().is_some_and(|a| a.first().and_then(|x| x.as_str()) == Some(feat) && a.get(1).and_then(|x| x.get("fill")).is_some());
    let kept: Vec<(String, Json)> = o
        .iter()
        .map(|(k, v)| (k.clone(), if k == "markers" { Json::Arr(v.as_arr().unwrap_or(&[]).iter().filter(|m| !is_fill(m)).cloned().collect()) } else { v.clone() }))
        .collect();
    let dropped: Vec<(String, Json)> = kept.iter().filter(|(k, v)| !(k == "markers" && v.as_arr().is_some_and(|a| a.is_empty()))).cloned().collect();
    vec![Json::Obj(kept), Json::Obj(dropped)]
}

/// The pinned cases a normal run checks: the n-sided dishes at n = 4 (all seven dish kinds, G0 and G1) and every other
/// pinned case. `FILL_STRICT_ALL=1` checks all 79 (n = 3 to 6); the trimmed list keeps the quick tier in seconds.
fn pinned(name: &str) -> bool {
    std::env::var("FILL_STRICT_ALL").is_ok() || !(name.contains("n=3") || name.contains("n=5") || name.contains("n=6") || ["prism3 ", "prism5 nSided G", "prism6 "].iter().any(|p| name.starts_with(p)))
}

/// Run the pinned cases `pick` selects: their bodies must be the base's, and their replies too unless the reply gained
/// the n-sided `fill` marker (the only change allowed). Returns (case, result, exec, feature) for further checks.
fn check_pins(pick: &dyn Fn(&str) -> bool) -> Vec<(String, RegenResult, Exec, &'static str)> {
    let cases = all_cases();
    let t_all = std::time::Instant::now();
    let (mut bad, mut out, mut slowest) = (vec![], vec![], (0.0f64, String::new()));
    for (name, want_reply, want_bodies) in PINS.iter().filter(|(n, _, _)| pinned(n) && pick(n)) {
        let (_, src, feat) = cases.iter().find(|(n, _, _)| n == name).unwrap_or_else(|| panic!("case {name}"));
        let (res, ex) = run(src);
        let (reply, bodies) = hashes(&res, &ex);
        if bodies != *want_bodies {
            bad.push(format!("{name}: bodies {bodies:016x}, base {want_bodies:016x}"));
        }
        let marker = fill_marker(&res, feat);
        if name.contains("nSided G1") && marker.is_some() {
            // the marker is the only change: without it the reply is the base's, byte for byte
            let stripped = without_fill_marker(&res.to_json(), feat);
            if reply == *want_reply || !stripped.iter().any(|j| fnv(round(j).to_string().as_bytes()) == *want_reply) {
                bad.push(format!("{name}: the reply without its fill marker is not the base's"));
            }
        } else if reply != *want_reply {
            bad.push(format!("{name}: reply {reply:016x}, base {want_reply:016x}"));
        }
        // the cost of the join check on this result
        if let Some(b) = fill_body(&ex, feat) {
            let level = if name.contains("G1") { 1 } else { 0 };
            let t = std::time::Instant::now();
            let j = ck_ops::surfacing::fill_check::measure(b, &|x: FaceId| b.face(x).name.feature == *feat, level, ck_ops::continuity::Settings::default().tol);
            let ms = t.elapsed().as_secs_f64() * 1e3;
            eprintln!("{name}: join check {ms:.1} ms, {} samples on {} edges", j.samples, j.edges.len());
            if ms > slowest.0 {
                slowest = (ms, name.to_string());
            }
        }
        out.push((name.to_string(), res, ex, *feat));
    }
    eprintln!("slowest join check: {:.1} ms ({}); {} pinned cases in {:.1} s", slowest.0, slowest.1, out.len(), t_all.elapsed().as_secs_f64());
    assert!(bad.is_empty(), "changed:\n{}", bad.join("\n"));
    out
}

/// The bug: a single-face fill asked for G1..G3 whose neighbours are not in its plane came back as the G0 patch with no
/// error. It is refused now, with what it reached and the pointer to the n-sided patch / matchSurface. Every shape at
/// G1; G2 and G3 on the closed prism lid and the open saddle chain as a separate sheet.
#[test]
fn single_face_above_g0_beside_faces_out_of_its_plane_is_refused() {
    let want = |n: &str| {
        !n.starts_with("holed plate")
            && (n.ends_with("single G1") || n.ends_with("loose G1") || ["prism4 single G2", "prism4 single G3", "saddle open single loose G2", "saddle open single loose G3"].contains(&n))
    };
    let mut seen = 0;
    for (name, src, feat) in all_cases().into_iter().filter(|(n, _, _)| want(n)) {
        seen += 1;
        let c = &name[name.len() - 2..];
        let (res, ex) = run(&src);
        assert_eq!(errors(&res), vec![(feat.to_string(), "fillContinuityNotReached".to_string())], "{name}");
        let detail = param(&res, "detail").and_then(|d| d.as_str().map(String::from)).unwrap_or_default();
        let hint = param(&res, "hint").and_then(|d| d.as_str().map(String::from)).unwrap_or_default();
        let reached = param(&res, "reached");
        eprintln!("{name}: {detail} | reached {reached:?}");
        assert_eq!(param(&res, "requested").as_ref().and_then(|x| x.as_str()), Some(c), "{name}");
        match reached.as_ref().and_then(|r| r.as_str()) {
            Some(r) => {
                assert!(level(r) < level(c), "{name}: reached {r}");
                assert!(detail.starts_with("a single face patch reaches only G"), "{name}: {detail}");
                assert!(hint.contains("nSided") && hint.contains("matchSurface"), "{name}: {hint}");
            }
            // the patch does not even touch its neighbours within the gap tolerance
            None => assert!(detail.contains("mm off the neighbouring faces"), "{name}: {detail}"),
        }
        assert!(param(&res, "measured").and_then(|m| m.get_f64("angle")).is_some(), "{name}: measured");
        assert!(param(&res, "at").is_some_and(|a| a.as_arr().is_some_and(|a| a.len() == 3)), "{name}: at");
        assert!(fill_body(&ex, feat).is_none(), "{name}: no patch faces after the refusal");
        assert!(ex.0.body.is_none(), "{name}: the open sheet did not become a solid");
    }
    assert_eq!(seen, 10);
}

/// Beside faces in its own plane the single-face patch does meet G1..G3: those fills come back exactly as before.
#[test]
fn single_face_between_coplanar_faces_meets_g1_to_g3() {
    for (name, src, feat) in all_cases().into_iter().filter(|(n, _, _)| n.starts_with("holed plate single") || n.starts_with("holed plate loose")) {
        let (res, ex) = run(&src);
        assert!(res.errors.is_empty(), "{name}: {:?}", errors(&res));
        let b = fill_body(&ex, feat).unwrap_or_else(|| panic!("{name}: the patch"));
        let (lowest, amax, _) = remeasure(b, feat, 0.01);
        assert!(lowest >= level(&name[name.len() - 2..]) as i32, "{name}: re-measured G{lowest}, angle {amax}");
        assert!(fill_marker(&res, feat).is_none(), "{name}: no marker when the request is met");
    }
}

/// The base results of the single-face fills that met their request are unchanged, byte for byte.
#[test]
fn pinned_single_face_replies_are_unchanged() {
    check_pins(&|n| !n.contains("nSided"));
}

/// The base results of the n-sided G0 fills are unchanged, byte for byte.
#[test]
fn pinned_n_sided_g0_replies_are_unchanged() {
    check_pins(&|n| n.contains("nSided") && !n.contains("nSided G1"));
}

/// An n-sided G1 patch keeps its base bodies; it is tangent at the middle of each ring edge and turns away towards a
/// ring corner where two neighbours meet at an angle, so it is returned with what it reached, and an independent
/// re-measure (the continuity analysis at 96 samples) agrees with the marker.
#[test]
fn pinned_n_sided_g1_bodies_are_unchanged_and_the_marker_holds() {
    for (name, res, ex, feat) in check_pins(&|n| n.contains("nSided G1")) {
        assert!(res.errors.is_empty(), "{name}: {:?}", errors(&res));
        let b = fill_body(&ex, feat).unwrap_or_else(|| panic!("{name}: the patch"));
        let (lowest, amax, mins) = remeasure(b, feat, 2e-4);
        assert!(lowest >= 0, "{name}: the patch touches its neighbours");
        assert!(mins.iter().all(|&m| m <= 0.1), "{name}: smallest angles {mins:?}");
        match fill_marker(&res, feat) {
            None => assert!(lowest >= 1, "{name}: no marker, so G1 must hold everywhere (re-measured G{lowest}, {amax} degrees)"),
            Some(m) => {
                let share = m.get_f64("tangentShare").unwrap();
                let angle = m.get("measured").and_then(|x| x.get_f64("angle")).unwrap();
                let corner = m.get_f64("cornerAngle").unwrap();
                eprintln!("{name}: tangentShare {share:.3}, angle {angle:.3}, cornerAngle {corner:.3} (re-measured {amax:.3})");
                assert_eq!(m.get_str("reached"), Some("G0"), "{name}");
                assert_eq!(m.get_str("continuity"), Some("G1"), "{name}");
                assert!(share > 0.0 && share < 1.0, "{name}: tangentShare {share}");
                assert!(angle > 0.1 && angle <= 180.0, "{name}: the marker's angle {angle}");
                assert!((0.0..=180.0).contains(&corner), "{name}: cornerAngle {corner}");
                // the marker's worst angles (denser samples, refined) are at least what the analysis samples find
                assert!(amax <= angle.max(corner) + 0.5, "{name}: re-measured {amax} above the marker's {angle} / {corner}");
            }
        }
    }
}

/// G2 / G3 on the n-sided patch stay the old refusal. The single-face G0 fill of a saddle ring (closed, or open and
/// closed by a chord) is a ruled spline that lies within 0.002 mm of its edges: it is returned as before. (Round one
/// of the check refused it for a 0.016 mm gap that was a projection stuck on the patch's domain edge.)
#[test]
fn other_requests() {
    for c in ["G2", "G3"] {
        let (res, _) = run(&prism_part(4, 4, &format!(r#""merge":true,"patch":"nSided","continuity":"{c}""#)));
        assert_eq!(errors(&res), vec![("F5".to_string(), "fillContinuity".to_string())]);
    }
    let tol = ck_ops::continuity::Settings::default().tol;
    for (drop, merge) in [(0, true), (1, true), (1, false)] {
        let (res, ex) = run(&dish(&outline(4, false), 0.0, true, drop, &format!(r#""merge":{merge},"continuity":"G0""#)));
        assert!(res.errors.is_empty(), "saddle drop {drop} merge {merge}: {:?}", errors(&res));
        let b = fill_body(&ex, "F6").expect("the patch");
        let j = ck_ops::surfacing::fill_check::measure_n(b, &|x: FaceId| b.face(x).name.feature == "F6", 0, tol, Some(480));
        eprintln!("saddle single G0 drop {drop} merge {merge}: gap at 480 samples {:.5}", j.gap);
        assert_eq!(j.reached, Some(0), "saddle drop {drop} merge {merge}: gap {}", j.gap);
    }
}

/// On the six-sided saddle ring over a drafted prism the patch's normal at one ring corner is degenerate and reads 180
/// degrees there; the marker reports that as `cornerAngle` and keeps `measured.angle` for the join away from the corners,
/// where the patch does not face the other way. The bodies and the rest of the reply are the base's (pinned).
#[test]
fn a_degenerate_ring_corner_is_reported_apart() {
    let cases = all_cases();
    let (name, src, feat) = cases.iter().find(|(n, _, _)| n == "saddle on drafted prism n=6 nSided G1").expect("the case");
    let (res, ex) = run(src);
    assert!(res.errors.is_empty(), "{name}: {:?}", errors(&res));
    let (_, want_reply, want_bodies) = PINS.iter().find(|(n, _, _)| n == name).expect("pinned");
    let (_, bodies) = hashes(&res, &ex);
    assert_eq!(bodies, *want_bodies, "{name}: bodies");
    assert!(without_fill_marker(&res.to_json(), feat).iter().any(|j| fnv(round(j).to_string().as_bytes()) == *want_reply), "{name}: the rest of the reply");
    let m = fill_marker(&res, feat).expect("the marker");
    let angle = m.get("measured").and_then(|x| x.get_f64("angle")).unwrap();
    let corner = m.get_f64("cornerAngle").unwrap();
    eprintln!("{name}: measured.angle {angle:.3}, cornerAngle {corner:.3}, marker {}", ck_json::to_string(&m));
    assert!(corner > 170.0, "{name}: the degenerate corner reads {corner}");
    assert!(angle < 120.0, "{name}: along the join the patch does not face the other way ({angle})");
    assert!(angle > 0.1, "{name}: but it is not tangent everywhere ({angle})");
}

// ------------------------------------------------------------------ the join check itself

/// Two faces sharing one straight edge (0,0,0)-(48,0,0): `OLD` the plane z = 0 on y > 0, `PX` the patch on y < 0.
fn two(patch: ck_geom::surface::Surface) -> Body {
    use ck_geom::curve::Curve;
    use ck_topo::body::{FaceName, Role};
    let mut b = Body::new();
    let lump = b.add_lump();
    let shell = b.add_shell(lump);
    let nm = |f: &str| FaceName { feature: f.into(), role: Role::Other("X".into()), region: None, suffix: String::new() };
    let fa = b.add_face(shell, ck_geom::surface::Surface::plane(ck_core::linalg::Vec3::ZERO, ck_core::linalg::Vec3::Z), true, nm("OLD"));
    let fb = b.add_face(shell, patch, true, nm("PX"));
    let (p0, p1) = (ck_core::linalg::Vec3::ZERO, ck_core::linalg::Vec3::new(48.0, 0.0, 0.0));
    let (v0, v1) = (b.add_vertex(p0), b.add_vertex(p1));
    let e = b.add_edge(Curve::line_through(p0, p1), 0.0, 48.0, v0, v1);
    let la = b.add_loop(fa);
    b.add_coedge(la, e, false, None);
    let lb = b.add_loop(fb);
    b.add_coedge(lb, e, true, None);
    b
}

/// A cubic patch on y in [-5, 0] equal to z = 0 except a narrow bump over x in [lo, hi]: `kink` tilts it there (z = y f,
/// so it still meets the edge) else it lifts off it (z = -f, a gap). With 48 samples (one per mm) a bump inside
/// (10.2, 10.8) falls between two samples.
fn bump_patch(s: f64, kink: bool, lo: f64, hi: f64) -> ck_geom::surface::Surface {
    use ck_geom::nurbs::bsurf::BSplineSurface;
    let m = 0.5 * (lo + hi);
    let q = 0.25 * (hi - lo);
    let ku = vec![0., 0., 0., 0., lo, m - q, m, m + q, hi, 48., 48., 48., 48.];
    let nu = ku.len() - 4;
    let grev = |i: usize| (ku[i + 1] + ku[i + 2] + ku[i + 3]) / 3.0;
    let mut ctrl = vec![];
    for i in 0..nu {
        for &y in &[-5.0f64, 0.0] {
            let f = if i == 4 { s } else { 0.0 };
            ctrl.push(ck_core::linalg::Vec3::new(grev(i), y, if kink { y * f } else { -f }));
        }
    }
    ck_geom::surface::Surface::BSpline(Box::new(BSplineSurface::new(3, 1, ku.clone(), vec![-5., -5., 0., 0.], nu, 2, ctrl, None).unwrap()))
}

/// A kink or a gap narrower than the old sample spacing, placed between two of the old samples, is found now (it was
/// reported as G2 met); the same defect across a sample, and a clean patch, as before.
#[test]
fn a_defect_between_samples_is_found() {
    use ck_ops::surfacing::fill_check::{sample_count, within};
    // a value equal to its tolerance up to rounding meets it; a quarter millimetre between samples, 48 to 400 per edge
    assert!(within(0.010000000000000009, 0.01) && within(0.1, 0.1) && !within(0.1001, 0.1) && !within(f64::NAN, 0.1));
    assert_eq!((sample_count(1.0), sample_count(48.0), sample_count(1e6)), (48, 192, 400));
    let tol = ck_ops::continuity::Settings::default().tol;
    let judge = |p| {
        let b = two(p);
        ck_ops::surfacing::fill_check::measure(&b, &|f: FaceId| b.face(f).name.feature == "PX", 2, tol)
    };
    for (label, kink, s, lo, hi, want) in [
        ("kink between samples 10.2..10.8", true, 0.3, 10.2, 10.8, Some(0)),
        ("kink across sample 10", true, 0.3, 9.7, 10.3, Some(0)),
        ("gap between samples 10.2..10.8", false, 0.5, 10.2, 10.8, None),
        ("gap across sample 10", false, 0.5, 9.7, 10.3, None),
        ("kink at the start 0.05..0.95", true, 0.3, 0.05, 0.95, Some(0)),
        ("no bump", true, 0.0, 10.2, 10.8, Some(2)),
    ] {
        let j = judge(bump_patch(s, kink, lo, hi));
        eprintln!("{label}: reached {:?} gap {:.4} angle {:.3} at {:?}", j.reached, j.gap, j.angle, j.at);
        assert_eq!(j.reached, want, "{label}");
    }
    // the old 49 samples miss the kink between samples: the analysis alone reports no angle there
    let b = two(bump_patch(0.3, true, 10.2, 10.8));
    let e = b.edge_ids().next().unwrap();
    let old = ck_ops::continuity::judge_edge(&b, e, &ck_ops::continuity::Settings { required: 2, ..Default::default() });
    assert!(old.samples.iter().all(|s| s.angle < 0.1), "49 uniform samples do not see it");
}

/// A fill picked on edges that already bound two faces (the top edges of a closed box) is refused, and the detail
/// says why (it used to say the edges had no neighbouring face).
#[test]
fn edges_that_already_bound_two_faces_are_refused_with_the_reason() {
    let sk = r#"{"type":"sketch","id":"S1","plane":{"kind":"std","id":"front"},"points":[{"id":"a","x":-20,"y":-20},{"id":"b","x":20,"y":-20},{"id":"c","x":20,"y":20},{"id":"d","x":-20,"y":20}],"entities":[{"type":"line","id":"e1","p1":"a","p2":"b"},{"type":"line","id":"e2","p1":"b","p2":"c"},{"type":"line","id":"e3","p1":"c","p2":"d"},{"type":"line","id":"e4","p1":"d","p2":"a"}],"constraints":[]}"#;
    let base = format!(r#"{sk},{{"type":"extrude","id":"F2","op":"add","sketch":"S1","end":"blind","depth":10}}"#);
    let (res, ex) = run(&format!(r#"{{"format":"ck-part","version":1,"name":"t","features":[{base}]}}"#));
    assert!(res.errors.is_empty());
    let b = ex.0.body.as_ref().expect("the box");
    let mut picks = vec![];
    for e in b.edge_ids() {
        let ed = b.edge(e);
        let m = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
        let cs = b.edge_coedges(e);
        if m.z > 5.0 && cs.len() == 2 && b.vertex(ed.v0).p.z > 5.0 && b.vertex(ed.v1).p.z > 5.0 {
            picks.push(format!(r#"{{"faces":["{}"],"at":[{},{},{}]}}"#, b.face_id_str(b.coedge_face(cs[0])), m.x, m.y, m.z));
        }
    }
    assert_eq!(picks.len(), 4);
    for merge in [true, false] {
        let src = format!(r#"{{"format":"ck-part","version":1,"name":"t","features":[{base},{{"type":"fill","id":"F3","edges":[{}],"merge":{merge},"continuity":"G0"}}]}}"#, picks.join(","));
        let (res, _) = run(&src);
        assert_eq!(errors(&res), vec![("F3".to_string(), "fillContinuityNotReached".to_string())], "merge {merge}");
        let detail = param(&res, "detail").and_then(|d| d.as_str().map(String::from)).unwrap_or_default();
        assert!(detail.contains("already bound two faces"), "merge {merge}: {detail}");
        // the registry's cause, as the wire carries it
        let wire = res.to_json();
        let cause = wire
            .get_arr("errors")
            .and_then(|a| a.first())
            .and_then(|e| e.as_arr())
            .and_then(|e| e.get(1))
            .and_then(|o| o.get("params"))
            .and_then(|p| p.get_str("cause"))
            .unwrap_or_default()
            .to_string();
        assert!(cause.contains("a face on each side"), "merge {merge}: cause {cause}");
    }
}

/// A rectangular hole in a cylinder (a z-axis cylinder r 10, a tunnel cut along x, its walls deleted), filled by the
/// single-face G0 patch: a non-planar ruled spline. The global closest-point search on that patch can fall to a corner
/// of its domain and report gaps of 0.2 to 0.6 mm that are not there (the analysis alone at 480 samples does); the
/// polished and seeded feet of the join check find 0.0005 and 0.002 mm, so the fill is accepted, also at 480 samples.
#[test]
fn a_cylinder_hole_single_g0_fill_has_no_false_gap_at_480_samples() {
    for (w, h) in [(3.0, 3.0), (4.0, 6.0)] {
        let rect = format!(
            r#"{{"type":"sketch","id":"S3","plane":{{"kind":"std","id":"right"}},"points":[{{"id":"a","x":{x0},"y":{y0}}},{{"id":"b","x":{x1},"y":{y0}}},{{"id":"c","x":{x1},"y":{y1}}},{{"id":"d","x":{x0},"y":{y1}}}],"entities":[{{"type":"line","id":"e1","p1":"a","p2":"b"}},{{"type":"line","id":"e2","p1":"b","p2":"c"}},{{"type":"line","id":"e3","p1":"c","p2":"d"}},{{"type":"line","id":"e4","p1":"d","p2":"a"}}],"constraints":[]}}"#,
            x0 = -15.0 - w,
            x1 = -15.0 + w,
            y0 = -h,
            y1 = h
        );
        let feats = [
            r#"{"type":"sketch","id":"S1","plane":{"kind":"std","id":"front"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"c1","c":"c","r":10}],"constraints":[]}"#.to_string(),
            r#"{"type":"extrude","id":"F2","op":"add","sketch":"S1","end":"blind","depth":30}"#.to_string(),
            rect,
            r#"{"type":"extrude","id":"F4","op":"cut","sketch":"S3","end":"throughBoth","depth":0}"#.to_string(),
            r#"{"type":"deleteFace","id":"F5","faces":["F4.S.e1","F4.S.e2","F4.S.e3","F4.S.e4"]}"#.to_string(),
        ]
        .join(",");
        let (res, ex) = run(&format!(r#"{{"format":"ck-part","version":1,"name":"t","features":[{feats}]}}"#));
        assert!(res.errors.is_empty(), "{w}x{h}: {:?}", errors(&res));
        let (_, sheet) = ex.0.surfs.iter().find(|(id, _)| id == "F5").expect("the holed cylinder sheet");
        let mut picks = vec![];
        for e in sheet.edge_ids() {
            let cs = sheet.edge_coedges(e);
            let ed = sheet.edge(e);
            let m = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
            if cs.len() == 1 && m.x > 0.0 && m.z > 1.0 && m.z < 29.0 {
                picks.push(format!(r#"{{"faces":["{}"],"at":[{},{},{}]}}"#, sheet.face_id_str(sheet.coedge_face(cs[0])), m.x, m.y, m.z));
            }
        }
        assert!(picks.len() >= 4, "{w}x{h}: ring of {}", picks.len());
        let src = format!(r#"{{"format":"ck-part","version":1,"name":"t","features":[{feats},{{"type":"fill","id":"FX","edges":[{}],"merge":true,"continuity":"G0"}}]}}"#, picks.join(","));
        let (res, ex) = run(&src);
        assert!(res.errors.is_empty(), "{w}x{h}: {:?}", res.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
        let b = fill_body(&ex, "FX").expect("the patch");
        let tol = ck_ops::continuity::Settings::default().tol;
        let j = ck_ops::surfacing::fill_check::measure_n(b, &|x: FaceId| b.face(x).name.feature == "FX", 0, tol, Some(480));
        let old: f64 = b
            .edge_ids()
            .filter(|&e| b.edge_faces(e).iter().any(|&f| b.face(f).name.feature == "FX") && b.edge_faces(e).len() == 2)
            .map(|e| ck_ops::continuity::judge_edge(b, e, &ck_ops::continuity::Settings { n: 480, required: 0, ..Default::default() }).samples.iter().fold(0.0f64, |a, s| a.max(s.gap)))
            .fold(0.0, f64::max);
        eprintln!("cylinder hole {w}x{h}: join check at 480 samples gap {:.5} reached {:?}; the analysis alone at 480: gap {old:.5}", j.gap, j.reached);
        assert_eq!(j.reached, Some(0), "{w}x{h}: gap {}", j.gap);
        assert!(j.gap < 0.01, "{w}x{h}: gap {}", j.gap);
    }
}

/// There is one patch fit: a `fairing` or `guideStrength` that the patch does not follow is said, and the bodies are the
/// default's. A planar boundary is the plane for every mode, so nothing is said there.
#[test]
fn a_fairing_that_is_not_built_is_named() {
    let ignored = |r: &RegenResult| r.warnings.iter().filter(|w| w.error.code == "fillFairingIgnored").count();
    let saddle = |extra: &str| run(&dish(&outline(4, false), 0.0, true, 0, &format!(r#""continuity":"G0","patch":"nSided"{extra}"#)));
    let (base, base_ex) = saddle("");
    assert!(base.errors.is_empty() && ignored(&base) == 0);
    for extra in [r#","fairing":"plate""#, r#","fairing":"curvature""#, r#","fairing":"variation""#, r#","guideStrength":0.9"#] {
        let (res, ex) = saddle(extra);
        assert!(res.errors.is_empty(), "{extra}");
        assert_eq!(ignored(&res), 1, "{extra}");
        assert_eq!(hashes(&res, &ex).1, hashes(&base, &base_ex).1, "{extra}");
    }
    for extra in [r#","fairing":"meowNURBS""#, r#","guideStrength":0.5"#] {
        assert_eq!(ignored(&saddle(extra).0), 0, "{extra}");
    }
    // a planar ring: every mode is the same plane
    let (res, _) = run(&holed_plate(r#""continuity":"G0","fairing":"plate","guideStrength":0.9"#));
    assert!(res.errors.is_empty());
    assert_eq!(ignored(&res), 0);
}

/// A `continuity` or `fairing` the fill does not know used to build the default patch without a word (a fill asked for
/// `G4` came back at `G0`); a `guideStrength` written as an expression counted as the default, also a broken one.
#[test]
fn options_the_fill_does_not_know_are_refused() {
    let fill = |extra: &str| run(&prism_part(4, 4, &format!(r#""merge":true{extra}"#)));
    for (field, extra) in [
        ("continuity", r#","continuity":"G4""#),
        ("continuity", r#","continuity":"g1""#),
        ("continuity", r#","continuity":2"#),
        ("continuity", r#","continuity":"G4","patch":"nSided""#),
        ("fairing", r#","fairing":"smooth""#),
        ("fairing", r#","fairing":true"#),
    ] {
        let (res, ex) = fill(extra);
        assert_eq!(errors(&res), vec![("F5".to_string(), "invalidValue".to_string())], "{extra}");
        assert_eq!(param(&res, "field"), Some(Json::Str(field.into())), "{extra}");
        assert!(param(&res, "hint").is_some_and(|h| h.as_str().is_some_and(|h| h.starts_with("use one of "))), "{extra}");
        assert!(ex.0.body.is_none(), "{extra}: nothing is built");
    }
    let (res, _) = fill(r#","guideStrength":"=strong""#);
    assert_eq!(errors(&res), vec![("F5".to_string(), "badExpression".to_string())]);
    // unset, null and every known value build as before: the dish closed to a solid
    for extra in ["", r#","continuity":null,"fairing":null"#, r#","continuity":"G0","fairing":"plate","guideStrength":"=1/2""#, r#","fairing":"variation""#] {
        let (res, ex) = fill(extra);
        assert_eq!(errors(&res), vec![], "{extra}");
        let v = ck_topo::mass::mass_props(ex.0.body.as_ref().expect("the dish is closed")).volume;
        assert!((v - 2.0 * R * R * H).abs() < 1e-6 * v, "{extra}: {v}");
    }
}
