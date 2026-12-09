//! Metal sheet results stay the same: a fixed set of metal sheet parts (every stage: flanges, chains, hems, folds, contour
//! flange, panel tree, reliefs, cuts, corners, unfold / refold, bend table, mirror) is regenerated and its whole regen reply, the
//! faces of its body and the DXF and bend table of every flat pattern are compared with `tests/data/sheet_metal_bytes.txt`.
//! Numbers are rounded to 10 significant digits before hashing (a last-bit difference between maths libraries is not a change).
//! `SHEET_BYTES_UPDATE=<path>` writes the file instead (to that path) and passes.
use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;

struct Exec(Brep);
impl FeatureExec for Exec {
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

fn round(j: &Json) -> Json {
    match j {
        Json::Num(n) => Json::Num(if *n == 0.0 || !n.is_finite() { *n } else { format!("{n:.9e}").parse().unwrap_or(*n) }),
        Json::Arr(a) => Json::Arr(a.iter().map(round).collect()),
        Json::Obj(o) => Json::Obj(o.iter().map(|(k, v)| (k.clone(), round(v))).collect()),
        other => other.clone(),
    }
}

fn fnv(s: &str) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    for b in s.bytes() {
        h ^= b as u64;
        h = h.wrapping_mul(0x100000001b3);
    }
    h
}

/// Numbers in a text (DXF, CSV) rounded like `round`.
fn round_text(s: &str) -> String {
    s.split(|c: char| c == '\n' || c == ',')
        .map(|w| {
            let t = w.trim();
            match t.parse::<f64>() {
                Ok(v) if t.contains('.') && v.is_finite() && v != 0.0 => format!("{v:.9e}"),
                _ => t.to_string(),
            }
        })
        .collect::<Vec<_>>()
        .join("|")
}

fn polygon(id: &str, pts: &[(f64, f64)]) -> String {
    let p: Vec<String> = pts.iter().enumerate().map(|(i, q)| format!(r#"{{"id":"p{}","x":{},"y":{}}}"#, i + 1, q.0, q.1)).collect();
    let n = pts.len();
    let e: Vec<String> = (0..n).map(|i| format!(r#"{{"type":"line","id":"e{}","p1":"p{}","p2":"p{}"}}"#, i + 1, i + 1, (i + 1) % n + 1)).collect();
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, p.join(","), e.join(","))
}

fn chain(id: &str, pts: &[(f64, f64)]) -> String {
    let p: Vec<String> = pts.iter().enumerate().map(|(i, q)| format!(r#"{{"id":"p{}","x":{},"y":{}}}"#, i + 1, q.0, q.1)).collect();
    let e: Vec<String> = (0..pts.len() - 1).map(|i| format!(r#"{{"type":"line","id":"e{}","p1":"p{}","p2":"p{}"}}"#, i + 1, i + 1, i + 2)).collect();
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, p.join(","), e.join(","))
}

fn rule(extra: &str) -> String {
    format!(r#"{{"type":"sheetRules","id":"R1","name":"R","thickness":2,"kFactor":0.44,"bendRadius":2{extra}}}"#)
}

const BASE: &str = r#"{"type":"baseFlange","id":"B1","sketch":"S1"}"#;

fn rect() -> String {
    polygon("S1", &[(0.0, 0.0), (100.0, 0.0), (100.0, 60.0), (0.0, 60.0)])
}

fn plate(extra: &str, fs: &[&str]) -> Vec<String> {
    let mut v = vec![rule(extra), rect(), BASE.to_string()];
    v.extend(fs.iter().map(|s| s.to_string()));
    v
}

fn fold_at_x(id: &str, sk: &str, x: f64, fields: &str) -> Vec<String> {
    vec![chain(sk, &[(x, -10.0), (x, 70.0)]), format!(r#"{{"type":"fold","id":"{id}","line":{{"sketch":"{sk}","curve":"e1"}}{fields}}}"#)]
}

fn cases() -> Vec<(&'static str, Vec<String>)> {
    let mut v: Vec<(&'static str, Vec<String>)> = vec![];
    v.push(("two_flanges", plate("", &[r#"{"type":"edgeFlange","id":"E1","edges":[{"edge":0},{"edge":2}],"height":20}"#])));
    v.push(("four_flanges", plate("", &[r#"{"type":"edgeFlange","id":"E1","edges":[{"edge":0},{"edge":1},{"edge":2},{"edge":3}],"height":15}"#])));
    v.push(("flange_45_inner_middle", plate("", &[r#"{"type":"edgeFlange","id":"E1","edges":[{"edge":0}],"height":20,"angle":45,"heightFrom":"inner","position":"middle"}"#])));
    v.push(("chain", plate("", &[r#"{"type":"edgeFlange","id":"E1","edges":[{"edge":0}],"height":20,"then":[{"angle":90,"height":10},{"angle":45,"height":8,"flip":true}]}"#])));
    v.push(("hem", plate("", &[r#"{"type":"hem","id":"H1","edges":[{"edge":0}],"length":10}"#])));
    v.push(("fold_legacy", [plate("", &[]), fold_at_x("F1", "S2", 40.0, r#","angle":60"#)].concat()));
    v.push(("two_folds", [plate("", &[]), fold_at_x("F1", "S2", 20.0, r#","angle":45"#), fold_at_x("F2", "S3", 70.0, r#","angle":60,"position":"mould""#)].concat()));
    v.push(("fold_then_flange_tree", [plate("", &[]), fold_at_x("F1", "S2", 40.0, r#","angle":90"#), vec![r#"{"type":"edgeFlange","id":"E1","edges":["P0.side.e1"],"height":12}"#.to_string()]].concat()));
    v.push(("flange_then_fold_tree", [plate("", &[r#"{"type":"edgeFlange","id":"E1","edges":[{"edge":0}],"height":15}"#]), fold_at_x("F1", "S2", 50.0, r#","angle":90,"position":"start""#)].concat()));
    let l = polygon("S1", &[(0.0, 0.0), (100.0, 0.0), (100.0, 30.0), (40.0, 30.0), (40.0, 80.0), (0.0, 80.0)]);
    v.push(("concave_fold", vec![rule(""), l.clone(), BASE.to_string(), chain("S2", &[(-10.0, 15.0), (110.0, 15.0)]), r#"{"type":"fold","id":"F1","line":{"sketch":"S2","curve":"e1"},"angle":90,"fixed":"P0.side.e6"}"#.to_string()]));
    v.push(("concave_flanges", vec![rule(""), l, BASE.to_string(), r#"{"type":"edgeFlange","id":"E1","edges":[{"edge":0},{"edge":4}],"height":10}"#.to_string()]));
    v.push(("contour_l", vec![rule(""), chain("S1", &[(0.0, 0.0), (0.0, 20.0), (30.0, 20.0)]), r#"{"type":"contourFlange","id":"C1","sketch":"S1","distance":40}"#.to_string()]));
    v.push(("contour_z_flanged", vec![rule(""), chain("S1", &[(0.0, 0.0), (0.0, 20.0), (30.0, 20.0), (30.0, 40.0)]), r#"{"type":"contourFlange","id":"C1","sketch":"S1","distance":40}"#.to_string(), r#"{"type":"edgeFlange","id":"E1","edges":["P1.side.start"],"height":10}"#.to_string()]));
    for shape in ["round", "rectangular", "tear"] {
        let name: &'static str = match shape {
            "round" => "relief_round",
            "rectangular" => "relief_rect",
            _ => "relief_tear",
        };
        v.push((name, plate(&format!(r#","cornerReliefShape":"{shape}""#), &[r#"{"type":"edgeFlange","id":"E1","edges":[{"edge":0},{"edge":1}],"height":15}"#])));
    }
    v.push(("cut_across_bend", [plate("", &[r#"{"type":"edgeFlange","id":"E1","edges":[{"edge":0}],"height":20}"#]), vec![polygon("S2", &[(40.0, -8.0), (60.0, -8.0), (60.0, 10.0), (40.0, 10.0)]), r#"{"type":"sheetCut","id":"X1","sketch":"S2"}"#.to_string()]].concat()));
    v.push(("corner_round", plate("", &[r#"{"type":"sheetCorner","id":"K1","corners":[{"panel":0,"vertex":0},{"panel":0,"vertex":2}],"mode":"round","radius":5}"#])));
    v.push(("corner_chamfer", plate("", &[r#"{"type":"sheetCorner","id":"K1","corners":[{"panel":0,"vertex":1}],"mode":"chamfer","distance":4}"#])));
    v.push(("unfold", plate("", &[r#"{"type":"edgeFlange","id":"E1","edges":[{"edge":0},{"edge":2}],"height":20}"#, r#"{"type":"unfold","id":"U1"}"#])));
    v.push(("refold", plate("", &[r#"{"type":"edgeFlange","id":"E1","edges":[{"edge":0},{"edge":2}],"height":20}"#, r#"{"type":"unfold","id":"U1"}"#, r#"{"type":"refold","id":"U2"}"#])));
    v.push(("bend_table", plate(r#","bendTable":[{"radiusRatio":0.5,"k":0.30},{"radiusRatio":2,"k":0.50}]"#, &[r#"{"type":"edgeFlange","id":"E1","edges":[{"edge":0}],"height":20,"then":[{"angle":45,"height":10}]}"#])));
    v.push(("partial_relief", plate("", &[r#"{"type":"edgeFlange","id":"E1","edges":[{"edge":0,"start":20,"length":40}],"height":20,"relief":"rectangular"}"#])));
    v.push(("mirror_replace", plate("", &[r#"{"type":"edgeFlange","id":"E1","edges":[{"edge":3}],"height":15}"#, r#"{"type":"mirror","id":"M1","body":true,"plane":{"kind":"std","id":"right"},"replace":true}"#])));
    v.push(("rules_only", vec![rule(r#","reliefWidth":3,"hemGap":0.5,"cornerReliefShape":"round","active":true"#)]));
    v.push(("refusals", plate("", &[r#"{"type":"edgeFlange","id":"E1","edges":[{"edge":0}],"height":2}"#, r#"{"type":"hem","id":"H1","edges":[{"edge":0}],"length":1}"#, r#"{"type":"fold","id":"F9","points":[[0,0,0],[0,0,0]]}"#])));
    v
}

fn summary(features: &[String]) -> String {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let wire = round(&r.to_json());
    let mut out = format!("regen={:016x}", fnv(&wire.to_string()));
    match ex.0.body.as_ref() {
        Some(b) => {
            let faces: Vec<_> = b.face_ids().collect();
            let vol = ck_topo::mass::signed_volume(b, &faces);
            out += &format!(" faces={} vol={vol:.9e} facesjson={:016x}", b.num_faces(), fnv(&round(&b.faces_json()).to_string()));
        }
        None => out += " body=none",
    }
    for e in wire.get_arr("sheetMetal").map(|a| a.to_vec()).unwrap_or_default() {
        if e.get("flatPattern").is_none() {
            continue;
        }
        let id = e.get_str("id").unwrap_or("?").to_string();
        let msg = Json::Obj(vec![("type".into(), Json::Str("sheetDxf".into())), ("flatPattern".into(), e.get("flatPattern").unwrap().clone()), ("bendNotes".into(), Json::Bool(true)), ("tangentLines".into(), Json::Bool(true))]);
        let dxf = ck_model::features::sheet_export::dxf_reply(&msg).map(|j| round_text(j.get_str("dxf").unwrap_or(""))).unwrap_or_else(|e| e);
        let bt = Json::Obj(vec![("type".into(), Json::Str("sheetBendTable".into())), ("flatPattern".into(), e.get("flatPattern").unwrap().clone()), ("format".into(), Json::Str("csv".into()))]);
        let csv = ck_model::features::sheet_export::bend_table_reply(&bt).map(|j| round_text(j.get_str("text").unwrap_or(""))).unwrap_or_else(|e| e);
        out += &format!(" {id}.dxf={:016x} {id}.csv={:016x}", fnv(&dxf), fnv(&csv));
    }
    out
}

#[test]
fn metal_sheet_results_are_unchanged() {
    let lines: Vec<String> = cases().into_iter().map(|(name, fs)| format!("{name} {}", summary(&fs))).collect();
    if let Ok(path) = std::env::var("SHEET_BYTES_UPDATE") {
        std::fs::write(&path, lines.join("\n") + "\n").unwrap();
        return;
    }
    let want = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/sheet_metal_bytes.txt")).expect("golden file");
    let want: Vec<&str> = want.lines().collect();
    let mut bad = vec![];
    for (k, l) in lines.iter().enumerate() {
        if want.get(k) != Some(&l.as_str()) {
            bad.push(format!("now:  {l}\nwas:  {}", want.get(k).unwrap_or(&"(none)")));
        }
    }
    assert_eq!(lines.len(), want.len(), "case count");
    assert!(bad.is_empty(), "metal sheet results changed:\n{}", bad.join("\n"));
}
