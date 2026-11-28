//! Imports every `*.brp` under the directory in `CK_BREP_DIR` (recursively; a no-op without it) through `importBrep` and
//! prints one JSON line per file: how many parts came in as solids / surfaces / refused, the volume, the face count and the
//! reasons. For looking at shapes that are not in the repository (files from bug reports and the like): nothing is copied,
//! only read. `CK_BREP_SKIP` is a comma list of path fragments to leave out; `CK_BREP_OUT` a file to write the lines to.
use ck_json::Json;
use std::path::{Path, PathBuf};

fn call(msg: &str) -> Json {
    ck_wasm::engine::install();
    let body = format!(r#"{{"id":1,"msg":{msg}}}"#);
    let r = ck_server::handle(body.as_bytes());
    let jl = u32::from_le_bytes([r[0], r[1], r[2], r[3]]) as usize;
    ck_json::parse(std::str::from_utf8(&r[4..4 + jl]).unwrap()).unwrap()
}

fn walk(d: &Path, out: &mut Vec<PathBuf>) {
    let Ok(rd) = std::fs::read_dir(d) else { return };
    for e in rd.filter_map(|e| e.ok()) {
        let p = e.path();
        if p.is_dir() {
            walk(&p, out);
        } else if p.extension().map_or(false, |x| x == "brp") {
            out.push(p);
        }
    }
}

#[test]
fn import_every_brp_under_a_directory() {
    let Ok(dir) = std::env::var("CK_BREP_DIR") else {
        eprintln!("import_brep_dir: CK_BREP_DIR is not set; nothing to do");
        return;
    };
    let skip: Vec<String> = std::env::var("CK_BREP_SKIP").unwrap_or_default().split(',').filter(|s| !s.is_empty()).map(String::from).collect();
    let mut files = vec![];
    walk(Path::new(&dir), &mut files);
    files.sort();
    let mut lines = vec![];
    let (mut valid, mut invalid, mut empty) = (0, 0, 0);
    for f in files {
        let rel = f.strip_prefix(&dir).unwrap_or(&f).to_string_lossy().to_string();
        if skip.iter().any(|s| rel.contains(s.as_str())) {
            continue;
        }
        let text = std::fs::read_to_string(&f).unwrap_or_default();
        if text.trim().is_empty() {
            empty += 1;
            continue;
        }
        let msg = ck_json::to_string(&Json::Obj(vec![("type".into(), Json::Str("importBrep".into())), ("tag".into(), Json::Str("dir".into())), ("data".into(), Json::Str(text))]));
        let t0 = std::time::Instant::now();
        let res = call(&msg).get("result").cloned().unwrap_or(Json::Null);
        let ms = t0.elapsed().as_millis();
        let errors = res.get_arr("errors").map_or(0, |e| e.len());
        let imp = res.get("import");
        let parts = imp.and_then(|i| i.get_arr("parts")).unwrap_or(&[]);
        let n = |o: &str| parts.iter().filter(|p| p.get_str("outcome") == Some(o)).count();
        let (solids, surfaces, refused) = (n("solid"), n("surface"), n("refused"));
        let vol = if solids > 0 { call(r#"{"type":"massProps","tag":"dir"}"#).get("result").and_then(|m| m.get_f64("volume")) } else { None };
        let reasons: Vec<String> = parts.iter().flat_map(|p| p.get_arr("reasons").unwrap_or(&[]).iter().take(2).map(|r| format!("{}: {}", r.get_str("code").unwrap_or("?"), r.get_str("message").unwrap_or("")).chars().take(140).collect::<String>()).collect::<Vec<_>>()).collect();
        let err_txt: Vec<String> = res.get_arr("errors").unwrap_or(&[]).iter().take(2).map(|e| ck_json::to_string(e).chars().take(200).collect()).collect();
        let ok = errors == 0 && solids > 0 && surfaces == 0 && refused == 0;
        if ok {
            valid += 1;
        } else {
            invalid += 1;
        }
        let faces = imp.and_then(|i| i.get_f64("faces")).unwrap_or(0.0);
        let line = ck_json::to_string(&Json::Obj(vec![
            ("file".into(), Json::Str(rel)),
            ("valid".into(), Json::Bool(ok)),
            ("solids".into(), Json::Num(solids as f64)),
            ("surfaces".into(), Json::Num(surfaces as f64)),
            ("refused".into(), Json::Num(refused as f64)),
            ("volume".into(), vol.map_or(Json::Null, Json::Num)),
            ("faces".into(), Json::Num(faces)),
            ("ms".into(), Json::Num(ms as f64)),
            ("errors".into(), Json::Arr(err_txt.into_iter().map(Json::Str).collect())),
            ("reasons".into(), Json::Arr(reasons.into_iter().map(Json::Str).collect())),
        ]));
        eprintln!("{line}");
        lines.push(line);
    }
    eprintln!("import_brep_dir: {valid} valid solids, {invalid} not, {empty} empty files");
    if let Ok(out) = std::env::var("CK_BREP_OUT") {
        std::fs::write(out, lines.join("\n") + "\n").unwrap();
    }
}
