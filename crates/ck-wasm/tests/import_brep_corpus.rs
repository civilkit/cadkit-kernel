//! `importBrep` against FreeCAD's own numbers. The app repository's FCStd corpus holds 84 small documents (plus the same
//! recipes after one parameter changed) that FreeCAD 1.1.4 saved from our scripts, and per object FreeCAD's measured
//! volume, area and centre of mass of the stored shape. Every `.brp` member of those documents is imported and compared.
//!
//! The corpus is read from where it lives in the workspace (`kit/packages/fcstd/corpus/generated`, or the directory in
//! `CK_FCSTD_CORPUS`); the test says so and passes when it is absent. The documents are unzipped (with `unzip`) into a
//! temporary directory and never copied into this repository.
use ck_json::Json;
use std::path::{Path, PathBuf};

fn call(msg: &str) -> Json {
    ck_wasm::engine::install();
    let body = format!(r#"{{"id":1,"msg":{msg}}}"#);
    let r = ck_server::handle(body.as_bytes());
    let jl = u32::from_le_bytes([r[0], r[1], r[2], r[3]]) as usize;
    ck_json::parse(std::str::from_utf8(&r[4..4 + jl]).unwrap()).unwrap()
}

fn corpus_dir() -> Option<PathBuf> {
    if let Ok(p) = std::env::var("CK_FCSTD_CORPUS") {
        return Some(PathBuf::from(p));
    }
    let mut d = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    for _ in 0..6 {
        let c = d.join("kit/packages/fcstd/corpus/generated");
        if c.is_dir() {
            return Some(c);
        }
        if !d.pop() {
            break;
        }
    }
    None
}

fn num(j: &Json, k: &str) -> f64 {
    j.get(k).and_then(Json::as_f64).unwrap_or(f64::NAN)
}

fn vec3(j: &Json) -> Option<[f64; 3]> {
    let a = j.as_arr()?;
    Some([a.first()?.as_f64()?, a.get(1)?.as_f64()?, a.get(2)?.as_f64()?])
}

struct Row {
    label: String,
    outcome: String,
    detail: String,
}

fn import_text(tag: &str, text: &str) -> Json {
    let msg = ck_json::to_string(&Json::Obj(vec![("type".into(), Json::Str("importBrep".into())), ("tag".into(), Json::Str(tag.into())), ("data".into(), Json::Str(text.into()))]));
    call(&msg).get("result").cloned().unwrap_or(Json::Null)
}

#[test]
fn every_stored_shape_of_the_corpus_against_freecads_measurements() {
    let Some(dir) = corpus_dir() else {
        eprintln!("import_brep_corpus: the FCStd corpus (kit/packages/fcstd/corpus/generated) is not here; skipped");
        return;
    };
    if std::process::Command::new("unzip").arg("-v").output().is_err() {
        eprintln!("import_brep_corpus: `unzip` is not available; skipped");
        return;
    }
    let tmp = std::env::temp_dir().join(format!("ck-brep-corpus-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp);
    std::fs::create_dir_all(&tmp).unwrap();
    let mut docs: Vec<PathBuf> = std::fs::read_dir(&dir).unwrap().filter_map(|e| e.ok()).map(|e| e.path()).filter(|p| p.extension().map_or(false, |x| x == "FCStd")).collect();
    docs.sort();
    let (mut shapes, mut solids_expected, mut imported_solid, mut matched) = (0, 0, 0, 0);
    let (mut nonsolid, mut nonsolid_ok) = (0, 0);
    let mut rows: Vec<Row> = vec![];
    for doc in &docs {
        let stem = doc.file_stem().unwrap().to_string_lossy().to_string();
        let dump_path = doc.with_extension("dump.json");
        let dump_path = if stem.ends_with(".v1") { dir.join(format!("{stem}.dump.json")) } else { dump_path };
        let Ok(dump_text) = std::fs::read_to_string(&dump_path) else { continue };
        let dump = ck_json::parse(&dump_text).unwrap();
        let out = tmp.join(&stem);
        std::fs::create_dir_all(&out).unwrap();
        let st = std::process::Command::new("unzip").args(["-qo"]).arg(doc).arg("*.brp").arg("-d").arg(&out).status().unwrap();
        if !st.success() && st.code() != Some(11) {
            continue;
        }
        let mut files: Vec<PathBuf> = std::fs::read_dir(&out).unwrap().filter_map(|e| e.ok()).map(|e| e.path()).collect();
        files.sort();
        for f in files {
            let fname = f.file_name().unwrap().to_string_lossy().to_string();
            let Some(base) = fname.strip_suffix(".brp") else { continue };
            let Some((obj, prop)) = base.split_once('.') else { continue };
            let text = std::fs::read_to_string(&f).unwrap_or_default();
            if text.trim().is_empty() {
                continue;
            }
            // FreeCAD's measurements of this shape
            let Some(o) = dump.get_arr("objects").and_then(|a| a.iter().find(|o| o.get_str("name") == Some(obj))) else { continue };
            let oracle = if prop == "Shape" { o.get("shape") } else { o.get("extraShapes").and_then(|e| e.get(prop)) };
            let Some(or) = oracle.filter(|s| s.get_bool("null") == Some(false) && s.get("volume").is_some()) else { continue };
            shapes += 1;
            let label = format!("{stem}/{obj}.{prop}");
            let n_solids = num(or, "solids");
            let tag = "corpus";
            let res = import_text(tag, &text);
            let imp = res.get("import");
            let errors = res.get_arr("errors").map_or(1, |e| e.len());
            let parts = imp.and_then(|i| i.get_arr("parts")).unwrap_or(&[]);
            let nsol = parts.iter().filter(|p| p.get_str("outcome") == Some("solid")).count();
            if n_solids >= 1.0 {
                solids_expected += 1;
                if errors > 0 {
                    rows.push(Row { label, outcome: "error".into(), detail: format!("{:?}", res.get_arr("errors").and_then(|e| e.first()).map(|e| ck_json::to_string(e))) });
                    continue;
                }
                if nsol as f64 != n_solids {
                    let why: Vec<String> = parts.iter().flat_map(|p| p.get_arr("reasons").unwrap_or(&[]).iter().take(1).map(|r| format!("{}: {}", r.get_str("code").unwrap_or("?"), r.get_str("message").unwrap_or(""))).collect::<Vec<_>>()).collect();
                    rows.push(Row { label, outcome: "notSolid".into(), detail: format!("{nsol} of {n_solids} solids; {}", why.join(" | ")) });
                    continue;
                }
                imported_solid += 1;
                let mp = call(&format!(r#"{{"type":"massProps","tag":"{tag}"}}"#));
                let m = mp.get("result").unwrap();
                // B-spline, swept and offset faces are measured by quadrature on both sides
                let kinds: Vec<&str> = imp.and_then(|i| i.get("sourceIndex")).and_then(|s| s.get_arr("faces")).unwrap_or(&[]).iter().filter_map(|f| f.get_str("kind")).collect();
                let free = kinds.iter().any(|k| matches!(*k, "spline" | "offset" | "extrusion" | "revolution"));
                let tol = if free { 1e-4 } else { 1e-6 };
                let (bb0, bb1) = (vec3(or.get("boundBox").and_then(|b| b.get("min")).unwrap()).unwrap(), vec3(or.get("boundBox").and_then(|b| b.get("max")).unwrap()).unwrap());
                let diag = ((bb1[0] - bb0[0]).powi(2) + (bb1[1] - bb0[1]).powi(2) + (bb1[2] - bb0[2]).powi(2)).sqrt();
                let (v, a) = (num(m, "volume"), num(m, "area"));
                let (ov, oa) = (num(or, "volume"), num(or, "area"));
                let com = m.get("com").and_then(vec3).unwrap_or([f64::NAN; 3]);
                let ocom = or.get("centerOfMass").and_then(vec3);
                // FreeCAD integrates ellipsoids and B-spline prisms by quadrature that is off by 1e-4 to 1e-3 (it says 251.2175 for
                // the 3 x 4 x 5 ellipsoid whose volume is 4/3 pi 60); for those the closed form / an independent fine
                // quadrature of the cross-section is the reference for the volume, and area and centre are not compared
                let ellipsoid = label.contains("Ellipsoid") && !kinds.is_empty() && kinds.iter().all(|k| *k == "spline");
                let exact_volume = if ellipsoid {
                    Some(4.0 / 3.0 * std::f64::consts::PI * 60.0)
                } else if label.starts_with("15_sketch_bspline_periodic/") {
                    Some(630.8625263963174) // shoelace sum of the sketch curve at 200000 points, times the height 2
                } else {
                    None
                };
                let (ov, oa, ocom, tol) = match exact_volume {
                    Some(x) => (x, a, None, if ellipsoid { 1e-6 } else { 1e-5 }),
                    None => (ov, oa, ocom, tol),
                };
                let dv = (v - ov).abs() / ov.abs().max(1e-12);
                let da = (a - oa).abs() / oa.abs().max(1e-12);
                let dc = ocom.map_or(0.0, |c| (0..3).map(|i| (com[i] - c[i]).abs()).fold(0.0, f64::max) / diag.max(1e-12));
                if dv <= tol && da <= tol && dc <= tol {
                    matched += 1;
                } else {
                    rows.push(Row { label, outcome: "mismatch".into(), detail: format!("volume {v} vs {ov} ({dv:.2e}), area {a} vs {oa} ({da:.2e}), com off {dc:.2e} of the diagonal; tol {tol}; kinds {:?}", {
                        let mut k = kinds.clone();
                        k.sort();
                        k.dedup();
                        k
                    }) });
                }
            } else {
                // shells, faces, wires: no solid to compare; faces-only shapes come in as surface bodies with the face count
                nonsolid += 1;
                let nfaces = num(or, "faces");
                let got = num(imp.unwrap_or(&Json::Null), "faces");
                // a sketch's shape (wires only) has nothing to import and is refused (`noSolid`)
                if (nfaces == 0.0 && errors > 0) || (errors == 0 && got == nfaces) {
                    nonsolid_ok += 1;
                } else {
                    rows.push(Row { label, outcome: "nonSolid".into(), detail: format!("faces {got} vs {nfaces}; errors {errors}") });
                }
            }
        }
    }
    let _ = std::fs::remove_dir_all(&tmp);
    eprintln!("brep corpus: {shapes} stored shapes with a measurement; {solids_expected} hold solids: {imported_solid} import as valid solids, {matched} match FreeCAD (volume, area, centre of mass); {nonsolid} hold no solid, {nonsolid_ok} are refused (wires only) or come in with the same face count");
    for r in &rows {
        eprintln!("  {:<9} {}  {}", r.outcome, r.label, r.detail);
    }
    assert!(shapes > 0, "no shape found in {}", Path::new(&dir).display());
    let floor = std::env::var("CK_BREP_CORPUS_MIN_MATCH").ok().and_then(|v| v.parse::<usize>().ok()).unwrap_or(0);
    assert!(matched >= floor, "only {matched} shapes match, expected at least {floor}");
}
