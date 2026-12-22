//! Benchmark of the control-net latency spike (docs/spike-control-net-latency.md): a drag of one control point,
//! natively, through the whole request path (`ck_server::handle`: request JSON, regen with the regen cache, view
//! snapshot, reply), on the cases of tools/cases/latency (written by tools/bench/control_net_cases.mjs).
//! Does nothing unless `CK_LATENCY_BENCH=1` (a timing, no assertion):
//! `CK_LATENCY_BENCH=1 cargo test --profile fast -p ck-wasm --test control_net_latency -- --nocapture`
//! Options: `CK_LATENCY_STEPS` (default 30), `CK_LATENCY_ONLY=a1,b_` (case name prefixes), `CK_LATENCY_OUT=<file>`
//! (a copy of the report), `CK_LATENCY_NODE=1` (afterwards, the wasm drag with node on
//! `$CARGO_TARGET_DIR/wasm32-unknown-unknown/release/ck_wasm.wasm`, when that file exists).
use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use std::io::Write;
use std::sync::OnceLock;
use std::time::Instant;

static T0: OnceLock<Instant> = OnceLock::new();
fn now_ms() -> f64 {
    T0.get_or_init(Instant::now).elapsed().as_secs_f64() * 1e3
}
fn ms(t: Instant) -> f64 {
    t.elapsed().as_secs_f64() * 1e3
}

fn pct(v: &[f64], p: f64) -> f64 {
    let mut s = v.to_vec();
    s.sort_by(|a, b| a.total_cmp(b));
    if s.is_empty() {
        return f64::NAN;
    }
    s[((p * (s.len() - 1) as f64) + 0.5).floor() as usize].min(s[s.len() - 1])
}

fn reply_json(r: &[u8]) -> Json {
    let jl = u32::from_le_bytes([r[0], r[1], r[2], r[3]]) as usize;
    ck_json::parse(std::str::from_utf8(&r[4..4 + jl]).unwrap()).unwrap()
}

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

/// The bodies a regen leaves (solid first, then the sheets).
fn bodies(doc: &str) -> Vec<ck_topo::body::Body> {
    let part = Part::from_json(&ck_json::parse(doc).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let _ = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let surfs = std::mem::take(&mut ex.0.surfs);
    ex.0.body.take().into_iter().chain(surfs.into_iter().map(|(_, b)| b)).collect()
}

struct Out(Vec<String>);
impl Out {
    fn line(&mut self, s: String) {
        println!("{s}");
        self.0.push(s);
    }
}

#[test]
fn control_net_latency() {
    if std::env::var("CK_LATENCY_BENCH").ok().as_deref() != Some("1") {
        return;
    }
    std::thread::Builder::new().stack_size(256 << 20).spawn(run).unwrap().join().unwrap();
}

fn run() {
    now_ms();
    ck_server::clock::set_now(now_ms);
    ck_wasm::engine::install();
    let dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tools/cases/latency");
    let steps: usize = std::env::var("CK_LATENCY_STEPS").ok().and_then(|v| v.parse().ok()).unwrap_or(30);
    let only: Vec<String> = std::env::var("CK_LATENCY_ONLY").map(|v| v.split(',').filter(|s| !s.is_empty()).map(String::from).collect()).unwrap_or_default();
    let index = ck_json::parse(&std::fs::read_to_string(dir.join("cases.json")).unwrap()).unwrap();
    let mut out = Out(vec![]);
    out.line(format!("native control-net drag ({} profile build), {steps} steps after 2 warm-up steps; times in ms", if cfg!(debug_assertions) { "debug" } else { "optimised" }));
    let mut id = 0u64;
    for c in index.as_arr().unwrap() {
        let name = c.get_str("name").unwrap().to_string();
        if !only.is_empty() && !only.iter().any(|o| name.starts_with(o.as_str())) {
            continue;
        }
        let base = std::fs::read_to_string(dir.join(c.get_str("file").unwrap())).unwrap();
        let d = c.get("drag").unwrap();
        let (key, text, close) = (d.get_str("key").unwrap(), d.get_str("text").unwrap(), d.get_str("close").unwrap_or(""));
        let (b0, st) = (d.get_f64("base").unwrap(), d.get_f64("step").unwrap());
        let at = |k: f64| base.replacen(text, &format!("{key}{:.4}{close}", b0 + st * k), 1);
        let mut req = |doc: &str, opts: &str, debug: bool| -> (f64, Json, usize, usize) {
            id += 1;
            let body = format!(r#"{{"id":{id},"msg":{{"type":"regen","tag":"main",{}"part":{doc},"opts":{opts}}}}}"#, if debug { r#""debug":true,"# } else { "" });
            let t = Instant::now();
            let r = ck_server::handle(body.as_bytes());
            let dt = ms(t);
            (dt, reply_json(&r), body.len(), r.len())
        };
        // empty caches per case (they are per thread; c_50_late and c_50_knit share a prefix, so the second cold run would hit)
        ck_wasm::regen_cache::with(|c| c.clear());
        ck_wasm::view_cache::with(|c| c.clear());
        ck_tess::mesh::clear_face_cache();
        let (cold, cj, _, cold_bytes) = req(&base, r#"{"cacheStats":true}"#, false);
        let errs: Vec<String> = cj.get("result").and_then(|r| r.get("errors")).and_then(|e| e.as_arr()).map(|a| a.iter().map(|e| format!("{}:{}", e.as_arr().unwrap()[0].as_str().unwrap_or("?"), e.as_arr().unwrap()[1].get_str("code").unwrap_or("?"))).collect()).unwrap_or_default();
        let mut drag = |opts: &str, n: usize, from: f64| {
            let (mut t, mut stats, mut sizes, mut step_err) = (vec![], None, (0, 0), 0usize);
            for s in 0..n + 2 {
                let (dt, j, rq, rp) = req(&at(from + s as f64), opts, false);
                let res = j.get("result");
                step_err = step_err.max(res.and_then(|r| r.get("errors")).and_then(|e| e.as_arr()).map_or(0, |a| a.len()));
                if s >= 2 {
                    t.push(dt);
                    stats = res.and_then(|r| r.get("cacheStats")).cloned();
                    sizes = (rq, rp);
                }
            }
            (t, stats, sizes, step_err)
        };
        let (view, stats, (rq, rp), step_err) = drag(r#"{"cacheStats":true}"#, steps, 1.0);
        let (noview, _, _, _) = drag(r#"{"cacheStats":true,"noView":true}"#, (steps / 2).max(5), 1.5);
        let g = |k: &str| stats.as_ref().and_then(|s| s.get_f64(k)).unwrap_or(f64::NAN);
        out.line(format!(
            "{name:30} cold {cold:8.1} | drag p50 {:7.1} p95 {:7.1} max {:7.1} | noView p50 {:7.1} p95 {:7.1} | ran {}/{} tess face hits {}/{} | request {} KB reply {} KB (cold {} KB) | errors {}{}",
            pct(&view, 0.5), pct(&view, 0.95), pct(&view, 1.0), pct(&noview, 0.5), pct(&noview, 0.95),
            g("ranFeatures"), g("ranFeatures") + g("reusedFeatures"), g("tessFaceHits"), g("tessFaceLookups"),
            rq / 1024, rp / 1024, cold_bytes / 1024, if errs.is_empty() { "none".into() } else { errs.join(" ") },
            if step_err > 0 { format!(" (a drag step had {step_err})") } else { String::new() }
        ));
        // where the time goes: one traced regen (the trace turns the regen cache off: every feature runs, fresh meshes)
        let (_, tj, _, _) = req(&at(steps as f64 / 2.0 + 0.25), "{}", true);
        let (mut regen_ms, mut snap_ms) = (0.0, 0.0);
        let mut by_type: Vec<(String, f64, usize)> = vec![];
        for s in tj.get("trace").and_then(|t| t.as_arr()).unwrap_or(&[]) {
            let (label, dt, depth) = (s.get_str("label").unwrap_or(""), s.get_f64("ms").unwrap_or(0.0), s.get_f64("depth").unwrap_or(0.0) as usize);
            if depth == 0 && label.starts_with("regenerate") {
                regen_ms += dt;
            } else if depth == 0 && label.starts_with("snapshot") {
                snap_ms += dt;
            } else if depth == 1 && !label.starts_with("tessellate") {
                let ty = label.split(' ').nth(1).unwrap_or("?").trim_end_matches(':').to_string();
                match by_type.iter_mut().find(|e| e.0 == ty) {
                    Some(e) => {
                        e.1 += dt;
                        e.2 += 1
                    }
                    None => by_type.push((ty, dt, 1)),
                }
            }
        }
        by_type.sort_by(|a, b| b.1.total_cmp(&a.1));
        let bt: Vec<String> = by_type.iter().map(|(t, m, n)| format!("{t} x{n} {m:.1}")).collect();
        // the snapshot's tessellation by itself, on the bodies of two neighbouring drag values: from scratch, with the
        // per-face cache warm from the previous value (what a drag step pays), and at the `coarse` export quality
        let (b1, b2) = (bodies(&at(7.0)), bodies(&at(8.0)));
        let t = Instant::now();
        let full: Vec<_> = b2.iter().map(ck_tess::mesh::tessellate).collect();
        let t_full = ms(t);
        let tris: usize = full.iter().map(|t| t.mesh.tri_face.len()).sum();
        let prev: Vec<_> = b1.iter().map(ck_tess::mesh::tessellate_memo).collect();
        // the bodies the drag changed (their mesh moved): what an incremental reply would send
        let changed: Vec<usize> = (0..b2.len()).filter(|&i| b1.len() != b2.len() || prev[i].mesh.positions != full[i].mesh.positions).collect();
        let t = Instant::now();
        let ch: Vec<_> = changed.iter().map(|&i| ck_tess::mesh::tessellate(&b2[i])).collect();
        let t_changed = ms(t);
        let ch_tris: usize = ch.iter().map(|t| t.mesh.tri_face.len()).sum();
        let t = Instant::now();
        let ch_coarse: usize = changed
            .iter()
            .map(|&i| {
                let tl = ck_tess::mesh::body_tol(&b2[i]);
                ck_tess::mesh::tessellate_with(&b2[i], &ck_tess::curvature::Tol::new(tl.chord * 10.0, 0.6)).mesh.tri_face.len()
            })
            .sum();
        let t_changed_coarse = ms(t);
        let t = Instant::now();
        b2.iter().for_each(|b| drop(ck_tess::mesh::tessellate_memo(b)));
        let t_memo = ms(t);
        let t = Instant::now();
        let coarse: Vec<_> = b2
            .iter()
            .map(|b| {
                let tl = ck_tess::mesh::body_tol(b);
                ck_tess::mesh::tessellate_with(b, &ck_tess::curvature::Tol::new(tl.chord * 10.0, 0.6))
            })
            .collect();
        let t_coarse = ms(t);
        let ctris: usize = coarse.iter().map(|t| t.mesh.tri_face.len()).sum();
        // the request's JSON parse and the regen cache's chain keys (hashing the whole document every step)
        let doc = at(9.0);
        let t = Instant::now();
        let pj = ck_json::parse(&doc).unwrap();
        let t_parse = ms(t);
        let nf = pj.get("features").and_then(|f| f.as_arr()).map_or(0, |a| a.len());
        let t = Instant::now();
        let _k = ck_wasm::regen_cache::chain_keys(&pj, &ck_wasm::regen_cache::KeyOpts { sketch_status: false, solve_sketches: false, auto_heal: None, fold: (None, false), no_effect_ok: false }, nf);
        let t_keys = ms(t);
        out.line(format!(
            "{:30} trace (cache off): regen {regen_ms:.1} [{}], snapshot {snap_ms:.1} | tessellate {} bodies: fresh {t_full:.1} ({tris} triangles), face cache warm {t_memo:.1}, coarse {t_coarse:.1} ({ctris} triangles) | changed bodies only ({} of {}): fresh {t_changed:.1} ({ch_tris} triangles), coarse {t_changed_coarse:.1} ({ch_coarse} triangles) | parse request {t_parse:.2}, chain keys {t_keys:.2}",
            "",
            bt.join(", "),
            b2.len(),
            changed.len(),
            b2.len()
        ));
    }
    if let Ok(p) = std::env::var("CK_LATENCY_OUT") {
        let mut f = std::fs::OpenOptions::new().create(true).append(true).open(p).unwrap();
        for l in &out.0 {
            writeln!(f, "{l}").unwrap();
        }
    }
    // the same drag through the wasm, with node (the build machine: the wasm this run built)
    if std::env::var("CK_LATENCY_NODE").ok().as_deref() == Some("1") {
        let w = std::env::var("CARGO_TARGET_DIR").map(|d| std::path::PathBuf::from(d).join("wasm32-unknown-unknown/release/ck_wasm.wasm"));
        match w {
            Ok(w) if w.exists() => {
                let script = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tools/bench/control_net_latency.mjs");
                let mut cmd = std::process::Command::new("node");
                cmd.arg(script).arg("--wasm").arg(&w).arg("--steps").arg(steps.to_string());
                if !only.is_empty() {
                    cmd.arg("--only").arg(only.join(","));
                }
                if let Ok(p) = std::env::var("CK_LATENCY_JSON") {
                    cmd.arg("--json").arg(p);
                }
                match cmd.output() {
                    Ok(o) => {
                        let s = format!("wasm (node {}):\n{}{}", String::from_utf8_lossy(&std::process::Command::new("node").arg("--version").output().map(|o| o.stdout).unwrap_or_default()).trim(), String::from_utf8_lossy(&o.stdout), String::from_utf8_lossy(&o.stderr));
                        println!("{s}");
                        if let Ok(p) = std::env::var("CK_LATENCY_OUT") {
                            let mut f = std::fs::OpenOptions::new().create(true).append(true).open(p).unwrap();
                            writeln!(f, "{s}").unwrap();
                        }
                    }
                    Err(e) => println!("node did not run: {e}"),
                }
            }
            _ => println!("no wasm at $CARGO_TARGET_DIR/wasm32-unknown-unknown/release: wasm drag skipped"),
        }
    }
}
