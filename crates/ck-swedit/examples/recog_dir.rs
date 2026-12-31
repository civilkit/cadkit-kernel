//! Feature recognition on the bodies of `.sldprt` files that hold no history of their own (an imported solid and
//! nothing else): does `ck-recog` turn them into features, and if not, why (no files are part of the repository).
//!
//!     cargo run --release -p ck-swedit --example recog_dir -- <file.sldprt> [...]
//!
//! One line per file: verdict (`exact` / `close` / `partial` / `none`), faces, strategy, features by type, unexplained
//! faces by surface kind, relative error, seconds, the first error or note. `RECOG_ALL=1` takes files with a history
//! too; `RECOG_FEATS=1` prints the features, `RECOG_BODIES=1` each body's own result.

use ck_swedit::Tagged;
use std::collections::BTreeMap;

/// The comparison the importer uses (`RECOG_PLAIN=1`: the plain one of the `recognize` request). `RECOG_CMP=1` prints each.
fn compare(a: &ck_topo::body::Body, b: &ck_topo::body::Body) -> ck_recog::rebuild::Verify {
    let t0 = clock();
    let v = if std::env::var_os("RECOG_PLAIN").is_some() { ck_recog::rebuild::verify(a, b) } else { ck_swedit::imported::same_solid(a, b) };
    if std::env::var_os("RECOG_CMP").is_some() {
        eprintln!("compare {} and {} faces: {} {:.0} ms", a.num_faces(), b.num_faces(), ck_json::to_string(&v.json()), clock() - t0);
    }
    v
}

/// The app's clock, so that the time limits hold here as they do there.
fn clock() -> f64 {
    static T0: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    T0.get_or_init(std::time::Instant::now).elapsed().as_secs_f64() * 1e3
}

fn main() {
    ck_core::budget::set_clock(clock);
    for a in std::env::args().skip(1) {
        let name = std::path::Path::new(&a).file_name().unwrap().to_string_lossy().to_string();
        let bytes = std::fs::read(&a).unwrap();
        let imp = match ck_sldprt::import_sldprt(&bytes) {
            Ok(i) => i,
            Err(e) => {
                println!("{name} | not-imported | {}", e.code);
                continue;
            }
        };
        let t = Tagged::from_import(&imp);
        if std::env::var_os("RECOG_ALL").is_none() && ck_swedit::imported::rebuild(&t).is_none() {
            println!("{name} | has-history");
            continue;
        }
        let body = &imp.body;
        let (t0, w0) = (std::time::Instant::now(), ck_core::budget::work());
        let (out, _) = ck_recog::request::run_with(body, &ck_json::Obj::new().build(), &compare);
        let secs = t0.elapsed().as_secs_f64();
        let work = ck_core::budget::work() - w0;
        let rep = out.get("report").unwrap();
        let mut un = BTreeMap::<String, usize>::new();
        for u in rep.get_arr("unexplained").unwrap_or(&[]) {
            *un.entry(u.get_str("kind").unwrap_or("?").to_string()).or_default() += 1;
        }
        let mut fs = BTreeMap::<String, usize>::new();
        for f in out.get_arr("features").unwrap_or(&[]) {
            *fs.entry(f.get_str("type").unwrap_or("?").to_string()).or_default() += 1;
        }
        let v = out.get("verify").unwrap();
        let rel = v.get_f64("relativeError");
        let verdict = match (v.get_bool("exact"), v.get_bool("close")) {
            (Some(true), _) => "exact",
            (_, Some(true)) => "close",
            _ if fs.is_empty() => "none",
            _ => "partial",
        };
        let errs: Vec<String> = out.get_arr("errors").unwrap_or(&[]).iter().map(ck_json::to_string).collect();
        println!(
            "{name} | {verdict} | faces {} shells {} | {} | {fs:?} | unexplained {un:?} | rel {} | {secs:.2}s {:.1}M | {} {}",
            body.num_faces(),
            body.shells.len(),
            rep.get_str("strategy").unwrap_or("?"),
            rel.map_or("-".into(), |r| format!("{r:.2e}")),
            work as f64 / 1e6,
            errs.join(","),
            rep.get_str("note").unwrap_or("")
        );
        // (each body by itself, and the surfaces that have no kind of their own)
        if std::env::var_os("RECOG_BODIES").is_some() {
            println!("    {}", ck_json::to_string(v));
            for l in body.lump_ids().collect::<Vec<_>>() {
                let one = ck_ops::interference::extract_lump(body, l);
                let f = ck_recog::request::search(&one);
                println!("    body of {} faces: {} {}", one.num_faces(), f.verify.map_or("-".into(), |v| ck_json::to_string(&v.json())), f.rec.note.unwrap_or_default());
                let m = ck_recog::model::Model::new(&one);
                for &f in &m.faces {
                    if let ck_recog::model::Kind::Other(_) = m.kind(f) {
                        println!("      {:.700}", format!("{:?}", one.face(f).surface));
                    }
                }
            }
        }
        if std::env::var_os("RECOG_FEATS").is_some() {
            for f in out.get_arr("features").unwrap_or(&[]) {
                println!("    {}", ck_json::to_string(f));
            }
        }
    }
}
