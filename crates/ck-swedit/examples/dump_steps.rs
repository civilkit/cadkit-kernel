//! Prints the history steps of `.sldprt` files as read back (kind, name, status, note), one line per step:
//!
//!     cargo run --release -p ck-swedit --example dump_steps -- <file> [<file> ...]
use ck_swedit::{rebuild_history, Tagged};

/// Milliseconds since the first reading: the native stand-in for the host clock the wasm build installs, so the time
/// budgets of a regeneration (a fillet's size search, the blend guard) apply in native runs too.
fn native_ms() -> f64 {
    static START: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    START.get_or_init(std::time::Instant::now).elapsed().as_secs_f64() * 1000.0
}

fn main() {
    ck_core::budget::set_clock(native_ms);
    for a in std::env::args().skip(1) {
        let Ok(bytes) = std::fs::read(&a) else { continue };
        let Ok(imp) = ck_sldprt::import_sldprt(&bytes) else { continue };
        let t = Tagged::from_import(&imp);
        // DUMP_TAGS=1: every face of the stored body with its surface, area and feature tags (id, kind code)
        if std::env::var("DUMP_TAGS").is_ok() {
            let m = ck_recog::model::Model::new(&imp.body);
            for &f in &m.faces {
                println!("  face {} area {:.4} tags {:?} {:?}", m.b.face_id_str(f), m.area(f), t.tags.get(f.idx()).cloned().unwrap_or_default(), m.kind(f));
            }
        }
        // DUMP_FEATS=1: the file's feature list (id, type, name, faces on the stored body, dimensions)
        if std::env::var("DUMP_FEATS").is_ok() {
            for f in t.features {
                let faces = t.tags.iter().filter(|v| v.iter().any(|x| x.0 == f.id)).count();
                let dims: Vec<String> = f.dims.iter().map(|d| format!("{}={}", d.name, d.text)).collect();
                println!("  feature {} [{}] {} faces {faces} dims {dims:?}", f.id, f.kind, f.name);
            }
        }
        let out = rebuild_history(&t);
        let mp = ck_topo::mass::mass_props(&imp.body);
        println!("stored: volume {:.3} faces {}", mp.volume, imp.body.num_faces());
        if let Some(b) = &out.body {
            let mr = ck_topo::mass::mass_props(b);
            println!("rebuilt: volume {:.3} faces {}", mr.volume, b.num_faces());
            if std::env::var("DUMP_FACES").is_ok() {
                use ck_recog::model::Model;
                let (mo, mn) = (Model::new(&imp.body), Model::new(b));
                let mut free: Vec<_> = mn.faces.iter().map(|&f| (f, mn.area(f))).collect();
                for &f in &mo.faces {
                    let a = mo.area(f);
                    match free.iter().position(|&(g, ga)| (a - ga).abs() <= 1e-6 * a.abs().max(ga.abs()) && ck_swedit::fastverify::same_surface(mo.kind(f), mn.kind(g), 1e-6)) {
                        Some(i) => {
                            free.swap_remove(i);
                        }
                        None => println!("  stored unmatched {} area {a:.4} {:?}", mo.b.face_id_str(f), mo.kind(f)),
                    }
                }
                for (g, ga) in free {
                    println!("  rebuilt unmatched {} area {ga:.4} {:?}", mn.b.face_id_str(g), mn.kind(g));
                }
            }
        }
        // (no whole rebuild kept: the body after the last step that regenerates, against the stored one)
        if out.body.is_none() && std::env::var("DUMP_FACES").is_ok() {
            if let Ok((bodies, _)) = ck_swedit::prefix::snapshots(&out.features, &out.ranges) {
                if let Some((i, b)) = bodies.iter().enumerate().rev().find_map(|(i, b)| b.as_ref().map(|b| (i, b))) {
                    use ck_recog::model::Model;
                    println!("after step {i}: volume {:.6} faces {} (stored {:.6})", ck_topo::mass::mass_props(b).volume, b.num_faces(), mp.volume);
                    let (mo, mn) = (Model::new(&imp.body), Model::new(b));
                    let mut free: Vec<_> = mn.faces.iter().map(|&f| (f, mn.area(f))).collect();
                    for &f in &mo.faces {
                        let a = mo.area(f);
                        match free.iter().position(|&(g, ga)| (a - ga).abs() <= 1e-6 * a.abs().max(ga.abs()) && ck_swedit::fastverify::same_surface(mo.kind(f), mn.kind(g), 1e-6)) {
                            Some(i) => {
                                free.swap_remove(i);
                            }
                            None => println!("  stored unmatched {} area {a:.6} {:?}", mo.b.face_id_str(f), mo.kind(f)),
                        }
                    }
                    for (g, ga) in free {
                        println!("  rebuilt unmatched {} area {ga:.6} {:?}", mn.b.face_id_str(g), mn.kind(g));
                    }
                }
            }
        }
        println!("{a}: prefix {} fallback {:?}", out.prefix, out.fallback);
        for (i, c) in out.checks.iter().enumerate() {
            println!("  check {i}: {c:?}");
        }
        for (i, s) in out.steps.iter().enumerate() {
            // SKETCH_JSON=1: every sketch feature of the step, whole (for counts of entities and constraints)
            if std::env::var("SKETCH_JSON").is_ok() {
                if let Some(&(x, y)) = out.ranges.get(i) {
                    for f in &out.features[x.min(out.features.len())..y.min(out.features.len())] {
                        let t = f.to_string();
                        if t.contains("\"sketch\"") {
                            println!("SKETCH_JSON {t}");
                        }
                    }
                }
            }
            if std::env::var("DUMP_JSON").is_ok() {
                if let Some(&(x, y)) = out.ranges.get(i) {
                    for f in &out.features[x.min(out.features.len())..y.min(out.features.len())] {
                        println!("        {}", f.to_string().chars().take(1500).collect::<String>());
                    }
                }
            }
            println!("  {i:3} {:?} {} [{}] {}", s.status, s.kind, s.name, s.note.chars().take(300).collect::<String>());
        }
    }
}
