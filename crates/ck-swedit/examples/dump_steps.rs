//! Prints the history steps of `.sldprt` files as read back (kind, name, status, note), one line per step:
//!
//!     cargo run --release -p ck-swedit --example dump_steps -- <file> [<file> ...]
use ck_swedit::{rebuild_history, Tagged};

/// Milliseconds since the first reading: the native stand-in for the host clock the wasm build installs, so the time
/// budgets of a regeneration (a fillet's size search, the blend guard) apply in native runs too.
fn native_ms() -> f64 {
    static START: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    // DUMP_SLOW=10: a clock ten times slower, for what the reading would do with ten times the time
    static SLOW: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    let slow = *SLOW.get_or_init(|| std::env::var("DUMP_SLOW").ok().and_then(|x| x.parse().ok()).unwrap_or(1.0));
    START.get_or_init(std::time::Instant::now).elapsed().as_secs_f64() * 1000.0 / slow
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
        // STORED_NEAR=x,y,z,d: the stored body's edges with an end within d of the point, with their faces
        if let Ok(s) = std::env::var("STORED_NEAR") {
            let v: Vec<f64> = s.split(',').map(|x| x.parse().unwrap()).collect();
            let (b, p) = (&imp.body, ck_geom::Vec3::new(v[0], v[1], v[2]));
            for e in b.edge_ids() {
                let ed = b.edge(e);
                let (a, c) = (b.vertex(ed.v0).p, b.vertex(ed.v1).p);
                if a.dist(p) <= v[3] || c.dist(p) <= v[3] {
                    let fs: Vec<String> = b.edge_faces(e).iter().map(|&f| format!("{}:{}", b.face_id_str(f), b.face(f).surface.kind())).collect();
                    println!("STORED_NEAR {} {:?} -> {:?} t {:.4}..{:.4} {:?}", ed.curve.kind(), a, c, ed.t0, ed.t1, fs);
                }
            }
            continue;
        }
        let out = rebuild_history(&t);
        // WRITE_PART=<file>: the features read, as a part document (for regen_part)
        if let Ok(path) = std::env::var("WRITE_PART") {
            let doc = ck_json::Obj::new().put("format", "ck-part").put("version", 1.0).put("bodyRules", ck_model::BODY_RULES as f64).put("name", "history read").put("features", ck_json::Json::Arr(out.features.clone())).build();
            let _ = std::fs::write(path, doc.to_string());
        }
        let mp = ck_topo::mass::mass_props(&imp.body);
        println!("stored: volume {:.3} faces {}", mp.volume, imp.body.num_faces());
        if let Some(b) = &out.body {
            let mr = ck_topo::mass::mass_props(b);
            println!("rebuilt: volume {:.3} faces {}", mr.volume, b.num_faces());
            if let Some(v) = &out.verify {
                println!("verify: exact {} close {} rel {:.3e} sym_diff {:?}", v.exact, v.close, v.rel, v.sym_diff);
            }
            // FACE_EDGES=<area>: the edges (curve, length, ends) of the faces of either body with that area (to 1e-3)
            if let Some(a) = std::env::var("FACE_EDGES").ok().and_then(|s| s.parse::<f64>().ok()) {
                for (tag, body) in [("stored", &imp.body), ("rebuilt", b)] {
                    for f in body.face_ids() {
                        let fa = ck_topo::mass::faces_moments(body, &[f], ck_geom::Vec3::ZERO).area;
                        if (fa - a).abs() > 1e-3 {
                            continue;
                        }
                        println!("{tag} face {} {} area {fa:.6}", body.face_id_str(f), body.face(f).surface.kind());
                        for e in body.face_edges(f) {
                            let ed = body.edge(e);
                            let other: Vec<String> = body.edge_faces(e).into_iter().filter(|&g| g != f).map(|g| format!("{}:{}", body.face_id_str(g), body.face(g).surface.kind())).collect();
                            println!("    {} len {:.7} {:?} -> {:?} {:?}", ed.curve.kind(), body.edge_length(e), body.vertex(ed.v0).p, body.vertex(ed.v1).p, other);
                        }
                    }
                }
            }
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
        // PART_JSON=<path>: the part document read (features, and the remainder's blob when there is one)
        if let Ok(p) = std::env::var("PART_JSON") {
            let _ = std::fs::write(&p, out.part_json(Some(&bytes)).to_string());
        }
        // STEP_DUMP=<i>,<dir>: the rebuilt body before step i (`<dir>/step<i>.before.ckb`, ck_topo::codec) and the
        // features of step i (`<dir>/step<i>.feats.json`), for the blend_probe example
        if let Some((i, dir)) = std::env::var("STEP_DUMP").ok().and_then(|s| s.split_once(',').map(|(a, d)| (a.parse::<usize>().ok(), d.to_string()))).and_then(|(i, d)| Some((i?, d))) {
            if let (Ok((bodies, _)), Some(&(x, y))) = (ck_swedit::prefix::snapshots(&out.features, &out.ranges), out.ranges.get(i)) {
                if let Some(b) = (0..i).rev().find_map(|k| bodies.get(k).cloned().flatten()) {
                    let _ = std::fs::write(format!("{dir}/step{i}.before.ckb"), ck_topo::codec::encode(&b));
                }
                let js: Vec<String> = out.features[x.min(out.features.len())..y.min(out.features.len())].iter().map(|j| j.to_string()).collect();
                let _ = std::fs::write(format!("{dir}/step{i}.feats.json"), format!("[{}]", js.join(",")));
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
