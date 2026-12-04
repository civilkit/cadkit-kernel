//! Times SLDPRT import and history rebuild per file and prints a fingerprint of each result, so two builds can be
//! compared row by row (results must be identical, only the times may change). No corpus data is part of the repository.
//!
//!     speed_table import -l LIST      (or files as arguments)
//!     speed_table history -l LIST
//!
//! `import`: `import_sldprt` then the `importSldprt` sort (solid and surface bodies), then validation and mass properties;
//! one line per file with faces, edges, vertices, validator issues, volume, area, centre of mass, a hash of the vertices
//! and the notes, and the CPU seconds of the import.
//! `history`: `import_sldprt` then `rebuild_history` (what the `sldprtHistory` request runs); one line per file with
//! ok/complete/prefix/features/sketches/constraints, a hash of the whole outcome JSON and of the part JSON, and the CPU
//! seconds of the import and of the rebuild. `SPEED_DUMP=<dir>` also writes each outcome JSON there (row number as name).
//! `SPEED_REPEAT=n` runs each file n times and prints the best CPU time.

use ck_json::Json;

/// User + system CPU seconds of this process (steadier under machine load than wall time).
fn cpu() -> f64 {
    extern "C" {
        fn getrusage(who: i32, usage: *mut [i64; 18]) -> i32;
    }
    let mut r = [0i64; 18];
    unsafe { getrusage(0, &mut r) };
    r[0] as f64 + r[1] as f64 * 1e-6 + r[2] as f64 + r[3] as f64 * 1e-6
}

fn fnv(h: &mut u64, bytes: &[u8]) {
    for b in bytes {
        *h ^= *b as u64;
        *h = h.wrapping_mul(0x100000001b3);
    }
}

fn body_hash(b: &ck_topo::body::Body) -> u64 {
    let mut h = 0xcbf29ce484222325u64;
    for v in b.vertex_ids() {
        let v = b.vertex(v);
        for x in [v.p.x, v.p.y, v.p.z, v.tol] {
            fnv(&mut h, &x.to_bits().to_le_bytes());
        }
    }
    h
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mode = args.first().cloned().unwrap_or_default();
    let rest = &args[1..];
    let list: Vec<String> = if rest.len() == 2 && rest[0] == "-l" { std::fs::read_to_string(&rest[1]).unwrap().lines().filter(|l| !l.trim().is_empty()).map(String::from).collect() } else { rest.to_vec() };
    let repeat: usize = std::env::var("SPEED_REPEAT").ok().and_then(|v| v.parse().ok()).unwrap_or(1).max(1);
    let dump = std::env::var("SPEED_DUMP").ok();
    let (mut tot_a, mut tot_b) = (0.0, 0.0);
    for (row, p) in list.iter().enumerate() {
        let bytes = std::fs::read(p).unwrap();
        let mut best = (f64::INFINITY, f64::INFINITY);
        let mut line = String::new();
        for _ in 0..repeat {
            let c0 = cpu();
            let imp = ck_sldprt::import_sldprt(&bytes);
            let t_imp = cpu() - c0;
            let imp = match imp {
                Ok(i) => i,
                Err(e) => {
                    line = format!("{row}\tERR {}", e.code);
                    best.0 = best.0.min(t_imp);
                    best.1 = 0.0;
                    continue;
                }
            };
            if mode == "import" {
                let mut h = body_hash(&imp.body);
                for n in &imp.notes {
                    fnv(&mut h, n.as_bytes());
                }
                for a in &imp.approx {
                    fnv(&mut h, a.what.as_bytes());
                    fnv(&mut h, &a.max_err_mm.to_bits().to_le_bytes());
                }
                let (edges, verts) = (imp.body.edge_ids().count(), imp.body.vertex_ids().count());
                let issues = ck_check::validate(&imp.body, 1e-6);
                let codes: Vec<&str> = issues.iter().map(|i| i.code).collect();
                let mp = ck_topo::mass::mass_props(&imp.body);
                let s = ck_model::features::import_body::sort_sldprt_named(imp.body.clone(), &imp.parts, &imp.part_names, "import", None);
                let surf: Vec<String> = s.surfaces.iter().map(|(n, b)| format!("{n}:{}", b.num_faces())).collect();
                line = format!(
                    "{row}\tfaces={}\tedges={edges}\tverts={verts}\tissues={}:{}\tvol={:.15e}\tarea={:.15e}\tcom={:.12e},{:.12e},{:.12e}\tsolid_faces={}\tsurfaces=[{}]\thash={h:016x}",
                    imp.body.num_faces(),
                    issues.len(),
                    codes.join(","),
                    mp.volume,
                    mp.area,
                    mp.com.x,
                    mp.com.y,
                    mp.com.z,
                    s.solid.num_faces(),
                    surf.join(",")
                );
                best.0 = best.0.min(t_imp);
                best.1 = 0.0;
            } else {
                let c1 = cpu();
                let t = ck_swedit::Tagged::from_import(&imp);
                let out = ck_swedit::rebuild_history(&t);
                let t_hist = cpu() - c1;
                let oj = ck_json::to_string(&out.json());
                let pj = ck_json::to_string(&out.part_json(None));
                let (mut ho, mut hp) = (0xcbf29ce484222325u64, 0xcbf29ce484222325u64);
                fnv(&mut ho, oj.as_bytes());
                fnv(&mut hp, pj.as_bytes());
                let feats = &out.features;
                let ty = |f: &Json| f.get_str("type").unwrap_or("").to_string();
                let sk: Vec<&Json> = feats.iter().filter(|f| ty(f) == "sketch").collect();
                let ncons: usize = sk.iter().map(|f| f.get("constraints").and_then(|c| c.as_arr()).map_or(0, |a| a.len())).sum();
                line = format!(
                    "{row}\tok={}\tcomplete={}\tprefix={}\tfeatures={}\tsketches={}\tconstraints={ncons}\toutcome={ho:016x}\tpart={hp:016x}",
                    out.editable(),
                    out.editable() && out.prefix == 0,
                    out.prefix,
                    feats.len(),
                    sk.len()
                );
                if let Some(d) = &dump {
                    std::fs::write(format!("{d}/{row}.json"), &oj).unwrap();
                }
                best.0 = best.0.min(t_imp);
                best.1 = best.1.min(t_hist);
            }
        }
        tot_a += best.0;
        tot_b += best.1;
        println!("{line}\tcpu_import={:.2}\tcpu_history={:.2}", best.0, best.1);
    }
    println!("TOTAL\tcpu_import={tot_a:.2}\tcpu_history={tot_b:.2}");
}
