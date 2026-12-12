//! Time the STEP reader on files: `cargo run --profile fast -p ck-io --example step_time -- a.step [b.step ...]`.
//! Prints parse / read_step / read_step_plain wall times and a fingerprint of the result (faces, edges, vertices,
//! area, volume, validation issues per part) so two builds can be compared for identical output.
use std::time::Instant;

fn main() {
    for path in std::env::args().skip(1) {
        let text = match std::fs::read_to_string(&path) {
            Ok(t) => t,
            Err(e) => {
                println!("{path}: {e}");
                continue;
            }
        };
        let t = Instant::now();
        let f = ck_io::step::parse::parse(&text);
        let tp = t.elapsed().as_secs_f64();
        drop(f);
        let t = Instant::now();
        let r = ck_io::step::read_step(&text);
        let tr = t.elapsed().as_secs_f64();
        let fp = match &r {
            Ok(i) => fingerprint(i),
            Err(e) => format!("error {e:?}"),
        };
        println!("{path}\n  parse {tp:.3}s  read_step {tr:.3}s\n  {fp}");
        if let (Ok(i), Ok(_)) = (&r, std::env::var("STEP_TIME_FACES")) {
            let b = &i.body;
            let mut rows: Vec<(f64, String)> = vec![];
            let tt = Instant::now();
            for f in b.face_ids() {
                let t = Instant::now();
                let fs: Vec<_> = vec![f];
                let v = ck_topo::mass::signed_volume(b, &fs);
                let s = &b.face(f).surface;
                let kind = match s {
                    ck_geom::surface::Surface::Offset { base, .. } => format!("Offset({})", kind_of(base)),
                    s => kind_of(s),
                };
                rows.push((t.elapsed().as_secs_f64(), format!("{f:?} {kind} vol {v:.6e}")));
            }
            println!("  signed_volume over faces {:.3}s", tt.elapsed().as_secs_f64());
            rows.sort_by(|a, b| b.0.total_cmp(&a.0));
            for (t, s) in rows.iter().take(15) {
                println!("    {t:.3}s {s}");
            }
            let mut by: std::collections::BTreeMap<String, (usize, f64)> = Default::default();
            for (t, s) in &rows {
                let k = s.split_whitespace().nth(1).unwrap_or("").to_string();
                let e = by.entry(k).or_default();
                e.0 += 1;
                e.1 += t;
            }
            for (k, (n, t)) in by {
                println!("    {k}: {n} faces {t:.3}s");
            }
        }
        if std::env::var("STEP_TIME_PLAIN").is_ok() {
            let t = Instant::now();
            let p = ck_io::step::read_step_plain(&text);
            let tq = t.elapsed().as_secs_f64();
            println!("  read_step_plain {tq:.3}s  {}", p.as_ref().map(fingerprint).unwrap_or_else(|e| format!("error {e:?}")));
        }
    }
}

fn fingerprint(i: &ck_io::step::Imported) -> String {
    let b = &i.body;
    let m = ck_topo::mass::mass_props(b);
    let issues = ck_check::validate(b, 1e-6).len();
    let parts: Vec<String> = i.parts.iter().map(|p| format!("{}/{}r{}", p.faces.len(), p.faces_total, p.refused.len())).collect();
    let digest = {
        use std::hash::{Hash, Hasher};
        let mut h = std::collections::hash_map::DefaultHasher::new();
        format!("{:?}", b).hash(&mut h);
        for p in &i.parts {
            let mut fc: Vec<_> = p.face_colors.iter().collect();
            fc.sort_by_key(|x| x.0);
            format!("{} {:?} {:?} {:?} {} {:?} {:?} {:?} {:?} {}", p.entity, p.name, p.color, fc, p.faces_total, p.faces, p.refused, p.refused_surfaces, p.error, p.surface_model).hash(&mut h);
        }
        format!("{:?} {:?} {:?}", i.warnings, i.solids, i.length_scale).hash(&mut h);
        h.finish()
    };
    format!(
        "digest {digest:016x} vol {:?} area {:?} solids {} faces {} edges {} verts {} issues {} warnings {} parts [{}] scale {}",
        m.volume,
        m.area,
        i.solids,
        b.num_faces(),
        b.edge_ids().count(),
        b.vertex_ids().count(),
        issues,
        i.warnings.len(),
        parts.join(" "),
        i.length_scale
    )
}

fn kind_of(s: &ck_geom::surface::Surface) -> String {
    let d = format!("{s:?}");
    d.split(|c: char| !c.is_alphanumeric()).next().unwrap_or("").to_string()
}
