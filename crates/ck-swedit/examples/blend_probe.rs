//! A fillet run straight on a body (kernel probe): the body as `ck_topo::codec` bytes, the fillet feature as the JSON the
//! history reader writes (`one_step` with `ONE_STEP_DUMP=<dir>` writes both). Prints the result's volume, faces and
//! validator issues, or the refusal.
//!
//!     cargo run --profile fast -p ck-swedit --example blend_probe -- <body.ckb> <feats.json> [edge index ...]
//!
//! With edge indices only those edges of the selection are filleted. `FACES=1` lists the faces of the selected edges
//! with their surfaces; `OUT=<path>` writes the result (codec bytes).
use ck_geom::Vec3;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let b = ck_topo::codec::decode(&std::fs::read(&args[0]).expect("read body")).expect("decode body");
    let js = ck_json::parse(&std::fs::read_to_string(&args[1]).expect("read feats")).expect("json");
    let ck_json::Json::Arr(fs) = js else { panic!("feats: not an array") };
    let f = fs.iter().find(|f| f.get("type").and_then(|t| t.as_str()) == Some("fillet")).expect("no fillet feature");
    let r = f.get("radius").and_then(|x| x.as_f64()).expect("radius");
    let Some(ck_json::Json::Arr(es)) = f.get("edges") else { panic!("edges") };
    let mut edges: Vec<(String, String, Vec3)> = vec![];
    for e in es {
        let Some(ck_json::Json::Arr(fc)) = e.get("faces") else { continue };
        let Some(ck_json::Json::Arr(at)) = e.get("at") else { continue };
        let at: Vec<f64> = at.iter().filter_map(|x| x.as_f64()).collect();
        edges.push((fc[0].as_str().unwrap().to_string(), fc[1].as_str().unwrap().to_string(), Vec3::new(at[0], at[1], at[2])));
    }
    let pick: Vec<usize> = args[2..].iter().filter_map(|a| a.parse().ok()).collect();
    if !pick.is_empty() {
        edges = pick.iter().map(|&i| edges[i].clone()).collect();
    }
    if std::env::var("FACES").is_ok() {
        let mut seen: Vec<String> = vec![];
        for (i, (fa, fb, at)) in edges.iter().enumerate() {
            println!("edge {i}: {fa} / {fb} at ({:.3}, {:.3}, {:.3})", at.x, at.y, at.z);
            for n in [fa, fb] {
                if seen.contains(n) {
                    continue;
                }
                seen.push(n.clone());
                if let Some(fid) = b.find_face(n) {
                    println!("    {n}: {:?}", b.face(fid).surface);
                }
            }
        }
    }
    let mp0 = ck_topo::mass::mass_props(&b);
    let t = std::time::Instant::now();
    let res = ck_ops::blend::fillet(&b, &edges, r, "F2", 1e-6);
    let dt = t.elapsed().as_secs_f64();
    match res {
        Ok(out) => {
            let mp = ck_topo::mass::mass_props(&out);
            let issues = ck_check::validate(&out, 1e-6);
            println!("built in {dt:.2}s: volume {:.6} (delta {:.6}) faces {} (before {}) issues {}", mp.volume, mp.volume - mp0.volume, out.num_faces(), b.num_faces(), issues.len());
            if std::env::var("BLEND_FACES").is_ok() {
                for fid in out.face_ids() {
                    let n = out.face_id_str(fid);
                    if n.starts_with("F2.") {
                        let a = ck_topo::mass::faces_moments(&out, &[fid], Vec3::ZERO).area.abs();
                        println!("  {n} area {a:.4} {}", format!("{:?}", out.face(fid).surface).chars().take(160).collect::<String>());
                    }
                }
            }
            if let Ok(p) = std::env::var("OUT") {
                let _ = std::fs::write(p, ck_topo::codec::encode(&out));
            }
        }
        Err(e) => println!("refused in {dt:.2}s: {} {:?} {:?}", e.code, e.detail, e.params),
    }
}
