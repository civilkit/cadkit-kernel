//! CPU seconds of each stage of a native part-file import (read, sort, tessellate, the STEP write and importStep read the app
//! keeps the solid as), per file given; `SCALE=k` repeats the file's bodies k times to see how each stage grows:
//!
//!     cargo run --profile fast -p ck-model --example import_stages -- <file>...
fn cpu() -> f64 {
    extern "C" {
        fn getrusage(who: i32, usage: *mut [i64; 18]) -> i32;
    }
    let mut r = [0i64; 18];
    unsafe { getrusage(0, &mut r) };
    r[0] as f64 + r[1] as f64 * 1e-6
}

fn main() {
    for a in std::env::args().skip(1) {
        let bytes = std::fs::read(&a).unwrap();
        let t = cpu();
        let imp = match ck_sldprt::import_sldprt(&bytes) {
            Ok(i) => i,
            Err(e) => {
                println!("{a}: ERR {}", e.code);
                continue;
            }
        };
        let t_read = cpu() - t;
        // SCALE=k: the file's bodies k times over (copies in place, each its own part), to see how the stages grow
        let k: usize = std::env::var("SCALE").ok().and_then(|v| v.parse().ok()).unwrap_or(1);
        let (mut body, mut parts_in, mut names) = (imp.body.clone(), imp.parts.clone(), imp.part_names.clone());
        for _ in 1..k {
            let off = body.faces.len() as u32;
            body.append(&imp.body);
            for p in &imp.parts {
                let mut q = p.clone();
                q.faces.iter_mut().for_each(|f| f.0 += off);
                parts_in.push(q);
            }
            names.extend(imp.part_names.iter().cloned());
        }
        let (faces, parts) = (body.num_faces(), parts_in.len());
        let t = cpu();
        let s = ck_model::features::import_body::sort_sldprt_named(body, &parts_in, &names, "import", None);
        let t_sort = cpu() - t;
        let t = cpu();
        let _m = ck_tess::mesh::tessellate(&s.solid);
        for (_, sb) in &s.surfaces {
            let _ = ck_tess::mesh::tessellate(sb);
        }
        let t_tess = cpu() - t;
        // the app then keeps the solid as STEP text and rebuilds it with importStep (heal on)
        let t = cpu();
        let step = ck_io::step::write::write_step(&s.solid, "part", &ck_io::step::write::StepOpts { unix_ms: 0.0 });
        let t_write = cpu() - t;
        let t = cpu();
        let back = ck_model::features::import_step::read_parts("F1", &step, true).map(|r| r.sorted.solid.num_faces());
        let t_step = cpu() - t;
        println!("{a}: faces {faces} parts {parts} read {t_read:.2}s sort {t_sort:.2}s tess {t_tess:.2}s stepWrite {t_write:.2}s stepRead+heal {t_step:.2}s ({:?} faces)", back.ok());
    }
}
