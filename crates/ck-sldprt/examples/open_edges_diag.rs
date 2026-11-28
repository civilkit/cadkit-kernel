//! Which faces own the open mesh edges of an imported part, with the validate settings (crack, q) and without a crack tolerance:
//!
//!     cargo run --profile fast -p ck-sldprt --example open_edges_diag -- <file.sldprt> [face names, as in F545 ...]
use ck_geom::surface::Surface;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let imp = ck_sldprt::import_sldprt(&std::fs::read(&args[0]).unwrap()).unwrap();
    let b = &imp.body;
    let ids: Vec<_> = b.face_ids().collect();
    let mut m = ck_tess::mesh::tessellate(b).mesh;
    // LOAD=<prefix>: replace the mesh by raw f32 positions (<prefix>.pos) and i32 tri_face (<prefix>.tf), e.g. dumped from the wasm
    if let Ok(d) = std::env::var("LOAD") {
        m.positions = std::fs::read(format!("{d}.pos")).unwrap().chunks(4).map(|c| f32::from_le_bytes(c.try_into().unwrap())).collect();
        m.tri_face = std::fs::read(format!("{d}.tf")).unwrap().chunks(4).map(|c| i32::from_le_bytes(c.try_into().unwrap())).collect();
    }
    if let Ok(d) = std::env::var("DUMP") {
        let pb: Vec<u8> = m.positions.iter().flat_map(|x| x.to_le_bytes()).collect();
        let tb: Vec<u8> = m.tri_face.iter().flat_map(|x| x.to_le_bytes()).collect();
        std::fs::write(format!("{d}.pos"), pb).unwrap();
        std::fs::write(format!("{d}.tf"), tb).unwrap();
    }
    let hi = m.positions.iter().fold(0.0f64, |a, &x| a.max((x as f64).abs()));
    let q = (hi * 1e-5).max(1e-4);
    let crack = (hi * 2e-3).max(0.01);
    println!("faces {} tris {} hi {hi:.3} q {q:.2e} crack {crack:.2e}", ids.len(), m.tri_face.len());
    {
        // list the single-triangle edges (strict welding) with their positions
        let mut cnt: std::collections::HashMap<([i64; 3], [i64; 3]), (usize, i32)> = Default::default();
        let k = |p: &[f32]| [(p[0] as f64 / q).round() as i64, (p[1] as f64 / q).round() as i64, (p[2] as f64 / q).round() as i64];
        for t in 0..m.tri_face.len() {
            let p = &m.positions[9 * t..9 * t + 9];
            for e in 0..3 {
                let (a, bb) = (k(&p[3 * e..3 * e + 3]), k(&p[3 * ((e + 1) % 3)..3 * ((e + 1) % 3) + 3]));
                if a == bb { continue; }
                let key = if a < bb { (a, bb) } else { (bb, a) };
                let en = cnt.entry(key).or_insert((0, m.tri_face[t]));
                en.0 += 1;
            }
        }
        for ((a, bb), (n, f)) in &cnt {
            if *n == 1 { println!("single-use edge face {} {:?} -> {:?}", b.face_id_str(ids[*f as usize]), a.map(|x| x as f64 * q), bb.map(|x| x as f64 * q)); }
        }
    }
    for (label, c) in [("strict", 0.0), ("crack", crack)] {
        let (n, fs, forgiven) = ck_check::tessellation::open_mesh_edges_detail(&m.positions, &m.tri_face, q, c, None);
        let names: Vec<String> = fs.iter().map(|&i| format!("{}[{}]", b.face_id_str(ids[i as usize]), i)).collect();
        println!("{label} (no adjacency): open {n} faces {names:?} forgiven {} maxgap {:.3e}", forgiven.len(), forgiven.iter().fold(0.0f64, |a, e| a.max(e.1)));
    }
    let ctl = ck_check::Ctl::unlimited();
    let (iss, notes) = ck_check::tessellation::check_mesh_ctl_notes(b, &m.positions, &m.tri_face, &m.failed, &m.failed_why, &ctl);
    for i in &iss { println!("ISSUE {} {} {}", i.code, i.entity, i.detail); }
    for n in &notes { println!("NOTE {n}"); }
    for want in &args[1..] {
        for (i, &f) in ids.iter().enumerate() {
            if b.face_id_str(f) != format!("sldprt.{want}") { continue; }
            let fc = b.face(f);
            let nt = m.tri_face.iter().filter(|&&t| t as usize == i).count();
            println!("face {want} idx {i}: {} sense {} periods {:?} loops {} tris {nt}", fc.surface.kind(), fc.sense, fc.surface.periods(), fc.loops.len());
            if let Surface::BSpline(bs) = &fc.surface { println!("  bspline {}x{} deg {} {} rational {}", bs.nu, bs.nv, bs.deg_u, bs.deg_v, bs.weights.is_some()); }
            if let Some(w) = m.notes.iter().find(|(k, _)| *k == i) { println!("  tess note: {}", w.1); }
        }
    }
}
