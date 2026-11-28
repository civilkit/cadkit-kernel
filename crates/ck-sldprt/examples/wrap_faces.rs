//! Faces whose boundary has one loop winding a closed B-spline direction and no partner (see `ck_topo::mass::undefined_wrapping_region`),
//! per imported part. Native diagnostics, read only.
//!
//!     cargo run --profile fast -p ck-sldprt --example wrap_faces -- <file.sldprt> [...]
fn main() {
    let (mut parts, mut hit_parts, mut hit_faces) = (0, 0, 0);
    for a in std::env::args().skip(1) {
        let Ok(bytes) = std::fs::read(&a) else { continue };
        let Ok(imp) = ck_sldprt::import_sldprt(&bytes) else { continue };
        parts += 1;
        let b = &imp.body;
        let n = b.face_ids().filter(|&f| ck_topo::mass::undefined_wrapping_region(b, f)).count();
        if n > 0 {
            hit_parts += 1;
            hit_faces += n;
            println!("{n} face(s): {}", std::path::Path::new(&a).file_name().unwrap().to_string_lossy());
        }
    }
    println!("{parts} parts imported, {hit_parts} with such faces, {hit_faces} faces");
}
