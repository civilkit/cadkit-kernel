//! Faces whose boundary has one loop winding a closed B-spline direction and no partner (see `ck_topo::mass::undefined_wrapping_region`),
//! per STEP file. Native diagnostics, read only.
//!
//!     cargo run --profile fast -p ck-io --example wrap_faces_step -- <file.step> [...]
fn main() {
    let (mut parts, mut hit_parts, mut hit_faces) = (0, 0, 0);
    for a in std::env::args().skip(1) {
        let Ok(text) = std::fs::read_to_string(&a) else { continue };
        let Ok(imp) = ck_io::step::read::read_step(&text) else { continue };
        parts += 1;
        let b = &imp.body;
        let n = b.face_ids().filter(|&f| ck_topo::mass::undefined_wrapping_region(b, f)).count();
        if n > 0 {
            hit_parts += 1;
            hit_faces += n;
            println!("{n} face(s): {a}");
        }
    }
    println!("{parts} files read, {hit_parts} with such faces, {hit_faces} faces");
}
