//! STEP export (rs_paths: ck-io/src/step/write.rs) and import (parse.rs, read.rs).
pub mod parse;
pub mod read;
pub mod recog;
pub mod write;
pub use parse::ImportError;
pub use read::{read_step, read_step_plain, Imported, SolidRead};
pub use write::{
    try_write_step, try_write_step_with_meta, try_write_step_with_surfaces, write_step, write_step_signed_zeros,
    write_step_with_meta, StepExportMeta, StepOpts, StepWriter,
};

/// Do the points lie on the inner sheet (the lemon) of a spindle torus (tube radius `minor` at least the middle
/// radius `major`)? Most of them, by which sheet each is nearer; points on both (its poles on the axis, its
/// self-crossing) do not count.
///
/// Where the tube's radius from the axis `major + minor cos v` is negative (the lemon), the surface's normal by its
/// parameters, `S_u × S_v`, runs against the tube's outward direction `cos v (cos u x + sin u y) + sin v z` that
/// ck-geom takes for a torus's normal. A face on the lemon is written with `same_sense` turned, so that a reader who
/// takes the normal by the parameters (as ISO 10303-42 defines a surface's normal) sees the face facing out of the
/// solid, and read back turned again.
pub(crate) fn on_lemon_sheet(frame: &ck_geom::Frame, major: f64, minor: f64, pts: impl IntoIterator<Item = ck_geom::Vec3>) -> bool {
    if !(major > 0.0 && minor >= major) {
        return false;
    }
    let (mut lemon, mut apple) = (0usize, 0usize);
    for p in pts {
        let d = p - frame.o;
        let z = d.dot(frame.z);
        let rho = (d - frame.z * z).len();
        let off_apple = ((rho - major).hypot(z) - minor).abs();
        let off_lemon = ((rho + major).hypot(z) - minor).abs();
        if (off_apple - off_lemon).abs() <= 1e-9 * minor {
            continue;
        }
        if off_lemon < off_apple {
            lemon += 1;
        } else {
            apple += 1;
        }
    }
    lemon > apple
}
