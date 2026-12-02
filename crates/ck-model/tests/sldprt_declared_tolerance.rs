//! Part files that declare tolerant edges beyond the default cap import as solids, judged against the largest
//! tolerance the file itself declares (read from the file's own records, capped by `DECLARED_TOL_LIMIT_MM`).
//!
//! These tests run over local part files that are not in the repository. `SLDPRT_PARTS` names the folder; each test
//! reads the file whose name contains the text in its own variable (`SLDPRT_PART_TOLERANT_EDGES`,
//! `SLDPRT_PART_OFFSET_SP_CURVES`, `SLDPRT_PART_CLOSED_CURVE_EDGE`). Without them a test prints a `skipped:` line
//! and returns. The rule itself is covered without files by the unit tests in `ck-sldprt` (`declared_tol_of`).

use std::path::PathBuf;

/// The bytes of the local file named by `var` in the folder `SLDPRT_PARTS`, or `None` after saying the test is skipped.
fn find(var: &str) -> Option<Vec<u8>> {
    let (Some(dir), Ok(stem)) = (std::env::var("SLDPRT_PARTS").ok().map(PathBuf::from), std::env::var(var)) else {
        eprintln!("skipped: set SLDPRT_PARTS (a folder of part files) and {var} (part of the file name) to run this test");
        return None;
    };
    let stem = stem.to_ascii_lowercase();
    for e in std::fs::read_dir(&dir).ok()?.flatten() {
        let n = e.file_name().to_string_lossy().to_ascii_lowercase();
        if n.contains(&stem) && n.ends_with(".sldprt") {
            return std::fs::read(e.path()).ok();
        }
    }
    eprintln!("skipped: no .sldprt file matching {var} in SLDPRT_PARTS");
    None
}

/// Four edges of the part are tolerant at figures between 0.06 and 0.07 mm, beyond the default cap.
#[test]
fn declared_tolerant_edges_beyond_the_cap_make_a_solid() {
    let Some(bytes) = find("SLDPRT_PART_TOLERANT_EDGES") else { return };
    let imp = ck_sldprt::import_sldprt(&bytes).unwrap();
    let sorted = ck_model::features::import_body::sort_sldprt(imp.body, &imp.parts, "import", None);
    assert!(sorted.surfaces.is_empty(), "{:?}", sorted.parts);
    assert_eq!(sorted.solid.num_faces(), 190);
    let vol = ck_topo::mass::mass_props(&sorted.solid).volume;
    assert!((vol - 789848.511).abs() < 0.01, "volume {vol}");
}

/// SP-curves on offset surfaces take their length unit from the base surface (they missed their vertices by metres of
/// scale before): fewer faces of the part are left out (214 of 409 before, 201 now).
#[test]
fn sp_curves_on_offset_surfaces_use_the_base_unit() {
    let Some(bytes) = find("SLDPRT_PART_OFFSET_SP_CURVES") else { return };
    let imp = ck_sldprt::import_sldprt(&bytes).unwrap();
    let refused: usize = imp.parts.iter().map(|p| p.refused.len()).sum();
    assert!(refused <= 205, "{refused} faces left out");
}

/// An edge of a closed intersection curve that runs the long way round, over the curve's closing point, is that arc and
/// not the arc between its vertices (two tube cuts lost their top halves, so the faces had no region).
#[test]
fn an_edge_over_the_closing_point_of_a_closed_curve_runs_that_way() {
    let Some(bytes) = find("SLDPRT_PART_CLOSED_CURVE_EDGE") else { return };
    let imp = ck_sldprt::import_sldprt(&bytes).unwrap();
    let file = imp.sw_mass.as_ref().map(|m| m.volume_m3 * 1e9);
    let sorted = ck_model::features::import_body::sort_sldprt(imp.body, &imp.parts, "import", None);
    assert!(sorted.surfaces.is_empty(), "{:?}", sorted.parts);
    assert_eq!(sorted.solid.num_faces(), 69);
    let vol = ck_topo::mass::mass_props(&sorted.solid).volume;
    assert!((vol - 1745.894).abs() < 0.01, "volume {vol} (file {file:?})");
    if let Some(f) = file.filter(|f| *f > 0.0) {
        assert!((vol - f).abs() / f < 0.005, "volume {vol} vs file {f}");
    }
}
