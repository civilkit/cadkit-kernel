//! Two NIST part files used to import as surface bodies because the reader left faces out: spline blend faces whose
//! spine is a half circle (the arc between the blend limits was taken as the complement, so the face corners were
//! off the surface) and faces on self-intersecting (apple) tori. Runs over the local corpus (`SW_CORPUS`, default
//! `corpus-local` at the workspace root); passes without it.

use std::path::PathBuf;

fn find(name: &str) -> Option<Vec<u8>> {
    let root = std::env::var("SW_CORPUS").map(PathBuf::from).unwrap_or_else(|_| PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../corpus-local"));
    for d in [root.join(name), root.join("samples").join(name)] {
        if let Ok(rd) = std::fs::read_dir(&d) {
            for e in rd.flatten() {
                if e.path().extension().map_or(false, |x| x.eq_ignore_ascii_case("sldprt")) {
                    return std::fs::read(e.path()).ok();
                }
            }
        }
    }
    None
}

fn issues(bytes: &[u8]) -> (ck_sldprt::SldprtImport, Vec<&'static str>) {
    let imp = ck_sldprt::import_sldprt(bytes).unwrap();
    let mut body = imp.body.clone();
    ck_topo::region::rebuild_lumps(&mut body);
    ck_heal::heal_with(&mut body, &ck_heal::tolerant_only());
    let codes = ck_check::validate_cap(&body, 1e-6, ck_check::DEFAULT_TOL_CAP).iter().map(|i| i.code).collect();
    (imp, codes)
}

#[test]
fn half_circle_blend_spine_gives_a_solid() {
    let Some(b) = find("nist_ftc_07") else { return };
    let (imp, codes) = issues(&b);
    assert!(imp.parts.iter().all(|p| p.refused.is_empty()), "faces left out: {:?}", imp.parts.iter().flat_map(|p| p.refused.iter().map(|r| r.0)).collect::<Vec<_>>());
    assert_eq!(imp.body.num_faces(), 272);
    assert!(codes.is_empty(), "{codes:?}");
    let sorted = ck_model::features::import_body::sort_sldprt(imp.body, &imp.parts, "import", None);
    assert!(sorted.surfaces.is_empty() && sorted.solid.num_faces() == 272);
    let vol = ck_topo::mass::mass_props(&sorted.solid).volume;
    let file = imp.sw_mass.unwrap().volume_m3 * 1e9;
    assert!((vol - file).abs() / file < 0.005, "volume {vol} vs file {file}");
}

#[test]
fn apple_torus_faces_are_read_and_the_shells_close() {
    let Some(b) = find("nist_ctc_02") else { return };
    let (imp, codes) = issues(&b);
    assert!(imp.parts.iter().all(|p| p.refused.is_empty()));
    assert_eq!(imp.body.num_faces(), 488);
    assert!(!codes.contains(&"SHELL_OPEN"), "{codes:?}");
}

/// CTC 02 through our STEP export and back. Two of its faces are bands round a B-spline tube that is closed but not
/// periodic (an extruded ellipse stored as one clamped patch), each one loop with a seam edge in the body. The export
/// wrote each band as two bounds with no seam, the bounds' vertices away from the surface's seam, and the reader could
/// not place them: the read-back volume was 1.9 % too large, two edges lay 239 mm off their faces, and the app's STEP
/// import made a surface body of all 488 faces. The volume must survive within 1e-6 and the import must give a solid.
#[test]
fn ctc02_step_round_trip_keeps_the_volume_and_the_solid() {
    let Some(b) = find("nist_ctc_02") else { return };
    let imp = ck_sldprt::import_sldprt(&b).unwrap();
    let v0 = ck_topo::mass::mass_props(&imp.body).volume;
    let text = ck_io::step::write_step(&imp.body, "ctc02", &ck_io::step::StepOpts::default());
    let r = ck_io::step::read_step(&text).unwrap();
    assert!(r.parts.iter().all(|p| p.refused.is_empty() && p.error.is_none()));
    assert_eq!(r.body.num_faces(), 488);
    let v1 = ck_topo::mass::mass_props(&r.body).volume;
    assert!((v1 - v0).abs() <= 1e-6 * v0, "volume {v0} -> {v1} (rel {:e})", (v1 - v0).abs() / v0);
    let issues: Vec<_> = ck_check::validate(&r.body, 1e-6).into_iter().map(|i| i.code).collect();
    assert!(!issues.contains(&"EDGE_OFF_SURFACE") && !issues.contains(&"FACE_REGION_UNDEFINED"), "{issues:?}");
    for heal in [false, true] {
        let ro = ck_model::features::import_step::read_parts("F1", &text, heal).unwrap();
        let s = &ro.sorted;
        assert!(s.surfaces.is_empty(), "heal {heal}: {} surface bodies", s.surfaces.len());
        assert_eq!(s.solid.num_faces(), 488, "heal {heal}");
        let v = ck_topo::mass::mass_props(&s.solid).volume;
        assert!((v - v0).abs() <= 1e-6 * v0, "heal {heal}: volume {v0} -> {v}");
    }
}
