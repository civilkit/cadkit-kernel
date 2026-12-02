//! The variable-radius fillets of NIST FTC 07 (`VarFillet1`, `VarFillet3`) read from the file's solid after each, on
//! the file's solid before it (`one_step`). The file is not in the repository: `SW_CORPUS` names the samples folder
//! (`nist_ftc_07/part.SLDPRT` in it); without it the test passes and does nothing.
//!
//! What is checked is the reading: one variable fillet, the smooth law, the edges, the radii fitted from the stored
//! strips (to 1e-4 mm), and the volume those numbers remove (the integral of the section area along each edge) against
//! the file's own volume change (3e-3: the end caps of these drafted edges are not normal to them). Whether the kernel
//! builds the read fillet on the file's solid is printed, not checked (a kernel matter: see the blend tests).

use ck_swedit::{one_step, Tagged};

fn removed(r0: f64, r1: f64, len: f64, phi: f64) -> f64 {
    let area = |r: f64| r * r * (1.0 / (phi / 2.0).tan() - (std::f64::consts::PI - phi) / 2.0);
    let n = 2000;
    (0..n)
        .map(|i| {
            let t = (i as f64 + 0.5) / n as f64;
            area(r0 + (r1 - r0) * t * t * (3.0 - 2.0 * t))
        })
        .sum::<f64>()
        * len
        / n as f64
}

#[test]
fn ftc07_variable_fillets() {
    let dir = std::env::var("SW_CORPUS").unwrap_or_else(|_| format!("{}/../../corpus-local", env!("CARGO_MANIFEST_DIR")));
    let Ok(bytes) = std::fs::read(format!("{dir}/nist_ftc_07/part.SLDPRT")) else { return };
    let imp = ck_sldprt::import_sldprt(&bytes).unwrap();
    let t = Tagged::from_import(&imp);
    // (name, edges, radii, edge length, angle between the faces inside the material)
    let cases = [("VarFillet1", 4, (12.899511f64, 12.7f64), 11.43348, std::f64::consts::FRAC_PI_2), ("VarFillet3", 8, (7.12216, 7.2136), 2.64349, 0.75 * std::f64::consts::PI)];
    for (name, n_edges, radii, len, phi) in cases {
        let s = one_step(&t, name).unwrap_or_else(|e| panic!("{name}: {e}"));
        assert_eq!(s.feats.len(), 1, "{name}: {:?}", s.feats);
        let f = &s.feats[0];
        assert_eq!(f.get_str("filletType"), Some("variable"), "{name}");
        assert_eq!(f.get_str("radiusLaw"), Some("smooth"), "{name}");
        let edges = f.get("edges").and_then(|a| a.as_arr()).unwrap();
        assert_eq!(edges.len(), n_edges, "{name}");
        let mut removed_total = 0.0;
        for e in edges {
            let r = e.get("radii").and_then(|r| r.as_f64_vec()).unwrap();
            let (lo, hi) = (r[0].min(r[1]), r[0].max(r[1]));
            assert!((lo - radii.0.min(radii.1)).abs() < 1e-4 && (hi - radii.0.max(radii.1)).abs() < 1e-4, "{name}: radii {r:?}");
            removed_total += removed(r[0], r[1], len, phi);
        }
        let file = s.before.0 - s.file.0;
        assert!((removed_total - file).abs() <= 3e-3 * file, "{name}: the read fillet removes {removed_total:.3} mm3, the file {file:.3}");
        eprintln!("{name}: read removes {removed_total:.3} (file {file:.3}); the kernel's build: {:?} same {} errors {:?}", s.ours.map(|o| s.before.0 - o.0), s.same, s.errors);
    }
}
