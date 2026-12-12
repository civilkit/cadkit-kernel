//! NIST CTC 02 (public: the NIST MBE PMI validation and conformance test models), Fillet3 and Fillet4: Fillet3 rounds four
//! brackets that stand on drafted walls, all their edges in one fillet with the rest of the feature; Fillet4 follows it. Each
//! bracket's feet (a convex edge and two concave ones on a wall the convex edge is not square to) take the whole-chain build of
//! the concave rounds along the wall (`ck_ops::blend::mixed`, its volume and area checked against a swept estimate). The file
//! is not in the repository: `SW_CORPUS` names the samples folder (`nist_ctc_02/part.SLDPRT` in it); without it the test
//! passes and does nothing. It reads the whole history (about 10 minutes on the build machine), so it is not in the quick list.
//!
//! (Read on its own from the file's states, `one_step`, neither round builds: the file's drafted walls are its B-spline fits,
//! and Fillet3 stops on `centre diverged`, Fillet4 on a failed boolean, measured 8 Dec. The history read runs them on our own
//! solids.)

use ck_swedit::{oracle, rebuild_history, Tagged};

fn bytes() -> Option<Vec<u8>> {
    let dir = std::env::var("SW_CORPUS").unwrap_or_else(|_| format!("{}/../../corpus-local", env!("CARGO_MANIFEST_DIR")));
    std::fs::read(format!("{dir}/samples/nist_ctc_02/part.SLDPRT")).or_else(|_| std::fs::read(format!("{dir}/nist_ctc_02/part.SLDPRT"))).ok()
}

/// The history read from the file's states builds Fillet3 and Fillet4. Measured 8 Dec (the drafted bosses' B-spline fit
/// carries +73.5 mm3 from Draft8 on, Fillet1/2 are close): Fillet3 47130065.075 against the file's 47129591.629 (+473.4;
/// three brackets built whole, the fourth, at x < 0, by the ordinary builder, see `ck_ops::blend::mixed::towers_apart`; it
/// was +2373.8 with the brackets' tool faces left), Fillet4 adds 7078.062, as the file does (it did not build before:
/// `blendResultInvalid`). Since 10 Dec the read runs to the end, close (see the assertion).
#[test]
fn ctc_02_staged_read_builds_fillet3_and_fillet4() {
    let Some(bytes) = bytes() else { return };
    let imp = ck_sldprt::import_sldprt(&bytes).unwrap();
    let t = Tagged::from_import(&imp);
    let o = rebuild_history(&t);
    let stop = o.steps.get(o.prefix).map(|s| s.name.clone());
    eprintln!("ctc_02: exact {} close {} prefix {} stop {stop:?} fallback {:?} errors {:?}", o.exact(), o.close(), o.prefix, o.fallback, o.errors);
    assert!(o.errors.is_empty(), "{:?}", o.errors);
    // the whole read is close, not exact: it differs from the file's final solid only by the drafted bosses' B-spline fit
    // (+76.95 mm3, 1.63e-6, within `oracle::STATE_FIT` of the B-spline faces; measured 10 Dec, it stopped at prefix 42 on the
    // 1e-6 whole-body check before)
    assert!(o.close() && !o.exact(), "exact {} close {} prefix {} stop {stop:?} fallback {:?}", o.exact(), o.close(), o.prefix, o.fallback);
    // (a read that runs to the end keeps no per-step checks: the bodies after each step from one regeneration)
    let (snaps, _) = ck_swedit::prefix::snapshots(&o.features, &o.ranges).expect("snapshots");
    // (our volume after each round and the file's)
    let vols = |name: &str| -> (f64, f64) {
        let i = o.steps.iter().position(|s| s.name == name).unwrap_or_else(|| panic!("{name} step"));
        let b = snaps.get(i).and_then(|b| b.as_ref()).unwrap_or_else(|| panic!("{name}: no body"));
        let st = oracle::after(t.body, o.steps[i].sw_id).expect("the file's state after the round");
        let ours = ck_topo::mass::mass_props(b).volume;
        eprintln!("  {name}: ours {ours:.3}, the file's {:.3} ({:+.3})", st.volume(), ours - st.volume());
        (ours, st.volume())
    };
    let (f2, f2_file) = vols("Fillet2");
    let (f3, f3_file) = vols("Fillet3");
    let (f4, f4_file) = vols("Fillet4");
    // Fillet3 beyond what Fillet2 carried: +400 (the fourth bracket); it was +2300
    let over = (f3 - f3_file) - (f2 - f2_file);
    assert!((0.0..=450.0).contains(&over), "Fillet3 is {over:+.3} mm3 off the file beyond Fillet2's");
    // Fillet4 adds what the file's adds
    let (add, add_file) = (f4 - f3, f4_file - f3_file);
    assert!((add - add_file).abs() <= 0.01, "Fillet4 adds {add:.4} mm3, the file {add_file:.4}");
}
