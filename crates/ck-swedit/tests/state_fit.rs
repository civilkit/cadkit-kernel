//! The history's step check (`ck_swedit::oracle::mass_verdict`): a step whose rebuilt body has the volume of the file's solid
//! after it to 1e-6 is exact; one that agrees only within the file's own fit of that solid's free-form faces
//! (`STATE_FIT` mm times the area of its B-spline faces) is close; anything further off, or with the centre of mass
//! elsewhere, differs. Numbers only (no file): a solid of the size of NIST CTC 02 (4.7e7 mm3).

use ck_swedit::oracle::{mass_verdict, MassMatch, STATE_FIT};

const VOLUME: f64 = 4.7e7;
/// B-spline faces of the state (mm2): their fit allows 3e-3 * 3e4 = 90 mm3 on top of 47 mm3 (1e-6 of the volume).
const FREEFORM: f64 = 3.0e4;

#[test]
fn an_exact_match_is_exact() {
    assert_eq!(mass_verdict(0.0, VOLUME, FREEFORM, 0.0), MassMatch::Exact);
    assert_eq!(mass_verdict(-40.0, VOLUME, FREEFORM, 1e-6), MassMatch::Exact);
    assert_eq!(mass_verdict(40.0, VOLUME, 0.0, 0.0), MassMatch::Exact);
}

#[test]
fn a_volume_within_the_fit_of_the_free_form_faces_is_close() {
    // CTC 02 after Draft7/8: the rebuilt drafts are exact, the file's B-spline walls lie inside them, 73 mm3 in all
    assert_eq!(mass_verdict(73.0, VOLUME, FREEFORM, 0.0), MassMatch::Close);
    assert_eq!(mass_verdict(-73.0, VOLUME, FREEFORM, 0.0), MassMatch::Close);
    let edge = 1e-6 * VOLUME + STATE_FIT * FREEFORM;
    assert_eq!(mass_verdict(edge * 0.999, VOLUME, FREEFORM, 0.0), MassMatch::Close);
}

#[test]
fn a_real_mismatch_still_fails() {
    // the same 73 mm3 with no free-form face on the state: nothing of the file's fitting to allow for
    assert_eq!(mass_verdict(73.0, VOLUME, 0.0, 0.0), MassMatch::Differs);
    // well past the fit (CTC 02 Fillet3's pocket corners: 2373 mm3 over)
    assert_eq!(mass_verdict(2373.0, VOLUME, FREEFORM, 0.0), MassMatch::Differs);
    let edge = 1e-6 * VOLUME + STATE_FIT * FREEFORM;
    assert_eq!(mass_verdict(edge * 1.001, VOLUME, FREEFORM, 0.0), MassMatch::Differs);
    // the volume agrees but the centre of mass does not (a feature on the wrong side of a symmetric part)
    assert_eq!(mass_verdict(0.0, VOLUME, FREEFORM, 1.0), MassMatch::Differs);
    assert_eq!(mass_verdict(73.0, VOLUME, FREEFORM, 1.0), MassMatch::Differs);
    // not a number is no match
    assert_eq!(mass_verdict(f64::NAN, VOLUME, FREEFORM, 0.0), MassMatch::Differs);
    assert_eq!(mass_verdict(0.0, VOLUME, FREEFORM, f64::NAN), MassMatch::Differs);
}
