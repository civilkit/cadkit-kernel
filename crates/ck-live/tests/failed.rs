//! Samples in which a feature failed.
mod part;
use ck_live::Path;
use part::*;

#[test]
fn a_feature_lost_on_two_samples_may_be_there_between_them() {
    let make = |s: f64, block: bool| {
        let mut f = vec![sketch("F1", "top", &PLATE, &[(0.0, 0.0, 6.0 + s)]), extrude("F2", "add", "F1", 20.0)];
        if block {
            f.extend([sketch("F3", "top", &[(12.0, -5.0), (20.0, -5.0), (20.0, 5.0), (12.0, 5.0)], &[]), extrude("F4", "add", "F3", 30.0)]);
        }
        build(&f.join(","))
    };
    let mut p = Path::default();
    p.add(0.0, make(0.0, true), "F9:old;");
    for s in [0.4, 0.55, 0.7, 0.8] {
        p.add(s, make(s, false), "F9:old;F4:booleanFailed;");
    }
    for s in [0.5, 0.6, 0.75] {
        let f = p.frame(s, false, None, false);
        assert_eq!((f.proven, f.why, p.would_prove(s)), (false, Some("a feature failed here"), false));
    }
    // an error the part has at rest is part of it
    let mut p = Path::default();
    [0.0, 0.4, 0.55, 0.7, 1.0].iter().for_each(|&s| { p.add(s, make(s, false), "F4:booleanFailed;"); });
    assert!(p.frame(0.5, false, None, false).proven);
}
