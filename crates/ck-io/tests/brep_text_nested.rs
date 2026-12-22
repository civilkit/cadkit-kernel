//! A crafted shape list must be refused or read at once, not walked 2^depth times (critic 2026-11-29 M1).
//!
//! The bound is the reader's own count of shape visits (deterministic), not the wall clock: a time limit measured the load
//! of the test machine as much as the walk.
use ck_io::brep_text::build::{last_visits, MAX_VISITS};
use ck_io::brep_text::read_brep;
use std::time::Instant;

const HEAD: &str = "CASCADE Topology V1, (c) Matra-Datavision\n";

/// `n` compounds, each listing the one before it twice. `shifted` gives the second listing its own placement
/// (a translation of 2^k), so that no two paths meet at the same (shape, placement).
fn nested(n: usize, shifted: bool) -> String {
    let total = n + 1;
    let nloc = if shifted { n } else { 0 };
    let mut s = String::from(HEAD);
    s.push_str(&format!("Locations {nloc}\n"));
    for k in 0..nloc {
        s.push_str(&format!("1\n1 0 0 {}\n0 1 0 0\n0 0 1 0\n", 2f64.powi(k as i32)));
    }
    s.push_str("Curve2ds 0\nCurves 0\nPolygon3D 0\nPolygonOnTriangulations 0\nSurfaces 0\nTriangulations 0\n\nTShapes ");
    s.push_str(&total.to_string());
    s.push_str("\nVe\n 1e-7\n0 0 0\n0 0\n\n0101101\n*\n");
    for k in 1..=n {
        let back = total - (k - 1);
        let l2 = if shifted { k } else { 0 };
        s.push_str(&format!("Co\n\n1100000\n+{back} 0 +{back} {l2} *\n"));
    }
    s.push_str("\n+1 0 0\n");
    s
}

/// Reads the file; returns the error code (if any) and the visits of the two walks.
fn timed(n: usize, shifted: bool) -> (Option<String>, [usize; 2]) {
    let t = Instant::now();
    let r = read_brep(&nested(n, shifted));
    let dt = t.elapsed();
    let visits = last_visits();
    eprintln!("n={n} shifted={shifted}: visits {visits:?}, {dt:?}");
    // only a hang guard: the visit counts below are the real bound (1 s took up to 1.1 s on a loaded box)
    assert!(dt.as_secs() < 30, "n={n} shifted={shifted} took {dt:?}");
    (r.err().map(|e| e.code.to_string()), visits)
}

#[test]
fn nested_compounds_listing_the_previous_one_twice_finish_fast() {
    // same placement twice: the second listing adds nothing, so the file reads (no solid in it) at once
    let n = 60;
    let (code, visits) = timed(n, false);
    assert_eq!(code.as_deref(), Some("noSolid"), "{code:?}");
    // each compound is walked once and its second listing stops at once: a few visits per level, in both walks
    for v in visits {
        assert!(v > n && v <= 3 * (n + 1), "visits {visits:?} for {n} levels");
    }
}

#[test]
fn nested_compounds_with_distinct_placements_hit_the_visit_cap() {
    for n in [20, 40, 60] {
        let (code, visits) = timed(n, true);
        assert_eq!(code.as_deref(), Some("badEntity"), "n={n}: {code:?}");
        // the numbering walk (the first) stops just past the cap, and the parts walk is not reached
        assert_eq!(visits, [MAX_VISITS + 1, 0], "n={n}");
    }
}
