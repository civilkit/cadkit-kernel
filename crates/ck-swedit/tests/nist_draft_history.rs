//! History read-back of the NIST PMI test cases (public: the NIST MBE PMI validation and conformance test models,
//! CTC / FTC) whose drafts and mirrors used to stop the rebuild. The files are not in the repository: `SW_CORPUS` names
//! the corpus directory (default `corpus-local` at the workspace root); without a file the test passes and does nothing.

use ck_swedit::{rebuild_history, Outcome, Status, Tagged};
use std::path::{Path, PathBuf};

fn find(dir: &Path, stem: &str) -> Option<PathBuf> {
    let rd = std::fs::read_dir(dir).ok()?;
    let mut es: Vec<PathBuf> = rd.flatten().map(|e| e.path()).collect();
    es.sort();
    for p in es {
        if p.is_dir() {
            // (a folder named for the sample holds its one part file)
            if p.file_name().map_or(false, |n| n == stem) {
                if let Some(f) = std::fs::read_dir(&p).ok()?.flatten().map(|e| e.path()).find(|f| f.extension().map_or(false, |x| x.eq_ignore_ascii_case("sldprt"))) {
                    return Some(f);
                }
            }
            if let Some(f) = find(&p, stem) {
                return Some(f);
            }
        } else if p.file_stem().map_or(false, |n| n == stem) && p.extension().map_or(false, |x| x.eq_ignore_ascii_case("sldprt")) {
            return Some(p);
        }
    }
    None
}

fn read(stem: &str) -> Option<Outcome> {
    let dir = std::env::var("SW_CORPUS").map(PathBuf::from).unwrap_or_else(|_| PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../corpus-local"));
    let Some(path) = find(&dir, stem) else {
        eprintln!("{stem}: not in the corpus at {}", dir.display());
        return None;
    };
    let imp = ck_sldprt::import_sldprt(&std::fs::read(path).unwrap()).unwrap();
    Some(rebuild_history(&Tagged::from_import(&imp)))
}

fn note<'a>(o: &'a Outcome, name: &str) -> &'a str {
    o.steps.iter().find(|s| s.name == name).map_or("", |s| s.note.as_str())
}

/// NIST CTC 02: Mirror1 copies faces Draft3 tilted (the copies are tilted again after the mirror); Boss-Extrude8 is a
/// drafted boss with a pocket whose cap a later groove split in two (both loops are read); the counterbore Bolt2,
/// whose shoulder a split line cut in two pieces, stays a hole (not a through cut that would take Bolt1's shoulder).
#[test]
fn ctc_02_mirror_of_drafted_faces_and_split_cap() {
    let Some(o) = read("nist_ctc_02") else { return };
    assert!(note(&o, "Mirror1").contains("copied face(s) tilted"), "Mirror1: {}", note(&o, "Mirror1"));
    assert!(note(&o, "Boss-Extrude8").contains("2 loop(s)"), "Boss-Extrude8: {}", note(&o, "Boss-Extrude8"));
    assert!(!note(&o, "CBORE for M5 Hex Head Bolt2").contains("through"), "Bolt2: {}", note(&o, "CBORE for M5 Hex Head Bolt2"));
    let draft9 = o.steps.iter().find(|s| s.name == "Draft9").expect("Draft9 step");
    assert_eq!(draft9.status, Status::Rebuilt, "Draft9: {}", draft9.note);
    let kept = o.steps[..o.prefix.min(o.steps.len())].iter().filter(|s| s.status == Status::Rebuilt).count();
    let close: Vec<&str> = o.prefix_close().into_iter().map(|i| o.steps[i].name.as_str()).collect();
    eprintln!("ctc_02: exact {} close {} prefix {} kept {kept} close steps {close:?} stop {:?}", o.exact(), o.close(), o.prefix, o.steps.get(o.prefix).map(|s| (&s.name, o.remainder.as_ref().map(|r| r.reason.as_str()))));
    assert!(o.exact() || o.close() || kept >= 30, "ctc_02: {kept} steps kept, fallback {:?}", o.fallback);
    // recorded: the read runs to Fillet3 (prefix 39); a seam-spike lift applied to a drill tip's cone loop made Bolt2's
    // hole a `cutNoEffect` in Draft8's trial, and the read stopped at Draft8 (prefix 31)
    assert!(o.exact() || o.close() || o.prefix >= 39, "ctc_02: prefix {}, stop {:?}", o.prefix, o.steps.get(o.prefix).map(|s| (&s.name, &s.note)));
    // the file keeps Draft7/8's drafted ellipses as B-spline fits a few micrometres inside the exact draft (73 mm3 in all):
    // from Draft8 on the steps match the file's solids only within that fit and are reported close, not exact (measured
    // 8 Dec: Draft8 to Fillet2 close, the read from the file's states stops at Fillet3, 2374 mm3 over)
    if !(o.exact() || o.close()) {
        assert!(close.contains(&"Draft8"), "ctc_02: close steps {close:?}");
        assert!(!close.contains(&"Draft7"), "ctc_02: close steps {close:?}");
    }
    // the whole likewise (measured 10 Dec: the read runs to the end, +76.95 mm3 over the file's final solid, 1.63e-6 of the
    // volume, within the fit of its B-spline faces): close, never exact, and the note says why
    assert!(o.close() && !o.exact(), "ctc_02: exact {} close {} prefix {} fallback {:?}", o.exact(), o.close(), o.prefix, o.fallback);
    assert!(o.notes.iter().any(|n| n.contains("the whole rebuild differs from the file's solid")), "ctc_02 notes: {:?}", o.notes);
}

/// NIST FTC 07: Boss-Extrude3 is a body of its own (merge result off), a cut trims that body alone, two mirrors copy the
/// whole bodies and Combine2 joins the five; Draft5 then tilts faces of the joined body, and a body move shifts the part
/// (the file gives the moved body new face ids). Each of these steps gives the file's own solid after the feature.
#[test]
fn ftc_07_separate_bodies_combined() {
    let Some(o) = read("nist_ftc_07") else { return };
    assert!(o.features.iter().any(|f| f.get_str("type") == Some("extrude") && f.get_str("op") == Some("newBody")), "no boss as a body of its own");
    for name in ["Mirror2", "Mirror4"] {
        assert!(note(&o, name).contains("whole bodies"), "{name}: {}", note(&o, name));
    }
    assert!(note(&o, "Combine2").contains("5 bodies"), "Combine2: {}", note(&o, "Combine2"));
    assert!(note(&o, "Body-Move/Copy1").contains("moved by"), "Body-Move/Copy1: {}", note(&o, "Body-Move/Copy1"));
    let draft5 = o.steps.iter().find(|s| s.name == "Draft5").expect("Draft5 step");
    assert_eq!(draft5.status, Status::Rebuilt, "Draft5: {}", draft5.note);
    let kept = o.steps[..o.prefix.min(o.steps.len())].iter().filter(|s| s.status == Status::Rebuilt).count();
    assert!(o.exact() || o.close() || kept >= 21, "ftc_07: {kept} steps kept, fallback {:?}", o.fallback);
}

/// NIST CTC 02, the rounds at the end of the history: Fillet1 (R25 round the drafted shell, with corner rounds at its
/// outline's two reflex kinks whose walls lean 2 degrees) and Fillet2 (R6 round the floor of a drafted pocket with corners
/// of radius 6.43, whose rounds are tori wider in the tube than in the ring, kept in the file as spun arcs) are read and
/// rebuilt. (Fillet2 was unread: "fillet face is a revolution".)
#[test]
fn ctc_02_rounds_of_drafted_walls_are_read_and_rebuilt() {
    let Some(o) = read("nist_ctc_02") else { return };
    for name in ["Fillet1", "Fillet2"] {
        let s = o.steps.iter().find(|s| s.name == name).unwrap_or_else(|| panic!("{name} step"));
        assert_eq!(s.status, Status::Rebuilt, "{name}: {}", s.note);
    }
    assert!(!o.errors.iter().any(|e| e.contains("Fillet")), "{:?}", o.errors);
}

/// NIST CTC 02 Fillet1: at the outline's reflex kinks the straight rounds of the floor meet the elliptical arcs' rounds (where
/// the drafted corner round stands on the floor) in their exact joint, the circular section square to the edge where the ball
/// touches the corner round's spring line. The file's faces there: four straight rounds of 5249.0028 mm2 and four spline
/// patches of 688.1083 mm2 (cut through the spring line instead, the rounds were 5.6 mm2 longer and the patches 676.83).
#[test]
fn ctc_02_kink_rounds_meet_the_arc_rounds_in_their_exact_joint() {
    let Some(o) = read("nist_ctc_02") else { return };
    let i = o.steps.iter().position(|s| s.name == "Fillet1").expect("Fillet1 step");
    assert!(o.exact() || o.close() || i < o.prefix, "Fillet1 not kept: prefix {}", o.prefix);
    let (bodies, _) = ck_swedit::prefix::snapshots(&o.features, &o.ranges).expect("snapshots");
    let b = bodies[i].as_ref().expect("the body after Fillet1");
    let areas = |kind: &str| -> Vec<f64> {
        b.face_ids()
            .filter(|&f| b.face(f).surface.kind() == kind && b.face(f).name.feature == o.features[o.ranges[i].0].get_str("id").unwrap_or(""))
            .map(|f| ck_topo::mass::faces_moments(b, &[f], ck_geom::Vec3::ZERO).area)
            .collect()
    };
    let near = |v: &[f64], a: f64, tol: f64| v.iter().filter(|x| (*x - a).abs() <= tol).count();
    assert_eq!(near(&areas("cylinder"), 5249.0028, 0.01), 4, "{:?}", areas("cylinder"));
    assert_eq!(near(&areas("spline"), 688.1083, 0.05), 4, "{:?}", areas("spline"));
}
