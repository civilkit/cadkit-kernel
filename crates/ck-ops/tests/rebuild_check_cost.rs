//! The cost of the rebuild's proved check (`surfacing::rebuild::check`) on big faces, and its work bound.
//!
//! Faces: control-point faces of n x n non-uniform spans and degree p over 40 x 40 mm. A flat one (control points at the
//! Greville abscissae on a plane, so the face is that plane exactly) is held exactly by any net: the check runs through
//! every cell and accepts, the most work an accepted answer takes. A bumpy one is refused: the check stops at the first
//! cell over the tolerance. Settings whose work is over `MAX_CHECK_WORK` are refused `rebuildTooFine` before any fit, a
//! function of the input only. Times are printed (run with --nocapture); the asserts are on outcomes, plus a loose
//! ceiling on time.
use ck_geom::nurbs::bsurf::BSplineSurface;
use ck_geom::surface::Surface;
use ck_geom::Vec3;
use ck_ops::surfacing::rebuild::{check, face_net};
use ck_topo::body::{Body, FaceName, Role};
use std::time::Instant;

fn knots(p: usize, n: usize) -> Vec<f64> {
    let mut k = vec![0.0; p + 1];
    for i in 1..n {
        k.push(i as f64 + 0.3 * (i as f64 * 1.7).sin());
    }
    k.extend(std::iter::repeat(n as f64).take(p + 1));
    k
}

fn greville(k: &[f64], p: usize, i: usize) -> f64 {
    k[i + 1..=i + p].iter().sum::<f64>() / p as f64
}

/// One face, no loops (a B-spline face's window is its whole domain, so no edges are needed).
fn sheet(n: usize, p: usize, bumpy: bool) -> Body {
    let k = knots(p, n);
    let m = n + p;
    let mut ctrl = Vec::with_capacity(m * m);
    for i in 0..m {
        for j in 0..m {
            let (x, y) = (40.0 * greville(&k, p, i) / n as f64, 40.0 * greville(&k, p, j) / n as f64);
            let z = 0.1 * x + 0.2 * y + if bumpy && i == m / 3 && j == m / 3 { 1.0 } else { 0.0 };
            ctrl.push(Vec3::new(x, y, z));
        }
    }
    let s = BSplineSurface::new(p, p, k.clone(), k, m, m, ctrl, None).unwrap();
    let mut b = Body::new();
    let lump = b.add_lump();
    let shell = b.add_shell(lump);
    b.add_face(shell, Surface::BSpline(Box::new(s)), true, FaceName { feature: "T".into(), role: Role::Cap(0), region: None, suffix: String::new() });
    b
}

#[test]
fn big_faces_are_checked_or_refused_within_the_work_bound() {
    let settings = [(25, 25, 50, 50), (25, 25, 50, 1), (25, 25, 1, 50), (3, 3, 2, 2), (3, 3, 50, 50)];
    let mut worst = 0.0f64;
    for (n, p) in [(1, 1), (100, 7), (150, 3), (300, 3)] {
        for bumpy in [false, true] {
            if n == 1 && bumpy {
                continue;
            }
            let b = sheet(n, p, bumpy);
            let f = b.face_ids().next().unwrap();
            let (form, uw, vw) = check::exact_form(&b, f).unwrap();
            for (du, dv, su, sv) in settings {
                let (cells, work) = check::work(&form, uw, vw, du, dv, su, sv);
                let t = Instant::now();
                let r = face_net(&b, f, du, dv, su, sv, 1e-6);
                let secs = t.elapsed().as_secs_f64();
                worst = worst.max(secs);
                let out = match &r {
                    Ok(fnet) => format!("ok bound {:.2e} over {} cells", fnet.max_dev, fnet.cells),
                    Err(e) => format!("{} {}", e.code, e.detail),
                };
                eprintln!("face {n}x{n} degree {p} {} ({du},{dv},{su},{sv}): cells {cells} work {work:.3e}: {secs:.3} s: {out}", if bumpy { "bumpy" } else { "flat" });
                if work > check::MAX_CHECK_WORK {
                    assert_eq!(r.as_ref().err().map(|e| e.code), Some("rebuildTooFine"), "{n} {p} ({du},{dv},{su},{sv})");
                } else if bumpy {
                    assert_eq!(r.as_ref().err().map(|e| e.code), Some("rebuildFailed"), "{n} {p} ({du},{dv},{su},{sv})");
                } else {
                    // a flat face: held by any net whose fit is sound (a high degree on few spans may not be)
                    match &r {
                        Ok(fnet) => assert!(fnet.cells == cells, "{n} {p} ({du},{dv},{su},{sv}): {out}"),
                        Err(e) => assert_eq!(e.code, "rebuildFailed", "{n} {p} ({du},{dv},{su},{sv}): {out}"),
                    }
                }
                // the same answer twice (a function of the input only)
                let again = face_net(&b, f, du, dv, su, sv, 1e-6);
                assert_eq!(format!("{r:?}"), format!("{again:?}"));
            }
        }
    }
    eprintln!("slowest call {worst:.3} s");
    assert!(worst < 6.0, "slowest call {worst} s");
}
