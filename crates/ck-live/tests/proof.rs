//! What a proven frame must not be: a body that the samples it was proven by do not tell.
mod part;
use ck_live::Path;
use part::*;

/// A block whose height follows `x(s)`, with a hole.
fn block(z: f64) -> Built {
    build(&[sketch("F1", "top", &[(0.0, 0.0), (30.0, 0.0), (30.0, 20.0), (0.0, 20.0)], &[(5.0, 5.0, 2.0)]), extrude("F2", "add", "F1", z)].join(","))
}

#[test]
fn samples_farther_off_on_another_course_do_not_bend_the_body() {
    // the length goes down, and from s = 0.5 on up again: one structure, two courses
    let make = |s: f64| block(20.0 + 40.0 * (s - 0.5).abs());
    let mut p = Path::default();
    for s in [0.05, 0.15, 0.4, 0.6, 0.7, 0.95] {
        p.add(s, make(s), "");
    }
    for s in [0.1, 0.25, 0.3, 0.65, 0.8, 0.85] {
        let f = p.frame(s, true, None, false);
        let (real, own) = (ck_topo::mass::mass_props(&make(s)), ck_topo::mass::mass_props(f.body.as_ref().unwrap()));
        assert!(f.proven || (s - 0.5).abs() < 0.2, "at {s}: {:?}", f.why);
        assert!(!f.proven || (own.volume / real.volume - 1.0).abs() < 1e-9, "at {s}: {} of {}", own.volume, real.volume);
    }
}

/// Parts that change at s = 0, where a round wall touches a flat or another round one: from there on corners and angles go like a root.
fn tangent(kind: usize, s: f64) -> Built {
    let plate = |holes: &[(f64, f64, f64)]| [sketch("F1", "top", &PLATE, holes), extrude("F2", "add", "F1", 10.0)];
    let [a, b] = plate(if kind == 1 { &[(0.0, 0.0, 5.0)] } else { &[] });
    let c = match kind {
        0 => sketch("F3", "top", &[], &[(20.0, 3.0, 10.0 + 6.0 * s)]),
        1 => sketch("F3", "top", &[], &[(9.0 - 8.0 * s, 0.0, 4.0)]),
        _ => sketch("F3", "front", &[], &[(0.0, 13.0 - 5.0 * s, 3.0)]),
    };
    build(&[a, b, c, extrude("F4", "cut", "F3", 1.0)].join(","))
}

/// Every frame at `at` without anybody asking for a volume: which are proven. These must be the rebuilt body, and so must their picture.
fn right(p: &mut Path, make: &dyn Fn(f64) -> Built, at: &[f64]) -> Vec<bool> {
    at.iter().map(|&s| {
        let f = p.frame(s, true, None, false);
        if f.proven {
            let (real, own) = (ck_topo::mass::mass_props(&make(s)), ck_topo::mass::mass_props(f.body.as_ref().unwrap()));
            let have = p.samples().iter().map(|x| x.s).collect::<Vec<_>>();
            assert!((own.volume / real.volume - 1.0).abs() < 1e-6 && (own.area / real.area - 1.0).abs() < 1e-6, "at {s} from {have:?}: volume {} of {}", own.volume, real.volume);
            let v = |t: &[f32]| t.chunks_exact(9).map(|c| { let v = |i: usize| ck_geom::Vec3::new(c[i] as f64, c[i + 1] as f64, c[i + 2] as f64); v(0).dot(v(3).cross(v(6))) / 6.0 }).sum::<f64>();
            let shown = v(&f.mesh.unwrap().positions);
            assert!((shown / real.volume - 1.0).abs() < 0.02, "at {s} from {have:?}: the picture has {shown} of {}", real.volume);
        }
        // (whoever asks: for the volume too, or which sample to build)
        assert_eq!(p.frame(s, false, None, true).proven, f.proven, "at {s} with its volume");
        assert_eq!(p.would_prove(s), f.proven, "at {s}: {:?}", f.why);
        f.proven
    }).collect()
}

#[test]
fn an_arc_does_not_run_around_the_wrong_way() {
    // (samples close to the change and far from it: a polynomial through these angles is whole turns off)
    let some = [0.004505125658834199, 0.005561717279027203, 0.010298975577203608, 0.5430241805661945, 0.6286982196248712];
    let more = [0.002244494803937814, 0.002252463311880948, 0.0038928401830608246, 0.033501550071875434, 0.049735477796813934, 0.18146561552847085, 0.7410316642719315];
    let far = [0.0017036779990099605, 0.0022782183212477977, 0.005487590668264712, 0.013187542980449034, 0.1885192112605033];
    for (kind, have, at) in [(0, &some[..], [0.227, 0.411]), (0, &more[..], [0.162662; 2]), (1, &more[..6], [0.162662; 2]), (2, &far[..], [0.073583, 0.090396])] {
        let make = |s: f64| tangent(kind, s);
        let mut p = Path::default();
        have.iter().for_each(|&s| { p.add(s, make(s), ""); });
        let why = at.map(|s| p.frame(s, true, None, false).why);
        assert_eq!(right(&mut p, &make, &at), [true; 2], "part {kind}: {why:?}");
    }
}

#[test]
fn a_proof_does_not_depend_on_the_order_of_the_samples() {
    let mut z = 0x9E3779B97F4A7C15u64;
    let mut rnd = || {
        z ^= z << 13;
        z ^= z >> 7;
        z ^= z << 17;
        (z >> 11) as f64 / (1u64 << 53) as f64
    };
    let mut proven = 0;
    for round in 0..60 {
        let make = |s: f64| tangent(round % 3, s);
        let first = 10f64.powf(-5.0 + 4.0 * rnd());
        let mut have = vec![first];
        (0..3 + round % 6).for_each(|_| have.push(first + (0.55 - first) * rnd().powi(2)));
        let at: Vec<f64> = (0..8).map(|_| first + (0.55 - first) * rnd().powi(2)).collect();
        let mut p = Path::default();
        have.iter().for_each(|&s| { p.add(s, make(s), ""); });
        let a = right(&mut p, &make, &at);
        // the same samples the other way round, with frames asked for in between
        let mut q = Path::default();
        for &s in have.iter().rev() {
            q.add(s, make(s), "");
            q.frame(at[0], true, None, false);
        }
        assert_eq!(right(&mut q, &make, &at), a, "round {round} from {have:?} at {at:?}");
        proven += a.iter().filter(|x| **x).count();
    }
    assert!(proven > 100, "{proven}");
}
