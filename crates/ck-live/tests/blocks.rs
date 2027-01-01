//! Samples that come as blocks from other kernels: the same frames as from bodies built here.
mod part;
use ck_live::{Path, Take};
use part::*;

/// Drags of all kinds: straight, bending curves, a turning wall, a change of structure.
fn drags() -> Vec<(&'static str, fn(f64) -> Built)> {
    vec![
        ("hole", |s| build(&[sketch("F1", "top", &PLATE, &[(-10.0 + 15.0 * s, 0.0, 5.0)]), extrude("F2", "add", "F1", 10.0)].join(","))),
        ("cross holes", |s| {
            let side = sketch("F3", "front", &[], &[(4.0 * s, 5.0, 2.5)]);
            build(&[sketch("F1", "top", &PLATE, &[(0.0, 0.0, 6.0 + s)]), extrude("F2", "add", "F1", 10.0), side, extrude("F4", "cut", "F3", 10.0)].join(","))
        }),
        ("tilt", |s| build(&[sketch("F1", "top", &[(0.0, 0.0), (40.0, 0.0), (40.0 - 12.0 * s, 25.0), (0.0, 25.0)], &[]), extrude("F2", "add", "F1", 8.0)].join(","))),
        ("hole leaves", |s| build(&[sketch("F1", "top", &PLATE, &[]), extrude("F2", "add", "F1", 10.0), sketch("F3", "top", &[], &[(20.0 + 13.0 * s, 0.0, 4.0)]), extrude("F4", "cut", "F3", 10.0)].join(","))),
    ]
}

/// Everything a caller sees of a few frames.
fn seen(p: &mut Path) -> Vec<String> {
    let mut since = None;
    [0.1, 0.33, 0.5, 0.52, 0.8, 0.97].into_iter().map(|s| {
        let f = p.frame(s, true, since, true);
        since = Some(f.no);
        let m = f.mesh.unwrap();
        let body = f.body.map(|b| ck_topo::codec::encode(&b));
        format!("{:?} {} {:?} {:?} {:x} {:?} {:?} {:?}", f.kind, f.proven, f.err, f.why, f.topo, (f.volume, f.area), (m.full, &m.faces, &m.tris, &m.positions, &m.normals, &m.mids, &m.tri_face, &m.silhouette, &m.edges, &m.edge_xyz), body)
    }).collect()
}

const AT: [f64; 6] = [0.5, 0.0, 1.0, 0.25, 0.75, 0.6];

fn block(s: f64, make: fn(f64) -> Built, like: Option<&Path>, mold: bool) -> Vec<u8> {
    let mut own = Path::default();
    match like {
        Some(l) => own.add_like(l, s, make(s), "", None),
        None => own.add(s, make(s), ""),
    };
    own.export(s, mold).unwrap()
}

#[test]
fn blocks_give_the_same_frames_as_bodies() {
    for (name, make) in drags() {
        let (mut here, mut bare, mut sent, mut read, mut slow) = (Path::default(), Path::default(), Path::default(), Path::default(), Path::default());
        // what the kernel that builds holds of the one that shows
        let mut like = Path::default();
        let (mut small, mut pieces) = (0, 0);
        for s in AT {
            here.add(s, make(s), "");
            // the body alone
            Take::from_block(&block(s, make, None, false)).unwrap().finish(&mut bare).unwrap();
            // a mold of its own every time
            Take::from_block(&block(s, make, None, true)).unwrap().finish(&mut sent).unwrap();
            // the mold of the first
            let z = block(s, make, Some(&like), true);
            let n = read.groups.len();
            Take::from_block(&z).unwrap().finish(&mut read).unwrap();
            if read.groups.len() > n {
                Take::from_block(&z).unwrap().finish(&mut like).unwrap();
            } else {
                small += 1;
                assert!(z.len() < block(s, make, None, true).len(), "{name}");
            }
            // one piece at a time, with frames in between
            let had = slow.samples().len();
            let mut t = Take::from_block(&block(s, make, None, true)).unwrap();
            while !t.go_on(&mut slow, &|| true).unwrap() {
                pieces += 1;
                // the path is as it was until the sample is in
                assert_eq!(slow.samples().len(), had, "{name}");
                slow.frame(0.4, true, None, true);
            }
        }
        assert!(small > 0 && pieces > 3 * AT.len(), "{name}: {small} {pieces}");
        let want = seen(&mut here);
        assert!(want == seen(&mut bare), "{name}: bodies");
        assert!(want == seen(&mut sent), "{name}: own molds");
        assert!(want == seen(&mut read), "{name}: one mold");
        // (its layout numbers went their own way, what they stand for did not)
        assert!(want.iter().zip(&seen(&mut slow)).all(|(a, b)| a == b), "{name}: in pieces");
    }
}

#[test]
fn a_block_in_an_unknown_mold_changes_nothing() {
    let make = drags()[0].1;
    let mut like = Path::default();
    Take::from_block(&block(0.5, make, None, true)).unwrap().finish(&mut like).unwrap();
    let z = block(0.2, make, Some(&like), false);
    let mut p = Path::default();
    p.add(0.0, make(0.0), "");
    assert_eq!(Take::from_block(&z).unwrap().finish(&mut p), Err(ck_live::take::NO_MOLD.to_string()));
    assert_eq!(p.samples().len(), 1);
}

#[test]
fn a_damaged_block_is_an_error() {
    let z = block(0.5, drags()[1].1, None, true);
    assert!((0..z.len()).step_by(97).all(|n| Take::from_block(&z[..n]).is_err()));
    assert!(Take::from_block(b"nonsense").is_err());
    // any byte wrong: an error or another sample, never a panic
    let mut k = 12345u64;
    for _ in 0..400 {
        k = k.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        let mut y = z.clone();
        let i = (k >> 20) as usize % y.len();
        y[i] ^= 1 << (k >> 60 & 7);
        if let Ok(mut t) = Take::from_block(&y) {
            let _ = t.finish(&mut Path::default());
        }
    }
}
