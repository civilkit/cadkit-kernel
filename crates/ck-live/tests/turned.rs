//! Two samples of one structure do not say that the same structure lies between them.
mod part;
use ck_live::{canon, Path};
use part::*;

const W: f64 = 60.0;
/// Radius of the corners of the plate; middle and radius of the round lug at its upper wall.
const CORNER: f64 = 4.0;
const LUG: (f64, f64, f64) = (50.0, 25.0, 6.02);

/// A plate whose upper wall lies at `y` and is cut into three by two round lugs. While a lug is widest there it reaches over the round corner
/// and the short piece of the wall between the two is gone; `gone` tells.
fn lugs(y: f64) -> (String, bool) {
    let (cx, cy, r) = LUG;
    let half = (r * r - (y - cy) * (y - cy)).sqrt();
    let (xr, xl) = (cx + half, cx - half);
    let k = W - CORNER;
    let gone = xr >= k;
    // where the lug and the corner meet
    let q = {
        let (dx, dy) = (k - cx, y - CORNER - cy);
        let d = dx.hypot(dy);
        let a = (r * r - CORNER * CORNER + d * d) / (2.0 * d);
        let h = (r * r - a * a).max(0.0).sqrt();
        let (mx, my) = (cx + a * dx / d, cy + a * dy / d);
        let two = [(mx + h * dy / d, my - h * dx / d), (mx - h * dy / d, my + h * dx / d)];
        if two[0].1 > two[1].1 { two[0] } else { two[1] }
    };
    let mut points: Vec<(&str, f64, f64)> = vec![("a", 0.0, 0.0), ("b", W, 0.0), ("c", W, y - CORNER), ("k", k, y - CORNER), ("m", cx, cy), ("g", xl, y), ("h", W - xl, y), ("n", W - cx, cy), ("l", CORNER, y - CORNER), ("i", 0.0, y - CORNER)];
    let mut lines = vec![("e0", "a", "b"), ("e1", "b", "c"), ("e5", "g", "h"), ("e9", "i", "a")];
    let arcs = if gone {
        points.extend([("q", q.0, q.1), ("p", W - q.0, q.1)]);
        [("e2", "k", "c", "q"), ("e4", "m", "q", "g"), ("e6", "n", "h", "p"), ("e8", "l", "p", "i")]
    } else {
        points.extend([("d", k, y), ("f", xr, y), ("s", W - xr, y), ("t", CORNER, y)]);
        lines.extend([("e3", "d", "f"), ("e7", "s", "t")]);
        [("e2", "k", "c", "d"), ("e4", "m", "f", "g"), ("e6", "n", "h", "s"), ("e8", "l", "t", "i")]
    };
    let points: Vec<String> = points.iter().map(|p| format!(r#"{{"id":"{}","x":{},"y":{}}}"#, p.0, p.1, p.2)).collect();
    let mut all: Vec<String> = lines.iter().map(|l| format!(r#"{{"type":"line","id":"{}","p1":"{}","p2":"{}"}}"#, l.0, l.1, l.2)).collect();
    all.extend(arcs.iter().map(|a| format!(r#"{{"type":"arc","id":"{}","c":"{}","p1":"{}","p2":"{}"}}"#, a.0, a.1, a.2, a.3)));
    (format!(r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, points.join(","), all.join(",")), gone)
}

fn plate(s: f64) -> (Built, bool) {
    let (f, gone) = lugs(LUG.1 - 1.5 + 3.0 * s);
    (build(&[f, extrude("F2", "add", "F1", 5.0)].join(",")), gone)
}

/// Every frame against the rebuild: held or right; how many are proven where the structure is that of the samples, and of how many.
fn all_right(have: &[f64]) -> (usize, usize) {
    let mut p = Path::default();
    have.iter().for_each(|&s| { p.add(s, plate(s).0, ""); });
    let (mut good, mut n) = (0, 0);
    let topo = p.samples()[0].topo;
    for i in 1..80 {
        let s = (i as f64 + 0.3) / 80.0;
        let (b, gone) = plate(s);
        let f = p.frame(s, true, None, true);
        let (m, name) = (ck_topo::mass::mass_props(&b), canon::topo_hash(&b) ^ canon::hash(b""));
        n += (name == topo) as usize;
        if f.proven {
            good += (name == topo) as usize;
            assert!(f.topo == name && (f.volume / m.volume - 1.0).abs() < 1e-6 && (f.area / m.area - 1.0).abs() < 1e-6, "at {s} from {have:?}: gone {gone}, volume {} of {}, area {} of {}", f.volume, m.volume, f.area, m.area);
        }
        assert_eq!(p.would_prove(s), f.proven, "at {s}: {:?}", f.why);
    }
    (good, n)
}

/// Samples on both sides of the stretch without the short pieces, none inside.
const HAVE: [f64; 8] = [0.0, 0.08, 0.17, 0.3, 0.7, 0.81, 0.9, 1.0];

#[test]
fn a_piece_that_runs_backwards_is_not_there() {
    let (good, n) = all_right(&HAVE);
    assert!(good >= n - 2, "{good} of {n}");
}

#[test]
fn a_sample_is_asked_for_where_it_runs_backwards() {
    let mut p = Path::default();
    HAVE.iter().for_each(|&s| { p.add(s, plate(s).0, ""); });
    // half the wall between a lug's middle and the round corner: there the short piece has no length
    let d = (LUG.2 * LUG.2 - (W - CORNER - LUG.0).powi(2)).sqrt() / 3.0;
    let (from, to) = (0.5 - d, 0.5 + d);
    for at in [0.25, 0.45, 0.6, 0.75] {
        let want = p.need(0.0, 1.0, at);
        assert!(want.iter().any(|s| *s != at && *s > from && *s < to), "{want:?} for {at}, wanted within {from}..{to}");
        let told: Vec<f64> = p.next_changes(0.0, 1.0, at).into_iter().flatten().map(|c| c.at).collect();
        let near = if at < from { vec![from] } else if at > to { vec![to] } else { vec![from, to] };
        assert!(near.iter().all(|x| told.iter().any(|t| (t - x).abs() < 1e-4)), "{told:?} for {at}, not {near:?}");
    }
    // with one inside every frame is right
    let more: Vec<f64> = HAVE.iter().copied().chain([0.42, 0.5, 0.56]).collect();
    let (good, n) = all_right(&more);
    assert!(good > n / 2, "{good} of {n}");
}

/// Samples anywhere: whichever they are, no frame is proven that is not the rebuilt body.
#[test]
fn wherever_the_samples_are() {
    let mut z = 0x9E3779B97F4A7C15u64;
    let mut rnd = || {
        z ^= z << 13;
        z ^= z >> 7;
        z ^= z << 17;
        (z >> 11) as f64 / (1u64 << 53) as f64
    };
    let mut good = 0;
    for round in 0..40 {
        let have: Vec<f64> = (0..5 + round % 5).map(|_| { let s = rnd(); if round % 3 > 0 { if s < 0.5 { s * 0.66 } else { 0.67 + (s - 0.5) * 0.66 } } else { s } }).collect();
        good += all_right(&have).0;
    }
    assert!(good > 300, "{good}");
}
