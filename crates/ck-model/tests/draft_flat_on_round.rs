//! A flat on a round bar, drafted: the flat's straight rims move, the round rims keep their circle and only end elsewhere on
//! it. A rim that ran across the place its circle is counted from was refused ("turns over"), and so was one whose corner slid
//! past the point the extruded circle started at, a vertex that divides nothing: whether the draft worked went with the way
//! the flat faced.

use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

const R: f64 = 20.0;
/// The flat's distance from the axis, and the bar's length.
const D: f64 = 12.0;
const L: f64 = 30.0;

/// The bar with a flat facing `turn` degrees; `draft`: the angle the flat turns by about the bar's lower end.
fn bar(turn: f64, draft: Option<(String, f64)>) -> (Option<Body>, Vec<String>) {
    let (s, c) = turn.to_radians().sin_cos();
    let at = |(u, v): (f64, f64)| (u * c - v * s, u * s + v * c);
    let pts: Vec<String> = [(D, -30.0), (40.0, -30.0), (40.0, 30.0), (D, 30.0)].into_iter().map(at).enumerate().map(|(i, q)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, q.0, q.1)).collect();
    let es: Vec<String> = (0..4).map(|i| format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % 4)).collect();
    let mut fs = vec![
        format!(r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"w","c":"c","r":{R}}}],"constraints":[]}}"#),
        format!(r#"{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{L}}}"#),
        format!(r#"{{"type":"sketch","id":"F3","plane":{{"kind":"std","id":"top"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, pts.join(","), es.join(",")),
        r#"{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"throughBoth"}"#.to_string(),
    ];
    fs.extend(draft.map(|(f, a)| format!(r#"{{"type":"draft","id":"F5","neutral":{{"kind":"std","id":"top"}},"faces":["{f}"],"angle":{a}}}"#)));
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, fs.join(","))).unwrap();
    let mut br = Brep::new();
    let r = regen::regen(&part, &RegenOpts::default(), &mut br);
    (br.body, r.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect())
}

/// Its volume with the flat leaning by `a` (radians): circles cut off at the flat's distance at each height.
fn volume(a: f64) -> f64 {
    let area = |z: f64| {
        let h = D - z * a.tan();
        std::f64::consts::PI * R * R - (R * R * (h / R).acos() - h * (R * R - h * h).sqrt())
    };
    const N: usize = 400;
    let w = L / N as f64;
    (0..N).map(|i| (area(i as f64 * w) + 4.0 * area((i as f64 + 0.5) * w) + area((i as f64 + 1.0) * w)) * w / 6.0).sum()
}

#[test]
fn a_flat_drafts_whichever_way_it_faces() {
    for k in 0..24 {
        let turn = 15.0 * k as f64;
        let (plain, errs) = bar(turn, None);
        assert!(errs.is_empty(), "{errs:?}");
        let plain = plain.unwrap();
        let flat = plain.face_ids().find(|&f| matches!(&plain.face(f).surface, ck_geom::surface::Surface::Plane { frame } if frame.z.y.abs() < 0.5)).map(|f| plain.face_id_str(f)).unwrap();
        let mut seen = vec![];
        for a in [3.0f64, -3.0] {
            let (b, errs) = bar(turn, Some((flat.clone(), a)));
            assert!(errs.is_empty(), "facing {turn}, {a} deg: {errs:?}");
            let b = b.unwrap();
            assert_eq!(ck_check::validate(&b, 1e-6).len(), 0);
            let v = ck_topo::mass::mass_props(&b).volume;
            let want = [a, -a].map(|a| volume(a.to_radians())).into_iter().min_by(|x, y| (x - v).abs().total_cmp(&(y - v).abs())).unwrap();
            assert!((v - want).abs() < 1e-8 * want, "facing {turn}, {a} deg: {v} vs {want}");
            seen.push(want);
        }
        assert!(seen[0] != seen[1], "both signs lean the same way");
    }
}

/// An upright bar (radius 12, 60 long) with an arm (radius 7, 40 long) across its middle and a flat at y = 3 cut through both;
/// the flat leans by `a` about the plane z = -25.
fn arm_volume(a: f64) -> f64 {
    const N: usize = 2400;
    let (dz, dy) = (60.0 / N as f64, 24.0 / N as f64);
    let mut v = 0.0;
    for i in 0..N {
        let z = -30.0 + (i as f64 + 0.5) * dz;
        let h = 3.0 + (z + 25.0) * a.tan();
        for j in 0..N {
            let y = -12.0 + (j as f64 + 0.5) * dy;
            if y < h {
                let w = (144.0 - y * y).sqrt();
                v += w + if y * y + z * z < 49.0 { 40.0 } else { w };
            }
        }
    }
    v * dz * dy
}

/// Where the flat moves out, the curve between bar and arm goes on further than it did: the curves in the parameters of both,
/// fitted to the old length, have to follow.
#[test]
fn a_flat_through_a_crossing_of_two_bars_drafts_both_ways() {
    let circle = |id: &str, plane: &str, r: f64| format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"{plane}"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"w","c":"c","r":{r}}}],"constraints":[]}}"#);
    let build = |draft: Option<(String, f64)>| {
        let mut fs = vec![
            r#"{"type":"plane","id":"F0","mode":"offset","base":{"kind":"std","id":"top"},"offset":-30}"#.to_string(),
            circle("F1", "top", 12.0).replace(r#""kind":"std","id":"top""#, r#""kind":"feature","id":"F0""#),
            r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":60}"#.to_string(),
            circle("F3", "right", 7.0),
            r#"{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"blind","depth":40}"#.to_string(),
            r#"{"type":"sketch","id":"F5","plane":{"kind":"std","id":"top"},"points":[{"id":"a","x":-50,"y":3},{"id":"b","x":50,"y":3},{"id":"c","x":50,"y":40},{"id":"d","x":-50,"y":40}],"entities":[{"type":"line","id":"e0","p1":"a","p2":"b"},{"type":"line","id":"e1","p1":"b","p2":"c"},{"type":"line","id":"e2","p1":"c","p2":"d"},{"type":"line","id":"e3","p1":"d","p2":"a"}],"constraints":[]}"#.to_string(),
            r#"{"type":"extrude","id":"F6","op":"cut","sketch":"F5","end":"throughBoth"}"#.to_string(),
            r#"{"type":"plane","id":"F7","mode":"offset","base":{"kind":"std","id":"top"},"offset":-25}"#.to_string(),
        ];
        fs.extend(draft.map(|(f, a)| format!(r#"{{"type":"draft","id":"F8","neutral":{{"kind":"feature","id":"F7"}},"faces":["{f}"],"angle":{a}}}"#)));
        let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, fs.join(","))).unwrap();
        let mut br = Brep::new();
        let r = regen::regen(&part, &RegenOpts::default(), &mut br);
        (br.body, r.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect::<Vec<_>>())
    };
    let (plain, errs) = build(None);
    assert!(errs.is_empty(), "{errs:?}");
    let plain = plain.unwrap();
    let v0 = ck_topo::mass::mass_props(&plain).volume;
    assert!((v0 - arm_volume(0.0)).abs() < 1e-3 * v0, "{v0} vs {}", arm_volume(0.0));
    let flat = plain.face_ids().map(|f| plain.face_id_str(f)).find(|n| n.starts_with("F6.")).unwrap();
    let mut seen = vec![];
    for a in [3.0f64, -3.0] {
        let (b, errs) = build(Some((flat.clone(), a)));
        assert!(errs.is_empty(), "{a} deg: {errs:?}");
        let b = b.unwrap();
        assert_eq!(ck_check::validate(&b, 1e-6).len(), 0);
        let v = ck_topo::mass::mass_props(&b).volume;
        let want = [a, -a].map(|a| arm_volume(a.to_radians())).into_iter().min_by(|x, y| (x - v).abs().total_cmp(&(y - v).abs())).unwrap();
        assert!((v - want).abs() < 1e-3 * want, "{a} deg: {v} vs {want}");
        seen.push(want);
    }
    assert!(seen[0] != seen[1], "both signs lean the same way");
}
