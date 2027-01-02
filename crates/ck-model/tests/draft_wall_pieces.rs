//! A round wall that slots cut into pieces, under a slanted top, drafted: the slanted rim of each piece is a curve without a
//! simple image in the cone's parameters while its foot has one, and the two have to lie on the same turn round the cone.
//! They did not where the draft pulls against the wall's own axis and the outline of the piece starts at the rim (an imported
//! solid's may start anywhere), and the body came out inside out and was refused.

use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

const R: f64 = 30.0;

/// A disc (radius 30, 20 high) with its top cut off at z = 12 + x / 10 and three slots 8 wide, 10 deep into its wall; `over`:
/// the same turned upside down (the slant at the foot of the extrude, its flat end at z = 20).
fn disc(over: bool, draft: &str) -> (Option<Body>, Vec<String>) {
    let rect = |id: &str, plane: &str, p: [(f64, f64); 4]| {
        let pts: Vec<String> = p.iter().enumerate().map(|(i, q)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, q.0, q.1)).collect();
        let es: Vec<String> = (0..4).map(|i| format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % 4)).collect();
        format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"{plane}"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, pts.join(","), es.join(","))
    };
    let mut fs = vec![
        format!(r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"w","c":"c","r":{R}}}],"constraints":[]}}"#),
        r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20}"#.to_string(),
        if over {
            rect("F3", "front", [(-50.0, 13.0), (-50.0, -20.0), (50.0, -20.0), (50.0, 3.0)])
        } else {
            rect("F3", "front", [(-50.0, 7.0), (50.0, 17.0), (50.0, 40.0), (-50.0, 40.0)])
        },
        r#"{"type":"extrude","id":"F4","op":"cut","sketch":"F3","end":"throughBoth"}"#.to_string(),
    ];
    for (k, (x0, x1, y0, y1)) in [(20.0, 40.0, -4.0, 4.0), (-40.0, -20.0, -4.0, 4.0), (-4.0, 4.0, 20.0, 40.0)].into_iter().enumerate() {
        let (a, b) = (5 + 2 * k, 6 + 2 * k);
        fs.push(rect(&format!("F{a}"), "top", [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]));
        fs.push(format!(r#"{{"type":"extrude","id":"F{b}","op":"cut","sketch":"F{a}","end":"throughBoth"}}"#));
    }
    fs.push(format!(r#"{{"type":"plane","id":"F11","mode":"offset","base":{{"kind":"std","id":"top"}},"offset":{}}}"#, if over { 20 } else { 0 }));
    fs.extend((!draft.is_empty()).then(|| draft.to_string()));
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, fs.join(","))).unwrap();
    let mut br = Brep::new();
    let r = regen::regen(&part, &RegenOpts::default(), &mut br);
    (br.body, r.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect())
}

/// Its volume with the wall leaning in by `a` (radians) from the bottom up, summed over columns in the plane of the slant.
fn volume(a: f64) -> f64 {
    const N: usize = 3000;
    let (top, side) = (15.5, 33.0);
    let (dz, dx) = (top / N as f64, 2.0 * side / N as f64);
    let mut v = 0.0;
    for i in 0..N {
        let z = (i as f64 + 0.5) * dz;
        let r = R - z * a.tan();
        for j in 0..N {
            let x = -side + (j as f64 + 0.5) * dx;
            if z > 12.0 + x / 10.0 || x.abs() >= r {
                continue;
            }
            let h = (r * r - x * x).sqrt();
            let slots = if x.abs() > 20.0 { 2.0 * h.min(4.0) } else if x.abs() < 4.0 { (h - 20.0).max(0.0) } else { 0.0 };
            v += 2.0 * h - slots;
        }
    }
    v * dz * dx
}

#[test]
fn pieces_of_a_round_wall_draft_under_a_slanted_top() {
    for over in [false, true] {
        let (plain, errs) = disc(over, "");
        assert!(errs.is_empty(), "{errs:?}");
        let plain = plain.unwrap();
        let wall: Vec<String> = plain.face_ids().filter(|&f| matches!(plain.face(f).surface, ck_geom::surface::Surface::Cylinder { .. })).map(|f| plain.face_id_str(f)).collect();
        assert_eq!(wall.len(), 3, "{wall:?}");
        let v0 = ck_topo::mass::mass_props(&plain).volume;
        assert!((v0 - volume(0.0)).abs() < 1e-4 * v0, "{v0} vs {}", volume(0.0));
        let faces = wall.iter().map(|w| format!("\"{w}\"")).collect::<Vec<_>>().join(",");
        let mut signs = vec![];
        for flip in [false, true] {
            for angle in [3.0f64, -3.0, 8.0] {
                let at = format!("over {over}, flip {flip}, {angle} deg");
                let (b, errs) = disc(over, &format!(r#"{{"type":"draft","id":"F12","neutral":{{"kind":"feature","id":"F11"}},"faces":[{faces}],"angle":{angle},"flip":{flip}}}"#));
                assert!(errs.is_empty(), "{at}: {errs:?}");
                let b = b.unwrap();
                assert!(ck_check::validate(&b, 1e-6).is_empty(), "{at}: {:?}", ck_check::validate(&b, 1e-6));
                let v = ck_topo::mass::mass_props(&b).volume;
                // (which way the wall leans is the draft's own convention: in or out, by the angle)
                let lean = if v < v0 { angle.abs() } else { -angle.abs() };
                let want = volume(lean.to_radians());
                assert!((v - want).abs() < 1e-4 * want, "{at}: {v} vs {want}");
                signs.push(v < v0);
            }
        }
        // (the pull turned round leans the wall the other way)
        assert_eq!(signs, [signs[0], !signs[0], signs[0], !signs[0], signs[0], !signs[0]]);
    }
}

/// The outline of every face turned to start at each of its edges: the same solid, so the same drafted one.
#[test]
fn the_edge_an_outline_starts_from_does_not_matter() {
    for over in [false, true] {
        let plain = disc(over, "").0.unwrap();
        let wall: Vec<_> = plain.face_ids().filter(|&f| matches!(plain.face(f).surface, ck_geom::surface::Surface::Cylinder { .. })).collect();
        let (v0, base) = (ck_topo::mass::mass_props(&plain).volume, ck_geom::Vec3::new(0.0, if over { 20.0 } else { 0.0 }, 0.0));
        for up in [1.0, -1.0] {
            for turn in 0..6 {
                let mut b = plain.clone();
                for l in b.loops.iter_mut() {
                    let n = l.coedges.len().max(1);
                    l.coedges.rotate_left(turn % n);
                }
                let at = format!("over {over}, pull {up}, turned by {turn}");
                let d = ck_ops::draft::draft(&b, base, ck_geom::Vec3::new(0.0, up, 0.0), &wall, 3f64.to_radians(), 1e-6).unwrap_or_else(|e| panic!("{at}: {e:?}"));
                assert!(ck_check::validate(&d, 1e-6).is_empty(), "{at}: {:?}", ck_check::validate(&d, 1e-6));
                let v = ck_topo::mass::mass_props(&d).volume;
                let want = volume(if v < v0 { 3f64 } else { -3.0 }.to_radians());
                assert!((v - want).abs() < 1e-4 * want, "{at}: {v} vs {want}");
                // (the faces of a closed solid, as vectors, add up to nothing: a face measured between chords of its rim is
                // some 1e-7 off)
                let (sum, all) = d.face_ids().map(|f| ck_topo::mass::face_area_vector(&d, f)).fold((ck_geom::Vec3::ZERO, 0.0), |(s, a), x| (s + ck_geom::Vec3::new(x[0], x[1], x[2]), a + x[3].abs()));
                assert!(sum.len() < 1e-9 * all, "{at}: the faces do not close: {:.2e} of {all}", sum.len() / all);
            }
        }
    }
}
