//! A chamfer or round on the cap edge of an extruded closed spline outline whose ends run into bodies joined onto it: a
//! cylinder boss over one tip of the outline, its top flush with the cap, and a slab over the other tip, extruded across the
//! outline from a profile whose spline side rises out of the cap at a slant. The picked edge is what is left of the rim
//! between them, and each end runs into a curved face of joined material. The free-form tool used to run on into that
//! material (a notch in the boss, open and non-manifold edges where the boolean did not close); it is now cut back to the
//! cylinder and to the slab's side, and the blend ends on them.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

const P: [[f64; 2]; 8] = [[50.0, 0.0], [35.0, 22.0], [0.0, 30.0], [-30.0, 22.0], [-50.0, 0.0], [-30.0, -22.0], [0.0, -30.0], [35.0, -22.0]];

fn spine() -> String {
    let points: Vec<String> = P.iter().enumerate().map(|(i, p)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, p[0], p[1])).collect();
    let ids: Vec<String> = (0..P.len()).map(|i| format!(r#""p{i}""#)).collect();
    format!(
        concat!(
            r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"top"}},"constraints":[],"points":[{}],"entities":[{{"type":"spline","id":"e1","pts":[{}],"closed":true}}]}},"#,
            r#"{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":20}}"#
        ),
        points.join(","),
        ids.join(",")
    )
}

/// A cylinder r 12 over the +x tip, from the cap (y = 20) down 30.
fn boss() -> String {
    concat!(
        r#"{"type":"plane","id":"P1","mode":"offset","base":{"kind":"std","id":"top"},"offset":20},"#,
        r#"{"type":"sketch","id":"S2","plane":{"kind":"feature","id":"P1"},"constraints":[],"points":[{"id":"c","x":46,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c","r":12}]},"#,
        r#"{"type":"extrude","id":"E2","op":"add","sketch":"S2","end":"blind","depth":30,"flip":true}"#
    )
    .to_string()
}

/// A slab over the -x tip: a profile in the front plane (a spline rising from (-38, 4) over the cap to (-72, 4), closed by a
/// line), extruded 50 across the outline.
fn slab() -> String {
    concat!(
        r#"{"type":"plane","id":"P2","mode":"offset","base":{"kind":"std","id":"front"},"offset":-25},"#,
        r#"{"type":"sketch","id":"S3","plane":{"kind":"feature","id":"P2"},"constraints":[],"points":[{"id":"a","x":-38,"y":4},{"id":"b","x":-44,"y":30},{"id":"c","x":-60,"y":38},{"id":"d","x":-76,"y":20},{"id":"e","x":-72,"y":4}],"#,
        r#""entities":[{"type":"spline","id":"e1","pts":["a","b","c","d","e"]},{"type":"line","id":"e2","p1":"e","p2":"a"}]},"#,
        r#"{"type":"extrude","id":"E3","op":"add","sketch":"S3","end":"blind","depth":50}"#
    )
    .to_string()
}

fn regen(feats: &str) -> (Option<Body>, Vec<String>) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{feats}]}}"#);
    let mut br = Brep::new();
    let res = regen::regen(&Part::parse(&src).unwrap(), &RegenOpts::default(), &mut br);
    (br.body, res.errors.iter().map(|e| format!("{} {:?}", e.error.code, e.error)).collect())
}

/// The free-form edges between the top cap and the spline wall (the rim the joined bodies left): the longest one, or all of
/// them when `all`. With their length.
fn cap_edges(b: &Body, all: bool) -> (String, f64) {
    let mut picks: Vec<(f64, String)> = vec![];
    for e in b.edge_ids() {
        let fs = b.edge_faces(e);
        if fs.len() != 2 || !matches!(b.edge(e).curve, ck_geom::curve::Curve::BSpline(_)) {
            continue;
        }
        let (na, nb) = (b.face_id_str(fs[0]), b.face_id_str(fs[1]));
        let names = [na.as_str(), nb.as_str()];
        if !(names.iter().any(|n| n.starts_with("E1.C1")) && names.iter().any(|n| n.starts_with("E1.S"))) {
            continue;
        }
        let len = b.edge_length(e);
        let p = b.edge_mid(e);
        picks.push((len, format!(r#"{{"faces":["{na}","{nb}"],"at":[{:.9},{:.9},{:.9}]}}"#, p.x, p.y, p.z)));
    }
    assert!(!picks.is_empty(), "no cap edge of the spline wall");
    picks.sort_by(|a, c| c.0.total_cmp(&a.0));
    if !all {
        picks.truncate(1);
    }
    (picks.iter().map(|x| x.1.clone()).collect::<Vec<_>>().join(","), picks.iter().map(|x| x.0).sum())
}

/// Builds `blend` on the rim left by the joined bodies of `parts` (its longest piece, or all of it): valid, `added` faces more, and the volume taken off near
/// `per_mm` times the edge's length (the ends are cut slanted by the joined bodies: within 10 %); the blend face ends on the
/// faces named `ends`.
fn builds(parts: &str, all: bool, blend: &str, per_mm: f64, added: usize, ends: &[&str]) {
    let (b0, e0) = regen(parts);
    assert!(e0.is_empty(), "the part does not build: {e0:?}");
    let b0 = b0.unwrap();
    assert!(ck_check::validate(&b0, ck_model::features::TOL).is_empty(), "the part before the blend is not valid");
    let (pick, len) = cap_edges(&b0, all);
    let t = std::time::Instant::now();
    let (b1, e1) = regen(&format!(r#"{parts},{{{blend},"edges":[{pick}]}}"#));
    let secs = t.elapsed().as_secs_f64();
    assert!(e1.is_empty(), "{blend}: refused after {secs:.1} s: {e1:?}");
    let b1 = b1.unwrap();
    let issues = ck_check::validate(&b1, ck_model::features::TOL);
    assert!(issues.is_empty(), "{blend}: invalid result {:?}", issues.iter().map(|i| format!("{} {}", i.code, i.detail)).collect::<Vec<_>>());
    assert_eq!(b1.num_faces(), b0.num_faces() + added, "{blend}: blend faces added");
    let v = |b: &Body| ck_topo::mass::mass_props(b).volume;
    let removed = v(&b0) - v(&b1);
    let want = per_mm * len;
    eprintln!("{blend}: {secs:.2} s, edge {len:.3}, removed {removed:.4}, about {want:.4}");
    assert!((removed - want).abs() < 0.1 * want, "{blend}: removed {removed}, about {want} expected");
    let blend_f = b1.face_ids().find(|&f| b1.face_id_str(f).starts_with("F9.B")).expect("blend face");
    let near: Vec<String> = b1.face_edges(blend_f).iter().flat_map(|&e| b1.edge_faces(e)).filter(|&g| g != blend_f).map(|g| b1.face_id_str(g)).collect();
    for end in ends {
        assert!(near.iter().any(|n| n.starts_with(end)), "{blend}: the blend face does not end on {end}: {near:?}");
    }
}

const CHAMFER: &str = r#""type":"chamfer","id":"F9","chamferType":"equal","distance":2"#;
const ROUND: &str = r#""type":"fillet","id":"F9","radius":2"#;
/// The section a round of radius 2 takes off a square corner.
const ROUND_SECTION: f64 = (1.0 - std::f64::consts::FRAC_PI_4) * 4.0;

#[test]
fn chamfer_of_the_rim_left_by_a_joined_boss_builds() {
    builds(&format!("{},{}", spine(), boss()), true, CHAMFER, 2.0, 2, &["E2.S"]);
}

#[test]
fn round_of_the_rim_left_by_a_joined_boss_builds() {
    builds(&format!("{},{}", spine(), boss()), true, ROUND, ROUND_SECTION, 2, &["E2.S"]);
}

#[test]
fn chamfer_of_a_cap_edge_between_a_boss_and_a_slanted_slab_builds() {
    builds(&format!("{},{},{}", spine(), boss(), slab()), false, CHAMFER, 2.0, 1, &["E2.S", "E3.S"]);
}

#[test]
fn round_of_a_cap_edge_between_a_boss_and_a_slanted_slab_builds() {
    builds(&format!("{},{},{}", spine(), boss(), slab()), false, ROUND, ROUND_SECTION, 1, &["E2.S", "E3.S"]);
}
