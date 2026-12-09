//! An equal-distance chamfer on one free-form cap edge of an extruded outline that the spline rim builder does not take (the
//! outline has sharp corners and only the spline edge is picked): built by the rolling-ball path with a flat section.
//!
//! The block is the extrude of a rectangle whose top side is a cubic Bezier leaving both side lines at right angles. The wall
//! stands square to the cap, so the chamfer of distance `d` removes `d^2 / 2` per mm of the edge less `d^3 / 6` per radian of
//! the edge's turning; the Bezier starts and ends along the same direction (no net turning), and its ends meet side faces
//! square to it, where the cut ends. The removed volume is `d^2 L / 2` with `L` the Bezier's length.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

const P: [(f64, f64); 4] = [(100.0, 40.0), (70.0, 40.0), (30.0, 55.0), (0.0, 55.0)];

fn base() -> String {
    format!(
        r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"top"}},"constraints":[],"points":[{{"id":"a","x":0,"y":0}},{{"id":"b","x":100,"y":0}},{{"id":"c","x":{},"y":{}}},{{"id":"p","x":{},"y":{}}},{{"id":"q","x":{},"y":{}}},{{"id":"d","x":{},"y":{}}}],"entities":[{{"type":"line","id":"l1","p1":"a","p2":"b"}},{{"type":"line","id":"l2","p1":"b","p2":"c"}},{{"type":"cvspline","id":"s","pts":["c","p","q","d"],"degree":3}},{{"type":"line","id":"l4","p1":"d","p2":"a"}}]}},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":20}}"#,
        P[0].0, P[0].1, P[1].0, P[1].1, P[2].0, P[2].1, P[3].0, P[3].1
    )
}

fn regen(feats: &str) -> (Option<Body>, Vec<String>) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{feats}]}}"#);
    let mut br = Brep::new();
    let res = regen::regen(&Part::parse(&src).unwrap(), &RegenOpts::default(), &mut br);
    (br.body, res.errors.iter().map(|e| format!("{} {:?}", e.error.code, e.error)).collect())
}

/// The edge between the cap the sketch was drawn on and the spline wall.
fn spline_cap_edge(b: &Body) -> String {
    for e in b.edge_ids() {
        let fs = b.edge_faces(e);
        if fs.len() != 2 || !matches!(b.edge(e).curve, ck_geom::curve::Curve::BSpline(_)) {
            continue;
        }
        let (na, nb) = (b.face_id_str(fs[0]), b.face_id_str(fs[1]));
        if !(na.contains(".C") || nb.contains(".C")) {
            continue;
        }
        let p = b.edge_mid(e);
        return format!(r#"{{"faces":["{na}","{nb}"],"at":[{:.9},{:.9},{:.9}]}}"#, p.x, p.y, p.z);
    }
    panic!("no spline cap edge");
}

fn bezier_len() -> f64 {
    let n = 20000;
    let pt = |t: f64| {
        let s = 1.0 - t;
        let w = [s * s * s, 3.0 * s * s * t, 3.0 * s * t * t, t * t * t];
        (0..4).fold((0.0, 0.0), |acc, i| (acc.0 + w[i] * P[i].0, acc.1 + w[i] * P[i].1))
    };
    let mut l = 0.0;
    let mut a = pt(0.0);
    for i in 1..=n {
        let b = pt(i as f64 / n as f64);
        l += ((b.0 - a.0).powi(2) + (b.1 - a.1).powi(2)).sqrt();
        a = b;
    }
    l
}

fn chamfer(spec: &str) -> (Body, Result<Body, Vec<String>>) {
    let feats = base();
    let (b0, e0) = regen(&feats);
    assert!(e0.is_empty(), "the block does not build: {e0:?}");
    let b0 = b0.unwrap();
    let pick = spline_cap_edge(&b0);
    let (b1, e1) = regen(&format!(r#"{feats},{{"type":"chamfer","id":"F2",{spec},"edges":[{pick}]}}"#));
    (b0, if e1.is_empty() { Ok(b1.unwrap()) } else { Err(e1) })
}

#[test]
fn equal_distance_chamfer_on_one_spline_cap_edge_builds() {
    let d = 2.5;
    let (b0, r) = chamfer(&format!(r#""chamferType":"equal","distance":{d}"#));
    let b1 = r.unwrap_or_else(|e| panic!("the chamfer was refused: {e:?}"));
    let issues = ck_check::validate(&b1, ck_model::features::TOL);
    assert!(issues.is_empty(), "invalid result: {:?}", issues.iter().map(|i| format!("{} {}", i.code, i.detail)).collect::<Vec<_>>());
    assert_eq!(b0.num_faces(), 6);
    assert_eq!(b1.num_faces(), 7, "one chamfer face added");
    let v = |b: &Body| ck_topo::mass::mass_props(b).volume;
    let removed = v(&b0) - v(&b1);
    let want = d * d * bezier_len() / 2.0;
    eprintln!("removed {removed:.6}, analytic {want:.6}, diff {:.3e}", removed - want);
    assert!((removed - want).abs() < 1e-5 * want, "removed {removed}, analytic {want}");
}

/// Two distances on the same edge: the spline rim builder (which since the partial-rim work takes a round or chamfer on part of
/// a sharp-cornered rim) builds it in place. The wall stands square to the cap and the Bezier has no net turning, so the removed
/// volume is `d1 d2 L / 2` whichever face takes which distance (the turning term vanishes as for the equal chamfer).
#[test]
fn two_distance_chamfer_on_the_spline_cap_edge_builds() {
    let (d1, d2) = (2.5, 1.5);
    let (b0, r) = chamfer(&format!(r#""chamferType":"distances","distance":{d1},"distance2":{d2}"#));
    let b1 = r.unwrap_or_else(|e| panic!("the chamfer was refused: {e:?}"));
    let issues = ck_check::validate(&b1, ck_model::features::TOL);
    assert!(issues.is_empty(), "invalid result: {:?}", issues.iter().map(|i| format!("{} {}", i.code, i.detail)).collect::<Vec<_>>());
    assert_eq!(b1.num_faces(), 7, "one chamfer face added");
    let v = |b: &Body| ck_topo::mass::mass_props(b).volume;
    let removed = v(&b0) - v(&b1);
    let want = d1 * d2 * bezier_len() / 2.0;
    eprintln!("removed {removed:.6}, analytic {want:.6}, diff {:.3e}", removed - want);
    assert!((removed - want).abs() < 1e-5 * want, "removed {removed}, analytic {want}");
}
