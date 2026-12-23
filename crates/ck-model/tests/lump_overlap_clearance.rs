//! The `distance` query between two lumps of one body says `intersects` (clearance 0) when the solids share volume
//! but their boundaries were not found to touch: two balls overlapping by 1e-4 (the crossing circle is too small for the
//! sampled minimiser), a ball 1e-4 bigger than the spherical void it sits in (the boundaries never meet), a ball sunk
//! 0.01 into a block. Solids 1e-3 apart still report that gap, and so does a ball just off centre in its socket.
use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;

fn body(features: &str) -> ck_topo::body::Body {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Brep::new();
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(r.errors.is_empty(), "{:?}", r.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    let b = ex.body.expect("a body");
    assert_eq!(b.num_lumps(), 2);
    b
}

fn ball(id: &str, name: &str, c: [f64; 3], r: f64) -> String {
    format!(r#"{{"type":"sphere","id":"{id}","op":"newBody","body":"{name}","center":[{},{},{}],"radius":{r}}}"#, c[0], c[1], c[2])
}

fn lump_distance(b: &ck_topo::body::Body) -> (f64, bool) {
    let r = ck_ops::analysis::distance_reply(b, None, &ck_json::parse(r#"{"a":"lump:0","b":"lump:1"}"#).unwrap()).unwrap();
    (r.get_f64("distance").unwrap(), r.get("intersects") == Some(&Json::Bool(true)))
}

#[test]
fn balls_overlapping_by_1e4_intersect() {
    for off in [[0.0, 0.0, 0.0], [100000.0, -200000.0, 50000.0]] {
        let b = body(&format!("{},{}", ball("F1", "A", off, 10.0), ball("F2", "B", [off[0] + 15.9999, off[1], off[2]], 6.0)));
        assert_eq!(lump_distance(&b), (0.0, true), "offset {off:?}");
    }
}

#[test]
fn balls_1e3_apart_keep_the_gap() {
    let b = body(&format!("{},{}", ball("F1", "A", [0.0; 3], 10.0), ball("F2", "B", [16.001, 0.0, 0.0], 6.0)));
    let (d, hit) = lump_distance(&b);
    assert!(!hit && (d - 1e-3).abs() < 1e-7, "{d} {hit}");
}

#[test]
fn ball_in_a_tight_socket_intersects() {
    let b = body(&format!(
        r#"{{"type":"box","id":"F1","op":"newBody","body":"A","center":[20,20,20],"size":[40,40,40]}},
           {{"type":"sphere","id":"F2","op":"cut","target":[{{"body":"A"}}],"center":[20,20,20],"radius":10}},
           {}"#,
        ball("F3", "B", [20.0, 20.0, 20.0], 10.0001)
    ));
    assert_eq!(lump_distance(&b), (0.0, true));
}

#[test]
fn ball_sunk_into_a_block_intersects() {
    let b = body(&format!(
        r#"{{"type":"box","id":"F1","op":"newBody","body":"A","center":[30,20,12.5],"size":[60,40,25]}},{}"#,
        ball("F2", "B", [30.0, 20.0, 32.99], 8.0)
    ));
    assert_eq!(lump_distance(&b), (0.0, true));
}

/// A ball just off centre in a spherical socket: the two spheres are nearly concentric, where going back and forth
/// between closest points barely converges. The gap is `10 - radius - |offset|`, from `distance` and `clearance` alike.
#[test]
fn ball_off_centre_in_a_socket_reports_the_gap() {
    for (off, r) in [([0.03, 0.0, -0.04], 9.9), ([0.01, 0.02, -0.02], 9.9), ([0.06, 0.0, -0.08], 9.899), ([0.0003, 0.0, -0.0004], 9.999)] {
        let b = body(&format!(
            r#"{{"type":"box","id":"F1","op":"newBody","body":"A","center":[0,0,-6],"size":[30,30,12]}},
               {{"type":"sphere","id":"F2","op":"cut","target":[{{"body":"A"}}],"center":[0,0,0],"radius":10}},
               {}"#,
            ball("F3", "B", off, r)
        ));
        let gap = 10.0 - r - f64::sqrt(off.iter().map(|x| x * x).sum());
        let (d, hit) = lump_distance(&b);
        assert!(!hit && (d - gap).abs() < 1e-6, "distance {d}, gap {gap}, offset {off:?}");
        let c = ck_ops::analysis::clearance_reply(&b, &ck_json::parse(r#"{"min":1}"#).unwrap()).unwrap();
        let d = c.get_arr("pairs").unwrap()[0].get_f64("distance").unwrap();
        assert!((d - gap).abs() < 1e-6, "clearance {d}, gap {gap}, offset {off:?}");
    }
}
