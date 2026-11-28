//! A rim made of degree-2 B-splines (a control-point spline of three points): the in-place rim builder works on cubic pieces and
//! used to index a fourth control point that a quadratic piece does not have (a panic, which traps the wasm kernel).
//! The round must build (or be refused with a reason), never panic.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

const TOP: &str = r#"{"kind":"std","id":"top"}"#;
const FACE1: &str = r#"{"kind":"face","id":"E1.C1"}"#;

fn run(feats: &str) -> (Option<Body>, Vec<String>) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{feats}]}}"#);
    let part = Part::parse(&src).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    (br.body, res.errors.iter().map(|e| e.error.code.to_string()).collect())
}

fn base() -> String {
    let rect = r#"{"type":"sketch","id":"S1","plane":{"kind":"std","id":"top"},"constraints":[],"points":[{"id":"a","x":0,"y":0},{"id":"b","x":100,"y":0},{"id":"c","x":100,"y":80},{"id":"d","x":0,"y":80}],"entities":[{"type":"line","id":"l1","p1":"a","p2":"b"},{"type":"line","id":"l2","p1":"b","p2":"c"},{"type":"line","id":"l3","p1":"c","p2":"d"},{"type":"line","id":"l4","p1":"d","p2":"a"}]}"#;
    let boss = format!(
        r#"{{"type":"sketch","id":"S2","plane":{FACE1},"constraints":[],"points":[{{"id":"a","x":30,"y":30}},{{"id":"b","x":50,"y":60}},{{"id":"c","x":70,"y":30}}],"entities":[{{"type":"cvspline","id":"e1","pts":["a","b","c"],"degree":2}},{{"type":"line","id":"e2","p1":"c","p2":"a"}}]}}"#
    );
    let _ = TOP;
    format!(
        r#"{rect},{{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":20}},{boss},{{"type":"extrude","id":"E2","op":"add","sketch":"S2","end":"blind","depth":10}}"#
    )
}

fn rim_edges(b: &Body) -> Vec<String> {
    let fa = b.find_face("E2.C1").expect("boss cap");
    let mut out = vec![];
    for e in b.edge_ids() {
        let fs = b.edge_faces(e);
        if fs.len() != 2 || !fs.contains(&fa) {
            continue;
        }
        let other = if fs[0] == fa { fs[1] } else { fs[0] };
        if !b.face_id_str(other).starts_with("E2.S") {
            continue;
        }
        let p = b.vertex(b.edge(e).v0).p;
        out.push(format!(r#"{{"faces":["{}","{}"],"at":[{:.9},{:.9},{:.9}]}}"#, b.face_id_str(fs[0]), b.face_id_str(fs[1]), p.x, p.y, p.z));
    }
    out
}

/// (built and valid, volume change, error code and detail of the refusal)
fn round(kind: &str) -> (bool, f64, String) {
    let feats = base();
    let (b0, e0) = run(&feats);
    assert!(e0.is_empty(), "the boss does not build: {e0:?}");
    let b0 = b0.unwrap();
    let picks = rim_edges(&b0);
    assert!(picks.len() >= 2, "rim edges: {picks:?}");
    let f = format!(r#"{feats},{{"id":"FX",{kind}:1,"edges":[{}]}}"#, picks.join(","));
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{f}]}}"#);
    let mut br = Brep::new();
    let res = regen::regen(&Part::parse(&src).unwrap(), &RegenOpts::default(), &mut br);
    let v = |b: &Body| ck_topo::mass::mass_props(b).volume;
    match (br.body, res.errors.first()) {
        (Some(b), None) => {
            assert!(ck_check::validate(&b, ck_model::features::TOL).is_empty(), "invalid result");
            (true, v(&b) - v(&b0), String::new())
        }
        (_, Some(e)) => (false, 0.0, format!("{:?}", e.error)),
        _ => panic!("no body and no error"),
    }
}

/// Both rounds build (valid) and remove the volume of the rim strip: a fillet of
/// radius r takes (1 - pi/4) r^2 per mm of rim, a chamfer of distance d takes d^2 / 2 per mm. The two removals share the rim
/// length L, so their ratio is fixed and L is read back from the chamfer: it must be the outline's perimeter (the arc through
/// three points about 30 wide and 30 high, plus the 40 mm closing line: 90 to 100 mm).
#[test]
fn degree2_rim_fillet_and_chamfer_build() {
    let (fb, fdv, fe) = round(r#""type":"fillet","radius""#);
    let (cb, cdv, ce) = round(r#""type":"chamfer","distance""#);
    assert!(fb && cb, "expected both to build, got fillet {fe:?} chamfer {ce:?}");
    assert!(fdv < 0.0 && cdv < 0.0, "a convex rim round removes material: {fdv} {cdv}");
    let len = -2.0 * cdv;
    assert!((85.0..105.0).contains(&len), "rim length read from the chamfer: {len}");
    let want_fillet = -(1.0 - std::f64::consts::FRAC_PI_4) * len;
    assert!((fdv - want_fillet).abs() < 0.04 * want_fillet.abs(), "fillet volume {fdv} vs {want_fillet} from the rim length {len}");
}

/// An outline with a reflex corner (a notch cut into the underside of the arc) is not taken by the spline rim builder. A chamfer of
/// equal distances on it must say that, not that "a two-distance chamfer" is unsupported; a real two-distance chamfer still does.
fn notched() -> String {
    let rect = base().split(r#",{"type":"sketch","id":"S2""#).next().unwrap().to_string();
    let boss = format!(
        r#"{{"type":"sketch","id":"S2","plane":{FACE1},"constraints":[],"points":[{{"id":"a","x":30,"y":30}},{{"id":"b","x":50,"y":60}},{{"id":"c","x":70,"y":30}},{{"id":"d","x":50,"y":38}}],"entities":[{{"type":"cvspline","id":"e1","pts":["a","b","c"],"degree":2}},{{"type":"line","id":"e2","p1":"c","p2":"d"}},{{"type":"line","id":"e3","p1":"d","p2":"a"}}]}}"#
    );
    format!(r#"{rect},{boss},{{"type":"extrude","id":"E2","op":"add","sketch":"S2","end":"blind","depth":10}}"#)
}

fn chamfer_notched(extra: &str) -> (bool, String) {
    let feats = notched();
    let (b0, e0) = run(&feats);
    assert!(e0.is_empty(), "the notched boss does not build: {e0:?}");
    let picks = rim_edges(&b0.unwrap());
    let f = format!(r#"{feats},{{"id":"FX","type":"chamfer","distance":1{extra},"edges":[{}]}}"#, picks.join(","));
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{f}]}}"#);
    let mut br = Brep::new();
    let res = regen::regen(&Part::parse(&src).unwrap(), &RegenOpts::default(), &mut br);
    match res.errors.first() {
        Some(e) => (false, format!("{:?}", e.error)),
        None => (true, String::new()),
    }
}

#[test]
fn equal_chamfer_refusal_names_the_rim_reason() {
    let (built, text) = chamfer_notched("");
    eprintln!("NOTCH equal {built} {text}");
    assert!(!built, "this outline was expected to be declined");
    assert!(text.contains("blendUnsupported"), "{text}");
    assert!(text.contains("reflex corner"), "the real reason is named: {text}");
    assert!(!text.contains("two-distance"), "{text}");
}

#[test]
fn two_distance_chamfer_still_says_so() {
    let (built, text) = chamfer_notched(r#","chamferType":"distances","distance2":2"#);
    eprintln!("NOTCH two {built} {text}");
    assert!(!built);
    assert!(text.contains("two-distance"), "{text}");
}
