//! A plate 60 x 40 x 10 with one corner of radius 15 whose arc meets the top line `k` radians off tangent (outlines from other
//! systems and from solved sketches do, by 1e-6 to 1e-4): its rim is chamfered and rounded as if `k` were 0.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;

struct Exec(Brep);
impl FeatureExec for Exec {
    fn face_count(&self) -> Option<usize> {
        self.0.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.0.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.0.exec(s, f)
    }
}

/// The volume (a valid body) or the first error.
fn volume(features: &str) -> Result<f64, String> {
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#)).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    if let Some(e) = res.errors.first() {
        return Err(e.error.code.clone());
    }
    let b = ex.0.body.as_ref().unwrap();
    assert!(ck_topo::check::check(b, 1e-6).is_empty());
    Ok(ck_topo::mass::mass_props(b).volume)
}

/// The plate, and where its arc has its middle.
fn plate(k: f64) -> (String, [f64; 2]) {
    let r = 15.0;
    let (a, b) = ([60.0, 25.0], [45.0 - k * r, 40.0]);
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let d = f64::hypot(dx, dy);
    let h = (r * r - d * d / 4.0f64).sqrt();
    let c = [(a[0] + b[0]) / 2.0 - dy / d * h, (a[1] + b[1]) / 2.0 + dx / d * h];
    let out = [((a[0] + b[0]) / 2.0 - c[0]) / h, ((a[1] + b[1]) / 2.0 - c[1]) / h];
    let text = format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"p0","x":0,"y":0}},{{"id":"p1","x":60,"y":0}},{{"id":"p2","x":60,"y":25}},{{"id":"p3","x":{},"y":40}},{{"id":"p4","x":0,"y":40}},{{"id":"c","x":{},"y":{}}}],
"entities":[{{"type":"line","id":"e0","p1":"p0","p2":"p1"}},{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"arc","id":"e2","c":"c","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p0"}}],"constraints":[]}},
{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}}"#,
        b[0], c[0], c[1]
    );
    (text, [c[0] + r * out[0], c[1] + r * out[1]])
}

/// What the blend of the sides `sides` of the top rim takes from the plate.
fn cut(k: f64, blend: &str, sides: &[usize]) -> Result<f64, String> {
    let (base, m) = plate(k);
    let at = [[30.0, 0.0], [60.0, 12.5], m, [22.5 - 7.5 * k, 40.0], [0.0, 20.0]];
    let edges: Vec<String> = sides.iter().map(|&i| format!(r#"{{"faces":["F2.C1","F2.S.e{i}"],"at":[{},{},10]}}"#, at[i][0], at[i][1])).collect();
    let v = volume(&format!(r#"{base},{{"id":"F3",{blend},"edges":[{}]}}"#, edges.join(",")))?;
    Ok(volume(&base)? - v)
}

const CHAMFER: &str = r#""type":"chamfer","chamferType":"equal","distance":1"#;
const FILLET: &str = r#""type":"fillet","radius":1"#;

#[test]
fn a_rim_whose_arc_starts_slightly_off_tangent_is_blended_like_a_tangent_one() {
    for blend in [CHAMFER, FILLET] {
        for sides in [&[0, 1, 2, 3, 4][..], &[2, 3], &[2]] {
            let exact = cut(0.0, blend, sides).unwrap();
            for k in [1.4e-6, 1e-5, 1e-4, 1e-3, -1.4e-6, -1e-5, -1e-4, -1e-3] {
                let c = cut(k, blend, sides).unwrap_or_else(|e| panic!("{blend} {sides:?} {k}: {e}"));
                assert!((c / exact - 1.0).abs() < 1e-6 + k.abs(), "{blend} {sides:?} {k}: {c} instead of {exact}");
            }
        }
    }
}

#[test]
fn a_round_that_takes_nothing_away_is_refused() {
    // (the arc alone, its end 0.3 to 1 degree off: the boolean keeps a sliver of the round and loses the rest)
    let exact = cut(0.0, FILLET, &[2]).unwrap();
    for k in [0.004, 0.005, 0.01, 0.02] {
        if let Ok(c) = cut(k, FILLET, &[2]) {
            assert!(c > 0.5 * exact, "{k}: {c} of {exact}");
        }
    }
}
