//! A transform that is not a rigid motion is never applied silently. An inserted part's `place` frame must be a rotation
//! (unit, square, right-handed): a rank-2 frame (squashing the part flat), a stretch, a shear, a uniform scale or a mirror
//! is refused with the reason; a frame written with a few decimals (0.7071) is read as the rotation it means. A `scale`
//! whose factor squashes the body below the model tolerance along an axis, or blows it past any model size, is refused
//! and the body stays as it was. Every body that is built is checked valid with the closed-form volume.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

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

fn run(feats: &[String]) -> (Option<Body>, Vec<String>, String) {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, feats.join(","));
    let part = Part::parse(&src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs = r.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect();
    let detail = r.errors.first().and_then(|e| e.error.params.iter().find(|(k, _)| k == "detail")).and_then(|(_, v)| v.as_str().map(String::from)).unwrap_or_default();
    (ex.0.body.clone(), errs, detail)
}

fn valid_volume(b: &Option<Body>) -> f64 {
    let b = b.as_ref().expect("a body");
    let issues = ck_topo::check::check(b, 1e-6);
    assert!(issues.is_empty(), "{issues:?}");
    ck_topo::mass::mass_props(b).volume
}

const BOX: &str = r#"{"format":"ck-part","version":1,"features":[{"type":"box","id":"F1","op":"add","center":[0,0,0],"size":[10,10,10]}]}"#;
const BALL: &str = r#"{"format":"ck-part","version":1,"features":[{"type":"sphere","id":"F1","op":"add","center":[0,0,0],"radius":5}]}"#;

fn insert(part: &str, x: &str, y: &str, z: &str) -> Vec<String> {
    vec![format!(r#"{{"type":"insertPart","id":"I","name":"I","part":{part},"place":{{"o":[1,2,3],"x":{x},"y":{y},"z":{z}}}}}"#)]
}

#[test]
fn a_rotation_places_the_part_and_a_rounded_one_is_read_as_that_rotation() {
    let ball = 4.0 / 3.0 * std::f64::consts::PI * 125.0;
    for (part, want) in [(BOX, 1000.0), (BALL, ball)] {
        for (x, y, z) in [("[1,0,0]", "[0,1,0]", "[0,0,1]"), ("[0,1,0]", "[-1,0,0]", "[0,0,1]"), ("[0.7071,0.7071,0]", "[-0.7071,0.7071,0]", "[0,0,1]")] {
            let (b, errs, _) = run(&insert(part, x, y, z));
            assert!(errs.is_empty(), "{x} {y} {z}: {errs:?}");
            let v = valid_volume(&b);
            assert!((v - want).abs() < 1e-6 * want, "{x} {y} {z}: {v} vs {want}");
        }
    }
}

#[test]
fn a_rank_2_place_frame_is_refused_not_flattened() {
    for part in [BOX, BALL] {
        for (x, y, z) in [("[1,0,0]", "[0,1,0]", "[0,0,0]"), ("[1,0,0]", "[0,1,0]", "[1,0,0]"), ("[1,0,0]", "[1,0,1]", "[0,0,1]"), ("[0,0,0]", "[0,0,0]", "[0,0,0]")] {
            let (b, errs, detail) = run(&insert(part, x, y, z));
            assert_eq!(errs, ["I:invalidValue"], "{x} {y} {z}");
            assert!(detail.contains("flat"), "{detail}");
            assert!(b.is_none(), "{x} {y} {z}");
        }
    }
}

#[test]
fn a_stretching_shearing_scaling_or_mirroring_place_frame_is_refused() {
    for (x, y, z, why) in [
        ("[2,0,0]", "[0,1,0]", "[0,0,1]", "stretches"),
        ("[1,0,0]", "[0.5,1,0]", "[0,0,1]", "stretches"),
        ("[2,0,0]", "[0,2,0]", "[0,0,2]", "stretches"),
        ("[-1,0,0]", "[0,1,0]", "[0,0,1]", "mirrors"),
    ] {
        let (b, errs, detail) = run(&insert(BOX, x, y, z));
        assert_eq!(errs, ["I:invalidValue"], "{x} {y} {z}");
        assert!(detail.contains(why), "{detail}");
        assert!(b.is_none());
    }
}

#[test]
fn a_scale_that_squashes_or_overflows_the_body_is_refused_and_the_body_kept() {
    let b = r#"{"type":"box","id":"B","op":"add","center":[0,0,5],"size":[10,10,10]}"#.to_string();
    for (factor, why) in [("[1,1,1e-12]", "squashes"), ("[1,1,1e-300]", "squashes"), ("1e-12", "squashes"), ("[1,1,1e300]", "largest model size")] {
        let (body, errs, detail) = run(&[b.clone(), format!(r#"{{"type":"scale","id":"S","factor":{factor},"at":[0,0,0]}}"#)]);
        assert_eq!(errs, ["S:invalidValue"], "{factor}");
        assert!(detail.contains(why), "{factor}: {detail}");
        assert!((valid_volume(&body) - 1000.0).abs() < 1e-9, "{factor}");
    }
    // a small but real factor scales as asked: 10 x 10 x 0.01
    let (body, errs, _) = run(&[b, r#"{"type":"scale","id":"S","factor":[1,1,1e-3],"at":[0,0,0]}"#.into()]);
    assert!(errs.is_empty(), "{errs:?}");
    assert!((valid_volume(&body) - 1.0).abs() < 1e-9);
}
