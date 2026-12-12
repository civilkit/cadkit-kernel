//! A 20 x 10 x 30 box with its four vertical edges and the four edges of its top rounded at half its width (5 mm): the
//! full round with spherical ends (half cylinders at the ends and along the top, a quarter sphere at each end). It used to
//! be refused as overlapping rounds (`blendOverflow`) with a "largest radius" of 4.96 while 4.99 builds.
use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;

struct Exec(Brep);
impl regen::FeatureExec for Exec {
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

const BOX: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":20,"y":0},{"id":"p3","x":20,"y":10},{"id":"p4","x":0,"y":10}],
"entities":[{"id":"e1","type":"line","p1":"p1","p2":"p2"},{"id":"e2","type":"line","p1":"p2","p2":"p3"},{"id":"e3","type":"line","p1":"p3","p2":"p4"},{"id":"e4","type":"line","p1":"p4","p2":"p1"}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":30}"#;

const EIGHT: &str = r#"{"faces":["F2.S.e1","F2.S.e4"],"at":[0,0,15]},{"faces":["F2.S.e1","F2.S.e2"],"at":[20,0,15]},{"faces":["F2.S.e2","F2.S.e3"],"at":[20,10,15]},{"faces":["F2.S.e3","F2.S.e4"],"at":[0,10,15]},
{"faces":["F2.C1","F2.S.e1"],"at":[10,0,30]},{"faces":["F2.C1","F2.S.e3"],"at":[10,10,30]},{"faces":["F2.C1","F2.S.e4"],"at":[0,5,30]},{"faces":["F2.C1","F2.S.e2"],"at":[20,5,30]}"#;

struct Out {
    errors: Vec<regen::RegenError>,
    volume: f64,
    issues: usize,
    kinds: Vec<(String, String)>,
}

fn run(r: f64, propagate: bool) -> Out {
    let doc = format!(r#"{{"format":"ck-part","version":1,"features":[{BOX},{{"type":"fillet","id":"F3","radius":{r},"propagate":{propagate},"edges":[{EIGHT}]}}]}}"#);
    let part = Part::parse(&doc).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let b = ex.0.body.as_ref().unwrap();
    let kinds = b.face_ids().map(|f| (b.face_id_str(f), b.face(f).surface.kind().to_string())).collect();
    Out { errors: res.errors, volume: ck_topo::mass::mass_props(b).volume, issues: ck_topo::check::check(b, 1e-6).len(), kinds }
}

fn param(e: &regen::RegenError, k: &str) -> Option<Json> {
    e.error.params.iter().find(|(n, _)| n == k).map(|(_, v)| v.clone())
}

#[test]
fn half_the_width_builds_the_full_round_with_spherical_ends() {
    for propagate in [true, false] {
        let o = run(5.0, propagate);
        assert!(o.errors.is_empty(), "{:?}", o.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
        assert_eq!(o.issues, 0);
        let want = ck_model::features::box_full_round::volume(20.0, 30.0, 5.0);
        // (H - r)(2r(A - 2r) + pi r^2) + pi r^2 (A - 2r) / 2 + 2 pi r^3 / 3
        assert!((want - 5117.993877991495).abs() < 1e-9);
        assert!((o.volume - want).abs() < 1e-6 * want, "{} against {want}", o.volume);
        let count = |k: &str| o.kinds.iter().filter(|x| x.1 == k).count();
        assert_eq!((count("plane"), count("cylinder"), count("sphere")), (3, 3, 2), "{:?}", o.kinds);
        // the bottom and the two long sides keep their names; every round face is a blend face of the feature
        for n in ["F2.C0", "F2.S.e1", "F2.S.e3"] {
            assert!(o.kinds.iter().any(|x| x.0 == n), "{n} kept: {:?}", o.kinds);
        }
        assert!(o.kinds.iter().filter(|x| x.1 != "plane").all(|x| x.0.starts_with("F3.B")), "{:?}", o.kinds);
    }
}

#[test]
fn just_under_half_the_width_still_takes_the_ordinary_rounds() {
    let o = run(4.99, true);
    assert!(o.errors.is_empty());
    assert_eq!(o.issues, 0);
}

#[test]
fn over_half_the_width_is_refused_with_the_true_limit() {
    let o = run(5.5, true);
    assert_eq!(o.errors.len(), 1);
    let e = &o.errors[0];
    assert_eq!(e.error.code, "blendOverflow", "{}", e.error.describe());
    let Some(Json::Str(detail)) = param(e, "detail") else { panic!("no detail") };
    assert!(detail.contains("half the 10 mm width"), "{detail}");
    let m = param(e, "maxSize").expect("maxSize");
    assert_eq!(m.get("value").and_then(|v| v.as_f64()), Some(5.0), "the largest radius that builds is the half width");
    let Some(Json::Str(hint)) = param(e, "hint") else { panic!("no hint") };
    assert!(hint.contains("5 mm"), "{hint}");
}
