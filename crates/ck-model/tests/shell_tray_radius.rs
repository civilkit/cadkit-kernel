//! A 100 x 60 x 15 tray shelled to a 2 mm wall, its edges rounded at radii above the wall.
//!
//! Inner edges: a round of the eight inner edges only adds material inside the cavity, so the result is the analytic
//! `outer box - rounded cavity` and its box is the tray's. At radii over twice the wall the concave corner tool used to be
//! pushed through the floor and the walls and added a block outside each outer bottom corner (+315.5 mm3 at 5 mm), which
//! the checks passed.
//!
//! Outer edges: a round of the outer edges over the radius the wall can take (4.73 at a corner of three rounds, 6.82 along
//! an edge, for a 2 mm wall) opens the wall; it is refused as `blendThroughWall` with the wall's thickness and that limit.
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

const REPRO: &str = include_str!("fixtures/shell_tray_inner8_r5.ckpart");

struct Out {
    errors: Vec<regen::RegenError>,
    volume: f64,
    bbox: (ck_geom::Vec3, ck_geom::Vec3),
    issues: usize,
}

fn regen_doc(doc: &str) -> Out {
    let part = Part::parse(doc).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let b = ex.0.body.as_ref().unwrap();
    Out { errors: res.errors, volume: ck_topo::mass::mass_props(b).volume, bbox: b.bbox(), issues: ck_topo::check::check(b, 1e-6).len() }
}

/// The repro with the last feature's radius set to `r`.
fn inner(r: f64) -> Out {
    let mut j = ck_json::parse(REPRO).unwrap();
    let Json::Obj(top) = &mut j else { panic!() };
    let feats = top.iter_mut().find(|(k, _)| k == "features").map(|(_, v)| v).unwrap();
    let Json::Arr(fs) = feats else { panic!() };
    let Json::Obj(last) = fs.last_mut().unwrap() else { panic!() };
    last.iter_mut().find(|(k, _)| k == "radius").unwrap().1 = Json::Num(r);
    regen_doc(&ck_json::to_string(&j))
}

/// A box `l x w x h` with the edges along one side and at one end rounded by `r` (one end open).
fn rounded_cavity(l: f64, w: f64, h: f64, r: f64) -> f64 {
    let (a, b) = (l - 2.0 * r, w - 2.0 * r);
    let pi = std::f64::consts::PI;
    (h - r) * (a * b + 2.0 * r * (a + b) + pi * r * r) + r * a * b + (a + b) * pi * r * r / 2.0 + 2.0 * pi * r.powi(3) / 3.0
}

fn assert_tray(o: &Out, r: f64) {
    assert!(o.errors.is_empty(), "r = {r}: {:?}", o.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    assert_eq!(o.issues, 0, "r = {r}: the result is valid");
    let want = 100.0 * 60.0 * 15.0 - rounded_cavity(96.0, 56.0, 13.0, r);
    assert!((o.volume - want).abs() < 1e-6 * want, "r = {r}: volume {} against the analytic {want}", o.volume);
    let (lo, hi) = o.bbox;
    for (got, w) in [(lo.x, 0.0), (lo.y, 0.0), (lo.z, 0.0), (hi.x, 100.0), (hi.y, 60.0), (hi.z, 15.0)] {
        assert!((got - w).abs() < 1e-6, "r = {r}: the box grew: {lo:?} {hi:?}");
    }
}

#[test]
fn inner_corners_over_twice_the_wall_add_nothing_outside_the_tray() {
    for r in [3.0, 4.0, 4.5, 5.0, 6.0] {
        assert_tray(&inner(r), r);
    }
}

#[test]
fn the_exact_volume_check_knows_the_tray() {
    // the selection is one the independent check covers: straight edges between square planes, corners of three
    // concave edges, free ends at the rim
    let mut ex = Exec(Brep::new());
    let mut upto = Part::parse(REPRO).unwrap();
    upto.features.truncate(3);
    regen::regen(&upto, &RegenOpts::default(), &mut ex);
    let b = ex.0.body.clone().unwrap();
    let sel: Vec<(String, String, ck_geom::Vec3)> = vec![
        ("F2.S.e1~2".into(), "F2.S.e4~2".into(), ck_geom::Vec3::new(2.0, 2.0, 8.5)),
        ("F2.S.e1~2".into(), "F2.S.e2~1".into(), ck_geom::Vec3::new(98.0, 2.0, 8.5)),
        ("F2.S.e2~1".into(), "F2.S.e3~1".into(), ck_geom::Vec3::new(98.0, 58.0, 8.5)),
        ("F2.S.e3~1".into(), "F2.S.e4~2".into(), ck_geom::Vec3::new(2.0, 58.0, 8.5)),
        ("F2.C0~2".into(), "F2.S.e1~2".into(), ck_geom::Vec3::new(50.0, 2.0, 2.0)),
        ("F2.C0~2".into(), "F2.S.e2~1".into(), ck_geom::Vec3::new(98.0, 30.0, 2.0)),
        ("F2.C0~2".into(), "F2.S.e3~1".into(), ck_geom::Vec3::new(50.0, 58.0, 2.0)),
        ("F2.C0~2".into(), "F2.S.e4~2".into(), ck_geom::Vec3::new(2.0, 30.0, 2.0)),
    ];
    let r = 5.0;
    let dv = ck_ops::blend::validity::exact_orthogonal_dv(&b, &sel, ck_ops::blend::build::Spec::Fillet(r, ck_ops::blend::build::FilletProfile::Circular), 1e-6)
        .expect("the tray's inner edges are in the exact class");
    let want = 69888.0 - rounded_cavity(96.0, 56.0, 13.0, r);
    assert!((dv - want).abs() < 1e-9 * want, "{dv} against {want}");
}

/// The tray with its outer edges `which` rounded by `r`.
fn outer(r: f64, which: &str) -> Out {
    let vert = r#"{"faces":["F2.S.e1~1","F2.S.e4~1"],"at":[0,0,7.5]},{"faces":["F2.S.e1~1","F2.S.e2~2"],"at":[100,0,7.5]},{"faces":["F2.S.e2~2","F2.S.e3~2"],"at":[100,60,7.5]},{"faces":["F2.S.e3~2","F2.S.e4~1"],"at":[0,60,7.5]}"#;
    let bot = r#"{"faces":["F2.C0~1","F2.S.e1~1"],"at":[50,0,0]},{"faces":["F2.C0~1","F2.S.e2~2"],"at":[100,30,0]},{"faces":["F2.C0~1","F2.S.e3~2"],"at":[50,60,0]},{"faces":["F2.C0~1","F2.S.e4~1"],"at":[0,30,0]}"#;
    let edges = match which {
        "all" => format!("{vert},{bot}"),
        "vert" => vert.to_string(),
        _ => bot.to_string(),
    };
    let mut j = ck_json::parse(REPRO).unwrap();
    let Json::Obj(top) = &mut j else { panic!() };
    let feats = top.iter_mut().find(|(k, _)| k == "features").map(|(_, v)| v).unwrap();
    let Json::Arr(fs) = feats else { panic!() };
    *fs.last_mut().unwrap() = ck_json::parse(&format!(r#"{{"type":"fillet","id":"F4","radius":{r},"edges":[{edges}]}}"#)).unwrap();
    regen_doc(&ck_json::to_string(&j))
}

fn param(e: &regen::RegenError, k: &str) -> Option<Json> {
    e.error.params.iter().find(|(n, _)| n == k).map(|(_, v)| v.clone())
}

#[test]
fn outer_round_under_the_wall_limit_builds_exactly() {
    // 4.5 < 4.73: the corner sphere stays inside the 2 mm wall
    let o = outer(4.5, "all");
    assert!(o.errors.is_empty(), "{:?}", o.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    assert_eq!(o.issues, 0);
    let r: f64 = 4.5;
    let a = r * r * (1.0 - std::f64::consts::FRAC_PI_4);
    let c = r.powi(3) * (1.0 - std::f64::consts::PI / 6.0);
    let len = 4.0 * (15.0 - r) + 2.0 * (100.0 - 2.0 * r) + 2.0 * (60.0 - 2.0 * r);
    let want = 90000.0 - 96.0 * 56.0 * 13.0 - len * a - 4.0 * c;
    assert!((o.volume - want).abs() < 1e-6 * want, "{} against {want}", o.volume);
}

#[test]
fn outer_round_through_the_wall_is_refused_with_the_wall_and_the_limit() {
    for (r, which, limit) in [(5.0, "all", 4.73), (7.0, "vert", 6.82), (7.0, "bot", 6.82)] {
        let o = outer(r, which);
        assert_eq!(o.errors.len(), 1, "{which} {r}: refused");
        let e = &o.errors[0];
        assert_eq!(e.error.code, "blendThroughWall", "{which} {r}: {}", e.error.describe());
        let Some(Json::Str(detail)) = param(e, "detail") else { panic!("no detail") };
        assert!(detail.contains("2 mm thick"), "{detail}");
        assert!(matches!(param(e, "wall"), Some(Json::Str(w)) if w == "2"), "{which} {r}: the wall is named");
        let m = param(e, "maxSize").unwrap_or_else(|| panic!("{which} {r}: no maxSize: {}", e.error.describe()));
        let v = m.get("value").and_then(|v| v.as_f64()).unwrap();
        assert!((v - limit).abs() < 1e-9, "{which} {r}: the limit {v}, want {limit}");
        let Some(Json::Str(hint)) = param(e, "hint") else { panic!("no hint") };
        assert!(hint.contains(&format!("{limit}")), "{hint}");
        // and that radius builds
        assert!(outer(limit, which).errors.is_empty(), "{which}: {limit} builds");
    }
}
