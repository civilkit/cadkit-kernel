//! Opt-in bounded boolean perturbation retry (`retryPerturb: true`).
//!
//! Verifies:
//! 1. Without `retryPerturb`, behavior is 100% unchanged (no perturbation, no `booleanPerturbed` warning).
//! 2. With `retryPerturb: true`, a grazing curved-on-curved boolean that otherwise fails (internally
//!    tangent cylinders) succeeds with a valid solid (`ck_check::validate`), and emits a structured
//!    `booleanPerturbed` warning whose displacement (`<= 1e-4 mm`) and rotation (`<= 2e-6 rad`) are
//!    strictly bounded; the volume is exactly that of the perturbed tool.
//! 3. The Viviani tangent cut (sphere cut by an internally tangent cylinder) builds directly, with
//!    the exact volume, under every `retryPerturb` setting: no retry is needed, so none is reported.
//! 4. Clean, non-failing booleans with `retryPerturb: true` do NOT perturb and emit NO warning.
//! 5. `combine` features also support `retryPerturb: true`, and `retryPerturb` triggers no `unknownField`.

use std::f64::consts::PI;

use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts, RegenResult};
use ck_model::Part;
use ck_ops::boolean::perturb::{MAX_ROTATION_RAD, MAX_TRANSLATION_MM};

struct Run {
    result: RegenResult,
    brep: Brep,
}

impl Run {
    fn run(features: &str) -> Run {
        let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
        let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
        let mut brep = Brep::new();
        let result = regen::regen(&part, &RegenOpts::default(), &mut brep);
        Run { result, brep }
    }

    fn error_codes(&self) -> Vec<String> {
        self.result.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.code)).collect()
    }

    fn warning_codes(&self) -> Vec<String> {
        self.result.warnings.iter().map(|w| format!("{}:{}", w.feature, w.error.code)).collect()
    }

    fn body(&self) -> &ck_topo::body::Body {
        self.brep.body.as_ref().expect("expected solid body")
    }

    fn volume(&self) -> f64 {
        ck_topo::mass::mass_props(self.body()).volume
    }
}

fn param_num(params: &[(String, Json)], key: &str) -> f64 {
    params
        .iter()
        .find(|(k, _)| k == key)
        .and_then(|(_, v)| v.as_f64())
        .unwrap_or_else(|| panic!("missing numeric param `{key}` in {params:?}"))
}

fn assert_bounded_perturbation_warning(run: &Run, feature_id: &str) {
    assert_eq!(run.warning_codes(), vec![format!("{feature_id}:booleanPerturbed")], "warnings: {:?}", run.result.warnings);
    let w = &run.result.warnings[0].error;
    let dx = param_num(&w.params, "dx");
    let dy = param_num(&w.params, "dy");
    let dz = param_num(&w.params, "dz");
    let dist = param_num(&w.params, "distance");
    let rot = param_num(&w.params, "rotation");
    let attempt = param_num(&w.params, "attempt");

    let mag = (dx * dx + dy * dy + dz * dz).sqrt();
    assert!((mag - dist).abs() < 1e-12, "mag={mag} dist={dist}");
    assert!(dist <= MAX_TRANSLATION_MM * (1.0 + 1e-12), "displacement {dist} exceeded {MAX_TRANSLATION_MM}");
    assert!(rot <= MAX_ROTATION_RAD * (1.0 + 1e-12), "rotation {rot} exceeded {MAX_ROTATION_RAD}");
    assert!(dist > 0.0 || rot > 0.0, "perturbation must be non-zero");
    assert!(attempt >= 1.0, "attempt must be >= 1, got {attempt}");
    assert!(
        w.params.iter().any(|(k, v)| k == "detail" && v.as_str().is_some_and(|s| s.contains("perturbation"))),
        "expected detail string in {:?}",
        w.params
    );
}

/// Viviani-style internal tangency: sphere of radius 10 at the origin, cut (or intersected, `op`)
/// by a cylinder of radius 5 through both sides, its axis 5 from the centre (internally tangent to
/// the sphere along one line, touching it at a single point).
fn viviani(op: &str, extra: &str) -> String {
    format!(
        r#"{{"type":"sphere","id":"F1","op":"add","center":[0,0,0],"radius":10}},
           {{"type":"sketch","id":"S2","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":5,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":5}}],"constraints":[]}},
           {{"type":"extrude","id":"F2","op":"{op}","sketch":"S2","end":"throughBoth","depth":30{extra}}}"#
    )
}

/// Volume of a ball of radius `r` inside a cylinder of radius `r/2` whose axis passes `r/2` from the
/// centre (Viviani's solid): in polar coordinates about the ball centre the cylinder is
/// `rho <= r cos(theta)`, so V = 2 * int_{-pi/2}^{pi/2} int_0^{r cos} sqrt(r^2 - rho^2) rho d(rho) d(theta)
/// = (2/3) r^3 * int (1 - |sin|^3) d(theta) = (2 pi / 3 - 8 / 9) r^3.
fn viviani_removed(r: f64) -> f64 {
    (2.0 * PI / 3.0 - 8.0 / 9.0) * r * r * r
}

/// Area common to two discs of radii `r1`, `r2` whose centres are `d` apart (partial overlap).
fn disc_overlap(r1: f64, r2: f64, d: f64) -> f64 {
    let a = r1 * r1 * ((d * d + r1 * r1 - r2 * r2) / (2.0 * d * r1)).acos();
    let b = r2 * r2 * ((d * d + r2 * r2 - r1 * r1) / (2.0 * d * r2)).acos();
    a + b - 0.5 * ((-d + r1 + r2) * (d + r1 - r2) * (d - r1 + r2) * (d + r1 + r2)).sqrt()
}

/// Exact volume left by the tangent-cylinders cut (r=10 host, r=5 tool at (5, 0), both 10 deep, the
/// sketch on the top plane so the extrude axis is world Y) once the tool is moved by the
/// translation in the `booleanPerturbed` warning: the tool leaves a skin `|dy|` thick at one end, and
/// its sliver pushed outside the host removes nothing.
fn perturbed_tangent_cylinders_volume(run: &Run) -> f64 {
    let w = &run.result.warnings[0].error;
    assert_eq!(param_num(&w.params, "rotation"), 0.0, "volume formula assumes a pure translation: {:?}", w.params);
    let (dx, dy, dz) = (param_num(&w.params, "dx"), param_num(&w.params, "dy"), param_num(&w.params, "dz"));
    let d = ((5.0 + dx).powi(2) + dz * dz).sqrt();
    let overlap = if d + 5.0 <= 10.0 { PI * 25.0 } else { disc_overlap(10.0, 5.0, d) };
    PI * 100.0 * 10.0 - overlap * (10.0 - dy.abs())
}

fn count_faces(body: &ck_topo::body::Body, pred: fn(&ck_geom::surface::Surface) -> bool) -> usize {
    body.faces.iter().filter(|f| f.alive && pred(&f.surface)).count()
}

/// Internally tangent vertical cylinders: r=10 at (0,0) cut by r=5 at (5,0) (tangent along x=10).
fn tangent_cylinders_cut(extra: &str) -> String {
    format!(
        r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":10}}],"constraints":[]}},
           {{"type":"extrude","id":"F1","op":"add","sketch":"S1","end":"blind","depth":10}},
           {{"type":"sketch","id":"S2","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":5,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":5}}],"constraints":[]}},
           {{"type":"extrude","id":"F2","op":"cut","sketch":"S2","end":"blind","depth":10,"flip":true{extra}}}"#
    )
}

#[test]
fn default_without_retry_perturb_is_unchanged() {
    for (name, features) in [
        ("cyls_omitted", tangent_cylinders_cut("")),
        ("cyls_false", tangent_cylinders_cut(r#","retryPerturb":false"#)),
    ] {
        let r = Run::run(&features);
        assert_eq!(r.error_codes(), vec!["F2:booleanFailed"], "{name}");
        assert!(r.warning_codes().is_empty(), "{name}: {:?}", r.warning_codes());
    }
}

/// The Viviani tangent cut used to fail without the retry and be rescued by it; the sphere/cylinder
/// intersection now handles the tangency directly. Both what remains and what the cut takes away
/// (the same tool as `intersect`) must be exact, valid, and unperturbed for every setting.
#[test]
fn viviani_tangent_cut_builds_directly_with_exact_volume_for_every_retry_perturb_setting() {
    use ck_geom::surface::Surface;
    let r = 10.0;
    let ball = 4.0 / 3.0 * PI * r * r * r;
    for (name, extra) in [("omitted", ""), ("false", r#","retryPerturb":false"#), ("true", r#","retryPerturb":true"#)] {
        for (op, expected, spheres, cylinders) in
            [("cut", ball - viviani_removed(r), 1, 1), ("intersect", viviani_removed(r), 2, 1)]
        {
            let run = Run::run(&viviani(op, extra));
            assert!(run.error_codes().is_empty(), "{op}/{name}: errors {:?}", run.error_codes());
            assert!(run.warning_codes().is_empty(), "{op}/{name}: must not perturb: {:?}", run.warning_codes());
            let issues = ck_check::validate(run.body(), 1e-6);
            assert!(issues.is_empty(), "{op}/{name}: validation issues: {issues:?}");
            assert!(ck_topo::check::check(run.body(), 1e-6).is_empty(), "{op}/{name}: topology check");
            let v = run.volume();
            assert!((v - expected).abs() < 1e-5, "{op}/{name}: vol={v} expected={expected} diff={}", v - expected);
            assert_eq!(count_faces(run.body(), |s| matches!(s, Surface::Sphere { .. })), spheres, "{op}/{name}: sphere faces");
            assert_eq!(count_faces(run.body(), |s| matches!(s, Surface::Cylinder { .. })), cylinders, "{op}/{name}: cylinder faces");
            assert_eq!(run.body().faces.iter().filter(|f| f.alive).count(), spheres + cylinders, "{op}/{name}: no other faces");
        }
    }
}

#[test]
fn retry_perturb_rescues_tangent_cylinders_cut_with_valid_solid() {
    let r = Run::run(&tangent_cylinders_cut(r#","retryPerturb":true"#));
    assert!(r.error_codes().is_empty(), "errors: {:?}", r.error_codes());
    let issues = ck_check::validate(r.body(), 1e-6);
    assert!(issues.is_empty(), "validation issues: {issues:?}");
    assert!(ck_topo::check::check(r.body(), 1e-6).is_empty());

    assert_bounded_perturbation_warning(&r, "F2");
    // Exactly the perturbed tool's cut, and within the perturbation's reach of the unperturbed one.
    let exact = perturbed_tangent_cylinders_volume(&r);
    assert!((r.volume() - exact).abs() < 1e-6, "vol={} exact for the perturbed tool={exact}", r.volume());
    let unperturbed = PI * (10.0 * 10.0 - 5.0 * 5.0) * 10.0;
    assert!((r.volume() - unperturbed).abs() < 25.0 * PI * MAX_TRANSLATION_MM * 1.01, "vol={} unperturbed={unperturbed}", r.volume());
}

#[test]
fn clean_boolean_with_retry_perturb_does_not_perturb_or_warn() {
    // Non-tangent concentric hole cut in a cylinder.
    let mk = |extra: &str| {
        format!(
            r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":10}}],"constraints":[]}},
               {{"type":"extrude","id":"F1","op":"add","sketch":"S1","end":"blind","depth":10}},
               {{"type":"sketch","id":"S2","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":4}}],"constraints":[]}},
               {{"type":"extrude","id":"F2","op":"cut","sketch":"S2","end":"blind","depth":10,"flip":true{extra}}}"#
        )
    };
    let plain = Run::run(&mk(""));
    let opt_in = Run::run(&mk(r#","retryPerturb":true"#));
    assert!(plain.error_codes().is_empty(), "{:?}", plain.error_codes());
    assert!(opt_in.error_codes().is_empty(), "{:?}", opt_in.error_codes());
    assert!(opt_in.warning_codes().is_empty(), "clean boolean must not warn: {:?}", opt_in.warning_codes());
    assert!((plain.volume() - opt_in.volume()).abs() < 1e-12, "plain={} opt_in={}", plain.volume(), opt_in.volume());
    assert!(ck_check::validate(opt_in.body(), 1e-6).is_empty());
}

#[test]
fn combine_feature_supports_retry_perturb() {
    let mk = |extra: &str| {
        format!(
            r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":10}}],"constraints":[]}},
               {{"type":"extrude","id":"F1","op":"newBody","body":"Host","sketch":"S1","end":"blind","depth":10}},
               {{"type":"sketch","id":"S2","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":5,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":5}}],"constraints":[]}},
               {{"type":"extrude","id":"F2","op":"newBody","body":"Tool","sketch":"S2","end":"blind","depth":10}},
               {{"type":"combine","id":"C1","op":"cut","target":{{"body":"Host"}},"tools":[{{"body":"Tool"}}]{extra}}}"#
        )
    };
    let plain = Run::run(&mk(""));
    assert_eq!(plain.error_codes(), vec!["C1:booleanFailed"]);
    assert!(plain.warning_codes().is_empty());

    let retried = Run::run(&mk(r#","retryPerturb":true"#));
    assert!(retried.error_codes().is_empty(), "{:?}", retried.error_codes());
    assert!(ck_check::validate(retried.body(), 1e-6).is_empty());
    assert!(ck_topo::check::check(retried.body(), 1e-6).is_empty());
    assert_bounded_perturbation_warning(&retried, "C1");
    let exact = perturbed_tangent_cylinders_volume(&retried);
    assert!((retried.volume() - exact).abs() < 1e-6, "vol={} exact for the perturbed tool={exact}", retried.volume());
}
