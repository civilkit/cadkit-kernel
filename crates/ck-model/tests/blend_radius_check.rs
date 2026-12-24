//! A free-form round that is not at its radius from its faces is refused, never returned; a true one is kept.
//!
//! The parts of the refusal tests give a closed, valid body without the radius check: each test builds its part once with
//! the free-form refusals bypassed (no error) and once as the engine runs (refused).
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

/// Volume and error codes of the fixture, with the round of radius `r` or (`None`) without it.
fn run(r: Option<f64>) -> (f64, Vec<String>) {
    let src = include_str!("fixtures/subd_boss_slot_join.ckpart");
    let src = src.replace("\"radius\":0.6,", &format!("\"radius\":{},", r.unwrap_or(0.6)));
    let mut part = Part::parse(&src).unwrap();
    if r.is_none() {
        part.features.retain(|f| f.id != "F12");
    }
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let v = ck_topo::mass::mass_props(ex.0.body.as_ref().expect("body")).volume;
    (v, res.errors.iter().map(|e| e.error.describe()).collect())
}

/// A slot-shaped boss on a thin subdivision-surface plate (B-spline patches meeting at seams): at r 1.5 the ball reaches
/// patches beyond those the junction runs along. The true round adds 18.33 mm^3, and the check keeps it.
#[test]
fn a_true_round_reaching_more_patches_than_its_junction_is_kept() {
    let (v0, e0) = run(None);
    assert!(e0.is_empty(), "{e0:?}");
    let (v, e) = run(Some(1.5));
    assert!(e.is_empty(), "r 1.5: {e:?}");
    assert!((v - v0 - 18.33).abs() < 0.1, "r 1.5 built with the wrong volume: {}", v - v0);
}

/// Regenerate `src`: the volume, and each error's code and detail.
fn regen_src(src: &str) -> (f64, Vec<String>) {
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&Part::parse(src).unwrap(), &RegenOpts::default(), &mut ex);
    let v = ck_topo::mass::mass_props(ex.0.body.as_ref().expect("body")).volume;
    (v, res.errors.iter().map(|e| e.error.describe()).collect())
}

/// `src` builds with the free-form refusals bypassed and is refused for its radius without: the errors of the latter.
fn refused_by_the_radius_check_alone(name: &str, src: &str) -> String {
    ck_ops::blend::validity::bypass_free_form_validity_for_tests(true);
    let (_, open) = regen_src(src);
    ck_ops::blend::validity::bypass_free_form_validity_for_tests(false);
    assert!(open.is_empty(), "{name}, bypassed: {open:?}");
    let (_, errs) = regen_src(src);
    assert!(errs.len() == 1 && errs[0].starts_with("blendRadiusMismatch"), "{name}: {errs:?}");
    errs[0].clone()
}

/// A thin curved strip with a rounded end: the two sides are one smooth skin through the end. A round on one side that is
/// wider than half the strip is judged against that side only, and builds as on the strip with a flat end.
#[test]
fn the_far_side_of_a_thin_wall_is_no_support() {
    let round = include_str!("fixtures/strip_round_end_r26.ckpart");
    let sharp = include_str!("fixtures/strip_sharp_end_r26.ckpart");
    both_build_alike([("round end", round), ("sharp end", sharp)], 2.6, &[2.2, 2.6, 3.0]);
}

/// A U-shaped wall with a slot 0.5 wide: the inner face of the other arm faces the way the picked face does, and a ball in
/// the first arm runs through it. It lies across the slot, so it is no support, with the other arm's tip round or square.
#[test]
fn the_other_arm_across_a_slot_is_no_support() {
    let round = include_str!("fixtures/hairpin_round_tip_r25.ckpart");
    let square = include_str!("fixtures/hairpin_square_tip_r25.ckpart");
    both_build_alike([("round tip", round), ("square tip", square)], 2.5, &[2.2, 2.5, 3.0, 3.5]);
}

/// Three sides of the strip picked: past the end the built round is creased and far off its radius. A station on the other
/// side that sees only the cap finds no fault there, and must not outweigh the near station that does.
#[test]
fn a_station_that_sees_only_the_cap_does_not_explain_a_fault() {
    refused_by_the_radius_check_alone("strip, three sides", include_str!("fixtures/strip_three_sides_r15.ckpart"));
}

/// Both arms of a U picked round its closed end, the slot 1.5 wide: a station on the other arm sees the near arm's ball run
/// through it, and must not outweigh the station the ball belongs to.
#[test]
fn picks_on_both_arms_do_not_convict_each_other() {
    let src = include_str!("fixtures/hairpin_both_arms_r22.ckpart");
    let (v, errs) = regen_src(src);
    assert!(errs.is_empty(), "{errs:?}");
    let mut part = Part::parse(src).unwrap();
    part.features.retain(|f| f.id != "F9");
    let mut ex = Exec(Brep::new());
    regen::regen(&part, &RegenOpts::default(), &mut ex);
    let taken = ck_topo::mass::mass_props(ex.0.body.as_ref().expect("body")).volume - v;
    assert!((taken - 121.49).abs() < 0.05, "{taken}");
}

/// The two parts, differing only far from the round, build at every radius of `radii` and lose the same volume to it.
fn both_build_alike(parts: [(&str, &str); 2], written: f64, radii: &[f64]) {
    for &r in radii {
        let mut taken = vec![];
        for (name, src) in parts {
            let src = src.replace(&format!("\"radius\":{written}"), &format!("\"radius\":{r}"));
            let (v, errs) = regen_src(&src);
            assert!(errs.is_empty(), "{name}, r {r}: {errs:?}");
            let mut part = Part::parse(&src).unwrap();
            part.features.retain(|f| f.id != "F9");
            let mut ex = Exec(Brep::new());
            regen::regen(&part, &RegenOpts::default(), &mut ex);
            taken.push(ck_topo::mass::mass_props(ex.0.body.as_ref().expect("body")).volume - v);
        }
        assert!(taken[0] > 0.0 && (taken[0] - taken[1]).abs() < 1e-2, "r {r}: {taken:?}");
    }
}

/// One picked edge ending where the side goes on tangentially: the run-out past the pick is off its radius, at every radius.
/// The refusal suggests taking the whole run.
#[test]
fn a_run_out_past_the_picks_says_to_select_the_run() {
    let e = refused_by_the_radius_check_alone("strip, one edge", include_str!("fixtures/strip_tangent_end_one_edge_r1.ckpart"));
    assert!(e.contains("at the end of the picked edges"), "{e}");
}

/// A later chain's supports are the faces of the feature's input: judged on the body between chains, the earlier chain's
/// round (tangent to the walls) joined other faces into the skin and true rounds were refused.
#[test]
fn rounds_of_several_chains_that_touch_are_not_refused() {
    let doc = ck_json::parse(include_str!("fixtures/blend_cases.json")).unwrap();
    let case = doc.get("cases").unwrap().as_arr().unwrap().iter().find(|c| c.get_str("id") == Some("stepped-disc-e5+e6-fillet3")).unwrap();
    let mut features = doc.get("bases").unwrap().get(case.get_str("base").unwrap()).unwrap().as_arr().unwrap().to_vec();
    features.push(case.get("fillet").unwrap().clone());
    let src = format!(r#"{{"format":"ck-part","version":1,"features":{}}}"#, ck_json::to_string(&ck_json::Json::Arr(features)));
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&Part::parse(&src).unwrap(), &RegenOpts::default(), &mut ex);
    let errs: Vec<String> = res.errors.iter().map(|e| e.error.describe()).collect();
    assert!(errs.is_empty(), "{errs:?}");
}

/// Six edges of a cut's loop on a thin subd plate build 0.022 off the rolling ball at r 0.8. The refusal names that, not the
/// failure of a later attempt that built nothing.
#[test]
fn the_refusal_of_a_round_off_its_radius_is_the_one_reported() {
    refused_by_the_radius_check_alone("open cut, r 0.8", include_str!("fixtures/subd_open_cut_r08.ckpart"));
}

/// One picked edge of a cut in a thin subd plate, the radius larger than the wall is high: the round runs out past the edge
/// off its radius against the wall's surface carried on below the plate (0.012 at r 0.6, 0.063 at r 3).
#[test]
fn a_run_out_off_the_radius_below_a_low_wall_is_refused() {
    refused_by_the_radius_check_alone("slot, r 0.6", include_str!("fixtures/subd_cut_slot_one_edge_r06.ckpart"));
    refused_by_the_radius_check_alone("circle, r 3", include_str!("fixtures/subd_cut_circle_one_edge_r3.ckpart"));
}
