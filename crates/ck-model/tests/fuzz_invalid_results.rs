//! Crash-fuzz cases (seed 7, `docs/crash-fuzz.md`) that answered `ok` with a body that fails validation: a feature that cannot give a
//! valid solid must say so with a structured error, and one that succeeds must give a valid, closed mesh.
use ck_check::tessellation::check_mesh_why;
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

/// Error codes of the regen, and the validation and mesh issues of the body it left (empty when it left an error).
fn outcome(json: &str) -> (Vec<String>, Vec<String>) {
    let part = Part::parse(json).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errors: Vec<String> = res.errors.iter().map(|e| e.error.code.clone()).collect();
    let mut issues = vec![];
    if let Some(body) = ex.0.body.clone() {
        issues.extend(ck_check::validate(&body, 1e-6).into_iter().map(|i| format!("{}: {}", i.code, i.detail)));
        let m = ck_tess::mesh::tessellate(&body).mesh;
        issues.extend(check_mesh_why(&body, &m.positions, &m.tri_face, &m.failed, &m.failed_why).into_iter().map(|i| format!("{}: {}", i.entity, i.detail)));
    }
    (errors, issues)
}

fn ok_or_valid(name: &str, json: &str) {
    let (errors, issues) = outcome(json);
    assert!(issues.is_empty(), "{name}: errors {errors:?} but the body is invalid: {issues:?}");
}

/// A pattern or mirror of a 1e-6 mm slab (the clamp of a zero or negative depth) welded the two faces of the slab together.
#[test]
fn patterns_and_mirrors_of_a_slab_refuse_or_stay_valid() {
    for (name, json) in [
        ("case_642", include_str!("fixtures/fuzz_case_642.json")),
        ("case_834", include_str!("fixtures/fuzz_case_834.json")),
        ("case_1114", include_str!("fixtures/fuzz_case_1114.json")),
        ("case_3369", include_str!("fixtures/fuzz_case_3369.json")),
        ("case_4392", include_str!("fixtures/fuzz_case_4392.json")),
    ] {
        ok_or_valid(name, json);
    }
}

/// A revolve whose profile has a line almost perpendicular to the axis over a huge radius (1e6 to 1e8 mm long, under a
/// millimetre to a few tens high) gave a cone whose semi-angle is within rounding of 90 degrees: its edges were 1e-4 to
/// 0.4 mm off the surface (`EDGE_OFF_SURFACE`, cases 1517, 1757, 2140, 3431, 4236). It is refused with the segment, the
/// error and a hint.
#[test]
fn revolve_of_a_nearly_flat_cone_is_refused() {
    for (name, json) in [
        ("case_1517", include_str!("fixtures/fuzz_case_1517.json")),
        ("case_1757", include_str!("fixtures/fuzz_case_1757.json")),
        ("case_2140", include_str!("fixtures/fuzz_case_2140.json")),
    ] {
        let part = Part::parse(json).unwrap();
        let mut ex = Exec(Brep::new());
        let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
        let e = res.errors.iter().find(|e| e.feature == "F2").unwrap_or_else(|| panic!("{name}: revolve not refused"));
        assert_eq!(e.error.code, "revolveDegenerate", "{name}");
        assert!(e.error.params.iter().any(|(k, _)| k == "hint"), "{name}: no hint");
        let (_, issues) = outcome(json);
        assert!(issues.is_empty(), "{name}: {issues:?}");
    }
}

/// A 237-degree revolve of a triangle with its apex on the axis (and a zero-length line, as the fuzz draws it: cases 1714
/// and 4935) meshed the complement of the cone wedge (TESSELLATION_OPEN). A full revolve of a cone that ends in a rim circle
/// of radius 1e-4 (case 244) meshes closed bit for bit, but the open-edge check's 1.7e-4 weld merged the rim's points and
/// reported 31 open edges.
#[test]
fn cone_wedge_and_tiny_rim_mesh_closed() {
    for (name, json) in [
        ("cone wedge 237", include_str!("fixtures/fuzz_cone_wedge_237.json")),
        ("rim 1e-4", include_str!("fixtures/fuzz_cone_rim_1e-4.json")),
    ] {
        let (errors, issues) = outcome(json);
        assert!(errors.is_empty() && issues.is_empty(), "{name}: {errors:?} {issues:?}");
    }
}

/// A revolve of 355 degrees or more of a triangle with its apex on the axis, the loop starting at the apex (either way round),
/// meshed nothing (the strip's cut fell inside the rim arc and the cover refused the loop over the apex as one that winds). It
/// meshes closed now, the mesh volume within 1 % of the exact wedge, from a small angle to just under a full turn and a full one.
#[test]
fn cone_wedge_of_355_degrees_and_more_meshes_closed() {
    for pts in [[(0, 0), (10, 0), (0, 10)], [(0, 0), (0, 10), (10, 0)]] {
        for deg in [90.0, 200.0, 350.0, 355.0, 358.0, 359.9, 359.999, 360.0] {
            let p = |i: usize| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, pts[i].0, pts[i].1);
            let json = format!(
                r#"{{"format":"ck-part","version":1,"features":[{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"front"}},"points":[{},{},{},{{"id":"a1","x":0,"y":0}},{{"id":"a2","x":0,"y":10}}],"entities":[{{"type":"line","id":"e1","p1":"p0","p2":"p1"}},{{"type":"line","id":"e2","p1":"p1","p2":"p2"}},{{"type":"line","id":"e3","p1":"p2","p2":"p0"}},{{"type":"line","id":"ax","p1":"a1","p2":"a2","construction":true}}],"constraints":[]}},{{"type":"revolve","id":"F2","op":"add","sketch":"S1","axis":"ax","angle":{deg}}}]}}"#,
                p(0),
                p(1),
                p(2)
            );
            let (errors, issues) = outcome(&json);
            assert!(errors.is_empty() && issues.is_empty(), "{pts:?} {deg}: {errors:?} {issues:?}");
            let part = Part::parse(&json).unwrap();
            let mut ex = Exec(Brep::new());
            regen::regen(&part, &RegenOpts::default(), &mut ex);
            let m = ck_tess::mesh::tessellate(ex.0.body.as_ref().unwrap()).mesh;
            let at = |k: usize, j: usize| [0, 1, 2].map(|c| m.positions[9 * k + 3 * j + c] as f64);
            let vol: f64 = (0..m.tri_face.len())
                .map(|k| {
                    let (a, b, c) = (at(k, 0), at(k, 1), at(k, 2));
                    (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0
                })
                .sum();
            let exact = std::f64::consts::PI * 1000.0 / 3.0 * deg / 360.0;
            assert!((vol.abs() - exact).abs() < 0.01 * exact, "{pts:?} {deg}: mesh volume {vol} of {exact}");
        }
    }
}

/// The slab itself is a valid solid (K22); only combining it with a second operand is refused.
#[test]
fn single_slab_stays_valid() {
    let (errors, issues) = outcome(include_str!("fixtures/fuzz_slab_only.json"));
    assert!(errors.is_empty() && issues.is_empty(), "{errors:?} {issues:?}");
}

/// A circular surface extrude thickened by 1e-5.
#[test]
fn thin_thickened_surface() {
    ok_or_valid("case_3670", include_str!("fixtures/fuzz_case_3670.json"));
}

/// A slab a little thicker than the weld tolerance (1.2 micrometres, the size of the sliver that line-tangent cylinders leave,
/// `tangent_wires_tube_wall.rs`) is a valid operand: patterning it must not be refused as a `thinFeature`. Only a slab at or
/// below the weld distance (the 1e-6 clamp of a zero depth) is refused.
#[test]
fn slab_above_the_weld_distance_is_not_refused() {
    for depth in [1.2e-6, 1.5e-6, 1.9e-6, 3e-6] {
        let json = format!(
            r#"{{"format":"ck-part","version":1,"features":[{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"p0","x":0,"y":0}},{{"id":"p1","x":10,"y":0}},{{"id":"p2","x":10,"y":-9}},{{"id":"p3","x":0,"y":-9}}],"entities":[{{"type":"line","id":"e1","p1":"p0","p2":"p1"}},{{"type":"line","id":"e2","p1":"p1","p2":"p2"}},{{"type":"line","id":"e3","p1":"p2","p2":"p3"}},{{"type":"line","id":"e4","p1":"p3","p2":"p0"}}],"constraints":[]}},{{"type":"extrude","id":"F2","op":"add","sketch":"S1","end":"blind","depth":{depth}}},{{"type":"lpattern","id":"F5","seeds":["F2"],"dir":{{"kind":"axis","axis":"x"}},"spacing":15,"count":2}}]}}"#
        );
        let part = Part::parse(&json).unwrap();
        let mut ex = Exec(Brep::new());
        let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
        for e in &res.errors {
            assert!(!e.error.params.iter().any(|(k, _)| k == "thickness"), "depth {depth}: refused as a thin feature: {}: {}", e.error.code, e.feature);
        }
    }
}

/// Partial revolves of a profile a few microns high over tens to thousands of millimetres: nearly flat cones, whose radius
/// was exact only at the line's first point, missed the rim circle at the other end by 1e-10 of the radius and the faces of
/// the solid did not close (`VECTOR_AREA_OPEN`, cases 1786 and 2112 of seed 7). The pcurves' v is now scaled so that the radius is the line's at both ends.
#[test]
fn thin_partial_revolves_close() {
    for (name, json) in [("case_1786", include_str!("fixtures/fuzz_case_1786.json")), ("case_2112", include_str!("fixtures/fuzz_case_2112.json"))] {
        let part = Part::parse(json).unwrap();
        let mut ex = Exec(Brep::new());
        let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
        assert!(res.errors.iter().all(|e| e.feature != "F2"), "{name}: revolve refused");
        let body = ex.0.body.clone().unwrap_or_else(|| panic!("{name}: no body"));
        let issues = ck_check::validate_strict(&body, 1e-6);
        assert!(issues.is_empty(), "{name}: {issues:?}");
    }
}

/// A zero-depth surface extrude thickened is a washer 1e-6 high with no straight edge. A cut of it merged its two rim
/// circles and answered with two bare cylinders, more material than before the cut and no error (cases 1237 and 3495 of
/// seed 7, found as timeouts of the validation of that body). The cut is refused and the washer stays as it was.
#[test]
fn cut_of_a_washer_thinner_than_the_weld_distance_is_refused() {
    for (name, cut, json) in [("case_1237", "F7", include_str!("fixtures/fuzz_case_1237.json")), ("case_3495", "F9", include_str!("fixtures/fuzz_case_3495.json"))] {
        let part = Part::parse(json).unwrap();
        let mut ex = Exec(Brep::new());
        let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
        let e = res.errors.iter().find(|e| e.feature == cut).unwrap_or_else(|| panic!("{name}: the cut is not refused"));
        assert_eq!(e.error.code, "booleanFailed", "{name}");
        assert!(e.error.params.iter().any(|(k, _)| k == "thickness"), "{name}: {:?}", e.error.params);
        let body = ex.0.body.clone().unwrap_or_else(|| panic!("{name}: no body"));
        assert_eq!(body.num_faces(), 4, "{name}: the washer lost faces");
    }
}

/// A fillet of the rim of a nearly flat cone that reaches the axis needs the apex as exact as the rim. The line drawn
/// from the apex is filleted; drawn towards the apex it is refused (`blendUnsupported`), and either way no invalid body.
#[test]
fn fillet_on_a_nearly_flat_cone_reaching_the_axis() {
    for (tan, angle) in [(1e4, 90.0), (1e5, 90.0), (1e5, 270.0)] {
        for (p1, p2) in [("p0", "p1"), ("p1", "p0")] {
            let h = 30.0 / tan;
            let radius = if angle > 90.0 { 0.5 } else { 0.2 };
            let json = format!(
                r#"{{"format":"ck-part","version":1,"features":[{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"p0","x":0,"y":0}},{{"id":"p1","x":30,"y":{h}}},{{"id":"p2","x":30,"y":{}}},{{"id":"p3","x":0,"y":1}},{{"id":"a1","x":0,"y":0}},{{"id":"a2","x":0,"y":1}}],"entities":[{{"type":"line","id":"e1","p1":"{p1}","p2":"{p2}"}},{{"type":"line","id":"e2","p1":"p1","p2":"p2"}},{{"type":"line","id":"e3","p1":"p2","p2":"p3"}},{{"type":"line","id":"e4","p1":"p3","p2":"p0"}},{{"type":"line","id":"ax","p1":"a1","p2":"a2","construction":true}}],"constraints":[]}},{{"type":"revolve","id":"F2","op":"add","sketch":"S1","axis":"ax","angle":{angle}}},{{"type":"fillet","id":"F3","edges":[{{"faces":["F2.S.e1","F2.C0"],"at":[15,{},0]}}],"radius":{radius}}}]}}"#,
                h + 1.0,
                0.5 * h
            );
            let (errors, issues) = outcome(&json);
            assert!(issues.is_empty(), "{tan} {angle} {p1}{p2}: {issues:?}");
            // at 270 degrees and tan 1e5 the blend is refused as `blendFailed` in either direction
            if p1 == "p0" && angle == 90.0 {
                assert!(errors.is_empty(), "{tan} {angle}: {errors:?}");
            }
        }
    }
}

/// A washer twice or two and a half times the weld distance high, cut by a box: the retry at ten times the weld merged
/// its rims and returned two bare cylinders with the whole disk's volume. It is refused and the washer stays.
#[test]
fn cut_that_only_a_looser_weld_would_answer_keeps_the_thin_washer() {
    for depth in [2e-6, 2.5e-6] {
        let json = format!(
            r#"{{"format":"ck-part","version":1,"features":[{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":10}}],"constraints":[]}},{{"type":"surfaceExtrude","id":"F2","sketch":"S1","end":"blind","depth":{depth}}},{{"type":"thicken","id":"F3","surface":"F2","thickness":5,"side":"back"}},{{"type":"box","id":"F4","op":"cut","center":[14,0,0],"size":[12,40,10]}}]}}"#
        );
        let part = Part::parse(&json).unwrap();
        let mut ex = Exec(Brep::new());
        let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
        assert!(res.errors.iter().any(|e| e.feature == "F4" && e.error.code == "booleanFailed"), "{depth}: {:?}", res.errors.iter().map(|e| &e.error.code).collect::<Vec<_>>());
        assert_eq!(ex.0.body.unwrap().num_faces(), 4, "{depth}: the washer lost faces");
    }
}
