//! The `surfacePatch` feature (features/patch.rs): a Bezier / B-spline patch from a control net, closed into a block.
//! Closed forms: the bicubic Bezier dome over a square of side 20 has volume 400 * sum(z_ij) / 16 (x = 20u, y = 20v,
//! and each cubic Bernstein polynomial integrates to 1/4).
mod solids_common;
use solids_common::*;

const Z: [[f64; 4]; 4] = [[4., 6., 7., 5.], [6., 14., 12., 7.], [5., 13., 16., 8.], [3., 6., 8., 6.]];

fn net() -> String {
    let rows: Vec<String> = (0..4)
        .map(|i| {
            let r: Vec<String> = (0..4).map(|j| format!("[{},{},{}]", 20.0 * i as f64 / 3.0, 20.0 * j as f64 / 3.0, Z[i][j])).collect();
            format!("[{}]", r.join(","))
        })
        .collect();
    format!("[{}]", rows.join(","))
}

fn dome(extra: &str) -> String {
    format!(r#"{{"type":"surfacePatch","id":"F1","op":"newBody","degree":3,"points":{},"closeTo":{{"origin":[0,0,0],"normal":[0,0,1]}}{extra}}}"#, net())
}

#[test]
fn the_bezier_dome_block_has_the_closed_form_volume() {
    let r = run(&dome(""));
    assert!(r.errors.is_empty() && r.valid.is_empty(), "{:?} {:?}", r.errors, r.valid);
    let want = 400.0 * Z.iter().flatten().sum::<f64>() / 16.0;
    assert!(near(r.vol, want, 1e-6), "{} vs {want}", r.vol);
    assert_eq!(r.faces.len(), 6);
    assert!(r.faces.iter().any(|(n, k)| n == "F1.S.top" && *k == "spline"), "{:?}", r.faces);
    assert!(r.faces.iter().any(|(n, k)| n == "F1.C0" && *k == "plane"), "{:?}", r.faces);
}

#[test]
fn a_rational_flat_patch_and_a_cut_by_a_box() {
    // the dome with its top sheared off by a box above z = 8: the volume is the cap below z = 8, no closed form, so
    // check it lies strictly between the flat block under 8 and the dome
    let cut = r#"{"type":"box","id":"F2","op":"cut","center":[10,10,20],"size":[40,40,24]}"#;
    let r = run(&format!("{},{}", dome(""), cut));
    assert!(r.errors.is_empty() && r.valid.is_empty(), "{:?} {:?}", r.errors, r.valid);
    assert!(r.vol > 400.0 * 3.0 && r.vol < 400.0 * 8.0, "{}", r.vol);
}

#[test]
fn a_sheet_without_closeto_is_a_surface_body() {
    let f = format!(r#"{{"type":"surfacePatch","id":"F1","degree":3,"points":{}}}"#, net());
    let r = run(&f);
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    assert_eq!(r.lumps, 0);
}

#[test]
fn bad_nets_and_floors_are_refused_with_codes() {
    assert!(ck_model::regen::KNOWN_TYPES.contains(&"surfacePatch"));
    let r = run(r#"{"type":"surfacePatch","id":"F1"}"#);
    let want = ck_model::regen::EMPTY_FEATURE_ERRORS.iter().find(|(t, _)| *t == "surfacePatch").expect("listed").1;
    assert_eq!(r.codes, [want]);
    let r = run(r#"{"type":"surfacePatch","id":"F1","degree":3,"points":[[[0,0,0],[0,1,0]],[[1,0,0],[1,1,0]]]}"#);
    assert_eq!(r.codes, ["invalidValue"], "{:?}", r.errors);
    let r = run(&dome(r#","direction":[1,0,0]"#));
    assert_eq!(r.codes, ["patchPlaneParallel"], "{:?}", r.errors);
    let f = dome("").replace(r#""origin":[0,0,0]"#, r#""origin":[0,0,10]"#);
    let r = run(&f);
    assert_eq!(r.codes, ["patchCrossesPlane"], "{:?}", r.errors);
}


// ---- closed forms of the bench control-net cases (raw feature lists as the case files hold them) ----

#[test]
fn the_saddle_drum_is_a_bilinear_patch_common_with_a_cylinder() {
    // {rho <= 8, 0 <= z <= 10 + xy/8}: the saddle averages 10 over the disc, volume 640 pi
    let r = run(r#"{"type":"surfacePatch","id":"F1","op":"newBody","points":[[[-10,-10,22.5],[-10,10,-2.5]],[[10,-10,-2.5],[10,10,22.5]]],"closeTo":{"origin":[0,0,-5],"normal":[0,0,1]},"degree":1},
  {"type":"plane","id":"F4","mode":"frame","origin":[0,0,0],"xDir":[1,0,0],"yDir":[0,1,0]},
  {"type":"sketch","id":"F2","plane":{"kind":"feature","id":"F4"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c","r":8}],"constraints":[]},
  {"type":"extrude","id":"F3","op":"intersect","sketch":"F2","end":"blind","depth":30,"flip":true}"#);
    assert!(r.errors.is_empty() && r.valid.is_empty(), "{:?} {:?}", r.errors, r.valid);
    assert!(near(r.vol, 640.0 * std::f64::consts::PI, 1e-6), "{}", r.vol);
}

#[test]
fn a_groin_vault_is_the_common_part_of_two_rational_vaults() {
    // 24^2 * 10 + 8 * integral_0^12 x (sqrt(225 - x^2) - 9) dx = 5760 + 8 * 234
    let r = run(r#"{"type":"surfacePatch","id":"F1","op":"newBody","points":[[[-12,-12,10],[-12,0,26],[-12,12,10]],[[12,-12,10],[12,0,26],[12,12,10]]],"closeTo":{"origin":[0,0,0.0],"normal":[0,0,1]},"degreeU":1,"degreeV":2,"knotsU":[0,0,1,1],"knotsV":[0,0,0,1,1,1],"weights":[[1,0.6,1],[1,0.6,1]]},
  {"type":"surfacePatch","id":"F2","op":"intersect","points":[[[12,-12,10],[0,-12,26],[-12,-12,10]],[[12,12,10],[0,12,26],[-12,12,10]]],"closeTo":{"origin":[0,0,0.0],"normal":[0,0,1]},"degreeU":1,"degreeV":2,"knotsU":[0,0,1,1],"knotsV":[0,0,0,1,1,1],"weights":[[1,0.6,1],[1,0.6,1]]}"#);
    assert!(r.errors.is_empty() && r.valid.is_empty(), "{:?} {:?}", r.errors, r.valid);
    assert!(near(r.vol, 7632.0, 1e-6), "{}", r.vol);
}

#[test]
fn two_flat_patch_slabs_unite_across_their_overlap() {
    let r = run(r#"{"type":"surfacePatch","id":"F1","op":"newBody","points":[[[0,0,4],[0,4,4],[0,5,4],[0,10,4]],[[2,0,4],[2,4,4],[2,5,4],[2,10,4]],[[7,0,4],[7,4,4],[7,5,4],[7,10,4]],[[10,0,4],[10,4,4],[10,5,4],[10,10,4]]],"closeTo":{"origin":[0,0,0.0],"normal":[0,0,1]},"degree":3},
  {"type":"surfacePatch","id":"F2","op":"add","points":[[[5,3,4],[5,4,4],[5,13,4]],[[12,3,4],[12,4,4],[12,13,4]],[[15,3,4],[15,4,4],[15,13,4]]],"closeTo":{"origin":[0,0,7],"normal":[0,0,1]},"degree":2}"#);
    assert!(r.errors.is_empty() && r.valid.is_empty(), "{:?} {:?}", r.errors, r.valid);
    assert!(near(r.vol, 700.0, 1e-6), "{}", r.vol);
}

#[test]
fn a_parameter_range_trims_the_patch() {
    // z = 1/2 + 3 s^4 / 10 + j/10 with x = s^2, over 9/100 <= x <= 1, 0 <= y <= 1: 0.6004271 (mpmath quadrature)
    let f = r#"{"type":"surfacePatch","id":"F1","op":"newBody","degreeU":4,"degreeV":1,"uRange":[0.65,1],
      "points":[[[1,0,0.8],[1,1,0.9]],[[0,0,0.2],[0,1,0.3]],[[-0.3333333333333333,0,0.8],[-0.3333333333333333,1,0.9]],[[0,0,0.2],[0,1,0.3]],[[1,0,0.8],[1,1,0.9]]],
      "closeTo":{"origin":[0,0,0],"normal":[0,0,1]}}"#;
    let r = run(f);
    assert!(r.errors.is_empty() && r.valid.is_empty(), "{:?} {:?}", r.errors, r.valid);
    assert!(near(r.vol, 0.6004271, 1e-6), "{}", r.vol);
}
