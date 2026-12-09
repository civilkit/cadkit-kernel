//! A sweep path that is one cubic Bezier curve: a `sketch3d` `cvspline` of degree 3 on four control points. The tube
//! radius is below the curve's least radius of curvature, so the volume is pi r^2 L (Pappus) with L the Bezier length.
//! Planar: P = (0,0,0), (12,-16,0), (32,-16,0), (44,0,0), speed |c'| = 12 (4 + (2t-1)^2), L = 52 exactly.
mod solids_common;
use solids_common::*;
use std::f64::consts::PI;

fn path(pts: &[[f64; 3]], extra: &str) -> String {
    let p: Vec<String> = pts.iter().enumerate().map(|(i, [x, y, z])| format!(r#"{{"id":"p{i}","x":{x},"y":{y},"z":{z}}}"#)).collect();
    let ids: Vec<String> = (0..pts.len()).map(|i| format!("\"p{i}\"")).collect();
    format!(
        r#"{{"type":"sketch3d","id":"P","points":[{}],"entities":[{{"type":"cvspline","id":"e1","pts":[{}],"degree":3{extra}}}],"constraints":[]}}"#,
        p.join(","),
        ids.join(",")
    )
}

const PIPE: &str = r#"{"type":"pipe","id":"F2","op":"newBody","path":{"kind":"sketch","id":"P"},"radius":20}"#;

#[test]
fn a_pipe_on_a_planar_cubic_bezier_has_volume_pi_r2_l() {
    let p = path(&[[0., 0., 0.], [12., -16., 0.], [32., -16., 0.], [44., 0., 0.]], "");
    let r = run(&format!("{p},{PIPE}"));
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    assert!(r.valid.is_empty(), "{:?}", r.valid);
    let want = PI * 400.0 * 52.0;
    assert!(near(r.vol, want, 1e-6), "{} vs {} ({:e})", r.vol, want, (r.vol - want) / want);
}

#[test]
fn a_twisted_cubic_bezier_pipe() {
    // |c'| = 6 (10 (1-t)^2 + 2 t (1-t) + 9 t^2): L = 40; r = 8 is below the least radius of curvature 10.28
    let p = path(&[[0., 0., 0.], [12., 16., 0.], [26., 8., 0.], [24., 0., 16.]], "");
    let r = run(&format!("{p},{}", PIPE.replace("20", "8")));
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    let want = PI * 64.0 * 40.0;
    assert!(near(r.vol, want, 1e-6), "{} vs {want}", r.vol);
}

#[test]
fn other_cvsplines_are_refused_with_a_reason() {
    let p = path(&[[0., 0., 0.], [12., -16., 0.], [32., -16., 0.]], "");
    let r = run(&format!("{p},{PIPE}"));
    assert_eq!(r.codes, ["sweepPathInvalid"], "{:?}", r.errors);
    assert!(r.errors[0].contains("cubic Bezier"), "{:?}", r.errors);
}
