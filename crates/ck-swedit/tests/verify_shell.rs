//! `fastverify::close_by_shell` for a rebuild that is a few 1e-6 off in volume: the import has free-form faces where
//! the rebuild has planes (the end faces of a sheet metal bend whose line is not square to its edge), every analytic
//! surface of the import is in the rebuild with the same area, and the rest has the area of the free-form faces.

use ck_json::Json;
use ck_recog::rebuild;
use ck_swedit::fastverify::{close_by_shell, verify};
use ck_topo::body::Body;

/// A 100 x 100 x 10 plate (width `w`) whose side at x = `w` bulges by a cubic spline (control points `bulge` out; 0
/// for a straight line), with a hole of radius 5 at (`hx`, 30).
fn plate(w: f64, bulge: f64, hx: f64) -> Body {
    let side = if bulge > 0.0 {
        format!(r#"{{"id":"e2","type":"cvspline","pts":["p2","c1","c2","p3"],"degree":3,"knots":[0,0,0,0,1,1,1,1]}}"#)
    } else {
        r#"{"id":"e2","type":"line","p1":"p2","p2":"p3"}"#.to_string()
    };
    let src = format!(
        r#"[{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":0,"y":0}},{{"id":"p2","x":{w},"y":0}},{{"id":"c1","x":{x},"y":33}},{{"id":"c2","x":{x},"y":67}},{{"id":"p3","x":{w},"y":100}},{{"id":"p4","x":0,"y":100}},{{"id":"c","x":{hx},"y":30}}],"entities":[{{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{side},{{"id":"e3","type":"line","p1":"p3","p2":"p4"}},{{"id":"e4","type":"line","p1":"p4","p2":"p1"}},{{"id":"e5","type":"circle","c":"c","r":5}}],"constraints":[]}},
{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}}]"#,
        x = w + bulge
    );
    let Json::Arr(fs) = ck_json::parse(&src).unwrap() else { panic!("array expected") };
    let (body, errs) = rebuild::rebuild(&fs).unwrap();
    assert!(errs.is_empty(), "{errs:?}");
    body.expect("body")
}

#[test]
fn free_form_faces_against_planes_a_few_millionths_off() {
    let (file, ours) = (plate(100.0, 6e-4, 30.0), plate(100.0, 0.0, 30.0));
    let v = verify(&file, &ours);
    assert!(v.rel > 1e-6 && v.rel < 1e-5, "relative error {:e}", v.rel);
    let c = close_by_shell(&file, &ours, &v).expect("close");
    assert!(c.close && !c.exact);
}

#[test]
fn analytic_faces_only_are_not_close_that_way() {
    // (no free-form face in the import: a plate a few 1e-6 wider is another plate)
    let (file, ours) = (plate(100.0, 0.0, 30.0), plate(100.0003, 0.0, 30.0));
    let v = verify(&file, &ours);
    assert!(v.rel > 1e-6 && v.rel < 1e-5, "relative error {:e}", v.rel);
    assert!(close_by_shell(&file, &ours, &v).is_none());
}

#[test]
fn a_moved_hole_is_not_close() {
    // (the same volume and area to a few 1e-6, the hole's cylinder on another axis; the measures are those of the
    // bodies with the hole in place, the full comparison having told these two apart already)
    let (file, ours) = (plate(100.0, 6e-4, 30.0), plate(100.0, 0.0, 31.0));
    let v = verify(&file, &plate(100.0, 0.0, 30.0));
    assert!(v.rel > 1e-6 && v.rel < 1e-5, "relative error {:e}", v.rel);
    assert!(close_by_shell(&file, &ours, &v).is_none());
}
