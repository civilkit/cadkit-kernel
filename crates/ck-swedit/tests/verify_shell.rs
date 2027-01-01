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
        r#"{"id":"e2","type":"cvspline","pts":["p2","c1","c2","p3"],"degree":3,"knots":[0,0,0,0,1,1,1,1]}"#.to_string()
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

/// The plate of [`plate`] (straight side, hole at (`hx`, 30)) with its side at y = 0 drawn as two lines meeting at x = 40:
/// the same solid with one face more when the rebuild keeps the two pieces apart.
fn plate_split(hx: f64) -> Body {
    let src = format!(
        r#"[{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":0,"y":0}},{{"id":"m","x":40,"y":0}},{{"id":"p2","x":100,"y":0}},{{"id":"p3","x":100,"y":100}},{{"id":"p4","x":0,"y":100}},{{"id":"c","x":{hx},"y":30}}],"entities":[{{"id":"e0","type":"line","p1":"p1","p2":"m"}},{{"id":"e1","type":"line","p1":"m","p2":"p2"}},{{"id":"e2","type":"line","p1":"p2","p2":"p3"}},{{"id":"e3","type":"line","p1":"p3","p2":"p4"}},{{"id":"e4","type":"line","p1":"p4","p2":"p1"}},{{"id":"e5","type":"circle","c":"c","r":5}}],"constraints":[]}},
{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}}]"#
    );
    let Json::Arr(fs) = ck_json::parse(&src).unwrap() else { panic!("array expected") };
    let (body, errs) = rebuild::rebuild(&fs).unwrap();
    assert!(errs.is_empty(), "{errs:?}");
    body.expect("body")
}

#[test]
fn the_same_solid_cut_into_other_faces_is_close_not_exact() {
    let (file, ours) = (plate(100.0, 0.0, 30.0), plate_split(30.0));
    assert_ne!(file.num_faces(), ours.num_faces(), "the split side should stay two faces");
    let v = verify(&file, &ours);
    assert!(v.close && !v.exact, "exact {} close {} rel {:e} gap {:?}", v.exact, v.close, v.rel, v.sym_diff);
    assert!(v.sym_diff.is_some_and(|g| g < 1e-6 * v.vol_orig), "exact {} close {} rel {:e} gap {:?}", v.exact, v.close, v.rel, v.sym_diff);
}

#[test]
fn another_face_count_with_a_moved_hole_is_not_close() {
    // (the same volume and area exactly, one face more, the hole 1 mm away: the volume between the boundaries is not small)
    let (file, ours) = (plate(100.0, 0.0, 30.0), plate_split(31.0));
    assert_ne!(file.num_faces(), ours.num_faces());
    let v = verify(&file, &ours);
    assert!(!v.exact && !v.close, "exact {} close {} rel {:e} gap {:?}", v.exact, v.close, v.rel, v.sym_diff);
}

#[test]
fn a_comparison_out_of_time_is_no_match() {
    // the hole 0.4 mm along: equal volume and area, every face of one a little off the other's. The boolean difference
    // measures 80 mm3 between them, under a thousandth of the plate
    let (file, ours) = (plate(100.0, 0.0, 30.0), plate(100.0, 0.0, 30.4));
    let v = verify(&file, &ours);
    assert!(v.close && !v.exact && v.sym_diff.is_some_and(|d| (d - 80.0).abs() < 1.0), "{:?} {}", v.sym_diff, v.close);
    // with a clock on which the time for it is up at once, nothing is known of the difference: volume and area alone
    // do not make the two the same (on its own thread: the clock is the thread's)
    let late = std::thread::spawn(move || {
        fn clock() -> f64 {
            static T: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
            T.fetch_add(60_000, std::sync::atomic::Ordering::Relaxed) as f64
        }
        ck_core::budget::set_clock(clock);
        let v = verify(&file, &ours);
        (v.close, v.exact, v.sym_diff)
    });
    assert_eq!(late.join().unwrap(), (false, false, None));
}

#[test]
fn free_form_faces_pair_by_their_surface_without_measuring() {
    use ck_geom::surface::Surface;
    use ck_swedit::fastverify::last_deviation_work;
    // a plate with a swept bulging side, and the same with that side as a spline surface
    let swept = plate(100.0, 5.0, 30.0);
    let spline = {
        let mut b = swept.clone();
        let f = b.face_ids().find(|&f| matches!(b.face(f).surface, Surface::Extrusion { .. } | Surface::BSpline(_))).expect("the bulging side");
        let ((u0, u1), _) = b.face(f).surface.domain();
        let (lo, hi) = b.bbox();
        let r = (hi - lo).len();
        b.faces[f.idx()].surface = Surface::BSpline(Box::new(ck_geom::convert::surface_to_nurbs(&b.face(f).surface, (u0, u1), (-r, r)).unwrap()));
        for e in b.face_edges(f) {
            for c in b.edge(e).coedges.clone() {
                b.coedges[c.idx()].pcurve = None;
            }
        }
        b
    };
    for (name, body) in [("swept", &swept), ("spline", &spline)] {
        let v = verify(body, &body.clone());
        assert!(v.exact, "{name}: {:e} {:e}", v.rel, v.area_rel);
        assert_eq!(last_deviation_work(), 0, "{name}: measured point by point");
    }
    // the hole elsewhere: no pair for it
    assert!(!verify(&swept, &plate(100.0, 5.0, 31.0)).exact);
}
