//! Integration tests for the `dome` feature (G1-tangent thin-plate B-spline dome and elliptical
//! bullet dome).

use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;
use std::f64::consts::PI;

fn regen_doc(feats: &[&str]) -> (Option<Body>, Vec<String>) {
    let doc = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, feats.join(","));
    let part = Part::parse(&doc).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    (br.body, res.errors.iter().map(|e| format!("{}:{:?}", e.error.code, e.error.params)).collect())
}

fn vol(b: &Body) -> f64 {
    ck_topo::mass::signed_volume(b, &b.face_ids().collect::<Vec<_>>())
}

#[test]
fn dome_cylinder_elliptical_and_dish() {
    let s1 = r#"{"type":"sketch","id":"S1","plane":{"kind":"std","id":"top"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"c1","c":"c","r":20}],"constraints":[]}"#;
    let e1 = r#"{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":15}"#;
    let (b0, err0) = regen_doc(&[s1, e1]);
    assert!(err0.is_empty(), "{err0:?}");
    let v0 = vol(b0.as_ref().unwrap());

    // Elliptical bullet dome on cylinder: exact half-ellipsoid volume.
    let d1 = r#"{"type":"dome","id":"D1","face":"E1.C1","height":10,"elliptical":true}"#;
    let (b1, err1) = regen_doc(&[s1, e1, d1]);
    assert!(err1.is_empty(), "elliptical dome errors: {err1:?}");
    let b1 = b1.unwrap();
    assert!(ck_check::validate(&b1, 1e-6).is_empty());
    let exp = (2.0 / 3.0) * PI * 400.0 * 10.0;
    assert!((vol(&b1) - v0 - exp).abs() < 5e-3 * exp, "added {} vs {exp}", vol(&b1) - v0);

    // Reversed circular dish (negative height on legacy circular spherical-cap path).
    let d2 = r#"{"type":"dome","id":"D2","face":"E1.C1","height":-4,"elliptical":false}"#;
    let (b2, err2) = regen_doc(&[s1, e1, d2]);
    assert!(err2.is_empty(), "dish errors: {err2:?}");
    let b2 = b2.unwrap();
    assert!(ck_check::validate(&b2, 1e-6).is_empty());
    assert!(vol(&b2) < v0 - 1500.0, "dish should remove volume");
}

#[test]
fn dome_g1_tangent_on_filleted_box_top() {
    // 80 x 50 x 20 box with R = 6 top-edge fillets, then a 4 mm G1-tangent dome on the top face.
    // Should match the fillet tangents smoothly (< 1 deg error) and stay completely valid!
    let s1 = r#"{
        "type":"sketch","id":"S1","plane":{"kind":"std","id":"top"},
        "points":[{"id":"a","x":0,"y":0},{"id":"b","x":80,"y":0},{"id":"c","x":80,"y":50},{"id":"d","x":0,"y":50}],
        "entities":[
            {"type":"line","id":"e0","p1":"a","p2":"b"},{"type":"line","id":"e1","p1":"b","p2":"c"},
            {"type":"line","id":"e2","p1":"c","p2":"d"},{"type":"line","id":"e3","p1":"d","p2":"a"}
        ],"constraints":[]
    }"#;
    let e1 = r#"{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":20}"#;
    let f1 = r#"{"type":"fillet","id":"F1","radius":6,"edges":[
        {"faces":["E1.C1","E1.S.e0"],"at":[40,0,20]},
        {"faces":["E1.C1","E1.S.e1"],"at":[80,25,20]},
        {"faces":["E1.C1","E1.S.e2"],"at":[40,50,20]},
        {"faces":["E1.C1","E1.S.e3"],"at":[0,25,20]}
    ]}"#;
    let d1 = r#"{"type":"dome","id":"D1","face":"E1.C1","height":4,"tangent":true}"#;

    let (b0, err0) = regen_doc(&[s1, e1, f1]);
    assert!(err0.is_empty(), "filleted box errors: {err0:?}");
    let v0 = vol(b0.as_ref().unwrap());

    let (b1, err1) = regen_doc(&[s1, e1, f1, d1]);
    assert!(err1.is_empty(), "G1 tangent dome errors: {err1:?}");
    let b1 = b1.unwrap();
    assert!(ck_check::validate(&b1, 1e-6).is_empty());
    assert!(vol(&b1) > v0 + 2000.0, "dome should add volume");

    let dome_f = b1.face_ids().find(|&f| b1.face_id_str(f) == "D1.C0").expect("D1.C0 face");
    let ang_err = ck_ops::dome::tangent_error_deg(&b1, dome_f);
    assert!(ang_err < 1.0, "expected G1 tangent error < 1 deg on filleted top, got {ang_err:.3} deg");
}

fn rect_sketch(id: &str, plane: &str, w: f64, d: f64, dx: f64, dy: f64) -> String {
    let pts = [
        (-w / 2.0 + dx, -d / 2.0 + dy),
        (w / 2.0 + dx, -d / 2.0 + dy),
        (w / 2.0 + dx, d / 2.0 + dy),
        (-w / 2.0 + dx, d / 2.0 + dy),
    ];
    let p: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    let e: Vec<String> = (0..4).map(|i| format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % 4)).collect();
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{}],"entities":[{}],"constraints":[]}}"#, p.join(","), e.join(","))
}

#[test]
fn d1_refuses_self_intersecting_dish_and_tunnel_ceiling_dome() {
    // 1. Inward dish deeper than plate thickness (flip h=12 on a 10 mm plate) must be refused.
    let s1 = rect_sketch("S1", r#"{"kind":"std","id":"top"}"#, 40.0, 30.0, 0.0, 0.0);
    let e1 = r#"{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":10}"#;
    let d_def = r#"{"type":"dome","id":"D1","face":"E1.C1","height":12,"flip":true}"#;
    let d_sm = r#"{"type":"dome","id":"D1","face":"E1.C1","height":12,"flip":true,"elliptical":false}"#;
    let (_, err_def) = regen_doc(&[&s1, e1, d_def]);
    assert!(!err_def.is_empty(), "expected flip h=12 on 10 mm plate (default) to be refused");
    let (_, err_sm) = regen_doc(&[&s1, e1, d_sm]);
    assert!(!err_sm.is_empty(), "expected flip h=12 on 10 mm plate (smooth) to be refused");

    // 2. Dome on a tunnel ceiling taller than the 5 mm tunnel gap must be refused (h=8 > 5),
    //    while h=3 (< 5 mm gap) succeeds without self-intersection.
    let e_box = r#"{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":20}"#;
    let t_sk = r#"{"type":"sketch","id":"T1","plane":{"kind":"std","id":"front"},"points":[{"id":"p0","x":-10,"y":5},{"id":"p1","x":10,"y":5},{"id":"p2","x":10,"y":10},{"id":"p3","x":-10,"y":10}],"entities":[{"type":"line","id":"e0","p1":"p0","p2":"p1"},{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p0"}],"constraints":[]}"#;
    let t_cut = r#"{"type":"extrude","id":"T2","op":"cut","sketch":"T1","end":"throughBoth"}"#;
    let d_hit = r#"{"type":"dome","id":"D1","face":"T2.S.e2","height":8,"elliptical":false}"#;
    let (_, err_hit) = regen_doc(&[&s1, e_box, t_sk, t_cut, d_hit]);
    assert!(!err_hit.is_empty(), "expected tunnel ceiling dome h=8 (>5 gap) to be refused");

    let d_ok = r#"{"type":"dome","id":"D1","face":"T2.S.e2","height":3,"elliptical":false}"#;
    let (b_ok, err_ok) = regen_doc(&[&s1, e_box, t_sk, t_cut, d_ok]);
    assert!(err_ok.is_empty(), "expected tunnel ceiling dome h=3 (<5 gap) to succeed, got {err_ok:?}");
    assert!(ck_check::cross::self_crossing(b_ok.as_ref().unwrap()).is_none());
}

#[test]
fn d2_refuses_impossible_g1_tangent_at_small_height_and_flip_on_chamfer() {
    let s1 = rect_sketch("S1", r#"{"kind":"std","id":"top"}"#, 40.0, 40.0, 0.0, 0.0);
    let e1 = r#"{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":10}"#;
    let ch = r#"{"type":"chamfer","id":"CH","distance":3,"edges":[{"faces":["E1.C1","E1.S.e0"],"at":[0,-20,10]},{"faces":["E1.C1","E1.S.e1"],"at":[20,0,10]},{"faces":["E1.C1","E1.S.e2"],"at":[0,20,10]},{"faces":["E1.C1","E1.S.e3"],"at":[-20,0,10]}]}"#;

    // Small height h=1 with tangent:true cannot meet a 45 deg chamfer without a ~38 deg crease -> refused!
    let d_small = r#"{"type":"dome","id":"D1","face":"E1.C1","height":1,"elliptical":false,"tangent":true}"#;
    let (_, err_small) = regen_doc(&[&s1, e1, ch, d_small]);
    assert!(!err_small.is_empty(), "expected h=1 G1 tangent on 45 deg chamfer to be refused");

    // Inward flip with tangent:true on outward-sloping 45 deg chamfer -> refused!
    let d_flip = r#"{"type":"dome","id":"D1","face":"E1.C1","height":2,"flip":true,"elliptical":false,"tangent":true}"#;
    let (_, err_flip) = regen_doc(&[&s1, e1, ch, d_flip]);
    assert!(!err_flip.is_empty(), "expected flip + G1 tangent on outward chamfer to be refused");

    // Sufficient height (h=15) succeeds and achieves true G1 tangency (< 6 deg)!
    let d_ok = r#"{"type":"dome","id":"D1","face":"E1.C1","height":15,"elliptical":false,"tangent":true}"#;
    let (b_ok, err_ok) = regen_doc(&[&s1, e1, ch, d_ok]);
    assert!(err_ok.is_empty(), "expected h=15 G1 tangent on chamfer to succeed, got {err_ok:?}");
    let b_ok = b_ok.unwrap();
    let dome_f = b_ok.face_ids().find(|&f| b_ok.face_id_str(f) == "D1.C0").expect("D1.C0");
    let err_deg = ck_ops::dome::tangent_error_deg(&b_ok, dome_f);
    assert!(err_deg <= 6.0, "expected G1 tangent error <= 6 deg, got {err_deg:.2} deg");
}

#[test]
fn d3_default_dish_avoids_zero_thickness_rim_so_shell_and_fillet_succeed() {
    let s1 = rect_sketch("S1", r#"{"kind":"std","id":"top"}"#, 40.0, 30.0, 0.0, 0.0);
    let e1 = r#"{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":10}"#;
    let d1 = r#"{"type":"dome","id":"D1","face":"E1.C1","height":5,"flip":true}"#;
    let sh = r#"{"type":"shell","id":"SH","faces":["E1.C0"],"thickness":1.0}"#;
    let fv = r#"{"type":"fillet","id":"FV","radius":2,"edges":[{"faces":["E1.S.e0","E1.S.e1"],"at":[20,-15,5]}]}"#;

    let (b_dish, e_dish) = regen_doc(&[&s1, e1, d1]);
    assert!(e_dish.is_empty(), "default dish failed: {e_dish:?}");
    assert!(ck_check::cross::self_crossing(b_dish.as_ref().unwrap()).is_none());

    let (_, e_sh) = regen_doc(&[&s1, e1, d1, sh]);
    assert!(e_sh.is_empty(), "shell after default dish failed: {e_sh:?}");

    let (_, e_fv) = regen_doc(&[&s1, e1, d1, fv]);
    assert!(e_fv.is_empty(), "fillet after default dish failed: {e_fv:?}");

    // Explicit elliptical + flip on steep walls is refused clearly (would leave zero-thickness rim).
    let d_el = r#"{"type":"dome","id":"D1","face":"E1.C1","height":5,"flip":true,"elliptical":true}"#;
    let (_, e_el) = regen_doc(&[&s1, e1, d_el]);
    assert!(!e_el.is_empty(), "expected explicit elliptical+flip on vertical walls to be refused");
}

#[test]
fn d6_circular_face_preserves_legacy_spherical_cap_when_elliptical_omitted() {
    let s1 = r#"{"type":"sketch","id":"S1","plane":{"kind":"std","id":"top"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"c1","c":"c","r":10}],"constraints":[]}"#;
    let e1 = r#"{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":20}"#;
    let (b0, _) = regen_doc(&[s1, e1]);
    let v0 = vol(b0.as_ref().unwrap());
    // Exact spherical cap volume for r=10, h=4: pi*h/6*(3*r^2 + h^2)
    let cap_v = PI * 4.0 / 6.0 * (3.0 * 100.0 + 16.0);

    for extra in [
        r#""height":4"#,
        r#""height":4,"elliptical":false"#,
        r#""height":4,"flip":true"#,
        r#""height":4,"tangent":true"#,
        r#""height":4,"tangent":false"#,
    ] {
        let d = format!(r#"{{"type":"dome","id":"D1","face":"E1.C1",{extra}}}"#);
        let (b, errs) = regen_doc(&[s1, e1, &d]);
        assert!(errs.is_empty(), "legacy circular dome ({extra}) failed: {errs:?}");
        let dv = vol(b.as_ref().unwrap()) - v0;
        assert!((dv - cap_v).abs() < 1e-2 * cap_v, "legacy circular dome ({extra}) changed volume: {dv} vs {cap_v}");
    }
}

#[test]
fn thin_face_refused_fast_and_c_shape_is_position_invariant() {
    // 1. Thin hostile face 100 x 0.0005 must be refused immediately without allocating gigabytes.
    let s_thin = rect_sketch("S1", r#"{"kind":"std","id":"top"}"#, 100.0, 0.0005, 0.0, 0.0);
    let e_thin = r#"{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":5}"#;
    let d_thin = r#"{"type":"dome","id":"D1","face":"E1.C1","height":1,"elliptical":false}"#;
    let (_, e1) = regen_doc(&[&s_thin, e_thin, d_thin]);
    assert!(!e1.is_empty(), "expected 100x0.0005 thin strip dome to be refused");

    // 2. C-shape outcome must not depend on world translation (0,0) vs (3000,0).
    let run_c = |dx: f64, dy: f64| -> bool {
        let pts = [(0.0, 0.0), (30.0, 0.0), (30.0, 6.0), (6.0, 6.0), (6.0, 24.0), (30.0, 24.0), (30.0, 30.0), (0.0, 30.0)];
        let p: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, x + dx, y + dy)).collect();
        let e: Vec<String> = (0..pts.len()).map(|i| format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % pts.len())).collect();
        let sk = format!(r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"top"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, p.join(","), e.join(","));
        let ex = r#"{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":10}"#;
        let dm = r#"{"type":"dome","id":"D1","face":"E1.C1","height":8}"#;
        let (_, errs) = regen_doc(&[&sk, ex, dm]);
        errs.is_empty()
    };
    assert_eq!(run_c(0.0, 0.0), run_c(3000.0, 0.0), "dome accept/refuse must not depend on part position");
}

#[test]
fn reply11_refuses_mesh_crossing_self_intersections() {
    // 1. L-shape 10 mm thick, dome height -11: breaks through bottom -> refused.
    {
        let pts = [(0.0, 0.0), (40.0, 0.0), (40.0, 10.0), (10.0, 10.0), (10.0, 40.0), (0.0, 40.0)];
        let p: Vec<String> = pts.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
        let e: Vec<String> = (0..pts.len()).map(|i| format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % pts.len())).collect();
        let sk = format!(r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"top"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, p.join(","), e.join(","));
        let ex = r#"{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":10}"#;
        let dm = r#"{"type":"dome","id":"D1","face":"E1.C1","height":-11}"#;
        let (_, errs) = regen_doc(&[&sk, ex, dm]);
        assert!(!errs.is_empty(), "expected L-shape height -11 break-through dome to be refused");
    }

    // 2. Box with through-hole (10 mm thick), dome height -12: breaks through bottom -> refused.
    {
        let s1 = rect_sketch("S1", r#"{"kind":"std","id":"top"}"#, 60.0, 40.0, 0.0, 0.0);
        let e1 = r#"{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":10}"#;
        let sh = r#"{"type":"sketch","id":"SH","plane":{"kind":"face","id":"E1.C1"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"c1","c":"c","r":6}],"constraints":[]}"#;
        let eh = r#"{"type":"extrude","id":"EH","op":"cut","sketch":"SH","end":"throughAll"}"#;
        let dm = r#"{"type":"dome","id":"D1","face":"E1.C1","height":-12}"#;
        let (_, errs) = regen_doc(&[&s1, e1, sh, eh, dm]);
        assert!(!errs.is_empty(), "expected box+hole height -12 break-through dome to be refused");
    }

    // 3. Tunnel with through-hole, dome height 8 on tunnel ceiling: crosses floor -> refused.
    {
        let s1 = rect_sketch("S1", r#"{"kind":"std","id":"top"}"#, 60.0, 40.0, 0.0, 0.0);
        let e1 = r#"{"type":"extrude","id":"E1","op":"add","sketch":"S1","end":"blind","depth":20}"#;
        let t1 = r#"{"type":"sketch","id":"T1","plane":{"kind":"std","id":"front"},"points":[{"id":"p0","x":-10,"y":5},{"id":"p1","x":10,"y":5},{"id":"p2","x":10,"y":10},{"id":"p3","x":-10,"y":10}],"entities":[{"type":"line","id":"e0","p1":"p0","p2":"p1"},{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p0"}],"constraints":[]}"#;
        let t2 = r#"{"type":"extrude","id":"T2","op":"cut","sketch":"T1","end":"throughBoth"}"#;
        let sh = r#"{"type":"sketch","id":"SH","plane":{"kind":"face","id":"E1.C1"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"c1","c":"c","r":3}],"constraints":[]}"#;
        let eh = r#"{"type":"extrude","id":"EH","op":"cut","sketch":"SH","end":"throughAll"}"#;
        let dm = r#"{"type":"dome","id":"D1","face":"T2.S.e2","height":8}"#;
        let (_, errs) = regen_doc(&[&s1, e1, t1, t2, sh, eh, dm]);
        assert!(!errs.is_empty(), "expected tunnel+hole ceiling dome height 8 to be refused");
    }
}
