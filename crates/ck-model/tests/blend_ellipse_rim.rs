//! Regression tests for extruded ellipse closest-point near the u=2*pi seam,
//! containment classification, and elliptical-rim fillets and chamfers.
use ck_geom::curve::Curve;
use ck_geom::surface::Surface;
use ck_geom::{Frame, Vec3};
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

fn regen_doc(doc: &str) -> (Option<Body>, Vec<String>) {
    let part = Part::parse(doc).unwrap();
    let mut br = Brep::new();
    let res = regen::regen(&part, &RegenOpts::default(), &mut br);
    (br.body, res.errors.iter().map(|e| format!("{}: {} {:?}", e.feature, e.error.code, e.error.params)).collect())
}

#[test]
fn extruded_ellipse_closest_point_near_seam() {
    let frame = Frame { o: Vec3::new(-32.0, 109.0, 0.0), x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
    let surf = Surface::Extrusion {
        profile: Box::new(Curve::Ellipse { frame, a: 15.5, b: 18.5 }),
        dir: Vec3::Z,
    };
    // Points just before u = 2*pi (negative y relative to center) used to clamp at u = 0.
    for u_true in [6.22, 6.24, 6.26, 6.275, 6.282] {
        let p = surf.eval(u_true, 0.56);
        let (_u, _v, q) = surf.closest_point(p);
        assert!(q.dist(p) < 1e-7, "u={u_true}: closest_point off by {}", q.dist(p));
    }
}

#[test]
fn translated_pocketed_ellipse_fillet_top_and_bottom() {
    let doc = r#"{
      "format": "ck-part",
      "version": 1,
      "features": [
        {"type":"plane","id":"F1","mode":"frame","origin":[-32,109,0],"xDir":[0.978147601,0.207911691,0],"yDir":[-0.207911691,0.978147601,0],"visible":false},
        {"type":"sketch","id":"F2","plane":{"kind":"feature","id":"F1"},"points":[{"id":"O","x":0,"y":0,"fixed":true},{"id":"p1","x":0,"y":0},{"id":"p2","x":15.5,"y":0}],"entities":[{"type":"ellipse","id":"e1","c":"p1","p":"p2","r":18.5}],"constraints":[]},
        {"type":"extrude","id":"F3","name":"e","op":"add","sketch":"F2","end":"blind","depth":4},
        {"type":"plane","id":"F4","mode":"frame","origin":[-32,109,4],"xDir":[0.978147601,0.207911691,0],"yDir":[-0.207911691,0.978147601,0],"visible":false},
        {"type":"sketch","id":"F5","plane":{"kind":"feature","id":"F4"},"points":[{"id":"O","x":0,"y":0,"fixed":true},{"id":"p1","x":0,"y":0},{"id":"p2","x":12.7,"y":0}],"entities":[{"type":"ellipse","id":"e1","c":"p1","p":"p2","r":15.7}],"constraints":[]},
        {"type":"extrude","id":"F6","name":"Pocket","op":"cut","sketch":"F5","end":"through"},
        {"type":"fillet","id":"F7","radius":0.9333,"edges":[{"faces":["F3.C1","F3.S.e1"],"at":[-16.838712189,112.222631208,4]},{"faces":["F3.C0","F3.S.e1"],"at":[-16.838712189,112.222631208,0]}]}
      ]
    }"#;
    let (body, errs) = regen_doc(doc);
    assert!(errs.is_empty(), "errors: {errs:?}");
    let b = body.expect("body");
    let chk = ck_check::validate(&b, 1e-6);
    assert!(chk.is_empty(), "invalid: {chk:?}");
    let vol = ck_topo::mass::mass_props(&b).volume;
    assert!(vol > 1000.0 && vol < 1100.0, "unexpected volume: {vol}");
}

#[test]
fn extruded_ellipse_fillet_and_chamfer() {
    for feat in [
        r#"{"type":"fillet","id":"F3","radius":3,"edges":[{"faces":["F2.C1","F2.S.e1"],"at":[20,0,30]},{"faces":["F2.C0","F2.S.e1"],"at":[20,0,0]}]}"#,
        r#"{"type":"chamfer","id":"F3","chamferType":"equal","distance":3,"edges":[{"faces":["F2.C1","F2.S.e1"],"at":[20,0,30]},{"faces":["F2.C0","F2.S.e1"],"at":[20,0,0]}]}"#,
    ] {
        let doc = format!(
            r#"{{"format":"ck-part","version":1,"features":[
                {{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"O","x":0,"y":0,"fixed":true}},{{"id":"p1","x":0,"y":0}},{{"id":"p2","x":20,"y":0}}],"entities":[{{"type":"ellipse","id":"e1","c":"p1","p":"p2","r":12}}],"constraints":[]}},
                {{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":30}},
                {feat}
            ]}}"#
        );
        let (body, errs) = regen_doc(&doc);
        assert!(errs.is_empty(), "errors: {errs:?}");
        let b = body.expect("body");
        let chk = ck_check::validate(&b, 1e-6);
        assert!(chk.is_empty(), "invalid: {chk:?}");
    }
}
