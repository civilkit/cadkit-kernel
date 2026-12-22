//! A through hole near a side wall, on a body that is not a convex polyhedron (a plate with its vertical edges rounded), shelled:
//! the wall leaves a tube of radius r + t round the hole. Where that tube crosses the side wall's offset the two walls merge;
//! the general shell's cavity left the overlap out instead and returned a body 0.117 mm3 too big (ci/main and the first take of
//! this branch: 21166.5393 for the exact 21166.4220). The merged wall is built and checked only on a convex polyhedron with
//! through holes, so here the crossing is refused by name; a tube clear of the wall builds exactly.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;
use ck_topo::mass::mass_props;
use std::f64::consts::PI;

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

fn regen_doc(features: &str) -> (Option<Body>, Vec<String>) {
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#)).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    (ex.0.body.clone(), res.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect())
}

const A: f64 = 60.0;
const B: f64 = 40.0;
const C: f64 = 25.0;
const RHO: f64 = 8.0;
const T: f64 = 3.0;

/// The plate 60 x 40 x 25 with its vertical edges rounded to 8 in the sketch (the side X = 0 is F2.S.e7), a through hole of
/// radius `r` at (`hx`, `hy`), shelled `T` with the top open.
fn plate_with_hole(hx: f64, hy: f64, r: f64) -> String {
    let p = |id: &str, x: f64, y: f64| format!(r#"{{"id":"{id}","x":{x},"y":{y}}}"#);
    let pts = [
        p("a", RHO, 0.0),
        p("b", A - RHO, 0.0),
        p("cb", A - RHO, RHO),
        p("c", A, RHO),
        p("d", A, B - RHO),
        p("cd", A - RHO, B - RHO),
        p("e", A - RHO, B),
        p("f", RHO, B),
        p("cf", RHO, B - RHO),
        p("g", 0.0, B - RHO),
        p("h", 0.0, RHO),
        p("ch", RHO, RHO),
    ]
    .join(",");
    format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{pts}],"entities":[{{"type":"line","id":"e1","p1":"a","p2":"b"}},{{"type":"arc","id":"e2","c":"cb","p1":"b","p2":"c"}},{{"type":"line","id":"e3","p1":"c","p2":"d"}},{{"type":"arc","id":"e4","c":"cd","p1":"d","p2":"e"}},{{"type":"line","id":"e5","p1":"e","p2":"f"}},{{"type":"arc","id":"e6","c":"cf","p1":"f","p2":"g"}},{{"type":"line","id":"e7","p1":"g","p2":"h"}},{{"type":"arc","id":"e8","c":"ch","p1":"h","p2":"a"}}],"constraints":[]}},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{C}}},{{"type":"sketch","id":"H1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"hc","x":{hx},"y":{hy}}}],"entities":[{{"type":"circle","id":"hcirc","c":"hc","r":{r}}}],"constraints":[]}},{{"type":"extrude","id":"H2","op":"cut","sketch":"H1","end":"blind","depth":{C},"flip":true}},{{"type":"shell","id":"FS","faces":["F2.C1"],"thickness":{T}}}"#
    )
}

/// The plate's volume with a hole of radius `r`, and the area of its cavity's section before the tube is taken out.
fn plate_and_inner(r: f64) -> (f64, f64) {
    let body = C * (A * B - (4.0 - PI) * RHO * RHO) - PI * r * r * C;
    let inner = (A - 2.0 * T) * (B - 2.0 * T) - (4.0 - PI) * (RHO - T) * (RHO - T);
    (body, inner)
}

/// The tube (radius 8) runs 0.01 or 1 into the offset of the side X = 0: refused as the tube running into that wall, never the
/// body that leaves the overlap out.
#[test]
fn a_hole_tube_crossing_a_flat_wall_of_a_rounded_plate_is_refused() {
    for g in [-0.01, -1.0] {
        let (body, errs) = regen_doc(&plate_with_hole(5.0 + 2.0 * T + g, 20.0, 5.0));
        eprintln!("DIAG g={g}: {errs:?} volume {:?}", body.as_ref().map(|b| mass_props(b).volume));
        assert!(
            errs.len() == 1 && errs[0].starts_with("FS:") && errs[0].contains("shellTooThick") && errs[0].contains("runs into the wall F2.S.e7"),
            "g={g}: {errs:?}"
        );
    }
}

/// The tube clear of the side wall's offset (0.5): built, the cavity the inner rounded section less the whole disc, exactly.
#[test]
fn a_hole_tube_clear_of_the_flat_wall_of_a_rounded_plate_builds() {
    let (body, errs) = regen_doc(&plate_with_hole(5.0 + 2.0 * T + 0.5, 20.0, 5.0));
    assert!(errs.is_empty(), "{errs:?}");
    let b = body.unwrap();
    let (v0, inner) = plate_and_inner(5.0);
    let want = v0 - (C - T) * (inner - PI * 64.0);
    let v = mass_props(&b).volume;
    assert!((v - want).abs() <= 1e-9 * want, "volume {v} want {want}");
    assert!(ck_check::validate(&b, 1e-6).is_empty());
}
