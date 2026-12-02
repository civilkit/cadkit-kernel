//! Variable fillets with a radius law (`radiusLaw: "linear" | "smooth"`) and radii at inner points of the edge
//! (`points: [{at, radius}]`), on the 40 mm top front edge of a 40 x 30 x 20 box (a convex 90 degree edge between two
//! planes, end faces normal to it).
//!
//! Reference: the sections are circles in planes normal to the edge, so the removed volume is the integral of the
//! removed section area `(1 - pi/4) r(t)^2` along the edge (Simpson, 4000 panels) with the law written out here
//! independently of the kernel: smooth = `r0 + (r1 - r0)(3s^2 - 2s^3)` per span (SolidWorks' smooth transition, which
//! the VarFillet faces of NIST FTC 07 follow to 3e-7 mm), linear = straight per span.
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

const BOX: f64 = 40.0 * 30.0 * 20.0;
const L: f64 = 40.0;

fn part(fillet_extra: &str, pick_extra: &str) -> String {
    format!(
        r#"{{"format":"ck-part","features":[
 {{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"O","x":0,"y":0,"fixed":true}},{{"id":"p1","x":40,"y":0}},{{"id":"p2","x":40,"y":30}},{{"id":"p3","x":0,"y":30}}],
  "entities":[{{"type":"line","p1":"O","p2":"p1","id":"e1"}},{{"type":"line","p1":"p1","p2":"p2","id":"e2"}},{{"type":"line","p1":"p2","p2":"p3","id":"e3"}},{{"type":"line","p1":"p3","p2":"O","id":"e4"}}],"constraints":[]}},
 {{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20}},
 {{"type":"fillet","id":"F3","edges":[{{"faces":["F2.C1","F2.S.e1"],"at":[4,0,20]{pick_extra}}}],"filletType":"variable"{fillet_extra}}}]}}"#
    )
}

struct Out {
    errs: Vec<String>,
    body: Option<ck_topo::body::Body>,
}

fn run(fillet_extra: &str, pick_extra: &str) -> Out {
    let p = Part::parse(&part(fillet_extra, pick_extra)).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&p, &RegenOpts::default(), &mut ex);
    let errs = r.errors.iter().chain(&r.warnings).map(|e| format!("{}:{}", e.feature, e.error.describe())).collect();
    Out { errs, body: ex.0.body.clone() }
}

fn smoothstep(s: f64) -> f64 {
    3.0 * s * s - 2.0 * s * s * s
}

/// Stations `(fraction, r)`, spans straight or smoothstep (zero slope at every station: right for two stations and for
/// an inner point where the radius turns back, the only multi-station case used here).
fn law(st: &[(f64, f64)], smooth: bool, s: f64) -> f64 {
    let i = (1..st.len()).find(|&i| s <= st[i].0).unwrap_or(st.len() - 1);
    let (a, b) = (st[i - 1], st[i]);
    let u = ((s - a.0) / (b.0 - a.0)).clamp(0.0, 1.0);
    a.1 + (b.1 - a.1) * if smooth { smoothstep(u) } else { u }
}

fn removed(st: &[(f64, f64)], smooth: bool) -> f64 {
    let n = 4000;
    let h = L / n as f64;
    let mut acc = 0.0;
    for i in 0..=n {
        let r = law(st, smooth, i as f64 / n as f64);
        let w = if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 };
        acc += w * (1.0 - std::f64::consts::FRAC_PI_4) * r * r;
    }
    acc * h / 3.0
}

fn check_ok(o: &Out, what: &str) -> f64 {
    assert!(o.errs.is_empty(), "{what}: {:?}", o.errs);
    let b = o.body.as_ref().expect("body");
    let issues = ck_check::validate(b, 1e-6);
    assert!(issues.is_empty(), "{what}: {:?}", issues.iter().map(|i| i.code).collect::<Vec<_>>());
    // stable naming: the box's six faces and one blend face, named after the feature
    assert_eq!(b.num_faces(), 7, "{what}");
    assert!(b.face_ids().any(|f| b.face_id_str(f) == "F3.B0"), "{what}: no F3.B0");
    ck_topo::mass::mass_props(b).volume
}

#[test]
fn smooth_law_between_two_radii_matches_the_integral() {
    for (r0, r1) in [(4.0, 1.0), (1.0, 3.0)] {
        let o = run(&format!(r#","radii":[{r0},{r1}],"radiusLaw":"smooth""#), "");
        let v = check_ok(&o, "smooth");
        let want = BOX - removed(&[(0.0, r0), (1.0, r1)], true);
        let rem = BOX - want;
        assert!((v - want).abs() < 2e-5 * rem, "smooth [{r0},{r1}]: volume {v} vs {want} (off {:.3e} of the removed {rem})", (v - want).abs() / rem);
        // the smooth law removes a different amount from the linear one (it is not the cone)
        let lin = BOX - removed(&[(0.0, r0), (1.0, r1)], false);
        assert!((v - lin).abs() > 100.0 * (v - want).abs(), "smooth {v} too close to linear {lin}");
    }
}

#[test]
fn linear_law_is_unchanged_by_default_and_by_name() {
    let want = BOX - removed(&[(0.0, 1.0), (1.0, 3.0)], false);
    let a = check_ok(&run(r#","radii":[1,3]"#, ""), "default");
    let b = check_ok(&run(r#","radii":[1,3],"radiusLaw":"linear""#, ""), "linear");
    assert!((a - want).abs() < 1e-6 * BOX, "default {a} vs {want}");
    assert_eq!(a, b);
}

#[test]
fn smooth_law_through_an_inner_point() {
    // 2 -> 4 at the middle -> 2: both spans smoothstep (the slope at the turning point is 0)
    let st = [(0.0, 2.0), (0.5, 4.0), (1.0, 2.0)];
    let want = BOX - removed(&st, true);
    let rem = BOX - want;
    let v = check_ok(&run(r#","radii":[2,2],"radiusLaw":"smooth","points":[{"at":0.5,"radius":4}]"#, ""), "feature points");
    assert!((v - want).abs() < 2e-5 * rem, "volume {v} vs {want} (off {:.3e})", (v - want).abs() / rem);
    // the same points on the pick instead of the feature
    let w = check_ok(&run(r#","radii":[2,2],"radiusLaw":"smooth""#, r#","points":[{"at":0.5,"radius":4}]"#), "pick points");
    assert!((w - v).abs() < 1e-9 * BOX, "{w} vs {v}");
}

#[test]
fn linear_law_through_an_inner_point() {
    // a kink at a quarter of the edge: the lofted rails round it slightly (well under 1e-3 of the removed volume)
    let st = [(0.0, 1.0), (0.25, 3.0), (1.0, 2.0)];
    let want = BOX - removed(&st, false);
    let rem = BOX - want;
    let v = check_ok(&run(r#","radii":[1,2],"points":[{"at":0.25,"radius":3}]"#, ""), "linear points");
    assert!((v - want).abs() < 1e-3 * rem, "volume {v} vs {want} (off {:.3e})", (v - want).abs() / rem);
}

#[test]
fn bad_law_and_points_are_refused_with_the_field_a_detail_and_a_hint() {
    let cases = [
        (r#","radii":[1,3],"radiusLaw":"cubic""#, "radiusLaw"),
        (r#","radii":[1,3],"points":[{"at":1.2,"radius":2}]"#, "points"),
        (r#","radii":[1,3],"points":[{"at":0.5,"radius":-2}]"#, "points"),
        (r#","radii":[1,3],"points":[{"at":0.6,"radius":2},{"at":0.4,"radius":2}]"#, "points"),
        (r#","radii":[1,3],"points":3"#, "points"),
    ];
    for (extra, field) in cases {
        let o = run(extra, "");
        assert_eq!(o.errs.len(), 1, "{extra}: {:?}", o.errs);
        let e = &o.errs[0];
        assert!(e.starts_with("F3:invalidValue"), "{extra}: {e}");
        for key in ["detail", "hint", field] {
            assert!(e.contains(key), "{extra}: {key} in {e}");
        }
    }
    // a point whose radius does not fit the faces is refused like an end radius that does not
    let o = run(r#","radii":[1,1],"points":[{"at":0.5,"radius":40}]"#, "");
    assert!(o.errs.len() == 1 && o.errs[0].starts_with("F3:blendTooLarge"), "{:?}", o.errs);
}
