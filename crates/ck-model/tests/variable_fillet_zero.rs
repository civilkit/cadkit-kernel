//! A variable fillet whose radius closes to 0 at one end (a round that runs into a sharp corner) is refused with
//! `blendUnsupported {detail, hint}`: the builder needs a positive radius along the whole edge, and a stand-in end
//! radius would change the volume silently. Positive end radii are built and checked against the closed form.
//! Reference: 40 x 30 x 20 box, the 40 mm top front edge (L = 40) rounded with a linear law a -> b. Each section
//! across the edge loses (1 - pi/4) r^2, so the removed volume is (1 - pi/4) L mean(r^2) = (1 - pi/4) L (a^2 + ab + b^2) / 3
//! (for a -> 0: (1 - pi/4) L a^2 / 3, V = 24000 - 45.7816 = 23954.2184).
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

fn part(radii: &str) -> String {
    format!(
        r#"{{"format":"ck-part","features":[
 {{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"O","x":0,"y":0,"fixed":true}},{{"id":"p1","x":40,"y":0}},{{"id":"p2","x":40,"y":30}},{{"id":"p3","x":0,"y":30}}],
  "entities":[{{"type":"line","p1":"O","p2":"p1","id":"e1"}},{{"type":"line","p1":"p1","p2":"p2","id":"e2"}},{{"type":"line","p1":"p2","p2":"p3","id":"e3"}},{{"type":"line","p1":"p3","p2":"O","id":"e4"}}],"constraints":[]}},
 {{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20}},
 {{"type":"fillet","id":"F3","edges":[{{"faces":["F2.C1","F2.S.e1"],"at":[4,0,20]}}],"filletType":"variable","radii":{radii}}}]}}"#
    )
}

fn run(radii: &str) -> (Vec<String>, Vec<String>, f64) {
    let p = Part::parse(&part(radii)).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&p, &RegenOpts::default(), &mut ex);
    let errs = r.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.describe())).collect();
    let warns = r.warnings.iter().map(|e| format!("{}:{}", e.feature, e.error.describe())).collect();
    let v = ex.0.body.as_ref().map(|b| ck_topo::mass::mass_props(b).volume).unwrap_or(0.0);
    (errs, warns, v)
}

/// closed-form volume of the box with the edge rounded linearly from a to b
fn exact(a: f64, b: f64) -> f64 {
    24000.0 - (1.0 - std::f64::consts::FRAC_PI_4) * 40.0 * (a * a + a * b + b * b) / 3.0
}

#[test]
fn a_round_closing_to_zero_is_refused_not_substituted() {
    for r in ["[4,0]", "[0,4]"] {
        let (errs, warns, v) = run(r);
        assert!(warns.is_empty(), "{r}: no stand-in radius warning: {warns:?}");
        assert_eq!(errs.len(), 1, "{r}: {errs:?}");
        let e = &errs[0];
        assert!(e.starts_with("F3:blendUnsupported"), "{r}: {e}");
        assert!(e.contains("radius of 0 at an end") && e.contains("small positive radius"), "{r}: {e}");
        // no rounded body: the box is left as it was (the exact 0-end result, 23954.2184, is not claimed)
        assert!((v - 24000.0).abs() < 1e-6, "{r}: volume {v}");
    }
}

#[test]
fn positive_radii_match_the_closed_form() {
    // the end radius the refusal suggests, and ordinary pairs; both ends of the law
    for (r, a, b) in [("[4,0.5]", 4.0, 0.5), ("[0.5,4]", 0.5, 4.0), ("[4,0.3]", 4.0, 0.3), ("[4,1]", 4.0, 1.0), ("[1,4]", 1.0, 4.0)] {
        let (errs, warns, v) = run(r);
        assert!(errs.is_empty() && warns.is_empty(), "{r}: {errs:?} {warns:?}");
        let x = exact(a, b);
        assert!((v - x).abs() / x < 1e-7, "{r}: volume {v} vs closed form {x} (diff {})", v - x);
    }
}

#[test]
fn bad_radii_are_refused_with_a_detail_and_a_hint() {
    for r in ["[0,0]", "[-1,2]", "[4]", "[4,5,6]"] {
        let (errs, warns, _) = run(r);
        assert!(warns.is_empty(), "{r}: {warns:?}");
        assert_eq!(errs.len(), 1, "{r}: {errs:?}");
        assert!(errs[0].starts_with("F3:invalidValue"), "{r}: {}", errs[0]);
    }
    for r in ["[0,0]", "[-1,2]"] {
        let (errs, _, _) = run(r);
        assert!(errs[0].contains("detail") && errs[0].contains("hint"), "{r}: {}", errs[0]);
    }
}


/// Small end radii next to a large one (end-radius ratios 0.025 to 0.1, both orders, and two smaller ones): each is
/// built to the closed form within 1e-7 or refused with a code, a detail and a hint, leaving the box as it was.
/// (Before: [0.1, 4] built a body 0.285 mm^3 (1.2e-5) off with no error. The tool ran on past the near end until the
/// radius was a fifth of its end value, 0.02, a section the loft snaps to a point; the boolean with that pointed tool
/// left the box uncut plus an inside-out lump. The tool now stops at half the end radius, an end section the loft
/// cannot carry is refused, and the built body's volume is checked against the section integral of the law.)
#[test]
fn tiny_end_radii_are_refused_or_exact() {
    let mut built = vec![];
    for small in [0.1, 0.2, 0.3, 0.4, 0.05, 0.02] {
        for (a, b) in [(4.0, small), (small, 4.0)] {
            let r = format!("[{a},{b}]");
            let (errs, warns, v) = run(&r);
            assert!(warns.is_empty(), "{r}: {warns:?}");
            let x = exact(a, b);
            eprintln!("{r}: errs {errs:?} volume {v:.9} closed form {x:.9} rel {:.3e}", (v - x) / x);
            if errs.is_empty() {
                assert!((v - x).abs() / x < 1e-7, "{r}: volume {v} vs closed form {x} (diff {})", v - x);
                built.push(r);
            } else {
                assert_eq!(errs.len(), 1, "{r}: {errs:?}");
                let e = &errs[0];
                assert!(e.starts_with("F3:blendFailed") || e.starts_with("F3:blendUnsupported"), "{r}: {e}");
                assert!(e.contains("detail") && e.contains("hint"), "{r}: refused without a reason: {e}");
                assert!((v - 24000.0).abs() < 1e-6, "{r}: a refusal leaves the box: volume {v}");
            }
        }
    }
    // the ratios down to 1/40 must build (the reported case among them)
    for r in ["[4,0.1]", "[0.1,4]", "[4,0.2]", "[0.2,4]", "[4,0.3]", "[0.3,4]", "[4,0.4]", "[0.4,4]"] {
        assert!(built.iter().any(|b| b == r), "{r} refused; built: {built:?}");
    }
}
