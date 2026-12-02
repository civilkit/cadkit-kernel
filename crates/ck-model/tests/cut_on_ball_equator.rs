//! A ball socket opened by a cut whose cap lies on the ball's equator plane, through the features: a rod with a wider
//! collar, a sphere feature cut out of the collar, then a circle sketched on the sphere's centre plane and cut. The sphere
//! feature's poles lie on that plane, so the half of the cavity that stays is bounded by a great circle through both
//! poles. Cut forwards (a new body combined as a cut, the way an imported model builds it) the result gained the whole
//! ball's volume and was refused (booleanVolumeMismatch); cut backwards (an extrude cut, into the material) it came out a
//! few percent off with no error.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use std::f64::consts::PI;

struct Exec(Brep);
impl FeatureExec for Exec {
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

/// A plane x = `x0` (std "right" plane offset), a circle of radius `r` on it centred on the line y = 10, z = 5, and its
/// extrude by `depth` with `op` (and `extra` fields).
fn circle_extrude(id: u32, x0: f64, r: f64, depth: f64, op: &str, extra: &str) -> String {
    format!(
        r#"{{"type":"plane","id":"F{id}","mode":"offset","base":{{"kind":"std","id":"right"}},"offset":{x0}}},
{{"type":"sketch","id":"F{s}","plane":{{"kind":"feature","id":"F{id}"}},"points":[{{"id":"c","x":-5,"y":10}}],"entities":[{{"id":"e1","type":"circle","c":"c","r":{r}}}],"constraints":[]}},
{{"type":"extrude","id":"F{e}","op":"{op}","sketch":"F{s}","end":"blind","depth":{depth}{extra}}}"#,
        s = id + 1,
        e = id + 2
    )
}

const RR: f64 = 6.0; // rod, x -20 .. 12.5
const RC: f64 = 10.0; // collar, x 12.5 .. 27.5
const RB: f64 = 7.75; // ball at x = 20 (pokes 0.25 out of the collar's front)
const RO: f64 = 9.0; // opening

fn run(opening: &str) -> f64 {
    let src = format!(
        r#"{{"format":"ck-part","version":1,"features":[
{},
{},
{{"type":"sphere","id":"F7","op":"cut","center":[20,10,5],"radius":{RB}}},
{opening}]}}"#,
        circle_extrude(1, -20.0, RR, 32.5, "newBody", r#","body":"Rod""#),
        circle_extrude(4, 12.5, RC, 15.0, "add", ""),
    );
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs: Vec<String> = r.errors.iter().map(|e| e.error.describe()).collect();
    assert!(errs.is_empty(), "{errs:?}");
    let b = ex.0.body.as_ref().unwrap();
    assert!(ck_check::validate(b, 1e-6).is_empty());
    ck_topo::mass::mass_props(b).volume
}

fn cap(r: f64, h: f64) -> f64 {
    PI * h * h * (3.0 * r - h) / 3.0
}

/// The opening as a new body (x 20 .. 30) combined as a cut: the back half of the cavity stays.
#[test]
fn opening_forwards_keeps_the_back_half() {
    let opening = format!(
        r#"{},
{{"type":"combine","id":"F11","op":"cut","target":{{"body":"Rod"}},"tools":[{{"body":"__tool10"}}],"keepTools":false}}"#,
        circle_extrude(8, 20.0, RO, 10.0, "newBody", r#","body":"__tool10""#)
    );
    let got = run(&opening);
    // rod, the collar's back half whole, its front half a ring, less the back half of the ball
    let want = PI * RR * RR * 32.5 + PI * RC * RC * 7.5 + PI * (RC * RC - RO * RO) * 7.5 - 2.0 / 3.0 * PI * RB.powi(3);
    assert!((got - want).abs() < 1e-6 * want, "volume {got}, want {want}");
}

/// The opening as an extrude cut from the same plane (into the material, x 20 .. 10): the front half of the cavity, the
/// one the ball's seam runs through, stays.
#[test]
fn opening_backwards_keeps_the_front_half() {
    let got = run(&circle_extrude(8, 20.0, RO, 10.0, "cut", ""));
    // rod up to x = 10, the collar's back half a ring, its front half whole, less the front half of the ball in the collar
    let want = PI * RR * RR * 30.0 + PI * (RC * RC - RO * RO) * 7.5 + PI * RC * RC * 7.5 - (2.0 / 3.0 * PI * RB.powi(3) - cap(RB, 0.25));
    assert!((got - want).abs() < 1e-6 * want, "volume {got}, want {want}");
}
