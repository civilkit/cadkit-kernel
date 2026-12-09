//! A cut whose sketch plane lies exactly on a face of the body (the tool's start cap coplanar with the body's bottom or top
//! face) cuts: a 40 x 30 x 4 plate, a 10 x 8 window, a blind cut 4 deep through the plate leaves 40*30*4 - 10*8*4 = 4480.
//!
//! A cut runs against the sketch normal unless `flip` (the reference's rule). On a plane with normal +Z, `flip: true` cuts
//! up (+Z) and the default cuts down. Sketched on the plane of the plate's bottom face, the default cut runs away from the
//! plate: `cutNoEffect`, which now says that the other direction removes material and to set `flip`.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;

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

const PLATE: f64 = 40.0 * 30.0 * 4.0;
const WINDOW: f64 = 10.0 * 8.0;

/// The plate `[-20, 20] x [-15, 15] x [z0, z0 + 4]`; the window `[-5, 5] x [-4, 4]` sketched on `plane` (a JSON plane ref);
/// cut blind `depth`, `flip`. Returns (errors, volume, face count).
fn run(z0: f64, plane: &str, extra: &str, depth: f64, flip: bool) -> (Vec<String>, f64, usize) {
    let src = format!(
        r#"{{"format":"ck-part","version":1,"features":[
{{"type":"box","id":"F1","op":"add","center":[0,0,{c}],"size":[40,30,4]}},
{extra}
{{"type":"sketch","id":"F4","plane":{plane},"points":[{{"id":"p0","x":-5,"y":-4}},{{"id":"p1","x":5,"y":-4}},{{"id":"p2","x":5,"y":4}},{{"id":"p3","x":-5,"y":4}}],"entities":[{{"id":"e0","type":"line","p1":"p0","p2":"p1"}},{{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"line","p1":"p2","p2":"p3"}},{{"id":"e3","type":"line","p1":"p3","p2":"p0"}}],"constraints":[]}},
{{"type":"extrude","id":"F5","op":"cut","sketch":"F4","end":"blind","depth":{depth},"flip":{flip}}}]}}"#,
        c = z0 + 2.0
    );
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs = r.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect();
    let b = ex.0.body.as_ref().unwrap();
    (errs, ck_topo::mass::mass_props(b).volume, b.num_faces())
}

fn offset_plane(z: f64) -> String {
    format!(r#"{{"type":"plane","id":"F3","mode":"offset","base":{{"kind":"std","id":"front"}},"offset":{z}}},"#)
}
const ON_F3: &str = r#"{"kind":"feature","id":"F3"}"#;

fn exact(errs: &[String], v: f64, want: f64, faces: usize, why: &str) {
    assert!(errs.is_empty(), "{why}: {errs:?}");
    assert!((v - want).abs() < 1e-9 * want, "{why}: volume {v}, want {want}");
    // a through window adds four side faces to the six of the plate
    assert_eq!(faces, 10, "{why}");
}

/// Sketch on the plane of the bottom face, cut up through the plate (flip): both readings of the report, the plate at z 0..4
/// sketched at z = 0 (on the std front plane and on an offset plane at 0), and the plate at z 2..6 sketched at z = 2.
#[test]
fn sketch_on_bottom_face_plane_cuts_up() {
    let front = r#"{"kind":"std","id":"front"}"#;
    let (e, v, n) = run(0.0, front, "", 4.0, true);
    exact(&e, v, PLATE - 4.0 * WINDOW, n, "bottom on std front");
    for z0 in [0.0, 2.0] {
        let (e, v, n) = run(z0, ON_F3, &offset_plane(z0), 4.0, true);
        exact(&e, v, PLATE - 4.0 * WINDOW, n, &format!("bottom z0 {z0}"));
    }
}

/// The mirror: sketch on the plane of the top face, cut down (the default) through the plate.
#[test]
fn sketch_on_top_face_plane_cuts_down() {
    for z0 in [0.0, 2.0] {
        let (e, v, n) = run(z0, ON_F3, &offset_plane(z0 + 4.0), 4.0, false);
        exact(&e, v, PLATE - 4.0 * WINDOW, n, &format!("top z0 {z0}"));
    }
}

/// A depth beyond the plate (through and out of the far face) is the same window.
#[test]
fn deeper_than_the_plate_is_the_same_window() {
    let (e, v, n) = run(2.0, ON_F3, &offset_plane(2.0), 7.0, true);
    exact(&e, v, PLATE - 4.0 * WINDOW, n, "bottom, depth 7");
    let (e, v, n) = run(2.0, ON_F3, &offset_plane(6.0), 7.0, false);
    exact(&e, v, PLATE - 4.0 * WINDOW, n, "top, depth 7");
}

/// A blind pocket from the coplanar face, half way in: plate - window * 2, the pocket floor a new face (6 + 4 + 1).
#[test]
fn pocket_from_the_coplanar_face() {
    for (z, flip) in [(2.0, true), (6.0, false)] {
        let (e, v, n) = run(2.0, ON_F3, &offset_plane(z), 2.0, flip);
        assert!(e.is_empty(), "z {z}: {e:?}");
        assert!((v - (PLATE - 2.0 * WINDOW)).abs() < 1e-9 * PLATE, "z {z}: volume {v}");
        assert_eq!(n, 11, "z {z}");
    }
}

/// The plate at z 2..6 sketched at z = 0 (2 below the plate): a cut 4 up reaches z = 4, the lower half of the window's
/// column, plate - window * 2.
#[test]
fn sketch_below_the_plate_cuts_the_part_it_reaches() {
    let (e, v, n) = run(2.0, ON_F3, &offset_plane(0.0), 4.0, true);
    assert!(e.is_empty(), "{e:?}");
    assert!((v - (PLATE - 2.0 * WINDOW)).abs() < 1e-9 * PLATE, "volume {v}");
    assert_eq!(n, 11);
}

/// Pointing away from the plate (the reported case: the default direction on the bottom face plane), the tool only touches
/// the face: `cutNoEffect`, the plate unchanged, and the error names the flip that cuts. Both sides, and `through`.
#[test]
fn coplanar_tool_pointing_away_says_flip() {
    let front = r#"{"kind":"std","id":"front"}"#;
    let cases = [(0.0, front, String::new(), false, "true"), (2.0, ON_F3, offset_plane(2.0), false, "true"), (2.0, ON_F3, offset_plane(6.0), true, "false")];
    for (z0, plane, extra, flip, want) in cases {
        let (e, v, _) = run(z0, plane, &extra, 4.0, flip);
        assert_eq!(e.len(), 1, "z0 {z0} flip {flip}: {e:?}");
        assert!(e[0].contains("cutNoEffect") && e[0].contains(&format!("set flip to {want}")), "z0 {z0} flip {flip}: {e:?}");
        assert!((v - PLATE).abs() < 1e-9 * PLATE, "z0 {z0}: volume {v}");
    }
}

/// A tool clear of the body either way keeps the plain message (no flip advice).
#[test]
fn a_miss_both_ways_has_no_flip_advice() {
    let (e, v, _) = run(2.0, ON_F3, &offset_plane(-2.0), 3.0, true);
    assert_eq!(e.len(), 1, "{e:?}");
    assert!(e[0].contains("cutNoEffect") && !e[0].contains("flip"), "{e:?}");
    assert!((v - PLATE).abs() < 1e-9 * PLATE);
}

/// Sketched on the face itself (the bottom cap F1.C0, the top cap F1.C1; the face frame's normal points out of the body):
/// the default cut runs into the plate and removes the window; flipped it runs away and says so.
#[test]
fn sketch_on_the_face_itself() {
    for face in ["F1.C0", "F1.C1"] {
        let plane = format!(r#"{{"kind":"face","id":"{face}"}}"#);
        let (e, v, n) = run(2.0, &plane, "", 4.0, false);
        exact(&e, v, PLATE - 4.0 * WINDOW, n, face);
        let (e, v, _) = run(2.0, &plane, "", 4.0, true);
        assert!(e.len() == 1 && e[0].contains("cutNoEffect") && e[0].contains("set flip to false"), "{face}: {e:?}");
        assert!((v - PLATE).abs() < 1e-9 * PLATE);
    }
}
