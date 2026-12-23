//! `sweepBody`: the solid a body fills while it slides, turns or screws, against closed forms (volume, area),
//! validity, and the refusals that leave the body as it was.

use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, RegenResult, Tracer};
use ck_model::Part;

#[derive(Default)]
struct Noop;
impl Tracer for Noop {
    fn begin(&mut self, _label: &str) -> usize {
        0
    }
    fn relabel(&mut self, _id: usize, _label: &str) {}
    fn end(&mut self, _id: usize) {}
}
struct Exec {
    brep: Brep,
    labels: Noop,
}
impl FeatureExec for Exec {
    fn tracer(&mut self) -> Option<&mut dyn Tracer> {
        Some(&mut self.labels)
    }
    fn face_count(&self) -> Option<usize> {
        self.brep.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.brep.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.brep.exec(s, f)
    }
}

struct Run {
    result: RegenResult,
    body: Option<ck_topo::body::Body>,
    volume: f64,
}

impl Run {
    fn errors(&self) -> Vec<String> {
        self.result.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.describe())).collect()
    }
    fn faces(&self) -> Vec<String> {
        let b = self.body.as_ref().unwrap();
        let mut v: Vec<String> = b.face_ids().map(|f| b.face_id_str(f)).collect();
        v.sort();
        v
    }
    fn bbox(&self) -> ([f64; 3], [f64; 3]) {
        let (a, b) = self.body.as_ref().unwrap().bbox();
        ([a.x, a.y, a.z], [b.x, b.y, b.z])
    }
    fn valid(&self) -> bool {
        ck_check::validate(self.body.as_ref().unwrap(), 1e-6).is_empty()
    }
    fn first_error(&self) -> Option<&ck_model::regen::FeatureError> {
        self.result.errors.first().map(|e| &e.error)
    }
}

fn run(features: &str) -> Run {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let result = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let mp = ex.brep.body.as_ref().map(|b| ck_topo::mass::mass_props(b));
    Run { result, body: ex.brep.body.clone(), volume: mp.as_ref().map_or(0.0, |m| m.volume) }
}

fn close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol * b.abs().max(1.0)
}


const ROD: &str = r#"
 {"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"c1","c":"c","r":5}],"constraints":[]},
 {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":30}"#;

fn rect(id: &str, x0: f64, y0: f64, x1: f64, y1: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":{x0},"y":{y0}}},{{"id":"p2","x":{x1},"y":{y0}}},{{"id":"p3","x":{x1},"y":{y1}}},{{"id":"p4","x":{x0},"y":{y1}}}],
 "entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#
    )
}

/// The box (0,0,0)-(10,6,4) in the world (the `top` plane's normal is +y in this kernel, so the box is built by a
/// sketch extrude and measured from the result: only its volume and bbox are used).
fn boxfeat() -> String {
    format!(r#"{},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":4}}"#, rect("F1", 0.0, 0.0, 10.0, 6.0))
}

fn area(b: &ck_topo::body::Body) -> f64 {
    ck_topo::mass::mass_props(b).area
}

fn swept(base: &str, motion: &str) -> Run {
    run(&format!(r#"{base},{{"type":"sweepBody","id":"F9",{motion}}}"#))
}

fn expect_ok(r: &Run) {
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    assert!(r.valid(), "invalid body");
}

#[test]
fn box_slid_along_x_is_a_longer_box() {
    // the box slid along its own edge direction: a box 10 + 8 long
    let r = swept(&boxfeat(), r#""translate":[8,0,0]"#);
    expect_ok(&r);
    assert!(close(r.volume, 18.0 * 6.0 * 4.0, 1e-9), "{}", r.volume);
}

#[test]
fn box_slid_aslant_matches_the_zonotope_formula() {
    // abc + |dx| bc + |dy| ca + |dz| ab with (a, b, c) = (10, 6, 4); the sketch plane `top` makes the box's 4-thick direction y
    let base = boxfeat();
    let plain = run(&base);
    let (bb0, bb1) = plain.bbox();
    let ext = [bb1[0] - bb0[0], bb1[1] - bb0[1], bb1[2] - bb0[2]];
    let d: [f64; 3] = [8.0, 5.0, 3.0];
    let r = swept(&base, &format!(r#""translate":[{},{},{}]"#, d[0], d[1], d[2]));
    expect_ok(&r);
    let (a, b, c) = (ext[0], ext[1], ext[2]);
    let want = a * b * c + d[0].abs() * b * c + d[1].abs() * c * a + d[2].abs() * a * b;
    assert!(close(r.volume, want, 1e-9), "{} vs {want}", r.volume);
    // the surface of a box swept along d (a zonotope): 2(ab+bc+ca) + 2(a|e1 x d| + b|e2 x d| + c|e3 x d|)
    let cross = |e: [f64; 3]| {
        let c = [e[1] * d[2] - e[2] * d[1], e[2] * d[0] - e[0] * d[2], e[0] * d[1] - e[1] * d[0]];
        (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt()
    };
    let want_area = 2.0 * (a * b + b * c + c * a)
        + 2.0 * (a * cross([1.0, 0.0, 0.0]) + b * cross([0.0, 1.0, 0.0]) + c * cross([0.0, 0.0, 1.0]));
    assert!(close(area(r.body.as_ref().unwrap()), want_area, 1e-6), "{} vs {want_area}", area(r.body.as_ref().unwrap()));
}

#[test]
fn box_slid_in_the_plane_of_two_faces() {
    // (ab + a|dy| + b|dx|) c with the slide in the plane of the top and bottom
    let base = boxfeat();
    let r = swept(&base, r#""translate":[8,0,5]"#);
    expect_ok(&r);
    let plain = run(&base);
    let (bb0, bb1) = plain.bbox();
    let (a, b, c) = (bb1[0] - bb0[0], bb1[1] - bb0[1], bb1[2] - bb0[2]);
    // the slide (8, 0, 5) lies in the xz plane: the faces normal to y slide in their own planes
    let want = a * b * c + 8.0 * b * c + 5.0 * a * b;
    assert!(close(r.volume, want, 1e-9), "{} vs {want}", r.volume);
}

#[test]
fn slide_against_the_body_is_the_same_as_with_it() {
    let base = boxfeat();
    let a = swept(&base, r#""translate":[8,5,3]"#);
    let b = swept(&base, r#""translate":[-8,-5,-3]"#);
    expect_ok(&a);
    expect_ok(&b);
    assert!(close(a.volume, b.volume, 1e-9));
}

#[test]
fn no_motion_and_two_motions_are_invalid() {
    let r = swept(&boxfeat(), r#""bodies":[]"#);
    assert_eq!(r.first_error().map(|e| e.code.clone()).as_deref(), Some("invalidValue"));
    let r = swept(&boxfeat(), r#""translate":[1,0,0],"rotate":{"axis":"z","angle":10}"#);
    assert_eq!(r.first_error().map(|e| e.code.clone()).as_deref(), Some("invalidValue"));
}

/// The bench's square bar standing on a corner: section (4,0) (6,2) (8,0) (6,-2), 3 high, on the `front` plane (z up).
fn square_bar() -> String {
    r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p0","x":4,"y":0},{"id":"p1","x":6,"y":2},{"id":"p2","x":8,"y":0},{"id":"p3","x":6,"y":-2}],
 "entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"}],"constraints":[]},
 {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":3}"#
        .to_string()
}

#[test]
fn square_bar_on_its_edge_swung_a_quarter_turn() {
    // 3 (8 + 12 pi): a quarter of the ring between the cylinders of radii 4 and 8, with the bar at either end
    let r = swept(&square_bar(), r#""rotate":{"axis":"z","origin":[0,0,0],"angle":90}"#);
    expect_ok(&r);
    let want = 3.0 * (8.0 + 12.0 * std::f64::consts::PI);
    assert!(close(r.volume, want, 1e-6), "{} vs {want}", r.volume);
    let want_area = 16.0 + 24.0 * std::f64::consts::PI + 18.0 * std::f64::consts::PI + 24.0 * 2f64.sqrt();
    let a = area(r.body.as_ref().unwrap());
    assert!(close(a, want_area, 1e-6), "{a} vs {want_area}");
}

#[test]
fn a_turn_the_other_way_gives_the_mirror_volume() {
    let a = swept(&square_bar(), r#""rotate":{"axis":"z","origin":[0,0,0],"angle":90}"#);
    let b = swept(&square_bar(), r#""rotate":{"axis":"z","origin":[0,0,0],"angle":-90}"#);
    expect_ok(&a);
    expect_ok(&b);
    assert!(close(a.volume, b.volume, 1e-9));
}

#[test]
fn a_turn_past_a_half_turn_is_two_halves() {
    // the bar turned 270 degrees: the ring's three quarters (the bar's own section adds nothing past the first quarter)
    let r = swept(&square_bar(), r#""rotate":{"axis":"z","origin":[0,0,0],"angle":270}"#);
    expect_ok(&r);
    let want = 3.0 * (8.0 + 3.0 * 12.0 * std::f64::consts::PI);
    assert!(close(r.volume, want, 1e-6), "{} vs {want}", r.volume);
}

const CONE: &str = r#"
 {"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"c1","c":"c","r":5}],"constraints":[]},
 {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20,"draft":10}"#;

const PI: f64 = std::f64::consts::PI;

#[test]
fn a_ball_slid_fills_a_capsule() {
    // radius 10 about (1, 2, 3), slid by (6, 8, 0) (length 10): 4/3 pi r^3 + pi r^2 |v|
    let r = swept(r#"{"type":"sphere","id":"F1","op":"add","center":[1,2,3],"radius":10}"#, r#""translate":[6,8,0]"#);
    expect_ok(&r);
    let want = 4.0 / 3.0 * PI * 1000.0 + PI * 100.0 * 10.0;
    assert!(close(r.volume, want, 1e-9), "{} vs {want}", r.volume);
    // the surface: 4 pi r^2 + 2 pi r |v|
    let a = area(r.body.as_ref().unwrap());
    assert!(close(a, 4.0 * PI * 100.0 + 2.0 * PI * 10.0 * 10.0, 1e-6), "{a}");
}

#[test]
fn a_drum_slid_along_its_axis_is_a_longer_drum() {
    let r = swept(ROD, r#""translate":[0,12,0]"#);
    expect_ok(&r);
    assert!(close(r.volume, PI * 25.0 * 42.0, 1e-9), "{}", r.volume);
    let r = swept(ROD, r#""translate":[0,-12,0]"#);
    expect_ok(&r);
    assert!(close(r.volume, PI * 25.0 * 42.0, 1e-9), "{}", r.volume);
}

#[test]
fn a_drum_slid_across_its_axis_is_a_stadium_prism() {
    // radius 5, length 30 along y, slid 12 along x: (pi r^2 + 2 r |v|) L
    let r = swept(ROD, r#""translate":[12,0,0]"#);
    expect_ok(&r);
    assert!(close(r.volume, (PI * 25.0 + 2.0 * 5.0 * 12.0) * 30.0, 1e-9), "{}", r.volume);
    let a = area(r.body.as_ref().unwrap());
    // two stadium ends, the two half cylinders and the two flats
    assert!(close(a, 2.0 * (PI * 25.0 + 2.0 * 5.0 * 12.0) + (2.0 * PI * 5.0 + 2.0 * 12.0) * 30.0, 1e-6), "{a}");
}

#[test]
fn a_drum_slid_aslant_has_exact_volume() {
    // radius 5, length 30 along y, slid by (3, 4, 5): v_par = 4, v_perp = sqrt(34)
    let want = PI * 25.0 * 30.0 + 2.0 * 5.0 * 30.0 * 34f64.sqrt() + PI * 25.0 * 4.0;
    for tr in [r#""translate":[3,4,5]"#, r#""translate":[3,-4,5]"#] {
        let r = swept(ROD, tr);
        expect_ok(&r);
        assert!(close(r.volume, want, 1e-6), "{tr}: {} vs {want}", r.volume);
    }
}

#[test]
fn a_drum_turned_is_refused() {
    let r = swept(ROD, r#""rotate":{"axis":"z","origin":[0,0,0],"angle":30}"#);
    assert_eq!(r.first_error().map(|e| e.code.clone()).as_deref(), Some("sweepBodyUnsupported"), "{:?}", r.errors());
}

#[test]
fn a_cone_slid_is_refused() {
    let r = swept(CONE, r#""translate":[8,5,3]"#);
    assert_eq!(r.first_error().map(|e| e.code.clone()).as_deref(), Some("sweepBodyUnsupported"), "{:?}", r.errors());
}

#[test]
fn a_drum_swung_about_a_parallel_axis_fills_a_ring_sector_with_round_ends() {
    // radius 5, length 30 along y, its axis at x = 0, z = 0; turned 90 degrees about the line x = 20, z = 0 (parallel, clear of it):
    // the section's swept region is the ring sector between radii 15 and 25 (pi/2 of it: (pi/2)(25^2 - 15^2)/2) and two half discs, times 30
    let r = swept(ROD, r#""rotate":{"axis":"y","origin":[20,0,0],"angle":90}"#);
    expect_ok(&r);
    let want = ((PI / 2.0) * (625.0 - 225.0) / 2.0 + PI * 25.0) * 30.0;
    assert!(close(r.volume, want, 1e-9), "{} vs {want}", r.volume);
    let r = swept(ROD, r#""rotate":{"axis":"y","origin":[20,0,0],"angle":270}"#);
    expect_ok(&r);
    let want = ((3.0 * PI / 2.0) * (625.0 - 225.0) / 2.0 + PI * 25.0) * 30.0;
    assert!(close(r.volume, want, 1e-6), "{} vs {want}", r.volume);
}

/// A rectangle on the `front` plane (the world xy plane; extruded along z).
fn front_rect(id: &str, x0: f64, y0: f64, x1: f64, y1: f64) -> String {
    rect(id, x0, y0, x1, y1).replace(r#""id":"top""#, r#""id":"front""#)
}

fn code(r: &Run) -> Option<String> {
    r.first_error().map(|e| e.code.clone())
}

fn expect_unique_faces(r: &Run) {
    let f = r.faces();
    let mut d = f.clone();
    d.dedup();
    assert_eq!(f.len(), d.len(), "repeated face ids: {:?}", f.windows(2).filter(|w| w[0] == w[1]).map(|w| w[0].clone()).collect::<Vec<_>>());
}

/// The box x in [4, 8], y in [-2, 2] (on `front`, 3 high) straddles the foot of the z axis on its x = 4 and x = 8 faces.
fn straddling_box() -> String {
    format!(r#"{},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":3}}"#, front_rect("F1", 4.0, -2.0, 8.0, 2.0))
}

#[test]
fn a_box_across_the_foot_of_the_axis_turned_is_exact() {
    // The x = 4 and x = 8 faces are split at the foot of the axis, and the inner arcs of their sweeps (radii 4 and 8) touch
    // the faces' planes there: the tangent join. Each circle about z meets the rectangle in one arc for r <= 8 and in two arcs
    // (either side of x = 8) beyond, the gap between them filled once the turn passes it, so the swept section is
    // area + gap + phi (R^2 - r^2) / 2 = 16 + (68 atan(1/4) - 16) + phi (68 - 16) / 2, times the height 3.
    for (deg, phi) in [(90.0, PI / 2.0), (-90.0, PI / 2.0), (150.0, 150f64.to_radians())] {
        let r = swept(&straddling_box(), &format!(r#""rotate":{{"axis":"z","origin":[0,0,0],"angle":{deg}}}"#));
        let want = 3.0 * (68.0 * 0.25f64.atan() + 26.0 * phi);
        // built (in the first union order) and exact; were a union order to come out wrong, the checks would take another
        // order or refuse with sweepBodyFailed, never return a wrong body
        expect_ok(&r);
        assert!(close(r.volume, want, 1e-9), "{deg}: {} vs {want}", r.volume);
        expect_unique_faces(&r);
    }
}

/// The square bar screwed: each slice z of the result is the bar's section turned through the part of the screw that keeps the
/// bar at that height, and each circle about z meets the section in one arc, so the slice is 8 + 24 dphi(z). Integrated over z
/// (height H = 3, rise h, turn theta, dphi rising linearly to theta over the rise): 8 (H + h) + 24 theta H, for h below or above H.
fn screw_bar_volume(theta: f64, h: f64) -> f64 {
    8.0 * (3.0 + h.abs()) + 24.0 * theta * 3.0
}

#[test]
fn square_bar_screwed_matches_the_slice_integral() {
    for (deg, rise) in [(90.0, 2.0), (90.0, 10.0), (-90.0, 2.0), (90.0, -2.0), (270.0, 4.0)] {
        let r = swept(&square_bar(), &format!(r#""rotate":{{"axis":"z","origin":[0,0,0],"angle":{deg},"rise":{rise}}}"#));
        expect_ok(&r);
        let want = screw_bar_volume(f64::to_radians(deg).abs(), rise);
        assert!(close(r.volume, want, 1e-9), "{deg} deg, rise {rise}: {} vs {want}", r.volume);
        expect_unique_faces(&r);
    }
}

#[test]
fn a_plain_turn_of_a_revolution_or_more_is_the_full_ring() {
    // the ring between radii 4 and 8, 3 high: 3 pi (64 - 16)
    for deg in [360.0, 720.0, -1080.0] {
        let r = swept(&square_bar(), &format!(r#""rotate":{{"axis":"z","origin":[0,0,0],"angle":{deg}}}"#));
        expect_ok(&r);
        assert!(close(r.volume, 144.0 * PI, 1e-9), "{deg}: {} vs {}", r.volume, 144.0 * PI);
        expect_unique_faces(&r);
    }
}

/// The wedge with section (4,0) (8,0) (8,4) on `front` (the hypotenuse x = 4 + y is a face tilted to the turn axis y), 2 thick.
fn wedge() -> String {
    r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p0","x":4,"y":0},{"id":"p1","x":8,"y":0},{"id":"p2","x":8,"y":4}],
 "entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p0"}],"constraints":[]},
 {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":2}"#
        .to_string()
}

#[test]
fn a_wedge_with_a_tilted_face_turned_matches_the_slice_integral() {
    // Turned about the line along y through (0, 0, zmin - 1): the slice at height y is the rectangle x in [4 + y, 8],
    // z' in [1, 3] (z' measured from the axis), which each circle about the axis meets in one arc, so the swept slice is
    // 2 (4 - y) + phi ((8^2 + 3^2) - ((4 + y)^2 + 1)) / 2 and the volume 16 + 208 phi / 3. One sense turns the tilted face
    // outward (its sweep is built), the other inward (skipped); both give the same volume.
    let (lo, _) = run(&wedge()).bbox();
    for deg in [90.0, -90.0, 120.0] {
        let r = swept(&wedge(), &format!(r#""rotate":{{"axis":"y","origin":[0,0,{}],"angle":{deg}}}"#, lo[2] - 1.0));
        expect_ok(&r);
        let want = 16.0 + 208.0 * f64::to_radians(deg).abs() / 3.0;
        assert!(close(r.volume, want, 1e-7), "{deg}: {} vs {want}", r.volume);
        expect_unique_faces(&r);
    }
}

#[test]
fn a_tilted_face_across_the_plane_of_the_axis_is_cut_where_it_turns() {
    // The axis through (0, 0, zmin + 1): the tilted face reaches both sides of the plane through the axis, so it moves outward on
    // one side and inward on the other; it is cut there and its outward part swept. Independent value: the slice at height y is
    // the rectangle x in [4 + y, 8], z' in [-1, 1] (z' from the axis) turned a quarter turn about the axis.
    let (lo, _) = run(&wedge()).bbox();
    for deg in [90.0, -90.0] {
        let r = swept(&wedge(), &format!(r#""rotate":{{"axis":"y","origin":[0,0,{}],"angle":{deg}}}"#, lo[2] + 1.0));
        // built exactly, or refused (the outward part's sweep meets the rest of the face tangentially along the cut, which the
        // union may not close): never a wrong body
        if r.errors().is_empty() {
            let want = gauss(0.0, 4.0, 64, &|y| turned_rect_area(4.0 + y, 8.0, 1.0, PI / 2.0));
            assert!(close(r.volume, want, 1e-7), "{deg}: {} vs {want}", r.volume);
            expect_unique_faces(&r);
        } else {
            assert_eq!(code(&r).as_deref(), Some("sweepBodyFailed"), "{:?}", r.errors());
            assert!(close(r.volume, 16.0, 1e-9), "the wedge is left as it was: {}", r.volume);
        }
    }
}

#[test]
fn face_ids_are_unique_and_the_body_keeps_its_own() {
    let plain = run(&boxfeat());
    for motion in [r#""translate":[8,5,3]"#, r#""translate":[8,0,0]"#] {
        let r = swept(&boxfeat(), motion);
        expect_ok(&r);
        expect_unique_faces(&r);
        // the faces that stay on the outside keep their names (the -x, -y, -z faces of the box for a slide along +x, +y, +z)
        let f = r.faces();
        assert!(plain.faces().iter().filter(|n| f.contains(n)).count() >= 3, "{f:?}");
        assert!(f.iter().any(|n| n.starts_with("F9.S.F2_")), "{f:?}");
    }
    for motion in [r#""rotate":{"axis":"z","origin":[0,0,0],"angle":90}"#, r#""rotate":{"axis":"z","origin":[0,0,0],"angle":270}"#] {
        let r = swept(&square_bar(), motion);
        expect_ok(&r);
        expect_unique_faces(&r);
    }
}

#[test]
fn a_screw_of_more_than_four_revolutions_is_refused_with_a_way_out() {
    let r = swept(&square_bar(), r#""rotate":{"axis":"z","origin":[0,0,0],"angle":1800,"rise":10}"#);
    assert_eq!(code(&r).as_deref(), Some("sweepBodyUnsupported"), "{:?}", r.errors());
    assert!(r.first_error().unwrap().describe().contains("second sweepBody"), "{:?}", r.errors());
}

#[test]
fn a_face_across_the_foot_of_the_axis_screwed_is_cut_where_it_turns() {
    // The box x in [4, 8], y in [-2, 2], z in [0, 3] screwed a quarter turn about z rising 2: the x = 4 and x = 8 faces move outward
    // on one side of y = 0 and inward on the other, so each is cut there. Independent value: `screwed_box_volume` (slices about z),
    // 205.50508557938 (also by adaptive quadrature offline).
    let r = swept(&straddling_box(), r#""rotate":{"axis":"z","origin":[0,0,0],"angle":90,"rise":2}"#);
    expect_ok(&r);
    let want = screwed_box_volume(PI / 2.0, 2.0);
    assert!(close(r.volume, want, 1e-7), "{} vs {want}", r.volume);
    expect_unique_faces(&r);
}

/// Composite 8-point Gauss-Legendre over [a, b] in n panels.
fn gauss(a: f64, b: f64, n: usize, f: &dyn Fn(f64) -> f64) -> f64 {
    const X: [f64; 4] = [0.1834346424956498, 0.525532409916329, 0.7966664774136267, 0.9602898564975363];
    const W: [f64; 4] = [0.362683783378362, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];
    let h = (b - a) / n as f64;
    let mut s = 0.0;
    for i in 0..n {
        let (m, r) = (a + h * (i as f64 + 0.5), h / 2.0);
        for k in 0..4 {
            s += W[k] * r * (f(m - r * X[k]) + f(m + r * X[k]));
        }
    }
    s
}

/// The area the rectangle x in [a, b], |y| <= hw (0 < a <= b) fills turned through `span` (at most a half turn) about the
/// origin, integrated over circles about it: a circle of radius rho meets the rectangle in the angles lo <= |theta| <= hi,
/// hi = min(asin(hw / rho), acos(a / rho)), lo = acos(min(1, b / rho)) (two arcs beyond rho = b), and the turned arcs fill
/// 2 hi + span once the turn closes the gap 2 lo between them, 2 (hi - lo + span) before.
fn turned_rect_area(a: f64, b: f64, hw: f64, span: f64) -> f64 {
    let measure = |rho: f64| -> f64 {
        let hi = (hw / rho).min(1.0).asin().min((a / rho).min(1.0).acos());
        let lo = (b / rho).min(1.0).acos();
        if hi <= lo {
            return 0.0;
        }
        if lo == 0.0 || span >= 2.0 * lo {
            2.0 * hi + span
        } else {
            2.0 * (hi - lo + span)
        }
    };
    let rmax = (b * b + hw * hw).sqrt();
    let mut br = vec![a, (a * a + hw * hw).sqrt().min(rmax), b, rmax];
    let kink = b / (span / 2.0).cos();
    if kink > b && kink < rmax {
        br.push(kink);
    }
    br.sort_by(f64::total_cmp);
    br.windows(2).filter(|w| w[1] > w[0]).map(|w| gauss(w[0], w[1], 64, &|rho| rho * measure(rho))).sum()
}

/// The volume the box x in [4, 8], y in [-2, 2], z in [0, 3] fills under a screw about z of `theta` (radians) rising `rise` (> 0)
/// over it, by direct integration: at height z the slice is the rectangle turned through the angles phi in [0, theta] whose rise
/// phi rise / theta lies in [z - 3, z].
fn screwed_box_volume(theta: f64, rise: f64) -> f64 {
    let slice = |z: f64| -> f64 {
        let (s0, s1) = (((z - 3.0) / rise).max(0.0), (z / rise).min(1.0));
        if s1 <= s0 {
            return 0.0;
        }
        turned_rect_area(4.0, 8.0, 2.0, (s1 - s0) * theta)
    };
    let mut bz = vec![0.0, rise, 3.0, 3.0 + rise];
    bz.sort_by(f64::total_cmp);
    bz.windows(2).filter(|w| w[1] > w[0]).map(|w| gauss(w[0], w[1], 64, &slice)).sum()
}

#[test]
fn a_rounded_box_slid_aslant_matches_steiner_formula() {
    let bx = r#"{"type":"box","id":"F1","op":"newBody","size":[10,6,4],"center":[5,3,2]}"#;
    let fl = r#"{"type":"fillet","id":"F2","radius":1,"edges":[
        {"faces":["F1.C0","F1.S.e1"],"at":[5,0,0]},{"faces":["F1.C0","F1.S.e2"],"at":[10,3,0]},
        {"faces":["F1.C0","F1.S.e3"],"at":[5,6,0]},{"faces":["F1.C0","F1.S.e4"],"at":[0,3,0]},
        {"faces":["F1.C1","F1.S.e1"],"at":[5,0,4]},{"faces":["F1.C1","F1.S.e2"],"at":[10,3,4]},
        {"faces":["F1.C1","F1.S.e3"],"at":[5,6,4]},{"faces":["F1.C1","F1.S.e4"],"at":[0,3,4]},
        {"faces":["F1.S.e1","F1.S.e4"],"at":[0,0,2]},{"faces":["F1.S.e1","F1.S.e2"],"at":[10,0,2]},
        {"faces":["F1.S.e2","F1.S.e3"],"at":[10,6,2]},{"faces":["F1.S.e3","F1.S.e4"],"at":[0,6,2]}
    ]}"#;
    let sw = r#"{"type":"sweepBody","id":"F3","translate":[8,5,3]}"#;
    let r = run(&format!("{bx},{fl},{sw}"));
    expect_ok(&r);
    let want_v = 694.65445273044353;
    let want_a = 474.11451085738198;
    let got_a = ck_topo::mass::mass_props(r.body.as_ref().unwrap()).area;
    assert!(close(r.volume, want_v, 1e-6), "vol {} vs {want_v}", r.volume);
    assert!(close(got_a, want_a, 1e-6), "area {got_a} vs {want_a}");
}

#[test]
fn short_bar_screwed_through_rod_cuts_cleanly() {
    // A bar straddling the foot of the z axis is split along its grazing line (vel . pf.z == 0);
    // the inner cylinder swept from that line must take its outward normal from t x vel, not t x pf.z.
    let feats = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p0","x":0,"y":0}],"entities":[{"type":"circle","id":"c1","c":"p0","r":5}],"constraints":[]},{"type":"extrude","id":"F2","op":"newBody","sketch":"F1","end":"blind","depth":20,"body":"Plate"},{"type":"sketch","id":"F3","plane":{"kind":"std","id":"front"},"points":[{"id":"p0","x":4,"y":-1.5},{"id":"p1","x":12,"y":-1.5},{"id":"p2","x":12,"y":1.5},{"id":"p3","x":4,"y":1.5}],"entities":[{"type":"line","id":"e1","p1":"p0","p2":"p1"},{"type":"line","id":"e2","p1":"p1","p2":"p2"},{"type":"line","id":"e3","p1":"p2","p2":"p3"},{"type":"line","id":"e4","p1":"p3","p2":"p0"}],"constraints":[]},{"type":"extrude","id":"F4","op":"newBody","sketch":"F3","end":"mid","depth":2,"body":"Tool"},{"type":"moveBody","id":"F5","bodies":[{"body":"Tool"}],"rotate":{"axis":"z","origin":[0,0,0],"angle":-90},"translate":[0,0,-1.5]},{"type":"sweepBody","id":"F6","bodies":[{"body":"Tool"}],"rotate":{"axis":"z","origin":[0,0,0],"angle":1440,"rise":24.0}},{"type":"combine","id":"F7","op":"cut","target":{"body":"Plate"},"tools":[{"body":"Tool"}]}"#;
    let r = run(feats);
    expect_ok(&r);
    let m = ck_topo::mass::mass_props(r.body.as_ref().unwrap());
    assert!(close(m.volume, 1326.863560359268, 1e-6), "vol {}", m.volume);
    assert!(close(m.area, 882.290972524117, 1e-6), "area {}", m.area);
}

/// A block x in [5, 15], y in [0, y1], z in [0, depth] (first quadrant, one side on the plane through the axis) screwed about z:
/// each circle about the axis meets its section in one arc, so the slice at height z is 10 y1 + dphi(z) (15^2 + y1^2 - 5^2) / 2
/// and the volume 10 y1 (depth + rise) + theta depth (200 + y1^2) / 2.
#[test]
fn a_block_screwed_matches_the_slice_integral_where_its_corners_lie_inside_the_sweep() {
    // several of these were refused "a corner of the body is outside the result" although the result was right: the corner
    // check's ray met a helical face on a boundary of its solver cells and counted that crossing twice
    for (y1, depth, deg, rise) in [
        (5.0, 20.0, 90.0, 5.0),
        (5.0, 20.0, 90.0, 10.0),
        (5.0, 20.0, 180.0, 10.0),
        (5.0, 20.0, 360.0, 40.0),
        (20.0, 5.0, 90.0, -10.0),
        (10.0, 5.0, 180.0, 10.0),
    ] {
        let base = format!(
            r#"{},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{depth}}}"#,
            front_rect("F1", 5.0, 0.0, 15.0, y1)
        );
        let r = swept(&base, &format!(r#""rotate":{{"axis":"z","origin":[0,0,0],"angle":{deg},"rise":{rise}}}"#));
        expect_ok(&r);
        // a fall is the mirror image of a rise only for the opposite turn; the slice areas do not depend on the sense
        let want = 10.0 * y1 * (depth + f64::abs(rise)) + f64::to_radians(deg) * depth * (200.0 + y1 * y1) / 2.0;
        assert!(close(r.volume, want, 1e-7), "y1 {y1}, depth {depth}, {deg} deg, rise {rise}: {} vs {want}", r.volume);
        expect_unique_faces(&r);
    }
}

#[test]
fn a_screw_refused_for_a_face_across_the_foot_of_the_axis_says_what_to_change() {
    // the x = 5 and x = 15 faces of the block y in [-10, 10] move outward on one side of y = 0 and inward on the other
    let base = format!(r#"{},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":5}}"#, front_rect("F1", 5.0, -10.0, 15.0, 10.0));
    let r = swept(&base, r#""rotate":{"axis":"z","origin":[0,0,0],"angle":90,"rise":10}"#);
    // not built today; were it built, it must be a valid solid of the slice integral's volume (the turned rectangle at each height)
    if r.errors().is_empty() {
        expect_ok(&r);
        let slice = |z: f64| -> f64 {
            let (s0, s1) = (((z - 5.0) / 10.0).max(0.0), (z / 10.0).min(1.0));
            if s1 <= s0 { 0.0 } else { turned_rect_area(5.0, 15.0, 10.0, (s1 - s0) * std::f64::consts::FRAC_PI_2) }
        };
        let want: f64 = [(0.0, 5.0), (5.0, 10.0), (10.0, 15.0)].iter().map(|&(a, b)| gauss(a, b, 64, &slice)).sum();
        assert!(close(r.volume, want, 1e-6), "vol {} vs {want}", r.volume);
    } else {
        assert_eq!(code(&r).as_deref(), Some("sweepBodyFailed"), "{:?}", r.errors());
        assert!(r.first_error().unwrap().describe().contains("split the body with a plane through the turn axis"), "{:?}", r.errors());
        assert!(close(r.volume, 1000.0, 1e-9), "the block is left as it was: {}", r.volume);
    }
}
