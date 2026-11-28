//! `hole` placed on a face (no sketch plane): drilled along the local surface normal, on a cylinder wall (with `cpattern` about
//! the wall) and on a wavy wall (with `curvepattern` `orientation:"normal"` along a curve projected onto the wall). The
//! expectations are independent of the kernel's own hole code: the hole volume is integrated here from the geometry, the
//! normals come from the face's own surface.
use ck_core::linalg::Vec3;
use ck_geom::surface::Surface;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;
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

struct Out {
    body: Option<Body>,
    errors: Vec<String>,
    warnings: Vec<String>,
}

fn run(features: &str) -> Out {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::parse(&src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let fmt = |e: &regen::RegenError| format!("{}: {}", e.feature, e.error.describe());
    Out { body: ex.0.body.clone(), errors: r.errors.iter().map(fmt).collect(), warnings: r.warnings.iter().filter(|w| w.error.code != "unknownField").map(fmt).collect() }
}

fn volume(b: &Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

/// The D-shaped plate: a chord of 120 and a round wall of radius `R` about (0, -8), thickness 30, optional 1 mm fillet round
/// both caps and the two corners of the wall.
const CHORD_HALF: f64 = 60.0;
const CY: f64 = -8.0;
fn radius() -> f64 {
    (CHORD_HALF * CHORD_HALF + CY * CY).sqrt()
}
fn plate(fillet: bool) -> String {
    let sk = format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"O","x":0,"y":0,"fixed":true}},{{"id":"p1","x":{CHORD_HALF},"y":0}},{{"id":"p2","x":-{CHORD_HALF},"y":0}},{{"id":"p3","x":0,"y":{CY}}}],"entities":[{{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"arc","c":"p3","p1":"p1","p2":"p2"}}],"constraints":[]}}"#
    );
    let ex = r#",{"type":"extrude","op":"add","sketch":"F1","end":"blind","depth":30,"id":"F2"}"#;
    let top = radius() + CY;
    let fil = format!(
        r#",{{"type":"fillet","radius":1,"edges":[{{"faces":["F2.C1","F2.S.e1"],"at":[0,0,30]}},{{"faces":["F2.C1","F2.S.e2"],"at":[0,{top},30]}},{{"faces":["F2.S.e1","F2.S.e2"],"at":[{CHORD_HALF},0,15]}},{{"faces":["F2.S.e1","F2.S.e2"],"at":[-{CHORD_HALF},0,15]}},{{"faces":["F2.C0","F2.S.e1"],"at":[0,0,0]}},{{"faces":["F2.C0","F2.S.e2"],"at":[0,{top},0]}}],"id":"F4"}}"#
    );
    format!("{sk}{ex}{}", if fillet { fil } else { String::new() })
}

/// The name of the plate's round wall (the one cylinder with the big radius).
fn wall_name(b: &Body) -> String {
    let mut found = vec![];
    for f in b.face_ids() {
        if let Surface::Cylinder { r, .. } = &b.face(f).surface {
            if *r > 20.0 {
                found.push(b.face_id_str(f));
            }
        }
    }
    assert_eq!(found.len(), 1, "one round wall expected, found {found:?}");
    found.pop().unwrap()
}

/// Volume of one blind hole of radius `rh` and depth `h` (flat floor `h` under the wall's lowest line) drilled radially into
/// a cylinder of radius `big`: the integral over the disc `s² + z² <= rh²` of `sqrt(big² - s²) - (big - h)`.
fn radial_hole_volume(rh: f64, h: f64, big: f64) -> f64 {
    let n = 200_000;
    let mut sum = 0.0;
    for i in 0..n {
        let s = -rh + (i as f64 + 0.5) * 2.0 * rh / n as f64;
        let chord = 2.0 * (rh * rh - s * s).sqrt();
        sum += chord * ((big * big - s * s).sqrt() - (big - h));
    }
    sum * 2.0 * rh / n as f64
}

#[test]
fn hole_on_the_round_wall_patterned_about_the_wall() {
    // the plate with its fillet: the wall's name has changed, the plate alone tells it
    let base = run(&plate(true));
    assert!(base.errors.is_empty(), "{:?}", base.errors);
    let v0 = volume(base.body.as_ref().unwrap());
    let wall = wall_name(base.body.as_ref().unwrap());
    let holes = format!(
        r#"{},{{"type":"hole","id":"H5","face":"{wall}","around":25,"alongAxis":15,"size":"M3","fit":"normal","end":"blind","depth":15}},{{"type":"cpattern","id":"C6","seeds":["H5"],"axis":{{"kind":"face","id":"{wall}"}},"count":6,"angle":130,"equal":true}}"#,
        plate(true).as_str()
    );
    let r = run(&holes);
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    let b = r.body.as_ref().unwrap();
    let expect = 6.0 * radial_hole_volume(1.7, 15.0, radius());
    let got = v0 - volume(b);
    eprintln!("six radial holes remove {got:.4} mm3, independent expectation {expect:.4}; warnings {:?}", r.warnings);
    assert!((got - expect).abs() <= expect * 5e-4, "six holes remove {got}, expected {expect}");
    // six hole walls, each a cylinder of diameter 3.4 whose axis points at the wall's axis (radial)
    let mut n = 0;
    for f in b.face_ids() {
        if let Surface::Cylinder { frame, r } = &b.face(f).surface {
            if (*r - 1.7).abs() < 0.2 {
                n += 1;
                assert!((r - 1.7).abs() < 1e-6, "hole radius {r}");
                let radial = frame.o - Vec3::new(0.0, CY, frame.o.z);
                let cos = frame.z.dot(radial.normalize()).abs();
                assert!(cos > 1.0 - 1e-9, "hole axis is not radial: cos {cos}");
            }
        }
    }
    assert_eq!(n, 6, "six hole walls");
}

#[test]
fn a_point_off_the_face_is_refused_with_the_nearest_point() {
    let base = run(&plate(false));
    let wall = wall_name(base.body.as_ref().unwrap());
    // a point beside the wall, past the end of the face along the axis
    let r = run(&format!(
        r#"{},{{"type":"hole","id":"H5","face":"{wall}","at":[0,{},60],"size":"M3","end":"blind","depth":5}}"#,
        plate(false),
        radius() + CY
    ));
    assert_eq!(r.errors.len(), 1, "{:?}", r.errors);
    assert!(r.errors[0].contains("holePointOffFace") && r.errors[0].contains("nearest") && r.errors[0].contains("hint"), "{:?}", r.errors);
}

#[test]
fn a_stale_face_name_says_what_it_became() {
    let r = run(&format!(
        r#"{},{{"type":"hole","id":"H5","face":"F2.S.e7","at":[0,50,15],"size":"M3","end":"blind","depth":5}}"#,
        plate(true)
    ));
    assert_eq!(r.errors.len(), 1, "{:?}", r.errors);
    assert!(r.errors[0].contains("missingReference") && r.errors[0].contains("hint"), "{:?}", r.errors);
}

/// A wall whose top is a sine wave of amplitude `a` and wavelength 40 over x in [-60, 60], 25 below it, 30 thick (z 0..30).
fn wave_wall(a: f64) -> String {
    let n = 24;
    let mut pts = String::new();
    let mut ids = vec![];
    for i in 0..=n {
        let x = -60.0 + 120.0 * i as f64 / n as f64;
        let y = a * (2.0 * PI * x / 40.0).sin();
        pts += &format!(r#"{{"id":"s{i}","x":{x},"y":{y}}},"#);
        ids.push(format!(r#""s{i}""#));
    }
    format!(
        r#"{{"type":"sketch","id":"W1","plane":{{"kind":"std","id":"front"}},"points":[{pts}{{"id":"b1","x":60,"y":-25}},{{"id":"b0","x":-60,"y":-25}}],"entities":[{{"id":"e1","type":"spline","pts":[{}]}},{{"id":"e2","type":"line","p1":"s{n}","p2":"b1"}},{{"id":"e3","type":"line","p1":"b1","p2":"b0"}},{{"id":"e4","type":"line","p1":"b0","p2":"s0"}}],"constraints":[]}},{{"type":"extrude","op":"add","sketch":"W1","end":"blind","depth":30,"id":"W2"}}"#,
        ids.join(",")
    )
}

/// The wavy face: the one that is neither a plane nor a cylinder.
fn wave_face(b: &Body) -> ck_topo::body::FaceId {
    let f: Vec<_> = b.face_ids().filter(|&f| !matches!(b.face(f).surface, Surface::Plane { .. } | Surface::Cylinder { .. })).collect();
    assert_eq!(f.len(), 1, "one free-form face expected");
    f[0]
}

/// Six holes of 3.4 mm, 12 deep, equally spaced along a curve projected onto the wave at mid-thickness, each along the local normal.
fn wave_with_holes(a: f64, orient: &str) -> String {
    let x0 = -48.0;
    let y0 = a * (2.0 * PI * x0 / 40.0).sin();
    // only the `normal` copies retry with a bounded perturbation by themselves
    let extra = if orient == "fixed" { r#","retryPerturb":true"# } else { "" };
    format!(
        r#"{},{{"type":"sketch","id":"L1","plane":{{"kind":"std","id":"xz"}},"points":[{{"id":"a","x":-48,"y":15}},{{"id":"b","x":48,"y":15}}],"entities":[{{"id":"e1","type":"line","p1":"a","p2":"b"}}],"constraints":[]}},{{"type":"projectCurve","id":"P1","sketch":"L1","faces":["W2.S.e1"]}},{{"type":"hole","id":"H5","face":"W2.S.e1","at":[{x0},{y0},15],"diameter":3.4,"end":"blind","depth":12}},{{"type":"curvepattern","id":"C6","seeds":["H5"],"path":{{"kind":"curve","id":"P1"}},"face":"W2.S.e1","orientation":"{orient}","count":6,"equal":true{extra}}}"#,
        wave_wall(a)
    )
}

/// Every hole wall of `b` against the wave face's own normal at the hole's centre: (axis-to-normal angle in degrees, radius, lean of
/// the axis from the y direction in degrees).
fn wave_holes(b: &Body) -> Vec<(f64, f64, f64)> {
    let wave = wave_face(b);
    let mut out = vec![];
    for f in b.face_ids() {
        if let Surface::Cylinder { frame, r } = &b.face(f).surface {
            let (u, v, q) = b.face(wave).surface.closest_point(frame.o);
            assert!(q.dist(frame.o) < 0.02, "the hole's start is {} from the wave", q.dist(frame.o));
            let n = b.outward_normal(wave, u, v);
            let c = frame.z.normalize().dot(n).abs().min(1.0);
            out.push((c.acos().to_degrees(), *r, frame.z.normalize().y.abs().min(1.0).acos().to_degrees()));
        }
    }
    out
}

#[test]
fn six_holes_along_a_curve_on_a_wavy_wall_follow_the_normal() {
    for a in [6.0, 9.0] {
        let wall = run(&wave_wall(a));
        assert!(wall.errors.is_empty(), "{:?}", wall.errors);
        let v0 = volume(wall.body.as_ref().unwrap());
        let r = run(&wave_with_holes(a, "normal"));
        assert!(r.errors.is_empty(), "amplitude {a}: {:?}", r.errors);
        let b = r.body.as_ref().unwrap();
        let holes = wave_holes(b);
        eprintln!("amplitude {a}: holes (angle deg, radius) {holes:?}; removed {:.3} mm3; warnings {:?}", v0 - volume(b), r.warnings);
        assert_eq!(holes.len(), 6, "six hole walls");
        // the holes must really lean (a path that put every hole on a crest or trough would leave them all vertical)
        let lean = holes.iter().map(|h| h.2).fold(0.0_f64, f64::max);
        assert!(lean > 10.0, "amplitude {a}: the holes should lean with the wave, the most leaning is {lean} degrees from vertical");
        for (ang, rad, _) in &holes {
            assert!(*ang < 0.05, "amplitude {a}: a hole axis is {ang} degrees off the surface normal");
            assert!((rad - 1.7).abs() < 0.01, "hole radius {rad}");
        }
        // six holes of pi r^2 * 12 (the wavy top only bends the sag of each by a fraction of a mm)
        let expect = 6.0 * PI * 1.7 * 1.7 * 12.0;
        let got = v0 - volume(b);
        assert!((got - expect).abs() < expect * 0.02, "amplitude {a}: holes remove {got}, expected about {expect}");
    }
}

#[test]
fn copies_that_keep_the_seed_direction_are_not_normal_to_the_wave() {
    // the existing orientation, for contrast: the same pattern with `fixed` leaves the holes off the normal
    let r = run(&wave_with_holes(6.0, "fixed"));
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    let holes = wave_holes(r.body.as_ref().unwrap());
    eprintln!("fixed copies: {holes:?}");
    assert_eq!(holes.len(), 6, "six hole walls");
    let worst = holes.iter().map(|h| h.0).fold(0.0, f64::max);
    assert!(worst > 10.0, "fixed copies were expected to leave the normal, worst {worst}");
}

#[test]
fn a_fillet_renames_the_wall_and_the_references_say_what_it_became() {
    let base = run(&plate(true));
    let b = base.body.as_ref().unwrap();
    let wall = wall_name(b);
    let mut names: Vec<String> = b.face_ids().map(|f| b.face_id_str(f)).collect();
    names.sort();
    eprintln!("wall after the fillet: {wall}; faces {names:?}");
    // the hole is found by the name it was given before the fillet, whichever piece of that face it lands on
    let r = run(&format!(
        r#"{},{{"type":"hole","id":"H5","face":"F2.S.e2","around":25,"alongAxis":15,"size":"M3","end":"blind","depth":15}}"#,
        plate(true)
    ));
    assert!(r.errors.is_empty(), "the old wall name still finds the wall: {:?}", r.errors);
    eprintln!("hole through the old name: warnings {:?}", r.warnings);
    // a pattern about the old name: either it resolves, or the error lists the faces the name became
    let r = run(&format!(
        r#"{},{{"type":"hole","id":"H5","face":"{wall}","around":25,"alongAxis":15,"size":"M3","end":"blind","depth":15}},{{"type":"cpattern","id":"C6","seeds":["H5"],"axis":{{"kind":"face","id":"F2.S.e2"}},"count":3,"angle":60}}"#,
        plate(true)
    ));
    eprintln!("cpattern about the old name: errors {:?} warnings {:?}", r.errors, r.warnings);
    if wall != "F2.S.e2" && !r.errors.is_empty() {
        let e = &r.errors[0];
        assert!(e.contains("missingReference") && e.contains("hint") && e.contains(&wall), "the error must name the new face {wall}: {e}");
    }
}

/// A round bar of radius 20 (z 0 to 30) with a radial 3 mm hole 5 deep at (20, 0, 15) patterned by `curvepattern`
/// `orientation:"normal"` along a half circle of the bar's wall at mid height: `count` copies (none for 0) equally spaced round it.
fn bar_with_ring_of_holes(count: usize) -> String {
    let pat = if count == 0 {
        String::new()
    } else {
        format!(r#",{{"type":"curvepattern","id":"C6","seeds":["H5"],"path":{{"kind":"sketch","id":"S8"}},"face":"F2.S.e1","orientation":"normal","count":{count},"equal":true}}"#)
    };
    format!(
        r#"{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":20}}],"constraints":[]}},{{"type":"extrude","op":"add","sketch":"F1","end":"blind","depth":30,"id":"F2"}},{{"type":"plane","id":"PT","mode":"offset","base":{{"kind":"std","id":"front"}},"offset":15}},{{"type":"sketch","id":"S8","plane":{{"kind":"feature","id":"PT"}},"points":[{{"id":"c","x":0,"y":0}},{{"id":"a","x":20,"y":0}},{{"id":"b","x":-20,"y":0}}],"entities":[{{"type":"arc","id":"e1","c":"c","p1":"a","p2":"b"}}],"constraints":[]}},{{"type":"hole","id":"H5","face":"F2.S.e1","at":[20,0,15],"diameter":3,"end":"blind","depth":5}}{pat}"#
    )
}

#[test]
fn two_copies_half_a_turn_apart_on_a_bar_are_turned_to_their_own_normal() {
    // the copy opposite the seed has the exactly opposite normal: it must be turned half a turn, not only moved (moved alone it
    // would drill the wrong way, out of the bar, and remove nothing)
    let bar = run(&bar_with_ring_of_holes(0));
    assert!(bar.errors.is_empty(), "{:?}", bar.errors);
    let v1 = volume(bar.body.as_ref().unwrap());
    let r = run(&bar_with_ring_of_holes(2));
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    let b = r.body.as_ref().unwrap();
    let removed = v1 - volume(b);
    let one_hole = PI * 1.5 * 1.5 * 5.0;
    assert!((removed - one_hole).abs() < one_hole * 0.05, "the second hole removes {removed} mm3, expected about {one_hole}");
    let mut axes = vec![];
    for f in b.face_ids() {
        if let Surface::Cylinder { frame, r } = &b.face(f).surface {
            if (*r - 1.5).abs() < 1e-6 {
                let radial = Vec3::new(frame.o.x, frame.o.y, 0.0).normalize();
                axes.push(frame.z.normalize().dot(radial).abs());
            }
        }
    }
    assert_eq!(axes.len(), 2, "two hole walls");
    assert!(axes.iter().all(|a| *a > 0.999), "both hole axes are along the radius: {axes:?}");
}
