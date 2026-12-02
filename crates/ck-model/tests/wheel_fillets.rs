//! A wheel: a hub (radius 7.5, 6 deep), two opposite quarter-sector plates from radius 7.5 to 50 (5 deep) and a rim ring
//! from radius 50 to 55 (30 deep), the three extrudes fused in that order and then filleted.
//!
//! * `wheel_plates_r5_then_r10_vertical.json`: R5 where the plate tops meet the rim, then R10 on the eight vertical
//!   concave edges (plate side with hub, plate side with rim). The four rim-side edges run up to y = 10 where the torus of
//!   the R5 blend ends them; the R10 follows the faces up to the plate top the torus rises from and is cut off flush
//!   with it there (issue 35), so it builds. The other order (R10 first, then the R5 on the plate-top arcs) builds too.
//! * `wheel_plates_r10_hub_edge.json`: R10 on the arcs where the plate tops meet the hub, which stands 1 mm above the
//!   plates (radius larger than the face it rolls over). It builds as a pair of tori over the hub's top edge.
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

/// (regen errors as text, the body, its validity issues)
fn build(src: &str) -> (Vec<String>, ck_topo::body::Body, usize) {
    let part = Part::parse(src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errors = r.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect();
    let b = ex.0.body.take().expect("a body");
    let issues = ck_topo::check::check(&b, 1e-6).len();
    (errors, b, issues)
}

/// The hub fillet no longer answers `blendOverflow`: it builds, valid, as two tori (one per plate arc).
#[test]
fn r10_on_the_plate_to_short_hub_edge_builds_valid() {
    let (errors, b, issues) = build(include_str!("fixtures/wheel_plates_r10_hub_edge.json"));
    assert!(errors.is_empty(), "{errors:?}");
    assert_eq!(issues, 0);
    let tori = b.face_ids().filter(|&f| matches!(b.face(f).surface, ck_geom::surface::Surface::Torus { .. })).count();
    assert_eq!(tori, 2, "one torus per plate arc");
}


// ---- issue 35: R10 on the vertical concave edges after an R5 at the rim

/// The base (hub, plates, rim) as the text of a part up to and including a trailing `, `.
fn prefix() -> &'static str {
    include_str!("fixtures/wheel_plates_r5_then_r10_vertical.json").split_once(r#"{"type": "fillet""#).unwrap().0
}

fn doc(fillets: &[String]) -> String {
    let base = prefix().trim_end().trim_end_matches(',');
    let mut d = base.to_string();
    for f in fillets {
        d.push_str(", ");
        d.push_str(f);
    }
    d.push_str("]}");
    d
}

fn pick(a: &str, b: &str, at: [f64; 3]) -> String {
    format!(r#"{{"faces": ["{a}", "{b}"], "at": [{}, {}, {}]}}"#, at[0], at[1], at[2])
}

fn fillet(id: &str, radius: f64, picks: &[String]) -> String {
    format!(r#"{{"type": "fillet", "id": "{id}", "radius": {radius}, "edges": [{}]}}"#, picks.join(", "))
}

/// The R5 where the plate tops meet the rim (the two arcs of the first plate pair).
fn r5(radius: f64) -> String {
    let q = 35.35533905932738;
    fillet(
        "F7",
        radius,
        &[pick("F4.C1~1", "F6.S.e2", [q, 5.0, -q]), pick("F4.C1~3", "F6.S.e2", [-q, 5.0, q])],
    )
}

/// The vertical concave edges: `(side plane, hub or rim wall, point)`; hub side four, rim side four.
fn vertical(hub: bool, rim: bool, radius: f64) -> String {
    let mut p = vec![];
    for (s, hub_at, rim_at) in [
        ("F4.S.se1", [7.5, 2.5, 0.0], [50.0, 2.5, 0.0]),
        ("F4.S.se3", [0.0, 2.5, -7.5], [0.0, 2.5, -50.0]),
        ("F4.S.te1", [-7.5, 2.5, 0.0], [-50.0, 2.5, 0.0]),
        ("F4.S.te3", [0.0, 2.5, 7.5], [0.0, 2.5, 50.0]),
    ] {
        if hub {
            p.push(pick(s, "F2.S.e1", hub_at));
        }
        if rim {
            p.push(pick(s, "F6.S.e2", rim_at));
        }
    }
    fillet("F8", radius, &p)
}

struct Built {
    errors: Vec<String>,
    body: ck_topo::body::Body,
}

fn build_doc(d: &str) -> Built {
    let part = Part::parse(d).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errors = r.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect();
    Built { errors, body: ex.0.body.take().expect("a body") }
}

fn volume(b: &ck_topo::body::Body) -> f64 {
    ck_topo::mass::mass_props(b).volume
}

/// A built body is valid in every check this test file has: the topology check, the validator, the tessellation.
fn assert_sound(b: &ck_topo::body::Body, what: &str) {
    assert_eq!(ck_topo::check::check(b, 1e-6).len(), 0, "{what}: topology check");
    let v: Vec<String> = ck_check::validate(b, 1e-6).into_iter().map(|i| format!("{} {}: {}", i.code, i.entity, i.detail)).collect();
    assert!(v.is_empty(), "{what}: validate {v:?}");
    let m = ck_tess::mesh::tessellate(b).mesh;
    assert!(m.failed.is_empty(), "{what}: faces that did not mesh: {:?}", m.failed_why);
}

/// Area of the concave-corner section of a rolling ball of radius `r` between a radial plane and the hub cylinder
/// (radius `hub`, convex): the part of the triangle (axis, contact on the plane, ball centre) that lies outside the ball and
/// outside the hub.
fn hub_section(hub: f64, r: f64) -> f64 {
    let xc = ((hub + r).powi(2) - r * r).sqrt();
    0.5 * xc * r - 0.5 * r * r * xc.atan2(r) - 0.5 * hub * hub * r.atan2(xc)
}

/// The same at the rim wall (concave cylinder, radius `wall`, the ball inside it).
fn rim_section(wall: f64, r: f64) -> f64 {
    let xc = ((wall - r).powi(2) - r * r).sqrt();
    0.5 * wall * wall * r.atan2(xc) - (0.5 * xc * r + 0.5 * r * r * (std::f64::consts::PI - xc.atan2(r)))
}

const PLATE: f64 = 5.0;

fn base_volume() -> f64 {
    let b = build_doc(&doc(&[]));
    assert!(b.errors.is_empty(), "{:?}", b.errors);
    volume(&b.body)
}

/// R10 on the eight vertical concave edges of the plain wheel (no R5): builds, and adds the section of every edge
/// (planar plane / hub and plane / rim corner areas, rolling ball) over the plate's depth.
#[test]
fn r10_on_the_vertical_edges_of_the_plain_wheel_builds() {
    let b = build_doc(&doc(&[vertical(true, true, 10.0)]));
    assert!(b.errors.is_empty(), "{:?}", b.errors);
    assert_sound(&b.body, "r10 vertical, plain wheel");
    let want = 4.0 * PLATE * (hub_section(7.5, 10.0) + rim_section(50.0, 10.0));
    let got = volume(&b.body) - base_volume();
    assert!((got - want).abs() < 2e-3 * want, "added {got}, rolling-ball sections give {want}");
    // (the rim is 5 thick, thinner than the round: the tool must not come out through its outer wall)
    let (lo, hi) = b.body.bbox();
    assert!(hi.x.max(hi.z).max(-lo.x).max(-lo.z) < 55.0 + 1e-6, "material outside the rim: bbox {lo:?} {hi:?}");
}

/// After the R5 the four hub-side vertical edges (they end on the flat plate top) build, as before: R10, valid, and the
/// added volume is the hub-side section over the plate's depth.
#[test]
fn r10_on_the_hub_side_vertical_edges_after_r5_builds() {
    let r5_only = build_doc(&doc(&[r5(5.0)]));
    assert!(r5_only.errors.is_empty(), "{:?}", r5_only.errors);
    let b = build_doc(&doc(&[r5(5.0), vertical(true, false, 10.0)]));
    assert!(b.errors.is_empty(), "{:?}", b.errors);
    assert_sound(&b.body, "r5 then r10 on the hub side");
    let want = 4.0 * PLATE * hub_section(7.5, 10.0);
    let got = volume(&b.body) - volume(&r5_only.body);
    assert!((got - want).abs() < 2e-3 * want, "added {got}, rolling-ball sections give {want}");
}

/// Issue 35: the rim-side vertical edges run up to the torus of the R5. The round follows the faces up to the plate top the
/// torus rises from and is cut off flush with it there: it builds, valid, whichever of the selections it is in and at any
/// radius of either round, and adds the rolling-ball section of every edge (planar plane / hub or rim corner areas) over the
/// plate's depth, as the plain wheel does.
#[test]
fn r10_on_the_vertical_edges_after_r5_builds_with_the_ball_sections() {
    let r5_only = build_doc(&doc(&[r5(5.0)]));
    assert!(r5_only.errors.is_empty(), "{:?}", r5_only.errors);
    for (what, round5, hub, rim, rad) in [
        ("all eight, R10", 5.0, true, true, 10.0),
        ("rim side, R10", 5.0, false, true, 10.0),
        ("all eight, R3", 5.0, true, true, 3.0),
        ("all eight, R10 after R2", 2.0, true, true, 10.0),
    ] {
        let kept = build_doc(&doc(&[r5(round5)]));
        let b = build_doc(&doc(&[r5(round5), vertical(hub, rim, rad)]));
        assert!(b.errors.is_empty(), "{what}: {:?}", b.errors);
        assert_sound(&b.body, what);
        let want = 4.0 * PLATE * (if hub { hub_section(7.5, rad) } else { 0.0 } + if rim { rim_section(50.0, rad) } else { 0.0 });
        let got = volume(&b.body) - volume(&kept.body);
        // (the R10's round adds its ball sections below the plate top, and the R5 runs on over the corner fill it makes: that
        // fill is the difference to the sections, and is the volume of the other order of the two rounds)
        assert!(got > want * (1.0 - 2e-3), "{what}: added {got}, rolling-ball sections give {want}");
        let swapped = build_doc(&doc(&[vertical(hub, rim, rad), r5(round5)]));
        assert!(swapped.errors.is_empty(), "{what}, the other order: {:?}", swapped.errors);
        // (R10: the round's end follows the R5 over the corner fill and the volumes agree. A small round (R3, R2 after R5 or
        // R5 after R2) is cut off flush with the plate top where the R5 begins, as before (its tool does not assemble against
        // the point the R5 meets the wall at): it builds, and the other order holds the few mm3 of R5 fill over the corner
        // more (6.1 mm3 for the R3, 0.009% of the wheel).)
        let gap = volume(&swapped.body) - volume(&b.body);
        if rad >= 10.0 {
            assert!(gap.abs() < 4e-4 * got, "{what}: {} against the other order {}", volume(&b.body), volume(&swapped.body));
        } else {
            assert!(gap > -4e-4 * got && gap < 10.0, "{what}: {} against the other order {}", volume(&b.body), volume(&swapped.body));
        }
        // (nothing outside the rim: the round is thicker than the rim wall is)
        let (lo, hi) = b.body.bbox();
        assert!(hi.x.max(hi.z).max(-lo.x).max(-lo.z) < 55.0 + 1e-6, "{what}: material outside the rim: bbox {lo:?} {hi:?}");
    }
    assert!(volume(&r5_only.body) > 0.0);
}

/// Volume the R5 adds to the wheel after the R10 on the vertical edges: the R5's fill (height `5 - sqrt(25 - (rho - 45)^2)` at
/// radius `rho` between the ball and the rim wall) over the plate top between radius 45 and 50, where the top exists: the plates'
/// quadrants plus the corner fills of the R10 rounds (the strip from the plate's side plane to the round, 14.48 degrees past it),
/// outside the discs of the R10 rounds. Two plates.
fn r5_fill_after_r10() -> f64 {
    let (nr, nt) = (600usize, 4000usize);
    let a = (12.5f64).atan2(48.41229182759271);
    let (th0, th1) = (-std::f64::consts::FRAC_PI_2 - a, a);
    let discs = [((38.72983346207417, 10.0), false), ((-10.0, -38.72983346207417), true)];
    let mut tot = 0.0;
    for i in 0..nr {
        let rho = 45.0 + 5.0 * (i as f64 + 0.5) / nr as f64;
        let h = 5.0 - (25.0 - (rho - 45.0).powi(2)).sqrt();
        let mut inside = 0usize;
        for j in 0..nt {
            let th = th0 + (th1 - th0) * (j as f64 + 0.5) / nt as f64;
            let (x, z) = (rho * th.cos(), rho * th.sin());
            let cut = discs.iter().any(|&((cx, cz), second)| (if second { th < -std::f64::consts::FRAC_PI_2 } else { th > 0.0 }) && (x - cx).hypot(z - cz) < 10.0);
            if !cut {
                inside += 1;
            }
        }
        tot += h * rho * (inside as f64 * (th1 - th0) / nt as f64) * (5.0 / nr as f64);
    }
    2.0 * tot
}

/// Issue 35, the other order: R10 on the eight vertical edges first, then the R5 on the plate-top arcs. It builds: valid, one closed
/// solid, every face meshes, and the volume is the R10's plus the R5's fill over the plate top (the R5's chain runs on past each end
/// of the plate to where the R10 rounds touch the rim wall, and is trimmed there by the R10 round's cylinder). The R10 rounds are
/// exact cylinders (the wall lines of the rim and the hub are built analytically), which the R5's trim continues.
#[test]
fn r10_then_r5_builds_with_the_volume_of_both() {
    let base = base_volume();
    let r10 = build_doc(&doc(&[vertical(true, true, 10.0)]));
    assert!(r10.errors.is_empty(), "{:?}", r10.errors);
    let cyl = r10
        .body
        .face_ids()
        .filter(|&f| r10.body.face_id_str(f).starts_with("F8.B") && matches!(r10.body.face(f).surface, ck_geom::surface::Surface::Cylinder { .. }))
        .count();
    assert_eq!(cyl, 8, "the eight R10 rounds are exact cylinders");
    let b = build_doc(&doc(&[vertical(true, true, 10.0), r5(5.0)]));
    assert!(b.errors.is_empty(), "{:?}", b.errors);
    assert_sound(&b.body, "r10 then r5");
    let want = (volume(&r10.body) - base) + r5_fill_after_r10();
    let got = volume(&b.body) - base;
    assert!((got - want).abs() < 2e-3 * want, "added {got}, the R10 plus the R5's fill give {want}");
    // (the R5 faces: two tori, and nothing of the tool's helper faces left)
    let r5_faces: Vec<String> = b.body.face_ids().map(|f| b.body.face_id_str(f)).filter(|n| n.starts_with("F7")).collect();
    assert_eq!(r5_faces, ["F7.B0", "F7.B1"], "{r5_faces:?}");
    let again = build_doc(&doc(&[vertical(true, true, 10.0), r5(5.0)]));
    assert!(again.errors.is_empty() && volume(&again.body) == volume(&b.body), "not repeatable");
}

/// A smaller R5 after the R10 builds as well (R3 and R5): the part is valid and holds more material than the R10 alone.
#[test]
fn r10_then_a_smaller_r5_builds_valid() {
    let r10 = build_doc(&doc(&[vertical(true, true, 10.0)]));
    for rad in [3.0, 5.0] {
        let b = build_doc(&doc(&[vertical(true, true, 10.0), r5(rad)]));
        assert!(b.errors.is_empty(), "R{rad}: {:?}", b.errors);
        assert_sound(&b.body, &format!("r10 then r{rad}"));
        assert!(volume(&b.body) > volume(&r10.body) + 100.0, "R{rad}: the round added no material");
    }
}

// ---- the R5 runs on to the end of the cutout when the R10 comes after it

/// Is the point inside the ideal wheel above the plate top (y > 5)? The R5's fill (between the plate-top plane, the ball and the
/// rim wall, radius 45 to 50) over the first plate (x > 0, z < 0) and over the corner fill the R10 round adds next to the
/// plate's side plane z = 0 (inside the strip from the plane to the round, outside the round's disc, centre (38.73, 10)).
fn ideal_above_plate(x: f64, y: f64, z: f64) -> bool {
    let rho = x.hypot(z);
    if rho > 50.0 {
        return true; // the rim wall
    }
    if rho < 45.0 || y < 5.0 {
        return false;
    }
    let under_torus = y <= 10.0 - (25.0 - (rho - 45.0).powi(2)).sqrt();
    let footprint = if z <= 0.0 { true } else { x >= 38.72983346207417 && (x - 38.72983346207417).hypot(z - 10.0) >= 10.0 };
    under_torus && footprint
}

/// After the R5 and the R10 the R5 face runs on past the plate's end along the corner the R10 fills, to where the R10 round
/// touches the rim wall (z = 12.5), as one face with the part over the plate, with no wall standing in the plane of the plate's
/// side. Checked against the geometry at the plate end (a grid of points over the fill, compared with the ideal), the faces,
/// and the volume against the R10's sections plus the R5's fill over the plate top and corners (a dense quadrature,
/// `r5_fill_after_r10`). The old end stopped the round flush with the plate top and left the corner fill's R5 out:
/// about 168 mm3 of the wheel's 71478 (0.24%), a sliver 5 mm wide at most along both ends of both plates.
#[test]
fn r5_then_r10_the_r5_runs_to_the_end_of_the_cutout() {
    let base = base_volume();
    let r10 = build_doc(&doc(&[vertical(true, true, 10.0)]));
    let b = build_doc(&doc(&[r5(5.0), vertical(true, true, 10.0)]));
    assert!(b.errors.is_empty(), "{:?}", b.errors);
    assert_sound(&b.body, "r5 then r10");
    // the faces: one torus face per R5 arc, reaching 12.5 past the plate's side plane; no planar wall left over the plate top
    let body = &b.body;
    let tori: Vec<_> = body.face_ids().filter(|&f| matches!(body.face(f).surface, ck_geom::surface::Surface::Torus { .. })).collect();
    assert_eq!(tori.len(), 2, "one torus face per R5 arc: {:?}", tori.iter().map(|&f| body.face_id_str(f)).collect::<Vec<_>>());
    for &f in &tori {
        let (lo, hi) = body.bbox_of_faces(&[f]);
        let name = body.face_id_str(f);
        // (first arc: x 0..50, z -50..0 runs on to x -12.5 and z 12.5; the second the mirror image)
        assert!((hi.z - 12.5).abs() < 0.05 && (lo.x + 12.5).abs() < 0.05 || (lo.z + 12.5).abs() < 0.05 && (hi.x - 12.5).abs() < 0.05, "{name}: the R5 face ends short: bbox {lo:?} {hi:?}");
    }
    for f in body.face_ids() {
        let (lo, hi) = body.bbox_of_faces(&[f]);
        let planar = matches!(body.face(f).surface, ck_geom::surface::Surface::Plane { .. });
        assert!(!(planar && lo.y > 5.0 - 1e-6 && hi.y < 10.0 + 1e-6 && hi.y - lo.y > 1e-3), "{}: a wall standing over the plate top (bbox {lo:?} {hi:?})", body.face_id_str(f));
    }
    // the geometry at the plate end: points over the corner fill and the plate, y above the plate top
    let cont = ck_ops::contain::Containment::new(body, 1e-7);
    let (mut wrong, mut total, mut ideal_cells) = (0usize, 0usize, 0usize);
    let h = 0.4;
    let (mut x, mut z);
    let mut i = 0;
    while 44.0 + h * i as f64 <= 50.0 {
        x = 44.0 + h * (i as f64 + 0.5);
        let mut j = 0;
        while -4.0 + h * (j as f64) <= 14.0 {
            z = -4.0 + h * (j as f64 + 0.5);
            let mut k = 0;
            while 5.0 + h * (k as f64) <= 10.0 {
                let y = 5.0 + h * (k as f64 + 0.5);
                // (cells whose ideal state is within a cell of a boundary are skipped: the grid cannot tell them from rounding)
                let near = [(-h, 0.0, 0.0), (h, 0.0, 0.0), (0.0, -h, 0.0), (0.0, h, 0.0), (0.0, 0.0, -h), (0.0, 0.0, h)].iter().any(|d| ideal_above_plate(x + d.0, y + d.1, z + d.2) != ideal_above_plate(x, y, z));
                if !near {
                    let ideal = ideal_above_plate(x, y, z);
                    let got = matches!(cont.classify_point(ck_geom::Vec3::new(x, y, z), 1e-7), ck_ops::contain::Loc::In);
                    total += 1;
                    ideal_cells += ideal as usize;
                    if ideal != got {
                        wrong += 1;
                    }
                }
                k += 1;
            }
            j += 1;
        }
        i += 1;
    }
    assert!(ideal_cells > 200, "the probe grid holds {ideal_cells} material cells");
    assert!(wrong <= 2, "{wrong} of {total} probe points over the plate end are wrong ({ideal_cells} are material)");
    // volume: the R10's round on the plain wheel plus the R5's fill, quadrature
    let want = (volume(&r10.body) - base) + r5_fill_after_r10();
    let got = volume(&b.body) - base;
    assert!((got - want).abs() < 4e-4 * want, "added {got}, the R10 plus the R5's fill give {want}");
    // and the order of the two rounds does not matter
    let other = build_doc(&doc(&[vertical(true, true, 10.0), r5(5.0)]));
    assert!(other.errors.is_empty(), "{:?}", other.errors);
    assert!((volume(&b.body) - volume(&other.body)).abs() < 4e-4 * got, "R5 then R10 {} against R10 then R5 {}", volume(&b.body), volume(&other.body));
}
