//! Fillets of the junction of an extrude on a subdivision-surface plate (many B-spline patches meeting at seams).
//!
//! - Where the cylinder's seam crosses the junction curve of a plate patch, that junction is two edges between the same two
//!   faces and the seam edge ends at the split vertex too. A pick of one piece must take the other with it (a chain of picks
//!   that stops at the split vertex has an open end there, which the concave round refuses as "not on a planar face").
//! - A built round must be a valid solid that adds a plausible volume (a quarter of a square corner's fillet area to about
//!   its full area, times the loop length and r^2); it is otherwise refused, never returned.
use ck_geom::Vec3;
use ck_model::features::{blends::whole_split_edges, Brep};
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

fn regen_src(src: &str, upto: Option<&str>) -> (Exec, Vec<String>) {
    let mut part = Part::parse(src).unwrap();
    if let Some(id) = upto {
        part.features.retain(|f| f.id != id);
    }
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs = r.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect();
    (ex, errs)
}

#[test]
fn a_pick_of_a_seam_split_junction_piece_takes_the_other_piece() {
    let (ex, errs) = regen_src(include_str!("fixtures/subd_boss_circle_patch_base.ckpart"), None);
    assert!(errs.is_empty(), "{errs:?}");
    let body = ex.0.body.as_ref().expect("body");
    // every junction edge of the boss with the plate, picked alone: the ones that are one piece of a split edge take the rest
    let mut completed = 0;
    for e in body.edge_ids() {
        let fs = body.edge_faces(e);
        if fs.len() != 2 {
            continue;
        }
        let (a, b) = (body.face_id_str(fs[0]), body.face_id_str(fs[1]));
        let (cyl, plate) = if a.starts_with("F10.S") && b.starts_with("F6.") { (a, b) } else if b.starts_with("F10.S") && a.starts_with("F6.") { (b, a) } else { continue };
        let ed = body.edge(e);
        let mid = ed.curve.eval(0.5 * (ed.t0 + ed.t1));
        if let Some(out) = whole_split_edges(body, &[(cyl.clone(), plate.clone(), mid)]) {
            assert!(out.len() >= 2, "{out:?}");
            assert!(out.iter().all(|(x, y, _)| { let mut p = [x.as_str(), y.as_str()]; p.sort(); let mut q = [cyl.as_str(), plate.as_str()]; q.sort(); p == q }), "same two faces: {out:?}");
            completed += 1;
        }
    }
    assert!(completed >= 2, "the seam splits the junction of one patch in two: {completed} picks completed");
}

fn edge_len(ex: &Exec, faces: (&str, &str)) -> f64 {
    // length of the junction loop: edges between the boss wall and the plate's top patches
    let b = ex.0.body.as_ref().unwrap();
    b.edge_ids()
        .filter(|&e| {
            let fs = b.edge_faces(e);
            fs.len() == 2 && { let n: Vec<String> = fs.iter().map(|&f| b.face_id_str(f)).collect(); n.iter().any(|x| x.starts_with(faces.0)) && n.iter().any(|x| x.starts_with(faces.1)) }
        })
        .map(|e| b.edge_length(e))
        .sum()
}

/// Builds the part with its F12 round, or without (`None` volume change) and says what the round did.
fn round_of(src: &str, r: f64) -> (Vec<String>, f64, usize, f64) {
    let (base, e0) = regen_src(src, Some("F12"));
    assert!(e0.is_empty(), "{e0:?}");
    let v0 = ck_topo::mass::mass_props(base.0.body.as_ref().unwrap()).volume;
    // the plate's top junction loop is the one at the larger z
    let l = edge_len(&base, ("F10.S", "F6.")) / 2.0;
    let (ex, errs) = regen_src(src, None);
    let b = ex.0.body.as_ref().unwrap();
    let v1 = ck_topo::mass::mass_props(b).volume;
    let issues = ck_check::validate(b, 1e-6).len();
    let _ = r;
    (errs, v1 - v0, issues, l)
}

#[test]
fn a_boss_on_a_subd_plate_rounds_to_a_valid_solid_or_is_refused() {
    // (circular boss on a patch join, circular boss on a valence-5 vertex, slot on a patch join)
    for (name, src) in [
        ("circle on a patch join", include_str!("fixtures/subd_boss_circle_join.ckpart")),
        ("circle on a valence-5 vertex", include_str!("fixtures/subd_boss_circle_star5.ckpart")),
        ("slot on a patch join", include_str!("fixtures/subd_boss_slot_join.ckpart")),
    ] {
        let (errs, dv, issues, l) = round_of(src, 0.6);
        assert!(errs.is_empty(), "{name}: {errs:?}");
        assert_eq!(issues, 0, "{name}: the result must validate");
        // fillet area of a corner of 90 degrees is 0.215 r^2 per unit length; the plate here is within about 25 degrees of flat
        let k = dv / (l * 0.6 * 0.6);
        assert!((0.1..0.3).contains(&k), "{name}: volume change {dv:.4} over a loop of {l:.1} (coefficient {k:.3} of L r^2, a 90 degree corner gives 0.215)");
    }
    let _ = Vec3::X;
}

/// Every face the round leaves besides its blend (the backing strips of its tool, `F12.TA*`) must lie on or inside the part the
/// round was made on: a strip that comes out of the far side of a thin wall, or hangs in a narrow groove of the part under it,
/// stays as material at a junction nobody picked, and the result is closed and validates all the same. Judged on the
/// TESSELLATION of the result (the centre and edge midpoints of every triangle of a `TA*` face against the part before the
/// round), which has no notion of how long a face is: a sliver of a face has its own triangles.
fn backing_outside_with(src: &str) -> ((Vec<String>, f64, usize), usize) {
    let (base, e0) = regen_src(src, Some("F12"));
    assert!(e0.is_empty(), "{e0:?}");
    let b0 = base.0.body.as_ref().unwrap();
    let v0 = ck_topo::mass::mass_props(b0).volume;
    let (ex, errs) = regen_src(src, None);
    let b1 = ex.0.body.as_ref().unwrap();
    let v1 = ck_topo::mass::mass_props(b1).volume;
    let names: Vec<String> = b1.face_ids().map(|f| b1.face_id_str(f)).collect();
    let tess = ck_tess::mesh::tessellate(b1);
    let (pos, tri) = (&tess.mesh.positions, &tess.mesh.tri_face);
    let mut outside = 0;
    let mut blend_tris = 0;
    for (t, &fi) in tri.iter().enumerate() {
        if names.get(fi as usize).is_some_and(|n| n.starts_with("F12.B")) {
            blend_tris += 1;
        }
        if !names.get(fi as usize).is_some_and(|n| n.starts_with("F12.TA")) {
            continue;
        }
        let v = |k: usize| Vec3::new(pos[9 * t + 3 * k] as f64, pos[9 * t + 3 * k + 1] as f64, pos[9 * t + 3 * k + 2] as f64);
        let (a, b, c) = (v(0), v(1), v(2));
        for p in [(a + b + c) * (1.0 / 3.0), (a + b) * 0.5, (b + c) * 0.5, (c + a) * 0.5] {
            if ck_topo::region::classify_near(b0, p, 2e-2) == ck_topo::region::Containment::Outside {
                outside += 1;
            }
        }
    }
    ((errs, v1 - v0, outside), blend_tris)
}

#[test]
fn the_backing_of_the_round_stays_inside_a_thin_or_steep_plate() {
    // (a wall of 0.05 under a round of 1.5, and a cage four times as steep under a round of 1.5; the volume the round adds,
    // from an independent rolling-ball integral over the plate's own mesh, is 16.341 and 11.220: within 0.3 %)
    for (name, src, want) in [
        ("thin wall", include_str!("fixtures/subd_boss_thin_wall.ckpart"), 16.341),
        ("steep cage", include_str!("fixtures/subd_boss_steep_cage.ckpart"), 11.220),
    ] {
        let ((errs, dv, outside), blend_tris) = backing_outside_with(src);
        // refused is allowed (a wall too thin for the round); built means exactly the round and nothing below the plate
        if !errs.is_empty() {
            continue;
        }
        assert!(blend_tris > 0, "{name}: the blend's triangles are found by name (the tessellation lines up with the wire faces)");
        assert_eq!(outside, 0, "{name}: {outside} points of the round's backing strips lie outside the plate");
        assert!((dv - want).abs() < 0.003 * want, "{name}: the round adds {dv:.3}, the independent value is {want}");
    }
}

#[test]
fn a_backing_strip_hanging_in_a_narrow_groove_under_the_plate_is_refused() {
    // A groove 0.3 wide cut in the underside before the boss: the round's backing leaves the plate there as a sliver that no
    // grid over the whole strip, which runs round the loop, lands in. (The same round without the groove adds 16.347, and a
    // groove cannot make a round add more; the second part has the groove under the boss's centre, and was built before this
    // work too.) Refused, or built without the sliver: never a body with material hanging in the groove.
    for (name, src) in [
        ("groove off the boss axis", include_str!("fixtures/subd_boss_groove_off_centre.ckpart")),
        ("groove under the boss axis", include_str!("fixtures/subd_boss_groove_centred.ckpart")),
    ] {
        let ((errs, dv, outside), blend_tris) = backing_outside_with(src);
        if !errs.is_empty() {
            continue;
        }
        assert!(blend_tris > 0, "{name}: the blend's triangles are found by name");
        assert_eq!(outside, 0, "{name}: {outside} points of the round's backing strips lie outside the plate");
        assert!(dv < 16.36, "{name}: the round adds {dv:.3}, more than the same round without the groove (16.347)");
    }
}

/// A round of a junction on a plate thinner than the round's radius is the rolling-ball surface or is refused, never a body
/// of another shape: the volumes below are the integrals of the section area over the loop (independent of the build).
#[test]
fn rounds_on_a_thin_subd_plate_have_the_volume_of_the_rolling_ball_or_are_refused() {
    // (slot added to the plate, r 1.5: +18.328; circle cut of radius 6.3, r 2: -26.568)
    for (name, src, want) in [
        ("slot add r 1.5", include_str!("fixtures/subd_slot_add_r1_5.ckpart"), 18.328),
        ("circle cut r 2", include_str!("fixtures/subd_circle_cut_r2.ckpart"), -26.568),
    ] {
        let (errs, dv, issues, _) = round_of(src, 0.0);
        if errs.is_empty() {
            assert_eq!(issues, 0, "{name}: {issues} validation issues");
            assert!(((dv - want) / want).abs() < 0.01, "{name}: volume change {dv:.4}, the rolling ball gives {want}");
        }
    }
}

/// One picked edge of the cut's loop is a chain that is short against two radii: its stations all lie near its ends, which is
/// no reason to build it on the faces it runs along (the round it gave there was up to 0.2 off the rolling ball, with crossing
/// triangles and open edges). Refused, as it is when the wide build is made.
#[test]
fn one_edge_of_a_cut_on_a_thin_subd_plate_is_refused_not_built_wrong() {
    for (name, src) in [
        ("open cut r 2", include_str!("fixtures/subd_open_cut_r2.ckpart")),
        ("open cut r 3", include_str!("fixtures/subd_open_cut_r3.ckpart")),
    ] {
        let (errs, _dv, _issues, _) = round_of(src, 0.0);
        assert!(!errs.is_empty(), "{name}: the round was built");
    }
}
