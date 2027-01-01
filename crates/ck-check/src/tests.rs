use super::*;
use ck_geom::{Frame, Vec2, Vec3};
use ck_topo::body::FaceId;
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};

fn box_body() -> Body {
    let fr = Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::new(0.0, 0.0, -1.0), z: Vec3::Y };
    let p = [Vec2::new(0.0, 0.0), Vec2::new(40.0, 0.0), Vec2::new(40.0, 20.0), Vec2::new(0.0, 20.0)];
    let tags = ["e1", "e2", "e3", "e4"];
    let lp = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(tags[i], p[i], p[(i + 1) % 4])).collect());
    let prof = Profile::new(fr, vec![ProfileRegion { outer: lp, holes: vec![] }]);
    extrude("F2", &prof, ExtrudeOpts::blind(10.0)).unwrap()
}

fn codes(b: &Body) -> Vec<&'static str> {
    let mut c: Vec<_> = validate(b, 1e-7).iter().map(|i| i.code).collect();
    c.sort();
    c.dedup();
    c
}

#[test]
fn good_box() {
    assert!(validate(&box_body(), 1e-7).is_empty());
}

#[test]
fn open_shell() {
    let mut b = box_body();
    ck_topo::edit::delete_face(&mut b, FaceId(0));
    assert!(codes(&b).contains(&"SHELL_OPEN"));
}

#[test]
fn flipped_face() {
    let mut b = box_body();
    ck_topo::orient::flip_face(&mut b, FaceId(2));
    assert!(codes(&b).contains(&"SHELL_ORIENTATION"));
}

/// Patch faces may live in their own single-face shell (fill / knit): the
/// Euler count is per edge-connected component, so a closed box split over
/// two shells is still valid.
#[test]
fn box_split_over_two_shells_is_valid() {
    let mut b = box_body();
    let lump = b.lump_ids().next().unwrap();
    let ns = b.add_shell(lump);
    let f = FaceId(0);
    let old = b.face(f).shell;
    b.shells[old.idx()].faces.retain(|&x| x != f);
    b.shells[ns.idx()].faces.push(f);
    b.faces[f.idx()].shell = ns;
    assert!(validate(&b, 1e-7).is_empty(), "{:?}", validate(&b, 1e-7));
}

#[test]
fn inside_out() {
    let mut b = box_body();
    let fs: Vec<_> = b.face_ids().collect();
    for f in fs {
        ck_topo::orient::flip_face(&mut b, f);
    }
    assert_eq!(codes(&b), vec!["VOLUME_NONPOSITIVE"]);
}

/// A shell whose faces cannot reach each other is still reported: the sweep
/// builder splits components into their own shells (a ring revolve gives an
/// outer and a void shell), but faces joined into one shell from elsewhere
/// (damage, import) keep their `SHELL_DISCONNECTED`.
#[test]
fn unreachable_faces_in_a_shell() {
    let mut b = box_body();
    let lump = b.lump_ids().next().unwrap();
    let ns = b.add_shell(lump);
    // the two caps: edge-disconnected from each other, connected only via the sides
    for f in [FaceId(0), FaceId(1)] {
        let old = b.face(f).shell;
        b.shells[old.idx()].faces.retain(|&x| x != f);
        b.shells[ns.idx()].faces.push(f);
        b.faces[f.idx()].shell = ns;
    }
    assert!(codes(&b).contains(&"SHELL_DISCONNECTED"), "{:?}", codes(&b));
}

fn xz_frame() -> Frame {
    Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::new(0.0, 0.0, -1.0), z: Vec3::Y }
}

fn ring(r_out: f64, c_in: Vec2, r_in: f64) -> Body {
    let outer = ProfileLoop::new(vec![ProfileSeg::circle("o", Vec2::new(0.0, 0.0), r_out)]);
    let hole = ProfileLoop::new(vec![ProfileSeg::circle("h", c_in, r_in)]);
    let prof = Profile::new(xz_frame(), vec![ProfileRegion { outer, holes: vec![hole] }]);
    extrude("F2", &prof, ExtrudeOpts::blind(5.0)).unwrap()
}

#[test]
fn thin_annulus_is_valid() {
    // 0.09 wide ring on a radius-23 circle (BenchCAD nozzle)
    assert_eq!(codes(&ring(22.99, Vec2::new(0.0, 0.0), 22.9)), Vec::<&str>::new());
}

#[test]
fn concentric_circles_are_valid() {
    assert_eq!(codes(&ring(10.0, Vec2::new(0.0, 0.0), 4.0)), Vec::<&str>::new());
}

#[test]
fn near_tangent_offset_hole_is_valid() {
    assert_eq!(codes(&ring(10.0, Vec2::new(0.05, 0.0), 9.9)), Vec::<&str>::new());
}

#[test]
fn hole_crossing_outer_loop_is_flagged() {
    let b = ring(10.0, Vec2::new(8.0, 0.0), 5.0);
    assert!(validate(&b, 1e-7).iter().any(|i| i.code == "LOOP_CROSS"), "{:?}", codes(&b));
}

/// The hole's outline goes through the plate's side at its own samples (every 22.5 degrees is one): found all the same, and
/// next to it; a hole that only reaches the side, or stops short of it, is no crossing.
#[test]
fn hole_crossing_the_side_on_a_sample_is_flagged() {
    let plate = |r: f64, cx: f64| {
        let p = [Vec2::new(-10.0, -10.0), Vec2::new(10.0, -10.0), Vec2::new(10.0, 10.0), Vec2::new(-10.0, 10.0)];
        let tags = ["e1", "e2", "e3", "e4"];
        let outer = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(tags[i], p[i], p[(i + 1) % 4])).collect());
        let hole = ProfileLoop::new(vec![ProfileSeg::circle("h", Vec2::new(cx, 0.0), r)]);
        extrude("F1", &Profile::new(xz_frame(), vec![ProfileRegion { outer, holes: vec![hole] }]), ExtrudeOpts::blind(3.0))
    };
    let r = 5.0;
    for k in 1..8 {
        let on_sample = 10.0 - r * (k as f64 * std::f64::consts::PI / 16.0).cos();
        for off in [0.0, 3e-5, 1e-3, 0.02] {
            if let Ok(b) = plate(r, on_sample + off) {
                assert!(validate(&b, 1e-7).iter().any(|i| i.code == "LOOP_CROSS"), "k {k} off {off}: {:?}", codes(&b));
            }
        }
    }
    for gap in [0.0, 1e-4, 0.1] {
        let b = plate(r, 10.0 - r - gap).unwrap();
        assert!(!validate(&b, 1e-7).iter().any(|i| i.code == "LOOP_CROSS"), "gap {gap}: {:?}", codes(&b));
    }
}

#[test]
fn bow_tie_polygon_is_flagged() {
    let p = [Vec2::new(0.0, 0.0), Vec2::new(10.0, 10.0), Vec2::new(10.0, 0.0), Vec2::new(0.0, 10.0)];
    let tags = ["e1", "e2", "e3", "e4"];
    let lp = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(tags[i], p[i], p[(i + 1) % 4])).collect());
    let prof = Profile::new(xz_frame(), vec![ProfileRegion { outer: lp, holes: vec![] }]);
    if let Ok(b) = extrude("F2", &prof, ExtrudeOpts::blind(5.0)) {
        assert!(validate(&b, 1e-7).iter().any(|i| i.code == "LOOP_SELF_INTERSECT"), "{:?}", codes(&b));
    }
}

/// Two disjoint solids in one body (a multi-solid result) are each judged on
/// their own: valid, and breaking one names its lump.
#[test]
fn two_disjoint_solids_are_valid_per_lump() {
    let mut a = box_body();
    let mut c = box_body();
    c.transform(&ck_core::xform::Xform::translation(Vec3::new(100.0, 0.0, 0.0)));
    a.append(&c);
    assert_eq!(a.num_lumps(), 2);
    assert!(validate(&a, 1e-7).is_empty(), "{:?}", validate(&a, 1e-7));
    // flip the second solid inside out: only lump#1 is reported
    let second: Vec<FaceId> = a.face_ids().filter(|&f| a.lump_index(a.face_lump(f)) == 1).collect();
    for f in second {
        ck_topo::orient::flip_face(&mut a, f);
    }
    let v = validate(&a, 1e-7);
    assert!(v.iter().any(|i| i.code == "VOLUME_NONPOSITIVE" && i.entity == "lump#1"), "{v:?}");
    assert!(!v.iter().any(|i| i.entity == "lump#0"), "{v:?}");
}

/// A thin tube (outer radius 0.1, wall 2e-5, 0.15 long) 2.3e5 from the origin is valid, and turned inside out it is
/// reported; an ordinary part next to the origin keeps the quick sum. (Built by booleans, such far bodies had quick
/// shares from the origin that summed to -0.2 for +4.7e-3, or -4.5e-5 for +3.4e-8: `ck-model` `far_sign`.)
#[test]
fn far_thin_solids_have_the_sign_of_their_volume() {
    let far = Vec3::new(100000.0, -200000.0, 50000.0);
    let fr = Frame { o: far, x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
    let tube = {
        let outer = ProfileLoop::new(vec![ProfileSeg::circle("o", Vec2::new(0.0, 0.0), 0.1)]);
        let hole = ProfileLoop::new(vec![ProfileSeg::circle("h", Vec2::new(0.0, 0.0), 0.09998)]);
        extrude("F2", &Profile::new(fr, vec![ProfileRegion { outer, holes: vec![hole] }]).normalized(), ExtrudeOpts::blind(0.15)).unwrap()
    };
    let pi = std::f64::consts::PI;
    let want = pi * (0.01 - 0.09998f64 * 0.09998) * 0.15;
    let v = ck_topo::mass::mass_props(&tube).volume;
    assert!(((v - want) / want).abs() < 1e-6, "tube volume {v}, want {want}");
    let faces: Vec<FaceId> = tube.face_ids().collect();
    assert!(validate(&tube, 1e-6).is_empty(), "{:?}", validate(&tube, 1e-6));
    let s = ck_topo::mass::signed_volume_sign(&tube, &faces);
    assert!(((s - want) / want).abs() < 1e-6, "sign volume {s}, want {want}");
    // injected: the same tube inside out is still reported
    let mut bad = tube.clone();
    for f in faces.clone() {
        ck_topo::orient::flip_face(&mut bad, f);
    }
    assert_eq!(codes(&bad), vec!["VOLUME_NONPOSITIVE"]);
    // an ordinary box next to the origin: the quick sum, as before
    let b = box_body();
    let bf: Vec<FaceId> = b.face_ids().collect();
    assert_eq!(ck_topo::mass::signed_volume_sign(&b, &bf), ck_topo::mass::signed_volume_quick(&b, &bf));
}

/// Two outer shells in one lump are two solids: flagged.
#[test]
fn two_outer_shells_in_one_lump_are_flagged() {
    let mut a = box_body();
    let mut c = box_body();
    c.transform(&ck_core::xform::Xform::translation(Vec3::new(100.0, 0.0, 0.0)));
    a.append(&c);
    // move the second lump's shell into the first lump
    let (l0, l1): (Vec<_>, Vec<_>) = a.lump_ids().partition(|&l| a.lump_index(l) == 0);
    let (l0, l1) = (l0[0], l1[0]);
    let shells = a.lumps[l1.idx()].shells.clone();
    for s in &shells {
        a.shells[s.idx()].lump = l0;
    }
    a.lumps[l0.idx()].shells.extend(shells);
    a.lumps[l1.idx()].shells.clear();
    a.lumps[l1.idx()].alive = false;
    assert!(validate(&a, 1e-7).iter().any(|i| i.code == "SOLID_MULTIPLE_OUTERS"), "{:?}", validate(&a, 1e-7));
}

thread_local! { static NOW: std::cell::Cell<f64> = const { std::cell::Cell::new(0.0) }; }
/// A clock that advances 10 ms per reading, so a budget runs out after a known number of reads.
fn ticking() -> f64 {
    NOW.with(|t| {
        let v = t.get() + 10.0;
        t.set(v);
        v
    })
}

#[test]
fn unlimited_run_is_the_plain_validate() {
    let b = box_body();
    let ctl = Ctl::unlimited();
    assert_eq!(validate_ctl(&b, 1e-7, DEFAULT_TOL_CAP, false, &ctl), validate(&b, 1e-7));
    assert!(!ctl.exceeded() && ctl.not_run().is_empty() && ctl.partial().is_empty());
    let names: Vec<_> = ctl.stats().iter().map(|s| s.0).collect();
    assert_eq!(names, ["shell", "loops", "edges", "solids"]);
}

#[test]
fn tiny_budget_stops_the_remaining_checks_and_names_them() {
    ck_core::budget::set_clock(ticking);
    NOW.with(|t| t.set(0.0));
    let b = box_body();
    let ctl = Ctl::new(Some(15.0)); // reads: start 10; shell stage's expired() 20 > 15 + start... see below
    let _ = validate_ctl(&b, 1e-7, DEFAULT_TOL_CAP, false, &ctl);
    assert!(ctl.exceeded());
    let not_run = ctl.not_run();
    assert!(not_run.contains(&"solids"), "{not_run:?}");
    assert!(ctl.stats().len() + not_run.len() >= 4);
}

/// A clock that jumps 1000 ms per reading (a very slow machine).
fn jumping() -> f64 {
    NOW.with(|t| {
        let v = t.get() + 1000.0;
        t.set(v);
        v
    })
}

/// A work limit ignores the clock: a work limit that fits the box checks it in full on a clock of 10 or 1000 ms per
/// reading, and a tiny one stops the same checks on both.
#[test]
fn a_work_limit_does_not_read_the_clock() {
    let b = box_body();
    let run = |units: u64, clock: fn() -> f64| {
        ck_core::budget::set_clock(clock);
        NOW.with(|t| t.set(0.0));
        let ctl = Ctl::work_limited(units);
        let issues = validate_tier(&b, 1e-7, true, &ctl);
        (issues, ctl.exceeded(), ctl.not_run(), ctl.partial())
    };
    let full = run(10_000, jumping);
    assert!(full.0.is_empty() && !full.1 && full.2.is_empty() && full.3.is_empty(), "{full:?}");
    assert_eq!(full, run(10_000, ticking));
    let cut = run(3, jumping);
    assert!(cut.1, "{cut:?}");
    assert_eq!(cut, run(3, ticking));
}

#[test]
fn quick_leaves_out_crossings_and_solids() {
    let mut b = box_body();
    ck_topo::orient::flip_face(&mut b, FaceId(2));
    let ctl = Ctl::unlimited();
    let q = validate_ctl(&b, 1e-7, DEFAULT_TOL_CAP, true, &ctl);
    assert!(q.iter().any(|i| i.code == "SHELL_ORIENTATION"));
    assert_eq!(ctl.not_run(), ["loopCrossings", "solids"]);
}

/// A flat patch whose net doubles back on itself is folded: its normal flips outright (up, then down) where the
/// surface turns round.
#[test]
fn fold_detector_finds_a_flat_patch_doubled_back() {
    use ck_geom::nurbs::bsurf::BSplineSurface;
    use ck_geom::surface::Surface;
    let kn = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    let patch = |cols: [f64; 4]| {
        let mut ctrl = vec![];
        for a in 0..4 {
            for c in 0..4 {
                ctrl.push(Vec3::new(cols[a] * 10.0, c as f64 * 10.0, 0.0));
            }
        }
        Surface::BSpline(Box::new(BSplineSurface::new(3, 3, kn.clone(), kn.clone(), 4, 4, ctrl, None).unwrap()))
    };
    assert_eq!(fold::surface_fold(&patch([0.0, 1.0, 2.0, 3.0]), (0.0, 1.0), (0.0, 1.0)), None);
    assert!(fold::surface_fold(&patch([0.0, 3.0, -1.0, 3.0]), (0.0, 1.0), (0.0, 1.0)).is_some());
}

/// A barrel as a rational B-spline: u up the axis (0 to 1), v once round (0 to 2 pi, closed, no periodic flag, no seam edge).
fn closed_barrel() -> ck_geom::nurbs::bsurf::BSplineSurface {
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let ring: [(f64, f64, f64); 9] = [(1.0, 0.0, 1.0), (1.0, 1.0, s), (0.0, 1.0, 1.0), (-1.0, 1.0, s), (-1.0, 0.0, 1.0), (-1.0, -1.0, s), (0.0, -1.0, 1.0), (1.0, -1.0, s), (1.0, 0.0, 1.0)];
    let (mut ctrl, mut ws) = (vec![], vec![]);
    for (z, r) in [(0.0, 1.0), (0.5, 1.3), (1.0, 1.0)] {
        for &(x, y, w) in &ring {
            ctrl.push(Vec3::new(r * x, r * y, z));
            ws.push(w);
        }
    }
    let kv: Vec<f64> = [0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0].iter().map(|k| k * std::f64::consts::TAU).collect();
    ck_geom::nurbs::bsurf::BSplineSurface::new(2, 2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], kv, 3, 9, ctrl, Some(ws)).unwrap()
}

/// One face of the barrel with `rims` loops that each go once round it (a closed edge on the isoline u = const, its pcurve a line in v).
fn barrel_face(rims: &[f64]) -> (Body, FaceId) {
    use ck_geom::curve::Curve;
    use ck_geom::curve2::Curve2;
    use ck_geom::surface::Surface;
    use ck_topo::body::FaceName;
    let bs = closed_barrel();
    let surface = Surface::BSpline(Box::new(bs.clone()));
    let mut b = Body::new();
    let lump = b.add_lump();
    let shell = b.add_shell(lump);
    let f = b.add_face(shell, surface, true, FaceName::other("test", "barrel"));
    for (k, &u) in rims.iter().enumerate() {
        let v = b.add_vertex(bs.eval(u, 0.0));
        let e = b.add_edge(Curve::BSpline(bs.iso_u(u)), 0.0, std::f64::consts::TAU, v, v);
        let lp = b.add_loop(f);
        b.add_coedge(lp, e, k % 2 == 1, Some(Curve2::Line { o: ck_geom::Vec2::new(u, 0.0), d: ck_geom::Vec2::new(0.0, 1.0) }));
    }
    (b, f)
}

#[test]
fn a_face_with_one_loop_round_a_closed_spline_has_no_defined_region() {
    let (b, f) = barrel_face(&[0.5]);
    assert!(ck_topo::mass::undefined_wrapping_region(&b, f));
    let issues = validate(&b, 1e-7);
    let i = issues.iter().find(|i| i.code == "FACE_REGION_UNDEFINED").expect("FACE_REGION_UNDEFINED");
    assert_eq!(i.entity, b.face_id_str(f));
    assert!(i.detail.contains("closes on itself"), "{}", i.detail);
}

#[test]
fn a_band_between_two_loops_round_a_closed_spline_keeps_its_region_and_integral() {
    let (b, f) = barrel_face(&[0.3, 0.7]);
    assert!(!ck_topo::mass::undefined_wrapping_region(&b, f));
    assert!(!validate(&b, 1e-7).iter().any(|i| i.code == "FACE_REGION_UNDEFINED"));
    // the ordinary boundary integral is untouched: the band's area is the quadrature of the surface between the rims
    let bs = closed_barrel();
    let (n, mut want) = (400, 0.0);
    for i in 0..n {
        for j in 0..n {
            let (u, v) = (0.3 + 0.4 * (i as f64 + 0.5) / n as f64, std::f64::consts::TAU * (j as f64 + 0.5) / n as f64);
            let d = bs.derivs(u, v, 1);
            want += d[1][0].cross(d[0][1]).len() * 0.4 * std::f64::consts::TAU / (n * n) as f64;
        }
    }
    let got = ck_topo::mass::face_integral::<1>(&b, f, 1, &|_, n| [n.len()])[0].abs();
    assert!((got / want - 1.0).abs() < 1e-3, "band area {got}, quadrature {want}");
}

/// An edge 5e-5 off one of its faces is invalid at the default edge tolerance and valid when the edge carries a tolerance
/// of 1e-4 (the edge tolerance, not the model tolerance, is what widens the acceptance, and only for that edge).
#[test]
fn edge_tolerance_widens_acceptance_for_that_edge_only() {
    let mut b = box_body();
    let e = b.edge_ids().next().unwrap();
    let c = b.edge_coedges(e)[0];
    let n = match &b.face(b.coedge_face(c)).surface {
        ck_geom::surface::Surface::Plane { frame } => frame.z,
        s => panic!("box face is a {}", s.kind()),
    };
    let off = n * 5e-5;
    match &mut b.edges[e.idx()].curve {
        ck_geom::curve::Curve::Line { o, .. } => *o = *o + off,
        c => panic!("box edge is a {}", c.kind()),
    }
    assert!(codes(&b).contains(&"EDGE_OFF_SURFACE"), "{:?}", codes(&b));
    b.edges[e.idx()].tol = 1e-4;
    assert!(validate(&b, 1e-7).is_empty(), "{:?}", validate(&b, 1e-7));
    // another edge with the same offset and no tolerance stays invalid
    let mut b2 = b.clone();
    b2.edges[e.idx()].tol = 0.0;
    assert!(codes(&b2).contains(&"EDGE_OFF_SURFACE"));
}

/// A half cylinder (a D extruded 5): closed, its faces' vector areas sum to rounding, there and 2.3e5 from the origin. Its
/// curved face's vector area is 2 r h, so a radius grown by `d` (the edges left where they were) opens the sum by 10 d and
/// leaves the volume undefined by 10 d L / 3 V across the body: grown to half the bound it passes, to twice it the
/// `validate` request reports `VECTOR_AREA_OPEN` (the plain checks do not measure it), and the same 2.3e5 from the origin.
#[test]
fn closure_of_a_half_cylinder() {
    let outer = ProfileLoop::new(vec![
        ProfileSeg::arc("a", Vec2::new(0.0, 0.0), Vec2::new(10.0, 0.0), Vec2::new(-10.0, 0.0)),
        ProfileSeg::line("l", Vec2::new(-10.0, 0.0), Vec2::new(10.0, 0.0)),
    ]);
    let b = extrude("F2", &Profile::new(xz_frame(), vec![ProfileRegion { outer, holes: vec![] }]), ExtrudeOpts::blind(5.0)).unwrap();
    let faces: Vec<FaceId> = b.face_ids().collect();
    let c = closure::closure(&b, &faces).unwrap();
    assert!(c.open <= 1e-12 * c.area && c.volume_shift() < 1e-12 && !c.fails(), "{c:?}");
    assert!((c.volume - 0.5 * std::f64::consts::PI * 100.0 * 5.0).abs() < 1e-9, "{c:?}");
    assert!(validate_strict(&b, 1e-7).is_empty(), "{:?}", validate_strict(&b, 1e-7));
    let mut far = b.clone();
    far.transform(&ck_core::xform::Xform::translation(Vec3::new(1e5, -2e5, 5e4)));
    let cf = closure::closure(&far, &faces).unwrap();
    assert!(!cf.fails(), "{cf:?}");
    let curved = faces.iter().copied().find(|&f| matches!(b.face(f).surface, ck_geom::surface::Surface::Cylinder { .. })).unwrap();
    let grown = |grow: f64| {
        let mut x = b.clone();
        if let ck_geom::surface::Surface::Cylinder { r, .. } = &mut x.faces[curved.idx()].surface {
            *r += grow;
        }
        for l in x.face(curved).loops.clone() {
            for c in x.lp(l).coedges.clone() {
                x.coedges[c.idx()].pcurve = None;
            }
        }
        x
    };
    // the radius that moves the volume by the bound: 10 d L / (3 V) = CLOSURE_VOL
    let d = closure::CLOSURE_VOL * 3.0 * c.volume / (10.0 * c.size);
    for (k, want) in [(0.5, false), (2.0, true)] {
        let x = grown(k * d);
        let cx = closure::closure(&x, &faces).unwrap();
        assert!(((cx.volume_shift() / closure::CLOSURE_VOL) - k).abs() < 0.1 * k, "{k}: {cx:?}");
        assert_eq!(validate_strict(&x, 1e-7).iter().any(|i| i.code == "VECTOR_AREA_OPEN"), want, "{k}: {:?}", validate_strict(&x, 1e-7));
        assert!(!validate(&x, 1e-7).iter().any(|i| i.code == "VECTOR_AREA_OPEN"));
        // (a pure translation changes neither the measure nor the verdict)
        let mut xf = x.clone();
        xf.transform(&ck_core::xform::Xform::translation(Vec3::new(1e5, -2e5, 5e4)));
        let cxf = closure::closure(&xf, &faces).unwrap();
        assert!((cxf.volume_shift() / cx.volume_shift() - 1.0).abs() < 1e-6, "{k}: {cx:?} {cxf:?}");
        assert_eq!(validate_strict(&xf, 1e-7).iter().any(|i| i.code == "VECTOR_AREA_OPEN"), want, "{k} far");
    }
}

/// A D (half disc of radius 10) extruded 1e-3: its flat side is a face 20 long and 1e-3 wide. Slid 2e-5 along its normal (its
/// edges left where they were, a fiftieth of its width off it) it passes the plain bound (10 tol (1 + |p|) = 1.1e-4 at 10
/// from the origin); the `validate` request holds the edges of so narrow a face to 2e-4 of its width and reports it.
/// The plain checks and the central check of a regen do not.
#[test]
fn narrow_face_holds_its_edges_to_its_width() {
    let outer = ProfileLoop::new(vec![
        ProfileSeg::arc("a", Vec2::new(0.0, 0.0), Vec2::new(10.0, 0.0), Vec2::new(-10.0, 0.0)),
        ProfileSeg::line("l", Vec2::new(-10.0, 0.0), Vec2::new(10.0, 0.0)),
    ]);
    let b = extrude("F2", &Profile::new(xz_frame(), vec![ProfileRegion { outer, holes: vec![] }]), ExtrudeOpts::blind(1e-3)).unwrap();
    assert!(validate_strict(&b, 1e-6).is_empty(), "{:?}", validate_strict(&b, 1e-6));
    let widths: Vec<(FaceId, f64)> = b.face_ids().filter(|&f| matches!(b.face(f).surface, ck_geom::surface::Surface::Plane { .. })).map(|f| (f, crate::face_width(&b, f))).collect();
    let &(side, w) = widths.iter().min_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
    assert!((w - 1e-3).abs() < 1e-4, "{widths:?}");
    let mut x = b.clone();
    if let ck_geom::surface::Surface::Plane { frame } = &mut x.faces[side.idx()].surface {
        frame.o = frame.o + frame.z * 2e-5;
    }
    let iss = validate_strict(&x, 1e-6);
    assert!(iss.iter().any(|i| i.code == "EDGE_OFF_SURFACE" && i.detail.contains("width")), "{iss:?}");
    assert!(!validate(&x, 1e-6).iter().any(|i| i.code == "EDGE_OFF_SURFACE"));
    let tier = validate_tier(&x, 1e-6, true, &Ctl::unlimited());
    assert!(!tier.iter().any(|i| i.code == "EDGE_OFF_SURFACE"), "{tier:?}");
}
