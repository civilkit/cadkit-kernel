//! A body that carries edge / vertex tolerances (set by ck_heal on imports from other CAD systems) must work
//! downstream: tessellation, mass properties and booleans neither panic nor change their results.
use ck_geom::{Frame, Vec2, Vec3};
use ck_ops::boolean::{boolean, Op};
use ck_topo::body::Body;
use ck_topo::make::{extrude, ExtrudeOpts, Profile, ProfileLoop, ProfileRegion, ProfileSeg};
use ck_topo::mass::mass_props;

fn boxb(feature: &str, x0: f64, y0: f64, x1: f64, y1: f64, s1: f64) -> Body {
    let v = Vec2::new;
    let p = [v(x0, y0), v(x1, y0), v(x1, y1), v(x0, y1)];
    let lp = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(&format!("e{}", i + 1), p[i], p[(i + 1) % 4])).collect());
    let fr = Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::new(0.0, 0.0, -1.0), z: Vec3::Y };
    extrude(feature, &Profile::new(fr, vec![ProfileRegion { outer: lp, holes: vec![] }]), ExtrudeOpts { s0: 0.0, s1, dir: None, draft: 0.0 }).unwrap()
}

fn toleranced(mut b: Body, t: f64) -> Body {
    for e in &mut b.edges {
        e.tol = t;
    }
    for v in &mut b.vertices {
        v.tol = t;
    }
    b
}

fn vol(b: &Body) -> f64 {
    mass_props(b).volume
}

#[test]
fn tolerances_do_not_change_mass_or_mesh() {
    let plain = boxb("A", 0.0, 0.0, 10.0, 10.0, 10.0);
    let tol = toleranced(plain.clone(), 4e-3);
    assert_eq!(vol(&plain), vol(&tol));
    let (mp, mt) = (ck_tess::mesh::tessellate(&plain), ck_tess::mesh::tessellate(&tol));
    assert_eq!(mp.mesh.positions.len(), mt.mesh.positions.len());
    assert!(ck_check::validate(&tol, 1e-6).is_empty());
}

#[test]
fn toleranced_operand_in_boolean() {
    let a = toleranced(boxb("A", 0.0, 0.0, 10.0, 10.0, 10.0), 4e-3);
    let b = boxb("B", 5.0, 5.0, 15.0, 15.0, 10.0);
    // overlap is 5 x 5 x (10 - 0): the boxes extrude 10 along the frame normal from the same plane
    let overlap = 5.0 * 5.0 * 10.0;
    let u = boolean(&a, &b, Op::Union, 1e-6).expect("union");
    assert!((vol(&u.body) - (2000.0 - overlap)).abs() < 1e-6 * 2000.0, "union {}", vol(&u.body));
    let c = boolean(&a, &b, Op::Cut, 1e-6).expect("cut");
    assert!((vol(&c.body) - (1000.0 - overlap)).abs() < 1e-6 * 1000.0, "cut {}", vol(&c.body));
    // as the tool
    let c2 = boolean(&b, &a, Op::Cut, 1e-6).expect("cut");
    assert!((vol(&c2.body) - (1000.0 - overlap)).abs() < 1e-6 * 1000.0, "cut {}", vol(&c2.body));
    assert!(ck_check::validate(&u.body, 1e-6).is_empty());
}

/// A corner of an imported solid that lies off the ends of its edges, within the tolerance the file gives it, is as far off
/// them after a cut elsewhere on the body: the result must still say so, or every cut in such a body leaves it with faults.
#[test]
fn a_loose_corner_the_cut_does_not_touch_stays_loose() {
    let mut a = boxb("A", 0.0, 0.0, 10.0, 10.0, 10.0);
    let v = a.vertex_ids().find(|&v| a.vertex(v).p.dist(Vec3::ZERO) < 1e-9).unwrap();
    a.vertices[v.idx()].p = Vec3::new(3e-3, 2e-3, 3e-3);
    assert!(!ck_check::validate(&a, 1e-6).is_empty(), "off its edges and no tolerance: a fault");
    a.vertices[v.idx()].tol = 8e-3;
    assert!(ck_check::validate(&a, 1e-6).is_empty());
    let loose = |b: &Body| b.vertex_ids().filter(|&v| b.vertex(v).tol > 0.0).count();
    let tool = boxb("B", 5.0, 5.0, 15.0, 15.0, 10.0);
    // cut out of it, joined to it, kept as the common part, and the tool of a cut; then cut again
    let cut = boolean(&a, &tool, Op::Cut, 1e-6).expect("cut").body;
    let union = boolean(&a, &tool, Op::Union, 1e-6).expect("union").body;
    let common = boolean(&a, &boxb("C", -5.0, -5.0, 5.0, 5.0, 5.0), Op::Intersect, 1e-6).expect("common").body;
    let again = boolean(&cut, &boxb("D", 7.0, -5.0, 15.0, 2.0, 10.0), Op::Cut, 1e-6).expect("second cut").body;
    for (what, b) in [("cut", &cut), ("union", &union), ("common", &common), ("cut twice", &again)] {
        assert_eq!(loose(b), 1, "{what}");
        assert!(ck_check::validate(b, 1e-6).is_empty(), "{what}: {:?}", ck_check::validate(b, 1e-6));
    }
}

/// The same for a round on an edge that does not end there.
#[test]
fn a_loose_corner_stays_loose_after_a_round_elsewhere() {
    let mut a = boxb("A", 0.0, 0.0, 10.0, 10.0, 10.0);
    let v = a.vertex_ids().find(|&v| a.vertex(v).p.dist(Vec3::ZERO) < 1e-9).unwrap();
    a.vertices[v.idx()].p = Vec3::new(3e-3, 2e-3, 3e-3);
    a.vertices[v.idx()].tol = 8e-3;
    // the edge between the sides x = 10 and z = -10, along y
    let e = a.edge_ids().find(|&e| a.edge(e).curve.eval(0.5 * (a.edge(e).t0 + a.edge(e).t1)).dist(Vec3::new(10.0, 5.0, -10.0)) < 1e-6).unwrap();
    let f: Vec<String> = a.edge_faces(e).iter().map(|&f| a.face_id_str(f)).collect();
    let r = ck_ops::blend::fillet(&a, &[(f[0].clone(), f[1].clone(), Vec3::new(10.0, 5.0, -10.0))], 2.0, "R", 1e-6).expect("round");
    assert_eq!(r.num_faces(), 7);
    assert_eq!(r.vertex_ids().filter(|&v| r.vertex(v).tol > 0.0).count(), 1);
    assert!(ck_check::validate(&r, 1e-6).is_empty(), "{:?}", ck_check::validate(&r, 1e-6));
}

/// A corner the cut takes away takes its tolerance with it.
#[test]
fn the_tolerance_of_a_corner_cut_away_is_gone() {
    let mut a = boxb("A", 0.0, 0.0, 10.0, 10.0, 10.0);
    let v = a.vertex_ids().find(|&v| a.vertex(v).p.dist(Vec3::ZERO) < 1e-9).unwrap();
    a.vertices[v.idx()].tol = 8e-3;
    let b = boolean(&a, &boxb("B", -5.0, -5.0, 5.0, 5.0, 10.0), Op::Cut, 1e-6).expect("cut").body;
    assert!(b.vertex_ids().all(|v| b.vertex(v).tol == 0.0));
}

/// What an operation left as it was: a box with one corner cut off keeps the edges that do not end on the cut.
#[test]
fn untouched_is_what_the_cut_did_not_reach() {
    let a = boxb("A", 0.0, 0.0, 10.0, 10.0, 10.0);
    assert_eq!(ck_topo::edit::untouched(&a, &a), (a.vertex_ids().collect(), a.edge_ids().collect()));
    let c = boolean(&a, &boxb("B", 6.0, 6.0, 15.0, 15.0, 20.0), Op::Cut, 1e-6).expect("cut").body;
    let (vs, es) = ck_topo::edit::untouched(&a, &c);
    // one upright edge is cut away with its two corners, and the four edges that ended at them are shorter; their far corners are
    // as they were, and so are all the edges between those
    assert!(vs.iter().all(|&v| c.vertex(v).p.x.min(-c.vertex(v).p.z) < 1e-9), "{:?}", vs.iter().map(|&v| c.vertex(v).p).collect::<Vec<_>>());
    assert_eq!((vs.len(), es.len()), (6, 7));
}

/// One solid lifted out of a body of two (how a cut, a split or a pattern takes a body of several solids apart) keeps the
/// tolerances of its own edges and corners.
#[test]
fn a_solid_lifted_out_of_a_body_keeps_its_tolerances() {
    let mut b = toleranced(boxb("A", 0.0, 0.0, 10.0, 10.0, 10.0), 4e-3);
    b.append(&boxb("B", 20.0, 0.0, 30.0, 10.0, 10.0));
    let lumps: Vec<_> = b.lump_ids().collect();
    assert_eq!(lumps.len(), 2);
    for (l, t) in lumps.iter().zip([4e-3, 0.0]) {
        let one = ck_ops::boolean::assemble::rebuild_in_order(&b, &ck_topo::mass::lump_faces(&b, *l));
        assert_eq!(one.num_faces(), 6);
        assert!(one.vertex_ids().all(|v| one.vertex(v).tol == t) && one.edge_ids().all(|e| one.edge(e).tol == t), "{t}");
    }
}

/// The clean-up after a free-form round works on the whole body. A loose corner far from the round is not "settled" onto its
/// faces, and its edges are not bent to meet it; without a tolerance the same corner is a gap, and is closed.
#[test]
fn the_clean_up_after_a_round_leaves_a_loose_corner_alone() {
    use ck_geom::curve::Curve;
    use ck_ops::{blend::freeform::refit_edges_on_faces, surfacing::trim};
    let mut a = boxb("A", 0.0, 0.0, 10.0, 10.0, 10.0);
    let v = a.vertex_ids().find(|&v| a.vertex(v).p.dist(Vec3::ZERO) < 1e-9).unwrap();
    // the edges as splines a hair off their faces, as a file stores them
    for e in a.edge_ids().collect::<Vec<_>>() {
        let ed = a.edge(e).clone();
        let pts: Vec<Vec3> = (0..=8)
            .map(|k| ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * k as f64 / 8.0) + Vec3::new(1.0, 1.0, 1.0) * if k % 8 == 0 { 0.0 } else { 2e-6 })
            .collect();
        let c = ck_geom::fit::interpolate(&pts, 3, ck_geom::fit::Param::ChordLength).unwrap();
        let m = &mut a.edges[e.idx()];
        (m.t0, m.t1) = c.domain();
        m.curve = Curve::BSpline(c);
        for c in ed.coedges {
            a.coedges[c.idx()].pcurve = None;
        }
    }
    a.vertices[v.idx()].p = Vec3::new(3e-3, 2e-3, 3e-3);
    let clean = |b: &Body| {
        let mut b = b.clone();
        trim::settle_vertices(&mut b, 1e-6);
        refit_edges_on_faces(&mut b);
        trim::snap_edge_ends(&mut b, 1e-6);
        b
    };
    let ends = |b: &Body| -> Vec<Vec3> {
        let at = |e| [(b.edge(e).v0, b.edge(e).t0), (b.edge(e).v1, b.edge(e).t1)].into_iter().filter(|x| x.0 == v).map(|x| b.edge(e).curve.eval(x.1)).collect::<Vec<_>>();
        b.edge_ids().flat_map(at).collect()
    };
    let closed = clean(&a);
    assert!(closed.vertex(v).p.dist(a.vertex(v).p) > 1e-3, "a gap is closed");
    a.vertices[v.idx()].tol = 8e-3;
    assert!(ck_check::validate(&a, 1e-6).is_empty(), "{:?}", ck_check::validate(&a, 1e-6));
    let kept = clean(&a);
    assert_eq!(kept.vertex(v).p.dist(a.vertex(v).p), 0.0);
    assert_eq!(ends(&kept).len(), 3);
    assert!(ends(&kept).iter().all(|p| p.dist(Vec3::ZERO) < 1e-9), "{:?}", ends(&kept));
    assert!(ck_check::validate(&kept, 1e-6).is_empty(), "{:?}", ck_check::validate(&kept, 1e-6));
}

/// A block with a bulged free-form wall, and far from it a corner cut off by a face narrower than the loose weld a free-form
/// round is joined at (1e-3) and a loose corner: what a solid from another system has. The top edge of the wall is rounded, and
/// the far side of the block is as it was.
#[test]
fn a_free_form_round_on_a_solid_with_a_tiny_face_far_away() {
    use ck_geom::curve2::Curve2;
    let v = Vec2::new;
    // the wall x = 20, bulged 2 mm
    let pts: Vec<Vec2> = (0..=12).map(|k| k as f64 / 12.0).map(|t| v(20.0 + 8.0 * t * (1.0 - t), 30.0 * t)).collect();
    let w = ck_geom::fit::interpolate(&pts, 3, ck_geom::fit::Param::ChordLength).unwrap();
    let (t0, t1) = w.domain();
    let p = [v(3e-5, 0.0), v(20.0, 0.0), v(20.0, 30.0), v(0.0, 30.0), v(0.0, 4e-5)];
    let segs = vec![
        ProfileSeg::line("a", p[0], p[1]),
        ProfileSeg { tag: "w".into(), curve: Curve2::BSpline(w), t0, t1, rev: false },
        ProfileSeg::line("b", p[2], p[3]),
        ProfileSeg::line("c", p[3], p[4]),
        ProfileSeg::line("d", p[4], p[0]),
    ];
    let fr = Frame { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, z: Vec3::Z };
    let pr = Profile::new(fr, vec![ProfileRegion { outer: ProfileLoop::new(segs), holes: vec![] }]);
    let mut a = extrude("A", &pr, ExtrudeOpts { s0: 0.0, s1: 20.0, dir: None, draft: 0.0 }).unwrap();
    let l = a.vertex_ids().find(|&x| a.vertex(x).p.dist(Vec3::new(0.0, 30.0, 0.0)) < 1e-9).unwrap();
    a.vertices[l.idx()].p = Vec3::new(3e-3, 30.0 - 2e-3, 3e-3);
    a.vertices[l.idx()].tol = 5e-3;
    assert!(ck_check::validate(&a, 1e-6).is_empty(), "{:?}", ck_check::validate(&a, 1e-6));
    let e = a
        .edge_ids()
        .find(|&e| {
            let mut f: Vec<String> = a.edge_faces(e).iter().map(|&f| a.face_id_str(f)).collect();
            f.sort();
            f == ["A.C1", "A.S.w"]
        })
        .unwrap();
    let ed = a.edge(e);
    let pick = ("A.C1".to_string(), "A.S.w".to_string(), ed.curve.eval(0.5 * (ed.t0 + ed.t1)));
    let r = ck_ops::blend::freeform::fillet_freeform(&a, &[pick], 1.0, "R", 1e-6).unwrap_or_else(|e| panic!("round refused: {e:?}"));
    assert!(ck_check::validate(&r, 1e-6).iter().all(|i| !i.entity.contains("A.S.d") && !i.entity.contains("A.S.c")), "{:?}", ck_check::validate(&r, 1e-6));
    let off = (vol(&a) - vol(&r)) / ((1.0 - std::f64::consts::FRAC_PI_4) * a.edge_length(e));
    assert!((0.95..1.05).contains(&off), "{off} of the round's volume");
    for v in a.vertex_ids().map(|v| a.vertex(v)).filter(|v| v.p.x < 1.0) {
        assert!(r.vertex_ids().any(|w| r.vertex(w).p.dist(v.p) == 0.0 && r.vertex(w).tol == v.tol), "the corner at {:?} is not as it was", v.p);
    }
}

/// The outline of an offset face (the inner skin of a thickened sheet) is redrawn by a cut that does not touch it. It has to
/// follow the face's edges as closely as it did, since areas and volumes are integrated along it: on a face whose own
/// parameter runs unevenly, an outline drawn through 33 points was 0.3 mm off an edge between them (0.7 mm on a real part).
#[test]
fn a_cut_elsewhere_keeps_the_outline_of_an_offset_face() {
    use ck_geom::nurbs::{bspline::BSplineCurve, bsurf::BSplineSurface};
    use ck_geom::{curve::Curve, pcurve::pcurve_of_dense, surface::Surface};
    let v = Vec2::new;
    // a block with a slanted top; its end x = 20 is the face
    let p = [v(0.0, 0.0), v(30.0, 0.0), v(30.0, 24.0), v(0.0, 15.0)];
    let lp = ProfileLoop::new((0..4).map(|i| ProfileSeg::line(&format!("e{}", i + 1), p[i], p[(i + 1) % 4])).collect());
    let fr = Frame { o: Vec3::ZERO, x: Vec3::Y, y: Vec3::Z, z: Vec3::X };
    let mut a = extrude("A", &Profile::new(fr, vec![ProfileRegion { outer: lp, holes: vec![] }]), ExtrudeOpts { s0: 0.0, s1: 20.0, dir: None, draft: 0.0 }).unwrap();
    let before = vol(&a);
    let f = a.face_ids().find(|&f| a.face_edges(f).iter().all(|&e| (a.edge_mid(e).x - 20.0).abs() < 1e-9)).unwrap();
    // y along u, at a speed that goes up and down eight times; z along v
    let k = 8.0 * std::f64::consts::TAU;
    let us: Vec<f64> = (0..=240).map(|i| i as f64 / 240.0).collect();
    let ys: Vec<Vec2> = us.iter().map(|&u| v(30.0 * (u + 0.5 * (k * u).sin() / k), 0.0)).collect();
    let y = ck_geom::fit::interpolate(&ys, 3, ck_geom::fit::Param::Uniform).unwrap();
    let ctrl: Vec<Vec3> = y.ctrl.iter().flat_map(|c| [Vec3::new(20.0, c.x, 0.0), Vec3::new(20.0, c.x, 25.0)]).collect();
    let base = BSplineSurface { deg_u: 3, deg_v: 1, knots_u: y.knots.clone(), knots_v: vec![0.0, 0.0, 1.0, 1.0], nu: y.ctrl.len(), nv: 2, ctrl, weights: None };
    a.faces[f.idx()].surface = Surface::Offset { base: Box::new(Surface::BSpline(Box::new(base))), dist: 0.0 };
    a.faces[f.idx()].sense = true;
    // its slanted edge as a spline of few knots, as a file has it
    let e = a.face_edges(f).into_iter().find(|&e| a.edge_mid(e).z > 16.0 && (a.edge_mid(e).y - 15.0).abs() < 1e-9).unwrap();
    let (p0, p1) = (a.vertex(a.edge(e).v0).p, a.vertex(a.edge(e).v1).p);
    let pts: Vec<Vec3> = (0..8).map(|i| p0 + (p1 - p0) * (i as f64 / 7.0)).collect();
    let c: BSplineCurve = ck_geom::fit::interpolate(&pts, 3, ck_geom::fit::Param::Uniform).unwrap();
    (a.edges[e.idx()].t0, a.edges[e.idx()].t1) = c.domain();
    a.edges[e.idx()].curve = Curve::BSpline(c);
    for e in a.face_edges(f) {
        for ce in a.edge_coedges(e) {
            let ed = a.edge(e).clone();
            let pc = pcurve_of_dense(&a.face(a.coedge_face(ce)).surface, &ed.curve, ed.t0, ed.t1, 1e-6, 1e-7).unwrap();
            a.coedges[ce.idx()].pcurve = Some(pc);
        }
    }
    // how far the outline of a face runs from its edges, between the points it was drawn through too
    let off = |b: &Body, f| -> f64 {
        let at = |ce: ck_topo::body::CoedgeId, k: usize| {
            let ed = b.edge(b.coedge(ce).edge);
            let t = ed.t0 + (ed.t1 - ed.t0) * k as f64 / 500.0;
            let q = b.coedge(ce).pcurve.as_ref().unwrap().eval(t);
            b.face(f).surface.eval(q.x, q.y).dist(ed.curve.eval(t))
        };
        b.face(f).loops.iter().flat_map(|&l| b.lp(l).coedges.clone()).flat_map(|c| (0..=500).map(move |k| at(c, k))).fold(0.0, f64::max)
    };
    assert!(ck_check::validate(&a, 1e-6).is_empty(), "{:?}", ck_check::validate(&a, 1e-6));
    assert!((vol(&a) - before).abs() < 1e-5 * before && off(&a, f) < 1e-4, "{} of {before}, outline {} off", vol(&a), off(&a, f));
    let c = boolean(&a, &boxb("C", 2.0, -20.0, 4.0, 5.0, 4.0), Op::Cut, 1e-6).expect("cut").body;
    let g = c.face_ids().find(|&g| c.face_id_str(g) == a.face_id_str(f)).unwrap();
    assert!(off(&c, g) < 1e-4, "the outline is {} off the edges", off(&c, g));
    let took = vol(&a) - vol(&c);
    // (2 x 4 up to the slanted top, 15 to 16.2 high)
    assert!((took - 124.8).abs() < 1e-3, "the cut took {took}");
}

fn raised(mut b: Body, y: f64) -> Body {
    b.transform(&ck_core::xform::Xform::translation(Vec3::new(0.0, y, 0.0)));
    b
}

/// A block 40 x 10 x 20 whose top front edge is a stitched seam: it runs in the front face and bows `off` away from the top
/// one, within the tolerance it is given, as an edge between two surfaces another system knitted together does.
fn seamed(off: f64) -> Body {
    use ck_geom::curve::Curve;
    let mut a = boxb("A", 0.0, 0.0, 40.0, 20.0, 10.0);
    let e = a.edge_ids().find(|&e| a.edge(e).curve.eval(0.5 * (a.edge(e).t0 + a.edge(e).t1)).dist(Vec3::new(20.0, 10.0, 0.0)) < 1e-9).unwrap();
    let ed = a.edge(e).clone();
    let bow = |s: f64| Vec3::new(0.0, 4.0 * off * s * (1.0 - s), 0.0);
    let pts: Vec<Vec3> = (0..=16).map(|k| k as f64 / 16.0).map(|s| ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * s) + bow(s)).collect();
    let c = ck_geom::fit::interpolate(&pts, 3, ck_geom::fit::Param::ChordLength).unwrap();
    let m = &mut a.edges[e.idx()];
    (m.t0, m.t1) = c.domain();
    m.curve = Curve::BSpline(c);
    m.tol = 1.5 * off;
    for c in ed.coedges {
        a.coedges[c.idx()].pcurve = None;
    }
    assert!(ck_check::validate(&a, 1e-6).is_empty(), "{:?}", ck_check::validate(&a, 1e-6));
    a
}

/// A slot across a stitched seam: the slot's walls meet the top face along lines that pass the seam a few 1e-3 off, and end
/// at it all the same, where the seam itself meets the wall.
#[test]
fn a_slot_across_a_loose_seam() {
    for off in [2e-3, 8e-3] {
        let a = seamed(off);
        // x 15 to 25, from the front to 6 deep, the upper half of the block and out of its top
        let r = boolean(&a, &raised(boxb("S", 15.0, -3.0, 25.0, 6.0, 20.0), 5.0), Op::Cut, 1e-6).unwrap_or_else(|e| panic!("{off}: {e}")).body;
        assert!(ck_check::validate(&r, 1e-6).is_empty(), "{off}: {:?}", ck_check::validate(&r, 1e-6));
        assert_eq!(r.num_faces(), 10, "{off}");
        // (the front face is up to 2/3 of the bow times the seam's length too large, and the solid is open by as much: its volume
        // is known to that area times a third of the block's half length)
        let slack = 2.0 / 3.0 * off * 40.0 * 20.0 / 3.0;
        assert!((vol(&r) - (8000.0 - 10.0 * 6.0 * 5.0)).abs() < slack, "{off}: {}", vol(&r));
        // the two pieces left of the seam are as loose as it was
        let left: Vec<_> = r.edge_ids().filter(|&e| r.edge(e).tol > 0.0).collect();
        assert_eq!(left.len(), 2, "{off}");
        assert!(left.iter().all(|&e| r.edge(e).tol == 1.5 * off && (r.edge_length(e) - 15.0).abs() < 1e-3), "{off}");
        // and a second cut across one of them works like the first
        let again = boolean(&r, &raised(boxb("T", 5.0, -3.0, 8.0, 2.0, 20.0), 8.0), Op::Cut, 1e-6).unwrap_or_else(|e| panic!("{off}: {e}")).body;
        assert!(ck_check::validate(&again, 1e-6).is_empty(), "{off}: {:?}", ck_check::validate(&again, 1e-6));
        assert!((vol(&again) - (vol(&r) - 3.0 * 2.0 * 2.0)).abs() < slack, "{off}: {}", vol(&again));
    }
}
