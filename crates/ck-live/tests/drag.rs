//! Drags of small parts: every proven frame is compared with a real rebuild.
mod part;
use ck_live::{canon, Path};
use ck_topo::body::Body;
use part::*;
use std::rc::Rc;

/// Samples as a caller builds them: what the path asks for, `n` in all.
fn drag(make: &dyn Fn(f64) -> Rc<Body>, n: usize) -> Path {
    let mut p = Path::default();
    for _ in 0..n {
        let Some(&s) = p.need(0.0, 1.0, 0.4).first() else { break };
        p.add(s, make(s), "");
    }
    p
}

/// Every frame at `at`: how many are proven; a proven one must be the rebuilt body.
fn compare(p: &mut Path, make: &dyn Fn(f64) -> Rc<Body>, at: &[f64]) -> usize {
    let mut n = 0;
    for &s in at {
        let f = p.frame(s, true, None, true);
        if !f.proven {
            continue;
        }
        n += 1;
        let real = make(s);
        let m = ck_topo::mass::mass_props(&real);
        assert_eq!(f.topo, canon::topo_hash(&real) ^ canon::hash(b""), "structure at {s}");
        assert!((f.volume - m.volume).abs() < 1e-6 * m.volume && (f.area - m.area).abs() < 1e-6 * m.area, "at {s}: {} {} / {} {}", f.volume, f.area, m.volume, m.area);
        let b = f.body.unwrap();
        for v in b.vertex_ids() {
            let d = real.vertex_ids().map(|w| (b.vertex(v).p - real.vertex(w).p).len()).fold(f64::INFINITY, f64::min);
            assert!(d < 1e-6, "a corner {d} off at {s}");
        }
        assert_eq!(f.mesh.unwrap().folded, 0);
    }
    n
}

const AT: [f64; 9] = [0.031, 0.17, 0.29, 0.333, 0.47, 0.61, 0.77, 0.901, 0.987];

#[test]
fn a_hole_moves_through_a_plate() {
    let make = |s: f64| build(&[sketch("F1", "top", &PLATE, &[(-20.0 + 40.0 * s, 3.0, 4.0)]), extrude("F2", "add", "F1", 10.0)].join(","));
    let mut p = drag(&make, 4);
    assert_eq!(compare(&mut p, &make, &AT), AT.len());
    // the caller that holds a frame gets the moving faces only: top, bottom and the hole
    let a = p.frame(0.3, true, None, false);
    let b = p.frame(0.31, true, Some(a.no), false).mesh.unwrap();
    assert!(a.mesh.unwrap().full && !b.full && b.faces.len() == 3, "{:?}", b.faces);
}

/// Frames asked for while the samples still come in: a sample before the first one must not shift what was measured from it.
fn compare_as_it_goes(make: &dyn Fn(f64) -> Rc<Body>) -> usize {
    let mut p = Path::default();
    let mut n = 0;
    for s in [0.5, 0.7, 0.6, 0.3, 0.0, 1.0] {
        p.add(s, make(s), "");
        n += compare(&mut p, make, &AT);
        // a built sample measures the same through the frames
        let (f, m) = (p.frame(s, false, None, true), ck_topo::mass::mass_props(&make(s)));
        assert!((f.volume - m.volume).abs() < 1e-9 * m.volume, "sample {s}: {} {}", f.volume, m.volume);
    }
    n
}

#[test]
fn the_volume_holds_while_samples_come_in() {
    // planes only; then a round boss on a plate; then a bored one
    let block = |s: f64| build(&[sketch("F1", "top", &PLATE, &[]), extrude("F2", "add", "F1", 10.0 + 9.0 * s)].join(","));
    assert!(compare_as_it_goes(&block) > 12);
    let boss = |s: f64| build(&[sketch("F1", "top", &PLATE, &[]), extrude("F2", "add", "F1", 5.0), sketch("F3", "top", &[], &[(4.0, 3.0, 6.0)]), extrude("F4", "add", "F3", 9.0 + 9.0 * s)].join(","));
    assert!(compare_as_it_goes(&boss) > 12);
    let bored = |s: f64| build(&[sketch("F1", "top", &PLATE, &[(-9.0, 2.0, 5.0), (12.0, 0.0, 3.0)]), extrude("F2", "add", "F1", 10.0 + 9.0 * s)].join(","));
    assert!(compare_as_it_goes(&bored) > 12);
}

#[test]
fn a_wall_that_tilts() {
    // one corner slides: two walls turn, their normals are no polynomials of s
    let make = |s: f64| build(&[sketch("F1", "top", &[(-30.0, -20.0), (30.0, -20.0), (30.0 + 25.0 * s, 20.0), (-30.0, 20.0)], &[]), extrude("F2", "add", "F1", 10.0)].join(","));
    let mut p = drag(&make, 4);
    assert_eq!(compare(&mut p, &make, &AT), AT.len());
}

#[test]
fn a_corner_on_a_round_wall() {
    // the pocket's corners run along the cylinder: a square root of s
    let make = |s: f64| {
        build(&[sketch("F1", "top", &[], &[(0.0, 0.0, 20.0)]), extrude("F2", "add", "F1", 10.0), sketch("F3", "top", &[(-5.0, 0.0), (5.0 + 8.0 * s, 0.0), (5.0 + 8.0 * s, 40.0), (-5.0, 40.0)], &[]), extrude("F4", "cut", "F3", 4.0)].join(","))
    };
    let mut p = drag(&make, 5);
    assert_eq!(compare(&mut p, &make, &AT), AT.len());
}

#[test]
fn the_end_of_a_revolve_turns() {
    // a tube section turned by 40 to 220 degrees, with a hole through its far part
    let make = |s: f64| {
        let ring = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"xz"},"points":[{"id":"p0","x":10,"y":0},{"id":"p1","x":20,"y":0},{"id":"p2","x":20,"y":8},{"id":"p3","x":12,"y":8},{"id":"a","x":0,"y":0},{"id":"b","x":0,"y":10}],"entities":[{"type":"line","id":"e0","p1":"p0","p2":"p1"},{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p0"},{"type":"line","id":"ax","p1":"a","p2":"b","construction":true}],"constraints":[]}"#;
        build(&format!(r#"{ring},{{"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"ax","angle":{}}}"#, 40.0 + 180.0 * s))
    };
    let mut p = drag(&make, 7);
    assert_eq!(compare(&mut p, &make, &AT), AT.len(), "{:?}", AT.map(|s| p.frame(s, false, None, false).why));
}

#[test]
fn a_hole_that_passes_over_a_slot_is_never_proven_there() {
    // the same structure left and right of the slot, another one in it
    let make = |s: f64| build(&[sketch("F1", "top", &PLATE, &[(-20.0 + 40.0 * s, 3.0, 2.0)]), extrude("F2", "add", "F1", 10.0), sketch("F3", "top", &[(-3.0, -10.0), (3.0, -10.0), (3.0, 10.0), (-3.0, 10.0)], &[]), extrude("F4", "cut", "F3", 4.0)].join(","));
    let mut p = Path::default();
    for s in [0.0, 0.1, 0.9, 1.0] {
        p.add(s, make(s), "");
    }
    assert!(p.samples().iter().all(|x| x.group == 0));
    for s in [0.4, 0.45, 0.5, 0.52, 0.6] {
        assert!(!p.frame(s, false, None, false).proven, "proven at {s}");
    }
    assert!(p.need(0.0, 1.0, 0.45).iter().any(|s| *s > 0.35 && *s < 0.65));
    // and with samples where the kernel asks for them it is right wherever it says so
    let mut p = drag(&make, 16);
    let n = compare(&mut p, &make, &AT);
    assert!(n >= 5, "{n}: {:?} {:?}", p.samples(), AT.map(|s| p.frame(s, false, None, false).why));
}

#[test]
fn an_edge_that_vanishes_ends_the_proof() {
    // the step shrinks to nothing at s = 0.6
    let make = |s: f64| {
        let h = 6.0 - 10.0 * s;
        build(&[sketch("F1", "top", &PLATE, &[]), extrude("F2", "add", "F1", 10.0), sketch("F3", "top", &[(-10.0, -10.0), (10.0, -10.0), (10.0, 10.0), (-10.0, 10.0)], &[]), extrude("F4", "add", "F3", 10.0 + h)].join(","))
    };
    let mut p = drag(&make, 9);
    compare(&mut p, &make, &AT);
    let f = p.frame(0.6, false, None, false);
    assert!(!f.proven || f.kind == ck_live::Kind::Exact);
}

#[test]
fn the_order_of_the_arenas_does_not_matter() {
    let make = |s: f64| build(&[sketch("F1", "top", &PLATE, &[(0.0, 3.0, 2.0 + s)]), extrude("F2", "add", "F1", 10.0)].join(","));
    let (a, b) = (make(0.0), make(0.4));
    // the second body with its corners stored backwards
    let mut c = (*b).clone();
    let n = c.vertices.len() as u32;
    c.vertices.reverse();
    for e in c.edges.iter_mut() {
        e.v0.0 = n - 1 - e.v0.0;
        e.v1.0 = n - 1 - e.v1.0;
    }
    assert_eq!(canon::topo_hash(&b), canon::topo_hash(&c));
    let (x, y) = (canon::align(&a, &b).unwrap(), canon::align(&a, &c).unwrap());
    assert_eq!(ck_topo::codec::encode(&x), ck_topo::codec::encode(&y));
    let mut p = Path::default();
    p.add(0.0, a, "");
    p.add(0.4, Rc::new(c), "");
    p.add(1.0, make(1.0), "");
    assert_eq!(compare(&mut p, &make, &[0.2, 0.7]), 2);
}

#[test]
fn whole_turns_of_a_trim_curve_do_not_count() {
    // the same bored body, its cylinder trims and circles written one turn further on
    let make = |s: f64| build(&[sketch("F1", "top", &PLATE, &[(0.0, 3.0, 2.0 + s)]), extrude("F2", "add", "F1", 10.0)].join(","));
    let (a, mut c) = (make(0.0), (*make(0.4)).clone());
    for e in c.edge_ids().collect::<Vec<_>>() {
        if matches!(c.edge(e).curve, ck_geom::curve::Curve::Circle { .. }) {
            for k in c.edge_coedges(e) {
                if let Some(ck_geom::curve2::Curve2::Line { o, d }) = &mut c.coedges[k.idx()].pcurve {
                    *o = *o - *d * std::f64::consts::TAU;
                }
            }
            c.edges[e.idx()].t0 += std::f64::consts::TAU;
            c.edges[e.idx()].t1 += std::f64::consts::TAU;
        }
    }
    let mut p = Path::default();
    p.add(0.0, a, "");
    p.add(0.4, Rc::new(c), "");
    p.add(1.0, make(1.0), "");
    assert_eq!(compare(&mut p, &make, &[0.2, 0.7]), 2);
}

/// A block whose right wall leans: its upper end is `x` further out than its foot.
fn leaning(x: f64) -> Rc<Body> {
    build(&[sketch("F1", "top", &[(0.0, 0.0), (40.0, 0.0), (40.0 + x, 25.0), (0.0, 25.0)], &[]), extrude("F2", "add", "F1", 8.0)].join(","))
}

/// Frames of `make` from samples at `have`: how many are proven, each of them right.
fn proven_from(make: &dyn Fn(f64) -> Rc<Body>, have: &[f64], at: &[f64]) -> usize {
    let mut p = Path::default();
    have.iter().for_each(|&s| {
        p.add(s, make(s), "");
    });
    compare(&mut p, make, at)
}

#[test]
fn an_area_that_is_even_about_the_middle_of_the_samples() {
    // the volume is straight, the area goes with the length of the wall: the same on both sides of upright
    let make = |s: f64| leaning(12.0 * s);
    assert_eq!(proven_from(&make, &[-1.0, -0.5, 0.5, 1.0], &[-0.8, -0.2, 0.1, 0.7]), 4);
    assert_eq!(proven_from(&make, &[-1.0, 0.0, 1.0, 0.4], &[-0.8, -0.2, 0.1, 0.7]), 4);
}

#[test]
fn a_motion_that_is_odd_about_the_middle_sample() {
    // the corner goes with the tangent of the angle: three samples about upright lie on a straight line
    let make = |s: f64| leaning(25.0 * (0.6 * s).tan());
    assert_eq!(proven_from(&make, &[-1.0, 0.0, 1.0], &[-0.5, 0.3, 0.6]), 0);
    // (the fourth one gives it away)
    assert_eq!(proven_from(&make, &[-1.0, 0.0, 1.0, 0.4], &[-0.5, 0.3, 0.6]), 0);
}

#[test]
fn curves_out_of_order_are_told() {
    use ck_geom::{curve2::Curve2, nurbs::bspline::BSplineCurve, Vec2};
    let mut b = (*leaning(3.0)).clone();
    assert!(ck_live::check::sound(&b));
    let line = |knots: Vec<f64>| Curve2::BSpline(BSplineCurve { degree: 1, knots, ctrl: vec![Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)], weights: None });
    b.coedges[0].pcurve = Some(line(vec![0.0, 0.0, 1.0, 1.0]));
    assert!(ck_live::check::sound(&b));
    for k in [vec![5.49, 5.49, 5.47, 5.47], vec![0.0, 0.0, f64::NAN, 1.0], vec![1.0; 4], vec![]] {
        b.coedges[0].pcurve = Some(line(k));
        assert!(!ck_live::check::sound(&b));
    }
}

#[test]
fn the_area_of_a_wall_that_leans_is_right_from_any_three_samples() {
    // (the volume is straight: only the area can tell)
    let make = |s: f64| leaning(30.0 * s - 4.0);
    let mut x = 0.37f64;
    let mut any = || { x = (x * 997.0 + 0.1234).fract(); x };
    let mut n = 0;
    for _ in 0..40 {
        let mut have = [0.0, 0.15 + 0.7 * any(), 1.0];
        have.sort_by(f64::total_cmp);
        n += proven_from(&make, &have, &[any(), any(), any()]);
    }
    assert!(n > 80, "{n} of 120");
}

#[test]
fn an_area_that_does_not_follow_the_samples_is_not_proven() {
    let make = |s: f64| build(&[sketch("F1", "top", &PLATE, &[(0.0, 3.0, 2.0 + s)]), extrude("F2", "add", "F1", 10.0)].join(","));
    let mut p = Path::default();
    for s in [0.0, 0.3, 0.7, 1.0] {
        let b = make(s);
        let m = ck_topo::mass::mass_props(&b);
        // one sample whose area was measured 0.1 % too large
        p.add_measured(s, b, "", Some((m.volume, m.area * if s == 0.3 { 1.001 } else { 1.0 })));
    }
    let f = p.frame(0.4, false, None, true);
    assert!(!f.proven && f.why == Some("the volume does not follow the samples"), "{:?}", f.why);
}

#[test]
fn next_to_a_lone_sample_the_side_that_can_move_is_shown() {
    // flush at 0: two blocks side by side are one there, and have a step everywhere else
    let make = |s: f64| build(&[sketch("F1", "top", &PLATE, &[]), extrude("F2", "add", "F1", 10.0), sketch("F3", "right", &[(-9.0, 0.0), (9.0, 0.0), (9.0, 10.0 + s), (-9.0, 10.0 + s)], &[]), extrude("F4", "add", "F3", 40.0)].join(","));
    let mut p = Path::default();
    for s in [0.0, 2.0, 4.0] {
        p.add(s, make(s), "");
    }
    assert_ne!(p.samples()[0].topo, p.samples()[1].topo);
    // (nearer to 0, and still not proven)
    let f = p.frame(0.5, false, None, false);
    assert!(!f.proven && f.topo == p.samples()[1].topo);
    let top = |b: &Body| b.vertex_ids().map(|v| b.vertex(v).p.z).fold(f64::MIN, f64::max);
    assert!((top(&f.body.unwrap()) - top(&make(0.5))).abs() < 1e-9);
}

/// The changes a path tells from the two samples `at`, going up to `hi`.
fn change_up(make: &dyn Fn(f64) -> Rc<Body>, at: [f64; 2], hi: f64) -> Option<ck_live::Change> {
    let mut p = Path::default();
    at.iter().for_each(|&s| {
        p.add(s, make(s), "");
    });
    p.next_changes(at[0], hi, at[1])[1]
}

#[test]
fn the_place_where_the_structure_changes_is_computed() {
    let plate = |holes: &[(f64, f64, f64)]| build(&[sketch("F1", "top", &PLATE, holes), extrude("F2", "add", "F1", 10.0)].join(","));
    // a hole on its way to the edge of the plate, and to another hole
    let c = change_up(&|s| plate(&[(s, 0.0, 5.0)]), [0.0, 4.0], 40.0).unwrap();
    assert!((c.at - 25.0).abs() < 1e-9, "{c:?}");
    let c = change_up(&|s| plate(&[(s, 0.0, 5.0), (18.0, 0.0, 4.0)]), [0.0, 4.0], 40.0).unwrap();
    assert!((c.at - 9.0).abs() < 1e-9, "{c:?}");
    // a chamfered corner whose short side shrinks to nothing
    let cut = |s: f64| build(&[sketch("F1", "top", &[(0.0, 0.0), (40.0 - s, 0.0), (40.0 - s, 10.0), (30.0, 20.0), (0.0, 20.0)], &[]), extrude("F2", "add", "F1", 10.0)].join(","));
    let short = |s: f64| build(&[sketch("F1", "top", &[(0.0, 0.0), (40.0, 0.0), (40.0, 20.0 - s), (30.0, 20.0), (0.0, 20.0)], &[]), extrude("F2", "add", "F1", 10.0)].join(","));
    assert!(change_up(&cut, [0.0, 1.0], 5.0).is_none());
    let c = change_up(&short, [0.0, 3.0], 30.0).unwrap();
    assert!((c.at - 20.0).abs() < 1e-9 && c.kind == "edge", "{c:?}");
    // a boss whose top reaches the bottom of a bridge above it
    let boss = |s: f64| build(&[sketch("F1", "top", &PLATE, &[]), extrude("F2", "add", "F1", 5.0), sketch("F3", "top", &[(-5.0, -5.0), (5.0, -5.0), (5.0, 5.0), (-5.0, 5.0)], &[]), extrude("F4", "add", "F3", 8.0 + s), sketch("F5", "right", &[(-20.0, 0.0), (20.0, 0.0), (20.0, 30.0), (-20.0, 30.0), (-20.0, 25.0), (3.0, 25.0), (15.0, 25.0), (15.0, 1.0), (-20.0, 1.0)], &[]), extrude("F6", "add", "F5", 3.0)].join(","));
    let c = change_up(&boss, [0.0, 4.0], 40.0).unwrap();
    assert!((c.at - 17.0).abs() < 1e-9, "{c:?}");
    // the samples asked for lie just before and just after it
    let mut p = Path::default();
    let make = |s: f64| plate(&[(s, 0.0, 5.0)]);
    p.add(0.0, make(0.0), "");
    p.add(4.0, make(4.0), "");
    let n = p.need(0.0, 30.0, 4.0);
    assert!(n.iter().any(|s| *s < 25.0 && *s > 24.9) && n.iter().any(|s| *s > 25.0 && *s < 25.1), "{n:?}");
}

#[test]
fn volume_and_area_in_pieces_are_the_same() {
    // (a hole whose size is no polynomial has to be integrated)
    let make = |s: f64| build(&[sketch("F1", "top", &PLATE, &[(0.0, 3.0, 2.0 + s), (15.0, 5.0, 3.0 * (1.0 + s).sqrt())]), extrude("F2", "add", "F1", 10.0)].join(","));
    let path = || {
        let mut p = Path::default();
        [0.0, 0.3, 0.7, 1.0].iter().for_each(|&s| {
            p.add(s, make(s), "");
        });
        p
    };
    let (mut p, mut q) = (path(), path());
    for s in [0.4, 0.6, 0.45] {
        let whole = p.frame(s, true, None, true);
        // the picture alone, then the numbers a face at a time
        let shown = q.frame(s, true, None, false);
        let mut calls = 0;
        loop {
            calls += 1;
            let mut one = true;
            if q.measure(s, &mut || std::mem::take(&mut one)) || calls > 200 {
                break;
            }
        }
        let after = q.frame(s, false, None, true);
        assert!(calls <= 200 && whole.volume == after.volume && whole.area == after.area && whole.proven == after.proven, "{calls}");
        assert!(whole.mesh.unwrap().positions == shown.mesh.unwrap().positions);
    }
}

/// A cone with slanted bores that open its upper rim: the rim is left in short arcs.
const KNOB: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"xz"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":15,"y":0},{"id":"p3","x":12,"y":18},{"id":"p4","x":0,"y":18},{"id":"p5","x":0,"y":0},{"id":"p6","x":0,"y":10}],"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"},{"type":"line","id":"e5","p1":"p5","p2":"p6","construction":true}],"constraints":[]},
        {"type":"revolve","id":"F2","op":"add","sketch":"F1","axis":"e5","angle":360},
        {"type":"plane","id":"F3","mode":"angle","base":{"kind":"std","id":"front"},"axis":{"kind":"axis","point":[0,0,0],"dir":[0,-1,0]},"angle":9.462322208025617},
        {"type":"plane","id":"F4","mode":"offset","base":{"kind":"feature","id":"F3"},"offset":-4.465984809580358},
        {"type":"sketch","id":"F5","plane":{"kind":"feature","id":"F4"},"points":[{"id":"p1","x":0,"y":15.595908857482158}],"entities":[{"type":"circle","id":"e1","c":"p1","r":RADIUS}],"constraints":[]},
        {"type":"extrude","id":"F6","op":"cut","sketch":"F5","end":"blind","depth":22.248287590894655,"flip":true},
        {"type":"cpattern","id":"F7","seeds":["F6"],"axis":{"kind":"axis","axis":"z"},"count":16,"angle":360,"equal":true},
        {"type":"plane","id":"F9","mode":"offset","base":{"kind":"std","id":"front"},"offset":-1},
        {"type":"sketch","id":"F8","plane":{"kind":"feature","id":"F9"},"points":[{"id":"p1","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"p1","r":3}],"constraints":[]},
        {"type":"extrude","id":"F10","op":"cut","sketch":"F8","end":"blind","depth":13,"flip":true}"#;

#[test]
fn an_arc_whose_ends_pass_each_other_is_no_panic() {
    let make = |s: f64| build(&KNOB.replace("RADIUS", &format!("{}", 1.2100000000000002 + (2.2 - 1.2100000000000002) * s)));
    let mut p = Path::default();
    for s in [0.0, 0.3125, 0.625, 1.0] {
        p.add(s, make(s), "");
    }
    // (past the samples too: there the arcs shrink to nothing and turn over)
    for k in 0..=200 {
        let s = if k == 0 { 6.584035657567654e-11 } else { -2.0 + 0.025 * k as f64 };
        let f = p.frame(s, true, None, true);
        assert!(!f.proven || (0.0..=1.0).contains(&s), "{s}");
    }
}

#[test]
fn a_sample_without_its_surface_bodies_is_not_proven() {
    let make = |s: f64| build(&[sketch("F1", "top", &PLATE, &[(s, 0.0, 5.0)]), extrude("F2", "add", "F1", 10.0)].join(","));
    let mut p = Path::default();
    p.add(0.0, make(0.0), "sheets;");
    p.add(4.0, make(4.0), "");
    let (f, g) = (p.frame(0.0, false, None, false), p.frame(4.0, false, None, false));
    assert!(!f.proven && f.why == Some("surface bodies are not blended") && g.proven);
}

/// An outline of 1,500 points turned nearly half round: between the two samples it folds over itself and falls together into thousands
/// of nearly equal points. The picture is asked for at once.
#[test]
fn an_outline_that_folds_over_itself_takes_no_more_than_a_frame() {
    let n = 1500;
    let make = |turn: f64, waves: f64| {
        let p: Vec<(f64, f64)> = (0..n).map(|i| {
            let t = i as f64 / n as f64 * std::f64::consts::TAU;
            let r = 30.0 + 2.0 * (waves * t).sin();
            (r * (t + turn).cos(), r * (t + turn).sin())
        }).collect();
        build(&[sketch("F1", "top", &p, &[]), extrude("F2", "add", "F1", 10.0)].join(","))
    };
    let mut p = Path::default();
    p.add(0.0, make(0.0, 7.0), "");
    p.add(1.0, make(3.1415926, 40.0), "");
    let mut held = 0;
    for s in [0.5, 0.5 + 1e-9, 0.4999, 0.45, 0.3, 0.7, 0.501, 0.5000001] {
        let t = std::time::Instant::now();
        let f = p.frame(s, true, None, false);
        let ms = t.elapsed().as_millis();
        println!("{s} {ms} ms, picture {}, {:?}", f.mesh.is_some(), f.why);
        assert!(!f.proven && ms < 1000, "{s}: {ms} ms, {:?}", f.why);
        held += f.mesh.is_none() as usize;
    }
    assert!(held > 0);
}

#[test]
fn a_wall_moves_along_a_hole_cut_through_everything() {
    // the slanted wall moves over a hole whose tool is as long as the part is large: its axis begins elsewhere at every sample
    let make = |s: f64| {
        let wall = [(-30.0, -20.0), (10.0 + 14.0 * s, -20.0), (4.0 + 14.0 * s, 20.0), (-30.0, 20.0)];
        build(&[sketch("F1", "top", &wall, &[]), extrude("F2", "add", "F1", 10.0), sketch("F3", "top", &[], &[(15.0, 0.0, 14.0)]), extrude("F4", "cut", "F3", 10.0)].join(","))
    };
    let axis = |s: f64| { let b = make(s); let f = b.face_ids().find_map(|f| if let ck_geom::surface::Surface::Cylinder { frame, .. } = &b.face(f).surface { Some(frame.o.dot(frame.z)) } else { None }); f.unwrap() };
    assert!((axis(0.0) + axis(1.0) - 2.0 * axis(0.5)).abs() > 1e-3, "the tool is as long everywhere");
    let mut p = drag(&make, 4);
    assert_eq!(compare(&mut p, &make, &AT), AT.len());
}

#[test]
fn a_fillet_rolls_between_a_flat_and_a_round_face() {
    // a slot of moving width in a round bar: the fillet along its lip keeps one radius from the bar and from the slot's wall
    let make = |s: f64| {
        let w = 5.0 + 6.0 * s;
        let lip = (20.0f64 * 20.0 - w * w).sqrt();
        let slot = [(-w, 5.0), (w, 5.0), (w, 30.0), (-w, 30.0)];
        let round = format!(r#"{{"type":"fillet","id":"F5","radius":1.5,"edges":[{{"faces":["F2.S.k0","F4.S.e1"],"at":[{w},{lip},0]}}]}}"#);
        build(&[sketch("F1", "front", &[], &[(0.0, 0.0, 20.0)]), extrude("F2", "add", "F1", 12.0), sketch("F3", "front", &slot, &[]), extrude("F4", "cut", "F3", 40.0), round].join(","))
    };
    assert_eq!(make(0.3).face_ids().filter(|&f| matches!(make(0.3).face(f).surface, ck_geom::surface::Surface::Cylinder { .. })).count(), 2);
    let mut p = drag(&make, 4);
    assert_eq!(compare(&mut p, &make, &AT), AT.len());
}

#[test]
fn the_third_sample_is_asked_for_off_the_middle() {
    let make = |s: f64| leaning(4.0 + 8.0 * s);
    let mut p = Path::default();
    p.add(0.5, make(0.5), "");
    p.add(0.9, make(0.9), "");
    let next = p.need(0.0, 1.0, 0.6).into_iter().find(|s| *s > 0.61 && *s < 0.89).unwrap();
    p.add(next, make(next), "");
    // (in the middle of the two it would lie evenly, and nothing would be proven)
    assert_eq!([0.55, 0.64, 0.8].into_iter().filter(|s| p.frame(*s, false, None, true).proven).count(), 3, "sampled at {next}");
}

#[test]
fn a_sample_on_top_of_another_adds_nothing() {
    // (a real drag stopped twice at one place, 3e-10 mm apart: the volume in between was 4e-6 off, and proven)
    let make = |s: f64| leaning(30.0 * s - 4.0);
    let at: Vec<f64> = (0..40).map(|i| (i as f64 + 0.3) / 40.0).collect();
    for close in [1e-10, 3e-10, 1e-9, 1e-8] {
        for pair in [0.2, 0.41, 0.6] {
            let mut p = Path::default();
            for s in [0.0, pair, pair + close, 0.75, 1.0] {
                p.add(s, make(s), "");
            }
            assert_eq!(p.samples().len(), 4);
            // (it was built there: that place is still answered for sure)
            assert!(p.frame(pair + close, false, None, true).proven);
            compare(&mut p, &make, &at);
        }
    }
}

#[test]
fn a_cluster_of_samples_is_not_carried_far() {
    // (a slow start: ten samples within 0.9 of the first, the next one 12 away; a polynomial through six of the ten and that one
    // multiplies their last digits by a million in between)
    let make = |s: f64| leaning(1.1 * s - 4.0);
    let mut p = Path::default();
    for i in 0..10 {
        let s = 0.9 * (i as f64 + 0.3 * (i as f64 * 1.7).sin()) / 9.0;
        p.add(s, make(s), "");
    }
    p.add(12.9, make(12.9), "");
    let mut far = 0f64;
    let mut n = 0;
    for i in 0..60 {
        let s = 0.95 + 11.9 * (i as f64 + 0.5) / 60.0;
        let f = p.frame(s, false, None, true);
        if !f.proven {
            continue;
        }
        n += 1;
        let (real, b) = (make(s), f.body.unwrap());
        far = b.vertex_ids().map(|v| real.vertex_ids().map(|w| (b.vertex(v).p - real.vertex(w).p).len()).fold(f64::INFINITY, f64::min)).fold(far, f64::max);
        far = far.max((f.volume / ck_topo::mass::mass_props(&real).volume - 1.0).abs());
    }
    assert!(far < 1e-9 && n > 50, "{n} proven, off by {far:e}");
}
