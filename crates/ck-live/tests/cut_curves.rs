//! Curves that a rebuild cuts in two at a place of its own choosing.
mod part;
use ck_geom::curve::Curve;
use ck_live::Path;
use ck_topo::body::{Body, EdgeId};
use part::*;
use std::rc::Rc;

/// A ring with a cross bore square to `plane`, its rims cut at the share `at` of their length.
fn ring(plane: &str, s: f64, at: f64) -> Rc<Body> {
    let bore = if plane == "top" { (0.4, -9.0 - 3.0 * s) } else { (-9.0 - 3.0 * s, 0.4) };
    let b = build(&[sketch("F1", "front", &[], &[(0.0, 0.0, 11.5), (0.0, 0.0, 6.5)]), extrude("F2", "add", "F1", 20.0), sketch("F3", plane, &[], &[(bore.0, bore.1, 1.5)]), extrude("F4", "cut", "F3", 40.0)].join(","));
    let mut b = (*b).clone();
    let rims: Vec<EdgeId> = b.edge_ids().filter(|&e| matches!(b.edge(e).curve, Curve::BSpline(_))).collect();
    assert!(!rims.is_empty());
    for e in rims {
        let ed = b.edge(e);
        let t = ed.t0 + (ed.t1 - ed.t0) * at;
        ck_topo::edit::split_edge(&mut b, e, t);
    }
    Rc::new(b)
}

fn path(plane: &str) -> Path {
    let mut p = Path::default();
    for (s, at) in [(0.0, 0.31), (0.25, 0.62), (0.5, 0.44), (0.75, 0.7), (1.0, 0.35)] {
        p.add(s, ring(plane, s, at), "");
    }
    p
}

#[test]
fn a_rim_is_the_same_wherever_it_is_cut() {
    let mut p = path("right");
    for s in [0.1, 0.33, 0.6, 0.9] {
        let f = p.frame(s, true, None, true);
        assert!(f.proven, "at {s}: {:?} {:e}", f.why, f.err);
        let m = ck_topo::mass::mass_props(&ring("right", s, 0.5));
        assert!((f.volume - m.volume).abs() < 1e-6 * m.volume && (f.area - m.area).abs() < 1e-6 * m.area, "at {s}");
        assert_eq!(f.mesh.unwrap().folded, 0);
        // both pieces end at the corner between them, to the bit, and their curves too
        let b = f.body.unwrap();
        for e in b.edge_ids().filter(|&e| matches!(b.edge(e).curve, Curve::BSpline(_))) {
            assert!(ck_live::check::edge_slack(&b, e) < 1e-6);
        }
    }
}

#[test]
fn pieces_that_tie_are_not_named_by_a_frame() {
    // the two halves of a bore along y lie equally far along x: which is ~1 hangs on where their rims are cut
    let mut p = path("top");
    let f = p.frame(0.33, true, None, true);
    assert!(!f.proven && f.why == Some("two faces may swap their names"), "{:?}", f.why);
}
