//! The mass memos must tell apart faces that differ only in their parameter curves: a wrongly read face otherwise leaves
//! its figures to the next body of the same shape, and takes them from a sound one.
use ck_geom::{curve2::Curve2, surface::Surface, Vec2};
use ck_topo::body::{Body, FaceId};
use ck_topo::mass::{face_volume_memo, mass_props};

/// (volume from the moments table, volume from the face-volume table)
fn figures(b: &Body) -> (f64, f64) {
    let faces: Vec<FaceId> = b.face_ids().collect();
    (mass_props(b).volume, faces.iter().map(|&f| face_volume_memo(b, f, false).0).sum())
}

/// On a thread of its own, so with empty tables.
fn alone(b: &Body) -> (f64, f64) {
    std::thread::scope(|s| s.spawn(|| figures(b)).join().unwrap())
}

#[test]
fn faces_that_differ_in_a_pcurve_do_not_share_memoised_figures() {
    let good = ck_io::step::read::read_step(include_str!("golden/cyl.step")).unwrap().body;
    // the curved face's region halved in the parameter plane, its edges as they are
    let mut bad = good.clone();
    let f = bad.face_ids().find(|&f| matches!(bad.face(f).surface, Surface::Cylinder { .. })).unwrap();
    for l in bad.face(f).loops.clone() {
        for c in bad.lp(l).coedges.clone() {
            let (a, b) = bad.coedge_params(c);
            let pc = bad.coedge(c).pcurve.clone().expect("pcurve");
            let half = |t: f64| Vec2::new(0.5 * pc.eval(t).x, pc.eval(t).y);
            let d = (half(b) - half(a)) * (1.0 / (b - a));
            bad.coedges[c.idx()].pcurve = Some(Curve2::Line { o: half(a) - d * a, d });
        }
    }
    let (g, w) = (alone(&good), alone(&bad));
    assert!((g.0 - w.0).abs() > 0.1 * g.0 && (g.1 - w.1).abs() > 0.1 * g.0, "the changed pcurves change the figures: {g:?} {w:?}");
    assert_eq!(figures(&good), g);
    assert_eq!(figures(&bad), w, "after the good body");
    assert_eq!(figures(&good), g, "after the bad body");
}
