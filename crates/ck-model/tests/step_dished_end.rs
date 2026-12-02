//! A dished end through STEP: a face of a surface of revolution bounded by one loop round the axis, reaching the axis
//! where its profile ends on it. The STEP reader joins such a boundary to the pole with a seam for spheres and cones;
//! a spun spline was left out ("single boundary winding a revolution surface") and its body read back open.
//! The body is a tiny synthetic part built through the SolidWorks reader's public entry (`ck_sldprt::build::build` on a
//! hand-made `Ir`; no file is involved): the parabola z = h (1 - (r/R)^2), R = 20 mm, h = 6 mm, spun about the axis and
//! closed by a disc.
use ck_sldprt::build::build;
use ck_sldprt::ir::*;
use ck_sldprt::Limits;
use std::f64::consts::PI;

fn dished_end(flip: bool) -> ck_topo::body::Body {
    let (r, h) = (0.020, 0.006);
    let surfaces = vec![
        IrSurfaceNode { id: 1, geom: IrSurface::Spun { profile: Some(0), base: [0.0, 0.0, 0.1], axis: [0.0, 0.0, 1.0] }, sense_plus: true },
        IrSurfaceNode { id: 2, geom: IrSurface::Plane { o: [0.0; 3], n: [0.0, 0.0, -1.0], x: [1.0, 0.0, 0.0] }, sense_plus: true },
    ];
    let mut ctrl = vec![vec![r, 0.0, 0.0], vec![0.5 * r, 0.0, h], vec![0.0, 0.0, h]];
    if flip {
        ctrl.reverse();
    }
    let prof = NurbsCurveIr { degree: 2, dim: 3, ctrl, weights: None, knots: vec![0.0, 0.0, 0.0, 0.7, 0.7, 0.7], periodic: false, closed: false };
    let curves = vec![
        IrCurveNode { id: 10, geom: IrCurve::BCurve(prof), sense_plus: true },
        IrCurveNode { id: 11, geom: IrCurve::Circle { c: [0.0; 3], n: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0], r }, sense_plus: true },
    ];
    let vertices = vec![IrVertex { id: 20, p: [0.6 * r, 0.8 * r, 0.0], tol: None }, IrVertex { id: 21, p: [-r, 0.0, 0.0], tol: None }, IrVertex { id: 22, p: [0.0, 0.0, h], tol: None }];
    let edge = |id: i64, s: usize, e: usize| IrEdge { id, curve: Some(1), start: Some(s), end: Some(e), fin_curve: None, tol: None };
    let edges = vec![edge(30, 0, 1), edge(31, 1, 0)];
    let lp = |id: i64, fins: &[(usize, bool)]| IrLoop { id, fins: fins.iter().map(|&(edge, forward)| IrFin { edge, forward }).collect(), vertex: None };
    let faces = vec![
        IrFace { id: 40, surface: Some(0), same_sense: flip, loops: vec![lp(50, &[(0, true), (1, true)]), IrLoop { id: 52, fins: vec![], vertex: Some(2) }], back: false, colour: None, sw_id: None, sw_ids: vec![] },
        IrFace { id: 41, surface: Some(1), same_sense: true, loops: vec![lp(51, &[(1, false), (0, false)])], back: false, colour: None, sw_id: None, sw_ids: vec![] },
    ];
    let body = IrBody { id: 70, kind: BodyKind::Solid, regions: vec![IrRegion { solid: true, shells: vec![IrShell { id: 60, faces }] }], density: None, last_feature: None };
    let ir = Ir { schema: "test".into(), bodies: vec![body], surfaces, curves, vertices, edges, notes: vec![], import_sheets: false };
    let built = build(&[&ir], &Limits::default()).unwrap();
    assert!(built.parts[0].refused.is_empty(), "refused: {:?}", built.parts[0].refused);
    built.body
}

#[test]
fn a_dished_end_reads_back_from_step_as_the_same_solid() {
    for flip in [false, true] {
        let b = dished_end(flip);
        let v0 = ck_topo::mass::mass_props(&b).volume;
        let exact = 0.5 * PI * 20.0 * 20.0 * 6.0;
        assert!((v0 - exact).abs() < 1e-5 * exact, "flip {flip}: body {v0} against {exact}");
        let text = ck_io::step::write_step(&b, "end", &ck_io::step::StepOpts { unix_ms: 0.0 });
        let r = ck_io::step::read_step(&text).unwrap();
        assert!(r.parts.iter().all(|p| p.refused.is_empty() && p.error.is_none()), "flip {flip}: left out {:?}", r.parts.iter().flat_map(|p| p.refused.iter().map(|e| e.message.clone())).collect::<Vec<_>>());
        assert_eq!(r.body.num_faces(), b.num_faces(), "flip {flip}");
        let v1 = ck_topo::mass::mass_props(&r.body).volume;
        assert!((v1 - v0).abs() < 1e-6 * v0, "flip {flip}: volume {v0} -> {v1}");
        let issues = ck_check::validate(&r.body, 1e-6);
        assert!(issues.is_empty(), "flip {flip}: {issues:?}");
        let ro = ck_model::features::import_step::read_parts("F1", &text, true).unwrap();
        assert!(ro.sorted.surfaces.is_empty() && ro.sorted.solid.num_faces() == b.num_faces(), "flip {flip}: importStep gives {} surface bodies", ro.sorted.surfaces.len());
    }
}
