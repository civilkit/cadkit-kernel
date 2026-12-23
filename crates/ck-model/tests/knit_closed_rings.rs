//! `knit` of sheets that meet along closed rings. A ring's two ends are one point, so its direction comes from the
//! curve: taken from the ends it always read "reversed", and solids came out with a fraction of their volume and no
//! error. Also: a solid knit is measured against its display mesh before it is returned.
mod solids_common;
use solids_common::*;

/// A sleeve of radii 5 and 7 from z = 2 to 8: the bore a rational B-spline patch, two flat annuli, the outer cylinder.
const SLEEVE: &str = r#"
{"type":"surfacePatch","id":"F1","degreeU":2,"degreeV":1,"knotsU":[0,0,0,0.25,0.25,0.5,0.5,0.75,0.75,1,1,1],"knotsV":[0,0,1,1],"points":[[[0,5,2],[0,5,8]],[[-5,5,2],[-5,5,8]],[[-5,0,2],[-5,0,8]],[[-5,-5,2],[-5,-5,8]],[[0,-5,2],[0,-5,8]],[[5,-5,2],[5,-5,8]],[[5,0,2],[5,0,8]],[[5,5,2],[5,5,8]],[[0,5,2],[0,5,8]]],"weights":[[1,1],[0.707106781186548,0.707106781186548],[1,1],[0.707106781186548,0.707106781186548],[1,1],[0.707106781186548,0.707106781186548],[1,1],[0.707106781186548,0.707106781186548],[1,1]]},
{"type":"plane","id":"P2","mode":"frame","origin":[0,0,2],"xDir":[0,1,0],"yDir":[-1,0,0]},
{"type":"plane","id":"P8","mode":"frame","origin":[0,0,8],"xDir":[0,1,0],"yDir":[-1,0,0]},
{"type":"sketch","id":"F2","plane":{"kind":"feature","id":"P2"},"points":[{"id":"c0","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c0","r":7},{"type":"circle","id":"e2","c":"c0","r":5}],"constraints":[]},
{"type":"sketch","id":"F3","plane":{"kind":"feature","id":"P8"},"points":[{"id":"c0","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c0","r":7},{"type":"circle","id":"e2","c":"c0","r":5}],"constraints":[]},
{"type":"surfacePlanar","id":"F4","sketch":"F2"},
{"type":"surfacePlanar","id":"F5","sketch":"F3"},
{"type":"sketch","id":"F6","plane":{"kind":"feature","id":"P2"},"points":[{"id":"c0","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c0","r":7}],"constraints":[]},
{"type":"surfaceExtrude","id":"F7","sketch":"F6","end":"blind","depth":6},
{"type":"knit","id":"F8","surfaces":["F1","F4","F5","F7"],"solid":true}
"#;

/// The handle of the Utah teapot (Newell's public control points) as two bicubic patches, closed by a flat cap at
/// each end.
const HANDLE: &str = r#"
{"type":"surfacePatch","id":"hu","degree":3,"points":[[[-1.6,0.0,2.025],[-1.6,-0.3,2.025],[-1.5,-0.3,2.25],[-1.5,0.0,2.25],[-1.5,0.3,2.25],[-1.6,0.3,2.025],[-1.6,0.0,2.025]],[[-2.3,0.0,2.025],[-2.3,-0.3,2.025],[-2.5,-0.3,2.25],[-2.5,0.0,2.25],[-2.5,0.3,2.25],[-2.3,0.3,2.025],[-2.3,0.0,2.025]],[[-2.7,0.0,2.025],[-2.7,-0.3,2.025],[-3.0,-0.3,2.25],[-3.0,0.0,2.25],[-3.0,0.3,2.25],[-2.7,0.3,2.025],[-2.7,0.0,2.025]],[[-2.7,0.0,1.8],[-2.7,-0.3,1.8],[-3.0,-0.3,1.8],[-3.0,0.0,1.8],[-3.0,0.3,1.8],[-2.7,0.3,1.8],[-2.7,0.0,1.8]]],"knotsV":[0,0,0,0,0.5,0.5,0.5,1,1,1,1]},
{"type":"surfacePatch","id":"hl","degree":3,"points":[[[-2.7,0.0,1.8],[-2.7,-0.3,1.8],[-3.0,-0.3,1.8],[-3.0,0.0,1.8],[-3.0,0.3,1.8],[-2.7,0.3,1.8],[-2.7,0.0,1.8]],[[-2.7,0.0,1.575],[-2.7,-0.3,1.575],[-3.0,-0.3,1.35],[-3.0,0.0,1.35],[-3.0,0.3,1.35],[-2.7,0.3,1.575],[-2.7,0.0,1.575]],[[-2.5,0.0,1.125],[-2.5,-0.3,1.125],[-2.65,-0.3,0.9375],[-2.65,0.0,0.9375],[-2.65,0.3,0.9375],[-2.5,0.3,1.125],[-2.5,0.0,1.125]],[[-2.0,0.0,0.9],[-2.0,-0.3,0.9],[-1.9,-0.3,0.6],[-1.9,0.0,0.6],[-1.9,0.3,0.6],[-2.0,0.3,0.9],[-2.0,0.0,0.9]]],"knotsV":[0,0,0,0,0.5,0.5,0.5,1,1,1,1]},
{"type":"plane","id":"PC5","mode":"frame","origin":[-1.6,0.0,2.025],"xDir":[0.4061384660534478,0.0,0.913811548620257],"yDir":[0,1,0]},
{"type":"sketch","id":"SC5","plane":{"kind":"feature","id":"PC5"},"points":[{"id":"p0","x":0.0,"y":0.0},{"id":"p1","x":0.0,"y":-0.3},{"id":"p2","x":0.24622144504490273,"y":-0.3},{"id":"p3","x":0.24622144504490273,"y":0.0},{"id":"p4","x":0.24622144504490273,"y":0.3},{"id":"p5","x":0.0,"y":0.3}],"entities":[{"type":"cvspline","id":"e1","pts":["p0","p1","p2","p3","p4","p5","p0"],"degree":3,"knots":[0,0,0,0,0.5,0.5,0.5,1,1,1,1]}],"constraints":[]},
{"type":"surfacePlanar","id":"C5","sketch":"SC5"},
{"type":"plane","id":"PC6","mode":"frame","origin":[-2.0,0.0,0.9],"xDir":[0.31622776601683816,0.0,-0.9486832980505138],"yDir":[0,1,0]},
{"type":"sketch","id":"SC6","plane":{"kind":"feature","id":"PC6"},"points":[{"id":"p0","x":0.0,"y":0.0},{"id":"p1","x":0.0,"y":-0.3},{"id":"p2","x":0.316227766016838,"y":-0.3},{"id":"p3","x":0.316227766016838,"y":0.0},{"id":"p4","x":0.316227766016838,"y":0.3},{"id":"p5","x":0.0,"y":0.3}],"entities":[{"type":"cvspline","id":"e1","pts":["p0","p1","p2","p3","p4","p5","p0"],"degree":3,"knots":[0,0,0,0,0.5,0.5,0.5,1,1,1,1]}],"constraints":[]},
{"type":"surfacePlanar","id":"C6","sketch":"SC6"},
{"type":"knit","id":"KH","surfaces":["hu","hl","C5","C6"],"solid":true}
"#;

#[test]
fn a_sleeve_knitted_round_closed_rings_has_its_volume() {
    let r = run(SLEEVE);
    assert!(r.errors.is_empty() && r.valid.is_empty(), "{:?} {:?}", r.errors, r.valid);
    let want = std::f64::consts::PI * (49.0 - 25.0) * 6.0;
    assert!(near(r.vol, want, 1e-6), "{} vs {want}", r.vol);
}

#[test]
fn the_teapot_handle_knits_to_its_volume() {
    // by Gauss quadrature of the two patches and the two caps, outside the kernel
    let want = 0.26298;
    let r = run(HANDLE);
    assert!(r.errors.is_empty() && r.valid.is_empty(), "{:?} {:?}", r.errors, r.valid);
    assert!(near(r.vol, want, 1e-4), "{} vs {want}", r.vol);
}
