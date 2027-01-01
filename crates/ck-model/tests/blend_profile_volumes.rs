//! The mass of a block with one or two edges rounded to a conic or a curvature-continuous profile is the area of its end
//! section times its length, to rounding: the round's faces stop where the end faces' edges run, not a hair beside them (they
//! were some 1e-9 of the volume off, which the gate's reference listed as our conic being "slightly off").

use ck_geom::Vec3;
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

/// A 40 x 10 x 20 block (x 0..40, z -20..0) with `extra` as the members of its fillet F3.
fn block(extra: &str) -> Body {
    let feats = [
        r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":40,"y":0},{"id":"p3","x":40,"y":20},{"id":"p4","x":0,"y":20}],"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]}"#.to_string(),
        r#"{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#.to_string(),
        format!(r#"{{"type":"fillet","id":"F3","radius":2,{extra}}}"#),
    ];
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, feats.join(","))).unwrap();
    let mut br = Brep::new();
    let r = regen::regen(&part, &RegenOpts::default(), &mut br);
    assert!(r.errors.is_empty(), "{extra}: {:?}", r.errors.iter().map(|e| (&e.feature, &e.error.code)).collect::<Vec<_>>());
    let b = br.body.unwrap();
    assert!(ck_check::validate(&b, 1e-6).is_empty(), "{extra}: {:?}", ck_check::validate(&b, 1e-6));
    b
}

const GAUSS: [(f64, f64); 5] = [
    (-0.906_179_845_938_664, 0.236_926_885_056_189_1),
    (-0.538_469_310_105_683_1, 0.478_628_670_499_366_5),
    (0.0, 0.568_888_888_888_888_9),
    (0.538_469_310_105_683_1, 0.478_628_670_499_366_5),
    (0.906_179_845_938_664, 0.236_926_885_056_189_1),
];

/// The area of the block's end face at x = `x`, round its edges: a Gauss rule on 400 pieces of every edge.
fn section(b: &Body, x: f64) -> f64 {
    let on_end = |p: Vec3| (p.x - x).abs() < 1e-7;
    let f = b.face_ids().find(|&f| b.face(f).loops.iter().flat_map(|&l| b.lp(l).coedges.iter()).all(|&c| on_end(b.edge_mid(b.coedge(c).edge)))).expect("an end face");
    let mut sum = 0.0;
    for &l in &b.face(f).loops {
        for &c in &b.lp(l).coedges {
            let (ta, tb) = b.coedge_params(c);
            let curve = &b.edge(b.coedge(c).edge).curve;
            for i in 0..400 {
                let (s, h) = (ta + (tb - ta) * (i as f64 + 0.5) / 400.0, (tb - ta) / 800.0);
                for (g, w) in GAUSS {
                    let t = s + h * g;
                    let (p, d) = (curve.eval(t), curve.deriv(t));
                    sum += 0.5 * (p.y * d.z - p.z * d.y) * w * h;
                }
            }
        }
    }
    sum.abs()
}

/// What a conic round of radius `r` and `rho` takes off a right corner: the area between the corner and the curve
/// `(1-t)^2 (r, 0) + 2 w t (1-t) (0, 0) + t^2 (0, r)` over its weight, w = rho / (1 - rho).
fn conic_corner(r: f64, rho: f64) -> f64 {
    let w = rho / (1.0 - rho);
    let at = |t: f64| {
        let d = (1.0 - t).powi(2) + 2.0 * w * t * (1.0 - t) + t * t;
        (r * (1.0 - t).powi(2) / d, r * t * t / d)
    };
    let slope = |t: f64| {
        let (d, dd) = ((1.0 - t).powi(2) + 2.0 * w * t * (1.0 - t) + t * t, 2.0 * (w - 1.0) * (1.0 - 2.0 * t));
        (r * (-2.0 * (1.0 - t) * d - (1.0 - t).powi(2) * dd) / (d * d), r * (2.0 * t * d - t * t * dd) / (d * d))
    };
    let mut sum = 0.0;
    for i in 0..400 {
        for (g, k) in GAUSS {
            let t = (i as f64 + 0.5 + 0.5 * g) / 400.0;
            let ((x, y), (dx, dy)) = (at(t), slope(t));
            sum += 0.5 * (x * dy - y * dx) * k / 800.0;
        }
    }
    sum
}

const ONE: &str = r#""edges":[{"faces":["F2.C1","F2.S.e1"],"at":[20,10,0]}]"#;
const TWO: &str = r#""edges":[{"faces":["F2.C1","F2.S.e1"],"at":[20,10,0]},{"faces":["F2.C1","F2.S.e3"],"at":[20,10,-20]}]"#;

#[test]
fn a_conic_round_takes_the_area_of_its_conic() {
    for (edges, n) in [(ONE, 1.0), (TWO, 2.0)] {
        for rho in [0.3, 0.5, 0.6] {
            let b = block(&format!(r#""profile":"conic","rho":{rho},{edges}"#));
            let (v, want) = (ck_topo::mass::mass_props(&b).volume, 8000.0 - n * 40.0 * conic_corner(2.0, rho));
            println!("conic {rho} x{n}: {v} vs {want}: {:.1e}", (v - want) / want);
            assert!((v - want).abs() < 1e-11 * want, "rho {rho}, {n} edge(s): {v} vs {want}");
        }
    }
}

#[test]
fn a_curvature_round_has_the_volume_of_its_own_section() {
    for (edges, n) in [(ONE, 1), (TWO, 2)] {
        for shape in [0.5, 1.0] {
            let b = block(&format!(r#""profile":"curvature","shape":{shape},{edges}"#));
            let v = ck_topo::mass::mass_props(&b).volume;
            for x in [0.0, 40.0] {
                let want = 40.0 * section(&b, x);
                println!("curvature {shape} x{n} at {x}: {v} vs {want}: {:.1e}", (v - want) / want);
                assert!((v - want).abs() < 1e-11 * want, "shape {shape}, {n} edge(s), end {x}: {v} vs {want}");
            }
        }
    }
}
