//! A wall extruded from a sketch whose spline passes through a point at height 80 and overshoots it by 0.14 (an
//! interpolating spline past a sharp turn), intersected with a prism whose end plane sits at height depth/2. At depth 160
//! the end plane runs exactly through that sketch point: the plane-by-spline-wall intersection used to give up there (a
//! sample on the plane read as a touch) and the march that replaced it found only one of the two lines, so the small cap
//! above the plane was left with open edges (`booleanFailed`). Depths 159, 160, 161 and 170 must all build a valid solid
//! whose volume equals an independent computation from the two operands' outlines, and whose top is the lower of the end
//! plane and the overshoot's top.
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;

const WALL: &str = r#"{"type":"sketch","id":"S1","plane":{"kind":"std","id":"front"},"points":[{"id":"O","x":0,"y":0,"fixed":true},
 {"id":"p1","x":17.72,"y":-80},{"id":"p2","x":17.72,"y":5},{"id":"p3","x":15,"y":40},{"id":"p4","x":10,"y":65},{"id":"p5","x":7.5,"y":80},
 {"id":"p6","x":-2,"y":60},{"id":"p7","x":-10,"y":30},{"id":"p8","x":-17,"y":0},{"id":"p9","x":-19.955,"y":-65},{"id":"p10","x":-12,"y":-68},
 {"id":"p11","x":-4,"y":-73},{"id":"p12","x":-4,"y":-80}],
 "entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"spline","id":"e2","pts":["p2","p3","p4","p5","p6","p7","p8","p9"]},
 {"type":"spline","id":"e3","pts":["p9","p10","p11","p12"]},{"type":"line","id":"e4","p1":"p12","p2":"p1"}],"constraints":[]},
 {"type":"extrude","id":"E1","op":"newBody","body":"wall","sketch":"S1","end":"blind","depth":"=3"}"#;

fn tool(depth: f64) -> String {
    format!(
        r#"{{"type":"plane","id":"P1","mode":"offset","base":{{"kind":"std","id":"top"}},"offset":"=0","visible":false,"flip":true}},
 {{"type":"sketch","id":"S2","plane":{{"kind":"feature","id":"P1"}},"points":[{{"id":"O","x":0,"y":0,"fixed":true}},
 {{"id":"q1","x":19.955,"y":-1.5}},{{"id":"q2","x":1.3,"y":-3}},{{"id":"q3","x":-39.91,"y":-3}},{{"id":"q4","x":-39.91,"y":0}},{{"id":"q5","x":1.3,"y":0}}],
 "entities":[{{"type":"line","id":"f1","p1":"q1","p2":"q2"}},{{"type":"line","id":"f2","p1":"q2","p2":"q3"}},{{"type":"line","id":"f3","p1":"q3","p2":"q4"}},
 {{"type":"line","id":"f4","p1":"q4","p2":"q5"}},{{"type":"line","id":"f5","p1":"q5","p2":"q1"}}],"constraints":[]}},
 {{"type":"extrude","id":"E2","op":"newBody","body":"tool","sketch":"S2","end":"mid","depth":"={depth}"}}"#
    )
}

fn regen(features: &str) -> (Brep, Vec<String>) {
    let src = format!(r#"{{"format":"ck-part","version":1,"upAxis":"z","features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut brep = Brep::new();
    let opts = RegenOpts::from_json(Some(&ck_json::parse(r#"{"solveSketches":true}"#).unwrap()));
    let r = regen::regen(&part, &opts, &mut brep);
    let errs = r.errors.iter().map(|e| format!("{} {} {:?}", e.feature, e.error.code, e.error.params)).collect();
    (brep, errs)
}

fn c(v: ck_core::linalg::Vec3, a: usize) -> f64 {
    [v.x, v.y, v.z][a]
}

/// Polyline segments, in world coordinates `(i, j)`, of the edges of the planar face of `b` whose normal is along axis
/// `k` and that lies farthest along it.
fn outline(b: &Body, k: usize, i: usize, j: usize, n: usize) -> Vec<[(f64, f64); 2]> {
    let face = b
        .face_ids()
        .filter(|&f| matches!(&b.face(f).surface, ck_geom::surface::Surface::Plane { frame } if c(frame.z, k).abs() > 1.0 - 1e-12))
        .max_by(|&f, &g| {
            let h = |f| match &b.face(f).surface {
                ck_geom::surface::Surface::Plane { frame } => c(frame.o, k),
                _ => unreachable!(),
            };
            h(f).total_cmp(&h(g))
        })
        .expect("a planar cap");
    let mut segs = vec![];
    for e in b.face_edges(face) {
        let ed = b.edge(e);
        let p: Vec<(f64, f64)> = (0..=n)
            .map(|s| {
                let q = ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * s as f64 / n as f64);
                (c(q, i), c(q, j))
            })
            .collect();
        segs.extend(p.windows(2).map(|w| [w[0], w[1]]));
    }
    segs
}

/// Length of the part of the line `first coordinate = u` inside the outline `segs`, clipped to `[lo, hi]` in the
/// second coordinate.
fn chord(segs: &[[(f64, f64); 2]], u: f64, lo: f64, hi: f64) -> f64 {
    let mut xs: Vec<f64> = segs
        .iter()
        .filter(|&[a, b]| ((a.0 < u) != (b.0 < u))).map(|[a, b]| a.1 + (b.1 - a.1) * (u - a.0) / (b.0 - a.0))
        .collect();
    xs.sort_by(f64::total_cmp);
    xs.chunks(2).filter(|w| w.len() == 2).map(|w| (w[1].min(hi) - w[0].max(lo)).max(0.0)).sum()
}

#[test]
fn intersect_with_an_end_plane_through_a_spline_point() {
    let (wall, errs) = regen(WALL);
    assert!(errs.is_empty(), "{errs:?}");
    let wall = wall.body.unwrap();
    // the wall is extruded along its thin axis `kw`; the tool along `kt`, the third axis; both sketches share world x
    let (wlo, whi) = wall.bbox();
    let kw = (1..3).find(|&k| (c(whi, k) - c(wlo, k) - 3.0).abs() < 1e-3).expect("a 3 mm thick wall");
    let kt = 3 - kw;
    // the wall's range along kw, from its two planar caps
    let caps: Vec<f64> = wall
        .face_ids()
        .filter_map(|f| match &wall.face(f).surface {
            ck_geom::surface::Surface::Plane { frame } if c(frame.z, kw).abs() > 1.0 - 1e-12 => Some(c(frame.o, kw)),
            _ => None,
        })
        .collect();
    let (wl, wh) = (caps.iter().cloned().fold(f64::INFINITY, f64::min), caps.iter().cloned().fold(f64::NEG_INFINITY, f64::max));
    assert!((wh - wl - 3.0).abs() < 1e-9, "{caps:?}");
    // (x, along the tool), at two densities: an inscribed polyline misses area in proportion to 1/n^2, so the volume is
    // extrapolated from the two (Richardson)
    let wall_outline = outline(&wall, kw, 0, kt, 2000);
    let wall_fine = outline(&wall, kw, 0, kt, 4000);
    let top = wall_outline.iter().flat_map(|s| [s[0].1, s[1].1]).fold(f64::NEG_INFINITY, f64::max);
    assert!(top > 80.1 && top < 80.2, "the overshoot's top {top}");
    // (kernel volume - independent volume) at depth 170, where the end plane is far past the overshoot: the reference
    // the other depths are compared with
    let mut offset: Option<f64> = None;
    for depth in [170.0, 159.0, 160.0, 161.0] {
        let (t, errs) = regen(&tool(depth));
        assert!(errs.is_empty(), "{errs:?}");
        let t = t.body.unwrap();
        let (tlo, thi) = t.bbox();
        assert!((c(thi, kt) - c(tlo, kt) - depth).abs() < 1e-6 && (c(thi, kt) + c(tlo, kt)).abs() < 1e-6, "tool {tlo:?} {thi:?}");
        let tool_outline = outline(&t, kt, 0, kw, 2000); // (x, along the wall's thickness)
        // the overlap: for each x, the wall's height inside the tool's length times the tool's width inside the wall
        let (x0, x1) = (wlo.x - 1.0, whi.x + 1.0);
        let n = 20_000;
        let h = (x1 - x0) / n as f64;
        let coarse: f64 = (0..n)
            .map(|k| {
                let x = x0 + h * (k as f64 + 0.5);
                chord(&wall_outline, x, -0.5 * depth, 0.5 * depth) * chord(&tool_outline, x, wl, wh) * h
            })
            .sum();
        let fine: f64 = (0..n)
            .map(|k| {
                let x = x0 + h * (k as f64 + 0.5);
                chord(&wall_fine, x, -0.5 * depth, 0.5 * depth) * chord(&tool_outline, x, wl, wh) * h
            })
            .sum();
        let want = (4.0 * fine - coarse) / 3.0;
        let (r, errs) = regen(&format!(r#"{WALL},{},{{"type":"combine","id":"C1","op":"intersect","target":{{"body":"wall"}},"tools":[{{"body":"tool"}}]}}"#, tool(depth)));
        assert!(errs.is_empty(), "depth {depth}: {errs:?}");
        let body = r.body.expect("a body");
        let issues = ck_check::validate(&body, 1e-6);
        assert!(issues.is_empty(), "depth {depth}: {issues:?}");
        let got = ck_topo::mass::mass_props(&body).volume;
        // The two volumes agree to about 1.4e-5 relative, an offset the same at every depth (the outline extrapolation
        // does not move it). A missing or extra cap above the end plane at depth 160 is 0.25 mm3, 2.2e-5 relative: so
        // each depth's difference must match the reference depth's within 2e-6 relative (0.02 mm3).
        assert!((got - want).abs() < 3e-5 * want, "depth {depth}: volume {got}, independent {want}, relative {:e}", (got - want).abs() / want);
        let d = got - want;
        let d0 = *offset.get_or_insert(d);
        assert!((d - d0).abs() < 2e-6 * want, "depth {depth}: volume {got} - independent {want} = {d}, at depth 170 {d0}");
        // the top of the result, sampled along its edges: the end plane or the overshoot's top, whichever is lower
        let zmax = body
            .edge_ids()
            .flat_map(|e| {
                let ed = body.edge(e);
                (0..=4000).map(move |s| c(ed.curve.eval(ed.t0 + (ed.t1 - ed.t0) * s as f64 / 4000.0), kt))
            })
            .fold(f64::NEG_INFINITY, f64::max);
        let expect = (0.5 * depth).min(top);
        assert!((zmax - expect).abs() < 1e-4, "depth {depth}: top {zmax}, expected {expect}");
    }
}
