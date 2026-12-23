//! Regression cases on synthetic parts: a round or chamfer on a flat's edge next to a cylinder's seam, rounds wider than
//! half a plate, booleans with a box side that nearly touches a rounded bore, and a sweep round the rim a shell leaves.
//! Each expected volume is a closed form (or a quadrature of exact sections); a refusal must be named and leave the body.
use ck_geom::Vec3;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
use ck_topo::body::Body;
use std::f64::consts::PI;

struct Exec(Brep);
impl FeatureExec for Exec {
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

struct Out {
    /// `code: description` of every failed feature.
    errs: Vec<String>,
    body: Body,
}

impl Out {
    fn volume(&self) -> f64 {
        ck_topo::mass::mass_props(&self.body).volume
    }
    fn assert_valid(&self, what: &str) {
        let issues = ck_check::validate(&self.body, 1e-6);
        assert!(issues.is_empty(), "{what}: {:?}", issues.iter().map(|i| format!("{} {}", i.code, i.entity)).collect::<Vec<_>>());
    }
}

fn run(features: &[String]) -> Out {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::parse(&src).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs = r.errors.iter().map(|e| format!("{} {}: {}", e.feature, e.error.code, e.error.describe())).collect();
    Out { errs, body: ex.0.body.clone().expect("a body") }
}

/// A sketch `id` of a closed polygon (`e0`, `e1`, ... from point to point) on `plane`.
fn polygon(id: &str, plane: &str, pts: &[[f64; 2]]) -> String {
    let p: Vec<String> = pts.iter().enumerate().map(|(i, q)| format!(r#"{{"id":"p{i}","x":{},"y":{}}}"#, q[0], q[1])).collect();
    let e: Vec<String> = (0..pts.len()).map(|i| format!(r#"{{"type":"line","id":"e{i}","p1":"p{i}","p2":"p{}"}}"#, (i + 1) % pts.len())).collect();
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{}],"entities":[{}],"constraints":[]}}"#, p.join(","), e.join(","))
}

fn std_plane(id: &str) -> String {
    format!(r#"{{"kind":"std","id":"{id}"}}"#)
}

fn offset_plane(id: &str, base: &str, offset: f64) -> String {
    format!(r#"{{"type":"plane","id":"{id}","mode":"offset","base":{{"kind":"std","id":"{base}"}},"offset":{offset}}}"#)
}

fn on_plane(id: &str) -> String {
    format!(r#"{{"kind":"feature","id":"{id}"}}"#)
}

fn extrude(id: &str, sketch: &str, op: &str, depth: f64, flip: bool) -> String {
    format!(r#"{{"type":"extrude","id":"{id}","op":"{op}","sketch":"{sketch}","end":"blind","depth":{depth},"flip":{flip}}}"#)
}

// ---------------------------------------------------------------- a blend beside a cylinder's seam

/// Shaft r 10, h 30, with a flat 6 from the axis (normal at `alpha` deg) over its top 12 mm.
fn flat_shaft(alpha: f64) -> Vec<String> {
    let (s, c) = alpha.to_radians().sin_cos();
    let q = |n: f64, t: f64| [n * c - t * s, n * s + t * c];
    vec![
        r#"{"type":"sketch","id":"S1","plane":{"kind":"std","id":"front"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c","r":10}],"constraints":[]}"#.to_string(),
        extrude("F2", "S1", "add", 30.0, false),
        offset_plane("P3", "front", 18.0),
        polygon("S4", &on_plane("P3"), &[q(6.0, -20.0), q(20.0, -20.0), q(20.0, 20.0), q(6.0, 20.0)]),
        extrude("F5", "S4", "cut", 12.0, true),
    ]
}

/// Area of the cross-section a round of radius `r` takes off the corner between the flat (6 from the axis) and the circle
/// r 10: corner P, tangent points T1 (flat) and T2 (circle); triangle, plus the circle's segment, less the round's.
fn round_area(r: f64) -> f64 {
    let (p, cy) = ([8.0, 6.0], 6.0 - r);
    let cx = ((10.0 - r) * (10.0 - r) - cy * cy).sqrt();
    let t1 = [cx, 6.0];
    let t2 = [10.0 * cx / (10.0 - r), 10.0 * cy / (10.0 - r)];
    let tri = 0.5 * ((t1[0] - p[0]) * (t2[1] - p[1]) - (t1[1] - p[1]) * (t2[0] - p[0])).abs();
    let seg = |rad: f64, a: f64| rad * rad * (a - a.sin()) / 2.0;
    let big = p[1].atan2(p[0]) - t2[1].atan2(t2[0]);
    let small = (cy / (10.0 - r)).acos();
    tri + seg(10.0, big) - seg(r, small)
}

/// The same for an equal chamfer: `d` along the flat, and `d` along the circle's tangent at the corner, dropped onto the
/// circle along its radius.
fn chamfer_area(d: f64) -> f64 {
    let turn = (d / 10.0).atan();
    let a = 0.6f64.asin() - turn;
    let (p, t1, t2) = ([8.0, 6.0], [8.0 - d, 6.0], [10.0 * a.cos(), 10.0 * a.sin()]);
    let tri = 0.5 * ((t1[0] - p[0]) * (t2[1] - p[1]) - (t1[1] - p[1]) * (t2[0] - p[0])).abs();
    tri + 100.0 * (turn - turn.sin()) / 2.0
}

#[test]
fn round_and_chamfer_on_a_flat_edge_beside_the_seam_keep_the_shaft() {
    let segment = 100.0 * 0.6f64.acos() - 48.0;
    let shaft = PI * 100.0 * 30.0 - segment * 12.0;
    let corner = 0.6f64.asin().to_degrees(); // 36.87: the flat's corners are at alpha -+ (90 - corner)
    let half = 90.0 - corner;
    let base = run(&flat_shaft(90.0));
    assert!(base.errs.is_empty(), "{:?}", base.errs);
    // the seam of the sketched circle is at angle 0; the sweep below puts the edge on both sides of it
    assert!(base.body.vertex_ids().any(|v| base.body.vertex(v).p.dist(Vec3::new(10.0, 0.0, 0.0)) < 1e-9), "the seam moved");
    let mut bad = vec![];
    for theta in [-6.0, -3.0, -1.0, -0.3, 0.0, 0.3, 1.0, 3.0, 6.0, 30.0, 36.87, 45.0, 60.0] {
        for (side, alpha) in [(-1.0, theta + half), (1.0, theta - half)] {
            let base = run(&flat_shaft(alpha));
            assert!(base.errs.is_empty(), "alpha {alpha}: {:?}", base.errs);
            base.assert_valid("shaft");
            assert!((base.volume() - shaft).abs() < 1e-6 * shaft, "alpha {alpha}: shaft {} vs {shaft}", base.volume());
            let (s, c) = (theta as f64).to_radians().sin_cos();
            let edge = format!(r#"{{"faces":["F2.S.e1","F5.S.e3"],"at":[{},{},24]}}"#, 10.0 * c, 10.0 * s);
            for (kind, size, area) in [("fillet", 0.5, round_area(0.5)), ("fillet", 1.0, round_area(1.0)), ("fillet", 2.0, round_area(2.0)), ("chamfer", 0.5, chamfer_area(0.5)), ("chamfer", 1.0, chamfer_area(1.0)), ("chamfer", 2.0, chamfer_area(2.0))] {
                let field = if kind == "fillet" { "radius" } else { "distance" };
                let mut f = flat_shaft(alpha);
                f.push(format!(r#"{{"type":"{kind}","id":"F6","{field}":{size},"edges":[{edge}]}}"#));
                let o = run(&f);
                let (want, got) = (shaft - 12.0 * area, o.volume());
                let valid = ck_check::validate(&o.body, 1e-6).is_empty();
                if !o.errs.is_empty() || !valid || (got - want).abs() > 2e-3 {
                    bad.push(format!("{kind} {size} edge at {theta} deg (side {side}): {got:.4} want {want:.4} valid {valid} {:?}", o.errs));
                }
            }
        }
    }
    assert!(bad.is_empty(), "{} cases:\n{}", bad.len(), bad.join("\n"));
}

// ---------------------------------------------------------------- rounds wider than half the plate

fn plate(w: f64, d: f64, h: f64) -> Vec<String> {
    vec![polygon("S1", &std_plane("front"), &[[0.0, 0.0], [w, 0.0], [w, d], [0.0, d]]), extrude("F2", "S1", "add", h, false)]
}

/// Simpson's rule.
fn simpson(a: f64, b: f64, f: impl Fn(f64) -> f64) -> f64 {
    let n = 20000;
    let h = (b - a) / n as f64;
    let mut s = f(a) + f(b);
    for i in 1..n {
        s += f(a + i as f64 * h) * if i % 2 == 1 { 4.0 } else { 2.0 };
    }
    s * h / 3.0
}

/// A 20 x 20 x 2 plate with the top and bottom edges of the sides `sides` (e0 y=0, e1 x=20, e2 y=20, e3 x=0) rounded by
/// `r`, and the exact volume: each round is the one its edge would get alone, and two rounds remove their union, so at every
/// height each rounded side is set back by `delta`, the nearer face's arc. Above half the thickness the two arcs of a side
/// cross at mid height and the side face is gone.
fn rounded_plate(r: f64, sides: &[usize]) -> (Vec<String>, f64) {
    let mids = [[10.0, 0.0], [20.0, 10.0], [10.0, 20.0], [0.0, 10.0]];
    let mut picks = vec![];
    for &s in sides {
        for (cap, z) in [("F2.C0", 0.0), ("F2.C1", 2.0)] {
            picks.push(format!(r#"{{"faces":["{cap}","F2.S.e{s}"],"at":[{},{},{z}]}}"#, mids[s][0], mids[s][1]));
        }
    }
    let mut f = plate(20.0, 20.0, 2.0);
    f.push(format!(r#"{{"type":"fillet","id":"F3","radius":{r},"edges":[{}]}}"#, picks.join(",")));
    let delta = |z: f64| {
        let from_cap = z.min(2.0 - z);
        if from_cap >= r {
            return 0.0;
        }
        r - (r * r - (r - from_cap) * (r - from_cap)).sqrt()
    };
    let has = |s: usize| if sides.contains(&s) { 1.0 } else { 0.0 };
    let section = |z: f64| (20.0 - delta(z) * (has(1) + has(3))) * (20.0 - delta(z) * (has(0) + has(2)));
    let want = 2.0 * simpson(0.0, 1.0, section);
    (f, want)
}

#[test]
fn rounds_wider_than_half_the_plate_are_exact_or_refused() {
    let mut log = vec![];
    let mut bad = vec![];
    for sides in [&[1][..], &[1, 2], &[1, 3], &[0, 1, 2, 3]] {
        for r in [0.9, 1.5, 3.0] {
            let (f, want) = rounded_plate(r, sides);
            let o = run(&f);
            let (got, valid) = (o.volume(), ck_check::validate(&o.body, 1e-6).is_empty());
            let line = format!("sides {sides:?} r {r}: {got:.6} want {want:.6} valid {valid} {:?}", o.errs);
            // within the half thickness the round must build; above it a named refusal that leaves the plate is as good
            let refused = r > 1.0 && o.errs.len() == 1 && o.errs[0].starts_with("F3 blend") && (got - 800.0).abs() < 1e-9;
            let built = o.errs.is_empty() && (got - want).abs() < 2e-3;
            if !valid || !(built || refused) {
                bad.push(line.clone());
            }
            log.push(line);
        }
    }
    println!("{}", log.join("\n"));
    assert!(bad.is_empty(), "{} cases:\n{}", bad.len(), bad.join("\n"));
}

#[test]
fn a_round_far_larger_than_the_block_is_refused() {
    let mut f = plate(40.0, 30.0, 20.0);
    f.push(r#"{"type":"fillet","id":"F3","radius":50,"edges":[{"faces":["F2.S.e0","F2.S.e1"],"at":[40,0,10]},{"faces":["F2.S.e2","F2.S.e3"],"at":[0,30,10]}]}"#.to_string());
    let o = run(&f);
    println!("{:?}", o.errs);
    assert!(o.errs.len() == 1 && o.errs[0].starts_with("F3 blend"), "{:?}", o.errs);
    o.assert_valid("block");
    assert!((o.volume() - 24000.0).abs() < 1e-9, "{}", o.volume());
}

// ---------------------------------------------------------------- a box side nearly touching a rounded bore

/// A ring r 7.5 .. 15, 27.5 long, its bore's edge at z = 0 rounded by 1, then `op` with the box x -7.5 .. 2.5,
/// y 5 .. 5 + w, z -0.5 .. 9.5.
fn ring_and_box(w: f64, op: &str) -> Vec<String> {
    let circles = |r: f64, id: &str| format!(r#"{{"type":"circle","id":"{id}","c":"c","r":{r}}}"#);
    vec![
        format!(r#"{{"type":"sketch","id":"S1","plane":{{"kind":"std","id":"front"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{},{}],"constraints":[]}}"#, circles(15.0, "e1"), circles(7.5, "e2")),
        extrude("F2", "S1", "add", 27.5, false),
        r#"{"type":"fillet","id":"F3","radius":1,"edges":[{"faces":["F2.C0","F2.S.e2"],"at":[-7.5,0,0]}]}"#.to_string(),
        offset_plane("P4", "front", -0.5),
        polygon("S5", &on_plane("P4"), &[[-7.5, 5.0], [2.5, 5.0], [2.5, 5.0 + w], [-7.5, 5.0 + w]]),
        extrude("F6", "S5", op, 10.0, true),
    ]
}

/// Volume of the ring as rounded, and the volume it shares with the box: at height z the bore has radius
/// 7.5 (+ the round below z = 1) and the box's section less the bore's disc is integrated over x (the outer circle
/// is beyond the box). The z integral of the round is taken in the round's own angle.
fn ring_volumes(w: f64) -> (f64, f64) {
    let top = 5.0 + w;
    // area of the box section outside the disc of radius r
    let outside = |r: f64| {
        let chord = |x: f64| (r * r - x * x).max(0.0).sqrt().clamp(5.0, top) - 5.0;
        // split at the kinks: where the circle crosses y = 5 and y = top
        let mut cuts = vec![-7.5, 2.5];
        for y in [5.0, top] {
            if r > y {
                let x = (r * r - y * y).sqrt();
                cuts.extend([-x, x].into_iter().filter(|x| *x > -7.5 && *x < 2.5));
            }
        }
        cuts.sort_by(f64::total_cmp);
        let inside: f64 = cuts.windows(2).map(|s| {
            let (m, half) = ((s[0] + s[1]) / 2.0, (s[1] - s[0]) / 2.0);
            simpson(-PI / 2.0, PI / 2.0, |t| chord(m + half * t.sin()) * half * t.cos())
        }).sum();
        10.0 * w - inside
    };
    // round: z = 1 - sin a, r = 8.5 - cos a, a from 0 (z = 1) to pi/2 (z = 0); the box reaches 0.5 below the ring
    let n = 400;
    let h = PI / 2.0 / n as f64;
    let f = |a: f64| outside(8.5 - a.cos()) * a.cos();
    let mut s = f(0.0) + f(PI / 2.0);
    for i in 1..n {
        s += f(i as f64 * h) * if i % 2 == 1 { 4.0 } else { 2.0 };
    }
    let shared = s * h / 3.0 + 8.5 * outside(7.5);
    // the round takes the corner region (area 1 - pi/4, centroid (10 - 3 pi) / (12 - 3 pi) from the bore) about the axis
    let rounded = PI * (225.0 - 56.25) * 27.5 - 2.0 * PI * (7.5 + (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI)) * (1.0 - PI / 4.0);
    (rounded, shared)
}

#[test]
fn a_box_side_nearly_touching_a_rounded_bore_cuts_exactly_or_refuses() {
    let mut log = vec![];
    let mut bad = vec![];
    for dw in [-1e-7, -3e-8, -1e-8, -3e-9, 0.0, 1e-8] {
        let w = 2.5 + dw;
        let (ring, shared) = ring_volumes(w);
        for op in ["cut", "intersect"] {
            let o = run(&ring_and_box(w, op));
            let want = if op == "cut" { ring - shared } else { shared };
            let (got, valid) = (o.volume(), ck_check::validate(&o.body, 1e-6).is_empty());
            let line = format!("{op} w 2.5{dw:+e}: {got:.6} want {want:.6} valid {valid} {:?}", o.errs);
            let built = o.errs.is_empty() && (got - want).abs() < 1e-3;
            // a refusal names the failed boolean and leaves the rounded ring
            let refused = o.errs.len() == 1 && o.errs[0].starts_with("F6 ") && (got - ring).abs() < 1e-3;
            // short of touching a refusal will do; touching or past it the boolean must build
            let may_refuse = dw < 0.0;
            if !valid || !(built || (may_refuse && refused)) {
                bad.push(line.clone());
            }
            log.push(line);
        }
    }
    println!("{}", log.join("\n"));
    assert!(bad.is_empty(), "{} cases:\n{}", bad.len(), bad.join("\n"));
}

// ---------------------------------------------------------------- a sweep round the rim a shell leaves

/// A 52 x 40 outline with corners r 5, as sketch `id` on `plane`.
fn rounded_rect(id: &str, plane: &str) -> String {
    let pts = [[-26.0, -15.0], [-21.0, -20.0], [-21.0, -15.0], [21.0, -20.0], [26.0, -15.0], [21.0, -15.0], [26.0, 15.0], [21.0, 20.0], [21.0, 15.0], [-21.0, 20.0], [-26.0, 15.0], [-21.0, 15.0]];
    let p: Vec<String> = pts.iter().enumerate().map(|(i, q)| format!(r#"{{"id":"p{}","x":{},"y":{}}}"#, i + 1, q[0], q[1])).collect();
    let arc = |i: usize, c: usize, a: usize, b: usize| format!(r#"{{"type":"arc","id":"k{i}","c":"p{c}","p1":"p{a}","p2":"p{b}"}}"#);
    let line = |i: usize, a: usize, b: usize| format!(r#"{{"type":"line","id":"k{i}","p1":"p{a}","p2":"p{b}"}}"#);
    let e = [arc(1, 3, 1, 2), arc(2, 6, 4, 5), arc(3, 9, 7, 8), arc(4, 12, 10, 11), line(5, 2, 4), line(6, 5, 7), line(7, 8, 10), line(8, 11, 1)];
    format!(r#"{{"type":"sketch","id":"{id}","plane":{plane},"points":[{}],"entities":[{}],"constraints":[]}}"#, p.join(","), e.join(","))
}

#[test]
fn a_sweep_round_the_inner_rim_of_a_shelled_block_has_the_ring_volume() {
    let t = 1.2;
    let area = |w: f64, d: f64, r: f64| w * d - (4.0 - PI) * r * r;
    let ring = (area(52.0, 40.0, 5.0) - area(52.0 - 2.0 * t, 40.0 - 2.0 * t, 5.0 - t)) * 4.0;
    // the block in two extrudes on a plate, and in one
    for steps in [&[18.0, 6.0][..], &[24.0]] {
        let mut f = vec![polygon("S1", &std_plane("front"), &[[-40.0, -30.0], [40.0, -30.0], [40.0, 30.0], [-40.0, 30.0]]), extrude("F2", "S1", "add", 5.0, false)];
        let mut z = 5.0;
        for (i, depth) in steps.iter().enumerate() {
            f.push(offset_plane(&format!("P{i}"), "front", z));
            f.push(rounded_rect(&format!("SB{i}"), &on_plane(&format!("P{i}"))));
            f.push(extrude(&format!("B{i}"), &format!("SB{i}"), "add", *depth, false));
            z += depth;
        }
        let top = format!("B{}.C1", steps.len() - 1);
        f.push(format!(r#"{{"type":"shell","id":"SH","faces":["{top}"],"thickness":{t}}}"#));
        let shelled = run(&f);
        assert!(shelled.errs.is_empty(), "{steps:?}: {:?}", shelled.errs);
        shelled.assert_valid("shelled");
        // the eight edges of the rim's inner loop, in order round the axis from the one at x = -21, y = -18.8
        let b = &shelled.body;
        let mut rim: Vec<(f64, String)> = vec![];
        for e in b.edge_ids() {
            let ed = b.edge(e);
            let m = ed.curve.eval((ed.t0 + ed.t1) / 2.0);
            // signed distance from the rectangle of the corner centres: 5 - t on the inner loop, 5 on the outer
            let (qx, qy) = (m.x.abs() - 21.0, m.y.abs() - 15.0);
            let off = qx.max(0.0).hypot(qy.max(0.0)) + qx.max(qy).min(0.0);
            if (m.z - 29.0).abs() > 1e-6 || (off - (5.0 - t)).abs() > 1e-6 {
                continue;
            }
            let faces: Vec<String> = b.edge_faces(e).iter().map(|&f| format!(r#""{}""#, b.face_id_str(f))).collect();
            let angle = (m.y.atan2(m.x) + PI / 2.0).rem_euclid(2.0 * PI);
            rim.push((angle, format!(r#"{{"kind":"edge","faces":[{}],"at":[{},{},{}]}}"#, faces.join(","), m.x, m.y, m.z)));
        }
        assert_eq!(rim.len(), 8, "{steps:?}: {rim:?}");
        rim.sort_by(|a, b| a.0.total_cmp(&b.0));
        f.push(format!(r#"{{"type":"compositeCurve","id":"CC","curves":[{}]}}"#, rim.iter().map(|r| r.1.clone()).collect::<Vec<_>>().join(",")));
        // profile 1.2 x 4 on the rim, on the plane x = -21 where a line of the path meets an arc
        f.push(r#"{"type":"plane","id":"PP","mode":"frame","origin":[-21,0,0],"xDir":[0,1,0],"yDir":[0,0,1]}"#.to_string());
        f.push(polygon("SP", &on_plane("PP"), &[[-20.0, 29.0], [-18.8, 29.0], [-18.8, 33.0], [-20.0, 33.0]]));
        f.push(r#"{"type":"sweep","id":"SW","op":"newBody","sketch":"SP","path":{"kind":"curve","id":"CC"}}"#.to_string());
        let o = run(&f);
        let swept = o.volume() - shelled.volume();
        println!("{steps:?}: swept {swept:.6} want {ring:.6} {:?}", o.errs);
        assert!(o.errs.is_empty(), "{steps:?}: {:?}", o.errs);
        o.assert_valid("shelled + sweep");
        assert!((swept - ring).abs() < 1e-6 * ring, "{steps:?}: swept {swept} vs {ring}");
    }
}
