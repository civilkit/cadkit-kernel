//! A round along a sloping rim that passes from a flat wall over a corner round onto the next flat wall: the ball rests on the
//! walls where they are, not on one of them carried on past its edge. The cylinder of an outer corner's round carried on curls
//! round the ball, and is nearer than the wall; the plane of the wall beyond an inner corner passes through the material the
//! ball is in.
use ck_geom::Vec3;
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;
use ck_ops::boolean::classify::{point_in_face_cached, LoopCache, Where};
use ck_topo::body::{Body, FaceId};

struct Exec(Brep);
impl regen::FeatureExec for Exec {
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

fn build(features: &[String]) -> (Vec<String>, Body) {
    let part = Part::parse(&format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","))).unwrap();
    let mut ex = Exec(Brep::new());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    (res.errors.iter().map(|e| format!("{} {}", e.feature, e.error.describe())).collect(), ex.0.body.clone().unwrap())
}

/// How far the rounds `F4` are at worst from those of a ball of radius `r` touching the sloping face and the walls (`side` 1:
/// inside the material, -1: outside it), and how far the ball behind a sample, by the surface's own normal there, is from
/// touching both. `own`: a point in the part's own axes; `wall`: how far inside the walls a point is.
fn worst(b: &Body, rise: f64, r: f64, side: f64, own: &dyn Fn(Vec3) -> Vec3, wall: &dyn Fn(f64, f64) -> f64) -> (f64, f64, Vec3, usize) {
    let (mut off, mut tilt, mut at, mut n, mut loops) = (0.0f64, 0.0f64, Vec3::ZERO, 0, LoopCache::default());
    let slope = |c: Vec3| (20.0 + rise * c.x / 40.0 - c.y) / (1.0 + (rise / 40.0).powi(2)).sqrt();
    let gaps = |c: Vec3| [wall(c.x, c.z) - r, slope(c) - r];
    for f in b.face_ids().filter(|&f| b.face(f).name.feature == "F4") {
        let sf = &b.face(f).surface;
        // (an exact cylinder goes on for ever: as far as the face's edges)
        let ((u0, u1), (mut v0, mut v1)) = sf.domain();
        if !(v0.is_finite() && v1.is_finite()) {
            let ends: Vec<f64> = b.face_edges(f).into_iter().flat_map(|e| [b.vertex(b.edge(e).v0).p, b.vertex(b.edge(e).v1).p]).map(|p| sf.closest_point(p).1).collect();
            (v0, v1) = (ends.iter().copied().fold(f64::INFINITY, f64::min), ends.iter().copied().fold(f64::NEG_INFINITY, f64::max));
        }
        for i in 0..160 {
            for j in 0..6 {
                let (u, v) = (u0 + (u1 - u0) * (i as f64 + 0.5) / 160.0, v0 + (v1 - v0) * (j as f64 + 0.5) / 6.0);
                let p = sf.eval(u, v);
                if point_in_face_cached(b, f, p, 1e-6, &mut loops) != Where::In {
                    continue;
                }
                let (q, mut c) = (own(p), own(p - b.outward_normal(f, u, v).normalize() * (r * side)));
                tilt = gaps(c).iter().fold(tilt, |m, g| m.max(g.abs()));
                // the nearest ball centre to the sample: on both offsets, and the sample square to the line they meet in
                for _ in 0..20 {
                    let g = gaps(c);
                    let grad = |k: usize| {
                        let h = 1e-5;
                        let d = |e: Vec3| (gaps(c + e * h)[k] - gaps(c - e * h)[k]) / (2.0 * h);
                        Vec3::new(d(Vec3::X), d(Vec3::Y), d(Vec3::Z))
                    };
                    let (g1, g2) = (grad(0), grad(1));
                    let t = g1.cross(g2);
                    let det = t.dot(t);
                    c = c + (g2.cross(t) * -g[0] + t.cross(g1) * -g[1] + t * (q - c).dot(t)) * (1.0 / det);
                }
                assert!(gaps(c).iter().all(|g| g.abs() < 1e-7), "no ball centre by {p:?}");
                n += 1;
                let d = (q.dist(c) - r).abs();
                if d > off {
                    (off, at) = (d, p);
                }
            }
        }
    }
    (off, tilt, at, n)
}

fn sketch(id: &str, p: [(f64, f64); 4]) -> String {
    let pts: Vec<String> = p.iter().enumerate().map(|(i, (x, y))| format!(r#"{{"id":"p{i}","x":{x},"y":{y}}}"#)).collect();
    let es: Vec<String> = (0..4).map(|i| format!(r#"{{"type":"line","id":"e{}","p1":"p{i}","p2":"p{}"}}"#, i + 1, (i + 1) % 4)).collect();
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"top"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, pts.join(","), es.join(","))
}

/// The shape all three parts have: 40 across (x) and 60 along (z), its top sloping from 20 up to `20 + rise` at x = 40.
fn sloping(rise: f64, pocket: bool) -> [String; 2] {
    let how = if pocket { r#""op":"cut","flip":true"# } else { r#""op":"add""# };
    [
        sketch("F1", [(0.0, 0.0), (40.0, 0.0), (40.0, 20.0 + rise), (0.0, 20.0)]),
        format!(r#"{{"type":"extrude","id":"F2",{how},"sketch":"F1","end":"blind","depth":60}}"#),
    ]
}

/// The outward normal (times `side`) and a point of the flat face `id`.
fn plane(b: &Body, id: &str, side: f64) -> (Vec3, Vec3) {
    let f = b.find_face(id).unwrap_or_else(|| panic!("no {id}"));
    (b.planar_normal(f).normalize() * side, b.face(f).surface.eval(0.0, 0.0))
}

/// Round the corner between the walls `w` by `big` and the rim of the sloping face along both and the corner by `r`, and
/// compare every round with the ball.
fn check(at: &str, mut fs: Vec<String>, w: [&str; 2], big: f64, rise: f64, r: f64, side: f64, own: &dyn Fn(Vec3) -> Vec3, wall: &dyn Fn(f64, f64) -> f64) {
    fs.push(format!(r#"{{"type":"fillet","id":"F3","edges":[{{"faces":["{}","{}"]}}],"radius":{big}}}"#, w[0], w[1]));
    let top = |f: &str| format!(r#"{{"faces":["F2.S.e3","{f}"]}}"#);
    fs.push(format!(r#"{{"type":"fillet","id":"F4","edges":[{},{},{}],"radius":{r}}}"#, top(w[0]), top("F3.B0"), top(w[1])));
    let (errs, b) = build(&fs);
    assert!(errs.is_empty(), "{at}: {errs:?}");
    assert!(ck_check::validate(&b, 1e-6).is_empty(), "{at}: not valid");
    let of = |f: FaceId, id: &str| b.face(f).name.feature == id;
    assert!(!b.edge_ids().any(|e| b.edge_faces(e).iter().any(|&f| of(f, "F3")) && b.edge_faces(e).iter().any(|&f| b.face_id_str(f).starts_with("F2.S.e3"))), "{at}: the corner is left sharp");
    let (off, tilt, p, n) = worst(&b, rise, r, side, own, wall);
    if std::env::var_os("SHARP").is_some() {
        eprintln!("{at}: {off:.6} off, tilt {tilt:.6}, {n} samples");
    }
    assert!(n > 500 && off < 5e-4 && tilt < 0.01 * r, "{at}: {off} off at {p:?}, the ball {tilt} ({n} samples)");
}

const CASES: [(f64, f64, f64); 5] = [(20.0, 6.0, 1.0), (20.0, 6.0, 2.0), (30.0, 10.0, 1.5), (12.0, 4.0, 2.0), (25.0, 16.0, 3.0)];

#[test]
fn the_ball_rests_on_the_wall_past_an_outer_corner_round() {
    for (big, rise, r) in CASES {
        for pocket in [false, true] {
            let at = format!("{} with a corner of {big}, rise {rise}, round {r}", if pocket { "pocket" } else { "block" });
            let mut fs = vec![];
            if pocket {
                // (open at its low side)
                fs.push(sketch("F8", [(0.0, -10.0), (50.0, -10.0), (50.0, 60.0), (0.0, 60.0)]));
                fs.push(r#"{"type":"extrude","id":"F9","op":"add","sketch":"F8","end":"blind","depth":70}"#.to_string());
            }
            fs.extend(sloping(rise, pocket));
            let (errs, b) = build(&fs);
            assert!(errs.is_empty(), "{at}: {errs:?}");
            let inward = if pocket { 1.0 } else { -1.0 };
            let cap = if pocket && b.find_face("F2.C0").is_some() { "F2.C0" } else { "F2.C1" };
            let (high, floor, far) = (plane(&b, "F2.S.e2", inward), plane(&b, "F2.S.e1", inward), plane(&b, cap, inward));
            let own = |p: Vec3| Vec3::new(40.0 - (p - high.1).dot(high.0), (p - floor.1).dot(floor.0), 60.0 - (p - far.1).dot(far.0));
            let wall = |x: f64, z: f64| {
                let (dx, dz) = (big - (40.0 - x), big - (60.0 - z));
                if dx > 0.0 && dz > 0.0 { big - dx.hypot(dz) } else { (40.0 - x).min(60.0 - z) }
            };
            check(&at, fs, ["F2.S.e2", cap], big, rise, r, -inward, &own, &wall);
        }
    }
}

#[test]
fn the_ball_rests_on_the_wall_before_an_inner_corner_round() {
    // (the first two: a corner smaller than the round, whose ball reaches the far wall's plane before the corner; the last
    // three: built right on their own, and then replaced by one fillet with the corner's round that left the rim's arc sharp)
    for (big, rise, r) in [
        (1.5, 4.0, 2.0), (2.0, 4.0, 3.0), (2.0, 6.0, 1.0), (5.0, 4.0, 2.0), (10.0, 10.0, 1.5),
        (5.0, 16.0, 2.0), (1.0, 4.0, 2.0), (3.0, 16.0, 3.0),
    ] {
        let at = format!("step with a corner of {big}, rise {rise}, round {r}");
        // (35 of the length cut away beyond x = 15)
        let mut fs: Vec<String> = sloping(rise, false).into();
        fs.push(sketch("F5", [(15.0, -10.0), (50.0, -10.0), (50.0, 60.0), (15.0, 60.0)]));
        fs.push(r#"{"type":"extrude","id":"F6","op":"cut","flip":true,"sketch":"F5","end":"blind","depth":35}"#.to_string());
        let (errs, b) = build(&fs);
        assert!(errs.is_empty(), "{at}: {errs:?}");
        let cap = if b.find_face("F6.C0").is_some() { "F6.C0" } else { "F6.C1" };
        let (low, floor, step) = (plane(&b, "F2.S.e4", -1.0), plane(&b, "F2.S.e1", -1.0), plane(&b, cap, -1.0));
        let own = |p: Vec3| Vec3::new((p - low.1).dot(low.0), (p - floor.1).dot(floor.0), 35.0 + (p - step.1).dot(step.0));
        let wall = |x: f64, z: f64| {
            let (dx, dz) = (15.0 + big - x, z - (35.0 - big));
            if dx > 0.0 && dz > 0.0 { dx.hypot(dz) - big } else if dx <= 0.0 { z - 35.0 } else { 15.0 - x }
        };
        check(&at, fs, ["F6.S.e4", cap], big, rise, r, 1.0, &own, &wall);
    }
}

/// A step between two walls with its corner rounded by `big`, and a round of `r` along the sloping rim over `picks` of its
/// three edges (the wall, the corner, the other wall): the errors, and how many of the picked edges the body still has as
/// they were. `later`: one more fillet follows, of an edge far from these.
fn step_rim(big: f64, rise: f64, r: f64, picks: [bool; 3], later: bool) -> (Vec<String>, usize) {
    let mut fs: Vec<String> = sloping(rise, false).into();
    fs.push(sketch("F5", [(15.0, -10.0), (50.0, -10.0), (50.0, 60.0), (15.0, 60.0)]));
    fs.push(r#"{"type":"extrude","id":"F6","op":"cut","flip":true,"sketch":"F5","end":"blind","depth":35}"#.to_string());
    let cap = if build(&fs).1.find_face("F6.C0").is_some() { "F6.C0" } else { "F6.C1" };
    fs.push(format!(r#"{{"type":"fillet","id":"F3","edges":[{{"faces":["F6.S.e4","{cap}"]}}],"radius":{big}}}"#));
    let walls: Vec<&str> = ["F6.S.e4", "F3.B0", cap].into_iter().zip(picks).filter(|x| x.1).map(|x| x.0).collect();
    let edges: Vec<String> = walls.iter().map(|w| format!(r#"{{"faces":["F2.S.e3","{w}"]}}"#)).collect();
    fs.push(format!(r#"{{"type":"fillet","id":"F4","edges":[{}],"radius":{r}}}"#, edges.join(",")));
    if later {
        fs.push(r#"{"type":"fillet","id":"F7","edges":[{"faces":["F2.S.e1","F2.S.e2"]}],"radius":1}"#.to_string());
    }
    let (errs, b) = build(&fs);
    let between = |e, w: &str| {
        let n: Vec<String> = b.edge_faces(e).iter().map(|&f| b.face_id_str(f)).collect();
        n.iter().any(|x| x.starts_with("F2.S.e3")) && n.iter().any(|x| x.starts_with(w))
    };
    let sharp = walls.iter().filter(|w| b.edge_ids().any(|e| between(e, w))).count();
    (errs, sharp)
}

/// A picked edge is rounded, or the fillet says that it could not: never a body with the edge still sharp and no error.
/// (All three edges with a fillet after them, which settles the run another way than at the end of the part, and a part of
/// the rim. All three at the end of the part are in the test above.)
#[test]
fn a_picked_edge_is_never_left_sharp_without_an_error() {
    let mut wrong = vec![];
    let (all, part) = ([true, true, true], [false, true, true]);
    for ((big, rise, r), picks, later) in [
        ((5.0, 16.0, 2.0), all, true),
        ((1.0, 4.0, 2.0), all, true),
        ((3.0, 16.0, 3.0), all, true),
        ((5.0, 12.0, 2.0), part, false),
        ((8.0, 16.0, 2.0), part, false),
        ((5.0, 16.0, 2.0), part, false),
    ] {
        let (errs, sharp) = step_rim(big, rise, r, picks, later);
        let at = format!("corner {big}, rise {rise}, round {r}, {picks:?}{}", if later { ", a fillet after it" } else { "" });
        if std::env::var_os("SHARP").is_some() {
            eprintln!("{at}: {sharp} left sharp, {}", errs.first().map_or("built", |e| &e[..e.len().min(200)]));
        }
        if errs.is_empty() && sharp > 0 {
            wrong.push(at);
        }
    }
    assert!(wrong.is_empty(), "an edge left sharp without an error: {wrong:#?}");
}
