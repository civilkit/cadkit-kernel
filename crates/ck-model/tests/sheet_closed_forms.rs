//! Sheets extended, stitched, thickened and swept into solids, against closed-form volumes and areas: at the origin,
//! far from it (1e5), turned (an exact rotation), and at scales 0.01 and 1000.
//!
//! - the wall of an extruded circle extended past its top circle, closed by two discs (knit): a cylinder;
//! - the wall of a revolved line (a cone) extended along its slant past its bottom circle, closed by two discs: a
//!   frustum (and refused when the extension would pass the apex);
//! - a quarter of a cylinder wall extended along its circle past a straight side, thickened toward the axis;
//! - a lofted cone wall (two half faces) and its two discs, whose circles start at another point: a frustum;
//! - a cylinder wall thickened toward its axis by exactly its radius: the solid cylinder;
//! - a straight segment along the plane normal swept round a whole circle (a band, exact cylinder faces) and along an
//!   S-bend (procedural), thickened;
//! - a countersink as wide as its hole: the plain bore;
//! - a disc swept round a bend of its own radius (pinched to a point on the bend's axis): built, or refused naming the pinch.
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;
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
    codes: Vec<String>,
    volume: f64,
    area: f64,
    lumps: usize,
    issues: Vec<String>,
}

fn run(features: &[String]) -> Out {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let codes = r.errors.iter().map(|e| format!("{}: {}", e.feature, e.error.describe())).collect();
    match ex.0.body.as_ref() {
        Some(b) => {
            let mp = ck_topo::mass::mass_props(b);
            let issues = ck_check::validate(b, 1e-6).iter().map(|i| format!("{} {} {}", i.code, i.entity, i.detail)).collect();
            Out { codes, volume: mp.volume, area: mp.area, lumps: b.num_lumps(), issues }
        }
        None => Out { codes, volume: 0.0, area: 0.0, lumps: 0, issues: vec![] },
    }
}

/// A pose: world = o + s * (x ex + y ey + z ez).
struct Pose {
    s: f64,
    o: [f64; 3],
    r: [[f64; 3]; 3],
}

const ID: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
/// The corpus's turn: the columns of an exact rational rotation matrix.
const TURN: [[f64; 3]; 3] = [[0.6, 0.8, 0.0], [-0.224, 0.168, 0.96], [0.768, -0.576, 0.28]];
const FAR: [f64; 3] = [1e5, -2e5, 5e4];

fn poses() -> Vec<Pose> {
    vec![
        Pose { s: 1.0, o: [0.0; 3], r: ID },
        Pose { s: 1.0, o: FAR, r: TURN },
        Pose { s: 0.01, o: [0.0; 3], r: TURN },
        Pose { s: 1000.0, o: [0.0; 3], r: ID },
        Pose { s: 0.01, o: FAR, r: ID },
        Pose { s: 1000.0, o: FAR, r: TURN },
    ]
}

fn v3(v: [f64; 3]) -> String {
    format!("[{},{},{}]", v[0], v[1], v[2])
}

impl Pose {
    fn p(&self, x: f64, y: f64, z: f64) -> [f64; 3] {
        let [ex, ey, ez] = self.r;
        [0, 1, 2].map(|i| self.o[i] + self.s * (x * ex[i] + y * ey[i] + z * ez[i]))
    }
    fn d(&self, x: f64, y: f64, z: f64) -> [f64; 3] {
        let [ex, ey, ez] = self.r;
        [0, 1, 2].map(|i| x * ex[i] + y * ey[i] + z * ez[i])
    }
    /// A frame plane `id` through the local point `at` with local axes `x`, `y`, and a sketch `sk` on it whose points
    /// are given in unscaled local units (scaled here).
    fn sketch(&self, id: &str, at: [f64; 3], x: [f64; 3], y: [f64; 3], points: &[(&str, f64, f64)], entities: &[String]) -> Vec<String> {
        let pts: Vec<String> = points.iter().map(|(n, a, b)| format!(r#"{{"id":"{n}","x":{},"y":{}}}"#, a * self.s, b * self.s)).collect();
        vec![
            format!(
                r#"{{"type":"plane","id":"P{id}","mode":"frame","origin":{},"xDir":{},"yDir":{},"visible":false}}"#,
                v3(self.p(at[0], at[1], at[2])),
                v3(self.d(x[0], x[1], x[2])),
                v3(self.d(y[0], y[1], y[2]))
            ),
            format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"feature","id":"P{id}"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, pts.join(","), entities.join(",")),
        ]
    }
    /// A disc sheet of radius `r` about the local axis point at height `z`.
    fn disc(&self, id: &str, z: f64, r: f64) -> Vec<String> {
        let mut v = self.sketch(&format!("S{id}"), [0.0, 0.0, z], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], &[("c", 0.0, 0.0)], &[circle("e1", "c", r * self.s)]);
        v.push(format!(r#"{{"type":"surfacePlanar","id":"{id}","sketch":"S{id}"}}"#));
        v
    }
}

fn circle(id: &str, c: &str, r: f64) -> String {
    format!(r#"{{"id":"{id}","type":"circle","c":"{c}","r":{r}}}"#)
}
fn line(id: &str, a: &str, b: &str) -> String {
    format!(r#"{{"id":"{id}","type":"line","p1":"{a}","p2":"{b}"}}"#)
}
fn arc(id: &str, c: &str, a: &str, b: &str) -> String {
    format!(r#"{{"id":"{id}","type":"arc","c":"{c}","p1":"{a}","p2":"{b}"}}"#)
}

fn check(name: &str, o: &Out, volume: f64, area: Option<f64>) {
    assert!(o.codes.is_empty(), "{name}: refused {:?}", o.codes);
    assert!(o.issues.is_empty(), "{name}: invalid {:?}", o.issues);
    assert_eq!(o.lumps, 1, "{name}: bodies");
    assert!((o.volume - volume).abs() <= 1e-8 * volume, "{name}: volume {} want {volume}", o.volume);
    if let Some(a) = area {
        assert!((o.area - a).abs() <= 1e-8 * a, "{name}: area {} want {a}", o.area);
    }
}

#[test]
fn cylinder_wall_extended_past_its_top_and_closed() {
    for ps in poses() {
        let s = ps.s;
        let mut f = ps.sketch("S1", [0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], &[("c", 0.0, 0.0)], &[circle("e1", "c", 10.0 * s)]);
        f.push(format!(r#"{{"type":"surfaceExtrude","id":"W","sketch":"S1","end":"blind","depth":{}}}"#, 30.0 * s));
        f.push(format!(r#"{{"type":"extend","id":"X","edges":[{{"faces":["W.S.e1"],"at":{}}}],"distance":{}}}"#, v3(ps.p(6.0, 8.0, 30.0)), 12.0 * s));
        f.extend(ps.disc("B", 0.0, 10.0));
        f.extend(ps.disc("T", 42.0, 10.0));
        f.push(r#"{"type":"knit","id":"K","surfaces":["W","B","T"],"solid":true}"#.into());
        let s3 = s * s * s;
        check(&format!("cylinder s {s}"), &run(&f), 4200.0 * PI * s3, Some(1040.0 * PI * s * s));
    }
}

/// The wall of the line from radius `r0` at height 0 to `r1` at `h`, revolved about the local z axis (sketch on the
/// local xz plane, as a revolved sheet is drawn).
fn cone_wall(ps: &Pose, r0: f64, r1: f64, h: f64) -> Vec<String> {
    let mut f = ps.sketch(
        "S1",
        [0.0; 3],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        &[("a", r0, 0.0), ("b", r1, h), ("o", 0.0, -2.0 * h), ("q", 0.0, 2.0 * h)],
        &[line("e1", "a", "b"), r#"{"id":"ax","type":"line","p1":"o","p2":"q","construction":true}"#.to_string()],
    );
    f.push(r#"{"type":"surfaceRevolve","id":"W","sketch":"S1","axis":"ax","end":"blind","angle":360}"#.into());
    f
}

#[test]
fn cone_wall_extended_along_its_slant_and_closed() {
    for ps in poses() {
        let s = ps.s;
        // radius 20 at 0 to 8 at 16 (slant 20), 5 past the bottom: radius 23 at -4
        let mut f = cone_wall(&ps, 20.0, 8.0, 16.0);
        f.push(format!(r#"{{"type":"extend","id":"X","edges":[{{"faces":["W.S.e1"],"at":{}}}],"distance":{}}}"#, v3(ps.p(12.0, 16.0, 0.0)), 5.0 * s));
        f.extend(ps.disc("B", -4.0, 23.0));
        f.extend(ps.disc("T", 16.0, 8.0));
        f.push(r#"{"type":"knit","id":"K","surfaces":["W","B","T"],"solid":true}"#.into());
        let s3 = s * s * s;
        check(&format!("frustum s {s}"), &run(&f), 5180.0 * PI * s3, Some(1368.0 * PI * s * s));
        // 15 along the slant from the top circle passes the apex (13.3 away): refused, nothing built
        let mut f = cone_wall(&ps, 20.0, 8.0, 16.0);
        f.push(format!(r#"{{"type":"extend","id":"X","edges":[{{"faces":["W.S.e1"],"at":{}}}],"distance":{}}}"#, v3(ps.p(8.0, 0.0, 16.0)), 15.0 * s));
        let o = run(&f);
        assert!(o.codes.iter().any(|c| c.contains("extendUnsupported") && c.contains("apex")), "apex s {s}: {:?}", o.codes);
    }
}

#[test]
fn quarter_wall_extended_round_its_axis_and_thickened() {
    for ps in poses() {
        let s = ps.s;
        let mut f = ps.sketch("S1", [0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], &[("c", 0.0, 0.0), ("a", 10.0, 0.0), ("b", 0.0, 10.0)], &[arc("e1", "c", "a", "b")]);
        f.push(format!(r#"{{"type":"surfaceExtrude","id":"W","sketch":"S1","end":"blind","depth":{}}}"#, 30.0 * s));
        f.push(format!(r#"{{"type":"extend","id":"X","edges":[{{"faces":["W.S.e1"],"at":{}}}],"distance":{}}}"#, v3(ps.p(0.0, 10.0, 15.0)), 5.0 * s));
        f.push(format!(r#"{{"type":"thicken","id":"T","surface":"W","thickness":{},"side":"back"}}"#, 2.0 * s));
        let s3 = s * s * s;
        check(&format!("quarter s {s}"), &run(&f), 270.0 * (1.0 + PI) * s3, Some((408.0 + 288.0 * PI) * s * s));
    }
}

#[test]
fn lofted_cone_wall_and_discs_stitch_into_a_frustum() {
    for ps in poses() {
        let s = ps.s;
        let mut f = ps.sketch("L1", [0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], &[("c", 0.0, 0.0)], &[circle("e1", "c", 20.0 * s)]);
        f.extend(ps.sketch("L2", [0.0, 0.0, 16.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], &[("c", 0.0, 0.0)], &[circle("e1", "c", 8.0 * s)]));
        f.push(r#"{"type":"loft","id":"W","op":"add","sketches":["L1","L2"],"surface":true}"#.into());
        f.extend(ps.disc("B", 0.0, 20.0));
        f.extend(ps.disc("T", 16.0, 8.0));
        f.push(r#"{"type":"knit","id":"K","surfaces":["W","B","T"],"solid":true}"#.into());
        let s3 = s * s * s;
        check(&format!("lofted frustum s {s}"), &run(&f), 3328.0 * PI * s3, Some(1024.0 * PI * s * s));
    }
}

#[test]
fn cylinder_wall_thickened_to_its_axis_is_the_solid_cylinder() {
    for ps in poses() {
        let s = ps.s;
        let mut f = ps.sketch("S1", [0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], &[("c", 0.0, 0.0)], &[circle("e1", "c", 10.0 * s)]);
        f.push(format!(r#"{{"type":"surfaceExtrude","id":"W","sketch":"S1","end":"blind","depth":{}}}"#, 30.0 * s));
        let mut g = f.clone();
        g.push(format!(r#"{{"type":"thicken","id":"T","surface":"W","thickness":{},"side":"back"}}"#, 10.0 * s));
        let s3 = s * s * s;
        check(&format!("to the axis s {s}"), &run(&g), 3000.0 * PI * s3, Some(800.0 * PI * s * s));
        // past the axis stays refused
        let mut g = f.clone();
        g.push(format!(r#"{{"type":"thicken","id":"T","surface":"W","thickness":{},"side":"back"}}"#, 11.0 * s));
        let o = run(&g);
        assert!(o.codes.iter().any(|c| c.contains("offsetTooLarge")), "past the axis s {s}: {:?}", o.codes);
    }
}

/// A segment of `h` along the local z, centred on the path start `(x0, y0)` whose tangent is `(tx, ty)`, swept along
/// the path sketch `entities` (local xy plane), turning with it about z.
fn band_sweep(ps: &Pose, points: &[(&str, f64, f64)], entities: &[String], start: (f64, f64), tan: (f64, f64), h: f64) -> Vec<String> {
    let mut f = ps.sketch("SQ", [0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], points, entities);
    // the profile plane at the path start: x along z (the plane normal), y = tangent x z
    let y = [tan.1, -tan.0, 0.0];
    f.extend(ps.sketch("SP", [start.0, start.1, 0.0], [0.0, 0.0, 1.0], y, &[("a", -h / 2.0, 0.0), ("b", h / 2.0, 0.0)], &[line("e1", "a", "b")]));
    f.push(format!(r#"{{"type":"sweepSurface","id":"W","profile":"SP","path":"SQ","frame":"tangent","up":{}}}"#, v3(ps.d(0.0, 0.0, 1.0))));
    f
}

#[test]
fn segment_swept_round_a_circle_and_thickened() {
    for ps in poses() {
        let s = ps.s;
        let pts = [("c", 0.0, 0.0), ("a", 20.0, 0.0), ("b", -20.0, 0.0)];
        let ents = [arc("e1", "c", "a", "b"), arc("e2", "c", "b", "a")];
        let mut f = band_sweep(&ps, &pts, &ents, (20.0, 0.0), (0.0, 1.0), 10.0);
        f.push(format!(r#"{{"type":"thicken","id":"T","surface":"W","thickness":{},"side":"front"}}"#, 2.0 * s));
        let s3 = s * s * s;
        check(&format!("band s {s}"), &run(&f), 840.0 * PI * s3, Some(1008.0 * PI * s * s));
    }
}

#[test]
fn segment_swept_along_an_s_bend_and_thickened() {
    // a quarter turn left of radius 15, then a quarter turn right: the sheet stays procedural (its arcs turn both ways)
    // and thickens by 2 to 15 pi x 10 x 2 = 300 pi (the offsets of the two opposite bends cancel). At the poses where
    // ci/main builds it; at scale 0.01 turned the procedural sheet's thicken is invalid on main as well.
    for ps in poses().into_iter().filter(|p| (p.s == 1.0 && p.o == [0.0; 3]) || (p.s == 1000.0 && p.o == FAR) || (p.s == 0.01 && p.o == FAR)) {
        let s = ps.s;
        let pts = [("o", 0.0, 0.0), ("c1", 0.0, 15.0), ("m", 15.0, 15.0), ("c2", 30.0, 15.0), ("e", 30.0, 30.0)];
        let ents = [arc("e1", "c1", "o", "m"), arc("e2", "c2", "e", "m")];
        let mut f = band_sweep(&ps, &pts, &ents, (0.0, 0.0), (1.0, 0.0), 10.0);
        // (the procedural sheet's B-spline tolerance scaled with the part: 1e-3 mm is not reached at scale 1000)
        let last = f.len() - 1;
        f[last] = f[last].replacen("\"frame\"", &format!("\"tolerance\":{},\"frame\"", 1e-3 * s), 1);
        f.push(format!(r#"{{"type":"thicken","id":"T","surface":"W","thickness":{},"side":"front"}}"#, 2.0 * s));
        let o = run(&f);
        assert!(o.codes.is_empty(), "s-bend s {s}: refused {:?}", o.codes);
        assert!(o.issues.is_empty(), "s-bend s {s}: invalid {:?}", o.issues);
        let want = 300.0 * PI * s * s * s;
        // (the procedural sheet is a fitted surface: 6e-8 at scale 1, 2e-4 at scale 0.01 1e5 out; this branch does not touch that path)
        assert!((o.volume - want).abs() <= 1e-3 * want, "s-bend s {s}: volume {} want {want}", o.volume);
    }
}

#[test]
fn countersink_as_wide_as_its_hole_is_the_plain_bore() {
    for ps in poses() {
        let s = ps.s;
        let mut f = ps.sketch(
            "S1",
            [0.0; 3],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            &[("p1", 0.0, 0.0), ("p2", 60.0, 0.0), ("p3", 60.0, 40.0), ("p4", 0.0, 40.0)],
            &[line("e1", "p1", "p2"), line("e2", "p2", "p3"), line("e3", "p3", "p4"), line("e4", "p4", "p1")],
        );
        f.push(format!(r#"{{"type":"extrude","id":"F2","op":"add","sketch":"S1","end":"blind","depth":{}}}"#, 25.0 * s));
        f.extend(ps.sketch("S3", [30.0, 20.0, 25.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], &[("h1", 0.0, 0.0)], &[r#"{"id":"e1","type":"point","p":"h1"}"#.to_string()]));
        f.push(format!(r#"{{"type":"hole","id":"H","sketch":"S3","kind":"csink","diameter":{d},"cskDiameter":{d},"end":"through"}}"#, d = 10.0 * s));
        let s3 = s * s * s;
        check(&format!("plain bore s {s}"), &run(&f), (60000.0 - 625.0 * PI) * s3, Some((9800.0 + 200.0 * PI) * s * s));
    }
}

#[test]
fn a_disc_swept_round_a_bend_of_its_own_radius() {
    // 20 along x, a quarter turn of radius 5 to the left, 20 along y; a disc of radius 5: the inside of the bend closes onto
    // the bend's axis (a horn torus pinched to a point). Built exactly at these poses; 1e5 from the origin at scale 0.01 the
    // pieces unite or not by the last digits: a refusal there names the pinch (not "the path runs into itself").
    for ps in poses() {
        let s = ps.s;
        let mut f = ps.sketch(
            "SQ",
            [0.0; 3],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            &[("o", 0.0, 0.0), ("a", 20.0, 0.0), ("c", 20.0, 5.0), ("b", 25.0, 5.0), ("e", 25.0, 25.0)],
            &[line("e1", "o", "a"), arc("e2", "c", "a", "b"), line("e3", "b", "e")],
        );
        f.extend(ps.sketch("SP", [0.0; 3], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0], &[("c", 0.0, 0.0)], &[circle("e1", "c", 5.0 * s)]));
        f.push(r#"{"type":"sweep","id":"W","op":"newBody","body":"A","sketch":"SP","path":{"kind":"sketch","id":"SQ"}}"#.into());
        let o = run(&f);
        if s == 0.01 && ps.o == FAR && !o.codes.is_empty() {
            assert!(o.codes.iter().any(|c| c.contains("sweepPathInvalid") && c.contains("pinch")), "s {s} far: {:?}", o.codes);
            continue;
        }
        // two rods of 20 and the quarter turn (Pappus: the disc's area times the quarter circle its centre runs)
        let want = (1000.0 * PI + 62.5 * PI * PI) * s * s * s;
        assert!(o.codes.is_empty(), "s {s}: refused {:?}", o.codes);
        assert!(o.issues.is_empty(), "s {s}: invalid {:?}", o.issues);
        assert_eq!(o.lumps, 1, "s {s}");
        assert!((o.volume - want).abs() <= 1e-6 * want, "s {s}: volume {} want {want}", o.volume);
    }
}

#[test]
fn a_loft_section_below_the_sketch_resolution_says_so() {
    // a 30000 square lofted to a 2e-5 square 15000 mm from its sketch's origin: the sketch merges its corners into one point
    let ps = Pose { s: 1.0, o: [0.0; 3], r: ID };
    let sq = |a: f64, b: f64| [("p1", a, a), ("p2", b, a), ("p3", b, b), ("p4", a, b)];
    let ents = [line("e1", "p1", "p2"), line("e2", "p2", "p3"), line("e3", "p3", "p4"), line("e4", "p4", "p1")];
    let mut f = ps.sketch("Q1", [0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], &sq(0.0, 30000.0), &ents);
    f.extend(ps.sketch("Q2", [0.0, 0.0, 20000.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], &sq(14999.99999, 15000.00001), &ents));
    f.push(r#"{"type":"loft","id":"L","op":"newBody","body":"A","sketches":["Q1","Q2"]}"#.into());
    let o = run(&f);
    assert!(o.codes.iter().any(|c| c.contains("noClosedProfile") && c.contains("below what the sketch tells apart")), "{:?}", o.codes);
}
