//! Table couples and slides (motion studies): a cam table from a cam hinge to a rocker hinge, read off a monotone cubic Hermite
//! curve (checked against this file's own evaluation of the same curve and exactly at every row), its inverse from the follower
//! side, the refusals (bad tables, a follower whose table has no single leader); a `slide` (concentric axes plus an axial drive)
//! driven both ways with limits, refused when its faces cannot share an axis, inside a closed loop, and as a couple leader; and a
//! valve train (crank -> cam linear, cam -> rocker table, rocker -> valve slide linear) over two crank turns.


use ck_model::features::mate::Xf;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, Tracer};
use ck_model::Part;

#[derive(Default)]
struct Noop;
impl Tracer for Noop {
    fn begin(&mut self, _label: &str) -> usize {
        0
    }
    fn relabel(&mut self, _id: usize, _label: &str) {}
    fn end(&mut self, _id: usize) {}
}
struct Exec {
    brep: Brep,
    labels: Noop,
}
impl FeatureExec for Exec {
    fn tracer(&mut self) -> Option<&mut dyn Tracer> {
        Some(&mut self.labels)
    }
    fn face_count(&self) -> Option<usize> {
        self.brep.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.brep.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.brep.exec(s, f)
    }
}

fn cylp(r: f64, h: f64) -> String {
    format!(
        r#"{{"format":"ck-part","version":1,"features":[
{{"type":"sketch","id":"F1","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}],"constraints":[]}},
{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{h}}}]}}"#
    )
}
fn ins(id: &str, part: &str, extra: &str) -> String {
    format!(r#"{{"type":"insertPart","id":"{id}","name":"{id}","part":{part}{extra}}}"#)
}
fn mate(id: &str, kind: &str, a: &str, b: &str, extra: &str) -> String {
    format!(r#"{{"type":"mate","id":"{id}","kind":"{kind}","a":"{a}","b":"{b}"{extra}}}"#)
}

use ck_core::linalg::Vec3;
use ck_json::Json;
use ck_model::features::motion;

struct Run {
    body: ck_topo::body::Body,
    asm: ck_model::features::mate::Assembly,
}

fn doc_text(features: &[String]) -> String {
    format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","))
}
fn run(features: &[String]) -> Run {
    let part = Part::parse(&doc_text(features)).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    assert!(r.errors.is_empty(), "{:?}", r.errors.iter().map(|e| e.error.describe()).collect::<Vec<_>>());
    Run { body: ex.brep.body.clone().unwrap(), asm: ex.brep.asm.clone() }
}
fn regen_errors(features: &[String]) -> Vec<String> {
    let part = Part::parse(&doc_text(features)).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    regen::regen(&part, &RegenOpts::default(), &mut ex).errors.iter().map(|e| e.error.describe()).collect()
}
fn near(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}
fn pose(d: &[(&str, f64)]) -> Vec<(String, f64)> {
    d.iter().map(|(k, v)| (k.to_string(), *v)).collect()
}
/// Rotation of a placement about +y, degrees in (-180, 180].
fn ang_y(p: &Xf) -> f64 {
    p.r[2].atan2(p.r[0]).to_degrees()
}
fn wrap180(d: f64) -> f64 {
    let m = d.rem_euclid(360.0);
    if m > 180.0 {
        m - 360.0
    } else {
        m
    }
}
fn place_of<'a>(p: &'a motion::Pose, id: &str) -> &'a Xf {
    &p.places.iter().find(|(c, _)| c == id).unwrap().1
}
fn code(p: &motion::Pose) -> Option<&str> {
    p.error.as_ref().map(|e| e.0.as_str())
}
fn couple(id: &str, leader: &str, follower: &str, extra: &str) -> String {
    format!(r#"{{"type":"mate","id":"{id}","kind":"couple","leader":"{leader}","follower":"{follower}"{extra}}}"#)
}
fn table_json(rows: &[(f64, f64)]) -> String {
    format!("[{}]", rows.iter().map(|(x, y)| format!("[{x},{y}]")).collect::<Vec<_>>().join(","))
}

// ------------------------------------------------------------------------------ the curve, evaluated independently

/// This file's own evaluation of the table curve (monotone cubic Hermite, Fritsch-Carlson slopes; see the kernel's couple_table
/// module for the definition), written from the formulas, in the power form `y0 + h (d0 t + c2 t^2 + c3 t^3)`.
fn reference(rows: &[(f64, f64)], period: Option<f64>, v: f64) -> Option<f64> {
    let mut pts: Vec<(f64, f64)> = rows.to_vec();
    if let Some(p) = period {
        if pts[pts.len() - 1].0 - pts[0].0 == p {
            pts.pop();
        }
    }
    let n = pts.len();
    // segments as (x0, y0, x1, y1); the periodic one closes to the first row one period on
    let mut seg: Vec<(f64, f64, f64, f64)> = (0..n - 1).map(|k| (pts[k].0, pts[k].1, pts[k + 1].0, pts[k + 1].1)).collect();
    if let Some(p) = period {
        seg.push((pts[n - 1].0, pts[n - 1].1, pts[0].0 + p, pts[0].1));
    }
    let chord = |s: &(f64, f64, f64, f64)| ((s.3 - s.1) / (s.2 - s.0), s.2 - s.0);
    let harmonic = |(d0, h0): (f64, f64), (d1, h1): (f64, f64)| -> f64 {
        if d0 * d1 <= 0.0 {
            0.0
        } else {
            let (a, b) = (2.0 * h1 + h0, h1 + 2.0 * h0);
            (a + b) / (a / d0 + b / d1)
        }
    };
    let one_sided = |(d0, h0): (f64, f64), (d1, h1): (f64, f64)| -> f64 {
        let d = ((2.0 * h0 + h1) * d0 - h0 * d1) / (h0 + h1);
        if d * d0 <= 0.0 {
            0.0
        } else if d0 * d1 < 0.0 && d.abs() > 3.0 * d0.abs() {
            3.0 * d0
        } else {
            d
        }
    };
    let slope = |k: usize| -> f64 {
        match period {
            Some(_) => harmonic(chord(&seg[(k + n - 1) % n]), chord(&seg[k % n])),
            None if k == 0 => one_sided(chord(&seg[0]), chord(&seg[1])),
            None if k == n - 1 => one_sided(chord(&seg[n - 2]), chord(&seg[n - 3])),
            None => harmonic(chord(&seg[k - 1]), chord(&seg[k])),
        }
    };
    let x0 = pts[0].0;
    let u = match period {
        Some(p) => x0 + (v - x0).rem_euclid(p),
        None if v < x0 || v > pts[n - 1].0 => return None,
        None => v,
    };
    let k = seg.iter().position(|s| u >= s.0 && u <= s.2)?;
    let s = seg[k];
    let (h, delta) = (s.2 - s.0, (s.3 - s.1) / (s.2 - s.0));
    let (d0, d1) = (slope(k), slope((k + 1) % n));
    let t = (u - s.0) / h;
    Some(s.1 + h * (d0 * t + (3.0 * delta - 2.0 * d0 - d1) * t * t + (d0 + d1 - 2.0 * delta) * t * t * t))
}

/// The leader value of a strictly monotone table for a follower value, by plain bisection on [`reference`] over the rows.
fn reference_inverse(rows: &[(f64, f64)], f: f64) -> f64 {
    let up = rows[1].1 > rows[0].1;
    let (mut a, mut b) = (rows[0].0, rows[rows.len() - 1].0);
    for _ in 0..200 {
        let m = 0.5 * (a + b);
        let below = reference(rows, None, m).unwrap() < f;
        if below == up {
            a = m;
        } else {
            b = m;
        }
    }
    0.5 * (a + b)
}

// ------------------------------------------------------------------------------ cam -> rocker

/// A cam lobe as a rocker angle (degrees) per cam angle (degrees): base circle, rise, nose, fall; unevenly spaced rows.
const CAM: &[(f64, f64)] = &[(0.0, 0.0), (60.0, 0.0), (100.0, 4.0), (140.0, 9.0), (175.0, 10.0), (220.0, 9.0), (260.0, 4.0), (300.0, 0.0)];

/// Cam `F2` on hinge `F5` (pivot `F1`), rocker `F3` on hinge `F6` (pivot `F4`), and `couples` (ids from `F7`).
fn cam_doc(couples: &[String]) -> Vec<String> {
    let cyl = cylp(5.0, 20.0);
    let mut f = vec![
        ins("F1", &cyl, r#","fixed":true"#),
        ins("F4", &cyl, r#","fixed":true,"dx":30"#),
        ins("F2", &cyl, r#","dx":3,"dy":5,"dz":0"#),
        ins("F3", &cyl, r#","dx":33,"dy":2,"dz":0"#),
        mate("F5", "hinge", "F2.S.e1@F2.1", "F2.S.e1@F1.1", ""),
        mate("F6", "hinge", "F2.S.e1@F3.1", "F2.S.e1@F4.1", ""),
    ];
    f.extend(couples.iter().cloned());
    f
}

#[test]
fn a_cam_table_drives_the_rocker_over_two_turns() {
    let r = run(&cam_doc(&[couple("F7", "F5", "F6", &format!(r#","table":{},"period":360"#, table_json(CAM)))]));
    // the curve the kernel built passes through every row exactly, in every period, and is C1 there
    let t = r.asm.couples[0].table.as_ref().unwrap();
    for &(x, y) in CAM {
        for k in -2..=3 {
            assert_eq!(t.eval(x + 360.0 * k as f64), Some(y), "row {x} + {k} periods");
        }
        let e = 1e-6;
        let (l, c, rr) = (t.eval(x - e).unwrap(), t.eval(x).unwrap(), t.eval(x + e).unwrap());
        assert!(near((c - l) / e, (rr - c) / e, 1e-4), "slope jumps at {x}: {} {}", (c - l) / e, (rr - c) / e);
    }
    // the kernel's curve against this file's own, densely (and off the grid)
    for i in 0..=7200 {
        let v = -360.0 + 0.1371 * i as f64;
        let (k, w) = (t.eval(v).unwrap(), reference(CAM, Some(360.0), v).unwrap());
        assert!(near(k, w, 1e-12), "curve at {v}: {k} vs {w}");
    }
    // poses over two turns of the cam, the rows among them
    let mut degs: Vec<f64> = (0..=288).map(|i| 2.5 * i as f64).collect();
    degs.extend(CAM.iter().flat_map(|(x, _)| [*x, x + 360.0]));
    let poses: Vec<_> = degs.iter().map(|d| pose(&[("F5", *d)])).collect();
    let ps = motion::solve_poses(&r.body, &r.asm, &poses).unwrap();
    for (d, p) in degs.iter().zip(&ps) {
        assert!(p.error.is_none(), "{d}: {:?} {:?}", p.error, p.conflict);
        assert!(near(wrap180(ang_y(place_of(p, "F2")) - d), 0.0, 1e-6), "cam at {d}: {}", ang_y(place_of(p, "F2")));
        let want = reference(CAM, Some(360.0), *d).unwrap();
        let got = ang_y(place_of(p, "F3"));
        assert!(near(got, want, 1e-6), "rocker at cam {d}: {got}, want {want}");
        if let Some(&(_, y)) = CAM.iter().find(|(x, _)| *x == d.rem_euclid(360.0)) {
            assert!(near(got, y, 1e-9), "rocker at row {d}: {got}, want {y}");
        }
    }
    // a sweep of the cam over two turns reaches the end (every step solved and checked)
    let s = motion::sweep(&r.body, &r.asm, "F5", 0.0, 720.0, &motion::SweepOpts { steps: 144, contact: motion::ContactOpts::off(), ..motion::SweepOpts::default() }).unwrap();
    assert!(matches!(s.stop, motion::StopReason::Range) && s.reached == 720.0, "{:?} {}", s.stop, s.reached);
}

/// A rocker curve that rises steadily (no period): it can be driven from the rocker.
const RISE: &[(f64, f64)] = &[(-30.0, -10.0), (0.0, 0.0), (20.0, 5.0), (45.0, 12.0), (80.0, 20.0)];

#[test]
fn a_steadily_rising_table_is_driven_from_its_follower() {
    let r = run(&cam_doc(&[couple("F7", "F5", "F6", &format!(r#","table":{}"#, table_json(RISE)))]));
    let fols = [0.0, 3.0, 5.0, 11.0, -7.5, 19.9, 12.0];
    let ps = motion::solve_poses(&r.body, &r.asm, &fols.iter().map(|f| pose(&[("F6", *f)])).collect::<Vec<_>>()).unwrap();
    for (f, p) in fols.iter().zip(&ps) {
        assert!(p.error.is_none(), "{f}: {:?} {:?}", p.error, p.conflict);
        let lead = reference_inverse(RISE, *f);
        assert!(near(ang_y(place_of(p, "F3")), *f, 1e-6), "rocker {f}: {}", ang_y(place_of(p, "F3")));
        assert!(near(wrap180(ang_y(place_of(p, "F2")) - lead), 0.0, 1e-6), "rocker {f}: cam {} want {lead}", ang_y(place_of(p, "F2")));
    }
    // the leader driven past the rows (no period) is refused, naming the couple
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F5", 90.0)]), pose(&[("F5", 10.0)]), pose(&[("F6", 25.0)])]).unwrap();
    assert_eq!(code(&ps[0]), Some("outOfRange"));
    assert_eq!(ps[0].conflict.as_ref().map(|c| c.coupling.as_str()), Some("F7"));
    assert!(ps[1].error.is_none(), "{:?}", ps[1].error);
    assert_eq!(code(&ps[2]), Some("coupleNotInvertible"), "{:?}", ps[2].conflict);
    assert!(ps[2].conflict.as_ref().unwrap().detail.contains("outside"));
    // both sides listed is a conflict as for a linear couple
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F5", 10.0), ("F6", 1.0)])]).unwrap();
    assert_eq!(code(&ps[0]), Some("mateConflict"));
}

#[test]
fn a_table_that_does_not_rise_steadily_is_refused_from_the_follower() {
    for (rows, period, why) in [(CAM, Some(360.0), "repeats"), (&[(0.0, 0.0), (10.0, 5.0), (20.0, 8.0), (30.0, 5.0)][..], None, "steadily")] {
        let p = period.map_or(String::new(), |p| format!(r#","period":{p}"#));
        let r = run(&cam_doc(&[couple("F7", "F5", "F6", &format!(r#","table":{}{p}"#, table_json(rows)))]));
        let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F6", 4.0)]), pose(&[("F5", 15.0)])]).unwrap();
        assert_eq!(code(&ps[0]), Some("coupleNotInvertible"));
        assert_eq!(ps[0].error.as_ref().unwrap().1.as_deref(), Some("F7"));
        let c = ps[0].conflict.as_ref().unwrap();
        assert_eq!((c.coupling.as_str(), c.mates.clone()), ("F7", vec!["F5".to_string(), "F6".to_string()]));
        assert!(c.detail.contains("F7") && c.detail.contains(why), "{}", c.detail);
        let j = ck_json::to_string(&ps[0].to_json());
        assert!(j.contains(r#""error":"coupleNotInvertible""#) && j.contains(r#""coupling":"F7""#) && j.contains(r#""detail":"#), "{j}");
        // the runner goes on: the leader driven is fine
        assert!(ps[1].error.is_none(), "{:?}", ps[1].error);
        // a sweep of the follower stops at once with the same reason
        let s = motion::sweep(&r.body, &r.asm, "F6", 0.0, 5.0, &motion::SweepOpts { contact: motion::ContactOpts::off(), ..motion::SweepOpts::default() }).unwrap();
        assert!(matches!(&s.stop, motion::StopReason::Solver { code } if code == "coupleNotInvertible"), "{:?}", s.stop);
        assert!(s.conflict.is_some());
    }
}

#[test]
fn bad_tables_are_refused_each_with_its_reason() {
    let good = table_json(CAM);
    let cases: Vec<(String, &str)> = vec![
        (r#","table":[[0,0],[1,1],[2,4]]"#.into(), "at least 4 rows"),
        (r#","table":[[0,0],[1,"x"],[2,4],[3,9]]"#.into(), "row 1 is not two finite numbers"),
        (r#","table":[[0,0],[1,1,1],[2,4],[3,9]]"#.into(), "row 1 is not two finite numbers"),
        (r#","table":[[0,0],[1,1],[1,4],[3,9]]"#.into(), "same leader value"),
        (r#","table":[[0,0],[2,1],[1,4],[3,9]]"#.into(), "rise strictly"),
        (format!(r#","table":{good},"period":0"#), "positive"),
        (format!(r#","table":{good},"period":-360"#), "positive"),
        (format!(r#","table":{good},"period":200"#), "more than the period"),
        (r#","table":[[0,0],[90,5],[180,8],[270,5],[360,1]],"period":360"#.into(), "differs"),
        (r#","table":[[0,0],[180,8],[270,5],[360,0]],"period":360"#.into(), "within one period"),
        (format!(r#","table":{good},"ratio":2"#), "not both"),
        (r#","period":360"#.into(), "needs a table"),
        (r#","table":5"#.into(), "list of"),
    ];
    for (extra, why) in cases {
        let errs = regen_errors(&cam_doc(&[couple("F7", "F5", "F6", &extra)]));
        assert!(errs.iter().any(|e| e.starts_with("coupleTableInvalid") && e.contains(why) && e.contains("F7")), "{extra}: {errs:?}");
    }
    // a closing row that repeats the first value is accepted (and dropped)
    let r = run(&cam_doc(&[couple("F7", "F5", "F6", r#","table":[[0,0],[90,5],[180,8],[270,5],[360,0]],"period":360"#)]));
    assert_eq!(r.asm.couples[0].table.as_ref().unwrap().x.len(), 4);
}

// ------------------------------------------------------------------------------ slide

/// Guide `F1` (fixed, radius 5 along y), pin `F2` (radius 3, 40 long, inserted off the axis), slide `F3` with `extra`.
fn slide_doc(extra: &str) -> Vec<String> {
    vec![
        ins("F1", &cylp(5.0, 20.0), r#","fixed":true"#),
        ins("F2", &cylp(3.0, 40.0), r#","dx":50,"dy":5,"dz":7"#),
        mate("F3", "slide", "F2.S.e1@F2.1", "F2.S.e1@F1.1", extra),
    ]
}
fn drivers(r: &Run) -> Json {
    motion::reply(&r.body, &r.asm, &ck_json::parse(r#"{"poses":[]}"#).unwrap()).get("drivers").cloned().unwrap()
}
fn slide_axis(r: &Run, mate: &str) -> Vec3 {
    let d = drivers(r);
    let e = d.as_arr().unwrap().iter().find(|e| e.get_str("mate") == Some(mate)).unwrap().clone();
    assert_eq!((e.get_str("kind"), e.get_str("unit")), (Some("distance"), Some("mm")), "{}", ck_json::to_string(&e));
    let a = e.get_arr("axis").unwrap();
    Vec3::new(a[0].as_f64().unwrap(), a[1].as_f64().unwrap(), a[2].as_f64().unwrap())
}

#[test]
fn a_slide_drives_a_pin_along_its_guide_and_back() {
    let r = run(&slide_doc(r#","min":-5,"max":25"#));
    let p0 = r.asm.components[1].place;
    // the zero pose: the pin on the guide's axis (x = z = 0), its height where the mate left it
    assert!(near(p0.t[0], 0.0, 1e-7) && near(p0.t[2], 0.0, 1e-7), "{:?}", p0.t);
    let u = slide_axis(&r, "F3");
    assert!(near(u.y.abs(), 1.0, 1e-12), "{u:?}");
    let vals: Vec<f64> = (0..=20).chain((0..20).rev()).map(|i| i as f64).chain([-5.0, 25.0, 12.5]).collect();
    let ps = motion::solve_poses(&r.body, &r.asm, &vals.iter().map(|v| pose(&[("F3", *v)])).collect::<Vec<_>>()).unwrap();
    for (v, p) in vals.iter().zip(&ps) {
        assert!(p.error.is_none(), "{v}: {:?}", p.error);
        let q = place_of(p, "F2");
        for k in 0..3 {
            let want = p0.t[k] + v * [u.x, u.y, u.z][k];
            assert!(near(q.t[k], want, 1e-9), "slide {v}: t{k} {} want {want}", q.t[k]);
        }
        assert!(q.r.iter().zip(&p0.r).all(|(a, b)| near(*a, *b, 1e-12)), "slide {v}: the pin turned");
        assert!(near(ang_y(place_of(p, "F1")), 0.0, 0.0) && place_of(p, "F1").t == [0.0; 3]);
    }
    // beyond a limit: refused, naming the slide; the sweep stops at the limit
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F3", 30.0)]), pose(&[("F3", -5.5)])]).unwrap();
    for p in &ps {
        assert_eq!(code(p), Some("outOfRange"));
        assert_eq!(p.error.as_ref().unwrap().1.as_deref(), Some("F3"));
    }
    let s = motion::sweep(&r.body, &r.asm, "F3", 0.0, 40.0, &motion::SweepOpts { tol: 0.005, contact: motion::ContactOpts::off(), ..motion::SweepOpts::default() }).unwrap();
    assert!(matches!(&s.stop, motion::StopReason::Limit(h) if h.mate == "F3" && h.bound == "max"), "{:?}", s.stop);
    assert!(near(s.reached, 25.0, 0.005), "{}", s.reached);
    let s = motion::sweep(&r.body, &r.asm, "F3", 0.0, -40.0, &motion::SweepOpts { tol: 0.005, contact: motion::ContactOpts::off(), ..motion::SweepOpts::default() }).unwrap();
    assert!(matches!(&s.stop, motion::StopReason::Limit(h) if h.mate == "F3" && h.bound == "min"), "{:?}", s.stop);
    assert!(near(s.reached, -5.0, 0.005), "{}", s.reached);
}

#[test]
fn a_slide_whose_faces_cannot_share_an_axis_is_refused() {
    // the pin turns on a fixed pivot 30 mm from the guide: its axis can never meet the guide's
    let f = vec![
        ins("F1", &cylp(5.0, 20.0), r#","fixed":true"#),
        ins("F4", &cylp(5.0, 20.0), r#","fixed":true,"dx":30"#),
        ins("F2", &cylp(3.0, 40.0), r#","dx":50,"dy":5,"dz":7"#),
        mate("F5", "hinge", "F2.S.e1@F2.1", "F2.S.e1@F4.1", ""),
        mate("F6", "slide", "F2.S.e1@F2.1", "F2.S.e1@F1.1", ""),
    ];
    let errs = regen_errors(&f);
    assert!(errs.iter().any(|e| e.starts_with("mateSlideNotCoaxial") && e.contains("F6") && e.contains("apart")), "{errs:?}");
    // a slide on a flat face: not an axis
    let f = vec![
        ins("F1", &cylp(5.0, 20.0), r#","fixed":true"#),
        ins("F2", &cylp(3.0, 40.0), r#","dx":50,"dy":5,"dz":7"#),
        mate("F3", "slide", "F2.C0@F2.1", "F2.S.e1@F1.1", ""),
    ];
    let errs = regen_errors(&f);
    assert!(errs.iter().any(|e| e.starts_with("mateGeometry") && e.contains("slide")), "{errs:?}");
}

#[test]
fn a_slide_leads_a_hinge_through_a_couple_both_ways() {
    let mut f = slide_doc("");
    f.extend([
        ins("F4", &cylp(5.0, 20.0), r#","fixed":true,"dx":30"#),
        ins("F5", &cylp(5.0, 20.0), r#","dx":33,"dy":2"#),
        mate("F6", "hinge", "F2.S.e1@F5.1", "F2.S.e1@F4.1", ""),
    ]);
    // linear: 3 degrees per mm
    let mut lin = f.clone();
    lin.push(couple("F7", "F3", "F6", r#","ratio":3"#));
    let r = run(&lin);
    let p0 = r.asm.components[1].place;
    let u = slide_axis(&r, "F3");
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F3", 10.0)]), pose(&[("F3", -4.0)])]).unwrap();
    for (v, p) in [10.0, -4.0].iter().zip(&ps) {
        assert!(p.error.is_none(), "{v}: {:?}", p.error);
        assert!(near(ang_y(place_of(p, "F5")), 3.0 * v, 1e-6));
        assert!(near(place_of(p, "F2").t[1] - p0.t[1], v * u.y, 1e-9));
    }
    // a table from the slide (mm) to the hinge (degrees), and the hinge driven: the slide found from it
    let rows = [(0.0, 0.0), (5.0, 10.0), (10.0, 25.0), (20.0, 40.0)];
    let mut tab = f.clone();
    tab.push(couple("F7", "F3", "F6", &format!(r#","table":{}"#, table_json(&rows))));
    let r = run(&tab);
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F3", 7.5)]), pose(&[("F6", 30.0)])]).unwrap();
    assert!(ps.iter().all(|p| p.error.is_none()), "{:?}", ps.iter().map(|p| (&p.error, &p.conflict)).collect::<Vec<_>>());
    assert!(near(ang_y(place_of(&ps[0], "F5")), reference(&rows, None, 7.5).unwrap(), 1e-6));
    let s = reference_inverse(&rows, 30.0);
    assert!(near(ang_y(place_of(&ps[1], "F5")), 30.0, 1e-6));
    assert!(near(place_of(&ps[1], "F2").t[1] - p0.t[1], s * u.y, 1e-6), "{} want {}", place_of(&ps[1], "F2").t[1] - p0.t[1], s * u.y);
}

// ------------------------------------------------------------------------------ a slide in a closed loop (slider-crank)

fn part(f: &str) -> String {
    format!(r#"{{"format":"ck-part","version":1,"features":[{f}]}}"#)
}
fn rect_sk(id: &str, x0: f64, x1: f64, z0: f64, z1: f64) -> String {
    format!(
        r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":{x0},"y":{z0}}},{{"id":"p2","x":{x1},"y":{z0}}},{{"id":"p3","x":{x1},"y":{z1}}},{{"id":"p4","x":{x0},"y":{z1}}}],
"entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}}"#
    )
}
fn circle_sk(id: &str, plane: &str, x: f64, y: f64, r: f64) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"{plane}"}},"points":[{{"id":"c","x":{x},"y":{y}}}],"entities":[{{"type":"circle","id":"e1","c":"c","r":{r}}}],"constraints":[]}}"#)
}
fn extrude(id: &str, sk: &str, op: &str, end: &str, depth: f64) -> String {
    format!(r#"{{"type":"extrude","id":"{id}","op":"{op}","sketch":"{sk}","end":"{end}","depth":{depth}}}"#)
}
/// A 5 thick plate (y 0..5) along x with round holes along y (`F4`, `F6`, ... in hole order).
fn plate(x0: f64, x1: f64, holes: &[f64], hole_r: f64) -> String {
    let mut f = vec![rect_sk("F1", x0, x1, -5.0, 5.0), extrude("F2", "F1", "add", "blind", 5.0)];
    for (k, hx) in holes.iter().enumerate() {
        let (sk, ex) = (format!("F{}", 3 + 2 * k), format!("F{}", 4 + 2 * k));
        f.push(circle_sk(&sk, "top", *hx, 0.0, hole_r));
        f.push(extrude(&ex, &sk, "cut", "throughBoth", 5.0));
    }
    part(&f.join(","))
}
/// Ground plate with a pivot pin of radius 3 along y at the origin (`F4.S.e1`).
fn ground() -> String {
    part(&[rect_sk("F1", -60.0, 60.0, -20.0, 20.0), extrude("F2", "F1", "add", "blind", 5.0), circle_sk("F3", "top", 0.0, 0.0, 3.0), extrude("F4", "F3", "add", "blind", 10.0)].join(","))
}
/// A cylinder of radius 6 along x (x 0..len); with `pin`, a pin hole along y at x = pin (`F4.S.e1`).
fn cyl_x(len: f64, pin: Option<f64>) -> String {
    let mut f = vec![circle_sk("F1", "yz", 0.0, 0.0, 6.0), extrude("F2", "F1", "add", "blind", len)];
    if let Some(px) = pin {
        f.push(circle_sk("F3", "top", px, 0.0, 2.2));
        f.push(extrude("F4", "F3", "cut", "throughBoth", 20.0));
    }
    part(&f.join(","))
}

#[test]
fn a_piston_on_a_slide_closes_a_slider_crank() {
    let (r, l) = (25.0, 90.0);
    let f = vec![
        ins("F1", &ground(), r#","fixed":true"#),
        ins("F2", &plate(-r - 6.0, r + 6.0, &[0.0, r, -r], 3.2), r#","dy":5"#),
        ins("F10", &plate(-5.0, l + 5.0, &[0.0, l], 2.2), &format!(r#","dx":{r},"dy":12"#)),
        ins("F11", &cyl_x(16.0, Some(8.0)), &format!(r#","dx":{},"dy":14.5"#, r + l - 8.0)),
        ins("F12", &cyl_x(400.0, None), r#","dx":-150,"dy":14.5,"fixed":true"#),
        mate("F100", "hinge", "F4.S.e1@F2.1", "F4.S.e1@F1.1", r#","a2":"F2.C0@F2.1","b2":"F2.C1@F1.1""#),
        mate("F200", "hinge", "F4.S.e1@F10.1", "F6.S.e1@F2.1", ""),
        mate("F201", "distance", "F2.C0@F10.1", "F2.C1@F2.1", r#","distance":2"#),
        mate("F202", "hinge", "F6.S.e1@F10.1", "F4.S.e1@F11.1", ""),
        mate("F203", "slide", "F2.S.e1@F11.1", "F2.S.e1@F12.1", ""),
    ];
    let run_ = run(&f);
    let want = |deg: f64| {
        let a = deg.to_radians();
        r * a.cos() + (l * l - (r * a.sin()).powi(2)).sqrt()
    };
    let degs: Vec<f64> = (0..=72).map(|i| 5.0 * i as f64).collect();
    let mut runner = motion::Runner::new(&run_.body, &run_.asm);
    let si = runner.br.asm.mates.iter().position(|m| m.id == "F203").unwrap();
    for d in &degs {
        let res = runner.solve(&pose(&[("F100", *d)]));
        assert!(res.is_ok(), "{d}: {res:?} {:?}", runner.loop_conflict);
        let pin = runner.br.asm.components.iter().find(|c| c.id == "F11").unwrap().place.point(Vec3::new(8.0, 0.0, 0.0));
        assert!(near(pin.x, want(*d), 1e-6) && near(pin.z, 0.0, 1e-6) && near(pin.y, 14.5, 1e-6), "{d}: pin {pin:?} want x {}", want(*d));
        // the slide's own value is the piston's travel from where the mate was made
        let v = ck_model::features::mate_kinds::drive_value(&runner.br, &runner.br.asm.mates[si]).unwrap();
        let x0 = want(0.0);
        assert!(near(v.abs(), (want(*d) - x0).abs(), 1e-6), "{d}: slide value {v}, travel {}", want(*d) - x0);
    }
}

// ------------------------------------------------------------------------------ a valve train

const ARM: f64 = 40.0;

/// Crank `F5` on hinge `F10`, cam `F6` on `F11` (half the crank's speed), rocker `F7` on `F12` (the cam table), valve `F8` on
/// slide `F13` in its guide (lift = ARM x the rocker's turn in radians: ARM pi / 180 mm per degree).
fn valve_doc() -> Vec<String> {
    let cyl = cylp(5.0, 20.0);
    vec![
        ins("F1", &cyl, r#","fixed":true"#),
        ins("F2", &cyl, r#","fixed":true,"dx":40"#),
        ins("F3", &cyl, r#","fixed":true,"dx":80"#),
        ins("F4", &cyl, r#","fixed":true,"dx":120"#),
        ins("F5", &cyl, r#","dx":3,"dy":1"#),
        ins("F6", &cyl, r#","dx":43,"dy":1"#),
        ins("F7", &cyl, r#","dx":83,"dy":1"#),
        ins("F8", &cylp(3.0, 60.0), r#","dx":125,"dy":10,"dz":4"#),
        mate("F10", "hinge", "F2.S.e1@F5.1", "F2.S.e1@F1.1", ""),
        mate("F11", "hinge", "F2.S.e1@F6.1", "F2.S.e1@F2.1", ""),
        mate("F12", "hinge", "F2.S.e1@F7.1", "F2.S.e1@F3.1", ""),
        mate("F13", "slide", "F2.S.e1@F8.1", "F2.S.e1@F4.1", r#","min":-1,"max":8"#),
        couple("F14", "F10", "F11", r#","ratio":0.5"#),
        couple("F15", "F11", "F12", &format!(r#","table":{},"period":360"#, table_json(CAM))),
        couple("F16", "F12", "F13", &format!(r#","ratio":{}"#, ARM * std::f64::consts::PI / 180.0)),
    ]
}

#[test]
fn a_valve_train_lifts_the_valve_by_the_rocker_over_two_crank_turns() {
    let r = run(&valve_doc());
    let p0 = r.asm.components[7].place;
    let u = slide_axis(&r, "F13");
    let degs: Vec<f64> = (0..=144).map(|i| 5.0 * i as f64).collect();
    let ps = motion::solve_poses(&r.body, &r.asm, &degs.iter().map(|d| pose(&[("F10", *d)])).collect::<Vec<_>>()).unwrap();
    for (d, p) in degs.iter().zip(&ps) {
        assert!(p.error.is_none(), "{d}: {:?} {:?}", p.error, p.conflict);
        let cam = ang_y(place_of(p, "F6"));
        assert!(near(wrap180(cam - 0.5 * d), 0.0, 1e-6), "crank {d}: cam {cam}");
        let rocker = ang_y(place_of(p, "F7"));
        let want_rocker = reference(CAM, Some(360.0), 0.5 * d).unwrap();
        assert!(near(rocker, want_rocker, 1e-6), "crank {d}: rocker {rocker} want {want_rocker}");
        let q = place_of(p, "F8");
        let lift = (Vec3::new(q.t[0], q.t[1], q.t[2]) - Vec3::new(p0.t[0], p0.t[1], p0.t[2])).dot(u);
        // the valve's lift against the rocker the parts show (independent of the couple's own numbers) and the closed form
        assert!(near(lift, ARM * rocker.to_radians(), 1e-6), "crank {d}: lift {lift} vs arm x rocker {}", ARM * rocker.to_radians());
        assert!(near(lift, ARM * want_rocker.to_radians(), 1e-6));
        // the valve stays on its guide's axis
        assert!(near(q.t[0], p0.t[0], 1e-9) && near(q.t[2], p0.t[2], 1e-9));
    }
    let s = motion::sweep(&r.body, &r.asm, "F10", 0.0, 720.0, &motion::SweepOpts { steps: 144, contact: motion::ContactOpts::off(), ..motion::SweepOpts::default() }).unwrap();
    assert!(matches!(s.stop, motion::StopReason::Range) && s.reached == 720.0, "{:?} {}", s.stop, s.reached);
    // the valve listed alone: the rocker is turned back from it (linear inverse), but the cam table repeats, so no single cam
    // angle gives that rocker angle: refused, naming the table couple
    let ps = motion::solve_poses(&r.body, &r.asm, &[pose(&[("F10", 200.0)]), pose(&[("F13", 1.0)])]).unwrap();
    assert!(ps[0].error.is_none());
    assert_eq!(code(&ps[1]), Some("coupleNotInvertible"), "{:?}", ps[1].conflict);
    assert_eq!(ps[1].conflict.as_ref().unwrap().coupling, "F15");
}
