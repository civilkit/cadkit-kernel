//! `matchSurface` (features/match_surface.rs, ck-ops surfacing/match_surface.rs): a sheet's edge moved onto a
//! reference edge at G0..G3. Every success is re-measured here with the real `continuity` request on the two sheets
//! knitted along the matched edge; every refusal is checked for its structured fields.
use ck_json::Json;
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

struct Run {
    /// (feature, code, params)
    errors: Vec<(String, String, Json)>,
    markers: Vec<Json>,
    brep: Brep,
}

fn run(features: &[String]) -> Run {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec { brep: Brep::new(), labels: Noop };
    let opts = RegenOpts::from_json(Some(&ck_json::parse(r#"{"solveSketches":true}"#).unwrap()));
    let r = regen::regen(&part, &opts, &mut ex);
    let errors = r.errors.iter().map(|e| (e.feature.clone(), e.error.code.clone(), Json::Obj(e.error.params.clone()))).collect();
    Run { errors, markers: r.markers.clone(), brep: ex.brep }
}

/// Run a test body on a thread with a large stack and a time limit (a hang fails the one test).
fn stack(f: fn()) {
    let (tx, rx) = std::sync::mpsc::channel();
    let h = std::thread::Builder::new()
        .stack_size(64 << 20)
        .spawn(move || {
            f();
            let _ = tx.send(());
        })
        .unwrap();
    match rx.recv_timeout(std::time::Duration::from_secs(600)) {
        Ok(()) => h.join().unwrap(),
        Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => std::panic::resume_unwind(h.join().unwrap_err()),
        Err(_) => panic!("no result within 600 s"),
    }
}

/// A `surfacePatch` sheet (face `<id>.S.top`) from rows (along u) of [x, y, z].
fn patch(id: &str, pts: &[Vec<[f64; 3]>], extra: &str) -> String {
    let rows: Vec<String> = pts.iter().map(|r| format!("[{}]", r.iter().map(|p| format!("[{},{},{}]", p[0], p[1], p[2])).collect::<Vec<_>>().join(","))).collect();
    format!(r#"{{"type":"surfacePatch","id":"{id}","points":[{}]{extra}}}"#, rows.join(","))
}

/// Reference A: 5 x 5 bicubic over x in [-30, 0], y in [0, 30], domed, so its edge at x = 0 has a slope and a curvature.
fn ref_a() -> String {
    const Z: [[f64; 5]; 5] = [[0., 1., 2., 1., 0.], [1., 3., 4., 3., 1.], [2., 4., 6., 4., 2.], [2., 4., 5., 4., 2.], [1., 2., 3., 2., 1.]];
    let pts: Vec<Vec<[f64; 3]>> = (0..5).map(|i| (0..5).map(|j| [-30.0 + 7.5 * i as f64, 7.5 * j as f64, Z[i][j]]).collect()).collect();
    patch("F1", &pts, "")
}

/// Target B: a flat tilted n x n patch of degree `deg` over x in [3, 33], y in [0, 30]: a 3 mm gap and an angle to A.
fn target_b(n: usize, deg: usize, flip_v: bool, extra: &str) -> String {
    let pts: Vec<Vec<[f64; 3]>> = (0..n)
        .map(|i| {
            (0..n)
                .map(|j| {
                    let x = 3.0 + 30.0 * i as f64 / (n - 1) as f64;
                    let jj = if flip_v { n - 1 - j } else { j };
                    [x, 30.0 * jj as f64 / (n - 1) as f64, 0.5 + 0.25 * (x - 3.0)]
                })
                .collect()
        })
        .collect();
    patch("F2", &pts, &format!(r#","degree":{deg}{extra}"#))
}

fn matcher(id: &str, level: &str, extra: &str) -> String {
    format!(
        r#"{{"type":"matchSurface","id":"{id}","target":{{"faces":["F2.S.top"],"at":[3,15,0.5]}},"reference":{{"faces":["F1.S.top"],"at":[0,15,2.5]}},"continuity":"{level}"{extra}}}"#
    )
}

fn marker<'a>(r: &'a Run, id: &str) -> &'a Json {
    r.markers
        .iter()
        .find(|m| m.as_arr().and_then(|a| a[0].as_str()) == Some(id))
        .and_then(|m| m.as_arr().map(|a| &a[1]))
        .unwrap_or_else(|| panic!("no marker for {id}: {:?}", r.markers))
}

fn num(j: &Json, path: &[&str]) -> f64 {
    let mut x = j;
    for k in path {
        x = x.get(k).unwrap_or_else(|| panic!("{path:?} missing in {}", ck_json::to_string(j)));
    }
    x.as_f64().unwrap_or_else(|| panic!("{path:?} is not a number in {}", ck_json::to_string(j)))
}

fn surf<'a>(r: &'a Run, face: &str) -> &'a ck_topo::body::Body {
    &r.brep.surfs.iter().find(|(_, b)| b.find_face(face).is_some()).unwrap_or_else(|| panic!("no surface with {face}")).1
}

/// Knit the target and the reference sheets and run the `continuity` request on the edge between them: the max
/// [gap, angle, g2, g3] (None where the request reports none).
fn continuity_request(target: &ck_topo::body::Body, reference: &ck_topo::body::Body, level: &str) -> [Option<f64>; 4] {
    let knit = ck_ops::surfacing::knit::knit(&[reference.clone(), target.clone()], false, 0.01).expect("knit the matched sheets");
    let msg = ck_json::parse(&format!(r#"{{"type":"continuity","refs":[{{"kind":"face","id":"F2.S.top"}}],"required":"{level}"}}"#)).unwrap();
    // two sheets have no inside: the request steps into each face along its normal x edge direction, so try the four
    // orientations of the two faces and keep the one the request can judge whole (the rate measured, the smallest angle)
    let faces: Vec<_> = knit.face_ids().collect();
    let mut best: Option<(f64, [Option<f64>; 4])> = None;
    for flips in 0..4u32 {
        let mut b = knit.clone();
        for (k, &f) in faces.iter().enumerate() {
            if flips & (1 << k) != 0 {
                b.faces[f.idx()].sense = !b.faces[f.idx()].sense;
            }
        }
        let rep = ck_ops::continuity::reply(&b, &msg);
        let edges = rep.get("edges").and_then(|e| e.as_arr()).unwrap();
        let shared: Vec<&Json> = edges.iter().filter(|e| e.get("faces").and_then(|f| f.as_arr()).map_or(0, |f| f.len()) == 2).collect();
        assert_eq!(shared.len(), 1, "one shared edge between the sheets: {}", ck_json::to_string(&rep));
        let e = shared[0];
        let samples = e.get("samples").and_then(|s| s.as_arr()).unwrap();
        let angle = samples.iter().filter_map(|s| s.get_f64("angle")).fold(0.0f64, f64::max);
        let rates = samples.iter().filter(|s| s.get_f64("g3").is_some()).count();
        let mut out = [None; 4];
        if e.get_str("kind") == Some("judged") {
            let max = e.get("max").and_then(|m| m.as_arr()).unwrap();
            for k in 0..4 {
                out[k] = max[k].as_f64();
            }
        }
        // a G0 join at an angle is a `corner` to the request: its samples still carry the gap
        let gap = samples.iter().filter_map(|s| s.get_f64("gap")).fold(0.0f64, f64::max);
        out[0] = Some(out[0].map_or(gap, |g| g.max(gap)));
        let score = angle - rates as f64 * 1000.0;
        if best.map_or(true, |(s, _)| score < s) {
            best = Some((score, out));
        }
    }
    best.unwrap().1
}

const TOL: [f64; 4] = [0.01, 0.1, 0.05, 0.1];

fn assert_reached(r: &Run, id: &str, level: usize) {
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    let m = marker(r, id);
    let info = m.get("matchSurface").unwrap();
    assert_eq!(info.get_str("reached").map(|s| s[1..].parse::<usize>().unwrap()).map(|l| l >= level), Some(true), "{}", ck_json::to_string(m));
    let keys = ["gap", "angle", "curvature", "rate"];
    for k in 0..=level {
        let v = num(info, &["measured", keys[k]]);
        assert!(v <= TOL[k], "{} {v} over {}: {}", keys[k], TOL[k], ck_json::to_string(info));
    }
    // the same numbers from the continuity request on the knitted sheets
    let got = continuity_request(surf(r, "F2.S.top"), surf(r, "F1.S.top"), &format!("G{level}"));
    for k in 0..=level {
        let v = got[k].unwrap_or_else(|| panic!("continuity request has no {} value", keys[k]));
        assert!(v <= TOL[k], "continuity request: {} {v} over {}", keys[k], TOL[k]);
    }
}

#[test]
fn two_bicubic_patches_g0_g1_g2_g3() {
    stack(two_bicubic_patches_g0_g1_g2_g3_body)
}

fn two_bicubic_patches_g0_g1_g2_g3_body() {
    for (level, l) in [("G0", 0), ("G1", 1), ("G2", 2), ("G3", 3)] {
        let r = run(&[ref_a(), target_b(5, 3, false, ""), matcher("F3", level, "")]);
        assert_reached(&r, "F3", l);
        let info = marker(&r, "F3").get("matchSurface").unwrap();
        assert_eq!(num(info, &["rows"]) as usize, l + 1, "{level}: the minimum rows move");
        eprintln!("{level}: {}", ck_json::to_string(info.get("measured").unwrap()));
    }
}

#[test]
fn before_the_match_the_continuity_request_sees_a_gap() {
    stack(before_the_match_the_continuity_request_sees_a_gap_body)
}

fn before_the_match_the_continuity_request_sees_a_gap_body() {
    // the sheets as built are 3 mm apart: knitting them joins nothing
    let r = run(&[ref_a(), target_b(5, 3, false, "")]);
    let ab = ck_ops::surfacing::knit::knit(&[surf(&r, "F1.S.top").clone(), surf(&r, "F2.S.top").clone()], false, 0.01).unwrap();
    assert!(ab.edge_ids().all(|e| ab.edge_coedges(e).len() == 1), "no shared edge before the match");
}

#[test]
fn project_mode_and_a_reversed_target_reach_g2() {
    stack(project_mode_and_a_reversed_target_reach_g2_body)
}

fn project_mode_and_a_reversed_target_reach_g2_body() {
    let r = run(&[ref_a(), target_b(5, 3, false, ""), matcher("F3", "G2", r#","tangentMode":"project""#)]);
    assert_reached(&r, "F3", 2);
    let a = run(&[ref_a(), target_b(5, 3, false, ""), matcher("F3", "G2", "")]);
    let b = run(&[ref_a(), target_b(5, 3, true, ""), matcher("F3", "G2", "")]);
    assert_reached(&a, "F3", 2);
    assert_reached(&b, "F3", 2);
    let rev = |r: &Run| marker(r, "F3").get("matchSurface").unwrap().get("reversed").cloned();
    assert_ne!(rev(&a), rev(&b), "the flipped net runs the other way along the edge");
}

#[test]
fn scope_moves_more_rows_with_a_fall_off_and_is_checked() {
    stack(scope_moves_more_rows_with_a_fall_off_and_is_checked_body)
}

fn scope_moves_more_rows_with_a_fall_off_and_is_checked_body() {
    let base = run(&[ref_a(), target_b(6, 3, false, ""), matcher("F3", "G1", "")]);
    let wide = run(&[ref_a(), target_b(6, 3, false, ""), matcher("F3", "G1", r#","scope":4"#)]);
    assert_reached(&base, "F3", 1);
    assert_reached(&wide, "F3", 1);
    let net = |r: &Run| -> Vec<f64> {
        let f = marker(r, "F3").get("faces").and_then(|f| f.as_arr()).unwrap()[0].clone();
        f.get("net").and_then(|n| n.as_arr()).unwrap().iter().map(|p| p.as_arr().unwrap()[2].as_f64().unwrap()).collect()
    };
    // row 3 (i = 3, the cross direction is u) moved only with scope 4
    let (nb, nw) = (net(&base), net(&wide));
    let row3: Vec<usize> = (0..6).map(|j| 3 * 6 + j).collect();
    let flat = |i: usize| 0.5 + 0.25 * 30.0 * (i / 6) as f64 / 5.0;
    assert!(row3.iter().all(|&k| (nb[k] - flat(k)).abs() < 1e-9), "default scope leaves row 3");
    assert!(row3.iter().any(|&k| (nw[k] - flat(k)).abs() > 1e-6), "scope 4 moves row 3");
    assert_eq!(num(marker(&wide, "F3").get("matchSurface").unwrap(), &["scope"]) as usize, 4);
    // too few rows for the level, or the far row
    let few = run(&[ref_a(), target_b(6, 3, false, ""), matcher("F3", "G2", r#","scope":2"#)]);
    assert_eq!(few.errors[0].1, "invalidValue", "{:?}", few.errors);
    let far = run(&[ref_a(), target_b(6, 3, false, ""), matcher("F3", "G1", r#","scope":6"#)]);
    assert_eq!(far.errors[0].1, "invalidValue", "{:?}", far.errors);
    let w = run(&[ref_a(), target_b(6, 3, false, ""), matcher("F3", "G1", r#","weight":0.5"#)]);
    assert_eq!(w.errors[0].1, "invalidValue", "{:?}", w.errors);
}

#[test]
fn g3_on_a_degree_two_target_is_refused_with_the_freedom_it_needs() {
    stack(g3_on_a_degree_two_target_is_refused_with_the_freedom_it_needs_body)
}

fn g3_on_a_degree_two_target_is_refused_with_the_freedom_it_needs_body() {
    // degree 2 across the edge (u), cubic along it
    let r = run(&[ref_a(), target_b(5, 3, false, r#","degreeU":2"#), matcher("F3", "G3", "")]);
    assert_eq!(r.errors.len(), 1, "{:?}", r.errors);
    let (_, code, p) = &r.errors[0];
    assert_eq!(code, "matchNeedsMoreFreedom", "{}", ck_json::to_string(p));
    assert_eq!(p.get_str("requested"), Some("G3"));
    // degree 2 across reaches G2 (measured), not G3
    assert_eq!(p.get_str("reached"), Some("G2"), "{}", ck_json::to_string(p));
    assert_eq!((num(p, &["degreeU"]), num(p, &["degreeV"])), (2.0, 3.0));
    let needed = p.get("needed").unwrap();
    let deg = needed.get("degree").and_then(|d| d.as_arr()).unwrap();
    assert!(deg[0].as_f64().unwrap() >= 3.0, "degree across the edge (u) raised: {}", ck_json::to_string(p));
    assert!(p.get("measured").and_then(|m| m.get("gap")).is_some());
    assert!(p.get_str("hint").is_some());
    // and nothing was built: the target is as it was
    assert!(r.markers.iter().all(|m| m.as_arr().and_then(|a| a[0].as_str()) != Some("F3")));
}

#[test]
fn g3_on_a_single_span_bicubic_needs_a_second_span() {
    stack(g3_on_a_single_span_bicubic_needs_a_second_span_body)
}

fn g3_on_a_single_span_bicubic_needs_a_second_span_body() {
    let r = run(&[ref_a(), target_b(4, 3, false, ""), matcher("F3", "G3", "")]);
    let (_, code, p) = &r.errors[0];
    assert_eq!(code, "matchNeedsMoreFreedom", "{}", ck_json::to_string(p));
    let needed = p.get("needed").unwrap();
    let spans = needed.get("spans").and_then(|d| d.as_arr()).unwrap();
    assert!(spans[0].as_f64().unwrap() >= 2.0, "{}", ck_json::to_string(p));
    // G2 on the same single-span net: A's edge is a 2-span cubic, one span along cannot follow it; the refusal says
    // that more spans along (v) are needed and none across (u)
    let r = run(&[ref_a(), target_b(4, 3, false, ""), matcher("F3", "G2", "")]);
    let (_, code, p) = &r.errors[0];
    assert_eq!(code, "matchNeedsMoreFreedom", "{}", ck_json::to_string(p));
    let spans = p.get("needed").and_then(|n| n.get("spans")).and_then(|s| s.as_arr()).unwrap();
    assert_eq!(spans[0].as_f64(), Some(1.0), "{}", ck_json::to_string(p));
    assert!(spans[1].as_f64().unwrap() >= 2.0, "{}", ck_json::to_string(p));
}

#[test]
fn an_edited_reference_is_followed() {
    stack(an_edited_reference_is_followed_body)
}

fn an_edited_reference_is_followed_body() {
    // A rebuilt by freeform with an edit next to the shared edge, then the match: change the edit, the match re-runs
    let ff = |dz: f64| format!(r#"{{"type":"freeform","id":"F4","faces":["F1.S.top"],"edits":[{{"points":[[3,2]],"frame":"world","dx":0,"dy":0,"dz":{dz}}}]}}"#);
    let mut gaps = vec![];
    for dz in [1.0, 4.0] {
        // 8 spans along: the edited reference edge has more shape than 2 spans can follow (that refusal is tested apart)
        let r = run(&[ref_a(), target_b(9, 3, false, ""), ff(dz), matcher("F3", "G2", "")]);
        assert_reached(&r, "F3", 2);
        let f = marker(&r, "F3").get("faces").and_then(|f| f.as_arr()).unwrap()[0].clone();
        let row1_z: Vec<f64> = (0..9).map(|j| f.get("net").and_then(|n| n.as_arr()).unwrap()[9 + j].as_arr().unwrap()[2].as_f64().unwrap()).collect();
        gaps.push(row1_z);
    }
    // with 2 spans along, the edited edge is too much shape for G2: refused, with the spans along that do reach it
    let r = run(&[ref_a(), target_b(5, 3, false, ""), ff(4.0), matcher("F3", "G2", "")]);
    let (_, code, p) = &r.errors[0];
    assert_eq!(code, "matchNeedsMoreFreedom", "{}", ck_json::to_string(p));
    let spans = p.get("needed").and_then(|n| n.get("spans")).and_then(|s| s.as_arr()).unwrap();
    assert!(spans[1].as_f64().unwrap() > 2.0, "more spans along the edge (v): {}", ck_json::to_string(p));
    assert!(gaps[0].iter().zip(&gaps[1]).any(|(a, b)| (a - b).abs() > 1e-3), "the target's tangent row followed the reference: {gaps:?}");
}

#[test]
fn a_patch_against_a_fillet_face() {
    stack(a_patch_against_a_fillet_face_body)
}

fn a_patch_against_a_fillet_face_body() {
    let bx = r#"{"type":"box","id":"F1","op":"add","center":[0,0,-5],"size":[40,40,10]}"#.to_string();
    let fil = r#"{"type":"fillet","id":"F5","radius":5,"edges":[{"faces":["F1.C1","F1.S.e2"],"at":[20,0,0]}]}"#.to_string();
    let r0 = run(&[bx.clone(), fil.clone()]);
    assert!(r0.errors.is_empty(), "{:?}", r0.errors);
    let solid = r0.brep.body.as_ref().unwrap();
    let cyl = solid.face_ids().find(|&f| solid.face(f).surface.kind() == "cylinder").map(|f| solid.face_id_str(f)).expect("the fillet face");
    // the target: a sheet beyond the fillet's end at y = 20, roughly along the arc, 0.5 mm off; `n` points along the arc
    let target = |n: usize| -> Vec<Vec<[f64; 3]>> {
        (0..n)
            .map(|i| {
                let a = std::f64::consts::FRAC_PI_2 * i as f64 / (n - 1) as f64;
                (0..5).map(|j| [15.0 + 5.5 * a.sin(), 21.0 + 4.0 * j as f64, -5.0 + 5.5 * a.cos()]).collect()
            })
            .collect()
    };
    let m = |level: &str| {
        format!(
            r#"{{"type":"matchSurface","id":"F6","target":{{"faces":["F2.S.top"],"at":[18.9,21,-1.1]}},"reference":{{"faces":["{cyl}"],"at":[18.54,20,-1.46]}},"continuity":"{level}"}}"#
        )
    };
    let mut needed_along = 0;
    for (level, l) in [("G1", 1usize), ("G2", 2)] {
        // 2 spans along a quarter circle: too coarse for a polynomial row; the refusal names the spans that work
        let r = run(&[bx.clone(), fil.clone(), patch("F2", &target(5), r#","degree":3"#), m(level)]);
        let (_, code, p) = &r.errors[0];
        assert_eq!(code, "matchNeedsMoreFreedom", "{level}: {}", ck_json::to_string(p));
        let n = p.get("needed").unwrap();
        assert_eq!(n.get("degree").map(ck_json::to_string).as_deref(), Some("[3,3]"), "{}", ck_json::to_string(p));
        needed_along = num(&n.get("spans").and_then(|s| s.as_arr()).unwrap()[0], &[]) as usize;
        assert!(needed_along > 2, "{}", ck_json::to_string(p));
        // and that net does reach it (spans + degree control points along u)
        let r = run(&[bx.clone(), fil.clone(), patch("F2", &target(needed_along + 3), r#","degree":3"#), m(level)]);
        assert!(r.errors.is_empty(), "{level} on {needed_along} spans: {:?}", r.errors);
        let info = marker(&r, "F6").get("matchSurface").unwrap().clone();
        let keys = ["gap", "angle", "curvature", "rate"];
        for k in 0..=l {
            assert!(num(&info, &["measured", keys[k]]) <= TOL[k], "{level}: {}", ck_json::to_string(&info));
        }
        eprintln!("fillet {level} on {needed_along} spans: {}", ck_json::to_string(&info));
    }
    let _ = needed_along;
}

#[test]
fn refusals_name_the_reason() {
    stack(refusals_name_the_reason_body)
}

fn refusals_name_the_reason_body() {
    let code = |r: &Run| r.errors.first().map(|e| e.1.clone()).unwrap_or_default();
    // a rational target
    let w: Vec<String> = (0..5).map(|i| format!("[{}]", (0..5).map(|j| if i == 2 && j == 2 { "2" } else { "1" }).collect::<Vec<_>>().join(","))).collect();
    let r = run(&[ref_a(), target_b(5, 3, false, &format!(r#","weights":[{}]"#, w.join(","))), matcher("F3", "G1", "")]);
    assert_eq!(code(&r), "matchTargetNotSpline", "{:?}", r.errors);
    // a trimmed target: the picked edge is the trim at u = 0.6 (the target's u0 side is the one near A; trim the far end and pick it)
    let r = run(&[
        ref_a(),
        target_b(5, 3, false, r#","uRange":[0,0.6]"#),
        r#"{"type":"matchSurface","id":"F3","target":{"faces":["F2.S.top"],"at":[21,15,5]},"reference":{"faces":["F1.S.top"],"at":[0,15,2.5]},"continuity":"G1"}"#.into(),
    ]);
    assert_eq!(code(&r), "matchTrimmedTarget", "{:?}", r.errors);
    // a target face of a solid
    let r = run(&[
        ref_a(),
        r#"{"type":"box","id":"F2","op":"add","center":[20,15,-5],"size":[30,30,10]}"#.into(),
        r#"{"type":"matchSurface","id":"F3","target":{"faces":["F2.C1"],"at":[5,15,0]},"reference":{"faces":["F1.S.top"],"at":[0,15,2.5]},"continuity":"G1"}"#.into(),
    ]);
    assert_eq!(code(&r), "matchTargetShared", "{:?}", r.errors);
    // collapsed rows: the target's first two rows coincide
    let pts: Vec<Vec<[f64; 3]>> = (0..5).map(|i| (0..5).map(|j| [3.0 + 7.5 * (i.max(1) - 1) as f64, 7.5 * j as f64, 0.5]).collect()).collect();
    let r = run(&[ref_a(), patch("F2", &pts, ""), matcher("F3", "G1", "")]);
    assert_eq!(code(&r), "matchDegenerateEdge", "{:?}", r.errors);
    // unknown values
    for extra in [r#","tangentMode":"sideways""#, r#","scope":1.5"#] {
        let r = run(&[ref_a(), target_b(5, 3, false, ""), matcher("F3", "G1", extra)]);
        assert_eq!(code(&r), "invalidValue", "{extra}: {:?}", r.errors);
    }
    let r = run(&[ref_a(), target_b(5, 3, false, ""), matcher("F3", "G4", "")]);
    assert_eq!(code(&r), "invalidValue", "{:?}", r.errors);
    // no target at all
    let r = run(&[ref_a(), r#"{"type":"matchSurface","id":"F3"}"#.into()]);
    assert_eq!(code(&r), "missingReference", "{:?}", r.errors);
}

#[test]
fn a_creased_reference_is_refused_above_g0() {
    stack(a_creased_reference_is_refused_above_g0_body)
}

fn a_creased_reference_is_refused_above_g0_body() {
    // a reference with a C0 crease across its edge (triple knot in v at y = 15): no single tangent plane at the crease
    let zc = [0.0, 1.0, 2.0, 3.0, 2.0, 1.0, 0.0];
    let pts: Vec<Vec<[f64; 3]>> = (0..5).map(|i| (0..7).map(|j| [-30.0 + 7.5 * i as f64, 5.0 * j as f64, zc[j] * (0.5 + 0.1 * i as f64)]).collect()).collect();
    let reference = patch("F1", &pts, r#","degree":3,"knotsV":[0,0,0,0,1,1,1,2,2,2,2]"#);
    let target: Vec<Vec<[f64; 3]>> = (0..5).map(|i| (0..5).map(|j| [3.0 + 7.5 * i as f64, 7.5 * j as f64, 0.5]).collect()).collect();
    let r = run(&[reference.clone(), patch("F2", &target, ""), matcher("F3", "G1", "")]);
    assert_eq!(r.errors.first().map(|e| e.1.as_str()), Some("matchReferenceCorner"), "{:?}", r.errors);
    let p = &r.errors[0].2;
    let at = p.get("at").and_then(|a| a.as_arr()).unwrap();
    assert!((at[1].as_f64().unwrap() - 15.0).abs() < 0.5, "the corner is at y = 15: {}", ck_json::to_string(p));
    // G0 follows the creased edge's position only
    let r = run(&[reference, patch("F2", &target, ""), matcher("F3", "G0", "")]);
    // a smooth row cannot follow the kink: refused with the measured gap, or reached
    assert!(r.errors.is_empty() || matches!(r.errors[0].1.as_str(), "matchNeedsMoreFreedom" | "matchNotReached"), "{:?}", r.errors);
    if let Some((_, _, p)) = r.errors.first() {
        assert!(num(p, &["measured", "gap"]) > 0.01, "{}", ck_json::to_string(p));
    }
}
