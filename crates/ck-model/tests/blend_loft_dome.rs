//! Fillets on a lofted dome (seven arch sections, a spline arch over a flat base line, lofted along x): a blend must
//! either refuse with a reason or return a body that `validate` accepts, never report success with an invalid solid.
//! The rim of an end cap (R 6) and the bottom rim (R 1.5, tangent chain) once came back "ok" with EDGE_OFF_SURFACE.

mod effort;

use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts, RegenResult};
use ck_model::Part;
use std::time::Instant;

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

struct Run {
    res: RegenResult,
    body: Option<ck_topo::body::Body>,
    /// What the regen took: [`effort::effort`] (what the tests bound) and wall seconds (printed only).
    effort: u64,
    secs: f64,
}

impl Run {
    fn errors(&self) -> Vec<String> {
        self.res.errors.iter().map(|e| format!("{}:{}", e.feature, e.error.describe())).collect()
    }
    fn issues(&self) -> Vec<String> {
        self.body.as_ref().map_or(vec![], |b| ck_check::validate(b, 1e-6).iter().map(|i| format!("{} {}", i.code, i.detail)).collect())
    }
}

/// The dome: sections at x = 0 .. 120 on planes parallel to the right plane, each a spline arch from (-w, 0) over
/// (0, h) to (w, 0) closed by the base line; the loft's faces are `L1.S.e1` (the dome), `L1.S.e2` (the flat base) and the
/// end caps `L1.C0`, `L1.C1`.
fn dome() -> String {
    let st = [(0.0, 20.0, 12.0), (8.0, 27.0, 21.0), (30.0, 32.0, 33.0), (60.0, 33.0, 40.0), (90.0, 30.0, 30.0), (112.0, 25.0, 17.0), (120.0, 19.0, 9.0)];
    let mut out = vec![];
    let mut sk = vec![];
    for (i, &(x, w, h)) in st.iter().enumerate() {
        let p = [(-w, 0.0), (-0.96 * w, 0.45 * h), (-0.6 * w, 0.9 * h), (0.0, h), (0.6 * w, 0.9 * h), (0.96 * w, 0.45 * h), (w, 0.0)];
        let pts: Vec<String> = p.iter().enumerate().map(|(j, (a, b))| format!(r#"{{"id":"p{j}","x":{a},"y":{b}}}"#)).collect();
        out.push(format!(r#"{{"type":"plane","id":"P{i}","mode":"offset","base":{{"kind":"std","id":"right"}},"offset":{x}}}"#));
        out.push(format!(
            r#"{{"type":"sketch","id":"S{i}","plane":{{"kind":"feature","id":"P{i}"}},"constraints":[],"points":[{}],
               "entities":[{{"type":"spline","id":"e1","pts":["p0","p1","p2","p3","p4","p5","p6"]}},{{"type":"line","id":"e2","p1":"p6","p2":"p0"}}]}}"#,
            pts.join(",")
        ));
        sk.push(format!(r#""S{i}""#));
    }
    out.push(format!(r#"{{"type":"loft","id":"L1","op":"add","sketches":[{}]}}"#, sk.join(",")));
    out.join(",")
}

/// A host clock, as the app gives the kernel (native tests have none unless they install one): the blend and size-search time
/// limits then apply as in the app. It runs on the effort spent, not on wall time, so a loaded machine takes the same course as
/// an idle one.
fn host_ms() -> f64 {
    // (`CK_CLOCK_SCALE`: a clock that runs this many times faster, to stand in for a slower host such as the wasm build)
    let k = std::env::var("CK_CLOCK_SCALE").ok().and_then(|s| s.parse::<f64>().ok()).unwrap_or(1.0);
    effort::clock_ms() * k
}

fn run(extra: &str) -> Run {
    ck_core::budget::set_clock(host_ms);
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}{extra}]}}"#, dome());
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let (e, t) = (effort::effort(), Instant::now());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    Run { res, body: ex.0.body.clone(), effort: effort::effort() - e, secs: t.elapsed().as_secs_f64() }
}

/// The verdict every blend owes: a refusal (the body rolled back to the valid loft), or a valid result.
fn refused_or_valid(r: &Run, what: &str) {
    eprintln!("{what}: effort {}, {:.1} s, errors {:?}, warnings {:?}, issues {:?}", r.effort, r.secs, r.errors(), r.res.warnings.iter().map(|w| w.error.describe()).collect::<Vec<_>>(), r.issues());
    let b = r.body.as_ref().expect("a body");
    let issues = ck_check::validate(b, 1e-6);
    // (a blend built to its weld accuracy may leave an edge up to `WELD_OFF` off its faces: `validate` names it, the blend
    // is kept with a resultSuspect warning; anything past that, or any other fault, is a wrong result)
    let other: Vec<String> = issues.iter().filter(|i| !matches!(i.code, "EDGE_OFF_SURFACE" | "VERTEX_OFF_CURVE")).map(|i| format!("{} {}", i.code, i.detail)).collect();
    assert!(other.is_empty(), "{what}: the body after the regen is invalid: {other:?} (errors {:?})", r.errors());
    let (far, worst) = ck_ops::blend::guard::far_off(b, 1e-6);
    assert_eq!(far, 0, "{what}: an edge lies {:?} off its faces, past the blend's weld accuracy (errors {:?})", worst.map(|w| w.1), r.errors());
}

#[test]
fn the_dome_itself_is_valid() {
    let r = run("");
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    assert!(r.issues().is_empty(), "{:?}", r.issues());
}

#[test]
fn an_end_cap_round_r6_refuses_or_is_valid() {
    let r = run(r#",{"type":"fillet","id":"FI1","radius":6,"edges":[{"faces":["L1.C0","L1.S.e1"],"at":[0,12,0]}]}"#);
    refused_or_valid(&r, "cap R6");
}

/// The far end cap (the narrower one): its round trimmed the base rim edges and left them 1e-3 off the loft face.
#[test]
fn the_far_end_cap_round_r6_refuses_or_is_valid() {
    let r = run(r#",{"type":"fillet","id":"FI2","radius":6,"edges":[{"faces":["L1.C1","L1.S.e1"],"at":[120,9,0]}]}"#);
    refused_or_valid(&r, "far cap R6");
}

/// Both end caps R 6, one after the other: each builds and the body stays valid (the second round trimmed the base rim
/// edges, and the end snap re-fitted those 118 mm loft edges through 32 points, 7e-3 off the loft).
#[test]
fn both_end_caps_r6_build_valid() {
    let r = run(r#",{"type":"fillet","id":"FI1","radius":6,"edges":[{"faces":["L1.C0","L1.S.e1"],"at":[0,12,0]}]},
        {"type":"fillet","id":"FI2","radius":6,"edges":[{"faces":["L1.C1","L1.S.e1"],"at":[120,9,0]}]}"#);
    refused_or_valid(&r, "both caps R6");
    assert!(r.errors().is_empty(), "{:?}", r.errors());
    assert_eq!(r.body.as_ref().unwrap().num_faces(), 6);
}

#[test]
fn both_end_caps_then_the_bottom_rim_refuse_or_are_valid() {
    let r = run(r#",{"type":"fillet","id":"FI1","radius":6,"edges":[{"faces":["L1.C0","L1.S.e1"],"at":[0,12,0]}]},
        {"type":"fillet","id":"FI2","radius":6,"edges":[{"faces":["L1.C1","L1.S.e1"],"at":[120,9,0]}]},
        {"type":"fillet","id":"FI3","radius":2,"propagate":true,"edges":[{"faces":["L1.S.e2","L1.S.e1"],"at":[60,0,33]},{"faces":["L1.S.e2","L1.S.e1"],"at":[60,0,-33]}]}"#);
    refused_or_valid(&r, "caps R6 + bottom R2");
}

#[test]
fn the_bottom_rim_round_r1_5_refuses_or_is_valid() {
    let r = run(r#",{"type":"fillet","id":"FI3","radius":1.5,"propagate":true,"edges":[{"faces":["L1.S.e2","L1.S.e1"],"at":[60,0,33]},{"faces":["L1.S.e2","L1.S.e1"],"at":[60,0,-33]}]}"#);
    refused_or_valid(&r, "bottom R1.5");
    // with the host clock a fillet that cannot be built is refused soon: 8.7 million measured, 15.9 million without its time limits
    // (the size search's builds)
    assert!(r.effort < 12_000_000, "bottom R1.5: effort {}", r.effort);
}

/// Exploration (run by hand with `--ignored --nocapture`, `ONLY=<name part>`): more sizes and combinations on the dome.
#[test]
#[ignore = "diagnostic print-out"]
fn explore() {
    let cap = |id: &str, c: &str, r: f64, at: &str| format!(r#",{{"type":"fillet","id":"{id}","radius":{r},"edges":[{{"faces":["L1.{c}","L1.S.e1"],"at":[{at}]}}]}}"#);
    let bot = |r: f64| format!(r#",{{"type":"fillet","id":"FI3","radius":{r},"propagate":true,"edges":[{{"faces":["L1.S.e2","L1.S.e1"],"at":[60,0,33]}},{{"faces":["L1.S.e2","L1.S.e1"],"at":[60,0,-33]}}]}}"#);
    let base_cap = |id: &str, c: &str, r: f64, at: &str| format!(r#",{{"type":"fillet","id":"{id}","radius":{r},"edges":[{{"faces":["L1.{c}","L1.S.e2"],"at":[{at}]}}]}}"#);
    let only = std::env::var("ONLY").ok();
    let cases: Vec<(String, String)> = vec![
        ("cap0 6".into(), cap("FI1", "C0", 6.0, "0,12,0")),
        ("cap1 6".into(), cap("FI2", "C1", 6.0, "120,9,0")),
        ("cap0 9".into(), cap("FI1", "C0", 9.0, "0,12,0")),
        ("cap0 6 + cap1 6".into(), cap("FI1", "C0", 6.0, "0,12,0") + &cap("FI2", "C1", 6.0, "120,9,0")),
        ("base-cap0 1.5".into(), base_cap("FB", "C0", 1.5, "0,0,0")),
        ("bot 1.5".into(), bot(1.5)),
        ("bot 2".into(), bot(2.0)),
        ("caps 6 + bot 2".into(), cap("FI1", "C0", 6.0, "0,12,0") + &cap("FI2", "C1", 6.0, "120,9,0") + &bot(2.0)),
        ("caps 6 + bot 1.5".into(), cap("FI1", "C0", 6.0, "0,12,0") + &cap("FI2", "C1", 6.0, "120,9,0") + &bot(1.5)),
    ];
    for (name, extra) in cases {
        if only.as_deref().is_some_and(|o| !name.contains(o)) {
            continue;
        }
        let r = run(&extra);
        eprintln!(
            "{name}: {:.1} s, errors {:?}, warnings {:?}, issues {:?}",
            r.secs,
            r.errors().iter().map(|e| e.chars().take(300).collect::<String>()).collect::<Vec<_>>(),
            r.res.warnings.iter().map(|w| format!("{}:{}", w.feature, w.error.describe().chars().take(200).collect::<String>())).collect::<Vec<_>>(),
            r.issues().iter().take(3).collect::<Vec<_>>()
        );
    }
}

/// Diagnostic: the base rim edges (`L1.S.e1` | `L1.S.e2`) before and after a round of the far end cap, with validation off.
#[test]
#[ignore = "diagnostic print-out"]
fn dump_rim_edges() {
    let dump = |extra: &str| {
        let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}{extra}]}}"#, dome());
        let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
        let mut ex = Exec(Brep::new());
        let opts = RegenOpts { validate: regen::ValidateMode::Off, ..RegenOpts::default() };
        let res = regen::regen(&part, &opts, &mut ex);
        let b = ex.0.body.unwrap();
        eprintln!("== {extra}: errors {:?}", res.errors.iter().map(|e| e.error.code.clone()).collect::<Vec<_>>());
        for e in b.edge_ids() {
            let fs: Vec<String> = b.edge_faces(e).iter().map(|&f| b.face_id_str(f)).collect();
            let ed = b.edge(e);
            let kind = format!("{:?}", ed.curve).chars().take(12).collect::<String>();
            let pc: Vec<bool> = b.edge_coedges(e).iter().map(|&c| b.coedge(c).pcurve.is_some()).collect();
            eprintln!(
                "  e{} {:?} {kind} t {:.4}..{:.4} {:?} -> {:?} pcurves {:?} dev {:.2e} tol {:.1e}",
                e.idx(),
                fs,
                ed.t0,
                ed.t1,
                b.vertex(ed.v0).p,
                b.vertex(ed.v1).p,
                pc,
                ck_check::face_deviation(&b, e, 16),
                ed.tol
            );
        }
    };
    dump("");
    dump(r#",{"type":"fillet","id":"FI2","radius":6,"edges":[{"faces":["L1.C1","L1.S.e1"],"at":[120,9,0]}]}"#);
}

/// The cut dome: a loft through seven closed fit-point splines (sections on right-plane offsets x = -56 .. 58, each through
/// (w, 0), (0.92 w, 0.55 h), (0.55 w, 0.92 h), (0, h), mirrored, and a belly (-0.7 w, -6), (0, -8), (0.7 w, -6)), then
/// everything below y = 0 cut away. The cut face `F17.S.e3` has five edges: two long ones, a short sliver near the tail,
/// and one with each end cap.
fn cut_dome() -> String {
    let st = [(-56.0, 14.0, 8.0), (-48.0, 24.0, 17.0), (-25.0, 30.0, 28.0), (5.0, 32.0, 38.0), (35.0, 29.0, 30.0), (52.0, 20.0, 16.0), (58.0, 10.0, 6.0)];
    let mut out = vec![];
    let mut sk = vec![];
    for (i, &(x, w, h)) in st.iter().enumerate() {
        let p = [(w, 0.0), (0.92 * w, 0.55 * h), (0.55 * w, 0.92 * h), (0.0, h), (-0.55 * w, 0.92 * h), (-0.92 * w, 0.55 * h), (-w, 0.0), (-0.7 * w, -6.0), (0.0, -8.0), (0.7 * w, -6.0)];
        let pts: Vec<String> = p.iter().enumerate().map(|(j, (a, b))| format!(r#"{{"id":"p{j}","x":{a},"y":{b}}}"#)).collect();
        let ids: Vec<String> = (0..p.len()).map(|j| format!(r#""p{j}""#)).collect();
        out.push(format!(r#"{{"type":"plane","id":"P{i}","mode":"offset","base":{{"kind":"std","id":"right"}},"offset":{x}}}"#));
        out.push(format!(
            r#"{{"type":"sketch","id":"S{i}","plane":{{"kind":"feature","id":"P{i}"}},"constraints":[],"points":[{}],"entities":[{{"type":"spline","id":"e1","pts":[{}],"closed":true}}]}}"#,
            pts.join(","),
            ids.join(",")
        ));
        sk.push(format!(r#""S{i}""#));
    }
    out.push(format!(r#"{{"type":"loft","id":"F15","op":"add","sketches":[{}]}}"#, sk.join(",")));
    out.push(
        r#"{"type":"sketch","id":"F16","plane":{"kind":"std","id":"front"},"constraints":[],"points":[{"id":"p1","x":-100,"y":-20},{"id":"p2","x":100,"y":-20},{"id":"p3","x":100,"y":0},{"id":"p4","x":-100,"y":0}],
            "entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}]},
           {"type":"extrude","id":"F17","op":"cut","sketch":"F16","end":"throughBoth"}"#
            .to_string(),
    );
    out.join(",")
}

fn run_part(features: &str) -> Run {
    ck_core::budget::set_clock(host_ms);
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{features}]}}"#);
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let (e, t) = (effort::effort(), Instant::now());
    let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
    Run { res, body: ex.0.body.clone(), effort: effort::effort() - e, secs: t.elapsed().as_secs_f64() }
}

/// R 1.5 on the two long bottom edges and the sliver of the cut dome: it came back ok with EDGE_OFF_SURFACE (1.4e-3 on
/// the skin's seam edge, 6e-2 on the round's own contact edge) after 10 s.
#[test]
fn the_cut_dome_bottom_rim_r1_5_refuses_or_is_valid() {
    let base = cut_dome();
    let control = run_part(&base);
    assert!(control.errors().is_empty() && control.issues().is_empty(), "{:?} {:?}", control.errors(), control.issues());
    let r = run_part(&format!(
        r#"{base},{{"type":"fillet","id":"F18","radius":1.5,"edges":[{{"faces":["F15.S.e1~2","F17.S.e3"],"at":[57.71,0,10.467]}},{{"faces":["F15.S.e1~2","F17.S.e3"],"at":[1.441,0,-31.872]}},{{"faces":["F15.S.e1~1","F17.S.e3"],"at":[1.555,0,31.843]}}]}}"#
    ));
    refused_or_valid(&r, "cut dome rim R1.5 (two long edges and the sliver)");
    // 14 million measured, 41.7 million without the clock's limits
    assert!(r.effort < 25_000_000, "effort {}", r.effort);
}

/// The whole bottom rim of the cut dome (its five edges): ok with EDGE_OFF_SURFACE after 20 s, then a refusal after 30 s (the
/// driver's alternative attempts each rebuilt the closed ring); now refused or valid within the retry time.
#[test]
fn the_cut_dome_whole_bottom_rim_r1_5_refuses_or_is_valid_in_seconds() {
    let r = run_part(&format!(
        r#"{},{{"type":"fillet","id":"F18","radius":1.5,"edges":[{{"faces":["F15.S.e1~2","F17.S.e3"],"at":[57.71,0,10.467]}},{{"faces":["F15.S.e1~2","F17.S.e3"],"at":[1.441,0,-31.872]}},{{"faces":["F15.S.e1~1","F17.S.e3"],"at":[1.555,0,31.843]}},{{"faces":["F15.C0","F17.S.e3"]}},{{"faces":["F15.C1","F17.S.e3"]}}]}}"#,
        cut_dome()
    ));
    refused_or_valid(&r, "cut dome whole rim R1.5");
    // 51 million measured; 70 million when the driver's alternative attempts are not stopped after `RETRY_MS`
    assert!(r.effort < 62_000_000, "effort {}", r.effort);
}

/// Diagnostic: runs every `.ckpart` in the folder `CK_REPRO_DIR` (one regen, then `validate`) and prints the outcome.
#[test]
#[ignore = "diagnostic: needs CK_REPRO_DIR"]
fn repro_dir() {
    let Some(dir) = std::env::var_os("CK_REPRO_DIR") else { return };
    let mut files: Vec<_> = std::fs::read_dir(dir).unwrap().filter_map(|e| e.ok().map(|e| e.path())).filter(|p| p.extension().is_some_and(|x| x == "ckpart")).collect();
    files.sort();
    let only = std::env::var("ONLY").ok();
    for p in files {
        if only.as_deref().is_some_and(|o| !p.to_string_lossy().contains(o)) {
            continue;
        }
        ck_core::budget::set_clock(host_ms);
        let part = Part::from_json(&ck_json::parse(&std::fs::read_to_string(&p).unwrap()).unwrap()).unwrap();
        let mut ex = Exec(Brep::new());
        let (e, t) = (effort::effort(), Instant::now());
        let res = regen::regen(&part, &RegenOpts::default(), &mut ex);
        let r = Run { res, body: ex.0.body.clone(), effort: effort::effort() - e, secs: t.elapsed().as_secs_f64() };
        let vol = r.body.as_ref().map_or(0.0, |b| ck_topo::mass::mass_props(b).volume);
        eprintln!(
            "{}: {:.1} s, volume {vol:.4}, errors {:?}, issues {:?}",
            p.file_name().unwrap().to_string_lossy(),
            r.secs,
            r.errors().iter().map(|e| e.chars().take(240).collect::<String>()).collect::<Vec<_>>(),
            r.issues().iter().take(4).collect::<Vec<_>>()
        );
    }
}
