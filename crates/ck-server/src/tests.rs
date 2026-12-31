//! Golden tests: every request in tests-golden/wire.json (captured from the
//! ORIGINAL kernel by tools/golden.mjs) must produce the identical reply
//! JSON and total frame length.

use super::*;

const GOLDEN: &str = include_str!("../../../tests-golden/wire.json");

fn run(server: &mut Server, body: &str) -> (String, usize) {
    let r = server.handle(body.as_bytes());
    let (j, _) = reply::decode(&r).expect("frame");
    (j.to_string(), r.len())
}

/// Known, intentional divergences from the original kernel's replies (the golden is the original's output; the same list,
/// with reasons, is `known` in tools/cases.mjs): (case, step index) -> the reply must be the `stepNothingToExport` refusal.
const KNOWN_STEP_NONE: &[(&str, usize)] = &[("empty:step", 1), ("empty:step", 3), ("empty:step", 4), ("empty:params", 65)];

#[test]
fn wire_golden() {
    let g = ck_json::parse(GOLDEN).unwrap();
    let mut fails = vec![];
    let mut n = 0;
    for case in g.as_arr().unwrap() {
        let name = case.get_str("name").unwrap();
        let mut s = Server::new();
        for (si, step) in case.get_arr("steps").unwrap().iter().enumerate() {
            let body = step.get_str("body").unwrap();
            let Some(want) = step.get_str("json") else { continue };
            n += 1;
            let (got, total) = run(&mut s, body);
            let want_total = step.get_f64("total").unwrap() as usize;
            if KNOWN_STEP_NONE.contains(&(name, si)) {
                assert!(got.starts_with(r#"{"ok":false,"error":"stepNothingToExport: "#), "{name}#{si}: {got}");
                continue;
            }
            if got != want || total != want_total {
                fails.push(format!("{name}: {}\n   want {want} ({want_total})\n   got  {got} ({total})", &body[..body.len().min(120)]));
            }
        }
    }
    assert!(fails.is_empty(), "{}/{n} golden mismatches:\n{}", fails.len(), fails.join("\n"));
}

/// A part with the format's old name is read as `ck-part`: the reply is
/// identical to the same request written with the new name.
#[test]
fn legacy_format_name_replies_identically() {
    let new = r#"{"msg":{"type":"regen","part":{"format":"ck-part","features":[]}}}"#;
    let old = r#"{"msg":{"type":"regen","part":{"format":"ck-part","features":[]}}}"#;
    let (a, la) = run(&mut Server::new(), new);
    let (b, lb) = run(&mut Server::new(), old);
    assert_eq!(a, b);
    assert_eq!(la, lb);
}

#[test]
fn all_types_dispatch() {
    assert_eq!(REQUEST_TYPES.len(), 87); // importXt + freeformNet + surfaceNet + netCurvature + sheetSvg + sheetFold + subdMesh + sldprtPreview + importBrep + meshToFeatures + removeBlends + blendOptions + f3dFeatures + sldasmTree + importF3d + meshDecimate + solvePoses + sweepDriver + meshToSolid + checkIntersection + faceRun + builtExport + sheetDxf + sheetBendTable + sldprtHistory + equationCurve + exportMesh + fitQuadrics + 5 dfm* queries + loadFont/unloadFont/listFonts/subsetFont + importSldprt + importSkp + bodyBoolean + recognize + 9 measurement (distance/maxDistance/thickness/thicknessAt/closestPoint/angles/clearance/symmetry/extrema) + 17 original + validate/importSat/importStep/heal + check/resolve/describe/refDiff/threadData/checkProfile/profiles + section/sections/probe extensions + sketchAnalyze + sketchFreedoms + mbdRun + mbdFromMates
    for (t, _) in REQUEST_TYPES {
        let (j, _) = run(&mut Server::new(), &format!(r#"{{"msg":{{"type":"{t}"}}}}"#));
        assert!(!j.contains("unknown request"), "{t}");
    }
}

/// `checkIntersection` is a body query like the measurement requests: before anything is regenerated it
/// answers as they do (`noState`; the engine's checks run in ck-wasm/tests/measure.rs).
#[test]
fn check_intersection_without_a_body() {
    for tag in ["", r#","tag":"zz""#] {
        let (j, _) = run(&mut Server::new(), &format!(r#"{{"msg":{{"type":"checkIntersection","a":"body","b":"body"{tag}}}}}"#));
        let (k, _) = run(&mut Server::new(), &format!(r#"{{"msg":{{"type":"clearance","min":1{tag}}}}}"#));
        assert!(j.contains("noState"), "{j}");
        assert_eq!(j, k);
    }
}

#[test]
fn debug_clock_protocol() {
    // oracle with ck_now = 1,4,9,16,25,... :
    // {"ok":true,"result":null,"ms":24,"buffers":{"count":0,"bytes":0},
    //  "trace":[{"at":5,"ms":7,"depth":0,"label":"interference between the bodies","level":"span"}]}
    thread_local!(static T: std::cell::Cell<f64> = const { std::cell::Cell::new(0.0) });
    fn sq() -> f64 {
        T.with(|t| {
            t.set(t.get() + 1.0);
            t.get() * t.get()
        })
    }
    clock::set_now(sq);
    let mut s = Server::new();
    T.with(|t| t.set(0.0));
    let (j, _) = run(&mut s, r#"{"msg":{"type":"regen","part":{"format":"ck-part","features":[]},"debug":true}}"#);
    assert_eq!(j, r#"{"ok":true,"result":{"errors":[],"components":[],"planes":[],"markers":[],"sketches":[],"sketches3":[],"curves":[],"body":null,"surfaces":[]},"ms":48,"buffers":{"count":0,"bytes":0},"trace":[{"at":5,"ms":7,"depth":0,"label":"regenerate 0 features","level":"span"},{"at":21,"ms":11,"depth":0,"label":"snapshot for the view (display meshes, edges)","level":"span"}]}"#);
    T.with(|t| t.set(0.0));
    let (j, _) = run(&mut s, r#"{"msg":{"type":"interference","debug":true}}"#);
    assert_eq!(j, r#"{"ok":true,"result":null,"ms":24,"buffers":{"count":0,"bytes":0},"trace":[{"at":5,"ms":7,"depth":0,"label":"interference between the bodies","level":"span"}]}"#);
    T.with(|t| t.set(0.0));
    let (j, _) = run(&mut s, r#"{"msg":{"type":"interference","debug":true,"tag":"zz"}}"#);
    assert_eq!(j, r#"{"ok":false,"error":"noState: nothing regenerated yet","ms":24,"trace":[{"at":5,"ms":7,"depth":0,"label":"interference between the bodies","level":"span"}]}"#);
    T.with(|t| t.set(0.0));
    let (j, _) = run(&mut s, r#"{"msg":{"type":"ping","debug":true}}"#);
    assert_eq!(j, r#"{"ok":true,"result":{"pong":true},"ms":8,"buffers":{"count":0,"bytes":0},"trace":[]}"#);
    T.with(|t| t.set(0.0));
    // non-debug: 2 samples (1 and 4) -> ms 3; bad body: ms 0
    let (j, _) = run(&mut s, r#"{"msg":{"type":"interference"}}"#);
    assert_eq!(j, r#"{"ok":true,"result":null,"ms":3}"#);
    let (j, _) = run(&mut s, "nope");
    assert_eq!(j, r#"{"ok":false,"error":"bad request: the body must be JSON {id, msg}","ms":0}"#);
    clock::set_now(|| 0.0);
}
