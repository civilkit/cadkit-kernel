//! Modelled threads read back (`thread.rs`): a ridge on a shaft and a groove in a bore, each swept on a screw motion
//! about the axis by the kernel's `explicit` thread, then read back from the faces alone (the thread's faces carry
//! its feature id, as in a SolidWorks file) and rebuilt: the rebuilt body must match the original, and the pitch, hand
//! and add / cut come back.

use ck_json::Json;
use ck_recog::rebuild;
use ck_sldprt::meta::{SwDim, SwFeature};
use ck_swedit::{rebuild_history, Outcome, Status, Tagged};

fn feats(src: &str) -> Vec<Json> {
    match ck_json::parse(src).unwrap() {
        Json::Arr(a) => a,
        _ => panic!("array expected"),
    }
}

fn run(src: &str) -> Outcome {
    let fs = feats(src);
    let (body, errs) = rebuild::rebuild(&fs).unwrap();
    assert!(errs.is_empty(), "original regen errors {errs:?}");
    let body = body.expect("body");
    let mut tags = vec![vec![]; body.faces.len()];
    for fid in body.face_ids() {
        if let Ok(t) = body.face(fid).name.feature[1..].parse::<i64>() {
            tags[fid.idx()] = vec![(t, 0)];
        }
    }
    let sw: Vec<SwFeature> = fs
        .iter()
        .map(|f| {
            let id: i64 = f.get_str("id").unwrap()[1..].parse().unwrap();
            let dim = |v: f64| vec![SwDim { name: "D1".into(), text: v.to_string(), value: Some(v) }];
            match f.get_str("type").unwrap() {
                "sketch" => SwFeature { id, name: format!("Sketch{id}"), kind: "Sketch".into(), dims: vec![] },
                "extrude" => SwFeature { id, name: format!("Boss-Extrude{id}"), kind: "Boss-Extrude".into(), dims: dim(f.get_f64("depth").unwrap()) },
                "thread" => SwFeature { id, name: "Thread1".into(), kind: "Thread".into(), dims: vec![] },
                t => panic!("{t}"),
            }
        })
        .collect();
    rebuild_history(&Tagged { body: &body, tags, features: &sw, unit_mm: 1.0, start: None })
}

fn circle(id: &str, r: f64) -> String {
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"c","x":0,"y":0}}],"entities":[{{"id":"e1","type":"circle","c":"c","r":{r}}}],"constraints":[]}}"#)
}

/// The thread feature the read-back emitted.
fn thread(o: &Outcome) -> &Json {
    o.features.iter().find(|f| f.get_str("type") == Some("thread")).unwrap_or_else(|| panic!("no thread feature in {}", ck_json::to_string(&Json::Arr(o.features.clone()))))
}

fn check(o: &Outcome, op: &str, turns: f64, rise: f64) {
    let notes: Vec<String> = o.steps.iter().map(|s| format!("{} {:?} {}", s.name, s.status, s.note)).collect();
    assert!(o.fallback.is_none(), "fallback {:?}\n{notes:#?}", o.fallback);
    assert!(o.steps.iter().all(|s| s.status == Status::Rebuilt), "{notes:#?}");
    let v = o.verify.as_ref().unwrap();
    assert!(v.close, "rel {} area {}\n{notes:#?}", v.rel, v.area_rel);
    let ex = thread(o).get("explicit").unwrap();
    assert_eq!(ex.get_str("op"), Some(op));
    let (a, r) = (ex.get_f64("angle").unwrap(), ex.get_f64("rise").unwrap());
    assert!((a.abs() / std::f64::consts::TAU - turns).abs() < 1e-6, "turns {}", a.abs() / std::f64::consts::TAU);
    assert!((r.abs() - rise).abs() < 1e-6, "rise {r}");
    // the hand: right-handed when the turn about the axis and the advance along it have one sign
    let right = a * r > 0.0;
    let want_right = !notes.iter().any(|n| n.contains("left-handed"));
    assert_eq!(right, want_right, "{notes:#?}");
}

/// A shaft of radius 4 and length 20 (axis y), a V ridge of 5 turns and pitch 1.5 from y = 3 up.
fn ridge(angle: f64) -> String {
    format!(
        r#"[{sk},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20}},
        {{"type":"thread","id":"F3","explicit":{{"o":[0,0,0],"axis":[0,1,0],"x":[1,0,0],"profile":[[3.95,2.95],[4.8,3.5],[3.95,4.05]],"angle":{angle},"rise":7.5,"op":"add"}}}}]"#,
        sk = circle("F1", 4.0)
    )
}

#[test]
fn right_handed_ridge_on_a_shaft() {
    let o = run(&ridge(5.0 * std::f64::consts::TAU));
    check(&o, "add", 5.0, 7.5);
    assert!(o.steps.iter().any(|s| s.note.contains("right-handed") && s.note.contains("pitch 1.5000")), "{:?}", o.steps.iter().map(|s| &s.note).collect::<Vec<_>>());
}

#[test]
fn left_handed_ridge_on_a_shaft() {
    let o = run(&ridge(-5.0 * std::f64::consts::TAU));
    check(&o, "add", 5.0, 7.5);
    assert!(o.steps.iter().any(|s| s.note.contains("left-handed")));
}

#[test]
fn groove_in_a_bore() {
    // a bore of radius 4 through a block of radius 9 (the sketch has both circles); the groove reaches out to 4.8
    let sk = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"c","x":0,"y":0}],"entities":[{"type":"circle","id":"e1","c":"c","r":9},{"type":"circle","id":"e2","c":"c","r":4}],"constraints":[]}"#;
    let src = format!(
        r#"[{sk},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":20}},
        {{"type":"thread","id":"F3","explicit":{{"o":[0,0,0],"axis":[0,1,0],"x":[1,0,0],"profile":[[3.95,2.95],[4.8,3.5],[3.95,4.05]],"angle":{a},"rise":7.5,"op":"cut"}}}}]"#,
        a = 5.0 * std::f64::consts::TAU
    );
    let o = run(&src);
    check(&o, "cut", 5.0, 7.5);
}

/// A V ridge of `turns` turns and pitch 1.5 from y = 3 up on a shaft of radius 4, as one thread or as two threads of
/// half the turns each, the second going on from where the first stops: the same solid, with its helical faces cut
/// in two in the second (a modelled thread whose faces are split otherwise than the file's: the read-back of a
/// threaded bolt).
fn long_ridge(turns: f64, halves: bool) -> String {
    let depth = 1.5 * turns + 10.0;
    let th = |id: &str, y0: f64, x: f64, t: f64| {
        format!(
            r#"{{"type":"thread","id":"{id}","explicit":{{"o":[0,{y0},0],"axis":[0,1,0],"x":[{x},0,0],"profile":[[3.95,2.95],[4.8,3.5],[3.95,4.05]],"angle":{a},"rise":{r},"op":"add"}}}}"#,
            a = t * std::f64::consts::TAU,
            r = 1.5 * t
        )
    };
    let threads = if halves {
        // (the second half starts turned by the first's turns: by a half turn when that is a whole and a half)
        let h = turns / 2.0;
        let x = (h * std::f64::consts::TAU).cos();
        format!("{},{}", th("F3", 0.0, 1.0, h), th("F4", 1.5 * h, x, h))
    } else {
        th("F3", 0.0, 1.0, turns)
    };
    format!(r#"[{sk},{{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":{depth}}},{threads}]"#, sk = circle("F1", 4.0))
}

fn solid(src: &str) -> ck_topo::body::Body {
    let (body, errs) = rebuild::rebuild(&feats(src)).unwrap();
    assert!(errs.is_empty(), "regen errors {errs:?}");
    body.expect("body")
}

/// The verification of a thread against the same thread with its faces cut otherwise (another face count, volume and
/// area to 1e-6) measures the gap between the two boundaries. That measure is bounded in work, not time
/// ([`ck_swedit::fastverify::deviation_work_limit`]): on a threaded bolt it ran for tens of minutes at each step of the
/// read-back. Returns the verdict and the work done.
fn thread_cut_otherwise(turns: f64) -> (rebuild::Verify, usize, usize) {
    use ck_swedit::fastverify::{deviation_work_limit, last_deviation_work, verify};
    let one = solid(&long_ridge(turns, false));
    let two = solid(&long_ridge(turns, true));
    assert_ne!(one.num_faces(), two.num_faces(), "the two halves should keep their own helical faces");
    let t = std::time::Instant::now();
    let v = verify(&one, &two);
    let ms = t.elapsed().as_millis();
    let (work, limit) = (last_deviation_work(), deviation_work_limit(&one, &two));
    eprintln!("{turns} turns, faces {} / {}: exact {} close {} rel {:e} gap {:?}, work {work} of {limit}, {ms} ms", one.num_faces(), two.num_faces(), v.exact, v.close, v.rel, v.sym_diff);
    assert!(!v.exact);
    // (the limit is checked between samples: one sample may search every face of the other body twice past it)
    assert!(work > 0 && work <= limit + 2 * (one.num_faces() + two.num_faces()), "work {work}, limit {limit}");
    // only a hang guard (the 20 s it had flaked on a busy box): the work bound above is the real check
    assert!(ms < 200_000, "{ms} ms to verify");
    (v, work, limit)
}

/// A short thread is measured to the end: close, the gap about nothing.
#[test]
fn a_short_thread_with_its_faces_cut_otherwise_is_close() {
    let (v, work, limit) = thread_cut_otherwise(5.0);
    assert!(work <= limit, "work {work}, limit {limit}");
    assert!(v.close && v.sym_diff.is_some_and(|g| g.abs() < 1e-6 * v.vol_orig), "close {} gap {:?}", v.close, v.sym_diff);
}

/// A long thread (the same few faces, each one long) runs past the work limit: the measure gives up there instead of
/// running on, and the verdict is left to the other tests.
#[test]
fn a_long_thread_with_its_faces_cut_otherwise_stops_at_the_work_limit() {
    let (_, work, limit) = thread_cut_otherwise(41.0);
    assert!(work > limit, "work {work}, limit {limit}: the long thread should reach the limit");
}
