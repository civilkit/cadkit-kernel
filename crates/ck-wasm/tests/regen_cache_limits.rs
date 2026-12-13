//! The regen cache and the time limits (docs/kernel-interface.md, "Regen cache and time limits"): a cached state is
//! served only to a request whose `featureTimeMs` / `regenTimeMs` the build that made it would have met; otherwise the
//! document is rebuilt so the limit applies as to a cold run. The host clock is faked (it advances a fixed step per
//! reading, per thread), so no real time passes. A kernel instance is a thread here (the server and the cache are
//! thread-local).

use ck_json::Json;
use std::cell::Cell;

thread_local! { static T: Cell<f64> = const { Cell::new(0.0) }; }

/// 100 ms per reading.
fn step_clock() -> f64 {
    T.with(|t| {
        t.set(t.get() + 100.0);
        t.get()
    })
}

fn raw(msg: &str) -> Vec<u8> {
    ck_wasm::engine::install();
    ck_core::budget::set_clock(step_clock);
    ck_server::handle(format!(r#"{{"id":1,"msg":{msg}}}"#).as_bytes())
}

fn result(r: &[u8]) -> Json {
    let jl = u32::from_le_bytes([r[0], r[1], r[2], r[3]]) as usize;
    ck_json::parse(std::str::from_utf8(&r[4..4 + jl]).unwrap()).unwrap().get("result").unwrap().clone()
}

const PART: &str = r#"{"format":"ck-part","version":1,"features":[
 {"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":40,"y":0},{"id":"p3","x":40,"y":20},{"id":"p4","x":0,"y":20}],
  "entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
 {"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}]}"#;

fn regen(opts: &str) -> Json {
    result(&raw(&format!(r#"{{"type":"regen","tag":"preview","part":{PART},"opts":{{"cacheStats":true{opts}}}}}"#)))
}

fn codes(r: &Json) -> String {
    ck_json::to_string(r.get("errors").unwrap())
}

fn full_hit(r: &Json) -> bool {
    r.get("cacheStats").unwrap().get_bool("fullHit") == Some(true)
}

fn in_thread(f: fn()) {
    std::thread::spawn(f).join().unwrap();
}

/// A state built without a limit still serves a request whose limits the build time meets.
#[test]
fn a_cached_success_is_served_when_it_fits_the_limits() {
    in_thread(|| {
        let first = regen("");
        assert_eq!(codes(&first), "[]");
        assert!(first.get("body").is_some_and(|b| *b != Json::Null));
        let again = regen(r#","featureTimeMs":100000,"regenTimeMs":100000"#);
        assert!(full_hit(&again), "{}", ck_json::to_string(again.get("cacheStats").unwrap()));
        assert_eq!(codes(&again), "[]");
    });
}

/// The same document, but a feature limit the original build exceeded: not served, the feature is stopped.
#[test]
fn a_cached_success_is_not_served_past_the_feature_limit() {
    in_thread(|| {
        assert_eq!(codes(&regen("")), "[]");
        let tight = regen(r#","featureTimeMs":50"#);
        assert!(!full_hit(&tight));
        assert_eq!(tight.get("cacheStats").unwrap().get_f64("reusedFeatures"), Some(0.0));
        assert!(codes(&tight).contains("featureBudgetExceeded"), "{}", codes(&tight));
        // the stopped run is not stored and does not poison the cache: the unlimited request is still fine and served
        let after = regen("");
        assert_eq!(codes(&after), "[]");
        assert!(full_hit(&after));
        assert!(after.get("body").is_some_and(|b| *b != Json::Null));
    });
}

/// The same for the whole-document limit.
#[test]
fn a_cached_success_is_not_served_past_the_regen_limit() {
    in_thread(|| {
        assert_eq!(codes(&regen("")), "[]");
        let tight = regen(r#","regenTimeMs":50"#);
        assert!(!full_hit(&tight));
        assert!(codes(&tight).contains("regenBudgetExceeded") || codes(&tight).contains("featureBudgetExceeded"), "{}", codes(&tight));
        // a limit between the cost of one feature and the whole serves the shorter prefix only
        let mid = regen(r#","regenTimeMs":100000,"featureTimeMs":100000"#);
        assert!(full_hit(&mid));
    });
}

/// `featureTimes` of a reply: `(id, ms, reused)` per entry, or `None` when the reply has none.
fn times(r: &Json) -> Option<Vec<(String, f64, bool)>> {
    let a = r.get_arr("featureTimes")?;
    Some(a.iter().map(|t| (t.get_str("id").unwrap().to_string(), t.get_f64("ms").unwrap(), t.get_bool("reused") == Some(true))).collect())
}

fn regen_part(part: &str, opts: &str) -> Json {
    result(&raw(&format!(r#"{{"type":"regen","tag":"preview","part":{part},"opts":{{"cacheStats":true{opts}}}}}"#)))
}

fn reused(r: &Json) -> f64 {
    r.get("cacheStats").unwrap().get_f64("reusedFeatures").unwrap()
}

/// A second block on the first: sketch F3 and extrude F4.
fn with_second_block(depth: f64) -> String {
    PART.replace(
        r#""depth":10}]}"#,
        &format!(
            r#""depth":10}},
 {{"type":"sketch","id":"F3","plane":{{"kind":"std","id":"top"}},"points":[{{"id":"p1","x":10,"y":5}},{{"id":"p2","x":30,"y":5}},{{"id":"p3","x":30,"y":15}},{{"id":"p4","x":10,"y":15}}],
  "entities":[{{"type":"line","id":"e1","p1":"p1","p2":"p2"}},{{"type":"line","id":"e2","p1":"p2","p2":"p3"}},{{"type":"line","id":"e3","p1":"p3","p2":"p4"}},{{"type":"line","id":"e4","p1":"p4","p2":"p1"}}],"constraints":[]}},
 {{"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"blind","depth":{depth}}}]}}"#
        ),
    )
}

/// `featureTimes` is on the reply on request only (it is not part of the oracle's reply); a run continued from the cache
/// keeps the times of the features it reused, marked `reused`.
#[test]
fn feature_times_on_request_and_reused_ones_marked() {
    in_thread(|| {
        let first = regen("");
        assert!(times(&first).is_none(), "featureTimes only on request");
        let again = regen(r#","featureTimes":true"#);
        assert!(full_hit(&again));
        let t = times(&again).expect("featureTimes");
        assert_eq!(t.iter().map(|x| x.0.as_str()).collect::<Vec<_>>(), ["F1", "F2"]);
        assert!(t.iter().all(|x| x.1 >= 100.0 && x.2), "{t:?}");
        let longer = regen_part(&with_second_block(20.0), r#","featureTimes":true"#);
        assert_eq!(codes(&longer), "[]");
        let t = times(&longer).unwrap();
        assert_eq!(t.iter().map(|x| (x.0.as_str(), x.2)).collect::<Vec<_>>(), [("F1", true), ("F2", true), ("F3", false), ("F4", false)]);
    });
}

/// A run a tiny whole-regen limit cut short: every later feature is listed with `regenBudgetExceeded` (the history is
/// whole), the reply carries `featureTimes` unasked (which feature took the time), and the same document, or an edit
/// of it, then builds in full under the default limit: nothing of the cut run was kept.
#[test]
fn a_cut_short_part_keeps_its_history_and_stays_editable() {
    in_thread(|| {
        let doc = with_second_block(20.0);
        let cut = regen_part(&doc, r#","regenTimeMs":600,"featureTimeMs":0"#);
        let errs = cut.get_arr("errors").unwrap();
        assert!(!errs.is_empty());
        let failed: Vec<&str> = errs.iter().map(|e| e.as_arr().unwrap()[0].as_str().unwrap()).collect();
        let ids = ["F1", "F2", "F3", "F4"];
        assert_eq!(failed, ids[ids.len() - failed.len()..], "{}", codes(&cut));
        assert!(codes(&cut).contains("regenBudgetExceeded"), "{}", codes(&cut));
        let t = times(&cut).expect("featureTimes on a cut-short run");
        assert!(!t.is_empty() && t.iter().all(|x| !x.2), "{t:?}");
        let whole = regen_part(&doc, "");
        assert_eq!(codes(&whole), "[]");
        assert!(whole.get("body").is_some_and(|b| *b != Json::Null));
        assert!(times(&whole).is_none());
        let edited = regen_part(&with_second_block(25.0), "");
        assert_eq!(codes(&edited), "[]");
        assert!(edited.get("body").is_some_and(|b| *b != Json::Null));
    });
}

/// A run continued from a cached state counts that state's build time against `regenTimeMs`, as a cold run would: at
/// the smallest limit that admits the stored three-feature prefix, the fourth feature has no time left and stops.
#[test]
fn a_resumed_run_counts_the_cached_build_time_against_the_regen_limit() {
    in_thread(|| {
        let three = with_second_block(20.0).replace(r#",
 {"type":"extrude","id":"F4","op":"add","sketch":"F3","end":"blind","depth":20}]}"#, "]}");
        assert!(!three.contains(r#""id":"F4""#) && three.contains(r#""id":"F3""#));
        assert_eq!(codes(&regen_part(&three, "")), "[]");
        let four = with_second_block(20.0);
        let mut limit = 100.0;
        loop {
            let r = regen_part(&four, &format!(r#","regenTimeMs":{limit},"featureTimeMs":0"#));
            if reused(&r) >= 3.0 {
                assert_eq!(reused(&r), 3.0);
                let errs = r.get_arr("errors").unwrap();
                assert_eq!(errs.len(), 1, "{}", codes(&r));
                let e = errs[0].as_arr().unwrap();
                assert_eq!((e[0].as_str(), e[1].get_str("code")), (Some("F4"), Some("regenBudgetExceeded")), "{}", codes(&r));
                assert!(e[1].get("params").and_then(|p| p.get_f64("elapsedMs")).is_some_and(|ms| ms >= limit), "{}", codes(&r));
                let t = times(&r).unwrap();
                assert_eq!(t.iter().map(|x| (x.0.as_str(), x.2)).collect::<Vec<_>>(), [("F1", true), ("F2", true), ("F3", true)]);
                break;
            }
            limit += 100.0;
            assert!(limit < 1e6, "the three-feature prefix was never served");
        }
    });
}
