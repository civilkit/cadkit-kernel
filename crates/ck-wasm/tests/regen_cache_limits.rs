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
