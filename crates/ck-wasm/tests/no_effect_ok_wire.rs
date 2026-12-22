//! `opts.noEffectOk` on the wire: a cut whose tool clears the body is the error `cutNoEffect` by default and a success
//! with the warning `cutNoEffect {unchanged: true}` with the option. The option is part of the regen cache key, so a
//! cached run of one setting is never served to the other; `false` is the default and keeps the default's key.

use ck_json::Json;

fn raw(msg: &str) -> Vec<u8> {
    ck_wasm::engine::install();
    ck_server::handle(format!(r#"{{"id":1,"msg":{msg}}}"#).as_bytes())
}

fn parse(r: &[u8]) -> Json {
    let jl = u32::from_le_bytes([r[0], r[1], r[2], r[3]]) as usize;
    ck_json::parse(std::str::from_utf8(&r[4..4 + jl]).unwrap()).unwrap()
}

/// A torus about Z (R 30, r 8) and a box whose floor is 1e-4 above its top, cut from it.
const PART: &str = r#"{"format":"ck-part","version":1,"features":[
{"type":"torus","id":"F1","op":"newBody","body":"A","center":[0,0,0],"axis":[0,0,1],"majorRadius":30,"minorRadius":8},
{"type":"box","id":"F2","op":"cut","target":[{"body":"A"}],"center":[0,0,12.0001],"size":[92,92,8]}]}"#;

/// (error codes, warning codes, cacheStats.fullHit) of a regen with these options.
fn regen(opts: &str) -> (Vec<String>, Vec<String>, Option<bool>) {
    let r = parse(&raw(&format!(r#"{{"type":"regen","tag":"main","part":{PART},"opts":{opts}}}"#)));
    let res = r.get("result").expect("a result");
    let codes = |k: &str| -> Vec<String> {
        res.get(k)
            .and_then(|a| a.as_arr())
            .map(|a| a.iter().filter_map(|e| e.as_arr().and_then(|p| p.get(1)).and_then(|o| o.get_str("code")).map(|c| c.to_string())).collect())
            .unwrap_or_default()
    };
    let full = res.get("cacheStats").and_then(|s| s.get_bool("fullHit"));
    (codes("errors"), codes("warnings"), full)
}

#[test]
fn the_option_changes_the_answer_and_the_cache_keeps_them_apart() {
    std::thread::spawn(|| {
        let (e, w, _) = regen("{}");
        assert_eq!(e, vec!["cutNoEffect".to_string()], "default: {e:?} {w:?}");
        let (e, w, full) = regen(r#"{"noEffectOk":true,"cacheStats":true}"#);
        assert!(e.is_empty(), "with the option: {e:?}");
        assert!(w.contains(&"cutNoEffect".to_string()), "with the option: warnings {w:?}");
        assert_ne!(full, Some(true), "the default's cached run was served to the option");
        let (e, _, full) = regen(r#"{"cacheStats":true}"#);
        assert_eq!(e, vec!["cutNoEffect".to_string()], "default again: {e:?}");
        assert_eq!(full, Some(true), "the default's run is cached under its own key");
        let (e, _, full) = regen(r#"{"noEffectOk":false,"cacheStats":true}"#);
        assert_eq!(e, vec!["cutNoEffect".to_string()], "false: {e:?}");
        assert_eq!(full, Some(true), "false keeps the default's key");
        let (e, _, full) = regen(r#"{"noEffectOk":true,"cacheStats":true}"#);
        assert!(e.is_empty(), "the option again: {e:?}");
        assert_eq!(full, Some(true), "the option's run is cached under its own key");
    })
    .join()
    .unwrap();
}
