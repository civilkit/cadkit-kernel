//! Editing a fillet radius in one kernel instance (regen cache, view cache, tessellation cache warm) gives the same reply
//! as the same document in a fresh instance: the wheel with R5 on two rim edges, then a second fillet on the eight vertical
//! edges, its radius edited 10 -> 6 -> 10 (blend_cases.json: wheel-r5-then-vertical-r10).
use ck_json::Json;

fn raw(msg: &str) -> Vec<u8> {
    ck_wasm::engine::install();
    ck_server::handle(format!(r#"{{"id":1,"msg":{msg}}}"#).as_bytes())
}
fn parse(r: &[u8]) -> Json {
    let jl = u32::from_le_bytes([r[0], r[1], r[2], r[3]]) as usize;
    ck_json::parse(std::str::from_utf8(&r[4..4 + jl]).unwrap()).unwrap()
}

fn doc(r2: f64) -> String {
    let d = ck_json::parse(include_str!("../../ck-model/tests/fixtures/blend_cases.json")).unwrap();
    let case = d.get_arr("cases").unwrap().iter().find(|c| c.get_str("id") == Some("wheel-r5-then-vertical-r10")).unwrap();
    let mut feats = d.get("bases").unwrap().get("wheel").unwrap().as_arr().unwrap().to_vec();
    feats.push(case.get("pre").unwrap().clone());
    let f = ck_json::to_string(case.get("fillet").unwrap()).replace(r#""radius":10"#, &format!(r#""radius":{r2}"#));
    feats.push(ck_json::parse(&f).unwrap());
    format!(r#"{{"format":"ck-part","version":1,"features":{}}}"#, ck_json::to_string(&Json::Arr(feats)))
}

fn regen(part: &str, tag: &str) -> Vec<u8> {
    raw(&format!(r#"{{"type":"regen","tag":"{tag}","part":{part},"opts":{{"cacheStats":true}}}}"#))
}
fn cold(part: &str, tag: &str) -> Vec<u8> {
    let (p, t) = (part.to_string(), tag.to_string());
    std::thread::spawn(move || regen(&p, &t)).join().unwrap()
}
/// (errors, body face count, volume-ish fingerprint of the reply without the cache stats)
fn summary(r: &[u8]) -> (String, usize) {
    let j = parse(r);
    let res = j.get("result").unwrap();
    let errs = res.get("errors").map(ck_json::to_string).unwrap_or_default();
    let body = res.get("body").map(ck_json::to_string).unwrap_or_default();
    (errs, body.len())
}
fn strip(r: &[u8]) -> Vec<u8> {
    // the reply but for the cache statistics, which differ by design
    let mut j = parse(r);
    if let Json::Obj(m) = &mut j {
        if let Some(Json::Obj(res)) = m.iter_mut().find(|(k, _)| k == "result").map(|(_, v)| v) {
            res.retain(|(k, _)| k != "cacheStats");
        }
    }
    ck_json::to_string(&j).into_bytes()
}

#[test]
fn editing_the_second_fillet_radius_never_returns_a_stale_result() {
    std::thread::spawn(|| {
        for tag in ["main", "preview"] {
            for r2 in [10.0, 6.0, 10.0, 6.0, 8.0, 10.0] {
                let d = doc(r2);
                let warm = regen(&d, tag);
                let fresh = cold(&d, tag);
                let (we, wl) = summary(&warm);
                let (fe, fl) = summary(&fresh);
                println!("{tag} R{r2}: warm errors {we} body {wl}B | fresh errors {fe} body {fl}B");
                assert_eq!(strip(&warm), strip(&fresh), "{tag} R{r2}: the warm reply differs from a fresh instance");
            }
        }
    })
    .join()
    .unwrap();
}
