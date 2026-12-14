//! The analysis queries `curvatureAt`, `curvatureMap` and `continuity` on solids answer byte for byte as they did
//! before they learnt to read surface bodies: one FNV-1a hash per query type over every whole reply (the `result`
//! JSON text and, for `curvatureMap`, its binary buffers) of the solid parts in the query golden file. The hashes
//! were recorded on the kernel before the change.

use ck_json::Json;

fn call(msg: &Json) -> (Json, Vec<u8>) {
    let body = ck_json::to_string(&Json::Obj(vec![("id".into(), Json::Num(1.0)), ("msg".into(), msg.clone())]));
    let r = ck_server::handle(body.as_bytes());
    let (j, bin) = ck_server::reply::decode(&r).unwrap();
    (ck_json::parse(j).unwrap(), bin.to_vec())
}

fn fnv(h: &mut u64, bytes: &[u8]) {
    for &b in bytes {
        *h ^= b as u64;
        *h = h.wrapping_mul(0x100000001b3);
    }
}

/// The `result` of a reply (or its `error`) as text, then its buffers.
fn fold(h: &mut u64, r: &(Json, Vec<u8>)) {
    let part = r.0.get("result").or_else(|| r.0.get("error")).cloned().unwrap_or(Json::Null);
    fnv(h, ck_json::to_string(&part).as_bytes());
    fnv(h, &r.1);
}

fn obj(kv: Vec<(&str, Json)>) -> Json {
    Json::Obj(kv.into_iter().map(|(k, v)| (k.to_string(), v)).collect())
}

/// (curvatureAt, curvatureMap, continuity) hashes and the number of parts they cover.
fn hashes() -> ([u64; 3], usize) {
    ck_wasm::engine::install();
    let g = ck_json::parse(include_str!("../../ck-model/tests/golden/queries.json")).unwrap();
    let mut h = [0xcbf29ce484222325u64; 3];
    let mut parts = 0;
    for (_, case) in g.as_obj().unwrap() {
        let (reg, _) = call(&obj(vec![("type", "regen".into()), ("tag", "main".into()), ("part", case.get("part").unwrap().clone())]));
        if reg.path(&["result", "body"]).map_or(true, |b| b.is_null()) {
            continue;
        }
        parts += 1;
        for q in case.get_arr("queries").unwrap() {
            let msg = q.get("msg").unwrap();
            if msg.get_str("type") == Some("curvatureAt") {
                fold(&mut h[0], &call(msg));
            }
        }
        let map = call(&obj(vec![("type", "curvatureMap".into()), ("tag", "main".into())]));
        fold(&mut h[1], &map);
        // continuity: the whole body at G2 and G1, and the edges of the first two faces at G3
        for req in ["G2", "G1"] {
            fold(&mut h[2], &call(&obj(vec![("type", "continuity".into()), ("tag", "main".into()), ("whole", Json::Bool(true)), ("required", req.into())])));
        }
        let faces: Vec<Json> = map.0.path(&["result", "bodies"]).and_then(Json::as_arr).and_then(|b| b.first()).and_then(|b| b.get_arr("faces")).unwrap_or(&[]).iter().take(2).cloned().collect();
        let refs: Vec<Json> = faces.into_iter().map(|id| obj(vec![("kind", "face".into()), ("id", id)])).collect();
        fold(&mut h[2], &call(&obj(vec![("type", "continuity".into()), ("tag", "main".into()), ("refs", Json::Arr(refs)), ("required", "G3".into())])));
    }
    (h, parts)
}

#[test]
fn solid_analysis_replies_unchanged() {
    let (h, parts) = hashes();
    eprintln!("analysis reply hashes over {parts} parts: curvatureAt {:016x} curvatureMap {:016x} continuity {:016x}", h[0], h[1], h[2]);
    // recorded on kernel main 47087132 (before surface bodies were analysed), 68 parts
    assert_eq!(parts, 68);
    assert_eq!(h, [0x52fb1968b3598704, 0xd954f5a28cbc5b52, 0x6e0adb9b7831e701], "a solid-only analysis reply changed");
}
