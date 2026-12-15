//! Review probe: curvatureAt / curvatureMap / continuity replies on surface bodies and solids with
//! curved faces, hashed and printed, to compare a base build with a branch build.
use ck_json::Json;

fn call(msg: &str) -> (String, Vec<u8>) {
    ck_wasm::engine::install();
    let body = format!(r#"{{"id":1,"msg":{msg}}}"#);
    let r = ck_server::handle(body.as_bytes());
    let (j, bin) = ck_server::reply::decode(&r).unwrap();
    (j.to_string(), bin.to_vec())
}

fn fnv(bytes: &[u8]) -> u64 {
    let mut h = 0xcbf29ce484222325u64;
    for &b in bytes {
        h ^= b as u64;
        h = h.wrapping_mul(0x100000001b3);
    }
    h
}

const BOX: &str = r#"{"type":"sketch","id":"F1","plane":{"kind":"std","id":"front"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":40,"y":0},{"id":"p3","x":40,"y":20},{"id":"p4","x":0,"y":20}],"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}"#;

#[test]
fn analysis_hashes_for_review() {
    let parts = [
        ("sheet", format!(r#"{BOX},{{"type":"fillet","id":"F5","radius":3,"edges":[{{"faces":["F2.S.e1","F2.C1"],"at":[20,0,10]}}]}},{{"type":"deleteFace","id":"F3","faces":["F2.C1"],"mode":"delete"}}"#)),
        ("sphere", r#"{"type":"sphere","id":"S","radius":7,"center":[1,2,3]}"#.to_string()),
        ("torus", r#"{"type":"torus","id":"T","majorRadius":20,"minorRadius":5}"#.to_string()),
        ("patch", r#"{"type":"surfacePatch","id":"P","degree":3,"points":[[[0,0,0],[0,10,1],[0,20,0],[0,30,2]],[[10,0,1],[10,10,4],[10,20,-2],[10,30,0]],[[20,0,0],[20,10,1],[20,20,3],[20,30,1]],[[30,0,2],[30,10,0],[30,20,1],[30,30,0]]]}"#.to_string()),
    ];
    for (tag, feats) in &parts {
        let (reg, _) = call(&format!(r#"{{"type":"regen","tag":"{tag}","part":{{"format":"ck-part","version":1,"features":[{feats}]}}}}"#));
        let regj = ck_json::parse(&reg).unwrap();
        let (map, bin) = call(&format!(r#"{{"type":"curvatureMap","tag":"{tag}"}}"#));
        let mut all = map.clone().into_bytes();
        all.extend(&bin);
        println!("HASH {tag} curvatureMap {:016x} ({} bytes json, {} bin)", fnv(&all), map.len(), bin.len());
        // faces of every body in the map
        let mj = ck_json::parse(&map).unwrap();
        let mut faces = vec![];
        if let Some(bs) = mj.path(&["result", "bodies"]).and_then(Json::as_arr) {
            for b in bs {
                for f in b.get_arr("faces").unwrap_or(&[]) {
                    if let Some(s) = f.as_str() {
                        faces.push(s.to_string());
                    }
                }
            }
        }
        let _ = regj;
        for f in &faces {
            for p in ["[0,0,0]", "[20,5,8]", "[1,2,10]", "[15,15,1]"] {
                let (r, _) = call(&format!(r#"{{"type":"curvatureAt","tag":"{tag}","points":[{{"face":"{f}","p":{p}}}]}}"#));
                println!("HASH {tag} curvatureAt {f} {p} {:016x}", fnv(r.as_bytes()));
            }
        }
        let (c, _) = call(&format!(r#"{{"type":"continuity","tag":"{tag}","whole":true,"required":"G2"}}"#));
        println!("HASH {tag} continuity {:016x}", fnv(c.as_bytes()));
    }
}
