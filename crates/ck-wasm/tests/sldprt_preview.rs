//! `sldprtPreview` through the request protocol: the thumbnail and the stored display mesh of a part file, the refusal of
//! a file without a display list, and (where the local corpus is present: `SW_CORPUS`, default `<repo>/corpus-local/samples`,
//! not committed) two public NIST parts with their triangle counts, boxes and the time to answer.

use ck_json::Json;
use std::time::Instant;

/// The reply's `result` (or its error text) and the binary area the `$buf` descriptors point into.
fn request(msg: Vec<(String, Json)>) -> (Json, Vec<u8>) {
    ck_wasm::engine::install();
    let body = ck_json::to_string(&Json::Obj(vec![("id".into(), Json::Num(1.0)), ("msg".into(), Json::Obj(msg))]));
    let r = ck_server::handle(body.as_bytes());
    let (j, bin) = ck_server::reply::decode(&r).unwrap();
    (ck_json::parse(j).unwrap(), bin.to_vec())
}

fn preview(bytes: &[u8]) -> (Json, Vec<u8>) {
    let (j, bin) = request(vec![("type".into(), "sldprtPreview".into()), ("data".into(), ck_text::base64_encode(bytes).into())]);
    (j.get("result").unwrap_or_else(|| panic!("{}", ck_json::to_string(&j))).clone(), bin)
}

fn fixture(name: &str) -> Vec<u8> {
    std::fs::read(format!("{}/../ck-sldprt/tests/fixtures/{name}.sldprt", env!("CARGO_MANIFEST_DIR"))).unwrap()
}

fn buf<'a>(d: &Json, bin: &'a [u8], ty: &str) -> &'a [u8] {
    assert!(d.get("$buf").is_some(), "{}", ck_json::to_string(d));
    assert_eq!(d.get_str("type"), Some(ty));
    let (len, off) = (d.get_f64("len").unwrap() as usize, d.get_f64("offset").unwrap() as usize);
    &bin[off..off + 4 * len]
}
fn f32s(d: &Json, bin: &[u8]) -> Vec<f32> {
    buf(d, bin, "f32").chunks_exact(4).map(|b| f32::from_le_bytes(b.try_into().unwrap())).collect()
}
fn u32s(d: &Json, bin: &[u8]) -> Vec<u32> {
    buf(d, bin, "u32").chunks_exact(4).map(|b| u32::from_le_bytes(b.try_into().unwrap())).collect()
}
fn nums(j: &Json) -> Vec<f64> {
    j.as_arr().unwrap().iter().flat_map(|c| c.as_arr().unwrap().iter().map(|v| v.as_f64().unwrap())).collect()
}

#[test]
fn cube_thumbnail_mesh_and_labels() {
    let (r, bin) = preview(&fixture("sw2022_cube_10mm"));
    assert_eq!(r.get_bool("ok"), Some(true), "{}", ck_json::to_string(&r));
    assert!(r.get("stale").is_none() && r.get("code").is_none() && r.get("reason").is_none());
    assert_eq!(r.get_f64("displayListVersion"), Some(15000.0));
    let t = r.get("thumbnail").unwrap();
    assert_eq!(t.get_str("mime"), Some("image/png"));
    assert!(t.get_f64("width").unwrap() > 0.0 && t.get_str("base64").unwrap().starts_with("iVBOR"));
    let m = r.get("mesh").unwrap();
    assert_eq!(m.get_str("units"), Some("mm"));
    assert_eq!((m.get_f64("triangles"), m.get_f64("vertices")), (Some(12.0), Some(24.0)));
    assert_eq!(nums(m.get("bbox").unwrap()), vec![0.0, 0.0, 0.0, 10.0, 10.0, 10.0]);
    let (pos, nrm, idx) = (f32s(m.get("positions").unwrap(), &bin), f32s(m.get("normals").unwrap(), &bin), u32s(m.get("indices").unwrap(), &bin));
    assert_eq!((pos.len(), nrm.len(), idx.len()), (72, 72, 36));
    assert!(idx.iter().all(|&i| i < 24) && pos.iter().all(|v| (0.0..=10.0).contains(v)));
    // every triangle's winding agrees with its stored normals, and the mesh closes a 10 mm cube
    let p = |i: u32| [pos[3 * i as usize] as f64, pos[3 * i as usize + 1] as f64, pos[3 * i as usize + 2] as f64];
    let mut vol = 0.0;
    for t in idx.chunks_exact(3) {
        let (a, b, c) = (p(t[0]), p(t[1]), p(t[2]));
        let g = [(b[1] - a[1]) * (c[2] - a[2]) - (b[2] - a[2]) * (c[1] - a[1]), (b[2] - a[2]) * (c[0] - a[0]) - (b[0] - a[0]) * (c[2] - a[2]), (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])];
        let n = &nrm[3 * t[0] as usize..3 * t[0] as usize + 3];
        assert!(g[0] * n[0] as f64 + g[1] * n[1] as f64 + g[2] * n[2] as f64 > 0.0);
        vol += (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0;
    }
    assert!((vol - 1000.0).abs() < 1e-3, "{vol}");
    // faces: consecutive triangle ranges, each with the file's persistent reference and the Parasolid face tag
    let faces = m.get_arr("faces").unwrap();
    assert_eq!(faces.len(), 6);
    let mut tags = vec![];
    for (k, f) in faces.iter().enumerate() {
        assert_eq!((f.get_f64("first"), f.get_f64("count")), (Some(2.0 * k as f64), Some(2.0)));
        let l = f.get("label").unwrap();
        assert_eq!(l.get_str("kind"), Some("surfId"));
        assert!(l.get_f64("featureId").is_some() && l.get_str("text").unwrap().contains("SurfIdRep_c,") && l.get_str("rep").is_some());
        tags.push(l.get_f64("tag").unwrap() as i64);
    }
    tags.sort_unstable();
    tags.dedup();
    assert_eq!(tags.len(), 6);
    let notes: Vec<&str> = r.get_arr("notes").unwrap().iter().filter_map(|n| n.as_str()).collect();
    assert!(notes.iter().any(|n| n.starts_with("a preview")) && notes.iter().any(|n| n.starts_with("the display list carries the model's update stamp")), "{notes:?}");
}

/// A modern container holding the one stream `name` (stored, not compressed).
fn container_with(name: &str, data: &[u8]) -> Vec<u8> {
    let mut out = vec![0, 0, 0, 0, 0, 0, 0, 4];
    out.extend_from_slice(&[0x14, 0x00, 0x06, 0x00, 0x08, 0x00]);
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&ck_sldprt::inflate::crc32(data).to_le_bytes());
    out.extend_from_slice(&((5 + data.len()) as u32).to_le_bytes());
    out.extend_from_slice(&(data.len() as u32).to_le_bytes());
    out.extend_from_slice(&(name.len() as u32).to_le_bytes());
    out.extend(name.bytes().map(|b| (b << 4) | (b >> 4)));
    out.push(1);
    out.extend_from_slice(&(data.len() as u16).to_le_bytes());
    out.extend_from_slice(&(!(data.len() as u16)).to_le_bytes());
    out.extend_from_slice(data);
    out.extend_from_slice(&[0; 16]);
    out
}

#[test]
fn files_without_a_display_mesh_are_refused_with_a_reason() {
    // a part file with no display list stream: no mesh, a reason, not an error reply
    let (r, bin) = preview(&container_with("Contents/Config-0-Partition", b"no display list in this file"));
    assert_eq!((r.get_bool("ok"), r.get_str("code")), (Some(false), Some("display.missing")), "{}", ck_json::to_string(&r));
    assert!(r.get_str("reason").is_some_and(|s| !s.is_empty()));
    assert!(r.get("mesh").is_none() && r.get("stale").is_none() && r.get("thumbnail").is_none() && r.get_arr("notes").is_some() && bin.is_empty());
    // a display list that holds no face record (a part saved without its tessellation)
    let (r, _) = preview(&container_with("Contents/DisplayLists", b"lights and line fonts, no uoTempFaceTessData_c record"));
    assert_eq!((r.get_bool("ok"), r.get_str("code")), (Some(false), Some("display.none")), "{}", ck_json::to_string(&r));
    // not a part file
    let (r, _) = preview(b"hello");
    assert_eq!((r.get_bool("ok"), r.get_str("code")), (Some(false), Some("container.format")));
    assert!(r.get_arr("notes").is_some());
    // the request itself wrong: an error reply
    let (j, _) = request(vec![("type".into(), "sldprtPreview".into())]);
    assert!(j.get("result").is_none() && ck_json::to_string(&j).contains("data (the .SLDPRT file as base64) is required"));
    let (j, _) = request(vec![("type".into(), "sldprtPreview".into()), ("data".into(), "***".into())]);
    assert!(j.get("result").is_none(), "{}", ck_json::to_string(&j));
}

/// A display mesh over the limit: `ok:false` with `limit.mesh`, the thumbnail still there, no buffers; at the limit, the mesh.
#[test]
fn a_mesh_over_the_limit_answers_the_code_and_keeps_the_thumbnail() {
    let bytes = fixture("sw2022_cube_10mm");
    let reply = |n: usize| {
        let pre = ck_sldprt::display::preview_with(&bytes, &ck_sldprt::Limits { max_mesh_verts: n, ..Default::default() }).unwrap();
        let mut bufs = ck_server::reply::Buffers::new();
        (ck_wasm::sldprt_preview::reply_of(&pre, &mut bufs), bufs.count())
    };
    // (the cube: 24 vertices, 12 triangles)
    let (r, buffers) = reply(23);
    assert_eq!((r.get_bool("ok"), r.get_str("code"), buffers), (Some(false), Some("limit.mesh"), 0), "{}", ck_json::to_string(&r));
    assert!(r.get_str("reason").is_some_and(|s| s.contains("24 vertices")) && r.get("mesh").is_none() && r.get("stale").is_none());
    assert!(r.get("thumbnail").and_then(|t| t.get_str("base64")).is_some_and(|b| b.starts_with("iVBOR")) && r.get_arr("notes").is_some());
    let (r, buffers) = reply(24);
    assert_eq!((r.get_bool("ok"), r.get("mesh").and_then(|m| m.get_f64("triangles")), buffers), (Some(true), Some(12.0), 3));
    assert!(r.get("code").is_none());
}

/// A SolidWorks 2011 file (OLE2): the mesh is there, its faces carry no label this reader finds.
#[test]
fn an_ole2_file_answers_its_mesh_without_labels() {
    let (r, _) = preview(&fixture("sw2011_cube_10mm_ole2"));
    assert_eq!((r.get_bool("ok"), r.get_f64("displayListVersion")), (Some(true), Some(4700.0)), "{}", ck_json::to_string(&r));
    let m = r.get("mesh").unwrap();
    assert_eq!((m.get_f64("triangles"), nums(m.get("bbox").unwrap())), (Some(12.0), vec![0.0, 0.0, 0.0, 10.0, 10.0, 10.0]));
    assert!(m.get_arr("faces").unwrap().iter().all(|f| f.get("label") == Some(&Json::Null)));
    assert!(r.get_arr("notes").unwrap().iter().any(|n| n.as_str() == Some("6 of 6 faces have no label")));
}

/// The preview leaves the session alone: an imported part answers the same before and after.
#[test]
fn the_preview_does_not_touch_the_session() {
    let bytes = fixture("sw2022_cube_hole_5mm");
    let import = vec![("type".to_string(), Json::from("importSldprt")), ("tag".into(), "t".into()), ("data".into(), ck_text::base64_encode(&bytes).into())];
    let (a, _) = request(import);
    assert!(a.get("result").and_then(|r| r.get("body")).is_some_and(|b| *b != Json::Null));
    let mass = || ck_json::to_string(request(vec![("type".into(), "massProps".into()), ("tag".into(), "t".into())]).0.get("result").unwrap());
    let before = mass();
    let (r, _) = preview(&bytes);
    assert_eq!((r.get_bool("ok"), r.get("mesh").and_then(|m| m.get_arr("faces")).map(|f| f.len())), (Some(true), Some(7)));
    assert_eq!(before, mass());
}

#[test]
fn nist_parts_answer_in_milliseconds() {
    let dir = std::env::var("SW_CORPUS").map(std::path::PathBuf::from).unwrap_or_else(|_| std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../corpus-local/samples"));
    // (name, faces, triangles, box in mm)
    let want: [(&str, usize, usize, [f64; 6]); 2] = [("nist_ctc_01", 139, 2886, [-400.0, -225.0, -100.0, 400.0, 225.0, 50.0]), ("nist_ftc_07", 272, 9842, [-155.8, -123.19, -111.35, 155.8, 12.7, 111.35])];
    for (name, faces, tris, bbox) in want {
        let Ok(bytes) = std::fs::read(dir.join(name).join("part.SLDPRT")) else {
            println!("{name}: not in the local corpus, skipped");
            continue;
        };
        let data = ck_text::base64_encode(&bytes);
        let body = ck_json::to_string(&Json::Obj(vec![("id".into(), Json::Num(1.0)), ("msg".into(), Json::Obj(vec![("type".into(), "sldprtPreview".into()), ("data".into(), data.into())]))]));
        ck_wasm::engine::install();
        // the whole request (parsing the message and its base64 included), best of 7
        let mut best = f64::MAX;
        let mut reply = vec![];
        for _ in 0..7 {
            let t = Instant::now();
            reply = ck_server::handle(body.as_bytes());
            best = best.min(t.elapsed().as_secs_f64() * 1e3);
        }
        let (j, bin) = ck_server::reply::decode(&reply).unwrap();
        let r = ck_json::parse(j).unwrap().get("result").unwrap().clone();
        assert_eq!(r.get_bool("ok"), Some(true), "{name}");
        assert!(r.get("stale").is_none(), "{name}: {:?}", r.get_str("stale"));
        assert!(r.get("thumbnail").is_some(), "{name}");
        let m = r.get("mesh").unwrap();
        let got = nums(m.get("bbox").unwrap());
        println!("{name}: file {:.2} MB, {best:.1} ms, reply {:.2} MB (json {:.0} KB), faces {}, triangles {}, bbox {got:?}", bytes.len() as f64 / 1e6, reply.len() as f64 / 1e6, j.len() as f64 / 1e3, m.get_arr("faces").unwrap().len(), m.get_f64("triangles").unwrap());
        assert_eq!((m.get_arr("faces").unwrap().len(), m.get_f64("triangles").unwrap() as usize), (faces, tris), "{name}");
        assert!(got.iter().zip(&bbox).all(|(a, b)| (a - b).abs() < 0.02), "{name}: bbox {got:?}");
        let (pos, idx) = (f32s(m.get("positions").unwrap(), bin), u32s(m.get("indices").unwrap(), bin));
        assert_eq!(idx.len(), 3 * tris, "{name}");
        assert!(idx.iter().all(|&i| (i as usize) < pos.len() / 3), "{name}");
        // every face is labelled with its Parasolid face tag, each once
        let mut tags: Vec<i64> = m.get_arr("faces").unwrap().iter().map(|f| f.get("label").unwrap().get_f64("tag").unwrap() as i64).collect();
        tags.sort_unstable();
        tags.dedup();
        assert_eq!(tags.len(), faces, "{name}");
        // a few milliseconds on a free machine (printed above); the bound is loose so that a loaded build box passes, and
        // still far under the seconds a Parasolid parse of these parts takes
        assert!(best < 250.0, "{name}: {best:.1} ms");
    }
}

/// Timing of any other files on this machine (`CK_SLDPRT_PREVIEW_LIST`: a text file of paths, one per line). Printed by
/// position in the list, never by name; nothing is asserted beyond a well-formed reply.
#[test]
fn listed_files_are_timed() {
    let Ok(list) = std::env::var("CK_SLDPRT_PREVIEW_LIST").and_then(|p| std::fs::read_to_string(p).map_err(|_| std::env::VarError::NotPresent)) else { return };
    ck_wasm::engine::install();
    for (k, path) in list.lines().map(str::trim).filter(|l| !l.is_empty()).enumerate() {
        let Ok(bytes) = std::fs::read(path) else {
            println!("file {k}: not readable");
            continue;
        };
        let t = Instant::now();
        let pre = ck_sldprt::display::preview(&bytes);
        let alone = t.elapsed().as_secs_f64() * 1e3;
        let body = ck_json::to_string(&Json::Obj(vec![("id".into(), Json::Num(1.0)), ("msg".into(), Json::Obj(vec![("type".into(), "sldprtPreview".into()), ("data".into(), ck_text::base64_encode(&bytes).into())]))]));
        let mut best = f64::MAX;
        let mut reply = vec![];
        for _ in 0..3 {
            let t = Instant::now();
            reply = ck_server::handle(body.as_bytes());
            best = best.min(t.elapsed().as_secs_f64() * 1e3);
        }
        let (j, bin) = ck_server::reply::decode(&reply).unwrap();
        let r = ck_json::parse(j).unwrap().get("result").unwrap().clone();
        let (faces, tris) = r.get("mesh").map_or((0, 0.0), |m| (m.get_arr("faces").unwrap().len(), m.get_f64("triangles").unwrap()));
        let labels = pre.as_ref().ok().and_then(|p| p.mesh.as_ref().ok()).map(|m| (m.faces.iter().filter(|f| f.tag.is_some()).count(), m.faces.iter().filter(|f| f.surf_id.is_some()).count()));
        println!(
            "file {k}: {:.1} MB, decode alone {alone:.0} ms, whole request {best:.0} ms, ok {:?}, version {:?}, faces {faces}, triangles {tris}, tagged / with reference {labels:?}, reply json {:.0} KB + buffers {:.2} MB, stale {:?}, notes {:?}",
            bytes.len() as f64 / 1e6,
            r.get_bool("ok"),
            r.get_f64("displayListVersion"),
            j.len() as f64 / 1e3,
            bin.len() as f64 / 1e6,
            r.get_str("stale"),
            r.get_arr("notes").map(|n| n.iter().filter_map(|x| x.as_str()).filter(|s| !s.starts_with("a preview") && !s.starts_with("bodies and")).collect::<Vec<_>>())
        );
    }
}
