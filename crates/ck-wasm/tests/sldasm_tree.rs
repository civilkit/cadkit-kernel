//! `sldasmTree`: the component tree of a SolidWorks assembly through the request protocol, and its `insertPart` part
//! document. A synthetic assembly container (no third-party file): a top assembly holding a part twice (one suppressed)
//! and a sub-assembly holding the part once.

use ck_json::Json;

fn request(msg: Vec<(String, Json)>) -> Json {
    ck_wasm::engine::install();
    let body = ck_json::to_string(&Json::Obj(vec![("id".into(), Json::Num(1.0)), ("msg".into(), Json::Obj(msg))]));
    let r = ck_server::handle(body.as_bytes());
    let (j, _) = ck_server::reply::decode(&r).unwrap();
    ck_json::parse(j).unwrap()
}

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

fn container_multi(streams: &[(&str, &[u8])]) -> Vec<u8> {
    let mut out = vec![0, 0, 0, 0, 0, 0, 0, 4];
    for (name, data) in streams {
        let one = container_with(name, data);
        out.extend_from_slice(&one[8..]);
    }
    out
}

fn mstr(s: &str) -> Vec<u8> {
    let mut v = vec![0xff, 0xfe, 0xff, s.chars().count() as u8];
    for u in s.encode_utf16() {
        v.extend_from_slice(&u.to_le_bytes());
    }
    v
}

/// One mate record of the `Config-N-MatesList` object stream (class declared, name, 19 byte header, operand strings).
fn mate_rec(out: &mut Vec<u8>, class: &str, name: &str, id: u32, suppressed: bool, ops: &[String]) {
    out.extend_from_slice(&[0xff, 0xff, 1, 0]);
    out.extend_from_slice(&(class.len() as u16).to_le_bytes());
    out.extend_from_slice(class.as_bytes());
    out.extend_from_slice(&[0x20, 0x80]);
    out.extend(mstr(name));
    out.extend_from_slice(&[0, 1, 0, 0, 0, 0, 0]);
    out.extend_from_slice(&((id << 8) | 0xc0).to_le_bytes());
    out.extend_from_slice(&[0; 5]);
    out.extend_from_slice(&[0xff, 0xfe, 0xff]);
    out.extend_from_slice(&[0; 13]);
    out.push(suppressed as u8);
    out.extend_from_slice(&[0; 8]);
    for o in ops {
        out.extend_from_slice(&[0, 0, 0, 0]);
        out.extend(mstr(o));
    }
    out.extend_from_slice(&[0; 6]);
}

fn tree() -> String {
    // 90 degrees about z for row vectors, origin (0.1, 0, 0) m
    let rz = "0 1 0 0 -1 0 0 0 0 0 1 0 0.1 0 0 1";
    let id = "1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1";
    let r = |n: u32, mref: &str, supp: &str, tf: &str, who: &str| format!(r#"<swReference id="{who}{n}" swComponentName="{who}" swReferenceNumber="{n}" swConfigurationName="Default" swSuppressed="{supp}" swHidden="NO" swModelRef="{mref}" swTransform="{tf}"/>"#);
    format!(
        r#"<?xml version="1.0"?><swSolidWorks><swHeader><swFile id="3" swDocType="ASSEMBLY" swPath="C:\x\TOP.SLDASM"/><swFile id="6" swDocType="PART" swPath="C:\x\Plate.SLDPRT"/><swFile id="9" swDocType="ASSEMBLY" swPath="C:\x\SUB.SLDASM"/></swHeader><swModelList>
<swModel id="5" swName="Plate" swConfigurationName="Default" swFileRef="6"/>
<swModel id="8" swName="SUB" swConfigurationName="Default" swFileRef="9">{sub}</swModel>
<swModel id="2" swName="TOP" swConfigurationName="Default" swConfigurationId="0" swFileRef="3">{a}{b}{c}</swModel></swModelList>
<swConfigurationList><swConfiguration id="1" swName="Default" swMostRecentConfiguration="YES" swModelRef="2"/></swConfigurationList></swSolidWorks>"#,
        sub = r(1, "5", "NO", id, "Plate"),
        a = r(1, "5", "NO", id, "Plate"),
        b = r(2, "5", "YES", id, "Plate"),
        c = r(1, "8", "NO", rz, "SUB"),
    )
}

fn num(j: &Json, i: usize) -> f64 {
    j.as_arr().unwrap()[i].as_f64().unwrap()
}

#[test]
fn tree_and_part_document() {
    let file = container_with("swXmlContents/COMPINSTANCETREE", tree().as_bytes());
    let r = request(vec![("type".into(), "sldasmTree".into()), ("data".into(), ck_text::base64_encode(&file).into()), ("asPart".into(), Json::Bool(true))]);
    let r = r.get("result").unwrap_or_else(|| panic!("{}", ck_json::to_string(&r))).clone();
    assert_eq!(r.get("ok").and_then(|v| v.as_bool()), Some(true), "{}", ck_json::to_string(&r));
    assert_eq!(r.get("name").and_then(|v| v.as_str()), Some("TOP"));
    assert_eq!(r.get("count").and_then(|v| v.as_f64()), Some(4.0));
    let comps = r.get("components").and_then(|c| c.as_arr()).unwrap();
    assert_eq!(comps.len(), 3);
    assert_eq!(comps[1].get("suppressed").and_then(|v| v.as_bool()), Some(true));
    assert_eq!(comps[2].get("children").and_then(|c| c.as_arr()).unwrap().len(), 1);
    assert_eq!(comps[0].get("part").and_then(|v| v.as_str()), Some("Plate.SLDPRT"));
    // the part document: the suppressed component is skipped, the sub-assembly's part is placed by the composed transform
    let part = r.get("part").unwrap();
    let feats = part.get("features").and_then(|f| f.as_arr()).unwrap();
    assert_eq!(feats.len(), 2);
    assert_eq!(feats[0].get("type").and_then(|v| v.as_str()), Some("insertPart"));
    assert_eq!(feats[0].get("unresolved").and_then(|v| v.as_bool()), Some(true));
    let place = feats[1].get("place").unwrap();
    assert!((num(place.get("o").unwrap(), 0) - 100.0).abs() < 1e-9);
    // the part's x axis lands on +y in the assembly
    assert!((num(place.get("x").unwrap(), 1) - 1.0).abs() < 1e-9 && num(place.get("x").unwrap(), 0).abs() < 1e-9);
    assert_eq!(r.get("unresolved").and_then(|u| u.as_arr()).unwrap().len(), 1);
    // the document is valid for the kernel: it regenerates, the unresolved parts adding nothing and no error
    let rg = request(vec![("type".into(), "regen".into()), ("tag".into(), "a".into()), ("part".into(), part.clone())]);
    let errs = rg.get("result").and_then(|r| r.get("errors")).and_then(|e| e.as_arr()).unwrap();
    assert!(errs.is_empty(), "{}", ck_json::to_string(&rg));
}

#[test]
fn unreadable_files_answer_ok_false_with_a_code() {
    for bytes in [vec![1u8, 2, 3, 4], container_with("Header2", b"x")] {
        let r = request(vec![("type".into(), "sldasmTree".into()), ("data".into(), ck_text::base64_encode(&bytes).into())]);
        let r = r.get("result").unwrap();
        assert_eq!(r.get("ok").and_then(|v| v.as_bool()), Some(false));
        assert!(r.get("code").and_then(|v| v.as_str()).unwrap().contains('.'));
    }
}

/// Every `.SLDASM` under `SLDASM_CORPUS` (skipped when unset): the tree answers, and its `asPart` document regenerates without errors.
#[test]
fn corpus_assemblies_answer_and_regenerate() {
    let Ok(dir) = std::env::var("SLDASM_CORPUS") else { return };
    let mut n = 0;
    for e in std::fs::read_dir(dir).unwrap().flatten() {
        let p = e.path();
        if !p.extension().map_or(false, |x| x.eq_ignore_ascii_case("sldasm")) {
            continue;
        }
        let bytes = std::fs::read(&p).unwrap();
        let t0 = std::time::Instant::now();
        let r = request(vec![("type".into(), "sldasmTree".into()), ("data".into(), ck_text::base64_encode(&bytes).into()), ("asPart".into(), Json::Bool(true))]);
        let ms = t0.elapsed().as_millis();
        let r = r.get("result").unwrap().clone();
        assert_eq!(r.get("ok").and_then(|v| v.as_bool()), Some(true), "{}", p.display());
        let feats = r.get("part").and_then(|p| p.get("features")).and_then(|f| f.as_arr()).unwrap().len();
        let t1 = std::time::Instant::now();
        let rg = request(vec![("type".into(), "regen".into()), ("tag".into(), "a".into()), ("part".into(), r.get("part").unwrap().clone())]);
        let errs = rg.get("result").and_then(|r| r.get("errors")).and_then(|e| e.as_arr()).unwrap();
        assert!(errs.is_empty(), "{}: {}", p.display(), ck_json::to_string(&rg));
        eprintln!("sldasm {}: tree {ms} ms, {feats} insertPart features, regen {} ms", n, t1.elapsed().as_millis());
        n += 1;
    }
    eprintln!("{n} assemblies");
}

/// Mates in the reply: type, operands (component paths through the sub-assembly), the suppressed flag and the geometric check.
#[test]
fn mates_are_listed_and_checked() {
    let two = |a: &str, pa: &str, b: &str, pb: &str| vec![format!("{a}@TOP"), format!("{pa}@{a}@TOP"), b.to_string(), format!("{pb}@{b}")];
    let mut m = vec![0x58, 1, 0, 0, 3, 0];
    // Plate-1 (identity) with SUB-1 (90 degrees about z, 100 mm along x); the sub-assembly's part is `SUB-1/Plate-1` = `Plate-1@TOP/SUB-1`
    mate_rec(&mut m, "moMateCoincident", "Coincident1", 0x20, false, &two("Plate-1", "Front Plane", "Plate-1@TOP/SUB-1", "Front Plane"));
    mate_rec(&mut m, "moMateParallel", "Parallel1", 0x21, false, &two("Plate-1", "Front Plane", "Plate-1@TOP/SUB-1", "Front Plane"));
    mate_rec(&mut m, "moMatePerpendicular", "Perpendicular1", 0x22, false, &two("Plate-1", "Right Plane", "Plate-1@TOP/SUB-1", "Right Plane"));
    mate_rec(&mut m, "moMateParallel", "Parallel2", 0x23, false, &two("Plate-1", "Right Plane", "Plate-1@TOP/SUB-1", "Right Plane"));
    mate_rec(&mut m, "moMateConcentric", "Concentric1", 0x24, true, &["moFromSktEntSurfIdRep_c,100,2, \n".to_string(), "Plate-1@TOP".to_string()]);
    let file = container_multi(&[("swXmlContents/COMPINSTANCETREE", tree().as_bytes()), ("Contents/Config-0-MatesList", &m)]);
    let r = request(vec![("type".into(), "sldasmTree".into()), ("data".into(), ck_text::base64_encode(&file).into()), ("asPart".into(), Json::Bool(true))]);
    let r = r.get("result").unwrap_or_else(|| panic!("{}", ck_json::to_string(&r))).clone();
    assert_eq!(r.get("ok").and_then(|v| v.as_bool()), Some(true), "{}", ck_json::to_string(&r));
    assert_eq!(r.get("matesStream").and_then(|v| v.as_str()), Some("Config-0-MatesList"));
    let ms = r.get("mates").and_then(|m| m.as_arr()).unwrap();
    assert_eq!(ms.len(), 5);
    let st = |i: usize| ms[i].get("check").and_then(|c| c.get("status")).and_then(|v| v.as_str()).unwrap().to_string();
    assert_eq!(ms[0].get("type").and_then(|v| v.as_str()), Some("coincident"));
    assert_eq!(ms[0].get("b").and_then(|b| b.get("component")).and_then(|v| v.as_str()), Some("SUB-1/Plate-1"));
    assert_eq!((st(0), st(1), st(2)), ("holds".to_string(), "holds".to_string(), "holds".to_string()));
    // Right planes of Plate-1 (normal x) and of the rotated part (normal y) are not parallel
    assert_eq!(st(3), "violated");
    assert_eq!(st(4), "unchecked");
    assert_eq!(ms[4].get("suppressed").and_then(|v| v.as_bool()), Some(true));
    let sum = r.get("mateSummary").unwrap();
    assert_eq!(sum.get("holds").and_then(|v| v.as_f64()), Some(3.0));
    assert_eq!(sum.get("violated").and_then(|v| v.as_f64()), Some(1.0));
    // no kernel mate is written: the faces cannot be named
    assert_eq!(r.get("mateMapping").and_then(|m| m.get("mapped")).and_then(|v| v.as_f64()), Some(0.0));
    // `mates:false` leaves the whole block out
    let r2 = request(vec![("type".into(), "sldasmTree".into()), ("data".into(), ck_text::base64_encode(&file).into()), ("mates".into(), Json::Bool(false))]);
    assert!(r2.get("result").unwrap().get("mates").is_none());
}

/// A 10 x 10 x 10 mm box part document (sketch on Top, extruded).
fn box_part() -> Json {
    ck_json::parse(
        r#"{"format":"ck-part","version":1,"features":[
{"type":"sketch","id":"F1","plane":{"kind":"std","id":"top"},"points":[{"id":"p1","x":0,"y":0},{"id":"p2","x":10,"y":0},{"id":"p3","x":10,"y":10},{"id":"p4","x":0,"y":10}],
"entities":[{"type":"line","id":"e1","p1":"p1","p2":"p2"},{"type":"line","id":"e2","p1":"p2","p2":"p3"},{"type":"line","id":"e3","p1":"p3","p2":"p4"},{"type":"line","id":"e4","p1":"p4","p2":"p1"}],"constraints":[]},
{"type":"extrude","id":"F2","op":"add","sketch":"F1","end":"blind","depth":10}]}"#,
    )
    .unwrap()
}

fn get<'a>(j: &'a Json, k: &str) -> &'a Json {
    j.get(k).unwrap_or_else(|| panic!("no `{k}` in {}", ck_json::to_string(j)))
}

/// `subassemblies: "nested"`: a rigid sub-assembly is one `insertPart` of a nested assembly document (its part placed relative
/// to it), the first component is grounded (`fixed`), a hidden flag is carried, and every referenced file is listed with
/// whether it was supplied. The document regenerates to two components at the stored placements.
#[test]
fn nested_subassemblies_grounded_and_referenced_files() {
    let hidden_tree = tree().replace(r#"swComponentName="SUB" swReferenceNumber="1" swConfigurationName="Default" swSuppressed="NO" swHidden="NO""#, r#"swComponentName="SUB" swReferenceNumber="1" swConfigurationName="Default" swSuppressed="NO" swHidden="YES""#);
    assert_ne!(hidden_tree, tree());
    let file = container_with("swXmlContents/COMPINSTANCETREE", hidden_tree.as_bytes());
    let parts = Json::Obj(vec![("plate.sldprt".into(), box_part())]);
    let ask = |sub: &str| {
        let r = request(vec![
            ("type".into(), "sldasmTree".into()),
            ("data".into(), ck_text::base64_encode(&file).into()),
            ("asPart".into(), Json::Bool(true)),
            ("subassemblies".into(), sub.into()),
            ("parts".into(), parts.clone()),
        ]);
        get(&r, "result").clone()
    };
    let r = ask("nested");
    assert_eq!(get(&r, "ok").as_bool(), Some(true), "{}", ck_json::to_string(&r));
    assert_eq!(get(get(&r, "grounded"), "name").as_str(), Some("Plate-1"));
    assert_eq!(get(get(&r, "grounded"), "by").as_str(), Some("first-component"));
    let feats = get(get(&r, "part"), "features").as_arr().unwrap().to_vec();
    assert_eq!(feats.len(), 2);
    assert_eq!(get(&feats[0], "fixed").as_bool(), Some(true));
    assert_eq!(get(&feats[1], "fixed").as_bool(), Some(false));
    assert_eq!(get(&feats[1], "subassembly").as_bool(), Some(true));
    assert_eq!(get(&feats[1], "hidden").as_bool(), Some(true));
    assert_eq!(get(&feats[1], "source").as_str(), Some("SUB.SLDASM"));
    let inner = get(get(&feats[1], "part"), "features").as_arr().unwrap();
    assert_eq!(inner.len(), 1);
    assert_eq!(get(&inner[0], "name").as_str(), Some("SUB-1/Plate-1"));
    // the sub-assembly's part is placed relative to the sub-assembly (identity), the sub-assembly at 100 mm along x
    assert!(num(get(get(&inner[0], "place"), "o"), 0).abs() < 1e-9);
    assert!((num(get(get(&feats[1], "place"), "o"), 0) - 100.0).abs() < 1e-9);
    let refs = get(&r, "referenced").as_arr().unwrap();
    assert_eq!(refs.len(), 2);
    assert_eq!((get(&refs[0], "file").as_str(), get(&refs[0], "supplied").as_bool()), (Some("Plate.SLDPRT"), Some(true)));
    assert_eq!(get(&refs[1], "kind").as_str(), Some("assembly"));
    assert!(get(&r, "unresolved").as_arr().unwrap().is_empty());
    let rg = request(vec![("type".into(), "regen".into()), ("tag".into(), "nested".into()), ("part".into(), get(&r, "part").clone())]);
    let res = get(&rg, "result");
    assert!(get(res, "errors").as_arr().unwrap().is_empty(), "{}", ck_json::to_string(&rg));
    let comps = get(res, "components").as_arr().unwrap();
    assert_eq!(comps.len(), 2, "{}", ck_json::to_string(res));
    // flattened (the default): the sub-assembly's part is its own insertPart, hidden through its parent, with a note
    let r = ask("flatten");
    let feats = get(get(&r, "part"), "features").as_arr().unwrap().to_vec();
    assert_eq!(feats.len(), 2);
    assert_eq!(get(&feats[1], "name").as_str(), Some("SUB-1/Plate-1"));
    assert_eq!(get(&feats[1], "hidden").as_bool(), Some(true));
    assert!(get(&r, "partNotes").as_arr().unwrap().iter().any(|n| n.as_str().unwrap().contains("flattened")));
    // a missing part file is named
    let r = request(vec![("type".into(), "sldasmTree".into()), ("data".into(), ck_text::base64_encode(&file).into()), ("asPart".into(), Json::Bool(true))]);
    let r = get(&r, "result");
    assert_eq!(get(r, "unresolved").as_arr().unwrap()[0].as_str(), Some("Plate.SLDPRT"));
    assert_eq!(get(&get(r, "referenced").as_arr().unwrap()[0], "supplied").as_bool(), Some(false));
    // an unknown option value is refused
    let r = ask("deep");
    assert_eq!(get(&r, "code").as_str(), Some("request.option"));
}

/// One mate record whose sides follow (the documented side layout, `ck_sldprt::mate_sides::write_side`), each side after its
/// component's name (newer files): Plate-1 as `Plate-1@TOP`, the sub-assembly's plate as `SUB-1@TOP/Plate-1@SUB`.
fn mate_with_sides(out: &mut Vec<u8>, class: &str, name: &str, id: u32, sides: &[([f64; 16], ck_sldprt::mate_sides::SideGeomM)]) {
    mate_rec(out, class, name, id, false, &[]);
    out.truncate(out.len() - 6);
    for (k, (pl, g)) in sides.iter().enumerate() {
        out.extend(mstr(if k == 0 { "Plate-1@TOP" } else { "SUB-1@TOP/Plate-1@SUB" }));
        ck_sldprt::mate_sides::write_side(out, pl, id, k as u32, 7000, g);
    }
    out.extend_from_slice(&[0; 6]);
}

fn place_of<'a>(comps: &'a [Json], id: &str) -> &'a Json {
    let c = comps.iter().find(|c| c.get("id").and_then(|v| v.as_str()) == Some(id)).unwrap_or_else(|| panic!("no component {id}"));
    c
}

/// `joints: true`: Plate-1 (grounded, at the origin) and the sub-assembly's plate (a quarter turn about z, 100 mm along x)
/// carry a concentric mate along the vertical axis through (100, 0) and a coincident mate of two horizontal faces: one revolute
/// joint. The document regenerates with no component moved and the plate left one free motion; in `nested` mode the joint is
/// on the sub-assembly's component. With a tangent mate and a coincident mate that does not hold on the same two parts as
/// well, those are skipped with their reasons and the revolute is not made (it would leave the pair freer than the file).
#[test]
fn joints_from_mates_hold_the_stored_placements() {
    use ck_sldprt::mate_sides::SideGeomM as G;
    let ida = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
    let idb = [0.0, 1.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.1, 0.0, 0.0, 1.0];
    let z = [0.0, 0.0, 1.0];
    let mut m = vec![0x58, 1, 0, 0, 2, 0];
    mate_with_sides(&mut m, "moMateConcentric", "Concentric1", 0x20, &[(ida, G::Axis([0.1, 0.0, 0.0], z, 0.003)), (idb, G::Axis([0.1, 0.0, 0.01], [0.0, 0.0, -1.0], 0.003))]);
    mate_with_sides(&mut m, "moMateCoincident", "Coincident1", 0x21, &[(ida, G::Plane([0.105, 0.0, 0.01], z)), (idb, G::Plane([0.1, 0.005, 0.01], [0.0, 0.0, -1.0]))]);
    let mut m4 = m.clone();
    m4[4] = 4;
    mate_with_sides(&mut m4, "moMateTangent", "Tangent1", 0x22, &[(ida, G::Plane([0.0, 0.0, 0.01], z)), (idb, G::Axis([0.1, 0.0, 0.013], [1.0, 0.0, 0.0], 0.003))]);
    mate_with_sides(&mut m4, "moMateCoincident", "Coincident2", 0x23, &[(ida, G::Plane([0.0, 0.0, 0.0], z)), (idb, G::Plane([0.1, 0.0, 0.002], z))]);
    let file = container_multi(&[("swXmlContents/COMPINSTANCETREE", tree().as_bytes()), ("Contents/Config-0-MatesList", &m)]);
    let file4 = container_multi(&[("swXmlContents/COMPINSTANCETREE", tree().as_bytes()), ("Contents/Config-0-MatesList", &m4)]);
    let parts = Json::Obj(vec![("Plate.SLDPRT".into(), box_part())]);
    let ask_file = |file: &[u8], sub: &str| {
        let r = request(vec![
            ("type".into(), "sldasmTree".into()),
            ("data".into(), ck_text::base64_encode(file).into()),
            ("asPart".into(), Json::Bool(true)),
            ("joints".into(), Json::Bool(true)),
            ("subassemblies".into(), sub.into()),
            ("parts".into(), parts.clone()),
        ]);
        get(&r, "result").clone()
    };
    let ask = |sub: &str| ask_file(&file, sub);
    for (mode, a_id, b_id) in [("flatten", "F1", "F2"), ("nested", "F1", "F2")] {
        let r = ask(mode);
        assert_eq!(get(&r, "ok").as_bool(), Some(true), "{}", ck_json::to_string(&r));
        let mm = get(&r, "mateMapping");
        assert_eq!(get(mm, "mapped").as_f64(), Some(2.0), "{mode}: {}", ck_json::to_string(&r));
        assert_eq!(get(mm, "skipped").as_f64(), Some(0.0));
        let js = get(mm, "joints").as_arr().unwrap();
        assert_eq!(js.len(), 1);
        assert_eq!(get(&js[0], "kind").as_str(), Some("revolute"));
        assert_eq!(get(get(&js[0], "a"), "component").as_str(), Some(a_id));
        assert_eq!(get(get(&js[0], "b"), "component").as_str(), Some(b_id));
        let ms = get(&r, "mates").as_arr().unwrap();
        let oc = |i: usize| get(&ms[i], "outcome").clone();
        assert_eq!(get(&oc(0), "status").as_str(), Some("converted"));
        assert_eq!(get(&oc(1), "joint").as_str(), Some("J1"));
        assert_eq!(get(get(&r, "mateSummary"), "converted").as_f64(), Some(2.0));
        // the document: two inserts with a connector each, one revolute mate
        let feats = get(get(&r, "part"), "features").as_arr().unwrap().to_vec();
        assert_eq!(feats.len(), 3);
        assert_eq!(get(&feats[2], "type").as_str(), Some("mate"));
        assert_eq!(get(&feats[2], "kind").as_str(), Some("revolute"));
        let rg = request(vec![("type".into(), "regen".into()), ("tag".into(), format!("j{mode}").into()), ("part".into(), get(&r, "part").clone())]);
        let res = get(&rg, "result");
        assert!(get(res, "errors").as_arr().unwrap().is_empty(), "{mode}: {}", ck_json::to_string(&rg));
        let comps = get(res, "components").as_arr().unwrap();
        assert_eq!(comps.len(), 2, "{}", ck_json::to_string(res));
        // nothing moved: the plate is where the file puts it, and keeps one free motion (the turn)
        let pb = get(place_of(comps, b_id), "place");
        for (k, want) in [100.0, 0.0, 0.0].iter().enumerate() {
            assert!((num(get(pb, "o"), k) - want).abs() < 1e-9, "{mode}: {}", ck_json::to_string(pb));
        }
        assert!((num(get(pb, "x"), 1) - 1.0).abs() < 1e-9, "{mode}: {}", ck_json::to_string(pb));
        assert_eq!(get(place_of(comps, b_id), "dof").as_f64(), Some(1.0), "{mode}: {}", ck_json::to_string(res));
        assert_eq!(get(place_of(comps, a_id), "dof").as_f64(), Some(0.0));
    }
    // a tangent mate and a stale coincident mate on the same pair: skipped with reasons, and they keep the revolute out
    let r = ask_file(&file4, "flatten");
    let mm = get(&r, "mateMapping");
    assert_eq!(get(mm, "mapped").as_f64(), Some(0.0), "{}", ck_json::to_string(&r));
    assert!(get(mm, "joints").as_arr().unwrap().is_empty());
    let ms = get(&r, "mates").as_arr().unwrap();
    let why = |i: usize| get(get(&ms[i], "outcome"), "reason").as_str().unwrap().to_string();
    assert!(why(0).contains("freer than the assembly"), "{}", why(0));
    assert!(why(2).contains("tangent"), "{}", why(2));
    assert!(why(3).contains("does not hold"), "{}", why(3));
    assert_eq!(get(get(&r, "part"), "features").as_arr().unwrap().len(), 2);
    // without the mates' sides (the list of `mates_are_listed_and_checked`): nothing converted, every mate says why
    let r = request(vec![("type".into(), "sldasmTree".into()), ("data".into(), ck_text::base64_encode(&file).into()), ("joints".into(), Json::Bool(true))]);
    assert_eq!(get(get(&r, "result"), "code").as_str(), Some("request.option"));
}
