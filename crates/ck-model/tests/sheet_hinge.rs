//! Printed hinges (docs/sheet-metal.md, "Printed hinges"): a plate printed flat and folded along `hingeLine` features.
//! The volumes are checked against values worked out here by hand (plate area times thickness, less the grooves), the poses
//! against the hinge geometry, and the exports against the hinge list.
use ck_json::Json;
use ck_model::features::Brep;
use ck_model::regen::{self, FeatureExec, RegenOpts};
use ck_model::Part;

struct Exec(Brep);
impl FeatureExec for Exec {
    fn face_count(&self) -> Option<usize> {
        self.0.face_count()
    }
    fn face_frame(&mut self, s: &regen::RegenState, face: &str) -> Option<ck_core::linalg::Frame> {
        self.0.face_frame(s, face)
    }
    fn exec(&mut self, s: &mut regen::RegenState, f: &ck_model::Feature) -> Result<(), regen::FeatureError> {
        self.0.exec(s, f)
    }
}

const T: f64 = 2.0;
const H: f64 = 0.4;

fn sketch(id: &str, loops: &[&[(f64, f64)]]) -> String {
    let (mut p, mut e) = (vec![], vec![]);
    let mut k = 0;
    for l in loops {
        let s = k;
        for q in l.iter() {
            k += 1;
            p.push(format!(r#"{{"id":"p{k}","x":{},"y":{}}}"#, q.0, q.1));
        }
        let n = l.len();
        for i in 0..n {
            e.push(format!(r#"{{"type":"line","id":"e{}","p1":"p{}","p2":"p{}"}}"#, s + i + 1, s + i + 1, s + (i + 1) % n + 1));
        }
    }
    format!(r#"{{"type":"sketch","id":"{id}","plane":{{"kind":"std","id":"front"}},"points":[{}],"entities":[{}],"constraints":[]}}"#, p.join(","), e.join(","))
}

fn rule(extra: &str) -> String {
    let web = if extra.contains("hingeThickness") { String::new() } else { format!(r#","hingeThickness":{H}"#) };
    format!(r#"{{"type":"sheetRules","id":"R1","name":"P","kind":"printedHinge","thickness":{T},"layerHeight":0.2{web}{extra}}}"#)
}

fn hinge(id: &str, a: (f64, f64), b: (f64, f64), angle: f64, fixed: (f64, f64)) -> String {
    format!(r#"{{"type":"hingeLine","id":"{id}","line":[[{},{}],[{},{}]],"angle":{angle},"fixed":[{},{}]}}"#, a.0, a.1, b.0, b.1, fixed.0, fixed.1)
}

struct Run {
    wire: Json,
    vol: Option<f64>,
    bbox: Option<[f64; 6]>,
    lumps: usize,
}

fn run_opts(features: &[String], opts: &RegenOpts) -> Run {
    let src = format!(r#"{{"format":"ck-part","version":1,"features":[{}]}}"#, features.join(","));
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Exec(Brep::new());
    let r = regen::regen(&part, opts, &mut ex);
    let wire = r.to_json();
    let (vol, bbox, lumps) = match ex.0.body.as_ref() {
        Some(b) => {
            let faces: Vec<_> = b.face_ids().collect();
            let v = ck_topo::mass::signed_volume(b, &faces);
            let mut bb = [f64::MAX, f64::MIN, f64::MAX, f64::MIN, f64::MAX, f64::MIN];
            for p in b.vertex_ids().map(|v| b.vertex(v).p) {
                for k in 0..3 {
                    let c = [p.x, p.y, p.z][k];
                    bb[2 * k] = bb[2 * k].min(c);
                    bb[2 * k + 1] = bb[2 * k + 1].max(c);
                }
            }
            (Some(v), Some(bb), b.num_lumps())
        }
        None => (None, None, 0),
    };
    Run { wire, vol, bbox, lumps }
}

fn run(features: &[String], frac: Option<f64>) -> Run {
    run_opts(features, &RegenOpts { fold_fraction: frac, ..Default::default() })
}

fn errors(r: &Run) -> Vec<(String, String)> {
    r.wire
        .get_arr("errors")
        .unwrap_or(&[])
        .iter()
        .filter_map(|e| e.as_arr())
        .map(|e| {
            let d = e[1].get("params").and_then(|p| p.get_str("detail")).unwrap_or("");
            if !d.is_empty() {
                eprintln!("{}: {d}", e[0].as_str().unwrap_or(""));
            }
            (e[0].as_str().unwrap_or("").to_string(), e[1].get_str("code").unwrap_or("").to_string())
        })
        .collect()
}

/// The error of feature `id`: `{code, ...params}`.
fn error_of(r: &Run, id: &str) -> Option<Json> {
    let e = r.wire.get_arr("errors").unwrap_or(&[]).iter().filter_map(|e| e.as_arr()).find(|e| e[0].as_str() == Some(id))?;
    let mut o = vec![("code".to_string(), Json::Str(e[1].get_str("code").unwrap_or("").to_string()))];
    if let Some(Json::Obj(p)) = e[1].get("params") {
        o.extend(p.iter().cloned());
    }
    Some(Json::Obj(o))
}

fn entry<'a>(r: &'a Run, id: &str) -> &'a Json {
    r.wire.get_arr("sheetMetal").unwrap_or(&[]).iter().find(|e| e.get_str("id") == Some(id)).unwrap_or_else(|| panic!("no sheetMetal entry {id}: {}", r.wire))
}

/// Groove section area of a V hinge of `deg` degrees (r = 0): the web zone `w (t - h)` and the two V triangles.
fn groove(deg: f64) -> (f64, f64) {
    let a = deg.abs().to_radians();
    let w = a * H * 0.5;
    let vh = T - H;
    (w, w * (T - H) + vh * vh * (a * 0.5).tan())
}

/// A 3 x 4 pose matrix applied to a point.
fn apply(m: &[f64], p: [f64; 3]) -> [f64; 3] {
    [0, 1, 2].map(|r| m[4 * r] * p[0] + m[4 * r + 1] * p[1] + m[4 * r + 2] * p[2] + m[4 * r + 3])
}

fn pose(r: &Run, id: &str, panel: usize) -> Vec<f64> {
    let e = entry(r, id);
    let p = e.get_arr("foldPose").expect("foldPose").iter().find(|q| q.get_str("panel") == Some(&format!("P{panel}"))).expect("panel pose");
    p.get("matrix").and_then(|m| m.as_f64_vec()).expect("matrix")
}

fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

// ------------------------------------------------------------------------------------------------ U channel

fn u_channel(angle: f64) -> Vec<String> {
    vec![
        rule(""),
        sketch("S1", &[&[(0.0, 0.0), (100.0, 0.0), (100.0, 80.0), (0.0, 80.0)]]),
        r#"{"type":"baseFlange","id":"B1","sketch":"S1"}"#.to_string(),
        hinge("H1", (0.0, 20.0), (100.0, 20.0), angle, (50.0, 40.0)),
        hinge("H2", (0.0, 60.0), (100.0, 60.0), angle, (50.0, 40.0)),
    ]
}

#[test]
fn u_channel_volume_is_the_plate_less_the_grooves() {
    let r = run(&u_channel(90.0), None);
    assert!(errors(&r).is_empty(), "{:?}", errors(&r));
    let (w, g) = groove(90.0);
    let want = 100.0 * 80.0 * T - 2.0 * 100.0 * g;
    let got = r.vol.unwrap();
    assert!((got - want).abs() <= 1e-3 * want, "volume {got} want {want}");
    assert!((got - want).abs() <= 1e-6 * want, "volume {got} want {want} (the check inside is 1e-6)");
    assert_eq!(r.lumps, 1);
    // the two walls stand up 90 degrees on the outer faces: y from 20 - h to 60 + h, z from 0 to h + (20 - w)
    let bb = r.bbox.unwrap();
    assert!((bb[2] - (20.0 - H)).abs() < 1e-6 && (bb[3] - (60.0 + H)).abs() < 1e-6, "{bb:?}");
    assert!((bb[4]).abs() < 1e-6 && (bb[5] - (H + 20.0 - w)).abs() < 1e-6, "{bb:?}");
    // the flat pattern of a printed plate: hinges, no k-factor, the outline is the printed plate
    let fp = entry(&r, "H2").get("flatPattern").unwrap();
    assert_eq!(fp.get_str("process"), Some("printedHinge"));
    assert!(fp.get("kFactor").is_none());
    let hs = fp.get_arr("hinges").unwrap();
    assert_eq!(hs.len(), 2);
    for h in hs {
        assert_eq!(h.get_str("direction"), Some("valley"));
        assert!((h.get_f64("webWidth").unwrap() - w).abs() < 1e-9);
        assert!((h.get_f64("grooveDepth").unwrap() - (T - H)).abs() < 1e-9);
        assert_eq!(h.get_str("grooveFace"), Some("back"));
    }
    assert_eq!(fp.get("flatSize").and_then(|s| s.as_f64_vec()).unwrap()[..2], [100.0, 80.0]);
}

#[test]
fn fold_fraction_poses_and_keeps_the_volume() {
    let feats = u_channel(90.0);
    let (_, g) = groove(90.0);
    let want = 100.0 * 80.0 * T - 2.0 * 100.0 * g;
    for f in [0.0, 0.25, 0.5, 1.0] {
        let r = run(&feats, Some(f));
        assert!(errors(&r).is_empty(), "f={f}: {:?}", errors(&r));
        let got = r.vol.unwrap();
        assert!((got - want).abs() <= 1e-6 * want, "f={f}: volume {got} want {want}");
        assert_eq!(entry(&r, "H2").get_f64("foldFraction"), Some(f));
        // the walls have turned through f * 90 degrees
        for panel in 0..3 {
            let m = pose(&r, "H2", panel);
            let tr = m[0] + m[5] + m[10];
            let ang = ((tr - 1.0) * 0.5).clamp(-1.0, 1.0).acos().to_degrees();
            let root = ang.abs() < 1e-9;
            assert!(root || (ang - 90.0 * f).abs() < 1e-6, "f={f} P{panel}: turned {ang}");
        }
        if f == 0.0 {
            let bb = r.bbox.unwrap();
            assert!(bb[4].abs() < 1e-9 && (bb[5] - T).abs() < 1e-9, "flat plate {bb:?}");
            assert_eq!(r.lumps, 1);
        }
        if f > 0.0 && f < 1.0 {
            // separate solids between flat and folded: 3 panels and 2 webs, no booleans
            assert_eq!(r.lumps, 5, "f={f}");
        }
    }
    // foldUnion joins them
    let r = run_opts(&feats, &RegenOpts { fold_fraction: Some(0.5), fold_union: true, ..Default::default() });
    assert!(errors(&r).is_empty(), "{:?}", errors(&r));
    assert_eq!(r.lumps, 1);
    // outside [0, 1], or too small to be a fold
    for bad in [-0.1, 1.5, 0.0005] {
        let r = run(&feats, Some(bad));
        assert!(errors(&r).iter().any(|e| e.1 == "invalidValue"), "f={bad}: {:?}", errors(&r));
        assert!(r.vol.is_none() || r.vol.unwrap() > 0.0);
    }
}

// ------------------------------------------------------------------------------------------------ the V faces meet flush

fn one_hinge(angle: f64, extra: &str) -> Vec<String> {
    vec![
        rule(extra),
        sketch("S1", &[&[(0.0, 0.0), (100.0, 0.0), (100.0, 60.0), (0.0, 60.0)]]),
        r#"{"type":"baseFlange","id":"B1","sketch":"S1"}"#.to_string(),
        hinge("H1", (0.0, 30.0), (100.0, 30.0), angle, (50.0, 10.0)),
    ]
}

#[test]
fn v_faces_meet_flush_at_135_and_45() {
    for deg in [135.0, 45.0, 90.0, -90.0] {
        let r = run(&one_hinge(deg, ""), None);
        assert!(errors(&r).is_empty(), "{deg}: {:?}", errors(&r));
        let (w, g) = groove(deg);
        let want = 100.0 * 60.0 * T - 100.0 * g;
        let got = r.vol.unwrap();
        assert!((got - want).abs() <= 1e-6 * want, "{deg}: volume {got} want {want}");
        let a = (deg as f64).abs().to_radians();
        let reach = (T - H) * (a * 0.5).tan();
        // the top edges of the two V faces (the parent below the line, the child beyond the web) come together
        let up = deg > 0.0;
        let z = if up { T } else { 0.0 };
        let p0 = pose(&r, "H1", 0);
        let p1 = pose(&r, "H1", 1);
        for x in [0.0, 50.0, 100.0] {
            let a0 = apply(&p0, [x, 30.0 - reach, z]);
            let a1 = apply(&p1, [x, 30.0 + w + reach, z]);
            let gap = dist(a0, a1);
            assert!(gap < 0.01, "{deg}: gap {gap} at x={x}");
            assert!(gap < 1e-9, "{deg}: gap {gap} at x={x} (exact)");
            // and the bottoms of the V (the hinge axis)
            let zb = if up { H } else { T - H };
            let b0 = apply(&p0, [x, 30.0, zb]);
            let b1 = apply(&p1, [x, 30.0 + w, zb]);
            assert!(dist(b0, b1) < 1e-9, "{deg}: V bottoms {b0:?} {b1:?}");
        }
        let h = &entry(&r, "H1").get("flatPattern").unwrap().get_arr("hinges").unwrap()[0];
        assert_eq!(h.get_str("direction"), Some(if up { "valley" } else { "mountain" }));
        assert_eq!(h.get_f64("angleDeg"), Some(deg));
        assert_eq!(h.get_str("grooveFace"), Some(if up { "back" } else { "front" }));
    }
}

#[test]
fn round_hinge_folds_flat_onto_itself() {
    let r = run(&one_hinge(180.0, r#","hingeShape":"round""#), None);
    assert!(errors(&r).is_empty(), "{:?}", errors(&r));
    // no V: the groove is the web zone only, r = t - h
    let w = std::f64::consts::PI * ((T - H) + H * 0.5);
    let want = 100.0 * 60.0 * T - 100.0 * w * (T - H);
    let got = r.vol.unwrap();
    assert!((got - want).abs() <= 1e-6 * want, "volume {got} want {want}");
    let bb = r.bbox.unwrap();
    assert!((bb[5] - 2.0 * T).abs() < 1e-6, "{bb:?}");
    // a V-groove cannot reach 180 degrees
    let r = run(&one_hinge(180.0, ""), None);
    assert!(errors(&r).iter().any(|e| e.0 == "H1" && e.1 == "hingeTooWide"), "{:?}", errors(&r));
}

// ------------------------------------------------------------------------------------------------ a box from a cross net

/// A box 60 x 40, walls `hgt` high, from a cross net; every wall is `g` narrower than its side at both ends.
fn cross(g: f64, hgt: f64) -> Vec<String> {
    let (lx, ly) = (60.0, 40.0);
    let pts: Vec<(f64, f64)> = vec![
        (0.0, 0.0),
        (g, 0.0),
        (g, -hgt),
        (lx - g, -hgt),
        (lx - g, 0.0),
        (lx, 0.0),
        (lx, g),
        (lx + hgt, g),
        (lx + hgt, ly - g),
        (lx, ly - g),
        (lx, ly),
        (lx - g, ly),
        (lx - g, ly + hgt),
        (g, ly + hgt),
        (g, ly),
        (0.0, ly),
        (0.0, ly - g),
        (-hgt, ly - g),
        (-hgt, g),
        (0.0, g),
    ];
    let c = (30.0, 20.0);
    vec![
        rule(""),
        sketch("S1", &[&pts]),
        r#"{"type":"baseFlange","id":"B1","sketch":"S1"}"#.to_string(),
        hinge("H1", (0.0, 0.0), (lx, 0.0), 90.0, c),
        hinge("H2", (lx, 0.0), (lx, ly), 90.0, c),
        hinge("H3", (lx, ly), (0.0, ly), 90.0, c),
        hinge("H4", (0.0, ly), (0.0, 0.0), 90.0, c),
    ]
}

fn cross_area(g: f64, hgt: f64) -> f64 {
    60.0 * 40.0 + 2.0 * (60.0 - 2.0 * g) * hgt + 2.0 * (40.0 - 2.0 * g) * hgt
}

#[test]
fn hinged_box_closes() {
    let (g, hgt) = (T, 20.0);
    let mut feats = cross(g, hgt);
    feats.push(r#"{"type":"foldCheck","id":"C1"}"#.into());
    let r = run(&feats, None);
    assert!(errors(&r).is_empty(), "{:?}", errors(&r));
    let fc = entry(&r, "C1").get("foldCheck").unwrap();
    assert_eq!(fc.get("ok"), Some(&Json::Bool(true)), "{fc}");
    assert!(!fc.get_arr("issues").unwrap().iter().any(|i| i.get_str("code") == Some("foldCollision")), "{fc}");
    let (w, gr) = groove(90.0);
    let want = cross_area(g, hgt) * T - (2.0 * (60.0 - 2.0 * g) + 2.0 * (40.0 - 2.0 * g)) * gr;
    let got = r.vol.unwrap();
    assert!((got - want).abs() <= 1e-6 * want, "volume {got} want {want}");
    let bb = r.bbox.unwrap();
    let wantbb = [-H, 60.0 + H, -H, 40.0 + H, 0.0, H + hgt - w];
    for k in 0..6 {
        assert!((bb[k] - wantbb[k]).abs() < 1e-6, "bbox {bb:?} want {wantbb:?}");
    }
    assert_eq!(r.lumps, 1);
    // half folded
    let r = run(&feats, Some(0.5));
    assert!(errors(&r).is_empty(), "{:?}", errors(&r));
    assert!((r.vol.unwrap() - want).abs() <= 1e-6 * want);
    let bb = r.bbox.unwrap();
    assert!(bb[5] > T && bb[5] < H + hgt - w, "{bb:?}");
}

#[test]
fn colliding_flaps_are_found() {
    // the walls meet at the corners: 0.5 narrower at the ends, under the wall thickness that stands over the base
    let mut feats = cross(0.5, 20.0);
    feats.push(r#"{"type":"foldCheck","id":"C1"}"#.into());
    let r = run(&feats, Some(0.0));
    assert!(errors(&r).is_empty(), "flat, the plate is fine: {:?}", errors(&r));
    let fc = entry(&r, "C1").get("foldCheck").unwrap();
    assert_eq!(fc.get("ok"), Some(&Json::Bool(false)), "{fc}");
    let col: Vec<&Json> = fc.get_arr("issues").unwrap().iter().filter(|i| i.get_str("code") == Some("foldCollision")).collect();
    assert!(!col.is_empty(), "{fc}");
    let f0 = col[0].get_f64("fraction").unwrap();
    assert!(f0 > 0.0 && f0 < 1.0, "first collision at {f0}");
    let pair = col[0].get_arr("panels").unwrap();
    assert_eq!(pair.len(), 2);
    assert_eq!(col[0].get_str("severity"), Some("error"));
    // folded all the way the hinges refuse with the pair and where it starts
    let r = run(&feats[..feats.len() - 1], None);
    let e = error_of(&r, "H4").unwrap_or_else(|| panic!("{:?}", errors(&r)));
    assert_eq!(e.get_str("code"), Some("foldCollision"), "{e}");
    let s = e.to_string();
    assert!(s.contains("fraction") && s.contains("panels"), "{s}");
    // folded only a little the plate is fine
    let r = run(&feats[..feats.len() - 1], Some(f0 * 0.5));
    assert!(errors(&r).is_empty(), "{:?}", errors(&r));
    // strict: the check is the feature's error
    let mut strict = cross(0.5, 20.0);
    strict.push(r#"{"type":"foldCheck","id":"C1","strict":true}"#.into());
    let r = run(&strict, Some(0.0));
    assert_eq!(error_of(&r, "C1").and_then(|e| e.get_str("code").map(String::from)).as_deref(), Some("foldCollision"), "{:?}", errors(&r));
}

// ------------------------------------------------------------------------------------------------ exports

#[test]
fn dxf_svg_and_fold_carry_the_hinges() {
    let feats = vec![
        rule(""),
        sketch("S1", &[&[(0.0, 0.0), (100.0, 0.0), (100.0, 80.0), (0.0, 80.0)]]),
        r#"{"type":"baseFlange","id":"B1","sketch":"S1"}"#.to_string(),
        hinge("H1", (0.0, 20.0), (100.0, 20.0), 90.0, (50.0, 40.0)),
        hinge("H2", (0.0, 60.0), (100.0, 60.0), -90.0, (50.0, 40.0)),
        hinge("H3", (0.0, 10.0), (100.0, 10.0), 45.0, (50.0, 40.0)),
    ];
    let r = run(&feats, Some(0.0));
    assert!(errors(&r).is_empty(), "{:?}", errors(&r));
    let fp = entry(&r, "H3").get("flatPattern").unwrap().clone();
    let hinges = fp.get_arr("hinges").unwrap().to_vec();
    assert_eq!(hinges.len(), 3);
    let valleys = hinges.iter().filter(|h| h.get_str("direction") == Some("valley")).count();
    let mountains = hinges.len() - valleys;
    assert_eq!((valleys, mountains), (2, 1));
    let msg = |ty: &str| Json::Obj(vec![("type".into(), Json::Str(ty.into())), ("flatPattern".into(), fp.clone())]);
    // DXF: the hinge layers, one line per hinge, read back
    let d = ck_model::features::sheet_export::dxf_reply(&msg("sheetDxf")).unwrap();
    let counts = d.get("entities").unwrap();
    assert_eq!(counts.get_f64("HINGE_VALLEY"), Some(valleys as f64), "{counts}");
    assert_eq!(counts.get_f64("HINGE_MOUNTAIN"), Some(mountains as f64), "{counts}");
    assert!(counts.get("BEND_UP").is_none() && counts.get("BEND_DOWN").is_none());
    let text = d.get_str("dxf").unwrap();
    // LINE entities whose layer (group code 8) is `layer`
    let lines: Vec<&str> = text.lines().map(|l| l.trim()).collect();
    let on = |layer: &str| {
        (0..lines.len())
            .filter(|&i| lines[i] == "LINE" && i > 0 && lines[i - 1] == "0")
            .filter(|&i| {
                let mut j = i + 1;
                while j + 1 < lines.len() && lines[j] != "0" {
                    if lines[j] == "8" {
                        return lines[j + 1] == layer;
                    }
                    j += 2;
                }
                false
            })
            .count()
    };
    assert_eq!(on("HINGE_VALLEY"), valleys);
    assert_eq!(on("HINGE_MOUNTAIN"), mountains);
    // SVG: the same layers
    let s = ck_model::features::sheet_export::svg_reply(&msg("sheetSvg")).unwrap();
    let ls = s.get("layers").unwrap();
    assert_eq!(ls.get_f64("HINGE_VALLEY"), Some(valleys as f64));
    assert_eq!(ls.get_f64("HINGE_MOUNTAIN"), Some(mountains as f64));
    assert_eq!(ls.get_f64("CUT_OUTER"), Some(1.0));
    let svg = s.get_str("svg").unwrap();
    assert!(svg.starts_with("<svg") && svg.contains("<g id=\"HINGE_VALLEY\"") && svg.contains("<g id=\"HINGE_MOUNTAIN\""));
    // FOLD: the spec's fields, one crease per hinge, faces are the panels
    let f = ck_model::features::sheet_export::fold_reply(&msg("sheetFold")).unwrap();
    let fold = f.get("fold").unwrap();
    assert_eq!(fold.get_f64("file_spec"), Some(1.1));
    assert_eq!(fold.get_arr("frame_classes").unwrap()[0].as_str(), Some("creasePattern"));
    let vc = fold.get_arr("vertices_coords").unwrap();
    let ev = fold.get_arr("edges_vertices").unwrap();
    let ea = fold.get_arr("edges_assignment").unwrap();
    let ef = fold.get_arr("edges_foldAngle").unwrap();
    let fv = fold.get_arr("faces_vertices").unwrap();
    assert_eq!(ev.len(), ea.len());
    assert_eq!(ev.len(), ef.len());
    for e in ev {
        let v = e.as_f64_vec().unwrap();
        assert_eq!(v.len(), 2);
        assert!(v.iter().all(|i| (*i as usize) < vc.len() && i.fract() == 0.0));
    }
    let count = |c: &str| ea.iter().filter(|a| a.as_str() == Some(c)).count();
    assert_eq!(count("V"), valleys);
    assert_eq!(count("M"), mountains);
    assert_eq!(count("B") + count("V") + count("M"), ea.len());
    for (a, f) in ea.iter().zip(ef) {
        let f = f.as_f64().unwrap();
        match a.as_str().unwrap() {
            "V" => assert!(f > 0.0),
            "M" => assert!(f < 0.0),
            _ => assert_eq!(f, 0.0),
        }
    }
    // three creases cut the plate into four panels
    assert_eq!(fv.len(), 4);
    let area: f64 = fv
        .iter()
        .map(|f| {
            let ix: Vec<usize> = f.as_f64_vec().unwrap().iter().map(|i| *i as usize).collect();
            let p: Vec<Vec<f64>> = ix.iter().map(|i| vc[*i].as_f64_vec().unwrap()).collect();
            (0..p.len()).map(|i| p[i][0] * p[(i + 1) % p.len()][1] - p[(i + 1) % p.len()][0] * p[i][1]).sum::<f64>() * 0.5
        })
        .sum();
    assert!((area - 8000.0).abs() < 1e-6, "faces cover {area}");
    // no bend table for a printed plate
    let bt = ck_model::features::sheet_export::bend_table_reply(&msg("sheetBendTable"));
    assert!(bt.is_err());
}

// ------------------------------------------------------------------------------------------------ refusals and rules

#[test]
fn refusals_name_the_reason() {
    let base = |extra: &str, more: &[&str]| {
        let mut v = vec![rule(extra), sketch("S1", &[&[(0.0, 0.0), (100.0, 0.0), (100.0, 60.0), (0.0, 60.0)]]), r#"{"type":"baseFlange","id":"B1","sketch":"S1"}"#.to_string()];
        v.extend(more.iter().map(|s| s.to_string()));
        v
    };
    let code = |feats: Vec<String>, id: &str| -> String {
        let r = run(&feats, None);
        error_of(&r, id).and_then(|e| e.get_str("code").map(String::from)).unwrap_or_else(|| "none".into())
    };
    // metal features on a printed plate
    assert_eq!(code(base("", &[r#"{"type":"edgeFlange","id":"E1","edges":[{"edge":0}],"height":10}"#]), "E1"), "sheetMetalUnsupported");
    assert_eq!(code(base("", &[r#"{"type":"fold","id":"F1","line":[[0,30],[100,30]]}"#]), "F1"), "sheetMetalUnsupported");
    // settings of the other process
    assert_eq!(code(base(r#","kFactor":0.4"#, &[]), "R1"), "invalidValue");
    let metal_with_hinge = vec![r#"{"type":"sheetRules","id":"R1","thickness":2,"hingeThickness":0.4}"#.to_string()];
    assert_eq!(code(metal_with_hinge, "R1"), "invalidValue");
    assert_eq!(code(vec![r#"{"type":"sheetRules","id":"R1","kind":"scoredCard","thickness":2}"#.to_string()], "R1"), "invalidValue");
    assert_eq!(code(vec![r#"{"type":"sheetRules","id":"R1","kind":"printedHinge","thickness":2,"hingeThickness":2}"#.to_string()], "R1"), "invalidValue");
    // a hingeLine on a metal sheet
    let metal = vec![
        r#"{"type":"sheetRules","id":"R1","thickness":2}"#.to_string(),
        sketch("S1", &[&[(0.0, 0.0), (100.0, 0.0), (100.0, 60.0), (0.0, 60.0)]]),
        r#"{"type":"baseFlange","id":"B1","sketch":"S1"}"#.to_string(),
        hinge("H1", (0.0, 30.0), (100.0, 30.0), 90.0, (50.0, 10.0)),
    ];
    assert_eq!(code(metal, "H1"), "sheetMetalUnsupported");
    // direction against the sign
    assert_eq!(code(base("", &[r#"{"type":"hingeLine","id":"H1","line":[[0,30],[100,30]],"angle":-90,"direction":"valley"}"#]), "H1"), "invalidValue");
    // a hole across the hinge line
    let holed = vec![
        rule(""),
        sketch("S1", &[&[(0.0, 0.0), (100.0, 0.0), (100.0, 60.0), (0.0, 60.0)], &[(40.0, 25.0), (60.0, 25.0), (60.0, 35.0), (40.0, 35.0)]]),
        r#"{"type":"baseFlange","id":"B1","sketch":"S1"}"#.to_string(),
        hinge("H1", (0.0, 30.0), (100.0, 30.0), 90.0, (50.0, 10.0)),
    ];
    assert_eq!(code(holed, "H1"), "hingeMeetsCutout");
    // a panel narrower than its groove
    assert_eq!(code(base("", &[&hinge("H1", (0.0, 59.0), (100.0, 59.0), 90.0, (50.0, 10.0))]), "H1"), "hingeTooWide");
    // the rule entry of a printed rule
    let r = run(&base(r#","hingeShape":"round""#, &[]), None);
    let rj = entry(&r, "R1").get("rule").unwrap();
    assert_eq!(rj.get_str("kind"), Some("printedHinge"));
    assert_eq!(rj.get_str("hingeShape"), Some("round"));
    assert_eq!(rj.get_f64("hingeRadius"), Some(T - H));
    assert!(rj.get("kFactor").is_none());
}

#[test]
fn a_rule_without_kind_is_metal_and_unchanged() {
    let feats = vec![r#"{"type":"sheetRules","id":"R1","thickness":2,"kFactor":0.44}"#.to_string(), r#"{"type":"sheetRules","id":"R2","kind":"metal","thickness":2,"kFactor":0.44}"#.to_string()];
    let r = run(&feats, None);
    assert!(errors(&r).is_empty(), "{:?}", errors(&r));
    let a = entry(&r, "R1").get("rule").unwrap().to_string();
    let b = entry(&r, "R2").get("rule").unwrap().to_string();
    assert_eq!(a.replace("\"R1\"", "\"X\""), b.replace("\"R2\"", "\"X\""));
    assert!(!a.contains("kind") && !a.contains("hinge"), "{a}");
}

#[test]
fn fold_check_hints() {
    let mut feats = one_hinge(-90.0, r#","hingeThickness":0.3,"minHinge":0.35"#);
    feats.push(r#"{"type":"foldCheck","id":"C1"}"#.into());
    let r = run(&feats, None);
    assert!(errors(&r).is_empty(), "{:?}", errors(&r));
    let fc = entry(&r, "C1").get("foldCheck").unwrap();
    assert_eq!(fc.get("ok"), Some(&Json::Bool(true)), "{fc}");
    let codes: Vec<&str> = fc.get_arr("issues").unwrap().iter().filter_map(|i| i.get_str("code")).collect();
    for c in ["grooveOnBed", "hingeWebThin", "hingeWebLayers"] {
        assert!(codes.contains(&c), "{c} missing from {codes:?}");
    }
    assert!(fc.get_f64("steps").unwrap() >= 1.0);
}

// ------------------------------------------------------------------------------------------------ outside the stage-2 limits

#[test]
fn concave_plate_oblique_hinge_holes_and_cuts() {
    // an L plate, a hinge at an angle across its lower arm, a hole beside the hinge
    let l: &[(f64, f64)] = &[(0.0, 0.0), (100.0, 0.0), (100.0, 40.0), (40.0, 40.0), (40.0, 100.0), (0.0, 100.0)];
    let hole: &[(f64, f64)] = &[(60.0, 5.0), (70.0, 5.0), (70.0, 12.0), (60.0, 12.0)];
    let mut feats = vec![
        rule(""),
        sketch("S1", &[l, hole]),
        r#"{"type":"baseFlange","id":"B1","sketch":"S1"}"#.to_string(),
        hinge("H1", (0.0, 20.0), (100.0, 30.0), 90.0, (20.0, 80.0)),
        r#"{"type":"foldCheck","id":"C1"}"#.to_string(),
    ];
    let flat = run(&feats, Some(0.0));
    let r = run(&feats, None);
    assert!(errors(&r).is_empty(), "{:?}", errors(&r));
    // the solid passed the volume check inside; the volume does not depend on the fraction, and is near the plate less the
    // groove over the length of the line (the ends are oblique)
    let (_, g) = groove(90.0);
    let area = 100.0 * 40.0 + 40.0 * 60.0 - 10.0 * 7.0;
    let approx = area * T - 100.0 * 1.01f64.sqrt() * g;
    let (v0, v1) = (flat.vol.unwrap(), r.vol.unwrap());
    assert!((v0 - v1).abs() < 1e-6 * v1, "flat {v0} folded {v1}");
    assert!((v1 - approx).abs() < 5e-3 * approx, "{v1} vs about {approx}");
    let fc = entry(&r, "C1").get("foldCheck").unwrap();
    let codes: Vec<&str> = fc.get_arr("issues").unwrap().iter().filter_map(|i| i.get_str("code")).collect();
    assert!(codes.contains(&"hingeObliqueEnd"), "{codes:?}");
    assert_eq!(fc.get("ok"), Some(&Json::Bool(true)), "{fc}");
    // a cut away from the hinge works, one across it is refused
    feats.pop();
    let mut ok = feats.clone();
    ok.push(sketch("S2", &[&[(10.0, 60.0), (30.0, 60.0), (30.0, 80.0), (10.0, 80.0)]]));
    ok.push(r#"{"type":"sheetCut","id":"K1","sketch":"S2"}"#.into());
    let r2 = run(&ok, None);
    assert!(errors(&r2).is_empty(), "{:?}", errors(&r2));
    assert!((r2.vol.unwrap() - (v1 - 400.0 * T)).abs() < 1e-6 * v1, "{} vs {}", r2.vol.unwrap(), v1 - 400.0 * T);
    let mut bad = feats.clone();
    bad.push(sketch("S2", &[&[(45.0, 15.0), (55.0, 15.0), (55.0, 35.0), (45.0, 35.0)]]));
    bad.push(r#"{"type":"sheetCut","id":"K1","sketch":"S2"}"#.into());
    let r3 = run(&bad, None);
    assert!(errors(&r3).iter().any(|e| e.0 == "K1" && e.1 == "hingeMeetsCutout"), "{:?}", errors(&r3));
    // mirror of a printed sheet is not available yet
    let mut m = feats.clone();
    m.push(r#"{"type":"mirror","id":"M1","body":true,"plane":{"kind":"std","id":"right"}}"#.into());
    let r4 = run(&m, None);
    assert!(errors(&r4).iter().any(|e| e.0 == "M1" && e.1 == "sheetMetalUnsupported"), "{:?}", errors(&r4));
}
